#include "stdafx.h"
#include "sgi.h"
#include "blender_sgi.h"
#include "sgi_internal.h"

#include "../../xrEngine/GameMtlLib.h"
#include "../../xrEngine/IGame_Level.h"

#include <algorithm>

using namespace sgi_internal;

namespace
{
	const float DYN_LOOKUP_COS = .9f; // the bake's hit lookup
	const float DYN_PLANE_TOLERANCE = .1f; // metres beyond the sample's slab: the cform lies off the render surfaces
	// A hit's lookup leaves out a sample more than DYN_COVER_OFF off its slab when cform lies between the hit and the
	// sample's plane (the sample is of another surface, e.g. the terrain under a mattress the hit lies on): a cform ray
	// from DYN_COVER_START past the hit (off its own triangle) to DYN_COVER_PAST beyond that plane.
	const float DYN_COVER_OFF = .01f;
	const float DYN_COVER_START = .002f;
	const float DYN_COVER_PAST = .01f;
	const float DYN_SEE_THROUGH = .5f; // fVisTransparencyFactor from which a cform triangle lets light through
	const float DYN_STEP = .01f; // past a see-through triangle
	const u32 DYN_LAYERS = 8; // see-through triangles passed per ray at most
	// A face takes what baked surfaces flush with that side of the object receive (LocalFaces). Otherwise what the rays
	// in its half of the sphere bring, weighted by max(dot(ray, face normal), 0) (gathered), outdoors with the sun
	// falling on hits (indoors the sun patches bring it, CSgi::Patches), blended with the light received by the hits on
	// baked light of the probe's own sectors (CSgi::OwnSectors) whose normal faces its way (near received), weighted
	// by max(dot(hit normal, face normal), 0)^DYN_FACE_POWER / (hit distance + DYN_NEAR) and faded out from
	// DYN_NEAR_START to DYN_NEAR_END metres beyond the object's radius. The near received light's share of a face is
	// its weight over DYN_NEAR_SUPPORT, at most 1.
	const float DYN_FACE_POWER = 4.f;
	const float DYN_NEAR = .5f;
	const float DYN_NEAR_START = .25f;
	const float DYN_NEAR_END = 1.f;
	const float DYN_NEAR_SUPPORT = 4.f;
	const float DYN_HORIZON = .01f; // escaped rays this close to the horizon bring half the sky's radiance
	const float DYN_SUN_RANGE = 500.f; // shadow rays from hits, as calc_sun_value
	const float DYN_SUN_LIFT = .05f; // metres off the hit's surface a shadow ray starts
	const float DYN_TWIN = .01f; // metres along the ray within which a back face's coplanar twin facing the ray counts
	// Refined cells (CSgi::RefineCell): a direction is due when its ray's uncovered light beyond its neighbours' mean
	// is over DYN_REFINE_SWAY of a face's. Its cell is sampled on a DYN_REFINE_GRID square grid; a point is confirmed
	// within DYN_REFINE_CONFIRM grid steps of a traced ray of the cell, or when under DYN_REFINE_SLIVER of it is left
	// uncovered (a gap between known triangles). Triangles are cut DYN_REFINE_NEAR metres in front of the probe. A
	// traced ray of the cell is a light point when it brings DYN_REFINE_LIGHT of what the cell's own ray brings.
	const float DYN_REFINE_SWAY = .2f;
	const u32 DYN_REFINE_GRID = 16;
	const float DYN_REFINE_CONFIRM = 1.5f;
	const float DYN_REFINE_SLIVER = .5f;
	const float DYN_REFINE_NEAR = .01f;
	const float DYN_REFINE_LIGHT = .5f;
	// Local faces (LocalFaces): lattice points the object's box may cover at most, and how much further off the box's
	// side than the nearest plane facing a face's way other samples still count.
	const u64 DYN_LOCAL_POINTS = 4096;
	const float DYN_LOCAL_BAND = .02f;
	// The point index (BuildPointIndex): a hit takes the POINT_TAKE nearest baked points that face its way on its plane
	// within POINT_NEAR, or within POINT_RADIUS when none lies that near (vertices of large triangles), weighted
	// 1 / (distance^2 + POINT_SOFT).
	const float POINT_NEAR = .35f;
	const float POINT_RADIUS = 1.f;
	const u32 POINT_TAKE = 8;
	// Openings: the portals' triangles are split into OPENING_SPLIT^2 parts, or fewer where that exceeds
	// lt_sgi_openings.
	const u32 OPENING_SPLIT = 4;
	// Metres a loaded portal's centre may lie off its baked one for its opening light to apply.
	const float OPENING_CENTRE_TOLERANCE = .05f;
	// Metres short of its part a part's ray may stop and still pass the portal.
	const float OPENING_REACH = .05f;
	// Metres around a portal over which the sector beyond counts as the probe's own (fully at the portal) and its parts'
	// share fades out (none at the portal).
	const float OPENING_BAND = .5f;
	// OpeningBrightness: the sun bounce weight of a clear noon, and the guesses for portals without baked light.
	const float OPENING_SUN_WEIGHT = 1.6f;
	const float OPENING_OUTDOOR_GUESS = .1f;
	const float OPENING_INDOOR_GUESS = .005f;
	// Sun patches: rebuilt when the sun turns more than this cosine; rays start this far off the portal; the corners'
	// hits share a plane within this cosine and distance; a patch is seen when the ray to it stops this short at most.
	const float PATCH_SUN_COS = .99996f;
	const float PATCH_LIFT = .02f;
	const float PATCH_PLANE_COS = .98f;
	const float PATCH_PLANE_GAP = .05f;
	const float PATCH_REACH = .05f;
	const float POINT_SOFT = .01f;

	// lt_sgi_dirs directions spread evenly over the sphere (a Fibonacci lattice), from the top down.
	const Fvector* dynamic_dirs()
	{
		static Fvector dirs[lt_sgi_dirs];
		static bool built = false;
		if (!built)
		{
			const float golden = PI * (3.f - _sqrt(5.f));
			for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
			{
				const float y = 1.f - (2.f * float(i) + 1.f) / float(lt_sgi_dirs);
				const float r = _sqrt(_max(1.f - y * y, 0.f));
				const float a = golden * float(i);
				dirs[i].set(_cos(a) * r, y, _sin(a) * r);
			}
			built = true;
		}
		return dirs;
	}

	// Per direction the lt_sgi_neighbours nearest others, nearest first.
	const u8* dynamic_neighbours()
	{
		static u8 table[lt_sgi_dirs * lt_sgi_neighbours];
		static bool built = false;
		if (!built)
		{
			const Fvector* dirs = dynamic_dirs();
			for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
			{
				u8* row = table + i * lt_sgi_neighbours;
				float best[lt_sgi_neighbours];
				u32 found = 0;
				for (u32 j = 0; j < u32(lt_sgi_dirs); ++j)
				{
					if (j == i)
						continue;
					const float d = dirs[i].dotproduct(dirs[j]);
					u32 at = found;
					while (at > 0 && best[at - 1] < d)
						at--;
					if (at >= u32(lt_sgi_neighbours))
						continue;
					for (u32 m = _min(found, u32(lt_sgi_neighbours) - 1); m > at; --m)
					{
						best[m] = best[m - 1];
						row[m] = row[m - 1];
					}
					best[at] = d;
					row[at] = u8(j);
					found = _min(found + 1, u32(lt_sgi_neighbours));
				}
			}
			built = true;
		}
		return table;
	}

	const Fvector CUBE_FACES[CROS_impl::NUM_FACES] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};

	// The box's centre and half axes in the world.
	void box_frame(const Fmatrix& xform, const Fbox& box, Fvector& centre, Fvector axes[3])
	{
		Fvector local_centre, half;
		box.getcenter(local_centre);
		xform.transform_tiny(centre, local_centre);
		box.getradius(half);
		axes[0].mul(xform.i, half.x);
		axes[1].mul(xform.j, half.y);
		axes[2].mul(xform.k, half.z);
	}

	u64 cell_key(int x, int y, int z)
	{
		return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
	}

	Ivector3 point_cell(const Fvector& p)
	{
		return {iFloor(p.x / POINT_CELL), iFloor(p.y / POINT_CELL), iFloor(p.z / POINT_CELL)};
	}

	// A sky visibility V as L1 incident radiance that gives V at every normal (sh_visibility).
	void scalar_sky(float V, float L[4])
	{
		L[0] = V / SH_Y0;
		L[1] = L[2] = L[3] = 0.f;
	}

	const Fvector WHITE = {1.f, 1.f, 1.f};
}

bool CSgi::DynamicOn() const
{
	return m_gpu_ready && ps_r__sgi && ps_r__sgi_dynamic && m_sky_up > 0.f && RImplementation.Target &&
		RImplementation.Target->sgi_available();
}

bool CSgi::DynamicBaked(IRender_Sector* sector, const Fvector& p) const
{
	if (!m_gpu_ready || !g_pGameLevel)
		return false;
	if (!ps_r__sgi_dynamic_outdoor && (!sector || !m_outdoor || sector == m_outdoor))
		return false;
	return InBakedBox(p);
}

bool CSgi::InBakedBox(const Fvector& p) const
{
	const float B = float(sgi::BRICK_DIM) * m_data.spacing;
	const Ivector3 b = {iFloor(p.x / B), iFloor(p.y / B), iFloor(p.z / B)};
	for (const sgi::BrickRange& r : m_data.boxes)
		if (r.Contains(b))
			return true;
	return false;
}

u16 CSgi::SectorAt(const Fvector& p) const
{
	const int index = RImplementation.translateSector(RImplementation.detectSector(p));
	return index >= 0 ? u16(index) : u16(-1);
}

namespace
{
	// Solid angle of the triangle v seen from p (Van Oosterom and Strackee).
	float solid_angle(const Fvector& p, const Fvector* v)
	{
		Fvector a, b, c, bc;
		a.sub(v[0], p);
		b.sub(v[1], p);
		c.sub(v[2], p);
		const float la = a.magnitude(), lb = b.magnitude(), lc = c.magnitude();
		bc.crossproduct(b, c);
		const float num = _abs(a.dotproduct(bc));
		const float den = la * lb * lc + a.dotproduct(b) * lc + a.dotproduct(c) * lb + b.dotproduct(c) * la;
		return 2.f * atan2f(num, den);
	}

	// Distance along the ray o + t d to the triangle v, if it crosses it at t > 0 (Moller and Trumbore).
	bool ray_triangle(const Fvector& o, const Fvector& d, const Fvector* v, float& t)
	{
		Fvector e1, e2, pv, tv, qv;
		e1.sub(v[1], v[0]);
		e2.sub(v[2], v[0]);
		pv.crossproduct(d, e2);
		const float det = e1.dotproduct(pv);
		if (_abs(det) < 1e-12f)
			return false;
		const float inv = 1.f / det;
		tv.sub(o, v[0]);
		const float u = tv.dotproduct(pv) * inv;
		if (u < 0.f || u > 1.f)
			return false;
		qv.crossproduct(tv, e1);
		const float w = d.dotproduct(qv) * inv;
		if (w < 0.f || u + w > 1.f)
			return false;
		t = e2.dotproduct(qv) * inv;
		return t > 0.f;
	}

	// Distance from p to the portal's (convex) polygon.
	float portal_distance(CPortal& P, const Fvector& p)
	{
		svector<Fvector, 8>& poly = P.getPoly();
		const u32 n = u32(poly.size());
		u32 inside = 0;
		for (u32 i = 0; i < n; ++i)
		{
			Fvector e, w, c;
			e.sub(poly[(i + 1) % n], poly[i]);
			w.sub(p, poly[i]);
			c.crossproduct(e, w);
			if (c.dotproduct(P.P.n) >= 0.f)
				inside++;
		}
		if (inside == n || inside == 0)
			return _abs(P.P.classify(p));
		float best = flt_max;
		for (u32 i = 0; i < n; ++i)
		{
			Fvector e, w, q;
			e.sub(poly[(i + 1) % n], poly[i]);
			w.sub(p, poly[i]);
			const float len = e.square_magnitude();
			const float t = len > 0.f ? clampr(w.dotproduct(e) / len, 0.f, 1.f) : 0.f;
			q.mad(poly[i], e, t);
			best = _min(best, q.distance_to(p));
		}
		return best;
	}

	float triangle_area(const Fvector* v)
	{
		Fvector e1, e2, c;
		e1.sub(v[1], v[0]);
		e2.sub(v[2], v[0]);
		c.crossproduct(e1, e2);
		return .5f * c.magnitude();
	}
}

void CSgi::BuildOpenings()
{
	m_openings.clear();
	m_openings.resize(RImplementation.Sectors.size());
	m_sector_portals.clear();
	m_sector_portals.resize(RImplementation.Sectors.size());
	for (u32 pi = 0; pi < RImplementation.Portals.size(); ++pi)
	{
		CPortal* P = (CPortal*)RImplementation.Portals[pi];
		if (P->getPoly().size() < 3)
			continue;
		for (CSector* S : {P->Front(), P->Back()})
			if (S)
				m_sector_portals[RImplementation.translateSector(S)].push_back(pi);
	}
	u32 portals = 0, sectors = 0, left = 0;
	for (u32 s = 0; s < m_openings.size(); ++s)
	{
		SectorOpenings& O = m_openings[s];
		O.portals = 0;
		if (s == m_outdoor_index)
			continue;
		IRender_Sector* sector = RImplementation.Sectors[s];
		for (u32 pi : m_sector_portals[s])
		{
			CPortal* P = (CPortal*)RImplementation.Portals[pi];
			svector<Fvector, 8>& poly = P->getPoly();
			const u32 tris = u32(poly.size()) - 2;
			if (O.portal_tris.size() + tris > u32(lt_sgi_openings))
			{
				left++;
				continue;
			}
			for (u32 k = 0; k < tris; ++k)
				O.portal_tris.push_back({{poly[0], poly[k + 1], poly[k + 2]}, O.portals});
			O.level_portal.push_back(pi);
			O.side.push_back((IRender_Sector*)P->Front() == sector ? 0u : 1u);
			O.portals++;
		}
		portals += O.portals;
		sectors += O.portals ? 1 : 0;
	}
	Msg("* SGI: openings: %u portals of %u indoor sectors", portals, sectors);
	if (left)
		Msg("~ SGI: openings: %u portals left out, beyond %u parts in their sector", left, u32(lt_sgi_openings));
	MapOpeningLight();
}

float CSgi::OpeningBrightness(u32 sector, u32 p) const
{
	const SectorOpenings& O = m_openings[sector];
	CPortal& P = *(CPortal*)RImplementation.Portals[O.level_portal[p]];
	if (O.light[p] != u32(-1))
	{
		// Into the front sector the light travels along the plane's normal.
		Fvector in = P.P.n;
		if (O.side[p])
			in.invert();
		auto at = [&in](const float c[4]) { return _max(c[0] + c[1] * in.x + c[2] * in.y + c[3] * in.z, 0.f); };
		const sgi::OpeningLight& o = m_data.openings[O.light[p]];
		float sun = 0.f;
		for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
			sun += at(o.sun[h]);
		return at(o.sky) + OPENING_SUN_WEIGHT * sun / float(sgi::SUN_HOURS);
	}
	CSector* other = P.getSector((CSector*)RImplementation.Sectors[sector]);
	return other && u32(RImplementation.translateSector(other)) == u32(m_outdoor_index) ? OPENING_OUTDOOR_GUESS
	                                                                                    : OPENING_INDOOR_GUESS;
}

void CSgi::SplitOpenings()
{
	u32 parts = 0;
	for (u32 s = 0; s < m_openings.size(); ++s)
	{
		SectorOpenings& O = m_openings[s];
		O.parts.clear();
		if (!O.portals)
			continue;
		xr_vector<u32> tris(O.portals, 0), split(O.portals, 1);
		xr_vector<float> importance(O.portals, 0.f);
		u32 used = 0;
		for (const OpeningTri& T : O.portal_tris)
		{
			tris[T.portal]++;
			importance[T.portal] += triangle_area(T.v);
			used++;
		}
		for (u32 p = 0; p < O.portals; ++p)
			importance[p] *= OpeningBrightness(s, p);
		// One finer split at a time, to the portal with the most importance per part, while it fits.
		for (;;)
		{
			u32 best = u32(-1);
			float best_value = 0.f;
			for (u32 p = 0; p < O.portals; ++p)
			{
				if (split[p] >= OPENING_SPLIT || used + tris[p] * (2 * split[p] + 1) > u32(lt_sgi_openings))
					continue;
				const float value = importance[p] / float(tris[p] * split[p] * split[p]);
				if (value > best_value)
				{
					best = p;
					best_value = value;
				}
			}
			if (best == u32(-1))
				break;
			used += tris[best] * (2 * split[best] + 1);
			split[best]++;
		}
		for (const OpeningTri& T : O.portal_tris)
		{
			const u32 L = split[T.portal];
			// The triangle's points a + (b - a) i / L + (c - a) j / L, i + j <= L, make L^2 equal triangles.
			auto at = [&](u32 i, u32 j)
			{
				Fvector q = T.v[0];
				q.mad(Fvector().sub(T.v[1], T.v[0]), float(i) / float(L));
				q.mad(Fvector().sub(T.v[2], T.v[0]), float(j) / float(L));
				return q;
			};
			for (u32 i = 0; i < L; ++i)
				for (u32 j = 0; i + j < L; ++j)
				{
					O.parts.push_back({{at(i, j), at(i + 1, j), at(i, j + 1)}, T.portal});
					if (i + j + 1 < L)
						O.parts.push_back({{at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)}, T.portal});
				}
		}
		parts += u32(O.parts.size());
	}
	m_openings_version++;
	Msg("* SGI: openings: %u parts, shared out by portal area and brightness", parts);
}

CSgi::Own CSgi::OwnSectors(u16 sector, const Fvector& p) const
{
	Own o;
	o.sector = sector;
	o.outdoor = sector >= m_sector_portals.size() || sector == m_outdoor_index;
	o.count = 0;
	if (sector >= m_sector_portals.size())
		return o;
	CSector* here = (CSector*)RImplementation.Sectors[sector];
	for (u32 pi : m_sector_portals[sector])
	{
		CPortal* P = (CPortal*)RImplementation.Portals[pi];
		if (p.distance_to(P->S.P) - P->S.R >= OPENING_BAND)
			continue;
		const float w = 1.f - portal_distance(*P, p) / OPENING_BAND;
		CSector* there = P->getSector(here);
		if (w <= 0.f || !there || there == here)
			continue;
		const u16 s = u16(RImplementation.translateSector(there));
		u32 k = 0;
		while (k < o.count && o.sectors[k] != s)
			++k;
		if (k < o.count)
			o.weights[k] = _max(o.weights[k], w);
		else if (o.count < 8)
		{
			o.sectors[o.count] = s;
			o.weights[o.count++] = w;
		}
	}
	return o;
}

const CSgi::SunPatch* CSgi::Patches(u16 sector) const
{
	if (sector >= m_openings.size() || m_openings[sector].parts.empty())
		return nullptr;
	const SectorOpenings& O = m_openings[sector];
	Fvector to_sun;
	const bool sun = ToSun(to_sun) && to_sun.y > 0.f;
	if (O.patch_version == m_openings_version && O.patches.size() == O.parts.size() &&
		(sun ? O.patch_sun.dotproduct(to_sun) >= PATCH_SUN_COS : O.patch_sun.square_magnitude() == 0.f))
		return O.patches.data();
	O.patch_version = m_openings_version;
	O.patch_sun = sun ? to_sun : Fvector().set(0.f, 0.f, 0.f);
	O.patches.resize(O.parts.size());
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	Fvector into;
	into.invert(to_sun);
	for (u32 j = 0; j < O.parts.size(); ++j)
	{
		SunPatch& P = O.patches[j];
		P.valid = false;
		if (!sun)
			continue;
		// The sun shines into the sector through the part and reaches it from outside.
		const OpeningTri& T = O.parts[j];
		Fvector out = ((CPortal*)RImplementation.Portals[O.level_portal[T.portal]])->P.n;
		if (O.side[T.portal] == 0)
			out.invert();
		if (out.dotproduct(to_sun) <= 0.f)
			continue;
		Fvector c, o;
		c.add(T.v[0], T.v[1]).add(T.v[2]).div(3.f);
		o.mad(c, out, PATCH_LIFT);
		u32 tri;
		float t;
		if (TraceCform(o, to_sun, DYN_SUN_RANGE, tri, t))
			continue;
		bool flat = true;
		for (u32 k = 0; k < 3 && flat; ++k)
		{
			Fvector s, n;
			s.mad(T.v[k], out, -PATCH_LIFT);
			if (!TraceCform(s, into, DYN_RANGE, tri, t))
			{
				flat = false;
				break;
			}
			P.v[k].mad(s, into, t);
			n.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
			if (k == 0)
				P.n = n;
			else if (n.dotproduct(P.n) < PATCH_PLANE_COS ||
				_abs(P.n.dotproduct(Fvector().sub(P.v[k], P.v[0]))) > PATCH_PLANE_GAP)
				flat = false;
		}
		if (!flat || P.n.dotproduct(to_sun) <= 0.f)
			continue;
		P.cos = P.n.dotproduct(to_sun);
		Fvector q;
		q.add(P.v[0], P.v[1]).add(P.v[2]).div(3.f);
		P.albedo = AlbedoAt(q, P.n);
		P.rho = sgi::Luminance(P.albedo);
		P.valid = true;
	}
	return O.patches.data();
}

bool CSgi::PatchSeen(const Fvector& p, const SunPatch& patch) const
{
	Fvector c, dir;
	c.add(patch.v[0], patch.v[1]).add(patch.v[2]).div(3.f);
	dir.sub(c, p);
	const float d = dir.magnitude();
	if (d <= PATCH_REACH)
		return true;
	dir.div(d);
	if (dir.dotproduct(patch.n) >= 0.f)
		return false;
	u32 tri;
	float t;
	return !TraceCform(p, dir, d, tri, t) || t >= d - PATCH_REACH;
}

void CSgi::GatherPatch(SgiGather& g, const SunPatch& patch, const Fvector& from, const GatherSun& sun, float weight,
                       bool log, u32 index) const
{
	Fvector c, dir;
	c.add(patch.v[0], patch.v[1]).add(patch.v[2]).div(3.f);
	dir.sub(c, from);
	const float d = dir.magnitude();
	if (d < 1e-3f)
		return;
	dir.div(d);
	if (dir.dotproduct(patch.n) >= 0.f)
		return;
	const float w = weight * solid_angle(from, patch.v) * (float(lt_sgi_dirs) / (4.f * PI));
	const float L = sun.weight * patch.cos;
	const float in_V = patch.rho * L;
	Fvector in_C;
	in_C.mul(patch.albedo, L);
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		const float cosine = w * dir.dotproduct(CUBE_FACES[f]);
		if (cosine <= 0.f)
			continue;
		SgiGather::Face& F = g.faces[f];
		F.gV += cosine * in_V;
		F.gS += cosine * in_V;
		F.gC.mad(in_C, cosine);
	}
	if (log)
		Msg("  sun patch %u at %.2f m, dir %5.2f %5.2f %5.2f: as %.4f rays, brings %.5f (albedo %.3f, sun cosine %.2f)",
		    index, d, dir.x, dir.y, dir.z, w, in_V, patch.rho, patch.cos);
}

void CSgi::MapOpeningLight()
{
	std::unordered_map<u64, u32> records;
	for (u32 i = 0; i < m_data.openings.size(); ++i)
		records[u64(m_data.openings[i].portal) << 1 | m_data.openings[i].side] = i;
	u32 sides = 0, matched = 0, moved = 0;
	for (SectorOpenings& O : m_openings)
	{
		O.light.assign(O.portals, u32(-1));
		for (u32 p = 0; p < O.portals; ++p)
		{
			sides++;
			const auto it = records.find(u64(O.level_portal[p]) << 1 | O.side[p]);
			if (it == records.end())
				continue;
			svector<Fvector, 8>& poly = ((CPortal*)RImplementation.Portals[O.level_portal[p]])->getPoly();
			Fvector centre = {0.f, 0.f, 0.f};
			for (const Fvector& v : poly)
				centre.add(v);
			centre.div(float(poly.size()));
			if (centre.distance_to(m_data.openings[it->second].centre) > OPENING_CENTRE_TOLERANCE)
			{
				moved++;
				continue;
			}
			O.light[p] = it->second;
			matched++;
		}
	}
	if (!m_data.openings.empty())
	{
		Msg("* SGI: opening light: %u of %u sampled portal sides baked", matched, sides);
		if (moved)
			Msg("! SGI: opening light: %u portals lie elsewhere than baked; r__sgi_bake_openings bakes them again", moved);
	}
	SplitOpenings();
}

bool CSgi::OpeningRadiance(const SgiRay& r, const Fvector& from, const Fvector& dir, const Fvector* to_sun,
                           const bool* sun_up, float& sky, float* sun, Fvector& sky_rgb, Fvector& sun_rgb) const
{
	sky = 0.f;
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		sun[h] = 0.f;
	sky_rgb.set(0.f, 0.f, 0.f);
	sun_rgb.set(0.f, 0.f, 0.f);
	switch (r.kind)
	{
	case SgiRay::MATCHED:
	case SgiRay::POINTS:
	{
		// As GatherRay: the albedo of the light the hit receives, the sun falling on it from each hour's shadow ray.
		const float rho = sgi::Luminance(r.albedo);
		const float V = sh_visibility(r.sky, r.n);
		sky = rho * V;
		sky_rgb.mul(r.sky_colour, V).mul(r.albedo);
		Fvector q, o;
		q.mad(from, dir, r.dist);
		o.mad(q, r.n, DYN_SUN_LIFT);
		float bounced = 0.f, direct = 0.f;
		for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		{
			const float c = r.n.dotproduct(to_sun[h]);
			u32 tri;
			float t;
			const float falling = sun_up[h] && c > 0.f && !TraceCform(o, to_sun[h], DYN_SUN_RANGE, tri, t) ? c : 0.f;
			sun[h] = rho * (r.sun[h] + falling);
			bounced += r.sun[h];
			direct += falling;
		}
		// As GatherRay: the bounced sun in the samples' chroma of it, the sun falling on the hit white.
		sun_rgb.mul(r.sun_colour, bounced).add(Fvector().set(direct, direct, direct)).mul(r.albedo);
		return true;
	}
	case SgiRay::ESCAPE:
		sky = (dir.y > DYN_HORIZON ? 1.f : dir.y >= -DYN_HORIZON ? .5f : 0.f) * r.sky_pass;
		sky_rgb.set(sky, sky, sky);
		return true;
	case SgiRay::OUTDOOR:
	{
		const float open = (1.f + r.n.y) * .5f;
		sky = sgi::Luminance(r.albedo) * open;
		sky_rgb.mul(r.albedo, open);
		return true;
	}
	default:
		return false;
	}
}

u32 CSgi::Openings(u16 sector) const
{
	return sector < m_openings.size() ? u32(m_openings[sector].parts.size()) : 0;
}

void CSgi::OpeningPart(u16 sector, u32 j, const Fvector& p, Fvector& dir, float& weight, u32& portal) const
{
	const OpeningTri& T = m_openings[sector].parts[j];
	Fvector centre;
	centre.add(T.v[0], T.v[1]).add(T.v[2]).div(3.f);
	dir.sub(centre, p).normalize_safe();
	weight = solid_angle(p, T.v) * (float(lt_sgi_dirs) / (4.f * PI));
	portal = T.portal;
}

u16 CSgi::OpeningPortal(u16 sector, const Fvector& p, const Fvector& dir, const SgiRay& r) const
{
	if (sector >= m_openings.size())
		return u16(-1);
	float nearest = r.kind == SgiRay::ESCAPE ? DYN_RANGE : r.dist;
	u16 portal = u16(-1);
	for (const OpeningTri& T : m_openings[sector].portal_tris)
	{
		float t;
		if (ray_triangle(p, dir, T.v, t) && t < nearest)
		{
			nearest = t;
			portal = u16(T.portal);
		}
	}
	return portal;
}

float CSgi::FallbackAlbedo() const
{
	return powf(m_data.albedo > 0.f ? m_data.albedo : .3f, sgi::COLOUR_GAMMA);
}

bool CSgi::TraceCform(const Fvector& from, const Fvector& dir, float range, u32& tri, float& t) const
{
	CDB::MODEL* model = g_pGameLevel->ObjectSpace.GetStaticModel();
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	auto see_through = [](const CDB::TRI& T)
	{
		const SGameMtl* mtl = GMLib.GetMaterialByIdx(u16(T.material));
		return T.suppress_shadows || (mtl && (mtl->Flags.test(SGameMtl::flPassable) ||
			mtl->Flags.test(SGameMtl::flActorObstacle) || mtl->fVisTransparencyFactor >= DYN_SEE_THROUGH));
	};
	auto facing = [&](const CDB::TRI& T)
	{
		Fvector n;
		n.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
		return n.dotproduct(dir) < 0.f;
	};
	m_collider.ray_options(CDB::OPT_ONLYNEAREST);
	Fvector o = from;
	float travelled = 0.f;
	for (u32 layer = 0; layer < DYN_LAYERS && travelled < range; ++layer)
	{
		m_collider.ray_query(model, o, dir, range - travelled);
		if (!m_collider.r_count())
			return false;
		const u32 id = u32(m_collider.r_begin()->id);
		const float at = m_collider.r_begin()->range;
		const CDB::TRI& T = tris[id];
		if (!see_through(T))
		{
			tri = id;
			t = travelled + at;
			// Some cform (terrain in places) has coplanar twins facing both ways, and the nearest hit is either: the twin
			// facing the ray is the surface it meets.
			if (!facing(T))
			{
				Fvector before;
				before.mad(o, dir, at - DYN_TWIN);
				m_collider.ray_options(0);
				m_collider.ray_query(model, before, dir, 2.f * DYN_TWIN);
				for (const CDB::RESULT* r = m_collider.r_begin(); r != m_collider.r_end(); ++r)
				{
					const CDB::TRI& U = tris[r->id];
					if (facing(U) && !see_through(U))
					{
						tri = u32(r->id);
						t = travelled + at - DYN_TWIN + r->range;
						m_dyn.twins++;
						break;
					}
				}
				m_collider.ray_options(CDB::OPT_ONLYNEAREST);
			}
			return true;
		}
		m_dyn.see_through++;
		const float step = at + DYN_STEP;
		o.mad(dir, step);
		travelled += step;
	}
	return false;
}

bool CSgi::LookupHit(const Fvector& q, const Fvector& n, SgiRay& ray, bool log) const
{
	using namespace sgi;
	const float c = m_data.spacing;
	const Ivector3 base = {iFloor(q.x / c), iFloor(q.y / c), iFloor(q.z / c)};
	const Fvector f = {q.x / c - float(base.x), q.y / c - float(base.y), q.z / c - float(base.z)};
	float W = 0.f, sky[4] = {0, 0, 0, 0}, sun[SUN_HOURS];
	for (float& x : sun)
		x = 0.f;
	Fvector normal = {0.f, 0.f, 0.f}, sky_colour = {0.f, 0.f, 0.f}, sun_colour = {0.f, 0.f, 0.f};
	for (u32 corner = 0; corner < 8; ++corner)
	{
		const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
		const float w = (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
		if (w <= 0.f)
			continue;
		const Ivector3 l = {base.x + ox, base.y + oy, base.z + oz};
		const Brick* brick;
		u32 first, count;
		if (!PointSamples(l, brick, first, count))
			continue;
		Fvector rel;
		rel.set(q.x - float(l.x) * c, q.y - float(l.y) * c, q.z - float(l.z) * c);
		// The nearest slab among the samples facing the hit's way; the normal only breaks ties.
		const Sample* best = nullptr;
		Fvector best_n;
		float best_dot = 0.f, best_off = 0.f;
		if (log)
			Msg("  corner %u (weight %.3f): %u samples", corner, w, u32(count));
		for (u32 k = first; k < first + count; ++k)
		{
			const Sample& s = brick->samples[k];
			const Fvector sn = UnpackNormal(s.normal);
			const float d = sn.dotproduct(n);
			const float offset = PlaneOffset(s.plane, c);
			const float below = -float((s.plane >> 16) & 0xFF) * .001f, above = float(s.plane >> 24) * .001f;
			const float dist = sn.dotproduct(rel) - offset;
			const float off = _max(_max(below - dist, dist - above), 0.f);
			const bool in_region = InRegion(s.region, SampleAxis(s.normal), rel, c, DYN_PLANE_TOLERANCE);
			const bool candidate = d >= DYN_LOOKUP_COS && off <= DYN_PLANE_TOLERANCE && in_region;
			bool covered = false;
			if (candidate && off > DYN_COVER_OFF)
			{
				Fvector dir = sn, from;
				if (dist > 0.f)
					dir.invert();
				from.mad(q, dir, DYN_COVER_START);
				u32 tri;
				float t;
				covered = TraceCform(from, dir, _abs(dist) + DYN_COVER_PAST - DYN_COVER_START, tri, t);
			}
			if (log)
			{
				float L[4];
				UnpackSky(s.light, L);
				Msg("    %2u: normal %5.2f %5.2f %5.2f (cos %.3f), %.3f m off its slab%s%s, sky V %.5f", k - first, sn.x,
				    sn.y, sn.z, d, off, in_region ? "" : ", outside its region", covered ? ", cform between" : "",
				    sh_visibility(L, sn));
			}
			if (!candidate || covered)
				continue;
			if (best && (off > best_off || (off == best_off && d <= best_dot)))
				continue;
			best = &s;
			best_n = sn;
			best_dot = d;
			best_off = off;
		}
		if (log && best)
			Msg("    taken: %u", u32(best - &brick->samples[first]));
		if (!best)
			continue;
		W += w;
		normal.mad(best_n, w);
		float L[4];
		UnpackSky(best->light, L);
		for (u32 k = 0; k < 4; ++k)
			sky[k] += w * L[k];
		for (u32 h = 0; h < SUN_HOURS; ++h)
			sun[h] += w * UnpackSun(m_data.encoding, best->sun, best->info, h);
		sky_colour.mad(UnpackColour(m_data.encoding, best->colour, false), w);
		sun_colour.mad(UnpackColour(m_data.encoding, best->colour, true), w);
	}
	if (W <= 0.f)
		return false;
	ray.sky_colour.div(sky_colour, W);
	ray.sun_colour.div(sun_colour, W);
	ray.n = normal.normalize_safe();
	for (u32 k = 0; k < 4; ++k)
		ray.sky[k] = sky[k] / W;
	for (u32 h = 0; h < SUN_HOURS; ++h)
		ray.sun[h] = sun[h] / W;
	return true;
}

void CSgi::BuildPointIndex()
{
	CTimerBase timer;
	timer.Start();
	m_point_cells.clear();
	m_point_refs.clear();
	m_point_texel_first.assign(1, 0);
	for (const sgi::TexelMap& m : m_data.texels)
		m_point_texel_first.push_back(m_point_texel_first.back() + u32(m.texels.size()));
	const u32 texels = m_point_texel_first.back();
	m_point_collapsed_first.assign(1, texels + u32(m_point_vertices.size()));
	for (const sgi::CollapsedMesh& m : m_data.collapsed)
		m_point_collapsed_first.push_back(m_point_collapsed_first.back() + u32(m.positions.size()));
	// fn(point number, position) for every baked texel and vertex.
	auto each = [&](auto&& fn)
	{
		for (u32 k = 0; k < m_data.texels.size(); ++k)
		{
			const sgi::TexelMap& m = m_data.texels[k];
			for (u32 i = 0; i < m.texels.size(); ++i)
				if ((m.texels[i].info >> 16) & 0xFF)
					fn(m_point_texel_first[k] + i, sgi::UnpackPoint(m.bounds, m.texels[i].point));
		}
		for (u32 i = 0; i < m_point_vertices.size(); ++i)
			fn(texels + i, m_point_vertices[i].p);
		for (u32 k = 0; k < m_data.collapsed.size(); ++k)
		{
			const sgi::CollapsedMesh& m = m_data.collapsed[k];
			for (u32 i = 0; i < m.positions.size(); ++i)
				if (m.lights[i].info & 0xFF)
					fn(m_point_collapsed_first[k] + i, m.positions[i]);
		}
	};
	auto key = [](const Fvector& p)
	{
		const Ivector3 c = point_cell(p);
		return cell_key(c.x, c.y, c.z);
	};
	each([&](u32, const Fvector& p) { m_point_cells[key(p)].count++; });
	u32 next = 0;
	for (auto& c : m_point_cells)
	{
		c.second.first = next;
		next += c.second.count;
		c.second.count = 0;
	}
	m_point_refs.resize(next);
	each([&](u32 ref, const Fvector& p)
	{
		PointCell& c = m_point_cells[key(p)];
		m_point_refs[c.first + c.count++] = ref;
	});
	m_point_build_ms = float(timer.GetElapsed_sec() * 1000.f);
}

void CSgi::ReleasePointIndex()
{
	m_point_cells.clear();
	m_point_refs.clear();
	m_point_texel_first.clear();
	m_point_collapsed_first.clear();
	m_point_vertices.clear();
}

bool CSgi::PointCollapsed(u32 ref, u32& mesh, u32& index) const
{
	if (ref < m_point_collapsed_first.front())
		return false;
	mesh = u32(std::upper_bound(m_point_collapsed_first.begin(), m_point_collapsed_first.end(), ref) -
		m_point_collapsed_first.begin()) - 1;
	index = ref - m_point_collapsed_first[mesh];
	return true;
}

void CSgi::PointAt(u32 ref, Fvector& p, Fvector& n) const
{
	const u32 texels = m_point_texel_first.back();
	u32 mesh, index;
	if (PointCollapsed(ref, mesh, index))
	{
		const sgi::CollapsedMesh& m = m_data.collapsed[mesh];
		p = m.positions[index];
		n = sgi::UnpackNormal8(m.normals[index]);
		return;
	}
	if (ref >= texels)
	{
		const PointVertex& v = m_point_vertices[ref - texels];
		p = v.p;
		n = v.n;
		return;
	}
	const u32 map = u32(std::upper_bound(m_point_texel_first.begin(), m_point_texel_first.end(), ref) -
		m_point_texel_first.begin()) - 1;
	const sgi::TexelMap& m = m_data.texels[map];
	const sgi::TexelLight& t = m.texels[ref - m_point_texel_first[map]];
	p = sgi::UnpackPoint(m.bounds, t.point);
	n = sgi::UnpackNormal8(t.normal);
}

void CSgi::PointLight(u32 ref, const Fvector& p, const Fvector& n, float& sky, float* sun, Fvector& sky_colour,
                      Fvector& sun_colour) const
{
	const sgi::Encoding& enc = m_data.encoding;
	const u32 texels = m_point_texel_first.back();
	if (ref >= texels)
	{
		const sgi::VertexLight* vl;
		u32 mesh, index;
		if (PointCollapsed(ref, mesh, index))
			vl = &m_data.collapsed[mesh].lights[index];
		else
		{
			const PointVertex& v = m_point_vertices[ref - texels];
			vl = &m_data.vertices[v.range].lights[v.index];
		}
		const sgi::VertexLight& l = *vl;
		sky = l.sky;
		for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
			sun[h] = sgi::UnpackSun(enc, l.sun, l.info, h);
		sky_colour = sgi::UnpackColour(enc, l.colour, false);
		sun_colour = sgi::UnpackColour(enc, l.colour, true);
		return;
	}
	const u32 map = u32(std::upper_bound(m_point_texel_first.begin(), m_point_texel_first.end(), ref) -
		m_point_texel_first.begin()) - 1;
	const sgi::TexelLight& l = m_data.texels[map].texels[ref - m_point_texel_first[map]];
	sky = sgi::HalfToFloat(u16(l.info));
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		sun[h] = sgi::UnpackSun(enc, l.sun, l.info, h);
	// Texels carry no colour: the colour grid's bounced light, white for the share straight from the sky (as
	// sgi_colour_tint).
	Fvector bounced_sky, bounced_sun;
	float Vb;
	if (ColourBounce(p, n, bounced_sky, bounced_sun, Vb))
	{
		sky_colour.lerp(WHITE, bounced_sky, sky > Vb ? Vb / sky : 1.f);
		sun_colour = bounced_sun;
	}
	else
	{
		sky_colour = WHITE;
		sun_colour = WHITE;
	}
}

template <class Fn>
void CSgi::VisitPoints(const Fbox& box, Fn&& fn) const
{
	if (m_point_refs.empty())
		return;
	const Ivector3 lo = point_cell(box.min), hi = point_cell(box.max);
	for (int x = lo.x; x <= hi.x; ++x)
		for (int y = lo.y; y <= hi.y; ++y)
			for (int z = lo.z; z <= hi.z; ++z)
			{
				const auto it = m_point_cells.find(cell_key(x, y, z));
				if (it == m_point_cells.end())
					continue;
				m_dyn.points_visited += it->second.count;
				for (u32 k = 0; k < it->second.count; ++k)
				{
					const u32 ref = m_point_refs[it->second.first + k];
					Fvector p, n;
					PointAt(ref, p, n);
					if (box.contains(p))
						fn(ref, p, n);
				}
			}
}

bool CSgi::LookupPoints(const Fvector& q, const Fvector& n, SgiRay& ray, bool log) const
{
	struct Near
	{
		u32 ref;
		float d2;
		Fvector p, n;
	};
	Near best[POINT_TAKE];
	u32 found = 0;
	m_dyn.point_lookups++;
	// Whether the point lies in sight of the hit along its surface: no cform between them, both lifted off it by the
	// plane tolerance (a coplanar surface past a wall's corner, outside, is not the hit's).
	Fvector from;
	from.mad(q, n, DYN_PLANE_TOLERANCE);
	auto in_sight = [&](const Fvector& p)
	{
		Fvector to, dir;
		to.mad(p, n, DYN_PLANE_TOLERANCE);
		dir.sub(to, from);
		const float len = dir.magnitude();
		if (len < 1e-4f)
			return true;
		dir.div(len);
		u32 tri;
		float t;
		return !TraceCform(from, dir, len, tri, t);
	};
	auto search = [&](float radius)
	{
		Fbox reach;
		reach.set(q, q);
		reach.grow(radius);
		VisitPoints(reach, [&](u32 ref, const Fvector& p, const Fvector& pn)
		{
			if (pn.dotproduct(n) < DYN_LOOKUP_COS)
				return;
			Fvector d;
			d.sub(p, q);
			const float d2 = d.square_magnitude();
			if (_abs(n.dotproduct(d)) > DYN_PLANE_TOLERANCE || d2 > radius * radius)
				return;
			if (found == POINT_TAKE && d2 >= best[found - 1].d2)
				return;
			if (!in_sight(p))
			{
				m_dyn.points_hidden++;
				return;
			}
			u32 slot = found < POINT_TAKE ? found++ : found - 1;
			for (; slot > 0 && best[slot - 1].d2 > d2; --slot)
				best[slot] = best[slot - 1];
			best[slot] = {ref, d2, p, pn};
		});
	};
	search(POINT_NEAR);
	if (!found)
	{
		m_dyn.point_wide++;
		search(POINT_RADIUS);
	}
	if (!found)
		return false;
	float W = 0.f, V = 0.f, sun[sgi::SUN_HOURS] = {};
	Fvector normal = {0.f, 0.f, 0.f}, sky_colour = {0.f, 0.f, 0.f}, sun_colour = {0.f, 0.f, 0.f};
	for (u32 i = 0; i < found; ++i)
	{
		const float w = 1.f / (best[i].d2 + POINT_SOFT);
		float pv, ps[sgi::SUN_HOURS];
		Fvector pc_sky, pc_sun;
		PointLight(best[i].ref, best[i].p, best[i].n, pv, ps, pc_sky, pc_sun);
		if (log)
		{
			u32 mesh, index;
			LPCSTR kind = PointCollapsed(best[i].ref, mesh, index) ? "collapsed chart vertex"
				: best[i].ref >= m_point_texel_first.back() ? "vertex" : "texel";
			Msg("    point %u (%s) at %.3f %.3f %.3f, %.2f m off, normal %5.2f %5.2f %5.2f, sky V %.5f", i, kind,
			    best[i].p.x, best[i].p.y, best[i].p.z, _sqrt(best[i].d2), best[i].n.x, best[i].n.y, best[i].n.z, pv);
		}
		W += w;
		V += w * pv;
		normal.mad(best[i].n, w);
		for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
			sun[h] += w * ps[h];
		sky_colour.mad(pc_sky, w);
		sun_colour.mad(pc_sun, w);
	}
	ray.n = normal.normalize_safe();
	scalar_sky(V / W, ray.sky);
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		ray.sun[h] = sun[h] / W;
	ray.sky_colour.div(sky_colour, W);
	ray.sun_colour.div(sun_colour, W);
	return true;
}

void CSgi::BuildColourIndex()
{
	m_colour_index.clear();
	m_colour_first.clear();
	const sgi::ColourGrid& g = m_data.colour;
	if (g.cell <= 0.f)
		return;
	m_colour_first.resize(g.blocks.size() * sgi::COLOUR_AXES);
	u32 next = 0;
	for (u32 i = 0; i < g.blocks.size(); ++i)
	{
		const sgi::ColourBlock& b = g.blocks[i];
		m_colour_index.emplace(cell_key(b.coord.x, b.coord.y, b.coord.z), i);
		for (u32 a = 0; a < sgi::COLOUR_AXES; ++a)
		{
			m_colour_first[size_t(i) * sgi::COLOUR_AXES + a] = next;
			next += sgi::BitCount(b.mask[a]);
		}
	}
}

const sgi::ColourEntry* CSgi::ColourEntryAt(const Ivector3& c, u32 axis) const
{
	const int D = int(sgi::COLOUR_BLOCK_DIM);
	const Ivector3 b = {sgi::FloorDiv(c.x, D), sgi::FloorDiv(c.y, D), sgi::FloorDiv(c.z, D)};
	const auto it = m_colour_index.find(cell_key(b.x, b.y, b.z));
	if (it == m_colour_index.end())
		return nullptr;
	const u64 mask = m_data.colour.blocks[it->second].mask[axis];
	const u32 bit = u32(c.x - b.x * D) + u32(c.y - b.y * D) * u32(D) + u32(c.z - b.z * D) * u32(D * D);
	if (!((mask >> bit) & 1))
		return nullptr;
	const u32 index = m_colour_first[size_t(it->second) * sgi::COLOUR_AXES + axis] +
		sgi::BitCount(mask & ((u64(1) << bit) - 1));
	return index < m_data.colour.entries.size() ? &m_data.colour.entries[index] : nullptr;
}

template <class Fn>
void CSgi::VisitColour(const Fvector& p, const Fvector& n, Fn&& fn) const
{
	const sgi::ColourGrid& g = m_data.colour;
	if (g.cell <= 0.f || m_colour_index.empty())
		return;
	const Fvector q = {p.x / g.cell - .5f, p.y / g.cell - .5f, p.z / g.cell - .5f};
	const Ivector3 c0 = {iFloor(q.x), iFloor(q.y), iFloor(q.z)};
	const Fvector f = {q.x - float(c0.x), q.y - float(c0.y), q.z - float(c0.z)};
	for (u32 k = 0; k < 3; ++k)
	{
		const float nk = (&n.x)[k];
		const float wa = nk * nk;
		if (wa < .01f)
			continue;
		const u32 axis = k * 2 + (nk < 0.f ? 1 : 0);
		for (u32 i = 0; i < 8; ++i)
		{
			const int ox = i & 1, oy = (i >> 1) & 1, oz = i >> 2;
			const float w = wa * (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
			if (w <= 0.f)
				continue;
			const sgi::ColourEntry* e = ColourEntryAt({c0.x + ox, c0.y + oy, c0.z + oz}, axis);
			if (e)
				fn(u32(e - g.entries.data()), w);
		}
	}
}

bool CSgi::ColourBounce(const Fvector& p, const Fvector& n, Fvector& sky, Fvector& sun, float& Vb) const
{
	float W = 0.f, V = 0.f;
	Fvector s = {0.f, 0.f, 0.f}, u = {0.f, 0.f, 0.f};
	VisitColour(p, n, [&](u32 index, float w)
	{
		const sgi::ColourEntry& e = m_data.colour.entries[index];
		s.mad(sgi::UnpackColour(m_data.encoding, e.colour, false), w);
		u.mad(sgi::UnpackColour(m_data.encoding, e.colour, true), w);
		V += w * sgi::HalfToFloat(u16(e.means));
		W += w;
	});
	if (W <= 0.f)
		return false;
	sky.div(s, W);
	sun.div(u, W);
	Vb = V / W;
	return true;
}

Fvector CSgi::AlbedoAt(const Fvector& p, const Fvector& n) const
{
	const float fallback = FallbackAlbedo();
	const xr_vector<u32>& albedo = m_data.colour.albedo;
	float W = 0.f;
	Fvector rgb = {0.f, 0.f, 0.f};
	if (!albedo.empty())
		VisitColour(p, n, [&](u32 index, float w)
		{
			if (!albedo[index])
				return;
			rgb.mad(sgi::UnpackAlbedo(albedo[index]), w);
			W += w;
		});
	if (W <= 0.f)
		return Fvector().set(fallback, fallback, fallback);
	return rgb.div(W);
}

void CSgi::BuildCanopyIndex()
{
	m_canopy_index.clear();
	m_canopy_first.clear();
	const sgi::CanopyGrid& g = m_data.canopy;
	if (g.cell <= 0.f)
		return;
	m_canopy_first.resize(g.blocks.size());
	u32 next = 0;
	for (u32 i = 0; i < g.blocks.size(); ++i)
	{
		const sgi::CanopyBlock& b = g.blocks[i];
		m_canopy_index.emplace(cell_key(b.coord.x, b.coord.y, b.coord.z), i);
		m_canopy_first[i] = next;
		next += sgi::BitCount(b.mask);
	}
}

float CSgi::SkyPass(const Fvector& p, const Fvector& d) const
{
	const sgi::CanopyGrid& g = m_data.canopy;
	if (g.cell <= 0.f || m_canopy_index.empty())
		return 1.f;
	const int D = int(sgi::COLOUR_BLOCK_DIM);
	const Fvector q = {p.x / g.cell - .5f, p.y / g.cell - .5f, p.z / g.cell - .5f};
	const Ivector3 c0 = {iFloor(q.x), iFloor(q.y), iFloor(q.z)};
	const Fvector f = {q.x - float(c0.x), q.y - float(c0.y), q.z - float(c0.z)};
	float W = 0.f, T = 0.f;
	for (u32 i = 0; i < 8; ++i)
	{
		const int ox = i & 1, oy = (i >> 1) & 1, oz = i >> 2;
		const float w = (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
		if (w <= 0.f)
			continue;
		const Ivector3 c = {c0.x + ox, c0.y + oy, c0.z + oz};
		const Ivector3 b = {sgi::FloorDiv(c.x, D), sgi::FloorDiv(c.y, D), sgi::FloorDiv(c.z, D)};
		const auto it = m_canopy_index.find(cell_key(b.x, b.y, b.z));
		if (it == m_canopy_index.end())
			continue;
		const u64 mask = g.blocks[it->second].mask;
		const u32 bit = u32(c.x - b.x * D) + u32(c.y - b.y * D) * u32(D) + u32(c.z - b.z * D) * u32(D * D);
		if (!((mask >> bit) & 1))
			continue;
		const u32 index = m_canopy_first[it->second] + sgi::BitCount(mask & ((u64(1) << bit) - 1));
		if (index >= g.entries.size())
			continue;
		T += w * sgi::CanopyTransmission(g.entries[index], d);
		W += w;
	}
	return W > 0.f ? T / W : 1.f;
}

void CSgi::LocalFaces(const Fmatrix& xform, const Fbox& box, SgiRay* faces) const
{
	using namespace sgi;
	const u64 start = CPU::QPC();
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
		faces[f].kind = SgiRay::ESCAPE;
	Fbox world;
	world.xform(box, xform);
	Fvector centre, axes[3];
	box_frame(xform, box, centre, axes);
	auto extent = [&](const Fvector& n)
	{
		return _abs(n.dotproduct(axes[0])) + _abs(n.dotproduct(axes[1])) + _abs(n.dotproduct(axes[2]));
	};
	const float c = m_data.spacing;
	Ivector3 lo = {0, 0, 0}, hi = {-1, -1, -1};
	if (c > 0.f && !m_data.bricks.empty())
	{
		lo.set(iFloor(world.min.x / c), iFloor(world.min.y / c), iFloor(world.min.z / c));
		hi.set(iCeil(world.max.x / c), iCeil(world.max.y / c), iCeil(world.max.z / c));
	}
	const bool lattice = hi.x >= lo.x &&
		u64(hi.x - lo.x + 1) * u64(hi.y - lo.y + 1) * u64(hi.z - lo.z + 1) <= DYN_LOCAL_POINTS;
	Fbox reach = world;
	reach.grow(DYN_PLANE_TOLERANCE);

	// visit(face, gap, add) for every baked sample or point facing a face's way whose plane lies at the box's side that
	// way, gap metres off it: a static surface flush with that side of the object. add(r) adds its light to r.
	auto visit = [&](auto&& fn)
	{
		if (lattice)
			for (int x = lo.x; x <= hi.x; ++x)
				for (int y = lo.y; y <= hi.y; ++y)
					for (int z = lo.z; z <= hi.z; ++z)
					{
						const Ivector3 point = {x, y, z};
						const Brick* brick;
						u32 first, count;
						if (!PointSamples(point, brick, first, count))
							continue;
						const Fvector rel = {centre.x - float(x) * c, centre.y - float(y) * c, centre.z - float(z) * c};
						for (u32 k = first; k < first + count; ++k)
						{
							const Sample& s = brick->samples[k];
							const Fvector sn = UnpackNormal(s.normal);
							// The plane lies -(sn . rel - offset) from the centre along sn.
							const float dist = _abs(PlaneOffset(s.plane, c) - sn.dotproduct(rel) - extent(sn));
							if (dist > DYN_PLANE_TOLERANCE)
								continue;
							auto add = [&](SgiRay& r)
							{
								r.n.add(sn);
								float L[4];
								UnpackSky(s.light, L);
								for (u32 j = 0; j < 4; ++j)
									r.sky[j] += L[j];
								for (u32 h = 0; h < SUN_HOURS; ++h)
									r.sun[h] += UnpackSun(m_data.encoding, s.sun, s.info, h);
								r.sky_colour.add(UnpackColour(m_data.encoding, s.colour, false));
								r.sun_colour.add(UnpackColour(m_data.encoding, s.colour, true));
							};
							for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
								if (sn.dotproduct(CUBE_FACES[f]) >= DYN_LOOKUP_COS)
									fn(f, dist, add);
						}
					}
		VisitPoints(reach, [&](u32 ref, const Fvector& p, const Fvector& pn)
		{
			Fvector d;
			d.sub(p, centre);
			const float dist = _abs(pn.dotproduct(d) - extent(pn));
			if (dist > DYN_PLANE_TOLERANCE)
				return;
			auto add = [&](SgiRay& r)
			{
				float V, sun[SUN_HOURS], L[4];
				Fvector sky_colour, sun_colour;
				PointLight(ref, p, pn, V, sun, sky_colour, sun_colour);
				r.n.add(pn);
				scalar_sky(V, L);
				for (u32 j = 0; j < 4; ++j)
					r.sky[j] += L[j];
				for (u32 h = 0; h < SUN_HOURS; ++h)
					r.sun[h] += sun[h];
				r.sky_colour.add(sky_colour);
				r.sun_colour.add(sun_colour);
			};
			for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
				if (pn.dotproduct(CUBE_FACES[f]) >= DYN_LOOKUP_COS)
					fn(f, dist, add);
		});
	};

	float nearest[CROS_impl::NUM_FACES];
	for (float& d : nearest)
		d = flt_max;
	visit([&](u32 f, float dist, auto&&) { nearest[f] = _min(nearest[f], dist); });

	float W[CROS_impl::NUM_FACES] = {};
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		SgiRay& r = faces[f];
		r.n.set(0.f, 0.f, 0.f);
		r.dist = nearest[f];
		r.lit = 0.f;
		for (float& x : r.sky)
			x = 0.f;
		for (float& x : r.sun)
			x = 0.f;
		r.sky_colour.set(0.f, 0.f, 0.f);
		r.sun_colour.set(0.f, 0.f, 0.f);
	}
	visit([&](u32 f, float dist, auto&& add)
	{
		if (dist > nearest[f] + DYN_LOCAL_BAND)
			return;
		W[f] += 1.f;
		add(faces[f]);
	});
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		if (W[f] <= 0.f)
			continue;
		SgiRay& r = faces[f];
		const float inv = 1.f / W[f];
		r.kind = SgiRay::MATCHED;
		r.n.normalize_safe();
		for (float& x : r.sky)
			x *= inv;
		for (float& x : r.sun)
			x *= inv;
		r.sky_colour.mul(inv);
		r.sun_colour.mul(inv);
	}
	m_dyn.ticks_local += CPU::QPC() - start;
}

const Fvector& CSgi::DynamicDir(u32 i) const
{
	return dynamic_dirs()[i % u32(lt_sgi_dirs)];
}

Fvector CSgi::DynamicJitter(u32 i, u32 seed) const
{
	auto mix = [](u32 h)
	{
		h ^= h >> 16;
		h *= 0x7FEB352Du;
		h ^= h >> 15;
		h *= 0x846CA68Bu;
		h ^= h >> 16;
		return h;
	};
	const u32 ha = mix(seed * 0x9E3779B9u + i), hb = mix(ha ^ 0x68E31DA4u);
	const float u = float(ha >> 8) / 16777216.f, v = float(hb >> 8) / 16777216.f;
	// The cap's cosine runs from 1 to 1 - 2 / lt_sgi_dirs (4 pi / lt_sgi_dirs sr), uniform over its area.
	const Fvector& d = DynamicDir(i);
	const float c = 1.f - u * 2.f / float(lt_sgi_dirs);
	const float s = _sqrt(_max(1.f - c * c, 0.f));
	Fvector up, t, b;
	up.set(_abs(d.y) < .9f ? 0.f : 1.f, _abs(d.y) < .9f ? 1.f : 0.f, 0.f);
	t.crossproduct(up, d).normalize();
	b.crossproduct(d, t);
	const float phi = PI_MUL_2 * v;
	Fvector out;
	out.mul(d, c).mad(t, s * _cos(phi)).mad(b, s * _sin(phi));
	return out;
}

u32 CSgi::DynamicNeighbour(u32 i, u32 k) const
{
	return dynamic_neighbours()[(i % u32(lt_sgi_dirs)) * u32(lt_sgi_neighbours) + k % u32(lt_sgi_neighbours)];
}

const SgiRay& CSgi::RefinedRay(const SgiRay* rays, const SgiRefined& c, u32 k) const
{
	if (k == 0)
		return rays[c.cell];
	if (k <= u32(lt_sgi_neighbours))
		return rays[DynamicNeighbour(c.cell, k - 1)];
	return c.rays[k - 1 - u32(lt_sgi_neighbours)];
}

void CSgi::TraceRay(const Fvector& from, const Fvector& dir, SgiRay& ray, bool shadow) const
{
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	Fvector to_sun;
	const bool sun = ToSun(to_sun);
	ray.kind = SgiRay::ESCAPE;
	ray.lit = 0.f;
	ray.sky_pass = 1.f;
	m_dyn.rays++;
	const u64 passed = m_dyn.see_through;
	u32 tri;
	float t;
	ray.clear = false;
	u64 clock = CPU::QPC();
	const bool hit = TraceCform(from, dir, DYN_RANGE, tri, t);
	u64 now = CPU::QPC();
	m_dyn.ticks_rays += now - clock;
	clock = now;
	if (!hit)
	{
		ray.clear = m_dyn.see_through == passed;
		if (dir.y >= -DYN_HORIZON)
			ray.sky_pass = SkyPass(from, dir);
		m_dyn.ticks_lookup += CPU::QPC() - clock;
	}
	else
	{
		ray.tri = tri;
		const CDB::TRI& T = tris[tri];
		ray.sector = u16(T.sector);
		Fvector n;
		n.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
		Fvector q;
		q.mad(from, dir, t);
		ray.dist = t;
		if (n.dotproduct(dir) >= 0.f)
			ray.kind = SgiRay::BACK;
		else if (LookupHit(q, n, ray))
			ray.kind = SgiRay::MATCHED;
		else if (LookupPoints(q, n, ray))
			ray.kind = SgiRay::POINTS;
		else
		{
			// Inside a baked box a surface without light is one the lookup missed (no nearby point), not open ground.
			ray.n = n;
			const bool outdoor = T.sector == m_outdoor_index || T.sector >= RImplementation.Sectors.size();
			ray.kind = outdoor && !InBakedBox(q) ? SgiRay::OUTDOOR : SgiRay::UNKNOWN;
		}
		if (ray.kind != SgiRay::BACK)
			ray.albedo = AlbedoAt(q, ray.n);
		now = CPU::QPC();
		m_dyn.ticks_lookup += now - clock;
		clock = now;
		// The sun falling on a lit hit (level.sgi keeps only its bounce): a shadow ray from it.
		if (shadow && (ray.kind == SgiRay::MATCHED || ray.kind == SgiRay::POINTS) && sun && n.dotproduct(to_sun) > 0.f)
		{
			Fvector o;
			o.mad(q, n, DYN_SUN_LIFT);
			u32 shadow_tri;
			float shadow_t;
			ray.lit = TraceCform(o, to_sun, DYN_SUN_RANGE, shadow_tri, shadow_t) ? 0.f : 1.f;
			m_dyn.shadow_rays++;
			m_dyn.ticks_shadow += CPU::QPC() - clock;
		}
	}
	m_dyn.kinds[ray.kind]++;
}

void CSgi::TraceDynamic(const Fvector& from, u16 sector, SgiRay* rays, SgiRay* openings, u64& patch_seen) const
{
	patch_seen = 0;
	if (const SunPatch* patches = Patches(sector))
		for (u32 j = 0; j < Openings(sector); ++j)
			if (patches[j].valid && PatchSeen(from, patches[j]))
				patch_seen |= u64(1) << j;
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		const Fvector& dir = dynamic_dirs()[i];
		TraceRay(from, dir, rays[i]);
		rays[i].opening = OpeningPortal(sector, from, dir, rays[i]);
	}
	for (u32 j = 0; j < Openings(sector); ++j)
	{
		Fvector dir;
		float weight;
		u32 portal;
		OpeningPart(sector, j, from, dir, weight, portal);
		TraceRay(from, dir, openings[j]);
	}
}

void CSgi::RefineCell(const Fvector& from, u16 sector, const SgiRay* rays, const SgiDue& due, SgiRefined& out,
                      u32 more) const
{
	const u64 start = CPU::QPC();
	const u64 other_ticks = m_dyn.ticks_rays + m_dyn.ticks_lookup + m_dyn.ticks_shadow + m_dyn.ticks_cube;
	const SgiDue for_due = due;
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	const GatherSun sun = SunForGather();
	const Own own = OwnSectors(sector, from);
	const Fvector& centre = dynamic_dirs()[for_due.cell];
	Fvector u, v;
	u.crossproduct(centre, _abs(centre.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f));
	u.normalize();
	v.crossproduct(centre, u);
	// The cap of the cell's solid angle, 4 pi / lt_sgi_dirs, on the tangent plane (unit distance along centre).
	const float radius = tanf(acosf(1.f - 2.f / float(lt_sgi_dirs)));
	const float step = 2.f * radius / float(DYN_REFINE_GRID);
	const u32 GRID_POINTS = DYN_REFINE_GRID * DYN_REFINE_GRID;
	float px[GRID_POINTS], py[GRID_POINTS];
	u32 points = 0;
	for (u32 gy = 0; gy < DYN_REFINE_GRID; ++gy)
		for (u32 gx = 0; gx < DYN_REFINE_GRID; ++gx)
		{
			const float x = (float(gx) + .5f) * step - radius, y = (float(gy) + .5f) * step - radius;
			if (x * x + y * y > radius * radius)
				continue;
			px[points] = x;
			py[points] = y;
			points++;
		}

	out.cell = for_due.cell;
	out.due = for_due;
	out.stale = false;
	if (!out.traced)
		out.origin = from;
	const u32 first = 1 + u32(lt_sgi_neighbours); // the refinement's own rays
	const u32 REFS = lt_sgi_refine_refs;
	const u32 MARKS = 1 + lt_sgi_refine_rays;
	// Per ray: its uncovered light per unit weight (as DynamicCube's due test), its hit distance, and its triangle's
	// outline on the plane (corners 0: an escape or a triangle met before): per edge its inward unit normal and
	// offset, the signed distance inside being the least over the edges. cover[n][k]: the share of point n's grid
	// square the outline of ray k covers.
	float value[REFS], depth[REFS];
	u32 corners[REFS];
	float ex[REFS][4], ey[REFS][4], ec[REFS][4];
	float cover[GRID_POINTS][REFS];
	u32 taken = 0;
	// The cell's traced rays on the plane (its own at the centre, then the refinement's) and their rays; of those the
	// light points. Bit j of shade[n]: point n lies behind a known triangle seen from light point j; shade_ref[n]: the
	// ray of the first such triangle.
	float tx[MARKS], ty[MARKS];
	u32 tref[MARKS];
	u32 marks = 0;
	float lx[MARKS], ly[MARKS];
	u32 lights = 0;
	u64 shade[GRID_POINTS];
	u32 shade_ref[GRID_POINTS];
	for (u32 n = 0; n < points; ++n)
	{
		shade[n] = 0;
		shade_ref[n] = u32(-1);
	}

	// Whether the segment from (x0, y0) to point n passes through ray k's outline and leaves it over half a grid step
	// short of the point; never for a light point on the outline (its own surface).
	auto behind = [&](u32 k, float x0, float y0, u32 n)
	{
		const float dx = px[n] - x0, dy = py[n] - y0;
		float s_in = 0.f, s_out = flt_max;
		bool inside = true;
		for (u32 e = 0; e < corners[k]; ++e)
		{
			const float f0 = ex[k][e] * x0 + ey[k][e] * y0 + ec[k][e];
			const float df = ex[k][e] * dx + ey[k][e] * dy;
			if (f0 < 0.f)
				inside = false;
			if (_abs(df) < 1e-12f)
			{
				if (f0 < 0.f)
					return false;
				continue;
			}
			const float s = -f0 / df;
			if (df > 0.f)
				s_in = _max(s_in, s);
			else
				s_out = _min(s_out, s);
		}
		return !inside && s_in < s_out && s_out < 1.f && (1.f - s_out) * _sqrt(dx * dx + dy * dy) > .5f * step;
	};
	auto shadow = [&](u32 k, u32 j, u32 n)
	{
		const u64 bit = u64(1) << j;
		if (shade[n] & bit || !behind(k, lx[j], ly[j], n))
			return;
		shade[n] |= bit;
		if (shade_ref[n] == u32(-1))
			shade_ref[n] = k;
	};
	auto take = [&](u32 k)
	{
		const SgiRay& r = RefinedRay(rays, out, k);
		SgiGather one;
		one.Clear();
		GatherRay(one, r, centre, own, sun, 1.f, 0.f);
		float sw = 0.f, sv = 0.f;
		for (const SgiGather::Face& F : one.faces)
		{
			sw += F.gw;
			sv += F.gV;
		}
		value[k] = sw > 0.f ? sv / sw : 0.f;
		depth[k] = r.kind == SgiRay::ESCAPE ? flt_max : r.dist;
		corners[k] = 0;
		for (u32 n = 0; n < points; ++n)
			cover[n][k] = 0.f;
		taken = k + 1;
		if (r.kind == SgiRay::ESCAPE)
			return;
		for (u32 j = 0; j < k; ++j)
		{
			const SgiRay& o = RefinedRay(rays, out, j);
			if (o.kind != SgiRay::ESCAPE && o.tri == r.tri)
				return;
		}
		// The triangle cut in front of the probe, on the tangent plane: a convex polygon of 3 or 4 corners.
		const CDB::TRI& T = tris[r.tri];
		Fvector rel[3];
		float h[3];
		for (u32 e = 0; e < 3; ++e)
		{
			rel[e].sub(verts[T.verts[e]], from);
			h[e] = rel[e].dotproduct(centre);
		}
		float x[4], y[4];
		u32 count = 0;
		auto put = [&](const Fvector& p, float hp)
		{
			x[count] = p.dotproduct(u) / hp;
			y[count] = p.dotproduct(v) / hp;
			count++;
		};
		for (u32 e = 0; e < 3; ++e)
		{
			const u32 f = (e + 1) % 3;
			const bool in_e = h[e] >= DYN_REFINE_NEAR, in_f = h[f] >= DYN_REFINE_NEAR;
			if (in_e)
				put(rel[e], h[e]);
			if (in_e != in_f)
				put(Fvector().lerp(rel[e], rel[f], (DYN_REFINE_NEAR - h[e]) / (h[f] - h[e])), DYN_REFINE_NEAR);
		}
		if (count < 3)
			return;
		float area = 0.f;
		for (u32 e = 0; e < count; ++e)
		{
			const u32 f = (e + 1) % count;
			area += x[e] * y[f] - x[f] * y[e];
		}
		if (_abs(area) < 1e-12f)
			return;
		const float sign = area > 0.f ? 1.f : -1.f;
		for (u32 e = 0; e < count; ++e)
		{
			const u32 f = (e + 1) % count;
			const float dx = x[f] - x[e], dy = y[f] - y[e];
			const float len = _sqrt(dx * dx + dy * dy);
			if (len < 1e-9f)
			{
				ex[k][e] = ey[k][e] = 0.f;
				ec[k][e] = flt_max;
				continue;
			}
			ex[k][e] = -dy * sign / len;
			ey[k][e] = dx * sign / len;
			ec[k][e] = -(ex[k][e] * x[e] + ey[k][e] * y[e]);
		}
		corners[k] = count;
		for (u32 n = 0; n < points; ++n)
		{
			float d = flt_max;
			for (u32 e = 0; e < count; ++e)
				d = _min(d, ex[k][e] * px[n] + ey[k][e] * py[n] + ec[k][e]);
			cover[n][k] = clampr(.5f + d / step, 0.f, 1.f);
			for (u32 j = 0; j < lights; ++j)
				shadow(k, j, n);
		}
	};
	// A traced ray of the cell at (x, y) on the plane, ray k; a light point when it brings light.
	auto mark = [&](u32 k, float x, float y)
	{
		tx[marks] = x;
		ty[marks] = y;
		tref[marks] = k;
		marks++;
		if (value[k] <= 0.f || value[k] < DYN_REFINE_LIGHT * value[0] || lights == 64)
			return;
		const u32 j = lights++;
		lx[j] = x;
		ly[j] = y;
		for (u32 n = 0; n < points; ++n)
			for (u32 q = 0; q < taken; ++q)
				if (corners[q])
					shadow(q, j, n);
	};
	auto plane_of = [&](const Fvector& d, float& x, float& y)
	{
		const float h = _max(d.dotproduct(centre), 1e-6f);
		x = d.dotproduct(u) / h;
		y = d.dotproduct(v) / h;
	};
	take(0);
	mark(0, 0.f, 0.f);
	for (u32 k = 1; k < first; ++k)
		take(k);
	for (u32 t = 0; t < out.traced; ++t)
	{
		take(first + t);
		float x, y;
		plane_of(out.dir[t], x, y);
		mark(first + t, x, y);
	}

	const float confirm = _sqr(DYN_REFINE_CONFIRM * step);
	u32 order[REFS];
	for (;;)
	{
		const u32 refs = first + out.traced;
		for (u32 k = 0; k < refs; ++k)
			order[k] = k;
		std::sort(order, order + refs, [&depth](u32 a, u32 b) { return depth[a] < depth[b]; });
		const u64 all = lights >= 64 ? ~u64(0) : (u64(1) << lights) - 1;
		for (float& s : out.share)
			s = 0.f;
		float E = 0.f, U = 0.f, widest = 0.f, covered = 0.f, dark = 0.f, confirmed = 0.f, unknown = 0.f;
		u32 aim = u32(-1);
		for (u32 n = 0; n < points; ++n)
		{
			float left = 1.f;
			for (u32 j = 0; j < refs && left > 0.f; ++j)
			{
				const u32 k = order[j];
				const float c = _min(cover[n][k], left);
				out.share[k] += c;
				E += c * value[k];
				left -= c;
			}
			covered += 1.f - left;
			if (left <= 0.f)
				continue;
			if (lights && (shade[n] & all) == all)
			{
				const u32 k = shade_ref[n];
				out.share[k] += left;
				E += left * value[k];
				dark += left;
				continue;
			}
			float gap = flt_max;
			u32 nearest = 0;
			for (u32 m = 0; m < marks; ++m)
			{
				const float d2 = _sqr(px[n] - tx[m]) + _sqr(py[n] - ty[m]);
				if (d2 < gap)
				{
					gap = d2;
					nearest = m;
				}
			}
			const u32 k = tref[nearest];
			out.share[k] += left;
			E += left * value[k];
			if (gap > confirm && left >= DYN_REFINE_SLIVER && value[k] > 0.f)
			{
				unknown += left;
				U += left * value[k];
				if (gap > widest)
				{
					widest = gap;
					aim = n;
				}
			}
			else
				confirmed += left;
		}
		const float inv = 1.f / float(_max(points, 1u));
		for (float& s : out.share)
			s *= inv;
		E *= inv;
		U *= inv;
		out.value = E;
		out.covered = covered * inv;
		out.dark = dark * inv;
		out.confirmed = confirmed * inv;
		out.unknown = unknown * inv;
		out.error = 0.f;
		for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
		{
			if (for_due.base[f] < 0.f || for_due.a[f] <= 0.f || U <= 0.f)
				continue;
			const float sum = for_due.base[f] + for_due.a[f] * E;
			out.error = _max(out.error, sum > 0.f ? for_due.a[f] * U / sum : flt_max);
		}
		const bool settled = out.error <= DYN_REFINE_SWAY || aim == u32(-1);
		out.open = !settled && out.traced < u32(lt_sgi_refine_rays);
		if (!out.open || !more)
			break;
		more--;
		const u32 t = out.traced++;
		out.dir[t].mad(centre, u, px[aim]).mad(v, py[aim]).normalize();
		TraceRay(from, out.dir[t], out.rays[t]);
		out.rays[t].opening = u16(-1);
		m_dyn.refine_rays++;
		take(first + t);
		mark(first + t, px[aim], py[aim]);
	}
	m_dyn.refined_cells++;
	const u64 spent = CPU::QPC() - start;
	const u64 other = m_dyn.ticks_rays + m_dyn.ticks_lookup + m_dyn.ticks_shadow + m_dyn.ticks_cube - other_ticks;
	m_dyn.ticks_refine += spent > other ? spent - other : 0;
}

CSgi::GatherSun CSgi::SunForGather() const
{
	GatherSun sun;
	sun.weight = SunBounceWeight();
	SunHours(sun.h0, sun.h1, sun.w0, sun.w1);
	if (!ToSun(sun.to_sun))
		sun.to_sun.set(0.f, 0.f, 0.f);
	return sun;
}

void CSgi::CellOf(const SgiRay& r, const Fvector& dir, SgiCell& c) const
{
	ZeroMemory(&c, sizeof(c));
	c.n = 1;
	if (r.kind == SgiRay::MATCHED || r.kind == SgiRay::POINTS)
	{
		const float rho = sgi::Luminance(r.albedo);
		const float sky = sh_visibility(r.sky, r.n);
		float sum = 0.f;
		for (u32 h = 0; h < u32(lt_sgi_sun_hours); ++h)
		{
			c.sun[h] = rho * r.sun[h];
			sum += r.sun[h];
		}
		c.lit = 1.f;
		c.lit_sky = rho * sky;
		c.lit_sky_rgb.mul(r.sky_colour, r.albedo).mul(sky);
		c.sun_rgb.mul(r.sun_colour, r.albedo).mul(sum);
		c.sun_lum = rho * sum;
		c.direct_n.mul(r.n, rho * r.lit);
		c.direct_rgb.mul(r.albedo, r.lit);
		c.direct_lum = rho * r.lit;
	}
	else if (r.kind == SgiRay::ESCAPE)
	{
		c.other = (dir.y > DYN_HORIZON ? 1.f : dir.y >= -DYN_HORIZON ? .5f : 0.f) * r.sky_pass;
		c.other_rgb.set(c.other, c.other, c.other);
	}
	else if (r.kind == SgiRay::OUTDOOR)
	{
		// An unbaked outdoor surface: as an unoccluded one.
		const float open = (1.f + r.n.y) * .5f;
		c.other = sgi::Luminance(r.albedo) * open;
		c.other_rgb.mul(r.albedo, open);
	}
	else if (r.kind == SgiRay::UNKNOWN)
		c.unknown = 1.f;
}

void CSgi::SampleCell(const SgiRay& r, const Fvector& dir, SgiCell& cell, bool first, bool ranked) const
{
	CellOf(r, dir, cell);
	const SgiLight L = CellLight(cell, SunForGather());
	cell.m1 = L.V - L.sun_V;
	cell.m2 = cell.m1 * cell.m1;
	m_dyn.cell_samples++;
	if (first)
		m_dyn.cell_restarts++;
	if (ranked)
		m_dyn.cell_ranked++;
}

CSgi::SgiLight CSgi::CellLight(const SgiCell& c, const GatherSun& sun) const
{
	// A lit hit reflects its albedo of its light, the bounced sun in the samples' chroma of it, the sun falling on it
	// white; an escape above the horizon brings the sky that passes tree crowns.
	SgiLight L;
	const float bounce = sun.weight * blend_hours(c.sun, sun.h0, sun.h1, sun.w0, sun.w1);
	const float direct = sun.weight * _max(c.direct_n.dotproduct(sun.to_sun), 0.f);
	L.lit = c.lit;
	L.unknown = c.unknown;
	L.sun_V = direct;
	L.sun_C.set(0.f, 0.f, 0.f);
	if (c.direct_lum > 0.f)
		L.sun_C.mul(c.direct_rgb, direct / c.direct_lum);
	L.lit_S = bounce + direct;
	L.lit_V = c.lit_sky + L.lit_S;
	L.lit_C = c.lit_sky_rgb;
	if (c.sun_lum > 0.f)
		L.lit_C.mad(c.sun_rgb, bounce / c.sun_lum);
	L.lit_C.add(L.sun_C);
	L.V = L.lit_V + c.other;
	L.S = L.lit_S;
	L.C.add(L.lit_C, c.other_rgb);
	return L;
}

void CSgi::GatherLight(SgiGather& g, const SgiLight& L, const Fvector& dir, const Own& own, float weight) const
{
	// Indoors no hit brings the sun falling on it: the sun patches do.
	const float kept = own.outdoor ? 0.f : L.sun_V;
	Fvector kept_C;
	kept_C.set(0.f, 0.f, 0.f);
	if (!own.outdoor)
		kept_C = L.sun_C;
	g.rays += weight;
	g.lit += weight * L.lit;
	g.lit_V += weight * (L.lit_V - kept);
	g.lit_S += weight * (L.lit_S - kept);
	g.lit_C.mad(Fvector().sub(L.lit_C, kept_C), weight);
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		const float cosine = weight * dir.dotproduct(CUBE_FACES[f]);
		if (cosine <= 0.f)
			continue;
		SgiGather::Face& F = g.faces[f];
		F.gw += cosine;
		F.gu += cosine * L.unknown;
		F.gV += cosine * (L.V - kept);
		F.gS += cosine * (L.S - kept);
		F.gC.mad(Fvector().sub(L.C, kept_C), cosine);
	}
}

float CSgi::NearReceived(SgiGather& g, const SgiRay& r, const Own& own, const GatherSun& sun, float weight,
                         float radius) const
{
	if (r.kind != SgiRay::MATCHED && r.kind != SgiRay::POINTS)
		return 0.f;
	const float fade = own.Of(r.sector) *
		clampr((radius + DYN_NEAR_END - r.dist) / (DYN_NEAR_END - DYN_NEAR_START), 0.f, 1.f);
	if (fade <= 0.f)
		return 0.f;
	const float bounce = sun.weight * blend_hours(r.sun, sun.h0, sun.h1, sun.w0, sun.w1);
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		const float facing = r.n.dotproduct(CUBE_FACES[f]);
		if (facing <= 0.f)
			continue;
		const float w = weight * fade * powf(facing, DYN_FACE_POWER) / (r.dist + DYN_NEAR);
		const float sky = sh_visibility(r.sky, CUBE_FACES[f]);
		SgiGather::Face& F = g.faces[f];
		F.rw += w;
		F.rV += w * (sky + bounce);
		F.rS += w * bounce;
		F.rC.mad(Fvector().mul(r.sky_colour, sky).mad(r.sun_colour, bounce), w);
	}
	return fade;
}

void CSgi::LogRay(const SgiRay& r, const Fvector& dir, const Own& own, const GatherSun& sun, float weight, float fade,
                  u32 index) const
{
	static const char* kinds[] = {"escape", "back", "samples", "outside the baked boxes without light",
	                              "without light (as the lit hits)", "texels / vertices"};
	if (index >= u32(lt_sgi_dirs))
		Msg("  ray %u: part %u of the openings, as %.4f rays", index, index - u32(lt_sgi_dirs), weight);
	else if (weight < 1.f)
		Msg("  ray %u: through opening %u, as %.4f rays", index, u32(r.opening), weight);
	const bool lit = r.kind == SgiRay::MATCHED || r.kind == SgiRay::POINTS;
	string32 own_text = "";
	if (lit && own.Of(r.sector) <= 0.f)
		xr_strcpy(own_text, ", not the probe's");
	else if (fade > 0.f)
		xr_sprintf(own_text, ", near %.2f", fade);
	SgiCell c;
	CellOf(r, dir, c);
	const SgiLight L = CellLight(c, sun);
	if (lit)
	{
		const float bounce = sun.weight * blend_hours(r.sun, sun.h0, sun.h1, sun.w0, sun.w1);
		Msg("  ray %2u dir %5.2f %5.2f %5.2f: %s at %.2f m (triangle %u, sector %u%s), normal %5.2f %5.2f %5.2f, "
		    "V %.5f (bounced sun %.5f, sunlit %.0f), albedo %.3f, brings %.5f (sun %.5f)",
		    index, dir.x, dir.y, dir.z, kinds[r.kind], r.dist, r.tri, u32(r.sector), own_text,
		    r.n.x, r.n.y, r.n.z, sh_visibility(r.sky, r.n) + bounce, bounce, r.lit, sgi::Luminance(r.albedo), L.V, L.S);
	}
	else if (r.kind == SgiRay::ESCAPE)
		Msg("  ray %2u dir %5.2f %5.2f %5.2f: escape%s, through crowns %.3f, brings %.5f", index, dir.x, dir.y, dir.z,
		    r.clear ? "" : " past see-through triangles", r.sky_pass, L.V);
	else if (r.kind == SgiRay::BACK)
	{
		const CDB::TRI& T = g_pGameLevel->ObjectSpace.GetStaticTris()[r.tri];
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
		Fvector tn;
		tn.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
		const SGameMtl* mtl = GMLib.GetMaterialByIdx(u16(T.material));
		Msg("  ray %2u dir %5.2f %5.2f %5.2f: back face at %.2f m, triangle %u normal %5.2f %5.2f %5.2f, material %s "
		    "(flags 0x%x, vis transparency %.2f), sector %u%s",
		    index, dir.x, dir.y, dir.z, r.dist, r.tri, tn.x, tn.y, tn.z, mtl ? mtl->m_Name.c_str() : "?",
		    mtl ? u32(mtl->Flags.get()) : 0u, mtl ? mtl->fVisTransparencyFactor : 0.f, u32(T.sector),
		    T.suppress_shadows ? ", suppress shadows" : "");
	}
	else
		Msg("  ray %2u dir %5.2f %5.2f %5.2f: %s, brings %.5f", index, dir.x, dir.y, dir.z, kinds[r.kind], L.V);
}

void CSgi::GatherRay(SgiGather& g, const SgiRay& r, const Fvector& dir, const Own& own, const GatherSun& sun,
                     float weight, float radius, bool log, u32 index) const
{
	const u64 start = CPU::QPC();
	SgiCell c;
	CellOf(r, dir, c);
	GatherLight(g, CellLight(c, sun), dir, own, weight);
	const float fade = NearReceived(g, r, own, sun, weight, radius);
	if (!log)
	{
		m_dyn.ticks_cube += CPU::QPC() - start;
		return;
	}
	LogRay(r, dir, own, sun, weight, fade, index);
}

void CSgi::GatherCell(SgiGather& g, const SgiCell& cell, const SgiRay& r, const Fvector& dir, const Own& own,
                      const GatherSun& sun, float weight, float radius, bool log, u32 index) const
{
	const u64 start = CPU::QPC();
	const SgiLight L = CellLight(cell, sun);
	GatherLight(g, L, dir, own, weight);
	const float fade = NearReceived(g, r, own, sun, weight, radius);
	if (!log)
	{
		m_dyn.ticks_cube += CPU::QPC() - start;
		return;
	}
	LogRay(r, dir, own, sun, weight, fade, index);
	if (cell.n > 1)
		Msg("    its cell: %u samples bring %.5f (sun %.5f), spread %.5f", cell.n, L.V, L.S,
		    _sqrt(_max(cell.m2 - cell.m1 * cell.m1, 0.f)));
}

void CSgi::GatherOpening(SgiGather& g, const sgi::OpeningLight& o, const Fvector& dir, const GatherSun& sun,
                         float weight, bool log, u32 index) const
{
	// The light travels against dir.
	auto at = [&dir](const float c[4]) { return _max(c[0] - c[1] * dir.x - c[2] * dir.y - c[3] * dir.z, 0.f); };
	const float sky = at(o.sky);
	const float S = sun.weight * (sun.w0 * at(o.sun[sun.h0]) + sun.w1 * at(o.sun[sun.h1]));
	const float in_V = sky + S;
	Fvector in_C;
	in_C.mul(UnpackColour(m_data.encoding, o.colour, false), sky).mad(UnpackColour(m_data.encoding, o.colour, true), S);
	g.rays += weight;
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		const float cosine = weight * dir.dotproduct(CUBE_FACES[f]);
		if (cosine <= 0.f)
			continue;
		SgiGather::Face& F = g.faces[f];
		F.gw += cosine;
		F.gV += cosine * in_V;
		F.gS += cosine * S;
		F.gC.mad(in_C, cosine);
	}
	if (log)
		Msg("  ray %u: part %u of the openings, as %.4f rays: the baked light of portal %u, sky %.5f, sun %.5f", index,
		    index - u32(lt_sgi_dirs), weight, o.portal, sky, S);
}

bool CSgi::GatherCube(const SgiGather& g, const SgiRay* local, float* cube, SgiTint& tint, bool log, float* face_V,
                      float* face_near) const
{
	if (g.rays <= 0.f || g.lit <= 0.f)
		return false;
	const u64 start = CPU::QPC();
	const float hemi_scale = HemiScale();
	const float sun_weight = SunBounceWeight();
	u32 h0, h1;
	float w0, w1;
	SunHours(h0, h1, w0, w1);
	auto bounce = [&](const SgiRay& r) { return sun_weight * blend_hours(r.sun, h0, h1, w0, w1); };
	auto rgb = [](const SgiRay& r, float sky, float S)
	{
		Fvector c;
		c.mul(r.sky_colour, sky).mad(r.sun_colour, S);
		return c;
	};
	// A hit without light indoors brings what the lit hits bring on average.
	const float mean_V = g.lit_V / g.lit, mean_S = g.lit_S / g.lit;
	Fvector mean_C;
	mean_C.div(g.lit_C, g.lit);
	if (log)
		Msg("  rays summed %.1f, on baked light %.1f; hemi scale %.3f, sun weight %.4f, fallback albedo %.3f (linear)%s",
		    g.rays, g.lit, hemi_scale, sun_weight, FallbackAlbedo(),
		    m_data.colour.albedo.empty() ? ", no colour grid albedo: every hit takes it" : "");

	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
	{
		const SgiGather::Face& F = g.faces[f];
		const float ginv = F.gw > 0.f ? 1.f / F.gw : 0.f;
		const float gV = (F.gV + F.gu * mean_V) * ginv;
		const float gS = (F.gS + F.gu * mean_S) * ginv;
		Fvector gC;
		gC.mad(F.gC, mean_C, F.gu).mul(ginv);
		const float rinv = F.rw > 0.f ? 1.f / F.rw : 0.f;
		const float part = _min(F.rw / DYN_NEAR_SUPPORT, 1.f);
		float V = _lerp(gV, F.rV * rinv, part);
		float S = _lerp(gS, F.rS * rinv, part);
		Fvector C;
		C.lerp(gC, Fvector().mul(F.rC, rinv), part);
		const SgiRay& l = local[f];
		const bool flush = l.kind == SgiRay::MATCHED;
		if (face_V)
			face_V[f] = flush ? -1.f : V;
		if (face_near)
			face_near[f] = flush ? 0.f : part;
		if (log)
		{
			Msg("  face %5.1f %5.1f %5.1f: gathered %.5f (weight %.3f), part received %.5f (weight %.3f, share %.2f) "
			    "-> %.5f%s",
			    CUBE_FACES[f].x, CUBE_FACES[f].y, CUBE_FACES[f].z, gV, F.gw, F.rV * rinv, F.rw, part, V,
			    flush ? ", local wins" : "");
			if (flush)
				Msg("    local: plane %.3f m off the box side, V %.5f (sun %.5f)", l.dist,
				    sh_visibility(l.sky, CUBE_FACES[f]) + bounce(l), bounce(l));
		}
		if (flush)
		{
			S = bounce(l);
			V = sh_visibility(l.sky, CUBE_FACES[f]) + S;
			C = rgb(l, V - S, S);
		}
		cube[f] = Hemi(V);
		// As sgi_sun_share in shaders/r3/sgi_lookup.h: the sun bounce's share of V taken as its share of the hemi.
		tint.share[f] = V > 0.f ? clampr(S / V, 0.f, 1.f) : 0.f;
		tint.colour[f] = sgi::Chroma(C);
		if (log)
			Msg("    V %.5f, hemi %.4f, ambient kept %.3f (as sgi_combine), sun share %.3f, colour %.2f %.2f %.2f", V,
			    cube[f], clampr(AmbientScale() * cube[f] / _max(hemi_scale, 1e-3f), 0.f, 1.f), tint.share[f],
			    tint.colour[f].x, tint.colour[f].y, tint.colour[f].z);
	}
	if (!log)
		m_dyn.ticks_cube += CPU::QPC() - start;
	return true;
}

bool CSgi::DynamicCube(const Fvector& from, u16 sector, const SgiRay* rays, const SgiCell* cells, float radius,
                       const SgiRay* openings, u64 traced, u64 patch_traced, u64 patch_seen, const SgiRefined* refined,
                       u32 refined_count, const SgiRay* local, float* cube, SgiTint& tint, xr_vector<SgiDue>* due,
                       float* priority, bool log, bool log_rays) const
{
	SgiGather g;
	g.Clear();
	const GatherSun sun = SunForGather();
	const Own own = OwnSectors(sector, from);
	// Per sampled portal: its solid angle in grid rays, its parts, whether all are traced, and the share of its light
	// they bring: all while a part is at most a grid ray, none from twice that, and fading out within the band
	// around the portal.
	const u32 parts = Openings(sector);
	float omega[lt_sgi_openings], share[lt_sgi_openings], off[lt_sgi_openings];
	u32 count[lt_sgi_openings];
	bool whole[lt_sgi_openings];
	Fvector part_dir[lt_sgi_openings];
	float part_weight[lt_sgi_openings];
	u32 part_portal[lt_sgi_openings];
	for (u32 p = 0; p < u32(lt_sgi_openings); ++p)
	{
		omega[p] = 0.f;
		count[p] = 0;
		whole[p] = true;
	}
	for (u32 j = 0; j < parts; ++j)
	{
		OpeningPart(sector, j, from, part_dir[j], part_weight[j], part_portal[j]);
		const u32 p = part_portal[j];
		omega[p] += part_weight[j];
		count[p]++;
		if (!(traced >> j & 1))
			whole[p] = false;
	}
	for (u32 p = 0; p < u32(lt_sgi_openings); ++p)
	{
		off[p] = 0.f;
		share[p] = 0.f;
		if (!count[p])
			continue;
		off[p] = portal_distance(*(CPortal*)RImplementation.Portals[m_openings[sector].level_portal[p]], from);
		if (whole[p])
			share[p] = clampr(2.f - omega[p] / float(count[p]), 0.f, 1.f) * clampr(off[p] / OPENING_BAND, 0.f, 1.f);
	}
	if (log && own.count)
		for (u32 k = 0; k < own.count; ++k)
			Msg("  sector %u beyond a portal counts as the probe's by %.2f", u32(own.sectors[k]), own.weights[k]);

	const Fvector* dirs = dynamic_dirs();
	const SgiRefined* refined_of[lt_sgi_dirs] = {};
	for (u32 k = 0; k < refined_count; ++k)
		refined_of[refined[k].cell] = &refined[k];
	static const char* kinds[] = {"escape", "back face", "samples", "outside the baked boxes without light",
	                              "without light", "texels / vertices"};
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		const SgiRay& r = rays[i];
		const float w = r.opening < u16(lt_sgi_openings) ? 1.f - share[r.opening] : 1.f;
		if (w > 0.f && refined_of[i] && (!cells || cells[i].n <= 1))
		{
			const SgiRefined& c = *refined_of[i];
			if (log && log_rays)
				Msg("  ray %2u dir %5.2f %5.2f %5.2f: refined%s%s, %u rays of its own; on known triangles %.3f, "
				    "behind them %.3f, confirmed %.3f, unknown %.3f; error %.2f of a face (%.2f settles); its cell by "
				    "share:", i, dirs[i].x, dirs[i].y, dirs[i].z, c.stale ? ", stale" : "", c.open ? ", open" : "",
				    c.traced, c.covered, c.dark, c.confirmed, c.unknown, c.error, DYN_REFINE_SWAY);
			for (u32 k = 0; k < u32(lt_sgi_refine_refs); ++k)
			{
				if (c.share[k] <= 0.f)
					continue;
				const SgiRay& x = RefinedRay(rays, c, k);
				GatherRay(g, x, dirs[i], own, sun, w * c.share[k], radius);
				if (!(log && log_rays))
					continue;
				string128 who;
				if (k == 0)
					xr_strcpy(who, "its ray");
				else if (k <= u32(lt_sgi_neighbours))
					xr_sprintf(who, "ray %u", DynamicNeighbour(i, k - 1));
				else
				{
					const Fvector& d = c.dir[k - 1 - u32(lt_sgi_neighbours)];
					xr_sprintf(who, "its ray dir %5.2f %5.2f %5.2f", d.x, d.y, d.z);
				}
				if (x.kind == SgiRay::ESCAPE)
					Msg("    %.3f: %s, escape, through crowns %.3f", c.share[k], who, x.sky_pass);
				else
					Msg("    %.3f: %s, %s at %.2f m (triangle %u)", c.share[k], who, kinds[x.kind], x.dist, x.tri);
			}
		}
		else if (w > 0.f && cells)
			GatherCell(g, cells[i], r, dirs[i], own, sun, w, radius, log && log_rays, i);
		else if (w > 0.f)
			GatherRay(g, r, dirs[i], own, sun, w, radius, log && log_rays, i);
		else if (log && log_rays)
			Msg("  ray %u dir %5.2f %5.2f %5.2f: through opening %u, which its parts bring", i, dirs[i].x, dirs[i].y,
			    dirs[i].z, u32(r.opening));
	}
	// A part's ray that reaches its portal takes the portal's baked light where there is one; one stopped short sees
	// what blocks the portal.
	for (u32 j = 0; j < parts; ++j)
	{
		const float s = share[part_portal[j]];
		if (s <= 0.f)
			continue;
		const SgiRay& r = openings[j];
		const u32 light = m_openings[sector].light[part_portal[j]];
		float reach;
		if (light != u32(-1) && ray_triangle(from, part_dir[j], m_openings[sector].parts[j].v, reach) &&
			(r.kind == SgiRay::ESCAPE || r.dist >= reach - OPENING_REACH))
			GatherOpening(g, m_data.openings[light], part_dir[j], sun, s * part_weight[j], log && log_rays,
			              u32(lt_sgi_dirs) + j);
		else
			GatherRay(g, r, part_dir[j], own, sun, s * part_weight[j], radius, log && log_rays,
			          u32(lt_sgi_dirs) + j);
	}
	// The sun patches: the sector's where seen, those of the sectors beyond its portals within the band by their own
	// weight.
	u32 patches_valid = 0, patches_seen = 0;
	if (const SunPatch* patches = Patches(sector))
		for (u32 j = 0; j < parts; ++j)
		{
			if (!patches[j].valid)
				continue;
			patches_valid++;
			if (!(patch_traced >> j & 1) || !(patch_seen >> j & 1))
				continue;
			patches_seen++;
			GatherPatch(g, patches[j], from, sun, 1.f, log && log_rays, j);
		}
	for (u32 k = 0; k < own.count; ++k)
		if (const SunPatch* patches = Patches(own.sectors[k]))
			for (u32 j = 0; j < Openings(own.sectors[k]); ++j)
				if (patches[j].valid)
					GatherPatch(g, patches[j], from, sun, own.weights[k], log && log_rays, j);
	if (log)
		Msg("  sun patches: %u of %u parts, %u seen", patches_valid, parts, patches_seen);
	if (log)
		for (u32 p = 0; p < u32(lt_sgi_openings); ++p)
			if (count[p])
				Msg("  opening %u: %u parts%s, %.4f sr (%.2f rays), %.2f m off, its parts bring %.2f of its light", p,
				    count[p], whole[p] ? "" : " not all traced yet", omega[p] * 4.f * PI / float(lt_sgi_dirs), omega[p],
				    off[p], share[p]);
	float face_V[CROS_impl::NUM_FACES], face_near[CROS_impl::NUM_FACES];
	const bool cubed = GatherCube(g, local, cube, tint, log, face_V, face_near);

	// Per direction its light per unit weight (value), and the weight it enters each face's sum with: by what the
	// rays bring, the near received light's share of the face aside.
	xr_vector<SgiDue> logged;
	xr_vector<SgiDue>* found = due ? due : log ? &logged : nullptr;
	float logged_priority[lt_sgi_dirs];
	float* ranks = priority ? priority : log ? logged_priority : nullptr;
	if (found)
		found->clear();
	if (!cubed || (!found && !ranks))
		return cubed;
	float value[lt_sgi_dirs], mean[lt_sgi_dirs];
	float weight[lt_sgi_dirs][CROS_impl::NUM_FACES];
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		const SgiRay& r = rays[i];
		const float w = r.opening < u16(lt_sgi_openings) ? 1.f - share[r.opening] : 1.f;
		SgiCell one = {};
		if (!cells)
			CellOf(r, dirs[i], one);
		value[i] = LightValue(CellLight(cells ? cells[i] : one, sun), own);
		for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
			weight[i][f] = w * _max(dirs[i].dotproduct(CUBE_FACES[f]), 0.f) * (1.f - face_near[f]);
	}
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		mean[i] = 0.f;
		for (u32 k = 0; k < u32(lt_sgi_neighbours); ++k)
			mean[i] += value[DynamicNeighbour(i, k)];
		mean[i] /= float(lt_sgi_neighbours);
	}
	// The next sample's priority: the most it lowers a face's relative error, by the cell's spread (its value off its
	// neighbours' mean while it has one sample).
	if (ranks)
		for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
		{
			const u32 n = cells ? _max(cells[i].n, 1u) : 1u;
			const float spread = n > 1 ? _sqrt(_max(cells[i].m2 - cells[i].m1 * cells[i].m1, 0.f))
			                           : _abs(value[i] - mean[i]);
			const float gain = spread * (1.f / _sqrt(float(n)) - 1.f / _sqrt(float(n + 1)));
			ranks[i] = 0.f;
			for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
			{
				const float sum = face_V[f] * g.faces[f].gw;
				if (face_V[f] >= 0.f && sum > 0.f)
					ranks[i] = _max(ranks[i], weight[i][f] * gain / sum);
			}
		}
	if (log && ranks)
	{
		u32 order[lt_sgi_dirs];
		for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
			order[i] = i;
		std::partial_sort(order, order + 8, order + lt_sgi_dirs, [&](u32 a, u32 b) { return ranks[a] > ranks[b]; });
		for (u32 k = 0; k < 8 && ranks[order[k]] > 0.f; ++k)
			Msg("  cell %u next by priority %.4f: %u samples, value %.5f, neighbours %.5f", order[k], ranks[order[k]],
			    cells ? cells[order[k]].n : 1u, value[order[k]], mean[order[k]]);
	}
	if (!found)
		return true;
	// Cells of one sample due for refining: a direction's value beyond its neighbours' mean, as a share of a face's
	// sum.
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		if (value[i] <= 0.f || value[i] <= mean[i] || (cells && cells[i].n > 1))
			continue;
		// A refined cell entered the sums by its refined value; its sway is that of its own ray alone.
		const float part = refined_of[i] ? refined_of[i]->value : value[i];
		SgiDue d;
		d.cell = u16(i);
		d.sway = 0.f;
		for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
		{
			const float a = weight[i][f];
			const float sum = face_V[f] >= 0.f ? face_V[f] * g.faces[f].gw : -1.f;
			d.a[f] = a;
			d.base[f] = sum >= 0.f ? _max(sum - a * part, 0.f) : -1.f;
			const float raw = d.base[f] + a * value[i];
			if (a > 0.f && sum >= 0.f && raw > 0.f)
				d.sway = _max(d.sway, a * (value[i] - mean[i]) / raw);
		}
		if (d.sway > DYN_REFINE_SWAY)
			found->push_back(d);
	}
	std::sort(found->begin(), found->end(), [](const SgiDue& a, const SgiDue& b) { return a.sway > b.sway; });
	if (found->size() > size_t(lt_sgi_refined))
		found->resize(lt_sgi_refined);
	if (log)
		for (const SgiDue& d : *found)
			Msg("  ray %u due for refining%s: its light beyond its neighbours' is %.2f of a face's", u32(d.cell),
			    refined_of[d.cell] ? " (refined)" : "", d.sway);
	return true;
}

void CSgi::BeginObjects()
{
	m_objects_refused = 0;
	m_objects.assign(SGI_OBJECT_TEXELS, Fvector4().set(0.f, 0.f, 0.f, 0.f));
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
		m_objects[4 + f].set(1.f, 0.f, 1.f, 1.f);
}

namespace
{
	void write_faces(Fvector4* faces, const float* hemi, const SgiTint& tint)
	{
		for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
			faces[f].set(hemi ? _max(hemi[f], 1e-4f) : 1.f, clampr(tint.share[f], 0.f, 1.f), tint.colour[f].x,
			             tint.colour[f].z);
	}
}

bool CSgi::AddObject(const Fmatrix& xform, const Fbox& box, const float* hemi, const SgiTint& tint)
{
	if (m_objects.size() >= size_t(SGI_OBJECTS) * SGI_OBJECT_TEXELS)
	{
		m_objects_refused++;
		return false;
	}
	Fvector centre, axis[3];
	box_frame(xform, box, centre, axis);
	const size_t at = m_objects.size();
	m_objects.resize(at + SGI_OBJECT_TEXELS);
	m_objects[at].set(centre.x, centre.y, centre.z, 0.f);
	for (u32 k = 0; k < 3; ++k)
		m_objects[at + 1 + k].set(axis[k].x, axis[k].y, axis[k].z, 0.f);
	write_faces(&m_objects[at + 4], hemi, tint);
	return true;
}

bool CSgi::AddObject(const Fmatrix& xform, const Fbox& box, float sun_share, const Fvector& colour)
{
	SgiTint tint;
	tint.Set(sun_share, colour);
	return AddObject(xform, box, nullptr, tint);
}

void CSgi::SetViewObject(const float* hemi, const SgiTint& tint)
{
	if (m_objects.size() < SGI_OBJECT_TEXELS)
		return;
	write_faces(&m_objects[4], hemi, tint);
}

void CSgi::UploadObjects()
{
	if (m_objects.size() < SGI_OBJECT_TEXELS)
		BeginObjects();
	if (!m_objects_surf)
	{
		D3D_TEXTURE2D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = SGI_OBJECTS * SGI_OBJECT_TEXELS;
		desc.Height = 1;
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
		desc.SampleDesc.Count = 1;
		desc.Usage = D3D_USAGE_DYNAMIC;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		desc.CPUAccessFlags = D3D_CPU_ACCESS_WRITE;
		R_CHK(HW.pDevice->CreateTexture2D(&desc, nullptr, &m_objects_surf));
		m_tex_objects.create(SGI_TEX_OBJECTS);
		m_tex_objects->surface_set(m_objects_surf);
	}
	D3D11_MAPPED_SUBRESOURCE mapped;
	if (FAILED(HW.pContext->Map(m_objects_surf, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)))
		return;
	CopyMemory(mapped.pData, m_objects.data(), m_objects.size() * sizeof(Fvector4));
	HW.pContext->Unmap(m_objects_surf, 0);
	m_objects_uploaded = u32(m_objects.size() / SGI_OBJECT_TEXELS);
	m_objects_peak = _max(m_objects_peak, m_objects_uploaded);
	m_objects_refused_peak = _max(m_objects_refused_peak, m_objects_refused);
	UploadObjectTiles();
}

void CSgi::UploadObjectTiles()
{
	const u32 w = (Device.dwWidth + SGI_TILE - 1) / SGI_TILE, h = (Device.dwHeight + SGI_TILE - 1) / SGI_TILE;
	if (!m_tiles_surf || w != m_tiles_w || h != m_tiles_h)
	{
		_RELEASE(m_tiles_surf);
		D3D_TEXTURE2D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = w;
		desc.Height = h;
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Format = DXGI_FORMAT_R32G32B32A32_UINT;
		desc.SampleDesc.Count = 1;
		desc.Usage = D3D_USAGE_DYNAMIC;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		desc.CPUAccessFlags = D3D_CPU_ACCESS_WRITE;
		R_CHK(HW.pDevice->CreateTexture2D(&desc, nullptr, &m_tiles_surf));
		if (!m_tex_object_tiles)
			m_tex_object_tiles.create(SGI_TEX_OBJECT_TILES);
		m_tex_object_tiles->surface_set(m_tiles_surf);
		m_tiles_w = w;
		m_tiles_h = h;
	}
	m_tiles.assign(size_t(w) * h * 4, 0);
	const float sw = float(Device.dwWidth), sh = float(Device.dwHeight);
	for (u32 e = 1; e < m_objects_uploaded; ++e)
	{
		// The screen rectangle of the box with the shader's margin; a corner behind the eye: the whole screen.
		const Fvector4* o = &m_objects[size_t(e) * SGI_OBJECT_TEXELS];
		Fvector axis[3];
		for (u32 k = 0; k < 3; ++k)
		{
			axis[k].set(o[1 + k].x, o[1 + k].y, o[1 + k].z);
			const float len = axis[k].magnitude();
			axis[k].mul(len > 1e-4f ? (len + SGI_OBJECT_MARGIN) / len : 0.f);
		}
		float x0 = sw, y0 = sh, x1 = 0.f, y1 = 0.f;
		bool whole = false;
		for (u32 c = 0; c < 8; ++c)
		{
			Fvector p;
			p.set(o[0].x, o[0].y, o[0].z);
			for (u32 k = 0; k < 3; ++k)
				p.mad(axis[k], (c >> k) & 1 ? 1.f : -1.f);
			Fvector4 q;
			Device.mFullTransform.transform(q, Fvector4().set(p.x, p.y, p.z, 1.f));
			if (q.w <= 1e-3f)
			{
				whole = true;
				break;
			}
			const float px = (q.x / q.w * .5f + .5f) * sw, py = (.5f - q.y / q.w * .5f) * sh;
			x0 = _min(x0, px);
			y0 = _min(y0, py);
			x1 = _max(x1, px);
			y1 = _max(y1, py);
		}
		if (whole)
		{
			x0 = y0 = 0.f;
			x1 = sw;
			y1 = sh;
		}
		if (x1 < 0.f || y1 < 0.f || x0 >= sw || y0 >= sh)
			continue;
		const u32 tx0 = u32(_max(x0, 0.f)) / SGI_TILE, ty0 = u32(_max(y0, 0.f)) / SGI_TILE;
		const u32 tx1 = _min(u32(x1) / SGI_TILE, w - 1), ty1 = _min(u32(y1) / SGI_TILE, h - 1);
		for (u32 ty = ty0; ty <= ty1; ++ty)
			for (u32 tx = tx0; tx <= tx1; ++tx)
			{
				u32* t = &m_tiles[(size_t(ty) * w + tx) * 4];
				const u32 n = t[0] & 0xFF;
				if (n == SGI_TILE_ALL)
					continue;
				if (n == SGI_TILE_SLOTS)
				{
					t[0] = (t[0] & ~0xFFu) | SGI_TILE_ALL;
					continue;
				}
				const u32 slot = n + 1;
				t[slot >> 2] |= e << ((slot & 3) * 8);
				t[0] = (t[0] & ~0xFFu) | (n + 1);
			}
	}
	D3D11_MAPPED_SUBRESOURCE mapped;
	if (FAILED(HW.pContext->Map(m_tiles_surf, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)))
		return;
	for (u32 y = 0; y < h; ++y)
		CopyMemory((u8*)mapped.pData + size_t(y) * mapped.RowPitch, &m_tiles[size_t(y) * w * 4], w * 4 * sizeof(u32));
	HW.pContext->Unmap(m_tiles_surf, 0);
}
