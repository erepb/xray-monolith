#include "stdafx.h"
#include "sgi.h"

#include "../../xrEngine/IGame_Persistent.h"
#include "../../xrEngine/Environment.h"

#include <algorithm>

namespace
{
	const float OPENING_LIFT = .02f; // metres outwards off the portal's plane the bake's rays start
	const u32 OPENING_FRAME_MS = 8; // main thread time a frame
	const u32 OPENING_BATCH = 32; // rays between two looks at the clock
	const u32 OPENING_MIN_RAYS = 32; // known rays a side needs for its fit

	bool invert4(const double a[4][4], double inv[4][4])
	{
		double m[4][8];
		for (int r = 0; r < 4; ++r)
			for (int c = 0; c < 4; ++c)
			{
				m[r][c] = a[r][c];
				m[r][4 + c] = r == c ? 1.0 : 0.0;
			}
		for (int c = 0; c < 4; ++c)
		{
			int pivot = c;
			for (int r = c + 1; r < 4; ++r)
				if (fabs(m[r][c]) > fabs(m[pivot][c]))
					pivot = r;
			if (fabs(m[pivot][c]) < 1e-9)
				return false;
			if (pivot != c)
				for (int k = 0; k < 8; ++k)
					std::swap(m[c][k], m[pivot][k]);
			const double d = 1.0 / m[c][c];
			for (int k = 0; k < 8; ++k)
				m[c][k] *= d;
			for (int r = 0; r < 4; ++r)
			{
				const double f = m[r][c];
				if (r == c || f == 0.0)
					continue;
				for (int k = 0; k < 8; ++k)
					m[r][k] -= f * m[c][k];
			}
		}
		for (int r = 0; r < 4; ++r)
			for (int c = 0; c < 4; ++c)
				inv[r][c] = m[r][4 + c];
		return true;
	}

	void fit(const double inv[4][4], const double b[4], float out[4])
	{
		for (int r = 0; r < 4; ++r)
			out[r] = float(inv[r][0] * b[0] + inv[r][1] * b[1] + inv[r][2] * b[2] + inv[r][3] * b[3]);
	}

	// Away from the sector the side lights.
	Fvector outward(CPortal& P, u32 side)
	{
		Fvector n = P.P.n;
		if (side == 0)
			n.invert();
		return n;
	}

	Fvector portal_centre(CPortal& P)
	{
		svector<Fvector, 8>& poly = P.getPoly();
		Fvector c = {0.f, 0.f, 0.f};
		for (const Fvector& v : poly)
			c.add(v);
		return c.div(float(poly.size()));
	}
}

bool CSgi::BeginOpeningBake()
{
	CancelOpeningBake();
	if (!m_gpu_ready || !g_pGamePersistent)
	{
		Msg("SGI: no level.sgi loaded; the opening light bake needs one");
		return false;
	}
	OpeningBake& B = m_opening_bake;
	B.sides.clear();
	for (u32 pi = 0; pi < RImplementation.Portals.size(); ++pi)
	{
		CPortal* P = (CPortal*)RImplementation.Portals[pi];
		if (P->getPoly().size() < 3)
			continue;
		for (u32 side = 0; side < 2; ++side)
		{
			CSector* S = side ? P->Back() : P->Front();
			if (S && u32(RImplementation.translateSector(S)) != u32(m_outdoor_index))
				B.sides.push_back({pi, side});
		}
	}
	if (B.sides.empty())
	{
		Msg("SGI: no portal leads into an indoor sector; no opening light to bake");
		return false;
	}
	// The stored hours' sun along the bake's sun path, as CSgi::SunHour matches it.
	const CEnvironment& env = g_pGamePersistent->Environment();
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
	{
		const Fvector2& hp = m_data.sun_known ? m_data.sun_hp[h] : env.sun_hp[h];
		B.to_sun[h].setHP(deg2rad(hp.x), deg2rad(hp.y));
		B.to_sun[h].invert().normalize_safe();
		B.sun_up[h] = B.to_sun[h].y > -.05f;
	}
	B.next = 0;
	B.rays = 0;
	B.used = 0;
	B.skipped = 0;
	B.rays_per_side = u32(ps_r__sgi_opening_rays);
	B.done.clear();
	B.done.reserve(B.sides.size());
	B.random.seed(0x5617);
	B.start = CPU::QPC();
	B.running = true;
	Msg("* SGI: baking the opening light of %u portal sides, %u rays each", u32(B.sides.size()), B.rays_per_side);
	return true;
}

bool CSgi::OpeningBakeStep()
{
	OpeningBake& B = m_opening_bake;
	if (!B.running)
		return false;
	const u64 until = CPU::QPC() + CPU::qpc_freq * OPENING_FRAME_MS / 1000;
	while (B.next < B.sides.size() && CPU::QPC() < until)
	{
		CPortal& P = *(CPortal*)RImplementation.Portals[B.sides[B.next].first];
		svector<Fvector, 8>& poly = P.getPoly();
		const Fvector out = outward(P, B.sides[B.next].second);
		if (B.rays == 0)
		{
			B.used = 0;
			ZeroMemory(B.ata, sizeof(B.ata));
			ZeroMemory(B.sky, sizeof(B.sky));
			ZeroMemory(B.sun, sizeof(B.sun));
			B.sky_rgb.set(0.f, 0.f, 0.f);
			B.sun_rgb.set(0.f, 0.f, 0.f);
			B.area.clear();
			float total = 0.f;
			for (u32 k = 0; k + 2 < poly.size(); ++k)
			{
				Fvector e1, e2, c;
				e1.sub(poly[k + 1], poly[0]);
				e2.sub(poly[k + 2], poly[0]);
				c.crossproduct(e1, e2);
				total += .5f * c.magnitude();
				B.area.push_back(total);
			}
			if (!(total > 0.f))
			{
				B.skipped++;
				B.next++;
				continue;
			}
		}
		Fvector t, b;
		t.crossproduct(_abs(out.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f), out);
		t.normalize();
		b.crossproduct(out, t);
		for (u32 k = 0; k < OPENING_BATCH && B.rays < B.rays_per_side; ++k, ++B.rays)
		{
			// A point of the portal by area; a direction outwards, uniform over the half sphere.
			const float pick = B.random.randF() * B.area.back();
			const u32 tri = _min(u32(std::upper_bound(B.area.begin(), B.area.end(), pick) - B.area.begin()),
			                     u32(B.area.size()) - 1);
			const float r1 = _sqrt(B.random.randF()), r2 = B.random.randF();
			Fvector p;
			p.mul(poly[0], 1.f - r1).mad(poly[tri + 1], r1 * (1.f - r2)).mad(poly[tri + 2], r1 * r2).mad(out, OPENING_LIFT);
			const float z = B.random.randF(), phi = PI_MUL_2 * B.random.randF(), s = _sqrt(_max(1.f - z * z, 0.f));
			Fvector dir;
			dir.mul(out, z).mad(t, s * _cos(phi)).mad(b, s * _sin(phi));
			SgiRay ray;
			TraceRay(p, dir, ray, false);
			float sky, sun[sgi::SUN_HOURS];
			Fvector sky_rgb, sun_rgb;
			if (!OpeningRadiance(ray, p, dir, B.to_sun, B.sun_up, sky, sun, sky_rgb, sun_rgb))
				continue;
			B.used++;
			// L as a function of the direction the light travels into the sector.
			const double basis[4] = {1.0, -dir.x, -dir.y, -dir.z};
			for (int r = 0; r < 4; ++r)
			{
				for (int c = 0; c < 4; ++c)
					B.ata[r][c] += basis[r] * basis[c];
				B.sky[r] += basis[r] * sky;
				for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
					B.sun[h][r] += basis[r] * sun[h];
			}
			B.sky_rgb.add(sky_rgb);
			B.sun_rgb.add(sun_rgb);
		}
		if (B.rays >= B.rays_per_side)
		{
			FinishOpeningSide();
			B.next++;
			B.rays = 0;
		}
	}
	if (B.next < B.sides.size())
		return false;
	m_data.openings = std::move(B.done);
	B.done.clear();
	B.running = false;
	MapOpeningLight();
	Msg("* SGI: opening light baked: %u portal sides in %.1f s", u32(m_data.openings.size()),
	    float(CPU::QPC() - B.start) / float(CPU::qpc_freq));
	if (B.skipped)
		Msg("~ SGI: opening light: %u portal sides left out, under %u rays bringing light or no area", B.skipped,
		    OPENING_MIN_RAYS);
	return true;
}

void CSgi::FinishOpeningSide()
{
	OpeningBake& B = m_opening_bake;
	double inv[4][4];
	if (B.used < OPENING_MIN_RAYS || !invert4(B.ata, inv))
	{
		B.skipped++;
		return;
	}
	sgi::OpeningLight o;
	o.portal = B.sides[B.next].first;
	o.side = B.sides[B.next].second;
	o.centre = portal_centre(*(CPortal*)RImplementation.Portals[o.portal]);
	fit(inv, B.sky, o.sky);
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		fit(inv, B.sun[h], o.sun[h]);
	// The sums are of display chromas, as the samples' (PackColour takes linear ones).
	o.colour = sgi::PackColour(m_data.encoding, sgi::LinearChroma(sgi::Chroma(B.sky_rgb)),
	                           sgi::LinearChroma(sgi::Chroma(B.sun_rgb)));
	B.done.push_back(o);
}

void CSgi::CancelOpeningBake()
{
	OpeningBake& B = m_opening_bake;
	if (!B.running)
		return;
	Msg("SGI: the opening light bake stopped at portal side %u of %u", B.next + 1, u32(B.sides.size()));
	B.running = false;
	B.done.clear();
}

bool CSgi::OpeningBakeStatus() const
{
	const OpeningBake& B = m_opening_bake;
	if (!B.running)
		return false;
	Msg("SGI: baking the opening light: portal side %u of %u, %.0f s so far", B.next + 1, u32(B.sides.size()),
	    float(CPU::QPC() - B.start) / float(CPU::qpc_freq));
	return true;
}
