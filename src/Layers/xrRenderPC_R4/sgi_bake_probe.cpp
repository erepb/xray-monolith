#include "stdafx.h"
#include "sgi_bake_internal.h"

namespace sgi
{
	namespace
	{
		const float PROBE_LAYER = .01f; // the probe lists triangles this close to the point along their normal
		const u32 PROBE_BAKE_RAYS = 1024; // per bake point the probe traces
	}

	float Baker::VanillaHemi(u32 tri, const Fvector& p) const
	{
		const int source = m_vanilla_source[tri];
		if (source == VANILLA_NONE)
			return -1.f;
		const u32 i0 = m_index[tri * 3], i1 = m_index[tri * 3 + 1], i2 = m_index[tri * 3 + 2];
		float bary[3];
		if (!Barycentric(tri, p, bary))
			return -1.f;
		const float b0 = bary[0], b1 = bary[1], b2 = bary[2];
		const Fvector2& a = m_hemi_uv[i0];
		const Fvector2& b = m_hemi_uv[i1];
		const Fvector2& c = m_hemi_uv[i2];
		if (source == VANILLA_VERTEX)
			return a.x * b0 + b.x * b1 + c.x * b2;

		const Lightmap& lm = m_lightmaps[source];
		const float u = a.x * b0 + b.x * b1 + c.x * b2, v = a.y * b0 + b.y * b1 + c.y * b2;
		const float x = clampr(u * float(lm.width) - .5f, 0.f, float(lm.width - 1));
		const float y = clampr(v * float(lm.height) - .5f, 0.f, float(lm.height - 1));
		const u32 x0 = u32(x), y0 = u32(y);
		const u32 x1 = _min(x0 + 1, lm.width - 1), y1 = _min(y0 + 1, lm.height - 1);
		const float fx = x - float(x0), fy = y - float(y0);
		auto at = [&](u32 px, u32 py) { return float(lm.alpha[size_t(py) * lm.width + px]); };
		const float top = at(x0, y0) + fx * (at(x1, y0) - at(x0, y0));
		const float bottom = at(x0, y1) + fx * (at(x1, y1) - at(x0, y1));
		return (top + fy * (bottom - top)) / 255.f;
	}

	void Baker::ProbeSun(const Fvector& p, const Fvector& n, CDB::COLLIDER& collider, ThreadStats& ts)
	{
		if (!m_inputs.sun_known)
		{
			Msg("* SGI probe: no sun position table");
			return;
		}
		if (!m_portal_model)
			BuildPortalModel();
		Msg("* SGI probe: direct sun at the point by game hour (leaves block, as the shadow maps):");
		auto report = [&](LPCSTR when, float hour)
		{
			const Fvector s = SunAt(hour);
			const float elevation = rad2deg(asinf(clampr(s.y, -1.f, 1.f))), azimuth = rad2deg(atan2f(s.x, s.z));
			const float c = n.dotproduct(s);
			if (s.y <= 0.f || c <= 0.f)
			{
				Msg("*   %s sun elevation %5.1f, azimuth %6.1f: the surface faces away", when, elevation, azimuth);
				return;
			}
			u32 blocker;
			float t;
			if (!SunVisible(p, s, ts, &blocker, &t))
			{
				if (blocker != u32(-1))
					Msg("*   %s sun elevation %5.1f, azimuth %6.1f: cos %.3f, blocked by %s at %.2f m", when, elevation,
					    azimuth, c, ShaderName(blocker), t);
				else
					Msg("*   %s sun elevation %5.1f, azimuth %6.1f: cos %.3f, blocked: more than %u layers", when, elevation,
					    azimuth, c, MAX_ALPHA_LAYERS);
				return;
			}
			const u32 portal = CrossedPortal(collider, p, s, m_ray_range);
			string32 through;
			if (portal == u32(-1))
				xr_strcpy(through, "no exterior portal");
			else
				xr_sprintf(through, "portal %u", portal);
			Msg("*   %s sun elevation %5.1f, azimuth %6.1f: cos %.3f, LIT through %s", when, elevation, azimuth, c, through);
		};
		for (u32 h = 0; h < SUN_HOURS; ++h)
		{
			string32 when;
			xr_sprintf(when, "%02u:00", h);
			report(when, float(h));
		}
		string32 now;
		const u32 minutes = u32(m_inputs.game_hour * 60.f + .5f) % (24 * 60);
		xr_sprintf(now, "now (%02u:%02u)", minutes / 60, minutes % 60);
		report(now, m_inputs.game_hour);
	}

	void Baker::ProbeCollapsed(u32 tri, ThreadStats& ts)
	{
		if (!m_collapsed[tri])
		{
			Msg("* SGI probe: triangle %u is not on a collapsed lightmap chart", tri);
			return;
		}
		const auto it = std::upper_bound(m_geom_ranges.begin(), m_geom_ranges.end(), tri,
		                                 [](u32 t, const GeomRange& g) { return t < g.tri; });
		if (it == m_geom_ranges.begin())
			return;
		const GeomRange& g = *(it - 1);
		const u32 end = it != m_geom_ranges.end() ? it->tri : u32(m_normal.size());
		Fbox bounds;
		bounds.invalidate();
		u32 count = 0;
		for (u32 t = g.tri; t < end; ++t)
			if (m_collapsed[t] && !m_debris[t])
			{
				count++;
				for (u32 k = 0; k < 3; ++k)
					bounds.modify(m_verts[m_index[t * 3 + k]]);
			}
		Fvector centre;
		bounds.getcenter(centre);
		Msg("* SGI probe: triangle %u lies on a collapsed lightmap chart of visual %u (%u collapsed triangles, bounds %.2f "
		    "%.2f %.2f .. %.2f %.2f %.2f); their centre %.2f %.2f %.2f is %s the baked boxes, so a bake of them %s its "
		    "collapsed chart mesh",
		    tri, g.visual, count, bounds.min.x, bounds.min.y, bounds.min.z, bounds.max.x, bounds.max.y, bounds.max.z,
		    centre.x, centre.y, centre.z, RangeBox().contains(centre) ? "inside" : "outside",
		    RangeBox().contains(centre) ? "makes" : "does not make");
		const Fvector& n = m_normal[tri];
		Fvector v[3];
		for (u32 k = 0; k < 3; ++k)
			v[k] = m_verts[m_index[tri * 3 + k]];
		Fvector points[7];
		LPCSTR names[7] = {"corner 0", "corner 1", "corner 2", "edge 0-1", "edge 1-2", "edge 2-0", "centroid"};
		for (u32 k = 0; k < 3; ++k)
		{
			points[k] = v[k];
			points[3 + k].lerp(v[k], v[(k + 1) % 3], .5f);
		}
		points[6].add(v[0], v[1]).add(v[2]).div(3.f);
		Msg("* SGI probe: the openness test (seeds differ from the bake's) where its mesh vertices lie; a mesh triangle "
		    "with a corner inside geometry and no lit neighbour to fill it from is left out:");
		for (u32 k = 0; k < 7; ++k)
		{
			Fvector p;
			p.mad(points[k], n, BAKE_LIFT);
			float open = 0.f;
			const bool lit = TestPoint(p, n, hash_u32(k * 2654435761u + 41u), ts, open);
			Msg("*   %s %.3f %.3f %.3f: %s, open %.2f", names[k], points[k].x, points[k].y, points[k].z,
			    lit ? "lit" : "inside geometry", open);
		}
	}

	void Baker::ProbeTexels(u32 tri, const Fvector& q)
	{
		m_probe_map = shared_str();
		const int source = m_vanilla_source[tri];
		if (source < 0)
		{
			Msg("* SGI probe: the hit triangle has no hemi lightmap (%s)",
			    source == VANILLA_VERTEX ? "vertex hemi" : "no vanilla hemi");
			return;
		}
		const Lightmap& lm = m_lightmaps[source];
		const u32 i0 = m_index[tri * 3], i1 = m_index[tri * 3 + 1], i2 = m_index[tri * 3 + 2];
		Fvector e1, e2;
		e1.sub(m_verts[i1], m_verts[i0]);
		e2.sub(m_verts[i2], m_verts[i0]);
		float bary[3];
		if (!Barycentric(tri, q, bary))
			return;
		const float b0 = bary[0], b1 = bary[1], b2 = bary[2];
		const float u = m_hemi_uv[i0].x * b0 + m_hemi_uv[i1].x * b1 + m_hemi_uv[i2].x * b2;
		const float v = m_hemi_uv[i0].y * b0 + m_hemi_uv[i1].y * b1 + m_hemi_uv[i2].y * b2;
		const int cx = clampr(iFloor(u * float(lm.width)), 0, int(lm.width) - 1);
		const int cy = clampr(iFloor(v * float(lm.height)), 0, int(lm.height) - 1);
		m_probe_map = m_inputs.lightmaps[source].first;
		m_probe_tx = u32(cx);
		m_probe_ty = u32(cy);

		// Owner of each texel of the window: the first triangle of this lightmap whose UV triangle holds its centre.
		const int R = 2, D = 2 * R + 1;
		int owner[D][D];
		for (int j = 0; j < D; ++j)
			for (int i = 0; i < D; ++i)
				owner[j][i] = -1;
		const u32 tris = u32(m_normal.size());
		for (u32 t = 0; t < tris; ++t)
		{
			if (m_vanilla_source[t] != source)
				continue;
			Fvector2 uv[3];
			TexelUV(t, lm, uv);
			const float ex1 = uv[1].x - uv[0].x, ey1 = uv[1].y - uv[0].y;
			const float ex2 = uv[2].x - uv[0].x, ey2 = uv[2].y - uv[0].y;
			const float area = ex1 * ey2 - ex2 * ey1;
			if (_abs(area) < 1e-8f)
				continue;
			for (int j = 0; j < D; ++j)
				for (int i = 0; i < D; ++i)
				{
					if (owner[j][i] >= 0)
						continue;
					const float rx = float(cx - R + i) + .5f - uv[0].x, ry = float(cy - R + j) + .5f - uv[0].y;
					const float c1 = (rx * ey2 - ex2 * ry) / area;
					const float c2 = (ex1 * ry - rx * ey1) / area;
					if (c1 >= 0.f && c2 >= 0.f && c1 + c2 <= 1.f)
						owner[j][i] = int(t);
				}
		}
		const Fvector& hn = m_normal[tri];
		const float hd = hn.dotproduct(m_verts[i0]);
		Msg("* SGI probe: hemi lightmap %s, texel %d %d of %ux%u; around it, rows top first: owner (H the hit triangle, = another "
		    "in its plane, o another outdoor face, i an indoor face, . chart border, none) and vanilla hemi x 255",
		    m_probe_map.c_str(), cx, cy, lm.width, lm.height);
		{
			Fvector2 huv[3];
			TexelUV(tri, lm, huv);
			Fvector cr;
			cr.crossproduct(e1, e2);
			Msg("* SGI probe: hit triangle %u in lightmap texels: %.3f %.3f | %.3f %.3f | %.3f %.3f, UV area %.2e texels^2, "
			    "world area %.4f m2",
			    tri, huv[0].x, huv[0].y, huv[1].x, huv[1].y, huv[2].x, huv[2].y,
			    _abs((huv[1].x - huv[0].x) * (huv[2].y - huv[0].y) - (huv[2].x - huv[0].x) * (huv[1].y - huv[0].y)) * .5f,
			    cr.magnitude() * .5f);
		}
		for (int j = 0; j < D; ++j)
		{
			string512 line;
			line[0] = 0;
			for (int i = 0; i < D; ++i)
			{
				const int x = cx - R + i, y = cy - R + j;
				string32 cell;
				if (x < 0 || y < 0 || x >= int(lm.width) || y >= int(lm.height))
					xr_strcpy(cell, "   -    ");
				else
				{
					const int t = owner[j][i];
					char kind = '.';
					if (t == int(tri))
						kind = 'H';
					else if (t >= 0 && m_indoor[t])
						kind = 'i';
					else if (t >= 0)
						kind = m_normal[t].dotproduct(hn) > .99f && _abs(hn.dotproduct(m_verts[m_index[t * 3]]) - hd) < .01f ?
							'=' : 'o';
					xr_sprintf(cell, "   %c %3u", kind, u32(lm.alpha[size_t(y) * lm.width + x]));
				}
				xr_strcat(line, cell);
			}
			Msg("*  %s", line);
		}

		// The bake's own openness test of those texels: OutdoorTexels gives PlaceTexels' order, so the seed is the same.
		const Fbox box = RangeBox();
		xr_vector<OutdoorTexel> texels;
		xr_vector<TexelPoint> candidates;
		TexelMisses misses;
		OutdoorTexels(box, texels, candidates, &misses);
		Msg("* SGI probe: outdoor triangles in the baked boxes on no texel: %u (%.1f m2); their UV centroids on %u texels, %u "
		    "of which no triangle gave a point (vanilla kept)",
		    misses.tris, misses.area, u32(misses.texels.size()), misses.texels_unbaked);
		ThreadStats ts;
		const u32 count = u32(m_test_dirs.size());
		const u32 back_max = u32(HIDDEN_BACK_FRAC * float(count));
		bool tested[D][D] = {};
		bool baked_at[D][D] = {};
		bool inside_at[D][D] = {};
		Fvector point_at[D][D];
		Msg("* SGI probe: those texels as the bake tested them, their candidates grouped into sides (each joins the first "
		    "side whose first candidate it sees) and each side's first candidate tested (%u rays from the point lifted "
		    "%.0f mm; inside geometry above %u back faces); the first open side is the bake side, the open side after it "
		    "with the most candidates the far side:",
		    count, BAKE_LIFT * 1000.f, back_max);
		xr_vector<TexelSide> sides;
		for (u32 i = 0; i < texels.size(); ++i)
		{
			const OutdoorTexel& t = texels[i];
			const int x = int(t.texel % lm.width), y = int(t.texel / lm.width);
			if (int(t.map) != source || _abs(x - cx) > R || _abs(y - cy) > R)
				continue;
			tested[y - cy + R][x - cx + R] = true;
			const TexelSidePick pick = TexelSides(t, i, candidates, ts, sides);
			for (u32 s = 0; s < sides.size(); ++s)
			{
				const TexelSide& side = sides[s];
				const u32 k = side.first;
				const TexelPoint& c = candidates[t.first + k];
				const Fvector& tn = m_normal[c.tri];
				const Fvector& p = side.p;
				Fvector ft, fb;
				make_frame(tn, texel_seed(i, k), ft, fb);
				u32 sky = 0, back = 0, nearest_tri = u32(-1);
				float nearest = flt_max;
				for (const Fvector& d : m_test_dirs)
				{
					const Fvector dir = frame_dir(ft, fb, tn, d);
					Hit h;
					if (!Trace(p, dir, ts, h))
					{
						if (dir.y > 0.f)
							sky++;
						continue;
					}
					if (OpaqueBack(h.tri, dir))
					{
						back++;
						if (h.t < nearest)
						{
							nearest = h.t;
							nearest_tri = h.tri;
						}
					}
				}
				const float open = _min(float(sky) / float(count) / _max((1.f + tn.y) * .5f, .05f), 1.f);
				const FloorTest floor = Floorless(p, tn, texel_seed(i, k), ts);
				LPCSTR verdict = !side.open ? "inside geometry" : s == pick.bake_side ? "the bake side"
					: s == pick.far_side ? "the far side" : "open";
				string256 nearest_text;
				if (nearest_tri != u32(-1))
					xr_sprintf(nearest_text, ", nearest back face %.3f m away on %s (triangle %u)", nearest,
					           ShaderName(nearest_tri), nearest_tri);
				else
					nearest_text[0] = 0;
				Msg("*   texel %d %d, side %u of %u: %u of %u candidates, the first candidate %u (%s point): triangle %u, "
				    "point %.3f %.3f %.3f, normal %.2f %.2f %.2f; %u back faces%s; %u of %u floor rays used without a "
				    "floor; open %.2f: %s",
				    x, y, s + 1, u32(sides.size()), side.count, t.count, k + 1,
				    t.grid ? "grid" : t.strip ? "strip" : "collapsed chart", c.tri, c.p.x, c.p.y, c.p.z, tn.x, tn.y, tn.z,
				    back, nearest_text, floor.none, floor.used, open, verdict);
			}
			const bool inside = pick.bake_side == u32(-1);
			inside_at[y - cy + R][x - cx + R] = inside;
			if (!inside)
			{
				const TexelSide& bake = sides[pick.bake_side];
				baked_at[y - cy + R][x - cx + R] = true;
				point_at[y - cy + R][x - cx + R] = bake.p;
				if (pick.far_side != u32(-1))
				{
					const TexelSide& far_side = sides[pick.far_side];
					const TexelPoint& f = candidates[t.first + far_side.first];
					Msg("*     split: %u candidates on the bake side, %u on other open sides (far side point %.3f %.3f "
					    "%.3f), %u inside geometry; the bake side's light stored; a lattice zone site",
					    bake.count, pick.open - bake.count, f.p.x, f.p.y, f.p.z, t.count - pick.open);
				}
				else
					Msg("*     not split: %u candidates on the bake side, %u inside geometry", bake.count,
					    t.count - bake.count);
			}
			else
				Msg("*   texel %d %d: a baked neighbour's light, else vanilla", x, y);
		}
		for (int j = 0; j < D; ++j)
			for (int i = 0; i < D; ++i)
				if (owner[j][i] >= 0 && !tested[j][i])
					Msg("*   texel %d %d: owned by triangle %d but not tested (indoor, a tree, outside the box or a "
					    "transparent texel)",
					    cx - R + i, cy - R + j, owner[j][i]);
		// Neighbouring tested texels with an occluder between their bake points (PlaceTexels' pairs, a neighbour inside
		// geometry stepped over, without its distance limit of ZONE_PAIR_SPAN texels).
		for (int j = 0; j < D; ++j)
			for (int i = 0; i < D; ++i)
				for (int k = 0; k < 2; ++k)
				{
					if (!baked_at[j][i])
						continue;
					int ni = i + 1 - k, nj = j + k;
					if (ni < D && nj < D && inside_at[nj][ni])
					{
						ni += 1 - k;
						nj += k;
					}
					if (ni >= D || nj >= D || !baked_at[nj][ni])
						continue;
					Fvector dir;
					dir.sub(point_at[nj][ni], point_at[j][i]);
					const float len = dir.magnitude();
					Hit h;
					if (len < 1e-4f || !Trace(point_at[j][i], dir.div(len), ts, h, len))
						continue;
					Msg("*   texels %d %d and %d %d: an occluder between their bake points (%.3f m apart), a lattice zone "
					    "site", cx - R + i, cy - R + j, cx - R + ni, cy - R + nj, len);
				}
	}

	void Baker::Probe()
	{
		SetStage("probe");
		m_probe_hit = false;
		m_probe_tree_visual = u32(-1);
		CDB::COLLIDER collider;
		ThreadStats ts;
		Fvector view = m_inputs.probe_dir;
		view.normalize();
		Hit hit;
		if (!Trace(m_inputs.probe_origin, view, ts, hit))
		{
			Msg("* SGI probe: the view ray hits nothing");
			return;
		}
		Fvector n = m_normal[hit.tri];
		const bool front = n.dotproduct(view) < 0.f;
		if (!front)
			n.invert();
		Fvector q, p;
		q.mad(m_inputs.probe_origin, view, hit.t);
		p.mad(q, n, BAKE_LIFT);
		p = LiftOff(p, n, ts);
		m_probe_hit = true;
		m_probe_point = q;
		m_probe_normal = n;
		Msg("* SGI probe: view ray hits %s face of %s at %.2f m, point %.2f %.2f %.2f, normal %.2f %.2f %.2f, vanilla hemi %.3f",
		    front ? "the front" : "the BACK", ShaderName(hit.tri), hit.t, q.x, q.y, q.z, n.x, n.y, n.z,
		    VanillaHemi(hit.tri, q));
		if (m_twin[hit.tri] != u32(-1))
			Msg("* SGI probe: triangle %u has a twin facing the other way on the same points: triangle %u", hit.tri,
			    m_twin[hit.tri]);
		else if (m_class[hit.tri] == SHADER_OPAQUE && !m_no_samples[hit.tri])
		{
			const bool turned = m_shell[hit.tri] != 0;
			Fvector own = m_normal[hit.tri];
			if (turned)
				own.invert();
			ThreadStats shell_ts;
			ShellTest inner, outer;
			bool outer_open = false;
			InvertedShell(hit.tri, own, shell_ts, &inner, &outer, &outer_open);
			Msg("* SGI probe: thin shell test of triangle %u (%u test rays within %.2f m, %u needed): from its modelled "
			    "front %u on the front of its own visual, %u on a back face; from its modelled back %u and %u, the point "
			    "there %s: %s",
			    hit.tri, u32(m_ring_test_dirs.size()), SHELL_REACH, SHELL_NEAR, inner.own, inner.back, outer.own,
			    outer.back, outer_open ? "outside geometry" : "inside geometry",
			    turned ? "turned, an inverted shell" : "kept");
		}
		if (ts.facing)
		{
			const FacingCell& c = ts.facing_cells.begin()->second;
			Msg("* SGI probe: the point faces the front of %s (triangle %u) %.3f m ahead, seen only through its back: "
			    "moved %.0f mm beyond it, to %.3f %.3f %.3f",
			    ShaderName(c.tri), c.tri, c.gap, BAKE_LIFT * 1000.f, p.x, p.y, p.z);
		}
		else if (ts.facing_solid)
			Msg("* SGI probe: the point faces the front of an opaque surface within %.0f mm with a solid beyond it: not "
			    "moved", FACING_GAP * 1000.f);
		else if (ts.facing_buried)
			Msg("* SGI probe: the point faces the front of an opaque surface within %.0f mm, the point beyond it is "
			    "inside geometry: not moved", FACING_GAP * 1000.f);
		else if (ts.facing_open)
			Msg("* SGI probe: the point faces the front of an opaque surface within %.0f mm that is seen from its "
			    "front: not moved", FACING_GAP * 1000.f);
		ProbeFloor(p, n, ts);
		ProbeTexels(hit.tri, q);
		ProbeCollapsed(hit.tri, ts);
		ProbeTreePoints(hit.tri, q, ts);
		ProbeLayers(q, n, collider);

		struct Count
		{
			u32 front = 0;
			u32 back = 0;
			u32 through = 0;
			float nearest = flt_max;
		};
		xr_map<u16, Count> counts;
		xr_vector<Fvector> dirs;
		const u32 rays = 512;
		cosine_dirs(rays, dirs);
		Fvector t, b;
		make_frame(n, 1, t, b);
		// The windows the bake would aim at from this point, with its budgets at the bake's ray count; none outdoors.
		const u32 bake_rays = _max(1u, m_inputs.rays);
		const u32 grid_budget = u32(m_inputs.portal_grid * float(bake_rays) + .5f);
		const u32 round_budget = u32(m_inputs.portal_rays * float(bake_rays) + .5f);
		SampleWindow found[PORTAL_MAX];
		u32 found_count = 0;
		if ((grid_budget || round_budget) && !m_portals.empty() && m_indoor[hit.tri])
		{
			BuildWindows();
			found_count = FindWindows(p, n, found);
		}
		u32 sky = 0, below = 0, lost = 0, sky_windows = 0;
		for (const Fvector& d : dirs)
		{
			const Fvector dir = frame_dir(t, b, n, d);
			Fvector o = p;
			float travelled = 0.f;
			bool done = false;
			for (u32 layer = 0; layer < MAX_ALPHA_LAYERS && !done; ++layer)
			{
				RayTree::Hit r;
				if (!Nearest(o, dir, m_ray_range - travelled, ts, r))
				{
					if (dir.y > 0.f)
					{
						sky++;
						if (found_count && FirstWindow(p, dir, found, found_count) >= 0)
							sky_windows++;
					}
					else
						below++;
					done = true;
					break;
				}
				const u32 tri = HitTri(ts, r.tri);
				Count& c = counts[m_shader[tri]];
				if (!Opaque(tri, r.u, r.v) || LeafPass(tri, o, dir))
				{
					c.through++;
					const float step = r.t + ALPHA_STEP;
					o.mad(dir, step);
					travelled += step;
					continue;
				}
				if (OpaqueBack(tri, dir))
					c.back++;
				else
					c.front++;
				c.nearest = _min(c.nearest, travelled + r.t);
				done = true;
			}
			if (!done)
				lost++;
		}
		Msg("* SGI probe: %u cosine rays: %u reach the sky, %u escape below the horizon, %u stopped after %u transparent layers; direct sky V %.4f, openness %.3f",
		    rays, sky, below, lost, MAX_ALPHA_LAYERS, float(sky) / float(rays),
		    float(sky) / float(rays) / _max((1.f + n.y) * .5f, .05f));
		if (found_count)
		{
			u32 grid[PORTAL_MAX], rounds[PORTAL_MAX], reached[PORTAL_MAX], leaves[PORTAL_MAX];
			const u32 planned = PlanWindows(found, found_count, grid_budget, round_budget, grid, rounds);
			// The window estimate repeated with other seeds: its spread shows whether a few rays dominate it.
			const u32 REPEATS = 8;
			float totals[REPEATS];
			float sky_e[PORTAL_MAX], largest[PORTAL_MAX];
			WindowScratch ws;
			for (u32 rep = 0; rep < REPEATS; ++rep)
			{
				for (u32 i = 0; i < found_count; ++i)
					sky_e[i] = largest[i] = 0.f;
				SampleWindows(p, n, found, found_count, grid, rounds, rep + 1, ws, reached, leaves,
				              [&](u32 i, const Fvector& dir, float weight)
				              {
					              Hit h;
					              if (Trace(p, dir, ts, h))
						              return h.t;
					              if (dir.y > 0.f)
					              {
						              const float c = weight * dir.dotproduct(n);
						              sky_e[i] += c;
						              largest[i] = _max(largest[i], c);
					              }
					              return flt_max;
				              });
				totals[rep] = 0.f;
				for (u32 i = 0; i < found_count; ++i)
				{
					totals[rep] += sky_e[i];
					if (!rep)
						Msg("*   window: portal %u, %.4f of an open hemisphere, grid %ux%u + %u rays in rounds, %u reached it, %u "
						    "quadtree leaves; direct sky V %.4f through it, its largest ray %.0f%% of that",
						    m_portals[found[i].window].index, found[i].phi / PI, grid[i], grid[i], rounds[i], reached[i],
						    leaves[i], sky_e[i] / PI, sky_e[i] > 0.f ? 100.f * largest[i] / sky_e[i] : 0.f);
				}
			}
			const float first = totals[0];
			float mean = 0.f;
			for (float v : totals)
				mean += v / float(REPEATS);
			std::sort(totals, totals + REPEATS);
			Msg("* SGI probe: direct sky V through the windows %.4f from %u window rays (%u seeds: min %.4f, median %.4f, mean "
			    "%.4f, max %.4f); %.4f from the cosine rays (%u of %u)",
			    first / PI, planned, REPEATS, totals[0] / PI, .5f * (totals[REPEATS / 2 - 1] + totals[REPEATS / 2]) / PI,
			    mean / PI, totals[REPEATS - 1] / PI, float(sky_windows) / float(rays), sky_windows, rays);
		}
		else
			Msg("* SGI probe: no windows aimed at from this point (grid %.2f, rounds %.2f)", m_inputs.portal_grid,
			    m_inputs.portal_rays);
		ProbeSun(p, n, collider, ts);
		xr_vector<std::pair<u32, u16>> order;
		for (const auto& it : counts)
			order.emplace_back(it.second.front + it.second.back + it.second.through, it.first);
		std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
		for (u32 i = 0; i < order.size() && i < 16; ++i)
		{
			const Count& c = counts[order[i].second];
			const u16 id = order[i].second;
			const u8 cls = id < m_inputs.shader_class.size() ? m_inputs.shader_class[id] : SHADER_SKIP;
			Msg("*   %4u front %4u back %4u through, nearest %6.2f m  %-12s albedo %.3f%s  %s", c.front, c.back, c.through,
			    c.nearest == flt_max ? -1.f : c.nearest, class_name[cls], id < m_albedo.size() ? m_albedo[id] : 0.f,
			    id < m_inputs.shader_albedo.size() && m_inputs.shader_albedo[id] >= 0.f ? "" : " (fallback)",
			    id < m_inputs.shader_names.size() ? m_inputs.shader_names[id].c_str() : "?");
		}
		ProbeBakePoints(q, ts);
		ProbePatchSplit(q, hit.tri, ts);
	}

	void Baker::ProbeTreePoints(u32 tri, const Fvector& q, ThreadStats& ts)
	{
		auto range = std::upper_bound(m_geom_ranges.begin(), m_geom_ranges.end(), tri,
		                              [](u32 t, const GeomRange& g) { return t < g.tri; });
		if (range == m_geom_ranges.begin())
			return;
		const u32 visual = (range - 1)->visual;
		const u32* corner = &m_index[size_t(tri) * 3];
		const TreeVisual* tree = nullptr;
		for (const TreeVisual& v : m_tree_visuals)
			if (v.visual == visual && corner[0] >= v.first && corner[0] < v.first + v.count)
				tree = &v;
		if (!tree)
		{
			if (visual < m_inputs.tree_keys.size() && m_inputs.tree_keys[visual])
				Msg("* SGI probe: visual %u is a tree placement the bake does not light (no vertex normals)", visual);
			return;
		}
		auto hemi_of = [&](u32 vert) { return _max(TreeHemi(*tree, vert - tree->first), 0.f); };
		Fvector e1, e2, e;
		e1.sub(m_verts[corner[1]], m_verts[corner[0]]);
		e2.sub(m_verts[corner[2]], m_verts[corner[0]]);
		e.sub(q, m_verts[corner[0]]);
		const float d11 = e1.dotproduct(e1), d12 = e1.dotproduct(e2), d22 = e2.dotproduct(e2);
		const float d1 = e.dotproduct(e1), d2 = e.dotproduct(e2), den = d11 * d22 - d12 * d12;
		const float w1 = den > 0.f ? (d22 * d1 - d12 * d2) / den : 0.f;
		const float w2 = den > 0.f ? (d11 * d2 - d12 * d1) / den : 0.f;
		const float hemi = (1.f - w1 - w2) * hemi_of(corner[0]) + w1 * hemi_of(corner[1]) + w2 * hemi_of(corner[2]);
		float low = flt_max, high = -flt_max;
		for (u32 k = 0; k < tree->count; ++k)
		{
			low = _min(low, m_verts[tree->first + k].y);
			high = _max(high, m_verts[tree->first + k].y);
		}
		m_probe_tree_visual = visual;
		m_probe_tree_hemi = hemi;
		Msg("* SGI probe: tree placement %016llx (visual %u, %u vertices, %.2f m tall from y %.2f): hemi byte %.3f at the "
		    "point (corners %.3f %.3f %.3f), the point %.2f m above its lowest vertex",
		    m_inputs.tree_keys[visual], visual, tree->count, high - low, low, hemi, hemi_of(corner[0]),
		    hemi_of(corner[1]), hemi_of(corner[2]), q.y - low);
		if (tree->model != u32(-1))
		{
			auto vanilla_of = [&](u32 vert) { return float(m_tree_vanilla[tree->vertex + vert - tree->first]) / 255.f; };
			Msg("* SGI probe: its hemi bytes are its model's (lit alone); vanilla's at the point %.3f",
			    (1.f - w1 - w2) * vanilla_of(corner[0]) + w1 * vanilla_of(corner[1]) + w2 * vanilla_of(corner[2]));
		}

		xr_vector<u32> order;
		TreePoints(*tree, order);
		const u32 n = u32(order.size());
		u32 low_points = 0;
		for (u32 k : order)
			low_points += m_verts[tree->first + k].y - low < TREE_LOW_HEIGHT;
		const u32 rays = 256;
		xr_vector<Fvector> dirs;
		cosine_dirs(rays, dirs);
		auto direct_sky = [&](const Fvector& p, const Fvector& pn)
		{
			Fvector t, b;
			make_frame(pn, 1, t, b);
			u32 sky = 0;
			for (const Fvector& d : dirs)
			{
				const Fvector dir = frame_dir(t, b, pn, d);
				Fvector o = p;
				float travelled = 0.f;
				for (u32 layer = 0; layer < MAX_ALPHA_LAYERS; ++layer)
				{
					RayTree::Hit r;
					if (!Nearest(o, dir, m_ray_range - travelled, ts, r))
					{
						sky += dir.y > 0.f;
						break;
					}
					const u32 hit_tri = HitTri(ts, r.tri);
					if (Opaque(hit_tri, r.u, r.v) && !LeafPass(hit_tri, o, dir))
						break;
					const float step = r.t + ALPHA_STEP;
					o.mad(dir, step);
					travelled += step;
				}
			}
			return float(sky) / float(rays);
		};
		Msg("* SGI probe: its %u bake points (TreePoints: %u within %.1f m of its lowest vertex), by ascending hemi byte; "
		    "the floor test's seeds differ from the bake's, direct sky V from %u cosine rays (no bounce):", n, low_points,
		    TREE_LOW_HEIGHT, rays);
		struct Lit
		{
			float hemi;
			float V;
		};
		xr_vector<Lit> lit;
		for (u32 i = 0; i < n; ++i)
		{
			const u32 k = order[i];
			const Fvector& pn = m_tree_normal[tree->vertex + k];
			const Fvector& v = m_verts[tree->first + k];
			Fvector p;
			p.mad(v, pn, BAKE_LIFT);
			float open = 0.f;
			const bool hidden = pn.magnitude() < .5f || !TestPoint(p, pn, hash_u32(i * 2654435761u + 29u), ts, open);
			const float h = TreeHemi(*tree, k);
			if (hidden)
			{
				Msg("*   hemi byte %.3f, %5.2f m up, normal %5.2f %5.2f %5.2f: inside geometry", h, v.y - low, pn.x, pn.y,
				    pn.z);
				continue;
			}
			const float V = direct_sky(p, pn);
			lit.push_back({h, V});
			Msg("*   hemi byte %.3f, %5.2f m up, normal %5.2f %5.2f %5.2f: direct sky V %.3f", h, v.y - low, pn.x, pn.y,
			    pn.z, V);
		}
		const u32 m = u32(lit.size());
		const u32 groups = _min(m, TREE_BINS);
		Msg("* SGI probe: the %u lit points in the %u bins PackTrees keeps:", m, groups);
		for (u32 g = 0; g < groups; ++g)
		{
			const u32 begin = g * m / groups, end = (g + 1) * m / groups;
			float sum_hemi = 0.f, sum_v = 0.f;
			for (u32 i = begin; i < end; ++i)
			{
				sum_hemi += lit[i].hemi;
				sum_v += lit[i].V;
			}
			Msg("*   bin %u: %u points, mean hemi byte %.3f, mean direct sky V %.3f", g, end - begin,
			    sum_hemi / float(end - begin), sum_v / float(end - begin));
		}
	}

	void Baker::ProbeFloor(const Fvector& p, const Fvector& n, ThreadStats& ts) const
	{
		// The bake turns each point's rays by its own seed; the probe's point takes 1.
		const u32 seed = 1;
		float open = 0.f;
		PointTest pt;
		const bool outside = TestPoint(p, n, seed, ts, open, m_test_dirs, &pt);
		const u32 back_max = u32(HIDDEN_BACK_FRAC * float(m_test_dirs.size()));
		const u32 behind_max = u32(BEHIND_FRAC * float(m_sphere_dirs.size()));
		Msg("* SGI probe: floor test of the point lifted %.0f mm (seed %u): %u of %u test rays on back faces (inside "
		    "above %u), %u reach the sky; %u of %u rays in all directions on the back of a surface seen from its front "
		    "within %.0f cm (behind it above %u); %u of %u floor rays used without a floor (buried with no sky ray, "
		    "more than half of at least %u used): %s",
		    BAKE_LIFT * 1000.f, seed, pt.back, u32(m_test_dirs.size()), back_max, pt.sky, pt.behind,
		    u32(m_sphere_dirs.size()), FACING_REACH * 100.f, behind_max, pt.floor.none, pt.floor.used, FLOOR_MIN_USED,
		    outside ? "outside geometry"
		    : pt.back > back_max ? "inside geometry (back faces)"
		    : pt.behind > behind_max ? "behind a surface" : "inside geometry (no floor)");
		FloorRays(p, n, seed, ts);
	}

	void Baker::ProbePatchSplit(const Fvector& q, u32 tri, ThreadStats& ts)
	{
		const float c = m_inputs.spacing;
		const Ivector3 base = {iFloor(q.x / c), iFloor(q.y / c), iFloor(q.z / c)};
		const Fvector& n = m_normal[tri];
		const float d = n.dotproduct(m_verts[m_index[tri * 3]]);
		static const char axis_name[3] = {'x', 'y', 'z'};
		Msg("* SGI probe: the probed triangle's patch at the 8 lattice corners, split over the region grid from the "
		    "triangles in its plane (debris left out), as a lattice zone brick is; rows in ascending order, a letter per "
		    "cell by part (A the heaviest), '.' no surface; between cells '-' / '|' a clear link, 'x' a blocked one");
		const u32 tris = u32(m_normal.size());
		for (int corner = 0; corner < 8; ++corner)
		{
			const Ivector3 lq = {base.x + (corner & 1), base.y + ((corner >> 1) & 1), base.z + (corner >> 2)};
			Fbox support;
			support.set(float(lq.x) * c - c, float(lq.y) * c - c, float(lq.z) * c - c, float(lq.x) * c + c,
			            float(lq.y) * c + c, float(lq.z) * c + c);
			xr_vector<u32> list;
			for (u32 t = 0; t < tris; ++t)
			{
				if (m_debris[t] || m_normal[t].dotproduct(n) < PATCH_COS || !support.intersect(TriBox(t)))
					continue;
				bool within = true;
				for (u32 k = 0; k < 3 && within; ++k)
					within = _abs(n.dotproduct(m_verts[m_index[t * 3 + k]]) - d) <= PATCH_SLAB;
				if (within)
					list.push_back(t);
			}
			const Ivector3 bc = {FloorDiv(lq.x, BRICK_DIM), FloorDiv(lq.y, BRICK_DIM), FloorDiv(lq.z, BRICK_DIM)};
			const u32 local = LocalPoint(lq.x, lq.y, lq.z, bc.x, bc.y, bc.z);
			PatchGrid grid;
			grid.tri = tri;
			Brick brick;
			xr_vector<BakeSample> bake;
			PlaceBrick(bc, list, ts, brick, bake, 1ull << local, &grid);
			if (!grid.logged)
			{
				Msg("*   corner %d %d %d: the patch has no surface in the point's support (%u triangles in its plane)",
				    lq.x, lq.y, lq.z, u32(list.size()));
				continue;
			}
			Msg("*   corner %d %d %d: %u triangles in the plane, %u parts; columns %c from %.3f, rows %c from %.3f, "
			    "%.3f m per cell", lq.x, lq.y, lq.z, u32(list.size()), grid.parts, axis_name[grid.axes[0]],
			    grid.base[0], axis_name[grid.axes[1]], grid.base[1], grid.step);
			for (u32 k = 0; k < grid.parts && k < 26; ++k)
			{
				const u32 r = grid.region[k];
				Msg("*     part %c: cells %u..%u along %c, %u..%u along %c", char('A' + k), r & 15, ((r >> 4) & 15) - 1,
				    axis_name[grid.axes[0]], (r >> 8) & 15, ((r >> 12) & 15) - 1, axis_name[grid.axes[1]]);
			}
			for (u32 j = 0; j < REGION_STEPS; ++j)
			{
				string256 cells_line, links_line;
				u32 at = 0, at_links = 0;
				for (u32 i = 0; i < REGION_STEPS; ++i)
				{
					const u32 a = j * REGION_STEPS + i;
					const u8 p = grid.part[a];
					cells_line[at++] = p ? (p <= 26 ? char('A' + p - 1) : '?') : '.';
					const u8 l = grid.link[a];
					cells_line[at++] = (l & 1) ? ((l & 4) ? '-' : 'x') : ' ';
					links_line[at_links++] = (l & 2) ? ((l & 8) ? '|' : 'x') : ' ';
					links_line[at_links++] = ' ';
				}
				cells_line[at] = 0;
				links_line[at_links] = 0;
				Msg("*     %2u %s  %c %.3f", j, cells_line, axis_name[grid.axes[1]],
				    grid.base[1] + (float(j) + .5f) * grid.step);
				if (j + 1 < REGION_STEPS)
					Msg("*        %s", links_line);
			}
			// Clear links beside a blocked one across the same barrier: where parts join around it.
			for (u32 j = 0; j < REGION_STEPS; ++j)
				for (u32 i = 0; i < REGION_STEPS; ++i)
				{
					const u32 a = j * REGION_STEPS + i;
					for (u32 e = 0; e < 2; ++e)
					{
						const u8 l = grid.link[a];
						if (!((l >> e) & 1) || !((l >> (e + 2)) & 1))
							continue;
						const u32 b = e ? a + REGION_STEPS : a + 1;
						bool beside_block = false;
						const int di = e ? 1 : 0, dj = e ? 0 : 1;
						for (int s = -1; s <= 1; s += 2)
						{
							const int ni = int(i) + s * di, nj = int(j) + s * dj;
							if (ni < 0 || nj < 0 || ni >= int(REGION_STEPS) || nj >= int(REGION_STEPS))
								continue;
							const u8 nl = grid.link[u32(nj) * REGION_STEPS + u32(ni)];
							beside_block = beside_block || (((nl >> e) & 1) && !((nl >> (e + 2)) & 1));
						}
						if (!beside_block)
							continue;
						const Fvector& pa = grid.point[a];
						const Fvector& pb = grid.point[b];
						Msg("*     clear link beside a blocked one: cell %u %u (%.3f %.3f %.3f) to %u %u (%.3f %.3f %.3f)", i, j,
						    pa.x, pa.y, pa.z, e ? i : i + 1, e ? j + 1 : j, pb.x, pb.y, pb.z);
					}
				}
		}
	}

	LPCSTR Baker::ShaderName(u32 tri) const
	{
		const u16 id = m_shader[tri];
		return id < m_inputs.shader_names.size() ? m_inputs.shader_names[id].c_str() : "?";
	}

	void Baker::ProbeLayers(const Fvector& q, const Fvector& n, CDB::COLLIDER& collider)
	{
		Msg("* SGI probe: ray model as the bake's: %u debris triangles left out (found %s); triangles covering the point "
		    "within %.0f mm of it along their normal, debris included:",
		    m_stats.tris_debris, m_inputs.whole_level ? "over the whole level" : "over the baked boxes", PROBE_LAYER * 1000.f);
		Fbox near_box;
		near_box.set(q, q);
		near_box.grow(PROBE_LAYER);
		const u32 tris = u32(m_normal.size());
		for (u32 t = 0; t < tris; ++t)
		{
			if (!near_box.intersect(TriBox(t)))
				continue;
			const Fvector& tn = m_normal[t];
			const Fvector* v[3] = {&m_verts[m_index[t * 3]], &m_verts[m_index[t * 3 + 1]], &m_verts[m_index[t * 3 + 2]]};
			Fvector rel;
			rel.sub(q, *v[0]);
			const float dist = tn.dotproduct(rel);
			if (_abs(dist) > PROBE_LAYER)
				continue;
			Fvector proj;
			proj.mad(q, tn, -dist);
			bool inside = true;
			for (u32 k = 0; k < 3 && inside; ++k)
			{
				Fvector edge, to, cross;
				edge.sub(*v[(k + 1) % 3], *v[k]);
				to.sub(proj, *v[k]);
				cross.crossproduct(edge, to);
				inside = cross.dotproduct(tn) >= -1e-6f;
			}
			if (!inside)
				continue;
			LPCSTR role = m_debris[t] ? "debris: not in the ray model, no samples"
				: m_no_samples[t] ? "occluder, no samples (moving)"
				: !m_indoor[t] ? "occluder, no samples (outdoor sector)"
				: "occluder with samples";
			Msg("*   triangle %u %s %s: normal %.2f %.2f %.2f (cos %+.2f to the hit's), point %+.1f mm along it; %s; vertices "
			    "%.3f %.3f %.3f | %.3f %.3f %.3f | %.3f %.3f %.3f",
			    t, class_name[m_class[t]], ShaderName(t), tn.x, tn.y, tn.z, tn.dotproduct(n), dist * 1000.f, role, v[0]->x,
			    v[0]->y, v[0]->z, v[1]->x, v[1]->y, v[1]->z, v[2]->x, v[2]->y, v[2]->z);
			if (m_class[t] == SHADER_OPAQUE)
				continue;
			Fbox region = TriBox(t);
			region.grow(DEBRIS_GAP + .01f);
			CDB::MODEL opaque;
			xr_vector<u32> opaque_tri;
			DebrisPoint points[2 * DEBRIS_POINTS];
			if (!BuildOpaqueModel(region, opaque, opaque_tri, nullptr))
			{
				Msg("*     debris test: no opaque triangles near it");
				continue;
			}
			const bool debris = DebrisTest(t, opaque, opaque_tri, collider, points);
			Msg("*     debris test: %s", debris ? "debris" : "kept");
			for (u32 i = 0; i < 2 * DEBRIS_POINTS; ++i)
			{
				const DebrisPoint& d = points[i];
				const u32 k = i % DEBRIS_POINTS;
				if (k == 0)
					Msg("*       %s:", i ? "in front (along the normal)" : "behind (against the normal)");
				if (!d.hit)
					Msg("*         %s %.3f %.3f %.3f: no opaque surface within %.0f mm  <- fails", k ? "corner" : "centre",
					    d.p.x, d.p.y, d.p.z, DEBRIS_GAP * 1000.f);
				else
					Msg("*         %s %.3f %.3f %.3f: %s at %.1f mm, facing it with cos %+.2f%s%s", k ? "corner" : "centre",
					    d.p.x, d.p.y, d.p.z, ShaderName(d.tri), d.dist * 1000.f, d.cos,
					    d.twin_back ? " (the back of a two-sided base, taken as its twin's front)" : "",
					    d.cos < DEBRIS_COS ? "  <- fails" : "");
			}
		}
	}

	void Baker::ProbeBakePoints(const Fvector& q, ThreadStats& ts)
	{
		const float c = m_inputs.spacing;
		const float B = float(BRICK_DIM) * c;
		const Ivector3 base = {iFloor(q.x / c), iFloor(q.y / c), iFloor(q.z / c)};
		Msg("* SGI probe: the samples at the 8 lattice corners placed again as the bake places them (lattice %.3f m), with "
		    "what %u cosine rays from each bake point hit first:", c, PROBE_BAKE_RAYS);

		struct Placed
		{
			Ivector3 coord;
			Brick brick;
			xr_vector<BakeSample> bake; // parallel to brick.samples
		};
		xr_vector<Placed> placed;
		placed.reserve(8);
		const u32 tris = u32(m_normal.size());
		auto brick_at = [&](const Ivector3& bc) -> const Placed&
		{
			for (const Placed& p : placed)
				if (p.coord.x == bc.x && p.coord.y == bc.y && p.coord.z == bc.z)
					return p;
			// The supports (one spacing around each lattice point) of the brick's points.
			Fbox box;
			box.set(float(bc.x) * B - c, float(bc.y) * B - c, float(bc.z) * B - c, float(bc.x + 1) * B, float(bc.y + 1) * B,
			        float(bc.z + 1) * B);
			xr_vector<u32> list;
			for (u32 t = 0; t < tris; ++t)
				if (!m_debris[t] && !m_no_samples[t] && m_indoor[t] && box.intersect(TriBox(t)))
					list.push_back(t);
			placed.push_back({bc, Brick(), {}});
			PlaceBrick(bc, list, ts, placed.back().brick, placed.back().bake);
			return placed.back();
		};

		xr_vector<Fvector> dirs;
		cosine_dirs(PROBE_BAKE_RAYS, dirs);
		struct Group
		{
			u32 rays = 0;
			float nearest = flt_max;
			u32 tri = 0;
		};
		for (int corner = 0; corner < 8; ++corner)
		{
			const Ivector3 lq = {base.x + (corner & 1), base.y + ((corner >> 1) & 1), base.z + (corner >> 2)};
			const Ivector3 bc = {FloorDiv(lq.x, BRICK_DIM), FloorDiv(lq.y, BRICK_DIM), FloorDiv(lq.z, BRICK_DIM)};
			const Placed& at = brick_at(bc);
			const Brick& brick = at.brick;
			const u32 local = LocalPoint(lq.x, lq.y, lq.z, bc.x, bc.y, bc.z);
			u32 first = 0;
			for (u32 i = 0; i < local; ++i)
				first += brick.counts[i];
			Msg("*   corner %d %d %d: %u samples", lq.x, lq.y, lq.z, brick.counts[local]);
			for (u32 k = 0; k < brick.counts[local]; ++k)
			{
				const BakeSample& bs = at.bake[first + k];
				Msg("*     n %5.2f %5.2f %5.2f, plane %+.3f m from the point, bake point %.3f %.3f %.3f on a triangle with "
				    "normal %.2f %.2f %.2f%s",
				    bs.pn.x, bs.pn.y, bs.pn.z, bs.pn.dotproduct(q) - bs.pd, bs.p.x, bs.p.y, bs.p.z, bs.n.x, bs.n.y, bs.n.z,
				    bs.hidden ? ", HIDDEN (traces no light rays)" : "");
				if (bs.hidden)
					continue;
				Fvector t, b;
				make_frame(bs.n, 1, t, b);
				u32 sky = 0, below = 0, close = 0;
				xr_map<u32, Group> groups; // by shader id * 2 + 1 for the back face
				for (const Fvector& d : dirs)
				{
					const Fvector dir = frame_dir(t, b, bs.n, d);
					Hit h;
					if (!Trace(bs.p, dir, ts, h))
					{
						if (dir.y > 0.f)
							sky++;
						else
							below++;
						continue;
					}
					if (h.t < DEBRIS_GAP)
						close++;
					Group& g = groups[u32(m_shader[h.tri]) * 2 + (m_normal[h.tri].dotproduct(dir) > 0.f ? 1 : 0)];
					g.rays++;
					if (h.t < g.nearest)
					{
						g.nearest = h.t;
						g.tri = h.tri;
					}
				}
				Msg("*       %u reach the sky, %u escape below the horizon, %u hit something within %.0f mm", sky, below, close,
				    DEBRIS_GAP * 1000.f);
				xr_vector<std::pair<u32, u32>> order;
				for (const auto& it : groups)
					order.emplace_back(it.second.rays, it.first);
				std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
				for (u32 i = 0; i < order.size() && i < 6; ++i)
				{
					const Group& g = groups[order[i].second];
					Msg("*       %4u %s face of %s %s, nearest %.4f m (triangle %u)", g.rays, order[i].second & 1 ? "back" : "front",
					    class_name[m_class[g.tri]], ShaderName(g.tri), g.nearest, g.tri);
				}
			}
		}
	}
}
