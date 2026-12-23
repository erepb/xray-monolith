#include "stdafx.h"
#include "sgi_bake_internal.h"

#include <unordered_map>

namespace sgi
{
	namespace
	{
		// Bake point candidates keep this far from their clipped triangle's edges.
		const float BAKE_INSET = .02f;
		const u32 BAKE_CANDIDATES = 12;
		// A patch's region cells connect where a ray this far off its plane passes between their link points.
		const float CONNECT_LIFT = .01f;
		const u32 REGION_CELLS = REGION_STEPS * REGION_STEPS;
		const int COLUMN_BRICKS = 8;
		const float MIN_CLIP_AREA = 1e-6f;
		const float COLLAPSED_EDGE = .5f; // metres: no edge of a collapsed chart mesh is longer
		const float COLLAPSED_WELD = .001f; // metres: collapsed triangle corners this close are one point
		const float COLLAPSED_NORMAL_COS = .99f; // face normals a collapsed chart mesh vertex is shared between
		u64 zone_key(int x, int y, int z)
		{
			return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
		}

		// The region line (Sample::region bits 16-31, RegionLine) with the points mine on its side and others off it,
		// midway between them at the angle step that keeps them furthest apart; 0 when no line does. Points in spacings
		// from the lattice point over the region axes.
		u32 region_line(const xr_vector<Fvector2>& mine, const xr_vector<Fvector2>& others)
		{
			if (mine.empty() || others.empty())
				return 0;
			auto apart = [&](u32 a, float& lo, float& hi)
			{
				const float t = float(a) * (PI_MUL_2 / float(REGION_LINE_ANGLES));
				const float cs = _cos(t), sn = _sin(t);
				lo = flt_max;
				hi = -flt_max;
				for (const Fvector2& p : mine)
					lo = _min(lo, cs * p.x + sn * p.y);
				for (const Fvector2& p : others)
					hi = _max(hi, cs * p.x + sn * p.y);
			};
			u32 best = u32(-1);
			float best_gap = 0.f, lo, hi;
			for (u32 a = 0; a < REGION_LINE_ANGLES; ++a)
			{
				apart(a, lo, hi);
				if (lo - hi > best_gap)
				{
					best_gap = lo - hi;
					best = a;
				}
			}
			if (best == u32(-1))
				return 0;
			apart(best, lo, hi);
			const u32 o = u32(clampr(iFloor(.5f * (lo + hi) / REGION_LINE_RANGE * 127.f + 128.5f), 1, 255));
			const float offset = (float(o) - 128.f) / 127.f * REGION_LINE_RANGE;
			if (lo < offset || hi >= offset)
				return 0;
			return (best << 16) | (o << 24);
		}

		// A visual's collapsed triangles refined by longest-edge bisection (Rivara): bisecting an edge also bisects the
		// triangle on its other side, after first bisecting that triangle's own longer edges, so the mesh stays conforming
		// (no T-junctions). Ties between equal edges go to the larger pair of point ids, the same choice on both sides.
		struct Refiner
		{
			struct Tri
			{
				u32 v[3];
				u32 src; // the source triangle
				bool alive;
			};
			xr_vector<Dvector> points;
			xr_vector<Tri> tris;
			std::unordered_map<u64, u32> midpoints; // edge -> its midpoint
			std::unordered_map<u64, xr_vector<u32>> edge_tris; // edge -> live triangles on it

			static u64 key(u32 a, u32 b) { return a < b ? (u64(a) << 32) | b : (u64(b) << 32) | a; }

			double length2(u32 a, u32 b) const
			{
				const Dvector& p = points[a];
				const Dvector& q = points[b];
				return (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y) + (p.z - q.z) * (p.z - q.z);
			}

			// The corner k whose edge (v[k], v[k + 1]) is the triangle's longest.
			u32 longest(u32 t) const
			{
				const Tri& tr = tris[t];
				u32 best = 0;
				double best_len = -1.;
				u64 best_key = 0;
				for (u32 k = 0; k < 3; ++k)
				{
					const u32 a = tr.v[k], b = tr.v[(k + 1) % 3];
					const double len = length2(a, b);
					const u64 e = key(a, b);
					if (len > best_len || (len == best_len && e > best_key))
					{
						best = k;
						best_len = len;
						best_key = e;
					}
				}
				return best;
			}

			void link(u32 t, bool add)
			{
				for (u32 k = 0; k < 3; ++k)
				{
					xr_vector<u32>& list = edge_tris[key(tris[t].v[k], tris[t].v[(k + 1) % 3])];
					if (add)
						list.push_back(t);
					else
						list.erase(std::find(list.begin(), list.end(), t));
				}
			}

			void add(u32 a, u32 b, u32 c, u32 src)
			{
				tris.push_back({{a, b, c}, src, true});
				link(u32(tris.size() - 1), true);
			}

			// Splits t at m on its edge from corner k.
			void bisect(u32 t, u32 k, u32 m)
			{
				const Tri tr = tris[t];
				link(t, false);
				tris[t].alive = false;
				add(tr.v[k], m, tr.v[(k + 2) % 3], tr.src);
				add(m, tr.v[(k + 1) % 3], tr.v[(k + 2) % 3], tr.src);
			}

			void refine(u32 root, double max_len2)
			{
				{
					const u32 k = longest(root);
					if (length2(tris[root].v[k], tris[root].v[(k + 1) % 3]) <= max_len2)
						return;
				}
				xr_vector<u32> stack(1, root);
				while (!stack.empty())
				{
					const u32 t = stack.back();
					if (!tris[t].alive)
					{
						stack.pop_back();
						continue;
					}
					const u32 k = longest(t);
					const u32 a = tris[t].v[k], b = tris[t].v[(k + 1) % 3];
					const u64 e = key(a, b);
					u32 n = u32(-1);
					for (u32 o : edge_tris[e])
						if (o != t)
							n = o;
					u32 nk = 0;
					if (n != u32(-1))
					{
						nk = longest(n);
						if (key(tris[n].v[nk], tris[n].v[(nk + 1) % 3]) != e)
						{
							stack.push_back(n);
							continue;
						}
					}
					u32 m;
					auto it = midpoints.find(e);
					if (it != midpoints.end())
						m = it->second;
					else
					{
						Dvector p;
						p.add(points[a], points[b]);
						p.mul(.5);
						m = u32(points.size());
						points.push_back(p);
						midpoints.emplace(e, m);
					}
					bisect(t, k, m);
					if (n != u32(-1))
						bisect(n, nk, m);
					stack.pop_back();
				}
			}
		};

		struct Poly
		{
			Fvector v[12];
			u32 n = 0;
		};

		// Sutherland-Hodgman against an axis-aligned box; a triangle stays within 9 vertices.
		void clip_poly(Poly& p, const Fbox& box)
		{
			for (int axis = 0; axis < 3 && p.n; ++axis)
				for (int side = 0; side < 2 && p.n; ++side)
				{
					const float bound = side ? box.max[axis] : box.min[axis];
					Poly out;
					for (u32 i = 0; i < p.n; ++i)
					{
						const Fvector& a = p.v[i];
						const Fvector& b = p.v[(i + 1) % p.n];
						const float da = side ? bound - a[axis] : a[axis] - bound;
						const float db = side ? bound - b[axis] : b[axis] - bound;
						if (da >= 0.f)
							out.v[out.n++] = a;
						if ((da >= 0.f) != (db >= 0.f))
							out.v[out.n++].lerp(a, b, da / (da - db));
					}
					p = out;
				}
		}

		float poly_area(const Poly& p)
		{
			Fvector sum;
			sum.set(0, 0, 0);
			for (u32 i = 1; i + 1 < p.n; ++i)
			{
				Fvector e1, e2, c;
				e1.sub(p.v[i], p.v[0]);
				e2.sub(p.v[i + 1], p.v[0]);
				c.crossproduct(e1, e2);
				sum.add(c);
			}
			return .5f * sum.magnitude();
		}

		Fvector poly_centroid(const Poly& p)
		{
			Fvector c;
			c.set(0, 0, 0);
			for (u32 i = 0; i < p.n; ++i)
				c.add(p.v[i]);
			c.div(float(p.n));
			return c;
		}

		// Nearest point of a convex planar polygon with plane normal n to q.
		Fvector nearest_on_poly(const Poly& p, const Fvector& n, const Fvector& q)
		{
			Fvector rel, proj;
			rel.sub(q, p.v[0]);
			proj.mad(q, n, -n.dotproduct(rel));
			bool pos = false, neg = false;
			for (u32 i = 0; i < p.n; ++i)
			{
				Fvector e, r, c;
				e.sub(p.v[(i + 1) % p.n], p.v[i]);
				r.sub(proj, p.v[i]);
				c.crossproduct(e, r);
				const float s = c.dotproduct(n);
				pos = pos || s > 0.f;
				neg = neg || s < 0.f;
			}
			if (!(pos && neg))
				return proj;
			Fvector best = p.v[0];
			float best_d = flt_max;
			for (u32 i = 0; i < p.n; ++i)
			{
				const Fvector& a = p.v[i];
				Fvector e, r, x;
				e.sub(p.v[(i + 1) % p.n], a);
				r.sub(q, a);
				const float len2 = e.square_magnitude();
				const float t = len2 > 0.f ? clampr(r.dotproduct(e) / len2, 0.f, 1.f) : 0.f;
				x.mad(a, e, t);
				const float d = x.distance_to_sqr(q);
				if (d < best_d)
				{
					best_d = d;
					best = x;
				}
			}
			return best;
		}

		// q (on convex polygon p) moved towards p's centroid by what it lacks of margin to the nearest edge, at most half
		// the way.
		Fvector inset_on_poly(const Poly& p, const Fvector& q, float margin)
		{
			float edge = flt_max;
			for (u32 i = 0; i < p.n; ++i)
			{
				const Fvector& a = p.v[i];
				Fvector e, r, x;
				e.sub(p.v[(i + 1) % p.n], a);
				r.sub(q, a);
				const float len2 = e.square_magnitude();
				const float t = len2 > 0.f ? clampr(r.dotproduct(e) / len2, 0.f, 1.f) : 0.f;
				x.mad(a, e, t);
				edge = _min(edge, x.distance_to(q));
			}
			if (edge >= margin)
				return q;
			Fvector d;
			d.sub(poly_centroid(p), q);
			const float len = d.magnitude();
			if (len <= 0.f)
				return q;
			Fvector out;
			out.mad(q, d, _min(margin - edge, .5f * len) / len);
			return out;
		}
	}

	bool Baker::TestPoint(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts, float& open,
	                      const xr_vector<Fvector>& dirs, PointTest* report) const
	{
		Fvector t, b;
		make_frame(n, seed, t, b);
		const u32 count = u32(dirs.size());
		const u32 back_max = u32(HIDDEN_BACK_FRAC * float(count));
		u32 sky = 0, back = 0;
		for (const Fvector& d : dirs)
		{
			const Fvector dir = frame_dir(t, b, n, d);
			Hit h;
			if (!Trace(p, dir, ts, h))
			{
				if (dir.y > 0.f)
					sky++;
				continue;
			}
			if (OpaqueBack(h.tri, dir) && ++back > back_max && !report)
				return false;
		}
		if (report)
		{
			report->back = back;
			report->sky = sky;
			report->floor = Floorless(p, n, seed, ts);
		}
		if (back > back_max)
			return false;
		if (!ts.model)
		{
			u32 behind_tri = u32(-1);
			float behind_gap = 0.f;
			if (BehindSurface(p, ts, behind_tri, behind_gap, report ? &report->behind : nullptr))
			{
				ts.behind++;
				FacingCell& c = ts.behind_cells[floor_cell_key(p)];
				if (!c.count || floor_before(p, c.p))
				{
					c.p = p;
					c.n = n;
					c.tri = behind_tri;
					c.gap = behind_gap;
				}
				c.count++;
				return false;
			}
			ts.floor_tests++;
			const FloorTest floor = report ? report->floor : Floorless(p, n, seed, ts);
			if (floor_buried(sky, floor.used, floor.none))
			{
				ts.floorless++;
				return false;
			}
			if (floor_marginal(floor.used, floor.none))
			{
				ts.floor_marginal++;
				FloorCell& c = ts.floor_cells[floor_cell_key(p)];
				if (!c.count || floor_before(p, c.p))
				{
					c.p = p;
					c.n = n;
					c.floor = floor;
				}
				c.count++;
			}
		}
		const float unoccluded = _max((1.f + n.y) * .5f, .05f);
		open = _min(float(sky) / float(count) / unoccluded, 1.f);
		return true;
	}

	Fvector Baker::LiftOff(const Fvector& p, const Fvector& n, ThreadStats& ts, bool* sealed) const
	{
		static const Fvector axes[6] = {{1.f, 0.f, 0.f}, {-1.f, 0.f, 0.f}, {0.f, 1.f, 0.f},
		                                {0.f, -1.f, 0.f}, {0.f, 0.f, 1.f}, {0.f, 0.f, -1.f}};
		Fvector q = p;
		bool moved = false;
		for (const Fvector& d : axes)
		{
			Fvector start, back;
			start.mad(q, d, TOUCH_REACH);
			back.invert(d);
			Hit h;
			if (!Trace(start, back, ts, h, 2.f * TOUCH_REACH))
				continue;
			const Fvector& m = m_normal[h.tri];
			if (m.dotproduct(back) >= 0.f)
				continue;
			Fvector at;
			at.mad(start, back, h.t);
			const float dist = m.dotproduct(Fvector().sub(q, at));
			if (dist < -TOUCH_EPS || dist >= BAKE_LIFT - TOUCH_EPS)
				continue;
			Fvector to;
			to.mad(q, m, BAKE_LIFT - dist);
			Fvector dir;
			dir.sub(to, q);
			const float len = dir.magnitude();
			if (len <= TOUCH_EPS)
				continue;
			dir.div(len);
			Fvector from;
			from.mad(q, dir, TOUCH_EPS);
			Hit block;
			if (Trace(from, dir, ts, block, len - TOUCH_EPS))
				continue;
			q = to;
			moved = true;
		}
		if (moved)
			ts.lifted++;
		u32 tri = u32(-1);
		float gap = 0.f;
		bool solid = false, buried = false, seen = false;
		const Fvector beyond = Beyond(q, n, ts, tri, gap, solid, buried, seen);
		if (solid)
		{
			ts.facing_solid++;
			if (sealed)
				*sealed = true;
			return q;
		}
		if (buried)
		{
			ts.facing_buried++;
			return q;
		}
		if (seen)
		{
			ts.facing_open++;
			return q;
		}
		if (tri == u32(-1))
			return q;
		ts.facing++;
		FacingCell& c = ts.facing_cells[floor_cell_key(q)];
		if (!c.count || floor_before(q, c.p))
		{
			c.p = q;
			c.n = n;
			c.tri = tri;
			c.gap = gap;
		}
		c.count++;
		return beyond;
	}

	bool Baker::FrontOpen(u32 tri, ThreadStats& ts) const
	{
		static const float weights[4][3] = {{1.f / 3.f, 1.f / 3.f, 1.f / 3.f},
		                                    {2.f / 3.f, 1.f / 6.f, 1.f / 6.f},
		                                    {1.f / 6.f, 2.f / 3.f, 1.f / 6.f},
		                                    {1.f / 6.f, 1.f / 6.f, 2.f / 3.f}};
		const Fvector& n = m_normal[tri];
		Fvector t, b;
		make_frame(n, hash_u32(tri), t, b);
		u32 open = 0;
		for (const float* w : weights)
		{
			Fvector p;
			p.mul(n, BAKE_LIFT);
			for (u32 k = 0; k < 3; ++k)
				p.mad(m_verts[m_index[tri * 3 + k]], w[k]);
			for (const Fvector& d : m_ring_test_dirs)
			{
				Hit h;
				if (!Trace(p, frame_dir(t, b, n, d), ts, h, FACING_REACH))
					open++;
			}
		}
		return float(open) > FACING_OPEN_FRAC * float(4 * m_ring_test_dirs.size());
	}

	bool Baker::BehindSurface(const Fvector& p, ThreadStats& ts, u32& tri, float& gap, u32* count) const
	{
		const u32 most = u32(BEHIND_FRAC * float(m_sphere_dirs.size()));
		u32 backs = 0, tested = u32(-1);
		bool open = false;
		for (const Fvector& d : m_sphere_dirs)
		{
			Hit h;
			if (!Trace(p, d, ts, h, FACING_REACH) || !OpaqueBack(h.tri, d))
				continue;
			if (h.tri != tested)
			{
				tested = h.tri;
				open = FrontOpen(h.tri, ts);
			}
			if (!open)
				continue;
			if (!backs)
			{
				tri = h.tri;
				gap = h.t;
			}
			if (++backs > most && !count)
				return true;
		}
		if (count)
			*count = backs;
		return backs > most;
	}

	Fvector Baker::Beyond(const Fvector& q, const Fvector& n, ThreadStats& ts, u32& tri, float& gap, bool& sealed,
	                      bool& buried, bool& seen) const
	{
		tri = u32(-1);
		gap = 0.f;
		sealed = false;
		buried = false;
		seen = false;
		Hit h;
		if (!Trace(q, n, ts, h, FACING_GAP) || m_class[h.tri] != SHADER_OPAQUE || m_twin[h.tri] != u32(-1) ||
		    m_normal[h.tri].dotproduct(n) > -FACING_COS)
			return q;
		if (FrontOpen(h.tri, ts))
		{
			seen = true;
			return q;
		}
		Fvector beyond;
		beyond.mad(q, n, h.t + BAKE_LIFT);
		Hit on;
		if (Trace(beyond, n, ts, on) && OpaqueBack(on.tri, n))
		{
			sealed = true;
			return q;
		}
		float open;
		if (!TestPoint(beyond, n, hash_u32(u32(floor_cell_key(beyond))), ts, open))
		{
			buried = true;
			return q;
		}
		tri = h.tri;
		gap = h.t;
		return beyond;
	}

	Baker::FloorTest Baker::Floorless(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts) const
	{
		FloorTest f;
		for (const Fvector& d : m_floor_dirs)
		{
			Fvector dir;
			if (!floor_dir(d, n, seed, dir))
				continue;
			f.used++;
			Hit h;
			const bool hit = Trace(p, dir, ts, h);
			if (hit && !OpaqueBack(h.tri, dir))
				continue;
			if (!f.none++)
			{
				f.dir = dir;
				f.tri = hit ? h.tri : u32(-1);
				f.t = hit ? h.t : 0.f;
			}
		}
		return f;
	}

	const Fvector& Baker::RingCorner(const Ring& ring, u32 point) const
	{
		if (ring.model)
			return m_verts[ring.vert + point];
		if (ring.collapsed)
		{
			const CollapsedBake& cb = m_collapsed_of[point];
			return m_result.data.collapsed[cb.mesh].positions[cb.index];
		}
		return m_verts[m_vertex_of[point].vert];
	}

	u32 Baker::RingOrigins(const Ring& ring, u32 i, RingOrigin* out, ThreadStats* lift) const
	{
		const u32 begin = ring.first[i], end = ring.first[i + 1];
		if (begin == end || !(ring.h[i] > 0.f))
			return 0;
		auto unit = [](u32 h) { return (float(h >> 8) + .5f) * (1.f / 16777216.f); };
		const xr_vector<BakeSample>& points = RingPoints(ring);
		const u32 seed = hash_u32(i * 2654435761u + (ring.collapsed ? 0x6A09E667u : 0xBB67AE85u));
		const float total = ring.h[i] * 3.f;
		const float offset = unit(seed);
		u32 at = begin;
		float below = 0.f; // area of the ring triangles before list[at]
		for (u32 k = 0; k < FIT_ORIGINS; ++k)
		{
			const float pick = (float(k) + offset) / float(FIT_ORIGINS) * total;
			while (at + 1 < end && below + ring.tris[ring.list[at]].area <= pick)
				below += ring.tris[ring.list[at++]].area;
			const RingTri& t = ring.tris[ring.list[at]];
			u32 c = 0;
			while (c < 2 && ring.group[t.point[c]] != i)
				++c;
			// Dirichlet(2, 1, 1), the 2 on i's corner: density proportional to i's barycentric weight.
			const u32 h = hash_u32(seed ^ (k + 1) * 0x9E3779B9u);
			const float g = -logf(unit(h)) - logf(unit(hash_u32(h + 1u)));
			const float e1 = -logf(unit(hash_u32(h + 2u))), e2 = -logf(unit(hash_u32(h + 3u)));
			const float s = g + e1 + e2;
			RingOrigin& o = out[k];
			o.tri = ring.list[at];
			o.b[c] = g / s;
			o.b[(c + 1) % 3] = e1 / s;
			o.b[(c + 2) % 3] = e2 / s;
			o.p.set(0.f, 0.f, 0.f);
			o.n.set(0.f, 0.f, 0.f);
			for (u32 j = 0; j < 3; ++j)
			{
				o.p.mad(RingCorner(ring, t.point[j]), o.b[j]);
				o.n.mad(points[t.point[j]].n, o.b[j]);
			}
			const float len = o.n.magnitude();
			if (len > 1e-4f && o.n.dotproduct(t.face) > .1f * len)
				o.n.div(len);
			else
				o.n = t.face;
			o.p.mad(t.face, BAKE_LIFT);
			if (lift)
				o.p = LiftOff(o.p, t.face, *lift);
		}
		return FIT_ORIGINS;
	}

	void Baker::RingMesh(Ring& ring, const xr_vector<BakeSample>& points, u32 vert, const xr_vector<u32>& at,
	                     u32 tri_begin, u32 tri_end) const
	{
		const u32 count = u32(at.size());
		std::unordered_map<u64, xr_vector<u32>> welded; // position on the weld grid -> the groups' first points there
		for (u32 v = 0; v < count; ++v)
		{
			const u32 i = at[v];
			if (i == u32(-1))
				continue;
			const Fvector& p = m_verts[vert + v];
			const u64 key = (u64(u32(iFloor(p.x / FIT_WELD + .5f)) & 0x1FFFFF) << 42) |
				(u64(u32(iFloor(p.y / FIT_WELD + .5f)) & 0x1FFFFF) << 21) |
				u64(u32(iFloor(p.z / FIT_WELD + .5f)) & 0x1FFFFF);
			xr_vector<u32>& list = welded[key];
			for (u32 j : list)
				if (points[j].n.dotproduct(points[i].n) >= FIT_WELD_COS)
				{
					ring.group[i] = j;
					break;
				}
			if (ring.group[i] == i)
				list.push_back(i);
		}
		for (u32 t = tri_begin; t < tri_end; ++t)
		{
			u32 pt[3];
			bool corners = true;
			for (u32 k = 0; k < 3 && corners; ++k)
			{
				const u32 v = m_index[t * 3 + k] - vert;
				corners = v < count && at[v] != u32(-1);
				if (corners)
					pt[k] = at[v];
			}
			if (!corners || ring.group[pt[0]] == ring.group[pt[1]] || ring.group[pt[1]] == ring.group[pt[2]] ||
				ring.group[pt[2]] == ring.group[pt[0]])
				continue;
			Fvector e1, e2, cr;
			e1.sub(m_verts[m_index[t * 3 + 1]], m_verts[m_index[t * 3]]);
			e2.sub(m_verts[m_index[t * 3 + 2]], m_verts[m_index[t * 3]]);
			cr.crossproduct(e1, e2);
			const float area = cr.magnitude() * .5f;
			if (area > 1e-8f)
				ring.tris.push_back({{pt[0], pt[1], pt[2]}, m_normal[t], area});
		}
	}

	void Baker::BuildRing(Ring& ring, xr_vector<BakeSample>& points, u32 stat, xr_vector<ThreadStats>& thread_stats)
	{
		const u32 n = u32(points.size());
		ring.first.assign(n + 1, 0);
		for (const RingTri& t : ring.tris)
			for (u32 c = 0; c < 3; ++c)
				ring.first[ring.group[t.point[c]] + 1]++;
		for (u32 i = 0; i < n; ++i)
			ring.first[i + 1] += ring.first[i];
		ring.list.resize(ring.first[n]);
		ring.h.assign(n, 0.f);
		xr_vector<u32> at;
		at.assign(ring.first.begin(), ring.first.end() - 1);
		for (u32 t = 0; t < u32(ring.tris.size()); ++t)
			for (u32 c = 0; c < 3; ++c)
			{
				const u32 g = ring.group[ring.tris[t].point[c]];
				ring.list[at[g]++] = t;
				ring.h[g] += ring.tris[t].area / 3.f;
			}

		ring.valid.assign(n, 0);
		ring.own_open.resize(n);
		for (u32 i = 0; i < n; ++i)
			ring.own_open[i] = points[i].hidden ? 0 : 1;
		xr_vector<Fvector> first_valid(n);
		ParallelFor(n, [&](u32 i, u32 thread)
		{
			if (ring.group[i] != i)
				return;
			RingOrigin org[FIT_ORIGINS];
			ThreadStats& ts = thread_stats[thread];
			const u32 count = RingOrigins(ring, i, org, &ts);
			const BakeSample& bs = points[i];
			u16 mask = 0;
			for (u32 k = 0; k < count; ++k)
			{
				float open = 0.f;
				if (!TestPoint(org[k].p, org[k].n, hash_u32(i * 2654435761u + 53u + k * 0x9E3779B9u), ts, open,
				               m_ring_test_dirs))
					continue;
				if (!bs.hidden)
				{
					Fvector dir;
					dir.sub(org[k].p, bs.p);
					const float len = dir.magnitude();
					Hit h;
					if (len > 1e-4f && Trace(bs.p, dir.div(len), ts, h, len))
						continue;
				}
				if (!mask)
					first_valid[i] = org[k].p;
				mask |= u16(1u << k);
			}
			ring.valid[i] = mask;
		});
		for (u32 i = 0; i < n; ++i)
		{
			if (ring.group[i] != i)
			{
				m_stats.ring_copies[stat]++;
				continue;
			}
			if (ring.first[i] == ring.first[i + 1] || !(ring.h[i] > 0.f))
				continue;
			BakeSample& bs = points[i];
			m_stats.ring_points[stat]++;
			m_stats.ring_origins[stat] += FIT_ORIGINS;
			for (u32 k = 0; k < FIT_ORIGINS; ++k)
				m_stats.ring_origins_valid[stat] += (ring.valid[i] >> k) & 1;
			if (!ring.valid[i])
			{
				bs.hidden = true;
				m_stats.ring_hidden[stat]++;
			}
			else if (bs.hidden)
			{
				bs.hidden = false;
				bs.p = first_valid[i];
				bs.pd = bs.pn.dotproduct(bs.p);
				m_stats.ring_rescued[stat]++;
			}
		}
		for (u32 i = 0; i < n; ++i)
			if (ring.group[i] != i)
				points[i].hidden = points[ring.group[i]].hidden;
	}

	bool Baker::FindCollapsed()
	{
		const u32 tris = u32(m_normal.size());
		m_collapsed.assign(tris, 0);
		for (u32 t = 0; t < tris; ++t)
		{
			const int source = m_vanilla_source[t];
			if (m_indoor[t] || m_no_samples[t] || source < 0 || BaseUV(source))
				continue;
			Fvector2 uv[3];
			TexelUV(t, m_lightmaps[source], uv);
			const float uv_area =
			    _abs((uv[1].x - uv[0].x) * (uv[2].y - uv[0].y) - (uv[2].x - uv[0].x) * (uv[1].y - uv[0].y)) * .5f;
			if (uv_area < STRIP_AREA_MIN)
			{
				m_collapsed[t] = 1;
				m_stats.tris_collapsed++;
				m_stats.tris_outdoor--;
			}
		}
		return !Cancelled();
	}

	void Baker::PlaceCollapsed()
	{
		xr_vector<CollapsedMesh>& meshes = m_result.data.collapsed;
		meshes.clear();
		m_collapsed_bake.clear();
		m_collapsed_of.clear();
		m_collapsed_tri_src.clear();
		xr_vector<Fvector> normals; // per bake point, summed face normals
		const u32 tris = u32(m_normal.size());
		const double max_len2 = double(COLLAPSED_EDGE) * COLLAPSED_EDGE;
		xr_vector<u32> visual_tris;
		for (size_t r = 0; r < m_geom_ranges.size() && !Cancelled(); ++r)
		{
			const GeomRange& g = m_geom_ranges[r];
			const u32 end = r + 1 < m_geom_ranges.size() ? m_geom_ranges[r + 1].tri : tris;
			visual_tris.clear();
			Fbox bounds;
			bounds.invalidate();
			for (u32 t = g.tri; t < end; ++t)
				if (m_collapsed[t] && !m_debris[t])
				{
					visual_tris.push_back(t);
					for (u32 k = 0; k < 3; ++k)
						bounds.modify(m_verts[m_index[t * 3 + k]]);
				}
			if (visual_tris.empty())
				continue;
			Fvector centre;
			bounds.getcenter(centre);
			if (!InBoxes(centre))
				continue;
			m_stats.collapsed_visuals++;
			m_stats.collapsed_source_tris += u32(visual_tris.size());

			Refiner rf;
			std::unordered_map<u64, u32> welded; // corner position on the weld grid -> point
			auto point_of = [&](const Fvector& p)
			{
				const u64 key = (u64(u32(iFloor(p.x / COLLAPSED_WELD + .5f)) & 0x1FFFFF) << 42) |
					(u64(u32(iFloor(p.y / COLLAPSED_WELD + .5f)) & 0x1FFFFF) << 21) |
					u64(u32(iFloor(p.z / COLLAPSED_WELD + .5f)) & 0x1FFFFF);
				auto it = welded.find(key);
				if (it != welded.end())
					return it->second;
				const u32 id = u32(rf.points.size());
				rf.points.push_back(Dvector().set(p.x, p.y, p.z));
				welded.emplace(key, id);
				return id;
			};
			for (u32 t : visual_tris)
			{
				const u32 a = point_of(m_verts[m_index[t * 3]]), b = point_of(m_verts[m_index[t * 3 + 1]]),
				          c = point_of(m_verts[m_index[t * 3 + 2]]);
				if (a != b && b != c && c != a)
					rf.add(a, b, c, t);
				Poly p;
				p.n = 3;
				for (u32 k = 0; k < 3; ++k)
					p.v[k] = m_verts[m_index[t * 3 + k]];
				m_stats.area_collapsed += poly_area(p);
			}
			for (u32 t = 0; t < rf.tris.size(); ++t)
				if (rf.tris[t].alive)
					rf.refine(t, max_len2);

			// Mesh vertices: a point once per group of face normals within COLLAPSED_NORMAL_COS; at most 65536 a mesh.
			struct Corner
			{
				u32 vertex; // in the current mesh
				Fvector normal; // the first face normal it took
			};
			std::unordered_map<u32, xr_vector<Corner>> corners; // point -> its vertices in the current mesh
			u32 mesh_first = 0; // the current mesh's first bake point
			for (const Refiner::Tri& tr : rf.tris)
			{
				if (!tr.alive)
					continue;
				if (meshes.empty() || meshes.back().visual != g.visual || meshes.back().positions.size() + 3 > 65536)
				{
					meshes.push_back(CollapsedMesh{m_inputs.visual_keys[g.visual].surface, g.visual, {}, {}, {}});
					m_collapsed_tri_src.emplace_back();
					corners.clear();
					mesh_first = u32(m_collapsed_of.size());
				}
				CollapsedMesh& mesh = meshes.back();
				m_collapsed_tri_src.back().push_back(tr.src);
				const Fvector& n = m_normal[tr.src];
				for (u32 k = 0; k < 3; ++k)
				{
					xr_vector<Corner>& list = corners[tr.v[k]];
					u32 vertex = u32(-1);
					for (const Corner& c : list)
						if (c.normal.dotproduct(n) >= COLLAPSED_NORMAL_COS)
							vertex = c.vertex;
					if (vertex == u32(-1))
					{
						vertex = u32(mesh.positions.size());
						const Dvector& p = rf.points[tr.v[k]];
						mesh.positions.push_back(Fvector().set(float(p.x), float(p.y), float(p.z)));
						list.push_back({vertex, n});
						m_collapsed_of.push_back({u32(meshes.size() - 1), vertex, tr.src});
						normals.push_back(n);
					}
					else
						normals[mesh_first + vertex].add(n);
					mesh.indices.push_back(u16(vertex));
				}
			}
		}
		for (CollapsedMesh& m : meshes)
		{
			m.lights.resize(m.positions.size());
			ZeroMemory(m.lights.data(), m.lights.size() * sizeof(VertexLight));
			m.normals.assign(m.positions.size(), 0);
			m_stats.collapsed_vertices += m.positions.size();
			m_stats.collapsed_tris += m.indices.size() / 3;
		}
		if (Cancelled())
			return;

		m_collapsed_bake.resize(m_collapsed_of.size());
		xr_vector<ThreadStats> thread_stats(Threads());
		ParallelFor(u32(m_collapsed_of.size()), [&](u32 i, u32 thread)
		{
			const CollapsedBake& cb = m_collapsed_of[i];
			BakeSample& bs = m_collapsed_bake[i];
			Fvector n = normals[i];
			n.normalize_safe();
			bs.n = bs.pn = n;
			meshes[cb.mesh].normals[cb.index] = PackNormal8(n);
			bs.p.mad(meshes[cb.mesh].positions[cb.index], n, BAKE_LIFT);
			// A point sealed between its surface and one facing it is inside geometry: its ring origins light it.
			bool sealed = false;
			bs.p = LiftOff(bs.p, n, thread_stats[thread], &sealed);
			bs.pd = n.dotproduct(bs.p);
			bs.below = bs.above = 0.f;
			float open = 0.f;
			bs.hidden = sealed || !TestPoint(bs.p, n, hash_u32(i * 2654435761u + 41u), thread_stats[thread], open);
		});
		AddPlaceStats(thread_stats);
		if (Cancelled())
			return;

		// Lattice zone sites: mesh edges with an occluder between their ends' bake points.
		xr_vector<u32> mesh_first(meshes.size(), 0); // per mesh: its first vertex's bake point
		for (u32 i = u32(m_collapsed_of.size()); i-- > 0;)
			mesh_first[m_collapsed_of[i].mesh] = i;
		xr_vector<std::pair<u32, u32>> edges;
		for (u32 m = 0; m < meshes.size(); ++m)
		{
			const xr_vector<u16>& idx = meshes[m].indices;
			for (size_t t = 0; t + 2 < idx.size(); t += 3)
				for (u32 k = 0; k < 3; ++k)
				{
					const u32 a = mesh_first[m] + idx[t + k], b = mesh_first[m] + idx[t + (k + 1) % 3];
					if (!m_collapsed_bake[a].hidden && !m_collapsed_bake[b].hidden)
						edges.emplace_back(_min(a, b), _max(a, b));
				}
		}
		std::sort(edges.begin(), edges.end());
		edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
		xr_vector<float> crossed(edges.size(), 0.f); // the edge's length where an occluder lies between its ends
		xr_vector<ThreadStats> edge_stats(Threads());
		ParallelFor(u32(edges.size()), [&](u32 e, u32 thread)
		{
			const Fvector& p = m_collapsed_bake[edges[e].first].p;
			Fvector dir;
			dir.sub(m_collapsed_bake[edges[e].second].p, p);
			const float len = dir.magnitude();
			Hit h;
			if (len >= 1e-4f && Trace(p, dir.div(len), edge_stats[thread], h, len))
				crossed[e] = len;
		});
		AddPlaceStats(edge_stats);
		for (u32 e = 0; e < edges.size(); ++e)
			if (crossed[e] > 0.f)
			{
				const u32 a = edges[e].first, b = edges[e].second;
				m_zone_sites.push_back({a, b, true, crossed[e], u32(m_zone_site_tris.size()), 2});
				m_zone_site_tris.push_back(m_collapsed_of[a].tri);
				m_zone_site_tris.push_back(m_collapsed_of[b].tri);
				m_stats.zone_sites_mesh++;
			}
		if (Cancelled())
			return;

		// Rings over each mesh's triangles.
		Ring& ring = m_collapsed_ring;
		ring = Ring();
		ring.collapsed = true;
		const u32 points = u32(m_collapsed_of.size());
		ring.group.resize(points);
		for (u32 i = 0; i < points; ++i)
			ring.group[i] = i;
		for (u32 m = 0; m < meshes.size(); ++m)
		{
			ring.mesh_first.push_back(mesh_first[m]);
			const CollapsedMesh& mesh = meshes[m];
			for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3)
			{
				const u16* v = &mesh.indices[t];
				if (v[0] == v[1] || v[1] == v[2] || v[2] == v[0])
					continue;
				Fvector e1, e2, cr;
				e1.sub(mesh.positions[v[1]], mesh.positions[v[0]]);
				e2.sub(mesh.positions[v[2]], mesh.positions[v[0]]);
				cr.crossproduct(e1, e2);
				const float area = cr.magnitude() * .5f;
				if (area > 1e-8f)
					ring.tris.push_back({{mesh_first[m] + v[0], mesh_first[m] + v[1], mesh_first[m] + v[2]},
					                     m_normal[m_collapsed_tri_src[m][t / 3]], area});
			}
		}
		ring.mesh_first.push_back(points);
		xr_vector<ThreadStats> ring_stats(Threads());
		BuildRing(ring, m_collapsed_bake, 1, ring_stats);
		AddPlaceStats(ring_stats);
	}

	bool Baker::PlaceBrick(const Ivector3& coord, const xr_vector<u32>& tris, ThreadStats& ts, Brick& out,
	                       xr_vector<BakeSample>& bake, u64 points, PatchGrid* grid) const
	{
		static_assert(BRICK_POINTS == 64, "PlaceBrick's point mask is a u64");
		struct Clip
		{
			u32 tri;
			Poly poly;
			float area;
			u32 patch;
		};
		struct Patch
		{
			Fvector n;
			float d;
			float area;
			float weight; // the lattice point's trilinear weight where the patch comes closest to it
		};

		const float c = m_inputs.spacing;
		out.coord = coord;
		ZeroMemory(out.counts, sizeof(out.counts));
		ZeroMemory(out.lost, sizeof(out.lost));
		out.samples.clear();
		bake.clear();

		xr_vector<Clip> clips;
		xr_vector<u32> order;
		xr_vector<Patch> patches;
		xr_vector<u32> patch_order;
		// A region grid cell of the patch being split: its surface point nearest the cell's centre.
		struct Cell
		{
			Fvector p;
			// p, moved up to CONNECT_LIFT towards its clip's centroid when p lies on the clip's border (the cell's centre
			// outside it): a link ray along the border would graze faces flush with it.
			Fvector link;
			// link lifted CONNECT_LIFT off the patch and moved beyond a surface facing it as bake points are (Beyond):
			// where link rays and a part's bake point sight test end.
			Fvector lifted;
			float d; // squared distance of p from the centre's point on the triangle's plane
			u32 tri;
			u32 clip;
			u32 root; // union-find parent
			bool on;
		};
		Cell cells[REGION_CELLS];
		// A connected part of a patch over the grid: cell bounds, the lattice point's weight where it comes closest.
		struct Part
		{
			u32 root;
			u32 count;
			u32 lo[2], hi[2];
			float weight;
			u32 region;
		};
		xr_vector<Part> parts;
		xr_vector<u32> part_cells;
		struct PartResult
		{
			BakeSample bs;
			float open;
			u32 region;
			u32 part = u32(-1); // into parts
		};
		xr_vector<PartResult> results;
		xr_vector<Fvector2> line_mine, line_others;
		for (u32 z = 0; z < BRICK_DIM; ++z)
			for (u32 y = 0; y < BRICK_DIM; ++y)
				for (u32 x = 0; x < BRICK_DIM; ++x)
				{
					if (!((points >> (x + y * BRICK_DIM + z * BRICK_DIM * BRICK_DIM)) & 1))
						continue;
					const Ivector3 q = {coord.x * int(BRICK_DIM) + int(x), coord.y * int(BRICK_DIM) + int(y),
					                    coord.z * int(BRICK_DIM) + int(z)};
					Fvector L;
					L.set(float(q.x) * c, float(q.y) * c, float(q.z) * c);
					Fbox support;
					support.set(L.x - c, L.y - c, L.z - c, L.x + c, L.y + c, L.z + c);

					clips.clear();
					for (u32 t : tris)
					{
						Clip cl;
						cl.tri = t;
						cl.poly.n = 3;
						for (u32 k = 0; k < 3; ++k)
							cl.poly.v[k] = m_verts[m_index[t * 3 + k]];
						clip_poly(cl.poly, support);
						if (cl.poly.n < 3)
							continue;
						cl.area = poly_area(cl.poly);
						if (cl.area < MIN_CLIP_AREA)
							continue;
						cl.patch = u32(-1);
						clips.push_back(cl);
					}
					if (clips.empty())
						continue;
					ts.points_surface++;

					order.resize(clips.size());
					for (u32 i = 0; i < order.size(); ++i)
						order[i] = i;
					std::sort(order.begin(), order.end(), [&](u32 a, u32 b) { return clips[a].area > clips[b].area; });

					patches.clear();
					for (u32 ci : order)
					{
						Clip& cl = clips[ci];
						const Fvector& n = m_normal[cl.tri];
						for (u32 k = 0; k < patches.size() && cl.patch == u32(-1); ++k)
						{
							const Patch& P = patches[k];
							if (P.n.dotproduct(n) < PATCH_COS)
								continue;
							bool within = true;
							for (u32 i = 0; i < cl.poly.n && within; ++i)
								within = _abs(P.n.dotproduct(cl.poly.v[i]) - P.d) <= PATCH_SLAB;
							if (within)
							{
								cl.patch = k;
								patches[k].area += cl.area;
							}
						}
						if (cl.patch == u32(-1))
						{
							Patch P;
							P.n = n;
							P.d = n.dotproduct(m_verts[m_index[cl.tri * 3]]);
							P.area = cl.area;
							P.weight = 0.f;
							cl.patch = u32(patches.size());
							patches.push_back(P);
						}
					}
					ts.patches += patches.size();

					// Over MAX_SAMPLES patches, the point keeps those it contributes most to in the lookup.
					for (const Clip& cl : clips)
					{
						const Fvector np = nearest_on_poly(cl.poly, m_normal[cl.tri], L);
						const float w = _max(0.f, 1.f - _abs(np.x - L.x) / c) * _max(0.f, 1.f - _abs(np.y - L.y) / c) *
							_max(0.f, 1.f - _abs(np.z - L.z) / c);
						Patch& P = patches[cl.patch];
						P.weight = _max(P.weight, w);
					}
					patch_order.resize(patches.size());
					for (u32 i = 0; i < patch_order.size(); ++i)
						patch_order[i] = i;
					std::sort(patch_order.begin(), patch_order.end(), [&](u32 a, u32 b)
					{
						if (patches[a].weight != patches[b].weight)
							return patches[a].weight > patches[b].weight;
						return patches[a].area > patches[b].area;
					});

					const u32 pi = x + y * BRICK_DIM + z * BRICK_DIM * BRICK_DIM;

					// Patch k's surface over the region grid around L (the axes other than its dominant one), cells
					// joined where a ray just off the plane passes between them; the parts, heaviest first. Returns
					// their count. log: into grid.
					auto split_patch = [&](u32 k, const Fvector& pn, u32 axis, bool log) -> u32
					{
						u32 ax[2];
						RegionAxes(axis, ax[0], ax[1]);
						const float h = 2.f * c / float(REGION_STEPS);
						const float base0 = L[ax[0]] - c, base1 = L[ax[1]] - c;
						if (log)
						{
							grid->axes[0] = ax[0];
							grid->axes[1] = ax[1];
							grid->base[0] = base0;
							grid->base[1] = base1;
							grid->step = h;
							ZeroMemory(grid->link, sizeof(grid->link));
						}
						for (Cell& cell : cells)
							cell.on = false;
						for (u32 ci : order)
						{
							const Clip& cl = clips[ci];
							if (cl.patch != k)
								continue;
							float pa[12], pb[12];
							float lo0 = flt_max, hi0 = -flt_max, lo1 = flt_max, hi1 = -flt_max, ca = 0.f, cb = 0.f;
							for (u32 i = 0; i < cl.poly.n; ++i)
							{
								pa[i] = cl.poly.v[i][ax[0]];
								pb[i] = cl.poly.v[i][ax[1]];
								lo0 = _min(lo0, pa[i]);
								hi0 = _max(hi0, pa[i]);
								lo1 = _min(lo1, pb[i]);
								hi1 = _max(hi1, pb[i]);
								ca += pa[i];
								cb += pb[i];
							}
							ca /= float(cl.poly.n);
							cb /= float(cl.poly.n);
							const int last = int(REGION_STEPS) - 1;
							const int i0 = clampr(iFloor((lo0 - base0) / h), 0, last);
							const int i1 = clampr(iFloor((hi0 - base0) / h), 0, last);
							const int j0 = clampr(iFloor((lo1 - base1) / h), 0, last);
							const int j1 = clampr(iFloor((hi1 - base1) / h), 0, last);
							const Fvector& tn = m_normal[cl.tri];
							const float td = tn.dotproduct(cl.poly.v[0]);
							for (int j = j0; j <= j1; ++j)
								for (int i = i0; i <= i1; ++i)
								{
									const float ra[2] = {base0 + float(i) * h, base0 + float(i + 1) * h};
									const float rb[2] = {base1 + float(j) * h, base1 + float(j + 1) * h};
									// Separating axis test of the projected convex polygon against the cell.
									bool apart = false;
									for (u32 e = 0; e < cl.poly.n && !apart; ++e)
									{
										const u32 f = (e + 1) % cl.poly.n;
										const float ea = pa[f] - pa[e], eb = pb[f] - pb[e];
										const float inside = -eb * (ca - pa[e]) + ea * (cb - pb[e]);
										if (_abs(inside) < 1e-12f)
											continue;
										apart = true;
										for (u32 corner = 0; corner < 4 && apart; ++corner)
											apart = (-eb * (ra[corner & 1] - pa[e]) + ea * (rb[corner >> 1] - pb[e])) * inside < 0.f;
									}
									if (apart)
										continue;
									Fvector X;
									X[ax[0]] = ra[0] + .5f * h;
									X[ax[1]] = rb[0] + .5f * h;
									X[axis] = _abs(tn[axis]) > .1f ? (td - tn[ax[0]] * X[ax[0]] - tn[ax[1]] * X[ax[1]]) / tn[axis] :
										L[axis];
									const Fvector sp = nearest_on_poly(cl.poly, tn, X);
									const float d = sp.distance_to_sqr(X);
									Cell& cell = cells[u32(j) * REGION_STEPS + u32(i)];
									if (cell.on && d >= cell.d)
										continue;
									cell.p = sp;
									cell.link = sp;
									if (d > 1e-10f)
									{
										Fvector centroid;
										centroid.set(0.f, 0.f, 0.f);
										for (u32 v = 0; v < cl.poly.n; ++v)
											centroid.add(cl.poly.v[v]);
										centroid.div(float(cl.poly.n));
										Fvector in;
										in.sub(centroid, sp);
										const float len = in.magnitude();
										if (len > 1e-6f)
											cell.link.mad(sp, in, _min(CONNECT_LIFT, .5f * len) / len);
									}
									cell.d = d;
									cell.tri = cl.tri;
									cell.clip = ci;
									cell.on = true;
								}
						}

						for (u32 i = 0; i < REGION_CELLS; ++i)
						{
							cells[i].root = i;
							if (!cells[i].on)
								continue;
							Fvector up;
							up.mad(cells[i].link, pn, CONNECT_LIFT);
							u32 beyond_tri;
							float beyond_gap;
							bool beyond_sealed, beyond_buried, beyond_seen;
							cells[i].lifted =
								Beyond(up, pn, ts, beyond_tri, beyond_gap, beyond_sealed, beyond_buried, beyond_seen);
						}
						auto find = [&](u32 i)
						{
							while (cells[i].root != i)
							{
								cells[i].root = cells[cells[i].root].root;
								i = cells[i].root;
							}
							return i;
						};
						auto clear = [&](const Cell& a, const Cell& b)
						{
							const Fvector& A = a.lifted;
							const Fvector& B = b.lifted;
							Fvector dir;
							dir.sub(B, A);
							const float len = dir.magnitude();
							if (len < 1e-5f)
								return true;
							dir.div(len);
							Hit hit;
							if (!Trace(A, dir, ts, hit, len))
								return true;
							for (u32 ci : order)
								if (clips[ci].patch == k && clips[ci].tri == hit.tri)
									return true;
							return false;
						};
						for (u32 j = 0; j < REGION_STEPS; ++j)
							for (u32 i = 0; i < REGION_STEPS; ++i)
							{
								const u32 a = j * REGION_STEPS + i;
								if (!cells[a].on)
									continue;
								const u32 next[2] = {i + 1 < REGION_STEPS ? a + 1 : a, j + 1 < REGION_STEPS ? a + REGION_STEPS : a};
								for (u32 e = 0; e < 2; ++e)
								{
									const u32 b = next[e];
									if (b == a || !cells[b].on)
										continue;
									const bool joined = find(a) == find(b);
									if (log)
									{
										const bool ok = clear(cells[a], cells[b]);
										grid->link[a] |= u8((1u << e) | (ok ? 4u << e : 0u));
										if (ok && !joined)
											cells[find(b)].root = find(a);
									}
									else if (!joined && clear(cells[a], cells[b]))
										cells[find(b)].root = find(a);
								}
							}

						parts.clear();
						for (u32 i = 0; i < REGION_CELLS; ++i)
						{
							if (!cells[i].on)
								continue;
							const u32 root = find(i);
							cells[i].root = root;
							u32 at = 0;
							while (at < parts.size() && parts[at].root != root)
								++at;
							if (at == parts.size())
							{
								Part part;
								part.root = root;
								part.count = 0;
								part.lo[0] = part.lo[1] = REGION_STEPS;
								part.hi[0] = part.hi[1] = 0;
								part.weight = 0.f;
								part.region = REGION_FULL;
								parts.push_back(part);
							}
							Part& part = parts[at];
							const u32 ci = i % REGION_STEPS, cj = i / REGION_STEPS;
							part.count++;
							part.lo[0] = _min(part.lo[0], ci);
							part.hi[0] = _max(part.hi[0], ci);
							part.lo[1] = _min(part.lo[1], cj);
							part.hi[1] = _max(part.hi[1], cj);
							const Fvector& cp = cells[i].p;
							const float w = _max(0.f, 1.f - _abs(cp.x - L.x) / c) * _max(0.f, 1.f - _abs(cp.y - L.y) / c) *
								_max(0.f, 1.f - _abs(cp.z - L.z) / c);
							part.weight = _max(part.weight, w);
						}
						for (Part& part : parts)
							part.region = part.lo[0] | ((part.hi[0] + 1) << 4) | (part.lo[1] << 8) | ((part.hi[1] + 1) << 12);
						std::sort(parts.begin(), parts.end(), [](const Part& a, const Part& b)
						{
							if (a.weight != b.weight)
								return a.weight > b.weight;
							return a.count > b.count;
						});
						if (log)
						{
							for (u32 i = 0; i < REGION_CELLS; ++i)
							{
								grid->part[i] = 0;
								grid->point[i] = cells[i].link;
								if (!cells[i].on)
									continue;
								for (u32 n = 0; n < parts.size(); ++n)
									if (parts[n].root == cells[i].root)
										grid->part[i] = u8(n + 1);
							}
							grid->parts = u32(parts.size());
							for (u32 n = 0; n < parts.size() && n < 26; ++n)
								grid->region[n] = parts[n].region;
							grid->logged = true;
						}
						return u32(parts.size());
					};

					u32 stored = 0;
					for (u32 k : patch_order)
					{
						const Patch& P = patches[k];
						float below = 0.f, above = 0.f;
						for (u32 ci : order)
						{
							const Clip& cl = clips[ci];
							if (cl.patch != k)
								continue;
							for (u32 i = 0; i < cl.poly.n; ++i)
							{
								const float dist = P.n.dotproduct(cl.poly.v[i]) - P.d;
								below = _min(below, dist);
								above = _max(above, dist);
							}
						}
						const u32 axis = SampleAxis(PackNormal(P.n));
						bool log = false;
						if (grid && !grid->logged)
							for (u32 ci : order)
								log = log || (clips[ci].patch == k && clips[ci].tri == grid->tri);
						const u32 part_count = split_patch(k, P.n, axis, log);

						// The whole patch's bake point candidates: its nearest point to L inset, then each clipped
						// triangle's centroid and its corners pulled a quarter towards it, nearest first.
						Fvector cand_p[BAKE_CANDIDATES];
						u32 cand_tri[BAKE_CANDIDATES];
						// A part's candidates: their cells' lifted link points (Cell::lifted), which the candidate must see.
						Fvector cand_link[BAKE_CANDIDATES];
						bool cand_linked = false;
						auto whole_candidates = [&]() -> u32
						{
							cand_linked = false;
							cand_p[0] = L;
							cand_tri[0] = 0;
							u32 cands = 1;
							float nearest = flt_max;
							const Clip* nearest_clip = nullptr;
							for (u32 ci : order)
							{
								const Clip& cl = clips[ci];
								if (cl.patch != k)
									continue;
								const Fvector np = nearest_on_poly(cl.poly, m_normal[cl.tri], L);
								const float d = np.distance_to_sqr(L);
								if (d < nearest)
								{
									nearest = d;
									cand_p[0] = np;
									cand_tri[0] = cl.tri;
									nearest_clip = &cl;
								}
							}
							if (nearest_clip)
								cand_p[0] = inset_on_poly(nearest_clip->poly, cand_p[0], BAKE_INSET);
							struct Candidate
							{
								Fvector p;
								u32 tri;
								float d;
							};
							xr_vector<Candidate> more;
							for (u32 ci : order)
							{
								const Clip& cl = clips[ci];
								if (cl.patch != k)
									continue;
								const Fvector centre = poly_centroid(cl.poly);
								more.push_back({centre, cl.tri, centre.distance_to_sqr(L)});
								for (u32 i = 0; i < cl.poly.n; ++i)
								{
									Fvector c;
									c.lerp(cl.poly.v[i], centre, .25f);
									c = inset_on_poly(cl.poly, c, BAKE_INSET);
									more.push_back({c, cl.tri, c.distance_to_sqr(L)});
								}
							}
							std::sort(more.begin(), more.end(), [](const Candidate& a, const Candidate& b) { return a.d < b.d; });
							for (const Candidate& c : more)
							{
								if (cands == BAKE_CANDIDATES)
									break;
								cand_p[cands] = c.p;
								cand_tri[cands] = c.tri;
								cands++;
							}
							return cands;
						};

						// A part's candidates: its cells' surface points inset, nearest to L first.
						auto part_candidates = [&](const Part& part) -> u32
						{
							part_cells.clear();
							for (u32 i = 0; i < REGION_CELLS; ++i)
								if (cells[i].on && cells[i].root == part.root)
									part_cells.push_back(i);
							std::sort(part_cells.begin(), part_cells.end(), [&](u32 a, u32 b)
							{
								return cells[a].p.distance_to_sqr(L) < cells[b].p.distance_to_sqr(L);
							});
							cand_linked = true;
							u32 cands = 0;
							for (u32 i : part_cells)
							{
								if (cands == BAKE_CANDIDATES)
									break;
								cand_p[cands] = inset_on_poly(clips[cells[i].clip].poly, cells[i].p, BAKE_INSET);
								cand_tri[cands] = cells[i].tri;
								cand_link[cands] = cells[i].lifted;
								cands++;
							}
							return cands;
						};
						// Whether p sees candidate i's lifted link point (hits on the patch's own triangles ignored).
						auto sees_link = [&](const Fvector& p, u32 i)
						{
							const Fvector& to = cand_link[i];
							Fvector dir;
							dir.sub(to, p);
							const float len = dir.magnitude();
							if (len < 1e-5f)
								return true;
							dir.div(len);
							Hit hit;
							if (!Trace(p, dir, ts, hit, len))
								return true;
							for (u32 ci : order)
								if (clips[ci].patch == k && clips[ci].tri == hit.tri)
									return true;
							return false;
						};

						// The first candidate off geometry, a part's also in sight of its cell's link point, as bs's bake point;
						// one sealed between its surface and one facing it only when no other is taken. salt tells the parts'
						// seeds apart.
						auto bake_point = [&](u32 cands, u32 salt, BakeSample& bs, float& open)
						{
							Fvector lifted[BAKE_CANDIDATES];
							bool sealed[BAKE_CANDIDATES];
							u32 passed = 0;
							for (u32 pass = 0; pass < 2; ++pass)
							{
								for (u32 i = 0; i < cands; ++i)
								{
									const Fvector& n = m_normal[cand_tri[i]];
									if (!pass)
									{
										sealed[i] = false;
										lifted[i] = LiftOff(Fvector().mad(cand_p[i], n, BAKE_LIFT), n, ts, &sealed[i]);
										passed += sealed[i] ? 1 : 0;
									}
									if (sealed[i] != (pass == 1))
										continue;
									const Fvector& p = lifted[i];
									if (cand_linked && !sees_link(p, i))
									{
										ts.split_crossed++;
										continue;
									}
									const u32 seed = hash_u32(u32(q.x) * 73856093u ^ u32(q.y) * 19349663u ^
									                          u32(q.z) * 83492791u ^ k * 2654435761u ^ i ^ salt * 0x9E3779B9u);
									if (TestPoint(p, n, seed, ts, open))
									{
										bs.p = p;
										bs.n = n;
										if (i)
											ts.moved++;
										if (!pass)
											for (u32 j = 0; j < i; ++j)
												ts.sealed_passed += sealed[j] ? 1 : 0;
										return true;
									}
								}
								if (!passed)
									break;
							}
							return false;
						};
						auto hidden_point = [&](BakeSample& bs, float& open)
						{
							out.lost[pi] |= LOST_HIDDEN;
							bs.n = m_normal[cand_tri[0]];
							bs.p.mad(cand_p[0], bs.n, BAKE_LIFT);
							bs.hidden = true;
							open = 0.f;
						};

						results.clear();
						if (part_count <= 1)
						{
							PartResult r;
							r.region = part_count ? parts[0].region : REGION_FULL;
							r.open = 1.f;
							if (!bake_point(whole_candidates(), 0, r.bs, r.open))
								hidden_point(r.bs, r.open);
							results.push_back(r);
						}
						else
						{
							// Parts inside geometry (under the wall that splits the patch) drop out while another part
							// is open; with none open the patch is one hidden sample over all of them.
							u32 lo0 = REGION_STEPS, hi0 = 0, lo1 = REGION_STEPS, hi1 = 0;
							for (u32 i = 0; i < part_count; ++i)
							{
								const Part& part = parts[i];
								lo0 = _min(lo0, part.lo[0]);
								hi0 = _max(hi0, part.hi[0]);
								lo1 = _min(lo1, part.lo[1]);
								hi1 = _max(hi1, part.hi[1]);
								PartResult r;
								r.region = part.region;
								r.part = i;
								r.open = 1.f;
								if (bake_point(part_candidates(part), i + 1, r.bs, r.open))
									results.push_back(r);
								else
									ts.split_hidden++;
							}
							if (results.empty())
							{
								PartResult r;
								r.region = lo0 | ((hi0 + 1) << 4) | (lo1 << 8) | ((hi1 + 1) << 12);
								r.open = 1.f;
								whole_candidates();
								hidden_point(r.bs, r.open);
								results.push_back(r);
							}
							else if (results.size() > 1)
							{
								ts.split++;
								ts.split_extra += results.size() - 1;
								// Each part's line against the cells of the others its box (and the tolerance) reaches.
								for (PartResult& r : results)
								{
									const Part& mine = parts[r.part];
									line_mine.clear();
									line_others.clear();
									for (u32 i = 0; i < REGION_CELLS; ++i)
									{
										if (!cells[i].on)
											continue;
										const u32 ci = i % REGION_STEPS, cj = i / REGION_STEPS;
										Fvector2 at;
										at.set((float(ci) + .5f) / float(REGION_STEPS) * 2.f - 1.f,
										       (float(cj) + .5f) / float(REGION_STEPS) * 2.f - 1.f);
										if (cells[i].root == mine.root)
										{
											line_mine.push_back(at);
											continue;
										}
										bool other = false;
										for (const PartResult& o : results)
											other = other || (&o != &r && cells[i].root == parts[o.part].root);
										if (other && ci + 1 >= mine.lo[0] && ci <= mine.hi[0] + 1 && cj + 1 >= mine.lo[1] &&
											cj <= mine.hi[1] + 1)
											line_others.push_back(at);
									}
									r.region |= region_line(line_mine, line_others);
								}
							}
						}

						for (PartResult& r : results)
						{
							if (stored == MAX_SAMPLES)
							{
								ts.overflow++;
								out.lost[pi] |= LOST_OVERFLOW;
								continue;
							}
							out.samples.push_back(PackSample(P.n, P.d - P.n.dotproduct(L), below, above, r.open, c, r.region));
							if (r.bs.hidden)
							{
								out.samples.back().info |= INFO_HIDDEN;
								ts.hidden++;
							}
							r.bs.pn = P.n;
							r.bs.pd = P.d;
							r.bs.below = below;
							r.bs.above = above;
							r.bs.axis = axis;
							r.bs.region = r.region;
							bake.push_back(r.bs);
							stored++;
						}
					}
					out.counts[pi] = u8(stored);
					ts.samples += stored;
				}
		return !out.samples.empty();
	}

	void Baker::AddPlaceStats(const xr_vector<ThreadStats>& threads)
	{
		for (const ThreadStats& ts : threads)
		{
			m_stats.rays_place += ts.rays;
			m_stats.alpha_passes += ts.alpha_passes;
			m_stats.leaf_passes += ts.leaf_passes;
			m_stats.lifted += ts.lifted;
			m_stats.facing += ts.facing;
			m_stats.facing_solid += ts.facing_solid;
			m_stats.facing_buried += ts.facing_buried;
			m_stats.facing_open += ts.facing_open;
			for (const auto& it : ts.facing_cells)
			{
				FacingCell& c = m_facing_cells[it.first];
				if (!c.count || floor_before(it.second.p, c.p))
				{
					const u32 count = c.count;
					c = it.second;
					c.count = count;
				}
				c.count += it.second.count;
			}
			m_stats.behind += ts.behind;
			for (const auto& it : ts.behind_cells)
			{
				FacingCell& c = m_behind_cells[it.first];
				if (!c.count || floor_before(it.second.p, c.p))
				{
					const u32 count = c.count;
					c = it.second;
					c.count = count;
				}
				c.count += it.second.count;
			}
			m_stats.floor_tests += ts.floor_tests;
			m_stats.floorless += ts.floorless;
			m_stats.floor_marginal += ts.floor_marginal;
			for (const auto& it : ts.floor_cells)
			{
				FloorCell& c = m_floor_cells[it.first];
				if (!c.count || floor_before(it.second.p, c.p))
				{
					c.p = it.second.p;
					c.n = it.second.n;
					c.floor = it.second.floor;
				}
				c.count += it.second.count;
			}
		}
	}

	void Baker::FloorRays(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts) const
	{
		for (u32 k = 0; k < u32(m_floor_dirs.size()); ++k)
		{
			Fvector dir;
			if (!floor_dir(m_floor_dirs[k], n, seed, dir))
			{
				Msg("*   floor ray %2u: %.2f %.2f %.2f after mirroring off the surface, not down: not used", k, dir.x,
				    dir.y, dir.z);
				continue;
			}
			Hit h;
			const bool hit = Trace(p, dir, ts, h);
			const bool floor = hit && !OpaqueBack(h.tri, dir);
			Msg("*   floor ray %2u along %.2f %.2f %.2f: %s", k, dir.x, dir.y, dir.z,
			    floor ? "floor" : hit ? "no floor (an opaque back face)" : "no floor (escapes)");
			Fvector o = p;
			float travelled = 0.f;
			for (u32 s = 0; s < FLOOR_WALK; ++s)
			{
				RayTree::Hit r;
				if (!Nearest(o, dir, m_ray_range - travelled, ts, r))
				{
					Msg("*     then nothing");
					break;
				}
				const u32 tri = HitTri(ts, r.tri);
				const float t = travelled + r.t;
				const bool back = m_normal[tri].dotproduct(dir) > 0.f;
				LPCSTR pass = !Opaque(tri, r.u, r.v) ? ", a transparent texel: passed"
					: LeafPass(tri, o, dir) ? ", a leaf texel: passed" : "";
				const bool stop = hit && tri == h.tri && t == h.t;
				Msg("*     %.3f m: the %s of %s (triangle %u, %s%s)%s%s", t, back ? "back" : "front", ShaderName(tri), tri,
				    m_class[tri] == SHADER_OPAQUE ? "opaque" : "alpha-tested",
				    m_twin[tri] != u32(-1) ? ", with a twin facing the other way" : "", pass,
				    stop ? " <- the test's trace stops here" : "");
				const float step = r.t + ALPHA_STEP;
				o.mad(dir, step);
				travelled += step;
			}
		}
	}

	bool Baker::BrickSpan(u32 t, Ivector3& a, Ivector3& b) const
	{
		const float c = m_inputs.spacing;
		const float B = float(BRICK_DIM) * c;
		const Ivector3 lo = m_range.lo, hi = m_range.hi;
		const Fbox tb = TriBox(t);
		a.set(iFloor(tb.min.x / B) - 1, iFloor(tb.min.y / B) - 1, iFloor(tb.min.z / B) - 1);
		b.set(iFloor((tb.max.x + c) / B), iFloor((tb.max.y + c) / B), iFloor((tb.max.z + c) / B));
		a.set(_max(a.x, lo.x), _max(a.y, lo.y), _max(a.z, lo.z));
		b.set(_min(b.x, hi.x), _min(b.y, hi.y), _min(b.z, hi.z));
		return a.x <= b.x && a.y <= b.y && a.z <= b.z;
	}

	void Baker::AddBrickStats(const xr_vector<ThreadStats>& threads)
	{
		for (const ThreadStats& ts : threads)
		{
			m_stats.points_surface += ts.points_surface;
			m_stats.patches += ts.patches;
			m_stats.samples += ts.samples;
			m_stats.hidden += ts.hidden;
			m_stats.overflow += ts.overflow;
			m_stats.moved += ts.moved;
			m_stats.split += ts.split;
			m_stats.split_extra += ts.split_extra;
			m_stats.split_hidden += ts.split_hidden;
			m_stats.split_crossed += ts.split_crossed;
			m_stats.sealed_passed += ts.sealed_passed;
		}
		AddPlaceStats(threads);
	}

	bool Baker::Place()
	{
		CTimerBase timer;
		timer.Start();

		const Ivector3 lo = m_range.lo, hi = m_range.hi;
		const int nx = hi.x - lo.x + 1, ny = hi.y - lo.y + 1, nz = hi.z - lo.z + 1;
		m_stats.bricks_total = u64(nx) * u64(ny) * u64(nz);
		SetStage("samples", m_stats.bricks_total);
		const int cols_x = (nx + COLUMN_BRICKS - 1) / COLUMN_BRICKS, cols_z = (nz + COLUMN_BRICKS - 1) / COLUMN_BRICKS;

		// A brick span meets one of the ranges.
		auto spans_range = [&](const Ivector3& a, const Ivector3& b)
		{
			for (const BrickRange& r : m_ranges)
				if (a.x <= r.hi.x && b.x >= r.lo.x && a.y <= r.hi.y && b.y >= r.lo.y && a.z <= r.hi.z && b.z >= r.lo.z)
					return true;
			return false;
		};
		xr_vector<xr_vector<u32>> columns(size_t(cols_x) * size_t(cols_z));
		const u32 tris = u32(m_normal.size());
		for (u32 t = 0; t < tris; ++t)
		{
			if (m_debris[t] || m_no_samples[t] || !m_indoor[t])
				continue;
			Ivector3 a, b;
			if (!BrickSpan(t, a, b) || !spans_range(a, b))
				continue;
			for (int cz = (a.z - lo.z) / COLUMN_BRICKS; cz <= (b.z - lo.z) / COLUMN_BRICKS; ++cz)
				for (int cx = (a.x - lo.x) / COLUMN_BRICKS; cx <= (b.x - lo.x) / COLUMN_BRICKS; ++cx)
					columns[size_t(cz) * cols_x + cx].push_back(t);
			for (const Fbox& box : m_range_boxes)
			{
				Poly p;
				p.n = 3;
				for (u32 k = 0; k < 3; ++k)
					p.v[k] = m_verts[m_index[t * 3 + k]];
				clip_poly(p, box);
				if (p.n < 3)
					continue;
				const float a = poly_area(p);
				const u16 id = m_shader[t];
				m_stats.area += a;
				m_stats.area_albedo += a * m_albedo[id];
				m_stats.area_chroma.mad(m_chroma[id], a);
				if (id >= m_inputs.shader_albedo.size() || m_inputs.shader_albedo[id] < 0.f)
					m_stats.area_fallback += a;
			}
		}

		xr_vector<ThreadStats> thread_stats(Threads());
		for (int cz = 0; cz < cols_z && !Cancelled(); ++cz)
			for (int cx = 0; cx < cols_x && !Cancelled(); ++cx)
			{
				xr_vector<u32>& list = columns[size_t(cz) * cols_x + cx];
				const Ivector3 clo = {lo.x + cx * COLUMN_BRICKS, lo.y, lo.z + cz * COLUMN_BRICKS};
				const Ivector3 chi = {_min(clo.x + COLUMN_BRICKS - 1, hi.x), hi.y, _min(clo.z + COLUMN_BRICKS - 1, hi.z)};
				const int bx = chi.x - clo.x + 1, by = chi.y - clo.y + 1, bz = chi.z - clo.z + 1;
				const u32 count = u32(bx * by * bz);
				if (list.empty())
				{
					m_progress_done += count;
					continue;
				}
				xr_vector<xr_vector<u32>> buckets(count);
				for (u32 t : list)
				{
					Ivector3 a, b;
					BrickSpan(t, a, b);
					a.set(_max(a.x, clo.x), a.y, _max(a.z, clo.z));
					b.set(_min(b.x, chi.x), b.y, _min(b.z, chi.z));
					for (int z = a.z; z <= b.z; ++z)
						for (int y = a.y; y <= b.y; ++y)
							for (int x = a.x; x <= b.x; ++x)
								buckets[size_t((z - clo.z) * by + (y - clo.y)) * bx + (x - clo.x)].push_back(t);
				}
				list.clear_and_free();

				xr_vector<u32> jobs;
				for (u32 i = 0; i < count; ++i)
				{
					const Ivector3 coord = {clo.x + int(i % u32(bx)), clo.y + int((i / u32(bx)) % u32(by)),
					                        clo.z + int(i / u32(bx * by))};
					if (buckets[i].empty() || !InRanges(coord))
						m_progress_done++;
					else
						jobs.push_back(i);
				}
				xr_vector<Brick> out(jobs.size());
				xr_vector<xr_vector<BakeSample>> out_bake(jobs.size());
				xr_vector<u8> filled(jobs.size(), 0);
				ParallelFor(u32(jobs.size()), [&](u32 j, u32 thread)
				{
					const u32 i = jobs[j];
					const Ivector3 coord = {clo.x + int(i % u32(bx)), clo.y + int((i / u32(bx)) % u32(by)),
					                        clo.z + int(i / u32(bx * by))};
					filled[j] = PlaceBrick(coord, buckets[i], thread_stats[thread], out[j], out_bake[j]) ? 1 : 0;
					m_progress_done++;
				});
				for (u32 j = 0; j < jobs.size(); ++j)
					if (filled[j])
					{
						m_result.data.bricks.push_back(std::move(out[j]));
						m_brick_bake.push_back(std::move(out_bake[j]));
					}
			}

		AddBrickStats(thread_stats);
		m_stats.bricks_stored = u32(m_result.data.bricks.size());
		if (!Cancelled() && m_stats.samples >= (1ull << 24))
		{
			Msg("! SGI: %llu samples, the renderer takes fewer than 16777216; raise r__sgi_spacing",
			    u64(m_stats.samples));
			return false;
		}
		if (!Cancelled())
		{
			SetStage("vertices");
			PlaceVertices();
		}
		if (!Cancelled())
		{
			SetStage("outdoor texels");
			PlaceTexels();
		}
		if (!Cancelled())
		{
			SetStage("collapsed charts");
			PlaceCollapsed();
		}
		m_stats.ms_place = timer.GetElapsed_ms();
		return !Cancelled();
	}

	void Baker::PlaceVertices()
	{
		m_vertex_bake.clear();
		m_vertex_of.clear();
		m_result.data.vertices.clear();
		xr_vector<u32> normal_of; // per bake point: its normal in m_vertex_normal
		xr_vector<u8> picked(m_verts.size(), 0); // vertices of the indoor visuals lit per vertex
		for (const VertexVisual& v : m_vertex_visuals)
		{
			bool in_box = false;
			if (v.outdoor)
			{
				for (u32 k = 0; k < v.count && !in_box; ++k)
					in_box = InBoxes(m_verts[v.first + k]);
			}
			else
			{
				Fbox b;
				b.invalidate();
				for (u32 k = 0; k < v.count; ++k)
					b.modify(m_verts[v.first + k]);
				Fvector centre;
				b.getcenter(centre);
				in_box = InBoxes(centre);
			}
			if (!in_box)
				continue;
			const u32 r = u32(m_result.data.vertices.size());
			VertexRange range;
			range.key = m_inputs.visual_keys[v.visual].vertices;
			range.bounds = m_inputs.visual_keys[v.visual].bounds;
			range.visual = v.visual;
			range.vb = v.vb;
			range.base = v.base;
			range.outdoor = v.outdoor;
			range.lights.resize(v.count);
			ZeroMemory(range.lights.data(), v.count * sizeof(VertexLight));
			range.points.resize(v.count);
			for (u32 k = 0; k < v.count; ++k)
			{
				PackPoint(range.bounds, m_verts[v.first + k], range.points[k].point);
				range.points[k].normal = m_vertex_file_normal[v.normal + k];
			}
			for (u32 k = 0; k < v.count; ++k)
			{
				if (v.outdoor)
				{
					if (!InBoxes(m_verts[v.first + k]))
						continue;
					m_stats.outdoor_vertices++;
				}
				else
				{
					picked[v.first + k] = 1;
					m_stats.vertices++;
				}
				m_vertex_of.push_back({r, k, v.first + k});
				normal_of.push_back(v.normal + k);
			}
			if (v.outdoor)
				m_stats.outdoor_vertex_visuals++;
			else
				m_stats.vertex_visuals++;
			m_result.data.vertices.push_back(std::move(range));
		}
		for (u32 t = 0; t < m_normal.size(); ++t)
		{
			const u32 i0 = m_index[t * 3], i1 = m_index[t * 3 + 1], i2 = m_index[t * 3 + 2];
			if (!picked[i0])
				continue;
			m_stats.vertex_edge_max = _max(m_stats.vertex_edge_max, _max(m_verts[i0].distance_to(m_verts[i1]),
				_max(m_verts[i1].distance_to(m_verts[i2]), m_verts[i2].distance_to(m_verts[i0]))));
		}

		m_vertex_bake.resize(m_vertex_of.size());
		xr_vector<ThreadStats> thread_stats(Threads());
		ParallelFor(u32(m_vertex_of.size()), [&](u32 i, u32 thread)
		{
			BakeSample& bs = m_vertex_bake[i];
			const VertexBake& vb = m_vertex_of[i];
			const Fvector& n = m_vertex_normal[normal_of[i]];
			bs.n = bs.pn = n;
			bs.p.mad(m_verts[vb.vert], n, BAKE_LIFT);
			bool sealed = false;
			bs.p = LiftOff(bs.p, n, thread_stats[thread], &sealed);
			bs.pd = n.dotproduct(bs.p);
			bs.below = bs.above = 0.f;
			float open = 0.f;
			bs.hidden = n.magnitude() < .5f || sealed ||
				!TestPoint(bs.p, n, hash_u32(i * 2654435761u + 17u), thread_stats[thread], open);
		});
		AddPlaceStats(thread_stats);
		if (Cancelled())
			return;

		// Rings: per range, the visual's triangles whose three vertices have bake points; vertices on one position with
		// normals within FIT_WELD_COS are one point.
		Ring& ring = m_vertex_ring;
		ring = Ring();
		const u32 points = u32(m_vertex_of.size());
		ring.group.resize(points);
		for (u32 i = 0; i < points; ++i)
			ring.group[i] = i;
		xr_vector<u32> point_at; // per vertex of the range: its bake point
		for (u32 pa = 0; pa < points;)
		{
			const u32 r = m_vertex_of[pa].range;
			u32 pb = pa;
			while (pb < points && m_vertex_of[pb].range == r)
				pb++;
			ring.mesh_first.push_back(pa);
			const u32 first = m_vertex_of[pa].vert - m_vertex_of[pa].index; // the visual's first vertex in m_verts
			const u32 count = u32(m_result.data.vertices[r].lights.size());
			point_at.assign(count, u32(-1));
			for (u32 i = pa; i < pb; ++i)
				point_at[m_vertex_of[i].index] = i;
			u32 tri_begin = 0, tri_end = 0;
			const auto g = std::lower_bound(m_geom_ranges.begin(), m_geom_ranges.end(), first,
			                                [](const GeomRange& x, u32 v) { return x.vert < v; });
			if (g != m_geom_ranges.end() && g->vert == first)
			{
				tri_begin = g->tri;
				tri_end = g + 1 != m_geom_ranges.end() ? (g + 1)->tri : u32(m_normal.size());
			}
			RingMesh(ring, m_vertex_bake, first, point_at, tri_begin, tri_end);
			pa = pb;
		}
		ring.mesh_first.push_back(points);
		xr_vector<ThreadStats> ring_stats(Threads());
		BuildRing(ring, m_vertex_bake, 0, ring_stats);
		AddPlaceStats(ring_stats);
	}

	bool Baker::PlaceTrees()
	{
		SetStage("trees");
		CTimerBase timer;
		timer.Start();
		m_tree_bake.clear();
		m_tree_of.clear();
		m_result.data.trees.clear();
		xr_vector<u32> order;
		for (u32 t = 0; t < m_tree_visuals.size(); ++t)
		{
			const TreeVisual& v = m_tree_visuals[t];
			if (!v.count)
				continue;
			m_stats.tree_visuals++;
			TreePoints(v, order);
			for (u32 k : order)
				m_tree_of.push_back({t, k});
		}
		m_stats.tree_points = m_tree_of.size();

		m_tree_bake.resize(m_tree_of.size());
		xr_vector<ThreadStats> thread_stats(Threads());
		ParallelFor(u32(m_tree_of.size()), [&](u32 i, u32 thread)
		{
			BakeSample& bs = m_tree_bake[i];
			const TreeVisual& v = m_tree_visuals[m_tree_of[i].tree];
			const u32 k = m_tree_of[i].index;
			const Fvector& n = m_tree_normal[v.vertex + k];
			bs.n = bs.pn = n;
			bs.p.mad(m_verts[v.first + k], n, BAKE_LIFT);
			bs.pd = n.dotproduct(bs.p);
			bs.below = bs.above = 0.f;
			float open = 0.f;
			bs.hidden = n.magnitude() < .5f ||
				!TestPoint(bs.p, n, hash_u32(i * 2654435761u + 29u), thread_stats[thread], open);
		});
		AddPlaceStats(thread_stats);
		m_stats.ms_place = timer.GetElapsed_ms();
		return !Cancelled();
	}

	void Baker::TreePoints(const TreeVisual& v, xr_vector<u32>& out) const
	{
		out.clear();
		float low = flt_max;
		for (u32 k = 0; k < v.count; ++k)
			low = _min(low, m_verts[v.first + k].y);
		xr_vector<u32> band, rest;
		for (u32 k = 0; k < v.count; ++k)
			if (TreeHemi(v, k) >= 0.f)
				(m_verts[v.first + k].y - low < TREE_LOW_HEIGHT ? band : rest).push_back(k);
		auto by_hemi = [&](u32 a, u32 c) { return TreeHemi(v, a) < TreeHemi(v, c); };
		std::stable_sort(band.begin(), band.end(), by_hemi);
		std::stable_sort(rest.begin(), rest.end(), by_hemi);
		const u32 points = u32(band.size() + rest.size());
		if (!points)
			return;
		const u32 total = _min(points, TREE_POINTS);
		const u32 share = u32((u64(total) * band.size() + points / 2) / points);
		u32 low_n = _min(u32(band.size()), _max(share, _min(TREE_LOW_POINTS, total)));
		const u32 rest_n = _min(u32(rest.size()), total - low_n);
		low_n = _min(u32(band.size()), total - rest_n);
		// Evenly over the sorted vertices, both ends included.
		auto spread = [&](const xr_vector<u32>& from, u32 n)
		{
			for (u32 i = 0; i < n; ++i)
				out.push_back(from[n > 1 ? u32((u64(i) * (from.size() - 1) + (n - 1) / 2) / (n - 1)) : 0]);
		};
		spread(band, low_n);
		spread(rest, rest_n);
		std::stable_sort(out.begin(), out.end(), by_hemi);
	}

	void Baker::OutdoorTexels(xr_vector<OutdoorTexel>& out, xr_vector<TexelPoint>& points, TexelMisses* misses,
	                          u32 only_map) const
	{
		struct Surface : TexelSurface
		{
			const Baker& b;
			u32 only_map;

			Surface(const Baker& baker, u32 only) : b(baker), only_map(only) {}
			u32 Triangles() const override { return u32(b.m_normal.size()); }
			TexelUse Triangle(u32 t, u32& map, Fvector p[3], Fvector2 uv[3]) const override
			{
				const int source = b.m_vanilla_source[t];
				if (b.m_indoor[t] || b.m_no_samples[t] || source < 0)
					return TEXEL_SKIP;
				if (only_map != u32(-1) && u32(source) != only_map)
					return TEXEL_SKIP;
				if (!b.TouchesBoxes(b.TriBox(t)))
					return TEXEL_SKIP;
				const Lightmap& lm = b.m_lightmaps[source];
				b.TexelUV(t, lm, uv);
				for (u32 k = 0; k < 3; ++k)
					p[k] = b.m_verts[b.m_index[t * 3 + k]];
				const u32 tw = b.m_twin[t];
				const bool below = tw != u32(-1) && b.m_normal[t].y < b.m_normal[tw].y;
				if (b.BaseUV(source))
				{
					// Both copies of two-sided terrain read the same texels.
					if (below)
						return TEXEL_TWIN;
					bool inside = true;
					for (u32 k = 0; k < 3; ++k)
						inside = inside && uv[k].x >= 0.f && uv[k].y >= 0.f && uv[k].x <= float(lm.width) &&
							uv[k].y <= float(lm.height);
					if (!inside)
						return TEXEL_UV_OUTSIDE;
				}
				else if (below && b.m_vanilla_source[tw] == source && !b.m_indoor[tw] && !b.m_no_samples[tw])
				{
					Fvector q[3];
					Fvector2 quv[3];
					b.TexelUV(tw, lm, quv);
					for (u32 k = 0; k < 3; ++k)
						q[k] = b.m_verts[b.m_index[tw * 3 + k]];
					if (TwinTexels(p, uv, q, quv))
						return TEXEL_TWIN;
				}
				map = u32(source);
				return TEXEL_USE;
			}
			bool Keep(u32 t, const Fvector& p, float b1, float b2) const override
			{
				return b.InBoxes(p) && !(b.m_class[t] == SHADER_AREF && !b.Opaque(t, b1, b2));
			}
		};
		xr_vector<std::pair<u32, u32>> sizes;
		for (const Lightmap& lm : m_lightmaps)
			sizes.push_back({lm.width, lm.height});
		TexelCandidates(Surface(*this, only_map), sizes, out, points, misses);
	}

	void Baker::PlaceTexels()
	{
		m_texel_bake.clear();
		m_texel_of.clear();
		m_texel_hidden.clear();
		m_zone_sites.clear();
		m_zone_site_tris.clear();
		m_result.data.texels.clear();

		// Hidden texels are filled after the light passes or stay unbaked.
		m_result.data.texels.resize(m_lightmaps.size());
		for (u32 k = 0; k < m_lightmaps.size(); ++k)
		{
			m_result.data.texels[k].name = m_inputs.lightmaps[k].first;
			m_result.data.texels[k].width = m_lightmaps[k].width;
			m_result.data.texels[k].height = m_lightmaps[k].height;
			m_result.data.texels[k].key = m_inputs.lightmap_key[k];
			m_result.data.texels[k].bounds = m_inputs.lightmap_bounds[k];
		}
		// p: c's point lifted (TexelSide::p).
		auto bake_point = [&](const TexelPoint& c, const Fvector& p, BakeSample& bs)
		{
			const Fvector& n = m_normal[c.tri];
			bs.n = bs.pn = n;
			bs.p = p;
			bs.pd = n.dotproduct(bs.p);
			bs.below = bs.above = 0.f;
			bs.hidden = false;
		};
		// World size of one texel of map on triangle tri, metres; 0 on a collapsed chart.
		auto texel_size = [&](u32 tri, u32 map)
		{
			Fvector2 uv[3];
			Fvector e1, e2, cr;
			TexelUV(tri, m_lightmaps[map], uv);
			const float uv_area =
			    _abs((uv[1].x - uv[0].x) * (uv[2].y - uv[0].y) - (uv[2].x - uv[0].x) * (uv[1].y - uv[0].y)) * .5f;
			e1.sub(m_verts[m_index[tri * 3 + 1]], m_verts[m_index[tri * 3]]);
			e2.sub(m_verts[m_index[tri * 3 + 2]], m_verts[m_index[tri * 3]]);
			cr.crossproduct(e1, e2);
			return uv_area >= STRIP_AREA_MIN ? _sqrt(cr.magnitude() * .5f / uv_area) : 0.f;
		};

		xr_vector<ThreadStats> thread_stats(Threads()), pair_stats(Threads());
		xr_vector<xr_vector<TexelSide>> thread_sides(Threads());
		ThreadStats far_stats;
		// The far sides of split texels follow every map's first points in m_texel_of: until then a first point's other
		// and its zone site's b (split_sites) count among far_bake / far_texel.
		xr_vector<BakeSample> far_bake;
		xr_vector<TexelBake> far_texel;
		xr_vector<u32> split_sites;
		TexelMisses missed; // its texels left empty: missed_texels counts them
		u32 missed_texels = 0;
		u64 tested = 0;
		// Map by map: texels in OutdoorTexels' order over all maps, texel_base + i that of map's texel i.
		u32 texel_base = 0;
		for (u32 map = 0; map < m_lightmaps.size() && !Cancelled(); ++map)
		{
			xr_vector<OutdoorTexel> texels;
			xr_vector<TexelPoint> candidates;
			TexelMisses misses;
			OutdoorTexels(texels, candidates, &misses, map);
			missed.tris += misses.tris;
			missed.area += misses.area;
			missed.texels_unbaked += misses.texels_unbaked;
			missed.uv_outside += misses.uv_outside;
			missed.twins_dropped += misses.twins_dropped;
			tested += texels.size();
			missed_texels += u32(misses.texels.size());

			const u32 count = u32(texels.size());
			xr_vector<BakeSample> points(count);
			xr_vector<u32> at(count, 0); // per texel: its bake point's candidate, counted from its first
			xr_vector<u32> far_of(count, u32(-1)); // per texel: its far side's first candidate, in the candidates
			ParallelFor(count, [&](u32 i, u32 thread)
			{
				// A texel with no open side takes a baked neighbour's light.
				const OutdoorTexel& t = texels[i];
				BakeSample& bs = points[i];
				bs.hidden = true;
				xr_vector<TexelSide>& sides = thread_sides[thread];
				const TexelSidePick pick = TexelSides(t, texel_base + i, candidates, thread_stats[thread], sides);
				if (pick.bake_side == u32(-1))
					return;
				const TexelSide& bake = sides[pick.bake_side];
				at[i] = bake.first;
				bake_point(candidates[t.first + bake.first], bake.p, bs);
				if (pick.far_side == u32(-1))
					return;
				far_of[i] = t.first + sides[pick.far_side].first;
			});
			if (Cancelled())
				return;

			xr_vector<u32> baked(count, u32(-1)); // per texel: its first bake point in m_texel_of
			for (u32 i = 0; i < count; ++i)
			{
				const OutdoorTexel& t = texels[i];
				if (!t.grid && t.strip)
					m_stats.texels_strip++;
				else if (!t.grid)
					m_stats.texels_collapsed++;
				if (points[i].hidden)
				{
					HiddenTexel h = {t.map, t.texel, {0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 0.f};
					if (t.count)
					{
						const TexelPoint& c = candidates[t.first];
						h.p = c.p;
						h.n = m_normal[c.tri];
						h.reach = _max(FILL_REACH, FILL_TEXELS * texel_size(c.tri, t.map));
					}
					m_texel_hidden.push_back(h);
					continue;
				}
				if (at[i])
					m_stats.texels_moved++;
				const u32 tri = candidates[t.first + at[i]].tri;
				baked[i] = u32(m_texel_of.size());
				m_texel_bake.push_back(points[i]);
				m_texel_of.push_back({t.map, t.texel, texel_size(tri, t.map), tri, u32(-1)});
				if (far_of[i] == u32(-1))
					continue;
				const TexelPoint& c = candidates[far_of[i]];
				Fvector p;
				p.mad(c.p, m_normal[c.tri], BAKE_LIFT);
				BakeSample bs;
				bake_point(c, LiftOff(p, m_normal[c.tri], far_stats), bs);
				m_texel_of.back().other = u32(far_texel.size());
				far_bake.push_back(bs);
				far_texel.push_back({t.map, t.texel, texel_size(c.tri, t.map), c.tri, baked[i]});
				m_stats.texels_split++;
			}
			if (Cancelled())
				return;

			// Lattice zone sites: split texels, and texels with an occluder between their bake point and their right
			// or lower neighbour's in the map (bake points in sight of each other are the light's own gradient). A
			// neighbour inside geometry (the occluder across it, filled from either side) is stepped over to the next
			// texel.
			std::unordered_map<u64, u32> texel_index; // map << 32 | texel -> its texel, with candidates
			for (u32 i = 0; i < count; ++i)
				if (texels[i].count)
					texel_index.emplace(u64(texels[i].map) << 32 | texels[i].texel, i);
			xr_vector<u32> pair(size_t(count) * 2, u32(-1)); // per texel: its right / lower neighbour past an occluder
			xr_vector<u32> pair_skip(size_t(count) * 2, u32(-1)); // the texel inside geometry between them
			ParallelFor(count, [&](u32 i, u32 thread)
			{
				if (baked[i] == u32(-1))
					return;
				const OutdoorTexel& t = texels[i];
				const TexelBake& tb = m_texel_of[baked[i]];
				if (tb.size <= 0.f)
					return;
				const u32 width = m_lightmaps[t.map].width;
				for (u32 k = 0; k < 2; ++k)
				{
					u32 j = u32(-1), skipped = u32(-1);
					for (u32 n = 1; n <= 2; ++n)
					{
						if (!k && t.texel % width + n >= width)
							break;
						const auto it = texel_index.find(u64(t.map) << 32 | (t.texel + n * (k ? width : 1)));
						if (it == texel_index.end())
							break;
						if (baked[it->second] != u32(-1))
						{
							j = it->second;
							break;
						}
						skipped = it->second;
					}
					if (j == u32(-1))
						continue;
					const float size = _max(tb.size, m_texel_of[baked[j]].size);
					Fvector dir;
					dir.sub(points[j].p, points[i].p);
					const float len = dir.magnitude();
					Hit h;
					if (len < 1e-4f || len > ZONE_PAIR_SPAN * size * (skipped == u32(-1) ? 1.f : 2.f) ||
					    !Trace(points[i].p, dir.div(len), pair_stats[thread], h, len))
						continue;
					pair[size_t(i) * 2 + k] = j;
					pair_skip[size_t(i) * 2 + k] = skipped;
				}
			});

			auto texel_tris = [&](u32 i)
			{
				const OutdoorTexel& t = texels[i];
				for (u32 k = 0; k < t.count; ++k)
					m_zone_site_tris.push_back(candidates[t.first + k].tri);
			};
			for (u32 i = 0; i < count; ++i)
			{
				if (baked[i] == u32(-1))
					continue;
				const u32 a = baked[i];
				const TexelBake& tb = m_texel_of[a];
				const float size = tb.size > 0.f ? tb.size : m_inputs.spacing;
				if (tb.other != u32(-1))
				{
					ZoneSite z = {a, tb.other, false, size, u32(m_zone_site_tris.size()), 0};
					texel_tris(i);
					z.tris_count = u32(m_zone_site_tris.size()) - z.tris_first;
					split_sites.push_back(u32(m_zone_sites.size()));
					m_zone_sites.push_back(z);
					m_stats.zone_sites_split++;
				}
				for (u32 k = 0; k < 2; ++k)
				{
					const u32 j = pair[size_t(i) * 2 + k];
					if (j == u32(-1))
						continue;
					const float pair_size = _max(size, m_texel_of[baked[j]].size);
					ZoneSite z = {a, baked[j], false, pair_size, u32(m_zone_site_tris.size()), 0};
					texel_tris(i);
					texel_tris(j);
					if (pair_skip[size_t(i) * 2 + k] != u32(-1))
						texel_tris(pair_skip[size_t(i) * 2 + k]);
					z.tris_count = u32(m_zone_site_tris.size()) - z.tris_first;
					m_zone_sites.push_back(z);
					m_stats.zone_sites_pair++;
				}
			}
			texel_base += count;
		}
		AddPlaceStats(thread_stats);
		AddPlaceStats(pair_stats);
		m_stats.texels_tested = tested;
		m_stats.texel_tris_missed = missed.tris;
		m_stats.texel_missed_area = float(missed.area);
		m_stats.texel_missed_texels = missed_texels;
		m_stats.texel_missed_unbaked = missed.texels_unbaked;
		m_stats.texel_uv_outside = missed.uv_outside;
		m_stats.texel_twins_dropped = missed.twins_dropped;
		if (Cancelled())
			return;

		m_texel_far_first = u32(m_texel_of.size());
		for (TexelBake& tb : m_texel_of)
			if (tb.other != u32(-1))
				tb.other += m_texel_far_first;
		for (u32 z : split_sites)
			m_zone_sites[z].b += m_texel_far_first;
		m_texel_bake.insert(m_texel_bake.end(), far_bake.begin(), far_bake.end());
		m_texel_of.insert(m_texel_of.end(), far_texel.begin(), far_texel.end());
	}

	void Baker::WidenZones()
	{
		std::unordered_map<u64, u32> brick_of; // zone_key -> m_zone_bricks
		for (u32 j = 0; j < m_zone_bricks.size(); ++j)
		{
			const Ivector3& q = m_zone_bricks[j].coord;
			brick_of.emplace(zone_key(q.x, q.y, q.z), j);
		}
		const float c = m_inputs.spacing;
		const float size = float(BRICK_DIM) * c;
		xr_vector<xr_vector<std::pair<u32, u32>>> thread_added(Threads()); // zone brick, triangle
		auto reach = [&](u32 t, const Fbox& support, Poly& p)
		{
			p.n = 3;
			for (u32 k = 0; k < 3; ++k)
				p.v[k] = m_verts[m_index[t * 3 + k]];
			clip_poly(p, support);
			return p.n >= 3 && poly_area(p) >= MIN_CLIP_AREA;
		};
		ParallelFor(u32(m_normal.size()), [&](u32 t, u32 thread)
		{
			Ivector3 a, b;
			if (m_indoor[t] || m_no_samples[t] || m_debris[t] || m_vanilla_source[t] < 0 || !BrickSpan(t, a, b))
				return;
			for (int z = a.z; z <= b.z; ++z)
				for (int y = a.y; y <= b.y; ++y)
					for (int x = a.x; x <= b.x; ++x)
					{
						const auto it = brick_of.find(zone_key(x, y, z));
						if (it == brick_of.end())
							continue;
						const xr_vector<u32>& tris = m_zone_bricks[it->second].tris;
						if (std::binary_search(tris.begin(), tris.end(), t))
							continue;
						Fbox support;
						support.min.set(float(x) * size - c, float(y) * size - c, float(z) * size - c);
						support.max.set(float(x + 1) * size, float(y + 1) * size, float(z + 1) * size);
						Poly p, theirs;
						if (!reach(t, support, p))
							continue;
						for (u32 s : tris)
						{
							const Fvector& n = m_normal[s];
							if (n.dotproduct(m_normal[t]) < PATCH_COS)
								continue;
							const float d = n.dotproduct(m_verts[m_index[s * 3]]);
							bool within = true;
							for (u32 i = 0; i < p.n && within; ++i)
								within = _abs(n.dotproduct(p.v[i]) - d) <= PATCH_SLAB;
							if (!within || !reach(s, support, theirs))
								continue;
							thread_added[thread].emplace_back(it->second, t);
							break;
						}
					}
		});
		for (const auto& added : thread_added)
			for (const auto& [brick, tri] : added)
				m_zone_bricks[brick].tris.push_back(tri);
		for (ZoneBrick& zb : m_zone_bricks)
			std::sort(zb.tris.begin(), zb.tris.end());
	}

	void Baker::PlaceZones()
	{
		m_zone_first = u32(m_result.data.bricks.size());
		{
			std::unordered_map<u64, u32> stored;
			for (const Brick& b : m_result.data.bricks)
				stored.emplace(zone_key(b.coord.x, b.coord.y, b.coord.z), 0);
			xr_vector<ZoneBrick> jobs;
			for (ZoneBrick& zb : m_zone_bricks)
				if (stored.count(zone_key(zb.coord.x, zb.coord.y, zb.coord.z)))
					m_stats.zone_bricks_indoor++;
				else
					jobs.push_back(std::move(zb));
			m_zone_bricks.swap(jobs);
		}
		WidenZones();
		m_progress_done += m_stats.zone_bricks_indoor;
		const u32 count = u32(m_zone_bricks.size());
		xr_vector<Brick> out(count);
		xr_vector<xr_vector<BakeSample>> out_bake(count);
		xr_vector<u8> filled(count, 0);
		xr_vector<ThreadStats> thread_stats(Threads());
		ParallelFor(count, [&](u32 j, u32 thread)
		{
			const ZoneBrick& zb = m_zone_bricks[j];
			filled[j] = PlaceBrick(zb.coord, zb.tris, thread_stats[thread], out[j], out_bake[j], zb.points) ? 1 : 0;
			m_progress_done++;
		});
		AddBrickStats(thread_stats);
		for (u32 j = 0; j < count; ++j)
			if (filled[j])
			{
				m_stats.zone_bricks++;
				m_stats.zone_samples += out[j].samples.size();
				m_result.data.bricks.push_back(std::move(out[j]));
				m_brick_bake.push_back(std::move(out_bake[j]));
			}
		m_stats.bricks_stored = u32(m_result.data.bricks.size());
	}

	Baker::TexelSidePick Baker::TexelSides(const OutdoorTexel& t, u32 i, const xr_vector<TexelPoint>& candidates,
	                                       ThreadStats& ts, xr_vector<TexelSide>& sides) const
	{
		sides.clear();
		for (u32 k = 0; k < t.count; ++k)
		{
			const TexelPoint& c = candidates[t.first + k];
			const Fvector& n = m_normal[c.tri];
			Fvector p;
			p.mad(c.p, n, BAKE_LIFT);
			p = LiftOff(p, n, ts);
			bool joined = false;
			for (TexelSide& side : sides)
			{
				Fvector dir;
				dir.sub(p, side.p);
				const float len = dir.magnitude();
				Hit h;
				if (len < 1e-4f || !Trace(side.p, dir.div(len), ts, h, len))
				{
					side.count++;
					joined = true;
					break;
				}
			}
			if (joined)
				continue;
			float open = 0.f;
			sides.push_back({p, k, 1, TestPoint(p, n, texel_seed(i, k), ts, open)});
		}
		TexelSidePick pick;
		for (u32 s = 0; s < sides.size(); ++s)
		{
			if (!sides[s].open)
				continue;
			pick.open += sides[s].count;
			if (pick.bake_side == u32(-1))
				pick.bake_side = s;
			else if (pick.far_side == u32(-1) || sides[s].count > sides[pick.far_side].count)
				pick.far_side = s;
		}
		return pick;
	}
}
