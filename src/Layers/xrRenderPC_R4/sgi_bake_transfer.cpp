#include "stdafx.h"
#include "sgi_bake_internal.h"
#include "sgi_bake_format.h"
#include "sgi_internal.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace sgi
{
	namespace
	{
		const float COLUMN = 1.f; // metres
		const float SAMPLE_LIFT = .06f; // a sample's point above its plane
		// Neighbouring samples of one surface: each one's point this near the other's plane at most. A step between
		// them (a floor and the top of what stands on it) parts them.
		const float SURFACE_GAP = .15f;
		// A sample's point is in the open when its probe rays meet no back face this near.
		const float PROBE_RANGE = .3f;
		const float NEIGHBOUR_COS = .7f; // neighbouring samples of one surface: their normals at least this close
		// A sample without a point takes a neighbour's panel: normals this close, planes within this many metres.
		const float ADOPT_COS = .9f;
		const float ADOPT_PLANE = .05f;
		const u32 NODE_ORIGINS = 8; // samples a node's rays leave from
		// An origin with a larger share of its rays ending on back faces is left out.
		const float ORIGIN_BACK = 1.f / 3.f;
		const float HIT_COS = .9f; // a hit is on a sample's surface: normals this close,
		const float HIT_SLAB = .03f; // within the sample's slab and this many metres,
		const float HIT_REGION = .03f; // within its region and this many metres
		const float OUTDOOR_STEP = .25f; // metres between the points taken over the outdoor triangles
		const float OUTDOOR_MIN_AREA = .25f; // of an outdoor panel, square metres
		// Outdoor panels and nodes link within this many metres: an outdoor node's rays end there, a lattice node's ray
		// that ends on an outdoor panel further off is dropped.
		const float OUTDOOR_REACH = 32.f;
		const u32 OUTDOOR_LINKS = 64; // an outdoor node keeps this many
		// Outdoor points of one piece of surface: this near, and joined as neighbouring samples are (NEIGHBOUR_COS,
		// SURFACE_GAP, a clear line between their lifted points).
		const float PIECE_JOIN = .45f;
		const u32 PIECE_EDGES = 4; // joined point pairs counted between two pieces across a cell border
		const float PIECE_PAD = .02f; // a piece's slab beyond its points, metres
		// A point in a cell without an entry of its axis goes to the cell across a face it lies this near: a surface
		// on a cell border has its entry on either side.
		const float PIECE_BORDER = .05f;
		const float PIECE_HIT = .25f; // a hit is on a piece no further than this (PieceNear)

		enum : u8
		{
			SITE_NONE, // hidden, or a zone sample
			SITE_OPEN,
			SITE_BURIED, // no point of its region is in the open
		};

		struct Site
		{
			Fvector p; // on its plane, in its region
			Fvector n;
			Ivector3 lattice;
			float offset;
			u8 group;
			u8 state;
		};

		struct Sets
		{
			xr_vector<u32> parent;

			u32 Find(u32 i)
			{
				while (parent[i] != i)
				{
					parent[i] = parent[parent[i]];
					i = parent[i];
				}
				return i;
			}
			void Join(u32 a, u32 b)
			{
				a = Find(a);
				b = Find(b);
				if (a != b)
					parent[_max(a, b)] = _min(a, b);
			}
		};

		u64 brick_key(const Ivector3& b)
		{
			return (u64(u32(b.x) & 0x1FFFFF) << 42) | (u64(u32(b.y) & 0x1FFFFF) << 21) | u64(u32(b.z) & 0x1FFFFF);
		}

		// A region's box over its two axes, relative to the lattice point.
		void region_box(u32 region, float c, float lo[2], float hi[2])
		{
			for (u32 i = 0; i < 2; ++i)
			{
				lo[i] = (float((region >> (i * 8)) & 15) / float(REGION_STEPS) * 2.f - 1.f) * c;
				hi[i] = (float((region >> (i * 8 + 4)) & 15) / float(REGION_STEPS) * 2.f - 1.f) * c;
			}
		}
	}

	bool Baker::BakeTransfer()
	{
		CTimerBase timer;
		timer.Start();
		const Data* d = m_inputs.frozen;
		if (!d || d->bricks.empty())
		{
			Msg("! SGI: transfer bake: the scene has no lattice");
			return false;
		}
		SetStage("transfer points");
		string1024 line;
		const float c = d->spacing;
		const u32 threads = Threads();
		xr_vector<ThreadStats> stats(threads);
		const u32 brick_count = u32(d->bricks.size());

		// The lattice samples in brick order.
		xr_vector<u32> point_first(size_t(brick_count) * BRICK_POINTS + 1);
		std::unordered_map<u64, u32> brick_at;
		brick_at.reserve(brick_count);
		u32 total = 0;
		for (u32 b = 0; b < brick_count; ++b)
		{
			brick_at[brick_key(d->bricks[b].coord)] = b;
			for (u32 p = 0; p < BRICK_POINTS; ++p)
			{
				point_first[size_t(b) * BRICK_POINTS + p] = total;
				total += d->bricks[b].counts[p];
			}
		}
		point_first.back() = total;
		xr_vector<const Sample*> sample(total);
		xr_vector<Site> sites(total);
		u32 hidden = 0, zone = 0;
		for (u32 b = 0; b < brick_count; ++b)
		{
			const Brick& brick = d->bricks[b];
			const Sample* s = brick.samples.data();
			for (u32 p = 0; p < BRICK_POINTS; ++p)
				for (u32 k = 0; k < brick.counts[p]; ++k, ++s)
				{
					const u32 i = point_first[size_t(b) * BRICK_POINTS + p] + k;
					sample[i] = s;
					Site& site = sites[i];
					site.lattice.set(brick.coord.x * int(BRICK_DIM) + int(p % BRICK_DIM),
					                 brick.coord.y * int(BRICK_DIM) + int(p / BRICK_DIM % BRICK_DIM),
					                 brick.coord.z * int(BRICK_DIM) + int(p / (BRICK_DIM * BRICK_DIM)));
					site.n = UnpackNormal(s->normal);
					site.offset = PlaneOffset(s->plane, c);
					const u32 axis = SampleAxis(s->normal);
					site.group = u8(axis * 2 + (site.n[axis] < 0.f ? 1 : 0));
					site.state = SITE_BURIED;
					if (s->info & INFO_HIDDEN)
					{
						site.state = SITE_NONE;
						++hidden;
					}
					else if (s->info & INFO_BARE)
					{
						site.state = SITE_NONE;
						++zone;
					}
				}
		}
		auto lattice_pos = [&](const Ivector3& l)
		{
			return Fvector().set(float(l.x) * c, float(l.y) * c, float(l.z) * c);
		};
		// The samples at a lattice point: the first's index and their number.
		auto samples_at = [&](const Ivector3& l, u32& first)
		{
			const int dim = int(BRICK_DIM);
			const Ivector3 b = {FloorDiv(l.x, dim), FloorDiv(l.y, dim), FloorDiv(l.z, dim)};
			const auto it = brick_at.find(brick_key(b));
			if (it == brick_at.end())
				return 0u;
			const u32 p = u32(l.x - b.x * int(BRICK_DIM)) + u32(l.y - b.y * int(BRICK_DIM)) * BRICK_DIM +
				u32(l.z - b.z * int(BRICK_DIM)) * BRICK_DIM * BRICK_DIM;
			first = point_first[size_t(it->second) * BRICK_POINTS + p];
			return u32(d->bricks[it->second].counts[p]);
		};
		auto back_face = [&](u32 tri, const Fvector& dir)
		{
			if (m_twin[tri] != u32(-1) && m_normal[tri].dotproduct(dir) >= 0.f)
				tri = m_twin[tri];
			return m_normal[tri].dotproduct(dir) >= 0.f && m_class[tri] != SHADER_AREF;
		};

		// A point per sample: on its plane, in its region, with nothing's back within PROBE_RANGE of it.
		ParallelFor(total, [&](u32 i, u32 thread)
		{
			Site& site = sites[i];
			if (site.state == SITE_NONE)
				return;
			ThreadStats& ts = stats[thread];
			const Sample& s = *sample[i];
			const u32 axis = site.group / 2;
			u32 a, b;
			RegionAxes(axis, a, b);
			float lo[2], hi[2];
			region_box(s.region, c, lo, hi);
			Fvector t, bt;
			make_frame(site.n, 0, t, bt);
			Fvector probes[5];
			probes[0] = site.n;
			probes[1].mad(t, site.n, .25f).normalize();
			probes[2].invert(t).mad(site.n, .25f).normalize();
			probes[3].mad(bt, site.n, .25f).normalize();
			probes[4].invert(bt).mad(site.n, .25f).normalize();
			const Fvector at = lattice_pos(site.lattice);
			const float third = 1.f / 3.f;
			static const float STEPS[10][2] = {{1.5f, 1.5f}, {.5f, .5f}, {1.5f, .5f}, {2.5f, .5f}, {.5f, 1.5f},
			                                    {2.5f, 1.5f}, {.5f, 2.5f}, {1.5f, 2.5f}, {2.5f, 2.5f}, {-1.f, -1.f}};
			for (u32 k = 0; k < 10; ++k)
			{
				Fvector rel = {0.f, 0.f, 0.f};
				if (STEPS[k][0] >= 0.f)
				{
					rel[a] = lo[0] + (hi[0] - lo[0]) * STEPS[k][0] * third;
					rel[b] = lo[1] + (hi[1] - lo[1]) * STEPS[k][1] * third;
				}
				else
				{
					// The lattice point's own place over the two axes, when the region holds it.
					if (lo[0] > 0.f || hi[0] < 0.f || lo[1] > 0.f || hi[1] < 0.f)
						continue;
				}
				rel[axis] = (site.offset - site.n[a] * rel[a] - site.n[b] * rel[b]) / site.n[axis];
				if (!InRegion(s.region, axis, rel, c, 0.f))
					continue;
				Fvector p, from;
				p.add(at, rel);
				from.mad(p, site.n, SAMPLE_LIFT);
				bool open = true;
				for (u32 r = 0; r < 5 && open; ++r)
				{
					Hit h;
					if (Trace(from, probes[r], ts, h, PROBE_RANGE) && back_face(h.tri, probes[r]))
						open = false;
				}
				if (open)
				{
					site.p = p;
					site.state = SITE_OPEN;
					return;
				}
			}
		});
		if (Cancelled())
			return false;
		const u32 ms_points = timer.GetElapsed_ms();

		// A sample's column over the two axes other than its group's.
		auto column_of = [&](const Site& s, s32 col[2])
		{
			u32 a, b;
			RegionAxes(s.group / 2, a, b);
			col[0] = iFloor(s.p[a] / COLUMN);
			col[1] = iFloor(s.p[b] / COLUMN);
		};
		// Samples of one piece of surface: lattice neighbours of one group with a clear line between their lifted
		// points. Inside one column they make a panel; across columns they join their panels' corners.
		SetStage("transfer surfaces");
		xr_vector<xr_vector<std::pair<u32, u32>>> edges(threads), crossings(threads);
		xr_vector<u64> edge_tests(threads, 0);
		ParallelFor(total, [&](u32 i, u32 thread)
		{
			const Site& site = sites[i];
			if (site.state != SITE_OPEN)
				return;
			ThreadStats& ts = stats[thread];
			Fvector from;
			from.mad(site.p, site.n, SAMPLE_LIFT);
			s32 column[2];
			column_of(site, column);
			auto link = [&](u32 j)
			{
				const Site& other = sites[j];
				if (other.state != SITE_OPEN || other.group != site.group ||
					other.n.dotproduct(site.n) < NEIGHBOUR_COS)
					return;
				Fvector between;
				between.sub(other.p, site.p);
				if (_abs(site.n.dotproduct(between)) > SURFACE_GAP || _abs(other.n.dotproduct(between)) > SURFACE_GAP)
					return;
				Fvector to, dir;
				to.mad(other.p, other.n, SAMPLE_LIFT);
				dir.sub(to, from);
				const float dist = dir.magnitude();
				++edge_tests[thread];
				if (dist > 1e-4f)
				{
					dir.div(dist);
					Hit h;
					if (Trace(from, dir, ts, h, dist))
						return;
				}
				s32 there[2];
				column_of(other, there);
				(there[0] == column[0] && there[1] == column[1] ? edges : crossings)[thread].push_back({i, j});
			};
			u32 first = 0;
			const u32 here = samples_at(site.lattice, first);
			for (u32 k = 0; k < here; ++k)
				if (first + k > i)
					link(first + k);
			for (u32 axis = 0; axis < 3; ++axis)
			{
				Ivector3 l = site.lattice;
				l[axis] += 1;
				const u32 n = samples_at(l, first);
				for (u32 k = 0; k < n; ++k)
					link(first + k);
			}
		});
		if (Cancelled())
			return false;
		Sets sets;
		sets.parent.resize(total);
		for (u32 i = 0; i < total; ++i)
			sets.parent[i] = i;
		u64 edge_count = 0, crossing_count = 0, tests = 0;
		for (u32 t = 0; t < threads; ++t)
		{
			for (const auto& e : edges[t])
				sets.Join(e.first, e.second);
			edge_count += edges[t].size();
			crossing_count += crossings[t].size();
			tests += edge_tests[t];
			edges[t].clear();
			edges[t].shrink_to_fit();
		}
		const u32 ms_surfaces = timer.GetElapsed_ms();

		// Panels: the open samples joined inside one column.
		u32 open = 0, buried = 0;
		xr_vector<u32> order;
		for (u32 i = 0; i < total; ++i)
			if (sites[i].state == SITE_OPEN)
			{
				order.push_back(i);
				++open;
			}
			else if (sites[i].state == SITE_BURIED)
				++buried;
		xr_vector<u32> root(total, u32(-1));
		for (u32 i : order)
			root[i] = sets.Find(i);
		std::sort(order.begin(), order.end(),
		          [&](u32 x, u32 y) { return root[x] != root[y] ? root[x] < root[y] : x < y; });
		struct Build
		{
			u32 first, count; // in order
		};
		xr_vector<Build> builds;
		xr_vector<TransferPanel> panels;
		xr_vector<u32> panel_of(total, u32(-1));
		for (u32 first = 0; first < order.size();)
		{
			const Site& head = sites[order[first]];
			s32 col[2];
			column_of(head, col);
			const u32 axis = head.group / 2;
			u32 end = first + 1;
			while (end < order.size() && root[order[end]] == root[order[first]])
				++end;
			TransferPanel panel = {};
			panel.column[0] = col[0];
			panel.column[1] = col[1];
			panel.group = head.group;
			u32 a, b;
			RegionAxes(axis, a, b);
			const float mid[2] = {(float(col[0]) + .5f) * COLUMN, (float(col[1]) + .5f) * COLUMN};
			Fvector normal = {0.f, 0.f, 0.f};
			float nearest = flt_max;
			// The area: per lattice place over the two axes the largest share of its square a member's region covers.
			xr_vector<std::pair<u64, float>> cover;
			for (u32 k = first; k < end; ++k)
			{
				const u32 i = order[k];
				const Site& s = sites[i];
				panel_of[i] = u32(panels.size());
				normal.add(s.n);
				const float dist = _sqr(s.p[a] - mid[0]) + _sqr(s.p[b] - mid[1]);
				if (dist < nearest)
				{
					nearest = dist;
					panel.point.mad(s.p, s.n, SAMPLE_LIFT);
				}
				float lo[2], hi[2];
				region_box(sample[i]->region, c, lo, hi);
				const float share = _max(0.f, _min(hi[0], c * .5f) - _max(lo[0], -c * .5f)) *
					_max(0.f, _min(hi[1], c * .5f) - _max(lo[1], -c * .5f)) / (c * c);
				const u64 place = (u64(u32(s.lattice[a])) << 32) | u32(s.lattice[b]);
				bool found = false;
				for (auto& e : cover)
					if (e.first == place)
					{
						e.second = _max(e.second, share);
						found = true;
					}
				if (!found)
					cover.push_back({place, share});
			}
			normal.normalize_safe();
			panel.normal = normal;
			float area = 0.f;
			for (const auto& e : cover)
				area += e.second * c * c;
			panel.area = _max(area / _max(_abs(normal[axis]), .5f), c * c);
			builds.push_back({first, end - first});
			panels.push_back(panel);
			first = end;
		}
		u32 panel_count = u32(panels.size());
		// A sample without a point takes the panel of a sample of its surface beside it.
		u32 adopted = 0;
		for (u32 pass = 0; pass < 2; ++pass)
		{
			xr_vector<std::pair<u32, u32>> found;
			for (u32 i = 0; i < total; ++i)
			{
				const Site& site = sites[i];
				if (site.state != SITE_BURIED || panel_of[i] != u32(-1))
					continue;
				const Fvector at = lattice_pos(site.lattice);
				u32 best = u32(-1);
				float best_gap = ADOPT_PLANE;
				for (u32 n = 0; n < 7; ++n)
				{
					Ivector3 l = site.lattice;
					if (n)
						l[(n - 1) / 2] += (n - 1) % 2 ? 1 : -1;
					u32 first = 0;
					const u32 count = samples_at(l, first);
					for (u32 k = 0; k < count; ++k)
					{
						const u32 j = first + k;
						const Site& other = sites[j];
						if (j == i || panel_of[j] == u32(-1) || other.group != site.group ||
							other.n.dotproduct(site.n) < ADOPT_COS)
							continue;
						// The other's plane at this sample's lattice point against this one's.
						const Fvector there = lattice_pos(other.lattice);
						Fvector between;
						between.sub(there, at);
						const float gap = _abs(other.offset + other.n.dotproduct(between) - site.offset);
						if (gap < best_gap)
						{
							best_gap = gap;
							best = panel_of[j];
						}
					}
				}
				if (best != u32(-1))
					found.push_back({i, best});
			}
			for (const auto& f : found)
				panel_of[f.first] = f.second;
			adopted += u32(found.size());
		}

		// Nodes: a panel's column corners; panels joined across columns share the corners they have in common.
		u32 node_count = 0, private_nodes = 0, lone_panels = 0;
		{
			Sets slots;
			slots.parent.resize(size_t(panel_count) * 4);
			for (u32 i = 0; i < panel_count * 4; ++i)
				slots.parent[i] = i;
			for (u32 t = 0; t < threads; ++t)
			{
				for (const auto& e : crossings[t])
				{
					const u32 pa = panel_of[e.first], pb = panel_of[e.second];
					const TransferPanel& A = panels[pa];
					const TransferPanel& B = panels[pb];
					for (u32 k = 0; k < 4; ++k)
						for (u32 m = 0; m < 4; ++m)
							if (A.column[0] + s32(k & 1) == B.column[0] + s32(m & 1) &&
								A.column[1] + s32(k >> 1) == B.column[1] + s32(m >> 1))
								slots.Join(pa * 4 + k, pb * 4 + m);
				}
				crossings[t].clear();
				crossings[t].shrink_to_fit();
			}
			// A panel that shares no corner has one node for the four: its light is taken as even.
			{
				xr_vector<u32> size(size_t(panel_count) * 4, 0);
				for (u32 i = 0; i < panel_count * 4; ++i)
					++size[slots.Find(i)];
				for (u32 pi = 0; pi < panel_count; ++pi)
				{
					bool alone = true;
					for (u32 k = 0; k < 4; ++k)
						alone = alone && size[slots.Find(pi * 4 + k)] == 1;
					if (alone)
					{
						for (u32 k = 1; k < 4; ++k)
							slots.Join(pi * 4, pi * 4 + k);
						++lone_panels;
					}
				}
			}
			xr_vector<u32> node_of(size_t(panel_count) * 4, u32(-1)), members;
			for (u32 i = 0; i < panel_count * 4; ++i)
			{
				const u32 r = slots.Find(i);
				if (node_of[r] == u32(-1))
				{
					node_of[r] = node_count++;
					members.push_back(0);
				}
				panels[i / 4].node[i % 4] = node_of[r];
				++members[node_of[r]];
			}
			for (u32 n : members)
				private_nodes += n == 1 ? 1 : 0;
			private_nodes += lone_panels;
		}
		// The samples a node's rays leave from: those of its panels nearest its corner.
		struct Origins
		{
			u32 sample[NODE_ORIGINS];
			float dist[NODE_ORIGINS];
			u32 count = 0;
		};
		xr_vector<Origins> origins(node_count);
		for (u32 pi = 0; pi < panel_count; ++pi)
		{
			const Build& build = builds[pi];
			const TransferPanel& panel = panels[pi];
			u32 a, b;
			RegionAxes(panel.group / 2, a, b);
			// A lone panel's one node: the samples nearest its column's middle.
			const bool lone = panel.node[0] == panel.node[1] && panel.node[0] == panel.node[2] &&
				panel.node[0] == panel.node[3];
			for (u32 k = 0; k < (lone ? 1u : 4u); ++k)
			{
				Origins& o = origins[panel.node[k]];
				const float at[2] = {(float(panel.column[0]) + (lone ? .5f : float(k & 1))) * COLUMN,
				                     (float(panel.column[1]) + (lone ? .5f : float(k >> 1))) * COLUMN};
				for (u32 m = build.first; m < build.first + build.count; ++m)
				{
					const Site& s = sites[order[m]];
					const float dist = _sqr(s.p[a] - at[0]) + _sqr(s.p[b] - at[1]);
					u32 slot = o.count;
					if (o.count == NODE_ORIGINS)
					{
						slot = 0;
						for (u32 j = 1; j < NODE_ORIGINS; ++j)
							if (o.dist[j] > o.dist[slot])
								slot = j;
						if (o.dist[slot] <= dist)
							continue;
					}
					else
						++o.count;
					o.sample[slot] = order[m];
					o.dist[slot] = dist;
				}
			}
		}
		const u32 ms_panels_started = timer.GetElapsed_ms();
		// Outdoor surfaces: an entry of the scene's colour grid (a cell and a normal axis) is split into the pieces of
		// surface that points spread over its triangles join into; a piece is a panel and its one node, in the entries'
		// order, after the lattice's.
		const ColourGrid& grid = d->colour;
		const u32 outdoor_panels = panel_count, outdoor_nodes = node_count;
		const u32 entry_count = grid.cell > 0.f ? u32(grid.entries.size()) : 0;
		std::unordered_map<u64, u32> block_at;
		xr_vector<u32> block_first;
		auto cell_of = [&](const Fvector& q)
		{
			Ivector3 cell;
			cell.set(iFloor(q.x / grid.cell), iFloor(q.y / grid.cell), iFloor(q.z / grid.cell));
			return cell;
		};
		// The entry of a cell and axis; u32(-1) for none.
		auto entry_of = [&](const Ivector3& cell, u32 axis)
		{
			const int D = int(COLOUR_BLOCK_DIM);
			const Ivector3 b = {FloorDiv(cell.x, D), FloorDiv(cell.y, D), FloorDiv(cell.z, D)};
			const auto it = block_at.find(brick_key(b));
			if (it == block_at.end())
				return u32(-1);
			const u64 mask = grid.blocks[it->second].mask[axis];
			const u32 bit = u32(cell.x - b.x * D) + u32(cell.y - b.y * D) * u32(D) + u32(cell.z - b.z * D) * u32(D * D);
			if (!((mask >> bit) & 1))
				return u32(-1);
			return block_first[size_t(it->second) * COLOUR_AXES + axis] + BitCount(mask & ((u64(1) << bit) - 1));
		};
		// The entry a surface point of the axis belongs to: its cell's, else that of a cell across a face it lies on.
		auto entry_near = [&](const Fvector& q, u32 axis)
		{
			const Ivector3 own = cell_of(q);
			u32 e = entry_of(own, axis);
			for (u32 j = 0; j < 3 && e == u32(-1); ++j)
			{
				const int at = j == 0 ? own.x : j == 1 ? own.y : own.z;
				const float along = q[j] - float(at) * grid.cell;
				const int step = along < PIECE_BORDER ? -1 : along > grid.cell - PIECE_BORDER ? 1 : 0;
				if (!step)
					continue;
				Ivector3 there = own;
				(j == 0 ? there.x : j == 1 ? there.y : there.z) += step;
				e = entry_of(there, axis);
			}
			return e;
		};
		xr_vector<u32> entry_first; // per entry and one more: its pieces
		xr_vector<TransferPiece> pieces;
		u32 bare_entries = 0, split_entries = 0, pieces_left = 0;
		if (entry_count)
		{
			SetStage("transfer outdoors");
			block_first.resize(grid.blocks.size() * COLOUR_AXES);
			xr_vector<Ivector3> entry_cell(entry_count);
			xr_vector<u8> entry_axis(entry_count);
			u32 next = 0;
			for (u32 i = 0; i < grid.blocks.size(); ++i)
			{
				const ColourBlock& block = grid.blocks[i];
				block_at[brick_key(block.coord)] = i;
				const int D = int(COLOUR_BLOCK_DIM);
				for (u32 a = 0; a < COLOUR_AXES; ++a)
				{
					block_first[size_t(i) * COLOUR_AXES + a] = next;
					for (u32 bit = 0; bit < 64; ++bit)
					{
						if (!((block.mask[a] >> bit) & 1))
							continue;
						entry_cell[next].set(block.coord.x * D + int(bit % 4), block.coord.y * D + int(bit / 4 % 4),
						                     block.coord.z * D + int(bit / 16));
						entry_axis[next++] = u8(a);
					}
				}
			}
			// Points spread evenly over the outdoor triangles, by entry: a triangle's first at its middle, and no
			// further apart along a thin one than over a wide one.
			struct Spot
			{
				Fvector p;
				u32 tri;
				float share; // square metres it stands for
				u32 key;
			};
			xr_vector<u32> spot_first(size_t(entry_count) + 1, 0);
			xr_vector<Spot> spots;
			const u32 tri_count = u32(m_index.size() / 3);
			for (u32 pass = 0; pass < 2; ++pass)
			{
				xr_vector<u32> at;
				if (pass)
				{
					for (u32 e = 0; e < entry_count; ++e)
						spot_first[e + 1] += spot_first[e];
					spots.resize(spot_first[entry_count]);
					at.assign(spot_first.begin(), spot_first.end() - 1);
				}
				for (u32 tri = 0; tri < tri_count; ++tri)
				{
					if (m_indoor[tri] || Leaf(tri))
						continue;
					const Fvector& v0 = m_verts[m_index[tri * 3]];
					Fvector e1, e2, cross;
					e1.sub(m_verts[m_index[tri * 3 + 1]], v0);
					e2.sub(m_verts[m_index[tri * 3 + 2]], v0);
					const float area = .5f * cross.crossproduct(e1, e2).magnitude();
					if (!(area > 0.f))
						continue;
					const float longest = _sqrt(_max(_max(e1.square_magnitude(), e2.square_magnitude()),
					                                 Fvector().sub(e2, e1).square_magnitude()));
					const float wanted = _max(area / (OUTDOOR_STEP * OUTDOOR_STEP), longest / OUTDOOR_STEP);
					const u32 count = u32(clampr(wanted, 0.f, 1048575.f)) + 1;
					const float share = area / float(count);
					const u32 axis = ColourAxis(m_normal[tri]);
					for (u32 k = 0; k < count; ++k)
					{
						double u = 1. / 3. + double(k) * .7548776662466927, v = 1. / 3. + double(k) * .5698402909980532;
						u -= floor(u);
						v -= floor(v);
						if (u + v > 1.)
						{
							u = 1. - u;
							v = 1. - v;
						}
						Fvector p;
						p.mad(v0, e1, float(u)).mad(e2, float(v));
						const u32 e = entry_near(p, axis);
						if (e == u32(-1))
							continue;
						if (!pass)
							++spot_first[e + 1];
						else
							spots[at[e]++] = {p, tri, share, hash_u32(tri * 0x9E3779B9u + k * 0x85EBCA6Bu)};
					}
				}
			}
			// A point with something's back within PROBE_RANGE of it lies inside other geometry: it makes no piece.
			xr_vector<u8> spot_open(spots.size(), 1);
			ParallelFor(u32(spots.size()), [&](u32 i, u32 thread)
			{
				const Fvector& n = m_normal[spots[i].tri];
				Fvector t, bt, from;
				make_frame(n, 0, t, bt);
				Fvector probes[5];
				probes[0] = n;
				probes[1].mad(t, n, .25f).normalize();
				probes[2].invert(t).mad(n, .25f).normalize();
				probes[3].mad(bt, n, .25f).normalize();
				probes[4].invert(bt).mad(n, .25f).normalize();
				from.mad(spots[i].p, n, SAMPLE_LIFT);
				for (u32 r = 0; r < 5 && spot_open[i]; ++r)
				{
					Hit h;
					if (Trace(from, probes[r], stats[thread], h, PROBE_RANGE) && back_face(h.tri, probes[r]))
						spot_open[i] = 0;
				}
			});
			if (Cancelled())
				return false;
			xr_vector<u64> join_rays(threads, 0);
			auto joined = [&](const Spot& A, const Spot& B, u32 thread)
			{
				const Fvector& na = m_normal[A.tri];
				const Fvector& nb = m_normal[B.tri];
				if (na.dotproduct(nb) < NEIGHBOUR_COS)
					return false;
				Fvector between;
				between.sub(B.p, A.p);
				if (_abs(na.dotproduct(between)) > SURFACE_GAP || _abs(nb.dotproduct(between)) > SURFACE_GAP)
					return false;
				Fvector from, to, dir;
				from.mad(A.p, na, SAMPLE_LIFT);
				to.mad(B.p, nb, SAMPLE_LIFT);
				dir.sub(to, from);
				const float dist = dir.magnitude();
				if (dist <= 1e-4f)
					return true;
				dir.div(dist);
				++join_rays[thread];
				Hit h;
				return !Trace(from, dir, stats[thread], h, dist);
			};
			// An entry's pieces: its joined points, the largest PIECE_MOST by area.
			struct Made
			{
				TransferPiece piece;
				float area;
				Fvector normal, albedo;
				u32 count;
				u32 origin[NODE_ORIGINS]; // of spots, chosen by area
			};
			struct Work
			{
				xr_vector<u32> parent, group;
				xr_vector<std::pair<float, u32>> order; // area, root
				xr_vector<u32> near_here, near_there;
				u32 left = 0, split = 0, buried = 0, hidden = 0;
				double area = 0., area_left = 0.;
			};
			xr_vector<xr_vector<Made>> made(entry_count);
			xr_vector<u8> spot_piece(spots.size(), u8(PIECE_NONE));
			xr_vector<Work> work(threads);
			const float cell = grid.cell;
			ParallelFor(entry_count, [&](u32 e, u32 thread)
			{
				const u32 first = spot_first[e], n = spot_first[e + 1] - first;
				if (!n)
					return;
				Work& w = work[thread];
				xr_vector<u32>& parent = w.parent;
				parent.resize(n);
				for (u32 i = 0; i < n; ++i)
					parent[i] = i;
				auto find = [&](u32 i)
				{
					while (parent[i] != i)
					{
						parent[i] = parent[parent[i]];
						i = parent[i];
					}
					return i;
				};
				for (u32 i = 0; i < n; ++i)
					for (u32 j = i + 1; j < n && spot_open[first + i]; ++j)
					{
						const Spot& A = spots[first + i];
						const Spot& B = spots[first + j];
						if (!spot_open[first + j] || A.p.distance_to_sqr(B.p) > PIECE_JOIN * PIECE_JOIN)
							continue;
						const u32 ra = find(i), rb = find(j);
						if (ra != rb && joined(A, B, thread))
							parent[_max(ra, rb)] = _min(ra, rb);
					}
				w.group.assign(n, PIECE_NONE);
				w.order.clear();
				for (u32 i = 0; i < n; ++i)
				{
					if (!spot_open[first + i])
					{
						++w.buried;
						continue;
					}
					const u32 r = find(i);
					if (r == i)
					{
						w.group[i] = u32(w.order.size()) | 0x80000000u;
						w.order.push_back({0.f, i});
					}
					w.order[w.group[r] & 0x7FFFFFFFu].first += spots[first + i].share;
				}
				typedef std::pair<float, u32> Group;
				std::sort(w.order.begin(), w.order.end(), [](const Group& x, const Group& y)
				{
					return x.first != y.first ? x.first > y.first : x.second < y.second;
				});
				const u32 kept = _min(u32(w.order.size()), PIECE_MOST);
				if (!kept)
					++w.hidden;
				for (u32 k = 0; k < w.order.size(); ++k)
				{
					w.group[w.order[k].second] = k < kept ? k : PIECE_NONE;
					w.area += w.order[k].first;
					if (k >= kept)
					{
						++w.left;
						w.area_left += w.order[k].first;
					}
				}
				if (kept > 1)
					++w.split;
				const u32 axis = entry_axis[e];
				u32 ma, mb;
				RegionAxes(axis / 2, ma, mb);
				const Fvector low = {float(entry_cell[e].x) * cell, float(entry_cell[e].y) * cell,
				                     float(entry_cell[e].z) * cell};
				xr_vector<Made>& out = made[e];
				out.resize(kept);
				for (Made& m : out)
				{
					m.area = 0.f;
					m.normal.set(0.f, 0.f, 0.f);
					m.albedo.set(0.f, 0.f, 0.f);
					m.count = 0;
				}
				for (u32 i = 0; i < n; ++i)
				{
					const u32 k = w.group[find(i)];
					spot_piece[first + i] = u8(k);
					if (k == PIECE_NONE)
						continue;
					const Spot& S = spots[first + i];
					Made& m = out[k];
					m.area += S.share;
					m.normal.mad(m_normal[S.tri], S.share);
					m.albedo.mad(m_tri_chroma[S.tri], S.share * m_tri_albedo[S.tri]);
				}
				for (u32 k = 0; k < kept; ++k)
				{
					Made& m = out[k];
					TransferPiece& piece = m.piece;
					if (m.normal.magnitude() > 1e-6f)
						m.normal.normalize();
					else
					{
						m.normal.set(0.f, 0.f, 0.f);
						m.normal[axis / 2] = axis & 1 ? -1.f : 1.f;
					}
					piece.packed = PackNormal(m.normal);
					const Fvector kept = UnpackNormal(piece.packed);
					piece.mask = 0;
					double mean = 0.;
					float least = flt_max, most = -flt_max;
					float score[NODE_ORIGINS];
					for (u32 i = 0; i < n; ++i)
					{
						if (spot_piece[first + i] != k)
							continue;
						const Spot& S = spots[first + i];
						Fvector local;
						local.sub(S.p, low);
						const float along = kept.dotproduct(local);
						mean += double(along) * S.share;
						least = _min(least, along);
						most = _max(most, along);
						const int side = int(PIECE_MASK);
						const int x = clampr(iFloor(local[ma] / cell * float(side)), 0, side - 1);
						const int y = clampr(iFloor(local[mb] / cell * float(side)), 0, side - 1);
						piece.mask |= u64(1) << (x + y * side);
						// The origins: each point's chance its share of the area.
						const float chance = -logf((float(S.key) + .5f) / 4294967296.f) / _max(S.share, 1e-9f);
						u32 slot = m.count;
						if (m.count == NODE_ORIGINS)
						{
							slot = 0;
							for (u32 j = 1; j < NODE_ORIGINS; ++j)
								if (score[j] > score[slot])
									slot = j;
							if (score[slot] <= chance)
								continue;
						}
						else
							++m.count;
						m.origin[slot] = first + i;
						score[slot] = chance;
					}
					piece.offset = float(mean / m.area);
					piece.lo = -_min(ceilf((piece.offset - least + PIECE_PAD) * 1000.f), 65535.f) * .001f;
					piece.hi = _min(ceilf((most - piece.offset + PIECE_PAD) * 1000.f), 65535.f) * .001f;
					for (u32 j = 0; j < PIECE_LINKS; ++j)
						piece.link[j] = u8(PIECE_NONE);
				}
				// A triangle marks every square it reaches into, for the piece of its nearest point.
				const int M = int(PIECE_MASK);
				const float square = cell / float(M);
				for (u32 i = 0; i < n;)
				{
					const u32 tri = spots[first + i].tri;
					u32 end = i + 1;
					while (end < n && spots[first + end].tri == tri)
						++end;
					float v[3][2];
					for (u32 c = 0; c < 3; ++c)
					{
						const Fvector& p = m_verts[m_index[tri * 3 + c]];
						v[c][0] = (p[ma] - low[ma]) / square;
						v[c][1] = (p[mb] - low[mb]) / square;
					}
					const int x0 = _max(iFloor(_min(_min(v[0][0], v[1][0]), v[2][0])), 0);
					const int x1 = _min(iFloor(_max(_max(v[0][0], v[1][0]), v[2][0])), M - 1);
					const int y0 = _max(iFloor(_min(_min(v[0][1], v[1][1]), v[2][1])), 0);
					const int y1 = _min(iFloor(_max(_max(v[0][1], v[1][1]), v[2][1])), M - 1);
					for (int y = y0; y <= y1; ++y)
						for (int x = x0; x <= x1; ++x)
						{
							// Apart when the square lies beyond one of the triangle's edges.
							const float cx = float(x) + .5f, cy = float(y) + .5f;
							bool apart = false;
							for (u32 c = 0; c < 3 && !apart; ++c)
							{
								const float* a = v[c];
								const float* b = v[(c + 1) % 3];
								const float* o = v[(c + 2) % 3];
								float nx = a[1] - b[1], ny = b[0] - a[0];
								if (nx * (o[0] - a[0]) + ny * (o[1] - a[1]) < 0.f)
								{
									nx = -nx;
									ny = -ny;
								}
								apart = nx * (cx - a[0]) + ny * (cy - a[1]) + .5f * (_abs(nx) + _abs(ny)) < 0.f;
							}
							if (apart)
								continue;
							u32 nearest = i;
							float least = flt_max;
							for (u32 k = i; k < end; ++k)
							{
								if (spot_piece[first + k] == PIECE_NONE)
									continue;
								const Fvector& q = spots[first + k].p;
								const float dist =
									_sqr((q[ma] - low[ma]) / square - cx) + _sqr((q[mb] - low[mb]) / square - cy);
								if (dist < least)
								{
									least = dist;
									nearest = k;
								}
							}
							if (spot_piece[first + nearest] != PIECE_NONE)
								out[spot_piece[first + nearest]].piece.mask |= u64(1) << (x + y * M);
						}
					i = end;
				}
			});
			if (Cancelled())
				return false;
			const u32 ms_pieces = timer.GetElapsed_ms();
			entry_first.resize(size_t(entry_count) + 1);
			xr_vector<u32> piece_entry;
			for (u32 e = 0; e < entry_count; ++e)
			{
				entry_first[e] = u32(pieces.size());
				if (made[e].empty())
					++bare_entries;
				for (const Made& m : made[e])
				{
					pieces.push_back(m.piece);
					piece_entry.push_back(e);
				}
			}
			const u32 piece_count = u32(pieces.size());
			entry_first[entry_count] = piece_count;
			panels.reserve(size_t(panel_count) + piece_count);
			origins.resize(size_t(node_count) + piece_count);
			for (u32 e = 0, at = 0; e < entry_count; ++e)
				for (const Made& m : made[e])
				{
					TransferPanel panel = {};
					for (u32 k = 0; k < 4; ++k)
						panel.node[k] = outdoor_nodes + at;
					panel.group = entry_axis[e];
					panel.normal = m.normal;
					panel.area = _max(m.area, OUTDOOR_MIN_AREA);
					panel.albedo = PackAlbedo(Fvector().div(m.albedo, m.area));
					Origins& o = origins[outdoor_nodes + at];
					for (u32 k = 0; k < m.count; ++k)
					{
						const Spot& S = spots[m.origin[k]];
						Site site = {};
						site.p = S.p;
						site.n = m_normal[S.tri];
						site.state = SITE_OPEN;
						o.sample[k] = u32(sites.size());
						o.dist[k] = 0.f;
						sites.push_back(site);
						if (!k)
							panel.point.mad(S.p, site.n, SAMPLE_LIFT);
					}
					o.count = m.count;
					panels.push_back(panel);
					++at;
				}
			made.clear();
			made.shrink_to_fit();

			// A piece's links: across each border of its cell the piece of the same axis most of its points join.
			struct Edge
			{
				u32 piece;
				u8 slot, to, count;
			};
			xr_vector<xr_vector<Edge>> edges_found(threads);
			ParallelFor(entry_count, [&](u32 e, u32 thread)
			{
				if (entry_first[e] == entry_first[e + 1])
					return;
				Work& w = work[thread];
				const u32 axis = entry_axis[e];
				const Ivector3& here = entry_cell[e];
				const float low[3] = {float(here.x) * cell, float(here.y) * cell, float(here.z) * cell};
				for (u32 o = 14; o < 27; ++o)
				{
					const int step[3] = {int(o % 3) - 1, int(o / 3 % 3) - 1, int(o / 9) - 1};
					Ivector3 there;
					there.set(here.x + step[0], here.y + step[1], here.z + step[2]);
					const u32 other = entry_of(there, axis);
					if (other == u32(-1) || entry_first[other] == entry_first[other + 1])
						continue;
					// The points of both within reach of the border.
					auto near_border = [&](u32 entry, xr_vector<u32>& list, float sign)
					{
						list.clear();
						for (u32 i = spot_first[entry]; i < spot_first[entry + 1]; ++i)
						{
							if (spot_piece[i] == PIECE_NONE)
								continue;
							bool near_it = true;
							for (u32 k = 0; k < 3 && near_it; ++k)
								if (step[k])
								{
									const float border = low[k] + (step[k] > 0 ? cell : 0.f);
									near_it = (spots[i].p[k] - border) * float(step[k]) * sign >= -PIECE_JOIN;
								}
							if (near_it)
								list.push_back(i);
						}
					};
					near_border(e, w.near_here, 1.f);
					near_border(other, w.near_there, -1.f);
					u8 count[PIECE_MOST][PIECE_MOST] = {};
					for (u32 i : w.near_here)
						for (u32 j : w.near_there)
						{
							u8& n = count[spot_piece[i]][spot_piece[j]];
							if (n < PIECE_EDGES && spots[i].p.distance_to_sqr(spots[j].p) <= PIECE_JOIN * PIECE_JOIN &&
								joined(spots[i], spots[j], thread))
								++n;
						}
					for (u32 a = 0; a < PIECE_MOST; ++a)
						for (u32 b = 0; b < PIECE_MOST; ++b)
							if (count[a][b])
							{
								edges_found[thread].push_back({entry_first[e] + a,
								                               u8(PieceSlot(step[0], step[1], step[2])), u8(b),
								                               count[a][b]});
								edges_found[thread].push_back({entry_first[other] + b,
								                               u8(PieceSlot(-step[0], -step[1], -step[2])), u8(a),
								                               count[a][b]});
							}
				}
			});
			if (Cancelled())
				return false;
			u64 edge_links = 0;
			{
				xr_vector<u8> most(size_t(piece_count) * PIECE_LINKS, 0);
				for (const xr_vector<Edge>& list : edges_found)
					for (const Edge& edge : list)
					{
						u8& best = most[size_t(edge.piece) * PIECE_LINKS + edge.slot];
						u8& link = pieces[edge.piece].link[edge.slot];
						if (edge.count > best || (edge.count == best && edge.to < link))
						{
							if (!best)
								++edge_links;
							best = edge.count;
							link = edge.to;
						}
					}
			}
			// The piece a link leads to; u32(-1) for none.
			auto linked = [&](u32 piece, const int step[3])
			{
				const u8 to = pieces[piece].link[PieceSlot(step[0], step[1], step[2])];
				if (to == PIECE_NONE)
					return u32(-1);
				const u32 e = piece_entry[piece];
				Ivector3 there;
				there.set(entry_cell[e].x + step[0], entry_cell[e].y + step[1], entry_cell[e].z + step[2]);
				const u32 other = entry_of(there, entry_axis[e]);
				return other == u32(-1) ? u32(-1) : entry_first[other] + to;
			};
			// A cell across an edge or a corner without a joined point pair: by the cells between.
			xr_vector<u32> hops(threads, 0);
			for (u32 parts = 2; parts <= 3; ++parts)
			{
				xr_vector<u8> found(size_t(piece_count) * PIECE_LINKS, u8(PIECE_NONE));
				ParallelFor(piece_count, [&](u32 piece, u32 thread)
				{
					for (u32 o = 0; o < 27; ++o)
					{
						const int step[3] = {int(o % 3) - 1, int(o / 3 % 3) - 1, int(o / 9) - 1};
						if (u32(_abs(step[0]) + _abs(step[1]) + _abs(step[2])) != parts)
							continue;
						const u32 slot = PieceSlot(step[0], step[1], step[2]);
						if (pieces[piece].link[slot] != PIECE_NONE)
							continue;
						u32 end = u32(-1);
						for (u32 k = 0; k < 3 && end == u32(-1); ++k)
						{
							if (!step[k])
								continue;
							int one[3] = {0, 0, 0}, rest[3] = {step[0], step[1], step[2]};
							one[k] = step[k];
							rest[k] = 0;
							const u32 by_one = linked(piece, one);
							if (by_one != u32(-1))
								end = linked(by_one, rest);
							if (end == u32(-1))
							{
								const u32 by_rest = linked(piece, rest);
								if (by_rest != u32(-1))
									end = linked(by_rest, one);
							}
						}
						if (end == u32(-1))
							continue;
						found[size_t(piece) * PIECE_LINKS + slot] = u8(end - entry_first[piece_entry[end]]);
						++hops[thread];
					}
				});
				for (u32 piece = 0; piece < piece_count; ++piece)
					for (u32 slot = 0; slot < PIECE_LINKS; ++slot)
						if (found[size_t(piece) * PIECE_LINKS + slot] != PIECE_NONE)
							pieces[piece].link[slot] = found[size_t(piece) * PIECE_LINKS + slot];
			}
			u64 lines = 0;
			u32 hop_links = 0, buried_spots = 0, hidden_entries = 0;
			double area = 0., area_left = 0.;
			for (u32 t = 0; t < threads; ++t)
			{
				lines += join_rays[t];
				hop_links += hops[t];
				pieces_left += work[t].left;
				buried_spots += work[t].buried;
				hidden_entries += work[t].hidden;
				split_entries += work[t].split;
				area += work[t].area;
				area_left += work[t].area_left;
			}
			panel_count += piece_count;
			node_count += piece_count;
			Msg("* SGI: transfer bake: %u outdoor panels, the pieces of %u colour grid entries (%u with several, %u "
			    "without a triangle point, %u with every point inside other geometry), from %u points on %u "
			    "triangles (%u more inside other geometry); %u more pieces left out, beyond %u an entry, %.2f%% of "
			    "the area",
			    piece_count, entry_count, split_entries, bare_entries - hidden_entries, hidden_entries,
			    u32(spots.size()) - buried_spots, tri_count, buried_spots, pieces_left, PIECE_MOST,
			    area > 0. ? 100. * area_left / area : 0.);
			Msg("*   %llu lines tested between points; %llu links to the pieces of neighbour cells by joined points, "
			    "%u more by the cells between; pieces %u ms, links %u ms",
			    lines, edge_links, hop_links, ms_pieces - ms_panels_started, timer.GetElapsed_ms() - ms_pieces);
		}
		if (!panel_count)
		{
			Msg("! SGI: transfer bake: no indoor sample in the open and no colour grid entry");
			return false;
		}
		const u32 ms_panels = timer.GetElapsed_ms();
		if (Cancelled())
			return false;

		// The panel of the sample a hit at q on a surface of normal n lies on, else on an outdoor surface that of the
		// nearest piece of its colour grid entry; u32(-1) for none, lost then 1 where the cell has no entry of the
		// axis, 2 where none of the entry's pieces is near.
		auto panel_at = [&](const Fvector& q, const Fvector& n, bool outdoor, u32& lost)
		{
			lost = 0;
			const Ivector3 base = {iFloor(q.x / c), iFloor(q.y / c), iFloor(q.z / c)};
			u32 best = u32(-1);
			float best_weight = 0.f;
			for (u32 corner = 0; corner < 8; ++corner)
			{
				const Ivector3 l = {base.x + int(corner & 1), base.y + int((corner >> 1) & 1),
				                    base.z + int(corner >> 2)};
				const Fvector at = lattice_pos(l);
				const float weight =
					(1.f - _abs(q.x - at.x) / c) * (1.f - _abs(q.y - at.y) / c) * (1.f - _abs(q.z - at.z) / c);
				if (weight <= best_weight)
					continue;
				u32 first = 0;
				const u32 count = samples_at(l, first);
				Fvector rel;
				rel.sub(q, at);
				for (u32 k = 0; k < count; ++k)
				{
					const u32 i = first + k;
					if (panel_of[i] == u32(-1))
						continue;
					const Site& s = sites[i];
					if (s.n.dotproduct(n) < HIT_COS)
						continue;
					const u32 plane = sample[i]->plane;
					const float dist = s.n.dotproduct(rel) - s.offset;
					if (dist < -float((plane >> 16) & 0xFF) * .001f - HIT_SLAB ||
						dist > float(plane >> 24) * .001f + HIT_SLAB)
						continue;
					if (!InRegion(sample[i]->region, s.group / 2, rel, c, HIT_REGION))
						continue;
					best = panel_of[i];
					best_weight = weight;
					break;
				}
			}
			if (best == u32(-1) && outdoor && entry_count)
			{
				const u32 axis = ColourAxis(n);
				const u32 piece =
					PieceNear(pieces.data(), entry_first.data(), entry_of, q, axis, grid.cell, PIECE_HIT);
				if (piece != u32(-1))
					best = outdoor_panels + piece;
				else
					lost = entry_of(cell_of(q), axis) == u32(-1) ? 1 : 2;
			}
			return best;
		};

		// The rays.
		const u32 strata = _max(4u, u32(_sqrt(float(_max(m_inputs.transfer_rays, 16u))) + .5f));
		const u32 rays = strata * strata;
		const u32 keep = _max(1u, m_inputs.transfer_links);
		const u32 bounces = _max(1u, m_inputs.transfer_bounces);
		struct NodeLink
		{
			u32 panel;
			float weight;
		};
		// A row cut to limit links with its sum kept. The links no weaker than the share of the others a kept link
		// stands for stay as they are; of the others, along the panels' order, the one at each such share stays and
		// stands for it.
		auto thin = [](xr_vector<NodeLink>& row, u32 limit, xr_vector<NodeLink>& weak)
		{
			if (row.size() <= limit)
				return 0.f;
			double rest = 0.;
			for (const NodeLink& l : row)
				rest += l.weight;
			const double sum = rest;
			u32 strong = 0;
			float share = 0.f;
			for (bool moved = true; moved;)
			{
				moved = false;
				share = float(rest / double(limit - strong));
				for (u32 k = strong; k < row.size() && strong + 1 < limit; ++k)
					if (row[k].weight >= share)
					{
						rest -= row[k].weight;
						std::swap(row[k], row[strong++]);
						moved = true;
					}
			}
			weak.assign(row.begin() + strong, row.end());
			std::sort(weak.begin(), weak.end(), [](const NodeLink& x, const NodeLink& y) { return x.panel < y.panel; });
			row.resize(strong);
			double passed = 0., next = share * .5;
			for (const NodeLink& l : weak)
			{
				passed += l.weight;
				if (passed > next && row.size() < limit)
				{
					row.push_back({l.panel, share});
					next += share;
				}
			}
			return float(rest / sum);
		};
		struct Scratch
		{
			xr_vector<std::pair<u32, u32>> hits; // origin, panel
			xr_vector<std::pair<u32, u32>> runs; // rays, panel
			xr_vector<NodeLink> weak;
			xr_vector<float> albedo; // per panel: r, g, b sums and the number of hits
			// Escaped, back, a lattice panel, an indoor surface without a panel, another without, an outdoor panel.
			u64 ends[6] = {0, 0, 0, 0, 0, 0};
			u64 lost[3] = {0, 0, 0}; // of the outdoor surfaces without a panel: a leaf, no entry, no piece near
			u64 links_all = 0;
			u32 dark_nodes = 0, origins_left = 0;
		};
		xr_vector<Scratch> scratch(threads);
		for (Scratch& s : scratch)
			s.albedo.assign(size_t(outdoor_panels) * 4, 0.f);
		xr_vector<float> node_seen(node_count, 0.f), node_dropped(node_count, 0.f);
		xr_vector<xr_vector<NodeLink>> first(node_count); // per node: its first bounce's links
		SetStage("transfer rays", node_count);
		ParallelFor(node_count, [&](u32 ni, u32 thread)
		{
			m_progress_done++;
			Scratch& sc = scratch[thread];
			ThreadStats& ts = stats[thread];
			const Origins& o = origins[ni];
			if (!o.count)
			{
				++sc.dark_nodes;
				return;
			}
			sc.hits.clear();
			u32 traced[NODE_ORIGINS] = {}, back[NODE_ORIGINS] = {};
			Fvector from[NODE_ORIGINS], t[NODE_ORIGINS], b[NODE_ORIGINS];
			for (u32 k = 0; k < o.count; ++k)
			{
				const Site& s = sites[o.sample[k]];
				from[k].mad(s.p, s.n, SAMPLE_LIFT);
				make_frame(s.n, hash_u32(ni * 8u + k), t[k], b[k]);
			}
			for (u32 r = 0; r < rays; ++r)
			{
				const u32 k = r % o.count;
				const Site& s = sites[o.sample[k]];
				const u32 h = hash_u32(ni * 0x9E3779B9u + r * 0x85EBCA6Bu);
				const float u = (float(r / strata) + float(h & 0xFFFF) / 65536.f) / float(strata);
				const float phi = (float(r % strata) + float(h >> 16) / 65536.f) / float(strata) * PI_MUL_2;
				const float radius = _sqrt(u);
				Fvector local;
				local.set(radius * _cos(phi), radius * _sin(phi), _sqrt(1.f - u));
				const Fvector dir = frame_dir(t[k], b[k], s.n, local);
				++traced[k];
				Hit hit;
				if (!Trace(from[k], dir, ts, hit, ni >= outdoor_nodes ? OUTDOOR_REACH : m_ray_range))
				{
					++sc.ends[0];
					continue;
				}
				u32 tri = hit.tri;
				if (m_twin[tri] != u32(-1) && m_normal[tri].dotproduct(dir) >= 0.f)
					tri = m_twin[tri];
				Fvector nq = m_normal[tri];
				if (nq.dotproduct(dir) >= 0.f)
				{
					if (m_class[tri] != SHADER_AREF)
					{
						++back[k];
						++sc.ends[1];
						continue;
					}
					nq.invert();
				}
				Fvector q;
				q.mad(from[k], dir, hit.t);
				u32 lost;
				const u32 panel = panel_at(q, nq, !m_indoor[tri], lost);
				if (panel == u32(-1) || (panel >= outdoor_panels && hit.t > OUTDOOR_REACH))
				{
					++sc.ends[m_indoor[tri] ? 3 : 4];
					if (!m_indoor[tri] && panel == u32(-1))
						++sc.lost[Leaf(tri) ? 0 : lost == 1 ? 1 : 2];
					continue;
				}
				sc.hits.push_back({k, panel});
				if (panel >= outdoor_panels)
				{
					++sc.ends[5];
					continue;
				}
				++sc.ends[2];
				const float rho = m_tri_albedo[tri];
				const Fvector& chroma = m_tri_chroma[tri];
				float* sum = &sc.albedo[size_t(panel) * 4];
				sum[0] += rho * chroma.x;
				sum[1] += rho * chroma.y;
				sum[2] += rho * chroma.z;
				sum[3] += 1.f;
			}
			u32 valid = 0;
			bool left[NODE_ORIGINS] = {};
			for (u32 k = 0; k < o.count; ++k)
			{
				left[k] = float(back[k]) > ORIGIN_BACK * float(traced[k]);
				if (left[k])
					++sc.origins_left;
				else
					valid += traced[k];
			}
			if (!valid)
			{
				++sc.dark_nodes;
				return;
			}
			sc.runs.clear();
			std::sort(sc.hits.begin(), sc.hits.end(), [](const std::pair<u32, u32>& x, const std::pair<u32, u32>& y)
			{
				return x.second < y.second;
			});
			u32 seen = 0;
			for (const auto& h : sc.hits)
			{
				if (left[h.first])
					continue;
				++seen;
				if (!sc.runs.empty() && sc.runs.back().second == h.second)
					++sc.runs.back().first;
				else
					sc.runs.push_back({1u, h.second});
			}
			std::sort(sc.runs.begin(), sc.runs.end(), [](const std::pair<u32, u32>& x, const std::pair<u32, u32>& y)
			{
				return x.first != y.first ? x.first > y.first : x.second < y.second;
			});
			sc.links_all += sc.runs.size();
			xr_vector<NodeLink>& row = first[ni];
			row.resize(sc.runs.size());
			for (u32 k = 0; k < sc.runs.size(); ++k)
				row[k] = {sc.runs[k].second, float(sc.runs[k].first) / float(valid)};
			if (ni >= outdoor_nodes)
				thin(row, OUTDOOR_LINKS * 2, sc.weak);
			node_seen[ni] = float(seen) / float(valid);
		});
		if (Cancelled())
			return false;
		const u32 ms_rays = timer.GetElapsed_ms();

		// The lattice panels' albedo: the mean over the rays that ended on them.
		u32 unlit_panels = 0;
		xr_vector<float> rho(panel_count, 0.f);
		for (u32 pi = outdoor_panels; pi < panel_count; ++pi)
			if (panels[pi].albedo)
				rho[pi] = Luminance(UnpackAlbedo(panels[pi].albedo));
		for (u32 pi = 0; pi < outdoor_panels; ++pi)
		{
			float sum[4] = {0.f, 0.f, 0.f, 0.f};
			for (const Scratch& sc : scratch)
				for (u32 k = 0; k < 4; ++k)
					sum[k] += sc.albedo[size_t(pi) * 4 + k];
			if (sum[3] > 0.f)
			{
				const Fvector albedo = {sum[0] / sum[3], sum[1] / sum[3], sum[2] / sum[3]};
				panels[pi].albedo = PackAlbedo(albedo);
				rho[pi] = Luminance(albedo);
			}
			else
				++unlit_panels;
		}

		// Later bounces: a panel gives back its albedo's share of the mean light of its four nodes. Each round adds one
		// bounce to every node's links; a node's row is cut to WORK between rounds.
		SetStage("transfer bounces", u64(node_count) * (bounces - 1));
		const u32 work = _max(keep * 2, 512u);
		xr_vector<xr_vector<NodeLink>> all = first;
		{
			xr_vector<xr_vector<float>> sums(threads);
			xr_vector<xr_vector<u32>> touched(threads);
			xr_vector<xr_vector<NodeLink>> folded(threads), weak(threads);
			for (xr_vector<float>& v : sums)
				v.assign(panel_count, 0.f);
			for (u32 bounce = 1; bounce < bounces && !Cancelled(); ++bounce)
			{
				xr_vector<xr_vector<NodeLink>> next(node_count);
				ParallelFor(node_count, [&](u32 ni, u32 thread)
				{
					m_progress_done++;
					if (first[ni].empty())
						return;
					xr_vector<float>& sum = sums[thread];
					xr_vector<u32>& list = touched[thread];
					list.clear();
					auto add = [&](u32 panel, float weight)
					{
						if (sum[panel] == 0.f)
							list.push_back(panel);
						sum[panel] += weight;
					};
					for (const NodeLink& l : first[ni])
						add(l.panel, l.weight);
					for (const NodeLink& l : first[ni])
					{
						const float back = l.weight * rho[l.panel] * .25f;
						if (back <= 0.f)
							continue;
						for (u32 k = 0; k < 4; ++k)
							for (const NodeLink& e : all[panels[l.panel].node[k]])
								add(e.panel, back * e.weight);
					}
					xr_vector<NodeLink>& row = folded[thread];
					row.resize(list.size());
					for (u32 k = 0; k < list.size(); ++k)
					{
						row[k] = {list[k], sum[list[k]]};
						sum[list[k]] = 0.f;
					}
					thin(row, ni >= outdoor_nodes ? OUTDOOR_LINKS * 2 : work, weak[thread]);
					next[ni].assign(row.begin(), row.end());
				});
				all.swap(next);
			}
		}
		if (Cancelled())
			return false;
		// A node's row is cut to the links it keeps, those the weight byte can hold.
		xr_vector<float> node_all(node_count, 0.f);
		u64 links_bounced = 0, outdoor_links = 0;
		{
			xr_vector<NodeLink> weak;
			for (u32 ni = 0; ni < node_count; ++ni)
			{
				xr_vector<NodeLink>& row = all[ni];
				links_bounced += row.size();
				for (const NodeLink& l : row)
					node_all[ni] += l.weight;
				node_dropped[ni] = thin(row, ni >= outdoor_nodes ? _min(keep, OUTDOOR_LINKS) : keep, weak);
				row.erase(std::remove_if(row.begin(), row.end(),
				                         [](const NodeLink& l) { return l.weight < TransferWeight(255); }),
				          row.end());
				if (ni >= outdoor_nodes)
					outdoor_links += row.size();
			}
		}
		const u32 ms_bounces = timer.GetElapsed_ms();

		// The file's lists.
		Transfer& out = m_result.data.transfer;
		out.Clear();
		out.column = COLUMN;
		out.nodes = node_count;
		out.samples = total;
		out.outdoor_panels = outdoor_panels;
		out.outdoor_nodes = outdoor_nodes;
		out.outdoor_count = u32(pieces.size());
		out.outdoor_entries = entry_count;
		out.entry_first = std::move(entry_first);
		out.pieces = std::move(pieces);
		u64 ends[6] = {0, 0, 0, 0, 0, 0}, lost[3] = {0, 0, 0}, links_all = 0;
		u32 dark_nodes = 0, origins_left = 0;
		xr_vector<u32> per_panel(panel_count + 1, 0);
		for (const Scratch& sc : scratch)
		{
			for (u32 k = 0; k < 6; ++k)
				ends[k] += sc.ends[k];
			for (u32 k = 0; k < 3; ++k)
				lost[k] += sc.lost[k];
			links_all += sc.links_all;
			dark_nodes += sc.dark_nodes;
			origins_left += sc.origins_left;
		}
		for (const xr_vector<NodeLink>& row : all)
			for (const NodeLink& l : row)
				++per_panel[l.panel + 1];
		for (u32 pi = 0; pi < panel_count; ++pi)
			per_panel[pi + 1] += per_panel[pi];
		{
			// Per panel its links by rising node: node | weight byte << 24.
			xr_vector<u32> listed(per_panel[panel_count]);
			xr_vector<u32> next(panel_count);
			std::copy(per_panel.begin(), per_panel.end() - 1, next.begin());
			for (u32 ni = 0; ni < node_count; ++ni)
				for (const NodeLink& l : all[ni])
				{
					const int byte = clampr(iFloor(-16.f * log2f(_max(l.weight, 1e-9f)) + .5f), 0, 255);
					listed[next[l.panel]++] = ni | (u32(byte) << 24);
				}
			out.link_count = u32(listed.size());
			out.link_first.resize(panel_count + 1);
			for (u32 pi = 0; pi < panel_count; ++pi)
			{
				if (out.links.size() > size_t(u32(-1)) - 5 * size_t(per_panel[pi + 1] - per_panel[pi]))
				{
					Msg("! SGI: the light transfer's links take more than 4 GB");
					return false;
				}
				out.link_first[pi] = u32(out.links.size());
				std::sort(listed.begin() + per_panel[pi], listed.begin() + per_panel[pi + 1],
				          [](u32 x, u32 y) { return (x & 0xFFFFFF) < (y & 0xFFFFFF); });
				u32 from = 0;
				for (u32 k = per_panel[pi]; k < per_panel[pi + 1]; ++k)
				{
					AddTransferLink(out.links, from, listed[k] & 0xFFFFFF, u8(listed[k] >> 24));
					from = listed[k] & 0xFFFFFF;
				}
			}
			out.link_first[panel_count] = u32(out.links.size());
		}
		out.sample_panel.assign(total, TRANSFER_NONE);
		out.brick_first.resize(brick_count + 1);
		u32 crowded = 0;
		for (u32 b = 0; b < brick_count; ++b)
		{
			out.brick_first[b] = u32(out.brick_panels.size());
			const u32 first = point_first[size_t(b) * BRICK_POINTS];
			const u32 end = point_first[size_t(b + 1) * BRICK_POINTS];
			for (u32 i = first; i < end; ++i)
			{
				if (panel_of[i] == u32(-1))
					continue;
				u32 k = out.brick_first[b];
				for (; k < out.brick_panels.size(); ++k)
					if (out.brick_panels[k] == panel_of[i])
						break;
				if (k - out.brick_first[b] >= TRANSFER_NONE)
				{
					++crowded;
					continue;
				}
				if (k == out.brick_panels.size())
					out.brick_panels.push_back(panel_of[i]);
				out.sample_panel[i] = u8(k - out.brick_first[b]);
			}
		}
		out.brick_first[brick_count] = u32(out.brick_panels.size());
		xr_vector<float> areas(panel_count);
		for (u32 pi = 0; pi < panel_count; ++pi)
			areas[pi] = panels[pi].area;
		for (u32 k = 0; k < out.outdoor_count; ++k)
		{
			out.pieces[k].area = panels[outdoor_panels + k].area;
			out.pieces[k].albedo = panels[outdoor_panels + k].albedo;
		}
		panels.resize(outdoor_panels);
		out.panels = std::move(panels);

		// The log.
		const u64 all_rays = ends[0] + ends[1] + ends[2] + ends[3] + ends[4] + ends[5];
		auto share = [&](u64 n) { return all_rays ? 100.f * float(n) / float(all_rays) : 0.f; };
		Msg("* SGI: %s transfer bake: %u lattice samples (%u hidden, %u zone left out): %u with a point in the open, "
		    "%u without (%u took a neighbour's panel)",
		    m_inputs.level.c_str(), total, hidden, zone, open, buried, adopted);
		Msg("*   %llu neighbour lines tested, %llu clear inside a column, %llu across; %u panels of %.0f m columns (%u "
		    "no ray ended on), %u nodes (%u of one panel, %u without rays), %u origins left out",
		    tests, edge_count, crossing_count, outdoor_panels, COLUMN, unlit_panels, outdoor_nodes, private_nodes,
		    dark_nodes, origins_left);
		Msg("*   %u rays a node, %llu in all: escaped %.1f%%, a back face %.1f%%, a lattice panel %.1f%%, an outdoor "
		    "panel %.1f%%, an indoor surface without one %.1f%%, another surface %.1f%%",
		    rays, all_rays, share(ends[0]), share(ends[1]), share(ends[2]), share(ends[5]), share(ends[3]),
		    share(ends[4]));
		Msg("*   the other surfaces: leaves %.1f%%, a cell without a colour grid entry of the axis %.1f%%, no piece of "
		    "the entry within %.2f m %.1f%%",
		    share(lost[0]), share(lost[1]), PIECE_HIT, share(lost[2]));
		{
			xr_vector<float> seen, dropped;
			for (u32 ni = 0; ni < node_count; ++ni)
				if (node_seen[ni] > 0.f)
				{
					seen.push_back(node_seen[ni]);
					dropped.push_back(node_dropped[ni]);
				}
			auto at = [](xr_vector<float>& v, float q)
			{
				if (v.empty())
					return 0.f;
				const u32 k = _min(u32(v.size()) - 1, u32(q * float(v.size())));
				std::nth_element(v.begin(), v.begin() + k, v.end());
				return v[k];
			};
			double first_sum = 0., all_sum = 0.;
			for (u32 ni = 0; ni < node_count; ++ni)
			{
				first_sum += node_seen[ni];
				all_sum += node_all[ni];
			}
			Msg("*   links: %llu of the first bounce, %llu with %u bounces, %u kept (%u a node at most; %.1f a node, "
			    "%.1f MB); the later bounces add %.1f%% to the first",
			    links_all, links_bounced, bounces, out.link_count, keep,
			    float(out.link_count) / float(_max(1u, node_count)), float(out.links.size()) / 1048576.f,
			    first_sum > 0. ? 100. * (all_sum - first_sum) / first_sum : 0.);
			Msg("*   of them on outdoor nodes: %llu (%u a node at most, within %.0f m; %.1f a node)", outdoor_links,
			    OUTDOOR_LINKS, OUTDOOR_REACH, float(outdoor_links) / float(_max(1u, out.outdoor_count)));
			Msg("*   a node's hemisphere on panels, p10 / p50 / p90: %.2f / %.2f / %.2f; the share of a node's light "
			    "its kept links carry for others cut by the link limit, p50 / p90 / p99 / max: %.3f / %.3f / %.3f / "
			    "%.3f",
			    at(seen, .1f), at(seen, .5f), at(seen, .9f), at(dropped, .5f), at(dropped, .9f), at(dropped, .99f),
			    at(dropped, 1.f));
			Msg("*   panel area p10 / p50 / p90 / max: %.2f / %.2f / %.2f / %.2f m2; %u panel entries in %u bricks, %u "
			    "samples in bricks with too many panels",
			    at(areas, .1f), at(areas, .5f), at(areas, .9f), at(areas, 1.f), u32(out.brick_panels.size()),
			    brick_count, crowded);
			// The nodes with the most of their light on links cut, by where they are.
			xr_vector<u32> worst;
			for (u32 ni = 0; ni < node_count; ++ni)
				if (node_dropped[ni] > 0.f)
					worst.push_back(ni);
			const u32 show = _min(u32(worst.size()), 10u);
			std::partial_sort(worst.begin(), worst.begin() + show, worst.end(), [&](u32 x, u32 y)
			{
				return node_dropped[x] * node_seen[x] > node_dropped[y] * node_seen[y];
			});
			for (u32 k = 0; k < show; ++k)
			{
				const Fvector& p = sites[origins[worst[k]].sample[0]].p;
				xr_sprintf(line, "*   node at %.2f %.2f %.2f: %.3f of its hemisphere on panels, %.3f of its light on "
				           "links cut",
				           p.x, p.y, p.z, node_seen[worst[k]], node_dropped[worst[k]]);
				Msg("%s", line);
			}
		}
		Msg("*   points %u ms, surfaces %u ms, panels %u ms, rays %u ms, bounces %u ms, lists %u ms", ms_points,
		    ms_surfaces - ms_points, ms_panels - ms_surfaces, ms_rays - ms_panels, ms_bounces - ms_rays,
		    timer.GetElapsed_ms() - ms_bounces);
		return !Cancelled();
	}
}
