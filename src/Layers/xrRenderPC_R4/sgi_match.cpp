#include "stdafx.h"
#include "sgi.h"
#include "sgi_geometry.h"

#include "../xrRender/FBasicVisual.h"

#include <algorithm>
#include <atomic>
#include <thread>
#include <unordered_map>

namespace
{
	const float CLUSTER_CELL = 4.f; // metres: changes this close are one place (sgi::ClusterChanges)
	const float CLUSTER_MARGIN = 4.f; // metres around a place in its logged bake box
	const u32 CLUSTER_LINES = 16;
	const float MATCH_NORMAL_COS = .9f;
	const float MATCH_EXACT = .003f; // metres: a candidate this close to a stored point is that point (TexelLight::point)
	const float MATCH_PLANE = .05f; // metres off a stored point's plane, its quantisation included
	const float MATCH_REACH_MIN = .05f; // metres; else one texel's world size
	const float MATCH_REACH_LMAP = 1.f;
	const float MATCH_REACH_BASE = 3.f;
	const float GRID_CELL_LMAP = .5f;
	const float GRID_CELL_BASE = 2.f;

	template <typename Fn>
	void parallel_for(u32 count, u32 chunk, Fn fn)
	{
		const u32 hw = std::thread::hardware_concurrency();
		const u32 threads = _max(1u, _min(hw > 1 ? hw - 1 : 1u, (count + chunk - 1) / chunk));
		std::atomic<u32> next(0);
		auto work = [&](u32 thread)
		{
			for (;;)
			{
				const u32 first = next.fetch_add(chunk);
				if (first >= count)
					break;
				const u32 last = _min(count, first + chunk);
				for (u32 i = first; i < last; ++i)
					fn(i, thread);
			}
		};
		std::vector<std::thread> pool;
		for (u32 t = 1; t < threads; ++t)
			pool.emplace_back(work, t);
		work(0);
		for (std::thread& t : pool)
			t.join();
	}

	u64 cell_key(int x, int y, int z)
	{
		return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
	}

	// The baked texel points of the texel maps whose key differs from the loaded level's, in world space.
	struct Pool
	{
		struct Point
		{
			Fvector p;
			Fvector n;
			u32 map; // into the old texel maps
			u32 index; // into its texels
		};
		struct Grid
		{
			float cell = 1.f;
			std::unordered_map<u64, std::pair<u32, u32>> ranges; // cell -> first, count in order
			xr_vector<u32> order; // point indices by cell
		};
		xr_vector<Point> points;
		Grid grids[2]; // lightmaps, base-UV colour maps

		void Build(const xr_vector<u8>& base)
		{
			grids[0].cell = GRID_CELL_LMAP;
			grids[1].cell = GRID_CELL_BASE;
			for (u32 g = 0; g < 2; ++g)
			{
				Grid& grid = grids[g];
				xr_vector<std::pair<u64, u32>> keyed;
				for (u32 i = 0; i < points.size(); ++i)
					if (base[i] == g)
					{
						const Fvector& p = points[i].p;
						keyed.push_back({cell_key(iFloor(p.x / grid.cell), iFloor(p.y / grid.cell), iFloor(p.z / grid.cell)), i});
					}
				std::sort(keyed.begin(), keyed.end());
				grid.order.resize(keyed.size());
				for (u32 i = 0; i < keyed.size(); ++i)
				{
					grid.order[i] = keyed[i].second;
					auto it = grid.ranges.emplace(keyed[i].first, std::make_pair(i, 0u)).first;
					it->second.second++;
				}
			}
		}

		// The nearest point within reach of p whose surface is p's (normal n); u32(-1) for none.
		u32 Find(const Fvector& p, const Fvector& n, float reach, bool base, float& dist) const
		{
			const Grid& grid = grids[base ? 1 : 0];
			u32 best = u32(-1);
			float best2 = reach * reach;
			const int x0 = iFloor((p.x - reach) / grid.cell), x1 = iFloor((p.x + reach) / grid.cell);
			const int y0 = iFloor((p.y - reach) / grid.cell), y1 = iFloor((p.y + reach) / grid.cell);
			const int z0 = iFloor((p.z - reach) / grid.cell), z1 = iFloor((p.z + reach) / grid.cell);
			for (int z = z0; z <= z1; ++z)
				for (int y = y0; y <= y1; ++y)
					for (int x = x0; x <= x1; ++x)
					{
						const auto it = grid.ranges.find(cell_key(x, y, z));
						if (it == grid.ranges.end())
							continue;
						for (u32 k = 0; k < it->second.second; ++k)
						{
							const u32 j = grid.order[it->second.first + k];
							const Point& q = points[j];
							if (q.n.dotproduct(n) < MATCH_NORMAL_COS)
								continue;
							Fvector d;
							d.sub(p, q.p);
							if (_abs(q.n.dotproduct(d)) > MATCH_PLANE)
								continue;
							const float d2 = d.square_magnitude();
							if (d2 > reach * reach)
								continue;
							if (d2 <= best2)
							{
								best2 = d2;
								best = j;
							}
						}
					}
			dist = _sqrt(best2);
			return best;
		}
	};

}

bool CSgi::MatchLevel()
{
	CTimerBase timer;
	timer.Start();
	IReader *level, *geom;
	if (!OpenLevelFiles(level, geom))
		return false;
	sgi::LevelGeometry g;
	if (!g.Read(level, geom))
	{
		FS.r_close(level);
		FS.r_close(geom);
		return false;
	}
	const xr_vector<sgi::ShaderMap> shader_maps = sgi::ShaderMaps(level);
	xr_vector<sgi::VisualKey> keys;
	xr_vector<sgi::MapKey> map_keys;
	sgi::LevelKeys(g, shader_maps, keys, map_keys);

	const xr_vector<Fbox> boxes = sgi::BakedBoxes(m_data);
	auto in_boxes = [&](const Fvector& p)
	{
		for (const Fbox& b : boxes)
			if (b.contains(p))
				return true;
		return false;
	};
	sgi::GeometryCells(g, sgi::GEOM_CELL, m_level_cells);
	m_level_cells_read = true;
	if (!m_data.boxes.empty() && m_data.geometry.cell != sgi::GEOM_CELL)
		Msg("! SGI: level.sgi has no geometry cells of %.1f m; changes of the level's geometry since the bake are not "
		    "reported",
		    sgi::GEOM_CELL);

	// Vertex ranges: per key, the loaded visuals carrying it, one per vertex buffer range, in visual order.
	std::unordered_map<u64, xr_vector<const sgi::GeomVisual*>> by_vertices, by_surface;
	for (const sgi::GeomVisual& v : g.visuals)
	{
		if (keys[v.index].vertices)
		{
			xr_vector<const sgi::GeomVisual*>& list = by_vertices[keys[v.index].vertices];
			bool shared = false;
			for (const sgi::GeomVisual* o : list)
				shared = shared || (o->vb == v.vb && o->vbase == v.vbase);
			if (!shared)
				list.push_back(&v);
		}
		if (keys[v.index].surface)
			by_surface[keys[v.index].surface].push_back(&v);
	}
	const u32 ranges_before = u32(m_data.vertices.size());
	xr_vector<sgi::VertexRange> ranges;
	std::unordered_map<u64, u32> used;
	for (sgi::VertexRange& r : m_data.vertices)
	{
		const auto it = by_vertices.find(r.key);
		u32& next = used[r.key];
		if (it == by_vertices.end() || next >= it->second.size() || it->second[next]->vcount != r.lights.size())
		{
			m_unmatched.push_back({r.bounds, sgi::CHANGE_RANGE});
			continue;
		}
		const sgi::GeomVisual& v = *it->second[next++];
		r.visual = v.index;
		r.vb = v.vb;
		r.base = v.vbase;
		ranges.push_back(std::move(r));
	}
	m_data.vertices.swap(ranges);

	const u32 meshes_before = u32(m_data.collapsed.size());
	xr_vector<sgi::CollapsedMesh> meshes;
	for (sgi::CollapsedMesh& m : m_data.collapsed)
	{
		const auto it = by_surface.find(m.key);
		if (it == by_surface.end())
		{
			Fbox b;
			b.invalidate();
			for (const Fvector& p : m.positions)
				b.modify(p);
			if (!m.positions.empty())
				m_unmatched.push_back({b, sgi::CHANGE_MESH});
			continue;
		}
		m.visual = it->second.front()->index;
		meshes.push_back(std::move(m));
	}
	m_data.collapsed.swap(meshes);

	// Tree placements: per key, the loaded tree-type visuals carrying it, in visual order.
	xr_vector<u64> tree_keys;
	xr_vector<sgi::TreeRange> tree_ranges;
	sgi::TreeKeys(level, g, tree_keys, &tree_ranges);
	std::unordered_map<u64, xr_vector<u32>> by_tree;
	for (u32 i = 0; i < tree_keys.size(); ++i)
		if (tree_keys[i])
			by_tree[tree_keys[i]].push_back(i);
	const u32 trees_before = u32(m_data.trees.size());
	xr_vector<sgi::TreeLight> trees;
	std::unordered_map<u64, u32> tree_used;
	for (sgi::TreeLight& t : m_data.trees)
	{
		const auto it = by_tree.find(t.key);
		u32& next = tree_used[t.key];
		if (it == by_tree.end() || next >= it->second.size())
			continue;
		t.visual = it->second[next++];
		trees.push_back(std::move(t));
	}
	m_data.trees.swap(trees);

	m_tree_ranges.swap(tree_ranges);

	// Texel maps: unchanged ones apply by index; the texels of the others are moved to the loaded level's texels whose
	// surface lies at their points.
	xr_vector<sgi::TexelMap> old;
	old.swap(m_data.texels);
	u64 texels_before = 0;
	for (const sgi::TexelMap& m : old)
		texels_before += m.texels.size();
	u32 maps_kept = 0;
	Pool pool;
	xr_vector<u8> pool_base;
	for (u32 k = 0; k < old.size(); ++k)
	{
		sgi::TexelMap& m = old[k];
		const sgi::MapKey* mk = sgi::FindMapKey(map_keys, m.name);
		if (mk && mk->key == m.key)
		{
			m_data.texels.push_back(std::move(m));
			maps_kept++;
			continue;
		}
		const bool base = strncmp(m.name.c_str(), "lmap#", 5) != 0;
		for (u32 i = 0; i < m.texels.size(); ++i)
		{
			const sgi::TexelLight& t = m.texels[i];
			pool.points.push_back({sgi::UnpackPoint(m.bounds, t.point), sgi::UnpackNormal8(t.normal), k, i});
			pool_base.push_back(base ? 1 : 0);
		}
	}
	u32 maps_moved = 0;
	u64 texels_moved = 0, texels_unmatched = 0;
	if (!pool.points.empty())
	{
		pool.Build(pool_base);
		// The maps whose texels move: the level's lightmaps not kept, with their size.
		struct Target
		{
			const sgi::MapKey* key;
			u32 width = 0;
			u32 height = 0;
			xr_vector<u32> tris; // into tris below, in their order
			sgi::TexelMap out;
		};
		xr_vector<Target> targets;
		std::unordered_map<const char*, u32> target_of; // map name (shared_str storage) -> targets
		for (const sgi::MapKey& mk : map_keys)
		{
			bool kept = false;
			for (const sgi::TexelMap& m : m_data.texels)
				kept = kept || m.name == mk.name;
			if (kept)
				continue;
			string_path fn;
			IReader* file = FS.exist(fn, "$level$", mk.name.c_str(), ".dds") ? FS.r_open(fn) : nullptr;
			u32 width = 0, height = 0;
			const bool sized = file && sgi::DdsSize(file, width, height) && u64(width) * height <= (1ull << 24);
			if (file)
				FS.r_close(file);
			if (!sized)
			{
				Msg("! SGI: lightmap %s: no readable DDS file of at most 2^24 texels; its baked texels are left out",
				    mk.name.c_str());
				continue;
			}
			target_of[mk.name.c_str()] = u32(targets.size());
			targets.emplace_back();
			targets.back().key = &mk;
			targets.back().width = width;
			targets.back().height = height;
		}
		// Their outdoor triangles in the bake's order (visuals, then triangles), as its ReadGeometry and OutdoorTexels
		// take them; debris cannot be told here, alpha-tested texels count as opaque.
		struct Tri
		{
			Fvector p[3];
			Fvector2 uv[3];
			Fvector n;
			float reach; // one texel's world size
			int cls;
			u32 target;
		};
		xr_vector<Tri> tris;
		xr_vector<Fbox> reach_boxes = boxes;
		for (Fbox& b : reach_boxes)
			b.grow(MATCH_REACH_BASE);
		for (const sgi::GeomVisual& v : g.visuals)
		{
			if (v.shader >= shader_maps.size())
				continue;
			const sgi::ShaderMap& sm = shader_maps[v.shader];
			if (sm.cls == sgi::SHADER_SKIP || sm.no_samples || !sm.name.size())
				continue;
			const auto it = target_of.find(sm.name.c_str());
			if (it == target_of.end() || v.index >= RImplementation.Visuals.size() || !RImplementation.Visuals[v.index] ||
				RImplementation.Visuals[v.index]->sgi_indoor)
				continue;
			Target& tg = targets[it->second];
			const sgi::GeomVB& vb = g.vbs[v.vb];
			const u16* idx = g.ibs[v.ib].data + v.ibase;
			for (u32 t = 0; t + 2 < v.icount; t += 3)
			{
				Tri tri;
				Fvector vn = {0.f, 0.f, 0.f};
				bool ok = true;
				for (u32 k = 0; k < 3 && ok; ++k)
				{
					ok = idx[t + k] < v.vcount;
					if (!ok)
						break;
					const u8* src = vb.Vertex(v.vbase + idx[t + k]);
					memcpy(&tri.p[k], src + vb.position, sizeof(Fvector));
					ok = sgi::MapUV(vb, src, sm.base_uv, tri.uv[k]);
					tri.uv[k].set(tri.uv[k].x * float(tg.width), tri.uv[k].y * float(tg.height));
					if (vb.normal >= 0)
						vn.add(sgi::GeomNormal(src + vb.normal));
				}
				if (!ok)
					continue;
				Fbox tb;
				tb.set(tri.p[0], tri.p[0]);
				tb.modify(tri.p[1]);
				tb.modify(tri.p[2]);
				bool reached = false;
				for (Fbox& b : reach_boxes)
					reached = reached || b.intersect(tb);
				if (!reached)
					continue;
				tri.n.mknormal_non_normalized(tri.p[0], tri.p[1], tri.p[2]);
				const float len = tri.n.magnitude();
				if (len < 2e-8f)
					continue;
				tri.n.div(len);
				if (vb.normal >= 0 && vn.dotproduct(tri.n) < 0.f)
					tri.n.invert();
				const float uv_area = _abs((tri.uv[1].x - tri.uv[0].x) * (tri.uv[2].y - tri.uv[0].y) -
				                           (tri.uv[2].x - tri.uv[0].x) * (tri.uv[1].y - tri.uv[0].y));
				tri.reach = uv_area > 0.f ? clampr(_sqrt(len / uv_area), MATCH_REACH_MIN,
				                                   sm.base_uv ? MATCH_REACH_BASE : MATCH_REACH_LMAP)
				                          : MATCH_REACH_MIN;
				tri.cls = sm.cls;
				tri.target = it->second;
				tg.tris.push_back(u32(tris.size()));
				tris.push_back(tri);
			}
		}
		xr_vector<u32> twin;
		sgi::FindTwins(
		    u32(tris.size()), [&](u32 t, u32 k) -> const Fvector& { return tris[t].p[k]; },
		    [&](u32 t) -> const Fvector& { return tris[t].n; }, [&](u32 t) { return tris[t].cls; }, twin);

		// Per map: the bake's candidates of each texel; the first that is a stored point (the geometry there is the
		// bake's) gives its light, else the nearest stored point on its surface within a texel; covered texels left
		// over take a neighbour's as the bake fills those inside geometry.
		struct Surface : sgi::TexelSurface
		{
			const xr_vector<Tri>& tris;
			const xr_vector<u32>& list;

			Surface(const xr_vector<Tri>& t, const xr_vector<u32>& l) : tris(t), list(l) {}
			u32 Triangles() const override { return u32(list.size()); }
			sgi::TexelUse Triangle(u32 t, u32& map, Fvector p[3], Fvector2 uv[3]) const override
			{
				const u32 i = list[t];
				const Tri& tri = tris[i];
				for (u32 k = 0; k < 3; ++k)
				{
					p[k] = tri.p[k];
					uv[k] = tri.uv[k];
				}
				map = 0;
				return sgi::TEXEL_USE;
			}
			bool Keep(u32, const Fvector&, float, float) const override { return true; }
		};
		std::atomic<u64> unmatched_total(0);
		parallel_for(u32(targets.size()), 1, [&](u32 ti, u32)
		{
			Target& tg = targets[ti];
			const bool base = tg.key->base_uv;
			// The bake's rules: the upper copy of a two-sided surface owns the texels both read (on a colour map always),
			// colour-map UVs inside the map.
			xr_vector<u32> list;
			for (u32 i : tg.tris)
			{
				const Tri& tri = tris[i];
				const u32 tw = twin[i];
				const bool below = tw != u32(-1) && tri.n.y < tris[tw].n.y;
				if (!base && below && tris[tw].target == tri.target &&
				    sgi::TwinTexels(tri.p, tri.uv, tris[tw].p, tris[tw].uv))
					continue;
				if (base)
				{
					if (below)
						continue;
					bool inside = true;
					for (u32 k = 0; k < 3; ++k)
						inside = inside && tri.uv[k].x >= 0.f && tri.uv[k].y >= 0.f && tri.uv[k].x <= float(tg.width) &&
							tri.uv[k].y <= float(tg.height);
					if (!inside)
						continue;
				}
				list.push_back(i);
			}
			xr_vector<sgi::OutdoorTexel> texels;
			xr_vector<sgi::TexelPoint> points;
			const xr_vector<std::pair<u32, u32>> sizes(1, std::make_pair(tg.width, tg.height));
			sgi::TexelCandidates(Surface(tris, list), sizes, texels, points, nullptr);
			// The map's own stored records by texel, when it was baked under this name.
			std::unordered_map<u32, u32> own;
			for (u32 j = 0; j < pool.points.size(); ++j)
				if (old[pool.points[j].map].name == tg.key->name)
					own.emplace(old[pool.points[j].map].texels[pool.points[j].index].texel, j);
			xr_vector<u32> value(size_t(tg.width) * tg.height, u32(-1));
			xr_vector<u8> exact_tri(list.size(), 0); // a texel of the triangle met its stored point: its layout is the bake's
			for (const sgi::OutdoorTexel& ot : texels)
			{
				const auto it = own.find(ot.texel);
				for (u32 k = 0; k < ot.count && value[ot.texel] == u32(-1); ++k)
				{
					const sgi::TexelPoint& c = points[ot.first + k];
					const Fvector& n = tris[list[c.tri]].n;
					u32 j = u32(-1);
					if (it != own.end())
					{
						const Pool::Point& q = pool.points[it->second];
						if (q.p.distance_to(c.p) <= MATCH_EXACT && q.n.dotproduct(n) >= MATCH_NORMAL_COS)
							j = it->second;
					}
					float dist;
					if (j == u32(-1))
						j = pool.Find(c.p, n, MATCH_EXACT, base, dist);
					if (j != u32(-1))
					{
						value[ot.texel] = j;
						exact_tri[c.tri] = 1;
					}
				}
			}
			xr_vector<u32> pending;
			for (const sgi::OutdoorTexel& ot : texels)
			{
				if (value[ot.texel] != u32(-1) || !ot.count)
					continue;
				bool intact = false;
				for (u32 k = 0; k < ot.count; ++k)
					intact = intact || exact_tri[points[ot.first + k].tri];
				if (!intact)
				{
					float nearest = flt_max;
					for (u32 k = 0; k < ot.count; ++k)
					{
						const sgi::TexelPoint& c = points[ot.first + k];
						const Tri& tri = tris[list[c.tri]];
						float dist;
						const u32 j = pool.Find(c.p, tri.n, tri.reach, base, dist);
						if (j != u32(-1) && dist < nearest)
						{
							nearest = dist;
							value[ot.texel] = j;
						}
					}
				}
				if (value[ot.texel] == u32(-1) && in_boxes(points[ot.first].p))
					pending.push_back(ot.texel);
			}
			sgi::FillTexels(
			    tg.width, tg.height, pending, [&](u32 texel) { return value[texel]; },
			    [&](u32 texel, u32 source) { value[texel] = source; });
			unmatched_total += pending.size();
			sgi::TexelMap& out = tg.out;
			out.name = tg.key->name;
			out.width = tg.width;
			out.height = tg.height;
			out.key = tg.key->key;
			out.bounds = tg.key->bounds;
			for (u32 t = 0; t < value.size(); ++t)
			{
				if (value[t] == u32(-1))
					continue;
				const Pool::Point& q = pool.points[value[t]];
				sgi::TexelLight l = old[q.map].texels[q.index];
				l.texel = t;
				sgi::PackPoint(out.bounds, q.p, l.point);
				out.texels.push_back(l);
			}
		});
		texels_unmatched = unmatched_total;
		for (Target& tg : targets)
		{
			sgi::TexelMap& out = tg.out;
			if (out.texels.empty())
				continue;
			texels_moved += out.texels.size();
			maps_moved++;
			Msg("* SGI: lightmap %s differs from the bake's; %u baked texels moved to its surfaces", out.name.c_str(),
			    u32(out.texels.size()));
			m_data.texels.push_back(std::move(out));
		}
	}
	FS.r_close(level);
	FS.r_close(geom);

	Msg("* SGI: level.sgi against the loaded level (%u ms): vertex ranges %u of %u, collapsed chart meshes %u of %u, "
	    "tree placements %u of %u matched; lightmaps %u unchanged, %u moved (%llu of %llu baked texels in them)",
	    timer.GetElapsed_ms(), u32(m_data.vertices.size()), ranges_before, u32(m_data.collapsed.size()), meshes_before,
	    u32(m_data.trees.size()), trees_before, maps_kept, maps_moved, texels_moved, texels_before);
	if (m_data.trees.size() < trees_before)
		Msg("! SGI: %u baked tree placements match no loaded tree (moved, or their vertex hemi or vanilla hemi scale and "
		    "bias changed since the bake); those trees keep vanilla lighting",
		    trees_before - u32(m_data.trees.size()));
	if (maps_moved)
		Msg("* SGI: moving the texels left %llu covered texels in the baked boxes without baked light", texels_unmatched);
	xr_vector<sgi::Change> changes;
	Changes(changes);
	if (!changes.empty())
	{
		xr_vector<sgi::ChangePlace> places;
		sgi::ClusterChanges(changes, CLUSTER_CELL, places);
		Msg("! SGI: the level's geometry differs from the bake's at %u places; what matches nothing keeps vanilla "
		    "lighting until a bake covers it:",
		    u32(places.size()));
		for (u32 i = 0; i < places.size() && i < CLUSTER_LINES; ++i)
		{
			const sgi::ChangePlace& pl = places[i];
			Fvector c;
			pl.bounds.getcenter(c);
			Msg("!   around %.1f %.1f %.1f: %s; r__sgi_bake %.1f %.1f %.1f %.1f %.1f %.1f", c.x, c.y, c.z,
			    sgi::DescribeChanges(pl.count).c_str(), pl.bounds.min.x - CLUSTER_MARGIN, pl.bounds.min.y - CLUSTER_MARGIN,
			    pl.bounds.min.z - CLUSTER_MARGIN, pl.bounds.max.x + CLUSTER_MARGIN, pl.bounds.max.y + CLUSTER_MARGIN,
			    pl.bounds.max.z + CLUSTER_MARGIN);
		}
		if (places.size() > CLUSTER_LINES)
			Msg("!   and %u more places", u32(places.size()) - CLUSTER_LINES);
	}
	return true;
}

bool CSgi::ReadLevelCells()
{
	IReader *level, *geom;
	if (!OpenLevelFiles(level, geom))
		return false;
	sgi::LevelGeometry g;
	const bool ok = g.Read(level, geom);
	if (ok)
	{
		sgi::GeometryCells(g, sgi::GEOM_CELL, m_level_cells);
		m_level_cells_read = true;
	}
	FS.r_close(level);
	FS.r_close(geom);
	return ok;
}

void CSgi::Changes(xr_vector<sgi::Change>& out)
{
	out.clear();
	if (m_data.boxes.empty())
		return;
	if (m_data.geometry.cell == sgi::GEOM_CELL && (m_level_cells_read || ReadLevelCells()))
		sgi::DiffCells(m_data.geometry, m_level_cells, sgi::BakedBoxes(m_data), out);
	out.insert(out.end(), m_unmatched.begin(), m_unmatched.end());
}

void CSgi::OnBakeMerged(const xr_vector<sgi::BrickRange>& boxes)
{
	const float B = float(sgi::BRICK_DIM) * m_data.spacing;
	auto covered = [&](const Fbox& b)
	{
		for (const sgi::BrickRange& r : boxes)
		{
			Fbox m;
			m.set(float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B, float(r.hi.x + 1) * B, float(r.hi.y + 1) * B,
			      float(r.hi.z + 1) * B);
			if (m.contains(b.min) && m.contains(b.max))
				return true;
		}
		return false;
	};
	m_unmatched.erase(std::remove_if(m_unmatched.begin(), m_unmatched.end(),
	                                 [&](const sgi::Change& c) { return covered(c.box); }),
	                  m_unmatched.end());
}
