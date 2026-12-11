#include "stdafx.h"
#include "sgi.h"
#include "sgi_geometry.h"

#include "../xrRender/FBasicVisual.h"

#include <algorithm>
#include <atomic>
#include <thread>
#include <unordered_map>
#include <unordered_set>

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
	const float VERTEX_CELL = .01f; // metres: grid of the stored vertices for remap_vertices
	const float VERTEX_REACH = .001f; // metres: a loaded vertex this close to a stored one lies at its position
	const float VERTEX_NORMAL_COS = .5f;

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

	// The loaded vertex-lit visuals no stored range applies to by key, each given the light of the stored vertices of
	// left at its vertices' positions (within VERTEX_REACH, or two PackPoint steps of their range) with the closest
	// normal, when every vertex finds one; appended to out. used: per range of left, 1 when a visual took any of its
	// vertices. claimed: vb << 32 | vbase of the ranges that have light, grown by those. Returns the visuals.
	u32 remap_vertices(const sgi::LevelGeometry& g, const xr_vector<sgi::VisualKey>& keys,
	                   const xr_vector<sgi::ShaderMap>& maps, const xr_vector<sgi::VertexRange>& left,
	                   std::unordered_set<u64>& claimed, xr_vector<sgi::VertexRange>& out, xr_vector<u8>& used)
	{
		struct Stored
		{
			Fvector p;
			Fvector n;
			u32 range;
			u32 index;
		};
		xr_vector<Stored> stored;
		xr_vector<float> reach(left.size(), VERTEX_REACH);
		float reach_max = VERTEX_REACH;
		used.assign(left.size(), 0);
		for (u32 r = 0; r < left.size(); ++r)
		{
			const sgi::VertexRange& v = left[r];
			if (v.points.size() != v.lights.size())
				continue;
			Fvector size;
			v.bounds.getsize(size);
			reach[r] = _max(VERTEX_REACH, 2.f * _max(size.x, _max(size.y, size.z)) / 2097151.f);
			reach_max = _max(reach_max, reach[r]);
			for (u32 i = 0; i < v.points.size(); ++i)
			{
				Fvector n = sgi::UnpackNormal8(v.points[i].normal);
				stored.push_back({sgi::UnpackPoint(v.bounds, v.points[i].point), n.normalize_safe(), r, i});
			}
		}
		if (stored.empty())
			return 0;
		xr_vector<std::pair<u64, u32>> keyed(stored.size());
		for (u32 i = 0; i < stored.size(); ++i)
		{
			const Fvector& p = stored[i].p;
			keyed[i] = std::make_pair(
			    cell_key(iFloor(p.x / VERTEX_CELL), iFloor(p.y / VERTEX_CELL), iFloor(p.z / VERTEX_CELL)), i);
		}
		std::sort(keyed.begin(), keyed.end());
		std::unordered_map<u64, std::pair<u32, u32>> cells; // cell -> first, count in keyed
		for (u32 i = 0; i < keyed.size(); ++i)
			cells.emplace(keyed[i].first, std::make_pair(i, 0u)).first->second.second++;

		u32 visuals = 0;
		std::unordered_map<u32, u32> tally; // range of left -> vertices taken
		for (const sgi::GeomVisual& v : g.visuals)
		{
			const sgi::VisualKey& key = keys[v.index];
			const sgi::GeomVB& vb = g.vbs[v.vb];
			const sgi::ShaderMap* map = v.shader < maps.size() ? &maps[v.shader] : nullptr;
			if (!key.vertices || vb.normal < 0 || !map || map->cls == sgi::SHADER_SKIP || map->no_samples ||
				map->name.size() || claimed.count((u64(v.vb) << 32) | v.vbase))
				continue;
			bool overlaps = false;
			for (const sgi::VertexRange& r : left)
			{
				Fbox b = r.bounds;
				overlaps = overlaps || b.intersect(key.bounds);
			}
			if (!overlaps)
				continue;
			sgi::VertexRange range;
			range.key = key.vertices;
			range.bounds = key.bounds;
			range.lights.resize(v.vcount);
			range.points.resize(v.vcount);
			tally.clear();
			bool found = true;
			for (u32 i = 0; i < v.vcount && found; ++i)
			{
				const u8* src = vb.Vertex(v.vbase + i);
				Fvector p;
				memcpy(&p, src + vb.position, sizeof(p));
				Fvector n = sgi::GeomNormal(src + vb.normal);
				n.normalize_safe();
				u32 best = u32(-1);
				float best_cos = VERTEX_NORMAL_COS, best_d2 = flt_max;
				const int x0 = iFloor((p.x - reach_max) / VERTEX_CELL), x1 = iFloor((p.x + reach_max) / VERTEX_CELL);
				const int y0 = iFloor((p.y - reach_max) / VERTEX_CELL), y1 = iFloor((p.y + reach_max) / VERTEX_CELL);
				const int z0 = iFloor((p.z - reach_max) / VERTEX_CELL), z1 = iFloor((p.z + reach_max) / VERTEX_CELL);
				for (int z = z0; z <= z1; ++z)
					for (int y = y0; y <= y1; ++y)
						for (int x = x0; x <= x1; ++x)
						{
							const auto it = cells.find(cell_key(x, y, z));
							if (it == cells.end())
								continue;
							for (u32 k = 0; k < it->second.second; ++k)
							{
								const u32 j = keyed[it->second.first + k].second;
								const Stored& s = stored[j];
								const float d2 = s.p.distance_to_sqr(p);
								if (d2 > reach[s.range] * reach[s.range])
									continue;
								const float c = s.n.dotproduct(n);
								if (c > best_cos || (c == best_cos && d2 < best_d2))
								{
									best = j;
									best_cos = c;
									best_d2 = d2;
								}
							}
						}
				if (best == u32(-1))
				{
					found = false;
					break;
				}
				const Stored& s = stored[best];
				range.lights[i] = left[s.range].lights[s.index];
				sgi::PackPoint(range.bounds, p, range.points[i].point);
				range.points[i].normal = sgi::PackNormal8(n);
				tally[s.range]++;
			}
			if (!found)
				continue;
			u32 dominant = 0, most = 0;
			for (const auto& t : tally)
			{
				used[t.first] = 1;
				if (t.second > most)
				{
					most = t.second;
					dominant = t.first;
				}
			}
			range.outdoor = left[dominant].outdoor;
			range.visual = v.index;
			range.vb = v.vb;
			range.base = v.vbase;
			claimed.insert((u64(v.vb) << 32) | v.vbase);
			out.push_back(std::move(range));
			visuals++;
		}
		return visuals;
	}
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
	const xr_vector<sgi::ShaderMap> shader_maps = sgi::ShaderMaps(level, RImplementation.Shaders);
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
	if (m_data.tree_cells.cell > 0.f)
	{
		xr_vector<sgi::GeomCell> trees_now;
		sgi::TreeCells(level, g, m_data.tree_cells.cell, trees_now);
		xr_vector<sgi::Change> tree_changes;
		sgi::DiffCells(m_data.tree_cells, trees_now, boxes, tree_changes);
		if (!tree_changes.empty())
		{
			xr_vector<sgi::ChangePlace> places;
			sgi::ClusterChanges(tree_changes, CLUSTER_CELL, places);
			Msg("! SGI: level.sgi's indoor and wall-foot tree shade was baked with other tree-type visuals at %u "
			    "places; a box bake there (r__sgi_bake x0 y0 z0 x1 y1 z1) bakes it with the loaded ones:",
			    u32(places.size()));
			for (u32 i = 0; i < places.size() && i < CLUSTER_LINES; ++i)
			{
				const Fbox& b = places[i].bounds;
				Fvector c;
				b.getcenter(c);
				Msg("  around %.1f %.1f %.1f: %u cells; within %.1f %.1f %.1f .. %.1f %.1f %.1f", c.x, c.y, c.z,
				    places[i].total, b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
			}
		}
	}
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
	xr_vector<sgi::VertexRange> ranges, left;
	std::unordered_map<u64, u32> used;
	std::unordered_set<u64> claimed;
	for (sgi::VertexRange& r : m_data.vertices)
	{
		const auto it = by_vertices.find(r.key);
		u32& next = used[r.key];
		if (it == by_vertices.end() || next >= it->second.size() || it->second[next]->vcount != r.lights.size())
		{
			left.push_back(std::move(r));
			continue;
		}
		const sgi::GeomVisual& v = *it->second[next++];
		r.visual = v.index;
		r.vb = v.vb;
		r.base = v.vbase;
		claimed.insert((u64(v.vb) << 32) | v.vbase);
		ranges.push_back(std::move(r));
	}
	const u32 ranges_keyed = u32(ranges.size());
	xr_vector<u8> left_used;
	const u32 ranges_moved = remap_vertices(g, keys, shader_maps, left, claimed, ranges, left_used);
	for (u32 i = 0; i < left.size(); ++i)
		if (!left_used[i])
			m_unmatched.push_back({left[i].bounds, sgi::CHANGE_RANGE});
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
	m_tree_unmatched = trees_before - u32(m_data.trees.size());
	m_tree_unlit = 0;
	if (m_data.part[sgi::FILE_TREES].present)
	{
		xr_vector<u8> lit(tree_keys.size(), 0);
		for (const sgi::TreeLight& t : m_data.trees)
			lit[t.visual] = 1;
		for (u32 i = 0; i < tree_keys.size(); ++i)
			m_tree_unlit += tree_keys[i] && !lit[i] ? 1 : 0;
	}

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

	Msg("* SGI: the baked files against the loaded level (%u ms): vertex ranges %u of %u matched, %u more visuals lit "
	    "from their vertex positions; collapsed chart meshes %u of %u, tree placements %u of %u matched; lightmaps %u "
	    "unchanged, %u moved (%llu of %llu baked texels in them)",
	    timer.GetElapsed_ms(), ranges_keyed, ranges_before, ranges_moved, u32(m_data.collapsed.size()), meshes_before,
	    u32(m_data.trees.size()), trees_before, maps_kept, maps_moved, texels_moved, texels_before);
	if (ranges_moved)
		Msg("* SGI: %u stored vertex ranges of changed visuals gave their light by vertex position",
		    u32(std::count(left_used.begin(), left_used.end(), u8(1))));
	if (m_tree_unmatched || m_tree_unlit)
		Msg("! SGI: %u baked tree placements match no loaded tree-type visual, %u loaded ones have no baked light "
		    "(moved, or their vertices or vanilla hemi scale and bias changed since the tree bake); those keep vanilla "
		    "lighting until r__sgi_bake_trees",
		    m_tree_unmatched, m_tree_unlit);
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

void CSgi::SetShade(bool on)
{
	if (on == m_shade_on)
		return;
	m_shade_on = on;
	if (!on)
	{
		for (auto it = m_shade_backup.rbegin(); it != m_shade_backup.rend(); ++it)
		{
			const ShadeBackup& b = *it;
			if (b.kind == SHADE_TEXEL)
			{
				sgi::TexelLight& t = m_data.texels[b.a].texels[b.b];
				t.info = b.light.info;
				std::copy(b.light.sun, b.light.sun + 6, t.sun);
			}
			else if (b.kind == SHADE_VERTEX)
				m_data.vertices[b.a].lights[b.b] = b.light;
			else if (b.kind == SHADE_COLLAPSED)
				m_data.collapsed[b.a].lights[b.b] = b.light;
			else
			{
				sgi::Sample& s = m_data.bricks[b.a].samples[b.b];
				s.info = b.light.info;
				std::copy(b.light.sun, b.light.sun + 6, s.sun);
				std::copy(b.sample_light, b.sample_light + 2, s.light);
			}
		}
		m_shade_backup.clear();
		return;
	}
	m_shade_backup.clear();
	m_shade_texels = m_shade_vertices = m_shade_collapsed = m_shade_samples = m_shade_indoor = 0;
	const sgi::ShadeGrid& grid = m_data.shade;
	sgi::ShadeIndex index(grid);
	sgi::ShadeIndex indoor_index(m_data.shade_indoor);
	const bool indoor = m_data.Scene().params.Find(sgi::PARAM_INDOOR_BARE) && indoor_index.Valid();
	if (!index.Valid() && !indoor)
		return;
	auto change = [&](const Fvector& p, const Fvector& n, float& sky, float sun[sgi::SUN_HOURS])
	{ return index.Valid() && index.Change(p, n, sky, sun); };
	const sgi::Encoding& enc = m_data.Scene().encoding;
	auto scale_sun = [&](u32 sun[6], u32& info, const float f[sgi::SUN_HOURS])
	{
		float hours[sgi::SUN_HOURS];
		bool changed = false;
		for (u32 k = 0; k < sgi::SUN_HOURS; ++k)
		{
			hours[k] = sgi::UnpackSun(enc, sun, info, k) * f[k];
			changed |= _abs(f[k] - 1.f) >= 1e-3f;
		}
		if (changed)
			sgi::PackSun(enc, hours, sun, info);
	};
	for (u32 m = 0; m < m_data.texels.size(); ++m)
	{
		sgi::TexelMap& map = m_data.texels[m];
		for (u32 i = 0; i < map.texels.size(); ++i)
		{
			sgi::TexelLight& t = map.texels[i];
			float sky, sun[sgi::SUN_HOURS];
			if (!((t.info >> 16) & 0xFF) ||
			    !change(sgi::UnpackPoint(map.bounds, t.point), sgi::UnpackNormal8(t.normal), sky, sun))
				continue;
			ShadeBackup b = {SHADE_TEXEL, m, i};
			b.light.info = t.info;
			std::copy(t.sun, t.sun + 6, b.light.sun);
			m_shade_backup.push_back(b);
			const float v = sgi::HalfToFloat(u16(t.info)) * sky;
			t.info = (t.info & 0xFFFF0000u) | u32(sgi::FloatToHalf(v));
			scale_sun(t.sun, t.info, sun);
			m_shade_texels++;
		}
	}
	for (u32 r = 0; r < m_data.vertices.size(); ++r)
	{
		sgi::VertexRange& range = m_data.vertices[r];
		if (range.points.size() != range.lights.size() || (!range.outdoor && !indoor))
			continue;
		for (u32 i = 0; i < range.lights.size(); ++i)
		{
			sgi::VertexLight& l = range.lights[i];
			const sgi::VertexPoint& p = range.points[i];
			float sky, sun[sgi::SUN_HOURS];
			if (range.outdoor ? !(l.info & 0xFF) : (l.info & sgi::INFO_HIDDEN) != 0)
				continue;
			const Fvector at = sgi::UnpackPoint(range.bounds, p.point), n = sgi::UnpackNormal8(p.normal);
			if (!(range.outdoor ? change(at, n, sky, sun) : indoor_index.Change(at, n, sky, sun)))
				continue;
			m_shade_backup.push_back({SHADE_VERTEX, r, i, l});
			l.sky *= sky;
			scale_sun(l.sun, l.info, sun);
			(range.outdoor ? m_shade_vertices : m_shade_indoor)++;
		}
	}
	for (u32 c = 0; c < m_data.collapsed.size(); ++c)
	{
		sgi::CollapsedMesh& mesh = m_data.collapsed[c];
		if (mesh.normals.size() != mesh.positions.size() || mesh.lights.size() != mesh.positions.size())
			continue;
		for (u32 i = 0; i < mesh.positions.size(); ++i)
		{
			sgi::VertexLight& l = mesh.lights[i];
			float sky, sun[sgi::SUN_HOURS];
			if (!(l.info & 0xFF) || !change(mesh.positions[i], sgi::UnpackNormal8(mesh.normals[i]), sky, sun))
				continue;
			m_shade_backup.push_back({SHADE_COLLAPSED, c, i, l});
			l.sky *= sky;
			scale_sun(l.sun, l.info, sun);
			m_shade_collapsed++;
		}
	}
	const float spacing = m_data.spacing;
	const int B = int(sgi::BRICK_DIM);
	for (u32 b = 0; b < m_data.bricks.size(); ++b)
	{
		sgi::Brick& brick = m_data.bricks[b];
		u32 i = 0;
		for (u32 p = 0; p < sgi::BRICK_POINTS; ++p)
			for (u32 k = 0; k < brick.counts[p]; ++k, ++i)
			{
				sgi::Sample& s = brick.samples[i];
				const bool bare = (s.info & sgi::INFO_BARE) != 0;
				if ((s.info & sgi::INFO_HIDDEN) || (!bare && !indoor))
					continue;
				const Fvector n = sgi::UnpackNormal(s.normal);
				Fvector q;
				q.set(float(brick.coord.x * B + int(p) % B) * spacing, float(brick.coord.y * B + int(p) / B % B) * spacing,
				      float(brick.coord.z * B + int(p) / (B * B)) * spacing);
				q.mad(n, sgi::PlaneOffset(s.plane, spacing));
				float sky, sun[sgi::SUN_HOURS];
				if (!(bare ? change(q, n, sky, sun) : indoor_index.Change(q, n, sky, sun)))
					continue;
				ShadeBackup backup = {SHADE_SAMPLE, b, i};
				backup.light.info = s.info;
				std::copy(s.sun, s.sun + 6, backup.light.sun);
				std::copy(s.light, s.light + 2, backup.sample_light);
				m_shade_backup.push_back(backup);
				float L[4];
				sgi::UnpackSky(s.light, L);
				for (u32 j = 0; j < 2; ++j)
					s.light[j] = u32(sgi::FloatToHalf(L[j * 2] * sky)) | (u32(sgi::FloatToHalf(L[j * 2 + 1] * sky)) << 16);
				scale_sun(s.sun, s.info, sun);
				(bare ? m_shade_samples : m_shade_indoor)++;
			}
	}
	Msg("* SGI: %s: tree shade of %u grid entries on %u texels, %u outdoor vertices, %u collapsed chart vertices, %u "
	    "lattice zone samples; of %u indoor grid entries on %u indoor lattice samples and vertices",
	    sgi::FileName(sgi::FILE_TREES), grid.Count(), m_shade_texels, m_shade_vertices, m_shade_collapsed,
	    m_shade_samples, m_data.shade_indoor.Count(), m_shade_indoor);
}
