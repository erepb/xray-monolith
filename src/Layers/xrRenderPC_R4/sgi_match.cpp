#include "stdafx.h"
#include "sgi.h"
#include "sgi_geometry.h"
#include "sgi_internal.h"

#include "../xrRender/FBasicVisual.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

using sgi_internal::parallel_for;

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
	const float TREE_SPOT = .05f; // metres: a baked tree placement this close to a loaded one's origin is at its spot
	const float TREE_REACH = 2.f; // metres: the farthest baked tree placement a loaded one takes the light of
	const float TREE_SAME_BOX = .01f; // metres: the placed boxes of the same tree with its model rebuilt lie this close
	const float GONE_CELL = 2.f; // metres: grid of the loaded triangles a stored texel point left over is looked up in
	const u8 TRI_EXACT = 1, TRI_INEXACT = 2; // a texel of the triangle met its stored point; one met none
	const u8 CELL_SAME = 1, CELL_CHANGED = 2; // evidence of a geometry cell

	u64 cell_key(int x, int y, int z)
	{
		return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
	}

	// Whether a CHANGE_CELL change is of a cell in same (ascending cell_key of GEOM_CELL cells).
	bool same_cell(const xr_vector<u64>& same, const sgi::Change& ch)
	{
		if (ch.kind != sgi::CHANGE_CELL)
			return false;
		Fvector c;
		ch.box.getcenter(c);
		const u64 key =
			cell_key(iFloor(c.x / sgi::GEOM_CELL), iFloor(c.y / sgi::GEOM_CELL), iFloor(c.z / sgi::GEOM_CELL));
		return std::binary_search(same.begin(), same.end(), key);
	}

	// The distance from p to the triangle t (Ericson, Real-Time Collision Detection 5.1.5).
	float point_triangle(const Fvector& p, const Fvector t[3])
	{
		Fvector ab, ac, ap, q;
		ab.sub(t[1], t[0]);
		ac.sub(t[2], t[0]);
		ap.sub(p, t[0]);
		const float d1 = ab.dotproduct(ap), d2 = ac.dotproduct(ap);
		if (d1 <= 0.f && d2 <= 0.f)
			return p.distance_to(t[0]);
		Fvector bp;
		bp.sub(p, t[1]);
		const float d3 = ab.dotproduct(bp), d4 = ac.dotproduct(bp);
		if (d3 >= 0.f && d4 <= d3)
			return p.distance_to(t[1]);
		const float vc = d1 * d4 - d3 * d2;
		if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f)
			return p.distance_to(q.mad(t[0], ab, d1 / (d1 - d3)));
		Fvector cp;
		cp.sub(p, t[2]);
		const float d5 = ab.dotproduct(cp), d6 = ac.dotproduct(cp);
		if (d6 >= 0.f && d5 <= d6)
			return p.distance_to(t[2]);
		const float vb = d5 * d2 - d1 * d6;
		if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f)
			return p.distance_to(q.mad(t[0], ac, d2 / (d2 - d6)));
		const float va = d3 * d6 - d5 * d4;
		if (va <= 0.f && d4 - d3 >= 0.f && d5 - d6 >= 0.f)
		{
			Fvector bc;
			bc.sub(t[2], t[1]);
			return p.distance_to(q.mad(t[1], bc, (d4 - d3) / ((d4 - d3) + (d5 - d6))));
		}
		const float denom = 1.f / (va + vb + vc);
		q.mad(t[0], ab, vb * denom).mad(ac, vc * denom);
		return p.distance_to(q);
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

	// What remap_vertices found besides the ranges it made.
	struct Remap
	{
		u32 visuals = 0; // lit from vertex positions
		u32 partial = 0; // of those, outdoor ones with vertices left vanilla
		u64 vertices_vanilla = 0; // their vertices without a stored one at their position
		xr_vector<Fbox> unlit; // per geometry cell: the bounds of the loaded vertex-lit vertices left without light
		xr_vector<Fbox> gone; // per geometry cell: the bounds of the stored vertices of left no loaded vertex lies at
		std::unordered_map<u64, xr_vector<u8>> found; // the partial visuals' vb << 32 | vbase -> per vertex 1: lit
	};

	// The loaded vertex-lit visuals no stored range applies to by key, each vertex given the light of the stored
	// vertex of left at its position (within VERTEX_REACH, or two PackPoint steps of its range) with the closest
	// normal; appended to out. A visual whose vertices all find none stays unlit, as does an indoor one when any finds
	// none; an outdoor one leaves those vanilla (share 0). used: per range of left, 1 when a visual took any of its
	// vertices. claimed: vb << 32 | vbase of the ranges that have light, grown by those.
	void remap_vertices(const sgi::LevelGeometry& g, const xr_vector<sgi::VisualKey>& keys,
	                    const xr_vector<sgi::ShaderMap>& maps, const xr_vector<sgi::VertexRange>& left,
	                    std::unordered_set<u64>& claimed, xr_vector<sgi::VertexRange>& out, xr_vector<u8>& used,
	                    Remap& r)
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
		for (u32 k = 0; k < left.size(); ++k)
		{
			const sgi::VertexRange& v = left[k];
			if (v.points.size() != v.lights.size())
				continue;
			Fvector size;
			v.bounds.getsize(size);
			reach[k] = _max(VERTEX_REACH, 2.f * _max(size.x, _max(size.y, size.z)) / 2097151.f);
			reach_max = _max(reach_max, reach[k]);
			for (u32 i = 0; i < v.points.size(); ++i)
			{
				Fvector n = sgi::UnpackNormal8(v.points[i].normal);
				stored.push_back({sgi::UnpackPoint(v.bounds, v.points[i].point), n.normalize_safe(), k, i});
			}
		}
		std::unordered_map<u64, Fbox> unlit_cells, gone_cells;
		auto add = [](std::unordered_map<u64, Fbox>& cells, const Fvector& p)
		{
			const u64 key =
				cell_key(iFloor(p.x / sgi::GEOM_CELL), iFloor(p.y / sgi::GEOM_CELL), iFloor(p.z / sgi::GEOM_CELL));
			const auto it = cells.emplace(key, Fbox());
			if (it.second)
				it.first->second.set(p, p);
			else
				it.first->second.modify(p);
		};
		auto position = [&](const sgi::GeomVisual& v, u32 i)
		{
			const sgi::GeomVB& vb = g.vbs[v.vb];
			Fvector p;
			memcpy(&p, vb.Vertex(v.vbase + i) + vb.position, sizeof(p));
			return p;
		};
		auto all_unlit = [&](const sgi::GeomVisual& v)
		{
			for (u32 i = 0; i < v.vcount; ++i)
				add(unlit_cells, position(v, i));
		};
		auto flush = [&]()
		{
			for (const auto& e : unlit_cells)
				r.unlit.push_back(e.second);
			for (const auto& e : gone_cells)
				r.gone.push_back(e.second);
		};
		// A loaded vertex-lit visual whose range has no light yet.
		auto unclaimed = [&](const sgi::GeomVisual& v)
		{
			const sgi::ShaderMap* map = v.shader < maps.size() ? &maps[v.shader] : nullptr;
			return keys[v.index].vertices && g.vbs[v.vb].normal >= 0 && map && map->cls != sgi::SHADER_SKIP &&
				!map->no_samples && !map->name.size() && !claimed.count((u64(v.vb) << 32) | v.vbase);
		};
		if (stored.empty())
		{
			for (const sgi::GeomVisual& v : g.visuals)
				if (unclaimed(v))
					all_unlit(v);
			flush();
			return;
		}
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

		xr_vector<u8> covered(stored.size(), 0); // a loaded vertex lies at it
		std::unordered_map<u32, u32> tally; // range of left -> vertices taken
		for (const sgi::GeomVisual& v : g.visuals)
		{
			const sgi::VisualKey& key = keys[v.index];
			const sgi::GeomVB& vb = g.vbs[v.vb];
			if (!unclaimed(v))
				continue;
			bool overlaps = false;
			for (const sgi::VertexRange& k : left)
			{
				Fbox b = k.bounds;
				overlaps = overlaps || b.intersect(key.bounds);
			}
			if (!overlaps)
			{
				all_unlit(v);
				continue;
			}
			sgi::VertexRange range;
			range.key = key.vertices;
			range.bounds = key.bounds;
			range.lights.resize(v.vcount);
			range.points.resize(v.vcount);
			tally.clear();
			xr_vector<u8> found(v.vcount, 0);
			u32 found_count = 0;
			for (u32 i = 0; i < v.vcount; ++i)
			{
				const u8* src = vb.Vertex(v.vbase + i);
				Fvector p;
				memcpy(&p, src + vb.position, sizeof(p));
				Fvector n = sgi::GeomNormal(src + vb.normal);
				n.normalize_safe();
				sgi::PackPoint(range.bounds, p, range.points[i].point);
				range.points[i].normal = sgi::PackNormal8(n);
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
								covered[j] = 1;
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
					continue;
				const Stored& s = stored[best];
				range.lights[i] = left[s.range].lights[s.index];
				found[i] = 1;
				found_count++;
				tally[s.range]++;
			}
			if (!found_count)
			{
				all_unlit(v);
				continue;
			}
			u32 dominant = 0, most = 0;
			for (const auto& t : tally)
				if (t.second > most)
				{
					most = t.second;
					dominant = t.first;
				}
			range.outdoor = left[dominant].outdoor;
			if (found_count < v.vcount)
			{
				if (!range.outdoor)
				{
					all_unlit(v);
					continue;
				}
				for (u32 i = 0; i < v.vcount; ++i)
					if (!found[i])
						add(unlit_cells, position(v, i));
				r.partial++;
				r.vertices_vanilla += v.vcount - found_count;
				r.found.emplace((u64(v.vb) << 32) | v.vbase, std::move(found));
			}
			for (const auto& t : tally)
				used[t.first] = 1;
			range.visual = v.index;
			range.vb = v.vb;
			range.base = v.vbase;
			claimed.insert((u64(v.vb) << 32) | v.vbase);
			out.push_back(std::move(range));
			r.visuals++;
		}
		for (u32 j = 0; j < stored.size(); ++j)
			if (!covered[j])
				add(gone_cells, stored[j].p);
		flush();
	}

	// The loaded level as the scene matching reads it.
	struct LoadedLevel
	{
		sgi::LevelGeometry g;
		xr_vector<sgi::ShaderMap> shader_maps;
		xr_vector<sgi::VisualKey> keys;
		xr_vector<sgi::MapKey> map_keys;
		// Per key, the loaded visuals carrying it, one per vertex buffer range, in visual order.
		std::unordered_map<u64, xr_vector<const sgi::GeomVisual*>> by_vertices, by_surface;
		xr_vector<u8> indoor; // per visual: in a sector other than the outdoor one
	};

	struct SceneCounts
	{
		u32 ranges_before = 0, ranges_keyed = 0, ranges_moved = 0, ranges_partial = 0, ranges_gave = 0;
		u64 vertices_vanilla = 0;
		u32 cells_unlit = 0; // geometry cells in d's boxes with loaded vertex-lit vertices left without light
		u32 meshes_before = 0, meshes_stale = 0;
		u32 maps_kept = 0, maps_moved = 0;
		u64 texels_stored = 0; // of the maps whose texels move
		u64 texels_moved = 0, texels_unmatched = 0;
	};

	// d's vertex ranges, collapsed chart meshes and texel maps applied to the loaded level, by key or else by position;
	// source names d's file. The stored ranges that light nothing and the loaded vertex-lit visuals in d's boxes left
	// without light go to unmatched. same gets the geometry cells (GEOM_CELL, cell_key) whose loaded surfaces the bake
	// sees are d's: each kept its lightmap's key, found its vertex light, or met its stored texel points within
	// MATCH_EXACT; and where no stored texel point or collapsed chart mesh is left over without a loaded surface.
	void match_scene(const LoadedLevel& lv, sgi::Data& d, LPCSTR source, xr_vector<sgi::Change>& unmatched,
	                 SceneCounts& c, xr_vector<u64>& same)
	{
		const sgi::LevelGeometry& g = lv.g;
		const xr_vector<sgi::ShaderMap>& shader_maps = lv.shader_maps;
		const xr_vector<sgi::MapKey>& map_keys = lv.map_keys;
		const xr_vector<Fbox> boxes = sgi::BakedBoxes(d);
		auto in_boxes = [&](const Fvector& p)
		{
			for (const Fbox& b : boxes)
				if (b.contains(p))
					return true;
			return false;
		};

		// Vertex ranges.
		c.ranges_before = u32(d.vertices.size());
		xr_vector<sgi::VertexRange> ranges, left;
		std::unordered_map<u64, u32> used;
		std::unordered_set<u64> claimed;
		for (sgi::VertexRange& r : d.vertices)
		{
			const auto it = lv.by_vertices.find(r.key);
			u32& next = used[r.key];
			if (it == lv.by_vertices.end() || next >= it->second.size() || it->second[next]->vcount != r.lights.size())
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
		c.ranges_keyed = u32(ranges.size());
		xr_vector<u8> left_used;
		Remap rm;
		remap_vertices(g, lv.keys, shader_maps, left, claimed, ranges, left_used, rm);
		c.ranges_moved = rm.visuals;
		c.ranges_partial = rm.partial;
		c.vertices_vanilla = rm.vertices_vanilla;
		c.ranges_gave = u32(std::count(left_used.begin(), left_used.end(), u8(1)));
		for (const Fbox& b : rm.gone)
			unmatched.push_back({b, sgi::CHANGE_RANGE});
		for (const Fbox& b : rm.unlit)
		{
			Fvector centre;
			b.getcenter(centre);
			if (!in_boxes(centre))
				continue;
			unmatched.push_back({b, sgi::CHANGE_VISUAL});
			c.cells_unlit++;
		}
		d.vertices.swap(ranges);

		// Collapsed chart meshes: of a changed visual too, with no visual; the mark pass draws a mesh only where the
		// depth buffer holds its surface.
		c.meshes_before = u32(d.collapsed.size());
		for (sgi::CollapsedMesh& m : d.collapsed)
		{
			const auto it = lv.by_surface.find(m.key);
			m.visual = it != lv.by_surface.end() ? it->second.front()->index : u32(-1);
			c.meshes_stale += it == lv.by_surface.end() ? 1 : 0;
		}

		std::unordered_map<u64, u8> evidence; // geometry cell -> CELL_SAME | CELL_CHANGED
		auto geom_cell = [](const Fvector& p)
		{
			return cell_key(iFloor(p.x / sgi::GEOM_CELL), iFloor(p.y / sgi::GEOM_CELL), iFloor(p.z / sgi::GEOM_CELL));
		};
		xr_vector<u32> tri_first(g.visuals.size() + 1, 0); // per visual of g: its first triangle in tri_mark
		for (u32 i = 0; i < g.visuals.size(); ++i)
			tri_first[i + 1] = tri_first[i] + g.visuals[i].icount / 3;
		xr_vector<u8> tri_mark(tri_first.back(), 0); // TRI_EXACT, TRI_INEXACT
		std::unordered_set<const char*> kept_maps, moved_maps; // shared_str storage

		// Texel maps: unchanged ones apply by index; the texels of the others are moved to the loaded level's texels
		// whose surface lies at their points.
		xr_vector<sgi::TexelMap> old;
		old.swap(d.texels);
		Pool pool;
		xr_vector<u8> pool_base;
		for (u32 k = 0; k < old.size(); ++k)
		{
			sgi::TexelMap& m = old[k];
			const sgi::MapKey* mk = sgi::FindMapKey(map_keys, m.name);
			if (mk && mk->key == m.key)
			{
				kept_maps.insert(mk->name.c_str());
				d.texels.push_back(std::move(m));
				c.maps_kept++;
				continue;
			}
			c.texels_stored += m.texels.size();
			const bool base = strncmp(m.name.c_str(), "lmap#", 5) != 0;
			for (u32 i = 0; i < m.texels.size(); ++i)
			{
				const sgi::TexelLight& t = m.texels[i];
				pool.points.push_back({sgi::UnpackPoint(m.bounds, t.point), sgi::UnpackNormal8(t.normal), k, i});
				pool_base.push_back(base ? 1 : 0);
			}
		}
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
				xr_vector<u32> used; // the pool points its texels took
			};
			xr_vector<Target> targets;
			std::unordered_map<const char*, u32> target_of; // map name (shared_str storage) -> targets
			for (const sgi::MapKey& mk : map_keys)
			{
				bool kept = false;
				for (const sgi::TexelMap& m : d.texels)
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
					Msg("! SGI: lightmap %s: no readable DDS file of at most 2^24 texels; its baked texels are left "
					    "out",
					    mk.name.c_str());
					continue;
				}
				target_of[mk.name.c_str()] = u32(targets.size());
				moved_maps.insert(mk.name.c_str());
				targets.emplace_back();
				targets.back().key = &mk;
				targets.back().width = width;
				targets.back().height = height;
			}
			// Their outdoor triangles in the bake's order (visuals, then triangles), as its ReadGeometry and
			// OutdoorTexels take them; debris cannot be told here, alpha-tested texels count as opaque.
			struct Tri
			{
				Fvector p[3];
				Fvector2 uv[3];
				Fvector n;
				float reach; // one texel's world size
				int cls;
				u32 target;
				u32 global; // into tri_mark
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
				if (it == target_of.end() || v.index >= lv.indoor.size() || lv.indoor[v.index])
					continue;
				Target& tg = targets[it->second];
				const sgi::GeomVB& vb = g.vbs[v.vb];
				const u16* idx = g.ibs[v.ib].data + v.ibase;
				for (u32 t = 0; t + 2 < v.icount; t += 3)
				{
					Tri tri;
					tri.global = tri_first[u32(&v - g.visuals.data())] + t / 3;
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
				// The bake's rules: the upper copy of a two-sided surface owns the texels both read (on a colour map
				// always), colour-map UVs inside the map.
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
							inside = inside && tri.uv[k].x >= 0.f && tri.uv[k].y >= 0.f &&
								tri.uv[k].x <= float(tg.width) && tri.uv[k].y <= float(tg.height);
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
				// Per triangle: a texel of it met its stored point, its layout is the bake's.
				xr_vector<u8> exact_tri(list.size(), 0);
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
							tri_mark[tris[list[c.tri]].global] |= TRI_EXACT;
						}
					}
					if (value[ot.texel] == u32(-1))
						for (u32 k = 0; k < ot.count; ++k)
							tri_mark[tris[list[points[ot.first + k].tri]].global] |= TRI_INEXACT;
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
					tg.used.push_back(value[t]);
				}
			});
			c.texels_unmatched = unmatched_total;
			for (Target& tg : targets)
			{
				sgi::TexelMap& out = tg.out;
				if (out.texels.empty())
					continue;
				c.texels_moved += out.texels.size();
				c.maps_moved++;
				Msg("* SGI: lightmap %s differs from %s's; %u baked texels moved to its surfaces", out.name.c_str(),
				    source, u32(out.texels.size()));
				d.texels.push_back(std::move(out));
			}

			// Stored texel points no loaded texel took and no loaded triangle passes within MATCH_PLANE of: their
			// surface is gone.
			xr_vector<u8> pool_used(pool.points.size(), 0);
			for (const Target& tg : targets)
				for (u32 j : tg.used)
					pool_used[j] = 1;
			std::unordered_map<u64, xr_vector<u32>> tri_grid; // cell of GONE_CELL -> tris
			auto tri_cells = [&](const Fbox& b, auto f)
			{
				for (int z = iFloor(b.min.z / GONE_CELL); z <= iFloor(b.max.z / GONE_CELL); ++z)
					for (int y = iFloor(b.min.y / GONE_CELL); y <= iFloor(b.max.y / GONE_CELL); ++y)
						for (int x = iFloor(b.min.x / GONE_CELL); x <= iFloor(b.max.x / GONE_CELL); ++x)
							f(cell_key(x, y, z));
			};
			if (std::find(pool_used.begin(), pool_used.end(), u8(0)) != pool_used.end())
				for (u32 i = 0; i < tris.size(); ++i)
				{
					Fbox b;
					b.set(tris[i].p[0], tris[i].p[0]);
					b.modify(tris[i].p[1]);
					b.modify(tris[i].p[2]);
					b.grow(MATCH_PLANE);
					tri_cells(b, [&](u64 key) { tri_grid[key].push_back(i); });
				}
			for (u32 j = 0; j < pool.points.size(); ++j)
			{
				if (pool_used[j])
					continue;
				const Fvector& p = pool.points[j].p;
				const auto it = tri_grid.find(
				    cell_key(iFloor(p.x / GONE_CELL), iFloor(p.y / GONE_CELL), iFloor(p.z / GONE_CELL)));
				bool lies = false;
				if (it != tri_grid.end())
					for (u32 i : it->second)
						if ((lies = point_triangle(p, tris[i].p) <= MATCH_PLANE))
							break;
				if (!lies)
					evidence[geom_cell(p)] |= CELL_CHANGED;
			}
		}

		// The loaded triangles the bake sees, as GeometryCells puts them in cells.
		for (u32 vi = 0; vi < g.visuals.size(); ++vi)
		{
			const sgi::GeomVisual& v = g.visuals[vi];
			if (v.shader >= shader_maps.size() || shader_maps[v.shader].cls == sgi::SHADER_SKIP)
				continue;
			const sgi::ShaderMap& sm = shader_maps[v.shader];
			u8 whole = 0; // CELL_SAME or CELL_CHANGED for all of its triangles, 0: by their tri_mark or lit
			const xr_vector<u8>* lit = nullptr; // a partly lit vertex-lit visual's Remap::found
			if (sm.no_samples)
				whole = CELL_CHANGED;
			else if (sm.name.size())
			{
				const bool indoor = v.index < lv.indoor.size() && lv.indoor[v.index];
				if (kept_maps.count(sm.name.c_str()))
					whole = CELL_SAME;
				else if (indoor || !moved_maps.count(sm.name.c_str()))
					whole = CELL_CHANGED;
			}
			else if (!lv.keys[v.index].vertices || !claimed.count((u64(v.vb) << 32) | v.vbase))
				whole = CELL_CHANGED;
			else
			{
				const auto part = rm.found.find((u64(v.vb) << 32) | v.vbase);
				lit = part != rm.found.end() ? &part->second : nullptr;
				whole = lit ? u8(0) : CELL_SAME;
			}
			const sgi::GeomVB& vb = g.vbs[v.vb];
			const u16* idx = g.ibs[v.ib].data + v.ibase;
			for (u32 t = 0; t + 2 < v.icount; t += 3)
			{
				Fvector p[3];
				bool ok = true;
				for (u32 k = 0; k < 3 && ok; ++k)
				{
					ok = idx[t + k] < v.vcount;
					if (ok)
						memcpy(&p[k], vb.Vertex(v.vbase + idx[t + k]) + vb.position, sizeof(Fvector));
				}
				if (!ok)
					continue;
				const u8 mark = tri_mark[tri_first[vi] + t / 3];
				u8 e = whole ? whole : (mark & TRI_INEXACT) ? CELL_CHANGED : (mark & TRI_EXACT) ? CELL_SAME : u8(0);
				if (lit)
					e = (*lit)[idx[t]] && (*lit)[idx[t + 1]] && (*lit)[idx[t + 2]] ? CELL_SAME : CELL_CHANGED;
				if (!e)
					continue;
				Fvector centre;
				centre.add(p[0], p[1]).add(p[2]).div(3.f);
				evidence[geom_cell(centre)] |= e;
			}
		}
		for (const Fbox& b : rm.gone)
		{
			Fvector centre;
			b.getcenter(centre);
			evidence[geom_cell(centre)] |= CELL_CHANGED;
		}
		for (const sgi::CollapsedMesh& m : d.collapsed)
			if (m.visual == u32(-1))
				for (const Fvector& p : m.positions)
					evidence[geom_cell(p)] |= CELL_CHANGED;
		for (const auto& e : evidence)
			if (e.second == CELL_SAME)
				same.push_back(e.first);
		std::sort(same.begin(), same.end());
	}
}

bool CSgi::MatchLevel()
{
	CTimerBase timer;
	timer.Start();
	IReader *level, *geom;
	if (!OpenLevelFiles(level, geom))
		return false;
	LoadedLevel lv;
	const sgi::LevelGeometry& g = lv.g;
	if (!lv.g.Read(level, geom))
	{
		FS.r_close(level);
		FS.r_close(geom);
		return false;
	}
	lv.shader_maps = sgi::ShaderMaps(level, m_files_only ? *m_file_shaders : RImplementation.Shaders);
	if (m_files_only)
		lv.indoor = m_file_indoor;
	else
	{
		lv.indoor.assign(RImplementation.Visuals.size(), 0);
		for (u32 i = 0; i < lv.indoor.size(); ++i)
			lv.indoor[i] = RImplementation.Visuals[i] && RImplementation.Visuals[i]->sgi_indoor;
	}
	sgi::LevelKeys(g, lv.shader_maps, lv.keys, lv.map_keys);
	for (const sgi::GeomVisual& v : g.visuals)
	{
		const sgi::VisualKey& key = lv.keys[v.index];
		if (key.vertices)
		{
			xr_vector<const sgi::GeomVisual*>& list = lv.by_vertices[key.vertices];
			bool shared = false;
			for (const sgi::GeomVisual* o : list)
				shared = shared || (o->vb == v.vb && o->vbase == v.vbase);
			if (!shared)
				list.push_back(&v);
		}
		if (key.surface)
			lv.by_surface[key.surface].push_back(&v);
	}

	sgi::GeometryCells(g, sgi::GEOM_CELL, m_level_cells);
	m_level_cells_read = true;
	if (!m_data.boxes.empty() && m_data.geometry.cell != sgi::GEOM_CELL)
		Msg("! SGI: level.sgi has no geometry cells of %.1f m; changes of the level's geometry since the bake are not "
		    "reported",
		    sgi::GEOM_CELL);

	SceneCounts sc;
	match_scene(lv, m_data, sgi::FileName(sgi::FILE_SCENE), m_unmatched, sc, m_same_cells);

	// Tree placements: per loaded tree-type visual the light of the first baked placement that holds: of its key; of
	// the same tree with its model rebuilt (its shape at its origin, its box within TREE_SAME_BOX); else the one at its
	// origin or the nearest within TREE_REACH whose box is the most alike (another tree). A baked placement lights one
	// loaded visual by the first two, several by the last; placements baked on their model's bytes go by the first two.
	xr_vector<u64> tree_keys;
	xr_vector<sgi::TreeRange> tree_ranges;
	xr_vector<sgi::TreePlace> tree_places;
	sgi::TreeKeys(level, g, tree_keys, &tree_ranges, &tree_places);
	enum : u8
	{
		TREE_NONE,
		TREE_KEY,
		TREE_SAME,
		TREE_AT_SPOT,
		TREE_NEARBY,
		TREE_HOWS
	};
	const xr_vector<sgi::TreeLight>& baked = m_data.trees;
	const u32 trees_before = u32(baked.size());
	xr_vector<u32> tree_from(tree_keys.size(), u32(-1));
	xr_vector<u8> tree_how(tree_keys.size(), TREE_NONE);
	xr_vector<u8> baked_used(baked.size(), 0);
	{
		std::unordered_map<u64, xr_vector<u32>> by_key; // key -> baked placements, in file order
		for (u32 b = 0; b < baked.size(); ++b)
			by_key[baked[b].key].push_back(b);
		std::unordered_map<u64, u32> next;
		for (u32 i = 0; i < tree_keys.size(); ++i)
		{
			if (!tree_keys[i])
				continue;
			const auto it = by_key.find(tree_keys[i]);
			u32& n = next[tree_keys[i]];
			if (it == by_key.end() || n >= it->second.size())
				continue;
			tree_from[i] = it->second[n++];
			tree_how[i] = TREE_KEY;
			baked_used[tree_from[i]] = 1;
		}
	}
	{
		auto cell_key = [](int x, int y, int z)
		{ return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF); };
		std::unordered_map<u64, xr_vector<u32>> grid; // cell of TREE_REACH -> baked placements with their origin in it
		for (u32 b = 0; b < baked.size(); ++b)
		{
			const Fvector& o = baked[b].origin;
			grid[cell_key(iFloor(o.x / TREE_REACH), iFloor(o.y / TREE_REACH), iFloor(o.z / TREE_REACH))].push_back(b);
		}
		// Calls f(b, distance) for the baked placements whose origin lies within TREE_REACH of p's.
		auto within_reach = [&](const sgi::TreePlace& p, auto f)
		{
			const int cx = iFloor(p.origin.x / TREE_REACH), cy = iFloor(p.origin.y / TREE_REACH),
			          cz = iFloor(p.origin.z / TREE_REACH);
			for (int dx = -1; dx <= 1; ++dx)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dz = -1; dz <= 1; ++dz)
					{
						const auto it = grid.find(cell_key(cx + dx, cy + dy, cz + dz));
						if (it == grid.end())
							continue;
						for (const u32 b : it->second)
						{
							const float distance = baked[b].origin.distance_to(p.origin);
							if (distance <= TREE_REACH)
								f(b, distance);
						}
					}
		};
		auto box_apart = [](const Fbox& a, const Fbox& b)
		{
			float d = 0.f;
			for (u32 k = 0; k < 3; ++k)
				d = _max(d, _max(_abs((&a.min.x)[k] - (&b.min.x)[k]), _abs((&a.max.x)[k] - (&b.max.x)[k])));
			return d;
		};
		for (u32 i = 0; i < tree_keys.size(); ++i)
		{
			if (tree_how[i] != TREE_NONE || !tree_keys[i])
				continue;
			const sgi::TreePlace& p = tree_places[i];
			u32 best = u32(-1);
			float best_distance = flt_max;
			within_reach(p,
			             [&](u32 b, float distance)
			             {
				             if (!baked_used[b] && baked[b].shape == tree_ranges[i].shape && distance <= TREE_SPOT &&
				                 distance < best_distance && box_apart(baked[b].box, p.box) <= TREE_SAME_BOX)
				             {
					             best = b;
					             best_distance = distance;
				             }
			             });
			if (best == u32(-1))
				continue;
			tree_from[i] = best;
			tree_how[i] = TREE_SAME;
			baked_used[best] = 1;
		}
		const xr_vector<u64>& binned = m_data.tree_model_placements;
		for (u32 i = 0; i < tree_keys.size(); ++i)
		{
			if (tree_how[i] != TREE_NONE || !tree_keys[i])
				continue;
			const sgi::TreePlace& p = tree_places[i];
			Fvector centre, size;
			p.box.getcenter(centre);
			p.box.getsize(size);
			u32 best = u32(-1);
			float best_cost = flt_max, best_distance = 0.f;
			within_reach(p,
			             [&](u32 b, float distance)
			             {
				             if (std::binary_search(binned.begin(), binned.end(), baked[b].key))
					             return;
				             Fvector c, s;
				             baked[b].box.getcenter(c);
				             baked[b].box.getsize(s);
				             const float cost = distance + c.distance_to(centre) + s.distance_to(size);
				             if (cost < best_cost)
				             {
					             best = b;
					             best_cost = cost;
					             best_distance = distance;
				             }
			             });
			if (best == u32(-1))
				continue;
			tree_from[i] = best;
			tree_how[i] = best_distance <= TREE_SPOT ? TREE_AT_SPOT : TREE_NEARBY;
			baked_used[best] = 1;
		}
	}
	const bool trees_file = m_data.part[sgi::FILE_TREES].present;
	u32 tree_count[TREE_HOWS] = {};
	xr_vector<sgi::Change> tree_diffs;
	xr_vector<sgi::TreeLight> trees;
	for (u32 i = 0; i < tree_keys.size(); ++i)
	{
		if (!tree_keys[i])
			continue;
		tree_count[tree_how[i]]++;
		if (tree_how[i] == TREE_AT_SPOT)
			tree_diffs.push_back({tree_places[i].box, sgi::CHANGE_TREE_AT_SPOT});
		else if (tree_how[i] == TREE_NEARBY)
			tree_diffs.push_back({tree_places[i].box, sgi::CHANGE_TREE_NEARBY});
		else if (tree_how[i] == TREE_NONE && trees_file)
			tree_diffs.push_back({tree_places[i].box, sgi::CHANGE_TREE_UNLIT});
		if (tree_how[i] == TREE_NONE)
			continue;
		trees.push_back(baked[tree_from[i]]);
		trees.back().visual = i;
	}
	m_tree_unmatched = u32(std::count(baked_used.begin(), baked_used.end(), u8(0)));
	m_tree_differ = tree_count[TREE_AT_SPOT] + tree_count[TREE_NEARBY];
	m_tree_unlit = trees_file ? tree_count[TREE_NONE] : 0;
	m_data.trees.swap(trees);

	m_tree_ranges.swap(tree_ranges);

	// Patches in name order, then this session's, each merged in its boxes whose geometry cells fit the loaded level at
	// least as well as m_data's there.
	FS_FileSet patch_files;
	FS.file_list(patch_files, "$level$", FS_ListFiles | FS_RootOnly, sgi::PATCH_FILES);
	xr_vector<xr_string> patch_paths;
	for (const FS_File& f : patch_files)
		if (!SessionFile(f.name.c_str()))
		{
			string_path fn;
			FS.update_path(fn, "$level$", f.name.c_str());
			patch_paths.push_back(fn);
		}
	for (const xr_string& path : m_session_files)
		if (strstr(path.c_str(), sgi::PATCH_PREFIX))
			patch_paths.push_back(path);
	for (const xr_string& path : patch_paths)
	{
		LPCSTR fn = path.c_str();
		LPCSTR slash = strrchr(fn, '\\');
		LPCSTR name = slash ? slash + 1 : fn;
		IReader* r = FS.r_open(fn);
		if (!r)
		{
			Msg("! SGI: cannot open %s", fn);
			continue;
		}
		sgi::Data patch;
		const bool loaded = patch.Load(sgi::FILE_PATCH, *r, fn);
		FS.r_close(r);
		if (!loaded)
			continue;
		const sgi::Provenance &P = patch.Scene(), &S = m_data.Scene();
		if (patch.spacing != m_data.spacing || !(P.encoding == S.encoding))
		{
			Msg("! SGI: %s has another lattice spacing or encoding than %s; left out", name,
			    sgi::FileName(sgi::FILE_SCENE));
			continue;
		}
		if (patch.geometry.cell != sgi::GEOM_CELL)
		{
			Msg("! SGI: %s has no geometry cells of %.1f m; left out", name, sgi::GEOM_CELL);
			continue;
		}
		if (P.scene_baked_at != S.baked_at)
			Msg("~ SGI: %s was baked on another bake of %s; it applies as it is", name, sgi::FileName(sgi::FILE_SCENE));
		const bool scene_cells = m_data.geometry.cell == sgi::GEOM_CELL;
		const float B = float(sgi::BRICK_DIM) * patch.spacing;
		xr_vector<sgi::BrickRange> fit;
		u32 cells_changed = 0;
		for (const sgi::BrickRange& br : patch.boxes)
		{
			Fbox b;
			b.set(float(br.lo.x) * B, float(br.lo.y) * B, float(br.lo.z) * B, float(br.hi.x + 1) * B,
			      float(br.hi.y + 1) * B, float(br.hi.z + 1) * B);
			const xr_vector<Fbox> one(1, b);
			xr_vector<sgi::Change> theirs, mine;
			sgi::DiffCells(patch.geometry, m_level_cells, one, theirs);
			if (scene_cells)
				sgi::DiffCells(m_data.geometry, m_level_cells, one, mine);
			if (scene_cells && theirs.size() > mine.size())
				continue;
			fit.push_back(br);
			cells_changed += u32(theirs.size());
		}
		if (fit.empty())
		{
			Msg("* SGI: %s: none of its %u boxes fits the loaded level as well as %s; left out", name,
			    u32(patch.boxes.size()), sgi::FileName(sgi::FILE_SCENE));
			continue;
		}
		SceneCounts pc;
		xr_vector<sgi::Change> unmatched;
		xr_vector<u64> same;
		match_scene(lv, patch, name, unmatched, pc, same);
		const sgi::BoxSet in_fit(fit, patch.spacing);
		auto cell_in_fit = [&](u64 key)
		{
			auto axis = [](u64 bits) { return int(u32(bits & 0x1FFFFF) << 11) >> 11; };
			Ivector3 c;
			c.set(axis(key >> 42), axis(key >> 21), axis(key));
			return in_fit.Cell(c, sgi::GEOM_CELL);
		};
		m_same_cells.erase(std::remove_if(m_same_cells.begin(), m_same_cells.end(), cell_in_fit), m_same_cells.end());
		for (u64 key : same)
			if (cell_in_fit(key))
				m_same_cells.push_back(key);
		std::sort(m_same_cells.begin(), m_same_cells.end());
		auto cell_of = [](const Fbox& box)
		{
			Fvector c;
			box.getcenter(c);
			return cell_key(iFloor(c.x / sgi::GEOM_CELL), iFloor(c.y / sgi::GEOM_CELL), iFloor(c.z / sgi::GEOM_CELL));
		};
		std::unordered_set<u64> patch_unlit; // cells where the patch too leaves loaded vertex-lit vertices unlit
		for (const sgi::Change& ch : unmatched)
			if (ch.kind == sgi::CHANGE_VISUAL)
				patch_unlit.insert(cell_of(ch.box));
		auto covered = [&](const sgi::Change& ch)
		{
			return in_fit.Point(ch.box.min) && in_fit.Point(ch.box.max) &&
				!(ch.kind == sgi::CHANGE_VISUAL && patch_unlit.count(cell_of(ch.box)));
		};
		m_unmatched.erase(std::remove_if(m_unmatched.begin(), m_unmatched.end(), covered), m_unmatched.end());
		for (const sgi::Change& ch : unmatched)
		{
			Fvector centre;
			ch.box.getcenter(centre);
			if (ch.kind == sgi::CHANGE_RANGE && in_fit.Point(centre))
				m_unmatched.push_back(ch);
		}
		const u32 boxes_total = u32(patch.boxes.size());
		sgi::Merge(m_data, patch, fit);
		m_patches.push_back({name, fit});
		Msg("* SGI: %s: %u of its %u boxes fit the loaded level (%u geometry cells in them differ from its bake) and "
		    "take its light: vertex ranges %u of %u matched, %u more visuals lit from their vertex positions; "
		    "lightmaps %u unchanged, %u changed",
		    name, u32(fit.size()), boxes_total, cells_changed, pc.ranges_keyed, pc.ranges_before, pc.ranges_moved,
		    pc.maps_kept, pc.maps_moved);
	}

	FS.r_close(level);
	FS.r_close(geom);

	Msg("* SGI: the baked files against the loaded level (%u ms): vertex ranges %u of %u matched, %u more visuals lit "
	    "from their vertex positions (%u of them in part: %llu vertices vanilla), vertex-lit vertices left vanilla in "
	    "%u cells of the baked boxes; collapsed chart meshes %u of %u, the others of changed visuals drawn where their "
	    "surface still lies; lightmaps %u unchanged, %u changed: their %llu baked texels moved by position onto %llu "
	    "texels of the loaded ones",
	    timer.GetElapsed_ms(), sc.ranges_keyed, sc.ranges_before, sc.ranges_moved, sc.ranges_partial,
	    sc.vertices_vanilla, sc.cells_unlit, sc.meshes_before - sc.meshes_stale, sc.meshes_before, sc.maps_kept,
	    sc.maps_moved, sc.texels_stored, sc.texels_moved);
	if (sc.ranges_moved)
		Msg("* SGI: %u stored vertex ranges of changed visuals gave their light by vertex position", sc.ranges_gave);
	if (trees_file)
		Msg("* SGI: tree placements of the level against %s's %u: %u as baked, %u the same trees with their model "
		    "rebuilt, %u lit from another tree baked at their spot, %u from the nearest baked within %.0f m, %u "
		    "without baked light (vanilla); %u baked ones light none",
		    sgi::FileName(sgi::FILE_TREES), trees_before, tree_count[TREE_KEY], tree_count[TREE_SAME],
		    tree_count[TREE_AT_SPOT], tree_count[TREE_NEARBY], TREE_REACH, tree_count[TREE_NONE], m_tree_unmatched);
	if (!tree_diffs.empty())
	{
		xr_vector<sgi::ChangePlace> places;
		sgi::ClusterChanges(tree_diffs, CLUSTER_CELL, places);
		Msg("! SGI: the level's trees differ from %s's at %u places; their light and the shade they cast are the baked "
		    "trees' there or nearby, or vanilla; r__sgi_bake_trees bakes the loaded ones:",
		    sgi::FileName(sgi::FILE_TREES), u32(places.size()));
		for (u32 i = 0; i < places.size() && i < CLUSTER_LINES; ++i)
		{
			Fvector c;
			places[i].bounds.getcenter(c);
			Msg("!   around %.1f %.1f %.1f: %s", c.x, c.y, c.z, sgi::DescribeChanges(places[i].count).c_str());
		}
		if (places.size() > CLUSTER_LINES)
			Msg("!   and %u more places", u32(places.size()) - CLUSTER_LINES);
	}
	if (sc.maps_moved)
		Msg("* SGI: moving the texels left %llu covered texels in the baked boxes without baked light",
		    sc.texels_unmatched);
	if (m_data.geometry.cell == sgi::GEOM_CELL)
	{
		xr_vector<sgi::Change> cells;
		sgi::DiffCells(m_data.geometry, m_level_cells, sgi::BakedBoxes(m_data), cells);
		const u32 same = u32(std::count_if(cells.begin(), cells.end(),
		                                   [&](const sgi::Change& ch) { return same_cell(m_same_cells, ch); }));
		if (same)
			Msg("* SGI: %u of %u cells of changed geometry count as unchanged: every surface in them the bake sees "
			    "kept its lightmap, its vertex light or its baked texel points within %.0f mm, and no baked one is "
			    "gone",
			    same, u32(std::count_if(cells.begin(), cells.end(),
			                            [](const sgi::Change& ch) { return ch.kind == sgi::CHANGE_CELL; })),
			    MATCH_EXACT * 1000.f);
	}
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
	auto same = [&](const sgi::Change& ch) { return same_cell(m_same_cells, ch); };
	out.erase(std::remove_if(out.begin(), out.end(), same), out.end());
	out.insert(out.end(), m_unmatched.begin(), m_unmatched.end());
}

void CSgi::SetShade(bool on)
{
	if (on == m_shade_on)
		return;
	if (!on)
	{
		CTimerBase timer;
		timer.Start();
		if (LoadData())
			Msg("* SGI: tree shade off: the baked files read again (%u ms)", timer.GetElapsed_ms());
		return;
	}
	m_shade_on = true;
	m_shade_texels = m_shade_vertices = m_shade_collapsed = m_shade_samples = m_shade_indoor = 0;
	const sgi::ShadeGrid& grid = m_data.shade;
	const sgi::ShadeIndex index(grid);
	const sgi::ShadeIndex indoor_index(m_data.shade_indoor);
	const bool indoor = m_data.Scene().params.Find(sgi::PARAM_INDOOR_BARE) && indoor_index.Valid();
	if (!index.Valid() && !indoor)
		return;
	// ShadeIndex caches its last block: one copy per worker thread.
	const u32 slots = _max(1u, std::thread::hardware_concurrency());
	xr_vector<sgi::ShadeIndex> indexes(slots, index), indoor_indexes(slots, indoor_index);
	struct Counts
	{
		u32 texels, vertices, collapsed, samples, indoor;
	};
	xr_vector<Counts> counts(slots, Counts{});
	auto change = [&](u32 thread, const Fvector& p, const Fvector& n, float& sky, float sun[sgi::SUN_HOURS])
	{ return index.Valid() && indexes[thread].Change(p, n, sky, sun); };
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
	for (sgi::TexelMap& map : m_data.texels)
	{
		parallel_for(u32(map.texels.size()), 4096, [&](u32 i, u32 thread)
		{
			sgi::TexelLight& t = map.texels[i];
			float sky, sun[sgi::SUN_HOURS];
			if (!((t.info >> 16) & 0xFF) ||
			    !change(thread, sgi::UnpackPoint(map.bounds, t.point), sgi::UnpackNormal8(t.normal), sky, sun))
				return;
			const float v = sgi::HalfToFloat(u16(t.info)) * sky;
			t.info = (t.info & 0xFFFF0000u) | u32(sgi::FloatToHalf(v));
			scale_sun(t.sun, t.info, sun);
			counts[thread].texels++;
		});
	}
	parallel_for(u32(m_data.vertices.size()), 1, [&](u32 r, u32 thread)
	{
		sgi::VertexRange& range = m_data.vertices[r];
		if (range.points.size() != range.lights.size() || (!range.outdoor && !indoor))
			return;
		for (u32 i = 0; i < range.lights.size(); ++i)
		{
			sgi::VertexLight& l = range.lights[i];
			const sgi::VertexPoint& p = range.points[i];
			float sky, sun[sgi::SUN_HOURS];
			if (range.outdoor ? !(l.info & 0xFF) : (l.info & sgi::INFO_HIDDEN) != 0)
				continue;
			const Fvector at = sgi::UnpackPoint(range.bounds, p.point), n = sgi::UnpackNormal8(p.normal);
			if (!(range.outdoor ? change(thread, at, n, sky, sun) : indoor_indexes[thread].Change(at, n, sky, sun)))
				continue;
			l.sky *= sky;
			scale_sun(l.sun, l.info, sun);
			(range.outdoor ? counts[thread].vertices : counts[thread].indoor)++;
		}
	});
	parallel_for(u32(m_data.collapsed.size()), 1, [&](u32 c, u32 thread)
	{
		sgi::CollapsedMesh& mesh = m_data.collapsed[c];
		if (mesh.normals.size() != mesh.positions.size() || mesh.lights.size() != mesh.positions.size())
			return;
		for (u32 i = 0; i < mesh.positions.size(); ++i)
		{
			sgi::VertexLight& l = mesh.lights[i];
			float sky, sun[sgi::SUN_HOURS];
			if (!(l.info & 0xFF) || !change(thread, mesh.positions[i], sgi::UnpackNormal8(mesh.normals[i]), sky, sun))
				continue;
			l.sky *= sky;
			scale_sun(l.sun, l.info, sun);
			counts[thread].collapsed++;
		}
	});
	const float spacing = m_data.spacing;
	const int B = int(sgi::BRICK_DIM);
	parallel_for(u32(m_data.bricks.size()), 64, [&](u32 b, u32 thread)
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
				if (!(bare ? change(thread, q, n, sky, sun) : indoor_indexes[thread].Change(q, n, sky, sun)))
					continue;
				float L[4];
				sgi::UnpackSky(s.light, L);
				for (u32 j = 0; j < 2; ++j)
					s.light[j] = u32(sgi::FloatToHalf(L[j * 2] * sky)) | (u32(sgi::FloatToHalf(L[j * 2 + 1] * sky)) << 16);
				scale_sun(s.sun, s.info, sun);
				(bare ? counts[thread].samples : counts[thread].indoor)++;
			}
	});
	for (const Counts& c : counts)
	{
		m_shade_texels += c.texels;
		m_shade_vertices += c.vertices;
		m_shade_collapsed += c.collapsed;
		m_shade_samples += c.samples;
		m_shade_indoor += c.indoor;
	}
	Msg("* SGI: %s: tree shade of %u grid entries on %u texels, %u outdoor vertices, %u collapsed chart vertices, %u "
	    "lattice zone samples; of %u indoor grid entries on %u indoor lattice samples and vertices",
	    sgi::FileName(sgi::FILE_TREES), grid.Count(), m_shade_texels, m_shade_vertices, m_shade_collapsed,
	    m_shade_samples, m_data.shade_indoor.Count(), m_shade_indoor);
}
