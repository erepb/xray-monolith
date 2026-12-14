#include "stdafx.h"
#include "sgi_geometry.h"
#include "sgi_internal.h"

#include "../xrRender/Blender_tree.h"
#include "../xrRender/ResourceManager.h"
#include "../xrRender/blenders/Blender_CLSID.h"
#include "../xrRender/dxRenderDeviceRender.h"
#include "../../xrEngine/fmesh.h"
#include "../../xrEngine/xrLevel.h"

#include <algorithm>
#include <execution>
#include <unordered_map>

namespace sgi
{
	namespace
	{
		struct Hash
		{
			u64 h = 0xCBF29CE484222325ull;

			void add(u32 w) { h = (h ^ w) * 0x100000001B3ull; }
			void add(const u8* p, u32 bytes)
			{
				for (u32 i = 0; i + 4 <= bytes; i += 4)
				{
					u32 w;
					memcpy(&w, p + i, 4);
					add(w);
				}
			}
			u64 value() const
			{
				u64 x = h;
				x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
				x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
				x ^= x >> 31;
				return x ? x : 1;
			}
		};

		u64 mix(u64 v)
		{
			u64 x = v + 0x9E3779B97F4A7C15ull;
			x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
			x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
			return x ^ (x >> 31);
		}

		u32 uv_words(const GeomVB& vb, bool base_uv)
		{
			if (!base_uv)
				return vb.lightmap_uv >= 0 ? 1 : 0;
			if (vb.tc < 0)
				return 0;
			return vb.tc_type == D3DDECLTYPE_SHORT2 ? 1 : 2;
		}
	}

	bool LevelGeometry::Read(IReader* level, IReader* geom)
	{
		vbs.clear();
		ibs.clear();
		visuals.clear();
		visual_count = 0;

		IReader* fs = geom->open_chunk(fsL_VB);
		if (!fs)
		{
			Msg("! SGI: level.geom has no vertex buffers");
			return false;
		}
		vbs.resize(fs->r_u32());
		for (u32 i = 0; i < vbs.size(); ++i)
		{
			D3DVERTEXELEMENT9 dcl[MAXD3DDECLLENGTH + 1];
			u32 elements = 0;
			for (;;)
			{
				if (elements > MAXD3DDECLLENGTH || fs->elapsed() < int(sizeof(D3DVERTEXELEMENT9)))
				{
					Msg("! SGI: level.geom vertex buffer %u has a broken declaration", i);
					fs->close();
					return false;
				}
				fs->r(&dcl[elements], sizeof(D3DVERTEXELEMENT9));
				if (dcl[elements++].Stream == 0xFF)
					break;
			}
			GeomVB& vb = vbs[i];
			for (u32 e = 0; e + 1 < elements; ++e)
			{
				const D3DVERTEXELEMENT9& el = dcl[e];
				if (el.Usage == D3DDECLUSAGE_POSITION && el.UsageIndex == 0 && el.Type == D3DDECLTYPE_FLOAT3)
					vb.position = el.Offset;
				else if (el.Usage == D3DDECLUSAGE_NORMAL && el.UsageIndex == 0 && el.Type == D3DDECLTYPE_D3DCOLOR)
					vb.normal = el.Offset;
				else if (el.Usage == D3DDECLUSAGE_TEXCOORD && el.UsageIndex == 0 &&
					(el.Type == D3DDECLTYPE_FLOAT2 || el.Type == D3DDECLTYPE_SHORT2 || el.Type == D3DDECLTYPE_SHORT4))
				{
					vb.tc = el.Offset;
					vb.tc_type = el.Type;
				}
				else if (el.Usage == D3DDECLUSAGE_TANGENT && el.UsageIndex == 0 && el.Type == D3DDECLTYPE_D3DCOLOR)
					vb.tangent = el.Offset;
				else if (el.Usage == D3DDECLUSAGE_BINORMAL && el.UsageIndex == 0 && el.Type == D3DDECLTYPE_D3DCOLOR)
					vb.binormal = el.Offset;
				else if (el.Usage == D3DDECLUSAGE_TEXCOORD && el.UsageIndex == 1 && el.Type == D3DDECLTYPE_SHORT2)
					vb.lightmap_uv = el.Offset;
			}
			vb.stride = D3DXGetDeclVertexSize(dcl, 0);
			vb.count = fs->elapsed() >= 4 ? fs->r_u32() : 0;
			vb.data = (const u8*)fs->pointer();
			if (u64(vb.count) * vb.stride > u64(fs->elapsed()))
			{
				Msg("! SGI: level.geom vertex buffer %u is truncated", i);
				fs->close();
				return false;
			}
			fs->advance(int(vb.count * vb.stride));
		}
		fs->close();

		fs = geom->open_chunk(fsL_IB);
		if (!fs)
		{
			Msg("! SGI: level.geom has no index buffers");
			return false;
		}
		ibs.resize(fs->r_u32());
		for (u32 i = 0; i < ibs.size(); ++i)
		{
			GeomIB& ib = ibs[i];
			ib.count = fs->elapsed() >= 4 ? fs->r_u32() : 0;
			ib.data = (const u16*)fs->pointer();
			if (u64(ib.count) * 2 > u64(fs->elapsed()))
			{
				Msg("! SGI: level.geom index buffer %u is truncated", i);
				fs->close();
				return false;
			}
			fs->advance(int(ib.count * 2));
		}
		fs->close();

		IReader* list = level->open_chunk(fsL_VISUALS);
		if (!list)
		{
			Msg("! SGI: the level file has no visuals");
			return false;
		}
		for (u32 index = 0;; ++index)
		{
			IReader* chunk = list->open_chunk(index);
			if (!chunk)
				break;
			visual_count = index + 1;
			ogf_header H;
			if (!chunk->r_chunk_safe(OGF_HEADER, &H, sizeof(H)) || (H.type != MT_NORMAL && H.type != MT_PROGRESSIVE) ||
				!chunk->find_chunk(OGF_GCONTAINER))
			{
				chunk->close();
				continue;
			}
			GeomVisual v;
			v.index = index;
			v.shader = H.shader_id;
			v.vb = chunk->r_u32();
			v.vbase = chunk->r_u32();
			v.vcount = chunk->r_u32();
			v.ib = chunk->r_u32();
			v.ibase = chunk->r_u32();
			v.icount = chunk->r_u32();
			bool ok = true;
			if (H.type == MT_PROGRESSIVE)
			{
				// The first sliding window is the full detail.
				ok = chunk->find_chunk(OGF_SWIDATA) != 0;
				if (ok)
				{
					chunk->advance(16);
					ok = chunk->r_u32() > 0;
				}
				if (ok)
				{
					FSlideWindow sw;
					chunk->r(&sw, sizeof(sw));
					v.ibase += sw.offset;
					v.icount = u32(sw.num_tris) * 3;
				}
			}
			chunk->close();
			if (ok && v.vb < vbs.size() && v.ib < ibs.size() && u64(v.vbase) + v.vcount <= vbs[v.vb].count &&
				u64(v.ibase) + v.icount <= ibs[v.ib].count && vbs[v.vb].position >= 0)
				visuals.push_back(v);
		}
		list->close();
		return true;
	}

	xr_vector<ShaderMap> ShaderMaps(IReader* level, const xr_vector<ref_shader>& shaders)
	{
		xr_vector<ShaderMap> maps;
		IReader* chunk = level->open_chunk(fsL_SHADERS);
		if (!chunk)
			return maps;
		maps.resize(chunk->r_u32());
		CResourceManager* resources = dxRenderDeviceRender::Instance().Resources;
		for (u32 i = 0; i < maps.size(); ++i)
		{
			ShaderMap& m = maps[i];
			shared_str full;
			chunk->r_stringZ(full);
			if (i < shaders.size() && shaders[i] && shaders[i]->E[0])
			{
				// The G-buffer pass draws priority 0 and 1 (r_dsgraph_render_graph(0)); 2 and 3 are forward-rendered, e.g.
				// glass.
				const ShaderElement& e = *shaders[i]->E[0];
				if (e.flags.iPriority < 2 && !e.flags.bStrictB2F && !e.flags.bWmark && !e.flags.isWater && !e.passes.empty())
				{
					bool aref = false;
					for (u32 k = 0; k < e.passes.size(); ++k)
					{
						const SPass& pass = *e.passes[k];
						LPCSTR ps = pass.ps ? pass.ps->cName.c_str() : nullptr;
						aref = aref || (ps && strstr(ps, "aref"));
					}
					m.cls = aref ? SHADER_AREF : SHADER_OPAQUE;
				}
			}
			// "blender/texture,..."
			LPCSTR name = full.c_str();
			LPCSTR slash = name ? strchr(name, '/') : nullptr;
			if (!slash)
				continue;
			string512 blender;
			const size_t len = _min(size_t(slash - name), sizeof(blender) - 1);
			memcpy(blender, name, len);
			blender[len] = 0;
			IBlender* b = resources->_FindBlender(blender);
			if (m.cls != SHADER_SKIP && b && b->getDescription().CLS == B_TREE &&
				!static_cast<CBlender_Tree*>(b)->oNotAnTree.value)
				m.no_samples = true;
			if (_GetItemCount(slash + 1) >= 3)
			{
				string512 second, third;
				_GetItem(slash + 1, 1, second);
				_GetItem(slash + 1, 2, third);
				if (0 == strncmp(second, "lmap", 4))
				{
					m.name = third;
					continue;
				}
			}
			string512 texture;
			_GetItem(slash + 1, 0, texture);
			if (texture[0] && b && b->getDescription().CLS == B_BmmD)
			{
				m.name = texture;
				m.base_uv = true;
			}
		}
		chunk->close();
		return maps;
	}

	Fvector GeomNormal(const u8* c)
	{
		Fvector n;
		n.set(float(c[2]) / 127.5f - 1.f, float(c[1]) / 127.5f - 1.f, float(c[0]) / 127.5f - 1.f);
		return n;
	}

	bool MapUV(const GeomVB& vb, const u8* vertex, bool base_uv, Fvector2& uv)
	{
		if (!base_uv)
		{
			if (vb.lightmap_uv < 0)
				return false;
			s16 q[2];
			memcpy(q, vertex + vb.lightmap_uv, sizeof(q));
			uv.set(float(q[0]) / 32768.f, float(q[1]) / 32768.f);
			return true;
		}
		if (vb.tc < 0 || vb.tc_type == D3DDECLTYPE_SHORT4)
			return false;
		if (vb.tc_type == D3DDECLTYPE_FLOAT2)
		{
			memcpy(&uv, vertex + vb.tc, sizeof(uv));
			return true;
		}
		s16 q[2];
		memcpy(q, vertex + vb.tc, sizeof(q));
		const float du = vb.tangent >= 0 ? float(vertex[vb.tangent + 3]) / 255.f : 0.f;
		const float dv = vb.binormal >= 0 ? float(vertex[vb.binormal + 3]) / 255.f : 0.f;
		uv.set((float(q[0]) + du) * STATIC_UV_SCALE, (float(q[1]) + dv) * STATIC_UV_SCALE);
		return true;
	}

	void LevelKeys(const LevelGeometry& g, const xr_vector<ShaderMap>& maps, xr_vector<VisualKey>& visuals,
	               xr_vector<MapKey>& keys)
	{
		visuals.assign(g.visual_count, VisualKey());
		keys.clear();
		for (const GeomVisual& v : g.visuals)
		{
			const GeomVB& vb = g.vbs[v.vb];
			VisualKey& k = visuals[v.index];
			for (u32 i = 0; i < v.vcount; ++i)
			{
				Fvector p;
				memcpy(&p, vb.Vertex(v.vbase + i) + vb.position, sizeof(p));
				k.bounds.modify(p);
			}
			if (vb.normal >= 0)
			{
				Hash h;
				h.add(v.vcount);
				for (u32 i = 0; i < v.vcount; ++i)
				{
					const u8* src = vb.Vertex(v.vbase + i);
					h.add(src + vb.position, 12);
					u32 n;
					memcpy(&n, src + vb.normal, 4);
					h.add(n & 0x00FFFFFFu);
				}
				k.vertices = h.value();
			}

			const ShaderMap* map = v.shader < maps.size() && maps[v.shader].name.size() ? &maps[v.shader] : nullptr;
			const u32 words = map ? uv_words(vb, map->base_uv) : 0;
			if (!words)
				continue;
			const bool fraction = map->base_uv && vb.tc_type == D3DDECLTYPE_SHORT2;
			const u32 corner_words = 3 + words + (fraction ? 1 : 0);
			const u16* idx = g.ibs[v.ib].data + v.ibase;
			u64 sum = 0;
			for (u32 t = 0; t + 3 <= v.icount; t += 3)
			{
				u32 c[3][6];
				bool inside = true;
				for (u32 j = 0; j < 3 && inside; ++j)
				{
					inside = idx[t + j] < v.vcount;
					if (!inside)
						break;
					const u8* src = vb.Vertex(v.vbase + idx[t + j]);
					memcpy(c[j], src + vb.position, 12);
					memcpy(c[j] + 3, src + (map->base_uv ? vb.tc : vb.lightmap_uv), words * 4);
					if (fraction)
						c[j][3 + words] = u32(vb.tangent >= 0 ? src[vb.tangent + 3] : 0) |
							(u32(vb.binormal >= 0 ? src[vb.binormal + 3] : 0) << 8);
				}
				if (!inside)
					continue;
				u32 first = 0;
				for (u32 j = 1; j < 3; ++j)
					if (std::lexicographical_compare(c[j], c[j] + corner_words, c[first], c[first] + corner_words))
						first = j;
				Hash h;
				for (u32 j = 0; j < 3; ++j)
					h.add((const u8*)c[(first + j) % 3], corner_words * 4);
				sum += mix(h.value());
			}
			k.surface = sum ? sum : 1;

			MapKey* mk = nullptr;
			for (MapKey& e : keys)
				if (e.name == map->name)
					mk = &e;
			if (!mk)
			{
				keys.emplace_back();
				mk = &keys.back();
				mk->name = map->name;
				mk->base_uv = map->base_uv;
			}
			mk->key += mix(k.surface);
			mk->bounds.merge(k.bounds);
		}
	}

	void TreeKeys(IReader* level, const LevelGeometry& g, xr_vector<u64>& keys, xr_vector<TreeRange>* ranges)
	{
		keys.assign(g.visual_count, 0);
		if (ranges)
			ranges->assign(g.visual_count, TreeRange());
		IReader* list = level->open_chunk(fsL_VISUALS);
		if (!list)
			return;
		std::unordered_map<u64, std::pair<u32, u64>> range_hash; // vb << 32 | vbase -> vcount, its vertices' hash
		for (u32 index = 0; index < g.visual_count; ++index)
		{
			IReader* chunk = list->open_chunk(index);
			if (!chunk)
				break;
			ogf_header H;
			u32 vb_id = 0, vbase = 0, vcount = 0;
			u8 def[sizeof(Fmatrix) + 2 * 5 * sizeof(float)];
			bool ok = chunk->r_chunk_safe(OGF_HEADER, &H, sizeof(H)) && (H.type == MT_TREE_ST || H.type == MT_TREE_PM) &&
				chunk->find_chunk(OGF_GCONTAINER);
			if (ok)
			{
				vb_id = chunk->r_u32();
				vbase = chunk->r_u32();
				vcount = chunk->r_u32();
				ok = chunk->find_chunk(OGF_TREEDEF2) && chunk->elapsed() >= int(sizeof(def));
				if (ok)
					chunk->r(def, sizeof(def));
			}
			chunk->close();
			if (!ok || vb_id >= g.vbs.size() || g.vbs[vb_id].normal < 0 || g.vbs[vb_id].position < 0 ||
				u64(vbase) + vcount > g.vbs[vb_id].count)
				continue;
			const GeomVB& vb = g.vbs[vb_id];
			std::pair<u32, u64>& range = range_hash[(u64(vb_id) << 32) | vbase];
			if (range.first != vcount || !range.second)
			{
				Hash h;
				h.add(vcount);
				for (u32 i = 0; i < vcount; ++i)
				{
					const u8* src = vb.Vertex(vbase + i);
					h.add(src + vb.position, 12);
					h.add(src + vb.normal, 4);
				}
				range = {vcount, h.value()};
			}
			Hash h;
			h.add(u32(range.second));
			h.add(u32(range.second >> 32));
			h.add(def, sizeof(def));
			keys[index] = h.value();
			if (ranges)
				(*ranges)[index] = {range.second, vb_id, vbase, vcount};
		}
		list->close();
	}

	namespace
	{
		// Adds a triangle's hash (its positions, from the corner that sorts first) to the cell of `cell` metres holding
		// its centroid; slot: cell key -> out.
		// The key of the cell holding a triangle's centre (21 bits per axis) and the triangle's hash, the same for any
		// order of its corners.
		u64 cell_triangle(const Fvector p[3], float cell, u64& hash)
		{
			u32 w[3][3];
			for (u32 k = 0; k < 3; ++k)
				memcpy(w[k], &p[k], sizeof(Fvector));
			u32 first = 0;
			for (u32 k = 1; k < 3; ++k)
				if (std::lexicographical_compare(w[k], w[k] + 3, w[first], w[first] + 3))
					first = k;
			Hash h;
			for (u32 k = 0; k < 3; ++k)
				for (u32 c = 0; c < 3; ++c)
					h.add(w[(first + k) % 3][c]);
			hash = h.value();
			Fvector centre;
			centre.add(p[0], p[1]).add(p[2]).div(3.f);
			const int x = iFloor(centre.x / cell), y = iFloor(centre.y / cell), z = iFloor(centre.z / cell);
			return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
		}

		Ivector3 key_coord(u64 key)
		{
			auto axis = [](u64 bits) { return int(u32(bits & 0x1FFFFF) << 11) >> 11; };
			return {axis(key >> 42), axis(key >> 21), axis(key)};
		}

		void sort_cells(xr_vector<GeomCell>& out)
		{
			std::sort(out.begin(), out.end(), [](const GeomCell& a, const GeomCell& b)
			{
				if (a.coord.z != b.coord.z)
					return a.coord.z < b.coord.z;
				if (a.coord.y != b.coord.y)
					return a.coord.y < b.coord.y;
				return a.coord.x < b.coord.x;
			});
		}
	}

	void GeometryCells(const LevelGeometry& g, float cell, xr_vector<GeomCell>& out)
	{
		out.clear();
		// Per triangle its cell key and hash (NO_CELL for a triangle with an index out of its visual), by key.
		const u64 NO_CELL = u64(-1);
		struct Tri
		{
			u64 key, hash;
			bool operator<(const Tri& o) const { return key < o.key; }
		};
		xr_vector<u32> first(g.visuals.size() + 1, 0);
		for (u32 i = 0; i < g.visuals.size(); ++i)
			first[i + 1] = first[i] + g.visuals[i].icount / 3;
		xr_vector<Tri> tris(first.back());
		sgi_internal::parallel_for(u32(g.visuals.size()), 1, [&](u32 i, u32)
		{
			const GeomVisual& v = g.visuals[i];
			const GeomVB& vb = g.vbs[v.vb];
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
				Tri& tri = tris[first[i] + t / 3];
				tri.key = ok ? cell_triangle(p, cell, tri.hash) : NO_CELL;
			}
		});
		std::sort(std::execution::par, tris.begin(), tris.end());
		for (size_t i = 0; i < tris.size() && tris[i].key != NO_CELL;)
		{
			GeomCell c;
			c.coord = key_coord(tris[i].key);
			c.hash = 0;
			const u64 key = tris[i].key;
			for (; i < tris.size() && tris[i].key == key; ++i)
				c.hash += tris[i].hash;
			out.push_back(c);
		}
		sort_cells(out);
	}

	void TreeCells(IReader* level, const LevelGeometry& g, float cell, xr_vector<GeomCell>& out)
	{
		out.clear();
		IReader* list = level->open_chunk(fsL_VISUALS);
		if (!list)
			return;
		struct Tree
		{
			u32 vb, vbase, vcount, ib, ibase, icount;
			Fmatrix xform;
		};
		xr_vector<Tree> trees;
		for (u32 index = 0; index < g.visual_count; ++index)
		{
			IReader* chunk = list->open_chunk(index);
			if (!chunk)
				break;
			ogf_header H;
			Fmatrix xform;
			u32 vb_id = 0, vbase = 0, vcount = 0, ib_id = 0, ibase = 0, icount = 0;
			bool ok = chunk->r_chunk_safe(OGF_HEADER, &H, sizeof(H)) &&
				(H.type == MT_TREE_ST || H.type == MT_TREE_PM) && chunk->find_chunk(OGF_GCONTAINER);
			if (ok)
			{
				vb_id = chunk->r_u32();
				vbase = chunk->r_u32();
				vcount = chunk->r_u32();
				ib_id = chunk->r_u32();
				ibase = chunk->r_u32();
				icount = chunk->r_u32();
				ok = chunk->find_chunk(OGF_TREEDEF2) && chunk->elapsed() >= int(sizeof(xform));
				if (ok)
					chunk->r(&xform, sizeof(xform));
			}
			chunk->close();
			if (!ok || vb_id >= g.vbs.size() || ib_id >= g.ibs.size() || g.vbs[vb_id].position < 0 ||
				u64(vbase) + vcount > g.vbs[vb_id].count || u64(ibase) + icount > g.ibs[ib_id].count)
				continue;
			trees.push_back({vb_id, vbase, vcount, ib_id, ibase, icount, xform});
		}
		list->close();
		// Per worker thread its cells' hash sums, merged after: a cell's hash does not depend on the order.
		const u32 slots = _max(1u, std::thread::hardware_concurrency());
		xr_vector<std::unordered_map<u64, u64>> sums(slots);
		sgi_internal::parallel_for(u32(trees.size()), 16, [&](u32 i, u32 thread)
		{
			const Tree& tree = trees[i];
			const GeomVB& vb = g.vbs[tree.vb];
			const u16* idx = g.ibs[tree.ib].data + tree.ibase;
			for (u32 t = 0; t + 2 < tree.icount; t += 3)
			{
				Fvector p[3];
				bool inside = true;
				for (u32 k = 0; k < 3 && inside; ++k)
				{
					inside = idx[t + k] < tree.vcount;
					if (!inside)
						break;
					Fvector local;
					memcpy(&local, vb.Vertex(tree.vbase + idx[t + k]) + vb.position, sizeof(Fvector));
					tree.xform.transform_tiny(p[k], local);
				}
				if (!inside)
					continue;
				u64 hash;
				const u64 key = cell_triangle(p, cell, hash);
				sums[thread][key] += hash;
			}
		});
		for (u32 t = 1; t < slots; ++t)
			for (const auto& s : sums[t])
				sums[0][s.first] += s.second;
		out.reserve(sums[0].size());
		for (const auto& s : sums[0])
			out.push_back({key_coord(s.first), s.second});
		sort_cells(out);
	}

	namespace
	{
		u64 cell_key(int x, int y, int z)
		{
			return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
		}
	}

	xr_vector<Fbox> BakedBoxes(const Data& d)
	{
		const float B = float(BRICK_DIM) * d.spacing;
		xr_vector<Fbox> out;
		for (const BrickRange& r : d.boxes)
		{
			Fbox b;
			b.set(float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B, float(r.hi.x + 1) * B, float(r.hi.y + 1) * B,
			      float(r.hi.z + 1) * B);
			out.push_back(b);
		}
		return out;
	}

	void DiffCells(const GeomCells& baked, const xr_vector<GeomCell>& now, const xr_vector<Fbox>& boxes,
	               xr_vector<Change>& out)
	{
		const float size = baked.cell;
		auto cell_box = [&](const Ivector3& c)
		{
			Fbox b;
			b.set(float(c.x) * size, float(c.y) * size, float(c.z) * size, float(c.x + 1) * size, float(c.y + 1) * size,
			      float(c.z + 1) * size);
			return b;
		};
		auto centre_in_boxes = [&](const Ivector3& c)
		{
			const Fvector p = {(float(c.x) + .5f) * size, (float(c.y) + .5f) * size, (float(c.z) + .5f) * size};
			for (const Fbox& b : boxes)
				if (b.contains(p))
					return true;
			return false;
		};
		std::unordered_map<u64, u64> left;
		for (const GeomCell& c : baked.list)
			left.emplace(cell_key(c.coord.x, c.coord.y, c.coord.z), c.hash);
		for (const GeomCell& c : now)
		{
			if (!centre_in_boxes(c.coord))
				continue;
			const auto it = left.find(cell_key(c.coord.x, c.coord.y, c.coord.z));
			if (it == left.end())
				out.push_back({cell_box(c.coord), CHANGE_CELL_NEW});
			else
			{
				if (it->second != c.hash)
					out.push_back({cell_box(c.coord), CHANGE_CELL});
				left.erase(it);
			}
		}
		for (const GeomCell& c : baked.list)
			if (left.count(cell_key(c.coord.x, c.coord.y, c.coord.z)) && centre_in_boxes(c.coord))
				out.push_back({cell_box(c.coord), CHANGE_CELL_GONE});
	}

	void ClusterChanges(const xr_vector<Change>& changes, float cell, xr_vector<ChangePlace>& out)
	{
		out.clear();
		std::unordered_map<u64, u32> cell_of; // cell -> into cells
		xr_vector<Ivector3> cells;
		xr_vector<u32> change_cell(changes.size());
		for (u32 i = 0; i < changes.size(); ++i)
		{
			Fvector c;
			changes[i].box.getcenter(c);
			Ivector3 k;
			k.set(iFloor(c.x / cell), iFloor(c.y / cell), iFloor(c.z / cell));
			const auto it = cell_of.emplace(cell_key(k.x, k.y, k.z), u32(cells.size()));
			if (it.second)
				cells.push_back(k);
			change_cell[i] = it.first->second;
		}
		xr_vector<u32> parent(cells.size());
		for (u32 i = 0; i < parent.size(); ++i)
			parent[i] = i;
		auto root = [&](u32 i)
		{
			while (parent[i] != i)
				i = parent[i] = parent[parent[i]];
			return i;
		};
		for (u32 i = 0; i < cells.size(); ++i)
			for (int dz = -1; dz <= 1; ++dz)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const auto it = cell_of.find(cell_key(cells[i].x + dx, cells[i].y + dy, cells[i].z + dz));
						if (it != cell_of.end())
							parent[root(it->second)] = root(i);
					}
		std::unordered_map<u32, u32> place_of; // root cell -> into out
		for (u32 i = 0; i < changes.size(); ++i)
		{
			const auto it = place_of.emplace(root(change_cell[i]), u32(out.size()));
			if (it.second)
			{
				out.emplace_back();
				out.back().bounds = changes[i].box;
			}
			ChangePlace& p = out[it.first->second];
			p.bounds.merge(changes[i].box);
			p.count[changes[i].kind]++;
			p.total++;
		}
		std::stable_sort(out.begin(), out.end(), [](const ChangePlace& a, const ChangePlace& b) { return a.total > b.total; });
	}

	xr_string DescribeChanges(const u32 count[CHANGE_KINDS])
	{
		static const char* const what[CHANGE_KINDS] = {"cells of changed geometry", "cells of new geometry",
		                                               "cells of removed geometry", "vertex ranges",
		                                               "collapsed chart meshes"};
		xr_string out;
		for (u32 k = 0; k < CHANGE_KINDS; ++k)
			if (count[k])
			{
				string64 part;
				xr_sprintf(part, "%s%u %s", out.empty() ? "" : ", ", count[k], what[k]);
				out += part;
			}
		return out;
	}

	void TexelCandidates(const TexelSurface& surface, const xr_vector<std::pair<u32, u32>>& sizes,
	                     xr_vector<OutdoorTexel>& out, xr_vector<TexelPoint>& points, TexelMisses* misses)
	{
		const u32 SUBS = TEXEL_SUB * TEXEL_SUB;
		struct Strip
		{
			u32 tri;
			float b1, b2, area;
		};
		struct Collapsed
		{
			u32 tri;
			float area;
		};
		struct Slot
		{
			u32 tri[TEXEL_SUB * TEXEL_SUB];
			xr_vector<Strip> strips;
			xr_vector<Collapsed> collapsed;
		};
		xr_vector<Slot> slots;
		std::unordered_map<u64, u32> slot_of; // map << 32 | texel -> slots
		// Barycentrics of the map point (px, py) in the triangle's map UVs; false outside.
		auto bary_at = [](const Fvector2* uv, float px, float py, float& b1, float& b2)
		{
			const float e1x = uv[1].x - uv[0].x, e1y = uv[1].y - uv[0].y;
			const float e2x = uv[2].x - uv[0].x, e2y = uv[2].y - uv[0].y;
			const float area = e1x * e2y - e2x * e1y;
			if (_abs(area) < 1e-8f)
				return false;
			const float rx = px - uv[0].x, ry = py - uv[0].y;
			b1 = (rx * e2y - e2x * ry) / area;
			b2 = (e1x * ry - rx * e1y) / area;
			return b1 >= 0.f && b2 >= 0.f && b1 + b2 <= 1.f;
		};
		// The same for the sub-texel point s of texel (x, y).
		auto bary = [&](const Fvector2* uv, u32 x, u32 y, u32 s, float& b1, float& b2)
		{
			return bary_at(uv, float(x) + (float(s % TEXEL_SUB) + .5f) / float(TEXEL_SUB),
			               float(y) + (float(s / TEXEL_SUB) + .5f) / float(TEXEL_SUB), b1, b2);
		};
		// Centroid and area of the part of the UV triangle inside texel (x, y); false when that part is degenerate.
		auto clip = [](const Fvector2* uv, u32 x, u32 y, Fvector2& centroid, float& area)
		{
			Fvector2 a[8], b[8];
			u32 n = 3;
			a[0] = uv[0];
			a[1] = uv[1];
			a[2] = uv[2];
			for (u32 e = 0; e < 4 && n >= 3; ++e)
			{
				const bool vertical = (e & 1) != 0;
				const float sign = e < 2 ? 1.f : -1.f;
				const float bound = (vertical ? float(y) : float(x)) + (e < 2 ? 0.f : 1.f);
				u32 m = 0;
				for (u32 i = 0; i < n; ++i)
				{
					const Fvector2& p = a[i];
					const Fvector2& q = a[(i + 1) % n];
					const float dp = sign * ((vertical ? p.y : p.x) - bound);
					const float dq = sign * ((vertical ? q.y : q.x) - bound);
					if (dp >= 0.f)
						b[m++] = p;
					if ((dp >= 0.f) != (dq >= 0.f))
					{
						const float s = dp / (dp - dq);
						b[m++].set(p.x + (q.x - p.x) * s, p.y + (q.y - p.y) * s);
					}
				}
				n = m;
				for (u32 i = 0; i < n; ++i)
					a[i] = b[i];
			}
			if (n < 3)
				return false;
			double twice = 0.0, cx = 0.0, cy = 0.0;
			for (u32 i = 0; i < n; ++i)
			{
				const Fvector2& p = a[i];
				const Fvector2& q = a[(i + 1) % n];
				const double cross = double(p.x) * q.y - double(q.x) * p.y;
				twice += cross;
				cx += (double(p.x) + q.x) * cross;
				cy += (double(p.y) + q.y) * cross;
			}
			if (_abs(twice) < 1e-12)
				return false;
			centroid.set(float(cx / (3.0 * twice)), float(cy / (3.0 * twice)));
			area = float(_abs(twice) * .5);
			return true;
		};
		auto point_of = [](const Fvector* p, float b1, float b2)
		{
			Fvector q;
			q.set(p[0]).mul(1.f - b1 - b2);
			q.mad(p[1], b1);
			q.mad(p[2], b2);
			return q;
		};
		auto slot = [&](u64 key)
		{
			auto it = slot_of.find(key);
			if (it == slot_of.end())
			{
				it = slot_of.emplace(key, u32(slots.size())).first;
				slots.emplace_back();
				std::fill_n(slots.back().tri, SUBS, u32(-1));
			}
			return it->second;
		};

		const u32 tris = surface.Triangles();
		for (u32 t = 0; t < tris; ++t)
		{
			u32 source;
			Fvector P[3];
			Fvector2 uv[3];
			const TexelUse use = surface.Triangle(t, source, P, uv);
			if (use != TEXEL_USE)
			{
				if (misses && use == TEXEL_TWIN)
					misses->twins_dropped++;
				if (misses && use == TEXEL_UV_OUTSIDE)
					misses->uv_outside++;
				continue;
			}
			const u32 width = sizes[source].first, height = sizes[source].second;
			const float uv_area =
			    _abs((uv[1].x - uv[0].x) * (uv[2].y - uv[0].y) - (uv[2].x - uv[0].x) * (uv[1].y - uv[0].y)) * .5f;
			if (uv_area < STRIP_AREA_MIN)
			{
				const Fvector p = point_of(P, 1.f / 3.f, 1.f / 3.f);
				if (!surface.Keep(t, p, 1.f / 3.f, 1.f / 3.f))
					continue;
				Fvector e1, e2, cr;
				e1.sub(P[1], P[0]);
				e2.sub(P[2], P[0]);
				cr.crossproduct(e1, e2);
				const float fx = (uv[0].x + uv[1].x + uv[2].x) / 3.f - .5f, fy = (uv[0].y + uv[1].y + uv[2].y) / 3.f - .5f;
				const int ix = iFloor(fx), iy = iFloor(fy);
				const float wx = fx - float(ix), wy = fy - float(iy);
				for (int j = 0; j < 2; ++j)
					for (int i = 0; i < 2; ++i)
					{
						const int x = ix + i, y = iy + j;
						const float w = (i ? wx : 1.f - wx) * (j ? wy : 1.f - wy);
						if (w <= 1e-3f || x < 0 || y < 0 || x >= int(width) || y >= int(height))
							continue;
						const u64 key = (u64(source) << 32) | (u32(y) * width + u32(x));
						slots[slot(key)].collapsed.push_back({t, cr.magnitude() * .5f});
					}
				continue;
			}
			const int x0 = _max(0, iFloor(_min(uv[0].x, _min(uv[1].x, uv[2].x))));
			const int x1 = _min(int(width) - 1, iFloor(_max(uv[0].x, _max(uv[1].x, uv[2].x))));
			const int y0 = _max(0, iFloor(_min(uv[0].y, _min(uv[1].y, uv[2].y))));
			const int y1 = _min(int(height) - 1, iFloor(_max(uv[0].y, _max(uv[1].y, uv[2].y))));
			bool covered = false;
			for (int y = y0; y <= y1; ++y)
				for (int x = x0; x <= x1; ++x)
				{
					const u64 key = (u64(source) << 32) | (u32(y) * width + u32(x));
					bool on_grid = false;
					for (u32 s = 0; s < SUBS; ++s)
					{
						float b1, b2;
						if (!bary(uv, u32(x), u32(y), s, b1, b2))
							continue;
						on_grid = true;
						auto it = slot_of.find(key);
						if (it != slot_of.end() && slots[it->second].tri[s] != u32(-1))
							continue;
						if (!surface.Keep(t, point_of(P, b1, b2), b1, b2))
							continue;
						slots[slot(key)].tri[s] = t;
					}
					// A strip of the triangle between the grid's points: one point in the middle of its part of the texel.
					if (on_grid)
					{
						covered = true;
						continue;
					}
					Fvector2 c;
					float area;
					if (!clip(uv, u32(x), u32(y), c, area) || area < STRIP_AREA_MIN)
						continue;
					covered = true;
					float b1, b2;
					bary_at(uv, c.x, c.y, b1, b2);
					b1 = clampr(b1, 0.f, 1.f);
					b2 = clampr(b2, 0.f, 1.f - b1);
					if (!surface.Keep(t, point_of(P, b1, b2), b1, b2))
						continue;
					slots[slot(key)].strips.push_back({t, b1, b2, area});
				}
			if (covered || !misses)
				continue;
			Fvector e1, e2, cr;
			e1.sub(P[1], P[0]);
			e2.sub(P[2], P[0]);
			cr.crossproduct(e1, e2);
			const int cx = clampr(iFloor((uv[0].x + uv[1].x + uv[2].x) / 3.f), 0, int(width) - 1);
			const int cy = clampr(iFloor((uv[0].y + uv[1].y + uv[2].y) / 3.f), 0, int(height) - 1);
			misses->tris++;
			misses->area += double(cr.magnitude()) * .5;
			misses->texels.push_back((u64(source) << 32) | (u32(cy) * width + u32(cx)));
		}
		if (misses)
		{
			std::sort(misses->texels.begin(), misses->texels.end());
			misses->texels.erase(std::unique(misses->texels.begin(), misses->texels.end()), misses->texels.end());
			for (u64 key : misses->texels)
				if (slot_of.find(key) == slot_of.end())
					misses->texels_unbaked++;
		}

		xr_vector<std::pair<u64, u32>> order;
		order.assign(slot_of.begin(), slot_of.end());
		std::sort(order.begin(), order.end());
		out.reserve(out.size() + order.size());
		size_t candidates = 0;
		for (const std::pair<u64, u32>& o : order)
		{
			const Slot& sl = slots[o.second];
			for (u32 s = 0; s < SUBS; ++s)
				candidates += sl.tri[s] != u32(-1);
			candidates += sl.strips.size() + sl.collapsed.size();
		}
		points.reserve(points.size() + candidates);
		for (const std::pair<u64, u32>& o : order)
		{
			const u32 source = u32(o.first >> 32), texel = u32(o.first);
			const u32 width = sizes[source].first;
			const u32 x = texel % width, y = texel / width;
			Slot& sl = slots[o.second];
			u32 subs[TEXEL_SUB * TEXEL_SUB];
			u32 n = 0;
			float cx = 0.f, cy = 0.f;
			for (u32 s = 0; s < SUBS; ++s)
				if (sl.tri[s] != u32(-1))
				{
					subs[n++] = s;
					cx += float(s % TEXEL_SUB);
					cy += float(s / TEXEL_SUB);
				}
			if (n)
			{
				cx /= float(n);
				cy /= float(n);
			}
			auto dist = [&](u32 s)
			{
				const float dx = float(s % TEXEL_SUB) - cx, dy = float(s / TEXEL_SUB) - cy;
				return dx * dx + dy * dy;
			};
			std::stable_sort(subs, subs + n, [&](u32 a, u32 b) { return dist(a) < dist(b); });
			std::stable_sort(sl.strips.begin(), sl.strips.end(), [](const Strip& a, const Strip& b) { return a.area > b.area; });
			std::stable_sort(sl.collapsed.begin(), sl.collapsed.end(),
			                 [](const Collapsed& a, const Collapsed& b) { return a.area > b.area; });
			OutdoorTexel ot = {source, texel, u32(points.size()),
			                   u32(n + sl.strips.size() + sl.collapsed.size()), n, u32(sl.strips.size())};
			Fvector P[3];
			Fvector2 uv[3];
			u32 map;
			for (u32 k = 0; k < n; ++k)
			{
				const u32 t = sl.tri[subs[k]];
				surface.Triangle(t, map, P, uv);
				float b1, b2;
				bary(uv, x, y, subs[k], b1, b2);
				points.push_back({point_of(P, b1, b2), t});
			}
			for (const Strip& s : sl.strips)
			{
				surface.Triangle(s.tri, map, P, uv);
				points.push_back({point_of(P, s.b1, s.b2), s.tri});
			}
			for (const Collapsed& c : sl.collapsed)
			{
				surface.Triangle(c.tri, map, P, uv);
				points.push_back({point_of(P, 1.f / 3.f, 1.f / 3.f), c.tri});
			}
			out.push_back(ot);
		}
	}

	const MapKey* FindMapKey(const xr_vector<MapKey>& keys, const shared_str& name)
	{
		for (const MapKey& k : keys)
			if (k.name == name)
				return &k;
		return nullptr;
	}
}
