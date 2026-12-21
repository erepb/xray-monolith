#include "stdafx.h"
#include "sgi_bake_internal.h"

#include "../../xrEngine/fmesh.h"
#include "../../xrEngine/xrLevel.h"

#include <unordered_map>

namespace sgi
{
	namespace
	{
		const float DEBRIS_MARGIN = 1.f;
		const float ALBEDO_MAX = .9f; // r__sgi_bake_albedo's limit, as the shaders see texture values
		const float TREE_UV_SCALE = 16.f / 32768.f; // FTreeVisual_quant

		// D3DCOLOR bytes b, g, r hold the normal's z, y, x.
		Fvector unpack_normal(const u8* c)
		{
			Fvector n;
			n.set(float(c[2]) / 127.5f - 1.f, float(c[1]) / 127.5f - 1.f, float(c[0]) / 127.5f - 1.f);
			return n;
		}

		void ray_tree_fatal(const char* message) { Debug.fatal(DEBUG_INFO, "%s", message); }
	}

	bool Baker::ReadTextures()
	{
		SetStage("textures");
		CTimerBase timer;
		timer.Start();
		const u32 count = u32(m_inputs.textures.size());
		m_masks.resize(count);
		xr_vector<LPCSTR> errors(count, nullptr);
		ParallelFor(count, [&](u32 i, u32)
		{
			AlphaMask& m = m_masks[i];
			LPCSTR error = nullptr;
			if (!decode_alpha_mask(m_inputs.textures[i].second, m.width, m.height, m.bits, error))
			{
				m.bits.clear();
				m.width = m.height = 0;
				errors[i] = error;
			}
		});
		for (u32 i = 0; i < count; ++i)
		{
			if (errors[i])
			{
				Msg("! SGI: texture %s: %s; its alpha-tested triangles block light fully", m_inputs.textures[i].first.c_str(),
				    errors[i]);
				m_stats.textures_failed++;
				continue;
			}
			m_stats.textures_read++;
			m_stats.texture_bytes += m_masks[i].bits.size() * sizeof(u32);
		}
		for (u32 t = 0; t < m_texture.size(); ++t)
			if (m_texture[t] >= 0 && m_masks[m_texture[t]].bits.empty())
			{
				m_texture[t] = -1;
				m_stats.tris_aref_no_uv++;
			}
		m_albedo.resize(m_inputs.shader_class.size());
		for (u32 i = 0; i < m_albedo.size(); ++i)
			m_albedo[i] = i < m_inputs.shader_albedo.size() && m_inputs.shader_albedo[i] >= 0.f
				? _min(m_inputs.shader_albedo[i], powf(ALBEDO_MAX, COLOUR_GAMMA))
				: powf(m_inputs.albedo, COLOUR_GAMMA);
		m_chroma.resize(m_albedo.size());
		for (u32 i = 0; i < m_chroma.size(); ++i)
			m_chroma[i] = i < m_inputs.shader_chroma.size() && m_inputs.shader_albedo[i] >= 0.f
				? m_inputs.shader_chroma[i]
				: Fvector().set(1.f, 1.f, 1.f);
		if (!TriangleAlbedo())
			return false;

		const u32 lightmaps = u32(m_inputs.lightmaps.size());
		m_lightmaps.resize(lightmaps);
		xr_vector<LPCSTR> lm_errors(lightmaps, nullptr);
		ParallelFor(lightmaps, [&](u32 i, u32)
		{
			Lightmap& lm = m_lightmaps[i];
			LPCSTR error = nullptr;
			IReader* file = m_inputs.lightmaps[i].second;
			if (!file)
				lm_errors[i] = "file not found";
			else if (!decode_alpha_bytes(file, lm.width, lm.height, lm.alpha, error))
				lm_errors[i] = error;
			if (lm_errors[i])
			{
				lm.alpha.clear();
				lm.width = lm.height = 0;
			}
		});
		for (u32 i = 0; i < lightmaps; ++i)
		{
			if (lm_errors[i])
			{
				Msg("! SGI: hemi lightmap %s: %s; its surfaces get no baked texels", m_inputs.lightmaps[i].first.c_str(),
				    lm_errors[i]);
				m_stats.lightmaps_failed++;
			}
			else
				m_stats.lightmaps_read++;
		}
		for (u32 t = 0; t < m_vanilla_source.size(); ++t)
			if (m_vanilla_source[t] >= 0 && m_lightmaps[m_vanilla_source[t]].alpha.empty())
				m_vanilla_source[t] = VANILLA_NONE;
		// Past here the input files are read by name only; BakeOpenings reads the level file's portals.
		m_inputs.CloseReaders(m_inputs.kind == FILE_OPENINGS);
		for (BakeInputs::TerrainAlbedo& t : m_inputs.terrain)
			xr_vector<Fvector>().swap(t.rgb);
		m_stats.ms_textures = timer.GetElapsed_ms();
		return !Cancelled();
	}

	bool Baker::TriangleAlbedo()
	{
		const u32 tris = u32(m_shader.size());
		m_tri_albedo.resize(tris);
		m_tri_chroma.resize(tris);
		const float most = powf(ALBEDO_MAX, COLOUR_GAMMA);
		// Points of a triangle as weights of its second and third vertices.
		const float at[7][2] = {{1.f / 3.f, 1.f / 3.f}, {2.f / 3.f, 1.f / 6.f}, {1.f / 6.f, 2.f / 3.f},
		                        {1.f / 6.f, 1.f / 6.f}, {.5f, .25f}, {.25f, .5f}, {.25f, .25f}};
		auto sample = [](const BakeInputs::TerrainAlbedo& map, const Fvector2& uv)
		{
			const float x = clampr(uv.x * float(map.width) - .5f, 0.f, float(map.width - 1));
			const float y = clampr(uv.y * float(map.height) - .5f, 0.f, float(map.height - 1));
			const u32 x0 = u32(x), y0 = u32(y);
			const u32 x1 = _min(x0 + 1, map.width - 1), y1 = _min(y0 + 1, map.height - 1);
			const float fx = x - float(x0), fy = y - float(y0);
			auto texel = [&](u32 tx, u32 ty) { return map.rgb[size_t(ty) * map.width + tx]; };
			Fvector top, bottom, out;
			top.lerp(texel(x0, y0), texel(x1, y0), fx);
			bottom.lerp(texel(x0, y1), texel(x1, y1), fx);
			return out.lerp(top, bottom, fy);
		};
		u32 terrain = 0;
		double area_sum = 0.0, shader_sum = 0.0, drawn_sum = 0.0;
		for (u32 t = 0; t < tris; ++t)
		{
			const u16 s = m_shader[t];
			float albedo = m_albedo[s];
			Fvector chroma = m_chroma[s];
			const int map = s < m_inputs.shader_terrain.size() ? m_inputs.shader_terrain[s] : -1;
			if (map >= 0 && BaseUV(m_vanilla_source[t]))
			{
				const Fvector2& u0 = m_hemi_uv[m_index[t * 3]];
				const Fvector2& u1 = m_hemi_uv[m_index[t * 3 + 1]];
				const Fvector2& u2 = m_hemi_uv[m_index[t * 3 + 2]];
				Fvector rgb = {0.f, 0.f, 0.f};
				for (u32 k = 0; k < 7; ++k)
				{
					const float a = at[k][0], b = at[k][1], c = 1.f - a - b;
					Fvector2 uv;
					uv.set(u0.x * c + u1.x * a + u2.x * b, u0.y * c + u1.y * a + u2.y * b);
					rgb.add(sample(m_inputs.terrain[map], uv));
				}
				rgb.div(7.f);
				const float lum = .3f * rgb.x + .59f * rgb.y + .11f * rgb.z;
				if (lum > 0.f)
				{
					const Fvector& v0 = m_verts[m_index[t * 3]];
					Fvector e1, e2, cross;
					e1.sub(m_verts[m_index[t * 3 + 1]], v0);
					e2.sub(m_verts[m_index[t * 3 + 2]], v0);
					const double area = .5 * double(cross.crossproduct(e1, e2).magnitude());
					shader_sum += area * albedo;
					albedo = _min(lum, most);
					chroma.div(rgb, lum);
					drawn_sum += area * albedo;
					area_sum += area;
					terrain++;
				}
			}
			m_tri_albedo[t] = albedo;
			m_tri_chroma[t] = chroma;
		}
		if (terrain)
			Msg("* SGI: %u terrain triangles (%.0f m2) take the albedo their shader draws: mean %.4f by area, %.4f "
			    "from their base textures' means", terrain, area_sum, drawn_sum / area_sum, shader_sum / area_sum);
		return !Cancelled();
	}

	bool IndoorVisuals(IReader* level, xr_vector<u8>& indoor, u32& sectors_count, u32& outdoor)
	{
		struct Node
		{
			Fbox box;
			xr_vector<u32> children;
		};
		xr_vector<Node> nodes;
		IReader* visuals = level->open_chunk(fsL_VISUALS);
		if (!visuals)
		{
			Msg("! SGI: the level file has no visuals");
			return false;
		}
		for (u32 index = 0;; ++index)
		{
			IReader* chunk = visuals->open_chunk(index);
			if (!chunk)
				break;
			Node n;
			n.box.invalidate();
			ogf_header H;
			if (chunk->r_chunk_safe(OGF_HEADER, &H, sizeof(H)))
				n.box.set(H.bb.min, H.bb.max);
			if (chunk->find_chunk(OGF_CHILDREN_L) && chunk->elapsed() >= 4)
			{
				const u32 count = chunk->r_u32();
				if (u64(count) * sizeof(u32) <= u64(chunk->elapsed()))
				{
					n.children.resize(count);
					if (count)
						chunk->r(n.children.data(), count * sizeof(u32));
				}
			}
			chunk->close();
			nodes.push_back(std::move(n));
		}
		visuals->close();
		indoor.assign(nodes.size(), 0);

		IReader* sectors = level->open_chunk(fsL_SECTORS);
		if (!sectors)
		{
			Msg("! SGI: the level file has no sector list");
			return false;
		}
		xr_vector<u32> roots;
		for (u32 i = 0;; ++i)
		{
			IReader* s = sectors->open_chunk(i);
			if (!s)
				break;
			u32 root = u32(-1);
			if (s->find_chunk(fsP_Root) == 4)
				root = s->r_u32();
			s->close();
			roots.push_back(root);
		}
		sectors->close();

		outdoor = u32(-1);
		float largest = -1.f;
		for (u32 i = 0; i < roots.size(); ++i)
		{
			if (roots[i] >= nodes.size() || !nodes[roots[i]].box.is_valid())
				continue;
			const float vol = nodes[roots[i]].box.getvolume();
			if (vol > largest)
			{
				largest = vol;
				outdoor = i;
			}
		}
		sectors_count = u32(roots.size());

		xr_vector<u32> stack;
		xr_vector<u8> seen(nodes.size(), 0);
		for (u32 i = 0; i < roots.size(); ++i)
		{
			if (i == outdoor || roots[i] >= nodes.size())
				continue;
			stack.assign(1, roots[i]);
			while (!stack.empty())
			{
				const u32 v = stack.back();
				stack.pop_back();
				if (seen[v])
					continue;
				seen[v] = 1;
				indoor[v] = 1;
				for (u32 c : nodes[v].children)
					if (c < nodes.size())
						stack.push_back(c);
			}
		}
		return true;
	}

	bool Baker::ReadSectors(xr_vector<u8>& indoor)
	{
		u32 outdoor;
		if (!IndoorVisuals(m_inputs.level_file, indoor, m_stats.sectors, outdoor))
			return false;
		m_stats.sector_outdoor = outdoor;

		m_portals.clear();
		const u32 portal_bytes = m_inputs.level_file->find_chunk(fsL_PORTALS);
		if (portal_bytes % sizeof(LevelPortal) != 0)
			Msg("! SGI: the level's portal list has an unexpected size; no exterior portals");
		else if (outdoor != u32(-1))
		{
			const u32 count = portal_bytes / sizeof(LevelPortal);
			for (u32 i = 0; i < count; ++i)
			{
				LevelPortal lp;
				m_inputs.level_file->r(&lp, sizeof(lp));
				if ((lp.sector_front == outdoor) == (lp.sector_back == outdoor) || lp.vertices.size() < 3)
					continue;
				Portal P;
				P.index = i;
				P.sector_front = lp.sector_front;
				P.sector_back = lp.sector_back;
				P.count = _min(u32(lp.vertices.size()), 6u);
				P.n.set(0, 0, 0);
				P.box.invalidate();
				for (u32 k = 0; k < P.count; ++k)
				{
					const Fvector& a = lp.vertices[k];
					const Fvector& b = lp.vertices[(k + 1) % P.count];
					P.v[k] = a;
					P.box.modify(a);
					P.n.x += (a.y - b.y) * (a.z + b.z);
					P.n.y += (a.z - b.z) * (a.x + b.x);
					P.n.z += (a.x - b.x) * (a.y + b.y);
				}
				const float len = P.n.magnitude();
				if (len < 1e-6f)
					continue;
				P.n.div(len);
				m_portals.push_back(P);
			}
		}
		m_stats.portals_exterior = u32(m_portals.size());
		return true;
	}

	bool Baker::ReadGeometry()
	{
		SetStage("reading geometry");
		CTimerBase timer;
		timer.Start();

		xr_vector<u8> visual_indoor;
		if (!ReadSectors(visual_indoor))
			return false;

		struct VertexBuffer
		{
			const u8* data;
			u32 count;
			u32 stride;
			int position;
			int normal;
			int tc; // TEXCOORD0
			int tc_type;
			int tangent; // D3DCOLOR; alpha holds the u fraction of static geometry
			int binormal; // D3DCOLOR; alpha holds the v fraction
			int lightmap_uv; // TEXCOORD1, SHORT2 / 32768 (unpack_tc_lmap)
		};
		struct IndexBuffer
		{
			const u16* data;
			u32 count;
		};
		xr_vector<VertexBuffer> vbs;
		xr_vector<IndexBuffer> ibs;
		xr_vector<FSlideWindow> first_window; // per sliding-window item

		IReader* geom = m_inputs.geom_file;
		IReader* fs = geom->open_chunk(fsL_VB);
		if (!fs)
		{
			Msg("! SGI: level.geom has no vertex buffers");
			return false;
		}
		const u32 vb_count = fs->r_u32();
		vbs.resize(vb_count);
		for (u32 i = 0; i < vb_count; ++i)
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
			VertexBuffer& vb = vbs[i];
			vb.position = vb.normal = vb.tc = vb.tangent = vb.binormal = vb.lightmap_uv = -1;
			vb.tc_type = -1;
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
			vb.count = fs->r_u32();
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
		const u32 ib_count = fs->r_u32();
		ibs.resize(ib_count);
		for (u32 i = 0; i < ib_count; ++i)
		{
			IndexBuffer& ib = ibs[i];
			ib.count = fs->r_u32();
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

		fs = geom->open_chunk(fsL_SWIS);
		if (fs)
		{
			const u32 items = fs->r_u32();
			first_window.resize(items);
			for (u32 i = 0; i < items; ++i)
			{
				if (fs->elapsed() < 20)
				{
					first_window.resize(i);
					break;
				}
				fs->advance(16);
				const u32 count = fs->r_u32();
				FSlideWindow& w = first_window[i];
				ZeroMemory(&w, sizeof(w));
				if (u64(count) * sizeof(FSlideWindow) > u64(fs->elapsed()))
				{
					first_window.resize(i);
					break;
				}
				if (count)
					fs->r(&w, sizeof(w));
				if (count > 1)
					fs->advance(int((count - 1) * sizeof(FSlideWindow)));
			}
			fs->close();
		}

		IReader* visuals = m_inputs.level_file->open_chunk(fsL_VISUALS);
		if (!visuals)
		{
			Msg("! SGI: the level file has no visuals");
			return false;
		}

		const u32 shader_count = u32(m_inputs.shader_class.size());
		xr_vector<u32> shader_tris(shader_count, 0);
		u32 unknown_shader_tris = 0;

		for (u32 index = 0;; ++index)
		{
			if (Cancelled())
				break;
			IReader* chunk = visuals->open_chunk(index);
			if (!chunk)
				break;
			ogf_header H;
			if (!chunk->r_chunk_safe(OGF_HEADER, &H, sizeof(H)))
			{
				m_stats.visuals_broken++;
				chunk->close();
				continue;
			}
			int kind = -1;
			switch (H.type)
			{
			case MT_NORMAL: kind = 0;
				break;
			case MT_PROGRESSIVE: kind = 1;
				break;
			case MT_TREE_ST: kind = 2;
				break;
			case MT_TREE_PM: kind = 3;
				break;
			default: break;
			}
			if (kind < 0)
			{
				m_stats.visuals_other++;
				chunk->close();
				continue;
			}
			if (!chunk->find_chunk(OGF_GCONTAINER))
			{
				m_stats.visuals_broken++;
				chunk->close();
				continue;
			}
			const u32 vb_id = chunk->r_u32();
			const u32 vbase = chunk->r_u32();
			const u32 vcount = chunk->r_u32();
			const u32 ib_id = chunk->r_u32();
			u32 ibase = chunk->r_u32();
			u32 icount = chunk->r_u32();

			bool ok = true;
			bool tree = kind >= 2;
			Fmatrix xform;
			xform.identity();
			if (kind == 1)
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
					ibase += sw.offset;
					icount = u32(sw.num_tris) * 3;
				}
			}
			if (ok && tree)
			{
				ok = chunk->find_chunk(OGF_TREEDEF2) != 0;
				if (ok)
					chunk->r(&xform, sizeof(xform));
			}
			if (ok && kind == 3)
			{
				ok = chunk->find_chunk(OGF_SWICONTAINER) != 0;
				if (ok)
				{
					const u32 swi = chunk->r_u32();
					ok = swi < first_window.size();
					if (ok)
					{
						ibase += first_window[swi].offset;
						icount = u32(first_window[swi].num_tris) * 3;
					}
				}
			}
			chunk->close();

			if (!ok || vb_id >= vbs.size() || ib_id >= ibs.size() || u64(vbase) + vcount > vbs[vb_id].count ||
				u64(ibase) + icount > ibs[ib_id].count || vbs[vb_id].position < 0)
			{
				m_stats.visuals_broken++;
				continue;
			}
			m_stats.visuals_read[kind]++;

			const u8 cls = H.shader_id < shader_count ? m_inputs.shader_class[H.shader_id] : SHADER_SKIP;
			if (H.shader_id < shader_count)
				shader_tris[H.shader_id] += icount / 3;
			else
				unknown_shader_tris += icount / 3;
			m_stats.tris_class[cls] += icount / 3;
			if (cls == SHADER_SKIP)
				continue;
			const u8 no_samples = m_inputs.shader_no_samples[H.shader_id];
			const u8 indoor = index < visual_indoor.size() ? visual_indoor[index] : 0;
			const VertexBuffer& vb = vbs[vb_id];
			int texture = cls == SHADER_AREF ? m_inputs.shader_texture[H.shader_id] : -1;
			if (texture >= 0 && vb.tc < 0)
				texture = -1;
			if (cls == SHADER_AREF && texture < 0)
				m_stats.tris_aref_no_uv += icount / 3;
			int vanilla = VANILLA_NONE;
			if (!tree)
			{
				const int lm = m_inputs.shader_lightmap[H.shader_id];
				if (lm >= 0)
					vanilla = (BaseUV(lm) ? vb.tc >= 0 : vb.lightmap_uv >= 0) ? lm : VANILLA_NONE;
				else if (vb.normal >= 0)
					vanilla = VANILLA_VERTEX;
			}

			const u16* indices = ibs[ib_id].data + ibase;
			const u32 base = u32(m_verts.size());
			m_geom_ranges.push_back({u32(m_normal.size()), base, vb_id, vbase, index});
			bool vertex_lit = vanilla == VANILLA_VERTEX && !no_samples;
			for (const VertexVisual& v : m_vertex_visuals)
				vertex_lit = vertex_lit && !(v.vb == vb_id && v.base == vbase);
			if (vertex_lit)
				m_vertex_visuals.push_back(
				    {index, vb_id, vbase, vcount, base, u32(m_vertex_normal.size()), !indoor, H.shader_id});
			const bool tree_lit = tree && vb.normal >= 0 && index < m_inputs.tree_keys.size() && m_inputs.tree_keys[index];
			if (tree_lit)
				m_tree_visuals.push_back(
				    {index, base, vcount, u32(m_tree_normal.size()), xform, u32(m_normal.size()), 0, !no_samples, u32(-1)});
			auto base_uv = [&](const u8* src)
			{
				Fvector2 uv;
				if (vb.tc_type == D3DDECLTYPE_FLOAT2)
					memcpy(&uv, src + vb.tc, sizeof(uv));
				else
				{
					s16 q[2];
					memcpy(q, src + vb.tc, sizeof(q));
					if (vb.tc_type == D3DDECLTYPE_SHORT4)
						uv.set(float(q[0]) * TREE_UV_SCALE, float(q[1]) * TREE_UV_SCALE);
					else
					{
						const float du = vb.tangent >= 0 ? float(src[vb.tangent + 3]) / 255.f : 0.f;
						const float dv = vb.binormal >= 0 ? float(src[vb.binormal + 3]) / 255.f : 0.f;
						uv.set((float(q[0]) + du) * STATIC_UV_SCALE, (float(q[1]) + dv) * STATIC_UV_SCALE);
					}
				}
				return uv;
			};
			for (u32 i = 0; i < vcount; ++i)
			{
				const u8* src = vb.data + size_t(vbase + i) * vb.stride;
				Fvector p;
				memcpy(&p, src + vb.position, sizeof(p));
				if (tree)
					xform.transform_tiny(p);
				m_verts.push_back(p);
				Fvector2 uv;
				uv.set(0.f, 0.f);
				if (texture >= 0)
					uv = base_uv(src);
				m_uv.push_back(uv);
				Fvector2 van;
				van.set(0.f, 0.f);
				if (vanilla == VANILLA_VERTEX)
					van.x = float(src[vb.normal + 3]) / 255.f;
				else if (vanilla >= 0 && BaseUV(vanilla))
					van = base_uv(src);
				else if (vanilla >= 0)
				{
					s16 q[2];
					memcpy(q, src + vb.lightmap_uv, sizeof(q));
					van.set(float(q[0]) / 32768.f, float(q[1]) / 32768.f);
				}
				m_hemi_uv.push_back(van);
				if (vertex_lit)
				{
					Fvector vn = unpack_normal(src + vb.normal);
					m_vertex_normal.push_back(vn.normalize_safe());
					m_vertex_file_normal.push_back(PackNormal8(vn));
				}
				if (tree_lit)
				{
					Fvector vn = unpack_normal(src + vb.normal);
					xform.transform_dir(vn);
					m_tree_normal.push_back(vn.normalize_safe());
					m_tree_hemi.push_back(src[vb.normal + 3]);
				}
			}
			for (u32 t = 0; t + 2 < icount; t += 3)
			{
				const u32 i0 = indices[t], i1 = indices[t + 1], i2 = indices[t + 2];
				if (i0 >= vcount || i1 >= vcount || i2 >= vcount)
				{
					m_stats.tris_degenerate++;
					continue;
				}
				Fvector n;
				n.mknormal_non_normalized(m_verts[base + i0], m_verts[base + i1], m_verts[base + i2]);
				const float len = n.magnitude();
				if (len < 2e-8f)
				{
					m_stats.tris_degenerate++;
					continue;
				}
				n.div(len);
				if (vb.normal >= 0)
				{
					Fvector vn;
					vn.set(0, 0, 0);
					for (u32 k : {i0, i1, i2})
						vn.add(unpack_normal(vb.data + size_t(vbase + k) * vb.stride + vb.normal));
					if (tree)
						xform.transform_dir(vn);
					if (vn.dotproduct(n) < 0.f)
					{
						n.invert();
						m_stats.tris_flipped++;
					}
				}
				m_index.push_back(base + i0);
				m_index.push_back(base + i1);
				m_index.push_back(base + i2);
				m_normal.push_back(n);
				m_class.push_back(cls);
				m_shader.push_back(H.shader_id);
				m_no_samples.push_back(no_samples);
				m_tree_tri.push_back(tree && no_samples ? 1 : 0);
				m_indoor.push_back(indoor);
				m_texture.push_back(texture);
				m_vanilla_source.push_back(vanilla);
				if (no_samples)
					m_stats.tris_no_samples++;
				else if (!indoor)
					m_stats.tris_outdoor++;
			}
			if (tree_lit)
				m_tree_visuals.back().tris = u32(m_normal.size()) - m_tree_visuals.back().tri;
		}
		visuals->close();
		if (Cancelled())
			return false;

		Msg("* SGI: %s shaders by bake class (deferred element of the loaded shader):", m_inputs.level.c_str());
		for (u32 i = 0; i < shader_count; ++i)
			if (shader_tris[i] && m_inputs.shader_class[i] != SHADER_OPAQUE)
				Msg("*   %-13s %8u tris  %s", class_name[m_inputs.shader_class[i]], shader_tris[i], m_inputs.shader_names[i].c_str());
		if (unknown_shader_tris)
			Msg("! SGI: %u triangles use shader ids past the level's shader table; skipped", unknown_shader_tris);

		const u32 tris = u32(m_normal.size());
		if (tris < 2)
		{
			Msg("! SGI: %s has no usable render geometry", m_inputs.level.c_str());
			return false;
		}
		Fbox bounds;
		bounds.invalidate();
		for (u32 t = 0; t < tris; ++t)
			for (u32 k = 0; k < 3; ++k)
				bounds.modify(m_verts[m_index[t * 3 + k]]);
		Fvector size;
		bounds.getsize(size);
		m_ray_range = size.magnitude() + 10.f;

		const float B = float(BRICK_DIM) * m_inputs.spacing;
		m_ranges.clear();
		m_range_boxes.clear();
		for (Fbox box : m_inputs.whole_level ? xr_vector<Fbox>(1, bounds) : m_inputs.boxes)
		{
			box.min.max(bounds.min);
			box.max.min(bounds.max);
			if (box.min.x > box.max.x || box.min.y > box.max.y || box.min.z > box.max.z)
				continue;
			BrickRange r;
			r.lo.set(iFloor(box.min.x / B), iFloor(box.min.y / B), iFloor(box.min.z / B));
			r.hi.set(_max(r.lo.x, iCeil(box.max.x / B) - 1), _max(r.lo.y, iCeil(box.max.y / B) - 1),
			         _max(r.lo.z, iCeil(box.max.z / B) - 1));
			if (m_ranges.empty())
				m_range = r;
			m_range.lo.set(_min(m_range.lo.x, r.lo.x), _min(m_range.lo.y, r.lo.y), _min(m_range.lo.z, r.lo.z));
			m_range.hi.set(_max(m_range.hi.x, r.hi.x), _max(m_range.hi.y, r.hi.y), _max(m_range.hi.z, r.hi.z));
			m_ranges.push_back(r);
			Fbox w;
			w.set(float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B, float(r.hi.x + 1) * B,
			      float(r.hi.y + 1) * B, float(r.hi.z + 1) * B);
			m_range_boxes.push_back(w);
		}
		if (m_ranges.empty())
		{
			Msg("! SGI: the boxes lie outside the level");
			return false;
		}
		m_debris.assign(tris, 0);
		for (u32 k = 0; k < 2; ++k)
		{
			m_exposure[k].reset(new std::atomic<u32>[tris]);
			m_sun_share[k].reset(new std::atomic<u64>[size_t(tris) * 2]);
			for (u32 t = 0; t < tris; ++t)
			{
				m_exposure[k][t].store(0, std::memory_order_relaxed);
				m_sun_share[k][size_t(t) * 2].store(0, std::memory_order_relaxed);
				m_sun_share[k][size_t(t) * 2 + 1].store(0, std::memory_order_relaxed);
			}
		}
		m_stats.ms_read = timer.GetElapsed_ms();
		return true;
	}

	bool Baker::FindDebris()
	{
		SetStage("debris");
		CTimerBase timer;
		timer.Start();

		Fbox region = RangeBox();
		region.grow(DEBRIS_MARGIN);

		CDB::MODEL model;
		xr_vector<u32> opaque_tri;
		xr_vector<u32> aref;
		if (BuildOpaqueModel(region, model, opaque_tri, &aref) && !aref.empty())
		{
			std::atomic<u32> found(0);
			xr_vector<u8> by_twin(aref.size(), 0);
			xr_vector<CDB::COLLIDER> colliders(Threads());
			ParallelFor(u32(aref.size()), [&](u32 job, u32 thread)
			{
				const u32 t = aref[job];
				bool twin = false;
				if (!DebrisTest(t, model, opaque_tri, colliders[thread], nullptr, &twin))
					return;
				m_debris[t] = 1;
				by_twin[job] = twin;
				found.fetch_add(1);
			});
			m_stats.tris_debris = found.load();
			for (size_t job = 0; job < aref.size(); ++job)
				m_stats.tris_debris_twin += by_twin[job];
		}
		m_stats.ms_debris = timer.GetElapsed_ms();
		return !Cancelled();
	}

	bool Baker::FindTwins()
	{
		SetStage("two-sided copies");
		const u32 tris = u32(m_normal.size());
		sgi::FindTwins(
		    tris, [&](u32 t, u32 k) -> const Fvector& { return m_verts[m_index[t * 3 + k]]; },
		    [&](u32 t) -> const Fvector& { return m_normal[t]; },
		    [&](u32 t) { return m_class[t] == SHADER_OPAQUE || m_class[t] == SHADER_AREF ? int(m_class[t]) : -1; }, m_twin);
		for (u32 t = 0; t < tris; ++t)
			if (m_twin[t] != u32(-1))
				m_stats.twin_tris++;
		return !Cancelled();
	}

	bool Baker::ModelBytes()
	{
		SetStage("tree models");
		CTimerBase timer;
		timer.Start();
		m_tree_vanilla = m_tree_hemi;
		m_tree_model_v.assign(m_tree_hemi.size(), -1.f);
		xr_vector<TreeModel>& models = m_result.data.tree_models;
		models.clear();
		xr_vector<u32> first; // per model: its first placement in m_tree_visuals
		std::unordered_map<u64, u32> model_of;
		for (u32 i = 0; i < m_tree_visuals.size(); ++i)
		{
			TreeVisual& v = m_tree_visuals[i];
			v.model = u32(-1);
			const u64 key = v.visual < m_inputs.tree_ranges.size() ? m_inputs.tree_ranges[v.visual].key : 0;
			if (!v.solid || !key)
				continue;
			const auto it = model_of.emplace(key, u32(models.size()));
			if (it.second)
			{
				models.emplace_back();
				models.back().key = key;
				first.push_back(i);
			}
			v.model = it.first->second;
		}
		const u32 count = u32(models.size());

		xr_vector<Fvector> verts;
		xr_vector<u32> indices;
		xr_vector<u32> at;
		xr_vector<BakeSample> points;
		xr_vector<u8> vanilla;
		xr_vector<ThreadStats> thread_stats(Threads());
		for (u32 m = 0; m < count && !Cancelled(); ++m)
		{
			const TreeVisual& rep = m_tree_visuals[first[m]];
			RayModel model;
			verts.clear();
			indices.clear();
			Fbox bounds;
			bounds.invalidate();
			for (const TreeVisual& o : m_tree_visuals)
			{
				if (memcmp(&o.xform, &rep.xform, sizeof(Fmatrix)))
					continue;
				const u32 base = u32(verts.size());
				for (u32 k = 0; k < o.count; ++k)
				{
					verts.push_back(m_verts[o.first + k]);
					bounds.modify(verts.back());
				}
				for (u32 t = o.tri; t < o.tri + o.tris; ++t)
				{
					for (u32 k = 0; k < 3; ++k)
						indices.push_back(base + m_index[t * 3 + k] - o.first);
					model.tri.push_back(t);
				}
			}
			if (verts.size() < 4 || model.tri.size() < 2)
				continue;
			model.tree = xr_new<RayTree>();
			model.tree->Build(&verts[0].x, u32(verts.size()), indices.data(), u32(model.tri.size()));
			for (ThreadStats& ts : thread_stats)
				ts.model = &model;
			Fvector size;
			bounds.getsize(size);
			const float range = size.magnitude() + 1.f;
			Fvector up = rep.xform.j;
			up.normalize_safe();

			// Bake points as PlaceVertices makes them, then the ring over the placement's triangles.
			const u32 n = rep.count;
			points.assign(n, BakeSample());
			ParallelFor(n, [&](u32 i, u32 thread)
			{
				BakeSample& bs = points[i];
				const Fvector& nrm = m_tree_normal[rep.vertex + i];
				bs.n = bs.pn = nrm;
				bs.p.mad(m_verts[rep.first + i], nrm, BAKE_LIFT);
				bool sealed = false;
				bs.p = LiftOff(bs.p, nrm, thread_stats[thread], &sealed);
				bs.pd = nrm.dotproduct(bs.p);
				bs.below = bs.above = 0.f;
				float open = 0.f;
				bs.hidden = nrm.magnitude() < .5f || sealed ||
					!TestPoint(bs.p, nrm, hash_u32(i * 2654435761u + 17u), thread_stats[thread], open);
			});
			Ring ring;
			ring.model = &points;
			ring.vert = rep.first;
			ring.group.resize(n);
			at.resize(n);
			for (u32 i = 0; i < n; ++i)
				ring.group[i] = at[i] = i;
			ring.mesh_first.push_back(0);
			RingMesh(ring, points, rep.first, at, rep.tri, rep.tri + rep.tris);
			ring.mesh_first.push_back(n);
			BuildRing(ring, points, 2, thread_stats);

			xr_vector<u16>& sky_of = models[m].sky;
			sky_of.assign(n, 0);
			vanilla.assign(n, 0);
			const u32 rays = u32(m_model_dirs.size());
			ParallelFor(n, [&](u32 i, u32 thread)
			{
				if (ring.group[i] != i)
					return;
				ThreadStats& ts = thread_stats[thread];
				RingOrigin org[FIT_ORIGINS];
				const u32 origins = m_tree_normal[rep.vertex + i].magnitude() < .5f ? 0 : RingOrigins(ring, i, org, &ts);
				u32 valid[FIT_ORIGINS], count_valid = 0;
				for (u32 k = 0; k < origins; ++k)
					if ((ring.valid[i] >> k) & 1)
						valid[count_valid++] = k;
				if (!count_valid)
				{
					vanilla[i] = 1;
					return;
				}
				Fvector tangent[FIT_ORIGINS], binormal[FIT_ORIGINS];
				for (u32 k = 0; k < count_valid; ++k)
					make_frame(org[valid[k]].n, hash_u32(i * 2654435761u + m + k * 0x9E3779B9u), tangent[k], binormal[k]);
				u32 sky = 0;
				for (u32 r = 0; r < rays; ++r)
				{
					const u32 k = r % count_valid;
					const RingOrigin& o = org[valid[k]];
					const Fvector dir = frame_dir(tangent[k], binormal[k], o.n, m_model_dirs[r]);
					if (dir.dotproduct(up) <= 0.f)
						continue;
					Hit h;
					if (!Trace(o.p, dir, ts, h, range))
						sky++;
				}
				const float V = float(sky) / float(rays);
				sky_of[i] = u16(clampr(iFloor(V * 65535.f + .5f), 0, 65535));
			});
			for (u32 i = 0; i < n; ++i)
			{
				const u32 g = ring.group[i];
				if (g != i)
				{
					sky_of[i] = sky_of[g];
					vanilla[i] = vanilla[g];
				}
				m_stats.model_vanilla += vanilla[i];
				if (vanilla[i])
					models[m].vanilla.push_back(i);
			}
			Fmatrix to_model;
			to_model.invert(rep.xform);
			TreeModel& out = models[m];
			out.shape = m_inputs.tree_ranges[rep.visual].shape;
			out.positions.resize(n);
			out.normals.resize(n);
			for (u32 i = 0; i < n; ++i)
			{
				to_model.transform_tiny(out.positions[i], m_verts[rep.first + i]);
				Fvector nrm;
				to_model.transform_dir(nrm, m_tree_normal[rep.vertex + i]);
				out.normals[i] = PackNormal8(nrm.normalize_safe());
			}
			xr_delete(model.tree);
		}
		for (ThreadStats& ts : thread_stats)
			ts.model = nullptr;
		if (Cancelled())
			return false;

		// Models with bytes, by ascending key.
		xr_vector<u32> order;
		for (u32 m = 0; m < count; ++m)
			if (!models[m].sky.empty())
				order.push_back(m);
			else
				m_stats.model_failed++;
		std::sort(order.begin(), order.end(), [&](u32 a, u32 c) { return models[a].key < models[c].key; });
		xr_vector<u32> renumber(count, u32(-1));
		xr_vector<TreeModel> kept(order.size());
		for (u32 k = 0; k < order.size(); ++k)
		{
			renumber[order[k]] = k;
			kept[k] = std::move(models[order[k]]);
			m_stats.model_vertices += kept[k].sky.size();
		}
		models.swap(kept);
		m_stats.model_ranges = u32(models.size());
		for (TreeVisual& v : m_tree_visuals)
		{
			if (v.model == u32(-1))
				continue;
			v.model = renumber[v.model];
			if (v.model == u32(-1) || models[v.model].sky.size() != v.count)
			{
				v.model = u32(-1);
				continue;
			}
			const TreeModel& model = models[v.model];
			for (u32 k = 0; k < v.count; ++k)
				m_tree_model_v[v.vertex + k] = float(model.sky[k]) / 65535.f;
			for (u32 k : model.vanilla)
				m_tree_model_v[v.vertex + k] = -1.f;
			m_stats.model_placements++;
		}
		m_stats.ms_tree_models = timer.GetElapsed_ms();
		return !Cancelled();
	}

	bool Baker::BuildOpaqueModel(Fbox region, CDB::MODEL& model, xr_vector<u32>& opaque_tri, xr_vector<u32>* aref)
	{
		xr_vector<CDB::TRI> opaque;
		const u32 tris = u32(m_normal.size());
		for (u32 t = 0; t < tris; ++t)
		{
			const Fbox b = TriBox(t);
			if (!region.intersect(b))
				continue;
			if (m_class[t] == SHADER_OPAQUE)
			{
				CDB::TRI tri;
				tri.verts[0] = m_index[t * 3];
				tri.verts[1] = m_index[t * 3 + 1];
				tri.verts[2] = m_index[t * 3 + 2];
				tri.dummy = 0;
				opaque.push_back(tri);
				opaque_tri.push_back(t);
			}
			else if (aref)
				aref->push_back(t);
		}
		if (opaque.size() < 2 || m_verts.size() < 4)
			return false;
		model.build(m_verts.data(), int(m_verts.size()), opaque.data(), int(opaque.size()));
		return true;
	}

	bool Baker::DebrisTest(u32 t, const CDB::MODEL& model, const xr_vector<u32>& opaque_tri, CDB::COLLIDER& collider,
	                       DebrisPoint* report, bool* by_twin) const
	{
		const Fvector& n = m_normal[t];
		const Fvector& v0 = m_verts[m_index[t * 3]];
		const Fvector& v1 = m_verts[m_index[t * 3 + 1]];
		const Fvector& v2 = m_verts[m_index[t * 3 + 2]];
		Fvector centre;
		centre.add(v0, v1).add(v2).div(3.f);
		Fvector points[DEBRIS_POINTS];
		points[0] = centre;
		points[1].lerp(v0, centre, .1f);
		points[2].lerp(v1, centre, .1f);
		points[3].lerp(v2, centre, .1f);
		collider.ray_options(CDB::OPT_ONLYNEAREST);
		bool debris = false;
		bool debris_own = false; // debris without taking a twin's front for a base's back
		for (u32 side = 0; side < 2 && (!debris_own || report); ++side)
		{
			Fvector dir;
			dir.set(n).mul(side ? 1.f : -1.f);
			bool lies = true, lies_own = true;
			for (u32 i = 0; i < DEBRIS_POINTS; ++i)
			{
				Fvector start;
				start.mad(points[i], dir, -.001f);
				collider.ray_query(&model, start, dir, DEBRIS_GAP + .001f);
				const bool hit = collider.r_count() > 0;
				u32 tri = hit ? opaque_tri[collider.r_begin()->id] : 0;
				float cos = hit ? -m_normal[tri].dotproduct(dir) : 0.f;
				// Either copy of a two-sided base may come first: its back is the twin's front.
				const bool twin_back = hit && cos < 0.f && m_twin[tri] != u32(-1);
				if (twin_back)
				{
					tri = m_twin[tri];
					cos = -m_normal[tri].dotproduct(dir);
					lies_own = false;
				}
				if (report)
					report[side * DEBRIS_POINTS + i] = {points[i], hit, hit ? collider.r_begin()->range - .001f : 0.f, tri, cos,
					                                    twin_back};
				if (!hit || cos < DEBRIS_COS)
				{
					lies = false;
					if (!report)
						break;
				}
			}
			debris = debris || lies;
			debris_own = debris_own || (lies && lies_own);
		}
		if (by_twin)
			*by_twin = debris && !debris_own;
		return debris;
	}

	bool Baker::BuildModel()
	{
		SetStage("ray model");
		CTimerBase timer;
		timer.Start();

		xr_vector<u32> indices;
		const u32 count = u32(m_normal.size());
		indices.reserve(size_t(count) * 3);
		m_model_tri.reserve(count);
		for (u32 t = 0; t < count; ++t)
		{
			if (m_debris[t])
				continue;
			indices.push_back(m_index[t * 3]);
			indices.push_back(m_index[t * 3 + 1]);
			indices.push_back(m_index[t * 3 + 2]);
			m_model_tri.push_back(t);
		}
		if (m_model_tri.size() < 2)
		{
			Msg("! SGI: %s has no occluding geometry", m_inputs.level.c_str());
			return false;
		}
		static_assert(sizeof(Fvector) == 3 * sizeof(float), "RayTree::Build reads the vertices as packed floats");
		RayTree::SetFatalHandler(ray_tree_fatal);
		m_ray_tree = xr_new<RayTree>();
		m_ray_tree->Build(&m_verts[0].x, u32(m_verts.size()), indices.data(), u32(m_model_tri.size()));
		m_stats.tris_model = u32(m_model_tri.size());
		m_stats.model_bytes = m_ray_tree->Bytes();
		indices.clear();
		m_bare.tri.clear();
		for (u32 t : m_model_tri)
		{
			if (m_tree_tri[t])
				continue;
			indices.push_back(m_index[t * 3]);
			indices.push_back(m_index[t * 3 + 1]);
			indices.push_back(m_index[t * 3 + 2]);
			m_bare.tri.push_back(t);
		}
		if (m_bare.tri.size() >= 2 && m_bare.tri.size() < m_model_tri.size())
		{
			m_bare.tree = xr_new<RayTree>();
			m_bare.tree->Build(&m_verts[0].x, u32(m_verts.size()), indices.data(), u32(m_bare.tri.size()));
			m_stats.model_bytes += m_bare.tree->Bytes();
		}
		else
			m_bare.tri.clear();
		m_stats.ms_model = timer.GetElapsed_ms();
		return !Cancelled();
	}

	u32 Baker::RangeOf(u32 tri) const
	{
		const auto it = std::upper_bound(m_geom_ranges.begin(), m_geom_ranges.end(), tri,
		                                 [](u32 t, const GeomRange& g) { return t < g.tri; });
		return u32(it - m_geom_ranges.begin()) - 1;
	}

	bool Baker::InShell(u32 tri, const Fvector& centre, const Fvector& n, u32 seed, ThreadStats& ts,
	                    ShellTest* report) const
	{
		Fvector p;
		p.mad(centre, n, BAKE_LIFT);
		const u32 range = RangeOf(tri);
		const u32 count = u32(m_ring_test_dirs.size());
		Fvector t, b;
		make_frame(n, seed, t, b);
		ShellTest st;
		u32 done = 0;
		for (const Fvector& d : m_ring_test_dirs)
		{
			const Fvector dir = frame_dir(t, b, n, d);
			done++;
			Hit h;
			if (Trace(p, dir, ts, h, SHELL_REACH))
			{
				if (OpaqueBack(h.tri, dir))
					st.back++;
				else if (m_class[h.tri] == SHADER_OPAQUE && RangeOf(h.tri) == range)
					st.own++;
			}
			if (!report && (st.back || done - st.own > count - SHELL_NEAR))
				return false;
		}
		if (report)
			*report = st;
		return !st.back && st.own >= SHELL_NEAR;
	}

	bool Baker::InvertedShell(u32 tri, const Fvector& n, ThreadStats& ts, ShellTest* front, ShellTest* back,
	                          bool* back_open) const
	{
		const bool all = front || back || back_open;
		Fvector centre;
		centre.add(m_verts[m_index[tri * 3]], m_verts[m_index[tri * 3 + 1]]).add(m_verts[m_index[tri * 3 + 2]]).div(3.f);
		const u32 seed = hash_u32(tri * 2654435761u + 61u);
		const bool inside = InShell(tri, centre, n, seed, ts, front);
		if (!inside && !all)
			return false;
		Fvector m;
		m.invert(n);
		const bool other = InShell(tri, centre, m, hash_u32(seed + 1u), ts, back);
		if (other && !all)
			return false;
		Fvector q;
		q.mad(centre, m, BAKE_LIFT);
		float open = 0.f;
		const bool outside = TestPoint(q, m, hash_u32(seed + 2u), ts, open);
		if (back_open)
			*back_open = outside;
		return inside && !other && outside;
	}

	bool Baker::FindShells()
	{
		SetStage("thin shells");
		CTimerBase timer;
		timer.Start();
		const u32 tris = u32(m_normal.size());
		m_shell.assign(tris, 0);
		Fbox region = RangeBox();
		region.grow(DEBRIS_MARGIN);
		xr_vector<u32> tested;
		for (u32 t = 0; t < tris; ++t)
			if (m_class[t] == SHADER_OPAQUE && !m_debris[t] && m_twin[t] == u32(-1) && !m_no_samples[t] &&
			    region.intersect(TriBox(t)))
				tested.push_back(t);
		xr_vector<ThreadStats> thread_stats(Threads());
		ParallelFor(u32(tested.size()), [&](u32 job, u32 thread)
		{
			const u32 t = tested[job];
			if (InvertedShell(t, m_normal[t], thread_stats[thread]))
				m_shell[t] = 1;
		});
		if (Cancelled())
			return false;

		struct Visual
		{
			u32 range;
			u32 first; // its first turned triangle
			u32 tris;
			float area;
			Fvector at; // that triangle's first vertex
		};
		xr_vector<Visual> visuals;
		float area = 0.f;
		for (u32 t = 0; t < tris; ++t)
		{
			if (!m_shell[t])
				continue;
			m_normal[t].invert();
			m_stats.tris_shell++;
			const Fvector& a = m_verts[m_index[t * 3]];
			Fvector e1, e2, c;
			e1.sub(m_verts[m_index[t * 3 + 1]], a);
			e2.sub(m_verts[m_index[t * 3 + 2]], a);
			const float s = .5f * c.crossproduct(e1, e2).magnitude();
			area += s;
			const u32 r = RangeOf(t);
			if (visuals.empty() || visuals.back().range != r)
				visuals.push_back({r, t, 0, 0.f, a});
			visuals.back().tris++;
			visuals.back().area += s;
		}

		if (m_stats.tris_shell && !m_vertex_visuals.empty())
		{
			std::unordered_map<u32, Fvector> sum; // vertex of a turned triangle -> its triangles' normals summed
			for (u32 t = 0; t < tris; ++t)
				if (m_shell[t])
					for (u32 k = 0; k < 3; ++k)
						sum.emplace(m_index[t * 3 + k], Fvector().set(0.f, 0.f, 0.f));
			for (u32 t = 0; t < tris; ++t)
				for (u32 k = 0; k < 3; ++k)
				{
					const auto it = sum.find(m_index[t * 3 + k]);
					if (it != sum.end())
						it->second.add(m_normal[t]);
				}
			for (const auto& it : sum)
			{
				const auto v = std::upper_bound(m_vertex_visuals.begin(), m_vertex_visuals.end(), it.first,
				                                [](u32 vert, const VertexVisual& vv) { return vert < vv.first; });
				if (v == m_vertex_visuals.begin())
					continue;
				const VertexVisual& vv = *(v - 1);
				if (it.first >= vv.first + vv.count)
					continue;
				Fvector& vn = m_vertex_normal[vv.normal + it.first - vv.first];
				if (vn.dotproduct(it.second) < 0.f)
				{
					vn.invert();
					m_stats.shell_vertex_normals++;
				}
			}
		}

		Msg("* SGI: thin inverted shells: %u of %u tested triangles (%.1f m2) turned, their modelled back taken as their "
		    "front; %u vertex-lit vertex normals turned with them",
		    m_stats.tris_shell, u32(tested.size()), area, m_stats.shell_vertex_normals);
		std::sort(visuals.begin(), visuals.end(), [](const Visual& a, const Visual& b)
		{
			return a.tris != b.tris ? a.tris > b.tris : a.range < b.range;
		});
		for (u32 i = 0; i < visuals.size() && i < SHELL_LOG_TOP; ++i)
		{
			const Visual& v = visuals[i];
			Msg("*   %u triangles (%.2f m2) of %s, visual %u, e.g. at %.2f %.2f %.2f", v.tris, v.area,
			    ShaderName(v.first), m_geom_ranges[v.range].visual, v.at.x, v.at.y, v.at.z);
		}
		m_stats.ms_shells = timer.GetElapsed_ms();
		return !Cancelled();
	}
}
