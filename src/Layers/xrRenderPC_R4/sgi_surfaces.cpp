#include "stdafx.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../xrRender/FBasicVisual.h"
#include "../xrRender/FVisual.h"
#include "../xrRender/FTreeVisual.h"
#include "../xrRender/r__sector.h"
#include "../xrRender/ResourceManager.h"
#include "../xrRender/dxRenderDeviceRender.h"
#include "../xrRenderDX10/dx10BufferUtils.h"
#include "../../xrEngine/xrLevel.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

using namespace sgi_internal;

namespace
{
	bool hemi_lightmap(const shared_str& name) { return strncmp(name.c_str(), "lmap#", 5) == 0; }

	const u32 VERTEX_PERIOD_MS = 1000; // surfaces: vertex hemi and lightmap copies rewritten at most this often
	const u32 TREES_PER_FRAME = 1024; // tree placements refitted a frame (CSgi::UpdateTrees)
	const u32 PLANE_BUDGET = 262144; // surface records of the next hour's plane gathered per frame

	// sgi_surface.h
	const u32 SGI_S_INDOOR = 1;
	const u32 SGI_S_OUTDOOR = 2;
	const u32 SGI_S_GUTTER = 4;
	const u32 SGI_S_VANILLA = 8;
	struct SurfaceConstants
	{
		float time[4];
		float encode[4];
		int range[4];
		int target[4];
	};
	static_assert(sizeof(SurfaceConstants) == 64, "sgi_surface cbuffer");

	ID3D11Buffer* make_buffer(UINT bytes, UINT bind, UINT misc, UINT stride, D3D11_USAGE usage, const void* data)
	{
		D3D11_BUFFER_DESC desc;
		desc.ByteWidth = bytes;
		desc.Usage = usage;
		desc.BindFlags = bind;
		desc.CPUAccessFlags = 0;
		desc.MiscFlags = misc;
		desc.StructureByteStride = stride;
		D3D11_SUBRESOURCE_DATA init;
		init.pSysMem = data;
		init.SysMemPitch = 0;
		init.SysMemSlicePitch = 0;
		ID3D11Buffer* b = nullptr;
		if (FAILED(HW.pDevice->CreateBuffer(&desc, data ? &init : nullptr, &b)))
			return nullptr;
		return b;
	}

	bool make_raw_view(ID3D11Buffer* buffer, u32 words, ID3D11ShaderResourceView*& srv)
	{
		D3D11_SHADER_RESOURCE_VIEW_DESC v;
		ZeroMemory(&v, sizeof(v));
		v.Format = DXGI_FORMAT_R32_TYPELESS;
		v.ViewDimension = D3D11_SRV_DIMENSION_BUFFEREX;
		v.BufferEx.FirstElement = 0;
		v.BufferEx.NumElements = words;
		v.BufferEx.Flags = D3D11_BUFFEREX_SRV_FLAG_RAW;
		return SUCCEEDED(HW.pDevice->CreateShaderResourceView(buffer, &v, &srv));
	}

	// An immutable raw buffer of words (ByteAddressBuffer) and its view; false when either cannot be made (0 words too).
	bool make_raw(const u32* data, u32 words, ID3D11Buffer*& buffer, ID3D11ShaderResourceView*& srv)
	{
		srv = nullptr;
		buffer = words ? make_buffer(words * 4, D3D11_BIND_SHADER_RESOURCE, D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS, 0,
		                             D3D11_USAGE_IMMUTABLE, data)
		               : nullptr;
		if (!buffer)
			return false;
		if (!make_raw_view(buffer, words, srv))
		{
			_RELEASE(buffer);
			return false;
		}
		return true;
	}

	bool writable_buffer(ID3DVertexBuffer* vb)
	{
		D3D11_BUFFER_DESC d;
		vb->GetDesc(&d);
		return (d.BindFlags & D3D11_BIND_UNORDERED_ACCESS) && (d.MiscFlags & D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS);
	}

	struct GeomBuffer
	{
		u32 stride;
		int position; // offset of the FLOAT3 position, -1 without
		int normal; // offset of the D3DCOLOR normal, -1 without
		u32 count;
		const u8* data;
	};

	// The vertex buffers of level.geom in order, up to the first one that is malformed; data points into geom.
	xr_vector<GeomBuffer> read_geom_buffers(IReader* geom)
	{
		xr_vector<GeomBuffer> buffers;
		if (IReader* fs = geom->open_chunk(fsL_VB))
		{
			buffers.resize(fs->r_u32());
			for (u32 i = 0; i < buffers.size(); ++i)
			{
				D3DVERTEXELEMENT9 dcl[MAXD3DDECLLENGTH + 1];
				u32 elements = 0;
				bool ok = true;
				for (;;)
				{
					if (elements > MAXD3DDECLLENGTH || fs->elapsed() < int(sizeof(D3DVERTEXELEMENT9)))
					{
						ok = false;
						break;
					}
					fs->r(&dcl[elements], sizeof(D3DVERTEXELEMENT9));
					if (dcl[elements++].Stream == 0xFF)
						break;
				}
				GeomBuffer& b = buffers[i];
				b.position = -1;
				b.normal = -1;
				for (u32 e = 0; ok && e + 1 < elements; ++e)
				{
					if (dcl[e].Usage == D3DDECLUSAGE_NORMAL && dcl[e].UsageIndex == 0 && dcl[e].Type == D3DDECLTYPE_D3DCOLOR)
						b.normal = dcl[e].Offset;
					if (dcl[e].Usage == D3DDECLUSAGE_POSITION && dcl[e].UsageIndex == 0 && dcl[e].Type == D3DDECLTYPE_FLOAT3)
						b.position = dcl[e].Offset;
				}
				b.stride = ok ? D3DXGetDeclVertexSize(dcl, 0) : 0;
				b.count = ok && fs->elapsed() >= 4 ? fs->r_u32() : 0;
				b.data = (const u8*)fs->pointer();
				if (!ok || u64(b.count) * b.stride > u64(fs->elapsed()))
				{
					buffers.resize(i);
					break;
				}
				fs->advance(int(b.count * b.stride));
			}
			fs->close();
		}
		return buffers;
	}

	// A solid tree model's baked bytes on a loaded vertex range of its shape: per loaded vertex the sky of the baked
	// vertex within MODEL_REACH of its position whose normal is the closest; a vertex without one, or whose baked one
	// keeps vanilla's byte, keeps vanilla's byte (vanilla, ascending).
	void remap_tree_model(const sgi::TreeModel& m, const GeomBuffer& b, u32 vbase, u32 count, xr_vector<u16>& sky,
	                      xr_vector<u32>& vanilla)
	{
		const float MODEL_REACH = .001f; // metres
		auto cell_key = [](int x, int y, int z)
		{ return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF); };
		std::unordered_map<u64, xr_vector<u32>> grid;
		for (u32 j = 0; j < m.positions.size(); ++j)
		{
			const Fvector& p = m.positions[j];
			const u64 cell = cell_key(iFloor(p.x / MODEL_REACH), iFloor(p.y / MODEL_REACH), iFloor(p.z / MODEL_REACH));
			grid[cell].push_back(j);
		}
		xr_vector<u8> baked_vanilla(m.sky.size(), 0);
		for (const u32 j : m.vanilla)
			baked_vanilla[j] = 1;
		sky.assign(count, 0);
		vanilla.clear();
		for (u32 k = 0; k < count; ++k)
		{
			const u8* src = b.data + size_t(vbase + k) * b.stride;
			Fvector p, n;
			memcpy(&p, src + b.position, sizeof(p));
			n.set(float(src[b.normal + 2]) / 127.5f - 1.f, float(src[b.normal + 1]) / 127.5f - 1.f,
			      float(src[b.normal]) / 127.5f - 1.f);
			n.normalize_safe();
			const int cx = iFloor(p.x / MODEL_REACH), cy = iFloor(p.y / MODEL_REACH), cz = iFloor(p.z / MODEL_REACH);
			u32 best = u32(-1);
			float best_dot = -flt_max;
			for (int dx = -1; dx <= 1; ++dx)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dz = -1; dz <= 1; ++dz)
					{
						const auto it = grid.find(cell_key(cx + dx, cy + dy, cz + dz));
						if (it == grid.end())
							continue;
						for (const u32 j : it->second)
						{
							if (m.positions[j].distance_to(p) > MODEL_REACH)
								continue;
							const float dot = sgi::UnpackNormal8(m.normals[j]).dotproduct(n);
							if (dot > best_dot)
							{
								best = j;
								best_dot = dot;
							}
						}
					}
			if (best == u32(-1) || baked_vanilla[best])
				vanilla.push_back(k);
			else
				sky[k] = m.sky[best];
		}
	}

	// Why the loaded texture of a lightmap cannot be patched from its file, null when it can; reads the file into img and
	// the texture's description into desc.
	LPCSTR texel_map_problem(const sgi::TexelMap& map, ID3DBaseTexture* original, D3D11_TEXTURE2D_DESC& desc,
	                         sgi::AlphaImage& img)
	{
		LPCSTR problem = nullptr;
		ZeroMemory(&desc, sizeof(desc));
		if (!original)
			problem = "not loaded";
		else
		{
			D3D_RESOURCE_DIMENSION type;
			original->GetType(&type);
			if (type != D3D_RESOURCE_DIMENSION_TEXTURE2D)
				problem = "not a 2D texture";
			else
				((ID3DTexture2D*)original)->GetDesc(&desc);
		}
		if (!problem)
		{
			string_path fn;
			IReader* file = FS.exist(fn, "$level$", map.name.c_str(), ".dds") ? FS.r_open(fn) : nullptr;
			LPCSTR error = nullptr;
			if (!file)
				problem = "file not found";
			else if (!sgi::ReadAlphaImage(file, img, error))
				problem = error;
			if (file)
				FS.r_close(file);
		}
		if (!problem)
		{
			bool format = false;
			switch (desc.Format)
			{
			case DXGI_FORMAT_BC2_UNORM:
			case DXGI_FORMAT_BC2_UNORM_SRGB:
				format = img.format == 2;
				break;
			case DXGI_FORMAT_BC3_UNORM:
			case DXGI_FORMAT_BC3_UNORM_SRGB:
				format = img.format == 3;
				break;
			case DXGI_FORMAT_R8G8B8A8_UNORM:
			case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
			case DXGI_FORMAT_B8G8R8A8_UNORM:
			case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
				format = img.format == 4 && img.alpha_byte == 3;
				break;
			default:
				break;
			}
			if (img.width != map.width || img.height != map.height)
				problem = "its size differs from the bake's";
			else if (!format || desc.Width != img.width || desc.Height != img.height || desc.MipLevels != img.Mips() ||
				desc.ArraySize != 1)
				problem = "the loaded texture differs from its file";
			else if (u64(img.width) * img.height > (1ull << 24))
				problem = "too large for the texel records";
		}
		return problem;
	}

	// The copy of a lightmap (desc: the original's description) in format, holding per mip planes[mip] (texel_bytes a
	// texel, rows of the mip's width) or, without planes, the file's image; and its views per mip. False when any cannot
	// be made, the ones made are left in the outputs.
	bool make_texel_copy(const sgi::AlphaImage& img, D3D11_TEXTURE2D_DESC desc, DXGI_FORMAT format,
	                     const xr_vector<xr_vector<u8>>& planes, u32 texel_bytes, ID3DTexture2D*& patched,
	                     xr_vector<ID3D11RenderTargetView*>& rtv, xr_vector<ID3D11ShaderResourceView*>& srv)
	{
		const u32 mips = img.Mips();
		D3D11_SUBRESOURCE_DATA init[D3D11_REQ_MIP_LEVELS];
		for (u32 mip = 0; mip < mips; ++mip)
		{
			init[mip].pSysMem = planes.empty() ? img.data.data() + img.mip_offset[mip] : planes[mip].data();
			init[mip].SysMemPitch = planes.empty() ? img.mip_pitch[mip] : img.MipWidth(mip) * texel_bytes;
			init[mip].SysMemSlicePitch = 0;
		}
		desc.Format = format;
		desc.Usage = D3D11_USAGE_DEFAULT;
		desc.CPUAccessFlags = 0;
		desc.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
		desc.MiscFlags = 0;
		bool ok = SUCCEEDED(HW.pDevice->CreateTexture2D(&desc, init, &patched));
		rtv.assign(mips, nullptr);
		srv.assign(mips, nullptr);
		for (u32 mip = 0; ok && mip < mips; ++mip)
		{
			D3D11_RENDER_TARGET_VIEW_DESC rv;
			ZeroMemory(&rv, sizeof(rv));
			rv.Format = desc.Format;
			rv.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
			rv.Texture2D.MipSlice = mip;
			D3D11_SHADER_RESOURCE_VIEW_DESC sv;
			ZeroMemory(&sv, sizeof(sv));
			sv.Format = desc.Format;
			sv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
			sv.Texture2D.MostDetailedMip = mip;
			sv.Texture2D.MipLevels = 1;
			ok = SUCCEEDED(HW.pDevice->CreateRenderTargetView(patched, &rv, &rtv[mip])) &&
				SUCCEEDED(HW.pDevice->CreateShaderResourceView(patched, &sv, &srv[mip]));
		}
		return ok;
	}

	// The texels of map next to a baked one (8-neighbours) that are not baked, ascending, each with the record of the
	// baked neighbour it copies: the darkest side neighbour (sky visibility plus mean sun bounce), else the darkest
	// diagonal one. A gutter texel between two charts is read by both: the darker keeps one side's light out of the
	// other.
	void texel_gutter(const sgi::TexelMap& map, const sgi::Encoding& enc, xr_vector<std::pair<u32, u32>>& gutter)
	{
		gutter.clear();
		const u32 w = map.width, h = map.height;
		const xr_vector<sgi::TexelLight>& baked = map.texels;
		xr_vector<u32> is_baked((size_t(w) * h + 31) / 32, 0), seen(is_baked.size(), 0);
		auto test = [](const xr_vector<u32>& bits, u32 t) { return (bits[t >> 5] >> (t & 31)) & 1; };
		for (const sgi::TexelLight& l : baked)
			is_baked[l.texel >> 5] |= 1u << (l.texel & 31);
		// Side neighbours, then diagonal ones, each in ascending texel order.
		const int around[8][2] = {{0, -1}, {-1, 0}, {1, 0}, {0, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1}};
		xr_vector<u32> texels;
		for (const sgi::TexelLight& l : baked)
		{
			const int x = int(l.texel % w), y = int(l.texel / w);
			for (const int* d : around)
			{
				const int nx = x + d[0], ny = y + d[1];
				if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h))
					continue;
				const u32 t = u32(ny) * w + u32(nx);
				if (test(is_baked, t) || test(seen, t))
					continue;
				seen[t >> 5] |= 1u << (t & 31);
				texels.push_back(t);
			}
		}
		std::sort(texels.begin(), texels.end());
		auto light = [&](const sgi::TexelLight& l)
		{
			float sun = 0.f;
			for (u32 hour = 0; hour < sgi::SUN_HOURS; ++hour)
				sun += sgi::UnpackSun(enc, l.sun, l.info, hour);
			return sgi::HalfToFloat(u16(l.info)) + sun / float(sgi::SUN_HOURS);
		};
		gutter.resize(texels.size());
		sgi_internal::parallel_for(u32(texels.size()), 4096, [&](u32 i, u32)
		{
			const u32 t = texels[i];
			const int x = int(t % w), y = int(t / w);
			u32 best = u32(-1);
			float best_light = flt_max;
			for (u32 k = 0; k < 8; ++k)
			{
				if (k == 4 && best != u32(-1))
					break;
				const int nx = x + around[k][0], ny = y + around[k][1];
				if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h))
					continue;
				const u32 s = u32(ny) * w + u32(nx);
				if (!test(is_baked, s))
					continue;
				auto it = std::lower_bound(baked.begin(), baked.end(), s,
				                           [](const sgi::TexelLight& l, u32 v) { return l.texel < v; });
				const float v = light(*it);
				if (v < best_light)
				{
					best = u32(it - baked.begin());
					best_light = v;
				}
			}
			gutter[i] = {t, best};
		});
	}

	// level: the baked and gutter texels of the top mip. Per mip below it, mip after mip into list, the texels whose
	// footprint holds one of them; first and count per mip (mip 0 unused).
	void texel_mip_footprints(const sgi::AlphaImage& img, xr_vector<u32> level, u32 mips, xr_vector<u32>& list,
	                          xr_vector<u32>& first, xr_vector<u32>& count)
	{
		first.assign(mips, 0);
		count.assign(mips, 0);
		for (u32 mip = 1; mip < mips; ++mip)
		{
			const u32 pw = img.MipWidth(mip - 1), w = img.MipWidth(mip);
			for (u32& t : level)
				t = (t / pw) / 2 * w + (t % pw) / 2;
			std::sort(level.begin(), level.end());
			level.erase(std::unique(level.begin(), level.end()), level.end());
			first[mip] = u32(list.size());
			count[mip] = u32(level.size());
			list.insert(list.end(), level.begin(), level.end());
		}
	}
}

void CSgi::BuildVertexPatches()
{
	ReleaseVertexPatches();
	m_point_vertices.clear();
	if (m_data.vertices.empty() && m_data.collapsed.empty())
		return;
	string_path fn;
	if (!FS.exist(fn, "$level$", "level.geom"))
		return;
	IReader* geom = FS.r_open(fn);
	if (!geom)
	{
		Msg("! SGI: cannot open %s", fn);
		return;
	}
	CTimerBase timer;
	timer.Start();
	const xr_vector<GeomBuffer> buffers = read_geom_buffers(geom);

	const sgi::Encoding& enc = m_data.Scene().encoding;
	u32 skipped = 0, unwritable = 0;
	for (u32 r = 0; r < m_data.vertices.size(); ++r)
	{
		const sgi::VertexRange& range = m_data.vertices[r];
		const u32 n = u32(range.lights.size());
		dxRender_Visual* v = range.visual < RImplementation.Visuals.size() ? RImplementation.Visuals[range.visual] : nullptr;
		Fvisual* fv = v && (v->Type == MT_NORMAL || v->Type == MT_PROGRESSIVE) ? (Fvisual*)v : nullptr;
		if (!fv || !n || range.vb >= buffers.size() || buffers[range.vb].normal < 0 ||
			u64(range.base) + n > buffers[range.vb].count || fv->p_rm_Vertices != RImplementation.getVB(int(range.vb)) ||
			fv->vBase != range.base || fv->vCount != n)
		{
			skipped++;
			continue;
		}
		const GeomBuffer& b = buffers[range.vb];
		if (b.stride % 4 || u32(b.normal) % 4 || !writable_buffer(fv->p_rm_Vertices))
		{
			unwritable++;
			continue;
		}
		VertexPatch p;
		p.vb = fv->p_rm_Vertices;
		p.vb->AddRef();
		p.vb_index = range.vb;
		p.base = range.base;
		p.range = r;
		p.outdoor = range.outdoor;
		p.visual = v;
		p.first = 0;
		p.vanilla.resize(n);
		for (u32 i = 0; i < n; ++i)
			p.vanilla[i] = b.data[(size_t(range.base) + i) * b.stride + u32(b.normal) + 3];
		p.sky = 0.f;
		p.sky_rgb.set(0.f, 0.f, 0.f);
		for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		{
			p.sun[h] = 0.f;
			p.sun_rgb[h].set(0.f, 0.f, 0.f);
		}
		if (!range.outdoor)
			for (const sgi::VertexLight& l : range.lights)
			{
				p.sky += l.sky;
				p.sky_rgb.mad(sgi::UnpackColour(enc, l.colour, false), l.sky);
				const Fvector sun_chroma = sgi::UnpackColour(enc, l.colour, true);
				for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
				{
					const float t = sgi::UnpackSun(enc, l.sun, l.info, h);
					p.sun[h] += t;
					p.sun_rgb[h].mad(sun_chroma, t);
				}
			}
		// Its baked vertices for the point index: not inside geometry, outdoors with a baked share.
		if (b.position >= 0)
			for (u32 i = 0; i < n; ++i)
			{
				const sgi::VertexLight& l = range.lights[i];
				if (range.outdoor ? !(l.info & 0xFF) : (l.info & sgi::INFO_HIDDEN) != 0)
					continue;
				const u8* vertex = b.data + (size_t(range.base) + i) * b.stride;
				PointVertex pv;
				CopyMemory(&pv.p, vertex + b.position, sizeof(Fvector));
				const u8* nb = vertex + b.normal;
				pv.n.set(float(nb[2]) / 127.5f - 1.f, float(nb[1]) / 127.5f - 1.f, float(nb[0]) / 127.5f - 1.f);
				pv.n.normalize_safe();
				pv.range = r;
				pv.index = i;
				m_point_vertices.push_back(pv);
			}
		m_vertex_outdoor_patches = m_vertex_outdoor_patches || range.outdoor;
		if (range.outdoor)
			v->sgi_texel = true;
		else
			v->sgi_vertex = true;
		m_vertex_patches.push_back(std::move(p));
	}

	// Records grouped by vertex buffer, one dispatch each.
	std::stable_sort(m_vertex_patches.begin(), m_vertex_patches.end(),
	                 [](const VertexPatch& a, const VertexPatch& b) { return a.vb_index < b.vb_index; });
	xr_vector<u32> records;
	u32 last_vb = u32(-1);
	bool ok = true;
	for (VertexPatch& p : m_vertex_patches)
	{
		const GeomBuffer& b = buffers[p.vb_index];
		const xr_vector<sgi::VertexLight>& lights = m_data.vertices[p.range].lights;
		p.first = m_vertex_count;
		for (u32 i = 0; i < lights.size(); ++i)
		{
			const sgi::VertexLight& l = lights[i];
			u32 sky;
			CopyMemory(&sky, &l.sky, sizeof(sky));
			records.push_back((p.base + i) * b.stride + u32(b.normal));
			records.push_back(sky);
			records.push_back(l.info);
			records.push_back(u32(p.vanilla[i]) | (p.outdoor ? 0x100u : 0u));
		}
		m_vertex_count += u32(lights.size());
		if (p.vb_index != last_vb)
		{
			last_vb = p.vb_index;
			D3D11_BUFFER_DESC d;
			p.vb->GetDesc(&d);
			D3D11_UNORDERED_ACCESS_VIEW_DESC u;
			ZeroMemory(&u, sizeof(u));
			u.Format = DXGI_FORMAT_R32_TYPELESS;
			u.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
			u.Buffer.FirstElement = 0;
			u.Buffer.NumElements = d.ByteWidth / 4;
			u.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
			VertexJob job;
			job.uav = nullptr;
			job.first = p.first;
			job.count = 0;
			ok = ok && SUCCEEDED(HW.pDevice->CreateUnorderedAccessView(p.vb, &u, &job.uav));
			m_vertex_jobs.push_back(job);
		}
		m_vertex_jobs.back().count += u32(lights.size());
	}
	FS.r_close(geom);
	const u32 range_vertices = m_vertex_count;
	if (!BuildCollapsedMeshes(records))
		Msg("! SGI: the collapsed chart meshes cannot be put on the GPU; their pixels keep their lightmap texels");
	if (!m_vertex_jobs.empty() &&
		(!ok || !make_raw(records.data(), u32(records.size()), m_vertex_records, m_vertex_records_srv)))
	{
		Msg("! SGI: the vertex records cannot be put on the GPU; vertex-lit visuals keep vanilla lighting");
		ReleaseVertexPatches();
		return;
	}
	Msg("* SGI: %u vertex-lit visuals lit per vertex, %u vertices; %u collapsed chart meshes, %u vertices, in %u draws "
	    "(%.1f KB of records on the GPU, %u ms)",
	    u32(m_vertex_patches.size()), range_vertices, u32(m_data.collapsed.size()), m_vertex_count - range_vertices,
	    u32(m_collapsed_draws.size()),
	    double(m_vertex_count) * 16.0 / 1024.0, timer.GetElapsed_ms());
	if (skipped)
		Msg("! SGI: %u vertex ranges of level.sgi do not match the loaded visuals; they keep vanilla lighting", skipped);
	if (unwritable)
		Msg("! SGI: %u vertex ranges lie in level vertex buffers the GPU cannot write; they keep vanilla lighting",
		    unwritable);
}

bool CSgi::BuildCollapsedMeshes(xr_vector<u32>& records)
{
	u32 vertices = 0, indices = 0;
	for (const sgi::CollapsedMesh& m : m_data.collapsed)
	{
		vertices += u32(m.positions.size());
		indices += u32(m.indices.size());
	}
	if (!vertices || !indices)
		return true;
	const u32 stride = 20;
	xr_vector<u32> vb(size_t(vertices) * stride / 4, 0);
	xr_vector<u16> ib;
	ib.reserve(indices);
	const size_t records_before = records.size();
	const bool outdoor_before = m_vertex_outdoor_patches;
	auto fail = [&]()
	{
		records.resize(records_before);
		m_vertex_count = m_collapsed_first;
		m_vertex_outdoor_patches = outdoor_before;
		m_collapsed_draws.clear();
		_RELEASE(m_collapsed_ib);
		_RELEASE(m_collapsed_vb);
		return false;
	};
	m_collapsed_first = m_vertex_count;
	u32 base = 0;
	for (const sgi::CollapsedMesh& m : m_data.collapsed)
	{
		const u32 n = u32(m.positions.size());
		for (u32 i = 0; i < n; ++i)
		{
			CopyMemory(&vb[size_t(base + i) * stride / 4], &m.positions[i], sizeof(Fvector));
			const sgi::VertexLight& l = m.lights[i];
			vb[size_t(base + i) * stride / 4 + 4] = l.colour;
			u32 sky;
			CopyMemory(&sky, &l.sky, sizeof(sky));
			records.push_back((base + i) * stride + 12);
			records.push_back(sky);
			records.push_back(l.info);
			records.push_back(0x700u);
		}
		// Meshes share a draw while its vertices span at most 65536 (16-bit indices, from the draw's base vertex).
		if (!m.indices.empty())
		{
			if (m_collapsed_draws.empty() || base + n - m_collapsed_draws.back().base > 65536)
				m_collapsed_draws.push_back({base, 0, u32(ib.size()), 0});
			CollapsedDraw& d = m_collapsed_draws.back();
			const u32 offset = base - d.base;
			for (u16 k : m.indices)
				ib.push_back(u16(k + offset));
			d.vertices = base + n - d.base;
			d.tris += u32(m.indices.size() / 3);
		}
		base += n;
	}
	m_vertex_count += vertices;
	m_vertex_outdoor_patches = true;
	m_collapsed_vb = make_buffer(vertices * stride, D3D11_BIND_VERTEX_BUFFER | D3D11_BIND_UNORDERED_ACCESS,
	                             D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS, 0, D3D11_USAGE_DEFAULT, vb.data());
	if (!m_collapsed_vb ||
		FAILED(dx10BufferUtils::CreateIndexBuffer(&m_collapsed_ib, ib.data(), UINT(ib.size() * sizeof(u16)))))
		return fail();
	D3D11_UNORDERED_ACCESS_VIEW_DESC u;
	ZeroMemory(&u, sizeof(u));
	u.Format = DXGI_FORMAT_R32_TYPELESS;
	u.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
	u.Buffer.FirstElement = 0;
	u.Buffer.NumElements = vertices * stride / 4;
	u.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
	VertexJob job;
	job.uav = nullptr;
	job.first = m_collapsed_first;
	job.count = vertices;
	if (FAILED(HW.pDevice->CreateUnorderedAccessView(m_collapsed_vb, &u, &job.uav)))
		return fail();
	m_vertex_jobs.push_back(job);
	static D3DVERTEXELEMENT9 decl[] = {
		{0, 0, D3DDECLTYPE_FLOAT3, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_POSITION, 0},
		{0, 12, D3DDECLTYPE_D3DCOLOR, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_COLOR, 0},
		{0, 16, D3DDECLTYPE_UBYTE4N, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_TEXCOORD, 0},
		D3DDECL_END()};
	m_collapsed_geom.create(decl, m_collapsed_vb, m_collapsed_ib);
	return true;
}

void CSgi::ReleaseVertexPatches()
{
	if ((m_vertex_on || m_vertex_outdoor_on) && !m_vertex_jobs.empty() && m_surface_cs && m_surface_cb)
	{
		BeginSurfacePass();
		DispatchVertices(0);
		EndSurfacePass();
	}
	for (VertexPatch& p : m_vertex_patches)
	{
		if (p.outdoor)
			p.visual->sgi_texel = false;
		p.visual->sgi_vertex = false;
		p.visual->sgi_sun_share = 0.f;
		p.visual->sgi_colour.set(1.f, 1.f, 1.f);
		_RELEASE(p.vb);
	}
	for (VertexJob& j : m_vertex_jobs)
		_RELEASE(j.uav);
	m_vertex_patches.clear();
	m_vertex_jobs.clear();
	m_collapsed_draws.clear();
	m_collapsed_geom.destroy();
	_RELEASE(m_collapsed_ib);
	_RELEASE(m_collapsed_vb);
	m_collapsed_first = 0;
	_RELEASE(m_vertex_records_srv);
	_RELEASE(m_vertex_records);
	m_vertex_count = 0;
	m_vertex_on = false;
	m_vertex_outdoor_on = false;
	m_vertex_outdoor_patches = false;
}

void CSgi::BuildTexelPatches()
{
	ReleaseTexelPatches();
	if (m_data.texels.empty())
		return;
	CTimerBase timer;
	timer.Start();
	u64 texels = 0, gutter_texels = 0, bytes = 0;
	u32 plane = m_vertex_count;
	xr_vector<std::pair<u32, u32>> gutter;
	for (u32 m = 0; m < m_data.texels.size(); ++m)
	{
		const sgi::TexelMap& map = m_data.texels[m];
		if (map.texels.empty())
			continue;
		// Textures load on first use; loaded now, a later Load keeps the copy once it is bound.
		CTexture* tex = DEV->_FindTexture(map.name.c_str());
		if (tex && !tex->flags.bLoaded)
			tex->Load();
		ID3DBaseTexture* original = tex ? tex->surface_get() : nullptr;
		D3D11_TEXTURE2D_DESC desc;
		sgi::AlphaImage img;
		LPCSTR problem = texel_map_problem(map, original, desc, img);
		TexelPatch p;
		p.a8 = img.format != 4 && hemi_lightmap(map.name);
		const bool decoded = img.format != 4 && !p.a8;
		const bool srgb = desc.Format == DXGI_FORMAT_BC2_UNORM_SRGB || desc.Format == DXGI_FORMAT_BC3_UNORM_SRGB;
		const DXGI_FORMAT copy = p.a8 ? DXGI_FORMAT_A8_UNORM
			: decoded ? (srgb ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM)
			: desc.Format;
		if (!problem)
		{
			UINT support = 0;
			if (FAILED(HW.pDevice->CheckFormatSupport(copy, &support)) || !(support & D3D11_FORMAT_SUPPORT_RENDER_TARGET))
				problem = "its copy's format cannot be drawn into";
		}
		if (problem)
		{
			Msg("! SGI: lightmap %s: %s; its outdoor texels keep vanilla lighting", map.name.c_str(), problem);
			_RELEASE(original);
			continue;
		}

		const u32 mips = img.Mips();
		xr_vector<xr_vector<u8>> alpha(mips), rgba(decoded ? mips : 0);
		for (u32 mip = 0; mip < mips; ++mip)
		{
			img.DecodeAlpha(mip, alpha[mip]);
			if (decoded)
				img.DecodeRgba(mip, rgba[mip]);
		}
		p.patched = nullptr;
		p.records = nullptr;
		p.records_srv = nullptr;
		p.mip_list = nullptr;
		p.mip_list_srv = nullptr;
		bool ok = make_texel_copy(img, desc, copy, p.a8 ? alpha : rgba, p.a8 ? 1 : 4, p.patched, p.rtv, p.srv);
		rgba.clear();
		p.width = img.width;
		p.height = img.height;
		p.mips = mips;
		p.alpha_byte = decoded ? 3 : img.alpha_byte;

		const u32 n = u32(map.texels.size());
		texel_gutter(map, m_data.Scene().encoding, gutter);
		const u32 g = u32(gutter.size());
		p.vanilla.resize(n);
		p.gutter.resize(g);
		xr_vector<u32> records(size_t(n + g) * 2);
		xr_vector<u32> level(n + g);
		for (u32 i = 0; i < n; ++i)
		{
			const sgi::TexelLight& l = map.texels[i];
			p.vanilla[i] = alpha[0][l.texel];
			records[size_t(i) * 2] = l.texel | (u32(p.vanilla[i]) << 24);
			records[size_t(i) * 2 + 1] = l.info;
			level[i] = l.texel;
		}
		for (u32 k = 0; k < g; ++k)
		{
			p.gutter[k] = gutter[k].first | (u32(alpha[0][gutter[k].first]) << 24);
			records[size_t(n + k) * 2] = p.gutter[k];
			records[size_t(n + k) * 2 + 1] = gutter[k].second;
			level[n + k] = gutter[k].first;
		}
		xr_vector<u32> list;
		texel_mip_footprints(img, std::move(level), mips, list, p.mip_first, p.mip_count);
		ok = ok && make_raw(records.data(), u32(records.size()), p.records, p.records_srv) &&
			(list.empty() || make_raw(list.data(), u32(list.size()), p.mip_list, p.mip_list_srv));
		p.map = m;
		p.texture = tex;
		p.original = original;
		p.first = plane;
		if (!ok)
		{
			Msg("! SGI: lightmap %s: its copy or records cannot be made on the GPU; its outdoor texels keep vanilla lighting",
			    map.name.c_str());
			p.Release();
			continue;
		}
		plane += n;
		texels += n;
		gutter_texels += g;
		for (u32 mip = 0; mip < mips; ++mip)
			bytes += u64(img.MipWidth(mip)) * img.MipHeight(mip) * (p.a8 ? 1 : 4);
		bytes += u64(n + g) * 8 + u64(list.size()) * 4;
		m_texel_patches.push_back(std::move(p));
	}

	FlagTexelVisuals();
	Msg("* SGI: %u outdoor lightmaps lit per texel, %llu texels and %llu gutter texels copying a neighbour (%.1f MB of "
	    "copies and records on the GPU, %u ms); %u outdoor meshes drawn with them",
	    u32(m_texel_patches.size()), texels, gutter_texels, double(bytes) / 1048576.0, timer.GetElapsed_ms(),
	    u32(m_texel_visuals.size()));
}

void CSgi::FlagTexelVisuals()
{
	if (m_outdoor && ((CSector*)m_outdoor)->root() && !m_texel_patches.empty())
	{
		auto patched = [&](const dxRender_Visual* v)
		{
			if (!v->shader._get())
				return false;
			for (const ref_selement& e : v->shader->E)
			{
				if (!e._get())
					continue;
				for (const ref_pass& pass : e->passes)
				{
					if (!pass._get() || !pass->T._get())
						continue;
					for (const std::pair<u32, ref_texture>& t : *pass->T._get())
						for (const TexelPatch& tp : m_texel_patches)
							if (t.second._get() == tp.texture._get())
								return true;
				}
			}
			return false;
		};
		xr_vector<dxRender_Visual*> stack(1, ((CSector*)m_outdoor)->root());
		while (!stack.empty())
		{
			dxRender_Visual* v = stack.back();
			stack.pop_back();
			if (!v || v->sgi_texel)
				continue;
			if (xr_vector<IRenderVisual*>* children = v->get_children())
			{
				for (IRenderVisual* c : *children)
					stack.push_back((dxRender_Visual*)c);
				continue;
			}
			if (!patched(v))
				continue;
			v->sgi_texel = true;
			m_texel_visuals.push_back(v);
		}
	}
}

void CSgi::TexelPatch::Release()
{
	for (ID3D11RenderTargetView*& v : rtv)
		_RELEASE(v);
	for (ID3D11ShaderResourceView*& v : srv)
		_RELEASE(v);
	_RELEASE(records_srv);
	_RELEASE(records);
	_RELEASE(mip_list_srv);
	_RELEASE(mip_list);
	_RELEASE(original);
	_RELEASE(patched);
}

void CSgi::ReleaseTexelPatches()
{
	for (TexelPatch& p : m_texel_patches)
	{
		if (m_texel_on)
			p.texture->surface_set(p.original);
		p.Release();
	}
	m_texel_patches.clear();
	for (dxRender_Visual* v : m_texel_visuals)
		v->sgi_texel = false;
	m_texel_visuals.clear();
	m_texel_on = false;
	m_texel_cycling = false;
}

bool CSgi::BuildSurfaceGpu()
{
	ReleasePlanes();
	if (m_vertex_jobs.empty() && m_texel_patches.empty())
		return true;
	bool ok = HW.FeatureLevel >= D3D_FEATURE_LEVEL_11_0;
	if (ok && !m_surface_cb)
	{
		m_surface_cb = make_buffer(sizeof(SurfaceConstants), D3D11_BIND_CONSTANT_BUFFER, 0, 0, D3D11_USAGE_DEFAULT, nullptr);
		D3D11_BLEND_DESC blend;
		ZeroMemory(&blend, sizeof(blend));
		blend.RenderTarget[0].BlendEnable = FALSE;
		blend.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALPHA;
		D3D11_RASTERIZER_DESC raster;
		ZeroMemory(&raster, sizeof(raster));
		raster.FillMode = D3D11_FILL_SOLID;
		raster.CullMode = D3D11_CULL_NONE;
		raster.DepthClipEnable = TRUE;
		D3D11_DEPTH_STENCIL_DESC depth;
		ZeroMemory(&depth, sizeof(depth));
		depth.DepthEnable = FALSE;
		depth.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
		depth.DepthFunc = D3D11_COMPARISON_ALWAYS;
		depth.StencilEnable = FALSE;
		ok = m_surface_cb && SUCCEEDED(HW.pDevice->CreateBlendState(&blend, &m_surface_blend)) &&
			SUCCEEDED(HW.pDevice->CreateRasterizerState(&raster, &m_surface_raster)) &&
			SUCCEEDED(HW.pDevice->CreateDepthStencilState(&depth, &m_surface_depth));
		m_surface_cs = DEV->_CreateCS("sgi_surface");
		m_lightmap_vs = DEV->_CreateVS("sgi_lightmap");
		m_lightmap_mip_vs = DEV->_CreateVS("sgi_lightmap_mip");
		m_lightmap_ps = DEV->_CreatePS("sgi_lightmap");
	}
	ok = ok && m_surface_cb && m_surface_blend && m_surface_raster && m_surface_depth && m_surface_cs &&
		m_surface_cs->sh && m_lightmap_vs && m_lightmap_vs->vs && m_lightmap_mip_vs && m_lightmap_mip_vs->vs &&
		m_lightmap_ps && m_lightmap_ps->ps;
	u32 records = m_vertex_count;
	for (const TexelPatch& p : m_texel_patches)
		records += u32(m_data.texels[p.map].texels.size());
	const u32 bytes = (records + 3) & ~3u;
	for (u32 k = 0; ok && k < 2; ++k)
	{
		m_plane[k] = make_buffer(bytes, D3D11_BIND_SHADER_RESOURCE, D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS, 0,
		                         D3D11_USAGE_DEFAULT, nullptr);
		ok = m_plane[k] && make_raw_view(m_plane[k], bytes / 4, m_plane_srv[k]);
	}
	if (!ok)
	{
		Msg("! SGI: the surface passes cannot be set up; vertex-lit visuals and outdoor lightmaps keep vanilla lighting");
		ReleasePlanes();
		return false;
	}
	m_plane_records = records;
	m_plane_staging.assign(bytes, 0);
	m_staging_hour = -1;
	m_staging_next = 0;
	m_surface_time = Device.dwTimeGlobal - VERTEX_PERIOD_MS;
	return true;
}

void CSgi::ReleasePlanes()
{
	for (u32 k = 0; k < 2; ++k)
	{
		_RELEASE(m_plane_srv[k]);
		_RELEASE(m_plane[k]);
		m_plane_hour[k] = -1;
	}
	m_plane_records = 0;
	xr_vector<u8>().swap(m_plane_staging);
	m_staging_hour = -1;
	m_staging_next = 0;
}

bool CSgi::GatherPlane(u32 hour, u32 budget)
{
	if (m_staging_hour != int(hour))
	{
		m_staging_hour = int(hour);
		m_staging_next = 0;
	}
	const u32 begin = m_staging_next, end = u32(_min(u64(m_plane_records), u64(begin) + budget));
	const u32 word = hour >> 2, shift = (hour & 3) * 8;
	u8* out = m_plane_staging.data();
	auto fill = [&](u32 first, u32 n, auto&& sun_of)
	{
		const u32 lo = _max(first, begin), hi = _min(first + n, end);
		for (u32 k = lo; k < hi; ++k)
			out[k] = u8(sun_of(k - first)[word] >> shift);
	};
	for (const VertexPatch& p : m_vertex_patches)
	{
		const xr_vector<sgi::VertexLight>& lights = m_data.vertices[p.range].lights;
		fill(p.first, u32(lights.size()), [&](u32 i) { return lights[i].sun; });
	}
	u32 first = m_collapsed_first;
	if (m_collapsed_vb)
		for (const sgi::CollapsedMesh& m : m_data.collapsed)
		{
			fill(first, u32(m.lights.size()), [&](u32 i) { return m.lights[i].sun; });
			first += u32(m.lights.size());
		}
	for (const TexelPatch& p : m_texel_patches)
	{
		const xr_vector<sgi::TexelLight>& t = m_data.texels[p.map].texels;
		fill(p.first, u32(t.size()), [&](u32 i) { return t[i].sun; });
	}
	m_staging_next = end;
	return m_staging_next >= m_plane_records;
}

void CSgi::EnsurePlanes(u32 h0, u32 h1)
{
	const u32 want[2] = {h0, h1};
	for (u32 k = 0; k < 2; ++k)
	{
		const int h = int(want[k]);
		if (m_plane_hour[0] == h || m_plane_hour[1] == h)
			continue;
		const u32 slot = m_plane_hour[0] == int(want[k ^ 1]) ? 1 : 0;
		GatherPlane(want[k], m_plane_records);
		HW.pContext->UpdateSubresource(m_plane[slot], 0, nullptr, m_plane_staging.data(), 0, 0);
		m_plane_hour[slot] = h;
	}
}

void CSgi::BeginSurfacePass()
{
	HW.pContext->OMGetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, m_saved_rtv, &m_saved_dsv);
	m_saved_viewports = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
	HW.pContext->RSGetViewports(&m_saved_viewports, m_saved_viewport);
}

void CSgi::EndSurfacePass()
{
	ID3D11ShaderResourceView* no_srv[4] = {nullptr, nullptr, nullptr, nullptr};
	ID3D11UnorderedAccessView* no_uav = nullptr;
	HW.pContext->CSSetShaderResources(0, 4, no_srv);
	HW.pContext->CSSetUnorderedAccessViews(0, 1, &no_uav, nullptr);
	HW.pContext->VSSetShaderResources(0, 4, no_srv);
	HW.pContext->OMSetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, m_saved_rtv, m_saved_dsv);
	for (ID3D11RenderTargetView*& v : m_saved_rtv)
		_RELEASE(v);
	_RELEASE(m_saved_dsv);
	if (m_saved_viewports)
		HW.pContext->RSSetViewports(m_saved_viewports, m_saved_viewport);
}

void CSgi::SetSurfaceConstants(u32 first, u32 count, u32 plane_first, u32 flags, u32 w, u32 h, u32 above_w, u32 above_h)
{
	const SurfaceConstants c = {
		{m_surface_w0, m_surface_w1, m_surface_sun_weight, m_data.Scene().encoding.sun_stops},
		{m_surface_hemi_scale, ps_r__sgi_anchor, 1.f / ps_r__sgi_gamma, ps_r__sgi_hemi_knee},
		{int(first), int(count), int(plane_first), int(flags)},
		{int(w), int(h), int(above_w), int(above_h)}};
	HW.pContext->UpdateSubresource(m_surface_cb, 0, nullptr, &c, 0, 0);
}

void CSgi::DispatchVertices(u32 flags)
{
	ID3D11ShaderResourceView* srv[3] = {m_vertex_records_srv, m_plane_srv[0], m_plane_srv[1]};
	if (m_plane_hour[1] == int(m_surface_h0))
		std::swap(srv[1], srv[2]);
	HW.pContext->CSSetShader(m_surface_cs->sh, nullptr, 0);
	HW.pContext->CSSetConstantBuffers(0, 1, &m_surface_cb);
	HW.pContext->CSSetShaderResources(0, 3, srv);
	for (const VertexJob& j : m_vertex_jobs)
	{
		SetSurfaceConstants(j.first, j.count, j.first, flags, 0, 0, 0, 0);
		HW.pContext->CSSetUnorderedAccessViews(0, 1, &j.uav, nullptr);
		HW.pContext->Dispatch((j.count + 63) / 64, 1, 1);
	}
}

void CSgi::DrawLightmap(u32 index)
{
	const TexelPatch& p = m_texel_patches[index];
	const u32 n = u32(m_data.texels[p.map].texels.size());
	ID3D11ShaderResourceView* planes[2] = {m_plane_srv[0], m_plane_srv[1]};
	if (m_plane_hour[1] == int(m_surface_h0))
		std::swap(planes[0], planes[1]);
	const float blend_factor[4] = {0.f, 0.f, 0.f, 0.f};
	HW.pContext->IASetInputLayout(nullptr);
	HW.pContext->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_POINTLIST);
	HW.pContext->HSSetShader(nullptr, nullptr, 0);
	HW.pContext->DSSetShader(nullptr, nullptr, 0);
	HW.pContext->GSSetShader(nullptr, nullptr, 0);
	HW.pContext->PSSetShader(m_lightmap_ps->ps, nullptr, 0);
	HW.pContext->VSSetConstantBuffers(0, 1, &m_surface_cb);
	HW.pContext->VSSetShaderResources(1, 2, planes);
	HW.pContext->OMSetBlendState(m_surface_blend, blend_factor, 0xFFFFFFFF);
	HW.pContext->OMSetDepthStencilState(m_surface_depth, 0);
	HW.pContext->RSSetState(m_surface_raster);
	for (u32 mip = 0; mip < p.mips; ++mip)
	{
		const u32 w = _max(1u, p.width >> mip), h = _max(1u, p.height >> mip);
		if (mip && !p.mip_count[mip])
			continue;
		HW.pContext->OMSetRenderTargets(1, &p.rtv[mip], nullptr);
		D3D11_VIEWPORT vp;
		vp.TopLeftX = 0.f;
		vp.TopLeftY = 0.f;
		vp.Width = float(w);
		vp.Height = float(h);
		vp.MinDepth = 0.f;
		vp.MaxDepth = 1.f;
		HW.pContext->RSSetViewports(1, &vp);
		if (!mip)
		{
			HW.pContext->VSSetShader(m_lightmap_vs->vs, nullptr, 0);
			HW.pContext->VSSetShaderResources(0, 1, &p.records_srv);
			SetSurfaceConstants(0, n, p.first, 0, w, h, 0, 0);
			HW.pContext->Draw(n, 0);
			if (!p.gutter.empty())
			{
				const u32 flags = SGI_S_GUTTER | (ps_r__sgi_gutter ? 0 : SGI_S_VANILLA);
				SetSurfaceConstants(n, u32(p.gutter.size()), p.first, flags, w, h, 0, 0);
				HW.pContext->Draw(u32(p.gutter.size()), 0);
			}
			continue;
		}
		HW.pContext->VSSetShader(m_lightmap_mip_vs->vs, nullptr, 0);
		HW.pContext->VSSetShaderResources(0, 1, &p.mip_list_srv);
		HW.pContext->VSSetShaderResources(3, 1, &p.srv[mip - 1]);
		SetSurfaceConstants(p.mip_first[mip], p.mip_count[mip], 0, 0, w, h, _max(1u, p.width >> (mip - 1)),
		                    _max(1u, p.height >> (mip - 1)));
		HW.pContext->Draw(p.mip_count[mip], 0);
	}
}

void CSgi::UpdateSurfaces()
{
	if (!m_plane[0])
		return;
	const bool ready = m_gpu_ready && ps_r__sgi && m_sky_up > 0.f && RImplementation.Target &&
		RImplementation.Target->sgi_available();
	const bool vertex_on = ready && ps_r__sgi_vertex;
	const bool vertex_outdoor_on = ready && ps_r__sgi_outdoor && m_vertex_outdoor_patches;
	const bool texel_on = ready && ps_r__sgi_outdoor && !m_texel_patches.empty();
	bool start = false;
	if (texel_on != m_texel_on)
	{
		for (TexelPatch& p : m_texel_patches)
			p.texture->surface_set(texel_on ? (ID3DBaseTexture*)p.patched : p.original);
		m_texel_on = texel_on;
		m_texel_cycling = false;
		start = true;
	}
	const bool vertex_switch = vertex_on != m_vertex_on || vertex_outdoor_on != m_vertex_outdoor_on;
	const bool any_on = vertex_on || vertex_outdoor_on || texel_on;
	if (start || vertex_switch || (any_on && Device.dwTimeGlobal - m_surface_time >= VERTEX_PERIOD_MS))
	{
		m_surface_time = Device.dwTimeGlobal;
		m_surface_hemi_scale = HemiScale();
		m_surface_sun_weight = SunBounceWeight();
		SunHours(m_surface_h0, m_surface_h1, m_surface_w0, m_surface_w1);
		if (any_on)
			EnsurePlanes(m_surface_h0, m_surface_h1);
		if (!m_vertex_jobs.empty() && (vertex_on || vertex_outdoor_on || vertex_switch))
		{
			BeginSurfacePass();
			DispatchVertices((vertex_on ? SGI_S_INDOOR : 0) | (vertex_outdoor_on ? SGI_S_OUTDOOR : 0));
			EndSurfacePass();
		}
		m_vertex_on = vertex_on;
		m_vertex_outdoor_on = vertex_outdoor_on;
		// One sun share and colour per indoor visual, as a dynamic object's.
		const float sw = m_surface_sun_weight;
		for (VertexPatch& p : m_vertex_patches)
		{
			if (p.outdoor)
				continue;
			if (!vertex_on)
			{
				p.visual->sgi_sun_share = 0.f;
				p.visual->sgi_colour.set(1.f, 1.f, 1.f);
				continue;
			}
			const float sun = sw * blend_hours(p.sun, m_surface_h0, m_surface_h1, m_surface_w0, m_surface_w1);
			const float V = p.sky + sun;
			Fvector rgb = p.sky_rgb;
			rgb.mad(p.sun_rgb[m_surface_h0], sw * m_surface_w0);
			rgb.mad(p.sun_rgb[m_surface_h1], sw * m_surface_w1);
			p.visual->sgi_sun_share = V > 0.f ? sun / V : 0.f;
			p.visual->sgi_colour = sgi::Chroma(rgb);
		}
		m_texel_cycling = texel_on;
		m_texel_next = 0;
	}
	if (m_texel_cycling)
	{
		BeginSurfacePass();
		DrawLightmap(m_texel_next);
		EndSurfacePass();
		if (++m_texel_next >= m_texel_patches.size())
			m_texel_cycling = false;
	}
	if (any_on)
	{
		const u32 next = (m_surface_h1 + 1) % sgi::SUN_HOURS;
		if (m_plane_hour[0] != int(next) && m_plane_hour[1] != int(next))
			GatherPlane(next, PLANE_BUDGET);
	}
}

void CSgi::BuildTreePatches()
{
	ReleaseTreePatches();
	auto tree_visual = [](u32 visual) -> FTreeVisual*
	{
		dxRender_Visual* v = visual < RImplementation.Visuals.size() ? RImplementation.Visuals[visual] : nullptr;
		return v && (v->Type == MT_TREE_ST || v->Type == MT_TREE_PM) ? static_cast<FTreeVisual*>(v) : nullptr;
	};
	const xr_vector<u64>& binned = m_data.tree_model_placements;
	auto on_bytes = [&](u64 key) { return std::binary_search(binned.begin(), binned.end(), key); };
	auto range_key = [&](u32 visual) { return visual < m_tree_ranges.size() ? m_tree_ranges[visual].key : 0; };

	// Solid models' bytes: a vertex range takes them when every loaded placement of it has bins made on them; a range
	// of the model's key as they are, else a range of its shape that no model has the key of, vertex by vertex.
	xr_vector<u64> applied; // loaded range keys, ascending
	u32 remapped = 0;
	string_path fn;
	IReader* geom = !m_data.tree_models.empty() && FS.exist(fn, "$level$", "level.geom") ? FS.r_open(fn) : nullptr;
	if (geom)
	{
		const xr_vector<GeomBuffer> buffers = read_geom_buffers(geom);
		std::unordered_map<u32, u32> tree_of; // visual -> m_data.trees
		for (u32 i = 0; i < m_data.trees.size(); ++i)
			tree_of[m_data.trees[i].visual] = i;
		std::unordered_set<u64> model_keys;
		for (const sgi::TreeModel& m : m_data.tree_models)
			model_keys.insert(m.key);
		std::unordered_map<u64, xr_vector<u32>> by_range, by_shape;
		for (u32 i = 0; i < m_tree_ranges.size(); ++i)
			if (m_tree_ranges[i].key)
			{
				by_range[m_tree_ranges[i].key].push_back(i);
				if (!model_keys.count(m_tree_ranges[i].key))
					by_shape[m_tree_ranges[i].shape].push_back(i);
			}
		for (const sgi::TreeModel& m : m_data.tree_models)
		{
			auto it = by_range.find(m.key);
			const bool exact = it != by_range.end();
			if (!exact)
			{
				it = by_shape.find(m.shape);
				if (it == by_shape.end())
					continue;
			}
			bool ok = true;
			for (const u32 visual : it->second)
			{
				const sgi::TreeRange& r = m_tree_ranges[visual];
				const auto t = tree_of.find(visual);
				const FTreeVisual* tv = tree_visual(visual);
				ID3DVertexBuffer* vb = RImplementation.getVB(int(r.vb));
				D3D11_BUFFER_DESC desc = {};
				if (vb)
					vb->GetDesc(&desc);
				ok = ok && t != tree_of.end() && on_bytes(m_data.trees[t->second].key) && tv && tv->p_rm_Vertices == vb &&
					tv->vBase == r.vbase && tv->vCount == r.vcount && (!exact || r.vcount == m.sky.size()) &&
					r.vb < buffers.size() && buffers[r.vb].normal >= 0 && buffers[r.vb].position >= 0 &&
					u64(r.vbase) + r.vcount <= buffers[r.vb].count &&
					desc.Usage == D3D11_USAGE_DEFAULT;
			}
			if (!ok)
			{
				m_tree_models_kept++;
				continue;
			}
			for (const u32 visual : it->second)
			{
				const sgi::TreeRange& r = m_tree_ranges[visual];
				bool listed = false;
				for (const TreeModelRange& o : m_tree_models)
					listed = listed || (o.vb == r.vb && o.vbase == r.vbase);
				if (listed)
					continue;
				const GeomBuffer& b = buffers[r.vb];
				TreeModelRange e;
				e.visual = visual;
				e.vb = r.vb;
				e.vbase = r.vbase;
				e.count = r.vcount;
				e.stride = b.stride;
				e.normal = u32(b.normal);
				e.vertices.assign(b.data + size_t(r.vbase) * b.stride, b.data + size_t(r.vbase + r.vcount) * b.stride);
				if (exact)
				{
					e.sky = m.sky;
					e.vanilla = m.vanilla;
				}
				else
				{
					remap_tree_model(m, b, r.vbase, r.vcount, e.sky, e.vanilla);
					remapped++;
				}
				e.buffer = RImplementation.getVB(int(r.vb));
				e.buffer->AddRef();
				m_tree_models.push_back(std::move(e));
			}
			for (const u32 visual : it->second)
				applied.push_back(m_tree_ranges[visual].key);
		}
		FS.r_close(geom);
		std::sort(applied.begin(), applied.end());
	}

	u32 skipped = 0;
	for (u32 i = 0; i < m_data.trees.size(); ++i)
	{
		const sgi::TreeLight& t = m_data.trees[i];
		dxRender_Visual* v = tree_visual(t.visual);
		if (!v || t.bins.empty())
		{
			skipped++;
			continue;
		}
		if (on_bytes(t.key) && !std::binary_search(applied.begin(), applied.end(), range_key(t.visual)))
		{
			m_tree_off_bytes++;
			continue;
		}
		m_tree_patches.push_back({v, i, on_bytes(t.key)});
	}
	if (!m_data.trees.empty())
		Msg("* SGI: %u tree placements take their hemi from the bake", u32(m_tree_patches.size()));
	if (!m_data.tree_models.empty())
		Msg("* SGI: %u solid tree-type vertex ranges take their model's baked hemi bytes, %u of them mapped by vertex "
		    "position onto a rebuilt model; %u models keep vanilla bytes (a loaded placement of theirs unlit or baked "
		    "on vanilla bytes)",
		    u32(m_tree_models.size()), remapped, m_tree_models_kept);
	if (m_tree_off_bytes)
		Msg("! SGI: %u tree placements were baked on their model's hemi bytes, which their vertices do not get; they keep "
		    "vanilla lighting",
		    m_tree_off_bytes);
	if (skipped)
		Msg("! SGI: %u tree placements of level_trees.sgi are not loaded tree visuals; they keep vanilla lighting", skipped);
}

void CSgi::ReleaseTreePatches()
{
	for (TreePatch& p : m_tree_patches)
		p.visual->sgi_tree = false;
	m_tree_patches.clear();
	WriteTreeModels(false);
	for (TreeModelRange& r : m_tree_models)
		_RELEASE(r.buffer);
	m_tree_models.clear();
	m_tree_models_kept = 0;
	m_tree_off_bytes = 0;
	m_tree_on = false;
	m_tree_cycling = false;
}

void CSgi::UpdateTrees()
{
	const bool on = m_gpu_ready && ps_r__sgi && ps_r__sgi_trees && m_sky_up > 0.f && RImplementation.Target &&
		RImplementation.Target->sgi_available() && !m_tree_patches.empty();
	if (on != m_tree_on)
	{
		m_tree_on = on;
		m_tree_cycling = false;
		WriteTreeModels(on);
		if (!on)
			for (TreePatch& p : m_tree_patches)
				p.visual->sgi_tree = false;
		m_tree_time = Device.dwTimeGlobal - VERTEX_PERIOD_MS;
	}
	if (!on)
		return;
	if (!m_tree_cycling && Device.dwTimeGlobal - m_tree_time >= VERTEX_PERIOD_MS)
	{
		if (m_tree_anchor != ps_r__sgi_anchor || m_tree_gamma != ps_r__sgi_gamma)
		{
			m_tree_models_written = false;
			WriteTreeModels(true);
		}
		m_tree_time = Device.dwTimeGlobal;
		m_tree_sun_weight = SunBounceWeight();
		SunHours(m_tree_h0, m_tree_h1, m_tree_w0, m_tree_w1);
		m_tree_cycling = true;
		m_tree_next = 0;
	}
	if (!m_tree_cycling)
		return;
	const u32 end = _min(u32(m_tree_patches.size()), m_tree_next + TREES_PER_FRAME);
	for (; m_tree_next < end; ++m_tree_next)
		FitTree(m_tree_next);
	if (m_tree_next >= m_tree_patches.size())
		m_tree_cycling = false;
}

void CSgi::WriteTreeModels(bool model)
{
	if (model == m_tree_models_written)
		return;
	m_tree_models_written = model;
	m_tree_anchor = ps_r__sgi_anchor;
	m_tree_gamma = ps_r__sgi_gamma;
	xr_vector<u8> data;
	for (const TreeModelRange& r : m_tree_models)
	{
		data = r.vertices;
		if (model)
		{
			u32 next = 0;
			for (u32 i = 0; i < r.count; ++i)
			{
				if (next < r.vanilla.size() && r.vanilla[next] == i)
				{
					next++;
					continue;
				}
				const float hemi = sgi::Encode(float(r.sky[i]) / 65535.f, m_tree_anchor, m_tree_gamma);
				data[size_t(i) * r.stride + r.normal + 3] = u8(clampr(iFloor(hemi * 255.f + .5f), 0, 255));
			}
		}
		const D3D11_BOX box = {r.vbase * r.stride, 0, 0, (r.vbase + r.count) * r.stride, 1, 1};
		HW.pContext->UpdateSubresource(r.buffer, 0, &box, data.data(), 0, 0);
	}
}

void CSgi::FitTree(u32 patch)
{
	TreePatch& p = m_tree_patches[patch];
	const sgi::TreeLight& t = m_data.trees[p.tree];
	const sgi::Encoding& enc = m_data.part[sgi::FILE_TREES].encoding;
	double sw = 0.0, sx = 0.0, sxx = 0.0, st = 0.0, sxt = 0.0;
	for (const sgi::TreeBin& b : t.bins)
	{
		const double w = double(b.info & 0xFF);
		if (w <= 0.0)
			continue;
		const double x = p.model ? double(sgi::Encode(float(b.hemi) / 65535.f, m_tree_anchor, m_tree_gamma))
		                         : double(b.hemi) / 65535.0;
		const float sun = m_tree_w0 * sgi::UnpackSun(enc, b.sun, b.info, m_tree_h0) +
			m_tree_w1 * sgi::UnpackSun(enc, b.sun, b.info, m_tree_h1);
		const double h = double(Hemi(sgi::HalfToFloat(b.sky) + m_tree_sun_weight * sun));
		sw += w;
		sx += w * x;
		sxx += w * x * x;
		st += w * h;
		sxt += w * x * h;
	}
	if (sw <= 0.0)
	{
		p.visual->sgi_tree = false;
		return;
	}
	const double mx = sx / sw, mt = st / sw, var = sxx / sw - mx * mx;
	double scale = var > 1e-6 ? _max((sxt / sw - mx * mt) / var, 0.0) : 0.0;
	double bias = mt - scale * mx;
	if (bias < 0.0)
	{
		bias = 0.0;
		scale = sxx > 0.0 ? sxt / sxx : 0.0;
	}
	p.visual->sgi_tree_scale = float(scale);
	p.visual->sgi_tree_bias = float(bias);
	p.visual->sgi_tree = true;
}
