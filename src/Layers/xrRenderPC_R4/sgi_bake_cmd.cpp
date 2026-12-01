#include "stdafx.h"
#include "sgi_bake_cmd.h"
#include "sgi_bake.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../xrRender/Blender_tree.h"
#include "../xrRender/ResourceManager.h"
#include "../xrRender/blenders/Blender_CLSID.h"
#include "../xrRender/dxRenderDeviceRender.h"
#include "../../xrEngine/IGame_Level.h"
#include "../../xrEngine/IGame_Persistent.h"
#include "../../xrEngine/Environment.h"
#include "../../xrEngine/xrLevel.h"

namespace
{
	// D3DX's conversion of a DDS file's mip to an RGBA8 staging texture, mapped for read(texels, width, height, pitch);
	// false with error set when D3DX cannot read or convert it.
	template <typename Read>
	bool read_rgba8_d3dx(IReader* file, const D3DX11_IMAGE_INFO& info, u32 level, bool srgb, LPCSTR& error, Read read)
	{
		D3DX11_IMAGE_LOAD_INFO load;
		load.Width = _max(info.Width >> level, 1u);
		load.Height = _max(info.Height >> level, 1u);
		load.FirstMipLevel = level;
		load.MipLevels = 1;
		load.Usage = D3D11_USAGE_STAGING;
		load.BindFlags = 0;
		load.CpuAccessFlags = D3D11_CPU_ACCESS_READ;
		load.MiscFlags = 0;
		load.Format = srgb ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM;
		load.Filter = D3DX11_FILTER_NONE;
		load.MipFilter = D3DX11_FILTER_NONE;
		load.pSrcInfo = const_cast<D3DX11_IMAGE_INFO*>(&info);
		ID3D11Resource* res = nullptr;
		const HRESULT hr = D3DX11CreateTextureFromMemory(HW.pDevice, file->pointer(), SIZE_T(file->length()), &load,
		                                                 nullptr, &res, nullptr);
		if (FAILED(hr) || !res)
		{
			error = "D3DX cannot convert it to RGBA";
			return false;
		}
		ID3D11Texture2D* tex = nullptr;
		D3D11_MAPPED_SUBRESOURCE mapped;
		bool mapped_ok = false;
		if (SUCCEEDED(res->QueryInterface(__uuidof(ID3D11Texture2D), (void**)&tex)) &&
			SUCCEEDED(HW.pContext->Map(tex, 0, D3D11_MAP_READ, 0, &mapped)))
		{
			mapped_ok = true;
			D3D11_TEXTURE2D_DESC desc;
			tex->GetDesc(&desc);
			read((const u8*)mapped.pData, desc.Width, desc.Height, mapped.RowPitch);
			HW.pContext->Unmap(tex, 0);
		}
		_RELEASE(tex);
		_RELEASE(res);
		if (!mapped_ok)
		{
			error = "D3DX texture not readable";
			return false;
		}
		return true;
	}

	// An IReader that owns its xr_malloc'ed data, for FS.r_close.
	class MemoryReader : public IReader
	{
	public:
		MemoryReader(void* data, int size) : IReader(data, size) {}
		~MemoryReader() override { xr_free(data); }
	};

	// For the alpha mask decoder, a DDS file in a format it does not read (BC7...) as a 32-bit DDS of its top mip
	// that D3DX converted; null with error set otherwise.
	IReader* alpha_rgba8_d3dx(IReader* file, LPCSTR& error)
	{
		D3DX11_IMAGE_INFO info;
		if (FAILED(D3DX11GetImageInfoFromMemory(file->pointer(), SIZE_T(file->length()), nullptr, &info, nullptr)))
		{
			error = "D3DX cannot read it";
			return nullptr;
		}
		IReader* out = nullptr;
		read_rgba8_d3dx(file, info, 0, false, error, [&](const u8* texels, u32 width, u32 height, u32 pitch)
		{
			const size_t size = 128 + size_t(width) * height * 4;
			u8* d = (u8*)xr_malloc(size);
			ZeroMemory(d, 128);
			const u32 header[] = {124, 0x100F, height, width, width * 4, 0, 1};
			const u32 format[] = {32, 0x41, 0, 32, 0xFF, 0xFF00, 0xFF0000, 0xFF000000};
			memcpy(d, "DDS ", 4);
			memcpy(d + 4, header, sizeof(header));
			memcpy(d + 76, format, sizeof(format));
			const u32 caps = 0x1000;
			memcpy(d + 108, &caps, 4);
			for (u32 y = 0; y < height; ++y)
				memcpy(d + 128 + size_t(y) * width * 4, texels + size_t(y) * pitch, size_t(width) * 4);
			out = xr_new<MemoryReader>(d, int(size));
		});
		return out;
	}

	// sgi::TextureAlbedo for the formats it does not decode (BC7, 24-bit, float...): D3DX converts the mip to RGBA8.
	// False with error set, or with error null when alpha_tested and every texel is transparent.
	bool texture_albedo_d3dx(IReader* file, bool alpha_tested, float& albedo, Fvector& chroma, LPCSTR& error)
	{
		D3DX11_IMAGE_INFO info;
		if (FAILED(D3DX11GetImageInfoFromMemory(file->pointer(), SIZE_T(file->length()), nullptr, &info, nullptr)))
		{
			error = "D3DX cannot read it";
			return false;
		}
		bool srgb = false;
		switch (info.Format)
		{
		case DXGI_FORMAT_BC1_UNORM_SRGB:
		case DXGI_FORMAT_BC2_UNORM_SRGB:
		case DXGI_FORMAT_BC3_UNORM_SRGB:
		case DXGI_FORMAT_BC7_UNORM_SRGB:
		case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
		case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
		case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
			srgb = true;
			break;
		default:
			break;
		}
		for (int level = int(sgi::AlbedoMip(info.Width, info.Height, info.MipLevels)); level >= 0; --level)
		{
			bool ok = false;
			auto mean = [&](const u8* texels, u32 width, u32 height, u32 pitch)
			{
				ok = sgi::AlbedoRgba8(texels, width, height, pitch, alpha_tested, srgb, albedo, chroma);
			};
			if (!read_rgba8_d3dx(file, info, u32(level), srgb, error, mean))
				return false;
			if (ok)
				return true;
			if (!alpha_tested)
				break;
		}
		error = nullptr;
		return false;
	}
}

CSgiBake::CSgiBake() : m_baker(nullptr) {}

void CSgiBake::Cancel()
{
	m_queue.clear();
	m_queue_next = 0;
	if (!m_baker)
		return;
	m_baker->Cancel();
	m_baker->Join();
	m_baker->CloseInputs();
	xr_delete(m_baker);
}

void CSgiBake::OnLevelUnload()
{
	Cancel();
	m_albedo_cache.clear();
	m_trace = false;
}

void CSgiBake::OnDestroy()
{
	Cancel();
}

void CSgiBake::OnFrame()
{
	if (RImplementation.sgi.OpeningBakeStep())
		Save(RImplementation.sgi.Loaded());
	if (!m_baker || !m_baker->Finished())
		return;
	m_baker->Join();
	m_baker->CloseInputs();
	Finish(*m_baker);
	const bool succeeded = m_baker->Succeeded();
	const bool probe = m_baker->Inputs().probe;
	xr_delete(m_baker);
	if (m_queue_next < m_queue.size())
	{
		if (succeeded)
			StartQueued();
		else
		{
			Msg("! SGI: the re-bake stopped; %u of %u boxes left unbaked", u32(m_queue.size()) - m_queue_next,
			    u32(m_queue.size()));
			m_queue.clear();
			m_queue_next = 0;
		}
	}
	else if (!m_queue.empty())
	{
		Msg("* SGI: the re-bake baked its %u boxes", u32(m_queue.size()));
		m_queue.clear();
		m_queue_next = 0;
	}
	if (succeeded && !probe && !m_baker)
		RImplementation.sgi.BeginOpeningBake();
}

void CSgiBake::CmdBakeOpenings()
{
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return;
	}
	if (m_baker)
	{
		Msg("SGI: a bake or probe is running; the opening light follows it");
		return;
	}
	RImplementation.sgi.BeginOpeningBake();
}

void CSgiBake::Finish(sgi::Baker& baker)
{
	if (!baker.Succeeded())
	{
		Msg("! SGI: %s failed, see the lines above", baker.Inputs().probe ? "probe" : "bake");
		return;
	}
	if (baker.Inputs().probe)
	{
		Fvector point, normal;
		if (baker.ProbeHit(point, normal))
		{
			DumpSamples(point, normal);
			DumpCollapsed(point);
		}
		shared_str map;
		u32 x, y;
		if (baker.ProbeTexel(map, x, y))
			RImplementation.sgi.LogTexels(map, x, y);
		return;
	}

	sgi::BakeResult& result = baker.Result();
	const xr_vector<sgi::BrickRange> baked = result.data.boxes;
	sgi::Data data = RImplementation.sgi.Detach();
	if (baker.Inputs().whole_level)
		data.Clear();
	sgi::Merge(data, result);
	Save(data);
	RImplementation.sgi.Attach(std::move(data));
	RImplementation.sgi.OnBakeMerged(baked);
}

bool CSgiBake::FindChanges(float margin, xr_vector<sgi::ChangePlace>& places, xr_vector<Fbox>& boxes) const
{
	places.clear();
	boxes.clear();
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return false;
	}
	const sgi::Data& loaded = RImplementation.sgi.Loaded();
	if (loaded.boxes.empty())
	{
		Msg("SGI: no level.sgi with baked boxes loaded");
		return false;
	}
	if (loaded.geometry.cell != sgi::GEOM_CELL)
		Msg("! SGI: level.sgi has no geometry cells of %.1f m; only records the load matched to no visual count",
		    sgi::GEOM_CELL);
	xr_vector<sgi::Change> changes;
	RImplementation.sgi.Changes(changes);
	sgi::ClusterChanges(changes, sgi::GEOM_CELL, places);
	sgi::ChangeBoxes(places, margin, boxes);
	return true;
}

void CSgiBake::CmdChanges() const
{
	xr_vector<sgi::ChangePlace> places;
	xr_vector<Fbox> boxes;
	if (!FindChanges(0.f, places, boxes))
		return;
	if (places.empty())
	{
		Msg("SGI: the level's geometry matches level.sgi in its %u baked boxes",
		    u32(RImplementation.sgi.Loaded().boxes.size()));
		return;
	}
	Msg("SGI: the level's geometry differs from level.sgi at %u places:", u32(places.size()));
	for (const sgi::ChangePlace& p : places)
	{
		Fvector c;
		p.bounds.getcenter(c);
		Msg("  around %.1f %.1f %.1f: %s; within %.1f %.1f %.1f .. %.1f %.1f %.1f", c.x, c.y, c.z,
		    sgi::DescribeChanges(p.count).c_str(), p.bounds.min.x, p.bounds.min.y, p.bounds.min.z, p.bounds.max.x,
		    p.bounds.max.y, p.bounds.max.z);
	}
	Msg("SGI: r__sgi_rebake would take %u boxes:", u32(boxes.size()));
	for (const Fbox& b : boxes)
		Msg("  %.1f %.1f %.1f %.1f %.1f %.1f", b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
	sgi::ChangeBoxes(places, ps_r__sgi_rebake_margin, boxes);
	Msg("SGI: r__sgi_rebake_full would take %u boxes (r__sgi_rebake_margin %.1f m):", u32(boxes.size()),
	    ps_r__sgi_rebake_margin);
	for (const Fbox& b : boxes)
		Msg("  %.1f %.1f %.1f %.1f %.1f %.1f", b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
}

void CSgiBake::Save(const sgi::Data& data) const
{
	string_path fn;
	FS.update_path(fn, "$level$", "level.sgi");
	IWriter* w = FS.w_open("$level$", "level.sgi");
	if (!w->valid())
	{
		FS.w_close(w);
		Msg("! SGI: cannot write %s; the bake is loaded but not saved", fn);
		return;
	}
	data.Save(*w);
	FS.w_close(w);
	Msg("* SGI: wrote %s: %u bricks, %llu samples, %llu vertices, %llu texels, %u baked boxes", fn,
	    u32(data.bricks.size()), data.SampleCount(), data.VertexCount(), data.TexelCount(),
	    u32(data.boxes.size()));
	const float noon_sun_weight = 1.6f; // r__sgi_status's sun bounce weight on a clear noon at r__sgi_sun_bounce 1
	const sgi::PackError e =
		sgi::SunPackError(data, ps_r__sgi_hemi_scale, ps_r__sgi_anchor, ps_r__sgi_gamma, noon_sun_weight);
	Msg("* SGI: sun hours as stored (one day curve per %ux%u texels, per %u vertices) against the bake, hemi byte steps "
	    "07-19 h, p50 / p90 / p99: texels %.2f / %.2f / %.2f, vertices %.2f / %.2f / %.2f",
	    1u << sgi::TEXEL_BLOCK_SHIFT, 1u << sgi::TEXEL_BLOCK_SHIFT, sgi::VERTEX_RUN, e.texel_steps[0], e.texel_steps[1],
	    e.texel_steps[2], e.vertex_steps[0], e.vertex_steps[1], e.vertex_steps[2]);
}

void CSgiBake::CmdBake(LPCSTR args)
{
	if (!CanStart())
		return;

	float v[6];
	const bool has_args = args && args[0];
	char extra;
	const int n = has_args ? sscanf(args, "%f %f %f %f %f %f %c", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &extra) : 0;
	if (has_args && n != 6)
	{
		Msg("SGI: r__sgi_bake takes no arguments (whole level) or x0 y0 z0 x1 y1 z1 in metres");
		return;
	}
	if (!has_args)
	{
		sgi::BakeInputs in;
		in.whole_level = true;
		if (GatherInputs(in))
			StartBake(std::move(in));
		return;
	}
	Fbox box;
	box.set(_min(v[0], v[3]), _min(v[1], v[4]), _min(v[2], v[5]), _max(v[0], v[3]), _max(v[1], v[4]), _max(v[2], v[5]));
	if (box.min.x == box.max.x || box.min.y == box.max.y || box.min.z == box.max.z)
	{
		Msg("SGI: the box is empty");
		return;
	}
	StartBox(box);
}

bool CSgiBake::StartBox(const Fbox& box)
{
	sgi::BakeInputs in;
	in.whole_level = false;
	in.box = box;
	if (!GatherInputs(in))
		return false;
	const sgi::Data& loaded = RImplementation.sgi.Loaded();
	if (!loaded.bricks.empty() || !loaded.boxes.empty())
	{
		if (loaded.spacing != in.spacing)
		{
			Msg("! SGI: the loaded level.sgi has lattice %.3f m, r__sgi_spacing is %.3f; a box bake cannot be merged "
			    "into it. Bake the whole level or restore r__sgi_spacing",
			    loaded.spacing, in.spacing);
			return false;
		}
		const xr_string deviation = sgi::SunPathDeviation(loaded.sun_hp, in.sun_hp);
		if (loaded.sun_known != in.sun_known || !deviation.empty())
		{
			const xr_string why =
				deviation.empty() ? xr_string("sun positions known in one of them only") : "off at " + deviation;
			Msg("! SGI: the loaded level.sgi was baked for another sun path (%s); a box bake cannot be merged "
			    "into it. Bake the whole level",
			    why.c_str());
			return false;
		}
		if (!(loaded.encoding == sgi::Data().encoding))
		{
			Msg("! SGI: the loaded level.sgi has another encoding; a box bake cannot be merged into it. Bake the "
			    "whole level");
			return false;
		}
	}
	in.frozen = &loaded;
	StartBake(std::move(in));
	return true;
}

void CSgiBake::StartQueued()
{
	const Fbox& b = m_queue[m_queue_next++];
	Msg("* SGI: re-bake box %u of %u: %.1f %.1f %.1f %.1f %.1f %.1f", m_queue_next, u32(m_queue.size()), b.min.x,
	    b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
	if (StartBox(b))
		return;
	Msg("! SGI: the re-bake stopped; %u of %u boxes left unbaked", u32(m_queue.size()) - m_queue_next + 1,
	    u32(m_queue.size()));
	m_queue.clear();
	m_queue_next = 0;
}

void CSgiBake::CmdRebake()
{
	Rebake(0.f);
}

void CSgiBake::CmdRebakeFull()
{
	Rebake(ps_r__sgi_rebake_margin);
}

void CSgiBake::Rebake(float margin)
{
	if (!CanStart())
		return;
	xr_vector<sgi::ChangePlace> places;
	xr_vector<Fbox> boxes;
	if (!FindChanges(margin, places, boxes))
		return;
	if (boxes.empty())
	{
		Msg("SGI: the level's geometry matches level.sgi in its %u baked boxes; nothing to re-bake",
		    u32(RImplementation.sgi.Loaded().boxes.size()));
		return;
	}
	Msg("* SGI: re-baking %u places of changed geometry in %u boxes (margin %.1f m)", u32(places.size()),
	    u32(boxes.size()), margin);
	m_queue = std::move(boxes);
	m_queue_next = 0;
	StartQueued();
}

bool CSgiBake::CanStart() const
{
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return false;
	}
	if (m_baker)
	{
		Msg("SGI: a bake or probe is running; r__sgi_status shows its progress");
		return false;
	}
	if (!CSgi::RendererReady())
		return false;
	RImplementation.sgi.CancelOpeningBake();
	return true;
}

bool CSgiBake::GatherInputs(sgi::BakeInputs& in) const
{
	in.level = g_pGameLevel->name();
	in.spacing = ps_r__sgi_spacing;
	in.rays = u32(ps_r__sgi_bake_rays);
	in.bounces = u32(ps_r__sgi_bake_bounces);
	in.albedo = ps_r__sgi_bake_albedo;
	in.filter = u32(ps_r__sgi_bake_filter);
	in.leaf_pass = ps_r__sgi_bake_leaf_pass;
	in.portal_grid = ps_r__sgi_bake_portal_grid;
	in.portal_rays = ps_r__sgi_bake_portal_rays;
	in.sun_known = g_pGamePersistent != nullptr;
	if (in.sun_known)
	{
		CEnvironment& env = g_pGamePersistent->Environment();
		for (u32 h = 0; h < 24; ++h)
			in.sun_hp[h] = env.sun_hp[h];
		in.game_hour = RImplementation.sgi.SunHour();
	}
	const u32 hw = std::thread::hardware_concurrency();
	in.threads = hw > 1 ? hw - 1 : 1;
	if (!CSgi::OpenLevelFiles(in.level_file, in.geom_file))
		return false;
	sgi::LevelGeometry geometry;
	if (!geometry.Read(in.level_file, in.geom_file))
		return false;
	const xr_vector<sgi::ShaderMap> maps = sgi::ShaderMaps(in.level_file);

	IReader* chunk = in.level_file->open_chunk(fsL_SHADERS);
	if (!chunk)
	{
		Msg("! SGI: the level file has no shader table");
		return false;
	}
	const u32 count = chunk->r_u32();
	in.shader_names.resize(count);
	in.shader_class.assign(count, sgi::SHADER_SKIP);
	in.shader_no_samples.assign(count, 0);
	in.shader_texture.assign(count, -1);
	in.shader_lightmap.assign(count, -1);
	in.shader_albedo.assign(count, -1.f);
	in.shader_chroma.assign(count, Fvector().set(1.f, 1.f, 1.f));
	u32 albedo_read = 0, albedo_d3dx = 0, albedo_transparent = 0, albedo_failed = 0, alpha_d3dx = 0;
	CTimerBase albedo_timer;
	albedo_timer.Start();
	auto texture_albedo = [&](LPCSTR texture, bool aref)
	{
		const shared_str key(texture);
		for (const auto& it : m_albedo_cache)
			if (it.first.first == key && it.first.second == aref)
				return it.second;
		albedo_read++;
		float albedo = -1.f;
		Fvector chroma = {1.f, 1.f, 1.f};
		LPCSTR error = "not found", d3dx_error = nullptr;
		string_path fn;
		const bool found = FS.exist(fn, "$level$", texture, ".dds") || FS.exist(fn, "$game_textures$", texture, ".dds");
		// A fully transparent alpha-tested texture: its triangles are never hit, the albedo is not needed.
		bool transparent = false;
		if (IReader* file = found ? FS.r_open(fn) : nullptr)
		{
			if (!sgi::TextureAlbedo(file, aref, albedo, chroma, error))
			{
				albedo = -1.f;
				transparent = !error;
				if (!transparent && texture_albedo_d3dx(file, aref, albedo, chroma, d3dx_error))
					albedo_d3dx++;
				else if (!transparent)
				{
					albedo = -1.f;
					transparent = !d3dx_error;
				}
			}
			FS.r_close(file);
		}
		if (transparent)
			albedo_transparent++;
		else if (albedo < 0.f)
		{
			Msg("! SGI: texture %s: %s%s%s; its shaders reflect r__sgi_bake_albedo %.2f", texture, error,
			    d3dx_error ? ", D3DX: " : "", d3dx_error ? d3dx_error : "", in.albedo);
			albedo_failed++;
		}
		if (albedo < 0.f)
			chroma.set(1.f, 1.f, 1.f);
		m_albedo_cache.emplace_back(std::make_pair(key, aref), std::make_pair(albedo, chroma));
		return std::make_pair(albedo, chroma);
	};
	for (u32 i = 0; i < count; ++i)
	{
		chunk->r_stringZ(in.shader_names[i]);
		if (i >= maps.size() || maps[i].cls == sgi::SHADER_SKIP)
			continue;
		const bool aref = maps[i].cls == sgi::SHADER_AREF;
		in.shader_class[i] = maps[i].cls;
		in.shader_no_samples[i] = maps[i].no_samples ? 1 : 0;

		// "blender/texture,..."
		string512 texture;
		LPCSTR name = in.shader_names[i].c_str();
		LPCSTR slash = name ? strchr(name, '/') : nullptr;
		if (!slash)
			continue;

		if (i < maps.size() && maps[i].name.size())
		{
			int index = -1;
			for (u32 k = 0; k < in.lightmaps.size() && index < 0; ++k)
				if (in.lightmaps[k].first == maps[i].name)
					index = int(k);
			if (index < 0)
			{
				string_path fn;
				IReader* file = FS.exist(fn, "$level$", maps[i].name.c_str(), ".dds") ? FS.r_open(fn) : nullptr;
				index = int(in.lightmaps.size());
				in.lightmaps.emplace_back(maps[i].name, file);
				in.lightmap_base_uv.push_back(maps[i].base_uv ? 1 : 0);
			}
			in.shader_lightmap[i] = index;
		}

		_GetItem(slash + 1, 0, texture);
		if (!texture[0])
			continue;
		const std::pair<float, Fvector> albedo = texture_albedo(texture, aref);
		in.shader_albedo[i] = albedo.first;
		in.shader_chroma[i] = albedo.second;
		if (!aref)
			continue;
		int index = -1;
		for (u32 k = 0; k < in.textures.size() && index < 0; ++k)
			if (0 == xr_strcmp(in.textures[k].first.c_str(), texture))
				index = int(k);
		if (index < 0)
		{
			string_path fn;
			IReader* file = FS.exist(fn, "$game_textures$", texture, ".dds") ? FS.r_open(fn) : nullptr;
			if (!file)
			{
				Msg("! SGI: texture %s of alpha-tested shader %s not found; it blocks light fully", texture, name);
				continue;
			}
			if (!sgi::AlphaReadable(file))
			{
				LPCSTR error = nullptr;
				if (IReader* rgba = alpha_rgba8_d3dx(file, error))
				{
					FS.r_close(file);
					file = rgba;
					alpha_d3dx++;
				}
				else
					Msg("! SGI: texture %s: alpha mask, D3DX: %s", texture, error);
			}
			index = int(in.textures.size());
			in.textures.emplace_back(shared_str(texture), file);
		}
		in.shader_texture[i] = index;
	}
	chunk->close();
	xr_vector<sgi::MapKey> map_keys;
	sgi::LevelKeys(geometry, maps, in.visual_keys, map_keys);
	sgi::TreeKeys(in.level_file, geometry, in.tree_keys);
	sgi::GeometryCells(geometry, sgi::GEOM_CELL, in.cells);
	for (const std::pair<shared_str, IReader*>& lm : in.lightmaps)
	{
		const sgi::MapKey* mk = sgi::FindMapKey(map_keys, lm.first);
		in.lightmap_key.push_back(mk ? mk->key : 0);
		in.lightmap_bounds.push_back(mk ? mk->bounds : sgi::MapKey().bounds);
	}
	if (albedo_read)
		Msg("* SGI: albedo of %u base textures read in %u ms (%u through D3DX), %u fully transparent, %u not readable; "
		    "%u alpha masks through D3DX", albedo_read, albedo_timer.GetElapsed_ms(), albedo_d3dx, albedo_transparent,
		    albedo_failed, alpha_d3dx);
	return true;
}

void CSgiBake::StartBake(sgi::BakeInputs&& in)
{
	const u32 threads = in.threads;
	const shared_str level = in.level;
	const bool probe = in.probe;
	if (!probe && m_trace)
	{
		in.trace = true;
		in.trace_view = m_trace_view;
		in.trace_point = m_trace_point;
		in.trace_dir = m_trace_dir;
	}
	R_ASSERT(!m_baker);
	m_baker = xr_new<sgi::Baker>();
	m_baker->Start(std::move(in));
	Msg("* SGI: %s %s started (%u threads)", level.c_str(), probe ? "probe" : "bake", threads);
}

void CSgiBake::DumpSamples(const Fvector& p, const Fvector& n) const
{
	using namespace sgi;
	const Data& loaded = RImplementation.sgi.Loaded();
	if (loaded.bricks.empty())
	{
		Msg("* SGI probe: level.sgi holds no indoor samples");
		return;
	}
	const float c = loaded.spacing;
	const Ivector3 base = {iFloor(p.x / c), iFloor(p.y / c), iFloor(p.z / c)};
	const Fvector f = {p.x / c - float(base.x), p.y / c - float(base.y), p.z / c - float(base.z)};
	Msg("* SGI probe: baked samples at the 8 lattice corners around the point (match: normal within 25 degrees of the "
	    "probe normal and within slab + 2 cm):");
	for (int corner = 0; corner < 8; ++corner)
	{
		const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
		const Ivector3 q = {base.x + ox, base.y + oy, base.z + oz};
		const float w = (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
		const Ivector3 bc = {FloorDiv(q.x, BRICK_DIM), FloorDiv(q.y, BRICK_DIM), FloorDiv(q.z, BRICK_DIM)};
		const Brick* brick = nullptr;
		for (const Brick& b : loaded.bricks)
			if (b.coord.x == bc.x && b.coord.y == bc.y && b.coord.z == bc.z)
			{
				brick = &b;
				break;
			}
		if (!brick)
		{
			Msg("*   corner %d %d %d, weight %.2f: brick not baked", q.x, q.y, q.z, w);
			continue;
		}
		const u32 local = sgi::LocalPoint(q.x, q.y, q.z, bc.x, bc.y, bc.z);
		u32 first = 0;
		for (u32 i = 0; i < local; ++i)
			first += brick->counts[i];
		const u8 lost = brick->lost[local];
		Msg("*   corner %d %d %d, weight %.2f: %u samples, lost:%s%s", q.x, q.y, q.z, w, brick->counts[local],
		    lost & LOST_OVERFLOW ? " cap" : "", lost & LOST_HIDDEN ? " hidden" : "");
		Fvector L;
		L.set(float(q.x) * c, float(q.y) * c, float(q.z) * c);
		for (u32 k = 0; k < brick->counts[local]; ++k)
		{
			const Sample& s = brick->samples[first + k];
			const Fvector sn = UnpackNormal(s.normal);
			const float offset = PlaneOffset(s.plane, c);
			const float below = -float((s.plane >> 16) & 0xFF) * .001f, above = float(s.plane >> 24) * .001f;
			Fvector rel;
			rel.sub(p, L);
			const float dist = sn.dotproduct(rel) - offset;
			// SGI_NORMAL_COS, SGI_PLANE_TOLERANCE and SGI_REGION_TOLERANCE in shaders/r3/sgi_lookup.h.
			const bool in_region = InRegion(s.region, SampleAxis(s.normal), rel, c, LOOKUP_TOLERANCE);
			const bool match = sn.dotproduct(n) >= LOOKUP_COS && dist >= below - LOOKUP_TOLERANCE &&
				dist <= above + LOOKUP_TOLERANCE && in_region;
			u32 ra, rb;
			RegionAxes(SampleAxis(s.normal), ra, rb);
			auto step = [&](u32 shift) { return (float((s.region >> shift) & 15) / float(REGION_STEPS) * 2.f - 1.f) * c; };
			string128 line = "";
			float line_angle, line_offset;
			if (RegionLine(s.region, c, line_angle, line_offset))
				xr_sprintf(line, " beyond a line at %.0f deg, %+.3f m", rad2deg(line_angle), line_offset);
			float sky[4];
			UnpackSky(s.light, sky);
			u32 h0, h1;
			float w0, w1;
			SunHours(RImplementation.sgi.SunHour(), h0, h1, w0, w1);
			float sun_max = 0.f;
			u32 sun_max_hour = 0;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				if (UnpackSun(loaded.encoding, s.sun, s.info, h) > sun_max)
				{
					sun_max = UnpackSun(loaded.encoding, s.sun, s.info, h);
					sun_max_hour = h;
				}
			Msg("*     %s n %5.2f %5.2f %5.2f, plane %+.3f m (slab %.3f..%.3f), region %c %+.2f..%+.2f %c %+.2f..%+.2f%s "
			    "(probe %+.2f %+.2f%s), open %.2f, sky V %.4f at "
			    "its normal, %.4f at the probe normal, sun bounce now %.4f (most %.4f at %02u:00)%s",
			    match ? "MATCH" : "     ", sn.x, sn.y, sn.z, dist, below, above, "xyz"[ra], step(0), step(4), "xyz"[rb],
			    step(8), step(12), line, rel[ra], rel[rb], in_region ? "" : ", outside", float(s.info & 0xFF) / 255.f,
			    sgi_internal::sh_visibility(sky, sn), sgi_internal::sh_visibility(sky, n),
			    w0 * UnpackSun(loaded.encoding, s.sun, s.info, h0) + w1 * UnpackSun(loaded.encoding, s.sun, s.info, h1),
			    sun_max, sun_max_hour,
			    s.info & INFO_HIDDEN ? ", HIDDEN" : "");
		}
	}
}

void CSgiBake::DumpCollapsed(const Fvector& p) const
{
	using namespace sgi;
	// Triangles whose bounds, grown by this much, hold the point.
	const float NEAR_TRI = .02f;
	const Data& loaded = RImplementation.sgi.Loaded();
	u32 meshes_near = 0;
	for (u32 m = 0; m < loaded.collapsed.size(); ++m)
	{
		const CollapsedMesh& mesh = loaded.collapsed[m];
		u32 shown = 0, covering = 0;
		for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3)
		{
			Fbox b;
			b.invalidate();
			for (u32 k = 0; k < 3; ++k)
				b.modify(mesh.positions[mesh.indices[t + k]]);
			b.grow(NEAR_TRI);
			if (!b.contains(p))
				continue;
			if (!covering++)
				Msg("* SGI probe: loaded collapsed chart mesh %u (visual %u, %u triangles), its triangles around the point:",
				    m, mesh.visual, u32(mesh.indices.size() / 3));
			if (shown++ >= 8)
				continue;
			string512 line;
			int len = xr_sprintf(line, "*   triangle %u:", u32(t / 3));
			for (u32 k = 0; k < 3; ++k)
			{
				const u16 v = mesh.indices[t + k];
				const Fvector& q = mesh.positions[v];
				const VertexLight& l = mesh.lights[v];
				len += xr_sprintf(line + len, sizeof(line) - len, " | %.3f %.3f %.3f sky %.4f share %u", q.x, q.y, q.z,
				                  l.sky, l.info & 0xFF);
			}
			Msg("%s", line);
		}
		if (covering)
		{
			meshes_near++;
			if (covering > 8)
				Msg("*   ... %u more", covering - 8);
		}
	}
	if (!meshes_near)
		Msg("* SGI probe: no loaded collapsed chart mesh triangle around the point (%u meshes loaded)",
		    u32(loaded.collapsed.size()));
}

void CSgiBake::CmdProbe()
{
	if (!CanStart())
		return;
	sgi::BakeInputs in;
	in.whole_level = true;
	in.probe = true;
	in.probe_origin = Device.vCameraPosition;
	in.probe_dir = Device.vCameraDirection;
	if (!GatherInputs(in))
		return;
	// Debris is found over the baked boxes, as the bakes found it, on the loaded lattice.
	const sgi::Data& loaded = RImplementation.sgi.Loaded();
	if (!loaded.boxes.empty())
	{
		in.spacing = loaded.spacing;
		const float B = float(sgi::BRICK_DIM) * loaded.spacing;
		in.whole_level = false;
		in.box.invalidate();
		for (const sgi::BrickRange& r : loaded.boxes)
		{
			in.box.modify(Fvector().set(float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B));
			in.box.modify(Fvector().set(float(r.hi.x + 1) * B, float(r.hi.y + 1) * B, float(r.hi.z + 1) * B));
		}
	}
	StartBake(std::move(in));
}

void CSgiBake::CmdTrace(LPCSTR args)
{
	if (args && !xr_strcmp(args, "off"))
	{
		m_trace = false;
		Msg("SGI: the bakes trace no samples");
		return;
	}
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return;
	}
	if (args && args[0])
	{
		float v[3];
		char extra;
		if (sscanf(args, "%f %f %f %c", &v[0], &v[1], &v[2], &extra) != 3)
		{
			Msg("SGI: r__sgi_bake_trace takes no arguments (the surface under the crosshair), x y z in metres, or off");
			return;
		}
		m_trace = true;
		m_trace_view = false;
		m_trace_point.set(v[0], v[1], v[2]);
		Msg("SGI: the following bakes trace the samples nearest %.3f %.3f %.3f", v[0], v[1], v[2]);
		return;
	}
	m_trace = true;
	m_trace_view = true;
	m_trace_point = Device.vCameraPosition;
	m_trace_dir = Device.vCameraDirection;
	Msg("SGI: the following bakes trace the samples at the surface under the crosshair");
}

void CSgiBake::CmdStatus() const
{
	if (m_baker)
	{
		const u64 total = m_baker->ProgressTotal();
		const LPCSTR what = m_baker->Inputs().probe ? "probe of" : "baking";
		if (total)
			Msg("SGI: %s %s: %s, %llu / %llu", what, m_baker->Inputs().level.c_str(), m_baker->Stage(),
			    m_baker->ProgressDone(), total);
		else
			Msg("SGI: %s %s: %s", what, m_baker->Inputs().level.c_str(), m_baker->Stage());
	}
	else if (!RImplementation.sgi.OpeningBakeStatus())
		Msg("SGI: no bake running");
	if (m_baker && !m_queue.empty())
		Msg("SGI: re-bake: box %u of %u", m_queue_next, u32(m_queue.size()));
}
