#include "stdafx.h"
#include "sgi_bake_cmd.h"
#include "sgi_bake.h"
#include "sgi_bake_compare.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../xrRender/Blender_BmmD.h"
#include "../xrRender/Blender_tree.h"
#include "../xrRender/ResourceManager.h"
#include "../xrRender/blenders/Blender_CLSID.h"
#include "../xrRender/dxRenderDeviceRender.h"
#include "../../xrEngine/IGame_Level.h"
#include "../../xrEngine/IGame_Persistent.h"
#include "../../xrEngine/Environment.h"
#include "../../xrEngine/xrLevel.h"

extern xr_task_group textures_load_tasks;

namespace
{
	// The shaders of a level file's shader table as the level's loader creates them, their textures loaded.
	xr_vector<ref_shader> level_shaders(IReader* level)
	{
		xr_vector<ref_shader> shaders;
		IReader* chunk = level->open_chunk(fsL_SHADERS);
		if (!chunk)
			return shaders;
		shaders.resize(chunk->r_u32());
		CResourceManager* resources = dxRenderDeviceRender::Instance().Resources;
		const BOOL deferred = resources->bDeferredLoad;
		resources->DeferredLoad(TRUE);
		for (ref_shader& shader : shaders)
		{
			shared_str full;
			chunk->r_stringZ(full);
			if (!full.size() || !strchr(full.c_str(), '/'))
				continue;
			string512 blender;
			xr_strcpy(blender, full.c_str());
			LPSTR textures = strchr(blender, '/');
			*textures++ = 0;
			shader = resources->Create(blender, textures);
		}
		// _CreateTexture queues each new texture's Load with a raw pointer: it must run before the shaders release it.
		textures_load_tasks.wait();
		resources->DeferredLoad(deferred);
		chunk->close();
		return shaders;
	}

	// The places' bounds grown by margin. Two that overlap become one where that box holds at most JOIN_GROWTH times
	// their volumes, or one holds the other; others stay apart, overlapping (a later box bake takes the overlap).
	const float JOIN_GROWTH = 1.25f;
	void ChangeBoxes(const xr_vector<sgi::ChangePlace>& places, float margin, xr_vector<Fbox>& out)
	{
		out.clear();
		for (const sgi::ChangePlace& p : places)
		{
			Fbox b = p.bounds;
			b.grow(margin);
			out.push_back(b);
		}
		for (bool joined = true; joined;)
		{
			joined = false;
			for (u32 i = 0; i < out.size() && !joined; ++i)
				for (u32 j = i + 1; j < out.size() && !joined; ++j)
				{
					if (!out[i].intersect(out[j]))
						continue;
					Fbox both = out[i];
					both.merge(out[j]);
					const float apart = out[i].getvolume() + out[j].getvolume();
					if (both.getvolume() > JOIN_GROWTH * apart && !out[i].contains(out[j]) && !out[j].contains(out[i]))
						continue;
					out[i] = both;
					out.erase(out.begin() + j);
					joined = true;
				}
		}
	}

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

	// The scene was baked for the sun path the bake's inputs hold; false with a "!" line.
	bool same_sun_path(const sgi::Provenance& scene, const sgi::BakeInputs& in, LPCSTR bake)
	{
		const xr_string deviation = sgi::SunPathDeviation(scene.sun_hp, in.sun_hp);
		if (scene.sun_known == in.sun_known && deviation.empty())
			return true;
		const xr_string why =
			deviation.empty() ? xr_string("sun positions known in one of them only") : "off at " + deviation;
		Msg("! SGI: the loaded level.sgi was baked for another sun path (%s); the %s bake reads its sun. Bake the "
		    "whole level",
		    why.c_str(), bake);
		return false;
	}
}

CSgiBake::CSgiBake() : m_baker(nullptr) {}

void CSgiBake::Cancel()
{
	m_chain = false;
	if (!m_baker)
		return;
	m_baker->Cancel();
	m_baker->Join();
	m_baker->CloseInputs();
	xr_delete(m_baker);
	if (m_named_run)
	{
		m_named_queue.clear();
		EndNamed();
		return;
	}
	RImplementation.sgi.RestoreShade();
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
	if (m_named_run)
	{
		// A level being loaded takes $level$: the named bake must not read or save there.
		string_path folder;
		FS.update_path(folder, "$level$", "");
		if (g_pGameLevel || xr_strcmp(folder, m_named_folder))
		{
			Msg("! SGI: a level is loading; the bake of %s is cancelled", m_named_level.c_str());
			Cancel();
		}
	}
	if (!m_baker || !m_baker->Finished())
		return;
	m_baker->Join();
	m_baker->CloseInputs();
	Finish(*m_baker);
	if (!m_named_run)
		RImplementation.sgi.RestoreShade();
	const bool succeeded = m_baker->Succeeded();
	const bool probe = m_baker->Inputs().probe;
	const u32 kind = m_baker->Inputs().kind;
	const bool whole_level = m_baker->Inputs().whole_level;
	xr_delete(m_baker);
	// The textures the bake released are destroyed on a flush, which an unfocused game never presents.
	HW.pContext->Flush();
	const bool chain = m_chain;
	m_chain = false;
	if (m_named_run)
	{
		const bool to_openings = chain || m_named_kind == sgi::FILE_TREES || m_named_rebake;
		bool more = false;
		if (succeeded && chain && kind == sgi::FILE_SCENE)
			more = StartTrees();
		else if (succeeded && chain && kind == sgi::FILE_TREES)
			more = StartTransfer();
		else if (succeeded && to_openings &&
		         (kind == sgi::FILE_TREES || kind == sgi::FILE_TRANSFER || (m_named_rebake && kind == sgi::FILE_SCENE)))
			more = StartOpenings();
		if (more)
		{
			m_chain = chain;
			return;
		}
		if (succeeded && kind == (to_openings ? u32(sgi::FILE_OPENINGS) : m_named_kind))
			Msg("* SGI: %s baked from its files", m_named_level.c_str());
		else
			Msg("! SGI: the bake of %s did not finish", m_named_level.c_str());
		StartNamed();
		return;
	}
	if (!succeeded || probe || m_baker)
		return;
	if (kind == sgi::FILE_SCENE && whole_level && chain)
	{
		Msg("* SGI: the whole-level bake goes on with the tree-type visuals (r__sgi_bake_trees)");
		m_chain = StartTrees();
		if (!m_chain)
			StartOpenings();
		return;
	}
	if (kind == sgi::FILE_SCENE || kind == sgi::FILE_TREES)
		StartOpenings();
}

void CSgiBake::CmdBakeTrees(LPCSTR args)
{
	if (!g_pGameLevel)
	{
		CmdNamed(args, sgi::FILE_TREES);
		return;
	}
	if (args && args[0])
	{
		Msg("SGI: r__sgi_bake_trees takes level names only with no level loaded");
		return;
	}
	if (!CanStart())
		return;
	m_chain = false;
	StartTrees();
}

void CSgiBake::CmdNamed(LPCSTR args, u32 kind)
{
	LPCSTR command = kind == sgi::FILE_TREES ? "r__sgi_bake_trees" :
		kind == sgi::FILE_TRANSFER ? "r__sgi_bake_transfer" :
		kind == sgi::FILE_OPENINGS ? "r__sgi_bake_openings" : "r__sgi_bake";
	if (m_baker || m_named_run)
	{
		Msg("SGI: a bake is running; r__sgi_status shows its progress");
		return;
	}
	if (!CSgi::RendererReady())
		return;
	xr_vector<shared_str> names;
	if (!NamedLevels(args, false, command, names))
		return;
	m_named_queue = names;
	m_named_kind = kind;
	m_named_rebake = false;
	StartNamed();
}

void CSgiBake::CmdNamedRebake(LPCSTR args, u32 kind, float margin, LPCSTR command)
{
	if (m_baker || m_named_run)
	{
		Msg("SGI: a bake is running; r__sgi_status shows its progress");
		return;
	}
	if (!CSgi::RendererReady())
		return;
	xr_vector<shared_str> names;
	if (!NamedLevels(args, true, command, names))
		return;
	if (ps_r__sgi_bake_box_main && kind == sgi::FILE_SCENE)
		Msg("* SGI: %s: %u levels; boxes go into each level's %s", command, u32(names.size()),
		    sgi::FileName(sgi::FILE_SCENE));
	else
		Msg("* SGI: %s: %u levels; patch and opening files go to %s", command, u32(names.size()), PATCH_FOLDER);
	m_named_queue = names;
	m_named_kind = kind;
	m_named_rebake = true;
	m_named_margin = margin;
	StartNamed();
}

bool CSgiBake::NamedLevels(LPCSTR args, bool all, LPCSTR command, xr_vector<shared_str>& names) const
{
	names.clear();
	const int count = args ? _GetItemCount(args, ' ') : 0;
	for (int i = 0; i < count; ++i)
	{
		string256 name;
		_GetItem(args, i, name, ' ');
		if (!name[0])
			continue;
		string_path rel, fn;
		strconcat(sizeof(rel), rel, name, "\\level");
		if (!FS.exist(fn, "$game_levels$", rel))
		{
			Msg("! SGI: %s: no level of that name", name);
			return false;
		}
		names.push_back(name);
	}
	if (names.empty() && all)
	{
		FS_FileSet folders;
		FS.file_list(folders, "$game_levels$", FS_ListFolders | FS_RootOnly);
		for (const FS_File& f : folders)
		{
			string256 name;
			xr_strcpy(name, f.name.c_str());
			const size_t len = xr_strlen(name);
			if (len && (name[len - 1] == '\\' || name[len - 1] == '/'))
				name[len - 1] = 0;
			string_path rel, fn;
			strconcat(sizeof(rel), rel, name, "\\", sgi::FileName(sgi::FILE_SCENE));
			if (name[0] && FS.exist(fn, "$game_levels$", rel))
				names.push_back(name);
		}
		if (names.empty())
			Msg("SGI: no level folder holds a %s", sgi::FileName(sgi::FILE_SCENE));
		return !names.empty();
	}
	if (names.empty())
	{
		Msg("SGI: no level loaded; %s <level> [<level> ...] bakes levels by name from their files", command);
		return false;
	}
	return true;
}

void CSgiBake::StartNamed()
{
	while (!m_named_queue.empty())
	{
		m_named_level = m_named_queue.front();
		m_named_queue.erase(m_named_queue.begin());
		string_path folder;
		strconcat(sizeof(folder), folder, m_named_level.c_str(), "\\");
		FS.get_path("$level$")->_set(folder);
		FS.update_path(m_named_folder, "$level$", "");
		m_named.Clear();
		xr_delete(m_files);
		m_albedo_cache.clear();
		m_named_run = true;
		m_chain = false;
		Msg("* SGI: %s: baking from its files, no level loaded", m_named_level.c_str());
		if (m_named_rebake)
		{
			if (StartRebake())
				return;
			xr_delete(m_files);
			continue;
		}
		if (m_named_kind != sgi::FILE_SCENE)
		{
			auto load = [&](u32 kind)
			{
				string_path fn;
				IReader* r = FS.exist(fn, "$level$", sgi::FileName(kind)) ? FS.r_open(fn) : nullptr;
				const bool read = r && m_named.Load(kind, *r, fn);
				if (r)
					FS.r_close(r);
				return read;
			};
			if (!load(sgi::FILE_SCENE))
				Msg("! SGI: %s: no readable %s; the bake reads it", m_named_level.c_str(),
				    sgi::FileName(sgi::FILE_SCENE));
			else
			{
				if (m_named_kind == sgi::FILE_OPENINGS && !load(sgi::FILE_TREES))
					Msg("* SGI: %s: no readable %s; its opening light is baked without the tree shade",
					    m_named_level.c_str(), sgi::FileName(sgi::FILE_TREES));
				if (m_named_kind == sgi::FILE_TREES ? StartTrees() :
					m_named_kind == sgi::FILE_TRANSFER ? StartTransfer() : StartOpenings())
					return;
			}
		}
		else
		{
			sgi::BakeInputs in;
			in.whole_level = true;
			if (GatherInputs(in))
			{
				StartBake(std::move(in));
				m_chain = true;
				return;
			}
		}
		Msg("! SGI: %s is not baked", m_named_level.c_str());
	}
	EndNamed();
}

void CSgiBake::EndNamed()
{
	m_named_run = false;
	m_named_rebake = false;
	xr_delete(m_files);
	m_named.Clear();
	m_named_level = shared_str();
	m_albedo_cache.clear();
}

const sgi::Data& CSgiBake::Target() const
{
	return m_files ? m_files->Loaded() : m_named_run ? m_named : RImplementation.sgi.Loaded();
}

CSgi& CSgiBake::Live() const
{
	return m_files ? *m_files : RImplementation.sgi;
}

bool CSgiBake::Patched() const
{
	return (m_files || !m_named_run) && !Live().Patches().empty();
}

void CSgiBake::OutputPath(LPCSTR name, bool patch, string_path& fn) const
{
	if (!patch)
	{
		FS.update_path(fn, "$level$", name);
		return;
	}
	string_path rel;
	xr_sprintf(rel, "%s\\gamedata\\levels\\%s\\%s", PATCH_FOLDER,
	           m_named_run ? m_named_level.c_str() : g_pGameLevel->name().c_str(), name);
	FS.update_path(fn, "$fs_root$", rel);
}

bool CSgiBake::StartTrees()
{
	const sgi::Data& loaded = Target();
	const sgi::Provenance& scene = loaded.Scene();
	if (!scene.present)
	{
		Msg("SGI: no level.sgi loaded; the tree bake reads its light, bake the level first (r__sgi_bake)");
		return false;
	}
	if (scene.params.Find(sgi::PARAM_SCENE_TREES))
	{
		Msg("! SGI: the loaded level.sgi was baked with the trees as occluders (r__sgi_bake_scene_trees), a reference "
		    "for r__sgi_compare; no tree bake on it");
		return false;
	}
	sgi::BakeInputs in;
	in.kind = sgi::FILE_TREES;
	in.whole_level = true;
	if (!GatherInputs(in))
		return false;
	if (!same_sun_path(scene, in, "tree"))
		return false;
	in.spacing = loaded.spacing;
	scene.params.Get(sgi::PARAM_ALBEDO, in.albedo);
	in.filter = 0;
	in.portal_grid = 0.f;
	in.portal_rays = 0.f;
	in.shade_contrast = ps_r__sgi_bake_shade_contrast;
	in.shade_scale = ps_r__sgi_hemi_scale;
	in.shade_anchor = ps_r__sgi_anchor;
	in.shade_gamma = ps_r__sgi_gamma;
	in.shade_patches = u32(ps_r__sgi_bake_shade_patches);
	in.shade_filter = ps_r__sgi_bake_shade_filter;
	in.frozen = &loaded;
	if (ps_r__sgi_bake_shade_oracle)
	{
		string_path dir, fn;
		FS.update_path(dir, "$level$", "");
		FS.rescan_path(dir, TRUE);
		sgi::Data oracle;
		IReader* r = FS.exist(fn, "$level$", sgi::ORACLE_TREES_FILE) ? FS.r_open(fn) : nullptr;
		const bool ok = r && oracle.Load(sgi::FILE_TREES, *r, fn);
		if (r)
			FS.r_close(r);
		if (!ok || !oracle.shade.Count())
		{
			Msg("! SGI: r__sgi_bake_shade_oracle: no %s with a tree shade grid in the level folder (r__sgi_compare "
			    "writes it)",
			    sgi::ORACLE_TREES_FILE);
			return false;
		}
		in.shade_oracle = std::move(oracle.shade);
		Msg("* SGI: tree bake test (r__sgi_bake_shade_oracle): hits take the tree shade of %s, %u entries",
		    sgi::ORACLE_TREES_FILE, in.shade_oracle.Count());
	}
	StartBake(std::move(in));
	return true;
}

void CSgiBake::CmdBakeTransfer(LPCSTR args)
{
	if (!g_pGameLevel)
	{
		CmdNamed(args, sgi::FILE_TRANSFER);
		return;
	}
	if (args && args[0])
	{
		Msg("SGI: r__sgi_bake_transfer takes level names only with no level loaded");
		return;
	}
	if (!CanStart())
		return;
	m_chain = false;
	StartTransfer();
}

bool CSgiBake::StartTransfer()
{
	const sgi::Data& loaded = Target();
	if (!loaded.Scene().present)
	{
		Msg("SGI: no level.sgi loaded; the transfer bake reads its lattice, bake the level first (r__sgi_bake)");
		return false;
	}
	if (!m_named_run && !RImplementation.sgi.Patches().empty())
	{
		Msg("! SGI: %s is merged into the loaded level.sgi; the transfer bake reads level.sgi's own lattice. Bake it "
		    "where no patch applies, or with the level's name and no level loaded",
		    RImplementation.sgi.Patches().front().file.c_str());
		return false;
	}
	sgi::BakeInputs in;
	in.kind = sgi::FILE_TRANSFER;
	in.whole_level = true;
	if (!GatherInputs(in))
		return false;
	in.spacing = loaded.spacing;
	loaded.Scene().params.Get(sgi::PARAM_ALBEDO, in.albedo);
	in.transfer_rays = u32(ps_r__sgi_bake_transfer_rays);
	in.transfer_links = u32(ps_r__sgi_bake_transfer_links);
	in.transfer_bounces = u32(ps_r__sgi_bake_transfer_bounces);
	in.frozen = &loaded;
	StartBake(std::move(in));
	return true;
}

bool CSgiBake::StartOpenings()
{
	const sgi::Data& loaded = Target();
	const sgi::Provenance& scene = loaded.Scene();
	if (!scene.present)
	{
		Msg("SGI: no level.sgi loaded; the opening bake reads its light, bake the level first (r__sgi_bake)");
		return false;
	}
	sgi::BakeInputs in;
	in.kind = sgi::FILE_OPENINGS;
	in.whole_level = true;
	if (!GatherInputs(in))
		return false;
	const xr_string deviation = sgi::SunPathDeviation(scene.sun_hp, in.sun_hp);
	if (scene.sun_known != in.sun_known || !deviation.empty())
		Msg("* SGI: the opening bake takes the loaded level.sgi's sun path (%s)",
		    deviation.empty() ? "sun positions known in one of them only"
		                      : ("this environment's is off at " + deviation).c_str());
	in.sun_known = scene.sun_known;
	std::copy(scene.sun_hp, scene.sun_hp + sgi::SUN_HOURS, in.sun_hp);
	in.spacing = loaded.spacing;
	scene.params.Get(sgi::PARAM_ALBEDO, in.albedo);
	in.filter = 0;
	in.portal_grid = 0.f;
	in.portal_rays = 0.f;
	in.opening_rays = u32(ps_r__sgi_opening_rays);
	in.frozen = &loaded;
	StartBake(std::move(in));
	return true;
}

void CSgiBake::CmdBakeOpenings(LPCSTR args)
{
	if (!g_pGameLevel)
	{
		CmdNamed(args, sgi::FILE_OPENINGS);
		return;
	}
	if (args && args[0])
	{
		Msg("SGI: r__sgi_bake_openings takes level names only with no level loaded");
		return;
	}
	if (!CanStart())
		return;
	m_chain = false;
	StartOpenings();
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
		u32 tree;
		float hemi;
		if (baker.ProbeTreeHit(tree, hemi))
			RImplementation.sgi.LogTree(tree, hemi);
		return;
	}

	sgi::BakeResult& result = baker.Result();
	if (baker.Inputs().kind == sgi::FILE_OPENINGS)
	{
		const sgi::Provenance& part = result.data.part[sgi::FILE_OPENINGS];
		if (m_named_run && !m_files)
		{
			m_named.part[sgi::FILE_OPENINGS] = part;
			m_named.openings = std::move(result.data.openings);
		}
		else
			Live().SetOpenings(std::move(result.data.openings), part);
		result.Clear();
		if (!Target().openings.empty())
			Save(Target(), sgi::FILE_OPENINGS);
		return;
	}
	const bool named_data = m_named_run && !m_files;
	sgi::Data detached;
	if (!named_data)
		detached = Live().Detach();
	sgi::Data& data = named_data ? m_named : detached;
	if (baker.Inputs().kind == sgi::FILE_TRANSFER)
	{
		data.Clear(sgi::FILE_TRANSFER);
		data.part[sgi::FILE_TRANSFER] = result.data.part[sgi::FILE_TRANSFER];
		data.transfer = std::move(result.data.transfer);
		result.Clear();
		Save(data, sgi::FILE_TRANSFER);
		if (!named_data)
			Live().Attach(std::move(detached));
		return;
	}
	if (baker.Inputs().kind == sgi::FILE_TREES)
	{
		data.Clear(sgi::FILE_TREES);
		data.part[sgi::FILE_TREES] = result.data.part[sgi::FILE_TREES];
		data.canopy = std::move(result.data.canopy);
		data.shade = std::move(result.data.shade);
		data.shade_indoor = std::move(result.data.shade_indoor);
		data.trees = std::move(result.data.trees);
		data.tree_models = std::move(result.data.tree_models);
		data.tree_model_placements = std::move(result.data.tree_model_placements);
		result.Clear();
		Save(data, sgi::FILE_TREES);
		if (!named_data)
			Live().Attach(std::move(detached));
		return;
	}
	const xr_vector<sgi::BrickRange> baked = result.data.boxes;
	const sgi::Provenance made = result.data.Scene();
	if (baker.Inputs().whole_level)
	{
		sgi::Data& r = result.data;
		data.Clear(sgi::FILE_SCENE);
		data.Scene() = made;
		data.spacing = r.spacing;
		data.boxes.swap(r.boxes);
		data.bricks.swap(r.bricks);
		data.vertices.swap(r.vertices);
		data.texels.swap(r.texels);
		data.collapsed.swap(r.collapsed);
		std::swap(data.colour, r.colour);
		std::swap(data.geometry, r.geometry);
		result.Clear();
		Save(data, sgi::FILE_SCENE);
		if (named_data)
			return;
		Live().ClearPatches();
	}
	else
	{
		if (data.part[sgi::FILE_TREES].present)
			Msg("~ SGI: the tree light near the box is the one %s holds, baked before the box; r__sgi_bake_trees bakes "
			    "it on the new light",
			    sgi::FileName(sgi::FILE_TREES));
		if (m_box_main)
			SaveMain(data, result.data, baked);
		else
		{
			sgi::Merge(data, result.data, baked);
			SavePatch(data, baked, made);
		}
	}
	Live().Attach(std::move(detached));
	Live().OnBakeMerged(baked);
}

bool CSgiBake::CanWriteMain(const xr_vector<Fbox>& boxes) const
{
	LPCSTR scene = sgi::FileName(sgi::FILE_SCENE);
	if (!Live().Loaded().Scene().present)
	{
		Msg("! SGI: no %s loaded to write the boxes into (r__sgi_bake_box_main 1); bake the whole level first", scene);
		return false;
	}
	if (!Live().Patches().empty())
	{
		Msg("! SGI: %s is merged into the loaded light, which r__sgi_bake_box_main 1 would write into %s; take the "
		    "patch out of the level folder, load the level again when it was baked since the load, or set it to 0",
		    Live().Patches().front().file.c_str(), scene);
		return false;
	}
	xr_vector<sgi::Change> changes;
	Live().Changes(changes);
	for (const sgi::Change& c : changes)
	{
		bool inside = false;
		for (const Fbox& b : boxes)
			inside = inside || (b.contains(c.box.min) && b.contains(c.box.max));
		if (inside)
			continue;
		Fvector at;
		c.box.getcenter(at);
		Msg("! SGI: the level's geometry differs from %s outside the boxes, e.g. at %.1f %.1f %.1f; "
		    "r__sgi_bake_box_main 1 would lose its light there. r__sgi_changes lists the places; bake them too or set "
		    "it to 0",
		    scene, at.x, at.y, at.z);
		return false;
	}
	return true;
}

void CSgiBake::SaveMain(sgi::Data& data, sgi::Data& result, const xr_vector<sgi::BrickRange>& baked) const
{
	// A re-bake by level name loads no light transfer.
	string_path fn;
	if (m_files && FS.exist(fn, "$level$", sgi::FileName(sgi::FILE_TRANSFER)))
		if (IReader* r = FS.r_open(fn))
		{
			const bool ok = data.Load(sgi::FILE_TRANSFER, *r, fn);
			FS.r_close(r);
			const sgi::Transfer& t = data.transfer;
			if (!ok || data.part[sgi::FILE_TRANSFER].scene_baked_at != data.Scene().baked_at ||
			    t.samples != data.SampleCount() || t.brick_first.size() != data.bricks.size() + 1)
				data.Clear(sgi::FILE_TRANSFER);
		}
	sgi::Merge(data, result, baked);
	Save(data, sgi::FILE_SCENE);
	if (!data.part[sgi::FILE_TRANSFER].present)
		return;
	Save(data, sgi::FILE_TRANSFER);
	Msg("~ SGI: indoor surfaces in the box take no bounced light of dynamic lights until r__sgi_bake_transfer");
	if (m_files)
		data.Clear(sgi::FILE_TRANSFER);
}

void CSgiBake::SavePatch(const sgi::Data& live, const xr_vector<sgi::BrickRange>& baked,
                         const sgi::Provenance& made) const
{
	xr_string tag;
	for (LPCSTR c = ps_r__sgi_patch; *c; ++c)
		if (isalnum(u8(*c)) || *c == '_' || *c == '-')
			tag += char(tolower(u8(*c)));
	if (tag.empty())
		tag = Live().GeometryTag();
	const xr_string name = sgi::PATCH_PREFIX + tag + ".sgi";
	xr_vector<sgi::BrickRange> boxes;
	for (const CSgi::Patch& p : Live().Patches())
		if (p.file == name)
			boxes = p.boxes;
	for (const sgi::BrickRange& b : baked)
	{
		boxes.erase(std::remove_if(boxes.begin(), boxes.end(), [&](const sgi::BrickRange& k)
		                           { return b.Contains(k.lo) && b.Contains(k.hi); }),
		            boxes.end());
		boxes.push_back(b);
	}
	sgi::Data patch;
	sgi::ExtractPatch(live, boxes, patch);
	patch.Scene() = made;
	patch.Scene().scene_baked_at = live.Scene().baked_at;
	string_path fn;
	OutputPath(name.c_str(), true, fn);
	IWriter* w = FS.w_open(fn);
	if (!w || !w->valid())
	{
		if (w)
			FS.w_close(w);
		Msg("! SGI: cannot write %s; the bake is loaded but not saved", fn);
		return;
	}
	sgi::Save(patch, sgi::FILE_PATCH, *w);
	FS.w_close(w);
	Live().OnPatchSaved(name, boxes);
	Live().OnSessionFile(fn);
	Msg("* SGI: wrote %s (%s unchanged): %u boxes, %u bricks, %llu samples, %llu vertices, %llu texels, %u collapsed "
	    "chart meshes; it applies on top of %s where its geometry cells fit the loaded level",
	    fn, sgi::FileName(sgi::FILE_SCENE), u32(boxes.size()), u32(patch.bricks.size()), patch.SampleCount(),
	    patch.VertexCount(), patch.TexelCount(), u32(patch.collapsed.size()), sgi::FileName(sgi::FILE_SCENE));
}

bool CSgiBake::FindChanges(float margin, xr_vector<sgi::ChangePlace>& places, xr_vector<Fbox>& boxes) const
{
	places.clear();
	boxes.clear();
	if (!m_files && !g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return false;
	}
	const sgi::Data& loaded = Live().Loaded();
	if (loaded.boxes.empty())
	{
		Msg("SGI: no level.sgi with baked boxes loaded");
		return false;
	}
	if (loaded.geometry.cell != sgi::GEOM_CELL)
		Msg("! SGI: level.sgi has no geometry cells of %.1f m; only records the load matched to no visual count",
		    sgi::GEOM_CELL);
	xr_vector<sgi::Change> changes;
	Live().Changes(changes);
	sgi::ClusterChanges(changes, sgi::GEOM_CELL, places);
	ChangeBoxes(places, margin, boxes);
	return true;
}

void CSgiBake::CmdChanges() const
{
	xr_vector<sgi::ChangePlace> places;
	xr_vector<Fbox> boxes;
	if (!FindChanges(0.f, places, boxes))
		return;
	u32 trees_differ, trees_unlit;
	RImplementation.sgi.TreeChanges(trees_differ, trees_unlit);
	if (!RImplementation.sgi.Loaded().part[sgi::FILE_TREES].present)
		Msg("SGI: no %s loaded; r__sgi_bake_trees bakes the tree-type visuals", sgi::FileName(sgi::FILE_TREES));
	else if (trees_differ || trees_unlit)
		Msg("SGI: tree-type visuals: %u loaded ones lit from another tree's baked light, %u without baked light; "
		    "r__sgi_bake_trees bakes them again",
		    trees_differ, trees_unlit);
	else
		Msg("SGI: the tree-type visuals match %s", sgi::FileName(sgi::FILE_TREES));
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
	ChangeBoxes(places, ps_r__sgi_rebake_margin, boxes);
	Msg("SGI: r__sgi_rebake_full would take %u boxes (r__sgi_rebake_margin %.1f m):", u32(boxes.size()),
	    ps_r__sgi_rebake_margin);
	for (const Fbox& b : boxes)
		Msg("  %.1f %.1f %.1f %.1f %.1f %.1f", b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
}

void CSgiBake::Save(const sgi::Data& data, u32 kind) const
{
	string_path fn;
	LPCSTR name = sgi::FileName(kind);
	const bool patch = kind == sgi::FILE_OPENINGS && Patched();
	OutputPath(name, patch, fn);
	IWriter* w = FS.w_open(fn);
	if (!w || !w->valid())
	{
		if (w)
			FS.w_close(w);
		Msg("! SGI: cannot write %s; the bake is loaded but not saved", fn);
		return;
	}
	sgi::Save(data, kind, *w);
	FS.w_close(w);
	if (kind == sgi::FILE_TREES)
	{
		Msg("* SGI: wrote %s: %u tree placements, %u solid tree models, %u canopy entries, %u tree shade cells", fn,
		    u32(data.trees.size()), u32(data.tree_models.size()), u32(data.canopy.entries.size()),
		    data.shade.Count());
		return;
	}
	if (kind == sgi::FILE_OPENINGS)
	{
		if (patch)
			Live().OnSessionFile(fn);
		Msg("* SGI: wrote %s: %u portal sides", fn, u32(data.openings.size()));
		return;
	}
	if (kind == sgi::FILE_TRANSFER)
	{
		Msg("* SGI: wrote %s: %u panels, %u nodes, %u links", fn, data.transfer.PanelCount(), data.transfer.nodes,
		    data.transfer.link_count);
		return;
	}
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
	if (!g_pGameLevel)
	{
		CmdNamed(args, sgi::FILE_SCENE);
		return;
	}
	if (!CanStart())
		return;

	float v[6];
	const bool has_args = args && args[0];
	char extra;
	const int n = has_args ? sscanf(args, "%f %f %f %f %f %f %c", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &extra) : 0;
	if (has_args && n != 1 && n != 6)
	{
		Msg("SGI: r__sgi_bake takes no arguments (whole level), a size in metres (a box around the camera) or x0 y0 z0 "
		    "x1 y1 z1 in metres; level names only with no level loaded");
		return;
	}
	m_chain = false;
	if (!has_args)
	{
		sgi::BakeInputs in;
		in.whole_level = true;
		if (GatherInputs(in))
		{
			StartBake(std::move(in));
			m_chain = true;
		}
		return;
	}
	Fbox box;
	if (n == 1)
	{
		// size x size m around the camera, HERE_HALF_HEIGHT above and below it.
		const float HERE_HALF_HEIGHT = 4.f;
		const Fvector& c = Device.vCameraPosition;
		const float h = _abs(v[0]) * .5f;
		box.set(c.x - h, c.y - HERE_HALF_HEIGHT, c.z - h, c.x + h, c.y + HERE_HALF_HEIGHT, c.z + h);
		Msg("SGI: box around the camera: %.2f %.2f %.2f %.2f %.2f %.2f", box.min.x, box.min.y, box.min.z, box.max.x,
		    box.max.y, box.max.z);
	}
	else
		box.set(_min(v[0], v[3]), _min(v[1], v[4]), _min(v[2], v[5]), _max(v[0], v[3]), _max(v[1], v[4]),
		        _max(v[2], v[5]));
	if (box.min.x == box.max.x || box.min.y == box.max.y || box.min.z == box.max.z)
	{
		Msg("SGI: the box is empty");
		return;
	}
	StartBoxes(xr_vector<Fbox>(1, box));
}

bool CSgiBake::StartBoxes(const xr_vector<Fbox>& boxes)
{
	sgi::BakeInputs in;
	in.whole_level = false;
	in.boxes = boxes;
	if (!GatherInputs(in))
		return false;
	const sgi::Data& loaded = Live().Loaded();
	const sgi::Provenance& scene = loaded.Scene();
	if (scene.present)
	{
		if (loaded.spacing != in.spacing)
		{
			Msg("! SGI: the loaded level.sgi has lattice %.3f m, r__sgi_spacing is %.3f; a box bake cannot be merged "
			    "into it. Bake the whole level or restore r__sgi_spacing",
			    loaded.spacing, in.spacing);
			return false;
		}
		const xr_string deviation = sgi::SunPathDeviation(scene.sun_hp, in.sun_hp);
		if (scene.sun_known != in.sun_known || !deviation.empty())
			Msg("* SGI: the box bake takes the loaded level.sgi's sun path (%s)",
			    deviation.empty() ? "sun positions known in one of them only"
			                      : ("this environment's is off at " + deviation).c_str());
		in.sun_known = scene.sun_known;
		std::copy(scene.sun_hp, scene.sun_hp + sgi::SUN_HOURS, in.sun_hp);
		if (!(scene.encoding == sgi::Encoding()))
		{
			Msg("! SGI: the loaded level.sgi has another encoding; a box bake cannot be merged into it. Bake the "
			    "whole level");
			return false;
		}
		if (LPCSTR missing = sgi::ForceBakeParams(scene.params, sgi::FILE_SCENE, in))
		{
			Msg("! SGI: the loaded level.sgi does not record %s; a box bake cannot be merged into it. Bake the whole "
			    "level",
			    missing);
			return false;
		}
		Msg("* SGI: the box bake takes the loaded level.sgi's parameters: %s", sgi::ParamsText(scene.params).c_str());
	}
	m_box_main = ps_r__sgi_bake_box_main != 0;
	if (m_box_main && !CanWriteMain(boxes))
		return false;
	in.frozen = &loaded;
	StartBake(std::move(in));
	return true;
}

void CSgiBake::CmdRebake(LPCSTR args)
{
	if (!g_pGameLevel)
	{
		CmdNamedRebake(args, sgi::FILE_SCENE, 0.f, "r__sgi_rebake");
		return;
	}
	if (args && args[0])
	{
		Msg("SGI: r__sgi_rebake takes level names only with no level loaded");
		return;
	}
	Rebake(0.f);
}

void CSgiBake::CmdRebakeFull(LPCSTR args)
{
	if (!g_pGameLevel)
	{
		CmdNamedRebake(args, sgi::FILE_SCENE, ps_r__sgi_rebake_margin, "r__sgi_rebake_full");
		return;
	}
	if (args && args[0])
	{
		Msg("SGI: r__sgi_rebake_full takes level names only with no level loaded");
		return;
	}
	Rebake(ps_r__sgi_rebake_margin);
}

void CSgiBake::CmdRebakeOpenings(LPCSTR args)
{
	if (g_pGameLevel)
	{
		Msg("SGI: r__sgi_rebake_openings runs with no level loaded; r__sgi_bake_openings bakes the loaded level's");
		return;
	}
	CmdNamedRebake(args, sgi::FILE_OPENINGS, 0.f, "r__sgi_rebake_openings");
}

bool CSgiBake::StartRebake()
{
	LPCSTR level_name = m_named_level.c_str();
	IReader *level, *geom;
	if (!CSgi::OpenLevelFiles(level, geom))
		return false;
	xr_vector<u8> indoor;
	u32 sectors, outdoor;
	const bool read = sgi::IndoorVisuals(level, indoor, sectors, outdoor);
	const xr_vector<ref_shader> shaders = read ? level_shaders(level) : xr_vector<ref_shader>();
	FS.r_close(level);
	FS.r_close(geom);
	if (!read)
		return false;
	m_files = xr_new<CSgi>();
	if (!m_files->LoadFromFiles(indoor, shaders))
	{
		Msg("! SGI: %s: no usable %s", level_name, sgi::FileName(sgi::FILE_SCENE));
		return false;
	}
	if (m_named_kind == sgi::FILE_OPENINGS)
	{
		if (m_files->Patches().empty())
		{
			Msg("* SGI: %s: no patch applies; its opening light stays %s's", level_name,
			    sgi::FileName(sgi::FILE_OPENINGS));
			return false;
		}
		return StartOpenings();
	}
	xr_vector<sgi::ChangePlace> places;
	xr_vector<Fbox> boxes;
	if (!FindChanges(m_named_margin, places, boxes))
		return false;
	if (boxes.empty())
	{
		Msg("* SGI: %s: the level's geometry matches %s and its patches; nothing to re-bake", level_name,
		    sgi::FileName(sgi::FILE_SCENE));
		return false;
	}
	Msg("* SGI: %s: re-baking %u places of changed geometry in %u boxes in one bake (margin %.1f m)", level_name,
	    u32(places.size()), u32(boxes.size()), m_named_margin);
	return StartBoxes(boxes);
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
	Msg("* SGI: re-baking %u places of changed geometry in %u boxes in one bake (margin %.1f m)", u32(places.size()),
	    u32(boxes.size()), margin);
	StartBoxes(boxes);
}

bool CSgiBake::CanStart()
{
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return false;
	}
	if (m_baker && !m_baker->Inputs().probe && m_baker->Inputs().kind == sgi::FILE_OPENINGS)
		Cancel();
	if (m_baker)
	{
		Msg("SGI: a bake or probe is running; r__sgi_status shows its progress");
		return false;
	}
	return CSgi::RendererReady();
}

bool CSgiBake::GatherInputs(sgi::BakeInputs& in) const
{
	in.level = m_named_run ? m_named_level : g_pGameLevel->name();
	in.spacing = ps_r__sgi_spacing;
	in.rays = u32(ps_r__sgi_bake_rays);
	in.bounces = u32(ps_r__sgi_bake_bounces);
	in.albedo = ps_r__sgi_bake_albedo;
	in.filter = u32(ps_r__sgi_bake_filter);
	in.leaf_pass = ps_r__sgi_bake_leaf_pass;
	in.reach = ps_r__sgi_bake_reach;
	in.zone_stops = ps_r__sgi_bake_zone_stops;
	in.portal_grid = ps_r__sgi_bake_portal_grid;
	in.portal_rays = ps_r__sgi_bake_portal_rays;
	in.scene_trees = u32(ps_r__sgi_bake_scene_trees);
	in.indoor_bare = in.scene_trees ? 0 : 1;
	in.seed = u32(ps_r__sgi_bake_seed);
	in.ambient.scale = ps_r__sgi_hemi_scale;
	in.ambient.anchor = ps_r__sgi_anchor;
	in.ambient.gamma = ps_r__sgi_gamma;
	in.ambient.knee = ps_r__sgi_hemi_knee;
	in.ambient.open = ps_r__sgi_ambient_open;
	in.ambient.cut = ps_r__sgi_bounce ? ps_r__sgi_ambient : 0.f;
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
	xr_vector<ref_shader> created;
	if (m_named_run)
		created = level_shaders(in.level_file);
	const xr_vector<sgi::ShaderMap> maps =
		sgi::ShaderMaps(in.level_file, m_named_run ? created : RImplementation.Shaders);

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
	in.shader_terrain.assign(count, -1);
	struct Decoded
	{
		shared_str name;
		u32 width = 0, height = 0;
		bool srgb = false;
		xr_vector<u8> rgba; // empty when unreadable
	};
	xr_vector<Decoded> decoded;
	auto decode = [&](LPCSTR texture)
	{
		for (u32 k = 0; k < decoded.size(); ++k)
			if (0 == xr_strcmp(decoded[k].name.c_str(), texture))
				return k;
		decoded.emplace_back();
		Decoded& d = decoded.back();
		d.name = texture;
		LPCSTR error = "not found";
		string_path fn;
		const bool found = FS.exist(fn, "$level$", texture, ".dds") || FS.exist(fn, "$game_textures$", texture, ".dds");
		if (IReader* file = found ? FS.r_open(fn) : nullptr)
		{
			if (!sgi::TextureRgba8(file, d.width, d.height, d.rgba, d.srgb, error))
				d.rgba.clear();
			FS.r_close(file);
		}
		if (d.rgba.empty())
			Msg("! SGI: terrain texture %s: %s", texture, error);
		return u32(decoded.size() - 1);
	};
	CResourceManager* resources = dxRenderDeviceRender::Instance().Resources;
	// The terrain shader's albedo as deffer_impl_flat.ps draws it, D = 2 * base * (the mask's mix of the four detail
	// textures), linear: (2 * base)^COLOUR_GAMMA times the mix of the details' linear means; -1 when a texture is
	// unreadable (the base texture's mean then stands for the shader).
	auto terrain_albedo = [&](LPCSTR shader, LPCSTR slash, LPCSTR texture, float base_mean) -> int
	{
		string512 blender;
		const size_t len = _min(size_t(slash - shader), sizeof(blender) - 1);
		memcpy(blender, shader, len);
		blender[len] = 0;
		IBlender* b = resources->_FindBlender(blender);
		if (!b || b->getDescription().CLS != B_BmmD)
			return -1;
		const CBlender_BmmD* bm = static_cast<const CBlender_BmmD*>(b);
		LPCSTR detail_name[4] = {bm->oR_Name, bm->oG_Name, bm->oB_Name, bm->oA_Name};
		Fvector detail[4];
		for (u32 k = 0; k < 4; ++k)
		{
			const std::pair<float, Fvector> a = texture_albedo(detail_name[k], false);
			if (a.first < 0.f)
			{
				Msg("! SGI: terrain shader %s: detail texture %s unreadable; the base texture's mean stands for it",
				    shader, detail_name[k]);
				return -1;
			}
			detail[k].mul(a.second, a.first);
		}
		string_path mask_name;
		strconcat(sizeof(mask_name), mask_name, texture, "_mask");
		const u32 base_at = decode(texture);
		const u32 mask_at = decode(mask_name);
		const Decoded& base = decoded[base_at];
		const Decoded& mask = decoded[mask_at];
		if (base.rgba.empty() || mask.rgba.empty())
		{
			Msg("! SGI: terrain shader %s: the base texture's mean stands for its albedo", shader);
			return -1;
		}
		sgi::BakeInputs::TerrainAlbedo t;
		t.width = base.width;
		t.height = base.height;
		t.rgb.resize(size_t(t.width) * t.height);
		const float twice = powf(2.f, sgi::COLOUR_GAMMA);
		double sum = 0.0;
		for (u32 y = 0; y < t.height; ++y)
			for (u32 x = 0; x < t.width; ++x)
			{
				const u8* c = &base.rgba[(size_t(y) * t.width + x) * 4];
				const u32 mx = _min(u32((float(x) + .5f) / float(t.width) * float(mask.width)), mask.width - 1);
				const u32 my = _min(u32((float(y) + .5f) / float(t.height) * float(mask.height)), mask.height - 1);
				const u8* m = &mask.rgba[(size_t(my) * mask.width + mx) * 4];
				const float mag = float(m[0]) + float(m[1]) + float(m[2]) + float(m[3]);
				Fvector mix = {0.f, 0.f, 0.f};
				for (u32 k = 0; k < 4; ++k)
					mix.mad(detail[k], mag > 0.f ? float(m[k]) / mag : .25f);
				Fvector& o = t.rgb[size_t(y) * t.width + x];
				o.set(twice * sgi::TexelLinear(c[0], base.srgb) * mix.x,
				      twice * sgi::TexelLinear(c[1], base.srgb) * mix.y,
				      twice * sgi::TexelLinear(c[2], base.srgb) * mix.z);
				sum += .3f * o.x + .59f * o.y + .11f * o.z;
			}
		Msg("* SGI: terrain shader %s: albedo as drawn from %s (%ux%u), %s and %s, %s, %s, %s: mean %.4f (the base "
		    "texture's alone %.4f)", shader, texture, t.width, t.height, mask_name, detail_name[0], detail_name[1],
		    detail_name[2], detail_name[3], sum / double(t.rgb.size()), base_mean);
		in.terrain.push_back(std::move(t));
		return int(in.terrain.size() - 1);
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
		if (maps[i].base_uv && albedo.first >= 0.f)
			in.shader_terrain[i] = terrain_albedo(name, slash, texture, albedo.first);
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
	sgi::TreeKeys(in.level_file, geometry, in.tree_keys, &in.tree_ranges, &in.tree_places);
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
	const u32 kind = in.kind;
	if (!probe && m_trace)
	{
		in.trace = true;
		in.trace_view = m_trace_view;
		in.trace_point = m_trace_point;
		in.trace_dir = m_trace_dir;
	}
	R_ASSERT(!m_baker);
	// D3D destroys the textures released while gathering on a flush, which an unfocused game never presents.
	HW.pContext->Flush();
	if (!probe && !m_named_run && kind != sgi::FILE_TRANSFER)
		RImplementation.sgi.ShadeOff();
	m_baker = xr_new<sgi::Baker>();
	m_baker->Start(std::move(in));
	Msg("* SGI: %s %s started (%u threads)", level.c_str(),
	    probe ? "probe" : kind == sgi::FILE_TREES ? "tree bake" : kind == sgi::FILE_TRANSFER ? "transfer bake" :
	    kind == sgi::FILE_OPENINGS ? "opening bake" : "bake",
	    threads);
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
				if (UnpackSun(loaded.Scene().encoding, s.sun, s.info, h) > sun_max)
				{
					sun_max = UnpackSun(loaded.Scene().encoding, s.sun, s.info, h);
					sun_max_hour = h;
				}
			Msg("*     %s n %5.2f %5.2f %5.2f, plane %+.3f m (slab %.3f..%.3f), region %c %+.2f..%+.2f %c %+.2f..%+.2f%s "
			    "(probe %+.2f %+.2f%s), open %.2f, sky V %.4f at "
			    "its normal, %.4f at the probe normal, sun bounce now %.4f (most %.4f at %02u:00)%s",
			    match ? "MATCH" : "     ", sn.x, sn.y, sn.z, dist, below, above, "xyz"[ra], step(0), step(4), "xyz"[rb],
			    step(8), step(12), line, rel[ra], rel[rb], in_region ? "" : ", outside", float(s.info & 0xFF) / 255.f,
			    sgi_internal::sh_visibility(sky, sn), sgi_internal::sh_visibility(sky, n),
			    w0 * UnpackSun(loaded.Scene().encoding, s.sun, s.info, h0) +
				    w1 * UnpackSun(loaded.Scene().encoding, s.sun, s.info, h1),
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

void CSgiBake::CmdProbe(LPCSTR args)
{
	Fvector dir;
	if (!sgi::ViewRayArgs(args, dir))
	{
		Msg("SGI: r__sgi_probe takes no arguments (the crosshair) or x y, a screen pixel");
		return;
	}
	if (!CanStart())
		return;
	sgi::BakeInputs in;
	in.whole_level = true;
	in.probe = true;
	in.probe_origin = Device.vCameraPosition;
	in.probe_dir = dir;
	if (!GatherInputs(in))
		return;
	// Debris is found over the baked boxes, as the bakes found it, on the loaded lattice.
	const sgi::Data& loaded = RImplementation.sgi.Loaded();
	if (!loaded.boxes.empty())
	{
		in.spacing = loaded.spacing;
		const float B = float(sgi::BRICK_DIM) * loaded.spacing;
		in.whole_level = false;
		for (const sgi::BrickRange& r : loaded.boxes)
		{
			Fbox b;
			b.set(float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B, float(r.hi.x + 1) * B,
			      float(r.hi.y + 1) * B, float(r.hi.z + 1) * B);
			in.boxes.push_back(b);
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
		const int read = sscanf(args, "%f %f %f %c", &v[0], &v[1], &v[2], &extra);
		if (read == 2)
		{
			m_trace = true;
			m_trace_view = true;
			m_trace_point = Device.vCameraPosition;
			m_trace_dir = sgi::ViewRay(v[0], v[1]);
			Msg("SGI: the following bakes trace the samples at the surface under the screen pixel %.0f %.0f", v[0], v[1]);
			return;
		}
		if (read != 3)
		{
			Msg("SGI: r__sgi_bake_trace takes no arguments (the surface under the crosshair), x y (a screen pixel), x y z in "
			    "metres, or off");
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
	else
		Msg("SGI: no bake running");
	if (m_baker && !m_baker->Inputs().whole_level && m_baker->Inputs().boxes.size() > 1)
		Msg("SGI: %u boxes in this bake", u32(m_baker->Inputs().boxes.size()));
	if (m_named_run && !m_named_queue.empty())
		Msg("SGI: %u more named levels after %s", u32(m_named_queue.size()), m_named_level.c_str());
}
