#include "stdafx.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../xrRender/FTreeVisual.h"

#include <algorithm>

using namespace sgi_internal;

sgi::Data CSgi::Detach()
{
	if (!m_files_only)
	{
		SetShade(false);
		ReleaseGpu();
	}
	sgi::Data data = std::move(m_data);
	m_data.Clear();
	return data;
}

void CSgi::Attach(sgi::Data&& data)
{
	m_data = std::move(data);
	m_shade_on = false;
	if (m_files_only)
		return;
	SetShade(ps_r__sgi_trees != 0);
	Upload();
	MapOpeningLight();
}

void CSgi::ShadeOff()
{
	if (!m_shade_on)
		return;
	SetShade(false);
	if (!m_files_only)
		Upload();
}

void CSgi::SetOpenings(xr_vector<sgi::OpeningLight>&& openings, const sgi::Provenance& part)
{
	m_data.openings = std::move(openings);
	m_data.part[sgi::FILE_OPENINGS] = part;
	if (!m_files_only)
		MapOpeningLight();
}

bool CSgi::LoadFromFiles(const xr_vector<u8>& indoor, const xr_vector<ref_shader>& shaders)
{
	m_files_only = true;
	m_file_indoor = indoor;
	m_file_shaders = &shaders;
	m_level_cells.clear();
	m_level_cells_read = false;
	const bool loaded = LoadData();
	m_file_shaders = nullptr;
	return loaded;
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

void CSgi::OnSessionFile(LPCSTR path)
{
	if (std::find(m_session_files.begin(), m_session_files.end(), path) == m_session_files.end())
		m_session_files.push_back(path);
}

void CSgi::OnPatchSaved(const xr_string& file, const xr_vector<sgi::BrickRange>& boxes)
{
	for (Patch& p : m_patches)
		if (p.file == file)
		{
			p.boxes = boxes;
			return;
		}
	m_patches.push_back({file, boxes});
}

xr_string CSgi::GeometryTag()
{
	if (!m_level_cells_read)
		ReadLevelCells();
	u64 h = 14695981039346656037ull;
	auto mix = [&](u64 v)
	{
		for (u32 k = 0; k < 8; ++k)
			h = (h ^ ((v >> (k * 8)) & 0xFF)) * 1099511628211ull;
	};
	for (const sgi::GeomCell& c : m_level_cells)
	{
		mix((u64(u32(c.coord.x)) << 32) | u32(c.coord.y));
		mix(u64(u32(c.coord.z)));
		mix(c.hash);
	}
	string16 tag;
	xr_sprintf(tag, "%08x", u32(h ^ (h >> 32)));
	return tag;
}

void CSgi::LogTexels(const shared_str& map, u32 x, u32 y) const
{
	const TexelPatch* patch = nullptr;
	for (const TexelPatch& p : m_texel_patches)
		if (m_data.texels[p.map].name == map)
			patch = &p;
	if (!patch)
	{
		Msg("SGI probe: lightmap %s has no baked texels loaded", map.c_str());
		return;
	}
	const sgi::TexelMap& tm = m_data.texels[patch->map];
	// The copy's top mip read back.
	xr_vector<u8> top(size_t(tm.width) * tm.height, 0);
	{
		D3D11_TEXTURE2D_DESC desc;
		patch->patched->GetDesc(&desc);
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Usage = D3D11_USAGE_STAGING;
		desc.BindFlags = 0;
		desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
		desc.MiscFlags = 0;
		ID3DTexture2D* staging = nullptr;
		D3D11_MAPPED_SUBRESOURCE mapped;
		if (SUCCEEDED(HW.pDevice->CreateTexture2D(&desc, nullptr, &staging)))
		{
			HW.pContext->CopySubresourceRegion(staging, 0, 0, 0, 0, patch->patched, 0, nullptr);
			if (SUCCEEDED(HW.pContext->Map(staging, 0, D3D11_MAP_READ, 0, &mapped)))
			{
				for (u32 row = 0; row < tm.height; ++row)
				{
					const u8* src = (const u8*)mapped.pData + size_t(row) * mapped.RowPitch;
					for (u32 col = 0; col < tm.width; ++col)
						top[size_t(row) * tm.width + col] = patch->a8 ? src[col] : src[size_t(col) * 4 + patch->alpha_byte];
				}
				HW.pContext->Unmap(staging, 0);
			}
		}
		_RELEASE(staging);
	}
	const int R = 2;
	Msg("SGI probe: lightmap %s as bound (r__sgi_outdoor %d, r__sgi_gutter %d, %s), around texel %u %u, rows top "
	    "first: hemi x 255 written (read back from the copy); baked texels * with vanilla's in brackets and the baked "
	    "share, gutter texels g with vanilla's in brackets",
	    map.c_str(), ps_r__sgi_outdoor, ps_r__sgi_gutter,
	    m_texel_on ? (patch->a8 ? "A8 copy" : "32-bit copy") : "original", x, y);
	for (int j = -R; j <= R; ++j)
	{
		string512 line;
		line[0] = 0;
		for (int i = -R; i <= R; ++i)
		{
			const int tx = int(x) + i, ty = int(y) + j;
			string32 cell;
			if (tx < 0 || ty < 0 || tx >= int(tm.width) || ty >= int(tm.height))
				xr_strcpy(cell, "       -        ");
			else
			{
				const u32 t = u32(ty) * tm.width + u32(tx);
				const u32 written = top[t];
				auto it = std::lower_bound(tm.texels.begin(), tm.texels.end(), t,
				                           [](const sgi::TexelLight& l, u32 v) { return l.texel < v; });
				if (it != tm.texels.end() && it->texel == t)
				{
					const size_t k = size_t(it - tm.texels.begin());
					xr_sprintf(cell, "  *%3u(%3u) %.2f", written, u32(patch->vanilla[k]), float((it->info >> 16) & 0xFF) / 255.f);
				}
				else
				{
					auto g = std::lower_bound(patch->gutter.begin(), patch->gutter.end(), t,
					                          [](u32 e, u32 v) { return (e & 0xFFFFFFu) < v; });
					if (g != patch->gutter.end() && (*g & 0xFFFFFFu) == t)
						xr_sprintf(cell, "  g%3u(%3u)     ", written, *g >> 24);
					else
						xr_sprintf(cell, "   %3u          ", written);
				}
			}
			xr_strcat(line, cell);
		}
		Msg("  %s", line);
	}
}

void CSgi::LogTree(u32 visual, float hemi) const
{
	const xr_vector<sgi::TreeLight>& trees = m_data.trees;
	auto it = std::find_if(trees.begin(), trees.end(), [&](const sgi::TreeLight& t) { return t.visual == visual; });
	if (it == trees.end())
	{
		Msg("SGI probe: tree visual %u has no light from level_trees.sgi (not baked, every point inside geometry, or "
		    "no baked placement within reach)",
		    visual);
		return;
	}
	const u32 index = u32(it - trees.begin());
	const TreePatch* patch = nullptr;
	for (const TreePatch& p : m_tree_patches)
		if (p.tree == index)
			patch = &p;
	u32 h0, h1;
	float w0, w1;
	SunHours(h0, h1, w0, w1);
	const float weight = SunBounceWeight();
	const bool drawn = patch && patch->visual->sgi_tree;
	const float scale = drawn ? patch->visual->sgi_tree_scale : 0.f, bias = drawn ? patch->visual->sgi_tree_bias : 0.f;
	string128 how;
	if (drawn)
		xr_sprintf(how, "drawn with scale %.3f, bias %.3f", scale, bias);
	else
		xr_strcpy(how, patch ? "drawn vanilla" : "its visual is not loaded as a tree");
	Msg("SGI probe: tree visual %u lit from placement %016llx of level_trees.sgi, %u bins, sun at hours %u/%u "
	    "(%.2f/%.2f), sun bounce weight %.3f; %s",
	    visual, it->key, u32(it->bins.size()), h0, h1, w0, w1, weight, how);
	const sgi::Encoding& enc = m_data.part[sgi::FILE_TREES].encoding;
	// A placement on its model's sky visibility: its bins and the probe point hold that, drawn Encode'd.
	const bool model = patch && patch->model;
	auto byte_of = [&](float x) { return model ? sgi::Encode(x, m_tree_anchor, m_tree_gamma) : x; };
	for (const sgi::TreeBin& b : it->bins)
	{
		const float x = byte_of(float(b.hemi) / 65535.f);
		const float sky = sgi::HalfToFloat(b.sky);
		const float sun = w0 * sgi::UnpackSun(enc, b.sun, b.info, h0) + w1 * sgi::UnpackSun(enc, b.sun, b.info, h1);
		const float h = Hemi(sky + weight * sun);
		if (drawn)
			Msg("  hemi byte %.3f, %3u points: sky %.4f, sun %.4f -> hemi %.3f; the line %.3f (%+.3f)", x, b.info & 0xFF,
			    sky, sun, h, scale * x + bias, scale * x + bias - h);
		else
			Msg("  hemi byte %.3f, %3u points: sky %.4f, sun %.4f -> hemi %.3f", x, b.info & 0xFF, sky, sun, h);
	}
	if (drawn)
		Msg("  at the probe point: hemi byte %.3f -> the line %.3f", byte_of(hemi), scale * byte_of(hemi) + bias);
}
