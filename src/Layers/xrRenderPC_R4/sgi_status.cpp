#include "stdafx.h"
#include "sgi.h"
#include "blender_sgi.h"
#include "sgi_internal.h"

#include "../xrRender/DetailManager.h"
#include "../xrRender/FTreeVisual.h"

#include "../../xrEngine/IGame_Level.h"
#include "../../xrEngine/xr_object.h"

#include <algorithm>

using namespace sgi_internal;

namespace
{
	// Baked value over vanilla's, for surfaces fading to vanilla and fully baked ones (r__sgi_status).
	struct OursOverVanilla
	{
		xr_vector<float> fade, full;

		void Add(u32 share, float ours, float vanilla) { (share == 255 ? full : fade).push_back(ours / vanilla); }

		void Log(u32 h0, u32 h1, float w0, float w1, float sun_weight)
		{
			string256 fade_text, full_text;
			quartiles(fade, fade_text);
			quartiles(full, full_text);
			Msg("    at hours %u/%u (%.2f/%.2f), sun bounce weight %.3f, vanilla > 0: fading to vanilla %s; fully baked %s",
			    h0, h1, w0, w1, sun_weight, fade_text, full_text);
		}

	private:
		static void quartiles(xr_vector<float>& v, string256& out)
		{
			if (v.empty())
			{
				xr_strcpy(out, "none");
				return;
			}
			std::sort(v.begin(), v.end());
			xr_sprintf(out, "%u, ours / vanilla %.2f | %.2f | %.2f (quartiles)", u32(v.size()), v[v.size() / 4],
			           v[v.size() / 2], v[v.size() * 3 / 4]);
		}
	};

	// Baked surfaces whose hemi before the shoulder passes r__sgi_hemi_knee (r__sgi_status).
	struct AboveKnee
	{
		u32 count = 0, above = 0;
		float highest = 0.f;

		void Add(float raw)
		{
			count++;
			above += raw > ps_r__sgi_hemi_knee ? 1 : 0;
			highest = _max(highest, raw);
		}

		void Log() const
		{
			Msg("    hemi before the shoulder above r__sgi_hemi_knee %.2f: %u of %u, highest %.3f", ps_r__sgi_hemi_knee,
			    above, count, highest);
		}
	};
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

void CSgi::LogTree(u64 key, float hemi) const
{
	const xr_vector<sgi::TreeLight>& trees = m_data.trees;
	auto it = std::lower_bound(trees.begin(), trees.end(), key,
	                           [](const sgi::TreeLight& t, u64 k) { return t.key < k; });
	if (it == trees.end() || it->key != key)
	{
		Msg("SGI probe: tree placement %016llx has no light in level.sgi (not baked, or every point inside geometry)", key);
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
	Msg("SGI probe: tree placement %016llx in level.sgi, %u bins, sun at hours %u/%u (%.2f/%.2f), sun bounce weight %.3f; "
	    "%s",
	    key, u32(it->bins.size()), h0, h1, w0, w1, weight, how);
	const sgi::Encoding& enc = m_data.encoding;
	for (const sgi::TreeBin& b : it->bins)
	{
		const float x = float(b.hemi) / 65535.f;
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
		Msg("  at the probe point: hemi byte %.3f -> the line %.3f", hemi, scale * hemi + bias);
}

void CSgi::CmdPick()
{
	if (!g_pGameLevel || m_data.boxes.empty())
	{
		Msg("SGI: no level.sgi loaded");
		return;
	}
	collide::rq_result R;
	if (!g_pGameLevel->ObjectSpace.RayPick(Device.vCameraPosition, Device.vCameraDirection, DYN_RANGE, collide::rqtBoth, R,
	                                       g_pGameLevel->CurrentViewEntity()))
	{
		Msg("SGI: nothing under the crosshair within %.0f m", DYN_RANGE);
		return;
	}
	Fvector q;
	q.mad(Device.vCameraPosition, Device.vCameraDirection, R.range);
	if (!R.O)
	{
		const CDB::TRI& T = g_pGameLevel->ObjectSpace.GetStaticTris()[R.element];
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
		Fvector n;
		n.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
		LogDetail(q);
		SgiRay ray;
		if (!LookupHit(q, n, ray, true))
		{
			Msg("SGI: static at %.2f %.2f %.2f, normal %.2f %.2f %.2f: no baked samples; the points a dynamic object's ray "
			    "takes there:",
			    q.x, q.y, q.z, n.x, n.y, n.z);
			if (!LookupPoints(q, n, ray, true))
			{
				Msg("  none");
				return;
			}
		}
		u32 h0, h1;
		float w0, w1;
		SunHours(h0, h1, w0, w1);
		const float sun = SunBounceWeight() * blend_hours(ray.sun, h0, h1, w0, w1);
		const float V = sh_visibility(ray.sky, ray.n) + sun;
		const float hemi_scale = HemiScale();
		const float encoded = sgi::Encode(V, ps_r__sgi_anchor, ps_r__sgi_gamma);
		const float hemi = Hemi(V);
		Msg("SGI: static at %.2f %.2f %.2f, normal %.2f %.2f %.2f: V %.5f (sun %.5f), encoded %.4f, hemi %.4f (%.4f before "
		    "the shoulder; as a cube face), ambient kept %.3f (as sgi_combine, fully baked)",
		    q.x, q.y, q.z, ray.n.x, ray.n.y, ray.n.z, V, sun, encoded, hemi, hemi_scale * encoded,
		    clampr(AmbientScale() * hemi / _max(hemi_scale, 1e-3f), 0.f, 1.f));
		// As sgi_combine, before r__sgi_colour.
		const float s = V > 0.f ? clampr(sun / V, 0.f, 1.f) : 0.f;
		Fvector tint;
		tint.lerp(ray.sky_colour, ray.sun_colour, s);
		tint = sgi::Chroma(tint);
		Msg("  colour: sky %.2f %.2f %.2f, sun %.2f %.2f %.2f, tint %.2f %.2f %.2f", ray.sky_colour.x, ray.sky_colour.y,
		    ray.sky_colour.z, ray.sun_colour.x, ray.sun_colour.y, ray.sun_colour.z, tint.x, tint.y, tint.z);
		return;
	}
	const CROS_impl* ros = static_cast<const CROS_impl*>(R.O->renderable_ROS());
	if (!ros)
	{
		Msg("SGI: %s has no lighting state", R.O->cName().c_str());
		return;
	}
	Msg("SGI: %s at %.2f m: in a baked box %d, probe in sector %u, valid %d, active %d", R.O->cName().c_str(), R.range,
	    ros->get_sgi_inside(), u32(ros->get_sgi_sector()), ros->get_sgi_valid(), ros->get_sgi_active());
	if (!ros->get_sgi_valid())
		return;
	const float* stored = ros->get_sgi_cube();
	Msg("  stored cube (with the tracked lights) %.4f %.4f %.4f %.4f %.4f %.4f", stored[0], stored[1], stored[2],
	    stored[3], stored[4], stored[5]);
	float cube[CROS_impl::NUM_FACES];
	SgiTint tint;
	Msg("  its rays:");
	DynamicCube(ros->get_sgi_probe(), ros->get_sgi_sector(), ros->get_sgi_rays(), ros->get_sgi_cells(),
	            ros->get_sgi_radius(), ros->get_sgi_openings(), ros->get_sgi_open_traced(), ros->get_sgi_patch_traced(),
	            ros->get_sgi_patch_seen(), ros->get_sgi_refined(), ros->get_sgi_refined_count(), ros->get_sgi_local(),
	            cube, tint, nullptr, nullptr, true, true);
}

void CSgi::CmdPlayer()
{
	CObject* O = g_pGameLevel ? g_pGameLevel->CurrentViewEntity() : nullptr;
	if (!O || m_data.boxes.empty())
	{
		Msg("SGI: no level.sgi loaded or no player");
		return;
	}
	const Fvector eye = Device.vCameraPosition;
	if (!DynamicOn() || !DynamicBaked(O->Sector(), eye))
	{
		Msg("SGI: player's eye at %.3f %.3f %.3f: not in baked light", eye.x, eye.y, eye.z);
		return;
	}
	SgiRay rays[lt_sgi_dirs];
	SgiRay openings[lt_sgi_openings];
	SgiRay local[CROS_impl::NUM_FACES];
	for (SgiRay& face : local)
		face.kind = SgiRay::ESCAPE;
	const u16 sector = SectorAt(eye);
	u64 seen;
	TraceDynamic(eye, sector, rays, openings, seen);
	Msg("SGI: player's eye at %.3f %.3f %.3f in sector %u, all %u rays and %u parts of the openings traced from it now:",
	    eye.x, eye.y, eye.z, u32(sector), u32(lt_sgi_dirs), Openings(sector));
	float cube[CROS_impl::NUM_FACES];
	SgiTint tint;
	// Its due cells refined at once.
	xr_vector<SgiDue> due;
	DynamicCube(eye, sector, rays, nullptr, 0.f, openings, ~u64(0), ~u64(0), seen, nullptr, 0, local, cube, tint, &due);
	xr_vector<SgiRefined> refined(due.size());
	for (size_t k = 0; k < due.size(); ++k)
		RefineCell(eye, sector, rays, due[k], refined[k], lt_sgi_refine_rays);
	if (DynamicCube(eye, sector, rays, nullptr, 0.f, openings, ~u64(0), ~u64(0), seen, refined.data(),
	                u32(refined.size()), local, cube, tint, nullptr, nullptr, true, true))
		Msg("  cube %.4f %.4f %.4f %.4f %.4f %.4f", cube[0], cube[1], cube[2], cube[3], cube[4], cube[5]);
	else
		Msg("  no ray hit baked light");
	const CROS_impl* ros = static_cast<const CROS_impl*>(O->renderable_ROS());
	if (ros && ros->get_sgi_valid())
	{
		const Fvector& probe = ros->get_sgi_probe();
		Msg("  the player's light, of its rays (probe %.3f %.3f %.3f, sector %u):", probe.x, probe.y, probe.z,
		    u32(ros->get_sgi_sector()));
		DynamicCube(probe, ros->get_sgi_sector(), ros->get_sgi_rays(), ros->get_sgi_cells(), ros->get_sgi_radius(),
		            ros->get_sgi_openings(), ros->get_sgi_open_traced(), ros->get_sgi_patch_traced(),
		            ros->get_sgi_patch_seen(), ros->get_sgi_refined(), ros->get_sgi_refined_count(),
		            ros->get_sgi_local(), cube, tint, nullptr, nullptr, true);
		Msg("  cube %.4f %.4f %.4f %.4f %.4f %.4f, active %d", cube[0], cube[1], cube[2], cube[3], cube[4], cube[5],
		    ros->get_sgi_active());
	}
}

void CSgi::CmdStatus()
{
	if (m_data.boxes.empty())
	{
		Msg("SGI: level.sgi: nothing loaded for this level");
		return;
	}
	Msg("SGI: level.sgi: %u bricks, %llu samples, lattice %.3f m, %u rays, %u bounces, fallback albedo %.2f; GPU %s, %.1f MB",
	    u32(m_data.bricks.size()), m_data.SampleCount(), m_data.spacing, m_data.rays, m_data.bounces, m_data.albedo,
	    m_gpu_ready ? "ready" : "not uploaded", double(m_gpu_bytes) / 1048576.0);
	{
		string64 when = "unknown";
		tm t;
		const __time64_t at = __time64_t(m_data.baked_at);
		if (m_data.baked_at && !_localtime64_s(&t, &at))
			strftime(when, sizeof(when), "%Y-%m-%d %H:%M", &t);
		const xr_string sun_off = SunPathDeviation();
		Msg("  baked %s by the build of %s; encoding: sun %.1f stops, colour range %.1f; sun path %s%s", when,
		    m_data.build.size() ? m_data.build.c_str() : "unknown", m_data.encoding.sun_stops,
		    m_data.encoding.colour_range,
		    !m_data.sun_known ? "not recorded" : sun_off.empty() ? "matches environment\\sun_positions.ltx" : "off at ",
		    sun_off.c_str());
	}
	Msg("  hemi scale %.3f; all of L_ambient kept from sky visibility %.3f (%.2f x encoded sky visibility)", HemiScale(),
	    ps_r__sgi_ambient_open, AmbientScale());
	const double rays = double(_max(m_dyn.rays, 1ull));
	Msg("  dynamic objects (r__sgi_dynamic %d, r__sgi_dynamic_outdoor %d): %llu rays since load: on samples %.1f%%, on "
	    "texels / vertices %.1f%%, escaped %.1f%%, outside the baked boxes without light %.1f%%, without light "
	    "%.1f%%, back faces %.1f%%; %llu shadow rays from hits; %llu see-through triangles passed; %llu back faces "
	    "replaced by a coplanar twin facing the ray; %llu cells refined with %llu more rays; sky_up %.4f",
	    ps_r__sgi_dynamic, ps_r__sgi_dynamic_outdoor, m_dyn.rays, 100.0 * m_dyn.kinds[SgiRay::MATCHED] / rays,
	    100.0 * m_dyn.kinds[SgiRay::POINTS] / rays, 100.0 * m_dyn.kinds[SgiRay::ESCAPE] / rays,
	    100.0 * m_dyn.kinds[SgiRay::OUTDOOR] / rays, 100.0 * m_dyn.kinds[SgiRay::UNKNOWN] / rays,
	    100.0 * m_dyn.kinds[SgiRay::BACK] / rays, m_dyn.shadow_rays, m_dyn.see_through, m_dyn.twins,
	    m_dyn.refined_cells, m_dyn.refine_rays, m_sky_up);
	Msg("  cells: %llu samples, %llu of them starting their cell's mean, %llu traced by priority at rest "
	    "(r__sgi_dynamic_rest_rays %.1f)",
	    m_dyn.cell_samples, m_dyn.cell_restarts, m_dyn.cell_ranked, ps_r__sgi_dynamic_rest_rays);
	const u32 frames = _max(Device.dwFrame - m_dyn.frame, 1u);
	auto ms = [&](u64 ticks) { return double(ticks) * 1000.0 / double(CPU::qpc_freq) / frames; };
	Msg("  dynamic objects' CPU time: %.3f ms a frame over the %u frames since the last r__sgi_status: cform rays %.3f, "
	    "light lookups %.3f, shadow rays %.3f, cube %.3f, flush faces %.3f, refining cells %.3f; %llu point lookups "
	    "(%llu searched wide) "
	    "decoding %.0f points each (flush faces included), %llu points out of their sight",
	    ms(m_dyn.ticks_rays + m_dyn.ticks_lookup + m_dyn.ticks_shadow + m_dyn.ticks_cube + m_dyn.ticks_local +
	       m_dyn.ticks_refine),
	    frames, ms(m_dyn.ticks_rays), ms(m_dyn.ticks_lookup), ms(m_dyn.ticks_shadow), ms(m_dyn.ticks_cube),
	    ms(m_dyn.ticks_local), ms(m_dyn.ticks_refine),
	    m_dyn.point_lookups, m_dyn.point_wide, double(m_dyn.points_visited) / double(_max(m_dyn.point_lookups, 1ull)),
	    m_dyn.points_hidden);
	m_dyn.ticks_rays = m_dyn.ticks_lookup = m_dyn.ticks_shadow = m_dyn.ticks_cube = m_dyn.ticks_local =
	    m_dyn.ticks_refine = 0;
	m_dyn.point_lookups = m_dyn.point_wide = m_dyn.points_visited = m_dyn.points_hidden = 0;
	m_dyn.frame = Device.dwFrame;
	const u32 collapsed_points =
		m_point_collapsed_first.empty() ? 0 : m_point_collapsed_first.back() - m_point_collapsed_first.front();
	Msg("  point index (hits on texels and vertices): %u points (%u vertices, %u of collapsed chart meshes) in %u cells "
	    "of %.1f m, %.1f MB, built in %.0f ms",
	    u32(m_point_refs.size()), u32(m_point_vertices.size()), collapsed_points, u32(m_point_cells.size()), POINT_CELL,
	    double(m_point_refs.size() * 4 + m_point_cells.size() * 40 + m_point_vertices.size() * sizeof(PointVertex)) /
	    1048576.0,
	    m_point_build_ms);
	Msg("  object table: %u of %u entries last frame (most %u since load), %u objects drawn unmarked for want of an "
	    "entry (most %u in a frame)",
	    m_objects_uploaded, u32(SGI_OBJECTS), m_objects_peak, m_objects_refused, m_objects_refused_peak);
	u32 indoor_ranges = 0, indoor_patches = 0;
	for (const sgi::VertexRange& v : m_data.vertices)
		indoor_ranges += v.outdoor ? 0 : 1;
	for (const VertexPatch& p : m_vertex_patches)
		indoor_patches += p.outdoor ? 0 : 1;
	Msg("  vertex-lit indoor visuals (r__sgi_vertex %d): %u in level.sgi, %u lit per vertex, %s", ps_r__sgi_vertex,
	    indoor_ranges, indoor_patches, m_vertex_on ? "baked light written" : "vanilla");
	Msg("  vertex-lit outdoor visuals (r__sgi_outdoor %d): %u in level.sgi, %u lit per vertex, %s",
	    ps_r__sgi_outdoor, u32(m_data.vertices.size()) - indoor_ranges, u32(m_vertex_patches.size()) - indoor_patches,
	    m_vertex_outdoor_on ? "baked light written" : "vanilla");
	{
		// Top of the hemi (vertex hemi byte 255) baked against vanilla's, over the placements fitted so far.
		xr_vector<float> ratios;
		for (const TreePatch& p : m_tree_patches)
		{
			const FTreeVisual* v = static_cast<const FTreeVisual*>(p.visual);
			const float vanilla = v->VanillaHemiTop();
			if (p.visual->sgi_tree && vanilla > 1e-3f)
				ratios.push_back((p.visual->sgi_tree_scale + p.visual->sgi_tree_bias) / vanilla);
		}
		std::sort(ratios.begin(), ratios.end());
		auto q = [&](float f) { return ratios.empty() ? 0.f : ratios[size_t(f * float(ratios.size() - 1))]; };
		Msg("  trees (r__sgi_trees %d): %u placements in level.sgi, %u loaded, %s; hemi top baked / vanilla p10 %.2f, "
		    "p50 %.2f, p90 %.2f",
		    ps_r__sgi_trees, u32(m_data.trees.size()), u32(m_tree_patches.size()),
		    m_tree_on ? "baked hemi scale and bias" : "vanilla", q(.1f), q(.5f), q(.9f));
		u64 model_vertices = 0;
		for (const TreeModelRange& r : m_tree_models)
			model_vertices += r.count;
		Msg("  tree model bytes: %u solid models in level.sgi, %u vertex ranges (%llu vertices) %s, %u models kept vanilla, "
		    "%u placements drawn vanilla for it",
		    u32(m_data.tree_models.size()), u32(m_tree_models.size()), model_vertices,
		    m_tree_models_written ? "written" : "vanilla", m_tree_models_kept, m_tree_off_bytes);
	}
	{
		// The detail cache's items by their light, and the baked ones' hemi against their slot's vanilla hemi.
		using SlotItem = CDetailManager::SlotItem;
		u32 baked = 0, vanilla = 0, waiting = 0, cells = 0;
		xr_vector<float> ratios;
		CDetailManager* details = RImplementation.Details;
		if (m_details_on && details && details->cache_pool == m_details_pool)
			for (u32 i = 0, count = u32(m_details.size()); i < count; ++i)
			{
				CDetailManager::Slot& S = details->cache_pool[i];
				if (S.empty || S.type != CDetailManager::stReady)
					continue;
				DetailSlot& DS = details->QueryDB(S.sx, S.sz);
				const float v = DS.r_qclr(DS.c_hemi, 15);
				for (CDetailManager::SlotPart& part : S.G)
					for (const SlotItem* item : part.items)
					{
						if (item->sgi == SlotItem::SGI_UNPACKED)
							++waiting;
						else if (item->sgi == SlotItem::SGI_VANILLA)
							++vanilla;
						else
						{
							++baked;
							if (v > 1e-3f)
								ratios.push_back(item->c_hemi / v);
						}
					}
			}
		for (const DetailCell& c : m_detail_cells)
			cells += c.refs ? 1 : 0;
		std::sort(ratios.begin(), ratios.end());
		auto q = [&](float f) { return ratios.empty() ? 0.f : ratios[size_t(f * float(ratios.size() - 1))]; };
		Msg("  detail objects (r__sgi_details %d): %s; cached items: %u lit from the bake, %u keep vanilla (no baked "
		    "light under them), %u waiting; %u cells of %.1f m; hemi baked / vanilla p10 %.2f, p50 %.2f, p90 %.2f",
		    ps_r__sgi_details, m_details_on ? "baked hemi of the ground" : "vanilla", baked, vanilla, waiting, cells,
		    DETAIL_CELL, q(.1f), q(.5f), q(.9f));
	}
	if (m_vertex_outdoor_on)
	{
		// As the texels' line below: baked value over vanilla's now, for vertices fading to vanilla and fully baked ones.
		const float sun_weight = SunBounceWeight();
		u32 h0, h1;
		float w0, w1;
		SunHours(h0, h1, w0, w1);
		OursOverVanilla ratios;
		AboveKnee knee;
		for (const VertexPatch& p : m_vertex_patches)
		{
			if (!p.outdoor)
				continue;
			const xr_vector<sgi::VertexLight>& lights = m_data.vertices[p.range].lights;
			for (u32 i = 0; i < lights.size(); ++i)
			{
				const sgi::VertexLight& l = lights[i];
				const u32 share = l.info & 0xFF;
				if (!share)
					continue;
				const float bounce = w0 * sgi::UnpackSun(m_data.encoding, l.sun, l.info, h0) +
					w1 * sgi::UnpackSun(m_data.encoding, l.sun, l.info, h1);
				const float V = l.sky + sun_weight * bounce;
				knee.Add(HemiRaw(V));
				if (p.vanilla[i])
					ratios.Add(share, Hemi(V) * 255.f, float(p.vanilla[i]));
			}
		}
		ratios.Log(h0, h1, w0, w1, sun_weight);
		knee.Log();
	}
	Msg("  outdoor lightmaps (r__sgi_outdoor %d): %u in level.sgi with %llu texels, %u lit per texel, %s; %u outdoor "
	    "meshes drawn with them take the ambient rule in %u of %u baked boxes",
	    ps_r__sgi_outdoor, u32(m_data.texels.size()), m_data.TexelCount(), u32(m_texel_patches.size()),
	    m_texel_on ? "copies bound" : "vanilla", u32(m_texel_visuals.size()),
	    m_texel_on ? _min(u32(m_data.boxes.size()), u32(SGI_BOXES)) : 0u, u32(m_data.boxes.size()));
	if (m_texel_on)
	{
		// Baked value over vanilla's at the current sweep's hour, for texels fading to vanilla (openness 0.4-0.5) and
		// fully baked ones.
		OursOverVanilla ratios;
		AboveKnee knee;
		for (const TexelPatch& p : m_texel_patches)
		{
			const xr_vector<sgi::TexelLight>& texels = m_data.texels[p.map].texels;
			for (u32 i = 0; i < texels.size(); ++i)
			{
				const sgi::TexelLight& l = texels[i];
				const float bounce = m_surface_w0 * sgi::UnpackSun(m_data.encoding, l.sun, l.info, m_surface_h0) +
					m_surface_w1 * sgi::UnpackSun(m_data.encoding, l.sun, l.info, m_surface_h1);
				const float V = sgi::HalfToFloat(u16(l.info)) + m_surface_sun_weight * bounce;
				const float raw = m_surface_hemi_scale * sgi::Encode(V, ps_r__sgi_anchor, ps_r__sgi_gamma);
				const u32 share = (l.info >> 16) & 0xFF;
				if (share)
					knee.Add(raw);
				if (!p.vanilla[i])
					continue;
				ratios.Add(share, sgi::Shoulder(raw, ps_r__sgi_hemi_knee) * 255.f, float(p.vanilla[i]));
			}
		}
		ratios.Log(m_surface_h0, m_surface_h1, m_surface_w0, m_surface_w1, m_surface_sun_weight);
		knee.Log();
	}
	u32 collapsed_tris = 0;
	for (const CollapsedDraw& d : m_collapsed_draws)
		collapsed_tris += d.tris;
	Msg("  collapsed lightmap charts (r__sgi_collapsed %d): %u meshes in level.sgi with %llu vertices, %u draws of %u "
	    "triangles, %s",
	    ps_r__sgi_collapsed, u32(m_data.collapsed.size()), m_data.CollapsedVertexCount(), u32(m_collapsed_draws.size()),
	    collapsed_tris, m_vertex_outdoor_on && ps_r__sgi_collapsed ? "marked" : "off");
	if (m_data.colour.cell > 0.f)
		Msg("  outdoor colour grid (r__sgi_colour %.2f): %u blocks, %u entries, cell %.1f m; %s, %.1f MB", ps_r__sgi_colour,
		    u32(m_data.colour.blocks.size()), u32(m_data.colour.entries.size()), m_data.colour.cell,
		    m_colour_dims.x > 0 ? "uploaded" : "not uploaded", double(m_colour_bytes) / 1048576.0);
	else
		Msg("  outdoor colour grid: none in level.sgi; outdoor surfaces keep the sky's colour");
	Msg("  albedo of dynamic objects' hits: %s; canopy grid: %u cells of %.1f m (sky through tree crowns for dynamic "
	    "objects)",
	    m_data.colour.albedo.empty() ? "none in level.sgi, the fallback for every hit" : "from the colour grid",
	    u32(m_data.canopy.entries.size()), m_data.canopy.cell);
	const float B = float(sgi::BRICK_DIM) * m_data.spacing;
	for (const sgi::BrickRange& r : m_data.boxes)
		Msg("  baked box %.1f %.1f %.1f .. %.1f %.1f %.1f", float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B,
		    float(r.hi.x + 1) * B, float(r.hi.y + 1) * B, float(r.hi.z + 1) * B);
}
