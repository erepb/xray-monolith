#include "stdafx.h"
#include "sgi.h"
#include "blender_sgi.h"
#include "sgi_internal.h"
#include "sgi_bake_format.h"
#include "sgi_bake.h"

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

Fvector sgi::ViewRay(float x, float y)
{
	const float nx = 2.f * (x + .5f) / float(Device.dwWidth) - 1.f, ny = 1.f - 2.f * (y + .5f) / float(Device.dwHeight);
	Fvector dir = Device.vCameraDirection;
	dir.mad(Device.vCameraRight, nx / Device.mProject._11);
	dir.mad(Device.vCameraTop, ny / Device.mProject._22);
	return dir.normalize();
}

bool sgi::ViewRayArgs(LPCSTR args, Fvector& dir)
{
	dir = Device.vCameraDirection;
	if (!args || !args[0])
		return true;
	float x, y;
	char extra;
	if (sscanf(args, "%f %f %c", &x, &y, &extra) != 2)
		return false;
	dir = ViewRay(x, y);
	return true;
}

void CSgi::CmdPick(LPCSTR args)
{
	if (!g_pGameLevel || m_data.boxes.empty())
	{
		Msg("SGI: no level.sgi loaded");
		return;
	}
	Fvector dir;
	if (!sgi::ViewRayArgs(args, dir))
	{
		Msg("SGI: r__sgi_pick takes no arguments (the crosshair) or x y, a screen pixel");
		return;
	}
	collide::rq_result R;
	if (!g_pGameLevel->ObjectSpace.RayPick(Device.vCameraPosition, dir, DYN_RANGE, collide::rqtBoth, R,
	                                       g_pGameLevel->CurrentViewEntity()))
	{
		Msg("SGI: nothing along the view ray within %.0f m", DYN_RANGE);
		return;
	}
	Fvector q;
	q.mad(Device.vCameraPosition, dir, R.range);
	if (!R.O)
	{
		const CDB::TRI& T = g_pGameLevel->ObjectSpace.GetStaticTris()[R.element];
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
		Fvector n;
		n.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
		SgiRay ray;
		const bool samples = LookupHit(q, n, ray);
		if (!samples && !LookupPoints(q, n, ray))
		{
			Msg("SGI: static at %.2f %.2f %.2f, normal %.2f %.2f %.2f: no baked samples and no baked points", q.x, q.y,
			    q.z, n.x, n.y, n.z);
			return;
		}
		u32 h0, h1;
		float w0, w1;
		SunHours(h0, h1, w0, w1);
		const float sun = SunBounceWeight() * blend_hours(ray.sun, h0, h1, w0, w1);
		const float V = sh_visibility(ray.sky, ray.n) + sun;
		const float hemi_scale = HemiScale();
		const float encoded = sgi::Encode(V, ps_r__sgi_anchor, ps_r__sgi_gamma);
		const float hemi = Hemi(V);
		Msg("SGI: static at %.2f %.2f %.2f, normal %.2f %.2f %.2f, from %s: V %.5f (sun %.5f), encoded %.4f, hemi %.4f "
		    "(%.4f before the shoulder; as a cube face), ambient kept %.3f (as sgi_combine, fully baked)",
		    q.x, q.y, q.z, ray.n.x, ray.n.y, ray.n.z, samples ? "samples" : "baked points", V, sun, encoded, hemi,
		    hemi_scale * encoded,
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
	if (DynamicCube(ros->get_sgi_probe(), ros->get_sgi_sector(), ros->get_sgi_rays(), ros->get_sgi_cells(),
	                ros->get_sgi_radius(), ros->get_sgi_openings(), ros->get_sgi_open_traced(),
	                ros->get_sgi_patch_traced(), ros->get_sgi_patch_seen(), ros->get_sgi_refined(),
	                ros->get_sgi_refined_count(), ros->get_sgi_local(), cube, tint))
		Msg("  the cube of its rays now %.4f %.4f %.4f %.4f %.4f %.4f", cube[0], cube[1], cube[2], cube[3], cube[4],
		    cube[5]);
}

void CSgi::TraceDynamic(const Fvector& from, u16 sector, SgiRay* rays, SgiRay* openings, u64& patch_seen) const
{
	patch_seen = 0;
	if (const SunPatch* patches = Patches(sector))
		for (u32 j = 0; j < Openings(sector); ++j)
			if (patches[j].valid && PatchSeen(from, patches[j]))
				patch_seen |= u64(1) << j;
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		const Fvector& dir = DynamicDir(i);
		TraceRay(from, dir, rays[i]);
		rays[i].opening = OpeningPortal(sector, from, dir, rays[i]);
	}
	for (u32 j = 0; j < Openings(sector); ++j)
	{
		Fvector dir;
		float weight;
		u32 portal;
		OpeningPart(sector, j, from, dir, weight, portal);
		TraceRay(from, dir, openings[j]);
	}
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
	                u32(refined.size()), local, cube, tint))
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
		            ros->get_sgi_local(), cube, tint);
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
	Msg("SGI: level.sgi: %u bricks, %llu samples, lattice %.3f m; GPU %s, %.1f MB", u32(m_data.bricks.size()),
	    m_data.SampleCount(), m_data.spacing, m_gpu_ready ? "ready" : "not uploaded", double(m_gpu_bytes) / 1048576.0);
	auto when = [](u64 time, string64& out)
	{
		xr_strcpy(out, "unknown");
		tm t;
		const __time64_t at = __time64_t(time);
		if (time && !_localtime64_s(&t, &at))
			strftime(out, sizeof(out), "%Y-%m-%d %H:%M", &t);
	};
	for (u32 kind = 0; kind < sgi::FILE_KINDS; ++kind)
	{
		const sgi::Provenance& p = m_data.part[kind];
		if (!p.present)
		{
			Msg("  %s: not loaded", sgi::FileName(kind));
			continue;
		}
		string64 baked, scene;
		when(p.baked_at, baked);
		when(p.scene_baked_at, scene);
		const xr_string sun_off = SunPathDeviation(kind);
		const bool other = kind != sgi::FILE_SCENE;
		xr_string on;
		if (other)
		{
			on = xr_string(" on the scene of ") + scene;
			if (p.scene_baked_at != m_data.Scene().baked_at)
				on += " (not the loaded one)";
		}
		if (kind == sgi::FILE_OPENINGS)
		{
			const sgi::Provenance& trees = m_data.part[sgi::FILE_TREES];
			string64 of;
			when(p.trees_baked_at, of);
			on += p.trees_baked_at ? xr_string(" and the trees of ") + of : xr_string(" without trees");
			if (p.trees_baked_at != (trees.present ? trees.baked_at : 0))
				on += " (not the loaded ones)";
		}
		Msg("  %s: baked %s by the build of %s%s; encoding: sun %.1f stops, colour range %.1f; sun path %s%s",
		    sgi::FileName(kind), baked, p.build.size() ? p.build.c_str() : "unknown", on.c_str(),
		    p.encoding.sun_stops, p.encoding.colour_range,
		    !p.sun_known ? "not recorded" : sun_off.empty() ? "matches environment\\sun_positions.ltx" : "off at ",
		    sun_off.c_str());
		Msg("    %s", p.params.list.empty() ? "no bake parameters recorded" : sgi::ParamsText(p.params).c_str());
	}
	Msg("  hemi scale %.3f; all of L_ambient kept from sky visibility %.3f (%.2f x encoded sky visibility)", HemiScale(),
	    ps_r__sgi_ambient_open, AmbientScale());
	Msg("  dynamic objects (r__sgi_dynamic %d, r__sgi_dynamic_outdoor %d): sky_up %.4f", ps_r__sgi_dynamic,
	    ps_r__sgi_dynamic_outdoor, m_sky_up);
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
		Msg("  trees (r__sgi_trees %d): %u placements in level_trees.sgi, %u loaded, %s; hemi top baked / vanilla p10 %.2f, "
		    "p50 %.2f, p90 %.2f",
		    ps_r__sgi_trees, u32(m_data.trees.size()), u32(m_tree_patches.size()),
		    m_tree_on ? "baked hemi scale and bias" : "vanilla", q(.1f), q(.5f), q(.9f));
		u64 model_vertices = 0;
		for (const TreeModelRange& r : m_tree_models)
			model_vertices += r.count;
		Msg("  tree model bytes: %u solid models in level_trees.sgi, %u vertex ranges (%llu vertices) %s, %u models kept vanilla, "
		    "%u placements drawn vanilla for it",
		    u32(m_data.tree_models.size()), u32(m_tree_models.size()), model_vertices,
		    m_tree_models_written ? "written" : "vanilla", m_tree_models_kept, m_tree_off_bytes);
		Msg("  tree shade: %u grid entries of %.1f m cells in level_trees.sgi on %u texels, %u outdoor vertices, %u "
		    "collapsed chart vertices, %u lattice zone samples; %u indoor grid entries on %u indoor lattice samples and "
		    "vertices%s",
		    m_data.shade.Count(), m_data.shade.cell, m_shade_texels, m_shade_vertices, m_shade_collapsed,
		    m_shade_samples, m_data.shade_indoor.Count(), m_shade_indoor,
		    m_shade_on ? "" : ps_r__sgi_trees ? "; off while a bake runs" : "; off (r__sgi_trees 0)");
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
								ratios.push_back(_abs(item->c_hemi) / v);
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
				const float bounce = w0 * sgi::UnpackSun(m_data.Scene().encoding, l.sun, l.info, h0) +
					w1 * sgi::UnpackSun(m_data.Scene().encoding, l.sun, l.info, h1);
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
				const sgi::Encoding& enc = m_data.Scene().encoding;
				const float bounce = m_surface_w0 * sgi::UnpackSun(enc, l.sun, l.info, m_surface_h0) +
					m_surface_w1 * sgi::UnpackSun(enc, l.sun, l.info, m_surface_h1);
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
	    ps_r__sgi_collapsed, u32(m_data.collapsed.size()), sgi::CollapsedVertexCount(m_data), u32(m_collapsed_draws.size()),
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
