#include "stdafx.h"
#include "sgi_bake_internal.h"

namespace sgi
{
	namespace
	{
		const float SUN_CELL = .1f; // spacing of the sun measurement's points on surfaces and portal openings
	}

	bool Baker::MeasureSun()
	{
		if (!m_inputs.sun_known)
		{
			Msg("! SGI: no sun position table; direct sun not measured");
			return !Cancelled();
		}
		CTimerBase timer;
		timer.Start();
		if (!m_portal_model)
			BuildPortalModel();
		if (m_windows.size() != m_portals.size())
			BuildWindows();
		Fvector to_sun[SUN_HOURS];
		for (u32 h = 0; h < SUN_HOURS; ++h)
			to_sun[h] = SunAt(float(h));

		// Rows: the exterior portals in m_portals order, then sun that came in through none of them.
		const u32 rows = u32(m_portals.size()) + 1;
		u32 max_index = 0;
		for (const Portal& P : m_portals)
			max_index = _max(max_index, P.index);
		xr_vector<u32> row_of(size_t(max_index) + 1, u32(-1));
		for (u32 i = 0; i < m_portals.size(); ++i)
			row_of[m_portals[i].index] = i;
		const size_t cells = size_t(rows) * SUN_HOURS;

		xr_vector<u32> tris;
		const u32 count = u32(m_normal.size());
		for (u32 t = 0; t < count; ++t)
			if (!m_debris[t] && !m_no_samples[t] && m_indoor[t] && TouchesBoxes(TriBox(t)))
				tris.push_back(t);

		// Per thread, by row and hour: sun flux landing on the surfaces (m2 of full sun) and the sunlit area (m2).
		const u32 threads = Threads();
		xr_vector<xr_vector<double>> landed(threads), lit(threads);
		for (u32 i = 0; i < threads; ++i)
		{
			landed[i].assign(cells, 0.0);
			lit[i].assign(cells, 0.0);
		}
		xr_vector<ThreadStats> thread_stats(threads);
		SetStage("sun", tris.size());
		xr_vector<CDB::COLLIDER> colliders(Threads());
		ParallelFor(u32(tris.size()), [&](u32 j, u32 thread)
		{
			ThreadStats& ts = thread_stats[thread];
			const u32 t = tris[j];
			const Fvector& n = m_normal[t];
			float cosines[SUN_HOURS];
			bool facing = false;
			for (u32 h = 0; h < SUN_HOURS; ++h)
			{
				const Fvector& s = to_sun[h];
				cosines[h] = s.y > 0.f ? n.dotproduct(s) : 0.f;
				facing |= cosines[h] > 0.f;
			}
			if (!facing)
			{
				m_progress_done++;
				return;
			}
			const Fvector& a = m_verts[m_index[t * 3]];
			const Fvector& b = m_verts[m_index[t * 3 + 1]];
			const Fvector& c = m_verts[m_index[t * 3 + 2]];
			Fvector e1, e2, cr;
			e1.sub(b, a);
			e2.sub(c, a);
			cr.crossproduct(e1, e2);
			const float area = .5f * cr.magnitude();
			const u32 points = _max(1u, u32(area / (SUN_CELL * SUN_CELL) + .5f));
			const double w = double(area) / double(points);
			for (u32 i = 0; i < points; ++i)
			{
				// Stratified over the triangle: r1 in even steps, r2 by the golden ratio.
				const float r1 = (float(i) + .5f) / float(points);
				float r2 = .5f + float(i) * .618034f;
				r2 -= floorf(r2);
				const float sa = _sqrt(r1);
				const float u = sa * (1.f - r2), v = sa * r2;
				if (m_class[t] == SHADER_AREF && !Opaque(t, u, v))
					continue;
				Fvector x;
				x.set(a).mul(1.f - u - v);
				x.mad(b, u);
				x.mad(c, v);
				if (!InBoxes(x))
					continue;
				Fvector p;
				p.mad(x, n, BAKE_LIFT);
				for (u32 h = 0; h < SUN_HOURS; ++h)
				{
					if (cosines[h] <= 0.f)
						continue;
					const Fvector& s = to_sun[h];
					if (!SunVisible(p, s, ts))
						continue;
					const u32 portal = CrossedPortal(colliders[thread], p, s, m_ray_range);
					const u32 row = portal < row_of.size() && row_of[portal] != u32(-1) ? row_of[portal] : rows - 1;
					landed[thread][size_t(row) * SUN_HOURS + h] += w * cosines[h];
					lit[thread][size_t(row) * SUN_HOURS + h] += w;
				}
			}
			m_progress_done++;
		});

		// Per portal in the box: sun through its opening that goes on to an indoor surface.
		xr_vector<double> entered(cells, 0.0);
		xr_vector<u32> in_box;
		for (u32 i = 0; i < m_portals.size(); ++i)
			if (m_windows[i].area > 0.f && TouchesBoxes(m_portals[i].box))
				in_box.push_back(i);
		ParallelFor(u32(in_box.size()), [&](u32 j, u32 thread)
		{
			ThreadStats& ts = thread_stats[thread];
			const u32 i = in_box[j];
			const Window& w = m_windows[i];
			const u32 nu = _max(1u, u32(w.u.magnitude() / SUN_CELL + .5f));
			const u32 nv = _max(1u, u32(w.v.magnitude() / SUN_CELL + .5f));
			const double cell = double(w.area) / double(nu * nv);
			for (u32 iu = 0; iu < nu; ++iu)
				for (u32 iv = 0; iv < nv; ++iv)
				{
					const float a = (float(iu) + .5f) / float(nu), b = (float(iv) + .5f) / float(nv);
					if (!InWindow(w, a, b))
						continue;
					Fvector x;
					x.mad(w.o, w.u, a);
					x.mad(w.v, b);
					for (u32 h = 0; h < SUN_HOURS; ++h)
					{
						const Fvector& s = to_sun[h];
						const float c = _abs(w.n.dotproduct(s));
						if (s.y <= 0.f || c <= 0.f || !SunVisible(x, s, ts))
							continue;
						Fvector down;
						down.set(s).invert();
						Hit hit;
						if (!Trace(x, down, ts, hit) || !m_indoor[hit.tri])
							continue;
						entered[size_t(i) * SUN_HOURS + h] += cell * c;
					}
				}
		});
		if (Cancelled())
			return false;

		xr_vector<double> land(cells, 0.0), area(cells, 0.0);
		for (u32 i = 0; i < threads; ++i)
			for (size_t k = 0; k < cells; ++k)
			{
				land[k] += landed[i][k];
				area[k] += lit[i][k];
			}
		u64 rays = 0;
		for (const ThreadStats& ts : thread_stats)
			rays += ts.rays;

		auto row_line = [](LPCSTR label, const double* v)
		{
			string1024 line;
			xr_strcpy(line, label);
			for (u32 h = 0; h < SUN_HOURS; ++h)
			{
				string32 cell;
				xr_sprintf(cell, " %7.2f", v[h]);
				xr_strcat(line, cell);
			}
			Msg("%s", line);
		};
		Msg("* SGI sun: direct sun on the indoor surfaces in the box by game hour (environment/sun_positions.ltx); points "
		    "every %.2f m, leaves block; flux in m2 of full sun (power / sun irradiance)",
		    SUN_CELL);
		double hour[SUN_HOURS], elevation[SUN_HOURS], azimuth[SUN_HOURS];
		double total_in[SUN_HOURS], total_land[SUN_HOURS], total_area[SUN_HOURS];
		for (u32 h = 0; h < SUN_HOURS; ++h)
		{
			const Fvector& s = to_sun[h];
			hour[h] = double(h);
			elevation[h] = rad2deg(asinf(clampr(s.y, -1.f, 1.f)));
			azimuth[h] = rad2deg(atan2f(s.x, s.z));
			total_in[h] = total_land[h] = total_area[h] = 0.0;
			for (u32 r = 0; r + 1 < rows; ++r)
			{
				total_in[h] += entered[size_t(r) * SUN_HOURS + h];
				total_land[h] += land[size_t(r) * SUN_HOURS + h];
				total_area[h] += area[size_t(r) * SUN_HOURS + h];
			}
		}
		row_line("*   hour                ", hour);
		row_line("*   sun elevation, deg  ", elevation);
		row_line("*   azimuth (+z to +x)  ", azimuth);
		row_line("*   all portals: entered", total_in);
		row_line("*     landed            ", total_land);
		row_line("*     sunlit m2         ", total_area);
		row_line("*   through no portal:  ", land.data() + size_t(rows - 1) * SUN_HOURS);
		row_line("*     sunlit m2         ", area.data() + size_t(rows - 1) * SUN_HOURS);
		for (u32 r = 0; r + 1 < rows; ++r)
		{
			double most = 0.0;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				most = _max(most, _max(entered[size_t(r) * SUN_HOURS + h], land[size_t(r) * SUN_HOURS + h]));
			if (most < .005)
				continue;
			const Portal& P = m_portals[r];
			const u32 sector = P.sector_front == m_stats.sector_outdoor ? P.sector_back : P.sector_front;
			Msg("*   portal %u (sector %u, opening %.2f x %.2f m):", P.index, sector, m_windows[r].u.magnitude(),
			    m_windows[r].v.magnitude());
			row_line("*     entered           ", entered.data() + size_t(r) * SUN_HOURS);
			row_line("*     landed            ", land.data() + size_t(r) * SUN_HOURS);
			row_line("*     sunlit m2         ", area.data() + size_t(r) * SUN_HOURS);
		}
		Msg("*   sun measurement: %u indoor triangles, %u portals in the box, %llu rays, %u ms", u32(tris.size()),
		    u32(in_box.size()), rays, timer.GetElapsed_ms());
		return !Cancelled();
	}

	void Baker::LogTreeSummary() const
	{
		const BakeStats& s = m_stats;
		Msg("* SGI: %s tree bake on the loaded level.sgi: %u rays per bake point in one pass (r__sgi_bake_rays %u x "
		    "(r__sgi_bake_bounces %u + 1)), leaf pass %.2f",
		    m_inputs.level.c_str(), m_inputs.rays * (m_inputs.bounces + 1), m_inputs.rays, m_inputs.bounces,
		    m_inputs.leaf_pass);
		auto share = [](u64 n, u64 of) { return of ? 100.0 * double(n) / double(of) : 0.0; };
		{
			u64 bins = 0;
			for (const TreeLight& t : m_result.data.trees)
				bins += t.bins.size();
			Msg("*   trees: %u tree-type placements, %llu bake points, %llu of them inside geometry; %u placements lit "
			    "(%llu groups, %.1f KB), %u with none lit (vanilla)",
			    s.tree_visuals, s.tree_points, s.tree_points_hidden,
			    u32(m_result.data.trees.size()), bins,
			    double(bins * sizeof(TreeBin) +
			           m_result.data.trees.size() * (2 * sizeof(u64) + sizeof(Fvector) + sizeof(Fbox) + 1)) / 1024.0,
			    s.tree_visuals_hidden);
			const xr_vector<u64>& binned = m_result.data.tree_model_placements;
			xr_vector<u32> unbinned(m_result.data.tree_models.size(), 0);
			for (const TreeVisual& v : m_tree_visuals)
				if (v.model != u32(-1) &&
				    !std::binary_search(binned.begin(), binned.end(), m_inputs.tree_keys[v.visual]))
					unbinned[v.model]++;
			const u32 kept = u32(std::count_if(unbinned.begin(), unbinned.end(), [](u32 n) { return n != 0; }));
			Msg("*   tree models: %u solid models lit alone (%llu vertices, %u ms), %u left vanilla (too few triangles); "
			    "%u placements of them, %u lit on their model's bytes; %u models drawn with their bytes, %u keep vanilla's "
			    "(a placement of theirs with none lit)",
			    s.model_ranges, s.model_vertices, s.ms_tree_models, s.model_failed, s.model_placements,
			    u32(binned.size()), s.model_ranges - kept, kept);
			Msg("*   tree model vertices: rays from origins over their triangles, %.1f%% of the origins outside geometry; "
			    "%llu vertices with none valid or no normal keep vanilla's byte, %llu weld copies take their group's",
			    share(s.ring_origins_valid[2], s.ring_origins[2]), s.model_vanilla, s.ring_copies[2]);
		}
		Msg("*   canopy grid: %u cells (%u of them with less than %.0f%% of the sky through tree crowns), %u left out as "
		    "enclosed; %llu rays",
		    s.canopy_cells, s.canopy_shaded, CANOPY_SHADED * 100.f, s.canopy_enclosed, s.canopy_rays);
		const ShadeGrid& grid = m_result.data.shade;
		if (s.shade_waves)
		{
			Msg("*   tree shade: %llu lit outdoor records in level.sgi (%llu of them lattice zone samples) by %.1f m cell and "
			    "normal axis; flood of %u waves tested %u cells, %u cell axes (%llu bake points, %llu of them inside "
			    "geometry with the trees, %llu of those open without them: covered, no light), spread from %u cells, %u "
			    "cell axes whose hemi the trees change by %.1f%% or more "
			    "at night or by day (sun bounce weight %.1f; hemi scale %.2f, anchor %.2f, gamma %.2f); %llu rays met a tree "
			    "and were traced again without; %u grid entries (each tested cell axis with a lit bake point: a factor on the "
			    "sky visibility and one on the sun bounce per stored hour) in %u blocks "
			    "(%.1f MB); %u ms",
			    s.shade_records, s.shade_zone_records, SHADE_CELL, s.shade_waves, s.shade_cells_tested, s.shade_axes_tested,
			    s.shade_points, s.shade_hidden, s.shade_covered, s.shade_cells_kept, s.shade_axes_kept,
			    m_inputs.shade_contrast * 100.f, SHADE_DAY_WEIGHT,
			    m_inputs.shade_scale, m_inputs.shade_anchor, m_inputs.shade_gamma, s.shade_retraced, grid.Count(),
			    u32(grid.blocks.size()),
			    double(grid.sky.size() * sizeof(u16) + grid.sun.size() + grid.blocks.size() * sizeof(ColourBlock)) / 1048576.0,
			    s.ms_shade);
			{
				string256 bins = "";
				for (u32 i = 0; i < 8; ++i)
				{
					string32 bin;
					if (i < 7)
						xr_sprintf(bin, "%s<%.1f%% %u", i ? ", " : "", SHADE_HIST_EDGES[i] * 100.f, s.shade_hist[i]);
					else
						xr_sprintf(bin, ", more %u", s.shade_hist[i]);
					xr_strcat(bins, bin);
				}
				Msg("*   tree shade: tested cell axes by their largest relative change of the hemi: %s", bins);
			}
		}
		else
			Msg("*   tree shade: %u grid entries in %u blocks (%.1f MB), %u ms", grid.Count(), u32(grid.blocks.size()),
			    double(grid.sky.size() * sizeof(u16) + grid.sun.size() + grid.blocks.size() * sizeof(ColourBlock)) /
			        1048576.0,
			    s.ms_shade);
		for (const xr_string& line : m_shade_check_log)
			Msg("%s", line.c_str());
		const u64 hits = s.hits_sampled + s.hits_mesh + s.hits_texel + s.hits_vertex + s.hits_frozen + s.hits_fallback;
		Msg("*   light: hits %.1f%% on the loaded level.sgi (%llu), %.1f%% on surfaces without (%llu; %u triangle "
		    "exposures, %u triangle sun shares)",
		    share(s.hits_frozen, hits), s.hits_frozen, share(s.hits_fallback, hits), s.hits_fallback, s.exposures,
		    s.sun_shares);
		Msg("*   tree bake: tree models %u ms, tree points %u ms, light %u ms (the tree shade flood %u ms of it), total %u "
		    "ms",
		    s.ms_tree_models, s.ms_place, s.ms_light, s.ms_shade, s.ms_total);
	}

	void Baker::LogSummary() const
	{
		const BakeStats& s = m_stats;
		if (TreeMode())
		{
			LogTreeSummary();
			return;
		}
		const Fbox box = RangeBox();
		Msg("* SGI: %s bake: %s, lattice %.3f m", m_inputs.level.c_str(),
		    m_inputs.whole_level ? "whole level" : m_ranges.size() == 1 ? "box" : "boxes", m_inputs.spacing);
		Msg("*   %u boxes within %.1f %.1f %.1f .. %.1f %.1f %.1f m (%llu bricks)", u32(m_ranges.size()), box.min.x,
		    box.min.y, box.min.z, box.max.x, box.max.y, box.max.z, s.bricks_total);
		Msg("*   visuals: %u normal, %u progressive, %u tree, %u progressive tree; %u other types, %u broken",
		    s.visuals_read[0], s.visuals_read[1], s.visuals_read[2], s.visuals_read[3], s.visuals_other, s.visuals_broken);
		Msg("*   triangles: %u opaque, %u alpha-tested, %u skipped by shader, %u degenerate; %u flipped to their vertex "
		    "normals, %u turned as the inside of a thin inverted shell",
		    s.tris_class[SHADER_OPAQUE], s.tris_class[SHADER_AREF], s.tris_class[SHADER_SKIP], s.tris_degenerate,
		    s.tris_flipped, s.tris_shell);
		Msg("*   occluder only (trees in the wind): %u triangles; debris overlays: %u triangles (%u of them on the back of a "
		    "two-sided base); ray model %u triangles, %.1f MB (tinybvh, %s kernels)",
		    s.tris_no_samples, s.tris_debris, s.tris_debris_twin, s.tris_model, double(s.model_bytes) / 1048576.0,
		    RayTree::Kernels());
		Msg("*   sectors: %u, outdoor %d; %u triangles outdoors or in no sector get no samples", s.sectors,
		    s.sector_outdoor == u32(-1) ? -1 : int(s.sector_outdoor), s.tris_outdoor);
		Msg("*   collapsed lightmap charts: %u outdoor triangles in the level; meshed for %u visuals of the bake: %u of "
		    "them (%.0f m2) refined to %llu triangles, %llu vertices (bake points); %llu inside geometry, %llu of those "
		    "filled from neighbours, %llu triangles left out",
		    s.tris_collapsed, s.collapsed_visuals, s.collapsed_source_tris, s.area_collapsed, s.collapsed_tris,
		    s.collapsed_vertices, s.collapsed_hidden, s.collapsed_filled, s.collapsed_tris_dropped);
		Msg("*   outdoor colour grid: %llu lit outdoor bake points in %u cells of %.0f m and normal axis, %u blocks; %u "
		    "cells with an albedo",
		    s.colour_points, s.colour_cells, COLOUR_CELL, s.colour_blocks, s.colour_albedo);
		auto share = [](u64 n, u64 of) { return of ? 100.0 * double(n) / double(of) : 0.0; };
		Msg("*   colour grid against lightmap texels' own colour (largest channel difference of the chroma): %llu lit texels "
		    "with an entry; sky light off by over %.2f / %.2f / %.2f: %.1f%% / %.1f%% / %.1f%%; of %llu with sun bounce, "
		    "its chroma off by that much: %.1f%% / %.1f%% / %.1f%%; off by over %.2f in %u cells and axes, the fullest:",
		    s.colour_checked, COLOUR_OFF[0], COLOUR_OFF[1], COLOUR_OFF[2], share(s.colour_off_sky[0], s.colour_checked),
		    share(s.colour_off_sky[1], s.colour_checked), share(s.colour_off_sky[2], s.colour_checked),
		    s.colour_sun_checked, share(s.colour_off_sun[0], s.colour_sun_checked),
		    share(s.colour_off_sun[1], s.colour_sun_checked), share(s.colour_off_sun[2], s.colour_sun_checked), COLOUR_OFF[1],
		    u32(m_colour_off_cells.size()));
		{
			xr_vector<const ColourOffCell*> cells;
			for (const auto& it : m_colour_off_cells)
				cells.push_back(&it.second);
			std::stable_sort(cells.begin(), cells.end(),
			                 [](const ColourOffCell* a, const ColourOffCell* b) { return a->count > b->count; });
			for (u32 k = 0; k < cells.size() && k < FLOOR_LOG_TOP; ++k)
			{
				const ColourOffCell& c = *cells[k];
				Msg("*     %u texels, worst %.2f at %.3f %.3f %.3f, normal %.2f %.2f %.2f: sky own %.2f %.2f %.2f, grid %.2f %.2f "
				    "%.2f; sun own %.2f %.2f %.2f, grid %.2f %.2f %.2f",
				    c.count, c.worst, c.p.x, c.p.y, c.p.z, c.n.x, c.n.y, c.n.z, c.own_sky.x, c.own_sky.y, c.own_sky.z,
				    c.grid_sky.x, c.grid_sky.y, c.grid_sky.z, c.own_sun.x, c.own_sun.y, c.own_sun.z, c.grid_sun.x,
				    c.grid_sun.y, c.grid_sun.z);
			}
		}
		Msg("*   alpha masks: %u textures (%.1f MB), %u failed; %u alpha-tested triangles block fully (no texture or UVs)",
		    s.textures_read, double(s.texture_bytes) / 1048576.0, s.textures_failed, s.tris_aref_no_uv);
		Msg("*   hemi lightmaps: %u read, %u failed", s.lightmaps_read, s.lightmaps_failed);
		Msg("*   surface in the box %.0f m2; lattice points with a surface %llu, patches %llu", s.area, s.points_surface,
		    s.patches);
		u32 albedo_read = 0, albedo_fallback = 0;
		for (u32 i = 0; i < m_inputs.shader_class.size(); ++i)
			if (m_inputs.shader_class[i] != SHADER_SKIP)
				(i < m_inputs.shader_albedo.size() && m_inputs.shader_albedo[i] >= 0.f ? albedo_read : albedo_fallback)++;
		Msg("*   albedo from the base textures of %u shaders, %u at r__sgi_bake_albedo %.2f; surface in the box: mean "
		    "%.3f linear, %.0f%% of it at the fallback",
		    albedo_read, albedo_fallback, m_inputs.albedo, s.area > 0.0 ? s.area_albedo / s.area : 0.0,
		    s.area > 0.0 ? 100.0 * s.area_fallback / s.area : 0.0);
		const float area = s.area > 0.0 ? float(s.area) : 1.f;
		Msg("*   colour (r g b over luminance): linear albedo of the surface in the box %.2f %.2f %.2f; light received "
		    "(display), sky %.2f %.2f %.2f, sun %.2f %.2f %.2f",
		    s.area_chroma.x / area, s.area_chroma.y / area, s.area_chroma.z / area, s.sky_chroma.x, s.sky_chroma.y,
		    s.sky_chroma.z, s.sun_chroma.x, s.sun_chroma.y, s.sun_chroma.z);
		Msg("*   samples %llu in %u bricks (%.1f MB), %llu of them hidden (dark); dropped: %llu over %u per point; %llu moved to a later bake point",
		    s.samples, s.bricks_stored, double(s.samples * SAMPLE_FILE_BYTES) / 1048576.0, s.hidden,
		    s.overflow, MAX_SAMPLES, s.moved);
		Msg("*   coplanar surfaces apart: %llu patches split into %llu more samples, %llu parts inside geometry dropped; "
		    "%llu part bake point candidates past an occluder from their cell passed over",
		    s.split, s.split_extra, s.split_hidden, s.split_crossed);
		Msg("*   sealed gaps: %llu bake point candidates of samples under a surface facing them with a solid beyond passed "
		    "over for a later candidate",
		    s.sealed_passed);
		Msg("*   lit per vertex: %u vertex-lit visuals, %llu vertices (%.1f KB), %llu of them inside geometry (their visual's "
		    "mean), %u visuals with none lit (vanilla); longest triangle edge %.2f m",
		    s.vertex_visuals - s.vertex_visuals_hidden, s.vertices, double(s.vertices * sizeof(VertexLight)) / 1024.0,
		    s.vertices_hidden, s.vertex_visuals_hidden, s.vertex_edge_max);
		u64 outdoor_stored = 0;
		for (const VertexRange& v : m_result.data.vertices)
			if (v.outdoor)
				outdoor_stored += v.lights.size();
		Msg("*   outdoor vertices: %u vertex-lit visuals with %llu vertices in the box (%.1f KB with the rest of their "
		    "vertices), %llu of them inside geometry keep vanilla",
		    s.outdoor_vertex_visuals, s.outdoor_vertices, double(outdoor_stored * sizeof(VertexLight)) / 1024.0,
		    s.outdoor_vertices_hidden);
		Msg("*   ring points (rays from origins over the vertex's triangles), vertex-lit / "
		    "collapsed chart mesh: %llu / %llu, origins valid %.1f%% / %.1f%%, none valid (hidden) %llu / %llu, own "
		    "vertex point inside geometry but ring lit %llu / %llu; %llu vertex-lit weld copies take their group's light",
		    s.ring_points[0], s.ring_points[1], share(s.ring_origins_valid[0], s.ring_origins[0]),
		    share(s.ring_origins_valid[1], s.ring_origins[1]), s.ring_hidden[0], s.ring_hidden[1], s.ring_rescued[0],
		    s.ring_rescued[1], s.ring_copies[0] + s.ring_copies[1]);
		{
			xr_vector<std::pair<u32, u32>> shaders; // shader id, visuals
			for (const VertexRange& r : m_result.data.vertices)
			{
				if (!r.outdoor)
					continue;
				for (const VertexVisual& v : m_vertex_visuals)
				{
					if (v.visual != r.visual)
						continue;
					auto it = std::find_if(shaders.begin(), shaders.end(),
					                       [&](const std::pair<u32, u32>& e) { return e.first == v.shader; });
					if (it == shaders.end())
						shaders.emplace_back(v.shader, 1);
					else
						it->second++;
					break;
				}
			}
			for (const std::pair<u32, u32>& e : shaders)
				Msg("*     %u visuals  %s", e.second,
				    e.first < m_inputs.shader_names.size() ? m_inputs.shader_names[e.first].c_str() : "?");
		}
		for (u32 k = 0; k < m_lightmaps.size(); ++k)
		{
			if (!BaseUV(int(k)))
				continue;
			const u64 baked = k < m_result.data.texels.size() ? m_result.data.texels[k].texels.size() : 0;
			Msg("*   terrain colour map %s: %u x %u%s, %llu texels baked", m_inputs.lightmaps[k].first.c_str(),
			    m_lightmaps[k].width, m_lightmaps[k].height, m_lightmaps[k].alpha.empty() ? " (not read)" : "", baked);
		}
		Msg("*   triangles in the box below their two-sided copy on the same texels: %u; terrain colour map triangles with "
		    "UVs outside the map: %u; neither gives texel points",
		    s.texel_twins_dropped, s.texel_uv_outside);
		{
			const u64 baked = s.texels_tested - s.texels_hidden;
			Msg("*   outdoor lightmap texels: %llu in the box (%llu through strip points only, %llu through collapsed charts "
			    "only), %llu baked on %u lightmaps (%.1f MB), %llu of them split by an occluder (the bake side's light "
			    "stored), %llu at a later candidate (the first inside geometry); %llu with every candidate inside geometry "
			    "given the light of a baked texel within %.2f m or %.0f texels facing alike; %llu with none unbaked",
			    s.texels_tested, s.texels_strip, s.texels_collapsed, baked, s.texel_maps,
			    double(baked * sizeof(TexelLight)) / 1048576.0, s.texels_split, s.texels_moved, s.texels_filled,
			    FILL_REACH, FILL_TEXELS, s.texels_hidden);
			const u64 zone_bytes = s.zone_samples * SAMPLE_FILE_BYTES +
				u64(s.zone_bricks) * (sizeof(Brick::coord) + sizeof(Brick::counts) + sizeof(Brick::lost));
			Msg("*   lattice zones: %llu sites across an occluder (%llu split texels, %llu neighbouring texel pairs, %llu "
			    "collapsed chart mesh edges), %llu of them lit apart after pass %u (sky visibility or sun bounce x%.0f and "
			    "%.3f apart; %llu of those under %.2f stops apart in the drawn daytime ambient, %llu more on terrain "
			    "with a bake point in a pocket or buried, no zone), %llu more only after the last pass (no zone); %u "
			    "bricks around the others baked (%llu samples, "
			    "%.1f MB, lit with %u rays without tree-type occluders, %u ms), %u more the indoor surfaces had (with "
			    "the trees as occluders)",
			    s.zone_sites_split + s.zone_sites_pair + s.zone_sites_mesh, s.zone_sites_split, s.zone_sites_pair,
			    s.zone_sites_mesh, s.zone_sites_apart, _min(ZONE_DETECT_PASS, m_inputs.bounces), ZONE_LIGHT_RATIO,
			    ZONE_LIGHT_DIFF, s.zone_sites_faint, m_inputs.zone_stops, s.zone_sites_pocket, s.zone_sites_missed,
			    s.zone_bricks, s.zone_samples, double(zone_bytes) / 1048576.0, m_inputs.rays * ZONE_RAY_FACTOR,
			    s.ms_light_zones, s.zone_bricks_indoor);
			Msg("*   outdoor triangles in the box on no texel: %u (%.1f m2); their UV centroids on %u texels, %u of which no "
			    "triangle gave a point (vanilla kept)",
			    s.texel_tris_missed, s.texel_missed_area, s.texel_missed_texels, s.texel_missed_unbaked);
		}
		Msg("*   exterior portals: %u", s.portals_exterior);
		if (m_inputs.filter)
		{
			Msg("*   smoothing: radius %u lattice steps, %.1f neighbours per sample, %.1f per outdoor lightmap texel and %.1f "
			    "per collapsed chart mesh vertex on average",
			    m_inputs.filter, double(s.filter_links) / double(_max(1ull, s.samples)),
			    double(s.filter_texel_links) / double(_max(1ull, s.filter_texels)),
			    double(s.filter_collapsed_links) / double(_max(1ull, s.filter_collapsed)));
			Msg("*   smoothing: %llu of %llu texel bake points with the radius widened to %.1f of their texels (at most %.1f m; "
			    "widest %.2f m)",
			    s.filter_texels_wide, s.filter_texels, TEXEL_SPAN, TEXEL_RADIUS_MAX, s.filter_radius_max);
		}
		else
			Msg("*   smoothing: off");
		Msg("*   two-sided copies: %u opaque or alpha-tested triangles lie on the same points as another facing the other "
		    "way; light rays ending on the back of an opaque triangle without one (no light): %llu of %llu traced, on "
		    "the back of such a copy (taken as its twin's front): %llu",
		    s.twin_tris, s.hits_back_opaque, s.window_rays + s.other_rays, s.hits_back_twin);
		const double hits =
			double(_max(1ull, s.hits_sampled + s.hits_mesh + s.hits_texel + s.hits_vertex + s.hits_frozen +
			                      s.hits_fallback));
		Msg("*   light: %u rays per sample, %u bounces; hits %.1f%% on baked samples, %.1f%% on collapsed chart meshes, "
		    "%.1f%% on baked outdoor texels, %.1f%% on baked outdoor vertices, %.1f%% on the loaded level.sgi outside the "
		    "box, %.1f%% on surfaces without (%u triangle exposures, %u triangle sun shares); %llu hits on outdoor "
		    "triangles under a lattice zone read its samples; the outdoor records' rays passed %llu tree-type "
		    "triangles",
		    m_inputs.rays, m_inputs.bounces, 100.0 * double(s.hits_sampled) / hits, 100.0 * double(s.hits_mesh) / hits,
		    100.0 * double(s.hits_texel) / hits, 100.0 * double(s.hits_vertex) / hits,
		    100.0 * double(s.hits_frozen) / hits, 100.0 * double(s.hits_fallback) / hits, s.exposures, s.sun_shares,
		    s.hits_zone, s.tree_skips);
		if (m_inputs.reach > 0.f)
			Msg("*   reach %.0f m: %llu light rays went on past it against %u coarse cells of %.0f m (%u facings with "
			    "light in the last pass), %llu of them stopped there",
			    m_inputs.reach, s.coarse_rays, s.coarse_cells, COARSE_CELL, s.coarse_lights, s.coarse_hits);
		Msg("*   ray spikes (last light pass, bake points lit above %.3f of open sky): one ray carries %.0f%% / "
		    "%.0f%% / %.0f%% or more of the light E at %llu / %llu / %llu of %llu, of the daily sun (direct and "
		    "bounced) at %llu / %llu / %llu of %llu; of the %.0f%% ones (E and sun): lattice %llu, vertex %llu, "
		    "texel %llu, collapsed chart mesh vertex %llu, tree %llu, lattice zone %llu; sky through a pilot ray %llu, a "
		    "main ray %llu, a window ray %llu, hits %llu; the smoothing took more than half the ray's part off %llu",
		    SPIKE_FLOOR, 100.f * SPIKE_SHARES[0], 100.f * SPIKE_SHARES[1], 100.f * SPIKE_SHARES[2], s.spike_share[0][0],
		    s.spike_share[0][1], s.spike_share[0][2], s.spike_lit[0], s.spike_share[1][0], s.spike_share[1][1],
		    s.spike_share[1][2], s.spike_lit[1], 100.f * SPIKE_SHARES[1], s.spike_kind[0], s.spike_kind[1],
		    s.spike_kind[2], s.spike_kind[3], s.spike_kind[4], s.spike_kind[5], s.spike_source[0], s.spike_source[1],
		    s.spike_source[2], s.spike_source[3], s.spike_smoothed);
		if (s.spike_count)
			Msg("*   largest ray spikes (the ray's part as E / pi or as the daily sun / %u hours, its share of the "
			    "light, the light before and after the smoothing on that scale):", SUN_HOURS);
		for (u32 i = 0; i < s.spike_count; ++i)
		{
			const BakeSpike& sp = s.spike_top[i];
			Msg("*     %.4f (%.0f%% of %.4f, smoothed %.4f) at %.2f %.2f %.2f, %s %u, normal %.2f %.2f %.2f: %s, "
			    "%s ray along %.2f %.2f %.2f to %s",
			    sp.ray, 100.f * sp.ray / _max(sp.light, 1e-9f), sp.light, sp.smoothed, sp.p.x, sp.p.y, sp.p.z, sp.kind,
			    sp.sample, sp.n.x, sp.n.y, sp.n.z, sp.sun ? "daily sun" : "light E", spike_source_name[sp.source],
			    sp.dir.x, sp.dir.y, sp.dir.z, sp.tri == u32(-1) ? "the sky" : ShaderName(sp.tri));
		}
		if (m_inputs.sun_known)
			Msg("*   sun: %u game hours from 00:00 (the moon at night), %u directions each; %llu rays for the samples' "
			    "direct sun", SUN_HOURS, SUN_STEPS, s.rays_sun);
		else
			Msg("! SGI: no sun position table; the bake has no sun");
		Msg("*   time: read %u ms, textures %u ms, debris %u ms, ray model %u ms, thin shells %u ms, samples %u ms, "
		    "light %u ms (smoothing neighbours %u ms), total %u ms",
		    s.ms_read, s.ms_textures, s.ms_debris, s.ms_model, s.ms_shells, s.ms_place, s.ms_light, s.ms_filter,
		    s.ms_total);
		Msg("*   ray queries: %llu placing, %llu light (restarts after transparent texels included), %llu continued through transparent texels, %llu through leaves (leaf pass %.2f)",
		    s.rays_place, s.rays_light, s.alpha_passes, s.leaf_passes, m_inputs.leaf_pass);
		Msg("*   contact lift: %llu bake points moved %.0f mm off another surface they lay on (LiftOff)", s.lifted,
		    BAKE_LIFT * 1000.f);
		Msg("*   seen through a back face: %llu bake points facing the front of an opaque surface within %.0f mm moved "
		    "%.0f mm beyond it, %llu left in place for a solid beyond it, %llu as the point beyond it is inside "
		    "geometry, %llu as that surface is seen from its front; moved in %u cells of %.0f m, the fullest:",
		    s.facing, FACING_GAP * 1000.f, BAKE_LIFT * 1000.f, s.facing_solid, s.facing_buried, s.facing_open,
		    u32(m_facing_cells.size()), FLOOR_LOG_CELL);
		{
			xr_vector<const FacingCell*> cells;
			for (const auto& it : m_facing_cells)
				cells.push_back(&it.second);
			std::stable_sort(cells.begin(), cells.end(),
			                 [](const FacingCell* a, const FacingCell* b) { return a->count > b->count; });
			for (u32 k = 0; k < cells.size() && k < FLOOR_LOG_TOP; ++k)
			{
				const FacingCell& c = *cells[k];
				Msg("*     %u points, e.g. at %.3f %.3f %.3f, normal %.2f %.2f %.2f: faces %s (triangle %u) %.3f m ahead",
				    c.count, c.p.x, c.p.y, c.p.z, c.n.x, c.n.y, c.n.z, ShaderName(c.tri), c.tri, c.gap);
			}
		}
		Msg("*   behind a surface: %llu point tests past the back-face rule failed as more than %u of %u rays in all "
		    "directions meet, within %.0f cm, the back of an opaque surface that is seen from its front; in %u cells "
		    "of %.0f m, the fullest:",
		    s.behind, u32(BEHIND_FRAC * float(BEHIND_RAYS)), BEHIND_RAYS, FACING_REACH * 100.f,
		    u32(m_behind_cells.size()), FLOOR_LOG_CELL);
		{
			xr_vector<const FacingCell*> cells;
			for (const auto& it : m_behind_cells)
				cells.push_back(&it.second);
			std::stable_sort(cells.begin(), cells.end(),
			                 [](const FacingCell* a, const FacingCell* b) { return a->count > b->count; });
			for (u32 k = 0; k < cells.size() && k < FLOOR_LOG_TOP; ++k)
			{
				const FacingCell& c = *cells[k];
				Msg("*     %u tests, e.g. at %.3f %.3f %.3f, normal %.2f %.2f %.2f: behind %s (triangle %u) %.3f m "
				    "away",
				    c.count, c.p.x, c.p.y, c.p.z, c.n.x, c.n.y, c.n.z, ShaderName(c.tri), c.tri, c.gap);
			}
		}
		Msg("*   floor test: %llu point tests past that, %llu of them inside geometry for no floor under the "
		    "point (no test ray reaches the sky, more than half of the used floor rays escape or meet an opaque back "
		    "face); %llu kept with at least %u floor rays without a floor (the sky seen, or at most half), in %u cells "
		    "of %.0f m, the fullest:",
		    s.floor_tests, s.floorless, s.floor_marginal, FLOOR_NONE, u32(m_floor_cells.size()), FLOOR_LOG_CELL);
		{
			xr_vector<const FloorCell*> cells;
			for (const auto& it : m_floor_cells)
				cells.push_back(&it.second);
			std::stable_sort(cells.begin(), cells.end(),
			                 [](const FloorCell* a, const FloorCell* b) { return a->count > b->count; });
			for (u32 k = 0; k < cells.size() && k < FLOOR_LOG_TOP; ++k)
			{
				const FloorCell& c = *cells[k];
				const FloorTest& f = c.floor;
				string256 first;
				if (f.tri == u32(-1))
					xr_sprintf(first, "escapes along %.2f %.2f %.2f", f.dir.x, f.dir.y, f.dir.z);
				else
					xr_sprintf(first, "meets the back of %s (triangle %u) at %.2f m along %.2f %.2f %.2f",
					           ShaderName(f.tri), f.tri, f.t, f.dir.x, f.dir.y, f.dir.z);
				Msg("*     %u tests, e.g. at %.3f %.3f %.3f, normal %.2f %.2f %.2f: %u of %u rays without a floor, the "
				    "first %s",
				    c.count, c.p.x, c.p.y, c.p.z, c.n.x, c.n.y, c.n.z, f.none, f.used, first);
			}
		}
		if (s.window_sample_passes)
		{
			const double lit_passes =
				double(_max(1ull, (s.samples - s.hidden + s.vertices - s.vertices_hidden + s.outdoor_vertices -
				                   s.outdoor_vertices_hidden + u64(m_texel_of.size())) * (m_inputs.bounces + 1)));
			Msg("*   windows: grid %.2f, rounds %.2f of the rays; %.1f%% of lit sample passes aim at %.2f windows on average, "
			    "%u dropped after pass 0 (no ray reached them); sky reached by %.1f%% of window rays vs %.1f%% of the others",
			    m_inputs.portal_grid, m_inputs.portal_rays, 100.0 * double(s.window_sample_passes) / lit_passes,
			    double(s.window_entries) / double(s.window_sample_passes), s.windows_dropped,
			    100.0 * double(s.window_sky) / double(_max(1ull, s.window_rays)),
			    100.0 * double(s.other_sky) / double(_max(1ull, s.other_rays)));
		}
		else
			Msg("*   windows: none aimed at (grid %.2f, rounds %.2f)", m_inputs.portal_grid, m_inputs.portal_rays);
		Msg("*   mean sky irradiance over lit samples: %.5f", s.mean_e);
		const double clk_s = double(_max(1ull, CPU::clk_per_second));
		const double job_s = double(s.clk_light) / clk_s, query_s = double(s.clk_light_query) / clk_s;
		const double wall_s = double(s.ms_light) / 1000.0 * double(Threads());
		Msg("*   light pass: sample jobs %.1f thread-s (%.0f%% of light time x %u threads); in them, ray queries %.1f thread-s "
		    "(%.1f%%), the rest (alpha tests, hit lookups, sampling) %.1f thread-s; %.2f M ray queries/s per thread",
		    job_s, 100.0 * job_s / _max(wall_s, 1e-9), m_inputs.threads, query_s, 100.0 * query_s / _max(job_s, 1e-9),
		    job_s - query_s, double(s.light_queries) / _max(query_s, 1e-9) / 1e6);
		Msg("*   light stage: smoothing neighbours %u ms, direct sun %u ms, windows %u ms, passes %u ms (smoothing in them %u "
		    "ms, lattice zones %u ms), packing the results %u ms; the process had %.1f GB committed at its end",
		    s.ms_filter, s.ms_light_sun, s.ms_light_windows, s.ms_light_passes, s.ms_light_smooth, s.ms_light_zones,
		    s.ms_light_pack, double(s.light_committed) / 1073741824.0);
	}
}
