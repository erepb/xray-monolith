#include "stdafx.h"
#include "sgi_bake_internal.h"

namespace sgi
{
	namespace
	{
		const u32 TEST_RAYS = 64;
		const u32 EXPOSURE_RAYS = 32;
		const float PORTAL_MIN_SHARE = 1e-4f; // smallest window aimed at: its share of an open hemisphere's irradiance
		const u32 PORTAL_GRID_MIN = 3; // grid side per window
		const float PORTAL_MIN_DIST = .001f; // closer to a window's plane, its directions stay with the other rays
		const u32 SUN_TRI_POINTS = 4; // points per triangle for SunShare, one sun direction step each
	}

	u32 PackNormal(const Fvector& n)
	{
		const float s = _abs(n.x) + _abs(n.y) + _abs(n.z);
		float px = s > 0.f ? n.x / s : 0.f, py = s > 0.f ? n.y / s : 0.f;
		if (n.z < 0.f)
		{
			const float ox = px, oy = py;
			px = (1.f - _abs(oy)) * (ox >= 0.f ? 1.f : -1.f);
			py = (1.f - _abs(ox)) * (oy >= 0.f ? 1.f : -1.f);
		}
		auto unorm16 = [](float v) { return u32(clampr(iFloor((v * .5f + .5f) * 65535.f + .5f), 0, 65535)); };
		return unorm16(px) | (unorm16(py) << 16);
	}

	Sample PackSample(const Fvector& n, float offset, float below, float above, float open, float spacing, u32 region)
	{
		const int off = clampr(iFloor(offset / (2.f * spacing) * 32767.f + .5f), -32767, 32767);
		const u32 lo = u32(clampr(iCeil(-below * 1000.f), 0, 255));
		const u32 hi = u32(clampr(iCeil(above * 1000.f), 0, 255));
		Sample r;
		r.normal = PackNormal(n);
		r.plane = (u32(off) & 0xFFFFu) | (lo << 16) | (hi << 24);
		r.info = u32(clampr(iFloor(open * 255.f + .5f), 0, 255));
		r.light[0] = r.light[1] = 0;
		for (u32& w : r.sun)
			w = 0;
		r.colour = PackColour(Encoding(), Fvector().set(1.f, 1.f, 1.f), Fvector().set(1.f, 1.f, 1.f));
		r.region = region;
		return r;
	}

	void BakeResult::Clear()
	{
		data.Clear();
	}

	void ExtractPatch(const Data& d, const xr_vector<BrickRange>& boxes, Data& out)
	{
		out.Clear(FILE_SCENE);
		const BoxSet in(boxes, d.spacing);
		out.spacing = d.spacing;
		out.boxes = boxes;
		for (const Brick& b : d.bricks)
			if (in.Brick(b.coord))
				out.bricks.push_back(b);
		for (const VertexRange& r : d.vertices)
		{
			if (r.points.size() != r.lights.size())
				continue;
			bool take = false;
			if (r.outdoor)
			{
				for (u32 i = 0; i < r.points.size() && !take; ++i)
					take = in.Point(UnpackPoint(r.bounds, r.points[i].point));
			}
			else
			{
				Fvector c;
				r.bounds.getcenter(c);
				take = in.Point(c);
			}
			if (take)
				out.vertices.push_back(r);
		}
		for (const TexelMap& m : d.texels)
		{
			TexelMap t;
			t.name = m.name;
			t.width = m.width;
			t.height = m.height;
			t.key = m.key;
			t.bounds = m.bounds;
			for (const TexelLight& l : m.texels)
				if (in.Point(UnpackPoint(m.bounds, l.point)))
					t.texels.push_back(l);
			if (!t.texels.empty())
				out.texels.push_back(std::move(t));
		}
		for (u32 first = 0; first < d.collapsed.size();)
		{
			const u32 end = MeshGroupEnd(d.collapsed, first);
			if (d.collapsed[first].visual != u32(-1) && in.Point(MeshGroupCentre(d.collapsed, first, end)))
				out.collapsed.insert(out.collapsed.end(), d.collapsed.begin() + first, d.collapsed.begin() + end);
			first = end;
		}
		if (d.colour.cell > 0.f)
		{
			xr_vector<ColourCell> cells, kept;
			ColourCells(d.colour, cells);
			for (const ColourCell& c : cells)
				if (in.Cell(c.cell, d.colour.cell))
					kept.push_back(c);
			BuildColourGrid(d.colour.cell, kept, out.colour);
		}
		out.geometry.cell = d.geometry.cell;
		for (const GeomCell& c : d.geometry.list)
			if (in.Cell(c.coord, d.geometry.cell))
				out.geometry.list.push_back(c);
	}

	void BakeFiles::Close()
	{
		if (level_file)
			FS.r_close(level_file);
		if (geom_file)
			FS.r_close(geom_file);
		for (auto& t : textures)
			if (t.second)
				FS.r_close(t.second);
		textures.clear();
		for (auto& t : lightmaps)
			if (t.second)
				FS.r_close(t.second);
		lightmaps.clear();
		lightmap_base_uv.clear();
	}

	void BakeFiles::CloseReaders(bool keep_level)
	{
		if (level_file && !keep_level)
		{
			FS.r_close(level_file);
			level_file = nullptr;
		}
		if (geom_file)
		{
			FS.r_close(geom_file);
			geom_file = nullptr;
		}
		for (auto* list : {&textures, &lightmaps})
			for (auto& t : *list)
				if (t.second)
				{
					FS.r_close(t.second);
					t.second = nullptr;
				}
	}

	void BakeParamsOf(const BakeInputs& in, u32 kind, BakeParams& out)
	{
		out.Clear();
		if (kind == FILE_SCENE)
		{
			out.Set(PARAM_RAYS, in.rays);
			out.Set(PARAM_BOUNCES, in.bounces);
			out.Set(PARAM_ALBEDO, in.albedo);
			out.Set(PARAM_FILTER, in.filter);
			out.Set(PARAM_LEAF_PASS, in.leaf_pass);
			out.Set(PARAM_PORTAL_GRID, in.portal_grid);
			out.Set(PARAM_PORTAL_RAYS, in.portal_rays);
			if (in.scene_trees)
				out.Set(PARAM_SCENE_TREES, in.scene_trees);
			if (in.seed)
				out.Set(PARAM_SEED, in.seed);
			if (in.reach > 0.f)
				out.Set(PARAM_REACH, in.reach);
			if (in.indoor_bare)
				out.Set(PARAM_INDOOR_BARE, in.indoor_bare);
			if (in.zone_stops > 0.f)
			{
				out.Set(PARAM_ZONE_STOPS, in.zone_stops);
				out.Set(PARAM_HEMI_SCALE, in.ambient.scale);
				out.Set(PARAM_ANCHOR, in.ambient.anchor);
				out.Set(PARAM_GAMMA, in.ambient.gamma);
				out.Set(PARAM_HEMI_KNEE, in.ambient.knee);
				out.Set(PARAM_AMBIENT_OPEN, in.ambient.open);
				out.Set(PARAM_AMBIENT, in.ambient.cut);
			}
		}
		else if (kind == FILE_TREES)
		{
			out.Set(PARAM_RAYS, in.rays);
			out.Set(PARAM_BOUNCES, in.bounces);
			out.Set(PARAM_LEAF_PASS, in.leaf_pass);
			out.Set(PARAM_SHADE_CONTRAST, in.shade_contrast);
			out.Set(PARAM_HEMI_SCALE, in.shade_scale);
			out.Set(PARAM_ANCHOR, in.shade_anchor);
			out.Set(PARAM_GAMMA, in.shade_gamma);
		}
		else if (kind == FILE_TRANSFER)
		{
			out.Set(PARAM_TRANSFER_RAYS, in.transfer_rays);
			out.Set(PARAM_TRANSFER_LINKS, in.transfer_links);
			out.Set(PARAM_TRANSFER_BOUNCES, in.transfer_bounces);
		}
		else if (kind == FILE_OPENINGS)
			out.Set(PARAM_OPENING_RAYS, in.opening_rays);
	}

	LPCSTR ForceBakeParams(const BakeParams& p, u32 kind, BakeInputs& in)
	{
		BakeInputs wanted;
		BakeParams names;
		BakeParamsOf(wanted, kind, names);
		for (const BakeParam& n : names.list)
			if (!p.Find(n.name.c_str()) || p.Find(n.name.c_str())->type != n.type)
				return n.name.c_str();
		if (kind == FILE_SCENE)
		{
			p.Get(PARAM_RAYS, in.rays);
			p.Get(PARAM_BOUNCES, in.bounces);
			p.Get(PARAM_ALBEDO, in.albedo);
			p.Get(PARAM_FILTER, in.filter);
			p.Get(PARAM_LEAF_PASS, in.leaf_pass);
			p.Get(PARAM_PORTAL_GRID, in.portal_grid);
			p.Get(PARAM_PORTAL_RAYS, in.portal_rays);
			in.scene_trees = 0;
			p.Get(PARAM_SCENE_TREES, in.scene_trees);
			in.seed = 0;
			p.Get(PARAM_SEED, in.seed);
			in.reach = 0.f;
			p.Get(PARAM_REACH, in.reach);
			in.indoor_bare = 0;
			p.Get(PARAM_INDOOR_BARE, in.indoor_bare);
			in.zone_stops = 0.f;
			if (p.Get(PARAM_ZONE_STOPS, in.zone_stops))
			{
				BakeInputs::Ambient& a = in.ambient;
				const std::pair<LPCSTR, float*> ambient[] = {{PARAM_HEMI_SCALE, &a.scale}, {PARAM_ANCHOR, &a.anchor},
				    {PARAM_GAMMA, &a.gamma}, {PARAM_HEMI_KNEE, &a.knee}, {PARAM_AMBIENT_OPEN, &a.open},
				    {PARAM_AMBIENT, &a.cut}};
				for (const auto& n : ambient)
					if (!p.Get(n.first, *n.second))
						return n.first;
			}
		}
		else if (kind == FILE_TREES)
		{
			p.Get(PARAM_RAYS, in.rays);
			p.Get(PARAM_BOUNCES, in.bounces);
			p.Get(PARAM_LEAF_PASS, in.leaf_pass);
			p.Get(PARAM_SHADE_CONTRAST, in.shade_contrast);
			p.Get(PARAM_HEMI_SCALE, in.shade_scale);
			p.Get(PARAM_ANCHOR, in.shade_anchor);
			p.Get(PARAM_GAMMA, in.shade_gamma);
		}
		return nullptr;
	}

	namespace
	{
		bool same(const Ivector3& a, const Ivector3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
	}

	void BuildCanopyGrid(float cell, xr_vector<CanopyCell>& cells, CanopyGrid& out)
	{
		out.Clear();
		if (cells.empty())
			return;
		out.cell = cell;
		std::sort(cells.begin(), cells.end(),
		          [](const CanopyCell& a, const CanopyCell& b)
		          {
			          const Ivector3 ba = ColourBlockOf(a.cell), bb = ColourBlockOf(b.cell);
			          if (!same(ba, bb))
				          return ColourBlockBefore(ba, bb);
			          return ColourBit(a.cell) < ColourBit(b.cell);
		          });
		out.entries.reserve(cells.size());
		for (const CanopyCell& c : cells)
		{
			const Ivector3 b = ColourBlockOf(c.cell);
			if (out.blocks.empty() || !same(out.blocks.back().coord, b))
				out.blocks.push_back({b, 0});
			const u64 bit = u64(1) << ColourBit(c.cell);
			R_ASSERT(!(out.blocks.back().mask & bit));
			out.blocks.back().mask |= bit;
			out.entries.push_back(c.entry);
		}
	}

	void CanopyCells(const CanopyGrid& g, xr_vector<CanopyCell>& out)
	{
		out.clear();
		out.reserve(g.entries.size());
		const int D = int(COLOUR_BLOCK_DIM);
		u32 e = 0;
		for (const CanopyBlock& b : g.blocks)
			for (u32 bit = 0; bit < 64; ++bit)
				if (b.mask & (u64(1) << bit))
				{
					CanopyCell c;
					c.cell = {b.coord.x * D + int(bit % COLOUR_BLOCK_DIM), b.coord.y * D + int((bit / COLOUR_BLOCK_DIM) % COLOUR_BLOCK_DIM),
					          b.coord.z * D + int(bit / (COLOUR_BLOCK_DIM * COLOUR_BLOCK_DIM))};
					c.entry = g.entries[e++];
					out.push_back(c);
				}
	}

	Baker::Baker()
		: m_ray_tree(nullptr), m_bad_rays(0), m_ray_range(0.f), m_portal_model(nullptr), m_finished(false), m_cancel(false), m_progress_done(0),
		  m_progress_total(0), m_stage("starting"), m_succeeded(false)
	{
		ZeroMemory(&m_stats, sizeof(m_stats));
	}

	Baker::~Baker()
	{
		Cancel();
		Join();
		xr_delete(m_ray_tree);
		xr_delete(m_bare.tree);
		xr_delete(m_portal_model);
	}

	void Baker::Start(BakeInputs&& inputs)
	{
		R_ASSERT(!m_thread.joinable());
		m_inputs = std::move(inputs);
		cosine_dirs(TEST_RAYS, m_test_dirs);
		cosine_dirs(FIT_TEST_RAYS, m_ring_test_dirs);
		cosine_dirs(EXPOSURE_RAYS, m_exposure_dirs);
		cosine_dirs(MODEL_RAYS, m_model_dirs);
		lower_dirs(FLOOR_RAYS, m_floor_dirs);
		sphere_dirs(BEHIND_RAYS, m_sphere_dirs);
		m_thread = std::thread([this]() { Run(); });
	}

	void Baker::Cancel()
	{
		m_cancel = true;
	}

	void Baker::SetStage(LPCSTR name, u64 total)
	{
		m_progress_done = 0;
		m_progress_total = total;
		m_stage = name;
	}

	void Baker::Join()
	{
		if (m_thread.joinable())
			m_thread.join();
	}

	void Baker::Run()
	{
		_initialize_cpu_thread();
		thread_name("SGI bake");
		CTimerBase total;
		total.Start();

		bool ok;
		if (m_inputs.probe)
		{
			ok = ReadGeometry() && ReadTextures() && FindCollapsed() && FindTwins() && FindDebris() && BuildModel() &&
				FindShells() && ModelBytes();
			if (ok)
			{
				Probe();
				if (!m_inputs.whole_level)
					MeasureSun();
			}
		}
		else if (m_inputs.kind == FILE_TRANSFER)
			ok = ReadGeometry() && ReadTextures() && FindCollapsed() && FindTwins() && FindDebris() && BuildModel() &&
				FindShells() && BakeTransfer();
		else if (m_inputs.kind == FILE_OPENINGS)
			ok = ReadGeometry() && ReadTextures() && FindCollapsed() && FindTwins() && FindDebris() && BuildModel() &&
				FindShells() && BakeOpenings();
		else if (TreeMode())
			ok = ReadGeometry() && ReadTextures() && FindCollapsed() && FindTwins() && FindDebris() && BuildModel() &&
				FindShells() && ModelBytes() && PlaceTrees() && BakeLight();
		else
			ok = ReadGeometry() && ReadTextures() && FindCollapsed() && FindTwins() && FindDebris() && BuildModel() &&
				FindShells() && Place() && BakeLight() && MeasureSun();

		m_stats.ms_total = total.GetElapsed_ms();
		m_succeeded = ok && !Cancelled();
		SetStage(m_succeeded ? "done" : (Cancelled() ? "cancelled" : "failed"));
		m_brick_bake.clear_and_free();
		if (m_succeeded && !m_inputs.probe)
		{
			const u32 kind = m_inputs.kind;
			Provenance& p = m_result.data.part[kind];
			p.present = true;
			p.sun_known = m_inputs.sun_known;
			std::copy(m_inputs.sun_hp, m_inputs.sun_hp + SUN_HOURS, p.sun_hp);
			p.baked_at = u64(_time64(nullptr));
			p.build = __DATE__ " " __TIME__;
			BakeParamsOf(m_inputs, kind, p.params);
			if (kind == FILE_OPENINGS && m_inputs.frozen && m_inputs.frozen->part[FILE_TREES].present)
				p.trees_baked_at = m_inputs.frozen->part[FILE_TREES].baked_at;
			if (kind != FILE_SCENE)
				p.scene_baked_at = m_inputs.frozen ? m_inputs.frozen->Scene().baked_at : 0;
			else
			{
				m_result.data.spacing = m_inputs.spacing;
				m_result.data.boxes = m_ranges;
				auto in_range = [&](const xr_vector<GeomCell>& all, GeomCells& out)
				{
					out.cell = GEOM_CELL;
					for (const GeomCell& c : all)
					{
						const Fvector centre = {(float(c.coord.x) + .5f) * GEOM_CELL,
						                        (float(c.coord.y) + .5f) * GEOM_CELL,
						                        (float(c.coord.z) + .5f) * GEOM_CELL};
						if (InBoxes(centre))
							out.list.push_back(c);
					}
				};
				in_range(m_inputs.cells, m_result.data.geometry);
			}
			if (kind == FILE_SCENE || kind == FILE_TREES)
				LogSummary();
		}
		else if (Cancelled())
			Msg("* SGI: %s %s cancelled", m_inputs.level.c_str(), m_inputs.probe ? "probe" : "bake");
		if (m_bad_rays)
			Msg("! SGI: %llu rays with a NaN in their origin or direction were traced as hitting nothing", u64(m_bad_rays));

		xr_delete(m_ray_tree);
		xr_delete(m_bare.tree);
		xr_delete(m_portal_model);
		m_portal_verts.clear_and_free();
		m_portal_tri.clear_and_free();
		m_verts.clear_and_free();
		m_uv.clear_and_free();
		m_index.clear_and_free();
		m_normal.clear_and_free();
		m_class.clear_and_free();
		m_shader.clear_and_free();
		m_albedo.clear_and_free();
		m_chroma.clear_and_free();
		m_tri_albedo.clear_and_free();
		m_tri_chroma.clear_and_free();
		m_no_samples.clear_and_free();
		m_tree_tri.clear_and_free();
		m_indoor.clear_and_free();
		m_collapsed.clear_and_free();
		m_collapsed_bake.clear_and_free();
		m_collapsed_of.clear_and_free();
		m_collapsed_tri_src.clear_and_free();
		m_vertex_ring = Ring();
		m_collapsed_ring = Ring();
		m_geom_ranges.clear_and_free();
		m_portals.clear_and_free();
		m_windows.clear_and_free();
		m_opening_sides.clear_and_free();
		m_texture.clear_and_free();
		m_hemi_uv.clear_and_free();
		m_vanilla_source.clear_and_free();
		m_vertex_visuals.clear_and_free();
		m_vertex_normal.clear_and_free();
		m_vertex_file_normal.clear_and_free();
		m_tree_visuals.clear_and_free();
		m_tree_normal.clear_and_free();
		m_tree_hemi.clear_and_free();
		m_tree_vanilla.clear_and_free();
		m_tree_model_v.clear_and_free();
		m_shade_cells.clear_and_free();
		m_shade_fine_cells.clear_and_free();
		m_shade_indoor_cells.clear_and_free();
		m_shade_indoor_fine_cells.clear_and_free();
		m_shade_bake.clear_and_free();
		m_tree_bake.clear_and_free();
		m_tree_of.clear_and_free();
		m_vertex_bake.clear_and_free();
		m_vertex_of.clear_and_free();
		m_texel_bake.clear_and_free();
		m_texel_of.clear_and_free();
		m_texel_hidden.clear_and_free();
		m_lightmaps.clear_and_free();
		m_debris.clear_and_free();
		m_twin.clear_and_free();
		m_shell.clear_and_free();
		m_model_tri.clear_and_free();
		m_masks.clear_and_free();
		for (u32 k = 0; k < 2; ++k)
		{
			m_exposure[k].reset();
			m_sun_share[k].reset();
		}
		m_finished = true;
	}

	Fbox Baker::TriBox(u32 tri) const
	{
		Fbox b;
		b.invalidate();
		for (u32 k = 0; k < 3; ++k)
			b.modify(m_verts[m_index[tri * 3 + k]]);
		return b;
	}

	bool Baker::InBoxes(const Fvector& p) const
	{
		for (const Fbox& b : m_range_boxes)
			if (b.contains(p))
				return true;
		return false;
	}

	bool Baker::InRanges(const Ivector3& brick) const
	{
		for (const BrickRange& r : m_ranges)
			if (r.Contains(brick))
				return true;
		return false;
	}

	bool Baker::TouchesBoxes(const Fbox& box) const
	{
		for (const Fbox& b : m_range_boxes)
			if (Fbox(b).intersect(box))
				return true;
		return false;
	}

	Fbox Baker::RangeBox() const
	{
		const float B = float(BRICK_DIM) * m_inputs.spacing;
		Fbox box;
		box.set(float(m_range.lo.x) * B, float(m_range.lo.y) * B, float(m_range.lo.z) * B, float(m_range.hi.x + 1) * B,
		        float(m_range.hi.y + 1) * B, float(m_range.hi.z + 1) * B);
		return box;
	}

	bool Baker::Opaque(u32 tri, float u, float v) const
	{
		const int tex = m_texture[tri];
		if (tex < 0)
			return true;
		const AlphaMask& m = m_masks[tex];
		const Fvector2& a = m_uv[m_index[tri * 3]];
		const Fvector2& b = m_uv[m_index[tri * 3 + 1]];
		const Fvector2& c = m_uv[m_index[tri * 3 + 2]];
		const float w = 1.f - u - v;
		float tu = a.x * w + b.x * u + c.x * v;
		float tv = a.y * w + b.y * u + c.y * v;
		tu -= floorf(tu);
		tv -= floorf(tv);
		const u32 x = _min(u32(tu * float(m.width)), m.width - 1);
		const u32 y = _min(u32(tv * float(m.height)), m.height - 1);
		const u32 i = y * m.width + x;
		return (m.bits[i >> 5] >> (i & 31)) & 1;
	}

	bool Baker::LeafPass(u32 tri, const Fvector& o, const Fvector& dir) const
	{
		if (m_inputs.leaf_pass <= 0.f || !Leaf(tri))
			return false;
		auto bits = [](float f)
		{
			u32 u;
			memcpy(&u, &f, sizeof(u));
			return u;
		};
		u32 h = hash_u32(bits(o.x) ^ tri * 2654435761u);
		h = hash_u32(h ^ bits(o.y));
		h = hash_u32(h ^ bits(o.z));
		h = hash_u32(h ^ bits(dir.x));
		h = hash_u32(h ^ bits(dir.y));
		h = hash_u32(h ^ bits(dir.z));
		return float(h >> 8) * (1.f / 16777216.f) < m_inputs.leaf_pass;
	}

	void Baker::TexelUV(u32 tri, const Lightmap& lm, Fvector2 uv[3]) const
	{
		for (u32 k = 0; k < 3; ++k)
		{
			const u32 vi = m_index[tri * 3 + k];
			uv[k].set(m_hemi_uv[vi].x * float(lm.width), m_hemi_uv[vi].y * float(lm.height));
		}
	}

	bool Baker::Nearest(const Fvector& origin, const Fvector& dir, float range, ThreadStats& ts, RayTree::Hit& hit) const
	{
		if (!_valid(origin) || !_valid(dir))
		{
			m_bad_rays++;
			return false;
		}
		const u64 clk = CPU::GetCLK();
		const RayTree* tree = ts.model ? ts.model->tree : ts.no_trees && m_bare.tree ? m_bare.tree : m_ray_tree;
		const bool found = tree->Nearest(&origin.x, &dir.x, range, hit);
		ts.query_clk += CPU::GetCLK() - clk;
		ts.rays++;
		return found;
	}

	bool Baker::Trace(const Fvector& origin, const Fvector& dir, ThreadStats& ts, Hit& hit, float range,
	                  bool* tree) const
	{
		Fvector o = origin;
		float travelled = 0.f;
		u32 layer = 0, skipped = 0;
		ts.trace_capped = false;
		while (layer < MAX_ALPHA_LAYERS && travelled < range)
		{
			RayTree::Hit r;
			if (!Nearest(o, dir, range - travelled, ts, r))
				return false;
			const u32 tri = HitTri(ts, r.tri);
			hit.tri = tri;
			hit.t = travelled + r.t;
			if (tree && m_tree_tri[tri])
				*tree = true;
			if (!SkipTree(ts, tri, skipped))
			{
				++layer;
				if (!Opaque(tri, r.u, r.v))
					ts.alpha_passes++;
				else if (LeafPass(tri, o, dir))
					ts.leaf_passes++;
				else
					return true;
			}
			const float step = r.t + ALPHA_STEP;
			o.mad(dir, step);
			travelled += step;
		}
		ts.trace_capped = layer == MAX_ALPHA_LAYERS;
		return ts.trace_capped;
	}

	bool Baker::SunVisible(const Fvector& origin, const Fvector& dir, ThreadStats& ts, u32* blocker, float* t,
	                       float range) const
	{
		Fvector o = origin;
		float travelled = 0.f;
		u32 skipped = 0;
		const float limit = range > 0.f ? range : m_ray_range;
		for (u32 layer = 0; layer < MAX_ALPHA_LAYERS && travelled < limit;)
		{
			RayTree::Hit r;
			if (!Nearest(o, dir, limit - travelled, ts, r))
				return true;
			const u32 tri = HitTri(ts, r.tri);
			if (SkipTree(ts, tri, skipped))
			{
				const float step = r.t + ALPHA_STEP;
				o.mad(dir, step);
				travelled += step;
				continue;
			}
			++layer;
			if (Opaque(tri, r.u, r.v))
			{
				if (blocker)
					*blocker = tri;
				if (t)
					*t = travelled + r.t;
				return false;
			}
			ts.alpha_passes++;
			const float step = r.t + ALPHA_STEP;
			o.mad(dir, step);
			travelled += step;
		}
		if (range > 0.f && travelled >= range)
			return true;
		if (blocker)
			*blocker = u32(-1);
		if (t)
			*t = travelled;
		return false;
	}

	Fvector Baker::SunAt(float hour) const
	{
		hour -= 24.f * floorf(hour / 24.f);
		const u32 h0 = _min(u32(hour), 23u);
		const u32 h1 = h0 == 23 ? 0 : h0 + 1;
		const float f = hour - float(h0);
		const Fvector2& a = m_inputs.sun_hp[h0];
		const Fvector2& b = m_inputs.sun_hp[h1];
		Fvector dir;
		dir.setHP(deg2rad(a.x + (b.x - a.x) * f), deg2rad(a.y + (b.y - a.y) * f));
		dir.invert().normalize_safe();
		return dir;
	}

	float Baker::SunShare(u32 tri, u32 h, ThreadStats& ts) const
	{
		const u32 HOURS_PER_WORD = 12;
		std::atomic<u64>* cache = m_sun_share[ts.no_trees ? 1 : 0].get();
		u64 packed[2] = {cache[size_t(tri) * 2].load(std::memory_order_acquire), 0};
		if (packed[0])
			packed[1] = cache[size_t(tri) * 2 + 1].load(std::memory_order_relaxed);
		else
		{
			const Fvector& a = m_verts[m_index[tri * 3]];
			const Fvector& b = m_verts[m_index[tri * 3 + 1]];
			const Fvector& c = m_verts[m_index[tri * 3 + 2]];
			const Fvector& n = m_normal[tri];
			// The centre and the three points halfway between it and the corners.
			static const float BARY[SUN_TRI_POINTS][3] = {
				{1.f / 3.f, 1.f / 3.f, 1.f / 3.f}, {2.f / 3.f, 1.f / 6.f, 1.f / 6.f}, {1.f / 6.f, 2.f / 3.f, 1.f / 6.f},
				{1.f / 6.f, 1.f / 6.f, 2.f / 3.f}};
			packed[0] = 1ull << 63;
			for (u32 k = 0; k < SUN_HOURS; ++k)
			{
				u64 seen = 0;
				for (u32 i = 0; i < SUN_TRI_POINTS; ++i)
				{
					const Fvector s = SunAt(float(k) + (float(i) + .5f) / float(SUN_TRI_POINTS) - .5f);
					if (s.y <= 0.f)
						continue;
					const float side = n.dotproduct(s) >= 0.f ? 1.f : -1.f;
					Fvector p;
					p.set(a).mul(BARY[i][0]);
					p.mad(b, BARY[i][1]);
					p.mad(c, BARY[i][2]);
					p.mad(n, side * BAKE_LIFT);
					if (SunVisible(p, s, ts))
						seen++;
				}
				packed[k / HOURS_PER_WORD] |= seen << (4 * (k % HOURS_PER_WORD));
			}
			cache[size_t(tri) * 2 + 1].store(packed[1], std::memory_order_relaxed);
			cache[size_t(tri) * 2].store(packed[0], std::memory_order_release);
			ts.sun_shares++;
		}
		return float((packed[h / HOURS_PER_WORD] >> (4 * (h % HOURS_PER_WORD))) & 0xF) / float(SUN_TRI_POINTS);
	}

	void Baker::BuildPortalModel()
	{
		xr_delete(m_portal_model);
		m_portal_verts.clear();
		m_portal_tri.clear();
		xr_vector<CDB::TRI> tris;
		for (const Portal& P : m_portals)
		{
			const u32 base = u32(m_portal_verts.size());
			for (u32 k = 0; k < P.count; ++k)
				m_portal_verts.push_back(P.v[k]);
			for (u32 k = 2; k < P.count; ++k)
			{
				CDB::TRI tri;
				tri.verts[0] = base;
				tri.verts[1] = base + k - 1;
				tri.verts[2] = base + k;
				tri.dummy = 0;
				tris.push_back(tri);
				m_portal_tri.push_back(P.index);
			}
		}
		if (tris.size() < 2 || m_portal_verts.size() < 4)
			return;
		m_portal_model = xr_new<CDB::MODEL>();
		m_portal_model->build(m_portal_verts.data(), int(m_portal_verts.size()), tris.data(), int(tris.size()));
	}

	u32 Baker::CrossedPortal(CDB::COLLIDER& collider, const Fvector& origin, const Fvector& dir, float range) const
	{
		if (!m_portal_model)
			return u32(-1);
		collider.ray_options(CDB::OPT_ONLYNEAREST);
		collider.ray_query(m_portal_model, origin, dir, range);
		if (!collider.r_count())
			return u32(-1);
		return m_portal_tri[collider.r_begin()->id];
	}

	void Baker::BuildWindows()
	{
		m_windows.clear();
		m_windows.reserve(m_portals.size());
		for (const Portal& P : m_portals)
		{
			Window w;
			w.n = P.n;
			w.count = P.count;
			u32 longest = 0;
			float best = -1.f;
			for (u32 k = 0; k < P.count; ++k)
			{
				const float len = P.v[(k + 1) % P.count].distance_to_sqr(P.v[k]);
				if (len > best)
				{
					best = len;
					longest = k;
				}
			}
			Fvector e1, e2;
			e1.sub(P.v[(longest + 1) % P.count], P.v[longest]);
			e1.normalize_safe();
			e2.crossproduct(P.n, e1);
			e2.normalize_safe();
			float s[6], t[6];
			float s0 = flt_max, s1 = -flt_max, t0 = flt_max, t1 = -flt_max;
			for (u32 k = 0; k < P.count; ++k)
			{
				Fvector d;
				d.sub(P.v[k], P.v[0]);
				s[k] = d.dotproduct(e1);
				t[k] = d.dotproduct(e2);
				s0 = _min(s0, s[k]);
				s1 = _max(s1, s[k]);
				t0 = _min(t0, t[k]);
				t1 = _max(t1, t[k]);
			}
			const float width = s1 - s0, height = t1 - t0;
			const bool valid = width > 1e-4f && height > 1e-4f;
			w.o.mad(P.v[0], e1, s0);
			w.o.mad(e2, t0);
			w.u.mul(e1, width);
			w.v.mul(e2, height);
			w.ua.mul(e1, valid ? 1.f / width : 0.f);
			w.va.mul(e2, valid ? 1.f / height : 0.f);
			w.area = valid ? width * height : 0.f;
			for (u32 k = 0; k < P.count; ++k)
				w.poly[k].set(valid ? (s[k] - s0) / width : 0.f, valid ? (t[k] - t0) / height : 0.f);
			m_windows.push_back(w);
		}
	}

	bool Baker::InWindow(const Window& w, float a, float b) const
	{
		if (a < 0.f || a > 1.f || b < 0.f || b > 1.f)
			return false;
		bool in = false;
		for (u32 k = 0, j = w.count - 1; k < w.count; j = k++)
		{
			const Fvector2& pk = w.poly[k];
			const Fvector2& pj = w.poly[j];
			if ((pk.y > b) != (pj.y > b) && a < (pj.x - pk.x) * (b - pk.y) / (pj.y - pk.y) + pk.x)
				in = !in;
		}
		return in;
	}

	bool Baker::WindowCross(const Window& w, const Fvector& p, const Fvector& d, float& t) const
	{
		const float denom = d.dotproduct(w.n);
		if (_abs(denom) < 1e-6f || w.area <= 0.f)
			return false;
		Fvector op;
		op.sub(w.o, p);
		t = op.dotproduct(w.n) / denom;
		if (t <= 1e-4f)
			return false;
		Fvector rel;
		rel.mad(p, d, t);
		rel.sub(w.o);
		return InWindow(w, rel.dotproduct(w.ua), rel.dotproduct(w.va));
	}

	float Baker::WindowPhi(const Window& w, const Fvector& p, const Fvector& n) const
	{
		Fvector poly[6], clip[8];
		for (u32 k = 0; k < w.count; ++k)
		{
			poly[k].mad(w.o, w.u, w.poly[k].x);
			poly[k].mad(w.v, w.poly[k].y);
		}
		u32 m = 0;
		for (u32 k = 0; k < w.count; ++k)
		{
			const Fvector& a = poly[k];
			const Fvector& b = poly[(k + 1) % w.count];
			Fvector da, db;
			da.sub(a, p);
			db.sub(b, p);
			const float ha = n.dotproduct(da) - 1e-4f, hb = n.dotproduct(db) - 1e-4f;
			if (ha >= 0.f)
				clip[m++] = a;
			if ((ha >= 0.f) != (hb >= 0.f))
				clip[m++].lerp(a, b, ha / (ha - hb));
		}
		if (m < 3)
			return 0.f;
		float phi = 0.f;
		for (u32 k = 0; k < m; ++k)
		{
			Fvector r0, r1, c;
			r0.sub(clip[k], p).normalize();
			r1.sub(clip[(k + 1) % m], p).normalize();
			c.crossproduct(r0, r1);
			const float len = c.magnitude();
			if (len < 1e-9f)
				continue;
			phi += acosf(clampr(r0.dotproduct(r1), -1.f, 1.f)) * n.dotproduct(c) / len;
		}
		return _abs(phi) * .5f;
	}

	u32 Baker::FindWindows(const Fvector& p, const Fvector& n, SampleWindow* out) const
	{
		u32 count = 0;
		for (u32 j = 0; j < m_windows.size(); ++j)
		{
			const Window& w = m_windows[j];
			if (w.area <= 0.f)
				continue;
			// The projected solid angle is at most the rectangle's area over the squared distance to the portal.
			const Fbox& box = m_portals[j].box;
			const float dx = _max(_max(box.min.x - p.x, p.x - box.max.x), 0.f);
			const float dy = _max(_max(box.min.y - p.y, p.y - box.max.y), 0.f);
			const float dz = _max(_max(box.min.z - p.z, p.z - box.max.z), 0.f);
			const float d2 = dx * dx + dy * dy + dz * dz;
			if (d2 > 0.f && w.area < PI * PORTAL_MIN_SHARE * d2)
				continue;
			Fvector op;
			op.sub(w.o, p);
			if (_abs(op.dotproduct(w.n)) < PORTAL_MIN_DIST)
				continue;
			const float phi = WindowPhi(w, p, n);
			if (phi < PI * PORTAL_MIN_SHARE)
				continue;
			u32 at = count;
			while (at > 0 && out[at - 1].phi < phi)
				--at;
			if (at >= PORTAL_MAX)
				continue;
			for (u32 i = _min(count, PORTAL_MAX - 1); i > at; --i)
				out[i] = out[i - 1];
			out[at] = {j, phi, true};
			count = _min(count + 1, PORTAL_MAX);
		}
		return count;
	}

	int Baker::FirstWindow(const Fvector& p, const Fvector& d, const SampleWindow* list, u32 count) const
	{
		int first = -1;
		float nearest = flt_max;
		for (u32 i = 0; i < count; ++i)
		{
			float t;
			if (list[i].alive && WindowCross(m_windows[list[i].window], p, d, t) && t < nearest)
			{
				nearest = t;
				first = int(i);
			}
		}
		return first;
	}

	u32 Baker::PlanWindows(const SampleWindow* list, u32 count, u32 grid_rays, u32 round_rays, u32* grid,
	                       u32* rounds) const
	{
		float sum = 0.f;
		for (u32 i = 0; i < count; ++i)
			if (list[i].alive)
				sum += list[i].phi;
		u32 total = 0;
		for (u32 i = 0; i < count; ++i)
		{
			grid[i] = rounds[i] = 0;
			if (!list[i].alive || sum <= 0.f)
				continue;
			const float share = list[i].phi / sum;
			if (grid_rays)
				grid[i] = _max(PORTAL_GRID_MIN, u32(_sqrt(float(grid_rays) * share) + .5f));
			rounds[i] = u32(float(round_rays) * share + .5f);
			// Its directions are left out of the other rays, so it needs at least one ray of its own.
			if (!grid[i] && !rounds[i])
				rounds[i] = 1;
			total += grid[i] * grid[i] + rounds[i];
		}
		return total;
	}

	float Baker::Exposure(u32 tri, ThreadStats& ts) const
	{
		std::atomic<u32>* cache = m_exposure[ts.no_trees ? 1 : 0].get();
		const u32 cached = cache[tri].load(std::memory_order_relaxed);
		if (cached)
			return float(cached & 0xFFFF) / 65535.f;
		Fvector centre;
		centre.set(0, 0, 0);
		for (u32 k = 0; k < 3; ++k)
			centre.add(m_verts[m_index[tri * 3 + k]]);
		centre.div(3.f);
		const Fvector& n = m_normal[tri];
		Fvector p;
		p.mad(centre, n, BAKE_LIFT);
		Fvector t, b;
		make_frame(n, hash_u32(tri), t, b);
		u32 sky = 0;
		for (const Fvector& d : m_exposure_dirs)
		{
			const Fvector dir = frame_dir(t, b, n, d);
			Hit h;
			if (!Trace(p, dir, ts, h) && dir.y > 0.f)
				sky++;
		}
		const u32 packed = u32(iFloor(float(sky) / float(m_exposure_dirs.size()) * 65535.f + .5f));
		cache[tri].store(0x10000u | packed, std::memory_order_relaxed);
		ts.exposures++;
		// The value the later calls read back, so a ray's light does not depend on which thread came first.
		return float(packed) / 65535.f;
	}
}
