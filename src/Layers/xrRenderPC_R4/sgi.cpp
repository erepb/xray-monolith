#include "stdafx.h"
#include "sgi.h"
#include "blender_sgi.h"

#include "../xrRender/FBasicVisual.h"
#include "../xrRender/r__sector.h"
#include "../../xrEngine/IGame_Persistent.h"
#include "../../xrEngine/Environment.h"

#include <unordered_map>

namespace
{
	// The GPU keeps each lattice point's samples grouped by the axis their normal lies closest to: +x, -x, +y, -y, +z,
	// -z (sgi_lookup in shaders/r3/sgi_lookup.h skips the groups a normal cannot match).
	const u32 SAMPLE_GROUPS = 6;

	// Stage times of the level load in progress (CSgi::OnLevelLoad), for its summary line.
	struct LoadClock
	{
		CTimerBase step, total;
		xr_string text;
		void Mark(LPCSTR stage)
		{
			string128 s;
			xr_sprintf(s, "%s%s %u", text.empty() ? "" : ", ", stage, step.GetElapsed_ms());
			text += s;
			step.Start();
		}
	};
	LoadClock* load_clock = nullptr;

	void load_mark(LPCSTR stage)
	{
		if (load_clock)
			load_clock->Mark(stage);
	}

	u32 sample_group(u32 normal)
	{
		const Fvector n = sgi::UnpackNormal(normal);
		const float c[3] = {n.x, n.y, n.z};
		u32 axis = 0;
		for (u32 a = 1; a < 3; ++a)
			if (_abs(c[a]) > _abs(c[axis]))
				axis = a;
		return axis * 2 + (c[axis] < 0.f ? 1 : 0);
	}

	// The sample texel of s_sgi_samples (shaders/r3/sgi_lookup.h): the packed normal, the plane offset with the region,
	// the slab and info bytes regrouped.
	void sample_texel(const sgi::Sample& s, u32* t)
	{
		t[0] = s.normal;
		t[1] = (s.plane & 0xFFFF) | ((s.region & 0xFFFF) << 16);
		t[2] = (s.plane >> 16) | ((s.info & 0xFF) << 16) | (s.info & 0xFF000000);
		t[3] = s.colour;
	}

	ID3DTexture2D* create_texture(u32 width, u32 height, DXGI_FORMAT format, const void* data, u32 pitch)
	{
		D3D_TEXTURE2D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = width;
		desc.Height = height;
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Format = format;
		desc.SampleDesc.Count = 1;
		desc.Usage = D3D_USAGE_IMMUTABLE;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		D3D_SUBRESOURCE_DATA init;
		init.pSysMem = data;
		init.SysMemPitch = pitch;
		init.SysMemSlicePitch = 0;
		ID3DTexture2D* surf = nullptr;
		R_CHK(HW.pDevice->CreateTexture2D(&desc, &init, &surf));
		return surf;
	}

	u64 block_key(const Ivector3& b)
	{
		return (u64(u32(b.x) & 0x1FFFFF) << 42) | (u64(u32(b.y) & 0x1FFFFF) << 21) | u64(u32(b.z) & 0x1FFFFF);
	}

	u32 rows_for(u64 texels)
	{
		return _max(1u, u32((texels + CSgi::ROW - 1) / CSgi::ROW));
	}

	// A missing .ps or .vs is replaced by stub_default, a missing .cs asserts.
	const char* const SHADER_FILES[] = {
		"sgi_debug.ps", "sgi_debug_show.ps", "sgi_mark.ps", "sgi_sky_up.ps", "sgi_lightmap.ps",
		"sgi_lightmap.vs", "sgi_lightmap_mip.vs", "sgi_surface.cs", "sgi_depth.h", "sgi_lookup.h", "sgi_surface.h",
		"sgi_combine.h", "sgi_lookup_half.ps", "sgi_half.h", "sgi_mark_tris.vs", "sgi_mark_tris.ps",
	};

	// Why the renderer cannot run surface GI; empty when it can.
	xr_string renderer_problem()
	{
		if (RImplementation.o.dx10_msaa)
			return "off under MSAA";
		if (!RImplementation.Target || !RImplementation.Target->s_sgi)
			return "the sgi shader was not created";
		for (const char* name : SHADER_FILES)
		{
			string_path rel, fn;
			strconcat(sizeof(rel), rel, RImplementation.getShaderPath(), name);
			if (!FS.exist(fn, "$game_shaders$", rel))
				return xr_string("shaders\\") + rel + " is missing; SGI off";
		}
		return xr_string();
	}

	const u32 SUN_PATH_STEPS = 60; // per hour: a minute
	const float SUN_PATH_COS = .99985f; // 1 degree: further off the path the game time counts

	static_assert(lt_sgi_sun_hours == sgi::SUN_HOURS, "SgiRay::sun holds the stored sun hours");
}

float CSgi::AmbientLum()
{
	// As phase_combine's L_ambient.
	const CEnvDescriptorMixer& env = *g_pGamePersistent->Environment().CurrentEnv;
	const float k = ps_r2_sun_lumscale_amb + g_pGamePersistent->nv_shader_data.lum_factor;
	return k * (.3f * _max(env.ambient.x * 2.f, .001f) + .59f * _max(env.ambient.y * 2.f, .001f) +
	            .11f * _max(env.ambient.z * 2.f, .001f));
}

float CSgi::AmbientScale()
{
	return 1.f / _max(sgi::Encode(ps_r__sgi_ambient_open, ps_r__sgi_anchor, ps_r__sgi_gamma), 1e-3f);
}

CSgi::CSgi()
	: m_gpu_ready(false), m_gpu_bytes(0), m_colour_bytes(0), m_outdoor(nullptr), m_outdoor_index(u16(-1)), m_sky_up_next(0),
	  m_sky_up(-1.f), m_vertex_records(nullptr), m_vertex_records_srv(nullptr), m_vertex_count(0), m_vertex_on(false),
	  m_vertex_outdoor_on(false), m_vertex_outdoor_patches(false), m_texel_on(false), m_texel_cycling(false),
	  m_texel_next(0), m_plane_records(0), m_staging_hour(-1), m_staging_next(0), m_surface_cb(nullptr),
	  m_surface_blend(nullptr), m_surface_raster(nullptr), m_surface_depth(nullptr), m_saved_dsv(nullptr),
	  m_saved_viewports(0), m_surface_time(0), m_surface_hemi_scale(0.f), m_surface_sun_weight(0.f), m_surface_w0(0.f),
	  m_surface_w1(0.f), m_surface_h0(0), m_surface_h1(0), m_objects_surf(nullptr), m_objects_uploaded(0),
	  m_objects_refused(0), m_objects_peak(0), m_objects_refused_peak(0), m_tiles_surf(nullptr), m_tiles_w(0),
	  m_tiles_h(0), m_collapsed_vb(nullptr), m_collapsed_ib(nullptr), m_collapsed_first(0)
{
	m_point_build_ms = 0.f;
	m_colour_origin.set(0, 0, 0);
	m_colour_dims.set(0, 0, 0);
	for (u32 k = 0; k < 2; ++k)
	{
		m_plane[k] = nullptr;
		m_plane_srv[k] = nullptr;
		m_plane_hour[k] = -1;
	}
	for (ID3D11RenderTargetView*& v : m_saved_rtv)
		v = nullptr;
	m_block_origin.set(0, 0, 0);
	m_block_dims.set(0, 0, 0);
	for (u32 i = 0; i < SKY_UP_COPIES; ++i)
	{
		m_sky_up_staging[i] = nullptr;
		m_sky_up_written[i] = false;
	}
}

bool CSgi::RendererReady()
{
	const xr_string problem = renderer_problem();
	if (problem.empty())
		return true;
	Msg("! SGI: %s", problem.c_str());
	return false;
}

bool CSgi::WritableBuffers()
{
	return renderer_problem().empty();
}

bool CSgi::OpenLevelFiles(IReader*& level, IReader*& geom)
{
	level = geom = nullptr;
	string_path fn_level, fn_geom;
	if (!FS.exist(fn_level, "$level$", "level") || !FS.exist(fn_geom, "$level$", "level.geom"))
	{
		Msg("! SGI: level or level.geom not found");
		return false;
	}
	level = FS.r_open(fn_level);
	geom = FS.r_open(fn_geom);
	if (!level || !geom)
	{
		Msg("! SGI: cannot open %s or %s", fn_level, fn_geom);
		if (level)
			FS.r_close(level);
		if (geom)
			FS.r_close(geom);
		return false;
	}
	return true;
}

void CSgi::OnLevelLoad()
{
	m_data.Clear();
	m_tree_ranges.clear();
	m_level_cells.clear();
	m_level_cells_read = false;
	m_unmatched.clear();
	m_patches.clear();
	m_session_files.clear();
	m_same_cells.clear();
	m_tree_unmatched = m_tree_differ = m_tree_unlit = 0;
	m_shade_on = m_shade_uploaded = false;
	if (g_dedicated_server)
		return;
	string_path fn;
	if (!FS.exist(fn, "$level$", sgi::FileName(sgi::FILE_SCENE)) || !RendererReady())
		return;
	LoadClock clock;
	clock.step.Start();
	clock.total.Start();
	load_clock = &clock;
	struct ClockReset
	{
		~ClockReset() { load_clock = nullptr; }
	} clock_reset;
	if (!LoadData())
		return;
	for (u32 kind = 0; kind < sgi::FILE_KINDS; ++kind)
	{
		const xr_string sun_off = SunPathDeviation(kind);
		if (!sun_off.empty())
			Msg("! SGI: %s was baked for another sun path (environment\\sun_positions.ltx), off by more than "
			    "%.0f degree at %s; its baked sun is used as it is",
			    sgi::FileName(kind), sgi::SUN_PATH_TOLERANCE, sun_off.c_str());
	}
	ReportStale();
	load_mark("sun path");
	SetShade(ps_r__sgi_trees != 0);
	load_mark("tree shade");
	Msg("* SGI: %s: %u bricks, %llu samples, %llu vertices, %llu texels, %u baked boxes, lattice %.3f m", fn,
	    u32(m_data.bricks.size()), m_data.SampleCount(), m_data.VertexCount(), m_data.TexelCount(),
	    u32(m_data.boxes.size()), m_data.spacing);
	Upload();
	load_mark("upload buffers freed");
	Msg("* SGI: level load %u ms: %s", clock.total.GetElapsed_ms(), clock.text.c_str());
}

bool CSgi::LoadData()
{
	m_data.Clear();
	m_tree_ranges.clear();
	m_unmatched.clear();
	m_patches.clear();
	m_same_cells.clear();
	m_tree_unmatched = m_tree_differ = m_tree_unlit = 0;
	m_shade_on = false;
	if (!LoadFile(sgi::FILE_SCENE))
	{
		m_data.Clear();
		return false;
	}
	LoadFile(sgi::FILE_TREES);
	LoadFile(sgi::FILE_OPENINGS);
	if (!m_files_only && LoadFile(sgi::FILE_TRANSFER))
	{
		// Its lists index the scene's samples: on another scene it cannot apply.
		const sgi::Transfer& t = m_data.transfer;
		if (m_data.part[sgi::FILE_TRANSFER].scene_baked_at != m_data.Scene().baked_at ||
			t.samples != m_data.SampleCount() || t.brick_first.size() != m_data.bricks.size() + 1)
		{
			Msg("! SGI: %s was baked on another bake of %s; left out until r__sgi_bake_transfer",
			    sgi::FileName(sgi::FILE_TRANSFER), sgi::FileName(sgi::FILE_SCENE));
			m_data.Clear(sgi::FILE_TRANSFER);
		}
		else
			Msg("* SGI: %s: %u panels, %u nodes, %u links", sgi::FileName(sgi::FILE_TRANSFER), t.PanelCount(),
			    t.nodes, t.link_count);
	}

	load_mark("check transfer");
	if (!m_files_only && !m_outdoor)
		MarkIndoorVisuals();
	else if (!m_files_only)
		MapOpeningLight();
	load_mark("sectors");
	if (!MatchLevel())
	{
		m_data.Clear();
		return false;
	}
	load_mark("match");
	return true;
}

LPCSTR CSgi::SessionFile(LPCSTR name) const
{
	for (const xr_string& path : m_session_files)
	{
		LPCSTR slash = strrchr(path.c_str(), '\\');
		if (!xr_strcmp(slash ? slash + 1 : path.c_str(), name))
			return path.c_str();
	}
	return nullptr;
}

bool CSgi::LoadFile(u32 kind)
{
	string_path fn;
	if (LPCSTR session = SessionFile(sgi::FileName(kind)))
		xr_strcpy(fn, session);
	else if (!FS.exist(fn, "$level$", sgi::FileName(kind)))
		return false;
	IReader* r = FS.r_open(fn);
	if (!r)
	{
		Msg("! SGI: cannot open %s", fn);
		return false;
	}
	string64 stage;
	xr_sprintf(stage, "open %s", sgi::FileName(kind));
	load_mark(stage);
	const bool ok = m_data.Load(kind, *r, fn);
	xr_sprintf(stage, "parse %s", sgi::FileName(kind));
	load_mark(stage);
	FS.r_close(r);
	return ok;
}

void CSgi::ReportStale() const
{
	const sgi::Provenance& scene = m_data.Scene();
	for (u32 kind : {sgi::FILE_TREES, sgi::FILE_OPENINGS})
	{
		const sgi::Provenance& p = m_data.part[kind];
		if (p.present && scene.present && p.scene_baked_at != scene.baked_at)
			Msg("! SGI: %s was baked on another bake of %s; it applies as it is until %s", sgi::FileName(kind),
			    sgi::FileName(sgi::FILE_SCENE),
			    kind == sgi::FILE_TREES ? "r__sgi_bake_trees" : "r__sgi_bake_openings");
	}
	const sgi::Provenance& openings = m_data.part[sgi::FILE_OPENINGS];
	const sgi::Provenance& trees = m_data.part[sgi::FILE_TREES];
	if (!m_data.openings.empty() && openings.trees_baked_at != (trees.present ? trees.baked_at : 0))
		Msg("! SGI: %s was baked on another bake of %s; it applies as it is until r__sgi_bake_openings",
		    sgi::FileName(sgi::FILE_OPENINGS), sgi::FileName(sgi::FILE_TREES));
}

void CSgi::MarkIndoorVisuals()
{
	CSector* outdoor = nullptr;
	float largest = 0.f;
	m_outdoor_index = u16(-1);
	for (u32 i = 0; i < RImplementation.Sectors.size(); ++i)
	{
		CSector* S = (CSector*)RImplementation.Sectors[i];
		if (!S->root())
			continue;
		const float vol = S->root()->vis.box.getvolume();
		if (vol > largest)
		{
			largest = vol;
			outdoor = S;
			m_outdoor_index = u16(i);
		}
	}
	m_outdoor = outdoor;
	u32 sectors = 0, visuals = 0;
	xr_vector<dxRender_Visual*> stack;
	for (IRender_Sector* s : RImplementation.Sectors)
	{
		CSector* S = (CSector*)s;
		if (S == outdoor || !S->root())
			continue;
		sectors++;
		stack.assign(1, S->root());
		while (!stack.empty())
		{
			dxRender_Visual* v = stack.back();
			stack.pop_back();
			if (!v || v->sgi_indoor)
				continue;
			v->sgi_indoor = true;
			visuals++;
			if (xr_vector<IRenderVisual*>* children = v->get_children())
				for (IRenderVisual* c : *children)
					stack.push_back((dxRender_Visual*)c);
		}
	}
	Msg("* SGI: %u indoor sectors of %u, %u visuals marked", sectors, u32(RImplementation.Sectors.size()), visuals);
	BuildOpenings();
}

void CSgi::OnLevelUnload()
{
	ReleaseGpu();
	m_data.Clear();
	m_tree_ranges.clear();
	m_level_cells.clear();
	m_level_cells_read = false;
	m_unmatched.clear();
	m_patches.clear();
	m_same_cells.clear();
	m_tree_unmatched = m_tree_differ = m_tree_unlit = 0;
	m_shade_on = false;
	m_outdoor = nullptr;
	m_outdoor_index = u16(-1);
	m_openings.clear();
	m_sector_portals.clear();
	m_sun_path.clear();
	m_objects_peak = 0;
	m_objects_refused_peak = 0;
	for (u32 i = 0; i < SKY_UP_COPIES; ++i)
		m_sky_up_written[i] = false;
	m_sky_up = -1.f;
}

void CSgi::OnDestroy()
{
	ReleaseGpu();
	for (u32 i = 0; i < SKY_UP_COPIES; ++i)
	{
		_RELEASE(m_sky_up_staging[i]);
		m_sky_up_written[i] = false;
	}
	m_sky_up = -1.f;
	m_tex_blocks = ref_texture();
	m_tex_block_bricks = ref_texture();
	m_tex_points = ref_texture();
	m_tex_samples = ref_texture();
	m_tex_light = ref_texture();
	m_tex_sun = ref_texture();
	m_tex_lines = ref_texture();
	m_tex_colour_blocks = ref_texture();
	m_tex_colour_masks = ref_texture();
	m_tex_colour_entries = ref_texture();
	_RELEASE(m_objects_surf);
	m_tex_objects = ref_texture();
	_RELEASE(m_tiles_surf);
	m_tex_object_tiles = ref_texture();
	m_tiles_w = m_tiles_h = 0;
	m_objects_uploaded = 0;
	_RELEASE(m_surface_cb);
	_RELEASE(m_surface_blend);
	_RELEASE(m_surface_raster);
	_RELEASE(m_surface_depth);
	m_surface_cs = ref_cs();
	m_lightmap_vs = ref_vs();
	m_lightmap_mip_vs = ref_vs();
	m_lightmap_ps = ref_ps();
}

void CSgi::OnFrame()
{
	const bool shade = ps_r__sgi_trees != 0;
	if (m_gpu_ready && shade != m_shade_uploaded && (m_data.shade.Count() || m_data.shade_indoor.Count()) &&
	    !RImplementation.sgi_bake.Busy())
	{
		const u64 start = CPU::QPC();
		SetShade(shade);
		Upload();
		Msg("* SGI: tree shade %s, the records uploaded again in %.0f ms", shade ? "on" : "off",
		    1000.0 * double(CPU::QPC() - start) / double(CPU::qpc_freq));
	}
	UpdateSurfaces();
	UpdateTrees();
	UpdateDetails();
	UpdateBounce();
}

void CSgi::ReleaseGpu()
{
	ReleaseDetails();
	ReleaseTreePatches();
	ReleaseVertexPatches();
	ReleaseTexelPatches();
	ReleasePlanes();
	ReleaseColour();
	ReleaseBounce();
	m_gpu_ready = false;
	if (RImplementation.Target)
		RImplementation.Target->sgi_release_targets();
	m_gpu_bytes = 0;
	m_brick_index.clear();
	m_point_first.clear();
	ReleasePointIndex();
	m_colour_index.clear();
	m_colour_first.clear();
	m_canopy_index.clear();
	m_canopy_first.clear();
	if (m_tex_blocks)
	{
		m_tex_blocks->surface_set(nullptr);
		m_tex_block_bricks->surface_set(nullptr);
		m_tex_points->surface_set(nullptr);
		m_tex_samples->surface_set(nullptr);
		m_tex_light->surface_set(nullptr);
		m_tex_sun->surface_set(nullptr);
		m_tex_lines->surface_set(nullptr);
	}
}

bool CSgi::Upload()
{
	ReleaseGpu();
	m_shade_uploaded = m_shade_on;
	if (m_data.boxes.empty())
		return false;
	if (!m_outdoor)
		MarkIndoorVisuals();

	using namespace sgi;
	std::unordered_map<u64, u32> block_slot;
	xr_vector<Ivector3> blocks;
	xr_vector<u32> brick_block(m_data.bricks.size());
	// Without indoor samples (a level.sgi of outdoor surfaces only) a one-block table that holds none.
	Ivector3 lo = {0, 0, 0}, hi = {0, 0, 0};
	for (u32 i = 0; i < m_data.bricks.size(); ++i)
	{
		const Ivector3& c = m_data.bricks[i].coord;
		Ivector3 b;
		b.set(FloorDiv(c.x, BLOCK_DIM), FloorDiv(c.y, BLOCK_DIM), FloorDiv(c.z, BLOCK_DIM));
		auto it = block_slot.find(block_key(b));
		if (it == block_slot.end())
		{
			it = block_slot.emplace(block_key(b), u32(blocks.size())).first;
			if (blocks.empty())
				lo = hi = b;
			blocks.push_back(b);
			lo.set(_min(lo.x, b.x), _min(lo.y, b.y), _min(lo.z, b.z));
			hi.set(_max(hi.x, b.x), _max(hi.y, b.y), _max(hi.z, b.z));
		}
		brick_block[i] = it->second;
	}
	Ivector3 dims;
	dims.set(hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1);
	const int max_3d = D3D11_REQ_TEXTURE3D_U_V_OR_W_DIMENSION;
	if (dims.x > max_3d || dims.y > max_3d || dims.z > max_3d)
	{
		Msg("! SGI: block table %dx%dx%d exceeds the 3D texture limit %d; SGI off for this level", dims.x, dims.y, dims.z,
		    max_3d);
		return false;
	}
	const u64 sample_count = m_data.SampleCount();
	const u64 max_texels = u64(ROW) * D3D11_REQ_TEXTURE2D_U_OR_V_DIMENSION;
	if (sample_count >= (1ull << 24) || sample_count > max_texels || u64(m_data.bricks.size()) * BRICK_POINTS > max_texels)
	{
		Msg("! SGI: %llu samples in %u bricks cannot be uploaded; SGI off for this level", sample_count,
		    u32(m_data.bricks.size()));
		return false;
	}

	xr_vector<u32> table(size_t(dims.x) * dims.y * dims.z, 0);
	for (u32 s = 0; s < blocks.size(); ++s)
	{
		const Ivector3& b = blocks[s];
		table[(size_t(b.z - lo.z) * dims.y + size_t(b.y - lo.y)) * dims.x + size_t(b.x - lo.x)] = s + 1;
	}

	xr_vector<u32> block_bricks(size_t(rows_for(u64(blocks.size()) * BLOCK_BRICKS)) * ROW, 0);
	xr_vector<u32> points(size_t(rows_for(u64(m_data.bricks.size()) * BRICK_POINTS)) * ROW * 2, 0);
	const size_t sample_texels = size_t(rows_for(sample_count)) * ROW;
	xr_vector<u32> geometry(sample_texels * 4, 0);
	xr_vector<u32> light(sample_texels * 4, 0);
	xr_vector<u32> sun(sample_texels * 4, 0);
	xr_vector<u16> lines(sample_texels, 0);
	xr_vector<u32> texel_of(size_t(sample_count), 0);
	u32 first = 0, in_file = 0;
	for (u32 i = 0; i < m_data.bricks.size(); ++i)
	{
		const Brick& brick = m_data.bricks[i];
		const Ivector3& b = blocks[brick_block[i]];
		const int lx = brick.coord.x - b.x * int(BLOCK_DIM), ly = brick.coord.y - b.y * int(BLOCK_DIM),
		          lz = brick.coord.z - b.z * int(BLOCK_DIM);
		block_bricks[size_t(brick_block[i]) * BLOCK_BRICKS + size_t(lx + ly * BLOCK_DIM + lz * BLOCK_DIM * BLOCK_DIM)] = i + 1;
		const Sample* src = brick.samples.data();
		for (u32 p = 0; p < BRICK_POINTS; ++p)
		{
			const u32 n = brick.counts[p];
			u32 group[MAX_SAMPLES];
			u32 group_count[SAMPLE_GROUPS] = {};
			for (u32 k = 0; k < n; ++k)
				group_count[group[k] = sample_group(src[k].normal)]++;
			u32 groups = 0;
			for (u32 g = 0; g < SAMPLE_GROUPS; ++g)
				groups |= group_count[g] << (g * 5);
			u32* entry = &points[(size_t(i) * BRICK_POINTS + p) * 2];
			entry[0] = (first << 8) | (u32(brick.lost[p] & 7) << 5) | n;
			entry[1] = groups;
			for (u32 g = 0; g < SAMPLE_GROUPS; ++g)
				for (u32 k = 0; k < n; ++k)
				{
					if (group[k] != g)
						continue;
					const Sample& sample = src[k];
					sample_texel(sample, &geometry[size_t(first) * 4]);
					u32* l = &light[size_t(first) * 4];
					l[0] = sample.light[0];
					l[1] = sample.light[1];
					l[2] = sample.sun[0];
					l[3] = sample.sun[1];
					memcpy(&sun[size_t(first) * 4], sample.sun + 2, 4 * sizeof(u32));
					lines[first] = u16(sample.region >> 16);
					texel_of[in_file + k] = first;
					first++;
				}
			src += n;
			in_file += n;
		}
	}
	load_mark("pack samples");

	if (!m_tex_blocks)
	{
		m_tex_blocks.create(SGI_TEX_BLOCKS);
		m_tex_block_bricks.create(SGI_TEX_BLOCK_BRICKS);
		m_tex_points.create(SGI_TEX_POINTS);
		m_tex_samples.create(SGI_TEX_SAMPLES);
		m_tex_light.create(SGI_TEX_LIGHT);
		m_tex_sun.create(SGI_TEX_SUN);
		m_tex_lines.create(SGI_TEX_LINES);
	}

	ID3DTexture3D* blocks_surf = nullptr;
	{
		D3D_TEXTURE3D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = u32(dims.x);
		desc.Height = u32(dims.y);
		desc.Depth = u32(dims.z);
		desc.MipLevels = 1;
		desc.Format = DXGI_FORMAT_R32_UINT;
		desc.Usage = D3D_USAGE_IMMUTABLE;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		D3D_SUBRESOURCE_DATA data;
		data.pSysMem = table.data();
		data.SysMemPitch = desc.Width * sizeof(u32);
		data.SysMemSlicePitch = desc.Height * data.SysMemPitch;
		R_CHK(HW.pDevice->CreateTexture3D(&desc, &data, &blocks_surf));
	}
	ID3DTexture2D* block_bricks_surf = create_texture(ROW, u32(block_bricks.size() / ROW), DXGI_FORMAT_R32_UINT,
	                                                  block_bricks.data(), ROW * sizeof(u32));
	ID3DTexture2D* points_surf = create_texture(ROW, u32(points.size() / (ROW * 2)), DXGI_FORMAT_R32G32_UINT,
	                                            points.data(), ROW * 2 * sizeof(u32));
	ID3DTexture2D* samples_surf = create_texture(ROW, u32(sample_texels / ROW), DXGI_FORMAT_R32G32B32A32_UINT,
	                                             geometry.data(), ROW * 16);
	ID3DTexture2D* light_surf = create_texture(ROW, u32(sample_texels / ROW), DXGI_FORMAT_R32G32B32A32_UINT, light.data(),
	                                           ROW * 16);
	ID3DTexture2D* sun_surf = create_texture(ROW, u32(sample_texels / ROW), DXGI_FORMAT_R32G32B32A32_UINT, sun.data(),
	                                         ROW * 16);
	ID3DTexture2D* lines_surf =
		create_texture(ROW, u32(sample_texels / ROW), DXGI_FORMAT_R16_UINT, lines.data(), ROW * sizeof(u16));
	m_tex_blocks->surface_set(blocks_surf);
	m_tex_block_bricks->surface_set(block_bricks_surf);
	m_tex_points->surface_set(points_surf);
	m_tex_samples->surface_set(samples_surf);
	m_tex_light->surface_set(light_surf);
	m_tex_sun->surface_set(sun_surf);
	m_tex_lines->surface_set(lines_surf);
	_RELEASE(blocks_surf);
	_RELEASE(block_bricks_surf);
	_RELEASE(points_surf);
	_RELEASE(samples_surf);
	_RELEASE(light_surf);
	_RELEASE(sun_surf);
	_RELEASE(lines_surf);

	m_gpu_bytes = u64(table.size()) * 4 + u64(block_bricks.size()) * 4 + u64(points.size()) * 4 +
		u64(geometry.size()) * 4 + u64(light.size()) * 4 + u64(sun.size()) * 4 + u64(lines.size()) * 2;
	m_block_origin = lo;
	m_block_dims = dims;
	load_mark("upload samples");
	BuildCpuIndex();
	load_mark("cpu index");
	m_gpu_ready = true;
	if (RImplementation.Target)
		RImplementation.Target->sgi_create_targets();
	Msg("* SGI: uploaded %u blocks, %u bricks, %llu samples, %.1f MB", u32(blocks.size()), u32(m_data.bricks.size()),
	    sample_count, double(m_gpu_bytes) / 1048576.0);
	if (m_data.boxes.size() > SGI_BOXES)
		Msg("! SGI: %u baked boxes, the shaders take %u; outdoor texels in the others keep all of the ambient",
		    u32(m_data.boxes.size()), u32(SGI_BOXES));
	BuildVertexPatches();
	load_mark("vertex patches");
	BuildTexelPatches();
	load_mark("texel patches");
	BuildTreePatches();
	load_mark("tree patches");
	if (!BuildSurfaceGpu())
	{
		ReleaseVertexPatches();
		ReleaseTexelPatches();
	}
	load_mark("surface gpu");
	UploadColour();
	load_mark("colour");
	UploadBounce(texel_of);
	load_mark("transfer");
	BuildColourIndex();
	load_mark("colour index");
	BuildCanopyIndex();
	load_mark("canopy index");
	BuildPointIndex();
	load_mark("point index");
	return true;
}

bool CSgi::UploadColour()
{
	ReleaseColour();
	const sgi::ColourGrid& g = m_data.colour;
	if (g.cell <= 0.f || g.blocks.empty())
		return false;
	using namespace sgi;
	Ivector3 lo = g.blocks[0].coord, hi = lo;
	for (const ColourBlock& b : g.blocks)
	{
		lo.set(_min(lo.x, b.coord.x), _min(lo.y, b.coord.y), _min(lo.z, b.coord.z));
		hi.set(_max(hi.x, b.coord.x), _max(hi.y, b.coord.y), _max(hi.z, b.coord.z));
	}
	Ivector3 dims;
	dims.set(hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1);
	const int max_3d = D3D11_REQ_TEXTURE3D_U_V_OR_W_DIMENSION;
	const u64 max_texels = u64(ROW) * D3D11_REQ_TEXTURE2D_U_OR_V_DIMENSION;
	if (dims.x > max_3d || dims.y > max_3d || dims.z > max_3d || u64(g.blocks.size()) * COLOUR_AXES > max_texels ||
		u64(g.entries.size()) > max_texels)
	{
		Msg("! SGI: colour grid of %u blocks (%dx%dx%d) and %u entries cannot be uploaded; outdoor surfaces keep the "
		    "sky's colour", u32(g.blocks.size()), dims.x, dims.y, dims.z, u32(g.entries.size()));
		return false;
	}

	// Per block and axis (s_sgi_colour_masks): the mask's low and high words and the axis's first entry.
	xr_vector<u32> table(size_t(dims.x) * dims.y * dims.z, 0);
	xr_vector<u32> masks(size_t(rows_for(u64(g.blocks.size()) * COLOUR_AXES)) * ROW * 4, 0);
	u32 first = 0;
	for (u32 s = 0; s < g.blocks.size(); ++s)
	{
		const ColourBlock& b = g.blocks[s];
		table[(size_t(b.coord.z - lo.z) * dims.y + size_t(b.coord.y - lo.y)) * dims.x + size_t(b.coord.x - lo.x)] = s + 1;
		for (u32 a = 0; a < COLOUR_AXES; ++a)
		{
			u32* m = &masks[(size_t(s) * COLOUR_AXES + a) * 4];
			m[0] = u32(b.mask[a]);
			m[1] = u32(b.mask[a] >> 32);
			m[2] = first;
			first += BitCount(b.mask[a]);
		}
	}
	R_ASSERT(first == g.entries.size());
	xr_vector<u32> entries(size_t(rows_for(g.entries.size())) * ROW * 2, 0);
	memcpy(entries.data(), g.entries.data(), g.entries.size() * sizeof(ColourEntry));

	if (!m_tex_colour_blocks)
	{
		m_tex_colour_blocks.create(SGI_TEX_COLOUR_BLOCKS);
		m_tex_colour_masks.create(SGI_TEX_COLOUR_MASKS);
		m_tex_colour_entries.create(SGI_TEX_COLOUR_ENTRIES);
	}
	ID3DTexture3D* blocks_surf = nullptr;
	{
		D3D_TEXTURE3D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = u32(dims.x);
		desc.Height = u32(dims.y);
		desc.Depth = u32(dims.z);
		desc.MipLevels = 1;
		desc.Format = DXGI_FORMAT_R32_UINT;
		desc.Usage = D3D_USAGE_IMMUTABLE;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		D3D_SUBRESOURCE_DATA data;
		data.pSysMem = table.data();
		data.SysMemPitch = desc.Width * sizeof(u32);
		data.SysMemSlicePitch = desc.Height * data.SysMemPitch;
		R_CHK(HW.pDevice->CreateTexture3D(&desc, &data, &blocks_surf));
	}
	ID3DTexture2D* masks_surf = create_texture(ROW, u32(masks.size() / (ROW * 4)), DXGI_FORMAT_R32G32B32A32_UINT,
	                                           masks.data(), ROW * 16);
	ID3DTexture2D* entries_surf = create_texture(ROW, u32(entries.size() / (ROW * 2)), DXGI_FORMAT_R32G32_UINT,
	                                             entries.data(), ROW * 8);
	m_tex_colour_blocks->surface_set(blocks_surf);
	m_tex_colour_masks->surface_set(masks_surf);
	m_tex_colour_entries->surface_set(entries_surf);
	_RELEASE(blocks_surf);
	_RELEASE(masks_surf);
	_RELEASE(entries_surf);
	m_colour_origin = lo;
	m_colour_dims = dims;
	m_colour_bytes = u64(table.size()) * 4 + u64(masks.size()) * 4 + u64(entries.size()) * 4;
	Msg("* SGI: uploaded the colour grid: %u blocks, %u entries, cell %.1f m, %.1f MB", u32(g.blocks.size()),
	    u32(g.entries.size()), g.cell, double(m_colour_bytes) / 1048576.0);
	return true;
}

void CSgi::ReleaseColour()
{
	m_colour_origin.set(0, 0, 0);
	m_colour_dims.set(0, 0, 0);
	m_colour_bytes = 0;
	if (m_tex_colour_blocks)
	{
		m_tex_colour_blocks->surface_set(nullptr);
		m_tex_colour_masks->surface_set(nullptr);
		m_tex_colour_entries->surface_set(nullptr);
	}
}

void CSgi::SetPassConstants() const
{
	// sgi_encode.w: sun bounce per unit sky visibility, before the shaders' division by sgi_sky_up().
	const float hemi_scale = HemiScale();
	RCache.set_c("sgi_encode", hemi_scale, ps_r__sgi_anchor, 1.f / ps_r__sgi_gamma, SunBounceScale());
	// The baked boxes bound where SGI_MARK_TEXEL pixels carry the baked hemi; past SGI_BOXES the rest are left out.
	u32 boxes = 0;
	if (OutdoorOn())
	{
		const float B = float(sgi::BRICK_DIM) * m_data.spacing;
		for (const sgi::BrickRange& r : m_data.boxes)
		{
			if (boxes == SGI_BOXES)
				break;
			RCache.set_ca("sgi_boxes", boxes * 2, float(r.lo.x) * B, float(r.lo.y) * B, float(r.lo.z) * B, 0.f);
			RCache.set_ca("sgi_boxes", boxes * 2 + 1, float(r.hi.x + 1) * B, float(r.hi.y + 1) * B, float(r.hi.z + 1) * B, 0.f);
			boxes++;
		}
	}
	RCache.set_c("sgi_apply", AmbientScale(), ps_r__sgi_colour, float(boxes), ps_r__sgi_colour_vanilla ? 1.f : 0.f);
	RCache.set_c("sgi_objects", float(m_objects_uploaded), 0.f, 0.f, 0.f);
	u32 h0, h1;
	float w0, w1;
	SunHours(h0, h1, w0, w1);
	RCache.set_c("sgi_sun_hours", float(h0), float(h1), w0, w1);
	RCache.set_c("sgi_encoding", m_data.Scene().encoding.sun_stops, m_data.Scene().encoding.colour_range, 0.f, 0.f);
	RCache.set_c("sgi_sky", _max(m_sky_up, 0.f), BounceSky() - _max(m_sky_up, 0.f), 0.f, 0.f);
	RCache.set_c("sgi_shoulder_knee", ps_r__sgi_hemi_knee, 0.f, 0.f, 0.f);
	const bool lit = BounceLit();
	RCache.set_c("sgi_bounce", lit ? BounceScale() : 0.f, m_data.transfer.column, ps_r__sgi_lights_gamma,
	             lit ? BounceOutdoor() : 0.f);

	const bool colour = m_gpu_ready && m_colour_dims.x > 0;
	RCache.set_c("sgi_colour_grid", float(m_colour_origin.x), float(m_colour_origin.y), float(m_colour_origin.z),
	             colour ? m_data.colour.cell : 0.f);
	RCache.set_c("sgi_colour_dims", float(m_colour_dims.x), float(m_colour_dims.y), float(m_colour_dims.z), 0.f);
	if (!m_gpu_ready)
	{
		RCache.set_c("sgi_grid", 0.f, 0.f, 0.f, 0.f);
		RCache.set_c("sgi_grid_dims", 0.f, 0.f, 0.f, 0.f);
		return;
	}
	RCache.set_c("sgi_grid", float(m_block_origin.x), float(m_block_origin.y), float(m_block_origin.z), m_data.spacing);
	RCache.set_c("sgi_grid_dims", float(m_block_dims.x), float(m_block_dims.y), float(m_block_dims.z), 0.f);
}

void CSgi::BuildCpuIndex()
{
	m_brick_index.clear();
	m_point_first.assign(m_data.bricks.size() * sgi::BRICK_POINTS, 0);
	for (u32 i = 0; i < m_data.bricks.size(); ++i)
	{
		const sgi::Brick& brick = m_data.bricks[i];
		m_brick_index.emplace(block_key(brick.coord), i);
		u32 first = 0;
		for (u32 p = 0; p < sgi::BRICK_POINTS; ++p)
		{
			m_point_first[size_t(i) * sgi::BRICK_POINTS + p] = first;
			first += brick.counts[p];
		}
	}
}

bool CSgi::ToSun(Fvector& to_sun) const
{
	const light* sun = (const light*)RImplementation.Lights.sun_adapted._get();
	if (!sun)
		return false;
	to_sun.set(sun->direction).invert().normalize_safe();
	return true;
}

xr_string CSgi::SunPathDeviation(u32 kind) const
{
	const sgi::Provenance& p = m_data.part[kind];
	if (!p.present || !p.sun_known || !g_pGamePersistent)
		return xr_string();
	return sgi::SunPathDeviation(p.sun_hp, g_pGamePersistent->Environment().sun_hp);
}

void CSgi::SunHours(u32& h0, u32& h1, float& w0, float& w1) const
{
	sgi::SunHours(SunHour(), h0, h1, w0, w1);
}

float CSgi::SunHour() const
{
	if (!g_pGamePersistent)
		return 0.f;
	CEnvironment& env = g_pGamePersistent->Environment();
	float hour = env.GetGameTime() / (DAY_LENGTH / 24.f);
	if (m_sun_path.empty())
	{
		const u32 count = 24 * SUN_PATH_STEPS;
		m_sun_path.resize(count);
		for (u32 i = 0; i < count; ++i)
		{
			const u32 h = i / SUN_PATH_STEPS;
			const float f = float(i % SUN_PATH_STEPS) / float(SUN_PATH_STEPS);
			const Fvector2& a = env.sun_hp[h];
			const Fvector2& b = env.sun_hp[h == 23 ? 0 : h + 1];
			m_sun_path[i].setHP(deg2rad(_lerp(a.x, b.x, f)), deg2rad(_lerp(a.y, b.y, f)));
			m_sun_path[i].invert().normalize_safe();
		}
	}
	if (env.CurrentEnv)
	{
		Fvector to_sun;
		to_sun.set(env.CurrentEnv->sun_dir).invert().normalize_safe();
		float best = SUN_PATH_COS;
		u32 best_i = u32(-1);
		for (u32 i = 0; i < m_sun_path.size(); ++i)
		{
			const float d = m_sun_path[i].dotproduct(to_sun);
			if (d > best)
			{
				best = d;
				best_i = i;
			}
		}
		if (best_i != u32(-1))
			hour = float(best_i) / float(SUN_PATH_STEPS);
	}
	return hour;
}

bool CSgi::PointSamples(const Ivector3& l, const sgi::Brick*& brick, u32& first, u32& count) const
{
	using namespace sgi;
	const Ivector3 b = {FloorDiv(l.x, BRICK_DIM), FloorDiv(l.y, BRICK_DIM), FloorDiv(l.z, BRICK_DIM)};
	auto it = m_brick_index.find(block_key(b));
	if (it == m_brick_index.end())
		return false;
	brick = &m_data.bricks[it->second];
	const u32 local = u32(l.x - b.x * int(BRICK_DIM)) + u32(l.y - b.y * int(BRICK_DIM)) * BRICK_DIM +
		u32(l.z - b.z * int(BRICK_DIM)) * BRICK_DIM * BRICK_DIM;
	first = m_point_first[size_t(it->second) * BRICK_POINTS + local];
	count = brick->counts[local];
	return true;
}

float CSgi::SunBounceWeight() const
{
	Fvector to_sun;
	if (!ToSun(to_sun) || m_sky_up <= 0.f)
		return 0.f;
	// As sgi_visibility in shaders/r3/sgi_lookup.h.
	const float horizon = clampr((to_sun.y + .05f) / .1f, 0.f, 1.f);
	return SunBounceScale() / BounceSky() * horizon * horizon * (3.f - 2.f * horizon);
}

float CSgi::BounceSky() const
{
	return _max(m_sky_up, 0.f) + AmbientLum() / _max(HemiScale(), 1e-3f);
}

float CSgi::SunBounceScale() const
{
	const light* sun = (const light*)RImplementation.Lights.sun_adapted._get();
	const float sun_lum = sun ? .3f * sun->color.r + .59f * sun->color.g + .11f * sun->color.b : 0.f;
	return SunBounce() * sun_lum / _max(HemiScale(), 1e-3f);
}

float CSgi::Hemi(float V) const { return sgi::Shoulder(HemiRaw(V), ps_r__sgi_hemi_knee); }

float CSgi::HemiRaw(float V) const { return HemiScale() * sgi::Encode(V, ps_r__sgi_anchor, ps_r__sgi_gamma); }

void CSgi::ReadSkyUp(ID3DTexture2D* source)
{
	if (!m_sky_up_staging[0])
	{
		D3D_TEXTURE2D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = 1;
		desc.Height = 1;
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Format = DXGI_FORMAT_R32_FLOAT;
		desc.SampleDesc.Count = 1;
		desc.Usage = D3D_USAGE_STAGING;
		desc.CPUAccessFlags = D3D_CPU_ACCESS_READ;
		for (u32 i = 0; i < SKY_UP_COPIES; ++i)
			R_CHK(HW.pDevice->CreateTexture2D(&desc, nullptr, &m_sky_up_staging[i]));
	}
	const u32 write = m_sky_up_next;
	HW.pContext->CopyResource(m_sky_up_staging[write], source);
	m_sky_up_written[write] = true;
	m_sky_up_next = (write + 1) % SKY_UP_COPIES;
	// The oldest copy: written SKY_UP_COPIES - 1 frames ago.
	const u32 read = m_sky_up_next;
	if (!m_sky_up_written[read])
		return;
	D3D11_MAPPED_SUBRESOURCE mapped;
	if (SUCCEEDED(HW.pContext->Map(m_sky_up_staging[read], 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped)))
	{
		m_sky_up = *(const float*)mapped.pData;
		HW.pContext->Unmap(m_sky_up_staging[read], 0);
	}
}
