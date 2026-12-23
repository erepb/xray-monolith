#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <thread>
#include <unordered_map>

#include "sgi_format.h"
#include "sgi_bake_format.h"
#include "sgi_geometry.h"
#include "sgi_bake_rays.h"

// The offline surface GI bake (r__sgi_bake, r__sgi_probe).
namespace sgi
{
	// A hit matches a sample whose normal is within this cosine of the hit's and whose plane is within this distance
	// (metres) beyond its slab.
	const float LOOKUP_COS = .9f;
	const float LOOKUP_TOLERANCE = .02f;
	const u32 MAX_TREE_SKIPS = 256; // tree-type triangles a ray of an outdoor scene record passes at most

	// A lattice point's place in its brick, x fastest.
	inline u32 LocalPoint(int lx, int ly, int lz, int bx, int by, int bz)
	{
		return u32(lx - bx * int(BRICK_DIM)) + u32(ly - by * int(BRICK_DIM)) * BRICK_DIM +
			u32(lz - bz * int(BRICK_DIM)) * BRICK_DIM * BRICK_DIM;
	}

	// Mean linear luminance (.3/.59/.11 of the 0..1 texel values as the engine shades them, ^ COLOUR_GAMMA) of a DDS
	// file's first mip at most 1024 texels on a side, and the chroma of the mean linear colour; with alpha_tested
	// weighted by alpha, at the next larger mip while one has none. BC1-BC3 and 32-bit RGB(A). False with error set, or
	// with error null when alpha_tested and every texel is transparent.
	bool TextureAlbedo(IReader* file, bool alpha_tested, float& albedo, Fvector& chroma, LPCSTR& error);
	// The 8-bit RGBA texels (R first) of the level TextureAlbedo reads; srgb set for an sRGB format.
	bool TextureRgba8(IReader* file, u32& width, u32& height, xr_vector<u8>& rgba, bool& srgb, LPCSTR& error);
	// A texel channel (0..255) as TextureAlbedo takes it: linear, the shader's value ^ COLOUR_GAMMA.
	float TexelLinear(float c, bool srgb);
	// The world direction of the view ray through the back buffer pixel x, y (0 0 top left; a full-size screenshot's).
	Fvector ViewRay(float x, float y);
	// dir: through the screen pixel args "x y", or the camera's direction for no args; false for other args.
	bool ViewRayArgs(LPCSTR args, Fvector& dir);
	// The mip TextureAlbedo starts at, for other loaders.
	u32 AlbedoMip(u32 width, u32 height, u32 mips);
	// TextureAlbedo's mean over 8-bit RGBA texels (R first, pitch in bytes); false when no texel has weight.
	bool AlbedoRgba8(const u8* texels, u32 width, u32 height, u32 pitch, bool alpha_tested, bool srgb, float& albedo,
	                 Fvector& chroma);
	// The bake's alpha mask decoder reads the DDS file's format (BC1-BC3, 32-bit with alpha).
	bool AlphaReadable(IReader* file);

	// Bake-only data of a sample.
	struct BakeSample
	{
		Fvector p; // bake point, lifted off the surface
		Fvector n; // normal of the triangle under p
		Fvector pn; // patch plane normal
		float pd; // patch plane: dot(pn, x) = pd
		float below;
		float above;
		u32 axis = 0; // SampleAxis of the packed patch normal
		u32 region = REGION_FULL; // Sample::region
		bool hidden = false; // inside geometry (a patch: every candidate; a texel: its first): stays dark, traces no rays
	};

	// A bake's data.
	struct BakeResult
	{
		Data data;

		void Clear();
	};

	// The scene records of d within boxes as Merge takes them, as a patch: boxes, d's lattice spacing, records,
	// colour grid entries and geometry cells; the provenance left empty.
	void ExtractPatch(const Data& d, const xr_vector<BrickRange>& boxes, Data& out);

	// From the level file: per visual of its list, 1 when it lies in a sector other than the outdoor one (the sector
	// whose root is largest, as the renderer's sun and rain culling takes it); the sector count and the outdoor one's
	// index (u32(-1) for none). False with a "!" line.
	bool IndoorVisuals(IReader* level, xr_vector<u8>& indoor, u32& sectors, u32& outdoor);

	struct BakeInputs;
	// The parameters of in that a file of kind records (BakeParams).
	void BakeParamsOf(const BakeInputs& in, u32 kind, BakeParams& out);
	// in's parameters of kind set to those p records; the name of one p lacks, else null (in then unchanged).
	LPCSTR ForceBakeParams(const BakeParams& p, u32 kind, BakeInputs& in);

	struct CanopyCell
	{
		Ivector3 cell; // in cells
		u32 entry; // as CanopyGrid::entries
	};
	// The canopy grid of cells of `cell` metres holding cells, at most one per cell; sorts cells.
	void BuildCanopyGrid(float cell, xr_vector<CanopyCell>& cells, CanopyGrid& out);
	void CanopyCells(const CanopyGrid& g, xr_vector<CanopyCell>& out);

	// Opened on the main thread and closed there after the bake; the baker only reads their memory.
	struct BakeFiles
	{
		IReader* level_file = nullptr;
		IReader* geom_file = nullptr;
		xr_vector<std::pair<shared_str, IReader*>> textures; // base textures of the alpha-tested shaders
		xr_vector<std::pair<shared_str, IReader*>> lightmaps; // hemi lightmaps (lmap#N_2): vanilla hemi in alpha
		xr_vector<u8> lightmap_base_uv; // per lightmap: 1 for a terrain colour map, read at the base UV (TEXCOORD0)

		BakeFiles() = default;
		BakeFiles(const BakeFiles&) = delete;
		BakeFiles& operator=(const BakeFiles&) = delete;
		BakeFiles(BakeFiles&& other) noexcept
			: level_file(other.level_file), geom_file(other.geom_file), textures(std::move(other.textures)),
			  lightmaps(std::move(other.lightmaps)), lightmap_base_uv(std::move(other.lightmap_base_uv))
		{
			other.level_file = nullptr;
			other.geom_file = nullptr;
			other.textures.clear();
			other.lightmaps.clear();
			other.lightmap_base_uv.clear();
		}
		BakeFiles& operator=(BakeFiles&& other) noexcept
		{
			if (this != &other)
			{
				Close();
				level_file = other.level_file;
				geom_file = other.geom_file;
				textures = std::move(other.textures);
				lightmaps = std::move(other.lightmaps);
				lightmap_base_uv = std::move(other.lightmap_base_uv);
				other.level_file = nullptr;
				other.geom_file = nullptr;
				other.textures.clear();
				other.lightmaps.clear();
				other.lightmap_base_uv.clear();
			}
			return *this;
		}
		~BakeFiles() { Close(); }
		void Close();
		// The readers closed and their names kept; the level file's only when keep_level is false.
		void CloseReaders(bool keep_level);
	};

	struct BakeInputs : BakeFiles
	{
		shared_str level;
		xr_vector<u8> shader_class; // per level shader id
		xr_vector<u8> shader_no_samples; // per level shader id: occluder only (trees that move in the wind)
		xr_vector<int> shader_texture; // per level shader id: index into textures for alpha-tested shaders, else -1
		xr_vector<int> shader_lightmap; // per level shader id: index into lightmaps for lightmapped shaders, else -1
		xr_vector<float> shader_albedo; // per level shader id: TextureAlbedo of its base texture, < 0 unknown (albedo)
		xr_vector<Fvector> shader_chroma; // per level shader id: its chroma, white where shader_albedo is unknown
		xr_vector<shared_str> shader_names;
		// A terrain shader's (B_BmmD) albedo as it draws it, 2 x base x the mask's mix of its four detail textures:
		// linear RGB per texel of the base texture's level TextureAlbedo reads, at the base UV.
		struct TerrainAlbedo
		{
			u32 width = 0, height = 0;
			xr_vector<Fvector> rgb;
		};
		xr_vector<TerrainAlbedo> terrain;
		xr_vector<int> shader_terrain; // per level shader id: index into terrain, -1 for none
		// FILE_SCENE: lattice samples and surfaces (whole level or boxes); FILE_TREES: every tree-type placement and
		// the canopy grid, whole level, every hit read from frozen; FILE_OPENINGS: the light through every portal side
		// into an indoor sector, every hit read from frozen with its tree shade (frozen's shade grids).
		u32 kind = FILE_SCENE;
		bool whole_level = true;
		xr_vector<Fbox> boxes; // requested in metres, unless whole_level; may overlap
		bool probe = false; // only build the ray model and log what rays from the surface along probe_dir hit
		Fvector probe_origin;
		Fvector probe_dir;
		// r__sgi_bake_trace: log the light passes' rays of the samples nearest trace_point, or with trace_view nearest the
		// surface the ray from trace_point along trace_dir hits.
		bool trace = false;
		bool trace_view = false;
		Fvector trace_point;
		Fvector trace_dir;
		float spacing = 0.f;
		u32 rays = 0;
		u32 bounces = 0;
		float albedo = 0.f; // for shaders whose base texture could not be read
		u32 filter = 0; // smoothing radius in lattice steps, 0 off
		float leaf_pass = 0.f; // chance a ray passes an opaque texel of a wind-moved tree's alpha-tested triangle
		float reach = 0.f; // whole-level scene bakes: metres light rays meet geometry, a coarse scene past it; 0 all
		// A site lit apart gets no lattice zone under this many stops apart in ambient (ZoneStops); 0 the test off.
		float zone_stops = 0.f;
		float portal_grid = 0.f; // share of a sample's rays on probing grids over the windows it sees
		float portal_rays = 0.f; // share of a sample's rays aimed at those windows in quadtree rounds
		u32 scene_trees = 0; // validation only: a scene bake's records keep the tree-type occluders
		// A scene bake's indoor records pass the tree-type occluders as its outdoor ones do; 0 when forced from a file
		// baked before that.
		u32 indoor_bare = 0;
		u32 seed = 0; // validation only: another random sequence for the light passes' rays per value
		// Validation only: a tree bake's shade points read each hit's stored light times this grid's factors there
		// as its light with the trees, and take the with / without difference on every ray.
		ShadeGrid shade_oracle;
		u32 shade_patches = 1; // tree bakes: the shade from Baker::ShadePatches, 0 from ShadeFlood
		u32 transfer_rays = 0; // transfer bakes: rays per node
		u32 transfer_links = 0; // and the panels a node keeps links to at most
		u32 transfer_bounces = 0; // bounces its links hold, 1 the first alone
		u32 opening_rays = 0; // opening bakes: rays per portal side
		// ShadePatches: the weight of a patch's in-plane neighbours when its factor is formed, 0 none.
		float shade_filter = .5f;
		// Tree bakes: the trees' change of the outdoor records' light is flooded on from where it changes their hemi,
		// shade_scale * Encode(V, shade_anchor, shade_gamma), by shade_contrast of it or more (Baker::ShadeFlood).
		float shade_contrast = .02f;
		float shade_scale = 1.f;
		float shade_anchor = 1.f;
		float shade_gamma = 1.f;
		// How the runtime draws outdoor ambient from baked light (r__sgi_hemi_scale, r__sgi_anchor, r__sgi_gamma,
		// r__sgi_hemi_knee, r__sgi_ambient_open, r__sgi_ambient while r__sgi_bounce): ZoneStops.
		struct Ambient
		{
			float scale = 1.f, anchor = 1.f, gamma = 1.f, knee = 1.f, open = 1.f, cut = 0.f;
		} ambient;
		float game_hour = 0.f; // hour of the drawn sun when the bake or probe started (CSgi::SunHour), 0..24
		bool sun_known = false;
		Fvector2 sun_hp[24]; // CEnvironment::sun_hp: per whole hour, degrees for Fvector::setHP of the sun's direction
		u32 threads = 1;
		xr_vector<VisualKey> visual_keys; // per visual of the level file: the keys its records carry
		xr_vector<u64> tree_keys; // per visual of the level file: TreeKeys
		xr_vector<TreeRange> tree_ranges; // per visual of the level file: TreeKeys' ranges
		xr_vector<TreePlace> tree_places; // per visual of the level file: TreeKeys' places
		xr_vector<u64> lightmap_key; // per lightmap: MapKey::key
		xr_vector<Fbox> lightmap_bounds; // per lightmap: MapKey::bounds
		xr_vector<GeomCell> cells; // GeometryCells of the whole level at GEOM_CELL
		// Box, tree and opening bakes: the loaded data, unchanged until the bake ends (CSgiBake::Finish); hits outside
		// the baked range (a tree or opening bake's: every hit) read its scene light.
		const Data* frozen = nullptr;
	};

	const u32 SPIKE_LIST = 8; // BakeStats::spike_top entries

	// A bake point's ray spike in the last light pass (Baker::SpikeStats): one ray carrying a large share of its light.
	struct BakeSpike
	{
		Fvector p, n; // the bake point and its normal
		Fvector dir; // the ray's direction
		LPCSTR kind; // Baker::SampleKind
		u32 sample;
		u32 tri; // the triangle the ray hit, u32(-1) for the sky
		u32 source; // SPIKE_PILOT, SPIKE_MAIN or SPIKE_WINDOW
		bool sun; // the daily sun's spike, else the light E's
		float ray; // the ray's part of the light, as E / pi or as the daily sun / SUN_HOURS
		float light; // the light before the smoothing, on that scale
		float smoothed; // and after it
	};

	struct BakeStats
	{
		u32 visuals_read[4]; // normal, progressive, tree, progressive tree
		u32 visuals_other; // hierarchies, LODs and other types
		u32 visuals_broken;
		u32 tris_class[3]; // by SHADER_*
		u32 tris_degenerate;
		u32 tris_flipped; // winding disagreed with the vertex normals
		u32 tris_shell; // turned: the inside of a thin inverted shell (FindShells)
		u32 shell_vertex_normals; // vertex-lit vertex normals turned with them
		u32 tris_debris;
		u32 tris_debris_twin; // of those, debris only through the back of a two-sided base taken as its twin's front
		u32 tris_no_samples;
		u32 tris_aref_no_uv; // alpha-tested without usable texture coordinates or texture: block fully
		u32 tris_outdoor; // in the outdoor sector or in none, not tris_collapsed: no samples
		u32 tris_collapsed; // outdoor, lightmapped on a collapsed chart: meshed per visual (PlaceCollapsed)
		u32 collapsed_visuals; // visuals of the bake with such triangles
		u32 collapsed_source_tris; // their collapsed triangles
		float area_collapsed; // their surface, m2
		u64 collapsed_vertices; // vertices of the refined meshes, one bake point each
		u64 collapsed_tris; // triangles of the refined meshes
		u64 collapsed_hidden; // mesh vertices inside geometry
		u64 collapsed_filled; // of those, given their lit neighbours' light
		u64 collapsed_tris_dropped; // triangles with a vertex no light reached: left out
		u64 colour_points; // lit outdoor bake points (texels, outdoor vertices, collapsed chart vertices) in the colour grid
		u32 colour_cells; // its cells and axes with an entry
		u32 colour_blocks;
		u32 colour_albedo; // of those, the cells with an albedo
		u64 colour_checked; // lit lightmap texels with a colour grid entry (COLOUR_OFF)
		u64 colour_sun_checked; // of those, with sun bounce
		u64 colour_off_sky[3]; // texels whose sky light's chroma is off by more than each COLOUR_OFF
		u64 colour_off_sun[3]; // the same for the sun bounce's
		u32 canopy_cells; // canopy grid cells with an entry
		u32 canopy_enclosed; // canopy cells left out: too few directions free of other geometry
		u32 canopy_shaded; // canopy cells whose sky is less than CANOPY_SHADED through crowns, as a mean over the hemisphere
		u64 canopy_rays;
		u32 sectors;
		u32 sector_outdoor;
		u32 tris_model;
		u64 model_bytes;
		u32 textures_read;
		u32 textures_failed;
		u64 texture_bytes;
		u32 lightmaps_read;
		u32 lightmaps_failed;
		u32 vertex_visuals; // vertex-lit indoor visuals in the box, lit per vertex
		u64 vertices; // their vertices
		u64 vertices_hidden; // of those, inside geometry: given their visual's mean
		u32 vertex_visuals_hidden; // visuals whose every vertex was hidden: vanilla kept
		u32 outdoor_vertex_visuals; // vertex-lit outdoor visuals with vertices in the box
		u64 outdoor_vertices; // their vertices in the box
		u64 outdoor_vertices_hidden; // of those, inside geometry: vanilla kept
		// Ring bake points (Baker::Ring), [0] vertex-lit visuals, [1] collapsed chart meshes, [2] solid tree-type
		// models (ModelBytes): points lit from origins over their ring, their origins and the valid ones, points with no
		// valid origin (hidden), points whose own vertex point lies inside geometry but whose ring has a valid origin; weld
		// copies taking another point's light.
		u64 ring_points[3];
		u64 ring_origins[3];
		u64 ring_origins_valid[3];
		u64 ring_hidden[3];
		u64 ring_rescued[3];
		u64 ring_copies[3];
		u32 tree_visuals; // tree placements (PlaceTrees)
		// ShadeFlood: the frozen scene's lit outdoor records, and of them lattice zone samples; its bake points, those
		// inside geometry with the trees and of them those open without (covered); cells tested and kept; cell axes
		// tested and kept, and the tested ones by their largest relative change of the hemi in SHADE_HIST_EDGES bins;
		// its waves; its rays traced again without the trees; its time.
		u64 shade_records, shade_zone_records, shade_points, shade_hidden, shade_covered;
		u32 shade_cells_tested, shade_cells_kept, shade_axes_tested, shade_axes_kept;
		u32 shade_hist[8];
		u32 shade_waves;
		u64 shade_retraced;
		u32 ms_shade;
		u64 tree_points; // their bake points
		u64 tree_points_hidden; // of those, inside geometry
		u32 tree_visuals_hidden; // placements whose every point was hidden: vanilla kept
		u32 model_ranges; // solid tree-type models given bytes (ModelBytes)
		u64 model_vertices; // their vertices
		u32 model_failed; // solid models left with vanilla bytes: fewer than 2 triangles or 4 vertices in their placement
		u32 model_placements; // placements of those models: their hemi bytes the model's
		u64 model_vanilla; // vertices of those models keeping vanilla's byte: no normal, or no valid ring origin
		u32 twin_tris; // triangles on the same points as another of their class facing the other way (FindTwins)
		u64 texels_tested; // outdoor lightmap texels in the box (PlaceTexels)
		u64 texels_strip; // of those, with strip points only
		u64 texels_collapsed; // of those, with collapsed points only
		u32 texel_tris_missed; // outdoor triangles in the box with no texel (OutdoorTexels' TexelMisses)
		float texel_missed_area;
		u32 texel_missed_texels;
		u32 texel_missed_unbaked;
		u32 texel_uv_outside; // TexelMisses::uv_outside
		u32 texel_twins_dropped; // TexelMisses::twins_dropped
		u64 texels_moved; // baked at a later candidate, the first inside geometry
		u64 texels_filled; // every candidate inside geometry: the light of a baked texel nearby (FILL_REACH)
		u64 texels_hidden; // every candidate inside geometry and no baked texel nearby: unbaked
		u64 texels_split; // baked texels with candidates past an occluder from the bake point: a far side lit too
		u64 zone_sites_split; // lattice zone sites (ZoneSite): split texels,
		u64 zone_sites_pair; // neighbouring baked texels with an occluder between their bake points,
		u64 zone_sites_mesh; // collapsed chart mesh edges with an occluder between their ends
		u64 zone_sites_apart; // of all those, lit apart (ZONE_LIGHT_*) after the detection pass: bricks around them
		// no zone from the detection pass (not lit apart, or faint), lit apart zone_stops or more after the last pass
		u64 zone_sites_missed;
		u64 zone_sites_faint; // lit apart after the detection pass, under zone_stops in the drawn ambient: no zone
		u64 zone_sites_pocket; // the others lit apart on terrain with a bake point InPocket: no zone
		u32 zone_bricks; // bricks PlaceZones added
		u32 zone_bricks_indoor; // bricks around those texels that the indoor surfaces had already
		u64 zone_samples; // the samples of the added bricks
		u32 texel_maps; // lightmaps with baked texels
		float vertex_edge_max; // longest triangle edge of the vertex-lit indoor visuals, metres
		u64 bricks_total;
		u32 bricks_stored;
		u64 points_surface; // lattice points with a surface in their support
		u64 patches;
		u64 samples;
		u64 hidden; // stored as hidden samples
		u64 overflow;
		u64 moved; // baked at a later bake point candidate
		u64 split; // patches that a wall splits into several samples
		u64 split_extra; // the samples those add
		u64 split_hidden; // parts of split patches dropped inside geometry
		u64 split_crossed; // their bake point candidates past an occluder from their cell's link point, passed over
		u64 sealed_passed; // samples' bake point candidates sealed under a surface facing them, passed over for a later one
		u32 portals_exterior; // between the outdoor sector and another
		u64 filter_links; // neighbour pairs the smoothing averages over, brick samples
		u64 filter_texel_links; // the same, outdoor lightmap texels
		u64 filter_texels; // texel bake points the smoothing ran over
		u64 filter_texels_wide; // of those, with a radius widened to TEXEL_SPAN texels
		u64 filter_collapsed; // collapsed chart mesh vertex bake points the smoothing ran over
		u64 filter_collapsed_links; // their neighbours
		float filter_radius_max; // the widest radius, metres
		double area; // m2 of sample-source triangles inside the box
		double area_albedo; // the same weighted by their albedo
		double area_fallback; // of those, m2 at the fallback albedo
		Fvector area_chroma; // their albedo chroma, area-weighted
		Fvector sky_chroma; // the stored (display) sky chroma of the sum over the lit samples' sky light
		Fvector sun_chroma; // the same of their bounced sun light
		u64 rays_place;
		u64 rays_light;
		u64 alpha_passes; // ray continued through a transparent texel
		u64 leaf_passes; // ray continued through an opaque leaf texel (LeafPass)
		u64 tree_skips; // tree-type triangles passed by the rays of outdoor records (ThreadStats::no_trees)
		u64 lifted; // placement: bake points LiftOff moved off another surface they touched
		u64 facing; // placement: bake points LiftOff moved beyond a surface facing them (FACING_GAP)
		u64 facing_solid; // placement: bake points facing such a surface left in place for a solid beyond it
		u64 facing_buried; // placement: the same left in place as the point beyond it is inside geometry
		u64 facing_open; // placement: the same left in place as that surface is seen from its front (FrontOpen)
		u64 behind; // TestPoint calls past the back-face rule that found the point behind a surface (BehindSurface)
		u64 floor_tests; // TestPoint calls past the back-face rule and that
		u64 floorless; // of those, inside geometry by the floor test
		u64 floor_marginal; // of the others, with at least FLOOR_NONE floor rays without a floor
		u64 hits_sampled; // light passes: hits resolved through baked samples
		u64 hits_texel; // through baked outdoor texels
		u64 hits_vertex; // through baked outdoor vertices
		u64 hits_mesh; // through the vertices of the collapsed chart meshes
		u64 hits_zone; // of all those, hits on outdoor triangles under a lattice zone that read its samples
		u64 hits_frozen; // through the loaded level.sgi outside the baked range
		u64 hits_fallback; // hits on surfaces without samples: per-triangle exposure
		u64 hits_back_opaque; // light rays ending on the back of an opaque triangle without a twin: no light
		u64 hits_back_twin; // light rays ending on the back of a triangle with a twin: taken as the twin's front
		u64 coarse_rays; // light rays that went on past the reach against the coarse scene
		u64 coarse_hits; // and of those, the ones a coarse cell stopped
		u32 coarse_cells; // cells of the coarse scene holding geometry
		u32 coarse_lights; // their facings with light in the last pass
		u32 exposures; // triangles whose exposure was computed
		u32 sun_shares; // triangles whose sun share (SunShare) was computed
		u64 rays_sun; // direct sun of the samples
		u64 window_sample_passes; // sample passes that aimed at windows
		u64 window_entries; // windows aimed at, summed over those
		u32 windows_dropped; // windows no pass-0 ray reached, dropped for the later passes
		u64 window_rays; // light rays aimed at windows
		u64 window_sky; // of those, reached the sky
		u64 other_rays; // the other light rays traced
		u64 other_sky; // of those, reached the sky
		u64 spike_lit[2]; // last light pass: bake points lit above SPIKE_FLOOR of open sky, by light E and daily sun
		u64 spike_share[2][3]; // of those, one ray carries SPIKE_SHARES[i] of that light or more
		// Spikes of SPIKE_SHARES[1] or more (E and sun): by SampleKind (lattice, vertex, texel, collapsed chart mesh
		// vertex, lattice zone), by the ray (sky through a pilot, a main, a window ray; a hit), and those the smoothing
		// took more than half the ray's part off.
		u64 spike_kind[6];
		u64 spike_source[4];
		u64 spike_smoothed;
		u32 spike_count; // spike_top entries
		BakeSpike spike_top[SPIKE_LIST]; // the largest by the ray's part
		double mean_e; // final sky irradiance, mean over the lit samples
		u64 clk_light; // CPU clocks summed over threads: light passes' sample jobs
		u64 clk_light_query; // the part of clk_light inside the ray queries
		u64 light_queries; // ray queries in those jobs
		u32 ms_read;
		u32 ms_textures;
		u32 ms_debris;
		u32 ms_tree_models;
		u32 ms_model;
		u32 ms_shells;
		u32 ms_place;
		u32 ms_filter; // finding the smoothing neighbours
		u32 ms_light_sun; // parts of ms_light: the samples' direct sun
		u32 ms_light_windows; // finding the windows each sample aims at
		u32 ms_light_passes; // the light passes with their smoothing
		u32 ms_light_smooth; // of those, the smoothing
		u32 ms_light_zones; // of those, the lattice zones: placing them, their direct sun and their gathers
		u32 ms_light_pack; // packing the results after the passes
		u64 light_committed; // bytes the process had committed at the end of the light stage
		u32 ms_light;
		u32 ms_total;
	};

	class Baker
	{
	public:
		Baker();
		~Baker();

		void Start(BakeInputs&& inputs);
		void Cancel();
		void Join();

		bool Finished() const { return m_finished.load(); }
		bool Succeeded() const { return m_succeeded; }
		LPCSTR Stage() const { return m_stage.load(); }
		u64 ProgressDone() const { return m_progress_done.load(); }
		u64 ProgressTotal() const { return m_progress_total.load(); }
		const BakeInputs& Inputs() const { return m_inputs; }

		// Main thread, after Join().
		void CloseInputs() { m_inputs.Close(); }
		// After a probe: the surface the view ray hit; false when it hit nothing.
		bool ProbeHit(Fvector& point, Fvector& normal) const
		{
			point = m_probe_point;
			normal = m_probe_normal;
			return m_probe_hit;
		}
		// The hemi lightmap texel under the probe point; false when the hit triangle has no lightmap.
		bool ProbeTexel(shared_str& map, u32& x, u32& y) const
		{
			map = m_probe_map;
			x = m_probe_tx;
			y = m_probe_ty;
			return m_probe_map.size() > 0;
		}
		// The lit tree placement under the probe point (its visual in the level file's list) and its hemi byte there
		// / 255, interpolated over the hit triangle; false when the hit is on no lit tree placement.
		bool ProbeTreeHit(u32& visual, float& hemi) const
		{
			visual = m_probe_tree_visual;
			hemi = m_probe_tree_hemi;
			return m_probe_tree_visual != u32(-1);
		}
		// Valid after Finished() && Succeeded().
		BakeResult& Result() { return m_result; }

	private:
		void LogSummary() const;
		// LogSummary of a tree bake.
		void LogTreeSummary() const;

		// Names the running stage for r__sgi_status and resets its progress; total 0 for a stage without one.
		void SetStage(LPCSTR name, u64 total = 0);

		// The floor test of a point (Floorless): its rays used, those without a floor and the first of them: its direction
		// and the back face it met (tri, t), tri u32(-1) for an escape.
		struct FloorTest
		{
			u32 used = 0;
			u32 none = 0;
			Fvector dir = {0.f, 0.f, 0.f};
			u32 tri = u32(-1);
			float t = 0.f;
		};
		// Marginal points kept of a cell of FLOOR_LOG_CELL: how many, and the first by position with its test.
		struct FloorCell
		{
			u32 count = 0;
			Fvector p = {0.f, 0.f, 0.f};
			Fvector n = {0.f, 0.f, 0.f};
			FloorTest floor;
		};
		// Bake points of a cell of FLOOR_LOG_CELL that LiftOff moved beyond a surface facing them: how many, and the first
		// by position (before the move) with the surface and its distance.
		struct FacingCell
		{
			u32 count = 0;
			Fvector p = {0.f, 0.f, 0.f};
			Fvector n = {0.f, 0.f, 0.f};
			u32 tri = u32(-1);
			float gap = 0.f;
		};
		// Lightmap texels of a colour grid cell and axis off by more than COLOUR_OFF[1]: how many, and the worst with its own
		// sky and sun chroma and the grid's (the sun's white when it has no sun bounce).
		struct ColourOffCell
		{
			u32 count = 0;
			float worst = 0.f;
			Fvector p = {0.f, 0.f, 0.f};
			Fvector n = {0.f, 0.f, 0.f};
			Fvector own_sky = {1.f, 1.f, 1.f};
			Fvector grid_sky = {1.f, 1.f, 1.f};
			Fvector own_sun = {1.f, 1.f, 1.f};
			Fvector grid_sun = {1.f, 1.f, 1.f};
		};
		// A ray model other than the level's (ModelBytes): its tree and, per triangle of the tree, the triangle.
		struct RayModel
		{
			RayTree* tree = nullptr;
			xr_vector<u32> tri;
		};
		struct ThreadStats
		{
			const RayModel* model = nullptr; // when set, the traces go against it instead of the level's ray model
			// Traces and sun tests pass the trees' triangles (m_tree_tri): a scene bake's outdoor records.
			bool no_trees = false;
			u64 tree_skips = 0; // tree-type triangles passed so
			bool trace_capped = false; // the last Trace ended on its MAX_ALPHA_LAYERS-th alpha layer
			u64 shade_retraced = 0; // rays of tree shade bake points traced again without the trees (ShadeFlood)
			u64 points_surface = 0;
			u64 patches = 0;
			u64 samples = 0;
			u64 hidden = 0;
			u64 overflow = 0;
			u64 moved = 0;
			u64 split = 0;
			u64 split_extra = 0;
			u64 split_hidden = 0;
			u64 split_crossed = 0;
			u64 sealed_passed = 0;
			u64 rays = 0;
			u64 alpha_passes = 0;
			u64 leaf_passes = 0;
			u64 lifted = 0;
			u64 facing = 0;
			u64 facing_solid = 0;
			u64 facing_buried = 0;
			u64 facing_open = 0;
			xr_map<u64, FacingCell> facing_cells; // by floor_cell_key
			u64 behind = 0;
			xr_map<u64, FacingCell> behind_cells; // by floor_cell_key: the points found behind a surface
			u64 floor_tests = 0;
			u64 floorless = 0;
			u64 floor_marginal = 0;
			xr_map<u64, FloorCell> floor_cells; // by floor_cell_key
			u64 hits_sampled = 0;
			u64 hits_texel = 0;
			u64 hits_vertex = 0;
			u64 hits_mesh = 0;
			u64 hits_zone = 0;
			u64 hits_frozen = 0;
			u64 hits_fallback = 0;
			u64 hits_back_opaque = 0;
			u64 hits_back_twin = 0;
			u64 coarse_rays = 0;
			u64 coarse_hits = 0;
			u64 source_misses = 0; // hit lookups that wanted a sample outside the source window
			u32 exposures = 0;
			u32 sun_shares = 0;
			u64 sun_rays = 0; // direct sun of the samples
			u64 query_clk = 0; // CPU clocks inside the ray queries
			u64 light_clk = 0; // CPU clocks in the light passes' sample jobs
			u64 light_query_clk = 0; // the part of light_clk inside the ray queries
			u64 light_queries = 0; // ray queries in the light passes' sample jobs
			u64 window_sample_passes = 0;
			u64 window_entries = 0;
			u32 windows_dropped = 0;
			u64 window_rays = 0;
			u64 window_sky = 0;
			u64 other_rays = 0;
			u64 other_sky = 0;
			u64 spike_lit[2] = {0, 0};
			u64 spike_share[2][3] = {};
		};

		// An exterior portal as the rectangle around it in its plane (o + a * u + b * v, a and b in 0..1), with the
		// portal's polygon in those coordinates.
		struct Window
		{
			Fvector o, u, v, n;
			Fvector ua, va; // u / |u|^2, v / |v|^2: the coordinates of a point in the plane
			float area; // of the rectangle
			u32 count;
			Fvector2 poly[6];
		};
		// A window a sample aims at.
		struct SampleWindow
		{
			u32 window; // in m_windows
			float phi; // projected solid angle of its polygon above the sample's tangent plane
			bool alive;
		};
		// Quadtree over a window's rectangle, per sample and pass.
		struct WindowLeaf
		{
			float a, b, size;
			u32 depth;
			bool open; // weight 1, else PORTAL_FLOOR
			u32 reached, blocked; // rays drawn in it
			u32 first; // its results, linked through WindowScratch::next
		};
		struct WindowScratch
		{
			xr_vector<WindowLeaf> leaves;
			xr_vector<float> a, b, cum;
			xr_vector<u8> reached;
			xr_vector<u32> next;
		};

		struct Hit
		{
			u32 tri;
			float t;
		};

		// Alpha mask of a texture's top mip: one bit per texel, set where alpha passes the alpha test.
		struct AlphaMask
		{
			u32 width = 0;
			u32 height = 0;
			xr_vector<u32> bits;
		};

		struct Lightmap
		{
			u32 width = 0;
			u32 height = 0;
			xr_vector<u8> alpha;
		};

		enum : int
		{
			VANILLA_NONE = -1,
			VANILLA_VERTEX = -2, // m_hemi_uv[v].x is the vertex hemi
		};

		void Run();
		// Per visual of the level file: 1 when it lies in a sector other than the outdoor one. Also keeps the exterior
		// portals.
		bool ReadSectors(xr_vector<u8>& indoor);
		bool ReadGeometry();
		bool ReadTextures();
		bool FindDebris();
		// m_twin; counts them.
		bool FindTwins();
		// m_collapsed; counts them.
		bool FindCollapsed();
		// The lightmap's UVs are the base UVs (terrain colour map).
		bool BaseUV(int source) const
		{
			return source >= 0 && u32(source) < m_inputs.lightmap_base_uv.size() && m_inputs.lightmap_base_uv[source];
		}
		// A ray along dir meets the back of opaque triangle tri, and tri has no twin whose front lies there.
		bool OpaqueBack(u32 tri, const Fvector& dir) const
		{
			return m_class[tri] == SHADER_OPAQUE && m_normal[tri].dotproduct(dir) > 0.f && m_twin[tri] == u32(-1);
		}
		// One test point of DebrisTest and the nearest opaque surface on one side of it, along the triangle's normal.
		struct DebrisPoint
		{
			Fvector p;
			bool hit; // an opaque triangle within DEBRIS_GAP
			float dist; // from p to it
			u32 tri; // it
			float cos; // its normal against the direction back to p
			bool twin_back; // the back of a two-sided base came first: tri and cos are its twin's
		};
		static const u32 DEBRIS_POINTS = 4;
		// Opaque triangles meeting the region as a model for DebrisTest, opaque_tri mapping its ids to triangles; aref,
		// when given, gets the other triangles meeting the region. False without at least 2 opaque triangles.
		bool BuildOpaqueModel(Fbox region, CDB::MODEL& model, xr_vector<u32>& opaque_tri, xr_vector<u32>* aref);
		// The triangle lies on opaque surfaces: on one of its sides, every test point has one within DEBRIS_GAP that
		// faces it within DEBRIS_COS (the back of a base with a twin counts as the twin's front; needs FindTwins first).
		// Covers both faces of a two-sided overlay. report, when given, gets the
		// 2 * DEBRIS_POINTS test points: behind the triangle (against its normal), then in front. by_twin, when given,
		// gets whether the triangle is debris only through such a twin.
		bool DebrisTest(u32 t, const CDB::MODEL& model, const xr_vector<u32>& opaque_tri, CDB::COLLIDER& collider,
		                DebrisPoint* report, bool* by_twin = nullptr) const;
		bool BuildModel();
		// m_shell: the opaque triangles meeting the baked range (grown by DEBRIS_MARGIN) that are the inside of a thin
		// inverted shell (InvertedShell), their m_normal turned; the vertex-lit vertex normals that then point against
		// their triangles' summed normal are turned too. Needs the ray model.
		bool FindShells();
		// FindShells' test rays from one side of a triangle, within SHELL_REACH.
		struct ShellTest
		{
			u32 own = 0; // on the front of the triangle's own visual
			u32 back = 0; // on an opaque back face
		};
		// From centre (of tri) lifted BAKE_LIFT along n: no test ray on an opaque back face, at least SHELL_NEAR on the
		// front of tri's own visual. report, when given, gets every ray counted.
		bool InShell(u32 tri, const Fvector& centre, const Fvector& n, u32 seed, ThreadStats& ts,
		             ShellTest* report = nullptr) const;
		// tri with normal n is the inside of a thin inverted shell: InShell on side n, not on the other side, and the point
		// lifted to the other side outside geometry (TestPoint). front, back and back_open, when given, get all three.
		bool InvertedShell(u32 tri, const Fvector& n, ThreadStats& ts, ShellTest* front = nullptr,
		                   ShellTest* back = nullptr, bool* back_open = nullptr) const;
		// The index in m_geom_ranges of tri's visual.
		u32 RangeOf(u32 tri) const;
		// Adds the ray counters of a placement stage's workers to the stats.
		void AddPlaceStats(const xr_vector<ThreadStats>& threads);
		// m_result.data.tree_models: per solid tree-type model (TreeVisual::solid, by TreeRange key), the sky visibility
		// of each vertex of its first placement, against a RayModel of the triangles of the tree-type visuals placed with
		// the same matrix (alpha-tested ones by their alpha): a ring (RingMesh, BuildRing) over the placement's
		// triangles, then MODEL_RAYS cosine rays spread over the valid RingOrigins of the vertex's weld group, each about
		// its origin's normal; the share leaving the model toward its up. A vertex without a normal or a valid origin
		// keeps vanilla's byte. Those values go to m_tree_model_v on every placement of the model. Before PlaceTrees.
		bool ModelBytes();
		bool Place();
		// Per visual whose collapsed triangles (m_collapsed, not debris) have the centre of their bounds in a box:
		// those triangles welded and refined by longest-edge bisection until no edge exceeds COLLAPSED_EDGE, a mesh in
		// m_result.data.collapsed with a bake point per vertex (m_collapsed_bake, m_collapsed_of, m_collapsed_ring); lit
		// by PackCollapsed.
		void PlaceCollapsed();
		// A bake point per vertex of the vertex-lit indoor visuals whose centre lies in a box and per vertex in a box
		// of the outdoor ones (m_vertex_bake, m_vertex_of, m_result.data.vertices), their ring over the visual's
		// triangles whose three vertices have one (m_vertex_ring).
		void PlaceVertices();
		// Ring bake points (F44): the light of a vertex whose value the GPU interpolates over its triangles (vertex-lit
		// visuals, collapsed chart meshes) is gathered from origins spread over those triangles (its ring) by its hat
		// function.
		struct RingTri
		{
			u32 point[3]; // its corners' bake points in the kind's list
			Fvector face; // face normal
			float area;
		};
		struct Ring
		{
			bool collapsed = false; // the kind: collapsed chart mesh vertices, else vertex-lit visuals' vertices
			// The third kind, a solid model's first placement (ModelBytes): its bake points and its first vertex in m_verts.
			const xr_vector<BakeSample>* model = nullptr;
			u32 vert = 0;
			xr_vector<RingTri> tris;
			// Per bake point of the kind: its ring triangles in list (first .. first of the next), empty for weld copies.
			xr_vector<u32> first;
			xr_vector<u32> list;
			xr_vector<u32> group; // per bake point: the weld group's first point, which carries the ring (itself mostly)
			xr_vector<float> h; // per bake point: its hat function's integral over the ring, sum of area / 3
			xr_vector<u16> valid; // per bake point: bit k for an origin k outside geometry and in sight; 0 not a ring point
			// Per bake point: its own bake point was outside geometry when BuildRing ran (then its origins must be in its
			// sight).
			xr_vector<u8> own_open;
			xr_vector<u32> mesh_first; // the first bake point of each mesh (vertex range, collapsed mesh), then the count
		};
		struct RingOrigin
		{
			Fvector p; // on its triangle, lifted BAKE_LIFT along the face normal
			Fvector n; // the interpolated vertex normal
			u32 tri; // in Ring::tris
			float b[3]; // barycentric weights of the triangle's corners
		};
		// The FIT_ORIGINS origins of bake point i of the ring (a fixed set per point): triangles drawn by area, stratified,
		// the point on each with density proportional to i's barycentric weight; 0 when i has no ring. With lift each
		// origin's position goes through LiftOff (the origins rays leave from), without it only tri and b are meant.
		u32 RingOrigins(const Ring& ring, u32 i, RingOrigin* out, ThreadStats* lift = nullptr) const;
		// A ring corner's surface position and the bake points of its kind.
		const Fvector& RingCorner(const Ring& ring, u32 point) const;
		const xr_vector<BakeSample>& RingPoints(const Ring& ring) const
		{
			return ring.model ? *ring.model : ring.collapsed ? m_collapsed_bake : m_vertex_bake;
		}
		// Ring triangles and weld groups of one mesh: vertex v of it (m_verts[vert + v]) has bake point at[v] of points,
		// u32(-1) without one; its triangles tri_begin .. tri_end, those with a corner without a point left out. Vertices on
		// one position (FIT_WELD grid) with normals within FIT_WELD_COS are one point (ring.group).
		void RingMesh(Ring& ring, const xr_vector<BakeSample>& points, u32 vert, const xr_vector<u32>& at, u32 tri_begin,
		              u32 tri_end) const;
		// The ring's lists from its triangles and groups, then each origin tested (TestPoint over m_ring_test_dirs, and in
		// sight of the point's own bake point when that one is open): a point with none valid is hidden, a hidden point with
		// one moves its bake point there; weld copies take their group's hidden flag. stat: 0 vertex-lit, 1 collapsed,
		// 2 solid model. The tests run on thread_stats, one per thread, which the caller adds to the stats or not.
		void BuildRing(Ring& ring, xr_vector<BakeSample>& points, u32 stat, xr_vector<ThreadStats>& thread_stats);
		// Per tree placement (m_tree_visuals): bake points at its TreePoints (m_tree_bake, m_tree_of); lit by
		// PackTrees.
		bool PlaceTrees();
		struct ShadeRecord
		{
			Fvector p; // the record's point
			Fvector n;
			float sky; // its stored sky visibility
			const u32* sun; // its stored sun (PackSun with the frozen scene's encoding) and info
			u32 info;
		};
		// The cell axes ShadeFlood stored: cell, ColourAxis, PackShadeSky, PackShadeSun per stored hour; the mean
		// change of sky visibility.
		struct ShadeCell
		{
			Ivector3 cell;
			u32 axis;
			u16 sky;
			u8 sun[SUN_HOURS];
			float dsky;
		};
		xr_vector<ShadeCell> m_shade_cells;
		xr_vector<ShadeCell> m_shade_fine_cells; // the finer level's: cell in cells of half SHADE_CELL
		xr_vector<ShadeCell> m_shade_indoor_cells, m_shade_indoor_fine_cells; // the indoor patches', the same way
		xr_vector<u32> m_shade_entry_cell; // PackShade: per grid entry, its m_shade_cells index
		xr_vector<xr_string> m_shade_check_log; // ShadeCheck's report lines
		xr_vector<BakeSample> m_shade_bake; // ShadeFlood: the bake points of its running wave
		// TexelCandidates (sgi_geometry.h) of the outdoor sector's lightmapped triangles in the boxes (not trees;
		// debris included, lit as its base is since the ray model leaves it out), points in transparent texels of
		// alpha-tested shaders or outside the boxes left out; maps are m_lightmaps. Only map only_map's unless u32(-1).
		void OutdoorTexels(xr_vector<OutdoorTexel>& out, xr_vector<TexelPoint>& points, TexelMisses* misses = nullptr,
		                   u32 only_map = u32(-1)) const;
		// Per outdoor lightmap texel in the boxes: the first candidate of its bake side (TexelSides) is its bake point
		// (m_texel_bake, m_result.data.texels), a texel with no open side goes to m_texel_hidden. A texel with a far side
		// gets a second bake point after all the first ones, at the far side's first candidate. Texels with a far side and
		// neighbouring texels with an occluder between their bake points are lattice zone sites (m_zone_sites).
		void PlaceTexels();
		// A side of a texel: candidates in sight of its first one.
		struct TexelSide
		{
			Fvector p; // its first candidate lifted BAKE_LIFT
			u32 first; // its first candidate, counted from the texel's first
			u32 count;
			bool open; // its first candidate not inside geometry
		};
		// TexelSides' picks, indices into its sides: the bake side (the first open one) and the far side (the open one after
		// it with the most candidates), u32(-1) for none; the candidates on open sides.
		struct TexelSidePick
		{
			u32 bake_side = u32(-1);
			u32 far_side = u32(-1);
			u32 open = 0;
		};
		// The sides of texel i (OutdoorTexels' order): its candidates in order, each joining the first side whose first
		// candidate it is in sight of (both lifted BAKE_LIFT), else starting one, which TestPoint (texel_seed(i, k) for
		// candidate k) finds open or inside geometry.
		TexelSidePick TexelSides(const OutdoorTexel& t, u32 i, const xr_vector<TexelPoint>& candidates, ThreadStats& ts,
		                         xr_vector<TexelSide>& sides) const;
		// The bricks of m_zone_bricks the indoor surfaces left unstored, their points over their triangles (PlaceBrick),
		// appended to m_result.data.bricks from m_zone_first.
		void PlaceZones();
		// Adds to each of m_zone_bricks the outdoor lightmapped triangles in its points' reach that lie in the plane of
		// one of its triangles that is in their reach too (PATCH_COS, PATCH_SLAB): the lookup matches samples by plane
		// and region, not by triangle.
		void WidenZones();
		// The bricks (in the baked range) whose lattice points have triangle t in their support (one spacing around each).
		bool BrickSpan(u32 t, Ivector3& a, Ivector3& b) const;
		void AddBrickStats(const xr_vector<ThreadStats>& threads);
		// The region grid of one patch as PlaceBrick split it (probe). Cell j * REGION_STEPS + i: column i along axes[0]
		// from base[0], row j along axes[1] from base[1], step metres each; its part (0 no surface, n for parts' n-1,
		// heaviest first), the surface point its links are traced from, and its links to the next cell along each axis
		// (bits 0 / 1 tested, 2 / 3 clear).
		struct PatchGrid
		{
			u32 tri = u32(-1); // the patch logged: the first one holding this triangle
			bool logged = false;
			u32 axes[2];
			float base[2];
			float step;
			u32 parts;
			u32 region[26]; // of the first 26 parts
			u8 part[REGION_STEPS * REGION_STEPS];
			u8 link[REGION_STEPS * REGION_STEPS];
			Fvector point[REGION_STEPS * REGION_STEPS];
		};
		// The samples of the brick's lattice points in points (bit x + y * BRICK_DIM + z * BRICK_DIM^2) over tris; false
		// when none has a surface. grid: the patch of grid->tri, at the first lattice point it is split at.
		bool PlaceBrick(const Ivector3& coord, const xr_vector<u32>& tris, ThreadStats& ts, Brick& out,
		                xr_vector<BakeSample>& bake, u64 points = ~0ull, PatchGrid* grid = nullptr) const;
		// Scene bakes: the lattice samples and surfaces in passes, then their records. Tree bakes: the tree points in
		// one pass of rays * (bounces + 1) rays whose hits read the frozen scene's light, then the tree records.
		bool BakeLight();
		bool TreeMode() const { return m_inputs.kind == FILE_TREES; }
		// Every hit reads the frozen scene's light.
		bool AllFrozen() const { return m_inputs.kind == FILE_TREES || m_inputs.kind == FILE_OPENINGS; }
		// FILE_OPENINGS: m_result.data.openings, a record per portal side into an indoor sector (as CSgi::BuildOpenings
		// samples them) from opening_rays rays leaving points of the portal away from the sector, uniform over that
		// half sphere; the stored light and the sun falling on their hits with the tree-type triangles in the way.
		bool BakeOpenings();
		struct OpeningSide
		{
			u32 portal; // in the level's portal list
			u32 side; // OpeningLight::side
			u32 count;
			Fvector v[6];
			Fvector out; // unit, away from the sector the side lights
		};
		xr_vector<OpeningSide> m_opening_sides;
		// What one ray of an opening bake brings, as OpeningLight sums it: the white sky's radiance, the sun's per unit
		// sun irradiance at each stored hour, and their linear RGB. used: false on the back of an opaque triangle.
		struct OpeningRay
		{
			bool used;
			float sky;
			float sun[SUN_HOURS];
			Fvector sky_rgb, sun_rgb;
		};
		// (thread, origin, direction, out)
		typedef std::function<void(u32, const Fvector&, const Fvector&, OpeningRay&)> OpeningLightFn;
		// BakeOpenings' sides traced and fitted (LightPasses calls it with its ray lookup).
		void OpeningSides(const OpeningLightFn& light);
		// BakeOpenings' light stage: LightPasses on the frozen scene alone.
		void LightOpenings();
		// FILE_TRANSFER from the frozen scene's lattice: panels, nodes and the links between them, into
		// m_result.data.transfer.
		bool BakeTransfer();
		// The light stage's working data, shared by its steps (sgi_bake_light.cpp).
		struct LightState;
		// Sample s of a scene bake passes the tree-type triangles with its rays; the tree bake gives it their shade
		// (ShadeGrid). The outdoor records (texel, outdoor vertex, collapsed chart mesh vertex, lattice zone sample), and
		// the indoor ones with BakeInputs::indoor_bare.
		bool BareRecord(const LightState& ls, u32 s) const;
		// Tree bakes, after the tree points' light: the frozen scene's lit outdoor records (texels, outdoor vertices,
		// collapsed chart mesh vertices, lattice zone samples) by SHADE_CELL cell and normal axis (ColourAxis), flooded
		// in waves from the cells under each tree-type placement. Up to SHADE_POINTS records of each cell axis of a wave
		// are lit as bake points (m_shade_bake) with the trees, and the change the trees make (LightState::dE, dT) from
		// their rays that meet a tree-type triangle, each traced again without the trees. Every cell axis with a lit
		// bake point is stored; one is kept when the mean change moves its hemi by shade_contrast of it or more, at
		// night (sky alone) or at any hour with SHADE_DAY_WEIGHT on its sun bounce; a cell with a kept axis queues its
		// neighbours for the next wave. m_shade_cells; false when cancelled.
		bool ShadeFlood(LightState& ls);
		// The same change from the patches' own rays (BakeInputs::shade_patches): per outdoor patch (the scene's records
		// of a SHADE_CELL cell and normal axis) the sky visibility its rays bring with the trees over that without,
		// the light of the patches they hit scaled by those patches' factors over the scene's bounces + 1 evaluations.
		// m_shade_cells; false when cancelled.
		bool ShadePatches();
		// The tree shade bake point of record r (lifted BAKE_LIFT along its normal) into bs, tested with the trees and,
		// when hidden, without them: SHADE_POINT_*. bs is hidden unless lit.
		u8 ShadeTestPoint(const ShadeRecord& r, u32 seed, ThreadStats& ts, BakeSample& bs, float& open) const;
		// Validation of the tree shade grid, not for release; ShadeFlood runs it on the packed grid. Records of the
		// cells it tested and of their untested neighbours, none a flood bake point, up to SHADE_CHECK_PER_BIN per bin
		// of stored sky visibility, are lit as its bake points are; their stored light plus their own change is the
		// reference, against which the hemi from the grid (as CSgi::SetShade, a factor on the sky visibility), from
		// the cells' mean difference instead and from no shade are measured. kind_first: the first record of texels,
		// outdoor vertices, collapsed chart vertices, lattice zone samples; check_class: SHADE_CHECK_* per record.
		void ShadeCheck(LightState& ls, const xr_vector<ShadeRecord>& records, const u32 kind_first[4],
		                const xr_vector<u8>& check_class, xr_vector<ThreadStats>& place_stats);
		// BakeLight's steps, in the order it runs them; LightPasses runs SmoothSweep after each pass.
		void IndexBakePoints(LightState& ls);
		// The loaded level.sgi's bricks outside the baked range, its texel maps by lightmap and its outdoor vertex ranges
		// by visual, for the hits that find no bake point of this bake.
		void IndexFrozen(LightState& ls);
		void AllocateLight(LightState& ls);
		void FindNeighbours(LightState& ls);
		// The direct sun (SourceRow::g) of the samples before count, or of the lattice zone samples, tile by tile; a
		// weld copy takes its group's.
		void DirectSun(LightState& ls, bool zones);
		void AimWindows(LightState& ls);
		// The tiles of samples first .. end of ls (BAKE_TILE over x and z) in their walk order: rows along z, x
		// ascending and descending in turn. Tile t holds tile_samples[tile_first[t] .. tile_first[t + 1]), ascending.
		// cells: per tile its BAKE_TILE cell, x and z.
		void IndexTiles(const LightState& ls, u32 first, u32 end, xr_vector<u32>& tile_first,
		                xr_vector<u32>& tile_samples, xr_vector<Ivector2>& cells) const;
		// Where sample s of ls lies for its tile: a ring point's at its weld group's point, so a group shares a tile.
		const Fvector& TilePoint(const LightState& ls, u32 s) const;
		// AllocateLight: the tiles of the samples before count, their rows, no links (LightState::tile_first and on).
		void IndexPassTiles(LightState& ls);
		// r__sgi_bake_reach: the coarse scene's cells and their geometry (LightState::coarse_grid and on); its light
		// from the samples' source (CoarseLight, before each light pass).
		void BuildCoarse(LightState& ls);
		void CoarseLight(LightState& ls);
		// The first coarse cell that stops the ray from + dir * t, t in t0 .. t1: by its cover along dir, decided by a
		// hash of the ray and the cell. Its index, the facing the ray meets (ColourAxis order) and t there.
		bool CoarseHit(const LightState& ls, const Fvector& from, const Fvector& dir, float t0, float t1, u32& cell,
		               u32& face, float& t) const;
		// The light passes; after the detection pass (ZONE_DETECT_PASS) the lattice zones (DetectZones, PlaceZones,
		// AppendZoneSamples, their direct sun and the passes up to it) join the later ones.
		void LightPasses(LightState& ls, CTimerBase& timer);
		struct ZoneSite;
		// Whether the light of ls lights zone site z's two bake points apart (LightApart on their sky visibility or
		// their mean bounced sun); stops: ZoneStops of their light.
		bool SiteApart(const LightState& ls, const ZoneSite& z, float& stops) const;
		// The zone sites the light of ls lights apart (SiteApart): m_zone_bricks, but for sites under zone_stops apart
		// and sites on terrain with a bake point InPocket; each site's verdict in ls.site_apart.
		void DetectZones(LightState& ls);
		// A line for a site that gets a zone, reaching into bricks bricks.
		void LogZoneSite(const LightState& ls, const ZoneSite& z, u32 bricks) const;
		// Whether bake point s lies in a pocket or is buried (ZONE_POCKET, ZONE_BURIED).
		bool InPocket(const BakeSample& s, ThreadStats& ts) const;
		// The samples of the bricks from m_zone_first appended to ls after its count, those bricks in its brick index and
		// the triangles under m_zone_bricks flagged in ls.zoned, its buffers grown to hold them; returns their first.
		u32 AppendZoneSamples(LightState& ls);
		struct StateRow;
		struct SourceRow;
		// The source rows of the tiles within LightState::window_tiles of tile (main tiles, then the zone tiles), the
		// others dropped; read by LightState::Source.
		void LoadSourceWindow(LightState& ls, u32 tile);
		// After TraceSelect: the texel bake points to LightState::point_file by row, m_texel_bake freed.
		void SpillPoints(LightState& ls);
		// The texel bake points of the main tiles within around tiles of tile held (none for a lattice zone tile or
		// u32(-1)), the others dropped: LightState::samples points at the held ones, nullptr at the others.
		void HoldPoints(LightState& ls, u32 tile, int around);
		// After FindNeighbours: m_texel_of to LightState::texel_of_file, freed until LoadTexelOf after the passes; the
		// zone sites' lightmap test kept in LightState::site_base_uv.
		void SpillTexelOf(LightState& ls);
		void LoadTexelOf(LightState& ls);
		// After a pass's gathers: per tile, the smoothing of its rows from the raw rows of the tiles its links reach,
		// the weld copies (WeldSource), the source (RefreshSource); the rows to LightState::rows_end.
		void SmoothSweep(LightState& ls);
		// After the passes: LightState::light from the rows.
		void StoreLight(LightState& ls);
		// A sample's source from its state; its g kept.
		void RefreshSource(const StateRow& row, SourceRow& src) const;
		// The ring of sample s of ls and its point in it; nullptr when s belongs to no ring kind.
		const Ring* RingOf(const LightState& ls, u32 s, u32& point) const;
		// The sample whose state sample s of ls takes when it is the weld copy of a ring point (Ring::group); u32(-1)
		// for none. sun: for G, which the collapsed chart mesh points do not copy.
		u32 WeldSource(const LightState& ls, u32 s, bool sun) const;
		// The last light pass's ray spikes (LightState::spikes) into m_stats, after its smoothing.
		void SpikeStats(LightState& ls);
		// A "memory" line: the bytes the light stage holds by kind, and the process's committed memory.
		void LogLightMemory(const LightState& ls) const;
		// r__sgi_bake_trace: the samples nearest its point, before FindNeighbours; logged after each light pass, with
		// the last pass's rays by what they hit.
		void TraceSelect(LightState& ls);
		// r__sgi_bake_trace on a surface: the corners of the ring triangle (vertex-lit visual, collapsed chart mesh) under
		// point facing normal, each with its origins and why each one is left out; corners with rays are traced as
		// samples.
		void TraceRing(LightState& ls, const Fvector& point, const Fvector& normal) const;
		void TraceReport(const LightState& ls, u32 pass) const;
		// What sample s of ls is: a lattice, vertex, texel, collapsed chart mesh vertex or lattice zone sample.
		LPCSTR SampleKind(const LightState& ls, u32 s) const;
		// m_result.data.colour from the lit outdoor bake points: per cell of COLOUR_CELL and the axis their normal lies
		// closest to, the sums of their bounced sky light's RGB and sky visibility (without the light straight from the
		// sky) and of their mean daily sun bounce, then a 3x3x3 box blur of the sums over the cells of the same axis. Before PackVertices, which renumbers the vertex ranges.
		void BakeColour(const LightState& ls);
		// BakeColour's check (COLOUR_OFF) of its cells out, index: their position in out by colour_key.
		void CheckColour(const LightState& ls, const std::unordered_map<u64, u32>& index,
		                 const xr_vector<ColourCell>& out);
		// m_result.data.canopy: for the frozen scene's colour grid cells and the CANOPY_ABOVE cells above each, rays
		// from the cell centre over the upper hemisphere through tree crowns only (an opaque leaf texel passes
		// m_inputs.leaf_pass of the light, alpha-tested texels all of it); a ray meeting other geometry is left out.
		void BakeCanopy();
		void PackBricks(const LightState& ls);
		void PackVertices(const LightState& ls);
		void PackTexels(const LightState& ls);
		// Lights of the collapsed chart meshes; a hidden vertex takes its lit neighbours' mean, triangles with a vertex no
		// light reached are left out, then unused vertices and empty meshes.
		void PackCollapsed(const LightState& ls);
		// The lit tree placements (m_result.data.trees): a placement's lit points (not hidden) in TREE_BINS groups of
		// consecutive ones; a placement with none lit is left out (vanilla).
		void PackTrees(const LightState& ls);
		// m_result.data.shade and shade_indoor from m_shade_cells and the lists beside it.
		void PackShade();
		void AddLightStats(const LightState& ls);
		// Direct sun on the indoor surfaces in the box at each measured hour, per exterior portal it came through, and
		// the sun entering through each portal's opening; logged only.
		bool MeasureSun();
		void Probe();
		// The floor test's rays from p as Floorless casts them, logged: each ray, its verdict and the surfaces along it
		// (FLOOR_WALK at most) with what each does to the ray.
		void FloorRays(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts) const;
		// Probe: the floor test of point p (lifted off the surface of normal n) under the crosshair.
		void ProbeFloor(const Fvector& p, const Fvector& n, ThreadStats& ts) const;
		// Probe: the direct sun at the probe point at each measured hour.
		void ProbeSun(const Fvector& p, const Fvector& n, CDB::COLLIDER& collider, ThreadStats& ts);
		// Probe: every triangle covering the point within PROBE_LAYER along its normal, with the debris test of the
		// alpha-tested ones.
		void ProbeLayers(const Fvector& q, const Fvector& n, CDB::COLLIDER& collider);
		// Probe: the hemi lightmap texels around the point, which triangle owns each (as OutdoorTexels assigns them) and
		// vanilla's value; sets ProbeTexel.
		void ProbeTexels(u32 tri, const Fvector& q);
		// Probe: for a triangle on a collapsed lightmap chart, its visual and whether PlaceCollapsed meshes it in the
		// baked boxes, and the openness test at its corners, edge midpoints and centroid (where its mesh vertices lie).
		void ProbeCollapsed(u32 tri, ThreadStats& ts);
		// Probe: for a triangle of a lit tree placement, its bake points (TreePoints): hemi byte, height, inside geometry
		// or the direct sky V, and the lit ones in PackTrees' bins; sets ProbeTreeHit.
		void ProbeTreePoints(u32 tri, const Fvector& q, ThreadStats& ts);
		// Probe: the samples at the 8 lattice corners around q placed again as Place does, and what rays from their bake
		// points hit first.
		void ProbeBakePoints(const Fvector& q, ThreadStats& ts);
		// Probe: the patch of triangle tri at the 8 lattice corners around q split over the region grid as PlaceBrick
		// splits it from the triangles in tri's plane: the parts by cell and the links between cells.
		void ProbePatchSplit(const Fvector& q, u32 tri, ThreadStats& ts);
		LPCSTR ShaderName(u32 tri) const;
		// False when the point lies inside geometry or behind a one-sided wall, or (not against a RayModel) close
		// behind a surface (BehindSurface) or with no floor under it (Floorless). open: share of the visible sky that
		// the point sees, relative to an unoccluded point with the same normal.
		bool TestPoint(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts, float& open) const
		{
			return TestPoint(p, n, seed, ts, open, m_test_dirs);
		}
		// Bake point p (BAKE_LIFT off its own surface along n) moved BAKE_LIFT off the front of every other opaque surface
		// it lies on or closer to (within TOUCH_EPS behind, BAKE_LIFT in front), found by short rays along the axes in a
		// fixed order; a move that would cross geometry is not made. Then moved beyond a surface facing it (FACING_GAP);
		// sealed, when given, gets whether such a surface was found with a solid beyond it (the point left in place).
		Fvector LiftOff(const Fvector& p, const Fvector& n, ThreadStats& ts, bool* sealed = nullptr) const;
		// LiftOff's move beyond a surface facing q along n, without its stats: the point moved, else q. tri and gap: that
		// surface and its distance (tri u32(-1) when not moved); sealed: found with a solid beyond it; buried: found with
		// the point beyond it inside geometry (TestPoint); seen: found seen from its front (FrontOpen).
		Fvector Beyond(const Fvector& q, const Fvector& n, ThreadStats& ts, u32& tri, float& gap, bool& sealed,
		               bool& buried, bool& seen) const;
		// Triangle tri is seen from its front (FACING_REACH, FACING_OPEN_FRAC).
		bool FrontOpen(u32 tri, ThreadStats& ts) const;
		// p lies close behind a surface seen from its front (BEHIND_RAYS, BEHIND_FRAC). tri and gap: the first such
		// surface met and its distance; count, when given, gets the rays on such backs, all of them traced.
		bool BehindSurface(const Fvector& p, ThreadStats& ts, u32& tri, float& gap, u32* count = nullptr) const;
		// What TestPoint counted for r__sgi_bake_trace: its rays on opaque back faces, its floor test.
		struct PointTest
		{
			u32 back = 0;
			u32 behind = 0; // BehindSurface's count
			u32 sky = 0; // test rays reaching the sky
			FloorTest floor;
		};
		// report: when given, every ray of both tests is traced and counted there.
		bool TestPoint(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts, float& open,
		               const xr_vector<Fvector>& dirs, PointTest* report = nullptr) const;
		// TestPoint's floor test from p on a surface of normal n: m_floor_dirs turned about the vertical by an angle from
		// seed, each going into the surface mirrored to its open side, those then not going down left out; the others
		// traced, those that escape or meet an opaque back face without a floor.
		FloorTest Floorless(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts) const;
		// Nearest hit within range that is not a transparent texel of an alpha-tested triangle nor a leaf texel the ray
		// passes (LeafPass); false when the ray escapes. After MAX_ALPHA_LAYERS such layers the last one is the hit, as
		// SunVisible blocks the sun there.
		// tree, when given, is set when the ray meets a tree-type triangle (m_tree_tri) on its way.
		bool Trace(const Fvector& origin, const Fvector& dir, ThreadStats& ts, Hit& hit, float range,
		           bool* tree = nullptr) const;
		// The nearest ray model triangle (ts.model's, else the level's) closer than range, whatever its texel. A ray with a
		// NaN in it hits nothing and is counted in m_bad_rays.
		bool Nearest(const Fvector& origin, const Fvector& dir, float range, ThreadStats& ts, RayTree::Hit& hit) const;
		// The triangle of a Nearest hit's ray model triangle.
		u32 HitTri(const ThreadStats& ts, u32 tri) const
		{
			return ts.model ? ts.model->tri[tri] : ts.no_trees && m_bare.tree ? m_bare.tri[tri] : m_model_tri[tri];
		}
		bool Trace(const Fvector& origin, const Fvector& dir, ThreadStats& ts, Hit& hit) const
		{
			return Trace(origin, dir, ts, hit, m_ray_range);
		}
		// Whether the sun from direction dir reaches origin: transparent texels let it through, any opaque texel blocks it,
		// leaves included (as the engine's shadow maps), and so do more than MAX_ALPHA_LAYERS layers. blocker, when
		// given, gets the triangle that stopped it (u32(-1) for too many layers) and t its distance.
		// range: up to that distance only (visible when nothing blocks it there), 0 the whole level.
		bool SunVisible(const Fvector& origin, const Fvector& dir, ThreadStats& ts, u32* blocker = nullptr,
		                float* t = nullptr, float range = 0.f) const;
		// Direction towards the sun at a game hour of day (0..24), as CEnvironment::calculate_config_sun_dir.
		Fvector SunAt(float hour) const;
		// Share of SUN_TRI_POINTS points of the triangle that see the sun around stored hour h, from the triangle's side
		// facing it; cached per triangle, with the tree-type triangles or without as ts.no_trees.
		float SunShare(u32 tri, u32 h, ThreadStats& ts) const;
		bool Opaque(u32 tri, float u, float v) const;
		// Whether a ray from o along dir passes an opaque texel of tri as light through leaves: only alpha-tested triangles
		// of wind-moved trees, with chance m_inputs.leaf_pass, decided by a hash of the ray so bakes repeat exactly.
		bool LeafPass(u32 tri, const Fvector& o, const Fvector& dir) const;
		// An alpha-tested triangle of a wind-moved tree: the leaves LeafPass lets light through.
		bool Leaf(u32 tri) const { return m_no_samples[tri] && m_class[tri] == SHADER_AREF; }
		void BuildWindows();
		bool InWindow(const Window& w, float a, float b) const;
		// Distance along the ray to the window's polygon; false when it does not cross it.
		bool WindowCross(const Window& w, const Fvector& p, const Fvector& d, float& t) const;
		float WindowPhi(const Window& w, const Fvector& p, const Fvector& n) const;
		// The windows worth aiming at from p with normal n, largest projected solid angle first; at most PORTAL_MAX.
		u32 FindWindows(const Fvector& p, const Fvector& n, SampleWindow* out) const;
		// The alive window of list the ray crosses first; -1 for none.
		int FirstWindow(const Fvector& p, const Fvector& d, const SampleWindow* list, u32 count) const;
		// Rays per alive window: grid side (0 without a grid) and quadtree round rays, shared by phi. Returns the total.
		u32 PlanWindows(const SampleWindow* list, u32 count, u32 grid_rays, u32 round_rays, u32* grid, u32* rounds) const;
		// One sample's window rays for one pass, as planned. fn(window, dir, weight) traces along dir; weight is
		// 1 / (solid angle density * the window's ray count); it returns the hit distance (flt_max when the ray
		// escapes). reached[i]: rays that reached window i; leaves[i] (optional): its quadtree size.
		template <typename Fn>
		void SampleWindows(const Fvector& p, const Fvector& n, const SampleWindow* list, u32 count, const u32* grid,
		                   const u32* rounds, u32 seed, WindowScratch& ws, u32* reached, u32* leaves, Fn&& fn) const;
		// The weights of q projected on the triangle's plane for its three vertices, clamped into the triangle; false for a
		// degenerate triangle.
		inline bool Barycentric(u32 tri, const Fvector& q, float b[3]) const;
		// The triangle's three lightmap UVs in texels of lm.
		void TexelUV(u32 tri, const Lightmap& lm, Fvector2 uv[3]) const;
		// Vanilla's baked hemi at a point of the triangle; < 0 when unknown.
		float VanillaHemi(u32 tri, const Fvector& p) const;
		// Cosine-weighted share of the sky above the horizon seen from the triangle's centre, cached per triangle, with
		// the tree-type triangles or without as ts.no_trees.
		float Exposure(u32 tri, ThreadStats& ts) const;
		Fbox TriBox(u32 tri) const;
		// The union of the baked brick ranges in metres.
		Fbox RangeBox() const;
		// In one of the baked boxes (m_range_boxes, Fbox::contains), of the brick ranges; a box that meets one.
		bool InBoxes(const Fvector& p) const;
		bool InRanges(const Ivector3& brick) const;
		bool TouchesBoxes(const Fbox& b) const;

		template <typename Fn>
		void ParallelFor(u32 count, Fn fn);
		bool Cancelled() const { return m_cancel.load(); }
		// The most worker threads a ParallelFor runs; per-thread arrays have this size.
		u32 Threads() const { return _max(1u, m_inputs.threads); }

		BakeInputs m_inputs;
		BakeStats m_stats;
		BakeResult m_result;
		xr_vector<xr_vector<BakeSample>> m_brick_bake; // parallel to m_result.data.bricks and their samples while baking
		// A lattice zone site: two bake points with an occluder between them (texel bake points in m_texel_of, or collapsed
		// chart mesh vertices in m_collapsed_of), the reach of their lattice points (a texel's size, an edge's length) and
		// the triangles under them in m_zone_site_tris.
		struct ZoneSite
		{
			u32 a, b;
			bool mesh;
			float size;
			u32 tris_first, tris_count;
		};
		xr_vector<ZoneSite> m_zone_sites;
		xr_vector<u32> m_zone_site_tris;
		// DetectZones: per brick near sites lit apart, the lattice points near them and the triangles under them
		// (ascending); bricks ascending.
		struct ZoneBrick
		{
			Ivector3 coord;
			u64 points;
			xr_vector<u32> tris;
		};
		xr_vector<ZoneBrick> m_zone_bricks;
		u32 m_zone_first = 0; // the first brick PlaceZones added

		xr_vector<Fvector> m_verts;
		xr_vector<Fvector2> m_uv; // per vertex: the base texture UV, zero for vertices of visuals that are not alpha-tested
		xr_vector<u32> m_index; // 3 per triangle
		xr_vector<Fvector> m_normal; // per triangle, front side
		xr_vector<u8> m_class; // per triangle: SHADER_OPAQUE or SHADER_AREF
		xr_vector<u16> m_shader; // per triangle: level shader id
		xr_vector<float> m_albedo; // per level shader id: the light pass's albedo, linear
		xr_vector<Fvector> m_chroma; // per level shader id: its albedo's chroma, linear
		// Per triangle: the light pass's albedo, linear, and its chroma: its shader's, or a terrain shader's as
		// drawn at the triangle's base UVs (BakeInputs::terrain).
		xr_vector<float> m_tri_albedo;
		xr_vector<Fvector> m_tri_chroma;
		bool TriangleAlbedo();
		xr_vector<u8> m_no_samples; // per triangle
		// Per triangle: of a tree-type visual (MT_TREE_ST, MT_TREE_PM) whose shader takes no samples: a tree. The solid
		// tree-type visuals (TreeVisual::solid) are not marked: they occlude the scene's records as its own geometry.
		xr_vector<u8> m_tree_tri;
		// Whether a trace under ts passes tree-type triangle tri, at most MAX_TREE_SKIPS a ray (skipped counts them).
		bool SkipTree(ThreadStats& ts, u32 tri, u32& skipped) const
		{
			if (!ts.no_trees || !m_tree_tri[tri] || skipped >= MAX_TREE_SKIPS)
				return false;
			skipped++;
			ts.tree_skips++;
			return true;
		}
		xr_vector<u8> m_indoor; // per triangle: in a sector other than the outdoor one
		// Per triangle: outdoor, lightmapped on a collapsed chart (FindCollapsed).
		xr_vector<u8> m_collapsed;
		// Per visual read, by first triangle: its first triangle and vertex here, its level vertex buffer and base vertex,
		// its index in the level file's visual list.
		struct GeomRange
		{
			u32 tri;
			u32 vert;
			u32 vb;
			u32 base;
			u32 visual;
		};
		xr_vector<GeomRange> m_geom_ranges;
		xr_vector<int> m_texture; // per triangle: alpha mask index, -1 when it blocks fully
		xr_vector<Fvector2> m_hemi_uv; // per vertex: lightmap UV, or the vertex hemi in x (see m_vanilla_source)
		// A vertex-lit visual that has samples (not a wind-moved tree): its vertices are m_verts first .. first + count - 1.
		struct VertexVisual
		{
			u32 visual;
			u32 vb;
			u32 base;
			u32 count;
			u32 first;
			u32 normal; // into m_vertex_normal
			bool outdoor; // in the outdoor sector or in none
			u32 shader; // level shader id
		};
		xr_vector<VertexVisual> m_vertex_visuals;
		xr_vector<Fvector> m_vertex_normal; // per vertex of m_vertex_visuals, from level.geom
		xr_vector<u16> m_vertex_file_normal; // the same before FindShells turns any, PackNormal8
		// A tree-type visual with a placement key (Inputs::tree_keys): its vertices are m_verts first .. first + count - 1.
		struct TreeVisual
		{
			u32 visual;
			u32 first;
			u32 count;
			u32 vertex; // its first vertex in m_tree_normal and m_tree_hemi
			Fmatrix xform; // OGF_TREEDEF2
			u32 tri; // its triangles: tri .. tri + tris - 1
			u32 tris;
			bool solid; // its shader is not moved by the wind
			u32 model; // in m_result.data.tree_models when its hemi bytes are the model's (ModelBytes), else u32(-1)
		};
		xr_vector<TreeVisual> m_tree_visuals;
		xr_vector<Fvector> m_tree_normal; // per vertex of m_tree_visuals, placed
		xr_vector<u8> m_tree_hemi; // per vertex of m_tree_visuals: its hemi byte in level.geom
		xr_vector<u8> m_tree_vanilla; // per vertex of m_tree_visuals: vanilla's hemi byte
		// Per vertex of m_tree_visuals: its model's sky visibility (ModelBytes), < 0 where it keeps vanilla's byte or its
		// placement has no model.
		xr_vector<float> m_tree_model_v;
		// What a tree vertex's hemi byte stands for in its placement's bins: its model's sky visibility, else vanilla's
		// byte / 255; < 0 for a vertex of a model that keeps vanilla's byte (not a bake point).
		float TreeHemi(const TreeVisual& v, u32 k) const
		{
			return v.model != u32(-1) ? m_tree_model_v[v.vertex + k] : float(m_tree_hemi[v.vertex + k]) / 255.f;
		}
		// The vertices of a placement (indices into it) to bake, at most TREE_POINTS, ascending by hemi byte: evenly by hemi
		// byte over those within TREE_LOW_HEIGHT of its lowest vertex (TREE_LOW_POINTS of them, or their share) and over
		// the rest.
		void TreePoints(const TreeVisual& v, xr_vector<u32>& out) const;
		// Per vertex bake point, grouped by range in m_result.data.vertices order: its range, its vertex in the range and in
		// m_verts.
		struct VertexBake
		{
			u32 range;
			u32 index;
			u32 vert;
		};
		xr_vector<BakeSample> m_vertex_bake;
		xr_vector<VertexBake> m_vertex_of; // parallel to m_vertex_bake
		// Per texel bake point: its lightmap (m_result.data.texels) and texel.
		struct TexelBake
		{
			u32 map;
			u32 texel;
			float size; // world size of one texel on the bake point's triangle, metres; 0 on a collapsed chart
			u32 tri; // the bake point's triangle
			u32 other; // a split texel's other bake point in m_texel_of, else u32(-1)
		};
		xr_vector<BakeSample> m_texel_bake;
		xr_vector<TexelBake> m_texel_of; // parallel to m_texel_bake: a point per texel, then the far sides of split ones
		u32 m_texel_far_first = 0; // the first far side in m_texel_of
		// Per collapsed chart mesh vertex bake point: its mesh (m_result.data.collapsed) and vertex.
		struct CollapsedBake
		{
			u32 mesh;
			u32 index;
			u32 tri; // the source triangle of the mesh triangle that made the vertex
		};
		xr_vector<BakeSample> m_collapsed_bake;
		xr_vector<CollapsedBake> m_collapsed_of; // parallel to m_collapsed_bake
		// Per tree bake point, grouped by placement and by ascending hemi byte within it: its placement in m_tree_visuals
		// and its vertex in the placement.
		struct TreeBake
		{
			u32 tree;
			u32 index;
		};
		xr_vector<BakeSample> m_tree_bake;
		xr_vector<TreeBake> m_tree_of; // parallel to m_tree_bake
		Ring m_vertex_ring; // over m_vertex_bake
		Ring m_collapsed_ring; // over m_collapsed_bake
		// Per collapsed chart mesh (as PlaceCollapsed built them, until PackCollapsed), per triangle: its source triangle.
		xr_vector<xr_vector<u32>> m_collapsed_tri_src;
		// A texel with every candidate inside geometry: its first candidate's point and normal, and how far from it
		// PackTexels looks for a baked texel to take the light of (FILL_REACH; 0 for a texel without candidates).
		struct HiddenTexel
		{
			u32 map; // m_result.data.texels
			u32 texel;
			Fvector p;
			Fvector n;
			float reach;
		};
		xr_vector<HiddenTexel> m_texel_hidden;
		xr_vector<int> m_vanilla_source; // per triangle: lightmap index, VANILLA_VERTEX or VANILLA_NONE
		xr_vector<Lightmap> m_lightmaps; // per BakeInputs::lightmaps
		xr_vector<u8> m_debris; // per triangle
		// Per triangle: an opaque triangle on the same three points (to 1 mm) facing the other way, u32(-1) for none. Only
		// opaque triangles have one.
		xr_vector<u32> m_twin;
		xr_vector<u8> m_shell; // per triangle: turned by FindShells, m_normal its modelled back
		xr_vector<u32> m_model_tri; // ray model triangle -> triangle
		xr_vector<AlphaMask> m_masks; // per BakeInputs::textures
		// Both caches per ThreadStats::no_trees: [0] with the tree-type triangles, [1] without.
		std::unique_ptr<std::atomic<u32>[]> m_exposure[2]; // per triangle: 0 unknown, else 0x10000 | exposure * 65535
		// per triangle two words: the first 0 unknown, else bit 63 set; per stored hour h, in word h / 12 bits 4 (h % 12)
		// and up the points that see the sun (SunShare)
		std::unique_ptr<std::atomic<u64>[]> m_sun_share[2];
		RayTree* m_ray_tree; // the ray model: every triangle but the debris, see m_model_tri
		// The ray model without the tree-type triangles: the traces under ThreadStats::no_trees go against it. No tree
		// when the level has no such triangles.
		RayModel m_bare;
		mutable std::atomic<u64> m_bad_rays;
		bool m_probe_hit = false;
		Fvector m_probe_point;
		Fvector m_probe_normal;
		shared_str m_probe_map; // ProbeTexel
		u32 m_probe_tx = 0;
		u32 m_probe_ty = 0;
		u32 m_probe_tree_visual = u32(-1); // ProbeTreeHit
		float m_probe_tree_hemi = 0.f;
		float m_ray_range;
		xr_vector<BrickRange> m_ranges; // one per box clipped to the level, or the whole level's
		BrickRange m_range; // their union
		xr_vector<Fbox> m_range_boxes; // m_ranges in metres
		struct Portal
		{
			u32 index; // in the level's portal list
			u32 sector_front;
			u32 sector_back;
			u32 count;
			Fvector v[6];
			Fvector n;
			Fbox box;
		};
		xr_vector<Portal> m_portals; // exterior
		xr_vector<Window> m_windows; // parallel to m_portals
		// The exterior portals as triangles, for CrossedPortal (MeasureSun, the probe).
		CDB::MODEL* m_portal_model;
		xr_vector<Fvector> m_portal_verts;
		xr_vector<u32> m_portal_tri; // portal model triangle -> level portal index
		void BuildPortalModel();
		// Level index of the nearest exterior portal the ray crosses within range, or u32(-1).
		u32 CrossedPortal(CDB::COLLIDER& collider, const Fvector& origin, const Fvector& dir, float range) const;
		xr_vector<Fvector> m_test_dirs; // test rays, cosine-distributed around +z
		xr_vector<Fvector> m_ring_test_dirs; // the same, FIT_TEST_RAYS of them, for ring origins
		xr_vector<Fvector> m_exposure_dirs; // the same for per-triangle exposure
		xr_vector<Fvector> m_model_dirs; // the same, MODEL_RAYS of them, for ModelBytes
		xr_vector<Fvector> m_floor_dirs; // FLOOR_RAYS over the world's lower hemisphere (lower_dirs)
		xr_vector<Fvector> m_sphere_dirs; // BEHIND_RAYS over all directions (sphere_dirs)
		xr_map<u64, FloorCell> m_floor_cells; // the placement's marginal points kept (ThreadStats::floor_cells)
		xr_map<u64, FacingCell> m_facing_cells; // the placement's points moved beyond a facing surface
		xr_map<u64, FacingCell> m_behind_cells; // the placement's points found behind a surface (BehindSurface)
		xr_map<u64, ColourOffCell> m_colour_off_cells; // BakeColour's check, by colour grid cell and axis

		std::thread m_thread;
		std::atomic<bool> m_finished;
		std::atomic<bool> m_cancel;
		std::atomic<u64> m_progress_done;
		std::atomic<u64> m_progress_total;
		std::atomic<LPCSTR> m_stage;
		bool m_succeeded;
	};
}
