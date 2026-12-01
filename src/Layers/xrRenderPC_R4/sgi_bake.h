#pragma once

#include <atomic>
#include <memory>
#include <thread>

#include "sgi_format.h"
#include "sgi_geometry.h"
#include "sgi_bake_rays.h"

// The offline surface GI bake (r__sgi_bake, r__sgi_probe).
namespace sgi
{
	// A hit matches a sample whose normal is within this cosine of the hit's and whose plane is within this distance
	// (metres) beyond its slab.
	const float LOOKUP_COS = .9f;
	const float LOOKUP_TOLERANCE = .02f;

	// A lattice point's place in its brick, x fastest.
	inline u32 LocalPoint(int lx, int ly, int lz, int bx, int by, int bz)
	{
		return u32(lx - bx * int(BRICK_DIM)) + u32(ly - by * int(BRICK_DIM)) * BRICK_DIM +
			u32(lz - bz * int(BRICK_DIM)) * BRICK_DIM * BRICK_DIM;
	}

	// Mean linear luminance (.3/.59/.11 of the 0..1 texel values as the engine shades them, ^ COLOUR_GAMMA) of a DDS
	// file's first mip at most 64 texels on a side, and the chroma of the mean linear colour; with alpha_tested
	// weighted by alpha, at the next larger mip while one has none. BC1-BC3 and 32-bit RGB(A). False with error set, or
	// with error null when alpha_tested and every texel is transparent.
	bool TextureAlbedo(IReader* file, bool alpha_tested, float& albedo, Fvector& chroma, LPCSTR& error);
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

	// A bake's data and what Merge needs to know about it beyond the file's contents.
	struct BakeResult
	{
		Data data;
		// Per range of data.vertices: for an outdoor range, per vertex 1 where the bake looked at it; empty for indoor ones.
		xr_vector<xr_vector<u8>> vertex_evaluated;
		// Per map of data.texels: every texel the bake looked at, ascending, except hidden ones no baked neighbour filled.
		xr_vector<xr_vector<u32>> texel_evaluated;
		// Visuals whose collapsed chart meshes the bake made (data.collapsed holds those it lit), ascending.
		xr_vector<u32> collapsed_evaluated;
		// Keys of the tree placements the bake looked at (data.trees holds those it lit), ascending.
		xr_vector<u64> tree_evaluated;

		void Clear();
	};

	// Takes baked's bricks, vertex ranges, texels, collapsed chart meshes, tree light and boxes into d; drops those of d that lie in
	// baked's boxes, the indoor vertex ranges baked has again, the outdoor vertices, texels and collapsed chart visuals
	// baked evaluated, the tree placements baked looked at. Colour grid and geometry cells whose centre lies in baked's
	// boxes take baked's. Clears baked.
	void Merge(Data& d, BakeResult& baked);

	// One cell and normal axis of a colour grid with its entry.
	struct ColourCell
	{
		Ivector3 cell; // in cells
		u32 axis;
		ColourEntry entry;
		u32 albedo; // ColourGrid::albedo's, 0 unknown
	};
	// The grid of cells of `cell` metres holding cells, at most one per cell and axis; sorts cells. Its albedo list is
	// left empty when no cell has one.
	void BuildColourGrid(float cell, xr_vector<ColourCell>& cells, ColourGrid& out);
	void ColourCells(const ColourGrid& g, xr_vector<ColourCell>& out);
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
		bool whole_level = true;
		Fbox box; // requested in metres, unless whole_level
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
		float portal_grid = 0.f; // share of a sample's rays on probing grids over the windows it sees
		float portal_rays = 0.f; // share of a sample's rays aimed at those windows in quadtree rounds
		float game_hour = 0.f; // hour of the drawn sun when the bake or probe started (CSgi::SunHour), 0..24
		bool sun_known = false;
		Fvector2 sun_hp[24]; // CEnvironment::sun_hp: per whole hour, degrees for Fvector::setHP of the sun's direction
		u32 threads = 1;
		xr_vector<VisualKey> visual_keys; // per visual of the level file: the keys its records carry
		xr_vector<u64> tree_keys; // per visual of the level file: TreeKeys
		xr_vector<u64> lightmap_key; // per lightmap: MapKey::key
		xr_vector<Fbox> lightmap_bounds; // per lightmap: MapKey::bounds
		xr_vector<GeomCell> cells; // GeometryCells of the whole level at GEOM_CELL
		// Box bakes: the loaded level.sgi, unchanged until the bake ends (CSgiBake::Finish); hits outside the baked range
		// read its light.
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
		u32 tree_visuals; // tree placements whose centre lies in the box (PlaceTrees)
		u64 tree_points; // their bake points
		u64 tree_points_hidden; // of those, inside geometry
		u32 tree_visuals_hidden; // placements whose every point was hidden: vanilla kept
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
		u64 texels_filled; // every candidate inside geometry: a baked neighbour's light
		u64 texels_hidden; // every candidate inside geometry and no baked neighbour: vanilla kept
		u64 texels_split; // baked texels with candidates past an occluder from the bake point: a far side lit too
		u64 zone_sites_split; // lattice zone sites (ZoneSite): split texels,
		u64 zone_sites_pair; // neighbouring baked texels with an occluder between their bake points,
		u64 zone_sites_mesh; // collapsed chart mesh edges with an occluder between their ends
		u64 zone_sites_apart; // of all those, lit apart (ZONE_LIGHT_*) after the detection pass: bricks around them
		u64 zone_sites_missed; // not lit apart after the detection pass but after the last pass: no zone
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
		u64 hits_sampled; // light passes: hits resolved through baked samples
		u64 hits_texel; // through baked outdoor texels
		u64 hits_vertex; // through baked outdoor vertices
		u64 hits_mesh; // through the vertices of the collapsed chart meshes
		u64 hits_zone; // of all those, hits on outdoor triangles under a lattice zone that read its samples
		u64 hits_frozen; // through the loaded level.sgi outside the baked range
		u64 hits_fallback; // hits on surfaces without samples: per-triangle exposure
		u64 hits_back_opaque; // light rays ending on the back of an opaque triangle without a twin: no light
		u64 hits_back_twin; // light rays ending on the back of a triangle with a twin: taken as the twin's front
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
		u32 ms_model;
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
		// Valid after Finished() && Succeeded().
		BakeResult& Result() { return m_result; }

	private:
		void LogSummary() const;

		// Names the running stage for r__sgi_status and resets its progress; total 0 for a stage without one.
		void SetStage(LPCSTR name, u64 total = 0);

		struct ThreadStats
		{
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
			u64 rays = 0;
			u64 alpha_passes = 0;
			u64 leaf_passes = 0;
			u64 hits_sampled = 0;
			u64 hits_texel = 0;
			u64 hits_vertex = 0;
			u64 hits_mesh = 0;
			u64 hits_zone = 0;
			u64 hits_frozen = 0;
			u64 hits_fallback = 0;
			u64 hits_back_opaque = 0;
			u64 hits_back_twin = 0;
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
		// Adds the ray counters of a placement stage's workers to the stats.
		void AddPlaceStats(const xr_vector<ThreadStats>& threads);
		bool Place();
		// Per visual whose collapsed triangles (m_collapsed, not debris) have the centre of their bounds in the box: those
		// triangles welded and refined by longest-edge bisection until no edge exceeds COLLAPSED_EDGE, a mesh in
		// m_result.data.collapsed with a bake point per vertex (m_collapsed_bake, m_collapsed_of); lit by PackCollapsed.
		void PlaceCollapsed(const Fbox& box);
		// A bake point per vertex of the vertex-lit indoor visuals whose centre lies in the box and per vertex in the box of
		// the outdoor ones (m_vertex_bake, m_vertex_of, m_result.data.vertices).
		void PlaceVertices(const Fbox& box);
		// Per tree placement (m_tree_visuals) whose vertices' centre lies in the box: bake points at up to TREE_POINTS of
		// its vertices, evenly over them by ascending hemi byte (m_tree_bake, m_tree_of); lit by PackTrees.
		void PlaceTrees(const Fbox& box);
		// TexelCandidates (sgi_geometry.h) of the outdoor sector's lightmapped triangles in the box (not trees, not
		// debris), points in transparent texels of alpha-tested shaders or outside the box left out; maps are m_lightmaps.
		void OutdoorTexels(const Fbox& box, xr_vector<OutdoorTexel>& out, xr_vector<TexelPoint>& points,
		                   TexelMisses* misses = nullptr) const;
		// Per outdoor lightmap texel in the box: the first candidate of its bake side (TexelSides) is its bake point
		// (m_texel_bake, m_result.data.texels), a texel with no open side goes to m_texel_hidden. A texel with a far side
		// gets a second bake point after all the first ones, at the far side's first candidate. Texels with a far side and
		// neighbouring texels with an occluder between their bake points are lattice zone sites (m_zone_sites).
		void PlaceTexels(const Fbox& box);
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
		bool BakeLight();
		// The light stage's working data, shared by its steps (sgi_bake_light.cpp).
		struct LightState;
		// BakeLight's steps, in the order it runs them; LightPasses runs SmoothPass after each pass.
		void IndexBakePoints(LightState& ls);
		// The loaded level.sgi's bricks outside the baked range, its texel maps by lightmap and its outdoor vertex ranges
		// by visual, for the hits that find no bake point of this bake.
		void IndexFrozen(LightState& ls);
		void AllocateLight(LightState& ls);
		void FindNeighbours(LightState& ls);
		// The direct sun of samples first .. end of ls.
		void DirectSun(LightState& ls, u32 first, u32 end);
		void AimWindows(LightState& ls);
		// The light passes; after the detection pass (ZONE_DETECT_PASS) the lattice zones (DetectZones, PlaceZones,
		// AppendZoneSamples, their direct sun and the passes up to it) join the later ones.
		void LightPasses(LightState& ls, CTimerBase& timer);
		struct ZoneSite;
		// Whether the light in buffer buf of ls lights zone site z's two bake points apart (LightApart on their sky
		// visibility or their mean bounced sun).
		bool SiteApart(const LightState& ls, const ZoneSite& z, u32 buf) const;
		// The zone sites the light in buffer buf lights apart (SiteApart): m_zone_bricks; each site's verdict in
		// ls.site_apart.
		void DetectZones(LightState& ls, u32 buf);
		// The samples of the bricks from m_zone_first appended to ls after its count, those bricks in its brick index and
		// the triangles under m_zone_bricks flagged in ls.zoned, its buffers grown to hold them; returns their first.
		u32 AppendZoneSamples(LightState& ls);
		void SmoothPass(LightState& ls, u32 pass);
		// The last light pass's ray spikes (LightState::spikes) into m_stats, after its smoothing.
		void SpikeStats(LightState& ls);
		// r__sgi_bake_trace: the samples nearest its point, after FindNeighbours; logged after each light pass, with the
		// last pass's rays by what they hit.
		void TraceSelect(LightState& ls);
		void TraceReport(const LightState& ls, u32 pass) const;
		// What sample s of ls is: a lattice, vertex, texel, collapsed chart mesh vertex or lattice zone sample.
		LPCSTR SampleKind(const LightState& ls, u32 s) const;
		// m_result.data.colour from the lit outdoor bake points: per cell of COLOUR_CELL and the axis their normal lies
		// closest to, the sums of their bounced sky light's RGB and sky visibility (without the light straight from the
		// sky) and of their mean daily sun bounce, then a 3x3x3 box blur of the sums over the cells of the same axis. Before PackVertices, which renumbers the vertex ranges.
		void BakeColour(const LightState& ls);
		// m_result.data.canopy: for the colour grid's cells and the CANOPY_ABOVE cells above each, inside the bake's range,
		// rays from the cell centre over the upper hemisphere through tree crowns only (an opaque leaf texel passes
		// m_inputs.leaf_pass of the light, alpha-tested texels all of it); a ray meeting other geometry is left out. After
		// BakeColour.
		void BakeCanopy();
		void PackBricks(const LightState& ls);
		void PackVertices(const LightState& ls);
		void PackTexels(const LightState& ls);
		// Lights of the collapsed chart meshes; a hidden vertex takes its lit neighbours' mean, triangles with a vertex no
		// light reached are left out, then unused vertices and empty meshes.
		void PackCollapsed(const LightState& ls);
		// The lit tree placements (m_result.data.trees): a placement's points in TREE_BINS groups of consecutive ones, the
		// hidden ones left out; a placement with none lit is left out (vanilla).
		void PackTrees(const LightState& ls);
		void AddLightStats(const LightState& ls);
		// Direct sun on the indoor surfaces in the box at each measured hour, per exterior portal it came through, and
		// the sun entering through each portal's opening; logged only.
		bool MeasureSun();
		void Probe();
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
		// Probe: the samples at the 8 lattice corners around q placed again as Place does, and what rays from their bake
		// points hit first.
		void ProbeBakePoints(const Fvector& q, ThreadStats& ts);
		// Probe: the patch of triangle tri at the 8 lattice corners around q split over the region grid as PlaceBrick
		// splits it from the triangles in tri's plane: the parts by cell and the links between cells.
		void ProbePatchSplit(const Fvector& q, u32 tri, ThreadStats& ts);
		LPCSTR ShaderName(u32 tri) const;
		// False when the point lies inside geometry or behind a one-sided wall. open: share of the visible sky that the
		// point sees, relative to an unoccluded point with the same normal.
		bool TestPoint(const Fvector& p, const Fvector& n, u32 seed, ThreadStats& ts, float& open) const;
		// Nearest hit within range that is not a transparent texel of an alpha-tested triangle nor a leaf texel the ray
		// passes (LeafPass); false when the ray escapes. After MAX_ALPHA_LAYERS such layers the last one is the hit, as
		// SunVisible blocks the sun there.
		bool Trace(const Fvector& origin, const Fvector& dir, ThreadStats& ts, Hit& hit, float range) const;
		// The nearest ray model triangle closer than range, whatever its texel. A ray with a NaN in it hits nothing and
		// is counted in m_bad_rays.
		bool Nearest(const Fvector& origin, const Fvector& dir, float range, ThreadStats& ts, RayTree::Hit& hit) const;
		bool Trace(const Fvector& origin, const Fvector& dir, ThreadStats& ts, Hit& hit) const
		{
			return Trace(origin, dir, ts, hit, m_ray_range);
		}
		// Whether the sun from direction dir reaches origin: transparent texels let it through, any opaque texel blocks it,
		// leaves included (as the engine's shadow maps), and so do more than MAX_ALPHA_LAYERS layers. blocker, when
		// given, gets the triangle that stopped it (u32(-1) for too many layers) and t its distance.
		bool SunVisible(const Fvector& origin, const Fvector& dir, ThreadStats& ts, u32* blocker = nullptr,
		                float* t = nullptr) const;
		// Direction towards the sun at a game hour of day (0..24), as CEnvironment::calculate_config_sun_dir.
		Fvector SunAt(float hour) const;
		// Share of SUN_TRI_POINTS points of the triangle that see the sun around stored hour h, from the triangle's side
		// facing it; cached per triangle.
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
		// Cosine-weighted share of the sky above the horizon seen from the triangle's centre, cached per triangle.
		float Exposure(u32 tri, ThreadStats& ts) const;
		Fbox TriBox(u32 tri) const;
		// The baked brick range in metres.
		Fbox RangeBox() const;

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
		xr_vector<u8> m_no_samples; // per triangle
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
		// A tree-type visual with a placement key (Inputs::tree_keys): its vertices are m_verts first .. first + count - 1.
		struct TreeVisual
		{
			u32 visual;
			u32 first;
			u32 count;
			u32 vertex; // its first vertex in m_tree_normal and m_tree_hemi
		};
		xr_vector<TreeVisual> m_tree_visuals;
		xr_vector<Fvector> m_tree_normal; // per vertex of m_tree_visuals, placed
		xr_vector<u8> m_tree_hemi; // per vertex of m_tree_visuals: its hemi byte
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
		// Per collapsed chart mesh (as PlaceCollapsed built them, until PackCollapsed), per triangle: its source triangle.
		xr_vector<xr_vector<u32>> m_collapsed_tri_src;
		// Texels whose first candidate lies inside geometry: given a baked neighbour's light after the light passes.
		xr_vector<std::pair<u32, u32>> m_texel_hidden; // lightmap (m_result.data.texels), texel
		xr_vector<int> m_vanilla_source; // per triangle: lightmap index, VANILLA_VERTEX or VANILLA_NONE
		xr_vector<Lightmap> m_lightmaps; // per BakeInputs::lightmaps
		xr_vector<u8> m_debris; // per triangle
		// Per triangle: an opaque triangle on the same three points (to 1 mm) facing the other way, u32(-1) for none. Only
		// opaque triangles have one.
		xr_vector<u32> m_twin;
		xr_vector<u32> m_model_tri; // ray model triangle -> triangle
		xr_vector<AlphaMask> m_masks; // per BakeInputs::textures
		std::unique_ptr<std::atomic<u32>[]> m_exposure; // per triangle: 0 unknown, else 0x10000 | exposure * 65535
		// per triangle two words: the first 0 unknown, else bit 63 set; per stored hour h, in word h / 12 bits 4 (h % 12)
		// and up the points that see the sun (SunShare)
		std::unique_ptr<std::atomic<u64>[]> m_sun_share;
		RayTree* m_ray_tree; // the ray model: every triangle but the debris, see m_model_tri
		mutable std::atomic<u64> m_bad_rays;
		bool m_probe_hit = false;
		Fvector m_probe_point;
		Fvector m_probe_normal;
		shared_str m_probe_map; // ProbeTexel
		u32 m_probe_tx = 0;
		u32 m_probe_ty = 0;
		float m_ray_range;
		BrickRange m_range;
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
		xr_vector<Fvector> m_exposure_dirs; // the same for per-triangle exposure

		std::thread m_thread;
		std::atomic<bool> m_finished;
		std::atomic<bool> m_cancel;
		std::atomic<u64> m_progress_done;
		std::atomic<u64> m_progress_total;
		std::atomic<LPCSTR> m_stage;
		bool m_succeeded;
	};
}
