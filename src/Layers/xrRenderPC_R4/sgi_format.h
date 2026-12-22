#pragma once

// The baked surface GI of a level (level.sgi and the files beside it) and its encoding.
namespace sgi
{
	// Version of the files' chunk table (Data::Load), shared by every file kind; each chunk carries its own version.
	static const u32 FORMAT_VERSION = 21;
	static const u32 BRICK_DIM = 4; // lattice points per brick and axis
	static const u32 BRICK_POINTS = BRICK_DIM * BRICK_DIM * BRICK_DIM;
	static const u32 BLOCK_DIM = 4; // bricks per block and axis
	static const u32 BLOCK_BRICKS = BLOCK_DIM * BLOCK_DIM * BLOCK_DIM;
	static const u32 MAX_SAMPLES = 31; // per lattice point; 5 bits of the GPU point entry (sgi.cpp Upload)
	// Whole hours of environment/sun_positions.ltx the bake keeps the sun (the moon at night) for, from 00:00.
	// Mirrored in shaders/r3/sgi_lookup.h.
	static const u32 SUN_HOURS = 24;
	// Sun bytes 1..255 span this many stops below the exponent's value (PackSun); the value bakes write (Encoding).
	static const float SUN_STOPS = 10.f;
	// level.sgi stores the sun hours of texels and vertices as a scale on a day curve shared per square block of
	// 2^TEXEL_BLOCK_SHIFT texels of a lightmap and per run of VERTEX_RUN consecutive vertices of a range; the values
	// bakes write (each file carries its own).
	static const u32 TEXEL_BLOCK_SHIFT = 2;
	static const u32 VERTEX_RUN = 4;

	// Why a lattice point lost patches, per point (debug views).
	enum : u8
	{
		LOST_OVERFLOW = 1, // more than MAX_SAMPLES patches
		LOST_HIDDEN = 2, // a patch had every bake point candidate inside geometry; it is stored as a hidden sample
	};

	// A sample as the GPU reads it, geometry and light in three textures:
	// normal: octahedral unit normal, x | y << 16, 16-bit unorm each
	// plane:  bits 0-15 the plane's offset from the lattice point along the normal, snorm of offset / (2 * spacing);
	//         bits 16-23 and 24-31 the slab below and above the plane in whole millimetres
	// info:   bits 0-7 openness * 255; bits 8-15 unused; bit 16 INFO_HIDDEN: no light (inside geometry); bit 17
	//         INFO_BARE: lit without tree-type occluders, the trees file's shade applies; bits 24-31 the exponent of
	//         sun (PackSun)
	// light:  half floats, two per u32 (low half first): the L1 incident radiance under a uniform white sky of radiance
	//         1, bounces included
	// sun:    the bounced sun irradiance at the sample normal per unit sun irradiance at each of the SUN_HOURS game
	//         hours, byte h (low byte of sun[0] first): 0 for none, else 2^((b - 1) / 254 * stops - stops) *
	//         2^((info >> 24) - 128), stops = Encoding::sun_stops (PackSun)
	// colour: the display chroma (DisplayChroma) of the sky light and of the bounced sun light received (PackColour)
	// region: where the sample's surface lies around its lattice point, as a box over the two world axes other than its
	//         normal's dominant one (SampleAxis, RegionAxes), in REGION_STEPS steps over -spacing..spacing: bits 0-3 and
	//         4-7 the first axis's low and high step, 8-11 and 12-15 the second's. Coplanar surfaces a lattice point's
	//         support holds apart (two floors under a wall) are separate samples with their own regions; bits 16-31: 0,
	//         or a line keeping the region off the others' (RegionLine): bits 16-23 its angle, 24-31 its offset (1..255).
	//         The GPU gets bits 16-31 in a texture of their own (s_sgi_lines).
	// The GPU reads normal, plane offset with region, slab and info bytes and colour regrouped as one uint4 texel, light
	// with sun[0..1] as another and sun[2..5] as a third (sgi.cpp Upload).
	struct Sample
	{
		u32 normal;
		u32 plane;
		u32 info;
		u32 colour;
		u32 light[2];
		u32 sun[6];
		u32 region;
	};

	// A sample in level.sgi: light as L[0]'s half with L[1..3] as signed bytes over -2..2 times L[0], sun as 6 bits per
	// stored hour (0 none, 1..63 over the byte's 1..255), the other fields whole.
	static const u32 SAMPLE_FILE_BYTES = 43;

	static const u32 REGION_STEPS = 15;
	static const u32 REGION_FULL = 0xF0F0;
	static const u32 REGION_LINE_ANGLES = 256;
	static const float REGION_LINE_RANGE = 1.41421356f; // the line's offsets span -range..range spacings

	static const u32 INFO_HIDDEN = 1u << 16;
	static const u32 INFO_BARE = 1u << 17; // a lattice zone sample: an outdoor record (Sample::info)

	// Two chromas (colour / its luminance) as bytes: per chroma log2 of r and of b over -range..range (128 white), sky in
	// bits 0-15, sun in 16-31; g follows from luminance 1; range = Encoding::colour_range. The value bakes write.
	static const float COLOUR_RANGE = 3.f;
	// Texture values as the shaders see them are linear reflectance ^ (1 / COLOUR_GAMMA); stored chromas are display
	// chromas, the linear light's ^ (1 / COLOUR_GAMMA).
	static const float COLOUR_GAMMA = 2.2f;

	// Decode parameters of a file (its ENCODING chunk); the shaders get the scene's as sgi_encoding.
	struct Encoding
	{
		float sun_stops = SUN_STOPS;
		float colour_range = COLOUR_RANGE;

		bool operator==(const Encoding& o) const { return sun_stops == o.sun_stops && colour_range == o.colour_range; }
	};

	Fvector UnpackNormal(u32 packed);
	float HalfToFloat(u16 h);
	u16 FloatToHalf(float f); // rounds to nearest; non-negative finite input
	// Sets sun[0..5] and the exponent in info bits 24-31 (Sample::sun, Sample::info).
	void PackSun(const Encoding& e, const float hours[SUN_HOURS], u32 sun[6], u32& info);
	float UnpackSun(const Encoding& e, const u32 sun[6], u32 info, u32 hour);
	// Sample::plane's offset of the plane along the normal, in metres, at lattice spacing c.
	inline float PlaneOffset(u32 plane, float c) { return float(s16(plane & 0xFFFF)) / 32767.f * 2.f * c; }
	// The dominant axis (0 x, 1 y, 2 z) of a packed normal, from its integer octahedral coordinates so that the shaders
	// (sgi_sample_axis in shaders/r3/sgi_lookup.h) pick the same; ties go to the lower axis.
	u32 SampleAxis(u32 normal);
	// The two axes of a region for a dominant axis, in ascending order.
	inline void RegionAxes(u32 axis, u32& a, u32& b)
	{
		a = axis == 0 ? 1u : 0u;
		b = axis == 2 ? 1u : 2u;
	}
	// A region's line at lattice spacing c: false for none, else its angle and offset; the sample's surface lies where
	// cos(angle) * rel[a] + sin(angle) * rel[b] >= offset, a and b the region axes (RegionAxes).
	inline bool RegionLine(u32 region, float c, float& angle, float& offset)
	{
		const u32 line = region >> 16;
		if (!line)
			return false;
		angle = float(line & 0xFF) * (PI_MUL_2 / float(REGION_LINE_ANGLES));
		offset = (float(line >> 8) - 128.f) / 127.f * REGION_LINE_RANGE * c;
		return true;
	}
	// Whether rel (from the lattice point) lies within tolerance of the region's box at lattice spacing c, and on its
	// line's side.
	bool InRegion(u32 region, u32 axis, const Fvector& rel, float c, float tolerance);
	// Sample::light as the four floats L1 incident radiance is made of.
	inline void UnpackSky(const u32 light[2], float L[4])
	{
		for (u32 k = 0; k < 2; ++k)
		{
			L[k * 2] = HalfToFloat(u16(light[k]));
			L[k * 2 + 1] = HalfToFloat(u16(light[k] >> 16));
		}
	}
	// Luminance weights of the albedo and the chroma.
	inline float Luminance(const Fvector& c) { return .3f * c.x + .59f * c.y + .11f * c.z; }
	Fvector UnpackColour(const Encoding& e, u32 colour, bool sun);
	// Angle in degrees between the sun directions of two CEnvironment::sun_hp entries.
	float SunAngle(const Fvector2& a, const Fvector2& b);
	// Degrees a bake's sun path may differ from the environment's per hour.
	static const float SUN_PATH_TOLERANCE = 1.f;
	// The hours where two sun paths differ by more than SUN_PATH_TOLERANCE, as "08:00 4.7, 09:00 4.4" (degrees); empty
	// when none does.
	xr_string SunPathDeviation(const Fvector2 a[SUN_HOURS], const Fvector2 b[SUN_HOURS]);
	// The chroma of an RGB colour; white when it is black.
	Fvector Chroma(const Fvector& rgb);
	// The game hour of day (0..24) as the two neighbouring stored hours (23 then 0 around midnight) and their weights.
	void SunHours(float hour, u32& h0, u32& h1, float& w0, float& w1);
	// Sky visibility as sgi_hemi in shaders/r3/sgi_lookup.h encodes it, without the hemi scale.
	float Encode(float V, float anchor, float gamma);
	// Hemi above knee approaching 1 instead of clipping there, same value and slope at the knee (sgi_shoulder in
	// shaders/r3/sgi_shoulder.h); a knee of 1 or more leaves the hemi unchanged.
	float Shoulder(float hemi, float knee);

	struct Brick
	{
		Ivector3 coord; // in bricks
		u8 counts[BRICK_POINTS]; // samples per lattice point, x fastest, then y, then z
		u8 lost[BRICK_POINTS]; // LOST_* per lattice point
		xr_vector<Sample> samples; // lattice point order
	};

	// Light of a vertex of a vertex-lit visual: the runtime writes its hemi into the vertex.
	struct VertexLight
	{
		float sky; // sky visibility at the vertex normal: irradiance / pi under a white sky of radiance 1, bounces included
		// bits 24-31 the exponent of sun (PackSun). Indoor: INFO_HIDDEN, the visual's mean, the vertex was inside geometry.
		// Outdoor: bits 0-7 the share of the baked hemi against vanilla's * 255 (the bake writes 255; 0 for vertices outside
		// the box or inside geometry)
		u32 info;
		u32 sun[6]; // as Sample::sun
		u32 colour; // as Sample::colour
	};

	// Where a vertex lay when baked: its position within VertexRange::bounds (PackPoint) and its normal as level.geom
	// held it (PackNormal8).
	struct VertexPoint
	{
		u32 point[2];
		u16 normal;
	};

	// The vertices of one vertex-lit visual, one light each. It applies to the loaded visual whose VisualKey::vertices
	// is its key (sgi_geometry.h) by vertex index; otherwise CSgi::MatchLevel gives the loaded vertices the light of
	// the stored ones at their positions.
	struct VertexRange
	{
		u64 key = 0;
		Fbox bounds; // of its vertices when baked
		bool outdoor = false; // in the outdoor sector: blends with vanilla by the share in VertexLight::info
		xr_vector<VertexLight> lights; // per vertex
		xr_vector<VertexPoint> points; // per vertex
		// Not in the file: the visual it applies to (its index in the level file's visual list), its level.geom vertex
		// buffer and base vertex; set by the bake and by CSgi::MatchLevel.
		u32 visual = u32(-1);
		u32 vb = 0;
		u32 base = 0;
	};

	// Light of one texel of an outdoor-sector hemi lightmap: the runtime writes its hemi into the
	// lightmap's alpha. level.sgi stores the texels as runs and the rest after them, in this order.
	struct TexelLight
	{
		u32 texel; // y * width + x
		// bits 0-15 the sky visibility at the triangle normal (as VertexLight::sky) as a half float; bits 16-23 the share
		// of the baked hemi against vanilla's * 255 (the bake writes 255); bits 24-31 the exponent of sun (PackSun)
		u32 info;
		u32 sun[6]; // as Sample::sun
		u32 point[2]; // its bake point on the surface, 21 bits per axis within TexelMap::bounds (PackPoint)
		u16 normal; // the surface normal there (PackNormal8)
	};

	// The baked texels of one hemi lightmap. Its texels apply by index while key is the loaded level's MapKey::key for
	// name (sgi_geometry.h); otherwise CSgi::MatchLevel moves them to the texels whose surface lies at their points.
	struct TexelMap
	{
		shared_str name; // as the level's shaders name it (lmap#N_2, or a terrain colour map)
		u32 width = 0;
		u32 height = 0;
		u64 key = 0;
		Fbox bounds; // MapKey::bounds when baked: the frame of TexelLight::point
		xr_vector<TexelLight> texels; // by ascending texel
	};

	void PackPoint(const Fbox& frame, const Fvector& p, u32 out[2]);
	Fvector UnpackPoint(const Fbox& frame, const u32 q[2]);
	// A unit normal as octahedral bytes, x | y << 8.
	u16 PackNormal8(const Fvector& n);
	Fvector UnpackNormal8(u16 packed);

	// Outdoor triangles of one visual on collapsed lightmap charts, refined into a mesh whose vertices carry baked light:
	// the renderer draws it into the mask and its hemi stands for those pixels' (CSgi::CollapsedDraws).
	struct CollapsedMesh
	{
		u64 key = 0; // VisualKey::surface of the visual whose triangles these are
		// Not in the file: that visual's index in the level file's visual list (bake, MatchLevel), u32(-1) when the
		// loaded level has no visual of its key.
		u32 visual = u32(-1);
		xr_vector<Fvector> positions; // world
		xr_vector<VertexLight> lights; // per position, as an outdoor vertex range's
		xr_vector<u16> indices; // three per triangle, into positions
		xr_vector<u16> normals; // per position, its bake point's normal (PackNormal8)
	};

	// A tree-type visual (MT_TREE_ST, MT_TREE_PM) shares its vertices, whose hemi byte holds the model's own occlusion,
	// with every placement of the model; a placement's light is its hemi scale and bias on that byte. The bake lights
	// up to TREE_POINTS of a placement's vertices, spread over the hemi byte's range and the placement's lowest metres
	// among them, and keeps those outside geometry as up to TREE_BINS groups of consecutive hemi bytes; the runtime fits
	// the placement's scale and bias to the groups' hemi.
	static const u32 TREE_POINTS = 64;
	static const u32 TREE_BINS = 8;

	struct TreeBin
	{
		// * 65535: the mean hemi byte of its points / 255, or for a placement of tree_model_placements the mean of their
		// model sky visibility (TreeModel::sky), which the runtime Encodes
		u16 hemi;
		u16 sky; // half float: their mean sky visibility at the vertex normal (as VertexLight::sky)
		u32 info; // bits 0-7 its points lit (not inside geometry); bits 24-31 the exponent of sun (PackSun)
		u32 sun[6]; // their mean sun hours, as Sample::sun
	};
	static_assert(sizeof(TreeBin) == 32, "TreeBin: the stored bytes");

	// The light of one placement. It applies to the loaded tree-type visual whose TreeKeys key is its key
	// (sgi_geometry.h); CSgi::MatchLevel gives it to others by shape, origin and box too.
	struct TreeLight
	{
		u64 key = 0;
		u64 shape = 0; // TreeRange::shape
		Fvector origin = {0.f, 0.f, 0.f}; // TreePlace::origin
		Fbox box; // TreePlace::box
		xr_vector<TreeBin> bins; // 1..TREE_BINS, by ascending hemi
		u32 visual = u32(-1); // not in the file: its index in the level file's visual list (bake, CSgi::MatchLevel)
	};

	// A solid tree-type model (not moved by the wind) lit alone: per vertex its sky visibility over the model's up past
	// its own placement's triangles; the runtime gives its vertices that Encode'd as their hemi byte in place of
	// vanilla's Nh.w. It applies to the loaded vertex ranges whose TreeRange key is its key (sgi_geometry.h), else to
	// those of its shape vertex by vertex: the one at the loaded vertex's position whose normal is the closest.
	struct TreeModel
	{
		u64 key = 0;
		u64 shape = 0; // TreeRange::shape
		xr_vector<u16> sky; // per vertex of the range, V * 65535
		xr_vector<u32> vanilla; // the vertices that keep vanilla's byte (no valid bake point), ascending
		xr_vector<Fvector> positions; // per vertex, in the model's space
		xr_vector<u16> normals; // per vertex, in the model's space (PackNormal8)
	};

	// The colour grid: the bounced light's chroma on outdoor surfaces per world cell and normal axis; the light straight
	// from the sky is white.
	static const u32 COLOUR_BLOCK_DIM = 4; // cells per block and axis: one bit each of a 64-bit mask
	static const u32 COLOUR_AXES = 6; // +x, -x, +y, -y, +z, -z

	// The axis of COLOUR_AXES a normal lies closest to.
	inline u32 ColourAxis(const Fvector& n)
	{
		const float a[3] = {_abs(n.x), _abs(n.y), _abs(n.z)};
		const u32 k = a[0] >= a[1] && a[0] >= a[2] ? 0 : (a[1] >= a[2] ? 1 : 2);
		return k * 2 + ((&n.x)[k] < 0.f ? 1 : 0);
	}

	// One cell and axis of the colour grid, from the outdoor bake points whose normal lies closest to the axis.
	struct ColourEntry
	{
		u32 colour; // as Sample::colour, of the bounced sky light and of the bounced sun light
		// Half floats, low first: the mean sky visibility of the bounced sky light (as VertexLight::sky) and the mean daily
		// sun bounce per unit sun irradiance (the mean of the hours PackSun takes).
		u32 means;
	};

	// 4x4x4 cells; per axis a bit per cell with an entry, bit x + 4 * y + 16 * z of the cell within the block. Its entries
	// follow those of the blocks before it, by axis, then by bit.
	struct ColourBlock
	{
		Ivector3 coord; // in blocks
		u64 mask[COLOUR_AXES];
	};

	// The order of ColourGrid::blocks: by z, then y, then x.
	inline bool ColourBlockBefore(const Ivector3& a, const Ivector3& b)
	{
		if (a.z != b.z)
			return a.z < b.z;
		if (a.y != b.y)
			return a.y < b.y;
		return a.x < b.x;
	}
	inline int FloorDiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
	// The block of a cell, and the cell's bit in its block's mask.
	inline Ivector3 ColourBlockOf(const Ivector3& c)
	{
		const int D = int(COLOUR_BLOCK_DIM);
		return {FloorDiv(c.x, D), FloorDiv(c.y, D), FloorDiv(c.z, D)};
	}
	inline u32 ColourBit(const Ivector3& c)
	{
		const int D = int(COLOUR_BLOCK_DIM);
		const Ivector3 b = ColourBlockOf(c);
		return u32(c.x - b.x * D) + u32(c.y - b.y * D) * COLOUR_BLOCK_DIM +
			u32(c.z - b.z * D) * COLOUR_BLOCK_DIM * COLOUR_BLOCK_DIM;
	}

	inline u32 BitCount(u64 v)
	{
		u32 n = 0;
		for (; v; v &= v - 1)
			n++;
		return n;
	}

	struct ColourGrid
	{
		float cell = 0.f; // metres; 0: no grid
		xr_vector<ColourBlock> blocks; // ColourBlockBefore order
		xr_vector<ColourEntry> entries;
		// Per entry, or empty: the mean albedo of its bake points (PackAlbedo), 0 where unknown.
		xr_vector<u32> albedo;

		void Clear()
		{
			cell = 0.f;
			blocks.clear();
			entries.clear();
			albedo.clear();
		}
	};
	// Linear RGB albedo from bytes of each channel ^ (1 / COLOUR_GAMMA), r | g << 8 | b << 16; never 0.
	Fvector UnpackAlbedo(u32 packed);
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
	// A grid's cells in its entry order.
	void ColourCells(const ColourGrid& g, xr_vector<ColourCell>& out);

	// The canopy grid: per world cell near outdoor surfaces, the share of the sky reaching the cell's centre through tree
	// crowns (a bake ray passes an opaque leaf texel with the bake's leaf pass chance) as a function over the upper
	// hemisphere, T(d) = a + b d.y + c d.x + e d.z clamped to 0..1. Directions other geometry blocks are left out of the
	// fit: the runtime's cform rays find that geometry themselves.
	static const float CANOPY_SCALE = 64.f; // a, b, c, e as signed bytes of value * CANOPY_SCALE
	// 4x4x4 cells, a bit per cell with an entry as ColourBlock's; its entries follow those of the blocks before it, by bit.
	struct CanopyBlock
	{
		Ivector3 coord; // in blocks
		u64 mask;
	};
	struct CanopyGrid
	{
		float cell = 0.f; // metres; 0: no grid
		xr_vector<CanopyBlock> blocks; // ColourBlockBefore order
		xr_vector<u32> entries; // a in bits 0-7, b 8-15, c 16-23, e 24-31

		void Clear()
		{
			cell = 0.f;
			blocks.clear();
			entries.clear();
		}
	};
	// T(d) of an entry for an upward direction d.
	float CanopyTransmission(u32 packed, const Fvector& d);

	// Per world cell, a fingerprint of the level's static triangles whose centroid lies in it (sgi_geometry.h
	// GeometryCells): where the loaded level's geometry differs from the bake's.
	static const float GEOM_CELL = 4.f; // metres; the value bakes write (each file carries its own)
	struct GeomCell
	{
		Ivector3 coord; // in cells
		u64 hash;
	};
	struct GeomCells
	{
		float cell = 0.f; // metres; 0: none
		xr_vector<GeomCell> list; // the cells with triangles whose centre lies in the baked boxes

		void Clear()
		{
			cell = 0.f;
			list.clear();
		}
	};

	// The change the tree-type visuals make to the light of the outdoor scene records (texels, outdoor vertices,
	// collapsed chart mesh vertices; the scene bakes them without), per world cell and normal axis (ColourAxis) in
	// blocks as the colour grid's. A record takes the cells of its axis around its point that have an entry, blended by
	// distance (CSgi::SetShade); the bake stores every cell axis it tested, so a missing one has no record of the axis
	// or lies past the flood.
	struct ShadeGrid
	{
		float cell = 0.f; // metres; 0: no grid
		xr_vector<ColourBlock> blocks; // ColourBlockBefore order
		xr_vector<u16> sky; // per entry: the factor on the sky visibility (as VertexLight::sky), PackShadeSky
		// Per entry SUN_HOURS bytes: the factor on the sun bounce of each stored hour, PackShadeSun. The file holds an
		// entry's bytes once when they are all equal and not at all when they are all the byte of 1.
		xr_vector<u8> sun;
		// The finer level, the same way: cells of half the size inside the cells the bake refined (those the trees
		// leave dim). An entry there replaces the blend of the cells above it around its own centre
		// (ShadeIndex::Change).
		xr_vector<ColourBlock> fine_blocks;
		xr_vector<u16> fine_sky;
		xr_vector<u8> fine_sun;

		u32 Count() const { return u32(sky.size()); }
		u32 FineCount() const { return u32(fine_sky.size()); }
		void Clear()
		{
			cell = 0.f;
			blocks.clear();
			sky.clear();
			sun.clear();
			fine_blocks.clear();
			fine_sky.clear();
			fine_sun.clear();
		}
	};
	float ShadeSky(u16 packed); // / 32768
	u8 PackShadeSun(float factor); // factor = 2 (byte / 255)^2
	float ShadeSun(u8 packed);

	// A ShadeGrid's entries by cell and normal axis; the grid must outlive it.
	class ShadeIndex
	{
	public:
		explicit ShadeIndex(const ShadeGrid& grid);
		bool Valid() const { return m_valid; }
		// The entries of n's axis (ColourAxis) in the 8 cells around p that have one: their entry indices and
		// their trilinear weights, divided by the weights' sum; returns their count.
		u32 Corners(const Fvector& p, const Fvector& n, u32 entry[8], float weight[8]);
		// The factors on the sky visibility and on the sun bounce of each stored hour at p: those entries blended, and
		// where the 8 finer cells around p have entries, theirs by their trilinear weights with that blend for the
		// rest; false when there are none.
		bool Change(const Fvector& p, const Fvector& n, float& sky, float sun[SUN_HOURS]);
		// The entry of a cell and axis, of the grid's cells or of the finer ones; u32(-1) for none.
		u32 Entry(bool fine, int x, int y, int z, u32 axis) { return (fine ? m_fine : m_coarse).Entry(x, y, z, axis); }

	private:
		// One level's blocks: per block and axis its first entry, and the block last looked up.
		struct Level
		{
			const xr_vector<ColourBlock>* blocks = nullptr;
			xr_vector<u32> first;
			Ivector3 last_coord = {0, 0, 0};
			u32 last_block = u32(-2); // the block at last_coord, u32(-1) for none, u32(-2) before the first lookup
			bool Build(const xr_vector<ColourBlock>& of, u32 entries);
			u32 Entry(int x, int y, int z, u32 axis);
		};
		const ShadeGrid& m_grid;
		Level m_coarse, m_fine;
		bool m_valid = false;
		bool m_fine_valid = false;
	};

	// A hemi lightmap's DDS file as the runtime patches its alpha: BC2, BC3 or 32-bit with alpha, every mip.
	struct AlphaImage
	{
		u32 format = 0; // 2 BC2, 3 BC3, 4 32-bit
		u32 width = 0;
		u32 height = 0;
		u32 alpha_byte = 0; // 32-bit: the byte of a texel that holds alpha
		xr_vector<u8> data; // the texels of every mip, the top one first, as in the file
		xr_vector<size_t> mip_offset; // into data
		xr_vector<u32> mip_pitch; // bytes per row of 4x4 blocks (BC) or of texels (32-bit)

		u32 Mips() const { return u32(mip_offset.size()); }
		u32 MipWidth(u32 mip) const { return _max(1u, width >> mip); }
		u32 MipHeight(u32 mip) const { return _max(1u, height >> mip); }
		// Alpha of every texel of a mip, rows top first.
		void DecodeAlpha(u32 mip, xr_vector<u8>& alpha) const;
		// Colour and alpha of every texel of a mip of a BC2 or BC3 image as R8G8B8A8, rows top first.
		void DecodeRgba(u32 mip, xr_vector<u8>& rgba) const;
	};
	// False with error set when the file is not a DDS of those formats or is truncated.
	bool ReadAlphaImage(IReader* file, AlphaImage& out, LPCSTR& error);
	// The size of a DDS image; false when the file is not one.
	bool DdsSize(IReader* file, u32& width, u32& height);
	// The alpha format of a DDS file of at least 128 bytes: 1 BC1, 2 BC2, 3 BC3, 4 32-bit with alpha, 0 none of these;
	// offset is where its texels start.
	int DdsAlphaFormat(const u8* d, size_t size, size_t& offset);
	// Alpha of the 16 texels of a BC1 (format 1), BC2 (2) or BC3 (3) block, rows first.
	void DecodeAlphaBlock(int format, const u8* b, u32 alpha[16]);
	// Colour (0..255 a channel) of the 16 texels of a BC1 (format 1), BC2 (2) or BC3 (3) block, rows first; a BC1
	// block's transparent texels are black.
	void DecodeColourBlock(int format, const u8* b, float rgb[16][3]);

	// Inclusive brick coordinates.
	struct BrickRange
	{
		Ivector3 lo;
		Ivector3 hi;

		bool Contains(const Ivector3& b) const
		{
			return b.x >= lo.x && b.y >= lo.y && b.z >= lo.z && b.x <= hi.x && b.y <= hi.y && b.z <= hi.z;
		}
	};

	// The light entering an indoor sector through one of its portals, baked from what lies beyond it: radiance along
	// a direction d into the sector, L(d) = c[0] + c[1] d.x + c[2] d.y + c[3] d.z (a least-squares fit over the
	// directions into the sector, the same over the portal), per a white sky of radiance 1 (sky) and per unit sun
	// irradiance at each of the SUN_HOURS hours (sun: the sun falling outside and its bounce).
	struct OpeningLight
	{
		u32 portal; // in the level's portal list, as the level file holds them
		u32 side; // 0: into the portal's front sector (its plane's positive side), 1: into its back one
		Fvector centre; // mean of the portal's vertices when baked
		float sky[4];
		float sun[SUN_HOURS][4];
		u32 colour; // PackColour of the sky light and of the sun light it brings
	};

	// The files of a level's surface GI, each baked by its own command. The scene file is required; the others apply on
	// top of it.
	enum : u32
	{
		FILE_SCENE = 0, // level.sgi: lattice, vertex ranges, texels, collapsed chart meshes, colour grid, geometry
		                // cells
		FILE_TREES = 1, // level_trees.sgi: every tree-type visual's light, model bytes, canopy grid
		FILE_OPENINGS = 2, // level_openings.sgi: the light through portals
		FILE_TRANSFER = 3, // level_transfer.sgi: how light on the lattice's surfaces reaches them again
		FILE_KINDS = 4,
	};
	LPCSTR FileName(u32 kind);
	// level_patch_<tag>.sgi, any tag: scene records within its boxes, merged on top of level.sgi in the boxes whose
	// geometry cells fit the loaded level at least as well (CSgi::MatchLevel). A Data holds one as its scene part.
	static const u32 FILE_PATCH = FILE_KINDS;
	static const char* const PATCH_FILES = "level_patch_*.sgi";
	static const char* const PATCH_PREFIX = "level_patch_";

	// A panel: the lattice samples of one connected surface inside one column, a square of Transfer::column metres
	// over the two axes other than its group's (RegionAxes). It emits the dynamic light that falls on it.
	// An outdoor panel (Transfer::outdoor_panels) is one piece of the outdoor surface of a colour grid entry: a
	// TransferPiece alone, its four nodes its one node.
	struct TransferPanel
	{
		// The nodes at its column's corners, (low, low), (high, low), (low, high), (high, high) over the two axes: where
		// the bounced light is known. Panels of one surface share the nodes between them.
		u32 node[4];
		s32 column[2];
		u32 group; // of its samples: axis * 2, + 1 facing the axis's negative side (sgi_lookup's groups)
		Fvector point; // on it, lifted off the surface
		Fvector normal;
		float area; // square metres
		u32 albedo; // PackAlbedo; 0 unknown
	};

	// The sample has no panel (Transfer::sample_panel).
	static const u8 TRANSFER_NONE = 255;
	// A link's weight from its byte.
	inline float TransferWeight(u32 b) { return powf(2.f, -float(b) / 16.f); }

	static const u32 PIECE_MOST = 7; // pieces of one colour grid entry
	static const u32 PIECE_NONE = 7; // TransferPiece::link: no piece
	static const u32 PIECE_LINKS = 26;
	static const u32 PIECE_MASK = 8; // squares along each of a piece's mask axes

	// One connected piece of the outdoor surface of a colour grid entry: of one cell and axis, on one side of whatever
	// stands in that cell. Positions are in metres from the cell's low corner.
#pragma pack(push, 4)
	struct TransferPiece
	{
		u32 packed; // its normal (UnpackNormal)
		float offset; // its plane: normal . position
		float lo, hi; // its surface lies this far below and above the plane (lo <= 0), in whole millimetres
		float area; // of its panel: square metres
		u32 albedo; // of its panel: PackAlbedo
		// The squares of the cell it lies in, PIECE_MASK along each of its axis's two other axes (RegionAxes): bit
		// a + PIECE_MASK * b.
		u64 mask;
		// Per neighbour cell (PieceSlot): the piece of that cell's entry of the same axis it continues into, as its
		// index among the entry's pieces, or PIECE_NONE.
		u8 link[PIECE_LINKS];
	};
#pragma pack(pop)

	// The place among TransferPiece::link of the cell (dx, dy, dz) cells away, each -1, 0 or 1 and not all 0.
	inline u32 PieceSlot(int dx, int dy, int dz)
	{
		const u32 slot = u32(dx + 1) + u32(dy + 1) * 3 + u32(dz + 1) * 9;
		return slot > 13 ? slot - 1 : slot;
	}

	// How far the position local of a cell of the given size lies from a piece of the axis (ColourAxis) in metres: out
	// of its slab (slab), or from the nearest square of its mask among the nine around the position; PIECE_FAR when
	// none of them is set. shaders/r3/sgi_lookup.h has the same (sgi_piece_distance).
	static const float PIECE_FAR = 1000.f;
	inline float PieceDistance(const TransferPiece& piece, u32 axis, const Fvector& local, float cell, float& slab)
	{
		const float s = UnpackNormal(piece.packed).dotproduct(local) - piece.offset;
		slab = _max(_max(piece.lo - s, s - piece.hi), 0.f);
		u32 a, b;
		RegionAxes(axis / 2, a, b);
		const float step = cell / float(PIECE_MASK);
		const float u = local[a] / step, v = local[b] / step;
		const int iu = clampr(iFloor(u), 0, int(PIECE_MASK) - 1), iv = clampr(iFloor(v), 0, int(PIECE_MASK) - 1);
		float best = -1.f;
		for (int y = _max(iv - 1, 0); y <= _min(iv + 1, int(PIECE_MASK) - 1); ++y)
			for (int x = _max(iu - 1, 0); x <= _min(iu + 1, int(PIECE_MASK) - 1); ++x)
			{
				if (!((piece.mask >> (x + y * int(PIECE_MASK))) & 1))
					continue;
				const float du = _max(_max(float(x) - u, u - float(x + 1)), 0.f);
				const float dv = _max(_max(float(y) - v, v - float(y + 1)), 0.f);
				const float d2 = du * du + dv * dv;
				if (best < 0.f || d2 < best)
					best = d2;
			}
		return best < 0.f ? PIECE_FAR : _max(slab, _sqrt(best) * step);
	}

	// The piece a surface at q of the axis lies on, of its cell's entry or of the entry of a cell across a face q is
	// within reach of: the nearest by PieceDistance closer than reach, one of q's own cell before the others, else the
	// nearest by its slab alone; u32(-1) for none. entry_of(cell, axis): the cell's entry, u32(-1) for none.
	// shaders/r3/sgi_lookup.h has the same (sgi_piece_lights).
	template <class EntryOf>
	u32 PieceNear(const TransferPiece* pieces, const u32* entry_first, EntryOf&& entry_of, const Fvector& q, u32 axis,
	              float cell, float reach)
	{
		const int own[3] = {iFloor(q.x / cell), iFloor(q.y / cell), iFloor(q.z / cell)};
		u32 best = u32(-1), flat = u32(-1);
		float best_dist = reach, flat_dist = reach;
		for (int side = -1; side < 6; ++side)
		{
			int c[3] = {own[0], own[1], own[2]};
			if (side >= 0)
			{
				if (!side && best != u32(-1))
					break;
				const u32 j = u32(side) / 2;
				const float along = q[j] - float(own[j]) * cell;
				if (side & 1 ? along <= cell - reach : along >= reach)
					continue;
				c[j] += side & 1 ? 1 : -1;
			}
			Ivector3 at;
			at.set(c[0], c[1], c[2]);
			const u32 e = entry_of(at, axis);
			if (e == u32(-1))
				continue;
			Fvector local;
			local.set(q.x - float(c[0]) * cell, q.y - float(c[1]) * cell, q.z - float(c[2]) * cell);
			for (u32 k = entry_first[e]; k < entry_first[e + 1]; ++k)
			{
				float slab;
				const float dist = PieceDistance(pieces[k], axis, local, cell, slab);
				if (dist < best_dist)
				{
					best_dist = dist;
					best = k;
				}
				if (slab < flat_dist)
				{
					flat_dist = slab;
					flat = k;
				}
			}
		}
		return best != u32(-1) ? best : flat;
	}

	// FILE_TRANSFER. A panel of radiosity X gives the node of each of its links the irradiance weight * X.
	struct Transfer
	{
		float column = 0.f;
		u32 nodes = 0;
		u32 samples = 0; // lattice samples of the scene it was baked on
		// Piece i, of outdoor_count, is panel outdoor_panels + i and node outdoor_nodes + i. Entry e of the scene's
		// colour grid, of outdoor_entries, has the pieces entry_first[e] .. entry_first[e + 1].
		u32 outdoor_panels = 0;
		u32 outdoor_nodes = 0;
		u32 outdoor_count = 0;
		u32 outdoor_entries = 0;
		xr_vector<u32> entry_first; // per entry and one more, or empty
		xr_vector<TransferPiece> pieces;
		xr_vector<TransferPanel> panels; // the lattice's: outdoor_panels of them
		xr_vector<u32> brick_first; // per brick of the scene and one more: its panels in brick_panels
		xr_vector<u32> brick_panels;
		xr_vector<u8> sample_panel; // per lattice sample, brick order: its panel in its brick's list, or TRANSFER_NONE
		xr_vector<u32> link_first; // per panel and one more: where its links start in links
		u32 link_count = 0;
		// A panel's links by rising node. A link: its weight byte (TransferWeight), then the step from the node of the
		// link before it (from 0 at the panel's first) in groups of 7 bits, the low ones first, bit 7 set on all but
		// the last.
		xr_vector<u8> links;

		void Clear() { *this = Transfer(); }
		u32 PanelCount() const { return outdoor_panels + outdoor_count; }
		float PanelArea(u32 panel) const
		{
			return panel < outdoor_panels ? panels[panel].area : pieces[panel - outdoor_panels].area;
		}
		u32 PanelAlbedo(u32 panel) const
		{
			return panel < outdoor_panels ? panels[panel].albedo : pieces[panel - outdoor_panels].albedo;
		}
		// The node at a panel's corner k of 4.
		u32 PanelNode(u32 panel, u32 k) const
		{
			return panel < outdoor_panels ? panels[panel].node[k] : outdoor_nodes + (panel - outdoor_panels);
		}
	};

	// Calls link(node, weight byte) for each link of a panel, until one returns false.
	template <typename Link>
	void TransferLinks(const Transfer& t, u32 panel, Link&& link)
	{
		const u8* at = t.links.data() + t.link_first[panel];
		const u8* const end = t.links.data() + t.link_first[panel + 1];
		u32 node = 0;
		while (at < end)
		{
			const u8 weight = *at++;
			u32 step = *at & 0x7F;
			for (u32 shift = 7; *at++ & 0x80; shift += 7)
				step |= u32(*at & 0x7F) << shift;
			node += step;
			if (!link(node, weight))
				return;
		}
	}

	// A bake parameter that changes the output, as a file records it: name as the console variable, value u32, float or
	// string.
	struct BakeParam
	{
		enum : u8
		{
			U32 = 0,
			FLOAT = 1,
			STRING = 2,
		};
		shared_str name;
		u8 type = U32;
		u32 u = 0;
		float f = 0.f;
		shared_str s;
	};
	struct BakeParams
	{
		xr_vector<BakeParam> list; // in the order set

		void Clear() { list.clear(); }
		void Set(LPCSTR name, u32 v);
		void Set(LPCSTR name, float v);
		void Set(LPCSTR name, LPCSTR v);
		const BakeParam* Find(LPCSTR name) const;
		// False when absent or of another type; v unchanged then.
		bool Get(LPCSTR name, u32& v) const;
		bool Get(LPCSTR name, float& v) const;
	};

	// Bake parameter names the runtime reads.
	static const char* const PARAM_ALBEDO = "r__sgi_bake_albedo";
	// A scene file whose indoor records were lit without the tree-type occluders too: the trees file shades them.
	// Recorded only when set.
	static const char* const PARAM_INDOOR_BARE = "indoor_bare";

	// Where the records of one file come from.
	struct Provenance
	{
		bool present = false; // loaded from its file or baked
		bool sun_known = false;
		Fvector2 sun_hp[SUN_HOURS] = {}; // the bake's CEnvironment::sun_hp, when sun_known
		Encoding encoding;
		BakeParams params;
		u64 baked_at = 0; // _time64 of the last bake merged in
		shared_str build; // build date of the renderer that baked it
		u64 scene_baked_at = 0; // trees and openings: the scene's baked_at when they were baked
		u64 trees_baked_at = 0; // openings: the trees' baked_at when they were baked, 0 without a trees file

		void Clear() { *this = Provenance(); }
	};

	// The surface GI of a level: every file's records, each kind's members filled by its file.
	struct Data
	{
		Provenance part[FILE_KINDS];

		// FILE_SCENE.
		float spacing = 0.f;
		xr_vector<BrickRange> boxes; // baked so far
		xr_vector<Brick> bricks;
		xr_vector<VertexRange> vertices;
		xr_vector<TexelMap> texels;
		xr_vector<CollapsedMesh> collapsed; // a visual over 65536 vertices has several, consecutive
		ColourGrid colour;
		GeomCells geometry;

		// FILE_TREES.
		CanopyGrid canopy;
		ShadeGrid shade;
		// The same for the scene's indoor records (lattice samples other than zone ones, indoor vertices), when the
		// scene lit them without the tree-type occluders (PARAM_INDOOR_BARE).
		ShadeGrid shade_indoor;
		xr_vector<TreeLight> trees; // in a file by ascending key; after CSgi::MatchLevel one per lit loaded visual
		xr_vector<TreeModel> tree_models; // by ascending key; every solid model of the level, from the last bake
		xr_vector<u64> tree_model_placements; // keys of the trees whose bins were made on their model's bytes, ascending

		// FILE_OPENINGS.
		xr_vector<OpeningLight> openings; // by portal, then side

		// FILE_TRANSFER.
		Transfer transfer;

		const Provenance& Scene() const { return part[FILE_SCENE]; }
		Provenance& Scene() { return part[FILE_SCENE]; }
		void Clear();
		// That kind's members and provenance.
		void Clear(u32 kind);
		u64 SampleCount() const;
		// Fills kind's members and provenance from its file, the others kept; FILE_PATCH the scene's. False with a "!"
		// line naming the source, that kind cleared, when the file is broken, of another format version or kind, or a
		// chunk the kind needs is missing or of another version. Another chunk of another version is left out with a
		// "!" line.
		bool Load(u32 kind, IReader& r, LPCSTR source);
		u64 VertexCount() const;
		u64 TexelCount() const;
	};

	// The world boxes of brick ranges of a lattice; a point lies in one as Fbox::contains has it (faces included), as
	// the bake and DiffCells test it.
	struct BoxSet
	{
		const xr_vector<BrickRange>& ranges;
		xr_vector<Fbox> world;

		BoxSet(const xr_vector<BrickRange>& r, float spacing);
		bool Point(const Fvector& p) const;
		bool Brick(const Ivector3& c) const;
		// By the cell's centre.
		bool Cell(const Ivector3& c, float cell) const
		{
			return Point({(float(c.x) + .5f) * cell, (float(c.y) + .5f) * cell, (float(c.z) + .5f) * cell});
		}
	};
	// The collapsed chart meshes of one visual from first on: consecutive, of one key and visual; their end.
	u32 MeshGroupEnd(const xr_vector<CollapsedMesh>& list, u32 first);
	// The centre of their positions' bounds.
	Fvector MeshGroupCentre(const xr_vector<CollapsedMesh>& list, u32 first, u32 end);

	// Takes o's scene records within boxes (on o's lattice) into d in place of d's there; both matched to the loaded
	// level (vertex ranges go by vb and base, texel maps by name). Within the boxes: bricks; outdoor vertices and
	// texels by their point; indoor vertex ranges and the collapsed chart meshes of a visual by their centre; colour
	// grid entries and geometry cells (when d's are of o's size) by their cell's centre. d's colour grid entries o lacks
	// stay. d's light transfer follows the merged lattice and colour grid, without panels on o's bricks. d's boxes that
	// one of boxes holds go. d keeps its provenance and takes o's lattice spacing when it has none. o is left emptied.
	void Merge(Data& d, Data& o, const xr_vector<BrickRange>& boxes);
}
