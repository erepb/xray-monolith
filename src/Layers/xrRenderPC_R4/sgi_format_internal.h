#pragma once

#include "sgi_format.h"

// The layout of the sgi files, shared by their reader (sgi_format.cpp) and their writer.
namespace sgi
{
	namespace file
	{
		// CHUNK_HEADER holds FORMAT_VERSION and the file kind; every other chunk starts with u16 version, u16 flags.
		enum : u32
		{
			CHUNK_HEADER = 1,
			CHUNK_BOXES = 2,
			CHUNK_BRICKS = 3,
			CHUNK_FIT_RETIRED = 4, // fit points of earlier bakes, skipped
			CHUNK_VERTICES = 5,
			CHUNK_TEXELS = 6,
			CHUNK_IDENTITY = 7, // the sun path
			CHUNK_ENCODING = 8,
			CHUNK_BAKE_INFO = 9,
			CHUNK_LATTICE_TRIS_RETIRED = 10, // collapsed chart triangles of earlier bakes, skipped
			CHUNK_COLLAPSED_MESH = 11,
			CHUNK_COLOUR_GRID = 12,
			CHUNK_GEOM_CELLS = 13,
			CHUNK_COLOUR_ALBEDO = 14,
			CHUNK_CANOPY = 15,
			CHUNK_OPENINGS = 16,
			CHUNK_TREES = 17,
			CHUNK_TREE_MODELS = 18,
			CHUNK_LATTICE = 19,
			CHUNK_TREE_CELLS_RETIRED = 20, // tree-type triangle cells of earlier scene bakes, skipped
			CHUNK_SHADE = 21,
			CHUNK_SHADE_INDOOR = 22,
			CHUNK_TRANSFER = 23,
			CHUNK_IDS = 32,
		};
		// A reader that does not know a chunk with this flag refuses the file.
		const u16 CHUNK_REQUIRED = 1;

		// Bit masks of file kinds.
		const u8 KIND_SCENE = 1 << FILE_SCENE;
		const u8 KIND_TREES = 1 << FILE_TREES;
		const u8 KIND_OPENINGS = 1 << FILE_OPENINGS;
		const u8 KIND_TRANSFER = 1 << FILE_TRANSFER;
		const u8 KIND_PATCH = 1 << FILE_PATCH;
		const u8 KIND_ALL = KIND_SCENE | KIND_TREES | KIND_OPENINGS | KIND_TRANSFER | KIND_PATCH;

		// The chunks this build reads, each at one version. Another version of a whole_file chunk refuses the file; of
		// the others it leaves that part out. A chunk outside its kinds refuses the file, as does a missing one of
		// needed.
		struct ChunkSpec
		{
			u32 id;
			u16 version;
			u16 flags;
			bool whole_file;
			u8 kinds;
			u8 needed;
			LPCSTR name;
		};
		const ChunkSpec* chunk_spec(u32 id);

		// A day curve as level.sgi stores it for texels and vertices: PackSun's bytes with the curve's largest hour at
		// byte 255 (exponent 0).
		struct Shape
		{
			u8 b[SUN_HOURS];
		};
		static_assert(sizeof(Shape) == SUN_HOURS, "Shape: the stored bytes");

		// sun and the exponent in info bits 24-31 as PackSun writes them for the hours scale * shape.
		void unpack_shape(const Encoding& e, const Shape& s, float scale, u32 sun[6], u32& info);
		// A texel map's occupied blocks of side 2^shift in ascending block order, and each texel's rank among them.
		void texel_blocks(const TexelMap& m, u32 shift, xr_vector<u32>& blocks, xr_vector<u32>& rank);

		const float SAMPLE_L1_RANGE = 2.f;
		inline u32 sun_bits(u32 byte) { return byte ? 1 + ((byte - 1) * 124 + 254) / 508 : 0; }
		void unpack_sample(const u8* in, Sample& s);

		// Vertex record in level.sgi: sky | scale << 16 as halves, info without its exponent, colour; after the records
		// one shape per run of `run` vertices.
		const u32 VERTEX_FILE_WORDS = 3;
		// Per texel after its info bytes: TexelLight::point and TexelLight::normal.
		const u32 TEXEL_POINT_BYTES = 10;

		// How the file holds an entry's SUN_HOURS sun bytes: none (all PackShadeSun(1)), one (all equal), or all.
		enum
		{
			SHADE_SUN_NONE,
			SHADE_SUN_ONE,
			SHADE_SUN_HOURS,
			SHADE_SUN_FORMS
		};
	}
}
