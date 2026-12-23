#include "stdafx.h"
#include "sgi_bake_internal.h"
#include "sgi_internal.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <unordered_map>
#include <unordered_set>

namespace sgi
{
	namespace
	{
		// A colour grid cell and normal axis as one key.
		u64 colour_key(const Ivector3& c, u32 axis)
		{
			return (u64(u32(c.x) & 0xFFFFF) << 43) | (u64(u32(c.y) & 0xFFFFF) << 23) | (u64(u32(c.z) & 0xFFFFF) << 3) |
				u64(axis);
		}

		const u32 GUIDE_Z = 8;
		const u32 GUIDE_PHI = 16;
		const u32 GUIDE_CELLS = GUIDE_Z * GUIDE_PHI;
		const float GUIDE_UNIFORM = .3f; // share of the guided rays that still go anywhere
		const float FILTER_COS = .9f; // smoothing neighbours: normals within this cosine,
		const float FILTER_PLANE = .05f; // within this distance of the sample's plane,
		const float FILTER_LIFT = .02f; // and in sight of each other between points this far off their surfaces
		const float FILTER_K = 2.f; // differences beyond FILTER_K standard errors of the two estimates fade out
		const float FILTER_REL = .02f; // differences below this share of the larger estimate always count
		const float TRACE_RADIUS = .4f; // r__sgi_bake_trace: samples within this of its point,
		const float TRACE_COS = .7f; // with a normal within this cosine of the surface's under the crosshair,
		const u32 TRACE_MAX = 4; // the nearest this many
		const u32 TRACE_TOP = 8; // the last pass's largest sources logged per traced sample
		const float TRACE_RING_REACH = .02f; // the ring triangle under the crosshair: at most this far from its point
		const float TRACE_CELL = .5f; // a source: the rays to one shader in one cell of this size, by lookup source
		// A traced ray's source kind: TRACE_SKY, TRACE_SAMPLES + the hit lookup's HIT_* source, or TRACE_EXPOSURE.
		enum
		{
			TRACE_SKY,
			TRACE_SAMPLES,
			TRACE_MESH,
			TRACE_TEXELS,
			TRACE_VERTICES,
			TRACE_FROZEN,
			TRACE_EXPOSURE,
		};
		const LPCSTR trace_kind_name[] = {"the sky", "lattice samples", "collapsed chart mesh vertices", "texels",
		                                  "vertices", "the loaded level.sgi", "no bake point (exposure estimate)"};

		u64 trace_key(u32 kind, u16 shader, const Fvector& q)
		{
			auto cell = [](float x) { return u64(u32(iFloor(x / TRACE_CELL)) & 0x1FFFu); };
			return u64(kind) << 58 | u64(shader) << 39 | cell(q.x) << 26 | cell(q.y) << 13 | cell(q.z);
		}
		using sgi_internal::SH_Y0;
		using sgi_internal::SH_Y1;

		// L1 real SH: Y0, Y1 * (y, z, x).
		void sh_eval(const Fvector& d, float out[4])
		{
			out[0] = SH_Y0;
			out[1] = SH_Y1 * d.y;
			out[2] = SH_Y1 * d.z;
			out[3] = SH_Y1 * d.x;
		}

		u16 to_half(float f)
		{
			u32 x;
			memcpy(&x, &f, sizeof(x));
			const u32 sign = (x >> 16) & 0x8000u;
			const int exp = int((x >> 23) & 0xFF) - 127 + 15;
			u32 mant = x & 0x7FFFFFu;
			if (exp <= 0)
			{
				if (exp < -10)
					return u16(sign);
				mant |= 0x800000u;
				const u32 shift = u32(14 - exp);
				u32 h = mant >> shift;
				if ((mant >> (shift - 1)) & 1)
					h++;
				return u16(sign | h);
			}
			if (exp >= 31)
				return u16(sign | 0x7C00u);
			u32 h = sign | (u32(exp) << 10) | (mant >> 13);
			if (mant & 0x1000u)
				h++;
			return u16(h);
		}

		u32 pack_half2(float a, float b)
		{
			return u32(to_half(a)) | (u32(to_half(b)) << 16);
		}

		void uniform_hemi_dirs(u32 count, xr_vector<Fvector>& out)
		{
			out.resize(count);
			const float golden = PI * (3.f - _sqrt(5.f));
			for (u32 i = 0; i < count; ++i)
			{
				const float z = 1.f - (float(i) + .5f) / float(count);
				const float r = _sqrt(_max(0.f, 1.f - z * z));
				const float phi = golden * float(i);
				out[i].set(r * _cos(phi), r * _sin(phi), z);
			}
		}

		// The lattice points of a lattice zone site reach this many of its sizes around its bake points (at most
		// TEXEL_RADIUS_MAX), and a spacing further: the corners of the pixels its filtering blends.
		const float ZONE_REACH = 1.f;

		// The loaded collapsed chart mesh triangles are indexed by cells of this many metres; a hit takes one within
		// FROZEN_MESH_PLANE metres of its plane.
		const float FROZEN_MESH_CELL = 1.f;
		const float FROZEN_MESH_PLANE = .05f;

		u64 brick_key(int x, int y, int z)
		{
			return (u64(u32(x) & 0x1FFFFF) << 42) | (u64(u32(y) & 0x1FFFFF) << 21) | u64(u32(z) & 0x1FFFFF);
		}

		// A stored light of the loaded level.sgi in the light passes' terms (LightState::E, T, CE, CT).
		struct FrozenLight
		{
			float e;
			float t[SUN_HOURS];
			Fvector ce, ct;
		};
		// sky: irradiance / pi; the stored (display) chromas of the sky light and of the bounced sun light.
		void frozen_light(const Encoding& enc, float sky, const u32 sun[6], u32 info, const Fvector& sky_chroma,
		                  const Fvector& sun_chroma, FrozenLight& out)
		{
			out.e = PI * sky;
			float day = 0.f;
			for (u32 k = 0; k < SUN_HOURS; ++k)
			{
				out.t[k] = UnpackSun(enc, sun, info, k);
				day += out.t[k];
			}
			out.ce.mul(LinearChroma(sky_chroma), out.e);
			out.ct.mul(LinearChroma(sun_chroma), day);
		}
	}

	// The light stage's working data, shared by its steps.
	// v grown to n elements in a block of exactly n: resize alone takes half as much again. value is taken as a copy:
	// reserve frees the block an element of v would be read from.
	template <class V, class T>
	void grow_exact(V& v, size_t n, T value)
	{
		v.reserve(n);
		v.resize(n, value);
	}

	// IEEE half precision of f, rounded to nearest even; out of range: infinity.
	inline u16 ToHalf(float f)
	{
		u32 u;
		memcpy(&u, &f, 4);
		const u32 sign = u & 0x80000000u;
		u ^= sign;
		u32 h;
		if (u >= 0x47800000u)
			h = u > 0x7f800000u ? 0x7e00u : 0x7c00u;
		else if (u < 0x38800000u)
		{
			// Subnormal or zero: the addition rounds the 10 mantissa bits into place.
			const u32 magic_u = 0x3f000000u;
			float magic, x;
			memcpy(&magic, &magic_u, 4);
			memcpy(&x, &u, 4);
			x += magic;
			memcpy(&u, &x, 4);
			h = u - magic_u;
		}
		else
		{
			const u32 odd = (u >> 13) & 1;
			u += 0xc8000fffu + odd;
			h = u >> 13;
		}
		return u16(h | (sign >> 16));
	}

	// Float of each half precision bit pattern.
	const float* HalfTable()
	{
		static const xr_vector<float> table = []
		{
			xr_vector<float> t(65536);
			for (u32 h = 0; h < 65536; ++h)
			{
				const u32 e = (h >> 10) & 0x1f, m = h & 0x3ff;
				float v;
				if (!e)
					v = ldexpf(float(m), -24);
				else
				{
					const u32 bits = e == 31 ? 0x7f800000u | (m << 13) : ((e + 112) << 23) | (m << 13);
					memcpy(&v, &bits, 4);
				}
				t[h] = h & 0x8000 ? -v : v;
			}
			return t;
		}();
		return table.data();
	}

	// The smoothing weight of a neighbour at squared distance d2 from a sample whose neighbours lie within r.
	const u32 COARSE_LIGHT = 7 + 2 * SUN_HOURS;

	inline float LinkWeight(float d2, float r)
	{
		const float sigma = r * .5f;
		return expf(-d2 / (2.f * sigma * sigma));
	}

	namespace
	{
		// A scratch file in the temp folder, deleted when closed.
		class TileFile
		{
		public:
			TileFile() = default;
			TileFile(const TileFile&) = delete;
			TileFile& operator=(const TileFile&) = delete;
			~TileFile() { Close(); }

			// False with a "!" line.
			bool Open(LPCSTR kind)
			{
				Close();
				static std::atomic<u32> serial{0};
				char dir[MAX_PATH], path[MAX_PATH];
				const DWORD len = GetTempPathA(MAX_PATH, dir);
				if (!len || len >= MAX_PATH)
				{
					Msg("! SGI: no temp folder for the bake's tile files");
					return false;
				}
				xr_sprintf(path, "%ssgi_bake_%u_%u_%s.tmp", dir, u32(GetCurrentProcessId()), serial++, kind);
				h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
				                FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
				if (h == INVALID_HANDLE_VALUE)
				{
					Msg("! SGI: cannot create the bake's tile file %s (error %u)", path, u32(GetLastError()));
					return false;
				}
				return true;
			}
			void Close()
			{
				if (h != INVALID_HANDLE_VALUE)
					CloseHandle(h);
				h = INVALID_HANDLE_VALUE;
				bytes = 0;
			}
			bool IsOpen() const { return h != INVALID_HANDLE_VALUE; }
			u64 Bytes() const { return bytes; }
			// False with a "!" line.
			bool Write(u64 at, const void* data, size_t size)
			{
				bytes = _max(bytes, at + size);
				return Transfer(at, const_cast<void*>(data), size, true);
			}
			bool Read(u64 at, void* data, size_t size) const
			{
				return const_cast<TileFile*>(this)->Transfer(at, data, size, false);
			}

		private:
			bool Transfer(u64 at, void* data, size_t size, bool write)
			{
				u8* p = static_cast<u8*>(data);
				while (size)
				{
					const DWORD part = DWORD(_min(size, size_t(1) << 30));
					OVERLAPPED o = {};
					o.Offset = DWORD(at);
					o.OffsetHigh = DWORD(at >> 32);
					DWORD done = 0;
					const BOOL ok = write ? WriteFile(h, p, part, &done, &o) : ReadFile(h, p, part, &done, &o);
					if (!ok || done != part)
					{
						Msg("! SGI: the bake's tile file failed to %s %u bytes at %llu (error %u)",
						    write ? "write" : "read", u32(part), at, u32(GetLastError()));
						return false;
					}
					p += part;
					at += part;
					size -= part;
				}
				return true;
			}

			HANDLE h = INVALID_HANDLE_VALUE;
			u64 bytes = 0;
		};

		// The samples' light after the passes, by sample: block b (BLOCK samples) has its rows, in no order, in region b
		// of the file. At loads a sample's block into one of two slots; calls from several threads are safe while they
		// all hit loaded blocks.
		class LightRows
		{
		public:
			struct Row
			{
				float e, ed, v[4];
				Fvector ce, ct;
				float t[SUN_HOURS];
				Fvector p, n; // the sample's BakeSample's
				u32 hidden;
			};
			static constexpr u32 BLOCK = 1u << 17;

			// False with a "!" line.
			bool Open(u32 samples)
			{
				Close();
				count.assign((samples + BLOCK - 1) / BLOCK, 0);
				pending.resize(count.size());
				return file.Open("light");
			}
			// Sample s's row, before Finish. False with a "!" line.
			bool Add(u32 s, const Row& r)
			{
				const u32 b = s / BLOCK;
				pending[b].push_back({s, r});
				return pending[b].size() < FLUSH || Flush(b);
			}
			// False with a "!" line.
			bool Finish()
			{
				for (u32 b = 0; b < pending.size(); ++b)
					if (!Flush(b))
						return false;
				xr_vector<xr_vector<Tagged>>().swap(pending);
				return true;
			}
			// Zeros for a sample without a row, or after a failed read (Failed).
			const Row& At(u32 s) const
			{
				const u32 b = s / BLOCK;
				for (u32 k = 0; k < 2; ++k)
					if (slot_block[k] == b)
						return slot[k][s - b * BLOCK];
				const u32 k = next;
				next ^= 1;
				slot[k].assign(BLOCK, Row{});
				slot_block[k] = b;
				scratch.resize(count[b]);
				if (!file.Read(Region(b), scratch.data(), scratch.size() * sizeof(Tagged)))
					failed = true;
				else
					for (const Tagged& t : scratch)
						slot[k][t.s - b * BLOCK] = t.r;
				return slot[k][s - b * BLOCK];
			}
			bool Failed() const { return failed; }
			u64 Bytes() const { return file.Bytes(); }
			void Close()
			{
				file.Close();
				xr_vector<u32>().swap(count);
				xr_vector<xr_vector<Tagged>>().swap(pending);
				for (u32 k = 0; k < 2; ++k)
				{
					xr_vector<Row>().swap(slot[k]);
					slot_block[k] = u32(-1);
				}
				xr_vector<Tagged>().swap(scratch);
				failed = false;
			}

		private:
			struct Tagged
			{
				u32 s;
				Row r;
			};
			static constexpr u32 FLUSH = 256;
			static u64 Region(u32 b) { return u64(b) * BLOCK * sizeof(Tagged); }
			bool Flush(u32 b)
			{
				xr_vector<Tagged>& p = pending[b];
				if (p.empty())
					return true;
				if (!file.Write(Region(b) + u64(count[b]) * sizeof(Tagged), p.data(), p.size() * sizeof(Tagged)))
					return false;
				count[b] += u32(p.size());
				p.clear();
				return true;
			}

			TileFile file;
			xr_vector<u32> count; // per block: its rows in the file
			xr_vector<xr_vector<Tagged>> pending; // per block: rows not yet written
			mutable xr_vector<Row> slot[2];
			mutable u32 slot_block[2] = {u32(-1), u32(-1)};
			mutable u32 next = 0;
			mutable xr_vector<Tagged> scratch;
			mutable bool failed = false;
		};
	}

	// A sample's state while the light passes run. Written by its gather, smoothed (e, ce, ct, t, v, ed) and welded by
	// SmoothSweep, read by all but the hit lookup.
	struct Baker::StateRow
	{
		float e; // irradiance at its normal under the white sky
		float ed; // the part of e straight from the sky (white), smoothed as e
		// Squared standard error of e and of the sun's daily sum of t from this pass's rays, for the smoothing.
		float var_e, var_t;
		Fvector ce, ct; // e and the daily sum of t in RGB, from the albedos' colours; only their chroma is stored
		float v[4];
		float t[SUN_HOURS]; // per stored hour the bounced sun irradiance at its normal per unit sun irradiance
		// Over its gathers so far: the sums of the part of e straight from the sky, of that part's squared standard
		// error and of its part of v, and their count. That part is the same in every pass, so each gather keeps the
		// mean of the estimates.
		float sky_sum, sky_var, sky_v[4];
		u32 sky_n;
	};

	// A sample's source, half precision (ToHalf), what the hit lookup reads: e, t and ce then ct (c, 3 each) as
	// RefreshSource copied them after the last pass; g, the direct sun per stored hour as t (DirectSun).
	struct Baker::SourceRow
	{
		u16 e;
		u16 t[SUN_HOURS];
		u16 c[6];
		u16 g[SUN_HOURS];
	};

	struct Baker::LightState
	{
		// IndexBakePoints
		std::unordered_map<u64, u32> brick_index;
		xr_vector<u32> point_first;
		xr_vector<const BakeSample*> samples;
		xr_vector<Ivector3> sample_point; // lattice point of each brick sample
		u32 brick_samples = 0;
		u32 zone_first = 0; // AppendZoneSamples: the first sample of the lattice zone bricks, after count
		u32 texel_first = 0;
		u32 collapsed_first = 0; // after the texels: the collapsed chart mesh vertices
		u32 tree_first = 0; // after those: the tree bake points
		u32 shade_first = 0; // after those: the tree shade bake points (ShadeFlood), up to count
		xr_vector<xr_vector<u32>> collapsed_sample; // per collapsed chart mesh and vertex: its sample
		std::unordered_map<u32, xr_vector<u64>> collapsed_tris; // source triangle -> mesh << 32 | its mesh triangles
		u32 count = 0;
		// Per lightmap with texel bake points: the sample of each texel, u32(-1) for a texel without one.
		xr_vector<xr_vector<u32>> texel_sample;
		std::unordered_map<u32, u32> vertex_sample; // m_verts index of a lit outdoor vertex -> sample
		// Per triangle: under a lattice zone brick (AppendZoneSamples), its hits read the zone's samples first.
		xr_vector<u8> zoned;
		// Per zone site after the detection pass (DetectZones): 1 lit apart, 2 lit apart under zone_stops, 0 not.
		xr_vector<u8> site_apart;

		// IndexFrozen
		std::unordered_map<u64, u32> frozen_brick_index; // brick key -> frozen_bricks
		xr_vector<u32> frozen_bricks; // into m_inputs.frozen->bricks, outside the baked range
		xr_vector<u32> frozen_point_first; // per frozen_bricks entry and lattice point: its first sample in the brick
		xr_vector<const TexelMap*> frozen_texels; // per lightmap: the loaded map of that name and size, or nullptr
		xr_vector<u32> frozen_range; // per m_geom_ranges entry: the loaded outdoor vertex range of its visual, or u32(-1)
		std::unordered_map<u64, u32> frozen_colour_index; // colour block key -> m_inputs.frozen->colour.blocks
		xr_vector<u32> frozen_colour_first; // per colour block: its first entry
		// The loaded collapsed chart mesh triangles by FROZEN_MESH_CELL cell: cell -> first, count in frozen_mesh_refs
		// (mesh << 32 | triangle).
		std::unordered_map<u64, std::pair<u32, u32>> frozen_mesh_cells;
		xr_vector<u64> frozen_mesh_refs;
		bool frozen_first = false; // pass 0 reads the frozen light as a later pass does (tree bakes)

		// The rows live in tile files between the sweeps of a pass: the gather reads a tile's from rows_end (zeros
		// before its first write) and writes them to rows_raw; SmoothSweep reads a tile and the tiles its links reach
		// from rows_raw and writes the tile's smoothed, welded rows to rows_end. The lattice zone samples' rows are in
		// rows_zone, gathered and read in place. A sample's row is its place in tile_samples, or in zone_tile_samples
		// for a zone sample: row_of. Per tile of each: whether rows_end / rows_zone hold its rows.
		TileFile rows_raw, rows_end, rows_zone;
		xr_vector<u32> row_of;
		xr_vector<u8> end_written, zone_written;
		// After the passes (StoreLight): per sample the light of its row.
		LightRows light;
		// SpillPoints: the texel bake points (texel_first .. collapsed_first) in point_file by row (row_of), the other
		// rows copies. A texel's samples entry points into point_loaded while HoldPoints holds its tile, else nullptr.
		TileFile point_file;
		struct PointTile
		{
			u32 tile;
			xr_vector<BakeSample> points;
		};
		xr_vector<PointTile> point_loaded;
		// SpillTexelOf: m_texel_of while the passes run; per zone site, BaseUV of its first texel's lightmap.
		TileFile texel_of_file;
		u32 texel_of_count = 0;
		xr_vector<u8> site_base_uv;
		// Bake point s, read from point_file when its tile is not held; false when that read fails.
		bool Point(u32 s, BakeSample& out) const
		{
			if (samples[s])
			{
				out = *samples[s];
				return true;
			}
			return point_file.Read(u64(row_of[s]) * sizeof(BakeSample), &out, sizeof(BakeSample));
		}
		// The samples' source rows in src_rows (samples before count, rows as row_of) and zone_src_rows; per tile (main
		// tiles, then the zone tiles) whether written. A gather holds the rows of the tiles within window_tiles cells of
		// its own (LoadSourceWindow): src_at, per tile its rows or nullptr.
		TileFile src_rows, zone_src_rows;
		xr_vector<u8> src_written;
		int window_tiles = INT_MAX;
		struct SourceTile
		{
			u32 tile;
			xr_vector<SourceRow> rows;
		};
		xr_vector<SourceTile> src_loaded;
		xr_vector<const SourceRow*> src_at;
		u64 src_peak = 0; // the most bytes of source rows held at once
		// Per sample its tile; per tile its first row, row count and BAKE_TILE cell; the main tiles count.
		xr_vector<u32> tile_of, tile_row0, tile_rows;
		xr_vector<Ivector2> tile_cell;
		u32 main_tiles = 0;
		// Sample s's source row; nullptr when its tile is not held.
		const SourceRow* Source(u32 s) const
		{
			const u32 t = tile_of[s];
			const SourceRow* r = src_at[t];
			return r ? r + (row_of[s] - tile_row0[t]) : nullptr;
		}
		void DropSource()
		{
			src_loaded.clear();
			std::fill(src_at.begin(), src_at.end(), nullptr);
		}
		// ShadeFlood: per tree shade bake point (from shade_first), the change of E and T the trees make: over its rays
		// that meet a tree-type triangle, their light less that of the same ray traced without the trees.
		bool delta = false;
		xr_vector<float> dE, dT;
		xr_vector<ShadeIndex> oracle; // per thread, of BakeInputs::shade_oracle; empty without it
		xr_vector<float> wE, wT; // per tree shade bake point: its E and T with the trees, before smoothing
		xr_vector<float> dE_var; // ShadeCheck: per tree shade bake point, the variance of its dE estimate, or empty
		// ShadeCheck: per tree shade bake point, its rays with the trees by SHADE_RAY_* and the last tree-type
		// triangle one met from behind (u32(-1) for none); or empty.
		xr_vector<u32> ray_ends, back_tri;
		u32 passes = 0;
		u32 rays = 0;
		u32 pilot_rays = 0;
		u32 main_rays = 0;
		xr_vector<Fvector> pilot_dirs;
		xr_vector<ThreadStats> thread_stats;
		// Per thread: the last pass's ray spikes of SPIKE_SHARES[1] or more, for SpikeStats.
		struct Spike
		{
			u32 s;
			bool sun;
			float ray, light; // as BakeSpike's
			u32 tri, source;
			Fvector dir;
			float g[SUN_HOURS]; // its sample's direct sun
			float smoothed; // SpikeStats: its sample's light after the passes, as light
		};
		xr_vector<xr_vector<Spike>> spikes;
		Fvector sun_dir[SUN_HOURS];

		// IndexPassTiles: the samples before count by tile (IndexTiles) and the lattice zone samples' (zone_tile_*).
		xr_vector<u32> tile_first, tile_samples, zone_tile_first, zone_tile_samples;
		// FindNeighbours: per tile, the tiles its samples' links reach (deps from dep_first[tile]: ascending, the tile
		// among them; the tile alone without links) and at link_at[tile] in link_file its samples' link counts in row
		// order, then their links: the neighbour's row as dep index << LINK_DEP_SHIFT | its place in that tile, and its
		// weight by distance (LinkWeight).
		struct Link
		{
			u32 slot;
			float w;
		};
		static const u32 LINK_DEP_SHIFT = 24;
		bool linked = false;
		TileFile link_file;
		xr_vector<u32> dep_first, deps;
		xr_vector<u64> link_at;
		// Per zone site end sample: its E / pi and T after the last SmoothSweep (SiteApart).
		std::unordered_map<u32, ZoneLight> site_light;
		// BuildCoarse: the level in cells of COARSE_CELL, a dense grid (coarse_lo, coarse_n) of indices into the cells
		// holding geometry, u32(-1) none. Per such cell its geometry's area projected along each axis (coarse_area) and
		// its bounds within the cell (coarse_box: min, max); per cell and facing (ColourAxis) its albedo and chroma by
		// area, and the index of its light in coarse_light (CoarseLight; u32(-1) none): COARSE_LIGHT floats, E, T and
		// G per stored hour, CE, CT.
		bool coarse = false;
		Ivector3 coarse_lo = {0, 0, 0}, coarse_n = {0, 0, 0};
		xr_vector<u32> coarse_grid, coarse_light_of;
		xr_vector<float> coarse_area, coarse_box, coarse_rho, coarse_light;
		xr_vector<Fvector> coarse_chroma;
		// TraceSelect; LightPasses records each pass's rays of the traced samples.
		struct TraceSource
		{
			float e = 0.f; // the rays' part of E
			float t = 0.f; // and of T at trace_hour
			Fvector at = {0.f, 0.f, 0.f}; // sum of their hit points
			u32 rays = 0;
			float largest = 0.f; // the largest ray's E / pi + T at trace_hour
			// That ray's hit: its triangle, the light read there (E / pi, T at trace_hour) and the sample it read most,
			// u32(-1) when none of this bake's.
			u32 tri = u32(-1);
			float hit_v = 0.f, hit_t = 0.f;
			u32 read = u32(-1);
		};
		xr_vector<u32> trace;
		xr_vector<xr_map<u64, TraceSource>> trace_sources; // per traced sample: this pass's rays by trace_key
		xr_vector<float> trace_raw; // per traced sample: E and T at trace_hour of this pass before the smoothing
		xr_vector<float> trace_final; // and after it
		u32 trace_hour = 0;
		bool traced = false; // the trace's point resolved: trace_at
		Fvector trace_at = {0.f, 0.f, 0.f};

		// AimWindows
		u32 grid_budget = 0;
		u32 round_budget = 0;
		bool aim = false;
		xr_vector<u32> window_first;
		xr_vector<SampleWindow> windows;
		xr_vector<WindowScratch> window_scratch;
	};

	void Baker::IndexBakePoints(LightState& ls)
	{
		xr_vector<Brick>& bricks = m_result.data.bricks;
		auto& brick_index = ls.brick_index;
		auto& point_first = ls.point_first;
		auto& samples = ls.samples;
		auto& sample_point = ls.sample_point;
		auto& texel_sample = ls.texel_sample;
		auto& vertex_sample = ls.vertex_sample;

		const u32 brick_count = u32(bricks.size());
		ls.point_first.resize(size_t(brick_count) * BRICK_POINTS);
		for (u32 b = 0; b < brick_count; ++b)
		{
			const Brick& brick = bricks[b];
			brick_index.emplace(brick_key(brick.coord.x, brick.coord.y, brick.coord.z), b);
			u32 s = u32(samples.size());
			for (u32 p = 0; p < BRICK_POINTS; ++p)
			{
				point_first[size_t(b) * BRICK_POINTS + p] = s;
				s += brick.counts[p];
				const Ivector3 q = {brick.coord.x * int(BRICK_DIM) + int(p % BRICK_DIM),
				                    brick.coord.y * int(BRICK_DIM) + int((p / BRICK_DIM) % BRICK_DIM),
				                    brick.coord.z * int(BRICK_DIM) + int(p / (BRICK_DIM * BRICK_DIM))};
				for (u32 k = 0; k < brick.counts[p]; ++k)
					sample_point.push_back(q);
			}
			for (const BakeSample& bs : m_brick_bake[b])
				samples.push_back(&bs);
		}
		// The vertex bake points follow the brick samples, lit the same way; the hit lookup finds the outdoor ones.
		const u32 brick_samples = u32(samples.size());
		ls.brick_samples = brick_samples;
		for (const BakeSample& bs : m_vertex_bake)
			samples.push_back(&bs);
		const u32 texel_first = u32(samples.size());
		ls.texel_first = texel_first;
		for (const BakeSample& bs : m_texel_bake)
			samples.push_back(&bs);
		ls.collapsed_first = u32(samples.size());
		for (const BakeSample& bs : m_collapsed_bake)
			samples.push_back(&bs);
		// No hit reads the tree bake points.
		ls.tree_first = u32(samples.size());
		if (!ls.delta)
			for (const BakeSample& bs : m_tree_bake)
				samples.push_back(&bs);
		ls.shade_first = u32(samples.size());
		for (const BakeSample& bs : m_shade_bake)
			samples.push_back(&bs);
		const u32 count = u32(samples.size());
		ls.count = count;
		texel_sample.resize(m_lightmaps.size());
		for (u32 i = 0; i < m_texel_of.size(); ++i)
		{
			const TexelBake& tb = m_texel_of[i];
			xr_vector<u32>& map = texel_sample[tb.map];
			if (map.empty())
				map.assign(size_t(m_lightmaps[tb.map].width) * m_lightmaps[tb.map].height, u32(-1));
			if (map[tb.texel] == u32(-1))
				map[tb.texel] = texel_first + i;
		}
		for (u32 i = 0; i < m_vertex_of.size(); ++i)
			if (m_result.data.vertices[m_vertex_of[i].range].outdoor && !m_vertex_bake[i].hidden)
				vertex_sample.emplace(m_vertex_of[i].vert, brick_samples + i);
		const xr_vector<CollapsedMesh>& meshes = m_result.data.collapsed;
		ls.collapsed_sample.resize(meshes.size());
		for (u32 m = 0; m < meshes.size(); ++m)
			ls.collapsed_sample[m].assign(meshes[m].positions.size(), u32(-1));
		for (u32 i = 0; i < m_collapsed_of.size(); ++i)
			ls.collapsed_sample[m_collapsed_of[i].mesh][m_collapsed_of[i].index] = ls.collapsed_first + i;
		for (u32 m = 0; m < m_collapsed_tri_src.size(); ++m)
			for (u32 k = 0; k < m_collapsed_tri_src[m].size(); ++k)
				ls.collapsed_tris[m_collapsed_tri_src[m][k]].push_back((u64(m) << 32) | k);
		ls.zoned.assign(m_normal.size(), 0);
	}

	bool Baker::BareRecord(const LightState& ls, u32 s) const
	{
		if (TreeMode() || m_inputs.scene_trees)
			return false;
		if (s >= ls.tree_first)
			return ls.zone_first && s >= ls.zone_first;
		if (s < ls.brick_samples)
			return m_inputs.indoor_bare != 0;
		if (s < ls.texel_first)
			return m_inputs.indoor_bare || m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].outdoor;
		return true;
	}

	void Baker::IndexFrozen(LightState& ls)
	{
		const Data* d = m_inputs.frozen;
		if (!d)
			return;
		ls.frozen_first = AllFrozen();
		for (u32 i = 0; i < d->bricks.size(); ++i)
		{
			const Brick& b = d->bricks[i];
			if (!AllFrozen() && InRanges(b.coord))
				continue;
			ls.frozen_brick_index.emplace(brick_key(b.coord.x, b.coord.y, b.coord.z), u32(ls.frozen_bricks.size()));
			ls.frozen_bricks.push_back(i);
			u32 first = 0;
			for (u32 p = 0; p < BRICK_POINTS; ++p)
			{
				ls.frozen_point_first.push_back(first);
				first += b.counts[p];
			}
		}
		ls.frozen_texels.assign(m_lightmaps.size(), nullptr);
		for (const TexelMap& m : d->texels)
			for (u32 i = 0; i < m_lightmaps.size(); ++i)
				if (m_inputs.lightmaps[i].first == m.name && m.width == m_lightmaps[i].width &&
					m.height == m_lightmaps[i].height)
					ls.frozen_texels[i] = &m;
		// A range read from a file is tied to no visual: it goes by its key.
		std::unordered_map<u64, u32> by_buffer; // vertex buffer << 32 | base vertex -> range
		std::unordered_map<u64, u32> by_key; // VisualKey::vertices -> range
		for (u32 r = 0; r < d->vertices.size(); ++r)
		{
			const VertexRange& range = d->vertices[r];
			if (!range.outdoor)
				continue;
			if (range.visual != u32(-1))
				by_buffer.emplace(u64(range.vb) << 32 | range.base, r);
			else if (range.key)
				by_key.emplace(range.key, r);
		}
		ls.frozen_range.assign(m_geom_ranges.size(), u32(-1));
		for (u32 g = 0; g < m_geom_ranges.size(); ++g)
		{
			const GeomRange& gr = m_geom_ranges[g];
			const auto it = by_buffer.find(u64(gr.vb) << 32 | gr.base);
			if (it != by_buffer.end())
			{
				ls.frozen_range[g] = it->second;
				continue;
			}
			const u64 key = gr.visual < m_inputs.visual_keys.size() ? m_inputs.visual_keys[gr.visual].vertices : 0;
			const auto by = key ? by_key.find(key) : by_key.end();
			if (by != by_key.end())
				ls.frozen_range[g] = by->second;
		}
		u32 first = 0;
		for (u32 i = 0; i < d->colour.blocks.size(); ++i)
		{
			const ColourBlock& b = d->colour.blocks[i];
			ls.frozen_colour_index.emplace(brick_key(b.coord.x, b.coord.y, b.coord.z), i);
			ls.frozen_colour_first.push_back(first);
			for (u32 a = 0; a < COLOUR_AXES; ++a)
				first += BitCount(b.mask[a]);
		}
		xr_vector<std::pair<u64, u64>> keyed; // cell, mesh << 32 | triangle
		for (u32 m = 0; m < d->collapsed.size(); ++m)
		{
			const CollapsedMesh& mesh = d->collapsed[m];
			if (mesh.lights.size() != mesh.positions.size())
				continue;
			for (u32 k = 0; k + 3 <= mesh.indices.size(); k += 3)
			{
				Fbox b;
				b.invalidate();
				for (u32 c = 0; c < 3; ++c)
					b.modify(mesh.positions[mesh.indices[k + c]]);
				const float C = FROZEN_MESH_CELL;
				for (int z = iFloor(b.min.z / C); z <= iFloor(b.max.z / C); ++z)
					for (int y = iFloor(b.min.y / C); y <= iFloor(b.max.y / C); ++y)
						for (int x = iFloor(b.min.x / C); x <= iFloor(b.max.x / C); ++x)
							keyed.push_back({brick_key(x, y, z), (u64(m) << 32) | (k / 3)});
			}
		}
		std::sort(keyed.begin(), keyed.end());
		ls.frozen_mesh_refs.resize(keyed.size());
		for (u32 i = 0; i < keyed.size(); ++i)
		{
			ls.frozen_mesh_refs[i] = keyed[i].second;
			ls.frozen_mesh_cells.emplace(keyed[i].first, std::make_pair(i, 0u)).first->second.second++;
		}
	}

	void Baker::AllocateLight(LightState& ls)
	{
		const u32 count = ls.count;
		auto& pilot_dirs = ls.pilot_dirs;
		auto& sun_dir = ls.sun_dir;

		ls.light.Close();

		const u32 passes = TreeMode() ? 1 : m_inputs.bounces + 1;
		ls.passes = passes;
		const u32 rays = TreeMode() ? _min(_max(1u, m_inputs.rays), TREE_RAYS) : _max(1u, m_inputs.rays);
		ls.rays = rays;
		// Guided sampling: per sample and pass, a quarter of the rays (the pilot) go out evenly and record where light
		// comes from on GUIDE_CELLS cells of equal solid angle (cos theta in GUIDE_Z bands, azimuth in GUIDE_PHI
		// sectors); the others pick a cell by that light with probability 1 - GUIDE_UNIFORM, else any direction. Every
		// ray is weighted by 1 / its probability density, so the estimate stays unbiased.
		const u32 pilot_rays = _max(1u, rays / 4);
		ls.pilot_rays = pilot_rays;
		const u32 main_rays = rays - pilot_rays;
		ls.main_rays = main_rays;
		uniform_hemi_dirs(pilot_rays, pilot_dirs);

		ls.thread_stats.resize(Threads());
		ls.spikes.resize(Threads());

		for (u32 k = 0; k < SUN_HOURS; ++k)
			sun_dir[k] = m_inputs.sun_known ? SunAt(float(k)) : Fvector().set(0.f, -1.f, 0.f);
		BuildCoarse(ls);
		IndexPassTiles(ls);
		if (!ls.rows_raw.Open("raw") || !ls.rows_end.Open("end") || !ls.src_rows.Open("source"))
			Cancel();
		ls.rows_zone.Close();
		ls.zone_src_rows.Close();
		ls.link_file.Close();
		ls.src_peak = 0;
		// A gather's rays meet geometry within the reach of its origins, which lie within a ring's triangles of its
		// bake point; the lookup at a hit reads samples within a triangle (vertices, collapsed chart meshes), two texels
		// or two lattice steps of it.
		ls.window_tiles = INT_MAX;
		if (ls.coarse && m_inputs.reach < m_ray_range)
		{
			float edge = 0.f, texel = 0.f;
			auto longest = [&](const Fvector& a, const Fvector& b, const Fvector& c)
			{
				edge = _max(edge, _max(a.distance_to(b), _max(b.distance_to(c), c.distance_to(a))));
			};
			for (u32 t = 0; t < m_normal.size(); ++t)
				if (m_vanilla_source[t] == VANILLA_VERTEX || m_collapsed[t])
					longest(m_verts[m_index[t * 3]], m_verts[m_index[t * 3 + 1]], m_verts[m_index[t * 3 + 2]]);
			for (const CollapsedMesh& m : m_result.data.collapsed)
				for (size_t i = 0; i + 2 < m.indices.size(); i += 3)
					longest(m.positions[m.indices[i]], m.positions[m.indices[i + 1]], m.positions[m.indices[i + 2]]);
			for (const TexelBake& tb : m_texel_of)
				texel = _max(texel, tb.size);
			const float w = m_inputs.reach + 2.f * edge + 2.f * texel + 2.f * m_inputs.spacing;
			ls.window_tiles = iCeil(w / BAKE_TILE);
			Msg("* SGI: the light passes hold the source within %.0f m of the tile they gather, %d tiles around it "
			    "(triangle edges up to %.1f m, texels up to %.2f m)",
			    w, ls.window_tiles, edge, texel);
		}
	}

	void Baker::BuildCoarse(LightState& ls)
	{
		ls.coarse = m_inputs.reach > 0.f && m_inputs.kind == FILE_SCENE && m_inputs.whole_level && !ls.delta;
		if (!ls.coarse)
			return;
		const float C = COARSE_CELL;
		Fbox box;
		box.invalidate();
		for (const Fvector& v : m_verts)
			box.modify(v);
		const Ivector3 lo = {iFloor(box.min.x / C), iFloor(box.min.y / C), iFloor(box.min.z / C)};
		const Ivector3 n = {iFloor(box.max.x / C) - lo.x + 1, iFloor(box.max.y / C) - lo.y + 1,
		                    iFloor(box.max.z / C) - lo.z + 1};
		ls.coarse_lo = lo;
		ls.coarse_n = n;
		ls.coarse_grid.assign(size_t(n.x) * n.y * n.z, u32(-1));
		xr_vector<float> axis, bounds, area, rho;
		xr_vector<Fvector> chroma;
		auto cell_of = [&](const Fvector& p)
		{
			const int x = iFloor(p.x / C) - lo.x, y = iFloor(p.y / C) - lo.y, z = iFloor(p.z / C) - lo.z;
			if (x < 0 || y < 0 || z < 0 || x >= n.x || y >= n.y || z >= n.z)
				return u32(-1);
			u32& c = ls.coarse_grid[(size_t(z) * n.y + y) * n.x + x];
			if (c == u32(-1))
			{
				c = u32(axis.size() / 3);
				axis.resize(axis.size() + 3, 0.f);
				bounds.insert(bounds.end(), {flt_max, flt_max, flt_max, -flt_max, -flt_max, -flt_max});
				area.resize(area.size() + 6, 0.f);
				rho.resize(rho.size() + 6, 0.f);
				chroma.resize(chroma.size() + 6, Fvector().set(0.f, 0.f, 0.f));
			}
			return c;
		};
		// Each triangle as k * k pieces of equal area, k from its longest edge, each in the cell of its centroid.
		const float STEP = C * .25f;
		for (u32 t = 0; t < u32(m_normal.size()); ++t)
		{
			if (m_tree_tri[t])
				continue;
			const Fvector& a = m_verts[m_index[t * 3]];
			const Fvector& b = m_verts[m_index[t * 3 + 1]];
			const Fvector& c = m_verts[m_index[t * 3 + 2]];
			Fvector e1, e2, cross;
			e1.sub(b, a);
			e2.sub(c, a);
			cross.crossproduct(e1, e2);
			const float tri_area = cross.magnitude() * .5f;
			if (!(tri_area > 0.f))
				continue;
			const float longest = _max(e1.magnitude(), _max(e2.magnitude(), b.distance_to(c)));
			const u32 k = _min(u32(iCeil(longest / STEP)), 1024u);
			const u32 pieces = _max(k, 1u);
			const float w = (m_class[t] == SHADER_AREF ? COARSE_AREF : 1.f) * tri_area / float(pieces * pieces);
			const Fvector& nrm = m_normal[t];
			const u32 face = ColourAxis(nrm);
			float half[3];
			for (u32 x = 0; x < 3; ++x)
				half[x] = (_abs((&e1.x)[x]) + _abs((&e2.x)[x])) * .5f / float(pieces);
			for (u32 i = 0; i < pieces; ++i)
				for (u32 j = 0; i + j < pieces; ++j)
					for (u32 flip = 0; flip < 2; ++flip)
					{
						if (flip && i + j + 1 >= pieces)
							continue;
						const float third = flip ? 2.f / 3.f : 1.f / 3.f;
						Fvector p;
						p.mad(a, e1, (float(i) + third) / float(pieces)).mad(e2, (float(j) + third) / float(pieces));
						const u32 cell = cell_of(p);
						if (cell == u32(-1))
							continue;
						for (u32 x = 0; x < 3; ++x)
						{
							axis[size_t(cell) * 3 + x] += w * _abs((&nrm.x)[x]);
							float* box_of = &bounds[size_t(cell) * 6];
							box_of[x] = _min(box_of[x], (&p.x)[x] - half[x]);
							box_of[3 + x] = _max(box_of[3 + x], (&p.x)[x] + half[x]);
						}
						area[size_t(cell) * 6 + face] += w;
						rho[size_t(cell) * 6 + face] += w * m_tri_albedo[t];
						chroma[size_t(cell) * 6 + face].mad(m_tri_chroma[t], w);
					}
		}
		// The bounds within their cell, at least COARSE_THIN thick.
		const u32 cells = u32(axis.size() / 3);
		for (u32 cell = 0; cell < cells; ++cell)
		{
			float* box_of = &bounds[size_t(cell) * 6];
			for (u32 x = 0; x < 3; ++x)
			{
				const float base = float(iFloor((box_of[x] + box_of[3 + x]) * .5f / C)) * C;
				float lo_x = _max(box_of[x], base), hi_x = _min(box_of[3 + x], base + C);
				if (hi_x - lo_x < COARSE_THIN)
				{
					const float thin = COARSE_THIN * .5f;
					const float m = _min(_max((lo_x + hi_x) * .5f, base + thin), base + C - thin);
					lo_x = m - thin;
					hi_x = m + thin;
				}
				box_of[x] = lo_x;
				box_of[3 + x] = hi_x;
			}
		}
		for (size_t f = 0; f < area.size(); ++f)
			if (area[f] > 0.f)
			{
				rho[f] /= area[f];
				chroma[f].div(area[f]);
			}
		ls.coarse_area.swap(axis);
		ls.coarse_box.swap(bounds);
		ls.coarse_rho.swap(rho);
		ls.coarse_chroma.swap(chroma);
		m_stats.coarse_cells = cells;
	}

	void Baker::CoarseLight(LightState& ls)
	{
		if (!ls.coarse)
			return;
		const size_t K = SUN_HOURS;
		const float C = COARSE_CELL;
		const float* const h2f = HalfTable();
		const Ivector3& lo = ls.coarse_lo;
		const Ivector3& n = ls.coarse_n;
		// The samples a hit lookup reads, by the cell of their point and the facing of their normal.
		auto slot = [&](u32 s)
		{
			const BakeSample& bs = *ls.samples[s];
			if (bs.hidden || (s >= ls.tree_first && s < ls.count))
				return size_t(-1);
			const int x = iFloor(bs.p.x / C) - lo.x, y = iFloor(bs.p.y / C) - lo.y, z = iFloor(bs.p.z / C) - lo.z;
			if (x < 0 || y < 0 || z < 0 || x >= n.x || y >= n.y || z >= n.z)
				return size_t(-1);
			const u32 c = ls.coarse_grid[(size_t(z) * n.y + y) * n.x + x];
			return c == u32(-1) ? size_t(-1) : size_t(c) * 6 + ColourAxis(bs.n);
		};
		ls.coarse_light_of.assign(ls.coarse_rho.size(), u32(-1));
		u32 lights = 0;
		// Summed over the source rows tile by tile; a light's index is its first sample's place in that order.
		xr_vector<double> sums;
		xr_vector<u32> points;
		xr_vector<SourceRow> rows;
		const u32 tiles = u32(ls.tile_cell.size());
		for (u32 t = 0; t < tiles && !Cancelled(); ++t)
		{
			const bool zone = t >= ls.main_tiles;
			const xr_vector<u32>& tile_samples = zone ? ls.zone_tile_samples : ls.tile_samples;
			const TileFile& file = zone ? ls.zone_src_rows : ls.src_rows;
			const bool written = ls.src_written[t] != 0;
			HoldPoints(ls, t, 0);
			rows.resize(ls.tile_rows[t]);
			if (written &&
			    !file.Read(u64(ls.tile_row0[t]) * sizeof(SourceRow), rows.data(), rows.size() * sizeof(SourceRow)))
			{
				Cancel();
				return;
			}
			for (u32 i = 0; i < ls.tile_rows[t]; ++i)
			{
				const u32 s = tile_samples[ls.tile_row0[t] + i];
				const size_t f = slot(s);
				if (f == size_t(-1))
					continue;
				u32& l = ls.coarse_light_of[f];
				if (l == u32(-1))
				{
					l = lights++;
					sums.resize(size_t(lights) * COARSE_LIGHT, 0.0);
					points.push_back(0);
				}
				if (!written)
					continue;
				double* o = &sums[size_t(l) * COARSE_LIGHT];
				const SourceRow& r = rows[i];
				o[0] += h2f[r.e];
				for (size_t k = 0; k < K; ++k)
				{
					o[1 + k] += h2f[r.t[k]];
					o[1 + K + k] += h2f[r.g[k]];
				}
				for (u32 k = 0; k < 6; ++k)
					o[1 + 2 * K + k] += h2f[r.c[k]];
				points[l]++;
			}
		}
		xr_vector<float> light(size_t(lights) * COARSE_LIGHT, 0.f);
		for (u32 l = 0; l < lights; ++l)
			if (points[l])
				for (u32 k = 0; k < COARSE_LIGHT; ++k)
					light[size_t(l) * COARSE_LIGHT + k] = float(sums[size_t(l) * COARSE_LIGHT + k] / double(points[l]));
		ls.coarse_light.swap(light);
		m_stats.coarse_lights = lights;
	}

	bool Baker::CoarseHit(const LightState& ls, const Fvector& from, const Fvector& dir, float t0, float t1, u32& cell,
	                      u32& face, float& t) const
	{
		const float C = COARSE_CELL;
		const int lo[3] = {ls.coarse_lo.x, ls.coarse_lo.y, ls.coarse_lo.z};
		const int n[3] = {ls.coarse_n.x, ls.coarse_n.y, ls.coarse_n.z};
		float ta = t0, tb = t1;
		for (u32 a = 0; a < 3; ++a)
		{
			const float o = (&from.x)[a], d = (&dir.x)[a];
			const float b0 = float(lo[a]) * C, b1 = float(lo[a] + n[a]) * C;
			if (_abs(d) < 1e-12f)
			{
				if (o < b0 || o > b1)
					return false;
				continue;
			}
			float u = (b0 - o) / d, v = (b1 - o) / d;
			if (u > v)
				std::swap(u, v);
			ta = _max(ta, u);
			tb = _min(tb, v);
		}
		if (ta >= tb)
			return false;
		auto bits = [](float f)
		{
			u32 u;
			memcpy(&u, &f, 4);
			return u;
		};
		const u32 seed = hash_u32(bits(from.x) * 73856093u ^ bits(from.y) * 19349663u ^ bits(from.z) * 83492791u ^
		                          bits(dir.x) * 2654435761u ^ bits(dir.y) * 2246822519u ^ bits(dir.z) * 3266489917u);
		int i[3], step[3];
		float next[3], delta[3];
		for (u32 a = 0; a < 3; ++a)
		{
			const float o = (&from.x)[a], d = (&dir.x)[a];
			i[a] = clampr(iFloor((o + d * ta) / C) - lo[a], 0, n[a] - 1);
			if (d > 0.f)
			{
				step[a] = 1;
				next[a] = (float(lo[a] + i[a] + 1) * C - o) / d;
				delta[a] = C / d;
			}
			else if (d < 0.f)
			{
				step[a] = -1;
				next[a] = (float(lo[a] + i[a]) * C - o) / d;
				delta[a] = -C / d;
			}
			else
			{
				step[a] = 0;
				next[a] = flt_max;
				delta[a] = flt_max;
			}
		}
		float tc = ta;
		for (;;)
		{
			const float te = _min(_min(next[0], next[1]), _min(next[2], tb));
			const size_t g = (size_t(i[2]) * n[1] + i[1]) * n[0] + i[0];
			const u32 c = ls.coarse_grid[g];
			float t_in = tc, t_out = te;
			const float* box_of = c != u32(-1) ? &ls.coarse_box[size_t(c) * 6] : nullptr;
			for (u32 a = 0; box_of && a < 3; ++a)
			{
				const float o = (&from.x)[a], d = (&dir.x)[a];
				if (_abs(d) < 1e-12f)
				{
					if (o < box_of[a] || o > box_of[3 + a])
						t_out = -1.f;
					continue;
				}
				float u = (box_of[a] - o) / d, v = (box_of[3 + a] - o) / d;
				if (u > v)
					std::swap(u, v);
				t_in = _max(t_in, u);
				t_out = _min(t_out, v);
			}
			if (box_of && t_out > t_in)
			{
				// The geometry's projected area along dir over the box's cross-section, over the chord: a box's mean
				// chord along dir is its volume over that cross-section.
				const float* area = &ls.coarse_area[size_t(c) * 3];
				const float w[3] = {box_of[3] - box_of[0], box_of[4] - box_of[1], box_of[5] - box_of[2]};
				const float section = _abs(dir.x) * w[1] * w[2] + _abs(dir.y) * w[0] * w[2] + _abs(dir.z) * w[0] * w[1];
				const float alpha = (_abs(dir.x) * area[0] + _abs(dir.y) * area[1] + _abs(dir.z) * area[2]) / section;
				const float chords = (t_out - t_in) * section / (w[0] * w[1] * w[2]);
				const float stop = alpha >= 1.f ? 1.f : 1.f - powf(1.f - alpha, chords);
				if (float(hash_u32(seed ^ u32(g) * 2654435761u) >> 8) * (1.f / 16777216.f) < stop)
				{
					u32 a = 0;
					for (u32 k = 1; k < 3; ++k)
						if (_abs((&dir.x)[k]) * area[k] > _abs((&dir.x)[a]) * area[a])
							a = k;
					cell = c;
					face = a * 2 + ((&dir.x)[a] > 0.f ? 1 : 0);
					t = t_in;
					return true;
				}
			}
			if (te >= tb)
				return false;
			tc = te;
			const u32 a = next[0] <= next[1] && next[0] <= next[2] ? 0 : next[1] <= next[2] ? 1 : 2;
			i[a] += step[a];
			if (i[a] < 0 || i[a] >= n[a])
				return false;
			next[a] += delta[a];
		}
	}

	void Baker::FindNeighbours(LightState& ls)
	{
		xr_vector<Brick>& bricks = m_result.data.bricks;
		const u32 count = ls.count;
		const u32 brick_samples = ls.brick_samples;
		const u32 texel_first = ls.texel_first;
		const float c = m_inputs.spacing;
		auto& brick_index = ls.brick_index;
		auto& point_first = ls.point_first;
		auto& samples = ls.samples;
		auto& sample_point = ls.sample_point;
		auto& thread_stats = ls.thread_stats;
		if (!m_inputs.filter || !count)
			return;

		// Smoothing neighbours of each brick sample and texel bake point: samples on the same surface within the radius,
		// in sight of it, with a Gaussian weight over their distance. Found tile by tile and kept in ls.link_file.
		SetStage("smoothing neighbours");
		CTimerBase filter_timer;
		filter_timer.Start();
		if (!ls.link_file.Open("links"))
		{
			Cancel();
			return;
		}
		const int R = int(m_inputs.filter);
		const float radius = float(R) * c;
		// Adds j to out, the links of s, when it lies on s's surface within radius r and in sight of it.
		auto link = [&](u32 s, u32 j, float r, xr_vector<u32>& out, ThreadStats& ts)
		{
			const BakeSample& a = *samples[s];
			const BakeSample& b = *samples[j];
			if (b.hidden || a.pn.dotproduct(b.pn) < FILTER_COS || _abs(a.pn.dotproduct(b.p) - a.pd) > FILTER_PLANE)
				return;
			const float d2 = a.p.distance_to_sqr(b.p);
			if (d2 > r * r)
				return;
			Fvector from, to, dir;
			from.mad(a.p, a.n, FILTER_LIFT);
			to.mad(b.p, b.n, FILTER_LIFT);
			dir.sub(to, from);
			const float len = dir.magnitude();
			if (len > 1e-4f)
			{
				dir.div(len);
				Hit h;
				if (Trace(from, dir, ts, h, len))
					return;
			}
			out.push_back(j);
		};
		// Texel and collapsed chart mesh vertex bake points: neighbours among both by world position, a texel's within a
		// radius of at least TEXEL_SPAN of its own texels. The tree bake points have none.
		const u32 texel_end = ls.collapsed_first;
		const u32 texel_points = texel_end - texel_first;
		const u32 outdoor_end = ls.tree_first;
		// The texel and mesh vertex bake points of the tiles within link_tiles of the tile being linked
		// (window_cells), by cell of the radius, ascending; per such tile, its points with their cells.
		std::unordered_map<u64, xr_vector<u32>> cells;
		struct CellTile
		{
			u32 tile;
			xr_vector<std::pair<u64, u32>> points;
		};
		xr_vector<CellTile> cell_tiles;
		auto cell = [&](float v) { return iFloor(v / radius); };
		// find reads the samples of the cells within this many tiles of its sample's.
		const int link_tiles = iCeil((_max(radius, TEXEL_RADIUS_MAX) + 2.f * radius) / BAKE_TILE);
		auto window_cells = [&](u32 t)
		{
			const Ivector2 at = ls.tile_cell[t];
			auto within = [&](u32 u)
			{
				return _abs(ls.tile_cell[u].x - at.x) <= link_tiles && _abs(ls.tile_cell[u].y - at.y) <= link_tiles;
			};
			for (size_t i = 0; i < cell_tiles.size();)
			{
				if (within(cell_tiles[i].tile))
				{
					++i;
					continue;
				}
				for (const std::pair<u64, u32>& kj : cell_tiles[i].points)
				{
					const auto it = cells.find(kj.first);
					xr_vector<u32>& v = it->second;
					v.erase(std::lower_bound(v.begin(), v.end(), kj.second));
					if (v.empty())
						cells.erase(it);
				}
				cell_tiles[i] = std::move(cell_tiles.back());
				cell_tiles.pop_back();
			}
			HoldPoints(ls, t, link_tiles);
			if (Cancelled())
				return;
			for (u32 u = 0; u < ls.main_tiles; ++u)
			{
				if (!within(u) || std::any_of(cell_tiles.begin(), cell_tiles.end(),
				                              [&](const CellTile& c) { return c.tile == u; }))
					continue;
				cell_tiles.emplace_back();
				cell_tiles.back().tile = u;
				for (u32 row = ls.tile_first[u]; row < ls.tile_first[u + 1]; ++row)
				{
					const u32 j = ls.tile_samples[row];
					if (j < texel_first || j >= outdoor_end)
						continue;
					const Fvector& p = samples[j]->p;
					const u64 key = brick_key(cell(p.x), cell(p.y), cell(p.z));
					cell_tiles.back().points.emplace_back(key, j);
					xr_vector<u32>& v = cells[key];
					v.insert(std::upper_bound(v.begin(), v.end(), j), j);
				}
			}
		};
		// The links of sample s into out; returns the radius they lie within.
		auto find = [&](u32 s, ThreadStats& ts, xr_vector<u32>& out) -> float
		{
			out.clear();
			if (samples[s]->hidden)
				return 0.f;
			if (s < brick_samples)
			{
				const Ivector3& L = sample_point[s];
				for (int dz = -R; dz <= R; ++dz)
					for (int dy = -R; dy <= R; ++dy)
						for (int dx = -R; dx <= R; ++dx)
						{
							if (dx * dx + dy * dy + dz * dz > R * R)
								continue;
							const int lx = L.x + dx, ly = L.y + dy, lz = L.z + dz;
							const int bx = FloorDiv(lx, BRICK_DIM), by = FloorDiv(ly, BRICK_DIM), bz = FloorDiv(lz, BRICK_DIM);
							auto it = brick_index.find(brick_key(bx, by, bz));
							if (it == brick_index.end())
								continue;
							const u32 local = LocalPoint(lx, ly, lz, bx, by, bz);
							const u32 first = point_first[size_t(it->second) * BRICK_POINTS + local];
							const u32 n = bricks[it->second].counts[local];
							for (u32 j = first; j < first + n; ++j)
								if (j != s)
									link(s, j, radius, out, ts);
						}
				return radius;
			}
			if (s < texel_first || s >= outdoor_end)
				return 0.f;
			const u32 i = s - texel_first;
			const Fvector& p = samples[s]->p;
			const float r =
			    i < texel_points ? _max(radius, _min(TEXEL_SPAN * m_texel_of[i].size, TEXEL_RADIUS_MAX)) : radius;
			const int span = iCeil(r / radius);
			const int x = cell(p.x), y = cell(p.y), z = cell(p.z);
			for (int dz = -span; dz <= span; ++dz)
				for (int dy = -span; dy <= span; ++dy)
					for (int dx = -span; dx <= span; ++dx)
					{
						auto it = cells.find(brick_key(x + dx, y + dy, z + dz));
						if (it == cells.end())
							continue;
						for (u32 j : it->second)
							if (j != s)
								link(s, j, r, out, ts);
					}
			return r;
		};

		const u32 tiles = u32(ls.tile_first.size()) - 1;
		xr_vector<u32> tile_of(count);
		for (u32 t = 0; t < tiles; ++t)
			for (u32 row = ls.tile_first[t]; row < ls.tile_first[t + 1]; ++row)
				tile_of[ls.tile_samples[row]] = t;
		xr_vector<xr_vector<u32>> lists;
		xr_vector<float> radii;
		xr_vector<u32> counts, tile_deps;
		xr_vector<LightState::Link> entries;
		ls.dep_first.assign(1, 0);
		ls.deps.clear();
		ls.link_at.assign(tiles, 0);
		u64 at = 0;
		for (u32 t = 0; t < tiles && !Cancelled(); ++t)
		{
			const u32 first = ls.tile_first[t], n = ls.tile_first[t + 1] - first;
			const u32* list = &ls.tile_samples[first];
			if (lists.size() < n)
				lists.resize(n);
			radii.resize(n);
			window_cells(t);
			if (Cancelled())
				break;
			ParallelFor(n, [&](u32 i, u32 thread) { radii[i] = find(list[i], thread_stats[thread], lists[i]); });
			tile_deps.assign(1, t);
			for (u32 i = 0; i < n; ++i)
				for (u32 j : lists[i])
					tile_deps.push_back(tile_of[j]);
			std::sort(tile_deps.begin(), tile_deps.end());
			tile_deps.erase(std::unique(tile_deps.begin(), tile_deps.end()), tile_deps.end());
			R_ASSERT(tile_deps.size() <= (1u << (32 - LightState::LINK_DEP_SHIFT)));
			counts.resize(n);
			entries.clear();
			for (u32 i = 0; i < n; ++i)
			{
				const u32 s = list[i];
				counts[i] = u32(lists[i].size());
				if (s < brick_samples)
					m_stats.filter_links += counts[i];
				else if (s >= texel_first && s < texel_end)
					m_stats.filter_texel_links += counts[i];
				else if (s >= texel_end && s < outdoor_end)
					m_stats.filter_collapsed_links += counts[i];
				const Fvector& p = samples[s]->p;
				for (u32 j : lists[i])
				{
					const u32 dep =
					    u32(std::lower_bound(tile_deps.begin(), tile_deps.end(), tile_of[j]) - tile_deps.begin());
					const u32 place = ls.row_of[j] - ls.tile_first[tile_of[j]];
					R_ASSERT(place < (1u << LightState::LINK_DEP_SHIFT));
					entries.push_back({dep << LightState::LINK_DEP_SHIFT | place,
					                   LinkWeight(p.distance_to_sqr(samples[j]->p), radii[i])});
				}
				for (u32 k = 0; k < ls.trace.size(); ++k)
					if (ls.trace[k] == s)
						Msg("* SGI trace: sample %u has %u smoothing neighbours", s, counts[i]);
			}
			ls.link_at[t] = at;
			if (!ls.link_file.Write(at, counts.data(), counts.size() * sizeof(u32)) ||
			    !ls.link_file.Write(at + counts.size() * sizeof(u32), entries.data(),
			                        entries.size() * sizeof(LightState::Link)))
				Cancel();
			at += counts.size() * sizeof(u32) + entries.size() * sizeof(LightState::Link);
			ls.deps.insert(ls.deps.end(), tile_deps.begin(), tile_deps.end());
			ls.dep_first.push_back(u32(ls.deps.size()));
		}
		if (Cancelled())
			return;
		ls.linked = true;
		m_stats.filter_texels = texel_points;
		for (u32 i = 0; i < texel_points; ++i)
		{
			const float r = _min(TEXEL_SPAN * m_texel_of[i].size, TEXEL_RADIUS_MAX);
			if (r <= radius)
				continue;
			m_stats.filter_texels_wide++;
			m_stats.filter_radius_max = _max(m_stats.filter_radius_max, r);
		}
		m_stats.filter_collapsed = outdoor_end - texel_end;
		m_stats.ms_filter = filter_timer.GetElapsed_ms();
		SetStage("light");
	}

	void Baker::SmoothSweep(LightState& ls)
	{
		const size_t K = SUN_HOURS;
		const u32 tiles = u32(ls.tile_first.size()) - 1;
		// Averages each brick sample and texel bake point with its neighbours, each weighted down by how far their
		// estimates differ in units of the two standard errors: differences the rays' noise cannot explain are kept.
		// The neighbours' and the weights' values are the raw rows of this pass's gathers.
		auto weight = [](float a, float b, float var_a, float var_b)
		{
			const float diff = a - b;
			const float rel = FILTER_REL * _max(_abs(a), _abs(b));
			const float spread = FILTER_K * FILTER_K * (var_a + var_b) + rel * rel + 1e-12f;
			return expf(-diff * diff / spread);
		};
		// Channels: E, CE (3), CT (3), T per hour. E and CE take the sky's weight, CT and T the sun's.
		static const u32 C = 7 + SUN_HOURS;
		auto chan = [](const StateRow& r, u32 c) -> float
		{
			if (c == 0)
				return r.e;
			if (c < 4)
				return (&r.ce.x)[c - 1];
			if (c < 7)
				return (&r.ct.x)[c - 4];
			return r.t[c - 7];
		};
		auto set_chan = [](StateRow& r, u32 c, float v)
		{
			if (c == 0)
				r.e = v;
			else if (c < 4)
				(&r.ce.x)[c - 1] = v;
			else if (c < 7)
				(&r.ct.x)[c - 4] = v;
			else
				r.t[c - 7] = v;
		};
		// The raw rows of the tiles the current one's links reach, and per row its daily sum of T.
		struct Loaded
		{
			u32 tile;
			xr_vector<StateRow> rows;
			xr_vector<float> day;
		};
		xr_vector<Loaded> loaded;
		xr_vector<const Loaded*> dep;
		xr_vector<u32> counts, link_first;
		xr_vector<LightState::Link> links;
		xr_vector<StateRow> out;
		xr_vector<SourceRow> src;
		const bool smooth = ls.linked && m_inputs.filter;
		ls.DropSource();
		for (u32 t = 0; t < tiles && !Cancelled(); ++t)
		{
			const u32 first = ls.tile_first[t], n = ls.tile_first[t + 1] - first;
			const u32* list = &ls.tile_samples[first];
			const u32* d = &ls.deps[ls.dep_first[t]];
			const u32 nd = ls.dep_first[t + 1] - ls.dep_first[t];
			loaded.erase(std::remove_if(loaded.begin(), loaded.end(),
			                            [&](const Loaded& l) { return !std::binary_search(d, d + nd, l.tile); }),
			             loaded.end());
			for (u32 k = 0; k < nd; ++k)
			{
				if (std::find_if(loaded.begin(), loaded.end(), [&](const Loaded& l) { return l.tile == d[k]; }) !=
				    loaded.end())
					continue;
				loaded.emplace_back();
				Loaded& l = loaded.back();
				l.tile = d[k];
				const u32 lf = ls.tile_first[d[k]], ln = ls.tile_first[d[k] + 1] - lf;
				l.rows.resize(ln);
				if (!ls.rows_raw.Read(u64(lf) * sizeof(StateRow), l.rows.data(), size_t(ln) * sizeof(StateRow)))
				{
					Cancel();
					return;
				}
				l.day.resize(ln);
				for (u32 i = 0; i < ln; ++i)
				{
					float sum = 0.f;
					for (size_t h = 0; h < K; ++h)
						sum += l.rows[i].t[h];
					l.day[i] = sum;
				}
			}
			dep.resize(nd);
			const Loaded* self = nullptr;
			for (u32 k = 0; k < nd; ++k)
			{
				dep[k] = &*std::find_if(loaded.begin(), loaded.end(), [&](const Loaded& l) { return l.tile == d[k]; });
				if (d[k] == t)
					self = dep[k];
			}
			out.assign(self->rows.begin(), self->rows.end());
			if (smooth)
			{
				counts.resize(n);
				if (!ls.link_file.Read(ls.link_at[t], counts.data(), size_t(n) * sizeof(u32)))
				{
					Cancel();
					return;
				}
				link_first.resize(n + 1);
				link_first[0] = 0;
				for (u32 i = 0; i < n; ++i)
					link_first[i + 1] = link_first[i] + counts[i];
				links.resize(link_first[n]);
				if (!ls.link_file.Read(ls.link_at[t] + u64(n) * sizeof(u32), links.data(),
				                       links.size() * sizeof(LightState::Link)))
				{
					Cancel();
					return;
				}
				ParallelFor(n, [&](u32 i, u32)
				{
					const StateRow& a = self->rows[i];
					const float day_a = self->day[i];
					float sum[C], sum_v[4];
					for (u32 c = 0; c < C; ++c)
						sum[c] = chan(a, c);
					float sum_d = a.ed, w_sky = 1.f, w_sun = 1.f;
					for (u32 k = 0; k < 4; ++k)
						sum_v[k] = a.v[k];
					for (u32 l = link_first[i]; l < link_first[i + 1]; ++l)
					{
						const LightState::Link& lk = links[l];
						const Loaded& at = *dep[lk.slot >> LightState::LINK_DEP_SHIFT];
						const u32 place = lk.slot & ((1u << LightState::LINK_DEP_SHIFT) - 1);
						const StateRow& b = at.rows[place];
						const float ws = lk.w * weight(a.e, b.e, a.var_e, b.var_e);
						const float wt = lk.w * weight(day_a, at.day[place], a.var_t, b.var_t);
						w_sky += ws;
						w_sun += wt;
						for (u32 c = 0; c < C; ++c)
							sum[c] += (c < 4 ? ws : wt) * chan(b, c);
						sum_d += ws * b.ed;
						for (u32 k = 0; k < 4; ++k)
							sum_v[k] += ws * b.v[k];
					}
					StateRow& o = out[i];
					for (u32 c = 0; c < C; ++c)
						set_chan(o, c, sum[c] / (c < 4 ? w_sky : w_sun));
					o.ed = sum_d / w_sky;
					for (u32 k = 0; k < 4; ++k)
						o.v[k] = sum_v[k] / w_sky;
				});
			}
			src.assign(n, SourceRow{});
			if (ls.src_written[t] &&
			    !ls.src_rows.Read(u64(first) * sizeof(SourceRow), src.data(), size_t(n) * sizeof(SourceRow)))
			{
				Cancel();
				return;
			}
			ParallelFor(n, [&](u32 i, u32)
			{
				const u32 s = list[i];
				const u32 g = WeldSource(ls, s, false);
				if (g != u32(-1))
				{
					R_ASSERT(ls.row_of[g] >= first && ls.row_of[g] - first < n);
					const StateRow& from = out[ls.row_of[g] - first];
					StateRow& to = out[i];
					to.e = from.e;
					to.ed = from.ed;
					for (u32 k = 0; k < 4; ++k)
						to.v[k] = from.v[k];
					for (size_t h = 0; h < K; ++h)
						to.t[h] = from.t[h];
					to.ce = from.ce;
					to.ct = from.ct;
				}
				const StateRow& r = out[i];
				RefreshSource(r, src[i]);
				const auto site = ls.site_light.find(s);
				if (site != ls.site_light.end())
				{
					site->second.sky = r.e / PI;
					for (size_t h = 0; h < K; ++h)
						site->second.sun[h] = r.t[h];
				}
			});
			for (u32 k = 0; k < ls.trace.size(); ++k)
			{
				const u32 row = ls.row_of[ls.trace[k]];
				if (row < first || row >= first + n)
					continue;
				ls.trace_raw[k * 2] = self->rows[row - first].e;
				ls.trace_raw[k * 2 + 1] = self->rows[row - first].t[ls.trace_hour];
				ls.trace_final[k * 2] = out[row - first].e;
				ls.trace_final[k * 2 + 1] = out[row - first].t[ls.trace_hour];
			}
			if (!ls.rows_end.Write(u64(first) * sizeof(StateRow), out.data(), size_t(n) * sizeof(StateRow)) ||
			    !ls.src_rows.Write(u64(first) * sizeof(SourceRow), src.data(), size_t(n) * sizeof(SourceRow)))
			{
				Cancel();
				return;
			}
			ls.end_written[t] = 1;
			ls.src_written[t] = 1;
		}
	}

	void Baker::StoreLight(LightState& ls)
	{
		if (!ls.light.Open(u32(ls.samples.size())))
		{
			Cancel();
			return;
		}
		xr_vector<StateRow> rows;
		auto load = [&](const xr_vector<u32>& tile_first, const xr_vector<u32>& tile_samples, const TileFile& file,
		                const xr_vector<u8>& written, u32 base)
		{
			for (u32 t = 0; t + 1 < tile_first.size() && !Cancelled(); ++t)
			{
				if (!written[t])
					continue;
				HoldPoints(ls, base + t, 0);
				const u32 first = tile_first[t], count = tile_first[t + 1] - first;
				rows.resize(count);
				if (!file.Read(u64(first) * sizeof(StateRow), rows.data(), size_t(count) * sizeof(StateRow)))
				{
					Cancel();
					return;
				}
				for (u32 i = 0; i < count; ++i)
				{
					const StateRow& r = rows[i];
					LightRows::Row l;
					l.e = r.e;
					l.ed = r.ed;
					l.ce = r.ce;
					l.ct = r.ct;
					for (u32 k = 0; k < 4; ++k)
						l.v[k] = r.v[k];
					for (u32 h = 0; h < SUN_HOURS; ++h)
						l.t[h] = r.t[h];
					const BakeSample& bs = *ls.samples[tile_samples[first + i]];
					l.p = bs.p;
					l.n = bs.n;
					l.hidden = bs.hidden;
					if (!ls.light.Add(tile_samples[first + i], l))
					{
						Cancel();
						return;
					}
				}
			}
		};
		load(ls.tile_first, ls.tile_samples, ls.rows_end, ls.end_written, 0);
		load(ls.zone_tile_first, ls.zone_tile_samples, ls.rows_zone, ls.zone_written, ls.main_tiles);
		HoldPoints(ls, u32(-1), 0);
		ls.point_file.Close();
		if (!Cancelled() && !ls.light.Finish())
			Cancel();
		ls.rows_raw.Close();
		ls.rows_end.Close();
		ls.rows_zone.Close();
		ls.link_file.Close();
	}

	void Baker::RefreshSource(const StateRow& row, SourceRow& src) const
	{
		src.e = ToHalf(row.e);
		for (size_t k = 0; k < SUN_HOURS; ++k)
			src.t[k] = ToHalf(row.t[k]);
		for (u32 k = 0; k < 3; ++k)
		{
			src.c[k] = ToHalf((&row.ce.x)[k]);
			src.c[3 + k] = ToHalf((&row.ct.x)[k]);
		}
	}

	void Baker::LoadSourceWindow(LightState& ls, u32 tile)
	{
		const u32 tiles = u32(ls.tile_cell.size());
		const Ivector2 at = ls.tile_cell[tile];
		const int k = ls.window_tiles;
		auto held = [&](u32 t)
		{
			return k == INT_MAX || (_abs(ls.tile_cell[t].x - at.x) <= k && _abs(ls.tile_cell[t].y - at.y) <= k);
		};
		ls.src_loaded.erase(std::remove_if(ls.src_loaded.begin(), ls.src_loaded.end(),
		                                   [&](const LightState::SourceTile& l) { return !held(l.tile); }),
		                    ls.src_loaded.end());
		ls.src_at.assign(tiles, nullptr);
		for (const LightState::SourceTile& l : ls.src_loaded)
			ls.src_at[l.tile] = l.rows.data();
		u64 bytes = 0;
		for (u32 t = 0; t < tiles; ++t)
		{
			if (!held(t))
				continue;
			bytes += u64(ls.tile_rows[t]) * sizeof(SourceRow);
			if (ls.src_at[t])
				continue;
			ls.src_loaded.emplace_back();
			LightState::SourceTile& l = ls.src_loaded.back();
			l.tile = t;
			l.rows.assign(ls.tile_rows[t], SourceRow{});
			const TileFile& file = t < ls.main_tiles ? ls.src_rows : ls.zone_src_rows;
			if (ls.src_written[t] && !file.Read(u64(ls.tile_row0[t]) * sizeof(SourceRow), l.rows.data(),
			                                    l.rows.size() * sizeof(SourceRow)))
			{
				Cancel();
				return;
			}
		}
		for (const LightState::SourceTile& l : ls.src_loaded)
			ls.src_at[l.tile] = l.rows.data();
		ls.src_peak = _max(ls.src_peak, bytes);
	}

	void Baker::SpillPoints(LightState& ls)
	{
		if (ls.texel_first == ls.collapsed_first)
			return;
		if (!ls.point_file.Open("points"))
		{
			Cancel();
			return;
		}
		xr_vector<BakeSample> rows;
		for (u32 t = 0; t < ls.main_tiles && !Cancelled(); ++t)
		{
			const u32 first = ls.tile_row0[t], n = ls.tile_rows[t];
			rows.resize(n);
			for (u32 i = 0; i < n; ++i)
				rows[i] = *ls.samples[ls.tile_samples[first + i]];
			if (!ls.point_file.Write(u64(first) * sizeof(BakeSample), rows.data(), size_t(n) * sizeof(BakeSample)))
				Cancel();
		}
		for (u32 s = ls.texel_first; s < ls.collapsed_first; ++s)
			ls.samples[s] = nullptr;
		m_texel_bake.clear_and_free();
	}

	void Baker::SpillTexelOf(LightState& ls)
	{
		if (m_texel_of.empty())
			return;
		ls.site_base_uv.assign(m_zone_sites.size(), 0);
		for (u32 i = 0; i < m_zone_sites.size(); ++i)
			if (!m_zone_sites[i].mesh)
				ls.site_base_uv[i] = BaseUV(m_vanilla_source[m_texel_of[m_zone_sites[i].a].tri]) ? 1 : 0;
		ls.texel_of_count = u32(m_texel_of.size());
		if (!ls.texel_of_file.Open("texel_of") ||
		    !ls.texel_of_file.Write(0, m_texel_of.data(), m_texel_of.size() * sizeof(TexelBake)))
		{
			Cancel();
			return;
		}
		m_texel_of.clear_and_free();
	}

	void Baker::LoadTexelOf(LightState& ls)
	{
		if (!ls.texel_of_file.IsOpen())
			return;
		m_texel_of.resize(ls.texel_of_count);
		if (!ls.texel_of_file.Read(0, m_texel_of.data(), m_texel_of.size() * sizeof(TexelBake)))
			Cancel();
		ls.texel_of_file.Close();
		xr_vector<u8>().swap(ls.site_base_uv);
	}

	void Baker::HoldPoints(LightState& ls, u32 tile, int around)
	{
		if (!ls.point_file.IsOpen())
			return;
		const bool main = tile < ls.main_tiles;
		auto held = [&](u32 t)
		{
			return main && _abs(ls.tile_cell[t].x - ls.tile_cell[tile].x) <= around &&
				_abs(ls.tile_cell[t].y - ls.tile_cell[tile].y) <= around;
		};
		// The samples entries of tile t's texels at points, or nullptr.
		auto point_at = [&](u32 t, const BakeSample* points)
		{
			for (u32 i = 0; i < ls.tile_rows[t]; ++i)
			{
				const u32 s = ls.tile_samples[ls.tile_row0[t] + i];
				if (s >= ls.texel_first && s < ls.collapsed_first)
					ls.samples[s] = points ? points + i : nullptr;
			}
		};
		xr_vector<LightState::PointTile>& loaded = ls.point_loaded;
		for (size_t i = 0; i < loaded.size();)
		{
			if (held(loaded[i].tile))
			{
				++i;
				continue;
			}
			point_at(loaded[i].tile, nullptr);
			loaded[i] = std::move(loaded.back());
			loaded.pop_back();
		}
		for (u32 t = 0; main && t < ls.main_tiles; ++t)
		{
			if (!held(t) || std::any_of(loaded.begin(), loaded.end(),
			                            [&](const LightState::PointTile& h) { return h.tile == t; }))
				continue;
			loaded.emplace_back();
			loaded.back().tile = t;
			xr_vector<BakeSample>& points = loaded.back().points;
			points.resize(ls.tile_rows[t]);
			if (!ls.point_file.Read(u64(ls.tile_row0[t]) * sizeof(BakeSample), points.data(),
			                        points.size() * sizeof(BakeSample)))
			{
				Cancel();
				loaded.pop_back();
				return;
			}
		}
		for (const LightState::PointTile& h : loaded)
			point_at(h.tile, h.points.data());
	}

	void Baker::IndexTiles(const LightState& ls, u32 first, u32 end, xr_vector<u32>& tile_first,
	                       xr_vector<u32>& tile_samples, xr_vector<Ivector2>& cells) const
	{
		tile_first.assign(1, 0);
		tile_samples.clear();
		cells.clear();
		if (first >= end)
			return;
		const u32 n = end - first;
		auto tile_x = [&](u32 s) { return iFloor(TilePoint(ls, s).x / BAKE_TILE); };
		auto tile_z = [&](u32 s) { return iFloor(TilePoint(ls, s).z / BAKE_TILE); };
		int x0 = INT_MAX, x1 = INT_MIN, z0 = INT_MAX;
		for (u32 s = first; s < end; ++s)
		{
			x0 = _min(x0, tile_x(s));
			x1 = _max(x1, tile_x(s));
			z0 = _min(z0, tile_z(s));
		}
		const u64 width = u64(x1 - x0) + 1;
		xr_vector<u64> keyed(n);
		for (u32 i = 0; i < n; ++i)
		{
			const u32 s = first + i;
			const u64 row = u64(tile_z(s) - z0);
			const u64 col = row & 1 ? u64(x1 - tile_x(s)) : u64(tile_x(s) - x0);
			keyed[i] = (row * width + col) << 32 | s;
		}
		std::sort(keyed.begin(), keyed.end());
		tile_samples.resize(n);
		for (u32 i = 0; i < n; ++i)
		{
			const u32 s = u32(keyed[i]);
			tile_samples[i] = s;
			if (i && keyed[i] >> 32 != keyed[i - 1] >> 32)
				tile_first.push_back(i);
			if (!i || keyed[i] >> 32 != keyed[i - 1] >> 32)
				cells.push_back({tile_x(s), tile_z(s)});
		}
		tile_first.push_back(n);
	}

	const Fvector& Baker::TilePoint(const LightState& ls, u32 s) const
	{
		u32 point;
		const Ring* ring = RingOf(ls, s, point);
		if (ring && point < ring->group.size())
			return ls.samples[s - point + ring->group[point]]->p;
		return ls.samples[s]->p;
	}

	void Baker::IndexPassTiles(LightState& ls)
	{
		const u32 count = ls.count;
		IndexTiles(ls, 0, count, ls.tile_first, ls.tile_samples, ls.tile_cell);
		ls.zone_tile_first.assign(1, 0);
		ls.zone_tile_samples.clear();
		ls.row_of.assign(count, 0);
		for (u32 r = 0; r < count; ++r)
			ls.row_of[ls.tile_samples[r]] = r;
		const u32 tiles = u32(ls.tile_first.size()) - 1;
		ls.main_tiles = tiles;
		ls.tile_of.assign(count, 0);
		ls.tile_row0.resize(tiles);
		ls.tile_rows.resize(tiles);
		for (u32 t = 0; t < tiles; ++t)
		{
			ls.tile_row0[t] = ls.tile_first[t];
			ls.tile_rows[t] = ls.tile_first[t + 1] - ls.tile_first[t];
			for (u32 r = ls.tile_first[t]; r < ls.tile_first[t + 1]; ++r)
				ls.tile_of[ls.tile_samples[r]] = t;
		}
		ls.src_written.assign(tiles, 0);
		ls.src_loaded.clear();
		ls.src_at.assign(tiles, nullptr);
		ls.end_written.assign(tiles, 0);
		ls.zone_written.clear();
		ls.linked = false;
		ls.dep_first.resize(tiles + 1);
		for (u32 t = 0; t <= tiles; ++t)
			ls.dep_first[t] = t;
		ls.deps.resize(tiles);
		for (u32 t = 0; t < tiles; ++t)
			ls.deps[t] = t;
		ls.link_at.clear();
		ls.site_light.clear();
		if (TreeMode())
			return;
		for (const ZoneSite& z : m_zone_sites)
			for (const u32 end : {z.a, z.b})
			{
				const u32 s = (z.mesh ? ls.collapsed_first : ls.texel_first) + end;
				if (s < count)
					ls.site_light.emplace(s, ZoneLight{});
			}
	}

	const Baker::Ring* Baker::RingOf(const LightState& ls, u32 s, u32& point) const
	{
		if (s >= ls.brick_samples && s < ls.texel_first)
		{
			point = s - ls.brick_samples;
			return m_vertex_ring.valid.size() == m_vertex_bake.size() ? &m_vertex_ring : nullptr;
		}
		if (s >= ls.collapsed_first && s < ls.tree_first)
		{
			point = s - ls.collapsed_first;
			return m_collapsed_ring.valid.size() == m_collapsed_bake.size() ? &m_collapsed_ring : nullptr;
		}
		return nullptr;
	}

	u32 Baker::WeldSource(const LightState& ls, u32 s, bool sun) const
	{
		const Ring* ring;
		u32 s0;
		if (s >= ls.brick_samples && s < ls.texel_first)
		{
			ring = &m_vertex_ring;
			s0 = ls.brick_samples;
		}
		else if (s >= ls.collapsed_first && s < ls.tree_first)
		{
			ring = &m_collapsed_ring;
			s0 = ls.collapsed_first;
		}
		else
			return u32(-1);
		const xr_vector<BakeSample>& points = RingPoints(*ring);
		// DirectSun leaves the collapsed chart mesh points' G at 0.
		const u32 i = s - s0;
		if (ring->valid.size() != points.size() || (sun && ring->collapsed) || i >= points.size())
			return u32(-1);
		const u32 g = ring->group[i];
		if (g == i || points[g].hidden)
			return u32(-1);
		return s0 + g;
	}

	void Baker::DirectSun(LightState& ls, bool zones)
	{
		const u32 brick_samples = ls.brick_samples;
		const u32 texel_first = ls.texel_first;
		const size_t K = SUN_HOURS;
		auto& samples = ls.samples;
		auto& thread_stats = ls.thread_stats;
		const xr_vector<u32>& tile_first = zones ? ls.zone_tile_first : ls.tile_first;
		const xr_vector<u32>& tile_samples = zones ? ls.zone_tile_samples : ls.tile_samples;
		TileFile& file = zones ? ls.zone_src_rows : ls.src_rows;
		const u32 base = zones ? ls.main_tiles : 0;

		const bool reach = ls.coarse && m_inputs.reach < m_ray_range;
		auto sun_visible = [&](const Fvector& p, const Fvector& dir, ThreadStats& ts)
		{
			if (!reach)
				return SunVisible(p, dir, ts);
			u32 cell, face;
			float t;
			return SunVisible(p, dir, ts, nullptr, nullptr, m_inputs.reach) &&
			       !CoarseHit(ls, p, dir, m_inputs.reach, m_ray_range, cell, face, t);
		};
		// Direct sun of every sample per stored hour, from SUN_STEPS directions over the hour around it, as the engine's
		// shadow maps draw it (leaves block); the light passes take it at their hits.
		xr_vector<SourceRow> rows;
		for (u32 tile = 0; tile + 1 < tile_first.size() && !Cancelled(); ++tile)
		{
			const u32 first = tile_first[tile], n = tile_first[tile + 1] - first;
			const u32* list = &tile_samples[first];
			HoldPoints(ls, base + tile, 0);
			rows.assign(n, SourceRow{});
			if (m_inputs.sun_known)
				ParallelFor(n, [&](u32 j, u32 thread)
				{
					const u32 s = list[j];
					ThreadStats& ts = thread_stats[thread];
					ts.no_trees = BareRecord(ls, s);
					const BakeSample& bs = *samples[s];
					// Only hits read G: the indoor vertex, collapsed chart mesh and tree bake points need none.
					if (bs.hidden || (s >= ls.collapsed_first && s < ls.count) ||
						(s >= brick_samples && s < texel_first &&
					 !m_result.data.vertices[m_vertex_of[s - brick_samples].range].outdoor))
						return;
					// A ring point's steps leave from its valid origins in turn; its weld copies take its light.
					u32 ring_point = 0;
					const Ring* ring = RingOf(ls, s, ring_point);
					if (ring && ring->group[ring_point] != ring_point)
						return;
					Fvector op[FIT_ORIGINS], on[FIT_ORIGINS];
					u32 origins = 0;
					if (ring && ring->valid[ring_point])
					{
						RingOrigin ro[FIT_ORIGINS];
						const u32 count = RingOrigins(*ring, ring_point, ro, &ts);
						for (u32 k = 0; k < count; ++k)
							if ((ring->valid[ring_point] >> k) & 1)
							{
								op[origins] = ro[k].p;
								on[origins++] = ro[k].n;
							}
					}
					if (!origins)
					{
						op[0] = bs.p;
						on[0] = bs.n;
						origins = 1;
					}
					const u64 rays_before = ts.rays;
					for (size_t k = 0; k < K; ++k)
					{
						float sum = 0.f;
						for (u32 i = 0; i < SUN_STEPS; ++i)
						{
							const u32 o = u32((k * SUN_STEPS + i) % origins);
							const Fvector dir = SunAt(float(k) + (float(i) + .5f) / float(SUN_STEPS) - .5f);
							const float cosine = on[o].dotproduct(dir);
							if (dir.y > 0.f && cosine > 0.f && sun_visible(op[o], dir, ts))
								sum += cosine;
						}
						rows[j].g[k] = ToHalf(sum / float(SUN_STEPS));
					}
					ts.sun_rays += ts.rays - rays_before;
				});
			if (!zones)
				ParallelFor(n, [&](u32 j, u32)
				{
					const u32 g = WeldSource(ls, list[j], true);
					if (g == u32(-1))
						return;
					R_ASSERT(ls.row_of[g] >= first && ls.row_of[g] - first < n);
					for (size_t k = 0; k < K; ++k)
						rows[j].g[k] = rows[ls.row_of[g] - first].g[k];
				});
			if (!file.Write(u64(first) * sizeof(SourceRow), rows.data(), size_t(n) * sizeof(SourceRow)))
			{
				Cancel();
				return;
			}
			ls.src_written[base + tile] = 1;
		}
	}

	void Baker::AimWindows(LightState& ls)
	{
		const u32 count = ls.count;
		const u32 threads = Threads();
		const u32 rays = ls.rays;
		const u32 main_rays = ls.main_rays;
		auto& samples = ls.samples;
		auto& window_first = ls.window_first;
		auto& windows = ls.windows;

		// Windows (exterior portals) each sample aims at with grid and quadtree rays every pass. Directions through them
		// belong to those rays alone; the pilot and main rays cover the rest of the hemisphere.
		const u32 grid_budget = u32(m_inputs.portal_grid * float(rays) + .5f);
		ls.grid_budget = grid_budget;
		u32 round_budget = u32(m_inputs.portal_rays * float(rays) + .5f);
		if (grid_budget + round_budget > main_rays)
			round_budget = main_rays > grid_budget ? main_rays - grid_budget : 0;
		ls.round_budget = round_budget;
		const bool aim = (grid_budget || round_budget) && !m_portals.empty();
		ls.aim = aim;
		ls.window_first.assign(aim ? count + 1 : 0, 0);
		ls.window_scratch.resize(aim ? threads : 0);
		if (aim)
		{
			SetStage("windows");
			BuildWindows();
			// Outdoor bake points (texels, collapsed chart mesh vertices, outdoor vertices) and tree bake points sample the
			// hemisphere without windows.
			auto outdoor = [&](u32 s)
			{
				return s >= ls.texel_first ||
					(s >= ls.brick_samples && m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].outdoor);
			};
			ParallelFor(count, [&](u32 s, u32)
			{
				SampleWindow found[PORTAL_MAX];
				window_first[s + 1] =
					outdoor(s) || samples[s]->hidden ? 0 : FindWindows(samples[s]->p, samples[s]->n, found);
			});
			for (u32 s = 0; s < count; ++s)
				window_first[s + 1] += window_first[s];
			windows.resize(window_first[count]);
			ParallelFor(count, [&](u32 s, u32)
			{
				if (window_first[s + 1] > window_first[s])
					FindWindows(samples[s]->p, samples[s]->n, windows.data() + window_first[s]);
			});
			SetStage("light");
		}
	}

	void Baker::LightPasses(LightState& ls, CTimerBase& timer)
	{
		xr_vector<Brick>& bricks = m_result.data.bricks;
		const u32 count = ls.count;
		const size_t K = SUN_HOURS;
		const float c = m_inputs.spacing;
		const u32 passes = ls.passes;
		const u32 pilot_rays = ls.pilot_rays;
		const u32 main_rays = ls.main_rays;
		const u32 grid_budget = ls.grid_budget;
		const u32 round_budget = ls.round_budget;
		const bool aim = ls.aim;
		auto& brick_index = ls.brick_index;
		auto& point_first = ls.point_first;
		auto& samples = ls.samples;
		auto& texel_sample = ls.texel_sample;
		auto& vertex_sample = ls.vertex_sample;
		const float* const h2f = HalfTable();
		auto& pilot_dirs = ls.pilot_dirs;
		auto& thread_stats = ls.thread_stats;
		auto& sun_dir = ls.sun_dir;
		auto& window_first = ls.window_first;
		auto& windows = ls.windows;
		auto& window_scratch = ls.window_scratch;

		const Data* frozen = m_inputs.frozen;
		// Being baked now: its stored light is not read.
		auto baked_now = [&](const Fvector& p) { return !AllFrozen() && InBoxes(p); };

		// Calls fn(brick, local point, lattice point, weight) for each lattice corner around q with a weight whose brick
		// index finds; brick is the index's value.
		auto for_corners = [&](const Fvector& q, const std::unordered_map<u64, u32>& index, auto&& fn)
		{
			Fvector gq;
			gq.set(q.x / c, q.y / c, q.z / c);
			const Ivector3 base = {iFloor(gq.x), iFloor(gq.y), iFloor(gq.z)};
			const Fvector f = {gq.x - float(base.x), gq.y - float(base.y), gq.z - float(base.z)};
			// The corners lie in up to 2 bricks per axis; each is looked up once. Per brick: its index, NO_BRICK when it
			// is not stored.
			const u32 NOT_LOOKED_UP = u32(-2), NO_BRICK = u32(-1);
			const int bx0 = FloorDiv(base.x, BRICK_DIM), by0 = FloorDiv(base.y, BRICK_DIM), bz0 = FloorDiv(base.z, BRICK_DIM);
			u32 brick_of[8];
			for (u32& b : brick_of)
				b = NOT_LOOKED_UP;
			for (u32 corner = 0; corner < 8; ++corner)
			{
				const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
				const float w = (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
				if (w <= 0.f)
					continue;
				const int lx = base.x + ox, ly = base.y + oy, lz = base.z + oz;
				const int bx = FloorDiv(lx, BRICK_DIM), by = FloorDiv(ly, BRICK_DIM), bz = FloorDiv(lz, BRICK_DIM);
				u32& brick = brick_of[u32(bx - bx0) | u32(by - by0) << 1 | u32(bz - bz0) << 2];
				if (brick == NOT_LOOKED_UP)
				{
					auto it = index.find(brick_key(bx, by, bz));
					brick = it == index.end() ? NO_BRICK : it->second;
				}
				if (brick == NO_BRICK)
					continue;
				fn(brick, LocalPoint(lx, ly, lz, bx, by, bz), Ivector3{lx, ly, lz}, w);
			}
		};

		// Calls fn(sample, weight) for each lattice corner around q that has a sample on q's plane, picked as the shader
		// picks it; returns the summed weight.
		auto for_matches = [&](const Fvector& q, const Fvector& nq, auto&& fn)
		{
			float W = 0.f;
			for_corners(q, brick_index, [&](u32 brick, u32 local, const Ivector3& l, float w)
			{
				const u32 first = point_first[size_t(brick) * BRICK_POINTS + local];
				const u32 n = bricks[brick].counts[local];
				Fvector rel;
				rel.set(q.x - float(l.x) * c, q.y - float(l.y) * c, q.z - float(l.z) * c);
				int best = -1;
				float best_dot = LOOKUP_COS;
				for (u32 s = first; s < first + n; ++s)
				{
					const BakeSample& bs = *samples[s];
					const float d = bs.pn.dotproduct(nq);
					if (d < best_dot)
						continue;
					const float dist = bs.pn.dotproduct(q) - bs.pd;
					if (dist < bs.below - LOOKUP_TOLERANCE || dist > bs.above + LOOKUP_TOLERANCE)
						continue;
					if (!InRegion(bs.region, bs.axis, rel, c, LOOKUP_TOLERANCE))
						continue;
					best = int(s);
					best_dot = d;
				}
				if (best < 0)
					return;
				W += w;
				fn(u32(best), w);
			});
			return W;
		};

		// The same over the loaded level.sgi's bricks outside the baked range; fn(FrozenLight, weight).
		auto for_frozen_matches = [&](const Fvector& q, const Fvector& nq, auto&& fn)
		{
			float W = 0.f;
			for_corners(q, ls.frozen_brick_index, [&](u32 slot, u32 local, const Ivector3& l, float w)
			{
				const Brick& brick = frozen->bricks[ls.frozen_bricks[slot]];
				const u32 first = ls.frozen_point_first[size_t(slot) * BRICK_POINTS + local];
				Fvector rel;
				rel.set(q.x - float(l.x) * c, q.y - float(l.y) * c, q.z - float(l.z) * c);
				const Sample* best = nullptr;
				Fvector best_n;
				float best_dot = LOOKUP_COS;
				for (u32 s = first; s < first + brick.counts[local]; ++s)
				{
					const Sample& sample = brick.samples[s];
					const Fvector sn = UnpackNormal(sample.normal);
					const float d = sn.dotproduct(nq);
					if (d < best_dot)
						continue;
					const float dist = sn.dotproduct(rel) - PlaneOffset(sample.plane, c);
					const float below = -float((sample.plane >> 16) & 0xFF) * .001f;
					const float above = float(sample.plane >> 24) * .001f;
					if (dist < below - LOOKUP_TOLERANCE || dist > above + LOOKUP_TOLERANCE)
						continue;
					if (!InRegion(sample.region, SampleAxis(sample.normal), rel, c, LOOKUP_TOLERANCE))
						continue;
					best = &sample;
					best_n = sn;
					best_dot = d;
				}
				if (!best)
					return;
				float sky[4];
				UnpackSky(best->light, sky);
				FrozenLight fl;
				frozen_light(frozen->Scene().encoding, sgi_internal::sh_visibility(sky, best_n), best->sun, best->info,
				             UnpackColour(frozen->Scene().encoding, best->colour, false),
				             UnpackColour(frozen->Scene().encoding, best->colour, true), fl);
				W += w;
				fn(fl, w);
			});
			return W;
		};

		// The loaded colour grid at p for normal n, from p's cell: the chroma of the sky light of a point of sky visibility
		// V (the cell's bounced sky light up to its sky visibility, the rest straight from the sky, white) and of its bounced
		// sun light; white where it has none.
		auto frozen_chroma = [&](const Fvector& p, const Fvector& n, float V, Fvector& sky, Fvector& sun)
		{
			sky.set(1.f, 1.f, 1.f);
			sun.set(1.f, 1.f, 1.f);
			const ColourGrid& grid = frozen->colour;
			if (grid.cell <= 0.f)
				return;
			const Ivector3 cell = {iFloor(p.x / grid.cell), iFloor(p.y / grid.cell), iFloor(p.z / grid.cell)};
			const int D = int(COLOUR_BLOCK_DIM);
			const Ivector3 block = {FloorDiv(cell.x, D), FloorDiv(cell.y, D), FloorDiv(cell.z, D)};
			const auto it = ls.frozen_colour_index.find(brick_key(block.x, block.y, block.z));
			if (it == ls.frozen_colour_index.end())
				return;
			const ColourBlock& b = grid.blocks[it->second];
			const u32 axis = ColourAxis(n);
			const u32 bit = u32(cell.x - block.x * D) + u32(cell.y - block.y * D) * 4 + u32(cell.z - block.z * D) * 16;
			if (!(b.mask[axis] >> bit & 1))
				return;
			u32 entry = ls.frozen_colour_first[it->second] + BitCount(b.mask[axis] & ((u64(1) << bit) - 1));
			for (u32 a = 0; a < axis; ++a)
				entry += BitCount(b.mask[a]);
			const ColourEntry& e = grid.entries[entry];
			const float bounced = HalfToFloat(u16(e.means));
			const float share = V > bounced ? bounced / V : 1.f;
			const Fvector lin = LinearChroma(UnpackColour(frozen->Scene().encoding, e.colour, false));
			sky = DisplayChroma(Fvector().set(1.f + (lin.x - 1.f) * share, 1.f + (lin.y - 1.f) * share,
			                                  1.f + (lin.z - 1.f) * share));
			sun = UnpackColour(frozen->Scene().encoding, e.colour, true);
		};

		// Calls fn(texel, weight) for each texel of lightmap source the GPU's bilinear filter reads at point q of triangle
		// tri; fn returns whether the texel has light. Returns the summed weight of those that have.
		auto for_texel_corners = [&](u32 tri, int source, const Fvector& q, auto&& fn)
		{
			const u32 i0 = m_index[tri * 3], i1 = m_index[tri * 3 + 1], i2 = m_index[tri * 3 + 2];
			float b[3];
			if (!Barycentric(tri, q, b))
				return 0.f;
			const Lightmap& lm = m_lightmaps[source];
			const float fx = (m_hemi_uv[i0].x * b[0] + m_hemi_uv[i1].x * b[1] + m_hemi_uv[i2].x * b[2]) * float(lm.width) - .5f;
			const float fy = (m_hemi_uv[i0].y * b[0] + m_hemi_uv[i1].y * b[1] + m_hemi_uv[i2].y * b[2]) * float(lm.height) - .5f;
			const int ix = iFloor(fx), iy = iFloor(fy);
			const float wx = fx - float(ix), wy = fy - float(iy);
			float W = 0.f;
			for (int j = 0; j < 2; ++j)
				for (int i = 0; i < 2; ++i)
				{
					const int x = ix + i, y = iy + j;
					const float w = (i ? wx : 1.f - wx) * (j ? wy : 1.f - wy);
					if (w <= 0.f || x < 0 || y < 0 || x >= int(lm.width) || y >= int(lm.height))
						continue;
					if (fn(u32(y) * lm.width + u32(x), w))
						W += w;
				}
			return W;
		};

		// Calls fn(sample, weight) for each baked outdoor texel the GPU's bilinear filter reads at point q of triangle tri
		// (none for u32(-1)); returns the summed weight.
		auto for_texels = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1))
				return 0.f;
			const int source = m_vanilla_source[tri];
			if (source < 0 || texel_sample[source].empty())
				return 0.f;
			const xr_vector<u32>& map = texel_sample[source];
			return for_texel_corners(tri, source, q, [&](u32 texel, float w)
			{
				const u32 sample = map[texel];
				if (sample == u32(-1))
					return false;
				fn(sample, w);
				return true;
			});
		};

		// The same over the loaded level.sgi's texels whose bake point lies outside the baked range; fn(FrozenLight,
		// weight).
		auto for_frozen_texels = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1))
				return 0.f;
			const int source = m_vanilla_source[tri];
			if (source < 0 || !ls.frozen_texels[source])
				return 0.f;
			const TexelMap& map = *ls.frozen_texels[source];
			return for_texel_corners(tri, source, q, [&](u32 texel, float w)
			{
				const auto it = std::lower_bound(map.texels.begin(), map.texels.end(), texel,
				                                 [](const TexelLight& l, u32 t) { return l.texel < t; });
				if (it == map.texels.end() || it->texel != texel || !((it->info >> 16) & 0xFF))
					return false;
				const Fvector p = UnpackPoint(map.bounds, it->point);
				if (baked_now(p))
					return false;
				const float sky = HalfToFloat(u16(it->info));
				Fvector sky_chroma, sun_chroma;
				frozen_chroma(p, UnpackNormal8(it->normal), sky, sky_chroma, sun_chroma);
				FrozenLight fl;
				frozen_light(frozen->Scene().encoding, sky, it->sun, it->info, sky_chroma, sun_chroma, fl);
				fn(fl, w);
				return true;
			});
		};

		// Calls fn(sample, weight) for each lit vertex of the collapsed chart mesh triangle that covers point q of source
		// triangle tri, with q's barycentric weight, as the GPU interpolates the mesh's hemi; returns the summed weight.
		auto for_mesh = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1) || !m_collapsed[tri])
				return 0.f;
			const auto it = ls.collapsed_tris.find(tri);
			if (it == ls.collapsed_tris.end())
				return 0.f;
			const float EDGE = 1e-3f;
			for (u64 ref : it->second)
			{
				const u32 m = u32(ref >> 32), k = u32(ref);
				const CollapsedMesh& mesh = m_result.data.collapsed[m];
				const u16* v = &mesh.indices[size_t(k) * 3];
				const Fvector& p0 = mesh.positions[v[0]];
				Fvector e1, e2, r;
				e1.sub(mesh.positions[v[1]], p0);
				e2.sub(mesh.positions[v[2]], p0);
				r.sub(q, p0);
				const float d11 = e1.dotproduct(e1), d12 = e1.dotproduct(e2), d22 = e2.dotproduct(e2);
				const float det = d11 * d22 - d12 * d12;
				if (_abs(det) < 1e-12f)
					continue;
				const float b1 = (d22 * r.dotproduct(e1) - d12 * r.dotproduct(e2)) / det;
				const float b2 = (d11 * r.dotproduct(e2) - d12 * r.dotproduct(e1)) / det;
				if (b1 < -EDGE || b2 < -EDGE || b1 + b2 > 1.f + EDGE)
					continue;
				const float b[3] = {1.f - b1 - b2, b1, b2};
				float W = 0.f;
				for (u32 c = 0; c < 3; ++c)
				{
					const u32 s = ls.collapsed_sample[m][v[c]];
					if (s == u32(-1) || samples[s]->hidden || b[c] <= 0.f)
						continue;
					fn(s, b[c]);
					W += b[c];
				}
				return W;
			}
			return 0.f;
		};

		// Calls fn(sample, weight) for each lit vertex of outdoor vertex-lit triangle tri (none for u32(-1)) with point q's
		// barycentric weight, as the GPU interpolates the vertex hemi; returns the summed weight.
		auto for_vertices = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1) || vertex_sample.empty() || m_vanilla_source[tri] != VANILLA_VERTEX)
				return 0.f;
			float b[3];
			if (!Barycentric(tri, q, b))
				return 0.f;
			float W = 0.f;
			for (u32 k = 0; k < 3; ++k)
			{
				if (b[k] <= 0.f)
					continue;
				auto it = vertex_sample.find(m_index[tri * 3 + k]);
				if (it == vertex_sample.end())
					continue;
				W += b[k];
				fn(it->second, b[k]);
			}
			return W;
		};

		// The same over the loaded level.sgi's lit outdoor vertices outside the baked range; fn(FrozenLight, weight).
		auto for_frozen_vertices = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1) || m_vanilla_source[tri] != VANILLA_VERTEX)
				return 0.f;
			const auto gr = std::upper_bound(m_geom_ranges.begin(), m_geom_ranges.end(), tri,
			                                 [](u32 t, const GeomRange& r) { return t < r.tri; }) - 1;
			const u32 r = ls.frozen_range[size_t(gr - m_geom_ranges.begin())];
			if (r == u32(-1))
				return 0.f;
			const VertexRange& range = frozen->vertices[r];
			float b[3];
			if (!Barycentric(tri, q, b))
				return 0.f;
			float W = 0.f;
			for (u32 k = 0; k < 3; ++k)
			{
				const u32 v = m_index[tri * 3 + k];
				const u32 i = v - gr->vert;
				if (b[k] <= 0.f || i >= range.lights.size() || baked_now(m_verts[v]))
					continue;
				const VertexLight& l = range.lights[i];
				if (!(l.info & 0xFF))
					continue;
				FrozenLight fl;
				frozen_light(frozen->Scene().encoding, l.sky, l.sun, l.info, UnpackColour(frozen->Scene().encoding, l.colour, false),
				             UnpackColour(frozen->Scene().encoding, l.colour, true), fl);
				W += b[k];
				fn(fl, b[k]);
			}
			return W;
		};

		// The same over the loaded collapsed chart meshes: the stored mesh triangle that covers point q of collapsed
		// chart triangle tri, its lit vertices outside the baked range with q's barycentric weight; fn(FrozenLight,
		// weight).
		auto for_frozen_mesh = [&](u32 tri, const Fvector& q, auto&& fn)
		{
			if (tri == u32(-1) || !m_collapsed[tri] || ls.frozen_mesh_cells.empty())
				return 0.f;
			const float C = FROZEN_MESH_CELL;
			const auto it = ls.frozen_mesh_cells.find(brick_key(iFloor(q.x / C), iFloor(q.y / C), iFloor(q.z / C)));
			if (it == ls.frozen_mesh_cells.end())
				return 0.f;
			const float EDGE = 1e-3f;
			const Encoding& enc = frozen->Scene().encoding;
			for (u32 i = 0; i < it->second.second; ++i)
			{
				const u64 ref = ls.frozen_mesh_refs[it->second.first + i];
				const CollapsedMesh& mesh = frozen->collapsed[u32(ref >> 32)];
				const u16* v = &mesh.indices[size_t(u32(ref)) * 3];
				const Fvector& p0 = mesh.positions[v[0]];
				Fvector e1, e2, r, n;
				e1.sub(mesh.positions[v[1]], p0);
				e2.sub(mesh.positions[v[2]], p0);
				r.sub(q, p0);
				n.crossproduct(e1, e2);
				const float len = n.magnitude();
				if (len < 1e-8f || _abs(r.dotproduct(n)) > FROZEN_MESH_PLANE * len)
					continue;
				const float d11 = e1.dotproduct(e1), d12 = e1.dotproduct(e2), d22 = e2.dotproduct(e2);
				const float det = d11 * d22 - d12 * d12;
				if (_abs(det) < 1e-12f)
					continue;
				const float b1 = (d22 * r.dotproduct(e1) - d12 * r.dotproduct(e2)) / det;
				const float b2 = (d11 * r.dotproduct(e2) - d12 * r.dotproduct(e1)) / det;
				if (b1 < -EDGE || b2 < -EDGE || b1 + b2 > 1.f + EDGE)
					continue;
				const float b[3] = {1.f - b1 - b2, b1, b2};
				float W = 0.f;
				for (u32 c = 0; c < 3; ++c)
				{
					const VertexLight& l = mesh.lights[v[c]];
					if (b[c] <= 0.f || !(l.info & 0xFF) || baked_now(mesh.positions[v[c]]))
						continue;
					FrozenLight fl;
					frozen_light(enc, l.sky, l.sun, l.info, UnpackColour(enc, l.colour, false),
					             UnpackColour(enc, l.colour, true), fl);
					fn(fl, b[c]);
					W += b[c];
				}
				return W;
			}
			return 0.f;
		};

		// Irradiance, sun per stored hour and their RGB (ce, ct: CE, CT) at a hit on triangle tri, from what the game
		// draws there first: on an indoor triangle the baked samples interpolated as the shader does, on an outdoor one its
		// baked texels or vertices as the GPU reads them (a collapsed chart's texels, not its mesh); the others next;
		// where this bake has none, the loaded level.sgi's in the same order, with hit_tri's SunShare as the direct sun
		// (source: HIT_*); false when none has any.
		enum
		{
			HIT_SAMPLES,
			HIT_MESH,
			HIT_TEXELS,
			HIT_VERTICES,
			HIT_FROZEN,
		};
		// read: the sample of this bake the lookup weighted most, u32(-1) for none.
		auto lookup = [&](u32 tri, u32 hit_tri, const Fvector& q, const Fvector& nq, u32 pass, ThreadStats& ts, float& e,
		                  float t[SUN_HOURS], float g[SUN_HOURS], Fvector& ce, Fvector& ct, int& source, u32& read)
		{
			read = u32(-1);
			float read_w = 0.f;
			e = 0.f;
			for (size_t k = 0; k < K; ++k)
				t[k] = g[k] = 0.f;
			ce.set(0.f, 0.f, 0.f);
			ct.set(0.f, 0.f, 0.f);
			auto add = [&](u32 best, float w)
			{
				if (w > read_w)
				{
					read_w = w;
					read = best;
				}
				const SourceRow* src = ls.Source(best);
				if (!src)
				{
					ts.source_misses++;
					return;
				}
				for (size_t k = 0; k < K; ++k)
					g[k] += w * h2f[src->g[k]];
				if (!pass)
					return;
				e += w * h2f[src->e];
				const u16* st = src->t;
				for (size_t k = 0; k < K; ++k)
					t[k] += w * h2f[st[k]];
				const u16* sc = src->c;
				ce.x += w * h2f[sc[0]];
				ce.y += w * h2f[sc[1]];
				ce.z += w * h2f[sc[2]];
				ct.x += w * h2f[sc[3]];
				ct.y += w * h2f[sc[4]];
				ct.z += w * h2f[sc[5]];
			};
			// each(fn)'s points with their weights scaled to sum to rest (as they are for rest 1); returns their weight.
			auto add_rest = [&](float rest, auto&& each)
			{
				if (rest >= 1.f)
					return each(add);
				const float sum = each([](u32, float) {});
				if (sum <= 0.f)
					return 0.f;
				each([&](u32 s, float w) { add(s, w * rest / sum); });
				return rest;
			};
			const bool samples_first = tri == u32(-1) || m_indoor[tri];
			float W = 0.f;
			source = HIT_SAMPLES;
			if (samples_first)
				W = for_matches(q, nq, add);
			// On a triangle under a lattice zone: the zone samples matching q, the mesh, texels or vertices for the rest
			// of the weight, as the runtime blends them.
			const float zone = !samples_first && ls.zoned[tri] ? for_matches(q, nq, add) : 0.f;
			const float rest = samples_first ? 1.f : 1.f - zone;
			if (W <= 0.f && rest > 1e-4f)
			{
				float R = 0.f;
				source = HIT_MESH;
				R = add_rest(rest, [&](auto&& fn) { return for_mesh(tri, q, fn); });
				if (R <= 0.f)
				{
					source = HIT_TEXELS;
					R = add_rest(rest, [&](auto&& fn) { return for_texels(tri, q, fn); });
				}
				if (R <= 0.f)
				{
					source = HIT_VERTICES;
					R = add_rest(rest, [&](auto&& fn) { return for_vertices(tri, q, fn); });
				}
				if (zone > R)
					source = HIT_SAMPLES;
				W = zone + R;
			}
			else if (zone > 0.f)
			{
				source = HIT_SAMPLES;
				W = zone;
			}
			if (zone > 0.f)
				ts.hits_zone++;
			if (W <= 0.f && !samples_first)
			{
				source = HIT_SAMPLES;
				W = for_matches(q, nq, add);
			}
			if (W <= 0.f && frozen)
			{
				auto add_frozen = [&](const FrozenLight& l, float w)
				{
					if (!pass && !ls.frozen_first)
						return;
					e += w * l.e;
					for (size_t k = 0; k < K; ++k)
						t[k] += w * l.t[k];
					ce.mad(l.ce, w);
					ct.mad(l.ct, w);
				};
				source = HIT_FROZEN;
				if (samples_first)
					W = for_frozen_matches(q, nq, add_frozen);
				if (W <= 0.f)
					W = for_frozen_mesh(tri, q, add_frozen);
				if (W <= 0.f)
					W = for_frozen_texels(tri, q, add_frozen);
				if (W <= 0.f)
					W = for_frozen_vertices(tri, q, add_frozen);
				if (W <= 0.f && !samples_first)
					W = for_frozen_matches(q, nq, add_frozen);
			}
			if (W <= 0.f)
				return false;
			e /= W;
			for (size_t k = 0; k < K; ++k)
			{
				t[k] /= W;
				g[k] /= W;
			}
			ce.div(W);
			ct.div(W);
			if (source == HIT_FROZEN && m_inputs.sun_known)
				for (size_t k = 0; k < K; ++k)
				{
					const float cosine_q = nq.dotproduct(sun_dir[k]);
					g[k] = cosine_q > 0.f && sun_dir[k].y > 0.f ? cosine_q * SunShare(hit_tri, u32(k), ts) : 0.f;
				}
			return true;
		};
		// One ray's light from origin from: the radiance of the white sky and per hour of the sun along it, and their
		// RGB; lit false when it brings none. tree as Trace's.
		struct RayLight
		{
			bool lit = false, from_sky = false;
			float radiance = 0.f, rho = 0.f, sun_day = 0.f;
			float sun_radiance[SUN_HOURS] = {};
			Fvector radiance_rgb = {0.f, 0.f, 0.f}, sun_rgb = {0.f, 0.f, 0.f};
			Hit h;
			float hit_t = flt_max; // distance to the hit, flt_max when the ray escapes
			u32 trace_kind = TRACE_SKY, trace_read = u32(-1);
			Fvector trace_at = {0.f, 0.f, 0.f};
			u32 end = SHADE_RAY_BELOW;
		};
		// The grids whose factors scale the stored light a ray reads at its hit, by the hit's triangle: outdoor or
		// indoor (m_indoor); null: none.
		struct HitShade
		{
			ShadeIndex* outdoor = nullptr;
			ShadeIndex* indoor = nullptr;
		};
		auto trace_light = [&](ThreadStats& ts, u32 pass, const HitShade& shade, const Fvector& from,
		                       const Fvector& dir, RayLight& rl, bool* tree)
		{
			Hit& h = rl.h;
			const Fvector* fallback_chroma = nullptr; // a hit on a surface without samples: its albedo's chroma
			const bool reach = ls.coarse && m_inputs.reach < m_ray_range;
			const bool hit_near = Trace(from, dir, ts, h, reach ? m_inputs.reach : m_ray_range, tree);
			u32 coarse_cell = u32(-1), coarse_face = 0;
			if (!hit_near && reach)
			{
				ts.coarse_rays++;
				if (CoarseHit(ls, from, dir, m_inputs.reach, m_ray_range, coarse_cell, coarse_face, rl.hit_t))
					ts.coarse_hits++;
			}
			if (coarse_cell != u32(-1))
			{
				// A coarse cell's averaged light, as a hit reads its samples': the facing met, else another facing the
				// ray with light; none: no light.
				rl.end = SHADE_RAY_SURFACE;
				h.tri = u32(-1);
				u32 f = coarse_face, l = ls.coarse_light_of[size_t(coarse_cell) * 6 + f];
				for (u32 a = 0; a < 3 && l == u32(-1); ++a)
				{
					f = a * 2 + ((&dir.x)[a] > 0.f ? 1 : 0);
					l = ls.coarse_light_of[size_t(coarse_cell) * 6 + f];
				}
				if (l != u32(-1))
				{
					const float* L = &ls.coarse_light[size_t(l) * COARSE_LIGHT];
					const float rho = ls.coarse_rho[size_t(coarse_cell) * 6 + f];
					const Fvector& chroma = ls.coarse_chroma[size_t(coarse_cell) * 6 + f];
					rl.rho = rho;
					rl.radiance = rho / PI * L[0];
					float g_day = 0.f;
					for (size_t k = 0; k < K; ++k)
					{
						rl.sun_radiance[k] = rho / PI * (L[1 + K + k] + L[1 + k]);
						g_day += L[1 + K + k];
					}
					const float* rgb = L + 1 + 2 * K;
					rl.radiance_rgb.set(rgb[0], rgb[1], rgb[2]).mul(chroma).mul(rho / PI);
					rl.sun_rgb.set(rgb[3] + g_day, rgb[4] + g_day, rgb[5] + g_day).mul(chroma).mul(rho / PI);
				}
			}
			else if (!hit_near)
			{
				if (dir.y <= 0.f)
					return;
				rl.end = SHADE_RAY_SKY;
				rl.radiance = 1.f;
				rl.radiance_rgb.set(1.f, 1.f, 1.f);
				rl.from_sky = true;
			}
			else
			{
				rl.end = ts.trace_capped ? SHADE_RAY_CAP : m_tree_tri[h.tri] ? SHADE_RAY_TREE : SHADE_RAY_SURFACE;
				rl.hit_t = h.t;
				// The back of a triangle with a twin is the twin's front.
				if (m_twin[h.tri] != u32(-1) && m_normal[h.tri].dotproduct(dir) >= 0.f)
				{
					h.tri = m_twin[h.tri];
					ts.hits_back_twin++;
				}
				rl.rho = m_tri_albedo[h.tri];
				const float rho = rl.rho;
				const Fvector& chroma = m_tri_chroma[h.tri];
				Fvector nq = m_normal[h.tri];
				bool back = false;
				if (nq.dotproduct(dir) >= 0.f)
				{
					if (m_class[h.tri] != SHADER_AREF)
					{
						ts.hits_back_opaque++;
						rl.end = m_tree_tri[h.tri] ? SHADE_RAY_BACK_TREE : SHADE_RAY_BACK_OTHER;
						return;
					}
					nq.invert();
					back = true;
				}
				Fvector q;
				q.mad(from, dir, h.t);
				float eq, tq[SUN_HOURS], gq[SUN_HOURS];
				Fvector ceq, ctq;
				int source;
				rl.trace_at = q;
				// A texel or a vertex holds the light of its front side only.
				if (lookup(back ? u32(-1) : h.tri, h.tri, q, nq, pass, ts, eq, tq, gq, ceq, ctq, source, rl.trace_read))
				{
					float f_sky, f_sun[SUN_HOURS];
					ShadeIndex* grid = m_indoor[h.tri] ? shade.indoor : shade.outdoor;
					if (grid && grid->Change(q, nq, f_sky, f_sun))
					{
						eq *= f_sky;
						for (size_t k = 0; k < K; ++k)
							tq[k] *= f_sun[k];
					}
					rl.trace_kind = TRACE_SAMPLES + u32(source);
					if (source == HIT_MESH)
						ts.hits_mesh++;
					else if (source == HIT_TEXELS)
						ts.hits_texel++;
					else if (source == HIT_VERTICES)
						ts.hits_vertex++;
					else if (source == HIT_FROZEN)
						ts.hits_frozen++;
					else
						ts.hits_sampled++;
					rl.radiance = rho / PI * eq;
					float g_day = 0.f;
					for (size_t k = 0; k < K; ++k)
					{
						rl.sun_radiance[k] = rho / PI * (gq[k] + tq[k]);
						g_day += gq[k];
					}
					rl.radiance_rgb.mul(chroma, ceq).mul(rho / PI);
					rl.sun_rgb.set(ctq.x + g_day, ctq.y + g_day, ctq.z + g_day).mul(chroma).mul(rho / PI);
				}
				else
				{
					rl.trace_kind = TRACE_EXPOSURE;
					ts.hits_fallback++;
					rl.radiance = rho * Exposure(h.tri, ts);
					if (m_inputs.sun_known)
						for (size_t k = 0; k < K; ++k)
						{
							const float cosine_q = nq.dotproduct(sun_dir[k]);
							if (cosine_q > 0.f && sun_dir[k].y > 0.f)
								rl.sun_radiance[k] = rho / PI * cosine_q * SunShare(h.tri, u32(k), ts);
						}
					rl.radiance_rgb.mul(chroma, rl.radiance);
					fallback_chroma = &chroma;
				}
			}
			for (size_t k = 0; k < K; ++k)
				rl.sun_day += rl.sun_radiance[k];
			if (fallback_chroma)
				rl.sun_rgb.mul(*fallback_chroma, rl.sun_day);
			rl.lit = true;
		};
		if (m_inputs.kind == FILE_OPENINGS)
		{
			// The tree shade as the runtime gives it to the records at load (CSgi::SetShade).
			xr_vector<ShadeIndex> outdoor, indoor;
			outdoor.reserve(Threads());
			indoor.reserve(Threads());
			for (u32 t = 0; t < Threads(); ++t)
			{
				outdoor.emplace_back(frozen->shade);
				indoor.emplace_back(frozen->shade_indoor);
			}
			const bool indoor_bare = frozen->Scene().params.Find(PARAM_INDOOR_BARE) != nullptr;
			OpeningSides([&](u32 thread, const Fvector& from, const Fvector& dir, OpeningRay& ray)
			{
				HitShade shade;
				shade.outdoor = outdoor[thread].Valid() ? &outdoor[thread] : nullptr;
				shade.indoor = indoor_bare && indoor[thread].Valid() ? &indoor[thread] : nullptr;
				RayLight rl;
				trace_light(thread_stats[thread], 0, shade, from, dir, rl, nullptr);
				ray.used = rl.end != SHADE_RAY_BACK_TREE && rl.end != SHADE_RAY_BACK_OTHER;
				ray.sky = rl.radiance;
				for (size_t k = 0; k < K; ++k)
					ray.sun[k] = PI * rl.sun_radiance[k];
				ray.sky_rgb = rl.radiance_rgb;
				ray.sun_rgb.mul(rl.sun_rgb, PI);
			});
			return;
		}
		// One sample's gather: its rays read the hits' light of pass - 1 (the source) and write its state.
		auto gather = [&](u32 s, StateRow& row, u32 thread, u32 pass, u32 pilot_rays, u32 main_rays,
		                  const xr_vector<Fvector>& pilot_dirs)
		{
			ThreadStats& ts = thread_stats[thread];
			struct JobClock
			{
				ThreadStats& ts;
				const u64 clk, query, rays;
				explicit JobClock(ThreadStats& t) : ts(t), clk(CPU::GetCLK()), query(t.query_clk), rays(t.rays) {}
				~JobClock()
				{
					ts.light_clk += CPU::GetCLK() - clk;
					ts.light_query_clk += ts.query_clk - query;
					ts.light_queries += ts.rays - rays;
					ts.no_trees = false;
				}
			} job_clock(ts);
			ts.no_trees = BareRecord(ls, s);
			const BakeSample& bs = *samples[s];
			u32 ring_point = 0;
			const Ring* ring = RingOf(ls, s, ring_point);
			if (bs.hidden || (ring && ring->group[ring_point] != ring_point))
			{
				m_progress_done++;
				return;
			}
			xr_map<u64, LightState::TraceSource>* traced = nullptr;
			for (u32 i = 0; i < ls.trace.size(); ++i)
				if (ls.trace[i] == s)
					traced = &ls.trace_sources[i];
			// Pass 0 and the passes counted back from the last one keep their seeds whatever the bounce count, so bakes
			// that differ in it, or in another input, trace the same rays and differ by that input, not by noise.
			const u32 seed_pass = pass ? passes - pass : 0;
			const u32 seed_bake = m_inputs.seed ? hash_u32(m_inputs.seed) : 0;
			// Where the rays leave from: the bake point, or a ring point's valid origins in turn.
			struct Origin
			{
				Fvector p, n, t, b;
			};
			Origin org[FIT_ORIGINS];
			u32 origins = 0;
			if (ring && ring->valid[ring_point])
			{
				RingOrigin ro[FIT_ORIGINS];
				const u32 made = RingOrigins(*ring, ring_point, ro, &ts);
				for (u32 k = 0; k < made; ++k)
					if ((ring->valid[ring_point] >> k) & 1)
					{
						org[origins].p = ro[k].p;
						org[origins++].n = ro[k].n;
					}
			}
			if (!origins)
			{
				org[0].p = bs.p;
				org[0].n = bs.n;
				origins = 1;
			}
			for (u32 o = 0; o < origins; ++o)
				make_frame(org[o].n, hash_u32(s * 2654435761u + seed_pass * 668265263u + o * 0x9E3779B9u + seed_bake),
				           org[o].t, org[o].b);
			u32 ray_at = 0; // rays shot so far: the next one leaves from origin ray_at % origins
			float e = 0.f, direct = 0.f, v[4] = {0, 0, 0, 0}, sun[SUN_HOURS];
			for (float& x : sun)
				x = 0.f;
			Fvector rgb_e = {0.f, 0.f, 0.f}, rgb_t = {0.f, 0.f, 0.f};
			float e2 = 0.f, t2 = 0.f; // sums of the squared contributions to e and to the daily sum of sun
			const bool delta = ls.delta && s >= ls.shade_first;
			float de = 0.f, de2 = 0.f, dsun[SUN_HOURS];
			for (float& x : dsun)
				x = 0.f;
			float d2 = 0.f, dv[4] = {0, 0, 0, 0}; // of the sky's contributions: their squares, their part of v
			// The last pass's largest single-ray parts of E and of the daily sum of T. The stored sky part of E is the
			// mean over the gathers: a sky ray adds its share of it.
			const bool spikes = pass == passes - 1;
			const float gathers_now = float(row.sky_n + 1);
			struct RayPart
			{
				float ray;
				u32 tri, source;
				Fvector dir;
			};
			RayPart part_e = {}, part_t = {};
			u32 ray_source = SPIKE_PILOT;

			SampleWindow* sw = aim ? windows.data() + window_first[s] : nullptr;
			const u32 swn = aim ? window_first[s + 1] - window_first[s] : 0;
			u32 win_grid[PORTAL_MAX], win_rounds[PORTAL_MAX], win_reached[PORTAL_MAX];
			const u32 window_rays = swn ? PlanWindows(sw, swn, grid_budget, round_budget, win_grid, win_rounds) : 0;
			const u32 other_main = main_rays > window_rays ? main_rays - window_rays : 0;
			// Contributions are added already divided by the ray count of their estimate.
			const float n_other = float(pilot_rays + other_main);
			const float n_total = n_other + float(window_rays);
			if (window_rays)
			{
				ts.window_sample_passes++;
				for (u32 i = 0; i < swn; ++i)
					ts.window_entries += sw[i].alive ? 1 : 0;
			}

			bool oracle_hits = false; // the next ray_light scales its hit's stored light by ls.oracle
			auto ray_light = [&](const Fvector& from, const Fvector& dir, RayLight& rl, bool* tree)
			{
				HitShade shade;
				if (oracle_hits)
					shade.outdoor = shade.indoor = &ls.oracle[thread];
				trace_light(ts, pass, shade, from, dir, rl, tree);
			};
			// From origin from; weight: 1 / (probability density * ray count of the estimate). Returns the light found,
			// for the guide; hit_t: distance to the hit, flt_max when the ray escapes.
			auto shade_dir = [&](const Fvector& from, const Fvector& dir, float cosine, float weight, bool window_ray,
			                     float& hit_t)
			{
				float y[4];
				sh_eval(dir, y);
				if (window_ray)
					ts.window_rays++;
				else
					ts.other_rays++;
				RayLight rl;
				bool tree = false;
				const bool oracle = delta && !ls.oracle.empty();
				oracle_hits = oracle;
				ray_light(from, dir, rl, delta ? &tree : nullptr);
				oracle_hits = false;
				hit_t = rl.hit_t;
				if (delta && !ls.ray_ends.empty())
				{
					const u32 i = s - ls.shade_first;
					ls.ray_ends[size_t(i) * SHADE_RAY_ENDS + rl.end]++;
					if (rl.end == SHADE_RAY_BACK_TREE)
						ls.back_tri[i] = rl.h.tri;
				}
				if (tree || oracle)
				{
					// The same ray without the trees, as the scene bake traced it for the record.
					RayLight bare;
					ts.no_trees = true;
					ray_light(from, dir, bare, nullptr);
					ts.no_trees = false;
					ts.shade_retraced++;
					const float w = weight * cosine;
					de += w * (rl.radiance - bare.radiance);
					de2 += _sqr(w * (rl.radiance - bare.radiance));
					for (size_t k = 0; k < K; ++k)
						dsun[k] += w * (rl.sun_radiance[k] - bare.sun_radiance[k]);
				}
				if (!rl.lit)
					return 0.f;
				const bool from_sky = rl.from_sky;
				const Hit& h = rl.h;
				const float radiance = rl.radiance, rho = rl.rho, sun_day = rl.sun_day;
				const float* sun_radiance = rl.sun_radiance;
				if (from_sky)
				{
					if (window_ray)
						ts.window_sky++;
					else
						ts.other_sky++;
				}
				const float ce = weight * cosine * radiance, ct = weight * cosine * sun_day;
				e += ce;
				if (from_sky)
				{
					direct += ce;
					d2 += ce * ce;
					for (u32 k = 0; k < 4; ++k)
						dv[k] += weight * y[k] * radiance;
				}
				e2 += ce * ce;
				t2 += ct * ct;
				if (spikes)
				{
					const u32 source = window_ray ? u32(SPIKE_WINDOW) : ray_source;
					const float ray_e = from_sky ? ce / gathers_now : ce;
					const u32 tri = from_sky ? u32(-1) : h.tri;
					if (ray_e > part_e.ray)
						part_e = {ray_e, tri, source, dir};
					if (ct > part_t.ray)
						part_t = {ct, tri, source, dir};
				}
				for (u32 k = 0; k < 4; ++k)
					v[k] += weight * y[k] * radiance;
				for (size_t k = 0; k < K; ++k)
					sun[k] += weight * cosine * sun_radiance[k];
				rgb_e.mad(rl.radiance_rgb, weight * cosine);
				rgb_t.mad(rl.sun_rgb, weight * cosine);
				if (traced)
				{
					const float th = weight * cosine * sun_radiance[ls.trace_hour];
					if (ce > 0.f || th > 0.f)
					{
						LightState::TraceSource& src =
							(*traced)[trace_key(rl.trace_kind, from_sky || h.tri == u32(-1) ? u16(0) : m_shader[h.tri],
							                    rl.trace_at)];
						src.e += ce;
						src.t += th;
						src.at.add(rl.trace_at);
						src.rays++;
						if (ce / PI + th > src.largest)
						{
							src.largest = ce / PI + th;
							src.tri = from_sky ? u32(-1) : h.tri;
							src.hit_v = rho > 0.f ? radiance / rho : 0.f;
							src.hit_t = rho > 0.f ? PI * sun_radiance[ls.trace_hour] / rho : 0.f;
							src.read = rl.trace_read;
						}
					}
				}
				// The sun on the scale of the white sky's radiance: open ground under the sky gets pi, under the
				// sun its cosine, taken as the day's mean.
				return cosine * (radiance + PI * sun_day / float(K));
			};
			// d: direction in the next origin's frame (z along its normal). Directions through a window aimed at carry
			// nothing here: the window rays cover them.
			auto shade = [&](const Fvector& d, float weight)
			{
				const Origin& o = org[ray_at++ % origins];
				const Fvector dir = frame_dir(o.t, o.b, o.n, d);
				if (window_rays && FirstWindow(o.p, dir, sw, swn) >= 0)
					return 0.f;
				float hit_t;
				return shade_dir(o.p, dir, d.z, weight, false, hit_t);
			};
			auto cell_of = [](const Fvector& d)
			{
				const u32 iz = _min(u32(_max(d.z, 0.f) * float(GUIDE_Z)), GUIDE_Z - 1);
				float phi = atan2f(d.y, d.x);
				if (phi < 0.f)
					phi += PI_MUL_2;
				const u32 ip = _min(u32(phi / PI_MUL_2 * float(GUIDE_PHI)), GUIDE_PHI - 1);
				return iz * GUIDE_PHI + ip;
			};

			float guide[GUIDE_CELLS];
			for (float& cell : guide)
				cell = 0.f;
			for (const Fvector& d : pilot_dirs)
				guide[cell_of(d)] += shade(d, PI_MUL_2 / n_other);
			float total = 0.f;
			for (float cell : guide)
				total += cell;

			u32 rng = hash_u32(s * 747796405u + seed_pass * 2891336453u + 1u + seed_bake) | 1u;
			auto next = [&rng]()
			{
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				return float(rng >> 8) * (1.f / 16777216.f);
			};

			if (window_rays && origins == 1)
			{
				SampleWindows(org[0].p, org[0].n, sw, swn, win_grid, win_rounds,
				              hash_u32(s * 2246822519u + seed_pass * 3266489917u + 7u + seed_bake), window_scratch[thread],
				              win_reached, nullptr, [&](u32, const Fvector& dir, float weight)
				              {
					              float hit_t;
					              shade_dir(org[0].p, dir, dir.dotproduct(org[0].n), weight, true, hit_t);
					              return hit_t;
				              });
			}
			else if (window_rays)
			{
				// Each window's planned rays shared out over the origins as quadtree rounds from each (no grid); an
				// origin's rays estimate the window's light there, averaged over the origins that got any.
				u32 no_grid[PORTAL_MAX], rounds[PORTAL_MAX], users[PORTAL_MAX], reached[PORTAL_MAX];
				for (u32 i = 0; i < swn; ++i)
				{
					no_grid[i] = 0;
					users[i] = _min(win_grid[i] * win_grid[i] + win_rounds[i], origins);
					win_reached[i] = 0;
				}
				for (u32 o = 0; o < origins; ++o)
				{
					for (u32 i = 0; i < swn; ++i)
					{
						const u32 planned = win_grid[i] * win_grid[i] + win_rounds[i];
						rounds[i] = planned / origins + (o < planned % origins ? 1 : 0);
					}
					SampleWindows(org[o].p, org[o].n, sw, swn, no_grid, rounds,
					              hash_u32(s * 2246822519u + seed_pass * 3266489917u + 7u + o * 0x9E3779B9u + seed_bake),
					              window_scratch[thread], reached, nullptr, [&](u32 i, const Fvector& dir, float weight)
					              {
						              float hit_t;
						              shade_dir(org[o].p, dir, dir.dotproduct(org[o].n), weight / float(users[i]), true,
						                        hit_t);
						              return hit_t;
					              });
					for (u32 i = 0; i < swn; ++i)
						win_reached[i] += reached[i];
				}
			}

			ray_source = SPIKE_MAIN;
			const float guided = total > 0.f ? 1.f - GUIDE_UNIFORM : 0.f;
			for (u32 i = 0; i < other_main; ++i)
			{
				u32 cell;
				if (next() < guided)
				{
					float pick = next() * total;
					cell = GUIDE_CELLS - 1;
					for (u32 g = 0; g < GUIDE_CELLS; ++g)
					{
						pick -= guide[g];
						if (pick < 0.f)
						{
							cell = g;
							break;
						}
					}
				}
				else
					cell = u32(next() * float(GUIDE_CELLS)) % GUIDE_CELLS;
				const float z = (float(cell / GUIDE_PHI) + next()) / float(GUIDE_Z);
				const float phi = (float(cell % GUIDE_PHI) + next()) / float(GUIDE_PHI) * PI_MUL_2;
				const float r = _sqrt(_max(0.f, 1.f - z * z));
				Fvector d;
				d.set(r * _cos(phi), r * _sin(phi), z);
				const float share = guided > 0.f ? guide[cell_of(d)] / total : 0.f;
				const float density = ((1.f - guided) + guided * float(GUIDE_CELLS) * share) / PI_MUL_2;
				shade(d, 1.f / (density * n_other));
			}
			// A window no pass-0 ray reached is behind a wall: the later passes leave its directions to the other rays.
			if (pass == 0 && window_rays)
				for (u32 i = 0; i < swn; ++i)
					if (sw[i].alive && win_grid[i] * win_grid[i] + win_rounds[i] && !win_reached[i])
					{
						sw[i].alive = false;
						ts.windows_dropped++;
					}

			const u32 gathers = ++row.sky_n;
			row.sky_sum += direct;
			row.sky_var += _max(d2 - direct * direct / n_total, 0.f);
			const float sky = row.sky_sum / float(gathers);
			const float bounced = e - direct;
			for (u32 k = 0; k < 4; ++k)
			{
				row.sky_v[k] += dv[k];
				v[k] += row.sky_v[k] / float(gathers) - dv[k];
			}
			rgb_e.add(Fvector().set(sky - direct, sky - direct, sky - direct));
			row.e = bounced + sky;
			row.ed = sky;
			row.ce = rgb_e;
			row.ct = rgb_t;
			row.var_e = _max(e2 - d2 - bounced * bounced / n_total, 0.f) + row.sky_var / float(gathers * gathers);
			float sun_day = 0.f;
			for (size_t k = 0; k < K; ++k)
			{
				row.t[k] = sun[k];
				sun_day += sun[k];
			}
			row.var_t = _max(t2 - sun_day * sun_day / n_total, 0.f);
			if (delta)
			{
				const u32 i = s - ls.shade_first;
				ls.dE[i] = de;
				ls.wE[i] = row.e;
				for (size_t k = 0; k < K; ++k)
					ls.wT[size_t(i) * K + k] = row.t[k];
				if (i < ls.dE_var.size())
					ls.dE_var[i] = _max(de2 - de * de / n_total, 0.f);
				for (size_t k = 0; k < K; ++k)
					ls.dT[size_t(i) * K + k] = dsun[k];
			}
			if (spikes)
			{
				const SourceRow* own = ls.Source(s);
				R_ASSERT(own);
				float sun_all = sun_day;
				for (size_t k = 0; k < K; ++k)
					sun_all += h2f[own->g[k]];
				const float light[2] = {row.e / PI, sun_all / float(K)};
				const float ray[2] = {part_e.ray / PI, part_t.ray / float(K)};
				const RayPart* part[2] = {&part_e, &part_t};
				for (u32 i = 0; i < 2; ++i)
				{
					if (light[i] < SPIKE_FLOOR)
						continue;
					ts.spike_lit[i]++;
					const float share = ray[i] / light[i];
					for (u32 k = 0; k < 3; ++k)
						ts.spike_share[i][k] += share >= SPIKE_SHARES[k] ? 1 : 0;
					if (share >= SPIKE_SHARES[1])
					{
						LightState::Spike sp = {s, i == 1, ray[i], light[i], part[i]->tri, part[i]->source,
						                        part[i]->dir};
						for (size_t k = 0; k < K; ++k)
							sp.g[k] = h2f[own->g[k]];
						ls.spikes[thread].push_back(sp);
					}
				}
			}
			for (u32 k = 0; k < 4; ++k)
				row.v[k] = v[k];
			m_progress_done++;
		};
		// The lattice zones after the detection pass: ZONE_RAY_FACTOR times the rays, not smoothed.
		const u32 detect_pass = _min(ZONE_DETECT_PASS, passes - 1);
		const u32 zone_rays = ls.rays * ZONE_RAY_FACTOR, zone_pilot = _max(1u, zone_rays / 4);
		xr_vector<Fvector> zone_dirs;
		uniform_hemi_dirs(zone_pilot, zone_dirs);
		u32 zone_count = 0;
		xr_vector<StateRow> tile_rows;
		// Per tile in turn: its rows read from in (zeros while in_written says it has none), fn(sample, row, thread) on
		// each, and the rows written to out when given.
		// window: the tiles' first index in the source window's tiles, u32(-1) for none held.
		auto sweep = [&](const xr_vector<u32>& tile_first, const xr_vector<u32>& tile_samples, const TileFile& in,
		                 const xr_vector<u8>& in_written, TileFile* out, xr_vector<u8>* out_written, u32 window,
		                 auto&& fn)
		{
			for (u32 t = 0; t + 1 < tile_first.size() && !Cancelled(); ++t)
			{
				const u32 first = tile_first[t], n = tile_first[t + 1] - first;
				if (window != u32(-1))
				{
					LoadSourceWindow(ls, window + t);
					HoldPoints(ls, window + t, 0);
				}
				const u64 at = u64(first) * sizeof(StateRow);
				tile_rows.assign(n, StateRow{});
				if (in_written[t] && !in.Read(at, tile_rows.data(), size_t(n) * sizeof(StateRow)))
				{
					Cancel();
					return;
				}
				const u32* list = &tile_samples[first];
				ParallelFor(n, [&](u32 i, u32 thread) { fn(list[i], tile_rows[i], thread); });
				if (!out)
					continue;
				if (!out->Write(at, tile_rows.data(), size_t(n) * sizeof(StateRow)))
				{
					Cancel();
					return;
				}
				if (out_written)
					(*out_written)[t] = 1;
			}
		};
		auto gather_zones = [&](u32 pass)
		{
			const u32 ms_start = timer.GetElapsed_ms();
			sweep(ls.zone_tile_first, ls.zone_tile_samples, ls.rows_zone, ls.zone_written, &ls.rows_zone,
			      &ls.zone_written, ls.main_tiles, [&](u32 s, StateRow& row, u32 thread)
			{
				gather(s, row, thread, pass, zone_pilot, zone_rays - zone_pilot, zone_dirs);
			});
			m_stats.ms_light_zones += timer.GetElapsed_ms() - ms_start;
		};
		xr_vector<SourceRow> zone_src;
		auto refresh_zones = [&]
		{
			ls.DropSource();
			for (u32 t = 0; t + 1 < ls.zone_tile_first.size() && !Cancelled(); ++t)
			{
				if (!ls.zone_written[t])
					continue;
				const u32 first = ls.zone_tile_first[t], n = ls.zone_tile_first[t + 1] - first;
				tile_rows.resize(n);
				zone_src.assign(n, SourceRow{});
				const u32 w = ls.main_tiles + t;
				if (!ls.rows_zone.Read(u64(first) * sizeof(StateRow), tile_rows.data(), size_t(n) * sizeof(StateRow)) ||
				    (ls.src_written[w] && !ls.zone_src_rows.Read(u64(first) * sizeof(SourceRow), zone_src.data(),
				                                                 size_t(n) * sizeof(SourceRow))))
				{
					Cancel();
					return;
				}
				ParallelFor(n, [&](u32 i, u32) { RefreshSource(tile_rows[i], zone_src[i]); });
				if (!ls.zone_src_rows.Write(u64(first) * sizeof(SourceRow), zone_src.data(),
				                            size_t(n) * sizeof(SourceRow)))
				{
					Cancel();
					return;
				}
				ls.src_written[w] = 1;
			}
		};
		SetStage("light", u64(count) * passes);
		for (u32 pass = 0; pass < passes && !Cancelled(); ++pass)
		{
			for (auto& sources : ls.trace_sources)
				sources.clear();
			CoarseLight(ls);
			sweep(ls.tile_first, ls.tile_samples, ls.rows_end, ls.end_written, &ls.rows_raw, nullptr, 0,
			      [&](u32 s, StateRow& row, u32 thread)
			{
				gather(s, row, thread, pass, pilot_rays, main_rays, pilot_dirs);
			});
			gather_zones(pass);
			if (!Cancelled())
			{
				const u32 ms_smooth_start = timer.GetElapsed_ms();
				SmoothSweep(ls);
				m_stats.ms_light_smooth += timer.GetElapsed_ms() - ms_smooth_start;
			}
			refresh_zones();
			if (!Cancelled())
				TraceReport(ls, pass);
			if (pass != detect_pass || Cancelled() || TreeMode())
				continue;
			const u32 ms_start = timer.GetElapsed_ms();
			DetectZones(ls);
			SetStage("lattice zones", m_zone_bricks.size());
			PlaceZones();
			const u32 zone_first = AppendZoneSamples(ls);
			zone_count = u32(samples.size()) - zone_first;
			xr_vector<Ivector2> zone_cells;
			IndexTiles(ls, zone_first, zone_first + zone_count, ls.zone_tile_first, ls.zone_tile_samples, zone_cells);
			ls.row_of.resize(samples.size());
			ls.tile_of.resize(samples.size());
			const u32 zone_tiles = u32(ls.zone_tile_first.size()) - 1;
			for (u32 t = 0; t < zone_tiles; ++t)
			{
				ls.tile_cell.push_back(zone_cells[t]);
				ls.tile_row0.push_back(ls.zone_tile_first[t]);
				ls.tile_rows.push_back(ls.zone_tile_first[t + 1] - ls.zone_tile_first[t]);
				for (u32 r = ls.zone_tile_first[t]; r < ls.zone_tile_first[t + 1]; ++r)
				{
					ls.row_of[ls.zone_tile_samples[r]] = r;
					ls.tile_of[ls.zone_tile_samples[r]] = ls.main_tiles + t;
				}
			}
			ls.src_written.resize(ls.tile_cell.size(), 0);
			ls.src_at.resize(ls.tile_cell.size(), nullptr);
			ls.zone_written.assign(zone_tiles, 0);
			if (!ls.rows_zone.Open("zone") || !ls.zone_src_rows.Open("zone_source"))
				Cancel();
			DirectSun(ls, true);
			m_stats.ms_light_zones += timer.GetElapsed_ms() - ms_start;
			SetStage("light", u64(count + zone_count) * passes);
			m_progress_done += u64(count) * (pass + 1);
			// The zones catch up on the passes up to this one: catching up, pass p > 0 reads the others' light of this
			// pass and the zones' own of catch-up p - 1.
			for (u32 p = 0; p <= pass && !Cancelled(); ++p)
			{
				gather_zones(p);
				refresh_zones();
			}
		}
		if (Cancelled())
			return;
		LogLightMemory(ls);
		StoreLight(ls);
		xr_vector<u32>().swap(ls.tile_samples);
		xr_vector<u32>().swap(ls.zone_tile_samples);
		xr_vector<u32>().swap(ls.row_of);
		if (Cancelled())
			return;
		SpikeStats(ls);
		if (ls.site_apart.size() == m_zone_sites.size())
			for (u32 i = 0; i < m_zone_sites.size(); ++i)
			{
				float stops = 0.f;
				if (ls.site_apart[i] != 1 && SiteApart(ls, m_zone_sites[i], stops) &&
				    stops >= m_inputs.zone_stops)
					m_stats.zone_sites_missed++;
			}
	}

	namespace
	{
		template <class T>
		u64 mem(const xr_vector<T>& v)
		{
			return u64(v.capacity()) * sizeof(T);
		}
		template <class T>
		u64 mem(const xr_vector<xr_vector<T>>& v)
		{
			u64 b = u64(v.capacity()) * sizeof(xr_vector<T>);
			for (const xr_vector<T>& x : v)
				b += mem(x);
			return b;
		}
		template <class K, class V>
		u64 mem(const std::unordered_map<K, V>& m)
		{
			return u64(m.size()) * (sizeof(std::pair<const K, V>) + 2 * sizeof(void*)) +
				u64(m.bucket_count()) * sizeof(void*);
		}
		template <class... T>
		u64 mem_all(const T&... v)
		{
			return (mem(v) + ...);
		}
	}

	void Baker::LogLightMemory(const LightState& ls) const
	{
		const u64 state = mem_all(ls.dE, ls.dT, ls.wE, ls.wT, ls.dE_var, ls.ray_ends, ls.back_tri);
		const u64 source = ls.src_peak;
		const u64 links = mem_all(ls.dep_first, ls.deps, ls.link_at);
		const u64 tiles = mem_all(ls.tile_first, ls.tile_samples, ls.zone_tile_first, ls.zone_tile_samples, ls.row_of,
		                          ls.end_written, ls.zone_written, ls.tile_of, ls.tile_row0, ls.tile_rows, ls.tile_cell,
		                          ls.src_written);
		u64 misses = 0;
		for (const ThreadStats& ts : ls.thread_stats)
			misses += ts.source_misses;
		const u64 disk = ls.rows_raw.Bytes() + ls.rows_end.Bytes() + ls.rows_zone.Bytes() + ls.link_file.Bytes() +
			ls.src_rows.Bytes() + ls.zone_src_rows.Bytes() + ls.point_file.Bytes() + ls.texel_of_file.Bytes();
		u64 points = mem_all(m_brick_bake, m_vertex_bake, m_texel_bake, m_collapsed_bake, m_tree_bake, m_shade_bake,
		                     m_vertex_of, m_texel_of, m_collapsed_of, m_tree_of, ls.samples, ls.sample_point,
		                     ls.point_first);
		for (const LightState::PointTile& h : ls.point_loaded)
			points += mem(h.points);
		const u64 lookup = mem_all(ls.brick_index, ls.texel_sample, ls.vertex_sample, ls.collapsed_sample,
		                           ls.collapsed_tris, ls.zoned, ls.frozen_brick_index, ls.frozen_bricks,
		                           ls.frozen_point_first, ls.frozen_colour_index, ls.frozen_colour_first,
		                           ls.frozen_mesh_refs);
		const u64 windows = mem_all(ls.window_first, ls.windows) + [&]
		{
			u64 b = mem(ls.window_scratch);
			for (const WindowScratch& w : ls.window_scratch)
				b += mem_all(w.leaves, w.a, w.b, w.cum, w.reached, w.next);
			return b;
		}();
		const u64 coarse = mem_all(ls.coarse_grid, ls.coarse_light_of, ls.coarse_area, ls.coarse_box, ls.coarse_rho,
		                           ls.coarse_light, ls.coarse_chroma);
		const size_t tris = m_normal.size();
		u64 geometry = mem_all(m_verts, m_uv, m_index, m_normal, m_class, m_shader, m_tri_albedo, m_tri_chroma,
		                       m_no_samples, m_tree_tri, m_indoor, m_collapsed, m_texture, m_hemi_uv,
		                       m_vanilla_source, m_debris, m_twin, m_shell, m_model_tri, m_vertex_normal,
		                       m_vertex_file_normal, m_tree_normal, m_tree_hemi, m_tree_vanilla, m_tree_model_v,
		                       m_collapsed_tri_src) +
			u64(tris) * (sizeof(std::atomic<u32>) + 2 * sizeof(std::atomic<u64>)) * 2;
		for (const AlphaMask& a : m_masks)
			geometry += mem(a.bits);
		for (const Lightmap& l : m_lightmaps)
			geometry += mem(l.alpha);
		const u64 model = m_ray_tree ? m_ray_tree->Bytes() : 0;
		u64 inputs = 0;
		for (const IReader* r : {m_inputs.level_file, m_inputs.geom_file})
			inputs += r ? u64(r->length()) : 0;
		for (const auto& t : m_inputs.textures)
			inputs += t.second ? u64(t.second->length()) : 0;
		for (const auto& t : m_inputs.lightmaps)
			inputs += t.second ? u64(t.second->length()) : 0;
		for (const auto& t : m_inputs.terrain)
			inputs += mem(t.rgb);
		const Data& d = m_result.data;
		u64 result = mem_all(d.bricks, d.vertices, d.texels, d.collapsed, d.colour.blocks, d.colour.entries,
		                     d.colour.albedo, d.geometry.list);
		for (const Brick& b : d.bricks)
			result += mem(b.samples);
		for (const VertexRange& r : d.vertices)
			result += mem_all(r.lights, r.points);
		for (const TexelMap& t : d.texels)
			result += mem(t.texels);
		for (const CollapsedMesh& m : d.collapsed)
			result += mem_all(m.positions, m.lights, m.indices, m.normals);
		u64 rings = 0;
		for (const Ring* r : {&m_vertex_ring, &m_collapsed_ring})
			rings += mem_all(r->tris, r->first, r->list, r->group, r->h, r->valid, r->own_open, r->mesh_first);
		u64 zones = mem_all(m_zone_sites, m_zone_site_tris, m_zone_bricks, ls.site_apart, ls.site_base_uv) +
			mem(ls.site_light);
		for (const ZoneBrick& zb : m_zone_bricks)
			zones += mem(zb.tris);
		const u64 other = mem_all(m_texel_hidden, m_vertex_visuals, m_geom_ranges, m_tree_visuals, m_portals, m_windows,
		                          m_portal_verts, m_portal_tri, ls.spikes);
		size_t vm_free, vm_reserved, vm_committed;
		vminfo(&vm_free, &vm_reserved, &vm_committed);
		const u64 sum = state + source + links + tiles + points + lookup + windows + coarse + geometry + model +
			inputs + result + rings + zones + other;
		auto gb = [](u64 b) { return double(b) / 1073741824.0; };
		if (misses)
			Msg("! SGI: %llu hit lookups wanted a sample outside the source window", misses);
		Msg("*   memory at the end of the light passes (%u samples): state %.2f GB, source %.2f at most, links %.2f, "
		    "tiles %.2f, bake points %.2f, hit lookup %.2f, windows %.2f, coarse %.2f, geometry %.2f, ray model %.2f, "
		    "input files %.2f, result %.2f; %.2f GB counted of %.2f GB committed; tile files %.2f GB on disk",
		    ls.count, gb(state), gb(source), gb(links), gb(tiles), gb(points), gb(lookup), gb(windows), gb(coarse),
		    gb(geometry), gb(model), gb(inputs), gb(result), gb(sum), gb(vm_committed), gb(disk));
		HEAP_SUMMARY heap = {sizeof(HEAP_SUMMARY)};
		const bool heap_known = HeapSummary(GetProcessHeap(), 0, &heap) != FALSE;
		Msg("*   and rings %.2f GB, lattice zone sites %.2f, other %.2f; the process heap %.2f GB allocated of %.2f "
		    "committed%s",
		    gb(rings), gb(zones), gb(other), gb(heap_known ? heap.cbAllocated : 0),
		    gb(heap_known ? heap.cbCommitted : 0), heap_known ? "" : " (not known)");
	}

	void Baker::SpikeStats(LightState& ls)
	{
		using Spike = LightState::Spike;
		const size_t K = SUN_HOURS;
		xr_vector<Spike> all;
		for (xr_vector<Spike>& list : ls.spikes)
		{
			all.insert(all.end(), list.begin(), list.end());
			xr_vector<Spike>().swap(list);
		}
		if (ls.delta)
			return;
		{
			xr_vector<u32> order(all.size());
			for (u32 i = 0; i < order.size(); ++i)
				order[i] = i;
			std::sort(order.begin(), order.end(), [&](u32 a, u32 b) { return all[a].s < all[b].s; });
			for (u32 i : order)
			{
				Spike& sp = all[i];
				const LightRows::Row& r = ls.light.At(sp.s);
				if (!sp.sun)
					sp.smoothed = r.e / PI;
				else
				{
					float sum = 0.f;
					for (size_t k = 0; k < K; ++k)
						sum += sp.g[k] + r.t[k];
					sp.smoothed = sum / float(K);
				}
			}
		}
		for (const Spike& sp : all)
		{
			const u32 s = sp.s;
			// in SampleKind's order
			m_stats.spike_kind[s < ls.brick_samples ? 0 : s < ls.texel_first ? 1 : s < ls.collapsed_first ? 2
				: s < ls.tree_first ? 3 : s < ls.count ? 4 : 5]++;
			m_stats.spike_source[sp.tri != u32(-1) ? 3 : sp.source]++;
			m_stats.spike_smoothed += sp.smoothed < sp.light - .5f * sp.ray ? 1 : 0;
		}
		const u32 top = _min(u32(all.size()), SPIKE_LIST);
		std::partial_sort(all.begin(), all.begin() + top, all.end(),
		                  [](const Spike& a, const Spike& b)
		                  {
			                  return a.ray != b.ray ? a.ray > b.ray : a.s != b.s ? a.s < b.s : a.sun < b.sun;
		                  });
		m_stats.spike_count = top;
		for (u32 i = 0; i < top; ++i)
		{
			const Spike& sp = all[i];
			BakeSpike& out = m_stats.spike_top[i];
			const LightRows::Row& r = ls.light.At(sp.s);
			out.p = r.p;
			out.n = r.n;
			out.dir = sp.dir;
			out.kind = SampleKind(ls, sp.s);
			out.sample = sp.s;
			out.tri = sp.tri;
			out.source = sp.source;
			out.sun = sp.sun;
			out.ray = sp.ray;
			out.light = sp.light;
			out.smoothed = sp.smoothed;
		}
	}

	LPCSTR Baker::SampleKind(const LightState& ls, u32 s) const
	{
		return s < ls.brick_samples ? "lattice"
			: s < ls.texel_first ? "vertex"
			: s < ls.collapsed_first ? "texel"
			: s < ls.tree_first ? "collapsed chart mesh vertex"
			: s < ls.count ? "tree"
			: "lattice zone";
	}

	void Baker::TraceSelect(LightState& ls)
	{
		if (!m_inputs.trace)
			return;
		Fvector point = m_inputs.trace_point, normal = {0.f, 0.f, 0.f};
		const bool facing = m_inputs.trace_view;
		if (facing)
		{
			ThreadStats ts;
			Fvector dir = m_inputs.trace_dir;
			dir.normalize();
			Hit hit;
			if (!Trace(m_inputs.trace_point, dir, ts, hit))
			{
				Msg("* SGI trace: the view ray hits nothing; no samples traced");
				return;
			}
			point.mad(m_inputs.trace_point, dir, hit.t);
			normal = m_normal[hit.tri];
			if (normal.dotproduct(dir) > 0.f)
				normal.invert();
			Msg("* SGI trace: the view ray hits %s at %.3f %.3f %.3f, normal %.2f %.2f %.2f", ShaderName(hit.tri), point.x,
			    point.y, point.z, normal.x, normal.y, normal.z);
		}
		ls.traced = true;
		ls.trace_at = point;
		xr_vector<std::pair<float, u32>> closest;
		for (u32 s = 0; s < ls.count; ++s)
		{
			const BakeSample& bs = *ls.samples[s];
			if (bs.hidden || (facing && bs.n.dotproduct(normal) < TRACE_COS))
				continue;
			const float d = bs.p.distance_to(point);
			if (d <= TRACE_RADIUS)
				closest.emplace_back(d, s);
		}
		std::sort(closest.begin(), closest.end());
		if (closest.size() > TRACE_MAX)
			closest.resize(TRACE_MAX);
		ls.trace_hour = u32(iFloor(m_inputs.game_hour + .5f)) % SUN_HOURS;
		Msg("* SGI trace: %u samples within %.2f m of %.3f %.3f %.3f%s; sun bounce at %02u:00:", u32(closest.size()),
		    TRACE_RADIUS, point.x, point.y, point.z, facing ? " facing its surface" : "", ls.trace_hour);
		for (const auto& it : closest)
		{
			const BakeSample& bs = *ls.samples[it.second];
			Msg("*   sample %u, %s, bake point %.3f %.3f %.3f, normal %.2f %.2f %.2f, %.3f m off", it.second,
			    SampleKind(ls, it.second), bs.p.x, bs.p.y, bs.p.z, bs.n.x, bs.n.y, bs.n.z, it.first);
			ls.trace.push_back(it.second);
		}
		if (facing)
			TraceRing(ls, point, normal);
		ls.trace_sources.resize(ls.trace.size());
		ls.trace_raw.assign(ls.trace.size() * 2, 0.f);
		ls.trace_final.assign(ls.trace.size() * 2, 0.f);
	}

	void Baker::TraceRing(LightState& ls, const Fvector& point, const Fvector& normal) const
	{
		// The point on triangle a b c nearest p (Ericson, Real-Time Collision Detection 5.1.5).
		auto nearest = [](const Fvector& p, const Fvector& a, const Fvector& b, const Fvector& c)
		{
			Fvector ab, ac, ap, bp, cp, out;
			ab.sub(b, a);
			ac.sub(c, a);
			ap.sub(p, a);
			const float d1 = ab.dotproduct(ap), d2 = ac.dotproduct(ap);
			if (d1 <= 0.f && d2 <= 0.f)
				return a;
			bp.sub(p, b);
			const float d3 = ab.dotproduct(bp), d4 = ac.dotproduct(bp);
			if (d3 >= 0.f && d4 <= d3)
				return b;
			const float vc = d1 * d4 - d3 * d2;
			if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f)
				return out.mad(a, ab, d1 / (d1 - d3));
			cp.sub(p, c);
			const float d5 = ab.dotproduct(cp), d6 = ac.dotproduct(cp);
			if (d6 >= 0.f && d5 <= d6)
				return c;
			const float vb = d5 * d2 - d1 * d6;
			if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f)
				return out.mad(a, ac, d2 / (d2 - d6));
			const float va = d3 * d6 - d5 * d4;
			if (va <= 0.f && d4 - d3 >= 0.f && d5 - d6 >= 0.f)
			{
				Fvector bc;
				bc.sub(c, b);
				return out.mad(b, bc, (d4 - d3) / ((d4 - d3) + (d5 - d6)));
			}
			const float denom = 1.f / (va + vb + vc);
			return out.mad(a, ab, vb * denom).mad(ac, vc * denom);
		};
		const Ring* rings[2] = {&m_vertex_ring, &m_collapsed_ring};
		const u32 sample_first[2] = {ls.brick_samples, ls.collapsed_first};
		const LPCSTR kind_name[2] = {"vertex-lit visual", "collapsed chart mesh"};
		const u32 own_seed[2] = {17u, 41u}; // PlaceVertices', PlaceCollapsed's TestPoint seed offsets
		ThreadStats ts;
		// The back faces TestPoint's rays from p meet: how many it counts, the others by triangle.
		auto log_backs = [&](const Fvector& p, const Fvector& n, u32 seed, const xr_vector<Fvector>& dirs)
		{
			Fvector t, b;
			make_frame(n, seed, t, b);
			xr_vector<std::pair<u32, u32>> missed; // triangle, rays
			u32 back = 0, counted = 0;
			for (const Fvector& d : dirs)
			{
				const Fvector dir = frame_dir(t, b, n, d);
				Hit h;
				if (!Trace(p, dir, ts, h) || m_normal[h.tri].dotproduct(dir) <= 0.f)
					continue;
				back++;
				if (OpaqueBack(h.tri, dir))
				{
					counted++;
					continue;
				}
				auto it = std::find_if(missed.begin(), missed.end(), [&](const auto& m) { return m.first == h.tri; });
				if (it == missed.end())
					missed.emplace_back(h.tri, 1u);
				else
					it->second++;
			}
			const FloorTest floor = Floorless(p, n, seed, ts);
			Msg("*     its test rays: %u of %u on back faces, %u of them counted; %u of %u floor rays used without a floor "
			    "(buried above half, with no test ray reaching the sky)",
			    back, u32(dirs.size()), counted, floor.none, floor.used);
			std::sort(missed.begin(), missed.end(), [](const auto& x, const auto& y)
			{
				return x.second != y.second ? x.second > y.second : x.first < y.first;
			});
			for (u32 k = 0; k < missed.size() && k < 4; ++k)
			{
				const u32 tri = missed[k].first;
				Msg("*       not counted: %u rays on triangle %u, %s, %s%s", missed[k].second, tri, ShaderName(tri),
				    m_class[tri] == SHADER_OPAQUE ? "opaque" : m_class[tri] == SHADER_AREF ? "alpha-tested" : "skipped",
				    m_twin[tri] != u32(-1) ? ", with a twin facing the other way" : "");
			}
		};
		for (u32 kind = 0; kind < 2; ++kind)
		{
			const Ring& ring = *rings[kind];
			const xr_vector<BakeSample>& points = RingPoints(ring);
			if (ring.valid.size() != points.size() || ring.own_open.size() != points.size())
				continue;
			u32 best = u32(-1);
			float best_d = TRACE_RING_REACH;
			for (u32 t = 0; t < u32(ring.tris.size()); ++t)
			{
				const RingTri& rt = ring.tris[t];
				if (rt.face.dotproduct(normal) < TRACE_COS)
					continue;
				const float d = nearest(point, RingCorner(ring, rt.point[0]), RingCorner(ring, rt.point[1]),
				                        RingCorner(ring, rt.point[2])).distance_to(point);
				if (d < best_d)
				{
					best_d = d;
					best = t;
				}
			}
			if (best == u32(-1))
				continue;
			const RingTri& rt = ring.tris[best];
			Msg("* SGI trace: the point lies on %s ring triangle %u (%.3f m off, %.3f m2), its corners:", kind_name[kind],
			    best, best_d, rt.area);
			for (u32 c = 0; c < 3; ++c)
			{
				const u32 g = ring.group[rt.point[c]];
				const BakeSample& bs = points[g];
				const Fvector& at = RingCorner(ring, g);
				u32 valid = 0;
				for (u32 k = 0; k < FIT_ORIGINS; ++k)
					valid += (ring.valid[g] >> k) & 1;
				const u32 s = sample_first[kind] + g;
				Msg("*   corner %u: point %u (sample %u) at %.3f %.3f %.3f, normal %.2f %.2f %.2f, hat integral %.4f m2; own "
				    "bake point %s; %u of %u origins valid, %s",
				    c, g, s, at.x, at.y, at.z, bs.n.x, bs.n.y, bs.n.z, ring.h[g],
				    ring.own_open[g] ? "outside geometry (its origins must be in its sight)" : "inside geometry", valid,
				    FIT_ORIGINS,
				    bs.hidden ? "hidden: no rays, the pack gives it a lit neighbour's light"
				    : ring.own_open[g] ? "its rays shoot from them"
				    : "its rays shoot from them, its bake point moved to the first valid one");
				Fvector own;
				own.mad(at, bs.n, BAKE_LIFT);
				own = LiftOff(own, bs.n, ts);
				log_backs(own, bs.n, hash_u32(g * 2654435761u + own_seed[kind]), m_test_dirs);
				RingOrigin org[FIT_ORIGINS];
				const u32 count = RingOrigins(ring, g, org, &ts);
				const u32 back_max = u32(HIDDEN_BACK_FRAC * float(m_ring_test_dirs.size()));
				for (u32 k = 0; k < count; ++k)
				{
					const RingOrigin& o = org[k];
					float open = 0.f;
					PointTest pt;
					const bool outside = TestPoint(o.p, o.n, hash_u32(g * 2654435761u + 53u + k * 0x9E3779B9u), ts, open,
					                               m_ring_test_dirs, &pt);
					string256 why;
					bool ok = outside;
					if (!outside && pt.back > back_max)
						xr_sprintf(why, "inside geometry (%u of %u test rays on back faces, at most %u)", pt.back,
						           u32(m_ring_test_dirs.size()), back_max);
					else if (!outside && pt.behind > u32(BEHIND_FRAC * float(m_sphere_dirs.size())))
						xr_sprintf(why, "behind a surface (%u of %u rays in all directions on the back of one seen "
						           "from its front)",
						           pt.behind, u32(m_sphere_dirs.size()));
					else if (!outside)
						xr_sprintf(why, "no floor under it (%u of %u floor rays used without one, no test ray reaching "
						           "the sky)",
						           pt.floor.none, pt.floor.used);
					else if (ring.own_open[g])
					{
						Fvector dir;
						dir.sub(o.p, bs.p);
						const float len = dir.magnitude();
						Hit h;
						if (len > 1e-4f && Trace(bs.p, dir.div(len), ts, h, len))
						{
							ok = false;
							xr_sprintf(why, "out of the own bake point's sight: %s at %.3f of %.3f m", ShaderName(h.tri), h.t,
							           len);
						}
					}
					if (ok)
						xr_sprintf(why, "valid, %u back faces, %u of %u floor rays without a floor, sky %.2f of an open "
						           "point's",
						           pt.back, pt.floor.none, pt.floor.used, open);
					const bool baked = ((ring.valid[g] >> k) & 1) != 0;
					Msg("*     origin %2u at %.3f %.3f %.3f (ring triangle %u, weights %.2f %.2f %.2f): %s%s", k, o.p.x, o.p.y,
					    o.p.z, o.tri, o.b[0], o.b[1], o.b[2], why, ok == baked ? "" : " (the bake's test differs)");
				}
				if (!bs.hidden && std::find(ls.trace.begin(), ls.trace.end(), s) == ls.trace.end())
					ls.trace.push_back(s);
			}
		}
	}

	void Baker::TraceReport(const LightState& ls, u32 pass) const
	{
		const size_t K = SUN_HOURS;
		const bool last = pass + 1 == ls.passes;
		for (u32 i = 0; i < ls.trace.size(); ++i)
		{
			const u32 s = ls.trace[i];
			Msg("* SGI trace: pass %u, sample %u: sky V %.5f, sun bounce %.5f; before the smoothing %.5f, %.5f", pass, s,
			    ls.trace_final[i * 2] / PI, ls.trace_final[i * 2 + 1], ls.trace_raw[i * 2] / PI,
			    ls.trace_raw[i * 2 + 1]);
			if (!last)
				continue;
			const xr_map<u64, LightState::TraceSource>& sources = ls.trace_sources[i];
			float sum_v = 0.f, sum_t = 0.f;
			xr_vector<std::pair<float, u64>> order;
			for (const auto& it : sources)
			{
				sum_v += it.second.e / PI;
				sum_t += it.second.t;
				order.emplace_back(it.second.e / PI + it.second.t, it.first);
			}
			std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
			Msg("*   its rays of this pass by source (%u sources), largest first: share of the sky V, of the sun bounce",
			    u32(sources.size()));
			for (u32 k = 0; k < order.size() && k < TRACE_TOP; ++k)
			{
				const u64 key = order[k].second;
				const LightState::TraceSource& src = sources.at(key);
				const u32 kind = u32(key >> 58);
				const float pv = sum_v > 0.f ? 100.f * src.e / PI / sum_v : 0.f;
				const float pt = sum_t > 0.f ? 100.f * src.t / sum_t : 0.f;
				const float largest = 100.f * src.largest / _max(src.e / PI + src.t, 1e-12f);
				if (kind == TRACE_SKY)
				{
					Msg("*   %5.1f%% %5.1f%%  %u rays to the sky, largest ray %.0f%% of them", pv, pt, src.rays, largest);
					continue;
				}
				Fvector at;
				at.div(src.at, float(src.rays));
				Msg("*   %5.1f%% %5.1f%%  %u rays to %s around %.2f %.2f %.2f, read from %s; largest ray %.0f%% of them: "
				    "triangle %u, light there sky V %.4f, sun %.4f",
				    pv, pt, src.rays, ShaderName(src.tri), at.x, at.y, at.z, trace_kind_name[kind], largest, src.tri,
				    src.hit_v, src.hit_t);
				BakeSample bs = {};
				if (src.read != u32(-1) && ls.Point(src.read, bs))
				{
					Msg("*                 mostly %s sample %u, bake point %.3f %.3f %.3f, normal %.2f %.2f %.2f",
					    SampleKind(ls, src.read), src.read, bs.p.x, bs.p.y, bs.p.z, bs.n.x, bs.n.y, bs.n.z);
				}
			}
		}
	}

	void Baker::PackBricks(const LightState& ls)
	{
		xr_vector<Brick>& bricks = m_result.data.bricks;
		const u32 brick_samples = ls.brick_samples;
		const u32 passes = ls.passes;
		auto& samples = ls.samples;

		double sum_e = 0.0;
		u32 lit = 0;
		Fvector sky_rgb = {0.f, 0.f, 0.f}, sun_rgb = {0.f, 0.f, 0.f};
		for (u32 i = 0; i < brick_samples; ++i)
			if (!samples[i]->hidden)
			{
				const LightRows::Row& r = ls.light.At(i);
				sum_e += r.e;
				sky_rgb.add(r.ce);
				sun_rgb.add(r.ct);
				lit++;
			}
		m_stats.mean_e = lit ? sum_e / double(lit) : 0.0;
		m_stats.sky_chroma = DisplayChroma(sky_rgb);
		m_stats.sun_chroma = DisplayChroma(sun_rgb);
		for (u32 b = 0; b < bricks.size(); ++b)
		{
			u32 s = ls.point_first[size_t(b) * BRICK_POINTS];
			for (Sample& sample : bricks[b].samples)
			{
				const LightRows::Row& r = ls.light.At(s);
				sample.light[0] = pack_half2(r.v[0], r.v[1]);
				sample.light[1] = pack_half2(r.v[2], r.v[3]);
				PackSun(m_result.data.Scene().encoding, r.t, sample.sun, sample.info);
				RoundSample(sample);
				if (ls.zone_first && b >= m_zone_first && !m_inputs.scene_trees)
					sample.info |= INFO_BARE;
				sample.colour = PackColour(m_result.data.Scene().encoding, r.ce, r.ct);
				s++;
			}
		}
	}

	float ZoneStops(const BakeInputs::Ambient& view, const ZoneLight& a, const ZoneLight& b)
	{
		auto hemi = [&](float V)
		{ return Shoulder(view.scale * Encode(_max(V, 0.f), view.anchor, view.gamma), view.knee); };
		const float open = view.scale * _max(Encode(view.open, view.anchor, view.gamma), 1e-3f);
		float worst = 0.f;
		for (u32 h = 0; h < SUN_HOURS; ++h)
		{
			const ZoneHour& z = ZONE_DAY[h];
			if (z.sky_up < ZONE_NIGHT_SKY)
				continue;
			auto ambient = [&](const ZoneLight& l)
			{
				const float H = hemi(l.sky + z.weight * l.sun[h]);
				return z.sky_up * H + z.ambient * (1.f - (1.f - _min(H / open, 1.f)) * view.cut);
			};
			const float floor = .01f * (z.sky_up * hemi(1.f) + z.ambient);
			worst = _max(worst, _abs(log2f((ambient(a) + floor) / (ambient(b) + floor))));
		}
		return worst;
	}

	bool Baker::SiteApart(const LightState& ls, const ZoneSite& z, float& stops) const
	{
		const u32 ends[2] = {z.a, z.b};
		const ZoneLight* light[2];
		float sun[2];
		for (u32 e = 0; e < 2; ++e)
		{
			const auto it = ls.site_light.find((z.mesh ? ls.collapsed_first : ls.texel_first) + ends[e]);
			R_ASSERT(it != ls.site_light.end());
			light[e] = &it->second;
			sun[e] = 0.f;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				sun[e] += light[e]->sun[h];
			sun[e] /= float(SUN_HOURS);
		}
		stops = ZoneStops(m_inputs.ambient, *light[0], *light[1]);
		return LightApart(light[0]->sky, light[1]->sky) || LightApart(sun[0], sun[1]);
	}

	void Baker::LogZoneSite(const LightState& ls, const ZoneSite& z, u32 bricks) const
	{
		float stops = 0.f, sky[2], sun[2];
		SiteApart(ls, z, stops);
		const u32 ends[2] = {z.a, z.b};
		BakeSample at[2] = {};
		for (u32 e = 0; e < 2; ++e)
		{
			const ZoneLight& l = ls.site_light.find((z.mesh ? ls.collapsed_first : ls.texel_first) + ends[e])->second;
			sky[e] = l.sky;
			sun[e] = 0.f;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				sun[e] += l.sun[h] / float(SUN_HOURS);
			if (z.mesh)
				at[e] = m_collapsed_bake[ends[e]];
			else
				ls.Point(ls.texel_first + ends[e], at[e]);
		}
		Msg("*   lattice zone site: %s %.2f %.2f %.2f (normal %.2f %.2f %.2f) and %.2f %.2f %.2f (normal %.2f %.2f "
		    "%.2f), size %.2f m: sky %.4f / %.4f, sun %.4f / %.4f, %.2f stops apart, %u bricks; %s",
		    z.mesh ? "mesh edge" : z.b >= m_texel_far_first ? "split texel" : "texel pair", at[0].p.x, at[0].p.y,
		    at[0].p.z, at[0].n.x, at[0].n.y, at[0].n.z, at[1].p.x, at[1].p.y, at[1].p.z, at[1].n.x, at[1].n.y,
		    at[1].n.z, z.size, sky[0], sky[1], sun[0], sun[1], stops, bricks,
		    z.tris_count ? ShaderName(m_zone_site_tris[z.tris_first]) : "-");
	}

	void Baker::DetectZones(LightState& ls)
	{
		m_zone_bricks.clear();
		const u32 sites = u32(m_zone_sites.size());
		ls.site_apart.assign(sites, 0);
		xr_vector<u8> pocket(sites, 0);
		{
			xr_vector<ThreadStats> thread_stats(Threads());
			ParallelFor(sites, [&](u32 i, u32 thread)
			{
				const ZoneSite& z = m_zone_sites[i];
				float stops = 0.f;
				if (!SiteApart(ls, z, stops))
					return;
				if (stops < m_inputs.zone_stops)
				{
					ls.site_apart[i] = 2;
					return;
				}
				ls.site_apart[i] = 1;
				if (z.mesh || !ls.site_base_uv[i])
					return;
				BakeSample a = {}, b = {};
				if (!ls.Point(ls.texel_first + z.a, a) || !ls.Point(ls.texel_first + z.b, b))
					Cancel();
				else if (InPocket(a, thread_stats[thread]) || InPocket(b, thread_stats[thread]))
					pocket[i] = 1;
			});
		}
		const float c = m_inputs.spacing;
		// Per site lit apart: the lattice points within ZONE_REACH of its size and a spacing of its bake points, over the
		// triangles under them.
		std::unordered_map<u64, u32> brick_of; // brick key -> m_zone_bricks
		xr_vector<u32> stamp; // per m_zone_bricks entry: the last site that touched it
		xr_vector<u32> site_bricks;
		u32 site = 0;
		// The bake point of site z's end.
		auto end_point = [&](const ZoneSite& z, u32 end)
		{
			if (z.mesh)
				return m_collapsed_bake[end].p;
			BakeSample bs = {};
			if (!ls.Point(ls.texel_first + end, bs))
				Cancel();
			return bs.p;
		};
		auto around = [&](const Fvector& p, float size)
		{
			const float m = _min(ZONE_REACH * size, TEXEL_RADIUS_MAX) + c;
			const Ivector3 a = {iCeil((p.x - m) / c), iCeil((p.y - m) / c), iCeil((p.z - m) / c)};
			const Ivector3 b = {iFloor((p.x + m) / c), iFloor((p.y + m) / c), iFloor((p.z + m) / c)};
			for (int z = a.z; z <= b.z; ++z)
				for (int y = a.y; y <= b.y; ++y)
					for (int x = a.x; x <= b.x; ++x)
					{
						const Ivector3 q = {FloorDiv(x, BRICK_DIM), FloorDiv(y, BRICK_DIM), FloorDiv(z, BRICK_DIM)};
						if (!InRanges(q))
							continue;
						const auto it = brick_of.emplace(brick_key(q.x, q.y, q.z), u32(m_zone_bricks.size()));
						if (it.second)
						{
							m_zone_bricks.push_back({q, 0, {}});
							stamp.push_back(u32(-1));
						}
						const u32 zb = it.first->second;
						m_zone_bricks[zb].points |= 1ull << LocalPoint(x, y, z, q.x, q.y, q.z);
						if (stamp[zb] != site)
						{
							stamp[zb] = site;
							site_bricks.push_back(zb);
						}
					}
		};
		for (u32 i = 0; i < sites; ++i)
		{
			const ZoneSite& z = m_zone_sites[i];
			if (!ls.site_apart[i])
				continue;
			m_stats.zone_sites_apart++;
			if (ls.site_apart[i] == 2)
			{
				m_stats.zone_sites_faint++;
				continue;
			}
			if (pocket[i])
			{
				m_stats.zone_sites_pocket++;
				continue;
			}
			around(end_point(z, z.a), z.size);
			around(end_point(z, z.b), z.size);
			if (!m_inputs.whole_level && site < ZONE_SITE_LINES)
				LogZoneSite(ls, z, u32(site_bricks.size()));
			for (u32 zb : site_bricks)
				m_zone_bricks[zb].tris.insert(m_zone_bricks[zb].tris.end(), m_zone_site_tris.begin() + z.tris_first,
				                              m_zone_site_tris.begin() + z.tris_first + z.tris_count);
			site_bricks.clear();
			site++;
		}
		for (ZoneBrick& zb : m_zone_bricks)
		{
			std::sort(zb.tris.begin(), zb.tris.end());
			zb.tris.erase(std::unique(zb.tris.begin(), zb.tris.end()), zb.tris.end());
		}
		std::sort(m_zone_bricks.begin(), m_zone_bricks.end(), [](const ZoneBrick& a, const ZoneBrick& b)
		{
			if (a.coord.z != b.coord.z)
				return a.coord.z < b.coord.z;
			if (a.coord.y != b.coord.y)
				return a.coord.y < b.coord.y;
			return a.coord.x < b.coord.x;
		});
	}

	bool Baker::InPocket(const BakeSample& s, ThreadStats& ts) const
	{
		Fvector up, t, bt;
		up.set(_abs(s.n.y) < .9f ? 0.f : 1.f, _abs(s.n.y) < .9f ? 1.f : 0.f, 0.f);
		t.crossproduct(up, s.n).normalize();
		bt.crossproduct(s.n, t);
		float dist[ZONE_FREE_RAYS];
		u32 buried = 0;
		for (u32 k = 0; k < ZONE_FREE_RAYS; ++k)
		{
			const float u = (float(k) + .5f) / float(ZONE_FREE_RAYS), phi = float(k) * 2.39996323f; // golden angle
			const float r = _sqrt(u);
			Fvector d;
			d.set(0.f, 0.f, 0.f);
			d.mad(t, r * _cos(phi)).mad(bt, r * _sin(phi)).mad(s.n, _sqrt(1.f - u));
			d.normalize();
			Hit hit;
			if (Trace(s.p, d, ts, hit, ZONE_FREE_RANGE))
			{
				dist[k] = hit.t;
				buried += OpaqueBack(hit.tri, d) ? 1 : 0;
			}
			else
			{
				dist[k] = ZONE_FREE_RANGE;
				buried += d.y < -.2f && !Trace(s.p, d, ts, hit) ? 1 : 0;
			}
		}
		std::nth_element(dist, dist + ZONE_FREE_RAYS / 2, dist + ZONE_FREE_RAYS);
		return dist[ZONE_FREE_RAYS / 2] < ZONE_POCKET || float(buried) >= ZONE_BURIED * float(ZONE_FREE_RAYS);
	}

	u32 Baker::AppendZoneSamples(LightState& ls)
	{
		const xr_vector<Brick>& bricks = m_result.data.bricks;
		const u32 first = u32(ls.samples.size());
		ls.zone_first = first;
		// PlaceZones growing m_brick_bake copies the earlier bricks' lists (xalloc constructs by copy).
		for (u32 b = 0; b < m_zone_first; ++b)
		{
			const u32 s = ls.point_first[size_t(b) * BRICK_POINTS];
			for (u32 k = 0; k < m_brick_bake[b].size(); ++k)
				ls.samples[s + k] = &m_brick_bake[b][k];
		}
		ls.point_first.resize(bricks.size() * BRICK_POINTS);
		size_t zone_samples = 0;
		for (u32 b = m_zone_first; b < bricks.size(); ++b)
			zone_samples += m_brick_bake[b].size();
		ls.samples.reserve(first + zone_samples);
		ls.sample_point.reserve(ls.sample_point.size() + zone_samples);
		for (const ZoneBrick& zb : m_zone_bricks)
			for (u32 t : zb.tris)
				ls.zoned[t] = 1;
		for (u32 b = m_zone_first; b < bricks.size(); ++b)
		{
			const Brick& brick = bricks[b];
			ls.brick_index.emplace(brick_key(brick.coord.x, brick.coord.y, brick.coord.z), b);
			u32 s = u32(ls.samples.size());
			for (u32 p = 0; p < BRICK_POINTS; ++p)
			{
				ls.point_first[size_t(b) * BRICK_POINTS + p] = s;
				s += brick.counts[p];
				const Ivector3 q = {brick.coord.x * int(BRICK_DIM) + int(p % BRICK_DIM),
				                    brick.coord.y * int(BRICK_DIM) + int((p / BRICK_DIM) % BRICK_DIM),
				                    brick.coord.z * int(BRICK_DIM) + int(p / (BRICK_DIM * BRICK_DIM))};
				for (u32 k = 0; k < brick.counts[p]; ++k)
					ls.sample_point.push_back(q);
			}
			for (const BakeSample& bs : m_brick_bake[b])
				ls.samples.push_back(&bs);
		}
		const size_t n = ls.samples.size();
		if (ls.aim)
		{
			const u32 end = ls.window_first[ls.count];
			grow_exact(ls.window_first, n + 1, end);
		}
		return first;
	}

	void Baker::PackVertices(const LightState& ls)
	{
		const u32 brick_samples = ls.brick_samples;
		const size_t K = SUN_HOURS;
		auto& samples = ls.samples;

		// Vertex-lit visuals: per vertex the sky visibility at its normal and the sun hours. Indoor: a
		// vertex inside geometry takes its visual's mean, a visual with none lit is left out (vanilla). Outdoor: vertices
		// outside the box or inside geometry keep vanilla.
		xr_vector<VertexRange> lit_ranges;
		u32 point = 0; // into m_vertex_of: a range's points follow each other, in vertex order
		for (u32 r = 0; r < m_result.data.vertices.size(); ++r)
		{
			VertexRange& range = m_result.data.vertices[r];
			const u32 n = u32(range.lights.size());
			const u32 first = brick_samples + point;
			const u32 range_first = point;
			while (point < m_vertex_of.size() && m_vertex_of[point].range == r)
				point++;
			if (range.outdoor)
			{
				for (u32 i = range_first; i < point; ++i)
				{
					const VertexBake& vb = m_vertex_of[i];
					const u32 j = brick_samples + i;
					if (samples[j]->hidden)
					{
						m_stats.outdoor_vertices_hidden++;
						continue;
					}
					const LightRows::Row& r = ls.light.At(j);
					VertexLight& l = range.lights[vb.index];
					l.sky = r.e / PI; // irradiance at the vertex normal, / pi
					l.info = INFO_SHARE_BAKED;
					PackSun(m_result.data.Scene().encoding, r.t, l.sun, l.info);
					l.colour = PackColour(m_result.data.Scene().encoding, r.ce, r.ct);
				}
				lit_ranges.push_back(std::move(range));
				continue;
			}
			float mean_sky = 0.f, mean_sun[SUN_HOURS];
			for (float& x : mean_sun)
				x = 0.f;
			Fvector mean_ce = {0.f, 0.f, 0.f}, mean_ct = {0.f, 0.f, 0.f};
			u32 lit_vertices = 0;
			for (u32 i = 0; i < n; ++i)
			{
				const u32 j = first + i;
				if (samples[j]->hidden)
					continue;
				const LightRows::Row& r = ls.light.At(j);
				lit_vertices++;
				mean_sky += r.e / PI;
				for (size_t k = 0; k < K; ++k)
					mean_sun[k] += r.t[k];
				mean_ce.add(r.ce);
				mean_ct.add(r.ct);
			}
			m_stats.vertices_hidden += n - lit_vertices;
			if (!lit_vertices)
			{
				m_stats.vertex_visuals_hidden++;
				continue;
			}
			mean_sky /= float(lit_vertices);
			for (float& x : mean_sun)
				x /= float(lit_vertices);
			for (u32 i = 0; i < n; ++i)
			{
				const u32 j = first + i;
				VertexLight& l = range.lights[i];
				l.info = 0;
				if (samples[j]->hidden)
				{
					l.sky = mean_sky;
					PackSun(m_result.data.Scene().encoding, mean_sun, l.sun, l.info);
					l.colour = PackColour(m_result.data.Scene().encoding, mean_ce, mean_ct);
					l.info |= INFO_HIDDEN;
					continue;
				}
				const LightRows::Row& r = ls.light.At(j);
				l.sky = r.e / PI;
				PackSun(m_result.data.Scene().encoding, r.t, l.sun, l.info);
				l.colour = PackColour(m_result.data.Scene().encoding, r.ce, r.ct);
			}
			lit_ranges.push_back(std::move(range));
		}
		m_result.data.vertices.swap(lit_ranges);
	}

	void Baker::PackTexels(const LightState& ls)
	{
		const u32 texel_first = ls.texel_first;
		const size_t K = SUN_HOURS;

		// Outdoor lightmap texels: the sky visibility at the triangle normal and the sun hours of the bake side (a split
		// texel's two sides are a lattice zone site: lit apart, its zone carries the far side).
		struct Source
		{
			Fvector p, n;
			u32 map, index; // m_result.data.texels[map].texels[index]
		};
		xr_vector<Source> sources;
		sources.reserve(m_texel_far_first);
		for (u32 i = 0; i < m_texel_far_first; ++i)
		{
			const u32 j = texel_first + i;
			const TexelBake& tb = m_texel_of[i];
			const LightRows::Row& r = ls.light.At(j);
			float sky = r.e / PI; // irradiance at the texel's normal, / pi, as for vertices
			float hours[SUN_HOURS];
			for (size_t h = 0; h < K; ++h)
				hours[h] = r.t[h];
			TexelLight l;
			l.texel = tb.texel;
			// The bake point projected onto its triangle's plane: LiftOff may have moved it further than BAKE_LIFT.
			const Fvector& corner = m_verts[m_index[tb.tri * 3]];
			Fvector surface;
			surface.mad(r.p, r.n, -r.n.dotproduct(Fvector().sub(r.p, corner)));
			PackPoint(m_result.data.texels[tb.map].bounds, surface, l.point);
			l.normal = PackNormal8(r.n);
			l.info = (pack_half2(sky, 0.f) & 0xFFFFu) | (INFO_SHARE_BAKED << 16);
			PackSun(m_result.data.Scene().encoding, hours, l.sun, l.info);
			sources.push_back({r.p, r.n, tb.map, u32(m_result.data.texels[tb.map].texels.size())});
			m_result.data.texels[tb.map].texels.push_back(l);
		}
		// Texels with every candidate inside geometry take the light of the nearest baked texel in reach (FILL_REACH).
		auto cell_key = [](int x, int y, int z)
		{
			return u64(u32(x + (1 << 20))) << 42 | u64(u32(y + (1 << 20))) << 21 | u64(u32(z + (1 << 20)));
		};
		std::unordered_map<u64, xr_vector<u32>> grid; // by cell_key of FILL_CELL: sources
		for (u32 s = 0; s < sources.size(); ++s)
		{
			const Fvector& p = sources[s].p;
			grid[cell_key(iFloor(p.x / FILL_CELL), iFloor(p.y / FILL_CELL), iFloor(p.z / FILL_CELL))].push_back(s);
		}
		u32 other_map = 0; // filled from a texel of another lightmap
		for (const HiddenTexel& h : m_texel_hidden)
		{
			u32 best = u32(-1);
			float best_d = h.reach;
			if (h.reach > 0.f)
			{
				const int r = iCeil(h.reach / FILL_CELL);
				const int cx = iFloor(h.p.x / FILL_CELL), cy = iFloor(h.p.y / FILL_CELL), cz = iFloor(h.p.z / FILL_CELL);
				for (int x = cx - r; x <= cx + r; ++x)
					for (int y = cy - r; y <= cy + r; ++y)
						for (int z = cz - r; z <= cz + r; ++z)
						{
							const auto it = grid.find(cell_key(x, y, z));
							if (it == grid.end())
								continue;
							for (u32 s : it->second)
							{
								if (sources[s].n.dotproduct(h.n) < FILL_COS)
									continue;
								const float d = sources[s].p.distance_to(h.p);
								if (d < best_d)
								{
									best_d = d;
									best = s;
								}
							}
						}
			}
			const TexelMap& hm = m_result.data.texels[h.map];
			const bool traced = ls.traced && h.p.distance_to(ls.trace_at) <= TRACE_RADIUS;
			if (best == u32(-1))
			{
				m_stats.texels_hidden++;
				if (traced)
					Msg("* SGI trace: texel %u %u of %s inside geometry, first candidate %.3f %.3f %.3f: no baked texel "
					    "within %.2f m facing within %.0f degrees of it, unbaked",
					    h.texel % hm.width, h.texel / hm.width, hm.name.c_str(), h.p.x, h.p.y, h.p.z, h.reach,
					    rad2deg(acosf(FILL_COS)));
				continue;
			}
			const Source& src = sources[best];
			const TexelMap& sm = m_result.data.texels[src.map];
			TexelLight l = sm.texels[src.index];
			l.texel = h.texel;
			if (h.map != src.map)
			{
				// The source's point is packed within its own map's bounds: the same point within this map's, or
				// the texel's own surface point when it lies outside them.
				const Fvector at = UnpackPoint(sm.bounds, l.point);
				Fbox box = hm.bounds;
				box.grow(1e-3f);
				const bool inside = box.contains(at);
				PackPoint(hm.bounds, inside ? at : h.p, l.point);
				if (!inside)
					l.normal = PackNormal8(h.n);
				other_map++;
			}
			if (traced)
				Msg("* SGI trace: texel %u %u of %s inside geometry, first candidate %.3f %.3f %.3f: the light of texel %u "
				    "%u of %s, bake point %.3f %.3f %.3f, %.3f m away",
				    h.texel % hm.width, h.texel / hm.width, hm.name.c_str(), h.p.x, h.p.y, h.p.z,
				    sm.texels[src.index].texel % sm.width, sm.texels[src.index].texel / sm.width, sm.name.c_str(),
				    src.p.x, src.p.y, src.p.z, best_d);
			m_result.data.texels[h.map].texels.push_back(l);
			m_stats.texels_filled++;
		}
		if (other_map)
			Msg("* SGI: %u texels inside geometry took the light of a texel of another lightmap", other_map);
		for (u32 map = 0; map < m_result.data.texels.size(); ++map)
		{
			TexelMap& m = m_result.data.texels[map];
			std::sort(m.texels.begin(), m.texels.end(),
			          [](const TexelLight& a, const TexelLight& b) { return a.texel < b.texel; });
			if (!m.texels.empty())
				m_stats.texel_maps++;
		}
	}

	void Baker::PackCollapsed(const LightState& ls)
	{
		xr_vector<CollapsedMesh>& meshes = m_result.data.collapsed;
		xr_vector<xr_vector<u8>> lit(meshes.size()); // per mesh vertex: 0 no light, 1 lit or filled
		for (u32 k = 0; k < meshes.size(); ++k)
			lit[k].assign(meshes[k].positions.size(), 0);
		for (u32 i = 0; i < m_collapsed_of.size(); ++i)
		{
			const CollapsedBake& cb = m_collapsed_of[i];
			if (m_collapsed_bake[i].hidden)
			{
				m_stats.collapsed_hidden++;
				continue;
			}
			const LightRows::Row& r = ls.light.At(ls.collapsed_first + i);
			VertexLight& l = meshes[cb.mesh].lights[cb.index];
			l.sky = r.e / PI;
			l.info = INFO_SHARE_BAKED;
			PackSun(m_result.data.Scene().encoding, r.t, l.sun, l.info);
			l.colour = PackColour(m_result.data.Scene().encoding, r.ce, r.ct);
			lit[cb.mesh][cb.index] = 1;
		}
		xr_vector<CollapsedMesh> kept;
		for (u32 k = 0; k < meshes.size(); ++k)
		{
			CollapsedMesh& m = meshes[k];
			xr_vector<u8>& on = lit[k];
			// Hidden vertices take a lit neighbour's light, grown pass by pass (2: filled in this pass).
			for (bool grew = true; grew;)
			{
				grew = false;
				for (size_t t = 0; t < m.indices.size(); t += 3)
					for (u32 a = 0; a < 3; ++a)
					{
						const u16 v = m.indices[t + a];
						if (on[v])
							continue;
						for (u32 b = 1; b < 3; ++b)
						{
							const u16 w = m.indices[t + (a + b) % 3];
							if (on[w] != 1)
								continue;
							m.lights[v] = m.lights[w];
							on[v] = 2;
							m_stats.collapsed_filled++;
							grew = true;
							break;
						}
					}
				for (u8& o : on)
					if (o == 2)
						o = 1;
			}
			xr_vector<u32> remap(m.positions.size(), u32(-1));
			CollapsedMesh out{m.key, m.visual, {}, {}, {}};
			for (size_t t = 0; t < m.indices.size(); t += 3)
			{
				if (!on[m.indices[t]] || !on[m.indices[t + 1]] || !on[m.indices[t + 2]])
				{
					m_stats.collapsed_tris_dropped++;
					continue;
				}
				for (u32 a = 0; a < 3; ++a)
				{
					const u16 v = m.indices[t + a];
					if (remap[v] == u32(-1))
					{
						remap[v] = u32(out.positions.size());
						out.positions.push_back(m.positions[v]);
						out.lights.push_back(m.lights[v]);
						out.normals.push_back(m.normals[v]);
					}
					out.indices.push_back(u16(remap[v]));
				}
			}
			if (!out.indices.empty())
				kept.push_back(std::move(out));
		}
		meshes.swap(kept);
	}

	void Baker::PackTrees(const LightState& ls)
	{
		const size_t K = SUN_HOURS;
		xr_vector<TreeLight>& out = m_result.data.trees;
		out.clear();
		m_result.data.tree_model_placements.clear();
		xr_vector<u32> points;
		for (u32 first = 0; first < m_tree_of.size();)
		{
			const u32 tree = m_tree_of[first].tree;
			u32 end = first;
			while (end < m_tree_of.size() && m_tree_of[end].tree == tree)
				end++;
			const TreeVisual& v = m_tree_visuals[tree];
			points.clear();
			for (u32 i = first; i < end; ++i)
				if (ls.samples[ls.tree_first + i]->hidden)
					m_stats.tree_points_hidden++;
				else
					points.push_back(i);
			const u32 n = u32(points.size());
			const u32 groups = _min(n, TREE_BINS);
			TreeLight light;
			light.key = m_inputs.tree_keys[v.visual];
			light.shape = m_inputs.tree_ranges[v.visual].shape;
			light.origin = m_inputs.tree_places[v.visual].origin;
			light.box = m_inputs.tree_places[v.visual].box;
			light.visual = v.visual;
			for (u32 g = 0; g < groups; ++g)
			{
				float hemi = 0.f, sky = 0.f, sun[SUN_HOURS];
				for (float& x : sun)
					x = 0.f;
				u32 lit = 0;
				for (u32 at = g * n / groups; at < (g + 1) * n / groups; ++at)
				{
					const u32 i = points[at];
					const LightRows::Row& r = ls.light.At(ls.tree_first + i);
					lit++;
					hemi += TreeHemi(v, m_tree_of[i].index);
					sky += r.e / PI;
					for (size_t k = 0; k < K; ++k)
						sun[k] += r.t[k];
				}
				if (!lit)
					continue;
				const float inv = 1.f / float(lit);
				for (float& x : sun)
					x *= inv;
				TreeBin b;
				b.hemi = u16(clampr(iFloor(hemi * inv * 65535.f + .5f), 0, 65535));
				b.sky = FloatToHalf(sky * inv);
				b.info = lit;
				PackSun(m_result.data.part[FILE_TREES].encoding, sun, b.sun, b.info);
				light.bins.push_back(b);
			}
			if (light.bins.empty())
				m_stats.tree_visuals_hidden++;
			else
			{
				if (v.model != u32(-1))
					m_result.data.tree_model_placements.push_back(light.key);
				out.push_back(std::move(light));
			}
			first = end;
		}
		std::sort(out.begin(), out.end(), [](const TreeLight& a, const TreeLight& b) { return a.key < b.key; });
		std::sort(m_result.data.tree_model_placements.begin(), m_result.data.tree_model_placements.end());
	}

	u8 Baker::ShadeTestPoint(const ShadeRecord& r, u32 seed, ThreadStats& ts, BakeSample& bs, float& open) const
	{
		bs.n = bs.pn = r.n;
		bs.p.mad(r.p, r.n, BAKE_LIFT);
		bs.pd = r.n.dotproduct(bs.p);
		bs.below = bs.above = 0.f;
		bs.hidden = true;
		open = 0.f;
		if (r.n.magnitude() < .5f)
			return SHADE_POINT_UNPLACED;
		if (TestPoint(bs.p, r.n, seed, ts, open))
		{
			bs.hidden = false;
			return SHADE_POINT_LIT;
		}
		ts.no_trees = true;
		float bare_open = 0.f;
		const bool bare = TestPoint(bs.p, r.n, seed, ts, bare_open);
		ts.no_trees = false;
		return bare ? SHADE_POINT_COVERED : SHADE_POINT_UNPLACED;
	}

	bool Baker::ShadeFlood(LightState& ls)
	{
		CTimerBase timer;
		timer.Start();
		m_shade_cells.clear();
		m_shade_fine_cells.clear();
		m_shade_indoor_cells.clear();
		m_shade_indoor_fine_cells.clear();
		const Data* d = m_inputs.frozen;
		if (!d || m_tree_visuals.empty())
			return !Cancelled();
		SetStage("tree shade");
		const size_t K = SUN_HOURS;
		const Encoding& scene = d->Scene().encoding;

		xr_vector<ShadeRecord> records;
		for (const TexelMap& m : d->texels)
			for (const TexelLight& t : m.texels)
				if ((t.info >> 16) & 0xFF)
					records.push_back({UnpackPoint(m.bounds, t.point), UnpackNormal8(t.normal), HalfToFloat(u16(t.info)),
					                   t.sun, t.info});
		const u32 texel_end = u32(records.size());
		for (const VertexRange& r : d->vertices)
			if (r.outdoor && r.points.size() == r.lights.size())
				for (u32 i = 0; i < r.lights.size(); ++i)
					if (r.lights[i].info & 0xFF)
						records.push_back({UnpackPoint(r.bounds, r.points[i].point), UnpackNormal8(r.points[i].normal),
						                   r.lights[i].sky, r.lights[i].sun, r.lights[i].info});
		const u32 vertex_end = u32(records.size());
		for (const CollapsedMesh& m : d->collapsed)
			if (m.normals.size() == m.positions.size() && m.lights.size() == m.positions.size())
				for (u32 i = 0; i < m.positions.size(); ++i)
					if (m.lights[i].info & 0xFF)
						records.push_back(
						    {m.positions[i], UnpackNormal8(m.normals[i]), m.lights[i].sky, m.lights[i].sun, m.lights[i].info});
		const size_t zone_first = records.size();
		const float c = d->spacing;
		for (const Brick& brick : d->bricks)
		{
			const Sample* s = brick.samples.data();
			for (u32 p = 0; p < BRICK_POINTS; ++p)
				for (u32 k = 0; k < brick.counts[p]; ++k, ++s)
				{
					if (!(s->info & INFO_BARE) || (s->info & INFO_HIDDEN))
						continue;
					const Fvector n = UnpackNormal(s->normal);
					Fvector q;
					q.set(float(brick.coord.x * int(BRICK_DIM) + int(p % BRICK_DIM)) * c,
					      float(brick.coord.y * int(BRICK_DIM) + int(p / BRICK_DIM % BRICK_DIM)) * c,
					      float(brick.coord.z * int(BRICK_DIM) + int(p / (BRICK_DIM * BRICK_DIM))) * c);
					q.mad(n, PlaneOffset(s->plane, c));
					float L[4];
					UnpackSky(s->light, L);
					records.push_back({q, n, sgi_internal::sh_visibility(L, n), s->sun, s->info});
				}
		}
		m_stats.shade_records = records.size();
		m_stats.shade_zone_records = records.size() - zone_first;
		if (records.empty())
		{
			m_stats.ms_shade = timer.GetElapsed_ms();
			return !Cancelled();
		}

		auto cell_of = [](const Fvector& p)
		{
			return Ivector3{iFloor(p.x / SHADE_CELL), iFloor(p.y / SHADE_CELL), iFloor(p.z / SHADE_CELL)};
		};
		auto key_of = [](const Ivector3& c)
		{
			return (u64(u32(c.x) & 0x1FFFFF) << 42) | (u64(u32(c.y) & 0x1FFFFF) << 21) | u64(u32(c.z) & 0x1FFFFF);
		};
		xr_vector<std::pair<u64, u32>> keyed(records.size());
		for (u32 i = 0; i < records.size(); ++i)
			keyed[i] = std::make_pair(key_of(cell_of(records[i].p)), i);
		std::sort(keyed.begin(), keyed.end());
		std::unordered_map<u64, std::pair<u32, u32>> cells; // cell -> first, count in keyed
		std::unordered_map<u64, Ivector3> coord_of;
		for (u32 i = 0; i < keyed.size(); ++i)
		{
			auto it = cells.emplace(keyed[i].first, std::make_pair(i, 0u));
			it.first->second.second++;
			if (it.second)
				coord_of.emplace(keyed[i].first, cell_of(records[keyed[i].second].p));
		}

		xr_vector<u8> check_class(records.size(), SHADE_CHECK_NONE);

		// Seeds: the cells with records under each placement's footprint.
		std::unordered_set<u64> visited;
		xr_vector<u64> wave;
		for (const TreeVisual& v : m_tree_visuals)
		{
			if (!v.count)
				continue;
			Fbox b;
			b.invalidate();
			for (u32 k = 0; k < v.count; ++k)
				b.modify(m_verts[v.first + k]);
			b.min.y -= SHADE_SEED_BELOW;
			const Ivector3 lo = cell_of(b.min), hi = cell_of(b.max);
			for (int z = lo.z - 1; z <= hi.z + 1; ++z)
				for (int y = lo.y; y <= hi.y; ++y)
					for (int x = lo.x - 1; x <= hi.x + 1; ++x)
					{
						const u64 key = key_of({x, y, z});
						if (cells.count(key) && visited.insert(key).second)
							wave.push_back(key);
					}
		}

		// The relative change of the hemi the runtime writes (before its shoulder) when sky visibility v changes by dv.
		auto change = [&](float v, float dv)
		{
			const float h = m_inputs.shade_scale * Encode(_max(v, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma);
			const float h2 =
			    m_inputs.shade_scale * Encode(_max(v + dv, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma);
			return _abs(h2 - h) / _max(h, SHADE_HEMI_FLOOR);
		};

		// From here the light passes run on each wave's bake points alone.
		ls.delta = true;
		ls.oracle.clear();
		if (m_inputs.shade_oracle.Count())
		{
			ls.oracle.reserve(Threads());
			for (u32 t = 0; t < Threads(); ++t)
				ls.oracle.emplace_back(m_inputs.shade_oracle);
		}
		ls.trace.clear();
		ls.trace_sources.clear();
		ls.trace_raw.clear();
		xr_vector<ThreadStats> place_stats(Threads());
		struct WaveAxis
		{
			u64 cell;
			u32 axis;
			u32 first, count; // its bake points in points
		};
		xr_vector<WaveAxis> axes;
		xr_vector<u32> points; // per bake point of the wave: its record
		xr_vector<u8> state; // per bake point of the wave: SHADE_POINT_*
		xr_vector<u32> by_axis[COLOUR_AXES];
		while (!wave.empty() && !Cancelled())
		{
			m_stats.shade_waves++;
			axes.clear();
			points.clear();
			for (u64 key : wave)
			{
				const std::pair<u32, u32>& range = cells[key];
				for (xr_vector<u32>& list : by_axis)
					list.clear();
				for (u32 k = 0; k < range.second; ++k)
				{
					const u32 r = keyed[range.first + k].second;
					by_axis[ColourAxis(records[r].n)].push_back(r);
				}
				for (u32 a = 0; a < COLOUR_AXES; ++a)
				{
					const u32 n = u32(by_axis[a].size());
					if (!n)
						continue;
					const u32 take = _min(n, SHADE_POINTS);
					axes.push_back({key, a, u32(points.size()), take});
					for (u32 i = 0; i < take; ++i)
						points.push_back(by_axis[a][(2 * i + 1) * n / (2 * take)]);
				}
			}
			for (u32 r : points)
				check_class[r] = SHADE_CHECK_BAKED;
			const u32 n = u32(points.size());
			m_stats.shade_cells_tested += u32(wave.size());
			m_stats.shade_axes_tested += u32(axes.size());
			m_stats.shade_points += n;
			m_shade_bake.assign(n, BakeSample());
			state.assign(n, SHADE_POINT_LIT);
			ParallelFor(n, [&](u32 i, u32 thread)
			{
				float open = 0.f;
				state[i] = ShadeTestPoint(records[points[i]], hash_u32(points[i] * 2654435761u + 43u),
				                          place_stats[thread], m_shade_bake[i], open);
			});
			for (u8 st : state)
			{
				m_stats.shade_hidden += st != SHADE_POINT_LIT ? 1 : 0;
				m_stats.shade_covered += st == SHADE_POINT_COVERED ? 1 : 0;
			}

			ls.samples.clear();
			IndexBakePoints(ls);
			AllocateLight(ls);
			ls.dE.assign(n, 0.f);
			ls.dT.assign(size_t(n) * K, 0.f);
			ls.wE.assign(n, 0.f);
			ls.wT.assign(size_t(n) * K, 0.f);
			FindNeighbours(ls);
			LightPasses(ls, timer);
			if (Cancelled())
				break;

			xr_vector<u64> next;
			for (u32 g = 0; g < axes.size();)
			{
				const u64 key = axes[g].cell;
				bool any = false;
				for (; g < axes.size() && axes[g].cell == key; ++g)
				{
					const WaveAxis& x = axes[g];
					// The factors from the bake points' own light with the trees against theirs without (a covered
					// point: none against its stored light); the threshold on the stored light they scale.
					float sky = 0.f, dsky = 0.f, with_sky = 0.f, bare_sky = 0.f, with_day = 0.f, bare_day = 0.f;
					float sun[SUN_HOURS], with_hour[SUN_HOURS], bare_hour[SUN_HOURS];
					for (size_t k = 0; k < K; ++k)
						sun[k] = with_hour[k] = bare_hour[k] = 0.f;
					u32 used = 0;
					for (u32 i = x.first; i < x.first + x.count; ++i)
					{
						if (state[i] == SHADE_POINT_UNPLACED)
							continue;
						const ShadeRecord& r = records[points[i]];
						used++;
						sky += r.sky;
						float stored[SUN_HOURS];
						for (size_t k = 0; k < K; ++k)
						{
							stored[k] = UnpackSun(scene, r.sun, r.info, u32(k));
							sun[k] += stored[k];
						}
						if (state[i] == SHADE_POINT_COVERED)
						{
							bare_sky += r.sky;
							for (size_t k = 0; k < K; ++k)
								bare_hour[k] += stored[k];
							dsky -= r.sky;
							continue;
						}
						with_sky += ls.wE[i] / PI;
						bare_sky += (ls.wE[i] - ls.dE[i]) / PI;
						dsky += ls.dE[i] / PI;
						for (size_t k = 0; k < K; ++k)
						{
							with_hour[k] += ls.wT[size_t(i) * K + k];
							bare_hour[k] += ls.wT[size_t(i) * K + k] - ls.dT[size_t(i) * K + k];
						}
					}
					for (size_t k = 0; k < K; ++k)
					{
						with_day += _max(with_hour[k], 0.f);
						bare_day += _max(bare_hour[k], 0.f);
					}
					if (!used)
						continue;
					const float inv = 1.f / float(used);
					sky *= inv;
					dsky *= inv;
					const float fsky = bare_sky > 1e-6f ? _max(with_sky, 0.f) / bare_sky : 1.f;
					const float factor = bare_day > 1e-6f ? with_day / bare_day : 1.f;
					const float shrink = SHADE_HOUR_SHRINK * bare_day / float(K);
					ShadeCell stored_cell = {coord_of[key], x.axis, PackShadeSky(fsky), {}, 0.f};
					float worst = change(sky, sky * (fsky - 1.f));
					for (size_t k = 0; k < K; ++k)
					{
						const float hour = bare_day > 1e-6f ? (_max(with_hour[k], 0.f) + shrink * factor) /
						                                      (_max(bare_hour[k], 0.f) + shrink) : 1.f;
						stored_cell.sun[k] = PackShadeSun(hour);
						sun[k] *= inv;
						if (sun[k] > 0.f)
							worst = _max(worst, change(sky + SHADE_DAY_WEIGHT * sun[k],
							                           sky * (fsky - 1.f) + SHADE_DAY_WEIGHT * sun[k] * (hour - 1.f)));
					}
					stored_cell.dsky = dsky;
					u32 bin = 0;
					while (bin < 7 && worst >= SHADE_HIST_EDGES[bin])
						bin++;
					m_stats.shade_hist[bin]++;
					m_shade_cells.push_back(stored_cell);
					if (worst < m_inputs.shade_contrast)
						continue;
					any = true;
					m_stats.shade_axes_kept++;
				}
				if (!any)
					continue;
				m_stats.shade_cells_kept++;
				const Ivector3 c = coord_of[key];
				for (int z = -1; z <= 1; ++z)
					for (int y = -1; y <= 1; ++y)
						for (int x = -1; x <= 1; ++x)
						{
							const u64 nb = key_of({c.x + x, c.y + y, c.z + z});
							if (cells.count(nb) && visited.insert(nb).second)
								next.push_back(nb);
						}
			}
			wave.swap(next);
		}
		if (!Cancelled())
		{
			for (u64 key : visited)
			{
				const std::pair<u32, u32>& range = cells[key];
				for (u32 k = 0; k < range.second; ++k)
				{
					u8& c = check_class[keyed[range.first + k].second];
					c = c == SHADE_CHECK_BAKED ? c : u8(SHADE_CHECK_TESTED);
				}
				const Ivector3 c = coord_of[key];
				for (int z = -1; z <= 1; ++z)
					for (int y = -1; y <= 1; ++y)
						for (int x = -1; x <= 1; ++x)
						{
							const u64 nb = key_of({c.x + x, c.y + y, c.z + z});
							const auto it = cells.find(nb);
							if (it == cells.end() || visited.count(nb))
								continue;
							for (u32 k = 0; k < it->second.second; ++k)
								check_class[keyed[it->second.first + k].second] = SHADE_CHECK_PAST;
						}
			}
			const u32 kind_first[4] = {0, texel_end, vertex_end, u32(zone_first)};
			PackShade();
			ShadeCheck(ls, records, kind_first, check_class, place_stats);
		}
		AddPlaceStats(place_stats);
		m_shade_bake.clear();
		m_stats.ms_shade = timer.GetElapsed_ms();
		return !Cancelled();
	}

	void Baker::PackShade()
	{
		ShadeGrid& out = m_result.data.shade;
		ShadeGrid& indoor = m_result.data.shade_indoor;
		out.Clear();
		indoor.Clear();
		m_shade_entry_cell.clear();
		const int D = int(COLOUR_BLOCK_DIM);
		// One level: its cells into blocks and entries, entry_cell (when given) each entry's index in cells.
		auto pack = [&](const xr_vector<ShadeCell>& cells, xr_vector<ColourBlock>& blocks, xr_vector<u16>& sky,
		                xr_vector<u8>& sun, xr_vector<u32>* entry_cell)
		{
			struct Item
			{
				Ivector3 block;
				u32 axis, bit, cell;
			};
			xr_vector<Item> items;
			items.reserve(cells.size());
			for (const ShadeCell& c : cells)
			{
				const Ivector3 b = {FloorDiv(c.cell.x, D), FloorDiv(c.cell.y, D), FloorDiv(c.cell.z, D)};
				const u32 bit = u32(c.cell.x - b.x * D) + u32(c.cell.y - b.y * D) * 4 + u32(c.cell.z - b.z * D) * 16;
				items.push_back({b, c.axis, bit, u32(&c - cells.data())});
			}
			std::sort(items.begin(), items.end(), [](const Item& a, const Item& b)
			{
				if (a.block.x != b.block.x || a.block.y != b.block.y || a.block.z != b.block.z)
					return ColourBlockBefore(a.block, b.block);
				return a.axis != b.axis ? a.axis < b.axis : a.bit < b.bit;
			});
			for (const Item& it : items)
			{
				if (blocks.empty() || blocks.back().coord.x != it.block.x || blocks.back().coord.y != it.block.y ||
				    blocks.back().coord.z != it.block.z)
				{
					ColourBlock b;
					b.coord = it.block;
					for (u64& m : b.mask)
						m = 0;
					blocks.push_back(b);
				}
				blocks.back().mask[it.axis] |= u64(1) << it.bit;
				const ShadeCell& c = cells[it.cell];
				sky.push_back(c.sky);
				sun.insert(sun.end(), c.sun, c.sun + SUN_HOURS);
				if (entry_cell)
					entry_cell->push_back(it.cell);
			}
		};
		if (!m_shade_cells.empty())
		{
			out.cell = SHADE_CELL;
			pack(m_shade_cells, out.blocks, out.sky, out.sun, &m_shade_entry_cell);
			pack(m_shade_fine_cells, out.fine_blocks, out.fine_sky, out.fine_sun, nullptr);
		}
		if (!m_shade_indoor_cells.empty())
		{
			indoor.cell = SHADE_CELL;
			pack(m_shade_indoor_cells, indoor.blocks, indoor.sky, indoor.sun, nullptr);
			pack(m_shade_indoor_fine_cells, indoor.fine_blocks, indoor.fine_sky, indoor.fine_sun, nullptr);
		}
	}

	void Baker::ShadeCheck(LightState& ls, const xr_vector<ShadeRecord>& records, const u32 kind_first[4],
	                       const xr_vector<u8>& check_class, xr_vector<ThreadStats>& place_stats)
	{
		m_shade_check_log.clear();
		const ShadeGrid& grid = m_result.data.shade;
		ShadeIndex index(grid);
		if (!index.Valid() || m_shade_entry_cell.size() != grid.Count())
			return;
		SetStage("tree shade check");
		const size_t K = SUN_HOURS;
		const Encoding& scene = m_inputs.frozen->Scene().encoding;
		auto bin_of = [](float v)
		{
			u32 b = 0;
			while (b < SHADE_CHECK_BINS - 1 && v >= SHADE_CHECK_EDGES[b])
				b++;
			return b;
		};

		// The test records: per bin, the first SHADE_CHECK_PER_BIN by a hash of the record.
		xr_vector<u32> points;
		u32 pool_size[SHADE_CHECK_BINS], pool_past = 0;
		{
			xr_vector<std::pair<u32, u32>> pool[SHADE_CHECK_BINS]; // hash, record
			for (u32 r = 0; r < records.size(); ++r)
				if (check_class[r] == SHADE_CHECK_TESTED || check_class[r] == SHADE_CHECK_PAST)
				{
					pool[bin_of(records[r].sky)].push_back({hash_u32(r * 2654435761u + 101u), r});
					pool_past += check_class[r] == SHADE_CHECK_PAST ? 1 : 0;
				}
			for (u32 b = 0; b < SHADE_CHECK_BINS; ++b)
			{
				pool_size[b] = u32(pool[b].size());
				const u32 take = _min(u32(pool[b].size()), SHADE_CHECK_PER_BIN);
				std::partial_sort(pool[b].begin(), pool[b].begin() + take, pool[b].end());
				for (u32 i = 0; i < take; ++i)
					points.push_back(pool[b][i].second);
			}
		}
		const u32 n = u32(points.size());
		if (!n)
			return;

		// Lit as the flood's bake points.
		m_shade_bake.assign(n, BakeSample());
		xr_vector<float> open_of(n, 0.f);
		xr_vector<u8> state(n, SHADE_POINT_LIT);
		ParallelFor(n, [&](u32 i, u32 thread)
		{
			state[i] = ShadeTestPoint(records[points[i]], hash_u32(points[i] * 2654435761u + 43u), place_stats[thread],
			                          m_shade_bake[i], open_of[i]);
		});
		ls.samples.clear();
		IndexBakePoints(ls);
		AllocateLight(ls);
		ls.dE.assign(n, 0.f);
		ls.dT.assign(size_t(n) * K, 0.f);
		ls.wE.assign(n, 0.f);
		ls.wT.assign(size_t(n) * K, 0.f);
		ls.dE_var.assign(n, 0.f);
		ls.ray_ends.assign(size_t(n) * SHADE_RAY_ENDS, 0);
		ls.back_tri.assign(n, u32(-1));
		FindNeighbours(ls);
		CTimerBase timer;
		timer.Start();
		LightPasses(ls, timer);
		if (Cancelled())
		{
			ls.dE_var.clear();
			ls.ray_ends.clear();
			ls.back_tri.clear();
			return;
		}

		const float scale = m_inputs.shade_scale, anchor = m_inputs.shade_anchor, gamma = m_inputs.shade_gamma;
		auto hemi = [&](float v) { return scale * Encode(_max(v, 0.f), anchor, gamma); };
		auto relative = [&](float v, float ref) { return (hemi(v) - hemi(ref)) / _max(hemi(ref), SHADE_HEMI_FLOOR); };
		// The signed relative error of the hemi against the reference's, the largest in magnitude at night (sky
		// alone) and at each hour with SHADE_DAY_WEIGHT on the sun bounce.
		auto error = [&](float sky, const float* sun, float ref_sky, const float* ref_sun)
		{
			float worst = relative(sky, ref_sky);
			for (size_t k = 0; k < K; ++k)
				if (sun[k] > 0.f || ref_sun[k] > 0.f)
				{
					const float e = relative(sky + SHADE_DAY_WEIGHT * sun[k], ref_sky + SHADE_DAY_WEIGHT * ref_sun[k]);
					if (_abs(e) > _abs(worst))
						worst = e;
				}
			return worst;
		};

		enum
		{
			RULE_NONE,
			RULE_DIFFERENCE,
			RULE_FACTOR,
			RULES
		};
		static const char* const RULE_NAMES[RULES] = {"no shade", "difference", "factor (stored)"};
		static const char* const KIND_NAMES[4] = {"texels", "outdoor vertices", "collapsed chart vertices",
		                                          "lattice zone samples"};
		xr_vector<float> by_bin[RULES][SHADE_CHECK_BINS], by_kind[RULES][4], by_class[RULES][2];
		u32 clamped[SHADE_CHECK_BINS] = {}, beyond_noise[SHADE_CHECK_BINS] = {}, no_entry[SHADE_CHECK_BINS] = {};
		u32 hidden = 0, covered = 0;
		xr_vector<float> noise;
		struct Worst
		{
			float error;
			u32 record;
			float sky, ref, factor, difference, sigma;
		};
		xr_vector<Worst> worst;
		for (u32 i = 0; i < n; ++i)
		{
			if (state[i] == SHADE_POINT_UNPLACED)
			{
				hidden++;
				continue;
			}
			covered += state[i] == SHADE_POINT_COVERED ? 1 : 0;
			const u32 r = points[i];
			const ShadeRecord& rec = records[r];
			const u32 bin = bin_of(rec.sky);
			u32 kind = 0;
			while (kind < 3 && r >= kind_first[kind + 1])
				kind++;
			const u32 cls = check_class[r] == SHADE_CHECK_PAST ? 1 : 0;

			// The reference: the stored light scaled by the point's own light with the trees against without; none
			// for a covered point.
			float sun[SUN_HOURS], ref_sun[SUN_HOURS], shaded_sun[SUN_HOURS];
			const bool lit = state[i] == SHADE_POINT_LIT;
			const float bare_e = lit ? ls.wE[i] - ls.dE[i] : 0.f;
			const float ref_sky = !lit ? 0.f : bare_e > 1e-6f ? rec.sky * _max(ls.wE[i], 0.f) / bare_e : rec.sky;
			for (size_t k = 0; k < K; ++k)
			{
				sun[k] = UnpackSun(scene, rec.sun, rec.info, u32(k));
				const float w = lit ? ls.wT[size_t(i) * K + k] : 0.f, bare = lit ? w - ls.dT[size_t(i) * K + k] : 0.f;
				ref_sun[k] = !lit ? 0.f : bare > 1e-6f ? sun[k] * _max(w, 0.f) / bare : sun[k];
			}
			u32 entry[8];
			float weight[8];
			const u32 corners = index.Corners(rec.p, rec.n, entry, weight);
			float f_sky = 1.f, f_sun[SUN_HOURS], d_sky = 0.f;
			for (size_t k = 0; k < K; ++k)
				f_sun[k] = corners ? 0.f : 1.f;
			if (corners)
			{
				f_sky = 0.f;
				for (u32 c = 0; c < corners; ++c)
				{
					f_sky += weight[c] * ShadeSky(grid.sky[entry[c]]);
					for (size_t k = 0; k < K; ++k)
						f_sun[k] += weight[c] * ShadeSun(grid.sun[size_t(entry[c]) * K + k]);
					d_sky += weight[c] * m_shade_cells[m_shade_entry_cell[entry[c]]].dsky;
				}
			}
			else
				no_entry[bin]++;
			for (size_t k = 0; k < K; ++k)
				shaded_sun[k] = sun[k] * f_sun[k];
			const float diff_sky = _max(rec.sky + d_sky, 0.f), fact_sky = rec.sky * f_sky;
			clamped[bin] += corners && rec.sky + d_sky <= 0.f && rec.sky > 0.f ? 1 : 0;
			const float e[RULES] = {error(rec.sky, sun, ref_sky, ref_sun), error(diff_sky, shaded_sun, ref_sky, ref_sun),
			                        error(fact_sky, shaded_sun, ref_sky, ref_sun)};
			for (u32 u = 0; u < RULES; ++u)
			{
				by_bin[u][bin].push_back(e[u]);
				by_kind[u][kind].push_back(e[u]);
				by_class[u][cls].push_back(e[u]);
			}
			const float sigma = lit ? rec.sky * _sqrt(ls.dE_var[i]) / _max(bare_e, 1e-6f) : 0.f;
			const float sigma_rel = _abs(relative(ref_sky + sigma, ref_sky));
			noise.push_back(sigma);
			beyond_noise[bin] += _abs(relative(fact_sky, ref_sky)) > 2.f * sigma_rel ? 1 : 0;
			worst.push_back({e[RULE_FACTOR], r, rec.sky, ref_sky, fact_sky, diff_sky, sigma});
		}
		ls.dE_var.clear();

		// Test points the trees darken to almost nothing, and hidden ones, with light to lose.
		static const char* const END_NAMES[SHADE_RAY_ENDS] = {"sky", "surface", "tree", "back of a tree",
		                                                      "back of another", "below", "alpha cap"};
		auto kind_of = [&](u32 r)
		{
			u32 kind = 0;
			while (kind < 3 && r >= kind_first[kind + 1])
				kind++;
			return kind;
		};
		auto visual_of = [&](u32 tri)
		{
			for (const TreeVisual& v : m_tree_visuals)
				if (tri >= v.tri && tri < v.tri + v.tris)
					return v.visual;
			return u32(-1);
		};
		u64 ends_collapsed[SHADE_RAY_ENDS] = {}, ends_other[SHADE_RAY_ENDS] = {};
		u32 collapsed = 0, hidden_lit = 0, listed_collapsed = 0, listed_hidden = 0;
		xr_vector<xr_string> lines_collapsed, lines_hidden;
		for (u32 i = 0; i < n; ++i)
		{
			const ShadeRecord& rec = records[points[i]];
			string512 text;
			if (state[i] != SHADE_POINT_LIT)
			{
				if (rec.sky < .1f)
					continue;
				hidden_lit++;
				if (listed_hidden++ < 10)
				{
					xr_sprintf(text, "*       %s, %s at %.2f %.2f %.2f, normal %.2f %.2f %.2f: stored %.4f, open %.2f",
					           state[i] == SHADE_POINT_COVERED ? "covered" : "inside without the trees too",
					           KIND_NAMES[kind_of(points[i])], rec.p.x, rec.p.y, rec.p.z, rec.n.x, rec.n.y, rec.n.z,
					           rec.sky, open_of[i]);
					lines_hidden.push_back(text);
				}
				continue;
			}
			const u32* ends = &ls.ray_ends[size_t(i) * SHADE_RAY_ENDS];
			const float with_v = ls.wE[i] / PI, bare_v = (ls.wE[i] - ls.dE[i]) / PI;
			const float ref_sky = bare_v > 1e-6f ? rec.sky * _max(with_v, 0.f) / bare_v : rec.sky;
			const bool gone = rec.sky >= .1f && ref_sky < .1f * rec.sky;
			for (u32 k = 0; k < SHADE_RAY_ENDS; ++k)
				(gone ? ends_collapsed : ends_other)[k] += ends[k];
			if (!gone)
				continue;
			collapsed++;
			if (listed_collapsed++ >= 10)
				continue;
			xr_sprintf(text, "*       %s at %.2f %.2f %.2f, normal %.2f %.2f %.2f: stored %.4f, its own %.4f without the "
			           "trees and %.4f with, so %.4f; rays: sky %u, surface %u, tree %u, back of a tree %u, back of another "
			           "%u, below %u, alpha cap %u",
			           KIND_NAMES[kind_of(points[i])], rec.p.x, rec.p.y, rec.p.z, rec.n.x, rec.n.y, rec.n.z, rec.sky,
			           bare_v, with_v, ref_sky, ends[0], ends[1], ends[2], ends[3], ends[4], ends[5], ends[6]);
			if (ls.back_tri[i] != u32(-1))
				xr_sprintf(text, "%s; a back face: %s, level visual %u", xr_string(text).c_str(),
				           ShaderName(ls.back_tri[i]), visual_of(ls.back_tri[i]));
			lines_collapsed.push_back(text);
		}
		ls.ray_ends.clear();
		ls.back_tri.clear();
		auto shares = [&](const u64* ends, LPSTR out, u32 size)
		{
			u64 total = 0;
			for (u32 k = 0; k < SHADE_RAY_ENDS; ++k)
				total += ends[k];
			out[0] = 0;
			for (u32 k = 0; k < SHADE_RAY_ENDS; ++k)
			{
				string64 part;
				xr_sprintf(part, "%s%s %.1f%%", k ? ", " : "", END_NAMES[k],
				           total ? float(ends[k]) / float(total) * 100.f : 0.f);
				xr_strcat(out, size, part);
			}
		};

		auto percentile = [](xr_vector<float>& v, float q)
		{
			const u32 k = _min(u32(q * float(v.size() - 1) + .5f), u32(v.size() - 1));
			std::nth_element(v.begin(), v.begin() + k, v.end());
			return v[k];
		};
		// |error| p50, p90, p99, mean signed error, shares darker and lighter by more than 10%.
		auto summary = [&](xr_vector<float>& v, LPSTR out, u32 size)
		{
			if (v.empty())
			{
				xr_strcpy(out, size, "none");
				return;
			}
			double mean = 0.0;
			u32 darker = 0, lighter = 0;
			for (float& x : v)
			{
				mean += x;
				darker += x < -.1f ? 1 : 0;
				lighter += x > .1f ? 1 : 0;
				x = _abs(x);
			}
			const float count = float(v.size());
			xr_sprintf(out, size, "|e| %.1f / %.1f / %.1f%%, mean %+.1f%%, darker / lighter by >10%% %.1f / %.1f%%",
			           percentile(v, .5f) * 100.f, percentile(v, .9f) * 100.f, percentile(v, .99f) * 100.f,
			           float(mean / count) * 100.f, float(darker) / count * 100.f, float(lighter) / count * 100.f);
		};
		string1024 line;
		auto add = [&]() { m_shade_check_log.push_back(line); };
		{
			string512 a, b;
			shares(ends_collapsed, a, sizeof(a));
			shares(ends_other, b, sizeof(b));
			xr_sprintf(line, "*   tree shade check, test points with stored sky visibility from 0.10 that the trees "
			           "take below a tenth of it: %u (rays with the trees: %s; the other lit test points' rays: %s); "
			           "inside geometry with the trees: %u covered (open without them), %u inside without them too; of "
			           "them with stored sky visibility from 0.10: %u",
			           collapsed, a, b, covered, hidden, hidden_lit);
			add();
			for (const xr_string& l : lines_collapsed)
				m_shade_check_log.push_back(l);
			if (!lines_hidden.empty())
			{
				xr_strcpy(line, "*     inside geometry with the trees:");
				add();
				for (const xr_string& l : lines_hidden)
					m_shade_check_log.push_back(l);
			}
		}

		const float noise_p50 = noise.empty() ? 0.f : percentile(noise, .5f);
		xr_sprintf(line, "*   tree shade check (validation): %u test records (%u inside geometry without the trees too, "
		           "left out; %u covered by them, reference none) of the %u not baked by the flood in its tested cells "
		           "and the %u in the untested cells next to them; reference: the record's stored light times its own "
		           "light with the trees against without (median standard error %.4f); error: relative change of the "
		           "written hemi against the reference's, the largest of night and the daylight hours (sun bounce "
		           "weight %.1f); |e| as p50 / p90 / p99",
		           n, hidden, covered, u32(std::count(check_class.begin(), check_class.end(), u8(SHADE_CHECK_TESTED))),
		           pool_past, noise_p50, SHADE_DAY_WEIGHT);
		add();
		string512 text;
		for (u32 b = 0; b < SHADE_CHECK_BINS; ++b)
		{
			const u32 tested = u32(by_bin[RULE_FACTOR][b].size());
			if (b < SHADE_CHECK_BINS - 1)
				xr_sprintf(line, "*     stored sky visibility < %.2f: %u of %u (%u without a grid entry)", SHADE_CHECK_EDGES[b],
				           tested, pool_size[b], no_entry[b]);
			else
				xr_sprintf(line, "*     stored sky visibility from %.2f: %u of %u (%u without a grid entry)",
				           SHADE_CHECK_EDGES[b - 1], tested, pool_size[b], no_entry[b]);
			add();
			for (u32 u = 0; u < RULES; ++u)
			{
				summary(by_bin[u][b], text, sizeof(text));
				xr_sprintf(line, "*       %s: %s", RULE_NAMES[u], text);
				if (u == RULE_DIFFERENCE)
					xr_sprintf(line, "%s; sky clamped to 0 on %u", xr_string(line).c_str(), clamped[b]);
				if (u == RULE_FACTOR && tested)
					xr_sprintf(line, "%s; night error beyond 2 standard errors of the reference %.1f%%",
					           xr_string(line).c_str(), float(beyond_noise[b]) / float(tested) * 100.f);
				add();
			}
		}
		for (u32 k = 0; k < 4; ++k)
		{
			xr_sprintf(line, "*     %s (%u):", KIND_NAMES[k], u32(by_kind[RULE_FACTOR][k].size()));
			add();
			for (u32 u = RULE_DIFFERENCE; u < RULES; ++u)
			{
				summary(by_kind[u][k], text, sizeof(text));
				xr_sprintf(line, "*       %s: %s", RULE_NAMES[u], text);
				add();
			}
		}
		for (u32 c = 0; c < 2; ++c)
		{
			xr_sprintf(line, "*     %s (%u):", c ? "in the untested cells past the flood" : "in the tested cells",
			           u32(by_class[RULE_FACTOR][c].size()));
			add();
			for (u32 u = 0; u < RULES; ++u)
			{
				summary(by_class[u][c], text, sizeof(text));
				xr_sprintf(line, "*       %s: %s", RULE_NAMES[u], text);
				add();
			}
		}
		const u32 listed = _min(u32(worst.size()), SHADE_CHECK_WORST);
		std::partial_sort(worst.begin(), worst.begin() + listed, worst.end(),
		                  [](const Worst& a, const Worst& b) { return _abs(a.error) > _abs(b.error); });
		xr_sprintf(line, "*     the %u largest errors of the factor rule (sky visibility stored / reference / factor rule / "
		           "difference rule, standard error of the reference):", u32(listed));
		add();
		for (u32 i = 0; i < listed; ++i)
		{
			const Worst& w = worst[i];
			const ShadeRecord& rec = records[w.record];
			u32 kind = 0;
			while (kind < 3 && w.record >= kind_first[kind + 1])
				kind++;
			xr_sprintf(line, "*       %+.0f%% %s at %.2f %.2f %.2f, normal %.2f %.2f %.2f%s: %.4f / %.4f / %.4f / %.4f, %.4f",
			           w.error * 100.f, KIND_NAMES[kind], rec.p.x, rec.p.y, rec.p.z, rec.n.x, rec.n.y, rec.n.z,
			           check_class[w.record] == SHADE_CHECK_PAST ? " (past the flood)" : "", w.sky, w.ref, w.factor,
			           w.difference, w.sigma);
			add();
		}
	}

	void Baker::BakeColour(const LightState& ls)
	{
		ColourGrid& grid = m_result.data.colour;
		grid.Clear();
		const size_t K = SUN_HOURS;
		struct Cell
		{
			Ivector3 c;
			u32 axis;
			Fvector ce, ct;
			double sky, sun;
			u32 n;
			Fvector albedo; // sum of the points' linear albedo RGB
			u32 albedo_n;
		};
		// A bake point's own albedo, linear RGB: its triangle's, or its visual's shader's; false when unknown.
		std::unordered_map<u32, u32> visual_shader;
		for (const VertexVisual& v : m_vertex_visuals)
			visual_shader.emplace(v.visual, v.shader);
		auto point_albedo = [&](u32 s, Fvector& rgb)
		{
			if (s < ls.texel_first)
			{
				const auto it = visual_shader.find(m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].visual);
				if (it == visual_shader.end() || it->second >= m_albedo.size())
					return false;
				rgb.mul(m_chroma[it->second], m_albedo[it->second]);
				return true;
			}
			const u32 tri = s < ls.collapsed_first ? m_texel_of[s - ls.texel_first].tri
			                                       : m_collapsed_of[s - ls.collapsed_first].tri;
			rgb.mul(m_tri_chroma[tri], m_tri_albedo[tri]);
			return true;
		};
		xr_vector<Cell> cells;
		std::unordered_map<u64, u32> index;
		const float inv = 1.f / COLOUR_CELL;
		u64 points = 0;
		for (u32 s = ls.brick_samples; s < ls.tree_first; ++s)
		{
			const LightRows::Row& r = ls.light.At(s);
			if (r.hidden)
				continue;
			if (s < ls.texel_first && !m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].outdoor)
				continue;
			const Ivector3 c = {iFloor(r.p.x * inv), iFloor(r.p.y * inv), iFloor(r.p.z * inv)};
			const u32 axis = ColourAxis(r.n);
			const auto it = index.emplace(colour_key(c, axis), u32(cells.size()));
			if (it.second)
				cells.push_back({c, axis, {0.f, 0.f, 0.f}, {0.f, 0.f, 0.f}, 0.0, 0.0, 0, {0.f, 0.f, 0.f}, 0});
			Cell& cell = cells[it.first->second];
			Fvector rgb;
			if (point_albedo(s, rgb))
			{
				cell.albedo.add(rgb);
				cell.albedo_n++;
			}
			const float d = r.ed;
			const Fvector& ce = r.ce;
			cell.ce.add(Fvector().set(_max(ce.x - d, 0.f), _max(ce.y - d, 0.f), _max(ce.z - d, 0.f)));
			cell.ct.add(r.ct);
			cell.sky += _max(r.e - d, 0.f) / PI;
			double sun = 0.0;
			for (size_t k = 0; k < K; ++k)
				sun += r.t[k];
			cell.sun += sun / double(K);
			cell.n++;
			points++;
		}
		xr_vector<ColourCell> out(cells.size());
		ParallelFor(u32(cells.size()), [&](u32 i, u32)
		{
			const Cell& cell = cells[i];
			Fvector ce = {0.f, 0.f, 0.f}, ct = {0.f, 0.f, 0.f}, albedo = {0.f, 0.f, 0.f};
			double sky = 0.0, sun = 0.0;
			u32 n = 0, albedo_n = 0;
			for (int dz = -1; dz <= 1; ++dz)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const auto it = index.find(colour_key({cell.c.x + dx, cell.c.y + dy, cell.c.z + dz}, cell.axis));
						if (it == index.end())
							continue;
						const Cell& o = cells[it->second];
						ce.add(o.ce);
						ct.add(o.ct);
						sky += o.sky;
						sun += o.sun;
						n += o.n;
						albedo.add(o.albedo);
						albedo_n += o.albedo_n;
					}
			ColourCell& cc = out[i];
			cc.cell = cell.c;
			cc.axis = cell.axis;
			cc.entry.colour = PackColour(m_result.data.Scene().encoding, ce, ct);
			cc.entry.means = u32(FloatToHalf(float(sky / double(n)))) | (u32(FloatToHalf(float(sun / double(n)))) << 16);
			cc.albedo = albedo_n ? PackAlbedo(albedo.div(float(albedo_n))) : 0;
		});
		if (Cancelled())
			return;
		// Tree-type visuals (trees, and props drawn as trees such as vehicles) have no points here: the cells and axes
		// of their surfaces other than leaves without an entry get one with their own albedo and the light of the
		// entries around them (of the same axis, else of any), so the light transfer gives their surfaces pieces.
		struct TreeCell
		{
			Ivector3 c;
			u32 axis;
			Fvector albedo;
			u32 albedo_n;
		};
		xr_vector<TreeCell> tree_cells;
		std::unordered_map<u64, u32> tree_index;
		const float STEP = .5f; // metres between a triangle's points
		for (const TreeVisual& v : m_tree_visuals)
		{
			for (u32 tri = v.tri; tri < v.tri + v.tris; ++tri)
			{
				if (m_indoor[tri] || Leaf(tri))
					continue;
				const Fvector& v0 = m_verts[m_index[tri * 3]];
				Fvector e1, e2, cross;
				e1.sub(m_verts[m_index[tri * 3 + 1]], v0);
				e2.sub(m_verts[m_index[tri * 3 + 2]], v0);
				const float area = .5f * cross.crossproduct(e1, e2).magnitude();
				if (!(area > 0.f))
					continue;
				const float longest = _sqrt(_max(_max(e1.square_magnitude(), e2.square_magnitude()),
				                                 Fvector().sub(e2, e1).square_magnitude()));
				const u32 count = u32(clampr(_max(area / (STEP * STEP), longest / STEP), 0.f, 4096.f)) + 1;
				const u32 axis = ColourAxis(m_normal[tri]);
				Fvector rgb;
				rgb.mul(m_tri_chroma[tri], m_tri_albedo[tri]);
				for (u32 k = 0; k < count; ++k)
				{
					double a = 1. / 3. + double(k) * .7548776662466927, b = 1. / 3. + double(k) * .5698402909980532;
					a -= floor(a);
					b -= floor(b);
					if (a + b > 1.)
					{
						a = 1. - a;
						b = 1. - b;
					}
					Fvector p;
					p.mad(v0, e1, float(a)).mad(e2, float(b));
					const Ivector3 c = {iFloor(p.x * inv), iFloor(p.y * inv), iFloor(p.z * inv)};
					const u64 key = colour_key(c, axis);
					if (index.count(key))
						continue;
					const auto it = tree_index.emplace(key, u32(tree_cells.size()));
					if (it.second)
						tree_cells.push_back({c, axis, {0.f, 0.f, 0.f}, 0});
					TreeCell& tc = tree_cells[it.first->second];
					tc.albedo.add(rgb);
					tc.albedo_n++;
				}
			}
		}
		u32 tree_kept = 0;
		for (const TreeCell& tc : tree_cells)
		{
			Fvector ce = {0.f, 0.f, 0.f}, ct = {0.f, 0.f, 0.f};
			double sky = 0.0, sun = 0.0;
			u32 n = 0;
			for (u32 pass = 0; pass < 2 && !n; ++pass)
				for (u32 axis = 0; axis < COLOUR_AXES; ++axis)
				{
					if (!pass && axis != tc.axis)
						continue;
					for (int dz = -1; dz <= 1; ++dz)
						for (int dy = -1; dy <= 1; ++dy)
							for (int dx = -1; dx <= 1; ++dx)
							{
								const auto it = index.find(colour_key({tc.c.x + dx, tc.c.y + dy, tc.c.z + dz}, axis));
								if (it == index.end())
									continue;
								const Cell& o = cells[it->second];
								ce.add(o.ce);
								ct.add(o.ct);
								sky += o.sky;
								sun += o.sun;
								n += o.n;
							}
				}
			if (!n)
				continue;
			ColourCell cc;
			cc.cell = tc.c;
			cc.axis = tc.axis;
			cc.entry.colour = PackColour(m_result.data.Scene().encoding, ce, ct);
			cc.entry.means =
			    u32(FloatToHalf(float(sky / double(n)))) | (u32(FloatToHalf(float(sun / double(n)))) << 16);
			cc.albedo = PackAlbedo(Fvector().div(tc.albedo, float(tc.albedo_n)));
			out.push_back(cc);
			tree_kept++;
		}
		Msg("* SGI: colour grid: %u cells of tree-type visuals without an entry, %u given one from the entries "
		    "around them", u32(tree_cells.size()), tree_kept);
		u32 with_albedo = 0;
		for (const ColourCell& c : out)
			with_albedo += c.albedo ? 1 : 0;
		BuildColourGrid(COLOUR_CELL, out, grid);
		m_stats.colour_points = points;
		m_stats.colour_cells = u32(out.size());
		m_stats.colour_blocks = u32(grid.blocks.size());
		m_stats.colour_albedo = with_albedo;
		CheckColour(ls, index, out);
	}

	void Baker::CheckColour(const LightState& ls, const std::unordered_map<u64, u32>& index,
	                        const xr_vector<ColourCell>& out)
	{
		const Encoding& enc = m_result.data.Scene().encoding;
		const size_t K = SUN_HOURS;
		const float inv = 1.f / COLOUR_CELL;
		struct Entry
		{
			Fvector sky, sun;
			float bounced; // the cell's mean bounced sky visibility
		};
		xr_vector<Entry> entry(out.size());
		for (size_t i = 0; i < out.size(); ++i)
			entry[i] = {UnpackColour(enc, out[i].entry.colour, false), UnpackColour(enc, out[i].entry.colour, true),
			            HalfToFloat(u16(out[i].entry.means))};
		// c: texel i's own sky chroma, the grid's tint of its sky light, its own sun bounce chroma, the grid's; sun: it has
		// sun bounce. False when it is hidden or no grid entry is around it.
		auto compare = [&](u32 i, Fvector c[4], bool& sun) -> bool
		{
			const u32 s = ls.texel_first + i;
			const LightRows::Row& r = ls.light.At(s);
			if (r.hidden)
				return false;
			const Fvector q = {r.p.x * inv - .5f, r.p.y * inv - .5f, r.p.z * inv - .5f};
			const Ivector3 c0 = {iFloor(q.x), iFloor(q.y), iFloor(q.z)};
			const Fvector f = {q.x - float(c0.x), q.y - float(c0.y), q.z - float(c0.z)};
			Fvector sky = {0.f, 0.f, 0.f}, bounce = {0.f, 0.f, 0.f};
			float bounced = 0.f, W = 0.f;
			for (u32 k = 0; k < 3; ++k)
			{
				const float nk = (&r.n.x)[k];
				const float wa = nk * nk;
				if (wa < .01f)
					continue;
				const u32 axis = k * 2 + (nk < 0.f ? 1 : 0);
				for (u32 j = 0; j < 8; ++j)
				{
					const int ox = int(j & 1), oy = int((j >> 1) & 1), oz = int(j >> 2);
					const float w = wa * (ox ? f.x : 1.f - f.x) * (oy ? f.y : 1.f - f.y) * (oz ? f.z : 1.f - f.z);
					if (w <= 0.f)
						continue;
					const auto it = index.find(colour_key({c0.x + ox, c0.y + oy, c0.z + oz}, axis));
					if (it == index.end())
						continue;
					const Entry& e = entry[it->second];
					sky.mad(e.sky, w);
					bounce.mad(e.sun, w);
					bounced += w * e.bounced;
					W += w;
				}
			}
			if (W <= 0.f)
				return false;
			sky.div(W);
			bounce.div(W);
			bounced /= W;
			const float V = r.e / PI;
			const float share = V > bounced ? bounced / V : 1.f;
			const u32 own = PackColour(enc, r.ce, r.ct);
			c[0] = UnpackColour(enc, own, false);
			c[1].lerp(Fvector().set(1.f, 1.f, 1.f), sky, share);
			double day = 0.0;
			for (size_t h = 0; h < K; ++h)
				day += r.t[h];
			sun = day > 0.0;
			c[2] = sun ? UnpackColour(enc, own, true) : Fvector().set(1.f, 1.f, 1.f);
			c[3] = sun ? bounce : Fvector().set(1.f, 1.f, 1.f);
			return true;
		};
		auto off = [](const Fvector& a, const Fvector& b)
		{
			return _max(_abs(a.x - b.x), _max(_abs(a.y - b.y), _abs(a.z - b.z)));
		};
		const u32 texels = ls.collapsed_first - ls.texel_first;
		xr_vector<float> off_sky(texels, -1.f), off_sun(texels, -1.f);
		// By block of the light rows, loaded before the threads read them.
		for (u32 first = 0; first < texels && !Cancelled();)
		{
			const u32 s = ls.texel_first + first;
			const u32 end = _min(texels, (s / LightRows::BLOCK + 1) * LightRows::BLOCK - ls.texel_first);
			ls.light.At(s);
			ParallelFor(end - first, [&](u32 k, u32)
			{
				const u32 i = first + k;
				Fvector c[4];
				bool sun;
				if (!compare(i, c, sun))
					return;
				off_sky[i] = off(c[0], c[1]);
				if (sun)
					off_sun[i] = off(c[2], c[3]);
			});
			first = end;
		}
		if (Cancelled())
			return;
		for (u32 i = 0; i < texels; ++i)
		{
			if (off_sky[i] < 0.f)
				continue;
			m_stats.colour_checked++;
			if (off_sun[i] >= 0.f)
				m_stats.colour_sun_checked++;
			for (u32 t = 0; t < 3; ++t)
			{
				m_stats.colour_off_sky[t] += off_sky[i] > COLOUR_OFF[t] ? 1 : 0;
				m_stats.colour_off_sun[t] += off_sun[i] > COLOUR_OFF[t] ? 1 : 0;
			}
			const float worst = _max(off_sky[i], off_sun[i]);
			if (worst <= COLOUR_OFF[1])
				continue;
			const LightRows::Row& r = ls.light.At(ls.texel_first + i);
			const Fvector p = r.p, n = r.n;
			const Ivector3 cell = {iFloor(p.x * inv), iFloor(p.y * inv), iFloor(p.z * inv)};
			ColourOffCell& c = m_colour_off_cells[colour_key(cell, ColourAxis(n))];
			c.count++;
			if (worst <= c.worst)
				continue;
			Fvector v[4];
			bool sun;
			compare(i, v, sun);
			c.worst = worst;
			c.p = p;
			c.n = n;
			c.own_sky = v[0];
			c.grid_sky = v[1];
			c.own_sun = v[2];
			c.grid_sun = v[3];
		}
	}

	void Baker::BakeCanopy()
	{
		CanopyGrid& grid = m_result.data.canopy;
		grid.Clear();
		if (!m_inputs.frozen)
			return;
		const ColourGrid& colour = m_inputs.frozen->colour;
		if (colour.cell <= 0.f)
			return;
		const float cell = colour.cell;
		auto key = [](const Ivector3& c)
		{
			return (u64(u32(c.x) & 0x1FFFFF) << 42) | (u64(u32(c.y) & 0x1FFFFF) << 21) | u64(u32(c.z) & 0x1FFFFF);
		};
		xr_vector<ColourCell> colour_cells;
		ColourCells(colour, colour_cells);
		xr_vector<Ivector3> wanted;
		std::unordered_set<u64> seen;
		for (const ColourCell& c : colour_cells)
			for (int k = 0; k <= int(CANOPY_ABOVE); ++k)
			{
				const Ivector3 a = {c.cell.x, c.cell.y + k, c.cell.z};
				if (seen.insert(key(a)).second)
					wanted.push_back(a);
			}

		// Directions spread evenly over the upper hemisphere (uniform in height, golden angle around).
		Fvector dirs[CANOPY_RAYS];
		for (u32 i = 0; i < CANOPY_RAYS; ++i)
		{
			const float y = (float(i) + .5f) / float(CANOPY_RAYS);
			const float r = _sqrt(_max(1.f - y * y, 0.f));
			const float phi = float(i) * 2.39996323f;
			dirs[i].set(r * _cos(phi), y, r * _sin(phi));
		}

		xr_vector<ThreadStats> stats(Threads());
		xr_vector<u32> entries(wanted.size(), 0);
		xr_vector<u8> state(wanted.size(), 0); // 0 enclosed, 1 open, 2 shaded
		ParallelFor(u32(wanted.size()), [&](u32 i, u32 thread)
		{
			ThreadStats& ts = stats[thread];
			const Ivector3& c = wanted[i];
			const Fvector p = {(float(c.x) + .5f) * cell, (float(c.y) + .5f) * cell, (float(c.z) + .5f) * cell};
			// Least squares of T = a + b y + c x + e z over the free directions.
			double M[4][5] = {};
			u32 free = 0;
			float mean = 0.f;
			for (const Fvector& d : dirs)
			{
				float T = 1.f;
				bool blocked = false;
				Fvector o = p;
				float travelled = 0.f;
				u32 layer = 0;
				for (; layer < MAX_ALPHA_LAYERS && travelled < m_ray_range && T > CANOPY_DARK; ++layer)
				{
					RayTree::Hit r;
					if (!Nearest(o, d, m_ray_range - travelled, ts, r))
						break;
					const u32 tri = HitTri(ts, r.tri);
					if (Opaque(tri, r.u, r.v))
					{
						if (!Leaf(tri))
						{
							blocked = true;
							break;
						}
						T *= m_inputs.leaf_pass;
					}
					const float step = r.t + ALPHA_STEP;
					o.mad(d, step);
					travelled += step;
				}
				if (blocked || layer == MAX_ALPHA_LAYERS)
					continue;
				if (T <= CANOPY_DARK)
					T = 0.f;
				const double row[4] = {1.0, d.y, d.x, d.z};
				for (u32 a = 0; a < 4; ++a)
				{
					for (u32 b = 0; b < 4; ++b)
						M[a][b] += row[a] * row[b];
					M[a][4] += row[a] * T;
				}
				free++;
				mean += T;
			}
			if (free < CANOPY_MIN_FREE)
				return;
			mean /= float(free);
			float t[4] = {mean, 0.f, 0.f, 0.f};
			// Gaussian elimination with partial pivoting; a near-singular system keeps the mean alone.
			bool solved = true;
			for (u32 col = 0; col < 4 && solved; ++col)
			{
				u32 pivot = col;
				for (u32 row = col + 1; row < 4; ++row)
					if (std::abs(M[row][col]) > std::abs(M[pivot][col]))
						pivot = row;
				if (std::abs(M[pivot][col]) < 1e-6)
				{
					solved = false;
					break;
				}
				for (u32 k = 0; k < 5; ++k)
					std::swap(M[col][k], M[pivot][k]);
				for (u32 row = 0; row < 4; ++row)
				{
					if (row == col)
						continue;
					const double f = M[row][col] / M[col][col];
					for (u32 k = col; k < 5; ++k)
						M[row][k] -= f * M[col][k];
				}
			}
			if (solved)
				for (u32 k = 0; k < 4; ++k)
					t[k] = float(M[k][4] / M[k][k]);
			entries[i] = PackCanopy(t);
			state[i] = mean < CANOPY_SHADED ? 2 : 1;
		});
		if (Cancelled())
			return;
		xr_vector<CanopyCell> cells;
		u32 enclosed = 0, shaded = 0;
		for (u32 i = 0; i < wanted.size(); ++i)
		{
			if (!state[i])
			{
				enclosed++;
				continue;
			}
			shaded += state[i] == 2 ? 1 : 0;
			cells.push_back({wanted[i], entries[i]});
		}
		BuildCanopyGrid(cell, cells, grid);
		for (const ThreadStats& ts : stats)
			m_stats.canopy_rays += ts.rays;
		m_stats.canopy_cells = u32(cells.size());
		m_stats.canopy_enclosed = enclosed;
		m_stats.canopy_shaded = shaded;
	}

	void Baker::AddLightStats(const LightState& ls)
	{
		const auto& thread_stats = ls.thread_stats;

		for (const ThreadStats& ts : thread_stats)
		{
			m_stats.rays_light += ts.rays;
			m_stats.alpha_passes += ts.alpha_passes;
			m_stats.leaf_passes += ts.leaf_passes;
			m_stats.tree_skips += ts.tree_skips;
			m_stats.shade_retraced += ts.shade_retraced;
			m_stats.hits_sampled += ts.hits_sampled;
			m_stats.hits_texel += ts.hits_texel;
			m_stats.hits_vertex += ts.hits_vertex;
			m_stats.hits_mesh += ts.hits_mesh;
			m_stats.hits_zone += ts.hits_zone;
			m_stats.hits_frozen += ts.hits_frozen;
			m_stats.hits_back_opaque += ts.hits_back_opaque;
			m_stats.hits_back_twin += ts.hits_back_twin;
			m_stats.hits_fallback += ts.hits_fallback;
			m_stats.coarse_rays += ts.coarse_rays;
			m_stats.coarse_hits += ts.coarse_hits;
			m_stats.exposures += ts.exposures;
			m_stats.sun_shares += ts.sun_shares;
			m_stats.rays_sun += ts.sun_rays;
			m_stats.clk_light += ts.light_clk;
			m_stats.clk_light_query += ts.light_query_clk;
			m_stats.light_queries += ts.light_queries;
			m_stats.window_sample_passes += ts.window_sample_passes;
			m_stats.window_entries += ts.window_entries;
			m_stats.windows_dropped += ts.windows_dropped;
			m_stats.window_rays += ts.window_rays;
			m_stats.window_sky += ts.window_sky;
			m_stats.other_rays += ts.other_rays;
			m_stats.other_sky += ts.other_sky;
			for (u32 i = 0; i < 2; ++i)
			{
				m_stats.spike_lit[i] += ts.spike_lit[i];
				for (u32 k = 0; k < 3; ++k)
					m_stats.spike_share[i][k] += ts.spike_share[i][k];
			}
		}
	}

	void Baker::LightOpenings()
	{
		CTimerBase timer;
		timer.Start();
		LightState ls;
		IndexBakePoints(ls);
		IndexFrozen(ls);
		AllocateLight(ls);
		LightPasses(ls, timer);
		AddLightStats(ls);
	}

	bool Baker::BakeLight()
	{
		SetStage("light");
		CTimerBase timer;
		timer.Start();
		LightState ls;
		IndexBakePoints(ls);
		const u32 count = ls.count;
		if (!count)
		{
			if (TreeMode())
			{
				PackTrees(ls);
				IndexFrozen(ls);
				if (!(m_inputs.shade_patches ? ShadePatches() : ShadeFlood(ls)))
					return false;
				PackShade();
				BakeCanopy();
				AddLightStats(ls);
			}
			else
			{
				PackTexels(ls);
				PackCollapsed(ls);
			}
			{
				size_t vm_free, vm_reserved, vm_committed;
				vminfo(&vm_free, &vm_reserved, &vm_committed);
				m_stats.light_committed = vm_committed;
			}
			m_stats.ms_light = timer.GetElapsed_ms();
			return !Cancelled();
		}

		IndexFrozen(ls);
		AllocateLight(ls);
		TraceSelect(ls);
		SpillPoints(ls);
		FindNeighbours(ls);
		SpillTexelOf(ls);
		if (Cancelled())
			return false;

		if (!TreeMode())
		{
			SetStage("direct sun");
			const u32 ms_sun_start = timer.GetElapsed_ms();
			DirectSun(ls, false);
			for (ThreadStats& ts : ls.thread_stats)
				ts.no_trees = false;
			m_stats.ms_light_sun = timer.GetElapsed_ms() - ms_sun_start;
			SetStage("light");
			if (Cancelled())
				return false;

			const u32 ms_windows_start = timer.GetElapsed_ms();
			AimWindows(ls);
			m_stats.ms_light_windows = timer.GetElapsed_ms() - ms_windows_start;
			if (Cancelled())
				return false;
		}

		const u32 ms_passes_start = timer.GetElapsed_ms();
		LightPasses(ls, timer);
		LoadTexelOf(ls);
		m_stats.ms_light_passes = timer.GetElapsed_ms() - ms_passes_start;
		if (Cancelled())
			return false;
		if (TreeMode())
		{
			PackTrees(ls);
			if (ls.light.Failed())
				return false;
			if (!(m_inputs.shade_patches ? ShadePatches() : ShadeFlood(ls)))
				return false;
			PackShade();
			BakeCanopy();
		}
		else
		{
			if (m_stats.samples >= (1ull << 24))
			{
				Msg("! SGI: %llu samples with the lattice zones, the renderer takes fewer than 16777216; raise "
				    "r__sgi_spacing",
				    u64(m_stats.samples));
				return false;
			}
			BakeColour(ls);
			PackBricks(ls);
			PackVertices(ls);
			PackTexels(ls);
			PackCollapsed(ls);
		}
		if (ls.light.Failed())
			return false;
		AddLightStats(ls);
		m_stats.ms_light_pack = timer.GetElapsed_ms() - ms_passes_start - m_stats.ms_light_passes;
		{
			size_t vm_free, vm_reserved, vm_committed;
			vminfo(&vm_free, &vm_reserved, &vm_committed);
			m_stats.light_committed = vm_committed;
		}
		m_stats.ms_light = timer.GetElapsed_ms();
		return true;
	}
}
