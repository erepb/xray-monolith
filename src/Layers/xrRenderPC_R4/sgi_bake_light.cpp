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
		u32 tree_first = 0; // after those: the tree bake points, up to count
		xr_vector<xr_vector<u32>> collapsed_sample; // per collapsed chart mesh and vertex: its sample
		std::unordered_map<u32, xr_vector<u64>> collapsed_tris; // source triangle -> mesh << 32 | its mesh triangles
		u32 count = 0;
		// Per lightmap with texel bake points: the sample of each texel, u32(-1) for a texel without one.
		xr_vector<xr_vector<u32>> texel_sample;
		std::unordered_map<u32, u32> vertex_sample; // m_verts index of a lit outdoor vertex -> sample
		// Per triangle: under a lattice zone brick (AppendZoneSamples), its hits read the zone's samples first.
		xr_vector<u8> zoned;
		xr_vector<u8> site_apart; // per zone site: lit apart after the detection pass (DetectZones)

		// IndexFrozen
		std::unordered_map<u64, u32> frozen_brick_index; // brick key -> frozen_bricks
		xr_vector<u32> frozen_bricks; // into m_inputs.frozen->bricks, outside the baked range
		xr_vector<u32> frozen_point_first; // per frozen_bricks entry and lattice point: its first sample in the brick
		xr_vector<const TexelMap*> frozen_texels; // per lightmap: the loaded map of that name and size, or nullptr
		xr_vector<u32> frozen_range; // per m_geom_ranges entry: the loaded outdoor vertex range of its visual, or u32(-1)
		std::unordered_map<u64, u32> frozen_colour_index; // colour block key -> m_inputs.frozen->colour.blocks
		xr_vector<u32> frozen_colour_first; // per colour block: its first entry

		// AllocateLight sizes these; LightPasses writes them every pass, DirectSun fills G, SmoothPass writes f_v
		// Per sample: irradiance at its normal under the white sky, and per stored hour the direct (G) and the bounced (T)
		// sun irradiance at its normal per unit sun irradiance. Read by the next pass through the hit lookup. The buffer a
		// pass does not write takes the smoothing's output.
		xr_vector<float> E[2], T[2];
		xr_vector<float> G;
		xr_vector<float> V;
		// Squared standard error of E and of the sun's daily sum of T from this pass's rays, for the smoothing.
		xr_vector<float> var_e, var_t;
		// Per sample: E and the daily sum of T in RGB, from the albedos' colours; only their chroma is stored.
		xr_vector<Fvector> CE[2], CT[2];
		// Per sample: the part of E straight from the sky (white), smoothed as E; SmoothPass writes f_ed.
		xr_vector<float> ED, f_ed;
		// Per sample, over its gathers so far: the sums of the part of E straight from the sky, of that part's squared
		// standard error and of its part of V (4 each), and their count. That part is the same in every pass, so each
		// gather keeps the mean of the estimates.
		xr_vector<float> sky_sum, sky_var, sky_v;
		xr_vector<u8> sky_n;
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
		};
		xr_vector<xr_vector<Spike>> spikes;
		xr_vector<float> f_v;
		Fvector sun_dir[SUN_HOURS];

		// FindNeighbours
		struct Neighbour
		{
			u32 s;
			float w;
		};
		xr_vector<xr_vector<Neighbour>> neighbours;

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
		u32 trace_hour = 0;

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
		for (const BakeSample& bs : m_tree_bake)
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

	void Baker::IndexFrozen(LightState& ls)
	{
		const Data* d = m_inputs.frozen;
		if (!d)
			return;
		for (u32 i = 0; i < d->bricks.size(); ++i)
		{
			const Brick& b = d->bricks[i];
			if (m_range.Contains(b.coord))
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
		std::unordered_map<u64, u32> by_buffer; // vertex buffer << 32 | base vertex -> range
		for (u32 r = 0; r < d->vertices.size(); ++r)
			if (d->vertices[r].outdoor && d->vertices[r].visual != u32(-1))
				by_buffer.emplace(u64(d->vertices[r].vb) << 32 | d->vertices[r].base, r);
		ls.frozen_range.assign(m_geom_ranges.size(), u32(-1));
		for (u32 g = 0; g < m_geom_ranges.size(); ++g)
		{
			const auto it = by_buffer.find(u64(m_geom_ranges[g].vb) << 32 | m_geom_ranges[g].base);
			if (it != by_buffer.end())
				ls.frozen_range[g] = it->second;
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
	}

	void Baker::AllocateLight(LightState& ls)
	{
		const u32 count = ls.count;
		auto& E = ls.E;
		auto& T = ls.T;
		auto& CE = ls.CE;
		auto& CT = ls.CT;
		auto& pilot_dirs = ls.pilot_dirs;
		auto& sun_dir = ls.sun_dir;

		const size_t K = SUN_HOURS;
		E[0].assign(count, 0.f);
		E[1].assign(count, 0.f);
		T[0].assign(size_t(count) * K, 0.f);
		T[1].assign(size_t(count) * K, 0.f);
		ls.G.assign(size_t(count) * K, 0.f);
		ls.V.assign(size_t(count) * 4, 0.f);
		ls.ED.assign(count, 0.f);
		ls.var_e.assign(count, 0.f);
		ls.var_t.assign(count, 0.f);
		ls.sky_sum.assign(count, 0.f);
		ls.sky_var.assign(count, 0.f);
		ls.sky_v.assign(size_t(count) * 4, 0.f);
		ls.sky_n.assign(count, 0);
		for (u32 i = 0; i < 2; ++i)
		{
			CE[i].assign(count, Fvector().set(0.f, 0.f, 0.f));
			CT[i].assign(count, Fvector().set(0.f, 0.f, 0.f));
		}

		const u32 passes = m_inputs.bounces + 1;
		ls.passes = passes;
		const u32 rays = _max(1u, m_inputs.rays);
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

		ls.f_v.resize(m_inputs.filter ? size_t(count) * 4 : 0);
		ls.f_ed.resize(m_inputs.filter ? count : 0);

		for (u32 k = 0; k < SUN_HOURS; ++k)
			sun_dir[k] = m_inputs.sun_known ? SunAt(float(k)) : Fvector().set(0.f, -1.f, 0.f);
	}

	void Baker::FindNeighbours(LightState& ls)
	{
		using Neighbour = LightState::Neighbour;
		xr_vector<Brick>& bricks = m_result.data.bricks;
		const u32 count = ls.count;
		const u32 brick_samples = ls.brick_samples;
		const u32 texel_first = ls.texel_first;
		const u32 threads = Threads();
		const float c = m_inputs.spacing;
		auto& brick_index = ls.brick_index;
		auto& point_first = ls.point_first;
		auto& samples = ls.samples;
		auto& sample_point = ls.sample_point;
		auto& thread_stats = ls.thread_stats;
		auto& neighbours = ls.neighbours;

		// Smoothing neighbours of each brick sample and texel bake point: samples on the same surface within the radius,
		// in sight of it, with a Gaussian weight over their distance.
		ls.neighbours.resize(m_inputs.filter ? count : 0);
		if (m_inputs.filter)
		{
			SetStage("smoothing neighbours");
			CTimerBase filter_timer;
			filter_timer.Start();
			const int R = int(m_inputs.filter);
			const float radius = float(R) * c;
			// Per thread: one point's links before they are stored at their exact size.
			xr_vector<xr_vector<Neighbour>> link_scratch(threads);
			// Adds j to out, the links of s, when it lies on s's surface within radius r and in sight of it.
			auto link = [&](u32 s, u32 j, float r, xr_vector<Neighbour>& out, ThreadStats& ts)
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
				const float sigma = r * .5f;
				out.push_back({j, expf(-d2 / (2.f * sigma * sigma))});
			};
			ParallelFor(brick_samples, [&](u32 s, u32 thread)
			{
				if (samples[s]->hidden)
					return;
				xr_vector<Neighbour>& out = link_scratch[thread];
				out.clear();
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
									link(s, j, radius, out, thread_stats[thread]);
						}
				if (!out.empty())
					neighbours[s].assign(out.begin(), out.end());
			});
			for (u32 s = 0; s < brick_samples; ++s)
				m_stats.filter_links += neighbours[s].size();

			// Texel and collapsed chart mesh vertex bake points: neighbours among both by world position, a texel's
			// within a radius of at least TEXEL_SPAN of its own texels. The tree bake points have none.
			const u32 texel_end = ls.collapsed_first;
			const u32 texel_points = texel_end - texel_first;
			const u32 outdoor_points = ls.tree_first - texel_first;
			if (outdoor_points)
			{
				std::unordered_map<u64, xr_vector<u32>> cells; // cells of the radius -> texel and mesh vertex bake points
				auto cell = [&](float v) { return iFloor(v / radius); };
				for (u32 j = texel_first; j < ls.tree_first; ++j)
				{
					const Fvector& p = samples[j]->p;
					cells[brick_key(cell(p.x), cell(p.y), cell(p.z))].push_back(j);
				}
				ParallelFor(outdoor_points, [&](u32 i, u32 thread)
				{
					const u32 s = texel_first + i;
					if (samples[s]->hidden)
						return;
					xr_vector<Neighbour>& out = link_scratch[thread];
					out.clear();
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
										link(s, j, r, out, thread_stats[thread]);
							}
					if (!out.empty())
						neighbours[s].assign(out.begin(), out.end());
				});
				m_stats.filter_texels = texel_points;
				for (u32 i = 0; i < texel_points; ++i)
				{
					const float r = _min(TEXEL_SPAN * m_texel_of[i].size, TEXEL_RADIUS_MAX);
					if (r <= radius)
						continue;
					m_stats.filter_texels_wide++;
					m_stats.filter_radius_max = _max(m_stats.filter_radius_max, r);
				}
				for (u32 s = texel_first; s < texel_end; ++s)
					m_stats.filter_texel_links += neighbours[s].size();
				m_stats.filter_collapsed = ls.tree_first - texel_end;
				for (u32 s = texel_end; s < ls.tree_first; ++s)
					m_stats.filter_collapsed_links += neighbours[s].size();
			}
			m_stats.ms_filter = filter_timer.GetElapsed_ms();
			SetStage("light");
		}
	}

	void Baker::SmoothPass(LightState& ls, u32 pass)
	{
		using Neighbour = LightState::Neighbour;
		const u32 count = ls.count;
		const size_t K = SUN_HOURS;
		auto& E = ls.E;
		auto& T = ls.T;
		auto& V = ls.V;
		auto& var_e = ls.var_e;
		auto& var_t = ls.var_t;
		auto& CE = ls.CE;
		auto& CT = ls.CT;
		auto& neighbours = ls.neighbours;
		auto& f_v = ls.f_v;
		auto& ED = ls.ED;
		auto& f_ed = ls.f_ed;

		// Averages each brick sample and texel bake point with its neighbours, each weighted down by how far their
		// estimates differ in units of the two standard errors: differences the rays' noise cannot explain are kept.
		const u32 cur = pass & 1;
		const xr_vector<float>& e = E[cur];
		const xr_vector<float>& t = T[cur];
		const xr_vector<Fvector>& ce = CE[cur];
		const xr_vector<Fvector>& ct = CT[cur];
		xr_vector<float>& out_e = E[cur ^ 1];
		xr_vector<float>& out_t = T[cur ^ 1];
		xr_vector<Fvector>& out_ce = CE[cur ^ 1];
		xr_vector<Fvector>& out_ct = CT[cur ^ 1];
		auto weight = [](float a, float b, float var_a, float var_b)
		{
			const float diff = a - b;
			const float rel = FILTER_REL * _max(_abs(a), _abs(b));
			const float spread = FILTER_K * FILTER_K * (var_a + var_b) + rel * rel + 1e-12f;
			return expf(-diff * diff / spread);
		};
		auto daily = [&](u32 s)
		{
			float sum = 0.f;
			for (size_t k = 0; k < K; ++k)
				sum += t[size_t(s) * K + k];
			return sum;
		};
		ParallelFor(count, [&](u32 s, u32)
		{
			float sum_e = e[s], sum_d = ED[s], w_sky = 1.f, w_sun = 1.f;
			Fvector sum_ce = ce[s], sum_ct = ct[s];
			float sum_t[SUN_HOURS], sum_v[4];
			for (size_t k = 0; k < K; ++k)
				sum_t[k] = t[size_t(s) * K + k];
			for (u32 k = 0; k < 4; ++k)
				sum_v[k] = V[size_t(s) * 4 + k];
			const float day_s = daily(s);
			for (const Neighbour& nb : neighbours[s])
			{
				const u32 j = nb.s;
				const float ws = nb.w * weight(e[s], e[j], var_e[s], var_e[j]);
				const float wt = nb.w * weight(day_s, daily(j), var_t[s], var_t[j]);
				sum_e += ws * e[j];
				sum_d += ws * ED[j];
				sum_ce.mad(ce[j], ws);
				sum_ct.mad(ct[j], wt);
				w_sky += ws;
				w_sun += wt;
				for (u32 k = 0; k < 4; ++k)
					sum_v[k] += ws * V[size_t(j) * 4 + k];
				for (size_t k = 0; k < K; ++k)
					sum_t[k] += wt * t[size_t(j) * K + k];
			}
			out_e[s] = sum_e / w_sky;
			f_ed[s] = sum_d / w_sky;
			out_ce[s].div(sum_ce, w_sky);
			out_ct[s].div(sum_ct, w_sun);
			for (u32 k = 0; k < 4; ++k)
				f_v[size_t(s) * 4 + k] = sum_v[k] / w_sky;
			for (size_t k = 0; k < K; ++k)
				out_t[size_t(s) * K + k] = sum_t[k] / w_sun;
		});
		// The lattice zone samples after count are not smoothed.
		const size_t total = ls.samples.size();
		f_v.resize(total * 4);
		f_ed.resize(total);
		for (size_t s = count; s < total; ++s)
		{
			out_e[s] = e[s];
			f_ed[s] = ED[s];
			out_ce[s] = ce[s];
			out_ct[s] = ct[s];
			for (u32 k = 0; k < 4; ++k)
				f_v[s * 4 + k] = V[s * 4 + k];
			for (size_t k = 0; k < K; ++k)
				out_t[s * K + k] = t[s * K + k];
		}
		E[cur].swap(E[cur ^ 1]);
		T[cur].swap(T[cur ^ 1]);
		CE[cur].swap(CE[cur ^ 1]);
		CT[cur].swap(CT[cur ^ 1]);
		V.swap(f_v);
		ED.swap(f_ed);
	}

	void Baker::DirectSun(LightState& ls, u32 first, u32 end)
	{
		const u32 brick_samples = ls.brick_samples;
		const u32 texel_first = ls.texel_first;
		const size_t K = SUN_HOURS;
		auto& samples = ls.samples;
		auto& G = ls.G;
		auto& thread_stats = ls.thread_stats;

		// Direct sun of every sample per stored hour, from SUN_STEPS directions over the hour around it, as the engine's
		// shadow maps draw it (leaves block); the light passes take it at their hits.
		if (m_inputs.sun_known)
			ParallelFor(end - first, [&](u32 j, u32 thread)
			{
				const u32 s = first + j;
				ThreadStats& ts = thread_stats[thread];
				const BakeSample& bs = *samples[s];
				// Only hits read G: the indoor vertex, collapsed chart mesh and tree bake points need none.
				if (bs.hidden || (s >= ls.collapsed_first && s < ls.count) ||
					(s >= brick_samples && s < texel_first && !m_result.data.vertices[m_vertex_of[s - brick_samples].range].outdoor))
					return;
				const u64 rays_before = ts.rays;
				for (size_t k = 0; k < K; ++k)
				{
					float sum = 0.f;
					for (u32 i = 0; i < SUN_STEPS; ++i)
					{
						const Fvector dir = SunAt(float(k) + (float(i) + .5f) / float(SUN_STEPS) - .5f);
						const float cosine = bs.n.dotproduct(dir);
						if (dir.y > 0.f && cosine > 0.f && SunVisible(bs.p, dir, ts))
							sum += cosine;
					}
					G[size_t(s) * K + k] = sum / float(SUN_STEPS);
				}
				ts.sun_rays += ts.rays - rays_before;
			});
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
					samples[s]->hidden || outdoor(s) ? 0 : FindWindows(samples[s]->p, samples[s]->n, found);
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
		auto& E = ls.E;
		auto& T = ls.T;
		auto& G = ls.G;
		auto& V = ls.V;
		auto& var_e = ls.var_e;
		auto& var_t = ls.var_t;
		auto& CE = ls.CE;
		auto& CT = ls.CT;
		auto& ED = ls.ED;
		auto& pilot_dirs = ls.pilot_dirs;
		auto& thread_stats = ls.thread_stats;
		auto& sun_dir = ls.sun_dir;
		auto& window_first = ls.window_first;
		auto& windows = ls.windows;
		auto& window_scratch = ls.window_scratch;

		const Data* frozen = m_inputs.frozen;
		const Fbox range_box = RangeBox();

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
				frozen_light(frozen->encoding, sgi_internal::sh_visibility(sky, best_n), best->sun, best->info,
				             UnpackColour(frozen->encoding, best->colour, false),
				             UnpackColour(frozen->encoding, best->colour, true), fl);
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
			const Fvector lin = LinearChroma(UnpackColour(frozen->encoding, e.colour, false));
			sky = DisplayChroma(Fvector().set(1.f + (lin.x - 1.f) * share, 1.f + (lin.y - 1.f) * share,
			                                  1.f + (lin.z - 1.f) * share));
			sun = UnpackColour(frozen->encoding, e.colour, true);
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
			if (tri == u32(-1) || m_texel_of.empty())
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
				if (range_box.contains(p))
					return false;
				const float sky = HalfToFloat(u16(it->info));
				Fvector sky_chroma, sun_chroma;
				frozen_chroma(p, UnpackNormal8(it->normal), sky, sky_chroma, sun_chroma);
				FrozenLight fl;
				frozen_light(frozen->encoding, sky, it->sun, it->info, sky_chroma, sun_chroma, fl);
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
				if (b[k] <= 0.f || i >= range.lights.size() || range_box.contains(m_verts[v]))
					continue;
				const VertexLight& l = range.lights[i];
				if (!(l.info & 0xFF))
					continue;
				FrozenLight fl;
				frozen_light(frozen->encoding, l.sky, l.sun, l.info, UnpackColour(frozen->encoding, l.colour, false),
				             UnpackColour(frozen->encoding, l.colour, true), fl);
				W += b[k];
				fn(fl, b[k]);
			}
			return W;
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
				for (size_t k = 0; k < K; ++k)
					g[k] += w * G[size_t(best) * K + k];
				if (!pass)
					return;
				const u32 prev = (pass - 1) & 1;
				e += w * E[prev][best];
				for (size_t k = 0; k < K; ++k)
					t[k] += w * T[prev][size_t(best) * K + k];
				ce.mad(CE[prev][best], w);
				ct.mad(CT[prev][best], w);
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
					if (!pass)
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
		// One sample's gather: its rays read the hits' light of pass - 1 and write buffer cur.
		auto gather = [&](u32 s, u32 thread, u32 pass, u32 cur, u32 pilot_rays, u32 main_rays,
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
				}
			} job_clock(ts);
			const BakeSample& bs = *samples[s];
			if (bs.hidden)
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
			Fvector t, b;
			make_frame(bs.n, hash_u32(s * 2654435761u + seed_pass * 668265263u), t, b);
			float e = 0.f, direct = 0.f, v[4] = {0, 0, 0, 0}, sun[SUN_HOURS];
			for (float& x : sun)
				x = 0.f;
			Fvector rgb_e = {0.f, 0.f, 0.f}, rgb_t = {0.f, 0.f, 0.f};
			float e2 = 0.f, t2 = 0.f; // sums of the squared contributions to e and to the daily sum of sun
			float d2 = 0.f, dv[4] = {0, 0, 0, 0}; // of the sky's contributions: their squares, their part of v
			// The last pass's largest single-ray parts of E and of the daily sum of T. The stored sky part of E is the
			// mean over the gathers: a sky ray adds its share of it.
			const bool spikes = pass == passes - 1;
			const float gathers_now = float(ls.sky_n[s] + 1);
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

			// weight: 1 / (probability density * ray count of the estimate). Returns the light found, for the guide;
			// hit_t: distance to the hit, flt_max when the ray escapes.
			auto shade_dir = [&](const Fvector& dir, float cosine, float weight, bool window_ray, float& hit_t)
			{
				float y[4];
				sh_eval(dir, y);
				Hit h;
				float radiance = 0.f, rho = 0.f;
				bool from_sky = false;
				// RGB radiance of the sky light and of the day's sun light along the ray
				Fvector radiance_rgb = {0.f, 0.f, 0.f}, sun_rgb = {0.f, 0.f, 0.f};
				const Fvector* fallback_chroma = nullptr; // a hit on a surface without samples: its albedo's chroma
				float sun_radiance[SUN_HOURS];
				for (float& x : sun_radiance)
					x = 0.f;
				if (window_ray)
					ts.window_rays++;
				else
					ts.other_rays++;
				hit_t = flt_max;
				u32 trace_kind = TRACE_SKY, trace_read = u32(-1);
				Fvector trace_at = {0.f, 0.f, 0.f};
				if (!Trace(bs.p, dir, ts, h))
				{
					if (dir.y <= 0.f)
						return 0.f;
					if (window_ray)
						ts.window_sky++;
					else
						ts.other_sky++;
					radiance = 1.f;
					radiance_rgb.set(1.f, 1.f, 1.f);
					from_sky = true;
				}
				else
				{
					hit_t = h.t;
					// The back of a triangle with a twin is the twin's front.
					if (m_twin[h.tri] != u32(-1) && m_normal[h.tri].dotproduct(dir) >= 0.f)
					{
						h.tri = m_twin[h.tri];
						ts.hits_back_twin++;
					}
					rho = m_albedo[m_shader[h.tri]];
					const Fvector& chroma = m_chroma[m_shader[h.tri]];
					Fvector nq = m_normal[h.tri];
					bool back = false;
					if (nq.dotproduct(dir) >= 0.f)
					{
						if (m_class[h.tri] != SHADER_AREF)
						{
							ts.hits_back_opaque++;
							return 0.f;
						}
						nq.invert();
						back = true;
					}
					Fvector q;
					q.mad(bs.p, dir, h.t);
					float eq, tq[SUN_HOURS], gq[SUN_HOURS];
					Fvector ceq, ctq;
					int source;
					trace_at = q;
					// A texel or a vertex holds the light of its front side only.
					if (lookup(back ? u32(-1) : h.tri, h.tri, q, nq, pass, ts, eq, tq, gq, ceq, ctq, source, trace_read))
					{
						trace_kind = TRACE_SAMPLES + u32(source);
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
						radiance = rho / PI * eq;
						float g_day = 0.f;
						for (size_t k = 0; k < K; ++k)
						{
							sun_radiance[k] = rho / PI * (gq[k] + tq[k]);
							g_day += gq[k];
						}
						radiance_rgb.mul(chroma, ceq).mul(rho / PI);
						sun_rgb.set(ctq.x + g_day, ctq.y + g_day, ctq.z + g_day).mul(chroma).mul(rho / PI);
					}
					else
					{
						trace_kind = TRACE_EXPOSURE;
						ts.hits_fallback++;
						radiance = rho * Exposure(h.tri, ts);
						if (m_inputs.sun_known)
							for (size_t k = 0; k < K; ++k)
							{
								const float cosine_q = nq.dotproduct(sun_dir[k]);
								if (cosine_q > 0.f && sun_dir[k].y > 0.f)
									sun_radiance[k] = rho / PI * cosine_q * SunShare(h.tri, u32(k), ts);
							}
						radiance_rgb.mul(chroma, radiance);
						fallback_chroma = &chroma;
					}
				}
				float sun_day = 0.f;
				for (size_t k = 0; k < K; ++k)
					sun_day += sun_radiance[k];
				if (fallback_chroma)
					sun_rgb.mul(*fallback_chroma, sun_day);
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
				rgb_e.mad(radiance_rgb, weight * cosine);
				rgb_t.mad(sun_rgb, weight * cosine);
				if (traced)
				{
					const float th = weight * cosine * sun_radiance[ls.trace_hour];
					if (ce > 0.f || th > 0.f)
					{
						LightState::TraceSource& src =
							(*traced)[trace_key(trace_kind, from_sky ? u16(0) : m_shader[h.tri], trace_at)];
						src.e += ce;
						src.t += th;
						src.at.add(trace_at);
						src.rays++;
						if (ce / PI + th > src.largest)
						{
							src.largest = ce / PI + th;
							src.tri = from_sky ? u32(-1) : h.tri;
							src.hit_v = rho > 0.f ? radiance / rho : 0.f;
							src.hit_t = rho > 0.f ? PI * sun_radiance[ls.trace_hour] / rho : 0.f;
							src.read = trace_read;
						}
					}
				}
				// The sun on the scale of the white sky's radiance: open ground under the sky gets pi, under the
				// sun its cosine, taken as the day's mean.
				return cosine * (radiance + PI * sun_day / float(K));
			};
			// d: direction in the sample's frame (z along its normal). Directions through a window aimed at carry
			// nothing here: the window rays cover them.
			auto shade = [&](const Fvector& d, float weight)
			{
				const Fvector dir = frame_dir(t, b, bs.n, d);
				if (window_rays && FirstWindow(bs.p, dir, sw, swn) >= 0)
					return 0.f;
				float hit_t;
				return shade_dir(dir, d.z, weight, false, hit_t);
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

			u32 rng = hash_u32(s * 747796405u + seed_pass * 2891336453u + 1u) | 1u;
			auto next = [&rng]()
			{
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				return float(rng >> 8) * (1.f / 16777216.f);
			};

			if (window_rays)
			{
				SampleWindows(bs.p, bs.n, sw, swn, win_grid, win_rounds,
				              hash_u32(s * 2246822519u + seed_pass * 3266489917u + 7u), window_scratch[thread],
				              win_reached, nullptr, [&](u32, const Fvector& dir, float weight)
				              {
					              float hit_t;
					              shade_dir(dir, dir.dotproduct(bs.n), weight, true, hit_t);
					              return hit_t;
				              });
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

			const u32 gathers = ++ls.sky_n[s];
			ls.sky_sum[s] += direct;
			ls.sky_var[s] += _max(d2 - direct * direct / n_total, 0.f);
			const float sky = ls.sky_sum[s] / float(gathers);
			const float bounced = e - direct;
			for (u32 k = 0; k < 4; ++k)
			{
				ls.sky_v[size_t(s) * 4 + k] += dv[k];
				v[k] += ls.sky_v[size_t(s) * 4 + k] / float(gathers) - dv[k];
			}
			rgb_e.add(Fvector().set(sky - direct, sky - direct, sky - direct));
			E[cur][s] = bounced + sky;
			ED[s] = sky;
			CE[cur][s] = rgb_e;
			CT[cur][s] = rgb_t;
			var_e[s] = _max(e2 - d2 - bounced * bounced / n_total, 0.f) + ls.sky_var[s] / float(gathers * gathers);
			float sun_day = 0.f;
			for (size_t k = 0; k < K; ++k)
			{
				T[cur][size_t(s) * K + k] = sun[k];
				sun_day += sun[k];
			}
			var_t[s] = _max(t2 - sun_day * sun_day / n_total, 0.f);
			if (spikes)
			{
				float sun_all = sun_day;
				for (size_t k = 0; k < K; ++k)
					sun_all += G[size_t(s) * K + k];
				const float light[2] = {E[cur][s] / PI, sun_all / float(K)};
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
						ls.spikes[thread].push_back(
							{s, i == 1, ray[i], light[i], part[i]->tri, part[i]->source, part[i]->dir});
				}
			}
			for (u32 k = 0; k < 4; ++k)
				V[size_t(s) * 4 + k] = v[k];
			m_progress_done++;
		};
		// The lattice zones after the detection pass: ZONE_RAY_FACTOR times the rays, not smoothed.
		const u32 detect_pass = _min(ZONE_DETECT_PASS, passes - 1);
		const u32 zone_rays = ls.rays * ZONE_RAY_FACTOR, zone_pilot = _max(1u, zone_rays / 4);
		xr_vector<Fvector> zone_dirs;
		uniform_hemi_dirs(zone_pilot, zone_dirs);
		u32 zone_count = 0;
		auto gather_zones = [&](u32 pass)
		{
			const u32 ms_start = timer.GetElapsed_ms();
			ParallelFor(zone_count, [&](u32 j, u32 thread)
			{
				gather(ls.zone_first + j, thread, pass, pass & 1, zone_pilot, zone_rays - zone_pilot, zone_dirs);
			});
			m_stats.ms_light_zones += timer.GetElapsed_ms() - ms_start;
		};
		SetStage("light", u64(count) * passes);
		for (u32 pass = 0; pass < passes && !Cancelled(); ++pass)
		{
			for (auto& sources : ls.trace_sources)
				sources.clear();
			ParallelFor(count, [&](u32 s, u32 thread)
			{
				gather(s, thread, pass, pass & 1, pilot_rays, main_rays, pilot_dirs);
			});
			gather_zones(pass);
			for (u32 i = 0; i < ls.trace.size(); ++i)
			{
				ls.trace_raw[i * 2] = E[pass & 1][ls.trace[i]];
				ls.trace_raw[i * 2 + 1] = T[pass & 1][size_t(ls.trace[i]) * K + ls.trace_hour];
			}
			if (m_inputs.filter && !Cancelled())
			{
				const u32 ms_smooth_start = timer.GetElapsed_ms();
				SmoothPass(ls, pass);
				m_stats.ms_light_smooth += timer.GetElapsed_ms() - ms_smooth_start;
			}
			if (!Cancelled())
				TraceReport(ls, pass);
			if (pass != detect_pass || Cancelled())
				continue;
			const u32 ms_start = timer.GetElapsed_ms();
			DetectZones(ls, pass & 1);
			SetStage("lattice zones", m_zone_bricks.size());
			PlaceZones();
			const u32 zone_first = AppendZoneSamples(ls);
			zone_count = u32(samples.size()) - zone_first;
			DirectSun(ls, zone_first, zone_first + zone_count);
			m_stats.ms_light_zones += timer.GetElapsed_ms() - ms_start;
			SetStage("light", u64(count + zone_count) * passes);
			m_progress_done += u64(count) * (pass + 1);
			// The zones catch up on the passes up to this one: catching up, pass p > 0 reads the others' light from
			// buffer (p - 1) & 1, which may hold this pass's light before its smoothing.
			for (u32 p = 0; p <= pass && !Cancelled(); ++p)
				gather_zones(p);
		}
		if (Cancelled())
			return;
		SpikeStats(ls);
		const u32 last = (passes - 1) & 1;
		if (ls.site_apart.size() == m_zone_sites.size())
			for (u32 i = 0; i < m_zone_sites.size(); ++i)
				if (!ls.site_apart[i] && SiteApart(ls, m_zone_sites[i], last))
					m_stats.zone_sites_missed++;
	}

	void Baker::SpikeStats(LightState& ls)
	{
		using Spike = LightState::Spike;
		const size_t K = SUN_HOURS;
		const u32 last = (ls.passes - 1) & 1;
		xr_vector<Spike> all;
		for (xr_vector<Spike>& list : ls.spikes)
		{
			all.insert(all.end(), list.begin(), list.end());
			xr_vector<Spike>().swap(list);
		}
		auto smoothed = [&](const Spike& sp)
		{
			if (!sp.sun)
				return ls.E[last][sp.s] / PI;
			float sum = 0.f;
			for (size_t k = 0; k < K; ++k)
				sum += ls.G[size_t(sp.s) * K + k] + ls.T[last][size_t(sp.s) * K + k];
			return sum / float(K);
		};
		for (const Spike& sp : all)
		{
			const u32 s = sp.s;
			// in SampleKind's order
			m_stats.spike_kind[s < ls.brick_samples ? 0 : s < ls.texel_first ? 1 : s < ls.collapsed_first ? 2
				: s < ls.tree_first ? 3 : s < ls.count ? 4 : 5]++;
			m_stats.spike_source[sp.tri != u32(-1) ? 3 : sp.source]++;
			m_stats.spike_smoothed += smoothed(sp) < sp.light - .5f * sp.ray ? 1 : 0;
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
			out.p = ls.samples[sp.s]->p;
			out.n = ls.samples[sp.s]->n;
			out.dir = sp.dir;
			out.kind = SampleKind(ls, sp.s);
			out.sample = sp.s;
			out.tri = sp.tri;
			out.source = sp.source;
			out.sun = sp.sun;
			out.ray = sp.ray;
			out.light = sp.light;
			out.smoothed = smoothed(sp);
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
			Msg("*   sample %u, %s, bake point %.3f %.3f %.3f, normal %.2f %.2f %.2f, %.3f m off, %u smoothing neighbours",
			    it.second, SampleKind(ls, it.second), bs.p.x, bs.p.y, bs.p.z, bs.n.x, bs.n.y, bs.n.z, it.first,
			    it.second < ls.neighbours.size() ? u32(ls.neighbours[it.second].size()) : 0u);
			ls.trace.push_back(it.second);
		}
		ls.trace_sources.resize(ls.trace.size());
		ls.trace_raw.assign(ls.trace.size() * 2, 0.f);
	}

	void Baker::TraceReport(const LightState& ls, u32 pass) const
	{
		const size_t K = SUN_HOURS;
		const u32 cur = pass & 1;
		const bool last = pass + 1 == ls.passes;
		for (u32 i = 0; i < ls.trace.size(); ++i)
		{
			const u32 s = ls.trace[i];
			Msg("* SGI trace: pass %u, sample %u: sky V %.5f, sun bounce %.5f; before the smoothing %.5f, %.5f", pass, s,
			    ls.E[cur][s] / PI, ls.T[cur][size_t(s) * K + ls.trace_hour], ls.trace_raw[i * 2] / PI,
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
				if (src.read != u32(-1))
				{
					const BakeSample& bs = *ls.samples[src.read];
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
		const size_t K = SUN_HOURS;
		const u32 passes = ls.passes;
		auto& samples = ls.samples;
		auto& E = ls.E;
		auto& T = ls.T;
		auto& V = ls.V;
		auto& CE = ls.CE;
		auto& CT = ls.CT;

		const u32 last = (passes - 1) & 1;
		double sum_e = 0.0;
		u32 lit = 0;
		Fvector sky_rgb = {0.f, 0.f, 0.f}, sun_rgb = {0.f, 0.f, 0.f};
		for (u32 i = 0; i < brick_samples; ++i)
			if (!samples[i]->hidden)
			{
				sum_e += E[last][i];
				sky_rgb.add(CE[last][i]);
				sun_rgb.add(CT[last][i]);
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
				const float* v = &V[size_t(s) * 4];
				sample.light[0] = pack_half2(v[0], v[1]);
				sample.light[1] = pack_half2(v[2], v[3]);
				PackSun(m_result.data.encoding, &T[last][size_t(s) * K], sample.sun, sample.info);
				sample.colour = PackColour(m_result.data.encoding, CE[last][s], CT[last][s]);
				s++;
			}
		}
	}

	bool Baker::SiteApart(const LightState& ls, const ZoneSite& z, u32 buf) const
	{
		const size_t K = SUN_HOURS;
		const u32 ends[2] = {z.a, z.b};
		float sky[2], sun[2];
		for (u32 e = 0; e < 2; ++e)
		{
			const u32 s = (z.mesh ? ls.collapsed_first : ls.texel_first) + ends[e];
			sky[e] = ls.E[buf][s] / PI;
			sun[e] = 0.f;
			for (size_t k = 0; k < K; ++k)
				sun[e] += ls.T[buf][size_t(s) * K + k];
			sun[e] /= float(K);
		}
		return LightApart(sky[0], sky[1]) || LightApart(sun[0], sun[1]);
	}

	void Baker::DetectZones(LightState& ls, u32 buf)
	{
		m_zone_bricks.clear();
		ls.site_apart.assign(m_zone_sites.size(), 0);
		const float c = m_inputs.spacing;
		// Per site lit apart: the lattice points within ZONE_REACH of its size and a spacing of its bake points, over the
		// triangles under them.
		std::unordered_map<u64, u32> brick_of; // brick key -> m_zone_bricks
		xr_vector<u32> stamp; // per m_zone_bricks entry: the last site that touched it
		xr_vector<u32> site_bricks;
		u32 site = 0;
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
						if (!m_range.Contains(q))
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
		for (u32 i = 0; i < m_zone_sites.size(); ++i)
		{
			const ZoneSite& z = m_zone_sites[i];
			if (!SiteApart(ls, z, buf))
				continue;
			ls.site_apart[i] = 1;
			m_stats.zone_sites_apart++;
			around(z.mesh ? m_collapsed_bake[z.a].p : m_texel_bake[z.a].p, z.size);
			around(z.mesh ? m_collapsed_bake[z.b].p : m_texel_bake[z.b].p, z.size);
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
		const size_t n = ls.samples.size(), K = SUN_HOURS;
		for (u32 i = 0; i < 2; ++i)
		{
			ls.E[i].resize(n, 0.f);
			ls.T[i].resize(n * K, 0.f);
			ls.CE[i].resize(n, Fvector().set(0.f, 0.f, 0.f));
			ls.CT[i].resize(n, Fvector().set(0.f, 0.f, 0.f));
		}
		ls.G.resize(n * K, 0.f);
		ls.V.resize(n * 4, 0.f);
		ls.ED.resize(n, 0.f);
		ls.var_e.resize(n, 0.f);
		ls.var_t.resize(n, 0.f);
		ls.sky_sum.resize(n, 0.f);
		ls.sky_var.resize(n, 0.f);
		ls.sky_v.resize(n * 4, 0.f);
		ls.sky_n.resize(n, 0);
		if (ls.aim)
			ls.window_first.resize(n + 1, ls.window_first[ls.count]);
		return first;
	}

	void Baker::PackVertices(const LightState& ls)
	{
		const u32 brick_samples = ls.brick_samples;
		const size_t K = SUN_HOURS;
		const u32 last = (ls.passes - 1) & 1;
		auto& samples = ls.samples;
		auto& E = ls.E;
		auto& T = ls.T;
		auto& CE = ls.CE;
		auto& CT = ls.CT;

		// Vertex-lit visuals: per vertex the sky visibility at its normal and the sun hours. Indoor: a
		// vertex inside geometry takes its visual's mean, a visual with none lit is left out (vanilla). Outdoor: vertices
		// outside the box or inside geometry keep vanilla, and the range stays for Merge.
		xr_vector<VertexRange> lit_ranges;
		xr_vector<xr_vector<u8>> lit_evaluated; // parallel to lit_ranges
		auto sky_at = [&](u32 j) { return E[last][j] / PI; }; // irradiance at the vertex normal, / pi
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
					VertexLight& l = range.lights[vb.index];
					l.sky = sky_at(j);
					l.info = INFO_SHARE_BAKED;
					PackSun(m_result.data.encoding, &T[last][size_t(j) * K], l.sun, l.info);
					l.colour = PackColour(m_result.data.encoding, CE[last][j], CT[last][j]);
				}
				lit_ranges.push_back(std::move(range));
				lit_evaluated.push_back(std::move(m_result.vertex_evaluated[r]));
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
				lit_vertices++;
				mean_sky += sky_at(j);
				for (size_t k = 0; k < K; ++k)
					mean_sun[k] += T[last][size_t(j) * K + k];
				mean_ce.add(CE[last][j]);
				mean_ct.add(CT[last][j]);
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
					PackSun(m_result.data.encoding, mean_sun, l.sun, l.info);
					l.colour = PackColour(m_result.data.encoding, mean_ce, mean_ct);
					l.info |= INFO_HIDDEN;
					continue;
				}
				l.sky = sky_at(j);
				PackSun(m_result.data.encoding, &T[last][size_t(j) * K], l.sun, l.info);
				l.colour = PackColour(m_result.data.encoding, CE[last][j], CT[last][j]);
			}
			lit_ranges.push_back(std::move(range));
			lit_evaluated.push_back(std::move(m_result.vertex_evaluated[r]));
		}
		m_result.data.vertices.swap(lit_ranges);
		m_result.vertex_evaluated.swap(lit_evaluated);
	}

	void Baker::PackTexels(const LightState& ls)
	{
		const u32 texel_first = ls.texel_first;
		const size_t K = SUN_HOURS;
		const u32 last = (ls.passes - 1) & 1;
		auto& E = ls.E;
		auto& T = ls.T;

		// Outdoor lightmap texels: the sky visibility at the triangle normal and the sun hours of the bake side (a split
		// texel's two sides are a lattice zone site: lit apart, its zone carries the far side).
		for (u32 i = 0; i < m_texel_far_first; ++i)
		{
			const u32 j = texel_first + i;
			const TexelBake& tb = m_texel_of[i];
			float sky = E[last][j] / PI; // irradiance at the texel's normal, / pi, as for vertices
			float hours[SUN_HOURS];
			for (size_t h = 0; h < K; ++h)
				hours[h] = T[last][size_t(j) * K + h];
			TexelLight l;
			l.texel = tb.texel;
			const BakeSample& bs = m_texel_bake[i];
			Fvector surface;
			surface.mad(bs.p, bs.n, -BAKE_LIFT);
			PackPoint(m_result.data.texels[tb.map].bounds, surface, l.point);
			l.normal = PackNormal8(bs.n);
			l.info = (pack_half2(sky, 0.f) & 0xFFFFu) | (INFO_SHARE_BAKED << 16);
			PackSun(m_result.data.encoding, hours, l.sun, l.info);
			m_result.data.texels[tb.map].texels.push_back(l);
		}
		// Texels with every candidate inside geometry take a baked neighbour's light, edge neighbours first, grown pass by
		// pass.
		for (u32 map = 0; map < m_result.data.texels.size(); ++map)
		{
			TexelMap& m = m_result.data.texels[map];
			xr_vector<u32> pending;
			for (const std::pair<u32, u32>& h : m_texel_hidden)
				if (h.first == map)
					pending.push_back(h.second);
			if (pending.empty())
				continue;
			std::unordered_map<u32, u32> known; // texel -> m.texels
			for (u32 i = 0; i < m.texels.size(); ++i)
				known.emplace(m.texels[i].texel, i);
			FillTexels(
			    m.width, m.height, pending,
			    [&](u32 texel)
			    {
				    const auto it = known.find(texel);
				    return it == known.end() ? u32(-1) : it->second;
			    },
			    [&](u32 texel, u32 source)
			    {
				    TexelLight l = m.texels[source];
				    l.texel = texel;
				    known.emplace(texel, u32(m.texels.size()));
				    m.texels.push_back(l);
				    m_stats.texels_filled++;
			    });
			m_stats.texels_hidden += pending.size();
			std::sort(pending.begin(), pending.end());
			xr_vector<u32>& evaluated = m_result.texel_evaluated[map];
			xr_vector<u32> decided;
			std::set_difference(evaluated.begin(), evaluated.end(), pending.begin(), pending.end(),
			                    std::back_inserter(decided));
			evaluated.swap(decided);
		}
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
		const size_t K = SUN_HOURS;
		const u32 last = (ls.passes - 1) & 1;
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
			const u32 j = ls.collapsed_first + i;
			VertexLight& l = meshes[cb.mesh].lights[cb.index];
			l.sky = ls.E[last][j] / PI;
			l.info = INFO_SHARE_BAKED;
			PackSun(m_result.data.encoding, &ls.T[last][size_t(j) * K], l.sun, l.info);
			l.colour = PackColour(m_result.data.encoding, ls.CE[last][j], ls.CT[last][j]);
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
		const u32 last = (ls.passes - 1) & 1;
		xr_vector<TreeLight>& out = m_result.data.trees;
		out.clear();
		for (u32 first = 0; first < m_tree_of.size();)
		{
			const u32 tree = m_tree_of[first].tree;
			u32 end = first;
			while (end < m_tree_of.size() && m_tree_of[end].tree == tree)
				end++;
			const TreeVisual& v = m_tree_visuals[tree];
			const u32 n = end - first;
			const u32 groups = _min(n, TREE_BINS);
			TreeLight light;
			light.key = m_inputs.tree_keys[v.visual];
			light.visual = v.visual;
			for (u32 g = 0; g < groups; ++g)
			{
				float hemi = 0.f, sky = 0.f, sun[SUN_HOURS];
				for (float& x : sun)
					x = 0.f;
				u32 lit = 0;
				for (u32 i = first + g * n / groups; i < first + (g + 1) * n / groups; ++i)
				{
					const u32 j = ls.tree_first + i;
					if (ls.samples[j]->hidden)
					{
						m_stats.tree_points_hidden++;
						continue;
					}
					lit++;
					hemi += float(m_tree_hemi[v.vertex + m_tree_of[i].index]) / 255.f;
					sky += ls.E[last][j] / PI;
					for (size_t k = 0; k < K; ++k)
						sun[k] += ls.T[last][size_t(j) * K + k];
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
				PackSun(m_result.data.encoding, sun, b.sun, b.info);
				light.bins.push_back(b);
			}
			if (light.bins.empty())
				m_stats.tree_visuals_hidden++;
			else
				out.push_back(std::move(light));
			first = end;
		}
		std::sort(out.begin(), out.end(), [](const TreeLight& a, const TreeLight& b) { return a.key < b.key; });
	}

	void Baker::BakeColour(const LightState& ls)
	{
		ColourGrid& grid = m_result.data.colour;
		grid.Clear();
		const size_t K = SUN_HOURS;
		const u32 last = (ls.passes - 1) & 1;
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
		// A bake point's own albedo, linear RGB, from its triangle's or visual's shader.
		std::unordered_map<u32, u32> visual_shader;
		for (const VertexVisual& v : m_vertex_visuals)
			visual_shader.emplace(v.visual, v.shader);
		auto point_shader = [&](u32 s) -> int
		{
			if (s < ls.texel_first)
			{
				const auto it = visual_shader.find(m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].visual);
				return it == visual_shader.end() ? -1 : int(it->second);
			}
			if (s < ls.collapsed_first)
				return int(m_shader[m_texel_of[s - ls.texel_first].tri]);
			return int(m_shader[m_collapsed_of[s - ls.collapsed_first].tri]);
		};
		auto key = [](const Ivector3& c, u32 axis)
		{
			return (u64(u32(c.x) & 0xFFFFF) << 43) | (u64(u32(c.y) & 0xFFFFF) << 23) | (u64(u32(c.z) & 0xFFFFF) << 3) |
				u64(axis);
		};
		xr_vector<Cell> cells;
		std::unordered_map<u64, u32> index;
		const float inv = 1.f / COLOUR_CELL;
		u64 points = 0;
		for (u32 s = ls.brick_samples; s < ls.tree_first; ++s)
		{
			const BakeSample& bs = *ls.samples[s];
			if (bs.hidden)
				continue;
			if (s < ls.texel_first && !m_result.data.vertices[m_vertex_of[s - ls.brick_samples].range].outdoor)
				continue;
			const Ivector3 c = {iFloor(bs.p.x * inv), iFloor(bs.p.y * inv), iFloor(bs.p.z * inv)};
			const u32 axis = ColourAxis(bs.n);
			const auto it = index.emplace(key(c, axis), u32(cells.size()));
			if (it.second)
				cells.push_back({c, axis, {0.f, 0.f, 0.f}, {0.f, 0.f, 0.f}, 0.0, 0.0, 0, {0.f, 0.f, 0.f}, 0});
			Cell& cell = cells[it.first->second];
			const int shader = point_shader(s);
			if (shader >= 0 && u32(shader) < m_albedo.size())
			{
				cell.albedo.mad(m_chroma[shader], m_albedo[shader]);
				cell.albedo_n++;
			}
			const float d = ls.ED[s];
			const Fvector& ce = ls.CE[last][s];
			cell.ce.add(Fvector().set(_max(ce.x - d, 0.f), _max(ce.y - d, 0.f), _max(ce.z - d, 0.f)));
			cell.ct.add(ls.CT[last][s]);
			cell.sky += _max(ls.E[last][s] - d, 0.f) / PI;
			double sun = 0.0;
			for (size_t k = 0; k < K; ++k)
				sun += ls.T[last][size_t(s) * K + k];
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
						const auto it = index.find(key({cell.c.x + dx, cell.c.y + dy, cell.c.z + dz}, cell.axis));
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
			cc.entry.colour = PackColour(m_result.data.encoding, ce, ct);
			cc.entry.means = u32(FloatToHalf(float(sky / double(n)))) | (u32(FloatToHalf(float(sun / double(n)))) << 16);
			cc.albedo = albedo_n ? PackAlbedo(albedo.div(float(albedo_n))) : 0;
		});
		if (Cancelled())
			return;
		u32 with_albedo = 0;
		for (const ColourCell& c : out)
			with_albedo += c.albedo ? 1 : 0;
		BuildColourGrid(COLOUR_CELL, out, grid);
		m_stats.colour_points = points;
		m_stats.colour_cells = u32(out.size());
		m_stats.colour_blocks = u32(grid.blocks.size());
		m_stats.colour_albedo = with_albedo;
	}

	void Baker::BakeCanopy()
	{
		CanopyGrid& grid = m_result.data.canopy;
		grid.Clear();
		const ColourGrid& colour = m_result.data.colour;
		if (colour.cell <= 0.f)
			return;
		const float cell = colour.cell;
		auto key = [](const Ivector3& c)
		{
			return (u64(u32(c.x) & 0x1FFFFF) << 42) | (u64(u32(c.y) & 0x1FFFFF) << 21) | u64(u32(c.z) & 0x1FFFFF);
		};
		const Fbox range = RangeBox();
		xr_vector<ColourCell> colour_cells;
		ColourCells(colour, colour_cells);
		xr_vector<Ivector3> wanted;
		std::unordered_set<u64> seen;
		for (const ColourCell& c : colour_cells)
			for (int k = 0; k <= int(CANOPY_ABOVE); ++k)
			{
				const Ivector3 a = {c.cell.x, c.cell.y + k, c.cell.z};
				const Fvector p = {(float(a.x) + .5f) * cell, (float(a.y) + .5f) * cell, (float(a.z) + .5f) * cell};
				if (range.contains(p) && seen.insert(key(a)).second)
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
					const u32 tri = m_model_tri[r.tri];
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
			m_stats.hits_sampled += ts.hits_sampled;
			m_stats.hits_texel += ts.hits_texel;
			m_stats.hits_vertex += ts.hits_vertex;
			m_stats.hits_mesh += ts.hits_mesh;
			m_stats.hits_zone += ts.hits_zone;
			m_stats.hits_frozen += ts.hits_frozen;
			m_stats.hits_back_opaque += ts.hits_back_opaque;
			m_stats.hits_back_twin += ts.hits_back_twin;
			m_stats.hits_fallback += ts.hits_fallback;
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
			PackTexels(ls);
			PackCollapsed(ls);
			PackTrees(ls);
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
		FindNeighbours(ls);
		if (Cancelled())
			return false;
		TraceSelect(ls);

		SetStage("direct sun");
		const u32 ms_sun_start = timer.GetElapsed_ms();
		DirectSun(ls, 0, count);
		m_stats.ms_light_sun = timer.GetElapsed_ms() - ms_sun_start;
		SetStage("light");
		if (Cancelled())
			return false;

		const u32 ms_windows_start = timer.GetElapsed_ms();
		AimWindows(ls);
		m_stats.ms_light_windows = timer.GetElapsed_ms() - ms_windows_start;
		if (Cancelled())
			return false;

		const u32 ms_passes_start = timer.GetElapsed_ms();
		LightPasses(ls, timer);
		m_stats.ms_light_passes = timer.GetElapsed_ms() - ms_passes_start;
		if (Cancelled())
			return false;
		if (m_stats.samples >= (1ull << 24))
		{
			Msg("! SGI: %llu samples with the lattice zones, the renderer takes fewer than 16777216; raise r__sgi_spacing",
			    u64(m_stats.samples));
			return false;
		}

		BakeColour(ls);
		BakeCanopy();
		PackBricks(ls);
		PackVertices(ls);
		PackTexels(ls);
		PackCollapsed(ls);
		PackTrees(ls);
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
