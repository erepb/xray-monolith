#include "stdafx.h"
#include "sgi_bake_internal.h"
#include "sgi_internal.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace sgi
{
	namespace
	{
		const u32 PATCH_STRATA = 8; // per side: PATCH_STRATA^2 strata of equal share of the cosine-weighted hemisphere
		const u32 PATCH_RAYS = PATCH_STRATA * PATCH_STRATA; // the first rays of a patch, one per stratum
		const u32 PATCH_TOPUP = 192; // more rays for a patch the trees change
		const u32 PATCH_TOPUP_DIM = 960; // more rays for a dim patch
		const u32 PATCH_TOPUP_INDOOR = 4032; // and for an indoor one
		const u32 SOLVE_CHUNK = 4096; // patches a thread takes at a time in the passes over all of them
		const u32 PATCH_POINTS = 4; // origins a patch's rays leave from in turn
		const u32 SLOT_RAYS = PATCH_RAYS / PATCH_POINTS; // first rays per origin
		const u32 PATCH_CANDIDATES = 6; // record points a patch keeps to find its origins among
		const u32 PATCH_CHANGED = 4; // topped up from this many first rays that differ with the trees
		const float PATCH_DIM = .1f; // and under this mean stored sky visibility
		const float PATCH_GUIDE_FLOOR = .25f; // share of the mean stratum's light every stratum's top-up share starts from
		const float PATCH_RATIO_EDGE = .25f; // sky: neighbours whose own with / without ratios differ by more are not pooled
		const float PATCH_EDGE = 2.f; // pooled neighbours: mean stored sky visibility within this factor
		const float PATCH_FLOOR = 1e-5f; // pooled light without the trees under this: no factor
		// A patch whose rays see, without the trees, under PATCH_BURIED_SHARE of its records' mean stored sky visibility
		// less PATCH_BURIED_MARGIN is not at the points its records were lit from: its rays are not used.
		const float PATCH_BURIED_SHARE = 1.f / 3.f;
		const float PATCH_BURIED_MARGIN = .03f;
		const float PATCH_FACTOR_MAX = 1.f; // the stored factors' ceiling
		// A patch stores a sun bounce factor per hour when one of them moves the hemi of its darkest record, lit by
		// the patch's mean sun bounce of that hour (weight PATCH_HOUR_WEIGHT), by more than this many bytes from what
		// the day's factor gives; the others store the day's for every hour.
		const float PATCH_HOUR_BYTES = .25f;
		const float PATCH_HOUR_WEIGHT = 3.f;
		// A finer indoor patch's factor of an hour leans on its patch's by this share of its records' sun bounce
		// against the bounce its own rays find without the trees.
		const float PATCH_CHILD_PRIOR = .1f;
		const u32 PATCH_FILL_STEPS = 3; // a patch without rays looks this many cells out for patches with rays
		const u32 SKY_EVALUATIONS = 16; // of every patch's sky factor from the others'
		const u32 SUN_EVALUATIONS = 8; // the same of the sun bounce factors, per stored hour
		const u32 PATCH_SUN_STEPS = 16; // sun directions per stored hour a patch's direct sun is taken from
		const u32 PATCH_SUN_STEPS_INDOOR = 64; // those of an indoor patch
		const u32 SUN_POINTS = 16; // record points an indoor patch's direct sun is taken at
		const u32 AREA_TRIS = 4; // triangles an area's exposure and direct sun are taken from
		const u32 AREA_RAYS = 16; // exposure rays per such triangle
		const u64 CLASS_INDOOR = u64(1) << 63;
		// A patch of the finer level: its cell coordinates count cells of half SHADE_CELL. No ray ends on one and none
		// is pooled; it takes the patches its rays end on as the others solved them.
		const u64 CLASS_CHILD = u64(1) << 60;
		// An outdoor patch gets finer patches when the first estimate of its sky factor (the parts no patch's light
		// enters) is under PATCH_FINE_RATIO and leaves its mean sky visibility under PATCH_FINE_BELOW.
		const float PATCH_FINE_BELOW = .3f;
		const float PATCH_FINE_RATIO = .9f;
		const u64 AREA_TREE = u64(1) << 62;

		// A link's target: bits 0-27 a patch or, with LINK_AREA, an area; LINK_FLAG: the patch was hit on a triangle that
		// bounces no direct sun (a collapsed chart's), the area from behind; LINK_WITH, LINK_BARE: the ray ends there
		// with the trees, without them.
		const u32 LINK_INDEX = (1u << 28) - 1;
		const u32 LINK_AREA = 1u << 28;
		const u32 LINK_FLAG = 1u << 29;
		const u32 LINK_WITH = 1u << 30;
		const u32 LINK_BARE = 1u << 31;

		// The order a patch's candidate points, ascending by their records' stored sky visibility, are tried in.
		const u8 CANDIDATE_ORDER[PATCH_CANDIDATES + 1][PATCH_CANDIDATES] = {
		    {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}, {0, 1, 0, 0, 0, 0}, {1, 0, 2, 0, 0, 0},
		    {1, 2, 0, 3, 0, 0}, {2, 0, 4, 1, 3, 0}, {1, 4, 2, 5, 0, 3}};

		Ivector3 shade_cell(const Fvector& p)
		{
			return Ivector3{iFloor(p.x / SHADE_CELL), iFloor(p.y / SHADE_CELL), iFloor(p.z / SHADE_CELL)};
		}

		// A patch: a SHADE_CELL cell, a normal axis (ColourAxis) and the class of its records (indoor or outdoor).
		// Bits 0-2 the axis, 19 bits per cell coordinate from bit 3, bit 22 and bit 41; bit 60 CLASS_CHILD, bit 61 free,
		// AREA_TREE and CLASS_INDOOR above.
		u64 patch_key(const Ivector3& c, u32 axis, bool indoor)
		{
			return (u64(u32(c.x) & 0x7FFFF) << 41) | (u64(u32(c.y) & 0x7FFFF) << 22) | (u64(u32(c.z) & 0x7FFFF) << 3) |
			       u64(axis) | (indoor ? CLASS_INDOOR : 0);
		}

		Ivector3 key_cell(u64 key)
		{
			auto coord = [&](u32 shift) { return int(s32(u32(key >> shift & 0x7FFFF) << 13) >> 13); };
			return Ivector3{coord(41), coord(22), coord(3)};
		}

		enum
		{
			END_SKY,
			END_DARK, // below the horizon
			END_BACK, // an opaque back face
			END_PATCH,
			END_TREE,
			END_FALLBACK, // a surface without records
			ENDS
		};
	}

	bool Baker::ShadePatches()
	{
		CTimerBase timer;
		timer.Start();
		m_shade_cells.clear();
		m_shade_fine_cells.clear();
		m_shade_indoor_cells.clear();
		m_shade_indoor_fine_cells.clear();
		m_shade_check_log.clear();
		const Data* d = m_inputs.frozen;
		if (!d || m_tree_visuals.empty())
			return !Cancelled();
		SetStage("tree shade");
		string1024 line;
		const u32 K = SUN_HOURS;
		const Encoding& scene = d->Scene().encoding;
		const bool sun = m_inputs.sun_known;
		// The indoor patches take factors only on a scene whose indoor records passed the trees.
		const bool indoor_lit = d->Scene().params.Find(PARAM_INDOOR_BARE) != nullptr;
		auto idle = [&](u64 key) { return (key & CLASS_INDOOR) && !indoor_lit; };

		if (!m_bare.tree)
			return !Cancelled();
		const RayModel& bare = m_bare;
		const u32 ms_model = timer.GetElapsed_ms();
		if (Cancelled())
			return false;

		// The scene's records by patch.
		struct Patch
		{
			u64 key;
			float v_sum, v_min; // of its records' stored sky visibility
			u32 n;
			u8 cands, placed, topped, valued, sun_valued, link_thread, buried;
			u32 link_first, link_count;
			// Sky visibility from its rays: without the trees, the part with them that no patch's factor scales.
			float a0, c1;
			float f, f_next;
		};
		xr_vector<Patch> patches;
		std::unordered_map<u64, u32> index;
		// The finer patches by key, into patches past the first ones; child_targets: a ray ending on an indoor patch
		// ends on its finer one there (the finer patches' own rays).
		std::unordered_map<u64, u32> child_index;
		bool child_targets = false;
		// Calls fn(point, normal, stored sky visibility, sun, info, indoor) per lit record of the scene: texels,
		// vertices (indoor by their range), collapsed chart vertices and lattice samples (indoor unless bare).
		auto for_records = [&](auto&& fn)
		{
			for (const TexelMap& m : d->texels)
				for (const TexelLight& t : m.texels)
					if ((t.info >> 16) & 0xFF)
						fn(UnpackPoint(m.bounds, t.point), UnpackNormal8(t.normal), HalfToFloat(u16(t.info)), t.sun, t.info,
						   false);
			for (const VertexRange& r : d->vertices)
				if (r.points.size() == r.lights.size())
					for (u32 i = 0; i < r.lights.size(); ++i)
						if (r.outdoor ? (r.lights[i].info & 0xFF) != 0 : !(r.lights[i].info & INFO_HIDDEN))
							fn(UnpackPoint(r.bounds, r.points[i].point), UnpackNormal8(r.points[i].normal), r.lights[i].sky,
							   r.lights[i].sun, r.lights[i].info, !r.outdoor);
			for (const CollapsedMesh& m : d->collapsed)
				if (m.normals.size() == m.positions.size() && m.lights.size() == m.positions.size())
					for (u32 i = 0; i < m.positions.size(); ++i)
						if (m.lights[i].info & 0xFF)
							fn(m.positions[i], UnpackNormal8(m.normals[i]), m.lights[i].sky, m.lights[i].sun,
							   m.lights[i].info, false);
			const float c = d->spacing;
			for (const Brick& brick : d->bricks)
			{
				const Sample* s = brick.samples.data();
				for (u32 p = 0; p < BRICK_POINTS; ++p)
					for (u32 k = 0; k < brick.counts[p]; ++k, ++s)
					{
						if (s->info & INFO_HIDDEN)
							continue;
						const Fvector n = UnpackNormal(s->normal);
						Fvector q;
						q.set(float(brick.coord.x * int(BRICK_DIM) + int(p % BRICK_DIM)) * c,
						      float(brick.coord.y * int(BRICK_DIM) + int(p / BRICK_DIM % BRICK_DIM)) * c,
						      float(brick.coord.z * int(BRICK_DIM) + int(p / (BRICK_DIM * BRICK_DIM))) * c);
						q.mad(n, PlaneOffset(s->plane, c));
						float L[4];
						UnpackSky(s->light, L);
						fn(q, n, sgi_internal::sh_visibility(L, n), s->sun, s->info, !(s->info & INFO_BARE));
					}
			}
		};
		xr_vector<u32> record_patch;
		xr_vector<float> record_v;
		u32 records = 0, records_indoor = 0;
		for_records([&](const Fvector& p, const Fvector& n, float v, const u32*, u32, bool indoor)
		{
			const u64 key = patch_key(shade_cell(p), ColourAxis(n), indoor);
			const auto it = index.emplace(key, u32(patches.size()));
			if (it.second)
			{
				Patch fresh = {};
				fresh.key = key;
				patches.push_back(fresh);
			}
			Patch& c = patches[it.first->second];
			c.v_min = c.n ? _min(c.v_min, v) : v;
			c.v_sum += v;
			c.n++;
			record_patch.push_back(it.first->second);
			record_v.push_back(v);
			if (indoor)
				records_indoor++;
			else
				records++;
		});
		m_stats.shade_records = records;
		if (!records)
		{
			m_stats.ms_shade = timer.GetElapsed_ms();
			return !Cancelled();
		}
		const u32 patch_count = u32(patches.size());
		const u32 record_count = u32(record_patch.size());
		// A patch's candidate points: its records at even steps of their order by stored sky visibility.
		xr_vector<u8> record_slot(record_count, 0);
		{
			xr_vector<u32> order(record_count);
			for (u32 i = 0; i < record_count; ++i)
				order[i] = i;
			std::sort(order.begin(), order.end(), [&](u32 a, u32 b)
			{
				if (record_patch[a] != record_patch[b])
					return record_patch[a] < record_patch[b];
				return record_v[a] != record_v[b] ? record_v[a] < record_v[b] : a < b;
			});
			for (u32 first = 0; first < record_count;)
			{
				Patch& c = patches[record_patch[order[first]]];
				const u32 n = c.n;
				if (!idle(c.key))
				{
					c.cands = u8(_min(n, PATCH_CANDIDATES));
					for (u32 k = 0; k < c.cands; ++k)
						record_slot[order[first + (2 * k + 1) * n / (2 * c.cands)]] = u8(k + 1);
				}
				first += n;
			}
		}
		xr_vector<float> v_mean(patch_count);
		xr_vector<float> t_mean(size_t(patch_count) * K, 0.f); // per patch and stored hour: its records' mean sun bounce
		xr_vector<Fvector> cand_p(size_t(patch_count) * PATCH_CANDIDATES), cand_n(size_t(patch_count) * PATCH_CANDIDATES);
		// An indoor patch's sun points, its records at even steps of their order in the scene: sun_first into sun_p and
		// sun_n, u32(-1) for the other patches. A window lets the sun onto a part of a patch.
		xr_vector<u32> sun_first(patch_count, u32(-1));
		xr_vector<Fvector> sun_p, sun_n;
		auto sun_points = [&](u32 first, u32 count)
		{
			u32 size = u32(sun_p.size());
			for (u32 pi = first; pi < first + count; ++pi)
				if ((patches[pi].key & CLASS_INDOOR) && !idle(patches[pi].key))
				{
					sun_first[pi] = size;
					size += _min(patches[pi].n, SUN_POINTS);
				}
			sun_p.resize(size);
			sun_n.resize(size);
		};
		// The j-th record of patch pi in the scene's order.
		auto sun_point = [&](u32 pi, u32 j, const Fvector& p, const Fvector& n)
		{
			if (sun_first[pi] == u32(-1))
				return;
			const u32 total = patches[pi].n, kept = _min(total, SUN_POINTS), slot = j * kept / total;
			if (j && slot == (j - 1) * kept / total)
				return;
			sun_p[sun_first[pi] + slot] = p;
			sun_n[sun_first[pi] + slot] = n;
		};
		sun_points(0, patch_count);
		{
			u32 at = 0;
			xr_vector<u32> met(patch_count, 0);
			for_records([&](const Fvector& p, const Fvector& n, float, const u32* stored, u32 info, bool)
			{
				const u32 pi = record_patch[at];
				sun_point(pi, met[pi]++, p, n);
				float* t = &t_mean[size_t(pi) * K];
				for (u32 k = 0; k < K; ++k)
					t[k] += UnpackSun(scene, stored, info, k);
				if (record_slot[at])
				{
					cand_p[size_t(pi) * PATCH_CANDIDATES + record_slot[at] - 1] = p;
					cand_n[size_t(pi) * PATCH_CANDIDATES + record_slot[at] - 1] = n;
				}
				at++;
			});
		}
		u32 outdoor = 0;
		for (u32 pi = 0; pi < patch_count; ++pi)
		{
			const Patch& c = patches[pi];
			outdoor += c.key & CLASS_INDOOR ? 0 : 1;
			v_mean[pi] = c.v_sum / float(c.n);
			for (u32 k = 0; k < K; ++k)
				t_mean[size_t(pi) * K + k] /= float(c.n);
		}
		record_patch.clear_and_free();
		record_v.clear_and_free();
		record_slot.clear_and_free();
		const u32 ms_patches = timer.GetElapsed_ms();

		// Areas: the triangles by their centroid's cell, their axis and whether tree-type, up to AREA_TRIS each. A ray
		// that ends on a tree-type triangle, or on another without a patch of records, reads its area.
		auto centre_of = [&](u32 tri)
		{
			Fvector c;
			c.set(0.f, 0.f, 0.f);
			for (u32 k = 0; k < 3; ++k)
				c.add(m_verts[m_index[tri * 3 + k]]);
			c.div(3.f);
			return c;
		};
		auto area_key = [&](u32 tri)
		{
			return patch_key(shade_cell(centre_of(tri)), ColourAxis(m_normal[tri]), false) | (m_tree_tri[tri] ? AREA_TREE : 0);
		};
		xr_vector<u64> area_keys;
		xr_vector<u32> area_tris;
		{
			struct AreaTri
			{
				u64 key;
				u32 hash, tri;
			};
			xr_vector<AreaTri> all;
			const u32 count = u32(m_normal.size());
			for (u32 t = 0; t < count; ++t)
				if (!m_debris[t])
					all.push_back({area_key(t), hash_u32(t), t});
			std::sort(all.begin(), all.end(), [](const AreaTri& a, const AreaTri& b)
			{ return a.key != b.key ? a.key < b.key : a.hash != b.hash ? a.hash < b.hash : a.tri < b.tri; });
			for (size_t i = 0; i < all.size();)
			{
				size_t end = i;
				while (end < all.size() && all[end].key == all[i].key)
					end++;
				area_keys.push_back(all[i].key);
				for (u32 k = 0; k < AREA_TRIS; ++k)
					area_tris.push_back(i + k < end ? all[i + k].tri : u32(-1));
				i = end;
			}
		}
		const u32 area_count = u32(area_keys.size());
		// Per area, with the trees [0] and without [1]: 0 unknown, else 0x10000 | its sky share * 65535.
		std::unique_ptr<std::atomic<u32>[]> area_x[2];
		for (u32 state = 0; state < 2; ++state)
		{
			area_x[state].reset(new std::atomic<u32>[_max(area_count, 1u)]);
			for (u32 i = 0; i < area_count; ++i)
				area_x[state][i].store(0, std::memory_order_relaxed);
		}
		xr_vector<Fvector> area_dirs;
		cosine_dirs(AREA_RAYS, area_dirs);
		// The areas that are not tree-type come first; only they are read without the trees.
		const u32 surface_areas =
		    u32(std::lower_bound(area_keys.begin(), area_keys.end(), AREA_TREE) - area_keys.begin());
		// Per state and area: the direct sun on it per unit sun irradiance * 255, per side (front, back) and stored
		// hour; its flag 0 unknown, 1 being taken, 2 known.
		const u32 area_states[2] = {area_count, surface_areas};
		xr_vector<u8> area_d[2];
		std::unique_ptr<std::atomic<u8>[]> area_d_known[2];
		for (u32 state = 0; state < 2; ++state)
		{
			area_d[state].assign(sun ? size_t(area_states[state]) * 2 * K : 0, 0);
			area_d_known[state].reset(new std::atomic<u8>[_max(area_states[state], 1u)]);
			for (u32 i = 0; i < area_states[state]; ++i)
				area_d_known[state][i].store(0, std::memory_order_relaxed);
		}
		const u32 ms_areas = timer.GetElapsed_ms();
		if (Cancelled())
			return false;

		const u32 threads = Threads();
		struct Counters
		{
			u64 rays_with = 0, rays_bare = 0, sun_with = 0, sun_bare = 0, ends[ENDS] = {};
			// Hits on a triangle with no patch of records of its cell, axis and class: one found in the other
			// class, one of another axis of the normal, one at a corner of the triangle, none on a triangle that takes
			// samples, none on one that takes none.
			u64 miss_class = 0, miss_axis = 0, miss_corner = 0, miss_twin = 0, miss_none = 0, miss_bare = 0;
			u32 dropped = 0, covered = 0, sealed = 0, exposures = 0, area_suns = 0, buried = 0, brighter = 0;
		};
		xr_vector<Counters> counters(threads);
		xr_vector<ThreadStats> stats(threads);

		auto area_of = [&](u32 tri)
		{
			const u64 key = area_key(tri);
			const u32 i = u32(std::lower_bound(area_keys.begin(), area_keys.end(), key) - area_keys.begin());
			return i < area_count && area_keys[i] == key ? i : u32(-1);
		};
		// The sky share seen from an area's triangles, with the trees or without.
		auto exposure = [&](u32 area, bool without_trees, ThreadStats& ts, Counters& cn)
		{
			std::atomic<u32>& cache = area_x[without_trees ? 1 : 0][area];
			const u32 cached = cache.load(std::memory_order_relaxed);
			if (cached)
				return float(cached & 0xFFFF) / 65535.f;
			const RayModel* model = ts.model;
			const bool no_trees = ts.no_trees;
			ts.model = without_trees ? &bare : nullptr;
			ts.no_trees = without_trees;
			u32 sky = 0, total = 0;
			for (u32 k = 0; k < AREA_TRIS; ++k)
			{
				const u32 t = area_tris[size_t(area) * AREA_TRIS + k];
				if (t == u32(-1))
					break;
				const Fvector& n = m_normal[t];
				Fvector p, tx, bx;
				p.mad(centre_of(t), n, BAKE_LIFT);
				make_frame(n, hash_u32(t), tx, bx);
				for (const Fvector& local : area_dirs)
				{
					const Fvector dir = frame_dir(tx, bx, n, local);
					Hit h;
					if (!Trace(p, dir, ts, h) && dir.y > 0.f)
						sky++;
					total++;
				}
			}
			ts.model = model;
			ts.no_trees = no_trees;
			const u32 packed = u32(iFloor(float(sky) / float(_max(total, 1u)) * 65535.f + .5f));
			cache.store(0x10000u | packed, std::memory_order_relaxed);
			cn.exposures++;
			return float(packed) / 65535.f;
		};

		// The direct sun on an area's triangles, with the trees or without (not tree areas): SUN_STEPS directions over
		// each stored hour, each from one of the triangles, the cosine where the sun is seen, by the side it lights.
		auto area_sun = [&](u32 area, bool without_trees, ThreadStats& ts, Counters& cn) -> const u8*
		{
			const u32 state = without_trees ? 1 : 0;
			static const u8 NONE[2 * SUN_HOURS] = {};
			if (area >= area_states[state])
				return NONE;
			u8* out = &area_d[state][size_t(area) * 2 * K];
			std::atomic<u8>& known = area_d_known[state][area];
			u8 expected = 0;
			if (!known.compare_exchange_strong(expected, 1))
			{
				while (known.load(std::memory_order_acquire) != 2)
					std::this_thread::yield();
				return out;
			}
			const RayModel* model = ts.model;
			ts.model = without_trees ? &bare : nullptr;
			u32 tris = 0;
			while (tris < AREA_TRIS && area_tris[size_t(area) * AREA_TRIS + tris] != u32(-1))
				tris++;
			for (u32 k = 0; k < K; ++k)
			{
				float side[2] = {0.f, 0.f};
				for (u32 i = 0; i < SUN_STEPS; ++i)
				{
					const Fvector dir = SunAt(float(k) + (float(i) + .5f) / float(SUN_STEPS) - .5f);
					if (dir.y <= 0.f)
						continue;
					const u32 t = area_tris[size_t(area) * AREA_TRIS + (k + i) % tris];
					const Fvector& n = m_normal[t];
					const float cosine = n.dotproduct(dir);
					Fvector p;
					p.mad(centre_of(t), n, cosine >= 0.f ? BAKE_LIFT : -BAKE_LIFT);
					(without_trees ? cn.sun_bare : cn.sun_with)++;
					if (SunVisible(p, dir, ts))
						side[cosine >= 0.f ? 0 : 1] += _abs(cosine);
				}
				for (u32 b = 0; b < 2; ++b)
					out[b * K + k] = u8(clampr(iFloor(side[b] / float(SUN_STEPS) * 255.f + .5f), 0, 255));
			}
			ts.model = model;
			cn.area_suns++;
			known.store(2, std::memory_order_release);
			return out;
		};

		// The patch of records at cell for a surface of normal n and class indoor: of the normal's axis, else of the
		// other class, else of the normal's further axes whose part is over min_part, in both classes; u32(-1) for
		// none. how: 0 the first, 1 the other class, 2 another axis.
		auto patch_at = [&](const Ivector3& cell, const Fvector& n, bool indoor, float min_part, u32& how)
		{
			const float a[3] = {_abs(n.x), _abs(n.y), _abs(n.z)};
			u32 order[3] = {0, 1, 2};
			if (a[order[1]] > a[order[0]])
				std::swap(order[0], order[1]);
			if (a[order[2]] > a[order[1]])
				std::swap(order[1], order[2]);
			if (a[order[1]] > a[order[0]])
				std::swap(order[0], order[1]);
			for (u32 i = 0; i < 3; ++i)
			{
				const u32 dim = order[i];
				if (i && a[dim] <= min_part)
					break;
				const u32 axis = dim * 2 + ((&n.x)[dim] < 0.f ? 1 : 0);
				for (u32 other = 0; other < 2; ++other)
				{
					const auto it = index.find(patch_key(cell, axis, other ? !indoor : indoor));
					if (it != index.end())
					{
						how = i ? 2 : other;
						return it->second;
					}
				}
			}
			return u32(-1);
		};

		// Where a ray ends, as the light passes' ray_light reads it. target: the link target there (a patch or an area
		// with its LINK_FLAG), u32(-1) for none; rho: the albedo there; value: the sky visibility the ray brings but for
		// a patch's (END_SKY 1, a tree-type triangle: rho times its own sky share, another area: rho times the area's);
		// area_value: rho times the area's sky share.
		struct Outcome
		{
			u32 end, target;
			float rho, value, area_value;
		};
		auto classify = [&](const Fvector& from, const Fvector& dir, ThreadStats& ts, Counters& cn, bool without_trees,
		                    bool& tree, Outcome& o)
		{
			struct Restore
			{
				ThreadStats& ts;
				~Restore()
				{
					ts.model = nullptr;
					ts.no_trees = false;
				}
			} restore = {ts};
			ts.model = without_trees ? &bare : nullptr;
			ts.no_trees = without_trees;
			o.end = END_DARK;
			o.target = u32(-1);
			o.rho = o.value = o.area_value = 0.f;
			Hit h;
			if (!Trace(from, dir, ts, h, m_ray_range, without_trees ? nullptr : &tree))
			{
				if (dir.y > 0.f)
				{
					o.end = END_SKY;
					o.value = 1.f;
				}
				return;
			}
			u32 tri = h.tri;
			if (m_twin[tri] != u32(-1) && m_normal[tri].dotproduct(dir) >= 0.f)
				tri = m_twin[tri];
			Fvector nq = m_normal[tri];
			bool flipped = false;
			if (nq.dotproduct(dir) >= 0.f)
			{
				if (m_class[tri] != SHADER_AREF)
				{
					o.end = END_BACK;
					return;
				}
				nq.invert();
				flipped = true;
			}
			o.rho = m_tri_albedo[tri];
			if (!m_tree_tri[tri] && !flipped)
			{
				Fvector q;
				q.mad(from, dir, h.t);
				const bool indoor = m_indoor[tri] != 0;
				u32 how = 0;
				u32 patch = patch_at(shade_cell(q), nq, indoor, .3f, how);
				if (patch != u32(-1))
				{
					cn.miss_class += how == 1 ? 1 : 0;
					cn.miss_axis += how == 2 ? 1 : 0;
				}
				else
				{
					// A triangle larger than a cell with its records at its corners: one corner's patch, the corner
					// picked by the hit's weights.
					float b[3];
					if (Barycentric(tri, q, b))
					{
						u32 bits;
						memcpy(&bits, &h.t, sizeof(bits));
						const float pick = float(hash_u32(tri * 2654435761u ^ bits) >> 8) * (1.f / 16777216.f);
						const u32 first = pick < b[0] ? 0 : pick < b[0] + b[1] ? 1 : 2;
						for (u32 i = 0; i < 3 && patch == u32(-1); ++i)
							patch = patch_at(shade_cell(m_verts[m_index[tri * 3 + (first + i) % 3]]), nq, indoor, 0.f, how);
					}
					cn.miss_corner += patch != u32(-1) ? 1 : 0;
				}
				// A twin without records of its own: its other side's, as the scene's lookup reads them through it.
				if (patch == u32(-1) && m_twin[tri] != u32(-1))
				{
					Fvector other;
					other.invert(nq);
					patch = patch_at(shade_cell(q), other, m_indoor[m_twin[tri]] != 0, .3f, how);
					cn.miss_twin += patch != u32(-1) ? 1 : 0;
				}
				if (patch != u32(-1))
				{
					if (child_targets && (patches[patch].key & CLASS_INDOOR))
					{
						const float fine = SHADE_CELL * .5f;
						const Ivector3 cell = {iFloor(q.x / fine), iFloor(q.y / fine), iFloor(q.z / fine)};
						const auto it = child_index.find(patch_key(cell, u32(patches[patch].key & 7), true) | CLASS_CHILD);
						if (it != child_index.end())
							patch = patch_count + it->second;
					}
					o.end = END_PATCH;
					o.target = patch | (m_collapsed[tri] ? LINK_FLAG : 0);
					return;
				}
				(m_no_samples[tri] ? cn.miss_bare : cn.miss_none)++;
			}
			const u32 area = area_of(tri);
			if (area == u32(-1))
				return;
			o.end = m_tree_tri[tri] ? END_TREE : END_FALLBACK;
			o.target = area | LINK_AREA | (flipped ? LINK_FLAG : 0);
			o.area_value = o.rho * exposure(area, without_trees, ts, cn);
			o.value = m_tree_tri[tri] ? o.rho * Exposure(tri, ts) : o.area_value;
		};

		struct Link
		{
			u32 target;
			float weight; // the albedo at the hit times the rays' share of the hemisphere
		};
		xr_vector<xr_vector<Link>> links(threads);
		// Per patch and stored hour: the direct sun on it per unit sun irradiance, with the trees and without, * 255.
		xr_vector<u8> g_with(sun ? size_t(patch_count) * K : 0, 0), g_bare(sun ? size_t(patch_count) * K : 0, 0);
		// Per patch and stored hour: the sun bounce its rays bring from areas, with the trees and without, half floats.
		xr_vector<u16> area_with(sun ? size_t(patch_count) * K : 0, 0), area_bare(sun ? size_t(patch_count) * K : 0, 0);
		// Per patch, of its sky visibility with the trees: the sky's part, the tree-type triangles' and what the latter
		// would be from their areas.
		xr_vector<float> part_sky(patch_count, 0.f), part_tree(patch_count, 0.f), part_area(patch_count, 0.f);
		SetStage("tree shade", patch_count);
		// r__sgi_bake_trace at a point: the patches of the cells around it are logged, with where their rays end.
		const bool traced = m_inputs.trace && !m_inputs.trace_view;
		const Ivector3 trace_cell = shade_cell(m_inputs.trace_point);
		auto trace_patch = [&](const Patch& c)
		{
			if (!traced)
				return false;
			const Ivector3 at = key_cell(c.key);
			return _abs(at.x - trace_cell.x) <= 1 && _abs(at.y - trace_cell.y) <= 1 && _abs(at.z - trace_cell.z) <= 1;
		};
		static const char* const END_NAMES[ENDS] = {"sky", "below the horizon", "opaque back", "patch", "tree", "area"};
		std::mutex trace_lock;
		xr_vector<xr_string> trace_lines;
		auto shoot = [&](u32 pi, u32 thread)
		{
			m_progress_done++;
			Patch& c = patches[pi];
			if (idle(c.key) || !c.cands)
				return;
			ThreadStats& ts = stats[thread];
			Counters& cn = counters[thread];
			const u32 seed = hash_u32(u32(c.key) ^ (u32(c.key >> 32) * 0x9E3779B9u));
			const bool child = (c.key & CLASS_CHILD) != 0;
			const bool logged = !child && trace_patch(c);
			xr_vector<xr_string> lines;
			string1024 text;
			u32 log_ends[2][ENDS] = {};
			float log_light[2][ENDS] = {};
			auto flush = [&]()
			{
				std::lock_guard<std::mutex> guard(trace_lock);
				for (const xr_string& l : lines)
					trace_lines.push_back(l);
			};
			if (logged)
			{
				const Ivector3 at = key_cell(c.key);
				xr_sprintf(text, "*   tree shade trace: patch of cell %d %d %d axis %u: %u records, mean stored sky visibility "
				                 "%.4f, %u candidates",
				           at.x, at.y, at.z, u32(c.key & 7), c.n, v_mean[pi], u32(c.cands));
				lines.push_back(text);
			}

			struct Origin
			{
				Fvector p, n, t, b;
			};
			// One ray in both states. v0: its sky visibility without the trees; with them v1 plus, when it ends on a
			// patch, that patch's albedo-weighted mean stored sky visibility (sky1) times its factor.
			struct Ray
			{
				float v0, v1, sky1;
				Outcome with, bare;
				bool back0, back1;
			};
			auto trace = [&](const Origin& o, u32 stratum, u32 sample, Ray& r)
			{
				const u32 h = hash_u32(seed + stratum * 0x9E3779B9u + sample * 0x85EBCA6Bu);
				const float u = (float(stratum / PATCH_STRATA) + float(h & 0xFFFF) / 65536.f) / float(PATCH_STRATA);
				const float phi = (float(stratum % PATCH_STRATA) + float(h >> 16) / 65536.f) / float(PATCH_STRATA) * PI_MUL_2;
				const float radius = _sqrt(u);
				Fvector local;
				local.set(radius * _cos(phi), radius * _sin(phi), _sqrt(1.f - u));
				const Fvector dir = frame_dir(o.t, o.b, o.n, local);
				bool tree = false;
				classify(o.p, dir, ts, cn, false, tree, r.with);
				cn.rays_with++;
				cn.ends[r.with.end]++;
				if (tree)
				{
					bool unused = false;
					classify(o.p, dir, ts, cn, true, unused, r.bare);
					cn.rays_bare++;
				}
				else
				{
					r.bare = r.with;
					if (r.with.end == END_FALLBACK)
						r.bare.value = r.with.rho * exposure(r.with.target & LINK_INDEX, true, ts, cn);
				}
				r.back0 = r.bare.end == END_BACK;
				r.back1 = r.with.end == END_BACK;
				r.v0 = r.bare.end == END_PATCH ? r.bare.rho * v_mean[r.bare.target & LINK_INDEX] : r.bare.value;
				r.sky1 = r.with.end == END_PATCH ? r.with.rho * v_mean[r.with.target & LINK_INDEX] : 0.f;
				r.v1 = r.with.end == END_PATCH ? 0.f : r.with.value;
			};

			// Origins: a candidate takes a slot's strata; one with too many of its rays ending on opaque back faces,
			// without the trees or with them, gives the slot to the next candidate.
			Origin origin[PATCH_POINTS];
			Ray first[PATCH_RAYS];
			bool own[PATCH_POINTS];
			u32 points = 0, candidate = 0;
			auto slot_of = [](u32 stratum) { return (stratum / PATCH_STRATA + stratum % PATCH_STRATA) % PATCH_POINTS; };
			for (u32 slot = 0; slot < PATCH_POINTS; ++slot)
			{
				own[slot] = false;
				while (!own[slot] && candidate < c.cands)
				{
					const size_t at = size_t(pi) * PATCH_CANDIDATES + CANDIDATE_ORDER[c.cands][candidate];
					Origin o;
					o.n = cand_n[at];
					o.p.mad(cand_p[at], o.n, BAKE_LIFT);
					// As the scene bake places a record's bake point: off the other surfaces it lies on, beyond one facing it.
					bool sealed = false;
					o.p = LiftOff(o.p, o.n, ts, &sealed);
					make_frame(o.n, hash_u32(seed + candidate * 0x27D4EB2Fu), o.t, o.b);
					candidate++;
					if (sealed)
					{
						cn.sealed++;
						if (logged)
						{
							xr_sprintf(text, "*     candidate at %.2f %.2f %.2f, normal %.2f %.2f %.2f: left out, under a surface "
							                 "facing it with a solid beyond",
							           cand_p[at].x, cand_p[at].y, cand_p[at].z, o.n.x, o.n.y, o.n.z);
							lines.push_back(text);
						}
						continue;
					}
					Ray rays[SLOT_RAYS];
					u32 stratum[SLOT_RAYS];
					u32 count = 0, back0 = 0, back1 = 0;
					for (u32 s = 0; s < PATCH_RAYS; ++s)
					{
						if (slot_of(s) != slot)
							continue;
						trace(o, s, 0, rays[count]);
						back0 += rays[count].back0 ? 1 : 0;
						back1 += rays[count].back1 ? 1 : 0;
						stratum[count++] = s;
					}
					const u32 limit = u32(HIDDEN_BACK_FRAC * float(count));
					if (logged)
					{
						xr_sprintf(text, "*     candidate at %.2f %.2f %.2f, normal %.2f %.2f %.2f, rays from %.3f %.3f %.3f: of %u "
						                 "rays %u end on opaque backs without the trees, %u with them: %s",
						           cand_p[at].x, cand_p[at].y, cand_p[at].z, o.n.x, o.n.y, o.n.z, o.p.x, o.p.y, o.p.z, count,
						           back0, back1,
						           back0 > limit ? "left out, inside geometry" : back1 > limit ? "left out, covered" : "taken");
						lines.push_back(text);
					}
					if (back0 > limit)
					{
						cn.dropped++;
						continue;
					}
					if (back1 > limit)
					{
						cn.covered++;
						continue;
					}
					for (u32 i = 0; i < count; ++i)
						first[stratum[i]] = rays[i];
					origin[points++] = o;
					own[slot] = true;
				}
			}
			if (!points)
			{
				if (logged)
				{
					lines.push_back("*     no candidate taken: no rays, the factor comes from the neighbours");
					flush();
				}
				return;
			}
			for (u32 s = 0; s < PATCH_RAYS; ++s)
				if (!own[slot_of(s)])
					trace(origin[slot_of(s) % points], s, 0, first[s]);
			if (logged)
			{
				// What five rays of the first point meet, with the trees and without: straight along the normal and
				// tilted 45 degrees four ways.
				const Origin& o = origin[0];
				for (u32 i = 0; i < 5; ++i)
				{
					Fvector local;
					local.set(i ? .7071f * _cos(float(i) * PI_DIV_2) : 0.f, i ? .7071f * _sin(float(i) * PI_DIV_2) : 0.f,
					          i ? .7071f : 1.f);
					const Fvector dir = frame_dir(o.t, o.b, o.n, local);
					for (u32 state = 0; state < 2; ++state)
					{
						ts.model = state ? &bare : nullptr;
						ts.no_trees = state != 0;
						Hit h;
						bool tree = false;
						const bool hit = Trace(o.p, dir, ts, h, m_ray_range, state ? nullptr : &tree);
						ts.model = nullptr;
						ts.no_trees = false;
						if (!hit)
						{
							xr_sprintf(text, "*     ray %u %s: along %.2f %.2f %.2f, no hit", i, state ? "without" : "with", dir.x,
							           dir.y, dir.z);
							lines.push_back(text);
							continue;
						}
						const u32 tri = h.tri;
						const Fvector& n = m_normal[tri];
						Fvector q;
						q.mad(o.p, dir, h.t);
						const u32 twin = m_twin[tri];
						u32 how = 0;
						const u32 use = twin != u32(-1) && n.dotproduct(dir) >= 0.f ? twin : tri;
						const u32 patch = patch_at(shade_cell(q), m_normal[use], m_indoor[use] != 0, .3f, how);
						xr_sprintf(text,
						           "*     ray %u %s: along %.2f %.2f %.2f, hit at %.4f m on triangle %u (normal %.2f %.2f %.2f, %s, "
						           "%s%s%s%s, albedo %.2f, twin %d), %s; patch there: %s, mean %.4f",
						           i, state ? "without" : "with", dir.x, dir.y, dir.z, h.t, tri, n.x, n.y, n.z,
						           m_class[tri] == SHADER_AREF ? "alpha-tested" : "opaque", m_tree_tri[tri] ? "tree-type" : "scene",
						           m_indoor[tri] ? ", indoor" : "", m_collapsed[tri] ? ", collapsed chart" : "",
						           m_no_samples[tri] ? ", takes no samples" : "", m_tri_albedo[tri],
						           twin == u32(-1) ? -1 : int(twin), n.dotproduct(dir) >= 0.f ? "from behind" : "from the front",
						           patch == u32(-1) ? "none" : "found", patch == u32(-1) ? 0.f : v_mean[patch]);
						lines.push_back(text);
					}
				}
			}

			float s0[PATCH_RAYS], s1[PATCH_RAYS], guide[PATCH_RAYS];
			float s_sky[PATCH_RAYS], s_tree[PATCH_RAYS], s_area[PATCH_RAYS];
			u32 count[PATCH_RAYS];
			struct Seen
			{
				u32 target, stratum;
				float rho;
			};
			Seen seen[2 * (PATCH_RAYS + PATCH_TOPUP_INDOOR)];
			u32 seen_count = 0, changed = 0;
			for (u32 s = 0; s < PATCH_RAYS; ++s)
			{
				s0[s] = s1[s] = guide[s] = s_sky[s] = s_tree[s] = s_area[s] = 0.f;
				count[s] = 0;
			}
			auto take = [&](u32 stratum, const Ray& r)
			{
				if (logged)
				{
					log_ends[0][r.with.end]++;
					log_ends[1][r.bare.end]++;
					log_light[0][r.with.end] += r.v1 + r.sky1;
					log_light[1][r.bare.end] += r.v0;
				}
				s0[stratum] += r.v0;
				s1[stratum] += r.v1;
				s_sky[stratum] += r.with.end == END_SKY ? r.v1 : 0.f;
				s_tree[stratum] += r.with.end == END_TREE ? r.v1 : 0.f;
				s_area[stratum] += r.with.end == END_TREE ? r.with.area_value : 0.f;
				count[stratum]++;
				const bool same = r.with.target == r.bare.target && r.with.rho == r.bare.rho;
				if (r.with.target != u32(-1))
					seen[seen_count++] = {r.with.target | LINK_WITH | (same ? LINK_BARE : 0), stratum, r.with.rho};
				if (r.bare.target != u32(-1) && !same)
					seen[seen_count++] = {r.bare.target | LINK_BARE, stratum, r.bare.rho};
				guide[stratum] = _max(guide[stratum], _max(r.v0, r.v1 + r.sky1));
				changed += _abs(r.v0 - r.v1 - r.sky1) > 1e-4f ? 1 : 0;
			};
			for (u32 s = 0; s < PATCH_RAYS; ++s)
				take(s, first[s]);
			if (changed >= PATCH_CHANGED || v_mean[pi] < PATCH_DIM || child)
			{
				const bool dim = v_mean[pi] < PATCH_DIM || child;
				const u32 more = c.key & CLASS_INDOOR ? PATCH_TOPUP_INDOOR : dim ? PATCH_TOPUP_DIM : PATCH_TOPUP;
				c.topped = dim ? 2 : 1;
				float total = 0.f;
				for (u32 s = 0; s < PATCH_RAYS; ++s)
					total += guide[s];
				const float floor = PATCH_GUIDE_FLOOR * total / float(PATCH_RAYS) + 1e-6f;
				const float norm = total + floor * float(PATCH_RAYS);
				float upto = 0.f;
				u32 given = 0;
				for (u32 s = 0; s < PATCH_RAYS; ++s)
				{
					upto += (guide[s] + floor) / norm * float(more);
					const u32 end = _min(u32(upto + .5f), more);
					for (; given < end; ++given)
					{
						Ray r;
						trace(origin[given % points], s, 1 + given, r);
						take(s, r);
					}
				}
			}

			float a0 = 0.f, c1 = 0.f;
			for (u32 s = 0; s < PATCH_RAYS; ++s)
			{
				a0 += s0[s] / float(count[s]);
				c1 += s1[s] / float(count[s]);
				part_sky[pi] += s_sky[s] / float(count[s]) / float(PATCH_RAYS);
				part_tree[pi] += s_tree[s] / float(count[s]) / float(PATCH_RAYS);
				part_area[pi] += s_area[s] / float(count[s]) / float(PATCH_RAYS);
			}
			for (u32 i = 0; i < seen_count; ++i)
				seen[i].rho /= float(count[seen[i].stratum]) * float(PATCH_RAYS);
			std::sort(seen, seen + seen_count, [](const Seen& a, const Seen& b) { return a.target < b.target; });
			xr_vector<Link>& out = links[thread];
			c.link_thread = u8(thread);
			c.link_first = u32(out.size());
			float from_areas[2][SUN_HOURS] = {};
			u32 last = u32(-1);
			for (u32 i = 0; i < seen_count; ++i)
			{
				const u32 target = seen[i].target;
				if (target & LINK_AREA)
				{
					if (!sun)
						continue;
					const u32 side = target & LINK_FLAG ? K : 0;
					for (u32 state = 0; state < 2; ++state)
					{
						if (!(target & (state ? LINK_BARE : LINK_WITH)))
							continue;
						const u8* direct = area_sun(target & LINK_INDEX, state != 0, ts, cn) + side;
						for (u32 k = 0; k < K; ++k)
							from_areas[state][k] += seen[i].rho * float(direct[k]);
					}
					continue;
				}
				if (target == last)
					out.back().weight += seen[i].rho;
				else
					out.push_back({target, seen[i].rho});
				last = target;
			}
			c.link_count = u32(out.size()) - c.link_first;
			if (sun)
				for (u32 k = 0; k < K; ++k)
				{
					area_with[size_t(pi) * K + k] = FloatToHalf(from_areas[0][k] / 255.f);
					area_bare[size_t(pi) * K + k] = FloatToHalf(from_areas[1][k] / 255.f);
				}
			c.a0 = a0 / float(PATCH_RAYS);
			c.c1 = c1 / float(PATCH_RAYS);
			c.buried = c.a0 + PATCH_BURIED_MARGIN < v_mean[pi] * PATCH_BURIED_SHARE ? 1 : 0;
			c.placed = c.buried ? 0 : 1;
			cn.buried += c.buried;
			cn.brighter += c.a0 * PATCH_BURIED_SHARE > v_mean[pi] + PATCH_BURIED_MARGIN ? 1 : 0;
			if (logged)
			{
				u32 rays = 0;
				for (u32 e = 0; e < ENDS; ++e)
					rays += log_ends[0][e];
				for (u32 state = 0; state < 2; ++state)
				{
					xr_string list;
					for (u32 e = 0; e < ENDS; ++e)
					{
						xr_sprintf(text, "%s%s %u (light %.3f)", e ? ", " : "", END_NAMES[e], log_ends[state][e],
						           log_light[state][e] / float(_max(rays, 1u)));
						list += text;
					}
					xr_sprintf(text, "*     %u rays from %u points, %s: %s", rays, points,
					           state ? "without the trees" : "with the trees", list.c_str());
					lines.push_back(text);
				}
				xr_sprintf(text, "*     sky visibility without the trees %.4f; with them %.4f before the hit patches' "
				                 "light; %u links%s",
				           c.a0, c.c1, c.link_count,
				           c.buried ? "; far under its records' stored light: the rays are not used" : "");
				lines.push_back(text);
				flush();
			}
			if (c.buried)
				return;

			// The direct sun on the patch per stored hour: PATCH_SUN_STEPS directions over the hour, from its origins in
			// turn (an indoor patch: PATCH_SUN_STEPS_INDOOR from its sun points); without the trees where one of them
			// blocks it.
			if (!sun)
				return;
			Fvector sun_at[SUN_POINTS], sun_normal[SUN_POINTS];
			u32 sun_count = 0;
			if (sun_first[pi] != u32(-1))
				for (u32 i = 0; i < _min(c.n, SUN_POINTS); ++i)
				{
					const Fvector& n = sun_n[sun_first[pi] + i];
					Fvector p;
					p.mad(sun_p[sun_first[pi] + i], n, BAKE_LIFT);
					bool sealed = false;
					p = LiftOff(p, n, ts, &sealed);
					if (sealed)
						continue;
					sun_at[sun_count] = p;
					sun_normal[sun_count++] = n;
				}
			const u32 steps = sun_count ? PATCH_SUN_STEPS_INDOOR : PATCH_SUN_STEPS;
			if (!sun_count)
				for (; sun_count < points; ++sun_count)
				{
					sun_at[sun_count] = origin[sun_count].p;
					sun_normal[sun_count] = origin[sun_count].n;
				}
			for (u32 k = 0; k < K; ++k)
			{
				float with = 0.f, without = 0.f;
				for (u32 i = 0; i < steps; ++i)
				{
					const Fvector& from = sun_at[(k + i) % sun_count];
					const Fvector dir = SunAt(float(k) + (float(i) + .5f) / float(steps) - .5f);
					const float cosine = sun_normal[(k + i) % sun_count].dotproduct(dir);
					if (dir.y <= 0.f || cosine <= 0.f)
						continue;
					u32 blocker = u32(-1);
					cn.sun_with++;
					if (SunVisible(from, dir, ts, &blocker))
					{
						with += cosine;
						without += cosine;
					}
					else if (blocker != u32(-1) && m_tree_tri[blocker])
					{
						ts.model = &bare;
						cn.sun_bare++;
						if (SunVisible(from, dir, ts))
							without += cosine;
						ts.model = nullptr;
					}
				}
				g_with[size_t(pi) * K + k] = u8(clampr(iFloor(with / float(steps) * 255.f + .5f), 0, 255));
				g_bare[size_t(pi) * K + k] = u8(clampr(iFloor(without / float(steps) * 255.f + .5f), 0, 255));
			}
		};
		ParallelFor(patch_count, shoot);
		if (Cancelled())
			return false;
		const u32 ms_coarse = timer.GetElapsed_ms();

		// The finer level: the records of the patches to refine, by cell of half the size, as patches of their own
		// after the others.
		u32 refined_count = 0;
		{
			xr_vector<u8> refined(patch_count, 0);
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				if (idle(c.key) || !c.placed)
					continue;
				float from_patches = 0.f;
				const Link* l = links[c.link_thread].data() + c.link_first;
				for (u32 i = 0; i < c.link_count; ++i)
					if (l[i].target & LINK_BARE)
						from_patches += l[i].weight * v_mean[l[i].target & LINK_INDEX];
				const float direct = _max(c.a0 - from_patches, 0.f);
				const float first = direct > PATCH_FLOOR ? clampr(c.c1 / direct, 0.f, 1.f) : 1.f;
				// An indoor patch takes most of its factor from the patches its rays end on: all of them are refined.
				refined[pi] =
				    (c.key & CLASS_INDOOR) || (first < PATCH_FINE_RATIO && v_mean[pi] * first < PATCH_FINE_BELOW) ? 1 : 0;
				refined_count += refined[pi];
			}
			const float fine = SHADE_CELL * .5f;
			auto child_of = [&](const Fvector& p, const Fvector& n, bool indoor) -> u64
			{
				const auto it = index.find(patch_key(shade_cell(p), ColourAxis(n), indoor));
				if (it == index.end() || !refined[it->second])
					return 0;
				const Ivector3 cell = {iFloor(p.x / fine), iFloor(p.y / fine), iFloor(p.z / fine)};
				return patch_key(cell, ColourAxis(n), indoor) | CLASS_CHILD;
			};
			xr_vector<Patch> children;
			xr_vector<float> child_t; // per child and stored hour: the sum of its records' sun bounce
			if (refined_count)
				for_records([&](const Fvector& p, const Fvector& n, float v, const u32* stored, u32 info, bool indoor)
				{
					const u64 key = child_of(p, n, indoor);
					if (!key)
						return;
					const auto it = child_index.emplace(key, u32(children.size()));
					if (it.second)
					{
						Patch fresh = {};
						fresh.key = key;
						children.push_back(fresh);
						child_t.resize(child_t.size() + K, 0.f);
					}
					Patch& c = children[it.first->second];
					c.v_min = c.n ? _min(c.v_min, v) : v;
					c.v_sum += v;
					c.n++;
					for (u32 k = 0; k < K; ++k)
						child_t[size_t(it.first->second) * K + k] += UnpackSun(scene, stored, info, k);
				});
			const u32 child_count = u32(children.size());
			const u32 total = patch_count + child_count;
			if (child_count)
			{
				patches.insert(patches.end(), children.begin(), children.end());
				v_mean.resize(total, 0.f);
				t_mean.resize(size_t(total) * K, 0.f);
				cand_p.resize(size_t(total) * PATCH_CANDIDATES);
				cand_n.resize(size_t(total) * PATCH_CANDIDATES);
				sun_first.resize(total, u32(-1));
				sun_points(patch_count, child_count);
				part_sky.resize(total, 0.f);
				part_tree.resize(total, 0.f);
				part_area.resize(total, 0.f);
				if (sun)
				{
					g_with.resize(size_t(total) * K, 0);
					g_bare.resize(size_t(total) * K, 0);
					area_with.resize(size_t(total) * K, 0);
					area_bare.resize(size_t(total) * K, 0);
				}
				for (u32 i = 0; i < child_count; ++i)
				{
					Patch& c = patches[patch_count + i];
					c.cands = u8(_min(c.n, PATCH_CANDIDATES));
					v_mean[patch_count + i] = c.v_sum / float(c.n);
					for (u32 k = 0; k < K; ++k)
						t_mean[size_t(patch_count + i) * K + k] = child_t[size_t(i) * K + k] / float(c.n);
				}
				// A child's candidate points: its records at even steps of their order in the scene.
				xr_vector<u32> met(child_count, 0);
				for_records([&](const Fvector& p, const Fvector& n, float, const u32*, u32, bool indoor)
				{
					const u64 key = child_of(p, n, indoor);
					if (!key)
						return;
					const u32 i = child_index[key];
					const Patch& c = patches[patch_count + i];
					const u32 j = met[i]++, slot = j * c.cands / c.n;
					sun_point(patch_count + i, j, p, n);
					if (j && slot == (j - 1) * c.cands / c.n)
						return;
					cand_p[size_t(patch_count + i) * PATCH_CANDIDATES + slot] = p;
					cand_n[size_t(patch_count + i) * PATCH_CANDIDATES + slot] = n;
				});
				child_targets = true;
				ParallelFor(child_count, [&](u32 i, u32 thread) { shoot(patch_count + i, thread); });
			}
		}
		// Every patch, the finer ones after the patch_count others.
		const u32 all_count = u32(patches.size());
		AddPlaceStats(stats);
		if (Cancelled())
			return false;
		cand_p.clear_and_free();
		cand_n.clear_and_free();
		const u32 ms_rays = timer.GetElapsed_ms();

		// fn(patch, thread) for every patch, the patches handed out SOLVE_CHUNK at a time.
		auto for_patches = [&](auto&& fn)
		{
			ParallelFor((all_count + SOLVE_CHUNK - 1) / SOLVE_CHUNK, [&](u32 chunk, u32 thread)
			{
				const u32 end = _min((chunk + 1) * SOLVE_CHUNK, all_count);
				for (u32 pi = chunk * SOLVE_CHUNK; pi < end; ++pi)
					fn(pi, thread);
			});
		};
		// The four patches next to a patch in its plane, of its axis and class; a finer indoor patch's are finer
		// ones, a finer outdoor patch has none.
		xr_vector<u32> next(size_t(all_count) * 4, u32(-1));
		for_patches([&](u32 pi, u32)
		{
			const Patch& c = patches[pi];
			const bool child = (c.key & CLASS_CHILD) != 0;
			if (idle(c.key) || (child && !(c.key & CLASS_INDOOR)))
				return;
			const u32 axis = u32(c.key & 7);
			const Ivector3 cell = key_cell(c.key);
			u32 k = 0;
			for (u32 dim = 0; dim < 3; ++dim)
			{
				if (dim == axis / 2)
					continue;
				for (int step = -1; step <= 1; step += 2)
				{
					Ivector3 nb = cell;
					(&nb.x)[dim] += step;
					if (child)
					{
						const auto it = child_index.find(patch_key(nb, axis, true) | CLASS_CHILD);
						next[size_t(pi) * 4 + k++] = it != child_index.end() ? patch_count + it->second : u32(-1);
						continue;
					}
					const auto it = index.find(patch_key(nb, axis, (c.key & CLASS_INDOOR) != 0));
					next[size_t(pi) * 4 + k++] = it != index.end() ? it->second : u32(-1);
				}
			}
		});
		const float pool = _max(m_inputs.shade_filter, 0.f);
		// Patch pi's light with the trees and without, pooled with its in-plane neighbours of like stored sky
		// visibility; a patch without rays takes its neighbours'.
		// edges: a neighbour whose own ratio is further than PATCH_RATIO_EDGE from the patch's is left out too.
		auto pooled = [&](u32 pi, const xr_vector<float>& with, const xr_vector<float>& without, float& sum_with,
		                  float& sum_without, bool edges)
		{
			const Patch& c = patches[pi];
			sum_with = c.placed ? with[pi] : 0.f;
			sum_without = c.placed ? without[pi] : 0.f;
			const bool child = (c.key & CLASS_CHILD) != 0;
			if (child && !(c.key & CLASS_INDOOR))
				return;
			for (u32 k = 0; k < 4; ++k)
			{
				const u32 ni = next[size_t(pi) * 4 + k];
				if (ni == u32(-1) || !patches[ni].placed)
					continue;
				float weight = 1.f;
				if (c.placed)
				{
					if (_max(v_mean[pi], v_mean[ni]) > PATCH_EDGE * _min(v_mean[pi], v_mean[ni]) + 1e-3f)
						continue;
					if (edges && without[pi] > PATCH_FLOOR && without[ni] > PATCH_FLOOR &&
					    _abs(with[pi] / without[pi] - with[ni] / without[ni]) > PATCH_RATIO_EDGE)
						continue;
					weight = pool;
				}
				sum_with += weight * with[ni];
				sum_without += weight * without[ni];
			}
			if (c.placed || sum_without > 0.f || child)
				return;
			// No rays and no neighbour with rays in its plane: the patches with rays of its axis and class in the
			// nearest shell of cells around it that has any, up to PATCH_FILL_STEPS cells out.
			const Ivector3 at = key_cell(c.key);
			const u32 axis = u32(c.key & 7);
			for (int r = 1; r <= int(PATCH_FILL_STEPS) && sum_without <= 0.f; ++r)
				for (int x = -r; x <= r; ++x)
					for (int y = -r; y <= r; ++y)
						for (int z = -r; z <= r; ++z)
						{
							if (_max(_abs(x), _max(_abs(y), _abs(z))) != r)
								continue;
							const auto it = index.find(patch_key(Ivector3{at.x + x, at.y + y, at.z + z}, axis,
							                                     (c.key & CLASS_INDOOR) != 0));
							if (it == index.end() || !patches[it->second].placed)
								continue;
							sum_with += with[it->second];
							sum_without += without[it->second];
						}
		};

		// The sky factors: every patch's light with the trees, the hit patches' light scaled by their factors, over
		// its light without; evaluated over all patches SKY_EVALUATIONS times, from the ratio of the parts that no
		// patch's light enters (sky, areas).
		for (Patch& c : patches)
			c.f = c.f_next = 1.f;
		xr_vector<float> a1(all_count, 0.f), a0(all_count, 0.f), c1(all_count, 0.f), c0(all_count, 0.f);
		for_patches([&](u32 pi, u32)
		{
			const Patch& c = patches[pi];
			a0[pi] = c.a0;
			c1[pi] = c.c1;
			if (!c.placed)
				return;
			float from_patches = 0.f;
			const Link* l = links[c.link_thread].data() + c.link_first;
			for (u32 i = 0; i < c.link_count; ++i)
				if (l[i].target & LINK_BARE)
					from_patches += l[i].weight * v_mean[l[i].target & LINK_INDEX];
			c0[pi] = _max(c.a0 - from_patches, 0.f);
		});
		for_patches([&](u32 pi, u32)
		{
			Patch& c = patches[pi];
			if (idle(c.key))
				return;
			float with, without;
			pooled(pi, c1, c0, with, without, true);
			if (without > PATCH_FLOOR)
				c.f = clampr(with / without, 0.f, 2.f);
		});
		float change_max = 0.f;
		double change_sum = 0.0;
		u32 change_5 = 0, change_20 = 0;
		for (u32 step = 0; step < SKY_EVALUATIONS && !Cancelled(); ++step)
		{
			for_patches([&](u32 pi, u32)
			{
				const Patch& c = patches[pi];
				if (!c.placed)
					return;
				float sum = c.c1;
				const Link* l = links[c.link_thread].data() + c.link_first;
				for (u32 i = 0; i < c.link_count; ++i)
					if (l[i].target & LINK_WITH)
						sum += l[i].weight * v_mean[l[i].target & LINK_INDEX] * patches[l[i].target & LINK_INDEX].f;
				a1[pi] = sum;
			});
			for_patches([&](u32 pi, u32)
			{
				Patch& c = patches[pi];
				if (idle(c.key))
					return;
				float with, without;
				pooled(pi, a1, a0, with, without, true);
				c.valued = without > PATCH_FLOOR ? 1 : 0;
				c.f_next = c.valued ? clampr(with / without, 0.f, 2.f) : 1.f;
			});
			change_max = 0.f;
			change_sum = 0.0;
			change_5 = change_20 = 0;
			for (Patch& c : patches)
			{
				const float change = _abs(c.f_next - c.f);
				change_max = _max(change_max, change);
				change_sum += change;
				change_5 += change > .05f ? 1 : 0;
				change_20 += change > .2f ? 1 : 0;
				c.f = c.f_next;
			}
		}
		if (Cancelled())
			return false;
		if (traced)
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				const Ivector3 at = key_cell(c.key);
				if (_abs(at.x - trace_cell.x) > 3 || _abs(at.y - trace_cell.y) > 3 || _abs(at.z - trace_cell.z) > 3)
					continue;
				string256 text;
				xr_sprintf(text, "*   tree shade trace: around: cell %d %d %d axis %u%s: %u records, mean %.4f, %s, own sky "
				                 "visibility without the trees %.4f, sky factor %.3f",
				           at.x, at.y, at.z, u32(c.key & 7), c.key & CLASS_INDOOR ? " indoor" : "", c.n, v_mean[pi],
				           c.buried ? "rays not used" : c.placed ? "rays" : "no rays", c.a0, c.f);
				trace_lines.push_back(text);
			}
		if (traced)
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				if ((c.key & CLASS_INDOOR) || !trace_patch(c))
					continue;
				const Ivector3 at = key_cell(c.key);
				float with, without;
				pooled(pi, a1, a0, with, without, true);
				string1024 text;
				xr_sprintf(text, "*   tree shade trace: patch of cell %d %d %d axis %u: %s, own with / without %.4f / %.4f, "
				                 "pooled %.4f / %.4f, sky factor %.3f; neighbours:",
				           at.x, at.y, at.z, u32(c.key & 7), c.placed ? "has rays" : "no rays", a1[pi], a0[pi], with, without,
				           c.f);
				xr_string list = text;
				for (u32 k = 0; k < 4; ++k)
				{
					const u32 ni = next[size_t(pi) * 4 + k];
					if (ni == u32(-1))
						continue;
					const Ivector3 nb = key_cell(patches[ni].key);
					xr_sprintf(text, " [%d %d %d: mean %.4f, factor %.3f%s]", nb.x, nb.y, nb.z, v_mean[ni], patches[ni].f,
					           patches[ni].placed ? "" : ", no rays");
					list += text;
				}
				trace_lines.push_back(list);
			}
		// With BakeInputs::shade_oracle (the factors a reference bake gives, r__sgi_compare's): per patch its entry
		// there, and the sky visibility with the trees its rays bring when the patches they end on have those factors.
		const ShadeGrid& oracle = m_inputs.shade_oracle;
		const bool checked = oracle.Count() != 0;
		xr_vector<u32> oracle_entry(checked ? all_count : 0, u32(-1));
		xr_vector<float> a1_true(checked ? all_count : 0, 0.f);
		auto oracle_sky = [&](u32 pi) { return oracle_entry[pi] != u32(-1) ? ShadeSky(oracle.sky[oracle_entry[pi]]) : 1.f; };
		auto oracle_sun = [&](u32 pi, u32 k)
		{ return oracle_entry[pi] != u32(-1) ? ShadeSun(oracle.sun[size_t(oracle_entry[pi]) * K + k]) : 1.f; };
		if (checked)
		{
			ShadeIndex lookup(oracle);
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				if (c.key & CLASS_INDOOR)
					continue;
				const Ivector3 cell = key_cell(c.key);
				const u32 axis = u32(c.key & 7);
				Fvector at, n;
				at.set((float(cell.x) + .501f) * SHADE_CELL, (float(cell.y) + .501f) * SHADE_CELL,
				       (float(cell.z) + .501f) * SHADE_CELL);
				n.set(0.f, 0.f, 0.f);
				(&n.x)[axis / 2] = axis & 1 ? -1.f : 1.f;
				u32 entry[8];
				float weight[8];
				if (lookup.Corners(at, n, entry, weight) && weight[0] > .9f)
					oracle_entry[pi] = entry[0];
			}
			for_patches([&](u32 pi, u32)
			{
				const Patch& c = patches[pi];
				if (!c.placed)
					return;
				float sum = c.c1;
				const Link* l = links[c.link_thread].data() + c.link_first;
				for (u32 i = 0; i < c.link_count; ++i)
					if (l[i].target & LINK_WITH)
						sum += l[i].weight * v_mean[l[i].target & LINK_INDEX] * oracle_sky(l[i].target & LINK_INDEX);
				a1_true[pi] = sum;
			});
		}
		const u32 ms_sky = timer.GetElapsed_ms();

		// The sun bounce factors, hour by hour, the same way: a patch's sun bounce with the trees (the areas' and the
		// hit patches' direct sun, and those patches' own bounce scaled by their factor of the hour) over its sun
		// bounce without. The pooled sums of the last evaluation are kept (as half floats) to draw each hour's factor
		// to the day's.
		xr_vector<u16> b_with, b_bare;
		xr_vector<float> own_day; // per patch: the day's sun bounce from its own rays without the trees
		// Per patch, the day's sun bounce from its own rays with the trees: as solved, and with the oracle's factors on
		// the bounce of the patches they end on.
		xr_vector<float> own_with_day, true_with_day;
		// The check against the oracle hour by hour: per thread (and one more for the stored factors) and way (rays
		// with the oracle's factors on the hit patches' bounce, rays as solved, stored), by the patch's reference
		// mean sky visibility: patch hours, and those whose hemi is over 8 and over 16 bytes off the oracle's.
		static const u32 CHECK_BINS = 5;
		struct HourCheck
		{
			u64 n[CHECK_BINS] = {}, over8[CHECK_BINS] = {}, over16[CHECK_BINS] = {};
		};
		xr_vector<HourCheck> hour_checks((threads + 1) * 3);
		auto hour_check = [&](HourCheck& to, u32 pi, u32 k, float factor)
		{
			static const float CHECK_EDGES[CHECK_BINS - 1] = {.01f, .03f, .1f, .3f};
			const float sky = v_mean[pi] * oracle_sky(pi), bounce = 3.f * t_mean[size_t(pi) * K + k];
			auto hemi = [&](float v)
			{ return m_inputs.shade_scale * Encode(_max(v, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma) * 255.f; };
			const float off =
			    _abs(hemi(sky + bounce * clampr(factor, 0.f, 2.f)) - hemi(sky + bounce * oracle_sun(pi, k)));
			u32 b = 0;
			while (b < CHECK_BINS - 1 && sky >= CHECK_EDGES[b])
				b++;
			to.n[b]++;
			to.over8[b] += off > 8.f ? 1 : 0;
			to.over16[b] += off > 16.f ? 1 : 0;
		};
		xr_vector<float> true_hour(checked ? all_count : 0, 0.f);
		xr_vector<u8> stored_sun(checked && sun ? size_t(all_count) * K : 0, PackShadeSun(1.f)); // as written
		if (sun)
		{
			b_with.assign(size_t(all_count) * K, 0);
			b_bare.assign(size_t(all_count) * K, 0);
			own_day.assign(all_count, 0.f);
			own_with_day.assign(all_count, 0.f);
			true_with_day.assign(checked ? all_count : 0, 0.f);
			// Per patch, of the hour: its factor; its sun bounce with the trees and without; of those the parts that
			// no patch's bounce enters (direct1, direct0); a patch's stored bounce times its factor.
			xr_vector<float> g(all_count), g_next(all_count), b1(all_count), b0(all_count);
			xr_vector<float> direct1(all_count), direct0(all_count), scaled(all_count);
			for (u32 k = 0; k < K && !Cancelled(); ++k)
			{
				for_patches([&](u32 pi, u32)
				{
					const Patch& c = patches[pi];
					b0[pi] = direct1[pi] = direct0[pi] = 0.f;
					if (!c.placed)
						return;
					float with = HalfToFloat(area_with[size_t(pi) * K + k]);
					float without = HalfToFloat(area_bare[size_t(pi) * K + k]);
					float all = without;
					const Link* l = links[c.link_thread].data() + c.link_first;
					for (u32 i = 0; i < c.link_count; ++i)
					{
						const u32 target = l[i].target, at = target & LINK_INDEX;
						const bool direct = !(target & LINK_FLAG);
						if ((target & LINK_WITH) && direct)
							with += l[i].weight * float(g_with[size_t(at) * K + k]) / 255.f;
						if (target & LINK_BARE)
						{
							const float sun_there = direct ? l[i].weight * float(g_bare[size_t(at) * K + k]) / 255.f : 0.f;
							without += sun_there;
							all += sun_there + l[i].weight * t_mean[size_t(at) * K + k];
						}
					}
					direct1[pi] = with;
					direct0[pi] = without;
					b0[pi] = all;
					own_day[pi] += all;
					if (checked)
					{
						float sum = with;
						for (u32 i = 0; i < c.link_count; ++i)
							if (l[i].target & LINK_WITH)
							{
								const u32 at = l[i].target & LINK_INDEX;
								sum += l[i].weight * t_mean[size_t(at) * K + k] * oracle_sun(at, k);
							}
						true_with_day[pi] += sum;
						true_hour[pi] = sum;
					}
				});
				for_patches([&](u32 pi, u32)
				{
					g[pi] = 1.f;
					if (idle(patches[pi].key))
						return;
					float with, without;
					pooled(pi, direct1, direct0, with, without, false);
					if (without > PATCH_FLOOR * .01f)
						g[pi] = clampr(with / without, 0.f, 2.f);
				});
				for (u32 step = 0; step < SUN_EVALUATIONS; ++step)
				{
					for_patches([&](u32 pi, u32) { scaled[pi] = g[pi] * t_mean[size_t(pi) * K + k]; });
					for_patches([&](u32 pi, u32)
					{
						const Patch& c = patches[pi];
						b1[pi] = 0.f;
						if (!c.placed)
							return;
						float sum = direct1[pi];
						const Link* l = links[c.link_thread].data() + c.link_first;
						for (u32 i = 0; i < c.link_count; ++i)
							if (l[i].target & LINK_WITH)
								sum += l[i].weight * scaled[l[i].target & LINK_INDEX];
						b1[pi] = sum;
					});
					for_patches([&](u32 pi, u32)
					{
						g_next[pi] = 1.f;
						if (idle(patches[pi].key))
							return;
						float with, without;
						pooled(pi, b1, b0, with, without, false);
						if (without > PATCH_FLOOR * .01f)
							g_next[pi] = clampr(with / without, 0.f, 2.f);
						if (step + 1 == SUN_EVALUATIONS)
						{
							b_with[size_t(pi) * K + k] = FloatToHalf(_max(with, 0.f));
							b_bare[size_t(pi) * K + k] = FloatToHalf(_max(without, 0.f));
						}
					});
					g.swap(g_next);
				}
				for_patches([&](u32 pi, u32) { own_with_day[pi] += b1[pi]; });
				if (traced)
					for (u32 pi = 0; pi < all_count; ++pi)
					{
						const Patch& c = patches[pi];
						const Ivector3 at = key_cell(c.key);
						const bool child = (c.key & CLASS_CHILD) != 0;
						const Ivector3 in = child ? Ivector3{at.x >> 1, at.y >> 1, at.z >> 1} : at;
						if (!c.placed || in.x != trace_cell.x || in.y != trace_cell.y || in.z != trace_cell.z ||
						    (child ? t_mean[size_t(pi) * K + k] <= 1e-4f : b0[pi] <= 1e-7f))
							continue;
						string1024 text;
						float with, without;
						pooled(pi, b1, b0, with, without, false);
						xr_sprintf(text, "*   tree shade trace: sun, %s cell %d %d %d axis %u%s, %u records, %u links, %02u h: "
						                 "records' mean bounce %.5f; "
						                 "without the trees %.5f (direct sun where its rays end %.5f, of it on areas %.5f), "
						                 "with them %.5f (direct %.5f, areas %.5f); pooled %.5f / %.5f, factor %.3f",
						           child ? "0.5 m" : "1 m", at.x, at.y, at.z, u32(c.key & 7),
						           c.key & CLASS_INDOOR ? " indoor" : "", c.n, c.link_count, k,
						           t_mean[size_t(pi) * K + k], b0[pi], direct0[pi],
						           HalfToFloat(area_bare[size_t(pi) * K + k]), b1[pi], direct1[pi],
						           HalfToFloat(area_with[size_t(pi) * K + k]), without, with, g[pi]);
						trace_lines.push_back(text);
						// The three patches that bring the most with the trees.
						const Link* l = links[c.link_thread].data() + c.link_first;
						u32 top[3] = {u32(-1), u32(-1), u32(-1)};
						float top_value[3] = {0.f, 0.f, 0.f};
						for (u32 i = 0; i < c.link_count; ++i)
						{
							if (!(l[i].target & LINK_WITH))
								continue;
							const u32 ti = l[i].target & LINK_INDEX;
							float value = l[i].weight * scaled[ti];
							if (!(l[i].target & LINK_FLAG))
								value += l[i].weight * float(g_with[size_t(ti) * K + k]) / 255.f;
							for (u32 j = 0; j < 3; ++j)
								if (value > top_value[j])
								{
									for (u32 m = 2; m > j; --m)
									{
										top[m] = top[m - 1];
										top_value[m] = top_value[m - 1];
									}
									top[j] = i;
									top_value[j] = value;
									break;
								}
						}
						for (u32 j = 0; j < 3 && top[j] != u32(-1); ++j)
						{
							const u32 ti = l[top[j]].target & LINK_INDEX;
							const Patch& t = patches[ti];
							const Ivector3 tc = key_cell(t.key);
							xr_sprintf(text, "*     brings %.5f: %s cell %d %d %d axis %u%s%s, weight %.5f, direct sun with the trees "
							                 "%.3f, without %.3f, its records' bounce %.5f, its factor %.3f",
							           top_value[j], t.key & CLASS_CHILD ? "0.5 m" : "1 m", tc.x, tc.y, tc.z, u32(t.key & 7),
							           t.key & CLASS_INDOOR ? " indoor" : "", l[top[j]].target & LINK_FLAG ? " collapsed" : "",
							           l[top[j]].weight, float(g_with[size_t(ti) * K + k]) / 255.f,
							           float(g_bare[size_t(ti) * K + k]) / 255.f, t_mean[size_t(ti) * K + k], g[ti]);
							trace_lines.push_back(text);
						}
					}
				if (checked)
					for_patches([&](u32 pi, u32 thread)
					{
						const Patch& c = patches[pi];
						if ((c.key & CLASS_INDOOR) || !c.placed || oracle_entry[pi] == u32(-1) || b0[pi] <= 1e-6f ||
						    t_mean[size_t(pi) * K + k] <= 1e-4f)
							return;
						hour_check(hour_checks[thread * 3], pi, k, true_hour[pi] / b0[pi]);
						hour_check(hour_checks[thread * 3 + 1], pi, k, b1[pi] / b0[pi]);
					});
			}
		}
		if (Cancelled())
			return false;
		const u32 ms_sun = timer.GetElapsed_ms();

		u32 placed = 0, filled = 0, topped = 0, topped_dim = 0;
		u64 link_count = 0;
		const u32 BINS = 5;
		const float EDGES[BINS - 1] = {.01f, .03f, .1f, .3f};
		xr_vector<float> ratio[BINS], sun_ratio[BINS];
		const u32 HIST = 7;
		const float HIST_EDGES[HIST - 1] = {.25f, .5f, .75f, .9f, .98f, 1.02f};
		u32 hist[HIST] = {}, sun_hist[HIST] = {};
		auto hist_of = [&](float f)
		{
			u32 h = 0;
			while (h < HIST - 1 && f >= HIST_EDGES[h])
				h++;
			return h;
		};
		const u8 one = PackShadeSun(1.f);
		u32 sun_hourly = 0;
		auto hemi_bytes = [&](float v)
		{ return m_inputs.shade_scale * Encode(_max(v, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma) * 255.f; };
		// Patch pi's factor on the sun bounce of each stored hour; day: whether it has a day's factor (day_factor).
		auto sun_factors = [&](u32 pi, float factor[SUN_HOURS], bool& day, float& day_factor)
		{
			float day_with = 0.f, day_bare = 0.f;
			for (u32 k = 0; k < K; ++k)
			{
				day_with += sun ? HalfToFloat(b_with[size_t(pi) * K + k]) : 0.f;
				day_bare += sun ? HalfToFloat(b_bare[size_t(pi) * K + k]) : 0.f;
			}
			day = day_bare > PATCH_FLOOR;
			day_factor = day ? clampr(day_with / day_bare, 0.f, 2.f) : 1.f;
			const float shrink = SHADE_HOUR_SHRINK * day_bare / float(K);
			const float capped_day = _min(day_factor, PATCH_FACTOR_MAX);
			for (u32 k = 0; k < K; ++k)
				factor[k] = day ? clampr((HalfToFloat(b_with[size_t(pi) * K + k]) + shrink * capped_day) /
				                             (HalfToFloat(b_bare[size_t(pi) * K + k]) + shrink),
				                         0.f, PATCH_FACTOR_MAX)
				                : 1.f;
		};
		// Patch pi's sun bytes into cell; whether it has a day's factor (day, day_factor), its records' mean sun bounce
		// of the day (stored_day); returns whether the bytes differ by the hour.
		auto pack_sun = [&](u32 pi, const Patch& c, ShadeCell& cell, bool& day, float& day_factor, float& stored_day)
		{
			float factor[SUN_HOURS];
			sun_factors(pi, factor, day, day_factor);
			stored_day = 0.f;
			for (u32 k = 0; k < K; ++k)
				stored_day += t_mean[size_t(pi) * K + k];
			if (sun && (c.key & CLASS_CHILD) && (c.key & CLASS_INDOOR))
			{
				const Ivector3 at = key_cell(c.key);
				const auto it = index.find(patch_key(Ivector3{at.x >> 1, at.y >> 1, at.z >> 1}, u32(c.key & 7),
				                                     (c.key & CLASS_INDOOR) != 0));
				float above[SUN_HOURS], above_factor;
				bool above_day = false;
				if (it != index.end())
					sun_factors(it->second, above, above_day, above_factor);
				if (above_day)
				{
					for (u32 k = 0; k < K; ++k)
					{
						const float own = HalfToFloat(b_bare[size_t(pi) * K + k]);
						const float prior = PATCH_CHILD_PRIOR * t_mean[size_t(pi) * K + k];
						if (own + prior > 0.f)
							factor[k] = (factor[k] * own + above[k] * prior) / (own + prior);
					}
					if (!day)
						day_factor = _min(above_factor, PATCH_FACTOR_MAX);
					day = true;
				}
			}
			const float capped_day = _min(day_factor, PATCH_FACTOR_MAX);
			const float darkest = c.v_min * _min(c.f, PATCH_FACTOR_MAX);
			bool hourly = false;
			for (u32 k = 0; k < K && day; ++k)
			{
				cell.sun[k] = PackShadeSun(factor[k]);
				const float bounce = PATCH_HOUR_WEIGHT * t_mean[size_t(pi) * K + k];
				hourly = hourly || _abs(hemi_bytes(darkest + bounce * factor[k]) - hemi_bytes(darkest + bounce * capped_day)) >
				                       PATCH_HOUR_BYTES;
			}
			if (!hourly)
				for (u32 k = 0; k < K; ++k)
					cell.sun[k] = day ? PackShadeSun(capped_day) : one;
			return hourly;
		};
		// The sky factor a finer patch stores: its own, an indoor one's leaning on its patch's as its sun factors do.
		auto child_sky = [&](u32 pi)
		{
			const Patch& c = patches[pi];
			const float own = _min(c.f, PATCH_FACTOR_MAX);
			if (!(c.key & CLASS_INDOOR))
				return own;
			const Ivector3 at = key_cell(c.key);
			const auto it = index.find(patch_key(Ivector3{at.x >> 1, at.y >> 1, at.z >> 1}, u32(c.key & 7),
			                                     (c.key & CLASS_INDOOR) != 0));
			if (it == index.end() || !patches[it->second].valued)
				return own;
			const float prior = PATCH_CHILD_PRIOR * v_mean[pi];
			return (own * a0[pi] + _min(patches[it->second].f, PATCH_FACTOR_MAX) * prior) / _max(a0[pi] + prior, 1e-12f);
		};
		u32 fine_placed = 0;
		for (u32 pi = patch_count; pi < all_count; ++pi)
		{
			const Patch& c = patches[pi];
			if (!c.placed || !c.valued)
				continue;
			ShadeCell cell = {key_cell(c.key), u32(c.key & 7), PackShadeSky(child_sky(pi)), {}, 0.f};
			bool day;
			float day_factor, stored_day;
			pack_sun(pi, c, cell, day, day_factor, stored_day);
			(c.key & CLASS_INDOOR ? m_shade_indoor_fine_cells : m_shade_fine_cells).push_back(cell);
			fine_placed++;
			link_count += c.link_count;
		}
		u32 indoor_placed = 0, indoor_buried = 0, indoor_hourly = 0;
		for (u32 pi = 0; pi < patch_count; ++pi)
		{
			const Patch& c = patches[pi];
			if (c.key & CLASS_INDOOR)
			{
				if (idle(c.key) || !c.valued)
					continue;
				ShadeCell cell = {key_cell(c.key), u32(c.key & 7), PackShadeSky(_min(c.f, PATCH_FACTOR_MAX)), {}, 0.f};
				bool day;
				float day_factor, stored_day;
				indoor_hourly += pack_sun(pi, c, cell, day, day_factor, stored_day) ? 1 : 0;
				m_shade_indoor_cells.push_back(cell);
				indoor_placed += c.placed;
				indoor_buried += c.buried;
				link_count += c.link_count;
				continue;
			}
			placed += c.placed;
			topped += c.topped ? 1 : 0;
			topped_dim += c.topped == 2 ? 1 : 0;
			link_count += c.link_count;
			if (!c.valued)
				continue;
			filled += c.placed ? 0 : 1;
			ShadeCell cell = {key_cell(c.key), u32(c.key & 7), PackShadeSky(_min(c.f, PATCH_FACTOR_MAX)), {}, 0.f};
			bool day;
			float day_factor, stored_day;
			const bool hourly = pack_sun(pi, c, cell, day, day_factor, stored_day);
			sun_hourly += hourly ? 1 : 0;
			if (checked && sun)
				for (u32 k = 0; k < K; ++k)
				{
					stored_sun[size_t(pi) * K + k] = cell.sun[k];
					if (c.placed && oracle_entry[pi] != u32(-1) && t_mean[size_t(pi) * K + k] > 1e-4f)
						hour_check(hour_checks[threads * 3 + 2], pi, k, ShadeSun(cell.sun[k]));
				}
			m_shade_cells.push_back(cell);
			hist[hist_of(c.f)]++;
			if (day)
				sun_hist[hist_of(day_factor)]++;
			u32 b = 0;
			while (b < BINS - 1 && v_mean[pi] >= EDGES[b])
				b++;
			if (c.placed && v_mean[pi] > 1e-6f)
				ratio[b].push_back(c.a0 / v_mean[pi]);
			if (c.placed && sun && stored_day > 1e-6f)
				sun_ratio[b].push_back(own_day[pi] / stored_day);
		}
		Counters sum;
		for (const Counters& cn : counters)
		{
			sum.rays_with += cn.rays_with;
			sum.rays_bare += cn.rays_bare;
			sum.sun_with += cn.sun_with;
			sum.sun_bare += cn.sun_bare;
			sum.dropped += cn.dropped;
			sum.covered += cn.covered;
			sum.exposures += cn.exposures;
			sum.sealed += cn.sealed;
			sum.buried += cn.buried;
			sum.brighter += cn.brighter;
			sum.area_suns += cn.area_suns;
			sum.miss_class += cn.miss_class;
			sum.miss_axis += cn.miss_axis;
			sum.miss_corner += cn.miss_corner;
			sum.miss_twin += cn.miss_twin;
			sum.miss_none += cn.miss_none;
			sum.miss_bare += cn.miss_bare;
			for (u32 e = 0; e < ENDS; ++e)
				sum.ends[e] += cn.ends[e];
		}
		const float rays = float(_max(sum.rays_with, u64(1)));
		xr_sprintf(line,
		           "*   tree shade patches: %u lit outdoor records and %u indoor lattice samples in %u outdoor and %u indoor "
		           "patches (%.1f m cell, normal axis); %u outdoor patches with %u rays (%u of them with %u, %u dim ones "
		           "with %u), %u more take their neighbours' factor, %u without one; candidate points left out: %u inside "
		           "geometry without the "
		           "trees, %u with them",
		           records, records_indoor, outdoor, patch_count - outdoor, SHADE_CELL, placed, PATCH_RAYS,
		           topped - topped_dim, PATCH_RAYS + PATCH_TOPUP, topped_dim, PATCH_RAYS + PATCH_TOPUP_DIM, filled,
		           outdoor - placed - filled, sum.dropped, sum.covered);
		m_shade_check_log.push_back(line);
		if (indoor_lit)
		{
			xr_sprintf(line,
			           "*   tree shade patches: indoor: %u of %u patches stored (%u with rays, %u of them with rays not used, "
			           "%u with a sun factor per hour), %u finer ones stored",
			           u32(m_shade_indoor_cells.size()), patch_count - outdoor, indoor_placed, indoor_buried, indoor_hourly,
			           u32(m_shade_indoor_fine_cells.size()));
			m_shade_check_log.push_back(line);
		}
		{
			u64 lifted = 0, facing = 0;
			for (const ThreadStats& t : stats)
			{
				lifted += u64(t.lifted);
				facing += u64(t.facing);
			}
			xr_sprintf(line,
			           "*   tree shade patches: candidate points moved off another surface they lie on %llu, moved beyond a "
			           "surface facing them %llu, left out under such a surface with a solid beyond %u; patches whose rays see "
			           "far less without the trees than their records store (rays not used) %u, far more (kept) %u",
			           lifted, facing, sum.sealed, sum.buried, sum.brighter);
			m_shade_check_log.push_back(line);
		}
		for (const xr_string& l : trace_lines)
			m_shade_check_log.push_back(l);
		xr_sprintf(line,
		           "*   tree shade patches: %llu rays with the trees (sky %.1f%%, a patch %.1f%%, a tree %.1f%%, a surface "
		           "without records %.1f%%, an opaque back face %.1f%%, below the horizon %.1f%%), %llu traced again "
		           "without them on the tree-free ray model (%u triangles); %u areas of triangles (%u not tree-type), %u "
		           "exposures and %u direct suns taken; %llu links (%.1f a patch with rays, %.0f MB)",
		           sum.rays_with, float(sum.ends[END_SKY]) / rays * 100.f, float(sum.ends[END_PATCH]) / rays * 100.f,
		           float(sum.ends[END_TREE]) / rays * 100.f, float(sum.ends[END_FALLBACK]) / rays * 100.f,
		           float(sum.ends[END_BACK]) / rays * 100.f, float(sum.ends[END_DARK]) / rays * 100.f, sum.rays_bare,
		           u32(bare.tri.size()), area_count, surface_areas, sum.exposures, sum.area_suns, link_count,
		           float(link_count) / float(_max(placed, 1u)), double(link_count * sizeof(Link)) / 1048576.0);
		m_shade_check_log.push_back(line);
		xr_sprintf(line,
		           "*   tree shade patches: sun rays %llu with the trees and %llu without (the patches' and the areas')%s; "
		           "hits (both states) on a triangle without a patch of records of its cell, axis and class: %llu took the "
		           "other class's patch, %llu one of another axis of the normal, %llu one at a corner of the triangle, "
		           "%llu its twin's other side's, %llu found none on a triangle that takes samples, %llu none on one that "
		           "takes none",
		           sum.sun_with, sum.sun_bare, sun ? "" : " (sun positions unknown, no sun)", sum.miss_class, sum.miss_axis,
		           sum.miss_corner, sum.miss_twin, sum.miss_none, sum.miss_bare);
		m_shade_check_log.push_back(line);
		auto medians = [&](xr_vector<float>* list, LPSTR text, u32 size)
		{
			text[0] = 0;
			for (u32 b = 0; b < BINS; ++b)
			{
				string128 part;
				float median = 0.f;
				if (!list[b].empty())
				{
					std::nth_element(list[b].begin(), list[b].begin() + list[b].size() / 2, list[b].end());
					median = list[b][list[b].size() / 2];
				}
				if (b < BINS - 1)
					xr_sprintf(part, "%s< %.2f: %.2f (%u)", b ? ", " : "", EDGES[b], median, u32(list[b].size()));
				else
					xr_sprintf(part, ", from %.2f: %.2f (%u)", EDGES[b - 1], median, u32(list[b].size()));
				xr_strcat(text, size, part);
			}
		};
		string512 text;
		medians(ratio, text, sizeof(text));
		xr_sprintf(line,
		           "*   tree shade patches: sky visibility from a patch's rays without the trees over its records' mean, "
		           "median by that mean (patches): %s",
		           text);
		m_shade_check_log.push_back(line);
		medians(sun_ratio, text, sizeof(text));
		xr_sprintf(line,
		           "*   tree shade patches: the day's sun bounce from a patch's rays without the trees over its records' "
		           "mean, median by mean stored sky visibility (patches): %s",
		           text);
		m_shade_check_log.push_back(line);
		xr_sprintf(line,
		           "*   tree shade patches: sky factors < 0.25: %u, < 0.50: %u, < 0.75: %u, < 0.90: %u, < 0.98: %u, < 1.02: "
		           "%u, more: %u; the day's sun bounce factors: %u, %u, %u, %u, %u, %u, %u",
		           hist[0], hist[1], hist[2], hist[3], hist[4], hist[5], hist[6], sun_hist[0], sun_hist[1], sun_hist[2],
		           sun_hist[3], sun_hist[4], sun_hist[5], sun_hist[6]);
		m_shade_check_log.push_back(line);
		xr_sprintf(line,
		           "*   tree shade patches: %u evaluations of the sky factors, the last changed them by %.4f on average, "
		           "%.3f at most, %u by more than 0.05, %u by more than 0.2; %u evaluations of the sun bounce factors per "
		           "hour; neighbours pooled with weight %.2f; %u patches store a sun bounce factor per hour; %u patches "
		           "refined into %u of %.2f m with records, %u of those stored (%u ms of the rays)",
		           SKY_EVALUATIONS, float(change_sum / double(_max(outdoor, 1u))), change_max, change_5, change_20,
		           SUN_EVALUATIONS, pool, sun_hourly, refined_count, all_count - patch_count, SHADE_CELL * .5f, fine_placed,
		           ms_rays - ms_coarse);
		m_shade_check_log.push_back(line);
		{
			// Where the patches open to the sky without the trees get their sky visibility with them, by their own
			// ratio of the two.
			double sums[BINS][6] = {};
			u32 counts[BINS] = {};
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				if ((c.key & CLASS_INDOOR) || !c.placed || v_mean[pi] < .3f || a0[pi] <= PATCH_FLOOR)
					continue;
				const float own = a1[pi] / a0[pi];
				u32 b = 0;
				while (b < BINS - 1 && own >= EDGES[b])
					b++;
				const double parts[6] = {a0[pi], a1[pi], part_sky[pi], part_tree[pi], part_area[pi], a1[pi] - c.c1};
				for (u32 i = 0; i < 6; ++i)
					sums[b][i] += parts[i];
				counts[b]++;
			}
			xr_string list;
			for (u32 b = 0; b < BINS; ++b)
			{
				const double n = double(_max(counts[b], 1u)), all = _max(sums[b][1], 1e-12);
				string256 part;
				xr_sprintf(part, "%s%s %.2f: %u patches, without %.4f, with %.5f: sky %.0f%%, trees %.0f%% (from their "
				                 "areas %.0f%%), other surfaces without records %.0f%%, patches %.0f%%",
				           b ? "; " : "", b < BINS - 1 ? "<" : "from", EDGES[_min(b, BINS - 2)], counts[b], sums[b][0] / n,
				           sums[b][1] / n, sums[b][2] / all * 100.0, sums[b][3] / all * 100.0, sums[b][4] / all * 100.0,
				           (sums[b][1] - sums[b][5] - sums[b][2] - sums[b][3]) / all * 100.0, sums[b][5] / all * 100.0);
				list += part;
			}
			xr_sprintf(line, "*   tree shade patches: patches of mean stored sky visibility from 0.3, by their own rays' sky "
			                 "visibility with the trees over without: %s",
			           list.c_str());
			m_shade_check_log.push_back(line);
		}
		if (checked)
		{
			// By the patch's mean sky visibility in the reference (its stored mean times the oracle's factor): the
			// factor from its rays with the oracle's factors on the patches they end on, from its rays as solved, and
			// as stored (pooled), each over the oracle's; the same of the day's sun bounce.
			xr_vector<float> sky_ratio[BINS][3], day_ratio[BINS][3];
			u32 found = 0;
			for (u32 pi = 0; pi < patch_count; ++pi)
			{
				const Patch& c = patches[pi];
				if ((c.key & CLASS_INDOOR) || !c.placed || oracle_entry[pi] == u32(-1))
					continue;
				found++;
				const float fo = oracle_sky(pi);
				u32 b = 0;
				while (b < BINS - 1 && v_mean[pi] * fo >= EDGES[b])
					b++;
				if (fo > 1e-4f && a0[pi] > PATCH_FLOOR)
				{
					sky_ratio[b][0].push_back(a1_true[pi] / a0[pi] / fo);
					sky_ratio[b][1].push_back(a1[pi] / a0[pi] / fo);
					sky_ratio[b][2].push_back(c.f / fo);
				}
				if (!sun)
					continue;
				float stored = 0.f, stored_with = 0.f, pooled_with = 0.f, pooled_bare = 0.f;
				for (u32 k = 0; k < K; ++k)
				{
					stored += t_mean[size_t(pi) * K + k];
					stored_with += t_mean[size_t(pi) * K + k] * oracle_sun(pi, k);
					pooled_with += HalfToFloat(b_with[size_t(pi) * K + k]);
					pooled_bare += HalfToFloat(b_bare[size_t(pi) * K + k]);
				}
				if (stored > 1e-6f && stored_with > stored * 1e-4f && own_day[pi] > 1e-6f && pooled_bare > 1e-6f)
				{
					const float go = stored_with / stored;
					day_ratio[b][0].push_back(true_with_day[pi] / own_day[pi] / go);
					day_ratio[b][1].push_back(own_with_day[pi] / own_day[pi] / go);
					day_ratio[b][2].push_back(pooled_with / pooled_bare / go);
				}
			}
			auto row = [&](xr_vector<float> (*lists)[3], xr_string& out)
			{
				out.clear();
				for (u32 b = 0; b < BINS; ++b)
				{
					float m[3][3] = {};
					for (u32 i = 0; i < 3; ++i)
					{
						xr_vector<float>& v = lists[b][i];
						if (v.empty())
							continue;
						std::sort(v.begin(), v.end());
						m[i][0] = v[v.size() / 4];
						m[i][1] = v[v.size() / 2];
						m[i][2] = v[v.size() * 3 / 4];
					}
					string256 part;
					xr_sprintf(part, "%s%s %.2f (%u): %.2f %.2f %.2f | %.2f %.2f %.2f | %.2f %.2f %.2f", b ? "; " : "",
					           b < BINS - 1 ? "<" : "from", EDGES[_min(b, BINS - 2)], u32(lists[b][0].size()), m[0][0],
					           m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]);
					out += part;
				}
			};
			{
				// The same against the oracle by where a patch's factors come from (its own rays, its neighbours', none
				// stored), weighted by its records: the patch mean's hemi at night, and at its worst hour with the
				// oracle's sky, over 8 and over 16 bytes off the oracle's.
				static const char* const SOURCES[3] = {"own rays", "the neighbours'", "no factor"};
				auto hemi = [&](float v)
				{ return m_inputs.shade_scale * Encode(_max(v, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma) * 255.f; };
				u64 by_source[3][5] = {};
				for (u32 pi = 0; pi < patch_count; ++pi)
				{
					const Patch& c = patches[pi];
					if ((c.key & CLASS_INDOOR) || oracle_entry[pi] == u32(-1))
						continue;
					const u32 source = c.placed ? 0 : c.valued ? 1 : 2;
					const float fo = oracle_sky(pi), sky = v_mean[pi] * fo;
					const float night = _abs(hemi(v_mean[pi] * (c.valued ? c.f : 1.f)) - hemi(sky));
					float worst = 0.f;
					for (u32 k = 0; k < K && sun; ++k)
					{
						const float bounce = 3.f * t_mean[size_t(pi) * K + k];
						worst = _max(worst, _abs(hemi(sky + bounce * ShadeSun(stored_sun[size_t(pi) * K + k])) -
						                         hemi(sky + bounce * oracle_sun(pi, k))));
					}
					u64* to = by_source[source];
					to[0] += c.n;
					to[1] += night > 8.f ? c.n : 0;
					to[2] += night > 16.f ? c.n : 0;
					to[3] += worst > 8.f ? c.n : 0;
					to[4] += worst > 16.f ? c.n : 0;
				}
				xr_string list;
				for (u32 i = 0; i < 3; ++i)
				{
					string256 part;
					xr_sprintf(part, "%s%s: %llu records, night %llu / %llu, worst hour %llu / %llu", i ? "; " : "", SOURCES[i],
					           by_source[i][0], by_source[i][1], by_source[i][2], by_source[i][3], by_source[i][4]);
					list += part;
				}
				xr_sprintf(line, "*   tree shade check against the oracle, records in patches whose mean's hemi is over 8 / 16 "
				                 "bytes off the oracle's, by where the patch's factors come from: %s",
				           list.c_str());
				m_shade_check_log.push_back(line);
			}
			if (sun)
			{
				// Record by record: the hemi with the oracle's sky factor and the stored sun factors of the record's
				// patch against the same with the oracle's sun factors, at the hour they differ most. Records over 16
				// bytes by that hour and by the oracle's factor there, lighter and darker apart.
				auto hemi = [&](float v)
				{ return m_inputs.shade_scale * Encode(_max(v, 0.f), m_inputs.shade_anchor, m_inputs.shade_gamma) * 255.f; };
				u64 seen = 0, over8 = 0, over16 = 0, by_hour[2][SUN_HOURS] = {}, by_factor[2][4] = {}, by_source[2] = {};
				u64 by_share[2][4] = {};
				xr_vector<u32> patch_over(patch_count, 0); // per patch: its records over 16 bytes
				xr_vector<u8> patch_hour(patch_count, 0); // and the hour of the last of them, + 24 when darker
				for_records([&](const Fvector& at, const Fvector& n, float v, const u32* stored, u32 info, bool indoor)
				{
					if (indoor)
						return;
					const auto it = index.find(patch_key(shade_cell(at), ColourAxis(n), false));
					if (it == index.end())
						return;
					const u32 pi = it->second;
					const Patch& c = patches[pi];
					if (!c.valued || oracle_entry[pi] == u32(-1))
						return;
					const float sky = v * oracle_sky(pi);
					float worst = 0.f, worst_oracle = 1.f, worst_share = 1.f;
					u32 hour = 0;
					for (u32 k = 0; k < K; ++k)
					{
						const float bounce = 3.f * UnpackSun(scene, stored, info, k);
						if (bounce <= 1e-5f)
							continue;
						const float go = oracle_sun(pi, k);
						const float off =
						    hemi(sky + bounce * ShadeSun(stored_sun[size_t(pi) * K + k])) - hemi(sky + bounce * go);
						if (_abs(off) > _abs(worst))
						{
							worst = off;
							worst_oracle = go;
							worst_share = bounce / _max(3.f * t_mean[size_t(pi) * K + k], 1e-6f);
							hour = k;
						}
					}
					seen++;
					over8 += _abs(worst) > 8.f ? 1 : 0;
					if (_abs(worst) <= 16.f)
						return;
					over16++;
					const u32 side = worst > 0.f ? 0 : 1;
					by_hour[side][hour]++;
					by_factor[side][worst_oracle < .1f ? 0 : worst_oracle < .5f ? 1 : worst_oracle < .9f ? 2 : 3]++;
					by_share[side][worst_share < 1.5f ? 0 : worst_share < 3.f ? 1 : worst_share < 6.f ? 2 : 3]++;
					by_source[c.placed ? 0 : 1]++;
					patch_over[pi]++;
					patch_hour[pi] = u8(hour + (side ? K : 0));
				});
				{
					xr_vector<u32> top;
					for (u32 pi = 0; pi < patch_count; ++pi)
						if (patch_over[pi])
							top.push_back(pi);
					std::sort(top.begin(), top.end(), [&](u32 a, u32 b)
					{ return patch_over[a] != patch_over[b] ? patch_over[a] > patch_over[b] : a < b; });
					xr_sprintf(line, "*   tree shade check against the oracle: the records over 16 bytes lie in %u patches; "
					                 "the 40 with the most:",
					           u32(top.size()));
					m_shade_check_log.push_back(line);
					for (u32 i = 0; i < top.size() && i < 40; ++i)
					{
						const u32 pi = top[i], k = patch_hour[pi] % K;
						const Patch& c = patches[pi];
						const Ivector3 at = key_cell(c.key);
						xr_sprintf(line, "*     cell %d %d %d axis %u: %u of %u records, hour %u %s: stored factor %.3f, oracle's "
						                 "%.3f; the patch's mean sun bounce there %.5f, mean sky visibility %.4f, sky factor "
						                 "%.3f (oracle's %.3f), %s",
						           at.x, at.y, at.z, u32(c.key & 7), patch_over[pi], c.n, k,
						           patch_hour[pi] >= K ? "darker" : "lighter", ShadeSun(stored_sun[size_t(pi) * K + k]),
						           oracle_sun(pi, k), t_mean[size_t(pi) * K + k], v_mean[pi], c.f, oracle_sky(pi),
						           c.placed ? "own rays" : "no own rays");
						m_shade_check_log.push_back(line);
					}
				}
				xr_string hours[2];
				for (u32 side = 0; side < 2; ++side)
					for (u32 k = 0; k < K; ++k)
					{
						string32 part;
						xr_sprintf(part, "%s%llu", k ? " " : "", by_hour[side][k]);
						hours[side] += part;
					}
				xr_sprintf(line, "*   tree shade check against the oracle, record by record, stored sun factors against the "
				                 "oracle's (its sky, no blend): %llu records, %llu over 8 bytes at their worst hour, %llu "
				                 "over 16 (%llu of them in patches without own rays)",
				           seen, over8, over16, by_source[1]);
				m_shade_check_log.push_back(line);
				xr_sprintf(line, "*     those over 16 bytes by the hour, lighter than the oracle: %s; darker: %s",
				           hours[0].c_str(), hours[1].c_str());
				m_shade_check_log.push_back(line);
				xr_sprintf(line, "*     by the oracle's factor at that hour (< 0.1, < 0.5, < 0.9, more), lighter: %llu %llu %llu "
				                 "%llu; darker: %llu %llu %llu %llu; by the record's sun bounce over its patch's mean at that "
				                 "hour (< 1.5, < 3, < 6, more), lighter: %llu %llu %llu %llu; darker: %llu %llu %llu %llu",
				           by_factor[0][0], by_factor[0][1], by_factor[0][2], by_factor[0][3], by_factor[1][0], by_factor[1][1],
				           by_factor[1][2], by_factor[1][3], by_share[0][0], by_share[0][1], by_share[0][2], by_share[0][3],
				           by_share[1][0], by_share[1][1], by_share[1][2], by_share[1][3]);
				m_shade_check_log.push_back(line);
			}
			xr_string out;
			row(sky_ratio, out);
			xr_sprintf(line, "*   tree shade check against the oracle (%u patches with an entry there), sky factor over the "
			                 "oracle's as quartiles (p25 p50 p75): own rays with the oracle's factors on the patches they "
			                 "end on | own rays as solved | stored; by the patch's reference mean sky visibility: %s",
			           found, out.c_str());
			m_shade_check_log.push_back(line);
			if (sun)
			{
				HourCheck sum_checks[3];
				for (size_t i = 0; i < hour_checks.size(); ++i)
					for (u32 b = 0; b < CHECK_BINS; ++b)
					{
						sum_checks[i % 3].n[b] += hour_checks[i].n[b];
						sum_checks[i % 3].over8[b] += hour_checks[i].over8[b];
						sum_checks[i % 3].over16[b] += hour_checks[i].over16[b];
					}
				xr_string hours;
				for (u32 b = 0; b < CHECK_BINS; ++b)
				{
					string256 part;
					xr_sprintf(part, "%s%s %.2f (%llu):", b ? "; " : "", b < BINS - 1 ? "<" : "from", EDGES[_min(b, BINS - 2)],
					           sum_checks[0].n[b]);
					hours += part;
					for (u32 i = 0; i < 3; ++i)
					{
						const double n = double(_max(sum_checks[i].n[b], u64(1)));
						xr_sprintf(part, "%s %.2f / %.2f", i ? " |" : "", double(sum_checks[i].over8[b]) / n * 100.0,
						           double(sum_checks[i].over16[b]) / n * 100.0);
						hours += part;
					}
				}
				xr_sprintf(line, "*   tree shade check against the oracle, patch hours whose hemi with the sun bounce (weight "
				                 "3) is over 8 / 16 bytes off the oracle's, in %%: own rays with the oracle's factors on the "
				                 "hit patches' bounce | own rays as solved | stored; by the patch's reference mean sky "
				                 "visibility (patch hours): %s",
				           hours.c_str());
				m_shade_check_log.push_back(line);
				row(day_ratio, out);
				xr_sprintf(line, "*   tree shade check against the oracle, the day's sun bounce factor the same way: %s",
				           out.c_str());
				m_shade_check_log.push_back(line);
			}
		}
		m_stats.ms_shade = timer.GetElapsed_ms();
		xr_sprintf(line,
		           "*   tree shade patches: tree-free ray model %u ms, patches %u ms, areas %u ms, rays %u ms, sky factors "
		           "%u ms, sun factors %u ms, total %u ms",
		           ms_model, ms_patches - ms_model, ms_areas - ms_patches, ms_rays - ms_areas, ms_sky - ms_rays,
		           ms_sun - ms_sky, m_stats.ms_shade);
		m_shade_check_log.push_back(line);
		return !Cancelled();
	}
}
