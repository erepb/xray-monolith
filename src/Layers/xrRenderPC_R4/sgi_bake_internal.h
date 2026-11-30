#pragma once

#include "sgi_bake.h"

#include <algorithm>

// Shared by the baker's translation units (sgi_bake*.cpp).
namespace sgi
{
	const float BAKE_LIFT = .005f;
	const float HIDDEN_BACK_FRAC = .25f;
	const u32 INFO_SHARE_BAKED = 255; // the share byte of a baked outdoor texel or vertex: the baked hemi alone

	const float DEBRIS_GAP = .02f;
	const float DEBRIS_COS = LOOKUP_COS; // debris takes its base's samples, which the lookup matches within this

	const u32 PORTAL_MAX = 8; // windows aimed at per sample
	const u32 PORTAL_ROUNDS = 4;
	const u32 PORTAL_DEPTH = 3; // quadtree splits below a grid cell
	const float PORTAL_FLOOR = .05f; // relative weight of a quadtree leaf no ray reached the window through

	const u32 SUN_STEPS = 4; // sun directions per stored hour, spread over the hour around it
	const u32 MAX_ALPHA_LAYERS = 32;
	const float ALPHA_STEP = .001f;

	// The canopy grid (Baker::BakeCanopy): rays per cell; cells above each colour grid cell; a ray darker than
	// CANOPY_DARK counts as fully shaded; a cell with fewer free directions than CANOPY_MIN_FREE is enclosed; the report
	// counts a cell as shaded below a mean of CANOPY_SHADED.
	const u32 CANOPY_RAYS = 64;
	const u32 CANOPY_ABOVE = 2;
	const float CANOPY_DARK = .01f;
	const u32 CANOPY_MIN_FREE = 8;
	const float CANOPY_SHADED = .9f;

	// A lattice point's clipped triangles form one patch within this angle of its normal and this far off its plane.
	const float PATCH_COS = .98480775f; // 10 degrees
	const float PATCH_SLAB = .03f;

	const float TEXEL_SPAN = 1.5f; // a texel bake point's smoothing radius covers at least this many of its texels,
	const float TEXEL_RADIUS_MAX = 2.f; // up to this radius, metres

	// The two bake points of a lattice zone site (Baker::ZoneSite) are lit apart when their baked sky visibility or their
	// mean bounced sun differs by ZONE_LIGHT_DIFF and by a factor ZONE_LIGHT_RATIO; the bricks around them are baked
	// (Baker::DetectZones, PlaceZones) and lit in every pass with ZONE_RAY_FACTOR times the rays. The light tested is
	// that of pass ZONE_DETECT_PASS (the last one when the bake has fewer), after its smoothing.
	const float ZONE_LIGHT_DIFF = .002f;
	const float ZONE_LIGHT_RATIO = 3.f;
	const u32 ZONE_RAY_FACTOR = 4;
	const u32 ZONE_DETECT_PASS = 1;
	// Neighbouring texels' bake points further apart than this many of their texels lie on different charts.
	const float ZONE_PAIR_SPAN = 2.f;
	inline bool LightApart(float a, float b)
	{
		const float lo = _min(a, b), hi = _max(a, b);
		return hi - lo >= ZONE_LIGHT_DIFF && hi >= ZONE_LIGHT_RATIO * lo;
	}

	// Ray spikes (Baker::SpikeStats): of the bake points lit above SPIKE_FLOOR of open sky (E / pi, or the daily sun /
	// SUN_HOURS), those where one ray carries SPIKE_SHARES of that light; from SPIKE_SHARES[1] on they are listed.
	const float SPIKE_FLOOR = .001f;
	const float SPIKE_SHARES[3] = {.1f, .25f, .5f};
	enum
	{
		SPIKE_PILOT,
		SPIKE_MAIN,
		SPIKE_WINDOW,
	};
	const LPCSTR spike_source_name[3] = {"pilot", "main", "window"};

	const LPCSTR class_name[3] = {"skipped", "opaque", "alpha-tested"};

	u32 PackNormal(const Fvector& n);
	Sample PackSample(const Fvector& n, float offset, float below, float above, float open, float spacing, u32 region);

	// Bit mask of alpha >= the shaders' alpha reference, one bit per texel of a DDS file's top mip; false with error set.
	bool decode_alpha_mask(IReader* file, u32& width, u32& height, xr_vector<u32>& bits, LPCSTR& error);
	// Alpha (0..255) per texel of a DDS file's top mip; false with error set.
	bool decode_alpha_bytes(IReader* file, u32& width, u32& height, xr_vector<u8>& out, LPCSTR& error);

	inline void cosine_dirs(u32 count, xr_vector<Fvector>& out)
	{
		out.resize(count);
		const float golden = PI * (3.f - _sqrt(5.f));
		for (u32 i = 0; i < count; ++i)
		{
			const float u = (float(i) + .5f) / float(count);
			const float r = _sqrt(u);
			const float phi = golden * float(i);
			out[i].set(r * _cos(phi), r * _sin(phi), _sqrt(1.f - u));
		}
	}

	// Frame around n, turned about n by an angle from seed.
	inline void make_frame(const Fvector& n, u32 seed, Fvector& t, Fvector& b)
	{
		Fvector axis, t0, b0;
		axis.set(_abs(n.y) < .99f ? 0.f : 1.f, _abs(n.y) < .99f ? 1.f : 0.f, 0.f);
		t0.crossproduct(axis, n).normalize();
		b0.crossproduct(n, t0);
		const float angle = float(seed & 0xFFFF) / 65536.f * PI_MUL_2;
		const float ca = _cos(angle), sa = _sin(angle);
		t.set(t0.x * ca + b0.x * sa, t0.y * ca + b0.y * sa, t0.z * ca + b0.z * sa);
		b.crossproduct(n, t);
	}

	inline Fvector frame_dir(const Fvector& t, const Fvector& b, const Fvector& n, const Fvector& d)
	{
		Fvector r;
		r.set(t.x * d.x + b.x * d.y + n.x * d.z, t.y * d.x + b.y * d.y + n.y * d.z, t.z * d.x + b.z * d.y + n.z * d.z);
		return r;
	}

	inline u32 hash_u32(u32 x)
	{
		x ^= x >> 16;
		x *= 0x7feb352du;
		x ^= x >> 15;
		x *= 0x846ca68bu;
		x ^= x >> 16;
		return x;
	}

	// Openness test seed of candidate k of texel i in OutdoorTexels' order.
	inline u32 texel_seed(u32 i, u32 k)
	{
		return hash_u32(i * 2654435761u + 29u + k * 0x9E3779B9u);
	}

	// Uniform sampling of the solid angle a rectangle subtends (Urena, Fajardo, King 2013, "An Area-Preserving
	// Parametrization for Spherical Rectangles"), in the rectangle's local frame: x along u, y along v, z away from p.
	struct SphericalRect
	{
		double z0, x0, y0, x1, y1, b0, b1, k;
		double S; // solid angle

		// corner and the orthogonal edges u, v; false when p lies within min_dist of the plane.
		bool Init(const Fvector& corner, const Fvector& u, const Fvector& v, const Fvector& p, double min_dist)
		{
			const double ul = u.magnitude(), vl = v.magnitude();
			if (ul <= 0.0 || vl <= 0.0)
				return false;
			const double ex[3] = {u.x / ul, u.y / ul, u.z / ul};
			const double ey[3] = {v.x / vl, v.y / vl, v.z / vl};
			const double ez[3] = {ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]};
			const double d[3] = {double(corner.x) - p.x, double(corner.y) - p.y, double(corner.z) - p.z};
			z0 = d[0] * ez[0] + d[1] * ez[1] + d[2] * ez[2];
			if (std::abs(z0) < min_dist)
				return false;
			z0 = -std::abs(z0);
			x0 = d[0] * ex[0] + d[1] * ex[1] + d[2] * ex[2];
			y0 = d[0] * ey[0] + d[1] * ey[1] + d[2] * ey[2];
			x1 = x0 + ul;
			y1 = y0 + vl;
			// Normals of the planes through p and each edge, (ax, ay, z0) x (bx, by, z0).
			auto normal = [this](double ax, double ay, double bx, double by, double* n)
			{
				n[0] = ay * z0 - z0 * by;
				n[1] = z0 * bx - ax * z0;
				n[2] = ax * by - ay * bx;
				const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
				for (u32 i = 0; i < 3; ++i)
					n[i] /= len;
			};
			double n0[3], n1[3], n2[3], n3[3];
			normal(x0, y0, x1, y0, n0);
			normal(x1, y0, x1, y1, n1);
			normal(x1, y1, x0, y1, n2);
			normal(x0, y1, x0, y0, n3);
			auto angle = [](const double* a, const double* b)
			{
				return std::acos(std::min(1.0, std::max(-1.0, -(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]))));
			};
			const double g0 = angle(n0, n1), g1 = angle(n1, n2), g2 = angle(n2, n3), g3 = angle(n3, n0);
			b0 = n0[2];
			b1 = n2[2];
			k = 2.0 * 3.14159265358979323846 - g2 - g3;
			S = g0 + g1 - k;
			return S > 0.0;
		}

		// (s, t) in the unit square, uniform in solid angle -> the point's coordinates on the rectangle (0..1 along u, v).
		void Sample(double s, double t, double& a, double& b) const
		{
			const double au = s * S + k;
			const double sn = std::sin(au);
			const double fu = (std::cos(au) * b0 - b1) / (std::abs(sn) > 1e-12 ? sn : 1e-12);
			const double cu = std::min(1.0, std::max(-1.0, (fu > 0.0 ? 1.0 : -1.0) / std::sqrt(fu * fu + b0 * b0)));
			const double xu = std::min(x1, std::max(x0, -(cu * z0) / std::sqrt(std::max(1.0 - cu * cu, 1e-300))));
			const double dd = std::sqrt(xu * xu + z0 * z0);
			const double h0 = y0 / std::sqrt(dd * dd + y0 * y0);
			const double h1 = y1 / std::sqrt(dd * dd + y1 * y1);
			const double hv = h0 + t * (h1 - h0);
			const double yv = hv * hv < 1.0 - 1e-12 ? hv * dd / std::sqrt(1.0 - hv * hv) : y1;
			a = (xu - x0) / (x1 - x0);
			b = (yv - y0) / (y1 - y0);
		}
	};

	template <typename Fn>
	void Baker::ParallelFor(u32 count, Fn fn)
	{
		std::atomic<u32> next(0);
		std::vector<std::thread> pool;
		const u32 threads = _max(1u, _min(m_inputs.threads, count));
		pool.reserve(threads);
		for (u32 t = 0; t < threads; ++t)
		{
			pool.emplace_back([this, &next, &fn, count, t]()
			{
				_initialize_cpu_thread();
				for (;;)
				{
					if (Cancelled())
						break;
					const u32 job = next.fetch_add(1);
					if (job >= count)
						break;
					fn(job, t);
				}
			});
		}
		for (std::thread& th : pool)
			th.join();
	}

	inline bool Baker::Barycentric(u32 tri, const Fvector& q, float b[3]) const
	{
		const u32 i0 = m_index[tri * 3], i1 = m_index[tri * 3 + 1], i2 = m_index[tri * 3 + 2];
		Fvector e1, e2, r;
		e1.sub(m_verts[i1], m_verts[i0]);
		e2.sub(m_verts[i2], m_verts[i0]);
		r.sub(q, m_verts[i0]);
		const float d11 = e1.dotproduct(e1), d12 = e1.dotproduct(e2), d22 = e2.dotproduct(e2);
		const float det = d11 * d22 - d12 * d12;
		if (_abs(det) < 1e-12f)
			return false;
		b[1] = clampr((d22 * r.dotproduct(e1) - d12 * r.dotproduct(e2)) / det, 0.f, 1.f);
		b[2] = clampr((d11 * r.dotproduct(e2) - d12 * r.dotproduct(e1)) / det, 0.f, 1.f - b[1]);
		b[0] = 1.f - b[1] - b[2];
		return true;
	}

	// Per window, over the unit square that maps uniformly onto the solid angle of its rectangle (SphericalRect): a g x g
	// grid shifted by one random offset (each point uniform in its cell), then
	// quadtree rounds drawn by leaf weight: open leaves 1, leaves whose rays all missed the window PORTAL_FLOOR, split
	// where rays both reached and missed it. Every ray carries 1 / (its density * the window's planned ray count).
	template <typename Fn>
	void Baker::SampleWindows(const Fvector& p, const Fvector& n, const SampleWindow* list, u32 count, const u32* grid,
	                          const u32* rounds, u32 seed, WindowScratch& ws, u32* reached, u32* leaves, Fn&& fn) const
	{
		const u32 none = u32(-1);
		for (u32 i = 0; i < count; ++i)
		{
			reached[i] = 0;
			if (leaves)
				leaves[i] = 0;
			const u32 g = grid[i], nr = rounds[i];
			const u32 planned = g * g + nr;
			if (!list[i].alive || !planned)
				continue;
			const Window& w = m_windows[list[i].window];
			SphericalRect view;
			if (!view.Init(w.o, w.u, w.v, p, 1e-6))
				continue;
			u32 rng = hash_u32(seed ^ (i + 1) * 0x9E3779B9u) | 1u;
			auto next = [&rng]()
			{
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				return float(rng >> 8) * (1.f / 16777216.f);
			};
			ws.leaves.clear();
			ws.a.clear();
			ws.b.clear();
			ws.reached.clear();
			ws.next.clear();

			// Traces along the direction (s, t) of the unit square stands for, drawn with density pdf over the square, and
			// files the result under leaf.
			auto shoot = [&](float s, float t, float pdf, u32 leaf)
			{
				double da, db;
				view.Sample(s, t, da, db);
				const float a = float(da), b = float(db);
				Fvector x, d;
				x.mad(w.o, w.u, a);
				x.mad(w.v, b);
				d.sub(x, p);
				const float dist = d.magnitude();
				bool hit = false;
				if (dist > 1e-4f)
				{
					d.div(dist);
					if (d.dotproduct(n) > 0.f && InWindow(w, a, b) && FirstWindow(p, d, list, count) == int(i))
						hit = fn(i, d, float(view.S) / (pdf * float(planned))) >= dist - 1e-3f;
				}
				const u32 r = u32(ws.a.size());
				ws.a.push_back(s);
				ws.b.push_back(t);
				ws.reached.push_back(hit ? 1 : 0);
				WindowLeaf& L = ws.leaves[leaf];
				ws.next.push_back(L.first);
				L.first = r;
				if (hit)
				{
					L.reached++;
					reached[i]++;
				}
				else
					L.blocked++;
				return hit;
			};

			if (g)
			{
				const float da = next(), db = next(), size = 1.f / float(g);
				for (u32 y = 0; y < g; ++y)
					for (u32 x = 0; x < g; ++x)
						ws.leaves.push_back({float(x) * size, float(y) * size, size, 0, false, 0, 0, none});
				for (u32 y = 0; y < g; ++y)
					for (u32 x = 0; x < g; ++x)
						shoot((float(x) + da) * size, (float(y) + db) * size, 1.f, y * g + x);
				// A cell is open when its own ray or one of its 8 neighbours' reached the window.
				for (u32 y = 0; y < g; ++y)
					for (u32 x = 0; x < g; ++x)
					{
						bool open = false;
						for (int oy = -1; oy <= 1 && !open; ++oy)
							for (int ox = -1; ox <= 1 && !open; ++ox)
							{
								const int cx = int(x) + ox, cy = int(y) + oy;
								open = cx >= 0 && cy >= 0 && cx < int(g) && cy < int(g) && ws.leaves[cy * g + cx].reached;
							}
						ws.leaves[y * g + x].open = open;
					}
			}
			else
				ws.leaves.push_back({0.f, 0.f, 1.f, 0, true, 0, 0, none});

			for (u32 round = 0; round < PORTAL_ROUNDS; ++round)
			{
				const u32 n_round = nr / PORTAL_ROUNDS + (round < nr % PORTAL_ROUNDS ? 1 : 0);
				if (!n_round)
					continue;
				const u32 before = u32(ws.leaves.size());
				for (u32 l = 0; l < before; ++l)
				{
					const WindowLeaf parent = ws.leaves[l];
					if (!parent.reached || !parent.blocked || parent.depth >= PORTAL_DEPTH)
						continue;
					const float half = parent.size * .5f;
					const u32 base = u32(ws.leaves.size());
					const u32 child[4] = {l, base, base + 1, base + 2};
					ws.leaves[l] = {parent.a, parent.b, half, parent.depth + 1, true, 0, 0, none};
					ws.leaves.push_back({parent.a + half, parent.b, half, parent.depth + 1, true, 0, 0, none});
					ws.leaves.push_back({parent.a, parent.b + half, half, parent.depth + 1, true, 0, 0, none});
					ws.leaves.push_back({parent.a + half, parent.b + half, half, parent.depth + 1, true, 0, 0, none});
					for (u32 r = parent.first; r != none;)
					{
						const u32 after = ws.next[r];
						const u32 q = (ws.a[r] >= parent.a + half ? 1 : 0) + (ws.b[r] >= parent.b + half ? 2 : 0);
						WindowLeaf& c = ws.leaves[child[q]];
						ws.next[r] = c.first;
						c.first = r;
						if (ws.reached[r])
							c.reached++;
						else
							c.blocked++;
						r = after;
					}
					for (u32 q = 0; q < 4; ++q)
					{
						WindowLeaf& c = ws.leaves[child[q]];
						c.open = c.reached || !c.blocked;
					}
				}
				ws.cum.resize(ws.leaves.size());
				float total = 0.f;
				for (u32 l = 0; l < ws.leaves.size(); ++l)
				{
					const WindowLeaf& L = ws.leaves[l];
					total += (L.open ? 1.f : PORTAL_FLOOR) * L.size * L.size;
					ws.cum[l] = total;
				}
				for (u32 k = 0; k < n_round; ++k)
				{
					const float pick = next() * total;
					const u32 l = _min(u32(std::upper_bound(ws.cum.begin(), ws.cum.end(), pick) - ws.cum.begin()),
					                   u32(ws.leaves.size()) - 1);
					const float a = ws.leaves[l].a + next() * ws.leaves[l].size;
					const float b = ws.leaves[l].b + next() * ws.leaves[l].size;
					const float size2 = ws.leaves[l].size * ws.leaves[l].size;
					const float pdf = (ws.cum[l] - (l ? ws.cum[l - 1] : 0.f)) / (size2 * total);
					if (shoot(a, b, pdf, l))
						ws.leaves[l].open = true;
					else if (!ws.leaves[l].reached)
						ws.leaves[l].open = false;
				}
			}
			if (leaves)
				leaves[i] = u32(ws.leaves.size());
		}
	}
}
