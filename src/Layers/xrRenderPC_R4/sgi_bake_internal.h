#pragma once

#include "sgi_bake.h"

#include <algorithm>

// Shared by the baker's translation units (sgi_bake*.cpp).
namespace sgi
{
	const float BAKE_LIFT = .005f;
	// Baker::LiftOff: a bake point on or within BAKE_LIFT in front of another opaque surface is moved BAKE_LIFT off it;
	// found along the axes from TOUCH_REACH out; on means no more than TOUCH_EPS behind it.
	const float TOUCH_REACH = .01f;
	const float TOUCH_EPS = .0005f;
	// Baker::LiftOff: a bake point facing, within FACING_GAP along its normal, the front of an opaque surface without a
	// twin that faces back at it (normals within FACING_COS of opposite) is seen only through that surface's back; it is
	// moved BAKE_LIFT beyond it, unless that surface is seen from its front (Baker::FrontOpen), a ray on along its
	// normal from there meets an opaque back face (a solid) or the point there is inside geometry (TestPoint).
	const float FACING_GAP = .03f;
	const float FACING_COS = .9f;
	// Baker::FrontOpen: a triangle is seen from its front when more than FACING_OPEN_FRAC of the test rays
	// (m_ring_test_dirs) from its centre and three points towards its corners, lifted BAKE_LIFT along its normal, meet
	// nothing within FACING_REACH.
	const float FACING_REACH = .12f;
	const float FACING_OPEN_FRAC = .25f;
	// Baker::BehindSurface: a point is behind a surface when more than BEHIND_FRAC of BEHIND_RAYS rays spread over all
	// directions (sphere_dirs) meet, within FACING_REACH, the back of an opaque surface without a twin that is seen
	// from its front (Baker::FrontOpen). Such points are logged by cells of FLOOR_LOG_CELL, the FLOOR_LOG_TOP fullest.
	const u32 BEHIND_RAYS = 32;
	const float BEHIND_FRAC = .125f;
	// Baker::FindShells: an opaque triangle (not debris, a twin or moving) is the inside of a thin inverted shell when,
	// from its centre lifted BAKE_LIFT along its normal, no test ray (m_ring_test_dirs) meets an opaque back face within
	// SHELL_REACH and at least SHELL_NEAR meet the front of its own visual there, its other side is not such a shell and
	// the point there is outside geometry (TestPoint). The SHELL_LOG_TOP visuals with most such triangles are logged.
	const float SHELL_REACH = .3f;
	const u32 SHELL_NEAR = 12;
	const u32 SHELL_LOG_TOP = 16;
	// Baker::PackTexels: a texel with every candidate inside geometry takes the light of the nearest baked texel whose
	// bake point lies within FILL_REACH, or FILL_TEXELS of the texel's world size if larger, of its first candidate and
	// whose normal is within FILL_COS of that candidate's; with none it stays unbaked. Searched over cells of FILL_CELL.
	const float FILL_REACH = .5f;
	const float FILL_TEXELS = 2.f;
	const float FILL_COS = .7f;
	const float FILL_CELL = .5f;
	// Baker::TreePoints: of a tree placement's bake points, at least TREE_LOW_POINTS (all its vertices there when fewer),
	// or their share of its vertices if more, lie within TREE_LOW_HEIGHT of its lowest vertex.
	const float TREE_LOW_HEIGHT = 3.f;
	const u32 TREE_LOW_POINTS = 16;
	const float HIDDEN_BACK_FRAC = .25f;
	// TestPoint's floor test (Baker::Floorless): FLOOR_RAYS rays over the world's lower hemisphere, those into the point's
	// surface mirrored to its open side, those then not going down left out. A point none of whose test rays reaches the
	// sky, with at least FLOOR_MIN_USED rays used and more than half of them escaping or meeting an opaque back face, has
	// no floor under it (buried). Points kept with at least FLOOR_NONE rays without a floor (marginal) are logged by
	// cells of FLOOR_LOG_CELL, the FLOOR_LOG_TOP fullest.
	const u32 FLOOR_RAYS = 16;
	const u32 FLOOR_MIN_USED = 4;
	const u32 FLOOR_NONE = 2;
	const float FLOOR_LOG_CELL = 2.f;
	const u32 FLOOR_LOG_TOP = 32;

	// Baker::BakeColour's check of the colour grid against lightmap texels' own colour (report only): a texel is off by
	// the largest channel difference between the chroma the grid gives it (sgi_colour_bounce / sgi_colour_tint) and its
	// own, the sky light's and the sun bounce's apart; counted over each COLOUR_OFF, logged by grid cell and axis where
	// over COLOUR_OFF[1], the FLOOR_LOG_TOP with most texels.
	const float COLOUR_OFF[3] = {.03f, .06f, .12f};

	const u32 FLOOR_WALK = 12; // r__sgi_probe: the surfaces logged along a floor ray

	// Floor ray d of m_floor_dirs from a point of normal n: turned about the vertical by seed's high bits, mirrored to
	// n's side when it goes into the surface; false when it then does not go down.
	inline bool floor_dir(const Fvector& d, const Fvector& n, u32 seed, Fvector& dir)
	{
		const float angle = float(seed >> 16) / 65536.f * PI_MUL_2;
		const float ca = _cos(angle), sa = _sin(angle);
		dir.set(d.x * ca - d.z * sa, d.y, d.x * sa + d.z * ca);
		const float into = dir.dotproduct(n);
		if (into < 0.f)
			dir.mad(n, -2.f * into);
		return dir.y < 0.f;
	}

	inline bool floor_buried(u32 sky, u32 used, u32 none)
	{
		return !sky && used >= FLOOR_MIN_USED && none * 2 > used;
	}

	inline bool floor_marginal(u32 used, u32 none)
	{
		return used >= FLOOR_MIN_USED && none >= FLOOR_NONE;
	}

	inline u64 floor_cell_key(const Fvector& p)
	{
		auto c = [](float v) { return u64(u32(iFloor(v / FLOOR_LOG_CELL) + (1 << 20)) & 0x1FFFFFu); };
		return c(p.x) << 42 | c(p.y) << 21 | c(p.z);
	}

	inline bool floor_before(const Fvector& a, const Fvector& b)
	{
		return a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;
	}

	const u32 INFO_SHARE_BAKED = 255; // the share byte of a baked outdoor texel or vertex: the baked hemi alone

	const float DEBRIS_GAP = .02f;
	const float DEBRIS_COS = LOOKUP_COS; // debris takes its base's samples, which the lookup matches within this

	const u32 PORTAL_MAX = 8; // windows aimed at per sample
	const u32 PORTAL_ROUNDS = 4;
	const u32 PORTAL_DEPTH = 3; // quadtree splits below a grid cell
	const float PORTAL_FLOOR = .05f; // relative weight of a quadtree leaf no ray reached the window through

	const u32 SUN_STEPS = 4; // sun directions per stored hour, spread over the hour around it
	const u32 TREE_RAYS = 1024; // rays of a tree bake point at most: a placement's bins each average several points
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

	// Ring bake points (Baker::Ring): origins per point, drawn over its ring by its hat function; test rays per origin;
	// vertex-lit vertices welded into one point on the FIT_WELD grid with normals within FIT_WELD_COS.
	const u32 FIT_ORIGINS = 16;
	const u32 FIT_TEST_RAYS = 16;
	const float FIT_WELD = .001f;
	const float FIT_WELD_COS = .99f;
	static_assert(FIT_ORIGINS <= 16, "Ring::valid holds a bit per origin in a u16");

	const u32 MODEL_RAYS = 256; // per vertex of a solid tree-type model (Baker::ModelBytes)

	// The tree shade flood (Baker::ShadeFlood): cells of SHADE_CELL metres; seed cells from SHADE_SEED_BELOW metres under
	// a placement's lowest point to its top.
	const float SHADE_CELL = 1.f;
	const float SHADE_SEED_BELOW = 2.f;
	const u32 SHADE_POINTS = 4; // bake points per cell axis, its records spread over
	// The sun bounce weight of the day test: the runtime's (CSgi::SunBounceWeight) in clear daylight.
	const float SHADE_DAY_WEIGHT = 3.f;
	// An hour's sun bounce factor is drawn to the day's by this share of the mean hour's sun bounce.
	const float SHADE_HOUR_SHRINK = .02f;
	// The hemi a relative change is taken of is at least this (2 of its 255 steps).
	const float SHADE_HEMI_FLOOR = 2.f / 255.f;
	// Upper edges of BakeStats::shade_hist's bins of relative change but the last.
	const float SHADE_HIST_EDGES[7] = {.005f, .01f, .02f, .03f, .05f, .1f, .2f};
	// Baker::ShadeCheck (not for release): the records' classes; bins of stored sky visibility by upper edge; test
	// records per bin; worst ones listed.
	enum : u8
	{
		SHADE_CHECK_NONE,
		SHADE_CHECK_TESTED, // in a cell the flood tested
		SHADE_CHECK_PAST, // in an untested cell next to one
		SHADE_CHECK_BAKED, // a flood bake point
	};
	const u32 SHADE_CHECK_BINS = 5;
	const float SHADE_CHECK_EDGES[SHADE_CHECK_BINS - 1] = {.01f, .03f, .1f, .3f};
	const u32 SHADE_CHECK_PER_BIN = 100000;
	const u32 SHADE_CHECK_WORST = 12;
	// A tree shade bake point (Baker::ShadeTestPoint): lit; inside geometry with the trees only (a tree-type visual
	// covers it: no light with them); inside geometry without them too (no estimate).
	enum : u8
	{
		SHADE_POINT_LIT,
		SHADE_POINT_COVERED,
		SHADE_POINT_UNPLACED,
	};
	// A portal as the level file holds it (CRender::LoadSectors).
	struct LevelPortal
	{
		u16 sector_front;
		u16 sector_back;
		svector<Fvector, 6> vertices;
	};
	// How a ShadeCheck test point's ray with the trees ended.
	enum
	{
		SHADE_RAY_SKY,
		SHADE_RAY_SURFACE, // a lit hit on a triangle other than a tree-type one
		SHADE_RAY_TREE, // a lit hit on a tree-type triangle
		SHADE_RAY_BACK_TREE, // the back of an opaque tree-type triangle: no light
		SHADE_RAY_BACK_OTHER, // the back of another opaque triangle: no light
		SHADE_RAY_BELOW, // escaped below the horizon: no light
		SHADE_RAY_CAP, // stopped on its MAX_ALPHA_LAYERS-th alpha layer
		SHADE_RAY_ENDS
	};

	const float TEXEL_SPAN = 1.5f; // a texel bake point's smoothing radius covers at least this many of its texels,
	const float TEXEL_RADIUS_MAX = 2.f; // up to this radius, metres
	// LightPasses walks the samples by tiles of this size, metres, over x and z (Baker::IndexTiles).
	const float BAKE_TILE = 64.f;
	// r__sgi_bake_reach: the coarse scene's cells, metres (Baker::BuildCoarse); an alpha-tested triangle covers this
	// share of its area there.
	const float COARSE_CELL = 8.f;
	const float COARSE_AREF = .5f;
	const float COARSE_THIN = .1f; // the least extent of a coarse cell's geometry bounds, metres

	// The two bake points of a lattice zone site (Baker::ZoneSite) are lit apart when their baked sky visibility or their
	// mean bounced sun differs by ZONE_LIGHT_DIFF and by a factor ZONE_LIGHT_RATIO; the bricks around them are baked
	// (Baker::DetectZones, PlaceZones) and lit in every pass with ZONE_RAY_FACTOR times the rays. The light tested is
	// that of pass ZONE_DETECT_PASS (the last one when the bake has fewer), after its smoothing.
	const float ZONE_LIGHT_DIFF = .002f;
	const float ZONE_LIGHT_RATIO = 3.f;
	const u32 ZONE_RAY_FACTOR = 4;
	const u32 ZONE_DETECT_PASS = 1;
	const u32 ZONE_SITE_LINES = 200; // the most sites with a zone a box bake logs
	// Neighbouring texels' bake points further apart than this many of their texels lie on different charts.
	const float ZONE_PAIR_SPAN = 2.f;
	// A site on terrain gets no zone when one of its bake points lies in a pocket or is buried (Baker::InPocket): of
	// ZONE_FREE_RAYS rays spread by cosine over its normal's hemisphere, the median meets a surface within ZONE_POCKET
	// metres, or ZONE_BURIED of them meet the back of an opaque triangle within ZONE_FREE_RANGE or leave downward
	// without any hit (into the void under the level).
	const u32 ZONE_FREE_RAYS = 64;
	const float ZONE_FREE_RANGE = 4.f;
	const float ZONE_POCKET = .1f;
	const float ZONE_BURIED = .25f;
	inline bool LightApart(float a, float b)
	{
		const float lo = _min(a, b), hi = _max(a, b);
		return hi - lo >= ZONE_LIGHT_DIFF && hi >= ZONE_LIGHT_RATIO * lo;
	}
	// A site lit apart gets no zone when its bake points' light is less than BakeInputs::zone_stops apart in the
	// ambient the runtime draws outdoors at every daytime hour (ZoneStops). ZONE_DAY: per game hour, clear weather's
	// sun bounce weight, sky_up and L_ambient luminance as the runtime has them; sky_up under ZONE_NIGHT_SKY is night.
	const float ZONE_NIGHT_SKY = .01f;
	struct ZoneHour
	{
		float weight, sky_up, ambient;
	};
	const ZoneHour ZONE_DAY[SUN_HOURS] = {
		{5.7766f, .0010f, .0307f}, {5.7766f, .0010f, .0307f}, {5.7766f, .0010f, .0307f}, {5.1348f, .0010f, .0307f},
		{0.f, .0010f, .0307f}, {0.f, .2379f, .0200f}, {0.f, .5547f, .0400f}, {3.1382f, .7906f, .0800f},
		{3.2198f, .8555f, .0800f}, {3.2106f, .8709f, .0900f}, {1.9627f, 1.5590f, .0800f}, {2.4334f, 1.1865f, .1000f},
		{2.6168f, 1.0893f, .1000f}, {2.5522f, 1.1220f, .1000f}, {2.8329f, .9910f, .1000f}, {3.9793f, .6479f, .1000f},
		{2.7588f, 1.0230f, .1000f}, {2.8829f, .9703f, .1000f}, {3.8872f, .6680f, .1000f}, {1.7976f, .6446f, .1000f},
		{0.f, .2582f, .0560f}, {0.f, .1174f, .0442f}, {0.f, .0010f, .0307f}, {5.7766f, .0010f, .0307f},
	};
	// A bake point's sky visibility (E / pi) and bounced sun per hour.
	struct ZoneLight
	{
		float sky;
		float sun[SUN_HOURS];
	};
	// The largest difference in stops between the ambient two lights give outdoors at a daytime hour of ZONE_DAY, both
	// over a floor of 1 % of open ground's.
	float ZoneStops(const BakeInputs::Ambient& view, const ZoneLight& a, const ZoneLight& b);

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

	// count directions spread evenly (by area) over the world's lower hemisphere, from straight down to the horizon.
	inline void lower_dirs(u32 count, xr_vector<Fvector>& out)
	{
		out.resize(count);
		const float golden = PI * (3.f - _sqrt(5.f));
		for (u32 i = 0; i < count; ++i)
		{
			const float y = -1.f + (float(i) + .5f) / float(count);
			const float r = _sqrt(1.f - y * y);
			const float phi = golden * float(i);
			out[i].set(r * _cos(phi), y, r * _sin(phi));
		}
	}

	// count directions spread evenly (by area) over the sphere.
	inline void sphere_dirs(u32 count, xr_vector<Fvector>& out)
	{
		out.resize(count);
		const float golden = PI * (3.f - _sqrt(5.f));
		for (u32 i = 0; i < count; ++i)
		{
			const float y = 1.f - 2.f * (float(i) + .5f) / float(count);
			const float r = _sqrt(1.f - y * y);
			const float phi = golden * float(i);
			out[i].set(r * _cos(phi), y, r * _sin(phi));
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
