#pragma once

#include <atomic>
#include <thread>
#include <vector>

namespace sgi_internal
{
	const float DYN_RANGE = 50.f; // vanilla's sky rays
	const float POINT_CELL = .5f; // metres: cells of the point index (CSgi::BuildPointIndex)
	const float DETAIL_CELL = .5f; // metres: detail items whose ground points share a cube share one lookup
	const float DYN_HORIZON = .01f; // escaped rays this close to the horizon bring half the sky's radiance
	const float DYN_SUN_RANGE = 500.f; // shadow rays from hits, as calc_sun_value
	const float DYN_SUN_LIFT = .05f; // metres off the hit's surface a shadow ray starts

	const float SH_Y0 = .282095f;
	const float SH_Y1 = .488603f;

	// Irradiance / pi at normal n from L1 incident radiance (Y0, Y1 * (y, z, x)), as sgi_sky_visibility.
	inline float sh_visibility(const float L[4], const Fvector& n)
	{
		return _max(SH_Y0 * L[0] + 2.f / 3.f * SH_Y1 * (L[1] * n.y + L[2] * n.z + L[3] * n.x), 0.f);
	}

	// fn(i, thread) for i in [0, count) on up to hardware_concurrency - 1 threads (the caller's among them), chunk
	// consecutive i per take; thread < hardware_concurrency.
	template <typename Fn>
	void parallel_for(u32 count, u32 chunk, Fn fn)
	{
		const u32 hw = std::thread::hardware_concurrency();
		const u32 threads = _max(1u, _min(hw > 1 ? hw - 1 : 1u, (count + chunk - 1) / chunk));
		std::atomic<u32> next(0);
		auto work = [&](u32 thread)
		{
			for (;;)
			{
				const u32 first = next.fetch_add(chunk);
				if (first >= count)
					break;
				const u32 last = _min(count, first + chunk);
				for (u32 i = first; i < last; ++i)
					fn(i, thread);
			}
		};
		std::vector<std::thread> pool;
		for (u32 t = 1; t < threads; ++t)
			pool.emplace_back(work, t);
		work(0);
		for (std::thread& t : pool)
			t.join();
	}

	inline float blend_hours(const float* sun, u32 h0, u32 h1, float w0, float w1) { return w0 * sun[h0] + w1 * sun[h1]; }
}
