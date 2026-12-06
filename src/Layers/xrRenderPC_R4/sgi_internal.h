#pragma once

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

	inline float blend_hours(const float* sun, u32 h0, u32 h1, float w0, float w1) { return w0 * sun[h0] + w1 * sun[h1]; }
}
