#include "stdafx.h"
#include "sgi_bake_internal.h"

#include "../../xrEngine/xrLevel.h"

#include <algorithm>

namespace sgi
{
	namespace
	{
		const float OPENING_LIFT = .02f; // metres outwards off the portal's plane the rays start
		const u32 OPENING_MIN_RAYS = 32; // used rays a side needs for its fit

		bool invert4(const double a[4][4], double inv[4][4])
		{
			double m[4][8];
			for (int r = 0; r < 4; ++r)
				for (int c = 0; c < 4; ++c)
				{
					m[r][c] = a[r][c];
					m[r][4 + c] = r == c ? 1.0 : 0.0;
				}
			for (int c = 0; c < 4; ++c)
			{
				int pivot = c;
				for (int r = c + 1; r < 4; ++r)
					if (fabs(m[r][c]) > fabs(m[pivot][c]))
						pivot = r;
				if (fabs(m[pivot][c]) < 1e-9)
					return false;
				if (pivot != c)
					for (int k = 0; k < 8; ++k)
						std::swap(m[c][k], m[pivot][k]);
				const double d = 1.0 / m[c][c];
				for (int k = 0; k < 8; ++k)
					m[c][k] *= d;
				for (int r = 0; r < 4; ++r)
				{
					const double f = m[r][c];
					if (r == c || f == 0.0)
						continue;
					for (int k = 0; k < 8; ++k)
						m[r][k] -= f * m[c][k];
				}
			}
			for (int r = 0; r < 4; ++r)
				for (int c = 0; c < 4; ++c)
					inv[r][c] = m[r][4 + c];
			return true;
		}

		void fit(const double inv[4][4], const double b[4], float out[4])
		{
			for (int r = 0; r < 4; ++r)
				out[r] = float(inv[r][0] * b[0] + inv[r][1] * b[1] + inv[r][2] * b[2] + inv[r][3] * b[3]);
		}
	}

	bool Baker::BakeOpenings()
	{
		CTimerBase timer;
		timer.Start();
		R_ASSERT(m_inputs.frozen);
		m_opening_sides.clear();
		const u32 outdoor = m_stats.sector_outdoor;
		const u32 bytes = m_inputs.level_file->find_chunk(fsL_PORTALS);
		const u32 count = outdoor != u32(-1) && bytes % sizeof(LevelPortal) == 0 ? bytes / sizeof(LevelPortal) : 0;
		for (u32 i = 0; i < count; ++i)
		{
			LevelPortal lp;
			m_inputs.level_file->r(&lp, sizeof(lp));
			if (lp.vertices.size() < 3)
				continue;
			// The plane's normal as CPortal::Setup builds it: into the front sector the light travels along it.
			OpeningSide S;
			S.portal = i;
			S.count = u32(lp.vertices.size());
			Fvector n = {0.f, 0.f, 0.f};
			for (u32 k = 0; k < S.count; ++k)
				S.v[k] = lp.vertices[k];
			for (u32 k = 2; k < S.count; ++k)
			{
				Fvector t;
				t.mknormal_non_normalized(S.v[0], S.v[k - 1], S.v[k]);
				const float m = t.magnitude();
				if (m > EPS_S)
					n.add(t.div(m));
			}
			if (n.magnitude() < EPS_S)
				continue;
			n.normalize();
			for (u32 side = 0; side < 2; ++side)
			{
				if ((side ? lp.sector_back : lp.sector_front) == outdoor)
					continue;
				S.side = side;
				S.out = n;
				if (side == 0)
					S.out.invert();
				m_opening_sides.push_back(S);
			}
		}
		if (m_opening_sides.empty())
		{
			Msg("* SGI: %s: no portal leads into an indoor sector; no opening light", m_inputs.level.c_str());
			return true;
		}
		const u32 rays = _max(1u, m_inputs.opening_rays);
		Msg("* SGI: %s: baking the opening light of %u portal sides, %u rays each", m_inputs.level.c_str(),
		    u32(m_opening_sides.size()), rays);
		SetStage("opening light", m_opening_sides.size());
		LightOpenings();
		if (Cancelled())
			return false;
		const u64 traced = u64(m_opening_sides.size()) * rays;
		Msg("* SGI: %s: opening light baked: %u of %u portal sides in %.1f s; of %llu rays %llu read stored light, "
		    "%llu met a surface without any, %llu the back of an opaque triangle (not used)",
		    m_inputs.level.c_str(), u32(m_result.data.openings.size()), u32(m_opening_sides.size()),
		    float(timer.GetElapsed_ms()) * .001f, traced, m_stats.hits_frozen, m_stats.hits_fallback,
		    m_stats.hits_back_opaque);
		if (m_result.data.openings.size() < m_opening_sides.size())
			Msg("~ SGI: opening light: %u portal sides left out, under %u rays used or no area",
			    u32(m_opening_sides.size() - m_result.data.openings.size()), OPENING_MIN_RAYS);
		return true;
	}

	void Baker::OpeningSides(const OpeningLightFn& light)
	{
		const u32 rays = _max(1u, m_inputs.opening_rays);
		const u32 sides = u32(m_opening_sides.size());
		xr_vector<OpeningLight> fitted(sides);
		xr_vector<u8> done(sides, 0);
		ParallelFor(sides, [&](u32 i, u32 thread)
		{
			const OpeningSide& S = m_opening_sides[i];
			float area[4], total = 0.f;
			for (u32 k = 0; k + 2 < S.count; ++k)
			{
				Fvector e1, e2, c;
				e1.sub(S.v[k + 1], S.v[0]);
				e2.sub(S.v[k + 2], S.v[0]);
				c.crossproduct(e1, e2);
				total += .5f * c.magnitude();
				area[k] = total;
			}
			m_progress_done++;
			if (!(total > 0.f))
				return;
			Fvector t, b;
			t.crossproduct(_abs(S.out.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f), S.out);
			t.normalize();
			b.crossproduct(S.out, t);
			u32 rng = hash_u32((S.portal * 2 + S.side) * 747796405u + 0x5617u) | 1u;
			auto next = [&rng]()
			{
				rng ^= rng << 13;
				rng ^= rng >> 17;
				rng ^= rng << 5;
				return float(rng >> 8) * (1.f / 16777216.f);
			};
			double ata[4][4] = {}, sky[4] = {}, sun[SUN_HOURS][4] = {};
			Fvector sky_rgb = {0.f, 0.f, 0.f}, sun_rgb = {0.f, 0.f, 0.f};
			u32 used = 0;
			for (u32 k = 0; k < rays && !Cancelled(); ++k)
			{
				// A point of the portal by area; a direction outwards, uniform over the half sphere.
				const float pick = next() * total;
				u32 tri = 0;
				while (tri + 3 < S.count && pick >= area[tri])
					tri++;
				const float r1 = _sqrt(next()), r2 = next();
				Fvector p;
				p.mul(S.v[0], 1.f - r1).mad(S.v[tri + 1], r1 * (1.f - r2)).mad(S.v[tri + 2], r1 * r2);
				p.mad(S.out, OPENING_LIFT);
				const float z = next(), phi = PI_MUL_2 * next(), s = _sqrt(_max(1.f - z * z, 0.f));
				Fvector dir;
				dir.mul(S.out, z).mad(t, s * _cos(phi)).mad(b, s * _sin(phi));
				OpeningRay ray;
				light(thread, p, dir, ray);
				if (!ray.used)
					continue;
				used++;
				// L as a function of the direction the light travels into the sector.
				const double basis[4] = {1.0, -dir.x, -dir.y, -dir.z};
				for (int r = 0; r < 4; ++r)
				{
					for (int c = 0; c < 4; ++c)
						ata[r][c] += basis[r] * basis[c];
					sky[r] += basis[r] * ray.sky;
					for (u32 h = 0; h < SUN_HOURS; ++h)
						sun[h][r] += basis[r] * ray.sun[h];
				}
				sky_rgb.add(ray.sky_rgb);
				sun_rgb.add(ray.sun_rgb);
			}
			double inv[4][4];
			if (Cancelled() || used < OPENING_MIN_RAYS || !invert4(ata, inv))
				return;
			OpeningLight& o = fitted[i];
			o.portal = S.portal;
			o.side = S.side;
			o.centre.set(0.f, 0.f, 0.f);
			for (u32 k = 0; k < S.count; ++k)
				o.centre.add(S.v[k]);
			o.centre.div(float(S.count));
			fit(inv, sky, o.sky);
			for (u32 h = 0; h < SUN_HOURS; ++h)
				fit(inv, sun[h], o.sun[h]);
			o.colour = PackColour(Encoding(), sky_rgb, sun_rgb);
			done[i] = 1;
		});
		xr_vector<OpeningLight>& out = m_result.data.openings;
		out.clear();
		for (u32 i = 0; i < sides; ++i)
			if (done[i])
				out.push_back(fitted[i]);
	}
}
