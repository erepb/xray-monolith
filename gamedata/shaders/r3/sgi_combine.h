#ifndef SGI_COMBINE_H
#define SGI_COMBINE_H

// Surface GI in the combine pass. Include after common.h; call sgi_combine with the G-buffer's view position, normal and
// hemi, give hmodel its hemi and pass hmodel's diffuse through sgi_combine_diffuse. Vanilla's values stand where
// surface GI does not apply.

#include "sgi_depth.h"
#include "sgi_lookup.h"
#include "sgi_half.h"

uniform float4 sgi_frame; // x: 1 when phase_sgi ran this frame, else 0

struct sgi_pixel
{
	float hemi; // for hmodel
	float remove; // share of L_ambient to remove, times r__sgi_ambient (sgi_params.w)
	float sun_share; // share of the hemi light that is bounced sun light, which takes the sun's colour
	float3 tint; // colour of luminance 1 the hemi light and the kept L_ambient take
	float baked; // share of the hemi that is baked light, which holds its direction already
	float3 bounce; // bounced light of dynamic lights, in the gamma power of the light values (sgi_combine_bounce)
};

// The share s of the hemi light env (hmodel's sky colour) in the sun's colour, at the same luminance.
float3 sgi_sun_hue(float3 env, float s)
{
	const float3 lum = float3(0.3, 0.59, 0.11);
	float sun = dot(Ldynamic_color.rgb, lum);
	if (s <= 0 || sun <= 1e-5)
		return env;
	return env * (1 - s) + Ldynamic_color.rgb * (s * dot(env, lum) / sun);
}

// pos: pixel position; P, N: view position and normal; hemi: the G-buffer's.
sgi_pixel sgi_combine(float2 pos, float3 P, float3 N, float hemi)
{
	sgi_pixel g;
	g.hemi = hemi;
	g.remove = 0;
	g.sun_share = 0;
	g.tint = 1;
	g.baked = 0;
	g.bounce = 0;
	if (sgi_frame.x <= 0)
		return g;
	int2 p = int2(pos);
	bool hud = sgi_hud(p);
	if (sgi_dynamic(p))
	{
		// The model shaders wrote the hemi from the object's baked hemi cube (the player's for the HUD); the ambient
		// follows it as on baked surfaces.
		float3 Pw = mul(m_inv_V, float4(P, 1));
		float3 Nw = normalize(mul((float3x3)m_inv_V, normalize(N)));
		sgi_object obj = sgi_dynamic_object(Pw, Nw, p, hud);
		g.remove = (1 - sgi_ambient_kept(hemi)) * sgi_params.w;
		g.sun_share = obj.sun_share;
		g.tint = lerp(float3(1, 1, 1), obj.colour, sgi_apply.y);
		g.baked = 1;
		bool vertex = sgi_vertex_lit(p);
		float3 Nf = 0;
		[branch] if (vertex && sgi_bounce.x > 0)
			Nf = normalize(mul((float3x3)m_inv_V, sgi_face_normal(p)));
		g.bounce = sgi_dynamic_bounce(obj, Pw, Nf, vertex) * sgi_bounce.x;
		return g;
	}
	if (hud)
	{
		// The player is not on surface GI: the colour grid's tint at the eye.
		float3 eye = mul(m_inv_V, float4(0, 0, 0, 1)).xyz;
		if (sgi_apply.y > 0 && sgi_apply.w > 0 && sgi_in_baked_box(eye))
		{
			float3 Nb = normalize(mul((float3x3)m_inv_V, normalize(N)));
			g.tint = lerp(float3(1, 1, 1), sgi_colour_tint(sgi_colour_bounce(eye, Nb, -L_sun_dir_w), hemi), sgi_apply.y);
		}
		return g;
	}
	// A static surface takes the baked light its face normal picks; the G-buffer's normal (bump mapped) only shades.
	bool collapsed = sgi_collapsed(p);
	bool texel = sgi_texel(p) || collapsed;
	bool tree = !texel && sgi_tree(p);
	bool tinted = !texel && !tree && sgi_vanilla_tinted(p);
	bool indoor = !texel && !tree && !tinted && sgi_indoor(p);
	float3 Pw = mul(m_inv_V, float4(P, 1)).xyz;
	bool boxed = tinted && sgi_in_baked_box(Pw);
	if (!texel && !tree && !indoor && !(tinted && (sgi_bounce.w > 0 || (sgi_apply.y > 0 && boxed))))
		return g;
	float3 Nv = normalize(N);
	float3 Nb = normalize(mul((float3x3)m_inv_V, Nv));
	float3 Nf = sgi_face_normal(p);
	// The hemi is the baked one already (the patched lightmap, or the collapsed chart mesh's), in a lattice zone blended
	// towards its samples' light by sgi_zone_share; the ambient follows it as on indoor surfaces; the colour a collapsed
	// mesh's (towards the zone's light), a lightmap's from the colour grid (no sun share).
	if (texel)
	{
		if (collapsed)
			g.hemi = s_sgi_collapsed.Load(int3(p, 0)).x;
		sgi_light z;
		bool zone = sgi_half_zone(p, P, Nf, Nv, z);
		if (zone)
			g.hemi = lerp(g.hemi, sgi_hemi(sgi_visibility(z, Nb, -L_sun_dir_w)), z.share);
		float kept = sgi_texel_kept(Pw, g.hemi);
		float3 lights = 0;
		float4 grid = float4(1, 1, 1, 0);
		[branch] if (sgi_bounce.w > 0 || (kept >= 0 && sgi_apply.y > 0 && !collapsed))
			grid = sgi_outdoor_bounce(p, P, Nf, Nv, Pw, lights);
		g.bounce = lights * sgi_bounce.x;
		if (kept >= 0)
		{
			g.remove = (1 - kept) * sgi_params.w;
			g.baked = 1;
			if (sgi_apply.y > 0)
			{
				float3 t;
				[branch] if (collapsed)
					t = sgi_collapsed_tint(p, z, zone ? z.share : 0, Nb, -L_sun_dir_w);
				else
					t = sgi_colour_tint(grid, g.hemi);
				g.tint = lerp(float3(1, 1, 1), t, sgi_apply.y);
			}
		}
		return g;
	}
	// The hemi is the baked one already; the ambient and colour as on lightmap pixels, without a lattice zone.
	if (tree)
	{
		float kept = sgi_texel_kept(Pw, hemi);
		float3 lights = 0;
		float4 grid = float4(1, 1, 1, 0);
		[branch] if (sgi_bounce.w > 0 || (kept >= 0 && sgi_apply.y > 0))
			grid = sgi_outdoor_bounce(p, P, Nf, Nv, Pw, lights);
		g.bounce = lights * sgi_bounce.x;
		if (kept >= 0)
		{
			g.remove = (1 - kept) * sgi_params.w;
			g.baked = 1;
			if (sgi_apply.y > 0)
				g.tint = lerp(float3(1, 1, 1), sgi_colour_tint(grid, hemi), sgi_apply.y);
		}
		return g;
	}
	if (tinted)
	{
		// Vanilla's light; only the colour grid's tint.
		float3 lights;
		float4 grid = sgi_outdoor_bounce(p, P, Nf, Nv, Pw, lights);
		g.bounce = lights * sgi_bounce.x;
		if (sgi_apply.y > 0 && boxed)
			g.tint = lerp(float3(1, 1, 1), sgi_colour_tint(grid, hemi), sgi_apply.y);
		return g;
	}

	sgi_light l;
	if (!sgi_half_light(p, P, Nf, Nv, l) || l.share < 0)
		return g;
	float baked = sgi_hemi(sgi_visibility(l, Nb, -L_sun_dir_w));
	g.hemi = saturate(lerp(hemi, baked, l.share));
	// L_ambient kept: all of it from r__sgi_ambient_open up, less below with the encoded sky visibility.
	g.remove = l.share * (1 - sgi_ambient_kept(baked)) * sgi_params.w;
	g.sun_share = sgi_sun_share(l, hemi, Nb, -L_sun_dir_w);
	g.tint = sgi_tint(l, Nb, -L_sun_dir_w);
	g.baked = l.share;
	g.bounce = l.bounce * (sgi_bounce.x * l.share);
	return g;
}

// Vanilla hmodel's sky colour for a surface facing d (world).
float3 sgi_hmodel_env(float3 d)
{
	float3 e0 = env_s0.SampleLevel(smp_rtlinear, d, 0).rgb;
	float3 e1 = env_s1.SampleLevel(smp_rtlinear, d, 0).rgb;
	float3 env = env_color.rgb * lerp(e0, e1, env_color.w);
	return env * env;
}

// hdiffuse: vanilla hmodel's (hmodel.h; include it first), which scales the hemi by the sky colour at the normal N
// (view). On baked light that colour is taken facing up instead, the direction sgi_sky_up() encodes the sun bounce
// against. Before sgi_combine_diffuse.
float3 sgi_combine_env_up(sgi_pixel g, float3 hdiffuse, float3 N)
{
	if (g.baked <= 0)
		return hdiffuse;
	float3 nw = mul((float3x3)m_inv_V, normalize(N));
	float3 ratio = min(sgi_hmodel_env(float3(0, 1, 0)) / max(sgi_hmodel_env(nw), 1e-4), 8);
	return L_ambient.rgb + (hdiffuse - L_ambient.rgb) * lerp(1, ratio, g.baked);
}

// hdiffuse: hmodel's, which holds all of L_ambient.
float3 sgi_combine_diffuse(sgi_pixel g, float3 hdiffuse)
{
	return (sgi_sun_hue(hdiffuse - L_ambient.rgb, g.sun_share) + L_ambient.rgb * (1 - g.remove)) * g.tint;
}

// hdiffuse with the bounced light of dynamic lights: the pixel's light (direct: the light accumulator's; hdiffuse:
// after sgi_combine_diffuse and the occlusion occ) and the bounce add in the gamma power of the light values.
float3 sgi_combine_bounce(sgi_pixel g, float3 direct, float3 hdiffuse, float3 occ)
{
	if (g.bounce.r + g.bounce.g + g.bounce.b <= 0)
		return hdiffuse;
	float gamma = max(sgi_bounce.z, 1);
	float3 lit = max(direct + hdiffuse, 0);
	return pow(pow(lit, gamma) + g.bounce * occ, 1 / gamma) - direct;
}

#endif
