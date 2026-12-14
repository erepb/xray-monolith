#ifndef SGI_HALF_H
#define SGI_HALF_H

// The lookup once per 2x2 pixel block (sgi_lookup_half.ps), for sgi_combine.h. Include after sgi_depth.h and
// sgi_lookup.h.

Texture2D<float4> s_sgi_half0; // sgi_light::sky; an outdoor block: its colour grid bounced light (sgi_half_pack_outdoor)
Texture2D<float4> s_sgi_half1; // sgi_light::sun, sgi_light::share (-1: no baked light, keep vanilla's), sky colour r, b
// sun colour r, b (-1, -1: an outdoor block; a lattice zone block: x -2 - its sun colour r); the looked-up pixel's face
// normal, view space, octahedral
Texture2D<float4> s_sgi_half2;
// x: that pixel's plane, dot(normal, position) in view space (< 0); 0: no lookup. yzw: sgi_light::bounce; an outdoor
// or a lattice zone block: sgi_outdoor_lights at that pixel
Texture2D<float4> s_sgi_half3;

struct sgi_half_out
{
	float4 h0 : SV_Target0;
	float4 h1 : SV_Target1;
	float4 h2 : SV_Target2;
	float4 h3 : SV_Target3;
};

float2 sgi_oct_encode(float3 n)
{
	n /= abs(n.x) + abs(n.y) + abs(n.z);
	return n.z >= 0 ? n.xy : (1 - abs(n.yx)) * (n.xy >= 0 ? 1 : -1);
}

float3 sgi_oct_decode(float2 o)
{
	float3 n = float3(o, 1 - abs(o.x) - abs(o.y));
	if (n.z < 0)
		n.xy = (1 - abs(n.yx)) * (n.xy >= 0 ? 1 : -1);
	return normalize(n);
}

sgi_half_out sgi_half_none()
{
	sgi_half_out o;
	o.h0 = 0;
	o.h1 = 0;
	o.h2 = 0;
	o.h3 = 0;
	return o;
}

// s: the looked-up pixel; r: its lookup.
sgi_half_out sgi_half_pack(sgi_surface s, sgi_result r)
{
	sgi_half_out o = sgi_half_none();
	o.h2.zw = sgi_oct_encode(s.Nv);
	o.h3.x = dot(s.Nv, s.Pv);
	if (r.weight <= 0)
	{
		o.h1.y = -1;
		return o;
	}
	sgi_light l = sgi_resolve(r);
	o.h0 = l.sky;
	o.h1 = float4(l.sun, l.share, l.sky_colour.rb);
	o.h2.xy = l.sun_colour.rb;
	o.h3.yzw = l.bounce;
	return o;
}

// A block lies on a pixel's plane when its face normal is within SGI_HALF_NORMAL_COS of the pixel's face normal and the
// pixel within SGI_PLANE_TOLERANCE plus a few depth steps of its plane, beyond the push of its G-buffer depth: material
// shaders push the position along the G-buffer normal (bump mapped) by height * def_virtualh (height 0..1) and store
// its depth, so the position rebuilt on the view ray lies off the plane by up to that much on one side.
#define SGI_HALF_NORMAL_COS 0.7
#define SGI_HALF_DEPTH_STEPS 4

// sgi_lookup's tolerance for a zone lookup at view depth z.
float sgi_zone_tolerance(float z)
{
	return SGI_ZONE_PLANE_TOLERANCE + SGI_HALF_DEPTH_STEPS * sgi_dz_dd(z) / 16777215.0;
}

// The tests a block's lookup fails for the pixel at Pv with face normal Nf and G-buffer normal Ng (view space): bit 0
// the face normal (n, view space), bit 1 the plane (dot(n, position) = plane).
uint sgi_half_misses(float3 n, float plane, float3 Pv, float3 Nf, float3 Ng)
{
	float tolerance = SGI_PLANE_TOLERANCE + SGI_HALF_DEPTH_STEPS * sgi_dz_dd(Pv.z) / 16777215.0;
	float off = dot(n, Pv) - plane;
	float push = plane * Ng.z * def_virtualh / Pv.z;
	float excess = max(min(0, push) - off, off - max(0, push));
	return (dot(n, Nf) < SGI_HALF_NORMAL_COS ? 1u : 0u) | (excess > tolerance ? 2u : 0u);
}

// Block kinds by their h2.x.
#define SGI_HALF_INDOOR 0
#define SGI_HALF_OUTDOOR 1 // the colour grid's bounced light (sgi_half_pack_outdoor)
#define SGI_HALF_ZONE 2 // an outdoor lightmap pixel's lattice zone light (sgi_half_pack_zone)
int sgi_half_kind(float4 h2)
{
	return h2.x >= 0 ? SGI_HALF_INDOOR : h2.x > -1.5 ? SGI_HALF_OUTDOOR : SGI_HALF_ZONE;
}

// The block whose lookup the pixel p (Pv: its view position; Nf, Ng: its face and G-buffer normals, view space) takes:
// its own or one of the three neighbours on its side, of the kind asked for, the best one on its plane, else the one
// with the closest face normal. Returns its score: above -2 on the plane, -1e9 when none is of that kind.
float sgi_half_block(int2 p, float3 Pv, float3 Nf, float3 Ng, int kind, out int3 c, out float4 h2)
{
	int2 b = p >> 1;
	int2 side = (p & 1) * 2 - 1;
	float best = -1e9;
	c = 0;
	h2 = 0;
	[unroll] for (int i = 0; i < 4; ++i)
	{
		int3 ci = int3(b + int2(i & 1, i >> 1) * side, 0);
		float plane = s_sgi_half3.Load(ci).x;
		float4 h2i = s_sgi_half2.Load(ci);
		float3 n = sgi_oct_decode(h2i.zw);
		float score = dot(n, Nf);
		if (sgi_half_misses(n, plane, Pv, Nf, Ng) != 0)
			score -= 4;
		if (plane != 0 && sgi_half_kind(h2i) == kind && score > best)
		{
			best = score;
			c = ci;
			h2 = h2i;
		}
	}
	return best;
}

// The lookup for the pixel p from the indoor block sgi_half_block picks; false when none of them looked up.
bool sgi_half_light(int2 p, float3 Pv, float3 Nf, float3 Ng, out sgi_light l)
{
	l = (sgi_light)0;
	int3 c = 0;
	float4 h2 = 0;
	if (sgi_half_block(p, Pv, Nf, Ng, SGI_HALF_INDOOR, c, h2) < -1e8)
		return false;
	float4 h1 = s_sgi_half1.Load(c);
	l.sky = s_sgi_half0.Load(c);
	l.sun = h1.x;
	l.share = h1.y;
	l.sky_colour = sgi_chroma_rb(h1.z, h1.w);
	l.sun_colour = sgi_chroma_rb(h2.x, h2.y);
	l.bounce = s_sgi_half3.Load(c).yzw;
	return true;
}

// A lattice zone block: s the looked-up outdoor lightmap pixel, r its lookup (r.weight > 0), lights its
// sgi_outdoor_lights; share sgi_zone_share.
sgi_half_out sgi_half_pack_zone(sgi_surface s, sgi_result r, float3 lights)
{
	sgi_half_out o = sgi_half_pack(s, r);
	o.h1.y = sgi_zone_share(r);
	o.h2.x = -2 - o.h2.x;
	o.h3.yzw = lights;
	return o;
}

// The lattice zone light for the outdoor lightmap pixel p from a zone block on its plane; false when there is none.
bool sgi_half_zone(int2 p, float3 Pv, float3 Nf, float3 Ng, out sgi_light l)
{
	l = (sgi_light)0;
	int3 c = 0;
	float4 h2 = 0;
	if (sgi_half_block(p, Pv, Nf, Ng, SGI_HALF_ZONE, c, h2) <= -2)
		return false;
	float4 h1 = s_sgi_half1.Load(c);
	l.sky = s_sgi_half0.Load(c);
	l.sun = h1.x;
	l.share = h1.y;
	l.sky_colour = sgi_chroma_rb(h1.z, h1.w);
	l.sun_colour = sgi_chroma_rb(-2 - h2.x, h2.y);
	return true;
}

// An outdoor block: s the looked-up pixel, bounce its sgi_colour_bounce, lights its sgi_outdoor_lights.
sgi_half_out sgi_half_pack_outdoor(sgi_surface s, float4 bounce, float3 lights)
{
	sgi_half_out o = sgi_half_none();
	o.h0 = bounce;
	o.h2 = float4(-1, -1, sgi_oct_encode(s.Nv));
	o.h3 = float4(dot(s.Nv, s.Pv), lights);
	return o;
}

// The colour grid's bounced light (sgi_colour_bounce) and the bounced light of dynamic lights (sgi_outdoor_lights) for
// the outdoor pixel p (Pv, Nf, Ng as sgi_half_block; Pw its world position): the outdoor block's sgi_half_block picks,
// on its plane or not (they vary over metres). Without one the grid's light is looked up at the pixel and the lights'
// is the lattice zone block's sgi_half_block picks, else looked up at the pixel too.
float4 sgi_outdoor_bounce(int2 p, float3 Pv, float3 Nf, float3 Ng, float3 Pw, out float3 lights)
{
	int3 c = 0;
	float4 h2 = 0;
	float4 bounce;
	[branch] if (sgi_half_block(p, Pv, Nf, Ng, SGI_HALF_OUTDOOR, c, h2) > -1e8)
	{
		bounce = s_sgi_half0.Load(c);
		lights = s_sgi_half3.Load(c).yzw;
	}
	else
	{
		float3 Nw = normalize(mul((float3x3)m_inv_V, Nf));
		bounce = sgi_colour_bounce(Pw, Nw, -L_sun_dir_w);
		lights = 0;
		[branch] if (sgi_bounce.w > 0)
		{
			[branch] if (sgi_half_block(p, Pv, Nf, Ng, SGI_HALF_ZONE, c, h2) > -1e8)
				lights = s_sgi_half3.Load(c).yzw;
			else
				lights = sgi_outdoor_lights(Pw, Nw);
		}
	}
	return bounce;
}

#endif
