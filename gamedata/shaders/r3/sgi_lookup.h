#ifndef SGI_LOOKUP_H
#define SGI_LOOKUP_H

// Baked surface samples (level.sgi). Layout mirrored from src/Layers/xrRenderPC_R4/sgi_format.h and sgi.cpp.

#include "sgi_depth.h"
#include "sgi_shoulder.h"

Texture3D<uint> s_sgi_blocks; // per 4x4x4-brick block: slot + 1, 0 when nothing is baked there
Texture2D<uint> s_sgi_block_bricks; // per block 64 texels: brick slot + 1, 0 for no brick
// Per brick 64 texels, x: first sample << 8 | lost flags << 5 | sample count; y: the samples per group, 5 bits each.
// A point's samples are stored by group, the axis their normal lies closest to: +x, -x, +y, -y, +z, -z (sgi.cpp Upload).
Texture2D<uint2> s_sgi_points;
// Per sample (sgi.cpp Upload): x normal x, y as snorm16; y normal z as snorm16, plane offset from the lattice point as
// snorm16 of offset / (2 * spacing); z slab below and above in whole millimetres, openness * 255, sun exponent, a byte
// each; w colour (sgi_sample::colour)
Texture2D<uint4> s_sgi_samples;
Texture2D<uint> s_sgi_lines; // per sample texel: sgi::Sample::region bits 16-31 (sgi_on_line_side)
// Per sample: bounced sun irradiance per unit sun irradiance at the 24 whole game hours from 00:00 (sgi::SUN_HOURS; the
// moon at night), one byte each: hours 0..7 in s_sgi_light.zw, 8..23 in s_sgi_sun (low byte of each word first); value
// 0 for byte 0, else 2^((byte - 1) / 254 * stops - stops) * 2^((sample info >> 24) - 128), stops = sgi_encoding.x.
Texture2D<uint4> s_sgi_light; // per sample: xy half floats, sky L1 (4); zw sun hours 0..7
Texture2D<uint4> s_sgi_sun; // per sample: sun hours 8..23
// phase_sgi_mark: 1 where a static mesh of an indoor sector was drawn; 0.5 where a dynamic object whose hemi cube
// comes from the baked light was (CSgi::DynamicCube), SGI_MARK_VERTEX (.375) where a static mesh lit per vertex was
// (CSgi::UpdateSurfaces);
// SGI_MARK_TEXEL (.225) where an outdoor static mesh with a patched hemi lightmap was (CSgi::UpdateSurfaces),
// SGI_MARK_TREE_BAKED (.2375) where a tree or detail object lit from the bake was (CSgi::UpdateTrees,
// CSgi::UpdateDetails), SGI_MARK_COLLAPSED (.875) where
// an outdoor mesh's triangles on collapsed lightmap charts were (CSgi::CollapsedDraws); SGI_MARK_HUD
// (.78) where the HUD was, SGI_MARK_HUD_DYNAMIC (.625) there while the player is lit by surface GI; under .25 other
// categories while r__sgi_debug 16 marks them; else 0.
Texture2D<float> s_sgi_indoor;
// SGI_MARK_COLLAPSED pixels: x their mesh's baked hemi; yzw the colour of luminance 1 of its baked light, the sky's and
// the sun bounce's chroma mixed by the sun bounce's share (sgi_mark_tris.ps). Elsewhere stale.
Texture2D<float4> s_sgi_collapsed;
// Per frame, the objects and meshes of those 0.5 and .375 pixels (CSgi::AddObject), 4 texels each: centre and sun
// share, then the box's three half axes, the first with w unused, the other two with the r and b of the object's
// light's chroma.
// Entry 0: the view entity's values, for the HUD and for marked pixels in no box.
Texture2D<float4> s_sgi_objects;

// Baked light applies only to static meshes of indoor sectors.
bool sgi_indoor(int2 p)
{
	return s_sgi_indoor.Load(int3(p, 0)) > 0.9375;
}

bool sgi_dynamic(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.25 && m < 0.75;
}

// A pixel of a static mesh lit per vertex; also sgi_dynamic.
bool sgi_vertex_lit(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.3125 && m < 0.4375;
}

bool sgi_hud(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.5625 && m < 0.8125;
}

bool sgi_texel(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.2125 && m < 0.23125;
}

// A pixel of a tree whose hemi is the baked one (its hemi scale and bias from the bake), or of a detail object lit
// from the bake.
bool sgi_tree(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.23125 && m < 0.25;
}

// A pixel of a collapsed lightmap chart: its hemi is s_sgi_collapsed's.
bool sgi_collapsed(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return m > 0.8125 && m < 0.9375;
}

uniform float4 sgi_grid; // block table origin in blocks; lattice spacing in metres, 0 when no data is loaded
uniform float4 sgi_grid_dims; // block table size in blocks
uniform float4 sgi_encode; // r__sgi_hemi_scale, r__sgi_anchor, 1 / r__sgi_gamma, sun luminance * r__sgi_sun_bounce / r__sgi_hemi_scale
uniform float4 sgi_apply; // x: share of L_ambient kept per unit encoded sky visibility (all of it from
                        // r__sgi_ambient_open up); y: r__sgi_colour; z: baked boxes in sgi_boxes, 0 while the patched lightmaps are
                        // not bound; w: r__sgi_colour_vanilla
#define SGI_BOXES 16 // blender_sgi.h
uniform float4 sgi_boxes[SGI_BOXES * 2]; // per baked box: min, max (world, xyz)
uniform float4 sgi_sun_hours; // the two stored sun hours around the game time (x, y) and their weights (z, w)
uniform float4 sgi_env_color; // env_color of phase_combine
uniform float4 sgi_objects; // x: entries in s_sgi_objects, 0 before the first upload
uniform float4 sgi_encoding; // the loaded level.sgi's decode parameters (sgi::Encoding): x sun stops, y colour range
uniform float4 sgi_shoulder_knee; // x: r__sgi_hemi_knee
uniform float4 sgi_sky; // x: sgi_sky_up_env() as the CPU last read it back (CSgi::ReadSkyUp), 0 before the first;
                        // y: L_ambient's luminance over r__sgi_hemi_scale: the rest of open ground's light
                        // (CSgi::BounceSky)
TextureCube s_sgi_env0; // the sky cubemaps of phase_combine
TextureCube s_sgi_env1;

// Luminance of the sky light vanilla's hemi model (hmodel.h) gives an up-facing surface per unit hemi.
float sgi_sky_up_env()
{
	float3 e0 = s_sgi_env0.SampleLevel(smp_rtlinear, float3(0, 1, 0), 0).rgb;
	float3 e1 = s_sgi_env1.SampleLevel(smp_rtlinear, float3(0, 1, 0), 0).rgb;
	float3 env = sgi_env_color.rgb * lerp(e0, e1, sgi_env_color.w);
	return max(dot(env * env, float3(0.3, 0.59, 0.11)), 1e-3);
}

float sgi_sky_up()
{
	float s = sgi_sky.x;
	[branch] if (s <= 0)
		s = sgi_sky_up_env();
	return s;
}

#define SGI_ROW_SHIFT 12 // texture rows of 4096 texels
#define SGI_NOT_BAKED 0xFFFFFFFF
#define SGI_GROUPS 6
// A sample lies within acos(1 / sqrt(3)) of its group's axis, so it can be within acos(min_score) of a normal only in
// groups whose axis has at least cos(acos(min_score) + acos(1 / sqrt(3))) with it; less a margin for rounding.
#define SGI_GROUP_COS_FACE 0.15 // min_score SGI_NORMAL_COS: 0.164
#define SGI_GROUP_COS_ANY -0.82 // min_score 0: -0.816
#define SGI_PLANE_TOLERANCE 0.02 // metres beyond the sample's slab
// The same for an outdoor lightmap pixel's lattice zone lookup, before depth precision: its position is rebuilt from
// the depth buffer, on its triangle, and a surface just behind it (a sheet on a board) must not match.
#define SGI_ZONE_PLANE_TOLERANCE 0.005
#define SGI_REGION_TOLERANCE 0.02 // metres beyond the sample's region
#define SGI_REGION_STEPS 15.0 // sgi::REGION_STEPS
#define SGI_NORMAL_COS 0.9 // face normal against the sample's (the bake's hit lookup uses the same)
#define SGI_LOST_OVERFLOW 1
#define SGI_LOST_HIDDEN 2

int3 sgi_address(uint i)
{
	return int3(i & ((1u << SGI_ROW_SHIFT) - 1), i >> SGI_ROW_SHIFT, 0);
}

// A colour of luminance 1 (.3, .59, .11) from its r and b.
float3 sgi_chroma_rb(float r, float b)
{
	return float3(r, max((1 - 0.3 * r - 0.11 * b) / 0.59, 0), b);
}

// One chroma of sgi_sample::colour: v holds its r byte, then its b byte.
float3 sgi_unpack_colour(uint v)
{
	float2 rb = exp2((float2(v & 0xFF, (v >> 8) & 0xFF) - 128) / 127 * sgi_encoding.y);
	return sgi_chroma_rb(rb.x, rb.y);
}

uint sgi_local(int3 q)
{
	int3 l = q & 3;
	return uint(l.x + l.y * 4 + l.z * 16);
}

// The lattice point's packed entry (see s_sgi_points); x SGI_NOT_BAKED when its brick holds no samples.
uint2 sgi_point(int3 q)
{
	const uint2 none = uint2(SGI_NOT_BAKED, 0);
	int3 brick = q >> 2;
	int3 b = (brick >> 2) - int3(sgi_grid.xyz);
	if (any(b < 0) || any(b >= int3(sgi_grid_dims.xyz)))
		return none;
	uint block = s_sgi_blocks.Load(int4(b, 0));
	if (block == 0)
		return none;
	uint slot = s_sgi_block_bricks.Load(sgi_address((block - 1) * 64 + sgi_local(brick)));
	if (slot == 0)
		return none;
	return s_sgi_points.Load(sgi_address((slot - 1) * 64 + sgi_local(q)));
}

struct sgi_sample
{
	float3 n; // world
	float offset; // plane offset from the lattice point along n, metres
	float below; // slab, metres, <= 0
	float above; // >= 0
	uint axis; // dominant axis of the normal: 0 x, 1 y, 2 z
	uint region; // sgi::Sample::region
	float open;
	float sun_scale; // value of sun byte 255
	// The chroma (colour / its luminance) of the sky light and of the bounced sun light the sample receives, per chroma
	// one byte for r and one for b, log2 over -range..range (sgi_encoding.y) with 128 white; sky bits 0-15, sun 16-31.
	uint colour;
};

// The octahedral normal of sgi::Sample::normal, unorm16 x and y.
float3 sgi_unpack_normal(uint v)
{
	float2 p = float2(v & 0xFFFF, v >> 16) / 65535.0 * 2 - 1;
	float z = 1 - abs(p.x) - abs(p.y);
	if (z < 0)
		p = (1 - abs(p.yx)) * (p >= 0 ? 1.0 : -1.0);
	return normalize(float3(p, z));
}

// sgi::SampleAxis: the dominant axis of a packed normal, from its integer octahedral coordinates.
uint sgi_sample_axis(uint v)
{
	int ax = abs(2 * int(v & 0xFFFF) - 65535), ay = abs(2 * int(v >> 16) - 65535);
	int3 a = int3(ax, ay, 65535 - ax - ay);
	if (a.z < 0)
		a = int3(65535 - ay, 65535 - ax, -a.z);
	if (a.x >= a.y && a.x >= a.z)
		return 0;
	return a.y >= a.z ? 1 : 2;
}

// The normal, plane and region of a sample; the rest stays 0.
sgi_sample sgi_decode_plane(uint4 r)
{
	sgi_sample s = (sgi_sample)0;
	s.n = sgi_unpack_normal(r.x);
	s.offset = float(asint(r.y << 16) >> 16) / 32767.0 * 2 * sgi_grid.w;
	s.axis = sgi_sample_axis(r.x);
	s.region = r.y >> 16;
	s.below = -float(r.z & 0xFF) * 0.001;
	s.above = float((r.z >> 8) & 0xFF) * 0.001;
	return s;
}

// Whether rel (from the lattice point) lies within SGI_REGION_TOLERANCE of the sample's region (sgi::InRegion).
bool sgi_in_region(sgi_sample s, float3 rel)
{
	float2 v = s.axis == 0 ? rel.yz : (s.axis == 1 ? rel.xz : rel.xy);
	float4 q = float4(s.region & 15, (s.region >> 4) & 15, (s.region >> 8) & 15, (s.region >> 12) & 15);
	float4 lim = (q / SGI_REGION_STEPS * 2 - 1) * sgi_grid.w;
	return all(v >= lim.xz - SGI_REGION_TOLERANCE) && all(v <= lim.yw + SGI_REGION_TOLERANCE);
}

// Whether rel (from the lattice point) lies on the side of the sample's region line (sgi::RegionLine), divider its
// s_sgi_lines texel; 0: no line.
bool sgi_on_line_side(uint divider, uint axis, float3 rel)
{
	if (divider == 0)
		return true;
	float2 v = axis == 0 ? rel.yz : (axis == 1 ? rel.xz : rel.xy);
	float angle = float(divider & 255) * (6.28318531 / 256.0);
	float offset = (float(divider >> 8) - 128.0) / 127.0 * 1.41421356 * sgi_grid.w;
	return cos(angle) * v.x + sin(angle) * v.y >= offset;
}

sgi_sample sgi_decode(uint4 r)
{
	sgi_sample s = sgi_decode_plane(r);
	s.open = float((r.z >> 16) & 0xFF) / 255.0;
	s.sun_scale = exp2(float(r.z >> 24) - 128.0);
	s.colour = r.w;
	return s;
}

struct sgi_result
{
	bool baked; // some corner lies in a baked brick
	float weight; // trilinear weight of the corners that found a sample
	float open; // weighted by those corners
	float3 n; // of the strongest corner's sample
	float plane; // its plane distance from the world origin
	// Weight of the corners without a matching sample, by reason: x patches over the cap, y some patch hidden, w no
	// plane matched (these drop out, the others are renormalised), z not baked (vanilla's share). Hidden
	// patches are samples without light, so they darken only the surfaces they match.
	float4 lost;
	float4 sky; // weighted by the corners that found a sample: L1 incident radiance under a white sky of radiance 1
	float sun; // the same: bounced sun irradiance per unit sun irradiance at the game time
	float3 sky_colour; // the same: chroma of the sky light
	float3 sun_colour; // the same: chroma of the bounced sun light
	float4 bounce; // rgb: bounced light of dynamic lights, weighted by the corners whose sample has a panel; w: their weight
	uint panel; // the strongest corner's sample's panel + 1, 0 for none or without a transfer
};

// The light transfer (sgi::Transfer). Per sample texel: its panel + 1, 0 for none.
Texture2D<uint> s_sgi_panel_of;
// Per panel two texels: its four nodes; its column (x, y), its group (z).
Texture2D<uint4> s_sgi_panels;
Texture2D<float4> s_sgi_nodes; // per node: the bounced irradiance of dynamic lights there
// x: r__sgi_lights, 0 without a transfer; y: the panels' column size in metres; z: r__sgi_lights_gamma; w: the node of
// the first outdoor piece + 1 (a piece's node follows in the pieces' order), 0 without outdoor nodes
uniform float4 sgi_bounce;

// The bounced light at world position P on a panel: its nodes' at P's place in its column.
float3 sgi_panel_light(uint panel, float3 P)
{
	uint4 nodes = s_sgi_panels.Load(sgi_address(panel * 2));
	uint4 info = s_sgi_panels.Load(sgi_address(panel * 2 + 1));
	uint axis = info.z >> 1;
	float2 at = axis == 0 ? P.yz : axis == 1 ? P.xz : P.xy;
	float2 t = saturate(at / sgi_bounce.y - float2(int2(info.xy)));
	float3 low = lerp(s_sgi_nodes.Load(sgi_address(nodes.x)).rgb, s_sgi_nodes.Load(sgi_address(nodes.y)).rgb, t.x);
	float3 high = lerp(s_sgi_nodes.Load(sgi_address(nodes.z)).rgb, s_sgi_nodes.Load(sgi_address(nodes.w)).rgb, t.x);
	return lerp(low, high, t.y);
}

#define SGI_Y0 0.282095
#define SGI_Y1 0.488603

// Irradiance / pi at normal n (world) from L1 incident radiance (Y0, Y1 * (y, z, x)).
float sgi_sky_visibility(float4 L, float3 n)
{
	float E = 3.14159265 * SGI_Y0 * L.x + 2.0943951 * SGI_Y1 * dot(L.yzw, n.yzx);
	return max(E, 0) / 3.14159265;
}

// One stored hour as a share of sun_scale.
float sgi_sun_hour(uint4 l, uint4 s, uint hour)
{
	uint word = hour < 8 ? (hour < 4 ? l.z : l.w) : s[(hour - 8) >> 2];
	uint b = (word >> ((hour & 3) * 8)) & 0xFF;
	return b ? exp2((float(b - 1) / 254.0 - 1.0) * sgi_encoding.x) : 0;
}

// Bounced sun irradiance per unit sun irradiance at the game time, from a sample's texels of s_sgi_light and s_sgi_sun.
float sgi_sun_bounce(uint4 l, uint4 s, float scale)
{
	float b = sgi_sun_hours.z * sgi_sun_hour(l, s, uint(sgi_sun_hours.x)) +
		sgi_sun_hours.w * sgi_sun_hour(l, s, uint(sgi_sun_hours.y));
	return b * scale;
}

// P: world position. Nf: face normal, world. When nf_ok, samples must be within SGI_NORMAL_COS of Nf; otherwise (the
// depths around the pixel are off one plane) Nf only picks the closest sample facing its hemisphere. tolerance: metres
// P may lie beyond a sample's slab (SGI_PLANE_TOLERANCE, or sgi_zone_tolerance for a zone lookup).
sgi_result sgi_lookup(float3 P, float3 Nf, bool nf_ok, float tolerance)
{
	sgi_result res = (sgi_result)0;
	float c = max(sgi_grid.w, 1e-3);
	int corners = sgi_grid.w > 0 ? 8 : 0;
	float3 g = P / c;
	float3 base = floor(g);
	float3 f = g - base;
	int3 ib = int3(base);
	float best_w = 0;
	uint last_panel = 0;
	float3 last_bounce = 0;
	float min_score = nf_ok ? SGI_NORMAL_COS : 0;
	float group_cos = nf_ok ? SGI_GROUP_COS_FACE : SGI_GROUP_COS_ANY;
	[loop] for (int corner = 0; corner < corners; ++corner)
	{
		int3 o = int3(corner & 1, (corner >> 1) & 1, corner >> 2);
		float3 t = o ? f : 1 - f;
		float w = t.x * t.y * t.z;
		int3 q = ib + o;
		uint2 pt = sgi_point(q);
		if (pt.x == SGI_NOT_BAKED)
		{
			res.lost.z += w;
			continue;
		}
		res.baked = true;
		uint lost = (pt.x >> 5) & 7;
		uint k = pt.x >> 8;
		float3 L = float3(q) * c;
		float best_score = -2;
		uint best_index = 0;
		[loop] for (uint group = 0; group < SGI_GROUPS; ++group)
		{
			uint end = k + ((pt.y >> (group * 5)) & 31);
			float3 axis = float3((group >> 1) == 0, (group >> 1) == 1, (group >> 1) == 2) * ((group & 1) ? -1 : 1);
			if (dot(axis, Nf) < group_cos)
			{
				k = end;
				continue;
			}
			[loop] for (; k < end; ++k)
			{
				sgi_sample s = sgi_decode_plane(s_sgi_samples.Load(sgi_address(k)));
				float score = dot(s.n, Nf);
				if (score < min_score)
					continue;
				float dist = dot(s.n, P - L) - s.offset;
				if (max(s.below - dist, dist - s.above) > tolerance)
					continue;
				if (!sgi_in_region(s, P - L) || !sgi_on_line_side(s_sgi_lines.Load(sgi_address(k)), s.axis, P - L))
					continue;
				if (score > best_score)
				{
					best_score = score;
					best_index = k;
				}
			}
		}
		if (best_score < -1)
		{
			if (lost & SGI_LOST_OVERFLOW)
				res.lost.x += w;
			else if (lost & SGI_LOST_HIDDEN)
				res.lost.y += w;
			else
				res.lost.w += w;
			continue;
		}
		sgi_sample best = sgi_decode(s_sgi_samples.Load(sgi_address(best_index)));
		res.weight += w;
		res.open += w * best.open;
		uint4 l = s_sgi_light.Load(sgi_address(best_index));
		res.sky += w * float4(f16tof32(l.x), f16tof32(l.x >> 16), f16tof32(l.y), f16tof32(l.y >> 16));
		res.sun += w * sgi_sun_bounce(l, s_sgi_sun.Load(sgi_address(best_index)), best.sun_scale);
		res.sky_colour += w * sgi_unpack_colour(best.colour);
		res.sun_colour += w * sgi_unpack_colour(best.colour >> 16);
		uint panel = 0;
		[branch] if (sgi_bounce.x > 0)
		{
			panel = s_sgi_panel_of.Load(sgi_address(best_index));
			if (panel != 0)
			{
				if (panel != last_panel)
				{
					last_panel = panel;
					last_bounce = sgi_panel_light(panel - 1, P);
				}
				res.bounce += w * float4(last_bounce, 1);
			}
		}
		if (w > best_w)
		{
			best_w = w;
			res.panel = panel;
			res.n = best.n;
			res.plane = best.offset + dot(best.n, L);
		}
	}
	return res;
}

// One pass of sgi_lookup_bounce over the lattice points around P. strict: a sample takes the pixel within
// SGI_PLANE_TOLERANCE of its slab, in its region and on its line's side; otherwise within SGI_BOUNCE_REACH of its slab
// alone, the nearer the stronger. The samples of a point that take the pixel are blended by how they face it.
#define SGI_BOUNCE_REACH 0.1
float4 sgi_lookup_bounce_pass(float3 P, float3 N, bool strict, out uint panel)
{
	float4 sum = 0;
	panel = 0;
	float c = sgi_grid.w;
	float3 g = P / c;
	float3 base = floor(g);
	float3 f = g - base;
	int3 ib = int3(base);
	float best_w = 0;
	uint last_panel = 0;
	float3 last_bounce = 0;
	[loop] for (int corner = 0; corner < 8; ++corner)
	{
		int3 o = int3(corner & 1, (corner >> 1) & 1, corner >> 2);
		float3 t = o ? f : 1 - f;
		float w = t.x * t.y * t.z;
		int3 q = ib + o;
		uint2 pt = sgi_point(q);
		if (pt.x == SGI_NOT_BAKED)
			continue;
		uint k = pt.x >> 8;
		float3 L = float3(q) * c;
		float4 here = 0;
		float here_best = 0;
		uint here_panel = 0;
		[loop] for (uint group = 0; group < SGI_GROUPS; ++group)
		{
			uint end = k + ((pt.y >> (group * 5)) & 31);
			float3 axis = float3((group >> 1) == 0, (group >> 1) == 1, (group >> 1) == 2) * ((group & 1) ? -1 : 1);
			if (dot(axis, N) < SGI_GROUP_COS_ANY)
			{
				k = end;
				continue;
			}
			[loop] for (; k < end; ++k)
			{
				sgi_sample s = sgi_decode_plane(s_sgi_samples.Load(sgi_address(k)));
				float score = dot(s.n, N);
				if (score <= 0)
					continue;
				float dist = dot(s.n, P - L) - s.offset;
				float off = max(s.below - dist, dist - s.above);
				if (off > (strict ? SGI_PLANE_TOLERANCE : SGI_BOUNCE_REACH))
					continue;
				if (strict &&
				    (!sgi_in_region(s, P - L) || !sgi_on_line_side(s_sgi_lines.Load(sgi_address(k)), s.axis, P - L)))
					continue;
				if (!strict)
					score *= 0.01 / (0.01 + max(off, 0));
				uint found = s_sgi_panel_of.Load(sgi_address(k));
				if (found == 0)
					continue;
				if (found != last_panel)
				{
					last_panel = found;
					last_bounce = sgi_panel_light(found - 1, P);
				}
				here += score * float4(last_bounce, 1);
				if (score > here_best)
				{
					here_best = score;
					here_panel = found;
				}
			}
		}
		if (here.w <= 0)
			continue;
		sum += w * here / here.w;
		if (w > best_w)
		{
			best_w = w;
			panel = here_panel;
		}
	}
	return sum;
}

// The bounced light of dynamic lights at world position P with face normal N on a static surface the indoor lookup
// does not serve (a vertex-lit mesh): rgb the light weighted by the lattice points whose samples take the pixel, w
// their weight; panel the nearest point's panel + 1, 0 for none. Where no sample takes the pixel strictly (rounded
// edges), the nearest ones by plane do.
float4 sgi_lookup_bounce(float3 P, float3 N, out uint panel)
{
	panel = 0;
	if (sgi_grid.w <= 0 || sgi_bounce.x <= 0)
		return 0;
	float4 sum = sgi_lookup_bounce_pass(P, N, true, panel);
	[branch] if (sum.w <= 0)
		sum = sgi_lookup_bounce_pass(P, N, false, panel);
	return sum;
}

// Share of the baked light in the final hemi; the rest is vanilla's.
float sgi_share(sgi_result r)
{
	float all = r.weight + r.lost.z;
	return all > 0 ? saturate(r.weight / all) : 0;
}

// Share of an outdoor lightmap pixel's hemi the lattice zones take (Baker::PlaceZones bakes samples only on the surfaces
// of texels lit apart across an occluder): the weight of its corners that matched a sample; the rest keeps the texel's.
float sgi_zone_share(sgi_result r)
{
	return saturate(r.weight);
}

// Whether the brick block of the lattice point q holds any brick (sgi_point's first load).
bool sgi_block_baked(int3 q)
{
	int3 b = (q >> 4) - int3(sgi_grid.xyz);
	if (sgi_grid.w <= 0 || any(b < 0) || any(b >= int3(sgi_grid_dims.xyz)))
		return false;
	return s_sgi_blocks.Load(int4(b, 0)) != 0;
}

// A lookup with weight > 0 per unit weight: what the hemi, the ambient share, the sun share and the tint
// need besides the bump normal.
struct sgi_light
{
	float4 sky; // L1 incident radiance under a white sky of radiance 1
	float sun; // bounced sun irradiance per unit sun irradiance at the game time
	float share; // sgi_share
	float3 sky_colour; // chroma of the sky light, luminance 1
	float3 sun_colour; // chroma of the bounced sun light, luminance 1
	float3 bounce; // bounced irradiance of dynamic lights
};

sgi_light sgi_resolve(sgi_result r)
{
	float W = r.weight;
	sgi_light l;
	l.sky = r.sky / W;
	l.sun = r.sun / W;
	l.share = sgi_share(r);
	l.sky_colour = r.sky_colour / W;
	l.sun_colour = r.sun_colour / W;
	l.bounce = r.bounce.w > 0 ? r.bounce.rgb / r.bounce.w : 0;
	return l;
}

// Sky visibility of the pixel, sun bounce included. Nb: bump normal, world.
float sgi_visibility(sgi_light l, float3 Nb, float3 to_sun)
{
	float sun = l.sun * smoothstep(-0.05, 0.05, to_sun.y);
	return sgi_sky_visibility(l.sky, Nb) + sgi_encode.w / (sgi_sky_up() + sgi_sky.y) * sun;
}

// r__sgi_hemi_scale * V for surfaces in the open, as vanilla's hemi there; from the anchor down the baked light falls off as
// V^(1 / gamma), continuous with that law at the anchor; above r__sgi_hemi_knee through sgi_shoulder.
float sgi_hemi(float V)
{
	float anchor = sgi_encode.y;
	float h = V >= anchor ? sgi_encode.x * V : sgi_encode.x * anchor * pow(max(V / anchor, 1e-8), sgi_encode.z);
	return sgi_shoulder(h, sgi_shoulder_knee.x);
}
// The sky visibility sgi_hemi gives hemi for (the baked or the G-buffer's).
float sgi_hemi_visibility(float hemi)
{
	float h = sgi_shoulder_inverse(hemi, sgi_shoulder_knee.x) / max(sgi_encode.x, 1e-3);
	float anchor = sgi_encode.y;
	return h >= anchor ? h : anchor * pow(max(h / anchor, 1e-8), 1 / sgi_encode.z);
}
// Share of L_ambient kept at hemi (the baked or the G-buffer's): all of it from r__sgi_ambient_open up.
float sgi_ambient_kept(float hemi)
{
	return saturate(sgi_apply.x * hemi / max(sgi_encode.x, 1e-3));
}

// Neither indoor nor sgi_dynamic nor texel / collapsed: the light is vanilla's. With r__sgi_colour_vanilla such pixels
// in a baked box take the colour grid's tint as texel pixels do.
bool sgi_vanilla_tinted(int2 p)
{
	float m = s_sgi_indoor.Load(int3(p, 0));
	return sgi_apply.w > 0 && m < 0.2125;
}

bool sgi_in_baked_box(float3 Pw)
{
	[loop] for (uint i = 0; i < uint(sgi_apply.z); ++i)
		if (all(Pw >= sgi_boxes[i * 2].xyz) && all(Pw <= sgi_boxes[i * 2 + 1].xyz))
			return true;
	return false;
}

// Share of L_ambient an sgi_texel pixel at Pw keeps: the indoor rule from its hemi (CSgi::UpdateSurfaces); -1
// outside the baked boxes, where its hemi is vanilla's.
float sgi_texel_kept(float3 Pw, float hb)
{
	return sgi_in_baked_box(Pw) ? sgi_ambient_kept(hb) : -1;
}

// The sun bounce's share of the sky visibility V of the pixel.
float sgi_sun_part(sgi_light l, float3 Nb, float V)
{
	return V > 0 ? saturate(1 - sgi_sky_visibility(l.sky, Nb) / V) : 0;
}

// Share of the hemi sgi_combine gives hmodel that is bounced sun light: the sun bounce's share of V taken as its share of the
// baked hemi (exact when one term dominates), times the baked hemi's share of the blend with vanilla hb.
float sgi_sun_share(sgi_light l, float hb, float3 Nb, float3 to_sun)
{
	float V = sgi_visibility(l, Nb, to_sun);
	float baked = sgi_hemi(V);
	float h = lerp(hb, baked, l.share);
	float sun = sgi_sun_part(l, Nb, V);
	return h > 0 ? saturate(l.share * baked * sun / h) : 0;
}

// Colour of luminance 1 of the light l: the sky's and the sun bounce's chroma mixed by the sun bounce's share of V.
float3 sgi_light_chroma(sgi_light l, float3 Nb, float3 to_sun)
{
	float V = sgi_visibility(l, Nb, to_sun);
	float sun = sgi_sun_part(l, Nb, V);
	float3 t = lerp(l.sky_colour, l.sun_colour, sun);
	return t / max(dot(t, float3(0.3, 0.59, 0.11)), 1e-3);
}

// Colour of luminance 1 combine_1 gives the light: sgi_light_chroma faded to white by the baked light's share of the
// blend and by r__sgi_colour.
float3 sgi_tint(sgi_light l, float3 Nb, float3 to_sun)
{
	return lerp(float3(1, 1, 1), sgi_light_chroma(l, Nb, to_sun), l.share * sgi_apply.y);
}

// Colour of luminance 1 of the collapsed chart pixel p: its mesh's (s_sgi_collapsed), towards the lattice zone light z
// by share.
float3 sgi_collapsed_tint(int2 p, sgi_light z, float share, float3 Nb, float3 to_sun)
{
	float3 t = s_sgi_collapsed.Load(int3(p, 0)).yzw;
	if (share > 0)
		t = lerp(t, sgi_light_chroma(z, Nb, to_sun), share);
	return t;
}

// The colour grid (sgi::ColourGrid): per world cell of sgi_colour_grid.w metres and normal axis (+x, -x, +y, -y, +z, -z)
// the chromas of the bounced sky light and of the bounced sun light on outdoor surfaces; the light straight from the sky
// is white. Cells in blocks of 4x4x4.
Texture3D<uint> s_sgi_colour_blocks; // per block: slot + 1, 0 for none
Texture2D<uint4> s_sgi_colour_masks; // per slot and axis: the 64 cells' bits (x + 4 * y + 16 * z), low word first; first entry
Texture2D<uint2> s_sgi_colour_entries; // per entry: colour as sgi_sample::colour; mean bounced sky visibility, mean daily sun bounce (halves)
uniform float4 sgi_colour_grid; // block table origin in blocks; cell size in metres, 0 when no grid is loaded
uniform float4 sgi_colour_dims; // block table size in blocks

// The index of the entry of cell c and the axis; false when there is none.
bool sgi_colour_index(int3 c, uint axis, out uint index)
{
	index = 0;
	int3 b = (c >> 2) - int3(sgi_colour_grid.xyz);
	if (any(b < 0) || any(b >= int3(sgi_colour_dims.xyz)))
		return false;
	uint slot = s_sgi_colour_blocks.Load(int4(b, 0));
	if (slot == 0)
		return false;
	uint4 m = s_sgi_colour_masks.Load(sgi_address((slot - 1) * 6 + axis));
	uint bit = sgi_local(c);
	uint below = (1u << (bit & 31)) - 1;
	uint word = bit < 32 ? m.x : m.y;
	if ((word & (below + 1)) == 0)
		return false;
	index = m.z + (bit < 32 ? countbits(m.x & below) : countbits(m.x) + countbits(m.y & below));
	return true;
}

bool sgi_colour_entry(int3 c, uint axis, out uint2 e, out uint index)
{
	e = 0;
	if (!sgi_colour_index(c, axis, index))
		return false;
	e = s_sgi_colour_entries.Load(sgi_address(index));
	return true;
}

// The outdoor pieces of the light transfer (sgi::TransferPiece). Per colour grid entry: its first piece, above bit 24
// their number. Per piece two texels: normal, plane offset (float bits), slab below | above << 16 in millimetres, links
// 18-25; mask low, mask high, links 0-8, links 9-17 (3 bits a link, sgi::PieceSlot).
Texture2D<uint> s_sgi_entry_pieces;
Texture2D<uint4> s_sgi_pieces;
#define SGI_PIECE_NONE 7
#define SGI_PIECE_MARGIN 0.25 // metres a surface may lie from the piece it takes

bool sgi_entry_pieces(int3 c, uint axis, out uint first, out uint count)
{
	first = 0;
	count = 0;
	uint index;
	if (!sgi_colour_index(c, axis, index))
		return false;
	uint v = s_sgi_entry_pieces.Load(sgi_address(index));
	first = v & 0xFFFFFF;
	count = v >> 24;
	return count != 0;
}

// sgi::PieceDistance: a, b the piece's texels, k its axis (0 x, 1 y, 2 z), local the position in its cell.
float sgi_piece_distance(uint4 a, uint4 b, uint k, float3 local, out float slab)
{
	float s = dot(sgi_unpack_normal(a.x), local) - asfloat(a.y);
	slab = max(max(-0.001 * float(a.z & 0xFFFF) - s, s - 0.001 * float(a.z >> 16)), 0);
	float square = sgi_colour_grid.w / 8;
	float2 uv = (k == 0 ? local.yz : k == 1 ? local.xz : local.xy) / square;
	int2 at = clamp(int2(floor(uv)), 0, 7);
	float best = -1;
	[loop] for (uint i = 0; i < 9; ++i)
	{
		int2 c = at + int2(i % 3, i / 3) - 1;
		uint bit = uint(clamp(c.x + c.y * 8, 0, 63));
		bool held = all(c >= 0) && all(c <= 7) && (((bit < 32 ? b.x : b.y) >> (bit & 31)) & 1) != 0;
		float2 d = max(max(float2(c) - uv, uv - float2(c + 1)), 0);
		float d2 = dot(d, d);
		if (held && (best < 0 || d2 < best))
			best = d2;
	}
	return best < 0 ? 1000 : max(slab, sqrt(best) * square);
}

// A piece as sgi_piece_lights picks it: its index, its distance, its links and its cell.
struct sgi_piece
{
	uint index;
	float dist;
	uint3 links;
	int3 cell;
};

// The pieces of the entry of cell c and the axis (k: 0 x, 1 y, 2 z) against best, the nearest so far by
// sgi_piece_distance, and flat, the nearest by its slab alone; local: the position from c's low corner.
void sgi_cell_pieces(int3 c, uint axis, uint k, float3 local, inout sgi_piece best, inout sgi_piece flat)
{
	uint first, count;
	if (sgi_entry_pieces(c, axis, first, count))
	{
		[loop] for (uint i = 0; i < count; ++i)
		{
			uint4 a = s_sgi_pieces.Load(sgi_address((first + i) * 2));
			uint4 b = s_sgi_pieces.Load(sgi_address((first + i) * 2 + 1));
			float slab;
			float d = sgi_piece_distance(a, b, k, local, slab);
			if (d < best.dist)
			{
				best.dist = d;
				best.index = first + i;
				best.links = uint3(b.z, b.w, a.w);
				best.cell = c;
			}
			if (slab < flat.dist)
			{
				flat.dist = slab;
				flat.index = first + i;
				flat.links = uint3(b.z, b.w, a.w);
				flat.cell = c;
			}
		}
	}
}

// The bounced irradiance of dynamic lights on an outdoor surface at Pw with face normal Nf. Per axis facing Nf: the
// piece the surface lies on (sgi::PieceNear), its node and those of the pieces it continues into over the 8 cells
// around Pw (trilinear over those found). The axes weighted by Nf^2 and by how near the piece is. Loops without break
// or continue: the compiler takes minutes over the unrolled form and over those.
float3 sgi_piece_lights(float3 Pw, float3 Nf)
{
	float cell = sgi_colour_grid.w;
	float3 g = Pw / cell;
	int3 own = int3(floor(g));
	float3 local = (g - own) * cell;
	int3 c0 = int3(floor(g - 0.5));
	float3 f = g - 0.5 - c0;
	uint base = uint(sgi_bounce.w) - 1;
	float3 sum = 0;
	float W = 0;
	[loop] for (uint k = 0; k < 3; ++k)
	{
		float wa = Nf[k] * Nf[k];
		uint axis = k * 2 + (Nf[k] < 0 ? 1 : 0);
		sgi_piece best, flat;
		best.index = 0;
		best.dist = SGI_PIECE_MARGIN;
		best.links = 0;
		best.cell = own;
		flat = best;
		// The own cell, then the cells across the faces the surface is next to.
		[loop] for (int side = -1; side < 3; ++side)
		{
			float along = local[max(side, 0)];
			int step = side < 0 ? 0 : along < SGI_PIECE_MARGIN ? -1 : along > cell - SGI_PIECE_MARGIN ? 1 : 0;
			int3 o = int3(side == 0, side == 1, side == 2) * step;
			if (wa >= 0.01 && (side < 0 || (step != 0 && best.dist >= SGI_PIECE_MARGIN)))
				sgi_cell_pieces(own + o, axis, k, local - o * cell, best, flat);
		}
		if (best.dist >= SGI_PIECE_MARGIN)
			best = flat;
		float3 v = 0;
		float T = 0;
		[loop] for (uint n = 0; n < 8; ++n)
		{
			int3 o = int3(n & 1, (n >> 1) & 1, n >> 2);
			float3 t3 = o ? f : 1 - f;
			float t = t3.x * t3.y * t3.z;
			int3 off = c0 + o - best.cell;
			uint slot = uint(off.x + 1) + uint(off.y + 1) * 3 + uint(off.z + 1) * 9;
			uint piece = best.index;
			bool found = best.dist < SGI_PIECE_MARGIN && t > 0 && all(abs(off) <= 1);
			if (found && slot != 13)
			{
				slot -= slot > 13 ? 1 : 0;
				uint to = (best.links[slot / 9] >> ((slot % 9) * 3)) & 7;
				uint there, pieces;
				found = sgi_entry_pieces(c0 + o, axis, there, pieces) && to != SGI_PIECE_NONE && to < pieces;
				piece = there + to;
			}
			if (found)
			{
				v += t * s_sgi_nodes.Load(sgi_address(base + piece)).rgb;
				T += t;
			}
		}
		float w = wa * (1 - best.dist / SGI_PIECE_MARGIN);
		if (T > 0)
		{
			sum += w * v / T;
			W += w;
		}
	}
	return sum / max(W, 0.25);
}

// The bounced light at Pw facing N (a static surface's face normal; the HUD's normal at the eye): rgb its colour of
// luminance 1, the grid's bounced sky and sun bounce chromas around Pw (trilinear, the axes facing N weighted by N^2)
// mixed by their shares at the game time; a its sky visibility. (1, 1, 1, 0) where no cell is baked.
float4 sgi_colour_bounce(float3 Pw, float3 N, float3 to_sun)
{
	if (sgi_colour_grid.w <= 0)
		return float4(1, 1, 1, 0);
	float3 q = Pw / sgi_colour_grid.w - 0.5;
	int3 c0 = int3(floor(q));
	float3 f = q - c0;
	float3 sky_c = 0, sun_c = 0;
	float sky = 0, sun = 0, W = 0;
	[loop] for (uint k = 0; k < 3; ++k)
	{
		float wa = N[k] * N[k];
		uint axis = k * 2 + (N[k] < 0 ? 1 : 0);
		[loop] for (uint i = 0; i < 8; ++i)
		{
			int3 o = int3(i & 1, (i >> 1) & 1, i >> 2);
			float3 t = o ? f : 1 - f;
			float w = wa * t.x * t.y * t.z;
			uint2 e = 0;
			uint index = 0;
			bool found = wa >= 0.01 && w > 0;
			if (found)
				found = sgi_colour_entry(c0 + o, axis, e, index);
			if (found)
			{
				sky_c += w * sgi_unpack_colour(e.x);
				sun_c += w * sgi_unpack_colour(e.x >> 16);
				sky += w * f16tof32(e.y);
				sun += w * f16tof32(e.y >> 16);
				W += w;
			}
		}
	}
	if (W <= 0)
		return float4(1, 1, 1, 0);
	sky_c /= W;
	sun_c /= W;
	sky /= W;
	sun /= W;
	// The sun bounce's weight as sgi_visibility's, from the sky_up the CPU read back (0 before it did): the lookup pass
	// has no sky cubemaps.
	float s = sgi_sky.x > 0 ? sgi_encode.w / (sgi_sky.x + sgi_sky.y) * smoothstep(-0.05, 0.05, to_sun.y) * sun : 0;
	float3 t = lerp(sky_c, sun_c, s / max(sky + s, 1e-6));
	return float4(t / max(dot(t, float3(0.3, 0.59, 0.11)), 1e-3), sky + s);
}

// The bounced irradiance of dynamic lights on an outdoor surface with face normal Nf (sgi_piece_lights); 0 without the
// lights' bounce.
float3 sgi_outdoor_lights(float3 Pw, float3 Nf)
{
	float3 lights = 0;
	[branch] if (sgi_bounce.w > 0 && sgi_colour_grid.w > 0)
		lights = sgi_piece_lights(Pw, Nf);
	return lights;
}

// Colour of luminance 1 of the light on an outdoor surface of the given hemi: bounce's (sgi_colour_bounce) up to its sky
// visibility, the rest straight from the sky, white.
float3 sgi_colour_tint(float4 bounce, float hemi)
{
	float V = sgi_hemi_visibility(hemi);
	float share = bounce.a <= 0 ? 0 : V > bounce.a ? bounce.a / V : 1;
	return lerp(float3(1, 1, 1), bounce.rgb, share);
}

#define SGI_OBJECT_MARGIN 0.05 // metres around an object's box (blender_sgi.h)
#define SGI_OBJECT_TEXELS 16 // blender_sgi.h
#define SGI_TILE 64 // blender_sgi.h
#define SGI_TILE_ALL 255

// Per SGI_TILE x SGI_TILE pixel screen tile: byte 0 the number of entries whose box can hold its pixels, SGI_TILE_ALL
// when all are tested; bytes 1.. their indices (CSgi::UploadObjectTiles).
Texture2D<uint4> s_sgi_object_tiles;

struct sgi_object
{
	float sun_share; // of its hemi, bounced sun light
	float3 colour; // its light's chroma
	float3 bounce; // bounced light of dynamic lights at the normal
};

// The bounced light of dynamic lights on the sgi_dynamic pixel at Pw with face normal Nf: on a mesh lit per vertex
// (vertex) where it lies on lattice samples theirs, else its object's.
float3 sgi_dynamic_bounce(sgi_object obj, float3 Pw, float3 Nf, bool vertex)
{
	if (!vertex)
		return obj.bounce;
	uint panel;
	float4 found = sgi_lookup_bounce(Pw, Nf, panel);
	return found.w > 0 ? found.rgb / found.w : obj.bounce;
}

// Volume of entry i's box with the margin when it holds Pw (world), else -1.
float sgi_object_volume(uint i, float3 Pw)
{
	float3 d = Pw - s_sgi_objects.Load(int3(i * SGI_OBJECT_TEXELS, 0, 0)).xyz;
	float volume = 1;
	[unroll] for (int k = 0; k < 3; ++k)
	{
		float3 a = s_sgi_objects.Load(int3(i * SGI_OBJECT_TEXELS + 1 + k, 0, 0)).xyz;
		float len = max(length(a), 1e-4);
		if (abs(dot(d, a)) / len > len + SGI_OBJECT_MARGIN)
			return -1;
		volume *= len + SGI_OBJECT_MARGIN;
	}
	return volume;
}

// The values of the sgi_dynamic pixel at Pw (world) facing Nw, pos its pixel position: of the smallest box holding it
// among those of its screen tile, else of entry 0, as for the HUD; its faces' tints mixed as the hemi cube's faces,
// weighted by their hemi.
sgi_object sgi_dynamic_object(float3 Pw, float3 Nw, int2 pos, bool hud)
{
	sgi_object o;
	o.sun_share = 0;
	o.colour = 1;
	o.bounce = 0;
	uint count = uint(sgi_objects.x);
	if (count == 0)
		return o;
	uint best = 0;
	float best_volume = 1e30;
	if (!hud)
	{
		uint4 t = s_sgi_object_tiles.Load(int3(uint2(pos) / SGI_TILE, 0));
		uint n = t.x & 0xFF;
		bool all = n == SGI_TILE_ALL;
		uint end = all ? count - 1 : n;
		[loop] for (uint k = 0; k < end; ++k)
		{
			uint slot = k + 1;
			uint word = slot < 4 ? t.x : slot < 8 ? t.y : slot < 12 ? t.z : t.w;
			uint i = all ? k + 1 : (word >> ((slot & 3) * 8)) & 0xFF;
			float volume = sgi_object_volume(i, Pw);
			if (volume >= 0 && volume < best_volume)
			{
				best = i;
				best_volume = volume;
			}
		}
	}
	float W = 0;
	o.colour = 0;
	[unroll] for (int k = 0; k < 3; ++k)
	{
		float n = Nw[k];
		float4 f = s_sgi_objects.Load(int3(best * SGI_OBJECT_TEXELS + 4 + k + (n < 0 ? 3 : 0), 0, 0));
		float w = abs(n) * f.x;
		o.bounce += n * n * s_sgi_objects.Load(int3(best * SGI_OBJECT_TEXELS + 10 + k + (n < 0 ? 3 : 0), 0, 0)).rgb;
		W += w;
		o.sun_share += w * f.y;
		o.colour += w * sgi_chroma_rb(f.z, f.w);
	}
	if (W > 0)
	{
		o.sun_share /= W;
		o.colour /= W;
	}
	else
		o.colour = 1;
	return o;
}

#endif
