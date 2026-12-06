#ifndef SGI_SURFACE_H
#define SGI_SURFACE_H

#include "sgi_shoulder.h"

// Baked vertex and lightmap texel light rewritten into the level's vertex hemi and hemi lightmap copies (CSgi surface
// passes). Bound by the CPU directly, not through the engine's resource tables.
// Buffers are raw (ByteAddressBuffer): the engine's constant parser rejects a StructuredBuffer's $Element.

cbuffer sgi_surface : register(b0)
{
	float4 sgi_s_time; // x, y: weights of the two stored hours (planes 0 and 1); z: sun bounce weight; w: sun stops
	float4 sgi_s_encode; // x: hemi scale; y: anchor; z: 1 / gamma; w: r__sgi_hemi_knee
	int4 sgi_s_range_i; // x: first entry in t0; y: entries; z: plane index of t0's first entry; w: SGI_S_* flags
	int4 sgi_s_target_i; // x, y: size of the mip written; z, w: size of the mip above it (mip passes)
};
// The engine's constant tables take no uint members.
#define sgi_s_range uint4(sgi_s_range_i)
#define sgi_s_target uint4(sgi_s_target_i)

#define SGI_S_INDOOR 1 // vertex pass: indoor vertices take the baked hemi, else vanilla's
#define SGI_S_OUTDOOR 2 // vertex pass: outdoor vertices do
#define SGI_S_GUTTER 4 // lightmap pass: the entries are gutter records; z is the plane index of t0's record 0
#define SGI_S_VANILLA 8 // with SGI_S_GUTTER: gutter texels take their vanilla value

// The sun bytes of the two hours around the game time, one per surface record (vertex records first, then texels).
ByteAddressBuffer s_sgi_plane0 : register(t1);
ByteAddressBuffer s_sgi_plane1 : register(t2);

uint sgi_s_byte(ByteAddressBuffer plane, uint i)
{
	return (plane.Load(i & ~3u) >> ((i & 3u) * 8u)) & 0xFFu;
}

// One stored hour's byte as sgi::UnpackSun decodes it, without the record's exponent.
float sgi_s_sun_value(uint b)
{
	return b ? exp2((float(b - 1u) / 254.0 - 1.0) * sgi_s_time.w) : 0.0;
}

// Sky visibility of a record now: its sky plus the weighted sun bounce of the two hours (exponent in info bits 24-31).
float sgi_s_visibility(float sky, uint info, uint plane_index)
{
	float bounce = sgi_s_time.x * sgi_s_sun_value(sgi_s_byte(s_sgi_plane0, plane_index)) +
		sgi_s_time.y * sgi_s_sun_value(sgi_s_byte(s_sgi_plane1, plane_index));
	bounce *= exp2(float(int(info >> 24) - 128));
	return sky + sgi_s_time.z * bounce;
}

// CSgi::Hemi(V) * 255: the baked hemi as a byte value before rounding.
float sgi_s_hemi(float V)
{
	float anchor = sgi_s_encode.y;
	float e = V >= anchor ? V : anchor * pow(max(V / anchor, 1e-8), sgi_s_encode.z);
	return sgi_shoulder(sgi_s_encode.x * e, sgi_s_encode.w) * 255.0;
}

uint sgi_s_round(float b)
{
	return uint(clamp(floor(b + 0.5), 0.0, 255.0));
}

#endif
