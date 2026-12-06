#include "sgi_surface.h"

// Top mip of a hemi lightmap copy (CSgi::DrawLightmap): one point per baked or gutter texel at its centre.
// Baked record: x texel (y * width + x) | vanilla alpha << 24; y info (bits 0-15 sky as a half, 16-23 the baked share
// * 255, 24-31 the sun exponent). Gutter record (SGI_S_GUTTER): x as a baked one's; y the baked record whose value it
// takes.
ByteAddressBuffer s_sgi_records : register(t0); // 8 bytes each

struct v2p
{
	float4 hpos : SV_Position;
	nointerpolation float value : TEXCOORD0;
};

v2p main(uint id : SV_VertexID)
{
	uint2 r = s_sgi_records.Load2((sgi_s_range.x + id) * 8);
	uint texel = r.x & 0xFFFFFFu;
	uint b = r.x >> 24;
	if (!(sgi_s_range.w & SGI_S_VANILLA))
	{
		uint plane = sgi_s_range.z + id;
		if (sgi_s_range.w & SGI_S_GUTTER)
		{
			plane = sgi_s_range.z + r.y;
			r = s_sgi_records.Load2(r.y * 8);
		}
		float vanilla = float(r.x >> 24);
		float V = sgi_s_visibility(f16tof32(r.y & 0xFFFFu), r.y, plane);
		float share = float((r.y >> 16) & 0xFFu) / 255.0;
		b = sgi_s_round(vanilla + share * (sgi_s_hemi(V) - vanilla));
	}

	float2 xy = float2(texel % sgi_s_target.x, texel / sgi_s_target.x) + 0.5;
	v2p o;
	o.hpos = float4(xy.x / float(sgi_s_target.x) * 2.0 - 1.0, 1.0 - xy.y / float(sgi_s_target.y) * 2.0, 0.0, 1.0);
	o.value = float(b) / 255.0;
	return o;
}
