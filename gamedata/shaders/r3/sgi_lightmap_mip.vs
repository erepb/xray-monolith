#include "sgi_surface.h"

// A lower mip of a hemi lightmap copy (CSgi::DrawLightmap): one point per texel whose footprint holds a baked texel,
// the rounded mean of the four texels under it in the mip above.
ByteAddressBuffer s_sgi_texels : register(t0); // y * width + x in the mip written, 4 bytes each
Texture2D<float4> s_sgi_above : register(t3); // the mip above, alone

struct v2p
{
	float4 hpos : SV_Position;
	nointerpolation float value : TEXCOORD0;
};

v2p main(uint id : SV_VertexID)
{
	uint texel = s_sgi_texels.Load((sgi_s_range.x + id) * 4);
	uint2 t = uint2(texel % sgi_s_target.x, texel / sgi_s_target.x);
	uint2 last = sgi_s_target.zw - 1;
	uint2 a = min(t * 2, last), b = min(t * 2 + 1, last);
	uint sum = sgi_s_round(s_sgi_above.Load(int3(a.x, a.y, 0)).a * 255.0) +
		sgi_s_round(s_sgi_above.Load(int3(b.x, a.y, 0)).a * 255.0) +
		sgi_s_round(s_sgi_above.Load(int3(a.x, b.y, 0)).a * 255.0) +
		sgi_s_round(s_sgi_above.Load(int3(b.x, b.y, 0)).a * 255.0);

	float2 xy = float2(t) + 0.5;
	v2p o;
	o.hpos = float4(xy.x / float(sgi_s_target.x) * 2.0 - 1.0, 1.0 - xy.y / float(sgi_s_target.y) * 2.0, 0.0, 1.0);
	o.value = float((sum + 2u) / 4u) / 255.0;
	return o;
}
