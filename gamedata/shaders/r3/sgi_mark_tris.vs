#include "common.h"

// A collapsed chart mesh (CSgi::CollapsedDraws), world space; the surface passes keep its vertex hemi in the colour's
// alpha, its low byte in red (sgi_surface.cs).
#ifndef SSFX_MV_LOADED
uniform float4 ssfx_jitter; // Screen Space Shaders' TAA offset (screenspace_mvectors.h), 0 without it
#endif

struct v2p
{
	float4 hpos : SV_Position;
	float hemi : TEXCOORD0;
};

v2p main(float4 P : POSITION, float4 C : COLOR0)
{
	v2p o;
	o.hpos = mul(m_WVP, P);
	o.hpos.xy += ssfx_jitter.xy * o.hpos.w; // as the G-buffer pass's vertices
	o.hemi = C.a + C.r / 256;
	return o;
}
