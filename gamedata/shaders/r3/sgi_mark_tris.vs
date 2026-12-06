#include "common.h"

// A collapsed chart mesh (CSgi::CollapsedDraws), world space; the surface passes keep its vertex hemi in the colour's
// alpha, its low byte in red, and the sun bounce's share of its sky visibility in blue (sgi_surface.cs). L: its baked
// colour's bytes (sgi_sample::colour) / 255.
#ifndef SSFX_MV_LOADED
uniform float4 ssfx_jitter; // Screen Space Shaders' TAA offset (screenspace_mvectors.h), 0 without it
#endif

struct v2p
{
	float4 hpos : SV_Position;
	float hemi : TEXCOORD0;
	float4 colour : TEXCOORD1;
	float sun : TEXCOORD2;
};

v2p main(float4 P : POSITION, float4 C : COLOR0, float4 L : TEXCOORD0)
{
	v2p o;
	o.hpos = mul(m_WVP, P);
	o.hpos.xy += ssfx_jitter.xy * o.hpos.w; // as the G-buffer pass's vertices
	o.hemi = C.a + C.r / 256;
	o.colour = L;
	o.sun = C.b;
	return o;
}
