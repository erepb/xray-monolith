#include "sgi_surface.h"

// Vertex-lit visuals (CSgi::UpdateSurfaces): one thread per vertex record of one vertex buffer.
// Record: x byte address of the word holding the hemi (its high byte) in the vertex buffer; y sky visibility (float);
// z info (outdoor: bits 0-7 the baked share * 255; 24-31 the sun exponent); w vanilla hemi | 0x100 for outdoor
// | 0x200 for a 16-bit hemi: the word's high byte and the hemi's low byte in the byte below it (sgi_mark_tris.vs)
// | 0x400 with 0x200: the sun bounce's share of the baked sky visibility * 255 in the word's low byte.
ByteAddressBuffer s_sgi_records : register(t0); // 16 bytes each
RWByteAddressBuffer s_sgi_vertices : register(u0);

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID)
{
	if (id.x >= sgi_s_range.y)
		return;
	uint i = sgi_s_range.x + id.x;
	uint4 r = s_sgi_records.Load4(i * 16);
	uint vanilla = r.w & 0xFFu;
	bool outdoor = (r.w & 0x100u) != 0;
	float b = float(vanilla);
	float sun = 0;
	if (outdoor && (sgi_s_range.w & SGI_S_OUTDOOR))
	{
		float share = float(r.z & 0xFFu) / 255.0;
		if (share > 0)
		{
			float sky = asfloat(r.y);
			float V = sgi_s_visibility(sky, r.z, sgi_s_range.z + id.x);
			b = float(vanilla) + share * (sgi_s_hemi(V) - float(vanilla));
			sun = V > 0 ? saturate(1 - sky / V) : 0;
		}
	}
	else if (!outdoor && (sgi_s_range.w & SGI_S_INDOOR))
		b = sgi_s_hemi(sgi_s_visibility(asfloat(r.y), r.z, sgi_s_range.z + id.x));
	uint word = s_sgi_vertices.Load(r.x);
	if (r.w & 0x200u)
	{
		uint low = (r.w & 0x400u) ? (word & 0x0000FF00u) | sgi_s_round(sun * 255.0) : word & 0x0000FFFFu;
		s_sgi_vertices.Store(r.x, low | (uint(clamp(floor(b * 256.0 + 0.5), 0.0, 65280.0)) << 16));
	}
	else
		s_sgi_vertices.Store(r.x, (word & 0x00FFFFFFu) | (sgi_s_round(b) << 24));
}
