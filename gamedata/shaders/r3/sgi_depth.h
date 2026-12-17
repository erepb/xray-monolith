#ifndef SGI_DEPTH_H
#define SGI_DEPTH_H

// Surface positions and face normals from the hardware depth buffer. Needs common.h (pos_decompression_params).

Texture2D<float> s_sgi_depth; // the G-buffer pass's depth buffer, D24 read as R24_UNORM_X8

uniform float4 sgi_params; // projection _33, _43; unused; the pass's parameter (the debug mode in sgi_debug.ps, r__sgi_ambient in combine_1)

float sgi_load_depth(int2 p)
{
	return s_sgi_depth.Load(int3(p, 0));
}

float sgi_view_z(float d)
{
	return sgi_params.y / (d - sgi_params.x);
}

// px: pixel centre in pixels.
float3 sgi_view_pos(float2 px, float d)
{
	float z = sgi_view_z(d);
	return float3(z * (px * pos_decompression_params.zw - pos_decompression_params.xy), z);
}

// View-space metres per unit of hardware depth at view depth z.
float sgi_dz_dd(float z)
{
	return z * z / abs(sgi_params.y);
}

struct sgi_surface
{
	float3 Pv; // view space
	float3 Nv; // face normal, view space, towards the camera
	float residual; // metres: how far the samples used for Nv are from one plane
	float residual_steps; // the same in steps of the 24-bit depth buffer
};

// One screen axis: of the two pixel pairs on either side, the pair that continues the centre on a straight line in
// hardware depth (a plane is linear in screen space there) gives the tangent. err: that pair's deviation in depth units.
void sgi_axis(int2 p, int2 a, int2 size, float d0, float3 P0, out float3 T, out float err)
{
	float e[2];
	float3 Pn[2];
	[unroll] for (int i = 0; i < 2; ++i)
	{
		int2 s = i == 0 ? -a : a;
		int2 q1 = p + s;
		int2 q2 = p + 2 * s;
		bool inside = all(q2 >= 0) && all(q2 < size);
		float d1 = sgi_load_depth(clamp(q1, 0, size - 1));
		float d2 = sgi_load_depth(clamp(q2, 0, size - 1));
		e[i] = inside ? abs(2 * d1 - d2 - d0) : 1e9;
		Pn[i] = inside ? sgi_view_pos(float2(q1) + 0.5, d1) : P0;
	}
	bool positive = e[1] < e[0];
	T = positive ? Pn[1] - P0 : P0 - Pn[0];
	err = positive ? e[1] : e[0];
}

sgi_surface sgi_reconstruct(int2 p, float d0)
{
	int2 size;
	s_sgi_depth.GetDimensions(size.x, size.y);
	sgi_surface s;
	s.Pv = sgi_view_pos(float2(p) + 0.5, d0);
	float3 Tx, Ty;
	float ex, ey;
	sgi_axis(p, int2(1, 0), size, d0, s.Pv, Tx, ex);
	sgi_axis(p, int2(0, 1), size, d0, s.Pv, Ty, ey);
	float3 n = normalize(cross(Tx, Ty));
	s.Nv = dot(n, s.Pv) > 0 ? -n : n;
	s.residual = max(ex, ey) * sgi_dz_dd(s.Pv.z);
	s.residual_steps = max(ex, ey) * 16777215.0;
	return s;
}

// The face normal at pixel p, view space, towards the camera.
float3 sgi_face_normal(int2 p)
{
	return sgi_reconstruct(p, sgi_load_depth(p)).Nv;
}

#endif
