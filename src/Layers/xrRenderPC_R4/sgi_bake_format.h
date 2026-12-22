#pragma once

#include "sgi_format.h"

// What a bake writes: the sgi files and the packing of their records (sgi_format.h reads them).
namespace sgi
{
	// Kind's members and provenance of d as its file; FILE_PATCH the scene's.
	void Save(const Data& d, u32 kind, IWriter& w);
	// "name=value name=value ..."
	xr_string ParamsText(const BakeParams& params);
	u64 CollapsedVertexCount(const Data& d);
	// s's light and sun as they read back from level.sgi.
	void RoundSample(Sample& s);
	u32 PackColour(const Encoding& e, const Fvector& sky, const Fvector& sun);
	// The display chroma of linear RGB light, and back to the linear light's chroma.
	Fvector DisplayChroma(const Fvector& rgb);
	Fvector LinearChroma(const Fvector& display);
	// Linear RGB albedo as bytes of each channel ^ (1 / COLOUR_GAMMA), r | g << 8 | b << 16; never 0.
	u32 PackAlbedo(const Fvector& linear);
	// A canopy entry of t: a, b, c, e.
	u32 PackCanopy(const float t[4]);
	u16 PackShadeSky(float factor); // * 32768, up to 65535 / 32768
	// Adds a link to the end of links; from is the node of the panel's link before it, 0 at its first.
	inline void AddTransferLink(xr_vector<u8>& links, u32 from, u32 node, u8 weight)
	{
		links.push_back(weight);
		u32 step = node - from;
		for (; step >= 0x80; step >>= 7)
			links.push_back(u8(step) | 0x80);
		links.push_back(u8(step));
	}

	static const float COLOUR_CELL = 2.f; // metres: the colour grid's cell as bakes write it
	// Bake parameter names, as their console variables.
	static const char* const PARAM_RAYS = "r__sgi_bake_rays";
	static const char* const PARAM_BOUNCES = "r__sgi_bake_bounces";
	static const char* const PARAM_FILTER = "r__sgi_bake_filter";
	static const char* const PARAM_LEAF_PASS = "r__sgi_bake_leaf_pass";
	static const char* const PARAM_PORTAL_GRID = "r__sgi_bake_portal_grid";
	static const char* const PARAM_PORTAL_RAYS = "r__sgi_bake_portal_rays";
	static const char* const PARAM_OPENING_RAYS = "r__sgi_opening_rays";
	static const char* const PARAM_SHADE_CONTRAST = "r__sgi_bake_shade_contrast";
	static const char* const PARAM_SCENE_TREES = "r__sgi_bake_scene_trees"; // recorded only when set
	static const char* const PARAM_SEED = "r__sgi_bake_seed"; // recorded only when set
	static const char* const PARAM_REACH = "r__sgi_bake_reach"; // recorded only when set
	static const char* const PARAM_HEMI_SCALE = "r__sgi_hemi_scale";
	static const char* const PARAM_ANCHOR = "r__sgi_anchor";
	static const char* const PARAM_GAMMA = "r__sgi_gamma";
	static const char* const PARAM_HEMI_KNEE = "r__sgi_hemi_knee";
	static const char* const PARAM_AMBIENT_OPEN = "r__sgi_ambient_open";
	static const char* const PARAM_AMBIENT = "r__sgi_ambient"; // as the runtime applies it: 0 while r__sgi_bounce is 0
	// Recorded only when set, with the ambient ZoneStops reads: r__sgi_hemi_scale, anchor, gamma, hemi_knee,
	// ambient_open, ambient.
	static const char* const PARAM_ZONE_STOPS = "r__sgi_bake_zone_stops";
	static const char* const PARAM_TRANSFER_RAYS = "r__sgi_bake_transfer_rays";
	static const char* const PARAM_TRANSFER_LINKS = "r__sgi_bake_transfer_links";
	static const char* const PARAM_TRANSFER_BOUNCES = "r__sgi_bake_transfer_bounces";

	// How far the sun hours of texels and vertices as Save stores them (shared day curves) are from the hours in
	// memory: quantiles p50, p90, p99 in steps of the written hemi byte 255 * hemi_scale * Encode(sky + weight *
	// sun(h), anchor, gamma) over the hours 07..19.
	struct PackError
	{
		u64 texels = 0;
		u64 vertices = 0; // of vertex ranges and collapsed chart meshes
		float texel_steps[3] = {};
		float vertex_steps[3] = {};
	};
	PackError SunPackError(const Data& d, float hemi_scale, float anchor, float gamma, float weight);
}
