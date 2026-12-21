#pragma once

#include "sgi.h"

// Ray sets a light that changes has its bounce summed over.
const u32 SGI_BOUNCE_FRAMES = 8;
// The nodes' light is summed in whole numbers, so that a light's share is taken out of it as exactly as it was put in:
// a share is gain * colour >> SGI_BOUNCE_SHARE_SHIFT, rounded, in SGI_BOUNCE_LIGHTs.
const float SGI_BOUNCE_GAIN = 1.f / 268435456.f, SGI_BOUNCE_GAIN_MOST = 15.f;
const float SGI_BOUNCE_COLOUR = 1.f / 1048576.f, SGI_BOUNCE_COLOUR_MOST = 4095.f;
const float SGI_BOUNCE_LIGHT = 1.f / 4194304.f;
const u32 SGI_BOUNCE_SHARE_SHIFT = 26;

// CSgi's state of the bounced light of dynamic lights (sgi_bounce.cpp).
struct CSgi::Bounce
{
	ref_texture tex_panel_of, tex_panels, tex_nodes, tex_entry_pieces, tex_pieces;
	ID3DTexture2D* nodes_surf = nullptr;
	xr_vector<u8> row_changed; // per row of the node texture: to upload
	u32 node_rows = 0;
	float albedo_of[256]; // sgi::UnpackAlbedo's value of a byte
	float albedo_unknown; // of a panel without one
	// A panel's albedo, linear.
	Fvector Albedo(const sgi::Transfer& transfer, u32 panel) const
	{
		const u32 packed = transfer.PanelAlbedo(panel);
		Fvector albedo;
		if (packed)
			albedo.set(albedo_of[packed & 0xFF], albedo_of[(packed >> 8) & 0xFF], albedo_of[(packed >> 16) & 0xFF]);
		else
			albedo.set(albedo_unknown, albedo_unknown, albedo_unknown);
		return albedo;
	}
	xr_vector<u32> brick_first; // per brick: its first sample among all in brick order

	// Where a light's ray ended.
	struct Hit
	{
		u32 panel;
		float t2; // squared distance from the light
		float shape; // the surface's facing of the light, times a spot light's falloff to its edge
		float spread; // the area the ray lights as a share of the panel's
	};
	struct Gain
	{
		u32 rgb[3]; // in SGI_BOUNCE_GAINs
	};
	struct Light
	{
		const light* source;
		u32 frame; // last found
		Fvector position, direction; // as its latest ray set was traced; a point light's direction is up
		float cone;
		float reach; // how far its rays go
		bool spot;
		u32 rays; // its directions
		u32 rings, spokes; // a point light's
		u32 sets; // ray sets that cover them once
		// The first sets, gone round while it changes; at rest the others follow once, in order.
		u32 cycle;
		u32 turn; // sets traced of the round
		u32 still; // sets traced since it last changed, up to sets: no more are traced then
		// The sets its bounce is the mean of: the round's latest, and from a whole round at rest on the first ones.
		u32 valid;
		u32 traced; // the frame of its last set
		bool dirty; // its bounce is to be summed again
		float summed_range; // its range when it last was
		bool summed; // this frame
		Fvector colour; // under the gamma power
		u32 held[3]; // the colour the nodes hold its bounce at, in SGI_BOUNCE_COLOURs
		u32 stat_summed, stat_recoloured; // since the last CSgi::LogBounce, or since it was found
		xr_vector<xr_vector<Hit>> hits; // per ray set
		// The set traced next.
		u32 Next() const { return still < cycle ? turn % cycle : still; }
		// The j-th of the valid sets.
		const xr_vector<Hit>& Valid(u32 j) const { return hits[still < cycle ? (turn + cycle - 1 - j) % cycle : j]; }
		xr_vector<u32> nodes; // its bounce per unit colour: the nodes it reaches
		xr_vector<Gain> gains; // and what they get
		xr_vector<std::pair<u32, Fvector>> lit; // the panels it lights: their radiosity per unit colour
	};
	xr_vector<Light> lights;
	xr_vector<ISpatialShared> found;
	xr_vector<std::pair<u32, float>> merged; // a light's hits by panel
	xr_vector<Fvector> gains; // of the light being summed, per node of its nodes
	struct Node
	{
		u32 light[3]; // in SGI_BOUNCE_LIGHTs
		Fvector shown; // what the shaders read
	};
	xr_vector<Node> nodes;
	xr_vector<u32> slot; // per node, while a light is summed: its place in the light's nodes + 1
	// The nodes whose shown light is not yet their light: a bit a node, their number, and this frame's by rising node.
	xr_vector<u64> moving_bits;
	u32 moving_count = 0;
	xr_vector<u32> moving;
	bool Moving(u32 node) const { return (moving_bits[node >> 6] >> (node & 63)) & 1; }
	u32 lit_nodes = 0; // nodes whose shown light is not zero
	xr_vector<Fvector> direct; // per panel: its radiosity from the lights' direct light now
	xr_vector<u32> direct_set; // the panels where direct is not zero
	xr_vector<u16> texels;
	bool outdoor = false; // the transfer's outdoor panels are the loaded colour grid's entries
	// The r__sgi_lights_ settings the lights' bounce was summed with.
	struct Settings
	{
		float gamma = 0.f;
		Fvector curve = {0.f, 0.f, 0.f};
		float reference[2] = {-1.f, -1.f}; // of the lights at a fixed place, of the carried ones
		// A light's falloff at the squared distance r2, as the light shaders draw it.
		float Falloff(float r2, float inv_range2) const
		{
			const float u2 = r2 * inv_range2;
			const float window = 1.f - powf(u2, curve.x * .5f);
			return window > 0.f ? powf(window, curve.y) / (1.f + curve.z * u2) : 0.f;
		}
		// The share of what a light at the squared distance r2 lights a surface by that goes into the bounce.
		float Cut(float r2, bool carried) const
		{
			const float reference2 = _sqr(reference[carried]);
			return reference2 > 0.f ? reference2 / (reference2 + r2) : 1.f;
		}
	} with;
	u32 tested = 0; // this frame
	// Since the last CSgi::LogBounce: frames UpdateBounce ran, its time, the longest frame's, the rays traced.
	u32 stat_frames = 0;
	u64 stat_ticks = 0, stat_worst = 0, stat_rays = 0;
	// Its parts, in ticks: finding the lights, their rays, their sums, the nodes' light, following it, the upload.
	enum
	{
		STAT_FIND,
		STAT_RAYS,
		STAT_SUMS,
		STAT_NODES,
		STAT_FOLLOW,
		STAT_UPLOAD,
		STAT_PARTS,
	};
	u64 stat_part[STAT_PARTS] = {};
	// Lights summed again, lights whose colour alone changed, shares put into or taken out of nodes, nodes followed,
	// texture rows uploaded.
	u64 stat_summed = 0, stat_recoloured = 0, stat_shares = 0, stat_followed = 0, stat_rows = 0;
	u64 stat_found = 0, stat_lost = 0; // lights
	// Per node, once LogBounce asked: the lowest and highest luminance shown since its last call.
	xr_vector<float> stat_low, stat_high;
};
