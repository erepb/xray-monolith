// LightTrack.h: interface for the CLightTrack class.
//
//////////////////////////////////////////////////////////////////////

#if !defined(AFX_LIGHTTRACK_H__89914D61_AC0B_4C7C_BA8C_D7D810738CE7__INCLUDED_)
#define AFX_LIGHTTRACK_H__89914D61_AC0B_4C7C_BA8C_D7D810738CE7__INCLUDED_
#pragma once

const float lt_inc = 4.f;
const float lt_dec = 2.f;
const int lt_hemisamples = 26;

#if RENDER == R_R4
// Surface GI for dynamic objects: the fixed directions of the rays into the baked samples, the centres of their cells.
const int lt_sgi_dirs = 128;
const int lt_sgi_openings = 64; // parts of the probe sector's portals sampled at most (CSgi::Openings)
const int lt_sgi_sun_hours = 24; // sgi::SUN_HOURS

// What one of those rays found (CSgi::TraceDynamic).
struct SgiRay
{
	// MATCHED and POINTS rays carry baked light.
	enum : u8
	{
		ESCAPE, // left within 50 m
		BACK, // hit a back face
		MATCHED, // hit a surface with baked samples
		OUTDOOR, // hit a surface without baked light in the outdoor sector or in none, outside the baked boxes
		UNKNOWN, // hit a surface without baked light indoors or in a baked box
		POINTS, // hit a surface with baked texels or vertices
	};

	u8 kind;
	float dist; // hit distance
	u32 tri; // hits: the cform triangle
	u16 sector; // hits: the cform triangle's sector
	u16 opening; // rays along the lt_sgi_dirs: the probe sector's portal they leave it through (CSgi::OpeningPortal)
	Fvector n; // MATCHED, POINTS: the baked surface's normal; OUTDOOR, UNKNOWN: the cform triangle's
	float lit; // MATCHED, POINTS: 1 when the sun reached the hit at the trace, else 0
	bool clear; // ESCAPE without passing a see-through triangle: vanilla's any-hit ray would have escaped too
	float sky_pass; // ESCAPE: the share of the sky passing tree crowns that way (CSgi::SkyPass)
	Fvector albedo; // MATCHED, POINTS, OUTDOOR: the hit surface's linear albedo (CSgi::AlbedoAt)
	// MATCHED, POINTS: the light the baked surface at the hit receives, interpolated over the lattice corners or points.
	float sky[4]; // L1 incident radiance under a white sky of radiance 1
	float sun[lt_sgi_sun_hours]; // bounced sun irradiance at n per unit sun irradiance, per stored game hour
	Fvector sky_colour; // chroma (colour / its luminance) of the sky light the samples receive
	Fvector sun_colour; // the same of their bounced sun
	u32 panel; // MATCHED: the light transfer's panel at the hit (CSgi::PanelAt), u32(-1) for none
};

// What the rays traced into a direction's cell bring, as the mean over its samples (CSgi::SampleCell), apart from the
// sun's direction and hour at the gather (CSgi::CellLight). rho: a hit's luminance of its albedo.
struct SgiCell
{
	u32 n; // samples in the mean, 0: none
	Fvector origin; // the probe where its first sample was traced
	// From lit to m2 all floats, each the mean of its samples' (Fold).
	float lit; // share on baked light (MATCHED, POINTS)
	float unknown; // share on surfaces without light indoors, which bring what lit hits bring on average
	float lit_sky; // rho x the sky visibility of a lit hit at its normal
	Fvector lit_sky_rgb; // albedo x the sky chroma of its samples x that visibility
	float other; // escapes' sky, unbaked outdoor surfaces' guess
	Fvector other_rgb;
	float sun[lt_sgi_sun_hours]; // rho x the bounced sun irradiance per unit sun irradiance per stored hour
	Fvector sun_rgb; // albedo x the bounced sun's chroma x the sum of sun over the hours
	float sun_lum; // rho x that sum: sun_rgb / sun_lum is the bounce's RGB per unit
	Fvector direct_n; // rho x lit x a lit hit's normal: the sun falling on it is max(direct_n . to sun, 0)
	Fvector direct_rgb; // albedo x lit
	float direct_lum; // rho x lit
	float m1, m2; // the value (light per unit weight without the sun falling on hits) at its trace's sun, its square

	// Folds the one-sample cell s into the mean, a moving mean of cap samples once full.
	void Fold(const SgiCell& s, u32 cap)
	{
		n = n < cap ? n + 1 : cap;
		const float k = 1.f / float(n);
		const float* b = &s.lit;
		for (float* a = &lit; a <= &m2; ++a, ++b)
			*a += (*b - *a) * k;
	}
};

// An object's rays summed per hemi cube face (CSgi::GatherRay); CSgi::GatherCube turns the sums into the cube.
struct SgiGather
{
	float rays; // rays summed
	float lit; // of those, the ones on baked light (MATCHED, POINTS)
	float lit_V, lit_S; // what those bring (the gathered terms below), for the indoor hits without light
	Fvector lit_C;
	struct Face
	{
		// Near received: weights of the hits on baked light facing this way near the object in the probe's sectors,
		// and those times the light they receive at the face's normal (all, bounced sun, RGB).
		float rw, rV, rS;
		Fvector rC;
		// max(dir . face, 0) of every ray (gw), that times what the rays bring (gV, gS, gC), and of the indoor hits
		// without light (gu), which bring what lit hits bring on average.
		float gw, gV, gS, gu;
		Fvector gC;
	} faces[6];

	void Clear() { ZeroMemory(this, sizeof(*this)); }
};

// Per hemi cube face (CROS_impl::CubeFaces order): the share of its light that is bounced sun, and its chroma.
struct SgiTint
{
	float share[6];
	Fvector colour[6];

	void Set(float s, const Fvector& c)
	{
		for (u32 f = 0; f < 6; ++f)
		{
			share[f] = s;
			colour[f] = c;
		}
	}
};

// A direction's cell where its ray alone sways a hemi cube face (CSgi::DynamicCube) is refined (CSgi::RefineCell):
// shared out over the rays whose surfaces or sky cover it, with more traced into it until it is settled.
const int lt_sgi_refined = 8; // cells refined per object at most
const int lt_sgi_refine_rays = 32; // rays a cell's refinement traces at most
const int lt_sgi_neighbours = 6; // nearest directions of a direction (CSgi::DynamicNeighbour)
const int lt_sgi_refine_refs = 1 + lt_sgi_neighbours + lt_sgi_refine_rays;

// A cell due for refining: per hemi cube face, the weight its ray's light enters the face's sum with, and the face's
// sum without that light (-1 for a face a local face takes).
struct SgiDue
{
	u16 cell;
	float sway; // the most its ray's light beyond its neighbours' mean is of a face's sum
	float a[6];
	float base[6];
};

// A refined cell: share[k] of it takes the light of ray k (CSgi::RefinedRay): 0 the cell's own, 1 to
// lt_sgi_neighbours its neighbours' in CSgi::DynamicNeighbour order, then rays[k - 1 - lt_sgi_neighbours].
struct SgiRefined
{
	u16 cell;
	SgiDue due; // the one it was refined for, renewed by each gather that finds the cell due
	bool stale; // its direction's or a neighbour's ray was traced again since: refined anew, taken until then
	bool open; // not settled with rays left: more are traced into it
	Fvector origin; // the probe its rays were traced from
	u32 traced; // rays[0, traced) traced
	float value; // the cell's light per unit weight, by the shares
	// Shares of the cell: on known triangles, behind them seen from every light point (taken as dark), left near a
	// traced ray or in a gap between known triangles (confirmed), and unknown; error: the most the unknown may
	// overstate a face by, as a share of it.
	float covered, dark, confirmed, unknown, error;
	float share[lt_sgi_refine_refs];
	Fvector dir[lt_sgi_refine_rays];
	SgiRay rays[lt_sgi_refine_rays];
};
#endif

class CROS_impl : public IRender_ObjectSpecific
{
    friend class script_attachment;
public:
	enum CubeFaces
	{
		CUBE_FACE_POS_X,
		CUBE_FACE_POS_Y,
		CUBE_FACE_POS_Z,
		CUBE_FACE_NEG_X,
		CUBE_FACE_NEG_Y,
		CUBE_FACE_NEG_Z,
		NUM_FACES
	};

	struct Item
	{
		u32 frame_touched; // to track creation & removal
		light* source; // 
		collide::ray_cache cache; //
		float test; // note range: (-1[no]..1[yes])
		float energy; //
	};

	struct Light
	{
		light* source;
		float energy;
		Fcolor color;
	};

public:
	// general
	u32 MODE;
	u32 dwFrame;
	u32 dwFrameSmooth;

	// 
	xr_vector<Item> track; // everything what touches
	xr_vector<Light> lights; // 

	bool result [lt_hemisamples];
	collide::ray_cache cache [lt_hemisamples];
	collide::ray_cache cache_sun;
	s32 result_count;
	u32 result_iterator;
	u32 result_frame;
	s32 result_sun;
public:
	u32 shadow_gen_frame;
	u32 shadow_recv_frame;
	int shadow_recv_slot;
private:
	float hemi_cube [NUM_FACES];
	float hemi_cube_smooth[NUM_FACES];

	float hemi_value;
	float hemi_smooth;
	float sun_value;
	float sun_smooth;

	Fvector approximate;

	xr_vector<ISpatialShared> lstSpatial;

#if RENDER!=R_R1
	Fvector last_position;
	s32 ticks_to_update;
	s32 sky_rays_uptodate;
#endif	// RENDER!=R_R1

#if RENDER == R_R4
	// Surface GI (calc_sgi, each frame the object is drawn): per cell of the lt_sgi_dirs directions the latest ray into
	// it and the mean of its samples, traced as many a frame as the probe's movement and the time call for, in turn,
	// at rest by sgi_order; the cube is of all of them.
	xr_vector<SgiRay> sgi_rays; // lt_sgi_dirs, once the object was in baked light
	xr_vector<SgiCell> sgi_cells; // lt_sgi_dirs
	xr_vector<u8> sgi_order; // cells by the last gather's priority (CSgi::DynamicCube), highest first
	u32 sgi_order_next; // the one of sgi_order traced next
	u32 sgi_jitter; // samples jittered so far: their seed
	float sgi_radius; // the probe's object radius (bounding sphere), 0 at the eye
	xr_vector<SgiRay> sgi_local; // NUM_FACES: CSgi::LocalFaces when direction 0 was last traced
	// lt_sgi_openings: the latest ray to each part of sgi_sector's portals (CSgi::Openings), traced in turn after the
	// directions, then whether the sun patch of each part (CSgi::Patches) is seen; bit j of sgi_open_traced and
	// sgi_patch_traced: part j's ray and its patch's traced since sgi_sector was taken, of sgi_patch_seen: that patch
	// seen then.
	xr_vector<SgiRay> sgi_open;
	// lt_sgi_dirs + 2 lt_sgi_openings: where each ray of the cycle (directions, parts, patches) was traced from.
	xr_vector<Fvector> sgi_origin;
	u64 sgi_open_traced;
	u64 sgi_patch_traced;
	u64 sgi_patch_seen;
	u32 sgi_open_count; // CSgi::Openings of sgi_sector
	u32 sgi_open_version; // CSgi::OpeningsVersion when sgi_open_count was taken
	u32 sgi_open_rush; // parts and patches left to trace SGI_BURST a frame first, after sgi_sector changed
	u32 sgi_open_next; // the one of 2 sgi_open_count those trace next
	u32 sgi_next; // the ray traced next: a direction, then lt_sgi_dirs + a part, then + sgi_open_count + a patch
	u32 sgi_traced; // directions traced since the object entered baked light, up to lt_sgi_dirs
	u32 sgi_rush; // rays left to trace SGI_BURST a frame: the first lt_sgi_dirs in baked light, and those after a jump
	u32 sgi_fresh; // rays traced since the cube was last gathered
	float sgi_owed; // rays the probe's movement called for beyond the pace's cap, traced at the cap later
	float sgi_budget; // rays due and not traced yet
	Fvector sgi_probe; // probe position at the last call
	float sgi_time; // Device.fTimeGlobal at the last call
	u32 sgi_frame; // Device.dwFrame of the last call
	bool sgi_inside; // at the last call: CSgi::DynamicBaked
	bool sgi_settled; // still since every ray was last traced within SGI_STALE of the probe
	Fvector sgi_rush_at; // the probe where the last rush of every ray began
	xr_vector<SgiRefined> sgi_refined; // dropped when a gather no longer finds their cells due
	xr_vector<SgiDue> sgi_due; // cells the last gather found due and not refined, highest sway first
	u32 sgi_refine_debt; // refinements' rays not yet paid from the pace's
	bool sgi_player; // at the last call: the object is the view entity, whose light also lights the HUD
	u16 sgi_sector; // CSgi::SectorAt the probe in the last frame that traced rays; u16(-2) before the first
	bool sgi_valid; // the cube was gathered since the object entered baked light
	// The rays' cube and its faces' tint.
	float sgi_gi[NUM_FACES];
	SgiTint sgi_gi_tint;
	float sgi_shown[NUM_FACES]; // sgi_gi smoothed over SGI_SMOOTH_TIME
	float sgi_cube[NUM_FACES]; // sgi_shown with the tracked lights
	float sgi_light_part[NUM_FACES]; // the tracked lights' part of hemi_cube at the last update, added to sgi_cube too
	float hemi_cube_vanilla[NUM_FACES]; // hemi_cube smoothed at r2_lt_smooth
	float sgi_blend; // share of sgi_cube in hemi_cube_smooth: follows sgi_active over SGI_BLEND_TIME
	SgiTint sgi_tint; // sgi_gi_tint smoothed as sgi_shown
	Fvector sgi_bounce[NUM_FACES];
	mutable u32 sgi_listed; // Device.dwFrame it last asked for an entry of CSgi's object table
	mutable bool sgi_listed_entry; // whether it got one then
	bool sgi_active; // this frame's hemi cube follows sgi_cube

	// Once a frame, from update or update_smooth, whichever runs first with the object.
	void calc_sgi(IRenderable* O);
public:
	// The hemi cube applied this frame is surface GI's; the G-buffer pass marks the object for phase_sgi_mark.
	bool get_sgi_active() const { return sgi_active; }
	const SgiTint& get_sgi_tint() const { return sgi_tint; }
	const float* get_sgi_hemi() const { return sgi_shown; }
	// Per hemi cube face: the bounced light of dynamic lights the object's rays bring (CSgi::BounceCube), smoothed.
	const Fvector* get_sgi_bounce() const { return sgi_bounce; }
	// Whether the object has an entry of CSgi's object table this frame: add() asks for it the first time per frame,
	// the object's other visuals share the answer.
	template <class Add>
	bool sgi_entry(Add&& add) const
	{
		if (sgi_listed != Device.dwFrame)
		{
			sgi_listed = Device.dwFrame;
			sgi_listed_entry = add();
		}
		return sgi_listed_entry;
	}
	// For r__sgi_pick and r__sgi_player.
	const SgiRay* get_sgi_rays() const { return sgi_rays.data(); }
	const SgiCell* get_sgi_cells() const { return sgi_cells.data(); }
	float get_sgi_radius() const { return sgi_radius; }
	const SgiRay* get_sgi_openings() const { return sgi_open.data(); }
	u64 get_sgi_open_traced() const { return sgi_open_traced; }
	u64 get_sgi_patch_traced() const { return sgi_patch_traced; }
	u64 get_sgi_patch_seen() const { return sgi_patch_seen; }
	const Fvector& get_sgi_probe() const { return sgi_probe; }
	const SgiRay* get_sgi_local() const { return sgi_local.data(); }
	bool get_sgi_inside() const { return sgi_inside; }
	bool get_sgi_valid() const { return sgi_valid; }
	u16 get_sgi_sector() const { return sgi_sector; }
	const float* get_sgi_cube() const { return sgi_cube; }
	const SgiRefined* get_sgi_refined() const { return sgi_refined.data(); }
	u32 get_sgi_refined_count() const { return u32(sgi_refined.size()); }
#endif
public:
	virtual void force_mode(u32 mode) { MODE = mode; };

	virtual float get_luminocity()
	{
		float result = _max(approximate.x, _max(approximate.y, approximate.z));
		clamp(result, 0.f, 1.f);
		return (result);
	};
	virtual float get_luminocity_hemi() { return get_hemi(); }
#if RENDER == R_R4
	// Vanilla's cube: its readers (rain sound, level.rain_hemi) ask for open sky, not for the light received.
	virtual float* get_luminocity_hemi_cube() { return hemi_cube_vanilla; }
#else
	virtual float* get_luminocity_hemi_cube() { return hemi_cube_smooth; }
#endif

	void add(light* L);
	void update(IRenderable* O);
	void update_smooth(IRenderable* O = 0);

	ICF float get_hemi()
	{
		if (dwFrameSmooth != Device.dwFrame) update_smooth();
		return hemi_smooth;
	}

	ICF float get_sun()
	{
		if (dwFrameSmooth != Device.dwFrame) update_smooth();
		return sun_smooth;
	}

	ICF Fvector3& get_approximate()
	{
		if (dwFrameSmooth != Device.dwFrame) update_smooth();
		return approximate;
	}

	const float* get_hemi_cube()
	{
		if (dwFrameSmooth != Device.dwFrame) update_smooth();
		return hemi_cube_smooth;
	}

	CROS_impl();

	virtual ~CROS_impl()
	{
	};

private:
	//static inline CubeFaces get_cube_face(Fvector3& dir);

	//Accumulates light from direction for corresponding faces
	static inline void accum_hemi(float* hemi_cube, Fvector3& dir, float scale);

	//Calculates sun part of ambient occlusion
	void calc_sun_value(Fvector& position, CObject* _object);

	//Calculates sky part of ambient occlusion
	void calc_sky_hemi_value(Fvector& position, CObject* _object);

	//prepares static or hemisphere lights for ambient occlusion calculations
	void prepare_lights(Fvector& position, IRenderable* O);

#if RENDER!=R_R1
	//	Updates only if makes a desizion that update is necessary
	void smart_update(IRenderable* O);
#endif	//	RENDER!=R_R1
};

#endif // !defined(AFX_LIGHTTRACK_H__89914D61_AC0B_4C7C_BA8C_D7D810738CE7__INCLUDED_)
