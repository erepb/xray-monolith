// LightTrack.cpp: implementation of the CROS_impl class.
//
//////////////////////////////////////////////////////////////////////

#include "stdafx.h"
#include "LightTrack.h"
#include "../../include/xrRender/RenderVisual.h"
#include "../../xrEngine/xr_object.h"

#ifdef _EDITOR
#	include "igame_persistent.h"
#	include "environment.h"
#else
#	include "../../xrEngine/igame_persistent.h"
#	include "../../xrEngine/environment.h"
#endif

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////
CROS_impl::CROS_impl()
{
	approximate.set(0, 0, 0);
	dwFrame = u32(-1);
	shadow_recv_frame = u32(-1);
	shadow_recv_slot = -1;

	result_count = 0;
	result_iterator = 0;
	result_frame = u32(-1);
	result_sun = 0;
	hemi_value = 0.5f;
	hemi_smooth = 0.5f;
	sun_value = 0.2f;
	sun_smooth = 0.2f;

#if RENDER!=R_R1
	last_position.set(0.0f, 0.0f, 0.0f);
	ticks_to_update = 0;
	sky_rays_uptodate = 0;
#endif	// RENDER!=R_R1

#if RENDER == R_R4
	sgi_open_traced = 0;
	sgi_patch_traced = 0;
	sgi_patch_seen = 0;
	sgi_open_count = 0;
	sgi_open_version = 0;
	sgi_open_rush = 0;
	sgi_open_next = 0;
	sgi_next = 0;
	sgi_order_next = 0;
	sgi_jitter = 0;
	sgi_radius = 0.f;
	sgi_traced = 0;
	sgi_rush = 0;
	sgi_fresh = 0;
	sgi_owed = 0.f;
	sgi_budget = 0.f;
	sgi_refine_debt = 0;
	sgi_probe.set(0.f, 0.f, 0.f);
	sgi_time = 0.f;
	sgi_frame = u32(-1);
	sgi_inside = false;
	sgi_player = false;
	sgi_sector = u16(-2);
	sgi_valid = false;
	sgi_gi_tint.Set(0.f, Fvector().set(1.f, 1.f, 1.f));
	sgi_tint = sgi_gi_tint;
	sgi_settled = false;
	sgi_rush_at.set(0.f, 0.f, 0.f);
	sgi_active = false;
	sgi_blend = 0.f;
	sgi_listed = u32(-1);
	sgi_listed_entry = false;
	for (size_t i = 0; i < NUM_FACES; ++i)
	{
		sgi_gi[i] = sgi_shown[i] = sgi_cube[i] = 0.f;
		sgi_bounce[i].set(0.f, 0.f, 0.f);
		sgi_light_part[i] = 0.f;
		hemi_cube_vanilla[i] = 0.f;
	}
#endif

	//#if RENDER==R_R1
	MODE = IRender_ObjectSpecific::TRACE_ALL;
	//#else
	//	MODE				= IRender_ObjectSpecific::TRACE_HEMI + IRender_ObjectSpecific::TRACE_SUN	;
	//#endif
}

void CROS_impl::add(light* source)
{
	// Search
	for (xr_vector<Item>::iterator I = track.begin(); I != track.end(); I++)
		if (source == I->source)
		{
			I->frame_touched = Device.dwFrame;
			return;
		}

	// Register _new_
	track.push_back(Item());
	Item& L = track.back();
	L.frame_touched = Device.dwFrame;
	L.source = source;
	L.cache.verts[0].set(0, 0, 0);
	L.cache.verts[1].set(0, 0, 0);
	L.cache.verts[2].set(0, 0, 0);
	L.test = 0.f;
	L.energy = 0.f;
}

IC bool pred_energy(const CROS_impl::Light& L1, const CROS_impl::Light& L2) { return L1.energy > L2.energy; }
//////////////////////////////////////////////////////////////////////////
#pragma warning(push)
#pragma warning(disable:4305)

// const float		hdir		[lt_hemisamples][3] = 
// {
// 	{0.00000,	1.00000,	0.00000	},
// 	{0.52573,	0.85065,	0.00000	},
// 	{0.16246,	0.85065,	0.50000	},
// 	{-0.42533,	0.85065,	0.30902	},
// 	{-0.42533,	0.85065,	-0.30902},
// 	{0.16246,	0.85065,	-0.50000},
// 	{0.89443,	0.44721,	0.00000	},
// 	{0.27639,	0.44721,	0.85065	},
// 	{-0.72361,	0.44721,	0.52573	},
// 	{-0.72361,	0.44721,	-0.52573},
// 	{0.27639,	0.44721,	-0.85065},
// 	{0.68819,	0.52573,	0.50000	},
// 	{-0.26287,	0.52573,	0.80902	},
// 	{-0.85065,	0.52573,	-0.00000},
// 	{-0.26287,	0.52573,	-0.80902},
// 	{0.68819,	0.52573,	-0.50000},
// 	{0.95106,	0.00000,	0.30902	},
// 	{0.58779,	0.00000,	0.80902	},
// 	{-0.00000,	0.00000,	1.00000	},
// 	{-0.58779,	0.00000,	0.80902	},
// 	{-0.95106,	0.00000,	0.30902	},
// 	{-0.95106,	0.00000,	-0.30902},
// 	{-0.58779,	0.00000,	-0.80902},
// 	{0.00000,	0.00000,	-1.00000},
// 	{0.58779,	0.00000,	-0.80902},
// 	{0.95106,	0.00000,	-0.30902}
// };

const float hdir [lt_hemisamples][3] =
{
	{-0.26287, 0.52573, 0.80902},
	{0.27639, 0.44721, 0.85065},
	{-0.95106, 0.00000, 0.30902},
	{-0.95106, 0.00000, -0.30902},
	{0.58779, 0.00000, -0.80902},
	{0.58779, 0.00000, 0.80902},

	{-0.00000, 0.00000, 1.00000},
	{0.52573, 0.85065, 0.00000},
	{-0.26287, 0.52573, -0.80902},
	{-0.42533, 0.85065, 0.30902},
	{0.95106, 0.00000, 0.30902},
	{0.95106, 0.00000, -0.30902},


	{0.00000, 1.00000, 0.00000},
	{-0.58779, 0.00000, 0.80902},
	{-0.72361, 0.44721, 0.52573},
	{-0.72361, 0.44721, -0.52573},
	{-0.58779, 0.00000, -0.80902},
	{0.16246, 0.85065, -0.50000},

	{0.89443, 0.44721, 0.00000},
	{-0.85065, 0.52573, -0.00000},
	{0.16246, 0.85065, 0.50000},
	{0.68819, 0.52573, -0.50000},
	{0.27639, 0.44721, -0.85065},
	{0.00000, 0.00000, -1.00000},

	{-0.42533, 0.85065, -0.30902},
	{0.68819, 0.52573, 0.50000},
};
#pragma warning(pop)

//inline CROS_impl::CubeFaces CROS_impl::get_cube_face(Fvector3& dir)
//{
//	float x2 = dir.x*dir.x;
//	float y2 = dir.y*dir.y;
//	float z2 = dir.z*dir.z;
//
//	if (x2 >= y2 + z2)
//	{
//		return (dir.x > 0) ? CUBE_FACE_POS_X : CUBE_FACE_NEG_X;
//	}
//	else if (y2 >= z2 + x2)
//	{
//		return (dir.y > 0) ? CUBE_FACE_POS_Y : CUBE_FACE_NEG_Y;
//	}
//	/*else*/
//	return (dir.z > 0) ? CUBE_FACE_POS_Z : CUBE_FACE_NEG_Z;
//}

inline void CROS_impl::accum_hemi(float* hemi_cube, Fvector3& dir, float scale)
{
	if (dir.x > 0)
		hemi_cube[CUBE_FACE_POS_X] += dir.x * scale;
	else
		hemi_cube[CUBE_FACE_NEG_X] -= dir.x * scale; //	dir.x <= 0

	if (dir.y > 0)
		hemi_cube[CUBE_FACE_POS_Y] += dir.y * scale;
	else
		hemi_cube[CUBE_FACE_NEG_Y] -= dir.y * scale; //	dir.y <= 0

	if (dir.z > 0)
		hemi_cube[CUBE_FACE_POS_Z] += dir.z * scale;
	else
		hemi_cube[CUBE_FACE_NEG_Z] -= dir.z * scale; //	dir.z <= 0
}

//////////////////////////////////////////////////////////////////////////
void CROS_impl::update(IRenderable* O)
{
	// clip & verify
	if (dwFrame == Device.dwFrame) return;
	dwFrame = Device.dwFrame;
	if (0 == O) return;
	if (0 == O->renderable.visual) return;
	VERIFY(fast_dynamic_cast<CROS_impl*> (O->renderable_ROS()));
	//float	dt			=	Device.fTimeDelta;

	CObject* _object = fast_dynamic_cast<CObject*>(O);

	// select sample, randomize position inside object
	vis_data& vis = O->renderable.visual->getVisData();
	Fvector position;
	O->renderable.xform.transform_tiny(position, vis.sphere.P);
	position.y += .3f * vis.sphere.R;
	Fvector direction;
	direction.random_dir();
	//.			position.mad(direction,0.25f*radius);
	//.			position.mad(direction,0.025f*radius);

	//function call order is important at least for r1
	for (size_t i = 0; i < NUM_FACES; ++i)
	{
		hemi_cube[i] = 0;
#if RENDER == R_R4
		sgi_light_part[i] = 0.f;
#endif
	}

	bool bFirstTime = (0 == result_count);
	calc_sun_value(position, _object);
	calc_sky_hemi_value(position, _object);

	prepare_lights(position, O);

	// Process ambient lighting and approximate average lighting
	// Process our lights to find average luminescences
	CEnvDescriptor& desc = *g_pGamePersistent->Environment().CurrentEnv;
	Fvector accum = {desc.ambient.x, desc.ambient.y, desc.ambient.z};
	Fvector hemi = {desc.hemi_color.x, desc.hemi_color.y, desc.hemi_color.z};
	Fvector sun_ = {desc.sun_color.x, desc.sun_color.y, desc.sun_color.z};
	if (MODE & IRender_ObjectSpecific::TRACE_HEMI) hemi.mul(hemi_smooth);
	else hemi.mul(.2f);
	accum.add(hemi);
	if (MODE & IRender_ObjectSpecific::TRACE_SUN) sun_.mul(sun_smooth);
	else sun_.mul(.2f);
	accum.add(sun_);
	if (MODE & IRender_ObjectSpecific::TRACE_LIGHTS)
	{
		Fvector lacc = {0, 0, 0};
#if RENDER!=R_R1
		float hemi_cube_light[NUM_FACES] = {0, 0, 0, 0, 0, 0};
#endif
		for (u32 lit = 0; lit < lights.size(); lit++)
		{
			light* L = lights[lit].source;
			float d = L->position.distance_to(position);

#if RENDER!=R_R1
			float a = (1 / (L->attenuation0 + L->attenuation1 * d + L->attenuation2 * d * d) - d * L->falloff) * (
				L->flags.bStatic ? 1.f : 2.f);
			a = (a > 0) ? a : 0.0f;

			Fvector3 dir;
			dir.sub(L->position, position);
			dir.normalize_safe();

			//multiply intensity on attenuation and accumulate result in hemi cube face
			float koef = (lights[lit].color.r + lights[lit].color.g + lights[lit].color.b) / 3.0f * a
				* ps_r2_dhemi_light_scale;

			accum_hemi(hemi_cube_light, dir, koef);
#else
			float r = L->range;
			float a = clampr(1.f - d / (r + EPS), 0.f, 1.f) * (L->flags.bStatic ? 1.f : 2.f);
#endif
			lacc.x += lights[lit].color.r * a;
			lacc.y += lights[lit].color.g * a;
			lacc.z += lights[lit].color.b * a;
		}
#if RENDER!=R_R1
		const float minHemiValue = 1 / 255.f;

		float hemi_light = (lacc.x + lacc.y + lacc.z) / 3.0f * ps_r2_dhemi_light_scale;

		hemi_value += hemi_light;
		hemi_value = std::max(hemi_value, minHemiValue);

		for (size_t i = 0; i < NUM_FACES; ++i)
		{
			const float light_part = hemi_cube_light[i] * (1 - ps_r2_dhemi_light_flow) + ps_r2_dhemi_light_flow *
				hemi_cube_light[(i + NUM_FACES / 2) % NUM_FACES];
			hemi_cube[i] += light_part;
			hemi_cube[i] = std::max(hemi_cube[i], minHemiValue);
#if RENDER == R_R4
			sgi_light_part[i] = light_part;
#endif
		}
#endif

		//		lacc.x		*= desc.lmap_color.x;
		//		lacc.y		*= desc.lmap_color.y;
		//		lacc.z		*= desc.lmap_color.z;
		//		Msg				("- rgb[%f,%f,%f]",lacc.x,lacc.y,lacc.z);
		accum.add(lacc);
	}
	else accum.set(.1f, .1f, .1f);


	//clamp(hemi_value, 0.0f, 1.0f); //Possibly can change hemi value
	if (bFirstTime)
	{
		hemi_smooth = hemi_value;
		CopyMemory(hemi_cube_smooth, hemi_cube, NUM_FACES*sizeof(float));
#if RENDER == R_R4
		CopyMemory(hemi_cube_vanilla, hemi_cube, NUM_FACES*sizeof(float));
#endif
	}

#if RENDER == R_R4
	calc_sgi(O);
#endif
	update_smooth();
	approximate = accum;
}

#if RENDER!=R_R1

//	Update ticks settings
static const s32 s_iUTFirstTimeMin = 1;
static const s32 s_iUTFirstTimeMax = 1;
static const s32 s_iUTPosChangedMin = 3;
static const s32 s_iUTPosChangedMax = 6;
static const s32 s_iUTIdleMin = 1000;
static const s32 s_iUTIdleMax = 2000;

void CROS_impl::smart_update(IRenderable* O)
{
	if (!O) return;
	if (0 == O->renderable.visual) return;

	--ticks_to_update;

	//	Acquire current position
	Fvector position;
	VERIFY(fast_dynamic_cast<CROS_impl*> (O->renderable_ROS()));
	vis_data& vis = O->renderable.visual->getVisData();
	O->renderable.xform.transform_tiny(position, vis.sphere.P);

	auto filling = [this]() { return result_count < lt_hemisamples; };

	if (ticks_to_update <= 0)
	{
		update(O);
		last_position = position;

		if (filling())
			ticks_to_update = ::Random.randI(s_iUTFirstTimeMin, s_iUTFirstTimeMax + 1);
		else if (sky_rays_uptodate < lt_hemisamples)
			ticks_to_update = ::Random.randI(s_iUTPosChangedMin, s_iUTPosChangedMax + 1);
		else
			ticks_to_update = ::Random.randI(s_iUTIdleMin, s_iUTIdleMax + 1);
	}
	else
	{
		if (!last_position.similar(position, 0.15))
		{
			sky_rays_uptodate = 0;
			update(O);
			last_position = position;

			if (filling())
				ticks_to_update = ::Random.randI(s_iUTFirstTimeMin, s_iUTFirstTimeMax + 1);
			else
				ticks_to_update = ::Random.randI(s_iUTPosChangedMin, s_iUTPosChangedMax + 1);
		}
	}
}

#endif	//	#if RENDER!=R_R1		

extern float ps_r2_lt_smooth;

#if RENDER == R_R4
namespace
{
	// Surface GI rays of an object (calc_sgi): per metre its probe moves, at most per second (the rest owed and traced
	// at that later), per second at rest (r__sgi_dynamic_rest_rays).
	struct SgiPace
	{
		float per_metre, cap, rest;
	};
	const float SGI_OBJECT_METRE = 40.f;
	const float SGI_OBJECT_CAP = 120.f;
	// The player's, with r__sgi_player_rays.
	const float SGI_PLAYER_CAP = 300.f;
	const float SGI_PLAYER_REST = 30.f;
	const float SGI_PACE_STEP = .1f; // seconds of a frame's rays at most, for a frame after the object was not drawn
	const u32 SGI_BURST = 16; // rays a frame at most
	const float SGI_JUMP = 2.f; // metres the probe moves between two calls from which all its rays are traced anew
	const u32 SGI_OBJECT_GATHER = 16; // rays traced between two gathers of the cube, other than the player's
	const u32 SGI_CELL_SAMPLES = 8; // samples a cell's mean holds, a moving mean once full
	const float SGI_SMOOTH_TIME = .1f; // seconds: the time constant sgi_shown follows sgi_gi with
	// Still: the probe moves under SGI_STILL metres a second. Then the rays traced over SGI_STALE metres from it are
	// owed at the pace's cap.
	const float SGI_STILL = .1f;
	const float SGI_STALE = .2f;
	const u32 SGI_REFINE_BURST = 6; // rays a cell's refinement traces at once when it starts
	// Metres the probe moves after a rush of every ray before entering another sector rushes them again.
	const float SGI_SECTOR_RUSH = .3f;
	const float SGI_BLEND_TIME = .5f; // seconds hemi_cube_smooth takes between vanilla's cube and sgi_cube
}
#endif

// hemi & sun: update and smooth
void CROS_impl::update_smooth(IRenderable* O)
{
	if (dwFrameSmooth == Device.dwFrame)
		return;

	dwFrameSmooth = Device.dwFrame;

#if RENDER==R_R1
	if (O && (0 == result_count))
		update(O); // First time only
#else	//	RENDER!=R_R1
	smart_update(O);
#endif	//	RENDER!=R_R1

	float l_f = Device.fTimeDelta * ps_r2_lt_smooth;
	clamp(l_f, 0.f, 1.f);
	float l_i = 1.f - l_f;
	hemi_smooth = hemi_value * l_f + hemi_smooth * l_i;
	sun_smooth = sun_value * l_f + sun_smooth * l_i;
#if RENDER == R_R4
	if (O && O->renderable.visual)
		calc_sgi(O);
	sgi_active = sgi_valid && RImplementation.sgi.DynamicOn();
	const float blend_step = Device.fTimeDelta / SGI_BLEND_TIME;
	sgi_blend = sgi_active ? _min(sgi_blend + blend_step, 1.f) : _max(sgi_blend - blend_step, 0.f);
	for (size_t i = 0; i < NUM_FACES; ++i)
	{
		hemi_cube_vanilla[i] = hemi_cube[i] * l_f + hemi_cube_vanilla[i] * l_i;
		hemi_cube_smooth[i] = _lerp(hemi_cube_vanilla[i], sgi_cube[i], sgi_blend);
	}
#else
	for (size_t i = 0; i < NUM_FACES; ++i)
		hemi_cube_smooth[i] = hemi_cube[i] * l_f + hemi_cube_smooth[i] * l_i;
#endif
}

#if RENDER == R_R4
void CROS_impl::calc_sgi(IRenderable* O)
{
	if (sgi_frame == Device.dwFrame)
		return;
	sgi_frame = Device.dwFrame;
	CSgi& sgi = RImplementation.sgi;
	CObject* _object = fast_dynamic_cast<CObject*>(O);
	// The probe: vanilla's sample point (update). The player's cube also lights the HUD (CHUDManager::Render_Last sets
	// the player as the object); in first person (the camera on the body) the player is probed at the eye.
	vis_data& vis = O->renderable.visual->getVisData();
	Fvector position;
	O->renderable.xform.transform_tiny(position, vis.sphere.P);
	position.y += .3f * vis.sphere.R;
	bool eye = false;
	sgi_player = _object && g_pGameLevel && _object == g_pGameLevel->CurrentViewEntity();
	if (sgi_player)
	{
		const Fvector& cam = Device.vCameraPosition;
		const Fvector& feet = _object->renderable.xform.c;
		eye = _sqr(cam.x - feet.x) + _sqr(cam.z - feet.z) < _sqr(.5f) && cam.y >= feet.y && cam.y <= feet.y + 2.5f;
		if (eye)
			position = cam;
	}
	sgi_radius = eye ? 0.f : vis.sphere.R;
	if (!(MODE & IRender_ObjectSpecific::TRACE_HEMI) || !_object || !sgi.DynamicOn() ||
		!sgi.DynamicBaked(_object->Sector(), position))
	{
		sgi_inside = false;
		sgi_valid = false;
		return;
	}
	const float now = Device.fTimeGlobal;
	const float moved = sgi_inside ? position.distance_to(sgi_probe) : 0.f;
	if (!sgi_inside)
	{
		sgi_rays.resize(lt_sgi_dirs);
		sgi_cells.assign(lt_sgi_dirs, SgiCell());
		sgi_order.clear();
		sgi_order_next = 0;
		sgi_jitter = 0;
		sgi_open.resize(lt_sgi_openings);
		sgi_origin.assign(lt_sgi_dirs + 2 * lt_sgi_openings, position);
		sgi_settled = false;
		sgi_local.resize(NUM_FACES);
		sgi_sector = u16(-2);
		sgi_open_count = 0;
		sgi_open_rush = 0;
		sgi_next = 0;
		sgi_traced = 0;
		sgi_fresh = 0;
		sgi_owed = 0.f;
		sgi_budget = 0.f;
		sgi_valid = false;
		sgi_time = now;
	}
	if (!sgi_inside || moved > SGI_JUMP)
	{
		sgi_rush = lt_sgi_dirs;
		sgi_open_rush = 2 * sgi_open_count;
		sgi_rush_at = position;
		sgi_refined.clear();
		sgi_due.clear();
		sgi_refine_debt = 0;
	}
	sgi_inside = true;
	const float dt = _max(now - sgi_time, 0.f);
	const float step = _min(dt, SGI_PACE_STEP);
	sgi_probe = position;
	sgi_time = now;
	u32 count;
	if (sgi_rush || sgi_open_rush)
	{
		count = _min(SGI_BURST, sgi_rush + sgi_open_rush);
		sgi_owed = 0.f;
		sgi_budget = 0.f;
	}
	else
	{
		const SgiPace pace = sgi_player ? SgiPace{ps_r__sgi_player_rays, SGI_PLAYER_CAP, SGI_PLAYER_REST}
		                                : SgiPace{SGI_OBJECT_METRE, SGI_OBJECT_CAP, ps_r__sgi_dynamic_rest_rays};
		const u32 cycle = u32(lt_sgi_dirs) + 2 * sgi_open_count;
		sgi_owed = _min(sgi_owed + moved * pace.per_metre, float(cycle));
		if (moved > SGI_STILL * dt)
			sgi_settled = false;
		else if (!sgi_settled)
		{
			u32 stale = 0;
			for (u32 i = 0; i < cycle; ++i)
				if (sgi_origin[i].distance_to_sqr(position) > _sqr(SGI_STALE))
					stale++;
			sgi_owed = _max(sgi_owed, float(stale));
			sgi_settled = stale == 0;
		}
		const float paid = _min(_min(sgi_owed, pace.cap * step), _max(float(SGI_BURST) - sgi_budget, 0.f));
		sgi_owed -= paid;
		sgi_budget = _min(sgi_budget + paid + pace.rest * step, float(SGI_BURST));
		count = u32(sgi_budget);
		sgi_budget -= float(count);
	}
	if (count)
	{
		const u16 sector = sgi.SectorAt(position);
		if (sector != sgi_sector || sgi.OpeningsVersion() != sgi_open_version)
		{
			// The new sector's parts and patches are traced first; until all parts are, its portals' light is the
			// directions'. Then every ray is traced anew, unless the probe hardly moved since the last time (it stands
			// in a portal).
			const bool crossed = sector != sgi_sector && sgi_sector != u16(-2) &&
				position.distance_to_sqr(sgi_rush_at) >= _sqr(SGI_SECTOR_RUSH);
			sgi_sector = sector;
			sgi_open_version = sgi.OpeningsVersion();
			sgi_open_count = sgi.Openings(sector);
			sgi_open_traced = 0;
			sgi_patch_traced = 0;
			sgi_patch_seen = 0;
			sgi_open_rush = 2 * sgi_open_count;
			sgi_open_next = 0;
			if (crossed)
			{
				sgi_rush = u32(lt_sgi_dirs) + 2 * sgi_open_count;
				sgi_rush_at = position;
				sgi_refined.clear();
				sgi_due.clear();
				sgi_refine_debt = 0;
			}
			for (u32 i = 0; i < sgi_traced; ++i)
				sgi_rays[i].opening = sgi.OpeningPortal(sector, position, sgi.DynamicDir(i), sgi_rays[i]);
			if (sgi_next >= u32(lt_sgi_dirs) + 2 * sgi_open_count)
				sgi_next = 0;
		}
		// One cell a frame is refined: a stale one (anew with SGI_REFINE_BURST rays when the probe moved off its rays'
		// origin), else a newly due one with SGI_REFINE_BURST rays, else the open one of the largest error with one
		// more. Its rays are paid from this frame's and the following frames' rays.
		if (!sgi_rush && !sgi_open_rush)
		{
			SgiRefined* refined = nullptr;
			u32 more = 1;
			for (SgiRefined& c : sgi_refined)
				if (c.stale)
				{
					refined = &c;
					break;
				}
			if (refined)
			{
				if (refined->origin.distance_to_sqr(position) > _sqr(SGI_STALE))
				{
					refined->traced = 0;
					more = SGI_REFINE_BURST;
				}
				else if (!refined->open)
					more = 0;
			}
			else if (!sgi_due.empty() && sgi_refined.size() < size_t(lt_sgi_refined))
			{
				sgi_refined.emplace_back();
				refined = &sgi_refined.back();
				refined->due = sgi_due.front();
				sgi_due.erase(sgi_due.begin());
				more = SGI_REFINE_BURST;
			}
			else
				for (SgiRefined& c : sgi_refined)
					if (c.open && (!refined || c.error > refined->error))
						refined = &c;
			if (refined)
			{
				const u32 before = refined->traced;
				const SgiDue due = refined->due;
				sgi.RefineCell(position, sgi_sector, sgi_rays.data(), due, *refined, more);
				sgi_refine_debt += refined->traced - before;
				sgi_fresh = _max(sgi_fresh, SGI_OBJECT_GATHER);
			}
			const u32 pay = _min(count, sgi_refine_debt);
			sgi_refine_debt -= pay;
			count -= pay;
		}
		const u32 cycle = u32(lt_sgi_dirs) + 2 * sgi_open_count;
		const CSgi::SunPatch* patches = sgi.Patches(sgi_sector);
		u32 skipped = 0;
		for (u32 k = 0; k < count; ++k)
		{
			u32 i;
			// At rest a direction's turn goes to the cell of the highest priority left of the last gather's.
			bool ranked = false;
			if (sgi_open_rush)
			{
				i = u32(lt_sgi_dirs) + sgi_open_next;
				sgi_open_next = (sgi_open_next + 1) % (2 * sgi_open_count);
				sgi_open_rush--;
			}
			else
			{
				ranked = !sgi_rush && sgi_settled && sgi_next < u32(lt_sgi_dirs) && sgi_order_next < sgi_order.size();
				i = ranked ? u32(sgi_order[sgi_order_next++]) : sgi_next;
				sgi_next = (sgi_next + 1) % cycle;
				if (sgi_rush)
					sgi_rush--;
			}
			sgi_origin[i] = position;
			if (i < u32(lt_sgi_dirs))
			{
				if (i == 0)
				{
					// The eye touches no surface.
					if (eye)
						for (SgiRay& face : sgi_local)
							face.kind = SgiRay::ESCAPE;
					else
						sgi.LocalFaces(_object->renderable.xform, vis.box, sgi_local.data());
				}
				// A cell's first sample goes along its direction, the others to random points of it; its mean starts
				// anew from a probe moved over SGI_STALE.
				SgiCell& cell = sgi_cells[i];
				const bool first = !cell.n || cell.origin.distance_to_sqr(position) > _sqr(SGI_STALE);
				if (first)
				{
					cell.n = 0;
					cell.origin = position;
				}
				const Fvector dir = first ? sgi.DynamicDir(i) : sgi.DynamicJitter(i, sgi_jitter++);
				SgiRay& ray = sgi_rays[i];
				sgi.TraceRay(position, dir, ray);
				ray.opening = sgi.OpeningPortal(sgi_sector, position, dir, ray);
				SgiCell sample;
				sgi.SampleCell(ray, dir, sample);
				cell.Fold(sample, SGI_CELL_SAMPLES);
				sgi_traced = _min(sgi_traced + 1, u32(lt_sgi_dirs));
				for (SgiRefined& c : sgi_refined)
				{
					bool over = c.cell == i;
					for (u32 n = 0; n < u32(lt_sgi_neighbours) && !over; ++n)
						over = sgi.DynamicNeighbour(c.cell, n) == i;
					c.stale = c.stale || over;
				}
			}
			else if (i < u32(lt_sgi_dirs) + sgi_open_count)
			{
				const u32 j = i - u32(lt_sgi_dirs);
				Fvector dir;
				float weight;
				u32 portal;
				sgi.OpeningPart(sgi_sector, j, position, dir, weight, portal);
				sgi.TraceRay(position, dir, sgi_open[j]);
				sgi_open_traced |= u64(1) << j;
			}
			else
			{
				// A part without a patch costs no ray.
				const u32 j = i - u32(lt_sgi_dirs) - sgi_open_count;
				const u64 bit = u64(1) << j;
				sgi_patch_traced |= bit;
				if (patches && patches[j].valid && sgi.PatchSeen(position, patches[j]))
					sgi_patch_seen |= bit;
				else
				{
					sgi_patch_seen &= ~bit;
					if (!(patches && patches[j].valid) && ++skipped < cycle)
						--k;
				}
			}
		}
		sgi_fresh += count;
	}
	if (sgi_traced >= u32(lt_sgi_dirs) && sgi_fresh >= (sgi_valid && !sgi_player ? SGI_OBJECT_GATHER : 1u))
	{
		sgi_fresh = 0;
		float cube[NUM_FACES];
		SgiTint tint;
		float priority[lt_sgi_dirs];
		if (sgi.DynamicCube(position, sgi_sector, sgi_rays.data(), sgi_cells.data(), sgi_radius, sgi_open.data(),
		                    sgi_open_traced, sgi_patch_traced, sgi_patch_seen, sgi_refined.data(),
		                    u32(sgi_refined.size()), sgi_local.data(), cube, tint, &sgi_due, priority))
		{
			sgi_order.clear();
			for (u32 c = 0; c < u32(lt_sgi_dirs); ++c)
				if (priority[c] > 0.f)
					sgi_order.push_back(u8(c));
			std::sort(sgi_order.begin(), sgi_order.end(), [&](u8 a, u8 b) { return priority[a] > priority[b]; });
			if (sgi_order.size() > size_t(SGI_OBJECT_GATHER))
				sgi_order.resize(SGI_OBJECT_GATHER);
			sgi_order_next = 0;
			// A refined cell found due again keeps its refinement, for the gather's weights; the others are dropped.
			for (size_t c = sgi_refined.size(); c-- > 0;)
			{
				auto it = std::find_if(sgi_due.begin(), sgi_due.end(),
				                       [&](const SgiDue& d) { return d.cell == sgi_refined[c].cell; });
				if (it == sgi_due.end())
					sgi_refined.erase(sgi_refined.begin() + c);
				else
				{
					sgi_refined[c].due = *it;
					sgi_due.erase(it);
				}
			}
			for (size_t i = 0; i < NUM_FACES; ++i)
				sgi_gi[i] = cube[i];
			sgi_gi_tint = tint;
			if (!sgi_valid)
			{
				for (size_t i = 0; i < NUM_FACES; ++i)
					sgi_shown[i] = cube[i];
				sgi_tint = tint;
			}
			sgi_valid = true;
		}
	}
	if (!sgi_valid)
		return;
	const float k = 1.f - expf(-dt / SGI_SMOOTH_TIME);
	Fvector bounce[NUM_FACES];
	sgi.BounceCube(sgi_rays.data(), bounce);
	for (size_t i = 0; i < NUM_FACES; ++i)
	{
		sgi_bounce[i].lerp(sgi_bounce[i], bounce[i], k);
		sgi_shown[i] += (sgi_gi[i] - sgi_shown[i]) * k;
		sgi_cube[i] = std::max(sgi_shown[i] + sgi_light_part[i], 1 / 255.f);
		sgi_tint.share[i] += (sgi_gi_tint.share[i] - sgi_tint.share[i]) * k;
		sgi_tint.colour[i].lerp(sgi_tint.colour[i], sgi_gi_tint.colour[i], k);
	}
}
#endif

void CROS_impl::calc_sun_value(Fvector& position, CObject* _object)
{
#if RENDER==R_R1
	light* sun = (light*)RImplementation.L_DB->sun_adapted._get();
#else
	light* sun = (light*)RImplementation.Lights.sun_adapted._get();
#endif
	if (MODE & IRender_ObjectSpecific::TRACE_SUN)
	{
		if (--result_sun < 0)
		{
			result_sun += ::Random.randI(lt_hemisamples / 4, lt_hemisamples / 2);
			Fvector direction;
			direction.set(sun->direction).invert().normalize();
			sun_value = !(g_pGameLevel->ObjectSpace.RayTest(position, direction, 500.f, collide::rqtBoth, &cache_sun,
			                                                _object))
				            ? 1.f
				            : 0.f;
		}
	}
}

void CROS_impl::calc_sky_hemi_value(Fvector& position, CObject* _object)
{
	// hemi-tracing
	if (MODE & IRender_ObjectSpecific::TRACE_HEMI)
	{
#if RENDER!=R_R1
		sky_rays_uptodate += ps_r2_dhemi_count;
		sky_rays_uptodate = _min(sky_rays_uptodate, lt_hemisamples);
#endif	//	RENDER!=R_R1

		for (u32 it = 0; it < (u32)ps_r2_dhemi_count; it++)
		{
			// five samples per one frame
			u32 sample = 0;
			if (result_count < lt_hemisamples)
			{
				sample = result_count;
				result_count++;
			}
			else
			{
				sample = (result_iterator % lt_hemisamples);
				result_iterator++;
			}

			// take sample
			Fvector direction;
			direction.set(hdir[sample][0], hdir[sample][1], hdir[sample][2]).normalize();
			//.			result[sample]	=	!g_pGameLevel->ObjectSpace.RayTest(position,direction,50.f,collide::rqtBoth,&cache[sample],_object);
			result[sample] = !g_pGameLevel->ObjectSpace.RayTest(position, direction, 50.f, collide::rqtStatic,
			                                                    &cache[sample], _object);
			//	Msg				("%d:-- %s",sample,result[sample]?"true":"false");
		}
	}
	// hemi & sun: update and smooth
	//	float	l_f				=	dt*lt_smooth;
	//	float	l_i				=	1.f-l_f;
	int _pass = 0;
	for (int it = 0; it < result_count; it++) if (result[it]) _pass ++;
	hemi_value = float(_pass) / float(result_count ? result_count : 1);
	hemi_value *= ps_r2_dhemi_sky_scale;

	for (int it = 0; it < result_count; it++)
	{
		if (result[it])
		{
			accum_hemi(hemi_cube, Fvector3().set(hdir[it][0], hdir[it][1], hdir[it][2]), ps_r2_dhemi_sky_scale);
		}
	}
}

void CROS_impl::prepare_lights(Fvector& position, IRenderable* O)
{
	CObject* _object = fast_dynamic_cast<CObject*>(O);
	float dt = Device.fTimeDelta;

	vis_data& vis = O->renderable.visual->getVisData();
	float radius;
	radius = vis.sphere.R;
	// light-tracing
	BOOL bTraceLights = MODE & IRender_ObjectSpecific::TRACE_LIGHTS;
	if ((!O->renderable_ShadowGenerate()) && (!O->renderable_ShadowReceive())) bTraceLights = FALSE;
	if (bTraceLights)
	{
		// Select nearest lights
		Fvector bb_size = {radius, radius, radius};

#if RENDER!=R_R1
		g_SpatialSpace->q_box(RImplementation.lstSpatial, 0, STYPE_LIGHTSOURCEHEMI, position, bb_size);
#else
		g_SpatialSpace->q_box(RImplementation.lstSpatial, 0, STYPE_LIGHTSOURCE, position, bb_size);
#endif
		for (u32 o_it = 0; o_it < RImplementation.lstSpatial.size(); o_it++)
		{
			ISpatial* spatial = RImplementation.lstSpatial[o_it];
			light* source = (light*)(spatial->dcast_Light());
			VERIFY(source); // sanity check
			float R = radius + source->range;
			if (position.distance_to(source->position) < R
#if RENDER!=R_R1
				&& source->flags.bStatic
#endif
			)
				add(source);
		}

		// Trace visibility
		lights.clear();
#if RENDER==R_R1
		float traceR = radius * .5f;
#endif
		for (s32 id = 0; id < s32(track.size()); id++)
		{
			// remove untouched lights
			xr_vector<CROS_impl::Item>::iterator I = track.begin() + id;
			if (I->frame_touched != Device.dwFrame)
			{
				track.erase(I);
				id--;
				continue ;
			}

			// Trace visibility
			Fvector P, D;
			float amount = 0;
			light* xrL = I->source;
			Fvector& LP = xrL->position;
#if RENDER==R_R1
			P.mad(position, P.random_dir(), traceR); // Random point inside range
#else
			P = position;
#endif

			// point/spot
			float f = D.sub(P, LP).magnitude();
			if (g_pGameLevel->ObjectSpace.RayTest(LP, D.div(f), f, collide::rqtStatic, &I->cache, _object))
				amount -=
					lt_dec;
			else amount += lt_inc;
			I->test += amount * dt;
			clamp(I->test, -.5f, 1.f);
			I->energy = .9f * I->energy + .1f * I->test;

			// 
			float E = I->energy * xrL->color.intensity();
			if (E > EPS)
			{
				// Select light
				lights.push_back(CROS_impl::Light());
				CROS_impl::Light& L = lights.back();
				L.source = xrL;
				L.color.mul_rgb(xrL->color, I->energy / 2);
				L.energy = I->energy / 2;
				if (!xrL->flags.bStatic)
				{
					L.color.mul_rgb(.5f);
					L.energy *= .5f;
				}
			}
		}

#if RENDER==R_R1
		light* sun = (light*)RImplementation.L_DB->sun_adapted._get();

		// Sun
		float E = sun_smooth * sun->color.intensity();
		if (E > EPS)
		{
			// Select light
			lights.push_back(CROS_impl::Light());
			CROS_impl::Light& L = lights.back();
			L.source = sun;
			L.color.mul_rgb(sun->color, sun_smooth / 2);
			L.energy = sun_smooth;
		}
#endif
		// Sort lights by importance - important for R1-shadows
		std::sort(lights.begin(), lights.end(), pred_energy);
	}
}
