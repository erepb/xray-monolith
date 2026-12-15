#include "stdafx.h"
#include "blender_sgi.h"

CBlender_sgi::CBlender_sgi() { description.CLS = 0; }

CBlender_sgi::~CBlender_sgi()
{
}

namespace
{
	// The depth, mask, position and baked samples: the passes that look surfaces up.
	void bind_lookup(CBlender_Compile& C)
	{
		C.r_dx10Texture("s_sgi_depth", SGI_TEX_DEPTH);
		C.r_dx10Texture("s_sgi_indoor", SGI_RT_INDOOR);
		C.r_dx10Texture("s_sgi_collapsed", SGI_RT_COLLAPSED);
		C.r_dx10Texture("s_position", r2_RT_P);
		C.r_dx10Texture("s_sgi_blocks", SGI_TEX_BLOCKS);
		C.r_dx10Texture("s_sgi_block_bricks", SGI_TEX_BLOCK_BRICKS);
		C.r_dx10Texture("s_sgi_points", SGI_TEX_POINTS);
		C.r_dx10Texture("s_sgi_samples", SGI_TEX_SAMPLES);
		C.r_dx10Texture("s_sgi_light", SGI_TEX_LIGHT);
		C.r_dx10Texture("s_sgi_sun", SGI_TEX_SUN);
		C.r_dx10Texture("s_sgi_lines", SGI_TEX_LINES);
		C.r_dx10Texture("s_sgi_panel_of", SGI_TEX_PANEL_OF);
		C.r_dx10Texture("s_sgi_panels", SGI_TEX_PANELS);
		C.r_dx10Texture("s_sgi_nodes", SGI_TEX_NODES);
		C.r_dx10Texture("s_sgi_entry_pieces", SGI_TEX_ENTRY_PIECES);
		C.r_dx10Texture("s_sgi_pieces", SGI_TEX_PIECES);
		C.r_dx10Texture("s_sgi_colour_blocks", SGI_TEX_COLOUR_BLOCKS);
		C.r_dx10Texture("s_sgi_colour_masks", SGI_TEX_COLOUR_MASKS);
		C.r_dx10Texture("s_sgi_colour_entries", SGI_TEX_COLOUR_ENTRIES);
	}

	void bind_env(CBlender_Compile& C)
	{
		C.r_dx10Texture("s_sgi_env0", r2_T_envs0);
		C.r_dx10Texture("s_sgi_env1", r2_T_envs1);
		C.r_dx10Sampler("smp_rtlinear");
	}
}

void sgi_bind_combine(CBlender_Compile& C)
{
	C.r_dx10Texture("s_sgi_depth", SGI_TEX_DEPTH);
	C.r_dx10Texture("s_sgi_half0", SGI_RT_HALF0);
	C.r_dx10Texture("s_sgi_half1", SGI_RT_HALF1);
	C.r_dx10Texture("s_sgi_half2", SGI_RT_HALF2);
	C.r_dx10Texture("s_sgi_half3", SGI_RT_HALF3);
	C.r_dx10Texture("s_sgi_indoor", SGI_RT_INDOOR);
	C.r_dx10Texture("s_sgi_collapsed", SGI_RT_COLLAPSED);
	C.r_dx10Texture("s_sgi_objects", SGI_TEX_OBJECTS);
	C.r_dx10Texture("s_sgi_object_tiles", SGI_TEX_OBJECT_TILES);
	C.r_dx10Texture("s_sgi_blocks", SGI_TEX_BLOCKS);
	C.r_dx10Texture("s_sgi_block_bricks", SGI_TEX_BLOCK_BRICKS);
	C.r_dx10Texture("s_sgi_points", SGI_TEX_POINTS);
	C.r_dx10Texture("s_sgi_samples", SGI_TEX_SAMPLES);
	C.r_dx10Texture("s_sgi_lines", SGI_TEX_LINES);
	C.r_dx10Texture("s_sgi_panel_of", SGI_TEX_PANEL_OF);
	C.r_dx10Texture("s_sgi_panels", SGI_TEX_PANELS);
	C.r_dx10Texture("s_sgi_nodes", SGI_TEX_NODES);
	C.r_dx10Texture("s_sgi_entry_pieces", SGI_TEX_ENTRY_PIECES);
	C.r_dx10Texture("s_sgi_pieces", SGI_TEX_PIECES);
	C.r_dx10Texture("s_sgi_env0", r2_T_envs0);
	C.r_dx10Texture("s_sgi_env1", r2_T_envs1);
	C.r_dx10Texture("s_sgi_colour_blocks", SGI_TEX_COLOUR_BLOCKS);
	C.r_dx10Texture("s_sgi_colour_masks", SGI_TEX_COLOUR_MASKS);
	C.r_dx10Texture("s_sgi_colour_entries", SGI_TEX_COLOUR_ENTRIES);
}

void CBlender_sgi::Compile(CBlender_Compile& C)
{
	IBlender::Compile(C);

	switch (C.iElement)
	{
	case SGI_E_DEBUG:
		C.r_Pass("stub_screen_space", "sgi_bake_debug", FALSE, FALSE, FALSE);
		bind_lookup(C);
		C.r_dx10Texture("s_sgi_half0", SGI_RT_HALF0);
		C.r_dx10Texture("s_sgi_half1", SGI_RT_HALF1);
		C.r_dx10Texture("s_sgi_half2", SGI_RT_HALF2);
		C.r_dx10Texture("s_sgi_half3", SGI_RT_HALF3);
		C.r_dx10Texture("s_sgi_objects", SGI_TEX_OBJECTS);
		C.r_dx10Texture("s_sgi_object_tiles", SGI_TEX_OBJECT_TILES);
		bind_env(C);
		break;
	case SGI_E_DEBUG_SHOW:
		C.r_Pass("stub_screen_space", "sgi_debug_show", FALSE, FALSE, FALSE);
		C.r_dx10Texture("s_sgi_debug", SGI_RT_DEBUG);
		break;
	case SGI_E_MARK:
		C.r_Pass("stub_screen_space", "sgi_mark", FALSE, FALSE, FALSE);
		break;
	case SGI_E_SKY_UP:
		C.r_Pass("stub_screen_space", "sgi_sky_up", FALSE, FALSE, FALSE);
		bind_env(C);
		break;
	case SGI_E_LOOKUP:
		C.r_Pass("stub_screen_space", "sgi_lookup_half", FALSE, FALSE, FALSE);
		bind_lookup(C);
		break;
	case SGI_E_MARK_TRIS:
		C.r_Pass("sgi_mark_tris", "sgi_mark_tris", FALSE, FALSE, FALSE);
		C.r_dx10Texture("s_sgi_depth", SGI_TEX_DEPTH);
		break;
	default:
		return;
	}
	C.r_End();
}
