#pragma once

#define SGI_TEX_DEPTH "$user$sgi_depth" // the base depth buffer, R24_UNORM_X8 view
#define SGI_RT_DEBUG "$user$sgi_debug"
// phase_sgi_mark: 1 where a static mesh of an indoor sector was drawn; 0.5 where a dynamic object lit by surface GI
// was, SGI_MARK_VERTEX where a mesh lit per vertex was; SGI_MARK_TEXEL where an sgi_texel mesh was while
// CSgi::OutdoorOn, SGI_MARK_TREE_BAKED where a tree flagged sgi_tree was while CSgi::TreesOn or a detail object lit
// from the bake was while CSgi::DetailsOn, SGI_MARK_COLLAPSED where its triangles on collapsed lightmap charts were
// (CSgi::CollapsedDraws); SGI_MARK_HUD / SGI_MARK_HUD_DYNAMIC where the HUD was; with categories (r__sgi_debug 16)
// elsewhere SGI_MARK_* by what was drawn; else 0
#define SGI_RT_INDOOR "$user$sgi_indoor"
#define SGI_RT_COLLAPSED "$user$sgi_collapsed" // phase_sgi_mark: the hemi of SGI_MARK_COLLAPSED pixels; elsewhere stale
#define SGI_RT_SKY_UP "$user$sgi_sky_up" // 1x1: sgi_sky_up() for the CPU (CSgi::ReadSkyUp)
// Half width and height: the lookup per 2x2 pixel block (sgi_half.h)
#define SGI_RT_HALF0 "$user$sgi_half0"
#define SGI_RT_HALF1 "$user$sgi_half1"
#define SGI_RT_HALF2 "$user$sgi_half2"
#define SGI_RT_HALF3 "$user$sgi_half3"
// The G-buffer pass writes 0x01 | one SGI_STENCIL_* value; phase_sgi_mark turns each into its mask value (sgi_lookup.h,
// sgi_bake_debug.ps mode 16) and clears SGI_STENCIL. TEXEL while CSgi::OutdoorOn; TREE for trees flagged sgi_tree while
// CSgi::TreesOn; GRASS for detail objects lit from the bake while CSgi::DetailsOn; TREE (every tree), LOD, GRASS (every
// detail object) and OBJECT while categories are marked, where geometry with no value is the outdoor sector's static
// meshes (SGI_MARK_STATIC).
#define SGI_STENCIL 0x1E
#define SGI_STENCIL_INDOOR 0x02 // static mesh of an indoor sector
#define SGI_STENCIL_DYNAMIC 0x04 // dynamic object or HUD item lit by surface GI
#define SGI_STENCIL_TEXEL 0x06 // static mesh of the outdoor sector whose hemi surface GI patches (sgi_texel)
#define SGI_STENCIL_TREE 0x08
#define SGI_STENCIL_LOD 0x0A // far trees' impostors
#define SGI_STENCIL_GRASS 0x0C
#define SGI_STENCIL_OBJECT 0x0E // dynamic object not lit by surface GI
#define SGI_STENCIL_VERTEX 0x10 // static mesh lit per vertex by surface GI
#define SGI_MARK_TEXEL .225f
#define SGI_MARK_TREE_BAKED .2375f // its hemi is the baked one already, its ambient as SGI_MARK_TEXEL's, no lattice zone
#define SGI_MARK_COLLAPSED .875f // its hemi is SGI_RT_COLLAPSED's, its ambient as SGI_MARK_TEXEL's
#define SGI_HUD_DEPTH .02f // the HUD is drawn in the depth range [0, SGI_HUD_DEPTH] (CRender::rmNear)
#define SGI_MARK_HUD .78f // HUD pixels of a player not lit by surface GI
#define SGI_MARK_HUD_DYNAMIC .625f // HUD pixels of a player lit by surface GI; within the 0.5 mark's range (sgi_dynamic)
#define SGI_MARK_VERTEX .375f // within the 0.5 mark's range (sgi_dynamic); only these take the lattice's bounce
#define SGI_BOXES 16 // baked boxes the shaders test SGI_MARK_TEXEL pixels against (sgi_lookup.h)
#define SGI_MARK_STATIC .2f
#define SGI_MARK_TREE .15f
#define SGI_MARK_LOD .125f
#define SGI_MARK_GRASS .1f
#define SGI_MARK_OBJECT .05f
// Per frame, the objects drawn with SGI_STENCIL_DYNAMIC or SGI_STENCIL_VERTEX (CSgi::AddObject), SGI_OBJECT_TEXELS
// texels each: the box's centre, then its three half axes (w unused), then per hemi cube face (+x, +y, +z, -x, -y, -z)
// its hemi, its sun share and the r and b of its colour (sgi_combine's tint, luminance 1), then per face the bounced
// light of dynamic lights (rgb). Entry 0: the view entity's values, for the HUD and for marked pixels in no box.
#define SGI_TEX_OBJECTS "$user$sgi_objects"
#define SGI_OBJECTS 256
#define SGI_OBJECT_TEXELS 16
// Per SGI_TILE x SGI_TILE pixel screen tile, one R32G32B32A32_UINT texel: byte 0 the number of entries whose box can
// hold its pixels, SGI_TILE_ALL when more than SGI_TILE_SLOTS (all are tested); bytes 1.. their indices
// (CSgi::UploadObjectTiles).
#define SGI_TEX_OBJECT_TILES "$user$sgi_object_tiles"
#define SGI_TILE 64
#define SGI_TILE_SLOTS 15
#define SGI_TILE_ALL 255
#define SGI_OBJECT_MARGIN 0.05f // metres around an object's box (sgi_lookup.h)
#define SGI_TEX_BLOCKS "$user$sgi_blocks"
#define SGI_TEX_BLOCK_BRICKS "$user$sgi_block_bricks"
#define SGI_TEX_POINTS "$user$sgi_points"
#define SGI_TEX_SAMPLES "$user$sgi_samples"
#define SGI_TEX_LIGHT "$user$sgi_light"
#define SGI_TEX_SUN "$user$sgi_sun"
#define SGI_TEX_LINES "$user$sgi_lines"
// The light transfer: per sample texel its panel + 1; per panel two texels (nodes; column and group); per node the
// bounced light of dynamic lights; per colour grid entry its outdoor pieces; per piece two texels (CSgi::UploadBounce).
#define SGI_TEX_PANEL_OF "$user$sgi_panel_of"
#define SGI_TEX_PANELS "$user$sgi_panels"
#define SGI_TEX_NODES "$user$sgi_nodes"
#define SGI_TEX_ENTRY_PIECES "$user$sgi_entry_pieces"
#define SGI_TEX_PIECES "$user$sgi_pieces"
#define SGI_TEX_COLOUR_BLOCKS "$user$sgi_colour_blocks"
#define SGI_TEX_COLOUR_MASKS "$user$sgi_colour_masks"
#define SGI_TEX_COLOUR_ENTRIES "$user$sgi_colour_entries"

// The elements of CBlender_sgi: s_sgi->E[...], at most 6 (Shader::E).
enum
{
	SGI_E_DEBUG, // sgi_bake_debug.ps
	SGI_E_DEBUG_SHOW, // sgi_debug_show.ps
	SGI_E_MARK, // sgi_mark.ps
	SGI_E_SKY_UP, // sgi_sky_up.ps
	SGI_E_LOOKUP, // sgi_lookup_half.ps
	SGI_E_MARK_TRIS, // sgi_mark_tris.vs, sgi_mark_tris.ps
};

// The SGI binds of the two combine_1 blenders.
void sgi_bind_combine(CBlender_Compile& C);

class CBlender_sgi : public IBlender
{
public:
	virtual LPCSTR getComment() { return "INTERNAL: surface GI"; }
	virtual BOOL canBeDetailed() { return FALSE; }
	virtual BOOL canBeLMAPped() { return FALSE; }

	virtual void Compile(CBlender_Compile& C);

	CBlender_sgi();
	virtual ~CBlender_sgi();
};
