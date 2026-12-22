#pragma once

#include "sgi_format.h"
#include "sgi_geometry.h"
#include "../xrRender/LightTrack.h"

#include <unordered_map>

class dxRender_Visual;

// Surface GI: per-surface samples baked offline into levels\<level>\level.sgi and the files beside it
// (sgi::FileName).
class CSgi
{
public:
	// Texture row width shared with shaders/r3/sgi_lookup.h.
	static const u32 ROW = 4096;

	CSgi();

	void OnLevelLoad();
	void OnLevelUnload();
	void OnFrame();
	// Renderer shutdown: drops the texture references while the resource manager still exists.
	void OnDestroy();

	// Baked data is on the GPU.
	bool Ready() const { return m_gpu_ready; }
	// Shader constants for sgi_debug, sgi_lookup_half and sgi_combine; call after set_Element.
	void SetPassConstants() const;

	// Dynamic objects, main thread.
	// Their hemi cube follows the baked light now: data uploaded, r__sgi and r__sgi_dynamic on, the sky brightness read back.
	bool DynamicOn() const;
	// The point lies in a baked box, in any sector (in an indoor one only under r__sgi_dynamic_outdoor 0).
	bool DynamicBaked(IRender_Sector* sector, const Fvector& p) const;
	// The point lies in a baked box of level.sgi.
	bool InBakedBox(const Fvector& p) const;
	// Index of the sector holding p, as cform triangles store it; u16(-1) when none is found.
	u16 SectorAt(const Fvector& p) const;
	// Direction i of the lt_sgi_dirs set.
	const Fvector& DynamicDir(u32 i) const;
	// A point of direction i's cell (the cap of its solid angle), uniform over it, picked by seed.
	Fvector DynamicJitter(u32 i, u32 seed) const;
	// The one-sample cell (n 1) of the ray r traced along dir.
	void SampleCell(const SgiRay& r, const Fvector& dir, SgiCell& cell) const;
	// The k-th nearest direction to direction i (k below lt_sgi_neighbours).
	u32 DynamicNeighbour(u32 i, u32 k) const;
	// The parts of the portals of a sector (as SectorAt gives it) the light through its openings is sampled over:
	// lt_sgi_openings at most, none outdoors.
	u32 Openings(u16 sector) const;
	// Part j of them seen from p: the direction to its centre, its solid angle in grid rays (4 pi / lt_sgi_dirs each)
	// and its portal, numbered among the sector's sampled ones.
	void OpeningPart(u16 sector, u32 j, const Fvector& p, Fvector& dir, float& weight, u32& portal) const;
	// The sampled portal of the sector the ray r from p along dir leaves it through before its hit; u16(-1) for none.
	u16 OpeningPortal(u16 sector, const Fvector& p, const Fvector& dir, const SgiRay& r) const;
	// One ray from the point.
	void TraceRay(const Fvector& from, const Fvector& dir, SgiRay& ray, bool shadow = true) const;
	// Refines due's cell of the rays (along the lt_sgi_dirs) from the point in the sector into out (due copied into
	// it, stale cleared), on top of the rays out holds, tracing at most more rays. The cell is the cap of its solid
	// angle on its tangent plane, sampled on a grid; each point takes the share of it the cform triangles hit by the
	// cell's rays and its neighbours' cover, nearest first. What is left behind a known triangle as seen from every
	// light point (the cell's traced rays bringing light) is taken as dark, the rest goes to the nearest traced ray of
	// the cell. Rays go to the unknown point farthest from the traced ones until the share it may overstate is within
	// DYN_REFINE_SWAY of each face due names.
	void RefineCell(const Fvector& from, u16 sector, const SgiRay* rays, const SgiDue& due, SgiRefined& out,
	                u32 more) const;
	// Ray k of the refined cell c of rays (SgiRefined::share).
	const SgiRay& RefinedRay(const SgiRay* rays, const SgiRefined& c, u32 k) const;
	// The sectors whose hits count as the probe's own, and by how much: its sector fully, those beyond its portals by
	// 1 - (distance to the portal) / the band around portals (OwnSectors).
	struct Own
	{
		u16 sector; // u16(-1): every sector
		bool outdoor; // the probe is outdoors (or in no known sector): hits bring the sun falling on them
		u32 count;
		u16 sectors[8];
		float weights[8];

		float Of(u16 s) const
		{
			if (sector == u16(-1) || s == sector)
				return 1.f;
			for (u32 k = 0; k < count; ++k)
				if (sectors[k] == s)
					return weights[k];
			return 0.f;
		}
	};
	Own OwnSectors(u16 sector, const Fvector& p) const;
	// Where the sun through a part of a sector's portals lands (Patches): the part's corners along the sun direction, on
	// one plane facing the sun; that plane's normal, the albedo there and the cosine the sun strikes it with.
	struct SunPatch
	{
		bool valid;
		Fvector v[3];
		Fvector n;
		Fvector albedo;
		float rho;
		float cos;
	};
	// Per part of the sector's Openings its sun patch for the sun now, rebuilt as the sun moves; null without parts.
	const SunPatch* Patches(u16 sector) const;
	// Nothing blocks the patch's centre from p.
	bool PatchSeen(const Fvector& p, const SunPatch& patch) const;
	// Changes whenever Openings' parts are split anew.
	u32 OpeningsVersion() const { return m_openings_version; }
	// The sun as GatherRay takes it: SunBounceWeight, SunHours and ToSun (zero without a sun).
	struct GatherSun
	{
		float weight;
		u32 h0, h1;
		float w0, w1;
		Fvector to_sun;
	};
	GatherSun SunForGather() const;
	// Adds the ray r traced along dir to the sums g, as weight rays: what it brings, and for a hit on baked light in
	// own's sectors near the object of the radius (NearReceived) the light received there.
	void GatherRay(SgiGather& g, const SgiRay& r, const Fvector& dir, const Own& own, const GatherSun& sun, float weight,
	               float radius) const;
	// GatherRay of a cell of direction dir: what its samples bring on average, the received light of its latest ray r.
	void GatherCell(SgiGather& g, const SgiCell& cell, const SgiRay& r, const Fvector& dir, const Own& own,
	                const GatherSun& sun, float weight, float radius) const;
	// The hemi cube (CROS_impl::CubeFaces order) of the sums g and its faces' tint; false when no summed ray hit baked
	// light. A face blends the near received light by its support (its weight over DYN_NEAR_SUPPORT) with what its
	// rays bring. local: LocalFaces of the object, which win where found. face_V: per face its V, -1 where a local
	// face wins; face_near: per face the near received light's share of it.
	bool GatherCube(const SgiGather& g, const SgiRay* local, float* cube, SgiTint& tint, float* face_V = nullptr,
	                float* face_near = nullptr) const;
	// GatherCube of rays along the lt_sgi_dirs from the probe at from in the sector, each gathered once, or with cells
	// of their means (the rays the cells' latest); radius: the object's (NearReceived). Bit j of traced: openings[j]
	// is traced, of patch_traced and patch_seen: part j's patch was looked at and seen. A portal's light comes from its
	// parts once all are traced, as far as they are finer than the directions, and from the directions through it
	// otherwise. Indoors the sun falling on surfaces comes from the sun patches. A refined cell of one sample takes its
	// rays by their shares. due: the cells of one sample due for refining, refined ones too by their own ray, highest
	// sway first, lt_sgi_refined at most. priority: per cell how much one more sample lowers a face's relative error
	// at most.
	bool DynamicCube(const Fvector& from, u16 sector, const SgiRay* rays, const SgiCell* cells, float radius,
	                 const SgiRay* openings, u64 traced, u64 patch_traced, u64 patch_seen, const SgiRefined* refined,
	                 u32 refined_count, const SgiRay* local, float* cube, SgiTint& tint,
	                 xr_vector<SgiDue>* due = nullptr, float* priority = nullptr) const;
	// Per hemi cube face: the mean of the baked samples, texels and vertices facing that way whose planes lie nearest
	// the side of the object's box (box in xform) that way, within 0.1 m; kind MATCHED where found, ESCAPE elsewhere.
	// dist: that plane's gap.
	void LocalFaces(const Fmatrix& xform, const Fbox& box, SgiRay* faces) const;
	// The per-frame object table (SGI_TEX_OBJECTS), main viewport G-buffer pass: cleared, filled by the draws that mark
	// SGI_STENCIL_DYNAMIC or SGI_STENCIL_VERTEX, uploaded before phase_sgi_mark.
	void BeginObjects();
	// An object or mesh whose pixels are to be marked: its box (box in xform), and per hemi cube face its hemi (the
	// weight of its tint where a normal sees several faces) and tint, or one sun share and chroma for all. False when
	// the table is full: the caller draws it unmarked.
	// bounce: per face the bounced light of dynamic lights (BounceCube), or null for none.
	bool AddObject(const Fmatrix& xform, const Fbox& box, const float* hemi, const SgiTint& tint,
	               const Fvector* bounce = nullptr);
	bool AddObject(const Fmatrix& xform, const Fbox& box, float sun_share, const Fvector& colour);
	// Entry 0: the view entity's values (the HUD's).
	void SetViewObject(const float* hemi, const SgiTint& tint, const Fvector* bounce);
	// Per hemi cube face: the bounced light of dynamic lights the rays (along the lt_sgi_dirs) bring: the radiosity
	// of the panels they hit, from the lights' direct light and from the bounce the panels receive.
	void BounceCube(const SgiRay* rays, Fvector* cube) const;
	void UploadObjects();
	// After the 1x1 draw of sgi_sky_up into source: copies it for a later frame and reads an earlier copy.
	void ReadSkyUp(ID3DTexture2D* source);

	// Vertex-lit indoor visuals: their vertex hemi holds the baked light now.
	bool VertexOn() const { return m_vertex_on; }
	// Outdoor surfaces: the patched lightmap copies are bound or the outdoor vertices hold the baked
	// light, so sgi_texel meshes carry the baked hemi in the baked boxes and take the ambient rule there.
	bool OutdoorOn() const { return m_texel_on || m_vertex_outdoor_on; }
	// Tree-type visuals flagged sgi_tree take their hemi scale and bias from the bake and the ambient rule of outdoor
	// baked surfaces.
	bool TreesOn() const { return m_tree_on; }
	// Detail objects of the detail cache take the baked hemi of the surface under them (SlotItem::sgi).
	bool DetailsOn() const { return m_details_on; }
	// r__sgi_sun_bounce and r__sgi_ambient as they apply; both 0 under r__sgi_bounce 0.
	float SunBounce() const { return ps_r__sgi_bounce ? ps_r__sgi_sun_bounce : 0.f; }
	float AmbientCut() const { return ps_r__sgi_bounce ? ps_r__sgi_ambient : 0.f; }
	// The luminance of combine_1's L_ambient now.
	static float AmbientLum();
	// The baked hemi is HemiScale() * sgi::Encode(V, r__sgi_anchor, r__sgi_gamma), through sgi::Shoulder.
	static float HemiScale() { return ps_r__sgi_hemi_scale; }
	// Share of L_ambient kept per unit encoded sky visibility, capped at 1: all of it from r__sgi_ambient_open up.
	static float AmbientScale();

	// The renderer can run surface GI (no MSAA, the sgi shader created, its shader files present); false with a "!" line.
	static bool RendererReady();
	// While a level loads: its vertex buffers are created writable for UpdateSurfaces (the renderer can run surface GI;
	// a bake can attach data to any level). Logs nothing.
	static bool WritableBuffers();
	// Opens level and level.geom; false with a "!" line.
	static bool OpenLevelFiles(IReader*& level, IReader*& geom);
	// The hour of the drawn sun, 0..24: where on the 24-hour path of the sun table the environment's sun direction lies
	// (so the weather editor's sun_time counts), else the game time.
	float SunHour() const;
	// Where the loaded level differs from m_data: the geometry cells in its baked boxes against the bake's, and the
	// vertex ranges and collapsed chart meshes the load matched to no visual and no bake has covered since.
	void Changes(xr_vector<sgi::Change>& out);
	// m_data's outdoor scene records given the change of m_data.shade at their points, and its indoor ones that of
	// m_data.shade_indoor when the scene lit them without the trees (on), or back to the scene's own light (off: m_data
	// read again by LoadData). Bakes run with it off: their frozen data and a saved level.sgi hold the scene's light
	// alone.
	void SetShade(bool on);
	// For the bake (sgi_bake_runtime.cpp, sgi_bake_status.cpp).
	// r__sgi_status.
	void CmdStatus();
	// Logs the light under the crosshair, or under the screen pixel args "x y": a static surface's baked light, or a
	// movable object's state and cube.
	void CmdPick(LPCSTR args);
	// Logs the cube of a full ring traced now from the camera, as the player's light in first person.
	void CmdPlayer();
	// Logs the lights whose bounce is tracked and UpdateBounce's cost since the last call (sgi_bake_bounce.cpp).
	void LogBounce(const Fvector& ahead);
	// The cell (in cells) and axis of a colour grid entry; false for none.
	bool ColourEntryCell(u32 entry, Ivector3& cell, u32& axis) const;
	// A panel as a lattice panel is kept. An outdoor one's is made of its piece: the group its axis, the point found
	// on the collision geometry under one of the piece's squares.
	sgi::TransferPanel BouncePanel(u32 panel) const;
	// The panels whose point is within radius of centre.
	void BouncePanelsNear(const Fvector& centre, float radius, xr_vector<u32>& panels) const;
	// "[radius] [panels] [paths] [x y z]": the bounce shown at the panels near x y z (the eye) against the tracked
	// lights' bounce path traced over the collision geometry; logs the totals, the spread and the worst panels.
	void CheckBounce(LPCSTR args);
	// The lt_sgi_dirs directions from the point in the sector, rays[i] along direction i, the Openings parts,
	// openings[j] to part j, and bit j of patch_seen: PatchSeen of part j's patch.
	void TraceDynamic(const Fvector& from, u16 sector, SgiRay* rays, SgiRay* openings, u64& patch_seen) const;
	// What level.sgi holds for the loaded level.
	const sgi::Data& Loaded() const { return m_data; }
	// Takes the loaded data away, back to vanilla lighting; Attach puts data in its place and uploads it.
	sgi::Data Detach();
	void Attach(sgi::Data&& data);
	// After a bake's boxes were merged into m_data.
	void OnBakeMerged(const xr_vector<sgi::BrickRange>& boxes);
	// SetShade as the records on the GPU were uploaded.
	void RestoreShade() { SetShade(m_shade_uploaded); }
	// SetShade(false) before a bake, the reloaded files uploaded.
	void ShadeOff();
	// The load's loaded tree-type visuals lit from a baked placement of another tree, and those without baked light
	// (none without a trees file).
	void TreeChanges(u32& differ, u32& unlit) const
	{
		differ = m_tree_differ;
		unlit = m_tree_unlit;
	}
	// An opening bake's result in the place of m_data.openings, mapped to the loaded portals.
	void SetOpenings(xr_vector<sgi::OpeningLight>&& openings, const sgi::Provenance& part);
	// Logs the texels of a hemi lightmap around (x, y) as bound now: written value, and for baked texels vanilla's and
	// the share of the baked value.
	void LogTexels(const shared_str& map, u32 x, u32 y) const;
	// Logs the bins in m_data.trees of a visual of the level file's list at the current sun, the scale and bias it is
	// drawn with, and that line at hemi byte hemi (/ 255).
	void LogTree(u32 visual, float hemi) const;

	// m_data.collapsed as draws into the mask (phase_sgi_mark), meshes packed while a draw spans at most 65536 vertices,
	// all in CollapsedGeom: position (world), a word whose two high bytes the surface passes keep at the vertex's baked
	// hemi and low byte at its sun share (sgi_surface.cs), and its baked colour (sgi::VertexLight::colour).
	struct CollapsedDraw
	{
		u32 base; // base vertex
		u32 vertices;
		u32 first; // first index
		u32 tris;
	};
	const ref_geom& CollapsedGeom() const { return m_collapsed_geom; }
	const xr_vector<CollapsedDraw>& CollapsedDraws() const { return m_collapsed_draws; }

	// A patch file merged into m_data.
	struct Patch
	{
		xr_string file; // in the level folder
		xr_vector<sgi::BrickRange> boxes; // those merged
	};
	const xr_vector<Patch>& Patches() const { return m_patches; }
	// After a whole-level bake took m_data's place.
	void ClearPatches()
	{
		m_patches.clear();
		m_session_files.clear();
	}
	// A file a bake wrote outside the level folder: LoadData reads it in the place of the level folder's of that name,
	// a patch after those, until the next level load.
	void OnSessionFile(LPCSTR path);
	// After a box bake wrote the patch file with these boxes.
	void OnPatchSaved(const xr_string& file, const xr_vector<sgi::BrickRange>& boxes);
	// 8 hex digits of a hash of the loaded level's geometry cells (GeometryCells): its patch files' default tag.
	xr_string GeometryTag();
	// On an instance that is never drawn, with no level loaded: m_data from the files of the level folder $level$
	// names but the transfer file, matched as at its load; indoor: per visual of the level file, 1 in a sector other than the outdoor one;
	// shaders: the level file's shader table. Nothing goes to the GPU; Detach, Attach and SetOpenings only move data.
	bool LoadFromFiles(const xr_vector<u8>& indoor, const xr_vector<ref_shader>& shaders);

private:
	// m_data's members of kind from the level's file of it; false when absent or not loaded (a "!" line then).
	bool LoadFile(u32 kind);
	// m_data from the level's files, without the tree shade, matched to the loaded level; false, m_data empty, without
	// a usable level.sgi.
	bool LoadData();
	// A "!" line per loaded trees or openings file baked on another scene bake than the loaded one.
	void ReportStale() const;
	// Sets dxRender_Visual::sgi_indoor on the static meshes of every sector but the outdoor one (the largest, as the
	// bake takes it).
	void MarkIndoorVisuals();
	// m_openings of the loaded sectors.
	void BuildOpenings();
	// SectorOpenings::light of every sector from m_data.openings, then SplitOpenings.
	void MapOpeningLight();
	// SectorOpenings::parts: each sector's lt_sgi_openings shared out over its portals by area times expected brightness.
	void SplitOpenings();
	// The light a sector's sampled portal p is expected to bring along its normal: its baked light at a clear noon's
	// sun weight over the day, or a guess for an outdoor or an indoor one.
	float OpeningBrightness(u32 sector, u32 p) const;
	// What a cell brings for the sun at the gather, per unit weight: in all (V, its bounced and falling sun S, RGB C);
	// the sun falling on hits in that (sun_V, sun_C); the lit hits' part (lit_V, lit_S, lit_C); its shares.
	struct SgiLight
	{
		float V, S, sun_V, lit_V, lit_S;
		Fvector C, sun_C, lit_C;
		float lit, unknown;
	};
	SgiLight CellLight(const SgiCell& c, const GatherSun& sun) const;
	// The one-sample cell of the ray r traced along dir, without its value (m1, m2).
	void CellOf(const SgiRay& r, const Fvector& dir, SgiCell& c) const;
	// Light per unit weight of L as a face sums it: without the sun falling on hits unless outdoors.
	static float LightValue(const SgiLight& L, const Own& own) { return L.V - (own.outdoor ? 0.f : L.sun_V); }
	// Adds what L brings along dir to g, as weight rays.
	void GatherLight(SgiGather& g, const SgiLight& L, const Fvector& dir, const Own& own, float weight) const;
	// Adds the light the hit of r receives to the near received sums of the faces it faces, as weight rays, faded out
	// from DYN_NEAR_START to DYN_NEAR_END metres beyond the object's radius; returns the fade (0 for r not on baked
	// light in own's sectors).
	float NearReceived(SgiGather& g, const SgiRay& r, const Own& own, const GatherSun& sun, float weight,
	                   float radius) const;
	// Adds the baked light o brings along dir (from the probe towards a part of its portal) to g as GatherRay adds a
	// ray's, as weight rays.
	void GatherOpening(SgiGather& g, const sgi::OpeningLight& o, const Fvector& dir, const GatherSun& sun,
	                   float weight) const;
	// Adds the sun the patch reflects towards from to g, by its solid angle times weight, on top of what the rays
	// bring that way.
	void GatherPatch(SgiGather& g, const SunPatch& patch, const Fvector& from, const GatherSun& sun,
	                 float weight) const;
	// Ties m_data to the loaded level (sgi_geometry.h, sgi_match.cpp), after MarkIndoorVisuals: vertex ranges and
	// collapsed chart meshes to the visuals carrying their keys; texel maps whose key differs from the level's moved to
	// the texels whose outdoor surface lies at their baked points. What matches nothing leaves m_data, its places
	// logged. False with a "!" line when the level files cannot be read.
	bool MatchLevel();
	// m_level_cells from the level files; false with a "!" line.
	bool ReadLevelCells();
	// m_brick_index and m_point_first from m_data.
	void BuildCpuIndex();
	// The baked samples at a point of the cform with normal n, picked per lattice corner as the bake picks them at a
	// hit but with the cform's plane tolerance; fills the light of a MATCHED ray; false without a match.
	bool LookupHit(const Fvector& q, const Fvector& n, SgiRay& ray) const;
	// Nearest cform hit within range that is not see-through; false when the ray leaves. backs: triangles facing
	// away from the ray's start are passed, as a light's shadow map does not draw them.
	bool TraceCform(const Fvector& from, const Fvector& dir, float range, u32& tri, float& t, bool backs = false) const;
	// The point index: baked texel points, baked vertices (m_point_vertices) and the vertices of the collapsed chart
	// meshes by cell, for hits on surfaces without lattice samples. Built by Upload after the vertex patches.
	void BuildPointIndex();
	void ReleasePointIndex();
	// The collapsed chart mesh and vertex of a point of the index; false for a texel or a vertex-lit visual's vertex.
	bool PointCollapsed(u32 ref, u32& mesh, u32& index) const;
	// Position and normal of a point of the index.
	void PointAt(u32 ref, Fvector& p, Fvector& n) const;
	// Its baked light: sky visibility, bounced sun per stored hour, chromas of both (a texel's from the colour grid).
	void PointLight(u32 ref, const Fvector& p, const Fvector& n, float& sky, float* sun, Fvector& sky_colour,
	                Fvector& sun_colour) const;
	// fn(ref, position, normal) for the points of the index inside box.
	template <class Fn>
	void VisitPoints(const Fbox& box, Fn&& fn) const;
	// The baked points at a point of the cform with normal n, as LookupHit; fills the light of a POINTS ray.
	bool LookupPoints(const Fvector& q, const Fvector& n, SgiRay& ray) const;
	// level.sgi's fallback albedo (shader space) as linear reflectance.
	float FallbackAlbedo() const;
	// What a surface at p facing n reflects, linear RGB: the colour grid's albedo there (as ColourBounce weighs its
	// entries), else FallbackAlbedo.
	Fvector AlbedoAt(const Fvector& p, const Fvector& n) const;
	// The canopy grid's sky transmission at p towards the upward direction d, trilinear over the cells that have an
	// entry; 1 without any.
	float SkyPass(const Fvector& p, const Fvector& d) const;
	// m_canopy_index and m_canopy_first from m_data.canopy.
	void BuildCanopyIndex();
	// m_colour_index and m_colour_first from m_data.colour.
	void BuildColourIndex();
	// The colour grid's entry of cell c (in cells) and axis, null when none.
	const sgi::ColourEntry* ColourEntryAt(const Ivector3& c, u32 axis) const;
	// fn(entry index, weight) for the colour grid's entries around p on a surface facing n, as sgi_colour_bounce weighs
	// them: trilinear over the cell centres, the axes facing n by n^2.
	template <class Fn>
	void VisitColour(const Fvector& p, const Fvector& n, Fn&& fn) const;
	// The colour grid's bounced light at p on a surface facing n, as sgi_colour_bounce: the chromas of the bounced sky
	// and sun light and the bounced sky's visibility; false where no cell is baked.
	bool ColourBounce(const Fvector& p, const Fvector& n, Fvector& sky, Fvector& sun, float& Vb) const;
	// The entries of each screen tile whose box can hold its pixels (SGI_TEX_OBJECT_TILES); called by UploadObjects.
	void UploadObjectTiles();
	// Direction towards the sun, false without one.
	bool ToSun(Fvector& to_sun) const;
	// The hours where the sun path a file of kind was baked for and the environment's differ beyond tolerance, as
	// "08:00 4.7, ..." (degrees); empty when they agree, the file is not loaded or recorded none.
	xr_string SunPathDeviation(u32 kind) const;
	// SunHour as the two neighbouring stored sun hours and their weights (sgi::SunHours).
	void SunHours(u32& h0, u32& h1, float& w0, float& w1) const;
	// Weight of the baked sun bounce in the sky visibility, as sgi_visibility: 0 without a sun or before sky_up is read.
	float SunBounceWeight() const;
	// Sun bounce per unit sky visibility, before the division by BounceSky; 0 without a sun.
	float SunBounceScale() const;
	// The light open ground gets per unit HemiScale (sky_up and L_ambient over HemiScale), which the sun bounce is a
	// share of.
	float BounceSky() const;
	// HemiRaw(V) through sgi::Shoulder at r__sgi_hemi_knee.
	float Hemi(float V) const;
	// HemiScale() * sgi::Encode(V, r__sgi_anchor, r__sgi_gamma), before the shoulder.
	float HemiRaw(float V) const;
	// The samples at lattice point l: false when its brick is not baked.
	bool PointSamples(const Ivector3& l, const sgi::Brick*& brick, u32& first, u32& count) const;
	// Surface passes. The vertex ranges of m_data.vertices whose level vertex buffer
	// the GPU can write, their records on the GPU and per-visual hourly sums; flags their visuals sgi_vertex, the
	// outdoor ones sgi_texel. Then the collapsed chart meshes (BuildCollapsedMeshes). Plane indices from 0.
	void BuildVertexPatches();
	// m_data.collapsed into m_collapsed_*: their vertex and index buffers, draws of up to 65536 vertices, their records
	// appended to records (outdoor, writing the hemi byte of the mesh's vertex buffer) and a job; false when a buffer
	// cannot be made.
	bool BuildCollapsedMeshes(xr_vector<u32>& records);
	// Back to vanilla hemi (when written), GPU records and collapsed meshes released, flags cleared.
	void ReleaseVertexPatches();
	// The placements of m_data.trees whose visual is loaded as a tree-type visual; the level vertex buffers of
	// m_tree_models.
	void BuildTreePatches();
	// Their visuals back to vanilla hemi scale and bias, m_tree_models' vertex buffers back to vanilla bytes.
	void ReleaseTreePatches();
	// The vertex ranges of m_tree_models with their model sky Encode'd at r__sgi_anchor and r__sgi_gamma (model) or
	// vanilla's bytes, when not so already.
	void WriteTreeModels(bool model);
	// Per frame. Every VERTEX_PERIOD_MS, or when it turns on, takes the current sun and starts a cycle refitting
	// TREES_PER_FRAME placements a frame (FitTree); off: the visuals back to vanilla.
	void UpdateTrees();
	// The visual's hemi scale and bias: a least-squares line through its groups' baked hemi over their vertex hemi, at
	// the cycle's sun; scale and bias kept non-negative.
	void FitTree(u32 patch);
	// Per frame, in OnFrame while the detail thread waits (CDetailManager::MT_CALC runs in seqParallel). The items of
	// slots of the detail cache unpacked since take the hemi of their cell (DetailCellAt), slots nearest first for
	// DETAIL_BUDGET_MS a frame; an item whose cell has no baked light keeps vanilla's. Every DETAIL_PERIOD_MS a cycle
	// rewrites DETAILS_PER_FRAME slots a frame at the current sun. Off: ReleaseDetails.
	void UpdateDetails();
	// Writes the items of the cache pool's slot from their cells and keeps those in m_details[slot].
	void WriteDetail(u32 slot);
	// The first cform on the line from `from` to root, DETAIL_ROOT_MARGIN short of it: 0 none (or from within that of
	// root), 1 facing the line (p, n its point and normal; t its distance), 2 facing away.
	u32 DetailHit(const Fvector& root, const Fvector& from, Fvector& p, Fvector& n, float& t) const;
	// Where a detail item's light is looked up: on the first cform from its middle (its model's bounding box centre)
	// toward its root if facing that line, else on the first from its top (the box's top centre) if facing, else at its
	// root with its normal.
	void DetailLookupPoint(const Fvector& root, const Fvector& normal, const Fvector& middle, const Fvector& top,
	                       Fvector& p, Fvector& n) const;
	// The cell of m_detail_cells holding lookup point p, one more item taking it; a new cell is looked up at p, n.
	u32 DetailCellAt(const Fvector& p, const Fvector& n);
	// The cells of an m_details entry one item fewer each, freed at none.
	void ReleaseCells(xr_vector<u32>& cells);
	// The baked light at ground point p with normal n into sky and sun, as a hit's (LookupHit, then LookupPoints);
	// false outside the baked boxes or without any.
	bool GroundLight(const Fvector& p, const Fvector& n, float& sky, float* sun) const;
	// Hemi of the lit cell at the cycle's sun.
	float CellHemi(u32 cell);
	// The cached slots' items back to vanilla hemi, the cells forgotten.
	void ReleaseDetails();
	// Per lightmap of m_data.texels: its file read, a copy of its texture the GPU draws into, its records and mip
	// footprints on the GPU; the loaded texture is kept. Plane indices after the vertices'. Flags sgi_texel the outdoor
	// sector's static meshes drawn with a patched lightmap.
	void BuildTexelPatches();
	// Flags sgi_texel and lists in m_texel_visuals the outdoor sector's static meshes drawn with a patched lightmap.
	void FlagTexelVisuals();
	// The original lightmaps back, copies released, flags cleared.
	void ReleaseTexelPatches();
	// Pass objects (on first use) and the hour planes for the built patches; false with a "!" line.
	bool BuildSurfaceGpu();
	void ReleasePlanes();
	// Per frame. Swaps the lightmap copies in or the originals back as r__sgi_outdoor changes. Every VERTEX_PERIOD_MS, or
	// when a switch changes, takes the current sun and settings, makes sure the planes hold their two hours, rewrites
	// the vertex hemi (back to vanilla where off) and starts a lightmap cycle, one lightmap a frame. Gathers the next
	// hour's plane PLANE_BUDGET records a frame.
	void UpdateSurfaces();
	// Gathers up to budget more records of the hour's plane into m_plane_staging (restarting when it held another
	// hour); true when complete.
	bool GatherPlane(u32 hour, u32 budget);
	// Planes 0 and 1 hold hours h0 and h1 (from the staging when it holds one complete, else gathered now).
	void EnsurePlanes(u32 h0, u32 h1);
	// Saves the render targets and viewports; EndSurfacePass restores them and unbinds what the passes bound. The passes
	// bypass RCache, so they run only outside a frame's rendering (OnFrame, level load and unload): RCache's cached
	// state is invalidated by RCache.OnFrameBegin before it is used again.
	void BeginSurfacePass();
	void EndSurfacePass();
	void SetSurfaceConstants(u32 first, u32 count, u32 plane_first, u32 flags, u32 w, u32 h, u32 above_w, u32 above_h);
	// The vertex hemi of every patch; SGI_S_* flags (sgi_surface.h) say which take the baked value, the rest vanilla's.
	void DispatchVertices(u32 flags);
	// The baked texels into the top mip of the copy, then the footprint texels of each mip below.
	void DrawLightmap(u32 patch);
	bool Upload();
	void ReleaseGpu();
	// Bounced light of dynamic lights over the light transfer (sgi_bounce.cpp).
	struct Bounce;
	Bounce* m_bounce = nullptr;
	// The transfer's GPU tables; texel_of: per lattice sample in brick order its texel in the sample textures.
	void UploadBounce(const xr_vector<u32>& texel_of);
	void ReleaseBounce();
	// The lights around the eye onto the panels they reach, the nodes' light from them, uploaded.
	void UpdateBounce();
	// The panel of the lattice sample a cform hit at q on a surface of normal n lies on, else of the outdoor piece;
	// false for none.
	bool PanelAt(const Fvector& q, const Fvector& n, u32 tri, u32& panel) const;
	// r__sgi_lights, 0 without a transfer on the GPU.
	float BounceScale() const;
	// The node of the first outdoor piece + 1 while outdoor surfaces take bounced light, else 0 (sgi_bounce.w).
	float BounceOutdoor() const;
	// Some panel or node holds light of dynamic lights now.
	bool BounceLit() const;
	// m_data.colour into SGI_TEX_COLOUR_*; false with a "!" line when it cannot be uploaded.
	bool UploadColour();
	void ReleaseColour();

	sgi::Data m_data; // what level.sgi holds for the loaded level
	xr_vector<sgi::GeomCell> m_level_cells; // GeometryCells of the loaded level at GEOM_CELL, once read
	bool m_level_cells_read = false;
	xr_vector<sgi::Change> m_unmatched; // CHANGE_RANGE and CHANGE_VISUAL of the load not covered by a bake since
	xr_vector<Patch> m_patches; // by MatchLevel, in merge order
	xr_vector<xr_string> m_session_files; // OnSessionFile's paths
	// The path of m_session_files with this file name; nullptr for none.
	LPCSTR SessionFile(LPCSTR name) const;
	// By MatchLevel: the geometry cells whose surfaces the bake sees are the bake's (match_scene), whatever their hash;
	// Changes leaves them out. Ascending keys of GEOM_CELL cells.
	xr_vector<u64> m_same_cells;
	// LoadFromFiles' instance: its inputs in the place of the renderer's sectors and shaders.
	bool m_files_only = false;
	xr_vector<u8> m_file_indoor;
	const xr_vector<ref_shader>* m_file_shaders = nullptr; // during LoadFromFiles
	u32 m_tree_unmatched = 0; // from MatchLevel: baked tree placements lighting no loaded one
	u32 m_tree_differ = 0; // loaded ones lit from a baked placement of another tree
	u32 m_tree_unlit = 0; // loaded ones without baked light (none without a trees file)
	bool m_shade_on = false;
	bool m_shade_uploaded = false; // m_shade_on at the last Upload
	u32 m_shade_texels = 0, m_shade_vertices = 0, m_shade_collapsed = 0, m_shade_samples = 0, m_shade_indoor = 0;

	bool m_gpu_ready;
	u64 m_gpu_bytes;
	Ivector3 m_block_origin;
	Ivector3 m_block_dims;
	ref_texture m_tex_blocks;
	ref_texture m_tex_block_bricks;
	ref_texture m_tex_points;
	ref_texture m_tex_samples;
	ref_texture m_tex_light;
	ref_texture m_tex_sun;
	ref_texture m_tex_lines; // per sample texel: Sample::region bits 16-31 (SGI_TEX_LINES)
	// The colour grid's block table origin and size in blocks; m_colour_dims.x 0 while none is uploaded.
	Ivector3 m_colour_origin;
	Ivector3 m_colour_dims;
	u64 m_colour_bytes;
	ref_texture m_tex_colour_blocks;
	ref_texture m_tex_colour_masks;
	ref_texture m_tex_colour_entries;
	ref_texture m_tex_objects;
	ID3DTexture2D* m_objects_surf; // dynamic, SGI_OBJECTS * SGI_OBJECT_TEXELS x 1, R32G32B32A32_FLOAT
	xr_vector<Fvector4> m_objects; // SGI_OBJECT_TEXELS per entry, entry 0 first
	u32 m_objects_uploaded; // entries in the texture
	u32 m_objects_refused; // AddObject calls refused since BeginObjects
	u32 m_objects_peak; // most entries in a frame since load
	u32 m_objects_refused_peak; // most refusals in a frame since load
	ref_texture m_tex_object_tiles;
	ID3DTexture2D* m_tiles_surf; // dynamic, m_tiles_w x m_tiles_h, R32G32B32A32_UINT (SGI_TEX_OBJECT_TILES)
	u32 m_tiles_w, m_tiles_h;
	xr_vector<u32> m_tiles; // four words per tile

	IRender_Sector* m_outdoor; // the largest sector
	u16 m_outdoor_index; // its index, as cform triangles store it
	struct OpeningTri
	{
		Fvector v[3];
		u32 portal; // among the sector's sampled portals
	};
	// Per sector: its sampled portals fan-triangulated, and those triangles split into the parts (Openings). Per
	// sampled portal: its index in RImplementation.Portals, the side the sector lies on (OpeningLight::side) and its
	// m_data.openings record, u32(-1) for none.
	struct SectorOpenings
	{
		xr_vector<OpeningTri> portal_tris;
		xr_vector<OpeningTri> parts;
		u32 portals;
		xr_vector<u32> level_portal;
		xr_vector<u32> side;
		xr_vector<u32> light;
		// Patches' cache: per part, for the sun direction patch_sun (zero: the sun was down) and m_openings_version
		// patch_version.
		mutable xr_vector<SunPatch> patches;
		mutable Fvector patch_sun = {0.f, 0.f, 0.f};
		mutable u32 patch_version = u32(-1);
	};
	xr_vector<SectorOpenings> m_openings;
	xr_vector<xr_vector<u32>> m_sector_portals; // per sector: every portal of it, in RImplementation.Portals
	u32 m_openings_version = 0;
	std::unordered_map<u64, u32> m_brick_index; // brick coordinates -> m_data.bricks index
	xr_vector<u32> m_point_first; // per brick and lattice point: its first sample in the brick
	// A baked vertex of a vertex patch for the point index.
	struct PointVertex
	{
		Fvector p;
		Fvector n;
		u32 range; // in m_data.vertices
		u32 index; // in its lights
	};
	struct PointCell
	{
		u32 first; // in m_point_refs
		u32 count;
	};
	// Point numbers: the texels of m_data.texels map after map, then m_point_vertices, then the vertices of
	// m_data.collapsed mesh after mesh.
	xr_vector<PointVertex> m_point_vertices; // filled by BuildVertexPatches
	xr_vector<u32> m_point_texel_first; // per map its first point number, then the texel count
	xr_vector<u32> m_point_collapsed_first; // per collapsed mesh its first point number, then the point count
	std::unordered_map<u64, PointCell> m_point_cells;
	xr_vector<u32> m_point_refs; // point numbers by cell
	float m_point_build_ms;
	std::unordered_map<u64, u32> m_colour_index; // colour block coordinates -> m_data.colour.blocks index
	xr_vector<u32> m_colour_first; // per colour block and axis: its first entry
	std::unordered_map<u64, u32> m_canopy_index; // canopy block coordinates -> m_data.canopy.blocks index
	xr_vector<u32> m_canopy_first; // per canopy block: its first entry
	mutable CDB::COLLIDER m_collider;
	// Directions towards the sun over the 24 hours from 00:00, SUN_PATH_STEPS per hour, as calculate_config_sun_dir
	// gives them; built on first use per level.
	mutable xr_vector<Fvector> m_sun_path;

	static const u32 SKY_UP_COPIES = 3;
	ID3DTexture2D* m_sky_up_staging[SKY_UP_COPIES];
	bool m_sky_up_written[SKY_UP_COPIES];
	u32 m_sky_up_next;
	float m_sky_up; // sgi_sky_up() as last read back, < 0 before the first

	struct VertexPatch
	{
		ID3DVertexBuffer* vb; // referenced
		u32 vb_index; // in the level's vertex buffers
		u32 base;
		u32 range; // in m_data.vertices
		bool outdoor; // as the range
		dxRender_Visual* visual;
		xr_vector<u8> vanilla; // the vertices' hemi bytes in level.geom
		u32 first; // its first record in m_vertex_records and in the hour planes
		// Indoor: over its vertices the sky, sky * sky chroma, and per stored hour the sun bounce and bounce * sun chroma,
		// for the visual's sun share and colour.
		float sky;
		Fvector sky_rgb;
		float sun[sgi::SUN_HOURS];
		Fvector sun_rgb[sgi::SUN_HOURS];
	};
	// One dispatch: the records of the patches on one vertex buffer.
	struct VertexJob
	{
		ID3D11UnorderedAccessView* uav; // raw, the whole buffer
		u32 first;
		u32 count;
	};
	xr_vector<VertexPatch> m_vertex_patches; // by vertex buffer
	xr_vector<VertexJob> m_vertex_jobs;
	ID3D11Buffer* m_vertex_records; // per vertex: hemi word address, sky, info, vanilla | outdoor << 8 | 16-bit << 9
	                                // (sgi_surface.cs)
	ID3D11ShaderResourceView* m_vertex_records_srv;
	u32 m_vertex_count;
	bool m_vertex_on; // the indoor vertices hold the baked light
	bool m_vertex_outdoor_on; // the outdoor vertices do
	bool m_vertex_outdoor_patches; // m_vertex_patches has outdoor ones

	struct TexelPatch
	{
		u32 map; // in m_data.texels
		ref_texture texture; // the level's lightmap
		ID3DBaseTexture* original; // referenced
		// A block-compressed hemi lightmap's (lmap#) copy is A8_UNORM (the shaders read only its alpha); another
		// block-compressed map (a terrain colour map) is decoded to R8G8B8A8; a 32-bit one keeps its format and colour.
		// Drawn into by DrawLightmap.
		ID3DTexture2D* patched; // referenced
		bool a8;
		u32 width;
		u32 height;
		u32 mips;
		u32 alpha_byte; // 32-bit: the byte of a texel holding alpha
		xr_vector<u8> vanilla; // per baked texel, its alpha in the file
		u32 first; // its first record in the hour planes
		// The texels around the baked ones that copy a baked neighbour, ascending: texel | vanilla << 24.
		xr_vector<u32> gutter;
		// Per baked texel: texel | vanilla << 24, info; then per gutter texel: texel | vanilla << 24, the baked record
		// it copies (sgi_lightmap.vs).
		ID3D11Buffer* records;
		ID3D11ShaderResourceView* records_srv;
		// Per mip below the top, mip after mip: the texels whose footprint holds a baked or gutter texel, as
		// y * width + x.
		ID3D11Buffer* mip_list;
		ID3D11ShaderResourceView* mip_list_srv;
		xr_vector<u32> mip_first; // per mip, into mip_list (mip 0 unused)
		xr_vector<u32> mip_count;
		xr_vector<ID3D11RenderTargetView*> rtv; // per mip
		xr_vector<ID3D11ShaderResourceView*> srv; // per mip, that mip alone
		// Releases the GPU objects and original.
		void Release();
	};
	struct TreePatch
	{
		dxRender_Visual* visual;
		u32 tree; // in m_data.trees
		bool model; // its bins are on its model's sky visibility (sgi::TreeBin::hemi), its range takes the model's
	};
	xr_vector<TreePatch> m_tree_patches;
	xr_vector<sgi::TreeRange> m_tree_ranges; // per visual of the level file: TreeKeys' ranges (MatchLevel)
	// A level vertex range of a solid tree-type model that takes level.sgi's model bytes (BuildTreePatches): every
	// loaded placement of it has bins made on them. Written while m_tree_on.
	struct TreeModelRange
	{
		u32 visual; // a tree-type visual drawing it
		u32 vb;
		u32 vbase;
		u32 count;
		u32 stride;
		u32 normal; // offset of the normal, whose byte 3 is the hemi byte
		xr_vector<u8> vertices; // as level.geom has them
		xr_vector<u16> sky; // per vertex, sgi::TreeModel::sky
		xr_vector<u32> vanilla; // sgi::TreeModel::vanilla
		ID3DVertexBuffer* buffer = nullptr;
	};
	xr_vector<TreeModelRange> m_tree_models;
	u32 m_tree_models_kept = 0; // models of level.sgi with loaded ranges left vanilla (BuildTreePatches)
	u32 m_tree_off_bytes = 0; // placements baked on model bytes their range does not take, drawn vanilla
	bool m_tree_models_written = false;
	// r__sgi_anchor and r__sgi_gamma the written model bytes Encode the model sky with; FitTree takes them.
	float m_tree_anchor = 0.f, m_tree_gamma = 0.f;
	bool m_tree_on = false;
	bool m_tree_cycling = false; // a refit cycle is in progress
	u32 m_tree_next = 0; // its next patch
	u32 m_tree_time = 0; // Device.dwTimeGlobal when it started
	// The cycle's sun.
	float m_tree_sun_weight = 0.f, m_tree_w0 = 0.f, m_tree_w1 = 0.f;
	u32 m_tree_h0 = 0, m_tree_h1 = 0;

	// The baked light of detail items whose lookup points (DetailLookupPoint) lie in one DETAIL_CELL cube, looked up at
	// the first one's.
	struct DetailCell
	{
		u64 key = 0; // in m_detail_map
		u32 refs = 0; // items of m_details taking it; 0: free
		bool lit = false; // baked light found
		Fvector p = {0.f, 0.f, 0.f}, n = {0.f, 1.f, 0.f}; // where it was looked up
		float sky = 0.f; // sky visibility at the baked surface's normal
		float sun[sgi::SUN_HOURS] = {}; // bounced sun per stored hour
		float hemi = 0.f; // at the sun of cycle
		u32 cycle = 0;
	};
	// Per slot of the detail cache pool m_details_pool (CDetailManager::cache_pool): the slot at sx, sz its items
	// were written for, and their cells in the order of its parts and their items.
	struct DetailEntry
	{
		bool done = false;
		int sx = 0, sz = 0;
		xr_vector<u32> cells;
	};
	xr_vector<DetailEntry> m_details;
	xr_vector<DetailCell> m_detail_cells;
	xr_vector<u32> m_detail_free; // free cells
	std::unordered_map<u64, u32> m_detail_map; // cell key -> m_detail_cells
	u32 m_details_cycle = 0; // counts the cycles
	const void* m_details_pool = nullptr;
	xr_vector<std::pair<float, u32>> m_details_order; // slots to look up this frame: squared distance, slot
	bool m_details_on = false;
	bool m_details_cycling = false;
	u32 m_details_next = 0;
	u32 m_details_time = 0;
	float m_details_sun_weight = 0.f, m_details_w0 = 0.f, m_details_w1 = 0.f;
	u32 m_details_h0 = 0, m_details_h1 = 0;

	xr_vector<TexelPatch> m_texel_patches;
	xr_vector<dxRender_Visual*> m_texel_visuals; // flagged sgi_texel
	bool m_texel_on; // the copies are bound
	bool m_texel_cycling; // a lightmap cycle is in progress
	u32 m_texel_next; // its next lightmap

	ID3DVertexBuffer* m_collapsed_vb; // 20 bytes a vertex: position, hemi word, colour (sgi_mark_tris.vs)
	ID3DIndexBuffer* m_collapsed_ib;
	ref_geom m_collapsed_geom;
	xr_vector<CollapsedDraw> m_collapsed_draws;
	u32 m_collapsed_first; // the first collapsed mesh vertex's record (after the vertex ranges')

	// Two hour planes: per surface record (vertex ranges, collapsed meshes, then texels) the sun byte of one stored hour.
	ID3D11Buffer* m_plane[2];
	ID3D11ShaderResourceView* m_plane_srv[2];
	int m_plane_hour[2]; // the hour each holds, -1 none
	u32 m_plane_records;
	xr_vector<u8> m_plane_staging; // a plane being gathered
	int m_staging_hour; // its hour, -1 none
	u32 m_staging_next; // records gathered
	// Pass objects, made on first use, kept to OnDestroy.
	ID3D11Buffer* m_surface_cb;
	ID3D11BlendState* m_surface_blend; // writes alpha only
	ID3D11RasterizerState* m_surface_raster;
	ID3D11DepthStencilState* m_surface_depth; // off
	ref_cs m_surface_cs;
	ref_vs m_lightmap_vs;
	ref_vs m_lightmap_mip_vs;
	ref_ps m_lightmap_ps;
	// Saved by BeginSurfacePass.
	ID3D11RenderTargetView* m_saved_rtv[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT];
	ID3D11DepthStencilView* m_saved_dsv;
	D3D11_VIEWPORT m_saved_viewport[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE];
	UINT m_saved_viewports;
	// The settings of the current update.
	u32 m_surface_time; // Device.dwTimeGlobal when it started
	float m_surface_hemi_scale, m_surface_sun_weight, m_surface_w0, m_surface_w1;
	u32 m_surface_h0, m_surface_h1;

	// See-through cform triangles TraceCform has passed; TraceRay tells from it whether its ray met one (SgiRay::clear).
	mutable u32 m_see_through = 0;
};
