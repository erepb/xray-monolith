#pragma once

#include "sgi_format.h"
#include "sgi_geometry.h"
#include "../xrRender/LightTrack.h"

#include <unordered_map>

class dxRender_Visual;

// Surface GI: per-surface samples baked offline into levels\<level>\level.sgi.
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

	void CmdStatus();
	// Logs the light under the crosshair: a static surface's baked samples, or a movable object's rays and cube faces.
	void CmdPick();
	// Logs a full ring traced now from the camera, each ray and face, as the player's light in first person.
	void CmdPlayer();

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
	// The lt_sgi_dirs directions from the point in the sector, rays[i] along direction i, the Openings parts,
	// openings[j] to part j, and bit j of patch_seen: PatchSeen of part j's patch.
	void TraceDynamic(const Fvector& from, u16 sector, SgiRay* rays, SgiRay* openings, u64& patch_seen) const;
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
	// Adds the ray r traced along dir to the sums g, as weight rays. A hit on baked light in own's sectors gives the
	// light received by its share there. log: the ray to the log, as ray index.
	void GatherRay(SgiGather& g, const SgiRay& r, const Fvector& dir, const Own& own, const GatherSun& sun, float weight,
	               bool log = false, u32 index = 0) const;
	// The hemi cube (CROS_impl::CubeFaces order) of the sums g and its faces' tint; false when no summed ray hit baked
	// light. local: LocalFaces of the object, which win where
	// found. log: each face to the log. face_V: per face its V of the rays, -1 where a local face wins.
	bool GatherCube(const SgiGather& g, const SgiRay* local, float* cube, SgiTint& tint,
	                bool log = false, float* face_V = nullptr) const;
	// GatherCube of the rays of TraceDynamic from the probe at from in the sector, each gathered once; bit j of traced:
	// openings[j] is traced, of patch_traced and patch_seen: part j's patch was looked at and seen. A portal's light
	// comes from its parts once all are traced, as far as they are finer than the directions, and from the directions
	// through it otherwise. Indoors the sun falling on surfaces comes from the sun patches. A refined cell takes its
	// rays by their shares. due: the cells due for refining, refined ones too by their own ray, highest sway first,
	// lt_sgi_refined at most. log: the faces and the cells due to the log, log_rays: the rays too.
	bool DynamicCube(const Fvector& from, u16 sector, const SgiRay* rays, const SgiRay* openings, u64 traced,
	                 u64 patch_traced, u64 patch_seen, const SgiRefined* refined, u32 refined_count,
	                 const SgiRay* local, float* cube, SgiTint& tint, xr_vector<SgiDue>* due = nullptr,
	                 bool log = false, bool log_rays = false) const;
	// Per hemi cube face: the mean of the baked samples, texels and vertices facing that way whose planes lie nearest
	// the side of the object's box (box in xform) that way, within 0.1 m; kind MATCHED where found, ESCAPE elsewhere.
	// dist: that plane's gap.
	void LocalFaces(const Fmatrix& xform, const Fbox& box, SgiRay* faces) const;
	// The per-frame object table (SGI_TEX_OBJECTS), main viewport G-buffer pass: cleared, filled by the draws that mark
	// SGI_STENCIL_DYNAMIC, uploaded before phase_sgi_mark.
	void BeginObjects();
	// An object or mesh whose pixels are to be marked: its box (box in xform), and per hemi cube face its hemi (the
	// weight of its tint where a normal sees several faces) and tint, or one sun share and chroma for all. False when
	// the table is full: the caller draws it unmarked.
	bool AddObject(const Fmatrix& xform, const Fbox& box, const float* hemi, const SgiTint& tint);
	bool AddObject(const Fmatrix& xform, const Fbox& box, float sun_share, const Fvector& colour);
	// Entry 0: the view entity's values (the HUD's).
	void SetViewObject(const float* hemi, const SgiTint& tint);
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
	// r__sgi_sun_bounce and r__sgi_ambient as they apply; both 0 under r__sgi_bounce 0.
	float SunBounce() const { return ps_r__sgi_bounce ? ps_r__sgi_sun_bounce : 0.f; }
	float AmbientCut() const { return ps_r__sgi_bounce ? ps_r__sgi_ambient : 0.f; }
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
	// What level.sgi holds for the loaded level.
	const sgi::Data& Loaded() const { return m_data; }
	// Takes the loaded data away, back to vanilla lighting; Attach puts data in its place and uploads it.
	sgi::Data Detach();
	void Attach(sgi::Data&& data);
	// Where the loaded level differs from m_data: the geometry cells in its baked boxes against the bake's, and the
	// vertex ranges and collapsed chart meshes the load matched to no visual and no bake has covered since.
	void Changes(xr_vector<sgi::Change>& out);
	// After a bake's boxes were merged into m_data.
	void OnBakeMerged(const xr_vector<sgi::BrickRange>& boxes);
	// The opening light bake (r__sgi_bake_openings, after each bake): m_data.openings anew from the loaded data, every
	// portal side into an indoor sector traced with r__sgi_opening_rays rays, a few milliseconds a frame on the main
	// thread. OpeningBakeStep: true in the frame it finishes, m_data.openings then holding the result.
	bool BeginOpeningBake();
	bool OpeningBakeStep();
	void CancelOpeningBake();
	// The running opening bake's progress; false when none runs.
	bool OpeningBakeStatus() const;
	// Logs the texels of a hemi lightmap around (x, y) as bound now: written value, and for baked texels vanilla's and
	// the share of the baked value.
	void LogTexels(const shared_str& map, u32 x, u32 y) const;

	// m_data.collapsed as draws into the mask (phase_sgi_mark), meshes packed while a draw spans at most 65536 vertices,
	// all in CollapsedGeom: position (world) and a word whose high byte the surface passes keep at the vertex's baked hemi.
	struct CollapsedDraw
	{
		u32 base; // base vertex
		u32 vertices;
		u32 first; // first index
		u32 tris;
	};
	const ref_geom& CollapsedGeom() const { return m_collapsed_geom; }
	const xr_vector<CollapsedDraw>& CollapsedDraws() const { return m_collapsed_draws; }

private:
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
	// What a ray from `from` along dir traced without its shadow ray brings, as the opening bake sums it: sky and sun
	// per hour (to_sun, sun_up: the stored hours' sun) as GatherRay's in_V and in_S over sun_weight, and their RGB.
	// False for a ray that brings nothing known (BACK, UNKNOWN).
	bool OpeningRadiance(const SgiRay& r, const Fvector& from, const Fvector& dir, const Fvector* to_sun,
	                     const bool* sun_up, float& sky, float* sun, Fvector& sky_rgb, Fvector& sun_rgb) const;
	// The opening bake's side under way to m_opening_bake.done.
	void FinishOpeningSide();
	// Adds the baked light o brings along dir (from the probe towards a part of its portal) to g as GatherRay adds an
	// uncovered ray's, as weight rays.
	void GatherOpening(SgiGather& g, const sgi::OpeningLight& o, const Fvector& dir, const GatherSun& sun, float weight,
	                   bool log, u32 index) const;
	// Adds the sun the patch reflects towards from to g, by its solid angle times weight, on top of what the rays
	// bring that way.
	void GatherPatch(SgiGather& g, const SunPatch& patch, const Fvector& from, const GatherSun& sun, float weight,
	                 bool log, u32 index) const;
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
	bool LookupHit(const Fvector& q, const Fvector& n, SgiRay& ray, bool log = false) const;
	// Nearest cform hit within range that is not see-through; false when the ray leaves.
	bool TraceCform(const Fvector& from, const Fvector& dir, float range, u32& tri, float& t) const;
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
	bool LookupPoints(const Fvector& q, const Fvector& n, SgiRay& ray, bool log = false) const;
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
	// The hours where the bake's sun path and the environment's differ beyond tolerance, as "08:00 4.7, ..." (degrees);
	// empty when they agree or the bake recorded none.
	xr_string SunPathDeviation() const;
	// SunHour as the two neighbouring stored sun hours and their weights (sgi::SunHours).
	void SunHours(u32& h0, u32& h1, float& w0, float& w1) const;
	// Weight of the baked sun bounce in the sky visibility, as sgi_visibility: 0 without a sun or before sky_up is read.
	float SunBounceWeight() const;
	// Sun bounce per unit sky visibility, before the division by the sky light an up-facing surface gets; 0 without a sun.
	float SunBounceScale() const;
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
	// The placements of m_data.trees whose visual is loaded as a tree-type visual.
	void BuildTreePatches();
	// Their visuals back to vanilla hemi scale and bias.
	void ReleaseTreePatches();
	// Per frame. Every VERTEX_PERIOD_MS, or when it turns on, takes the current sun and starts a cycle refitting
	// TREES_PER_FRAME placements a frame (FitTree); off: the visuals back to vanilla.
	void UpdateTrees();
	// The visual's hemi scale and bias: a least-squares line through its groups' baked hemi over their vertex hemi, at
	// the cycle's sun; scale and bias kept non-negative.
	void FitTree(u32 patch);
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
	// m_data.colour into SGI_TEX_COLOUR_*; false with a "!" line when it cannot be uploaded.
	bool UploadColour();
	void ReleaseColour();

	sgi::Data m_data; // what level.sgi holds for the loaded level
	xr_vector<sgi::GeomCell> m_level_cells; // GeometryCells of the loaded level at GEOM_CELL, once read
	bool m_level_cells_read = false;
	xr_vector<sgi::Change> m_unmatched; // CHANGE_RANGE and CHANGE_MESH of the load not covered by a bake since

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
	struct OpeningBake
	{
		bool running = false;
		xr_vector<std::pair<u32, u32>> sides; // portal, side: those into indoor sectors
		u32 next = 0; // the side under way
		u32 rays = 0; // traced of it
		u32 used = 0; // of those, the ones that brought something known
		u32 rays_per_side = 0;
		u32 skipped = 0; // sides without enough known rays
		// Least squares of L(d) over the side's known rays: sum of b b^T and of b L for b = (1, d.x, d.y, d.z).
		double ata[4][4];
		double sky[4];
		double sun[sgi::SUN_HOURS][4];
		Fvector sky_rgb, sun_rgb;
		Fvector to_sun[sgi::SUN_HOURS];
		bool sun_up[sgi::SUN_HOURS];
		xr_vector<float> area; // cumulative areas of the side's portal's fan triangles
		CRandom random;
		xr_vector<sgi::OpeningLight> done;
		u64 start = 0; // CPU::QPC when it began
	};
	OpeningBake m_opening_bake;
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
		// A block-compressed lightmap's copy is A8_UNORM (the shaders read only its alpha); a 32-bit one keeps its format
		// and colour. Drawn into by DrawLightmap.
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
	};
	xr_vector<TreePatch> m_tree_patches;
	bool m_tree_on = false;
	bool m_tree_cycling = false; // a refit cycle is in progress
	u32 m_tree_next = 0; // its next patch
	u32 m_tree_time = 0; // Device.dwTimeGlobal when it started
	// The cycle's sun.
	float m_tree_sun_weight = 0.f, m_tree_w0 = 0.f, m_tree_w1 = 0.f;
	u32 m_tree_h0 = 0, m_tree_h1 = 0;

	xr_vector<TexelPatch> m_texel_patches;
	xr_vector<dxRender_Visual*> m_texel_visuals; // flagged sgi_texel
	bool m_texel_on; // the copies are bound
	bool m_texel_cycling; // a lightmap cycle is in progress
	u32 m_texel_next; // its next lightmap

	ID3DVertexBuffer* m_collapsed_vb; // 16 bytes a vertex: position, hemi word (sgi_mark_tris.vs)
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

	struct DynamicStats
	{
		u64 rays;
		u64 kinds[6]; // by SgiRay kind
		u64 see_through; // cform triangles skipped
		u64 twins; // back faces replaced by a coplanar twin facing the ray
		u64 shadow_rays; // from lit hits towards the sun
		u64 refined_cells, refine_rays; // RefineCell calls and the rays they traced
		// CPU::QPC since the last r__sgi_status: TraceDynamic's cform rays, its lookups of the hits' light (samples,
		// points, albedo, canopy), its shadow rays; DynamicCube; LocalFaces; RefineCell less its rays and gathers.
		u64 ticks_rays, ticks_lookup, ticks_shadow, ticks_cube, ticks_local, ticks_refine;
		u64 point_lookups; // LookupPoints calls since the last r__sgi_status
		u64 point_wide; // of those, the ones that searched POINT_RADIUS
		u64 points_hidden; // points they left out for cform between the hit and the point
		u64 points_visited; // points VisitPoints decoded since the last r__sgi_status
		u32 frame; // Device.dwFrame at the last r__sgi_status
	};
	mutable DynamicStats m_dyn;
};
