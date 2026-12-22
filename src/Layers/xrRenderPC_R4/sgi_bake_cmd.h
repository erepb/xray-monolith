#pragma once

#include "sgi_format.h"
#include "sgi_bake_format.h"
#include "sgi_geometry.h"

namespace sgi
{
	class Baker;
	struct BakeInputs;
}
class CSgi;

// The surface GI bake of the loaded level (r__sgi_bake, r__sgi_probe): gathers its inputs on the main thread, runs
// sgi::Baker and merges the result into level.sgi and the loaded data (RImplementation.sgi). With no level loaded
// (the main menu) r__sgi_bake, r__sgi_bake_trees, r__sgi_bake_transfer and r__sgi_bake_openings take level names and
// bake those levels from their files; r__sgi_rebake, r__sgi_rebake_full and r__sgi_rebake_openings take level names
// or none for every level with a level.sgi. Patch files, and opening files baked on data with a patch merged, go to
// PATCH_FOLDER under the game's root folder, laid out as a mod's gamedata.
class CSgiBake
{
public:
	CSgiBake();

	void OnLevelUnload();
	void OnFrame();
	// Renderer shutdown.
	void OnDestroy();

	// args: empty for the whole level, or "x0 y0 z0 x1 y1 z1" in metres. With no level loaded: level names, each baked
	// whole (the scene, its tree-type visuals, its light transfer, then its opening light).
	void CmdBake(LPCSTR args);
	// Logs what the rays from the surface under the crosshair hit, against the bake's ray model.
	void CmdProbe(LPCSTR args);
	// args: empty: the following bakes log the light passes of the samples at the surface under the crosshair (by where
	// their rays' light came from); "x y z": at that point in metres; "off": no more.
	void CmdTrace(LPCSTR args);
	// A bake or probe runs.
	bool Busy() const { return m_baker != nullptr; }
	// The running bake's progress.
	void CmdStatus() const;
	// Logs where the level's geometry differs from level.sgi and the boxes r__sgi_rebake and r__sgi_rebake_full take.
	void CmdChanges() const;
	// Bakes the places' bounds in one box bake, then the opening light. With no level loaded: level names, or none for
	// every level with a level.sgi; each one's level.sgi with the patches that apply matched to its files, as at its
	// load, and its places baked when there are any.
	void CmdRebake(LPCSTR args);
	// The same with the places grown by r__sgi_rebake_margin.
	void CmdRebakeFull(LPCSTR args);
	// No level loaded: level names, or none for every level with a level.sgi; the opening light of each one whose
	// level.sgi a patch applies to, on that merged data.
	void CmdRebakeOpenings(LPCSTR args);
	// The opening light of the loaded level.sgi anew (sgi::FILE_OPENINGS), saved when it has a portal side. With no
	// level loaded: level names, each one's opening bake on its level.sgi with the tree shade of its level_trees.sgi.
	void CmdBakeOpenings(LPCSTR args);
	// Every tree-type visual's light and the canopy grid anew on the loaded level.sgi's light (sgi::FILE_TREES),
	// saved when done; the opening bake follows. With no level loaded: level names, each one's tree bake on its
	// level.sgi, then its opening bake.
	void CmdBakeTrees(LPCSTR args);
	// Validation only: level.sgi and level_trees.sgi as on disk, the tree shade applied as at load, against a scene
	// file of the level folder baked with r__sgi_bake_scene_trees 1 (default level_ref.sgi), record by record.
	// args: "[reference [other]]"; with other, that scene file alone is measured against the reference (two bakes
	// of one scene: the noise between them). "at x y z": the cells around that point. "trees <file>": the tree
	// placements' light in level_trees.sgi against that trees file's.
	void CmdCompare(LPCSTR args) const;
	// The light transfer between the loaded level.sgi's lattice surfaces anew (sgi::FILE_TRANSFER), saved when done.
	// With no level loaded: level names, each one's transfer bake on its level.sgi.
	void CmdBakeTransfer(LPCSTR args);
	// Measurement for the bounce light design: the engine lights within args metres of the eye (default 60) and what
	// a cform ray costs.
	void CmdBounceLights(LPCSTR args) const;

private:
	// A level is loaded and no bake or probe runs; a running opening bake is cancelled for the caller's.
	bool CanStart();
	bool StartTransfer();
	// The opening bake on the loaded level.sgi; false with a line saying why it cannot start.
	bool StartOpenings();
	// r__sgi_bake, r__sgi_bake_trees, r__sgi_bake_transfer or r__sgi_bake_openings with no level loaded: queues the
	// levels named in args and starts the first. kind: sgi::FILE_SCENE for the whole bake, else that file's bake alone
	// on the level's level.sgi.
	void CmdNamed(LPCSTR args, u32 kind);
	// r__sgi_rebake, r__sgi_rebake_full (margin) or r__sgi_rebake_openings (kind sgi::FILE_OPENINGS) with no level
	// loaded.
	void CmdNamedRebake(LPCSTR args, u32 kind, float margin, LPCSTR command);
	// The levels args names, each with a level file; with all and no names, every level folder with a level.sgi.
	// False with a line.
	bool NamedLevels(LPCSTR args, bool all, LPCSTR command, xr_vector<shared_str>& names) const;
	// m_files for the level $level$ names, then its box bake of the places or its opening bake; false with a line when
	// none starts.
	bool StartRebake();
	// The next level of m_named_queue that can start: $level$ on its folder, then its scene bake or, for another
	// m_named_kind, its level.sgi read and that bake. Ends the named run when none is left.
	void StartNamed();
	void EndNamed();
	// The data a bake reads and merges into: the loaded level's, or the named level's.
	const sgi::Data& Target() const;
	// The surface GI the bake reads its changes, patches and data from and merges into: m_files in a named rebake,
	// else the loaded level's.
	CSgi& Live() const;
	// The opening bake's data has a patch merged.
	bool Patched() const;
	// Where the file name of the level goes: its folder, or with patch its folder in PATCH_FOLDER.
	void OutputPath(LPCSTR name, bool patch, string_path& fn) const;
	// The tree bake on the loaded level.sgi; false with a line saying why it cannot start.
	bool StartTrees();
	// Level files, shader classes, alpha masks and hemi lightmaps for a bake or probe.
	bool GatherInputs(sgi::BakeInputs& in) const;
	void StartBake(sgi::BakeInputs&& in);
	// One bake of the boxes, merged into the loaded data and written as a patch, or with r__sgi_bake_box_main into
	// level.sgi; false with a line saying why it cannot start.
	bool StartBoxes(const xr_vector<Fbox>& boxes);
	// The places where the level differs from the loaded level.sgi and their boxes grown by margin; false with a line
	// when no level.sgi with baked boxes is loaded.
	bool FindChanges(float margin, xr_vector<sgi::ChangePlace>& places, xr_vector<Fbox>& boxes) const;
	// Starts the bake of the places' boxes grown by margin.
	void Rebake(float margin);
	void Cancel();
	// Logs the loaded samples at the lattice corners around a point.
	void DumpSamples(const Fvector& p, const Fvector& n) const;
	// Logs the loaded collapsed chart mesh triangles around a point.
	void DumpCollapsed(const Fvector& p) const;
	// data's members of kind as the level's file of that kind (sgi::FileName).
	void Save(const sgi::Data& data, u32 kind) const;
	// live's records in the boxes of the patch file r__sgi_patch names (else GeometryTag's) merged so far and baked,
	// as that file, its provenance made.
	void SavePatch(const sgi::Data& live, const xr_vector<sgi::BrickRange>& baked, const sgi::Provenance& made) const;
	// Whether the loaded data can be written as level.sgi with boxes baked again: no patch merged, and the level's
	// geometry level.sgi's outside them (MatchLevel drops the records of changed geometry); else a line saying why.
	bool CanWriteMain(const xr_vector<Fbox>& boxes) const;
	// The box bake result merged into data, written as level.sgi and its light transfer, which indexes its samples.
	void SaveMain(sgi::Data& data, sgi::Data& result, const xr_vector<sgi::BrickRange>& baked) const;
	// Main thread, after the bake thread ended: logs a probe, or merges and saves a bake.
	void Finish(sgi::Baker& baker);

	static constexpr LPCSTR PATCH_FOLDER = "sgi_patches";

	sgi::Baker* m_baker; // exists while a bake or probe runs
	// CmdTrace: the point to trace at, or with m_trace_view the view ray's origin and direction; until the level unloads.
	bool m_trace = false;
	bool m_trace_view = false;
	Fvector m_trace_point;
	Fvector m_trace_dir;
	// A whole-level r__sgi_bake: the scene bake is followed by the tree bake; on a named level the transfer bake comes
	// between that and the opening bake, which follows every tree bake.
	bool m_chain = false;
	bool m_box_main = false; // the running box bake goes into level.sgi (r__sgi_bake_box_main at its start)
	// A run on levels named with no level loaded: the levels left, the one baking with its folder, and its data in the
	// place of the loaded level's.
	xr_vector<shared_str> m_named_queue;
	shared_str m_named_level;
	string_path m_named_folder;
	sgi::Data m_named;
	bool m_named_run = false;
	u32 m_named_kind = sgi::FILE_SCENE; // CmdNamed's kind
	// A named rebake: its margin, and the level's data matched to its files.
	bool m_named_rebake = false;
	float m_named_margin = 0.f;
	CSgi* m_files = nullptr;
	// Per base texture and alpha test: sgi::TextureAlbedo (< 0 not readable) and its chroma; kept for the level.
	mutable xr_vector<std::pair<std::pair<shared_str, bool>, std::pair<float, Fvector>>> m_albedo_cache;
};
