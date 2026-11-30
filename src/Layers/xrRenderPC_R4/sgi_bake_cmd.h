#pragma once

#include "sgi_format.h"
#include "sgi_geometry.h"

namespace sgi
{
	class Baker;
	struct BakeInputs;
}

// The surface GI bake of the loaded level (r__sgi_bake, r__sgi_probe): gathers its inputs on the main thread, runs
// sgi::Baker and merges the result into level.sgi and the loaded data (RImplementation.sgi).
class CSgiBake
{
public:
	CSgiBake();

	void OnLevelUnload();
	void OnFrame();
	// Renderer shutdown.
	void OnDestroy();

	// args: empty for the whole level, or "x0 y0 z0 x1 y1 z1" in metres.
	void CmdBake(LPCSTR args);
	// Logs what the rays from the surface under the crosshair hit, against the bake's ray model.
	void CmdProbe();
	// args: empty: the following bakes log the light passes of the samples at the surface under the crosshair (by where
	// their rays' light came from); "x y z": at that point in metres; "off": no more.
	void CmdTrace(LPCSTR args);
	// The running bake's progress.
	void CmdStatus() const;
	// Logs where the level's geometry differs from level.sgi and the boxes r__sgi_rebake and r__sgi_rebake_full take.
	void CmdChanges() const;
	// Bakes the places' bounds one after another.
	void CmdRebake();
	// The same with the places grown by r__sgi_rebake_margin.
	void CmdRebakeFull();
	// The opening light of the loaded level.sgi anew (CSgi::BeginOpeningBake), saved when done.
	void CmdBakeOpenings();

private:
	bool CanStart() const;
	// Level files, shader classes, alpha masks and hemi lightmaps for a bake or probe.
	bool GatherInputs(sgi::BakeInputs& in) const;
	void StartBake(sgi::BakeInputs&& in);
	// A box bake merged into the loaded level.sgi; false with a line saying why it cannot start.
	bool StartBox(const Fbox& box);
	// The next box of m_queue; clears it when that one cannot start.
	void StartQueued();
	// The places where the level differs from the loaded level.sgi and their boxes grown by margin; false with a line
	// when no level.sgi with baked boxes is loaded.
	bool FindChanges(float margin, xr_vector<sgi::ChangePlace>& places, xr_vector<Fbox>& boxes) const;
	// Queues and starts the bakes of the places' boxes grown by margin.
	void Rebake(float margin);
	void Cancel();
	// Logs the loaded samples at the lattice corners around a point.
	void DumpSamples(const Fvector& p, const Fvector& n) const;
	// Logs the loaded collapsed chart mesh triangles around a point.
	void DumpCollapsed(const Fvector& p) const;
	void Save(const sgi::Data& data) const;
	// Main thread, after the bake thread ended: logs a probe, or merges and saves a bake.
	void Finish(sgi::Baker& baker);

	sgi::Baker* m_baker; // exists while a bake or probe runs
	// CmdTrace: the point to trace at, or with m_trace_view the view ray's origin and direction; until the level unloads.
	bool m_trace = false;
	bool m_trace_view = false;
	Fvector m_trace_point;
	Fvector m_trace_dir;
	xr_vector<Fbox> m_queue; // r__sgi_rebake_full: its boxes, baked in order
	u32 m_queue_next = 0; // the box after the running one
	// Per base texture and alpha test: sgi::TextureAlbedo (< 0 not readable) and its chroma; kept for the level.
	mutable xr_vector<std::pair<std::pair<shared_str, bool>, std::pair<float, Fvector>>> m_albedo_cache;
};
