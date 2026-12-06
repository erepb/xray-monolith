#include "stdafx.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../xrRender/DetailManager.h"
#include "../../xrEngine/IGame_Level.h"

#include <algorithm>

using namespace sgi_internal;

namespace
{
	const u32 DETAIL_PERIOD_MS = 1000; // detail items rewritten at the current sun at most this often
	const u32 DETAILS_PER_FRAME = 256; // slots that cycle rewrites a frame
	const u32 DETAIL_BUDGET_MS = 1; // main thread time a frame for writing the items of unpacked slots
	const float DETAIL_ROOT_MARGIN = .05f; // metres short of an item's root where cform toward it is its own ground

	using Slot = CDetailManager::Slot;
	using SlotItem = CDetailManager::SlotItem;

	bool ready(const Slot& S) { return !S.empty && S.type == CDetailManager::stReady; }

	// fn(item, id): id the model of the item's part (CDetailManager::objects).
	template <class Fn>
	void for_items(Slot& S, Fn&& fn)
	{
		for (CDetailManager::SlotPart& part : S.G)
			for (SlotItem* item : part.items)
				fn(*item, part.id);
	}

	// The centre of the item's model's bounding box, raised to the box's top when top, placed as the item.
	Fvector item_point(const SlotItem& item, u32 id, bool top)
	{
		const Fbox& bb = RImplementation.Details->objects[id]->bv_bb;
		Fvector local, placed;
		bb.getcenter(local);
		if (top)
			local.y = bb.max.y;
		local.mul(item.scale);
		item.mRotY.transform_tiny(placed, local);
		return placed;
	}

	// Unpacked since its items were written: they are written together, so its first item tells.
	bool unpacked(Slot& S)
	{
		for (CDetailManager::SlotPart& part : S.G)
			if (!part.items.empty())
				return part.items.front()->sgi == SlotItem::SGI_UNPACKED;
		return false;
	}

	u64 cell_key(const Fvector& p)
	{
		auto axis = [](float v) { return u64(iFloor(v / DETAIL_CELL) + (1 << 20)) & 0x1FFFFF; };
		return axis(p.x) << 42 | axis(p.y) << 21 | axis(p.z);
	}
}

bool CSgi::GroundLight(const Fvector& p, const Fvector& n, float& sky, float* sun, bool log) const
{
	if (!InBakedBox(p))
	{
		if (log)
			Msg("  outside the baked boxes");
		return false;
	}
	SgiRay ray;
	// Detail lookups stay out of the dynamic objects' statistics.
	const DynamicStats stats = m_dyn;
	const bool hit = LookupHit(p, n, ray, log);
	const bool points = !hit && LookupPoints(p, n, ray, log);
	m_dyn = stats;
	if (!hit && !points)
		return false;
	sky = sh_visibility(ray.sky, ray.n);
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		sun[h] = ray.sun[h];
	if (log)
		Msg("  %s: normal %.2f %.2f %.2f, sky V %.5f", hit ? "matched samples" : "baked points", ray.n.x, ray.n.y,
		    ray.n.z, sky);
	return true;
}

u32 CSgi::DetailHit(const Fvector& root, const Fvector& from, Fvector& p, Fvector& n, float& t) const
{
	Fvector dir;
	dir.sub(root, from);
	const float dist = dir.magnitude();
	t = 0.f;
	if (dist <= DETAIL_ROOT_MARGIN)
		return 0;
	dir.div(dist);
	const DynamicStats stats = m_dyn;
	u32 tri;
	const bool hit = TraceCform(from, dir, dist - DETAIL_ROOT_MARGIN, tri, t);
	m_dyn = stats;
	if (!hit)
		return 0;
	const CDB::TRI& T = g_pGameLevel->ObjectSpace.GetStaticTris()[tri];
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	Fvector tn;
	tn.mknormal(verts[T.verts[0]], verts[T.verts[1]], verts[T.verts[2]]);
	if (tn.dotproduct(dir) >= 0.f)
		return 2;
	p.mad(from, dir, t);
	n = tn;
	return 1;
}

void CSgi::DetailLookupPoint(const Fvector& root, const Fvector& normal, const Fvector& middle, const Fvector& top,
                             Fvector& p, Fvector& n, bool log) const
{
	p = root;
	n = normal;
	n.normalize_safe();
	auto said = [](LPCSTR what, const Fvector& at, u32 hit, float t, LPCSTR then)
	{
		if (hit)
			Msg("  its %s at %.3f %.3f %.3f: %s %.3f m from it%s", what, at.x, at.y, at.z,
			    hit == 1 ? "cform facing it" : "under cform", t, then);
		else
			Msg("  its %s at %.3f %.3f %.3f: no cform between it and its root%s", what, at.x, at.y, at.z, then);
	};
	float t;
	const u32 from_middle = DetailHit(root, middle, p, n, t);
	if (log)
		said("middle", middle, from_middle, t, from_middle == 1 ? ", looked up there" : "");
	if (from_middle == 1)
		return;
	const u32 from_top = DetailHit(root, top, p, n, t);
	if (log)
		said("top", top, from_top, t, from_top == 1 ? ", looked up there" : ", looked up at its root");
}

u32 CSgi::DetailCellAt(const Fvector& p, const Fvector& n)
{
	const u64 key = cell_key(p);
	const auto it = m_detail_map.find(key);
	if (it != m_detail_map.end())
	{
		++m_detail_cells[it->second].refs;
		return it->second;
	}
	u32 index;
	if (!m_detail_free.empty())
	{
		index = m_detail_free.back();
		m_detail_free.pop_back();
	}
	else
	{
		index = u32(m_detail_cells.size());
		m_detail_cells.emplace_back();
	}
	DetailCell& c = m_detail_cells[index];
	c = DetailCell();
	c.key = key;
	c.refs = 1;
	c.p = p;
	c.n = n;
	c.lit = GroundLight(p, n, c.sky, c.sun, false);
	c.cycle = m_details_cycle - 1;
	m_detail_map.emplace(key, index);
	return index;
}

void CSgi::ReleaseCells(xr_vector<u32>& cells)
{
	for (const u32 index : cells)
	{
		DetailCell& c = m_detail_cells[index];
		if (--c.refs)
			continue;
		m_detail_map.erase(c.key);
		m_detail_free.push_back(index);
	}
	cells.clear();
}

float CSgi::CellHemi(u32 cell)
{
	DetailCell& c = m_detail_cells[cell];
	if (c.cycle != m_details_cycle)
	{
		c.hemi = Hemi(c.sky + m_details_sun_weight * blend_hours(c.sun, m_details_h0, m_details_h1, m_details_w0,
		                                                           m_details_w1));
		c.cycle = m_details_cycle;
	}
	return c.hemi;
}

void CSgi::WriteDetail(u32 slot)
{
	Slot& S = RImplementation.Details->cache_pool[slot];
	DetailEntry& e = m_details[slot];
	xr_vector<u32> cells;
	for_items(S, [&](SlotItem& item, u32 id)
	{
		Fvector p, n;
		DetailLookupPoint(item.mRotY.c, item.normal, item_point(item, id, false), item_point(item, id, true), p, n, false);
		const u32 cell = DetailCellAt(p, n);
		cells.push_back(cell);
		if (m_detail_cells[cell].lit)
		{
			item.c_hemi = CellHemi(cell);
			item.sgi = SlotItem::SGI_BAKED;
		}
		else
			item.sgi = SlotItem::SGI_VANILLA;
	});
	// After the new ones, so cells the slot keeps are not looked up again.
	ReleaseCells(e.cells);
	e.cells = std::move(cells);
	e.sx = S.sx;
	e.sz = S.sz;
	e.done = true;
}

void CSgi::UpdateDetails()
{
	CDetailManager* details = RImplementation.Details;
	const bool on = m_gpu_ready && ps_r__sgi && ps_r__sgi_details && m_sky_up > 0.f && RImplementation.Target &&
		RImplementation.Target->sgi_available() && details && details->dtFS && g_pGameLevel;
	if (on != m_details_on)
	{
		if (!on)
			ReleaseDetails();
		m_details_on = on;
		m_details_cycling = false;
		m_details_time = Device.dwTimeGlobal - DETAIL_PERIOD_MS;
	}
	if (!on)
		return;
	Slot* pool = details->cache_pool;
	const u32 count = u32(dm_cache_size);
	if (pool != m_details_pool || m_details.size() != count)
	{
		// A new cache: its slots are unpacked anew with vanilla's hemi.
		m_details.clear();
		m_details.resize(count);
		m_detail_cells.clear();
		m_detail_free.clear();
		m_detail_map.clear();
		m_details_pool = pool;
		m_details_cycling = false;
	}
	if (!m_details_cycling && Device.dwTimeGlobal - m_details_time >= DETAIL_PERIOD_MS)
	{
		m_details_time = Device.dwTimeGlobal;
		m_details_sun_weight = SunBounceWeight();
		SunHours(m_details_h0, m_details_h1, m_details_w0, m_details_w1);
		++m_details_cycle;
		m_details_cycling = true;
		m_details_next = 0;
	}
	if (m_details_cycling)
	{
		const u32 end = _min(count, m_details_next + DETAILS_PER_FRAME);
		for (; m_details_next < end; ++m_details_next)
		{
			Slot& S = pool[m_details_next];
			const DetailEntry& e = m_details[m_details_next];
			if (!e.done || !ready(S) || e.sx != S.sx || e.sz != S.sz || unpacked(S))
				continue;
			u32 j = 0;
			for_items(S, [&](SlotItem& item, u32)
			{
				const u32 cell = e.cells[j++];
				if (item.sgi == SlotItem::SGI_BAKED)
					item.c_hemi = CellHemi(cell);
			});
		}
		if (m_details_next >= count)
			m_details_cycling = false;
	}
	// Slots unpacked since their items were written, nearest first.
	const Fvector& eye = Device.vCameraPosition;
	m_details_order.clear();
	for (u32 i = 0; i < count; ++i)
	{
		Slot& S = pool[i];
		if (!ready(S))
			continue;
		const DetailEntry& e = m_details[i];
		if (!e.done || e.sx != S.sx || e.sz != S.sz || unpacked(S))
		{
			Fvector centre;
			S.vis.box.getcenter(centre);
			m_details_order.push_back({centre.distance_to_sqr(eye), i});
		}
	}
	if (m_details_order.empty())
		return;
	std::sort(m_details_order.begin(), m_details_order.end());
	const u64 end = CPU::QPC() + CPU::qpc_freq * DETAIL_BUDGET_MS / 1000;
	for (const std::pair<float, u32>& o : m_details_order)
	{
		WriteDetail(o.second);
		if (CPU::QPC() >= end)
			break;
	}
}

void CSgi::LogDetail(const Fvector& p) const
{
	CDetailManager* details = RImplementation.Details;
	if (!m_details_on || !details || details->cache_pool != m_details_pool)
	{
		Msg("SGI: detail objects not lit from the bake (r__sgi_details %d)", ps_r__sgi_details);
		return;
	}
	for (u32 i = 0, count = u32(m_details.size()); i < count; ++i)
	{
		Slot& S = details->cache_pool[i];
		const Fbox& b = S.vis.box;
		if (!ready(S) || p.x < b.min.x || p.x > b.max.x || p.z < b.min.z || p.z > b.max.z)
			continue;
		const DetailEntry& e = m_details[i];
		const bool current = e.done && e.sx == S.sx && e.sz == S.sz && !unpacked(S);
		DetailSlot& DS = details->QueryDB(S.sx, S.sz);
		u32 items = 0, baked = 0, vanilla = 0, nearest_index = 0, nearest_id = 0;
		const SlotItem* nearest = nullptr;
		float best = flt_max;
		for_items(S, [&](SlotItem& item, u32 id)
		{
			baked += item.sgi == SlotItem::SGI_BAKED ? 1 : 0;
			vanilla += item.sgi == SlotItem::SGI_VANILLA ? 1 : 0;
			const float d2 = item.mRotY.c.distance_to_sqr(p);
			if (d2 < best)
			{
				best = d2;
				nearest = &item;
				nearest_index = items;
				nearest_id = id;
			}
			++items;
		});
		Msg("SGI: detail slot %d %d, x %.2f .. %.2f, z %.2f .. %.2f: %s; %u items, %u lit from the bake, %u keep "
		    "vanilla; vanilla hemi %.3f",
		    S.sx, S.sz, b.min.x, b.max.x, b.min.z, b.max.z, current ? "written" : "waiting", items, baked, vanilla,
		    DS.r_qclr(DS.c_hemi, 15));
		if (!nearest)
			return;
		const Fvector& q = nearest->mRotY.c;
		const LPCSTR state = nearest->sgi == SlotItem::SGI_BAKED ? "baked" :
			nearest->sgi == SlotItem::SGI_VANILLA ? "vanilla" : "as unpacked";
		Msg("  item nearest the point: %u at %.3f %.3f %.3f (%.2f m off), normal %.3f %.3f %.3f, hemi %.4f (%s)",
		    nearest_index, q.x, q.y, q.z, _sqrt(best), nearest->normal.x, nearest->normal.y, nearest->normal.z,
		    nearest->c_hemi, state);
		Fvector lp, ln;
		DetailLookupPoint(q, nearest->normal, item_point(*nearest, nearest_id, false), item_point(*nearest, nearest_id, true),
		                  lp, ln, true);
		if (!current || nearest_index >= e.cells.size())
			return;
		const DetailCell& c = m_detail_cells[e.cells[nearest_index]];
		Msg("  its cell: %u items, looked up at %.3f %.3f %.3f, normal %.3f %.3f %.3f: %s, sky V %.5f, hemi %.4f; that "
		    "lookup again:",
		    c.refs, c.p.x, c.p.y, c.p.z, c.n.x, c.n.y, c.n.z, c.lit ? "baked light" : "none", c.sky, c.hemi);
		float sky, sun[sgi::SUN_HOURS];
		if (!GroundLight(c.p, c.n, sky, sun, true))
			Msg("  no baked light found");
		return;
	}
	Msg("SGI: no unpacked detail slot over %.2f %.2f", p.x, p.z);
}

void CSgi::ReleaseDetails()
{
	CDetailManager* details = RImplementation.Details;
	if (details && details->dtFS && details->cache_pool == m_details_pool)
	{
		Slot* pool = details->cache_pool;
		for (u32 i = 0, count = _min(u32(m_details.size()), u32(dm_cache_size)); i < count; ++i)
		{
			Slot& S = pool[i];
			if (!ready(S))
				continue;
			DetailSlot& DS = details->QueryDB(S.sx, S.sz);
			const float vanilla = DS.r_qclr(DS.c_hemi, 15);
			for_items(S, [&](SlotItem& item, u32)
			{
				if (item.sgi == SlotItem::SGI_BAKED)
					item.c_hemi = vanilla;
				item.sgi = SlotItem::SGI_UNPACKED;
			});
		}
	}
	m_details.clear();
	m_detail_cells.clear();
	m_detail_free.clear();
	m_detail_map.clear();
	m_details_pool = nullptr;
	m_details_on = false;
	m_details_cycling = false;
}
