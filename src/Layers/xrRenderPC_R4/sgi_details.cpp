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
		Fmatrix xform;
		xform.setHPB(item.hpb.x, item.hpb.y, item.hpb.z);
		xform.translate_over(item.pos);
		xform.transform_tiny(placed, local);
		return placed;
	}

	// The detail shaders take the sun flag from the sign of c_hemi (DetailManager_Decompress).
	float signed_hemi(float hemi, float sign_of)
	{
		return sign_of < 0.f ? -(hemi + EPS) : hemi + EPS;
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

bool CSgi::GroundLight(const Fvector& p, const Fvector& n, float& sky, float* sun) const
{
	if (!InBakedBox(p))
		return false;
	SgiRay ray;
	if (!LookupHit(p, n, ray) && !LookupPoints(p, n, ray))
		return false;
	sky = sh_visibility(ray.sky, ray.n);
	for (u32 h = 0; h < sgi::SUN_HOURS; ++h)
		sun[h] = ray.sun[h];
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
	u32 tri;
	if (!TraceCform(from, dir, dist - DETAIL_ROOT_MARGIN, tri, t))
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
                             Fvector& p, Fvector& n) const
{
	p = root;
	n = normal;
	n.normalize_safe();
	float t;
	if (DetailHit(root, middle, p, n, t) != 1)
		DetailHit(root, top, p, n, t);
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
	c.lit = GroundLight(p, n, c.sky, c.sun);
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
		DetailLookupPoint(item.pos, item.normal, item_point(item, id, false), item_point(item, id, true), p, n);
		const u32 cell = DetailCellAt(p, n);
		cells.push_back(cell);
		if (m_detail_cells[cell].lit)
		{
			item.c_hemi = signed_hemi(CellHemi(cell), item.c_hemi);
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
					item.c_hemi = signed_hemi(CellHemi(cell), item.c_hemi);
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
					item.c_hemi = signed_hemi(vanilla, item.c_hemi);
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
