#include "stdafx.h"
#include "sgi_bake_cmd.h"
#include "sgi.h"
#include "sgi_bounce.h"
#include "sgi_bake.h"

#include "../xrRender/light.h"
#include "../xrRender/xrRender_console.h"

#include "../../xrEngine/GameMtlLib.h"
#include "../../xrEngine/IGame_Level.h"
#include "../../xrEngine/xr_collide_form.h"
#include "../../xrCDB/xrXRC.h"

#include <algorithm>

namespace
{
	const float POINT_LIFT = .06f; // a panel's point above its surface, as the transfer bake lifts a lattice panel's
	const float POINT_PROBE = .05f; // the ray to a piece's surface starts and ends this far beyond its slab
	const float POINT_FACING = .5f; // the surface found is the piece's: normals this close
}

bool CSgi::ColourEntryCell(u32 entry, Ivector3& cell, u32& axis) const
{
	using namespace sgi;
	if (m_colour_first.empty() || entry >= m_data.colour.entries.size())
		return false;
	const u32 slot =
		u32(std::upper_bound(m_colour_first.begin(), m_colour_first.end(), entry) - m_colour_first.begin()) - 1;
	const ColourBlock& block = m_data.colour.blocks[slot / COLOUR_AXES];
	axis = slot % COLOUR_AXES;
	u64 mask = block.mask[axis];
	for (u32 before = entry - m_colour_first[slot]; before && mask; --before)
		mask &= mask - 1;
	if (!mask)
		return false;
	unsigned long bit;
	_BitScanForward64(&bit, mask);
	const int dim = int(COLOUR_BLOCK_DIM);
	cell.set(block.coord.x * dim + int(bit) % dim, block.coord.y * dim + int(bit) / dim % dim,
	         block.coord.z * dim + int(bit) / (dim * dim));
	return true;
}

sgi::TransferPanel CSgi::BouncePanel(u32 pi) const
{
	using namespace sgi;
	const Transfer& T = m_data.transfer;
	if (pi < T.outdoor_panels)
		return T.panels[pi];
	const u32 k = pi - T.outdoor_panels;
	const TransferPiece& piece = T.pieces[k];
	const Fvector normal = UnpackNormal(piece.packed);
	TransferPanel panel = {};
	for (u32& node : panel.node)
		node = T.outdoor_nodes + k;
	panel.normal = normal;
	panel.area = piece.area;
	panel.albedo = piece.albedo;
	if (!m_bounce || !m_bounce->outdoor || !piece.mask)
		return panel;
	const u32 entry = u32(std::upper_bound(T.entry_first.begin(), T.entry_first.end(), k) - T.entry_first.begin()) - 1;
	Ivector3 cell;
	u32 axis;
	if (!ColourEntryCell(entry, cell, axis))
		return panel;
	panel.group = axis;
	// Its squares, those nearest the middle of them first.
	struct Square
	{
		float u, v, off;
	};
	Square squares[PIECE_MASK * PIECE_MASK];
	u32 count = 0;
	float mu = 0.f, mv = 0.f;
	for (u32 bit = 0; bit < PIECE_MASK * PIECE_MASK; ++bit)
		if ((piece.mask >> bit) & 1)
		{
			squares[count] = {float(bit % PIECE_MASK) + .5f, float(bit / PIECE_MASK) + .5f, 0.f};
			mu += squares[count].u;
			mv += squares[count].v;
			++count;
		}
	mu /= float(count);
	mv /= float(count);
	for (u32 i = 0; i < count; ++i)
		squares[i].off = _sqr(squares[i].u - mu) + _sqr(squares[i].v - mv);
	std::sort(squares, squares + count, [](const Square& x, const Square& y) { return x.off < y.off; });
	const float size = m_data.colour.cell, step = size / float(PIECE_MASK);
	const u32 main = axis / 2;
	u32 a, b;
	RegionAxes(main, a, b);
	const Fvector down = Fvector().invert(normal);
	for (u32 i = 0; i < count; ++i)
	{
		// The point of its plane over the square's middle.
		Fvector on;
		on[a] = squares[i].u * step;
		on[b] = squares[i].v * step;
		on[main] = (piece.offset - normal[a] * on[a] - normal[b] * on[b]) / normal[main];
		on.x += float(cell.x) * size;
		on.y += float(cell.y) * size;
		on.z += float(cell.z) * size;
		if (!i)
			panel.point.mad(on, normal, POINT_LIFT);
		Fvector from;
		from.mad(on, normal, piece.hi + POINT_PROBE);
		u32 tri;
		float t;
		if (!g_pGameLevel || !TraceCform(from, down, piece.hi - piece.lo + 2.f * POINT_PROBE, tri, t))
			continue;
		const CDB::TRI& found = g_pGameLevel->ObjectSpace.GetStaticTris()[tri];
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
		Fvector facing;
		facing.mknormal(verts[found.verts[0]], verts[found.verts[1]], verts[found.verts[2]]);
		if (facing.dotproduct(normal) < POINT_FACING)
			continue;
		panel.point.mad(from, down, t).mad(normal, POINT_LIFT);
		break;
	}
	return panel;
}

void CSgi::BouncePanelsNear(const Fvector& centre, float radius, xr_vector<u32>& panels) const
{
	using namespace sgi;
	const Transfer& T = m_data.transfer;
	for (u32 pi = 0; pi < T.outdoor_panels; ++pi)
		if (T.panels[pi].point.distance_to_sqr(centre) < radius * radius)
			panels.push_back(pi);
	if (!m_bounce || !m_bounce->outdoor || m_colour_first.empty())
		return;
	// The pieces of the cells in reach: a piece's point lies in its cell or just outside it.
	const float size = m_data.colour.cell, reach = radius + .5f;
	const int dim = int(COLOUR_BLOCK_DIM);
	auto outside = [&](const Ivector3& low, int cells)
	{
		float d2 = 0.f;
		for (u32 k = 0; k < 3; ++k)
		{
			const float lo = float(low[k]) * size, hi = float(low[k] + cells) * size;
			d2 += _sqr(_max(_max(lo - centre[k], centre[k] - hi), 0.f));
		}
		return d2 > reach * reach;
	};
	for (u32 bi = 0; bi < m_data.colour.blocks.size(); ++bi)
	{
		const ColourBlock& block = m_data.colour.blocks[bi];
		const Ivector3 first = {block.coord.x * dim, block.coord.y * dim, block.coord.z * dim};
		if (outside(first, dim))
			continue;
		for (u32 axis = 0; axis < COLOUR_AXES; ++axis)
		{
			u32 entry = m_colour_first[size_t(bi) * COLOUR_AXES + axis];
			for (u64 mask = block.mask[axis]; mask; mask &= mask - 1, ++entry)
			{
				unsigned long bit;
				_BitScanForward64(&bit, mask);
				const Ivector3 cell = {first.x + int(bit) % dim, first.y + int(bit) / dim % dim,
				                       first.z + int(bit) / (dim * dim)};
				if (outside(cell, 1) || entry + 1 >= T.entry_first.size())
					continue;
				for (u32 k = T.entry_first[entry]; k < T.entry_first[entry + 1]; ++k)
					if (BouncePanel(T.outdoor_panels + k).point.distance_to_sqr(centre) < radius * radius)
						panels.push_back(T.outdoor_panels + k);
			}
		}
	}
}

void CSgi::LogBounce(const Fvector& ahead)
{
	Bounce* B = m_bounce;
	if (!B)
	{
		Msg("SGI: no light transfer loaded");
		return;
	}
	const double ms = 1000. / double(CPU::qpc_freq);
	Msg("SGI: bounce: %u frames since the last call, %.3f ms a frame, the longest %.3f ms, %.1f rays a frame; %u "
	    "lights tracked, %u panels lit directly",
	    B->stat_frames, B->stat_frames ? double(B->stat_ticks) * ms / double(B->stat_frames) : 0.,
	    double(B->stat_worst) * ms, B->stat_frames ? double(B->stat_rays) / double(B->stat_frames) : 0.,
	    u32(B->lights.size()), u32(B->direct_set.size()));
	{
		const double frames = double(_max(B->stat_frames, 1u));
		auto part = [&](u32 k) { return double(B->stat_part[k]) * ms / frames; };
		Msg("  of it: finding the lights %.3f ms, rays %.3f, sums %.3f, the nodes' light %.3f, following it %.3f, "
		    "upload %.3f",
		    part(Bounce::STAT_FIND), part(Bounce::STAT_RAYS), part(Bounce::STAT_SUMS), part(Bounce::STAT_NODES),
		    part(Bounce::STAT_FOLLOW), part(Bounce::STAT_UPLOAD));
		Msg("  a frame: %.2f lights summed, %.2f changed colour alone, %.0f shares put into or taken out of nodes, "
		    "%.0f nodes followed (%u moving, %u lit now), %.1f rows uploaded; %u lights found, %u lost",
		    double(B->stat_summed) / frames, double(B->stat_recoloured) / frames, double(B->stat_shares) / frames,
		    double(B->stat_followed) / frames, B->moving_count, B->lit_nodes, double(B->stat_rows) / frames,
		    u32(B->stat_found), u32(B->stat_lost));
	}
	{
		// The nodes' light against a sum over all the lights, and the shown light of the nodes at rest against it.
		const Fvector none = {0.f, 0.f, 0.f};
		xr_vector<Fvector> sum(m_data.transfer.nodes, none);
		for (const Bounce::Light& l : B->lights)
			for (u32 k = 0; k < l.nodes.size(); ++k)
				for (u32 c = 0; c < 3; ++c)
					sum[l.nodes[k]][c] += float(l.gains[k].rgb[c]) * SGI_BOUNCE_GAIN * l.colour[c];
		auto apart = [](const Fvector& a, const Fvector& b)
		{
			const float d = _max(_max(_abs(a.x - b.x), _abs(a.y - b.y)), _abs(a.z - b.z));
			return d / _max(_max(_max(b.x, b.y), b.z), 1e-3f);
		};
		float worst_light = 0.f, worst_shown = 0.f;
		u32 off_light = 0, off_shown = 0, lit = 0;
		for (u32 n = 0; n < m_data.transfer.nodes; ++n)
		{
			const u32* held = B->nodes[n].light;
			const Fvector light = {float(held[0]) * SGI_BOUNCE_LIGHT, float(held[1]) * SGI_BOUNCE_LIGHT,
			                       float(held[2]) * SGI_BOUNCE_LIGHT};
			const float d = apart(light, sum[n]);
			worst_light = _max(worst_light, d);
			off_light += d > 1e-3f;
			lit += sum[n].x + sum[n].y + sum[n].z > 0.f;
			if (B->Moving(n))
				continue;
			const float e = apart(B->nodes[n].shown, sum[n]);
			worst_shown = _max(worst_shown, e);
			off_shown += e > 2e-3f;
		}
		Msg("  check: %u nodes lit by a sum over all the lights; the kept light is at most %.2g of it, or of 0.001 "
		    "where it is less, away (%u nodes over 0.001), the shown light of the nodes at rest at most %.2g (%u over "
		    "0.002)",
		    lit, worst_light, off_light, worst_shown, off_shown);
	}
	{
		// What the lit panels give off in all, and per square metre of them.
		double flux = 0., area = 0.;
		for (u32 pi : B->direct_set)
		{
			flux += double(sgi::Luminance(B->direct[pi])) * m_data.transfer.PanelArea(pi);
			area += m_data.transfer.PanelArea(pi);
		}
		Msg("  the lit panels: %.1f m2, radiosity x area %.4f, mean radiosity %.4f", area, flux,
		    area > 0. ? flux / area : 0.);
	}
	for (Bounce::Light& l : B->lights)
	{
		size_t hits = 0;
		for (const xr_vector<Bounce::Hit>& set : l.hits)
			hits += set.size();
		Msg("  %s %s at %.2f %.2f %.2f range %.1f: %u rays in %u sets, %u valid, %s; %u hits kept, %u panels "
		    "lit, %u nodes reached; summed %u times, its colour alone changed %u times, %s",
		    l.source->flags.bMoveable ? "carried" : "fixed", l.spot ? "spot" : "point", l.position.x, l.position.y,
		    l.position.z, l.source->range, l.rays, l.sets, l.valid,
		    l.still < l.sets ? "being traced" : "at rest", u32(hits), u32(l.lit.size()), u32(l.nodes.size()),
		    l.stat_summed, l.stat_recoloured, l.held[0] | l.held[1] | l.held[2] ? "held" : "not held");
		l.stat_summed = l.stat_recoloured = 0;
		if (l.spot || !g_pGameLevel || l.position.distance_to(Device.vCameraPosition) > 12.f)
			continue;
		// Where a near point light's rays end: test rays over the sphere, by the material and side of the triangle.
		struct End
		{
			u16 material;
			bool back, panel;
			u32 count;
			float sum_t, least, most;
		};
		xr_vector<End> ends;
		u32 left = 0, passed = 0;
		const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
		const u32 tests = 2048;
		for (u32 i = 0; i < tests; ++i)
		{
			const float y = 1.f - 2.f * (float(i) + .5f) / float(tests), r = _sqrt(_max(0.f, 1.f - y * y));
			const float phi = float(i) * 2.399963f;
			const Fvector dir = {r * _cos(phi), y, r * _sin(phi)};
			u32 tri;
			float t;
			const u32 before = m_see_through;
			const bool hit = TraceCform(l.position, dir, l.reach, tri, t, true);
			passed += m_see_through != before;
			if (!hit)
			{
				++left;
				continue;
			}
			Fvector n, q;
			n.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
			const bool back = n.dotproduct(dir) > 0.f;
			if (back)
				n.invert();
			q.mad(l.position, dir, t);
			u32 panel;
			const bool found = PanelAt(q, n, tri, panel);
			const u16 material = u16(tris[tri].material);
			End* e = nullptr;
			for (End& known : ends)
				if (known.material == material && known.back == back && known.panel == found)
					e = &known;
			if (!e)
			{
				ends.push_back({material, back, found, 0, 0.f, t, t});
				e = &ends.back();
			}
			e->count++;
			e->sum_t += t;
			e->least = _min(e->least, t);
			e->most = _max(e->most, t);
		}
		Msg("    %u test rays: %u met nothing within %.1f m, %u passed a see-through triangle; the others ended on:",
		    tests, left, l.reach, passed);
		std::sort(ends.begin(), ends.end(), [](const End& x, const End& y) { return x.count > y.count; });
		for (const End& e : ends)
			Msg("      %4u %s, its %s, %s: %.2f .. %.2f m, mean %.2f", e.count,
			    GMLib.GetMaterialByIdx(e.material)->m_Name.c_str(), e.back ? "back" : "front",
			    e.panel ? "a panel" : "no panel", e.least, e.most, e.sum_t / float(e.count));
	}
	B->stat_frames = 0;
	B->stat_ticks = B->stat_worst = B->stat_rays = 0;
	for (u64& part : B->stat_part)
		part = 0;
	B->stat_summed = B->stat_recoloured = B->stat_shares = B->stat_followed = B->stat_rows = 0;
	B->stat_found = B->stat_lost = 0;

	const sgi::Transfer& T = m_data.transfer;
	// The panels near the eye whose shown light moved most since the last call, in display levels.
	if (!B->stat_low.empty())
	{
		struct Swing
		{
			u32 panel;
			float low, high;
		};
		xr_vector<Swing> swings;
		const float g = B->with.gamma;
		xr_vector<u32> near_eye;
		BouncePanelsNear(Device.vCameraPosition, 8.f, near_eye);
		for (u32 pi : near_eye)
		{
			float low = 0.f, high = 0.f;
			for (u32 k = 0; k < 4; ++k)
			{
				const u32 node = T.PanelNode(pi, k);
				if (B->stat_high[node] < B->stat_low[node])
					continue;
				low += 255.f * powf(B->stat_low[node], 1.f / g) * .25f;
				high += 255.f * powf(B->stat_high[node], 1.f / g) * .25f;
			}
			if (high - low > 1.f)
				swings.push_back({pi, low, high});
		}
		std::sort(swings.begin(), swings.end(),
		          [](const Swing& a, const Swing& b) { return a.high - a.low > b.high - b.low; });
		Msg("  %u panels within 8 m moved by over 1 level since the last call; the most:", u32(swings.size()));
		for (u32 k = 0; k < swings.size() && k < 8; ++k)
		{
			const sgi::TransferPanel p = BouncePanel(swings[k].panel);
			Msg("    at %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m2: %.0f .. %.0f", p.point.x, p.point.y, p.point.z,
			    p.normal.x, p.normal.y, p.normal.z, p.area, swings[k].low, swings[k].high);
			if (k >= 3)
				continue;
			// The lit panels that give its first node the most now.
			struct Giver
			{
				u32 panel;
				float weight, light;
			};
			xr_vector<Giver> givers;
			float total = 0.f;
			for (u32 q : B->direct_set)
			{
				float weight = 0.f;
				sgi::TransferLinks(T, q, [&](u32 node, u8 byte)
				{
					if (node == p.node[0])
						weight = sgi::TransferWeight(byte);
					return node < p.node[0];
				});
				if (weight <= 0.f)
					continue;
				givers.push_back({q, weight, weight * sgi::Luminance(B->direct[q])});
				total += givers.back().light;
			}
			std::sort(givers.begin(), givers.end(), [](const Giver& a, const Giver& b) { return a.light > b.light; });
			for (u32 j = 0; j < givers.size() && j < 4; ++j)
			{
				const sgi::TransferPanel from = BouncePanel(givers[j].panel);
				Msg("      %.0f%% from %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m2, %.2f m off: link %.3f, lit to "
				    "level %.0f",
				    100.f * givers[j].light / _max(total, 1e-12f), from.point.x, from.point.y, from.point.z,
				    from.normal.x, from.normal.y, from.normal.z, from.area, from.point.distance_to(p.point),
				    givers[j].weight, 255.f * powf(sgi::Luminance(B->direct[givers[j].panel]), 1.f / g));
			}
		}
	}
	B->stat_low.assign(T.nodes, flt_max);
	B->stat_high.assign(T.nodes, -flt_max);
	// The panel ahead, its nodes and the panels of its group in the columns beside it.
	u32 tri;
	float t;
	if (!g_pGameLevel || !TraceCform(Device.vCameraPosition, ahead, 50.f, tri, t))
		return;
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	Fvector n, q;
	n.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
	if (n.dotproduct(ahead) > 0.f)
		n.invert();
	q.mad(Device.vCameraPosition, ahead, t);
	u32 at;
	if (!PanelAt(q, n, tri, at))
	{
		Msg("  ahead at %.2f %.2f %.2f facing %.1f %.1f %.1f: no panel", q.x, q.y, q.z, n.x, n.y, n.z);
		return;
	}
	xr_vector<u16> shared(T.nodes, 0);
	for (u32 pi = 0; pi < T.PanelCount(); ++pi)
		for (u32 k = 0; k < 4; ++k)
			++shared[T.PanelNode(pi, k)];
	const float gamma = B->with.gamma;
	auto describe = [&](u32 pi, LPCSTR what, u32 common)
	{
		const sgi::TransferPanel p = BouncePanel(pi);
		string256 nodes = "";
		for (u32 k = 0; k < 4; ++k)
		{
			string64 one;
			xr_sprintf(one, " %u (x%u, %.0f)", p.node[k], u32(shared[p.node[k]]),
			           255.f * powf(sgi::Luminance(B->nodes[p.node[k]].shown), 1.f / gamma));
			xr_strcat(nodes, one);
		}
		const Fvector albedo = B->Albedo(T, pi);
		Msg("  %s panel %u: column %d %d group %u, %.2f m2, point %.2f %.2f %.2f, albedo %.3f %.3f %.3f (%.3f), lit "
		    "directly to level %.0f; nodes (panels on it, level):%s; %u in common",
		    what, pi, p.column[0], p.column[1], p.group, p.area, p.point.x, p.point.y, p.point.z, albedo.x, albedo.y,
		    albedo.z, sgi::Luminance(albedo), 255.f * powf(sgi::Luminance(B->direct[pi]), 1.f / gamma), nodes, common);
	};
	Msg("  ahead at %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m away:", q.x, q.y, q.z, n.x, n.y, n.z, t);
	describe(at, "the", 4);
	if (at >= T.outdoor_panels && !T.entry_first.empty())
	{
		// An outdoor piece: the pieces of its entry and where it continues.
		using namespace sgi;
		const u32 piece = at - T.outdoor_panels;
		const u32 entry = u32(std::upper_bound(T.entry_first.begin(), T.entry_first.end(), piece) -
		                      T.entry_first.begin()) - 1;
		const float cell = m_data.colour.cell;
		Ivector3 here = {0, 0, 0};
		u32 axis = 0;
		ColourEntryCell(entry, here, axis);
		Fvector local;
		local.set(q.x - float(here.x) * cell, q.y - float(here.y) * cell, q.z - float(here.z) * cell);
		auto level = [&](u32 k)
		{
			return 255.f * powf(Luminance(B->nodes[T.outdoor_nodes + k].shown), 1.f / gamma);
		};
		Msg("  its entry %u, cell %d %d %d axis %u, has %u pieces; the point is at %.2f %.2f %.2f of the cell:", entry,
		    here.x, here.y, here.z, axis, T.entry_first[entry + 1] - T.entry_first[entry], local.x, local.y, local.z);
		for (u32 k = T.entry_first[entry]; k < T.entry_first[entry + 1]; ++k)
		{
			const TransferPiece& p = T.pieces[k];
			const Fvector normal = UnpackNormal(p.packed);
			float slab;
			const float dist = PieceDistance(p, axis, local, cell, slab);
			Msg("    %spiece %u: %.2f m2, normal %.2f %.2f %.2f offset %.3f slab %.3f .. %.3f, %u mask squares, level "
			    "%.1f; the point %.3f off its slab, %.3f off it",
			    k == piece ? "this " : "", k, p.area, normal.x, normal.y, normal.z,
			    p.offset, p.lo, p.hi, BitCount(p.mask), level(k), slab, dist);
		}
		for (int dz = -1; dz <= 1; ++dz)
			for (int dy = -1; dy <= 1; ++dy)
				for (int dx = -1; dx <= 1; ++dx)
				{
					if (!dx && !dy && !dz)
						continue;
					const ColourEntry* e = ColourEntryAt({here.x + dx, here.y + dy, here.z + dz}, axis);
					if (!e)
						continue;
					const u32 other = u32(e - m_data.colour.entries.data());
					const u32 count = T.entry_first[other + 1] - T.entry_first[other];
					const u32 to = T.pieces[piece].link[PieceSlot(dx, dy, dz)];
					string256 areas = "";
					for (u32 k = T.entry_first[other]; k < T.entry_first[other + 1]; ++k)
					{
						string32 one;
						xr_sprintf(one, " %.2f (%.0f)", T.pieces[k].area, level(k));
						xr_strcat(areas, one);
					}
					string32 link = "no link";
					if (to != PIECE_NONE)
						xr_sprintf(link, "its piece %u of %u", to, count);
					Msg("    cell %+d %+d %+d: %s; its pieces, m2 (level):%s", dx, dy, dz, link, areas);
				}
	}
	if (at >= T.outdoor_panels)
		return;
	const sgi::TransferPanel& here = T.panels[at];
	u32 listed = 0;
	for (u32 pi = 0; pi < T.outdoor_panels && listed < 12; ++pi)
	{
		const sgi::TransferPanel& p = T.panels[pi];
		if (pi == at || p.group != here.group || _abs(p.column[0] - here.column[0]) > 1 ||
			_abs(p.column[1] - here.column[1]) > 1 || p.point.distance_to(here.point) > 1.6f)
			continue;
		u32 common = 0;
		for (u32 k = 0; k < 4; ++k)
			for (u32 m = 0; m < 4; ++m)
				common += p.node[k] == here.node[m] ? 1 : 0;
		describe(pi, "beside:", common);
		++listed;
	}
}

namespace
{
	struct CheckRng
	{
		u32 state;
		float Next()
		{
			state = state * 747796405u + 2891336453u;
			u32 w = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
			w = (w >> 22u) ^ w;
			return float(w >> 8) * (1.f / 16777216.f);
		}
	};

	Fvector cosine_dir(const Fvector& n, CheckRng& rng)
	{
		Fvector side, up;
		side.crossproduct(n, _abs(n.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f));
		side.normalize();
		up.crossproduct(side, n);
		const float r = _sqrt(rng.Next()), phi = PI_MUL_2 * rng.Next();
		Fvector d;
		d.mul(n, _sqrt(_max(0.f, 1.f - r * r))).mad(side, r * _cos(phi)).mad(up, r * _sin(phi));
		return d;
	}
}

void CSgi::CheckBounce(LPCSTR args)
{
	using namespace sgi;
	const Bounce* B = m_bounce;
	if (!B || !g_pGameLevel)
	{
		Msg("SGI: no light transfer loaded");
		return;
	}
	float radius = 12.f;
	u32 most = 300, paths = 512;
	Fvector centre = Device.vCameraPosition;
	if (args && args[0])
		sscanf(args, "%f %u %u %f %f %f", &radius, &most, &paths, &centre.x, &centre.y, &centre.z);
	most = _max(most, 1u);
	paths = _max(paths, 16u);
	const u32 bounces = u32(_max(ps_r__sgi_bake_transfer_bounces, 1));
	const float LIFT = .06f, LEAK = 8.f;
	const Transfer& T = m_data.transfer;
	const float gamma = B->with.gamma;
	struct Lamp
	{
		Fvector position, direction, colour;
		float inv_range2, cos_edge, cos_core;
		bool spot, carried;
	};
	xr_vector<Lamp> lamps;
	for (const Bounce::Light& l : B->lights)
	{
		const light* L = l.source;
		Lamp lamp;
		lamp.position = L->position;
		lamp.direction = L->direction;
		lamp.colour.set(powf(_max(L->color.r, 0.f), gamma), powf(_max(L->color.g, 0.f), gamma),
		                powf(_max(L->color.b, 0.f), gamma));
		lamp.inv_range2 = 1.f / _sqr(L->range);
		lamp.spot = L->flags.type == IRender_Light::SPOT;
		lamp.carried = L->flags.bMoveable;
		lamp.cos_edge = _cos(L->cone * .5f);
		lamp.cos_core = _cos(L->cone * .5f * .7f);
		lamps.push_back(lamp);
	}
	const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
	const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();
	u64 rays = 0;
	// The lamps' light on a surface point, as UpdateBounce takes it, with a shadow ray each.
	xr_vector<Fvector> each(lamps.size()); // of the last call: per lamp
	auto direct = [&](const Fvector& q, const Fvector& n)
	{
		Fvector sum = {0.f, 0.f, 0.f};
		Fvector from;
		from.mad(q, n, LIFT);
		for (u32 k = 0; k < lamps.size(); ++k)
		{
			const Lamp& lamp = lamps[k];
			each[k].set(0.f, 0.f, 0.f);
			Fvector to;
			to.sub(lamp.position, from);
			const float dist2 = to.square_magnitude();
			if (dist2 * lamp.inv_range2 >= 1.f || dist2 < 1e-6f)
				continue;
			const float dist = _sqrt(dist2);
			to.div(dist);
			float value = B->with.Falloff(dist2, lamp.inv_range2) * to.dotproduct(n);
			if (lamp.spot)
			{
				const float along = -to.dotproduct(lamp.direction);
				const float edge = clampr((along - lamp.cos_edge) / _max(lamp.cos_core - lamp.cos_edge, 1e-4f), 0.f,
				                          1.f);
				value *= edge * edge * (3.f - 2.f * edge);
			}
			if (value <= 0.f)
				continue;
			u32 tri;
			float t;
			++rays;
			if (TraceCform(lamp.position, Fvector().invert(to), _max(dist - .05f, 0.f), tri, t, true))
				continue;
			each[k].mul(lamp.colour, powf(value, gamma) * B->with.Cut(dist2, lamp.carried));
			sum.add(each[k]);
		}
		return sum;
	};

	xr_vector<u32> picked;
	BouncePanelsNear(centre, radius, picked);
	const u32 in_range = u32(picked.size());
	if (picked.size() > most)
	{
		xr_vector<u32> thinned(most);
		for (u32 k = 0; k < most; ++k)
			thinned[k] = picked[size_t(k) * picked.size() / most];
		picked.swap(thinned);
	}
	struct Row
	{
		u32 panel;
		float shown, all, panels, noise; // luminance; noise: two standard errors of all
		float held; // the paths with the panels' held light in place of the shadow rays'
	};
	xr_vector<Row> rows;
	struct Found
	{
		u32 lamp, panel;
		float light;
	};
	xr_vector<Found> found_by; // per first ray's end and lamp that lights it
	// Per panel the first rays ended on: the lamps' light there by the shadow rays, to hold against B->direct.
	xr_vector<double> lit_sum(T.PanelCount(), 0.);
	xr_vector<u32> lit_count(T.PanelCount(), 0);
	u32 enclosed = 0;
	CTimer timer;
	timer.Start();
	for (u32 pi : picked)
	{
		const TransferPanel panel = BouncePanel(pi);
		const u32 axis = panel.group / 2;
		const float at[2] = {axis == 0 ? panel.point.y : panel.point.x, axis == 2 ? panel.point.y : panel.point.z};
		const float tx = clampr(at[0] / T.column - float(panel.column[0]), 0.f, 1.f);
		const float ty = clampr(at[1] / T.column - float(panel.column[1]), 0.f, 1.f);
		Fvector low, high, shown;
		low.lerp(B->nodes[panel.node[0]].shown, B->nodes[panel.node[1]].shown, tx);
		high.lerp(B->nodes[panel.node[2]].shown, B->nodes[panel.node[3]].shown, tx);
		shown.lerp(low, high, ty);

		CheckRng rng = {pi * 2654435761u + 12345u};
		double sum_all = 0., sum_all2 = 0., sum_panels = 0., sum_held = 0.;
		u32 backs = 0;
		for (u32 p = 0; p < paths; ++p)
		{
			Fvector o, n = panel.normal;
			o.mad(panel.point, n, LIFT);
			Fvector through = {1.f, 1.f, 1.f};
			bool on_panels = true;
			float got_all = 0.f, got_panels = 0.f;
			for (u32 b = 0; b < bounces; ++b)
			{
				const Fvector dir = cosine_dir(n, rng);
				u32 tri;
				float t;
				++rays;
				if (!TraceCform(o, dir, 200.f, tri, t))
					break;
				Fvector tn;
				tn.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
				if (tn.dotproduct(dir) >= 0.f)
				{
					backs += b == 0 ? 1 : 0;
					break;
				}
				Fvector q;
				q.mad(o, dir, t);
				u32 hit_panel;
				const bool has_panel = PanelAt(q, tn, tri, hit_panel);
				const Fvector albedo = has_panel ? B->Albedo(T, hit_panel) : AlbedoAt(q, tn);
				on_panels = on_panels && has_panel;
				const Fvector light = direct(q, tn);
				if (b == 0 && has_panel)
				{
					lit_sum[hit_panel] += Luminance(Fvector().set(albedo.x * light.x, albedo.y * light.y,
					                                              albedo.z * light.z));
					++lit_count[hit_panel];
					for (u32 k = 0; k < lamps.size(); ++k)
						if (each[k].x + each[k].y + each[k].z > 0.f)
							found_by.push_back({k, hit_panel, Luminance(Fvector().set(
								                    albedo.x * each[k].x, albedo.y * each[k].y,
								                    albedo.z * each[k].z))});
				}
				if (has_panel)
				{
					const Fvector& d = B->direct[hit_panel];
					sum_held += Luminance(Fvector().set(through.x * d.x, through.y * d.y, through.z * d.z));
				}
				through.mul(albedo);
				const float value = Luminance(Fvector().set(through.x * light.x, through.y * light.y,
				                                             through.z * light.z));
				got_all += value;
				if (on_panels)
					got_panels += value;
				n = tn;
				o.mad(q, tn, LIFT);
			}
			sum_all += got_all;
			sum_all2 += double(got_all) * got_all;
			sum_panels += got_panels;
		}
		// Its point is inside the collision geometry: nothing to hold its light against.
		if (backs * 4 > paths)
		{
			++enclosed;
			continue;
		}
		Row row;
		row.panel = pi;
		row.shown = Luminance(shown);
		row.all = float(sum_all / paths);
		row.panels = float(sum_panels / paths);
		row.held = float(sum_held / paths);
		const double var = _max(sum_all2 / paths - _sqr(sum_all / paths), 0.);
		row.noise = 2.f * float(sqrt(var / paths));
		rows.push_back(row);
	}
	const float seconds = timer.GetElapsed_sec();

	const float scale = BounceScale();
	auto level = [&](float value) { return 255.f * powf(_max(value * scale, 0.f), 1.f / gamma); };
	double sum_shown = 0., sum_all = 0., sum_panels = 0., sum_held = 0.;
	xr_vector<float> diff, diff_transfer, diff_direct;
	xr_vector<u32> over, under;
	for (u32 k = 0; k < rows.size(); ++k)
	{
		const Row& r = rows[k];
		sum_shown += r.shown;
		sum_all += r.all;
		sum_panels += r.panels;
		sum_held += r.held;
		diff.push_back(level(r.shown) - level(r.all));
		diff_transfer.push_back(level(r.shown) - level(r.held));
		diff_direct.push_back(level(r.held) - level(r.all));
		if (level(r.shown) - level(r.all + r.noise) > LEAK)
			over.push_back(k);
		if (level(_max(r.all - r.noise, 0.f)) - level(r.shown) > LEAK)
			under.push_back(k);
	}
	std::sort(diff.begin(), diff.end());
	std::sort(diff_transfer.begin(), diff_transfer.end());
	std::sort(diff_direct.begin(), diff_direct.end());
	auto pct = [&](float p) { return diff.empty() ? 0.f : diff[size_t(p * float(diff.size() - 1))]; };
	auto pct_of = [&](const xr_vector<float>& set, float p)
	{
		return set.empty() ? 0.f : set[size_t(p * float(set.size() - 1))];
	};
	Msg("SGI: bounce check: %u of the %u panels within %.0f m of %.2f %.2f %.2f, %u paths of %u bounces each, %u "
	    "lights, %llu rays in %.1f s",
	    u32(rows.size()), in_range, radius, centre.x, centre.y, centre.z, paths, bounces, u32(lamps.size()), rays,
	    seconds);
	Msg("  %u more panels left out: over a quarter of the rays from their point met a back face of the collision "
	    "geometry",
	    enclosed);
	xr_vector<u32> worst_panels;
	{
		// The light the lamps put on the panels: what the shadow rays found on average against what is held.
		double found = 0., held = 0., apart = 0.;
		u32 count = 0;
		struct Worst
		{
			u32 panel;
			float found, held, weight;
		};
		xr_vector<Worst> worst;
		for (u32 pi = 0; pi < T.PanelCount(); ++pi)
		{
			if (lit_count[pi] < 8)
				continue;
			const float f = float(lit_sum[pi] / lit_count[pi]), h = Luminance(B->direct[pi]);
			const float w = float(lit_count[pi]);
			found += f * w;
			held += h * w;
			apart += _abs(f - h) * w;
			++count;
			worst.push_back({pi, f, h, _abs(f - h) * w});
		}
		std::sort(worst.begin(), worst.end(), [](const Worst& a, const Worst& b) { return a.weight > b.weight; });
		Msg("  the lamps' light on %u emitting panels, weighted by the rays that ended on them: held %.0f%% of what "
		    "the shadow rays found, apart by %.0f%% of it panel by panel",
		    count, found > 0. ? 100. * held / found : 0., found > 0. ? 100. * apart / found : 0.);
		for (u32 k = 0; k < worst.size() && k < 6; ++k)
		{
			const TransferPanel panel = BouncePanel(worst[k].panel);
			Msg("    at %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m2: held %.1f, found %.1f (display levels), %u rays",
			    panel.point.x, panel.point.y, panel.point.z, panel.normal.x, panel.normal.y, panel.normal.z,
			    panel.area, 255.f * powf(worst[k].held, 1.f / gamma), 255.f * powf(worst[k].found, 1.f / gamma),
			    lit_count[worst[k].panel]);
			worst_panels.push_back(worst[k].panel);
		}
	}
	{
		// Per lamp, over the same panels: its light held against what the shadow rays found.
		std::sort(found_by.begin(), found_by.end(), [](const Found& a, const Found& b)
		{
			return a.lamp != b.lamp ? a.lamp < b.lamp : a.panel < b.panel;
		});
		xr_vector<float> found_of(T.PanelCount(), 0.f);
		size_t at = 0;
		for (u32 k = 0; k < lamps.size(); ++k)
		{
			const Bounce::Light& l = B->lights[k];
			const size_t first = at;
			for (; at < found_by.size() && found_by[at].lamp == k; ++at)
				found_of[found_by[at].panel] += found_by[at].light;
			double found = 0., held = 0., apart = 0.;
			u32 ends = 0, lit = 0;
			for (u32 j = 0; j < l.valid; ++j)
				ends += u32(l.Valid(j).size());
			size_t place = 0;
			for (u32 pi = 0; pi < T.PanelCount(); ++pi)
			{
				if (lit_count[pi] < 8)
					continue;
				while (place < l.lit.size() && l.lit[place].first < pi)
					++place;
				float h = 0.f;
				if (place < l.lit.size() && l.lit[place].first == pi)
				{
					const Fvector& r = l.lit[place].second;
					h = Luminance(Fvector().set(r.x * l.colour.x, r.y * l.colour.y, r.z * l.colour.z));
					++lit;
				}
				const float f = found_of[pi] / float(lit_count[pi]), w = float(lit_count[pi]);
				found += f * w;
				held += h * w;
				apart += _abs(f - h) * w;
			}
			for (size_t i = first; i < at; ++i)
				found_of[found_by[i].panel] = 0.f;
			if (found <= 0. && held <= 0.)
				continue;
			Msg("    %s at %.2f %.2f %.2f, range %.1f, cone %.0f: %u of %u rays ended on panels, %u panels lit (%u of "
			    "them here); found %.3f, held %.0f%% of it, apart by %.0f%%; sets %u of %u",
			    l.spot ? "spot" : "point", lamps[k].position.x, lamps[k].position.y, lamps[k].position.z,
			    l.source->range, rad2deg(l.source->cone), ends, l.rays, u32(l.lit.size()), lit, found,
			    found > 0. ? 100. * held / found : 0., found > 0. ? 100. * apart / found : 0., l.valid, l.sets);
		}
	}
	// The worst panels: where rays from the lamp that lights each most end, against where its surface is.
	if (lamps.empty())
		worst_panels.clear();
	for (u32 w : worst_panels)
	{
		xr_vector<float> by_lamp(lamps.size(), 0.f);
		for (const Found& f : found_by)
			if (f.panel == w)
				by_lamp[f.lamp] += f.light;
		u32 k = 0;
		for (u32 j = 1; j < lamps.size(); ++j)
			if (by_lamp[j] > by_lamp[k])
				k = j;
		const Lamp& lamp = lamps[k];
		const Bounce::Light& l = B->lights[k];
		const TransferPanel wp = BouncePanel(w);
		float held = 0.f;
		for (const std::pair<u32, Fvector>& p : l.lit)
			if (p.first == w)
				held = Luminance(Fvector().set(p.second.x * l.colour.x, p.second.y * l.colour.y,
				                               p.second.z * l.colour.z));
		u32 ends = 0;
		for (u32 j = 0; j < l.valid; ++j)
			for (const Bounce::Hit& h : l.Valid(j))
				ends += h.panel == w ? 1 : 0;
		const u32 count = 65536;
		const float cos_half = lamp.spot ? lamp.cos_edge : -1.f;
		const Fvector axis = lamp.spot ? lamp.direction : Fvector().set(0.f, 1.f, 0.f);
		Fvector side, up;
		side.crossproduct(axis, _abs(axis.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f));
		side.normalize();
		up.crossproduct(side, axis);
		u32 cross = 0, before = 0, on = 0, past = 0, none = 0, to_it = 0, to_other = 0, to_none = 0, booked = 0;
		double off_plane = 0., off_point = 0.;
		xr_vector<u32> others;
		for (u32 i = 0; i < count; ++i)
		{
			const float along = 1.f - (float(i) + .5f) / float(count) * (1.f - cos_half);
			const float across = _sqrt(_max(0.f, 1.f - along * along)), phi = float(i) * 2.399963f;
			Fvector dir;
			dir.mul(axis, along).mad(side, across * _cos(phi)).mad(up, across * _sin(phi));
			u32 tri, panel = u32(-1);
			float t = 0.f;
			const bool hit = TraceCform(lamp.position, dir, l.source->range * 1.1f, tri, t, true);
			Fvector q, n;
			if (hit)
			{
				q.mad(lamp.position, dir, t);
				n.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
				if (n.dotproduct(dir) > 0.f)
					n.invert();
				if (!PanelAt(q, n, tri, panel))
					panel = u32(-1);
				if (panel == w)
				{
					++booked;
					Fvector d;
					d.sub(q, wp.point);
					const float h = d.dotproduct(wp.normal);
					off_plane += h;
					off_point += _sqrt(_max(d.square_magnitude() - h * h, 0.f));
				}
			}
			const float denom = dir.dotproduct(wp.normal);
			if (denom > -.02f)
				continue;
			const float tp = (Fvector().sub(wp.point, lamp.position).dotproduct(wp.normal) - LIFT) / denom;
			if (tp <= 0.f || Fvector().mad(lamp.position, dir, tp).distance_to(wp.point) > .3f)
				continue;
			++cross;
			if (!hit)
				++none;
			else if (t < tp - .1f)
				++before;
			else if (t > tp + .1f)
				++past;
			else
			{
				++on;
				if (panel == w)
					++to_it;
				else if (panel == u32(-1))
					++to_none;
				else
				{
					++to_other;
					others.push_back(panel);
				}
			}
		}
		Msg("    at %.2f %.2f %.2f: most of its light from the %s at %.2f %.2f %.2f (found %.1f, held %.1f levels; %u "
		    "of its rays end on it). Of %u rays from there %u cross its plane within 0.3 m of its point: %u stop "
		    "before, %u go on past, %u meet nothing, %u end there (its panel %u, another %u, none %u)",
		    wp.point.x, wp.point.y, wp.point.z, lamp.spot ? "spot" : "point", lamp.position.x, lamp.position.y,
		    lamp.position.z, 255.f * powf(by_lamp[k] / float(_max(lit_count[w], 1u)), 1.f / gamma),
		    255.f * powf(held, 1.f / gamma), ends, count, cross, before, past, none, on, to_it, to_other, to_none);
		Msg("      %u of the rays end on its panel anywhere: on average %.3f m off its plane, %.2f m from its point; "
		    "by its area and place %.0f would",
		    booked, booked ? off_plane / booked + LIFT : 0., booked ? off_point / booked : 0.,
		    wp.area * _max(-Fvector().sub(wp.point, lamp.position).normalize().dotproduct(wp.normal), 0.f) /
		    _max(lamp.position.distance_to_sqr(wp.point), .01f) /
		    (PI_MUL_2 * (1.f - cos_half) / float(count)));
		std::sort(others.begin(), others.end());
		for (size_t a = 0; a < others.size();)
		{
			size_t b = a;
			for (; b < others.size() && others[b] == others[a]; ++b)
			{
			}
			if (b - a >= 4)
			{
				const TransferPanel op = BouncePanel(others[a]);
				Msg("      %u of them on the panel at %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m2", u32(b - a),
				    op.point.x, op.point.y, op.point.z, op.normal.x, op.normal.y, op.normal.z, op.area);
			}
			a = b;
		}
	}
	Msg("  with the panels' held light in the paths in place of the shadow rays': %.4f (%.0f%% of the path traced); "
	    "shown is %.0f%% of that",
	    sum_held, sum_all > 0. ? 100. * sum_held / sum_all : 0., sum_held > 0. ? 100. * sum_shown / sum_held : 0.);
	Msg("  shown minus that, in display levels: p5 %.1f, p25 %.1f, p50 %.1f, p75 %.1f, p95 %.1f, least %.1f, most "
	    "%.1f; that minus the path traced: p5 %.1f, p25 %.1f, p50 %.1f, p75 %.1f, p95 %.1f, least %.1f, most %.1f",
	    pct_of(diff_transfer, .05f), pct_of(diff_transfer, .25f), pct_of(diff_transfer, .5f),
	    pct_of(diff_transfer, .75f), pct_of(diff_transfer, .95f), pct_of(diff_transfer, 0.f),
	    pct_of(diff_transfer, 1.f), pct_of(diff_direct, .05f), pct_of(diff_direct, .25f), pct_of(diff_direct, .5f),
	    pct_of(diff_direct, .75f), pct_of(diff_direct, .95f), pct_of(diff_direct, 0.f), pct_of(diff_direct, 1.f));
	Msg("  summed light: path traced %.4f; from surfaces with panels alone %.4f (%.0f%% of it); shown %.4f (%.0f%% of "
	    "the path traced)",
	    sum_all, sum_panels, sum_all > 0. ? 100. * sum_panels / sum_all : 0., sum_shown,
	    sum_all > 0. ? 100. * sum_shown / sum_all : 0.);
	Msg("  shown minus path traced, in display levels of 255 where nothing else lights the pixel: p5 %.1f, p25 %.1f, "
	    "p50 %.1f, p75 %.1f, p95 %.1f, least %.1f, most %.1f",
	    pct(.05f), pct(.25f), pct(.5f), pct(.75f), pct(.95f), pct(0.f), pct(1.f));
	auto list = [&](xr_vector<u32>& set, LPCSTR what, bool high)
	{
		std::sort(set.begin(), set.end(), [&](u32 a, u32 b)
		{
			const float da = level(rows[a].shown) - level(rows[a].all), db = level(rows[b].shown) - level(rows[b].all);
			return high ? da > db : da < db;
		});
		Msg("  %u panels %s the path traced light by more than %.0f levels beyond its noise", u32(set.size()), what,
		    LEAK);
		for (u32 k = 0; k < set.size() && k < 10; ++k)
		{
			const Row& r = rows[set[k]];
			const TransferPanel panel = BouncePanel(r.panel);
			Msg("    at %.2f %.2f %.2f facing %.1f %.1f %.1f: shown %.1f, path traced %.1f (%.1f to %.1f), from "
			    "panels alone %.1f, with the held light %.1f",
			    panel.point.x, panel.point.y, panel.point.z, panel.normal.x, panel.normal.y, panel.normal.z,
			    level(r.shown), level(r.all), level(_max(r.all - r.noise, 0.f)), level(r.all + r.noise),
			    level(r.panels), level(r.held));
		}
	};
	list(over, "above", true);
	list(under, "below", false);
	// A small check lists every panel.
	if (radius <= 2.f)
		for (const Row& r : rows)
		{
			const TransferPanel panel = BouncePanel(r.panel);
			Msg("  panel %u at %.2f %.2f %.2f facing %.1f %.1f %.1f, %.2f m2: shown %.1f, path traced %.1f (%.1f to "
			    "%.1f), with the held light %.1f",
			    r.panel, panel.point.x, panel.point.y, panel.point.z, panel.normal.x, panel.normal.y, panel.normal.z,
			    panel.area, level(r.shown), level(r.all), level(_max(r.all - r.noise, 0.f)), level(r.all + r.noise),
			    level(r.held));
		}
}

void CSgiBake::CmdBounceLights(LPCSTR args) const
{
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return;
	}
	float radius = 60.f, x, y;
	Fvector ahead = Device.vCameraDirection;
	char extra;
	const int read = args && args[0] ? sscanf(args, "%f %f %f %c", &radius, &x, &y, &extra) : 0;
	if (read == 3)
		ahead = sgi::ViewRay(x, y);
	else if (read != 0 && read != 1)
	{
		Msg("SGI: r__sgi_bounce_lights takes [radius in metres] [x y, a screen pixel]");
		return;
	}
	radius = _max(radius, 1.f);
	RImplementation.sgi.LogBounce(ahead);
	const Fvector eye = Device.vCameraPosition;
	xr_vector<ISpatialShared> found;
	g_SpatialSpaceLights->q_sphere(found, 0, STYPE_LIGHTSOURCE, eye, radius);
	struct Row
	{
		const light* L;
		float dist;
		float weight;
	};
	xr_vector<Row> rows;
	u32 by_kind[4] = {0, 0, 0, 0}; // point, spot, part of a shadowed point light, other
	u32 inactive = 0, level_static = 0, shadowed = 0, hud = 0;
	for (const ISpatialShared& spatial : found)
	{
		const light* L = (const light*)spatial->dcast_Light();
		if (!L)
			continue;
		if (L->flags.bStatic)
		{
			++level_static;
			continue;
		}
		if (!L->flags.bActive)
		{
			++inactive;
			continue;
		}
		const u32 kind = L->flags.type == IRender_Light::POINT ? 0 : L->flags.type == IRender_Light::SPOT ? 1 :
			L->flags.type == IRender_Light::OMNIPART ? 2 : 3;
		++by_kind[kind];
		shadowed += L->flags.bShadow ? 1 : 0;
		hud += L->flags.bHudMode ? 1 : 0;
		const float d = eye.distance_to(L->position);
		const float lum = .3f * L->color.r + .59f * L->color.g + .11f * L->color.b;
		rows.push_back({L, d, lum * L->range * L->range / _max(d * d, 1.f)});
	}
	std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) { return a.weight > b.weight; });
	Msg("SGI: lights within %.0f m of the eye %.2f %.2f %.2f: %u active (%u point, %u spot, %u parts, %u other; "
	    "%u shadowed, %u in HUD mode), %u inactive, %u of the level file",
	    radius, eye.x, eye.y, eye.z, u32(rows.size()), by_kind[0], by_kind[1], by_kind[2], by_kind[3], shadowed, hud,
	    inactive, level_static);
	for (const Row& r : rows)
	{
		const light* L = r.L;
		Msg("  %s%s%s%s at %.2f %.2f %.2f, %.1f m away, range %.2f, cone %.0f deg, colour %.3f %.3f %.3f, weight %.3f",
		    L->flags.type == IRender_Light::POINT ? "point" : L->flags.type == IRender_Light::SPOT ? "spot" :
		    L->flags.type == IRender_Light::OMNIPART ? "part" : "other",
		    L->flags.bShadow ? " shadowed" : "", L->flags.bHudMode ? " hud" : "",
		    L->flags.bVolumetric ? " volumetric" : "",
		    L->position.x, L->position.y, L->position.z, r.dist, L->range, rad2deg(L->cone), L->color.r, L->color.g,
		    L->color.b, r.weight);
	}

	// What a ray costs: the bare nearest cform hit, and CSgi::TraceRay with its light lookup, over one cone ahead.
	const u32 count = 4096;
	Fvector side, up;
	side.crossproduct(ahead, _abs(ahead.y) < .9f ? Fvector().set(0.f, 1.f, 0.f) : Fvector().set(1.f, 0.f, 0.f));
	side.normalize();
	up.crossproduct(side, ahead);
	const float cos_cone = _cos(deg2rad(32.5f));
	xr_vector<Fvector> dirs(count);
	for (u32 i = 0; i < count; ++i)
	{
		const float u = (float(i) + .5f) / float(count);
		const float phi = float(i) * 2.399963f;
		const float c = 1.f - u * (1.f - cos_cone);
		const float s = _sqrt(_max(0.f, 1.f - c * c));
		dirs[i].mul(ahead, c).mad(side, s * _cos(phi)).mad(up, s * _sin(phi));
	}
	CDB::MODEL* model = g_pGameLevel->ObjectSpace.GetStaticModel();
	xrXRC collider;
	collider.ray_options(CDB::OPT_ONLYNEAREST);
	u32 hits = 0;
	float far_sum = 0.f;
	CTimer timer;
	timer.Start();
	for (u32 i = 0; i < count; ++i)
	{
		collider.ray_query(model, eye, dirs[i], 20.f);
		if (collider.r_count())
		{
			++hits;
			far_sum += collider.r_begin()->range;
		}
	}
	const float bare = timer.GetElapsed_sec();
	u32 kinds[6] = {0, 0, 0, 0, 0, 0};
	timer.Start();
	for (u32 i = 0; i < count; ++i)
	{
		SgiRay ray;
		RImplementation.sgi.TraceRay(eye, dirs[i], ray, false);
		++kinds[ray.kind < 6 ? ray.kind : 5];
	}
	const float full = timer.GetElapsed_sec();
	Msg("SGI: %u rays in a 65 degree cone ahead, 20 m: bare cform ray %.2f us (%u hits, mean %.2f m); TraceRay %.2f us "
	    "(escape %u, back %u, matched %u, outdoor %u, unknown %u, points %u)",
	    count, bare / float(count) * 1e6f, hits, hits ? far_sum / float(hits) : 0.f, full / float(count) * 1e6f,
	    kinds[SgiRay::ESCAPE], kinds[SgiRay::BACK], kinds[SgiRay::MATCHED], kinds[SgiRay::OUTDOOR],
	    kinds[SgiRay::UNKNOWN], kinds[SgiRay::POINTS]);
}
