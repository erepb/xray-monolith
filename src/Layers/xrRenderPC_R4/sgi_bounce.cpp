#include "stdafx.h"
#include "sgi.h"
#include "sgi_bounce.h"
#include "blender_sgi.h"

#include "../xrRender/light.h"
#include "../xrRender/LightTrack.h"

#include "../../xrEngine/IGame_Level.h"

#include <algorithm>

namespace
{
	const float LIGHT_RADIUS = 40.f; // lights this near the eye bounce
	const float LIGHT_MIN_RANGE = 1.f;
	// A light that bounces now is ranked this many times its weight: another takes its place only by that much.
	const float LIGHT_KEEP = 1.5f;
	const float LIGHT_RANGE = .1f; // the share a light's range changes by before its bounce is summed again
	const float SPOT_CORE = .7f; // share of a spot light's half angle at full strength; it falls to zero at the edge
	const float SETTLE = .08f; // seconds the shown bounce takes to follow
	// The shown light of a node becomes its light once it is this share of it, and this much, away.
	const float SETTLED = 1.f / 1024.f;
	const float SETTLED_FLOOR = 3e-8f;
	// A light is sampled by rays from it in directions of equal solid angle over its cone or sphere, traced as ray
	// sets that each cover it thinly; its bounce is the mean of its valid sets. A light that changed keeps its WINDOW
	// latest sets; one at rest is traced until every set is of where it is, then no more.
	// A spot light's directions are a sequence any run of which covers its cone evenly: one that changes goes round
	// the first WINDOW sets, one at rest adds the others.
	const u32 SPOT_RAYS = 1024;
	const u32 SPOT_SET_RAYS = 32;
	const float SPOT_STEP_ALONG = .7548776662f, SPOT_STEP_AROUND = .5698402910f; // the sequence's, a ray
	// Spot lights traced a frame, one set each: those not through their round first, then those waiting longest.
	const u32 SPOT_LIGHTS = 4;
	const float POINT_DENSITY = 64.f; // a point light's rays per square metre of range, at least
	const u32 POINT_SET_RAYS = 128;
	const u32 WINDOW = SGI_BOUNCE_FRAMES;
	const float REACH = 1.1f; // rays go this many times the range, for a range that grows
	// A spot light counts as changed past these, from where its latest set was traced: a torch swaying in a still
	// hand keeps its sets.
	const float SPOT_MOVED = .03f; // metres,
	const float SPOT_TURNED = .99991f; // the cosine of its turn
	const float SPOT_CHANGED = .001f; // and the share of its cone
	const float POINT_MOVED = .05f; // metres a point light moves before it counts as changed
	const float RAY_SPREAD = 2.f; // a ray lights at most this many times the area of the panel it hits
	const float PICK_COS = .9f; // a cform hit is on a sample's surface: normals this close,
	const float PICK_OFF = .1f; // within the sample's slab and region and this many metres
	const float PICK_PIECE = .25f; // a cform hit is on an outdoor piece no further than this (sgi::PieceNear)

	// sgi::TransferWeight per byte.
	const float* link_weights()
	{
		static float table[256];
		static bool made = false;
		if (!made)
		{
			for (u32 b = 0; b < 256; ++b)
				table[b] = sgi::TransferWeight(b);
			made = true;
		}
		return table;
	}

	ID3DTexture2D* make_texture(u32 width, u32 height, DXGI_FORMAT format, const void* data, u32 pitch, bool updated)
	{
		D3D_TEXTURE2D_DESC desc;
		ZeroMemory(&desc, sizeof(desc));
		desc.Width = width;
		desc.Height = height;
		desc.MipLevels = 1;
		desc.ArraySize = 1;
		desc.Format = format;
		desc.SampleDesc.Count = 1;
		desc.Usage = updated ? D3D_USAGE_DEFAULT : D3D_USAGE_IMMUTABLE;
		desc.BindFlags = D3D_BIND_SHADER_RESOURCE;
		desc.CPUAccessFlags = 0;
		D3D_SUBRESOURCE_DATA init;
		init.pSysMem = data;
		init.SysMemPitch = pitch;
		init.SysMemSlicePitch = 0;
		ID3DTexture2D* surf = nullptr;
		R_CHK(HW.pDevice->CreateTexture2D(&desc, &init, &surf));
		return surf;
	}
}

void CSgi::ReleaseBounce()
{
	if (!m_bounce)
		return;
	if (m_bounce->tex_nodes)
	{
		m_bounce->tex_panel_of->surface_set(nullptr);
		m_bounce->tex_panels->surface_set(nullptr);
		m_bounce->tex_nodes->surface_set(nullptr);
		m_bounce->tex_entry_pieces->surface_set(nullptr);
		m_bounce->tex_pieces->surface_set(nullptr);
	}
	_RELEASE(m_bounce->nodes_surf);
	xr_delete(m_bounce);
}

void CSgi::UploadBounce(const xr_vector<u32>& texel_of)
{
	ReleaseBounce();
	const sgi::Transfer& T = m_data.transfer;
	if (!T.PanelCount() || !T.nodes || T.sample_panel.size() != texel_of.size() ||
		T.brick_first.size() != m_data.bricks.size() + 1)
		return;
	Bounce* B = m_bounce = xr_new<Bounce>();
	auto rows = [](u64 texels) { return u32((texels + ROW - 1) / ROW); };

	// Per sample texel its panel + 1.
	xr_vector<u32> panel_of(size_t(_max(rows(texel_of.size()), 1u)) * ROW, 0);
	u32 at = 0;
	B->brick_first.resize(m_data.bricks.size());
	for (u32 b = 0; b < m_data.bricks.size(); ++b)
	{
		B->brick_first[b] = at;
		const u32 first = T.brick_first[b], count = T.brick_first[b + 1] - first;
		for (size_t k = 0; k < m_data.bricks[b].samples.size(); ++k, ++at)
			if (T.sample_panel[at] < count)
				panel_of[texel_of[at]] = T.brick_panels[first + T.sample_panel[at]] + 1;
	}
	// The GPU reads the lattice's panels alone: an outdoor pixel finds its node by its colour grid entry.
	xr_vector<u32> panels(size_t(_max(rows(u64(T.outdoor_panels) * 2), 1u)) * ROW * 4, 0);
	for (u32 b = 0; b < 256; ++b)
		B->albedo_of[b] = sgi::UnpackAlbedo(b).x;
	B->albedo_unknown = FallbackAlbedo();
	for (u32 i = 0; i < T.outdoor_panels; ++i)
	{
		const sgi::TransferPanel& p = T.panels[i];
		u32* texel = &panels[size_t(i) * 8];
		for (u32 k = 0; k < 4; ++k)
			texel[k] = p.node[k];
		texel[4] = u32(p.column[0]);
		texel[5] = u32(p.column[1]);
		texel[6] = p.group;
	}
	B->outdoor = T.outdoor_count && T.outdoor_count < (1u << 24) && T.outdoor_entries == m_data.colour.entries.size();
	if (T.outdoor_count && !B->outdoor)
		Msg("! SGI: the light transfer's %u outdoor panels are of %u colour grid entries, the scene has %u: outdoor "
		    "surfaces get no bounced light; bake the transfer again",
		    T.outdoor_count, T.outdoor_entries, u32(m_data.colour.entries.size()));
	// Per colour grid entry its first piece and, above bit 24, their number. Per piece two texels: normal, plane
	// offset, slab below | above << 16 in millimetres, links 18-25; mask low, mask high, links 0-8, links 9-17.
	const u32 piece_count = B->outdoor ? T.outdoor_count : 0;
	xr_vector<u32> entry_pieces(size_t(_max(rows(B->outdoor ? T.outdoor_entries : 0), 1u)) * ROW, 0);
	xr_vector<u32> pieces(size_t(_max(rows(u64(piece_count) * 2), 1u)) * ROW * 4, 0);
	if (B->outdoor)
		for (u32 e = 0; e < T.outdoor_entries; ++e)
			entry_pieces[e] = T.entry_first[e] | ((T.entry_first[e + 1] - T.entry_first[e]) << 24);
	for (u32 i = 0; i < piece_count; ++i)
	{
		const sgi::TransferPiece& p = T.pieces[i];
		u32 links[3] = {0, 0, 0};
		for (u32 k = 0; k < sgi::PIECE_LINKS; ++k)
			links[k / 9] |= u32(p.link[k]) << (k % 9 * 3);
		u32* texel = &pieces[size_t(i) * 8];
		texel[0] = p.packed;
		CopyMemory(&texel[1], &p.offset, sizeof(float));
		texel[2] = u32(-p.lo * 1000.f + .5f) | (u32(p.hi * 1000.f + .5f) << 16);
		texel[3] = links[2];
		texel[4] = u32(p.mask);
		texel[5] = u32(p.mask >> 32);
		texel[6] = links[0];
		texel[7] = links[1];
	}
	B->node_rows = rows(T.nodes);
	B->row_changed.assign(B->node_rows, 0);
	B->texels.assign(size_t(B->node_rows) * ROW * 4, 0);
	B->nodes.assign(T.nodes, Bounce::Node{{0, 0, 0}, {0.f, 0.f, 0.f}});
	B->slot.assign(T.nodes, 0);
	B->moving_bits.assign((size_t(T.nodes) + 63) / 64, 0);
	B->direct.assign(T.PanelCount(), Fvector().set(0.f, 0.f, 0.f));

	B->tex_panel_of.create(SGI_TEX_PANEL_OF);
	B->tex_panels.create(SGI_TEX_PANELS);
	B->tex_nodes.create(SGI_TEX_NODES);
	B->tex_entry_pieces.create(SGI_TEX_ENTRY_PIECES);
	B->tex_pieces.create(SGI_TEX_PIECES);
	ID3DTexture2D* panel_of_surf =
		make_texture(ROW, u32(panel_of.size() / ROW), DXGI_FORMAT_R32_UINT, panel_of.data(), ROW * sizeof(u32), false);
	ID3DTexture2D* panels_surf = make_texture(ROW, u32(panels.size() / (ROW * 4)), DXGI_FORMAT_R32G32B32A32_UINT,
	                                          panels.data(), ROW * 16, false);
	B->nodes_surf = make_texture(ROW, B->node_rows, DXGI_FORMAT_R16G16B16A16_FLOAT, B->texels.data(), ROW * 8, true);
	B->tex_panel_of->surface_set(panel_of_surf);
	B->tex_panels->surface_set(panels_surf);
	B->tex_nodes->surface_set(B->nodes_surf);
	ID3DTexture2D* entry_pieces_surf = make_texture(ROW, u32(entry_pieces.size() / ROW), DXGI_FORMAT_R32_UINT,
	                                                entry_pieces.data(), ROW * sizeof(u32), false);
	ID3DTexture2D* pieces_surf = make_texture(ROW, u32(pieces.size() / (ROW * 4)), DXGI_FORMAT_R32G32B32A32_UINT,
	                                          pieces.data(), ROW * 16, false);
	B->tex_entry_pieces->surface_set(entry_pieces_surf);
	B->tex_pieces->surface_set(pieces_surf);
	_RELEASE(panel_of_surf);
	_RELEASE(panels_surf);
	_RELEASE(entry_pieces_surf);
	_RELEASE(pieces_surf);
	Msg("* SGI: light transfer uploaded: %u panels (%u outdoor, the pieces of %u colour grid entries), %u nodes, %u "
	    "links, %.1f MB on the GPU",
	    T.PanelCount(), piece_count, B->outdoor ? T.outdoor_entries : 0u, T.nodes, T.link_count,
	    double((panel_of.size() + panels.size() + entry_pieces.size() + pieces.size()) * 4 + B->texels.size() * 2) /
	    1048576.0);
}

bool CSgi::PanelAt(const Fvector& q, const Fvector& n, u32 tri, u32& panel) const
{
	using namespace sgi;
	const Transfer& T = m_data.transfer;
	const float c = m_data.spacing;
	const Ivector3 base = {iFloor(q.x / c), iFloor(q.y / c), iFloor(q.z / c)};
	float best = 0.f;
	for (u32 corner = 0; corner < 8; ++corner)
	{
		const Ivector3 l = {base.x + int(corner & 1), base.y + int((corner >> 1) & 1), base.z + int(corner >> 2)};
		Fvector rel;
		rel.set(q.x - float(l.x) * c, q.y - float(l.y) * c, q.z - float(l.z) * c);
		const float weight = (1.f - _abs(rel.x) / c) * (1.f - _abs(rel.y) / c) * (1.f - _abs(rel.z) / c);
		if (weight <= best)
			continue;
		const Brick* brick;
		u32 first, count;
		if (!PointSamples(l, brick, first, count))
			continue;
		const u32 b = u32(brick - m_data.bricks.data());
		const u32 list = T.brick_first[b], listed = T.brick_first[b + 1] - list;
		for (u32 k = first; k < first + count; ++k)
		{
			const u8 local = T.sample_panel[m_bounce->brick_first[b] + k];
			if (local >= listed)
				continue;
			const Sample& s = brick->samples[k];
			const Fvector sn = UnpackNormal(s.normal);
			if (sn.dotproduct(n) < PICK_COS)
				continue;
			const float dist = sn.dotproduct(rel) - PlaneOffset(s.plane, c);
			if (dist < -float((s.plane >> 16) & 0xFF) * .001f - PICK_OFF ||
				dist > float(s.plane >> 24) * .001f + PICK_OFF)
				continue;
			if (!InRegion(s.region, SampleAxis(s.normal), rel, c, PICK_OFF))
				continue;
			panel = T.brick_panels[list + local];
			best = weight;
			break;
		}
	}
	if (best > 0.f)
		return true;
	if (!m_bounce->outdoor)
		return false;
	const u32 sector = g_pGameLevel->ObjectSpace.GetStaticTris()[tri].sector;
	if (sector != m_outdoor_index && sector < RImplementation.Sectors.size())
		return false;
	auto entry_of = [&](const Ivector3& cell, u32 axis)
	{
		const ColourEntry* e = ColourEntryAt(cell, axis);
		return e ? u32(e - m_data.colour.entries.data()) : u32(-1);
	};
	const u32 piece = PieceNear(T.pieces.data(), T.entry_first.data(), entry_of, q, ColourAxis(n), m_data.colour.cell,
	                            PICK_PIECE);
	if (piece == u32(-1))
		return false;
	panel = T.outdoor_panels + piece;
	return true;
}

void CSgi::BounceCube(const SgiRay* rays, Fvector* cube) const
{
	for (u32 f = 0; f < CROS_impl::NUM_FACES; ++f)
		cube[f].set(0.f, 0.f, 0.f);
	const Bounce* B = m_bounce;
	if (!B || !rays || BounceScale() <= 0.f || (B->direct_set.empty() && !B->lit_nodes))
		return;
	const sgi::Transfer& T = m_data.transfer;
	// A face's irradiance from radiance over directions of equal solid angle: 4 pi / n each, a panel's radiance its
	// radiosity / pi.
	const float share = 4.f / float(lt_sgi_dirs);
	for (u32 i = 0; i < u32(lt_sgi_dirs); ++i)
	{
		const SgiRay& ray = rays[i];
		if (ray.panel >= T.PanelCount())
			continue;
		Fvector received = {0.f, 0.f, 0.f};
		for (u32 k = 0; k < 4; ++k)
			received.add(B->nodes[T.PanelNode(ray.panel, k)].shown);
		const Fvector albedo = B->Albedo(T, ray.panel);
		Fvector radiosity = B->direct[ray.panel];
		radiosity.x += albedo.x * received.x * .25f;
		radiosity.y += albedo.y * received.y * .25f;
		radiosity.z += albedo.z * received.z * .25f;
		const Fvector& dir = DynamicDir(i);
		for (u32 axis = 0; axis < 3; ++axis)
			cube[axis + (dir[axis] < 0.f ? 3 : 0)].mad(radiosity, share * _abs(dir[axis]));
	}
}

float CSgi::BounceScale() const
{
	return m_bounce && m_gpu_ready ? _max(ps_r__sgi_lights, 0.f) : 0.f;
}

bool CSgi::BounceLit() const
{
	return m_bounce && (m_bounce->lit_nodes || !m_bounce->direct_set.empty());
}

float CSgi::BounceOutdoor() const
{
	return BounceScale() > 0.f && m_bounce->outdoor ? float(m_data.transfer.outdoor_nodes + 1) : 0.f;
}

void CSgi::UpdateBounce()
{
	Bounce* B = m_bounce;
	if (!B || !m_gpu_ready || !Device.b_is_Active)
		return;
	const sgi::Transfer& T = m_data.transfer;
	const u32 frame = Device.dwFrame;
	const u64 started = CPU::QPC();
	struct Timed
	{
		Bounce* B;
		u64 started;
		~Timed()
		{
			const u64 ticks = CPU::QPC() - started;
			B->stat_frames++;
			B->stat_ticks += ticks;
			B->stat_worst = _max(B->stat_worst, ticks);
			B->stat_rays += B->tested;
		}
	} timed = {B, started};
	u64 part_from = started;
	auto part_done = [&](u32 part)
	{
		const u64 now = CPU::QPC();
		B->stat_part[part] += now - part_from;
		part_from = now;
	};
	B->tested = 0;
	// The nodes hold a light's bounce at the colour to from now on.
	auto hold = [&](Bounce::Light& l, const u32* to)
	{
		if (to[0] == l.held[0] && to[1] == l.held[1] && to[2] == l.held[2])
			return;
		B->stat_shares += l.nodes.size();
		for (u32 k = 0; k < l.nodes.size(); ++k)
		{
			Bounce::Node& node = B->nodes[l.nodes[k]];
			for (u32 c = 0; c < 3; ++c)
			{
				const u64 gain = l.gains[k].rgb[c], half = u64(1) << (SGI_BOUNCE_SHARE_SHIFT - 1);
				node.light[c] += u32((gain * to[c] + half) >> SGI_BOUNCE_SHARE_SHIFT) -
					u32((gain * l.held[c] + half) >> SGI_BOUNCE_SHARE_SHIFT);
			}
			u64& word = B->moving_bits[l.nodes[k] >> 6];
			const u64 bit = u64(1) << (l.nodes[k] & 63);
			B->moving_count += !(word & bit);
			word |= bit;
		}
		for (u32 c = 0; c < 3; ++c)
			l.held[c] = to[c];
	};
	const u32 none[3] = {0, 0, 0};
	if (BounceScale() > 0.f && g_pGameLevel)
	{
		// The lights around the eye, the strongest first.
		const Fvector eye = Device.vCameraPosition;
		B->found.clear();
		g_SpatialSpaceLights->q_sphere(B->found, 0, STYPE_LIGHTSOURCE, eye, LIGHT_RADIUS);
		struct Pick
		{
			const light* source;
			float weight;
		};
		xr_vector<Pick> picks;
		for (const ISpatialShared& spatial : B->found)
		{
			const light* L = (const light*)spatial->dcast_Light();
			if (!L || L->flags.bStatic || !L->flags.bActive || L->range < LIGHT_MIN_RANGE)
				continue;
			if (L->flags.type != IRender_Light::POINT && L->flags.type != IRender_Light::SPOT)
				continue;
			const float lum = sgi::Luminance(Fvector().set(L->color.r, L->color.g, L->color.b));
			if (lum <= .001f)
				continue;
			float weight = lum * _sqr(L->range) / _max(eye.distance_to_sqr(L->position), 1.f);
			for (const Bounce::Light& known : B->lights)
				if (known.source == L)
					weight *= LIGHT_KEEP;
			picks.push_back({L, weight});
		}
		std::sort(picks.begin(), picks.end(), [](const Pick& a, const Pick& b) { return a.weight > b.weight; });
		if (picks.size() > size_t(_max(ps_r__sgi_lights_max, 0)))
			picks.resize(size_t(_max(ps_r__sgi_lights_max, 0)));

		const float* weights = link_weights();
		// The engine's light values are display values: a panel's radiosity is taken from their gamma power, and
		// combine_1 adds the bounce to the pixel's light under the same power (sgi_combine_bounce).
		const float gamma = ps_r__sgi_lights_gamma;
		Bounce::Settings with;
		with.gamma = gamma;
		with.curve = ps_r__sgi_lights_curve;
		with.reference[0] = ps_r__sgi_lights_reference_fixed;
		with.reference[1] = ps_r__sgi_lights_reference;
		if (memcmp(&with, &B->with, sizeof(with)))
		{
			B->with = with;
			for (Bounce::Light& known : B->lights)
				known.dirty = true;
		}
		const CDB::TRI* tris = g_pGameLevel->ObjectSpace.GetStaticTris();
		const Fvector* verts = g_pGameLevel->ObjectSpace.GetStaticVerts();

		// One ray set of a light: a run of a spot light's directions, every sets-th of a point light's.
		auto trace_set = [&](Bounce::Light& s)
		{
			const light* L = s.source;
			s.position = L->position;
			s.direction = s.spot ? L->direction : Fvector().set(0.f, 1.f, 0.f);
			s.cone = L->cone;
			const u32 set = s.Next();
			xr_vector<Bounce::Hit>& hits = s.hits[set];
			hits.clear();
			Fvector side, up;
			side.crossproduct(s.direction, _abs(s.direction.y) < .9f ? Fvector().set(0.f, 1.f, 0.f)
			                                                        : Fvector().set(1.f, 0.f, 0.f));
			side.normalize();
			up.crossproduct(side, s.direction);
			const float cos_half = s.spot ? _cos(s.cone * .5f) : -1.f;
			const float cos_core = s.spot ? _cos(s.cone * .5f * SPOT_CORE) : -1.f;
			const u32 total = s.rays, count = total / s.sets;
			const float solid = PI_MUL_2 * (1.f - cos_half) / float(total);
			for (u32 k = 0; k < count; ++k)
			{
				float along, phi;
				if (s.spot)
				{
					const float i = float(set * count + k);
					const float a = .5f + i * SPOT_STEP_ALONG, b = .5f + i * SPOT_STEP_AROUND;
					along = 1.f - (a - floorf(a)) * (1.f - cos_half);
					phi = (b - floorf(b)) * PI_MUL_2;
				}
				else
				{
					// Rings step a few spokes on, so a set's rays do not line up.
					const u32 i = set + k * s.sets, ring = i / s.spokes, spoke = (i + ring * 5) % s.spokes;
					along = 1.f - (float(ring) + .5f) / float(s.rings) * (1.f - cos_half);
					phi = (float(spoke) + .5f) / float(s.spokes) * PI_MUL_2;
				}
				const float across = _sqrt(_max(0.f, 1.f - along * along));
				Fvector dir;
				dir.mul(s.direction, along).mad(side, across * _cos(phi)).mad(up, across * _sin(phi));
				u32 tri;
				float t;
				if (!TraceCform(s.position, dir, s.reach, tri, t, true))
					continue;
				Fvector n, q;
				n.mknormal(verts[tris[tri].verts[0]], verts[tris[tri].verts[1]], verts[tris[tri].verts[2]]);
				float facing = -n.dotproduct(dir);
				if (facing < 0.f)
				{
					n.invert();
					facing = -facing;
				}
				q.mad(s.position, dir, t);
				u32 panel;
				if (facing < .02f || !PanelAt(q, n, tri, panel))
					continue;
				const float edge =
					s.spot ? clampr((along - cos_half) / _max(cos_core - cos_half, 1e-4f), 0.f, 1.f) : 1.f;
				const float shape = facing * edge * edge * (3.f - 2.f * edge);
				if (shape <= 0.f)
					continue;
				const float area = T.PanelArea(panel);
				hits.push_back({panel, t * t, shape, _min(t * t * solid / facing, RAY_SPREAD * area) / area});
			}
			B->tested += count;
			if (s.still < s.cycle)
				++s.turn;
			s.still = _min(s.still + 1, s.sets);
			s.valid = s.still < s.cycle ? _min(s.valid + 1, s.cycle) : s.still;
			s.traced = frame;
			// While a light at rest fills its sets its bounce is summed at each doubling of them.
			if (s.valid == s.sets || s.valid <= WINDOW || (s.valid & (s.valid - 1)) == 0)
				s.dirty = true;
		};

		// A light's bounce per unit colour from its valid sets, at its range now.
		auto sum_light = [&](Bounce::Light& s)
		{
			s.dirty = false;
			s.summed = true;
			s.summed_range = s.source->range;
			const float inv_range2 = 1.f / _sqr(s.source->range);
			const bool carried = s.source->flags.bMoveable;
			++B->stat_summed;
			++s.stat_summed;
			B->merged.clear();
			for (u32 j = 0; j < s.valid; ++j)
				for (const Bounce::Hit& h : s.Valid(j))
				{
					const float light = with.Falloff(h.t2, inv_range2) * h.shape;
					if (light <= 0.f)
						continue;
					B->merged.push_back({h.panel, powf(light, gamma) * h.spread * with.Cut(h.t2, carried)});
				}
			std::sort(B->merged.begin(), B->merged.end());
			const float scale = float(s.sets) / float(s.valid);
			s.lit.clear();
			s.nodes.clear();
			B->gains.clear();
			for (size_t first = 0; first < B->merged.size();)
			{
				const u32 panel = B->merged[first].first;
				float light = 0.f;
				for (; first < B->merged.size() && B->merged[first].first == panel; ++first)
					light += B->merged[first].second;
				Fvector radiosity;
				radiosity.mul(B->Albedo(T, panel), light * scale);
				s.lit.push_back({panel, radiosity});
				sgi::TransferLinks(T, panel, [&](u32 node, u8 weight)
				{
					u32& place = B->slot[node];
					if (!place)
					{
						s.nodes.push_back(node);
						B->gains.push_back(Fvector().set(0.f, 0.f, 0.f));
						place = u32(s.nodes.size());
					}
					B->gains[place - 1].mad(radiosity, weights[weight]);
					return true;
				});
			}
			s.gains.resize(s.nodes.size());
			for (u32 k = 0; k < s.nodes.size(); ++k)
			{
				B->slot[s.nodes[k]] = 0;
				for (u32 c = 0; c < 3; ++c)
					s.gains[k].rgb[c] = u32(_min(B->gains[k][c], SGI_BOUNCE_GAIN_MOST) / SGI_BOUNCE_GAIN + .5f);
			}
		};

		xr_vector<u32> due; // the lights of B->lights owed ray sets
		for (const Pick& pick : picks)
		{
			const light* L = pick.source;
			u32 index = u32(B->lights.size());
			for (u32 k = 0; k < B->lights.size(); ++k)
				if (B->lights[k].source == L)
					index = k;
			if (index == B->lights.size())
			{
				B->lights.push_back(Bounce::Light());
				Bounce::Light& made = B->lights.back();
				made.source = L;
				made.position.set(flt_max, flt_max, flt_max);
				made.direction.set(0.f, 1.f, 0.f);
				made.cone = 0.f;
				made.reach = made.summed_range = 0.f;
				made.spot = false;
				made.rays = made.rings = made.spokes = made.sets = made.cycle = 0;
				made.turn = made.still = made.valid = made.traced = 0;
				made.dirty = made.summed = false;
				made.colour.set(0.f, 0.f, 0.f);
				made.held[0] = made.held[1] = made.held[2] = 0;
				made.stat_summed = made.stat_recoloured = 0;
				++B->stat_found;
			}
			Bounce::Light& s = B->lights[index];
			s.frame = frame;
			const bool spot = L->flags.type == IRender_Light::SPOT;
			if (!s.sets || s.spot != spot || L->range > s.reach || L->range * REACH * 2.f < s.reach)
			{
				s.spot = spot;
				s.reach = L->range * REACH;
				if (spot)
				{
					s.rings = s.spokes = 0;
					s.rays = SPOT_RAYS;
					s.sets = SPOT_RAYS / SPOT_SET_RAYS;
					s.cycle = WINDOW;
				}
				else
				{
					const float rays = POINT_DENSITY * _sqr(L->range);
					s.rings = rays > 4608.f ? 64 : rays > 2048.f ? 48 : rays > 1152.f ? 32 : 24;
					s.spokes = s.rings * 2;
					s.rays = s.rings * s.spokes;
					s.sets = s.rays / POINT_SET_RAYS;
					s.cycle = s.sets;
				}
				s.hits.assign(s.sets, xr_vector<Bounce::Hit>());
				s.turn = s.still = s.valid = 0;
			}
			else if (spot ? s.position.distance_to(L->position) > SPOT_MOVED ||
			                    s.direction.dotproduct(L->direction) < SPOT_TURNED ||
			                    _abs(s.cone - L->cone) > SPOT_CHANGED * L->cone
			              : s.position.distance_to(L->position) > POINT_MOVED)
			{
				s.still = 0;
				s.valid = _min(s.valid, WINDOW - 1);
			}
			if (s.still < s.sets)
				due.push_back(index);
		}
		std::stable_sort(due.begin(), due.end(), [&](u32 x, u32 y)
		{
			const Bounce::Light& a = B->lights[x];
			const Bounce::Light& b = B->lights[y];
			const bool round_a = a.still < a.cycle, round_b = b.still < b.cycle;
			return round_a != round_b ? round_a : a.traced < b.traced;
		});
		part_done(Bounce::STAT_FIND);
		u32 spots_left = SPOT_LIGHTS;
		for (u32 index : due)
			if (B->lights[index].spot && spots_left)
			{
				trace_set(B->lights[index]);
				--spots_left;
			}
		// Point lights share the frame's rays, a set each in turn.
		int budget = ps_r__sgi_lights_rays;
		for (bool any = true; any && budget > 0;)
		{
			any = false;
			for (u32 index : due)
			{
				Bounce::Light& s = B->lights[index];
				if (s.spot || s.still >= s.sets || budget <= 0)
					continue;
				trace_set(s);
				budget -= int(POINT_SET_RAYS);
				any = true;
			}
		}
		part_done(Bounce::STAT_RAYS);
		for (Bounce::Light& s : B->lights)
		{
			if (s.frame != frame || !s.valid)
				continue;
			if (_abs(s.source->range - s.summed_range) > LIGHT_RANGE * s.summed_range)
				s.dirty = true;
			if (!s.dirty)
				continue;
			hold(s, none);
			sum_light(s);
		}
		B->found.clear();
		part_done(Bounce::STAT_SUMS);
	}

	// The nodes' light now.
	if (B->lights.empty() && !B->moving_count)
		return;
	for (Bounce::Light& l : B->lights)
		if (l.frame != frame)
		{
			++B->stat_lost;
			hold(l, none);
		}
	B->lights.erase(std::remove_if(B->lights.begin(), B->lights.end(),
	                               [&](const Bounce::Light& l) { return l.frame != frame; }),
	                B->lights.end());
	for (u32 panel : B->direct_set)
		B->direct[panel].set(0.f, 0.f, 0.f);
	B->direct_set.clear();
	for (Bounce::Light& l : B->lights)
	{
		const Fcolor& c = l.source->color;
		l.colour.set(powf(_max(c.r, 0.f), B->with.gamma), powf(_max(c.g, 0.f), B->with.gamma),
		             powf(_max(c.b, 0.f), B->with.gamma));
		u32 to[3];
		for (u32 k = 0; k < 3; ++k)
			to[k] = u32(_min(l.colour[k], SGI_BOUNCE_COLOUR_MOST) / SGI_BOUNCE_COLOUR + .5f);
		if (!l.summed && (to[0] != l.held[0] || to[1] != l.held[1] || to[2] != l.held[2]))
		{
			++B->stat_recoloured;
			++l.stat_recoloured;
		}
		l.summed = false;
		hold(l, to);
		for (const std::pair<u32, Fvector>& p : l.lit)
		{
			Fvector& d = B->direct[p.first];
			if (d.x + d.y + d.z == 0.f)
				B->direct_set.push_back(p.first);
			d.x += p.second.x * l.colour.x;
			d.y += p.second.y * l.colour.y;
			d.z += p.second.z * l.colour.z;
		}
	}
	part_done(Bounce::STAT_NODES);

	// The shown light follows it.
	const float follow = 1.f - expf(-Device.fTimeDelta / SETTLE);
	if (follow <= 0.f || !B->moving_count)
		return;
	B->moving.clear();
	for (size_t w = 0; w < B->moving_bits.size(); ++w)
		for (u64 bits = B->moving_bits[w]; bits; bits &= bits - 1)
		{
			unsigned long bit;
			_BitScanForward64(&bit, bits);
			B->moving.push_back(u32(w * 64 + bit));
		}
	B->stat_followed += B->moving.size();
	bool changed = false;
	for (u32 n : B->moving)
	{
		Bounce::Node& node = B->nodes[n];
		const Fvector light = {float(node.light[0]) * SGI_BOUNCE_LIGHT, float(node.light[1]) * SGI_BOUNCE_LIGHT,
		                       float(node.light[2]) * SGI_BOUNCE_LIGHT};
		Fvector& shown = node.shown;
		const bool was_lit = shown.x + shown.y + shown.z > 0.f;
		shown.lerp(shown, light, follow);
		const float away = _max(_max(_abs(light.x - shown.x), _abs(light.y - shown.y)), _abs(light.z - shown.z));
		const bool settled = away <= SETTLED * _max(_max(light.x, light.y), light.z) + SETTLED_FLOOR;
		if (settled)
			shown = light;
		const bool is_lit = shown.x + shown.y + shown.z > 0.f;
		B->lit_nodes += u32(is_lit) - u32(was_lit);
		if (!B->stat_low.empty())
		{
			const float level = sgi::Luminance(shown);
			B->stat_low[n] = _min(B->stat_low[n], level);
			B->stat_high[n] = _max(B->stat_high[n], level);
		}
		u16* texel = &B->texels[size_t(n) * 4];
		const u16 r = sgi::FloatToHalf(_min(shown.x, 60000.f)), g = sgi::FloatToHalf(_min(shown.y, 60000.f)),
		          b = sgi::FloatToHalf(_min(shown.z, 60000.f));
		if (texel[0] != r || texel[1] != g || texel[2] != b)
		{
			changed = true;
			B->row_changed[n / ROW] = 1;
		}
		texel[0] = r;
		texel[1] = g;
		texel[2] = b;
		if (settled)
		{
			B->moving_bits[n >> 6] &= ~(u64(1) << (n & 63));
			--B->moving_count;
		}
	}
	part_done(Bounce::STAT_FOLLOW);
	if (!changed)
		return;
	for (u32 y = 0; y < B->node_rows;)
	{
		if (!B->row_changed[y])
		{
			++y;
			continue;
		}
		u32 end = y;
		for (; end < B->node_rows && B->row_changed[end]; ++end)
			B->row_changed[end] = 0;
		const D3D11_BOX box = {0, y, 0, ROW, end, 1};
		HW.pContext->UpdateSubresource(B->nodes_surf, 0, &box, &B->texels[size_t(y) * ROW * 4], ROW * 8, 0);
		B->stat_rows += end - y;
		y = end;
	}
	part_done(Bounce::STAT_UPLOAD);
}
