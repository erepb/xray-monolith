#include "stdafx.h"
#include "sgi_bake_cmd.h"
#include "sgi_bake_compare.h"
#include "sgi.h"
#include "sgi_internal.h"

#include "../../xrEngine/IGame_Level.h"

#include <algorithm>
#include <unordered_map>

using namespace sgi_internal;

void CSgiBake::CmdCompare(LPCSTR args) const
{
	CTimerBase timer;
	timer.Start();
	string256 reference = "", other = "";
	// "at x y z": only the cells around that point, the usual files.
	Fvector at_point = {0.f, 0.f, 0.f};
	const bool at = args && !strncmp(args, "at ", 3) &&
	    sscanf(args + 3, "%f %f %f", &at_point.x, &at_point.y, &at_point.z) == 3;
	if (args && !at)
		sscanf(args, "%255s %255s", reference, other);
	const LPCSTR ref_name = reference[0] ? reference : "level_ref.sgi";
	const LPCSTR split_name = other[0] ? other : sgi::FileName(sgi::FILE_SCENE);
	if (!g_pGameLevel)
	{
		Msg("SGI: no level loaded");
		return;
	}
	{
		// Files copied into the level folder while the game runs are not in the file index yet.
		string_path dir;
		FS.update_path(dir, "$level$", "");
		FS.rescan_path(dir, TRUE);
	}
	auto load = [](sgi::Data& d, u32 kind, LPCSTR name)
	{
		string_path fn;
		if (!FS.exist(fn, "$level$", name))
		{
			Msg("! SGI compare: no %s in the level folder", name);
			return false;
		}
		IReader* r = FS.r_open(fn);
		if (!r)
		{
			Msg("! SGI compare: cannot open %s", fn);
			return false;
		}
		const bool ok = d.Load(kind, *r, fn);
		FS.r_close(r);
		return ok;
	};
	if (args && !strncmp(args, "trees ", 6))
	{
		// "trees <file>": the tree placements' own light in the trees file against another's, bin by bin: the hemi of
		// the sky visibility alone and of the worst hour with the sun bounce (weight 3), in bytes.
		string256 name = "";
		sscanf(args + 6, "%255s", name);
		sgi::Data a, b;
		if (!name[0] || !load(a, sgi::FILE_TREES, sgi::FileName(sgi::FILE_TREES)) || !load(b, sgi::FILE_TREES, name))
			return;
		const sgi::Encoding &ea = a.part[sgi::FILE_TREES].encoding, &eb = b.part[sgi::FILE_TREES].encoding;
		auto bytes = [&](float v)
		{ return ps_r__sgi_hemi_scale * sgi::Encode(_max(v, 0.f), ps_r__sgi_anchor, ps_r__sgi_gamma) * 255.f; };
		xr_vector<float> night, day, signed_night, placement; // placement: its bins' mean signed sky difference, by points
		u32 placements = 0, unmatched = 0, shaped = 0;
		size_t ib = 0;
		for (const sgi::TreeLight& ta : a.trees)
		{
			while (ib < b.trees.size() && b.trees[ib].key < ta.key)
				ib++;
			if (ib == b.trees.size() || b.trees[ib].key != ta.key)
			{
				unmatched++;
				continue;
			}
			const sgi::TreeLight& tb = b.trees[ib];
			if (ta.bins.size() != tb.bins.size())
			{
				shaped++;
				continue;
			}
			placements++;
			float shift = 0.f, points = 0.f;
			for (size_t i = 0; i < ta.bins.size(); ++i)
			{
				const sgi::TreeBin &x = ta.bins[i], &y = tb.bins[i];
				const float sx = sgi::HalfToFloat(x.sky), sy = sgi::HalfToFloat(y.sky);
				shift += float(x.info & 0xFF) * (bytes(sx) - bytes(sy));
				points += float(x.info & 0xFF);
				night.push_back(_abs(bytes(sx) - bytes(sy)));
				signed_night.push_back(bytes(sx) - bytes(sy));
				float worst = 0.f;
				for (u32 k = 0; k < sgi::SUN_HOURS; ++k)
					worst = _max(worst, _abs(bytes(sx + 3.f * sgi::UnpackSun(ea, x.sun, x.info, k)) -
					                         bytes(sy + 3.f * sgi::UnpackSun(eb, y.sun, y.info, k))));
				day.push_back(worst);
			}
			if (points > 0.f)
				placement.push_back(_abs(shift / points));
		}
		auto report = [](xr_vector<float>& v, LPCSTR what)
		{
			if (v.empty())
				return;
			std::sort(v.begin(), v.end());
			u32 over[3] = {};
			for (float x : v)
			{
				over[0] += x > 1.f ? 1 : 0;
				over[1] += x > 2.f ? 1 : 0;
				over[2] += x > 4.f ? 1 : 0;
			}
			Msg("*   %s: p50 %.2f, p95 %.2f, p99 %.2f, largest %.2f bytes; over 1 / 2 / 4 bytes: %u / %u / %u of %u "
			    "bins",
			    what, v[v.size() / 2], v[v.size() * 95 / 100], v[v.size() * 99 / 100], v.back(), over[0], over[1],
			    over[2], u32(v.size()));
		};
		Msg("* SGI compare: tree placements' light in %s against %s: %u placements matched, %u not in the other file, %u "
		    "with other bins",
		    sgi::FileName(sgi::FILE_TREES), name, placements, unmatched, shaped);
		double mean = 0.0;
		for (float x : signed_night)
			mean += x;
		report(night, "hemi of the sky visibility");
		report(day, "hemi at the worst hour with the sun bounce");
		report(placement, "a placement's mean shift of the sky's hemi (bins by their points; counts are placements)");
		Msg("*   mean signed difference of the sky's hemi: %+.3f bytes",
		    signed_night.empty() ? 0.0 : mean / double(signed_night.size()));
		Msg("* SGI compare: done in %u s", timer.GetElapsed_ms() / 1000);
		return;
	}
	if (args && !strncmp(args, "indoor", 6))
	{
		// "indoor [file]": the indoor records of a scene baked with every record passing the trees, against level_ref.sgi.
		string256 name = "";
		Fvector indoor_at = {0.f, 0.f, 0.f};
		int indoor_hour = -1;
		const bool indoor_point =
		    sscanf(args + 6, " at %f %f %f %d", &indoor_at.x, &indoor_at.y, &indoor_at.z, &indoor_hour) >= 3;
		if (!indoor_point)
			sscanf(args + 6, "%255s", name);
		sgi::Data now, with, without;
		if (!load(now, sgi::FILE_SCENE, sgi::FileName(sgi::FILE_SCENE)) || !load(with, sgi::FILE_SCENE, "level_ref.sgi") ||
		    !load(without, sgi::FILE_SCENE, name[0] ? name : "level_bare.sgi"))
			return;
		load(now, sgi::FILE_TREES, sgi::FileName(sgi::FILE_TREES));
		Msg("* SGI compare indoor: %s against level_ref.sgi, today's %s beside them; parameters: %s; %s; %s",
		    name[0] ? name : "level_bare.sgi", sgi::FileName(sgi::FILE_SCENE),
		    sgi::ParamsText(without.Scene().params).c_str(), sgi::ParamsText(with.Scene().params).c_str(),
		    sgi::ParamsText(now.Scene().params).c_str());
		compare_indoor(now, with, without, indoor_point ? &indoor_at : nullptr, indoor_hour);
		Msg("* SGI compare: done in %u s", timer.GetElapsed_ms() / 1000);
		return;
	}
	sgi::Data split, ref;
	if (!load(split, sgi::FILE_SCENE, split_name) || !load(ref, sgi::FILE_SCENE, ref_name))
		return;
	if (other[0])
		Msg("* SGI compare: %s against %s, two bakes of one scene; the rows \"split without its tree shade\" are the "
		    "difference between them, the tree shade rows the same (no shade is applied)",
		    split_name, ref_name);
	else
	{
		if (split.Scene().params.Find(sgi::PARAM_SCENE_TREES) || !ref.Scene().params.Find(sgi::PARAM_SCENE_TREES))
		{
			Msg("! SGI compare: %s must be baked with r__sgi_bake_scene_trees 0 and %s with 1", split_name, ref_name);
			return;
		}
		if (!load(split, sgi::FILE_TREES, sgi::FileName(sgi::FILE_TREES)))
			Msg("! SGI compare: no tree shade; the split is measured without it");
		Msg("* SGI compare: %s + %s against %s (the trees as occluders of every record)", split_name,
		    sgi::FileName(sgi::FILE_TREES), ref_name);
	}
	Msg("*   parameters: %s; %s", sgi::ParamsText(split.Scene().params).c_str(),
	    sgi::ParamsText(ref.Scene().params).c_str());

	const u32 K = sgi::SUN_HOURS;
	const float DAY_WEIGHT = 3.f; // the tree bake's clear-day sun bounce weight
	const float HEMI_FLOOR = 2.f / 255.f;
	const float scale = ps_r__sgi_hemi_scale, anchor = ps_r__sgi_anchor, gamma = ps_r__sgi_gamma;
	struct Light
	{
		float sky;
		float sun[sgi::SUN_HOURS];
	};
	auto hemi = [&](float v) { return scale * sgi::Encode(_max(v, 0.f), anchor, gamma); };
	auto relative = [&](float v, float r) { return (hemi(v) - hemi(r)) / _max(hemi(r), HEMI_FLOOR); };
	// The signed relative error of a's hemi against r's, the largest in magnitude at night (sky alone) and at each
	// hour with DAY_WEIGHT on the sun bounce.
	auto error = [&](const Light& a, const Light& r)
	{
		float worst = relative(a.sky, r.sky);
		for (u32 k = 0; k < K; ++k)
			if (a.sun[k] > 0.f || r.sun[k] > 0.f)
			{
				const float e = relative(a.sky + DAY_WEIGHT * a.sun[k], r.sky + DAY_WEIGHT * r.sun[k]);
				if (_abs(e) > _abs(worst))
					worst = e;
			}
		return worst;
	};
	// A light against the reference's. e: the signed relative error, as error(); steps: the largest hemi difference
	// in bytes at night and the lit hours; hour: the largest change of the signed difference from one lit hour to
	// the next, in bytes.
	struct Miss
	{
		float e, steps, hour;
	};
	auto measure = [&](const Light& a, const Light& r)
	{
		const float night = hemi(r.sky), d0 = hemi(a.sky) - night;
		Miss m = {d0 / _max(night, HEMI_FLOOR), _abs(d0) * 255.f, 0.f};
		bool lit = false;
		float last = 0.f;
		for (u32 k = 0; k < K; ++k)
		{
			if (!(a.sun[k] > 0.f || r.sun[k] > 0.f))
			{
				lit = false;
				continue;
			}
			const float day = hemi(r.sky + DAY_WEIGHT * r.sun[k]), d = hemi(a.sky + DAY_WEIGHT * a.sun[k]) - day;
			const float e = d / _max(day, HEMI_FLOOR);
			if (_abs(e) > _abs(m.e))
				m.e = e;
			m.steps = _max(m.steps, _abs(d) * 255.f);
			if (lit)
				m.hour = _max(m.hour, _abs(d - last) * 255.f);
			last = d;
			lit = true;
		}
		return m;
	};
	const sgi::Encoding &enc_split = split.Scene().encoding, &enc_ref = ref.Scene().encoding;
	auto light_of = [&](const sgi::Encoding& enc, float sky, const u32 sun[6], u32 info)
	{
		Light l;
		l.sky = sky;
		for (u32 k = 0; k < K; ++k)
			l.sun[k] = sgi::UnpackSun(enc, sun, info, k);
		return l;
	};

	const u32 BINS = 5;
	const float EDGES[BINS - 1] = {.01f, .03f, .1f, .3f};
	auto bin_of = [&](float v)
	{
		u32 b = 0;
		while (b < BINS - 1 && v >= EDGES[b])
			b++;
		return b;
	};
	enum
	{
		KIND_TEXEL,
		KIND_VERTEX,
		KIND_COLLAPSED,
		KIND_ZONE,
		KINDS
	};
	static const char* const KIND_NAMES[KINDS] = {"texels", "outdoor vertices", "collapsed chart vertices",
	                                              "lattice zone samples"};
	// [0] the split without its tree shade, [1] with it.
	xr_vector<float> by_bin[2][BINS], by_kind[2][KINDS], by_entry[2][2], indoor;
	u32 mismatched = 0;
	// Per 1 m cell and normal axis (as the shade grid's): sums of the split's light without and with the shade and
	// of the reference's, the sun at three hours.
	const u32 CELL_HOURS[3] = {8, 12, 16};
	// A record of a cell, for the worst-cells list: its kind, source (texel map and texel, vertex range or collapsed
	// mesh and vertex, brick and sample), point, normal, sky visibility without shade / with / reference.
	struct Member
	{
		u32 kind, a, b;
		Fvector p, n;
		float sky[3];
	};
	struct Cell
	{
		u32 n = 0, kind = 0;
		float sky[3] = {}, sun[3][3] = {};
		u32 members = 0;
		Member member[3];
		// Of the means, at night and at CELL_HOURS[1], in hemi bytes: the split's with its shade less the reference's,
		// and the reference's; the reference sky visibility bin.
		float off[2] = {}, own[2] = {};
		u32 bin = 0;
	};
	std::unordered_map<u64, Cell> cells;
	sgi::ShadeIndex index(split.shade);
	sgi::ShadeIndex indoor_shade(split.shade_indoor);
	const bool indoor_shaded = split.Scene().params.Find(sgi::PARAM_INDOOR_BARE) && indoor_shade.Valid();
	const float cell_size = split.shade.cell > 0.f ? split.shade.cell : 1.f;
	auto key_of = [](const Fvector& p, u32 axis, float size)
	{
		const int x = iFloor(p.x / size), y = iFloor(p.y / size), z = iFloor(p.z / size);
		return (u64(u32(x) & 0xFFFFF) << 43) | (u64(u32(y) & 0xFFFFF) << 23) | (u64(u32(z) & 0xFFFFF) << 3) | axis;
	};
	auto cell_key_of = [&](const Fvector& p, u32 axis) { return key_of(p, axis, cell_size); };
	auto key_coord = [](u64 key, u32 shift) { return int(s32(u32(key >> shift & 0xFFFFF) << 12) >> 12); };

	// Error statistics of one rule: |e| histogram in HIST_STEP steps (the last bin holds everything beyond), the sum
	// of the signed errors, counts lighter and darker by more than 10%.
	const u32 HIST = 1001;
	const float HIST_STEP = .005f;
	struct Stat
	{
		u32 hist[HIST];
		double sum;
		u32 n, lighter, darker;
	};
	// Rules: the split without and with its tree shade, with its shade's sky factor alone (the reference's sun) and
	// with its sun factors alone (the reference's sky); the same three with the oracle's 1 m values as a shade grid
	// through the load's blend; then per oracle cell size the RULES oracle rules.
	const u32 RULES = 28, SIZES = 3;
	const u32 ROW_NONE = 0, ROW_FLOOD = 1, ROW_FLOOD_SKY = 2, ROW_FLOOD_SUN = 3, ROW_GRID = 4, ROW_GRID_SKY = 5;
	const u32 ROW_GRID_SUN = 6, ROW_ORACLE = 7;
	const u32 ROWS = ROW_ORACLE + SIZES * RULES;
	// Per rule: all outdoor records, by reference sky visibility bin, by kind.
	const u32 GROUPS = 1 + BINS + KINDS;
	xr_vector<Stat> stats(ROWS * GROUPS);
	xr_vector<Stat> kind_bin(2 * KINDS * BINS); // the first two rules by kind and bin
	// The rules before the oracle's, all outdoor records and by reference sky visibility bin: histograms of
	// Miss::steps and Miss::hour in STEP_UNIT bytes (the last bin holds everything beyond).
	const u32 STEP_HIST = 257;
	const float STEP_UNIT = .25f;
	struct StepStat
	{
		u32 steps[STEP_HIST], hour[STEP_HIST], n;
	};
	xr_vector<StepStat> step_stats(ROWS * (1 + BINS));
	// The split with its shade ([0]) and the oracle grid through the load blend ([1]): the records of a reference
	// sky visibility bin by the bin of their 1 m patch's mean.
	xr_vector<Stat> cross_stat(2 * BINS * BINS);
	auto add_to = [&](Stat& t, float e)
	{
		t.hist[_min(u32(_abs(e) / HIST_STEP), HIST - 1)]++;
		t.sum += e;
		t.n++;
		t.lighter += e > .1f ? 1 : 0;
		t.darker += e < -.1f ? 1 : 0;
	};
	// The signed difference of a light to the reference's over the mean of the two hemis, at night and as the mean
	// over the lit hours, as histograms of FAIR_UNIT; records binned by the reference's sky visibility, by the
	// light's own, and by the mean of the two hemis (FAIR_BY_*), the oracle grid through the blend by the last.
	const u32 FAIR_HIST = 801;
	const float FAIR_UNIT = .005f;
	enum
	{
		FAIR_BY_REFERENCE,
		FAIR_BY_OWN,
		FAIR_BY_MEAN,
		FAIR_GRID_BY_MEAN,
		FAIR_ROWS
	};
	struct FairStat
	{
		u32 hist[2][FAIR_HIST];
		double sum[2];
		u32 n[2];
	};
	xr_vector<FairStat> fair(FAIR_ROWS * BINS);
	for (FairStat& t : fair)
		memset(&t, 0, sizeof(t));
	auto fair_add = [&](u32 first, u32 rows, const Light& a, const Light& r)
	{
		auto symmetric = [&](float va, float vr)
		{
			const float ha = hemi(va), hr = hemi(vr);
			return (ha - hr) / _max((ha + hr) * .5f, HEMI_FLOOR);
		};
		float d[2] = {symmetric(a.sky, r.sky), 0.f};
		u32 lit = 0;
		for (u32 k = 0; k < K; ++k)
			if (a.sun[k] > 0.f || r.sun[k] > 0.f)
			{
				d[1] += symmetric(a.sky + DAY_WEIGHT * a.sun[k], r.sky + DAY_WEIGHT * r.sun[k]);
				lit++;
			}
		d[1] /= float(_max(lit, 1u));
		const float mid = (powf(_max(a.sky, 0.f), 1.f / gamma) + powf(_max(r.sky, 0.f), 1.f / gamma)) * .5f;
		const u32 bins[3] = {bin_of(r.sky), bin_of(a.sky), bin_of(powf(mid, gamma))};
		for (u32 i = 0; i < rows; ++i)
		{
			FairStat& t = fair[(first + i) * BINS + bins[rows == 1 ? 2 : i]];
			for (u32 m = 0; m < 2; ++m)
			{
				if (m && !lit)
					continue;
				const int at = iFloor(d[m] / FAIR_UNIT + .5f) + int(FAIR_HIST / 2);
				t.hist[m][clampr(at, 0, int(FAIR_HIST) - 1)]++;
				t.sum[m] += d[m];
				t.n[m]++;
			}
		}
	};
	auto add = [&](u32 row, u32 kind, u32 bin, float e)
	{
		add_to(stats[row * GROUPS], e);
		add_to(stats[row * GROUPS + 1 + bin], e);
		add_to(stats[row * GROUPS + 1 + BINS + kind], e);
		if (row <= ROW_FLOOD)
			add_to(kind_bin[(row * KINDS + kind) * BINS + bin], e);
	};
	auto add_miss = [&](u32 row, u32 kind, u32 bin, const Miss& m)
	{
		add(row, kind, bin, m.e);
		for (u32 i = 0; i < 2; ++i)
		{
			StepStat& t = step_stats[row * (1 + BINS) + (i ? 1 + bin : 0)];
			t.steps[_min(u32(m.steps / STEP_UNIT), STEP_HIST - 1)]++;
			t.hour[_min(u32(m.hour / STEP_UNIT), STEP_HIST - 1)]++;
			t.n++;
		}
	};
	auto outdoor = [&](u32 kind, u32 src_a, u32 src_b, const Fvector& p, const Fvector& n, const Light& a,
	                   const Light& r)
	{
		float f_sky = 1.f, f_sun[sgi::SUN_HOURS];
		const bool entry = index.Valid() && index.Change(p, n, f_sky, f_sun);
		Light s = a;
		if (entry)
		{
			s.sky *= f_sky;
			for (u32 k = 0; k < K; ++k)
				s.sun[k] *= f_sun[k];
		}
		const Miss miss[2] = {measure(a, r), measure(s, r)};
		const float e[2] = {miss[0].e, miss[1].e};
		add_miss(ROW_NONE, kind, bin_of(r.sky), miss[0]);
		add_miss(ROW_FLOOD, kind, bin_of(r.sky), miss[1]);
		fair_add(FAIR_BY_REFERENCE, 3, s, r);
		Light part = r;
		part.sky = s.sky;
		add_miss(ROW_FLOOD_SKY, kind, bin_of(r.sky), measure(part, r));
		part = s;
		part.sky = r.sky;
		add_miss(ROW_FLOOD_SUN, kind, bin_of(r.sky), measure(part, r));
		for (u32 u = 0; u < 2; ++u)
		{
			by_bin[u][bin_of(r.sky)].push_back(e[u]);
			by_kind[u][kind].push_back(e[u]);
			by_entry[u][entry ? 0 : 1].push_back(e[u]);
		}
		Cell& c = cells[cell_key_of(p, sgi::ColourAxis(n))];
		c.n++;
		c.kind = kind;
		if (c.members < 3)
		{
			Member& m = c.member[c.members++];
			m.kind = kind;
			m.a = src_a;
			m.b = src_b;
			m.p = p;
			m.n = n;
			m.sky[0] = a.sky;
			m.sky[1] = s.sky;
			m.sky[2] = r.sky;
		}
		const Light* l[3] = {&a, &s, &r};
		for (u32 i = 0; i < 3; ++i)
		{
			c.sky[i] += l[i]->sky;
			for (u32 h = 0; h < 3; ++h)
				c.sun[i][h] += l[i]->sun[CELL_HOURS[h]];
		}
	};

	// Calls out(kind, source a, source b, point, normal, split light, reference light) per outdoor record found in
	// both files and in(lattice sample or vertex, source, index, point, normal, split light, reference light) per
	// indoor one (a vertex range without points gives its bounds' centre and no normal); returns the maps, ranges,
	// meshes and bricks that differ between the files.
	auto walk = [&](const auto& out, const auto& in)
	{
		u32 skipped = 0;
		for (u32 m = 0; m < split.texels.size(); ++m)
		{
			const sgi::TexelMap& a = split.texels[m];
			if (m >= ref.texels.size() || ref.texels[m].name != a.name || ref.texels[m].texels.size() != a.texels.size())
			{
				skipped++;
				continue;
			}
			const sgi::TexelMap& b = ref.texels[m];
			for (u32 i = 0; i < a.texels.size(); ++i)
			{
				const sgi::TexelLight &ta = a.texels[i], &tb = b.texels[i];
				if (ta.texel != tb.texel || !((ta.info >> 16) & 0xFF) || !((tb.info >> 16) & 0xFF))
					continue;
				out(KIND_TEXEL, m, ta.texel, sgi::UnpackPoint(a.bounds, ta.point), sgi::UnpackNormal8(ta.normal),
				        light_of(enc_split, sgi::HalfToFloat(u16(ta.info)), ta.sun, ta.info),
				        light_of(enc_ref, sgi::HalfToFloat(u16(tb.info)), tb.sun, tb.info));
			}
		}
		for (u32 v = 0; v < split.vertices.size(); ++v)
		{
			const sgi::VertexRange& a = split.vertices[v];
			if (v >= ref.vertices.size() || ref.vertices[v].key != a.key || ref.vertices[v].lights.size() != a.lights.size())
			{
				skipped++;
				continue;
			}
			const sgi::VertexRange& b = ref.vertices[v];
			for (u32 i = 0; i < a.lights.size(); ++i)
			{
				const sgi::VertexLight &la = a.lights[i], &lb = b.lights[i];
				const Light al = light_of(enc_split, la.sky, la.sun, la.info), bl = light_of(enc_ref, lb.sky, lb.sun, lb.info);
				if (!a.outdoor)
				{
					if ((la.info & sgi::INFO_HIDDEN) || (lb.info & sgi::INFO_HIDDEN))
						continue;
					Fvector q, qn = {0.f, 0.f, 0.f};
					a.bounds.getcenter(q);
					if (a.points.size() == a.lights.size())
					{
						q = sgi::UnpackPoint(a.bounds, a.points[i].point);
						qn = sgi::UnpackNormal8(a.points[i].normal);
					}
					in(false, v, i, q, qn, al, bl);
					continue;
				}
				if (!(la.info & 0xFF) || !(lb.info & 0xFF) || a.points.size() != a.lights.size())
					continue;
				out(KIND_VERTEX, v, i, sgi::UnpackPoint(a.bounds, a.points[i].point),
				        sgi::UnpackNormal8(a.points[i].normal), al, bl);
			}
		}
		for (u32 c = 0; c < split.collapsed.size(); ++c)
		{
			const sgi::CollapsedMesh& a = split.collapsed[c];
			if (c >= ref.collapsed.size() || ref.collapsed[c].key != a.key ||
			    ref.collapsed[c].lights.size() != a.lights.size() || a.normals.size() != a.positions.size() ||
			    a.lights.size() != a.positions.size())
			{
				skipped++;
				continue;
			}
			const sgi::CollapsedMesh& b = ref.collapsed[c];
			for (u32 i = 0; i < a.lights.size(); ++i)
			{
				const sgi::VertexLight &la = a.lights[i], &lb = b.lights[i];
				if (!(la.info & 0xFF) || !(lb.info & 0xFF))
					continue;
				out(KIND_COLLAPSED, c, i, a.positions[i], sgi::UnpackNormal8(a.normals[i]),
				        light_of(enc_split, la.sky, la.sun, la.info), light_of(enc_ref, lb.sky, lb.sun, lb.info));
			}
		}
		{
			auto brick_key = [](const Ivector3& c)
			{ return (u64(u32(c.x) & 0x1FFFFF) << 42) | (u64(u32(c.y) & 0x1FFFFF) << 21) | u64(u32(c.z) & 0x1FFFFF); };
			std::unordered_map<u64, u32> ref_brick;
			for (u32 i = 0; i < ref.bricks.size(); ++i)
				ref_brick.emplace(brick_key(ref.bricks[i].coord), i);
			const int B = int(sgi::BRICK_DIM);
			for (const sgi::Brick& a : split.bricks)
			{
				const auto it = ref_brick.find(brick_key(a.coord));
				if (it == ref_brick.end() || memcmp(a.counts, ref.bricks[it->second].counts, sizeof(a.counts)) != 0)
				{
					skipped++;
					continue;
				}
				const sgi::Brick& b = ref.bricks[it->second];
				u32 i = 0;
				for (u32 p = 0; p < sgi::BRICK_POINTS; ++p)
					for (u32 k = 0; k < a.counts[p]; ++k, ++i)
					{
						const sgi::Sample &sa = a.samples[i], &sb = b.samples[i];
						if ((sa.info & sgi::INFO_HIDDEN) || (sb.info & sgi::INFO_HIDDEN))
							continue;
						const Fvector n = sgi::UnpackNormal(sa.normal);
						float La[4], Lb[4];
						sgi::UnpackSky(sa.light, La);
						sgi::UnpackSky(sb.light, Lb);
						const Light al = light_of(enc_split, sgi_internal::sh_visibility(La, n), sa.sun, sa.info);
						const Light bl = light_of(enc_ref, sgi_internal::sh_visibility(Lb, sgi::UnpackNormal(sb.normal)),
						                          sb.sun, sb.info);
						Fvector q;
						q.set(float(a.coord.x * B + int(p) % B) * split.spacing,
						      float(a.coord.y * B + int(p) / B % B) * split.spacing,
						      float(a.coord.z * B + int(p) / (B * B)) * split.spacing);
						q.mad(n, sgi::PlaneOffset(sa.plane, split.spacing));
						if (!(sa.info & sgi::INFO_BARE))
						{
							in(true, u32(&a - split.bricks.data()), i, q, n, al, bl);
							continue;
						}
						out(KIND_ZONE, u32(&a - split.bricks.data()), i, q, n, al, bl);
					}
			}
		}
		return skipped;
	};
	// Indoor records by reference sky visibility, the last all of them: |hemi difference| at night in bytes, the
	// largest of night and the lit hours, the signed sums at night and at 12 h.
	struct IndoorBytes
	{
		xr_vector<float> night, worst;
		double sum = 0.0, sum_noon = 0.0;
	};
	IndoorBytes indoor_bytes[BINS + 1];
	// Indoor records summed by 1 m cell and normal axis, and those over INDOOR_LISTED bytes at night or a lit hour.
	const float INDOOR_LISTED = 16.f;
	struct IndoorCell
	{
		Ivector3 cell;
		u32 axis, n, samples;
		double sky[2], sun[2][sgi::SUN_HOURS];
	};
	struct IndoorRecord
	{
		float bytes; // signed, the largest of night and the lit hours
		int hour; // -1: night
		bool sample;
		u32 source, index;
		Fvector p, n;
		float sky[2], sun[2];
	};
	std::unordered_map<u64, u32> indoor_index;
	xr_vector<IndoorCell> indoor_cells;
	xr_vector<IndoorRecord> indoor_far;
	mismatched = walk(outdoor, [&](bool sample, u32 source, u32 index, const Fvector& q, const Fvector& qn,
	                               const Light& stored, const Light& bl)
	{
		Light al = stored;
		float shade_sky, shade_sun[sgi::SUN_HOURS];
		if (indoor_shaded && qn.square_magnitude() > .5f && indoor_shade.Change(q, qn, shade_sky, shade_sun))
		{
			al.sky *= shade_sky;
			for (u32 k = 0; k < K; ++k)
				al.sun[k] *= shade_sun[k];
		}
		{
			const int cx = iFloor(q.x), cy = iFloor(q.y), cz = iFloor(q.z);
			const u32 axis = qn.square_magnitude() > .5f ? sgi::ColourAxis(qn) : 7;
			const u64 key = u64(axis) | (u64(u32(cx) & 0xFFFFF) << 3) | (u64(u32(cy) & 0xFFFFF) << 23) |
			                (u64(u32(cz) & 0xFFFFF) << 43);
			const auto it = indoor_index.emplace(key, u32(indoor_cells.size()));
			if (it.second)
			{
				IndoorCell fresh = {};
				fresh.cell.set(cx, cy, cz);
				fresh.axis = axis;
				indoor_cells.push_back(fresh);
			}
			IndoorCell& c = indoor_cells[it.first->second];
			c.n++;
			c.samples += sample ? 1 : 0;
			c.sky[0] += al.sky;
			c.sky[1] += bl.sky;
			for (u32 k = 0; k < K; ++k)
			{
				c.sun[0][k] += al.sun[k];
				c.sun[1][k] += bl.sun[k];
			}
			IndoorRecord r = {(hemi(al.sky) - hemi(bl.sky)) * 255.f, -1, sample, source, index, q, qn,
			                  {al.sky, bl.sky}, {0.f, 0.f}};
			for (u32 k = 0; k < K; ++k)
			{
				if (!(al.sun[k] > 0.f || bl.sun[k] > 0.f))
					continue;
				const float d =
				    (hemi(al.sky + DAY_WEIGHT * al.sun[k]) - hemi(bl.sky + DAY_WEIGHT * bl.sun[k])) * 255.f;
				if (_abs(d) > _abs(r.bytes))
				{
					r.bytes = d;
					r.hour = int(k);
					r.sun[0] = al.sun[k];
					r.sun[1] = bl.sun[k];
				}
			}
			if (_abs(r.bytes) > INDOOR_LISTED)
				indoor_far.push_back(r);
		}
		indoor.push_back(error(al, bl));
		const float night = (hemi(al.sky) - hemi(bl.sky)) * 255.f;
		const float noon =
		    (hemi(al.sky + DAY_WEIGHT * al.sun[12]) - hemi(bl.sky + DAY_WEIGHT * bl.sun[12])) * 255.f;
		const float worst = measure(al, bl).steps;
		const u32 rows[2] = {bin_of(bl.sky), BINS};
		for (u32 b : rows)
		{
			indoor_bytes[b].night.push_back(_abs(night));
			indoor_bytes[b].worst.push_back(worst);
			indoor_bytes[b].sum += night;
			indoor_bytes[b].sum_noon += noon;
		}
	});

	auto percentile = [](xr_vector<float>& v, float q)
	{
		const u32 k = _min(u32(q * float(v.size() - 1) + .5f), u32(v.size() - 1));
		std::nth_element(v.begin(), v.begin() + k, v.end());
		return v[k];
	};
	// |error| p50, p90, p99, mean signed error, shares darker and lighter by more than 10%.
	auto summary = [&](xr_vector<float>& v, LPSTR out, u32 size)
	{
		if (v.empty())
		{
			xr_strcpy(out, size, "none");
			return;
		}
		double mean = 0.0;
		u32 darker = 0, lighter = 0;
		for (float& x : v)
		{
			mean += x;
			darker += x < -.1f ? 1 : 0;
			lighter += x > .1f ? 1 : 0;
			x = _abs(x);
		}
		const float count = float(v.size());
		xr_sprintf(out, size, "|e| %.1f / %.1f / %.1f%%, mean %+.1f%%, darker / lighter by >10%% %.1f / %.1f%%",
		           percentile(v, .5f) * 100.f, percentile(v, .9f) * 100.f, percentile(v, .99f) * 100.f,
		           float(mean / count) * 100.f, float(darker) / count * 100.f, float(lighter) / count * 100.f);
	};
	string512 t0, t1;
	Msg("*   error: relative change of the written hemi against the reference's (hemi scale %.2f, anchor %.2f, gamma "
	    "%.2f), the largest of night and the daylight hours (sun bounce weight %.1f); |e| as p50 / p90 / p99; %u maps, "
	    "ranges, meshes or bricks differ between the files and are left out",
	    scale, anchor, gamma, DAY_WEIGHT, mismatched);
	for (u32 b = 0; b < BINS; ++b)
	{
		summary(by_bin[0][b], t0, sizeof(t0));
		summary(by_bin[1][b], t1, sizeof(t1));
		if (b < BINS - 1)
			Msg("*   reference sky visibility < %.2f, %u outdoor records:", EDGES[b], u32(by_bin[1][b].size()));
		else
			Msg("*   reference sky visibility from %.2f, %u outdoor records:", EDGES[b - 1], u32(by_bin[1][b].size()));
		Msg("*     split without tree shade: %s", t0);
		Msg("*     split with tree shade: %s", t1);
	}
	for (u32 k = 0; k < KINDS; ++k)
	{
		summary(by_kind[0][k], t0, sizeof(t0));
		summary(by_kind[1][k], t1, sizeof(t1));
		Msg("*   %s (%u): without shade %s; with %s", KIND_NAMES[k], u32(by_kind[1][k].size()), t0, t1);
	}
	for (u32 e = 0; e < 2; ++e)
	{
		summary(by_entry[0][e], t0, sizeof(t0));
		summary(by_entry[1][e], t1, sizeof(t1));
		Msg("*   %s (%u): without shade %s; with %s", e ? "outdoor records without a shade grid entry" :
		    "outdoor records with a shade grid entry", u32(by_entry[1][e].size()), t0, t1);
	}
	summary(indoor, t0, sizeof(t0));
	Msg("*   indoor lattice samples and indoor vertices (%u; %s): %s", u32(indoor.size()),
	    indoor_shaded ? "lit without the trees, the trees file's indoor shade applied" :
	                    "trees as occluders in both files, not shaded at load",
	    t0);
	Msg("*   those in hemi bytes, by reference sky visibility: mean signed at night and at 12 h; |night| p50 / p95 / "
	    "p99 and records over 4 / 8 / 16 bytes in %%; the largest of night and the lit hours the same:");
	for (u32 b = 0; b <= BINS; ++b)
	{
		IndoorBytes& st = indoor_bytes[b];
		if (st.night.empty())
			continue;
		const u32 n = u32(st.night.size());
		const float LIMITS[3] = {4.f, 8.f, 16.f};
		float over[2][3] = {};
		for (u32 i = 0; i < n; ++i)
			for (u32 l = 0; l < 3; ++l)
			{
				over[0][l] += st.night[i] > LIMITS[l] ? 100.f / float(n) : 0.f;
				over[1][l] += st.worst[i] > LIMITS[l] ? 100.f / float(n) : 0.f;
			}
		string64 name;
		if (b == BINS)
			xr_strcpy(name, sizeof(name), "all");
		else
			xr_sprintf(name, sizeof(name), b < BINS - 1 ? "< %.2f" : "from %.2f", b < BINS - 1 ? EDGES[b] : EDGES[b - 1]);
		const float n50 = percentile(st.night, .5f), n95 = percentile(st.night, .95f), n99 = percentile(st.night, .99f);
		const float w50 = percentile(st.worst, .5f), w95 = percentile(st.worst, .95f), w99 = percentile(st.worst, .99f);
		Msg("*     %s (%u): %+.2f, %+.2f; %.1f / %.1f / %.1f, %.2f / %.2f / %.2f; %.1f / %.1f / %.1f, %.2f / %.2f / %.2f",
		    name, n, float(st.sum / double(n)), float(st.sum_noon / double(n)), n50, n95, n99, over[0][0], over[0][1],
		    over[0][2], w50, w95, w99, over[1][0], over[1][1], over[1][2]);
	}
	{
		// A cell's largest hemi difference of its mean light, at night or a lit hour.
		struct CellFar
		{
			u32 cell;
			float bytes;
			int hour;
		};
		xr_vector<CellFar> far_cells;
		u32 cells_counted = 0, cells_over[3] = {};
		for (u32 ci = 0; ci < indoor_cells.size(); ++ci)
		{
			const IndoorCell& c = indoor_cells[ci];
			if (c.n < 4)
				continue;
			cells_counted++;
			const float inv = 1.f / float(c.n);
			const float sa = float(c.sky[0]) * inv, sb = float(c.sky[1]) * inv;
			CellFar f = {ci, (hemi(sa) - hemi(sb)) * 255.f, -1};
			for (u32 k = 0; k < K; ++k)
			{
				const float ta = float(c.sun[0][k]) * inv, tb = float(c.sun[1][k]) * inv;
				if (!(ta > 0.f || tb > 0.f))
					continue;
				const float d = (hemi(sa + DAY_WEIGHT * ta) - hemi(sb + DAY_WEIGHT * tb)) * 255.f;
				if (_abs(d) > _abs(f.bytes))
				{
					f.bytes = d;
					f.hour = int(k);
				}
			}
			cells_over[0] += _abs(f.bytes) > 4.f ? 1 : 0;
			cells_over[1] += _abs(f.bytes) > 8.f ? 1 : 0;
			cells_over[2] += _abs(f.bytes) > 16.f ? 1 : 0;
			if (_abs(f.bytes) > 8.f)
				far_cells.push_back(f);
		}
		std::sort(far_cells.begin(), far_cells.end(),
		          [](const CellFar& a, const CellFar& b) { return _abs(a.bytes) > _abs(b.bytes); });
		Msg("*   indoor cells (1 m, normal axis; 7: vertices without a normal) of 4 or more records: %u, their mean light "
		    "over 4 / 8 / 16 bytes off at night or a lit hour: %u / %u / %u; the furthest (hour, -1 night; records, of "
		    "them lattice samples; sky visibility split / reference; sun at that hour the same), those over 8 bytes:",
		    cells_counted, cells_over[0], cells_over[1], cells_over[2]);
		for (u32 i = 0; i < u32(far_cells.size()); ++i)
		{
			const CellFar& f = far_cells[i];
			const IndoorCell& c = indoor_cells[f.cell];
			const float inv = 1.f / float(c.n);
			const u32 k = u32(_max(f.hour, 0));
			Msg("*     %+.1f bytes at %d h: %u records (%u samples), cell at %.1f %.1f %.1f, axis %u: %.4f / %.4f; %.4f / %.4f",
			    f.bytes, f.hour, c.n, c.samples, float(c.cell.x) + .5f, float(c.cell.y) + .5f, float(c.cell.z) + .5f,
			    c.axis, float(c.sky[0]) * inv, float(c.sky[1]) * inv, f.hour < 0 ? 0.f : float(c.sun[0][k]) * inv,
			    f.hour < 0 ? 0.f : float(c.sun[1][k]) * inv);
		}
		u32 by_hour[sgi::SUN_HOURS + 1] = {}, lighter = 0, far_samples = 0;
		for (const IndoorRecord& r : indoor_far)
		{
			by_hour[r.hour + 1]++;
			lighter += r.bytes > 0.f ? 1 : 0;
			far_samples += r.sample ? 1 : 0;
		}
		string512 hours = "";
		for (u32 k = 0; k <= K; ++k)
		{
			string32 one;
			xr_sprintf(one, sizeof(one), "%s%u", k ? " " : "", by_hour[k]);
			xr_strcat(hours, sizeof(hours), one);
		}
		std::sort(indoor_far.begin(), indoor_far.end(),
		          [](const IndoorRecord& a, const IndoorRecord& b) { return _abs(a.bytes) > _abs(b.bytes); });
		Msg("*   indoor records over %.0f bytes: %u (%u lattice samples, %u lighter than the reference); by the hour of "
		    "their largest difference, night first then 0..23: %s; the furthest (sky visibility split / reference; sun "
		    "at that hour the same):",
		    INDOOR_LISTED, u32(indoor_far.size()), far_samples, lighter, hours);
		for (u32 i = 0; i < _min(u32(indoor_far.size()), 40u); ++i)
		{
			const IndoorRecord& r = indoor_far[i];
			Msg("*     %+.1f bytes at %d h: %s %u record %u at %.2f %.2f %.2f, normal %.2f %.2f %.2f: %.4f / %.4f; %.4f / %.4f",
			    r.bytes, r.hour, r.sample ? "brick" : "vertex range", r.source, r.index, r.p.x, r.p.y, r.p.z, r.n.x,
			    r.n.y, r.n.z, r.sky[0], r.sky[1], r.sun[0], r.sun[1]);
		}
	}

	// Cell means: the light summed over a cell axis's records, so single records' noise averages out.
	struct CellError
	{
		float steps; // hemi bytes off the reference's, the largest of night and the three hours
		float error;
		u64 key;
	};
	auto steps = [&](const Light& a, const Light& r)
	{
		float worst = _abs(hemi(a.sky) - hemi(r.sky));
		for (u32 h : CELL_HOURS)
			worst = _max(worst, _abs(hemi(a.sky + DAY_WEIGHT * a.sun[h]) - hemi(r.sky + DAY_WEIGHT * r.sun[h])));
		return worst * 255.f;
	};
	xr_vector<float> cell_bin[2][BINS];
	// With the shade: the cells' bytes off the reference, by bin and of the cells of 4 or more records.
	xr_vector<float> cell_steps[BINS + 1];
	xr_vector<CellError> worst;
	for (auto& kv : cells)
	{
		Cell& c = kv.second;
		Light l[3];
		for (u32 i = 0; i < 3; ++i)
		{
			for (u32 k = 0; k < K; ++k)
				l[i].sun[k] = 0.f;
			l[i].sky = c.sky[i] / float(c.n);
			for (u32 h = 0; h < 3; ++h)
				l[i].sun[CELL_HOURS[h]] = c.sun[i][h] / float(c.n);
		}
		const u32 b = bin_of(l[2].sky);
		cell_bin[0][b].push_back(error(l[0], l[2]));
		const float e = error(l[1], l[2]);
		cell_bin[1][b].push_back(e);
		const float off = steps(l[1], l[2]);
		cell_steps[b].push_back(off);
		if (c.n >= 4)
		{
			cell_steps[BINS].push_back(off);
			worst.push_back({off, e, kv.first});
		}
		c.bin = b;
		const u32 noon = CELL_HOURS[1];
		c.own[0] = hemi(l[2].sky) * 255.f;
		c.own[1] = hemi(l[2].sky + DAY_WEIGHT * l[2].sun[noon]) * 255.f;
		c.off[0] = hemi(l[1].sky) * 255.f - c.own[0];
		c.off[1] = hemi(l[1].sky + DAY_WEIGHT * l[1].sun[noon]) * 255.f - c.own[1];
	}
	if (at)
	{
		const int ax = iFloor(at_point.x / cell_size), ay = iFloor(at_point.y / cell_size);
		const int az = iFloor(at_point.z / cell_size);
		Msg("* SGI compare at %.2f %.2f %.2f: the cells within 3 of it, as: cell, axis, records, mean sky visibility "
		    "without shade / with / reference, hemi bytes off with shade at night and at %02u h",
		    at_point.x, at_point.y, at_point.z, CELL_HOURS[1]);
		for (const auto& kv : cells)
		{
			const u64 key = kv.first;
			const Cell& c = kv.second;
			const int x = key_coord(key, 43), y = key_coord(key, 23), z = key_coord(key, 3);
			if (_abs(x - ax) > 3 || _abs(y - ay) > 3 || _abs(z - az) > 3)
				continue;
			const float n = float(c.n);
			Msg("*   %d %d %d axis %u: %u, %.4f / %.4f / %.4f, %+.1f, %+.1f", x, y, z, u32(key & 7), c.n, c.sky[0] / n,
			    c.sky[1] / n, c.sky[2] / n, c.off[0], c.off[1]);
		}
		Msg("* SGI compare: done in %.0f s", timer.GetElapsed_sec());
		return;
	}
	// Cells next to each other in their plane (the same axis): how far the split's difference to the reference
	// changes from one to the other, how far the reference itself does and how far the split with its shade does; the
	// larger of night and CELL_HOURS[1]. [0] all pairs, then by the bin of the darker cell.
	xr_vector<float> pair_added[1 + BINS], pair_own[1 + BINS], pair_split[1 + BINS];
	for (const auto& kv : cells)
	{
		const u64 key = kv.first;
		const Cell& c = kv.second;
		const u32 axis = u32(key & 7);
		const int at[3] = {key_coord(key, 43), key_coord(key, 23), key_coord(key, 3)};
		for (u32 dim = 0; dim < 3; ++dim)
		{
			if (dim == axis / 2)
				continue;
			int nb[3] = {at[0], at[1], at[2]};
			nb[dim]++;
			const auto it = cells.find((u64(u32(nb[0]) & 0xFFFFF) << 43) | (u64(u32(nb[1]) & 0xFFFFF) << 23) |
			                           (u64(u32(nb[2]) & 0xFFFFF) << 3) | axis);
			if (it == cells.end())
				continue;
			const Cell& o = it->second;
			const float added = _max(_abs(c.off[0] - o.off[0]), _abs(c.off[1] - o.off[1]));
			const float own = _max(_abs(c.own[0] - o.own[0]), _abs(c.own[1] - o.own[1]));
			const float split_own = _max(_abs(c.own[0] + c.off[0] - o.own[0] - o.off[0]),
			                             _abs(c.own[1] + c.off[1] - o.own[1] - o.off[1]));
			const u32 group = 1 + _min(c.bin, o.bin);
			pair_added[0].push_back(added);
			pair_added[group].push_back(added);
			pair_own[0].push_back(own);
			pair_own[group].push_back(own);
			pair_split[0].push_back(split_own);
			pair_split[group].push_back(split_own);
		}
	}
	// p50 / p95 / p99 and the counts over 4, 8 and 16.
	auto spread = [&](xr_vector<float>& v, LPSTR out, u32 size)
	{
		if (v.empty())
		{
			xr_strcpy(out, size, "none");
			return;
		}
		u32 over[3] = {};
		for (float x : v)
		{
			over[0] += x > 4.f ? 1 : 0;
			over[1] += x > 8.f ? 1 : 0;
			over[2] += x > 16.f ? 1 : 0;
		}
		xr_sprintf(out, size, "%.1f / %.1f / %.1f, %u / %u / %u over", percentile(v, .5f), percentile(v, .95f),
		           percentile(v, .99f), over[0], over[1], over[2]);
	};
	Msg("*   per %.0f m cell and normal axis (%u), the means of their records' light compared (night, %02u, %02u and "
	    "%02u h):",
	    cell_size, u32(cells.size()), CELL_HOURS[0], CELL_HOURS[1], CELL_HOURS[2]);
	for (u32 b = 0; b < BINS; ++b)
	{
		summary(cell_bin[0][b], t0, sizeof(t0));
		summary(cell_bin[1][b], t1, sizeof(t1));
		Msg("*     reference sky visibility %s %.2f (%u): without shade %s; with %s", b < BINS - 1 ? "<" : "from",
		    b < BINS - 1 ? EDGES[b] : EDGES[b - 1], u32(cell_bin[1][b].size()), t0, t1);
	}
	Msg("*   the cells' means with tree shade, hemi bytes off the reference (the largest of night and the three "
	    "hours): p50 / p95 / p99, cells over 4 / 8 / 16 bytes:");
	for (u32 b = 0; b <= BINS; ++b)
	{
		spread(cell_steps[b], t0, sizeof(t0));
		if (b < BINS)
			Msg("*     reference sky visibility %s %.2f (%u): %s", b < BINS - 1 ? "<" : "from",
			    b < BINS - 1 ? EDGES[b] : EDGES[b - 1], u32(cell_steps[b].size()), t0);
		else
			Msg("*     cells of 4 or more records (%u): %s", u32(cell_steps[b].size()), t0);
	}
	Msg("*   cells next to each other in their plane, with tree shade, hemi bytes (the larger of night and %02u h), "
	    "p50 / p95 / p99 and pairs over 4 / 8 / 16 bytes: how far the difference to the reference changes from one to "
	    "the other; how far the reference itself changes; how far the split with its shade changes:",
	    CELL_HOURS[1]);
	for (u32 g = 0; g <= BINS; ++g)
	{
		string512 t2;
		spread(pair_added[g], t0, sizeof(t0));
		spread(pair_own[g], t1, sizeof(t1));
		spread(pair_split[g], t2, sizeof(t2));
		if (!g)
			Msg("*     all pairs (%u): %s; %s; %s", u32(pair_added[g].size()), t0, t1, t2);
		else
			Msg("*     the darker cell's reference sky visibility %s %.2f (%u): %s; %s; %s",
			    g - 1 < BINS - 1 ? "<" : "from", g - 1 < BINS - 1 ? EDGES[g - 1] : EDGES[g - 2],
			    u32(pair_added[g].size()), t0, t1, t2);
	}
	const u32 listed = _min(u32(worst.size()), 12u);
	std::partial_sort(worst.begin(), worst.begin() + listed, worst.end(),
	                  [](const CellError& a, const CellError& b) { return a.steps > b.steps; });
	Msg("*   the %u cells of 4 or more records furthest from the reference with tree shade, in hemi bytes (sky "
	    "visibility without shade / with / reference; sun at %02u h the same):",
	    u32(listed), CELL_HOURS[1]);
	for (u32 i = 0; i < listed; ++i)
	{
		const u64 key = worst[i].key;
		const Cell& c = cells[key];
		auto coord = [&](u32 shift) { return int(s32(u32(key >> shift & 0xFFFFF) << 12) >> 12); };
		const float n = float(c.n);
		Msg("*     %.1f bytes (%+.0f%%): %s, %u records, cell at %.1f %.1f %.1f, axis %u: %.4f / %.4f / %.4f; %.4f / "
		    "%.4f / %.4f",
		    worst[i].steps, worst[i].error * 100.f, KIND_NAMES[c.kind], c.n, (float(coord(43)) + .5f) * cell_size,
		    (float(coord(23)) + .5f) * cell_size, (float(coord(3)) + .5f) * cell_size, u32(key & 7), c.sky[0] / n,
		    c.sky[1] / n, c.sky[2] / n, c.sun[0][1] / n, c.sun[1][1] / n, c.sun[2][1] / n);
		for (u32 m = 0; m < c.members; ++m)
		{
			const Member& r = c.member[m];
			string256 src;
			if (r.kind == KIND_TEXEL)
				xr_sprintf(src, "%s texel %u %u", split.texels[r.a].name.c_str(), r.b % split.texels[r.a].width,
				           r.b / split.texels[r.a].width);
			else if (r.kind == KIND_VERTEX)
				xr_sprintf(src, "vertex range %u (key %016llx) vertex %u", r.a, split.vertices[r.a].key, r.b);
			else if (r.kind == KIND_COLLAPSED)
				xr_sprintf(src, "collapsed mesh %u (key %016llx) vertex %u", r.a, split.collapsed[r.a].key, r.b);
			else
				xr_sprintf(src, "brick %d %d %d sample %u", split.bricks[r.a].coord.x, split.bricks[r.a].coord.y,
				           split.bricks[r.a].coord.z, r.b);
			Msg("*       %s at %.2f %.2f %.2f, normal %.2f %.2f %.2f: %.4f / %.4f / %.4f", src, r.p.x, r.p.y, r.p.z,
			    r.n.x, r.n.y, r.n.z, r.sky[0], r.sky[1], r.sky[2]);
		}
	}

	std::unordered_map<u64, Cell>().swap(cells);
	for (u32 u = 0; u < 2; ++u)
	{
		for (u32 b = 0; b < BINS; ++b)
			xr_vector<float>().swap(by_bin[u][b]);
		for (u32 k = 0; k < KINDS; ++k)
			xr_vector<float>().swap(by_kind[u][k]);
		for (u32 e = 0; e < 2; ++e)
			xr_vector<float>().swap(by_entry[u][e]);
	}

	// Oracle grids: the best a patch grid could do, its values taken from the reference itself. A patch is a cell of
	// ORACLE_SIZE metres and a normal axis (ColourAxis); a record takes its own patch's values (no blend between
	// patches), factors clamped to 0..2 as the shade grid's.
	const float ORACLE_SIZE[SIZES] = {1.f, 2.f, .5f};
	const float V_FLOOR = 1e-4f;
	struct Patch
	{
		float s_sky, r_sky; // sums of the split's and the reference's sky visibility
		double x, y, xx, xy; // sums of x = ln V of the split, y = ln (V of the reference / V of the split), V from V_FLOOR
		float s_sun[sgi::SUN_HOURS], r_sun[sgi::SUN_HOURS]; // sun bounce sums per hour
		u32 n;
	};
	// Sun factor forms: hours per factor, linear between factors.
	struct SunForm
	{
		u32 span;
		bool lerp;
		const char* name;
	};
	static constexpr u32 SUN_FORM_COUNT = 8;
	static const SunForm SUN_FORMS[SUN_FORM_COUNT] = {{24, false, "sun 1 a day"}, {8, false, "sun 3 a day"},
	                                                  {4, false, "sun 6 a day"},  {3, false, "sun 8 a day"},
	                                                  {2, false, "sun 12 a day"}, {1, false, "sun per hour"},
	                                                  {4, true, "sun 6 a day, lerp"}, {3, true, "sun 8 a day, lerp"}};
	static const char* const SKY_FORMS[3] = {"sky ratio of sums", "sky mean log ratio", "sky own-light fit"};
	// Per rule the sky form, the sun form (-1: the reference's own value) and the mode: RULE_ALL, RULE_REST (the
	// factors from the patch's records outside the record's own texel block, vertex run or zone sample, whose hours
	// share one stored curve; records alone in their patch left out), RULE_FOUR (patches of 4 or more records only),
	// RULE_SUN_DIM10 / 30 (the sun per hour in patches whose reference mean sky visibility is under 0.1 / 0.3, one
	// factor a day in the others), RULE_FINE_DIM10 (at 0.5 m only: the 0.5 m patch's values where the 1 m patch
	// around it has a reference mean under 0.1, that 1 m patch's elsewhere).
	enum
	{
		RULE_ALL,
		RULE_REST,
		RULE_FOUR,
		RULE_SUN_DIM10,
		RULE_SUN_DIM30,
		RULE_FINE_DIM10
	};
	static const int RULE_FORMS[RULES][3] = {
	    {0, -1, RULE_ALL},  {1, -1, RULE_ALL},  {2, -1, RULE_ALL},  {-1, 0, RULE_ALL},  {-1, 1, RULE_ALL},
	    {-1, 2, RULE_ALL},  {-1, 3, RULE_ALL},  {-1, 4, RULE_ALL},  {-1, 5, RULE_ALL},  {-1, 6, RULE_ALL},
	    {-1, 7, RULE_ALL},  {0, 5, RULE_ALL},   {0, 7, RULE_ALL},   {0, -1, RULE_REST}, {-1, 0, RULE_REST},
	    {-1, 2, RULE_REST}, {-1, 4, RULE_REST}, {-1, 5, RULE_REST}, {0, 5, RULE_REST},  {-1, 5, RULE_FOUR},
	    {0, 5, RULE_FOUR},  {-1, 5, RULE_SUN_DIM10}, {-1, 5, RULE_SUN_DIM30}, {0, 5, RULE_SUN_DIM10},
	    {0, 5, RULE_SUN_DIM30}, {0, -1, RULE_FINE_DIM10}, {-1, 5, RULE_FINE_DIM10}, {0, 5, RULE_FINE_DIM10}};
	static const char* const RULE_MODES[6] = {"", ", rest of patch", ", patches of 4+",
	                                          " under 0.1, else 1 a day", " under 0.3, else 1 a day",
	                                          ", 0.5 m where the 1 m patch is under 0.1, else 1 m"};
	auto factor = [](float r, float a) { return a > 1e-6f ? _min(_max(r / a, 0.f), 2.f) : 1.f; };
	// Per sun form a factor per hour, from the per-hour sums of the split's and the reference's sun bounce.
	auto sun_factors = [&](const float* s_sun, const float* r_sun, float sun[][sgi::SUN_HOURS])
	{
		for (u32 g = 0; g < SUN_FORM_COUNT; ++g)
		{
			const u32 span = SUN_FORMS[g].span, groups = K / span;
			float f[sgi::SUN_HOURS];
			bool lit[sgi::SUN_HOURS];
			for (u32 q = 0; q < groups; ++q)
			{
				float sa = 0.f, sr = 0.f;
				for (u32 t = q * span; t < (q + 1) * span; ++t)
				{
					sa += s_sun[t];
					sr += r_sun[t];
				}
				f[q] = factor(sr, sa);
				lit[q] = sa > 1e-6f;
			}
			for (u32 k = 0; k < K; ++k)
			{
				if (!SUN_FORMS[g].lerp)
				{
					sun[g][k] = f[k / span];
					continue;
				}
				// Linear in the hour between the centres of the nearest groups with sun on either side.
				const float centre = .5f * float(span - 1);
				int lo = -1, hi = -1;
				for (u32 q = 0; q < groups; ++q)
					if (lit[q])
					{
						if (float(q * span) + centre <= float(k))
							lo = int(q);
						else if (hi < 0)
							hi = int(q);
					}
				if (lo >= 0 && hi >= 0)
				{
					const float c0 = float(u32(lo) * span) + centre, c1 = float(u32(hi) * span) + centre;
					const float w = (float(k) - c0) / (c1 - c0);
					sun[g][k] = f[lo] + (f[hi] - f[lo]) * w;
				}
				else
					sun[g][k] = lo >= 0 ? f[lo] : hi >= 0 ? f[hi] : 1.f;
			}
		}
	};
	auto no_indoor = [](bool, u32, u32, const Fvector&, const Fvector&, const Light&, const Light&) {};
	const u32 records = stats[ROW_NONE * GROUPS].n;
	u32 cross[BINS][BINS] = {};
	u32 patch_count[SIZES] = {}, fitted[SIZES] = {}, alone[SIZES] = {};
	// 1 m patches by reference mean under 0.1 and under 0.3; the 0.5 m patches inside those.
	u32 dim_patches[2] = {}, fine_patches[2] = {};
	xr_vector<u64> coarse_keys; // the 1 m pass's keys and patches, for the 0.5 m pass
	xr_vector<Patch> coarse;
	struct Pending
	{
		u32 kind, group, patch, coarse;
		Light a, r;
	};
	struct Part
	{
		float s_sky, r_sky, s_sun[sgi::SUN_HOURS], r_sun[sgi::SUN_HOURS];
		u32 n;
	};
	xr_vector<Pending> pending;
	std::unordered_map<u64, Part> parts;
	for (u32 z = 0; z < SIZES; ++z)
	{
		const float size = ORACLE_SIZE[z];
		xr_vector<u64> keys;
		keys.reserve(records);
		walk([&](u32, u32, u32, const Fvector& p, const Fvector& n, const Light&, const Light&)
		     { keys.push_back(key_of(p, sgi::ColourAxis(n), size)); }, no_indoor);
		std::sort(keys.begin(), keys.end());
		keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
		keys.shrink_to_fit();
		patch_count[z] = u32(keys.size());
		xr_vector<Patch> patches(keys.size());
		auto patch_of = [&](const Fvector& p, const Fvector& n) -> Patch&
		{
			const u64 k = key_of(p, sgi::ColourAxis(n), size);
			return patches[u32(std::lower_bound(keys.begin(), keys.end(), k) - keys.begin())];
		};
		walk([&](u32, u32, u32, const Fvector& p, const Fvector& n, const Light& a, const Light& r)
		     {
			     Patch& c = patch_of(p, n);
			     const double x = log(double(_max(a.sky, V_FLOOR))), y = log(double(_max(r.sky, V_FLOOR))) - x;
			     c.s_sky += a.sky;
			     c.r_sky += r.sky;
			     c.x += x;
			     c.y += y;
			     c.xx += x * x;
			     c.xy += x * y;
			     for (u32 k = 0; k < K; ++k)
			     {
				     c.s_sun[k] += a.sun[k];
				     c.r_sun[k] += r.sun[k];
			     }
			     c.n++;
		     }, no_indoor);
		if (size == 1.f)
		{
			// The oracle's sky factor and per-hour sun factors as a tree shade grid: scored through the load's blend
			// and written as a trees file with the split's tree placements.
			struct Item
			{
				Ivector3 block;
				u32 axis, bit, patch;
			};
			const int D = int(sgi::COLOUR_BLOCK_DIM);
			xr_vector<Item> items(keys.size());
			for (u32 i = 0; i < keys.size(); ++i)
			{
				const u64 key = keys[i];
				auto coord = [&](u32 shift) { return int(s32(u32(key >> shift & 0xFFFFF) << 12) >> 12); };
				const Ivector3 c = {coord(43), coord(23), coord(3)};
				const Ivector3 b = {sgi::FloorDiv(c.x, D), sgi::FloorDiv(c.y, D), sgi::FloorDiv(c.z, D)};
				items[i] = {b, u32(key & 7), u32(c.x - b.x * D) + u32(c.y - b.y * D) * 4 + u32(c.z - b.z * D) * 16, i};
			}
			std::sort(items.begin(), items.end(), [](const Item& a, const Item& b)
			{
				if (a.block.x != b.block.x || a.block.y != b.block.y || a.block.z != b.block.z)
					return sgi::ColourBlockBefore(a.block, b.block);
				return a.axis != b.axis ? a.axis < b.axis : a.bit < b.bit;
			});
			sgi::ShadeGrid grid;
			grid.cell = size;
			for (const Item& it : items)
			{
				if (grid.blocks.empty() || grid.blocks.back().coord.x != it.block.x ||
				    grid.blocks.back().coord.y != it.block.y || grid.blocks.back().coord.z != it.block.z)
				{
					sgi::ColourBlock b;
					b.coord = it.block;
					for (u64& m : b.mask)
						m = 0;
					grid.blocks.push_back(b);
				}
				grid.blocks.back().mask[it.axis] |= u64(1) << it.bit;
				const Patch& c = patches[it.patch];
				grid.sky.push_back(sgi::PackShadeSky(factor(c.r_sky, c.s_sky)));
				for (u32 k = 0; k < K; ++k)
					grid.sun.push_back(sgi::PackShadeSun(factor(c.r_sun[k], c.s_sun[k])));
			}
			sgi::ShadeIndex blend(grid);
			walk([&](u32 kind, u32, u32, const Fvector& p, const Fvector& n, const Light& a, const Light& r)
			     {
				     const u32 bin = bin_of(r.sky);
				     const Patch& own = patch_of(p, n);
				     const u32 patch_bin = bin_of(own.r_sky / float(_max(own.n, 1u)));
				     float f_sky = 1.f, f_sun[sgi::SUN_HOURS];
				     Light s = a;
				     if (index.Valid() && index.Change(p, n, f_sky, f_sun))
				     {
					     s.sky *= f_sky;
					     for (u32 k = 0; k < K; ++k)
						     s.sun[k] *= f_sun[k];
				     }
				     add_to(cross_stat[(0 * BINS + bin) * BINS + patch_bin], error(s, r));
				     if (!blend.Change(p, n, f_sky, f_sun))
					     return;
				     s = a;
				     s.sky *= f_sky;
				     for (u32 k = 0; k < K; ++k)
					     s.sun[k] *= f_sun[k];
				     const Miss miss = measure(s, r);
				     add_miss(ROW_GRID, kind, bin, miss);
				     fair_add(FAIR_GRID_BY_MEAN, 1, s, r);
				     add_to(cross_stat[(1 * BINS + bin) * BINS + patch_bin], miss.e);
				     Light part = r;
				     part.sky = s.sky;
				     add_miss(ROW_GRID_SKY, kind, bin, measure(part, r));
				     part = s;
				     part.sky = r.sky;
				     add_miss(ROW_GRID_SUN, kind, bin, measure(part, r));
			     }, no_indoor);
			if (split.part[sgi::FILE_TREES].present)
			{
				IWriter* w = FS.w_open("$level$", sgi::ORACLE_TREES_FILE);
				if (w && w->valid())
				{
					std::swap(split.shade, grid);
					sgi::Save(split, sgi::FILE_TREES, *w);
					std::swap(split.shade, grid);
					Msg("* SGI compare: wrote %s: %s with the oracle's tree shade, %u entries", sgi::ORACLE_TREES_FILE,
					    sgi::FileName(sgi::FILE_TREES), grid.Count());
				}
				else
					Msg("! SGI compare: cannot write %s", sgi::ORACLE_TREES_FILE);
				if (w)
					FS.w_close(w);
			}
		}
		// The records of one band (a row of texel blocks, a vertex run, a zone sample) are held back, so that the
		// sums of a record's own block or run within its patch can be taken out of the patch's.
		pending.clear();
		auto evaluate = [&](const Pending& e)
		{
			const Patch& c = patches[e.patch];
			const Part& own = parts.find(u64(e.patch) << 32 | e.group)->second;
			const Light &a = e.a, &r = e.r;
			const double cn = double(c.n), mx = c.x / cn, my = c.y / cn, var = c.xx / cn - mx * mx;
			const double beta = c.n >= 4 && var > 1e-4 ? (c.xy / cn - mx * my) / var : 0.0;
			fitted[z] += beta != 0.0 ? 1 : 0;
			const double x = log(double(_max(a.sky, V_FLOOR)));
			// Sky: one factor as the ratio of the sums, one as the mean log ratio, the own-light fit.
			const float sky[3] = {factor(c.r_sky, c.s_sky), _min(float(exp(my)), 2.f),
			                      _min(float(exp(my + beta * (x - mx))), 2.f)};
			float sun[SUN_FORM_COUNT][sgi::SUN_HOURS];
			sun_factors(c.s_sun, c.r_sun, sun);
			const bool rest = c.n > own.n;
			float rest_sky = 1.f, rest_sun[SUN_FORM_COUNT][sgi::SUN_HOURS];
			if (rest)
			{
				float s_sun[sgi::SUN_HOURS], r_sun[sgi::SUN_HOURS];
				for (u32 k = 0; k < K; ++k)
				{
					s_sun[k] = _max(c.s_sun[k] - own.s_sun[k], 0.f);
					r_sun[k] = _max(c.r_sun[k] - own.r_sun[k], 0.f);
				}
				rest_sky = factor(_max(c.r_sky - own.r_sky, 0.f), _max(c.s_sky - own.s_sky, 0.f));
				sun_factors(s_sun, r_sun, rest_sun);
			}
			else
				alone[z]++;
			const u32 bin = bin_of(r.sky);
			if (size == 1.f)
				cross[bin][bin_of(c.r_sky / float(c.n))]++;
			const float patch_mean = c.r_sky / float(c.n);
			const Patch* big = e.coarse != u32(-1) ? &coarse[e.coarse] : nullptr;
			float big_sky = 1.f, big_mean = 0.f, big_sun[SUN_FORM_COUNT][sgi::SUN_HOURS];
			if (big)
			{
				big_sky = factor(big->r_sky, big->s_sky);
				big_mean = big->r_sky / float(_max(big->n, 1u));
				sun_factors(big->s_sun, big->r_sun, big_sun);
			}
			for (u32 rule = 0; rule < RULES; ++rule)
			{
				const int* form = RULE_FORMS[rule];
				if ((form[2] == RULE_REST && !rest) || (form[2] == RULE_FOUR && c.n < 4) ||
				    (form[2] == RULE_FINE_DIM10 && !big))
					continue;
				u32 sun_form = form[1] < 0 ? 0 : u32(form[1]);
				if (form[2] == RULE_SUN_DIM10)
					sun_form = patch_mean < .1f ? 5 : 0;
				if (form[2] == RULE_SUN_DIM30)
					sun_form = patch_mean < .3f ? 5 : 0;
				const bool wide = form[2] == RULE_FINE_DIM10 && big_mean >= .1f;
				float (*hours)[sgi::SUN_HOURS] = form[2] == RULE_REST ? rest_sun : wide ? big_sun : sun;
				Light t;
				t.sky = form[0] < 0 ? r.sky :
				        a.sky * (form[2] == RULE_REST ? rest_sky : wide ? big_sky : sky[form[0]]);
				for (u32 k = 0; k < K; ++k)
					t.sun[k] = form[1] < 0 ? r.sun[k] : a.sun[k] * hours[sun_form][k];
				add_miss(ROW_ORACLE + z * RULES + rule, e.kind, bin, measure(t, r));
			}
		};
		auto flush = [&]()
		{
			parts.clear();
			for (const Pending& e : pending)
			{
				Part& own = parts[u64(e.patch) << 32 | e.group];
				own.s_sky += e.a.sky;
				own.r_sky += e.r.sky;
				for (u32 k = 0; k < K; ++k)
				{
					own.s_sun[k] += e.a.sun[k];
					own.r_sun[k] += e.r.sun[k];
				}
				own.n++;
			}
			for (const Pending& e : pending)
				evaluate(e);
			pending.clear();
		};
		u64 band = u64(-1);
		walk([&](u32 kind, u32 a, u32 b, const Fvector& p, const Fvector& n, const Light& al, const Light& rl)
		     {
			     u32 row = b, group = 0;
			     if (kind == KIND_TEXEL)
			     {
				     const u32 width = split.texels[a].width;
				     row = (b / width) >> sgi::TEXEL_BLOCK_SHIFT;
				     group = (b % width) >> sgi::TEXEL_BLOCK_SHIFT;
			     }
			     else if (kind != KIND_ZONE)
				     row = b / sgi::VERTEX_RUN;
			     const u64 now = u64(kind) << 60 | u64(a) << 28 | row;
			     if (now != band)
			     {
				     flush();
				     band = now;
			     }
			     Pending e;
			     e.kind = kind;
			     e.group = group;
			     e.patch = u32(&patch_of(p, n) - patches.data());
			     e.coarse = u32(-1);
			     if (size == .5f && !coarse_keys.empty())
			     {
				     const u64 k = key_of(p, sgi::ColourAxis(n), 1.f);
				     const auto it = std::lower_bound(coarse_keys.begin(), coarse_keys.end(), k);
				     if (it != coarse_keys.end() && *it == k)
					     e.coarse = u32(it - coarse_keys.begin());
			     }
			     e.a = al;
			     e.r = rl;
			     pending.push_back(e);
		     }, no_indoor);
		flush();
		if (size == 1.f)
		{
			for (const Patch& c : patches)
			{
				const float mean = c.r_sky / float(_max(c.n, 1u));
				dim_patches[0] += mean < .1f ? 1 : 0;
				dim_patches[1] += mean < .3f ? 1 : 0;
			}
			coarse_keys.swap(keys);
			coarse.swap(patches);
		}
		else if (size == .5f)
			for (u64 key : keys)
			{
				const Ivector3 half = {key_coord(key, 43), key_coord(key, 23), key_coord(key, 3)};
				const u64 k = (u64(u32(sgi::FloorDiv(half.x, 2)) & 0xFFFFF) << 43) |
				              (u64(u32(sgi::FloorDiv(half.y, 2)) & 0xFFFFF) << 23) |
				              (u64(u32(sgi::FloorDiv(half.z, 2)) & 0xFFFFF) << 3) | (key & 7);
				const auto it = std::lower_bound(coarse_keys.begin(), coarse_keys.end(), k);
				if (it == coarse_keys.end() || *it != k)
					continue;
				const Patch& c = coarse[u32(it - coarse_keys.begin())];
				const float mean = c.r_sky / float(_max(c.n, 1u));
				fine_patches[0] += mean < .1f ? 1 : 0;
				fine_patches[1] += mean < .3f ? 1 : 0;
			}
	}

	auto median = [&](const Stat& t)
	{
		u32 c = 0;
		for (u32 i = 0; i < HIST; ++i)
		{
			c += t.hist[i];
			if (2 * c >= t.n)
				return (float(i) + .5f) * HIST_STEP;
		}
		return float(HIST) * HIST_STEP;
	};
	auto text_of = [&](const Stat& t, LPSTR out, u32 size)
	{
		if (!t.n)
			xr_strcpy(out, size, "-");
		else
			xr_sprintf(out, size, "%.1f %+.1f %.0f/%.0f", median(t) * 100.f, float(t.sum / double(t.n)) * 100.f,
			           float(t.lighter) / float(t.n) * 100.f, float(t.darker) / float(t.n) * 100.f);
	};
	auto row_name = [&](u32 row, LPSTR out, u32 size)
	{
		if (row == ROW_NONE)
			xr_strcpy(out, size, "split without tree shade");
		else if (row == ROW_FLOOD)
			xr_strcpy(out, size, "split with its tree shade");
		else if (row == ROW_FLOOD_SKY)
			xr_strcpy(out, size, "its tree shade on the sky alone, sun exact");
		else if (row == ROW_FLOOD_SUN)
			xr_strcpy(out, size, "its tree shade on the sun alone, sky exact");
		else if (row == ROW_GRID)
			xr_strcpy(out, size, "oracle grid (1 m) through the load blend");
		else if (row == ROW_GRID_SKY)
			xr_strcpy(out, size, "oracle grid on the sky alone, sun exact");
		else if (row == ROW_GRID_SUN)
			xr_strcpy(out, size, "oracle grid on the sun alone, sky exact");
		else
		{
			const int* form = RULE_FORMS[(row - ROW_ORACLE) % RULES];
			xr_sprintf(out, size, "%.1f m: %s, %s%s", ORACLE_SIZE[(row - ROW_ORACLE) / RULES],
			           form[0] < 0 ? "sky exact" : SKY_FORMS[form[0]], form[1] < 0 ? "sun exact" : SUN_FORMS[form[1]].name,
			           RULE_MODES[form[2]]);
		}
	};
	{
		static const char* const FAIR_NAMES[FAIR_ROWS] = {
		    "with tree shade, records by the reference's sky visibility", "with tree shade, records by their own",
		    "with tree shade, records by the mean of the two", "oracle grid (1 m) through the load blend, by the mean"};
		Msg("*   signed difference to the reference over the mean of the two hemis: at night median %% / mean %%, over the "
		    "lit hours median %% / mean %%; < .01 | .01-.03 | .03-.1 | .1-.3 | from .3");
		for (u32 row = 0; row < FAIR_ROWS; ++row)
		{
			string1024 text;
			text[0] = 0;
			for (u32 b = 0; b < BINS; ++b)
			{
				const FairStat& t = fair[row * BINS + b];
				float median[2] = {0.f, 0.f};
				for (u32 m = 0; m < 2; ++m)
				{
					u32 seen = 0;
					for (u32 i = 0; i < FAIR_HIST && t.n[m]; ++i)
					{
						seen += t.hist[m][i];
						if (seen * 2 >= t.n[m])
						{
							median[m] = (float(i) - float(FAIR_HIST / 2)) * FAIR_UNIT;
							break;
						}
					}
				}
				string128 part;
				xr_sprintf(part, "%s%u: %+.1f / %+.1f, %+.1f / %+.1f", b ? " | " : "", t.n[0], median[0] * 100.f,
				           float(t.sum[0] / double(_max(t.n[0], 1u))) * 100.f, median[1] * 100.f,
				           float(t.sum[1] / double(_max(t.n[1], 1u))) * 100.f);
				xr_strcat(text, sizeof(text), part);
			}
			Msg("*     %s: %s", FAIR_NAMES[row], text);
		}
	}
	Msg("* SGI oracle: patch values taken from the reference (the best a patch grid could do), each record its own "
	    "patch's, no blend; cells as p50 |e| %%, mean e %%, lighter / darker by >10%% in %% of the records");
	for (u32 z = 0; z < SIZES; ++z)
		Msg("*   %.1f m: %u patches, %.1f records each; own-light fit in patches of 4 or more records with spread, "
		    "%.0f%% of the records; %.1f%% of the records have no other block, run or zone sample in their patch (left "
		    "out of the rest-of-patch rows)",
		    ORACLE_SIZE[z], patch_count[z], float(records) / float(_max(patch_count[z], 1u)),
		    float(fitted[z]) / float(_max(records, 1u)) * 100.f, float(alone[z]) / float(_max(records, 1u)) * 100.f);
	Msg("*   1 m patches with a reference mean sky visibility under 0.1: %u, under 0.3: %u, of %u; 0.5 m patches inside "
	    "the former: %u, inside the latter: %u, of %u",
	    dim_patches[0], dim_patches[1], patch_count[0], fine_patches[0], fine_patches[1], patch_count[2]);
	string128 name, cell;
	string1024 line;
	Msg("*   by reference sky visibility: all | < .01 | .01-.03 | .03-.1 | .1-.3 | from .3");
	for (u32 row = 0; row < ROWS; ++row)
	{
		row_name(row, name, sizeof(name));
		xr_sprintf(line, "*     %-56s", name);
		for (u32 g = 0; g < 1 + BINS; ++g)
		{
			text_of(stats[row * GROUPS + g], cell, sizeof(cell));
			xr_strcat(line, g ? " | " : " ");
			xr_strcat(line, cell);
		}
		Msg("%s", line);
	}
	// The value under which the share q of a histogram's n entries lies.
	auto quantile = [](const u32* hist, u32 size, u32 n, float q, float unit)
	{
		const double target = double(q) * double(n);
		double c = 0.0;
		for (u32 i = 0; i < size; ++i)
		{
			c += double(hist[i]);
			if (c >= target)
				return (float(i) + .5f) * unit;
		}
		return float(size) * unit;
	};
	Msg("*   tails by reference sky visibility, cells as: |e| p95 / p99 in %%; hemi bytes off the reference p50 / p95 / "
	    "p99; records over 8 / 16 bytes in %%; the difference's change from one lit hour to the next p95 / p99 bytes: "
	    "all | < .01 | .01-.03 | .03-.1 | .1-.3 | from .3");
	for (u32 row = 0; row < ROWS; ++row)
	{
		if (row >= ROW_ORACLE)
		{
			// Of the oracle's rules: the sky ratio alone and with the sun per hour, whole grid, with the sun by need
			// and with the finer cells.
			const int* form = RULE_FORMS[(row - ROW_ORACLE) % RULES];
			const bool sun = form[1] == 5 && (form[2] == RULE_ALL || form[2] == RULE_SUN_DIM30 || form[2] == RULE_FINE_DIM10);
			const bool sky = form[1] < 0 && (form[2] == RULE_ALL || form[2] == RULE_FINE_DIM10);
			if (form[0] != 0 || !(sun || sky))
				continue;
		}
		row_name(row, name, sizeof(name));
		xr_sprintf(line, "*     %-56s", name);
		for (u32 g = 0; g < 1 + BINS; ++g)
		{
			const Stat& t = stats[row * GROUPS + g];
			const StepStat& st = step_stats[row * (1 + BINS) + g];
			if (!t.n || !st.n)
				xr_strcpy(cell, "-");
			else
			{
				u32 over[2] = {};
				for (u32 i = u32(8.f / STEP_UNIT); i < STEP_HIST; ++i)
				{
					over[0] += st.steps[i];
					over[1] += i >= u32(16.f / STEP_UNIT) ? st.steps[i] : 0;
				}
				xr_sprintf(cell, "%.0f/%.0f; %.1f/%.1f/%.1f; %.2f/%.2f; %.1f/%.1f",
				           quantile(t.hist, HIST, t.n, .95f, HIST_STEP) * 100.f,
				           quantile(t.hist, HIST, t.n, .99f, HIST_STEP) * 100.f,
				           quantile(st.steps, STEP_HIST, st.n, .5f, STEP_UNIT),
				           quantile(st.steps, STEP_HIST, st.n, .95f, STEP_UNIT),
				           quantile(st.steps, STEP_HIST, st.n, .99f, STEP_UNIT), float(over[0]) / float(st.n) * 100.f,
				           float(over[1]) / float(st.n) * 100.f, quantile(st.hour, STEP_HIST, st.n, .95f, STEP_UNIT),
				           quantile(st.hour, STEP_HIST, st.n, .99f, STEP_UNIT));
			}
			xr_strcat(line, g ? " | " : " ");
			xr_strcat(line, cell);
		}
		Msg("%s", line);
	}
	Msg("*   by kind: %s | %s | %s | %s", KIND_NAMES[0], KIND_NAMES[1], KIND_NAMES[2], KIND_NAMES[3]);
	for (u32 row = 0; row < ROWS; ++row)
	{
		row_name(row, name, sizeof(name));
		xr_sprintf(line, "*     %-56s", name);
		for (u32 k = 0; k < KINDS; ++k)
		{
			text_of(stats[row * GROUPS + 1 + BINS + k], cell, sizeof(cell));
			xr_strcat(line, k ? " | " : " ");
			xr_strcat(line, cell);
		}
		Msg("%s", line);
	}
	Msg("*   kind x reference sky visibility (records; without shade; with it): < .01 | .01-.03 | .03-.1 | .1-.3 | "
	    "from .3");
	for (u32 k = 0; k < KINDS; ++k)
	{
		xr_sprintf(line, "*     %-26s", KIND_NAMES[k]);
		for (u32 b = 0; b < BINS; ++b)
		{
			string128 c0, c1;
			text_of(kind_bin[(0 * KINDS + k) * BINS + b], c0, sizeof(c0));
			text_of(kind_bin[(1 * KINDS + k) * BINS + b], c1, sizeof(c1));
			xr_sprintf(cell, "%s%u; %s; %s", b ? " | " : " ", kind_bin[(1 * KINDS + k) * BINS + b].n, c0, c1);
			xr_strcat(line, cell);
		}
		Msg("%s", line);
	}
	Msg("*   records by their reference sky visibility (rows) against their 1 m patch's mean (columns), %% of the row:");
	for (u32 b = 0; b < BINS; ++b)
	{
		u32 total = 0;
		for (u32 c = 0; c < BINS; ++c)
			total += cross[b][c];
		xr_sprintf(line, "*     %-8s %8u:", b == 0 ? "< .01" : b == 1 ? ".01-.03" : b == 2 ? ".03-.1" : b == 3 ? ".1-.3" :
		           "from .3", total);
		for (u32 c = 0; c < BINS; ++c)
		{
			xr_sprintf(cell, " %5.1f", float(cross[b][c]) / float(_max(total, 1u)) * 100.f);
			xr_strcat(line, cell);
		}
		Msg("%s", line);
	}
	for (u32 u = 0; u < 2; ++u)
	{
		Msg("*   the same rows and columns, %s: p50 |e| %%, mean e %%, lighter / darker by >10%% in %%",
		    u ? "the oracle grid (1 m) through the load blend" : "the split with its tree shade");
		for (u32 b = 0; b < BINS; ++b)
		{
			xr_sprintf(line, "*     %-8s",
			           b == 0 ? "< .01" : b == 1 ? ".01-.03" : b == 2 ? ".03-.1" : b == 3 ? ".1-.3" : "from .3");
			for (u32 c = 0; c < BINS; ++c)
			{
				text_of(cross_stat[(u * BINS + b) * BINS + c], cell, sizeof(cell));
				xr_strcat(line, c ? " | " : " ");
				xr_strcat(line, cell);
			}
			Msg("%s", line);
		}
	}
	Msg("* SGI compare: done in %.0f s", timer.GetElapsed_sec());
}
