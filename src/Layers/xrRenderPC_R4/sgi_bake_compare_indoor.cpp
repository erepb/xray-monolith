#include "stdafx.h"
#include "sgi.h"
#include "sgi_internal.h"
#include "sgi_bake_compare.h"

#include <algorithm>
#include <unordered_map>

// Validation only (r__sgi_compare indoor): how well a tree shade by cell would give the indoor records their light with
// the trees, from a scene baked with every record passing the trees and the reference baked with the trees.
namespace sgi_internal
{
	namespace
	{
		const u32 K = sgi::SUN_HOURS;
		const float DAY_WEIGHT = 3.f;
		const u32 SIZES = 3;
		const float SIZE[SIZES] = {1.f, .5f, .25f};
		const u32 BINS = 5;
		const float EDGES[BINS - 1] = {.01f, .03f, .1f, .3f};
		const u32 HIST = 640; // steps of HIST_STEP bytes, the last holds the rest
		const float HIST_STEP = .1f;
		const u32 LISTED = 250;

		enum { REF, BARE, SPLIT, FILES };

		struct Record
		{
			Fvector p;
			u8 axis; // ColourAxis, 6 without a normal
			float sky[FILES];
			float sun[FILES][sgi::SUN_HOURS];
		};
		// Sums over a cell's records of REF and BARE.
		struct Cell
		{
			Ivector3 at;
			u32 axis;
			u32 n;
			float sky[2];
			float sun[2][sgi::SUN_HOURS];
		};
		struct Factors
		{
			float sky;
			float sun[sgi::SUN_HOURS];
		};
		struct Stat
		{
			u32 n = 0;
			double night = 0.0;
			u32 hist[2][HIST + 1] = {}; // |night|, the largest of night and the lit hours
			u32 over[2][3] = {};
		};

		u64 cell_key(u32 axis, int x, int y, int z)
		{
			return u64(axis) | (u64(u32(x) & 0x7FFFF) << 3) | (u64(u32(y) & 0x7FFFF) << 22) | (u64(u32(z) & 0x7FFFF) << 41);
		}

		float ratio(float with, float without) { return without > 1e-7f ? clampr(with / without, 0.f, 1.f) : 1.f; }

		float percentile(const u32* hist, u32 n, float q)
		{
			const u32 want = u32(q * float(n));
			u32 seen = 0;
			for (u32 i = 0; i <= HIST; ++i)
			{
				seen += hist[i];
				if (seen > want)
					return (float(i) + .5f) * HIST_STEP;
			}
			return float(HIST) * HIST_STEP;
		}
	}

	void compare_indoor(const sgi::Data& split, const sgi::Data& ref, const sgi::Data& bare, const Fvector* at,
	                    int hour)
	{
		const float scale = ps_r__sgi_hemi_scale, anchor = ps_r__sgi_anchor, gamma = ps_r__sgi_gamma;
		auto bytes = [&](float v) { return scale * sgi::Encode(_max(v, 0.f), anchor, gamma) * 255.f; };
		const sgi::Data* file[FILES] = {&ref, &bare, &split};

		xr_vector<Record> records;
		u32 skipped = 0;
		for (u32 v = 0; v < split.vertices.size(); ++v)
		{
			const sgi::VertexRange& a = split.vertices[v];
			if (a.outdoor)
				continue;
			bool same = true;
			for (u32 f = 0; f < FILES; ++f)
				same = same && v < file[f]->vertices.size() && file[f]->vertices[v].key == a.key &&
				       file[f]->vertices[v].lights.size() == a.lights.size();
			if (!same)
			{
				skipped++;
				continue;
			}
			for (u32 i = 0; i < a.lights.size(); ++i)
			{
				Record r;
				bool hidden = false;
				for (u32 f = 0; f < FILES; ++f)
				{
					const sgi::VertexLight& l = file[f]->vertices[v].lights[i];
					hidden = hidden || (l.info & sgi::INFO_HIDDEN);
					r.sky[f] = l.sky;
					for (u32 k = 0; k < K; ++k)
						r.sun[f][k] = sgi::UnpackSun(file[f]->Scene().encoding, l.sun, l.info, k);
				}
				if (hidden)
					continue;
				a.bounds.getcenter(r.p);
				r.axis = 6;
				if (a.points.size() == a.lights.size())
				{
					r.p = sgi::UnpackPoint(a.bounds, a.points[i].point);
					r.axis = u8(sgi::ColourAxis(sgi::UnpackNormal8(a.points[i].normal)));
				}
				records.push_back(r);
			}
		}
		const u32 vertex_records = u32(records.size());
		{
			auto brick_key = [](const Ivector3& c)
			{ return (u64(u32(c.x) & 0x1FFFFF) << 42) | (u64(u32(c.y) & 0x1FFFFF) << 21) | u64(u32(c.z) & 0x1FFFFF); };
			std::unordered_map<u64, u32> by_coord[2];
			for (u32 f = 0; f < 2; ++f)
				for (u32 i = 0; i < file[f]->bricks.size(); ++i)
					by_coord[f].emplace(brick_key(file[f]->bricks[i].coord), i);
			const int B = int(sgi::BRICK_DIM);
			for (const sgi::Brick& a : split.bricks)
			{
				const sgi::Brick* brick[FILES] = {nullptr, nullptr, &a};
				for (u32 f = 0; f < 2; ++f)
				{
					const auto it = by_coord[f].find(brick_key(a.coord));
					if (it != by_coord[f].end() && !memcmp(a.counts, file[f]->bricks[it->second].counts, sizeof(a.counts)))
						brick[f] = &file[f]->bricks[it->second];
				}
				if (!brick[REF] || !brick[BARE])
				{
					skipped++;
					continue;
				}
				u32 i = 0;
				for (u32 p = 0; p < sgi::BRICK_POINTS; ++p)
					for (u32 c = 0; c < a.counts[p]; ++c, ++i)
					{
						const sgi::Sample& sa = a.samples[i];
						if (sa.info & sgi::INFO_BARE)
							continue;
						Record r;
						bool hidden = false;
						for (u32 f = 0; f < FILES; ++f)
						{
							const sgi::Sample& s = brick[f]->samples[i];
							hidden = hidden || (s.info & sgi::INFO_HIDDEN);
							float L[4];
							sgi::UnpackSky(s.light, L);
							r.sky[f] = sh_visibility(L, sgi::UnpackNormal(s.normal));
							for (u32 k = 0; k < K; ++k)
								r.sun[f][k] = sgi::UnpackSun(file[f]->Scene().encoding, s.sun, s.info, k);
						}
						if (hidden)
							continue;
						const Fvector n = sgi::UnpackNormal(sa.normal);
						r.p.set(float(a.coord.x * B + int(p) % B) * split.spacing,
						        float(a.coord.y * B + int(p) / B % B) * split.spacing,
						        float(a.coord.z * B + int(p) / (B * B)) * split.spacing);
						r.p.mad(n, sgi::PlaneOffset(sa.plane, split.spacing));
						r.axis = u8(sgi::ColourAxis(n));
						records.push_back(r);
					}
			}
		}
		Msg("* SGI compare indoor: %u indoor records in the three files (%u vertices, %u lattice samples), %u vertex "
		    "ranges and bricks that differ left out",
		    u32(records.size()), vertex_records, u32(records.size()) - vertex_records, skipped);
		if (records.empty())
			return;

		xr_vector<Cell> cells[SIZES];
		std::unordered_map<u64, u32> index[SIZES];
		xr_vector<u32> record_cell[SIZES];
		for (u32 s = 0; s < SIZES; ++s)
		{
			record_cell[s].resize(records.size());
			for (u32 i = 0; i < records.size(); ++i)
			{
				const Record& r = records[i];
				const int x = iFloor(r.p.x / SIZE[s]), y = iFloor(r.p.y / SIZE[s]), z = iFloor(r.p.z / SIZE[s]);
				const auto it = index[s].emplace(cell_key(r.axis, x, y, z), u32(cells[s].size()));
				if (it.second)
				{
					Cell fresh = {};
					fresh.at.set(x, y, z);
					fresh.axis = r.axis;
					cells[s].push_back(fresh);
				}
				record_cell[s][i] = it.first->second;
				Cell& c = cells[s][it.first->second];
				c.n++;
				for (u32 f = 0; f < 2; ++f)
				{
					c.sky[f] += r.sky[f];
					for (u32 k = 0; k < K; ++k)
						c.sun[f][k] += r.sun[f][k];
				}
			}
		}

		// A cell's factors; less: a record of the cell left out of the sums.
		auto cell_factors = [&](const Cell& c, const Record* less, Factors& f)
		{
			f.sky = ratio(c.sky[REF] - (less ? less->sky[REF] : 0.f), c.sky[BARE] - (less ? less->sky[BARE] : 0.f));
			for (u32 k = 0; k < K; ++k)
				f.sun[k] = ratio(c.sun[REF][k] - (less ? less->sun[REF][k] : 0.f),
				                 c.sun[BARE][k] - (less ? less->sun[BARE][k] : 0.f));
		};
		auto own = [&](u32 s, u32 i, Factors& f) { cell_factors(cells[s][record_cell[s][i]], nullptr, f); };
		// The record's cell without the record; a cell of one record takes the next larger size.
		auto others = [&](u32 s, u32 i, Factors& f)
		{
			for (;;)
			{
				const Cell& c = cells[s][record_cell[s][i]];
				if (c.n > 1 || !s)
				{
					cell_factors(c, c.n > 1 ? &records[i] : nullptr, f);
					return;
				}
				s--;
			}
		};
		// The cells of the record's axis around it by their trilinear weights, as the load blends the grid.
		auto blend = [&](u32 s, u32 i, Factors& f)
		{
			const Record& r = records[i];
			const float gx = r.p.x / SIZE[s] - .5f, gy = r.p.y / SIZE[s] - .5f, gz = r.p.z / SIZE[s] - .5f;
			const int x0 = iFloor(gx), y0 = iFloor(gy), z0 = iFloor(gz);
			const float fx = gx - float(x0), fy = gy - float(y0), fz = gz - float(z0);
			float total = 0.f;
			Factors sum = {};
			for (u32 corner = 0; corner < 8; ++corner)
			{
				const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
				const float w = (ox ? fx : 1.f - fx) * (oy ? fy : 1.f - fy) * (oz ? fz : 1.f - fz);
				if (w <= 0.f)
					continue;
				const auto it = index[s].find(cell_key(r.axis, x0 + ox, y0 + oy, z0 + oz));
				if (it == index[s].end())
					continue;
				Factors one;
				cell_factors(cells[s][it->second], nullptr, one);
				total += w;
				sum.sky += w * one.sky;
				for (u32 k = 0; k < K; ++k)
					sum.sun[k] += w * one.sun[k];
			}
			if (total <= 0.f)
			{
				own(s, i, f);
				return;
			}
			f.sky = sum.sky / total;
			for (u32 k = 0; k < K; ++k)
				f.sun[k] = sum.sun[k] / total;
		};

		// at: the 1 m cells around that point, per normal axis: their records' mean sky visibility and sun bounce by
		// the hour in the tree-free scene and in the reference, the factor that takes one to the other and the mean
		// factor today's indoor grid gives those records. hour (not -1): that hour's sun factor in the grid's entries
		// there and around, and the spread of the records' factors.
		if (at)
		{
			sgi::ShadeIndex probe(split.shade_indoor);
			const bool probed = split.Scene().params.Find(sgi::PARAM_INDOOR_BARE) && probe.Valid();
			const int cx = iFloor(at->x), cy = iFloor(at->y), cz = iFloor(at->z);
			for (u32 axis = 0; axis < 6; ++axis)
			{
				const auto it = index[0].find(cell_key(axis, cx, cy, cz));
				if (it == index[0].end())
					continue;
				const Cell& c = cells[0][it->second];
				double grid_sky = 0.0, grid_sun[sgi::SUN_HOURS] = {};
				u32 shaded = 0;
				for (u32 i = 0; i < records.size(); ++i)
				{
					if (record_cell[0][i] != it->second)
						continue;
					Fvector n = {0.f, 0.f, 0.f};
					(&n.x)[axis / 2] = axis & 1 ? -1.f : 1.f;
					float sky, sun[sgi::SUN_HOURS];
					if (!probed || !probe.Change(records[i].p, n, sky, sun))
						continue;
					shaded++;
					grid_sky += sky;
					for (u32 k = 0; k < K; ++k)
						grid_sun[k] += sun[k];
				}
				const float inv = 1.f / float(c.n), ginv = 1.f / float(_max(shaded, 1u));
				Msg("*   at %.1f %.1f %.1f, axis %u: %u records (%u with a grid factor); sky visibility tree-free %.5f, "
				    "reference %.5f, factor needed %.3f, the grid's %.3f; hemi bytes %.1f -> %.1f",
				    float(cx) + .5f, float(cy) + .5f, float(cz) + .5f, axis, c.n, shaded, c.sky[BARE] * inv,
				    c.sky[REF] * inv, ratio(c.sky[REF], c.sky[BARE]), float(grid_sky) * ginv, bytes(c.sky[BARE] * inv),
				    bytes(c.sky[REF] * inv));
				if (probed && hour >= 0 && u32(hour) < K)
				{
					const sgi::ShadeGrid& grid = split.shade_indoor;
					auto value = [&](bool fine, int x, int y, int z, string32& out)
					{
						const u32 e = probe.Entry(fine, x, y, z, axis);
						if (e == u32(-1))
							xr_strcpy(out, "none");
						else
							xr_sprintf(out, "%.3f", sgi::ShadeSun((fine ? grid.fine_sun : grid.sun)[size_t(e) * K + hour]));
					};
					string32 v[8];
					value(false, cx, cy, cz, v[0]);
					value(false, cx - 1, cy, cz, v[1]);
					value(false, cx + 1, cy, cz, v[2]);
					value(false, cx, cy - 1, cz, v[3]);
					value(false, cx, cy + 1, cz, v[4]);
					value(false, cx, cy, cz - 1, v[5]);
					value(false, cx, cy, cz + 1, v[6]);
					Msg("*     %02d h sun factor in the grid: this cell %s; -x %s, +x %s, -y %s, +y %s, -z %s, +z %s", hour, v[0],
					    v[1], v[2], v[3], v[4], v[5], v[6]);
					for (u32 i = 0; i < 8; ++i)
						value(true, cx * 2 + int(i & 1), cy * 2 + int(i >> 1 & 1), cz * 2 + int(i >> 2), v[i]);
					Msg("*     its 0.5 m cells (x, then y, then z): %s %s %s %s %s %s %s %s", v[0], v[1], v[2], v[3], v[4], v[5],
					    v[6], v[7]);
					auto sky_value = [&](bool fine, int x, int y, int z, string32& out)
					{
						const u32 e = probe.Entry(fine, x, y, z, axis);
						if (e == u32(-1))
							xr_strcpy(out, "none");
						else
							xr_sprintf(out, "%.3f", sgi::ShadeSky((fine ? grid.fine_sky : grid.sky)[e]));
					};
					string32 own_sky;
					sky_value(false, cx, cy, cz, own_sky);
					for (u32 i = 0; i < 8; ++i)
						sky_value(true, cx * 2 + int(i & 1), cy * 2 + int(i >> 1 & 1), cz * 2 + int(i >> 2), v[i]);
					Msg("*     sky factor in the grid: this cell %s; its 0.5 m cells: %s %s %s %s %s %s %s %s", own_sky, v[0], v[1],
					    v[2], v[3], v[4], v[5], v[6], v[7]);
					xr_vector<float> got, needed;
					for (u32 i = 0; i < records.size(); ++i)
					{
						if (record_cell[0][i] != it->second)
							continue;
						Fvector n = {0.f, 0.f, 0.f};
						(&n.x)[axis / 2] = axis & 1 ? -1.f : 1.f;
						float sky, sun[sgi::SUN_HOURS];
						if (!probe.Change(records[i].p, n, sky, sun))
							continue;
						got.push_back(sun[hour]);
						if (records[i].sun[BARE][hour] > 1e-5f)
							needed.push_back(records[i].sun[REF][hour] / records[i].sun[BARE][hour]);
					}
					auto spread = [](xr_vector<float>& of, string128& out)
					{
						if (of.empty())
						{
							xr_strcpy(out, "none");
							return;
						}
						std::sort(of.begin(), of.end());
						const size_t last = of.size() - 1;
						xr_sprintf(out, "%.3f / %.3f / %.3f / %.3f / %.3f", of[0], of[last / 4], of[last / 2], of[last * 3 / 4],
						           of[last]);
					};
					string128 a, b;
					spread(got, a);
					spread(needed, b);
					Msg("*     the records' factor at that hour, least / quartiles / most: the grid's %s; needed %s (%u records "
					    "with a bounce)",
					    a, b, u32(needed.size()));
				}
				for (u32 k = 0; k < K; ++k)
				{
					const float b = c.sun[BARE][k] * inv, r = c.sun[REF][k] * inv, g = float(grid_sun[k]) * ginv;
					if (!(b > 0.f || r > 0.f))
						continue;
					Msg("*     %02u h: sun bounce tree-free %.5f, reference %.5f, factor needed %.3f, the grid's %.3f; hemi "
					    "bytes with the sky: tree-free %.1f, reference %.1f, with the grid %.1f",
					    k, b, r, ratio(c.sun[REF][k], c.sun[BARE][k]), g, bytes(c.sky[BARE] * inv + DAY_WEIGHT * b),
					    bytes(c.sky[REF] * inv + DAY_WEIGHT * r),
					    bytes(c.sky[BARE] * inv * float(grid_sky) * ginv + DAY_WEIGHT * b * g));
				}
			}
			return;
		}

		enum
		{
			ROW_BARE, ROW_SPLIT, ROW_OWN, ROW_OTHERS = ROW_OWN + SIZES, ROW_BLEND = ROW_OTHERS + SIZES,
			ROW_FINE_SKY = ROW_BLEND + SIZES, ROW_FINE_SUN, ROW_DAY, ROW_GRID, ROWS
		};
		static const LPCSTR ROW_NAME[ROWS] = {
		    "tree-free, no shade", "today's split scene", "1 m cell", "0.5 m cell", "0.25 m cell",
		    "1 m cell, the record left out", "0.5 m cell, the record left out", "0.25 m cell, the record left out",
		    "1 m cells blended", "0.5 m cells blended", "0.25 m cells blended", "sky 0.25 m, sun 1 m (cells)",
		    "sky 1 m, sun 0.25 m (cells)", "0.25 m cell, one sun factor for the day",
		    "today's scene with its indoor tree shade"};
		static const u32 PLACE_ROWS = 7;
		static const u32 PLACE_ROW[PLACE_ROWS] = {ROW_BARE, ROW_SPLIT, ROW_BLEND, ROW_BLEND + 1, ROW_BLEND + 2,
		                                         ROW_OTHERS + 2, ROW_GRID};
		// Today's trees file's indoor grid, when today's scene lit its indoor records without the trees.
		sgi::ShadeIndex grid_index(split.shade_indoor);
		const bool has_grid = split.Scene().params.Find(sgi::PARAM_INDOOR_BARE) && grid_index.Valid();
		struct Place
		{
			u32 over8[PLACE_ROWS], over16[PLACE_ROWS];
			float worst[PLACE_ROWS];
		};
		xr_vector<Stat> stats(ROWS * (BINS + 1));
		xr_vector<Place> places(cells[0].size());
		for (Place& p : places)
			memset(&p, 0, sizeof(p));
		u32 raw_n = 0, raw_over[3] = {}, raw_same = 0;
		for (u32 i = 0; i < records.size(); ++i)
		{
			const Record& r = records[i];
			if (r.sky[BARE] > 1e-4f)
			{
				const float q = r.sky[REF] / r.sky[BARE];
				raw_n++;
				raw_over[0] += q > 1.02f ? 1 : 0;
				raw_over[1] += q > 1.1f ? 1 : 0;
				raw_over[2] += q > 1.5f ? 1 : 0;
				raw_same += _abs(q - 1.f) < .001f ? 1 : 0;
			}
			u32 bin = 0;
			while (bin < BINS - 1 && r.sky[REF] >= EDGES[bin])
				bin++;
			for (u32 row = 0; row < ROWS; ++row)
			{
				Factors f, g;
				float sky = r.sky[BARE];
				const float* sun = r.sun[BARE];
				if (row == ROW_BARE || row == ROW_SPLIT || row == ROW_GRID)
				{
					f.sky = 1.f;
					for (u32 k = 0; k < K; ++k)
						f.sun[k] = 1.f;
					if (row != ROW_BARE)
					{
						sky = r.sky[SPLIT];
						sun = r.sun[SPLIT];
					}
					if (row == ROW_GRID && has_grid && r.axis < 6)
					{
						Fvector n = {0.f, 0.f, 0.f};
						(&n.x)[r.axis / 2] = r.axis & 1 ? -1.f : 1.f;
						if (grid_index.Change(r.p, n, g.sky, g.sun))
							f = g;
					}
				}
				else if (row < ROW_OTHERS)
					own(row - ROW_OWN, i, f);
				else if (row < ROW_BLEND)
					others(row - ROW_OTHERS, i, f);
				else if (row < ROW_FINE_SKY)
					blend(row - ROW_BLEND, i, f);
				else if (row == ROW_FINE_SKY || row == ROW_FINE_SUN)
				{
					own(row == ROW_FINE_SKY ? 2 : 0, i, f);
					own(row == ROW_FINE_SKY ? 0 : 2, i, g);
					std::copy(g.sun, g.sun + K, f.sun);
				}
				else
				{
					own(2, i, f);
					const Cell& c = cells[2][record_cell[2][i]];
					float with = 0.f, without = 0.f;
					for (u32 k = 0; k < K; ++k)
					{
						with += c.sun[REF][k];
						without += c.sun[BARE][k];
					}
					for (u32 k = 0; k < K; ++k)
						f.sun[k] = ratio(with, without);
				}
				const float night = bytes(sky * f.sky) - bytes(r.sky[REF]);
				float worst = _abs(night);
				for (u32 k = 0; k < K; ++k)
					if (sun[k] > 0.f || r.sun[REF][k] > 0.f)
						worst = _max(worst, _abs(bytes(sky * f.sky + DAY_WEIGHT * sun[k] * f.sun[k]) -
						                         bytes(r.sky[REF] + DAY_WEIGHT * r.sun[REF][k])));
				const u32 columns[2] = {bin, BINS};
				for (u32 column : columns)
				{
					Stat& st = stats[row * (BINS + 1) + column];
					st.n++;
					st.night += night;
					const float value[2] = {_abs(night), worst};
					for (u32 m = 0; m < 2; ++m)
					{
						st.hist[m][_min(u32(value[m] / HIST_STEP), HIST)]++;
						st.over[m][0] += value[m] > 4.f ? 1 : 0;
						st.over[m][1] += value[m] > 8.f ? 1 : 0;
						st.over[m][2] += value[m] > 16.f ? 1 : 0;
					}
				}
				for (u32 pr = 0; pr < PLACE_ROWS; ++pr)
					if (PLACE_ROW[pr] == row)
					{
						Place& pl = places[record_cell[0][i]];
						pl.over8[pr] += worst > 8.f ? 1 : 0;
						pl.over16[pr] += worst > 16.f ? 1 : 0;
						pl.worst[pr] = _max(pl.worst[pr], worst);
					}
			}
		}
		Msg("*   reference sky visibility over the tree-free one, %u records over 0.0001: within 0.001 of 1: %.1f%%; over "
		    "1.02 / 1.1 / 1.5 (the bakes' noise; the trees add none): %.2f / %.2f / %.2f%%",
		    raw_n, 100.f * float(raw_same) / float(_max(raw_n, 1u)), 100.f * float(raw_over[0]) / float(_max(raw_n, 1u)),
		    100.f * float(raw_over[1]) / float(_max(raw_n, 1u)), 100.f * float(raw_over[2]) / float(_max(raw_n, 1u)));
		Msg("*   hemi bytes off the reference; per column (all, then reference sky visibility < .01, .01-.03, .03-.1, .1-.3, "
		    "from .3): mean signed at night; |night| p95 / p99, over 8 / 16 bytes in %%; the largest of night and the lit "
		    "hours p95 / p99, over 4 / 8 / 16 bytes in %%");
		{
			string1024 line;
			xr_strcpy(line, sizeof(line), "*     records:");
			for (u32 c = 0; c <= BINS; ++c)
			{
				string64 one;
				xr_sprintf(one, sizeof(one), " %u |", stats[(c ? c - 1 : BINS)].n);
				xr_strcat(line, sizeof(line), one);
			}
			Msg("%s", line);
		}
		for (u32 row = 0; row < ROWS; ++row)
		{
			string2048 line;
			xr_sprintf(line, sizeof(line), "*     %-40s", ROW_NAME[row]);
			for (u32 c = 0; c <= BINS; ++c)
			{
				const Stat& st = stats[row * (BINS + 1) + (c ? c - 1 : BINS)];
				const float n = float(_max(st.n, 1u));
				string256 one;
				xr_sprintf(one, sizeof(one), " %+.2f; %.1f / %.1f, %.2f / %.2f; %.1f / %.1f, %.2f / %.2f / %.2f |",
				           float(st.night / double(n)), percentile(st.hist[0], st.n, .95f), percentile(st.hist[0], st.n, .99f),
				           100.f * float(st.over[0][1]) / n, 100.f * float(st.over[0][2]) / n,
				           percentile(st.hist[1], st.n, .95f), percentile(st.hist[1], st.n, .99f),
				           100.f * float(st.over[1][0]) / n, 100.f * float(st.over[1][1]) / n,
				           100.f * float(st.over[1][2]) / n);
				xr_strcat(line, sizeof(line), one);
			}
			Msg("%s", line);
		}

		// Entries a grid of each size would hold: cells with records; those whose factors move their mean light's hemi
		// by over half a byte at night or a lit hour; those of them an hour of which is over a quarter byte off the
		// day's one factor.
		for (u32 s = 0; s < SIZES; ++s)
		{
			u32 shaded = 0, hourly = 0;
			for (const Cell& c : cells[s])
			{
				Factors f;
				cell_factors(c, nullptr, f);
				const float inv = 1.f / float(c.n), sky = c.sky[BARE] * inv;
				float with = 0.f, without = 0.f;
				for (u32 k = 0; k < K; ++k)
				{
					with += c.sun[REF][k];
					without += c.sun[BARE][k];
				}
				const float day = ratio(with, without);
				bool moved = _abs(bytes(sky * f.sky) - bytes(sky)) > .5f, by_hour = false;
				for (u32 k = 0; k < K; ++k)
				{
					const float sun = DAY_WEIGHT * c.sun[BARE][k] * inv;
					if (!(sun > 0.f))
						continue;
					moved = moved || _abs(bytes(sky * f.sky + sun * f.sun[k]) - bytes(sky + sun)) > .5f;
					by_hour = by_hour || _abs(bytes(sky * f.sky + sun * f.sun[k]) - bytes(sky * f.sky + sun * day)) > .25f;
				}
				shaded += moved ? 1 : 0;
				hourly += moved && by_hour ? 1 : 0;
			}
			Msg("*   %.2f m cells by normal axis: %u with indoor records, %u of them shaded by over half a byte, %u of those "
			    "with a sun factor by the hour",
			    SIZE[s], u32(cells[s].size()), shaded, hourly);
		}

		for (u32 pr = 0; pr < PLACE_ROWS; ++pr)
		{
			xr_vector<u32> order;
			u32 cells8 = 0, cells16 = 0;
			for (u32 c = 0; c < places.size(); ++c)
			{
				cells8 += places[c].over8[pr] ? 1 : 0;
				cells16 += places[c].over16[pr] ? 1 : 0;
				if (places[c].over8[pr] >= 2)
					order.push_back(c);
			}
			std::sort(order.begin(), order.end(), [&](u32 a, u32 b)
			{
				if (places[a].over8[pr] != places[b].over8[pr])
					return places[a].over8[pr] > places[b].over8[pr];
				return places[a].worst[pr] > places[b].worst[pr];
			});
			Msg("*   places, %s: %u 1 m cells hold a record over 8 bytes, %u one over 16; those with 2 or more over 8, "
			    "at most %u listed:",
			    ROW_NAME[PLACE_ROW[pr]], cells8, cells16, LISTED);
			for (u32 i = 0; i < _min(u32(order.size()), LISTED); ++i)
			{
				const Cell& c = cells[0][order[i]];
				const Place& pl = places[order[i]];
				Factors f;
				cell_factors(c, nullptr, f);
				Msg("*     place %u: %u of %u records over 8 bytes, %u over 16, worst %.1f: cell at %.1f %.1f %.1f, axis %u: "
				    "sky visibility %.4f tree-free, %.4f reference",
				    pr, pl.over8[pr], c.n, pl.over16[pr], pl.worst[pr], float(c.at.x) + .5f, float(c.at.y) + .5f,
				    float(c.at.z) + .5f, c.axis, c.sky[BARE] / float(c.n), c.sky[REF] / float(c.n));
			}
		}
	}
}
