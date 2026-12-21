#include "stdafx.h"
#include "sgi_bake_format.h"
#include "sgi_format_internal.h"

#include <algorithm>

namespace sgi
{
	using namespace file;

	namespace
	{
		float shape_value(const Encoding& e, u32 b)
		{
			return b ? exp2f((float(b) - 1.f) / 254.f * e.sun_stops - e.sun_stops) : 0.f;
		}

		Shape pack_shape(const Encoding& e, const float curve[SUN_HOURS])
		{
			Shape s = {};
			float most = 0.f;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				most = _max(most, curve[h]);
			if (most <= 0.f)
				return s;
			const float floor_half = exp2f(-e.sun_stops - 1.f);
			for (u32 h = 0; h < SUN_HOURS; ++h)
			{
				const float x = _max(curve[h], 0.f) / most;
				if (x >= floor_half)
					s.b[h] = u8(1 + clampr(iFloor((log2f(x) / e.sun_stops + 1.f) * 254.f + .5f), 0, 254));
			}
			return s;
		}

		// The least-squares scale of hours on a shape.
		float fit_scale(const Encoding& e, const Shape& s, const float hours[SUN_HOURS])
		{
			float st = 0.f, ss = 0.f;
			for (u32 h = 0; h < SUN_HOURS; ++h)
			{
				const float v = shape_value(e, s.b[h]);
				st += v * hours[h];
				ss += v * v;
			}
			return ss > 0.f ? _max(st / ss, 0.f) : 0.f;
		}

		void unpack_hours(const Encoding& e, const u32 sun[6], u32 info, float hours[SUN_HOURS])
		{
			for (u32 h = 0; h < SUN_HOURS; ++h)
				hours[h] = UnpackSun(e, sun, info, h);
		}

		// One shape for a group of records' hours (their sum, normalised) and each record's scale on it.
		template <typename HoursOf>
		Shape pack_group(const Encoding& e, u32 n, HoursOf&& hours_of, float* scales)
		{
			float sum[SUN_HOURS] = {};
			for (u32 i = 0; i < n; ++i)
			{
				const float* hours = hours_of(i);
				for (u32 h = 0; h < SUN_HOURS; ++h)
					sum[h] += hours[h];
			}
			const Shape s = pack_shape(e, sum);
			for (u32 i = 0; i < n; ++i)
				scales[i] = fit_scale(e, s, hours_of(i));
			return s;
		}

		// A texel map's shapes (by block) and per texel its scale, as Save stores them.
		void pack_texel_map(const Encoding& e, const TexelMap& m, u32 shift, xr_vector<Shape>& shapes,
		                    xr_vector<float>& scales)
		{
			xr_vector<u32> blocks, rank;
			texel_blocks(m, shift, blocks, rank);
			xr_vector<u32> order(m.texels.size());
			for (u32 i = 0; i < order.size(); ++i)
				order[i] = i;
			std::stable_sort(order.begin(), order.end(), [&](u32 a, u32 b) { return rank[a] < rank[b]; });
			shapes.resize(blocks.size());
			scales.assign(m.texels.size(), 0.f);
			xr_vector<float> hours, group_scales;
			for (size_t first = 0; first < order.size();)
			{
				size_t end = first;
				while (end < order.size() && rank[order[end]] == rank[order[first]])
					end++;
				const u32 n = u32(end - first);
				hours.resize(size_t(n) * SUN_HOURS);
				group_scales.resize(n);
				for (u32 i = 0; i < n; ++i)
				{
					const TexelLight& t = m.texels[order[first + i]];
					unpack_hours(e, t.sun, t.info, &hours[size_t(i) * SUN_HOURS]);
				}
				shapes[rank[order[first]]] = pack_group(e, n, [&](u32 i) { return &hours[size_t(i) * SUN_HOURS]; },
				                                       group_scales.data());
				for (u32 i = 0; i < n; ++i)
					scales[order[first + i]] = group_scales[i];
				first = end;
			}
		}

		// Shapes of a vertex light list (by run of VERTEX_RUN vertices) and per vertex its scale, as Save stores them.
		void pack_lights(const Encoding& e, const xr_vector<VertexLight>& lights, xr_vector<Shape>& shapes,
		                 xr_vector<float>& scales)
		{
			const u32 n = u32(lights.size());
			shapes.resize((n + VERTEX_RUN - 1) / VERTEX_RUN);
			scales.assign(n, 0.f);
			float hours[VERTEX_RUN][SUN_HOURS];
			for (u32 g = 0; g < shapes.size(); ++g)
			{
				const u32 first = g * VERTEX_RUN, count = _min(VERTEX_RUN, n - first);
				for (u32 i = 0; i < count; ++i)
					unpack_hours(e, lights[first + i].sun, lights[first + i].info, hours[i]);
				shapes[g] = pack_group(e, count, [&](u32 i) { return hours[i]; }, &scales[first]);
			}
		}

		u32 colour_byte(float c, float range)
		{
			const float l = log2f(_max(c, 1e-6f)) / range;
			return u32(clampr(iFloor(128.f + l * 127.f + .5f), 1, 255));
		}

		void pack_sample(const Sample& s, u8* out)
		{
			const u32 head[4] = {s.normal, s.plane, s.info, s.colour};
			memcpy(out, head, 16);
			const u16 base = u16(s.light[0]);
			memcpy(out + 16, &base, 2);
			const float l0 = HalfToFloat(base);
			const u16 l1[3] = {u16(s.light[0] >> 16), u16(s.light[1]), u16(s.light[1] >> 16)};
			for (u32 i = 0; i < 3; ++i)
			{
				const float r = l0 > 0.f ? clampr(HalfToFloat(l1[i]) / l0, -SAMPLE_L1_RANGE, SAMPLE_L1_RANGE) : 0.f;
				out[18 + i] = u8(s8(iFloor(r / SAMPLE_L1_RANGE * 127.f + .5f)));
			}
			for (u32 g = 0; g < 6; ++g)
			{
				u32 word = 0;
				for (u32 k = 0; k < 4; ++k)
					word |= sun_bits((s.sun[g] >> (k * 8)) & 0xFF) << (k * 6);
				out[21 + g * 3] = u8(word);
				out[22 + g * 3] = u8(word >> 8);
				out[23 + g * 3] = u8(word >> 16);
			}
			memcpy(out + 39, &s.region, 4);
		}

		void write_cells(IWriter& w, const GeomCells& cells)
		{
			w.w_float(cells.cell);
			w.w_u32(u32(cells.list.size()));
			for (const GeomCell& g : cells.list)
			{
				w.w(&g.coord, sizeof(Ivector3));
				w.w_u64(g.hash);
			}
		}

		u8 shade_sun_form(const u8* hours)
		{
			for (u32 k = 1; k < SUN_HOURS; ++k)
				if (hours[k] != hours[0])
					return SHADE_SUN_HOURS;
			return hours[0] == PackShadeSun(1.f) ? SHADE_SUN_NONE : SHADE_SUN_ONE;
		}

		void write_shade_level(IWriter& w, const xr_vector<ColourBlock>& blocks, const xr_vector<u16>& sky,
		                       const xr_vector<u8>& sun)
		{
			w.w_u32(u32(blocks.size()));
			for (const ColourBlock& b : blocks)
			{
				w.w_s32(b.coord.x);
				w.w_s32(b.coord.y);
				w.w_s32(b.coord.z);
				w.w(b.mask, sizeof(b.mask));
			}
			const u32 entries = u32(sky.size());
			w.w_u32(entries);
			if (!entries)
				return;
			w.w(sky.data(), u32(sky.size() * sizeof(u16)));
			xr_vector<u8> stored(entries);
			for (u32 i = 0; i < entries; ++i)
				stored[i] = shade_sun_form(&sun[size_t(i) * SUN_HOURS]);
			w.w(stored.data(), entries);
			for (u32 i = 0; i < entries; ++i)
			{
				const u8* hours = &sun[size_t(i) * SUN_HOURS];
				if (stored[i] == SHADE_SUN_HOURS)
					w.w(hours, SUN_HOURS);
				else if (stored[i] == SHADE_SUN_ONE)
					w.w_u8(hours[0]);
			}
		}

		// Lights as read_lights reads them, day curves shared per VERTEX_RUN.
		void write_light_list(IWriter& w, const Encoding& e, const xr_vector<VertexLight>& lights,
		                      xr_vector<Shape>& shapes, xr_vector<float>& scales, xr_vector<u32>& words)
		{
			const u32 n = u32(lights.size());
			if (!n)
				return;
			pack_lights(e, lights, shapes, scales);
			words.resize(size_t(n) * VERTEX_FILE_WORDS);
			for (u32 i = 0; i < n; ++i)
			{
				const VertexLight& l = lights[i];
				u32* out = &words[size_t(i) * VERTEX_FILE_WORDS];
				out[0] = u32(FloatToHalf(l.sky)) | (u32(FloatToHalf(scales[i])) << 16);
				out[1] = l.info & 0x00FFFFFFu;
				out[2] = l.colour;
			}
			w.w(words.data(), u32(words.size() * sizeof(u32)));
			w.w(shapes.data(), u32(shapes.size() * sizeof(Shape)));
		}

		template <class Open>
		void save_trees(const Data& d, IWriter& w, Open& open)
		{
			const ShadeGrid* shades[2] = {&d.shade, &d.shade_indoor};
			for (u32 i = 0; i < 2; ++i)
			{
				const ShadeGrid& g = *shades[i];
				if (!(g.cell > 0.f))
					continue;
				open(i ? CHUNK_SHADE_INDOOR : CHUNK_SHADE);
				w.w_float(g.cell);
				write_shade_level(w, g.blocks, g.sky, g.sun);
				write_shade_level(w, g.fine_blocks, g.fine_sky, g.fine_sun);
				w.close_chunk();
			}

			if (d.canopy.cell > 0.f)
			{
				open(CHUNK_CANOPY);
				w.w_float(d.canopy.cell);
				w.w_u32(u32(d.canopy.blocks.size()));
				for (const CanopyBlock& b : d.canopy.blocks)
				{
					w.w_s32(b.coord.x);
					w.w_s32(b.coord.y);
					w.w_s32(b.coord.z);
					w.w_u64(b.mask);
				}
				w.w_u32(u32(d.canopy.entries.size()));
				if (!d.canopy.entries.empty())
					w.w(d.canopy.entries.data(), u32(d.canopy.entries.size() * sizeof(u32)));
				w.close_chunk();
			}

			open(CHUNK_TREES);
			w.w_u32(u32(d.trees.size()));
			for (const TreeLight& t : d.trees)
			{
				w.w_u64(t.key);
				w.w_u64(t.shape);
				w.w(&t.origin, sizeof(Fvector));
				w.w(&t.box, sizeof(Fbox));
				w.w_u8(u8(t.bins.size()));
				w.w(t.bins.data(), u32(t.bins.size() * sizeof(TreeBin)));
			}
			w.close_chunk();

			if (!d.tree_models.empty())
			{
				open(CHUNK_TREE_MODELS);
				w.w_u32(u32(d.tree_models.size()));
				for (const TreeModel& m : d.tree_models)
				{
					w.w_u64(m.key);
					w.w_u64(m.shape);
					w.w_u32(u32(m.sky.size()));
					w.w(m.sky.data(), u32(m.sky.size() * sizeof(u16)));
					w.w(m.positions.data(), u32(m.positions.size() * sizeof(Fvector)));
					w.w(m.normals.data(), u32(m.normals.size() * sizeof(u16)));
					w.w_u32(u32(m.vanilla.size()));
					if (!m.vanilla.empty())
						w.w(m.vanilla.data(), u32(m.vanilla.size() * sizeof(u32)));
				}
				w.w_u32(u32(d.tree_model_placements.size()));
				if (!d.tree_model_placements.empty())
					w.w(d.tree_model_placements.data(), u32(d.tree_model_placements.size() * sizeof(u64)));
				w.close_chunk();
			}
		}

		template <typename T>
		void write_list(IWriter& w, const xr_vector<T>& list)
		{
			w.w_u32(u32(list.size()));
			if (!list.empty())
				w.w(list.data(), u32(list.size() * sizeof(T)));
		}

		template <class Open>
		void save_transfer(const Data& d, IWriter& w, Open& open)
		{
			const Transfer& t = d.transfer;
			open(CHUNK_TRANSFER);
			w.w_float(t.column);
			w.w_u32(t.nodes);
			w.w_u32(t.samples);
			w.w_u32(t.outdoor_panels);
			w.w_u32(t.outdoor_nodes);
			w.w_u32(t.outdoor_count);
			w.w_u32(t.outdoor_entries);
			w.w_u32(u32(t.panels.size()));
			for (const TransferPanel& p : t.panels)
			{
				w.w(p.node, sizeof(p.node));
				w.w(p.column, sizeof(p.column));
				w.w_u32(p.group);
				w.w(&p.point, sizeof(Fvector));
				w.w(&p.normal, sizeof(Fvector));
				w.w_float(p.area);
				w.w_u32(p.albedo);
			}
			write_list(w, t.brick_first);
			write_list(w, t.brick_panels);
			write_list(w, t.sample_panel);
			write_list(w, t.link_first);
			w.w_u32(t.link_count);
			write_list(w, t.links);
			write_list(w, t.entry_first);
			for (const TransferPiece& p : t.pieces)
			{
				w.w_u32(p.packed);
				w.w_float(p.offset);
				w.w_float(p.lo);
				w.w_float(p.hi);
				w.w_float(p.area);
				w.w_u32(p.albedo);
				w.w_u64(p.mask);
				w.w(p.link, sizeof(p.link));
			}
			w.close_chunk();
		}

		template <class Open>
		void save_openings(const Data& d, IWriter& w, Open& open)
		{
			if (!d.openings.empty())
			{
				open(CHUNK_OPENINGS);
				w.w_u64(d.part[FILE_OPENINGS].trees_baked_at);
				w.w_u32(u32(d.openings.size()));
				for (const OpeningLight& o : d.openings)
				{
					w.w_u32(o.portal);
					w.w_u32(o.side);
					w.w(&o.centre, sizeof(Fvector));
					w.w(o.sky, sizeof(o.sky));
					w.w(o.sun, sizeof(o.sun));
					w.w_u32(o.colour);
				}
				w.close_chunk();
			}
		}
	}

	xr_string ParamsText(const BakeParams& params)
	{
		xr_string out;
		string512 one;
		for (const BakeParam& p : params.list)
		{
			switch (p.type)
			{
			case BakeParam::U32: xr_sprintf(one, "%s=%u", p.name.c_str(), p.u); break;
			case BakeParam::FLOAT: xr_sprintf(one, "%s=%g", p.name.c_str(), p.f); break;
			default: xr_sprintf(one, "%s=%s", p.name.c_str(), p.s.size() ? p.s.c_str() : ""); break;
			}
			if (!out.empty())
				out += " ";
			out += one;
		}
		return out;
	}

	u64 CollapsedVertexCount(const Data& d)
	{
		u64 n = 0;
		for (const CollapsedMesh& m : d.collapsed)
			n += m.positions.size();
		return n;
	}

	Fvector DisplayChroma(const Fvector& rgb)
	{
		const Fvector c = Chroma(rgb);
		const float k = 1.f / COLOUR_GAMMA;
		return Chroma(Fvector().set(powf(c.x, k), powf(c.y, k), powf(c.z, k)));
	}

	Fvector LinearChroma(const Fvector& display)
	{
		return Chroma(Fvector().set(powf(_max(display.x, 0.f), COLOUR_GAMMA), powf(_max(display.y, 0.f), COLOUR_GAMMA),
		                            powf(_max(display.z, 0.f), COLOUR_GAMMA)));
	}

	u32 PackAlbedo(const Fvector& linear)
	{
		const float k = 1.f / COLOUR_GAMMA;
		auto byte = [&](float c) { return u32(clampr(iFloor(powf(_max(c, 0.f), k) * 255.f + .5f), 0, 255)); };
		const u32 packed = byte(linear.x) | (byte(linear.y) << 8) | (byte(linear.z) << 16);
		return packed ? packed : 1u;
	}

	u32 PackCanopy(const float t[4])
	{
		u32 packed = 0;
		for (u32 k = 0; k < 4; ++k)
			packed |= u32(u8(s8(clampr(iFloor(t[k] * CANOPY_SCALE + .5f), -127, 127)))) << (k * 8);
		return packed;
	}

	u16 PackShadeSky(float factor) { return u16(clampr(iFloor(factor * 32768.f + .5f), 0, 65535)); }

	u32 PackColour(const Encoding& e, const Fvector& sky, const Fvector& sun)
	{
		const Fvector a = DisplayChroma(sky), b = DisplayChroma(sun);
		const float range = e.colour_range;
		return colour_byte(a.x, range) | (colour_byte(a.z, range) << 8) | (colour_byte(b.x, range) << 16) |
			(colour_byte(b.z, range) << 24);
	}

	void Save(const Data& d, u32 kind, IWriter& w)
	{
		const Provenance& P = d.part[kind == FILE_PATCH ? FILE_SCENE : kind];
		w.open_chunk(CHUNK_HEADER);
		w.w_u32(FORMAT_VERSION);
		w.w_u32(kind);
		w.close_chunk();
		auto open = [&](u32 id)
		{
			const ChunkSpec* spec = chunk_spec(id);
			R_ASSERT(spec && (spec->kinds & (1u << kind)));
			w.open_chunk(id);
			w.w_u16(spec->version);
			w.w_u16(spec->flags);
		};

		open(CHUNK_IDENTITY);
		w.w_u32(P.sun_known ? 1 : 0);
		w.w(P.sun_hp, SUN_HOURS * sizeof(Fvector2));
		w.close_chunk();

		open(CHUNK_ENCODING);
		w.w_float(P.encoding.sun_stops);
		w.w_float(P.encoding.colour_range);
		w.close_chunk();

		open(CHUNK_BAKE_INFO);
		w.w_u64(P.baked_at);
		w.w_stringZ(P.build.c_str() ? P.build.c_str() : "");
		w.w_u64(P.scene_baked_at);
		w.w_u32(u32(P.params.list.size()));
		for (const BakeParam& p : P.params.list)
		{
			w.w_stringZ(p.name.c_str() ? p.name.c_str() : "");
			w.w_u8(p.type);
			if (p.type == BakeParam::U32)
				w.w_u32(p.u);
			else if (p.type == BakeParam::FLOAT)
				w.w_float(p.f);
			else
				w.w_stringZ(p.s.c_str() ? p.s.c_str() : "");
		}
		w.close_chunk();

		if (kind == FILE_TREES)
		{
			save_trees(d, w, open);
			return;
		}
		if (kind == FILE_OPENINGS)
		{
			save_openings(d, w, open);
			return;
		}
		if (kind == FILE_TRANSFER)
		{
			save_transfer(d, w, open);
			return;
		}

		open(CHUNK_LATTICE);
		w.w_float(d.spacing);
		w.close_chunk();

		open(CHUNK_BOXES);
		w.w_u32(u32(d.boxes.size()));
		for (const BrickRange& b : d.boxes)
		{
			w.w(&b.lo, sizeof(Ivector3));
			w.w(&b.hi, sizeof(Ivector3));
		}
		w.close_chunk();

		open(CHUNK_BRICKS);
		w.w_u32(u32(d.bricks.size()));
		xr_vector<u8> sample_bytes;
		for (const Brick& b : d.bricks)
		{
			w.w(&b.coord, sizeof(Ivector3));
			w.w(b.counts, BRICK_POINTS);
			w.w(b.lost, BRICK_POINTS);
			w.w_u32(u32(b.samples.size()));
			sample_bytes.resize(b.samples.size() * SAMPLE_FILE_BYTES);
			for (size_t i = 0; i < b.samples.size(); ++i)
				pack_sample(b.samples[i], &sample_bytes[i * SAMPLE_FILE_BYTES]);
			if (!b.samples.empty())
				w.w(sample_bytes.data(), u32(sample_bytes.size()));
		}
		w.close_chunk();

		const Encoding& encoding = P.encoding;
		xr_vector<Shape> shapes;
		xr_vector<float> scales;
		xr_vector<u32> words;
		auto write_lights = [&](const xr_vector<VertexLight>& lights)
		{
			write_light_list(w, encoding, lights, shapes, scales, words);
		};
		open(CHUNK_VERTICES);
		w.w_u32(u32(d.vertices.size()));
		w.w_u32(VERTEX_RUN);
		for (const VertexRange& v : d.vertices)
		{
			w.w_u64(v.key);
			w.w(&v.bounds, sizeof(Fbox));
			w.w_u32(v.outdoor ? 1 : 0);
			w.w_u32(u32(v.lights.size()));
			write_lights(v.lights);
			R_ASSERT(v.points.size() == v.lights.size());
			for (const VertexPoint& p : v.points)
			{
				w.w(p.point, 8);
				w.w(&p.normal, 2);
			}
		}
		w.close_chunk();

		open(CHUNK_TEXELS);
		w.w_u32(u32(d.texels.size()));
		xr_vector<u8> info_bytes;
		xr_vector<u8> points;
		for (const TexelMap& m : d.texels)
		{
			w.w_stringZ(m.name.c_str());
			w.w_u32(m.width);
			w.w_u32(m.height);
			w.w_u64(m.key);
			w.w(&m.bounds, sizeof(Fbox));
			const u32 n = u32(m.texels.size());
			w.w_u32(n);
			xr_vector<u32> runs; // first texel, count
			for (const TexelLight& t : m.texels)
			{
				if (!runs.empty() && runs[runs.size() - 2] + runs.back() == t.texel)
					runs.back()++;
				else
				{
					runs.push_back(t.texel);
					runs.push_back(1);
				}
			}
			w.w_u32(u32(runs.size() / 2));
			w.w_u32(TEXEL_BLOCK_SHIFT);
			if (!runs.empty())
				w.w(runs.data(), u32(runs.size() * sizeof(u32)));
			pack_texel_map(encoding, m, TEXEL_BLOCK_SHIFT, shapes, scales);
			words.resize(n);
			info_bytes.resize(n);
			for (u32 i = 0; i < n; ++i)
			{
				words[i] = (m.texels[i].info & 0xFFFFu) | (u32(FloatToHalf(scales[i])) << 16);
				info_bytes[i] = u8(m.texels[i].info >> 16);
			}
			points.resize(size_t(n) * TEXEL_POINT_BYTES);
			for (u32 i = 0; i < n; ++i)
			{
				memcpy(&points[size_t(i) * TEXEL_POINT_BYTES], m.texels[i].point, 8);
				memcpy(&points[size_t(i) * TEXEL_POINT_BYTES + 8], &m.texels[i].normal, 2);
			}
			if (n)
			{
				w.w(words.data(), n * u32(sizeof(u32)));
				w.w(info_bytes.data(), n);
				w.w(points.data(), n * TEXEL_POINT_BYTES);
			}
			w.w_u32(u32(shapes.size()));
			if (!shapes.empty())
				w.w(shapes.data(), u32(shapes.size() * sizeof(Shape)));
		}
		w.close_chunk();

		open(CHUNK_COLLAPSED_MESH);
		w.w_u32(u32(d.collapsed.size()));
		w.w_u32(VERTEX_RUN);
		for (const CollapsedMesh& m : d.collapsed)
		{
			w.w_u64(m.key);
			w.w_u32(u32(m.positions.size()));
			w.w_u32(u32(m.indices.size() / 3));
			if (!m.positions.empty())
				w.w(m.positions.data(), u32(m.positions.size() * sizeof(Fvector)));
			if (!m.indices.empty())
				w.w(m.indices.data(), u32(m.indices.size() * sizeof(u16)));
			if (!m.normals.empty())
				w.w(m.normals.data(), u32(m.normals.size() * sizeof(u16)));
			write_lights(m.lights);
		}
		w.close_chunk();

		if (d.colour.cell > 0.f)
		{
			open(CHUNK_COLOUR_GRID);
			w.w_float(d.colour.cell);
			w.w_u32(u32(d.colour.blocks.size()));
			for (const ColourBlock& b : d.colour.blocks)
			{
				w.w_s32(b.coord.x);
				w.w_s32(b.coord.y);
				w.w_s32(b.coord.z);
				w.w(b.mask, sizeof(b.mask));
			}
			w.w_u32(u32(d.colour.entries.size()));
			if (!d.colour.entries.empty())
				w.w(d.colour.entries.data(), u32(d.colour.entries.size() * sizeof(ColourEntry)));
			w.close_chunk();
			if (!d.colour.albedo.empty() && d.colour.albedo.size() == d.colour.entries.size())
			{
				open(CHUNK_COLOUR_ALBEDO);
				w.w_u32(u32(d.colour.albedo.size()));
				w.w(d.colour.albedo.data(), u32(d.colour.albedo.size() * sizeof(u32)));
				w.close_chunk();
			}
		}

		if (d.geometry.cell > 0.f)
		{
			open(CHUNK_GEOM_CELLS);
			write_cells(w, d.geometry);
			w.close_chunk();
		}
	}

	namespace
	{
		// Quantiles of hemi byte steps from a histogram of 0.01 wide bins up to 256.
		struct StepHistogram
		{
			xr_vector<u64> bins = xr_vector<u64>(25601, 0);
			u64 count = 0;

			void Add(float steps)
			{
				bins[size_t(clampr(iFloor(steps * 100.f), 0, 25600))]++;
				count++;
			}

			void Quantiles(float out[3]) const
			{
				const float q[3] = {.5f, .9f, .99f};
				u64 seen = 0;
				size_t bin = 0;
				for (u32 k = 0; k < 3; ++k)
				{
					const u64 want = u64(double(count) * q[k]);
					while (bin < bins.size() && seen + bins[bin] <= want)
						seen += bins[bin++];
					out[k] = float(bin) / 100.f;
				}
			}
		};
	}

	PackError SunPackError(const Data& d, float hemi_scale, float anchor, float gamma, float weight)
	{
		const Encoding& e = d.Scene().encoding;
		StepHistogram texel_steps, vertex_steps;
		auto add = [&](StepHistogram& out, float sky, float stored_sky, const u32 sun[6], u32 info, const Shape& s,
		               float scale)
		{
			u32 packed[6];
			u32 packed_info = info;
			unpack_shape(e, s, HalfToFloat(FloatToHalf(scale)), packed, packed_info);
			for (u32 h = 7; h <= 19; ++h)
			{
				const float a = Encode(sky + weight * UnpackSun(e, sun, info, h), anchor, gamma);
				const float b = Encode(stored_sky + weight * UnpackSun(e, packed, packed_info, h), anchor, gamma);
				out.Add(255.f * hemi_scale * _abs(a - b));
			}
		};
		xr_vector<Shape> shapes;
		xr_vector<float> scales;
		xr_vector<u32> blocks, rank;
		for (const TexelMap& m : d.texels)
		{
			pack_texel_map(e, m, TEXEL_BLOCK_SHIFT, shapes, scales);
			texel_blocks(m, TEXEL_BLOCK_SHIFT, blocks, rank);
			for (size_t i = 0; i < m.texels.size(); ++i)
			{
				const TexelLight& t = m.texels[i];
				const float sky = HalfToFloat(u16(t.info));
				add(texel_steps, sky, sky, t.sun, t.info, shapes[rank[i]], scales[i]);
			}
		}
		auto add_lights = [&](const xr_vector<VertexLight>& lights)
		{
			pack_lights(e, lights, shapes, scales);
			for (size_t i = 0; i < lights.size(); ++i)
			{
				const VertexLight& l = lights[i];
				add(vertex_steps, l.sky, HalfToFloat(FloatToHalf(l.sky)), l.sun, l.info, shapes[i / VERTEX_RUN], scales[i]);
			}
		};
		for (const VertexRange& v : d.vertices)
			add_lights(v.lights);
		for (const CollapsedMesh& m : d.collapsed)
			add_lights(m.lights);
		PackError r;
		r.texels = d.TexelCount();
		r.vertices = d.VertexCount() + CollapsedVertexCount(d);
		texel_steps.Quantiles(r.texel_steps);
		vertex_steps.Quantiles(r.vertex_steps);
		return r;
	}

	void RoundSample(Sample& s)
	{
		u8 bytes[SAMPLE_FILE_BYTES];
		pack_sample(s, bytes);
		unpack_sample(bytes, s);
	}
}
