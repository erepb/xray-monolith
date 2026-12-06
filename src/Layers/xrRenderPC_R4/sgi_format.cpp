#include "stdafx.h"
#include "sgi_format.h"

namespace sgi
{
	namespace
	{
		// CHUNK_HEADER holds FORMAT_VERSION; every other chunk starts with u16 version, u16 flags.
		enum : u32
		{
			CHUNK_HEADER = 1,
			CHUNK_BOXES = 2,
			CHUNK_BRICKS = 3,
			CHUNK_FIT_RETIRED = 4, // fit points of earlier bakes, skipped
			CHUNK_VERTICES = 5,
			CHUNK_TEXELS = 6,
			CHUNK_IDENTITY = 7,
			CHUNK_ENCODING = 8,
			CHUNK_BAKE_INFO = 9,
			CHUNK_LATTICE_TRIS_RETIRED = 10, // collapsed chart triangles of earlier bakes, skipped
			CHUNK_COLLAPSED_MESH = 11,
			CHUNK_COLOUR_GRID = 12,
			CHUNK_GEOM_CELLS = 13,
			CHUNK_COLOUR_ALBEDO = 14,
			CHUNK_CANOPY = 15,
			CHUNK_OPENINGS = 16,
			CHUNK_TREES = 17,
			CHUNK_TREE_MODELS = 18,
		};
		// A reader that does not know a chunk with this flag refuses the file.
		const u16 CHUNK_REQUIRED = 1;

		// The chunks this build reads, each at one version. Another version of a whole_file chunk refuses the file; of
		// the others it leaves that part out.
		struct ChunkSpec
		{
			u32 id;
			u16 version;
			u16 flags;
			bool whole_file;
			LPCSTR name;
		};
		const ChunkSpec CHUNKS[] = {
			{CHUNK_IDENTITY, 2, CHUNK_REQUIRED, true, "identity"},
			{CHUNK_ENCODING, 1, CHUNK_REQUIRED, true, "encoding"},
			{CHUNK_BAKE_INFO, 1, 0, false, "bake info"},
			{CHUNK_BOXES, 1, CHUNK_REQUIRED, true, "box list"},
			{CHUNK_BRICKS, 1, CHUNK_REQUIRED, false, "brick list"},
			{CHUNK_VERTICES, 3, CHUNK_REQUIRED, false, "vertex list"},
			{CHUNK_TEXELS, 4, CHUNK_REQUIRED, false, "texel list"},
			{CHUNK_COLLAPSED_MESH, 3, 0, false, "collapsed chart mesh list"},
			{CHUNK_COLOUR_GRID, 2, 0, false, "colour grid"},
			{CHUNK_GEOM_CELLS, 1, 0, false, "geometry cells"},
			{CHUNK_COLOUR_ALBEDO, 1, 0, false, "colour grid albedo"},
			{CHUNK_CANOPY, 1, 0, false, "canopy grid"},
			{CHUNK_OPENINGS, 1, 0, false, "opening light"},
			{CHUNK_TREES, 1, 0, false, "tree light"},
			{CHUNK_TREE_MODELS, 1, 0, false, "tree model bytes"},
		};

		const ChunkSpec* chunk_spec(u32 id)
		{
			for (const ChunkSpec& c : CHUNKS)
				if (c.id == id)
					return &c;
			return nullptr;
		}

		// A day curve as level.sgi stores it for texels and vertices: PackSun's bytes with the curve's largest hour at
		// byte 255 (exponent 0).
		struct Shape
		{
			u8 b[SUN_HOURS];
		};
		static_assert(sizeof(Shape) == SUN_HOURS, "Shape: the stored bytes");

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

		// sun and the exponent in info bits 24-31 as PackSun writes them for the hours scale * shape.
		void unpack_shape(const Encoding& e, const Shape& s, float scale, u32 sun[6], u32& info)
		{
			for (u32 i = 0; i < 6; ++i)
				sun[i] = 0;
			info &= 0x00FFFFFFu;
			u32 top = 0;
			for (u32 h = 0; h < SUN_HOURS; ++h)
				top = _max(top, u32(s.b[h]));
			if (!(scale > 0.f) || !top)
				return;
			const float l = log2f(scale);
			const int ex = clampr(iCeil(l + (float(top) - 1.f) / 254.f * e.sun_stops - e.sun_stops), -127, 127);
			const float shift = (l - float(ex)) / e.sun_stops * 254.f;
			for (u32 h = 0; h < SUN_HOURS; ++h)
			{
				const u32 b = s.b[h];
				if (!b || (float(b) - 1.f) / 254.f * e.sun_stops - e.sun_stops + l - float(ex) < -e.sun_stops - 1.f)
					continue;
				const u32 out = 1 + u32(clampr(iFloor(float(b) - 1.f + shift + .5f), 0, 254));
				sun[h >> 2] |= out << ((h & 3) * 8);
			}
			info |= u32(ex + 128) << 24;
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

		// A texel map's occupied blocks of side 2^shift in ascending block order, and each texel's rank among them.
		void texel_blocks(const TexelMap& m, u32 shift, xr_vector<u32>& blocks, xr_vector<u32>& rank)
		{
			const u32 bw = (m.width + (1u << shift) - 1) >> shift;
			rank.resize(m.texels.size());
			for (size_t i = 0; i < m.texels.size(); ++i)
			{
				const u32 t = m.texels[i].texel;
				rank[i] = ((t / m.width) >> shift) * bw + ((t % m.width) >> shift);
			}
			blocks = rank;
			std::sort(blocks.begin(), blocks.end());
			blocks.erase(std::unique(blocks.begin(), blocks.end()), blocks.end());
			for (u32& r : rank)
				r = u32(std::lower_bound(blocks.begin(), blocks.end(), r) - blocks.begin());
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
	}

	int DdsAlphaFormat(const u8* d, size_t size, size_t& offset)
	{
		u32 pf_flags, fourcc, rgb_bits, amask;
		memcpy(&pf_flags, d + 80, 4);
		memcpy(&fourcc, d + 84, 4);
		memcpy(&rgb_bits, d + 88, 4);
		memcpy(&amask, d + 104, 4);
		const u32 DDPF_FOURCC = 0x4;
		offset = 128;
		if (!(pf_flags & DDPF_FOURCC))
			return rgb_bits == 32 && amask ? 4 : 0;
		if (fourcc == MAKEFOURCC('D', 'X', 'T', '1'))
			return 1;
		if (fourcc == MAKEFOURCC('D', 'X', 'T', '2') || fourcc == MAKEFOURCC('D', 'X', 'T', '3'))
			return 2;
		if (fourcc == MAKEFOURCC('D', 'X', 'T', '4') || fourcc == MAKEFOURCC('D', 'X', 'T', '5'))
			return 3;
		if (fourcc != MAKEFOURCC('D', 'X', '1', '0') || size < 148)
			return 0;
		u32 dxgi;
		memcpy(&dxgi, d + 128, 4);
		offset = 148;
		if (dxgi == 71 || dxgi == 72)
			return 1;
		if (dxgi == 74 || dxgi == 75)
			return 2;
		if (dxgi == 77 || dxgi == 78)
			return 3;
		return 0;
	}

	void DecodeAlphaBlock(int format, const u8* b, u32 alpha[16])
	{
		if (format == 1)
		{
			u16 c0, c1;
			u32 index;
			memcpy(&c0, b, 2);
			memcpy(&c1, b + 2, 2);
			memcpy(&index, b + 4, 4);
			for (u32 t = 0; t < 16; ++t)
				alpha[t] = c0 <= c1 && ((index >> (2 * t)) & 3) == 3 ? 0 : 255;
			return;
		}
		if (format == 2)
		{
			for (u32 t = 0; t < 16; ++t)
				alpha[t] = ((b[t / 2] >> (4 * (t & 1))) & 15) * 17;
			return;
		}
		const u32 a0 = b[0], a1 = b[1];
		u32 pal[8];
		pal[0] = a0;
		pal[1] = a1;
		if (a0 > a1)
			for (u32 k = 1; k <= 6; ++k)
				pal[1 + k] = ((7 - k) * a0 + k * a1) / 7;
		else
		{
			for (u32 k = 1; k <= 4; ++k)
				pal[1 + k] = ((5 - k) * a0 + k * a1) / 5;
			pal[6] = 0;
			pal[7] = 255;
		}
		u64 index = 0;
		for (u32 k = 0; k < 6; ++k)
			index |= u64(b[2 + k]) << (8 * k);
		for (u32 t = 0; t < 16; ++t)
			alpha[t] = pal[(index >> (3 * t)) & 7];
	}

	void DecodeColourBlock(int format, const u8* b, float rgb[16][3])
	{
		const u8* c = format == 1 ? b : b + 8;
		u16 c0, c1;
		u32 index;
		memcpy(&c0, c, 2);
		memcpy(&c1, c + 2, 2);
		memcpy(&index, c + 4, 4);
		float pal[4][3];
		for (u32 k = 0; k < 2; ++k)
		{
			const u16 v = k ? c1 : c0;
			pal[k][0] = float((v >> 11) & 31) * 255.f / 31.f;
			pal[k][1] = float((v >> 5) & 63) * 255.f / 63.f;
			pal[k][2] = float(v & 31) * 255.f / 31.f;
		}
		const bool three = format == 1 && c0 <= c1;
		for (u32 k = 0; k < 3; ++k)
		{
			pal[2][k] = three ? (pal[0][k] + pal[1][k]) / 2.f : (2.f * pal[0][k] + pal[1][k]) / 3.f;
			pal[3][k] = three ? 0.f : (pal[0][k] + 2.f * pal[1][k]) / 3.f;
		}
		for (u32 t = 0; t < 16; ++t)
		{
			const float* p = pal[(index >> (2 * t)) & 3];
			rgb[t][0] = p[0];
			rgb[t][1] = p[1];
			rgb[t][2] = p[2];
		}
	}

	void PackPoint(const Fbox& frame, const Fvector& p, u32 out[2])
	{
		u64 packed = 0;
		for (u32 k = 0; k < 3; ++k)
		{
			const float lo = frame.min[k], extent = _max(frame.max[k] - lo, 1e-3f);
			const double q = double(clampr((p[k] - lo) / extent, 0.f, 1.f)) * 2097151.0 + .5;
			packed |= u64(u32(q) & 0x1FFFFF) << (21 * k);
		}
		out[0] = u32(packed);
		out[1] = u32(packed >> 32);
	}

	Fvector UnpackPoint(const Fbox& frame, const u32 q[2])
	{
		const u64 packed = u64(q[0]) | (u64(q[1]) << 32);
		Fvector p;
		for (u32 k = 0; k < 3; ++k)
			p[k] = frame.min[k] + float(double((packed >> (21 * k)) & 0x1FFFFF) / 2097151.0) *
				_max(frame.max[k] - frame.min[k], 1e-3f);
		return p;
	}

	u16 PackNormal8(const Fvector& n)
	{
		const float l1 = _abs(n.x) + _abs(n.y) + _abs(n.z);
		float px = l1 > 0.f ? n.x / l1 : 0.f, py = l1 > 0.f ? n.y / l1 : 0.f;
		if (n.z < 0.f)
		{
			const float ox = px, oy = py;
			px = (1.f - _abs(oy)) * (ox >= 0.f ? 1.f : -1.f);
			py = (1.f - _abs(ox)) * (oy >= 0.f ? 1.f : -1.f);
		}
		const u32 x = u32(iFloor(clampr(px * .5f + .5f, 0.f, 1.f) * 255.f + .5f));
		const u32 y = u32(iFloor(clampr(py * .5f + .5f, 0.f, 1.f) * 255.f + .5f));
		return u16(x | (y << 8));
	}

	Fvector UnpackNormal8(u16 packed)
	{
		float px = float(packed & 0xFF) / 255.f * 2.f - 1.f;
		float py = float(packed >> 8) / 255.f * 2.f - 1.f;
		const float z = 1.f - _abs(px) - _abs(py);
		if (z < 0.f)
		{
			const float ox = px, oy = py;
			px = (1.f - _abs(oy)) * (ox >= 0.f ? 1.f : -1.f);
			py = (1.f - _abs(ox)) * (oy >= 0.f ? 1.f : -1.f);
		}
		Fvector n;
		n.set(px, py, z);
		return n.normalize_safe();
	}

	u32 SampleAxis(u32 normal)
	{
		const int ax = _abs(2 * int(normal & 0xFFFF) - 65535), ay = _abs(2 * int(normal >> 16) - 65535);
		int x = ax, y = ay, z = 65535 - ax - ay;
		if (z < 0)
		{
			x = 65535 - ay;
			y = 65535 - ax;
			z = -z;
		}
		if (x >= y && x >= z)
			return 0;
		return y >= z ? 1 : 2;
	}

	bool InRegion(u32 region, u32 axis, const Fvector& rel, float c, float tolerance)
	{
		u32 axes[2];
		RegionAxes(axis, axes[0], axes[1]);
		for (u32 i = 0; i < 2; ++i)
		{
			const float lo = (float((region >> (i * 8)) & 15) / float(REGION_STEPS) * 2.f - 1.f) * c;
			const float hi = (float((region >> (i * 8 + 4)) & 15) / float(REGION_STEPS) * 2.f - 1.f) * c;
			const float v = rel[axes[i]];
			if (v < lo - tolerance || v > hi + tolerance)
				return false;
		}
		float angle, offset;
		return !RegionLine(region, c, angle, offset) || _cos(angle) * rel[axes[0]] + _sin(angle) * rel[axes[1]] >= offset;
	}

	Fvector UnpackNormal(u32 packed)
	{
		float px = float(packed & 0xFFFF) / 65535.f * 2.f - 1.f;
		float py = float(packed >> 16) / 65535.f * 2.f - 1.f;
		const float z = 1.f - _abs(px) - _abs(py);
		if (z < 0.f)
		{
			const float ox = px, oy = py;
			px = (1.f - _abs(oy)) * (ox >= 0.f ? 1.f : -1.f);
			py = (1.f - _abs(ox)) * (oy >= 0.f ? 1.f : -1.f);
		}
		Fvector n;
		n.set(px, py, z);
		n.normalize();
		return n;
	}

	float HalfToFloat(u16 h)
	{
		const u32 sign = u32(h & 0x8000) << 16;
		const u32 exp = (h >> 10) & 0x1F;
		const u32 mant = h & 0x3FF;
		float f;
		if (exp == 0)
			f = float(mant) * (1.f / 16777216.f);
		else if (exp == 31)
			f = flt_max;
		else
		{
			const u32 bits = ((exp + 112) << 23) | (mant << 13);
			memcpy(&f, &bits, sizeof(f));
		}
		u32 out;
		memcpy(&out, &f, sizeof(out));
		out |= sign;
		memcpy(&f, &out, sizeof(f));
		return f;
	}

	u16 FloatToHalf(float f)
	{
		u32 x;
		memcpy(&x, &f, sizeof(x));
		const u32 sign = (x >> 16) & 0x8000u;
		const int exp = int((x >> 23) & 0xFF) - 127 + 15;
		u32 mant = x & 0x7FFFFFu;
		if (exp <= 0)
		{
			if (exp < -10)
				return u16(sign);
			mant |= 0x800000u;
			const u32 shift = u32(14 - exp);
			u32 h = mant >> shift;
			if ((mant >> (shift - 1)) & 1)
				h++;
			return u16(sign | h);
		}
		if (exp >= 31)
			return u16(sign | 0x7BFFu);
		u32 h = (u32(exp) << 10) | (mant >> 13);
		if (mant & 0x1000u)
			h++;
		return u16(sign | _min(h, 0x7BFFu));
	}

	float Encode(float V, float anchor, float gamma)
	{
		return V >= anchor ? V : anchor * powf(_max(V / anchor, 1e-8f), 1.f / gamma);
	}

	float Shoulder(float hemi, float knee)
	{
		if (hemi <= knee || knee >= 1.f)
			return hemi;
		const float s = 1.f - knee;
		return knee + s * (1.f - expf(-(hemi - knee) / s));
	}

	bool DdsSize(IReader* file, u32& width, u32& height)
	{
		const u8* d = (const u8*)file->pointer();
		if (file->length() < 128 || memcmp(d, "DDS ", 4))
			return false;
		memcpy(&height, d + 12, 4);
		memcpy(&width, d + 16, 4);
		return width && height;
	}

	bool ReadAlphaImage(IReader* file, AlphaImage& out, LPCSTR& error)
	{
		const u8* d = (const u8*)file->pointer();
		const size_t size = size_t(file->length());
		if (size < 128 || memcmp(d, "DDS ", 4))
		{
			error = "not a DDS file";
			return false;
		}
		u32 flags, h, w, mips, amask;
		memcpy(&flags, d + 8, 4);
		memcpy(&h, d + 12, 4);
		memcpy(&w, d + 16, 4);
		memcpy(&mips, d + 28, 4);
		memcpy(&amask, d + 104, 4);
		if (!w || !h || w > 16384 || h > 16384)
		{
			error = "bad size";
			return false;
		}
		const u32 DDSD_MIPMAPCOUNT = 0x20000;
		if (!(flags & DDSD_MIPMAPCOUNT) || !mips)
			mips = 1;
		size_t offset;
		const int format = DdsAlphaFormat(d, size, offset);
		if (format != 2 && format != 3 && format != 4)
		{
			error = "format other than BC2, BC3 or 32-bit with alpha";
			return false;
		}
		out.format = u32(format);
		out.width = w;
		out.height = h;
		out.alpha_byte = 0;
		if (format == 4)
		{
			u32 shift = 0;
			while (!((amask >> shift) & 1))
				shift++;
			if (shift % 8 || (amask >> shift) != 0xFF)
			{
				error = "32-bit alpha other than one whole byte";
				return false;
			}
			out.alpha_byte = shift / 8;
		}
		out.mip_offset.clear();
		out.mip_pitch.clear();
		size_t bytes = 0;
		for (u32 m = 0; m < mips; ++m)
		{
			const u32 mw = _max(1u, w >> m), mh = _max(1u, h >> m);
			const u32 pitch = format == 4 ? mw * 4 : (mw + 3) / 4 * 16;
			const u32 rows = format == 4 ? mh : (mh + 3) / 4;
			out.mip_offset.push_back(bytes);
			out.mip_pitch.push_back(pitch);
			bytes += size_t(pitch) * rows;
		}
		if (offset + bytes > size)
		{
			error = "truncated";
			return false;
		}
		out.data.assign(d + offset, d + offset + bytes);
		return true;
	}

	void AlphaImage::DecodeAlpha(u32 mip, xr_vector<u8>& alpha) const
	{
		const u32 w = MipWidth(mip), h = MipHeight(mip), pitch = mip_pitch[mip];
		const u8* px = data.data() + mip_offset[mip];
		alpha.assign(size_t(w) * h, 0);
		if (format == 4)
		{
			for (u32 y = 0; y < h; ++y)
				for (u32 x = 0; x < w; ++x)
					alpha[size_t(y) * w + x] = px[size_t(y) * pitch + x * 4 + alpha_byte];
			return;
		}
		for (u32 by = 0; by < (h + 3) / 4; ++by)
			for (u32 bx = 0; bx < (w + 3) / 4; ++bx)
			{
				u32 a[16];
				DecodeAlphaBlock(int(format), px + size_t(by) * pitch + bx * 16, a);
				for (u32 t = 0; t < 16; ++t)
				{
					const u32 x = bx * 4 + t % 4, y = by * 4 + t / 4;
					if (x < w && y < h)
						alpha[size_t(y) * w + x] = u8(a[t]);
				}
			}
	}

	void AlphaImage::DecodeRgba(u32 mip, xr_vector<u8>& rgba) const
	{
		const u32 w = MipWidth(mip), h = MipHeight(mip), pitch = mip_pitch[mip];
		const u8* px = data.data() + mip_offset[mip];
		rgba.assign(size_t(w) * h * 4, 0);
		for (u32 by = 0; by < (h + 3) / 4; ++by)
			for (u32 bx = 0; bx < (w + 3) / 4; ++bx)
			{
				const u8* b = px + size_t(by) * pitch + bx * 16;
				float rgb[16][3];
				u32 a[16];
				DecodeColourBlock(int(format), b, rgb);
				DecodeAlphaBlock(int(format), b, a);
				for (u32 t = 0; t < 16; ++t)
				{
					const u32 x = bx * 4 + t % 4, y = by * 4 + t / 4;
					if (x >= w || y >= h)
						continue;
					u8* o = &rgba[(size_t(y) * w + x) * 4];
					for (u32 k = 0; k < 3; ++k)
						o[k] = u8(iFloor(rgb[t][k] + .5f));
					o[3] = u8(a[t]);
				}
			}
	}

	namespace
	{
		u32 colour_byte(float c, float range)
		{
			const float l = log2f(_max(c, 1e-6f)) / range;
			return u32(clampr(iFloor(128.f + l * 127.f + .5f), 1, 255));
		}
		float colour_value(u32 b, float range) { return exp2f((float(b) - 128.f) / 127.f * range); }
	}

	Fvector Chroma(const Fvector& rgb)
	{
		const float l = Luminance(rgb);
		if (l <= 0.f)
			return Fvector().set(1.f, 1.f, 1.f);
		return Fvector().set(rgb.x / l, rgb.y / l, rgb.z / l);
	}

	Fvector DisplayChroma(const Fvector& rgb)
	{
		const Fvector c = Chroma(rgb);
		const float k = 1.f / COLOUR_GAMMA;
		return Chroma(Fvector().set(powf(c.x, k), powf(c.y, k), powf(c.z, k)));
	}

	u32 PackAlbedo(const Fvector& linear)
	{
		const float k = 1.f / COLOUR_GAMMA;
		auto byte = [&](float c) { return u32(clampr(iFloor(powf(_max(c, 0.f), k) * 255.f + .5f), 0, 255)); };
		const u32 packed = byte(linear.x) | (byte(linear.y) << 8) | (byte(linear.z) << 16);
		return packed ? packed : 1u;
	}

	Fvector UnpackAlbedo(u32 packed)
	{
		auto value = [](u32 b) { return powf(float(b & 0xFF) / 255.f, COLOUR_GAMMA); };
		return Fvector().set(value(packed), value(packed >> 8), value(packed >> 16));
	}

	u32 PackCanopy(const float t[4])
	{
		u32 packed = 0;
		for (u32 k = 0; k < 4; ++k)
			packed |= u32(u8(s8(clampr(iFloor(t[k] * CANOPY_SCALE + .5f), -127, 127)))) << (k * 8);
		return packed;
	}

	float CanopyTransmission(u32 packed, const Fvector& d)
	{
		float t[4];
		for (u32 k = 0; k < 4; ++k)
			t[k] = float(s8(u8(packed >> (k * 8)))) / CANOPY_SCALE;
		return clampr(t[0] + t[1] * d.y + t[2] * d.x + t[3] * d.z, 0.f, 1.f);
	}

	Fvector LinearChroma(const Fvector& display)
	{
		return Chroma(Fvector().set(powf(_max(display.x, 0.f), COLOUR_GAMMA), powf(_max(display.y, 0.f), COLOUR_GAMMA),
		                            powf(_max(display.z, 0.f), COLOUR_GAMMA)));
	}

	u32 PackColour(const Encoding& e, const Fvector& sky, const Fvector& sun)
	{
		const Fvector a = DisplayChroma(sky), b = DisplayChroma(sun);
		const float range = e.colour_range;
		return colour_byte(a.x, range) | (colour_byte(a.z, range) << 8) | (colour_byte(b.x, range) << 16) |
			(colour_byte(b.z, range) << 24);
	}

	Fvector UnpackColour(const Encoding& e, u32 colour, bool sun)
	{
		const u32 v = sun ? colour >> 16 : colour;
		const float r = colour_value(v & 0xFF, e.colour_range), b = colour_value((v >> 8) & 0xFF, e.colour_range);
		return Fvector().set(r, _max((1.f - .3f * r - .11f * b) / .59f, 0.f), b);
	}

	void PackSun(const Encoding& enc, const float hours[SUN_HOURS], u32 sun[6], u32& info)
	{
		for (u32 i = 0; i < 6; ++i)
			sun[i] = 0;
		info &= 0x00FFFFFFu;
		float most = 0.f;
		for (u32 h = 0; h < SUN_HOURS; ++h)
			most = _max(most, hours[h]);
		if (most <= 0.f)
			return;
		const int e = clampr(iCeil(log2f(most)), -127, 127);
		const float scale = 1.f / ldexpf(1.f, e);
		const float floor_half = exp2f(-enc.sun_stops - 1.f); // below: byte 0
		for (u32 h = 0; h < SUN_HOURS; ++h)
		{
			const float x = _max(hours[h], 0.f) * scale;
			u32 b = 0;
			if (x >= floor_half)
				b = 1 + u32(clampr(iFloor((log2f(x) / enc.sun_stops + 1.f) * 254.f + .5f), 0, 254));
			sun[h >> 2] |= b << ((h & 3) * 8);
		}
		info |= u32(e + 128) << 24;
	}

	float UnpackSun(const Encoding& enc, const u32 sun[6], u32 info, u32 hour)
	{
		const u32 b = (sun[hour >> 2] >> ((hour & 3) * 8)) & 0xFF;
		if (!b)
			return 0.f;
		return exp2f((float(b - 1) / 254.f - 1.f) * enc.sun_stops) * ldexpf(1.f, int(info >> 24) - 128);
	}

	float SunAngle(const Fvector2& a, const Fvector2& b)
	{
		Fvector da, db;
		da.setHP(deg2rad(a.x), deg2rad(a.y));
		db.setHP(deg2rad(b.x), deg2rad(b.y));
		return rad2deg(acosf(clampr(da.dotproduct(db), -1.f, 1.f)));
	}

	xr_string SunPathDeviation(const Fvector2 a[SUN_HOURS], const Fvector2 b[SUN_HOURS])
	{
		xr_string out;
		for (u32 h = 0; h < SUN_HOURS; ++h)
		{
			const float angle = SunAngle(a[h], b[h]);
			if (angle <= SUN_PATH_TOLERANCE)
				continue;
			string64 item;
			xr_sprintf(item, "%s%02u:00 %.1f", out.empty() ? "" : ", ", h, angle);
			out += item;
		}
		return out;
	}

	void SunHours(float hour, u32& h0, u32& h1, float& w0, float& w1)
	{
		const float x = hour - float(SUN_HOURS) * floorf(hour / float(SUN_HOURS));
		h0 = _min(u32(x), SUN_HOURS - 1);
		h1 = (h0 + 1) % SUN_HOURS;
		w1 = clampr(x - float(h0), 0.f, 1.f);
		w0 = 1.f - w1;
	}

	void Data::Clear()
	{
		spacing = 0.f;
		sun_known = false;
		for (Fvector2& hp : sun_hp)
			hp.set(0.f, 0.f);
		encoding = Encoding();
		rays = 0;
		bounces = 0;
		albedo = 0.f;
		baked_at = 0;
		build = shared_str();
		boxes.clear();
		bricks.clear();
		vertices.clear();
		texels.clear();
		collapsed.clear();
		colour.Clear();
		canopy.Clear();
		geometry.Clear();
		openings.clear();
		trees.clear();
		tree_models.clear();
		tree_model_placements.clear();
	}

	u64 Data::TexelCount() const
	{
		u64 n = 0;
		for (const TexelMap& m : texels)
			n += m.texels.size();
		return n;
	}

	u64 Data::SampleCount() const
	{
		u64 n = 0;
		for (const Brick& b : bricks)
			n += b.samples.size();
		return n;
	}

	u64 Data::CollapsedVertexCount() const
	{
		u64 n = 0;
		for (const CollapsedMesh& m : collapsed)
			n += m.positions.size();
		return n;
	}

	u64 Data::VertexCount() const
	{
		u64 n = 0;
		for (const VertexRange& v : vertices)
			n += v.lights.size();
		return n;
	}

	namespace
	{
		bool chunks_fit(IReader& r)
		{
			r.rewind();
			while (r.elapsed() >= 8)
			{
				r.r_u32();
				const u32 size = r.r_u32();
				if (size > u32(r.elapsed()))
					return false;
				r.advance(int(size));
			}
			return true;
		}

		// Copies a terminated string that fits dest; false when it has no terminator or is too long.
		bool read_string(IReader& c, char* dest, u32 size)
		{
			const void* end = memchr(c.pointer(), 0, c.elapsed());
			if (!end)
				return false;
			const u32 length = u32(static_cast<const char*>(end) - static_cast<const char*>(c.pointer()));
			if (length + 1 > size)
				return false;
			c.r(dest, int(length + 1));
			return true;
		}

		// Chunk bodies after their version and flags; each returns null or what is wrong.
		LPCSTR read_identity(IReader& c, Data& d)
		{
			if (c.elapsed() < int(2 * sizeof(u32) + SUN_HOURS * sizeof(Fvector2)))
				return "identity truncated";
			d.spacing = c.r_float();
			d.sun_known = (c.r_u32() & 1) != 0;
			c.r(d.sun_hp, SUN_HOURS * sizeof(Fvector2));
			if (!(d.spacing > 0.f) || !_valid(d.spacing))
				return "bad lattice spacing";
			return nullptr;
		}

		LPCSTR read_encoding(IReader& c, Data& d)
		{
			if (c.elapsed() < int(2 * sizeof(float)))
				return "encoding truncated";
			d.encoding.sun_stops = c.r_float();
			d.encoding.colour_range = c.r_float();
			if (!(d.encoding.sun_stops > 0.f) || !_valid(d.encoding.sun_stops) || !(d.encoding.colour_range > 0.f) ||
				!_valid(d.encoding.colour_range))
				return "bad encoding";
			return nullptr;
		}

		LPCSTR read_bake_info(IReader& c, Data& d)
		{
			if (c.elapsed() < int(3 * sizeof(u32) + sizeof(u64) + 1))
				return "bake info truncated";
			d.rays = c.r_u32();
			d.bounces = c.r_u32();
			d.albedo = c.r_float();
			d.baked_at = c.r_u64();
			string256 build;
			if (!read_string(c, build, sizeof(build)))
				return "bake info truncated";
			d.build = build;
			return nullptr;
		}

		LPCSTR read_boxes(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no box list";
			const u32 count = c.r_u32();
			if (u64(count) * 2 * sizeof(Ivector3) > u64(c.elapsed()))
				return "box list truncated";
			d.boxes.resize(count);
			for (BrickRange& b : d.boxes)
			{
				c.r(&b.lo, sizeof(Ivector3));
				c.r(&b.hi, sizeof(Ivector3));
			}
			return nullptr;
		}

		LPCSTR read_bricks(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no brick list";
			const u32 count = c.r_u32();
			if (u64(count) * (sizeof(Ivector3) + 2 * BRICK_POINTS + 4) > u64(c.elapsed()))
				return "brick list truncated";
			d.bricks.resize(count);
			for (Brick& b : d.bricks)
			{
				if (c.elapsed() < int(sizeof(Ivector3) + 2 * BRICK_POINTS + 4))
					return "brick list truncated";
				c.r(&b.coord, sizeof(Ivector3));
				c.r(b.counts, BRICK_POINTS);
				c.r(b.lost, BRICK_POINTS);
				const u32 n = c.r_u32();
				u32 sum = 0;
				for (u32 i = 0; i < BRICK_POINTS; ++i)
				{
					if (b.counts[i] > MAX_SAMPLES)
						return "too many samples at a lattice point";
					sum += b.counts[i];
				}
				if (sum != n || u64(n) * sizeof(Sample) > u64(c.elapsed()))
					return "brick sample count mismatch";
				b.samples.resize(n);
				if (n)
					c.r(b.samples.data(), n * sizeof(Sample));
			}
			return nullptr;
		}

		// Vertex record in level.sgi: sky | scale << 16 as halves, info without its exponent, colour; after the records
		// one shape per run of `run` vertices.
		const u32 VERTEX_FILE_WORDS = 3;
		// Per texel after its info bytes: TexelLight::point and TexelLight::normal.
		const u32 TEXEL_POINT_BYTES = 10;

		// n vertex lights as Save writes them; false when the chunk is too short.
		bool read_lights(IReader& c, const Encoding& e, u32 n, u32 run, xr_vector<VertexLight>& lights,
		                 xr_vector<u32>& words, xr_vector<Shape>& shapes)
		{
			const u64 groups = (u64(n) + run - 1) / run;
			if (u64(n) * VERTEX_FILE_WORDS * 4 + groups * sizeof(Shape) > u64(c.elapsed()))
				return false;
			lights.resize(n);
			if (!n)
				return true;
			words.resize(size_t(n) * VERTEX_FILE_WORDS);
			shapes.resize(size_t(groups));
			c.r(words.data(), n * VERTEX_FILE_WORDS * 4);
			c.r(shapes.data(), u32(groups * sizeof(Shape)));
			for (u32 i = 0; i < n; ++i)
			{
				const u32* w = &words[size_t(i) * VERTEX_FILE_WORDS];
				VertexLight& l = lights[i];
				l.sky = HalfToFloat(u16(w[0]));
				l.info = w[1] & 0x00FFFFFFu;
				l.colour = w[2];
				unpack_shape(e, shapes[i / run], HalfToFloat(u16(w[0] >> 16)), l.sun, l.info);
			}
			return true;
		}

		LPCSTR read_vertices(IReader& c, Data& d)
		{
			if (c.elapsed() < 8)
				return "no vertex list";
			const u32 count = c.r_u32();
			const u32 run = c.r_u32();
			if (!run)
				return "bad vertex run";
			const u32 head = sizeof(u64) + sizeof(Fbox) + 2 * sizeof(u32);
			if (u64(count) * head > u64(c.elapsed()))
				return "vertex list truncated";
			d.vertices.resize(count);
			xr_vector<u32> words;
			xr_vector<Shape> shapes;
			for (VertexRange& v : d.vertices)
			{
				if (c.elapsed() < int(head))
					return "vertex list truncated";
				v.key = c.r_u64();
				c.r(&v.bounds, sizeof(Fbox));
				v.outdoor = (c.r_u32() & 1) != 0;
				if (!read_lights(c, d.encoding, c.r_u32(), run, v.lights, words, shapes))
					return "vertex list truncated";
			}
			return nullptr;
		}

		LPCSTR read_collapsed(IReader& c, Data& d)
		{
			if (c.elapsed() < 8)
				return "no collapsed chart mesh list";
			const u32 count = c.r_u32();
			const u32 run = c.r_u32();
			if (!run)
				return "bad collapsed chart mesh run";
			if (u64(count) * 16 > u64(c.elapsed()))
				return "collapsed chart mesh list truncated";
			d.collapsed.resize(count);
			xr_vector<u32> words;
			xr_vector<Shape> shapes;
			for (CollapsedMesh& m : d.collapsed)
			{
				if (c.elapsed() < 16)
					return "collapsed chart mesh list truncated";
				m.key = c.r_u64();
				const u32 n = c.r_u32(), tris = c.r_u32();
				if (n > 65536 ||
					u64(n) * (sizeof(Fvector) + sizeof(u16)) + u64(tris) * 3 * sizeof(u16) > u64(c.elapsed()))
					return "collapsed chart mesh list truncated";
				m.positions.resize(n);
				if (n)
					c.r(m.positions.data(), n * sizeof(Fvector));
				m.indices.resize(size_t(tris) * 3);
				if (tris)
					c.r(m.indices.data(), tris * 3 * sizeof(u16));
				m.normals.resize(n);
				if (n)
					c.r(m.normals.data(), n * sizeof(u16));
				for (u16 k : m.indices)
					if (k >= n)
						return "collapsed chart mesh index out of range";
				if (!read_lights(c, d.encoding, n, run, m.lights, words, shapes))
					return "collapsed chart mesh list truncated";
			}
			return nullptr;
		}

		LPCSTR read_colour(IReader& c, Data& d)
		{
			ColourGrid& g = d.colour;
			if (c.elapsed() < 8)
				return "no colour grid";
			g.cell = c.r_float();
			const u32 count = c.r_u32();
			const u32 block_bytes = 3 * sizeof(s32) + COLOUR_AXES * sizeof(u64);
			if (!(g.cell > 0.f) || u64(count) * block_bytes + 4 > u64(c.elapsed()))
				return "colour grid truncated";
			g.blocks.resize(count);
			u64 entries = 0;
			for (u32 i = 0; i < count; ++i)
			{
				ColourBlock& b = g.blocks[i];
				b.coord.x = c.r_s32();
				b.coord.y = c.r_s32();
				b.coord.z = c.r_s32();
				c.r(b.mask, sizeof(b.mask));
				for (u64 m : b.mask)
					entries += BitCount(m);
				if (i && !ColourBlockBefore(g.blocks[i - 1].coord, b.coord))
					return "colour grid blocks out of order";
			}
			if (c.r_u32() != entries || entries * sizeof(ColourEntry) > u64(c.elapsed()))
				return "colour grid entries and blocks disagree";
			g.entries.resize(size_t(entries));
			if (entries)
				c.r(g.entries.data(), u32(entries * sizeof(ColourEntry)));
			return nullptr;
		}

		LPCSTR read_colour_albedo(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no colour grid albedo";
			const u32 count = c.r_u32();
			if (u64(count) * sizeof(u32) > u64(c.elapsed()))
				return "colour grid albedo truncated";
			d.colour.albedo.resize(count);
			if (count)
				c.r(d.colour.albedo.data(), u32(count * sizeof(u32)));
			return nullptr;
		}

		LPCSTR read_canopy(IReader& c, Data& d)
		{
			CanopyGrid& g = d.canopy;
			if (c.elapsed() < 8)
				return "no canopy grid";
			g.cell = c.r_float();
			const u32 count = c.r_u32();
			const u32 block_bytes = 3 * sizeof(s32) + sizeof(u64);
			if (!(g.cell > 0.f) || u64(count) * block_bytes + 4 > u64(c.elapsed()))
				return "canopy grid truncated";
			g.blocks.resize(count);
			u64 entries = 0;
			for (u32 i = 0; i < count; ++i)
			{
				CanopyBlock& b = g.blocks[i];
				b.coord.x = c.r_s32();
				b.coord.y = c.r_s32();
				b.coord.z = c.r_s32();
				b.mask = c.r_u64();
				entries += BitCount(b.mask);
				if (i && !ColourBlockBefore(g.blocks[i - 1].coord, b.coord))
					return "canopy grid blocks out of order";
			}
			if (c.r_u32() != entries || entries * sizeof(u32) > u64(c.elapsed()))
				return "canopy grid entries and blocks disagree";
			g.entries.resize(size_t(entries));
			if (entries)
				c.r(g.entries.data(), u32(entries * sizeof(u32)));
			return nullptr;
		}

		LPCSTR read_openings(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no opening light";
			const u32 count = c.r_u32();
			const u64 record = 2 * sizeof(u32) + sizeof(Fvector) + sizeof(OpeningLight::sky) + sizeof(OpeningLight::sun) +
				sizeof(u32);
			if (u64(count) * record > u64(c.elapsed()))
				return "opening light truncated";
			d.openings.resize(count);
			for (OpeningLight& o : d.openings)
			{
				o.portal = c.r_u32();
				o.side = c.r_u32();
				c.r(&o.centre, sizeof(Fvector));
				c.r(o.sky, sizeof(o.sky));
				c.r(o.sun, sizeof(o.sun));
				o.colour = c.r_u32();
			}
			return nullptr;
		}

		LPCSTR read_trees(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no tree light";
			const u32 count = c.r_u32();
			if (u64(count) * (sizeof(u64) + 1) > u64(c.elapsed()))
				return "tree light truncated";
			d.trees.resize(count);
			for (TreeLight& t : d.trees)
			{
				if (c.elapsed() < int(sizeof(u64) + 1))
					return "tree light truncated";
				t.key = c.r_u64();
				const u32 bins = c.r_u8();
				if (!bins || bins > TREE_BINS || u64(bins) * sizeof(TreeBin) > u64(c.elapsed()))
					return "tree light broken";
				t.bins.resize(bins);
				c.r(t.bins.data(), bins * sizeof(TreeBin));
			}
			return nullptr;
		}

		LPCSTR read_tree_models(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no tree models";
			const u32 count = c.r_u32();
			if (u64(count) * (sizeof(u64) + 4) > u64(c.elapsed()))
				return "tree models truncated";
			d.tree_models.resize(count);
			for (TreeModel& m : d.tree_models)
			{
				if (c.elapsed() < int(sizeof(u64) + 4))
					return "tree models truncated";
				m.key = c.r_u64();
				const u32 n = c.r_u32();
				if (!n || n > u32(c.elapsed()))
					return "tree models broken";
				m.bytes.resize(n);
				c.r(m.bytes.data(), n);
			}
			if (c.elapsed() < 4)
				return "tree model placements truncated";
			const u32 placements = c.r_u32();
			if (u64(placements) * sizeof(u64) > u64(c.elapsed()))
				return "tree model placements truncated";
			d.tree_model_placements.resize(placements);
			if (placements)
				c.r(d.tree_model_placements.data(), placements * sizeof(u64));
			return nullptr;
		}

		LPCSTR read_geom_cells(IReader& c, Data& d)
		{
			if (c.elapsed() < 8)
				return "no geometry cells";
			const float cell = c.r_float();
			const u32 count = c.r_u32();
			if (!(cell > 0.f) || u64(count) * (sizeof(Ivector3) + sizeof(u64)) > u64(c.elapsed()))
				return "geometry cells truncated";
			d.geometry.cell = cell;
			d.geometry.list.resize(count);
			for (GeomCell& g : d.geometry.list)
			{
				c.r(&g.coord, sizeof(Ivector3));
				g.hash = c.r_u64();
			}
			return nullptr;
		}

		LPCSTR read_texels(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no texel list";
			const u32 count = c.r_u32();
			if (u64(count) * 53 > u64(c.elapsed()))
				return "texel list truncated";
			d.texels.resize(count);
			xr_vector<u32> words, blocks, rank;
			xr_vector<u8> info_bytes;
			xr_vector<u8> points;
			xr_vector<Shape> shapes;
			for (TexelMap& m : d.texels)
			{
				string_path name;
				if (!read_string(c, name, sizeof(name)))
					return "texel list truncated";
				if (c.elapsed() < int(sizeof(u64) + sizeof(Fbox) + 20))
					return "texel list truncated";
				m.name = name;
				m.width = c.r_u32();
				m.height = c.r_u32();
				m.key = c.r_u64();
				c.r(&m.bounds, sizeof(Fbox));
				const u32 n = c.r_u32();
				const u32 runs = c.r_u32();
				const u32 shift = c.r_u32();
				if (!m.width || shift > 16)
					return "bad texel map";
				if (u64(runs) * 8 + u64(n) * (5 + TEXEL_POINT_BYTES) + 4 > u64(c.elapsed()))
					return "texel list truncated";
				m.texels.resize(n);
				u32 filled = 0;
				u64 next = 0; // the first texel the next run may start at
				for (u32 k = 0; k < runs; ++k)
				{
					const u32 first = c.r_u32(), length = c.r_u32();
					if (first < next || !length || u64(first) + length > u64(m.width) * m.height || u64(filled) + length > n)
						return "bad texel runs";
					for (u32 i = 0; i < length; ++i)
						m.texels[filled++].texel = first + i;
					next = u64(first) + length;
				}
				if (filled != n)
					return "texel runs and texel count disagree";
				words.resize(n);
				info_bytes.resize(n);
				points.resize(size_t(n) * TEXEL_POINT_BYTES);
				if (n)
				{
					c.r(words.data(), n * 4);
					c.r(info_bytes.data(), n);
					c.r(points.data(), n * TEXEL_POINT_BYTES);
				}
				const u32 groups = c.r_u32();
				texel_blocks(m, shift, blocks, rank);
				if (groups != blocks.size())
					return "texel blocks and day curves disagree";
				if (u64(groups) * sizeof(Shape) > u64(c.elapsed()))
					return "texel list truncated";
				shapes.resize(groups);
				if (groups)
					c.r(shapes.data(), u32(groups * sizeof(Shape)));
				for (u32 i = 0; i < n; ++i)
				{
					TexelLight& t = m.texels[i];
					t.info = (words[i] & 0xFFFFu) | (u32(info_bytes[i]) << 16);
					memcpy(t.point, &points[size_t(i) * TEXEL_POINT_BYTES], 8);
					memcpy(&t.normal, &points[size_t(i) * TEXEL_POINT_BYTES + 8], 2);
					unpack_shape(d.encoding, shapes[rank[i]], HalfToFloat(u16(words[i] >> 16)), t.sun, t.info);
				}
			}
			return nullptr;
		}
	}

	bool Data::Load(IReader& r, LPCSTR source)
	{
		Clear();
		IReader* chunk = nullptr;
		auto fail = [&](LPCSTR what)
		{
			if (chunk)
				chunk->close();
			Msg("! SGI: %s: %s", source, what);
			Clear();
			return false;
		};

		if (!chunks_fit(r))
			return fail("truncated");
		r.rewind();
		chunk = r.open_chunk(CHUNK_HEADER);
		if (!chunk || chunk->elapsed() < 4)
			return fail("no header");
		const u32 version = chunk->r_u32();
		chunk->close();
		chunk = nullptr;
		if (version != FORMAT_VERSION)
		{
			Msg("! SGI: %s has format version %u, this build reads %u; bake it again", source, version, FORMAT_VERSION);
			Clear();
			return false;
		}

		string512 what;
		bool identity = false, encoding_read = false, box_list = false;
		u32 id = 0;
		for (chunk = r.open_chunk_iterator(id); chunk; chunk = r.open_chunk_iterator(id, chunk))
		{
			id &= ~CFS_CompressMark;
			if (id == CHUNK_HEADER || id == CHUNK_FIT_RETIRED || id == CHUNK_LATTICE_TRIS_RETIRED)
				continue;
			if (chunk->elapsed() < 4)
			{
				xr_sprintf(what, "chunk %u truncated", id);
				return fail(what);
			}
			const u16 chunk_version = chunk->r_u16(), flags = chunk->r_u16();
			const ChunkSpec* spec = chunk_spec(id);
			if (!spec)
			{
				if (!(flags & CHUNK_REQUIRED))
					continue;
				xr_sprintf(what, "chunk %u is needed and unknown to this build; bake it again", id);
				return fail(what);
			}
			if (chunk_version != spec->version)
			{
				xr_sprintf(what, "%s of version %u, this build reads %u", spec->name, chunk_version, spec->version);
				if (spec->whole_file)
				{
					xr_strcat(what, "; bake it again");
					return fail(what);
				}
				Msg("! SGI: %s: %s; left out until the level is baked again", source, what);
				continue;
			}
			LPCSTR error = nullptr;
			switch (id)
			{
			case CHUNK_IDENTITY:
				error = read_identity(*chunk, *this);
				identity = true;
				break;
			case CHUNK_ENCODING:
				error = read_encoding(*chunk, *this);
				encoding_read = true;
				break;
			case CHUNK_BAKE_INFO: error = read_bake_info(*chunk, *this); break;
			case CHUNK_BOXES:
				error = read_boxes(*chunk, *this);
				box_list = true;
				break;
			case CHUNK_BRICKS: error = read_bricks(*chunk, *this); break;
			case CHUNK_VERTICES: error = encoding_read ? read_vertices(*chunk, *this) : "vertex list before the encoding"; break;
			case CHUNK_TEXELS: error = encoding_read ? read_texels(*chunk, *this) : "texel list before the encoding"; break;
			case CHUNK_COLLAPSED_MESH:
				error = encoding_read ? read_collapsed(*chunk, *this) : "collapsed chart mesh list before the encoding";
				break;
			case CHUNK_COLOUR_GRID: error = read_colour(*chunk, *this); break;
			case CHUNK_GEOM_CELLS: error = read_geom_cells(*chunk, *this); break;
			case CHUNK_COLOUR_ALBEDO: error = read_colour_albedo(*chunk, *this); break;
			case CHUNK_CANOPY: error = read_canopy(*chunk, *this); break;
			case CHUNK_OPENINGS: error = read_openings(*chunk, *this); break;
			case CHUNK_TREES: error = read_trees(*chunk, *this); break;
			case CHUNK_TREE_MODELS: error = read_tree_models(*chunk, *this); break;
			default: break;
			}
			if (error)
				return fail(error);
		}
		if (!colour.albedo.empty() && colour.albedo.size() != colour.entries.size())
		{
			Msg("! SGI: %s: colour grid albedo for %u entries, the grid has %u; left out until the level is baked again",
			    source, u32(colour.albedo.size()), u32(colour.entries.size()));
			colour.albedo.clear();
		}
		if (!identity)
			return fail("no identity");
		if (!encoding_read)
			return fail("no encoding");
		if (!box_list)
			return fail("no box list");
		return true;
	}

	void Data::Save(IWriter& w) const
	{
		w.open_chunk(CHUNK_HEADER);
		w.w_u32(FORMAT_VERSION);
		w.close_chunk();
		auto open = [&](u32 id)
		{
			const ChunkSpec* spec = chunk_spec(id);
			w.open_chunk(id);
			w.w_u16(spec->version);
			w.w_u16(spec->flags);
		};

		open(CHUNK_IDENTITY);
		w.w_float(spacing);
		w.w_u32(sun_known ? 1 : 0);
		w.w(sun_hp, SUN_HOURS * sizeof(Fvector2));
		w.close_chunk();

		open(CHUNK_ENCODING);
		w.w_float(encoding.sun_stops);
		w.w_float(encoding.colour_range);
		w.close_chunk();

		open(CHUNK_BAKE_INFO);
		w.w_u32(rays);
		w.w_u32(bounces);
		w.w_float(albedo);
		w.w_u64(baked_at);
		w.w_stringZ(build.c_str() ? build.c_str() : "");
		w.close_chunk();

		open(CHUNK_BOXES);
		w.w_u32(u32(boxes.size()));
		for (const BrickRange& b : boxes)
		{
			w.w(&b.lo, sizeof(Ivector3));
			w.w(&b.hi, sizeof(Ivector3));
		}
		w.close_chunk();

		open(CHUNK_BRICKS);
		w.w_u32(u32(bricks.size()));
		for (const Brick& b : bricks)
		{
			w.w(&b.coord, sizeof(Ivector3));
			w.w(b.counts, BRICK_POINTS);
			w.w(b.lost, BRICK_POINTS);
			w.w_u32(u32(b.samples.size()));
			if (!b.samples.empty())
				w.w(b.samples.data(), u32(b.samples.size() * sizeof(Sample)));
		}
		w.close_chunk();

		xr_vector<Shape> shapes;
		xr_vector<float> scales;
		xr_vector<u32> words;
		auto write_lights = [&](const xr_vector<VertexLight>& lights)
		{
			const u32 n = u32(lights.size());
			if (!n)
				return;
			pack_lights(encoding, lights, shapes, scales);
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
		};
		open(CHUNK_VERTICES);
		w.w_u32(u32(vertices.size()));
		w.w_u32(VERTEX_RUN);
		for (const VertexRange& v : vertices)
		{
			w.w_u64(v.key);
			w.w(&v.bounds, sizeof(Fbox));
			w.w_u32(v.outdoor ? 1 : 0);
			w.w_u32(u32(v.lights.size()));
			write_lights(v.lights);
		}
		w.close_chunk();

		open(CHUNK_TEXELS);
		w.w_u32(u32(texels.size()));
		xr_vector<u8> info_bytes;
		xr_vector<u8> points;
		for (const TexelMap& m : texels)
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
		w.w_u32(u32(collapsed.size()));
		w.w_u32(VERTEX_RUN);
		for (const CollapsedMesh& m : collapsed)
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

		if (colour.cell > 0.f)
		{
			open(CHUNK_COLOUR_GRID);
			w.w_float(colour.cell);
			w.w_u32(u32(colour.blocks.size()));
			for (const ColourBlock& b : colour.blocks)
			{
				w.w_s32(b.coord.x);
				w.w_s32(b.coord.y);
				w.w_s32(b.coord.z);
				w.w(b.mask, sizeof(b.mask));
			}
			w.w_u32(u32(colour.entries.size()));
			if (!colour.entries.empty())
				w.w(colour.entries.data(), u32(colour.entries.size() * sizeof(ColourEntry)));
			w.close_chunk();
			if (!colour.albedo.empty() && colour.albedo.size() == colour.entries.size())
			{
				open(CHUNK_COLOUR_ALBEDO);
				w.w_u32(u32(colour.albedo.size()));
				w.w(colour.albedo.data(), u32(colour.albedo.size() * sizeof(u32)));
				w.close_chunk();
			}
		}

		if (canopy.cell > 0.f)
		{
			open(CHUNK_CANOPY);
			w.w_float(canopy.cell);
			w.w_u32(u32(canopy.blocks.size()));
			for (const CanopyBlock& b : canopy.blocks)
			{
				w.w_s32(b.coord.x);
				w.w_s32(b.coord.y);
				w.w_s32(b.coord.z);
				w.w_u64(b.mask);
			}
			w.w_u32(u32(canopy.entries.size()));
			if (!canopy.entries.empty())
				w.w(canopy.entries.data(), u32(canopy.entries.size() * sizeof(u32)));
			w.close_chunk();
		}

		if (!openings.empty())
		{
			open(CHUNK_OPENINGS);
			w.w_u32(u32(openings.size()));
			for (const OpeningLight& o : openings)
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

		if (!trees.empty())
		{
			open(CHUNK_TREES);
			w.w_u32(u32(trees.size()));
			for (const TreeLight& t : trees)
			{
				w.w_u64(t.key);
				w.w_u8(u8(t.bins.size()));
				w.w(t.bins.data(), u32(t.bins.size() * sizeof(TreeBin)));
			}
			w.close_chunk();
		}

		if (!tree_models.empty())
		{
			open(CHUNK_TREE_MODELS);
			w.w_u32(u32(tree_models.size()));
			for (const TreeModel& m : tree_models)
			{
				w.w_u64(m.key);
				w.w_u32(u32(m.bytes.size()));
				w.w(m.bytes.data(), u32(m.bytes.size()));
			}
			w.w_u32(u32(tree_model_placements.size()));
			if (!tree_model_placements.empty())
				w.w(tree_model_placements.data(), u32(tree_model_placements.size() * sizeof(u64)));
			w.close_chunk();
		}

		if (geometry.cell > 0.f)
		{
			open(CHUNK_GEOM_CELLS);
			w.w_float(geometry.cell);
			w.w_u32(u32(geometry.list.size()));
			for (const GeomCell& g : geometry.list)
			{
				w.w(&g.coord, sizeof(Ivector3));
				w.w_u64(g.hash);
			}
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
		const Encoding& e = d.encoding;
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
		r.vertices = d.VertexCount() + d.CollapsedVertexCount();
		texel_steps.Quantiles(r.texel_steps);
		vertex_steps.Quantiles(r.vertex_steps);
		return r;
	}
}
