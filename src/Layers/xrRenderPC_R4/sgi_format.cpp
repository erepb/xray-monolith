#include "stdafx.h"
#include "sgi_format.h"
#include "sgi_format_internal.h"
#include "sgi_internal.h"

#include <execution>

namespace sgi
{
	using namespace file;

	namespace
	{
		const ChunkSpec CHUNKS[] = {
			{CHUNK_IDENTITY, 3, CHUNK_REQUIRED, true, KIND_ALL, KIND_ALL, "sun path"},
			{CHUNK_ENCODING, 1, CHUNK_REQUIRED, true, KIND_ALL, KIND_ALL, "encoding"},
			{CHUNK_BAKE_INFO, 2, 0, false, KIND_ALL, 0, "bake info"},
			{CHUNK_LATTICE, 1, CHUNK_REQUIRED, true, KIND_SCENE | KIND_PATCH, KIND_SCENE | KIND_PATCH, "lattice"},
			{CHUNK_BOXES, 1, CHUNK_REQUIRED, true, KIND_SCENE | KIND_PATCH, KIND_SCENE | KIND_PATCH, "box list"},
			{CHUNK_BRICKS, 2, CHUNK_REQUIRED, false, KIND_SCENE | KIND_PATCH, 0, "brick list"},
			{CHUNK_VERTICES, 4, CHUNK_REQUIRED, false, KIND_SCENE | KIND_PATCH, 0, "vertex list"},
			{CHUNK_TEXELS, 4, CHUNK_REQUIRED, false, KIND_SCENE | KIND_PATCH, 0, "texel list"},
			{CHUNK_COLLAPSED_MESH, 3, 0, false, KIND_SCENE | KIND_PATCH, 0, "collapsed chart mesh list"},
			{CHUNK_COLOUR_GRID, 2, 0, false, KIND_SCENE | KIND_PATCH, 0, "colour grid"},
			{CHUNK_GEOM_CELLS, 1, 0, false, KIND_SCENE | KIND_PATCH, KIND_PATCH, "geometry cells"},
			{CHUNK_COLOUR_ALBEDO, 1, 0, false, KIND_SCENE | KIND_PATCH, 0, "colour grid albedo"},
			{CHUNK_SHADE, 6, 0, false, KIND_TREES, 0, "tree shade"},
			{CHUNK_SHADE_INDOOR, 1, 0, false, KIND_TREES, 0, "indoor tree shade"},
			{CHUNK_CANOPY, 1, 0, false, KIND_TREES, 0, "canopy grid"},
			{CHUNK_TREES, 2, CHUNK_REQUIRED, true, KIND_TREES, KIND_TREES, "tree light"},
			{CHUNK_TREE_MODELS, 3, 0, true, KIND_TREES, 0, "tree model sky"},
			{CHUNK_OPENINGS, 2, 0, false, KIND_OPENINGS, 0, "opening light"},
			{CHUNK_TRANSFER, 4, CHUNK_REQUIRED, true, KIND_TRANSFER, KIND_TRANSFER, "light transfer"},
		};

		const LPCSTR KIND_NAMES[FILE_KINDS + 1] = {"scene", "trees", "openings", "transfer", "patch"};
	}

	namespace file
	{
		const ChunkSpec* chunk_spec(u32 id)
		{
			for (const ChunkSpec& c : CHUNKS)
				if (c.id == id)
					return &c;
			return nullptr;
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

		// A texel map's occupied blocks of side 2^shift in ascending block order, and each texel's rank among them.
		void texel_blocks(const TexelMap& m, u32 shift, xr_vector<u32>& blocks, xr_vector<u32>& rank)
		{
			const u32 bw = (m.width + (1u << shift) - 1) >> shift;
			rank.resize(m.texels.size());
			sgi_internal::parallel_for(u32(m.texels.size()), 8192, [&](u32 i, u32)
			{
				const u32 t = m.texels[i].texel;
				rank[i] = ((t / m.width) >> shift) * bw + ((t % m.width) >> shift);
			});
			blocks = rank;
			std::sort(std::execution::par, blocks.begin(), blocks.end());
			blocks.erase(std::unique(blocks.begin(), blocks.end()), blocks.end());
			sgi_internal::parallel_for(u32(rank.size()), 8192, [&](u32 i, u32)
			{ rank[i] = u32(std::lower_bound(blocks.begin(), blocks.end(), rank[i]) - blocks.begin()); });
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
			const u32 h = (mant >> shift) + ((mant >> (shift - 1)) & 1);
			return u16(sign | h);
		}
		if (exp >= 31)
			return u16(sign | 0x7BFFu);
		const u32 h = ((u32(exp) << 10) | (mant >> 13)) + ((mant >> 12) & 1);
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
		sgi_internal::parallel_for((h + 3) / 4, 16, [&](u32 by, u32)
		{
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
		});
	}

	void AlphaImage::DecodeRgba(u32 mip, xr_vector<u8>& rgba) const
	{
		const u32 w = MipWidth(mip), h = MipHeight(mip), pitch = mip_pitch[mip];
		const u8* px = data.data() + mip_offset[mip];
		rgba.assign(size_t(w) * h * 4, 0);
		sgi_internal::parallel_for((h + 3) / 4, 16, [&](u32 by, u32)
		{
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
		});
	}

	namespace
	{
		float colour_value(u32 b, float range) { return exp2f((float(b) - 128.f) / 127.f * range); }
	}

	Fvector Chroma(const Fvector& rgb)
	{
		const float l = Luminance(rgb);
		if (l <= 0.f)
			return Fvector().set(1.f, 1.f, 1.f);
		return Fvector().set(rgb.x / l, rgb.y / l, rgb.z / l);
	}

	Fvector UnpackAlbedo(u32 packed)
	{
		auto value = [](u32 b) { return powf(float(b & 0xFF) / 255.f, COLOUR_GAMMA); };
		return Fvector().set(value(packed), value(packed >> 8), value(packed >> 16));
	}

	float CanopyTransmission(u32 packed, const Fvector& d)
	{
		float t[4];
		for (u32 k = 0; k < 4; ++k)
			t[k] = float(s8(u8(packed >> (k * 8)))) / CANOPY_SCALE;
		return clampr(t[0] + t[1] * d.y + t[2] * d.x + t[3] * d.z, 0.f, 1.f);
	}

	float ShadeSky(u16 packed) { return float(packed) / 32768.f; }

	u8 PackShadeSun(float factor) { return u8(clampr(iFloor(_sqrt(_max(factor, 0.f) * .5f) * 255.f + .5f), 0, 255)); }

	float ShadeSun(u8 packed) { return 2.f * _sqr(float(packed) / 255.f); }

	bool ShadeIndex::Level::Build(const xr_vector<ColourBlock>& of, u32 entries)
	{
		blocks = &of;
		first.resize(of.size() * COLOUR_AXES);
		u32 at = 0;
		for (u32 i = 0; i < of.size(); ++i)
			for (u32 a = 0; a < COLOUR_AXES; ++a)
			{
				first[i * COLOUR_AXES + a] = at;
				at += BitCount(of[i].mask[a]);
			}
		return at == entries;
	}

	u32 ShadeIndex::Level::Entry(int x, int y, int z, u32 axis)
	{
		const int D = int(COLOUR_BLOCK_DIM);
		const Ivector3 c = {FloorDiv(x, D), FloorDiv(y, D), FloorDiv(z, D)};
		if (last_block == u32(-2) || c.x != last_coord.x || c.y != last_coord.y || c.z != last_coord.z)
		{
			auto before = [](const ColourBlock& b, const Ivector3& v) { return ColourBlockBefore(b.coord, v); };
			const auto it = std::lower_bound(blocks->begin(), blocks->end(), c, before);
			last_coord = c;
			last_block = it != blocks->end() && it->coord.x == c.x && it->coord.y == c.y && it->coord.z == c.z
			                 ? u32(it - blocks->begin())
			                 : u32(-1);
		}
		if (last_block == u32(-1))
			return u32(-1);
		const u64 mask = (*blocks)[last_block].mask[axis];
		const u32 bit = u32(x - c.x * D) + u32(y - c.y * D) * 4 + u32(z - c.z * D) * 16;
		if (!(mask >> bit & 1))
			return u32(-1);
		return first[last_block * COLOUR_AXES + axis] + BitCount(mask & ((u64(1) << bit) - 1));
	}

	ShadeIndex::ShadeIndex(const ShadeGrid& grid) : m_grid(grid)
	{
		if (!(grid.cell > 0.f) || !grid.Count() || grid.sun.size() != size_t(grid.Count()) * SUN_HOURS)
			return;
		m_valid = m_coarse.Build(grid.blocks, grid.Count());
		m_fine_valid = m_valid && grid.FineCount() && grid.fine_sun.size() == size_t(grid.FineCount()) * SUN_HOURS &&
		               m_fine.Build(grid.fine_blocks, grid.FineCount());
	}

	u32 ShadeIndex::Corners(const Fvector& p, const Fvector& n, u32 entry[8], float weight[8])
	{
		if (!m_valid)
			return 0;
		const u32 a = ColourAxis(n);
		const float gx = p.x / m_grid.cell - .5f, gy = p.y / m_grid.cell - .5f, gz = p.z / m_grid.cell - .5f;
		const int x0 = iFloor(gx), y0 = iFloor(gy), z0 = iFloor(gz);
		const float fx = gx - float(x0), fy = gy - float(y0), fz = gz - float(z0);
		u32 count = 0;
		float sum = 0.f;
		for (u32 corner = 0; corner < 8; ++corner)
		{
			const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
			const float w = (ox ? fx : 1.f - fx) * (oy ? fy : 1.f - fy) * (oz ? fz : 1.f - fz);
			if (w <= 0.f)
				continue;
			const u32 e = m_coarse.Entry(x0 + ox, y0 + oy, z0 + oz, a);
			if (e == u32(-1))
				continue;
			entry[count] = e;
			weight[count++] = w;
			sum += w;
		}
		for (u32 i = 0; i < count; ++i)
			weight[i] /= sum;
		return count;
	}

	bool ShadeIndex::Change(const Fvector& p, const Fvector& n, float& sky, float sun[SUN_HOURS])
	{
		u32 entry[8];
		float weight[8];
		const u32 count = Corners(p, n, entry, weight);
		sky = 0.f;
		for (u32 k = 0; k < SUN_HOURS; ++k)
			sun[k] = 0.f;
		for (u32 i = 0; i < count; ++i)
		{
			sky += weight[i] * ShadeSky(m_grid.sky[entry[i]]);
			const u8* hours = &m_grid.sun[size_t(entry[i]) * SUN_HOURS];
			for (u32 k = 0; k < SUN_HOURS; ++k)
				sun[k] += weight[i] * ShadeSun(hours[k]);
		}
		if (!m_fine_valid)
			return count != 0;
		const u32 a = ColourAxis(n);
		const float size = m_grid.cell * .5f;
		const float gx = p.x / size - .5f, gy = p.y / size - .5f, gz = p.z / size - .5f;
		const int x0 = iFloor(gx), y0 = iFloor(gy), z0 = iFloor(gz);
		const float fx = gx - float(x0), fy = gy - float(y0), fz = gz - float(z0);
		float fine_weight = 0.f, fine_sky = 0.f, fine_sun[SUN_HOURS] = {};
		for (u32 corner = 0; corner < 8; ++corner)
		{
			const int ox = corner & 1, oy = (corner >> 1) & 1, oz = corner >> 2;
			const float w = (ox ? fx : 1.f - fx) * (oy ? fy : 1.f - fy) * (oz ? fz : 1.f - fz);
			if (w <= 0.f)
				continue;
			const u32 e = m_fine.Entry(x0 + ox, y0 + oy, z0 + oz, a);
			if (e == u32(-1))
				continue;
			fine_weight += w;
			fine_sky += w * ShadeSky(m_grid.fine_sky[e]);
			const u8* hours = &m_grid.fine_sun[size_t(e) * SUN_HOURS];
			for (u32 k = 0; k < SUN_HOURS; ++k)
				fine_sun[k] += w * ShadeSun(hours[k]);
		}
		if (fine_weight <= 0.f)
			return count != 0;
		// Without a blend of the cells above, the finer entries stand for the whole.
		const float rest = count ? 1.f - fine_weight : 0.f, norm = count ? 1.f : 1.f / fine_weight;
		sky = fine_sky * norm + rest * sky;
		for (u32 k = 0; k < SUN_HOURS; ++k)
			sun[k] = fine_sun[k] * norm + rest * sun[k];
		return true;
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

	LPCSTR FileName(u32 kind)
	{
		switch (kind)
		{
		case FILE_TREES: return "level_trees.sgi";
		case FILE_OPENINGS: return "level_openings.sgi";
		case FILE_TRANSFER: return "level_transfer.sgi";
		case FILE_PATCH: return "level_patch_<tag>.sgi";
		default: return "level.sgi";
		}
	}

	void BakeParams::Set(LPCSTR name, u32 v)
	{
		BakeParam p;
		p.name = name;
		p.type = BakeParam::U32;
		p.u = v;
		for (BakeParam& o : list)
			if (o.name == p.name)
			{
				o = p;
				return;
			}
		list.push_back(p);
	}

	void BakeParams::Set(LPCSTR name, float v)
	{
		BakeParam p;
		p.name = name;
		p.type = BakeParam::FLOAT;
		p.f = v;
		for (BakeParam& o : list)
			if (o.name == p.name)
			{
				o = p;
				return;
			}
		list.push_back(p);
	}

	void BakeParams::Set(LPCSTR name, LPCSTR v)
	{
		BakeParam p;
		p.name = name;
		p.type = BakeParam::STRING;
		p.s = v;
		for (BakeParam& o : list)
			if (o.name == p.name)
			{
				o = p;
				return;
			}
		list.push_back(p);
	}

	const BakeParam* BakeParams::Find(LPCSTR name) const
	{
		for (const BakeParam& p : list)
			if (p.name.size() && 0 == xr_strcmp(p.name.c_str(), name))
				return &p;
		return nullptr;
	}

	bool BakeParams::Get(LPCSTR name, u32& v) const
	{
		const BakeParam* p = Find(name);
		if (!p || p->type != BakeParam::U32)
			return false;
		v = p->u;
		return true;
	}

	bool BakeParams::Get(LPCSTR name, float& v) const
	{
		const BakeParam* p = Find(name);
		if (!p || p->type != BakeParam::FLOAT)
			return false;
		v = p->f;
		return true;
	}

	void Data::Clear()
	{
		for (u32 k = 0; k < FILE_KINDS; ++k)
			Clear(k);
	}

	void Data::Clear(u32 kind)
	{
		if (kind == FILE_PATCH)
			kind = FILE_SCENE;
		part[kind].Clear();
		switch (kind)
		{
		case FILE_SCENE:
			spacing = 0.f;
			boxes.clear();
			bricks.clear();
			vertices.clear();
			texels.clear();
			collapsed.clear();
			colour.Clear();
			geometry.Clear();
			break;
		case FILE_TREES:
			canopy.Clear();
			shade.Clear();
			shade_indoor.Clear();
			trees.clear();
			tree_models.clear();
			tree_model_placements.clear();
			break;
		case FILE_OPENINGS: openings.clear(); break;
		case FILE_TRANSFER: transfer.Clear(); break;
		default: break;
		}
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
		LPCSTR read_identity(IReader& c, Provenance& p)
		{
			if (c.elapsed() < int(sizeof(u32) + SUN_HOURS * sizeof(Fvector2)))
				return "sun path truncated";
			p.sun_known = (c.r_u32() & 1) != 0;
			c.r(p.sun_hp, SUN_HOURS * sizeof(Fvector2));
			return nullptr;
		}

		LPCSTR read_lattice(IReader& c, Data& d)
		{
			if (c.elapsed() < int(sizeof(float)))
				return "lattice truncated";
			d.spacing = c.r_float();
			if (!(d.spacing > 0.f) || !_valid(d.spacing))
				return "bad lattice spacing";
			return nullptr;
		}

		LPCSTR read_encoding(IReader& c, Provenance& p)
		{
			if (c.elapsed() < int(2 * sizeof(float)))
				return "encoding truncated";
			p.encoding.sun_stops = c.r_float();
			p.encoding.colour_range = c.r_float();
			if (!(p.encoding.sun_stops > 0.f) || !_valid(p.encoding.sun_stops) || !(p.encoding.colour_range > 0.f) ||
				!_valid(p.encoding.colour_range))
				return "bad encoding";
			return nullptr;
		}

		LPCSTR read_bake_info(IReader& c, Provenance& p)
		{
			if (c.elapsed() < int(sizeof(u64) + 1))
				return "bake info truncated";
			p.baked_at = c.r_u64();
			string256 text;
			if (!read_string(c, text, sizeof(text)))
				return "bake info truncated";
			p.build = text;
			if (c.elapsed() < int(sizeof(u64) + sizeof(u32)))
				return "bake info truncated";
			p.scene_baked_at = c.r_u64();
			const u32 count = c.r_u32();
			for (u32 i = 0; i < count; ++i)
			{
				string256 name;
				if (!read_string(c, name, sizeof(name)) || c.elapsed() < 1)
					return "bake parameters truncated";
				const u8 type = c.r_u8();
				if (type == BakeParam::STRING)
				{
					if (!read_string(c, text, sizeof(text)))
						return "bake parameters truncated";
					p.params.Set(name, text);
					continue;
				}
				if (c.elapsed() < 4)
					return "bake parameters truncated";
				if (type == BakeParam::U32)
					p.params.Set(name, c.r_u32());
				else if (type == BakeParam::FLOAT)
					p.params.Set(name, c.r_float());
				else
					return "bad bake parameter";
			}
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

		u32 sun_byte(u32 bits) { return bits ? 1 + ((bits - 1) * 508 + 62) / 124 : 0; }
	}

	namespace file
	{
		void unpack_sample(const u8* in, Sample& s)
		{
			u32 head[4];
			memcpy(head, in, 16);
			s.normal = head[0];
			s.plane = head[1];
			s.info = head[2];
			s.colour = head[3];
			u16 base;
			memcpy(&base, in + 16, 2);
			const float l0 = HalfToFloat(base);
			u32 l1[3];
			for (u32 i = 0; i < 3; ++i)
				l1[i] = FloatToHalf(l0 * float(s8(in[18 + i])) * (SAMPLE_L1_RANGE / 127.f));
			s.light[0] = u32(base) | (l1[0] << 16);
			s.light[1] = l1[1] | (l1[2] << 16);
			for (u32 g = 0; g < 6; ++g)
			{
				const u32 word = u32(in[21 + g * 3]) | (u32(in[22 + g * 3]) << 8) | (u32(in[23 + g * 3]) << 16);
				s.sun[g] = 0;
				for (u32 k = 0; k < 4; ++k)
					s.sun[g] |= sun_byte((word >> (k * 6)) & 63) << (k * 8);
			}
			memcpy(&s.region, in + 39, 4);
		}
	}

	namespace
	{
		LPCSTR read_bricks(IReader& c, Data& d)
		{
			if (c.elapsed() < 4)
				return "no brick list";
			const u32 count = c.r_u32();
			if (u64(count) * (sizeof(Ivector3) + 2 * BRICK_POINTS + 4) > u64(c.elapsed()))
				return "brick list truncated";
			d.bricks.resize(count);
			xr_vector<const u8*> sources(count); // per brick its samples in the chunk, unpacked after the walk
			for (u32 k = 0; k < count; ++k)
			{
				Brick& b = d.bricks[k];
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
				if (sum != n || u64(n) * SAMPLE_FILE_BYTES > u64(c.elapsed()))
					return "brick sample count mismatch";
				b.samples.resize(n);
				sources[k] = static_cast<const u8*>(c.pointer());
				c.advance(int(n * SAMPLE_FILE_BYTES));
			}
			sgi_internal::parallel_for(count, 256, [&](u32 k, u32)
			{
				Brick& b = d.bricks[k];
				for (u32 i = 0; i < b.samples.size(); ++i)
					unpack_sample(sources[k] + size_t(i) * SAMPLE_FILE_BYTES, b.samples[i]);
			});
			return nullptr;
		}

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
				if (!read_lights(c, d.Scene().encoding, c.r_u32(), run, v.lights, words, shapes))
					return "vertex list truncated";
				const u32 n = u32(v.lights.size());
				if (u64(n) * TEXEL_POINT_BYTES > u64(c.elapsed()))
					return "vertex list truncated";
				v.points.resize(n);
				for (VertexPoint& p : v.points)
				{
					c.r(p.point, 8);
					c.r(&p.normal, 2);
				}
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
				if (!read_lights(c, d.Scene().encoding, n, run, m.lights, words, shapes))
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

		template <typename T>
		bool read_list(IReader& c, xr_vector<T>& list)
		{
			if (c.elapsed() < 4)
				return false;
			const u32 count = c.r_u32();
			if (u64(count) * sizeof(T) > u64(c.elapsed()))
				return false;
			list.resize(count);
			if (count)
				c.r(list.data(), u32(count * sizeof(T)));
			return true;
		}

		LPCSTR read_transfer(IReader& c, Data& d)
		{
			Transfer& t = d.transfer;
			if (c.elapsed() < 32)
				return "no light transfer";
			t.column = c.r_float();
			t.nodes = c.r_u32();
			t.samples = c.r_u32();
			t.outdoor_panels = c.r_u32();
			t.outdoor_nodes = c.r_u32();
			t.outdoor_count = c.r_u32();
			t.outdoor_entries = c.r_u32();
			const u32 panels = c.r_u32();
			if (panels != t.outdoor_panels || u64(t.outdoor_panels) + t.outdoor_count > u32(-1) ||
				u64(t.outdoor_nodes) + t.outdoor_count > t.nodes)
				return "light transfer outdoor panels past the end";
			const u32 panel_bytes =
				4 * sizeof(u32) + 2 * sizeof(s32) + sizeof(u32) + 2 * sizeof(Fvector) + sizeof(float) + sizeof(u32);
			if (!(t.column > 0.f) || u64(panels) * panel_bytes > u64(c.elapsed()))
				return "light transfer truncated";
			t.panels.resize(panels);
			for (TransferPanel& p : t.panels)
			{
				c.r(p.node, sizeof(p.node));
				c.r(p.column, sizeof(p.column));
				p.group = c.r_u32();
				c.r(&p.point, sizeof(Fvector));
				c.r(&p.normal, sizeof(Fvector));
				p.area = c.r_float();
				p.albedo = c.r_u32();
				for (u32 n : p.node)
					if (n >= t.nodes)
						return "light transfer panel names a node past the end";
				if (p.group >= 6 || !(p.area > 0.f))
					return "light transfer panel broken";
			}
			if (!read_list(c, t.brick_first) || !read_list(c, t.brick_panels) || !read_list(c, t.sample_panel) ||
				!read_list(c, t.link_first) || c.elapsed() < 4)
				return "light transfer lists truncated";
			t.link_count = c.r_u32();
			if (!read_list(c, t.links) || !read_list(c, t.entry_first))
				return "light transfer lists truncated";
			const u32 piece_bytes = sizeof(u32) + 4 * sizeof(float) + sizeof(u32) + sizeof(u64) + PIECE_LINKS;
			if (t.entry_first.size() != (t.outdoor_count ? size_t(t.outdoor_entries) + 1 : 0) ||
				u64(t.outdoor_count) * piece_bytes > u64(c.elapsed()))
				return "light transfer pieces truncated";
			t.pieces.resize(t.outdoor_count);
			for (TransferPiece& p : t.pieces)
			{
				p.packed = c.r_u32();
				p.offset = c.r_float();
				p.lo = c.r_float();
				p.hi = c.r_float();
				p.area = c.r_float();
				p.albedo = c.r_u32();
				p.mask = c.r_u64();
				c.r(p.link, sizeof(p.link));
				if (!(p.area > 0.f))
					return "light transfer piece broken";
			}
			for (u32 e = 0; e + 1 < t.entry_first.size(); ++e)
				if (t.entry_first[e] > t.entry_first[e + 1] || t.entry_first[e + 1] - t.entry_first[e] > PIECE_MOST)
					return "light transfer entries' pieces out of order";
			if (!t.entry_first.empty() && (t.entry_first[0] != 0 || t.entry_first.back() != t.outdoor_count))
				return "light transfer entries' pieces disagree";
			if (t.link_first.size() != size_t(t.PanelCount()) + 1 || t.link_first.back() != t.links.size() ||
				t.brick_first.empty() || t.brick_first.back() != t.brick_panels.size() ||
				t.sample_panel.size() != t.samples)
				return "light transfer lists disagree";
			for (u32 i = 0; i + 1 < t.link_first.size(); ++i)
				if (t.link_first[i] > t.link_first[i + 1])
					return "light transfer links out of order";
			for (u32 i = 0; i + 1 < t.brick_first.size(); ++i)
				if (t.brick_first[i] > t.brick_first[i + 1])
					return "light transfer brick lists out of order";
			for (u32 p : t.brick_panels)
				if (p >= panels)
					return "light transfer brick names a panel past the end";
			u64 links = 0;
			for (u32 i = 0; i < t.PanelCount(); ++i)
			{
				const u8* at = t.links.data() + t.link_first[i];
				const u8* const end = t.links.data() + t.link_first[i + 1];
				u64 node = 0;
				for (bool first = true; at < end; first = false, ++links)
				{
					++at;
					u32 step = 0, shift = 0;
					bool more = true;
					for (; more && at < end && shift < 28; shift += 7, ++at)
					{
						step |= u32(*at & 0x7F) << shift;
						more = (*at & 0x80) != 0;
					}
					if (more || (!step && !first))
						return "light transfer links broken";
					node += step;
					if (node >= t.nodes)
						return "light transfer link names a node past the end";
				}
			}
			if (links != t.link_count)
				return "light transfer links disagree";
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
			if (c.elapsed() < int(sizeof(u64) + 4))
				return "no opening light";
			d.part[FILE_OPENINGS].trees_baked_at = c.r_u64();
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
			const u32 head = 2 * sizeof(u64) + sizeof(Fvector) + sizeof(Fbox) + 1;
			if (u64(count) * head > u64(c.elapsed()))
				return "tree light truncated";
			d.trees.resize(count);
			for (TreeLight& t : d.trees)
			{
				if (c.elapsed() < int(head))
					return "tree light truncated";
				t.key = c.r_u64();
				t.shape = c.r_u64();
				c.r(&t.origin, sizeof(Fvector));
				c.r(&t.box, sizeof(Fbox));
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
			if (u64(count) * (2 * sizeof(u64) + 4) > u64(c.elapsed()))
				return "tree models truncated";
			d.tree_models.resize(count);
			for (TreeModel& m : d.tree_models)
			{
				if (c.elapsed() < int(2 * sizeof(u64) + 4))
					return "tree models truncated";
				m.key = c.r_u64();
				m.shape = c.r_u64();
				const u32 n = c.r_u32();
				if (!n || u64(n) * (2 * sizeof(u16) + sizeof(Fvector)) + 4 > u64(c.elapsed()))
					return "tree models broken";
				m.sky.resize(n);
				c.r(m.sky.data(), n * u32(sizeof(u16)));
				m.positions.resize(n);
				c.r(m.positions.data(), n * u32(sizeof(Fvector)));
				m.normals.resize(n);
				c.r(m.normals.data(), n * u32(sizeof(u16)));
				const u32 kept = c.r_u32();
				if (kept > n || u64(kept) * sizeof(u32) > u64(c.elapsed()))
					return "tree models broken";
				m.vanilla.resize(kept);
				if (kept)
					c.r(m.vanilla.data(), kept * u32(sizeof(u32)));
				for (u32 i = 0; i < kept; ++i)
					if (m.vanilla[i] >= n || (i && m.vanilla[i] <= m.vanilla[i - 1]))
						return "tree models broken";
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

		LPCSTR read_cells(IReader& c, GeomCells& out)
		{
			if (c.elapsed() < 8)
				return "no cells";
			const float cell = c.r_float();
			const u32 count = c.r_u32();
			if (!(cell > 0.f) || u64(count) * (sizeof(Ivector3) + sizeof(u64)) > u64(c.elapsed()))
				return "cells truncated";
			out.cell = cell;
			out.list.resize(count);
			for (GeomCell& g : out.list)
			{
				c.r(&g.coord, sizeof(Ivector3));
				g.hash = c.r_u64();
			}
			return nullptr;
		}

		// One level of the tree shade: its blocks, then its entries' sky factors, sun forms and sun bytes.
		LPCSTR read_shade_level(IReader& c, xr_vector<ColourBlock>& blocks, xr_vector<u16>& sky, xr_vector<u8>& sun)
		{
			if (c.elapsed() < 4)
				return "tree shade truncated";
			const u32 count = c.r_u32();
			const u32 block_bytes = 3 * sizeof(s32) + COLOUR_AXES * sizeof(u64);
			if (u64(count) * block_bytes + 4 > u64(c.elapsed()))
				return "tree shade truncated";
			blocks.resize(count);
			u64 entries = 0;
			for (u32 i = 0; i < count; ++i)
			{
				ColourBlock& b = blocks[i];
				b.coord.x = c.r_s32();
				b.coord.y = c.r_s32();
				b.coord.z = c.r_s32();
				c.r(b.mask, sizeof(b.mask));
				for (u64 m : b.mask)
					entries += BitCount(m);
				if (i && !ColourBlockBefore(blocks[i - 1].coord, b.coord))
					return "tree shade blocks out of order";
			}
			if (c.r_u32() != entries || entries * (sizeof(u16) + 1) > u64(c.elapsed()))
				return "tree shade entries and blocks disagree";
			sky.resize(size_t(entries));
			sun.assign(size_t(entries) * SUN_HOURS, PackShadeSun(1.f));
			if (!entries)
				return nullptr;
			c.r(sky.data(), u32(entries * sizeof(u16)));
			xr_vector<u8> stored;
			stored.resize(size_t(entries));
			c.r(stored.data(), u32(entries));
			u64 bytes = 0;
			for (u8 how : stored)
			{
				if (how >= SHADE_SUN_FORMS)
					return "tree shade entry of an unknown form";
				bytes += how == SHADE_SUN_HOURS ? SUN_HOURS : how == SHADE_SUN_ONE ? 1 : 0;
			}
			if (bytes > u64(c.elapsed()))
				return "tree shade sun factors truncated";
			for (size_t i = 0; i < stored.size(); ++i)
			{
				u8* hours = &sun[i * SUN_HOURS];
				if (stored[i] == SHADE_SUN_HOURS)
					c.r(hours, SUN_HOURS);
				else if (stored[i] == SHADE_SUN_ONE)
					memset(hours, c.r_u8(), SUN_HOURS);
			}
			return nullptr;
		}

		LPCSTR read_shade(IReader& c, ShadeGrid& g)
		{
			if (c.elapsed() < 8)
				return "no tree shade";
			g.cell = c.r_float();
			if (!(g.cell > 0.f))
				return "tree shade truncated";
			if (LPCSTR error = read_shade_level(c, g.blocks, g.sky, g.sun))
				return error;
			return read_shade_level(c, g.fine_blocks, g.fine_sky, g.fine_sun);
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
				const Encoding& encoding = d.Scene().encoding;
				sgi_internal::parallel_for(n, 4096, [&](u32 i, u32)
				{
					TexelLight& t = m.texels[i];
					t.info = (words[i] & 0xFFFFu) | (u32(info_bytes[i]) << 16);
					memcpy(t.point, &points[size_t(i) * TEXEL_POINT_BYTES], 8);
					memcpy(&t.normal, &points[size_t(i) * TEXEL_POINT_BYTES + 8], 2);
					unpack_shape(encoding, shapes[rank[i]], HalfToFloat(u16(words[i] >> 16)), t.sun, t.info);
				});
			}
			return nullptr;
		}

	}

	bool Data::Load(u32 kind, IReader& r, LPCSTR source)
	{
		Clear(kind);
		IReader* chunk = nullptr;
		auto fail = [&](LPCSTR what)
		{
			if (chunk)
				chunk->close();
			Msg("! SGI: %s: %s", source, what);
			Clear(kind);
			return false;
		};

		if (!chunks_fit(r))
			return fail("truncated");
		r.rewind();
		chunk = r.open_chunk(CHUNK_HEADER);
		if (!chunk || chunk->elapsed() < 4)
			return fail("no header");
		const u32 version = chunk->r_u32();
		const u32 file_kind = chunk->elapsed() >= 4 ? chunk->r_u32() : u32(-1);
		chunk->close();
		chunk = nullptr;
		if (version != FORMAT_VERSION)
		{
			Msg("! SGI: %s has format version %u, this build reads %u; bake it again", source, version, FORMAT_VERSION);
			Clear(kind);
			return false;
		}
		string512 what;
		if (file_kind != kind)
		{
			xr_sprintf(what, "not a %s file (kind %u)", KIND_NAMES[kind], file_kind);
			return fail(what);
		}

		Provenance& P = part[kind == FILE_PATCH ? FILE_SCENE : kind];
		bool seen[CHUNK_IDS] = {};
		u32 id = 0;
		for (chunk = r.open_chunk_iterator(id); chunk; chunk = r.open_chunk_iterator(id, chunk))
		{
			id &= ~CFS_CompressMark;
			if (id == CHUNK_HEADER || id == CHUNK_FIT_RETIRED || id == CHUNK_LATTICE_TRIS_RETIRED ||
				id == CHUNK_TREE_CELLS_RETIRED)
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
			if (!(spec->kinds & (1u << kind)))
			{
				xr_sprintf(what, "%s in a %s file", spec->name, KIND_NAMES[kind]);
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
				Msg("! SGI: %s: %s; left out until it is baked again", source, what);
				continue;
			}
			LPCSTR error = nullptr;
			switch (id)
			{
			case CHUNK_IDENTITY: error = read_identity(*chunk, P); break;
			case CHUNK_ENCODING: error = read_encoding(*chunk, P); break;
			case CHUNK_BAKE_INFO: error = read_bake_info(*chunk, P); break;
			case CHUNK_LATTICE: error = read_lattice(*chunk, *this); break;
			case CHUNK_BOXES: error = read_boxes(*chunk, *this); break;
			case CHUNK_BRICKS: error = read_bricks(*chunk, *this); break;
			case CHUNK_VERTICES:
				error = seen[CHUNK_ENCODING] ? read_vertices(*chunk, *this) : "vertex list before the encoding";
				break;
			case CHUNK_TEXELS:
				error = seen[CHUNK_ENCODING] ? read_texels(*chunk, *this) : "texel list before the encoding";
				break;
			case CHUNK_COLLAPSED_MESH:
				error = seen[CHUNK_ENCODING] ? read_collapsed(*chunk, *this)
				                             : "collapsed chart mesh list before the encoding";
				break;
			case CHUNK_COLOUR_GRID: error = read_colour(*chunk, *this); break;
			case CHUNK_GEOM_CELLS: error = read_cells(*chunk, geometry); break;
			case CHUNK_SHADE: error = read_shade(*chunk, shade); break;
			case CHUNK_SHADE_INDOOR: error = read_shade(*chunk, shade_indoor); break;
			case CHUNK_COLOUR_ALBEDO: error = read_colour_albedo(*chunk, *this); break;
			case CHUNK_CANOPY: error = read_canopy(*chunk, *this); break;
			case CHUNK_OPENINGS: error = read_openings(*chunk, *this); break;
			case CHUNK_TRANSFER: error = read_transfer(*chunk, *this); break;
			case CHUNK_TREES: error = read_trees(*chunk, *this); break;
			case CHUNK_TREE_MODELS: error = read_tree_models(*chunk, *this); break;
			default: break;
			}
			if (error)
				return fail(error);
			if (id < CHUNK_IDS)
				seen[id] = true;
		}
		chunk = nullptr;
		for (const ChunkSpec& c : CHUNKS)
			if ((c.needed & (1u << kind)) && !seen[c.id])
			{
				xr_sprintf(what, "no %s", c.name);
				return fail(what);
			}
		if ((kind == FILE_SCENE || kind == FILE_PATCH) && !colour.albedo.empty() &&
		    colour.albedo.size() != colour.entries.size())
		{
			Msg("! SGI: %s: colour grid albedo for %u entries, the grid has %u; left out until it is baked again",
			    source, u32(colour.albedo.size()), u32(colour.entries.size()));
			colour.albedo.clear();
		}
		P.present = true;
		return true;
	}
}
