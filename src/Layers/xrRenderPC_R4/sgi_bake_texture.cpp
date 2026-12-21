#include "stdafx.h"
#include "sgi_bake_internal.h"

namespace sgi
{
	namespace
	{
		// A texture's albedo is read from the first level at most this large: its mips average the encoded values, which
		// darkens the linear mean of a small level.
		const u32 ALBEDO_MIP_SIZE = 1024;
		const u32 ALPHA_REF = 200; // def_aref in shaders/r3/common_defines.h, of 255

		// Alpha (0..255) of a DDS file's top mip; begin(width, height) runs once before texel(x, y, alpha) is called for
		// every texel. error is set when it returns false.
		template <typename Begin, typename Texel>
		bool decode_alpha(IReader* file, LPCSTR& error, Begin begin, Texel texel)
		{
			const u8* d = (const u8*)file->pointer();
			const size_t size = size_t(file->length());
			if (size < 128 || memcmp(d, "DDS ", 4))
			{
				error = "not a DDS file";
				return false;
			}
			u32 h, w, amask;
			memcpy(&h, d + 12, 4);
			memcpy(&w, d + 16, 4);
			memcpy(&amask, d + 104, 4);
			if (!w || !h || w > 16384 || h > 16384)
			{
				error = "bad size";
				return false;
			}
			size_t offset;
			const int format = DdsAlphaFormat(d, size, offset);
			if (!format)
			{
				error = "format without a supported alpha channel (BC1, BC2, BC3 or 32-bit)";
				return false;
			}

			auto set = [&](u32 x, u32 y, u32 alpha)
			{
				if (x < w && y < h)
					texel(x, y, alpha);
			};
			const u8* px = d + offset;
			if (format == 4)
			{
				if (offset + size_t(w) * h * 4 > size)
				{
					error = "truncated";
					return false;
				}
				begin(w, h);
				u32 shift = 0;
				while (!((amask >> shift) & 1))
					shift++;
				const u32 top = amask >> shift;
				for (u32 y = 0; y < h; ++y)
					for (u32 x = 0; x < w; ++x)
					{
						u32 v;
						memcpy(&v, px + (size_t(y) * w + x) * 4, 4);
						set(x, y, ((v & amask) >> shift) * 255 / top);
					}
			}
			else
			{
				const u32 bw = (w + 3) / 4, bh = (h + 3) / 4;
				const u32 block = format == 1 ? 8 : 16;
				if (offset + size_t(bw) * bh * block > size)
				{
					error = "truncated";
					return false;
				}
				begin(w, h);
				for (u32 by = 0; by < bh; ++by)
					for (u32 bx = 0; bx < bw; ++bx)
					{
						u32 alpha[16];
						DecodeAlphaBlock(format, px + (size_t(by) * bw + bx) * block, alpha);
						for (u32 t = 0; t < 16; ++t)
							set(bx * 4 + t % 4, by * 4 + t / 4, alpha[t]);
					}
			}
			return true;
		}

		// Mean linear luminance and colour of texels (0..255 channels), weighted by alpha when alpha-tested: the share
		// of the texels the test keeps. sRGB formats are decoded as the sampler does, then the value the
		// shader sees is linearised by COLOUR_GAMMA.
		struct AlbedoSum
		{
			bool alpha_tested;
			bool srgb;
			double sum = 0.0, weight = 0.0, rgb[3] = {0.0, 0.0, 0.0};

			float channel(float c) const { return TexelLinear(c, srgb); }
			void add(float r, float g, float b, u32 alpha)
			{
				const double w = alpha_tested ? double(alpha) / 255.0 : 1.0;
				const float cr = channel(r), cg = channel(g), cb = channel(b);
				sum += w * (.3f * cr + .59f * cg + .11f * cb);
				rgb[0] += w * cr;
				rgb[1] += w * cg;
				rgb[2] += w * cb;
				weight += w;
			}
			void reset() { sum = weight = rgb[0] = rgb[1] = rgb[2] = 0.0; }
			void result(float& albedo, Fvector& chroma) const
			{
				albedo = float(sum / weight);
				chroma = sum > 0.0 ? Fvector().set(float(rgb[0] / sum), float(rgb[1] / sum), float(rgb[2] / sum))
				                   : Fvector().set(1.f, 1.f, 1.f);
			}
		};
	}

	u32 AlbedoMip(u32 width, u32 height, u32 mips)
	{
		u32 level = 0;
		while (level + 1 < mips && _max(_max(width >> level, 1u), _max(height >> level, 1u)) > ALBEDO_MIP_SIZE)
			level++;
		return level;
	}

	bool AlbedoRgba8(const u8* texels, u32 width, u32 height, u32 pitch, bool alpha_tested, bool srgb, float& albedo,
	                 Fvector& chroma)
	{
		AlbedoSum acc{alpha_tested, srgb};
		for (u32 y = 0; y < height; ++y)
			for (u32 x = 0; x < width; ++x)
			{
				const u8* t = texels + size_t(y) * pitch + size_t(x) * 4;
				acc.add(t[0], t[1], t[2], t[3]);
			}
		if (acc.weight <= 0.0)
			return false;
		acc.result(albedo, chroma);
		return true;
	}

	bool AlphaReadable(IReader* file)
	{
		const u8* d = (const u8*)file->pointer();
		const size_t size = size_t(file->length());
		size_t offset;
		return size >= 128 && !memcmp(d, "DDS ", 4) && DdsAlphaFormat(d, size, offset);
	}

	namespace
	{
		const u32 DDS_LEVELS = 16;

		// A DDS file's levels from the top down to the first at most ALBEDO_MIP_SIZE on a side (top).
		struct DdsLevels
		{
			const u8* data = nullptr;
			int format = 0; // 1 BC1, 2 BC2, 3 BC3, 4 32-bit
			bool srgb = false;
			u32 masks[4] = {};
			u32 top = 0;
			size_t offset[DDS_LEVELS];
			u32 width[DDS_LEVELS], height[DDS_LEVELS];
		};

		bool dds_levels(IReader* file, DdsLevels& L, LPCSTR& error)
		{
			const u8* d = (const u8*)file->pointer();
			const size_t size = size_t(file->length());
			if (size < 128 || memcmp(d, "DDS ", 4))
			{
				error = "not a DDS file";
				return false;
			}
			u32 h, w, mips, pf_flags, fourcc, rgb_bits;
			memcpy(&h, d + 12, 4);
			memcpy(&w, d + 16, 4);
			memcpy(&mips, d + 28, 4);
			memcpy(&pf_flags, d + 80, 4);
			memcpy(&fourcc, d + 84, 4);
			memcpy(&rgb_bits, d + 88, 4);
			memcpy(L.masks, d + 92, 16);
			if (!w || !h || w > 16384 || h > 16384)
			{
				error = "bad size";
				return false;
			}
			const u32 DDPF_FOURCC = 0x4, DDPF_ALPHAPIXELS = 0x1;
			size_t offset = 128;
			L.data = d;
			L.format = 0;
			L.srgb = false;
			if (pf_flags & DDPF_FOURCC)
			{
				if (fourcc == MAKEFOURCC('D', 'X', 'T', '1'))
					L.format = 1;
				else if (fourcc == MAKEFOURCC('D', 'X', 'T', '2') || fourcc == MAKEFOURCC('D', 'X', 'T', '3'))
					L.format = 2;
				else if (fourcc == MAKEFOURCC('D', 'X', 'T', '4') || fourcc == MAKEFOURCC('D', 'X', 'T', '5'))
					L.format = 3;
				else if (fourcc == MAKEFOURCC('D', 'X', '1', '0') && size >= 148)
				{
					u32 dxgi;
					memcpy(&dxgi, d + 128, 4);
					offset = 148;
					if (dxgi == 71 || dxgi == 72)
						L.format = 1;
					else if (dxgi == 74 || dxgi == 75)
						L.format = 2;
					else if (dxgi == 77 || dxgi == 78)
						L.format = 3;
					L.srgb = dxgi == 72 || dxgi == 75 || dxgi == 78;
				}
			}
			else if (rgb_bits == 32 && L.masks[0] && L.masks[1] && L.masks[2])
				L.format = 4;
			if (!L.format)
			{
				error = "unsupported format (BC1, BC2, BC3 or 32-bit RGB)";
				return false;
			}
			if (!(pf_flags & DDPF_ALPHAPIXELS) && L.format == 4)
				L.masks[3] = 0;

			mips = clampr(mips, 1u, DDS_LEVELS);
			auto level_bytes = [&](u32 x, u32 y)
			{
				return L.format == 4 ? size_t(x) * y * 4
				                     : size_t((x + 3) / 4) * ((y + 3) / 4) * (L.format == 1 ? 8 : 16);
			};
			u32 levels = 0;
			for (u32 lw = w, lh = h; levels < mips; ++levels)
			{
				L.offset[levels] = offset;
				L.width[levels] = lw;
				L.height[levels] = lh;
				if (levels + 1 == mips || _max(lw, lh) <= ALBEDO_MIP_SIZE)
					break;
				offset += level_bytes(lw, lh);
				lw = _max(lw / 2, 1u);
				lh = _max(lh / 2, 1u);
			}
			if (offset + level_bytes(L.width[levels], L.height[levels]) > size)
			{
				error = "truncated";
				return false;
			}
			L.top = levels;
			return true;
		}

		// Calls texel(x, y, r, g, b, alpha) for every texel of level k, channels 0..255.
		template <typename Texel>
		void dds_texels(const DdsLevels& L, u32 k, Texel texel)
		{
			const u8* px = L.data + L.offset[k];
			const u32 lw = L.width[k], lh = L.height[k];
			if (L.format == 4)
			{
				auto channel = [](u32 v, u32 mask)
				{
					if (!mask)
						return 255.f;
					u32 shift = 0;
					while (!((mask >> shift) & 1))
						shift++;
					return float((v & mask) >> shift) * 255.f / float(mask >> shift);
				};
				for (size_t i = 0; i < size_t(lw) * lh; ++i)
				{
					u32 v;
					memcpy(&v, px + i * 4, 4);
					texel(u32(i % lw), u32(i / lw), channel(v, L.masks[0]), channel(v, L.masks[1]),
					      channel(v, L.masks[2]), u32(channel(v, L.masks[3])));
				}
				return;
			}
			const u32 bw = (lw + 3) / 4, bh = (lh + 3) / 4;
			const u32 block = L.format == 1 ? 8 : 16;
			for (u32 by = 0; by < bh; ++by)
				for (u32 bx = 0; bx < bw; ++bx)
				{
					const u8* b = px + (size_t(by) * bw + bx) * block;
					u32 alpha[16];
					float rgb[16][3];
					DecodeAlphaBlock(L.format, b, alpha);
					DecodeColourBlock(L.format, b, rgb);
					for (u32 t = 0; t < 16; ++t)
					{
						const u32 x = bx * 4 + t % 4, y = by * 4 + t / 4;
						if (x < lw && y < lh)
							texel(x, y, rgb[t][0], rgb[t][1], rgb[t][2], alpha[t]);
					}
				}
		}
	}

	bool TextureAlbedo(IReader* file, bool alpha_tested, float& albedo, Fvector& chroma, LPCSTR& error)
	{
		DdsLevels L;
		if (!dds_levels(file, L, error))
			return false;
		AlbedoSum acc{alpha_tested, L.srgb};
		// Some alpha-tested textures fade their alpha out in the small mips: larger levels until one keeps texels.
		for (int level = int(L.top); level >= 0; --level)
		{
			acc.reset();
			dds_texels(L, u32(level), [&](u32, u32, float r, float g, float b, u32 alpha) { acc.add(r, g, b, alpha); });
			if (acc.weight > 0.0)
				break;
		}
		if (acc.weight <= 0.0)
		{
			error = nullptr;
			return false;
		}
		acc.result(albedo, chroma);
		return true;
	}

	bool TextureRgba8(IReader* file, u32& width, u32& height, xr_vector<u8>& rgba, bool& srgb, LPCSTR& error)
	{
		DdsLevels L;
		if (!dds_levels(file, L, error))
			return false;
		width = L.width[L.top];
		height = L.height[L.top];
		srgb = L.srgb;
		rgba.assign(size_t(width) * height * 4, 0);
		dds_texels(L, L.top, [&](u32 x, u32 y, float r, float g, float b, u32 alpha)
		{
			u8* t = &rgba[(size_t(y) * width + x) * 4];
			t[0] = u8(clampr(r + .5f, 0.f, 255.f));
			t[1] = u8(clampr(g + .5f, 0.f, 255.f));
			t[2] = u8(clampr(b + .5f, 0.f, 255.f));
			t[3] = u8(_min(alpha, 255u));
		});
		return true;
	}

	float TexelLinear(float c, bool srgb)
	{
		c /= 255.f;
		const float shaded = !srgb ? c : c <= .04045f ? c / 12.92f : powf((c + .055f) / 1.055f, 2.4f);
		return powf(shaded, COLOUR_GAMMA);
	}

	// Bit mask of alpha >= ALPHA_REF.
	bool decode_alpha_mask(IReader* file, u32& width, u32& height, xr_vector<u32>& bits, LPCSTR& error)
	{
		return decode_alpha(file, error, [&](u32 w, u32 h)
		{
			width = w;
			height = h;
			bits.assign((size_t(w) * h + 31) / 32, 0);
		}, [&](u32 x, u32 y, u32 alpha)
		{
			if (alpha >= ALPHA_REF)
			{
				const size_t i = size_t(y) * width + x;
				bits[i >> 5] |= 1u << (i & 31);
			}
		});
	}

	bool decode_alpha_bytes(IReader* file, u32& width, u32& height, xr_vector<u8>& out, LPCSTR& error)
	{
		return decode_alpha(file, error, [&](u32 w, u32 h)
		{
			width = w;
			height = h;
			out.assign(size_t(w) * h, 0);
		}, [&](u32 x, u32 y, u32 alpha) { out[size_t(y) * width + x] = u8(alpha); });
	}
}
