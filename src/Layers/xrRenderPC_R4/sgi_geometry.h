#pragma once

#include "sgi_format.h"

#include <algorithm>

// The static geometry level.sgi's records are tied to: the level file's visuals over level.geom's buffers, and the
// fingerprints its vertex ranges, collapsed chart meshes and texel maps carry (sgi_format.h).
namespace sgi
{
	const float STATIC_UV_SCALE = 32.f / 32768.f; // unpack_tc_base in shaders/r3/common_functions.h

	struct GeomVB
	{
		const u8* data = nullptr;
		u32 count = 0;
		u32 stride = 0;
		int position = -1; // FLOAT3
		int normal = -1; // D3DCOLOR, bytes b, g, r the normal's z, y, x; byte 3 the vertex hemi
		int tc = -1; // TEXCOORD0
		int tc_type = -1;
		int tangent = -1; // D3DCOLOR; byte 3 the u fraction of static geometry's base UV
		int binormal = -1; // byte 3 the v fraction
		int lightmap_uv = -1; // TEXCOORD1, SHORT2 / 32768

		const u8* Vertex(u32 i) const { return data + size_t(i) * stride; }
	};

	struct GeomIB
	{
		const u16* data = nullptr;
		u32 count = 0;
	};

	// A static visual (MT_NORMAL, or MT_PROGRESSIVE at full detail): indices ibase .. ibase + icount - 1 of its index
	// buffer, relative to vertex vbase of its vertex buffer.
	struct GeomVisual
	{
		u32 index; // in the level file's visual list
		u32 shader;
		u32 vb;
		u32 vbase;
		u32 vcount;
		u32 ib;
		u32 ibase;
		u32 icount;
	};

	struct LevelGeometry
	{
		xr_vector<GeomVB> vbs;
		xr_vector<GeomIB> ibs;
		xr_vector<GeomVisual> visuals; // by index; visuals of other types or with broken references left out
		u32 visual_count = 0; // entries of the level file's visual list

		// Points into geom, which stays open while this is used. False with a "!" line when a buffer table is broken.
		bool Read(IReader* level, IReader* geom);
	};

	enum : u8
	{
		SHADER_SKIP, // not in the G-buffer or see-through: neither occluder nor sample source
		SHADER_OPAQUE,
		SHADER_AREF, // alpha-tested
	};

	// What the bake and the texel move take from a level shader. name: the hemi lightmap it samples, the third texture
	// of a lightmapped shader (lmap#N_2, the second being lmap#N_1) or the base texture of terrain (B_BmmD: the hemi in
	// its alpha, at the base UVs).
	struct ShaderMap
	{
		shared_str name; // empty: none
		bool base_uv = false;
		u8 cls = SHADER_SKIP; // drawn by the G-buffer pass (priority 0 and 1, not water, wallmark or strict back to front)
		bool no_samples = false; // a tree that moves in the wind: an occluder only
	};
	// Per entry of the level file's shader table, from the shaders created for the table (in its order, as
	// CRender::Shaders of the loaded level) and their blenders.
	xr_vector<ShaderMap> ShaderMaps(IReader* level, const xr_vector<ref_shader>& shaders);

	Fvector GeomNormal(const u8* d3dcolor);
	// The vertex's UV in a map of its shader, 0..1 over the map; false without that UV.
	bool MapUV(const GeomVB& vb, const u8* vertex, bool base_uv, Fvector2& uv);

	// Per entry of the level file's visual list; zero keys for what is not a GeomVisual.
	struct VisualKey
	{
		u64 vertices = 0; // its vertex positions and normals without the hemi byte; 0 without normals
		// Its triangles by their corners' positions and map UVs, whatever the vertex, index and triangle order and the
		// corner a triangle starts at; 0 when its shader samples no map it has UVs for.
		u64 surface = 0;
		Fbox bounds; // of its vertices

		VisualKey() { bounds.invalidate(); }
	};

	struct MapKey
	{
		shared_str name;
		bool base_uv = false;
		u64 key = 0; // the surface keys of the visuals sampling it, mixed and summed, so visual order does not count
		Fbox bounds; // of those visuals' vertices

		MapKey() { bounds.invalidate(); }
	};

	void LevelKeys(const LevelGeometry& g, const xr_vector<ShaderMap>& maps, xr_vector<VisualKey>& visuals,
	               xr_vector<MapKey>& keys);
	// Per entry of the level file's visual list: for a tree-type visual (MT_TREE_ST, MT_TREE_PM) whose vertices have
	// normals, the key of its placement (its vertices with their hemi bytes, its OGF_TREEDEF2 placement and vanilla hemi
	// scale and bias); 0 for the others. ranges (optional): per entry its vertex range, key 0 where keys has 0.
	struct TreeRange
	{
		u64 key = 0; // its vertices' positions and normals with their hemi bytes, and their count (TreeModel::key)
		// Its distinct vertex positions, quantised: the same for its model rebuilt (other vertex order, splits or
		// normals).
		u64 shape = 0;
		u32 vb = 0;
		u32 vbase = 0;
		u32 vcount = 0;
	};
	// places (optional): per entry where it stands.
	struct TreePlace
	{
		Fvector origin = {0.f, 0.f, 0.f}; // the transform's translation
		Fbox box; // its model's vertices placed
	};
	void TreeKeys(IReader* level, const LevelGeometry& g, xr_vector<u64>& keys, xr_vector<TreeRange>* ranges = nullptr,
	              xr_vector<TreePlace>* places = nullptr);
	const MapKey* FindMapKey(const xr_vector<MapKey>& keys, const shared_str& name);
	// Per cell of `cell` metres holding the centroid of any static triangle: the sum of those triangles' hashes (their
	// positions, the same whichever vertex a triangle starts at), so vertex, triangle and visual order do not count.
	void GeometryCells(const LevelGeometry& g, float cell, xr_vector<GeomCell>& out);

	// A place where the loaded level differs from what level.sgi was baked on.
	enum ChangeKind : u32
	{
		CHANGE_CELL, // a geometry cell in a baked box whose triangles differ from the bake's
		CHANGE_CELL_NEW, // one with triangles where the bake had none
		CHANGE_CELL_GONE, // one whose triangles are all gone
		CHANGE_RANGE, // a geometry cell with stored vertex-lit vertices no loaded vertex lies at
		CHANGE_VISUAL, // a geometry cell with loaded vertex-lit vertices no stored one gives light
		CHANGE_TREE_AT_SPOT, // a tree placement lit from another baked at its spot
		CHANGE_TREE_NEARBY, // one lit from the nearest baked within reach
		CHANGE_TREE_UNLIT, // one without a baked placement within reach
		CHANGE_KINDS
	};
	struct Change
	{
		Fbox box;
		u32 kind;
	};
	// Changes whose box centres lie in the same or neighbouring cells, transitively.
	struct ChangePlace
	{
		Fbox bounds; // of their boxes
		u32 count[CHANGE_KINDS] = {};
		u32 total = 0;
	};
	// The baked boxes of d in metres.
	xr_vector<Fbox> BakedBoxes(const Data& d);
	// The cells of now (GeometryCells at baked.cell) whose centre lies in boxes, against baked's: changed, new, gone.
	void DiffCells(const GeomCells& baked, const xr_vector<GeomCell>& now, const xr_vector<Fbox>& boxes,
	               xr_vector<Change>& out);
	// The places of changes over cells of `cell` metres, most changes first.
	void ClusterChanges(const xr_vector<Change>& changes, float cell, xr_vector<ChangePlace>& out);
	// The counts of a place as "3 cells of changed geometry, 1 vertex ranges".
	xr_string DescribeChanges(const u32 count[CHANGE_KINDS]);

	const u32 TEXEL_SUB = 4; // candidate points per lightmap texel side
	const float STRIP_AREA_MIN = 1e-3f; // texels^2: a smaller overlap of a triangle and a texel gets no strip point

	// A candidate point of a lightmap texel: on the triangle.
	struct TexelPoint
	{
		Fvector p;
		u32 tri;
	};
	// A lightmap texel with candidates (TexelCandidates).
	struct OutdoorTexel
	{
		u32 map;
		u32 texel; // y * width + x
		u32 first; // its candidates in TexelCandidates' points, in the order to test
		u32 count;
		u32 grid; // the first grid of them are sub-texel points, the next strip strip points, the rest collapsed points
		u32 strip;
	};
	// Triangles TexelCandidates looked at whose map UVs hold no sub-texel point and no strip of any texel.
	struct TexelMisses
	{
		u32 tris = 0;
		double area = 0.0; // their world area, m^2
		xr_vector<u64> texels; // map << 32 | texel under each one's UV centroid, sorted, unique
		u32 texels_unbaked = 0; // of those, texels no triangle gave a candidate
		u32 uv_outside = 0; // colour-map triangles with UVs outside the map, given no candidates
		u32 twins_dropped = 0; // triangles below their twin on the same texels (TEXEL_TWIN), given no candidates
	};

	enum TexelUse
	{
		TEXEL_USE,
		TEXEL_SKIP,
		// A triangle below its twin, on the same texels (TwinTexels; on a colour map always): the upper copy owns them.
		TEXEL_TWIN,
		TEXEL_UV_OUTSIDE, // a colour-map triangle with UVs outside the map
	};
	// Whether triangle p / uv and its twin q / quv (on the same points, as FindTwins pairs them) read the same texels:
	// every point's map UVs, in texels, within TWIN_UV_TEXELS of the twin's at that point.
	const float TWIN_UV_TEXELS = .5f;
	inline bool TwinTexels(const Fvector p[3], const Fvector2 uv[3], const Fvector q[3], const Fvector2 quv[3])
	{
		for (u32 k = 0; k < 3; ++k)
		{
			bool found = false;
			for (u32 j = 0; j < 3 && !found; ++j)
				found = p[k].similar(q[j], 2e-3f) && _abs(uv[k].x - quv[j].x) <= TWIN_UV_TEXELS &&
					_abs(uv[k].y - quv[j].y) <= TWIN_UV_TEXELS;
			if (!found)
				return false;
		}
		return true;
	}

	// The triangles TexelCandidates reads, in their order.
	class TexelSurface
	{
	public:
		virtual u32 Triangles() const = 0;
		// Triangle t: its map (into the sizes), its world points and its map UVs in texels.
		virtual TexelUse Triangle(u32 t, u32& map, Fvector p[3], Fvector2 uv[3]) const = 0;
		// Whether p, the point of triangle t at barycentrics b1, b2 of its points 1 and 2, may be a candidate.
		virtual bool Keep(u32 t, const Fvector& p, float b1, float b2) const = 0;
	};
	// Texels of the surface's triangles with any of their TEXEL_SUB^2 sub-texel points in a triangle's map UVs, each
	// point owned by the first such triangle, or overlapped by a triangle that holds none of the texel's sub-texel points
	// (a strip point: the centroid of the triangle's part of the texel, overlaps under STRIP_AREA_MIN left out). A
	// triangle whose whole UV area is under STRIP_AREA_MIN (a chart xrLC collapsed) gives its world centroid as a
	// collapsed point to each texel the bilinear filter reads at its UV centroid. Points Keep refuses are left out. A
	// texel's candidates are its sub-texel points ordered by distance to their centroid, then its strip points by
	// overlap, then its collapsed points by world area, largest first. Ordered by map, then texel. sizes: per map, width
	// and height.
	void TexelCandidates(const TexelSurface& surface, const xr_vector<std::pair<u32, u32>>& sizes,
	                     xr_vector<OutdoorTexel>& out, xr_vector<TexelPoint>& points, TexelMisses* misses);

	// The texels of pending take a neighbour's value, edge neighbours first, grown pass by pass; value(texel) is a handle
	// of the value a texel has, u32(-1) for none, take(texel, handle) gives a texel one. pending keeps those none reached.
	template <typename Value, typename Take>
	void FillTexels(u32 width, u32 height, xr_vector<u32>& pending, Value value, Take take)
	{
		static const int NEIGHBOURS[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
		xr_vector<std::pair<u32, u32>> found;
		for (;;)
		{
			found.clear();
			for (u32& texel : pending)
			{
				const int x = int(texel % width), y = int(texel / width);
				for (const int* d : NEIGHBOURS)
				{
					const int nx = x + d[0], ny = y + d[1];
					if (nx < 0 || ny < 0 || nx >= int(width) || ny >= int(height))
						continue;
					const u32 h = value(u32(ny) * width + u32(nx));
					if (h == u32(-1))
						continue;
					found.push_back({texel, h});
					texel = u32(-1);
					break;
				}
			}
			if (found.empty())
				break;
			for (const std::pair<u32, u32>& f : found)
				take(f.first, f.second);
			pending.erase(std::remove(pending.begin(), pending.end(), u32(-1)), pending.end());
		}
	}

	// Per triangle: the triangle on the same three points (to 1 mm) facing the other way, u32(-1) for none. point(t, k)
	// and normal(t) give a triangle's points and front normal, group(t) its class, < 0 for triangles that take none.
	template <typename Point, typename Normal, typename Group>
	void FindTwins(u32 tris, Point point, Normal normal, Group group, xr_vector<u32>& twin)
	{
		twin.assign(tris, u32(-1));
		// The triangle's points in millimetres, sorted.
		auto points = [&](u32 t, Ivector3 q[3])
		{
			for (u32 k = 0; k < 3; ++k)
			{
				const Fvector& v = point(t, k);
				q[k] = {iFloor(v.x * 1000.f + .5f), iFloor(v.y * 1000.f + .5f), iFloor(v.z * 1000.f + .5f)};
			}
			auto less = [](const Ivector3& a, const Ivector3& b)
			{
				return a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;
			};
			std::sort(q, q + 3, less);
		};
		struct Entry
		{
			u64 key;
			u32 tri;
		};
		xr_vector<Entry> entries;
		for (u32 t = 0; t < tris; ++t)
		{
			if (group(t) < 0)
				continue;
			Ivector3 q[3];
			points(t, q);
			u64 h = 1469598103934665603ull;
			for (const Ivector3& v : q)
				for (int c : {v.x, v.y, v.z})
					h = (h ^ u64(u32(c))) * 1099511628211ull;
			entries.push_back({h, t});
		}
		std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) { return a.key < b.key; });
		for (size_t i = 0; i < entries.size();)
		{
			size_t end = i + 1;
			while (end < entries.size() && entries[end].key == entries[i].key)
				end++;
			for (size_t a = i; a < end; ++a)
				for (size_t b = a + 1; b < end; ++b)
				{
					const u32 ta = entries[a].tri, tb = entries[b].tri;
					if (twin[ta] != u32(-1) || twin[tb] != u32(-1) || group(ta) != group(tb) ||
						normal(ta).dotproduct(normal(tb)) > -.99f)
						continue;
					Ivector3 qa[3], qb[3];
					points(ta, qa);
					points(tb, qb);
					bool same = true;
					for (u32 k = 0; k < 3; ++k)
						same = same && qa[k].x == qb[k].x && qa[k].y == qb[k].y && qa[k].z == qb[k].z;
					if (!same)
						continue;
					twin[ta] = tb;
					twin[tb] = ta;
				}
			i = end;
		}
	}
}
