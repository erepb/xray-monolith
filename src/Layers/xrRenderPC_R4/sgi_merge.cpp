#include "stdafx.h"
#include "sgi_format.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace sgi
{
	void BuildColourGrid(float cell, xr_vector<ColourCell>& cells, ColourGrid& out)
	{
		out.Clear();
		if (cells.empty())
			return;
		out.cell = cell;
		auto same = [](const Ivector3& a, const Ivector3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
		std::sort(cells.begin(), cells.end(),
		          [&](const ColourCell& a, const ColourCell& b)
		          {
			          const Ivector3 ba = ColourBlockOf(a.cell), bb = ColourBlockOf(b.cell);
			          if (!same(ba, bb))
				          return ColourBlockBefore(ba, bb);
			          if (a.axis != b.axis)
				          return a.axis < b.axis;
			          return ColourBit(a.cell) < ColourBit(b.cell);
		          });
		out.entries.reserve(cells.size());
		out.albedo.reserve(cells.size());
		bool albedo = false;
		for (const ColourCell& c : cells)
		{
			const Ivector3 b = ColourBlockOf(c.cell);
			if (out.blocks.empty() || !same(out.blocks.back().coord, b))
			{
				ColourBlock nb;
				nb.coord = b;
				for (u64& m : nb.mask)
					m = 0;
				out.blocks.push_back(nb);
			}
			u64& mask = out.blocks.back().mask[c.axis];
			const u64 bit = u64(1) << ColourBit(c.cell);
			R_ASSERT(!(mask & bit));
			mask |= bit;
			out.entries.push_back(c.entry);
			out.albedo.push_back(c.albedo);
			albedo = albedo || c.albedo;
		}
		if (!albedo)
			out.albedo.clear();
	}

	void ColourCells(const ColourGrid& g, xr_vector<ColourCell>& out)
	{
		out.clear();
		out.reserve(g.entries.size());
		const int D = int(COLOUR_BLOCK_DIM);
		u32 e = 0;
		for (const ColourBlock& b : g.blocks)
			for (u32 a = 0; a < COLOUR_AXES; ++a)
				for (u32 bit = 0; bit < 64; ++bit)
					if (b.mask[a] & (u64(1) << bit))
					{
						ColourCell c;
						c.cell = {b.coord.x * D + int(bit % COLOUR_BLOCK_DIM),
						          b.coord.y * D + int((bit / COLOUR_BLOCK_DIM) % COLOUR_BLOCK_DIM),
						          b.coord.z * D + int(bit / (COLOUR_BLOCK_DIM * COLOUR_BLOCK_DIM))};
						c.axis = a;
						c.albedo = e < g.albedo.size() ? g.albedo[e] : 0;
						c.entry = g.entries[e++];
						out.push_back(c);
					}
	}

	BoxSet::BoxSet(const xr_vector<BrickRange>& r, float spacing) : ranges(r)
	{
		const float B = float(BRICK_DIM) * spacing;
		for (const BrickRange& b : ranges)
		{
			Fbox w;
			w.set(float(b.lo.x) * B, float(b.lo.y) * B, float(b.lo.z) * B, float(b.hi.x + 1) * B, float(b.hi.y + 1) * B,
			      float(b.hi.z + 1) * B);
			world.push_back(w);
		}
	}

	bool BoxSet::Point(const Fvector& p) const
	{
		for (const Fbox& b : world)
			if (b.contains(p))
				return true;
		return false;
	}

	bool BoxSet::Brick(const Ivector3& c) const
	{
		for (const BrickRange& r : ranges)
			if (r.Contains(c))
				return true;
		return false;
	}

	u32 MeshGroupEnd(const xr_vector<CollapsedMesh>& list, u32 first)
	{
		u32 end = first + 1;
		while (end < list.size() && list[end].key == list[first].key && list[end].visual == list[first].visual)
			end++;
		return end;
	}

	Fvector MeshGroupCentre(const xr_vector<CollapsedMesh>& list, u32 first, u32 end)
	{
		Fbox b;
		b.invalidate();
		for (u32 i = first; i < end; ++i)
			for (const Fvector& p : list[i].positions)
				b.modify(p);
		Fvector c;
		if (b.is_valid())
			b.getcenter(c);
		else
			c.set(flt_max, flt_max, flt_max);
		return c;
	}

	namespace
	{
		u64 cell_axis_key(const Ivector3& c, u32 axis)
		{
			return (u64(u32(c.x) & 0xFFFFF) << 44) | (u64(u32(c.y) & 0xFFFFF) << 24) | (u64(u32(c.z) & 0xFFFFF) << 4) |
				u64(axis);
		}
	}

	void Merge(Data& d, Data& o, const xr_vector<BrickRange>& boxes)
	{
		if (!(d.spacing > 0.f))
			d.spacing = o.spacing;
		const BoxSet in(boxes, o.spacing);
		auto in_boxes = [&](const Fvector& p) { return in.Point(p); };
		auto brick_in = [&](const Ivector3& c) { return in.Brick(c); };
		auto cell_in = [&](const Ivector3& c, float cell) { return in.Cell(c, cell); };

		Transfer& T = d.transfer;
		const bool lattice_transfer =
			T.PanelCount() && T.brick_first.size() == d.bricks.size() + 1 && T.sample_panel.size() == d.SampleCount();

		// Bricks.
		{
			xr_vector<u32> sample_first(d.bricks.size() + 1, 0);
			for (u32 b = 0; b < d.bricks.size(); ++b)
				sample_first[b + 1] = sample_first[b] + u32(d.bricks[b].samples.size());
			xr_vector<Brick> bricks;
			xr_vector<u32> from; // per merged brick: its index in d's, u32(-1) for o's
			bricks.reserve(d.bricks.size() + o.bricks.size());
			for (u32 b = 0; b < d.bricks.size(); ++b)
				if (!brick_in(d.bricks[b].coord))
				{
					bricks.push_back(std::move(d.bricks[b]));
					from.push_back(b);
				}
			for (Brick& b : o.bricks)
				if (brick_in(b.coord))
				{
					bricks.push_back(std::move(b));
					from.push_back(u32(-1));
				}
			if (lattice_transfer)
			{
				xr_vector<u32> brick_first, brick_panels;
				xr_vector<u8> sample_panel;
				brick_first.reserve(bricks.size() + 1);
				for (u32 i = 0; i < bricks.size(); ++i)
				{
					brick_first.push_back(u32(brick_panels.size()));
					const u32 b = from[i];
					if (b == u32(-1))
					{
						sample_panel.insert(sample_panel.end(), bricks[i].samples.size(), TRANSFER_NONE);
						continue;
					}
					brick_panels.insert(brick_panels.end(), T.brick_panels.begin() + T.brick_first[b],
					                    T.brick_panels.begin() + T.brick_first[b + 1]);
					sample_panel.insert(sample_panel.end(), T.sample_panel.begin() + sample_first[b],
					                    T.sample_panel.begin() + sample_first[b + 1]);
				}
				brick_first.push_back(u32(brick_panels.size()));
				T.brick_first.swap(brick_first);
				T.brick_panels.swap(brick_panels);
				T.sample_panel.swap(sample_panel);
			}
			d.bricks.swap(bricks);
			if (lattice_transfer)
				T.samples = u32(d.SampleCount());
		}

		// Vertex ranges.
		{
			std::unordered_map<u64, u32> mine_of; // vb << 32 | base -> d.vertices
			for (u32 i = 0; i < d.vertices.size(); ++i)
				mine_of.emplace((u64(d.vertices[i].vb) << 32) | d.vertices[i].base, i);
			xr_vector<u8> dropped(d.vertices.size(), 0);
			xr_vector<VertexRange> added;
			for (VertexRange& r : o.vertices)
			{
				if (r.points.size() != r.lights.size())
					continue;
				const auto it = mine_of.find((u64(r.vb) << 32) | r.base);
				VertexRange* mine = it != mine_of.end() ? &d.vertices[it->second] : nullptr;
				if (!r.outdoor)
				{
					Fvector c;
					r.bounds.getcenter(c);
					if (!in_boxes(c))
						continue;
					if (mine)
						dropped[it->second] = 1;
					added.push_back(std::move(r));
					continue;
				}
				if (mine && mine->outdoor && mine->lights.size() == r.lights.size())
				{
					for (u32 i = 0; i < r.lights.size(); ++i)
						if (in_boxes(UnpackPoint(r.bounds, r.points[i].point)))
							mine->lights[i] = r.lights[i];
					continue;
				}
				bool any = false;
				for (u32 i = 0; i < r.points.size() && !any; ++i)
					any = in_boxes(UnpackPoint(r.bounds, r.points[i].point));
				if (!any)
					continue;
				if (mine)
					dropped[it->second] = 1;
				added.push_back(std::move(r));
			}
			xr_vector<VertexRange> ranges;
			ranges.reserve(d.vertices.size() + added.size());
			for (u32 i = 0; i < d.vertices.size(); ++i)
				if (!dropped[i])
					ranges.push_back(std::move(d.vertices[i]));
			for (VertexRange& r : added)
				ranges.push_back(std::move(r));
			d.vertices.swap(ranges);
		}

		// Texels.
		for (TexelMap& m : d.texels)
		{
			auto inside = [&](const TexelLight& t) { return in_boxes(UnpackPoint(m.bounds, t.point)); };
			m.texels.erase(std::remove_if(m.texels.begin(), m.texels.end(), inside), m.texels.end());
		}
		for (TexelMap& m : o.texels)
		{
			TexelMap* mine = nullptr;
			for (TexelMap& k : d.texels)
				if (k.name == m.name)
					mine = &k;
			if (mine && (mine->width != m.width || mine->height != m.height))
				continue;
			xr_vector<TexelLight> taken;
			for (TexelLight& t : m.texels)
			{
				const Fvector p = UnpackPoint(m.bounds, t.point);
				if (!in_boxes(p))
					continue;
				if (mine)
					PackPoint(mine->bounds, p, t.point);
				taken.push_back(t);
			}
			if (taken.empty())
				continue;
			if (!mine)
			{
				m.texels.swap(taken);
				d.texels.push_back(std::move(m));
				continue;
			}
			xr_vector<TexelLight> merged;
			merged.reserve(mine->texels.size() + taken.size());
			u32 i = 0, j = 0;
			while (i < mine->texels.size() || j < taken.size())
			{
				if (j == taken.size() || (i < mine->texels.size() && mine->texels[i].texel < taken[j].texel))
					merged.push_back(mine->texels[i++]);
				else
				{
					if (i < mine->texels.size() && mine->texels[i].texel == taken[j].texel)
						i++;
					merged.push_back(taken[j++]);
				}
			}
			mine->texels.swap(merged);
		}
		auto no_texels = [](const TexelMap& m) { return m.texels.empty(); };
		d.texels.erase(std::remove_if(d.texels.begin(), d.texels.end(), no_texels), d.texels.end());

		// Collapsed chart meshes.
		{
			xr_vector<CollapsedMesh> taken;
			std::unordered_set<u32> visuals;
			for (u32 first = 0; first < o.collapsed.size();)
			{
				const u32 end = MeshGroupEnd(o.collapsed, first);
				if (o.collapsed[first].visual != u32(-1) && in_boxes(MeshGroupCentre(o.collapsed, first, end)))
				{
					visuals.insert(o.collapsed[first].visual);
					for (u32 i = first; i < end; ++i)
						taken.push_back(std::move(o.collapsed[i]));
				}
				first = end;
			}
			xr_vector<CollapsedMesh> meshes;
			meshes.reserve(d.collapsed.size() + taken.size());
			for (u32 first = 0; first < d.collapsed.size();)
			{
				const u32 end = MeshGroupEnd(d.collapsed, first);
				const u32 visual = d.collapsed[first].visual;
				const bool replaced = (visual != u32(-1) && visuals.count(visual)) ||
					in_boxes(MeshGroupCentre(d.collapsed, first, end));
				if (!replaced)
					for (u32 i = first; i < end; ++i)
						meshes.push_back(std::move(d.collapsed[i]));
				first = end;
			}
			for (CollapsedMesh& m : taken)
				meshes.push_back(std::move(m));
			std::stable_sort(meshes.begin(), meshes.end(),
			                 [](const CollapsedMesh& a, const CollapsedMesh& b) { return a.visual < b.visual; });
			d.collapsed.swap(meshes);
		}

		// Colour grid; the transfer's outdoor pieces stay with their entry's cell and axis.
		if (o.colour.cell > 0.f && (d.colour.cell == o.colour.cell || d.colour.entries.empty()))
		{
			const float cell = o.colour.cell;
			const u32 old_count = u32(d.colour.entries.size());
			xr_vector<ColourCell> mine, theirs, merged;
			ColourCells(d.colour, mine);
			ColourCells(o.colour, theirs);
			std::unordered_map<u64, u32> old_of; // cell and axis -> d's entry
			for (u32 e = 0; e < mine.size(); ++e)
				old_of.emplace(cell_axis_key(mine[e].cell, mine[e].axis), e);
			for (const ColourCell& c : theirs)
			{
				if (!cell_in(c.cell, cell))
					continue;
				const auto it = old_of.find(cell_axis_key(c.cell, c.axis));
				if (it != old_of.end())
					mine[it->second] = c;
				else
					mine.push_back(c);
			}
			BuildColourGrid(cell, mine, d.colour);
			if (T.outdoor_count && T.outdoor_entries == old_count && T.entry_first.size() == old_count + 1)
			{
				ColourCells(d.colour, merged);
				xr_vector<u32> entry_first(merged.size() + 1, 0);
				u32 at = 0;
				bool ordered = true;
				for (u32 j = 0; j < merged.size(); ++j)
				{
					const auto it = old_of.find(cell_axis_key(merged[j].cell, merged[j].axis));
					if (it != old_of.end())
					{
						ordered = ordered && T.entry_first[it->second] == at;
						at = T.entry_first[it->second + 1];
					}
					entry_first[j] = it != old_of.end() ? T.entry_first[it->second] : at;
				}
				entry_first[merged.size()] = at;
				if (ordered && at == T.entry_first[old_count])
				{
					T.entry_first.swap(entry_first);
					T.outdoor_entries = u32(merged.size());
				}
			}
		}

		// Geometry cells.
		if (o.geometry.cell > 0.f && d.geometry.cell == o.geometry.cell)
		{
			const float cell = o.geometry.cell;
			xr_vector<GeomCell> cells;
			for (const GeomCell& c : d.geometry.list)
				if (!cell_in(c.coord, cell))
					cells.push_back(c);
			for (const GeomCell& c : o.geometry.list)
				if (cell_in(c.coord, cell))
					cells.push_back(c);
			std::sort(cells.begin(), cells.end(), [](const GeomCell& a, const GeomCell& b)
			{
				if (a.coord.z != b.coord.z)
					return a.coord.z < b.coord.z;
				if (a.coord.y != b.coord.y)
					return a.coord.y < b.coord.y;
				return a.coord.x < b.coord.x;
			});
			d.geometry.cell = cell;
			d.geometry.list.swap(cells);
		}

		// Boxes: d's inside the merged ones go.
		{
			xr_vector<BrickRange> ranges;
			for (const BrickRange& b : d.boxes)
			{
				bool inside = false;
				for (const BrickRange& k : boxes)
					inside = inside || (k.Contains(b.lo) && k.Contains(b.hi));
				if (!inside)
					ranges.push_back(b);
			}
			for (const BrickRange& b : boxes)
			{
				bool inside = false;
				for (const BrickRange& k : ranges)
					inside = inside || (k.Contains(b.lo) && k.Contains(b.hi));
				if (!inside)
					ranges.push_back(b);
			}
			d.boxes.swap(ranges);
		}
		o.Clear(FILE_SCENE);
	}
}
