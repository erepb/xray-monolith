#pragma once

#include <cstdint>

namespace sgi
{
	// The baker's ray tree over a triangle list (tinybvh, 4-wide layout). Its translation unit is built without the
	// precompiled header and the engine's headers.
	class RayTree
	{
	public:
		struct Hit
		{
			uint32_t tri; // index into the triangle list given to Build
			float t;
			float u, v; // barycentric weights of the triangle's second and third vertex
		};

		RayTree();
		~RayTree();
		RayTree(const RayTree&) = delete;
		RayTree& operator=(const RayTree&) = delete;

		// xyz: 3 floats per vertex; indices: 3 per triangle. Neither is read after the call.
		void Build(const float* xyz, uint32_t vertices, const uint32_t* indices, uint32_t triangles);
		// The nearest triangle ahead of the origin and closer than range along a unit direction.
		bool Nearest(const float* origin, const float* dir, float range, Hit& hit) const;
		uint64_t Bytes() const;
		// The instruction set tinybvh's kernels were compiled for.
		static const char* Kernels();

		// tinybvh ends the process on an error it cannot recover from; the handler gets its message first.
		static void SetFatalHandler(void (*handler)(const char* message));

	private:
		struct Impl;
		Impl* m;
	};
}
