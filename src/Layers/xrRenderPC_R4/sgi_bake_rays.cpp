// Built without the precompiled header: tinybvh and the standard library only.
#define TINYBVH_IMPLEMENTATION
#include "../../3rd party/tinybvh/tiny_bvh.h"

#include "sgi_bake_rays.h"

#include <vector>

namespace sgi
{
	struct RayTree::Impl
	{
		tinybvh::BVH4_CPU bvh;
	};

	RayTree::RayTree() : m(new Impl) {}

	RayTree::~RayTree() { delete m; }

	void RayTree::Build(const float* xyz, uint32_t vertices, const uint32_t* indices, uint32_t triangles)
	{
		std::vector<tinybvh::bvhvec4> verts(vertices);
		for (uint32_t i = 0; i < vertices; ++i)
			verts[i] = tinybvh::bvhvec4(xyz[size_t(i) * 3], xyz[size_t(i) * 3 + 1], xyz[size_t(i) * 3 + 2], 0.f);
		// The layout keeps its own triangle data; without the intermediate trees nothing refers to the input.
		m->bvh.settings.discardIntermediates = true;
		m->bvh.settings.enableThreading = false;
		m->bvh.Build(tinybvh::bvhvec4slice(verts.data(), vertices), indices, triangles);
		tinybvh::tinybvh_shutdown_builtin_pool();
	}

	bool RayTree::Nearest(const float* origin, const float* dir, float range, Hit& hit) const
	{
		tinybvh::Ray ray(tinybvh::bvhvec3(origin[0], origin[1], origin[2]), tinybvh::bvhvec3(dir[0], dir[1], dir[2]), range);
		m->bvh.Intersect(ray);
		if (!(ray.hit.t < range))
			return false;
		hit.tri = ray.hit.prim;
		hit.t = ray.hit.t;
		hit.u = ray.hit.u;
		hit.v = ray.hit.v;
		return true;
	}

	uint64_t RayTree::Bytes() const
	{
		return uint64_t(m->bvh.allocatedBlocks) * 64;
	}

	const char* RayTree::Kernels()
	{
#if defined BVH_USEAVX2
		return "AVX2";
#elif defined BVH_USEAVX
		return "AVX";
#else
		return "SSE4.2";
#endif
	}

	void RayTree::SetFatalHandler(void (*handler)(const char* message))
	{
		tinybvh::tinybvh_set_fatal_error_handler(handler);
	}
}
