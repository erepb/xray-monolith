#include "stdafx.h"
#include "blender_sgi.h"
#include "../../xrEngine/igame_persistent.h"
#include "../../xrEngine/environment.h"

#include "../xrRender/dxEnvironmentRender.h"

namespace
{
	// w, h: in pixels from the top left; the whole screen by default. z: the quad's depth.
	void sgi_fullscreen_quad(SGeometry* geom, u32& offset, float w = float(Device.dwWidth), float h = float(Device.dwHeight),
	                         float z = EPS_S)
	{
		const u32 C = color_rgba(0, 0, 0, 255);
		FVF::TL* pv = (FVF::TL*)RCache.Vertex.Lock(4, geom->vb_stride, offset);
		pv->set(0, h, z, 1.f, C, 0.f, 1.f); pv++;
		pv->set(0, 0, z, 1.f, C, 0.f, 0.f); pv++;
		pv->set(w, h, z, 1.f, C, 1.f, 1.f); pv++;
		pv->set(w, 0, z, 1.f, C, 1.f, 0.f); pv++;
		RCache.Vertex.Unlock(4, geom->vb_stride);
	}

	// t_sgi_depth must view the depth buffer HW currently has; it is recreated on resize.
	void sgi_bind_depth(ref_texture& view, ID3DBaseTexture*& viewed)
	{
		ID3DBaseTexture* depth = nullptr;
		HW.pBaseZB->GetResource(&depth);
		if (depth != viewed)
		{
			view->surface_set(depth);
			viewed = depth;
		}
		_RELEASE(depth);
	}

	// The sky cubemaps phase_combine binds for this frame, set before it runs.
	void sgi_bind_env(ref_texture& env0, ref_texture& env1)
	{
		CEnvDescriptorMixer& envdesc = *g_pGamePersistent->Environment().CurrentEnv;
		dxEnvDescriptorMixerRender& render = *(dxEnvDescriptorMixerRender*)(&*envdesc.m_pDescriptorMixer);
		ID3DBaseTexture* e0 = render.sky_r_textures_env[0].second->surface_get();
		ID3DBaseTexture* e1 = render.sky_r_textures_env[1].second->surface_get();
		env0->surface_set(e0);
		env1->surface_set(e1);
		_RELEASE(e0);
		_RELEASE(e1);
	}

	// env_color as phase_combine computes it.
	void sgi_env_color()
	{
		CEnvDescriptorMixer& envdesc = *g_pGamePersistent->Environment().CurrentEnv;
		const float scale = 2.f * ps_r2_sun_lumscale_hemi;
		RCache.set_c("sgi_env_color", (envdesc.hemi_color.x * 2 + EPS) * scale, (envdesc.hemi_color.y * 2 + EPS) * scale,
		             (envdesc.hemi_color.z * 2 + EPS) * scale, envdesc.weight);
	}
}

bool CRenderTarget::sgi_available() const
{
	return !RImplementation.o.dx10_msaa && s_sgi && t_sgi_depth && rt_sgi_indoor && rt_sgi_collapsed && rt_sgi_sky_up &&
		rt_sgi_half[0] && rt_sgi_half[1] && rt_sgi_half[2] && rt_sgi_half[3];
}

void CRenderTarget::sgi_create_targets()
{
	if (RImplementation.o.dx10_msaa || rt_sgi_indoor)
		return;
	const u32 w = Device.Real_Width, h = Device.Real_Height;
	rt_sgi_indoor.create(SGI_RT_INDOOR, w, h, D3DFMT_L8);
	rt_sgi_collapsed.create(SGI_RT_COLLAPSED, w, h, D3DFMT_A16B16G16R16F);
	rt_sgi_sky_up.create(SGI_RT_SKY_UP, 1, 1, D3DFMT_R32F);
	const u32 hw = (w + 1) / 2, hh = (h + 1) / 2;
	rt_sgi_half[0].create(SGI_RT_HALF0, hw, hh, D3DFMT_A16B16G16R16F);
	rt_sgi_half[1].create(SGI_RT_HALF1, hw, hh, D3DFMT_A16B16G16R16F);
	rt_sgi_half[2].create(SGI_RT_HALF2, hw, hh, D3DFMT_A16B16G16R16F);
	rt_sgi_half[3].create(SGI_RT_HALF3, hw, hh, D3DFMT_A32B32G32R32F);
}

void CRenderTarget::sgi_release_targets()
{
	rt_sgi_debug = nullptr;
	rt_sgi_indoor = nullptr;
	rt_sgi_collapsed = nullptr;
	rt_sgi_sky_up = nullptr;
	for (ref_rt& half : rt_sgi_half)
		half = nullptr;
}

void CRenderTarget::phase_sgi_mark(bool categories, bool vertex, bool texels, bool trees, bool details)
{
	PIX_EVENT(phase_sgi_mark);
	const FLOAT zero[4] = {0.f, 0.f, 0.f, 0.f};
	HW.pContext->ClearRenderTargetView(rt_sgi_indoor->pRT, zero);
	u_setrt(rt_sgi_indoor, nullptr, nullptr, HW.pBaseZB);
	RCache.set_CullMode(CULL_NONE);
	RCache.set_Z(FALSE);

	auto mark = [&](u32 ref, float value, u32 mask = SGI_STENCIL)
	{
		u32 offset = 0;
		sgi_fullscreen_quad(&*g_combine, offset);
		RCache.set_Element(s_sgi->E[SGI_E_MARK]);
		RCache.set_c("sgi_mark", value, 0.f, 0.f, 0.f);
		RCache.set_Stencil(TRUE, D3DCMP_EQUAL, ref, mask, SGI_STENCIL, D3DSTENCILOP_KEEP, D3DSTENCILOP_ZERO,
		                   D3DSTENCILOP_KEEP);
		RCache.set_Geometry(g_combine);
		RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
	};
	// Before the other marks, whose cleared pixels it would match.
	if (categories)
		mark(0x01, SGI_MARK_STATIC, 0x01 | SGI_STENCIL);
	mark(SGI_STENCIL_INDOOR, 1.f);
	// The HUD: a quad at SGI_HUD_DEPTH passes the depth test greater only on it. Before the 0.5 mark, which then skips
	// the HUD pixels this clears.
	RImplementation.rmNormal();
	auto mark_hud = [&](u32 ref, float value)
	{
		u32 offset = 0;
		sgi_fullscreen_quad(&*g_combine, offset, float(Device.dwWidth), float(Device.dwHeight), SGI_HUD_DEPTH);
		RCache.set_Element(s_sgi->E[SGI_E_MARK]);
		RCache.set_Z(TRUE);
		RCache.set_ZFunc(D3DCMP_GREATER);
		RCache.set_c("sgi_mark", value, 0.f, 0.f, 0.f);
		RCache.set_Stencil(TRUE, D3DCMP_EQUAL, ref, SGI_STENCIL, SGI_STENCIL, D3DSTENCILOP_KEEP, D3DSTENCILOP_ZERO,
		                   D3DSTENCILOP_KEEP);
		RCache.set_Geometry(g_combine);
		RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
	};
	mark_hud(0, SGI_MARK_HUD);
	mark_hud(SGI_STENCIL_DYNAMIC, SGI_MARK_HUD_DYNAMIC);
	RCache.set_ZFunc(D3DCMP_LESSEQUAL);
	RCache.set_Z(FALSE);
	mark(SGI_STENCIL_DYNAMIC, .5f);
	if (vertex)
		mark(SGI_STENCIL_VERTEX, SGI_MARK_VERTEX);
	if (texels)
		mark(SGI_STENCIL_TEXEL, SGI_MARK_TEXEL);
	if (trees && !categories)
		mark(SGI_STENCIL_TREE, SGI_MARK_TREE_BAKED);
	if (details && !categories)
		mark(SGI_STENCIL_GRASS, SGI_MARK_TREE_BAKED);
	if (categories)
	{
		mark(SGI_STENCIL_TREE, SGI_MARK_TREE);
		mark(SGI_STENCIL_LOD, SGI_MARK_LOD);
		mark(SGI_STENCIL_GRASS, SGI_MARK_GRASS);
		mark(SGI_STENCIL_OBJECT, SGI_MARK_OBJECT);
	}
	RCache.set_Stencil(FALSE);

	// The depth buffer is read, so it is not bound: the shader tests the depth itself.
	const xr_vector<CSgi::CollapsedDraw>& draws = RImplementation.sgi.CollapsedDraws();
	if (texels && ps_r__sgi_collapsed && !draws.empty())
	{
		u_setrt(rt_sgi_indoor, rt_sgi_collapsed, nullptr, nullptr);
		sgi_bind_depth(t_sgi_depth, m_sgi_depth_surface);
		RCache.set_xform_world(Fidentity);
		RCache.set_Element(s_sgi->E[SGI_E_MARK_TRIS]);
		RImplementation.sgi.SetPassConstants();
		// Back faces culled as the materials draw them: a two-sided surface's back is its twin's front, at the same depth.
		RCache.set_CullMode(CULL_CCW);
		const Fmatrix& P = Device.mProject;
		// View-z rounding of the two passes' float transforms, per metre of view z and of world position magnitude.
		const float rounding = 4.f / 16777216.f / _abs(P._43);
		RCache.set_c("sgi_mark", SGI_MARK_COLLAPSED, ps_r__sgi_collapsed_window,
		             rounding * Device.vCameraPosition.magnitude(), rounding);
		RCache.set_c("sgi_params", P._33, P._43, 0.f, 0.f);
		RCache.set_Geometry(RImplementation.sgi.CollapsedGeom()._get());
		for (const CSgi::CollapsedDraw& d : draws)
			RCache.Render(D3DPT_TRIANGLELIST, d.base, 0, d.vertices, d.first, d.tris);
		u_setrt(rt_sgi_indoor, nullptr, nullptr, nullptr);
	}
	RCache.set_Z(TRUE);
}

void CRenderTarget::sgi_draw(u32 element, float param, bool half)
{
	sgi_bind_depth(t_sgi_depth, m_sgi_depth_surface);
	sgi_bind_env(t_envmap_0, t_envmap_1);
	RCache.set_CullMode(CULL_NONE);
	RCache.set_Stencil(FALSE);

	u32 offset = 0;
	if (half)
		sgi_fullscreen_quad(&*g_combine, offset, float((Device.dwWidth + 1) / 2), float((Device.dwHeight + 1) / 2));
	else
		sgi_fullscreen_quad(&*g_combine, offset);
	RCache.set_Element(s_sgi->E[element]);
	const Fmatrix& P = Device.mProject;
	RCache.set_c("sgi_params", P._33, P._43, 0.f, param);
	sgi_env_color();
	RImplementation.sgi.SetPassConstants();
	RCache.set_Geometry(g_combine);
	RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
}

// Reads the G-buffer pass's depth buffer and hemi.
void CRenderTarget::phase_sgi_debug()
{
	PIX_EVENT(phase_sgi_debug);
	if (!rt_sgi_debug)
		rt_sgi_debug.create(SGI_RT_DEBUG, Device.dwWidth, Device.dwHeight, D3DFMT_A8R8G8B8);
	u_setrt(rt_sgi_debug, nullptr, nullptr, nullptr);
	sgi_draw(SGI_E_DEBUG, float(ps_r__sgi_debug));
}

// The lookups per 2x2 block, into rt_sgi_half with the screen's viewport; combine_1 gives every pixel one of them.
void CRenderTarget::phase_sgi()
{
	PIX_EVENT(phase_sgi);
	const u32 width = dwWidth, height = dwHeight; // phase_hdao sizes its dispatch from dwWidth / dwHeight
	u_setrt(rt_sgi_half[0], rt_sgi_half[1], rt_sgi_half[2], rt_sgi_half[3], nullptr);
	sgi_draw(SGI_E_LOOKUP, 0.f, true);
	m_sgi_ran = true;

	// sgi_sky_up for the hemi cubes of dynamic objects: one pixel; the viewport stays the screen's. All four slots: a
	// half target left bound beside it would make the binding invalid, for this pass and the ones after.
	u_setrt(rt_sgi_sky_up, nullptr, nullptr, nullptr, nullptr);
	u32 offset = 0;
	sgi_fullscreen_quad(&*g_combine, offset, 1.f, 1.f);
	RCache.set_Element(s_sgi->E[SGI_E_SKY_UP]);
	sgi_env_color();
	RCache.set_Geometry(g_combine);
	RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
	RImplementation.sgi.ReadSkyUp(rt_sgi_sky_up->pSurface);
	dwWidth = width;
	dwHeight = height;
}

void CRenderTarget::phase_sgi_skip()
{
	m_sgi_ran = false;
}

bool CRenderTarget::sgi_combine_depth_begin()
{
	if (!m_sgi_ran || !sgi_available())
		return false;
	ID3DBaseTexture* depth = nullptr;
	HW.pBaseZB->GetResource(&depth);
	if (depth != m_sgi_zb_read_surface)
	{
		_RELEASE(m_sgi_zb_read);
		D3D_DEPTH_STENCIL_VIEW_DESC desc;
		HW.pBaseZB->GetDesc(&desc);
		desc.Flags = D3D11_DSV_READ_ONLY_DEPTH | D3D11_DSV_READ_ONLY_STENCIL;
		if (FAILED(HW.pDevice->CreateDepthStencilView(depth, &desc, &m_sgi_zb_read)))
			m_sgi_zb_read = nullptr;
		m_sgi_zb_read_surface = depth;
	}
	_RELEASE(depth);
	if (!m_sgi_zb_read)
		return false;
	sgi_bind_depth(t_sgi_depth, m_sgi_depth_surface);
	u_setrt(rt_Generic_0, rt_Generic_1, rt_Heat, m_sgi_zb_read);
	return true;
}

void CRenderTarget::sgi_combine_depth_end()
{
	RCache.unbind_texture(&*t_sgi_depth);
	u_setrt(rt_Generic_0, rt_Generic_1, rt_Heat, HW.pBaseZB);
}

void CRenderTarget::sgi_combine_constants()
{
	const bool on = m_sgi_ran && sgi_available();
	RCache.set_c("sgi_frame", on ? 1.f : 0.f, 0.f, 0.f, 0.f);
	if (!on)
		return;
	const Fmatrix& P = Device.mProject;
	RCache.set_c("sgi_params", P._33, P._43, 0.f, RImplementation.sgi.AmbientCut());
	sgi_env_color();
	RImplementation.sgi.SetPassConstants();
}

void CRenderTarget::phase_sgi_debug_show()
{
	PIX_EVENT(phase_sgi_debug_show);
	u_setrt(Device.dwWidth, Device.dwHeight, HW.pBaseRT, nullptr, nullptr, HW.pBaseZB); // what phase_pp leaves bound
	RCache.set_CullMode(CULL_NONE);
	RCache.set_Stencil(FALSE);

	u32 offset = 0;
	sgi_fullscreen_quad(&*g_combine, offset);
	RCache.set_Element(s_sgi->E[SGI_E_DEBUG_SHOW]);
	RCache.set_Geometry(g_combine);
	RCache.Render(D3DPT_TRIANGLELIST, offset, 0, 4, 0, 2);
}
