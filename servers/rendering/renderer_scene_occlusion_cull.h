/**************************************************************************/
/*  renderer_scene_occlusion_cull.h                                       */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#pragma once

#include "core/io/image.h"
#include "core/math/projection.h"
#include "core/math/simd_config.h"
#include "core/templates/local_vector.h"
#include "servers/rendering/rendering_server_enums.h"

#include <cfloat> // FLT_MIN, FLT_MAX
#include <cstring> // memcpy

class RendererSceneOcclusionCull {
protected:
	static RendererSceneOcclusionCull *singleton;

public:
	class HZBuffer {
	protected:
		LocalVector<float> data;
		LocalVector<Size2i> sizes;
		LocalVector<float *> mips;

		RID debug_texture;
		Ref<Image> debug_image;
		PackedByteArray debug_data;
		float debug_tex_range = 0.0f;

		// Lowest depth of the whole buffer. Everything that's nearer is visible.
		float nearest_depth = 0.0f;
		// Set when the whole buffer has this depth.
		float uniform_depth = -1.0f;

		uint64_t occlusion_frame = 0;
		Size2i occlusion_buffer_size;

#ifdef MATH_SSE2
		// Projects the corners of the bounds, 4 at a time.
		static _FORCE_INLINE_ void _project_corners(const float p_bounds[6], const Transform3D &p_cam_inv_transform, const Projection &p_cam_projection, bool p_is_orthogonal, float &r_min_depth, Vector2 &r_rect_min, Vector2 &r_rect_max) {
#define SIMD_TRANSFORM(m_x_factor, m_y_factor, m_z_factor, m_offset, m_x, m_y, m_z) \
	_mm_add_ps(_mm_add_ps(_mm_add_ps(_mm_mul_ps(_mm_set1_ps(m_x_factor), m_x), _mm_mul_ps(_mm_set1_ps(m_y_factor), m_y)), _mm_mul_ps(_mm_set1_ps(m_z_factor), m_z)), _mm_set1_ps(m_offset))

			const __m128 sign = _mm_set1_ps(-0.0f);
			const __m128 half = _mm_set1_ps(0.5f);
			const __m128 corners_y = _mm_setr_ps(p_bounds[4], p_bounds[4], p_bounds[1], p_bounds[1]);
			const __m128 corners_z = _mm_setr_ps(p_bounds[5], p_bounds[2], p_bounds[5], p_bounds[2]);
			const Vector3 *rows = p_cam_inv_transform.basis.rows;
			const Vector3 &origin = p_cam_inv_transform.origin;
			const Vector4 *columns = p_cam_projection.columns;

			__m128 min_x = _mm_set1_ps(r_rect_min.x);
			__m128 min_y = _mm_set1_ps(r_rect_min.y);
			__m128 max_x = _mm_set1_ps(r_rect_max.x);
			__m128 max_y = _mm_set1_ps(r_rect_max.y);
			__m128 min_depth = _mm_set1_ps(r_min_depth);
			int behind_camera = 0;

			for (int i = 0; i < 2; i++) {
				const __m128 corners_x = _mm_set1_ps(p_bounds[i == 0 ? 3 : 0]);
				const __m128 view_x = SIMD_TRANSFORM(rows[0].x, rows[0].y, rows[0].z, origin.x, corners_x, corners_y, corners_z);
				const __m128 view_y = SIMD_TRANSFORM(rows[1].x, rows[1].y, rows[1].z, origin.y, corners_x, corners_y, corners_z);
				const __m128 view_z = SIMD_TRANSFORM(rows[2].x, rows[2].y, rows[2].z, origin.z, corners_x, corners_y, corners_z);

				const __m128 depth = _mm_xor_ps(view_z, sign);
				min_depth = _mm_min_ps(min_depth, depth);
				behind_camera |= _mm_movemask_ps(_mm_cmplt_ps(depth, _mm_setzero_ps()));

				const __m128 projected_x = SIMD_TRANSFORM(columns[0].x, columns[1].x, columns[2].x, columns[3].x, view_x, view_y, view_z);
				const __m128 projected_y = SIMD_TRANSFORM(columns[0].y, columns[1].y, columns[2].y, columns[3].y, view_x, view_y, view_z);
				const __m128 projected_w = SIMD_TRANSFORM(columns[0].w, columns[1].w, columns[2].w, columns[3].w, view_x, view_y, view_z);
				const __m128 normalized_x = _mm_add_ps(_mm_mul_ps(_mm_div_ps(projected_x, projected_w), half), half);
				const __m128 normalized_y = _mm_add_ps(_mm_mul_ps(_mm_div_ps(projected_y, projected_w), half), half);
				min_x = _mm_min_ps(min_x, normalized_x);
				min_y = _mm_min_ps(min_y, normalized_y);
				max_x = _mm_max_ps(max_x, normalized_x);
				max_y = _mm_max_ps(max_y, normalized_y);
			}
#undef SIMD_TRANSFORM

			// When using an orthogonal camera, the closest point of an AABB to the camera is guaranteed to be a corner.
			if (p_is_orthogonal) {
				min_depth = _mm_min_ps(min_depth, _mm_movehl_ps(min_depth, min_depth));
				r_min_depth = _mm_cvtss_f32(_mm_min_ss(min_depth, _mm_shuffle_ps(min_depth, min_depth, 1)));
			}

			if (behind_camera) {
				r_rect_min = Vector2(0.0f, 0.0f);
				r_rect_max = Vector2(1.0f, 1.0f);
				return;
			}

			__m128 min = _mm_min_ps(_mm_unpacklo_ps(min_x, min_y), _mm_unpackhi_ps(min_x, min_y));
			__m128 max = _mm_max_ps(_mm_unpacklo_ps(max_x, max_y), _mm_unpackhi_ps(max_x, max_y));
			min = _mm_min_ps(min, _mm_movehl_ps(min, min));
			max = _mm_max_ps(max, _mm_movehl_ps(max, max));
			_mm_storel_pi(reinterpret_cast<__m64 *>(&r_rect_min), min);
			_mm_storel_pi(reinterpret_cast<__m64 *>(&r_rect_max), max);
		}
#endif // MATH_SSE2

		_FORCE_INLINE_ bool _is_occluded(const real_t p_bounds[6], const Vector3 &p_cam_position, const Transform3D &p_cam_inv_transform, const Projection &p_cam_projection, real_t p_near, bool p_is_orthogonal) const {
			if (is_empty()) {
				return false;
			}

			Vector3 closest_point(
					CLAMP(p_cam_position.x, p_bounds[0], p_bounds[3]),
					CLAMP(p_cam_position.y, p_bounds[1], p_bounds[4]),
					CLAMP(p_cam_position.z, p_bounds[2], p_bounds[5]));

			if (closest_point == p_cam_position) {
				return false;
			}

			Vector3 closest_point_view = p_cam_inv_transform.xform(closest_point);
			if (closest_point_view.z > -p_near) {
				return false;
			}

			// Force distance calculation to use double precision to avoid floating-point overflow for distant objects.
			closest_point = closest_point - p_cam_position;
			float min_depth = Math::sqrt((double)closest_point.x * (double)closest_point.x + (double)closest_point.y * (double)closest_point.y + (double)closest_point.z * (double)closest_point.z);

			if (nearest_depth > min_depth) {
				return false;
			}

			Vector2 rect_min = Vector2(FLT_MAX, FLT_MAX);
			Vector2 rect_max = Vector2(FLT_MIN, FLT_MIN);

#ifdef MATH_SSE2
			_project_corners(p_bounds, p_cam_inv_transform, p_cam_projection, p_is_orthogonal, min_depth, rect_min, rect_max);
#else
			for (int j = 0; j < 8; j++) {
				// Bitmask to cycle through the corners of the AABB.
				Vector3 corner = Vector3(
						j & 4 ? p_bounds[0] : p_bounds[3],
						j & 2 ? p_bounds[1] : p_bounds[4],
						j & 1 ? p_bounds[2] : p_bounds[5]);
				Vector3 view = p_cam_inv_transform.xform(corner);

				// When using an orthogonal camera, the closest point of an AABB to the camera is guaranteed to be a corner.
				if (p_is_orthogonal) {
					min_depth = MIN(min_depth, -view.z);
				}

				Vector3 projected = p_cam_projection.xform(view);

				if (-view.z < 0.0) {
					rect_min = Vector2(0.0f, 0.0f);
					rect_max = Vector2(1.0f, 1.0f);
					break;
				}

				Vector2 normalized = Vector2(projected.x * 0.5f + 0.5f, projected.y * 0.5f + 0.5f);
				rect_min = rect_min.min(normalized);
				rect_max = rect_max.max(normalized);
			}
#endif

			rect_max = rect_max.minf(1);
			rect_min = rect_min.maxf(0);

			int mip_count = mips.size();

			Vector2 screen_diagonal = (rect_max - rect_min) * sizes[0];
			float size = MAX(screen_diagonal.x, screen_diagonal.y);
			// Same as `ceil(log2(size))`.
			int lod = 0;
			if (size > 1.0f) {
				uint32_t size_bits;
				memcpy(&size_bits, &size, sizeof(float));
				lod = MIN(int((size_bits - 1) >> 23) - 126, mip_count - 1);
			}

			const int max_samples = 512;
			int sample_count = 0;
			bool visible = true;

			for (; lod >= 0; lod--) {
				int w = sizes[lod].x;
				int h = sizes[lod].y;

				int minx = CLAMP(rect_min.x * w - 1, 0, w - 1);
				int maxx = CLAMP(rect_max.x * w + 1, 0, w - 1);

				int miny = CLAMP(rect_min.y * h - 1, 0, h - 1);
				int maxy = CLAMP(rect_max.y * h + 1, 0, h - 1);

				sample_count += (maxx - minx + 1) * (maxy - miny + 1);

				if (sample_count > max_samples) {
					return false;
				}

				visible = false;
				for (int y = miny; y <= maxy; y++) {
					for (int x = minx; x <= maxx; x++) {
						float depth = mips[lod][y * w + x];
						if (depth > min_depth) {
							visible = true;
							break;
						}
					}
					if (visible) {
						break;
					}
				}

				if (!visible) {
					return true;
				}
			}

			return !visible;
		}

	public:
		static bool occlusion_jitter_enabled;

		_FORCE_INLINE_ bool is_empty() const {
			return sizes.is_empty();
		}

		virtual void clear();
		virtual void resize(const Size2i &p_size);

		void update_mips();
		void set_uniform_depth(float p_depth);

		// Thin wrapper around _is_occluded(),
		// allowing occlusion timers to delay the disappearance
		// of objects to prevent flickering when using jittering.
		_FORCE_INLINE_ bool is_occluded(const real_t p_bounds[6], const Vector3 &p_cam_position, const Transform3D &p_cam_inv_transform, const Projection &p_cam_projection, real_t p_near, bool p_is_orthogonal, uint64_t &r_occlusion_timeout) const {
			bool occluded = _is_occluded(p_bounds, p_cam_position, p_cam_inv_transform, p_cam_projection, p_near, p_is_orthogonal);

			// Special case, temporal jitter disabled,
			// so we don't use occlusion timers.
			if (!occlusion_jitter_enabled) {
				return occluded;
			}

			if (!occluded) {
//#define DEBUG_RASTER_OCCLUSION_JITTER
#ifdef DEBUG_RASTER_OCCLUSION_JITTER
				r_occlusion_timeout = occlusion_frame + 1;
#else
				r_occlusion_timeout = occlusion_frame + 9;
#endif
			} else if (r_occlusion_timeout) {
				// Regular timeout, allow occlusion culling
				// to proceed as normal after the delay.
				if (occlusion_frame >= r_occlusion_timeout) {
					r_occlusion_timeout = 0;
				}
			}

			return occluded && !r_occlusion_timeout;
		}

		RID get_debug_texture();
		const Size2i &get_occlusion_buffer_size() const {
			return occlusion_buffer_size;
		}

		virtual ~HZBuffer() {}
	};

	static RendererSceneOcclusionCull *get_singleton() { return singleton; }

	void _print_warning() {
		WARN_PRINT_ONCE("Occlusion culling is disabled at build-time.");
	}

	virtual bool is_occluder(RID p_rid) { return false; }
	virtual RID occluder_allocate() { return RID(); }
	virtual void occluder_initialize(RID p_occluder) {}
	virtual void free_occluder(RID p_occluder) { _print_warning(); }
	virtual void occluder_set_mesh(RID p_occluder, const PackedVector3Array &p_vertices, const PackedInt32Array &p_indices) { _print_warning(); }

	virtual void add_scenario(RID p_scenario) {}
	virtual void remove_scenario(RID p_scenario) {}
	virtual void scenario_set_instance(RID p_scenario, RID p_instance, RID p_occluder, const Transform3D &p_xform, bool p_enabled) { _print_warning(); }
	virtual void scenario_remove_instance(RID p_scenario, RID p_instance) { _print_warning(); }

	virtual void add_buffer(RID p_buffer) { _print_warning(); }
	virtual void remove_buffer(RID p_buffer) { _print_warning(); }
	virtual HZBuffer *buffer_get_ptr(RID p_buffer) {
		return nullptr;
	}
	virtual void buffer_set_scenario(RID p_buffer, RID p_scenario) { _print_warning(); }
	virtual void buffer_set_size(RID p_buffer, const Vector2i &p_size) { _print_warning(); }
	virtual void buffer_update(RID p_buffer, const Transform3D &p_cam_transform, const Projection &p_cam_projection, bool p_cam_orthogonal) {}

	virtual RID buffer_get_debug_texture(RID p_buffer) {
		_print_warning();
		return RID();
	}

	virtual void set_build_quality(RSE::ViewportOcclusionCullingBuildQuality p_quality) {}

	RendererSceneOcclusionCull() {
		singleton = this;
	}

	virtual ~RendererSceneOcclusionCull() {
		singleton = nullptr;
	}
};
