/**************************************************************************/
/*  simd_plane_groups.h                                                   */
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

#include "core/math/plane.h"
#include "core/math/simd_config.h"

// Planes grouped by 4, to check bounds against all of them with a few instructions.
// The operations are the same as in `Plane` and `AABB`, so the results are exactly the same too.
// Bounds are passed as 6 values: the minimum of each axis, and then the maximum of each one.

#ifdef MATH_SSE2

template <uint32_t MAX_PLANES>
class SIMDPlaneGroups {
	struct Group {
		float normal_x[4];
		float normal_y[4];
		float normal_z[4];
		float d[4];
	};

	Group groups[(MAX_PLANES + 3) / 4];
	uint32_t group_count = 0;

	static _ALWAYS_INLINE_ __m128 _select(__m128 p_mask, __m128 p_if_set, __m128 p_if_not_set) {
		return _mm_or_ps(_mm_and_ps(p_mask, p_if_set), _mm_andnot_ps(p_mask, p_if_not_set));
	}

public:
	void set_planes(const Plane *p_planes, uint32_t p_count) {
		group_count = (p_count + 3) / 4;
		for (uint32_t i = 0; i < group_count * 4; i++) {
			// Everything is always inside of the planes used for filling the last group.
			const Plane plane = i < p_count ? p_planes[i] : Plane(0, 0, 0, 1);
			Group &group = groups[i / 4];
			group.normal_x[i % 4] = plane.normal.x;
			group.normal_y[i % 4] = plane.normal.y;
			group.normal_z[i % 4] = plane.normal.z;
			group.d[i % 4] = plane.d;
		}
	}

	// Whether the bounds are completely over any of the planes, or touching it.
	_ALWAYS_INLINE_ bool is_outside(const float *p_bounds) const {
		const __m128 min_x = _mm_set1_ps(p_bounds[0]);
		const __m128 min_y = _mm_set1_ps(p_bounds[1]);
		const __m128 min_z = _mm_set1_ps(p_bounds[2]);
		const __m128 max_x = _mm_set1_ps(p_bounds[3]);
		const __m128 max_y = _mm_set1_ps(p_bounds[4]);
		const __m128 max_z = _mm_set1_ps(p_bounds[5]);
		const __m128 zero = _mm_setzero_ps();

		for (uint32_t i = 0; i < group_count; i++) {
			const Group &group = groups[i];
			const __m128 normal_x = _mm_loadu_ps(group.normal_x);
			const __m128 normal_y = _mm_loadu_ps(group.normal_y);
			const __m128 normal_z = _mm_loadu_ps(group.normal_z);

			// The corner which is the furthest in the opposite direction of the normal.
			const __m128 x = _select(_mm_cmpgt_ps(normal_x, zero), min_x, max_x);
			const __m128 y = _select(_mm_cmpgt_ps(normal_y, zero), min_y, max_y);
			const __m128 z = _select(_mm_cmpgt_ps(normal_z, zero), min_z, max_z);

			const __m128 dot = _mm_add_ps(_mm_add_ps(_mm_mul_ps(normal_x, x), _mm_mul_ps(normal_y, y)), _mm_mul_ps(normal_z, z));
			const __m128 distance = _mm_sub_ps(dot, _mm_loadu_ps(group.d));
			if (_mm_movemask_ps(_mm_cmpge_ps(distance, zero))) {
				return true;
			}
		}

		return false;
	}

	// Same, but projecting the extents of the bounds to the normals like `AABB::project_range_in_plane()` does.
	_ALWAYS_INLINE_ bool is_projection_outside(const float *p_bounds) const {
		const float half_extent_x = (p_bounds[3] - p_bounds[0]) * 0.5f;
		const float half_extent_y = (p_bounds[4] - p_bounds[1]) * 0.5f;
		const float half_extent_z = (p_bounds[5] - p_bounds[2]) * 0.5f;
		const __m128 center_x = _mm_set1_ps(p_bounds[0] + half_extent_x);
		const __m128 center_y = _mm_set1_ps(p_bounds[1] + half_extent_y);
		const __m128 center_z = _mm_set1_ps(p_bounds[2] + half_extent_z);
		const __m128 half_extents_x = _mm_set1_ps(half_extent_x);
		const __m128 half_extents_y = _mm_set1_ps(half_extent_y);
		const __m128 half_extents_z = _mm_set1_ps(half_extent_z);
		const __m128 sign = _mm_set1_ps(-0.0f);

		for (uint32_t i = 0; i < group_count; i++) {
			const Group &group = groups[i];
			const __m128 normal_x = _mm_loadu_ps(group.normal_x);
			const __m128 normal_y = _mm_loadu_ps(group.normal_y);
			const __m128 normal_z = _mm_loadu_ps(group.normal_z);

			const __m128 length = _mm_add_ps(
					_mm_add_ps(_mm_mul_ps(_mm_andnot_ps(sign, normal_x), half_extents_x), _mm_mul_ps(_mm_andnot_ps(sign, normal_y), half_extents_y)),
					_mm_mul_ps(_mm_andnot_ps(sign, normal_z), half_extents_z));
			const __m128 dot = _mm_add_ps(_mm_add_ps(_mm_mul_ps(normal_x, center_x), _mm_mul_ps(normal_y, center_y)), _mm_mul_ps(normal_z, center_z));
			const __m128 distance = _mm_sub_ps(dot, _mm_loadu_ps(group.d));
			if (_mm_movemask_ps(_mm_cmpgt_ps(_mm_sub_ps(distance, length), _mm_setzero_ps()))) {
				return true;
			}
		}

		return false;
	}
};

#endif // MATH_SSE2
