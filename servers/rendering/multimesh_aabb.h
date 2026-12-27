/**************************************************************************/
/*  multimesh_aabb.h                                                      */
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

#include "core/math/aabb.h"
#include "core/math/simd_config.h"
#include "core/math/transform_3d.h"

// Bounds of all of the instances in the buffer of a multimesh, `p_stride` is in floats.
inline AABB multimesh_calculate_aabb(const float *p_data, int p_instances, uint32_t p_stride, bool p_is_3d, const AABB &p_mesh_aabb) {
	if (p_instances <= 0) {
		return AABB();
	}

#ifdef MATH_SSE2
	// Same as `Transform3D::xform(AABB)`, but the three axes are calculated at once.
	const Vector3 mesh_end = p_mesh_aabb.position + p_mesh_aabb.size;
	const __m128 mesh_min_x = _mm_set1_ps(p_mesh_aabb.position.x);
	const __m128 mesh_min_y = _mm_set1_ps(p_mesh_aabb.position.y);
	const __m128 mesh_min_z = _mm_set1_ps(p_mesh_aabb.position.z);
	const __m128 mesh_max_x = _mm_set1_ps(mesh_end.x);
	const __m128 mesh_max_y = _mm_set1_ps(mesh_end.y);
	const __m128 mesh_max_z = _mm_set1_ps(mesh_end.z);
	const __m128 xy_origin_mask = _mm_castsi128_ps(_mm_setr_epi32(-1, -1, 0, -1));

	__m128 bounds_min = _mm_set1_ps(0.0f);
	__m128 bounds_max = _mm_set1_ps(0.0f);
	for (int i = 0; i < p_instances; i++) {
		const float *data = p_data + size_t(p_stride) * i;

		__m128 x = _mm_loadu_ps(data);
		__m128 y = _mm_loadu_ps(data + 4);
		__m128 z;
		__m128 origin = _mm_setzero_ps();
		if (p_is_3d) {
			z = _mm_loadu_ps(data + 8);
		} else {
			// The third component isn't used.
			x = _mm_and_ps(x, xy_origin_mask);
			y = _mm_and_ps(y, xy_origin_mask);
			z = _mm_setr_ps(0.0f, 0.0f, 1.0f, 0.0f);
		}
		// From rows to columns.
		_MM_TRANSPOSE4_PS(x, y, z, origin);

		const __m128 x_from = _mm_mul_ps(x, mesh_min_x);
		const __m128 x_to = _mm_mul_ps(x, mesh_max_x);
		const __m128 y_from = _mm_mul_ps(y, mesh_min_y);
		const __m128 y_to = _mm_mul_ps(y, mesh_max_y);
		const __m128 z_from = _mm_mul_ps(z, mesh_min_z);
		const __m128 z_to = _mm_mul_ps(z, mesh_max_z);
		const __m128 instance_min = _mm_add_ps(_mm_add_ps(_mm_add_ps(origin, _mm_min_ps(x_from, x_to)), _mm_min_ps(y_from, y_to)), _mm_min_ps(z_from, z_to));
		const __m128 instance_max = _mm_add_ps(_mm_add_ps(_mm_add_ps(origin, _mm_max_ps(x_from, x_to)), _mm_max_ps(y_from, y_to)), _mm_max_ps(z_from, z_to));

		if (i == 0) {
			bounds_min = instance_min;
			bounds_max = instance_max;
		} else {
			bounds_min = _mm_min_ps(bounds_min, instance_min);
			bounds_max = _mm_max_ps(bounds_max, instance_max);
		}
	}

	float position[4];
	float size[4];
	_mm_storeu_ps(position, bounds_min);
	_mm_storeu_ps(size, _mm_sub_ps(bounds_max, bounds_min));
	return AABB(Vector3(position[0], position[1], position[2]), Vector3(size[0], size[1], size[2]));
#else
	AABB aabb;
	for (int i = 0; i < p_instances; i++) {
		const float *data = p_data + size_t(p_stride) * i;
		Transform3D t;

		if (p_is_3d) {
			t.basis.rows[0] = Vector3(data[0], data[1], data[2]);
			t.origin.x = data[3];
			t.basis.rows[1] = Vector3(data[4], data[5], data[6]);
			t.origin.y = data[7];
			t.basis.rows[2] = Vector3(data[8], data[9], data[10]);
			t.origin.z = data[11];
		} else {
			t.basis.rows[0][0] = data[0];
			t.basis.rows[0][1] = data[1];
			t.origin.x = data[3];

			t.basis.rows[1][0] = data[4];
			t.basis.rows[1][1] = data[5];
			t.origin.y = data[7];
		}

		if (i == 0) {
			aabb = t.xform(p_mesh_aabb);
		} else {
			aabb.merge_with(t.xform(p_mesh_aabb));
		}
	}
	return aabb;
#endif
}
