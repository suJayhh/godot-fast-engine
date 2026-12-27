/**************************************************************************/
/*  simd_matrix3.h                                                        */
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

#include "core/math/simd_config.h"
#include "core/typedefs.h"

// Operations with 3x3 matrices stored by rows as 9 consecutive values (`Basis`), and with those having an origin
// next to them (`Transform3D`).
//
// The order of the operations is always the same as in the generic versions, so the results are exactly the same too.
//
// The memory is accessed in blocks of 4 values, without overlapping. That's also how compilers copy these types, and
// CPUs can only forward a value that has just been stored if it comes from a single store. Otherwise they have to wait
// until all of them reach the cache, which takes longer than the operations themselves.

#ifdef MATH_SSE2

namespace SIMDMatrix3 {

#define SIMD_SPLAT(m_vector, m_component) _mm_shuffle_ps(m_vector, m_vector, _MM_SHUFFLE(m_component, m_component, m_component, m_component))

// The last component of the resulting vectors is undefined in all the cases.

_ALWAYS_INLINE_ void load_rows(__m128 p_block_0, __m128 p_block_1, __m128 p_block_2, __m128 &r_row_0, __m128 &r_row_1, __m128 &r_row_2) {
	r_row_0 = p_block_0;
	const __m128 row_1 = _mm_shuffle_ps(p_block_0, p_block_1, _MM_SHUFFLE(1, 0, 3, 3));
	r_row_1 = _mm_shuffle_ps(row_1, row_1, _MM_SHUFFLE(3, 3, 2, 0));
	r_row_2 = _mm_shuffle_ps(p_block_1, p_block_2, _MM_SHUFFLE(0, 0, 3, 2));
}

_ALWAYS_INLINE_ void store_first_blocks(float *r_matrix, __m128 p_row_0, __m128 p_row_1, __m128 p_row_2) {
	const __m128 middle = _mm_shuffle_ps(p_row_0, p_row_1, _MM_SHUFFLE(0, 0, 2, 2));
	_mm_storeu_ps(r_matrix, _mm_shuffle_ps(p_row_0, middle, _MM_SHUFFLE(2, 0, 1, 0)));
	_mm_storeu_ps(r_matrix + 4, _mm_shuffle_ps(p_row_1, p_row_2, _MM_SHUFFLE(1, 0, 2, 1)));
}

_ALWAYS_INLINE_ __m128 combine(__m128 p_row_0, __m128 p_row_1, __m128 p_row_2, __m128 p_x, __m128 p_y, __m128 p_z) {
	return _mm_add_ps(_mm_add_ps(_mm_mul_ps(p_row_0, p_x), _mm_mul_ps(p_row_1, p_y)), _mm_mul_ps(p_row_2, p_z));
}

_ALWAYS_INLINE_ void multiply_rows(__m128 p_left_0, __m128 p_left_1, __m128 p_left_2, __m128 p_right_0, __m128 p_right_1, __m128 p_right_2, __m128 &r_row_0, __m128 &r_row_1, __m128 &r_row_2) {
	__m128 row_0, row_1, row_2;
	load_rows(p_right_0, p_right_1, p_right_2, row_0, row_1, row_2);
	r_row_0 = combine(row_0, row_1, row_2, SIMD_SPLAT(p_left_0, 0), SIMD_SPLAT(p_left_0, 1), SIMD_SPLAT(p_left_0, 2));
	r_row_1 = combine(row_0, row_1, row_2, SIMD_SPLAT(p_left_0, 3), SIMD_SPLAT(p_left_1, 0), SIMD_SPLAT(p_left_1, 1));
	r_row_2 = combine(row_0, row_1, row_2, SIMD_SPLAT(p_left_1, 2), SIMD_SPLAT(p_left_1, 3), SIMD_SPLAT(p_left_2, 0));
}

_ALWAYS_INLINE_ void multiply(const float *p_left, const float *p_right, float *r_result) {
	__m128 row_0, row_1, row_2;
	multiply_rows(_mm_loadu_ps(p_left), _mm_loadu_ps(p_left + 4), _mm_load_ss(p_left + 8),
			_mm_loadu_ps(p_right), _mm_loadu_ps(p_right + 4), _mm_load_ss(p_right + 8),
			row_0, row_1, row_2);
	store_first_blocks(r_result, row_0, row_1, row_2);
	_mm_store_ss(r_result + 8, _mm_movehl_ps(row_2, row_2));
}

_ALWAYS_INLINE_ void multiply_with_origin(const float *p_left, const float *p_right, float *r_result) {
	const __m128 left_0 = _mm_loadu_ps(p_left);
	const __m128 left_1 = _mm_loadu_ps(p_left + 4);
	const __m128 left_2 = _mm_loadu_ps(p_left + 8);
	const __m128 right_2 = _mm_loadu_ps(p_right + 8);

	__m128 row_0, row_1, row_2;
	multiply_rows(left_0, left_1, left_2, _mm_loadu_ps(p_right), _mm_loadu_ps(p_right + 4), right_2, row_0, row_1, row_2);

	// The columns of the matrix on the left, placed after an unused component to match the position of the origin.
	const __m128 column_x_rows = _mm_shuffle_ps(left_0, left_1, _MM_SHUFFLE(2, 2, 3, 0));
	const __m128 column_x = _mm_shuffle_ps(column_x_rows, column_x_rows, _MM_SHUFFLE(2, 1, 0, 0));
	const __m128 column_y = _mm_shuffle_ps(left_0, left_1, _MM_SHUFFLE(3, 0, 1, 1));
	const __m128 column_z = _mm_shuffle_ps(left_0, _mm_shuffle_ps(left_1, left_2, _MM_SHUFFLE(0, 0, 1, 1)), _MM_SHUFFLE(2, 0, 2, 2));
	const __m128 origin = _mm_add_ps(combine(column_x, column_y, column_z, SIMD_SPLAT(right_2, 1), SIMD_SPLAT(right_2, 2), SIMD_SPLAT(right_2, 3)), left_2);

	store_first_blocks(r_result, row_0, row_1, row_2);
	_mm_storeu_ps(r_result + 8, _mm_move_ss(origin, _mm_movehl_ps(row_2, row_2)));
}

// For when the matrix on the left is made of values which have just been calculated.
_ALWAYS_INLINE_ __m128 combine(__m128 p_row_0, __m128 p_row_1, __m128 p_row_2, float p_x, float p_y, float p_z) {
	return combine(p_row_0, p_row_1, p_row_2, _mm_set1_ps(p_x), _mm_set1_ps(p_y), _mm_set1_ps(p_z));
}

// Multiplies `p_row` by a matrix on its right, which gives a row of the result.
_ALWAYS_INLINE_ __m128 multiply_row(__m128 p_row, __m128 p_right_0, __m128 p_right_1, __m128 p_right_2) {
	return combine(p_right_0, p_right_1, p_right_2, SIMD_SPLAT(p_row, 0), SIMD_SPLAT(p_row, 1), SIMD_SPLAT(p_row, 2));
}

_ALWAYS_INLINE_ void store(float *r_matrix, float p_xx, float p_xy, float p_xz, float p_yx, float p_yy, float p_yz, float p_zx, float p_zy, float p_zz) {
	_mm_storeu_ps(r_matrix, _mm_setr_ps(p_xx, p_xy, p_xz, p_yx));
	_mm_storeu_ps(r_matrix + 4, _mm_setr_ps(p_yy, p_yz, p_zx, p_zy));
	r_matrix[8] = p_zz;
}

// Same as `Vector3::cross()`.
_ALWAYS_INLINE_ __m128 cross(__m128 p_left, __m128 p_right) {
	return _mm_sub_ps(
			_mm_mul_ps(_mm_shuffle_ps(p_left, p_left, _MM_SHUFFLE(3, 0, 2, 1)), _mm_shuffle_ps(p_right, p_right, _MM_SHUFFLE(3, 1, 0, 2))),
			_mm_mul_ps(_mm_shuffle_ps(p_left, p_left, _MM_SHUFFLE(3, 1, 0, 2)), _mm_shuffle_ps(p_right, p_right, _MM_SHUFFLE(3, 0, 2, 1))));
}

// Gets the columns of the inverse without scaling them yet, and returns the determinant.
_ALWAYS_INLINE_ float invert_unscaled(__m128 p_block_0, __m128 p_block_1, __m128 p_block_2, __m128 &r_column_0, __m128 &r_column_1, __m128 &r_column_2) {
	__m128 row_0, row_1, row_2;
	load_rows(p_block_0, p_block_1, p_block_2, row_0, row_1, row_2);
	r_column_0 = cross(row_1, row_2);
	r_column_1 = cross(row_2, row_0);
	r_column_2 = cross(row_0, row_1);
	const __m128 products = _mm_mul_ps(row_0, r_column_0);
	return _mm_cvtss_f32(_mm_add_ss(_mm_add_ss(products, SIMD_SPLAT(products, 1)), SIMD_SPLAT(products, 2)));
}

// Returns the last value of the matrix.
_ALWAYS_INLINE_ __m128 store_first_blocks_by_columns(float *r_matrix, __m128 p_column_0, __m128 p_column_1, __m128 p_column_2) {
	const __m128 low = _mm_unpacklo_ps(p_column_0, p_column_1);
	const __m128 high = _mm_unpackhi_ps(p_column_0, p_column_1);
	store_first_blocks(r_matrix,
			_mm_movelh_ps(low, p_column_2),
			_mm_shuffle_ps(low, p_column_2, _MM_SHUFFLE(3, 1, 3, 2)),
			_mm_shuffle_ps(high, p_column_2, _MM_SHUFFLE(3, 2, 1, 0)));
	return _mm_movehl_ps(p_column_2, p_column_2);
}

#undef SIMD_SPLAT

} //namespace SIMDMatrix3

#endif // MATH_SSE2
