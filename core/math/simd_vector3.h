/**************************************************************************/
/*  simd_vector3.h                                                        */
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

#include "core/math/basis.h"
#include "core/math/simd_config.h"
#include "core/math/vector3.h"

// Helper for the hottest loops doing 3D math. Using it is only worth it when values can be kept in it for a while,
// since there's a cost to loading from and storing to `Vector3`.
//
// All the operations give exactly the same results as the ones of `Vector3` and `Basis`, as they
// do the same floating-point operations in the same order.

#ifdef MATH_SSE2

struct SIMDVector3 {
	__m128 v; // The value of the last component is undefined.

	_FORCE_INLINE_ SIMDVector3() {}
	_FORCE_INLINE_ explicit SIMDVector3(__m128 p_v) :
			v(p_v) {}
	_FORCE_INLINE_ explicit SIMDVector3(const Vector3 &p_vector) :
			v(_mm_movelh_ps(_mm_castsi128_ps(_mm_loadl_epi64((const __m128i *)&p_vector.x)), _mm_load_ss(&p_vector.z))) {}

	_FORCE_INLINE_ void store(Vector3 &r_vector) const {
		_mm_storel_epi64((__m128i *)&r_vector.x, _mm_castps_si128(v));
		_mm_store_ss(&r_vector.z, _mm_movehl_ps(v, v));
	}
	_FORCE_INLINE_ operator Vector3() const {
		Vector3 ret;
		store(ret);
		return ret;
	}

	_FORCE_INLINE_ SIMDVector3 operator+(const SIMDVector3 &p_other) const { return SIMDVector3(_mm_add_ps(v, p_other.v)); }
	_FORCE_INLINE_ SIMDVector3 operator-(const SIMDVector3 &p_other) const { return SIMDVector3(_mm_sub_ps(v, p_other.v)); }
	_FORCE_INLINE_ SIMDVector3 operator*(real_t p_scalar) const { return SIMDVector3(_mm_mul_ps(v, _mm_set1_ps(p_scalar))); }
	_FORCE_INLINE_ SIMDVector3 operator/(real_t p_scalar) const { return SIMDVector3(_mm_div_ps(v, _mm_set1_ps(p_scalar))); }
	_FORCE_INLINE_ SIMDVector3 operator-() const { return SIMDVector3(_mm_xor_ps(v, _mm_set1_ps(-0.0f))); }

	_FORCE_INLINE_ real_t dot(const SIMDVector3 &p_other) const {
		const __m128 m = _mm_mul_ps(v, p_other.v);
		return _mm_cvtss_f32(_mm_add_ss(_mm_add_ss(m, _mm_shuffle_ps(m, m, _MM_SHUFFLE(1, 1, 1, 1))), _mm_movehl_ps(m, m)));
	}
	_FORCE_INLINE_ SIMDVector3 cross(const SIMDVector3 &p_other) const {
		const __m128 a_yzx = _mm_shuffle_ps(v, v, _MM_SHUFFLE(3, 0, 2, 1));
		const __m128 a_zxy = _mm_shuffle_ps(v, v, _MM_SHUFFLE(3, 1, 0, 2));
		const __m128 b_yzx = _mm_shuffle_ps(p_other.v, p_other.v, _MM_SHUFFLE(3, 0, 2, 1));
		const __m128 b_zxy = _mm_shuffle_ps(p_other.v, p_other.v, _MM_SHUFFLE(3, 1, 0, 2));
		return SIMDVector3(_mm_sub_ps(_mm_mul_ps(a_yzx, b_zxy), _mm_mul_ps(a_zxy, b_yzx)));
	}
	_FORCE_INLINE_ real_t length() const { return Math::sqrt(dot(*this)); }
};

struct SIMDBasis {
	__m128 columns[3];

	_FORCE_INLINE_ SIMDBasis() {}
	_FORCE_INLINE_ explicit SIMDBasis(const Basis &p_basis) {
		const __m128 r0 = _mm_loadu_ps(&p_basis.rows[0].x);
		const __m128 r1 = _mm_loadu_ps(&p_basis.rows[1].x);
		const __m128 r2 = SIMDVector3(p_basis.rows[2]).v;
		const __m128 xy01 = _mm_unpacklo_ps(r0, r1); // xx.x, yx.x, xx.y, yx.y
		const __m128 z01 = _mm_unpackhi_ps(r0, r1); // xx.z, yx.z, ...
		columns[0] = _mm_movelh_ps(xy01, r2);
		columns[1] = _mm_shuffle_ps(xy01, r2, _MM_SHUFFLE(3, 1, 3, 2));
		columns[2] = _mm_shuffle_ps(z01, r2, _MM_SHUFFLE(3, 2, 1, 0));
	}

	_FORCE_INLINE_ SIMDVector3 xform(const SIMDVector3 &p_vector) const {
		const __m128 v = p_vector.v;
		const __m128 x = _mm_mul_ps(columns[0], _mm_shuffle_ps(v, v, _MM_SHUFFLE(0, 0, 0, 0)));
		const __m128 y = _mm_mul_ps(columns[1], _mm_shuffle_ps(v, v, _MM_SHUFFLE(1, 1, 1, 1)));
		const __m128 z = _mm_mul_ps(columns[2], _mm_shuffle_ps(v, v, _MM_SHUFFLE(2, 2, 2, 2)));
		return SIMDVector3(_mm_add_ps(_mm_add_ps(x, y), z));
	}
};

#else // !MATH_SSE2

struct SIMDVector3 {
	Vector3 v;

	_FORCE_INLINE_ SIMDVector3() {}
	_FORCE_INLINE_ explicit SIMDVector3(const Vector3 &p_vector) :
			v(p_vector) {}

	_FORCE_INLINE_ void store(Vector3 &r_vector) const { r_vector = v; }
	_FORCE_INLINE_ operator Vector3() const { return v; }

	_FORCE_INLINE_ SIMDVector3 operator+(const SIMDVector3 &p_other) const { return SIMDVector3(v + p_other.v); }
	_FORCE_INLINE_ SIMDVector3 operator-(const SIMDVector3 &p_other) const { return SIMDVector3(v - p_other.v); }
	_FORCE_INLINE_ SIMDVector3 operator*(real_t p_scalar) const { return SIMDVector3(v * p_scalar); }
	_FORCE_INLINE_ SIMDVector3 operator/(real_t p_scalar) const { return SIMDVector3(v / p_scalar); }
	_FORCE_INLINE_ SIMDVector3 operator-() const { return SIMDVector3(-v); }

	_FORCE_INLINE_ real_t dot(const SIMDVector3 &p_other) const { return v.dot(p_other.v); }
	_FORCE_INLINE_ SIMDVector3 cross(const SIMDVector3 &p_other) const { return SIMDVector3(v.cross(p_other.v)); }
	_FORCE_INLINE_ real_t length() const { return v.length(); }
};

struct SIMDBasis {
	Basis basis;

	_FORCE_INLINE_ SIMDBasis() {}
	_FORCE_INLINE_ explicit SIMDBasis(const Basis &p_basis) :
			basis(p_basis) {}

	_FORCE_INLINE_ SIMDVector3 xform(const SIMDVector3 &p_vector) const { return SIMDVector3(basis.xform(p_vector.v)); }
};

#endif // MATH_SSE2
