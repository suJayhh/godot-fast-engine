/**************************************************************************/
/*  bvh_abb.h                                                             */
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

#include <cfloat> // FLT_MAX

// special optimized version of axis aligned bounding box
template <typename BOUNDS = AABB, typename POINT = Vector3>
struct BVH_ABB {
	struct ConvexHull {
		// convex hulls (optional)
		const Plane *planes;
		int num_planes;
		const Vector3 *points;
		int num_points;
	};

	struct Segment {
		POINT from;
		POINT to;
	};

	enum IntersectResult {
		IR_MISS = 0,
		IR_PARTIAL,
		IR_FULL,
	};

	// we store mins with a negative value in order to test them with SIMD
	POINT min;
	POINT neg_max;

	bool operator==(const BVH_ABB &o) const { return (min == o.min) && (neg_max == o.neg_max); }
	bool operator!=(const BVH_ABB &o) const { return (*this == o) == false; }

	void set(const POINT &_min, const POINT &_max) {
		min = _min;
		neg_max = -_max;
	}

	// to and from standard AABB
	void from(const BOUNDS &p_aabb) {
		min = p_aabb.position;
		neg_max = -(p_aabb.position + p_aabb.size);
	}

	void to(BOUNDS &r_aabb) const {
		r_aabb.position = min;
		r_aabb.size = calculate_size();
	}

	void merge(const BVH_ABB &p_o) {
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			neg_max[axis] = MIN(neg_max[axis], p_o.neg_max[axis]);
			min[axis] = MIN(min[axis], p_o.min[axis]);
		}
	}

	POINT calculate_size() const {
		return -neg_max - min;
	}

	POINT calculate_center() const {
		return POINT((calculate_size() * 0.5) + min);
	}

	real_t get_proximity_to(const BVH_ABB &p_b) const {
		const POINT d = (min - neg_max) - (p_b.min - p_b.neg_max);
		real_t proximity = 0.0;
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			proximity += Math::abs(d[axis]);
		}
		return proximity;
	}

	int select_by_proximity(const BVH_ABB &p_a, const BVH_ABB &p_b) const {
		return (get_proximity_to(p_a) < get_proximity_to(p_b) ? 0 : 1);
	}

	uint32_t find_cutting_planes(const typename BVH_ABB::ConvexHull &p_hull, uint32_t *p_plane_ids) const {
		uint32_t count = 0;

		for (int n = 0; n < p_hull.num_planes; n++) {
			const Plane &p = p_hull.planes[n];
			if (intersects_plane(p)) {
				p_plane_ids[count++] = n;
			}
		}

		return count;
	}

	bool intersects_plane(const Plane &p_p) const {
		Vector3 size = calculate_size();
		Vector3 half_extents = size * 0.5;
		Vector3 ofs = min + half_extents;

		// forward side of plane?
		Vector3 point_offset(
				(p_p.normal.x < 0) ? -half_extents.x : half_extents.x,
				(p_p.normal.y < 0) ? -half_extents.y : half_extents.y,
				(p_p.normal.z < 0) ? -half_extents.z : half_extents.z);
		Vector3 point = point_offset + ofs;

		if (!p_p.is_point_over(point)) {
			return false;
		}

		point = -point_offset + ofs;
		if (p_p.is_point_over(point)) {
			return false;
		}

		return true;
	}

	bool intersects_convex_optimized(const ConvexHull &p_hull, const uint32_t *p_plane_ids, uint32_t p_num_planes) const {
		Vector3 size = calculate_size();
		Vector3 half_extents = size * 0.5;
		Vector3 ofs = min + half_extents;

		for (unsigned int i = 0; i < p_num_planes; i++) {
			const Plane &p = p_hull.planes[p_plane_ids[i]];
			Vector3 point(
					(p.normal.x > 0) ? -half_extents.x : half_extents.x,
					(p.normal.y > 0) ? -half_extents.y : half_extents.y,
					(p.normal.z > 0) ? -half_extents.z : half_extents.z);
			point += ofs;
			if (p.is_point_over(point)) {
				return false;
			}
		}

		return true;
	}

	bool intersects_convex_partial(const ConvexHull &p_hull) const {
		BOUNDS bb;
		to(bb);
		return bb.intersects_convex_shape(p_hull.planes, p_hull.num_planes, p_hull.points, p_hull.num_points);
	}

	IntersectResult intersects_convex(const ConvexHull &p_hull) const {
		if (intersects_convex_partial(p_hull)) {
			// fully within? very important for tree checks
			if (is_within_convex(p_hull)) {
				return IR_FULL;
			}

			return IR_PARTIAL;
		}

		return IR_MISS;
	}

	bool is_within_convex(const ConvexHull &p_hull) const {
		// use half extents routine
		BOUNDS bb;
		to(bb);
		return bb.inside_convex_shape(p_hull.planes, p_hull.num_planes);
	}

	bool is_point_within_hull(const ConvexHull &p_hull, const Vector3 &p_pt) const {
		for (int n = 0; n < p_hull.num_planes; n++) {
			if (p_hull.planes[n].distance_to(p_pt) > 0.0f) {
				return false;
			}
		}
		return true;
	}

	bool intersects_segment(const Segment &p_s) const {
		BOUNDS bb;
		to(bb);
		return bb.intersects_segment(p_s.from, p_s.to);
	}

	// Tests a segment against many boxes, giving the same results as `intersects_segment()`.
	class SegmentTester {
		const Segment &segment;
#ifdef MATH_SSE2
		// The axes are flipped where needed, so that the segment always goes in the positive direction.
		// There's an element per axis, and the unused ones never affect the results.
		__m128 flip;
		__m128 flip_mask;
		__m128 from;
		__m128 to;
		__m128 length;

		// Gets which part of the segment (from zero to one) is inside of the box, for each axis.
		static _FORCE_INLINE_ void _clip(__m128 p_begin, __m128 p_end, __m128 p_from, __m128 p_length, __m128 &r_min, __m128 &r_max) {
			// Because of how NaN is handled, the constants have to be the second operand.
			r_min = _mm_max_ps(_mm_div_ps(_mm_sub_ps(p_begin, p_from), p_length), _mm_setzero_ps());
			r_max = _mm_min_ps(_mm_div_ps(_mm_sub_ps(p_end, p_from), p_length), _mm_set1_ps(1.0f));
		}

		static _FORCE_INLINE_ __m128 _select(__m128 p_mask, __m128 p_true, __m128 p_false) {
			return _mm_or_ps(_mm_and_ps(p_mask, p_true), _mm_andnot_ps(p_mask, p_false));
		}

		template <int AXIS>
		static _FORCE_INLINE_ __m128 _splat(__m128 p_value) {
			return _mm_shuffle_ps(p_value, p_value, _MM_SHUFFLE(AXIS, AXIS, AXIS, AXIS));
		}

		// Flips the boxes, and returns a mask with the ones which can't be hit as they are outside of the bounds of the segment.
		_FORCE_INLINE_ __m128 _flip_box(__m128 p_flip, __m128 p_flip_mask, __m128 p_from, __m128 p_to, __m128 &r_begin, __m128 &r_end) const {
			const __m128 begin = r_begin;
			r_begin = _mm_xor_ps(_select(p_flip_mask, r_end, begin), p_flip);
			r_end = _mm_xor_ps(_select(p_flip_mask, begin, r_end), p_flip);
			return _mm_or_ps(_mm_cmpgt_ps(p_from, r_end), _mm_cmplt_ps(p_to, r_begin));
		}

		_FORCE_INLINE_ bool _test_box(__m128 p_min, __m128 p_neg_max) const {
			const __m128 size = _mm_sub_ps(_mm_xor_ps(p_neg_max, _mm_set1_ps(-0.0f)), p_min);
			__m128 begin = p_min;
			__m128 end = _mm_add_ps(p_min, size);
			constexpr int axis_mask = (1 << POINT::AXIS_COUNT) - 1;
			if (_mm_movemask_ps(_flip_box(flip, flip_mask, from, to, begin, end)) & axis_mask) {
				return false;
			}
			__m128 axis_min;
			__m128 axis_max;
			_clip(begin, end, from, length, axis_min, axis_max);
			__m128 max_min = _mm_max_ss(axis_min, _splat<1>(axis_min));
			__m128 min_max = _mm_min_ss(axis_max, _splat<1>(axis_max));
			if constexpr (POINT::AXIS_COUNT == 3) {
				max_min = _mm_max_ss(max_min, _splat<2>(axis_min));
				min_max = _mm_min_ss(min_max, _splat<2>(axis_max));
			}
			return !_mm_comilt_ss(min_max, max_min);
		}
#endif

	public:
		_FORCE_INLINE_ bool test(const BVH_ABB &p_abb) const {
#ifdef MATH_SSE2
			if constexpr (POINT::AXIS_COUNT == 2) {
				const __m128 box = _mm_loadu_ps((const float *)&p_abb);
				return _test_box(box, _mm_movehl_ps(box, box));
			} else if constexpr (POINT::AXIS_COUNT == 3) {
				const __m128 high = _mm_loadu_ps((const float *)&p_abb + 2);
				return _test_box(_mm_loadu_ps((const float *)&p_abb), _mm_shuffle_ps(high, high, _MM_SHUFFLE(3, 3, 2, 1)));
			}
#endif
			return p_abb.intersects_segment(segment);
		}

		// Tests up to 32 boxes, and returns a mask with the ones that are hit.
		uint32_t test_batch(const BVH_ABB *p_abbs, uint32_t p_count) const {
			uint32_t mask = 0;
			uint32_t i = 0;
#ifdef MATH_SSE2
			if constexpr (POINT::AXIS_COUNT == 2) {
				const __m128 flip_x = _splat<0>(flip);
				const __m128 flip_y = _splat<1>(flip);
				const __m128 flip_mask_x = _splat<0>(flip_mask);
				const __m128 flip_mask_y = _splat<1>(flip_mask);
				const __m128 from_x = _splat<0>(from);
				const __m128 from_y = _splat<1>(from);
				const __m128 to_x = _splat<0>(to);
				const __m128 to_y = _splat<1>(to);
				const __m128 length_x = _splat<0>(length);
				const __m128 length_y = _splat<1>(length);

				for (; i + 4 <= p_count; i += 4) {
					const float *boxes = (const float *)(p_abbs + i);
					__m128 begin_x = _mm_loadu_ps(boxes);
					__m128 begin_y = _mm_loadu_ps(boxes + 4);
					__m128 end_x = _mm_loadu_ps(boxes + 8);
					__m128 end_y = _mm_loadu_ps(boxes + 12);
					_MM_TRANSPOSE4_PS(begin_x, begin_y, end_x, end_y);
					const __m128 sign = _mm_set1_ps(-0.0f);
					// It isn't the same as just using the maximum, because of the rounding.
					end_x = _mm_add_ps(begin_x, _mm_sub_ps(_mm_xor_ps(end_x, sign), begin_x));
					end_y = _mm_add_ps(begin_y, _mm_sub_ps(_mm_xor_ps(end_y, sign), begin_y));

					const __m128 miss = _mm_or_ps(_flip_box(flip_x, flip_mask_x, from_x, to_x, begin_x, end_x), _flip_box(flip_y, flip_mask_y, from_y, to_y, begin_y, end_y));
					const int miss_mask = _mm_movemask_ps(miss);
					if (miss_mask == 0xF) {
						continue;
					}

					__m128 min_x;
					__m128 min_y;
					__m128 max_x;
					__m128 max_y;
					_clip(begin_x, end_x, from_x, length_x, min_x, max_x);
					_clip(begin_y, end_y, from_y, length_y, min_y, max_y);
					const __m128 separated = _mm_cmplt_ps(_mm_min_ps(max_x, max_y), _mm_max_ps(min_x, min_y));
					mask |= uint32_t(0xF & ~(miss_mask | _mm_movemask_ps(separated))) << i;
				}
			}
#endif
			for (; i < p_count; i++) {
				mask |= uint32_t(test(p_abbs[i])) << i;
			}
			return mask;
		}

		SegmentTester(const Segment &p_segment) :
				segment(p_segment) {
#ifdef MATH_SSE2
			if constexpr (POINT::AXIS_COUNT <= 3) {
				float segment_from[4] = {};
				float segment_to[4] = {};
				for (int axis = 0; axis < POINT::AXIS_COUNT; axis++) {
					segment_from[axis] = p_segment.from[axis];
					segment_to[axis] = p_segment.to[axis];
				}
				from = _mm_loadu_ps(segment_from);
				to = _mm_loadu_ps(segment_to);
				flip_mask = _mm_cmpnlt_ps(from, to);
				flip = _mm_and_ps(flip_mask, _mm_set1_ps(-0.0f));
				from = _mm_xor_ps(from, flip);
				to = _mm_xor_ps(to, flip);
				length = _mm_sub_ps(to, from);
			}
#endif
		}
	};

	bool intersects_point(const POINT &p_pt) const {
		if (_any_lessthan(-p_pt, neg_max)) {
			return false;
		}
		if (_any_lessthan(p_pt, min)) {
			return false;
		}
		return true;
	}

	// Very hot in profiling, make sure optimized
	bool intersects(const BVH_ABB &p_o) const {
#ifdef MATH_SSE2
		if constexpr (POINT::AXIS_COUNT == 2) {
			// Flip the sign of the other one, and swap its ends.
			const __m128 other = _mm_loadu_ps((const float *)&p_o);
			const __m128 swizzled = _mm_xor_ps(_mm_shuffle_ps(other, other, _MM_SHUFFLE(1, 0, 3, 2)), _mm_set1_ps(-0.0f));
			return _mm_movemask_ps(_mm_cmplt_ps(swizzled, _mm_loadu_ps((const float *)this))) == 0;
		}
#endif
		if (_any_morethan(p_o.min, -neg_max)) {
			return false;
		}
		if (_any_morethan(min, -p_o.neg_max)) {
			return false;
		}
		return true;
	}

	// for pre-swizzled tester (this object)
	bool intersects_swizzled(const BVH_ABB &p_o) const {
		if (_any_lessthan(min, p_o.min)) {
			return false;
		}
		if (_any_lessthan(neg_max, p_o.neg_max)) {
			return false;
		}
		return true;
	}

	bool is_other_within(const BVH_ABB &p_o) const {
#ifdef MATH_SSE2
		if constexpr (POINT::AXIS_COUNT == 2) {
			return _mm_movemask_ps(_mm_cmplt_ps(_mm_loadu_ps((const float *)&p_o), _mm_loadu_ps((const float *)this))) == 0;
		}
#endif
		if (_any_lessthan(p_o.neg_max, neg_max)) {
			return false;
		}
		if (_any_lessthan(p_o.min, min)) {
			return false;
		}
		return true;
	}

	// Tests this object (which has to be pre-swizzled) against up to 32 others at once, and returns a mask with the ones which intersect it.
	uint32_t intersects_swizzled_batch(const BVH_ABB *p_others, uint32_t p_count) const {
		uint32_t mask = 0;
#ifdef MATH_SSE2
		if constexpr (POINT::AXIS_COUNT == 2) {
			const __m128 tester = _mm_loadu_ps((const float *)this);
			uint32_t i = 0;
			for (; i + 4 <= p_count; i += 4) {
				const float *others = (const float *)(p_others + i);
				const __m128i miss_0 = _mm_castps_si128(_mm_cmplt_ps(tester, _mm_loadu_ps(others)));
				const __m128i miss_1 = _mm_castps_si128(_mm_cmplt_ps(tester, _mm_loadu_ps(others + 4)));
				const __m128i miss_2 = _mm_castps_si128(_mm_cmplt_ps(tester, _mm_loadu_ps(others + 8)));
				const __m128i miss_3 = _mm_castps_si128(_mm_cmplt_ps(tester, _mm_loadu_ps(others + 12)));
				// Leave a single byte per axis, so each of the 32 bits integers is zero if none of the axes missed.
				const __m128i miss = _mm_packs_epi16(_mm_packs_epi32(miss_0, miss_1), _mm_packs_epi32(miss_2, miss_3));
				mask |= uint32_t(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(miss, _mm_setzero_si128())))) << i;
			}
			for (; i < p_count; i++) {
				mask |= uint32_t(_mm_movemask_ps(_mm_cmplt_ps(tester, _mm_loadu_ps((const float *)(p_others + i)))) == 0) << i;
			}
			return mask;
		} else if constexpr (POINT::AXIS_COUNT == 3) {
			// The components in the middle are tested twice, that way there's no need to read out of bounds.
			const __m128 tester_low = _mm_loadu_ps((const float *)this);
			const __m128 tester_high = _mm_loadu_ps((const float *)this + 2);
			const auto get_miss = [&](const BVH_ABB &p_other) -> __m128i {
				const float *other = (const float *)&p_other;
				return _mm_castps_si128(_mm_or_ps(_mm_cmplt_ps(tester_low, _mm_loadu_ps(other)), _mm_cmplt_ps(tester_high, _mm_loadu_ps(other + 2))));
			};
			uint32_t i = 0;
			for (; i + 4 <= p_count; i += 4) {
				const __m128i miss_01 = _mm_packs_epi32(get_miss(p_others[i]), get_miss(p_others[i + 1]));
				const __m128i miss_23 = _mm_packs_epi32(get_miss(p_others[i + 2]), get_miss(p_others[i + 3]));
				// Each of the 32 bits integers is zero if none of the axes missed.
				const __m128i miss = _mm_packs_epi16(miss_01, miss_23);
				mask |= uint32_t(_mm_movemask_ps(_mm_castsi128_ps(_mm_cmpeq_epi32(miss, _mm_setzero_si128())))) << i;
			}
			for (; i < p_count; i++) {
				mask |= uint32_t(_mm_movemask_epi8(get_miss(p_others[i])) == 0) << i;
			}
			return mask;
		}
#endif
		for (uint32_t i = 0; i < p_count; i++) {
			mask |= uint32_t(intersects_swizzled(p_others[i])) << i;
		}
		return mask;
	}

	void grow(const POINT &p_change) {
		neg_max -= p_change;
		min -= p_change;
	}

	void expand(real_t p_change) {
		POINT change;
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			change[axis] = p_change;
		}
		grow(change);
	}

	// Actually surface area metric.
	real_t get_area() const {
		POINT d = calculate_size();
		return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
	}

	void set_to_max_opposite_extents() {
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			neg_max[axis] = FLT_MAX;
		}
		min = neg_max;
	}

	bool _any_morethan(const POINT &p_a, const POINT &p_b) const {
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			if (p_a[axis] > p_b[axis]) {
				return true;
			}
		}
		return false;
	}

	bool _any_lessthan(const POINT &p_a, const POINT &p_b) const {
		for (int axis = 0; axis < POINT::AXIS_COUNT; ++axis) {
			if (p_a[axis] < p_b[axis]) {
				return true;
			}
		}
		return false;
	}
};
