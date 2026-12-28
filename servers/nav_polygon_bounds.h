/**************************************************************************/
/*  nav_polygon_bounds.h                                                  */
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

#include "core/math/math_funcs.h"
#include "core/math/simd_config.h"
#include "core/templates/local_vector.h"

// The bounds of the polygons of a navigation mesh, used by both 2D and 3D navigation to only
// check the ones that might be the closest to a point.
template <int DIMENSIONS>
class NavPolygonBounds {
	static constexpr uint32_t GROUP_SIZE = 8;

	// Bounds are stored by coordinate, so many of them can be checked at once.
	struct Group {
		real_t min[DIMENSIONS][GROUP_SIZE];
		real_t max[DIMENSIONS][GROUP_SIZE];

		Group() {
			for (int i = 0; i < DIMENSIONS; i++) {
				for (uint32_t j = 0; j < GROUP_SIZE; j++) {
					// Infinitely far away from everything.
					min[i][j] = Math::INF;
					max[i][j] = -Math::INF;
				}
			}
		}

		void expand(uint32_t p_index, const real_t *p_min, const real_t *p_max) {
			for (int i = 0; i < DIMENSIONS; i++) {
				min[i][p_index] = MIN(min[i][p_index], p_min[i]);
				max[i][p_index] = MAX(max[i][p_index], p_max[i]);
			}
		}

		_FORCE_INLINE_ void get_distances_squared(const real_t *p_point, real_t *r_distances) const {
#ifdef MATH_SSE2
			for (uint32_t from = 0; from < GROUP_SIZE; from += 4) {
				__m128 distances = _mm_setzero_ps();
				for (int i = 0; i < DIMENSIONS; i++) {
					const __m128 coord = _mm_set1_ps(p_point[i]);
					__m128 d = _mm_max_ps(_mm_sub_ps(_mm_loadu_ps(min[i] + from), coord), _mm_sub_ps(coord, _mm_loadu_ps(max[i] + from)));
					d = _mm_max_ps(d, _mm_setzero_ps());
					distances = _mm_add_ps(distances, _mm_mul_ps(d, d));
				}
				_mm_storeu_ps(r_distances + from, distances);
			}
#else
			for (uint32_t j = 0; j < GROUP_SIZE; j++) {
				r_distances[j] = 0.0;
			}
			for (int i = 0; i < DIMENSIONS; i++) {
				for (uint32_t j = 0; j < GROUP_SIZE; j++) {
					const real_t d = MAX(MAX(min[i][j] - p_point[i], p_point[i] - max[i][j]), (real_t)0.0);
					r_distances[j] += d * d;
				}
			}
#endif
		}
	};

	LocalVector<Group> polygon_groups; // One element per polygon.
	LocalVector<Group> group_groups; // One element per group of the above.
	uint32_t polygon_count = 0;
	real_t max_coord = 0.0;

	// The distances to the polygons are only as precise as the operations done to get them, so take that into account.
	_FORCE_INLINE_ real_t _get_limit_squared(const real_t *p_point, real_t p_distance) const {
		real_t magnitude = max_coord;
		for (int i = 0; i < DIMENSIONS; i++) {
			magnitude = MAX(magnitude, Math::abs(p_point[i]));
		}
		const real_t limit = p_distance * (real_t)1.0001 + magnitude * (real_t)0.00001;
		return limit * limit;
	}

public:
	void clear() {
		polygon_groups.clear();
		group_groups.clear();
		polygon_count = 0;
		max_coord = 0.0;
	}

	void resize(uint32_t p_polygon_count) {
		clear();
		polygon_count = p_polygon_count;
		polygon_groups.resize(Math::division_round_up(polygon_count, GROUP_SIZE));
		group_groups.resize(Math::division_round_up(polygon_groups.size(), GROUP_SIZE));
	}

	// Polygons without bounds are never the closest ones.
	template <typename T>
	void set_polygon(uint32_t p_polygon, const T &p_vertices) {
		real_t polygon_min[DIMENSIONS];
		real_t polygon_max[DIMENSIONS];
		for (int i = 0; i < DIMENSIONS; i++) {
			polygon_min[i] = Math::INF;
			polygon_max[i] = -Math::INF;
		}

		bool is_finite = true;
		for (const auto &vertex : p_vertices) {
			is_finite = is_finite && vertex.is_finite();
			for (int i = 0; i < DIMENSIONS; i++) {
				polygon_min[i] = MIN(polygon_min[i], vertex.coord[i]);
				polygon_max[i] = MAX(polygon_max[i], vertex.coord[i]);
			}
		}
		for (int i = 0; i < DIMENSIONS; i++) {
			if (is_finite) {
				max_coord = MAX(max_coord, MAX(Math::abs(polygon_min[i]), Math::abs(polygon_max[i])));
			} else {
				// The bounds are unknown, so always check this polygon.
				polygon_min[i] = -Math::INF;
				polygon_max[i] = Math::INF;
			}
		}

		const uint32_t group = p_polygon / GROUP_SIZE;
		polygon_groups[group].expand(p_polygon % GROUP_SIZE, polygon_min, polygon_max);
		group_groups[group / GROUP_SIZE].expand(group % GROUP_SIZE, polygon_min, polygon_max);
	}

	// Finds the polygon with the bounds closest to the point, if there's any closer than `r_distance_squared`.
	bool find_closest_bounds(const real_t *p_point, real_t &r_distance_squared, uint32_t &r_polygon) const {
		bool found = false;
		for (uint32_t i = 0; i < group_groups.size(); i++) {
			real_t group_distances[GROUP_SIZE];
			group_groups[i].get_distances_squared(p_point, group_distances);
			for (uint32_t j = 0; j < GROUP_SIZE; j++) {
				if (!(group_distances[j] < r_distance_squared)) {
					continue;
				}
				const uint32_t group = i * GROUP_SIZE + j;
				real_t distances[GROUP_SIZE];
				polygon_groups[group].get_distances_squared(p_point, distances);
				for (uint32_t k = 0; k < GROUP_SIZE; k++) {
					if (distances[k] < r_distance_squared) {
						r_distance_squared = distances[k];
						r_polygon = group * GROUP_SIZE + k;
						found = true;
					}
				}
			}
		}
		return found;
	}

	// Calls the function with the index of all of the polygons that might be up to `p_distance` away from the point, in order.
	// The distance can be reduced while doing so. Stops if the function returns `false`.
	template <typename F>
	void for_each_closer(const real_t *p_point, const real_t &p_distance, F p_function) const {
		for (uint32_t i = 0; i < group_groups.size(); i++) {
			real_t group_distances[GROUP_SIZE];
			group_groups[i].get_distances_squared(p_point, group_distances);
			for (uint32_t j = 0; j < GROUP_SIZE; j++) {
				if (group_distances[j] > _get_limit_squared(p_point, p_distance)) {
					continue;
				}
				const uint32_t group = i * GROUP_SIZE + j;
				if (group >= polygon_groups.size()) {
					return;
				}
				real_t distances[GROUP_SIZE];
				polygon_groups[group].get_distances_squared(p_point, distances);
				for (uint32_t k = 0; k < GROUP_SIZE; k++) {
					const uint32_t polygon = group * GROUP_SIZE + k;
					if (polygon >= polygon_count) {
						return;
					}
					if (distances[k] > _get_limit_squared(p_point, p_distance)) {
						continue;
					}
					if (!p_function(polygon)) {
						return;
					}
				}
			}
		}
	}
};
