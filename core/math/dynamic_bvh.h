/**************************************************************************/
/*  dynamic_bvh.h                                                         */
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
#include "core/os/prefetch.h"
#include "core/templates/list.h"
#include "core/templates/local_vector.h"
#include "core/templates/paged_allocator.h"
#include "core/typedefs.h"

// Based on bullet Dbvh

/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2013 Erwin Coumans  http://bulletphysics.org

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

///DynamicBVH implementation by Nathanael Presson
// The DynamicBVH class implements a fast dynamic bounding volume tree based on axis aligned bounding boxes (aabb tree).

class DynamicBVH {
	struct Node;

public:
	struct ID {
		Node *node = nullptr;

	public:
		_FORCE_INLINE_ bool is_valid() const { return node != nullptr; }
	};

private:
	struct Volume {
		Vector3 min, max;

#ifdef MATH_SSE2
		// All the accesses to memory have the same layout, so the loads don't have to wait for previous stores.
		_ALWAYS_INLINE_ __m128 _load_min_and_max_x() const {
			return _mm_loadu_ps(&min.x);
		}
		_ALWAYS_INLINE_ __m128 _load_max_yz() const {
			return _mm_loadl_pi(_mm_setzero_ps(), (const __m64 *)&max.y);
		}
		_ALWAYS_INLINE_ static __m128 _get_max(__m128 p_min_and_max_x, __m128 p_max_yz) {
			const __m128 xxyz = _mm_shuffle_ps(p_min_and_max_x, p_max_yz, _MM_SHUFFLE(1, 0, 3, 3));
			return _mm_shuffle_ps(xxyz, xxyz, _MM_SHUFFLE(3, 3, 2, 0));
		}
		_ALWAYS_INLINE_ __m128 _get_sum() const {
			const __m128 min_and_max_x = _load_min_and_max_x();
			return _mm_add_ps(min_and_max_x, _get_max(min_and_max_x, _load_max_yz()));
		}
#endif

		_FORCE_INLINE_ Vector3 get_center() const { return ((min + max) / 2); }
		_FORCE_INLINE_ Vector3 get_length() const { return (max - min); }

		_FORCE_INLINE_ bool contains(const Volume &a) const {
#ifdef MATH_SSE2
			const __m128 min_and_max_x = _load_min_and_max_x();
			const __m128 other_min_and_max_x = a._load_min_and_max_x();
			return (_mm_movemask_ps(_mm_cmple_ps(min_and_max_x, other_min_and_max_x)) & 7) == 7 &&
					(_mm_movemask_ps(_mm_cmpge_ps(min_and_max_x, other_min_and_max_x)) & 8) &&
					(_mm_movemask_ps(_mm_cmpge_ps(_load_max_yz(), a._load_max_yz())) & 3) == 3;
#else
			return ((min.x <= a.min.x) &&
					(min.y <= a.min.y) &&
					(min.z <= a.min.z) &&
					(max.x >= a.max.x) &&
					(max.y >= a.max.y) &&
					(max.z >= a.max.z));
#endif
		}

		_FORCE_INLINE_ Volume merge(const Volume &b) const {
			Volume r;
#ifdef MATH_SSE2
			const __m128 min_and_max_x = _load_min_and_max_x();
			const __m128 other_min_and_max_x = b._load_min_and_max_x();
			const __m128 r_min = _mm_min_ps(min_and_max_x, other_min_and_max_x);
			const __m128 r_max_x = _mm_max_ps(min_and_max_x, other_min_and_max_x);
			const __m128 r_max_yz = _mm_max_ps(_load_max_yz(), b._load_max_yz());
			_mm_storeu_ps(&r.min.x, _mm_shuffle_ps(r_min, _mm_shuffle_ps(r_min, r_max_x, _MM_SHUFFLE(3, 3, 2, 2)), _MM_SHUFFLE(2, 0, 1, 0)));
			_mm_storel_pi((__m64 *)&r.max.y, r_max_yz);
#else
			for (int i = 0; i < 3; ++i) {
				if (min[i] < b.min[i]) {
					r.min[i] = min[i];
				} else {
					r.min[i] = b.min[i];
				}
				if (max[i] > b.max[i]) {
					r.max[i] = max[i];
				} else {
					r.max[i] = b.max[i];
				}
			}
#endif
			return r;
		}

		_FORCE_INLINE_ real_t get_size() const {
			const Vector3 edges = get_length();
			return (edges.x * edges.y * edges.z +
					edges.x + edges.y + edges.z);
		}

		_FORCE_INLINE_ bool is_not_equal_to(const Volume &b) const {
#ifdef MATH_SSE2
			return (_mm_movemask_ps(_mm_cmpneq_ps(_load_min_and_max_x(), b._load_min_and_max_x())) |
						   (_mm_movemask_ps(_mm_cmpneq_ps(_load_max_yz(), b._load_max_yz())) & 3)) != 0;
#else
			return ((min.x != b.min.x) ||
					(min.y != b.min.y) ||
					(min.z != b.min.z) ||
					(max.x != b.max.x) ||
					(max.y != b.max.y) ||
					(max.z != b.max.z));
#endif
		}

		_FORCE_INLINE_ bool is_equal_approx(const Volume &b) const {
#ifdef MATH_SSE2
			// Same as `Math::is_equal_approx()` for each component.
			const __m128 epsilon = _mm_set1_ps((float)CMP_EPSILON);
			const __m128 sign = _mm_set1_ps(-0.0f);
			const __m128 values[2] = { _load_min_and_max_x(), _load_max_yz() };
			const __m128 other_values[2] = { b._load_min_and_max_x(), b._load_max_yz() };
			int equal = 15;
			for (int i = 0; i < 2; i++) {
				const __m128 tolerance = _mm_max_ps(_mm_mul_ps(epsilon, _mm_andnot_ps(sign, values[i])), epsilon);
				const __m128 difference = _mm_andnot_ps(sign, _mm_sub_ps(values[i], other_values[i]));
				equal &= _mm_movemask_ps(_mm_or_ps(_mm_cmpeq_ps(values[i], other_values[i]), _mm_cmplt_ps(difference, tolerance)));
			}
			return equal == 15;
#else
			return min.is_equal_approx(b.min) && max.is_equal_approx(b.max);
#endif
		}

		_FORCE_INLINE_ real_t get_proximity_to(const Volume &b) const {
			const Vector3 d = (min + max) - (b.min + b.max);
			return (Math::abs(d.x) + Math::abs(d.y) + Math::abs(d.z));
		}

		_FORCE_INLINE_ int select_by_proximity(const Volume &a, const Volume &b) const {
#ifdef MATH_SSE2
			const __m128 sign = _mm_set1_ps(-0.0f);
			const __m128 sum = _get_sum();
			const __m128 distance_a = _mm_andnot_ps(sign, _mm_sub_ps(sum, a._get_sum()));
			const __m128 distance_b = _mm_andnot_ps(sign, _mm_sub_ps(sum, b._get_sum()));
			const __m128 xy = _mm_unpacklo_ps(distance_a, distance_b);
			const __m128 proximity = _mm_add_ps(_mm_add_ps(xy, _mm_movehl_ps(xy, xy)), _mm_unpackhi_ps(distance_a, distance_b));
			return _mm_comilt_ss(proximity, _mm_shuffle_ps(proximity, proximity, _MM_SHUFFLE(1, 1, 1, 1))) ? 0 : 1;
#else
			return (get_proximity_to(a) < get_proximity_to(b) ? 0 : 1);
#endif
		}

		//
		_FORCE_INLINE_ bool intersects(const Volume &b) const {
#ifdef MATH_SSE2
			const __m128 min_and_max_x = _load_min_and_max_x();
			const __m128 other_min_and_max_x = b._load_min_and_max_x();
			const __m128 min_inside = _mm_cmple_ps(min_and_max_x, _get_max(other_min_and_max_x, b._load_max_yz()));
			const __m128 max_inside = _mm_cmpge_ps(_get_max(min_and_max_x, _load_max_yz()), other_min_and_max_x);
			return (_mm_movemask_ps(_mm_and_ps(min_inside, max_inside)) & 7) == 7;
#else
			return ((min.x <= b.max.x) &&
					(max.x >= b.min.x) &&
					(min.y <= b.max.y) &&
					(max.y >= b.min.y) &&
					(min.z <= b.max.z) &&
					(max.z >= b.min.z));
#endif
		}
	};

	// Same results as `AABB::intersects_convex_shape()`, but everything that doesn't depend on the volume is calculated only once.
	class ConvexShape {
#ifdef MATH_SSE2
		struct PlaneGroup {
			float normal[3][4];
			float d[4];
			float extents_sign[3][4]; // To get the corner of the volume that is the furthest behind the plane.
		};

		LocalVector<PlaneGroup> plane_groups;
		__m128 points_min;
		__m128 points_max;
		bool has_points = false;

	public:
		_FORCE_INLINE_ bool intersects(const Volume &p_volume) const {
			const __m128 min_and_max_x = p_volume._load_min_and_max_x();
			const __m128 size = _mm_sub_ps(Volume::_get_max(min_and_max_x, p_volume._load_max_yz()), min_and_max_x);
			const __m128 half_extents = _mm_mul_ps(size, _mm_set1_ps(0.5f));
			const __m128 center = _mm_add_ps(min_and_max_x, half_extents);

			// Check if all the points are fully separated from the volume on an axis.
			const __m128 separated = _mm_or_ps(_mm_cmpgt_ps(points_min, _mm_add_ps(center, half_extents)), _mm_cmplt_ps(points_max, _mm_sub_ps(center, half_extents)));
			if (!has_points || (_mm_movemask_ps(separated) & 7)) {
				return false;
			}

			const __m128 half_extents_x = _mm_shuffle_ps(half_extents, half_extents, _MM_SHUFFLE(0, 0, 0, 0));
			const __m128 half_extents_y = _mm_shuffle_ps(half_extents, half_extents, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 half_extents_z = _mm_shuffle_ps(half_extents, half_extents, _MM_SHUFFLE(2, 2, 2, 2));
			const __m128 center_x = _mm_shuffle_ps(center, center, _MM_SHUFFLE(0, 0, 0, 0));
			const __m128 center_y = _mm_shuffle_ps(center, center, _MM_SHUFFLE(1, 1, 1, 1));
			const __m128 center_z = _mm_shuffle_ps(center, center, _MM_SHUFFLE(2, 2, 2, 2));
			for (const PlaneGroup &group : plane_groups) {
				const __m128 x = _mm_mul_ps(_mm_loadu_ps(group.normal[0]), _mm_add_ps(_mm_xor_ps(half_extents_x, _mm_loadu_ps(group.extents_sign[0])), center_x));
				const __m128 y = _mm_mul_ps(_mm_loadu_ps(group.normal[1]), _mm_add_ps(_mm_xor_ps(half_extents_y, _mm_loadu_ps(group.extents_sign[1])), center_y));
				const __m128 z = _mm_mul_ps(_mm_loadu_ps(group.normal[2]), _mm_add_ps(_mm_xor_ps(half_extents_z, _mm_loadu_ps(group.extents_sign[2])), center_z));
				if (_mm_movemask_ps(_mm_cmpgt_ps(_mm_add_ps(_mm_add_ps(x, y), z), _mm_loadu_ps(group.d)))) {
					return false;
				}
			}
			return true;
		}

		ConvexShape(const Plane *p_planes, int p_plane_count, const Vector3 *p_points, int p_point_count) {
			const float inf = (float)Math::INF;
			plane_groups.reserve((p_plane_count + 3) / 4);
			for (int i = 0; i < p_plane_count; i += 4) {
				PlaneGroup group;
				for (int j = 0; j < 4; j++) {
					// No point is over the unused planes.
					const Plane plane = i + j < p_plane_count ? p_planes[i + j] : Plane(0, 0, 0, inf);
					for (int k = 0; k < 3; k++) {
						group.normal[k][j] = plane.normal[k];
						group.extents_sign[k][j] = plane.normal[k] > 0 ? -0.0f : 0.0f;
					}
					group.d[j] = plane.d;
				}
				plane_groups.push_back(group);
			}

			float bounds_min[4] = { inf, inf, inf, 0.0f };
			float bounds_max[4] = { -inf, -inf, -inf, 0.0f };
			for (int i = 0; i < p_point_count; i++) {
				for (int j = 0; j < 3; j++) {
					const float value = p_points[i].coord[j];
					if (Math::is_nan(value)) {
						// Never separated from the volume.
						bounds_min[j] = -inf;
						bounds_max[j] = inf;
					} else {
						bounds_min[j] = MIN(bounds_min[j], value);
						bounds_max[j] = MAX(bounds_max[j], value);
					}
				}
			}
			points_min = _mm_loadu_ps(bounds_min);
			points_max = _mm_loadu_ps(bounds_max);
			has_points = p_point_count > 0;
		}
#else
		const Plane *planes = nullptr;
		int plane_count = 0;
		const Vector3 *points = nullptr;
		int point_count = 0;

	public:
		_FORCE_INLINE_ bool intersects(const Volume &p_volume) const {
			return AABB(p_volume.min, p_volume.max - p_volume.min).intersects_convex_shape(planes, plane_count, points, point_count);
		}

		ConvexShape(const Plane *p_planes, int p_plane_count, const Vector3 *p_points, int p_point_count) :
				planes(p_planes), plane_count(p_plane_count), points(p_points), point_count(p_point_count) {
		}
#endif
	};

	struct Node {
		Volume volume;
		Node *parent = nullptr;
		union {
			Node *children[2];
			void *data;
		};

		_FORCE_INLINE_ bool is_leaf() const { return children[1] == nullptr; }
		_FORCE_INLINE_ bool is_internal() const { return (!is_leaf()); }

		_FORCE_INLINE_ int get_index_in_parent() const {
			ERR_FAIL_NULL_V(parent, 0);
			return (parent->children[1] == this) ? 1 : 0;
		}
		void get_max_depth(int depth, int &maxdepth) {
			if (is_internal()) {
				children[0]->get_max_depth(depth + 1, maxdepth);
				children[1]->get_max_depth(depth + 1, maxdepth);
			} else {
				maxdepth = MAX(maxdepth, depth);
			}
		}

		//
		int count_leaves() const {
			if (is_internal()) {
				return children[0]->count_leaves() + children[1]->count_leaves();
			} else {
				return (1);
			}
		}

		bool is_left_of_axis(const Vector3 &org, const Vector3 &axis) const {
			return axis.dot(volume.get_center() - org) <= 0;
		}

		Node() {
			children[0] = nullptr;
			children[1] = nullptr;
		}
	};

	PagedAllocator<Node> node_allocator;
	// Fields
	Node *bvh_root = nullptr;
	int lkhd = -1;
	int total_leaves = 0;
	uint32_t opath = 0;
	uint32_t index = 0;

	enum {
		ALLOCA_STACK_SIZE = 128
	};

	_FORCE_INLINE_ void _delete_node(Node *p_node);
	void _recurse_delete_node(Node *p_node);
	_FORCE_INLINE_ Node *_create_node(Node *p_parent, void *p_data);
	_FORCE_INLINE_ DynamicBVH::Node *_create_node_with_volume(Node *p_parent, const Volume &p_volume, void *p_data);
	_FORCE_INLINE_ void _insert_leaf(Node *p_root, Node *p_leaf);
	_FORCE_INLINE_ Node *_remove_leaf(Node *leaf);
	void _fetch_leaves(Node *p_root, LocalVector<Node *> &r_leaves, int p_depth = -1);
	static int _split(Node **leaves, int p_count, const Vector3 &p_org, const Vector3 &p_axis);
	static Volume _bounds(Node **leaves, int p_count);
	void _bottom_up(Node **leaves, int p_count);
	Node *_top_down(Node **leaves, int p_count, int p_bu_threshold);
	Node *_node_sort(Node *n, Node *&r);

	_FORCE_INLINE_ void _update(Node *leaf, int lookahead = -1);

	void _extract_leaves(Node *p_node, List<ID> *r_elements);

	_FORCE_INLINE_ bool _ray_aabb(const Vector3 &rayFrom, const Vector3 &rayInvDirection, const unsigned int raySign[3], const Vector3 bounds[2], real_t &tmin, real_t lambda_min, real_t lambda_max) {
		real_t tmax, tymin, tymax, tzmin, tzmax;
		tmin = (bounds[raySign[0]].x - rayFrom.x) * rayInvDirection.x;
		tmax = (bounds[1 - raySign[0]].x - rayFrom.x) * rayInvDirection.x;
		tymin = (bounds[raySign[1]].y - rayFrom.y) * rayInvDirection.y;
		tymax = (bounds[1 - raySign[1]].y - rayFrom.y) * rayInvDirection.y;

		if ((tmin > tymax) || (tymin > tmax)) {
			return false;
		}

		if (tymin > tmin) {
			tmin = tymin;
		}

		if (tymax < tmax) {
			tmax = tymax;
		}

		tzmin = (bounds[raySign[2]].z - rayFrom.z) * rayInvDirection.z;
		tzmax = (bounds[1 - raySign[2]].z - rayFrom.z) * rayInvDirection.z;

		if ((tmin > tzmax) || (tzmin > tmax)) {
			return false;
		}
		if (tzmin > tmin) {
			tmin = tzmin;
		}
		if (tzmax < tmax) {
			tmax = tzmax;
		}
		return ((tmin < lambda_max) && (tmax > lambda_min));
	}

public:
	// Methods
	void clear();
	bool is_empty() const { return (nullptr == bvh_root); }
	void optimize_bottom_up();
	void optimize_top_down(int bu_threshold = 128);
	void optimize_incremental(int passes);

	// Request the memory that's used for updating an element in advance. The element itself has to be loaded for the second one.
	static _FORCE_INLINE_ void prefetch(const ID &p_id) {
		prefetch_read(p_id.node);
	}
	static _FORCE_INLINE_ void prefetch_parent(const ID &p_id) {
		if (p_id.is_valid()) {
			prefetch_read(p_id.node->parent);
		}
	}
	ID insert(const AABB &p_box, void *p_userdata);
	bool update(const ID &p_id, const AABB &p_box);
	void remove(const ID &p_id);
	void get_elements(List<ID> *r_elements);

	int get_leaf_count() const;
	int get_max_depth() const;

	/* Discouraged, but works as a reference on how it must be used */
	struct DefaultQueryResult {
		virtual bool operator()(void *p_data) = 0; //return true whether you want to continue the query
		virtual ~DefaultQueryResult() {}
	};

	template <typename QueryResult>
	_FORCE_INLINE_ void aabb_query(const AABB &p_aabb, QueryResult &r_result);
	template <typename QueryResult>
	_FORCE_INLINE_ void convex_query(const Plane *p_planes, int p_plane_count, const Vector3 *p_points, int p_point_count, QueryResult &r_result);
	template <typename QueryResult>
	_FORCE_INLINE_ void ray_query(const Vector3 &p_from, const Vector3 &p_to, QueryResult &r_result);

	void set_index(uint32_t p_index);
	uint32_t get_index() const;

	~DynamicBVH();
};

template <typename QueryResult>
void DynamicBVH::aabb_query(const AABB &p_box, QueryResult &r_result) {
	if (!bvh_root) {
		return;
	}

	Volume volume;
	volume.min = p_box.position;
	volume.max = p_box.position + p_box.size;

	if (!(bvh_root->volume.intersects(volume))) {
		return;
	}

	const Node **alloca_stack = (const Node **)alloca(ALLOCA_STACK_SIZE * sizeof(const Node *));
	const Node **stack = alloca_stack;
	stack[0] = bvh_root;
	int32_t depth = 1;
	int32_t threshold = ALLOCA_STACK_SIZE - 2;

	LocalVector<const Node *> aux_stack; //only used in rare occasions when you run out of alloca memory because tree is too unbalanced. Should correct itself over time.

	// The stack only has nodes that intersect. Both children are checked at the same time, so the processor can load them at once.
	do {
		depth--;
		const Node *n = stack[depth];
		if (n->is_internal()) {
			if (depth > threshold) {
				if (aux_stack.is_empty()) {
					aux_stack.resize(ALLOCA_STACK_SIZE * 2);
					memcpy(aux_stack.ptr(), alloca_stack, ALLOCA_STACK_SIZE * sizeof(const Node *));
					alloca_stack = nullptr;
				} else {
					aux_stack.resize(aux_stack.size() * 2);
				}
				stack = aux_stack.ptr();
				threshold = aux_stack.size() - 2;
			}
			const Node *child_0 = n->children[0];
			const Node *child_1 = n->children[1];
			prefetch_read(child_1);
			if (child_0->volume.intersects(volume)) {
				stack[depth++] = child_0;
				prefetch_read(child_0->children[0]);
			}
			if (child_1->volume.intersects(volume)) {
				stack[depth++] = child_1;
				prefetch_read(child_1->children[0]);
			}
		} else {
			if (r_result(n->data)) {
				return;
			}
		}
	} while (depth > 0);
}

template <typename QueryResult>
void DynamicBVH::convex_query(const Plane *p_planes, int p_plane_count, const Vector3 *p_points, int p_point_count, QueryResult &r_result) {
	if (!bvh_root) {
		return;
	}

	//generate a volume anyway to improve pre-testing
	Volume volume;
	for (int i = 0; i < p_point_count; i++) {
		if (i == 0) {
			volume.min = p_points[0];
			volume.max = p_points[0];
		} else {
			volume.min = volume.min.min(p_points[i]);
			volume.max = volume.max.max(p_points[i]);
		}
	}

	const ConvexShape shape(p_planes, p_plane_count, p_points, p_point_count);

	if (!(bvh_root->volume.intersects(volume) && shape.intersects(bvh_root->volume))) {
		return;
	}

	const Node **alloca_stack = (const Node **)alloca(ALLOCA_STACK_SIZE * sizeof(const Node *));
	const Node **stack = alloca_stack;
	stack[0] = bvh_root;
	int32_t depth = 1;
	int32_t threshold = ALLOCA_STACK_SIZE - 2;

	LocalVector<const Node *> aux_stack; //only used in rare occasions when you run out of alloca memory because tree is too unbalanced. Should correct itself over time.

	// The stack only has nodes that intersect. Both children are checked at the same time, so the processor can load them at once.
	do {
		depth--;
		const Node *n = stack[depth];
		if (n->is_internal()) {
			if (depth > threshold) {
				if (aux_stack.is_empty()) {
					aux_stack.resize(ALLOCA_STACK_SIZE * 2);
					memcpy(aux_stack.ptr(), alloca_stack, ALLOCA_STACK_SIZE * sizeof(const Node *));
					alloca_stack = nullptr;
				} else {
					aux_stack.resize(aux_stack.size() * 2);
				}
				stack = aux_stack.ptr();
				threshold = aux_stack.size() - 2;
			}
			const Node *child_0 = n->children[0];
			const Node *child_1 = n->children[1];
			prefetch_read(child_1);
			if (child_0->volume.intersects(volume) && shape.intersects(child_0->volume)) {
				stack[depth++] = child_0;
				prefetch_read(child_0->children[0]);
			}
			if (child_1->volume.intersects(volume) && shape.intersects(child_1->volume)) {
				stack[depth++] = child_1;
				prefetch_read(child_1->children[0]);
			}
		} else {
			if (r_result(n->data)) {
				return;
			}
		}
	} while (depth > 0);
}
template <typename QueryResult>
void DynamicBVH::ray_query(const Vector3 &p_from, const Vector3 &p_to, QueryResult &r_result) {
	if (!bvh_root) {
		return;
	}

	Vector3 ray_dir = (p_to - p_from);
	ray_dir.normalize();

	///what about division by zero? --> just set rayDirection[i] to INF/B3_LARGE_FLOAT
	Vector3 inv_dir;
	inv_dir[0] = ray_dir[0] == real_t(0.0) ? real_t(1e20) : real_t(1.0) / ray_dir[0];
	inv_dir[1] = ray_dir[1] == real_t(0.0) ? real_t(1e20) : real_t(1.0) / ray_dir[1];
	inv_dir[2] = ray_dir[2] == real_t(0.0) ? real_t(1e20) : real_t(1.0) / ray_dir[2];
	unsigned int signs[3] = { inv_dir[0] < 0.0, inv_dir[1] < 0.0, inv_dir[2] < 0.0 };

	real_t lambda_max = ray_dir.dot(p_to - p_from);

	Vector3 bounds[2];

	const Node **alloca_stack = (const Node **)alloca(ALLOCA_STACK_SIZE * sizeof(const Node *));
	const Node **stack = alloca_stack;
	stack[0] = bvh_root;
	int32_t depth = 1;
	int32_t threshold = ALLOCA_STACK_SIZE - 2;

	LocalVector<const Node *> aux_stack; //only used in rare occasions when you run out of alloca memory because tree is too unbalanced. Should correct itself over time.

	do {
		depth--;
		const Node *node = stack[depth];
		bounds[0] = node->volume.min;
		bounds[1] = node->volume.max;
		real_t tmin = 1.f, lambda_min = 0.f;
		unsigned int result1 = false;
		result1 = _ray_aabb(p_from, inv_dir, signs, bounds, tmin, lambda_min, lambda_max);
		if (result1) {
			if (node->is_internal()) {
				if (depth > threshold) {
					if (aux_stack.is_empty()) {
						aux_stack.resize(ALLOCA_STACK_SIZE * 2);
						memcpy(aux_stack.ptr(), alloca_stack, ALLOCA_STACK_SIZE * sizeof(const Node *));
						alloca_stack = nullptr;
					} else {
						aux_stack.resize(aux_stack.size() * 2);
					}
					stack = aux_stack.ptr();
					threshold = aux_stack.size() - 2;
				}
				stack[depth++] = node->children[0];
				stack[depth++] = node->children[1];
			} else {
				if (r_result(node->data)) {
					return;
				}
			}
		}
	} while (depth > 0);
}
