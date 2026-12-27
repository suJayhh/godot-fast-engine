/**************************************************************************/
/*  delaunay_3d.h                                                         */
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
#include "core/math/projection.h"
#include "core/math/vector3.h"
#include "core/math/vector3i.h"
#include "core/templates/a_hash_map.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"
#include "core/templates/paged_allocator.h"
#include "core/templates/vector.h"

#include <thirdparty/misc/r128.h>

class Delaunay3D {
	struct Simplex;

	enum {
		ACCEL_GRID_SIZE = 16,
		QUANTIZATION_MAX = 1 << 16 // A power of two smaller than the 23 bit significand of a float.
	};

	struct GridList;

	// An element of the list of simplices touching a cell of the grid.
	struct GridElement {
		Simplex *simplex;
		GridElement *prev;
		GridElement *next;
		GridList *list;
	};

	struct GridList {
		GridElement *first = nullptr;
		GridElement *last = nullptr;

		_FORCE_INLINE_ void push_back(GridElement *p_element) {
			p_element->list = this;
			p_element->prev = last;
			p_element->next = nullptr;
			if (last) {
				last->next = p_element;
			} else {
				first = p_element;
			}
			last = p_element;
		}

		_FORCE_INLINE_ void erase(GridElement *p_element) {
			if (p_element->prev) {
				p_element->prev->next = p_element->next;
			} else {
				first = p_element->next;
			}
			if (p_element->next) {
				p_element->next->prev = p_element->prev;
			} else {
				last = p_element->prev;
			}
		}
	};

	struct Simplex {
		uint32_t points[4];
		R128 circum_center_x;
		R128 circum_center_y;
		R128 circum_center_z;
		R128 circum_r2;

		// The same as above, used to avoid the slow 128 bits math unless the point is too close to the sphere.
		double center_x;
		double center_y;
		double center_z;
		double r2;
		double r2_margin;

		// All the elements are allocated together.
		GridElement *grid_elements = nullptr;
		uint32_t grid_element_count = 0;

		Simplex *prev = nullptr;
		Simplex *next = nullptr;

		_FORCE_INLINE_ Simplex() {}
		_FORCE_INLINE_ Simplex(uint32_t p_a, uint32_t p_b, uint32_t p_c, uint32_t p_d) {
			points[0] = p_a;
			points[1] = p_b;
			points[2] = p_c;
			points[3] = p_d;
		}
	};

	struct Triangle {
		uint32_t triangle[3];
		bool bad = false;
		_FORCE_INLINE_ bool operator==(const Triangle &p_triangle) const {
			return triangle[0] == p_triangle.triangle[0] && triangle[1] == p_triangle.triangle[1] && triangle[2] == p_triangle.triangle[2];
		}

		_FORCE_INLINE_ Triangle() {}
		_FORCE_INLINE_ Triangle(uint32_t p_a, uint32_t p_b, uint32_t p_c) {
			if (p_a > p_b) {
				SWAP(p_a, p_b);
			}
			if (p_b > p_c) {
				SWAP(p_b, p_c);
			}
			if (p_a > p_b) {
				SWAP(p_a, p_b);
			}

			triangle[0] = p_a;
			triangle[1] = p_b;
			triangle[2] = p_c;
		}
	};

	struct TriangleHasher {
		_FORCE_INLINE_ static uint32_t hash(const Triangle &p_triangle) {
			uint32_t h = hash_djb2_one_32(p_triangle.triangle[0]);
			h = hash_djb2_one_32(p_triangle.triangle[1], h);
			return hash_fmix32(hash_djb2_one_32(p_triangle.triangle[2], h));
		}
	};

	_FORCE_INLINE_ static void circum_sphere_compute(const Vector3 *p_points, Simplex *p_simplex) {
		// The only part in the algorithm where there may be precision errors is this one,
		// so ensure that we do it with the maximum precision possible.

		R128 v0_x = p_points[p_simplex->points[0]].x;
		R128 v0_y = p_points[p_simplex->points[0]].y;
		R128 v0_z = p_points[p_simplex->points[0]].z;
		R128 v1_x = p_points[p_simplex->points[1]].x;
		R128 v1_y = p_points[p_simplex->points[1]].y;
		R128 v1_z = p_points[p_simplex->points[1]].z;
		R128 v2_x = p_points[p_simplex->points[2]].x;
		R128 v2_y = p_points[p_simplex->points[2]].y;
		R128 v2_z = p_points[p_simplex->points[2]].z;
		R128 v3_x = p_points[p_simplex->points[3]].x;
		R128 v3_y = p_points[p_simplex->points[3]].y;
		R128 v3_z = p_points[p_simplex->points[3]].z;

		// Create the rows of our "unrolled" 3x3 matrix.
		R128 row1_x = v1_x - v0_x;
		R128 row1_y = v1_y - v0_y;
		R128 row1_z = v1_z - v0_z;

		R128 row2_x = v2_x - v0_x;
		R128 row2_y = v2_y - v0_y;
		R128 row2_z = v2_z - v0_z;

		R128 row3_x = v3_x - v0_x;
		R128 row3_y = v3_y - v0_y;
		R128 row3_z = v3_z - v0_z;

		R128 sq_length1 = row1_x * row1_x + row1_y * row1_y + row1_z * row1_z;
		R128 sq_length2 = row2_x * row2_x + row2_y * row2_y + row2_z * row2_z;
		R128 sq_length3 = row3_x * row3_x + row3_y * row3_y + row3_z * row3_z;

		// Compute the determinant of said matrix.
		R128 determinant = row1_x * (row2_y * row3_z - row3_y * row2_z) - row2_x * (row1_y * row3_z - row3_y * row1_z) + row3_x * (row1_y * row2_z - row2_y * row1_z);

		// Compute the volume of the tetrahedron, and precompute a scalar quantity for reuse in the formula.
		R128 volume = determinant / R128(6.f);
		R128 i12volume = R128(1.f) / (volume * R128(12.f));

		R128 center_x = v0_x + i12volume * ((row2_y * row3_z - row3_y * row2_z) * sq_length1 - (row1_y * row3_z - row3_y * row1_z) * sq_length2 + (row1_y * row2_z - row2_y * row1_z) * sq_length3);
		R128 center_y = v0_y + i12volume * (-(row2_x * row3_z - row3_x * row2_z) * sq_length1 + (row1_x * row3_z - row3_x * row1_z) * sq_length2 - (row1_x * row2_z - row2_x * row1_z) * sq_length3);
		R128 center_z = v0_z + i12volume * ((row2_x * row3_y - row3_x * row2_y) * sq_length1 - (row1_x * row3_y - row3_x * row1_y) * sq_length2 + (row1_x * row2_y - row2_x * row1_y) * sq_length3);

		// Once we know the center, the radius is clearly the distance to any vertex.
		R128 rel1_x = center_x - v0_x;
		R128 rel1_y = center_y - v0_y;
		R128 rel1_z = center_z - v0_z;

		R128 radius1 = rel1_x * rel1_x + rel1_y * rel1_y + rel1_z * rel1_z;

		p_simplex->circum_center_x = center_x;
		p_simplex->circum_center_y = center_y;
		p_simplex->circum_center_z = center_z;
		p_simplex->circum_r2 = radius1;

		p_simplex->center_x = double(center_x);
		p_simplex->center_y = double(center_y);
		p_simplex->center_z = double(center_z);
		p_simplex->r2 = double(radius1);

		// Several orders of magnitude more than the possible error of doing the operations below with doubles.
		// The limit is far away from the range of `R128`, so there can't be overflows either.
		const double limit = 1 << 20;
		if (Math::abs(p_simplex->center_x) < limit && Math::abs(p_simplex->center_y) < limit && Math::abs(p_simplex->center_z) < limit && p_simplex->r2 >= 0.0 && p_simplex->r2 < limit * limit) {
			const double scale = 1.0 + Math::abs(p_simplex->center_x) + Math::abs(p_simplex->center_y) + Math::abs(p_simplex->center_z);
			p_simplex->r2_margin = 0.000000001 + (scale * scale + p_simplex->r2) * 0.000000000001;
		} else {
			p_simplex->r2_margin = INFINITY; // Always use the 128 bits math.
		}
	}

	_FORCE_INLINE_ static bool simplex_contains(const Vector3 *p_points, const Simplex &p_simplex, uint32_t p_vertex) {
		{
			const double rel_x = p_simplex.center_x - p_points[p_vertex].x;
			const double rel_y = p_simplex.center_y - p_points[p_vertex].y;
			const double rel_z = p_simplex.center_z - p_points[p_vertex].z;
			const double difference = rel_x * rel_x + rel_y * rel_y + rel_z * rel_z - p_simplex.r2;
			if (difference > p_simplex.r2_margin) {
				return false;
			}
			if (difference < -p_simplex.r2_margin) {
				return true;
			}
		}

		R128 v_x = p_points[p_vertex].x;
		R128 v_y = p_points[p_vertex].y;
		R128 v_z = p_points[p_vertex].z;

		R128 rel2_x = p_simplex.circum_center_x - v_x;
		R128 rel2_y = p_simplex.circum_center_y - v_y;
		R128 rel2_z = p_simplex.circum_center_z - v_z;

		R128 radius2 = rel2_x * rel2_x + rel2_y * rel2_y + rel2_z * rel2_z;

		return radius2 < (p_simplex.circum_r2 - R128(0.0000000001));
		// When this tolerance is too big, it can result in overlapping simplices.
		// When it's too small, large amounts of planar simplices are created.
	}

	static bool simplex_is_coplanar(const Vector3 *p_points, const Simplex &p_simplex) {
		// Checking every possible distance like this is overkill, but only checking
		// one is not enough. If the simplex is almost planar then the vectors p1-p2
		// and p1-p3 can be practically collinear, which makes Plane unreliable.
		for (uint32_t i = 0; i < 4; i++) {
			Plane p(p_points[p_simplex.points[i]], p_points[p_simplex.points[(i + 1) % 4]], p_points[p_simplex.points[(i + 2) % 4]]);
			// This tolerance should not be smaller than the one used with
			// Plane::has_point() when creating the LightmapGI probe BSP tree.
			if (Math::abs(p.distance_to(p_points[p_simplex.points[(i + 3) % 4]])) < 0.001) {
				return true;
			}
		}

		return false;
	}

public:
	struct OutputSimplex {
		uint32_t points[4];
	};

	static Vector<OutputSimplex> tetrahedralize(const Vector<Vector3> &p_points) {
		uint32_t point_count = p_points.size();
		Vector3 *points = (Vector3 *)memalloc(sizeof(Vector3) * (point_count + 4));
		const Vector3 *src_points = p_points.ptr();
		Vector3 proportions;

		{
			AABB rect;
			for (uint32_t i = 0; i < point_count; i++) {
				Vector3 point = src_points[i];
				if (i == 0) {
					rect.position = point;
				} else {
					rect.expand_to(point);
				}
			}

			real_t longest_axis = rect.size[rect.get_longest_axis_index()];
			proportions = Vector3(longest_axis, longest_axis, longest_axis) / rect.size;

			for (uint32_t i = 0; i < point_count; i++) {
				// Scale points to the unit cube to better utilize R128 precision
				// and quantize to stabilize triangulation over a wide range of
				// distances.
				points[i] = Vector3(Vector3i((src_points[i] - rect.position) / longest_axis * QUANTIZATION_MAX)) / QUANTIZATION_MAX;
			}

			const real_t delta_max = Math::sqrt(2.0) * 100.0;
			Vector3 center = Vector3(0.5, 0.5, 0.5);

			// The larger the root simplex is, the more likely it is that the
			// triangulation is convex. If it's not absolutely huge, there can
			// be missing simplices that are not created for the outermost faces
			// of the point cloud if the point density is very low there.
			points[point_count + 0] = center + Vector3(0, 1, 0) * delta_max;
			points[point_count + 1] = center + Vector3(0, -1, 1) * delta_max;
			points[point_count + 2] = center + Vector3(1, -1, -1) * delta_max;
			points[point_count + 3] = center + Vector3(-1, -1, -1) * delta_max;
		}

		GridList acceleration_grid[ACCEL_GRID_SIZE][ACCEL_GRID_SIZE][ACCEL_GRID_SIZE];

		const auto add_to_grid = [&acceleration_grid](Simplex *p_simplex, const Vector3i &p_from, const Vector3i &p_to) {
			const Vector3i size = (p_to - p_from + Vector3i(1, 1, 1)).maxi(0);
			p_simplex->grid_element_count = size.x * size.y * size.z;
			if (p_simplex->grid_element_count == 0) {
				return;
			}
			p_simplex->grid_elements = (GridElement *)memalloc(sizeof(GridElement) * p_simplex->grid_element_count);

			GridElement *element = p_simplex->grid_elements;
			for (int32_t x = p_from.x; x <= p_to.x; x++) {
				for (int32_t y = p_from.y; y <= p_to.y; y++) {
					for (int32_t z = p_from.z; z <= p_to.z; z++) {
						element->simplex = p_simplex;
						acceleration_grid[x][y][z].push_back(element);
						element++;
					}
				}
			}
		};

		PagedAllocator<Simplex> simplex_allocator;
		Simplex *first_simplex = nullptr;
		Simplex *last_simplex = nullptr;
		uint32_t simplex_count = 0;

		const auto add_simplex = [&](uint32_t p_a, uint32_t p_b, uint32_t p_c, uint32_t p_d) {
			Simplex *simplex = simplex_allocator.alloc(p_a, p_b, p_c, p_d);
			simplex->prev = last_simplex;
			if (last_simplex) {
				last_simplex->next = simplex;
			} else {
				first_simplex = simplex;
			}
			last_simplex = simplex;
			simplex_count++;
			return simplex;
		};

		const auto free_simplex = [&](Simplex *p_simplex) {
			if (p_simplex->grid_elements) {
				memfree(p_simplex->grid_elements);
			}
			simplex_allocator.free(p_simplex);
		};

		{
			//create root simplex
			Simplex *root = add_simplex(point_count + 0, point_count + 1, point_count + 2, point_count + 3);
			add_to_grid(root, Vector3i(0, 0, 0), Vector3i(ACCEL_GRID_SIZE - 1, ACCEL_GRID_SIZE - 1, ACCEL_GRID_SIZE - 1));
			circum_sphere_compute(points, root);
		}

		// Only the last one of the points which are in the same place is used.
		LocalVector<bool> unique_points;
		unique_points.resize(point_count);
		{
			HashSet<Vector3> used_points;
			used_points.reserve(point_count);
			for (uint32_t i = point_count; i-- > 0;) {
				unique_points[i] = !used_points.has(points[i]);
				if (unique_points[i]) {
					used_points.insert(points[i]);
				}
			}
		}

		AHashMap<Triangle, uint32_t, TriangleHasher> triangles_inserted;
		LocalVector<Triangle> triangles;

		for (uint32_t i = 0; i < point_count; i++) {
			if (!unique_points[i]) {
				continue;
			}

			Vector3i grid_pos = Vector3i(points[i] * proportions * ACCEL_GRID_SIZE);
			grid_pos = grid_pos.clampi(0, ACCEL_GRID_SIZE - 1);

			for (GridElement *E = acceleration_grid[grid_pos.x][grid_pos.y][grid_pos.z].first; E;) {
				GridElement *N = E->next; //may be deleted

				Simplex *simplex = E->simplex;

				if (simplex_contains(points, *simplex, i)) {
					static const uint32_t triangle_order[4][3] = {
						{ 0, 1, 2 },
						{ 0, 1, 3 },
						{ 0, 2, 3 },
						{ 1, 2, 3 },
					};

					for (uint32_t k = 0; k < 4; k++) {
						Triangle t = Triangle(simplex->points[triangle_order[k][0]], simplex->points[triangle_order[k][1]], simplex->points[triangle_order[k][2]]);
						uint32_t *p = triangles_inserted.getptr(t);
						if (p) {
							// This Delaunay implementation uses the Bowyer-Watson algorithm.
							// The rule is that you don't reuse any triangles that were
							// shared by any of the retriangulated simplices.
							triangles[*p].bad = true;
						} else {
							triangles_inserted.insert(t, triangles.size());
							triangles.push_back(t);
						}
					}

					if (simplex->prev) {
						simplex->prev->next = simplex->next;
					} else {
						first_simplex = simplex->next;
					}
					if (simplex->next) {
						simplex->next->prev = simplex->prev;
					} else {
						last_simplex = simplex->prev;
					}
					simplex_count--;

					for (uint32_t k = 0; k < simplex->grid_element_count; k++) {
						GridElement *element = &simplex->grid_elements[k];
						element->list->erase(element);
					}
					free_simplex(simplex);
				}
				E = N;
			}

			for (const Triangle &triangle : triangles) {
				if (triangle.bad) {
					continue;
				}
				Simplex *new_simplex = add_simplex(triangle.triangle[0], triangle.triangle[1], triangle.triangle[2], i);
				circum_sphere_compute(points, new_simplex);
				{
					Vector3 center;
					center.x = double(new_simplex->circum_center_x);
					center.y = double(new_simplex->circum_center_y);
					center.z = double(new_simplex->circum_center_z);

					const real_t radius2 = Math::sqrt(double(new_simplex->circum_r2)) + 0.0001;
					Vector3 extents = Vector3(radius2, radius2, radius2);
					Vector3i from = Vector3i((center - extents) * proportions * ACCEL_GRID_SIZE);
					Vector3i to = Vector3i((center + extents) * proportions * ACCEL_GRID_SIZE);
					from = from.clampi(0, ACCEL_GRID_SIZE - 1);
					to = to.clampi(0, ACCEL_GRID_SIZE - 1);

					add_to_grid(new_simplex, from, to);
				}
			}

			triangles.clear();
			triangles_inserted.clear();
		}

		Vector<OutputSimplex> ret_simplices;
		ret_simplices.resize(simplex_count);
		OutputSimplex *ret_simplicesw = ret_simplices.ptrw();
		uint32_t simplices_written = 0;

		for (Simplex *simplex = first_simplex, *next_simplex = nullptr; simplex; simplex = next_simplex) {
			next_simplex = simplex->next;

			bool invalid = false;
			for (int j = 0; j < 4; j++) {
				if (simplex->points[j] >= point_count) {
					invalid = true;
					break;
				}
			}
			if (invalid || simplex_is_coplanar(src_points, *simplex)) {
				free_simplex(simplex);
				continue;
			}

			ret_simplicesw[simplices_written].points[0] = simplex->points[0];
			ret_simplicesw[simplices_written].points[1] = simplex->points[1];
			ret_simplicesw[simplices_written].points[2] = simplex->points[2];
			ret_simplicesw[simplices_written].points[3] = simplex->points[3];
			simplices_written++;
			free_simplex(simplex);
		}

		ret_simplices.resize(simplices_written);

		memfree(points);

		return ret_simplices;
	}
};
