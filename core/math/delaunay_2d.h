/**************************************************************************/
/*  delaunay_2d.h                                                         */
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

#include "core/math/rect2.h"
#include "core/math/simd_config.h"
#include "core/templates/local_vector.h"
#include "core/templates/vector.h"

class Delaunay2D {
public:
	struct Triangle {
		int points[3];
		Vector2 circum_center;
		real_t circum_radius_squared;
		Triangle() {}
		Triangle(int p_a, int p_b, int p_c) {
			points[0] = p_a;
			points[1] = p_b;
			points[2] = p_c;
		}
	};

	struct Edge {
		int points[2];
		bool bad = false;
		Edge() {}
		Edge(int p_a, int p_b) {
			// Store indices in a sorted manner to avoid having to check both orientations later.
			if (p_a > p_b) {
				points[0] = p_b;
				points[1] = p_a;
			} else {
				points[0] = p_a;
				points[1] = p_b;
			}
		}
	};

	static Triangle create_triangle(const Vector<Vector2> &p_vertices, int p_a, int p_b, int p_c) {
		Triangle triangle = Triangle(p_a, p_b, p_c);

		// Get the values of the circumcircle and store them inside the triangle object.
		Vector2 a = p_vertices[p_b] - p_vertices[p_a];
		Vector2 b = p_vertices[p_c] - p_vertices[p_a];

		Vector2 O = (b * a.length_squared() - a * b.length_squared()).orthogonal() / (a.cross(b) * 2.0f);

		triangle.circum_radius_squared = O.length_squared();
		triangle.circum_center = O + p_vertices[p_a];

		return triangle;
	}

private:
	// The circumcircles are apart from the triangles, as going through all of them for each point is most of the work.
	struct Circumcircles {
		LocalVector<real_t> center_x;
		LocalVector<real_t> center_y;
		LocalVector<real_t> radius_squared; // Negative for the deleted ones, so they can't contain any point.
	};

	// Adds the indices of the circumcircles containing the point to `r_indices`, starting from the last one.
	static void find_circumcircles(const Circumcircles &p_circles, const Vector2 &p_point, LocalVector<int> &r_indices) {
		const real_t *center_x = p_circles.center_x.ptr();
		const real_t *center_y = p_circles.center_y.ptr();
		const real_t *radius_squared = p_circles.radius_squared.ptr();

		int i = p_circles.center_x.size();

#ifdef MATH_SSE2
		const __m128 point_x = _mm_set1_ps(p_point.x);
		const __m128 point_y = _mm_set1_ps(p_point.y);

		while (i >= 16) {
			i -= 16;

			__m128i inside[4];
			for (int j = 0; j < 4; j++) {
				const int from = i + j * 4;
				const __m128 x = _mm_sub_ps(_mm_loadu_ps(center_x + from), point_x);
				const __m128 y = _mm_sub_ps(_mm_loadu_ps(center_y + from), point_y);
				const __m128 distance_squared = _mm_add_ps(_mm_mul_ps(x, x), _mm_mul_ps(y, y));
				inside[j] = _mm_castps_si128(_mm_cmplt_ps(distance_squared, _mm_loadu_ps(radius_squared + from)));
			}

			const int mask = _mm_movemask_epi8(_mm_packs_epi16(_mm_packs_epi32(inside[0], inside[1]), _mm_packs_epi32(inside[2], inside[3])));
			if (mask != 0) {
				for (int j = 15; j >= 0; j--) {
					if (mask & (1 << j)) {
						r_indices.push_back(i + j);
					}
				}
			}
		}
#endif

		while (i > 0) {
			i--;
			const real_t x = center_x[i] - p_point.x;
			const real_t y = center_y[i] - p_point.y;
			if (x * x + y * y < radius_squared[i]) {
				r_indices.push_back(i);
			}
		}
	}

public:
	static Vector<Triangle> triangulate(const Vector<Vector2> &p_points) {
		Vector<Vector2> points = p_points;

		int point_count = p_points.size();
		if (point_count <= 2) {
			return Vector<Triangle>();
		}

		// Get a bounding rectangle.
		Rect2 rect = Rect2(p_points[0], Size2());
		for (int i = 1; i < point_count; i++) {
			rect.expand_to(p_points[i]);
		}

		real_t delta_max = MAX(rect.size.width, rect.size.height);
		Vector2 center = rect.get_center();

		// Construct a bounding triangle around the rectangle.
		points.push_back(Vector2(center.x - delta_max * 16, center.y - delta_max));
		points.push_back(Vector2(center.x, center.y + delta_max * 16));
		points.push_back(Vector2(center.x + delta_max * 16, center.y - delta_max));

		// The deleted triangles stay in the list until there are too many of them. The order of the others never changes.
		LocalVector<Triangle> triangles;
		Circumcircles circles;
		uint32_t deleted_count = 0;

		const auto add_triangle = [&](const Triangle &p_triangle) {
			triangles.push_back(p_triangle);
			circles.center_x.push_back(p_triangle.circum_center.x);
			circles.center_y.push_back(p_triangle.circum_center.y);
			circles.radius_squared.push_back(p_triangle.circum_radius_squared);
		};

		add_triangle(create_triangle(points, point_count + 0, point_count + 1, point_count + 2));

		LocalVector<int> found;
		LocalVector<Edge> polygon;

		for (int i = 0; i < point_count; i++) {
			found.clear();
			polygon.clear();

			// Save the edges of the triangles whose circumcircles contain the i-th vertex. Delete the triangles themselves.
			find_circumcircles(circles, points[i], found);
			for (const int index : found) {
				const Triangle &triangle = triangles[index];
				polygon.push_back(Edge(triangle.points[0], triangle.points[1]));
				polygon.push_back(Edge(triangle.points[1], triangle.points[2]));
				polygon.push_back(Edge(triangle.points[2], triangle.points[0]));

				circles.radius_squared[index] = -1;
			}
			deleted_count += found.size();

			if (deleted_count > 32 && deleted_count > triangles.size() / 8) {
				uint32_t kept_count = 0;
				for (uint32_t j = 0; j < triangles.size(); j++) {
					if (circles.radius_squared[j] == -1) {
						continue;
					}
					triangles[kept_count] = triangles[j];
					circles.center_x[kept_count] = circles.center_x[j];
					circles.center_y[kept_count] = circles.center_y[j];
					circles.radius_squared[kept_count] = circles.radius_squared[j];
					kept_count++;
				}
				triangles.resize(kept_count);
				circles.center_x.resize(kept_count);
				circles.center_y.resize(kept_count);
				circles.radius_squared.resize(kept_count);
				deleted_count = 0;
			}

			// Create a triangle for every unique edge.
			const uint32_t edge_count = polygon.size();
			Edge *edges = polygon.ptr();
			for (uint32_t j = 0; j < edge_count; j++) {
				if (edges[j].bad) {
					continue;
				}

				for (uint32_t k = j + 1; k < edge_count; k++) {
					// Compare the edges.
					if (edges[k].points[0] == edges[j].points[0] && edges[k].points[1] == edges[j].points[1]) {
						edges[j].bad = true;
						edges[k].bad = true;

						break; // Since no more than two triangles can share an edge, no more than two edges can share vertices.
					}
				}

				// Create triangles out of good edges.
				if (!edges[j].bad) {
					add_triangle(create_triangle(points, edges[j].points[0], edges[j].points[1], i));
				}
			}
		}

		// Filter out the deleted triangles, and the ones containing vertices of the bounding triangle.
		Vector<Triangle> result;
		result.resize(triangles.size());
		Triangle *result_ptrw = result.ptrw();
		int preserved_count = 0;
		for (uint32_t i = 0; i < triangles.size(); i++) {
			const Triangle &triangle = triangles[i];
			if (circles.radius_squared[i] != -1 && !(triangle.points[0] >= point_count || triangle.points[1] >= point_count || triangle.points[2] >= point_count)) {
				result_ptrw[preserved_count] = triangle;
				preserved_count++;
			}
		}
		result.resize(preserved_count);

		return result;
	}
};
