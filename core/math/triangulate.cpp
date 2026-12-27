/**************************************************************************/
/*  triangulate.cpp                                                       */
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

#include "triangulate.h"

#include "core/math/simd_config.h"
#include "core/templates/local_vector.h"

real_t Triangulate::get_area(const Vector<Vector2> &contour) {
	int n = contour.size();
	const Vector2 *c = &contour[0];

	real_t A = 0.0;

	for (int p = n - 1, q = 0; q < n; p = q++) {
		A += c[p].cross(c[q]);
	}
	return A * 0.5f;
}

/* `is_inside_triangle` decides if a point P is inside the triangle
 * defined by A, B, C. */
bool Triangulate::is_inside_triangle(real_t Ax, real_t Ay,
		real_t Bx, real_t By,
		real_t Cx, real_t Cy,
		real_t Px, real_t Py,
		bool include_edges) {
	real_t ax, ay, bx, by, cx, cy, apx, apy, bpx, bpy, cpx, cpy;
	real_t cCROSSap, bCROSScp, aCROSSbp;

	ax = Cx - Bx;
	ay = Cy - By;
	bx = Ax - Cx;
	by = Ay - Cy;
	cx = Bx - Ax;
	cy = By - Ay;
	apx = Px - Ax;
	apy = Py - Ay;
	bpx = Px - Bx;
	bpy = Py - By;
	cpx = Px - Cx;
	cpy = Py - Cy;

	aCROSSbp = ax * bpy - ay * bpx;
	cCROSSap = cx * apy - cy * apx;
	bCROSScp = bx * cpy - by * cpx;

	if (include_edges) {
		return ((aCROSSbp > 0.0f) && (bCROSScp > 0.0f) && (cCROSSap > 0.0f));
	} else {
		return ((aCROSSbp >= 0.0f) && (bCROSScp >= 0.0f) && (cCROSSap >= 0.0f));
	}
}

bool Triangulate::snip(const Vector2 *p_vertices, int u, int v, int w, int n, bool relaxed) {
	const Vector2 A = p_vertices[u];
	const Vector2 B = p_vertices[v];
	const Vector2 C = p_vertices[w];

	// It can happen that the triangulation ends up with three aligned vertices to deal with.
	// In this scenario, making the check below strict may reject the possibility of
	// forming a last triangle with these aligned vertices, preventing the triangulation
	// from completing.
	// To avoid that we allow zero-area triangles if all else failed.
	float threshold = relaxed ? -CMP_EPSILON : CMP_EPSILON;

	if (threshold > (((B.x - A.x) * (C.y - A.y)) - ((B.y - A.y) * (C.x - A.x)))) {
		return false;
	}

	int p = 0;

#ifdef MATH_SSE2
	// This does the same as `is_inside_triangle()`, for four points at once.
	const __m128 a_x = _mm_set1_ps(A.x);
	const __m128 a_y = _mm_set1_ps(A.y);
	const __m128 b_x = _mm_set1_ps(B.x);
	const __m128 b_y = _mm_set1_ps(B.y);
	const __m128 c_x = _mm_set1_ps(C.x);
	const __m128 c_y = _mm_set1_ps(C.y);
	const __m128 edge_a_x = _mm_sub_ps(c_x, b_x);
	const __m128 edge_a_y = _mm_sub_ps(c_y, b_y);
	const __m128 edge_b_x = _mm_sub_ps(a_x, c_x);
	const __m128 edge_b_y = _mm_sub_ps(a_y, c_y);
	const __m128 edge_c_x = _mm_sub_ps(b_x, a_x);
	const __m128 edge_c_y = _mm_sub_ps(b_y, a_y);
	const __m128 zero = _mm_setzero_ps();

	for (; p + 4 <= n; p += 4) {
		const __m128 points_01 = _mm_loadu_ps(&p_vertices[p].x);
		const __m128 points_23 = _mm_loadu_ps(&p_vertices[p + 2].x);
		const __m128 p_x = _mm_shuffle_ps(points_01, points_23, _MM_SHUFFLE(2, 0, 2, 0));
		const __m128 p_y = _mm_shuffle_ps(points_01, points_23, _MM_SHUFFLE(3, 1, 3, 1));

		const __m128 a_cross_bp = _mm_sub_ps(_mm_mul_ps(edge_a_x, _mm_sub_ps(p_y, b_y)), _mm_mul_ps(edge_a_y, _mm_sub_ps(p_x, b_x)));
		const __m128 c_cross_ap = _mm_sub_ps(_mm_mul_ps(edge_c_x, _mm_sub_ps(p_y, a_y)), _mm_mul_ps(edge_c_y, _mm_sub_ps(p_x, a_x)));
		const __m128 b_cross_cp = _mm_sub_ps(_mm_mul_ps(edge_b_x, _mm_sub_ps(p_y, c_y)), _mm_mul_ps(edge_b_y, _mm_sub_ps(p_x, c_x)));

		__m128 inside;
		if (relaxed) {
			inside = _mm_and_ps(_mm_and_ps(_mm_cmpgt_ps(a_cross_bp, zero), _mm_cmpgt_ps(b_cross_cp, zero)), _mm_cmpgt_ps(c_cross_ap, zero));
		} else {
			inside = _mm_and_ps(_mm_and_ps(_mm_cmpge_ps(a_cross_bp, zero), _mm_cmpge_ps(b_cross_cp, zero)), _mm_cmpge_ps(c_cross_ap, zero));
		}

		const int mask = _mm_movemask_ps(inside);
		if (mask != 0) {
			for (int i = 0; i < 4; i++) {
				if ((mask & (1 << i)) && p + i != u && p + i != v && p + i != w) {
					return false;
				}
			}
		}
	}
#endif

	for (; p < n; p++) {
		if ((p == u) || (p == v) || (p == w)) {
			continue;
		}
		if (is_inside_triangle(A.x, A.y, B.x, B.y, C.x, C.y, p_vertices[p].x, p_vertices[p].y, relaxed)) {
			return false;
		}
	}

	return true;
}

bool Triangulate::triangulate(const Vector<Vector2> &contour, Vector<int> &result) {
	/* allocate and initialize list of Vertices in polygon */

	int n = contour.size();
	if (n < 3) {
		return false;
	}

	// The indices of the vertices, and a copy of the vertices in that same order.
	LocalVector<int> V;
	V.resize(n);
	LocalVector<Vector2> vertices;
	vertices.resize(n);

	/* we want a counter-clockwise polygon in V */

	if (0.0f < get_area(contour)) {
		for (int v = 0; v < n; v++) {
			V[v] = v;
		}
	} else {
		for (int v = 0; v < n; v++) {
			V[v] = (n - 1) - v;
		}
	}

	const Vector2 *contour_ptr = contour.ptr();
	for (int v = 0; v < n; v++) {
		vertices[v] = contour_ptr[V[v]];
	}

	bool relaxed = false;

	int nv = n;

	/*  remove nv-2 Vertices, creating 1 triangle every time */
	int count = 2 * nv; /* error detection */

	for (int v = nv - 1; nv > 2;) {
		/* if we loop, it is probably a non-simple polygon */
		if (0 >= (count--)) {
			if (relaxed) {
				//** Triangulate: ERROR - probable bad polygon!
				return false;
			} else {
				// There may be aligned vertices that the strict
				// checks prevent from triangulating. In this situation
				// we are better off adding flat triangles than
				// failing, so we relax the checks and try one last
				// round.
				// Only relaxing the constraints as a last resort avoids
				// degenerate triangles when they aren't necessary.
				count = 2 * nv;
				relaxed = true;
			}
		}

		/* three consecutive vertices in current polygon, <u,v,w> */
		int u = v;
		if (nv <= u) {
			u = 0; /* previous */
		}
		v = u + 1;
		if (nv <= v) {
			v = 0; /* new v    */
		}
		int w = v + 1;
		if (nv <= w) {
			w = 0; /* next     */
		}

		if (snip(vertices.ptr(), u, v, w, nv, relaxed)) {
			int a, b, c;

			/* true names of the vertices */
			a = V[u];
			b = V[v];
			c = V[w];

			/* output Triangle */
			result.push_back(a);
			result.push_back(b);
			result.push_back(c);

			/* remove v from remaining polygon */
			nv--;
			if (v < nv) {
				memmove(V.ptr() + v, V.ptr() + v + 1, (nv - v) * sizeof(int));
				memmove((void *)(vertices.ptr() + v), vertices.ptr() + v + 1, (nv - v) * sizeof(Vector2));
			}

			/* reset error detection counter */
			count = 2 * nv;
		}
	}

	return true;
}
