/**************************************************************************/
/*  godot_collision_solver_3d_sat.cpp                                     */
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

#include "godot_collision_solver_3d_sat.h"

#include "gjk_epa.h"

#include "core/math/geometry_3d.h"
#include "core/math/simd_config.h"
#include "core/templates/local_vector.h"

#define fallback_collision_solver gjk_epa_calculate_penetration

#define _BACKFACE_NORMAL_THRESHOLD -0.0002

// Cylinder SAT analytic methods and face-circle contact points for cylinder-trimesh and cylinder-box collision are based on ODE colliders.

/*
 *	Cylinder-trimesh and Cylinder-box colliders by Alen Ladavac
 *   Ported to ODE by Nguyen Binh
 */

/*************************************************************************
 *                                                                       *
 * Open Dynamics Engine, Copyright (C) 2001-2003 Russell L. Smith.       *
 * All rights reserved.  Email: russ@q12.org   Web: www.q12.org          *
 *                                                                       *
 * This library is free software; you can redistribute it and/or         *
 * modify it under the terms of EITHER:                                  *
 *   (1) The GNU Lesser General Public License as published by the Free  *
 *       Software Foundation; either version 2.1 of the License, or (at  *
 *       your option) any later version. The text of the GNU Lesser      *
 *       General Public License is included with this library in the     *
 *       file LICENSE.TXT.                                               *
 *   (2) The BSD-style license that is included with this library in     *
 *       the file LICENSE-BSD.TXT.                                       *
 *                                                                       *
 * This library is distributed in the hope that it will be useful,       *
 * but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the files    *
 * LICENSE.TXT and LICENSE-BSD.TXT for more details.                     *
 *                                                                       *
 *************************************************************************/

struct _CollectorCallback {
	GodotCollisionSolver3D::CallbackResult callback = nullptr;
	void *userdata = nullptr;
	bool swap = false;
	bool collided = false;
	Vector3 normal;
	Vector3 *prev_axis = nullptr;

	_FORCE_INLINE_ void call(const Vector3 &p_point_A, const Vector3 &p_point_B, Vector3 p_normal) {
		if (p_normal.dot(p_point_B - p_point_A) < 0) {
			p_normal = -p_normal;
		}
		if (swap) {
			callback(p_point_B, 0, p_point_A, 0, -p_normal, userdata);
		} else {
			callback(p_point_A, 0, p_point_B, 0, p_normal, userdata);
		}
	}
};

typedef void (*GenerateContactsFunc)(const Vector3 *, int, const Vector3 *, int, _CollectorCallback *);

static void _generate_contacts_point_point(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 1);
	ERR_FAIL_COND(p_point_count_B != 1);
#endif

	p_callback->call(*p_points_A, *p_points_B, p_callback->normal);
}

static void _generate_contacts_point_edge(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 1);
	ERR_FAIL_COND(p_point_count_B != 2);
#endif

	Vector3 closest_B = Geometry3D::get_closest_point_to_segment_uncapped(*p_points_A, p_points_B[0], p_points_B[1]);
	p_callback->call(*p_points_A, closest_B, p_callback->normal);
}

static void _generate_contacts_point_face(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 1);
	ERR_FAIL_COND(p_point_count_B < 3);
#endif

	Plane plane(p_points_B[0], p_points_B[1], p_points_B[2]);
	Vector3 closest_B = plane.project(*p_points_A);
	p_callback->call(*p_points_A, closest_B, plane.get_normal());
}

static void _generate_contacts_point_circle(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 1);
	ERR_FAIL_COND(p_point_count_B != 3);
#endif

	Plane plane(p_points_B[0], p_points_B[1], p_points_B[2]);
	Vector3 closest_B = plane.project(*p_points_A);
	p_callback->call(*p_points_A, closest_B, plane.get_normal());
}

static void _generate_contacts_edge_edge(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 2);
	ERR_FAIL_COND(p_point_count_B != 2); // circle is actually a 4x3 matrix
#endif

	Vector3 rel_A = p_points_A[1] - p_points_A[0];
	Vector3 rel_B = p_points_B[1] - p_points_B[0];

	Vector3 c = rel_A.cross(rel_B).cross(rel_B);

	if (Math::is_zero_approx(rel_A.dot(c))) {
		// should handle somehow..
		//ERR_PRINT("TODO FIX");
		//return;

		Vector3 axis = rel_A.normalized(); //make an axis
		Vector3 base_A = p_points_A[0] - axis * axis.dot(p_points_A[0]);
		Vector3 base_B = p_points_B[0] - axis * axis.dot(p_points_B[0]);

		//sort all 4 points in axis
		real_t dvec[4] = { axis.dot(p_points_A[0]), axis.dot(p_points_A[1]), axis.dot(p_points_B[0]), axis.dot(p_points_B[1]) };

		SortArray<real_t> sa;
		sa.sort(dvec, 4);

		//use the middle ones as contacts
		p_callback->call(base_A + axis * dvec[1], base_B + axis * dvec[1], p_callback->normal);
		p_callback->call(base_A + axis * dvec[2], base_B + axis * dvec[2], p_callback->normal);

		return;
	}

	real_t d = (c.dot(p_points_B[0]) - p_points_A[0].dot(c)) / rel_A.dot(c);

	if (d < 0.0) {
		d = 0.0;
	} else if (d > 1.0) {
		d = 1.0;
	}

	const Vector3 closest_A = p_points_A[0] + rel_A * d;
	const Vector3 closest_B = Geometry3D::get_closest_point_to_segment_uncapped(closest_A, p_points_B[0], p_points_B[1]);
	// The normal should be perpendicular to both edges.
	Vector3 normal = rel_A.cross(rel_B);
	real_t normal_len = normal.length();
	if (normal_len > 1e-3) {
		normal /= normal_len;
	} else {
		normal = p_callback->normal;
	}
	p_callback->call(closest_A, closest_B, normal);
}

static void _generate_contacts_edge_circle(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 2);
	ERR_FAIL_COND(p_point_count_B != 3);
#endif

	const Vector3 &circle_B_pos = p_points_B[0];
	Vector3 circle_B_line_1 = p_points_B[1] - circle_B_pos;
	Vector3 circle_B_line_2 = p_points_B[2] - circle_B_pos;

	real_t circle_B_radius = circle_B_line_1.length();
	Vector3 circle_B_normal = circle_B_line_1.cross(circle_B_line_2).normalized();

	Plane circle_plane(circle_B_normal, circle_B_pos);

	static const int max_clip = 2;
	Vector3 contact_points[max_clip];
	int num_points = 0;

	// Project edge point in circle plane.
	const Vector3 &edge_A_1 = p_points_A[0];
	Vector3 proj_point_1 = circle_plane.project(edge_A_1);

	Vector3 dist_vec = proj_point_1 - circle_B_pos;
	real_t dist_sq = dist_vec.length_squared();

	// Point 1 is inside disk, add as contact point.
	if (dist_sq <= circle_B_radius * circle_B_radius) {
		contact_points[num_points] = edge_A_1;
		++num_points;
	}

	const Vector3 &edge_A_2 = p_points_A[1];
	Vector3 proj_point_2 = circle_plane.project(edge_A_2);

	Vector3 dist_vec_2 = proj_point_2 - circle_B_pos;
	real_t dist_sq_2 = dist_vec_2.length_squared();

	// Point 2 is inside disk, add as contact point.
	if (dist_sq_2 <= circle_B_radius * circle_B_radius) {
		contact_points[num_points] = edge_A_2;
		++num_points;
	}

	if (num_points < 2) {
		Vector3 line_vec = proj_point_2 - proj_point_1;
		real_t line_length_sq = line_vec.length_squared();

		// Create a quadratic formula of the form ax^2 + bx + c = 0
		real_t a, b, c;

		a = line_length_sq;
		b = 2.0 * dist_vec.dot(line_vec);
		c = dist_sq - circle_B_radius * circle_B_radius;

		// Solve for t.
		real_t sqrtterm = b * b - 4.0 * a * c;

		// If the term we intend to square root is less than 0 then the answer won't be real,
		// so the line doesn't intersect.
		if (sqrtterm >= 0) {
			sqrtterm = Math::sqrt(sqrtterm);

			Vector3 edge_dir = edge_A_2 - edge_A_1;

			real_t fraction_1 = (-b - sqrtterm) / (2.0 * a);
			if ((fraction_1 > 0.0) && (fraction_1 < 1.0)) {
				Vector3 face_point_1 = edge_A_1 + fraction_1 * edge_dir;
				ERR_FAIL_COND(num_points >= max_clip);
				contact_points[num_points] = face_point_1;
				++num_points;
			}

			real_t fraction_2 = (-b + sqrtterm) / (2.0 * a);
			if ((fraction_2 > 0.0) && (fraction_2 < 1.0) && !Math::is_equal_approx(fraction_1, fraction_2)) {
				Vector3 face_point_2 = edge_A_1 + fraction_2 * edge_dir;
				ERR_FAIL_COND(num_points >= max_clip);
				contact_points[num_points] = face_point_2;
				++num_points;
			}
		}
	}

	// Generate contact points.
	for (int i = 0; i < num_points; i++) {
		const Vector3 &contact_point_A = contact_points[i];

		real_t d = circle_plane.distance_to(contact_point_A);
		Vector3 closest_B = contact_point_A - circle_plane.normal * d;

		if (p_callback->normal.dot(contact_point_A) >= p_callback->normal.dot(closest_B)) {
			continue;
		}

		p_callback->call(contact_point_A, closest_B, circle_plane.get_normal());
	}
}

static void _generate_contacts_face_face(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A < 2);
	ERR_FAIL_COND(p_point_count_B < 3);
#endif

	static const int max_clip = 32;

	Vector3 _clipbuf1[max_clip];
	Vector3 _clipbuf2[max_clip];
	Vector3 *clipbuf_src = _clipbuf1;
	Vector3 *clipbuf_dst = _clipbuf2;
	int clipbuf_len = p_point_count_A;

	// copy A points to clipbuf_src
	for (int i = 0; i < p_point_count_A; i++) {
		clipbuf_src[i] = p_points_A[i];
	}

	Plane plane_B(p_points_B[0], p_points_B[1], p_points_B[2]);

	// go through all of B points
	for (int i = 0; i < p_point_count_B; i++) {
		int i_n = (i + 1) % p_point_count_B;

		Vector3 edge0_B = p_points_B[i];
		Vector3 edge1_B = p_points_B[i_n];

		Vector3 clip_normal = (edge0_B - edge1_B).cross(plane_B.normal).normalized();
		// make a clip plane

		Plane clip(clip_normal, edge0_B);
		// avoid double clip if A is edge
		int dst_idx = 0;
		bool edge = clipbuf_len == 2;
		for (int j = 0; j < clipbuf_len; j++) {
			int j_n = (j + 1) % clipbuf_len;

			Vector3 edge0_A = clipbuf_src[j];
			Vector3 edge1_A = clipbuf_src[j_n];

			real_t dist0 = clip.distance_to(edge0_A);
			real_t dist1 = clip.distance_to(edge1_A);

			if (dist0 <= 0) { // behind plane

				ERR_FAIL_COND(dst_idx >= max_clip);
				clipbuf_dst[dst_idx++] = clipbuf_src[j];
			}

			// check for different sides and non coplanar
			//if ( (dist0*dist1) < -CMP_EPSILON && !(edge && j)) {
			if ((dist0 * dist1) < 0 && !(edge && j)) {
				// calculate intersection
				Vector3 rel = edge1_A - edge0_A;
				real_t den = clip.normal.dot(rel);
				real_t dist = -(clip.normal.dot(edge0_A) - clip.d) / den;
				Vector3 inters = edge0_A + rel * dist;

				ERR_FAIL_COND(dst_idx >= max_clip);
				clipbuf_dst[dst_idx] = inters;
				dst_idx++;
			}
		}

		clipbuf_len = dst_idx;
		SWAP(clipbuf_src, clipbuf_dst);
	}

	// generate contacts
	//Plane plane_A(p_points_A[0],p_points_A[1],p_points_A[2]);

	for (int i = 0; i < clipbuf_len; i++) {
		real_t d = plane_B.distance_to(clipbuf_src[i]);

		Vector3 closest_B = clipbuf_src[i] - plane_B.normal * d;

		if (p_callback->normal.dot(clipbuf_src[i]) >= p_callback->normal.dot(closest_B)) {
			continue;
		}

		p_callback->call(clipbuf_src[i], closest_B, plane_B.get_normal());
	}
}

static void _generate_contacts_face_circle(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A < 3);
	ERR_FAIL_COND(p_point_count_B != 3);
#endif

	const Vector3 &circle_B_pos = p_points_B[0];
	Vector3 circle_B_line_1 = p_points_B[1] - circle_B_pos;
	Vector3 circle_B_line_2 = p_points_B[2] - circle_B_pos;

	// Clip face with circle segments.
	static const int circle_segments = 8;
	Vector3 circle_points[circle_segments];

	real_t angle_delta = 2.0 * Math::PI / circle_segments;

	for (int i = 0; i < circle_segments; ++i) {
		Vector3 point_pos = circle_B_pos;
		point_pos += circle_B_line_1 * Math::cos(i * angle_delta);
		point_pos += circle_B_line_2 * Math::sin(i * angle_delta);
		circle_points[i] = point_pos;
	}

	_generate_contacts_face_face(p_points_A, p_point_count_A, circle_points, circle_segments, p_callback);

	// Clip face with circle plane.
	Vector3 circle_B_normal = circle_B_line_1.cross(circle_B_line_2).normalized();

	Plane circle_plane(circle_B_normal, circle_B_pos);

	static const int max_clip = 32;
	Vector3 contact_points[max_clip];
	int num_points = 0;

	for (int i = 0; i < p_point_count_A; i++) {
		int i_n = (i + 1) % p_point_count_A;

		const Vector3 &edge0_A = p_points_A[i];
		const Vector3 &edge1_A = p_points_A[i_n];

		real_t dist0 = circle_plane.distance_to(edge0_A);
		real_t dist1 = circle_plane.distance_to(edge1_A);

		// First point in front of plane, generate contact point.
		if (dist0 * circle_plane.d >= 0) {
			ERR_FAIL_COND(num_points >= max_clip);
			contact_points[num_points] = edge0_A;
			++num_points;
		}

		// Points on different sides, generate contact point.
		if (dist0 * dist1 < 0) {
			// calculate intersection
			Vector3 rel = edge1_A - edge0_A;
			real_t den = circle_plane.normal.dot(rel);
			real_t dist = -(circle_plane.normal.dot(edge0_A) - circle_plane.d) / den;
			Vector3 inters = edge0_A + rel * dist;

			ERR_FAIL_COND(num_points >= max_clip);
			contact_points[num_points] = inters;
			++num_points;
		}
	}

	// Generate contact points.
	for (int i = 0; i < num_points; i++) {
		const Vector3 &contact_point_A = contact_points[i];

		real_t d = circle_plane.distance_to(contact_point_A);
		Vector3 closest_B = contact_point_A - circle_plane.normal * d;

		if (p_callback->normal.dot(contact_point_A) >= p_callback->normal.dot(closest_B)) {
			continue;
		}

		p_callback->call(contact_point_A, closest_B, circle_plane.get_normal());
	}
}

static void _generate_contacts_circle_circle(const Vector3 *p_points_A, int p_point_count_A, const Vector3 *p_points_B, int p_point_count_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A != 3);
	ERR_FAIL_COND(p_point_count_B != 3);
#endif

	const Vector3 &circle_A_pos = p_points_A[0];
	Vector3 circle_A_line_1 = p_points_A[1] - circle_A_pos;
	Vector3 circle_A_line_2 = p_points_A[2] - circle_A_pos;

	real_t circle_A_radius = circle_A_line_1.length();
	Vector3 circle_A_normal = circle_A_line_1.cross(circle_A_line_2).normalized();

	const Vector3 &circle_B_pos = p_points_B[0];
	Vector3 circle_B_line_1 = p_points_B[1] - circle_B_pos;
	Vector3 circle_B_line_2 = p_points_B[2] - circle_B_pos;

	real_t circle_B_radius = circle_B_line_1.length();
	Vector3 circle_B_normal = circle_B_line_1.cross(circle_B_line_2).normalized();

	static const int max_clip = 4;
	Vector3 contact_points[max_clip];
	int num_points = 0;

	Vector3 centers_diff = circle_B_pos - circle_A_pos;
	Vector3 norm_proj = circle_A_normal.dot(centers_diff) * circle_A_normal;
	Vector3 comp_proj = centers_diff - norm_proj;
	real_t proj_dist = comp_proj.length();
	if (!Math::is_zero_approx(proj_dist)) {
		comp_proj /= proj_dist;
		if ((proj_dist > circle_A_radius - circle_B_radius) && (proj_dist > circle_B_radius - circle_A_radius)) {
			// Circles are overlapping, use the 2 points of intersection as contacts.
			real_t radius_a_sqr = circle_A_radius * circle_A_radius;
			real_t radius_b_sqr = circle_B_radius * circle_B_radius;
			real_t d_sqr = proj_dist * proj_dist;
			real_t s = (1.0 + (radius_a_sqr - radius_b_sqr) / d_sqr) * 0.5;
			real_t h = Math::sqrt(MAX(radius_a_sqr - d_sqr * s * s, 0.0));
			Vector3 midpoint = circle_A_pos + s * comp_proj * proj_dist;
			Vector3 h_vec = h * circle_A_normal.cross(comp_proj);

			Vector3 point_A = midpoint + h_vec;
			contact_points[num_points] = point_A;
			++num_points;

			point_A = midpoint - h_vec;
			contact_points[num_points] = point_A;
			++num_points;

			// Add 2 points from circle A and B along the line between the centers.
			point_A = circle_A_pos + comp_proj * circle_A_radius;
			contact_points[num_points] = point_A;
			++num_points;

			point_A = circle_B_pos - comp_proj * circle_B_radius - norm_proj;
			contact_points[num_points] = point_A;
			++num_points;
		} // Otherwise one circle is inside the other one, use 3 arbitrary equidistant points.
	} // Otherwise circles are concentric, use 3 arbitrary equidistant points.

	if (num_points == 0) {
		// Generate equidistant points.
		if (circle_A_radius < circle_B_radius) {
			// Circle A inside circle B.
			for (int i = 0; i < 3; ++i) {
				Vector3 circle_A_point = circle_A_pos;
				circle_A_point += circle_A_line_1 * Math::cos(2.0 * Math::PI * i / 3.0);
				circle_A_point += circle_A_line_2 * Math::sin(2.0 * Math::PI * i / 3.0);

				contact_points[num_points] = circle_A_point;
				++num_points;
			}
		} else {
			// Circle B inside circle A.
			for (int i = 0; i < 3; ++i) {
				Vector3 circle_B_point = circle_B_pos;
				circle_B_point += circle_B_line_1 * Math::cos(2.0 * Math::PI * i / 3.0);
				circle_B_point += circle_B_line_2 * Math::sin(2.0 * Math::PI * i / 3.0);

				Vector3 circle_A_point = circle_B_point - norm_proj;

				contact_points[num_points] = circle_A_point;
				++num_points;
			}
		}
	}

	Plane circle_B_plane(circle_B_normal, circle_B_pos);

	// Generate contact points.
	for (int i = 0; i < num_points; i++) {
		const Vector3 &contact_point_A = contact_points[i];

		real_t d = circle_B_plane.distance_to(contact_point_A);
		Vector3 closest_B = contact_point_A - circle_B_plane.normal * d;

		if (p_callback->normal.dot(contact_point_A) >= p_callback->normal.dot(closest_B)) {
			continue;
		}

		p_callback->call(contact_point_A, closest_B, circle_B_plane.get_normal());
	}
}

static void _generate_contacts_from_supports(const Vector3 *p_points_A, int p_point_count_A, GodotShape3D::FeatureType p_feature_type_A, const Vector3 *p_points_B, int p_point_count_B, GodotShape3D::FeatureType p_feature_type_B, _CollectorCallback *p_callback) {
#ifdef DEBUG_ENABLED
	ERR_FAIL_COND(p_point_count_A < 1);
	ERR_FAIL_COND(p_point_count_B < 1);
#endif

	static const GenerateContactsFunc generate_contacts_func_table[4][4] = {
		{
				_generate_contacts_point_point,
				_generate_contacts_point_edge,
				_generate_contacts_point_face,
				_generate_contacts_point_circle,
		},
		{
				nullptr,
				_generate_contacts_edge_edge,
				_generate_contacts_face_face,
				_generate_contacts_edge_circle,
		},
		{
				nullptr,
				nullptr,
				_generate_contacts_face_face,
				_generate_contacts_face_circle,
		},
		{
				nullptr,
				nullptr,
				nullptr,
				_generate_contacts_circle_circle,
		},
	};

	int pointcount_B;
	int pointcount_A;
	const Vector3 *points_A;
	const Vector3 *points_B;
	int version_A;
	int version_B;

	if (p_feature_type_A > p_feature_type_B) {
		//swap
		p_callback->swap = !p_callback->swap;
		p_callback->normal = -p_callback->normal;

		pointcount_B = p_point_count_A;
		pointcount_A = p_point_count_B;
		points_A = p_points_B;
		points_B = p_points_A;
		version_A = p_feature_type_B;
		version_B = p_feature_type_A;
	} else {
		pointcount_B = p_point_count_B;
		pointcount_A = p_point_count_A;
		points_A = p_points_A;
		points_B = p_points_B;
		version_A = p_feature_type_A;
		version_B = p_feature_type_B;
	}

	GenerateContactsFunc contacts_func = generate_contacts_func_table[version_A][version_B];
	ERR_FAIL_NULL(contacts_func);
	contacts_func(points_A, pointcount_A, points_B, pointcount_B, p_callback);
}

#ifdef MATH_SSE2

struct Vector3x4 {
	__m128 x, y, z;

	_FORCE_INLINE_ Vector3x4() {}
	_FORCE_INLINE_ Vector3x4(__m128 p_x, __m128 p_y, __m128 p_z) :
			x(p_x), y(p_y), z(p_z) {}
	_FORCE_INLINE_ explicit Vector3x4(const Vector3 &p_vector) :
			x(_mm_set1_ps(p_vector.x)), y(_mm_set1_ps(p_vector.y)), z(_mm_set1_ps(p_vector.z)) {}

	_FORCE_INLINE_ Vector3x4(const Vector3 &p_a, const Vector3 &p_b, const Vector3 &p_c, const Vector3 &p_d) :
			x(_mm_setr_ps(p_a.x, p_b.x, p_c.x, p_d.x)), y(_mm_setr_ps(p_a.y, p_b.y, p_c.y, p_d.y)), z(_mm_setr_ps(p_a.z, p_b.z, p_c.z, p_d.z)) {}

	_FORCE_INLINE_ Vector3 get(int p_index) const {
		return Vector3(((const real_t *)&x)[p_index], ((const real_t *)&y)[p_index], ((const real_t *)&z)[p_index]);
	}

	_FORCE_INLINE_ Vector3x4 operator+(const Vector3x4 &p_other) const { return Vector3x4(_mm_add_ps(x, p_other.x), _mm_add_ps(y, p_other.y), _mm_add_ps(z, p_other.z)); }
	_FORCE_INLINE_ Vector3x4 operator-(const Vector3x4 &p_other) const { return Vector3x4(_mm_sub_ps(x, p_other.x), _mm_sub_ps(y, p_other.y), _mm_sub_ps(z, p_other.z)); }
	_FORCE_INLINE_ Vector3x4 operator^(__m128 p_mask) const { return Vector3x4(_mm_xor_ps(x, p_mask), _mm_xor_ps(y, p_mask), _mm_xor_ps(z, p_mask)); }
	_FORCE_INLINE_ Vector3x4 operator*(__m128 p_scale) const { return Vector3x4(_mm_mul_ps(x, p_scale), _mm_mul_ps(y, p_scale), _mm_mul_ps(z, p_scale)); }
	_FORCE_INLINE_ __m128 dot(const Vector3x4 &p_other) const {
		return _mm_add_ps(_mm_add_ps(_mm_mul_ps(x, p_other.x), _mm_mul_ps(y, p_other.y)), _mm_mul_ps(z, p_other.z));
	}
	_FORCE_INLINE_ Vector3x4 cross(const Vector3x4 &p_other) const {
		return Vector3x4(
				_mm_sub_ps(_mm_mul_ps(y, p_other.z), _mm_mul_ps(z, p_other.y)),
				_mm_sub_ps(_mm_mul_ps(z, p_other.x), _mm_mul_ps(x, p_other.z)),
				_mm_sub_ps(_mm_mul_ps(x, p_other.y), _mm_mul_ps(y, p_other.x)));
	}
	// Like for a single vector, it's zero when any of the components isn't finite.
	_FORCE_INLINE_ Vector3x4 normalized() const {
		const __m128 length_squared = dot(*this);
		const __m128 length = _mm_sqrt_ps(length_squared);
		const __m128 is_not_zero = _mm_andnot_ps(is_not_finite(), _mm_cmpneq_ps(length_squared, _mm_setzero_ps()));
		return Vector3x4(_mm_and_ps(_mm_div_ps(x, length), is_not_zero), _mm_and_ps(_mm_div_ps(y, length), is_not_zero), _mm_and_ps(_mm_div_ps(z, length), is_not_zero));
	}
	// Flips the vectors that point away from the given ones.
	_FORCE_INLINE_ Vector3x4 facing(const Vector3x4 &p_other) const {
		return *this ^ _mm_and_ps(_mm_cmplt_ps(dot(p_other), _mm_setzero_ps()), _mm_set1_ps(-0.0f));
	}
	_FORCE_INLINE_ __m128 is_not_finite() const {
		// Gives NaN when any of them isn't finite.
		const __m128 zero = _mm_add_ps(_mm_add_ps(_mm_sub_ps(x, x), _mm_sub_ps(y, y)), _mm_sub_ps(z, z));
		return _mm_cmpunord_ps(zero, zero);
	}
};

struct Basisx4 {
	Vector3x4 rows[3];

	_FORCE_INLINE_ Vector3x4 xform(const Vector3x4 &p_vector) const {
		return Vector3x4(rows[0].dot(p_vector), rows[1].dot(p_vector), rows[2].dot(p_vector));
	}
	_FORCE_INLINE_ Vector3x4 xform_inv(const Vector3x4 &p_vector) const {
		return Vector3x4(
				_mm_add_ps(_mm_add_ps(_mm_mul_ps(rows[0].x, p_vector.x), _mm_mul_ps(rows[1].x, p_vector.y)), _mm_mul_ps(rows[2].x, p_vector.z)),
				_mm_add_ps(_mm_add_ps(_mm_mul_ps(rows[0].y, p_vector.x), _mm_mul_ps(rows[1].y, p_vector.y)), _mm_mul_ps(rows[2].y, p_vector.z)),
				_mm_add_ps(_mm_add_ps(_mm_mul_ps(rows[0].z, p_vector.x), _mm_mul_ps(rows[1].z, p_vector.y)), _mm_mul_ps(rows[2].z, p_vector.z)));
	}

	_FORCE_INLINE_ explicit Basisx4(const Basis &p_basis) :
			rows{ Vector3x4(p_basis.rows[0]), Vector3x4(p_basis.rows[1]), Vector3x4(p_basis.rows[2]) } {}
};

#endif // MATH_SSE2

class ShapeProjectorBase {
public:
	// Whether `project_range_x4()` only uses some of the points of the shape. The real range is never smaller, except for rounding errors.
	static constexpr bool is_partial() { return false; }
	// Size of the values that are used when projecting a partial shape, the rounding errors are relative to it.
	static constexpr real_t get_value_size() { return 0.0; }
};

// Projects a shape on many axes. These give the same results as `project_range()`,
// but without a virtual call and without repeating the work that doesn't depend on the axis.
// Some of them can also project the shape on 4 axes at once, with `project_range_x4()`.
template <typename Shape>
class ShapeProjector : public ShapeProjectorBase {
	const Shape *shape = nullptr;
	const Transform3D *transform = nullptr;

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		shape->Shape::project_range(p_normal, *transform, r_min, r_max);
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return false; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {}
#endif

	_FORCE_INLINE_ ShapeProjector(const Shape *p_shape, const Transform3D &p_transform) :
			shape(p_shape), transform(&p_transform) {}
};

template <>
class ShapeProjector<GodotSphereShape3D> : public ShapeProjectorBase {
	const real_t radius;
	const Transform3D *transform = nullptr;

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		const real_t distance = p_normal.dot(transform->origin);
		const real_t scale = transform->basis.xform_inv(p_normal).length();
		r_min = distance - radius * scale;
		r_max = distance + radius * scale;
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return true; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		const __m128 distance = p_normals.dot(Vector3x4(transform->origin));
		const Vector3x4 local_normals = Basisx4(transform->basis).xform_inv(p_normals);
		const __m128 length = _mm_mul_ps(_mm_set1_ps(radius), _mm_sqrt_ps(local_normals.dot(local_normals)));
		r_min = _mm_sub_ps(distance, length);
		r_max = _mm_add_ps(distance, length);
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotSphereShape3D *p_shape, const Transform3D &p_transform) :
			radius(p_shape -> get_radius()), transform(&p_transform) {}
};

template <>
class ShapeProjector<GodotBoxShape3D> : public ShapeProjectorBase {
	const Vector3 half_extents;
	const Transform3D *transform = nullptr;

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		const real_t length = transform->basis.xform_inv(p_normal).abs().dot(half_extents);
		const real_t distance = p_normal.dot(transform->origin);
		r_min = distance - length;
		r_max = distance + length;
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return true; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		const __m128 sign_mask = _mm_set1_ps(-0.0f);
		const Vector3x4 local_normals = Basisx4(transform->basis).xform_inv(p_normals);
		const Vector3x4 local_normals_abs(_mm_andnot_ps(sign_mask, local_normals.x), _mm_andnot_ps(sign_mask, local_normals.y), _mm_andnot_ps(sign_mask, local_normals.z));
		const __m128 length = local_normals_abs.dot(Vector3x4(half_extents));
		const __m128 distance = p_normals.dot(Vector3x4(transform->origin));
		r_min = _mm_sub_ps(distance, length);
		r_max = _mm_add_ps(distance, length);
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotBoxShape3D *p_shape, const Transform3D &p_transform) :
			half_extents(p_shape -> get_half_extents()), transform(&p_transform) {}
};

template <>
class ShapeProjector<GodotCylinderShape3D> : public ShapeProjectorBase {
	const real_t radius;
	const real_t height;
	const Vector3 cylinder_axis;
	const Transform3D *transform = nullptr;

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		const real_t axis_dot = cylinder_axis.dot(p_normal);

		const real_t scale = transform->basis.xform_inv(p_normal).length();
		const real_t scaled_radius = radius * scale;
		const real_t scaled_height = height * scale;

		real_t length;
		if (Math::abs(axis_dot) > 1.0) {
			length = scaled_height * 0.5;
		} else {
			length = Math::abs(axis_dot * scaled_height * 0.5) + scaled_radius * Math::sqrt(1.0 - axis_dot * axis_dot);
		}

		const real_t distance = p_normal.dot(transform->origin);
		r_min = distance - length;
		r_max = distance + length;
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return true; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		const __m128 sign_mask = _mm_set1_ps(-0.0f);
		const __m128 axis_dot = Vector3x4(cylinder_axis).dot(p_normals);
		const Vector3x4 local_normals = Basisx4(transform->basis).xform_inv(p_normals);
		const __m128 scale = _mm_sqrt_ps(local_normals.dot(local_normals));
		const __m128 scaled_radius = _mm_mul_ps(_mm_set1_ps(radius), scale);
		const __m128 scaled_height = _mm_mul_ps(_mm_set1_ps(height), scale);

		// This part is calculated as `double`, like for a single axis.
		const __m128 axis_dot_squared = _mm_mul_ps(axis_dot, axis_dot);
		const __m128 axis_height = _mm_andnot_ps(sign_mask, _mm_mul_ps(axis_dot, scaled_height));
		const auto get_length = [](__m128 p_axis_height, __m128 p_radius, __m128 p_axis_dot_squared) {
			const __m128d side = _mm_mul_pd(_mm_cvtps_pd(p_radius), _mm_sqrt_pd(_mm_sub_pd(_mm_set1_pd(1.0), _mm_cvtps_pd(p_axis_dot_squared))));
			return _mm_cvtpd_ps(_mm_add_pd(_mm_mul_pd(_mm_cvtps_pd(p_axis_height), _mm_set1_pd(0.5)), side));
		};
		__m128 length = _mm_movelh_ps(
				get_length(axis_height, scaled_radius, axis_dot_squared),
				get_length(_mm_movehl_ps(axis_height, axis_height), _mm_movehl_ps(scaled_radius, scaled_radius), _mm_movehl_ps(axis_dot_squared, axis_dot_squared)));

		const __m128 is_parallel = _mm_cmpgt_ps(_mm_andnot_ps(sign_mask, axis_dot), _mm_set1_ps(1.0f));
		length = _mm_or_ps(_mm_andnot_ps(is_parallel, length), _mm_and_ps(is_parallel, _mm_mul_ps(scaled_height, _mm_set1_ps(0.5f))));

		const __m128 distance = p_normals.dot(Vector3x4(transform->origin));
		r_min = _mm_sub_ps(distance, length);
		r_max = _mm_add_ps(distance, length);
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotCylinderShape3D *p_shape, const Transform3D &p_transform) :
			radius(p_shape -> get_radius()), height(p_shape->get_height()), cylinder_axis(p_transform.basis.get_column(1).normalized()), transform(&p_transform) {}
};

template <>
class ShapeProjector<GodotCapsuleShape3D> : public ShapeProjectorBase {
	const real_t radius;
	const real_t half_height;
	const Transform3D *transform = nullptr;

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		Vector3 n = transform->basis.xform_inv(p_normal).normalized();
		n *= radius;
		n.y += (n.y > 0) ? half_height : -half_height;

		r_max = p_normal.dot(transform->xform(n));
		r_min = p_normal.dot(transform->xform(-n));
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return true; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		const Basisx4 basis(transform->basis);
		const Vector3x4 origin(transform->origin);
		const __m128 sign_mask = _mm_set1_ps(-0.0f);

		Vector3x4 n = basis.xform_inv(p_normals).normalized() * _mm_set1_ps(radius);
		n.y = _mm_add_ps(n.y, _mm_xor_ps(_mm_set1_ps(half_height), _mm_andnot_ps(_mm_cmpgt_ps(n.y, _mm_setzero_ps()), sign_mask)));

		r_max = p_normals.dot(basis.xform(n) + origin);
		r_min = p_normals.dot(basis.xform(n ^ sign_mask) + origin);
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotCapsuleShape3D *p_shape, const Transform3D &p_transform) :
			radius(p_shape -> get_radius()), half_height(p_shape->get_height() * 0.5 - p_shape->get_radius()), transform(&p_transform) {}
};

template <>
class ShapeProjector<GodotFaceShape3D> : public ShapeProjectorBase {
	Vector3 vertices[3];

public:
	// The order of the operands matters, height maps use NaN vertices for holes.
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		const real_t a = p_normal.dot(vertices[0]);
		const real_t b = p_normal.dot(vertices[1]);
		const real_t c = p_normal.dot(vertices[2]);
		r_min = MIN(c, MIN(b, a));
		r_max = MAX(c, MAX(b, a));
	}

#ifdef MATH_SSE2
	static constexpr bool can_project_x4() { return true; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		const __m128 a = p_normals.dot(Vector3x4(vertices[0]));
		const __m128 b = p_normals.dot(Vector3x4(vertices[1]));
		const __m128 c = p_normals.dot(Vector3x4(vertices[2]));
		r_min = _mm_min_ps(c, _mm_min_ps(b, a));
		r_max = _mm_max_ps(c, _mm_max_ps(b, a));
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotFaceShape3D *p_shape, const Transform3D &p_transform) {
		for (int i = 0; i < 3; i++) {
			vertices[i] = p_transform.xform(p_shape->vertex[i]);
		}
	}
};

template <>
class ShapeProjector<GodotConvexPolygonShape3D> : public ShapeProjectorBase {
	// Most of the shapes have few vertices. These are kept for each axis, to be able to project several at once.
	static constexpr uint32_t MAX_VERTICES = 80;
	static constexpr uint32_t MAX_BOUND_VERTICES = 28;
	// Smaller shapes are faster when always using all of the vertices.
	static constexpr uint32_t MIN_PARTIAL_VERTICES = 24;

	template <uint32_t Size>
	struct Vertices {
		// Always a multiple of 4, the last vertex is repeated.
		uint32_t count = 0;
		alignas(16) real_t x[Size];
		alignas(16) real_t y[Size];
		alignas(16) real_t z[Size];

		// Returns `false` when any of the values is too large or not finite, the result would depend on the order when there are NaN values.
		_FORCE_INLINE_ bool transform(const Vector3 *p_vertices, const int *p_indices, uint32_t p_count, const Transform3D &p_transform) {
			const auto get_vertex = [&](uint32_t p_index) -> const Vector3 & {
				return p_vertices[p_indices ? uint32_t(p_indices[p_index]) : p_index];
			};

			bool is_finite = true;
			count = (p_count + 3) & ~3u;
			uint32_t first = 0;

#ifdef MATH_SSE2
			const Basisx4 basis(p_transform.basis);
			const Vector3x4 origin(p_transform.origin);
			const __m128 sign_mask = _mm_set1_ps(-0.0f);
			const __m128 limit = _mm_set1_ps(1e15f);
			__m128 is_valid = _mm_cmpeq_ps(limit, limit);
			for (; first + 4 <= p_count; first += 4) {
				const Vector3x4 vertex = basis.xform(Vector3x4(get_vertex(first), get_vertex(first + 1), get_vertex(first + 2), get_vertex(first + 3))) + origin;
				_mm_store_ps(x + first, vertex.x);
				_mm_store_ps(y + first, vertex.y);
				_mm_store_ps(z + first, vertex.z);
				is_valid = _mm_and_ps(is_valid, _mm_cmplt_ps(_mm_andnot_ps(sign_mask, vertex.x), limit));
				is_valid = _mm_and_ps(is_valid, _mm_cmplt_ps(_mm_andnot_ps(sign_mask, vertex.y), limit));
				is_valid = _mm_and_ps(is_valid, _mm_cmplt_ps(_mm_andnot_ps(sign_mask, vertex.z), limit));
			}
			is_finite = _mm_movemask_ps(is_valid) == 0xF;
#endif

			for (uint32_t i = first; i < count; i++) {
				const Vector3 vertex = p_transform.xform(get_vertex(MIN(i, p_count - 1)));
				x[i] = vertex.x;
				y[i] = vertex.y;
				z[i] = vertex.z;
				is_finite = is_finite && Math::abs(vertex.x) < 1e15f && Math::abs(vertex.y) < 1e15f && Math::abs(vertex.z) < 1e15f;
			}
			return is_finite;
		}

#ifdef MATH_SSE2
		// Projects the vertices on one of the axes, the results still have to be merged.
		template <int Index>
		_FORCE_INLINE_ void project(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
			const Vector3x4 normal(
					_mm_shuffle_ps(p_normals.x, p_normals.x, _MM_SHUFFLE(Index, Index, Index, Index)),
					_mm_shuffle_ps(p_normals.y, p_normals.y, _MM_SHUFFLE(Index, Index, Index, Index)),
					_mm_shuffle_ps(p_normals.z, p_normals.z, _MM_SHUFFLE(Index, Index, Index, Index)));
			__m128 min = _mm_set1_ps(Math::INF);
			__m128 max = _mm_set1_ps(-Math::INF);
			for (uint32_t i = 0; i < count; i += 4) {
				const __m128 distance = normal.dot(Vector3x4(_mm_load_ps(x + i), _mm_load_ps(y + i), _mm_load_ps(z + i)));
				min = _mm_min_ps(min, distance);
				max = _mm_max_ps(max, distance);
			}
			r_min = min;
			r_max = max;
		}

		_FORCE_INLINE_ void project_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
			__m128 min[4];
			__m128 max[4];
			project<0>(p_normals, min[0], max[0]);
			project<1>(p_normals, min[1], max[1]);
			project<2>(p_normals, min[2], max[2]);
			project<3>(p_normals, min[3], max[3]);
			_MM_TRANSPOSE4_PS(min[0], min[1], min[2], min[3]);
			_MM_TRANSPOSE4_PS(max[0], max[1], max[2], max[3]);
			r_min = _mm_min_ps(_mm_min_ps(min[0], min[1]), _mm_min_ps(min[2], min[3]));
			r_max = _mm_max_ps(_mm_max_ps(max[0], max[1]), _mm_max_ps(max[2], max[3]));
		}
#endif
	};

	const GodotConvexPolygonShape3D *shape = nullptr;
	const Transform3D *transform = nullptr;
	mutable bool initialized = false;
	mutable Vertices<MAX_VERTICES> vertices; // Empty if these can't be used.
#ifdef MATH_SSE2
	mutable bool initialized_x4 = false;
	mutable bool partial = false;
	mutable real_t value_size = 0.0;
	mutable Vertices<MAX_BOUND_VERTICES> bound_vertices; // Some of the vertices, which are enough for most of the axes.
#endif

	_FORCE_INLINE_ bool _is_large() const {
		// Large meshes are faster with the original method, which doesn't check all of the vertices.
		return shape->mesh.vertices.size() > 3 * shape->extreme_vertices.size() || shape->mesh.vertices.size() > MAX_VERTICES;
	}

	_NO_INLINE_ void _initialize() const {
		initialized = true;

		const uint32_t count = shape->mesh.vertices.size();
		if (count > 0 && !_is_large() && unlikely(!vertices.transform(shape->mesh.vertices.ptr(), nullptr, count, *transform))) {
			vertices.count = 0;
		}
	}

#ifdef MATH_SSE2
	_NO_INLINE_ void _initialize_x4() const {
		if (!initialized) {
			_initialize();
		}
		initialized_x4 = true;

		const uint32_t count = shape->mesh.vertices.size();
		const bool is_large = _is_large();
		if (count < MIN_PARTIAL_VERTICES || (!is_large && vertices.count == 0)) {
			return;
		}
		const LocalVector<int> &indices = is_large ? shape->extreme_vertices : shape->corner_vertices;
		if (indices.size() > MAX_BOUND_VERTICES) {
			return;
		}

		const bool is_finite = bound_vertices.transform(shape->mesh.vertices.ptr(), indices.ptr(), indices.size(), *transform);
		// The other vertices can't be much further away than these.
		const Vector3 origin_abs = transform->origin.abs();
		for (uint32_t i = 0; i < bound_vertices.count; i++) {
			value_size = MAX(value_size, Math::abs(bound_vertices.x[i]) + Math::abs(bound_vertices.y[i]) + Math::abs(bound_vertices.z[i]));
		}
		value_size = (value_size + origin_abs.x + origin_abs.y + origin_abs.z) * 4;
		partial = is_finite && value_size < 1e15f;
	}
#endif

public:
	_FORCE_INLINE_ void project_range(const Vector3 &p_normal, real_t &r_min, real_t &r_max) const {
		if (unlikely(!initialized)) {
			_initialize();
		}

		if (unlikely(vertices.count == 0)) {
			shape->GodotConvexPolygonShape3D::project_range(p_normal, *transform, r_min, r_max);
			return;
		}

#ifdef MATH_SSE2
		__m128 min;
		__m128 max;
		vertices.project<0>(Vector3x4(p_normal), min, max);
		min = _mm_min_ps(min, _mm_movehl_ps(min, min));
		max = _mm_max_ps(max, _mm_movehl_ps(max, max));
		r_min = _mm_cvtss_f32(_mm_min_ss(min, _mm_shuffle_ps(min, min, _MM_SHUFFLE(1, 1, 1, 1))));
		r_max = _mm_cvtss_f32(_mm_max_ss(max, _mm_shuffle_ps(max, max, _MM_SHUFFLE(1, 1, 1, 1))));
#else
		r_min = Math::INF;
		r_max = -Math::INF;
		for (uint32_t i = 0; i < vertices.count; i++) {
			const real_t distance = p_normal.dot(Vector3(vertices.x[i], vertices.y[i], vertices.z[i]));
			r_min = MIN(r_min, distance);
			r_max = MAX(r_max, distance);
		}
#endif
	}

#ifdef MATH_SSE2
	_FORCE_INLINE_ bool can_project_x4() const {
		if (unlikely(!initialized_x4)) {
			_initialize_x4();
		}
		return vertices.count > 0 || partial;
	}

	_FORCE_INLINE_ bool is_partial() const { return partial; }
	_FORCE_INLINE_ real_t get_value_size() const { return value_size; }

	_FORCE_INLINE_ void project_range_x4(const Vector3x4 &p_normals, __m128 &r_min, __m128 &r_max) const {
		if (partial) {
			bound_vertices.project_x4(p_normals, r_min, r_max);
		} else {
			vertices.project_x4(p_normals, r_min, r_max);
		}
	}
#endif

	_FORCE_INLINE_ ShapeProjector(const GodotConvexPolygonShape3D *p_shape, const Transform3D &p_transform) :
			shape(p_shape), transform(&p_transform) {}
};

template <typename ShapeA, typename ShapeB, bool withMargin = false>
class SeparatorAxisTest {
	const ShapeA *shape_A = nullptr;
	const ShapeB *shape_B = nullptr;
	const Transform3D *transform_A = nullptr;
	const Transform3D *transform_B = nullptr;
	const ShapeProjector<ShapeA> projector_A;
	const ShapeProjector<ShapeB> projector_B;
	real_t best_depth = 1e15;
	_CollectorCallback *callback = nullptr;
	real_t margin_A = 0.0;
	real_t margin_B = 0.0;
	Vector3 separator_axis;

public:
	Vector3 best_axis;

	_FORCE_INLINE_ bool test_previous_axis() {
		if (callback && callback->prev_axis && *callback->prev_axis != Vector3()) {
			return test_axis(*callback->prev_axis);
		} else {
			return true;
		}
	}

	_FORCE_INLINE_ bool test_axis(const Vector3 &p_axis) {
		Vector3 axis = p_axis;

		if (axis.is_zero_approx()) {
			// strange case, try an upwards separator
			axis = Vector3(0.0, 1.0, 0.0);
		}

		real_t min_A = 0.0, max_A = 0.0, min_B = 0.0, max_B = 0.0;

		projector_A.project_range(axis, min_A, max_A);
		projector_B.project_range(axis, min_B, max_B);

		if (withMargin) {
			min_A -= margin_A;
			max_A += margin_A;
			min_B -= margin_B;
			max_B += margin_B;
		}

		const real_t half_A = (max_A - min_A) * (real_t)0.5;
		min_B -= half_A;
		max_B += half_A;

		const real_t center_A = (min_A + max_A) * (real_t)0.5;
		min_B -= center_A;
		max_B -= center_A;

		if (min_B > 0.0 || max_B < 0.0) {
			separator_axis = axis;
			return false; // doesn't contain 0
		}

		//use the smallest depth

		if (min_B < 0.0) { // could be +0.0, we don't want it to become -0.0
			min_B = -min_B;
		}

		if (max_B < min_B) {
			if (max_B < best_depth) {
				best_depth = max_B;
				best_axis = axis;
			}
		} else {
			if (min_B < best_depth) {
				best_depth = min_B;
				best_axis = -axis; // keep it as A axis
			}
		}

		return true;
	}

	// The overlap of an axis that was already tested, `p_depth` is the smallest one of both directions.
	_FORCE_INLINE_ void add_tested_axis(const Vector3 &p_axis, bool p_flip, real_t p_depth) {
		if (p_depth < best_depth) {
			best_depth = p_depth;
			best_axis = p_flip ? -p_axis : p_axis;
		}
	}

#ifdef MATH_SSE2
	struct TestedAxes {
		Vector3x4 axes;
		__m128 depths;
		__m128 is_flipped;
	};

	// Whether `test_axes()` can be used, otherwise the axes have to be tested one by one.
	_FORCE_INLINE_ bool can_test_axes() const {
		return projector_A.can_project_x4() && projector_B.can_project_x4();
	}

	// The ranges were projected with only some of the points of the shapes, so the real overlap can't be smaller.
	// If it's already too large to be the smallest one, then the axis can't change the result.
	// The real ranges are calculated for the others. Returns a mask with the axes that aren't needed.
	_FORCE_INLINE_ int _complete_ranges(const Vector3x4 &p_axes, __m128 &r_min_A, __m128 &r_max_A, __m128 &r_min_B, __m128 &r_max_B) const {
		const __m128 sign_mask = _mm_set1_ps(-0.0f);
		// Much larger than what the rounding errors can be.
		const __m128 value_size = _mm_add_ps(_mm_set1_ps(projector_A.get_value_size() + projector_B.get_value_size() + Math::abs(margin_A) + Math::abs(margin_B)),
				_mm_add_ps(_mm_add_ps(_mm_andnot_ps(sign_mask, r_min_A), _mm_andnot_ps(sign_mask, r_max_A)), _mm_add_ps(_mm_andnot_ps(sign_mask, r_min_B), _mm_andnot_ps(sign_mask, r_max_B))));
		const __m128 error = _mm_mul_ps(value_size, _mm_set1_ps(1e-5f));

		__m128 overlap = _mm_min_ps(_mm_sub_ps(r_max_A, r_min_B), _mm_sub_ps(r_max_B, r_min_A));
		if (withMargin) {
			overlap = _mm_add_ps(overlap, _mm_set1_ps(margin_A + margin_B));
		}
		const int unneeded_mask = _mm_movemask_ps(_mm_cmpgt_ps(_mm_sub_ps(overlap, error), _mm_set1_ps(best_depth)));
		for (int i = 0; i < 4; i++) {
			if (unneeded_mask & (1 << i)) {
				continue;
			}
			const Vector3 axis = p_axes.get(i);
			if (projector_A.is_partial()) {
				projector_A.project_range(axis, ((real_t *)&r_min_A)[i], ((real_t *)&r_max_A)[i]);
			}
			if (projector_B.is_partial()) {
				projector_B.project_range(axis, ((real_t *)&r_min_B)[i], ((real_t *)&r_max_B)[i]);
			}
		}
		return unneeded_mask;
	}

	template <bool isPartial>
	_FORCE_INLINE_ bool _test_axes(const Vector3x4 &p_axes, TestedAxes &r_tested) const {
		const __m128 zero = _mm_setzero_ps();
		const __m128 sign_mask = _mm_set1_ps(-0.0f);

		// Use an upwards separator for the ones that are zero.
		const __m128 epsilon = _mm_set1_ps((real_t)CMP_EPSILON);
		const __m128 is_zero = _mm_and_ps(_mm_and_ps(_mm_cmplt_ps(_mm_andnot_ps(sign_mask, p_axes.x), epsilon), _mm_cmplt_ps(_mm_andnot_ps(sign_mask, p_axes.y), epsilon)), _mm_cmplt_ps(_mm_andnot_ps(sign_mask, p_axes.z), epsilon));
		r_tested.axes = Vector3x4(_mm_andnot_ps(is_zero, p_axes.x), _mm_or_ps(_mm_andnot_ps(is_zero, p_axes.y), _mm_and_ps(is_zero, _mm_set1_ps(1.0f))), _mm_andnot_ps(is_zero, p_axes.z));

		__m128 min_A, max_A, min_B, max_B;
		projector_A.project_range_x4(r_tested.axes, min_A, max_A);
		projector_B.project_range_x4(r_tested.axes, min_B, max_B);

		int unneeded_mask = 0;
		if (isPartial) {
			unneeded_mask = _complete_ranges(r_tested.axes, min_A, max_A, min_B, max_B);
			if (unneeded_mask == 0xF) {
				r_tested.depths = _mm_set1_ps(Math::INF);
				r_tested.is_flipped = zero;
				return true;
			}
		}

		if (withMargin) {
			min_A = _mm_sub_ps(min_A, _mm_set1_ps(margin_A));
			max_A = _mm_add_ps(max_A, _mm_set1_ps(margin_A));
			min_B = _mm_sub_ps(min_B, _mm_set1_ps(margin_B));
			max_B = _mm_add_ps(max_B, _mm_set1_ps(margin_B));
		}

		const __m128 half = _mm_set1_ps(0.5f);
		const __m128 half_size_A = _mm_mul_ps(_mm_sub_ps(max_A, min_A), half);
		const __m128 center_A = _mm_mul_ps(_mm_add_ps(min_A, max_A), half);
		min_B = _mm_sub_ps(_mm_sub_ps(min_B, half_size_A), center_A);
		max_B = _mm_sub_ps(_mm_add_ps(max_B, half_size_A), center_A);

		if (_mm_movemask_ps(_mm_or_ps(_mm_cmpgt_ps(min_B, zero), _mm_cmplt_ps(max_B, zero))) & ~unneeded_mask) {
			return false;
		}

		min_B = _mm_andnot_ps(sign_mask, min_B);
		const __m128 use_max = _mm_cmplt_ps(max_B, min_B);
		r_tested.depths = _mm_or_ps(_mm_and_ps(use_max, max_B), _mm_andnot_ps(use_max, min_B));
		r_tested.is_flipped = _mm_cmpeq_ps(_mm_and_ps(use_max, _mm_set1_ps(1.0f)), zero);
		if (isPartial && unneeded_mask) {
			for (int i = 0; i < 4; i++) {
				if (unneeded_mask & (1 << i)) {
					((real_t *)&r_tested.depths)[i] = Math::INF;
				}
			}
		}
		return true;
	}

	_NO_INLINE_ bool _test_axes_partial(const Vector3x4 &p_axes, TestedAxes &r_tested) const {
		return _test_axes<true>(p_axes, r_tested);
	}

	// Tests 4 axes at once, doing the same operations as `test_axis()` for each of them.
	// Returns `false` if any of them separates the shapes. Otherwise, `add_tested_axes()` has to be used with the results.
	_FORCE_INLINE_ bool test_axes(const Vector3x4 &p_axes, TestedAxes &r_tested) const {
		if (projector_A.is_partial() || projector_B.is_partial()) {
			return _test_axes_partial(p_axes, r_tested);
		}
		return _test_axes<false>(p_axes, r_tested);
	}

	// The order is the first axis of each of the groups, then the second one of each of them, and so on.
	_FORCE_INLINE_ void add_tested_axes(const TestedAxes *p_tested, int p_group_count) {
		__m128 is_better = _mm_setzero_ps();
		for (int i = 0; i < p_group_count; i++) {
			is_better = _mm_or_ps(is_better, _mm_cmplt_ps(p_tested[i].depths, _mm_set1_ps(best_depth)));
		}
		const int better_mask = _mm_movemask_ps(is_better);
		if (better_mask == 0) {
			return;
		}
		for (int i = 0; i < 4; i++) {
			if (better_mask & (1 << i)) {
				for (int j = 0; j < p_group_count; j++) {
					const TestedAxes &tested = p_tested[j];
					add_tested_axis(tested.axes.get(i), _mm_movemask_ps(tested.is_flipped) & (1 << i), ((const real_t *)&tested.depths)[i]);
				}
			}
		}
	}
#endif

	static _FORCE_INLINE_ void test_contact_points(const Vector3 &p_point_A, int p_index_A, const Vector3 &p_point_B, int p_index_B, const Vector3 &normal, void *p_userdata) {
		SeparatorAxisTest<ShapeA, ShapeB, withMargin> *separator = (SeparatorAxisTest<ShapeA, ShapeB, withMargin> *)p_userdata;
		Vector3 axis = (p_point_B - p_point_A);
		real_t depth = axis.length();

		// Filter out bogus directions with a threshold and re-testing axis.
		if (separator->best_depth - depth > 0.001) {
			separator->test_axis(axis / depth);
		}
	}

	_FORCE_INLINE_ void generate_contacts() {
		// nothing to do, don't generate
		if (best_axis == Vector3(0.0, 0.0, 0.0)) {
			return;
		}

		if (!callback->callback) {
			//just was checking intersection?
			callback->collided = true;
			if (callback->prev_axis) {
				*callback->prev_axis = best_axis;
			}
			return;
		}

		static const int max_supports = 16;

		Vector3 supports_A[max_supports];
		int support_count_A;
		GodotShape3D::FeatureType support_type_A;
		shape_A->get_supports(transform_A->basis.xform_inv(-best_axis).normalized(), max_supports, supports_A, support_count_A, support_type_A);
		for (int i = 0; i < support_count_A; i++) {
			supports_A[i] = transform_A->xform(supports_A[i]);
		}

		if (withMargin) {
			for (int i = 0; i < support_count_A; i++) {
				supports_A[i] += -best_axis * margin_A;
			}
		}

		Vector3 supports_B[max_supports];
		int support_count_B;
		GodotShape3D::FeatureType support_type_B;
		shape_B->get_supports(transform_B->basis.xform_inv(best_axis).normalized(), max_supports, supports_B, support_count_B, support_type_B);
		for (int i = 0; i < support_count_B; i++) {
			supports_B[i] = transform_B->xform(supports_B[i]);
		}

		if (withMargin) {
			for (int i = 0; i < support_count_B; i++) {
				supports_B[i] += best_axis * margin_B;
			}
		}

		callback->normal = best_axis;
		if (callback->prev_axis) {
			*callback->prev_axis = best_axis;
		}
		_generate_contacts_from_supports(supports_A, support_count_A, support_type_A, supports_B, support_count_B, support_type_B, callback);

		callback->collided = true;
	}

	_FORCE_INLINE_ SeparatorAxisTest(const ShapeA *p_shape_A, const Transform3D &p_transform_A, const ShapeB *p_shape_B, const Transform3D &p_transform_B, _CollectorCallback *p_callback, real_t p_margin_A = 0, real_t p_margin_B = 0) :
			projector_A(p_shape_A, p_transform_A), projector_B(p_shape_B, p_transform_B) {
		shape_A = p_shape_A;
		shape_B = p_shape_B;
		transform_A = &p_transform_A;
		transform_B = &p_transform_B;
		callback = p_callback;
		margin_A = p_margin_A;
		margin_B = p_margin_B;
	}
};

// Collects the axes to test 4 of them at once, for the pairs that have simple axes.
template <typename ShapeA, typename ShapeB, bool withMargin = false>
class QueuedSeparatorAxisTest : public SeparatorAxisTest<ShapeA, ShapeB, withMargin> {
	using Base = SeparatorAxisTest<ShapeA, ShapeB, withMargin>;

	Vector3 facing_normal;

#ifdef MATH_SSE2
	alignas(16) real_t queued_x[4];
	alignas(16) real_t queued_y[4];
	alignas(16) real_t queued_z[4];
	uint32_t queued_axis_count = 0;
	uint32_t queued_normalized_mask = 0;
	uint32_t queued_facing_mask = 0;

	bool _test_queued_axes() {
		const Vector3x4 queued(_mm_load_ps(queued_x), _mm_load_ps(queued_y), _mm_load_ps(queued_z));
		const auto get_mask = [](uint32_t p_bits) {
			const __m128i bits = _mm_setr_epi32(1, 2, 4, 8);
			return _mm_castsi128_ps(_mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(p_bits), bits), bits));
		};

		Vector3x4 axes = queued.normalized();
		if (queued_normalized_mask) {
			const __m128 mask = get_mask(queued_normalized_mask);
			axes.x = _mm_or_ps(_mm_and_ps(mask, queued.x), _mm_andnot_ps(mask, axes.x));
			axes.y = _mm_or_ps(_mm_and_ps(mask, queued.y), _mm_andnot_ps(mask, axes.y));
			axes.z = _mm_or_ps(_mm_and_ps(mask, queued.z), _mm_andnot_ps(mask, axes.z));
		}
		if (queued_facing_mask) {
			const __m128 is_away = _mm_cmplt_ps(axes.dot(Vector3x4(facing_normal)), _mm_setzero_ps());
			axes = axes ^ _mm_and_ps(_mm_and_ps(is_away, get_mask(queued_facing_mask)), _mm_set1_ps(-0.0f));
		}

		queued_axis_count = 0;
		queued_normalized_mask = 0;
		queued_facing_mask = 0;

		typename Base::TestedAxes tested;
		if (!this->test_axes(axes, tested)) {
			return false;
		}
		this->add_tested_axes(&tested, 1);
		return true;
	}
#endif

public:
	using Base::Base;

	enum AxisFlags {
		AXIS_NORMALIZED = 1, // It's already normalized.
		AXIS_FACING = 2, // Flip it when it points away from the normal that was set with `set_facing_normal()`.
	};

	_FORCE_INLINE_ void set_facing_normal(const Vector3 &p_normal) {
		facing_normal = p_normal;
	}

	// Normalizes and tests an axis, possibly later together with others. They are added in the same order.
	// Once this was used, `test_queued_axes()` is needed before anything else.
	_FORCE_INLINE_ bool queue_axis(const Vector3 &p_axis, uint32_t p_flags = 0) {
#ifdef MATH_SSE2
		if (likely(this->can_test_axes())) {
			queued_x[queued_axis_count] = p_axis.x;
			queued_y[queued_axis_count] = p_axis.y;
			queued_z[queued_axis_count] = p_axis.z;
			queued_normalized_mask |= uint32_t((p_flags & AXIS_NORMALIZED) != 0) << queued_axis_count;
			queued_facing_mask |= uint32_t((p_flags & AXIS_FACING) != 0) << queued_axis_count;
			queued_axis_count++;
			return queued_axis_count < 4 || _test_queued_axes();
		}
#endif
		Vector3 axis = (p_flags & AXIS_NORMALIZED) ? p_axis : p_axis.normalized();
		if ((p_flags & AXIS_FACING) && axis.dot(facing_normal) < 0.0) {
			axis *= -1.0;
		}
		return this->test_axis(axis);
	}

	_FORCE_INLINE_ bool test_queued_axes() {
#ifdef MATH_SSE2
		if (queued_axis_count > 0) {
			// Repeat the last one, this doesn't change anything.
			const uint32_t last = queued_axis_count - 1;
			for (uint32_t i = queued_axis_count; i < 4; i++) {
				queued_x[i] = queued_x[last];
				queued_y[i] = queued_y[last];
				queued_z[i] = queued_z[last];
				queued_normalized_mask |= ((queued_normalized_mask >> last) & 1) << i;
				queued_facing_mask |= ((queued_facing_mask >> last) & 1) << i;
			}
			return _test_queued_axes();
		}
#endif
		return true;
	}
};

/****** SAT TESTS *******/

typedef void (*CollisionFunc)(const GodotShape3D *, const Transform3D &, const GodotShape3D *, const Transform3D &, _CollectorCallback *p_callback, real_t, real_t);

// Perform analytic sphere-sphere collision and report results to collector
template <bool withMargin>
static void analytic_sphere_collision(const Vector3 &p_origin_a, real_t p_radius_a, const Vector3 &p_origin_b, real_t p_radius_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	// Expand the spheres by the margins if enabled
	if (withMargin) {
		p_radius_a += p_margin_a;
		p_radius_b += p_margin_b;
	}

	// Get the vector from sphere B to A
	Vector3 b_to_a = p_origin_a - p_origin_b;

	// Get the length from B to A
	real_t b_to_a_len = b_to_a.length();

	// Calculate the sphere overlap, and bail if not overlapping
	real_t overlap = p_radius_a + p_radius_b - b_to_a_len;
	if (overlap < 0) {
		return;
	}

	// Report collision
	p_collector->collided = true;

	// Bail if there is no callback to receive the A and B collision points.
	if (!p_collector->callback) {
		return;
	}

	// Normalize the B to A vector
	if (b_to_a_len < CMP_EPSILON) {
		b_to_a = Vector3(0, 1, 0); // Spheres coincident, use arbitrary direction
	} else {
		b_to_a /= b_to_a_len;
	}

	// Report collision points. The operations below are intended to minimize
	// floating-point precision errors. This is done by calculating the first
	// collision point from the smaller sphere, and then jumping across to
	// the larger spheres collision point using the overlap distance. This
	// jump is usually small even if the large sphere is massive, and so the
	// second point will not suffer from precision errors.
	if (p_radius_a < p_radius_b) {
		Vector3 point_a = p_origin_a - b_to_a * p_radius_a;
		Vector3 point_b = point_a + b_to_a * overlap;
		p_collector->call(point_a, point_b, b_to_a); // Consider adding b_to_a vector
	} else {
		Vector3 point_b = p_origin_b + b_to_a * p_radius_b;
		Vector3 point_a = point_b - b_to_a * overlap;
		p_collector->call(point_a, point_b, b_to_a); // Consider adding b_to_a vector
	}
}

template <bool withMargin>
static void _collision_sphere_sphere(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotSphereShape3D *sphere_B = static_cast<const GodotSphereShape3D *>(p_b);

	// Perform an analytic sphere collision between the two spheres
	analytic_sphere_collision<withMargin>(
			p_transform_a.origin,
			sphere_A->get_radius() * p_transform_a.basis[0].length(),
			p_transform_b.origin,
			sphere_B->get_radius() * p_transform_b.basis[0].length(),
			p_collector,
			p_margin_a,
			p_margin_b);
}

template <bool withMargin>
static void _collision_sphere_box(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotBoxShape3D *box_B = static_cast<const GodotBoxShape3D *>(p_b);

	// Find the point on the box nearest to the center of the sphere.

	Vector3 center = p_transform_b.affine_inverse().xform(p_transform_a.origin);
	Vector3 extents = box_B->get_half_extents();
	Vector3 nearest(MIN(MAX(center.x, -extents.x), extents.x),
			MIN(MAX(center.y, -extents.y), extents.y),
			MIN(MAX(center.z, -extents.z), extents.z));
	nearest = p_transform_b.xform(nearest);

	// See if it is inside the sphere.

	Vector3 delta = nearest - p_transform_a.origin;
	real_t length = delta.length();
	real_t radius = sphere_A->get_radius() * p_transform_a.basis[0].length();
	if (length > radius + p_margin_a + p_margin_b) {
		return;
	}
	p_collector->collided = true;
	if (!p_collector->callback) {
		return;
	}
	Vector3 axis;
	if (length == 0) {
		// The box passes through the sphere center.  Select an axis based on the box's center.
		axis = (p_transform_b.origin - nearest).normalized();
	} else {
		axis = delta / length;
	}
	Vector3 point_a = p_transform_a.origin + (radius + p_margin_a) * axis;
	Vector3 point_b = (withMargin ? nearest - p_margin_b * axis : nearest);
	p_collector->call(point_a, point_b, axis);
}

template <bool withMargin>
static void _collision_sphere_capsule(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotCapsuleShape3D *capsule_B = static_cast<const GodotCapsuleShape3D *>(p_b);

	real_t scale_A = p_transform_a.basis[0].length();
	real_t scale_B = p_transform_b.basis[0].length();

	// Construct the capsule segment (ball-center to ball-center)
	Vector3 capsule_axis = p_transform_b.basis.get_column(1) * (capsule_B->get_height() * 0.5 - capsule_B->get_radius());
	const Vector3 capsule_segment_a = p_transform_b.origin + capsule_axis;
	const Vector3 capsule_segment_b = p_transform_b.origin - capsule_axis;

	// Get the capsules closest segment-point to the sphere
	Vector3 capsule_closest = Geometry3D::get_closest_point_to_segment(p_transform_a.origin, capsule_segment_a, capsule_segment_b);

	// Perform an analytic sphere collision between the sphere and the sphere-collider in the capsule
	analytic_sphere_collision<withMargin>(
			p_transform_a.origin,
			sphere_A->get_radius() * scale_A,
			capsule_closest,
			capsule_B->get_radius() * scale_B,
			p_collector,
			p_margin_a,
			p_margin_b);
}

template <bool withMargin>
static void analytic_sphere_cylinder_collision(real_t p_radius_a, real_t p_radius_b, real_t p_height_b, const Transform3D &p_transform_a, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	// Find the point on the cylinder nearest to the center of the sphere.

	Vector3 center = p_transform_b.affine_inverse().xform(p_transform_a.origin);
	Vector3 nearest = center;
	real_t scale_A = p_transform_a.basis[0].length();
	real_t r = Math::sqrt(center.x * center.x + center.z * center.z);
	if (r > p_radius_b) {
		real_t scale = p_radius_b / r;
		nearest.x *= scale;
		nearest.z *= scale;
	}
	real_t half_height = p_height_b / 2;
	nearest.y = MIN(MAX(center.y, -half_height), half_height);
	nearest = p_transform_b.xform(nearest);

	// See if it is inside the sphere.

	Vector3 delta = nearest - p_transform_a.origin;
	real_t length = delta.length();
	if (length > p_radius_a * scale_A + p_margin_a + p_margin_b) {
		return;
	}
	p_collector->collided = true;
	if (!p_collector->callback) {
		return;
	}
	Vector3 axis;
	if (length == 0) {
		// The cylinder passes through the sphere center.  Select an axis based on the cylinder's center.
		axis = (p_transform_b.origin - nearest).normalized();
	} else {
		axis = delta / length;
	}
	Vector3 point_a = p_transform_a.origin + (p_radius_a * scale_A + p_margin_a) * axis;
	Vector3 point_b = (withMargin ? nearest - p_margin_b * axis : nearest);
	p_collector->call(point_a, point_b, axis);
}

template <bool withMargin>
static void _collision_sphere_cylinder(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotCylinderShape3D *cylinder_B = static_cast<const GodotCylinderShape3D *>(p_b);

	analytic_sphere_cylinder_collision<withMargin>(sphere_A->get_radius(), cylinder_B->get_radius(), cylinder_B->get_height(), p_transform_a, p_transform_b, p_collector, p_margin_a, p_margin_b);
}

template <bool withMargin>
static void _collision_sphere_convex_polygon(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotConvexPolygonShape3D *convex_polygon_B = static_cast<const GodotConvexPolygonShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotSphereShape3D, GodotConvexPolygonShape3D, withMargin> separator(sphere_A, p_transform_a, convex_polygon_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	const Geometry3D::MeshData &mesh = convex_polygon_B->get_mesh();

	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int face_count = mesh.faces.size();
	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int edge_count = mesh.edges.size();
	const Vector3 *vertices = mesh.vertices.ptr();
	int vertex_count = mesh.vertices.size();

	// Precalculating this makes the transforms faster.
	Basis b_xform_normal = p_transform_b.basis.inverse().transposed();

	// faces of B
	for (int i = 0; i < face_count; i++) {
		Vector3 axis = b_xform_normal.xform(faces[i].plane.normal);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// edges of B
	for (int i = 0; i < edge_count; i++) {
		Vector3 v1 = p_transform_b.xform(vertices[edges[i].vertex_a]);
		Vector3 v2 = p_transform_b.xform(vertices[edges[i].vertex_b]);
		Vector3 v3 = p_transform_a.origin;

		Vector3 n1 = v2 - v1;
		Vector3 n2 = v2 - v3;

		Vector3 axis = n1.cross(n2).cross(n1);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// vertices of B
	for (int i = 0; i < vertex_count; i++) {
		Vector3 v1 = p_transform_b.xform(vertices[i]);
		Vector3 v2 = p_transform_a.origin;

		Vector3 axis = (v2 - v1);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_sphere_face(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotSphereShape3D *sphere_A = static_cast<const GodotSphereShape3D *>(p_a);
	const GodotFaceShape3D *face_B = static_cast<const GodotFaceShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotSphereShape3D, GodotFaceShape3D, withMargin> separator(sphere_A, p_transform_a, face_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	Vector3 vertex[3] = {
		p_transform_b.xform(face_B->vertex[0]),
		p_transform_b.xform(face_B->vertex[1]),
		p_transform_b.xform(face_B->vertex[2]),
	};

	Vector3 normal = (vertex[0] - vertex[2]).cross(vertex[0] - vertex[1]).normalized();

	if (!separator.test_axis(normal)) {
		return;
	}

	separator.set_facing_normal(normal);

	// edges and points of B
	for (int i = 0; i < 3; i++) {
		Vector3 n1 = vertex[i] - p_transform_a.origin;
		if (n1.dot(normal) < 0.0) {
			n1 *= -1.0;
		}

		if (!separator.queue_axis(n1)) {
			return;
		}

		Vector3 n2 = vertex[(i + 1) % 3] - vertex[i];

		Vector3 axis = n1.cross(n2).cross(n2);

		if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
			return;
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	if (!face_B->backface_collision) {
		if (separator.best_axis.dot(normal) < _BACKFACE_NORMAL_THRESHOLD) {
			if (face_B->invert_backface_collision) {
				separator.best_axis = separator.best_axis.bounce(normal);
			} else {
				// Just ignore backface collision.
				return;
			}
		}
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_box_box(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotBoxShape3D *box_A = static_cast<const GodotBoxShape3D *>(p_a);
	const GodotBoxShape3D *box_B = static_cast<const GodotBoxShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotBoxShape3D, GodotBoxShape3D, withMargin> separator(box_A, p_transform_a, box_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	// test faces of A

	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_a.basis.get_column(i);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// test faces of B

	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_b.basis.get_column(i);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// test combined edges
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			Vector3 axis = p_transform_a.basis.get_column(i).cross(p_transform_b.basis.get_column(j));

			if (Math::is_zero_approx(axis.length_squared())) {
				continue;
			}

			if (!separator.queue_axis(axis)) {
				return;
			}
		}
	}

	if (withMargin) {
		//add endpoint test between closest vertices and edges

		// calculate closest point to sphere

		Vector3 ab_vec = p_transform_b.origin - p_transform_a.origin;

		Vector3 cnormal_a = p_transform_a.basis.xform_inv(ab_vec);

		Vector3 support_a = p_transform_a.xform(Vector3(

				(cnormal_a.x < 0) ? -box_A->get_half_extents().x : box_A->get_half_extents().x,
				(cnormal_a.y < 0) ? -box_A->get_half_extents().y : box_A->get_half_extents().y,
				(cnormal_a.z < 0) ? -box_A->get_half_extents().z : box_A->get_half_extents().z));

		Vector3 cnormal_b = p_transform_b.basis.xform_inv(-ab_vec);

		Vector3 support_b = p_transform_b.xform(Vector3(

				(cnormal_b.x < 0) ? -box_B->get_half_extents().x : box_B->get_half_extents().x,
				(cnormal_b.y < 0) ? -box_B->get_half_extents().y : box_B->get_half_extents().y,
				(cnormal_b.z < 0) ? -box_B->get_half_extents().z : box_B->get_half_extents().z));

		Vector3 axis_ab = (support_a - support_b);

		if (!separator.queue_axis(axis_ab)) {
			return;
		}

		//now try edges, which become cylinders!

		for (int i = 0; i < 3; i++) {
			//a ->b
			Vector3 axis_a = p_transform_a.basis.get_column(i);

			if (!separator.queue_axis(axis_ab.cross(axis_a).cross(axis_a))) {
				return;
			}

			//b ->a
			Vector3 axis_b = p_transform_b.basis.get_column(i);

			if (!separator.queue_axis(axis_ab.cross(axis_b).cross(axis_b))) {
				return;
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_box_capsule(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotBoxShape3D *box_A = static_cast<const GodotBoxShape3D *>(p_a);
	const GodotCapsuleShape3D *capsule_B = static_cast<const GodotCapsuleShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotBoxShape3D, GodotCapsuleShape3D, withMargin> separator(box_A, p_transform_a, capsule_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	// faces of A
	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_a.basis.get_column(i);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	Vector3 cyl_axis = p_transform_b.basis.get_column(1).normalized();

	// edges of A, capsule cylinder

	for (int i = 0; i < 3; i++) {
		// cylinder
		Vector3 box_axis = p_transform_a.basis.get_column(i);
		Vector3 axis = box_axis.cross(cyl_axis);
		if (Math::is_zero_approx(axis.length_squared())) {
			continue;
		}

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// points of A, capsule cylinder
	// this sure could be made faster somehow..

	for (int i = 0; i < 2; i++) {
		for (int j = 0; j < 2; j++) {
			for (int k = 0; k < 2; k++) {
				Vector3 he = box_A->get_half_extents();
				he.x *= (i * 2 - 1);
				he.y *= (j * 2 - 1);
				he.z *= (k * 2 - 1);
				Vector3 point = p_transform_a.origin;
				for (int l = 0; l < 3; l++) {
					point += p_transform_a.basis.get_column(l) * he[l];
				}

				//Vector3 axis = (point - cyl_axis * cyl_axis.dot(point)).normalized();
				Vector3 axis = Plane(cyl_axis).project(point);

				if (!separator.queue_axis(axis)) {
					return;
				}
			}
		}
	}

	// capsule balls, edges of A

	for (int i = 0; i < 2; i++) {
		Vector3 capsule_axis = p_transform_b.basis.get_column(1) * (capsule_B->get_height() * 0.5 - capsule_B->get_radius());

		Vector3 sphere_pos = p_transform_b.origin + ((i == 0) ? capsule_axis : -capsule_axis);

		Vector3 cnormal = p_transform_a.xform_inv(sphere_pos);

		Vector3 cpoint = p_transform_a.xform(Vector3(

				(cnormal.x < 0) ? -box_A->get_half_extents().x : box_A->get_half_extents().x,
				(cnormal.y < 0) ? -box_A->get_half_extents().y : box_A->get_half_extents().y,
				(cnormal.z < 0) ? -box_A->get_half_extents().z : box_A->get_half_extents().z));

		// use point to test axis
		Vector3 point_axis = (sphere_pos - cpoint).normalized();

		if (!separator.queue_axis(point_axis, separator.AXIS_NORMALIZED)) {
			return;
		}

		// test edges of A

		for (int j = 0; j < 3; j++) {
			Vector3 axis = point_axis.cross(p_transform_a.basis.get_column(j)).cross(p_transform_a.basis.get_column(j));

			if (!separator.queue_axis(axis)) {
				return;
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_box_cylinder(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotBoxShape3D *box_A = static_cast<const GodotBoxShape3D *>(p_a);
	const GodotCylinderShape3D *cylinder_B = static_cast<const GodotCylinderShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotBoxShape3D, GodotCylinderShape3D, withMargin> separator(box_A, p_transform_a, cylinder_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	// Faces of A.
	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_a.basis.get_column(i);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	Vector3 cyl_axis = p_transform_b.basis.get_column(1).normalized();

	// Cylinder end caps.
	{
		if (!separator.queue_axis(cyl_axis, separator.AXIS_NORMALIZED)) {
			return;
		}
	}

	// Edges of A, cylinder lateral surface.
	for (int i = 0; i < 3; i++) {
		Vector3 box_axis = p_transform_a.basis.get_column(i);
		Vector3 axis = box_axis.cross(cyl_axis);
		if (Math::is_zero_approx(axis.length_squared())) {
			continue;
		}

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// Gather points of A.
	Vector3 vertices_A[8];
	Vector3 box_extent = box_A->get_half_extents();
	for (int i = 0; i < 2; i++) {
		for (int j = 0; j < 2; j++) {
			for (int k = 0; k < 2; k++) {
				Vector3 extent = box_extent;
				extent.x *= (i * 2 - 1);
				extent.y *= (j * 2 - 1);
				extent.z *= (k * 2 - 1);
				Vector3 &point = vertices_A[i * 2 * 2 + j * 2 + k];
				point = p_transform_a.origin;
				for (int l = 0; l < 3; l++) {
					point += p_transform_a.basis.get_column(l) * extent[l];
				}
			}
		}
	}

	// Points of A, cylinder lateral surface.
	for (int i = 0; i < 8; i++) {
		const Vector3 &point = vertices_A[i];
		Vector3 axis = Plane(cyl_axis).project(point);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// Edges of A, cylinder end caps rim.
	int edges_start_A[12] = { 0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3 };
	int edges_end_A[12] = { 1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7 };

	Vector3 cap_axis = cyl_axis * (cylinder_B->get_height() * 0.5);

	for (int i = 0; i < 2; i++) {
		Vector3 cap_pos = p_transform_b.origin + ((i == 0) ? cap_axis : -cap_axis);

		for (int e = 0; e < 12; e++) {
			const Vector3 &edge_start = vertices_A[edges_start_A[e]];
			const Vector3 &edge_end = vertices_A[edges_end_A[e]];

			Vector3 edge_dir = (edge_end - edge_start);
			edge_dir.normalize();

			real_t edge_dot = edge_dir.dot(cyl_axis);
			if (Math::is_zero_approx(edge_dot)) {
				// Edge is perpendicular to cylinder axis.
				continue;
			}

			// Calculate intersection between edge and circle plane.
			Vector3 edge_diff = cap_pos - edge_start;
			real_t diff_dot = edge_diff.dot(cyl_axis);
			Vector3 intersection = edge_start + edge_dir * diff_dot / edge_dot;

			// Calculate tangent that touches intersection.
			Vector3 tangent = (cap_pos - intersection).cross(cyl_axis);

			// Axis is orthogonal both to tangent and edge direction.
			Vector3 axis = tangent.cross(edge_dir);

			if (!separator.queue_axis(axis)) {
				return;
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_box_convex_polygon(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotBoxShape3D *box_A = static_cast<const GodotBoxShape3D *>(p_a);
	const GodotConvexPolygonShape3D *convex_polygon_B = static_cast<const GodotConvexPolygonShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotBoxShape3D, GodotConvexPolygonShape3D, withMargin> separator(box_A, p_transform_a, convex_polygon_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	const Geometry3D::MeshData &mesh = convex_polygon_B->get_mesh();

	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int face_count = mesh.faces.size();
	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int edge_count = mesh.edges.size();
	const Vector3 *vertices = mesh.vertices.ptr();
	int vertex_count = mesh.vertices.size();

	// faces of A
	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_a.basis.get_column(i);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// Precalculating this makes the transforms faster.
	Basis b_xform_normal = p_transform_b.basis.inverse().transposed();

	// faces of B
	for (int i = 0; i < face_count; i++) {
		Vector3 axis = b_xform_normal.xform(faces[i].plane.normal);

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// A<->B edges
	for (int i = 0; i < 3; i++) {
		Vector3 e1 = p_transform_a.basis.get_column(i);

		for (int j = 0; j < edge_count; j++) {
			Vector3 e2 = p_transform_b.basis.xform(vertices[edges[j].vertex_a]) - p_transform_b.basis.xform(vertices[edges[j].vertex_b]);

			Vector3 axis = e1.cross(e2);

			if (!separator.queue_axis(axis)) {
				return;
			}
		}
	}

	if (withMargin) {
		// calculate closest points between vertices and box edges
		for (int v = 0; v < vertex_count; v++) {
			Vector3 vtxb = p_transform_b.xform(vertices[v]);
			Vector3 ab_vec = vtxb - p_transform_a.origin;

			Vector3 cnormal_a = p_transform_a.basis.xform_inv(ab_vec);

			Vector3 support_a = p_transform_a.xform(Vector3(

					(cnormal_a.x < 0) ? -box_A->get_half_extents().x : box_A->get_half_extents().x,
					(cnormal_a.y < 0) ? -box_A->get_half_extents().y : box_A->get_half_extents().y,
					(cnormal_a.z < 0) ? -box_A->get_half_extents().z : box_A->get_half_extents().z));

			Vector3 axis_ab = support_a - vtxb;

			if (!separator.queue_axis(axis_ab)) {
				return;
			}

			//now try edges, which become cylinders!

			for (int i = 0; i < 3; i++) {
				//a ->b
				Vector3 axis_a = p_transform_a.basis.get_column(i);

				if (!separator.queue_axis(axis_ab.cross(axis_a).cross(axis_a))) {
					return;
				}
			}
		}

		//convex edges and box points
		for (int i = 0; i < 2; i++) {
			for (int j = 0; j < 2; j++) {
				for (int k = 0; k < 2; k++) {
					Vector3 he = box_A->get_half_extents();
					he.x *= (i * 2 - 1);
					he.y *= (j * 2 - 1);
					he.z *= (k * 2 - 1);
					Vector3 point = p_transform_a.origin;
					for (int l = 0; l < 3; l++) {
						point += p_transform_a.basis.get_column(l) * he[l];
					}

					for (int e = 0; e < edge_count; e++) {
						Vector3 p1 = p_transform_b.xform(vertices[edges[e].vertex_a]);
						Vector3 p2 = p_transform_b.xform(vertices[edges[e].vertex_b]);
						Vector3 n = (p2 - p1);

						if (!separator.queue_axis((point - p2).cross(n).cross(n))) {
							return;
						}
					}
				}
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_box_face(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotBoxShape3D *box_A = static_cast<const GodotBoxShape3D *>(p_a);
	const GodotFaceShape3D *face_B = static_cast<const GodotFaceShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotBoxShape3D, GodotFaceShape3D, withMargin> separator(box_A, p_transform_a, face_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	Vector3 vertex[3] = {
		p_transform_b.xform(face_B->vertex[0]),
		p_transform_b.xform(face_B->vertex[1]),
		p_transform_b.xform(face_B->vertex[2]),
	};

	Vector3 normal = (vertex[0] - vertex[2]).cross(vertex[0] - vertex[1]).normalized();

	if (!separator.test_axis(normal)) {
		return;
	}

	separator.set_facing_normal(normal);

	// faces of A
	for (int i = 0; i < 3; i++) {
		Vector3 axis = p_transform_a.basis.get_column(i);

		if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
			return;
		}
	}

	// combined edges

	for (int i = 0; i < 3; i++) {
		Vector3 e = vertex[i] - vertex[(i + 1) % 3];

		for (int j = 0; j < 3; j++) {
			Vector3 axis = e.cross(p_transform_a.basis.get_column(j));

			if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
				return;
			}
		}
	}

	if (withMargin) {
		// calculate closest points between vertices and box edges
		for (int v = 0; v < 3; v++) {
			Vector3 ab_vec = vertex[v] - p_transform_a.origin;

			Vector3 cnormal_a = p_transform_a.basis.xform_inv(ab_vec);

			Vector3 support_a = p_transform_a.xform(Vector3(

					(cnormal_a.x < 0) ? -box_A->get_half_extents().x : box_A->get_half_extents().x,
					(cnormal_a.y < 0) ? -box_A->get_half_extents().y : box_A->get_half_extents().y,
					(cnormal_a.z < 0) ? -box_A->get_half_extents().z : box_A->get_half_extents().z));

			Vector3 axis_ab = support_a - vertex[v];
			if (axis_ab.dot(normal) < 0.0) {
				axis_ab *= -1.0;
			}

			if (!separator.queue_axis(axis_ab)) {
				return;
			}

			//now try edges, which become cylinders!

			for (int i = 0; i < 3; i++) {
				//a ->b
				Vector3 axis_a = p_transform_a.basis.get_column(i);

				Vector3 axis = axis_ab.cross(axis_a).cross(axis_a);

				if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
					return;
				}
			}
		}

		//convex edges and box points, there has to be a way to speed up this (get closest point?)
		for (int i = 0; i < 2; i++) {
			for (int j = 0; j < 2; j++) {
				for (int k = 0; k < 2; k++) {
					Vector3 he = box_A->get_half_extents();
					he.x *= (i * 2 - 1);
					he.y *= (j * 2 - 1);
					he.z *= (k * 2 - 1);
					Vector3 point = p_transform_a.origin;
					for (int l = 0; l < 3; l++) {
						point += p_transform_a.basis.get_column(l) * he[l];
					}

					for (int e = 0; e < 3; e++) {
						Vector3 p1 = vertex[e];
						Vector3 p2 = vertex[(e + 1) % 3];

						Vector3 n = (p2 - p1);

						Vector3 axis = (point - p2).cross(n).cross(n);

						if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
							return;
						}
					}
				}
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	if (!face_B->backface_collision) {
		if (separator.best_axis.dot(normal) < _BACKFACE_NORMAL_THRESHOLD) {
			if (face_B->invert_backface_collision) {
				separator.best_axis = separator.best_axis.bounce(normal);
			} else {
				// Just ignore backface collision.
				return;
			}
		}
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_capsule_capsule(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCapsuleShape3D *capsule_A = static_cast<const GodotCapsuleShape3D *>(p_a);
	const GodotCapsuleShape3D *capsule_B = static_cast<const GodotCapsuleShape3D *>(p_b);

	real_t scale_A = p_transform_a.basis[0].length();
	real_t scale_B = p_transform_b.basis[0].length();

	// Get the closest points between the capsule segments
	Vector3 capsule_A_closest;
	Vector3 capsule_B_closest;
	Vector3 capsule_A_axis = p_transform_a.basis.get_column(1) * (capsule_A->get_height() * 0.5 - capsule_A->get_radius());
	Vector3 capsule_B_axis = p_transform_b.basis.get_column(1) * (capsule_B->get_height() * 0.5 - capsule_B->get_radius());
	Geometry3D::get_closest_points_between_segments(
			p_transform_a.origin + capsule_A_axis,
			p_transform_a.origin - capsule_A_axis,
			p_transform_b.origin + capsule_B_axis,
			p_transform_b.origin - capsule_B_axis,
			capsule_A_closest,
			capsule_B_closest);

	// Perform the analytic collision between the two closest capsule spheres
	analytic_sphere_collision<withMargin>(
			capsule_A_closest,
			capsule_A->get_radius() * scale_A,
			capsule_B_closest,
			capsule_B->get_radius() * scale_B,
			p_collector,
			p_margin_a,
			p_margin_b);
}

template <bool withMargin>
static void _collision_capsule_cylinder(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCapsuleShape3D *capsule_A = static_cast<const GodotCapsuleShape3D *>(p_a);
	const GodotCylinderShape3D *cylinder_B = static_cast<const GodotCylinderShape3D *>(p_b);

	// Find the closest points between the axes of the two objects.

	Vector3 capsule_A_closest;
	Vector3 cylinder_B_closest;
	Vector3 capsule_A_axis = p_transform_a.basis.get_column(1) * (capsule_A->get_height() * 0.5 - capsule_A->get_radius());
	Vector3 cylinder_B_axis = p_transform_b.basis.get_column(1) * (cylinder_B->get_height() * 0.5);
	Geometry3D::get_closest_points_between_segments(
			p_transform_a.origin + capsule_A_axis,
			p_transform_a.origin - capsule_A_axis,
			p_transform_b.origin + cylinder_B_axis,
			p_transform_b.origin - cylinder_B_axis,
			capsule_A_closest,
			cylinder_B_closest);

	// Perform the collision test between the cylinder and the nearest sphere on the capsule axis.

	Transform3D sphere_transform(p_transform_a.basis, capsule_A_closest);
	analytic_sphere_cylinder_collision<withMargin>(capsule_A->get_radius(), cylinder_B->get_radius(), cylinder_B->get_height(), sphere_transform, p_transform_b, p_collector, p_margin_a, p_margin_b);
}

#ifdef MATH_SSE2

// These get 4 consecutive elements. The last one is repeated at the end, testing the same axis again changes nothing.

static _FORCE_INLINE_ Vector3x4 get_face_normals_x4(const Geometry3D::MeshData::Face *p_faces, int p_count, int p_from) {
	const int last = p_count - 1;
	return Vector3x4(p_faces[p_from].plane.normal, p_faces[MIN(p_from + 1, last)].plane.normal, p_faces[MIN(p_from + 2, last)].plane.normal, p_faces[MIN(p_from + 3, last)].plane.normal);
}

static _FORCE_INLINE_ Vector3x4 get_vertices_x4(const Vector3 *p_vertices, int p_count, int p_from) {
	const int last = p_count - 1;
	return Vector3x4(p_vertices[p_from], p_vertices[MIN(p_from + 1, last)], p_vertices[MIN(p_from + 2, last)], p_vertices[MIN(p_from + 3, last)]);
}

static _FORCE_INLINE_ void get_edge_vertices_x4(const Geometry3D::MeshData::Edge *p_edges, int p_count, const Vector3 *p_vertices, int p_from, Vector3x4 &r_vertices_a, Vector3x4 &r_vertices_b) {
	const int last = p_count - 1;
	const Geometry3D::MeshData::Edge &a = p_edges[p_from];
	const Geometry3D::MeshData::Edge &b = p_edges[MIN(p_from + 1, last)];
	const Geometry3D::MeshData::Edge &c = p_edges[MIN(p_from + 2, last)];
	const Geometry3D::MeshData::Edge &d = p_edges[MIN(p_from + 3, last)];
	r_vertices_a = Vector3x4(p_vertices[a.vertex_a], p_vertices[b.vertex_a], p_vertices[c.vertex_a], p_vertices[d.vertex_a]);
	r_vertices_b = Vector3x4(p_vertices[a.vertex_b], p_vertices[b.vertex_b], p_vertices[c.vertex_b], p_vertices[d.vertex_b]);
}

#endif // MATH_SSE2

template <bool withMargin>
static void _collision_capsule_convex_polygon(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCapsuleShape3D *capsule_A = static_cast<const GodotCapsuleShape3D *>(p_a);
	const GodotConvexPolygonShape3D *convex_polygon_B = static_cast<const GodotConvexPolygonShape3D *>(p_b);

	SeparatorAxisTest<GodotCapsuleShape3D, GodotConvexPolygonShape3D, withMargin> separator(capsule_A, p_transform_a, convex_polygon_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	const Geometry3D::MeshData &mesh = convex_polygon_B->get_mesh();

	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int face_count = mesh.faces.size();
	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int edge_count = mesh.edges.size();
	const Vector3 *vertices = mesh.vertices.ptr();

	// Precalculating this makes the transforms faster.
	Basis b_xform_normal = p_transform_b.basis.inverse().transposed();

#ifdef MATH_SSE2
	if (separator.can_test_axes()) {
		typename decltype(separator)::TestedAxes tested;

		// faces of B
		const Basisx4 b_xform_normal_x4(b_xform_normal);
		for (int i = 0; i < face_count; i += 4) {
			if (!separator.test_axes(b_xform_normal_x4.xform(get_face_normals_x4(faces, face_count, i)).normalized(), tested)) {
				return;
			}
			separator.add_tested_axes(&tested, 1);
		}

		// edges of B, capsule cylinder
		const Basisx4 basis_b(p_transform_b.basis);
		const Vector3x4 capsule_direction(p_transform_a.basis.get_column(1));
		for (int i = 0; i < edge_count; i += 4) {
			Vector3x4 vertices_a, vertices_b;
			get_edge_vertices_x4(edges, edge_count, vertices, i, vertices_a, vertices_b);
			const Vector3x4 edge_axes = basis_b.xform(vertices_a) - basis_b.xform(vertices_b);
			if (!separator.test_axes(edge_axes.cross(capsule_direction).normalized(), tested)) {
				return;
			}
			separator.add_tested_axes(&tested, 1);
		}

		// capsule balls, edges of B
		const Vector3 capsule_axis = p_transform_a.basis.get_column(1) * (capsule_A->get_height() * 0.5 - capsule_A->get_radius());
		const Vector3x4 origin_b(p_transform_b.origin);
		for (int i = 0; i < 2; i++) {
			const Vector3x4 sphere_pos(p_transform_a.origin + ((i == 0) ? capsule_axis : -capsule_axis));
			for (int j = 0; j < edge_count; j += 4) {
				Vector3x4 vertices_a, vertices_b;
				get_edge_vertices_x4(edges, edge_count, vertices, j, vertices_a, vertices_b);
				const Vector3x4 rotated_a = basis_b.xform(vertices_a);
				const Vector3x4 n1 = sphere_pos - (rotated_a + origin_b);
				const Vector3x4 n2 = rotated_a - basis_b.xform(vertices_b);
				if (!separator.test_axes(n1.cross(n2).cross(n2).normalized(), tested)) {
					return;
				}
				separator.add_tested_axes(&tested, 1);
			}
		}

		separator.generate_contacts();
		return;
	}
#endif

	// faces of B
	for (int i = 0; i < face_count; i++) {
		Vector3 axis = b_xform_normal.xform(faces[i].plane.normal).normalized();

		if (!separator.test_axis(axis)) {
			return;
		}
	}

	// edges of B, capsule cylinder

	for (int i = 0; i < edge_count; i++) {
		// cylinder
		Vector3 edge_axis = p_transform_b.basis.xform(vertices[edges[i].vertex_a]) - p_transform_b.basis.xform(vertices[edges[i].vertex_b]);
		Vector3 axis = edge_axis.cross(p_transform_a.basis.get_column(1)).normalized();

		if (!separator.test_axis(axis)) {
			return;
		}
	}

	// capsule balls, edges of B

	for (int i = 0; i < 2; i++) {
		// edges of B, capsule cylinder

		Vector3 capsule_axis = p_transform_a.basis.get_column(1) * (capsule_A->get_height() * 0.5 - capsule_A->get_radius());

		Vector3 sphere_pos = p_transform_a.origin + ((i == 0) ? capsule_axis : -capsule_axis);

		for (int j = 0; j < edge_count; j++) {
			Vector3 n1 = sphere_pos - p_transform_b.xform(vertices[edges[j].vertex_a]);
			Vector3 n2 = p_transform_b.basis.xform(vertices[edges[j].vertex_a]) - p_transform_b.basis.xform(vertices[edges[j].vertex_b]);

			Vector3 axis = n1.cross(n2).cross(n2).normalized();

			if (!separator.test_axis(axis)) {
				return;
			}
		}
	}

	separator.generate_contacts();
}

#ifdef MATH_SSE2

// Tests the axes of all of the edges of a face against a capsule, which are the same tests for each of the edges.
// Returns `false` if any of them separates the shapes.
template <typename Separator>
static _FORCE_INLINE_ bool _test_capsule_face_edges_axes(Separator &r_separator, const Vector3 &p_capsule_origin, const Vector3 &p_capsule_axis, const Vector3 *p_vertices, const Vector3 &p_normal) {
	// The last edge is used twice, testing the same axis again changes nothing.
	const Vector3x4 vertex(p_vertices[0], p_vertices[1], p_vertices[2], p_vertices[2]);
	const Vector3x4 next_vertex(p_vertices[1], p_vertices[2], p_vertices[0], p_vertices[0]);
	const Vector3x4 normal(p_normal);
	const Vector3x4 origin(p_capsule_origin);
	const Vector3x4 capsule_axis(p_capsule_axis);

	typename Separator::TestedAxes tested[6];

	// The order only matters when adding the results. These are tested starting with the ones that are more likely to separate them.
	const Vector3x4 edge_axis = vertex - next_vertex;

	// point-spheres
	const Vector3x4 point_axis_1 = (Vector3x4(p_capsule_origin + p_capsule_axis) - vertex).facing(normal);
	const Vector3x4 point_axis_2 = (Vector3x4(p_capsule_origin + -p_capsule_axis) - vertex).facing(normal);
	if (!r_separator.test_axes(point_axis_2.cross(edge_axis).cross(edge_axis).facing(normal).normalized(), tested[5])) {
		return false;
	}

	// edge-cylinder
	if (!r_separator.test_axes(edge_axis.cross(capsule_axis).normalized().facing(normal), tested[0])) {
		return false;
	}
	if (!r_separator.test_axes(point_axis_1.cross(edge_axis).cross(edge_axis).facing(normal).normalized(), tested[3])) {
		return false;
	}
	if (!r_separator.test_axes((origin - vertex).cross(capsule_axis).cross(capsule_axis).normalized().facing(normal), tested[1])) {
		return false;
	}

	if (!r_separator.test_axes(point_axis_2.normalized(), tested[4])) {
		return false;
	}
	if (!r_separator.test_axes(point_axis_1.normalized(), tested[2])) {
		return false;
	}

	r_separator.add_tested_axes(tested, 6);
	return true;
}

#endif // MATH_SSE2

template <bool withMargin>
static void _collision_capsule_face(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCapsuleShape3D *capsule_A = static_cast<const GodotCapsuleShape3D *>(p_a);
	const GodotFaceShape3D *face_B = static_cast<const GodotFaceShape3D *>(p_b);

	SeparatorAxisTest<GodotCapsuleShape3D, GodotFaceShape3D, withMargin> separator(capsule_A, p_transform_a, face_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	Vector3 vertex[3] = {
		p_transform_b.xform(face_B->vertex[0]),
		p_transform_b.xform(face_B->vertex[1]),
		p_transform_b.xform(face_B->vertex[2]),
	};

	Vector3 normal = (vertex[0] - vertex[2]).cross(vertex[0] - vertex[1]).normalized();

	if (!separator.test_axis(normal)) {
		return;
	}

	// edges of B, capsule cylinder

	Vector3 capsule_axis = p_transform_a.basis.get_column(1) * (capsule_A->get_height() * 0.5 - capsule_A->get_radius());

	bool edges_tested = false;

#ifdef MATH_SSE2
	if (!_test_capsule_face_edges_axes(separator, p_transform_a.origin, capsule_axis, vertex, normal)) {
		return;
	}
	edges_tested = true;
#endif

	for (int i = 0; i < 3 && !edges_tested; i++) {
		// edge-cylinder
		Vector3 edge_axis = vertex[i] - vertex[(i + 1) % 3];

		Vector3 axis = edge_axis.cross(capsule_axis).normalized();
		if (axis.dot(normal) < 0.0) {
			axis *= -1.0;
		}

		if (!separator.test_axis(axis)) {
			return;
		}

		Vector3 dir_axis = (p_transform_a.origin - vertex[i]).cross(capsule_axis).cross(capsule_axis).normalized();
		if (dir_axis.dot(normal) < 0.0) {
			dir_axis *= -1.0;
		}

		if (!separator.test_axis(dir_axis)) {
			return;
		}

		for (int j = 0; j < 2; j++) {
			// point-spheres
			Vector3 sphere_pos = p_transform_a.origin + ((j == 0) ? capsule_axis : -capsule_axis);

			Vector3 n1 = sphere_pos - vertex[i];
			if (n1.dot(normal) < 0.0) {
				n1 *= -1.0;
			}

			if (!separator.test_axis(n1.normalized())) {
				return;
			}

			Vector3 n2 = edge_axis;

			axis = n1.cross(n2).cross(n2);
			if (axis.dot(normal) < 0.0) {
				axis *= -1.0;
			}

			if (!separator.test_axis(axis.normalized())) {
				return;
			}
		}
	}

	if (!face_B->backface_collision) {
		if (separator.best_axis.dot(normal) < _BACKFACE_NORMAL_THRESHOLD) {
			if (face_B->invert_backface_collision) {
				separator.best_axis = separator.best_axis.bounce(normal);
			} else {
				// Just ignore backface collision.
				return;
			}
		}
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_cylinder_cylinder(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCylinderShape3D *cylinder_A = static_cast<const GodotCylinderShape3D *>(p_a);
	const GodotCylinderShape3D *cylinder_B = static_cast<const GodotCylinderShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotCylinderShape3D, GodotCylinderShape3D, withMargin> separator(cylinder_A, p_transform_a, cylinder_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	Vector3 cylinder_A_axis = p_transform_a.basis.get_column(1);
	Vector3 cylinder_B_axis = p_transform_b.basis.get_column(1);

	if (!separator.test_previous_axis()) {
		return;
	}

	// Cylinder A end caps.
	if (!separator.queue_axis(cylinder_A_axis)) {
		return;
	}

	// Cylinder B end caps.
	if (!separator.queue_axis(cylinder_B_axis)) {
		return;
	}

	Vector3 cylinder_diff = p_transform_b.origin - p_transform_a.origin;

	// Cylinder A lateral surface.
	if (!separator.queue_axis(cylinder_A_axis.cross(cylinder_diff).cross(cylinder_A_axis))) {
		return;
	}

	// Cylinder B lateral surface.
	if (!separator.queue_axis(cylinder_B_axis.cross(cylinder_diff).cross(cylinder_B_axis))) {
		return;
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	real_t proj = cylinder_A_axis.cross(cylinder_B_axis).cross(cylinder_B_axis).dot(cylinder_A_axis);
	if (Math::is_zero_approx(proj)) {
		// Parallel cylinders, handle with specific axes only.
		// Note: GJKEPA with no margin can lead to degenerate cases in this situation.
		separator.generate_contacts();
		return;
	}

	GodotCollisionSolver3D::CallbackResult callback = SeparatorAxisTest<GodotCylinderShape3D, GodotCylinderShape3D, withMargin>::test_contact_points;

	SeparatorAxisTest<GodotCylinderShape3D, GodotCylinderShape3D, withMargin> *separator_ptr = &separator;

	// Fallback to generic algorithm to find the best separating axis.
	if (!fallback_collision_solver(p_a, p_transform_a, p_b, p_transform_b, callback, separator_ptr, false, p_margin_a, p_margin_b)) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_cylinder_convex_polygon(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCylinderShape3D *cylinder_A = static_cast<const GodotCylinderShape3D *>(p_a);
	const GodotConvexPolygonShape3D *convex_polygon_B = static_cast<const GodotConvexPolygonShape3D *>(p_b);

	SeparatorAxisTest<GodotCylinderShape3D, GodotConvexPolygonShape3D, withMargin> separator(cylinder_A, p_transform_a, convex_polygon_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	GodotCollisionSolver3D::CallbackResult callback = SeparatorAxisTest<GodotCylinderShape3D, GodotConvexPolygonShape3D, withMargin>::test_contact_points;

	// Fallback to generic algorithm to find the best separating axis.
	if (!fallback_collision_solver(p_a, p_transform_a, p_b, p_transform_b, callback, &separator, false, p_margin_a, p_margin_b)) {
		return;
	}

	separator.generate_contacts();
}

template <bool withMargin>
static void _collision_cylinder_face(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotCylinderShape3D *cylinder_A = static_cast<const GodotCylinderShape3D *>(p_a);
	const GodotFaceShape3D *face_B = static_cast<const GodotFaceShape3D *>(p_b);

	QueuedSeparatorAxisTest<GodotCylinderShape3D, GodotFaceShape3D, withMargin> separator(cylinder_A, p_transform_a, face_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	Vector3 vertex[3] = {
		p_transform_b.xform(face_B->vertex[0]),
		p_transform_b.xform(face_B->vertex[1]),
		p_transform_b.xform(face_B->vertex[2]),
	};

	Vector3 normal = (vertex[0] - vertex[2]).cross(vertex[0] - vertex[1]).normalized();

	// Face B normal.
	if (!separator.test_axis(normal)) {
		return;
	}

	separator.set_facing_normal(normal);

	Vector3 cyl_axis = p_transform_a.basis.get_column(1).normalized();
	if (cyl_axis.dot(normal) < 0.0) {
		cyl_axis *= -1.0;
	}

	// Cylinder end caps.
	if (!separator.queue_axis(cyl_axis, separator.AXIS_NORMALIZED)) {
		return;
	}

	// Edges of B, cylinder lateral surface.
	for (int i = 0; i < 3; i++) {
		Vector3 edge_axis = vertex[i] - vertex[(i + 1) % 3];
		Vector3 axis = edge_axis.cross(cyl_axis);
		if (Math::is_zero_approx(axis.length_squared())) {
			continue;
		}

		if (axis.dot(normal) < 0.0) {
			axis *= -1.0;
		}

		if (!separator.queue_axis(axis)) {
			return;
		}
	}

	// Points of B, cylinder lateral surface.
	for (int i = 0; i < 3; i++) {
		const Vector3 point = vertex[i] - p_transform_a.origin;
		Vector3 axis = Plane(cyl_axis).project(point);

		if (!separator.queue_axis(axis, separator.AXIS_FACING)) {
			return;
		}
	}

	// Edges of B, cylinder end caps rim.
	Vector3 cap_axis = cyl_axis * (cylinder_A->get_height() * 0.5);

	for (int i = 0; i < 2; i++) {
		Vector3 cap_pos = p_transform_a.origin + ((i == 0) ? cap_axis : -cap_axis);

		for (int j = 0; j < 3; j++) {
			const Vector3 &edge_start = vertex[j];
			const Vector3 &edge_end = vertex[(j + 1) % 3];
			Vector3 edge_dir = edge_end - edge_start;
			edge_dir.normalize();

			real_t edge_dot = edge_dir.dot(cyl_axis);
			if (Math::is_zero_approx(edge_dot)) {
				// Edge is perpendicular to cylinder axis.
				continue;
			}

			// Calculate intersection between edge and circle plane.
			Vector3 edge_diff = cap_pos - edge_start;
			real_t diff_dot = edge_diff.dot(cyl_axis);
			Vector3 intersection = edge_start + edge_dir * diff_dot / edge_dot;

			// Calculate tangent that touches intersection.
			Vector3 tangent = (cap_pos - intersection).cross(cyl_axis);

			// Axis is orthogonal both to tangent and edge direction.
			Vector3 axis = tangent.cross(edge_dir);
			if (axis.dot(normal) < 0.0) {
				axis *= -1.0;
			}

			if (!separator.queue_axis(axis)) {
				return;
			}
		}
	}

	if (!separator.test_queued_axes()) {
		return;
	}

	if (!face_B->backface_collision) {
		if (separator.best_axis.dot(normal) < _BACKFACE_NORMAL_THRESHOLD) {
			if (face_B->invert_backface_collision) {
				separator.best_axis = separator.best_axis.bounce(normal);
			} else {
				// Just ignore backface collision.
				return;
			}
		}
	}

	separator.generate_contacts();
}

static _FORCE_INLINE_ bool is_minkowski_face(const Vector3 &A, const Vector3 &B, const Vector3 &B_x_A, const Vector3 &C, const Vector3 &D, const Vector3 &D_x_C) {
	// Test if arcs AB and CD intersect on the unit sphere
	real_t CBA = C.dot(B_x_A);
	real_t DBA = D.dot(B_x_A);
	real_t ADC = A.dot(D_x_C);
	real_t BDC = B.dot(D_x_C);

	return (CBA * DBA < 0.0f) && (ADC * BDC < 0.0f) && (CBA * BDC > 0.0f);
}

#ifdef MATH_SSE2

// Tests all of the axes, returns `false` if any of them separates the shapes.
template <bool withMargin, typename Separator>
static bool _test_convex_polygons_axes(Separator &r_separator, const Geometry3D::MeshData &p_mesh_A, const Transform3D &p_transform_a, const Geometry3D::MeshData &p_mesh_B, const Transform3D &p_transform_b) {
	const Geometry3D::MeshData::Face *faces_A = p_mesh_A.faces.ptr();
	const int face_count_A = p_mesh_A.faces.size();
	const Geometry3D::MeshData::Edge *edges_A = p_mesh_A.edges.ptr();
	const int edge_count_A = p_mesh_A.edges.size();
	const Vector3 *vertices_A = p_mesh_A.vertices.ptr();
	const int vertex_count_A = p_mesh_A.vertices.size();

	const Geometry3D::MeshData::Face *faces_B = p_mesh_B.faces.ptr();
	const int face_count_B = p_mesh_B.faces.size();
	const Geometry3D::MeshData::Edge *edges_B = p_mesh_B.edges.ptr();
	const int edge_count_B = p_mesh_B.edges.size();
	const Vector3 *vertices_B = p_mesh_B.vertices.ptr();
	const int vertex_count_B = p_mesh_B.vertices.size();

	typename Separator::TestedAxes tested;

	// faces of A
	const Basisx4 a_xform_normal(p_transform_a.basis.inverse().transposed());
	for (int i = 0; i < face_count_A; i += 4) {
		if (!r_separator.test_axes(a_xform_normal.xform(get_face_normals_x4(faces_A, face_count_A, i)).normalized(), tested)) {
			return false;
		}
		r_separator.add_tested_axes(&tested, 1);
	}

	// faces of B
	const Basisx4 b_xform_normal(p_transform_b.basis.inverse().transposed());
	for (int i = 0; i < face_count_B; i += 4) {
		if (!r_separator.test_axes(b_xform_normal.xform(get_face_normals_x4(faces_B, face_count_B, i)).normalized(), tested)) {
			return false;
		}
		r_separator.add_tested_axes(&tested, 1);
	}

	// A<->B edges

	const Basisx4 basis_b(p_transform_b.basis);
	const Vector3x4 origin_b(p_transform_b.origin);

	struct EdgesB {
		Vector3x4 directions;
		Vector3x4 normals_a;
		Vector3x4 normals_b;
	};
	thread_local LocalVector<EdgesB> transformed_edges_B; // Only to keep the memory.
	transformed_edges_B.resize_uninitialized((edge_count_B + 3) / 4);
	for (int i = 0; i < edge_count_B; i += 4) {
		Vector3 normals_a[4];
		Vector3 normals_b[4];
		for (int j = 0; j < 4; j++) {
			const Geometry3D::MeshData::Edge &edge = edges_B[MIN(i + j, edge_count_B - 1)];
			normals_a[j] = faces_B[edge.face_a].plane.normal;
			normals_b[j] = faces_B[edge.face_b].plane.normal;
		}
		Vector3x4 vertices_a, vertices_b;
		get_edge_vertices_x4(edges_B, edge_count_B, vertices_B, i, vertices_a, vertices_b);
		EdgesB &edges = transformed_edges_B[i / 4];
		edges.directions = (basis_b.xform(vertices_b) + origin_b) - (basis_b.xform(vertices_a) + origin_b);
		edges.normals_a = basis_b.xform(Vector3x4(normals_a[0], normals_a[1], normals_a[2], normals_a[3])).normalized();
		edges.normals_b = basis_b.xform(Vector3x4(normals_b[0], normals_b[1], normals_b[2], normals_b[3])).normalized();
	}

	// The axes that have to be tested, collected to test 4 of them at once.
	Vector3 edge_axes[4];
	int edge_axis_count = 0;

	const __m128 zero = _mm_setzero_ps();
	for (int i = 0; i < edge_count_A; i++) {
		const Vector3 e1 = p_transform_a.xform(vertices_A[edges_A[i].vertex_b]) - p_transform_a.xform(vertices_A[edges_A[i].vertex_a]);
		const Vector3x4 u1(p_transform_a.basis.xform(faces_A[edges_A[i].face_a].plane.normal).normalized());
		const Vector3x4 v1(p_transform_a.basis.xform(faces_A[edges_A[i].face_b].plane.normal).normalized());
		const Vector3x4 e1_x4(e1);

		for (const EdgesB &edges : transformed_edges_B) {
			// The same as `is_minkowski_face(u1, v1, -e1, -normal_a, -normal_b, -direction)`, without the signs that cancel out.
			const __m128 cba = edges.normals_a.dot(e1_x4);
			const __m128 dba = edges.normals_b.dot(e1_x4);
			const __m128 adc = u1.dot(edges.directions);
			const __m128 bdc = v1.dot(edges.directions);
			const __m128 is_face = _mm_and_ps(_mm_and_ps(_mm_cmplt_ps(_mm_mul_ps(cba, dba), zero), _mm_cmplt_ps(_mm_mul_ps(adc, bdc), zero)), _mm_cmplt_ps(_mm_mul_ps(cba, bdc), zero));
			const int face_mask = _mm_movemask_ps(is_face);
			if (face_mask == 0) {
				continue;
			}
			for (int j = 0; j < 4; j++) {
				if (face_mask & (1 << j)) {
					edge_axes[edge_axis_count++] = e1.cross(edges.directions.get(j));
					if (edge_axis_count == 4) {
						edge_axis_count = 0;
						if (!r_separator.test_axes(Vector3x4(edge_axes[0], edge_axes[1], edge_axes[2], edge_axes[3]).normalized(), tested)) {
							return false;
						}
						r_separator.add_tested_axes(&tested, 1);
					}
				}
			}
		}
	}
	for (int i = 0; i < edge_axis_count; i++) {
		if (!r_separator.test_axis(edge_axes[i].normalized())) {
			return false;
		}
	}

	if (withMargin) {
		const Basisx4 basis_a(p_transform_a.basis);
		const Vector3x4 origin_a(p_transform_a.origin);

		//vertex-vertex
		for (int i = 0; i < vertex_count_A; i++) {
			const Vector3x4 va(p_transform_a.xform(vertices_A[i]));

			for (int j = 0; j < vertex_count_B; j += 4) {
				if (!r_separator.test_axes((va - (basis_b.xform(get_vertices_x4(vertices_B, vertex_count_B, j)) + origin_b)).normalized(), tested)) {
					return false;
				}
				r_separator.add_tested_axes(&tested, 1);
			}
		}

		//edge-vertex (shell)
		for (int i = 0; i < edge_count_A; i++) {
			const Vector3x4 e1(p_transform_a.basis.xform(vertices_A[edges_A[i].vertex_a]));
			const Vector3x4 n = Vector3x4(p_transform_a.basis.xform(vertices_A[edges_A[i].vertex_b])) - e1;

			for (int j = 0; j < vertex_count_B; j += 4) {
				const Vector3x4 e3 = basis_b.xform(get_vertices_x4(vertices_B, vertex_count_B, j)) + origin_b;
				if (!r_separator.test_axes((e1 - e3).cross(n).cross(n).normalized(), tested)) {
					return false;
				}
				r_separator.add_tested_axes(&tested, 1);
			}
		}

		for (int i = 0; i < edge_count_B; i++) {
			const Vector3x4 e1(p_transform_b.basis.xform(vertices_B[edges_B[i].vertex_a]));
			const Vector3x4 n = Vector3x4(p_transform_b.basis.xform(vertices_B[edges_B[i].vertex_b])) - e1;

			for (int j = 0; j < vertex_count_A; j += 4) {
				const Vector3x4 e3 = basis_a.xform(get_vertices_x4(vertices_A, vertex_count_A, j)) + origin_a;
				if (!r_separator.test_axes((e1 - e3).cross(n).cross(n).normalized(), tested)) {
					return false;
				}
				r_separator.add_tested_axes(&tested, 1);
			}
		}
	}

	return true;
}

#endif // MATH_SSE2

template <bool withMargin>
static void _collision_convex_polygon_convex_polygon(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotConvexPolygonShape3D *convex_polygon_A = static_cast<const GodotConvexPolygonShape3D *>(p_a);
	const GodotConvexPolygonShape3D *convex_polygon_B = static_cast<const GodotConvexPolygonShape3D *>(p_b);

	SeparatorAxisTest<GodotConvexPolygonShape3D, GodotConvexPolygonShape3D, withMargin> separator(convex_polygon_A, p_transform_a, convex_polygon_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	if (!separator.test_previous_axis()) {
		return;
	}

	const Geometry3D::MeshData &mesh_A = convex_polygon_A->get_mesh();

	const Geometry3D::MeshData &mesh_B = convex_polygon_B->get_mesh();

#ifdef MATH_SSE2
	if (separator.can_test_axes()) {
		if (_test_convex_polygons_axes<withMargin>(separator, mesh_A, p_transform_a, mesh_B, p_transform_b)) {
			separator.generate_contacts();
		}
		return;
	}
#endif

	const Geometry3D::MeshData::Face *faces_A = mesh_A.faces.ptr();
	int face_count_A = mesh_A.faces.size();
	const Geometry3D::MeshData::Edge *edges_A = mesh_A.edges.ptr();
	int edge_count_A = mesh_A.edges.size();
	const Vector3 *vertices_A = mesh_A.vertices.ptr();
	int vertex_count_A = mesh_A.vertices.size();

	const Geometry3D::MeshData::Face *faces_B = mesh_B.faces.ptr();
	int face_count_B = mesh_B.faces.size();
	const Geometry3D::MeshData::Edge *edges_B = mesh_B.edges.ptr();
	int edge_count_B = mesh_B.edges.size();
	const Vector3 *vertices_B = mesh_B.vertices.ptr();
	int vertex_count_B = mesh_B.vertices.size();

	// Precalculating this makes the transforms faster.
	Basis a_xform_normal = p_transform_a.basis.inverse().transposed();

	// faces of A
	for (int i = 0; i < face_count_A; i++) {
		Vector3 axis = a_xform_normal.xform(faces_A[i].plane.normal).normalized();

		if (!separator.test_axis(axis)) {
			return;
		}
	}

	// Precalculating this makes the transforms faster.
	Basis b_xform_normal = p_transform_b.basis.inverse().transposed();

	// faces of B
	for (int i = 0; i < face_count_B; i++) {
		Vector3 axis = b_xform_normal.xform(faces_B[i].plane.normal).normalized();

		if (!separator.test_axis(axis)) {
			return;
		}
	}

	// A<->B edges

	struct EdgeB {
		Vector3 direction;
		Vector3 normal_a;
		Vector3 normal_b;
	};
	thread_local LocalVector<EdgeB> transformed_edges_B; // Only to keep the memory.
	transformed_edges_B.resize_uninitialized(edge_count_B);
	for (int i = 0; i < edge_count_B; i++) {
		Vector3 p2 = p_transform_b.xform(vertices_B[edges_B[i].vertex_a]);
		Vector3 q2 = p_transform_b.xform(vertices_B[edges_B[i].vertex_b]);
		EdgeB &edge = transformed_edges_B[i];
		edge.direction = q2 - p2;
		edge.normal_a = p_transform_b.basis.xform(faces_B[edges_B[i].face_a].plane.normal).normalized();
		edge.normal_b = p_transform_b.basis.xform(faces_B[edges_B[i].face_b].plane.normal).normalized();
	}

	for (int i = 0; i < edge_count_A; i++) {
		Vector3 p1 = p_transform_a.xform(vertices_A[edges_A[i].vertex_a]);
		Vector3 q1 = p_transform_a.xform(vertices_A[edges_A[i].vertex_b]);
		Vector3 e1 = q1 - p1;
		Vector3 u1 = p_transform_a.basis.xform(faces_A[edges_A[i].face_a].plane.normal).normalized();
		Vector3 v1 = p_transform_a.basis.xform(faces_A[edges_A[i].face_b].plane.normal).normalized();

		for (const EdgeB &edge : transformed_edges_B) {
			if (is_minkowski_face(u1, v1, -e1, -edge.normal_a, -edge.normal_b, -edge.direction)) {
				Vector3 axis = e1.cross(edge.direction).normalized();

				if (!separator.test_axis(axis)) {
					return;
				}
			}
		}
	}

	if (withMargin) {
		//vertex-vertex
		for (int i = 0; i < vertex_count_A; i++) {
			Vector3 va = p_transform_a.xform(vertices_A[i]);

			for (int j = 0; j < vertex_count_B; j++) {
				if (!separator.test_axis((va - p_transform_b.xform(vertices_B[j])).normalized())) {
					return;
				}
			}
		}
		//edge-vertex (shell)

		for (int i = 0; i < edge_count_A; i++) {
			Vector3 e1 = p_transform_a.basis.xform(vertices_A[edges_A[i].vertex_a]);
			Vector3 e2 = p_transform_a.basis.xform(vertices_A[edges_A[i].vertex_b]);
			Vector3 n = (e2 - e1);

			for (int j = 0; j < vertex_count_B; j++) {
				Vector3 e3 = p_transform_b.xform(vertices_B[j]);

				if (!separator.test_axis((e1 - e3).cross(n).cross(n).normalized())) {
					return;
				}
			}
		}

		for (int i = 0; i < edge_count_B; i++) {
			Vector3 e1 = p_transform_b.basis.xform(vertices_B[edges_B[i].vertex_a]);
			Vector3 e2 = p_transform_b.basis.xform(vertices_B[edges_B[i].vertex_b]);
			Vector3 n = (e2 - e1);

			for (int j = 0; j < vertex_count_A; j++) {
				Vector3 e3 = p_transform_a.xform(vertices_A[j]);

				if (!separator.test_axis((e1 - e3).cross(n).cross(n).normalized())) {
					return;
				}
			}
		}
	}

	separator.generate_contacts();
}

#ifdef MATH_SSE2

// Tests all of the axes except for the normal of the face, returns `false` if any of them separates the shapes.
template <bool withMargin, typename Separator>
static bool _test_convex_polygon_face_axes(Separator &r_separator, const Geometry3D::MeshData &p_mesh, const Transform3D &p_transform_a, const Vector3 *p_face_vertices, const Vector3 &p_face_normal) {
	const Geometry3D::MeshData::Face *faces = p_mesh.faces.ptr();
	const int face_count = p_mesh.faces.size();
	const Geometry3D::MeshData::Edge *edges = p_mesh.edges.ptr();
	const int edge_count = p_mesh.edges.size();
	const Vector3 *vertices = p_mesh.vertices.ptr();
	const int vertex_count = p_mesh.vertices.size();

	const Basisx4 basis_a(p_transform_a.basis);
	const Vector3x4 origin_a(p_transform_a.origin);
	const Vector3x4 normal(p_face_normal);
	const Vector3x4 face_vertices[3] = { Vector3x4(p_face_vertices[0]), Vector3x4(p_face_vertices[1]), Vector3x4(p_face_vertices[2]) };

	typename Separator::TestedAxes tested[3];

	// faces of A
	for (int i = 0; i < face_count; i += 4) {
		if (!r_separator.test_axes(basis_a.xform(get_face_normals_x4(faces, face_count, i)).normalized().facing(normal), tested[0])) {
			return false;
		}
		r_separator.add_tested_axes(tested, 1);
	}

	// A<->B edges
	for (int i = 0; i < edge_count; i += 4) {
		Vector3x4 vertices_a, vertices_b;
		get_edge_vertices_x4(edges, edge_count, vertices, i, vertices_a, vertices_b);
		const Vector3x4 e1 = (basis_a.xform(vertices_a) + origin_a) - (basis_a.xform(vertices_b) + origin_a);

		for (int j = 0; j < 3; j++) {
			const Vector3x4 e2 = face_vertices[j] - face_vertices[(j + 1) % 3];
			if (!r_separator.test_axes(e1.cross(e2).normalized().facing(normal), tested[j])) {
				return false;
			}
		}
		r_separator.add_tested_axes(tested, 3);
	}

	if (withMargin) {
		//vertex-vertex
		for (int i = 0; i < vertex_count; i += 4) {
			const Vector3x4 va = basis_a.xform(get_vertices_x4(vertices, vertex_count, i)) + origin_a;

			for (int j = 0; j < 3; j++) {
				if (!r_separator.test_axes((va - face_vertices[j]).normalized().facing(normal), tested[j])) {
					return false;
				}
			}
			r_separator.add_tested_axes(tested, 3);
		}

		//edge-vertex (shell)
		for (int i = 0; i < edge_count; i += 4) {
			Vector3x4 vertices_a, vertices_b;
			get_edge_vertices_x4(edges, edge_count, vertices, i, vertices_a, vertices_b);
			const Vector3x4 e1 = basis_a.xform(vertices_a);
			const Vector3x4 n = basis_a.xform(vertices_b) - e1;

			for (int j = 0; j < 3; j++) {
				if (!r_separator.test_axes((e1 - face_vertices[j]).cross(n).cross(n).normalized().facing(normal), tested[j])) {
					return false;
				}
			}
			r_separator.add_tested_axes(tested, 3);
		}

		for (int i = 0; i < 3; i++) {
			const Vector3x4 &e1 = face_vertices[i];
			const Vector3x4 n = face_vertices[(i + 1) % 3] - e1;

			for (int j = 0; j < vertex_count; j += 4) {
				const Vector3x4 e3 = basis_a.xform(get_vertices_x4(vertices, vertex_count, j)) + origin_a;
				if (!r_separator.test_axes((e1 - e3).cross(n).cross(n).normalized().facing(normal), tested[0])) {
					return false;
				}
				r_separator.add_tested_axes(tested, 1);
			}
		}
	}

	return true;
}

#endif // MATH_SSE2

template <bool withMargin>
static void _collision_convex_polygon_face(const GodotShape3D *p_a, const Transform3D &p_transform_a, const GodotShape3D *p_b, const Transform3D &p_transform_b, _CollectorCallback *p_collector, real_t p_margin_a, real_t p_margin_b) {
	const GodotConvexPolygonShape3D *convex_polygon_A = static_cast<const GodotConvexPolygonShape3D *>(p_a);
	const GodotFaceShape3D *face_B = static_cast<const GodotFaceShape3D *>(p_b);

	SeparatorAxisTest<GodotConvexPolygonShape3D, GodotFaceShape3D, withMargin> separator(convex_polygon_A, p_transform_a, face_B, p_transform_b, p_collector, p_margin_a, p_margin_b);

	const Geometry3D::MeshData &mesh = convex_polygon_A->get_mesh();

	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int face_count = mesh.faces.size();
	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int edge_count = mesh.edges.size();
	const Vector3 *vertices = mesh.vertices.ptr();
	int vertex_count = mesh.vertices.size();

	Vector3 vertex[3] = {
		p_transform_b.xform(face_B->vertex[0]),
		p_transform_b.xform(face_B->vertex[1]),
		p_transform_b.xform(face_B->vertex[2]),
	};

	Vector3 normal = (vertex[0] - vertex[2]).cross(vertex[0] - vertex[1]).normalized();

	if (!separator.test_axis(normal)) {
		return;
	}

	bool axes_tested = false;

#ifdef MATH_SSE2
	if (separator.can_test_axes()) {
		if (!_test_convex_polygon_face_axes<withMargin>(separator, mesh, p_transform_a, vertex, normal)) {
			return;
		}
		axes_tested = true;
	}
#endif

	if (!axes_tested) {
		// faces of A
		for (int i = 0; i < face_count; i++) {
			//Vector3 axis = p_transform_a.xform( faces[i].plane ).normal;
			Vector3 axis = p_transform_a.basis.xform(faces[i].plane.normal).normalized();
			if (axis.dot(normal) < 0.0) {
				axis *= -1.0;
			}

			if (!separator.test_axis(axis)) {
				return;
			}
		}

		// A<->B edges
		for (int i = 0; i < edge_count; i++) {
			Vector3 e1 = p_transform_a.xform(vertices[edges[i].vertex_a]) - p_transform_a.xform(vertices[edges[i].vertex_b]);

			for (int j = 0; j < 3; j++) {
				Vector3 e2 = vertex[j] - vertex[(j + 1) % 3];

				Vector3 axis = e1.cross(e2).normalized();
				if (axis.dot(normal) < 0.0) {
					axis *= -1.0;
				}

				if (!separator.test_axis(axis)) {
					return;
				}
			}
		}

		if (withMargin) {
			//vertex-vertex
			for (int i = 0; i < vertex_count; i++) {
				Vector3 va = p_transform_a.xform(vertices[i]);

				for (int j = 0; j < 3; j++) {
					Vector3 axis = (va - vertex[j]).normalized();
					if (axis.dot(normal) < 0.0) {
						axis *= -1.0;
					}

					if (!separator.test_axis(axis)) {
						return;
					}
				}
			}
			//edge-vertex (shell)

			for (int i = 0; i < edge_count; i++) {
				Vector3 e1 = p_transform_a.basis.xform(vertices[edges[i].vertex_a]);
				Vector3 e2 = p_transform_a.basis.xform(vertices[edges[i].vertex_b]);
				Vector3 n = (e2 - e1);

				for (int j = 0; j < 3; j++) {
					Vector3 e3 = vertex[j];

					Vector3 axis = (e1 - e3).cross(n).cross(n).normalized();
					if (axis.dot(normal) < 0.0) {
						axis *= -1.0;
					}

					if (!separator.test_axis(axis)) {
						return;
					}
				}
			}

			for (int i = 0; i < 3; i++) {
				Vector3 e1 = vertex[i];
				Vector3 e2 = vertex[(i + 1) % 3];
				Vector3 n = (e2 - e1);

				for (int j = 0; j < vertex_count; j++) {
					Vector3 e3 = p_transform_a.xform(vertices[j]);

					Vector3 axis = (e1 - e3).cross(n).cross(n).normalized();
					if (axis.dot(normal) < 0.0) {
						axis *= -1.0;
					}

					if (!separator.test_axis(axis)) {
						return;
					}
				}
			}
		}
	}

	if (!face_B->backface_collision) {
		if (separator.best_axis.dot(normal) < _BACKFACE_NORMAL_THRESHOLD) {
			if (face_B->invert_backface_collision) {
				separator.best_axis = separator.best_axis.bounce(normal);
			} else {
				// Just ignore backface collision.
				return;
			}
		}
	}

	separator.generate_contacts();
}

bool sat_calculate_penetration(const GodotShape3D *p_shape_A, const Transform3D &p_transform_A, const GodotShape3D *p_shape_B, const Transform3D &p_transform_B, GodotCollisionSolver3D::CallbackResult p_result_callback, void *p_userdata, bool p_swap, Vector3 *r_prev_axis, real_t p_margin_a, real_t p_margin_b) {
	PhysicsServer3D::ShapeType type_A = p_shape_A->get_type();

	ERR_FAIL_COND_V(type_A == PhysicsServer3D::SHAPE_WORLD_BOUNDARY, false);
	ERR_FAIL_COND_V(type_A == PhysicsServer3D::SHAPE_SEPARATION_RAY, false);
	ERR_FAIL_COND_V(p_shape_A->is_concave(), false);

	PhysicsServer3D::ShapeType type_B = p_shape_B->get_type();

	ERR_FAIL_COND_V(type_B == PhysicsServer3D::SHAPE_WORLD_BOUNDARY, false);
	ERR_FAIL_COND_V(type_B == PhysicsServer3D::SHAPE_SEPARATION_RAY, false);
	ERR_FAIL_COND_V(p_shape_B->is_concave(), false);

	static const CollisionFunc collision_table[6][6] = {
		{ _collision_sphere_sphere<false>,
				_collision_sphere_box<false>,
				_collision_sphere_capsule<false>,
				_collision_sphere_cylinder<false>,
				_collision_sphere_convex_polygon<false>,
				_collision_sphere_face<false> },
		{ nullptr,
				_collision_box_box<false>,
				_collision_box_capsule<false>,
				_collision_box_cylinder<false>,
				_collision_box_convex_polygon<false>,
				_collision_box_face<false> },
		{ nullptr,
				nullptr,
				_collision_capsule_capsule<false>,
				_collision_capsule_cylinder<false>,
				_collision_capsule_convex_polygon<false>,
				_collision_capsule_face<false> },
		{ nullptr,
				nullptr,
				nullptr,
				_collision_cylinder_cylinder<false>,
				_collision_cylinder_convex_polygon<false>,
				_collision_cylinder_face<false> },
		{ nullptr,
				nullptr,
				nullptr,
				nullptr,
				_collision_convex_polygon_convex_polygon<false>,
				_collision_convex_polygon_face<false> },
		{ nullptr,
				nullptr,
				nullptr,
				nullptr,
				nullptr,
				nullptr },
	};

	static const CollisionFunc collision_table_margin[6][6] = {
		{ _collision_sphere_sphere<true>,
				_collision_sphere_box<true>,
				_collision_sphere_capsule<true>,
				_collision_sphere_cylinder<true>,
				_collision_sphere_convex_polygon<true>,
				_collision_sphere_face<true> },
		{ nullptr,
				_collision_box_box<true>,
				_collision_box_capsule<true>,
				_collision_box_cylinder<true>,
				_collision_box_convex_polygon<true>,
				_collision_box_face<true> },
		{ nullptr,
				nullptr,
				_collision_capsule_capsule<true>,
				_collision_capsule_cylinder<true>,
				_collision_capsule_convex_polygon<true>,
				_collision_capsule_face<true> },
		{ nullptr,
				nullptr,
				nullptr,
				_collision_cylinder_cylinder<true>,
				_collision_cylinder_convex_polygon<true>,
				_collision_cylinder_face<true> },
		{ nullptr,
				nullptr,
				nullptr,
				nullptr,
				_collision_convex_polygon_convex_polygon<true>,
				_collision_convex_polygon_face<true> },
		{ nullptr,
				nullptr,
				nullptr,
				nullptr,
				nullptr,
				nullptr },
	};

	_CollectorCallback callback;
	callback.callback = p_result_callback;
	callback.swap = p_swap;
	callback.userdata = p_userdata;
	callback.collided = false;
	callback.prev_axis = r_prev_axis;

	const GodotShape3D *A = p_shape_A;
	const GodotShape3D *B = p_shape_B;
	const Transform3D *transform_A = &p_transform_A;
	const Transform3D *transform_B = &p_transform_B;
	real_t margin_A = p_margin_a;
	real_t margin_B = p_margin_b;

	if (type_A > type_B) {
		SWAP(A, B);
		SWAP(transform_A, transform_B);
		SWAP(type_A, type_B);
		SWAP(margin_A, margin_B);
		callback.swap = !callback.swap;
	}

	CollisionFunc collision_func;
	if (margin_A != 0.0 || margin_B != 0.0) {
		collision_func = collision_table_margin[type_A - 2][type_B - 2];

	} else {
		collision_func = collision_table[type_A - 2][type_B - 2];
	}
	ERR_FAIL_NULL_V(collision_func, false);

	collision_func(A, *transform_A, B, *transform_B, &callback, margin_A, margin_B);

	return callback.collided;
}
