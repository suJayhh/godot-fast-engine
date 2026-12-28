/**************************************************************************/
/*  godot_shape_3d.cpp                                                    */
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

#include "godot_shape_3d.h"

#include "core/io/image.h"
#include "core/math/convex_hull.h"
#include "core/math/geometry_3d.h"
#include "core/math/simd_config.h"
#include "core/object/worker_thread_pool.h"
#include "core/os/condition_variable.h"
#include "core/templates/list.h"
#include "core/templates/local_vector.h"
#include "core/templates/sort_array.h"

#include <atomic>

// GodotHeightMapShape3D is based on Bullet btHeightfieldTerrainShape.

/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2009 Erwin Coumans  http://bulletphysics.org

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

const double edge_support_threshold = 0.99999998;
const double edge_support_threshold_lower = Math::sqrt(1.0 - edge_support_threshold * edge_support_threshold);
// For a unit normal vector n, the horizontality condition
//     sqrt(n.x * n.x + n.z * n.z) > edge_support_threshold
// is equivalent to the condition
//     abs(n.y) < edge_support_threshold_lower,
// which is cheaper to test.
const double face_support_threshold = 0.9998;

const double cylinder_edge_support_threshold = 0.999998;
const double cylinder_edge_support_threshold_lower = Math::sqrt(1.0 - cylinder_edge_support_threshold * cylinder_edge_support_threshold);
const double cylinder_face_support_threshold = 0.999;

void GodotShape3D::configure(const AABB &p_aabb) {
	aabb = p_aabb;
	configured = true;
	for (const KeyValue<GodotShapeOwner3D *, int> &E : owners) {
		GodotShapeOwner3D *co = E.key;
		co->_shape_changed();
	}
}

Vector3 GodotShape3D::get_support(const Vector3 &p_normal) const {
	Vector3 res;
	int amnt;
	FeatureType type;
	get_supports(p_normal, 1, &res, amnt, type);
	return res;
}

void GodotShape3D::add_owner(GodotShapeOwner3D *p_owner) {
	HashMap<GodotShapeOwner3D *, int>::Iterator E = owners.find(p_owner);
	if (E) {
		E->value++;
	} else {
		owners[p_owner] = 1;
	}
}

void GodotShape3D::remove_owner(GodotShapeOwner3D *p_owner) {
	HashMap<GodotShapeOwner3D *, int>::Iterator E = owners.find(p_owner);
	ERR_FAIL_COND(!E);
	E->value--;
	if (E->value == 0) {
		owners.remove(E);
	}
}

bool GodotShape3D::is_owner(GodotShapeOwner3D *p_owner) const {
	return owners.has(p_owner);
}

const HashMap<GodotShapeOwner3D *, int> &GodotShape3D::get_owners() const {
	return owners;
}

GodotShape3D::~GodotShape3D() {
	ERR_FAIL_COND(owners.size());
}

Plane GodotWorldBoundaryShape3D::get_plane() const {
	return plane;
}

void GodotWorldBoundaryShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	// gibberish, a plane is infinity
	r_min = -1e7;
	r_max = 1e7;
}

Vector3 GodotWorldBoundaryShape3D::get_support(const Vector3 &p_normal) const {
	return p_normal * 1e15;
}

bool GodotWorldBoundaryShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	bool inters = plane.intersects_segment(p_begin, p_end, &r_result);
	if (inters) {
		r_normal = plane.normal;
	}
	return inters;
}

bool GodotWorldBoundaryShape3D::intersect_point(const Vector3 &p_point) const {
	return plane.distance_to(p_point) < 0;
}

Vector3 GodotWorldBoundaryShape3D::get_closest_point_to(const Vector3 &p_point) const {
	if (plane.is_point_over(p_point)) {
		return plane.project(p_point);
	} else {
		return p_point;
	}
}

Vector3 GodotWorldBoundaryShape3D::get_moment_of_inertia(real_t p_mass) const {
	return Vector3(); // not applicable.
}

void GodotWorldBoundaryShape3D::_setup(const Plane &p_plane) {
	plane = p_plane;
	configure(AABB(Vector3(-1e15, -1e15, -1e15), Vector3(1e15 * 2, 1e15 * 2, 1e15 * 2)));
}

void GodotWorldBoundaryShape3D::set_data(const Variant &p_data) {
	_setup(p_data);
}

Variant GodotWorldBoundaryShape3D::get_data() const {
	return plane;
}

GodotWorldBoundaryShape3D::GodotWorldBoundaryShape3D() {
}

//

real_t GodotSeparationRayShape3D::get_length() const {
	return length;
}

bool GodotSeparationRayShape3D::get_slide_on_slope() const {
	return slide_on_slope;
}

void GodotSeparationRayShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	// don't think this will be even used
	r_min = 0;
	r_max = 1;
}

Vector3 GodotSeparationRayShape3D::get_support(const Vector3 &p_normal) const {
	if (p_normal.z > 0) {
		return Vector3(0, 0, length);
	} else {
		return Vector3(0, 0, 0);
	}
}

void GodotSeparationRayShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	if (Math::abs(p_normal.z) < edge_support_threshold_lower) {
		r_amount = 2;
		r_type = FEATURE_EDGE;
		r_supports[0] = Vector3(0, 0, 0);
		r_supports[1] = Vector3(0, 0, length);
	} else if (p_normal.z > 0) {
		r_amount = 1;
		r_type = FEATURE_POINT;
		*r_supports = Vector3(0, 0, length);
	} else {
		r_amount = 1;
		r_type = FEATURE_POINT;
		*r_supports = Vector3(0, 0, 0);
	}
}

bool GodotSeparationRayShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	return false; //simply not possible
}

bool GodotSeparationRayShape3D::intersect_point(const Vector3 &p_point) const {
	return false; //simply not possible
}

Vector3 GodotSeparationRayShape3D::get_closest_point_to(const Vector3 &p_point) const {
	return Geometry3D::get_closest_point_to_segment(p_point, Vector3(0, 0, 0), Vector3(0, 0, length));
}

Vector3 GodotSeparationRayShape3D::get_moment_of_inertia(real_t p_mass) const {
	return Vector3();
}

void GodotSeparationRayShape3D::_setup(real_t p_length, bool p_slide_on_slope) {
	length = p_length;
	slide_on_slope = p_slide_on_slope;
	configure(AABB(Vector3(0, 0, 0), Vector3(0.1, 0.1, length)));
}

void GodotSeparationRayShape3D::set_data(const Variant &p_data) {
	Dictionary d = p_data;
	_setup(d["length"], d["slide_on_slope"]);
}

Variant GodotSeparationRayShape3D::get_data() const {
	Dictionary d;
	d["length"] = length;
	d["slide_on_slope"] = slide_on_slope;
	return d;
}

GodotSeparationRayShape3D::GodotSeparationRayShape3D() {}

/********** SPHERE *************/

real_t GodotSphereShape3D::get_radius() const {
	return radius;
}

void GodotSphereShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	real_t d = p_normal.dot(p_transform.origin);

	// figure out scale at point
	Vector3 local_normal = p_transform.basis.xform_inv(p_normal);
	real_t scale = local_normal.length();

	r_min = d - (radius)*scale;
	r_max = d + (radius)*scale;
}

Vector3 GodotSphereShape3D::get_support(const Vector3 &p_normal) const {
	return p_normal * radius;
}

void GodotSphereShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	*r_supports = p_normal * radius;
	r_amount = 1;
	r_type = FEATURE_POINT;
}

bool GodotSphereShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	return Geometry3D::segment_intersects_sphere(p_begin, p_end, Vector3(), radius, &r_result, &r_normal);
}

bool GodotSphereShape3D::intersect_point(const Vector3 &p_point) const {
	return p_point.length() < radius;
}

Vector3 GodotSphereShape3D::get_closest_point_to(const Vector3 &p_point) const {
	Vector3 p = p_point;
	real_t l = p.length();
	if (l < radius) {
		return p_point;
	}
	return (p / l) * radius;
}

Vector3 GodotSphereShape3D::get_moment_of_inertia(real_t p_mass) const {
	real_t s = 0.4 * p_mass * radius * radius;
	return Vector3(s, s, s);
}

void GodotSphereShape3D::_setup(real_t p_radius) {
	radius = p_radius;
	configure(AABB(Vector3(-radius, -radius, -radius), Vector3(radius * 2.0, radius * 2.0, radius * 2.0)));
}

void GodotSphereShape3D::set_data(const Variant &p_data) {
	_setup(p_data);
}

Variant GodotSphereShape3D::get_data() const {
	return radius;
}

GodotSphereShape3D::GodotSphereShape3D() {}

/********** BOX *************/

void GodotBoxShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	// no matter the angle, the box is mirrored anyway
	Vector3 local_normal = p_transform.basis.xform_inv(p_normal);

	real_t length = local_normal.abs().dot(half_extents);
	real_t distance = p_normal.dot(p_transform.origin);

	r_min = distance - length;
	r_max = distance + length;
}

Vector3 GodotBoxShape3D::get_support(const Vector3 &p_normal) const {
	Vector3 point(
			(p_normal.x < 0) ? -half_extents.x : half_extents.x,
			(p_normal.y < 0) ? -half_extents.y : half_extents.y,
			(p_normal.z < 0) ? -half_extents.z : half_extents.z);

	return point;
}

void GodotBoxShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	static const int next[3] = { 1, 2, 0 };
	static const int next2[3] = { 2, 0, 1 };

	for (int i = 0; i < 3; i++) {
		Vector3 axis;
		axis[i] = 1.0;
		real_t dot = p_normal.dot(axis);
		if (Math::abs(dot) > face_support_threshold) {
			//Vector3 axis_b;

			bool neg = dot < 0;
			r_amount = 4;
			r_type = FEATURE_FACE;

			Vector3 point;
			point[i] = half_extents[i];

			int i_n = next[i];
			int i_n2 = next2[i];

			static const real_t sign[4][2] = {
				{ -1.0, 1.0 },
				{ 1.0, 1.0 },
				{ 1.0, -1.0 },
				{ -1.0, -1.0 },
			};

			for (int j = 0; j < 4; j++) {
				point[i_n] = sign[j][0] * half_extents[i_n];
				point[i_n2] = sign[j][1] * half_extents[i_n2];
				r_supports[j] = neg ? -point : point;
			}

			if (neg) {
				SWAP(r_supports[1], r_supports[2]);
				SWAP(r_supports[0], r_supports[3]);
			}

			return;
		}

		r_amount = 0;
	}

	for (int i = 0; i < 3; i++) {
		Vector3 axis;
		axis[i] = 1.0;

		if (Math::abs(p_normal.dot(axis)) < edge_support_threshold_lower) {
			r_amount = 2;
			r_type = FEATURE_EDGE;

			int i_n = next[i];
			int i_n2 = next2[i];

			Vector3 point = half_extents;

			if (p_normal[i_n] < 0) {
				point[i_n] = -point[i_n];
			}
			if (p_normal[i_n2] < 0) {
				point[i_n2] = -point[i_n2];
			}

			r_supports[0] = point;
			point[i] = -point[i];
			r_supports[1] = point;
			return;
		}
	}
	/* USE POINT */

	Vector3 point(
			(p_normal.x < 0) ? -half_extents.x : half_extents.x,
			(p_normal.y < 0) ? -half_extents.y : half_extents.y,
			(p_normal.z < 0) ? -half_extents.z : half_extents.z);

	r_amount = 1;
	r_type = FEATURE_POINT;
	r_supports[0] = point;
}

bool GodotBoxShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	AABB aabb_ext(-half_extents, half_extents * 2.0);

	return aabb_ext.intersects_segment(p_begin, p_end, &r_result, &r_normal);
}

bool GodotBoxShape3D::intersect_point(const Vector3 &p_point) const {
	return (Math::abs(p_point.x) < half_extents.x && Math::abs(p_point.y) < half_extents.y && Math::abs(p_point.z) < half_extents.z);
}

Vector3 GodotBoxShape3D::get_closest_point_to(const Vector3 &p_point) const {
	int outside = 0;
	Vector3 min_point;

	for (int i = 0; i < 3; i++) {
		if (Math::abs(p_point[i]) > half_extents[i]) {
			outside++;
			if (outside == 1) {
				//use plane if only one side matches
				Vector3 n;
				n[i] = SIGN(p_point[i]);

				Plane p(n, half_extents[i]);
				min_point = p.project(p_point);
			}
		}
	}

	if (!outside) {
		return p_point; //it's inside, don't do anything else
	}

	if (outside == 1) { //if only above one plane, this plane clearly wins
		return min_point;
	}

	//check segments
	real_t min_distance = 1e20;
	const Vector3 closest_vertex = half_extents * p_point.sign();
	for (int i = 0; i < 3; i++) {
		Vector3 segment_b = closest_vertex;
		segment_b[i] = -segment_b[i]; //edge

		const Vector3 closest_edge = Geometry3D::get_closest_point_to_segment(p_point, closest_vertex, segment_b);

		const real_t d = p_point.distance_to(closest_edge);
		if (d < min_distance) {
			min_point = closest_edge;
			min_distance = d;
		}
	}

	return min_point;
}

Vector3 GodotBoxShape3D::get_moment_of_inertia(real_t p_mass) const {
	real_t lx = half_extents.x;
	real_t ly = half_extents.y;
	real_t lz = half_extents.z;

	return Vector3((p_mass / 3.0) * (ly * ly + lz * lz), (p_mass / 3.0) * (lx * lx + lz * lz), (p_mass / 3.0) * (lx * lx + ly * ly));
}

void GodotBoxShape3D::_setup(const Vector3 &p_half_extents) {
	half_extents = p_half_extents.abs();

	configure(AABB(-half_extents, half_extents * 2));
}

void GodotBoxShape3D::set_data(const Variant &p_data) {
	_setup(p_data);
}

Variant GodotBoxShape3D::get_data() const {
	return half_extents;
}

GodotBoxShape3D::GodotBoxShape3D() {}

/********** CAPSULE *************/

void GodotCapsuleShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	Vector3 n = p_transform.basis.xform_inv(p_normal).normalized();
	real_t h = height * 0.5 - radius;

	n *= radius;
	n.y += (n.y > 0) ? h : -h;

	r_max = p_normal.dot(p_transform.xform(n));
	r_min = p_normal.dot(p_transform.xform(-n));
}

Vector3 GodotCapsuleShape3D::get_support(const Vector3 &p_normal) const {
	Vector3 n = p_normal;

	real_t h = height * 0.5 - radius;

	n *= radius;
	n.y += (n.y > 0) ? h : -h;
	return n;
}

void GodotCapsuleShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	Vector3 n = p_normal;

	real_t d = n.y;
	real_t h = height * 0.5 - radius; // half-height of the cylinder part

	if (h > 0 && Math::abs(d) < edge_support_threshold_lower) {
		// make it flat
		n.y = 0.0;
		n.normalize();
		n *= radius;

		r_amount = 2;
		r_type = FEATURE_EDGE;
		r_supports[0] = n;
		r_supports[0].y += h;
		r_supports[1] = n;
		r_supports[1].y -= h;
	} else {
		n *= radius;
		n.y += (d > 0) ? h : -h;
		r_amount = 1;
		r_type = FEATURE_POINT;
		*r_supports = n;
	}
}

bool GodotCapsuleShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	Vector3 norm = (p_end - p_begin).normalized();
	real_t min_d = 1e20;

	Vector3 res, n;
	bool collision = false;

	Vector3 auxres, auxn;
	bool collided;

	// test against cylinder and spheres :-|

	collided = Geometry3D::segment_intersects_cylinder(p_begin, p_end, height - radius * 2.0, radius, &auxres, &auxn, 1);

	if (collided) {
		real_t d = norm.dot(auxres);
		if (d < min_d) {
			min_d = d;
			res = auxres;
			n = auxn;
			collision = true;
		}
	}

	collided = Geometry3D::segment_intersects_sphere(p_begin, p_end, Vector3(0, height * 0.5 - radius, 0), radius, &auxres, &auxn);

	if (collided) {
		real_t d = norm.dot(auxres);
		if (d < min_d) {
			min_d = d;
			res = auxres;
			n = auxn;
			collision = true;
		}
	}

	collided = Geometry3D::segment_intersects_sphere(p_begin, p_end, Vector3(0, height * -0.5 + radius, 0), radius, &auxres, &auxn);

	if (collided) {
		real_t d = norm.dot(auxres);

		if (d < min_d) {
			min_d = d;
			res = auxres;
			n = auxn;
			collision = true;
		}
	}

	if (collision) {
		r_result = res;
		r_normal = n;
	}
	return collision;
}

bool GodotCapsuleShape3D::intersect_point(const Vector3 &p_point) const {
	if (Math::abs(p_point.y) < height * 0.5 - radius) {
		return Vector3(p_point.x, 0, p_point.z).length() < radius;
	} else {
		Vector3 p = p_point;
		p.y = Math::abs(p.y) - height * 0.5 + radius;
		return p.length() < radius;
	}
}

Vector3 GodotCapsuleShape3D::get_closest_point_to(const Vector3 &p_point) const {
	const Vector3 segment_a = Vector3(0, -height * 0.5 + radius, 0);
	const Vector3 segment_b = Vector3(0, height * 0.5 - radius, 0);

	const Vector3 p = Geometry3D::get_closest_point_to_segment(p_point, segment_a, segment_b);

	if (p.distance_to(p_point) < radius) {
		return p_point;
	}

	return p + (p_point - p).normalized() * radius;
}

Vector3 GodotCapsuleShape3D::get_moment_of_inertia(real_t p_mass) const {
	// use bad AABB approximation
	Vector3 extents = get_aabb().size * 0.5;

	return Vector3(
			(p_mass / 3.0) * (extents.y * extents.y + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.y * extents.y));
}

void GodotCapsuleShape3D::_setup(real_t p_height, real_t p_radius) {
	height = p_height;
	radius = p_radius;
	configure(AABB(Vector3(-radius, -height * 0.5, -radius), Vector3(radius * 2, height, radius * 2)));
}

void GodotCapsuleShape3D::set_data(const Variant &p_data) {
	Dictionary d = p_data;
	ERR_FAIL_COND(!d.has("radius"));
	ERR_FAIL_COND(!d.has("height"));
	_setup(d["height"], d["radius"]);
}

Variant GodotCapsuleShape3D::get_data() const {
	Dictionary d;
	d["radius"] = radius;
	d["height"] = height;
	return d;
}

GodotCapsuleShape3D::GodotCapsuleShape3D() {}

/********** CYLINDER *************/

void GodotCylinderShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	Vector3 cylinder_axis = p_transform.basis.get_column(1).normalized();
	real_t axis_dot = cylinder_axis.dot(p_normal);

	Vector3 local_normal = p_transform.basis.xform_inv(p_normal);
	real_t scale = local_normal.length();
	real_t scaled_radius = radius * scale;
	real_t scaled_height = height * scale;

	real_t length;
	if (Math::abs(axis_dot) > 1.0) {
		length = scaled_height * 0.5;
	} else {
		length = Math::abs(axis_dot * scaled_height * 0.5) + scaled_radius * Math::sqrt(1.0 - axis_dot * axis_dot);
	}

	real_t distance = p_normal.dot(p_transform.origin);

	r_min = distance - length;
	r_max = distance + length;
}

Vector3 GodotCylinderShape3D::get_support(const Vector3 &p_normal) const {
	Vector3 n = p_normal;
	real_t h = (n.y > 0) ? height : -height;
	real_t s = Math::sqrt(n.x * n.x + n.z * n.z);
	if (Math::is_zero_approx(s)) {
		n.x = radius;
		n.y = h * 0.5;
		n.z = 0.0;
	} else {
		real_t d = radius / s;
		n.x = n.x * d;
		n.y = h * 0.5;
		n.z = n.z * d;
	}

	return n;
}

void GodotCylinderShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	real_t d = p_normal.y;
	if (Math::abs(d) > cylinder_face_support_threshold) {
		real_t h = (d > 0) ? height : -height;

		Vector3 n = p_normal;
		n.x = 0.0;
		n.z = 0.0;
		n.y = h * 0.5;

		r_amount = 3;
		r_type = FEATURE_CIRCLE;
		r_supports[0] = n;
		r_supports[1] = n;
		r_supports[1].x += radius;
		r_supports[2] = n;
		r_supports[2].z += radius;
	} else if (Math::abs(d) < cylinder_edge_support_threshold_lower) {
		// make it flat
		Vector3 n = p_normal;
		n.y = 0.0;
		n.normalize();
		n *= radius;

		r_amount = 2;
		r_type = FEATURE_EDGE;
		r_supports[0] = n;
		r_supports[0].y += height * 0.5;
		r_supports[1] = n;
		r_supports[1].y -= height * 0.5;
	} else {
		r_amount = 1;
		r_type = FEATURE_POINT;
		r_supports[0] = get_support(p_normal);
	}
}

bool GodotCylinderShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	return Geometry3D::segment_intersects_cylinder(p_begin, p_end, height, radius, &r_result, &r_normal, 1);
}

bool GodotCylinderShape3D::intersect_point(const Vector3 &p_point) const {
	if (Math::abs(p_point.y) < height * 0.5) {
		return Vector3(p_point.x, 0, p_point.z).length() < radius;
	}
	return false;
}

Vector3 GodotCylinderShape3D::get_closest_point_to(const Vector3 &p_point) const {
	if (Math::abs(p_point.y) > height * 0.5) {
		// Project point to top disk.
		real_t dir = p_point.y > 0.0 ? 1.0 : -1.0;
		Vector3 circle_pos(0.0, dir * height * 0.5, 0.0);
		Plane circle_plane(Vector3(0.0, dir, 0.0), circle_pos);
		Vector3 proj_point = circle_plane.project(p_point);

		// Clip position.
		Vector3 delta_point_1 = proj_point - circle_pos;
		real_t dist_point_1 = delta_point_1.length_squared();
		if (!Math::is_zero_approx(dist_point_1)) {
			dist_point_1 = Math::sqrt(dist_point_1);
			proj_point = circle_pos + delta_point_1 * MIN(dist_point_1, radius) / dist_point_1;
		}

		return proj_point;
	} else {
		const Vector3 segment_a = Vector3(0, -height * 0.5, 0);
		const Vector3 segment_b = Vector3(0, height * 0.5, 0);

		const Vector3 p = Geometry3D::get_closest_point_to_segment(p_point, segment_a, segment_b);

		if (p.distance_to(p_point) < radius) {
			return p_point;
		}

		return p + (p_point - p).normalized() * radius;
	}
}

Vector3 GodotCylinderShape3D::get_moment_of_inertia(real_t p_mass) const {
	// use bad AABB approximation
	Vector3 extents = get_aabb().size * 0.5;

	return Vector3(
			(p_mass / 3.0) * (extents.y * extents.y + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.y * extents.y));
}

void GodotCylinderShape3D::_setup(real_t p_height, real_t p_radius) {
	height = p_height;
	radius = p_radius;
	configure(AABB(Vector3(-radius, -height * 0.5, -radius), Vector3(radius * 2.0, height, radius * 2.0)));
}

void GodotCylinderShape3D::set_data(const Variant &p_data) {
	Dictionary d = p_data;
	ERR_FAIL_COND(!d.has("radius"));
	ERR_FAIL_COND(!d.has("height"));
	_setup(d["height"], d["radius"]);
}

Variant GodotCylinderShape3D::get_data() const {
	Dictionary d;
	d["radius"] = radius;
	d["height"] = height;
	return d;
}

GodotCylinderShape3D::GodotCylinderShape3D() {}

/********** CONVEX POLYGON *************/

void GodotConvexPolygonShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	uint32_t vertex_count = mesh.vertices.size();
	if (vertex_count == 0) {
		return;
	}

	const Vector3 *vrts = &mesh.vertices[0];

	if (vertex_count > 3 * extreme_vertices.size()) {
		// For a large mesh, two calls to get_support() is faster than a full
		// scan over all vertices.

		Vector3 n = p_transform.basis.xform_inv(p_normal).normalized();
		r_min = p_normal.dot(p_transform.xform(get_support(-n)));
		r_max = p_normal.dot(p_transform.xform(get_support(n)));
	} else {
		for (uint32_t i = 0; i < vertex_count; i++) {
			real_t d = p_normal.dot(p_transform.xform(vrts[i]));

			if (i == 0 || d > r_max) {
				r_max = d;
			}
			if (i == 0 || d < r_min) {
				r_min = d;
			}
		}
	}
}

Vector3 GodotConvexPolygonShape3D::get_support(const Vector3 &p_normal) const {
	// Skip if there are no vertices in the mesh
	if (mesh.vertices.is_empty()) {
		return Vector3();
	}

	// Get the array of vertices
	const Vector3 *const vertices_array = mesh.vertices.ptr();

	// Start with an initial assumption of the first extreme vertex.
	int best_vertex = extreme_vertices[0];
	real_t max_support = p_normal.dot(vertices_array[best_vertex]);

	// Check the remaining extreme vertices for a better vertex.
#ifdef MATH_SSE2
	const __m128 normal_x = _mm_set1_ps(p_normal.x);
	const __m128 normal_y = _mm_set1_ps(p_normal.y);
	const __m128 normal_z = _mm_set1_ps(p_normal.z);
	const real_t *coordinates = extreme_coordinates.ptr();
	__m128 max_supports = _mm_set1_ps(max_support);
	__m128i best_indices = _mm_setzero_si128();
	__m128i indices = _mm_setr_epi32(0, 1, 2, 3);
	for (uint32_t i = 0; i < extreme_vertices.size(); i += 4) {
		const __m128 supports = _mm_add_ps(_mm_add_ps(_mm_mul_ps(normal_x, _mm_loadu_ps(coordinates)), _mm_mul_ps(normal_y, _mm_loadu_ps(coordinates + 4))), _mm_mul_ps(normal_z, _mm_loadu_ps(coordinates + 8)));
		const __m128i is_better = _mm_castps_si128(_mm_cmpgt_ps(supports, max_supports));
		max_supports = _mm_max_ps(supports, max_supports);
		best_indices = _mm_or_si128(_mm_and_si128(is_better, indices), _mm_andnot_si128(is_better, best_indices));
		indices = _mm_add_epi32(indices, _mm_set1_epi32(4));
		coordinates += 12;
	}
	// The first one of the best ones has to be used.
	alignas(16) real_t lane_supports[4];
	alignas(16) int32_t lane_indices[4];
	_mm_store_ps(lane_supports, max_supports);
	_mm_store_si128((__m128i *)lane_indices, best_indices);
	int32_t best_index = 0;
	for (int i = 0; i < 4; i++) {
		if (lane_supports[i] > max_support || (lane_supports[i] == max_support && lane_indices[i] < best_index)) {
			max_support = lane_supports[i];
			best_index = lane_indices[i];
		}
	}
	best_vertex = extreme_vertices[best_index];
#else
	for (const int &vert : extreme_vertices) {
		real_t s = p_normal.dot(vertices_array[vert]);
		if (s > max_support) {
			best_vertex = vert;
			max_support = s;
		}
	}
#endif

	// If we checked all vertices in the mesh then we're done.
	if (extreme_vertices.size() == mesh.vertices.size()) {
		return vertices_array[best_vertex];
	}

	// Move along the surface until we reach the true support vertex.
	int last_vertex = -1;
	while (true) {
		int next_vertex = -1;

		// Iterate over all the neighbors checking for a better vertex.
		for (const int &vert : vertex_neighbors[best_vertex]) {
			if (vert != last_vertex) {
				real_t s = p_normal.dot(vertices_array[vert]);
				if (s > max_support) {
					next_vertex = vert;
					max_support = s;
					break;
				}
			}
		}

		// No better vertex found, we have the best
		if (next_vertex == -1) {
			return vertices_array[best_vertex];
		}

		// Move to the better vertex and try again
		last_vertex = best_vertex;
		best_vertex = next_vertex;
	}
}

void GodotConvexPolygonShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int fc = mesh.faces.size();

	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int ec = mesh.edges.size();

	const Vector3 *vertices = mesh.vertices.ptr();
	int vc = mesh.vertices.size();

	r_amount = 0;
	ERR_FAIL_COND_MSG(vc == 0, "Convex polygon shape has no vertices.");

	//find vertex first
	real_t max = 0;
	int vtx = 0;

	for (int i = 0; i < vc; i++) {
		real_t d = p_normal.dot(vertices[i]);

		if (i == 0 || d > max) {
			max = d;
			vtx = i;
		}
	}

	for (int i = 0; i < fc; i++) {
		if (faces[i].plane.normal.dot(p_normal) > face_support_threshold) {
			int ic = faces[i].indices.size();
			const int *ind = faces[i].indices.ptr();

			bool valid = false;
			for (int j = 0; j < ic; j++) {
				if (ind[j] == vtx) {
					valid = true;
					break;
				}
			}

			if (!valid) {
				continue;
			}

			int m = MIN(p_max, ic);
			for (int j = 0; j < m; j++) {
				r_supports[j] = vertices[ind[j]];
			}
			r_amount = m;
			r_type = FEATURE_FACE;
			return;
		}
	}

	for (int i = 0; i < ec; i++) {
		real_t dot = (vertices[edges[i].vertex_a] - vertices[edges[i].vertex_b]).normalized().dot(p_normal);
		dot = Math::abs(dot);
		if (dot < edge_support_threshold_lower && (edges[i].vertex_a == vtx || edges[i].vertex_b == vtx)) {
			r_amount = 2;
			r_type = FEATURE_EDGE;
			r_supports[0] = vertices[edges[i].vertex_a];
			r_supports[1] = vertices[edges[i].vertex_b];
			return;
		}
	}

	r_supports[0] = vertices[vtx];
	r_amount = 1;
	r_type = FEATURE_POINT;
}

bool GodotConvexPolygonShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int fc = mesh.faces.size();

	const Vector3 *vertices = mesh.vertices.ptr();

	Vector3 n = p_end - p_begin;
	real_t min = 1e20;
	bool col = false;

	for (int i = 0; i < fc; i++) {
		if (faces[i].plane.normal.dot(n) > 0) {
			continue; //opposing face
		}

		int ic = faces[i].indices.size();
		const int *ind = faces[i].indices.ptr();

		for (int j = 1; j < ic - 1; j++) {
			Face3 f(vertices[ind[0]], vertices[ind[j]], vertices[ind[j + 1]]);
			Vector3 result;
			if (f.intersects_segment(p_begin, p_end, &result)) {
				real_t d = n.dot(result);
				if (d < min) {
					min = d;
					r_result = result;
					r_normal = faces[i].plane.normal;
					col = true;
				}

				break;
			}
		}
	}

	return col;
}

bool GodotConvexPolygonShape3D::intersect_point(const Vector3 &p_point) const {
	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int fc = mesh.faces.size();

	for (int i = 0; i < fc; i++) {
		if (faces[i].plane.distance_to(p_point) >= 0) {
			return false;
		}
	}

	return true;
}

Vector3 GodotConvexPolygonShape3D::get_closest_point_to(const Vector3 &p_point) const {
	const Geometry3D::MeshData::Face *faces = mesh.faces.ptr();
	int fc = mesh.faces.size();
	const Vector3 *vertices = mesh.vertices.ptr();

	bool all_inside = true;
	for (int i = 0; i < fc; i++) {
		if (!faces[i].plane.is_point_over(p_point)) {
			continue;
		}

		all_inside = false;
		bool is_inside = true;
		int ic = faces[i].indices.size();
		const int *indices = faces[i].indices.ptr();

		for (int j = 0; j < ic; j++) {
			Vector3 a = vertices[indices[j]];
			Vector3 b = vertices[indices[(j + 1) % ic]];
			Vector3 n = (a - b).cross(faces[i].plane.normal).normalized();
			if (Plane(n, a).is_point_over(p_point)) {
				is_inside = false;
				break;
			}
		}

		if (is_inside) {
			return faces[i].plane.project(p_point);
		}
	}

	if (all_inside) {
		return p_point;
	}

	real_t min_distance = 1e20;
	Vector3 min_point;

	//check edges
	const Geometry3D::MeshData::Edge *edges = mesh.edges.ptr();
	int ec = mesh.edges.size();
	for (int i = 0; i < ec; i++) {
		const Vector3 segment_a = vertices[edges[i].vertex_a];
		const Vector3 segment_b = vertices[edges[i].vertex_b];

		Vector3 closest = Geometry3D::get_closest_point_to_segment(p_point, segment_a, segment_b);
		real_t d = closest.distance_to(p_point);
		if (d < min_distance) {
			min_distance = d;
			min_point = closest;
		}
	}

	return min_point;
}

Vector3 GodotConvexPolygonShape3D::get_moment_of_inertia(real_t p_mass) const {
	// use bad AABB approximation
	Vector3 extents = get_aabb().size * 0.5;

	return Vector3(
			(p_mass / 3.0) * (extents.y * extents.y + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.y * extents.y));
}

void GodotConvexPolygonShape3D::_setup(const Vector<Vector3> &p_vertices) {
	Error err = ConvexHullComputer::convex_hull(p_vertices, mesh);
	if (err != OK) {
		ERR_PRINT("Failed to build convex hull");
	}
	extreme_vertices.resize(0);
	corner_vertices.resize(0);
	vertex_neighbors.resize(0);

	AABB _aabb;

	for (uint32_t i = 0; i < mesh.vertices.size(); i++) {
		if (i == 0) {
			_aabb.position = mesh.vertices[i];
		} else {
			_aabb.expand_to(mesh.vertices[i]);
		}
	}

	configure(_aabb);

	// Pre-compute the extreme vertices in 26 directions.  This will be used
	// to speed up get_support() by letting us quickly get a good guess for
	// the support vertex.

	for (int x = -1; x < 2; x++) {
		for (int y = -1; y < 2; y++) {
			for (int z = -1; z < 2; z++) {
				if (x != 0 || y != 0 || z != 0) {
					Vector3 dir(x, y, z);
					dir.normalize();
					real_t max_support = 0.0;
					int best_vertex = -1;
					for (uint32_t i = 0; i < mesh.vertices.size(); i++) {
						real_t s = dir.dot(mesh.vertices[i]);
						if (best_vertex == -1 || s > max_support) {
							best_vertex = i;
							max_support = s;
						}
					}
					if (!extreme_vertices.has(best_vertex)) {
						extreme_vertices.push_back(best_vertex);
					}
					if (x != 0 && y != 0 && z != 0 && !corner_vertices.has(best_vertex)) {
						corner_vertices.push_back(best_vertex);
					}
				}
			}
		}
	}

	extreme_coordinates.clear();
	if (!mesh.vertices.is_empty()) {
		const uint32_t extreme_count = extreme_vertices.size();
		extreme_coordinates.resize(((extreme_count + 3) / 4) * 12);
		for (uint32_t i = 0; i < extreme_coordinates.size(); i++) {
			extreme_coordinates[i] = mesh.vertices[extreme_vertices[MIN(i / 12 * 4 + i % 4, extreme_count - 1)]][i / 4 % 3];
		}
	}

	// Record all the neighbors of each vertex.  This is used in get_support().

	if (extreme_vertices.size() < mesh.vertices.size()) {
		vertex_neighbors.resize(mesh.vertices.size());
		for (Geometry3D::MeshData::Edge &edge : mesh.edges) {
			vertex_neighbors[edge.vertex_a].push_back(edge.vertex_b);
			vertex_neighbors[edge.vertex_b].push_back(edge.vertex_a);
		}
	}
}

void GodotConvexPolygonShape3D::set_data(const Variant &p_data) {
	_setup(p_data);
}

Variant GodotConvexPolygonShape3D::get_data() const {
	Vector<Vector3> vertices;
	vertices.resize(mesh.vertices.size());
	for (uint32_t i = 0; i < mesh.vertices.size(); i++) {
		vertices.write[i] = mesh.vertices[i];
	}
	return vertices;
}

GodotConvexPolygonShape3D::GodotConvexPolygonShape3D() {
}

/********** FACE POLYGON *************/

void GodotFaceShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	for (int i = 0; i < 3; i++) {
		Vector3 v = p_transform.xform(vertex[i]);
		real_t d = p_normal.dot(v);

		if (i == 0 || d > r_max) {
			r_max = d;
		}

		if (i == 0 || d < r_min) {
			r_min = d;
		}
	}
}

Vector3 GodotFaceShape3D::get_support(const Vector3 &p_normal) const {
	int vert_support_idx = -1;
	real_t support_max = 0;

	for (int i = 0; i < 3; i++) {
		real_t d = p_normal.dot(vertex[i]);

		if (i == 0 || d > support_max) {
			support_max = d;
			vert_support_idx = i;
		}
	}

	return vertex[vert_support_idx];
}

void GodotFaceShape3D::get_supports(const Vector3 &p_normal, int p_max, Vector3 *r_supports, int &r_amount, FeatureType &r_type) const {
	Vector3 n = p_normal;

	/** TEST FACE AS SUPPORT **/
	if (Math::abs(normal.dot(n)) > face_support_threshold) {
		r_amount = 3;
		r_type = FEATURE_FACE;
		for (int i = 0; i < 3; i++) {
			r_supports[i] = vertex[i];
		}
		return;
	}

	/** FIND SUPPORT VERTEX **/

	int vert_support_idx = -1;
	real_t support_max = 0;

	for (int i = 0; i < 3; i++) {
		real_t d = n.dot(vertex[i]);

		if (i == 0 || d > support_max) {
			support_max = d;
			vert_support_idx = i;
		}
	}

	/** TEST EDGES AS SUPPORT **/

	for (int i = 0; i < 3; i++) {
		int nx = (i + 1) % 3;
		if (i != vert_support_idx && nx != vert_support_idx) {
			continue;
		}

		// check if edge is valid as a support
		real_t dot = (vertex[i] - vertex[nx]).normalized().dot(n);
		dot = Math::abs(dot);
		if (dot < edge_support_threshold_lower) {
			r_amount = 2;
			r_type = FEATURE_EDGE;
			r_supports[0] = vertex[i];
			r_supports[1] = vertex[nx];
			return;
		}
	}

	r_amount = 1;
	r_type = FEATURE_POINT;
	r_supports[0] = vertex[vert_support_idx];
}

bool GodotFaceShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	bool c = Geometry3D::segment_intersects_triangle(p_begin, p_end, vertex[0], vertex[1], vertex[2], &r_result);
	if (c) {
		r_normal = Plane(vertex[0], vertex[1], vertex[2]).normal;
		if (r_normal.dot(p_end - p_begin) > 0) {
			if (backface_collision && p_hit_back_faces) {
				r_normal = -r_normal;
			} else {
				c = false;
			}
		}
	}

	return c;
}

bool GodotFaceShape3D::intersect_point(const Vector3 &p_point) const {
	return false; //face is flat
}

Vector3 GodotFaceShape3D::get_closest_point_to(const Vector3 &p_point) const {
	return Face3(vertex[0], vertex[1], vertex[2]).get_closest_point_to(p_point);
}

Vector3 GodotFaceShape3D::get_moment_of_inertia(real_t p_mass) const {
	return Vector3(); // Sorry, but i don't think anyone cares, FaceShape!
}

GodotFaceShape3D::GodotFaceShape3D() {
	configure(AABB());
}

struct GodotConcavePolygonShape3D::_BVHBuildParams {
	struct Item {
		real_t center = 0;
		int32_t face_index = 0;

		_FORCE_INLINE_ bool operator<(const Item &p_other) const { return center < p_other.center; }
	};

	struct Bounds {
#ifdef MATH_SSE2
		__m128 min;
		__m128 max;
#else
		Vector3 min;
		Vector3 max;
#endif
	};

	const Bounds *bounds = nullptr;
	const Vector3 *centers = nullptr;
	Item *items = nullptr;
	BVH *nodes = nullptr;
	int32_t node_count = 0;

	_FORCE_INLINE_ void get_bounds(const Item &p_item, BVH &r_node) const {
		const Bounds &item_bounds = bounds[p_item.face_index];
#ifdef MATH_SSE2
		set_bounds(item_bounds.min, item_bounds.max, r_node);
#else
		r_node.min = item_bounds.min;
		r_node.max = item_bounds.max;
#endif
	}

	int merge_bounds(const Item *p_items, uint32_t p_size, BVH &r_node) const;

#ifdef MATH_SSE2
	static _FORCE_INLINE_ Vector3 to_vector3(__m128 p_vector) {
		alignas(16) real_t values[4];
		_mm_store_ps(values, p_vector);
		return Vector3(values[0], values[1], values[2]);
	}
	static _FORCE_INLINE_ void set_bounds(__m128 p_min, __m128 p_max, BVH &r_node) {
		r_node.min = to_vector3(p_min);
		r_node.max = to_vector3(p_max);
	}
#endif
};

struct GodotConcavePolygonShape3D::Tree {
	enum State {
		STATE_PENDING, // Whoever changes it to something else has to build it.
		STATE_BUILDING,
		STATE_BUILT,
	};

	SafeRefCount refcount;
	std::atomic<uint32_t> state = STATE_PENDING;

	Vector<Vector3> vertices;
	LocalVector<_BVHBuildParams::Bounds> bounds; // Only used to build it.

	LocalVector<Vector3> normals;
	LocalVector<BVH> nodes;

	static inline BinaryMutex mutex;
	static inline ConditionVariable built_condition;

	// The tasks have to be waited for, even if these are already completed.
	static inline BinaryMutex tasks_mutex;
	static inline List<WorkerThreadPool::TaskID> tasks;

	void build();

	// Returns `false` if another thread is building it, or it's already built.
	bool try_build() {
		uint32_t expected = STATE_PENDING;
		if (!state.compare_exchange_strong(expected, STATE_BUILDING, std::memory_order_acq_rel)) {
			return false;
		}
		build();
		{
			MutexLock lock(mutex);
			state.store(STATE_BUILT, std::memory_order_release);
		}
		built_condition.notify_all();
		return true;
	}

	_NO_INLINE_ void ensure_built() {
		// Another thread can only be waited for while it's building, which doesn't depend on anything else, so there can't be deadlocks.
		if (!try_build()) {
			MutexLock lock(mutex);
			while (state.load(std::memory_order_acquire) != STATE_BUILT) {
				built_condition.wait(lock);
			}
		}
	}

	void unref() {
		if (refcount.unref()) {
			memdelete(this);
		}
	}

	Tree() { refcount.init(); }
};

_FORCE_INLINE_ const GodotConcavePolygonShape3D::Tree *GodotConcavePolygonShape3D::_get_tree() const {
	if (tree && unlikely(tree->state.load(std::memory_order_acquire) != Tree::STATE_BUILT)) {
		tree->ensure_built();
	}
	return tree;
}

Vector<Vector3> GodotConcavePolygonShape3D::get_faces() const {
	return vertices;
}

void GodotConcavePolygonShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	int count = vertices.size();
	if (count == 0) {
		r_min = 0;
		r_max = 0;
		return;
	}
	const Vector3 *vptr = vertices.ptr();

	for (int i = 0; i < count; i++) {
		real_t d = p_normal.dot(p_transform.xform(vptr[i]));

		if (i == 0 || d > r_max) {
			r_max = d;
		}
		if (i == 0 || d < r_min) {
			r_min = d;
		}
	}
}

Vector3 GodotConcavePolygonShape3D::get_support(const Vector3 &p_normal) const {
	int count = vertices.size();
	if (count == 0) {
		return Vector3();
	}

	const Vector3 *vptr = vertices.ptr();

	Vector3 n = p_normal;

	int vert_support_idx = -1;
	real_t support_max = 0;

	for (int i = 0; i < count; i++) {
		real_t d = n.dot(vptr[i]);

		if (i == 0 || d > support_max) {
			support_max = d;
			vert_support_idx = i;
		}
	}

	return vptr[vert_support_idx];
}

bool GodotConcavePolygonShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_result, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	const Tree *built_tree = _get_tree();
	if (!built_tree) {
		return false;
	}

	const Vector3 *vertices_ptr = vertices.ptr();
	const BVH *bvh_ptr = built_tree->nodes.ptr();
	const int32_t bvh_size = built_tree->nodes.size();

	GodotFaceShape3D face;
	face.backface_collision = backface_collision && p_hit_back_faces;

	const Vector3 segment = p_end - p_begin;
	const Vector3 dir = segment.normalized();
	const real_t begin_distance = dir.dot(p_begin);

	real_t min_d = 1e20;
	bool collided = false;

	// The nodes that start after the closest collision found so far can be skipped.
	// This uses the position in the segment (from 0 to 1), with a margin that's much larger than the precision of the distances.
	const real_t segment_length = segment.length();
	const Vector3 max_coords = p_begin.abs().max(p_end.abs());
	const real_t margin = (MAX(MAX(max_coords.x, max_coords.y), max_coords.z) + segment_length) * real_t(0.001);
	real_t max_position = 1.0;

#ifdef MATH_SSE2
	const __m128 seg_from = _mm_setr_ps(p_begin.x, p_begin.y, p_begin.z, 0);
	const __m128 seg_to = _mm_setr_ps(p_end.x, p_end.y, p_end.z, 0);
	const __m128 seg_min = _mm_min_ps(seg_from, seg_to);
	const __m128 seg_max = _mm_max_ps(seg_from, seg_to);
	const __m128 length = _mm_sub_ps(seg_to, seg_from);
	const __m128 is_forward = _mm_cmplt_ps(seg_from, seg_to);
	const __m128 has_length = _mm_cmpneq_ps(length, _mm_setzero_ps());
	const __m128 one = _mm_set1_ps(1.0f);
	const __m128 one_if_no_length = _mm_andnot_ps(has_length, one);
#endif

	int32_t i = 0;
	while (i < bvh_size) {
		const BVH &node = bvh_ptr[i];

		// Same as `AABB::intersects_segment()`.
		bool intersects = true;
#ifdef MATH_SSE2
		const __m128 node_min = _mm_loadu_ps(&node.min.x);
		const __m128 node_max = _mm_loadu_ps(&node.max.x);
		if (_mm_movemask_ps(_mm_or_ps(_mm_cmpgt_ps(seg_min, node_max), _mm_cmplt_ps(seg_max, node_min))) & 7) {
			intersects = false;
		} else {
			const __m128 near_side = _mm_or_ps(_mm_and_ps(is_forward, node_min), _mm_andnot_ps(is_forward, node_max));
			const __m128 far_side = _mm_or_ps(_mm_and_ps(is_forward, node_max), _mm_andnot_ps(is_forward, node_min));
			const __m128 near_position = _mm_and_ps(_mm_div_ps(_mm_sub_ps(near_side, seg_from), length), has_length);
			const __m128 far_position = _mm_or_ps(_mm_and_ps(_mm_div_ps(_mm_sub_ps(far_side, seg_from), length), has_length), one_if_no_length);

			__m128 start = _mm_max_ss(near_position, _mm_setzero_ps());
			start = _mm_max_ss(start, _mm_shuffle_ps(near_position, near_position, _MM_SHUFFLE(1, 1, 1, 1)));
			start = _mm_max_ss(start, _mm_shuffle_ps(near_position, near_position, _MM_SHUFFLE(2, 2, 2, 2)));
			__m128 end = _mm_min_ss(far_position, one);
			end = _mm_min_ss(end, _mm_shuffle_ps(far_position, far_position, _MM_SHUFFLE(1, 1, 1, 1)));
			end = _mm_min_ss(end, _mm_shuffle_ps(far_position, far_position, _MM_SHUFFLE(2, 2, 2, 2)));

			intersects = !_mm_comilt_ss(end, start) && _mm_cvtss_f32(start) <= max_position;
		}
#else
		real_t start = 0;
		real_t end = 1;
		for (int j = 0; j < 3; j++) {
			const real_t axis_from = p_begin[j];
			const real_t axis_to = p_end[j];
			if (MIN(axis_from, axis_to) > node.max[j] || MAX(axis_from, axis_to) < node.min[j]) {
				intersects = false;
				break;
			}
			const real_t length = axis_to - axis_from;
			if (axis_from < axis_to) {
				start = MAX(start, (node.min[j] - axis_from) / length);
				end = MIN(end, (node.max[j] - axis_from) / length);
			} else if (axis_from > axis_to) {
				start = MAX(start, (node.max[j] - axis_from) / length);
				end = MIN(end, (node.min[j] - axis_from) / length);
			}
		}
		intersects = intersects && !(end < start) && start <= max_position;
#endif

		i++;
		if (!intersects) {
			i = MAX(i, node.skip_to_or_face); // The leaves don't have children to skip.
			continue;
		}

		if (node.skip_to_or_face >= 0) {
			continue;
		}

		int face_index = ~node.skip_to_or_face;
		const Vector3 *face_vertices = vertices_ptr + int64_t(face_index) * 3;
		// The normal isn't set, since the face calculates it when it's hit.
		face.vertex[0] = face_vertices[0];
		face.vertex[1] = face_vertices[1];
		face.vertex[2] = face_vertices[2];

		Vector3 res;
		Vector3 normal;
		if (face.intersect_segment(p_begin, p_end, res, normal, face_index, true)) {
			const real_t d = dir.dot(res) - begin_distance;
			if ((d > 0) && (d < min_d)) {
				min_d = d;
				max_position = (d + margin) / segment_length;
				r_result = res;
				r_normal = normal;
				r_face_index = face_index;
				collided = true;
			}
		}
	}

	return collided;
}

bool GodotConcavePolygonShape3D::intersect_point(const Vector3 &p_point) const {
	return false; //face is flat
}

Vector3 GodotConcavePolygonShape3D::get_closest_point_to(const Vector3 &p_point) const {
	return Vector3();
}

void GodotConcavePolygonShape3D::cull(const AABB &p_local_aabb, QueryCallback p_callback, void *p_userdata, bool p_invert_backface_collision) const {
	// make matrix local to concave
	const Tree *built_tree = _get_tree();
	if (!built_tree) {
		return;
	}

	const Vector3 *normals_ptr = built_tree->normals.ptr();
	const Vector3 *vertices_ptr = vertices.ptr();
	const BVH *bvh_ptr = built_tree->nodes.ptr();
	const int32_t bvh_size = built_tree->nodes.size();

	GodotFaceShape3D face; // use this to send in the callback
	face.backface_collision = backface_collision;
	face.invert_backface_collision = p_invert_backface_collision;

	const Vector3 aabb_min = p_local_aabb.position;
	const Vector3 aabb_max = p_local_aabb.position + p_local_aabb.size;
#ifdef MATH_SSE2
	const __m128 cull_min = _mm_setr_ps(aabb_min.x, aabb_min.y, aabb_min.z, 0);
	const __m128 cull_max = _mm_setr_ps(aabb_max.x, aabb_max.y, aabb_max.z, 0);
#endif

	int32_t i = 0;
	while (i < bvh_size) {
		const BVH &node = bvh_ptr[i];

		// Same as `AABB::intersects()`.
#ifdef MATH_SSE2
		const __m128 separated = _mm_or_ps(_mm_cmpge_ps(cull_min, _mm_loadu_ps(&node.max.x)), _mm_cmple_ps(cull_max, _mm_loadu_ps(&node.min.x)));
		const bool intersects = (_mm_movemask_ps(separated) & 7) == 0;
#else
		const bool intersects = !(aabb_min.x >= node.max.x || aabb_max.x <= node.min.x || aabb_min.y >= node.max.y || aabb_max.y <= node.min.y || aabb_min.z >= node.max.z || aabb_max.z <= node.min.z);
#endif

		i++;
		if (!intersects) {
			i = MAX(i, node.skip_to_or_face); // The leaves don't have children to skip.
			continue;
		}

		if (node.skip_to_or_face >= 0) {
			continue;
		}

		const int32_t face_index = ~node.skip_to_or_face;
		const Vector3 *face_vertices = vertices_ptr + int64_t(face_index) * 3;
		face.normal = normals_ptr[face_index];
		face.vertex[0] = face_vertices[0];
		face.vertex[1] = face_vertices[1];
		face.vertex[2] = face_vertices[2];
		if (p_callback(p_userdata, &face)) {
			return;
		}
	}
}

Vector3 GodotConcavePolygonShape3D::get_moment_of_inertia(real_t p_mass) const {
	// use bad AABB approximation
	Vector3 extents = get_aabb().size * 0.5;

	return Vector3(
			(p_mass / 3.0) * (extents.y * extents.y + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.y * extents.y));
}

// Merges the bounds of at least 2 items, and returns the longest axis.
// The same as using `AABB::merge_with()` with each of the items, including how the results are rounded.
int GodotConcavePolygonShape3D::_BVHBuildParams::merge_bounds(const Item *p_items, uint32_t p_size, BVH &r_node) const {
	AABB aabb;
#ifdef MATH_SSE2
	__m128 min = bounds[p_items[0].face_index].min;
	__m128 max = bounds[p_items[0].face_index].max;
	__m128 size = _mm_setzero_ps();
	for (uint32_t i = 1; i < p_size; i++) {
		const Bounds &item_bounds = bounds[p_items[i].face_index];
		min = _mm_min_ps(min, item_bounds.min);
		size = _mm_sub_ps(_mm_max_ps(max, item_bounds.max), min);
		max = _mm_add_ps(size, min);
	}
	set_bounds(min, max, r_node);
	aabb.size = to_vector3(size);
#else
	r_node.min = bounds[p_items[0].face_index].min;
	r_node.max = bounds[p_items[0].face_index].max;
	for (uint32_t i = 1; i < p_size; i++) {
		const Bounds &item_bounds = bounds[p_items[i].face_index];
		for (int j = 0; j < 3; j++) {
			r_node.min[j] = r_node.min[j] < item_bounds.min[j] ? r_node.min[j] : item_bounds.min[j];
			aabb.size[j] = (r_node.max[j] > item_bounds.max[j] ? r_node.max[j] : item_bounds.max[j]) - r_node.min[j];
			r_node.max[j] = aabb.size[j] + r_node.min[j];
		}
	}
#endif
	return aabb.get_longest_axis_index();
}

// Sorts exactly like `SortArray`, also when it comes to the order of equal items, but it avoids most of the
// branches that can't be predicted. The order matters, since it decides in which order the faces are tested.
struct _BVHItemSorter {
	template <typename T>
	static int64_t partition(T *p_items, int64_t p_first, int64_t p_last, real_t p_pivot) {
		// Finds which items are on the wrong side for a block at each end, and then swaps them in pairs.
		constexpr int BLOCK_SIZE = 64;
		uint8_t first_offsets[BLOCK_SIZE];
		uint8_t last_offsets[BLOCK_SIZE];
		int first_count = 0;
		int last_count = 0;
		int first_start = 0;
		int last_start = 0;

		while (p_last - p_first >= 2 * BLOCK_SIZE) {
			if (first_count == 0) {
				first_start = 0;
				for (int i = 0; i < BLOCK_SIZE; i++) {
					first_offsets[first_count] = i;
					first_count += !(p_items[p_first + i].center < p_pivot);
				}
			}
			if (last_count == 0) {
				last_start = 0;
				for (int i = 0; i < BLOCK_SIZE; i++) {
					last_offsets[last_count] = i;
					last_count += !(p_pivot < p_items[p_last - 1 - i].center);
				}
			}

			const int swap_count = MIN(first_count, last_count);
			for (int i = 0; i < swap_count; i++) {
				SWAP(p_items[p_first + first_offsets[first_start + i]], p_items[p_last - 1 - last_offsets[last_start + i]]);
			}
			first_count -= swap_count;
			last_count -= swap_count;
			first_start += swap_count;
			last_start += swap_count;
			if (first_count == 0) {
				p_first += BLOCK_SIZE;
			}
			if (last_count == 0) {
				p_last -= BLOCK_SIZE;
			}
		}

		// At most one of the ends can still have items to swap.
		if (first_count > 0) {
			p_first += first_offsets[first_start];
		}
		if (last_count > 0) {
			p_last -= last_offsets[last_start];
		}

		while (true) {
			while (p_items[p_first].center < p_pivot) {
				p_first++;
			}
			p_last--;
			while (p_pivot < p_items[p_last].center) {
				p_last--;
			}
			if (p_first >= p_last) {
				return p_first;
			}
			SWAP(p_items[p_first], p_items[p_last]);
			p_first++;
		}
	}

	// Stable, like an insertion sort.
	template <typename T>
	static void sort_few(T *p_items, int p_size) {
		T items[MAX_FEW];
		int positions[MAX_FEW];
		for (int i = 0; i < p_size; i++) {
			items[i] = p_items[i];
			int position = 0;
			for (int j = 0; j < i; j++) {
				const int is_less = items[i].center < items[j].center;
				positions[j] += is_less;
				position += 1 - is_less;
			}
			positions[i] = position;
		}
		for (int i = 0; i < p_size; i++) {
			p_items[positions[i]] = items[i];
		}
	}

	template <typename T>
	static void sort_range(const SortArray<T> &p_sorter, T *p_items, int64_t p_first, int64_t p_last, int64_t p_max_depth) {
		while (p_last - p_first > MAX_FEW) {
			if (p_max_depth == 0) {
				p_sorter.partial_sort(p_first, p_last, p_last, p_items);
				return;
			}
			p_max_depth--;

			const int64_t pivot = p_sorter.median_of_3_index(p_items, p_first, p_first + (p_last - p_first) / 2, p_last - 1);
			const int64_t cut = partition(p_items, p_first, p_last, p_items[pivot].center);
			sort_range(p_sorter, p_items, cut, p_last, p_max_depth);
			p_last = cut;
		}
		sort_few(p_items + p_first, p_last - p_first);
	}

	static constexpr int MAX_FEW = 16; // The same as the threshold of `SortArray`.
};

void GodotConcavePolygonShape3D::_build_bvh(_BVHBuildParams &p_params, uint32_t p_from, uint32_t p_size, int p_sorted_axis) {
	_BVHBuildParams::Item *items = p_params.items + p_from;
	BVH &node = p_params.nodes[p_params.node_count++];

	if (p_size == 1) {
		// Leaf.
		p_params.get_bounds(items[0], node);
		node.skip_to_or_face = ~items[0].face_index;
	} else {
		const int axis = p_params.merge_bounds(items, p_size, node);

		SortArray<_BVHBuildParams::Item> sorter;
		if (axis == p_sorted_axis) {
			// Already sorted on the same axis, but sorting again can change the order of equal items.
			bool has_equal = false;
			for (uint32_t i = 1; i < p_size; i++) {
				has_equal |= !(items[i - 1].center < items[i].center);
			}
			if (has_equal) {
				sorter.sort(items, p_size);
			}
		} else {
			bool has_nan = false;
			for (uint32_t i = 0; i < p_size; i++) {
				items[i].center = p_params.centers[items[i].face_index][axis];
				has_nan |= items[i].center != items[i].center;
			}
			if (unlikely(has_nan)) {
				sorter.sort(items, p_size);
			} else {
				_BVHItemSorter::sort_range(sorter, items, 0, p_size, sorter.bitlog(p_size) * 2);
			}
		}

		const uint32_t split = p_size / 2;
		_build_bvh(p_params, p_from, split, axis);
		_build_bvh(p_params, p_from + split, p_size - split, axis);
		node.skip_to_or_face = p_params.node_count;
	}
}

void GodotConcavePolygonShape3D::Tree::build() {
	const int face_count = bounds.size();
	const Vector3 *vertices_ptr = vertices.ptr();

	LocalVector<Vector3> face_centers;
	face_centers.resize_uninitialized(face_count);
	LocalVector<_BVHBuildParams::Item> items;
	items.resize(face_count);
	normals.resize_uninitialized(face_count);

	for (int i = 0; i < face_count; i++) {
		const Face3 face(vertices_ptr[i * 3 + 0], vertices_ptr[i * 3 + 1], vertices_ptr[i * 3 + 2]);
		face_centers[i] = face.get_aabb().get_center();
		items[i].face_index = i;
		normals[i] = face.get_plane().normal;
	}

	nodes.resize(face_count * 2 - 1);

	_BVHBuildParams params;
	params.bounds = bounds.ptr();
	params.centers = face_centers.ptr();
	params.items = items.ptr();
	params.nodes = nodes.ptr();
	_build_bvh(params, 0, face_count, -1);

	bounds.reset();
}

void GodotConcavePolygonShape3D::_set_tree(Tree *p_tree) {
	if (tree) {
		// If it's still pending there's no need to build it anymore.
		uint32_t expected = Tree::STATE_PENDING;
		tree->state.compare_exchange_strong(expected, Tree::STATE_BUILT, std::memory_order_acq_rel);
		tree->unref();
	}
	tree = p_tree;
}

void GodotConcavePolygonShape3D::_build_tree_task(void *p_tree) {
	Tree *task_tree = static_cast<Tree *>(p_tree);
	task_tree->try_build();
	task_tree->unref();
}

void GodotConcavePolygonShape3D::finish_tree_tasks() {
	List<WorkerThreadPool::TaskID> tasks;
	{
		MutexLock lock(Tree::tasks_mutex);
		SWAP(tasks, Tree::tasks);
	}
	for (const WorkerThreadPool::TaskID &task : tasks) {
		WorkerThreadPool::get_singleton()->wait_for_task_completion(task);
	}
}

void GodotConcavePolygonShape3D::_setup(const Vector<Vector3> &p_faces, bool p_backface_collision) {
	int src_face_count = p_faces.size();
	if (src_face_count == 0) {
		configure(AABB());
		return;
	}
	ERR_FAIL_COND(src_face_count % 3);

	if (vertices.size() == p_faces.size() && (vertices.ptr() == p_faces.ptr() || memcmp(vertices.ptr(), p_faces.ptr(), p_faces.size() * sizeof(Vector3)) == 0)) {
		// The same faces, everything that depends on them is still valid. This is common, since
		// enabling the backface collision after setting the faces also sets them again.
		backface_collision = p_backface_collision;
		configure(faces_aabb);
		return;
	}

	src_face_count /= 3;

	const Vector3 *facesr = p_faces.ptr();

	Tree *new_tree = memnew(Tree);
	new_tree->vertices = p_faces;
	new_tree->bounds.resize_uninitialized(src_face_count);
	_BVHBuildParams::Bounds *face_bounds = new_tree->bounds.ptr();

	AABB _aabb;

	for (int i = 0; i < src_face_count; i++) {
		const AABB face_aabb = Face3(facesr[i * 3 + 0], facesr[i * 3 + 1], facesr[i * 3 + 2]).get_aabb();
		const Vector3 face_end = face_aabb.position + face_aabb.size;
#ifdef MATH_SSE2
		face_bounds[i].min = _mm_setr_ps(face_aabb.position.x, face_aabb.position.y, face_aabb.position.z, 0);
		face_bounds[i].max = _mm_setr_ps(face_end.x, face_end.y, face_end.z, 0);
#else
		face_bounds[i].min = face_aabb.position;
		face_bounds[i].max = face_end;
#endif
		if (i == 0) {
			_aabb = face_aabb;
		} else {
			_aabb.merge_with(face_aabb);
		}
	}

	vertices = p_faces;
	_set_tree(new_tree);

	// Building the tree is by far the slowest part, so other threads do it unless it's small.
	// If it's needed before one of them has started, it's built by the thread that needs it.
	constexpr int MIN_FACES_FOR_TASK = 512;
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	if (src_face_count >= MIN_FACES_FOR_TASK && pool && pool->get_thread_count() > 1) {
		new_tree->refcount.ref();
		const WorkerThreadPool::TaskID task = pool->add_native_task(&GodotConcavePolygonShape3D::_build_tree_task, new_tree, true);

		MutexLock lock(Tree::tasks_mutex);
		Tree::tasks.push_back(task);
		while (!Tree::tasks.is_empty() && pool->is_task_completed(Tree::tasks.front()->get())) {
			pool->wait_for_task_completion(Tree::tasks.front()->get());
			Tree::tasks.pop_front();
		}
	} else {
		new_tree->try_build();
	}

	backface_collision = p_backface_collision;

	faces_aabb = _aabb;
	configure(_aabb); // this type of shape has no margin
}

void GodotConcavePolygonShape3D::set_data(const Variant &p_data) {
	Dictionary d = p_data;
	ERR_FAIL_COND(!d.has("faces"));

	_setup(d["faces"], d["backface_collision"]);
}

Variant GodotConcavePolygonShape3D::get_data() const {
	Dictionary d;
	d["faces"] = get_faces();
	d["backface_collision"] = backface_collision;

	return d;
}

GodotConcavePolygonShape3D::GodotConcavePolygonShape3D() {
}

GodotConcavePolygonShape3D::~GodotConcavePolygonShape3D() {
	_set_tree(nullptr);
}

/* HEIGHT MAP SHAPE */

Vector<real_t> GodotHeightMapShape3D::get_heights() const {
	return heights;
}

int GodotHeightMapShape3D::get_width() const {
	return width;
}

int GodotHeightMapShape3D::get_depth() const {
	return depth;
}

void GodotHeightMapShape3D::project_range(const Vector3 &p_normal, const Transform3D &p_transform, real_t &r_min, real_t &r_max) const {
	//not very useful, but not very used either
	p_transform.xform(get_aabb()).project_range_in_plane(Plane(p_normal), r_min, r_max);
}

Vector3 GodotHeightMapShape3D::get_support(const Vector3 &p_normal) const {
	//not very useful, but not very used either
	return get_aabb().get_support(p_normal);
}

struct _HeightmapSegmentCullParams {
	Vector3 from;
	Vector3 to;
	Vector3 dir;

	Vector3 result;
	Vector3 normal;

	const GodotHeightMapShape3D *heightmap = nullptr;
	GodotFaceShape3D *face = nullptr;
};

struct _HeightmapGridCullState {
	real_t length = 0.0;
	real_t length_flat = 0.0;

	real_t dist = 0.0;
	real_t prev_dist = 0.0;

	int x = 0;
	int z = 0;
};

_FORCE_INLINE_ bool _heightmap_face_cull_segment(_HeightmapSegmentCullParams &p_params) {
	Vector3 res;
	Vector3 normal;
	int fi = -1;
	if (p_params.face->intersect_segment(p_params.from, p_params.to, res, normal, fi, true)) {
		p_params.result = res;
		p_params.normal = normal;

		return true;
	}

	return false;
}

_FORCE_INLINE_ bool _heightmap_cell_cull_segment(_HeightmapSegmentCullParams &p_params, const _HeightmapGridCullState &p_state) {
	// First triangle.
	p_params.heightmap->_get_point(p_state.x, p_state.z, p_params.face->vertex[0]);
	p_params.heightmap->_get_point(p_state.x + 1, p_state.z, p_params.face->vertex[1]);
	p_params.heightmap->_get_point(p_state.x, p_state.z + 1, p_params.face->vertex[2]);
	p_params.face->normal = Plane(p_params.face->vertex[0], p_params.face->vertex[1], p_params.face->vertex[2]).normal;
	if (_heightmap_face_cull_segment(p_params)) {
		return true;
	}

	// Second triangle.
	p_params.face->vertex[0] = p_params.face->vertex[1];
	p_params.heightmap->_get_point(p_state.x + 1, p_state.z + 1, p_params.face->vertex[1]);
	p_params.face->normal = Plane(p_params.face->vertex[0], p_params.face->vertex[1], p_params.face->vertex[2]).normal;
	if (_heightmap_face_cull_segment(p_params)) {
		return true;
	}

	return false;
}

_FORCE_INLINE_ bool _heightmap_chunk_cull_segment(_HeightmapSegmentCullParams &p_params, const _HeightmapGridCullState &p_state) {
	const GodotHeightMapShape3D::Range &chunk = p_params.heightmap->_get_bounds_chunk(p_state.x, p_state.z);

	Vector3 enter_pos;
	Vector3 exit_pos;

	if (p_state.length_flat > CMP_EPSILON) {
		real_t flat_to_3d = p_state.length / p_state.length_flat;
		real_t enter_param = p_state.prev_dist * flat_to_3d;
		real_t exit_param = p_state.dist * flat_to_3d;
		enter_pos = p_params.from + p_params.dir * enter_param;
		exit_pos = p_params.from + p_params.dir * exit_param;
	} else {
		// Consider the ray vertical.
		// (though we shouldn't reach this often because there is an early check up-front)
		enter_pos = p_params.from;
		exit_pos = p_params.to;
	}

	// Transform positions to heightmap space.
	enter_pos *= GodotHeightMapShape3D::BOUNDS_CHUNK_SIZE;
	exit_pos *= GodotHeightMapShape3D::BOUNDS_CHUNK_SIZE;

	// We did enter the flat projection of the AABB,
	// but we have to check if we intersect it on the vertical axis.
	if ((enter_pos.y > chunk.max) && (exit_pos.y > chunk.max)) {
		return false;
	}
	if ((enter_pos.y < chunk.min) && (exit_pos.y < chunk.min)) {
		return false;
	}

	return p_params.heightmap->_intersect_grid_segment(_heightmap_cell_cull_segment, enter_pos, exit_pos, p_params.heightmap->width, p_params.heightmap->depth, p_params.heightmap->local_origin, p_params.result, p_params.normal);
}

template <typename ProcessFunction>
bool GodotHeightMapShape3D::_intersect_grid_segment(ProcessFunction &p_process, const Vector3 &p_begin, const Vector3 &p_end, int p_width, int p_depth, const Vector3 &offset, Vector3 &r_point, Vector3 &r_normal) const {
	Vector3 delta = (p_end - p_begin);
	real_t length = delta.length();

	if (length < CMP_EPSILON) {
		return false;
	}

	Vector3 local_begin = p_begin + offset;

	GodotFaceShape3D face;
	face.backface_collision = false;

	_HeightmapSegmentCullParams params;
	params.from = p_begin;
	params.to = p_end;
	params.dir = delta / length;
	params.heightmap = this;
	params.face = &face;

	_HeightmapGridCullState state;

	// Perform grid query from projected ray.
	Vector2 ray_dir_flat(delta.x, delta.z);
	state.length = length;
	state.length_flat = ray_dir_flat.length();

	if (state.length_flat < CMP_EPSILON) {
		ray_dir_flat = Vector2();
	} else {
		ray_dir_flat /= state.length_flat;
	}

	const int x_step = (ray_dir_flat.x > CMP_EPSILON) ? 1 : ((ray_dir_flat.x < -CMP_EPSILON) ? -1 : 0);
	const int z_step = (ray_dir_flat.y > CMP_EPSILON) ? 1 : ((ray_dir_flat.y < -CMP_EPSILON) ? -1 : 0);

	const real_t infinite = 1e20;
	const real_t delta_x = (x_step != 0) ? 1.f / Math::abs(ray_dir_flat.x) : infinite;
	const real_t delta_z = (z_step != 0) ? 1.f / Math::abs(ray_dir_flat.y) : infinite;

	real_t cross_x; // At which value of `param` we will cross a x-axis lane?
	real_t cross_z; // At which value of `param` we will cross a z-axis lane?

	// X initialization.
	if (x_step != 0) {
		if (x_step == 1) {
			cross_x = (Math::ceil(local_begin.x) - local_begin.x) * delta_x;
		} else {
			cross_x = (local_begin.x - Math::floor(local_begin.x)) * delta_x;
		}
	} else {
		cross_x = infinite; // Will never cross on X.
	}

	// Z initialization.
	if (z_step != 0) {
		if (z_step == 1) {
			cross_z = (Math::ceil(local_begin.z) - local_begin.z) * delta_z;
		} else {
			cross_z = (local_begin.z - Math::floor(local_begin.z)) * delta_z;
		}
	} else {
		cross_z = infinite; // Will never cross on Z.
	}

	int x = Math::floor(local_begin.x);
	int z = Math::floor(local_begin.z);

	// Workaround cases where the ray starts at an integer position.
	if (Math::is_zero_approx(cross_x)) {
		cross_x += delta_x;
		// If going backwards, we should ignore the position we would get by the above flooring,
		// because the ray is not heading in that direction.
		if (x_step == -1) {
			x -= 1;
		}
	}

	if (Math::is_zero_approx(cross_z)) {
		cross_z += delta_z;
		if (z_step == -1) {
			z -= 1;
		}
	}

	// Start inside the grid.
	int x_start = MAX(MIN(x, p_width - 2), 0);
	int z_start = MAX(MIN(z, p_depth - 2), 0);

	// Adjust initial cross values.
	cross_x += delta_x * x_step * (x_start - x);
	cross_z += delta_z * z_step * (z_start - z);

	x = x_start;
	z = z_start;

	while (true) {
		state.prev_dist = state.dist;
		state.x = x;
		state.z = z;

		if (cross_x < cross_z) {
			// X lane.
			x += x_step;
			// Assign before advancing the param,
			// to be in sync with the initialization step.
			state.dist = cross_x;
			cross_x += delta_x;
		} else {
			// Z lane.
			z += z_step;
			state.dist = cross_z;
			cross_z += delta_z;
		}

		if (state.dist > state.length_flat) {
			state.dist = state.length_flat;
			if (p_process(params, state)) {
				r_point = params.result;
				r_normal = params.normal;
				return true;
			}
			break;
		}

		if (p_process(params, state)) {
			r_point = params.result;
			r_normal = params.normal;
			return true;
		}

		// Stop when outside the grid.
		if ((x < 0) || (z < 0) || (x >= p_width - 1) || (z >= p_depth - 1)) {
			break;
		}
	}

	return false;
}

bool GodotHeightMapShape3D::intersect_segment(const Vector3 &p_begin, const Vector3 &p_end, Vector3 &r_point, Vector3 &r_normal, int &r_face_index, bool p_hit_back_faces) const {
	if (heights.is_empty()) {
		return false;
	}

	Vector3 local_begin = p_begin + local_origin;
	Vector3 local_end = p_end + local_origin;

	// Quantize the ray begin/end.
	int begin_x = Math::floor(local_begin.x);
	int begin_z = Math::floor(local_begin.z);
	int end_x = Math::floor(local_end.x);
	int end_z = Math::floor(local_end.z);

	if ((begin_x == end_x) && (begin_z == end_z)) {
		// Simple case for rays that don't traverse the grid horizontally.
		// Just perform a test on the given cell.
		GodotFaceShape3D face;
		face.backface_collision = p_hit_back_faces;

		_HeightmapSegmentCullParams params;
		params.from = p_begin;
		params.to = p_end;
		params.dir = (p_end - p_begin).normalized();

		params.heightmap = this;
		params.face = &face;

		_HeightmapGridCullState state;
		state.x = MAX(MIN(begin_x, width - 2), 0);
		state.z = MAX(MIN(begin_z, depth - 2), 0);
		if (_heightmap_cell_cull_segment(params, state)) {
			r_point = params.result;
			r_normal = params.normal;
			return true;
		}
	} else if (bounds_grid.is_empty()) {
		// Process all cells intersecting the flat projection of the ray.
		return _intersect_grid_segment(_heightmap_cell_cull_segment, p_begin, p_end, width, depth, local_origin, r_point, r_normal);
	} else {
		Vector3 ray_diff = (p_end - p_begin);
		real_t length_flat_sqr = ray_diff.x * ray_diff.x + ray_diff.z * ray_diff.z;
		if (length_flat_sqr < BOUNDS_CHUNK_SIZE * BOUNDS_CHUNK_SIZE) {
			// Don't use chunks, the ray is too short in the plane.
			return _intersect_grid_segment(_heightmap_cell_cull_segment, p_begin, p_end, width, depth, local_origin, r_point, r_normal);
		} else {
			// The ray is long, run raycast on a higher-level grid.
			Vector3 bounds_from = p_begin / BOUNDS_CHUNK_SIZE;
			Vector3 bounds_to = p_end / BOUNDS_CHUNK_SIZE;
			Vector3 bounds_offset = local_origin / BOUNDS_CHUNK_SIZE;
			// Plus 1 here to width and depth of the chunk because _intersect_grid_segment() is used by cell level as well,
			// and in _intersect_grid_segment() the loop will exit 1 early because for cell point triangle lookup, it dose x + 1, z + 1 etc for the vertex.
			int bounds_width = bounds_grid_width + 1;
			int bounds_depth = bounds_grid_depth + 1;
			return _intersect_grid_segment(_heightmap_chunk_cull_segment, bounds_from, bounds_to, bounds_width, bounds_depth, bounds_offset, r_point, r_normal);
		}
	}

	return false;
}

bool GodotHeightMapShape3D::intersect_point(const Vector3 &p_point) const {
	return false;
}

Vector3 GodotHeightMapShape3D::get_closest_point_to(const Vector3 &p_point) const {
	return Vector3();
}

void GodotHeightMapShape3D::_get_cell(const Vector3 &p_point, int &r_x, int &r_y, int &r_z) const {
	const AABB &shape_aabb = get_aabb();

	Vector3 pos_local = shape_aabb.position + local_origin;

	Vector3 clamped_point(p_point);
	clamped_point = p_point.clamp(pos_local, pos_local + shape_aabb.size);

	r_x = (clamped_point.x < 0.0) ? (clamped_point.x - 0.5) : (clamped_point.x + 0.5);
	r_y = (clamped_point.y < 0.0) ? (clamped_point.y - 0.5) : (clamped_point.y + 0.5);
	r_z = (clamped_point.z < 0.0) ? (clamped_point.z - 0.5) : (clamped_point.z + 0.5);
}

bool GodotHeightMapShape3D::_is_cell_outside(int p_x, int p_z, const AABB &p_aabb) const {
	Vector3 begin;
	Vector3 end;
	_get_point(p_x, p_z, begin);
	_get_point(p_x + 1, p_z + 1, end);

	const real_t height_1 = _get_height(p_x + 1, p_z);
	const real_t height_2 = _get_height(p_x, p_z + 1);

	// This is also false if any of the heights isn't finite, which is used for holes.
	if (!(Math::abs(end.y - begin.y) <= MAX_SKIPPED_HEIGHT_DIFFERENCE && Math::abs(height_1 - begin.y) <= MAX_SKIPPED_HEIGHT_DIFFERENCE && Math::abs(height_2 - begin.y) <= MAX_SKIPPED_HEIGHT_DIFFERENCE)) {
		return false;
	}

	const Vector3 aabb_end = p_aabb.position + p_aabb.size;
	return end.x < p_aabb.position.x || begin.x > aabb_end.x || end.z < p_aabb.position.z || begin.z > aabb_end.z ||
			MAX(MAX(begin.y, end.y), MAX(height_1, height_2)) < p_aabb.position.y || MIN(MIN(begin.y, end.y), MIN(height_1, height_2)) > aabb_end.y;
}

template <bool with_skipping>
void GodotHeightMapShape3D::_cull(const AABB &p_local_aabb, const AABB &p_skip_aabb, QueryCallback p_callback, void *p_userdata, bool p_invert_backface_collision) const {
	if (heights.is_empty()) {
		return;
	}

	AABB local_aabb = p_local_aabb;
	local_aabb.position += local_origin;

	// Quantize the aabb, and adjust the start/end ranges.
	int aabb_min[3];
	int aabb_max[3];
	_get_cell(local_aabb.position, aabb_min[0], aabb_min[1], aabb_min[2]);
	_get_cell(local_aabb.position + local_aabb.size, aabb_max[0], aabb_max[1], aabb_max[2]);

	// Expand the min/max quantized values.
	// This is to catch the case where the input aabb falls between grid points.
	for (int i = 0; i < 3; ++i) {
		aabb_min[i]--;
		aabb_max[i]++;
	}

	int start_x = MAX(0, aabb_min[0]);
	int end_x = MIN(width - 1, aabb_max[0]);
	int start_z = MAX(0, aabb_min[2]);
	int end_z = MIN(depth - 1, aabb_max[2]);

	GodotFaceShape3D face;
	face.backface_collision = !p_invert_backface_collision;
	face.invert_backface_collision = p_invert_backface_collision;

	for (int z = start_z; z < end_z; z++) {
		for (int x = start_x; x < end_x; x++) {
			if constexpr (with_skipping) {
				if (_is_cell_outside(x, z, p_skip_aabb)) {
					continue;
				}
			}

			// First triangle.
			_get_point(x, z, face.vertex[0]);
			_get_point(x + 1, z, face.vertex[1]);
			_get_point(x, z + 1, face.vertex[2]);
			face.normal = Plane(face.vertex[0], face.vertex[1], face.vertex[2]).normal;
			if (p_callback(p_userdata, &face)) {
				return;
			}

			// Second triangle.
			face.vertex[0] = face.vertex[1];
			_get_point(x + 1, z + 1, face.vertex[1]);
			face.normal = Plane(face.vertex[0], face.vertex[1], face.vertex[2]).normal;
			if (p_callback(p_userdata, &face)) {
				return;
			}
		}
	}
}

void GodotHeightMapShape3D::cull(const AABB &p_local_aabb, QueryCallback p_callback, void *p_userdata, bool p_invert_backface_collision) const {
	_cull<false>(p_local_aabb, AABB(), p_callback, p_userdata, p_invert_backface_collision);
}

void GodotHeightMapShape3D::cull_with_skipping(const AABB &p_local_aabb, const AABB &p_skip_aabb, QueryCallback p_callback, void *p_userdata, bool p_invert_backface_collision) const {
	_cull<true>(p_local_aabb, p_skip_aabb, p_callback, p_userdata, p_invert_backface_collision);
}

Vector3 GodotHeightMapShape3D::get_moment_of_inertia(real_t p_mass) const {
	// use bad AABB approximation
	Vector3 extents = get_aabb().size * 0.5;

	return Vector3(
			(p_mass / 3.0) * (extents.y * extents.y + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.z * extents.z),
			(p_mass / 3.0) * (extents.x * extents.x + extents.y * extents.y));
}

void GodotHeightMapShape3D::_build_accelerator() {
	bounds_grid.clear();

	bounds_grid_width = width / BOUNDS_CHUNK_SIZE;
	bounds_grid_depth = depth / BOUNDS_CHUNK_SIZE;

	if (width % BOUNDS_CHUNK_SIZE > 0) {
		++bounds_grid_width; // In case terrain size isn't dividable by chunk size.
	}

	if (depth % BOUNDS_CHUNK_SIZE > 0) {
		++bounds_grid_depth;
	}

	uint32_t bound_grid_size = (uint32_t)(bounds_grid_width * bounds_grid_depth);

	if (bound_grid_size < 2) {
		// Grid is empty or just one chunk.
		return;
	}

	bounds_grid.resize(bound_grid_size);

	// Compute min and max height for all chunks.
	for (int cz = 0; cz < bounds_grid_depth; ++cz) {
		int z0 = cz * BOUNDS_CHUNK_SIZE;

		for (int cx = 0; cx < bounds_grid_width; ++cx) {
			int x0 = cx * BOUNDS_CHUNK_SIZE;

			Range r;

			r.min = _get_height(x0, z0);
			r.max = r.min;

			// Compute min and max height for this chunk.
			// We have to include one extra cell to account for neighbors.
			// Here is why:
			// Say we have a flat terrain, and a plateau that fits a chunk perfectly.
			//
			//   Left        Right
			// 0---0---0---1---1---1
			// |   |   |   |   |   |
			// 0---0---0---1---1---1
			// |   |   |   |   |   |
			// 0---0---0---1---1---1
			//           x
			//
			// If the AABB for the Left chunk did not share vertices with the Right,
			// then we would fail collision tests at x due to a gap.
			//
			int z_max = MIN(z0 + BOUNDS_CHUNK_SIZE + 1, depth);
			int x_max = MIN(x0 + BOUNDS_CHUNK_SIZE + 1, width);
			for (int z = z0; z < z_max; ++z) {
				for (int x = x0; x < x_max; ++x) {
					real_t height = _get_height(x, z);
					if (height < r.min) {
						r.min = height;
					} else if (height > r.max) {
						r.max = height;
					}
				}
			}

			bounds_grid[cx + cz * bounds_grid_width] = r;
		}
	}
}

void GodotHeightMapShape3D::_setup(const Vector<real_t> &p_heights, int p_width, int p_depth, real_t p_min_height, real_t p_max_height) {
	heights = p_heights;
	width = p_width;
	depth = p_depth;

	// Initialize aabb.
	AABB aabb_new;
	aabb_new.position = Vector3(0.0, p_min_height, 0.0);
	aabb_new.size = Vector3(p_width - 1, p_max_height - p_min_height, p_depth - 1);

	// Initialize origin as the aabb center.
	local_origin = aabb_new.position + 0.5 * aabb_new.size;
	local_origin.y = 0.0;

	aabb_new.position -= local_origin;

	_build_accelerator();

	configure(aabb_new);
}

void GodotHeightMapShape3D::set_data(const Variant &p_data) {
	ERR_FAIL_COND(p_data.get_type() != Variant::DICTIONARY);

	Dictionary d = p_data;
	ERR_FAIL_COND(!d.has("width"));
	ERR_FAIL_COND(!d.has("depth"));
	ERR_FAIL_COND(!d.has("heights"));

	int width_new = d["width"];
	int depth_new = d["depth"];

	ERR_FAIL_COND(width_new <= 0.0);
	ERR_FAIL_COND(depth_new <= 0.0);

	Variant heights_variant = d["heights"];
	Vector<real_t> heights_buffer;
#ifdef REAL_T_IS_DOUBLE
	if (heights_variant.get_type() == Variant::PACKED_FLOAT64_ARRAY) {
#else
	if (heights_variant.get_type() == Variant::PACKED_FLOAT32_ARRAY) {
#endif
		// Ready-to-use heights can be passed.
		heights_buffer = heights_variant;
	} else if (heights_variant.get_type() == Variant::OBJECT) {
		// If an image is passed, we have to convert it.
		// This would be expensive to do with a script, so it's nice to have it here.
		Ref<Image> image = heights_variant;
		ERR_FAIL_COND(image.is_null());
		ERR_FAIL_COND(image->get_format() != Image::FORMAT_RF);

		PackedByteArray im_data = image->get_data();
		heights_buffer.resize(image->get_width() * image->get_height());

		real_t *w = heights_buffer.ptrw();
		real_t *rp = (real_t *)im_data.ptr();
		for (int i = 0; i < heights_buffer.size(); ++i) {
			w[i] = rp[i];
		}
	} else {
#ifdef REAL_T_IS_DOUBLE
		ERR_FAIL_MSG("Expected PackedFloat64Array or float Image.");
#else
		ERR_FAIL_MSG("Expected PackedFloat32Array or float Image.");
#endif
	}

	// Compute min and max heights or use precomputed values.
	real_t min_height = 0.0;
	real_t max_height = 0.0;
	if (d.has("min_height") && d.has("max_height")) {
		min_height = d["min_height"];
		max_height = d["max_height"];
	} else {
		int heights_size = heights.size();
		for (int i = 0; i < heights_size; ++i) {
			real_t h = heights[i];
			if (h < min_height) {
				min_height = h;
			} else if (h > max_height) {
				max_height = h;
			}
		}
	}

	ERR_FAIL_COND(min_height > max_height);

	ERR_FAIL_COND(heights_buffer.size() != (width_new * depth_new));

	// If specified, min and max height will be used as precomputed values.
	_setup(heights_buffer, width_new, depth_new, min_height, max_height);
}

Variant GodotHeightMapShape3D::get_data() const {
	Dictionary d;
	d["width"] = width;
	d["depth"] = depth;

	const AABB &shape_aabb = get_aabb();
	d["min_height"] = shape_aabb.position.y;
	d["max_height"] = shape_aabb.position.y + shape_aabb.size.y;

	d["heights"] = heights;

	return d;
}

GodotHeightMapShape3D::GodotHeightMapShape3D() {
}
