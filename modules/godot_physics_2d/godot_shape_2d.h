/**************************************************************************/
/*  godot_shape_2d.h                                                      */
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
#include "servers/physics_2d/physics_server_2d.h"

class GodotShape2D;

class GodotShapeOwner2D {
public:
	virtual void _shape_changed() = 0;
	virtual void remove_shape(GodotShape2D *p_shape) = 0;

	virtual ~GodotShapeOwner2D() {}
};

class GodotShape2D {
	RID self;
	Rect2 aabb;
	bool configured = false;
	real_t custom_bias = 0.0;

	HashMap<GodotShapeOwner2D *, int> owners;

protected:
	const double segment_is_valid_support_threshold = 0.99998;
	const double segment_is_valid_support_threshold_lower =
			Math::sqrt(1.0 - segment_is_valid_support_threshold * segment_is_valid_support_threshold);

	void configure(const Rect2 &p_aabb);

public:
	_FORCE_INLINE_ void set_self(const RID &p_self) { self = p_self; }
	_FORCE_INLINE_ RID get_self() const { return self; }

	virtual PhysicsServer2D::ShapeType get_type() const = 0;

	_FORCE_INLINE_ Rect2 get_aabb() const { return aabb; }
	_FORCE_INLINE_ bool is_configured() const { return configured; }

	virtual bool allows_one_way_collision() const { return true; }

	virtual bool is_concave() const { return false; }

	virtual bool contains_point(const Vector2 &p_point) const = 0;

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const = 0;
	virtual void project_range_castv(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const = 0;
	virtual Vector2 get_support(const Vector2 &p_normal) const;
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const = 0;

	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const = 0;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const = 0;
	virtual void set_data(const Variant &p_data) = 0;
	virtual Variant get_data() const = 0;

	_FORCE_INLINE_ void set_custom_bias(real_t p_bias) { custom_bias = p_bias; }
	_FORCE_INLINE_ real_t get_custom_bias() const { return custom_bias; }

	void add_owner(GodotShapeOwner2D *p_owner);
	void remove_owner(GodotShapeOwner2D *p_owner);
	bool is_owner(GodotShapeOwner2D *p_owner) const;
	const HashMap<GodotShapeOwner2D *, int> &get_owners() const;

	_FORCE_INLINE_ void get_supports_transformed_cast(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_xform, Vector2 *r_supports, int &r_amount) const {
		get_supports(p_xform.basis_xform_inv(p_normal).normalized(), r_supports, r_amount);
		for (int i = 0; i < r_amount; i++) {
			r_supports[i] = p_xform.xform(r_supports[i]);
		}

		if (r_amount == 1) {
			if (Math::abs(p_normal.dot(p_cast.normalized())) < segment_is_valid_support_threshold_lower) {
				//make line because they are parallel
				r_amount = 2;
				r_supports[1] = r_supports[0] + p_cast;
			} else if (p_cast.dot(p_normal) > 0) {
				//normal points towards cast, add cast
				r_supports[0] += p_cast;
			}

		} else {
			if (Math::abs(p_normal.dot(p_cast.normalized())) < segment_is_valid_support_threshold_lower) {
				//optimize line and make it larger because they are parallel
				if ((r_supports[1] - r_supports[0]).dot(p_cast) > 0) {
					//larger towards 1
					r_supports[1] += p_cast;
				} else {
					//larger towards 0
					r_supports[0] += p_cast;
				}
			} else if (p_cast.dot(p_normal) > 0) {
				//normal points towards cast, add cast
				r_supports[0] += p_cast;
				r_supports[1] += p_cast;
			}
		}
	}
	GodotShape2D() {}
	virtual ~GodotShape2D();
};

#ifdef MATH_SSE2
struct Vector2x4 {
	__m128 x, y;

	Vector2x4() = default;
	_FORCE_INLINE_ Vector2x4(__m128 p_x, __m128 p_y) :
			x(p_x), y(p_y) {}
	_FORCE_INLINE_ explicit Vector2x4(const Vector2 &p_vector) :
			x(_mm_set1_ps(p_vector.x)), y(_mm_set1_ps(p_vector.y)) {}

	_FORCE_INLINE_ __m128 dot(const Vector2x4 &p_with) const {
		return _mm_add_ps(_mm_mul_ps(x, p_with.x), _mm_mul_ps(y, p_with.y));
	}

	// Same as `Vector2::normalized()` for each of them.
	_FORCE_INLINE_ Vector2x4 normalized() const {
		const __m128 length_squared = dot(*this);
		// All elements must be finite, which is the case if the squared length is, and it can't be zero.
		const __m128 valid = _mm_and_ps(_mm_cmpgt_ps(length_squared, _mm_setzero_ps()), _mm_cmple_ps(length_squared, _mm_set1_ps(3.402823466e+38f)));
		if (unlikely(_mm_movemask_ps(valid) != 0xF)) {
			float x4[4], y4[4];
			_mm_storeu_ps(x4, x);
			_mm_storeu_ps(y4, y);
			for (int i = 0; i < 4; i++) {
				const Vector2 vector = Vector2(x4[i], y4[i]).normalized();
				x4[i] = vector.x;
				y4[i] = vector.y;
			}
			return Vector2x4(_mm_loadu_ps(x4), _mm_loadu_ps(y4));
		}
		const __m128 length = _mm_sqrt_ps(length_squared);
		return Vector2x4(_mm_div_ps(x, length), _mm_div_ps(y, length));
	}
};

struct Transform2Dx4 {
	__m128 xx, xy, yx, yy;
	__m128 origin_x, origin_y;

	_FORCE_INLINE_ Vector2x4 basis_xform(const Vector2x4 &p_vectors) const {
		return Vector2x4(_mm_add_ps(_mm_mul_ps(xx, p_vectors.x), _mm_mul_ps(yx, p_vectors.y)), _mm_add_ps(_mm_mul_ps(xy, p_vectors.x), _mm_mul_ps(yy, p_vectors.y)));
	}

	_FORCE_INLINE_ Vector2x4 basis_xform_inv(const Vector2x4 &p_vectors) const {
		return Vector2x4(_mm_add_ps(_mm_mul_ps(xx, p_vectors.x), _mm_mul_ps(xy, p_vectors.y)), _mm_add_ps(_mm_mul_ps(yx, p_vectors.x), _mm_mul_ps(yy, p_vectors.y)));
	}

	_FORCE_INLINE_ Vector2x4 xform(const Vector2x4 &p_vectors) const {
		const Vector2x4 vectors = basis_xform(p_vectors);
		return Vector2x4(_mm_add_ps(vectors.x, origin_x), _mm_add_ps(vectors.y, origin_y));
	}

	_FORCE_INLINE_ explicit Transform2Dx4(const Transform2D &p_transform) :
			xx(_mm_set1_ps(p_transform.columns[0].x)), xy(_mm_set1_ps(p_transform.columns[0].y)), yx(_mm_set1_ps(p_transform.columns[1].x)), yy(_mm_set1_ps(p_transform.columns[1].y)), origin_x(_mm_set1_ps(p_transform.columns[2].x)), origin_y(_mm_set1_ps(p_transform.columns[2].y)) {}
};

// The smallest and largest one of the four values.
_FORCE_INLINE_ void _get_range(__m128 p_min, __m128 p_max, real_t &r_min, real_t &r_max) {
	p_min = _mm_min_ps(p_min, _mm_movehl_ps(p_min, p_min));
	p_max = _mm_max_ps(p_max, _mm_movehl_ps(p_max, p_max));
	r_min = _mm_cvtss_f32(_mm_min_ss(p_min, _mm_shuffle_ps(p_min, p_min, _MM_SHUFFLE(1, 1, 1, 1))));
	r_max = _mm_cvtss_f32(_mm_max_ss(p_max, _mm_shuffle_ps(p_max, p_max, _MM_SHUFFLE(1, 1, 1, 1))));
}

// Projects each of the points onto all axes.
_FORCE_INLINE_ void _project_points_x4(const Vector2x4 &p_axes, const Vector2x4 &p_points, __m128 &r_min, __m128 &r_max) {
	const __m128 d0 = p_axes.dot(Vector2x4(_mm_shuffle_ps(p_points.x, p_points.x, _MM_SHUFFLE(0, 0, 0, 0)), _mm_shuffle_ps(p_points.y, p_points.y, _MM_SHUFFLE(0, 0, 0, 0))));
	const __m128 d1 = p_axes.dot(Vector2x4(_mm_shuffle_ps(p_points.x, p_points.x, _MM_SHUFFLE(1, 1, 1, 1)), _mm_shuffle_ps(p_points.y, p_points.y, _MM_SHUFFLE(1, 1, 1, 1))));
	const __m128 d2 = p_axes.dot(Vector2x4(_mm_shuffle_ps(p_points.x, p_points.x, _MM_SHUFFLE(2, 2, 2, 2)), _mm_shuffle_ps(p_points.y, p_points.y, _MM_SHUFFLE(2, 2, 2, 2))));
	const __m128 d3 = p_axes.dot(Vector2x4(_mm_shuffle_ps(p_points.x, p_points.x, _MM_SHUFFLE(3, 3, 3, 3)), _mm_shuffle_ps(p_points.y, p_points.y, _MM_SHUFFLE(3, 3, 3, 3))));
	r_min = _mm_min_ps(_mm_min_ps(d0, d1), _mm_min_ps(d2, d3));
	r_max = _mm_max_ps(_mm_max_ps(d0, d1), _mm_max_ps(d2, d3));
}

// Projects the shape onto four axes at once, with the same results as `project_range()` and `project_range_cast()`.
#define PROJECT_RANGE_X4_CAST \
	_FORCE_INLINE_ void project_range_cast_x4(const Vector2 &p_cast, const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const { \
		__m128 min_b, max_b; \
		Transform2D transform_b = p_transform; \
		transform_b.columns[2] += p_cast; \
		project_range_x4(p_axes, p_transform, r_min, r_max); \
		project_range_x4(p_axes, transform_b, min_b, max_b); \
		r_min = _mm_min_ps(r_min, min_b); \
		r_max = _mm_max_ps(r_max, max_b); \
	}
#endif

//let the optimizer do the magic
#define DEFAULT_PROJECT_RANGE_CAST \
	virtual void project_range_castv(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { \
		project_range_cast(p_cast, p_normal, p_transform, r_min, r_max); \
	} \
	_FORCE_INLINE_ void project_range_cast(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const { \
		real_t mina, maxa; \
		real_t minb, maxb; \
		Transform2D ofsb = p_transform; \
		ofsb.columns[2] += p_cast; \
		project_range(p_normal, p_transform, mina, maxa); \
		project_range(p_normal, ofsb, minb, maxb); \
		r_min = MIN(mina, minb); \
		r_max = MAX(maxa, maxb); \
	}

class GodotWorldBoundaryShape2D : public GodotShape2D {
	Vector2 normal;
	real_t d = 0.0;

public:
	_FORCE_INLINE_ Vector2 get_normal() const { return normal; }
	_FORCE_INLINE_ real_t get_d() const { return d; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_WORLD_BOUNDARY; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		//real large
		r_min = -1e10;
		r_max = 1e10;
	}

	virtual void project_range_castv(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override {
		project_range_cast(p_cast, p_normal, p_transform, r_min, r_max);
	}

	_FORCE_INLINE_ void project_range_cast(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		//real large
		r_min = -1e10;
		r_max = 1e10;
	}
};

class GodotSeparationRayShape2D : public GodotShape2D {
	real_t length = 0.0;
	bool slide_on_slope = false;

public:
	_FORCE_INLINE_ real_t get_length() const { return length; }
	_FORCE_INLINE_ bool get_slide_on_slope() const { return slide_on_slope; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_SEPARATION_RAY; }

	virtual bool allows_one_way_collision() const override { return false; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		//real large
		r_max = p_normal.dot(p_transform.get_origin());
		r_min = p_normal.dot(p_transform.xform(Vector2(0, length)));
		if (r_max < r_min) {
			SWAP(r_max, r_min);
		}
	}

	DEFAULT_PROJECT_RANGE_CAST

	_FORCE_INLINE_ GodotSeparationRayShape2D() {}
	_FORCE_INLINE_ GodotSeparationRayShape2D(real_t p_length) { length = p_length; }
};

class GodotSegmentShape2D : public GodotShape2D {
	Vector2 a;
	Vector2 b;
	Vector2 n;

public:
	_FORCE_INLINE_ const Vector2 &get_a() const { return a; }
	_FORCE_INLINE_ const Vector2 &get_b() const { return b; }
	_FORCE_INLINE_ const Vector2 &get_normal() const { return n; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_SEGMENT; }

	// Not normalized.
	_FORCE_INLINE_ Vector2 get_xformed_normal(const Transform2D &p_xform) const {
		return (p_xform.xform(b) - p_xform.xform(a)).orthogonal();
	}
	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

#ifdef MATH_SSE2
	_FORCE_INLINE_ void project_range_x4(const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		const __m128 da = p_axes.dot(Vector2x4(p_transform.xform(a)));
		const __m128 db = p_axes.dot(Vector2x4(p_transform.xform(b)));
		r_min = _mm_min_ps(da, db);
		r_max = _mm_max_ps(da, db);
	}
	PROJECT_RANGE_X4_CAST
#endif

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		//real large
		r_max = p_normal.dot(p_transform.xform(a));
		r_min = p_normal.dot(p_transform.xform(b));
		if (r_max < r_min) {
			SWAP(r_max, r_min);
		}
	}

	DEFAULT_PROJECT_RANGE_CAST

	_FORCE_INLINE_ GodotSegmentShape2D() {}
	_FORCE_INLINE_ GodotSegmentShape2D(const Vector2 &p_a, const Vector2 &p_b, const Vector2 &p_n) {
		a = p_a;
		b = p_b;
		n = p_n;
	}
};

class GodotCircleShape2D : public GodotShape2D {
	real_t radius;

public:
	_FORCE_INLINE_ const real_t &get_radius() const { return radius; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_CIRCLE; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

#ifdef MATH_SSE2
	_FORCE_INLINE_ void project_range_x4(const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		const __m128 d = p_axes.dot(Vector2x4(p_transform.get_origin()));
		const Vector2x4 local_axes = Transform2Dx4(p_transform).basis_xform_inv(p_axes);
		const __m128 extent = _mm_mul_ps(_mm_set1_ps(radius), _mm_sqrt_ps(local_axes.dot(local_axes)));
		r_min = _mm_sub_ps(d, extent);
		r_max = _mm_add_ps(d, extent);
	}
	PROJECT_RANGE_X4_CAST
#endif

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		//real large
		real_t d = p_normal.dot(p_transform.get_origin());

		// figure out scale at point
		Vector2 local_normal = p_transform.basis_xform_inv(p_normal);
		real_t scale = local_normal.length();

		r_min = d - (radius)*scale;
		r_max = d + (radius)*scale;
	}

	DEFAULT_PROJECT_RANGE_CAST
};

class GodotRectangleShape2D : public GodotShape2D {
	Vector2 half_extents;

public:
	_FORCE_INLINE_ const Vector2 &get_half_extents() const { return half_extents; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_RECTANGLE; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

#ifdef MATH_SSE2
	_FORCE_INLINE_ Vector2x4 get_corners_x4() const {
		return Vector2x4(_mm_setr_ps(-half_extents.x, half_extents.x, -half_extents.x, half_extents.x), _mm_setr_ps(-half_extents.y, -half_extents.y, half_extents.y, half_extents.y));
	}

	_FORCE_INLINE_ void project_range_x4(const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		_project_points_x4(p_axes, Transform2Dx4(p_transform).xform(get_corners_x4()), r_min, r_max);
	}
	PROJECT_RANGE_X4_CAST
#endif

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
#ifdef MATH_SSE2
		const __m128 d4 = Vector2x4(p_normal).dot(Transform2Dx4(p_transform).xform(get_corners_x4()));
		_get_range(d4, d4, r_min, r_max);
#else
		// no matter the angle, the box is mirrored anyway
		r_max = -1e20;
		r_min = 1e20;
		for (int i = 0; i < 4; i++) {
			real_t d = p_normal.dot(p_transform.xform(Vector2(((i & 1) * 2 - 1) * half_extents.x, ((i >> 1) * 2 - 1) * half_extents.y)));

			if (d > r_max) {
				r_max = d;
			}
			if (d < r_min) {
				r_min = d;
			}
		}
#endif
	}

	// Not normalized.
	_FORCE_INLINE_ Vector2 get_circle_axis(const Transform2D &p_xform, const Transform2D &p_xform_inv, const Vector2 &p_circle) const {
		Vector2 local_v = p_xform_inv.xform(p_circle);

		Vector2 he(
				(local_v.x < 0) ? -half_extents.x : half_extents.x,
				(local_v.y < 0) ? -half_extents.y : half_extents.y);

		return p_xform.xform(he) - p_circle;
	}

	// Not normalized.
	_FORCE_INLINE_ Vector2 get_box_axis(const Transform2D &p_xform, const Transform2D &p_xform_inv, const GodotRectangleShape2D *p_B, const Transform2D &p_B_xform, const Transform2D &p_B_xform_inv) const {
		Vector2 a, b;

		{
			Vector2 local_v = p_xform_inv.xform(p_B_xform.get_origin());

			Vector2 he(
					(local_v.x < 0) ? -half_extents.x : half_extents.x,
					(local_v.y < 0) ? -half_extents.y : half_extents.y);

			a = p_xform.xform(he);
		}
		{
			Vector2 local_v = p_B_xform_inv.xform(p_xform.get_origin());

			Vector2 he(
					(local_v.x < 0) ? -p_B->half_extents.x : p_B->half_extents.x,
					(local_v.y < 0) ? -p_B->half_extents.y : p_B->half_extents.y);

			b = p_B_xform.xform(he);
		}

		return a - b;
	}

	DEFAULT_PROJECT_RANGE_CAST
};

class GodotCapsuleShape2D : public GodotShape2D {
	real_t radius = 0.0;
	real_t height = 0.0;

public:
	_FORCE_INLINE_ const real_t &get_radius() const { return radius; }
	_FORCE_INLINE_ const real_t &get_height() const { return height; }

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_CAPSULE; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

#ifdef MATH_SSE2
	// The projection of the support points, without the origin.
	_FORCE_INLINE_ Vector2x4 get_support_x4(const Vector2x4 &p_axes, const Transform2D &p_transform) const {
		const Transform2Dx4 transform(p_transform);
		Vector2x4 n = transform.basis_xform_inv(p_axes).normalized();
		const real_t h = height * 0.5 - radius;

		n.x = _mm_mul_ps(n.x, _mm_set1_ps(radius));
		n.y = _mm_mul_ps(n.y, _mm_set1_ps(radius));
		// Subtract it if the element isn't positive.
		n.y = _mm_add_ps(n.y, _mm_xor_ps(_mm_set1_ps(h), _mm_andnot_ps(_mm_cmpgt_ps(n.y, _mm_setzero_ps()), _mm_set1_ps(-0.0f))));
		return transform.basis_xform(n);
	}

	_FORCE_INLINE_ static void project_support_x4(const Vector2x4 &p_axes, const Vector2x4 &p_support, const Vector2 &p_origin, __m128 &r_min, __m128 &r_max) {
		const Vector2x4 origin(p_origin);
		const __m128 da = p_axes.dot(Vector2x4(_mm_add_ps(origin.x, p_support.x), _mm_add_ps(origin.y, p_support.y)));
		const __m128 db = p_axes.dot(Vector2x4(_mm_sub_ps(origin.x, p_support.x), _mm_sub_ps(origin.y, p_support.y)));
		r_min = _mm_min_ps(da, db);
		r_max = _mm_max_ps(da, db);
	}

	_FORCE_INLINE_ void project_range_x4(const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		project_support_x4(p_axes, get_support_x4(p_axes, p_transform), p_transform.columns[2], r_min, r_max);
	}

	_FORCE_INLINE_ void project_range_cast_x4(const Vector2 &p_cast, const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		const Vector2x4 support = get_support_x4(p_axes, p_transform);
		__m128 min_b, max_b;
		project_support_x4(p_axes, support, p_transform.columns[2], r_min, r_max);
		project_support_x4(p_axes, support, p_transform.columns[2] + p_cast, min_b, max_b);
		r_min = _mm_min_ps(r_min, min_b);
		r_max = _mm_max_ps(r_max, max_b);
	}
#endif

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		// no matter the angle, the box is mirrored anyway
		Vector2 n = p_transform.basis_xform_inv(p_normal).normalized();
		real_t h = height * 0.5 - radius;

		n *= radius;
		n.y += (n.y > 0) ? h : -h;

		r_max = p_normal.dot(p_transform.xform(n));
		r_min = p_normal.dot(p_transform.xform(-n));

		if (r_max < r_min) {
			SWAP(r_max, r_min);
		}

		//ERR_FAIL_COND( r_max < r_min );
	}

	virtual void project_range_castv(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override {
		project_range_cast(p_cast, p_normal, p_transform, r_min, r_max);
	}
	_FORCE_INLINE_ void project_range_cast(const Vector2 &p_cast, const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		// Same as projecting it at both ends, but the support point is the same for both.
		Vector2 n = p_transform.basis_xform_inv(p_normal).normalized();
		real_t h = height * 0.5 - radius;

		n *= radius;
		n.y += (n.y > 0) ? h : -h;
		n = p_transform.basis_xform(n);

		const Vector2 origin_b = p_transform.columns[2] + p_cast;
		const real_t a0 = p_normal.dot(n + p_transform.columns[2]);
		const real_t a1 = p_normal.dot(-n + p_transform.columns[2]);
		const real_t b0 = p_normal.dot(n + origin_b);
		const real_t b1 = p_normal.dot(-n + origin_b);

		r_min = MIN(MIN(a0, a1), MIN(b0, b1));
		r_max = MAX(MAX(a0, a1), MAX(b0, b1));
	}
};

class GodotConvexPolygonShape2D : public GodotShape2D {
	struct Point {
		Vector2 pos;
		Vector2 normal; //normal to next segment
	};

	Point *points = nullptr;
	int point_count = 0;

public:
	_FORCE_INLINE_ int get_point_count() const { return point_count; }
	_FORCE_INLINE_ const Vector2 &get_point(int p_idx) const { return points[p_idx].pos; }
	_FORCE_INLINE_ const Vector2 &get_segment_normal(int p_idx) const { return points[p_idx].normal; }
	// Not normalized.
	_FORCE_INLINE_ Vector2 get_xformed_segment_normal(const Transform2D &p_xform, int p_idx) const {
		Vector2 a = points[p_idx].pos;
		p_idx++;
		Vector2 b = points[p_idx == point_count ? 0 : p_idx].pos;
		return (p_xform.xform(b) - p_xform.xform(a)).orthogonal();
	}

	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_CONVEX_POLYGON; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override { project_range(p_normal, p_transform, r_min, r_max); }
	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;
	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override;

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

#ifdef MATH_SSE2
	_FORCE_INLINE_ Vector2x4 get_points_x4(int p_from) const {
		const __m128 p01 = _mm_loadh_pi(_mm_loadl_pi(_mm_setzero_ps(), (const __m64 *)&points[p_from].pos), (const __m64 *)&points[p_from + 1].pos);
		const __m128 p23 = _mm_loadh_pi(_mm_loadl_pi(_mm_setzero_ps(), (const __m64 *)&points[p_from + 2].pos), (const __m64 *)&points[p_from + 3].pos);
		return Vector2x4(_mm_shuffle_ps(p01, p23, _MM_SHUFFLE(2, 0, 2, 0)), _mm_shuffle_ps(p01, p23, _MM_SHUFFLE(3, 1, 3, 1)));
	}

	_FORCE_INLINE_ void project_range_x4(const Vector2x4 &p_axes, const Transform2D &p_transform, __m128 &r_min, __m128 &r_max) const {
		if (!points || point_count <= 0) {
			r_min = r_max = _mm_setzero_ps();
			return;
		}

		int i = 1;
		if (point_count >= 4) {
			const Transform2Dx4 transform(p_transform);
			_project_points_x4(p_axes, transform.xform(get_points_x4(0)), r_min, r_max);
			for (i = 4; i + 4 <= point_count; i += 4) {
				__m128 min4, max4;
				_project_points_x4(p_axes, transform.xform(get_points_x4(i)), min4, max4);
				r_min = _mm_min_ps(r_min, min4);
				r_max = _mm_max_ps(r_max, max4);
			}
		} else {
			r_min = r_max = p_axes.dot(Vector2x4(p_transform.xform(points[0].pos)));
		}
		for (; i < point_count; i++) {
			const __m128 d = p_axes.dot(Vector2x4(p_transform.xform(points[i].pos)));
			r_min = _mm_min_ps(r_min, d);
			r_max = _mm_max_ps(r_max, d);
		}
	}
	PROJECT_RANGE_X4_CAST
#endif

	_FORCE_INLINE_ void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		if (!points || point_count <= 0) {
			r_min = r_max = 0;
			return;
		}

		int i = 1;
#ifdef MATH_SSE2
		if (point_count >= 4) {
			const Vector2x4 normal(p_normal);
			const Transform2Dx4 transform(p_transform);
			__m128 min4 = _mm_setzero_ps();
			__m128 max4 = _mm_setzero_ps();
			for (i = 0; i + 4 <= point_count; i += 4) {
				const __m128 d4 = normal.dot(transform.xform(get_points_x4(i)));
				min4 = i == 0 ? d4 : _mm_min_ps(d4, min4);
				max4 = i == 0 ? d4 : _mm_max_ps(d4, max4);
			}
			_get_range(min4, max4, r_min, r_max);
		} else
#endif
		{
			r_min = r_max = p_normal.dot(p_transform.xform(points[0].pos));
		}
		for (; i < point_count; i++) {
			real_t d = p_normal.dot(p_transform.xform(points[i].pos));
			if (d > r_max) {
				r_max = d;
			}
			if (d < r_min) {
				r_min = d;
			}
		}
	}

	DEFAULT_PROJECT_RANGE_CAST

	GodotConvexPolygonShape2D() {}
	~GodotConvexPolygonShape2D();
};

class GodotConcaveShape2D : public GodotShape2D {
public:
	virtual bool is_concave() const override { return true; }

	// Returns true to stop the query.
	typedef bool (*QueryCallback)(void *p_userdata, GodotShape2D *p_convex);

	virtual void cull(const Rect2 &p_local_aabb, QueryCallback p_callback, void *p_userdata) const = 0;
};

class GodotConcavePolygonShape2D : public GodotConcaveShape2D {
	struct Segment {
		int points[2] = {};
	};

	Vector<Segment> segments;
	Vector<Point2> points;

	struct BVH {
		Rect2 aabb;
		int left = 0, right = 0;
	};

	Vector<BVH> bvh;
	int bvh_depth = 0;

	struct BVH_CompareX {
		_FORCE_INLINE_ bool operator()(const BVH &a, const BVH &b) const {
			return (a.aabb.position.x + a.aabb.size.x * 0.5) < (b.aabb.position.x + b.aabb.size.x * 0.5);
		}
	};

	struct BVH_CompareY {
		_FORCE_INLINE_ bool operator()(const BVH &a, const BVH &b) const {
			return (a.aabb.position.y + a.aabb.size.y * 0.5) < (b.aabb.position.y + b.aabb.size.y * 0.5);
		}
	};

	int _generate_bvh(BVH *p_bvh, int p_len, int p_depth);

public:
	virtual PhysicsServer2D::ShapeType get_type() const override { return PhysicsServer2D::SHAPE_CONCAVE_POLYGON; }

	virtual void project_rangev(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const override {
		r_min = 0;
		r_max = 0;
		ERR_FAIL_MSG("Unsupported call to project_rangev in GodotConcavePolygonShape2D");
	}

	void project_range(const Vector2 &p_normal, const Transform2D &p_transform, real_t &r_min, real_t &r_max) const {
		r_min = 0;
		r_max = 0;
		ERR_FAIL_MSG("Unsupported call to project_range in GodotConcavePolygonShape2D");
	}

	virtual void get_supports(const Vector2 &p_normal, Vector2 *r_supports, int &r_amount) const override;

	virtual bool contains_point(const Vector2 &p_point) const override;
	virtual bool intersect_segment(const Vector2 &p_begin, const Vector2 &p_end, Vector2 &r_point, Vector2 &r_normal) const override;

	virtual real_t get_moment_of_inertia(real_t p_mass, const Size2 &p_scale) const override { return 0; }

	virtual void set_data(const Variant &p_data) override;
	virtual Variant get_data() const override;

	virtual void cull(const Rect2 &p_local_aabb, QueryCallback p_callback, void *p_userdata) const override;

	DEFAULT_PROJECT_RANGE_CAST
};

#undef DEFAULT_PROJECT_RANGE_CAST
#undef PROJECT_RANGE_X4_CAST
