/**************************************************************************/
/*  eq_filter.cpp                                                         */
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

#include "eq_filter.h"

#include "core/error/error_macros.h"
#include "core/math/math_funcs.h"
#include "core/math/simd_config.h"

#define POW2(v) ((v) * (v))

/* Helper */
static int solve_quadratic(double a, double b, double c, double *r1, double *r2) {
	//solves quadractic and returns number of roots

	double base = 2 * a;
	if (base == 0.0f) {
		return 0;
	}

	double squared = b * b - 4 * a * c;
	if (squared < 0.0) {
		return 0;
	}

	squared = Math::sqrt(squared);

	*r1 = (-b + squared) / base;
	*r2 = (-b - squared) / base;

	if (*r1 == *r2) {
		return 1;
	} else {
		return 2;
	}
}

EQ::BandProcess::BandProcess() {
	c1 = c2 = c3 = history.a1 = history.a2 = history.a3 = 0;
	history.b1 = history.b2 = history.b3 = 0;
}

void EQ::recalculate_band_coefficients() {
#define BAND_LOG(m_f) (Math::log((m_f)) / Math::log(2.))

	for (int i = 0; i < band.size(); i++) {
		double octave_size;

		double frq = band[i].freq;

		if (i == 0) {
			octave_size = BAND_LOG(band[1].freq) - BAND_LOG(frq);
		} else if (i == (band.size() - 1)) {
			octave_size = BAND_LOG(frq) - BAND_LOG(band[i - 1].freq);
		} else {
			double next = BAND_LOG(band[i + 1].freq) - BAND_LOG(frq);
			double prev = BAND_LOG(frq) - BAND_LOG(band[i - 1].freq);
			octave_size = (next + prev) / 2.0;
		}

		double frq_l = Math::round(frq / Math::pow(2.0, octave_size / 2.0));

		double side_gain2 = POW2(Math::SQRT12);
		double th = Math::TAU * frq / mix_rate;
		double th_l = Math::TAU * frq_l / mix_rate;

		double c2a = side_gain2 * POW2(Math::cos(th)) - 2.0 * side_gain2 * Math::cos(th_l) * Math::cos(th) + side_gain2 - POW2(Math::sin(th_l));

		double c2b = 2.0 * side_gain2 * POW2(Math::cos(th_l)) + side_gain2 * POW2(Math::cos(th)) - 2.0 * side_gain2 * Math::cos(th_l) * Math::cos(th) - side_gain2 + POW2(Math::sin(th_l));

		double c2c = 0.25 * side_gain2 * POW2(Math::cos(th)) - 0.5 * side_gain2 * Math::cos(th_l) * Math::cos(th) + 0.25 * side_gain2 - 0.25 * POW2(Math::sin(th_l));

		//printf("band %i, precoefs = %f,%f,%f\n",i,c2a,c2b,c2c);

		// Default initializing to silence compiler warning about potential uninitialized use.
		// Both variables are properly set in _solve_quadratic before use, or we continue if roots == 0.
		double r1 = 0, r2 = 0; //roots
		int roots = solve_quadratic(c2a, c2b, c2c, &r1, &r2);

		ERR_CONTINUE(roots == 0);

		band.write[i].c1 = 2.0 * ((0.5 - r1) / 2.0);
		band.write[i].c2 = 2.0 * r1;
		band.write[i].c3 = 2.0 * (0.5 + r1) * Math::cos(th);
		//printf("band %i, coefs = %f,%f,%f\n",i,(float)bands[i].c1,(float)bands[i].c2,(float)bands[i].c3);
	}
}

void EQ::set_preset_band_mode(Preset p_preset) {
	band.clear();

#define PUSH_BANDS(m_bands) \
	for (int i = 0; i < m_bands; i++) { \
		Band b; \
		b.freq = bands[i]; \
		b.c1 = b.c2 = b.c3 = 0; \
		band.push_back(b); \
	}

	switch (p_preset) {
		case PRESET_6_BANDS: {
			static const double bands[] = { 32, 100, 320, 1e3, 3200, 10e3 };
			PUSH_BANDS(6);

		} break;

		case PRESET_8_BANDS: {
			static const double bands[] = { 32, 72, 192, 512, 1200, 3000, 7500, 16e3 };

			PUSH_BANDS(8);
		} break;

		case PRESET_10_BANDS: {
			static const double bands[] = { 31.25, 62.5, 125, 250, 500, 1e3, 2e3, 4e3, 8e3, 16e3 };

			PUSH_BANDS(10);

		} break;

		case PRESET_21_BANDS: {
			static const double bands[] = { 22, 32, 44, 63, 90, 125, 175, 250, 350, 500, 700, 1e3, 1400, 2e3, 2800, 4e3, 5600, 8e3, 11e3, 16e3, 22e3 };
			PUSH_BANDS(21);

		} break;

		case PRESET_31_BANDS: {
			static const double bands[] = { 20, 25, 31.5, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800, 1e3, 1250, 1600, 2e3, 2500, 3150, 4e3, 5e3, 6300, 8e3, 10e3, 12500, 16e3, 20e3 };
			PUSH_BANDS(31);
		} break;
	};

	recalculate_band_coefficients();
}

int EQ::get_band_count() const {
	return band.size();
}

float EQ::get_band_frequency(int p_band) {
	ERR_FAIL_INDEX_V(p_band, band.size(), 0);
	return band[p_band].freq;
}

void EQ::set_bands(const Vector<float> &p_bands) {
	band.resize(p_bands.size());
	for (int i = 0; i < p_bands.size(); i++) {
		band.write[i].freq = p_bands[i];
	}

	recalculate_band_coefficients();
}

void EQ::set_mix_rate(float p_mix_rate) {
	mix_rate = p_mix_rate;
	recalculate_band_coefficients();
}

EQ::BandProcess EQ::get_band_processor(int p_band) const {
	EQ::BandProcess band_proc;

	ERR_FAIL_INDEX_V(p_band, band.size(), band_proc);

	band_proc.c1 = band[p_band].c1;
	band_proc.c2 = band[p_band].c2;
	band_proc.c3 = band[p_band].c3;

	return band_proc;
}

void EQ::process_bands(BandProcess *p_left, BandProcess *p_right, const float *p_gains, int p_band_count, const AudioFrame *p_src_frames, AudioFrame *p_dst_frames, int p_frame_count) {
#ifdef MATH_SSE2
	// Each vector has the left and right values of two bands.
	constexpr int MAX_VECTORS = 16;
	const int vector_count = (p_band_count + 1) / 2;
	if (p_band_count > 0 && vector_count <= MAX_VECTORS && p_frame_count > 0) {
		struct {
			__m128 c1, c2, c3, b2, b3, gain;
		} vectors[MAX_VECTORS];
		for (int i = 0; i < vector_count; i++) {
			const int j = i * 2;
			const BandProcess empty;
			const bool has_second = j + 1 < p_band_count;
			const BandProcess &l0 = p_left[j];
			const BandProcess &r0 = p_right[j];
			const BandProcess &l1 = has_second ? p_left[j + 1] : empty;
			const BandProcess &r1 = has_second ? p_right[j + 1] : empty;
			vectors[i].c1 = _mm_setr_ps(l0.c1, r0.c1, l1.c1, r1.c1);
			vectors[i].c2 = _mm_setr_ps(l0.c2, r0.c2, l1.c2, r1.c2);
			vectors[i].c3 = _mm_setr_ps(l0.c3, r0.c3, l1.c3, r1.c3);
			vectors[i].b2 = _mm_setr_ps(l0.history.b2, r0.history.b2, l1.history.b2, r1.history.b2);
			vectors[i].b3 = _mm_setr_ps(l0.history.b3, r0.history.b3, l1.history.b3, r1.history.b3);
			const float gain1 = has_second ? p_gains[j + 1] : 0.0f;
			vectors[i].gain = _mm_setr_ps(p_gains[j], p_gains[j], gain1, gain1);
		}
		// All bands had the same input.
		__m128 a2 = _mm_setr_ps(p_left[0].history.a2, p_right[0].history.a2, p_left[0].history.a2, p_right[0].history.a2);
		__m128 a3 = _mm_setr_ps(p_left[0].history.a3, p_right[0].history.a3, p_left[0].history.a3, p_right[0].history.a3);

		const int full_vector_count = p_band_count / 2;
		for (int i = 0; i < p_frame_count; i++) {
			__m128 src = _mm_loadl_pi(_mm_setzero_ps(), reinterpret_cast<const __m64 *>(p_src_frames[i].levels));
			src = _mm_movelh_ps(src, src);
			const __m128 a_difference = _mm_sub_ps(src, a3);
			a3 = a2;
			a2 = src;

			__m128 dst = _mm_setzero_ps();
			for (int j = 0; j < vector_count; j++) {
				const __m128 b1 = _mm_sub_ps(_mm_add_ps(_mm_mul_ps(vectors[j].c1, a_difference), _mm_mul_ps(vectors[j].c3, vectors[j].b2)), _mm_mul_ps(vectors[j].c2, vectors[j].b3));
				vectors[j].b3 = vectors[j].b2;
				vectors[j].b2 = b1;

				// Keep the order of the bands, so the result is always the same.
				const __m128 value = _mm_mul_ps(b1, vectors[j].gain);
				dst = _mm_add_ps(dst, value);
				if (j < full_vector_count) {
					dst = _mm_add_ps(dst, _mm_movehl_ps(value, value));
				}
			}
			_mm_storel_pi(reinterpret_cast<__m64 *>(p_dst_frames[i].levels), dst);
		}

		float last_a2[4], last_a3[4];
		_mm_storeu_ps(last_a2, a2);
		_mm_storeu_ps(last_a3, a3);
		for (int i = 0; i < p_band_count; i++) {
			float last_b2[4], last_b3[4];
			_mm_storeu_ps(last_b2, vectors[i / 2].b2);
			_mm_storeu_ps(last_b3, vectors[i / 2].b3);
			for (int j = 0; j < 2; j++) {
				BandProcess::History &history = j == 0 ? p_left[i].history : p_right[i].history;
				history.a1 = last_a2[j];
				history.a2 = last_a2[j];
				history.a3 = last_a3[j];
				history.b1 = last_b2[(i & 1) * 2 + j];
				history.b2 = history.b1;
				history.b3 = last_b3[(i & 1) * 2 + j];
			}
		}
		return;
	}
#endif

	for (int i = 0; i < p_frame_count; i++) {
		AudioFrame src = p_src_frames[i];
		AudioFrame dst = AudioFrame(0, 0);

		for (int j = 0; j < p_band_count; j++) {
			float l = src.left;
			float r = src.right;

			p_left[j].process_one(l);
			p_right[j].process_one(r);

			dst.left += l * p_gains[j];
			dst.right += r * p_gains[j];
		}

		p_dst_frames[i] = dst;
	}
}

EQ::EQ() {
	mix_rate = 44100;
}

EQ::~EQ() {
}
