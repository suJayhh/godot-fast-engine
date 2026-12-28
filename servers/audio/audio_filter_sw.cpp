/**************************************************************************/
/*  audio_filter_sw.cpp                                                   */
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

#include "audio_filter_sw.h"

#include "core/math/math_funcs.h"
#include "core/math/simd_config.h"

void AudioFilterSW::set_mode(Mode p_mode) {
	mode = p_mode;
}

void AudioFilterSW::set_cutoff(float p_cutoff) {
	cutoff = p_cutoff;
}

void AudioFilterSW::set_resonance(float p_resonance) {
	resonance = p_resonance;
}

void AudioFilterSW::set_gain(float p_gain) {
	gain = p_gain;
}

void AudioFilterSW::set_sampling_rate(float p_srate) {
	sampling_rate = p_srate;
}

void AudioFilterSW::prepare_coefficients(Coeffs *p_coeffs) {
	int sr_limit = (sampling_rate / 2) + 512;

	double final_cutoff = (cutoff > sr_limit) ? sr_limit : cutoff;
	if (final_cutoff < 1) {
		final_cutoff = 1; //don't allow less than this
	}

	double omega = Math::TAU * final_cutoff / sampling_rate;

	double sin_v = Math::sin(omega);
	double cos_v = Math::cos(omega);

	double Q = resonance;
	if (Q <= 0.0) {
		Q = 0.0001;
	}

	if (mode == BANDPASS) {
		Q *= 2.0;
	} else if (mode == PEAK) {
		Q *= 3.0;
	}

	double tmpgain = gain;

	if (tmpgain < 0.001) {
		tmpgain = 0.001;
	}

	if (stages > 1) {
		Q = (Q > 1.0 ? Math::pow(Q, 1.0 / stages) : Q);
		tmpgain = Math::pow(tmpgain, 1.0 / (stages + 1));
	}
	double alpha = sin_v / (2 * Q);

	double a0 = 1.0 + alpha;

	switch (mode) {
		case LOWPASS: {
			p_coeffs->b0 = (1.0 - cos_v) / 2.0;
			p_coeffs->b1 = 1.0 - cos_v;
			p_coeffs->b2 = (1.0 - cos_v) / 2.0;
			p_coeffs->a1 = -2.0 * cos_v;
			p_coeffs->a2 = 1.0 - alpha;
		} break;

		case HIGHPASS: {
			p_coeffs->b0 = (1.0 + cos_v) / 2.0;
			p_coeffs->b1 = -(1.0 + cos_v);
			p_coeffs->b2 = (1.0 + cos_v) / 2.0;
			p_coeffs->a1 = -2.0 * cos_v;
			p_coeffs->a2 = 1.0 - alpha;
		} break;

		case BANDPASS: {
			p_coeffs->b0 = alpha * std::sqrt(Q + 1);
			p_coeffs->b1 = 0.0;
			p_coeffs->b2 = -alpha * std::sqrt(Q + 1);
			p_coeffs->a1 = -2.0 * cos_v;
			p_coeffs->a2 = 1.0 - alpha;
		} break;

		case NOTCH: {
			p_coeffs->b0 = 1.0;
			p_coeffs->b1 = -2.0 * cos_v;
			p_coeffs->b2 = 1.0;
			p_coeffs->a1 = -2.0 * cos_v;
			p_coeffs->a2 = 1.0 - alpha;
		} break;
		case PEAK: {
			p_coeffs->b0 = (1.0 + alpha * tmpgain);
			p_coeffs->b1 = (-2.0 * cos_v);
			p_coeffs->b2 = (1.0 - alpha * tmpgain);
			p_coeffs->a1 = -2 * cos_v;
			p_coeffs->a2 = (1 - alpha / tmpgain);
		} break;
		case BANDLIMIT: {
			//this one is extra tricky
			double hicutoff = resonance;
			double centercutoff = (cutoff + resonance) / 2.0;
			double bandwidth = (Math::log(centercutoff) - Math::log(hicutoff)) / Math::log((double)2);
			omega = Math::TAU * centercutoff / sampling_rate;
			alpha = Math::sin(omega) * Math::sinh(Math::log((double)2) / 2 * bandwidth * omega / Math::sin(omega));
			a0 = 1 + alpha;

			p_coeffs->b0 = alpha;
			p_coeffs->b1 = 0;
			p_coeffs->b2 = -alpha;
			p_coeffs->a1 = -2 * Math::cos(omega);
			p_coeffs->a2 = 1 - alpha;

		} break;
		case LOWSHELF: {
			double tmpq = Math::sqrt(Q);
			if (tmpq <= 0) {
				tmpq = 0.001;
			}
			double beta = Math::sqrt(tmpgain) / tmpq;

			a0 = (tmpgain + 1.0) + (tmpgain - 1.0) * cos_v + beta * sin_v;
			p_coeffs->b0 = tmpgain * ((tmpgain + 1.0) - (tmpgain - 1.0) * cos_v + beta * sin_v);
			p_coeffs->b1 = 2.0 * tmpgain * ((tmpgain - 1.0) - (tmpgain + 1.0) * cos_v);
			p_coeffs->b2 = tmpgain * ((tmpgain + 1.0) - (tmpgain - 1.0) * cos_v - beta * sin_v);
			p_coeffs->a1 = -2.0 * ((tmpgain - 1.0) + (tmpgain + 1.0) * cos_v);
			p_coeffs->a2 = ((tmpgain + 1.0) + (tmpgain - 1.0) * cos_v - beta * sin_v);

		} break;
		case HIGHSHELF: {
			double tmpq = Math::sqrt(Q);
			if (tmpq <= 0) {
				tmpq = 0.001;
			}
			double beta = Math::sqrt(tmpgain) / tmpq;

			a0 = (tmpgain + 1.0) - (tmpgain - 1.0) * cos_v + beta * sin_v;
			p_coeffs->b0 = tmpgain * ((tmpgain + 1.0) + (tmpgain - 1.0) * cos_v + beta * sin_v);
			p_coeffs->b1 = -2.0 * tmpgain * ((tmpgain - 1.0) + (tmpgain + 1.0) * cos_v);
			p_coeffs->b2 = tmpgain * ((tmpgain + 1.0) + (tmpgain - 1.0) * cos_v - beta * sin_v);
			p_coeffs->a1 = 2.0 * ((tmpgain - 1.0) - (tmpgain + 1.0) * cos_v);
			p_coeffs->a2 = ((tmpgain + 1.0) - (tmpgain - 1.0) * cos_v - beta * sin_v);

		} break;
	}

	p_coeffs->b0 /= a0;
	p_coeffs->b1 /= a0;
	p_coeffs->b2 /= a0;
	p_coeffs->a1 /= 0.0 - a0;
	p_coeffs->a2 /= 0.0 - a0;
}

void AudioFilterSW::set_stages(int p_stages) {
	stages = p_stages;
}

/* Fourier transform kernel to obtain response */

float AudioFilterSW::get_response(float p_freq, Coeffs *p_coeffs) {
	float freq = p_freq / sampling_rate * Math::TAU;

	float cx = p_coeffs->b0, cy = 0.0;

	cx += std::cos(freq) * p_coeffs->b1;
	cy -= std::sin(freq) * p_coeffs->b1;
	cx += std::cos(2 * freq) * p_coeffs->b2;
	cy -= std::sin(2 * freq) * p_coeffs->b2;

	float H = cx * cx + cy * cy;
	cx = 1.0;
	cy = 0.0;

	cx -= std::cos(freq) * p_coeffs->a1;
	cy += std::sin(freq) * p_coeffs->a1;
	cx -= std::cos(2 * freq) * p_coeffs->a2;
	cy += std::sin(2 * freq) * p_coeffs->a2;

	H = H / (cx * cx + cy * cy);
	return H;
}

AudioFilterSW::Processor::Processor() {
	set_filter(nullptr);
}

void AudioFilterSW::Processor::set_filter(AudioFilterSW *p_filter, bool p_clear_history) {
	if (p_clear_history) {
		ha1 = ha2 = hb1 = hb2 = 0;
	}
	filter = p_filter;
}

void AudioFilterSW::Processor::update_coeffs(int p_interp_buffer_len) {
	if (!filter) {
		return;
	}

	if (p_interp_buffer_len) { //interpolate
		Coeffs new_coeffs;
		filter->prepare_coefficients(&new_coeffs);
		_interpolate_coeffs(new_coeffs, p_interp_buffer_len);
	} else {
		filter->prepare_coefficients(&coeffs);
	}
}

void AudioFilterSW::Processor::_interpolate_coeffs(const Coeffs &p_new_coeffs, int p_interp_buffer_len) {
	incr_coeffs.a1 = (p_new_coeffs.a1 - coeffs.a1) / p_interp_buffer_len;
	incr_coeffs.a2 = (p_new_coeffs.a2 - coeffs.a2) / p_interp_buffer_len;
	incr_coeffs.b0 = (p_new_coeffs.b0 - coeffs.b0) / p_interp_buffer_len;
	incr_coeffs.b1 = (p_new_coeffs.b1 - coeffs.b1) / p_interp_buffer_len;
	incr_coeffs.b2 = (p_new_coeffs.b2 - coeffs.b2) / p_interp_buffer_len;
}

void AudioFilterSW::Processor::update_stereo_coeffs(Processor &r_left, Processor &r_right, int p_interp_buffer_len) {
	ERR_FAIL_COND(!r_left.filter || r_left.filter != r_right.filter || p_interp_buffer_len <= 0);

	Coeffs new_coeffs;
	r_left.filter->prepare_coefficients(&new_coeffs);
	r_left._interpolate_coeffs(new_coeffs, p_interp_buffer_len);
	r_right._interpolate_coeffs(new_coeffs, p_interp_buffer_len);
}

template <bool INTERPOLATE>
void AudioFilterSW::Processor::process_stereo(Processor &r_left, Processor &r_right, AudioFrame *p_frames, int p_amount) {
#ifdef MATH_SSE2
#define LOAD_PAIR(m_member) _mm_setr_pd(r_left.m_member, r_right.m_member)
#define STORE_PAIR(m_member, m_value) \
	_mm_storel_pd(&r_left.m_member, m_value); \
	_mm_storeh_pd(&r_right.m_member, m_value);
#define STORE_HISTORY(m_member, m_value) \
	r_left.m_member = _mm_cvtsd_f64(m_value); \
	r_right.m_member = _mm_cvtsd_f64(_mm_unpackhi_pd(m_value, m_value));

	__m128d b0 = LOAD_PAIR(coeffs.b0);
	__m128d b1 = LOAD_PAIR(coeffs.b1);
	__m128d b2 = LOAD_PAIR(coeffs.b2);
	__m128d a1 = LOAD_PAIR(coeffs.a1);
	__m128d a2 = LOAD_PAIR(coeffs.a2);
	const __m128d incr_b0 = LOAD_PAIR(incr_coeffs.b0);
	const __m128d incr_b1 = LOAD_PAIR(incr_coeffs.b1);
	const __m128d incr_b2 = LOAD_PAIR(incr_coeffs.b2);
	const __m128d incr_a1 = LOAD_PAIR(incr_coeffs.a1);
	const __m128d incr_a2 = LOAD_PAIR(incr_coeffs.a2);
	// These have the precision of a `float`.
	__m128d ha1 = LOAD_PAIR(ha1);
	__m128d ha2 = LOAD_PAIR(ha2);
	__m128d hb1 = LOAD_PAIR(hb1);
	__m128d hb2 = LOAD_PAIR(hb2);

	for (int i = 0; i < p_amount; i++) {
		const __m128d sample = _mm_setr_pd(p_frames[i].left, p_frames[i].right);

		__m128d result = _mm_add_pd(_mm_mul_pd(sample, b0), _mm_mul_pd(hb1, b1));
		result = _mm_add_pd(result, _mm_mul_pd(hb2, b2));
		result = _mm_add_pd(result, _mm_mul_pd(ha1, a1));
		result = _mm_add_pd(result, _mm_mul_pd(ha2, a2));
		const __m128 result_single = _mm_cvtpd_ps(result);
		_mm_storel_pi(reinterpret_cast<__m64 *>(p_frames[i].levels), result_single);

		ha2 = ha1;
		hb2 = hb1;
		hb1 = sample;
		ha1 = _mm_cvtps_pd(result_single);

		if constexpr (INTERPOLATE) {
			b0 = _mm_add_pd(b0, incr_b0);
			b1 = _mm_add_pd(b1, incr_b1);
			b2 = _mm_add_pd(b2, incr_b2);
			a1 = _mm_add_pd(a1, incr_a1);
			a2 = _mm_add_pd(a2, incr_a2);
		}
	}

	if constexpr (INTERPOLATE) {
		STORE_PAIR(coeffs.b0, b0);
		STORE_PAIR(coeffs.b1, b1);
		STORE_PAIR(coeffs.b2, b2);
		STORE_PAIR(coeffs.a1, a1);
		STORE_PAIR(coeffs.a2, a2);
	}
	STORE_HISTORY(ha1, ha1);
	STORE_HISTORY(ha2, ha2);
	STORE_HISTORY(hb1, hb1);
	STORE_HISTORY(hb2, hb2);

#undef LOAD_PAIR
#undef STORE_PAIR
#undef STORE_HISTORY
#else
	for (int i = 0; i < p_amount; i++) {
		if constexpr (INTERPOLATE) {
			r_left.process_one_interp(p_frames[i].left);
			r_right.process_one_interp(p_frames[i].right);
		} else {
			r_left.process_one(p_frames[i].left);
			r_right.process_one(p_frames[i].right);
		}
	}
#endif
}

template void AudioFilterSW::Processor::process_stereo<false>(Processor &r_left, Processor &r_right, AudioFrame *p_frames, int p_amount);
template void AudioFilterSW::Processor::process_stereo<true>(Processor &r_left, Processor &r_right, AudioFrame *p_frames, int p_amount);

void AudioFilterSW::Processor::process(float *p_samples, int p_amount, int p_stride, bool p_interpolate) {
	if (!filter) {
		return;
	}

	if (p_interpolate) {
		for (int i = 0; i < p_amount; i++) {
			process_one_interp(*p_samples);
			p_samples += p_stride;
		}
	} else {
		for (int i = 0; i < p_amount; i++) {
			process_one(*p_samples);
			p_samples += p_stride;
		}
	}
}
