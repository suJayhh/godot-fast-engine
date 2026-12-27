/**************************************************************************/
/*  renderer_scene_occlusion_cull.cpp                                     */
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

#include "renderer_scene_occlusion_cull.h"

#include "core/config/engine.h"
#include "core/math/simd_config.h"
#include "servers/rendering/rendering_server.h"

RendererSceneOcclusionCull *RendererSceneOcclusionCull::singleton = nullptr;

bool RendererSceneOcclusionCull::HZBuffer::occlusion_jitter_enabled = false;

void RendererSceneOcclusionCull::HZBuffer::clear() {
	if (sizes.is_empty()) {
		return; // Already cleared
	}

	data.clear();
	sizes.clear();
	mips.clear();

	debug_data.clear();
	if (debug_image.is_valid()) {
		debug_image.unref();
	}

	ERR_FAIL_NULL(RenderingServer::get_singleton());
	RS::get_singleton()->free_rid(debug_texture);
}

void RendererSceneOcclusionCull::HZBuffer::resize(const Size2i &p_size) {
	occlusion_buffer_size = p_size;

	if (p_size == Size2i()) {
		clear();
		return;
	}

	if (!sizes.is_empty() && p_size == sizes[0]) {
		return; // Size didn't change
	}

	int mip_count = 0;
	int data_size = 0;
	int w = p_size.x;
	int h = p_size.y;

	while (true) {
		data_size += h * w;

		w = MAX(1, w >> 1);
		h = MAX(1, h >> 1);

		mip_count++;

		if (w == 1U && h == 1U) {
			data_size += 1U;
			mip_count++;
			break;
		}
	}

	data.resize(data_size);
	mips.resize(mip_count);
	sizes.resize(mip_count);

	w = p_size.x;
	h = p_size.y;
	float *ptr = data.ptr();

	for (int i = 0; i < mip_count; i++) {
		sizes[i] = Size2i(w, h);
		mips[i] = ptr;

		ptr = &ptr[w * h];
		w = MAX(1, w >> 1);
		h = MAX(1, h >> 1);
	}

	for (int i = 0; i < data_size; i++) {
		data[i] = FLT_MAX;
	}
	nearest_depth = 0.0f;
	uniform_depth = -1.0f;

	debug_data.resize(sizes[0].x * sizes[0].y);
	if (debug_texture.is_valid()) {
		RS::get_singleton()->free_rid(debug_texture);
		debug_texture = RID();
	}
}

void RendererSceneOcclusionCull::HZBuffer::update_mips() {
	// Keep this up to date as a local to be used for occlusion timers.
	occlusion_frame = Engine::get_singleton()->get_frames_drawn();

	if (sizes.is_empty()) {
		return;
	}

	uniform_depth = -1.0f;
	const int depth_count = sizes[0].x * sizes[0].y;
	const float *depths = mips[0];
	float min_depth = depths[0];
	int depth_index = 0;
#ifdef MATH_SSE2
	__m128 min_depths = _mm_set1_ps(min_depth);
	for (; depth_index + 4 <= depth_count; depth_index += 4) {
		min_depths = _mm_min_ps(min_depths, _mm_loadu_ps(depths + depth_index));
	}
	min_depths = _mm_min_ps(min_depths, _mm_movehl_ps(min_depths, min_depths));
	min_depth = _mm_cvtss_f32(_mm_min_ss(min_depths, _mm_shuffle_ps(min_depths, min_depths, _MM_SHUFFLE(1, 1, 1, 1))));
#endif
	for (; depth_index < depth_count; depth_index++) {
		min_depth = MIN(min_depth, depths[depth_index]);
	}
	nearest_depth = min_depth;

	// The maximum depth of the pixels in each column, among the rows that are merged into one.
	float *columns = (float *)alloca(sizeof(float) * sizes[0].width);

	for (uint32_t mip = 1; mip < mips.size(); mip++) {
		const float *prev_mip = mips[mip - 1];
		const int prev_w = sizes[mip - 1].width;
		const int prev_h = sizes[mip - 1].height;
		const bool odd_w = (prev_w % 2) != 0;
		const bool odd_h = (prev_h % 2) != 0;
		const int w = sizes[mip].width;
		float *row = mips[mip];

		for (int y = 0; y < sizes[mip].height; y++, row += w) {
			const float *prev_row_0 = prev_mip + (y * 2) * prev_w;
			const float *prev_row_1 = prev_mip + MIN(prev_h - 1, y * 2 + 1) * prev_w;
			const float *prev_row_2 = odd_h ? prev_mip + MIN(prev_h - 1, y * 2 + 2) * prev_w : prev_row_1;

			int x = 0;
#ifdef MATH_SSE2
			for (; x + 4 <= prev_w; x += 4) {
				_mm_storeu_ps(columns + x, _mm_max_ps(_mm_max_ps(_mm_loadu_ps(prev_row_0 + x), _mm_loadu_ps(prev_row_1 + x)), _mm_loadu_ps(prev_row_2 + x)));
			}
#endif
			for (; x < prev_w; x++) {
				columns[x] = MAX(MAX(prev_row_0[x], prev_row_1[x]), prev_row_2[x]);
			}

			if (prev_w == 1) {
				row[0] = columns[0];
				continue;
			}

			// The widths are halved, so none of these can be out of bounds.
			const int last_offset = odd_w ? 2 : 1;
			x = 0;
#ifdef MATH_SSE2
			for (; x + 4 < w; x += 4) {
				const float *from = columns + x * 2;
				const __m128 low = _mm_max_ps(_mm_max_ps(_mm_loadu_ps(from), _mm_loadu_ps(from + 1)), _mm_loadu_ps(from + last_offset));
				const __m128 high = _mm_max_ps(_mm_max_ps(_mm_loadu_ps(from + 4), _mm_loadu_ps(from + 5)), _mm_loadu_ps(from + 4 + last_offset));
				_mm_storeu_ps(row + x, _mm_shuffle_ps(low, high, _MM_SHUFFLE(2, 0, 2, 0)));
			}
#endif
			for (; x < w; x++) {
				const float *from = columns + x * 2;
				row[x] = MAX(MAX(from[0], from[1]), from[last_offset]);
			}
		}
	}
}

void RendererSceneOcclusionCull::HZBuffer::set_uniform_depth(float p_depth) {
	// Keep this up to date as a local to be used for occlusion timers.
	occlusion_frame = Engine::get_singleton()->get_frames_drawn();

	if (sizes.is_empty() || uniform_depth == p_depth) {
		return;
	}

	for (float &depth : data) {
		depth = p_depth;
	}
	nearest_depth = p_depth;
	uniform_depth = p_depth;
}

RID RendererSceneOcclusionCull::HZBuffer::get_debug_texture() {
	if (sizes.is_empty() || sizes[0] == Size2i()) {
		return RID();
	}

	if (debug_image.is_null()) {
		debug_image.instantiate();
	}

	unsigned char *ptrw = debug_data.ptrw();
	for (int i = 0; i < debug_data.size(); i++) {
		ptrw[i] = MIN(Math::log(1.0 + mips[0][i]) / Math::log(1.0 + debug_tex_range), 1.0) * 255;
	}

	debug_image->set_data(sizes[0].x, sizes[0].y, false, Image::FORMAT_L8, debug_data);

	if (debug_texture.is_null()) {
		debug_texture = RS::get_singleton()->texture_2d_create(debug_image);
	} else {
		RenderingServer::get_singleton()->texture_2d_update(debug_texture, debug_image);
	}

	return debug_texture;
}
