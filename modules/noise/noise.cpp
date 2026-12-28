/**************************************************************************/
/*  noise.cpp                                                             */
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

#include "noise.h"

#include "core/object/class_db.h"
#include "core/object/worker_thread_pool.h"
#include "scene/resources/gradient.h"

#include <cfloat> // FLT_MAX

// The rows of an image are the same regardless of the order in which they are calculated, so many threads can be used.
struct Noise::RowsTask {
	static constexpr int64_t MIN_PIXELS = 64 * 64; // With fewer than these it's faster to do it right away.

	int width = 0;
	int height = 0;
	bool in_3d_space = false;
	bool invert = false;
	// When normalizing.
	real_t *values = nullptr;
	real_t *min_values = nullptr;
	real_t *max_values = nullptr;
	// Otherwise.
	uint8_t **slices = nullptr;
};

void Noise::_calculate_row(uint32_t p_row, const RowsTask *p_task) const {
	const int width = p_task->width;
	const int y = p_row % p_task->height;
	const int d = p_row / p_task->height;

	if (p_task->values) {
		real_t *values = p_task->values + (size_t)p_row * width;
		real_t min_val = FLT_MAX;
		real_t max_val = -FLT_MAX;
		for (int x = 0; x < width; x++) {
			const real_t value = p_task->in_3d_space ? get_noise_3d(x, y, d) : get_noise_2d(x, y);
			values[x] = value;
			if (value > max_val) {
				max_val = value;
			}
			if (value < min_val) {
				min_val = value;
			}
		}
		p_task->min_values[p_row] = min_val;
		p_task->max_values[p_row] = max_val;
		return;
	}

	// Without normalization, the expected range of the noise function is [-1, 1].
	uint8_t *wd8 = p_task->slices[d] + (size_t)y * width;
	for (int x = 0; x < width; x++) {
		float value = (p_task->in_3d_space ? get_noise_3d(x, y, d) : get_noise_2d(x, y));
		uint8_t ivalue = static_cast<uint8_t>(CLAMP(value * 127.5f + 127.5f, 0.0f, 255.0f));
		wd8[x] = p_task->invert ? (255 - ivalue) : ivalue;
	}
}

void Noise::_calculate_rows(const RowsTask &p_task, int p_depth) const {
	const int row_count = p_task.height * p_depth;
	if (int64_t(p_task.width) * row_count >= RowsTask::MIN_PIXELS) {
		WorkerThreadPool::get_singleton()->run_template_group_task(this, &Noise::_calculate_row, &p_task, row_count, SNAME("NoiseImage"));
	} else {
		for (int i = 0; i < row_count; i++) {
			_calculate_row(i, &p_task);
		}
	}
}

Vector<Ref<Image>> Noise::_get_seamless_image(int p_width, int p_height, int p_depth, bool p_invert, bool p_in_3d_space, real_t p_blend_skirt, bool p_normalize) const {
	ERR_FAIL_COND_V(p_width <= 0 || p_height <= 0 || p_depth <= 0, Vector<Ref<Image>>());

	int skirt_width = MAX(1, p_width * p_blend_skirt);
	int skirt_height = MAX(1, p_height * p_blend_skirt);
	int skirt_depth = MAX(1, p_depth * p_blend_skirt);
	int src_width = p_width + skirt_width;
	int src_height = p_height + skirt_height;
	int src_depth = p_depth + skirt_depth;
	if (p_depth == 1 && !p_in_3d_space) {
		src_depth = 1; // All the slices would be the same, and only the first one is used.
	}

	Vector<Ref<Image>> src = _get_image(src_width, src_height, src_depth, p_invert, p_in_3d_space, p_normalize);
	bool grayscale = (src[0]->get_format() == Image::FORMAT_L8);

	if (grayscale) {
		return _generate_seamless_image<uint8_t>(src, p_width, p_height, p_depth, p_invert, p_blend_skirt);
	} else {
		return _generate_seamless_image<uint32_t>(src, p_width, p_height, p_depth, p_invert, p_blend_skirt);
	}
}

Ref<Image> Noise::get_seamless_image(int p_width, int p_height, bool p_invert, bool p_in_3d_space, real_t p_blend_skirt, bool p_normalize) const {
	Vector<Ref<Image>> images = _get_seamless_image(p_width, p_height, 1, p_invert, p_in_3d_space, p_blend_skirt, p_normalize);
	if (images.is_empty()) {
		return Ref<Image>();
	}
	return images[0];
}

TypedArray<Image> Noise::get_seamless_image_3d(int p_width, int p_height, int p_depth, bool p_invert, real_t p_blend_skirt, bool p_normalize) const {
	Vector<Ref<Image>> images = _get_seamless_image(p_width, p_height, p_depth, p_invert, true, p_blend_skirt, p_normalize);

	TypedArray<Image> ret;
	ret.resize(images.size());
	for (int i = 0; i < images.size(); i++) {
		ret[i] = images[i];
	}
	return ret;
}

// Template specialization for faster grayscale blending.
template <>
uint8_t Noise::_alpha_blend<uint8_t>(uint8_t p_bg, uint8_t p_fg, int p_alpha) const {
	uint16_t alpha = p_alpha + 1;
	uint16_t inv_alpha = 256 - p_alpha;

	return (uint8_t)((alpha * p_fg + inv_alpha * p_bg) >> 8);
}

Vector<Ref<Image>> Noise::_get_image(int p_width, int p_height, int p_depth, bool p_invert, bool p_in_3d_space, bool p_normalize) const {
	ERR_FAIL_COND_V(p_width <= 0 || p_height <= 0 || p_depth <= 0, Vector<Ref<Image>>());

	Vector<Ref<Image>> images;
	images.resize(p_depth);

	if (p_normalize) {
		// Get all values and identify min/max values.
		const int row_count = p_height * p_depth;
		LocalVector<real_t> values;
		values.resize_uninitialized(p_width * row_count);
		LocalVector<real_t> row_limits;
		row_limits.resize_uninitialized(row_count * 2);

		RowsTask task;
		task.width = p_width;
		task.height = p_height;
		task.in_3d_space = p_in_3d_space;
		task.values = values.ptr();
		task.min_values = row_limits.ptr();
		task.max_values = row_limits.ptr() + row_count;
		_calculate_rows(task, p_depth);

		real_t min_val = FLT_MAX;
		real_t max_val = -FLT_MAX;
		for (int i = 0; i < row_count; i++) {
			if (task.max_values[i] > max_val) {
				max_val = task.max_values[i];
			}
			if (task.min_values[i] < min_val) {
				min_val = task.min_values[i];
			}
		}

		// Normalize values and write to texture.
		const uint8_t invert_mask = p_invert ? 255 : 0;
		const real_t *slice_values = values.ptr();
		for (int d = 0; d < p_depth; d++) {
			const int pixel_count = p_width * p_height;
			Vector<uint8_t> data;
			data.resize(pixel_count);
			uint8_t *wd8 = data.ptrw();

			if (max_val == min_val) {
				memset(wd8, invert_mask, pixel_count);
			} else {
				for (int i = 0; i < pixel_count; i++) {
					// Inverting the bits is the same as subtracting from 255.
					wd8[i] = static_cast<uint8_t>(CLAMP((slice_values[i] - min_val) / (max_val - min_val) * 255.f, 0, 255)) ^ invert_mask;
				}
			}
			slice_values += pixel_count;

			Ref<Image> img = memnew(Image(p_width, p_height, false, Image::FORMAT_L8, data));
			images.write[d] = img;
		}
	} else {
		LocalVector<Vector<uint8_t>> data;
		data.resize(p_depth);
		LocalVector<uint8_t *> slices;
		slices.resize(p_depth);
		for (int d = 0; d < p_depth; d++) {
			data[d].resize(p_width * p_height);
			slices[d] = data[d].ptrw();
		}

		RowsTask task;
		task.width = p_width;
		task.height = p_height;
		task.in_3d_space = p_in_3d_space;
		task.invert = p_invert;
		task.slices = slices.ptr();
		_calculate_rows(task, p_depth);

		for (int d = 0; d < p_depth; d++) {
			Ref<Image> img = memnew(Image(p_width, p_height, false, Image::FORMAT_L8, data[d]));
			images.write[d] = img;
		}
	}

	return images;
}

Ref<Image> Noise::get_image(int p_width, int p_height, bool p_invert, bool p_in_3d_space, bool p_normalize) const {
	Vector<Ref<Image>> images = _get_image(p_width, p_height, 1, p_invert, p_in_3d_space, p_normalize);
	if (images.is_empty()) {
		return Ref<Image>();
	}
	return images[0];
}

TypedArray<Image> Noise::get_image_3d(int p_width, int p_height, int p_depth, bool p_invert, bool p_normalize) const {
	Vector<Ref<Image>> images = _get_image(p_width, p_height, p_depth, p_invert, true, p_normalize);

	TypedArray<Image> ret;
	ret.resize(images.size());
	for (int i = 0; i < images.size(); i++) {
		ret[i] = images[i];
	}
	return ret;
}

Ref<Image> Noise::modulate_with_gradient(const Ref<Image> &p_image, const Ref<Gradient> &p_gradient) {
	const int width = p_image->get_width();
	const int height = p_image->get_height();

	if (p_image->get_format() == Image::FORMAT_L8 && int64_t(width) * height > 256) {
		// There are only 256 different values, so the color of each only has to be found once.
		Vector<uint8_t> values;
		values.resize(256);
		uint8_t *values_ptr = values.ptrw();
		for (int i = 0; i < 256; i++) {
			values_ptr[i] = i;
		}
		const Ref<Image> ramp = modulate_with_gradient(Image::create_from_data(256, 1, false, Image::FORMAT_L8, values), p_gradient);
		const uint8_t *ramp_ptr = ramp->ptr();

		const int64_t pixel_count = int64_t(width) * height;
		Vector<uint8_t> colors;
		colors.resize(pixel_count * 4);
		uint8_t *colors_ptr = colors.ptrw();
		const uint8_t *luminances = p_image->ptr();
		for (int64_t i = 0; i < pixel_count; i++) {
			memcpy(colors_ptr + i * 4, ramp_ptr + luminances[i] * 4, 4);
		}
		return Image::create_from_data(width, height, false, Image::FORMAT_RGBA8, colors);
	}

	Ref<Image> new_image = Image::create_empty(width, height, false, Image::FORMAT_RGBA8);

	for (int row = 0; row < height; row++) {
		for (int col = 0; col < width; col++) {
			Color pixel_color = p_image->get_pixel(col, row);
			Color ramp_color = p_gradient->get_color_at_offset(pixel_color.get_luminance());
			new_image->set_pixel(col, row, ramp_color);
		}
	}

	return new_image;
}

void Noise::_bind_methods() {
	// Noise functions.
	ClassDB::bind_method(D_METHOD("get_noise_1d", "x"), &Noise::get_noise_1d);
	ClassDB::bind_method(D_METHOD("get_noise_2d", "x", "y"), &Noise::get_noise_2d);
	ClassDB::bind_method(D_METHOD("get_noise_2dv", "v"), &Noise::get_noise_2dv);
	ClassDB::bind_method(D_METHOD("get_noise_3d", "x", "y", "z"), &Noise::get_noise_3d);
	ClassDB::bind_method(D_METHOD("get_noise_3dv", "v"), &Noise::get_noise_3dv);

	// Textures.
	ClassDB::bind_method(D_METHOD("get_image", "width", "height", "invert", "in_3d_space", "normalize"), &Noise::get_image, DEFVAL(false), DEFVAL(false), DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_seamless_image", "width", "height", "invert", "in_3d_space", "skirt", "normalize"), &Noise::get_seamless_image, DEFVAL(false), DEFVAL(false), DEFVAL(0.1), DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_image_3d", "width", "height", "depth", "invert", "normalize"), &Noise::get_image_3d, DEFVAL(false), DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_seamless_image_3d", "width", "height", "depth", "invert", "skirt", "normalize"), &Noise::get_seamless_image_3d, DEFVAL(false), DEFVAL(0.1), DEFVAL(true));
}
