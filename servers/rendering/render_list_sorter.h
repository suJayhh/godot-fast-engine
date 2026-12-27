/**************************************************************************/
/*  render_list_sorter.h                                                  */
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

#include "core/os/prefetch.h"
#include "core/templates/local_vector.h"
#include "core/templates/sort_array.h"

// Sorts lists of pointers to surfaces for the renderers.
//
// The values to compare are copied next to the pointers first, instead of reading them from the surfaces each time, as
// they are spread all over the memory.

template <typename T>
class RenderListSorter {
	static constexpr uint32_t PREFETCH_DISTANCE = 8;
	static constexpr uint32_t RADIX_BITS = 8;
	static constexpr uint32_t RADIX_SIZE = 1 << RADIX_BITS;
	static constexpr uint32_t RADIX_MIN_ELEMENTS = 64;

	struct KeyElement {
		uint64_t key;
		T *element;

		_FORCE_INLINE_ bool operator<(const KeyElement &p_other) const { return key < p_other.key; }
	};

	struct DoubleKeyElement {
		uint64_t key_1;
		uint64_t key_2;
		T *element;

		_FORCE_INLINE_ bool operator<(const DoubleKeyElement &p_other) const {
			return key_2 == p_other.key_2 ? key_1 < p_other.key_1 : key_2 < p_other.key_2;
		}
	};

	struct DepthElement {
		float depth;
		uint32_t priority;
		T *element;

		_FORCE_INLINE_ bool operator<(const DepthElement &p_other) const {
			return priority == p_other.priority ? depth > p_other.depth : priority < p_other.priority;
		}
	};

	// Consecutive bits of a key which aren't the same in all of the elements.
	struct BitRange {
		uint64_t mask;
		uint32_t source_shift;
		uint32_t target_shift;
	};

	LocalVector<KeyElement> key_elements;
	LocalVector<KeyElement> key_elements_buffer;
	LocalVector<DoubleKeyElement> double_key_elements;
	LocalVector<DepthElement> depth_elements;

	static uint32_t _get_bit_ranges(uint64_t p_bits, uint32_t &r_bit_count, BitRange *r_ranges) {
		uint32_t range_count = 0;
		uint32_t bit = 0;
		while (bit < 64 && (p_bits >> bit) != 0) {
			if (!((p_bits >> bit) & 1)) {
				bit++;
				continue;
			}
			uint32_t end = bit + 1;
			while (end < 64 && ((p_bits >> end) & 1)) {
				end++;
			}
			const uint32_t size = end - bit;
			r_ranges[range_count++] = { size == 64 ? UINT64_MAX : (uint64_t(1) << size) - 1, bit, r_bit_count };
			r_bit_count += size;
			bit = end;
		}
		return range_count;
	}

	static _ALWAYS_INLINE_ uint64_t _get_compact_key(uint64_t p_key, const BitRange *p_ranges, uint32_t p_range_count) {
		uint64_t compact_key = 0;
		for (uint32_t i = 0; i < p_range_count; i++) {
			compact_key |= ((p_key >> p_ranges[i].source_shift) & p_ranges[i].mask) << p_ranges[i].target_shift;
		}
		return compact_key;
	}

	void _radix_sort(uint32_t p_count, uint32_t p_bit_count) {
		key_elements_buffer.resize_uninitialized(p_count);
		KeyElement *source = key_elements.ptr();
		KeyElement *target = key_elements_buffer.ptr();

		for (uint32_t shift = 0; shift < p_bit_count; shift += RADIX_BITS) {
			uint32_t offsets[RADIX_SIZE] = {};
			for (uint32_t i = 0; i < p_count; i++) {
				offsets[(source[i].key >> shift) & (RADIX_SIZE - 1)]++;
			}
			uint32_t offset = 0;
			for (uint32_t i = 0; i < RADIX_SIZE; i++) {
				const uint32_t size = offsets[i];
				offsets[i] = offset;
				offset += size;
			}
			for (uint32_t i = 0; i < p_count; i++) {
				target[offsets[(source[i].key >> shift) & (RADIX_SIZE - 1)]++] = source[i];
			}
			SWAP(source, target);
		}

		if (source != key_elements.ptr()) {
			SWAP(key_elements, key_elements_buffer);
		}
	}

public:
	struct SortKey {
		uint64_t key_1;
		uint64_t key_2;
	};

	// Sorts by the 128 bits of the sorting key.
	void sort_by_key(T **p_elements, uint32_t p_count) {
		sort_by_custom_key(p_elements, p_count, [](const T *p_element) {
			return SortKey{ p_element->sort.sort_key1, p_element->sort.sort_key2 };
		});
	}

	// Sorts by the 128 bits of the key returned for each element.
	template <typename F>
	void sort_by_custom_key(T **p_elements, uint32_t p_count, F p_get_key) {
		if (p_count < 2) {
			return;
		}

		// Most of the bits of the keys are the same for all the elements, so the rest usually fit in a smaller key.
		const SortKey first_key = p_get_key(p_elements[0]);
		uint64_t different_bits_1 = 0;
		uint64_t different_bits_2 = 0;
		for (uint32_t i = 0; i < p_count; i++) {
			if (likely(i + PREFETCH_DISTANCE < p_count)) {
				prefetch_read(p_elements[i + PREFETCH_DISTANCE]);
			}
			const SortKey sort_key = p_get_key(p_elements[i]);
			different_bits_1 |= sort_key.key_1 ^ first_key.key_1;
			different_bits_2 |= sort_key.key_2 ^ first_key.key_2;
		}

		uint32_t bit_count = 0;
		BitRange ranges_1[32];
		BitRange ranges_2[32];
		const uint32_t range_count_1 = _get_bit_ranges(different_bits_1, bit_count, ranges_1);
		const uint32_t range_count_2 = _get_bit_ranges(different_bits_2, bit_count, ranges_2);

		if (bit_count == 0) {
			return;
		}

		if (unlikely(bit_count > 64)) {
			double_key_elements.resize_uninitialized(p_count);
			for (uint32_t i = 0; i < p_count; i++) {
				const SortKey sort_key = p_get_key(p_elements[i]);
				double_key_elements[i] = { sort_key.key_1, sort_key.key_2, p_elements[i] };
			}
			SortArray<DoubleKeyElement> sorter;
			sorter.sort(double_key_elements.ptr(), p_count);
			for (uint32_t i = 0; i < p_count; i++) {
				p_elements[i] = double_key_elements[i].element;
			}
			return;
		}

		key_elements.resize_uninitialized(p_count);
		bool sorted = true;
		uint64_t previous_key = 0;
		for (uint32_t i = 0; i < p_count; i++) {
			const SortKey sort_key = p_get_key(p_elements[i]);
			const uint64_t key = _get_compact_key(sort_key.key_1, ranges_1, range_count_1) | _get_compact_key(sort_key.key_2, ranges_2, range_count_2);
			key_elements[i] = { key, p_elements[i] };
			sorted = sorted && previous_key <= key;
			previous_key = key;
		}
		if (sorted) {
			return;
		}

		if (p_count >= RADIX_MIN_ELEMENTS) {
			_radix_sort(p_count, bit_count);
		} else {
			SortArray<KeyElement> sorter;
			sorter.sort(key_elements.ptr(), p_count);
		}
		for (uint32_t i = 0; i < p_count; i++) {
			p_elements[i] = key_elements[i].element;
		}
	}

	// Sorts by priority, and then from the furthest one to the closest.
	void sort_by_reverse_depth_and_priority(T **p_elements, uint32_t p_count) {
		if (p_count < 2) {
			return;
		}

		depth_elements.resize_uninitialized(p_count);
		for (uint32_t i = 0; i < p_count; i++) {
			depth_elements[i] = { p_elements[i]->owner->depth, uint32_t(p_elements[i]->sort.priority), p_elements[i] };
		}
		SortArray<DepthElement> sorter;
		sorter.sort(depth_elements.ptr(), p_count);
		for (uint32_t i = 0; i < p_count; i++) {
			p_elements[i] = depth_elements[i].element;
		}
	}
};
