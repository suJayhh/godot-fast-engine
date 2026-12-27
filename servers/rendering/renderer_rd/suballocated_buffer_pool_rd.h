/**************************************************************************/
/*  suballocated_buffer_pool_rd.h                                         */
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

#include "core/templates/local_vector.h"
#include "servers/rendering/rendering_device.h"

// Places small amounts of vertices or indices in buffers shared with others, as creating, tracking and freeing a buffer for each of them is slow.
// The data is written to memory of the CPU first, and gets uploaded for all of the allocations at once by `flush()`.
class SuballocatedBufferPoolRD {
public:
	enum BufferType {
		BUFFER_TYPE_VERTEX,
		BUFFER_TYPE_INDEX, // Always 32-bit.
	};

	// Larger allocations are better off with their own buffer.
	static constexpr uint32_t MAX_ALLOCATION_SIZE = 32768;

private:
	static constexpr uint32_t MIN_SLOT_SIZE = 64;
	static constexpr uint32_t MAX_SLOTS_PER_PAGE = 256;
	static constexpr uint32_t SIZE_CLASS_COUNT = 19; // From 64 to 32768, including the sizes halfway between powers of 2.
	static constexpr uint32_t PAGE_IDLE_FRAMES = 120;

	struct Page {
		RID buffer;
		uint8_t *data = nullptr; // Only valid for the slots that are dirty.
		uint32_t slot_size = 0;
		uint32_t slot_count = 0;
		uint32_t used_slots = 0;
		uint32_t size_class = 0;
		uint32_t page_index = 0;
		uint32_t available_index = UINT32_MAX;
		uint64_t last_frame_changed = 0;
		uint64_t used[MAX_SLOTS_PER_PAGE / 64] = {};
		uint64_t dirty[MAX_SLOTS_PER_PAGE / 64] = {};
		bool in_dirty_list = false;
	};

	BufferType buffer_type;
	LocalVector<Page *> pages;
	LocalVector<Page *> available_pages[SIZE_CLASS_COUNT]; // Pages with free slots.
	uint32_t page_count[SIZE_CLASS_COUNT] = {};
	LocalVector<Page *> dirty_pages;
	uint64_t last_frame = 0;
	uint32_t trim_index = 0;

	Page *_create_page(uint32_t p_size_class, uint32_t p_slot_size);
	void _free_page(Page *p_page);
	void _add_available(Page *p_page);
	void _remove_available(Page *p_page);
	void _flush_page(Page *p_page);
	void _trim();

public:
	struct Allocation {
		Page *page = nullptr;
		RID buffer;
		uint32_t offset = 0;

		_FORCE_INLINE_ bool is_valid() const { return page != nullptr; }
	};

	// Returns where to write the data of the allocation, which stays valid until the next call. Returns `nullptr` if it can't be allocated.
	uint8_t *allocate(uint32_t p_size, Allocation &r_allocation);
	void free(Allocation &p_allocation);

	// Uploads the data that was written since the last time. It can't be called while a draw list is being recorded.
	void flush(uint64_t p_frame);

	SuballocatedBufferPoolRD(BufferType p_buffer_type) :
			buffer_type(p_buffer_type) {}
	~SuballocatedBufferPoolRD();
};
