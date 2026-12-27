/**************************************************************************/
/*  suballocated_buffer_pool_rd.cpp                                       */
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

#include "suballocated_buffer_pool_rd.h"

SuballocatedBufferPoolRD::Page *SuballocatedBufferPoolRD::_create_page(uint32_t p_size_class, uint32_t p_slot_size) {
	// Begin with a small page, so there isn't much memory wasted if there are only a few allocations of this size.
	const bool first = page_count[p_size_class] == 0;
	const uint32_t slot_count = first ? CLAMP(65536 / p_slot_size, 2u, 16u) : CLAMP(1048576 / p_slot_size, 32u, MAX_SLOTS_PER_PAGE);
	const uint32_t page_size = slot_count * p_slot_size;

	RID buffer;
	if (buffer_type == BUFFER_TYPE_VERTEX) {
		buffer = RD::get_singleton()->vertex_buffer_create(page_size);
	} else {
		buffer = RD::get_singleton()->index_buffer_create(page_size / sizeof(uint32_t), RD::INDEX_BUFFER_FORMAT_UINT32);
	}
	ERR_FAIL_COND_V(buffer.is_null(), nullptr);

	Page *page = memnew(Page);
	page->buffer = buffer;
	page->slot_size = p_slot_size;
	page->slot_count = slot_count;
	page->size_class = p_size_class;
	page->page_index = pages.size();
	pages.push_back(page);
	page_count[p_size_class]++;
	_add_available(page);
	return page;
}

void SuballocatedBufferPoolRD::_free_page(Page *p_page) {
	if (p_page->available_index != UINT32_MAX) {
		_remove_available(p_page);
	}
	page_count[p_page->size_class]--;

	Page *last = pages[pages.size() - 1];
	pages[p_page->page_index] = last;
	last->page_index = p_page->page_index;
	pages.resize(pages.size() - 1);

	RD::get_singleton()->free_rid(p_page->buffer);
	if (p_page->data) {
		memfree(p_page->data);
	}
	memdelete(p_page);
}

void SuballocatedBufferPoolRD::_add_available(Page *p_page) {
	LocalVector<Page *> &available = available_pages[p_page->size_class];
	p_page->available_index = available.size();
	available.push_back(p_page);
}

void SuballocatedBufferPoolRD::_remove_available(Page *p_page) {
	LocalVector<Page *> &available = available_pages[p_page->size_class];
	Page *last = available[available.size() - 1];
	available[p_page->available_index] = last;
	last->available_index = p_page->available_index;
	available.resize(available.size() - 1);
	p_page->available_index = UINT32_MAX;
}

uint8_t *SuballocatedBufferPoolRD::allocate(uint32_t p_size, Allocation &r_allocation) {
	ERR_FAIL_COND_V(p_size == 0 || p_size > MAX_ALLOCATION_SIZE, nullptr);

	// The size classes are 64, 96, 128, 192, 256, 384...
	uint32_t size_class = 0;
	uint32_t slot_size = MIN_SLOT_SIZE;
	while (slot_size < p_size) {
		if (slot_size + slot_size / 2 >= p_size) {
			slot_size += slot_size / 2;
			size_class++;
			break;
		}
		slot_size *= 2;
		size_class += 2;
	}

	Page *page;
	if (available_pages[size_class].is_empty()) {
		page = _create_page(size_class, slot_size);
		ERR_FAIL_NULL_V(page, nullptr);
	} else {
		page = available_pages[size_class][available_pages[size_class].size() - 1];
	}

	uint32_t slot = 0;
	while (page->used[slot / 64] & (uint64_t(1) << (slot % 64))) {
		// Skip all of the slots at once if they are used.
		slot += page->used[slot / 64] == UINT64_MAX ? 64 : 1;
	}

	const uint64_t slot_bit = uint64_t(1) << (slot % 64);
	page->used[slot / 64] |= slot_bit;
	page->dirty[slot / 64] |= slot_bit;
	page->used_slots++;
	page->last_frame_changed = last_frame;
	if (page->used_slots == page->slot_count) {
		_remove_available(page);
	}
	if (!page->in_dirty_list) {
		page->in_dirty_list = true;
		dirty_pages.push_back(page);
	}
	if (!page->data) {
		page->data = (uint8_t *)memalloc(page->slot_count * page->slot_size);
	}

	r_allocation.page = page;
	r_allocation.buffer = page->buffer;
	r_allocation.offset = slot * slot_size;
	return page->data + r_allocation.offset;
}

void SuballocatedBufferPoolRD::free(Allocation &p_allocation) {
	Page *page = p_allocation.page;
	ERR_FAIL_NULL(page);

	const uint32_t slot = p_allocation.offset / page->slot_size;
	const uint64_t slot_bit = uint64_t(1) << (slot % 64);
	page->used[slot / 64] &= ~slot_bit;
	page->dirty[slot / 64] &= ~slot_bit; // There's no need to upload it anymore.
	page->last_frame_changed = last_frame;
	if (page->used_slots == page->slot_count) {
		_add_available(page);
	}
	page->used_slots--;

	p_allocation = Allocation();
}

void SuballocatedBufferPoolRD::_flush_page(Page *p_page) {
	uint32_t slot = 0;
	while (slot < p_page->slot_count) {
		if (p_page->dirty[slot / 64] == 0) {
			slot = (slot / 64 + 1) * 64;
			continue;
		}
		if (!(p_page->dirty[slot / 64] & (uint64_t(1) << (slot % 64)))) {
			slot++;
			continue;
		}
		// Upload consecutive slots together.
		const uint32_t from = slot;
		while (slot < p_page->slot_count && (p_page->dirty[slot / 64] & (uint64_t(1) << (slot % 64)))) {
			slot++;
		}
		RD::get_singleton()->buffer_update(p_page->buffer, from * p_page->slot_size, (slot - from) * p_page->slot_size, p_page->data + from * p_page->slot_size);
	}

	for (uint64_t &dirty : p_page->dirty) {
		dirty = 0;
	}
	p_page->in_dirty_list = false;
}

void SuballocatedBufferPoolRD::_trim() {
	// Check a single page per frame, there's no hurry.
	if (pages.is_empty()) {
		return;
	}
	trim_index = (trim_index + 1) % pages.size();
	Page *page = pages[trim_index];
	if (page->in_dirty_list || last_frame - page->last_frame_changed < PAGE_IDLE_FRAMES) {
		return;
	}
	if (page->used_slots == 0) {
		_free_page(page);
	} else if (page->data) {
		memfree(page->data);
		page->data = nullptr;
	}
}

void SuballocatedBufferPoolRD::flush(uint64_t p_frame) {
	if (!dirty_pages.is_empty()) {
		for (Page *page : dirty_pages) {
			_flush_page(page);
		}
		dirty_pages.clear();
	}
	if (last_frame != p_frame) {
		last_frame = p_frame;
		_trim();
	}
}

SuballocatedBufferPoolRD::~SuballocatedBufferPoolRD() {
	while (!pages.is_empty()) {
		_free_page(pages[pages.size() - 1]);
	}
}
