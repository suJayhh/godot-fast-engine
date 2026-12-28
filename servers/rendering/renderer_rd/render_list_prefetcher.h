/**************************************************************************/
/*  render_list_prefetcher.h                                              */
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
#include "servers/rendering/renderer_rd/storage_rd/mesh_storage.h"

// Everything that's needed to draw an element of a render list is in random places of the memory.
// This loads it in several steps while the elements before it are being drawn. Each step uses what the previous one has loaded.
template <typename Element, typename ElementInfo>
class RenderListPrefetcher {
	enum Step {
		STEP_ELEMENT,
		STEP_INSTANCE,
		STEP_LOD,
		STEP_ARRAYS,
		STEP_TRACKERS,
		STEP_MAX,
	};

	// How many draws in advance each step is done.
	static constexpr uint32_t DISTANCES[STEP_MAX] = { 9, 6, 4, 2, 1 };

	const RendererRD::MeshStorage *mesh_storage = RendererRD::MeshStorage::get_singleton();
	const Element *const *elements = nullptr;
	const ElementInfo *element_info = nullptr;
	uint32_t next[STEP_MAX];
	uint32_t end = 0;
	bool uses_shadow_surface = false;

	_FORCE_INLINE_ void *_get_mesh_surface(const Element *p_element) const { return uses_shadow_surface ? p_element->surface_shadow : p_element->surface; }

	_FORCE_INLINE_ RID _get_uniform_set(const Element *p_element) const { return uses_shadow_surface ? p_element->material_uniform_set_shadow : p_element->material_uniform_set; }

	template <Step p_step>
	_FORCE_INLINE_ void _advance(uint64_t p_input_mask) {
		const uint32_t index = next[p_step];
		if (index >= end) {
			return;
		}

		const Element *element = elements[index];
		if constexpr (p_step == STEP_ELEMENT) {
			element->prefetch_for_draw();
		} else if constexpr (p_step == STEP_INSTANCE) {
			element->owner->prefetch_for_draw();
			prefetch_read(element->material);
			if (const void *mesh_surface = _get_mesh_surface(element)) {
				mesh_storage->mesh_surface_prefetch(mesh_surface);
			}
		} else if constexpr (p_step == STEP_LOD) {
			if (const void *mesh_surface = _get_mesh_surface(element)) {
				mesh_storage->mesh_surface_prefetch_lod(mesh_surface, element_info[index].lod_index);
			}
			RD::get_singleton()->uniform_set_prefetch(_get_uniform_set(element));
		} else if constexpr (p_step == STEP_ARRAYS) {
			if (void *mesh_surface = _get_mesh_surface(element)) {
				mesh_storage->mesh_surface_prefetch_arrays(mesh_surface, element_info[index].lod_index, p_input_mask);
			}
			RD::get_singleton()->uniform_set_prefetch_tracker_list(_get_uniform_set(element));
		} else if constexpr (p_step == STEP_TRACKERS) {
			RD::get_singleton()->uniform_set_prefetch_trackers(_get_uniform_set(element));
		}

		next[p_step] = index + element_info[index].get_draw_element_count();
	}

	template <Step p_step>
	_FORCE_INLINE_ void _start(uint32_t p_from_element) {
		next[p_step] = p_from_element;
		for (uint32_t i = 0; i < DISTANCES[p_step]; i++) {
			_advance<p_step>(0);
		}
	}

public:
	// Must be called once for each draw. The next draws are expected to need the same vertex inputs as the previous one.
	_FORCE_INLINE_ void advance(uint64_t p_input_mask) {
		_advance<STEP_ELEMENT>(p_input_mask);
		_advance<STEP_INSTANCE>(p_input_mask);
		_advance<STEP_LOD>(p_input_mask);
		_advance<STEP_ARRAYS>(p_input_mask);
		_advance<STEP_TRACKERS>(p_input_mask);
	}

	RenderListPrefetcher(const Element *const *p_elements, const ElementInfo *p_element_info, uint32_t p_from_element, uint32_t p_to_element, bool p_uses_shadow_surface) :
			elements(p_elements), element_info(p_element_info), end(p_to_element), uses_shadow_surface(p_uses_shadow_surface) {
		_start<STEP_ELEMENT>(p_from_element);
		_start<STEP_INSTANCE>(p_from_element);
		_start<STEP_LOD>(p_from_element);
		_start<STEP_ARRAYS>(p_from_element);
		_start<STEP_TRACKERS>(p_from_element);
	}
};
