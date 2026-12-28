/**************************************************************************/
/*  register_types.cpp                                                    */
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

#include "register_types.h"

#include "core/object/worker_thread_pool.h"
#include "scene/resources/surface_tool.h"

#include <thirdparty/meshoptimizer/meshoptimizer.h>

// Large blocks from the default allocator are returned to the system after each call, and using new ones is slow.
static void *MESHOPTIMIZER_ALLOC_CALLCONV _allocate(size_t p_size) {
	void *memory = memalloc(p_size);
	CRASH_COND_MSG(!memory, "Out of memory");
	return memory;
}

static void MESHOPTIMIZER_ALLOC_CALLCONV _deallocate(void *p_memory) {
	if (p_memory) {
		memfree(p_memory);
	}
}

struct ParallelForJob {
	void (*task)(void *p_context, size_t p_index) = nullptr;
	void *context = nullptr;
};

static void _parallel_for_task(void *p_job, uint32_t p_index) {
	const ParallelForJob *job = static_cast<const ParallelForJob *>(p_job);
	job->task(job->context, p_index);
}

static void _parallel_for(size_t p_count, void (*p_task)(void *p_context, size_t p_index), void *p_context) {
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	if (!pool || pool->get_thread_count() < 2 || pool->get_thread_index() != -1) {
		// Threads of the pool don't wait for each other.
		for (size_t i = 0; i < p_count; i++) {
			p_task(p_context, i);
		}
		return;
	}

	ParallelForJob job;
	job.task = p_task;
	job.context = p_context;
	WorkerThreadPool::GroupID group_task = pool->add_native_group_task(&_parallel_for_task, &job, p_count, -1, true, "meshoptimizer");
	pool->wait_for_group_task_completion(group_task);
}

void initialize_meshoptimizer_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}

	SurfaceTool::optimize_vertex_cache_func = meshopt_optimizeVertexCache;
	SurfaceTool::optimize_vertex_fetch_remap_func = meshopt_optimizeVertexFetchRemap;
	SurfaceTool::simplify_func = meshopt_simplify;
	SurfaceTool::simplify_with_attrib_func = meshopt_simplifyWithAttributes;
	SurfaceTool::simplify_scale_func = meshopt_simplifyScale;
	SurfaceTool::generate_remap_func = meshopt_generateVertexRemap;
	SurfaceTool::remap_vertex_func = meshopt_remapVertexBuffer;
	SurfaceTool::remap_index_func = meshopt_remapIndexBuffer;

	meshopt_setAllocator(_allocate, _deallocate);
	meshopt_setParallelFor(_parallel_for);
}

void uninitialize_meshoptimizer_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}

	SurfaceTool::optimize_vertex_cache_func = nullptr;
	SurfaceTool::optimize_vertex_fetch_remap_func = nullptr;
	SurfaceTool::simplify_func = nullptr;
	SurfaceTool::simplify_scale_func = nullptr;
	SurfaceTool::generate_remap_func = nullptr;
	SurfaceTool::remap_vertex_func = nullptr;
	SurfaceTool::remap_index_func = nullptr;

	meshopt_setParallelFor(nullptr);
}
