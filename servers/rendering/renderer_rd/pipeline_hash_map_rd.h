/**************************************************************************/
/*  pipeline_hash_map_rd.h                                                */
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

#include "core/object/worker_thread_pool.h"
#include "core/os/mutex.h"
#include "core/os/semaphore.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "core/templates/rb_map.h"
#include "core/templates/rid.h"
#include "servers/rendering/rendering_device.h"
#include "servers/rendering/rendering_server_enums.h"

#include <atomic>

#define PRINT_PIPELINE_COMPILATION_KEYS 0

template <typename Key, typename CreationClass, typename CreationFunction>
class PipelineHashMapRD {
private:
	// Belongs to both the map and the background task, which can still be in the queue after the map was deleted.
	struct Compilation {
		PipelineHashMapRD *map = nullptr;
		Key key;
		uint32_t key_hash = 0;
		WorkerThreadPool::TaskID task_id = WorkerThreadPool::INVALID_TASK_ID;
		std::atomic<bool> claimed = false; // The thread that sets this compiles the pipeline.
		std::atomic<bool> finished = false;
		Semaphore finished_semaphore; // Only for deleting it from the map.
		bool awaited = false; // Protected by the mutex of the map. The thread that sets this also gets rid of the background task.
		std::atomic<uint32_t> owners = 2;
	};

	CreationClass *creation_object = nullptr;
	CreationFunction creation_function = nullptr;
	Mutex *compilations_mutex = nullptr;
	uint32_t *compilations = nullptr;
	RBMap<uint32_t, RID> hash_map;
	LocalVector<Pair<uint32_t, RID>> compiled_queue;
	Mutex compiled_queue_mutex;
	HashMap<uint32_t, Compilation *> requested_compilations;
	Mutex local_mutex;

	static void _release_compilation(Compilation *p_compilation) {
		if (p_compilation->owners.fetch_sub(1, std::memory_order_acq_rel) == 1) {
			memdelete(p_compilation);
		}
	}

	// For compilations that aren't in the map anymore.
	static void _forget_compilation(Compilation *p_compilation) {
		if (!p_compilation->awaited) {
			WorkerThreadPool::get_singleton()->detach_task(p_compilation->task_id);
		}
		_release_compilation(p_compilation);
	}

	static void _compile_pipeline(Compilation *p_compilation) {
		const PipelineHashMapRD *map = p_compilation->map;
		(map->creation_object->*map->creation_function)(p_compilation->key);

		// The map can be deleted from here on.
		p_compilation->finished.store(true, std::memory_order_release);
		p_compilation->finished_semaphore.post();
	}

	static void _compile_pipeline_task(void *p_compilation) {
		Compilation *compilation = static_cast<Compilation *>(p_compilation);
		if (!compilation->claimed.exchange(true, std::memory_order_acq_rel)) {
			_compile_pipeline(compilation);
		}
		_release_compilation(compilation);
	}

	bool _is_compilation_finished(uint32_t p_key_hash) {
		MutexLock local_lock(local_mutex);
		Compilation **compilation = requested_compilations.getptr(p_key_hash);
		return compilation == nullptr || (*compilation)->finished.load(std::memory_order_acquire);
	}

	bool _add_new_pipelines_to_map() {
		MutexLock lock(compiled_queue_mutex);
		const bool added = !compiled_queue.is_empty();
		for (const Pair<uint32_t, RID> &pair : compiled_queue) {
			hash_map[pair.first] = pair.second;
		}
		compiled_queue.clear();

		return added;
	}

	// Compilations that haven't started are canceled. They must not be waited for, because everything ahead of them in the queue could be waiting for this thread.
	void _finish_all_compilations() {
		LocalVector<Compilation *> all_compilations;
		{
			MutexLock local_lock(local_mutex);
			for (const KeyValue<uint32_t, Compilation *> &key_value : requested_compilations) {
				all_compilations.push_back(key_value.value);
			}
			requested_compilations.clear();
		}

		for (Compilation *compilation : all_compilations) {
			if (compilation->claimed.exchange(true, std::memory_order_acq_rel)) {
				compilation->finished_semaphore.wait();
			}
			_forget_compilation(compilation);
		}
	}

public:
	void add_compiled_pipeline(uint32_t p_hash, RID p_pipeline) {
		compiled_queue_mutex.lock();
		compiled_queue.push_back({ p_hash, p_pipeline });
		compiled_queue_mutex.unlock();
	}

	// Start compilation of a pipeline ahead of time in the background. Returns true if the compilation was started, false if it wasn't required. Source is only used for collecting statistics.
	void compile_pipeline(const Key &p_key, uint32_t p_key_hash, RSE::PipelineSource p_source, bool p_high_priority) {
		DEV_ASSERT((creation_object != nullptr) && (creation_function != nullptr) && "Creation object and function was not set before attempting to compile a pipeline.");

		MutexLock local_lock(local_mutex);
		if (requested_compilations.has(p_key_hash)) {
			// Check if the pipeline was already submitted.
			return;
		}

		if (compilations_mutex != nullptr) {
			MutexLock compilations_lock(*compilations_mutex);
			compilations[p_source]++;
		}

#if PRINT_PIPELINE_COMPILATION_KEYS
		String source_name = "UNKNOWN";
		switch (p_source) {
			case RSE::PIPELINE_SOURCE_CANVAS:
				source_name = "CANVAS";
				break;
			case RSE::PIPELINE_SOURCE_MESH:
				source_name = "MESH";
				break;
			case RSE::PIPELINE_SOURCE_SURFACE:
				source_name = "SURFACE";
				break;
			case RSE::PIPELINE_SOURCE_DRAW:
				source_name = "DRAW";
				break;
			case RSE::PIPELINE_SOURCE_SPECIALIZATION:
				source_name = "SPECIALIZATION";
				break;
		}

		print_line("HASH:", p_key_hash, "SOURCE:", source_name);
#endif

		// Record the pipeline as submitted, a task can't be started for it again.
		Compilation *compilation = memnew(Compilation);
		compilation->map = this;
		compilation->key = p_key;
		compilation->key_hash = p_key_hash;
		requested_compilations.insert(p_key_hash, compilation);

		// Queue a background compilation task.
		compilation->task_id = WorkerThreadPool::get_singleton()->add_native_task(&PipelineHashMapRD::_compile_pipeline_task, compilation, p_high_priority, "PipelineCompilation");
	}

	// Only waits if no other thread is already doing it.
	void wait_for_pipeline(uint32_t p_key_hash) {
		Compilation *compilation = nullptr;
		{
			MutexLock local_lock(local_mutex);
			Compilation **compilation_ptr = requested_compilations.getptr(p_key_hash);
			if (compilation_ptr == nullptr) {
				// The pipeline was never submitted, we can't wait for it.
				return;
			}

			compilation = *compilation_ptr;
			if (compilation->awaited || compilation->finished.load(std::memory_order_acquire)) {
				return;
			}
			compilation->awaited = true;
			compilation->owners.fetch_add(1, std::memory_order_relaxed);
		}

		if (!compilation->claimed.exchange(true, std::memory_order_acq_rel)) {
			// The task hasn't started, and lots of other ones could be ahead of it. Compile the pipeline in this thread instead of waiting for all of them.
			_compile_pipeline(compilation);
			WorkerThreadPool::get_singleton()->detach_task(compilation->task_id);
		} else if (WorkerThreadPool::get_singleton()->wait_for_task_completion(compilation->task_id) != OK) {
			WorkerThreadPool::get_singleton()->detach_task(compilation->task_id);
		}
		_release_compilation(compilation);
	}

	// Retrieve a pipeline. It'll return an empty pipeline if it's not available yet, but it'll be guaranteed to succeed if 'wait for compilation' is true and stall as necessary. Source is just an optional number to aid debugging.
	RID get_pipeline(const Key &p_key, uint32_t p_key_hash, bool p_wait_for_compilation, RSE::PipelineSource p_source) {
		RBMap<uint32_t, RID>::Element *e = hash_map.find(p_key_hash);

		if (e == nullptr) {
			// Check if there's any new pipelines that need to be added and try again. This method triggers a mutex lock.
			if (_add_new_pipelines_to_map()) {
				e = hash_map.find(p_key_hash);
			}
		}

		if (e == nullptr) {
			// Request compilation. The method will ignore the request if it's already being compiled.
			compile_pipeline(p_key, p_key_hash, p_source, p_wait_for_compilation);

			if (p_wait_for_compilation) {
				wait_for_pipeline(p_key_hash);
				const bool finished = _is_compilation_finished(p_key_hash); // It isn't if another thread is already waiting for the pipeline.
				_add_new_pipelines_to_map();

				e = hash_map.find(p_key_hash);
				if (e != nullptr) {
					return e->value();
				} else {
					if (finished) {
						// Pipeline could not be compiled due to an internal error. Store an empty RID so compilation is not attempted again.
						hash_map[p_key_hash] = RID();
					}
					return RID();
				}
			} else {
				return RID();
			}
		} else {
			return e->value();
		}
	}

	// Delete all cached pipelines. Can stall if background compilation is in progress.
	void clear_pipelines() {
		_finish_all_compilations();
		_add_new_pipelines_to_map();

		for (KeyValue<uint32_t, RID> entry : hash_map) {
			RD::get_singleton()->free_rid(entry.value);
		}

		hash_map.clear();
	}

	// Delete the pipelines that were compiled for certain specialization constants, for when these aren't used anymore.
	// The ones of ubershaders get the constants while drawing, so they're still valid. They must be kept, because they're only
	// compiled in advance once, and drawing would have to wait for each of them otherwise.
	void clear_specialized_pipelines() {
		_add_new_pipelines_to_map();

		LocalVector<Compilation *> outdated_compilations;
		{
			MutexLock local_lock(local_mutex);
			for (const KeyValue<uint32_t, Compilation *> &key_value : requested_compilations) {
				Compilation *compilation = key_value.value;
				if (compilation->key.ubershader) {
					continue;
				}

				if (compilation->claimed.exchange(true, std::memory_order_acq_rel)) {
					RBMap<uint32_t, RID>::Element *e = hash_map.find(key_value.key);
					if (e == nullptr) {
						continue; // It's being compiled right now, so it's deleted the next time.
					}
					if (e->value().is_valid()) {
						RD::get_singleton()->free_rid(e->value());
					}
					hash_map.erase(e);
				}
				outdated_compilations.push_back(compilation);
			}

			for (Compilation *compilation : outdated_compilations) {
				requested_compilations.erase(compilation->key_hash);
			}
		}

		for (Compilation *compilation : outdated_compilations) {
			_forget_compilation(compilation);
		}
	}

	// Set the external pipeline compilations array to increase the counters on every time a pipeline is compiled.
	void set_compilations(uint32_t *p_compilations, Mutex *p_compilations_mutex) {
		compilations = p_compilations;
		compilations_mutex = p_compilations_mutex;
	}

	void set_creation_object_and_function(CreationClass *p_creation_object, CreationFunction p_creation_function) {
		creation_object = p_creation_object;
		creation_function = p_creation_function;
	}

	PipelineHashMapRD() {}

	~PipelineHashMapRD() {
		clear_pipelines();
	}
};
