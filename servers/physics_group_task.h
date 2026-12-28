/**************************************************************************/
/*  physics_group_task.h                                                  */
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
#include "core/os/os.h"

// Runs one of the phases of the physics steps, that can be split between threads.
// Awakening other threads takes longer than processing just a few constraints, so the calling thread starts alone,
// unless the phase took longer than that in the last steps. The results can't depend on which of the threads processes each element.
class PhysicsGroupTask {
	static constexpr uint64_t MAX_TIME_ALONE_USEC = 100;
	static constexpr uint32_t STEPS_BEFORE_RETRYING = 30;

	uint32_t steps_since_long = STEPS_BEFORE_RETRYING;
	bool is_short = true;

	template <typename C, typename M>
	struct Remaining {
		C *instance;
		M method;
		uint32_t offset;

		void process(uint32_t p_index, void *p_userdata) {
			(instance->*method)(offset + p_index, p_userdata);
		}
	};

public:
	template <typename C, typename M>
	void run(C *p_instance, M p_method, uint32_t p_elements, const String &p_description) {
		if (p_elements == 0) {
			return;
		}

		OS *os = OS::get_singleton();
		const uint64_t begin_time = os->get_ticks_usec();

		uint32_t processed = 0;
		if (is_short) {
			while (processed < p_elements) {
				(p_instance->*p_method)(processed, nullptr);
				processed++;
				if (os->get_ticks_usec() - begin_time >= MAX_TIME_ALONE_USEC) {
					break;
				}
			}
			if (processed == p_elements) {
				return;
			}
			is_short = false;
			steps_since_long = 0;
		}

		if (processed == 0) {
			WorkerThreadPool::get_singleton()->run_template_group_task(p_instance, p_method, nullptr, p_elements, p_description);
		} else {
			Remaining<C, M> remaining = { p_instance, p_method, processed };
			WorkerThreadPool::get_singleton()->run_template_group_task(&remaining, &Remaining<C, M>::process, nullptr, p_elements - processed, p_description);
		}

		// Try again without other threads, but not often if it keeps taking too long.
		steps_since_long++;
		is_short = steps_since_long >= STEPS_BEFORE_RETRYING && os->get_ticks_usec() - begin_time < MAX_TIME_ALONE_USEC * 2;
	}
};
