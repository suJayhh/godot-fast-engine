/**************************************************************************/
/*  test_worker_thread_pool.cpp                                           */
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

#include "tests/test_macros.h"

TEST_FORCE_LINK(test_worker_thread_pool)

#include "core/object/callable_mp.h"
#include "core/object/worker_thread_pool.h"
#include "core/os/os.h"
#include "core/os/semaphore.h"

namespace TestWorkerThreadPool {

static LocalVector<SafeNumeric<int>> counter;
static SafeFlag exit;

static void static_test(void *p_arg) {
	counter[(uint64_t)p_arg].increment();
	counter[0].add(2);
}
static void static_callable_test() {
	counter[0].sub(2);
}
TEST_CASE("[WorkerThreadPool] Process threads using individual tasks") {
	for (int iterations = 0; iterations < 500; iterations++) {
		const int count = Math::pow(2.0f, Math::random(0.0f, 5.0f));
		const bool low_priority = Math::rand() % 2;

		LocalVector<WorkerThreadPool::TaskID> tasks1;
		LocalVector<WorkerThreadPool::TaskID> tasks2;
		tasks1.resize(count);
		tasks2.resize(count);

		counter.clear();
		counter.resize(count);
		for (int i = 0; i < count; i++) {
			tasks1[i] = WorkerThreadPool::get_singleton()->add_native_task(static_test, (void *)(uintptr_t)i, low_priority);
			tasks2[i] = WorkerThreadPool::get_singleton()->add_task(callable_mp_static(static_callable_test), !low_priority);
		}
		for (int i = 0; i < count; i++) {
			WorkerThreadPool::get_singleton()->wait_for_task_completion(tasks1[i]);
			WorkerThreadPool::get_singleton()->wait_for_task_completion(tasks2[i]);
		}

		bool all_run_once = true;
		for (int i = 0; i < count; i++) {
			//Reduce number of check messages
			all_run_once &= counter[i].get() == 1;
		}
		CHECK(all_run_once);
	}
}

static void static_group_test(void *p_arg, uint32_t p_index) {
	counter[p_index].increment();
	counter[0].add((uintptr_t)p_arg);
}
static void static_callable_group_test(uint32_t p_index) {
	counter[p_index].increment();
	counter[0].sub(2);
}
static void static_detached_test(void *p_arg) {
	static_cast<Semaphore *>(p_arg)->post();
}

TEST_CASE("[WorkerThreadPool] Tasks nobody waits for free themselves") {
	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	Semaphore done;
	const int count = 1000;
	bool all_freed = true;
	LocalVector<WorkerThreadPool::TaskID> tasks;
	for (int i = 0; i < count; i++) {
		tasks.push_back(pool->add_native_task(static_detached_test, &done, i % 2 == 0));
		if (i % 3 == 0) {
			// This one is likely to have finished already.
			while (!pool->is_task_completed(tasks[i])) {
				OS::get_singleton()->delay_usec(1);
			}
		}
		pool->detach_task(tasks[i]);
	}
	for (int i = 0; i < count; i++) {
		done.wait();
	}

	// The last ones could still be about to end.
	WorkerThreadPool::GroupID group = pool->add_native_group_task([](void *, uint32_t) { OS::get_singleton()->delay_usec(1000); }, nullptr, pool->get_thread_count() * 2, -1, true);
	pool->wait_for_group_task_completion(group);
	ERR_PRINT_OFF;
	for (WorkerThreadPool::TaskID task : tasks) {
		all_freed &= pool->wait_for_task_completion(task) == ERR_INVALID_PARAMETER;
	}
	ERR_PRINT_ON;
	CHECK(all_freed);
	CHECK_FALSE(done.try_wait()); // None of them ran more than once.
}

TEST_CASE("[WorkerThreadPool] Process elements using group tasks") {
	for (int iterations = 0; iterations < 500; iterations++) {
		const int count = Math::pow(2.0f, Math::random(0.0f, 5.0f));
		const int tasks = Math::pow(2.0f, Math::random(0.0f, 5.0f));
		const bool low_priority = Math::rand() % 2;

		counter.clear();
		counter.resize(count);
		WorkerThreadPool::GroupID group1 = WorkerThreadPool::get_singleton()->add_native_group_task(static_group_test, (void *)2, count, tasks, !low_priority);
		WorkerThreadPool::GroupID group2 = WorkerThreadPool::get_singleton()->add_group_task(callable_mp_static(static_callable_group_test), count, tasks, low_priority);
		WorkerThreadPool::get_singleton()->wait_for_group_task_completion(group1);
		WorkerThreadPool::get_singleton()->wait_for_group_task_completion(group2);

		bool all_run_once = true;
		for (int i = 0; i < count; i++) {
			//Reduce number of check messages
			all_run_once &= counter[i].get() == 2;
		}
		CHECK(all_run_once);
	}
}

struct GroupTaskRunner {
	LocalVector<SafeNumeric<int>> elements;
	int added = 0;

	void process(uint32_t p_index, int p_amount) {
		elements[p_index].add(p_amount);
	}

	bool run(int p_count) {
		elements.clear();
		elements.resize(p_count);
		added = 0;
		for (int amount = 1; amount < 4; amount++) {
			WorkerThreadPool::get_singleton()->run_template_group_task(this, &GroupTaskRunner::process, amount, p_count);
			added += amount;
			// All the elements must have been processed at this point, so there's no need to wait.
			for (const SafeNumeric<int> &element : elements) {
				if (element.get() != added) {
					return false;
				}
			}
		}
		return true;
	}
};

static SafeNumeric<int> failed_runs;

static void static_run_group_test(void *p_arg) {
	GroupTaskRunner runner;
	if (!runner.run((uintptr_t)p_arg)) {
		failed_runs.increment();
	}
}

TEST_CASE("[WorkerThreadPool] Process elements in the calling thread too") {
	SUBCASE("From a thread outside of the pool") {
		bool all_run_once = true;
		for (int count = 0; count < 600; count++) {
			GroupTaskRunner runner;
			all_run_once &= runner.run(count);
		}
		CHECK(all_run_once);
	}

	SUBCASE("From many threads, mixed with other tasks") {
		failed_runs.set(0);
		for (int iterations = 0; iterations < 500; iterations++) {
			const int count = Math::pow(2.0f, Math::random(0.0f, 5.0f));

			counter.clear();
			counter.resize(count);
			LocalVector<WorkerThreadPool::TaskID> tasks;
			for (int i = 0; i < count; i++) {
				tasks.push_back(WorkerThreadPool::get_singleton()->add_native_task(static_run_group_test, (void *)(uintptr_t)(Math::rand() % 100), Math::rand() % 2));
			}
			WorkerThreadPool::GroupID group = WorkerThreadPool::get_singleton()->add_native_group_task(static_group_test, (void *)0, count, -1, Math::rand() % 2);

			GroupTaskRunner runner;
			if (!runner.run(Math::rand() % 300)) {
				failed_runs.increment();
			}

			WorkerThreadPool::get_singleton()->wait_for_group_task_completion(group);
			for (const WorkerThreadPool::TaskID &task : tasks) {
				WorkerThreadPool::get_singleton()->wait_for_task_completion(task);
			}

			for (const SafeNumeric<int> &element : counter) {
				if (element.get() != 1) {
					failed_runs.increment();
				}
			}
		}
		CHECK(failed_runs.get() == 0);
	}
}

static void static_test_daemon(void *p_arg) {
	while (!exit.is_set()) {
		counter[0].add(1);
		WorkerThreadPool::get_singleton()->yield();
	}
}

static void static_busy_task(void *p_arg) {
	while (!exit.is_set()) {
		OS::get_singleton()->delay_usec(1);
	}
}

static void static_legit_task(void *p_arg) {
	*((bool *)p_arg) = counter[0].get() > 0;
	counter[1].add(1);
}

TEST_CASE("[WorkerThreadPool] Run a yielding daemon as the only hope for other tasks to run") {
	exit.clear();
	counter.clear();
	counter.resize(2);

	WorkerThreadPool::TaskID daemon_task_id = WorkerThreadPool::get_singleton()->add_native_task(static_test_daemon, nullptr, true);

	int num_threads = WorkerThreadPool::get_singleton()->get_thread_count();

	// Keep all the other threads busy.
	LocalVector<WorkerThreadPool::TaskID> task_ids;
	for (int i = 0; i < num_threads - 1; i++) {
		task_ids.push_back(WorkerThreadPool::get_singleton()->add_native_task(static_busy_task, nullptr, true));
	}

	LocalVector<WorkerThreadPool::TaskID> legit_task_ids;
	LocalVector<bool> legit_task_needed_yield;
	int legit_tasks_count = num_threads * 4;
	legit_task_needed_yield.resize(legit_tasks_count);
	for (int i = 0; i < legit_tasks_count; i++) {
		legit_task_needed_yield[i] = false;
		task_ids.push_back(WorkerThreadPool::get_singleton()->add_native_task(static_legit_task, &legit_task_needed_yield[i], i >= legit_tasks_count / 2));
	}

	while (counter[1].get() != legit_tasks_count) {
		OS::get_singleton()->delay_usec(1);
	}

	exit.set();
	for (uint32_t i = 0; i < task_ids.size(); i++) {
		WorkerThreadPool::get_singleton()->wait_for_task_completion(task_ids[i]);
	}
	WorkerThreadPool::get_singleton()->notify_yield_over(daemon_task_id);
	WorkerThreadPool::get_singleton()->wait_for_task_completion(daemon_task_id);

	CHECK_MESSAGE(counter[0].get() > 0, "Daemon task should have looped at least once.");
	CHECK_MESSAGE(counter[1].get() == legit_tasks_count, "All legit tasks should have been able to run.");

	bool all_needed_yield = true;
	for (int i = 0; i < legit_tasks_count; i++) {
		if (!legit_task_needed_yield[i]) {
			all_needed_yield = false;
			break;
		}
	}
	CHECK_MESSAGE(all_needed_yield, "All legit tasks should have needed the daemon yielding to run.");
}

static void static_slow_task(void *p_arg) {
	OS::get_singleton()->delay_usec(10000);
	((SafeNumeric<uint32_t> *)p_arg)->increment();
}

TEST_CASE("[WorkerThreadPool] Exit while low priority tasks are waiting for their turn") {
	// Not the singleton, since that one is needed by the other tests.
	WorkerThreadPool *pool = memnew(WorkerThreadPool(false));
	pool->init(4, 0.25); // Only one thread at a time can run low priority tasks.

	SafeNumeric<uint32_t> completed;
	for (int i = 0; i < 4; i++) {
		pool->add_native_task(static_slow_task, &completed, false);
	}
	OS::get_singleton()->delay_usec(2000);

	// This waits for the threads to have nothing left to do, so it must neither hang nor leave tasks behind.
	pool->exit_languages_threads();
	CHECK(completed.get() == 4);

	pool->finish();
	memdelete(pool);
}

} // namespace TestWorkerThreadPool
