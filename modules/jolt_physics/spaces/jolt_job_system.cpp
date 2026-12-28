/**************************************************************************/
/*  jolt_job_system.cpp                                                   */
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

#include "jolt_job_system.h"

#include "core/debugger/engine_debugger.h"
#include "core/object/worker_thread_pool.h"
#include "core/os/os.h"
#include "core/os/time.h"

#include <Jolt/Physics/PhysicsSettings.h>

void JoltJobSystem::Job::run() {
#ifdef DEBUG_ENABLED
	const uint64_t time_start = Time::get_singleton()->get_ticks_usec();
#endif

	Execute();

#ifdef DEBUG_ENABLED
	const uint64_t time_end = Time::get_singleton()->get_ticks_usec();
	const uint64_t time_elapsed = time_end - time_start;

	timings_lock.lock();
	timings_by_job[name] += time_elapsed;
	timings_lock.unlock();
#endif
}

JoltJobSystem::Job::Job(const char *p_name, JPH::ColorArg p_color, JPH::JobSystem *p_job_system, const JPH::JobSystem::JobFunction &p_job_function, JPH::uint32 p_dependency_count) :
		JPH::JobSystem::Job(p_name, p_color, p_job_system, p_job_function, p_dependency_count)
#ifdef DEBUG_ENABLED
		,
		name(p_name)
#endif
{
}

void JoltJobSystem::Job::push_completed(Job *p_job) {
	Job *prev_head = nullptr;

	do {
		prev_head = completed_head.load(std::memory_order_relaxed);
		p_job->completed_next = prev_head;
	} while (!completed_head.compare_exchange_weak(prev_head, p_job, std::memory_order_release, std::memory_order_relaxed));
}

JoltJobSystem::Job *JoltJobSystem::Job::pop_completed() {
	Job *prev_head = nullptr;

	do {
		prev_head = completed_head.load(std::memory_order_relaxed);
		if (prev_head == nullptr) {
			return nullptr;
		}
	} while (!completed_head.compare_exchange_weak(prev_head, prev_head->completed_next, std::memory_order_acquire, std::memory_order_relaxed));

	return prev_head;
}

void JoltJobSystem::_worker_function(void *p_user_data) {
	JoltJobSystem *job_system = static_cast<JoltJobSystem *>(p_user_data);

	job_system->queue_mutex.lock();
	job_system->worker_starting = false;

	while (!job_system->queued_jobs.is_empty()) {
		Job *job = job_system->queued_jobs[0];
		job_system->queued_jobs.remove_at(0);

		// Only a single worker is started at a time, so it's up to that one to start the next one when there is more to do.
		const bool start_worker = job_system->_should_start_worker(0);
		job_system->queue_mutex.unlock();

		if (start_worker) {
			job_system->_start_worker();
		}

		if (job->CanBeExecuted()) {
			job->run();
		}

		job->Release();

		job_system->queue_mutex.lock();
	}

	job_system->worker_count--;
	job_system->queue_mutex.unlock();
}

bool JoltJobSystem::_should_start_worker(uint32_t p_jobs_for_this_thread) {
	if (worker_starting || worker_count >= thread_count || queued_jobs.size() <= p_jobs_for_this_thread) {
		return false;
	}

	if (is_alone && OS::get_singleton()->get_ticks_usec() - wait_begin_time < MAX_TIME_ALONE_USEC) {
		return false;
	}

	uint32_t runnable_jobs = 0;
	for (const Job *job : queued_jobs) {
		if (job->CanBeExecuted()) {
			runnable_jobs++;
		}
	}

	if (runnable_jobs <= p_jobs_for_this_thread) {
		return false;
	}

	worker_starting = true;
	worker_count++;
	return true;
}

void JoltJobSystem::_start_worker() {
	// Ideally we would use Jolt's actual job name here, but a worker runs any number of jobs, so instead we use the same
	// cached description for all of them.
	static const String task_name("Jolt Physics");

	const int64_t task_id = WorkerThreadPool::get_singleton()->add_native_task(&_worker_function, this, true, task_name);

	MutexLock lock(queue_mutex);
	worker_tasks.push_back(task_id);
}

void JoltJobSystem::_enqueue_jobs(JPH::JobSystem::Job **p_jobs, JPH::uint p_job_count, uint32_t p_jobs_for_this_thread) {
	bool start_worker = false;

	{
		MutexLock lock(queue_mutex);

		for (JPH::uint i = 0; i < p_job_count; ++i) {
			Job *job = static_cast<Job *>(p_jobs[i]);
			job->AddRef();
			queued_jobs.push_back(job);
		}

		// While the space is still creating its jobs there's no point in starting any, as `WaitForJobs` will follow shortly.
		start_worker = waiting_for_jobs && _should_start_worker(p_jobs_for_this_thread);
	}

	if (start_worker) {
		_start_worker();
	}
}

int JoltJobSystem::GetMaxConcurrency() const {
	return thread_count;
}

JPH::JobHandle JoltJobSystem::CreateJob(const char *p_name, JPH::ColorArg p_color, const JPH::JobSystem::JobFunction &p_job_function, JPH::uint32 p_dependency_count) {
	Job *job = nullptr;

	while (true) {
		JPH::uint32 job_index = jobs.ConstructObject(p_name, p_color, this, p_job_function, p_dependency_count);

		if (job_index != JPH::FixedSizeFreeList<Job>::cInvalidObjectIndex) {
			job = &jobs.Get(job_index);
			break;
		}

		WARN_PRINT_ONCE("Jolt Physics job system exceeded the maximum number of jobs. This should not happen. Please report this. Waiting for jobs to become available...");

		OS::get_singleton()->delay_usec(100);

		_reclaim_jobs();
	}

	// This will increment the job's reference count, so must happen before we queue the job
	JPH::JobHandle job_handle(job);

	if (p_dependency_count == 0) {
		// The thread that creates a job usually has other things to do first, so leave the job to another thread.
		JPH::JobSystem::Job *base_job = job;
		_enqueue_jobs(&base_job, 1, 0);
	}

	return job_handle;
}

void JoltJobSystem::QueueJob(JPH::JobSystem::Job *p_job) {
	QueueJobs(&p_job, 1);
}

void JoltJobSystem::QueueJobs(JPH::JobSystem::Job **p_jobs, JPH::uint p_job_count) {
	// Jobs are queued at the end of the last job that they depend on, so this thread is about to be able to run one of them.
	// That's a lot faster than waking up another thread, which would often take longer than the job itself.
	_enqueue_jobs(p_jobs, p_job_count, 1);
}

void JoltJobSystem::WaitForJobs(JPH::JobSystem::Barrier *p_barrier) {
	bool start_worker = false;

	{
		MutexLock lock(queue_mutex);
		waiting_for_jobs = true;
		is_alone = is_short;
		wait_begin_time = OS::get_singleton()->get_ticks_usec();
		start_worker = _should_start_worker(1);
	}

	if (start_worker) {
		_start_worker();
	}

	JPH::JobSystemWithBarrier::WaitForJobs(p_barrier);

	MutexLock lock(queue_mutex);
	waiting_for_jobs = false;

	const uint64_t elapsed_time = OS::get_singleton()->get_ticks_usec() - wait_begin_time;
	if (is_alone && elapsed_time >= MAX_TIME_ALONE_USEC) {
		is_short = false;
		updates_since_long = 0;
	} else if (!is_alone) {
		// Try again without other threads, but not often if it keeps taking too long.
		updates_since_long++;
		is_short = updates_since_long >= UPDATES_BEFORE_RETRYING && elapsed_time < MAX_TIME_ALONE_USEC * 2;
	}

	// All jobs have been run now, so there's nothing left to do for any worker that is only just starting.
	for (Job *job : queued_jobs) {
		job->Release();
	}
	queued_jobs.clear();
}

void JoltJobSystem::FreeJob(JPH::JobSystem::Job *p_job) {
	Job::push_completed(static_cast<Job *>(p_job));
}

void JoltJobSystem::_reclaim_jobs() {
	while (Job *job = Job::pop_completed()) {
		jobs.DestructObject(job);
	}
}

JoltJobSystem::JoltJobSystem() :
		JPH::JobSystemWithBarrier(JPH::cMaxPhysicsBarriers),
		thread_count(MAX(1, WorkerThreadPool::get_singleton()->get_thread_count())) {
	jobs.Init(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsJobs);
}

JoltJobSystem::~JoltJobSystem() {
	// Workers can still start another one until they're done, so check again after each of them.
	while (true) {
		int64_t task_id = 0;

		{
			MutexLock lock(queue_mutex);
			if (worker_tasks.is_empty()) {
				break;
			}
			task_id = worker_tasks[worker_tasks.size() - 1];
			worker_tasks.resize(worker_tasks.size() - 1);
		}

		WorkerThreadPool::get_singleton()->wait_for_task_completion(task_id);
	}

	// The list of completed jobs outlives this job system, so don't leave any of its jobs in there.
	_reclaim_jobs();
}

void JoltJobSystem::pre_step() {
	// Nothing to do.
}

void JoltJobSystem::post_step() {
	_reclaim_jobs();

	// Workers that haven't finished yet will have nothing to do, so there's no need to wait for them.
	MutexLock lock(queue_mutex);
	for (uint32_t i = 0; i < worker_tasks.size();) {
		if (WorkerThreadPool::get_singleton()->is_task_completed(worker_tasks[i])) {
			WorkerThreadPool::get_singleton()->wait_for_task_completion(worker_tasks[i]);
			worker_tasks.remove_at_unordered(i);
		} else {
			i++;
		}
	}
}

#ifdef DEBUG_ENABLED

void JoltJobSystem::flush_timings() {
	const StringName profiler_name = SNAME("servers");

	EngineDebugger *engine_debugger = EngineDebugger::get_singleton();

	// The last jobs of the step can still be adding their time.
	timings_lock.lock();

	if (engine_debugger->is_profiling(profiler_name)) {
		Array timings;

		for (const KeyValue<const void *, uint64_t> &E : timings_by_job) {
			timings.push_back(static_cast<const char *>(E.key));
			timings.push_back(USEC_TO_SEC(E.value));
		}

		timings.push_front("physics_3d");

		engine_debugger->profiler_add_frame_data(profiler_name, timings);
	}

	for (KeyValue<const void *, uint64_t> &E : timings_by_job) {
		E.value = 0;
	}

	timings_lock.unlock();
}

#endif
