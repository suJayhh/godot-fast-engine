/**************************************************************************/
/*  mutex.cpp                                                             */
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

#include "mutex.h"

#if FAST_LOCKS_ENABLED

void FastRecursiveMutex::_lock_contended() {
	// What the lock protects tends to be tiny, so it's worth looking for a moment before going to sleep.
	for (int i = 0; i < 50; i++) {
		AddressWait::relax();
		if (state.load(std::memory_order_relaxed) == STATE_UNLOCKED) {
			uint32_t expected = STATE_UNLOCKED;
			if (state.compare_exchange_strong(expected, STATE_LOCKED, std::memory_order_acquire, std::memory_order_relaxed)) {
				return;
			}
		}
	}

	// From here on the state must say that there are waiters, also once this thread owns the mutex, since there can be others.
	while (state.exchange(STATE_LOCKED_WITH_WAITERS, std::memory_order_acquire) != STATE_UNLOCKED) {
		AddressWait::wait(&state, STATE_LOCKED_WITH_WAITERS);
	}
}

#endif // FAST_LOCKS_ENABLED

static Mutex _global_mutex;

void _global_lock() {
	_global_mutex.lock();
}

void _global_unlock() {
	_global_mutex.unlock();
}

#ifdef THREADS_ENABLED

template class MutexImpl<StdRecursiveMutex>;
template class MutexImpl<THREADING_NAMESPACE::mutex>;
template class MutexLock<MutexImpl<StdRecursiveMutex>>;
template class MutexLock<MutexImpl<THREADING_NAMESPACE::mutex>>;

#endif
