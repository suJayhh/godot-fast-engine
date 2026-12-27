/**************************************************************************/
/*  rw_lock.cpp                                                           */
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

#include "rw_lock.h"

#if FAST_LOCKS_ENABLED

static constexpr int SPIN_COUNT = 50;

void RWLock::_read_lock_contended() const {
	for (int i = 0; i < SPIN_COUNT; i++) {
		AddressWait::relax();
		if (read_try_lock()) {
			return;
		}
	}

	while (!read_try_lock()) {
		uint32_t current = state.load(std::memory_order_relaxed);
		if (!(current & FLAG_WRITER)) {
			continue; // Unlocked in the meantime.
		}
		if (!(current & FLAG_WAITERS) && !state.compare_exchange_strong(current, current | FLAG_WAITERS, std::memory_order_relaxed)) {
			continue; // The state changed, look again.
		}
		AddressWait::wait(&state, current | FLAG_WAITERS);
	}
}

void RWLock::_write_lock_contended() {
	for (int i = 0; i < SPIN_COUNT; i++) {
		AddressWait::relax();
		if (write_try_lock()) {
			return;
		}
	}

	while (!write_try_lock()) {
		uint32_t current = state.load(std::memory_order_relaxed);
		if (!(current & ~uint32_t(FLAG_WAITERS))) {
			continue; // Unlocked in the meantime.
		}
		if (!(current & FLAG_WAITERS) && !state.compare_exchange_strong(current, current | FLAG_WAITERS, std::memory_order_relaxed)) {
			continue; // The state changed, look again.
		}
		AddressWait::wait(&state, current | FLAG_WAITERS);
	}
}

void RWLock::_wake_waiters() const {
	// Everybody gets to try again, and sets the flag again before going back to sleep.
	// A thread that was about to sleep notices that the value is no longer the one that it saw.
	state.fetch_and(~uint32_t(FLAG_WAITERS), std::memory_order_relaxed);
	AddressWait::wake_all(&state);
}

#endif // FAST_LOCKS_ENABLED
