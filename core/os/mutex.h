/**************************************************************************/
/*  mutex.h                                                               */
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

#include "core/os/address_wait.h"
#include "core/typedefs.h"

#ifdef MINGW_ENABLED
#define MINGW_STDTHREAD_REDUNDANCY_WARNING
#include <thirdparty/mingw-std-threads/mingw.mutex.h>
#define THREADING_NAMESPACE mingw_stdthread
#else
#include <mutex>
#define THREADING_NAMESPACE std
#endif

#if defined(WINDOWS_ENABLED) && defined(_MSC_VER)
#include <intrin.h>
#endif

#ifdef THREADS_ENABLED

#if FAST_LOCKS_ENABLED

// Recursive mutex with the uncontended case inlined.
// Locking takes one atomic operation, unlocking takes another one, and recursive locking takes none.
class FastRecursiveMutex {
	enum State : uint32_t {
		STATE_UNLOCKED,
		STATE_LOCKED,
		STATE_LOCKED_WITH_WAITERS,
	};

	std::atomic<uint32_t> state{ STATE_UNLOCKED };
	uint32_t recursion = 0; // Only accessed by the owner.
	std::atomic<const void *> owner{ nullptr };

#if !(defined(WINDOWS_ENABLED) && ((defined(_M_X64) && defined(_MSC_VER) && !defined(_M_ARM64EC)) || defined(__x86_64__)))
	inline static thread_local char thread_marker = 0;
#endif

	// Any non-null address that's different for every running thread.
	static _ALWAYS_INLINE_ const void *_get_thread_marker() {
#if defined(WINDOWS_ENABLED) && defined(_M_X64) && defined(_MSC_VER) && !defined(_M_ARM64EC)
		return (const void *)__readgsqword(0x30); // Thread environment block.
#elif defined(WINDOWS_ENABLED) && defined(__x86_64__)
		// GCC emulates `thread_local` on Windows, which takes a function call.
		const void *teb;
		__asm__("movq %%gs:0x30, %0" : "=r"(teb));
		return teb;
#else
		return &thread_marker;
#endif
	}

	void _lock_contended();

public:
	_ALWAYS_INLINE_ void lock() {
		const void *self = _get_thread_marker();
		// Only this thread can store its own marker, so a relaxed load is enough to know whether it's the owner.
		if (owner.load(std::memory_order_relaxed) == self) {
			recursion++;
			return;
		}
		uint32_t expected = STATE_UNLOCKED;
		if (unlikely(!state.compare_exchange_strong(expected, STATE_LOCKED, std::memory_order_acquire, std::memory_order_relaxed))) {
			_lock_contended();
		}
		owner.store(self, std::memory_order_relaxed);
	}

	_ALWAYS_INLINE_ bool try_lock() {
		const void *self = _get_thread_marker();
		if (owner.load(std::memory_order_relaxed) == self) {
			recursion++;
			return true;
		}
		uint32_t expected = STATE_UNLOCKED;
		if (!state.compare_exchange_strong(expected, STATE_LOCKED, std::memory_order_acquire, std::memory_order_relaxed)) {
			return false;
		}
		owner.store(self, std::memory_order_relaxed);
		return true;
	}

	_ALWAYS_INLINE_ void unlock() {
		if (recursion) {
			recursion--;
			return;
		}
		owner.store(nullptr, std::memory_order_relaxed);
		if (unlikely(state.exchange(STATE_UNLOCKED, std::memory_order_release) == STATE_LOCKED_WITH_WAITERS)) {
			AddressWait::wake_one(&state);
		}
	}

	constexpr FastRecursiveMutex() {}
	FastRecursiveMutex(const FastRecursiveMutex &) = delete;
	FastRecursiveMutex &operator=(const FastRecursiveMutex &) = delete;
};

using StdRecursiveMutex = FastRecursiveMutex;

#else // !FAST_LOCKS_ENABLED

using StdRecursiveMutex = THREADING_NAMESPACE::recursive_mutex;

#endif // FAST_LOCKS_ENABLED

template <typename MutexT>
class MutexLock;

template <typename StdMutexT>
class MutexImpl {
	friend class MutexLock<MutexImpl<StdMutexT>>;

	using StdMutexType = StdMutexT;

	mutable StdMutexT mutex;

public:
	_ALWAYS_INLINE_ void lock() const {
		mutex.lock();
	}

	_ALWAYS_INLINE_ void unlock() const {
		mutex.unlock();
	}

	_ALWAYS_INLINE_ bool try_lock() const {
		return mutex.try_lock();
	}
};

template <typename MutexT>
class [[nodiscard]] MutexLock {
	mutable THREADING_NAMESPACE::unique_lock<typename MutexT::StdMutexType> lock;

public:
	explicit MutexLock(const MutexT &p_mutex) :
			lock(p_mutex.mutex) {}

	// Clarification: all the funny syntax is needed so this function exists only for binary mutexes.
	template <typename T = MutexT>
	_ALWAYS_INLINE_ THREADING_NAMESPACE::unique_lock<THREADING_NAMESPACE::mutex> &_get_lock(
			typename std::enable_if<std::is_same<T, THREADING_NAMESPACE::mutex>::value> * = nullptr) const {
		return lock;
	}

	_ALWAYS_INLINE_ void temp_relock() const {
		lock.lock();
	}

	_ALWAYS_INLINE_ void temp_unlock() const {
		lock.unlock();
	}

	// TODO: Implement a `try_temp_relock` if needed (will also need a dummy method below).
};

using Mutex = MutexImpl<StdRecursiveMutex>; // Recursive, for general use
using BinaryMutex = MutexImpl<THREADING_NAMESPACE::mutex>; // Non-recursive, handle with care

extern template class MutexImpl<StdRecursiveMutex>;
extern template class MutexImpl<THREADING_NAMESPACE::mutex>;
extern template class MutexLock<MutexImpl<StdRecursiveMutex>>;
extern template class MutexLock<MutexImpl<THREADING_NAMESPACE::mutex>>;

#else // No threads.

class MutexImpl {
	mutable THREADING_NAMESPACE::mutex mutex;

public:
	void lock() const {}
	void unlock() const {}
	bool try_lock() const { return true; }
};

template <typename MutexT>
class [[nodiscard]] MutexLock {
public:
	MutexLock(const MutexT &p_mutex) {}

	void temp_relock() const {}
	void temp_unlock() const {}
};

using Mutex = MutexImpl;
using BinaryMutex = MutexImpl;

#endif // THREADS_ENABLED
