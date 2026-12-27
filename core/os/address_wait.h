/**************************************************************************/
/*  address_wait.h                                                        */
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

#include "core/typedefs.h"

// Sleeping until a 32-bit value in memory changes (`futex()` on Linux, `WaitOnAddress()` on Windows),
// which is what is needed to build locks whose uncontended case is inlined.
// On other platforms, the locks fall back to the ones from the standard library.
#if defined(THREADS_ENABLED) && (defined(__linux__) || defined(WINDOWS_ENABLED)) && !defined(TSAN_ENABLED) && !defined(__SANITIZE_THREAD__)
#define FAST_LOCKS_ENABLED 1
#else
#define FAST_LOCKS_ENABLED 0
#endif

#if FAST_LOCKS_ENABLED

#include <atomic>
#include <cstdint>

class AddressWait {
public:
	// Sleeps if the value is still the given one. It can also return early, so the condition has to be checked in a loop.
	static void wait(std::atomic<uint32_t> *p_address, uint32_t p_value);
	static void wake_one(std::atomic<uint32_t> *p_address);
	static void wake_all(std::atomic<uint32_t> *p_address);
	// Tells the CPU that this is a spin-wait loop.
	static void relax();
};

#endif // FAST_LOCKS_ENABLED
