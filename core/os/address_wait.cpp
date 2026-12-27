/**************************************************************************/
/*  address_wait.cpp                                                      */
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

#include "address_wait.h"

#if FAST_LOCKS_ENABLED

#ifdef WINDOWS_ENABLED
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <climits>
#endif

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#include <immintrin.h>
#endif

static_assert(sizeof(std::atomic<uint32_t>) == sizeof(uint32_t));

#ifdef WINDOWS_ENABLED

void AddressWait::wait(std::atomic<uint32_t> *p_address, uint32_t p_value) {
	WaitOnAddress(p_address, &p_value, sizeof(uint32_t), INFINITE);
}

void AddressWait::wake_one(std::atomic<uint32_t> *p_address) {
	WakeByAddressSingle(p_address);
}

void AddressWait::wake_all(std::atomic<uint32_t> *p_address) {
	WakeByAddressAll(p_address);
}

#else // Linux.

#if !defined(SYS_futex) && defined(SYS_futex_time64)
#define SYS_futex SYS_futex_time64 // Recent 32-bit platforms. It doesn't matter here, since there are no timeouts.
#endif

static void _futex(std::atomic<uint32_t> *p_address, int p_operation, uint32_t p_value) {
	// Locking and unlocking are not expected to modify this.
	const int previous_errno = errno;
	syscall(SYS_futex, (uint32_t *)p_address, p_operation, p_value, nullptr, nullptr, 0);
	errno = previous_errno;
}

void AddressWait::wait(std::atomic<uint32_t> *p_address, uint32_t p_value) {
	_futex(p_address, FUTEX_WAIT_PRIVATE, p_value);
}

void AddressWait::wake_one(std::atomic<uint32_t> *p_address) {
	_futex(p_address, FUTEX_WAKE_PRIVATE, 1);
}

void AddressWait::wake_all(std::atomic<uint32_t> *p_address) {
	_futex(p_address, FUTEX_WAKE_PRIVATE, INT_MAX);
}

#endif // WINDOWS_ENABLED

void AddressWait::relax() {
#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
	_mm_pause();
#elif defined(__aarch64__) && defined(__GNUC__)
	__asm__ __volatile__("yield");
#endif
}

#endif // FAST_LOCKS_ENABLED
