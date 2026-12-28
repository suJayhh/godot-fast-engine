/**
 * \file sha_x86.h
 *
 * \brief SHA-1 and SHA-256 with the SHA extensions of x86-64 processors
 *
 * \warning These functions are only for internal use by other library
 *          functions; you must not call them directly.
 */
/*
 *  Copyright The Mbed TLS Contributors
 *  SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#ifndef MBEDTLS_SHA_X86_H
#define MBEDTLS_SHA_X86_H

/* The headers of Clang don't have the SHA extensions when it's used instead of MSVC, unless they're enabled for all of the code. */
#if (defined(__x86_64__) && defined(__GNUC__)) || (defined(_M_X64) && defined(_MSC_VER) && !defined(__clang__) && !defined(_M_ARM64EC))
#define MBEDTLS_SHA_X86_HAVE_CODE

#include <immintrin.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__GNUC__)
#include <cpuid.h>
#define MBEDTLS_SHA_X86_TARGET __attribute__((target("sha,sse4.1,ssse3")))
#else
#include <intrin.h>
#define MBEDTLS_SHA_X86_TARGET
#endif

static int mbedtls_sha_x86_determine_support(void)
{
    /* Leaf 1 has SSSE3 and SSE 4.1, leaf 7 has the SHA extensions. */
    const unsigned int leaf1_c = (1u << 9) | (1u << 19);
    const unsigned int leaf7_b = 1u << 29;
#if defined(__GNUC__)
    unsigned int a, b, c, d;
    if (!__get_cpuid(1, &a, &b, &c, &d) || (c & leaf1_c) != leaf1_c) {
        return 0;
    }
    if (!__get_cpuid_count(7, 0, &a, &b, &c, &d)) {
        return 0;
    }
    return (b & leaf7_b) != 0;
#else
    int info[4];
    __cpuid(info, 0);
    if (info[0] < 7) {
        return 0;
    }
    __cpuid(info, 1);
    if (((unsigned int) info[2] & leaf1_c) != leaf1_c) {
        return 0;
    }
    __cpuidex(info, 7, 0);
    return ((unsigned int) info[1] & leaf7_b) != 0;
#endif
}

static inline int mbedtls_sha_x86_has_support(void)
{
    /* 0 when it isn't known yet, 1 when it isn't supported, and 2 when it is.
     * All of the threads would get the same value, so it doesn't matter when several of them do. */
    static volatile int support = 0;
    int value = support;

    if (value == 0) {
        value = mbedtls_sha_x86_determine_support() ? 2 : 1;
        support = value;
    }

    return value == 2;
}

#endif /* x86-64 */

#endif /* MBEDTLS_SHA_X86_H */
