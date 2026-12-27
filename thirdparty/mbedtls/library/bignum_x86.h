/**
 * \file bignum_x86.h
 *
 * \brief Multiple precision arithmetic with the ADX and BMI2 extensions of
 *        x86-64 processors
 *
 * \warning These functions are only for internal use by other library
 *          functions; you must not call them directly.
 */
/*
 *  Copyright The Mbed TLS Contributors
 *  SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#ifndef MBEDTLS_BIGNUM_X86_H
#define MBEDTLS_BIGNUM_X86_H

#if defined(__x86_64__) && defined(__GNUC__) && defined(MBEDTLS_HAVE_ASM) && defined(MBEDTLS_HAVE_INT64)
#define MBEDTLS_BIGNUM_X86_HAVE_CODE

#include <cpuid.h>
#include <stddef.h>
#include <stdint.h>

static inline int mbedtls_bignum_x86_has_support(void)
{
    /* 0 when it isn't known yet, 1 when it isn't supported, and 2 when it is.
     * All of the threads would get the same value, so it doesn't matter when several of them do. */
    static volatile int support = 0;
    int value = support;

    if (value == 0) {
        const unsigned int leaf7_b = (1u << 8) | (1u << 19); /* BMI2 and ADX. */
        unsigned int a, b, c, d;
        value = (__get_cpuid_count(7, 0, &a, &b, &c, &d) && (b & leaf7_b) == leaf7_b) ? 2 : 1;
        support = value;
    }

    return value == 2;
}

/* Adds 8 limbs of s multiplied by b, and the carry, to d. Returns the new carry.
 * There are two carry chains, one to add the high part of the previous multiplication, and the other one to add d.
 * Its timing doesn't depend on any of the values. */
static inline uint64_t mbedtls_bignum_x86_muladdc_x8(uint64_t *d, const uint64_t *s, uint64_t b, uint64_t carry)
{
    uint64_t low, high;

#define MBEDTLS_BIGNUM_X86_LIMB(offset, previous_high, new_high)    \
    "mulxq " offset "(%[s]), %[low], %[" new_high "]\n\t"           \
    "adcxq %[" previous_high "], %[low]\n\t"                        \
    "adoxq " offset "(%[d]), %[low]\n\t"                            \
    "movq %[low], " offset "(%[d])\n\t"

    __asm__ __volatile__ (
        "xorl %k[low], %k[low]\n\t" /* Clear both of the carry flags. */
        MBEDTLS_BIGNUM_X86_LIMB("0", "carry", "high")
        MBEDTLS_BIGNUM_X86_LIMB("8", "high", "carry")
        MBEDTLS_BIGNUM_X86_LIMB("16", "carry", "high")
        MBEDTLS_BIGNUM_X86_LIMB("24", "high", "carry")
        MBEDTLS_BIGNUM_X86_LIMB("32", "carry", "high")
        MBEDTLS_BIGNUM_X86_LIMB("40", "high", "carry")
        MBEDTLS_BIGNUM_X86_LIMB("48", "carry", "high")
        MBEDTLS_BIGNUM_X86_LIMB("56", "high", "carry")
        "movl $0, %k[low]\n\t"
        "adcxq %[low], %[carry]\n\t"
        "adoxq %[low], %[carry]\n\t"
        : [low] "=&r" (low), [high] "=&r" (high), [carry] "+&r" (carry)
        : [d] "r" (d), [s] "r" (s), "d" (b)
        : "cc", "memory");

#undef MBEDTLS_BIGNUM_X86_LIMB

    return carry;
}

#endif /* x86-64 */

#endif /* MBEDTLS_BIGNUM_X86_H */
