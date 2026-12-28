/* inffast.h -- header to use inffast.c
 * Copyright (C) 1995-2003, 2010 Mark Adler
 * For conditions of distribution and use, see copyright notice in zlib.h
 */

/* WARNING: this file should *not* be used by applications. It is
   part of the implementation of the compression library and is
   subject to change. Applications should only use zlib.h.
 */

void ZLIB_INTERNAL inflate_fast(z_streamp strm, unsigned start);

/* -- GODOT start -- */
/* On 64-bit little-endian platforms the input is read 8 bytes at a time. */
#if (defined(_MSC_VER) && defined(_WIN64)) || \
    (defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && \
     defined(__SIZEOF_POINTER__) && __SIZEOF_POINTER__ == 8)
#  define INFLATE_WIDE_HOLD
#  define INFLATE_FAST_MIN_HAVE 8
#else
#  define INFLATE_FAST_MIN_HAVE 6
#endif
/* -- GODOT end -- */
