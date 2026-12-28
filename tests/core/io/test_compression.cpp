/**************************************************************************/
/*  test_compression.cpp                                                  */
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

TEST_FORCE_LINK(test_compression)

#include "core/math/random_pcg.h"
#include "core/templates/local_vector.h"

#include <zlib.h>

namespace TestCompression {

using Buffer = LocalVector<uint8_t>;
// Allocated with the exact size, so that sanitizers find any access outside of it. Used for all input and output pieces.
using ExactBuffer = TightLocalVector<uint8_t>;

static Buffer copy_data(const uint8_t *p_data, uint32_t p_size) {
	Buffer buffer;
	buffer.resize_uninitialized(p_size);
	if (p_size > 0) {
		memcpy(buffer.ptr(), p_data, p_size);
	}
	return buffer;
}

static Buffer deflate_data(const Buffer &p_data, int p_level, int p_strategy = Z_DEFAULT_STRATEGY) {
	z_stream stream = {};
	REQUIRE_EQ(deflateInit2(&stream, p_level, Z_DEFLATED, MAX_WBITS, 8, p_strategy), Z_OK);
	Buffer compressed;
	compressed.resize_uninitialized(deflateBound(&stream, p_data.size()));
	stream.next_in = const_cast<uint8_t *>(p_data.ptr());
	stream.avail_in = p_data.size();
	stream.next_out = compressed.ptr();
	stream.avail_out = compressed.size();
	REQUIRE_EQ(deflate(&stream, Z_FINISH), Z_STREAM_END);
	const uint32_t size = stream.total_out;
	REQUIRE_EQ(deflateEnd(&stream), Z_OK);
	return copy_data(compressed.ptr(), size);
}

// Decompress with pieces of the given sizes, each in its own allocation (0 for a single piece).
// Returns the last result of `inflate()`. The output is never larger than `p_max_size`.
static int inflate_data(const Buffer &p_compressed, uint32_t p_in_piece, uint32_t p_out_piece, uint32_t p_max_size, Buffer &r_data) {
	z_stream stream = {};
	REQUIRE_EQ(inflateInit(&stream), Z_OK);
	r_data.clear();

	uint32_t in_position = 0;
	ExactBuffer in;
	int result = Z_OK;
	while (result == Z_OK) {
		if (stream.avail_in == 0 && in_position < p_compressed.size()) {
			const uint32_t in_size = MIN(p_in_piece ? p_in_piece : p_compressed.size(), p_compressed.size() - in_position);
			in.reset();
			in.resize_uninitialized(in_size);
			memcpy(in.ptr(), p_compressed.ptr() + in_position, in_size);
			in_position += in_size;
			stream.next_in = in.ptr();
			stream.avail_in = in_size;
		}

		const uint32_t out_size = MIN(p_out_piece ? p_out_piece : p_max_size, p_max_size - r_data.size());
		ExactBuffer out;
		out.resize_uninitialized(out_size);
		uint8_t empty = 0;
		stream.next_out = out_size > 0 ? out.ptr() : &empty;
		stream.avail_out = out_size;

		// Without any progress, the result is `Z_BUF_ERROR`.
		result = inflate(&stream, Z_NO_FLUSH);
		for (uint32_t i = 0; i < out_size - stream.avail_out; i++) {
			r_data.push_back(out[i]);
		}
	}
	inflateEnd(&stream);
	return result;
}

static bool is_same(const Buffer &p_a, const Buffer &p_b) {
	return p_a.size() == p_b.size() && (p_a.is_empty() || memcmp(p_a.ptr(), p_b.ptr(), p_a.size()) == 0);
}

// Alternates random bytes with matches of the given distance.
static void add_match(Buffer &r_data, RandomPCG &p_random, uint32_t p_distance, uint32_t p_length) {
	for (uint32_t i = 0; i < p_distance; i++) {
		r_data.push_back(p_random.rand());
	}
	for (uint32_t i = 0; i < p_length; i++) {
		const uint8_t value = r_data[r_data.size() - p_distance];
		r_data.push_back(value);
	}
}

static Buffer create_mixed_data(RandomPCG &p_random, uint32_t p_size) {
	Buffer data;
	while (data.size() < p_size) {
		switch (p_random.rand(4)) {
			case 0: { // Incompressible.
				for (uint32_t i = p_random.rand(400); i > 0; i--) {
					data.push_back(p_random.rand());
				}
			} break;
			case 1: { // Literals with short codes.
				for (uint32_t i = p_random.rand(400); i > 0; i--) {
					data.push_back('a' + p_random.rand(5));
				}
			} break;
			case 2: { // Close matches, which usually overlap.
				add_match(data, p_random, 1 + p_random.rand(40), 3 + p_random.rand(600));
			} break;
			case 3: { // Matches anywhere in the window.
				if (data.is_empty()) {
					break;
				}
				const uint32_t distance = 1 + p_random.rand(MIN(data.size(), 32768u));
				for (uint32_t i = 3 + p_random.rand(300); i > 0; i--) {
					const uint8_t value = data[data.size() - distance];
					data.push_back(value);
				}
			} break;
		}
	}
	return data;
}

TEST_CASE("[Compression] Inflate matches of all short distances and all lengths") {
	RandomPCG random(1);
	for (uint32_t distance = 1; distance <= 40; distance++) {
		Buffer data;
		for (uint32_t length = 3; length <= 258; length++) {
			add_match(data, random, distance, length);
		}

		const Buffer compressed = deflate_data(data, 9);
		CHECK_LT(compressed.size(), data.size());

		Buffer decompressed;
		CHECK_EQ(inflate_data(compressed, 0, 0, data.size(), decompressed), Z_STREAM_END);
		CHECK_MESSAGE(is_same(data, decompressed), "Distance ", distance, " should give the same data.");
		// The matches also have to be copied out of the window, and to the end of the output.
		CHECK_EQ(inflate_data(compressed, 0, 300 + distance, data.size(), decompressed), Z_STREAM_END);
		CHECK_MESSAGE(is_same(data, decompressed), "Distance ", distance, " should give the same data in pieces.");
	}
}

TEST_CASE("[Compression] Inflate with small pieces") {
	RandomPCG random(2);
	const uint32_t pieces[] = { 0, 1, 2, 5, 6, 7, 8, 9, 15, 64, 257, 258, 259, 266, 1000, 32768 };
	for (int level = 0; level <= 9; level += 3) {
		const Buffer data = create_mixed_data(random, 50000);
		const Buffer compressed = deflate_data(data, level, level == 6 ? Z_FIXED : Z_DEFAULT_STRATEGY);
		for (const uint32_t in_piece : pieces) {
			for (const uint32_t out_piece : pieces) {
				Buffer decompressed;
				CHECK_EQ(inflate_data(compressed, in_piece, out_piece, data.size(), decompressed), Z_STREAM_END);
				CHECK_MESSAGE(is_same(data, decompressed), "Level ", level, " with pieces of ", in_piece, " and ", out_piece, " bytes should give the same data.");
			}
		}
	}
}

TEST_CASE("[Compression] Inflate truncated data") {
	RandomPCG random(3);
	const Buffer data = create_mixed_data(random, 3000);
	const Buffer compressed = deflate_data(data, 6);
	bool all_failed = true;
	bool all_same_start = true;
	for (uint32_t size = 0; size < compressed.size(); size++) {
		const Buffer truncated = copy_data(compressed.ptr(), size);
		Buffer decompressed;
		all_failed = all_failed && inflate_data(truncated, 0, 0, data.size(), decompressed) == Z_BUF_ERROR;
		all_same_start = all_same_start && decompressed.size() <= data.size() && (decompressed.is_empty() || memcmp(decompressed.ptr(), data.ptr(), decompressed.size()) == 0);
	}
	CHECK(all_failed);
	CHECK(all_same_start);

	// Not enough space for the output.
	Buffer decompressed;
	CHECK_EQ(inflate_data(compressed, 0, 0, data.size() - 1, decompressed), Z_BUF_ERROR);
	CHECK_EQ(decompressed.size(), data.size() - 1);
}

TEST_CASE("[Compression] Inflate corrupted data") {
	RandomPCG random(4);
	const Buffer data = create_mixed_data(random, 3000);
	const Buffer compressed = deflate_data(data, 6);
	int undetected = 0;
	for (int i = 0; i < 3000; i++) {
		Buffer corrupted = copy_data(compressed.ptr(), compressed.size());
		for (uint32_t k = 1 + random.rand(3); k > 0; k--) {
			corrupted[random.rand(corrupted.size())] ^= 1 << random.rand(8);
		}
		if (is_same(corrupted, compressed)) {
			continue;
		}
		Buffer decompressed;
		const int result = inflate_data(corrupted, i % 3 == 0 ? 100 : 0, i % 5 == 0 ? 300 : 0, data.size() * 2, decompressed);
		if (result == Z_STREAM_END && !is_same(data, decompressed)) {
			undetected++;
		}
	}
	CHECK_MESSAGE(undetected == 0, "Corrupted data should fail, or still give the same data.");
}

} // namespace TestCompression
