/**************************************************************************/
/*  test_crypto_core.cpp                                                  */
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

TEST_FORCE_LINK(test_crypto_core)

#include "core/crypto/crypto_core.h"

namespace TestCryptoCore {

TEST_CASE("[CryptoCore] Base64 gives back the bytes that were encoded") {
	Vector<uint8_t> bytes;
	for (int size = 0; size < 200; size++) {
		const CharString text = CryptoCore::b64_encode_str(bytes.ptr(), size).ascii();

		Vector<uint8_t> decoded;
		decoded.resize(size + 1);
		decoded.write[size] = 123;
		size_t length = 0;
		// The buffer has the exact size, so nothing after it may be written.
		CHECK(CryptoCore::b64_decode(decoded.ptrw(), size, &length, (const uint8_t *)text.get_data(), text.length()) == OK);
		CHECK(length == (size_t)size);
		CHECK(decoded[size] == 123);
		decoded.resize(size);
		CHECK(decoded == bytes);

		bytes.push_back((size * 167 + 13) & 0xff);
	}
}

TEST_CASE("[CryptoCore] Base64 can have line breaks") {
	const char *text = "QUJDREVGR0hJSktMTU5PUFFSU1RVVldYWVphYmNkZWZn\r\naGlqa2xtbm9wcXJzdHV2d3h5ejAxMjM0NTY3ODk=\n";
	uint8_t decoded[80] = {};
	size_t length = 0;
	CHECK(CryptoCore::b64_decode(decoded, sizeof(decoded), &length, (const uint8_t *)text, strlen(text)) == OK);
	CHECK(String::ascii(Span<char>((const char *)decoded, length)) == "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789");
}

TEST_CASE("[CryptoCore] Base64 with an invalid character anywhere is an error") {
	const char *valid = "QUJDREVGR0hJSktMTU5PUFFSU1RVVldYWVphYmNkZWZnaGlqa2xtbm9wcXJzdHV2";
	uint8_t decoded[80] = {};
	for (size_t i = 0; i < strlen(valid); i++) {
		for (const char invalid : { '-', '_', '*', '@', '[', '`', '{', '\xff' }) {
			CharString text(valid);
			text[i] = invalid;
			size_t length = 0;
			CHECK(CryptoCore::b64_decode(decoded, sizeof(decoded), &length, (const uint8_t *)text.get_data(), text.length()) != OK);
		}
	}
}

} // namespace TestCryptoCore
