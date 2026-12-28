/**************************************************************************/
/*  number_text.h                                                         */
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

#include "core/string/ustring.h"

// Puts together texts with up to four numbers on the stack, so that only the result allocates memory.
class NumberText {
	// No number has more characters than the largest double written with all of its digits.
	char buffer[4 * 336];
	int length = 0;

	_FORCE_INLINE_ void _add(const char *p_text, int p_length) {
		memcpy(buffer + length, p_text, p_length);
		length += p_length;
	}
	void _add(const String &p_number);

public:
	template <size_t LEN>
	_FORCE_INLINE_ NumberText &add(const char (&p_text)[LEN]) {
		_add(p_text, LEN - 1);
		return *this;
	}
	NumberText &add_int(int64_t p_num);
	NumberText &add_num(double p_num, int p_decimals); // Like `String::num()`.
	// Like `String::num_real()`, so the numbers of type `float` have fewer digits.
	NumberText &add_real(double p_num, bool p_trailing);
	NumberText &add_real(float p_num, bool p_trailing);

	_FORCE_INLINE_ Span<char> get_span() const { return Span<char>(buffer, length); }
	_FORCE_INLINE_ operator String() const { return String::ascii(get_span()); }
};
