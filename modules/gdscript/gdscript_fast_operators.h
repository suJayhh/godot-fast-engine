/**************************************************************************/
/*  gdscript_fast_operators.h                                             */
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

// Operators which are executed right in the VM when the types of both operands are known at compile time,
// instead of going through a pointer to the validated evaluator.
//
// The bytecode is the same as the one for `OPCODE_OPERATOR_VALIDATED`, except for the opcode itself.
//
// On top of that, each operator has variants which also take care of the instruction coming right after it, when
// it's one that consumes the result. That second instruction is still present in the bytecode (it's just skipped),
// so jumping to it keeps working.

// clang-format off

// Parameters: name, operator, type of the left operand, type of the right operand, type of the result, expression.
#define GDSCRIPT_FAST_ARITHMETIC_OPERATORS(X) \
	X(ADD_INT_INT, OP_ADD, INT, INT, INT, l + r) \
	X(ADD_FLOAT_FLOAT, OP_ADD, FLOAT, FLOAT, FLOAT, l + r) \
	X(ADD_INT_FLOAT, OP_ADD, INT, FLOAT, FLOAT, l + r) \
	X(ADD_FLOAT_INT, OP_ADD, FLOAT, INT, FLOAT, l + r) \
	X(ADD_VECTOR2_VECTOR2, OP_ADD, VECTOR2, VECTOR2, VECTOR2, l + r) \
	X(ADD_VECTOR3_VECTOR3, OP_ADD, VECTOR3, VECTOR3, VECTOR3, l + r) \
	X(SUBTRACT_INT_INT, OP_SUBTRACT, INT, INT, INT, l - r) \
	X(SUBTRACT_FLOAT_FLOAT, OP_SUBTRACT, FLOAT, FLOAT, FLOAT, l - r) \
	X(SUBTRACT_INT_FLOAT, OP_SUBTRACT, INT, FLOAT, FLOAT, l - r) \
	X(SUBTRACT_FLOAT_INT, OP_SUBTRACT, FLOAT, INT, FLOAT, l - r) \
	X(SUBTRACT_VECTOR2_VECTOR2, OP_SUBTRACT, VECTOR2, VECTOR2, VECTOR2, l - r) \
	X(SUBTRACT_VECTOR3_VECTOR3, OP_SUBTRACT, VECTOR3, VECTOR3, VECTOR3, l - r) \
	X(MULTIPLY_INT_INT, OP_MULTIPLY, INT, INT, INT, l * r) \
	X(MULTIPLY_FLOAT_FLOAT, OP_MULTIPLY, FLOAT, FLOAT, FLOAT, l * r) \
	X(MULTIPLY_INT_FLOAT, OP_MULTIPLY, INT, FLOAT, FLOAT, l * r) \
	X(MULTIPLY_FLOAT_INT, OP_MULTIPLY, FLOAT, INT, FLOAT, l * r) \
	X(MULTIPLY_VECTOR2_FLOAT, OP_MULTIPLY, VECTOR2, FLOAT, VECTOR2, l * r) \
	X(MULTIPLY_VECTOR3_FLOAT, OP_MULTIPLY, VECTOR3, FLOAT, VECTOR3, l * r) \
	X(MULTIPLY_FLOAT_VECTOR2, OP_MULTIPLY, FLOAT, VECTOR2, VECTOR2, l * r) \
	X(MULTIPLY_FLOAT_VECTOR3, OP_MULTIPLY, FLOAT, VECTOR3, VECTOR3, l * r) \
	X(DIVIDE_FLOAT_FLOAT, OP_DIVIDE, FLOAT, FLOAT, FLOAT, l / r) \
	X(DIVIDE_INT_FLOAT, OP_DIVIDE, INT, FLOAT, FLOAT, l / r) \
	X(DIVIDE_FLOAT_INT, OP_DIVIDE, FLOAT, INT, FLOAT, l / r) \
	X(BIT_AND_INT_INT, OP_BIT_AND, INT, INT, INT, l & r) \
	X(BIT_OR_INT_INT, OP_BIT_OR, INT, INT, INT, l | r) \
	X(BIT_XOR_INT_INT, OP_BIT_XOR, INT, INT, INT, l ^ r)

// Same as above, but these have to check the right operand before evaluating the expression.
#define GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(X) \
	X(DIVIDE_INT_INT, OP_DIVIDE, INT, INT, INT, l / r) \
	X(MODULE_INT_INT, OP_MODULE, INT, INT, INT, l % r)

// Parameters: name, operator, type of the left operand, type of the right operand, expression.
#define GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, m_left, m_right) \
	X(EQUAL_##m_left##_##m_right, OP_EQUAL, m_left, m_right, l == r) \
	X(NOT_EQUAL_##m_left##_##m_right, OP_NOT_EQUAL, m_left, m_right, l != r) \
	X(LESS_##m_left##_##m_right, OP_LESS, m_left, m_right, l < r) \
	X(LESS_EQUAL_##m_left##_##m_right, OP_LESS_EQUAL, m_left, m_right, l <= r) \
	X(GREATER_##m_left##_##m_right, OP_GREATER, m_left, m_right, l > r) \
	X(GREATER_EQUAL_##m_left##_##m_right, OP_GREATER_EQUAL, m_left, m_right, l >= r)

#define GDSCRIPT_FAST_COMPARISON_OPERATORS(X) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, INT, INT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, FLOAT, FLOAT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, INT, FLOAT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, FLOAT, INT)

// clang-format on

// Packed arrays, whose elements can be accessed directly when both the array and the index have a known type.
//
// The bytecode is the same as the one for `OPCODE_GET_INDEXED_VALIDATED` and `OPCODE_SET_INDEXED_VALIDATED`.

// Parameters: name (also the type of the array), type of the element, type of the variant for the element.
#define GDSCRIPT_FAST_PACKED_ARRAYS(X) \
	X(PACKED_BYTE_ARRAY, uint8_t, INT) \
	X(PACKED_INT32_ARRAY, int32_t, INT) \
	X(PACKED_INT64_ARRAY, int64_t, INT) \
	X(PACKED_FLOAT32_ARRAY, float, FLOAT) \
	X(PACKED_FLOAT64_ARRAY, double, FLOAT) \
	X(PACKED_VECTOR2_ARRAY, Vector2, VECTOR2) \
	X(PACKED_VECTOR3_ARRAY, Vector3, VECTOR3) \
	X(PACKED_COLOR_ARRAY, Color, COLOR)

#define GDSCRIPT_FAST_PACKED_ARRAY_OPCODES(X, m_name) \
	X(OPCODE_GET_INDEXED_FAST_##m_name) \
	X(OPCODE_SET_INDEXED_FAST_##m_name) \
	X(OPCODE_GET_SIZE_FAST_##m_name)

// Helpers to list all the opcodes, both for the enum and the jump table of the VM.
#define GDSCRIPT_FAST_ARITHMETIC_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name##_ASSIGN)

#define GDSCRIPT_FAST_COMPARISON_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name##_JUMP_IF) \
	X(OPCODE_OPERATOR_FAST_##m_name##_JUMP_IF_NOT)
