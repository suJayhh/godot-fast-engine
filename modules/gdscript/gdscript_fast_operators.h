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
//
// When the types aren't known at compile time, `OPCODE_OPERATOR` replaces itself by the guarded version of the same
// instruction the first time that it runs. It checks the types of the operands and goes back to the generic operator
// if they aren't the ones that it expects.

// clang-format off

// Parameters: name, operator, type of the left operand, type of the right operand (`NIL` for unary operators), type of the result, expression.
#define GDSCRIPT_FAST_NUMBER_ARITHMETIC_OPERATORS(X) \
	X(ADD_INT_INT, OP_ADD, INT, INT, INT, l + r) \
	X(ADD_FLOAT_FLOAT, OP_ADD, FLOAT, FLOAT, FLOAT, l + r) \
	X(ADD_INT_FLOAT, OP_ADD, INT, FLOAT, FLOAT, l + r) \
	X(ADD_FLOAT_INT, OP_ADD, FLOAT, INT, FLOAT, l + r) \
	X(SUBTRACT_INT_INT, OP_SUBTRACT, INT, INT, INT, l - r) \
	X(SUBTRACT_FLOAT_FLOAT, OP_SUBTRACT, FLOAT, FLOAT, FLOAT, l - r) \
	X(SUBTRACT_INT_FLOAT, OP_SUBTRACT, INT, FLOAT, FLOAT, l - r) \
	X(SUBTRACT_FLOAT_INT, OP_SUBTRACT, FLOAT, INT, FLOAT, l - r) \
	X(MULTIPLY_INT_INT, OP_MULTIPLY, INT, INT, INT, l * r) \
	X(MULTIPLY_FLOAT_FLOAT, OP_MULTIPLY, FLOAT, FLOAT, FLOAT, l * r) \
	X(MULTIPLY_INT_FLOAT, OP_MULTIPLY, INT, FLOAT, FLOAT, l * r) \
	X(MULTIPLY_FLOAT_INT, OP_MULTIPLY, FLOAT, INT, FLOAT, l * r) \
	X(DIVIDE_FLOAT_FLOAT, OP_DIVIDE, FLOAT, FLOAT, FLOAT, l / r) \
	X(DIVIDE_INT_FLOAT, OP_DIVIDE, INT, FLOAT, FLOAT, l / r) \
	X(DIVIDE_FLOAT_INT, OP_DIVIDE, FLOAT, INT, FLOAT, l / r) \
	X(BIT_AND_INT_INT, OP_BIT_AND, INT, INT, INT, l & r) \
	X(BIT_OR_INT_INT, OP_BIT_OR, INT, INT, INT, l | r) \
	X(BIT_XOR_INT_INT, OP_BIT_XOR, INT, INT, INT, l ^ r) \
	X(SHIFT_LEFT_INT_INT, OP_SHIFT_LEFT, INT, INT, INT, l << r) \
	X(SHIFT_RIGHT_INT_INT, OP_SHIFT_RIGHT, INT, INT, INT, l >> r) \
	X(NEGATE_INT, OP_NEGATE, INT, NIL, INT, -l) \
	X(NEGATE_FLOAT, OP_NEGATE, FLOAT, NIL, FLOAT, -l) \
	X(BIT_NEGATE_INT, OP_BIT_NEGATE, INT, NIL, INT, ~l)

#define GDSCRIPT_FAST_VECTOR_ARITHMETIC_OPERATORS(X) \
	X(ADD_VECTOR2_VECTOR2, OP_ADD, VECTOR2, VECTOR2, VECTOR2, l + r) \
	X(ADD_VECTOR2I_VECTOR2I, OP_ADD, VECTOR2I, VECTOR2I, VECTOR2I, l + r) \
	X(ADD_VECTOR3_VECTOR3, OP_ADD, VECTOR3, VECTOR3, VECTOR3, l + r) \
	X(SUBTRACT_VECTOR2_VECTOR2, OP_SUBTRACT, VECTOR2, VECTOR2, VECTOR2, l - r) \
	X(SUBTRACT_VECTOR2I_VECTOR2I, OP_SUBTRACT, VECTOR2I, VECTOR2I, VECTOR2I, l - r) \
	X(SUBTRACT_VECTOR3_VECTOR3, OP_SUBTRACT, VECTOR3, VECTOR3, VECTOR3, l - r) \
	X(MULTIPLY_VECTOR2_FLOAT, OP_MULTIPLY, VECTOR2, FLOAT, VECTOR2, l * r) \
	X(MULTIPLY_VECTOR3_FLOAT, OP_MULTIPLY, VECTOR3, FLOAT, VECTOR3, l * r) \
	X(MULTIPLY_FLOAT_VECTOR2, OP_MULTIPLY, FLOAT, VECTOR2, VECTOR2, l * r) \
	X(MULTIPLY_FLOAT_VECTOR3, OP_MULTIPLY, FLOAT, VECTOR3, VECTOR3, l * r) \
	X(DIVIDE_VECTOR2_FLOAT, OP_DIVIDE, VECTOR2, FLOAT, VECTOR2, l / r) \
	X(DIVIDE_VECTOR3_FLOAT, OP_DIVIDE, VECTOR3, FLOAT, VECTOR3, l / r) \
	X(NEGATE_VECTOR2, OP_NEGATE, VECTOR2, NIL, VECTOR2, -l) \
	X(NEGATE_VECTOR3, OP_NEGATE, VECTOR3, NIL, VECTOR3, -l)

#define GDSCRIPT_FAST_ARITHMETIC_OPERATORS(X) \
	GDSCRIPT_FAST_NUMBER_ARITHMETIC_OPERATORS(X) \
	GDSCRIPT_FAST_VECTOR_ARITHMETIC_OPERATORS(X)

// Same as above, but these have to check the right operand before evaluating the expression.
#define GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(X) \
	X(DIVIDE_INT_INT, OP_DIVIDE, INT, INT, INT, l / r) \
	X(MODULE_INT_INT, OP_MODULE, INT, INT, INT, l % r)

// Parameters: name, operator, type of the left operand, type of the right operand, expression.
#define GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, m_left, m_right) \
	X(EQUAL_##m_left##_##m_right, OP_EQUAL, m_left, m_right, l == r) \
	X(NOT_EQUAL_##m_left##_##m_right, OP_NOT_EQUAL, m_left, m_right, l != r)

#define GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, m_left, m_right) \
	GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, m_left, m_right) \
	X(LESS_##m_left##_##m_right, OP_LESS, m_left, m_right, l < r) \
	X(LESS_EQUAL_##m_left##_##m_right, OP_LESS_EQUAL, m_left, m_right, l <= r) \
	X(GREATER_##m_left##_##m_right, OP_GREATER, m_left, m_right, l > r) \
	X(GREATER_EQUAL_##m_left##_##m_right, OP_GREATER_EQUAL, m_left, m_right, l >= r)

#define GDSCRIPT_FAST_NUMBER_COMPARISON_OPERATORS(X) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, INT, INT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, FLOAT, FLOAT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, INT, FLOAT) \
	GDSCRIPT_FAST_COMPARISON_OPERATORS_FOR(X, FLOAT, INT) \
	GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, BOOL, BOOL) \
	X(NOT_BOOL, OP_NOT, BOOL, NIL, !l)

#define GDSCRIPT_FAST_OTHER_COMPARISON_OPERATORS(X) \
	GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, VECTOR2I, VECTOR2I) \
	GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, STRING, STRING) \
	GDSCRIPT_FAST_EQUALITY_OPERATORS_FOR(X, STRING_NAME, STRING_NAME)

#define GDSCRIPT_FAST_COMPARISON_OPERATORS(X) \
	GDSCRIPT_FAST_NUMBER_COMPARISON_OPERATORS(X) \
	GDSCRIPT_FAST_OTHER_COMPARISON_OPERATORS(X)

// Comparisons of objects with other objects or with null, in any order. Whether there's an object is only known when running,
// so there are only guarded versions of these.
// Parameters: name, operator, whether the result is true if both are the same.
#define GDSCRIPT_OBJECT_EQUALITY_OPERATORS(X) \
	X(EQUAL_OBJECT, OP_EQUAL, true) \
	X(NOT_EQUAL_OBJECT, OP_NOT_EQUAL, false)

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

// Packed arrays which can be iterated over.

// Parameters: name, type of the element, how to get the array, type of the variant for the element, type in C++ of its value, and how to get it.
#define GDSCRIPT_PACKED_ARRAY_ITERATIONS(X) \
	X(BYTE, uint8_t, get_byte_array, INT, int64_t, get_int) \
	X(INT32, int32_t, get_int32_array, INT, int64_t, get_int) \
	X(INT64, int64_t, get_int64_array, INT, int64_t, get_int) \
	X(FLOAT32, float, get_float32_array, FLOAT, double, get_float) \
	X(FLOAT64, double, get_float64_array, FLOAT, double, get_float) \
	X(STRING, String, get_string_array, STRING, String, get_string) \
	X(VECTOR2, Vector2, get_vector2_array, VECTOR2, Vector2, get_vector2) \
	X(VECTOR3, Vector3, get_vector3_array, VECTOR3, Vector3, get_vector3) \
	X(COLOR, Color, get_color_array, COLOR, Color, get_color) \
	X(VECTOR4, Vector4, get_vector4_array, VECTOR4, Vector4, get_vector4)

// Members of the types which are made of a few numbers of the same type (e.g. `x` of a `Vector2`), right inside of the variant.
//
// The bytecode is the same as the one for `OPCODE_GET_NAMED_VALIDATED` and `OPCODE_SET_NAMED_VALIDATED`, except that
// it has the position of the number instead of the index of the getter or setter.

// Parameters: name, type of the number, type of the variant for the number.
#define GDSCRIPT_FAST_COMPONENTS(X) \
	X(REAL, real_t, FLOAT) \
	X(INT32, int32_t, INT)

#define GDSCRIPT_FAST_COMPONENT_OPCODES(X, m_name) \
	X(OPCODE_GET_COMPONENT_##m_name) \
	X(OPCODE_SET_COMPONENT_##m_name)

// Concatenation of two strings. Appends the right one to the left one when that one is replaced by the result or isn't
// going to be used anymore, instead of copying it over and over when building long strings.
//
// The bytecode is the same as the one for `OPCODE_OPERATOR_VALIDATED`, or `OPCODE_OPERATOR` for the guarded one.

// Parameters: name, amount of integers the instruction takes, whether the left operand isn't used anymore, whether the types have to be checked.
#define GDSCRIPT_STRING_CONCATENATIONS(X) \
	X(OPERATOR_FAST_ADD_STRING_STRING, 5, false, false) \
	X(OPERATOR_FAST_APPEND_STRING, 5, true, false) \
	X(OPERATOR_GUARDED_ADD_STRING_STRING, GENERIC_OPERATOR_SIZE, false, true)

#define GDSCRIPT_STRING_CONCATENATION_OPCODES(X, m_name) \
	X(OPCODE_##m_name) \
	X(OPCODE_##m_name##_ASSIGN)

// Helpers to list all the opcodes, both for the enum and the jump table of the VM.
#define GDSCRIPT_FAST_ARITHMETIC_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name##_ASSIGN)

#define GDSCRIPT_FAST_COMPARISON_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name) \
	X(OPCODE_OPERATOR_FAST_##m_name##_JUMP_IF) \
	X(OPCODE_OPERATOR_FAST_##m_name##_JUMP_IF_NOT)

#define GDSCRIPT_GUARDED_ARITHMETIC_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_GUARDED_##m_name) \
	X(OPCODE_OPERATOR_GUARDED_##m_name##_ASSIGN)

#define GDSCRIPT_GUARDED_COMPARISON_OPCODES(X, m_name) \
	X(OPCODE_OPERATOR_GUARDED_##m_name) \
	X(OPCODE_OPERATOR_GUARDED_##m_name##_JUMP_IF) \
	X(OPCODE_OPERATOR_GUARDED_##m_name##_JUMP_IF_NOT)
