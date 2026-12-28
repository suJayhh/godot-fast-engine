/**************************************************************************/
/*  array_internal.h                                                      */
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

#include "core/templates/safe_refcount.h"
#include "core/templates/vector.h"
#include "core/variant/array.h"
#include "core/variant/container_type_validate.h"
#include "core/variant/variant.h"

struct ArrayPrivate {
	SafeRefCount refcount;
	Vector<Variant> array;
	Variant *read_only = nullptr; // If enabled, a pointer is used to a temporary value that is used to return read-only values.
	ContainerTypeValidate typed;

	ArrayPrivate() {}
	ArrayPrivate(std::initializer_list<Variant> p_init) :
			array(p_init) {}
};

// Access to the elements of an array without any function calls, for the scripting language.
class ArrayInternal {
public:
	_FORCE_INLINE_ static const Vector<Variant> &get_elements(const Array &p_array) { return p_array._p->array; }
	_FORCE_INLINE_ static const ContainerTypeValidate &get_type(const Array &p_array) { return p_array._p->typed; }

	// Adds elements to a new array, which are empty regardless of its type. A valid value has to be assigned to all of them.
	_FORCE_INLINE_ static Variant *create_elements(Array &r_array, int p_size) {
		Vector<Variant> &elements = r_array._p->array;
		elements.resize_initialized(p_size);
		return elements.ptrw();
	}

	// The elements, if values of this type can be assigned to them without any further checks nor conversions. Otherwise it's null.
	_FORCE_INLINE_ static Vector<Variant> *get_elements_to_assign(const Array &p_array, Variant::Type p_type) {
		ArrayPrivate *p = p_array._p;
		const Variant::Type element_type = p->typed.type;
		if (likely(!p->read_only && (element_type == Variant::NIL || (element_type == p_type && element_type != Variant::OBJECT)))) {
			return &p->array;
		}
		return nullptr;
	}
};
