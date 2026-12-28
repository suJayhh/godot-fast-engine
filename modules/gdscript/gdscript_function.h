/**************************************************************************/
/*  gdscript_function.h                                                   */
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

#include "gdscript_fast_operators.h"
#include "gdscript_utility_functions.h"

#include "core/object/ref_counted.h"
#include "core/object/script_language.h"
#include "core/os/prefetch.h"
#include "core/os/thread.h"
#include "core/string/string_name.h"
#include "core/templates/pair.h"
#include "core/templates/self_list.h"
#include "core/variant/variant.h"

class CallableCustomBind;
class GDScriptInstance;
class GDScript;

class GDScriptDataType {
	bool _is_container_element_type(const ContainerTypeValidate &p_type, int p_index) const;

public:
	Vector<GDScriptDataType> container_element_types;

	enum Kind {
		VARIANT, // Can be any type.
		BUILTIN,
		NATIVE,
		SCRIPT,
		GDSCRIPT,
	};

	Kind kind = VARIANT;

	Variant::Type builtin_type = Variant::NIL;
	StringName native_type;
	Script *script_type = nullptr;
	Ref<Script> script_type_ref;

	_FORCE_INLINE_ bool has_type() const { return kind != VARIANT; }

	bool is_type(const Variant &p_variant, bool p_allow_implicit_conversion = false) const;

	bool can_contain_object() const {
		if (kind == BUILTIN) {
			switch (builtin_type) {
				case Variant::ARRAY:
					if (has_container_element_type(0)) {
						return container_element_types[0].can_contain_object();
					}
					return true;
				case Variant::DICTIONARY:
					if (has_container_element_types()) {
						return get_container_element_type_or_variant(0).can_contain_object() || get_container_element_type_or_variant(1).can_contain_object();
					}
					return true;
				case Variant::NIL:
				case Variant::OBJECT:
					return true;
				default:
					return false;
			}
		}
		return true;
	}

	void set_container_element_type(int p_index, const GDScriptDataType &p_element_type) {
		ERR_FAIL_COND(p_index < 0);
		while (p_index >= container_element_types.size()) {
			container_element_types.push_back(GDScriptDataType());
		}
		container_element_types.write[p_index] = GDScriptDataType(p_element_type);
	}

	GDScriptDataType get_container_element_type(int p_index) const {
		ERR_FAIL_INDEX_V(p_index, container_element_types.size(), GDScriptDataType());
		return container_element_types[p_index];
	}

	GDScriptDataType get_container_element_type_or_variant(int p_index) const {
		if (p_index < 0 || p_index >= container_element_types.size()) {
			return GDScriptDataType();
		}
		return container_element_types[p_index];
	}

	bool has_container_element_type(int p_index) const {
		return p_index >= 0 && p_index < container_element_types.size();
	}

	bool has_container_element_types() const {
		return !container_element_types.is_empty();
	}

	GDScriptDataType() = default;

	bool operator==(const GDScriptDataType &p_other) const {
		return kind == p_other.kind &&
				builtin_type == p_other.builtin_type &&
				native_type == p_other.native_type &&
				(script_type == p_other.script_type || script_type_ref == p_other.script_type_ref) &&
				container_element_types == p_other.container_element_types;
	}

	bool operator!=(const GDScriptDataType &p_other) const {
		return !(*this == p_other);
	}

	void operator=(const GDScriptDataType &p_other) {
		kind = p_other.kind;
		builtin_type = p_other.builtin_type;
		native_type = p_other.native_type;
		script_type = p_other.script_type;
		script_type_ref = p_other.script_type_ref;
		container_element_types = p_other.container_element_types;
	}

	GDScriptDataType(const GDScriptDataType &p_other) {
		*this = p_other;
	}

	~GDScriptDataType() {}
};

// MSVC stops optimizing functions which are too large, and doesn't share the stack between their variables anymore. That makes each call of a
// GDScript function need many times as much of it, so recursive scripts would crash. The simple operators, which are most of the code, are
// moved to functions of their own there. Other compilers don't have this limit, and can jump from each instruction right to the next one.
#if defined(_MSC_VER) && !defined(__clang__)
#define GDSCRIPT_SEPARATE_OPERATORS
#endif

class GDScriptFunction {
public:
	enum Opcode {
		OPCODE_OPERATOR,
		OPCODE_OPERATOR_VALIDATED,
	// clang-format off
#define LIST_OPCODE(m_opcode) m_opcode,
#define LIST_ARITHMETIC(m_name, ...) GDSCRIPT_FAST_ARITHMETIC_OPCODES(LIST_OPCODE, m_name)
#define LIST_COMPARISON(m_name, ...) GDSCRIPT_FAST_COMPARISON_OPCODES(LIST_OPCODE, m_name)
		GDSCRIPT_FAST_ARITHMETIC_OPERATORS(LIST_ARITHMETIC)
		GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(LIST_ARITHMETIC)
		GDSCRIPT_FAST_COMPARISON_OPERATORS(LIST_COMPARISON)
#define LIST_GUARDED_ARITHMETIC(m_name, ...) GDSCRIPT_GUARDED_ARITHMETIC_OPCODES(LIST_OPCODE, m_name)
#define LIST_GUARDED_COMPARISON(m_name, ...) GDSCRIPT_GUARDED_COMPARISON_OPCODES(LIST_OPCODE, m_name)
		GDSCRIPT_FAST_ARITHMETIC_OPERATORS(LIST_GUARDED_ARITHMETIC)
		GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(LIST_GUARDED_ARITHMETIC)
		GDSCRIPT_FAST_COMPARISON_OPERATORS(LIST_GUARDED_COMPARISON)
		GDSCRIPT_OBJECT_EQUALITY_OPERATORS(LIST_GUARDED_COMPARISON)
#undef LIST_GUARDED_ARITHMETIC
#undef LIST_GUARDED_COMPARISON
#define LIST_PACKED_ARRAY(m_name, ...) GDSCRIPT_FAST_PACKED_ARRAY_OPCODES(LIST_OPCODE, m_name)
		GDSCRIPT_FAST_PACKED_ARRAYS(LIST_PACKED_ARRAY)
#undef LIST_PACKED_ARRAY
#define LIST_COMPONENT(m_name, ...) GDSCRIPT_FAST_COMPONENT_OPCODES(LIST_OPCODE, m_name)
		GDSCRIPT_FAST_COMPONENTS(LIST_COMPONENT)
#undef LIST_COMPONENT
#define LIST_STRING_CONCATENATION(m_name, ...) GDSCRIPT_STRING_CONCATENATION_OPCODES(LIST_OPCODE, m_name)
		GDSCRIPT_STRING_CONCATENATIONS(LIST_STRING_CONCATENATION)
#undef LIST_STRING_CONCATENATION
		OPCODE_SET_INDEXED_FAST_ARRAY,
		OPCODE_GET_INDEXED_FAST_ARRAY,
#undef LIST_OPCODE
#undef LIST_ARITHMETIC
#undef LIST_COMPARISON
		// clang-format on
		OPCODE_TYPE_TEST_BUILTIN,
		OPCODE_TYPE_TEST_ARRAY,
		OPCODE_TYPE_TEST_DICTIONARY,
		OPCODE_TYPE_TEST_NATIVE,
		OPCODE_TYPE_TEST_SCRIPT,
		OPCODE_SET_KEYED,
		OPCODE_SET_KEYED_VALIDATED,
		OPCODE_SET_INDEXED_VALIDATED,
		OPCODE_GET_KEYED,
		OPCODE_GET_KEYED_VALIDATED,
		OPCODE_GET_INDEXED_VALIDATED,
		OPCODE_SET_NAMED,
		OPCODE_SET_NAMED_VALIDATED,
		OPCODE_GET_NAMED,
		OPCODE_GET_NAMED_VALIDATED,
		OPCODE_SET_MEMBER,
		OPCODE_GET_MEMBER,
		OPCODE_SET_STATIC_VARIABLE, // Only for GDScript.
		OPCODE_GET_STATIC_VARIABLE, // Only for GDScript.
		OPCODE_ASSIGN,
		OPCODE_ASSIGN_NULL,
		OPCODE_ASSIGN_TRUE,
		OPCODE_ASSIGN_FALSE,
		OPCODE_ASSIGN_TYPED_BUILTIN,
		OPCODE_ASSIGN_INT_TO_FLOAT,
		OPCODE_ASSIGN_TYPED_ARRAY,
		OPCODE_ASSIGN_TYPED_DICTIONARY,
		OPCODE_ASSIGN_TYPED_NATIVE,
		OPCODE_ASSIGN_TYPED_SCRIPT,
		OPCODE_CAST_TO_BUILTIN,
		OPCODE_CAST_TO_NATIVE,
		OPCODE_CAST_TO_SCRIPT,
		OPCODE_CONSTRUCT, // Only for basic types!
		OPCODE_CONSTRUCT_VALIDATED, // Only for basic types!
		OPCODE_CONSTRUCT_ARRAY,
		OPCODE_CONSTRUCT_TYPED_ARRAY,
		OPCODE_CONSTRUCT_DICTIONARY,
		OPCODE_CONSTRUCT_TYPED_DICTIONARY,
		OPCODE_CALL,
		OPCODE_CALL_RETURN,
		OPCODE_CALL_ASYNC,
		OPCODE_CALL_UTILITY,
		OPCODE_CALL_UTILITY_VALIDATED,
		OPCODE_CALL_GDSCRIPT_UTILITY,
		OPCODE_CALL_BUILTIN_TYPE_VALIDATED,
		OPCODE_CALL_SELF_BASE,
		OPCODE_CALL_METHOD_BIND,
		OPCODE_CALL_METHOD_BIND_RET,
		OPCODE_CALL_BUILTIN_STATIC,
		OPCODE_CALL_NATIVE_STATIC,
		OPCODE_CALL_NATIVE_STATIC_VALIDATED_RETURN,
		OPCODE_CALL_NATIVE_STATIC_VALIDATED_NO_RETURN,
		OPCODE_CALL_METHOD_BIND_VALIDATED_RETURN,
		OPCODE_CALL_METHOD_BIND_VALIDATED_NO_RETURN,
		OPCODE_AWAIT,
		OPCODE_AWAIT_RESUME,
		OPCODE_CREATE_LAMBDA,
		OPCODE_CREATE_SELF_LAMBDA,
		OPCODE_JUMP,
		OPCODE_JUMP_IF,
		OPCODE_JUMP_IF_NOT,
		OPCODE_JUMP_TO_DEF_ARGUMENT,
		OPCODE_JUMP_IF_SHARED,
		OPCODE_RETURN,
		OPCODE_RETURN_TYPED_BUILTIN,
		OPCODE_RETURN_TYPED_ARRAY,
		OPCODE_RETURN_TYPED_DICTIONARY,
		OPCODE_RETURN_TYPED_NATIVE,
		OPCODE_RETURN_TYPED_SCRIPT,
		OPCODE_ITERATE_BEGIN,
		OPCODE_ITERATE_BEGIN_INT,
		OPCODE_ITERATE_BEGIN_FLOAT,
		OPCODE_ITERATE_BEGIN_VECTOR2,
		OPCODE_ITERATE_BEGIN_VECTOR2I,
		OPCODE_ITERATE_BEGIN_VECTOR3,
		OPCODE_ITERATE_BEGIN_VECTOR3I,
		OPCODE_ITERATE_BEGIN_STRING,
		OPCODE_ITERATE_BEGIN_DICTIONARY,
		OPCODE_ITERATE_BEGIN_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_BYTE_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_INT32_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_INT64_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_FLOAT32_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_FLOAT64_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_STRING_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_VECTOR2_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_VECTOR3_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_COLOR_ARRAY,
		OPCODE_ITERATE_BEGIN_PACKED_VECTOR4_ARRAY,
		OPCODE_ITERATE_BEGIN_OBJECT,
		OPCODE_ITERATE_BEGIN_RANGE,
		OPCODE_ITERATE,
		OPCODE_ITERATE_INT,
		OPCODE_ITERATE_FLOAT,
		OPCODE_ITERATE_VECTOR2,
		OPCODE_ITERATE_VECTOR2I,
		OPCODE_ITERATE_VECTOR3,
		OPCODE_ITERATE_VECTOR3I,
		OPCODE_ITERATE_STRING,
		OPCODE_ITERATE_DICTIONARY,
		OPCODE_ITERATE_ARRAY,
		OPCODE_ITERATE_PACKED_BYTE_ARRAY,
		OPCODE_ITERATE_PACKED_INT32_ARRAY,
		OPCODE_ITERATE_PACKED_INT64_ARRAY,
		OPCODE_ITERATE_PACKED_FLOAT32_ARRAY,
		OPCODE_ITERATE_PACKED_FLOAT64_ARRAY,
		OPCODE_ITERATE_PACKED_STRING_ARRAY,
		OPCODE_ITERATE_PACKED_VECTOR2_ARRAY,
		OPCODE_ITERATE_PACKED_VECTOR3_ARRAY,
		OPCODE_ITERATE_PACKED_COLOR_ARRAY,
		OPCODE_ITERATE_PACKED_VECTOR4_ARRAY,
		OPCODE_ITERATE_OBJECT,
		OPCODE_ITERATE_RANGE,
		OPCODE_STORE_GLOBAL,
		OPCODE_STORE_NAMED_GLOBAL,
		OPCODE_TYPE_ADJUST_BOOL,
		OPCODE_TYPE_ADJUST_INT,
		OPCODE_TYPE_ADJUST_FLOAT,
		OPCODE_TYPE_ADJUST_STRING,
		OPCODE_TYPE_ADJUST_VECTOR2,
		OPCODE_TYPE_ADJUST_VECTOR2I,
		OPCODE_TYPE_ADJUST_RECT2,
		OPCODE_TYPE_ADJUST_RECT2I,
		OPCODE_TYPE_ADJUST_VECTOR3,
		OPCODE_TYPE_ADJUST_VECTOR3I,
		OPCODE_TYPE_ADJUST_TRANSFORM2D,
		OPCODE_TYPE_ADJUST_VECTOR4,
		OPCODE_TYPE_ADJUST_VECTOR4I,
		OPCODE_TYPE_ADJUST_PLANE,
		OPCODE_TYPE_ADJUST_QUATERNION,
		OPCODE_TYPE_ADJUST_AABB,
		OPCODE_TYPE_ADJUST_BASIS,
		OPCODE_TYPE_ADJUST_TRANSFORM3D,
		OPCODE_TYPE_ADJUST_PROJECTION,
		OPCODE_TYPE_ADJUST_COLOR,
		OPCODE_TYPE_ADJUST_STRING_NAME,
		OPCODE_TYPE_ADJUST_NODE_PATH,
		OPCODE_TYPE_ADJUST_RID,
		OPCODE_TYPE_ADJUST_OBJECT,
		OPCODE_TYPE_ADJUST_CALLABLE,
		OPCODE_TYPE_ADJUST_SIGNAL,
		OPCODE_TYPE_ADJUST_DICTIONARY,
		OPCODE_TYPE_ADJUST_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_BYTE_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_INT32_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_INT64_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_FLOAT32_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_FLOAT64_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_STRING_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_VECTOR2_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_VECTOR3_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_COLOR_ARRAY,
		OPCODE_TYPE_ADJUST_PACKED_VECTOR4_ARRAY,
		OPCODE_ASSERT,
		OPCODE_BREAKPOINT,
		OPCODE_LINE,
		OPCODE_END
	};

	// Addresses are offsets in bytes, so they don't need to be multiplied by the size of `Variant` while running.
	// The lowest bits are always unused in those offsets, so they contain what the offset is relative to.
	enum Address {
		ADDR_TYPE_STACK = 0,
		ADDR_TYPE_CONSTANT = 1,
		ADDR_TYPE_MEMBER = 2,
		ADDR_TYPE_MAX = 3,
		ADDR_TYPE_MASK = 7,
	};
	static_assert(sizeof(Variant) % (ADDR_TYPE_MASK + 1) == 0);

	static constexpr int make_address(Address p_type, int p_index) { return p_index * int(sizeof(Variant)) + p_type; }
	static constexpr int get_address_type(int p_address) { return p_address & ADDR_TYPE_MASK; }
	static constexpr int get_address_index(int p_address) { return p_address / int(sizeof(Variant)); }

	enum FixedAddresses {
		ADDR_STACK_SELF = 0,
		ADDR_STACK_CLASS = 1,
		ADDR_STACK_NIL = 2,
		FIXED_ADDRESSES_MAX = 3,
		ADDR_SELF = ADDR_STACK_SELF * int(sizeof(Variant)) + int(ADDR_TYPE_STACK),
		ADDR_CLASS = ADDR_STACK_CLASS * int(sizeof(Variant)) + int(ADDR_TYPE_STACK),
		ADDR_NIL = ADDR_STACK_NIL * int(sizeof(Variant)) + int(ADDR_TYPE_STACK),
	};

	// Remembers where members accessed by name were found, so the lookup can be skipped the next time that the same
	// piece of code finds an object with the same script and the same native class.
	class InlineCache {
	public:
		struct Entry {
			enum Kind : uint8_t {
				MEMBER_VARIABLE, // Member variable of the script which can be accessed directly.
				SCRIPT_FUNCTION, // Function (maybe a setter or getter) of the script.
				NATIVE_METHOD, // Method (maybe a setter or getter) of the native class.
				MEMBER_CALLABLE, // Reading a function, which gives a callable.
				MEMBER_SIGNAL, // Reading a signal.
				STATIC_VARIABLE, // Static variable of the class which can be accessed directly.
			};

			uint64_t layout_id = 0; // Of the script, or zero if there isn't any.
			const GDType *native_type = nullptr; // It's null if it's about the class itself and not about one of its instances.
			union {
				GDScriptFunction *function = nullptr; // Only for `SCRIPT_FUNCTION`.
				MethodBind *method; // Only for `NATIVE_METHOD`.
				GDScript *static_owner; // Only for `STATIC_VARIABLE`. The class with the variable, which can be a base class.
			};
			const void *function_code = nullptr; // Only for `SCRIPT_FUNCTION`. Used to load it from memory early.
			int member_index = 0;
			Kind kind = MEMBER_VARIABLE;
			// If the type of the value doesn't match this one there's more to do. `VARIANT_MAX` means that anything goes.
			uint8_t value_type = Variant::VARIANT_MAX; // `Variant::Type`

		private:
			friend class InlineCache;

			// These are only used for the first entry.
			std::atomic<bool> is_set = false;
			std::atomic<uint8_t> miss_count = 0;

			std::atomic<const Entry *> next = nullptr;

			void _copy_from(const Entry &p_entry);

		public:
			_FORCE_INLINE_ void load_function_early() const {
				prefetch_read(function_code);
				prefetch_read(static_cast<const uint8_t *>(function_code) + 64);
			}
		};

		struct CallableEntry : public Entry {
			StringName callable_method; // The one that the callable has.
		};

		// Method of a type which isn't an object, called with arguments that don't need to be converted.
		struct BuiltinMethod {
			static constexpr int MAX_ARGUMENTS = 8;

			const BuiltinMethod *next = nullptr;
			Variant::ValidatedBuiltInMethod function = nullptr;
			Variant::Type base_type = Variant::NIL;
			Variant::Type return_type = Variant::NIL;
			int argument_count = 0; // Including the ones which are missing in the call.
			Variant::Type argument_types[MAX_ARGUMENTS] = {}; // `NIL` means that anything goes.
			Vector<Variant> missing_arguments;
		};

	private:
		// Entries are never modified nor removed after being added, so it's safe to read them from any thread.
		static constexpr int MAX_ENTRIES = 8;
		static constexpr int MAX_MISSES = 32;
		// Most of the time there's just one entry. It's right here because looking for it somewhere else is slow if it isn't in the CPU cache.
		Entry first;
		std::atomic<const CallableEntry *> first_callable = nullptr;
		std::atomic<const BuiltinMethod *> first_builtin_method = nullptr;

		bool _can_add();

		static bool _make_key(const Object *p_object, Entry &r_entry, const GDScript *&r_script);
		static GDScriptFunction *_find_function(const GDScript *p_script, const StringName &p_name);
		static MethodBind *_get_native_getter(const Object *p_object, const StringName &p_name);
		static MethodBind *_get_native_setter(const Object *p_object, const StringName &p_name);
		static bool _find_call(const Object *p_object, const StringName &p_name, Entry &r_entry);
		void _add(const Entry &p_entry);

		_FORCE_INLINE_ static bool _get_layout_id(const Object *p_object, uint64_t &r_layout_id);

	public:
		_FORCE_INLINE_ const Entry *find(const Object *p_object) const;

		// There's always another one after each cache, which belongs to the piece of code that comes next. So that's most likely
		// the next one to be used, and what it points to can already be loaded from memory. It doesn't matter if it's not.
		_FORCE_INLINE_ void load_next_early() const {
			const Entry &entry = this[1].first;
			if (likely(entry.is_set.load(std::memory_order_acquire))) {
				// Loading an address which doesn't exist would take longer than loading one that isn't needed.
				prefetch_read(entry.function ? static_cast<const void *>(entry.function) : &entry);
				prefetch_read(entry.function_code ? entry.function_code : &entry);
			}
		}

		// These are meant to be called after `find()` fails.
		void add_get(const Object *p_object, const StringName &p_name);
		void add_set(const Object *p_object, const StringName &p_name);
		void add_call(const Object *p_object, const StringName &p_name);
		// Same as `add_get()` and `add_set()`, but without taking the script into account.
		_FORCE_INLINE_ const Entry *find_native(const Object *p_object) const;
		// For calling a method of the object through a callable, as these can have a different method each time.
		_FORCE_INLINE_ const Entry *find_callable(const Object *p_object, const StringName &p_method) const;
		void add_callable(const Object *p_object, const StringName &p_method);
		// For calling something of the class itself, which is a static function or a method like `new()`.
		_FORCE_INLINE_ const Entry *find_class_call(const GDScript *p_script) const;
		void add_class_call(const GDScript *p_script, const StringName &p_name);
		// For accessing a static variable of the class itself. Use `find_class_call()` to find it.
		bool add_static_variable(const GDScript *p_script, const StringName &p_name, bool p_set);
		// For calling a function of the base class. The script has to be the one with the call. Use `find_class_call()` to find it.
		void add_super_call(const GDScript *p_script, const StringName &p_name);
		void add_get_native(const Object *p_object, const StringName &p_name);
		void add_set_native(const Object *p_object, const StringName &p_name);
		_FORCE_INLINE_ const BuiltinMethod *find_builtin_method(Variant::Type p_type, const Variant **p_args, int p_argcount) const;
		void add_builtin_method(Variant::Type p_type, const StringName &p_name, int p_argcount);

		~InlineCache();
	};

	struct StackDebug {
		int line;
		int pos;
		bool added;
		StringName identifier;
	};

private:
	friend class GDScript;
	friend class GDScriptCompiler;
	friend class GDScriptByteCodeGenerator;
	friend class GDScriptLanguage;

	// What's needed to begin running the function is together, as it's rarely in the CPU cache if there are lots of functions.
	int *_code_ptr = nullptr;
	GDScript *_script = nullptr;
	int _argument_count = 0;
	int _default_arg_count = 0;
	int _vararg_index = -1;
	int _stack_size = 0;
	int _instruction_args_size = 0;
	int _initial_line = 0;
	// The type (`Variant::Type`) that each argument must have to be used as is. `VARIANT_MAX` means that anything goes,
	// while `NIL` is used if there's more to check.
	const uint8_t *_argument_fast_types_ptr = nullptr;
	const Pair<int, Variant::Type> *_temporary_slots_ptr = nullptr;
	int _temporary_slots_count = 0;
	InlineCache *_inline_caches_ptr = nullptr;
	mutable Variant *_constants_ptr = nullptr;
	MethodBind **_methods_ptr = nullptr;
	// Used by the pointers above if there aren't too many of them.
	uint8_t _few_argument_fast_types[8] = {};
	Pair<int, Variant::Type> _few_temporary_slots[4];

	const StringName *_global_names_ptr = nullptr;
	const Variant::ValidatedOperatorEvaluator *_operator_funcs_ptr = nullptr;
	const Variant::ValidatedConstructor *_constructors_ptr = nullptr;
	const Variant::ValidatedUtilityFunction *_utilities_ptr = nullptr;
	const Variant::ValidatedBuiltInMethod *_builtin_methods_ptr = nullptr;
	const Variant::ValidatedSetter *_setters_ptr = nullptr;
	const Variant::ValidatedGetter *_getters_ptr = nullptr;
	const Variant::ValidatedKeyedSetter *_keyed_setters_ptr = nullptr;
	const Variant::ValidatedKeyedGetter *_keyed_getters_ptr = nullptr;
	const Variant::ValidatedIndexedSetter *_indexed_setters_ptr = nullptr;
	const Variant::ValidatedIndexedGetter *_indexed_getters_ptr = nullptr;
	const void *const *_utility_handles_ptr = nullptr;
	const GDScriptUtilityFunctions::FunctionPtr *_gds_utilities_ptr = nullptr;
	GDScriptFunction **_lambdas_ptr = nullptr;
	const int *_default_arg_ptr = nullptr;
	// All of the pointers above point to this, unless there's so little data that it's in the arrays above.
	void *_data_block = nullptr;

	// The data while compiling. It's not a part of the function, since there can be lots of functions, and it takes more memory than all the rest.
	struct Tables {
		TightLocalVector<uint8_t> argument_fast_types;
		TightLocalVector<Pair<int, Variant::Type>> temporary_slots;
		Vector<int> code;
		Vector<int> default_arguments;
		Vector<Variant> constants;
		Vector<StringName> constant_names; // The strings in the constants share the memory of these names. It allows comparing them faster.
		Vector<StringName> global_names;
		Vector<Variant::ValidatedOperatorEvaluator> operator_funcs;
		Vector<Variant::ValidatedSetter> setters;
		Vector<Variant::ValidatedGetter> getters;
		Vector<Variant::ValidatedKeyedSetter> keyed_setters;
		Vector<Variant::ValidatedKeyedGetter> keyed_getters;
		Vector<Variant::ValidatedIndexedSetter> indexed_setters;
		Vector<Variant::ValidatedIndexedGetter> indexed_getters;
		Vector<Variant::ValidatedBuiltInMethod> builtin_methods;
		Vector<Variant::ValidatedConstructor> constructors;
		Vector<Variant::ValidatedUtilityFunction> utilities;
		Vector<const void *> utility_handles;
		Vector<GDScriptUtilityFunctions::FunctionPtr> gds_utilities;
		Vector<MethodBind *> methods;
		Vector<GDScriptFunction *> lambdas;
	};
	void _set_tables(const Tables &p_tables, int p_inline_caches_count);
	int _get_allocated_inline_cache_count() const { return _inline_caches_count ? _inline_caches_count + 1 : 0; } // See `InlineCache::load_next_early()`.

	StringName name;
	StringName source;
	bool _static = false;
	Vector<GDScriptDataType> argument_types;
	GDScriptDataType return_type;
	MethodInfo method_info;

	// Only exists if the local variables are tracked.
	struct LocalsInfo {
		List<StackDebug> stack_debug;
		HashMap<StringName, Variant> constant_map;
	};
	LocalsInfo *locals_info = nullptr;

	int _code_size = 0;
	int _constant_count = 0;
	int _names_count = 0; // Both the global names and the ones of the constants, which come after them.
	int _lambdas_count = 0;
	int _inline_caches_count = 0;

#ifdef DEBUG_ENABLED
	// Only used for checking the indices.
	int _global_names_count = 0;
	int _operator_funcs_count = 0;
	int _setters_count = 0;
	int _getters_count = 0;
	int _keyed_setters_count = 0;
	int _keyed_getters_count = 0;
	int _indexed_setters_count = 0;
	int _indexed_getters_count = 0;
	int _builtin_methods_count = 0;
	int _constructors_count = 0;
	int _utilities_count = 0;
	int _utility_handles_count = 0;
	int _gds_utilities_count = 0;
	int _methods_count = 0;

	SelfList<GDScriptFunction> function_list{ this };
	CharString func_cname;
	const char *_func_cname = nullptr;

	Vector<String> operator_names;
	Vector<String> setter_names;
	Vector<String> getter_names;
	Vector<String> builtin_methods_names;
	Vector<String> constructors_names;
	Vector<String> utilities_names;
	Vector<String> gds_utilities_names;

	struct Profile {
		StringName signature;
		SafeNumeric<uint64_t> call_count;
		SafeNumeric<uint64_t> self_time;
		SafeNumeric<uint64_t> total_time;
		SafeNumeric<uint64_t> frame_call_count;
		SafeNumeric<uint64_t> frame_self_time;
		SafeNumeric<uint64_t> frame_total_time;
		uint64_t last_frame_call_count = 0;
		uint64_t last_frame_self_time = 0;
		uint64_t last_frame_total_time = 0;
		typedef struct NativeProfile {
			uint64_t call_count;
			uint64_t total_time;
			String signature;
		} NativeProfile;
		HashMap<String, NativeProfile> native_calls;
		HashMap<String, NativeProfile> last_native_calls;
	} profile;
#endif

	String _get_call_error(const String &p_where, const Variant **p_argptrs, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const;
	String _get_callable_call_error(const String &p_where, const Callable &p_callable, const Variant **p_argptrs, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const;
	// These return false if the object isn't a class, or there's no static variable with that name which can be accessed directly.
	static bool _get_static_variable(const Object *p_object, const StringName &p_name, InlineCache &p_cache, Variant *r_dst);
	static bool _set_static_variable(const Object *p_object, const StringName &p_name, InlineCache &p_cache, const Variant *p_value);
	static void _call_bound(const CallableCustomBind *p_bind, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err);
	static void _call_method(Variant *p_base, const StringName &p_method, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err);
	static void _call_other_method(Variant *p_base, const StringName &p_method, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err);

#ifdef GDSCRIPT_SEPARATE_OPERATORS
	struct OperatorsState {
		int *stopped_at = nullptr;
		bool failed = false; // Otherwise, the generic operator has to be used.
		int *line = nullptr;
#ifdef DEBUG_ENABLED
		const size_t *variant_address_limits = nullptr;
		const GDScriptInstance *instance = nullptr;
		String *err_text = nullptr;
#endif
	};
	int *_run_typed_operators(int *p_ip, const uintptr_t *p_variant_addresses, OperatorsState &r_state) const;
	int *_run_untyped_operators(int *p_ip, const uintptr_t *p_variant_addresses, OperatorsState &r_state) const;
	int *_run_element_operators(int *p_ip, const uintptr_t *p_variant_addresses, OperatorsState &r_state) const;
#endif

	bool _convert_argument(int p_index, const Variant *p_value, Variant *r_argument, Callable::CallError &r_err) const;
	String _get_function_call_error(const StringName &p_function, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const;
	String _get_static_call_error(const StringName &p_function, const String &p_type, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const;
#ifdef DEBUG_ENABLED
	String _get_utility_call_error(const char *p_kind, const String &p_function, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const;
	String _get_method_call_error(const StringName &p_method, const Variant *p_base, const Variant **p_args, int p_argcount, const Variant &p_ret, Callable::CallError p_err) const;
	String _get_method_bind_call_error(const MethodBind *p_method, const Variant *p_base, const Variant **p_args, int p_argcount, const Variant &p_ret, Callable::CallError p_err) const;
	static void _adjust_type(Variant *r_variant, Opcode p_opcode);
#endif

	Variant _get_default_variant_for_data_type(const GDScriptDataType &p_data_type);

public:
	static constexpr int MAX_CALL_DEPTH = 2048; // Limit to try to avoid crash because of a stack overflow.

	struct CallState {
		Signal completed;
		GDScript *script = nullptr;
		GDScriptInstance *instance = nullptr;
#ifdef DEBUG_ENABLED
		StringName function_name;
		String script_path;
#endif
		Vector<uint8_t> stack;
		int stack_size = 0;
		int ip = 0;
		int line = 0;
		int defarg = 0;
		Variant result;
	};

	_FORCE_INLINE_ StringName get_name() const { return name; }
	_FORCE_INLINE_ StringName get_source() const { return source; }
	_FORCE_INLINE_ GDScript *get_script() const { return _script; }
	_FORCE_INLINE_ bool is_static() const { return _static; }
	_FORCE_INLINE_ bool is_vararg() const { return _vararg_index >= 0; }
	_FORCE_INLINE_ MethodInfo get_method_info() const { return method_info; }
	_FORCE_INLINE_ int get_argument_count() const { return _argument_count; }
	_FORCE_INLINE_ int get_max_stack_size() const { return _stack_size; }

	Variant get_constant(int p_idx) const;
	StringName get_global_name(int p_idx) const;

	// The returned value is written where it's needed, instead of moving it there. It has to be null initially.
	void call_to(Variant &r_ret, GDScriptInstance *p_instance, const Variant **p_args, int p_argcount, Callable::CallError &r_err, CallState *p_state = nullptr);
	Variant call(GDScriptInstance *p_instance, const Variant **p_args, int p_argcount, Callable::CallError &r_err, CallState *p_state = nullptr);
	void debug_get_stack_member_state(int p_line, List<Pair<StringName, int>> *r_stackvars) const;

#ifdef DEBUG_ENABLED
	void _profile_native_call(uint64_t p_t_taken, const String &p_function_name, const String &p_instance_class_name = String());
	uint64_t _profile_method_call(const MethodBind *p_method, uint64_t p_start_time);
	uint64_t _profile_method_call(const Object *p_object, const StringName &p_class, const StringName &p_method, uint64_t p_start_time);
	void _profile_finished_call(uint64_t p_start_time, uint64_t p_call_time);
	void _print_stack_overflow(const GDScriptInstance *p_instance) const;
	void _print_script_error(const GDScriptInstance *p_instance, const GDScript *p_script, int p_line, int p_last_opcode, String &r_err_text) const;
	void disassemble(const Vector<String> &p_code_lines) const;
#endif

	GDScriptFunction();
	~GDScriptFunction();
};

class GDScriptFunctionState : public RefCounted {
	GDCLASS(GDScriptFunctionState, RefCounted);
	friend class GDScriptFunction;
	friend class GDScriptFunctionStateCallable;
	GDScriptFunction *function = nullptr;
	GDScriptFunction::CallState state;
	Variant _signal_callback(const Variant **p_args, int p_argcount, Callable::CallError &r_error);

	SelfList<GDScriptFunctionState> scripts_list;
	SelfList<GDScriptFunctionState> instances_list;

protected:
	static void _bind_methods();

public:
	bool is_valid(bool p_extended_check = false) const;
	Variant resume(const Variant &p_arg = Variant());

#ifdef DEBUG_ENABLED
	// Returns a human-readable representation of the function.
	String get_readable_function() {
		return state.function_name;
	}
#endif

	void _clear_stack();
	void _clear_connections();

	GDScriptFunctionState();
	~GDScriptFunctionState();
};

// What a signal is connected to while a function is awaiting it.
// Does the same as `Callable(state, "_signal_callback").bind(state)`, without the overhead of looking up the method and binding the argument.
class GDScriptFunctionStateCallable : public CallableCustom {
	Ref<GDScriptFunctionState> state; // Keeps it alive until the function is resumed.

	static bool compare_equal(const CallableCustom *p_a, const CallableCustom *p_b);
	static bool compare_less(const CallableCustom *p_a, const CallableCustom *p_b);

public:
	bool is_valid() const override { return true; }
	uint32_t hash() const override;
	String get_as_text() const override;
	CompareEqualFunc get_compare_equal_func() const override { return compare_equal; }
	CompareLessFunc get_compare_less_func() const override { return compare_less; }
	ObjectID get_object() const override { return state->get_instance_id(); }
	StringName get_method() const override;
	void call(const Variant **p_arguments, int p_argcount, Variant &r_return_value, Callable::CallError &r_call_error) const override;
	int get_bound_arguments_count() const override { return 1; }
	void get_bound_arguments(Vector<Variant> &r_arguments) const override;

	GDScriptFunctionStateCallable(const Ref<GDScriptFunctionState> &p_state) :
			state(p_state) {}
};
