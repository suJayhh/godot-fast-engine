/**************************************************************************/
/*  gdscript_vm.cpp                                                       */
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

#include "gdscript.h"
#include "gdscript_function.h"
#include "gdscript_lambda_callable.h"

#include "core/object/class_db.h"
#include "core/os/os.h"
#include "core/profiling/profiling.h"
#include "core/variant/array_internal.h"
#include "core/variant/callable_bind.h"

// Whether the elements of a container have exactly this type. The script is an object, which can be null.
static _FORCE_INLINE_ bool _is_container_type(const ContainerTypeValidate &p_type, Variant::Type p_builtin_type, const StringName &p_native_type, const Variant &p_script_type) {
	return p_type.type == p_builtin_type && p_type.class_name == p_native_type &&
			p_script_type.get_type() == Variant::OBJECT && *VariantInternal::get_object(&p_script_type) == p_type.script.ptr();
}

#ifdef DEBUG_ENABLED

// These aren't inlined, because they're used by each and every instruction.
_NO_INLINE_ static void _set_address_error(String &r_err_text, uint32_t p_address_type, const GDScriptInstance *p_instance) {
	if (p_address_type >= GDScriptFunction::ADDR_TYPE_MAX) {
		r_err_text = "Bad address type.";
	} else if (p_address_type == GDScriptFunction::ADDR_TYPE_MEMBER && !p_instance) {
		r_err_text = "Cannot access member without instance.";
	} else {
		r_err_text = "Bad address index.";
	}
}

_NO_INLINE_ static void _print_break_error(int p_line, const char *p_message) {
	_err_print_error("GDScriptFunction::call_to", __FILE__, p_line, p_message);
}

static bool _profile_count_as_native(const Object *p_base_obj, const StringName &p_methodname) {
	if (!p_base_obj) {
		return false;
	}
	StringName cname = p_base_obj->get_class_name();
	if ((p_methodname == "new" && cname == "GDScript") || p_methodname == "call") {
		return false;
	}
	return ClassDB::class_exists(cname) && ClassDB::has_method(cname, p_methodname, false);
}

static String _get_element_type(Variant::Type builtin_type, const StringName &native_type, const Ref<Script> &script_type) {
	if (script_type.is_valid() && script_type->is_valid()) {
		return GDScript::debug_get_script_name(script_type);
	} else if (native_type != StringName()) {
		return native_type.operator String();
	} else {
		return Variant::get_type_name(builtin_type);
	}
}

static String _get_var_type(const Variant *p_var) {
	String basestr;

	if (p_var->get_type() == Variant::OBJECT) {
		bool was_freed;
		Object *bobj = p_var->get_validated_object_with_check(was_freed);
		if (!bobj) {
			if (was_freed) {
				basestr = "previously freed";
			} else {
				basestr = "null instance";
			}
		} else {
			if (bobj->is_class_ptr(GDScriptNativeClass::get_class_ptr_static())) {
				basestr = Object::cast_to<GDScriptNativeClass>(bobj)->get_name();
			} else {
				basestr = bobj->get_class();
				if (bobj->get_script_instance()) {
					basestr += " (" + GDScript::debug_get_script_name(bobj->get_script_instance()->get_script()) + ")";
				}
			}
		}

	} else {
		if (p_var->get_type() == Variant::ARRAY) {
			basestr = "Array";
			const Array *p_array = VariantInternal::get_array(p_var);
			if (p_array->is_typed()) {
				basestr += "[" + _get_element_type((Variant::Type)p_array->get_typed_builtin(), p_array->get_typed_class_name(), p_array->get_typed_script()) + "]";
			}
		} else if (p_var->get_type() == Variant::DICTIONARY) {
			basestr = "Dictionary";
			const Dictionary *p_dictionary = VariantInternal::get_dictionary(p_var);
			if (p_dictionary->is_typed()) {
				basestr += "[" + _get_element_type((Variant::Type)p_dictionary->get_typed_key_builtin(), p_dictionary->get_typed_key_class_name(), p_dictionary->get_typed_key_script()) +
						", " + _get_element_type((Variant::Type)p_dictionary->get_typed_value_builtin(), p_dictionary->get_typed_value_class_name(), p_dictionary->get_typed_value_script()) + "]";
			}
		} else {
			basestr = Variant::get_type_name(p_var->get_type());
		}
	}

	return basestr;
}

static _NO_INLINE_ String _get_out_of_bounds_error(const char *p_access, const Variant *p_index, const Variant *p_base) {
	return vformat("Out of bounds %s index '%s' (on base: '%s')", p_access, p_index->operator String(), _get_var_type(p_base));
}

// The functions below aren't inlined either, as the interpreter would need more stack for each call of a script function because of them.

_NO_INLINE_ static String _get_operands_error(Variant::Operator p_operator, const Variant *p_left, const Variant *p_right, const Variant *p_result = nullptr) {
	if (p_result && p_result->get_type() == Variant::STRING) {
		// Return a string when invalid with the error.
		return p_result->operator String() + " in operator '" + Variant::get_operator_name(p_operator) + "'.";
	}
	return "Invalid operands '" + Variant::get_type_name(p_left->get_type()) + "' and '" + Variant::get_type_name(p_right->get_type()) + "' in operator '" + Variant::get_operator_name(p_operator) + "'.";
}

static String _get_quoted_key(const Variant *p_key) {
	String key = p_key->operator String();
	if (!key.is_empty()) {
		return "'" + key + "'";
	}
	return "of type '" + _get_var_type(p_key) + "'";
}

_NO_INLINE_ static String _get_set_keyed_validated_error(const Variant *p_base, const Variant *p_key, const Variant *p_value) {
	if (p_base->is_read_only()) {
		return "Invalid assignment on read-only value (on base: '" + _get_var_type(p_base) + "').";
	}
	return "Invalid assignment of property or key " + _get_quoted_key(p_key) + " with value of type '" + _get_var_type(p_value) + "' on a base object of type '" + _get_var_type(p_base) + "'.";
}

static bool _is_read_only_property(const Variant *p_base, const StringName &p_name) {
	Object *obj = p_base->get_validated_object();
	return obj && ClassDB::has_property(obj->get_class_name(), p_name) && ClassDB::get_property_setter(obj->get_class_name(), p_name) == StringName();
}

_NO_INLINE_ static String _get_set_keyed_error(const Variant *p_base, const Variant *p_key, const Variant *p_value, Variant::VariantSetError p_error) {
	if (!p_base->is_read_only()) {
		const String key = p_key->operator String();
		if (_is_read_only_property(p_base, key)) {
			return vformat(R"(Cannot set value into property "%s" (on base "%s") because it is read-only.)", key, _get_var_type(p_base));
		}
		if (p_error == Variant::VariantSetError::SET_INDEXED_ERR) {
			return "Invalid assignment of index " + _get_quoted_key(p_key) + " (on base: '" + _get_var_type(p_base) + "') with value of type '" + _get_var_type(p_value) + "'.";
		}
	}
	return _get_set_keyed_validated_error(p_base, p_key, p_value);
}

_NO_INLINE_ static String _get_set_named_error(const Variant *p_base, const StringName &p_name, const Variant *p_value) {
	if (p_base->is_read_only()) {
		return "Invalid assignment on read-only value (on base: '" + _get_var_type(p_base) + "').";
	}
	if (_is_read_only_property(p_base, p_name)) {
		return vformat(R"(Cannot set value into property "%s" (on base "%s") because it is read-only.)", String(p_name), _get_var_type(p_base));
	}
	return "Invalid assignment of property or key '" + String(p_name) + "' with value of type '" + _get_var_type(p_value) + "' on a base object of type '" + _get_var_type(p_base) + "'.";
}

_NO_INLINE_ static String _get_set_indexed_error(const Variant *p_base, const Variant *p_index) {
	if (p_base->is_read_only()) {
		return "Invalid assignment on read-only value (on base: '" + _get_var_type(p_base) + "').";
	}
	return "Out of bounds set index " + _get_quoted_key(p_index) + " (on base: '" + _get_var_type(p_base) + "')";
}

_NO_INLINE_ static String _get_get_keyed_error(const Variant *p_base, const Variant *p_key, Variant::VariantGetError p_error) {
	if (p_error == Variant::VariantGetError::GET_INDEXED_ERR) {
		return "Invalid access of index " + _get_quoted_key(p_key) + " on a base object of type: '" + _get_var_type(p_base) + "'.";
	}
	return "Invalid access to property or key " + _get_quoted_key(p_key) + " on a base object of type '" + _get_var_type(p_base) + "'.";
}

_NO_INLINE_ static String _get_get_named_error(const Variant *p_base, const StringName &p_name) {
	return "Invalid access to property or key '" + p_name.operator String() + "' on a base object of type '" + _get_var_type(p_base) + "'.";
}

_NO_INLINE_ static String _get_get_indexed_error(const Variant *p_base, const Variant *p_index) {
	return "Out of bounds get index " + _get_quoted_key(p_index) + " (on base: '" + _get_var_type(p_base) + "')";
}

_NO_INLINE_ static String _get_assign_error(const String &p_from, const String &p_to) {
	return "Trying to assign value of type '" + p_from + "' to a variable of type '" + p_to + "'.";
}

_NO_INLINE_ static String _get_script_file(const Script *p_script) {
	return p_script->get_path().get_file();
}

_NO_INLINE_ static String _get_assign_non_object_error(const Script *p_script) {
	return "Trying to assign a non-object value to a variable of type '" + _get_script_file(p_script) + "'.";
}

_NO_INLINE_ static String _get_assign_array_error(const char *p_kind, const Variant *p_value, Variant::Type p_type, const StringName &p_native_type, const Variant &p_script_type) {
	return vformat(R"(Trying to assign %s of type "%s" to a variable of type "Array[%s]".)", p_kind, _get_var_type(p_value), _get_element_type(p_type, p_native_type, p_script_type));
}

_NO_INLINE_ static String _get_assign_dictionary_error(const char *p_kind, const Variant *p_value, Variant::Type p_key_type, const StringName &p_key_native_type, const Variant &p_key_script_type, Variant::Type p_value_type, const StringName &p_value_native_type, const Variant &p_value_script_type) {
	return vformat(R"(Trying to assign %s of type "%s" to a variable of type "Dictionary[%s, %s]".)", p_kind, _get_var_type(p_value),
			_get_element_type(p_key_type, p_key_native_type, p_key_script_type), _get_element_type(p_value_type, p_value_native_type, p_value_script_type));
}

_NO_INLINE_ static String _get_return_error(const Variant *p_value, const String &p_type) {
	return vformat(R"(Trying to return a value of type "%s" from a function whose return type is "%s".)", _get_var_type(p_value), p_type);
}

_NO_INLINE_ static String _get_return_array_error(const Variant *p_value, Variant::Type p_type, const StringName &p_native_type, const Variant &p_script_type) {
	return vformat(R"(Trying to return a value of type "%s" from a function whose return type is "Array[%s]".)", _get_var_type(p_value), _get_element_type(p_type, p_native_type, p_script_type));
}

_NO_INLINE_ static String _get_return_dictionary_error(const Variant *p_value, Variant::Type p_key_type, const StringName &p_key_native_type, const Variant &p_key_script_type, Variant::Type p_value_type, const StringName &p_value_native_type, const Variant &p_value_script_type) {
	return vformat(R"(Trying to return a value of type "%s" from a function whose return type is "Dictionary[%s, %s]".)", _get_var_type(p_value),
			_get_element_type(p_key_type, p_key_native_type, p_key_script_type), _get_element_type(p_value_type, p_value_native_type, p_value_script_type));
}

void GDScriptFunction::_profile_native_call(uint64_t p_t_taken, const String &p_func_name, const String &p_instance_class_name) {
	HashMap<String, Profile::NativeProfile>::Iterator inner_prof = profile.native_calls.find(p_func_name);
	if (inner_prof) {
		inner_prof->value.call_count += 1;
	} else {
		String sig = vformat("%s::0::%s%s%s", get_script()->get_script_path(), p_instance_class_name, p_instance_class_name.is_empty() ? "" : ".", p_func_name);
		inner_prof = profile.native_calls.insert(p_func_name, Profile::NativeProfile{ 1, 0, sig });
	}
	inner_prof->value.total_time += p_t_taken;
}

_NO_INLINE_ uint64_t GDScriptFunction::_profile_method_call(const MethodBind *p_method, uint64_t p_start_time) {
	const uint64_t time_taken = OS::get_singleton()->get_ticks_usec() - p_start_time;
	_profile_native_call(time_taken, p_method->get_name(), p_method->get_instance_class());
	return time_taken;
}

_NO_INLINE_ uint64_t GDScriptFunction::_profile_method_call(const Object *p_object, const StringName &p_class, const StringName &p_method, uint64_t p_start_time) {
	const uint64_t time_taken = OS::get_singleton()->get_ticks_usec() - p_start_time;
	if (GDScriptLanguage::get_singleton()->profile_native_calls && _profile_count_as_native(p_object, p_method)) {
		_profile_native_call(time_taken, p_method, p_class);
	}
	return time_taken;
}

_NO_INLINE_ void GDScriptFunction::_profile_finished_call(uint64_t p_start_time, uint64_t p_call_time) {
	const uint64_t time_taken = OS::get_singleton()->get_ticks_usec() - p_start_time;
	profile.total_time.add(time_taken);
	profile.self_time.add(time_taken - p_call_time);
	profile.frame_total_time.add(time_taken);
	profile.frame_self_time.add(time_taken - p_call_time);
	if (Thread::get_caller_id() == Thread::get_main_id()) {
		GDScriptLanguage::get_singleton()->script_frame_time += time_taken - p_call_time;
	}
}

_NO_INLINE_ void GDScriptFunction::_print_stack_overflow(const GDScriptInstance *p_instance) const {
	String err_file;
	if (p_instance && ObjectDB::get_instance(p_instance->owner_id) != nullptr && p_instance->script->is_valid() && !p_instance->script->path.is_empty()) {
		err_file = p_instance->script->path;
	} else if (_script) {
		err_file = _script->path;
	}
	if (err_file.is_empty()) {
		err_file = "<built-in>";
	}
	String err_func = name;
	if (p_instance && ObjectDB::get_instance(p_instance->owner_id) != nullptr && p_instance->script->is_valid() && p_instance->script->local_name != StringName()) {
		err_func = p_instance->script->local_name.operator String() + "." + err_func;
	}
	int err_line = _initial_line;
	const char *err_text = "Stack overflow. Check for infinite recursion in your script.";
	_err_print_error(err_func.utf8().get_data(), err_file.utf8().get_data(), err_line, err_text, false, ERR_HANDLER_SCRIPT);
	GDScriptLanguage::get_singleton()->debug_break(err_text, false);
}

// Function, file, line, error, explanation.
_NO_INLINE_ void GDScriptFunction::_print_script_error(const GDScriptInstance *p_instance, const GDScript *p_script, int p_line, int p_last_opcode, String &r_err_text) const {
	String err_file;
	bool instance_valid_with_script = p_instance && ObjectDB::get_instance(p_instance->owner_id) != nullptr && p_instance->script->is_valid();
	if (instance_valid_with_script && !get_script()->path.is_empty()) {
		err_file = get_script()->path;
	} else if (p_script) {
		err_file = p_script->path;
	}
	if (err_file.is_empty()) {
		err_file = "<built-in>";
	}
	String err_func = name;
	if (instance_valid_with_script && p_instance->script->local_name != StringName()) {
		err_func = p_instance->script->local_name.operator String() + "." + err_func;
	}
	if (r_err_text.is_empty()) {
		r_err_text = "Internal script error! Opcode: " + itos(p_last_opcode) + " (please report).";
	}

	_err_print_error(err_func.utf8().get_data(), err_file.utf8().get_data(), p_line, r_err_text.utf8().get_data(), false, ERR_HANDLER_SCRIPT);
	GDScriptLanguage::get_singleton()->debug_break(r_err_text, false);
}

#endif // DEBUG_ENABLED

Variant GDScriptFunction::_get_default_variant_for_data_type(const GDScriptDataType &p_data_type) {
	if (p_data_type.kind == GDScriptDataType::BUILTIN) {
		if (p_data_type.builtin_type == Variant::ARRAY) {
			Array array;
			// Typed array.
			if (p_data_type.has_container_element_type(0)) {
				const GDScriptDataType &element_type = p_data_type.get_container_element_type(0);
				array.set_typed(element_type.builtin_type, element_type.native_type, element_type.script_type);
			}

			return array;
		} else if (p_data_type.builtin_type == Variant::DICTIONARY) {
			Dictionary dict;
			// Typed dictionary.
			if (p_data_type.has_container_element_types()) {
				const GDScriptDataType &key_type = p_data_type.get_container_element_type_or_variant(0);
				const GDScriptDataType &value_type = p_data_type.get_container_element_type_or_variant(1);
				dict.set_typed(key_type.builtin_type, key_type.native_type, key_type.script_type, value_type.builtin_type, value_type.native_type, value_type.script_type);
			}

			return dict;
		} else {
			Callable::CallError ce;
			Variant variant;
			Variant::construct(p_data_type.builtin_type, variant, nullptr, 0, ce);

			ERR_FAIL_COND_V(ce.error != Callable::CallError::CALL_OK, Variant());

			return variant;
		}
	}

	return Variant();
}

String GDScriptFunction::_get_call_error(const String &p_where, const Variant **p_argptrs, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const {
	switch (p_err.error) {
		case Callable::CallError::CALL_OK:
			return String();
		case Callable::CallError::CALL_ERROR_INVALID_METHOD:
			if (p_ret.get_type() == Variant::STRING && !p_ret.operator String().is_empty()) {
				return "Invalid call " + p_where + ": " + p_ret.operator String();
			}
			return "Invalid call. Nonexistent " + p_where + ".";
		case Callable::CallError::CALL_ERROR_INVALID_ARGUMENT:
			ERR_FAIL_INDEX_V_MSG(p_err.argument, p_argcount, "Bug: Invalid call error argument index.", "Bug: Invalid call error argument index.");
			ERR_FAIL_NULL_V_MSG(p_argptrs[p_err.argument], "Bug: Argument is null pointer.", "Bug: Argument is null pointer.");
			// Handle the Object to Object case separately as we don't have further class details.
#ifdef DEBUG_ENABLED
			if (p_err.expected == Variant::OBJECT && p_argptrs[p_err.argument]->get_type() == p_err.expected) {
				return "Invalid type in " + p_where + ". The Object-derived class of argument " + itos(p_err.argument + 1) + " (" + _get_var_type(p_argptrs[p_err.argument]) + ") is not a subclass of the expected argument class.";
			}
			if (p_err.expected == Variant::ARRAY && p_argptrs[p_err.argument]->get_type() == p_err.expected) {
				return "Invalid type in " + p_where + ". The array of argument " + itos(p_err.argument + 1) + " (" + _get_var_type(p_argptrs[p_err.argument]) + ") does not have the same element type as the expected typed array argument.";
			}
			if (p_err.expected == Variant::DICTIONARY && p_argptrs[p_err.argument]->get_type() == p_err.expected) {
				return "Invalid type in " + p_where + ". The dictionary of argument " + itos(p_err.argument + 1) + " (" + _get_var_type(p_argptrs[p_err.argument]) + ") does not have the same element type as the expected typed dictionary argument.";
			}
#endif // DEBUG_ENABLED
			return "Invalid type in " + p_where + ". Cannot convert argument " + itos(p_err.argument + 1) + " from " + Variant::get_type_name(p_argptrs[p_err.argument]->get_type()) + " to " + Variant::get_type_name(Variant::Type(p_err.expected)) + ".";
		case Callable::CallError::CALL_ERROR_TOO_MANY_ARGUMENTS:
		case Callable::CallError::CALL_ERROR_TOO_FEW_ARGUMENTS:
			return "Invalid call to " + p_where + ". Expected " + itos(p_err.expected) + " argument(s).";
		case Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL:
			return "Attempt to call " + p_where + " on a null instance.";
		case Callable::CallError::CALL_ERROR_METHOD_NOT_CONST:
			return "Attempt to call " + p_where + " on a const instance.";
	}
	return "Bug: Invalid call error code " + itos(p_err.error) + ".";
}

String GDScriptFunction::_get_callable_call_error(const String &p_where, const Callable &p_callable, const Variant **p_argptrs, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const {
	Vector<Variant> binds;
	p_callable.get_bound_arguments_ref(binds);

	int args_unbound = p_callable.get_unbound_arguments_count();

	if (p_argcount - args_unbound < 0) {
		return "Callable unbinds " + itos(args_unbound) + " arguments, but called with " + itos(p_argcount);
	} else {
		Vector<const Variant *> argptrs;
		argptrs.resize(p_argcount - args_unbound + binds.size());
		for (int i = 0; i < p_argcount - args_unbound; i++) {
			argptrs.write[i] = p_argptrs[i];
		}
		for (int i = 0; i < binds.size(); i++) {
			argptrs.write[i + p_argcount - args_unbound] = &binds[i];
		}
		return _get_call_error(p_where, (const Variant **)argptrs.ptr(), argptrs.size(), p_ret, p_err);
	}
}

_NO_INLINE_ String GDScriptFunction::_get_function_call_error(const StringName &p_function, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const {
	return _get_call_error("function '" + String(p_function) + "'", p_args, p_argcount, p_ret, p_err);
}

_NO_INLINE_ String GDScriptFunction::_get_static_call_error(const StringName &p_function, const String &p_type, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const {
	return _get_call_error("static function '" + String(p_function) + "' in type '" + p_type + "'", p_args, p_argcount, p_ret, p_err);
}

#ifdef DEBUG_ENABLED
_NO_INLINE_ String GDScriptFunction::_get_utility_call_error(const char *p_kind, const String &p_function, const Variant **p_args, int p_argcount, const Variant &p_ret, const Callable::CallError &p_err) const {
	if (p_ret.get_type() == Variant::STRING && !p_ret.operator String().is_empty()) {
		// Call provided error string.
		return vformat(R"*(Error calling %s "%s()": %s)*", p_kind, p_function, p_ret);
	}
	return _get_call_error(vformat(R"*(%s "%s()")*", p_kind, p_function), p_args, p_argcount, p_ret, p_err);
}

_NO_INLINE_ String GDScriptFunction::_get_method_call_error(const StringName &p_method, const Variant *p_base, const Variant **p_args, int p_argcount, const Variant &p_ret, Callable::CallError p_err) const {
	String methodstr = p_method;
	String basestr = _get_var_type(p_base);
	bool is_callable = false;

	if (methodstr == "call") {
		if (p_argcount >= 1 && p_base->get_type() != Variant::CALLABLE) {
			methodstr = String(*p_args[0]) + " (via call)";
			if (p_err.error == Callable::CallError::CALL_ERROR_INVALID_ARGUMENT) {
				p_err.argument += 1;
			}
		} else {
			methodstr = p_base->operator String() + " (Callable)";
			is_callable = true;
		}
	} else if (methodstr == "free") {
		if (p_err.error == Callable::CallError::CALL_ERROR_INVALID_METHOD) {
			if (p_base->is_ref_counted()) {
				return "Attempted to free a RefCounted object.";
			} else if (p_base->get_type() == Variant::OBJECT) {
				return "Attempted to free a locked object (calling or emitting).";
			}
		}
	} else if (methodstr == "call_recursive" && basestr == "TreeItem") {
		if (p_argcount >= 1) {
			methodstr = String(*p_args[0]) + " (via TreeItem.call_recursive)";
			if (p_err.error == Callable::CallError::CALL_ERROR_INVALID_ARGUMENT) {
				p_err.argument += 1;
			}
		}
	}

	if (is_callable) {
		return _get_callable_call_error(vformat("function '%s'", methodstr), *p_base, p_args, p_argcount, p_ret, p_err);
	} else {
		return _get_call_error(vformat("function '%s' in base '%s'", methodstr, basestr), p_args, p_argcount, p_ret, p_err);
	}
}

_NO_INLINE_ String GDScriptFunction::_get_method_bind_call_error(const MethodBind *p_method, const Variant *p_base, const Variant **p_args, int p_argcount, const Variant &p_ret, Callable::CallError p_err) const {
	String methodstr = p_method->get_name();
	String basestr = _get_var_type(p_base);

	if (methodstr == "call") {
		if (p_argcount >= 1) {
			methodstr = String(*p_args[0]) + " (via call)";
			if (p_err.error == Callable::CallError::CALL_ERROR_INVALID_ARGUMENT) {
				p_err.argument += 1;
			}
		}
	} else if (methodstr == "free") {
		if (p_err.error == Callable::CallError::CALL_ERROR_INVALID_METHOD) {
			if (p_base->is_ref_counted()) {
				return "Attempted to free a RefCounted object.";
			} else if (p_base->get_type() == Variant::OBJECT) {
				return "Attempted to free a locked object (calling or emitting).";
			}
		}
	}
	return _get_call_error("function '" + methodstr + "' in base '" + basestr + "'", p_args, p_argcount, p_ret, p_err);
}
#endif // DEBUG_ENABLED

void (*type_init_function_table[])(Variant *) = {
	nullptr, // NIL (shouldn't be called).
	&VariantInitializer<bool>::init, // BOOL.
	&VariantInitializer<int64_t>::init, // INT.
	&VariantInitializer<double>::init, // FLOAT.
	&VariantInitializer<String>::init, // STRING.
	&VariantInitializer<Vector2>::init, // VECTOR2.
	&VariantInitializer<Vector2i>::init, // VECTOR2I.
	&VariantInitializer<Rect2>::init, // RECT2.
	&VariantInitializer<Rect2i>::init, // RECT2I.
	&VariantInitializer<Vector3>::init, // VECTOR3.
	&VariantInitializer<Vector3i>::init, // VECTOR3I.
	&VariantInitializer<Transform2D>::init, // TRANSFORM2D.
	&VariantInitializer<Vector4>::init, // VECTOR4.
	&VariantInitializer<Vector4i>::init, // VECTOR4I.
	&VariantInitializer<Plane>::init, // PLANE.
	&VariantInitializer<Quaternion>::init, // QUATERNION.
	&VariantInitializer<AABB>::init, // AABB.
	&VariantInitializer<Basis>::init, // BASIS.
	&VariantInitializer<Transform3D>::init, // TRANSFORM3D.
	&VariantInitializer<Projection>::init, // PROJECTION.
	&VariantInitializer<Color>::init, // COLOR.
	&VariantInitializer<StringName>::init, // STRING_NAME.
	&VariantInitializer<NodePath>::init, // NODE_PATH.
	&VariantInitializer<RID>::init, // RID.
	&VariantInitializer<Object *>::init, // OBJECT.
	&VariantInitializer<Callable>::init, // CALLABLE.
	&VariantInitializer<Signal>::init, // SIGNAL.
	&VariantInitializer<Dictionary>::init, // DICTIONARY.
	&VariantInitializer<Array>::init, // ARRAY.
	&VariantInitializer<PackedByteArray>::init, // PACKED_BYTE_ARRAY.
	&VariantInitializer<PackedInt32Array>::init, // PACKED_INT32_ARRAY.
	&VariantInitializer<PackedInt64Array>::init, // PACKED_INT64_ARRAY.
	&VariantInitializer<PackedFloat32Array>::init, // PACKED_FLOAT32_ARRAY.
	&VariantInitializer<PackedFloat64Array>::init, // PACKED_FLOAT64_ARRAY.
	&VariantInitializer<PackedStringArray>::init, // PACKED_STRING_ARRAY.
	&VariantInitializer<PackedVector2Array>::init, // PACKED_VECTOR2_ARRAY.
	&VariantInitializer<PackedVector3Array>::init, // PACKED_VECTOR3_ARRAY.
	&VariantInitializer<PackedColorArray>::init, // PACKED_COLOR_ARRAY.
	&VariantInitializer<PackedVector4Array>::init, // PACKED_VECTOR4_ARRAY.
};

#if defined(__GNUC__) || defined(__clang__)
#define LIST_LABEL(m_opcode) &&m_opcode,
#define LIST_FAST_ARITHMETIC_LABELS(m_name, ...) GDSCRIPT_FAST_ARITHMETIC_OPCODES(LIST_LABEL, m_name)
#define LIST_FAST_COMPARISON_LABELS(m_name, ...) GDSCRIPT_FAST_COMPARISON_OPCODES(LIST_LABEL, m_name)
#define LIST_GUARDED_ARITHMETIC_LABELS(m_name, ...) GDSCRIPT_GUARDED_ARITHMETIC_OPCODES(LIST_LABEL, m_name)
#define LIST_GUARDED_COMPARISON_LABELS(m_name, ...) GDSCRIPT_GUARDED_COMPARISON_OPCODES(LIST_LABEL, m_name)
#define LIST_FAST_PACKED_ARRAY_LABELS(m_name, ...) GDSCRIPT_FAST_PACKED_ARRAY_OPCODES(LIST_LABEL, m_name)
#define LIST_FAST_COMPONENT_LABELS(m_name, ...) GDSCRIPT_FAST_COMPONENT_OPCODES(LIST_LABEL, m_name)
#define LIST_STRING_CONCATENATION_LABELS(m_name, ...) GDSCRIPT_STRING_CONCATENATION_OPCODES(LIST_LABEL, m_name)

// clang-format off
#define OPCODES_TABLE \
	static const void *switch_table_ops[] = { \
		&&OPCODE_OPERATOR, \
		&&OPCODE_OPERATOR_VALIDATED, \
		GDSCRIPT_FAST_ARITHMETIC_OPERATORS(LIST_FAST_ARITHMETIC_LABELS) \
		GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(LIST_FAST_ARITHMETIC_LABELS) \
		GDSCRIPT_FAST_COMPARISON_OPERATORS(LIST_FAST_COMPARISON_LABELS) \
		GDSCRIPT_FAST_ARITHMETIC_OPERATORS(LIST_GUARDED_ARITHMETIC_LABELS) \
		GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(LIST_GUARDED_ARITHMETIC_LABELS) \
		GDSCRIPT_FAST_COMPARISON_OPERATORS(LIST_GUARDED_COMPARISON_LABELS) \
		GDSCRIPT_OBJECT_EQUALITY_OPERATORS(LIST_GUARDED_COMPARISON_LABELS) \
		GDSCRIPT_FAST_PACKED_ARRAYS(LIST_FAST_PACKED_ARRAY_LABELS) \
		GDSCRIPT_FAST_COMPONENTS(LIST_FAST_COMPONENT_LABELS) \
		GDSCRIPT_STRING_CONCATENATIONS(LIST_STRING_CONCATENATION_LABELS) \
		&&OPCODE_SET_INDEXED_FAST_ARRAY, \
		&&OPCODE_GET_INDEXED_FAST_ARRAY, \
		&&OPCODE_TYPE_TEST_BUILTIN, \
		&&OPCODE_TYPE_TEST_ARRAY, \
		&&OPCODE_TYPE_TEST_DICTIONARY, \
		&&OPCODE_TYPE_TEST_NATIVE, \
		&&OPCODE_TYPE_TEST_SCRIPT, \
		&&OPCODE_SET_KEYED, \
		&&OPCODE_SET_KEYED_VALIDATED, \
		&&OPCODE_SET_INDEXED_VALIDATED, \
		&&OPCODE_GET_KEYED, \
		&&OPCODE_GET_KEYED_VALIDATED, \
		&&OPCODE_GET_INDEXED_VALIDATED, \
		&&OPCODE_SET_NAMED, \
		&&OPCODE_SET_NAMED_VALIDATED, \
		&&OPCODE_GET_NAMED, \
		&&OPCODE_GET_NAMED_VALIDATED, \
		&&OPCODE_SET_MEMBER, \
		&&OPCODE_GET_MEMBER, \
		&&OPCODE_SET_STATIC_VARIABLE, \
		&&OPCODE_GET_STATIC_VARIABLE, \
		&&OPCODE_ASSIGN, \
		&&OPCODE_ASSIGN_NULL, \
		&&OPCODE_ASSIGN_TRUE, \
		&&OPCODE_ASSIGN_FALSE, \
		&&OPCODE_ASSIGN_TYPED_BUILTIN, \
		&&OPCODE_ASSIGN_INT_TO_FLOAT, \
		&&OPCODE_ASSIGN_TYPED_ARRAY, \
		&&OPCODE_ASSIGN_TYPED_DICTIONARY, \
		&&OPCODE_ASSIGN_TYPED_NATIVE, \
		&&OPCODE_ASSIGN_TYPED_SCRIPT, \
		&&OPCODE_CAST_TO_BUILTIN, \
		&&OPCODE_CAST_TO_NATIVE, \
		&&OPCODE_CAST_TO_SCRIPT, \
		&&OPCODE_CONSTRUCT, \
		&&OPCODE_CONSTRUCT_VALIDATED, \
		&&OPCODE_CONSTRUCT_ARRAY, \
		&&OPCODE_CONSTRUCT_TYPED_ARRAY, \
		&&OPCODE_CONSTRUCT_DICTIONARY, \
		&&OPCODE_CONSTRUCT_TYPED_DICTIONARY, \
		&&OPCODE_CALL, \
		&&OPCODE_CALL_RETURN, \
		&&OPCODE_CALL_ASYNC, \
		&&OPCODE_CALL_UTILITY, \
		&&OPCODE_CALL_UTILITY_VALIDATED, \
		&&OPCODE_CALL_GDSCRIPT_UTILITY, \
		&&OPCODE_CALL_BUILTIN_TYPE_VALIDATED, \
		&&OPCODE_CALL_SELF_BASE, \
		&&OPCODE_CALL_METHOD_BIND, \
		&&OPCODE_CALL_METHOD_BIND_RET, \
		&&OPCODE_CALL_BUILTIN_STATIC, \
		&&OPCODE_CALL_NATIVE_STATIC, \
		&&OPCODE_CALL_NATIVE_STATIC_VALIDATED_RETURN, \
		&&OPCODE_CALL_NATIVE_STATIC_VALIDATED_NO_RETURN, \
		&&OPCODE_CALL_METHOD_BIND_VALIDATED_RETURN, \
		&&OPCODE_CALL_METHOD_BIND_VALIDATED_NO_RETURN, \
		&&OPCODE_AWAIT, \
		&&OPCODE_AWAIT_RESUME, \
		&&OPCODE_CREATE_LAMBDA, \
		&&OPCODE_CREATE_SELF_LAMBDA, \
		&&OPCODE_JUMP, \
		&&OPCODE_JUMP_IF, \
		&&OPCODE_JUMP_IF_NOT, \
		&&OPCODE_JUMP_TO_DEF_ARGUMENT, \
		&&OPCODE_JUMP_IF_SHARED, \
		&&OPCODE_RETURN, \
		&&OPCODE_RETURN_TYPED_BUILTIN, \
		&&OPCODE_RETURN_TYPED_ARRAY, \
		&&OPCODE_RETURN_TYPED_DICTIONARY, \
		&&OPCODE_RETURN_TYPED_NATIVE, \
		&&OPCODE_RETURN_TYPED_SCRIPT, \
		&&OPCODE_ITERATE_BEGIN, \
		&&OPCODE_ITERATE_BEGIN_INT, \
		&&OPCODE_ITERATE_BEGIN_FLOAT, \
		&&OPCODE_ITERATE_BEGIN_VECTOR2, \
		&&OPCODE_ITERATE_BEGIN_VECTOR2I, \
		&&OPCODE_ITERATE_BEGIN_VECTOR3, \
		&&OPCODE_ITERATE_BEGIN_VECTOR3I, \
		&&OPCODE_ITERATE_BEGIN_STRING, \
		&&OPCODE_ITERATE_BEGIN_DICTIONARY, \
		&&OPCODE_ITERATE_BEGIN_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_BYTE_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_INT32_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_INT64_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_FLOAT32_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_FLOAT64_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_STRING_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_VECTOR2_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_VECTOR3_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_COLOR_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_PACKED_VECTOR4_ARRAY, \
		&&OPCODE_ITERATE_BEGIN_OBJECT, \
		&&OPCODE_ITERATE_BEGIN_RANGE, \
		&&OPCODE_ITERATE, \
		&&OPCODE_ITERATE_INT, \
		&&OPCODE_ITERATE_FLOAT, \
		&&OPCODE_ITERATE_VECTOR2, \
		&&OPCODE_ITERATE_VECTOR2I, \
		&&OPCODE_ITERATE_VECTOR3, \
		&&OPCODE_ITERATE_VECTOR3I, \
		&&OPCODE_ITERATE_STRING, \
		&&OPCODE_ITERATE_DICTIONARY, \
		&&OPCODE_ITERATE_ARRAY, \
		&&OPCODE_ITERATE_PACKED_BYTE_ARRAY, \
		&&OPCODE_ITERATE_PACKED_INT32_ARRAY, \
		&&OPCODE_ITERATE_PACKED_INT64_ARRAY, \
		&&OPCODE_ITERATE_PACKED_FLOAT32_ARRAY, \
		&&OPCODE_ITERATE_PACKED_FLOAT64_ARRAY, \
		&&OPCODE_ITERATE_PACKED_STRING_ARRAY, \
		&&OPCODE_ITERATE_PACKED_VECTOR2_ARRAY, \
		&&OPCODE_ITERATE_PACKED_VECTOR3_ARRAY, \
		&&OPCODE_ITERATE_PACKED_COLOR_ARRAY, \
		&&OPCODE_ITERATE_PACKED_VECTOR4_ARRAY, \
		&&OPCODE_ITERATE_OBJECT, \
		&&OPCODE_ITERATE_RANGE, \
		&&OPCODE_STORE_GLOBAL, \
		&&OPCODE_STORE_NAMED_GLOBAL, \
		&&OPCODE_TYPE_ADJUST_BOOL, \
		&&OPCODE_TYPE_ADJUST_INT, \
		&&OPCODE_TYPE_ADJUST_FLOAT, \
		&&OPCODE_TYPE_ADJUST_STRING, \
		&&OPCODE_TYPE_ADJUST_VECTOR2, \
		&&OPCODE_TYPE_ADJUST_VECTOR2I, \
		&&OPCODE_TYPE_ADJUST_RECT2, \
		&&OPCODE_TYPE_ADJUST_RECT2I, \
		&&OPCODE_TYPE_ADJUST_VECTOR3, \
		&&OPCODE_TYPE_ADJUST_VECTOR3I, \
		&&OPCODE_TYPE_ADJUST_TRANSFORM2D, \
		&&OPCODE_TYPE_ADJUST_VECTOR4, \
		&&OPCODE_TYPE_ADJUST_VECTOR4I, \
		&&OPCODE_TYPE_ADJUST_PLANE, \
		&&OPCODE_TYPE_ADJUST_QUATERNION, \
		&&OPCODE_TYPE_ADJUST_AABB, \
		&&OPCODE_TYPE_ADJUST_BASIS, \
		&&OPCODE_TYPE_ADJUST_TRANSFORM3D, \
		&&OPCODE_TYPE_ADJUST_PROJECTION, \
		&&OPCODE_TYPE_ADJUST_COLOR, \
		&&OPCODE_TYPE_ADJUST_STRING_NAME, \
		&&OPCODE_TYPE_ADJUST_NODE_PATH, \
		&&OPCODE_TYPE_ADJUST_RID, \
		&&OPCODE_TYPE_ADJUST_OBJECT, \
		&&OPCODE_TYPE_ADJUST_CALLABLE, \
		&&OPCODE_TYPE_ADJUST_SIGNAL, \
		&&OPCODE_TYPE_ADJUST_DICTIONARY, \
		&&OPCODE_TYPE_ADJUST_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_BYTE_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_INT32_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_INT64_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_FLOAT32_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_FLOAT64_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_STRING_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_VECTOR2_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_VECTOR3_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_COLOR_ARRAY, \
		&&OPCODE_TYPE_ADJUST_PACKED_VECTOR4_ARRAY, \
		&&OPCODE_ASSERT, \
		&&OPCODE_BREAKPOINT, \
		&&OPCODE_LINE, \
		&&OPCODE_END \
	}; \
	static_assert(std_size(switch_table_ops) == (OPCODE_END + 1), "Opcodes in jump table aren't the same as opcodes in enum.");
// clang-format on

#define OPCODE(m_op) \
	m_op:
#define OPCODE_WHILE(m_test)
#define OPCODES_END \
	OPSEXIT:
#define OPCODES_OUT \
	OPSOUT:
#define OPCODE_SWITCH(m_test) goto *switch_table_ops[m_test];

#ifdef DEBUG_ENABLED
#define DISPATCH_OPCODE \
	last_opcode = LOAD_OPCODE; \
	goto *switch_table_ops[last_opcode]
#else // !DEBUG_ENABLED
#define DISPATCH_OPCODE goto *switch_table_ops[LOAD_OPCODE]
#endif // DEBUG_ENABLED

#define OPCODE_FALLTHROUGH
#define OPCODE_BREAK goto OPSEXIT
#define OPCODE_OUT goto OPSOUT
#else // !(defined(__GNUC__) || defined(__clang__))
#define OPCODES_TABLE
#define OPCODE(m_op) case m_op:
#define OPCODE_WHILE(m_test) while (m_test)
#define OPCODES_END
#define OPCODES_OUT
#define DISPATCH_OPCODE continue

#ifdef _MSC_VER
#define OPCODE_SWITCH(m_test) \
	__assume(m_test <= OPCODE_END); \
	switch (m_test)
#else // !_MSC_VER
#define OPCODE_SWITCH(m_test) switch (m_test)
#endif // _MSC_VER

#define OPCODE_FALLTHROUGH [[fallthrough]]
#define OPCODE_BREAK break
#define OPCODE_OUT break
#endif // defined(__GNUC__) || defined(__clang__)

// Helpers for VariantInternal methods in macros.
#define OP_GET_NIL get_int // Not used, it's just the missing operand of unary operators.
#define OP_GET_BOOL get_bool
#define OP_GET_INT get_int
#define OP_GET_FLOAT get_float
#define OP_GET_VECTOR2 get_vector2
#define OP_GET_VECTOR2I get_vector2i
#define OP_GET_VECTOR3 get_vector3
#define OP_GET_VECTOR3I get_vector3i
#define OP_GET_RECT2 get_rect2
#define OP_GET_VECTOR4 get_vector4
#define OP_GET_VECTOR4I get_vector4i
#define OP_GET_RECT2I get_rect2i
#define OP_GET_QUATERNION get_quaternion
#define OP_GET_COLOR get_color
#define OP_GET_STRING get_string
#define OP_GET_STRING_NAME get_string_name
#define OP_GET_NODE_PATH get_node_path
#define OP_GET_CALLABLE get_callable
#define OP_GET_SIGNAL get_signal
#define OP_GET_ARRAY get_array
#define OP_GET_DICTIONARY get_dictionary
#define OP_GET_PACKED_BYTE_ARRAY get_byte_array
#define OP_GET_PACKED_INT32_ARRAY get_int32_array
#define OP_GET_PACKED_INT64_ARRAY get_int64_array
#define OP_GET_PACKED_FLOAT32_ARRAY get_float32_array
#define OP_GET_PACKED_FLOAT64_ARRAY get_float64_array
#define OP_GET_PACKED_STRING_ARRAY get_string_array
#define OP_GET_PACKED_VECTOR2_ARRAY get_vector2_array
#define OP_GET_PACKED_VECTOR3_ARRAY get_vector3_array
#define OP_GET_PACKED_COLOR_ARRAY get_color_array
#define OP_GET_PACKED_VECTOR4_ARRAY get_vector4_array
#define OP_GET_TRANSFORM3D get_transform
#define OP_GET_TRANSFORM2D get_transform2d
#define OP_GET_PROJECTION get_projection
#define OP_GET_PLANE get_plane
#define OP_GET_AABB get_aabb
#define OP_GET_BASIS get_basis
#define OP_GET_RID get_rid

#define METHOD_CALL_ON_NULL_VALUE_ERROR(method_pointer) "Cannot call method '" + (method_pointer)->get_name() + "' on a null value."
#define METHOD_CALL_ON_FREED_INSTANCE_ERROR(method_pointer) "Cannot call method '" + (method_pointer)->get_name() + "' on a previously freed instance."

// Same as `Variant::get_validated_object()`, for a variant which certainly is an object.
_FORCE_INLINE_ static Object *_get_validated_object(const Variant *p_variant) {
	const ObjectID id = VariantInternal::get_object_id(p_variant);
	if (likely(id.is_ref_counted() || ObjectDB::get_instance(id))) {
		return const_cast<Object *>(*VariantInternal::get_object(p_variant));
	}
	return nullptr;
}

_FORCE_INLINE_ bool GDScriptFunction::InlineCache::_get_layout_id(const Object *p_object, uint64_t &r_layout_id) {
	r_layout_id = 0;
	const ScriptInstance *script_instance = p_object->get_script_instance();
	if (script_instance) {
		const uint64_t *layout_id_ptr = script_instance->get_layout_id_ptr();
		if (unlikely(!layout_id_ptr)) {
			return false;
		}
		r_layout_id = *layout_id_ptr;
	}
	return true;
}

_FORCE_INLINE_ const GDScriptFunction::InlineCache::Entry *GDScriptFunction::InlineCache::find_callable(const Object *p_object, const StringName &p_method) const {
	uint64_t layout_id;
	if (unlikely(!_get_layout_id(p_object, layout_id))) {
		return nullptr;
	}

	const GDType *native_type = &p_object->get_gdtype();
	for (const CallableEntry *entry = first_callable.load(std::memory_order_acquire); entry; entry = static_cast<const CallableEntry *>(entry->next.load(std::memory_order_acquire))) {
		if (entry->layout_id == layout_id && entry->native_type == native_type && entry->callable_method == p_method) {
			return entry;
		}
	}
	return nullptr;
}

_FORCE_INLINE_ const GDScriptFunction::InlineCache::Entry *GDScriptFunction::InlineCache::find(const Object *p_object) const {
	uint64_t layout_id;
	if (unlikely(!_get_layout_id(p_object, layout_id))) {
		return nullptr;
	}

	const GDType *native_type = &p_object->get_gdtype();
	if (unlikely(!first.is_set.load(std::memory_order_acquire))) {
		return nullptr;
	}
	if (likely(first.layout_id == layout_id && first.native_type == native_type)) {
		return &first;
	}
	for (const Entry *entry = first.next.load(std::memory_order_acquire); entry; entry = entry->next.load(std::memory_order_acquire)) {
		if (entry->layout_id == layout_id && entry->native_type == native_type) {
			return entry;
		}
	}
	return nullptr;
}

_FORCE_INLINE_ const GDScriptFunction::InlineCache::Entry *GDScriptFunction::InlineCache::find_class_call(const GDScript *p_script) const {
	if (unlikely(!first.is_set.load(std::memory_order_acquire))) {
		return nullptr;
	}
	for (const Entry *entry = &first; entry; entry = entry->next.load(std::memory_order_acquire)) {
		if (entry->layout_id == p_script->layout_id && !entry->native_type) {
			return entry;
		}
	}
	return nullptr;
}

_FORCE_INLINE_ const GDScriptFunction::InlineCache::Entry *GDScriptFunction::InlineCache::find_native(const Object *p_object) const {
	const GDType *native_type = &p_object->get_gdtype();
	if (unlikely(!first.is_set.load(std::memory_order_acquire))) {
		return nullptr;
	}
	for (const Entry *entry = &first; entry; entry = entry->next.load(std::memory_order_acquire)) {
		if (entry->native_type == native_type) {
			return entry;
		}
	}
	return nullptr;
}

_FORCE_INLINE_ const GDScriptFunction::InlineCache::BuiltinMethod *GDScriptFunction::InlineCache::find_builtin_method(Variant::Type p_type, const Variant **p_args, int p_argcount) const {
	for (const BuiltinMethod *method = first_builtin_method.load(std::memory_order_acquire); method; method = method->next) {
		if (method->base_type != p_type) {
			continue;
		}
		for (int i = 0; i < p_argcount; i++) {
			if (method->argument_types[i] != Variant::NIL && method->argument_types[i] != p_args[i]->get_type()) {
				return nullptr;
			}
		}
		return method;
	}
	return nullptr;
}

// Finds a member of the types which are just some numbers without having to look for its name. The position is the one in "xyzwrgba".
// It's null if the value doesn't have the member, or it isn't one of those types.
_FORCE_INLINE_ static void *_get_component(Variant *p_base, uint32_t p_position, bool &r_is_integer) {
	r_is_integer = false;
	uint32_t count;
	switch (p_base->get_type()) {
		case Variant::VECTOR2: {
			count = 2;
		} break;
		case Variant::VECTOR3: {
			count = 3;
		} break;
		case Variant::VECTOR4:
		case Variant::QUATERNION: {
			count = 4;
		} break;
		case Variant::VECTOR2I: {
			count = 2;
			r_is_integer = true;
		} break;
		case Variant::VECTOR3I: {
			count = 3;
			r_is_integer = true;
		} break;
		case Variant::VECTOR4I: {
			count = 4;
			r_is_integer = true;
		} break;
		case Variant::COLOR: {
			if constexpr (!std::is_same_v<real_t, float>) {
				return nullptr;
			}
			p_position -= 4;
			count = 4;
		} break;
		default: {
			return nullptr;
		}
	}
	if (p_position >= count) {
		return nullptr;
	}

	// All of these types are stored right at the beginning of the data of the variant.
	uint8_t *data = reinterpret_cast<uint8_t *>(VariantInternal::get_vector2(p_base));
	return data + p_position * (r_is_integer ? sizeof(int32_t) : sizeof(real_t));
}

// Size of `OPCODE_OPERATOR`: the opcode, addresses of the operands and the result, operator, signature, type of the result,
// how many times it was specialized, and the pointer to the evaluator.
static constexpr int GENERIC_OPERATOR_SIZE = 8 + sizeof(Variant::ValidatedOperatorEvaluator) / sizeof(int);

// The parts of the bytecode which change while running can be used by many threads at the same time.
_FORCE_INLINE_ static std::atomic<int> *_get_atomic(int *p_code) {
	static_assert(sizeof(std::atomic<int>) == sizeof(int) && std::atomic<int>::is_always_lock_free);
	return reinterpret_cast<std::atomic<int> *>(p_code);
}

// Another thread may be specializing the instruction. Both opcodes work, so the order doesn't matter.
#define LOAD_OPCODE _get_atomic(&_code_ptr[ip])->load(std::memory_order_relaxed)

// Turns the given `OPCODE_OPERATOR` into the instruction which only works with the given types, if there's one.
_NO_INLINE_ static void _specialize_operator(int *p_code, Variant::Type p_left, Variant::Type p_right) {
	struct Definition {
		Variant::Operator op;
		Variant::Type left;
		Variant::Type right;
		GDScriptFunction::Opcode opcode;
		bool is_comparison;
	};

	// clang-format off
	static constexpr Definition definitions[] = {
#define DEFINE_ARITHMETIC(m_name, m_op, m_left, m_right, m_result, m_expression) { Variant::m_op, Variant::m_left, Variant::m_right, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, false },
#define DEFINE_COMPARISON(m_name, m_op, m_left, m_right, m_expression) { Variant::m_op, Variant::m_left, Variant::m_right, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, true },
		GDSCRIPT_FAST_ARITHMETIC_OPERATORS(DEFINE_ARITHMETIC)
		GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS(DEFINE_ARITHMETIC)
		GDSCRIPT_FAST_COMPARISON_OPERATORS(DEFINE_COMPARISON)
#define DEFINE_OBJECT_EQUALITY(m_name, m_op, m_equal) \
		{ Variant::m_op, Variant::OBJECT, Variant::OBJECT, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, true }, \
		{ Variant::m_op, Variant::OBJECT, Variant::NIL, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, true }, \
		{ Variant::m_op, Variant::NIL, Variant::OBJECT, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, true }, \
		{ Variant::m_op, Variant::NIL, Variant::NIL, GDScriptFunction::OPCODE_OPERATOR_GUARDED_##m_name, true },
		GDSCRIPT_OBJECT_EQUALITY_OPERATORS(DEFINE_OBJECT_EQUALITY)
#undef DEFINE_ARITHMETIC
#undef DEFINE_COMPARISON
#undef DEFINE_OBJECT_EQUALITY
		{ Variant::OP_ADD, Variant::STRING, Variant::STRING, GDScriptFunction::OPCODE_OPERATOR_GUARDED_ADD_STRING_STRING, false },
	};
	// clang-format on

	// The first time isn't always representative (e.g. a sum of floats usually starts with an integer), but there's
	// nothing to gain from changing it over and over if the types are never the same.
	constexpr int MAX_SPECIALIZATIONS = 8;
	std::atomic<int> *count = _get_atomic(&p_code[7]);
	if (count->load(std::memory_order_relaxed) >= MAX_SPECIALIZATIONS) {
		return;
	}
	count->fetch_add(1, std::memory_order_relaxed);

	for (const Definition &definition : definitions) {
		if (definition.op != p_code[4] || definition.left != p_left || definition.right != p_right) {
			continue;
		}

		int opcode = definition.opcode;
		const int target = p_code[3];
		const int *next = &p_code[GENERIC_OPERATOR_SIZE];
		const int next_opcode = _get_atomic(&p_code[GENERIC_OPERATOR_SIZE])->load(std::memory_order_relaxed);
		if (definition.is_comparison) {
			if (next_opcode == GDScriptFunction::OPCODE_JUMP_IF && next[1] == target) {
				opcode += 1; // The one ending in `_JUMP_IF`.
			} else if (next_opcode == GDScriptFunction::OPCODE_JUMP_IF_NOT && next[1] == target) {
				opcode += 2; // The one ending in `_JUMP_IF_NOT`.
			}
		} else if (next_opcode == GDScriptFunction::OPCODE_ASSIGN && next[2] == target) {
			opcode += 1; // The one ending in `_ASSIGN`.
		}
		_get_atomic(&p_code[0])->store(opcode, std::memory_order_relaxed);
		return;
	}
}

_FORCE_INLINE_ static bool _is_object_or_null(const Variant *p_value) {
	return p_value->get_type() == Variant::OBJECT || p_value->get_type() == Variant::NIL;
}

// Whether both are the same object, or none of them is one. The ones that were freed don't count as objects.
_FORCE_INLINE_ static bool _is_same_object(const Variant *p_left, const Variant *p_right) {
	const bool are_objects = p_left->get_type() == Variant::OBJECT && p_right->get_type() == Variant::OBJECT;
	if (are_objects && VariantInternal::get_object_id(p_left) == VariantInternal::get_object_id(p_right)) {
		return true;
	}
	// They are different, so they can only be the same if there's none.
	return !p_left->get_validated_object() && !p_right->get_validated_object();
}

_FORCE_INLINE_ static void _assign_string(Variant *r_dst, String &&p_string) {
	if (r_dst->get_type() != Variant::STRING) {
		VariantInternal::initialize(r_dst, Variant::STRING);
	}
	*VariantInternal::get_string(r_dst) = std::move(p_string);
}

// The inlined one needs a lot of code and stack because of all the types, so it's only used where the type usually has to be set.
_NO_INLINE_ static void _initialize_rarely(Variant *r_dst, Variant::Type p_type) {
	VariantInternal::initialize(r_dst, p_type);
}

// Assigns a value from or to an element of a container, in case that clearing the previous value has side effects
// on the container.
_FORCE_INLINE_ static void _assign_element(Variant *r_dst, const Variant &p_element) {
	if (likely(!VariantInternal::needs_deinit(r_dst->get_type()))) {
		*r_dst = p_element;
	} else {
		Variant element = p_element;
		*r_dst = std::move(element);
	}
}

// Allows using a name as the key of a dictionary without counting another reference. The name has to outlive it.
class NameKey {
	union {
		Variant variant;
	};

public:
	_FORCE_INLINE_ explicit NameKey(const StringName &p_name) {
		memnew_placement(&variant, Variant);
		VariantInternal::init_generic<StringName>(&variant);
		memcpy((void *)VariantInternal::get_string_name(&variant), (const void *)&p_name, sizeof(StringName));
	}
	_FORCE_INLINE_ ~NameKey() {} // Doesn't destroy the variant, as it doesn't own the name.

	NameKey(const NameKey &) = delete;
	void operator=(const NameKey &) = delete;

	_FORCE_INLINE_ operator const Variant &() const { return variant; }
};

_FORCE_INLINE_ static void _assign_bool(Variant *r_dst, bool p_value) {
	VariantInternal::clear_and_set_type(r_dst, Variant::BOOL);
	VariantInternal::set_bool(r_dst, p_value);
}

// Objects are all over the memory, so begin to load the ones that a loop is going to use soon. It's fine if they were freed.
_FORCE_INLINE_ static void _prefetch_next_element(const Vector<Variant> &p_elements, int64_t p_index) {
	constexpr int64_t DISTANCE = 4;
	if (p_index + DISTANCE < p_elements.size()) {
		const Variant *element = p_elements.ptr() + p_index + DISTANCE;
		if (element->get_type() == Variant::OBJECT) {
			prefetch_read(*VariantInternal::get_object(element));
		}
	}
}

// Conditions are booleans most of the time.
_FORCE_INLINE_ static bool _is_true(const Variant *p_variant) {
	return likely(p_variant->get_type() == Variant::BOOL) ? *VariantInternal::get_bool(p_variant) : p_variant->booleanize();
}

// Not inlined, as the memory from `alloca()` is only released when returning.
_NO_INLINE_ bool GDScriptFunction::_get_static_variable(const Object *p_object, const StringName &p_name, InlineCache &p_cache, Variant *r_dst) {
	if (&p_object->get_gdtype() != &GDScript::get_gdtype_static() || p_object->get_script_instance()) {
		return false;
	}

	const GDScript *script = static_cast<const GDScript *>(p_object);
	const InlineCache::Entry *entry = p_cache.find_class_call(script);
	if (unlikely(!entry)) {
		if (!p_cache.add_static_variable(script, p_name, false)) {
			return false;
		}
		entry = p_cache.find_class_call(script);
		if (!entry) {
			return false;
		}
	}
	_assign_element(r_dst, entry->static_owner->static_variables.ptr()[entry->member_index]);
	return true;
}

_NO_INLINE_ bool GDScriptFunction::_set_static_variable(const Object *p_object, const StringName &p_name, InlineCache &p_cache, const Variant *p_value) {
	if (&p_object->get_gdtype() != &GDScript::get_gdtype_static() || p_object->get_script_instance()) {
		return false;
	}

	const GDScript *script = static_cast<const GDScript *>(p_object);
	const InlineCache::Entry *entry = p_cache.find_class_call(script);
	if (unlikely(!entry)) {
		if (!p_cache.add_static_variable(script, p_name, true)) {
			return false;
		}
		entry = p_cache.find_class_call(script);
		if (!entry) {
			return false;
		}
	}
	if (entry->value_type != Variant::VARIANT_MAX && entry->value_type != p_value->get_type()) {
		return false; // Has to be converted.
	}
	const Variant value = *p_value; // In case that overwriting the current value has side effects.
	entry->static_owner->static_variables.ptrw()[entry->member_index] = value;
	return true;
}

_NO_INLINE_ void GDScriptFunction::_call_bound(const CallableCustomBind *p_bind, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err) {
	const Callable &callable = p_bind->get_callable();
	Object *obj = callable.is_standard() ? ObjectDB::get_instance(callable.get_object_id()) : nullptr;
	if (likely(obj)) {
		const InlineCache::Entry *entry = p_cache.find_callable(obj, callable.get_standard_method());
		if (likely(entry)) {
			const Vector<Variant> &binds = p_bind->get_binds();
			const int bind_count = binds.size();
			const Variant *binds_ptr = binds.ptr();
			const Variant **args = (const Variant **)alloca(sizeof(Variant *) * (p_argcount + bind_count));
			for (int i = 0; i < p_argcount; i++) {
				args[i] = p_args[i];
			}
			for (int i = 0; i < bind_count; i++) {
				args[p_argcount + i] = &binds_ptr[i];
			}

#ifdef DEBUG_ENABLED
			_ObjectDebugLock debug_lock(obj);
#endif
			if (entry->kind == InlineCache::Entry::SCRIPT_FUNCTION) {
				entry->load_function_early();
				entry->function->call_to(r_ret, static_cast<GDScriptInstance *>(obj->get_script_instance()), args, p_argcount + bind_count, r_err);
			} else {
				r_ret = entry->method->call(obj, args, p_argcount + bind_count, r_err);
			}
			return;
		}
		p_cache.add_callable(obj, callable.get_standard_method());
	}
	p_bind->call_if_valid(p_args, p_argcount, r_ret, r_err);
}

// The part of `_call_method()` which isn't inlined, as every call of a script function would need more stack because of it.
_NO_INLINE_ void GDScriptFunction::_call_other_method(Variant *p_base, const StringName &p_method, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err) {
	if (p_base->get_type() == Variant::OBJECT) {
		Object *obj = *VariantInternal::get_object(p_base);
#ifdef DEBUG_ENABLED
		if (obj && EngineDebugger::is_active()) {
			obj = p_base->get_validated_object();
		}
#endif
		if (likely(obj)) {
			if (&obj->get_gdtype() == &GDScript::get_gdtype_static() && !obj->get_script_instance()) {
				GDScript *base_script = static_cast<GDScript *>(obj);
				const InlineCache::Entry *entry = p_cache.find_class_call(base_script);
				if (likely(entry)) {
					if (entry->kind == InlineCache::Entry::SCRIPT_FUNCTION) {
						entry->load_function_early();
						entry->function->call_to(r_ret, nullptr, p_args, p_argcount, r_err);
						return;
					}
					{
#ifdef DEBUG_ENABLED
						_ObjectDebugLock debug_lock(obj);
#endif
						r_err.error = Callable::CallError::CALL_OK;
						memnew_placement(&r_ret, Variant(entry->method->call(obj, p_args, p_argcount, r_err)));
					}
					if (unlikely(r_err.error == Callable::CallError::CALL_ERROR_INVALID_METHOD) && base_script->native.is_valid()) {
						r_ret = base_script->native->callp(p_method, p_args, p_argcount, r_err);
					}
					return;
				}
				p_cache.add_class_call(base_script, p_method);
			} else if (&obj->get_gdtype() == &GDScriptNativeClass::get_gdtype_static() && p_argcount == 0 && p_method == SNAME("new") && !obj->get_script_instance()) {
				// Same as `GDScriptNativeClass::callp()`, but without looking for the method.
#ifdef DEBUG_ENABLED
				_ObjectDebugLock debug_lock(obj);
#endif
				r_err.error = Callable::CallError::CALL_OK;
				memnew_placement(&r_ret, Variant(static_cast<GDScriptNativeClass *>(obj)->_new()));
				return;
			} else {
				p_cache.add_call(obj, p_method);
			}
		}
	} else if (p_base->get_type() == Variant::CALLABLE && p_method == CoreStringName(call)) {
		const Callable &callable = *VariantInternal::get_callable(p_base);
		r_err.error = Callable::CallError::CALL_OK;
		if (callable.is_standard()) {
			Object *obj = ObjectDB::get_instance(callable.get_object_id());
			if (likely(obj)) {
				const InlineCache::Entry *entry = p_cache.find_callable(obj, callable.get_standard_method());
				if (likely(entry)) {
#ifdef DEBUG_ENABLED
					_ObjectDebugLock debug_lock(obj);
#endif
					if (entry->kind == InlineCache::Entry::SCRIPT_FUNCTION) {
						entry->load_function_early();
						entry->function->call_to(r_ret, static_cast<GDScriptInstance *>(obj->get_script_instance()), p_args, p_argcount, r_err);
					} else {
						r_ret = entry->method->call(obj, p_args, p_argcount, r_err);
					}
					return;
				}
				p_cache.add_callable(obj, callable.get_standard_method());
			}
		} else if (callable.is_custom()) {
			const CallableCustom *custom = callable.get_custom();
			if (custom->get_direct_call_type() == CallableCustom::DIRECT_CALL_GDSCRIPT_LAMBDA) {
				GDScriptFunction *function = static_cast<const GDScriptLambdaCallable *>(custom)->get_direct_function();
				if (likely(function)) {
					function->call_to(r_ret, nullptr, p_args, p_argcount, r_err);
					return;
				}
			} else if (custom->get_direct_call_type() == CallableCustom::DIRECT_CALL_BIND) {
				_call_bound(static_cast<const CallableCustomBind *>(custom), p_cache, p_args, p_argcount, r_ret, r_err);
				return;
			}
		}
		callable.callp(p_args, p_argcount, r_ret, r_err);
		return;
	}
	if (p_base->get_type() != Variant::OBJECT) {
		const InlineCache::BuiltinMethod *method = p_cache.find_builtin_method(p_base->get_type(), p_args, p_argcount);
		if (likely(method)) {
			r_err.error = Callable::CallError::CALL_OK;
			if (method->return_type != Variant::NIL) {
				VariantInternal::initialize(&r_ret, method->return_type);
			}
			if (likely(p_argcount == method->argument_count)) {
				method->function(p_base, p_args, p_argcount, &r_ret);
			} else {
				const Variant *args[InlineCache::BuiltinMethod::MAX_ARGUMENTS];
				for (int i = 0; i < p_argcount; i++) {
					args[i] = p_args[i];
				}
				for (int i = p_argcount; i < method->argument_count; i++) {
					args[i] = &method->missing_arguments.ptr()[i - p_argcount];
				}
				method->function(p_base, args, method->argument_count, &r_ret);
			}
			return;
		}
		p_cache.add_builtin_method(p_base->get_type(), p_method, p_argcount);
	}
	p_base->callp(p_method, p_args, p_argcount, r_ret, r_err);
}

// Same as calling the method through `Variant::callp()`. The returned value has to be null initially.
_FORCE_INLINE_ void GDScriptFunction::_call_method(Variant *p_base, const StringName &p_method, InlineCache &p_cache, const Variant **p_args, int p_argcount, Variant &r_ret, Callable::CallError &r_err) {
	if (p_base->get_type() == Variant::OBJECT) {
		Object *obj = *VariantInternal::get_object(p_base);
#ifdef DEBUG_ENABLED
		if (obj && EngineDebugger::is_active()) {
			obj = p_base->get_validated_object();
		}
#endif
		if (likely(obj)) {
			const InlineCache::Entry *entry = p_cache.find(obj);
			if (likely(entry)) {
#ifdef DEBUG_ENABLED
				_ObjectDebugLock debug_lock(obj);
#endif
				if (entry->kind == InlineCache::Entry::SCRIPT_FUNCTION) {
					entry->load_function_early();
					p_cache.load_next_early();
					entry->function->call_to(r_ret, static_cast<GDScriptInstance *>(obj->get_script_instance()), p_args, p_argcount, r_err);
				} else {
					r_err.error = Callable::CallError::CALL_OK;
					memnew_placement(&r_ret, Variant(entry->method->call(obj, p_args, p_argcount, r_err)));
				}
				return;
			}
		}
	}
	_call_other_method(p_base, p_method, p_cache, p_args, p_argcount, r_ret, r_err);
}

// Instructions are used through pointers instead of indices, because the pointer to the current one is needed all the time
// and there wouldn't be enough registers to also keep the start of the code in one of them.
struct Code {
	int *start;

	_FORCE_INLINE_ int &operator[](int *p_instruction) const { return *p_instruction; }
	_FORCE_INLINE_ int *operator+(int p_index) const { return start + p_index; }
	_FORCE_INLINE_ int get_index(const int *p_instruction) const { return int(p_instruction - start); }
};

// Calls the methods of an object which is used as an iterator, and returns whether there's another element. It isn't inlined because every
// call of a script function would need more stack.
_NO_INLINE_ static bool _iterate_object(Object *p_object, const StringName &p_method, const Variant *p_container, Variant *r_counter, Variant *r_iterator, [[maybe_unused]] String &r_err_text) {
	Array ref = { *r_counter };
	Variant vref;
	VariantInternal::initialize(&vref, Variant::ARRAY);
	*VariantInternal::get_array(&vref) = ref;

	const Variant *args[] = { &vref };

	Callable::CallError ce;
	Variant has_next = p_object->callp(p_method, args, 1, ce);

#ifdef DEBUG_ENABLED
	if (ref.size() != 1 || ce.error != Callable::CallError::CALL_OK) {
		r_err_text = vformat(R"(There was an error calling "_iter_next" on iterator object of type %s.)", *p_container);
		return false;
	}
#endif
	if (!has_next.booleanize()) {
		return false;
	}
	*r_counter = ref[0];

	*r_iterator = p_object->callp(CoreStringName(_iter_get), (const Variant **)&r_counter, 1, ce);
#ifdef DEBUG_ENABLED
	if (ce.error != Callable::CallError::CALL_OK) {
		r_err_text = vformat(R"(There was an error calling "_iter_get" on iterator object of type %s.)", *p_container);
	}
#endif
	return true;
}

// Instructions which change the type of a variable that a native function is going to write to: name, type in C++.
#define GDSCRIPT_TYPE_ADJUSTMENTS(X) \
	X(BOOL, bool) \
	X(INT, int64_t) \
	X(FLOAT, double) \
	X(STRING, String) \
	X(VECTOR2, Vector2) \
	X(VECTOR2I, Vector2i) \
	X(RECT2, Rect2) \
	X(RECT2I, Rect2i) \
	X(VECTOR3, Vector3) \
	X(VECTOR3I, Vector3i) \
	X(TRANSFORM2D, Transform2D) \
	X(VECTOR4, Vector4) \
	X(VECTOR4I, Vector4i) \
	X(PLANE, Plane) \
	X(QUATERNION, Quaternion) \
	X(AABB, AABB) \
	X(BASIS, Basis) \
	X(TRANSFORM3D, Transform3D) \
	X(PROJECTION, Projection) \
	X(COLOR, Color) \
	X(STRING_NAME, StringName) \
	X(NODE_PATH, NodePath) \
	X(RID, RID) \
	X(OBJECT, Object *) \
	X(CALLABLE, Callable) \
	X(SIGNAL, Signal) \
	X(DICTIONARY, Dictionary) \
	X(ARRAY, Array) \
	X(PACKED_BYTE_ARRAY, PackedByteArray) \
	X(PACKED_INT32_ARRAY, PackedInt32Array) \
	X(PACKED_INT64_ARRAY, PackedInt64Array) \
	X(PACKED_FLOAT32_ARRAY, PackedFloat32Array) \
	X(PACKED_FLOAT64_ARRAY, PackedFloat64Array) \
	X(PACKED_STRING_ARRAY, PackedStringArray) \
	X(PACKED_VECTOR2_ARRAY, PackedVector2Array) \
	X(PACKED_VECTOR3_ARRAY, PackedVector3Array) \
	X(PACKED_COLOR_ARRAY, PackedColorArray) \
	X(PACKED_VECTOR4_ARRAY, PackedVector4Array)

#ifdef DEBUG_ENABLED
#define OPCODE_OF_TYPE_ADJUSTMENT(m_v_type, m_c_type) OPCODE(OPCODE_TYPE_ADJUST_##m_v_type)

// All of the instructions above in one, as each of them would need a lot of code in the interpreter with the debug checks.
_NO_INLINE_ void GDScriptFunction::_adjust_type(Variant *r_variant, Opcode p_opcode) {
#define ADJUST_TYPE(m_v_type, m_c_type) \
	case OPCODE_TYPE_ADJUST_##m_v_type: { \
		VariantTypeAdjust<m_c_type>::adjust(r_variant); \
	} break;

	switch (p_opcode) {
		GDSCRIPT_TYPE_ADJUSTMENTS(ADJUST_TYPE)
		default:
			break;
	}
#undef ADJUST_TYPE
}
#endif // DEBUG_ENABLED

// Which of the operators are part of the interpreter itself, and which ones of the separate functions. See `GDSCRIPT_SEPARATE_OPERATORS`.
#define NO_OPERATORS(X)
#ifndef GDSCRIPT_SEPARATE_OPERATORS
#define INLINED_ARITHMETIC_OPERATORS GDSCRIPT_FAST_ARITHMETIC_OPERATORS
#define INLINED_INTEGER_DIVISION_OPERATORS GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS
#define INLINED_COMPARISON_OPERATORS GDSCRIPT_FAST_COMPARISON_OPERATORS
#elif defined(DEBUG_ENABLED) // They need a lot more code because of the checks.
#define INLINED_ARITHMETIC_OPERATORS NO_OPERATORS
#define INLINED_INTEGER_DIVISION_OPERATORS NO_OPERATORS
#define INLINED_COMPARISON_OPERATORS NO_OPERATORS
#define SEPARATE_ARITHMETIC_OPERATORS GDSCRIPT_FAST_ARITHMETIC_OPERATORS
#define SEPARATE_INTEGER_DIVISION_OPERATORS GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS
#define SEPARATE_COMPARISON_OPERATORS GDSCRIPT_FAST_COMPARISON_OPERATORS
#else
#define INLINED_ARITHMETIC_OPERATORS GDSCRIPT_FAST_NUMBER_ARITHMETIC_OPERATORS
#define INLINED_INTEGER_DIVISION_OPERATORS GDSCRIPT_FAST_INTEGER_DIVISION_OPERATORS
#define INLINED_COMPARISON_OPERATORS GDSCRIPT_FAST_NUMBER_COMPARISON_OPERATORS
#define SEPARATE_ARITHMETIC_OPERATORS GDSCRIPT_FAST_VECTOR_ARITHMETIC_OPERATORS
#define SEPARATE_INTEGER_DIVISION_OPERATORS NO_OPERATORS
#define SEPARATE_COMPARISON_OPERATORS GDSCRIPT_FAST_OTHER_COMPARISON_OPERATORS
#endif

// Creates an argument from a value of another type, if that's possible. It isn't inlined because every call would need more stack.
_NO_INLINE_ bool GDScriptFunction::_convert_argument(int p_index, const Variant *p_value, Variant *r_argument, Callable::CallError &r_err) const {
	const GDScriptDataType &type = argument_types[p_index];
	if (type.is_type(*p_value, true)) {
		if (type.kind != GDScriptDataType::BUILTIN) {
			memnew_placement(r_argument, Variant(*p_value));
			return true;
		}
		if (type.builtin_type == Variant::DICTIONARY && type.has_container_element_types()) {
			const GDScriptDataType &key_type = type.get_container_element_type_or_variant(0);
			const GDScriptDataType &value_type = type.get_container_element_type_or_variant(1);
			Dictionary dict(p_value->operator Dictionary(), key_type.builtin_type, key_type.native_type, key_type.script_type, value_type.builtin_type, value_type.native_type, value_type.script_type);
			memnew_placement(r_argument, Variant(dict));
			return true;
		}
		if (type.builtin_type == Variant::ARRAY && type.has_container_element_type(0)) {
			const GDScriptDataType &element_type = type.container_element_types[0];
			Array array(p_value->operator Array(), element_type.builtin_type, element_type.native_type, element_type.script_type);
			memnew_placement(r_argument, Variant(array));
			return true;
		}
		Variant variant;
		Variant::construct(type.builtin_type, variant, &p_value, 1, r_err);
		if (likely(!r_err.error)) {
			memnew_placement(r_argument, Variant(variant));
			return true;
		}
	}
	r_err.error = Callable::CallError::CALL_ERROR_INVALID_ARGUMENT;
	r_err.argument = p_index;
	r_err.expected = type.builtin_type;
	return false;
}

Variant GDScriptFunction::call(GDScriptInstance *p_instance, const Variant **p_args, int p_argcount, Callable::CallError &r_err, CallState *p_state) {
	Variant ret;
	call_to(ret, p_instance, p_args, p_argcount, r_err, p_state);
	return ret;
}

void GDScriptFunction::call_to(Variant &r_ret, GDScriptInstance *p_instance, const Variant **p_args, int p_argcount, Callable::CallError &r_err, CallState *p_state) {
	GodotProfileZoneScript(this, source, name, name, _initial_line);

	OPCODES_TABLE;

	// Keep it at hand, as it's needed for each and every instruction.
	GODOT_GCC_WARNING_PUSH_AND_IGNORE("-Wshadow")
	GODOT_CLANG_WARNING_PUSH_AND_IGNORE("-Wshadow")
	GODOT_MSVC_WARNING_PUSH_AND_IGNORE(4458) // Declaration hides class member.
	const Code _code_ptr = { this->_code_ptr };
	GODOT_MSVC_WARNING_POP
	GODOT_CLANG_WARNING_POP
	GODOT_GCC_WARNING_POP
	prefetch_read(&_global_names_ptr); // The addresses of the tables, which come right after what's needed first.
	if (!_code_ptr.start) {
		r_ret = _get_default_variant_for_data_type(return_type);
		return;
	}

	r_err.error = Callable::CallError::CALL_OK;

	static thread_local int call_depth = 0;
	if (unlikely(++call_depth > MAX_CALL_DEPTH)) {
		call_depth--;
#ifdef DEBUG_ENABLED
		_print_stack_overflow(p_instance);
#endif
		r_ret = _get_default_variant_for_data_type(return_type);
		return;
	}

	Variant *stack = nullptr;
	Variant **instruction_args = nullptr;
	int defarg = 0;

	uint32_t alloca_size = 0;
	GDScript *script;
	int *ip = _code_ptr.start;
	int line = _initial_line;

	if (p_state) {
		// Use existing (supplied) state (awaited).
		stack = (Variant *)p_state->stack.ptr();
		instruction_args = (Variant **)&p_state->stack.ptr()[sizeof(Variant) * p_state->stack_size]; // `ptr()` to avoid bounds check.
		line = p_state->line;
		ip = _code_ptr + p_state->ip;
		alloca_size = p_state->stack.size();
		script = p_state->script;
		p_instance = p_state->instance;
		defarg = p_state->defarg;

		// Responsibility for the stack is moved from `GDScriptFunctionState` to this method. So, we reset `p_state->stack_size`
		// to prevent `GDScriptFunctionState::_clear_stack()` from clearing the stack again.
		// NOTE: Strictly speaking, ownership doesn't move. However, we can be sure that `p_state->stack` won't be cleared
		// before the current call completes, and that `p_state` won't be resumed again.
		p_state->stack_size = 0;
	} else {
		if (p_argcount != _argument_count) {
			if (p_argcount > _argument_count) {
				if (!is_vararg()) {
					r_err.error = Callable::CallError::CALL_ERROR_TOO_MANY_ARGUMENTS;
					r_err.expected = _argument_count;
					call_depth--;
					r_ret = _get_default_variant_for_data_type(return_type);
					return;
				}
			} else if (p_argcount < _argument_count - _default_arg_count) {
				r_err.error = Callable::CallError::CALL_ERROR_TOO_FEW_ARGUMENTS;
				r_err.expected = _argument_count - _default_arg_count;
				call_depth--;
				r_ret = _get_default_variant_for_data_type(return_type);
				return;
			} else {
				defarg = _argument_count - p_argcount;
			}
		}

		alloca_size = sizeof(Variant *) * FIXED_ADDRESSES_MAX + sizeof(Variant *) * _instruction_args_size + sizeof(Variant) * _stack_size;

		uint8_t *aptr = (uint8_t *)alloca(alloca_size);
		stack = (Variant *)aptr;

		const int non_vararg_arg_count = MIN(p_argcount, _argument_count);
		for (int i = 0; i < non_vararg_arg_count; i++) {
			const uint8_t fast_type = _argument_fast_types_ptr[i];
			if (likely(fast_type == Variant::VARIANT_MAX || (fast_type == p_args[i]->get_type() && fast_type != Variant::NIL))) {
				memnew_placement(&stack[i + FIXED_ADDRESSES_MAX], Variant(*p_args[i]));
				continue;
			}
			// If types already match, don't call Variant::construct(). Constructors of some types
			// (e.g. packed arrays) do copies, whereas they pass by reference when inside a Variant.
			if (argument_types[i].is_type(*p_args[i], false)) {
				memnew_placement(&stack[i + FIXED_ADDRESSES_MAX], Variant(*p_args[i]));
				continue;
			}
			if (unlikely(!_convert_argument(i, p_args[i], &stack[i + FIXED_ADDRESSES_MAX], r_err))) {
				call_depth--;
				r_ret = _get_default_variant_for_data_type(return_type);
				return;
			}
		}
		for (int i = non_vararg_arg_count + FIXED_ADDRESSES_MAX; i < _stack_size; i++) {
			memnew_placement(&stack[i], Variant);
		}

		if (is_vararg()) {
			VariantInternal::init_array(&stack[_vararg_index]);
			if (p_argcount > _argument_count) {
				VariantInternal::get_array(&stack[_vararg_index])->set_elements(p_args + _argument_count, p_argcount - _argument_count);
			}
		}

		if (_instruction_args_size) {
			instruction_args = (Variant **)&aptr[sizeof(Variant) * _stack_size];
		} else {
			instruction_args = nullptr;
		}

		for (int i = 0; i < _temporary_slots_count; i++) {
			const Pair<int, Variant::Type> &E = _temporary_slots_ptr[i];
			if (VariantInternal::is_zero_initialized_type(E.second)) {
				VariantInternal::set_type(&stack[E.first], E.second);
			} else {
				type_init_function_table[E.second](&stack[E.first]);
			}
		}
	}

	if (p_instance) {
		memnew_placement(&stack[ADDR_STACK_SELF], Variant);
		VariantInternal::init_object(&stack[ADDR_STACK_SELF], p_instance->owner);
		script = p_instance->script.ptr();
	} else {
		memnew_placement(&stack[ADDR_STACK_SELF], Variant);
		script = _script;
	}

	// We must call a `Variant` constructor here, as accessing an object without doing so is undefined behavior.
	memnew_placement(&stack[ADDR_STACK_CLASS], Variant);
	VariantInternal::object_assign_without_ref_unsafe(&stack[ADDR_STACK_CLASS], script);

	memnew_placement(&stack[ADDR_STACK_NIL], Variant);

	String err_text;

	GDScriptLanguage::CallLevel call_level;
	GDScriptLanguage::get_singleton()->enter_function(&call_level, p_instance, this, stack, &line);

#ifdef DEBUG_ENABLED
#define GD_ERR_BREAK(m_cond) \
	{ \
		if (unlikely(m_cond)) { \
			_print_break_error(__LINE__, "Condition ' " _STR(m_cond) " ' is true. Breaking..:"); \
			OPCODE_BREAK; \
		} \
	}

#define CHECK_SPACE(m_space) \
	GD_ERR_BREAK((_code_ptr.get_index(ip) + m_space) > _code_size)

#define GET_VARIANT_PTR(m_v, m_code_ofs) \
	Variant *m_v; \
	{ \
		const uint32_t address = _code_ptr[ip + 1 + (m_code_ofs)]; \
		const uint32_t address_type = address & ADDR_TYPE_MASK; \
		if (unlikely(address_type >= ADDR_TYPE_MAX || address - address_type >= variant_address_limits[address_type])) { \
			_set_address_error(err_text, address_type, p_instance); \
			OPCODE_BREAK; \
		} \
		m_v = reinterpret_cast<Variant *>(variant_addresses[address_type] + address); \
		if (unlikely(!m_v)) \
			OPCODE_BREAK; \
	}

#else // !DEBUG_ENABLED
#define GD_ERR_BREAK(m_cond)
#define CHECK_SPACE(m_space)

#define GET_VARIANT_PTR(m_v, m_code_ofs) \
	Variant *m_v; \
	{ \
		const uint32_t address = _code_ptr[ip + 1 + (m_code_ofs)]; \
		m_v = reinterpret_cast<Variant *>(variant_addresses[address & ADDR_TYPE_MASK] + address); \
	}

#endif // DEBUG_ENABLED

#define LOAD_INSTRUCTION_ARGS \
	int instr_arg_count = _code_ptr[ip + 1]; \
	for (int i = 0; i < instr_arg_count; i++) { \
		GET_VARIANT_PTR(v, i + 1); \
		instruction_args[i] = v; \
	} \
	ip += 1; // Offset to skip instruction argcount.

#define GET_INSTRUCTION_ARG(m_v, m_idx) \
	Variant *m_v = instruction_args[m_idx]

#ifdef DEBUG_ENABLED
	uint64_t function_start_time = 0;
	uint64_t function_call_time = 0;

	if (GDScriptLanguage::get_singleton()->profiling) {
		function_start_time = OS::get_singleton()->get_ticks_usec();
		function_call_time = 0;
		profile.call_count.increment();
		profile.frame_call_count.increment();
	}
	bool exit_ok = false;
	const size_t variant_address_limits[ADDR_TYPE_MAX] = { _stack_size * sizeof(Variant), _constant_count * sizeof(Variant), p_instance ? p_instance->members.size() * sizeof(Variant) : 0 };
#endif

	bool awaited = false;
	// The type of the address is subtracted here, because addresses are added to these pointers without removing it from them.
	const uintptr_t variant_addresses[ADDR_TYPE_MAX] = {
		reinterpret_cast<uintptr_t>(stack) - ADDR_TYPE_STACK,
		reinterpret_cast<uintptr_t>(_constants_ptr) - ADDR_TYPE_CONSTANT,
		reinterpret_cast<uintptr_t>(p_instance ? p_instance->members.ptrw() : nullptr) - ADDR_TYPE_MEMBER,
	};

#ifdef GDSCRIPT_SEPARATE_OPERATORS
	OperatorsState operators_state;
	operators_state.line = &line;
#ifdef DEBUG_ENABLED
	operators_state.variant_address_limits = variant_address_limits;
	operators_state.instance = p_instance;
	operators_state.err_text = &err_text;
#endif
#endif

#ifdef DEBUG_ENABLED
	OPCODE_WHILE(_code_ptr.get_index(ip) < _code_size) {
		int last_opcode = LOAD_OPCODE;
#else
	OPCODE_WHILE(true) {
#endif

		OPCODE_SWITCH(LOAD_OPCODE) {
		generic_operator:
			OPCODE(OPCODE_OPERATOR) {
				CHECK_SPACE(GENERIC_OPERATOR_SIZE);

				bool valid;
				Variant::Operator op = (Variant::Operator)_code_ptr[ip + 4];
				GD_ERR_BREAK(op >= Variant::OP_MAX);

				GET_VARIANT_PTR(a, 0);
				GET_VARIANT_PTR(b, 1);
				GET_VARIANT_PTR(dst, 2);
				// Compute signatures (types of operands) so it can be optimized when matching.
				std::atomic<int> *op_signature_ptr = _get_atomic(&_code_ptr[ip + 5]);
				uint32_t op_signature = op_signature_ptr->load(std::memory_order_acquire);
				uint32_t actual_signature = (a->get_type() << 8) | (b->get_type());

#ifdef DEBUG_ENABLED
				if (op == Variant::OP_DIVIDE || op == Variant::OP_MODULE) {
					// Don't optimize division and modulo since there's not check for division by zero with validated calls.
					op_signature = 0xFFFF;
					op_signature_ptr->store(op_signature, std::memory_order_relaxed);
				}
#endif

				if (op_signature != actual_signature) {
					_specialize_operator(&_code_ptr[ip], a->get_type(), b->get_type());
				}

				// Check if this is the first run. If so, store the current signature for the optimized path.
				if (unlikely(op_signature == 0)) {
					static Mutex initializer_mutex;
					initializer_mutex.lock();
					Variant::Type a_type = (Variant::Type)((actual_signature >> 8) & 0xFF);
					Variant::Type b_type = (Variant::Type)(actual_signature & 0xFF);

					Variant::ValidatedOperatorEvaluator op_func = Variant::get_validated_operator_evaluator(op, a_type, b_type);

					if (unlikely(!op_func)) {
#ifdef DEBUG_ENABLED
						err_text = _get_operands_error(op, a, b);
#endif
						initializer_mutex.unlock();
						OPCODE_BREAK;
					} else {
						Variant::Type ret_type = Variant::get_operator_return_type(op, a_type, b_type);
						_initialize_rarely(dst, ret_type);
						op_func(a, b, dst);

						// Check again in case another thread already set it.
						if (op_signature_ptr->load(std::memory_order_relaxed) == 0) {
							_code_ptr[ip + 6] = static_cast<int>(ret_type);
							Variant::ValidatedOperatorEvaluator *tmp = reinterpret_cast<Variant::ValidatedOperatorEvaluator *>(&_code_ptr[ip + 8]);
							*tmp = op_func;
							// Has to be the last one, as other threads use the rest if this is set.
							op_signature_ptr->store(actual_signature, std::memory_order_release);
						}
					}
					initializer_mutex.unlock();
				} else if (likely(op_signature == actual_signature)) {
					// If the signature matches, we can use the optimized path.
					Variant::Type ret_type = static_cast<Variant::Type>(_code_ptr[ip + 6]);
					Variant::ValidatedOperatorEvaluator op_func = *reinterpret_cast<Variant::ValidatedOperatorEvaluator *>(&_code_ptr[ip + 8]);

					// Make sure the return value has the correct type.
					VariantInternal::initialize(dst, ret_type);
					op_func(a, b, dst);
				} else {
					// If the signature doesn't match, we have to use the slow path.
#ifdef DEBUG_ENABLED

					Variant ret;
					Variant::evaluate(op, *a, *b, ret, valid);
#else
					Variant::evaluate(op, *a, *b, *dst, valid);
#endif
#ifdef DEBUG_ENABLED
					if (!valid) {
						err_text = _get_operands_error(op, a, b, &ret);
						OPCODE_BREAK;
					}
					*dst = ret;
#endif
				}
				ip += GENERIC_OPERATOR_SIZE;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_OPERATOR_VALIDATED) {
				CHECK_SPACE(5);

				int operator_idx = _code_ptr[ip + 4];
				GD_ERR_BREAK(operator_idx < 0 || operator_idx >= _operator_funcs_count);
				Variant::ValidatedOperatorEvaluator operator_func = _operator_funcs_ptr[operator_idx];

				GET_VARIANT_PTR(a, 0);
				GET_VARIANT_PTR(b, 1);
				GET_VARIANT_PTR(dst, 2);

				operator_func(a, b, dst);

				ip += 5;
			}
			DISPATCH_OPCODE;

#define OPCODES_FAST_ARITHMETIC(m_name, m_op, m_left, m_right, m_result, m_expression) \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name) { \
		CHECK_SPACE(5); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		const auto l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		*VariantInternal::OP_GET_##m_result(dst) = m_expression; \
		ip += 5; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name##_ASSIGN) { \
		CHECK_SPACE(8); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		GET_VARIANT_PTR(assign_dst, 5); \
		const auto l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		const auto result = m_expression; \
		*VariantInternal::OP_GET_##m_result(dst) = result; \
		VariantInternal::clear_and_set_type(assign_dst, Variant::m_result); \
		*VariantInternal::OP_GET_##m_result(assign_dst) = result; \
		ip += 8; \
	} \
	DISPATCH_OPCODE;

			INLINED_ARITHMETIC_OPERATORS(OPCODES_FAST_ARITHMETIC)

// Division by zero is an error, and dividing the minimum value by -1 overflows (which is trapped by some CPUs).
#ifdef DEBUG_ENABLED
#define CHECK_INTEGER_DIVISOR(m_op) \
	if (unlikely(r == 0)) { \
		err_text = String(Variant::m_op == Variant::OP_MODULE ? "Modulo" : "Division") + " by zero error in operator '" + Variant::get_operator_name(Variant::m_op) + "'."; \
		OPCODE_BREAK; \
	}
#else
#define CHECK_INTEGER_DIVISOR(m_op)
#endif

#define OPCODES_FAST_INTEGER_DIVISION(m_name, m_op, m_left, m_right, m_result, m_expression) \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name) { \
		CHECK_SPACE(5); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		const int64_t l = *VariantInternal::get_int((const Variant *)a); \
		const int64_t r = *VariantInternal::get_int((const Variant *)b); \
		CHECK_INTEGER_DIVISOR(m_op) \
		*VariantInternal::get_int(dst) = m_expression; \
		ip += 5; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name##_ASSIGN) { \
		CHECK_SPACE(8); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		GET_VARIANT_PTR(assign_dst, 5); \
		const int64_t l = *VariantInternal::get_int((const Variant *)a); \
		const int64_t r = *VariantInternal::get_int((const Variant *)b); \
		CHECK_INTEGER_DIVISOR(m_op) \
		const int64_t result = m_expression; \
		*VariantInternal::get_int(dst) = result; \
		VariantInternal::clear_and_set_type(assign_dst, Variant::INT); \
		*VariantInternal::get_int(assign_dst) = result; \
		ip += 8; \
	} \
	DISPATCH_OPCODE;

			INLINED_INTEGER_DIVISION_OPERATORS(OPCODES_FAST_INTEGER_DIVISION)

#define OPCODES_FAST_COMPARISON(m_name, m_op, m_left, m_right, m_expression) \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name) { \
		CHECK_SPACE(5); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		const auto &l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto &r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		VariantInternal::set_bool(dst, m_expression); \
		ip += 5; \
	} \
	DISPATCH_OPCODE; \
	OPCODES_FAST_COMPARISON_AND_JUMP(m_name, JUMP_IF, true, m_left, m_right, m_expression) \
	OPCODES_FAST_COMPARISON_AND_JUMP(m_name, JUMP_IF_NOT, false, m_left, m_right, m_expression)

#define OPCODES_FAST_COMPARISON_AND_JUMP(m_name, m_jump, m_jump_if, m_left, m_right, m_expression) \
	OPCODE(OPCODE_OPERATOR_FAST_##m_name##_##m_jump) { \
		CHECK_SPACE(8); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		GET_VARIANT_PTR(dst, 2); \
		const auto &l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto &r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		const bool result = m_expression; \
		VariantInternal::set_bool(dst, result); \
		if (result == m_jump_if) { \
			const int to = _code_ptr[ip + 7]; \
			GD_ERR_BREAK(to < 0 || to > _code_size); \
			ip = _code_ptr + to; \
		} else { \
			ip += 8; \
		} \
	} \
	DISPATCH_OPCODE;

			INLINED_COMPARISON_OPERATORS(OPCODES_FAST_COMPARISON)

#define USE_GENERIC_OPERATOR goto generic_operator

// Same as the ones above, except that the types of the operands have to be checked first.
#define CHECK_OPERAND_TYPES(m_left, m_right) \
	if (unlikely(a->get_type() != Variant::m_left || b->get_type() != Variant::m_right)) { \
		USE_GENERIC_OPERATOR; \
	}

#define OPCODES_GUARDED_ARITHMETIC(m_name, m_op, m_left, m_right, m_result, m_expression) \
	OPCODES_GUARDED_ARITHMETIC_CHECKED(m_name, m_left, m_right, m_result, m_expression, true)

// The generic operator takes care of divisions by zero.
#define OPCODES_GUARDED_INTEGER_DIVISION(m_name, m_op, m_left, m_right, m_result, m_expression) \
	OPCODES_GUARDED_ARITHMETIC_CHECKED(m_name, m_left, m_right, m_result, m_expression, r != 0)

#define OPCODES_GUARDED_ARITHMETIC_CHECKED(m_name, m_left, m_right, m_result, m_expression, m_check) \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		CHECK_OPERAND_TYPES(m_left, m_right) \
		const auto l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		if (unlikely(!(m_check))) { \
			USE_GENERIC_OPERATOR; \
		} \
		const auto result = m_expression; \
		GET_VARIANT_PTR(dst, 2); \
		VariantInternal::clear_and_set_type(dst, Variant::m_result); \
		*VariantInternal::OP_GET_##m_result(dst) = result; \
		ip += GENERIC_OPERATOR_SIZE; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name##_ASSIGN) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE + 3); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		CHECK_OPERAND_TYPES(m_left, m_right) \
		const auto l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		if (unlikely(!(m_check))) { \
			USE_GENERIC_OPERATOR; \
		} \
		const auto result = m_expression; \
		GET_VARIANT_PTR(dst, 2); \
		GET_VARIANT_PTR(assign_dst, GENERIC_OPERATOR_SIZE); \
		VariantInternal::clear_and_set_type(dst, Variant::m_result); \
		*VariantInternal::OP_GET_##m_result(dst) = result; \
		VariantInternal::clear_and_set_type(assign_dst, Variant::m_result); \
		*VariantInternal::OP_GET_##m_result(assign_dst) = result; \
		ip += GENERIC_OPERATOR_SIZE + 3; \
	} \
	DISPATCH_OPCODE;

			INLINED_ARITHMETIC_OPERATORS(OPCODES_GUARDED_ARITHMETIC)
			INLINED_INTEGER_DIVISION_OPERATORS(OPCODES_GUARDED_INTEGER_DIVISION)

#define OPCODES_GUARDED_COMPARISON(m_name, m_op, m_left, m_right, m_expression) \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		CHECK_OPERAND_TYPES(m_left, m_right) \
		const auto &l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto &r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		const bool result = m_expression; \
		GET_VARIANT_PTR(dst, 2); \
		VariantInternal::clear_and_set_type(dst, Variant::BOOL); \
		VariantInternal::set_bool(dst, result); \
		ip += GENERIC_OPERATOR_SIZE; \
	} \
	DISPATCH_OPCODE; \
	OPCODES_GUARDED_COMPARISON_AND_JUMP(m_name, JUMP_IF, true, m_left, m_right, m_expression) \
	OPCODES_GUARDED_COMPARISON_AND_JUMP(m_name, JUMP_IF_NOT, false, m_left, m_right, m_expression)

#define OPCODES_GUARDED_COMPARISON_AND_JUMP(m_name, m_jump, m_jump_if, m_left, m_right, m_expression) \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name##_##m_jump) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE + 3); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		CHECK_OPERAND_TYPES(m_left, m_right) \
		const auto &l = *VariantInternal::OP_GET_##m_left((const Variant *)a); \
		[[maybe_unused]] const auto &r = *VariantInternal::OP_GET_##m_right((const Variant *)b); \
		const bool result = m_expression; \
		GET_VARIANT_PTR(dst, 2); \
		VariantInternal::clear_and_set_type(dst, Variant::BOOL); \
		VariantInternal::set_bool(dst, result); \
		if (result == m_jump_if) { \
			const int to = _code_ptr[ip + GENERIC_OPERATOR_SIZE + 2]; \
			GD_ERR_BREAK(to < 0 || to > _code_size); \
			ip = _code_ptr + to; \
		} else { \
			ip += GENERIC_OPERATOR_SIZE + 3; \
		} \
	} \
	DISPATCH_OPCODE;

			INLINED_COMPARISON_OPERATORS(OPCODES_GUARDED_COMPARISON)

#define OPCODES_OBJECT_EQUALITY(m_name, m_op, m_equal) \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		if (unlikely(!_is_object_or_null(a) || !_is_object_or_null(b))) { \
			USE_GENERIC_OPERATOR; \
		} \
		const bool result = _is_same_object(a, b) == m_equal; \
		GET_VARIANT_PTR(dst, 2); \
		VariantInternal::clear_and_set_type(dst, Variant::BOOL); \
		VariantInternal::set_bool(dst, result); \
		ip += GENERIC_OPERATOR_SIZE; \
	} \
	DISPATCH_OPCODE; \
	OPCODES_OBJECT_EQUALITY_AND_JUMP(m_name, JUMP_IF, true, m_equal) \
	OPCODES_OBJECT_EQUALITY_AND_JUMP(m_name, JUMP_IF_NOT, false, m_equal)

#define OPCODES_OBJECT_EQUALITY_AND_JUMP(m_name, m_jump, m_jump_if, m_equal) \
	OPCODE(OPCODE_OPERATOR_GUARDED_##m_name##_##m_jump) { \
		CHECK_SPACE(GENERIC_OPERATOR_SIZE + 3); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		if (unlikely(!_is_object_or_null(a) || !_is_object_or_null(b))) { \
			USE_GENERIC_OPERATOR; \
		} \
		const bool result = _is_same_object(a, b) == m_equal; \
		GET_VARIANT_PTR(dst, 2); \
		VariantInternal::clear_and_set_type(dst, Variant::BOOL); \
		VariantInternal::set_bool(dst, result); \
		if (result == m_jump_if) { \
			const int to = _code_ptr[ip + GENERIC_OPERATOR_SIZE + 2]; \
			GD_ERR_BREAK(to < 0 || to > _code_size); \
			ip = _code_ptr + to; \
		} else { \
			ip += GENERIC_OPERATOR_SIZE + 3; \
		} \
	} \
	DISPATCH_OPCODE;

#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_OBJECT_EQUALITY_OPERATORS(OPCODES_OBJECT_EQUALITY)
#endif

#define OPCODES_STRING_CONCATENATION(m_name, m_size, m_left_is_unused, m_check_types) \
	OPCODE(OPCODE_##m_name) { \
		CHECK_SPACE(m_size); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		if constexpr (m_check_types) { \
			CHECK_OPERAND_TYPES(STRING, STRING) \
		} \
		GET_VARIANT_PTR(dst, 2); \
		String *l = VariantInternal::get_string(a); \
		const String *r = VariantInternal::get_string((const Variant *)b); \
		if constexpr (m_left_is_unused) { \
			*l += *r; \
			_assign_string(dst, std::move(*l)); \
		} else { \
			_assign_string(dst, *l + *r); \
		} \
		ip += m_size; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_##m_name##_ASSIGN) { \
		CHECK_SPACE(m_size + 3); \
		GET_VARIANT_PTR(a, 0); \
		GET_VARIANT_PTR(b, 1); \
		if constexpr (m_check_types) { \
			CHECK_OPERAND_TYPES(STRING, STRING) \
		} \
		GET_VARIANT_PTR(assign_dst, m_size); \
		String *l = VariantInternal::get_string(a); \
		const String *r = VariantInternal::get_string((const Variant *)b); \
		if constexpr (m_left_is_unused) { \
			*l += *r; \
			_assign_string(assign_dst, std::move(*l)); \
		} else if (a == assign_dst) { \
			*l += *r; \
		} else { \
			_assign_string(assign_dst, *l + *r); \
		} \
		ip += m_size + 3; \
	} \
	DISPATCH_OPCODE;

			// The temporary isn't updated when it's assigned right away, because having another reference to the string would
			// prevent from appending to it later. It isn't used after that.
#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_STRING_CONCATENATIONS(OPCODES_STRING_CONCATENATION)
#endif

			OPCODE(OPCODE_TYPE_TEST_BUILTIN) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 3];
				GD_ERR_BREAK(builtin_type < 0 || builtin_type >= Variant::VARIANT_MAX);

				_assign_bool(dst, value->get_type() == builtin_type);
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_TYPE_TEST_ARRAY) {
				CHECK_SPACE(6);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				GET_VARIANT_PTR(script_type, 2);
				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 4];
				int native_type_idx = _code_ptr[ip + 5];
				GD_ERR_BREAK(native_type_idx < 0 || native_type_idx >= _global_names_count);
				const StringName &native_type = _global_names_ptr[native_type_idx];

				bool result = false;
				if (value->get_type() == Variant::ARRAY) {
					Array *array = VariantInternal::get_array(value);
					result = _is_container_type(ArrayInternal::get_type(*array), builtin_type, native_type, *script_type);
				}

				_assign_bool(dst, result);
				ip += 6;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_TYPE_TEST_DICTIONARY) {
				CHECK_SPACE(9);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				GET_VARIANT_PTR(key_script_type, 2);
				Variant::Type key_builtin_type = (Variant::Type)_code_ptr[ip + 5];
				int key_native_type_idx = _code_ptr[ip + 6];
				GD_ERR_BREAK(key_native_type_idx < 0 || key_native_type_idx >= _global_names_count);
				const StringName &key_native_type = _global_names_ptr[key_native_type_idx];

				GET_VARIANT_PTR(value_script_type, 3);
				Variant::Type value_builtin_type = (Variant::Type)_code_ptr[ip + 7];
				int value_native_type_idx = _code_ptr[ip + 8];
				GD_ERR_BREAK(value_native_type_idx < 0 || value_native_type_idx >= _global_names_count);
				const StringName &value_native_type = _global_names_ptr[value_native_type_idx];

				bool result = false;
				if (value->get_type() == Variant::DICTIONARY) {
					Dictionary *dictionary = VariantInternal::get_dictionary(value);
					result = _is_container_type(dictionary->get_key_validator(), key_builtin_type, key_native_type, *key_script_type) &&
							_is_container_type(dictionary->get_value_validator(), value_builtin_type, value_native_type, *value_script_type);
				}

				_assign_bool(dst, result);
				ip += 9;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_TYPE_TEST_NATIVE) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				int native_type_idx = _code_ptr[ip + 3];
				GD_ERR_BREAK(native_type_idx < 0 || native_type_idx >= _global_names_count);
				const StringName &native_type = _global_names_ptr[native_type_idx];

				bool was_freed = false;
				Object *object = value->get_validated_object_with_check(was_freed);
				if (was_freed) {
					err_text = "Left operand of 'is' is a previously freed instance.";
					OPCODE_BREAK;
				}

				_assign_bool(dst, object && ClassDB::is_parent_class(object->get_class_name(), native_type));
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_TYPE_TEST_SCRIPT) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				GET_VARIANT_PTR(type, 2);
				Script *script_type = Object::cast_to<Script>(type->operator Object *());
				GD_ERR_BREAK(!script_type);

				bool was_freed = false;
				Object *object = value->get_validated_object_with_check(was_freed);
				if (was_freed) {
					err_text = "Left operand of 'is' is a previously freed instance.";
					OPCODE_BREAK;
				}

				_assign_bool(dst, object && GDScriptInstance::has_script(object, script_type));
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_KEYED) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(value, 2);

				if (dst->get_type() == Variant::DICTIONARY) {
					if (likely(VariantInternal::get_dictionary(dst)->set(*index, *value))) {
						ip += 4;
						DISPATCH_OPCODE;
					}
				} else if (dst->get_type() == Variant::ARRAY && index->get_type() == Variant::INT) {
					Vector<Variant> *elements = ArrayInternal::get_elements_to_assign(*VariantInternal::get_array((const Variant *)dst), value->get_type());
					if (likely(elements)) {
						const int64_t size = elements->size();
						int64_t int_index = *VariantInternal::get_int((const Variant *)index);
						int_index += int_index < 0 ? size : 0;
						if (likely((uint64_t)int_index < (uint64_t)size)) {
							_assign_element(&elements->ptrw()[int_index], *value);
							ip += 4;
							DISPATCH_OPCODE;
						}
					}
				}

#ifdef DEBUG_ENABLED
				bool valid = false;
				Variant::VariantSetError err_code = Variant::VariantSetError::SET_KEYED_ERR;
				if (dst->get_type() != Variant::DICTIONARY) {
					dst->set(*index, *value, &valid, &err_code);
				}
#else
				if (dst->get_type() != Variant::DICTIONARY) {
					dst->set(*index, *value);
				}
#endif
#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_set_keyed_error(dst, index, value, err_code);
					OPCODE_BREAK;
				}
#endif
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_KEYED_VALIDATED) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(value, 2);

				int index_setter = _code_ptr[ip + 4];
				GD_ERR_BREAK(index_setter < 0 || index_setter >= _keyed_setters_count);
				const Variant::ValidatedKeyedSetter setter = _keyed_setters_ptr[index_setter];

				bool valid;
				setter(dst, index, value, &valid);

#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_set_keyed_validated_error(dst, index, value);
					OPCODE_BREAK;
				}
#endif
				ip += 5;
			}
			DISPATCH_OPCODE;

#ifdef DEBUG_ENABLED
#define CHECK_FAST_INDEX(m_access, m_base) \
	if (unlikely((uint64_t)int_index >= (uint64_t)size)) { \
		err_text = _get_out_of_bounds_error(m_access, index, m_base); \
		OPCODE_BREAK; \
	}
#else
// It's ignored, like it's done for the other types.
#define CHECK_FAST_INDEX(m_access, m_base) \
	if (unlikely((uint64_t)int_index >= (uint64_t)size)) { \
		ip += 5; \
		DISPATCH_OPCODE; \
	}
#endif

#define OPCODES_FAST_PACKED_ARRAY(m_name, m_element, m_variant) \
	OPCODE(OPCODE_GET_INDEXED_FAST_##m_name) { \
		CHECK_SPACE(5); \
		GET_VARIANT_PTR(src, 0); \
		GET_VARIANT_PTR(index, 1); \
		GET_VARIANT_PTR(dst, 2); \
		const Vector<m_element> &array = *VariantInternal::OP_GET_##m_name((const Variant *)src); \
		const int64_t size = array.size(); \
		int64_t int_index = *VariantInternal::get_int((const Variant *)index); \
		int_index += int_index < 0 ? size : 0; \
		CHECK_FAST_INDEX("get", src) \
		const m_element element = array.ptr()[int_index]; \
		VariantInternal::clear_and_set_type(dst, Variant::m_variant); \
		*VariantInternal::OP_GET_##m_variant(dst) = element; \
		ip += 5; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_SET_INDEXED_FAST_##m_name) { \
		CHECK_SPACE(5); \
		GET_VARIANT_PTR(dst, 0); \
		GET_VARIANT_PTR(index, 1); \
		GET_VARIANT_PTR(value, 2); \
		Vector<m_element> &array = *VariantInternal::OP_GET_##m_name(dst); \
		const int64_t size = array.size(); \
		int64_t int_index = *VariantInternal::get_int((const Variant *)index); \
		int_index += int_index < 0 ? size : 0; \
		CHECK_FAST_INDEX("set", dst) \
		array.ptrw()[int_index] = m_element(*VariantInternal::OP_GET_##m_variant((const Variant *)value)); \
		ip += 5; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_GET_SIZE_FAST_##m_name) { \
		CHECK_SPACE(3); \
		GET_VARIANT_PTR(src, 0); \
		GET_VARIANT_PTR(dst, 1); \
		const int64_t size = VariantInternal::OP_GET_##m_name((const Variant *)src)->size(); \
		VariantInternal::clear_and_set_type(dst, Variant::INT); \
		*VariantInternal::get_int(dst) = size; \
		ip += 3; \
	} \
	DISPATCH_OPCODE;

#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_FAST_PACKED_ARRAYS(OPCODES_FAST_PACKED_ARRAY)
#endif

// All of these types are stored right at the beginning of the data of the variant.
#define OPCODES_FAST_COMPONENT(m_name, m_number, m_variant) \
	OPCODE(OPCODE_GET_COMPONENT_##m_name) { \
		CHECK_SPACE(4); \
		GET_VARIANT_PTR(src, 0); \
		GET_VARIANT_PTR(dst, 1); \
		const m_number component = reinterpret_cast<const m_number *>(VariantInternal::get_vector2((const Variant *)src))[_code_ptr[ip + 3]]; \
		VariantInternal::clear_and_set_type(dst, Variant::m_variant); \
		*VariantInternal::OP_GET_##m_variant(dst) = component; \
		ip += 4; \
	} \
	DISPATCH_OPCODE; \
	OPCODE(OPCODE_SET_COMPONENT_##m_name) { \
		CHECK_SPACE(4); \
		GET_VARIANT_PTR(dst, 0); \
		GET_VARIANT_PTR(value, 1); \
		reinterpret_cast<m_number *>(VariantInternal::get_vector2(dst))[_code_ptr[ip + 3]] = m_number(*VariantInternal::OP_GET_##m_variant((const Variant *)value)); \
		ip += 4; \
	} \
	DISPATCH_OPCODE;

#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_FAST_COMPONENTS(OPCODES_FAST_COMPONENT)
#endif

#ifdef GDSCRIPT_SEPARATE_OPERATORS
#define CASE(m_opcode) case m_opcode:
#define CASES_FAST_ARITHMETIC(m_name, ...) GDSCRIPT_FAST_ARITHMETIC_OPCODES(CASE, m_name)
#define CASES_FAST_COMPARISON(m_name, ...) GDSCRIPT_FAST_COMPARISON_OPCODES(CASE, m_name)
#define CASES_GUARDED_ARITHMETIC(m_name, ...) GDSCRIPT_GUARDED_ARITHMETIC_OPCODES(CASE, m_name)
#define CASES_GUARDED_COMPARISON(m_name, ...) GDSCRIPT_GUARDED_COMPARISON_OPCODES(CASE, m_name)
#define CASES_STRING_CONCATENATION(m_name, ...) GDSCRIPT_STRING_CONCATENATION_OPCODES(CASE, m_name)
#define CASES_FAST_PACKED_ARRAY(m_name, ...) GDSCRIPT_FAST_PACKED_ARRAY_OPCODES(CASE, m_name)
#define CASES_FAST_COMPONENT(m_name, ...) GDSCRIPT_FAST_COMPONENT_OPCODES(CASE, m_name)
#define CASES_PACKED_ARRAY_ITERATION(m_var_type, ...) \
	CASE(OPCODE_ITERATE_BEGIN_PACKED_##m_var_type##_ARRAY) \
	CASE(OPCODE_ITERATE_PACKED_##m_var_type##_ARRAY)
#define RUN_OPERATORS(m_function) \
	{ \
		int *next = m_function(ip, variant_addresses, operators_state); \
		if (unlikely(!next)) { \
			goto operators_stopped; \
		} \
		ip = next; /* It isn't passed by reference, so that it can be kept in a register. */ \
	} \
	DISPATCH_OPCODE;
			// clang-format off
			SEPARATE_ARITHMETIC_OPERATORS(CASES_FAST_ARITHMETIC)
			SEPARATE_INTEGER_DIVISION_OPERATORS(CASES_FAST_ARITHMETIC)
			SEPARATE_COMPARISON_OPERATORS(CASES_FAST_COMPARISON)
			RUN_OPERATORS(_run_typed_operators)

			SEPARATE_ARITHMETIC_OPERATORS(CASES_GUARDED_ARITHMETIC)
			SEPARATE_INTEGER_DIVISION_OPERATORS(CASES_GUARDED_ARITHMETIC)
			SEPARATE_COMPARISON_OPERATORS(CASES_GUARDED_COMPARISON)
			GDSCRIPT_OBJECT_EQUALITY_OPERATORS(CASES_GUARDED_COMPARISON)
			RUN_OPERATORS(_run_untyped_operators)

			GDSCRIPT_STRING_CONCATENATIONS(CASES_STRING_CONCATENATION)
			GDSCRIPT_FAST_PACKED_ARRAYS(CASES_FAST_PACKED_ARRAY)
			GDSCRIPT_FAST_COMPONENTS(CASES_FAST_COMPONENT)
			GDSCRIPT_PACKED_ARRAY_ITERATIONS(CASES_PACKED_ARRAY_ITERATION)
			RUN_OPERATORS(_run_element_operators)
			// clang-format on

		operators_stopped:
			ip = operators_state.stopped_at;
			if (!operators_state.failed) {
				goto generic_operator;
			}
#ifdef DEBUG_ENABLED
			last_opcode = _code_ptr[ip];
#endif
			OPCODE_BREAK;
#endif // GDSCRIPT_SEPARATE_OPERATORS

			OPCODE(OPCODE_SET_INDEXED_FAST_ARRAY) {
				CHECK_SPACE(5);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(value, 2);

				Vector<Variant> *elements = ArrayInternal::get_elements_to_assign(*VariantInternal::get_array((const Variant *)dst), value->get_type());
				if (likely(elements)) {
					const int64_t size = elements->size();
					int64_t int_index = *VariantInternal::get_int((const Variant *)index);
					int_index += int_index < 0 ? size : 0;
					if (likely((uint64_t)int_index < (uint64_t)size)) {
						_assign_element(&elements->ptrw()[int_index], *value);
						ip += 5;
						DISPATCH_OPCODE;
					}
				}
				// Let the following instruction, which works with any value, take care of it.
			}
			OPCODE_FALLTHROUGH;

			OPCODE(OPCODE_SET_INDEXED_VALIDATED) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(value, 2);

				int index_setter = _code_ptr[ip + 4];
				GD_ERR_BREAK(index_setter < 0 || index_setter >= _indexed_setters_count);
				const Variant::ValidatedIndexedSetter setter = _indexed_setters_ptr[index_setter];

				int64_t int_index = *VariantInternal::get_int(index);

				bool oob;
				setter(dst, int_index, value, &oob);

#ifdef DEBUG_ENABLED
				if (oob) {
					err_text = _get_set_indexed_error(dst, index);
					OPCODE_BREAK;
				}
#endif
				ip += 5;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_KEYED) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(dst, 2);

				if (src->get_type() == Variant::ARRAY && index->get_type() == Variant::INT) {
					const Vector<Variant> &elements = ArrayInternal::get_elements(*VariantInternal::get_array((const Variant *)src));
					const int64_t size = elements.size();
					int64_t int_index = *VariantInternal::get_int((const Variant *)index);
					int_index += int_index < 0 ? size : 0;
					if (likely((uint64_t)int_index < (uint64_t)size)) {
						_assign_element(dst, elements.ptr()[int_index]);
						ip += 4;
						DISPATCH_OPCODE;
					}
				}

				const bool is_dictionary = src->get_type() == Variant::DICTIONARY;
				if (is_dictionary) {
					const Dictionary &dictionary = *VariantInternal::get_dictionary((const Variant *)src);
					const Variant *element = dictionary.getptr(*index);
					if (likely(element)) {
						_assign_element(dst, *element);
						ip += 4;
						DISPATCH_OPCODE;
					}
				}

#ifdef DEBUG_ENABLED
				// Allow better error message in cases where src and dst are the same stack position.
				bool valid = false;
				Variant::VariantGetError err_code = Variant::VariantGetError::GET_KEYED_ERR;
				Variant ret;
				if (!is_dictionary) {
					ret = src->get(*index, &valid, &err_code);
				}
#else
				if (is_dictionary) {
					*dst = Variant();
				} else {
					*dst = src->get(*index);
				}
#endif
#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_get_keyed_error(src, index, err_code);
					OPCODE_BREAK;
				}
				*dst = ret;
#endif
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_KEYED_VALIDATED) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(key, 1);
				GET_VARIANT_PTR(dst, 2);

				int index_getter = _code_ptr[ip + 4];
				GD_ERR_BREAK(index_getter < 0 || index_getter >= _keyed_getters_count);
				const Variant::ValidatedKeyedGetter getter = _keyed_getters_ptr[index_getter];

				bool valid;
#ifdef DEBUG_ENABLED
				// Allow better error message in cases where src and dst are the same stack position.
				Variant ret;
				getter(src, key, &ret, &valid);
#else
				getter(src, key, dst, &valid);
#endif
#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_get_keyed_error(src, key, Variant::VariantGetError::GET_KEYED_ERR);
					OPCODE_BREAK;
				}
				*dst = ret;
#endif
				ip += 5;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_INDEXED_FAST_ARRAY) {
				CHECK_SPACE(5);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(dst, 2);

				const Vector<Variant> &elements = ArrayInternal::get_elements(*VariantInternal::get_array((const Variant *)src));
				const int64_t size = elements.size();
				int64_t int_index = *VariantInternal::get_int((const Variant *)index);
				int_index += int_index < 0 ? size : 0;
				if (likely((uint64_t)int_index < (uint64_t)size)) {
					_assign_element(dst, elements.ptr()[int_index]);
					ip += 5;
					DISPATCH_OPCODE;
				}
				// Let the following instruction take care of it.
			}
			OPCODE_FALLTHROUGH;

			OPCODE(OPCODE_GET_INDEXED_VALIDATED) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(index, 1);
				GET_VARIANT_PTR(dst, 2);

				int index_getter = _code_ptr[ip + 4];
				GD_ERR_BREAK(index_getter < 0 || index_getter >= _indexed_getters_count);
				const Variant::ValidatedIndexedGetter getter = _indexed_getters_ptr[index_getter];

				int64_t int_index = *VariantInternal::get_int(index);

				bool oob;
				getter(src, int_index, dst, &oob);

#ifdef DEBUG_ENABLED
				if (oob) {
					err_text = _get_get_indexed_error(src, index);
					OPCODE_BREAK;
				}
#endif
				ip += 5;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_NAMED) {
				CHECK_SPACE(6);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				int indexname = _code_ptr[ip + 3];

				GD_ERR_BREAK(indexname < 0 || indexname >= _global_names_count);
				const StringName *index = &_global_names_ptr[indexname];

				bool valid;
				if (dst->get_type() == Variant::OBJECT) {
					Object *obj = _get_validated_object(dst);
					if (likely(obj)) {
						InlineCache &cache = _inline_caches_ptr[_code_ptr[ip + 4]];
						const InlineCache::Entry *entry = cache.find(obj);
						if (likely(entry && (entry->value_type == Variant::VARIANT_MAX || entry->value_type == value->get_type()))) {
#ifdef TOOLS_ENABLED
							obj->mark_property_edited(); // First, since the setter could free the object.
#endif
							switch (entry->kind) {
								case InlineCache::Entry::MEMBER_VARIABLE: {
									GDScriptInstance *instance = static_cast<GDScriptInstance *>(obj->get_script_instance());
									const Variant value_copy = *value; // In case that overwriting the current value has side effects.
									instance->members.ptrw()[entry->member_index] = value_copy;
									valid = true;
								} break;
								case InlineCache::Entry::SCRIPT_FUNCTION: {
									Callable::CallError err;
									const Variant *argptr = value;
									entry->function->call(static_cast<GDScriptInstance *>(obj->get_script_instance()), &argptr, 1, err);
									valid = err.error == Callable::CallError::CALL_OK;
								} break;
								case InlineCache::Entry::NATIVE_METHOD: {
									const Variant *argptr = value;
									entry->method->validated_call(obj, &argptr, nullptr);
									valid = true;
								} break;
								default: {
									valid = false; // Never added by `add_set()`.
								} break;
							}
							ip += 6;
							DISPATCH_OPCODE;
						}
						if (!entry) {
							if (_set_static_variable(obj, *index, cache, value)) {
#ifdef TOOLS_ENABLED
								obj->mark_property_edited();
#endif
								ip += 6;
								DISPATCH_OPCODE;
							}
							cache.add_set(obj, *index);
						}
					}
				} else if (dst->get_type() == Variant::DICTIONARY) {
					valid = VariantInternal::get_dictionary(dst)->set(NameKey(*index), *value);
					if (likely(valid)) {
						ip += 6;
						DISPATCH_OPCODE;
					}
				} else {
					bool is_integer;
					void *component = _get_component(dst, _code_ptr[ip + 5], is_integer);
					if (component && value->get_type() == (is_integer ? Variant::INT : Variant::FLOAT)) {
						if (is_integer) {
							*reinterpret_cast<int32_t *>(component) = *VariantInternal::get_int((const Variant *)value);
						} else {
							*reinterpret_cast<real_t *>(component) = *VariantInternal::get_float((const Variant *)value);
						}
						ip += 6;
						DISPATCH_OPCODE;
					}
				}
				if (dst->get_type() != Variant::DICTIONARY) {
					dst->set_named(*index, *value, valid);
				}

#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_set_named_error(dst, *index, value);
					OPCODE_BREAK;
				}
#endif
				ip += 6;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_NAMED_VALIDATED) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(value, 1);

				int index_setter = _code_ptr[ip + 3];
				GD_ERR_BREAK(index_setter < 0 || index_setter >= _setters_count);
				const Variant::ValidatedSetter setter = _setters_ptr[index_setter];

				setter(dst, value);
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_NAMED) {
				CHECK_SPACE(6);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(dst, 1);

				int indexname = _code_ptr[ip + 3];

				GD_ERR_BREAK(indexname < 0 || indexname >= _global_names_count);
				const StringName *index = &_global_names_ptr[indexname];

				const bool is_dictionary = src->get_type() == Variant::DICTIONARY;
				if (src->get_type() == Variant::OBJECT) {
					Object *obj = _get_validated_object(src);
					if (likely(obj)) {
						InlineCache &cache = _inline_caches_ptr[_code_ptr[ip + 4]];
						const InlineCache::Entry *entry = cache.find(obj);
						if (likely(entry)) {
							switch (entry->kind) {
								case InlineCache::Entry::MEMBER_VARIABLE: {
									const Variant &member = static_cast<GDScriptInstance *>(obj->get_script_instance())->members.ptr()[entry->member_index];
									if (unlikely(src == dst)) {
										const Variant member_copy = member; // The object can be released when it's overwritten.
										*dst = member_copy;
									} else {
										*dst = member;
									}
								} break;
								case InlineCache::Entry::SCRIPT_FUNCTION: {
									Callable::CallError err;
									const Variant ret = entry->function->call(static_cast<GDScriptInstance *>(obj->get_script_instance()), nullptr, 0, err);
									*dst = err.error == Callable::CallError::CALL_OK ? ret : Variant();
								} break;
								case InlineCache::Entry::NATIVE_METHOD: {
									const Variant::Type type = entry->method->get_argument_type(-1);
									if (dst->get_type() == type && src != dst) {
										entry->method->validated_call(obj, nullptr, dst);
									} else {
										Variant ret;
										_initialize_rarely(&ret, type);
										entry->method->validated_call(obj, nullptr, &ret);
										*dst = std::move(ret);
									}
								} break;
								case InlineCache::Entry::MEMBER_CALLABLE: {
									*dst = Callable(obj, *index);
								} break;
								case InlineCache::Entry::MEMBER_SIGNAL: {
									*dst = Signal(obj, *index);
								} break;
								case InlineCache::Entry::STATIC_VARIABLE:
									break; // Never found by `find()`.
							}
							ip += 6;
							DISPATCH_OPCODE;
						}
						if (_get_static_variable(obj, *index, cache, dst)) {
							ip += 6;
							DISPATCH_OPCODE;
						}
						cache.add_get(obj, *index);
					}
				} else if (is_dictionary) {
					const Variant *element = VariantInternal::get_dictionary((const Variant *)src)->getptr(NameKey(*index));
					if (likely(element)) {
						_assign_element(dst, *element);
						ip += 6;
						DISPATCH_OPCODE;
					}
				} else {
					bool is_integer;
					const void *component = _get_component(src, _code_ptr[ip + 5], is_integer);
					if (component) {
						if (is_integer) {
							const int64_t number = *reinterpret_cast<const int32_t *>(component);
							VariantInternal::clear_and_set_type(dst, Variant::INT);
							*VariantInternal::get_int(dst) = number;
						} else {
							const double number = *reinterpret_cast<const real_t *>(component);
							VariantInternal::clear_and_set_type(dst, Variant::FLOAT);
							*VariantInternal::get_float(dst) = number;
						}
						ip += 6;
						DISPATCH_OPCODE;
					}
				}

				bool valid = false;
#ifdef DEBUG_ENABLED
				//allow better error message in cases where src and dst are the same stack position
				Variant ret;
				if (!is_dictionary) {
					ret = src->get_named(*index, valid);
				}

#else
				if (is_dictionary) {
					*dst = Variant();
				} else {
					*dst = src->get_named(*index, valid);
				}
#endif
#ifdef DEBUG_ENABLED
				if (!valid) {
					err_text = _get_get_named_error(src, *index);
					OPCODE_BREAK;
				}
				*dst = ret;
#endif
				ip += 6;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_NAMED_VALIDATED) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(dst, 1);

				int index_getter = _code_ptr[ip + 3];
				GD_ERR_BREAK(index_getter < 0 || index_getter >= _getters_count);
				const Variant::ValidatedGetter getter = _getters_ptr[index_getter];

				getter(src, dst);
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_MEMBER) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(src, 0);
				int indexname = _code_ptr[ip + 2];
				GD_ERR_BREAK(indexname < 0 || indexname >= _global_names_count);
				const StringName *index = &_global_names_ptr[indexname];

				InlineCache &cache = _inline_caches_ptr[_code_ptr[ip + 3]];
				const InlineCache::Entry *entry = cache.find_native(p_instance->owner);
				if (likely(entry && entry->value_type == src->get_type())) {
					const Variant *argptr = src;
					entry->method->validated_call(p_instance->owner, &argptr, nullptr);
					ip += 4;
					DISPATCH_OPCODE;
				}
				if (!entry) {
					cache.add_set_native(p_instance->owner, *index);
				}

				bool valid;
#ifndef DEBUG_ENABLED
				ClassDB::set_property(p_instance->owner, *index, *src, &valid);
#else
				bool ok = ClassDB::set_property(p_instance->owner, *index, *src, &valid);
				if (!ok) {
					err_text = "Internal error setting property: " + String(*index);
					OPCODE_BREAK;
				} else if (!valid) {
					err_text = "Error setting property '" + String(*index) + "' with value of type " + Variant::get_type_name(src->get_type()) + ".";
					OPCODE_BREAK;
				}
#endif
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_MEMBER) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(dst, 0);
				int indexname = _code_ptr[ip + 2];
				GD_ERR_BREAK(indexname < 0 || indexname >= _global_names_count);
				const StringName *index = &_global_names_ptr[indexname];

				InlineCache &cache = _inline_caches_ptr[_code_ptr[ip + 3]];
				const InlineCache::Entry *entry = cache.find_native(p_instance->owner);
				if (likely(entry)) {
					const Variant::Type type = entry->method->get_argument_type(-1);
					if (unlikely(dst->get_type() != type)) {
						_initialize_rarely(dst, type);
					}
					entry->method->validated_call(p_instance->owner, nullptr, dst);
					ip += 4;
					DISPATCH_OPCODE;
				}
				cache.add_get_native(p_instance->owner, *index);

#ifndef DEBUG_ENABLED
				ClassDB::get_property(p_instance->owner, *index, *dst);
#else
				bool ok = ClassDB::get_property(p_instance->owner, *index, *dst);
				if (!ok) {
					err_text = "Internal error getting property: " + String(*index);
					OPCODE_BREAK;
				}
#endif
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_SET_STATIC_VARIABLE) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(value, 0);

				GET_VARIANT_PTR(_class, 1);
				GDScript *gdscript = Object::cast_to<GDScript>(_class->operator Object *());
				GD_ERR_BREAK(!gdscript);

				int index = _code_ptr[ip + 3];
				GD_ERR_BREAK(index < 0 || index >= gdscript->static_variables.size());

				gdscript->static_variables.write[index] = *value;

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_GET_STATIC_VARIABLE) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(target, 0);

				GET_VARIANT_PTR(_class, 1);
				GDScript *gdscript = Object::cast_to<GDScript>(_class->operator Object *());
				GD_ERR_BREAK(!gdscript);

				int index = _code_ptr[ip + 3];
				GD_ERR_BREAK(index < 0 || index >= gdscript->static_variables.size());

				*target = gdscript->static_variables[index];

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN) {
				CHECK_SPACE(3);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

				*dst = *src;

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_NULL) {
				CHECK_SPACE(2);
				GET_VARIANT_PTR(dst, 0);

				*dst = Variant();

				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TRUE) {
				CHECK_SPACE(2);
				GET_VARIANT_PTR(dst, 0);

				_assign_bool(dst, true);

				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_FALSE) {
				CHECK_SPACE(2);
				GET_VARIANT_PTR(dst, 0);

				_assign_bool(dst, false);

				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TYPED_BUILTIN) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

				Variant::Type var_type = (Variant::Type)_code_ptr[ip + 3];
				GD_ERR_BREAK(var_type < 0 || var_type >= Variant::VARIANT_MAX);

				if (src->get_type() != var_type) {
#ifdef DEBUG_ENABLED
					if (Variant::can_convert_strict(src->get_type(), var_type)) {
#endif // DEBUG_ENABLED
						Callable::CallError ce;
						Variant::construct(var_type, *dst, const_cast<const Variant **>(&src), 1, ce);
					} else {
#ifdef DEBUG_ENABLED
						err_text = _get_assign_error(Variant::get_type_name(src->get_type()), Variant::get_type_name(var_type));
						OPCODE_BREAK;
					}
				} else {
#endif // DEBUG_ENABLED
					*dst = *src;
				}

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_INT_TO_FLOAT) {
				CHECK_SPACE(3);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

				const double value = double(*VariantInternal::get_int(src));
				if (likely(dst->get_type() == Variant::FLOAT)) {
					*VariantInternal::get_float(dst) = value;
				} else {
					*dst = value;
				}

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TYPED_ARRAY) {
				CHECK_SPACE(6);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

				GET_VARIANT_PTR(script_type, 2);
				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 4];
				int native_type_idx = _code_ptr[ip + 5];
				GD_ERR_BREAK(native_type_idx < 0 || native_type_idx >= _global_names_count);
				const StringName &native_type = _global_names_ptr[native_type_idx];

				if (src->get_type() != Variant::ARRAY) {
#ifdef DEBUG_ENABLED
					err_text = _get_assign_array_error("a value", src, builtin_type, native_type, *script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				Array *array = VariantInternal::get_array(src);

				if (unlikely(!_is_container_type(ArrayInternal::get_type(*array), builtin_type, native_type, *script_type))) {
#ifdef DEBUG_ENABLED
					err_text = _get_assign_array_error("an array", src, builtin_type, native_type, *script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				*dst = *src;

				ip += 6;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TYPED_DICTIONARY) {
				CHECK_SPACE(9);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

				GET_VARIANT_PTR(key_script_type, 2);
				Variant::Type key_builtin_type = (Variant::Type)_code_ptr[ip + 5];
				int key_native_type_idx = _code_ptr[ip + 6];
				GD_ERR_BREAK(key_native_type_idx < 0 || key_native_type_idx >= _global_names_count);
				const StringName &key_native_type = _global_names_ptr[key_native_type_idx];

				GET_VARIANT_PTR(value_script_type, 3);
				Variant::Type value_builtin_type = (Variant::Type)_code_ptr[ip + 7];
				int value_native_type_idx = _code_ptr[ip + 8];
				GD_ERR_BREAK(value_native_type_idx < 0 || value_native_type_idx >= _global_names_count);
				const StringName &value_native_type = _global_names_ptr[value_native_type_idx];

				if (src->get_type() != Variant::DICTIONARY) {
#ifdef DEBUG_ENABLED
					err_text = _get_assign_dictionary_error("a value", src, key_builtin_type, key_native_type, *key_script_type, value_builtin_type, value_native_type, *value_script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				Dictionary *dictionary = VariantInternal::get_dictionary(src);

				if (unlikely(!_is_container_type(dictionary->get_key_validator(), key_builtin_type, key_native_type, *key_script_type) ||
							!_is_container_type(dictionary->get_value_validator(), value_builtin_type, value_native_type, *value_script_type))) {
#ifdef DEBUG_ENABLED
					err_text = _get_assign_dictionary_error("a dictionary", src, key_builtin_type, key_native_type, *key_script_type, value_builtin_type, value_native_type, *value_script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				*dst = *src;

				ip += 9;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TYPED_NATIVE) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

#ifdef DEBUG_ENABLED
				GET_VARIANT_PTR(type, 2);
				GDScriptNativeClass *nc = Object::cast_to<GDScriptNativeClass>(type->operator Object *());
				GD_ERR_BREAK(!nc);
				if (src->get_type() != Variant::OBJECT && src->get_type() != Variant::NIL) {
					err_text = _get_assign_error(Variant::get_type_name(src->get_type()), nc->get_name());
					OPCODE_BREAK;
				}

				if (src->get_type() == Variant::OBJECT) {
					bool was_freed = false;
					Object *src_obj = src->get_validated_object_with_check(was_freed);
					if (!src_obj && was_freed) {
						err_text = "Trying to assign invalid previously freed instance.";
						OPCODE_BREAK;
					}

					if (src_obj && !ClassDB::is_parent_class(src_obj->get_class_name(), nc->get_name())) {
						err_text = _get_assign_error(src_obj->get_class_name(), nc->get_name());
						OPCODE_BREAK;
					}
				}
#endif // DEBUG_ENABLED
				*dst = *src;

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ASSIGN_TYPED_SCRIPT) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(dst, 0);
				GET_VARIANT_PTR(src, 1);

#ifdef DEBUG_ENABLED
				GET_VARIANT_PTR(type, 2);
				Script *base_type = Object::cast_to<Script>(type->operator Object *());

				GD_ERR_BREAK(!base_type);

				if (src->get_type() != Variant::OBJECT && src->get_type() != Variant::NIL) {
					err_text = _get_assign_non_object_error(base_type);
					OPCODE_BREAK;
				}

				if (src->get_type() == Variant::OBJECT) {
					bool was_freed = false;
					Object *val_obj = src->get_validated_object_with_check(was_freed);
					if (!val_obj && was_freed) {
						err_text = "Trying to assign invalid previously freed instance.";
						OPCODE_BREAK;
					}

					if (val_obj) { // src is not null
						ScriptInstance *scr_inst = val_obj->get_script_instance();
						if (!scr_inst) {
							err_text = _get_assign_error(val_obj->get_class_name(), _get_script_file(base_type));
							OPCODE_BREAK;
						}

						if (!GDScriptInstance::has_script(val_obj, base_type)) {
							err_text = _get_assign_error(_get_script_file(val_obj->get_script_instance()->get_script().ptr()), _get_script_file(base_type));
							OPCODE_BREAK;
						}
					}
				}
#endif // DEBUG_ENABLED

				*dst = *src;

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CAST_TO_BUILTIN) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(dst, 1);
				Variant::Type to_type = (Variant::Type)_code_ptr[ip + 3];

				GD_ERR_BREAK(to_type < 0 || to_type >= Variant::VARIANT_MAX);

#ifdef DEBUG_ENABLED
				if (src->operator Object *() && !src->get_validated_object()) {
					err_text = "Trying to cast a freed object.";
					OPCODE_BREAK;
				}
#endif

				Callable::CallError err;
				Variant::construct(to_type, *dst, (const Variant **)&src, 1, err);

#ifdef DEBUG_ENABLED
				if (err.error != Callable::CallError::CALL_OK) {
					err_text = "Invalid cast: could not convert value to '" + Variant::get_type_name(to_type) + "'.";
					OPCODE_BREAK;
				}
#endif

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CAST_TO_NATIVE) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(dst, 1);
				GET_VARIANT_PTR(to_type, 2);

				GDScriptNativeClass *nc = Object::cast_to<GDScriptNativeClass>(to_type->operator Object *());
				GD_ERR_BREAK(!nc);

#ifdef DEBUG_ENABLED
				if (src->operator Object *() && !src->get_validated_object()) {
					err_text = "Trying to cast a freed object.";
					OPCODE_BREAK;
				}
				if (src->get_type() != Variant::OBJECT && src->get_type() != Variant::NIL) {
					err_text = "Invalid cast: can't convert a non-object value to an object type.";
					OPCODE_BREAK;
				}
#endif
				Object *src_obj = src->operator Object *();

				if (src_obj && !ClassDB::is_parent_class(src_obj->get_class_name(), nc->get_name())) {
					*dst = Variant(); // invalid cast, assign NULL
				} else {
					*dst = *src;
				}

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CAST_TO_SCRIPT) {
				CHECK_SPACE(4);
				GET_VARIANT_PTR(src, 0);
				GET_VARIANT_PTR(dst, 1);
				GET_VARIANT_PTR(to_type, 2);

				Script *base_type = Object::cast_to<Script>(to_type->operator Object *());

				GD_ERR_BREAK(!base_type);

#ifdef DEBUG_ENABLED
				if (src->operator Object *() && !src->get_validated_object()) {
					err_text = "Trying to cast a freed object.";
					OPCODE_BREAK;
				}
				if (src->get_type() != Variant::OBJECT && src->get_type() != Variant::NIL) {
					err_text = _get_assign_non_object_error(base_type);
					OPCODE_BREAK;
				}
#endif

				const Object *src_obj = src->operator Object *();
				if (src_obj && GDScriptInstance::has_script(src_obj, base_type)) {
					*dst = *src; // Valid cast, copy the source object
				} else {
					*dst = Variant(); // invalid cast, assign NULL
				}

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(2 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];

				Variant::Type t = Variant::Type(_code_ptr[ip + 2]);

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				Callable::CallError err;
				Variant::construct(t, *dst, (const Variant **)argptrs, argc, err);

#ifdef DEBUG_ENABLED
				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_call_error("'" + Variant::get_type_name(t) + "' constructor", (const Variant **)argptrs, argc, *dst, err);
					OPCODE_BREAK;
				}
#endif

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT_VALIDATED) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(2 + instr_arg_count);
				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];

				int constructor_idx = _code_ptr[ip + 2];
				GD_ERR_BREAK(constructor_idx < 0 || constructor_idx >= _constructors_count);
				Variant::ValidatedConstructor constructor = _constructors_ptr[constructor_idx];

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				constructor(dst, (const Variant **)argptrs);

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT_ARRAY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(1 + instr_arg_count);
				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				Variant array;
				VariantInternal::init_array(&array);
				VariantInternal::get_array(&array)->set_elements(instruction_args, argc);

				GET_INSTRUCTION_ARG(dst, argc);
				*dst = std::move(array); // This also clears a potential previous typed array.

				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT_TYPED_ARRAY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);
				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];

				GET_INSTRUCTION_ARG(script_type, argc + 1);
				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 2];
				int native_type_idx = _code_ptr[ip + 3];
				GD_ERR_BREAK(native_type_idx < 0 || native_type_idx >= _global_names_count);
				const StringName &native_type = _global_names_ptr[native_type_idx];

				Variant result;
				VariantInternal::init_array(&result);
				Array &array = *VariantInternal::get_array(&result);
				array.set_typed(builtin_type, native_type, *script_type);
				Variant *elements = ArrayInternal::create_elements(array, argc);
				for (int i = 0; i < argc; i++) {
					const Variant &element = *instruction_args[i];
					if (likely(element.get_type() == builtin_type && builtin_type != Variant::OBJECT)) {
						elements[i] = element;
						continue;
					}
					if (builtin_type != Variant::NIL && builtin_type != Variant::OBJECT) {
						_initialize_rarely(&elements[i], builtin_type);
					}
					// Use .set instead of operator[] to handle type conversion / validation.
					array.set(i, element);
				}

				GET_INSTRUCTION_ARG(dst, argc);
				*dst = std::move(result); // This also clears a potential previous typed array.

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT_DICTIONARY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(2 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				Variant result;
				VariantInternal::init_dictionary(&result);
				Dictionary &dict = *VariantInternal::get_dictionary(&result);
				dict.reserve(argc);
				for (int i = 0; i < argc; i++) {
					GET_INSTRUCTION_ARG(k, i * 2 + 0);
					GET_INSTRUCTION_ARG(v, i * 2 + 1);
					dict[*k] = *v;
				}

				GET_INSTRUCTION_ARG(dst, argc * 2);

				*dst = std::move(result); // This also clears a potential previous typed dictionary.

				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CONSTRUCT_TYPED_DICTIONARY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(6 + instr_arg_count);
				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];

				GET_INSTRUCTION_ARG(key_script_type, argc * 2 + 1);
				Variant::Type key_builtin_type = (Variant::Type)_code_ptr[ip + 2];
				int key_native_type_idx = _code_ptr[ip + 3];
				GD_ERR_BREAK(key_native_type_idx < 0 || key_native_type_idx >= _global_names_count);
				const StringName &key_native_type = _global_names_ptr[key_native_type_idx];

				GET_INSTRUCTION_ARG(value_script_type, argc * 2 + 2);
				Variant::Type value_builtin_type = (Variant::Type)_code_ptr[ip + 4];
				int value_native_type_idx = _code_ptr[ip + 5];
				GD_ERR_BREAK(value_native_type_idx < 0 || value_native_type_idx >= _global_names_count);
				const StringName &value_native_type = _global_names_ptr[value_native_type_idx];

				Variant result;
				VariantInternal::init_dictionary(&result);
				Dictionary &dict = *VariantInternal::get_dictionary(&result);
				dict.set_typed(key_builtin_type, key_native_type, *key_script_type, value_builtin_type, value_native_type, *value_script_type);
				dict.reserve(argc);
				for (int i = 0; i < argc; i++) {
					GET_INSTRUCTION_ARG(k, i * 2 + 0);
					GET_INSTRUCTION_ARG(v, i * 2 + 1);
					// Use .set instead of operator[] to handle type conversion / validation.
					dict.set(*k, *v);
				}

				GET_INSTRUCTION_ARG(dst, argc * 2);

				*dst = std::move(result); // This also clears a potential previous typed dictionary.

				ip += 6;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_ASYNC)
			OPCODE(OPCODE_CALL_RETURN)
			OPCODE(OPCODE_CALL) {
				bool call_ret = (_code_ptr[ip]) != OPCODE_CALL;
#ifdef DEBUG_ENABLED
				bool call_async = (_code_ptr[ip]) == OPCODE_CALL_ASYNC;
#endif
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(4 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				int methodname_idx = _code_ptr[ip + 2];
				GD_ERR_BREAK(methodname_idx < 0 || methodname_idx >= _global_names_count);
				const StringName *methodname = &_global_names_ptr[methodname_idx];

				GodotProfileZoneScriptSystemCall(methodname, source, name, *methodname, line);

				GET_INSTRUCTION_ARG(base, argc);
				Variant **argptrs = instruction_args;

#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;

				if (GDScriptLanguage::get_singleton()->profiling) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
				Variant::Type base_type = base->get_type();
				Object *base_obj = base->get_validated_object();
				StringName base_class = base_obj ? base_obj->get_class_name() : StringName();
#endif

				Variant temp_ret;
				Callable::CallError err;
				_call_method(base, *methodname, _inline_caches_ptr[_code_ptr[ip + 3]], (const Variant **)argptrs, argc, temp_ret, err);
				if (call_ret) {
					GET_INSTRUCTION_ARG(ret, argc + 1);
#ifdef DEBUG_ENABLED
					if (unlikely(err.error != Callable::CallError::CALL_OK)) {
						*ret = temp_ret; // It can contain the error message, which is needed below.
					} else
#endif
					{
						*ret = std::move(temp_ret);
					}
#ifdef DEBUG_ENABLED
					if (ret->get_type() == Variant::NIL) {
						if (base_type == Variant::OBJECT) {
							if (base_obj) {
								MethodBind *method = ClassDB::get_method(base_class, *methodname);
								if (*methodname == CoreStringName(free_) || (method && !method->has_return())) {
									err_text = R"(Trying to get a return value of a method that returns "void")";
									OPCODE_BREAK;
								}
							}
						} else if (Variant::has_builtin_method(base_type, *methodname) && !Variant::has_builtin_method_return_value(base_type, *methodname)) {
							err_text = R"(Trying to get a return value of a method that returns "void")";
							OPCODE_BREAK;
						}
					}

					if (!call_async && ret->get_type() == Variant::OBJECT) {
						// Check if getting a function state without await.
						bool was_freed = false;
						Object *obj = ret->get_validated_object_with_check(was_freed);

						if (obj && obj->is_class_ptr(GDScriptFunctionState::get_class_ptr_static())) {
							err_text = R"(Trying to call an async function without "await".)";
							OPCODE_BREAK;
						}
					}
#endif
				}
#ifdef DEBUG_ENABLED

				if (GDScriptLanguage::get_singleton()->profiling) {
					function_call_time += _profile_method_call(base_obj, base_class, *methodname, call_time);
				}

				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_method_call_error(*methodname, base, (const Variant **)argptrs, argc, temp_ret, err);
					OPCODE_BREAK;
				}
#endif // DEBUG_ENABLED

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_METHOD_BIND)
			OPCODE(OPCODE_CALL_METHOD_BIND_RET) {
				bool call_ret = (_code_ptr[ip]) == OPCODE_CALL_METHOD_BIND_RET;
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);
				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 2]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				GET_INSTRUCTION_ARG(base, argc);

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *base_obj = base->get_validated_object_with_check(freed);
				if (freed) {
					err_text = METHOD_CALL_ON_FREED_INSTANCE_ERROR(method);
					OPCODE_BREAK;
				} else if (!base_obj) {
					err_text = METHOD_CALL_ON_NULL_VALUE_ERROR(method);
					OPCODE_BREAK;
				}
#else
				Object *base_obj = base->operator Object *();
#endif
				Variant **argptrs = instruction_args;

#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				Variant temp_ret;
				Callable::CallError err;
				if (call_ret) {
					GET_INSTRUCTION_ARG(ret, argc + 1);
					temp_ret = method->call(base_obj, (const Variant **)argptrs, argc, err);
#ifdef DEBUG_ENABLED
					*ret = temp_ret; // Still needed for the error message.
#else
					*ret = std::move(temp_ret);
#endif
				} else {
					temp_ret = method->call(base_obj, (const Variant **)argptrs, argc, err);
				}

#ifdef DEBUG_ENABLED

				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}

				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_method_bind_call_error(method, base, (const Variant **)argptrs, argc, temp_ret, err);
					OPCODE_BREAK;
				}
#endif
				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_BUILTIN_STATIC) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(4 + instr_arg_count);

				ip += instr_arg_count;

				GD_ERR_BREAK(_code_ptr[ip + 1] < 0 || _code_ptr[ip + 1] >= Variant::VARIANT_MAX);
				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 1];

				int methodname_idx = _code_ptr[ip + 2];
				GD_ERR_BREAK(methodname_idx < 0 || methodname_idx >= _global_names_count);
				const StringName *methodname = &_global_names_ptr[methodname_idx];

				GodotProfileZoneScriptSystemCall(methodname, source, name, *methodname, line);

				int argc = _code_ptr[ip + 3];
				GD_ERR_BREAK(argc < 0);

				GET_INSTRUCTION_ARG(ret, argc);

				const Variant **argptrs = const_cast<const Variant **>(instruction_args);

				Callable::CallError err;
				Variant::call_static(builtin_type, *methodname, argptrs, argc, *ret, err);

#ifdef DEBUG_ENABLED
				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_static_call_error(*methodname, Variant::get_type_name(builtin_type), argptrs, argc, *ret, err);
					OPCODE_BREAK;
				}
#endif

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_NATIVE_STATIC) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				GD_ERR_BREAK(_code_ptr[ip + 1] < 0 || _code_ptr[ip + 1] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 1]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				int argc = _code_ptr[ip + 2];
				GD_ERR_BREAK(argc < 0);

				GET_INSTRUCTION_ARG(ret, argc);

				const Variant **argptrs = const_cast<const Variant **>(instruction_args);

#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				Callable::CallError err;
				*ret = method->call(nullptr, argptrs, argc, err);

#ifdef DEBUG_ENABLED
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}
#endif

				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_static_call_error(method->get_name(), method->get_instance_class(), argptrs, argc, *ret, err);
					OPCODE_BREAK;
				}

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_NATIVE_STATIC_VALIDATED_RETURN) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 2]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				Variant **argptrs = instruction_args;

#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				GET_INSTRUCTION_ARG(ret, argc);
				method->validated_call(nullptr, (const Variant **)argptrs, ret);

#ifdef DEBUG_ENABLED
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}
#endif

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_NATIVE_STATIC_VALIDATED_NO_RETURN) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 2]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				Variant **argptrs = instruction_args;
#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				GET_INSTRUCTION_ARG(ret, argc);
				VariantInternal::initialize(ret, Variant::NIL);
				method->validated_call(nullptr, (const Variant **)argptrs, nullptr);

#ifdef DEBUG_ENABLED
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}
#endif

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_METHOD_BIND_VALIDATED_RETURN) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 2]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				GET_INSTRUCTION_ARG(base, argc);

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *base_obj = base->get_validated_object_with_check(freed);
				if (freed) {
					err_text = METHOD_CALL_ON_FREED_INSTANCE_ERROR(method);
					OPCODE_BREAK;
				} else if (!base_obj) {
					err_text = METHOD_CALL_ON_NULL_VALUE_ERROR(method);
					OPCODE_BREAK;
				}
#else
				Object *base_obj = *VariantInternal::get_object(base);
#endif

				Variant **argptrs = instruction_args;

#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				GET_INSTRUCTION_ARG(ret, argc + 1);
				method->validated_call(base_obj, (const Variant **)argptrs, ret);

#ifdef DEBUG_ENABLED
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}
#endif

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_METHOD_BIND_VALIDATED_NO_RETURN) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _methods_count);
				MethodBind *method = _methods_ptr[_code_ptr[ip + 2]];

				GodotProfileZoneScriptSystemCall(method, source, name, method->get_name(), line);

				GET_INSTRUCTION_ARG(base, argc);
#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *base_obj = base->get_validated_object_with_check(freed);
				if (freed) {
					err_text = METHOD_CALL_ON_FREED_INSTANCE_ERROR(method);
					OPCODE_BREAK;
				} else if (!base_obj) {
					err_text = METHOD_CALL_ON_NULL_VALUE_ERROR(method);
					OPCODE_BREAK;
				}
#else
				Object *base_obj = *VariantInternal::get_object(base);
#endif
				Variant **argptrs = instruction_args;
#ifdef DEBUG_ENABLED
				uint64_t call_time = 0;
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					call_time = OS::get_singleton()->get_ticks_usec();
				}
#endif

				GET_INSTRUCTION_ARG(ret, argc + 1);
				VariantInternal::initialize(ret, Variant::NIL);
				method->validated_call(base_obj, (const Variant **)argptrs, nullptr);

#ifdef DEBUG_ENABLED
				if (GDScriptLanguage::get_singleton()->profiling && GDScriptLanguage::get_singleton()->profile_native_calls) {
					function_call_time += _profile_method_call(method, call_time);
				}
#endif

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_BUILTIN_TYPE_VALIDATED) {
				LOAD_INSTRUCTION_ARGS

				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GET_INSTRUCTION_ARG(base, argc);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _builtin_methods_count);
				Variant::ValidatedBuiltInMethod method = _builtin_methods_ptr[_code_ptr[ip + 2]];
				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(ret, argc + 1);
				method(base, (const Variant **)argptrs, argc, ret);

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_UTILITY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(4 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _global_names_count);
				GD_ERR_BREAK(_code_ptr[ip + 3] < 0 || _code_ptr[ip + 3] >= _utility_handles_count);

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				Callable::CallError err;
				Variant::call_utility_function_handle(_utility_handles_ptr[_code_ptr[ip + 3]], dst, (const Variant **)argptrs, argc, err);

#ifdef DEBUG_ENABLED
				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_utility_call_error("utility function", _global_names_ptr[_code_ptr[ip + 2]], (const Variant **)argptrs, argc, *dst, err);
					OPCODE_BREAK;
				}
#endif
				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_UTILITY_VALIDATED) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _utilities_count);
				Variant::ValidatedUtilityFunction function = _utilities_ptr[_code_ptr[ip + 2]];

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				function(dst, (const Variant **)argptrs, argc);

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_GDSCRIPT_UTILITY) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(3 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				GD_ERR_BREAK(_code_ptr[ip + 2] < 0 || _code_ptr[ip + 2] >= _gds_utilities_count);
				GDScriptUtilityFunctions::FunctionPtr function = _gds_utilities_ptr[_code_ptr[ip + 2]];

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				Callable::CallError err;
				function(dst, (const Variant **)argptrs, argc, err);

#ifdef DEBUG_ENABLED
				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_utility_call_error("GDScript utility function", gds_utilities_names[_code_ptr[ip + 2]], (const Variant **)argptrs, argc, *dst, err);
					OPCODE_BREAK;
				}
#endif
				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CALL_SELF_BASE) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(4 + instr_arg_count);

				ip += instr_arg_count;

				int argc = _code_ptr[ip + 1];
				GD_ERR_BREAK(argc < 0);

				int self_fun = _code_ptr[ip + 2];
#ifdef DEBUG_ENABLED
				if (self_fun < 0 || self_fun >= _global_names_count) {
					err_text = "compiler bug, function name not found";
					OPCODE_BREAK;
				}
#endif
				const StringName *methodname = &_global_names_ptr[self_fun];

				GodotProfileZoneScriptSystemCall(methodname, source, name, *methodname, line);

				Variant **argptrs = instruction_args;

				GET_INSTRUCTION_ARG(dst, argc);

				InlineCache &inline_cache = _inline_caches_ptr[_code_ptr[ip + 3]];
				const InlineCache::Entry *entry = inline_cache.find_class_call(_script);
				if (likely(entry)) {
					Callable::CallError err;
					if (entry->kind == InlineCache::Entry::SCRIPT_FUNCTION) {
						entry->load_function_early();
						*dst = entry->function->call(p_instance, (const Variant **)argptrs, argc, err);
					} else {
						*dst = entry->method->call(p_instance->owner, (const Variant **)argptrs, argc, err);
					}

					if (unlikely(err.error != Callable::CallError::CALL_OK)) {
						err_text = _get_function_call_error(*methodname, (const Variant **)argptrs, argc, *dst, err);
						OPCODE_BREAK;
					}

					ip += 4;
					DISPATCH_OPCODE;
				}
				inline_cache.add_super_call(_script, *methodname);

				const GDScript *gds = _script;

				HashMap<StringName, GDScriptFunction *>::ConstIterator E;
				while (gds->base.ptr()) {
					gds = gds->base.ptr();
					E = gds->member_functions.find(*methodname);
					if (E) {
						break;
					}
				}

				Callable::CallError err;

				if (E) {
					*dst = E->value->call(p_instance, (const Variant **)argptrs, argc, err);
				} else if (gds->native.ptr()) {
					if (*methodname != GDScriptLanguage::get_singleton()->strings._init) {
						MethodBind *mb = ClassDB::get_method(gds->native->get_name(), *methodname);
						if (!mb) {
							err.error = Callable::CallError::CALL_ERROR_INVALID_METHOD;
						} else {
							*dst = mb->call(p_instance->owner, (const Variant **)argptrs, argc, err);
						}
					} else {
						err.error = Callable::CallError::CALL_OK;
					}
				} else {
					if (*methodname != GDScriptLanguage::get_singleton()->strings._init) {
						err.error = Callable::CallError::CALL_ERROR_INVALID_METHOD;
					} else {
						err.error = Callable::CallError::CALL_OK;
					}
				}

				if (err.error != Callable::CallError::CALL_OK) {
					err_text = _get_function_call_error(*methodname, (const Variant **)argptrs, argc, *dst, err);

					OPCODE_BREAK;
				}

				ip += 4;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_AWAIT) {
				CHECK_SPACE(2);

				// Do the one-shot connect.
				GET_VARIANT_PTR(argobj, 0);

				Signal sig;
				bool is_signal = true;

				{
					Variant result = *argobj;

					if (argobj->get_type() == Variant::OBJECT) {
						bool was_freed = false;
						Object *obj = argobj->get_validated_object_with_check(was_freed);

						if (was_freed) {
							err_text = "Trying to await on a freed object.";
							OPCODE_BREAK;
						}

						// Is this even possible to be null at this point?
						if (obj) {
							if (obj->is_class_ptr(GDScriptFunctionState::get_class_ptr_static())) {
								result = Signal(obj, SNAME("completed"));
							}
						}
					}

					if (result.get_type() != Variant::SIGNAL) {
						// Not async, return immediately using the target from OPCODE_AWAIT_RESUME.
						GET_VARIANT_PTR(target, 2);
						*target = result;
						ip += 4; // Skip OPCODE_AWAIT_RESUME and its data.
						is_signal = false;
					} else {
						sig = result;
					}
				}

				if (is_signal) {
					Ref<GDScriptFunctionState> gdfs = memnew(GDScriptFunctionState);
					gdfs->function = this;

					gdfs->state.stack.resize(alloca_size);

					// First `FIXED_ADDRESSES_MAX` stack addresses are special, so we just skip them here.
					// The stack of this call isn't used anymore after this, so the values can be moved.
					Variant *state_stack = (Variant *)gdfs->state.stack.ptrw();
					for (int i = FIXED_ADDRESSES_MAX; i < _stack_size; i++) {
						memnew_placement(state_stack + i, Variant(std::move(stack[i])));
					}
					gdfs->state.stack_size = _stack_size;
					gdfs->state.ip = _code_ptr.get_index(ip) + 2;
					gdfs->state.line = line;
					gdfs->state.script = _script;
					{
						MutexLock lock(GDScriptLanguage::get_singleton()->mutex);
						_script->pending_func_states.add(&gdfs->scripts_list);
						if (p_instance) {
							gdfs->state.instance = p_instance;
							p_instance->pending_func_states.add(&gdfs->instances_list);
						} else {
							gdfs->state.instance = nullptr;
						}
					}
#ifdef DEBUG_ENABLED
					gdfs->state.function_name = name;
					gdfs->state.script_path = _script->get_script_path();
#endif
					gdfs->state.defarg = defarg;
					gdfs->function = this;

					if (p_state) {
						// Pass down the signal from the first state.
						gdfs->state.completed = p_state->completed;
					} else {
						gdfs->state.completed = Signal(gdfs.ptr(), SNAME("completed"));
					}

					r_ret = gdfs;

					Error err = sig.connect(Callable(memnew(GDScriptFunctionStateCallable(gdfs))), Object::CONNECT_ONE_SHOT);
					if (err != OK) {
						err_text = "Error connecting to signal: " + sig.get_name() + " during await.";
						OPCODE_BREAK;
					}

					awaited = true;

#ifdef DEBUG_ENABLED
					exit_ok = true;
#endif
					OPCODE_BREAK;
				}
			}
			DISPATCH_OPCODE; // Needed for synchronous calls (when result is immediately available).

			OPCODE(OPCODE_AWAIT_RESUME) {
				CHECK_SPACE(2);
#ifdef DEBUG_ENABLED
				if (!p_state) {
					err_text = ("Invalid Resume (bug?)");
					OPCODE_BREAK;
				}
#endif
				GET_VARIANT_PTR(result, 0);
				*result = p_state->result;
				ip += 2;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CREATE_LAMBDA) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(2 + instr_arg_count);

				ip += instr_arg_count;

				int captures_count = _code_ptr[ip + 1];
				GD_ERR_BREAK(captures_count < 0);

				int lambda_index = _code_ptr[ip + 2];
				GD_ERR_BREAK(lambda_index < 0 || lambda_index >= _lambdas_count);
				GDScriptFunction *lambda = _lambdas_ptr[lambda_index];

				Vector<Variant> captures;
				if (captures_count > 0) {
					captures.resize(captures_count);
					Variant *captures_ptr = captures.ptrw();
					for (int i = 0; i < captures_count; i++) {
						GET_INSTRUCTION_ARG(arg, i);
						captures_ptr[i] = *arg;
					}
				}

				GDScriptLambdaCallable *callable = memnew(GDScriptLambdaCallable(Ref<GDScript>(script), lambda, std::move(captures)));

				GET_INSTRUCTION_ARG(result, captures_count);
				VariantInternal::clear_and_set_type(result, Variant::CALLABLE);
				memnew_placement(VariantInternal::get_callable(result), Callable(callable));

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_CREATE_SELF_LAMBDA) {
				LOAD_INSTRUCTION_ARGS
				CHECK_SPACE(2 + instr_arg_count);

				GD_ERR_BREAK(p_instance == nullptr);

				ip += instr_arg_count;

				int captures_count = _code_ptr[ip + 1];
				GD_ERR_BREAK(captures_count < 0);

				int lambda_index = _code_ptr[ip + 2];
				GD_ERR_BREAK(lambda_index < 0 || lambda_index >= _lambdas_count);
				GDScriptFunction *lambda = _lambdas_ptr[lambda_index];

				Vector<Variant> captures;
				if (captures_count > 0) {
					captures.resize(captures_count);
					Variant *captures_ptr = captures.ptrw();
					for (int i = 0; i < captures_count; i++) {
						GET_INSTRUCTION_ARG(arg, i);
						captures_ptr[i] = *arg;
					}
				}

				GDScriptLambdaSelfCallable *callable;
				if (Object::cast_to<RefCounted>(p_instance->owner)) {
					callable = memnew(GDScriptLambdaSelfCallable(Ref<RefCounted>(Object::cast_to<RefCounted>(p_instance->owner)), lambda, std::move(captures)));
				} else {
					callable = memnew(GDScriptLambdaSelfCallable(p_instance->owner, lambda, std::move(captures)));
				}

				GET_INSTRUCTION_ARG(result, captures_count);
				VariantInternal::clear_and_set_type(result, Variant::CALLABLE);
				memnew_placement(VariantInternal::get_callable(result), Callable(callable));

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_JUMP) {
				CHECK_SPACE(2);
				int to = _code_ptr[ip + 1];

				GD_ERR_BREAK(to < 0 || to > _code_size);
				ip = _code_ptr + to;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_JUMP_IF) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(test, 0);

				const bool result = _is_true(test);

				if (result) {
					int to = _code_ptr[ip + 2];
					GD_ERR_BREAK(to < 0 || to > _code_size);
					ip = _code_ptr + to;
				} else {
					ip += 3;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_JUMP_IF_NOT) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(test, 0);

				const bool result = _is_true(test);

				if (!result) {
					int to = _code_ptr[ip + 2];
					GD_ERR_BREAK(to < 0 || to > _code_size);
					ip = _code_ptr + to;
				} else {
					ip += 3;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_JUMP_TO_DEF_ARGUMENT) {
				CHECK_SPACE(2);
				ip = _code_ptr + _default_arg_ptr[defarg];
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_JUMP_IF_SHARED) {
				CHECK_SPACE(3);

				GET_VARIANT_PTR(val, 0);

				if (val->is_shared()) {
					int to = _code_ptr[ip + 2];
					GD_ERR_BREAK(to < 0 || to > _code_size);
					ip = _code_ptr + to;
				} else {
					ip += 3;
				}
			}
			DISPATCH_OPCODE;

// The variables of the function are about to be destroyed, so there's no need to copy them. It's always the first operand.
#define RETURN_VALUE(m_v) \
	{ \
		const int address = _code_ptr[ip + 1]; \
		if (get_address_type(address) == ADDR_TYPE_STACK && get_address_index(address) >= FIXED_ADDRESSES_MAX) { \
			r_ret = std::move(*m_v); \
		} else { \
			r_ret = *m_v; \
		} \
	}

			OPCODE(OPCODE_RETURN) {
				CHECK_SPACE(2);
				GET_VARIANT_PTR(r, 0);
				RETURN_VALUE(r)
#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_RETURN_TYPED_BUILTIN) {
				CHECK_SPACE(3);
				GET_VARIANT_PTR(r, 0);

				Variant::Type ret_type = (Variant::Type)_code_ptr[ip + 2];
				GD_ERR_BREAK(ret_type < 0 || ret_type >= Variant::VARIANT_MAX);

				if (r->get_type() != ret_type) {
					if (Variant::can_convert_strict(r->get_type(), ret_type)) {
						Callable::CallError ce;
						Variant::construct(ret_type, r_ret, const_cast<const Variant **>(&r), 1, ce);
					} else {
#ifdef DEBUG_ENABLED
						err_text = _get_return_error(r, Variant::get_type_name(ret_type));
#endif // DEBUG_ENABLED

						// Construct a base type anyway so type constraints are met.
						Callable::CallError ce;
						Variant::construct(ret_type, r_ret, nullptr, 0, ce);
						OPCODE_BREAK;
					}
				} else {
					RETURN_VALUE(r)
				}
#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif // DEBUG_ENABLED
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_RETURN_TYPED_ARRAY) {
				CHECK_SPACE(5);
				GET_VARIANT_PTR(r, 0);

				GET_VARIANT_PTR(script_type, 1);
				Variant::Type builtin_type = (Variant::Type)_code_ptr[ip + 3];
				int native_type_idx = _code_ptr[ip + 4];
				GD_ERR_BREAK(native_type_idx < 0 || native_type_idx >= _global_names_count);
				const StringName &native_type = _global_names_ptr[native_type_idx];

				if (r->get_type() != Variant::ARRAY) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_array_error(r, builtin_type, StringName(), Variant());
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				Array *array = VariantInternal::get_array(r);

				if (unlikely(!_is_container_type(ArrayInternal::get_type(*array), builtin_type, native_type, *script_type))) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_array_error(r, builtin_type, native_type, *script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				RETURN_VALUE(r)

#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif // DEBUG_ENABLED
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_RETURN_TYPED_DICTIONARY) {
				CHECK_SPACE(8);
				GET_VARIANT_PTR(r, 0);

				GET_VARIANT_PTR(key_script_type, 1);
				Variant::Type key_builtin_type = (Variant::Type)_code_ptr[ip + 4];
				int key_native_type_idx = _code_ptr[ip + 5];
				GD_ERR_BREAK(key_native_type_idx < 0 || key_native_type_idx >= _global_names_count);
				const StringName &key_native_type = _global_names_ptr[key_native_type_idx];

				GET_VARIANT_PTR(value_script_type, 2);
				Variant::Type value_builtin_type = (Variant::Type)_code_ptr[ip + 6];
				int value_native_type_idx = _code_ptr[ip + 7];
				GD_ERR_BREAK(value_native_type_idx < 0 || value_native_type_idx >= _global_names_count);
				const StringName &value_native_type = _global_names_ptr[value_native_type_idx];

				if (r->get_type() != Variant::DICTIONARY) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_dictionary_error(r, key_builtin_type, key_native_type, *key_script_type, value_builtin_type, value_native_type, *value_script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				Dictionary *dictionary = VariantInternal::get_dictionary(r);

				if (unlikely(!_is_container_type(dictionary->get_key_validator(), key_builtin_type, key_native_type, *key_script_type) ||
							!_is_container_type(dictionary->get_value_validator(), value_builtin_type, value_native_type, *value_script_type))) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_dictionary_error(r, key_builtin_type, key_native_type, *key_script_type, value_builtin_type, value_native_type, *value_script_type);
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

				RETURN_VALUE(r)

#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif // DEBUG_ENABLED
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_RETURN_TYPED_NATIVE) {
				CHECK_SPACE(3);
				GET_VARIANT_PTR(r, 0);

				GET_VARIANT_PTR(type, 1);
				GDScriptNativeClass *nc = Object::cast_to<GDScriptNativeClass>(type->operator Object *());
				GD_ERR_BREAK(!nc);

				if (r->get_type() != Variant::OBJECT && r->get_type() != Variant::NIL) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_error(r, nc->get_name());
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *ret_obj = r->get_validated_object_with_check(freed);

				if (freed) {
					err_text = "Trying to return a previously freed instance.";
					OPCODE_BREAK;
				}
#else
				Object *ret_obj = r->operator Object *();
#endif // DEBUG_ENABLED
				if (ret_obj && !ClassDB::is_parent_class(ret_obj->get_class_name(), nc->get_name())) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_error(r, nc->get_name());
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}
				RETURN_VALUE(r)

#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif // DEBUG_ENABLED
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_RETURN_TYPED_SCRIPT) {
				CHECK_SPACE(3);
				GET_VARIANT_PTR(r, 0);

				GET_VARIANT_PTR(type, 1);
				Script *base_type = Object::cast_to<Script>(type->operator Object *());
				GD_ERR_BREAK(!base_type);

				if (r->get_type() != Variant::OBJECT && r->get_type() != Variant::NIL) {
#ifdef DEBUG_ENABLED
					err_text = _get_return_error(r, GDScript::debug_get_script_name(Ref<Script>(base_type)));
#endif // DEBUG_ENABLED
					OPCODE_BREAK;
				}

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *ret_obj = r->get_validated_object_with_check(freed);

				if (freed) {
					err_text = "Trying to return a previously freed instance.";
					OPCODE_BREAK;
				}
#else
				Object *ret_obj = r->operator Object *();
#endif // DEBUG_ENABLED

				if (ret_obj) {
					ScriptInstance *ret_inst = ret_obj->get_script_instance();
					if (!ret_inst) {
#ifdef DEBUG_ENABLED
						err_text = _get_return_error(r, GDScript::debug_get_script_name(Ref<GDScript>(base_type)));
#endif // DEBUG_ENABLED
						OPCODE_BREAK;
					}

					if (!GDScriptInstance::has_script(ret_obj, base_type)) {
#ifdef DEBUG_ENABLED
						err_text = _get_return_error(r, GDScript::debug_get_script_name(Ref<GDScript>(base_type)));
#endif // DEBUG_ENABLED
						OPCODE_BREAK;
					}
				}
				RETURN_VALUE(r)

#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif // DEBUG_ENABLED
				OPCODE_BREAK;
			}

			OPCODE(OPCODE_ITERATE_BEGIN) {
				CHECK_SPACE(8); // Space for this and a regular iterate.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				*counter = Variant();

				bool valid;
				if (!container->iter_init(*counter, valid)) {
#ifdef DEBUG_ENABLED
					if (!valid) {
						err_text = "Unable to iterate on object of type '" + Variant::get_type_name(container->get_type()) + "'.";
						OPCODE_BREAK;
					}
#endif
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				} else {
					GET_VARIANT_PTR(iterator, 2);

					*iterator = container->iter_get(*counter, valid);
#ifdef DEBUG_ENABLED
					if (!valid) {
						err_text = "Unable to obtain iterator object of type '" + Variant::get_type_name(container->get_type()) + "'.";
						OPCODE_BREAK;
					}
#endif
					ip += 5; // Skip regular iterate which is always next.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_INT) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				int64_t size = *VariantInternal::get_int(container);

				VariantInternal::initialize(counter, Variant::INT);
				*VariantInternal::get_int(counter) = 0;

				if (size > 0) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::INT);
					*VariantInternal::get_int(iterator) = 0;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_FLOAT) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				double size = *VariantInternal::get_float(container);

				VariantInternal::initialize(counter, Variant::FLOAT);
				*VariantInternal::get_float(counter) = 0.0;

				if (size > 0) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::FLOAT);
					*VariantInternal::get_float(iterator) = 0;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_VECTOR2) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				Vector2 *bounds = VariantInternal::get_vector2(container);

				VariantInternal::initialize(counter, Variant::FLOAT);
				*VariantInternal::get_float(counter) = bounds->x;

				if (bounds->x < bounds->y) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::FLOAT);
					*VariantInternal::get_float(iterator) = bounds->x;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_VECTOR2I) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				Vector2i *bounds = VariantInternal::get_vector2i(container);

				VariantInternal::initialize(counter, Variant::FLOAT);
				*VariantInternal::get_int(counter) = bounds->x;

				if (bounds->x < bounds->y) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::INT);
					*VariantInternal::get_int(iterator) = bounds->x;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_VECTOR3) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				Vector3 *bounds = VariantInternal::get_vector3(container);
				double from = bounds->x;
				double to = bounds->y;
				double step = bounds->z;

				VariantInternal::initialize(counter, Variant::FLOAT);
				*VariantInternal::get_float(counter) = from;

				bool do_continue = from == to ? false : (from < to ? step > 0 : step < 0);

				if (do_continue) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::FLOAT);
					*VariantInternal::get_float(iterator) = from;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_VECTOR3I) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				Vector3i *bounds = VariantInternal::get_vector3i(container);
				int64_t from = bounds->x;
				int64_t to = bounds->y;
				int64_t step = bounds->z;

				VariantInternal::initialize(counter, Variant::INT);
				*VariantInternal::get_int(counter) = from;

				bool do_continue = from == to ? false : (from < to ? step > 0 : step < 0);

				if (do_continue) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::INT);
					*VariantInternal::get_int(iterator) = from;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_STRING) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				String *str = VariantInternal::get_string(container);

				VariantInternal::initialize(counter, Variant::INT);
				*VariantInternal::get_int(counter) = 0;

				if (!str->is_empty()) {
					GET_VARIANT_PTR(iterator, 2);
					VariantInternal::initialize(iterator, Variant::STRING);
					*VariantInternal::get_string(iterator) = str->substr(0, 1);

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_DICTIONARY) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				Dictionary *dict = VariantInternal::get_dictionary(container);
				const Variant *next = dict->next(nullptr);

				if (!dict->is_empty()) {
					GET_VARIANT_PTR(iterator, 2);
					*counter = *next;
					*iterator = *next;

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_ARRAY) {
				CHECK_SPACE(8); // Check space for iterate instruction too.

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector<Variant> &elements = ArrayInternal::get_elements(*VariantInternal::get_array((const Variant *)container));

				VariantInternal::initialize(counter, Variant::INT);
				*VariantInternal::get_int(counter) = 0;

				if (!elements.is_empty()) {
					GET_VARIANT_PTR(iterator, 2);
					_assign_element(iterator, elements.ptr()[0]);

					// Skip regular iterate.
					ip += 5;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

#define OPCODE_ITERATE_BEGIN_PACKED_ARRAY(m_var_type, m_elem_type, m_get_func, m_var_ret_type, m_ret_type, m_ret_get_func) \
	OPCODE(OPCODE_ITERATE_BEGIN_PACKED_##m_var_type##_ARRAY) { \
		CHECK_SPACE(8); \
		GET_VARIANT_PTR(counter, 0); \
		GET_VARIANT_PTR(container, 1); \
		Vector<m_elem_type> *array = VariantInternal::m_get_func(container); \
		VariantInternal::initialize(counter, Variant::INT); \
		*VariantInternal::get_int(counter) = 0; \
		if (!array->is_empty()) { \
			GET_VARIANT_PTR(iterator, 2); \
			VariantInternal::initialize(iterator, Variant::m_var_ret_type); \
			m_ret_type *it = VariantInternal::m_ret_get_func(iterator); \
			*it = array->get(0); \
			ip += 5; \
		} else { \
			int jumpto = _code_ptr[ip + 4]; \
			GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size); \
			ip = _code_ptr + jumpto; \
		} \
	} \
	DISPATCH_OPCODE;

#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_PACKED_ARRAY_ITERATIONS(OPCODE_ITERATE_BEGIN_PACKED_ARRAY)
#endif

			OPCODE(OPCODE_ITERATE_BEGIN_OBJECT) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *obj = container->get_validated_object_with_check(freed);
				if (freed) {
					err_text = "Trying to iterate on a previously freed object.";
					OPCODE_BREAK;
				} else if (!obj) {
					err_text = "Trying to iterate on a null value.";
					OPCODE_BREAK;
				}
#else
				Object *obj = *VariantInternal::get_object(container);
#endif

				GET_VARIANT_PTR(iterator, 2);

				*counter = Variant();
				const bool has_next = _iterate_object(obj, CoreStringName(_iter_init), container, counter, iterator, err_text);
#ifdef DEBUG_ENABLED
				if (unlikely(!err_text.is_empty())) {
					OPCODE_BREAK;
				}
#endif
				if (!has_next) {
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				} else {
					ip += 5; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_BEGIN_RANGE) {
				CHECK_SPACE(6);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(from_ptr, 1);
				GET_VARIANT_PTR(to_ptr, 2);
				GET_VARIANT_PTR(step_ptr, 3);

				int64_t from = *VariantInternal::get_int(from_ptr);
				int64_t to = *VariantInternal::get_int(to_ptr);
				int64_t step = *VariantInternal::get_int(step_ptr);

				VariantInternal::initialize(counter, Variant::INT);
				*VariantInternal::get_int(counter) = from;

				bool do_continue = from == to ? false : (from < to ? step > 0 : step < 0);

				if (do_continue) {
					GET_VARIANT_PTR(iterator, 4);
					VariantInternal::initialize(iterator, Variant::INT);
					*VariantInternal::get_int(iterator) = from;

					// Skip regular iterate.
					ip += 7;
				} else {
					// Jump to end of loop.
					int jumpto = _code_ptr[ip + 6];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto;
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				if (container->get_type() == Variant::ARRAY && likely(counter->get_type() == Variant::INT)) {
					const Vector<Variant> &elements = ArrayInternal::get_elements(*VariantInternal::get_array((const Variant *)container));
					const int64_t next = *VariantInternal::get_int((const Variant *)counter) + 1;
					if (next >= elements.size()) {
						ip += 5; // Finished.
					} else {
						*VariantInternal::get_int(counter) = next;
						_prefetch_next_element(elements, next);
						GET_VARIANT_PTR(iterator, 2);
						_assign_element(iterator, elements.ptr()[next]);

						int jumpto = _code_ptr[ip + 4];
						GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
						ip = _code_ptr + jumpto; // Loop again.
					}
					DISPATCH_OPCODE;
				}

				bool valid;
				if (!container->iter_next(*counter, valid)) {
#ifdef DEBUG_ENABLED
					if (!valid) {
						err_text = "Unable to iterate on object of type '" + Variant::get_type_name(container->get_type()) + "' (type changed since first iteration?).";
						OPCODE_BREAK;
					}
#endif
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);

					*iterator = container->iter_get(*counter, valid);
#ifdef DEBUG_ENABLED
					if (!valid) {
						err_text = "Unable to obtain iterator object of type '" + Variant::get_type_name(container->get_type()) + "' (but was obtained on first iteration?).";
						OPCODE_BREAK;
					}
#endif
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_INT) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				int64_t size = *VariantInternal::get_int(container);
				int64_t *count = VariantInternal::get_int(counter);

				(*count)++;

				if (*count >= size) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_int(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_FLOAT) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				double size = *VariantInternal::get_float(container);
				double *count = VariantInternal::get_float(counter);

				(*count)++;

				if (*count >= size) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_float(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_VECTOR2) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector2 *bounds = VariantInternal::get_vector2((const Variant *)container);
				double *count = VariantInternal::get_float(counter);

				(*count)++;

				if (*count >= bounds->y) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_float(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_VECTOR2I) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector2i *bounds = VariantInternal::get_vector2i((const Variant *)container);
				int64_t *count = VariantInternal::get_int(counter);

				(*count)++;

				if (*count >= bounds->y) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_int(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_VECTOR3) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector3 *bounds = VariantInternal::get_vector3((const Variant *)container);
				double *count = VariantInternal::get_float(counter);

				*count += bounds->z;

				if ((bounds->z < 0 && *count <= bounds->y) || (bounds->z > 0 && *count >= bounds->y)) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_float(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_VECTOR3I) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector3i *bounds = VariantInternal::get_vector3i((const Variant *)container);
				int64_t *count = VariantInternal::get_int(counter);

				*count += bounds->z;

				if ((bounds->z < 0 && *count <= bounds->y) || (bounds->z > 0 && *count >= bounds->y)) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_int(iterator) = *count;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_STRING) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const String *str = VariantInternal::get_string((const Variant *)container);
				int64_t *idx = VariantInternal::get_int(counter);
				(*idx)++;

				if (*idx >= str->length()) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*VariantInternal::get_string(iterator) = str->substr(*idx, 1);

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_DICTIONARY) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Dictionary *dict = VariantInternal::get_dictionary((const Variant *)container);
				const Variant *next = dict->next(counter);

				if (!next) {
					ip += 5; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 2);
					*counter = *next;
					*iterator = *next;

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_ARRAY) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

				const Vector<Variant> &elements = ArrayInternal::get_elements(*VariantInternal::get_array((const Variant *)container));
				int64_t *idx = VariantInternal::get_int(counter);
				(*idx)++;

				if (*idx >= elements.size()) {
					ip += 5; // Finished.
				} else {
					_prefetch_next_element(elements, *idx);
					GET_VARIANT_PTR(iterator, 2);
					_assign_element(iterator, elements.ptr()[*idx]);

					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

#define OPCODE_ITERATE_PACKED_ARRAY(m_var_type, m_elem_type, m_get_func, m_var_ret_type, m_ret_type, m_ret_get_func) \
	OPCODE(OPCODE_ITERATE_PACKED_##m_var_type##_ARRAY) { \
		CHECK_SPACE(4); \
		GET_VARIANT_PTR(counter, 0); \
		GET_VARIANT_PTR(container, 1); \
		const Vector<m_elem_type> *array = VariantInternal::m_get_func((const Variant *)container); \
		int64_t *idx = VariantInternal::get_int(counter); \
		(*idx)++; \
		if (*idx >= array->size()) { \
			ip += 5; \
		} else { \
			GET_VARIANT_PTR(iterator, 2); \
			*VariantInternal::m_ret_get_func(iterator) = array->get(*idx); \
			int jumpto = _code_ptr[ip + 4]; \
			GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size); \
			ip = _code_ptr + jumpto; \
		} \
	} \
	DISPATCH_OPCODE;

#ifndef GDSCRIPT_SEPARATE_OPERATORS
			GDSCRIPT_PACKED_ARRAY_ITERATIONS(OPCODE_ITERATE_PACKED_ARRAY)
#endif

			OPCODE(OPCODE_ITERATE_OBJECT) {
				CHECK_SPACE(4);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(container, 1);

#ifdef DEBUG_ENABLED
				bool freed = false;
				Object *obj = container->get_validated_object_with_check(freed);
				if (freed) {
					err_text = "Trying to iterate on a previously freed object.";
					OPCODE_BREAK;
				} else if (!obj) {
					err_text = "Trying to iterate on a null value.";
					OPCODE_BREAK;
				}
#else
				Object *obj = *VariantInternal::get_object(container);
#endif

				GET_VARIANT_PTR(iterator, 2);

				const bool has_next = _iterate_object(obj, CoreStringName(_iter_next), container, counter, iterator, err_text);
#ifdef DEBUG_ENABLED
				if (unlikely(!err_text.is_empty())) {
					OPCODE_BREAK;
				}
#endif
				if (!has_next) {
					ip += 5; // Finished.
				} else {
					int jumpto = _code_ptr[ip + 4];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_ITERATE_RANGE) {
				CHECK_SPACE(5);

				GET_VARIANT_PTR(counter, 0);
				GET_VARIANT_PTR(to_ptr, 1);
				GET_VARIANT_PTR(step_ptr, 2);

				int64_t to = *VariantInternal::get_int(to_ptr);
				int64_t step = *VariantInternal::get_int(step_ptr);

				int64_t *count = VariantInternal::get_int(counter);

				*count += step;

				if ((step < 0 && *count <= to) || (step > 0 && *count >= to)) {
					ip += 6; // Finished.
				} else {
					GET_VARIANT_PTR(iterator, 3);
					*VariantInternal::get_int(iterator) = *count;

					int jumpto = _code_ptr[ip + 5];
					GD_ERR_BREAK(jumpto < 0 || jumpto > _code_size);
					ip = _code_ptr + jumpto; // Loop again.
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_STORE_GLOBAL) {
				CHECK_SPACE(3);
				int global_idx = _code_ptr[ip + 2];
				GD_ERR_BREAK(global_idx < 0 || global_idx >= GDScriptLanguage::get_singleton()->get_global_array_size());

				GET_VARIANT_PTR(dst, 0);
				*dst = GDScriptLanguage::get_singleton()->get_global_array()[global_idx];

				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_STORE_NAMED_GLOBAL) {
				CHECK_SPACE(3);
				int globalname_idx = _code_ptr[ip + 2];
				GD_ERR_BREAK(globalname_idx < 0 || globalname_idx >= _global_names_count);
				const StringName *globalname = &_global_names_ptr[globalname_idx];
				if (unlikely(!GDScriptLanguage::get_singleton()->get_named_globals_map().has(*globalname))) {
					err_text = vformat(R"(Trying to access non-existent autoload singleton "%s".)", *globalname);
					OPCODE_BREAK;
				}

				GET_VARIANT_PTR(dst, 0);
				*dst = GDScriptLanguage::get_singleton()->get_named_globals_map()[*globalname];

				ip += 3;
			}
			DISPATCH_OPCODE;

#ifdef DEBUG_ENABLED
			GDSCRIPT_TYPE_ADJUSTMENTS(OPCODE_OF_TYPE_ADJUSTMENT) {
				CHECK_SPACE(2);
				GET_VARIANT_PTR(arg, 0);
				_adjust_type(arg, (Opcode)_code_ptr[ip]);
				ip += 2;
			}
			DISPATCH_OPCODE;
#else
#define OPCODE_TYPE_ADJUST(m_v_type, m_c_type) \
	OPCODE(OPCODE_TYPE_ADJUST_##m_v_type) { \
		CHECK_SPACE(2); \
		GET_VARIANT_PTR(arg, 0); \
		VariantTypeAdjust<m_c_type>::adjust(arg); \
		ip += 2; \
	} \
	DISPATCH_OPCODE;

			GDSCRIPT_TYPE_ADJUSTMENTS(OPCODE_TYPE_ADJUST)
#endif

			OPCODE(OPCODE_ASSERT) {
				CHECK_SPACE(3);

#ifdef DEBUG_ENABLED
				GET_VARIANT_PTR(test, 0);
				const bool result = _is_true(test);

				if (!result) {
					String message_str;
					if (_code_ptr[ip + 2] != 0) {
						GET_VARIANT_PTR(message, 1);
						Variant message_var = *message;
						if (message->get_type() != Variant::NIL) {
							message_str = message_var;
						}
					}
					if (message_str.is_empty()) {
						err_text = "Assertion failed.";
					} else {
						err_text = "Assertion failed: " + message_str;
					}
					OPCODE_BREAK;
				}

#endif
				ip += 3;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_BREAKPOINT) {
#ifdef DEBUG_ENABLED
				if (EngineDebugger::is_active()) {
					GDScriptLanguage::get_singleton()->debug_break("Breakpoint Statement", true);
				}
#endif
				ip += 1;
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_LINE) {
				CHECK_SPACE(2);

				line = _code_ptr[ip + 1];
				ip += 2;

				if (EngineDebugger::is_active()) {
					// line
					bool do_break = false;

					if (unlikely(EngineDebugger::get_script_debugger()->get_lines_left() > 0)) {
						if (EngineDebugger::get_script_debugger()->get_depth() <= 0) {
							EngineDebugger::get_script_debugger()->set_lines_left(EngineDebugger::get_script_debugger()->get_lines_left() - 1);
						}
						if (EngineDebugger::get_script_debugger()->get_lines_left() <= 0) {
							do_break = true;
						}
					}

					if (EngineDebugger::get_script_debugger()->is_breakpoint(line, source)) {
						do_break = true;
					}

					if (unlikely(do_break)) {
						GDScriptLanguage::get_singleton()->debug_break("Breakpoint", true);
					}

					EngineDebugger::get_singleton()->line_poll();
				}
			}
			DISPATCH_OPCODE;

			OPCODE(OPCODE_END) {
#ifdef DEBUG_ENABLED
				exit_ok = true;
#endif
				OPCODE_BREAK;
			}

#if 0 // Enable for debugging.
			default: {
				err_text = "Illegal opcode " + itos(_code_ptr[ip]) + " at address " + itos(ip);
				OPCODE_BREAK;
			}
#endif
		}

		OPCODES_END
#ifdef DEBUG_ENABLED
		if (exit_ok) {
			OPCODE_OUT;
		}
		_print_script_error(p_instance, script, line, last_opcode, err_text);

		// Get a default return type in case of failure
		r_ret = _get_default_variant_for_data_type(return_type);
#endif

		OPCODE_OUT;
	}

	OPCODES_OUT
#ifdef DEBUG_ENABLED
	if (GDScriptLanguage::get_singleton()->profiling) {
		_profile_finished_call(function_start_time, function_call_time);
	}
#endif

	if (p_state && !awaited) {
		// This means we have finished executing a resumed function and it was not awaited again.
		// Exit function only after executing the remaining function states to preserve async call stack.
		// Postpone the function exiting and the call stack clearing until the last `await` is completed.
		// This ensures the call stack can be properly shown when using `await`, showing what resumed the function.

		// Signal the next function-state to resume.
		const Variant *args[1] = { &r_ret };
		p_state->completed.emit(args, 1);
	}

	GDScriptLanguage::get_singleton()->exit_function();

	// We deliberately avoid calling the destructor for `ADDR_STACK_CLASS`, since we initialized it
	// without incrementing any reference count that it might have.
	if (p_instance) {
		VariantInternal::destroy_object(&stack[ADDR_STACK_SELF]);
	}
	stack[ADDR_STACK_NIL].~Variant();

	for (int i = FIXED_ADDRESSES_MAX; i < _stack_size; i++) {
		stack[i].~Variant();
	}

	call_depth--;
}

#ifdef GDSCRIPT_SEPARATE_OPERATORS

// Each of these functions runs instructions until there's one that isn't part of it, and returns where that one is. They return null if the
// instruction failed or has to be done by the generic operator. The names of the variables are the ones used by the macros above.

#undef USE_GENERIC_OPERATOR
#define USE_GENERIC_OPERATOR \
	{ \
		r_state.stopped_at = ip; \
		r_state.failed = false; \
		return nullptr; \
	}

#ifdef DEBUG_ENABLED
#define OPERATORS_WHILE OPCODE_WHILE(_code_ptr.get_index(ip) < _code_size)
#define OPERATORS_DEBUG_VARIABLES \
	const size_t *variant_address_limits = r_state.variant_address_limits; \
	const GDScriptInstance *p_instance = r_state.instance; \
	String &err_text = *r_state.err_text;
#else
#define OPERATORS_WHILE OPCODE_WHILE(true)
#define OPERATORS_DEBUG_VARIABLES
#endif

// clang-format off

#define OPERATORS_BEGIN \
	GODOT_MSVC_WARNING_PUSH_AND_IGNORE(4458) /* Declaration hides class member. */ \
	const Code _code_ptr = { this->_code_ptr }; \
	GODOT_MSVC_WARNING_POP \
	OPERATORS_DEBUG_VARIABLES \
	OPERATORS_WHILE { \
		OPCODE_SWITCH(_code_ptr[ip]) {
// Lines and jumps are between most of the operators, so having to leave the function for them would take time.
#ifdef DEBUG_ENABLED
#define OPCODES_BETWEEN_OPERATORS \
			OPCODE(OPCODE_LINE) { \
				if (unlikely(EngineDebugger::is_active())) { \
					return ip; \
				} \
				CHECK_SPACE(2); \
				*r_state.line = _code_ptr[ip + 1]; \
				ip += 2; \
			} \
			DISPATCH_OPCODE; \
			OPCODE(OPCODE_JUMP) { \
				CHECK_SPACE(2); \
				const int to = _code_ptr[ip + 1]; \
				GD_ERR_BREAK(to < 0 || to > _code_size); \
				ip = _code_ptr + to; \
			} \
			DISPATCH_OPCODE;
#else // Lines usually aren't tracked.
#define OPCODES_BETWEEN_OPERATORS
#endif

#define OPERATORS_END \
			OPCODES_BETWEEN_OPERATORS \
			default: \
				return ip; \
		} \
		/* Only errors leave the switch. */ \
		r_state.stopped_at = ip; \
		r_state.failed = true; \
		return nullptr; \
	} \
	return ip;

int *GDScriptFunction::_run_typed_operators(int *ip, const uintptr_t *variant_addresses, OperatorsState &r_state) const {
	OPERATORS_BEGIN
	SEPARATE_ARITHMETIC_OPERATORS(OPCODES_FAST_ARITHMETIC)
	SEPARATE_INTEGER_DIVISION_OPERATORS(OPCODES_FAST_INTEGER_DIVISION)
	SEPARATE_COMPARISON_OPERATORS(OPCODES_FAST_COMPARISON)
	OPERATORS_END
}

int *GDScriptFunction::_run_untyped_operators(int *ip, const uintptr_t *variant_addresses, OperatorsState &r_state) const {
	OPERATORS_BEGIN
	SEPARATE_ARITHMETIC_OPERATORS(OPCODES_GUARDED_ARITHMETIC)
	SEPARATE_INTEGER_DIVISION_OPERATORS(OPCODES_GUARDED_INTEGER_DIVISION)
	SEPARATE_COMPARISON_OPERATORS(OPCODES_GUARDED_COMPARISON)
	GDSCRIPT_OBJECT_EQUALITY_OPERATORS(OPCODES_OBJECT_EQUALITY)
	OPERATORS_END
}

int *GDScriptFunction::_run_element_operators(int *ip, const uintptr_t *variant_addresses, OperatorsState &r_state) const {
	OPERATORS_BEGIN
	GDSCRIPT_STRING_CONCATENATIONS(OPCODES_STRING_CONCATENATION)
	GDSCRIPT_FAST_PACKED_ARRAYS(OPCODES_FAST_PACKED_ARRAY)
	GDSCRIPT_FAST_COMPONENTS(OPCODES_FAST_COMPONENT)
	GDSCRIPT_PACKED_ARRAY_ITERATIONS(OPCODE_ITERATE_BEGIN_PACKED_ARRAY)
	GDSCRIPT_PACKED_ARRAY_ITERATIONS(OPCODE_ITERATE_PACKED_ARRAY)
	OPERATORS_END
}

// clang-format on

#endif // GDSCRIPT_SEPARATE_OPERATORS
