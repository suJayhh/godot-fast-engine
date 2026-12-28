/**************************************************************************/
/*  gdscript_function.cpp                                                 */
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

#include "gdscript_function.h"

#include "gdscript.h"

#include "core/object/class_db.h"
#include "core/variant/array_internal.h"
#include "core/variant/variant_internal.h"
#include "scene/scene_string_names.h"

bool GDScriptDataType::_is_container_element_type(const ContainerTypeValidate &p_type, int p_index) const {
	if (p_index >= container_element_types.size()) {
		return false;
	}
	const GDScriptDataType &element_type = container_element_types[p_index];
	if (p_type.script.is_valid()) {
		return (element_type.kind == SCRIPT || element_type.kind == GDSCRIPT) && element_type.script_type == p_type.script.ptr();
	} else if (p_type.class_name != StringName()) {
		return element_type.kind == NATIVE && element_type.native_type == p_type.class_name;
	}
	return element_type.kind == BUILTIN && element_type.builtin_type == p_type.type;
}

bool GDScriptDataType::is_type(const Variant &p_variant, bool p_allow_implicit_conversion) const {
	switch (kind) {
		case VARIANT: {
			return true;
		} break;
		case BUILTIN: {
			Variant::Type var_type = p_variant.get_type();
			bool valid = builtin_type == var_type;
			if (valid && builtin_type == Variant::ARRAY && has_container_element_type(0)) {
				const ContainerTypeValidate &type = ArrayInternal::get_type(*VariantInternal::get_array(&p_variant));
				valid = type.type != Variant::NIL && _is_container_element_type(type, 0);
			} else if (valid && builtin_type == Variant::DICTIONARY && has_container_element_types()) {
				const Dictionary &dictionary = *VariantInternal::get_dictionary(&p_variant);
				const ContainerTypeValidate &key_type = dictionary.get_key_validator();
				const ContainerTypeValidate &value_type = dictionary.get_value_validator();
				valid = (key_type.type != Variant::NIL || value_type.type != Variant::NIL) &&
						(key_type.type == Variant::NIL || _is_container_element_type(key_type, 0)) &&
						(value_type.type == Variant::NIL || _is_container_element_type(value_type, 1));
			} else if (!valid && p_allow_implicit_conversion) {
				valid = Variant::can_convert_strict(var_type, builtin_type);
			}
			return valid;
		} break;
		case NATIVE: {
			if (p_variant.get_type() == Variant::NIL) {
				return true;
			}
			if (p_variant.get_type() != Variant::OBJECT) {
				return false;
			}

			bool was_freed = false;
			Object *obj = p_variant.get_validated_object_with_check(was_freed);
			if (!obj) {
				return !was_freed;
			}

			if (!ClassDB::is_parent_class(obj->get_class_name(), native_type)) {
				return false;
			}
			return true;
		} break;
		case SCRIPT:
		case GDSCRIPT: {
			if (p_variant.get_type() == Variant::NIL) {
				return true;
			}
			if (p_variant.get_type() != Variant::OBJECT) {
				return false;
			}

			bool was_freed = false;
			Object *obj = p_variant.get_validated_object_with_check(was_freed);
			if (!obj) {
				return !was_freed;
			}

			return GDScriptInstance::has_script(obj, script_type);
		} break;
	}
	return false;
}

/////////////////////

Variant GDScriptFunction::get_constant(int p_idx) const {
	ERR_FAIL_INDEX_V(p_idx, _constant_count, "<errconst>");
	return _constants_ptr[p_idx];
}

StringName GDScriptFunction::get_global_name(int p_idx) const {
	ERR_FAIL_INDEX_V(p_idx, _names_count, "<errgname>");
	return _global_names_ptr[p_idx];
}

struct _GDFKC {
	int order = 0;
	List<int> pos;
};

struct _GDFKCS {
	int order = 0;
	StringName id;
	int pos = 0;

	bool operator<(const _GDFKCS &p_r) const {
		return order < p_r.order;
	}
};

void GDScriptFunction::debug_get_stack_member_state(int p_line, List<Pair<StringName, int>> *r_stackvars) const {
	if (!locals_info) {
		return;
	}

	int oc = 0;
	HashMap<StringName, _GDFKC> sdmap;
	for (const StackDebug &sd : locals_info->stack_debug) {
		if (sd.line >= p_line) {
			break;
		}

		if (sd.added) {
			if (!sdmap.has(sd.identifier)) {
				_GDFKC d;
				d.order = oc++;
				d.pos.push_back(sd.pos);
				sdmap[sd.identifier] = d;

			} else {
				sdmap[sd.identifier].pos.push_back(sd.pos);
			}
		} else {
			ERR_CONTINUE(!sdmap.has(sd.identifier));

			sdmap[sd.identifier].pos.pop_back();
			if (sdmap[sd.identifier].pos.is_empty()) {
				sdmap.erase(sd.identifier);
			}
		}
	}

	List<_GDFKCS> stackpositions;
	for (const KeyValue<StringName, _GDFKC> &E : sdmap) {
		_GDFKCS spp;
		spp.id = E.key;
		spp.order = E.value.order;
		spp.pos = E.value.pos.back()->get();
		stackpositions.push_back(spp);
	}

	stackpositions.sort();

	for (_GDFKCS &E : stackpositions) {
		Pair<StringName, int> p;
		p.first = E.id;
		p.second = E.pos;
		r_stackvars->push_back(p);
	}
}

GDScriptFunction::GDScriptFunction() {
	name = "<anonymous>";
#ifdef DEBUG_ENABLED
	{
		MutexLock lock(GDScriptLanguage::get_singleton()->mutex);
		GDScriptLanguage::get_singleton()->function_list.add(&function_list);
	}
#endif
}

bool GDScriptFunction::InlineCache::_can_add() {
	// Stop trying when the entries can't be cached, or there are too many of them.
	const uint8_t misses = first.miss_count.load(std::memory_order_relaxed);
	if (misses >= MAX_MISSES) {
		return false;
	}
	first.miss_count.store(misses + 1, std::memory_order_relaxed);
	return true;
}

bool GDScriptFunction::InlineCache::_make_key(const Object *p_object, Entry &r_entry, const GDScript *&r_script) {
	r_entry.native_type = &p_object->get_gdtype();
	r_script = nullptr;

	const ScriptInstance *script_instance = p_object->get_script_instance();
	if (!script_instance) {
		return true;
	}
	if (!script_instance->get_layout_id_ptr()) {
		return false; // Not a GDScript instance.
	}

	const GDScript *script = static_cast<const GDScriptInstance *>(script_instance)->script.ptr();
	if (!script->_use_layout()) {
		return false; // Likely in the middle of being reloaded.
	}

	r_entry.layout_id = script->layout_id;
	r_script = script;
	return true;
}

GDScriptFunction *GDScriptFunction::InlineCache::_find_function(const GDScript *p_script, const StringName &p_name) {
	for (const GDScript *script = p_script; script; script = script->base.ptr()) {
		GDScriptFunction *const *function = script->member_functions.getptr(p_name);
		if (function) {
			return *function;
		}
	}
	return nullptr;
}

void GDScriptFunction::InlineCache::Entry::_copy_from(const Entry &p_entry) {
	layout_id = p_entry.layout_id;
	native_type = p_entry.native_type;
	switch (p_entry.kind) {
		case SCRIPT_FUNCTION: {
			function = p_entry.function;
			function_code = function->_code_ptr;
		} break;
		case NATIVE_METHOD: {
			method = p_entry.method;
		} break;
		case STATIC_VARIABLE: {
			static_owner = p_entry.static_owner;
		} break;
		case MEMBER_VARIABLE:
		case MEMBER_CALLABLE:
		case MEMBER_SIGNAL:
			break;
	}
	member_index = p_entry.member_index;
	kind = p_entry.kind;
	value_type = p_entry.value_type;
}

static BinaryMutex inline_cache_mutex; // Only for adding entries.

void GDScriptFunction::InlineCache::_add(const Entry &p_entry) {
	MutexLock lock(inline_cache_mutex);

	if (!first.is_set.load(std::memory_order_relaxed)) {
		first._copy_from(p_entry);
		first.is_set.store(true, std::memory_order_release);
		return;
	}

	int count = 0;
	for (const Entry *entry = &first; entry; entry = entry->next.load(std::memory_order_relaxed)) {
		if (entry->layout_id == p_entry.layout_id && entry->native_type == p_entry.native_type) {
			return; // Another thread has just added it.
		}
		count++;
	}
	if (count >= MAX_ENTRIES) {
		return;
	}

	Entry *new_entry = memnew(Entry);
	new_entry->_copy_from(p_entry);
	new_entry->next.store(first.next.load(std::memory_order_relaxed), std::memory_order_relaxed);
	first.next.store(new_entry, std::memory_order_release);
}

void GDScriptFunction::InlineCache::add_get(const Object *p_object, const StringName &p_name) {
	if (!_can_add()) {
		return;
	}

	Entry entry;
	const GDScript *script;
	if (!_make_key(p_object, entry, script)) {
		return;
	}

	// This has to match what `Object::get()` and `GDScriptInstance::get()` do.
	if (script) {
		const GDScript::MemberInfo *member = script->member_indices.getptr(p_name);
		if (member) {
			if (member->getter) {
				entry.kind = Entry::SCRIPT_FUNCTION;
				entry.function = _find_function(script, member->getter);
				if (!entry.function) {
					return;
				}
			} else {
				entry.kind = Entry::MEMBER_VARIABLE;
				entry.member_index = member->index;
			}
			_add(entry);
			return;
		}

		for (const GDScript *check = script; check; check = check->base.ptr()) {
			if (check->constants.has(p_name) || check->static_variables_indices.has(p_name)) {
				return;
			}
			if (check->_signals.has(p_name)) {
				entry.kind = Entry::MEMBER_SIGNAL;
				_add(entry);
				return;
			}
			if (check->member_functions.has(p_name)) {
				if (!check->rpc_config.has(p_name)) {
					entry.kind = Entry::MEMBER_CALLABLE;
					_add(entry);
				}
				return;
			}
			if (check->subclasses.has(p_name) || check->member_functions.has(GDScriptLanguage::get_singleton()->strings._get)) {
				return;
			}
		}
	}

	entry.kind = Entry::NATIVE_METHOD;
	entry.method = _get_native_getter(p_object, p_name);
	if (entry.method) {
		_add(entry);
		return;
	}

	// Signals and methods of the native class. Names that also belong to something else are left to `ClassDB::get_property()`.
	const StringName &native_name = p_object->get_class_name();
	if (p_object->is_extension_instance() || ClassDB::has_property(native_name, p_name) || ClassDB::has_integer_constant(native_name, p_name)) {
		return;
	}
	const bool is_signal = ClassDB::has_signal(native_name, p_name);
	if (is_signal != ClassDB::has_method(native_name, p_name)) {
		entry.kind = is_signal ? Entry::MEMBER_SIGNAL : Entry::MEMBER_CALLABLE;
		_add(entry);
	}
}

void GDScriptFunction::InlineCache::add_set(const Object *p_object, const StringName &p_name) {
	if (!_can_add()) {
		return;
	}

	Entry entry;
	const GDScript *script;
	if (!_make_key(p_object, entry, script)) {
		return;
	}

	// This has to match what `Object::set()` and `GDScriptInstance::set()` do.
	if (script) {
		const GDScript::MemberInfo *member = script->member_indices.getptr(p_name);
		if (member) {
			if (member->data_type.has_type()) {
				if (member->data_type.kind != GDScriptDataType::BUILTIN || member->data_type.has_container_element_types()) {
					return; // Needs a proper check.
				}
				entry.value_type = member->data_type.builtin_type;
			}

			if (member->setter) {
				entry.kind = Entry::SCRIPT_FUNCTION;
				entry.function = _find_function(script, member->setter);
				if (!entry.function) {
					return;
				}
			} else {
				entry.kind = Entry::MEMBER_VARIABLE;
				entry.member_index = member->index;
			}
			_add(entry);
			return;
		}

		for (const GDScript *check = script; check; check = check->base.ptr()) {
			if (check->static_variables_indices.has(p_name) || check->member_functions.has(GDScriptLanguage::get_singleton()->strings._set)) {
				return;
			}
		}
	}

	entry.kind = Entry::NATIVE_METHOD;
	entry.method = _get_native_setter(p_object, p_name);
	if (entry.method) {
		entry.value_type = entry.method->get_argument_type(0);
		_add(entry);
	}
}

bool GDScriptFunction::InlineCache::_find_call(const Object *p_object, const StringName &p_name, Entry &r_entry) {
	if (p_object->has_custom_callp() || p_name == CoreStringName(free_)) {
		return false;
	}

	const GDScript *script;
	if (!_make_key(p_object, r_entry, script)) {
		return false;
	}

	// This has to match what `Object::callp()` and `GDScriptInstance::callp()` do.
	if (script) {
		if (p_name == SceneStringName(_ready)) {
			return false;
		}

		r_entry.function = _find_function(script, p_name);
		if (r_entry.function) {
			r_entry.kind = Entry::SCRIPT_FUNCTION;
			return true;
		}
	}

	if (p_object->is_extension_instance()) {
		return false; // Can go away if the extension is reloaded.
	}
	r_entry.kind = Entry::NATIVE_METHOD;
	r_entry.method = ClassDB::get_method(p_object->get_class_name(), p_name);
	return r_entry.method != nullptr;
}

void GDScriptFunction::InlineCache::add_call(const Object *p_object, const StringName &p_name) {
	if (!_can_add()) {
		return;
	}

	Entry entry;
	if (_find_call(p_object, p_name, entry)) {
		_add(entry);
	}
}

void GDScriptFunction::InlineCache::add_callable(const Object *p_object, const StringName &p_method) {
	if (!_can_add()) {
		return;
	}

	Entry found;
	if (!_find_call(p_object, p_method, found)) {
		return;
	}

	MutexLock lock(inline_cache_mutex);

	const CallableEntry *old_first = first_callable.load(std::memory_order_relaxed);
	int count = 0;
	for (const CallableEntry *entry = old_first; entry; entry = static_cast<const CallableEntry *>(entry->next.load(std::memory_order_relaxed))) {
		if (entry->layout_id == found.layout_id && entry->native_type == found.native_type && entry->callable_method == p_method) {
			return; // Another thread has just added it.
		}
		count++;
	}
	if (count >= MAX_ENTRIES) {
		return;
	}

	CallableEntry *new_entry = memnew(CallableEntry);
	new_entry->_copy_from(found);
	new_entry->callable_method = p_method;
	new_entry->next.store(old_first, std::memory_order_relaxed);
	first_callable.store(new_entry, std::memory_order_release);
}

void GDScriptFunction::InlineCache::add_class_call(const GDScript *p_script, const StringName &p_name) {
	if (!_can_add() || p_name == CoreStringName(free_) || !p_script->_use_layout()) {
		return;
	}

	// This has to match what `GDScript::callp()` does.
	Entry entry;
	entry.layout_id = p_script->layout_id;
	entry.function = _find_function(p_script, p_name);
	if (entry.function) {
		if (!entry.function->is_static()) {
			return;
		}
		entry.kind = Entry::SCRIPT_FUNCTION;
	} else {
		entry.kind = Entry::NATIVE_METHOD;
		entry.method = ClassDB::get_method(GDScript::get_class_static(), p_name);
		if (!entry.method) {
			return;
		}
	}
	_add(entry);
}

bool GDScriptFunction::InlineCache::add_static_variable(const GDScript *p_script, const StringName &p_name, bool p_set) {
	if (!p_script->_use_layout()) {
		return false;
	}

	// This has to match what `GDScript::_get()` and `GDScript::_set()` do.
	for (const GDScript *check = p_script; check; check = check->base.ptr()) {
		const GDScript::MemberInfo *member = check->static_variables_indices.getptr(p_name);
		if (!member) {
			if (!p_set && (check->constants.has(p_name) || check->member_functions.has(p_name) || check->subclasses.has(p_name))) {
				return false;
			}
			continue;
		}

		Entry entry;
		if (p_set) {
			if (member->setter) {
				return false;
			}
			if (member->data_type.has_type()) {
				if (member->data_type.kind != GDScriptDataType::BUILTIN || member->data_type.has_container_element_types()) {
					return false; // Needs a proper check.
				}
				entry.value_type = member->data_type.builtin_type;
			}
		} else if (member->getter || check->constants.has(p_name)) {
			return false;
		}

		// `Object::get()` and `Object::set()` look for members of the native class first, which is the one of the script itself.
		const StringName &native_name = GDScript::get_class_static();
		if (p_name == CoreStringName(script) || p_name == CoreStringName(free_) || ClassDB::has_property(native_name, p_name) ||
				ClassDB::has_method(native_name, p_name) || ClassDB::has_signal(native_name, p_name) || ClassDB::has_integer_constant(native_name, p_name)) {
			return false;
		}

		if (_can_add()) {
			entry.layout_id = p_script->layout_id;
			entry.kind = Entry::STATIC_VARIABLE;
			entry.static_owner = const_cast<GDScript *>(check);
			entry.member_index = member->index;
			_add(entry);
		}
		return true;
	}
	return false;
}

void GDScriptFunction::InlineCache::add_super_call(const GDScript *p_script, const StringName &p_name) {
	if (!_can_add() || !p_script->_use_layout()) {
		return;
	}

	Entry entry;
	entry.layout_id = p_script->layout_id;
	entry.function = _find_function(p_script->base.ptr(), p_name);
	if (entry.function) {
		entry.kind = Entry::SCRIPT_FUNCTION;
	} else {
		const GDScript *root = p_script;
		while (root->base.is_valid()) {
			root = root->base.ptr();
		}
		if (root->native.is_null() || p_name == GDScriptLanguage::get_singleton()->strings._init) {
			return;
		}
		const StringName &native_class = root->native->get_name();
		const ClassDB::APIType api_type = ClassDB::get_api_type(native_class);
		if (api_type == ClassDB::API_EXTENSION || api_type == ClassDB::API_EDITOR_EXTENSION) {
			return; // Can go away if the extension is reloaded.
		}
		entry.kind = Entry::NATIVE_METHOD;
		entry.method = ClassDB::get_method(native_class, p_name);
		if (!entry.method) {
			return;
		}
	}
	_add(entry);
}

// Whether there's nothing special about passing a value of this type to a validated call.
static bool _is_plain_value_type(Variant::Type p_type) {
	return p_type != Variant::NIL && p_type < Variant::OBJECT;
}

MethodBind *GDScriptFunction::InlineCache::_get_native_getter(const Object *p_object, const StringName &p_name) {
	if (p_object->is_extension_instance()) {
		return nullptr; // Extensions can handle properties on their own, and can also be reloaded.
	}
	MethodBind *method = ClassDB::get_property_getter_bind(p_object->get_class_name(), p_name);
	if (!method || method->is_vararg() || method->is_static() || method->get_argument_count() != 0 || !method->has_return() || !_is_plain_value_type(method->get_argument_type(-1))) {
		return nullptr;
	}
	return method;
}

MethodBind *GDScriptFunction::InlineCache::_get_native_setter(const Object *p_object, const StringName &p_name) {
	if (p_object->is_extension_instance()) {
		return nullptr; // Extensions can handle properties on their own, and can also be reloaded.
	}
	MethodBind *method = ClassDB::get_property_setter_bind(p_object->get_class_name(), p_name);
	if (!method || method->is_vararg() || method->is_static() || method->get_argument_count() != 1 || method->has_return() || !_is_plain_value_type(method->get_argument_type(0))) {
		return nullptr;
	}
	return method;
}

void GDScriptFunction::InlineCache::add_get_native(const Object *p_object, const StringName &p_name) {
	if (!_can_add()) {
		return;
	}

	Entry entry;
	entry.native_type = &p_object->get_gdtype();
	entry.kind = Entry::NATIVE_METHOD;
	entry.method = _get_native_getter(p_object, p_name);
	if (entry.method) {
		_add(entry);
	}
}

void GDScriptFunction::InlineCache::add_set_native(const Object *p_object, const StringName &p_name) {
	if (!_can_add()) {
		return;
	}

	Entry entry;
	entry.native_type = &p_object->get_gdtype();
	entry.kind = Entry::NATIVE_METHOD;
	entry.method = _get_native_setter(p_object, p_name);
	if (entry.method) {
		entry.value_type = entry.method->get_argument_type(0);
		_add(entry);
	}
}

void GDScriptFunction::InlineCache::add_builtin_method(Variant::Type p_type, const StringName &p_name, int p_argcount) {
	if (!_can_add()) {
		return;
	}

	if (!Variant::has_builtin_method(p_type, p_name) || Variant::is_builtin_method_vararg(p_type, p_name) || Variant::is_builtin_method_static(p_type, p_name)) {
		return;
	}

	const int argument_count = Variant::get_builtin_method_argument_count(p_type, p_name);
	const Vector<Variant> last_arguments = Variant::get_builtin_method_default_arguments(p_type, p_name);
	const int missing_count = argument_count - p_argcount;
	if (missing_count < 0 || missing_count > last_arguments.size() || argument_count > BuiltinMethod::MAX_ARGUMENTS) {
		return;
	}

	BuiltinMethod method;
	method.function = Variant::get_validated_builtin_method(p_type, p_name);
	method.base_type = p_type;
	method.return_type = Variant::get_builtin_method_return_type(p_type, p_name);
	method.argument_count = argument_count;
	for (int i = 0; i < argument_count; i++) {
		method.argument_types[i] = Variant::get_builtin_method_argument_type(p_type, p_name, i);
		if (method.argument_types[i] == Variant::OBJECT) {
			return; // The class has to be checked.
		}
	}
	for (int i = 0; i < missing_count; i++) {
		const Variant &value = last_arguments[last_arguments.size() - missing_count + i];
		if (method.argument_types[p_argcount + i] != Variant::NIL && method.argument_types[p_argcount + i] != value.get_type()) {
			return; // Would have to be converted.
		}
		method.missing_arguments.push_back(value);
	}

	static BinaryMutex mutex;
	MutexLock lock(mutex);

	const BuiltinMethod *old_first = first_builtin_method.load(std::memory_order_relaxed);
	int count = 0;
	for (const BuiltinMethod *E = old_first; E; E = E->next) {
		if (E->base_type == p_type) {
			return; // Either it doesn't work with these arguments, or another thread has just added it.
		}
		count++;
	}
	if (count >= MAX_ENTRIES) {
		return;
	}

	method.next = old_first;
	first_builtin_method.store(memnew(BuiltinMethod(method)), std::memory_order_release);
}

GDScriptFunction::InlineCache::~InlineCache() {
	const BuiltinMethod *method = first_builtin_method.load(std::memory_order_relaxed);
	while (method) {
		const BuiltinMethod *next = method->next;
		memdelete(const_cast<BuiltinMethod *>(method));
		method = next;
	}

	const Entry *entry = first.next.load(std::memory_order_relaxed);
	while (entry) {
		const Entry *next = entry->next.load(std::memory_order_relaxed);
		memdelete(const_cast<Entry *>(entry));
		entry = next;
	}

	const CallableEntry *callable_entry = first_callable.load(std::memory_order_relaxed);
	while (callable_entry) {
		const CallableEntry *next = static_cast<const CallableEntry *>(callable_entry->next.load(std::memory_order_relaxed));
		memdelete(const_cast<CallableEntry *>(callable_entry));
		callable_entry = next;
	}
}

// Moves what's read while running the function to a single block of memory. These are lots of small pieces which are rarely
// in the CPU cache if there are many functions, and having them side by side makes it possible to load several of them at once.
void GDScriptFunction::_set_tables(const Tables &p_tables, int p_inline_caches_count) {
	_code_size = p_tables.code.size();
	_constant_count = p_tables.constants.size();
	_names_count = p_tables.global_names.size() + p_tables.constant_names.size();
	_lambdas_count = p_tables.lambdas.size();
	_temporary_slots_count = p_tables.temporary_slots.size();
	_default_arg_count = MAX(0, p_tables.default_arguments.size() - 1);
	_inline_caches_count = p_inline_caches_count;
#ifdef DEBUG_ENABLED
	_global_names_count = p_tables.global_names.size();
	_operator_funcs_count = p_tables.operator_funcs.size();
	_setters_count = p_tables.setters.size();
	_getters_count = p_tables.getters.size();
	_keyed_setters_count = p_tables.keyed_setters.size();
	_keyed_getters_count = p_tables.keyed_getters.size();
	_indexed_setters_count = p_tables.indexed_setters.size();
	_indexed_getters_count = p_tables.indexed_getters.size();
	_builtin_methods_count = p_tables.builtin_methods.size();
	_constructors_count = p_tables.constructors.size();
	_utilities_count = p_tables.utilities.size();
	_utility_handles_count = p_tables.utility_handles.size();
	_gds_utilities_count = p_tables.gds_utilities.size();
	_methods_count = p_tables.methods.size();
#endif

	// Most of the functions don't have many arguments and temporaries. What begins running the function needs these, so they're next to the rest of that.
	const bool few_arguments = p_tables.argument_fast_types.size() <= std_size(_few_argument_fast_types);
	if (few_arguments) {
		for (uint32_t i = 0; i < p_tables.argument_fast_types.size(); i++) {
			_few_argument_fast_types[i] = p_tables.argument_fast_types[i];
		}
		_argument_fast_types_ptr = _few_argument_fast_types;
	}
	const bool few_temporary_slots = p_tables.temporary_slots.size() <= std_size(_few_temporary_slots);
	if (few_temporary_slots) {
		for (uint32_t i = 0; i < p_tables.temporary_slots.size(); i++) {
			_few_temporary_slots[i] = p_tables.temporary_slots[i];
		}
		_temporary_slots_ptr = _few_temporary_slots;
	}

	constexpr size_t CACHE_LINE_SIZE = 64;
	uint8_t *block = nullptr;
	size_t offset = 0;

	const auto reserve = [&offset](size_t p_size, size_t p_alignment) {
		const size_t start = Memory::get_aligned_address(offset, p_alignment);
		offset = start + p_size;
		return start;
	};
	const auto copy_table = [&](const auto &p_table, auto *&r_ptr) {
		using Element = std::remove_const_t<std::remove_reference_t<decltype(*p_table.ptr())>>;
		const size_t start = reserve(p_table.size() * sizeof(Element), alignof(Element));
		if (block && !p_table.is_empty()) {
			Element *elements = reinterpret_cast<Element *>(block + start);
			for (decltype(p_table.size()) i = 0; i < p_table.size(); i++) {
				memnew_placement(&elements[i], Element(p_table[i]));
			}
			r_ptr = elements;
		}
	};
	const auto copy_everything = [&]() {
		copy_table(p_tables.code, _code_ptr);
		copy_table(p_tables.constants, _constants_ptr);
		copy_table(p_tables.operator_funcs, _operator_funcs_ptr);
		copy_table(p_tables.constructors, _constructors_ptr);
		copy_table(p_tables.utilities, _utilities_ptr);
		copy_table(p_tables.builtin_methods, _builtin_methods_ptr);
		copy_table(p_tables.methods, _methods_ptr);
		copy_table(p_tables.setters, _setters_ptr);
		copy_table(p_tables.getters, _getters_ptr);
		copy_table(p_tables.keyed_setters, _keyed_setters_ptr);
		copy_table(p_tables.keyed_getters, _keyed_getters_ptr);
		copy_table(p_tables.indexed_setters, _indexed_setters_ptr);
		copy_table(p_tables.indexed_getters, _indexed_getters_ptr);
		copy_table(p_tables.utility_handles, _utility_handles_ptr);
		copy_table(p_tables.gds_utilities, _gds_utilities_ptr);
		copy_table(p_tables.lambdas, _lambdas_ptr);
		copy_table(p_tables.default_arguments, _default_arg_ptr);
		if (!few_temporary_slots) {
			copy_table(p_tables.temporary_slots, _temporary_slots_ptr);
		}
		if (!few_arguments) {
			copy_table(p_tables.argument_fast_types, _argument_fast_types_ptr);
		}
		copy_table(p_tables.global_names, _global_names_ptr);
		const StringName *constant_names = nullptr;
		copy_table(p_tables.constant_names, constant_names);
		if (!_global_names_ptr) {
			_global_names_ptr = constant_names;
		}

		static_assert(sizeof(InlineCache) == CACHE_LINE_SIZE || sizeof(void *) != 8);
		const int cache_count = _get_allocated_inline_cache_count();
		const size_t caches_start = reserve(cache_count * sizeof(InlineCache), CACHE_LINE_SIZE);
		if (block && _inline_caches_count) {
			_inline_caches_ptr = reinterpret_cast<InlineCache *>(block + caches_start);
			for (int i = 0; i < cache_count; i++) {
				memnew_placement(&_inline_caches_ptr[i], InlineCache);
			}
		}
	};

	copy_everything(); // Only finds out the size.
	if (offset == 0) {
		return;
	}
	_data_block = Memory::alloc_aligned_static(offset, CACHE_LINE_SIZE);
	block = static_cast<uint8_t *>(_data_block);
	CRASH_COND_MSG(!block, "Out of memory");
	offset = 0;
	copy_everything();
}

GDScriptFunction::~GDScriptFunction() {
	get_script()->member_functions.erase(name);

	for (int i = 0; i < _lambdas_count; i++) {
		memdelete(_lambdas_ptr[i]);
	}

	for (int i = 0; i < argument_types.size(); i++) {
		argument_types.write[i].script_type_ref = Ref<Script>();
	}
	return_type.script_type_ref = Ref<Script>();

#ifdef DEBUG_ENABLED
	{
		MutexLock lock(GDScriptLanguage::get_singleton()->mutex);
		GDScriptLanguage::get_singleton()->function_list.remove(&function_list);
	}
#endif

	if (locals_info) {
		memdelete(locals_info);
	}

	// This has to be the last thing, as a constant can be what's keeping the script alive, and the lambdas still need it.
	if (_data_block) {
		for (int i = 0; i < _get_allocated_inline_cache_count(); i++) {
			_inline_caches_ptr[i].~InlineCache();
		}
		for (int i = 0; i < _constant_count; i++) {
			_constants_ptr[i].~Variant();
		}
		for (int i = 0; i < _names_count; i++) {
			_global_names_ptr[i].~StringName();
		}
		Memory::free_aligned_static(_data_block);
	}
}

/////////////////////

Variant GDScriptFunctionState::_signal_callback(const Variant **p_args, int p_argcount, Callable::CallError &r_error) {
	Variant arg;
	r_error.error = Callable::CallError::CALL_OK;

	if (p_argcount == 0) {
		r_error.error = Callable::CallError::CALL_ERROR_TOO_FEW_ARGUMENTS;
		r_error.expected = 1;
		return Variant();
	} else if (p_argcount == 1) {
		//noooneee
	} else if (p_argcount == 2) {
		arg = *p_args[0];
	} else {
		Array extra_args;
		for (int i = 0; i < p_argcount - 1; i++) {
			extra_args.push_back(*p_args[i]);
		}
		arg = extra_args;
	}

	Ref<GDScriptFunctionState> self = *p_args[p_argcount - 1];

	if (self.is_null()) {
		r_error.error = Callable::CallError::CALL_ERROR_INVALID_ARGUMENT;
		r_error.argument = p_argcount - 1;
		r_error.expected = Variant::OBJECT;
		return Variant();
	}

	return resume(arg);
}

bool GDScriptFunctionState::is_valid(bool p_extended_check) const {
	if (function == nullptr) {
		return false;
	}

	if (p_extended_check) {
		MutexLock lock(GDScriptLanguage::get_singleton()->mutex);

		// Script gone?
		if (!scripts_list.in_list()) {
			return false;
		}
		// Class instance gone? (if not static function)
		if (state.instance && !instances_list.in_list()) {
			return false;
		}
	}

	return true;
}

Variant GDScriptFunctionState::resume(const Variant &p_arg) {
	ERR_FAIL_NULL_V(function, Variant());
	{
		MutexLock lock(GDScriptLanguage::singleton->mutex);

		if (!scripts_list.in_list()) {
#ifdef DEBUG_ENABLED
			ERR_FAIL_V_MSG(Variant(), "Resumed function '" + state.function_name + "()' after await, but script is gone. At script: " + state.script_path + ":" + itos(state.line));
#else
			return Variant();
#endif
		}
		if (state.instance && !instances_list.in_list()) {
#ifdef DEBUG_ENABLED
			ERR_FAIL_V_MSG(Variant(), "Resumed function '" + state.function_name + "()' after await, but class instance is gone. At script: " + state.script_path + ":" + itos(state.line));
#else
			return Variant();
#endif
		}
		// Do these now to avoid locking again after the call.
		scripts_list.remove_from_list();
		instances_list.remove_from_list();
	}

	state.result = p_arg;
	Callable::CallError err;
	Variant ret = function->call(nullptr, nullptr, 0, err, &state);

	function = nullptr; // Cleaned up.
	state.result = Variant();

	return ret;
}

void GDScriptFunctionState::_clear_stack() {
	if (state.stack_size) {
		Variant *stack = (Variant *)state.stack.ptr();
		// First `GDScriptFunction::FIXED_ADDRESSES_MAX` stack addresses are special
		// and not copied to the state, so we skip them here.
		for (int i = GDScriptFunction::FIXED_ADDRESSES_MAX; i < state.stack_size; i++) {
			stack[i].~Variant();
		}
		state.stack_size = 0;
	}
}

void GDScriptFunctionState::_clear_connections() {
	List<Object::Connection> conns;
	get_signals_connected_to_this(&conns);

	for (Object::Connection &c : conns) {
		c.signal.disconnect(c.callable);
	}
}

void GDScriptFunctionState::_bind_methods() {
	ClassDB::bind_method(D_METHOD("resume", "arg"), &GDScriptFunctionState::resume, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("is_valid", "extended_check"), &GDScriptFunctionState::is_valid, DEFVAL(false));
	ClassDB::bind_vararg_method(METHOD_FLAGS_DEFAULT, "_signal_callback", &GDScriptFunctionState::_signal_callback, MethodInfo("_signal_callback"));

	ADD_SIGNAL(MethodInfo("completed", PropertyInfo(Variant::NIL, "result", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_NIL_IS_VARIANT)));
}

bool GDScriptFunctionStateCallable::compare_equal(const CallableCustom *p_a, const CallableCustom *p_b) {
	return static_cast<const GDScriptFunctionStateCallable *>(p_a)->state == static_cast<const GDScriptFunctionStateCallable *>(p_b)->state;
}

bool GDScriptFunctionStateCallable::compare_less(const CallableCustom *p_a, const CallableCustom *p_b) {
	return static_cast<const GDScriptFunctionStateCallable *>(p_a)->state.ptr() < static_cast<const GDScriptFunctionStateCallable *>(p_b)->state.ptr();
}

uint32_t GDScriptFunctionStateCallable::hash() const {
	return hash_one_uint64((uint64_t)state.ptr());
}

String GDScriptFunctionStateCallable::get_as_text() const {
	return state->get_class() + "::_signal_callback";
}

StringName GDScriptFunctionStateCallable::get_method() const {
	return SNAME("_signal_callback");
}

void GDScriptFunctionStateCallable::get_bound_arguments(Vector<Variant> &r_arguments) const {
	r_arguments.push_back(state);
}

void GDScriptFunctionStateCallable::call(const Variant **p_arguments, int p_argcount, Variant &r_return_value, Callable::CallError &r_call_error) const {
	r_call_error.error = Callable::CallError::CALL_OK;

	// This may be the last reference, and the signal gets disconnected.
	Ref<GDScriptFunctionState> resumed_state = state;

	if (p_argcount == 0) {
		r_return_value = resumed_state->resume(Variant());
	} else if (p_argcount == 1) {
		r_return_value = resumed_state->resume(*p_arguments[0]);
	} else {
		Array extra_args;
		for (int i = 0; i < p_argcount; i++) {
			extra_args.push_back(*p_arguments[i]);
		}
		r_return_value = resumed_state->resume(extra_args);
	}
}

GDScriptFunctionState::GDScriptFunctionState() :
		scripts_list(this),
		instances_list(this) {
}

GDScriptFunctionState::~GDScriptFunctionState() {
	{
		MutexLock lock(GDScriptLanguage::singleton->mutex);
		scripts_list.remove_from_list();
		instances_list.remove_from_list();
		_clear_stack();
	}
}
