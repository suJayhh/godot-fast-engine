/**************************************************************************/
/*  string_name.cpp                                                       */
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

#include "string_name.h"

#include "core/os/mutex.h"
#include "core/os/os.h"
#include "core/string/print_string.h"
#include "core/templates/paged_allocator.h"

struct StringName::Table {
	constexpr static uint32_t TABLE_BITS = 16;
	constexpr static uint32_t TABLE_LEN = 1 << TABLE_BITS;
	constexpr static uint32_t TABLE_MASK = TABLE_LEN - 1;

	static inline std::atomic<_Data *> table[TABLE_LEN];
	static inline BinaryMutex mutex;
	static inline PagedAllocator<_Data> allocator;
	static inline _Data *freed = nullptr; // Linked by `prev`.

	// Since `find()` doesn't lock, it may be looking at a name while it's freed.
	// Hence, the memory of freed names is only reused for other names, without constructing them again.
	static _Data *alloc() {
		_Data *data = freed;
		if (data) {
			freed = data->prev;
			data->prev = nullptr;
			return data;
		}
		return allocator.alloc();
	}

	static void free(_Data *p_data) {
		p_data->name = String();
		p_data->prev = freed;
		freed = p_data;
	}

	template <typename T>
	static _Data *find(uint32_t p_hash, const T &p_name);
	template <typename T>
	static _Data *find_or_create(uint32_t p_hash, const T &p_name, bool p_static);
};

// Finds an existing name without locking, and references it. Even when it exists, it may not find it if other names are created or
// freed in the meantime.
template <typename T>
StringName::_Data *StringName::Table::find(uint32_t p_hash, const T &p_name) {
	constexpr int MAX_STEPS = 32; // In case that the list changes all the time.

	_Data *data = table[p_hash & TABLE_MASK].load(std::memory_order_acquire);
	for (int i = 0; data && i < MAX_STEPS; i++) {
		if (data->hash.load(std::memory_order_relaxed) == p_hash) {
			if (data->immortal.load(std::memory_order_acquire)) {
				if (data->name == p_name) {
					return data;
				}
			} else if (data->refcount.ref()) {
				// Now it can't be freed anymore, but it may have become another name before that.
				if (data->hash.load(std::memory_order_relaxed) == p_hash && data->name == p_name) {
					return data;
				}
				const StringName unreference(data);
				return nullptr;
			}
		}
		data = data->next.load(std::memory_order_acquire);
	}
	return nullptr;
}

template <typename T>
StringName::_Data *StringName::Table::find_or_create(uint32_t p_hash, const T &p_name, bool p_static) {
	const uint32_t idx = p_hash & TABLE_MASK;

	MutexLock lock(mutex);
	_Data *data = table[idx].load(std::memory_order_relaxed);
	while (data) {
		// compare hash first
		if (data->hash.load(std::memory_order_relaxed) == p_hash && data->name == p_name) {
			break;
		}
		data = data->next.load(std::memory_order_relaxed);
	}

	if (data && data->refcount.ref()) {
		// exists
		if (p_static) {
			data->static_count.increment();
			data->immortal.store(true, std::memory_order_release);
		}
#ifdef DEBUG_ENABLED
		if (unlikely(debug_stringname)) {
			data->debug_references++;
		}
#endif
		return data;
	}

	data = alloc();
	data->name = p_name;
	data->hash.store(p_hash, std::memory_order_relaxed);
	data->node_unique_name = data->name[0] == (char32_t)UNIQUE_NODE_PREFIX[0];
	data->static_count.set(p_static ? 1 : 0);
	// `find()` can use it from here on, even though it isn't in the table yet.
	data->immortal.store(p_static, std::memory_order_release);
	data->refcount.init();
	_Data *next = table[idx].load(std::memory_order_relaxed);
	data->next.store(next, std::memory_order_release);

#ifdef DEBUG_ENABLED
	if (unlikely(debug_stringname)) {
		// Keep in memory, force static.
		data->refcount.ref();
		data->static_count.increment();
	}
#endif

	if (next) {
		next->prev = data;
	}
	table[idx].store(data, std::memory_order_release);
	return data;
}

void StringName::setup() {
	ERR_FAIL_COND(configured);
	for (uint32_t i = 0; i < Table::TABLE_LEN; i++) {
		Table::table[i].store(nullptr, std::memory_order_relaxed);
	}
	configured = true;
}

const String StringName::empty_string;

void StringName::cleanup() {
	MutexLock lock(Table::mutex);

#ifdef DEBUG_ENABLED
	if (unlikely(debug_stringname)) {
		Vector<_Data *> data;
		for (uint32_t i = 0; i < Table::TABLE_LEN; i++) {
			_Data *d = Table::table[i].load(std::memory_order_relaxed);
			while (d) {
				data.push_back(d);
				d = d->next.load(std::memory_order_relaxed);
			}
		}

		print_line("\nStringName reference ranking (from most to least referenced):\n");

		data.sort_custom<DebugSortReferences>();
		int unreferenced_stringnames = 0;
		int rarely_referenced_stringnames = 0;
		const int data_size = data.size();
		for (int i = 0; i < data_size; i++) {
			print_line(itos(i + 1) + ": " + data[i]->name + " - " + itos(data[i]->debug_references));
			if (data[i]->debug_references == 0) {
				unreferenced_stringnames += 1;
			} else if (data[i]->debug_references < 5) {
				rarely_referenced_stringnames += 1;
			}
		}

		print_line(vformat("\nOut of %d StringNames, %d StringNames were never referenced during this run (0 times) (%.2f%%).", data_size, unreferenced_stringnames, unreferenced_stringnames / float(data_size) * 100));
		print_line(vformat("Out of %d StringNames, %d StringNames were rarely referenced during this run (1-4 times) (%.2f%%).", data_size, rarely_referenced_stringnames, rarely_referenced_stringnames / float(data_size) * 100));
	}
#endif
	int lost_strings = 0;
	for (uint32_t i = 0; i < Table::TABLE_LEN; i++) {
		while (_Data *d = Table::table[i].load(std::memory_order_relaxed)) {
			// References to immortal names aren't tracked.
			if (!d->immortal.load(std::memory_order_relaxed) && d->static_count.get() != d->refcount.get()) {
				lost_strings++;

				if (OS::get_singleton()->is_stdout_verbose()) {
					print_line(vformat("Orphan StringName: %s (static: %d, total: %d)", d->name, d->static_count.get(), d->refcount.get()));
				}
			}

			Table::table[i].store(d->next.load(std::memory_order_relaxed), std::memory_order_relaxed);
			Table::allocator.free(d);
		}
	}
	while (Table::freed) {
		_Data *d = Table::freed;
		Table::freed = d->prev;
		Table::allocator.free(d);
	}
	if (lost_strings) {
		print_verbose(vformat("StringName: %d unclaimed string names at exit.", lost_strings));
	}
	configured = false;
}

void StringName::unref() {
	ERR_FAIL_COND(!configured);

	if (_data && _data->refcount.unref()) {
		MutexLock lock(Table::mutex);

		if (CoreGlobals::leak_reporting_enabled && _data->static_count.get() > 0) {
			ERR_PRINT("BUG: Unreferenced static string to 0: " + _data->name);
		}
		_Data *next = _data->next.load(std::memory_order_relaxed);
		if (_data->prev) {
			_data->prev->next.store(next, std::memory_order_release);
		} else {
			const uint32_t idx = _data->hash.load(std::memory_order_relaxed) & Table::TABLE_MASK;
			Table::table[idx].store(next, std::memory_order_release);
		}

		if (next) {
			next->prev = _data->prev;
		}
		Table::free(_data);
	}

	_data = nullptr;
}

uint32_t StringName::get_empty_hash() {
	static uint32_t empty_hash = String::hash("");
	return empty_hash;
}

bool StringName::operator==(const String &p_name) const {
	if (_data) {
		return _data->name == p_name;
	}

	return p_name.is_empty();
}

bool StringName::operator==(const char *p_name) const {
	if (_data) {
		return _data->name == p_name;
	}

	return p_name[0] == 0;
}

bool StringName::operator!=(const String &p_name) const {
	return !(operator==(p_name));
}

bool StringName::operator!=(const char *p_name) const {
	return !(operator==(p_name));
}

char32_t StringName::operator[](int p_index) const {
	if (_data) {
		return _data->name[p_index];
	}

	CRASH_BAD_INDEX(p_index, 0);
	return 0;
}

int StringName::length() const {
	if (_data) {
		return _data->name.length();
	}

	return 0;
}

#ifdef DEBUG_ENABLED
#define STRING_NAME_FIND_WITHOUT_LOCKING(m_static) (!(m_static) && likely(!debug_stringname))
#else
#define STRING_NAME_FIND_WITHOUT_LOCKING(m_static) (!(m_static))
#endif

StringName::StringName(const char *p_name, bool p_static) {
	ERR_FAIL_COND(!configured);

	if (!p_name || p_name[0] == 0) {
		return; //empty, ignore
	}

	const uint32_t hash = String::hash(p_name);
	if (STRING_NAME_FIND_WITHOUT_LOCKING(p_static)) {
		_data = Table::find(hash, p_name);
	}
	if (!_data) {
		_data = Table::find_or_create(hash, p_name, p_static);
	}
}

StringName::StringName(const String &p_name, bool p_static) {
	ERR_FAIL_COND(!configured);

	if (p_name.is_empty()) {
		return;
	}

	const uint32_t hash = p_name.hash();
	if (STRING_NAME_FIND_WITHOUT_LOCKING(p_static)) {
		_data = Table::find(hash, p_name);
	}
	if (!_data) {
		_data = Table::find_or_create(hash, p_name, p_static);
	}
}

StringName::StringName(const Span<char32_t> &p_name) {
	ERR_FAIL_COND(!configured);

	if (p_name.is_empty()) {
		return;
	}

	const uint32_t hash = String::hash(p_name.ptr(), p_name.size());
	if (STRING_NAME_FIND_WITHOUT_LOCKING(false)) {
		_data = Table::find(hash, p_name);
	}
	if (!_data) {
		_data = Table::find_or_create(hash, String::utf32(p_name), false);
	}
}

#undef STRING_NAME_FIND_WITHOUT_LOCKING

bool operator==(const String &p_name, const StringName &p_string_name) {
	return p_string_name.operator==(p_name);
}
bool operator!=(const String &p_name, const StringName &p_string_name) {
	return p_string_name.operator!=(p_name);
}

bool operator==(const char *p_name, const StringName &p_string_name) {
	return p_string_name.operator==(p_name);
}
bool operator!=(const char *p_name, const StringName &p_string_name) {
	return p_string_name.operator!=(p_name);
}
