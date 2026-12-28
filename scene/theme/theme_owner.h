/**************************************************************************/
/*  theme_owner.h                                                         */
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

#include "core/object/object.h"
#include "scene/resources/theme.h"

class Control;
class Node;
class ThemeContext;
class Window;

class ThemeOwner : public Object {
	GDSOFTCLASS(ThemeOwner, Object);

	Node *holder = nullptr;

	Node *owner_node = nullptr;
	ThemeContext *owner_context = nullptr;

	// What the items cached by the holder depend on.
	bool cached_items_reusable = false;
	bool cached_items_added = false;
	bool cached_items_current = false;
	bool cached_items_only_colors = false;
	bool cached_items_updating = false;
	uint64_t cached_items_owner_themes = 0;
	uint64_t cached_items_modification_count = 0;
	const ThemeContext *cached_items_context = nullptr;
	StringName cached_items_type_variation;

	void _owner_context_changed();
	ThemeContext *_get_active_owner_context() const;

	Node *_get_next_owner_node(Node *p_from_node) const;
	Ref<Theme> _get_owner_node_theme(Node *p_owner_node) const;
	uint64_t _get_owner_themes_id() const;

	const Variant *_get_shared_theme_lookup(const Node *p_for_node, Theme::DataType p_data_type, bool p_existence, const StringName &p_name, const StringName &p_theme_type, const StringName &p_type_variation);

public:
	// Theme owner node.

	void set_owner_node(Node *p_node);
	Node *get_owner_node() const { return owner_node; }
	bool has_owner_node() const { return owner_node != nullptr; }

	void set_owner_context(ThemeContext *p_context, bool p_propagate = true);

	// Theme propagation.

	void assign_theme_on_parented(Node *p_for_node);
	void clear_theme_on_unparented(Node *p_for_node);
	void propagate_theme_changed(Node *p_to_node, Node *p_owner_node, bool p_notify, bool p_assign);

	// Returns `true` if the theme items cached by the holder would be the same after clearing and updating them,
	// in which case they have to be kept. Always followed by `update_cached_items()`.
	// With `p_only_color_overrides_changed`, all overrides except for colors are the same as in the last update.
	bool begin_cached_items_update(const StringName &p_type_variation, bool p_has_overrides, bool p_only_color_overrides_changed = false);
	void update_cached_items();
	// If `true` between the methods above, everything except for the colors is up to date, and has to be kept.
	_FORCE_INLINE_ bool are_only_colors_outdated() const { return cached_items_only_colors; }
	_FORCE_INLINE_ void cached_item_added() { cached_items_added = true; }

	// Theme lookup.

	void get_theme_type_dependencies(const Node *p_for_node, const StringName &p_theme_type, Vector<StringName> &r_result) const;

	Variant get_theme_item_in_types(Theme::DataType p_data_type, const StringName &p_name, const Vector<StringName> &p_theme_types);
	// Returns `nullptr` if the item has to be looked up with the methods above.
	const Variant *get_shared_theme_item(const Node *p_for_node, Theme::DataType p_data_type, const StringName &p_name, const StringName &p_theme_type, const StringName &p_type_variation);
	bool has_theme_item_in_types(Theme::DataType p_data_type, const StringName &p_name, const Vector<StringName> &p_theme_types);
	bool has_theme_item(const Node *p_for_node, Theme::DataType p_data_type, const StringName &p_name, const StringName &p_theme_type, const StringName &p_type_variation);

	float get_theme_default_base_scale();
	Ref<Font> get_theme_default_font();
	int get_theme_default_font_size();

	ThemeOwner(Node *p_holder) { holder = p_holder; }
};
