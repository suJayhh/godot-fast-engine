/**************************************************************************/
/*  grid_container.cpp                                                    */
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

#include "grid_container.h"

#include "core/object/class_db.h"
#include "core/templates/local_vector.h"
#include "scene/theme/theme_db.h"

// A column or a row.
struct GridTrack {
	int min_size = 0; // Max of the minimum sizes of all controls in it.
	int max_size = 0; // Max of the maximum sizes of all controls in it.
	int fixed_size = 0; // Final size if it's not expanded.
	bool used = false; // Whether it has a control.
	bool expanded = false;
};

// Finds the tracks that can really be expanded, and the space that remains for them. Returns the number of expanded tracks.
static int _fit_grid_tracks(LocalVector<GridTrack> &r_tracks, real_t &r_remaining_space) {
	int expanded_count = 0;
	for (GridTrack &track : r_tracks) {
		track.max_size = MAX(track.max_size, track.min_size);
		track.fixed_size = track.min_size;
		if (track.expanded) {
			expanded_count++;
		}
	}

	bool can_fit = false;
	while (!can_fit && expanded_count > 0) {
		// Check if all minimum size constraints are OK if we use the remaining space.
		can_fit = true;
		GridTrack *max_track = nullptr;
		for (GridTrack &track : r_tracks) {
			if (!track.expanded) {
				continue;
			}
			if (!max_track || track.min_size > max_track->min_size) {
				max_track = &track;
			}
			if (can_fit && (r_remaining_space / expanded_count) < track.min_size) {
				can_fit = false;
			}
		}

		// If not, the track with the maximum minimum size is not expanded.
		if (!can_fit) {
			max_track->expanded = false;
			expanded_count--;
			r_remaining_space -= max_track->min_size;
		}
	}

	bool max_fit = false;
	while (!max_fit && expanded_count > 0) {
		max_fit = true;
		for (GridTrack &track : r_tracks) {
			if (track.expanded && track.used && (r_remaining_space / expanded_count) > track.max_size) {
				max_fit = false;
				track.expanded = false;
				expanded_count--;
				r_remaining_space -= track.max_size;
				track.fixed_size = track.max_size;
				break;
			}
		}
	}

	return expanded_count;
}

void GridContainer::_resort() {
	LocalVector<GridTrack> col_tracks;
	LocalVector<GridTrack> row_tracks;
	col_tracks.resize(columns);
	row_tracks.reserve(get_child_count() / columns + 1);

	// Compute the per-column/per-row data.
	int valid_controls_index = 0;
	Size2i size = Size2i(get_size());
	Size2i combined_max_size = Size2i(get_combined_maximum_size());

	for (int i = 0; i < get_child_count(); i++) {
		Control *c = as_sortable_control(get_child(i));
		if (!c) {
			continue;
		}

		const uint32_t row = valid_controls_index / col_tracks.size();
		const uint32_t col = valid_controls_index % col_tracks.size();
		valid_controls_index++;

		if (is_propagating_maximum_size()) {
			c->set_parent_maximum_size_cache(combined_max_size);
		}
		Size2i ms = c->get_bound_minimum_size();
		Size2 max_size = c->get_combined_maximum_size();
		int max_width = int(max_size.width) >= 0 ? int(max_size.width) : (combined_max_size.width >= 0 ? combined_max_size.width : size.width);
		int max_height = int(max_size.height) >= 0 ? int(max_size.height) : (combined_max_size.height >= 0 ? combined_max_size.height : size.height);

		if (row >= row_tracks.size()) {
			row_tracks.push_back(GridTrack());
		}
		GridTrack &col_track = col_tracks[col];
		GridTrack &row_track = row_tracks[row];

		col_track.min_size = col_track.used ? MAX(col_track.min_size, ms.width) : ms.width;
		row_track.min_size = row_track.used ? MAX(row_track.min_size, ms.height) : ms.height;
		col_track.max_size = col_track.used ? MAX(col_track.max_size, max_width) : max_width;
		row_track.max_size = row_track.used ? MAX(row_track.max_size, max_height) : max_height;
		col_track.used = true;
		row_track.used = true;

		if (c->get_h_size_flags().has_flag(SIZE_EXPAND)) {
			col_track.expanded = true;
		}
		if (c->get_v_size_flags().has_flag(SIZE_EXPAND)) {
			row_track.expanded = true;
		}
	}

	int max_col = MIN(valid_controls_index, (int)col_tracks.size());
	int max_row = row_tracks.size();

	// Consider all empty columns expanded.
	for (uint32_t i = max_col; i < col_tracks.size(); i++) {
		col_tracks[i].expanded = true;
	}

	// Evaluate the remaining space for expanded columns/rows.
	Size2 remaining_space = get_size();
	for (const GridTrack &track : col_tracks) {
		if (!track.expanded) {
			remaining_space.width -= track.min_size;
		}
	}
	for (const GridTrack &track : row_tracks) {
		if (!track.expanded) {
			remaining_space.height -= track.min_size;
		}
	}
	remaining_space.height -= theme_cache.v_separation * MAX(max_row - 1, 0);
	remaining_space.width -= theme_cache.h_separation * MAX(max_col - 1, 0);

	const int col_expanded_count = _fit_grid_tracks(col_tracks, remaining_space.width);
	const int row_expanded_count = _fit_grid_tracks(row_tracks, remaining_space.height);

	// Finally, fit the nodes.
	int col_remaining_pixel = 0;
	int col_expand = 0;
	if (col_expanded_count > 0) {
		col_expand = remaining_space.width / col_expanded_count;
		col_remaining_pixel = remaining_space.width - col_expanded_count * col_expand;
	}

	int row_remaining_pixel = 0;
	int row_expand = 0;
	if (row_expanded_count > 0) {
		row_expand = remaining_space.height / row_expanded_count;
		row_remaining_pixel = remaining_space.height - row_expanded_count * row_expand;
	}

	bool rtl = is_layout_rtl();

	int col_ofs = 0;
	int row_ofs = 0;

	// Calculate the index of rows and columns that receive the remaining pixel.
	int col_remaining_pixel_index = 0;
	for (int i = 0; i < max_col; i++) {
		if (col_remaining_pixel == 0) {
			break;
		}
		if (col_tracks[i].expanded) {
			col_remaining_pixel_index = i + 1;
			col_remaining_pixel--;
		}
	}
	int row_remaining_pixel_index = 0;
	for (int i = 0; i < max_row; i++) {
		if (row_remaining_pixel == 0) {
			break;
		}
		if (row_tracks[i].expanded) {
			row_remaining_pixel_index = i + 1;
			row_remaining_pixel--;
		}
	}

	// Resizing a child may call scripts, which can change the children or the number of columns.
	const GridTrack empty_track;

	int accumulated_width = 0;
	int accumulated_height = 0;
	valid_controls_index = 0;
	for (int i = 0; i < get_child_count(); i++) {
		Control *c = as_sortable_control(get_child(i));
		if (!c) {
			continue;
		}
		int row = valid_controls_index / columns;
		int col = valid_controls_index % columns;
		valid_controls_index++;

		if (col == 0) {
			if (rtl) {
				col_ofs = get_size().width;
			} else {
				col_ofs = 0;
			}
			if (row > 0) {
				const GridTrack &prev_row_track = row - 1 < (int)row_tracks.size() ? row_tracks[row - 1] : empty_track;
				row_ofs += (prev_row_track.expanded ? row_expand : prev_row_track.min_size) + theme_cache.v_separation;

				if (prev_row_track.expanded && row - 1 < row_remaining_pixel_index) {
					// Apply the remaining pixel of the previous row.
					row_ofs++;
				}
			}
		}

		const GridTrack &col_track = col < (int)col_tracks.size() ? col_tracks[col] : empty_track;
		const GridTrack &row_track = row < (int)row_tracks.size() ? row_tracks[row] : empty_track;
		Size2 s(
				col_track.expanded ? col_expand : col_track.fixed_size,
				row_track.expanded ? row_expand : row_track.fixed_size);

		// Add the remaining pixel to the expanding columns and rows, starting from left and top.
		if (col_track.expanded && col < col_remaining_pixel_index) {
			s.x++;
		}
		if (row_track.expanded && row < row_remaining_pixel_index) {
			s.y++;
		}

		if (is_propagating_maximum_size()) {
			Size2 ms = combined_max_size;
			if (ms.width >= 0) {
				ms.width -= accumulated_width;
				ms.width = MAX(ms.width, 0);
			}
			if (ms.height >= 0) {
				ms.height -= accumulated_height;
				ms.height = MAX(ms.height, 0);
			}
			c->set_parent_maximum_size_cache(ms);
		}

		if (rtl) {
			Point2 p(col_ofs - s.width, row_ofs);
			fit_child_in_rect(c, Rect2(p, s));
			col_ofs -= s.width + theme_cache.h_separation;
		} else {
			Point2 p(col_ofs, row_ofs);
			fit_child_in_rect(c, Rect2(p, s));
			col_ofs += s.width + theme_cache.h_separation;
		}

		if (col == columns - 1) {
			accumulated_height += s.height + theme_cache.v_separation;
			accumulated_width = 0;
		} else {
			accumulated_width += s.width + theme_cache.h_separation;
		}
	}
}

void GridContainer::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_SORT_CHILDREN: {
			_resort();
			update_minimum_size();
		} break;

		case NOTIFICATION_THEME_CHANGED: {
			update_minimum_size();
		} break;

		case NOTIFICATION_TRANSLATION_CHANGED:
		case NOTIFICATION_LAYOUT_DIRECTION_CHANGED: {
			queue_sort();
		} break;
	}
}

void GridContainer::set_columns(int p_columns) {
	ERR_FAIL_COND(p_columns < 1);

	if (columns == p_columns) {
		return;
	}

	columns = p_columns;
	queue_sort();
	update_minimum_size();
}

int GridContainer::get_columns() const {
	return columns;
}

int GridContainer::get_h_separation() const {
	return theme_cache.h_separation;
}

void GridContainer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_columns", "columns"), &GridContainer::set_columns);
	ClassDB::bind_method(D_METHOD("get_columns"), &GridContainer::get_columns);

	ADD_PROPERTY(PropertyInfo(Variant::INT, "columns", PROPERTY_HINT_RANGE, "1,1024,1"), "set_columns", "get_columns");

	BIND_THEME_ITEM(Theme::DATA_TYPE_CONSTANT, GridContainer, h_separation);
	BIND_THEME_ITEM(Theme::DATA_TYPE_CONSTANT, GridContainer, v_separation);
}

Size2 GridContainer::_get_minimum_size(bool p_use_desired_sizes) const {
	const int column_count = columns;
	LocalVector<int> col_minw;
	col_minw.reserve(MIN(column_count, get_child_count()));

	Size2 ms;

	int row_minh = 0;
	int max_row = 0;

	int valid_controls_index = 0;
	for (int i = 0; i < get_child_count(); i++) {
		Control *c = as_sortable_control(get_child(i), SortableVisibilityMode::VISIBLE);
		if (!c) {
			continue;
		}
		int row = valid_controls_index / column_count;
		int col = valid_controls_index % column_count;
		valid_controls_index++;

		Size2i child_ms = p_use_desired_sizes ? c->get_bound_desired_size() : c->get_bound_minimum_size();
		if (row == 0) {
			col_minw.push_back(child_ms.width);
		} else {
			col_minw[col] = MAX(col_minw[col], child_ms.width);
		}

		if (row == max_row) {
			row_minh = valid_controls_index == 1 ? child_ms.height : MAX(row_minh, child_ms.height);
		} else {
			ms.height += row_minh;
			row_minh = child_ms.height;
			max_row = row;
		}
	}
	ms.height += row_minh;

	for (const int width : col_minw) {
		ms.width += width;
	}

	ms.height += theme_cache.v_separation * max_row;
	ms.width += theme_cache.h_separation * MAX((int)col_minw.size() - 1, 0);

	return ms;
}

Size2 GridContainer::get_minimum_size() const {
	return _get_minimum_size(false);
}

Size2 GridContainer::get_desired_size() const {
	return _get_minimum_size(true);
}
