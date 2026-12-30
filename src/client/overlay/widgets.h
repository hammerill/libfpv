// libfpv - the overlay's widgets with a state or a label beside them:
// ImGui's own, made narrower when their label would not fit the window,
// and which a layout exploration can drive through each of their states.
// The overlay uses these, never ImGui's Checkbox, Combo, BeginCombo,
// RadioButton, Selectable, CollapsingHeader, SliderFloat or SliderInt
// directly (AGENTS.md "Overlay layout"), so its labels fit and the
// overlay_layout test sees every state.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include "imgui.h"

namespace fpv::ui {

bool checkbox(const char *label, bool *v);
// ImGui's, which LIBFPV_OVERLAY_FLIP (the tests) can press too.
bool button(const char *label);
bool combo(const char *label, int *current, const char *const items[], int count);
// One of a group: the others drawn next to it, in the same ID scope.
bool radioButton(const char *label, bool active);
bool radioButton(const char *label, int *v, int button);
// One of a list to pick from (a radio button by another look).
bool selectable(const char *label, bool selected);
// Opened in an exploration, to show what it holds.
bool collapsingHeader(const char *label, ImGuiTreeNodeFlags flags = 0);
// A BeginCombo list of `count` options with `current` picked: the option an
// exploration picks now, to apply as if the player did, or -1. Call it just
// before BeginCombo, with the same label.
int comboPick(const char *label, int count, int current);
bool beginCombo(const char *label, const char *preview, ImGuiComboFlags flags = 0);
bool sliderFloat(const char *label, float *v, float lo, float hi, const char *format = "%.3f",
                 ImGuiSliderFlags flags = 0);
bool sliderInt(const char *label, int *v, int lo, int hi, const char *format = "%d", ImGuiSliderFlags flags = 0);
// The next widget's width (SetNextItemWidth's, or the window's default),
// narrowed so `label` fits beside it.
void fitLabel(const char *label);

}  // namespace fpv::ui
