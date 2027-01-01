/*
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <zephyr/device.h>
#include <zmk/event_manager.h>

struct zmk_caps_word_state_changed {
    const struct device *behavior;
    bool active;
};

ZMK_EVENT_DECLARE(zmk_caps_word_state_changed);

bool zmk_caps_word_is_active(const struct device *behavior);
