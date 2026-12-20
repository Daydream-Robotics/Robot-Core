#include "link/allianceSelector.hpp"

#include <atomic>

#include "config/constants/nanoConstants.hpp"
#include "liblvgl/lvgl.h"

namespace {

SerialLink* s_link = nullptr; ///< link the pick is sent through, set by initialize()
lv_obj_t* s_button = nullptr; ///< the button, nullptr once it's deleted. only touched in LVGL's task after initialize()
lv_obj_t* s_label = nullptr; ///< RED or BLUE on the button
std::atomic<bool> s_blue{false}; ///< true if blue is picked
std::atomic<bool> s_hideQueued{false}; ///< true once hide() queued the delete, so it's queued once

/**
 * @brief Colors the button and sets its text for the current pick.
 */
void draw() {
    const bool blue = s_blue;
    // if blue is picked draw it blue, else red
    if (blue) {
        lv_obj_set_style_bg_color(s_button, lv_color_hex(0x1E5AA8), LV_PART_MAIN);
        lv_label_set_text(s_label, "BLUE");
    }
    else {
        lv_obj_set_style_bg_color(s_button, lv_color_hex(0xC0392B), LV_PART_MAIN);
        lv_label_set_text(s_label, "RED");
    }
}

/**
 * @brief Sends the current pick to the Nano.
 */
void send() {
    s_link->setAlliance(s_blue ? packets::Alliance::BLUE : packets::Alliance::RED);
}

/**
 * @brief Button tap, switches the pick, sends it and redraws. Runs in LVGL's task.
 *
 * @param event The click event.
 */
void onClick(lv_event_t* event) {
    (void)event;
    s_blue = !s_blue;
    send();
    draw();
}

/**
 * @brief Deletes the button. Runs in LVGL's task through lv_async_call().
 *
 * @param data Unused.
 */
void deleteButton(void* data) {
    (void)data;
    // if it's already gone there's nothing to delete
    if (s_button == nullptr) {
        return;
    }
    lv_obj_delete(s_button);
    s_button = nullptr;
    s_label = nullptr;
}

}

namespace allianceSelector {

void initialize(SerialLink& link) {
    s_link = &link;
    send();

    // on the top layer so it stays over the status lines
    s_button = lv_button_create(lv_layer_top());
    lv_obj_set_size(s_button, ALLIANCE_SELECTOR_WIDTH_PX, ALLIANCE_SELECTOR_HEIGHT_PX);
    lv_obj_align(s_button, LV_ALIGN_RIGHT_MID, ALLIANCE_SELECTOR_X_PX, ALLIANCE_SELECTOR_Y_PX);
    lv_obj_add_event_cb(s_button, onClick, LV_EVENT_CLICKED, nullptr);

    s_label = lv_label_create(s_button);
    lv_obj_center(s_label);
    draw();
}

void hide() {
    // if it's already queued don't queue it again
    if (s_hideQueued.exchange(true)) {
        return;
    }
    lv_async_call(deleteButton, nullptr);
}

}
