#include "oled_display.h"
#include "haci_motion.h"
#include "application.h"
#include <cstring>
#include <esp_wifi.h>
#include <cmath>
#include <esp_random.h>
#include "assets/lang_config.h"
#include "lvgl_font.h"
#include "lvgl_theme.h"
#include "settings.h"

#include <algorithm>
#include <string>

#include <esp_err.h>
#include <esp_log.h>
#include <esp_lvgl_port.h>
#include <material_symbols.h>
#include <noto_emoji.h>

#define TAG "OledDisplay"

namespace {
// Only one OLED face exists on this board. Access is serialized by DisplayLockGuard
// (message/emotion callbacks) and the LVGL task (face timer).
struct HaciSleepRequest {
    bool pending=false, active=false;
    uint32_t requested_at=0;
    void Request(uint32_t now) { pending=true; requested_at=now; }
    void Cancel() { pending=active=false; }
};
HaciSleepRequest haci_sleep;
bool IsSleepEmotion(const std::string& e) {
    return e=="sleepy" || e=="sleeping" || e=="asleep" || e=="sleep";
}
bool IsSleepCommand(std::string cmd) {
    for(auto& c:cmd) if(c>='A' && c<='Z') c=char(c-'A'+'a');
    const auto first=cmd.find_first_not_of(" \t\r\n");
    if(first==std::string::npos) return false;
    cmd.erase(0,first);
    const auto last=cmd.find_last_not_of(" \t\r\n.!?,");
    if(last==std::string::npos) return false;
    cmd.erase(last+1);
    return cmd=="uyku moduna geç" || cmd=="uyku moduna gec" ||
           cmd=="uykuya geç" || cmd=="uykuya gec" ||
           cmd=="uyku moduna gir" || cmd=="uyu" || cmd=="hadi uyu";
}
}

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);
LV_FONT_DECLARE(BUILTIN_ICON_FONT);
LV_FONT_DECLARE(font_material_symbols_30_1);
LV_FONT_DECLARE(font_noto_emoji_30_1);

OledDisplay::OledDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                         int width, int height, bool mirror_x, bool mirror_y)
    : panel_io_(panel_io), panel_(panel) {
    width_ = width;
    height_ = height;

    auto text_font = std::make_shared<LvglBuiltInFont>(&BUILTIN_TEXT_FONT);
    auto icon_font = std::make_shared<LvglBuiltInFont>(&BUILTIN_ICON_FONT);
    auto large_icon_font = std::make_shared<LvglBuiltInFont>(&font_material_symbols_30_1);
    auto emoji_font = std::make_shared<LvglBuiltInFont>(&font_noto_emoji_30_1);

    auto dark_theme = new LvglTheme("dark");
    dark_theme->set_text_font(text_font);
    dark_theme->set_icon_font(icon_font);
    dark_theme->set_large_icon_font(large_icon_font);
    dark_theme->set_emoji_font(emoji_font);

    auto& theme_manager = LvglThemeManager::GetInstance();
    theme_manager.RegisterTheme("dark", dark_theme);
    current_theme_ = dark_theme;

    ESP_LOGI(TAG, "Initialize LVGL");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 1;
    port_cfg.task_stack = 6144;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    lvgl_port_init(&port_cfg);

    ESP_LOGI(TAG, "Adding OLED display");
    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle = panel_io_,
        .panel_handle = panel_,
        .control_handle = nullptr,
        .buffer_size = static_cast<uint32_t>(width_ * height_),
        .double_buffer = false,
        .trans_size = 0,
        .hres = static_cast<uint32_t>(width_),
        .vres = static_cast<uint32_t>(height_),
        .monochrome = true,
        .rotation =
            {
                .swap_xy = false,
                .mirror_x = mirror_x,
                .mirror_y = mirror_y,
            },
        .flags =
            {
                .buff_dma = 1,
                .buff_spiram = 0,
                .sw_rotate = 0,
                .full_refresh = 0,
                .direct_mode = 0,
            },
    };

    display_ = lvgl_port_add_disp(&display_cfg);
    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add display");
        return;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_invert_color(panel_, true));

    // Note: SetupUI() should be called by Application::Initialize(), not in constructor
    // to ensure lvgl objects are created after the display is fully initialized.
}

void OledDisplay::SetupUI() {
    // Prevent duplicate calls - if already called, return early
    if (setup_ui_called_) {
        ESP_LOGW(TAG, "SetupUI() called multiple times, skipping duplicate call");
        return;
    }

    Display::SetupUI();  // Mark SetupUI as called
    if (height_ == 64) {
        SetupUI_128x64();
    } else {
        SetupUI_128x32();
    }
}

OledDisplay::~OledDisplay() {
    if (face_timer_) { lv_timer_delete(face_timer_); face_timer_ = nullptr; }
    if (face_) { lv_obj_del(face_); face_ = nullptr; }
    if (content_ != nullptr) {
        lv_obj_del(content_);
    }

    bool is_128x64_layout = (top_bar_ != nullptr);
    if (status_bar_ != nullptr && is_128x64_layout) {
        status_label_ = nullptr;
        notification_label_ = nullptr;
        lv_obj_del(status_bar_);
    }
    if (top_bar_ != nullptr) {
        network_label_ = nullptr;
        mute_label_ = nullptr;
        battery_label_ = nullptr;
        lv_obj_del(top_bar_);
    }
    if (side_bar_ != nullptr) {
        if (!is_128x64_layout) {
            status_label_ = nullptr;
            notification_label_ = nullptr;
            network_label_ = nullptr;
            mute_label_ = nullptr;
            battery_label_ = nullptr;
        }
        lv_obj_del(side_bar_);
    }
    if (container_ != nullptr) {
        lv_obj_del(container_);
    }

    if (panel_ != nullptr) {
        esp_lcd_panel_del(panel_);
    }
    if (panel_io_ != nullptr) {
        esp_lcd_panel_io_del(panel_io_);
    }
    lvgl_port_deinit();
}

bool OledDisplay::Lock(int timeout_ms) { return lvgl_port_lock(timeout_ms); }

void OledDisplay::Unlock() { lvgl_port_unlock(); }

void OledDisplay::SetChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    const auto state = Application::GetInstance().GetDeviceState();
    const bool normal = state == kDeviceStateIdle || state == kDeviceStateListening ||
        state == kDeviceStateSpeaking || state == kDeviceStateConnecting ||
        state == kDeviceStateNotifying;
    const bool error = status_label_ &&
        std::strcmp(lv_label_get_text(status_label_), Lang::Strings::ERROR) == 0;
    if (role && content && std::strcmp(role, "user") == 0) {
        std::string cmd(content);
        if(IsSleepCommand(cmd)) haci_sleep.Request(lv_tick_get());
        else {haci_sleep.Cancel(); idle_since_=lv_tick_get();}
        if (cmd == "Türk ol" || cmd == "Türk ol!" || cmd == "Türk ol." || cmd == "türk ol" || cmd == "türk ol!" || cmd == "türk ol.") {
            flag_since_ = lv_tick_get();
            flag_active_ = true;
        }
    }
    if (normal && !error) content = "";

    if (chat_message_label_ == nullptr) {
        return;
    }

    // Replace all newlines with spaces
    std::string content_str = content ? content : "";
    std::replace(content_str.begin(), content_str.end(), '\n', ' ');

    lv_anim_delete(chat_message_label_, nullptr);
    if (content_right_ == nullptr) {
        lv_label_set_text(chat_message_label_, content_str.c_str());
    } else {
        if (content == nullptr || content[0] == '\0') {
            lv_obj_add_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_label_set_text(chat_message_label_, content_str.c_str());
            lv_obj_remove_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void OledDisplay::RemoveChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    if (chat_message_label_ == nullptr || content == nullptr) {
        return;
    }
    // OLED has one text slot and does not distinguish message roles.
    std::string content_str = content;
    std::replace(content_str.begin(), content_str.end(), '\n', ' ');
    if (content_str != lv_label_get_text(chat_message_label_)) {
        return;
    }
    lv_anim_delete(chat_message_label_, nullptr);
    lv_label_set_text(chat_message_label_, "");
    if (content_right_ != nullptr) {
        lv_obj_add_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
    }
}

void OledDisplay::SetupUI_128x64() {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    auto text_font = lvgl_theme->text_font()->font();
    auto icon_font = lvgl_theme->icon_font()->font();
    auto large_icon_font = lvgl_theme->large_icon_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);
    lv_obj_set_style_text_color(screen, lv_color_black(), 0);

    /* Container */
    container_ = lv_obj_create(screen);
    lv_obj_set_size(container_, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_flex_flow(container_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(container_, 0, 0);
    lv_obj_set_style_border_width(container_, 0, 0);
    lv_obj_set_style_pad_row(container_, 0, 0);

    /* Layer 1: Top bar - for status icons */
    top_bar_ = lv_obj_create(container_);
    lv_obj_set_size(top_bar_, LV_HOR_RES, 16);
    lv_obj_set_style_radius(top_bar_, 0, 0);
    lv_obj_set_style_bg_opa(top_bar_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(top_bar_, 0, 0);
    lv_obj_set_style_pad_all(top_bar_, 0, 0);
    lv_obj_set_flex_flow(top_bar_, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_bar_, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scrollbar_mode(top_bar_, LV_SCROLLBAR_MODE_OFF);

    network_label_ = lv_label_create(top_bar_);
    lv_label_set_text(network_label_, "");
    lv_obj_set_style_text_font(network_label_, icon_font, 0);

    lv_obj_t* right_icons = lv_obj_create(top_bar_);
    lv_obj_set_size(right_icons, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(right_icons, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(right_icons, 0, 0);
    lv_obj_set_style_pad_all(right_icons, 0, 0);
    lv_obj_set_flex_flow(right_icons, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(right_icons, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);

    mute_label_ = lv_label_create(right_icons);
    lv_label_set_text(mute_label_, "");
    lv_obj_set_style_text_font(mute_label_, icon_font, 0);

    battery_label_ = lv_label_create(right_icons);
    lv_label_set_text(battery_label_, "");
    lv_obj_set_style_text_font(battery_label_, icon_font, 0);
    lv_obj_add_flag(battery_label_, LV_OBJ_FLAG_HIDDEN);

    /* Layer 2: Status bar - for center text labels */
    status_bar_ = lv_obj_create(screen);
    lv_obj_set_size(status_bar_, LV_HOR_RES, 16);
    lv_obj_set_style_radius(status_bar_, 0, 0);
    lv_obj_set_style_bg_opa(status_bar_, LV_OPA_TRANSP, 0);  // Transparent background
    lv_obj_set_style_border_width(status_bar_, 0, 0);
    lv_obj_set_style_pad_all(status_bar_, 0, 0);
    lv_obj_set_scrollbar_mode(status_bar_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_layout(status_bar_, LV_LAYOUT_NONE, 0);  // Use absolute positioning
    lv_obj_align(status_bar_, LV_ALIGN_TOP_MID, 0, 0);        // Overlap with top_bar_

    notification_label_ = lv_label_create(status_bar_);
    lv_obj_set_width(notification_label_, LV_HOR_RES);
    lv_obj_set_style_text_align(notification_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(notification_label_, "");
    lv_obj_align(notification_label_, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(notification_label_, LV_OBJ_FLAG_HIDDEN);

    status_label_ = lv_label_create(status_bar_);
    lv_obj_set_width(status_label_, LV_HOR_RES);
    lv_label_set_long_mode(status_label_, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(status_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(status_label_, Lang::Strings::INITIALIZING);
    lv_obj_align(status_label_, LV_ALIGN_CENTER, 0, 0);

    /* Content */
    content_ = lv_obj_create(container_);
    lv_obj_set_scrollbar_mode(content_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_radius(content_, 0, 0);
    lv_obj_set_style_pad_all(content_, 0, 0);
    lv_obj_set_width(content_, LV_HOR_RES);
    lv_obj_set_flex_grow(content_, 1);
    lv_obj_set_flex_flow(content_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_flex_main_place(content_, LV_FLEX_ALIGN_CENTER, 0);

    content_left_ = lv_obj_create(content_);
    lv_obj_set_size(content_left_, 32, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_all(content_left_, 0, 0);
    lv_obj_set_style_border_width(content_left_, 0, 0);

    emotion_label_ = lv_label_create(content_left_);
    lv_obj_set_style_text_font(emotion_label_, large_icon_font, 0);
    lv_label_set_text(emotion_label_, MATERIAL_SYMBOLS_ROBOT_2);
    lv_obj_center(emotion_label_);
    lv_obj_set_style_pad_top(emotion_label_, 8, 0);

    content_right_ = lv_obj_create(content_);
    lv_obj_set_size(content_right_, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_all(content_right_, 0, 0);
    lv_obj_set_style_border_width(content_right_, 0, 0);
    lv_obj_set_flex_grow(content_right_, 1);
    lv_obj_add_flag(content_right_, LV_OBJ_FLAG_HIDDEN);

    chat_message_label_ = lv_label_create(content_right_);
    lv_label_set_text(chat_message_label_, "");
    lv_label_set_long_mode(chat_message_label_, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(chat_message_label_, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_width(chat_message_label_, width_ - 32);
    lv_obj_set_style_pad_top(chat_message_label_, 14, 0);

    // Start scrolling subtitle after a delay
    static lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_delay(&a, 1000);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_obj_set_style_anim(chat_message_label_, &a, LV_PART_MAIN);
    lv_obj_set_style_anim_duration(chat_message_label_, lv_anim_speed_clamped(60, 300, 60000),
                                   LV_PART_MAIN);

    // Face overlay: leave the original UI available for setup and alerts.
    face_ = lv_obj_create(screen);
    lv_obj_remove_style_all(face_);
    lv_obj_set_size(face_, 128, 64);
    lv_obj_set_pos(face_, 0, 0);
    lv_obj_set_style_bg_color(face_, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(face_, LV_OPA_COVER, 0);
    lv_obj_remove_flag(face_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(face_, LV_OBJ_FLAG_CLICKABLE);
    auto make_shape = [this]() {
        auto obj = lv_obj_create(face_);
        lv_obj_remove_style_all(obj);
        lv_obj_set_style_bg_color(obj, lv_color_white(), 0);
        lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
        return obj;
    };
    eye_left_ = make_shape();
    eye_right_ = make_shape();
    mouth_ = make_shape();
    for (auto& detail : details_) detail = make_shape();
    for (auto& run : flag_runs_) run = make_shape();
    for (auto& run : mouth_runs_) run = make_shape();
    for (auto& run : cheek_runs_) run = make_shape();
    face_wifi_ = lv_label_create(face_);
    lv_obj_set_style_text_font(face_wifi_, icon_font, 0);
    lv_obj_set_style_text_color(face_wifi_, lv_color_white(), 0);
    lv_label_set_text(face_wifi_, "");
    lv_obj_add_flag(face_wifi_, LV_OBJ_FLAG_HIDDEN);
    face_start_ = lv_tick_get();
    face_timer_ = lv_timer_create([](lv_timer_t* timer) {
        static_cast<OledDisplay*>(lv_timer_get_user_data(timer))->UpdateFace();
    }, 50, this);

    low_battery_popup_ = lv_obj_create(screen);
    lv_obj_set_scrollbar_mode(low_battery_popup_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(low_battery_popup_, LV_HOR_RES * 0.9, text_font->line_height * 2);
    lv_obj_align(low_battery_popup_, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(low_battery_popup_, lv_color_black(), 0);
    lv_obj_set_style_radius(low_battery_popup_, 10, 0);
    low_battery_label_ = lv_label_create(low_battery_popup_);
    lv_label_set_text(low_battery_label_, Lang::Strings::BATTERY_NEED_CHARGE);
    lv_obj_set_style_text_color(low_battery_label_, lv_color_white(), 0);
    lv_obj_center(low_battery_label_);
    lv_obj_add_flag(low_battery_popup_, LV_OBJ_FLAG_HIDDEN);
    UpdateFace();
}

void OledDisplay::SetupUI_128x32() {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    auto text_font = lvgl_theme->text_font()->font();
    auto icon_font = lvgl_theme->icon_font()->font();
    auto large_icon_font = lvgl_theme->large_icon_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);

    /* Container */
    container_ = lv_obj_create(screen);
    lv_obj_set_size(container_, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_flex_flow(container_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(container_, 0, 0);
    lv_obj_set_style_border_width(container_, 0, 0);
    lv_obj_set_style_pad_column(container_, 0, 0);

    /* Emotion label on the left side */
    content_ = lv_obj_create(container_);
    lv_obj_set_size(content_, 32, 32);
    lv_obj_set_style_pad_all(content_, 0, 0);
    lv_obj_set_style_border_width(content_, 0, 0);
    lv_obj_set_style_radius(content_, 0, 0);

    emotion_label_ = lv_label_create(content_);
    lv_obj_set_style_text_font(emotion_label_, large_icon_font, 0);
    lv_label_set_text(emotion_label_, MATERIAL_SYMBOLS_ROBOT_2);
    lv_obj_center(emotion_label_);

    /* Right side */
    side_bar_ = lv_obj_create(container_);
    lv_obj_set_size(side_bar_, width_ - 32, 32);
    lv_obj_set_flex_flow(side_bar_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(side_bar_, 0, 0);
    lv_obj_set_style_border_width(side_bar_, 0, 0);
    lv_obj_set_style_radius(side_bar_, 0, 0);
    lv_obj_set_style_pad_row(side_bar_, 0, 0);

    /* Status bar */
    status_bar_ = lv_obj_create(side_bar_);
    lv_obj_set_size(status_bar_, width_ - 32, 16);
    lv_obj_set_style_radius(status_bar_, 0, 0);
    lv_obj_set_flex_flow(status_bar_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(status_bar_, 0, 0);
    lv_obj_set_style_border_width(status_bar_, 0, 0);
    lv_obj_set_style_pad_column(status_bar_, 0, 0);

    status_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(status_label_, 1);
    lv_obj_set_style_pad_left(status_label_, 2, 0);
    lv_label_set_text(status_label_, Lang::Strings::INITIALIZING);

    notification_label_ = lv_label_create(status_bar_);
    lv_obj_set_flex_grow(notification_label_, 1);
    lv_obj_set_style_pad_left(notification_label_, 2, 0);
    lv_label_set_text(notification_label_, "");
    lv_obj_add_flag(notification_label_, LV_OBJ_FLAG_HIDDEN);

    mute_label_ = lv_label_create(status_bar_);
    lv_label_set_text(mute_label_, "");
    lv_obj_set_style_text_font(mute_label_, icon_font, 0);

    network_label_ = lv_label_create(status_bar_);
    lv_label_set_text(network_label_, "");
    lv_obj_set_style_text_font(network_label_, icon_font, 0);

    battery_label_ = lv_label_create(status_bar_);
    lv_label_set_text(battery_label_, "");
    lv_obj_set_style_text_font(battery_label_, icon_font, 0);

    chat_message_label_ = lv_label_create(side_bar_);
    lv_obj_set_size(chat_message_label_, width_ - 32, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_left(chat_message_label_, 2, 0);
    lv_label_set_long_mode(chat_message_label_, LV_LABEL_LONG_SCROLL_CIRCULAR);
    lv_label_set_text(chat_message_label_, "");

    // Start scrolling subtitle after a delay
    static lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_delay(&a, 1000);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_obj_set_style_anim(chat_message_label_, &a, LV_PART_MAIN);
    lv_obj_set_style_anim_duration(chat_message_label_, lv_anim_speed_clamped(60, 300, 60000),
                                   LV_PART_MAIN);
}

void OledDisplay::ShowLocalReaction(int reaction) {
    DisplayLockGuard lock(this);
    if (!face_ || reaction < 1 || reaction > 3) return;
    haci_sleep.Cancel();
    if(IsSleepEmotion(face_emotion_)) face_emotion_="neutral";
    local_reaction_ = reaction;
    reaction_since_ = lv_tick_get();
    idle_since_ = reaction_since_;
    was_sleepy_ = false;
    waking_ = false;
    Application::GetInstance().Schedule([reaction]() {
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() == kDeviceStateSpeaking) return;
        ESP_LOGI(TAG, "Local reaction sound: %d", reaction);
        app.PlaySound(reaction == 1 ? Lang::Sounds::OGG_TICKLE : reaction == 2 ? Lang::Sounds::OGG_TICKLE_BIG : Lang::Sounds::OGG_LOVE);
    });
}

void OledDisplay::UpdateFace() {
    if (!face_) return;
    const auto state = Application::GetInstance().GetDeviceState();
    const bool idle = state == kDeviceStateIdle;
    const uint32_t now = lv_tick_get();
    if (idle && !was_idle_) idle_since_ = now;
    if (!idle && was_sleepy_) {
        wake_since_=now; waking_=true; haci_sleep.active=false;
        if(IsSleepEmotion(face_emotion_)) face_emotion_="neutral";
    }
    was_idle_ = idle;
    const bool listening = state == kDeviceStateListening;
    const bool speaking = state == kDeviceStateSpeaking;
    const bool startup = state == kDeviceStateStarting;
    const bool connecting = state == kDeviceStateConnecting;
    const bool notifying = state == kDeviceStateNotifying;
    const bool critical = state == kDeviceStateFatalError ||
        (status_label_ && std::strcmp(lv_label_get_text(status_label_), Lang::Strings::ERROR) == 0);
    // Only setup, activation, updates and actual errors retain the service UI.
    const bool normal = idle || listening || speaking || connecting || notifying || startup;
    if (!normal || critical) {
        lv_obj_add_flag(face_, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_remove_flag(face_, LV_OBJ_FLAG_HIDDEN);
    const unsigned tick = now / 80;
    const bool boot = now - face_start_ < 960;
    if (local_reaction_ && now - reaction_since_ >= (local_reaction_ == 1 ? 3000u : 5000u)) local_reaction_ = 0;
    const bool intense = local_reaction_ == 2;
    if(haci_sleep.pending && now-haci_sleep.requested_at>120000) haci_sleep.pending=false;
    if(idle && !boot && !local_reaction_ && !flag_active_ && haci_sleep.pending) {
        haci_sleep.active=true; haci_sleep.pending=false;
    }
    // Sleep only follows conversation/touch inactivity, not unreliable IMU samples.
    // On sleep, ignore motion faces until a real conversation or touch wakes the robot.
    const bool sleepy = idle && !boot && !local_reaction_ && !flag_active_ &&
        (haci_sleep.active || now-idle_since_>=60000);
    const bool closing = idle && !boot && !local_reaction_ && !flag_active_ &&
        !sleepy && now-idle_since_>=59000;
    using MF = haci::Face;
    const MF motion = idle && !boot && !local_reaction_ && !flag_active_ && !sleepy && !closing
        ? haci::current.load() : MF::normal;
    std::string e = local_reaction_ == 3 ? "loving" : local_reaction_ ? "laughing" : face_emotion_;
    if (motion == MF::happy) e = "happy";
    if (motion == MF::angry) e = "angry";
    if (motion == MF::surprised) e = "surprised";
    if (motion == MF::left || motion == MF::right || motion == MF::dizzy ||
        motion == MF::pain || motion == MF::curious || motion == MF::afraid) e = "neutral";
    if (sleepy && !sleep_sound_played_) {
        sleep_sound_played_ = true;
        Application::GetInstance().Schedule([]() {
            auto& app=Application::GetInstance();
            if(app.GetDeviceState()==kDeviceStateIdle) app.PlaySound(Lang::Sounds::OGG_SLEEPY);
        });
    }
    if (!sleepy) sleep_sound_played_ = false;
    was_sleepy_ = sleepy || closing;
    if (waking_ && now - wake_since_ >= 900) waking_ = false;
    if (face_wifi_) lv_obj_add_flag(face_wifi_, LV_OBJ_FLAG_HIDDEN);
    const bool angry = e == "angry" || e == "annoyed";
    const bool laugh = e == "laughing" || e == "funny";
    const bool happy = e == "happy" || e == "smile" || laugh;
    const bool sad = e == "sad" || e == "crying";
    const bool surprise = e == "surprised" || e == "shocked";
    const bool love = e == "loving" || e == "love" || e == "heart" || e == "kissy";
    const bool think = (!local_reaction_ && connecting) || e == "thinking" || e == "thinking_face";
    const bool confused = e == "confused" || e == "embarrassed";
    // Independent animation timing; preserve the original effect cadence.
    static uint32_t next_blink = 0, blink_start = 0, gaze_start = 0;
    static bool blinking = false;
    static int gaze_from = 0, gaze_to = 0;
    if (!next_blink) next_blink = now + 1800 + esp_random() % 2400;
    if (!blinking && int32_t(now - next_blink) >= 0) {
        blinking = true; blink_start = now;
    }
    if (blinking && now - blink_start >= 250) {
        blinking = false; next_blink = now + 1800 + esp_random() % 4200;
    }
    float openness = blinking ? std::fabs(float(now-blink_start)/125.0f-1.0f) : 1.0f;
    const bool blink = blinking && openness < 0.65f;
    if (now - gaze_start >= 2200) {
        gaze_from = gaze_to;
        gaze_to = int(esp_random()%11)-5;
        gaze_start = now;
    }
    float g = std::min(1.0f, float(now-gaze_start)/350.0f);
    g = g*g*(3.0f-2.0f*g);
    int dx = sleepy ? 0 : intense ? int(std::sin(now*0.035f)*4) :
        laugh || angry ? int(std::sin(now*0.025f)*2) :
        int(std::lround(gaze_from+(gaze_to-gaze_from)*g));
    auto shape = [](lv_obj_t* obj, int x, int y, int w, int h, int r, bool lit = true) {
        lv_obj_set_pos(obj, x, y + 13);
        lv_obj_set_size(obj, w, h);
        lv_obj_set_style_radius(obj, r, 0);
        lv_obj_set_style_bg_color(obj, lit ? lv_color_white() : lv_color_black(), 0);
        lv_obj_remove_flag(obj, LV_OBJ_FLAG_HIDDEN);
    };
    for (auto detail : details_) lv_obj_add_flag(detail, LV_OBJ_FLAG_HIDDEN);
    for (auto run : flag_runs_) lv_obj_add_flag(run, LV_OBJ_FLAG_HIDDEN);
    for (auto run : mouth_runs_) lv_obj_add_flag(run, LV_OBJ_FLAG_HIDDEN);
    for (auto run : cheek_runs_) lv_obj_add_flag(run, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(mouth_, LV_OBJ_FLAG_HIDDEN);
    // Local motion faces: draw only with preallocated OLED objects.
    // The motion value is already gated by idle, touch, flag and startup.
    if (motion == MF::pain) {
        // Squeezed eyes with a slight trembling movement and a wavy grimace.
        const int shift = int(std::sin(now*0.04f)*2);
        lv_obj_add_flag(eye_left_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(eye_right_, LV_OBJ_FLAG_HIDDEN);
        for (int i=0;i<6;++i) {
            const int x=20+i*5+shift;
            const int y=14+(i<3?i:5-i)*3;
            shape(details_[i],x,y,6,5,2);
            shape(details_[6+i],128-x-6,y,6,5,2);
        }
        for(int i=0;i<7;++i)
            shape(mouth_runs_[i],50+i*4,36+int(2*std::sin(i*1.4f)),4,3,1);
        return;
    }
    if (motion == MF::curious) {
        // One big round eye and one smaller inquisitive eye, looking upward.
        shape(eye_left_,23+dx,0,26,26,13);
        shape(eye_right_,82+dx,5,20,20,10);
        shape(details_[0],33+dx,5,7,7,3,false);
        shape(details_[1],89+dx,9,6,6,3,false);
        shape(mouth_,60,37,8,8,4);
        return;
    }
    if (motion == MF::afraid) {
        // Trembling round eyes, small pupils and an open mouth.
        const int shift = int(std::sin(now*0.05f)*2);
        shape(eye_left_,22+shift,1,28,28,14);
        shape(eye_right_,78+shift,1,28,28,14);
        shape(details_[0],32+shift,10,8,8,4,false);
        shape(details_[1],88+shift,10,8,8,4,false);
        shape(mouth_,56,34,16,14,7);
        shape(details_[2],59,37,10,8,4,false);
        return;
    }
    if (motion == MF::surprised) {
        // A single strong knock: round eyes and a small O-shaped mouth.
        shape(eye_left_,22+dx,1,28,28,14);
        shape(eye_right_,78+dx,1,28,28,14);
        shape(mouth_,59,35,10,12,5);
        return;
    }
    int target_h = sleepy ? 3 : sad ? 19 : surprise ? 34 : happy ? 30 : listening ? 34 : 30;
    static float smooth_h = 30.0f;
    smooth_h += (target_h-smooth_h)*0.22f;
    int h = std::max(3, int(std::lround(smooth_h * openness)));
    if (sleepy) h = 3 + int((1.0f+std::sin(now*0.002f))*1.5f);
    if (closing) h = std::max(3, 30 - int((now-idle_since_-59000)*27/1000));
    if (!sleepy && !closing && (waking_ || boot)) h = std::min(30, 3 + int((now-(waking_ ? wake_since_ : face_start_))*27/900));
    static float smooth_w = 33.0f;
    smooth_w += ((surprise ? 25.0f : 33.0f)-smooth_w)*0.22f;
    int w = int(std::lround(smooth_w));
    // Move both eyes toward the measured yaw direction.
    if (motion == MF::left) dx = -12;
    if (motion == MF::right) dx = 12;
    int x1 = 36 - w/2 + dx, x2 = 92 - w/2 + dx;
    int y = 17 - h/2;
    shape(eye_left_, x1, y, w, h, std::min(8,h/2));
    int rh = (!blink && !sleepy && (think || confused)) ? 16 : h;
    shape(eye_right_, x2, 17-rh/2, w, rh, std::min(8,rh/2));
    if (motion == MF::dizzy) {
        lv_obj_add_flag(eye_left_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(eye_right_, LV_OBJ_FLAG_HIDDEN);
        // Reuse existing, hidden flag raster objects; never allocate per frame.
        for (int side = 0; side < 2; ++side) {
            for (int i = 0; i < 32; ++i) {
                float r = 1.f + 0.44f * i;
                float a = 0.29f * i + float(now % 1200) * 0.010472f;
                int x = (side ? 92 : 36) + int(r * std::cos(a));
                int sy = 17 + int(r * std::sin(a));
                shape(flag_runs_[side * 32 + i], x-2, sy-2, 5, 5, 2);
            }
        }
        shape(mouth_, 56, 37, 16, 7, 3);
        return;
    }
    if (!blink && !sleepy && !closing && !waking_ && !boot && angry) {
        // Stepped inward slopes and separate furrowed eyebrows.
        shape(eye_left_, x1, 5, 33, 26, 5);
        shape(eye_right_, x2, 5, 33, 26, 5);
        for (int i=0;i<4;i++) {
            shape(details_[i], x1+i*8, 4, 9, 3+i*3, 0, false);
            shape(details_[4+i], x2+i*8, 4, 9, 12-i*3, 0, false);
            shape(details_[8+i], x1+i*8, i*2, 8, 2, 0);
            shape(details_[12+i], x2+i*8, (3-i)*2, 8, 2, 0);
        }
    } else if (!blink && !sleepy && !closing && !waking_ && !boot && love) {
        for (int j=0;j<2;j++) {
            int x = j ? x2 : x1;
            lv_obj_add_flag(j ? eye_right_ : eye_left_, LV_OBJ_FLAG_HIDDEN);
            int k=j*6;
            float pulse = 0.94f + 0.06f*std::sin(now*0.008f);
            auto heart = [&](lv_obj_t* obj,int px,int py,int pw,int ph,int r) {
                shape(obj,x+16+int(std::lround((px-16)*pulse)),
                    17+int(std::lround((py-17)*pulse)),
                    std::max(1,int(std::lround(pw*pulse))),
                    std::max(1,int(std::lround(ph*pulse))),r);
            };
            heart(details_[k],0,5,18,18,9);
            heart(details_[k+1],15,5,18,18,9);
            for(int i=0;i<4;i++) heart(details_[k+2+i],3+i*3,19+i*4,27-i*6,5,1);
        }
    }
    if (flag_active_ && now - flag_since_ >= 5000) flag_active_ = false;
    if (flag_active_) {
        for (auto detail : details_) lv_obj_add_flag(detail, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(mouth_, LV_OBJ_FLAG_HIDDEN);
        shape(eye_left_, 21, -6, 50, 50, 25);
        shape(eye_right_, 32, -1, 40, 40, 20, false);
        static const int runs[][3] = {{78,7,1},{78,8,2},{78,9,2},{78,10,3},{78,11,4},{92,11,1},{78,12,5},{89,12,3},{78,13,5},{86,13,5},{78,14,13},{78,15,12},{78,16,11},{75,17,13},{72,18,16},{69,19,18},{74,20,14},{78,21,11},{78,22,12},{78,23,12},{78,24,5},{86,24,5},{78,25,5},{89,25,3},{78,26,4},{92,26,1},{78,27,3},{78,28,2},{78,29,2},{78,30,1}};
        for (unsigned i=0;i<sizeof(runs)/sizeof(runs[0]);++i)
            shape(flag_runs_[i],runs[i][0],runs[i][1],runs[i][2],1,0);
        return;
    }
    if (sleepy) {
        const int rise=int((tick/2)%4);
        // Two animated Z glyphs drawn directly with existing pixel objects.
        for(int i=0;i<2;++i) {
            const int x=95+i*15, zy=(i==0?4:0)-rise;
            shape(details_[i*5],x,zy,8,2,0);
            shape(details_[i*5+1],x+4,zy+2,3,2,0);
            shape(details_[i*5+2],x+2,zy+4,3,2,0);
            shape(details_[i*5+3],x,zy+6,8,2,0);
        }
    } else if (waking_) {
        shape(mouth_,59,35,10,12,5);
    } else if ((speaking || notifying || laugh) && local_reaction_ != 3) {
        // Wide cartoon mouth, below eyes; horizontal raster rows.
        float wave = 0.5f + 0.5f*std::sin(now*0.019f);
        int mh = 5 + int(std::lround(7*wave)) + (intense ? 2 : 0);
        int mw = 32;
        for (int row=0; row<mh; ++row) {
            float t = float(row)/float(mh);
            int inset = int(15*t*t);
            shape(mouth_runs_[row],64-mw/2+inset+ (laugh?dx:0),33+row,mw-2*inset,1,0);
        }
        if (local_reaction_ == 1 || intense) {
            for(int i=0;i<4;++i) shape(cheek_runs_[i], (i<2?15+i*6:97+(i-2)*6)+dx,31+(i%2)*2,4,2,1);
        }

    } else if (surprise) {
        shape(mouth_,59,35,10,12,5);
    } else if (think || confused) {
        for(int i=0;i<3;i++) if(int(tick/4%4)>=i) shape(details_[i],53+i*9,40,4,4,2);
    } else if (listening && !happy && !love && !sad && !angry) {
        for(int i=0;i<5;i++) {int mh=3+int((tick+i*3)%8); shape(details_[i],50+i*6,40-mh/2,3,mh,1);}
    } else if (happy) {
        for(int i=0;i<7;++i) shape(mouth_runs_[i],48+i*2,34+i,32-i*4,1,0);
    } else if (love || sad || angry) {
        shape(mouth_,55,39,18,5,2);
        if (!angry) shape(details_[15],57,sad?42:36,14,5,2,false);
    }
}

bool OledDisplay::SetEmotion(const char* emotion) {
    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    if (emotion == nullptr) emotion = "neutral";
    const char* utf8 = noto_emoji_get_utf8(emotion);
    const lv_font_t* emotion_font = lvgl_theme->emoji_font()->font();
    if (utf8 == nullptr) {
        utf8 = material_symbols_get_utf8(emotion);
        emotion_font = lvgl_theme->large_icon_font()->font();
    }
    DisplayLockGuard lock(this);
    const std::string next = emotion ? emotion : "neutral";
    if(IsSleepEmotion(next)) haci_sleep.Request(lv_tick_get());
    if (next != face_emotion_ && Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
        Application::GetInstance().Schedule([next]() {
            auto& app=Application::GetInstance();
            if(app.GetDeviceState()!=kDeviceStateIdle) return;
            if(next=="happy" || next=="smile") app.PlaySound(Lang::Sounds::OGG_HAPPY);
            else if(next=="laughing" || next=="funny") app.PlaySound(Lang::Sounds::OGG_LAUGH);
            else if(next=="sad" || next=="crying") app.PlaySound(Lang::Sounds::OGG_SAD);
            else if(next=="angry" || next=="annoyed") app.PlaySound(Lang::Sounds::OGG_ANGRY);
            else if(next=="surprised" || next=="shocked") app.PlaySound(Lang::Sounds::OGG_SURPRISED);
            else if(next=="loving" || next=="love" || next=="heart" || next=="kissy") app.PlaySound(Lang::Sounds::OGG_LOVE);
            else if(next=="confused" || next=="embarrassed") app.PlaySound(Lang::Sounds::OGG_CONFUSED);
        });
    }
    face_emotion_ = next;
    if (emotion_label_ == nullptr) {
        return false;
    }
    if (utf8 != nullptr) {
        lv_obj_set_style_text_font(emotion_label_, emotion_font, 0);
        lv_label_set_text(emotion_label_, utf8);
        return true;
    }
    // Neither font has a glyph for this name, so what is shown is the neutral placeholder and
    // not the emotion that was asked for.
    lv_obj_set_style_text_font(emotion_label_, lvgl_theme->emoji_font()->font(), 0);
    lv_label_set_text(emotion_label_, NOTO_EMOJI_NEUTRAL);
    return face_ && (face_emotion_ == "thinking" || face_emotion_ == "confused" || face_emotion_ == "loving" || IsSleepEmotion(face_emotion_));
}

void OledDisplay::SetTheme(Theme* theme) {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(theme);
    auto text_font = lvgl_theme->text_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);
}

void OledDisplay::SetPowerSaveMode(bool on) {
    { DisplayLockGuard lock(this); power_save_ = on; }
    if (panel_) {
        // NVS key names are limited to 15 characters (NVS_KEY_NAME_MAX_SIZE
        // includes the null terminator), so keep the key on a constant that
        // refuses to compile if it ever outgrows the limit.
        static constexpr char kPowerSaveDisplayOffKey[] = "ps_display_off";
        static_assert(sizeof(kPowerSaveDisplayOffKey) <= NVS_KEY_NAME_MAX_SIZE,
                      "NVS key name must fit in 15 characters");
        Settings settings("wifi", false);
        if (settings.GetBool(kPowerSaveDisplayOffKey, false)) {
            esp_lcd_panel_disp_on_off(panel_, !on);
        }
    }
    LvglDisplay::SetPowerSaveMode(on);
}
