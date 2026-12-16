#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H
#include "lvgl_display.h"
#include <string>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
class OledDisplay : public LvglDisplay {
private:
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    lv_obj_t* top_bar_ = nullptr;
    lv_obj_t* status_bar_ = nullptr;
    lv_obj_t* content_ = nullptr;
    lv_obj_t* content_left_ = nullptr;
    lv_obj_t* content_right_ = nullptr;
    lv_obj_t* container_ = nullptr;
    lv_obj_t* side_bar_ = nullptr;
    lv_obj_t* emotion_label_ = nullptr;
    lv_obj_t* chat_message_label_ = nullptr;
    lv_obj_t* face_ = nullptr;
    lv_obj_t* face_wifi_ = nullptr;
    uint32_t face_start_ = 0;
    uint32_t idle_since_ = 0, wake_since_ = 0, flag_since_ = 0;
    bool was_idle_ = false, was_sleepy_ = false, flag_active_ = false, waking_ = false;
    lv_obj_t* eye_left_ = nullptr;
    lv_obj_t* eye_right_ = nullptr;
    lv_obj_t* mouth_ = nullptr;
    lv_obj_t* details_[16] = {};
    lv_obj_t* flag_runs_[64] = {};
    lv_obj_t* mouth_runs_[16] = {};
    lv_obj_t* cheek_runs_[4] = {};
    lv_timer_t* face_timer_ = nullptr;
    std::string face_emotion_ = "neutral";
    int local_reaction_ = 0;
    uint32_t reaction_since_ = 0;
    bool sleep_sound_played_ = false;
    bool power_save_ = false;
    void UpdateFace();
    virtual bool Lock(int timeout_ms = 0) override;
    virtual void Unlock() override;
    void SetupUI_128x64();
    void SetupUI_128x32();
public:
    OledDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width,
                int height, bool mirror_x, bool mirror_y);
    ~OledDisplay();
    void ShowLocalReaction(int reaction);
    virtual void SetupUI() override;
    virtual void SetChatMessage(const char* role, const char* content) override;
    virtual void RemoveChatMessage(const char* role, const char* content) override;
    virtual bool SetEmotion(const char* emotion) override;
    virtual void SetTheme(Theme* theme) override;
    virtual bool IsMonochrome() const override { return true; }
    void SetPowerSaveMode(bool on) override;
};
#endif
