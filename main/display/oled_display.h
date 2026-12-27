#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H

#include "lvgl_display.h"

#include <cstdint>
#include <memory>
#include <string>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>

class Face;
class LvglOledFaceCanvas;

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
    lv_obj_t* emotion_label_ = nullptr;  // Only used on 128x32; NEVER created on 128x64
    lv_obj_t* chat_message_label_ = nullptr;

    // Animated spline robot eyes (ESP32_Faces) — sole face/emotion system on 128x64 OLED
    lv_obj_t* eyes_canvas_ = nullptr;
    lv_timer_t* eyes_timer_ = nullptr;
    std::unique_ptr<LvglOledFaceCanvas> face_canvas_;
    std::unique_ptr<Face> face_;
    bool eyes_active_ = false;
    bool is_speaking_ = false;
    bool is_listening_ = false;
    bool power_save_ = false;
    bool screen_on_ = true;
    uint8_t brightness_ = 100;
    std::string theme_name_ = "dark";
    bool emotion_held_ = false;
    int64_t emotion_hold_until_ms_ = 0;
    int last_emotion_ = 0;

    virtual bool Lock(int timeout_ms = 0) override;
    virtual void Unlock() override;

    void SetupUI_128x64();
    void SetupUI_128x32();
    void InitEyes_128x64();
    void ShowEyes(bool show);
    void ApplySpeakingMotion(bool speaking);
    static int64_t NowMs();
    static void EyesTimerCallback(lv_timer_t* timer);

public:
    OledDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel, int width,
                int height, bool mirror_x, bool mirror_y);
    ~OledDisplay();

    virtual void SetupUI() override;
    virtual void SetStatus(const char* status) override;
    virtual void SetChatMessage(const char* role, const char* content) override;
    virtual void RemoveChatMessage(const char* role, const char* content) override;
    virtual bool SetEmotion(const char* emotion) override;
    virtual void SetTheme(Theme* theme) override;
    virtual bool IsMonochrome() const override { return true; }
    void SetPowerSaveMode(bool on) override;

    // Hardware OLED controls (thread-safe under DisplayLockGuard, shared I2C safe)
    bool SetBrightness(uint8_t percent);
    bool SetScreenPower(bool on);
    uint8_t GetBrightness() const { return brightness_; }
    bool IsScreenOn() const { return screen_on_; }
    const char* GetThemeName() const { return theme_name_.c_str(); }
    const char* GetActiveFaceMode() const;
};

#endif  // OLED_DISPLAY_H
