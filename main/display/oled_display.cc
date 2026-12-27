#include "oled_display.h"
#include "assets/lang_config.h"
#include "lvgl_font.h"
#include "lvgl_theme.h"
#include "settings.h"

#include "esp32_faces/Face.h"
#include "esp32_faces/lvgl_oled_face_canvas.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <string>

#include <esp_err.h>
#include <esp_log.h>
#include <esp_lvgl_port.h>
#include <material_symbols.h>
#include <noto_emoji.h>

#define TAG "OledDisplay"

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);
LV_FONT_DECLARE(BUILTIN_ICON_FONT);
LV_FONT_DECLARE(font_material_symbols_30_1);
LV_FONT_DECLARE(font_noto_emoji_30_1);

// Lean 1-bit monochrome eye canvas (128x48 below the 16px status bar):
// Uses only 768 bytes + 8-byte palette header in static RAM (no heap fragmentation).
static constexpr int16_t kEyesWidth = 128;
static constexpr int16_t kEyesHeight = 48;
static constexpr uint32_t kEyesStride = 16;  // 128 px / 8 bits = 16 bytes/row
static constexpr uint16_t kEyeSize = 36;
static constexpr uint32_t kEyesRefreshMs = 50;  // 20 FPS on ESP32-C3

static lv_draw_buf_t s_eyes_draw_buf;
alignas(8) static uint8_t s_eyes_buf_data[8 + kEyesStride * kEyesHeight];

static bool MapEmotionToFace(const char* emotion, eEmotions& out) {
    if (emotion == nullptr || emotion[0] == '\0') {
        out = eEmotions::Normal;
        return true;
    }
    std::string e(emotion);
    std::transform(e.begin(), e.end(), e.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (e == "neutral" || e == "robot_2" || e == "idle") { out = eEmotions::Normal; return true; }
    if (e == "happy") { out = eEmotions::Happy; return true; }
    if (e == "laughing" || e == "funny" || e == "glee") { out = eEmotions::Glee; return true; }
    if (e == "sad" || e == "crying") { out = eEmotions::Sad; return true; }
    if (e == "angry") { out = eEmotions::Angry; return true; }
    if (e == "furious") { out = eEmotions::Furious; return true; }
    if (e == "surprised") { out = eEmotions::Surprised; return true; }
    if (e == "shocked" || e == "scared" || e == "awe") { out = eEmotions::Awe; return true; }
    if (e == "thinking" || e == "focused" || e == "listening") { out = eEmotions::Focused; return true; }
    if (e == "confused" || e == "skeptic" || e == "silly") { out = eEmotions::Skeptic; return true; }
    if (e == "loving" || e == "love" || e == "kissy" || e == "embarrassed") { out = eEmotions::Love; return true; }
    if (e == "sleepy" || e == "standby" || e == "relaxed") { out = eEmotions::Sleepy; return true; }
    if (e == "wink") { out = eEmotions::Wink; return true; }
    if (e == "cool" || e == "confident" || e == "delicious" || e == "content") { out = eEmotions::Content; return true; }
    if (e == "worried") { out = eEmotions::Worried; return true; }
    if (e == "annoyed" || e == "unimpressed") { out = eEmotions::Annoyed; return true; }
    if (e == "frustrated") { out = eEmotions::Frustrated; return true; }
    if (e == "suspicious") { out = eEmotions::Suspicious; return true; }
    if (e == "squint") { out = eEmotions::Squint; return true; }
    if (e == "wince") { out = eEmotions::Wince; return true; }
    if (e == "starstruck") { out = eEmotions::Starstruck; return true; }
    if (e == "dazed") { out = eEmotions::Dazed; return true; }

    out = eEmotions::Normal;
    return false;
}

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
}

void OledDisplay::SetupUI() {
    if (setup_ui_called_) {
        ESP_LOGW(TAG, "SetupUI() called multiple times, skipping duplicate call");
        return;
    }

    Display::SetupUI();
    if (height_ == 64) {
        SetupUI_128x64();
    } else {
        SetupUI_128x32();
    }
}

OledDisplay::~OledDisplay() {
    if (eyes_timer_ != nullptr) {
        lv_timer_delete(eyes_timer_);
        eyes_timer_ = nullptr;
    }
    eyes_canvas_ = nullptr;
    face_.reset();
    face_canvas_.reset();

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

void OledDisplay::InitEyes_128x64() {
    if (width_ < kEyesWidth || height_ < 64 || content_ == nullptr) {
        return;
    }

    lv_draw_buf_init(&s_eyes_draw_buf, kEyesWidth, kEyesHeight, LV_COLOR_FORMAT_I1,
                     kEyesStride, s_eyes_buf_data, sizeof(s_eyes_buf_data));

    eyes_canvas_ = lv_canvas_create(content_);
    lv_canvas_set_draw_buf(eyes_canvas_, &s_eyes_draw_buf);
    lv_obj_set_size(eyes_canvas_, kEyesWidth, kEyesHeight);
    lv_obj_set_style_pad_all(eyes_canvas_, 0, 0);
    lv_obj_set_style_border_width(eyes_canvas_, 0, 0);

    // Match esp_lvgl_port monochrome SSD1306 polarity used by OledDisplay:
    // index 0 = white (OLED OFF background), index 1 = black (OLED ON lit eyes)
    lv_canvas_set_palette(eyes_canvas_, 0, lv_color32_make(255, 255, 255, 255));
    lv_canvas_set_palette(eyes_canvas_, 1, lv_color32_make(0, 0, 0, 255));

    face_canvas_ = std::make_unique<LvglOledFaceCanvas>();
    face_canvas_->Attach(eyes_canvas_, kEyesWidth, kEyesHeight);

    face_ = std::make_unique<Face>(*face_canvas_, kEyesWidth, kEyesHeight, kEyeSize);
    face_->SetColor(FACE_WHITE, FACE_BLACK);
    face_->RandomBehavior = false;  // XiaoZhi controls emotions; keep blinking/looking natural
    face_->RandomBlink = true;
    face_->RandomLook = true;
    face_->GoToEmotion(eEmotions::Normal);
    last_emotion_ = static_cast<int>(eEmotions::Normal);

    ShowEyes(true);
    face_->Update();

    eyes_timer_ = lv_timer_create(EyesTimerCallback, kEyesRefreshMs, this);
    ESP_LOGI(TAG, "ESP32_Faces animated eyes ready (%dx%d, eyeSize=%u, 20 FPS)",
             kEyesWidth, kEyesHeight, kEyeSize);
}

void OledDisplay::ShowEyes(bool show) {
    if (eyes_canvas_ == nullptr) return;
    eyes_active_ = show;
    if (show) {
        lv_obj_remove_flag(eyes_canvas_, LV_OBJ_FLAG_HIDDEN);
        if (content_left_ != nullptr) lv_obj_add_flag(content_left_, LV_OBJ_FLAG_HIDDEN);
        if (content_right_ != nullptr) lv_obj_add_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(eyes_canvas_, LV_OBJ_FLAG_HIDDEN);
        if (content_left_ != nullptr) lv_obj_remove_flag(content_left_, LV_OBJ_FLAG_HIDDEN);
    }
}

void OledDisplay::ApplySpeakingMotion(bool speaking) {
    if (!face_) return;
    if (speaking) {
        // Subtle lively vertical bounce while XiaoZhi is speaking
        face_->LeftEye.Motion.OffsetY = 2.0f;
        face_->RightEye.Motion.OffsetY = 2.0f;
        face_->LeftEye.Motion.Period = 850;
        face_->RightEye.Motion.Period = 850;
        face_->LeftEye.Motion.Phase = 0.0f;
        face_->RightEye.Motion.Phase = 0.12f;
        face_->RandomLook = false;
        face_->RandomBlink = true;
        face_->LookFront();
    } else {
        face_->LeftEye.Motion.OffsetY = 0.0f;
        face_->RightEye.Motion.OffsetY = 0.0f;
        face_->LeftEye.Motion.Period = 0;
        face_->RightEye.Motion.Period = 0;
    }
}

void OledDisplay::EyesTimerCallback(lv_timer_t* timer) {
    auto* self = static_cast<OledDisplay*>(lv_timer_get_user_data(timer));
    if (self == nullptr || !self->face_ || !self->eyes_active_ || self->power_save_) {
        return;
    }
    self->face_->Update();
}

void OledDisplay::SetStatus(const char* status) {
    LvglDisplay::SetStatus(status);
    if (status == nullptr || !face_) return;

    DisplayLockGuard lock(this);
    if (std::strcmp(status, Lang::Strings::LISTENING) == 0) {
        is_listening_ = true;
        is_speaking_ = false;
        ApplySpeakingMotion(false);
        face_->RandomLook = false;
        face_->RandomBlink = true;
        face_->LookFront();
        face_->GoToEmotion(eEmotions::Focused);
        last_emotion_ = static_cast<int>(eEmotions::Focused);
        ShowEyes(true);
    } else if (std::strcmp(status, Lang::Strings::SPEAKING) == 0) {
        is_listening_ = false;
        is_speaking_ = true;
        ApplySpeakingMotion(true);
        ShowEyes(true);
    } else if (std::strcmp(status, Lang::Strings::STANDBY) == 0) {
        is_listening_ = false;
        is_speaking_ = false;
        ApplySpeakingMotion(false);
        face_->RandomLook = true;
        face_->RandomBlink = true;
        face_->GoToEmotion(eEmotions::Normal);
        last_emotion_ = static_cast<int>(eEmotions::Normal);
    } else if (std::strcmp(status, Lang::Strings::CONNECTING) == 0) {
        is_listening_ = false;
        is_speaking_ = false;
        ApplySpeakingMotion(false);
        face_->RandomLook = false;
        face_->RandomBlink = true;
        face_->LookFront();
        face_->GoToEmotion(eEmotions::Focused);
        last_emotion_ = static_cast<int>(eEmotions::Focused);
    }
}

void OledDisplay::SetChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    if (chat_message_label_ == nullptr) {
        return;
    }

    std::string content_str = content ? content : "";
    std::replace(content_str.begin(), content_str.end(), '\n', ' ');

    lv_anim_delete(chat_message_label_, nullptr);
    if (content_right_ == nullptr) {
        lv_label_set_text(chat_message_label_, content_str.c_str());
        return;
    }

    if (content_str.empty()) {
        lv_label_set_text(chat_message_label_, "");
        lv_obj_add_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
        if (face_) ShowEyes(true);
        return;
    }

    // For important system messages (Wi-Fi setup IP, activation code, errors), show text clearly.
    // During normal voice chat, keep animated ESP32_Faces eyes front-and-center.
    bool is_system = (role != nullptr && std::strcmp(role, "system") == 0);
    if (face_ && !is_system) {
        ShowEyes(true);
        return;
    }

    if (face_) ShowEyes(false);
    lv_label_set_text(chat_message_label_, content_str.c_str());
    lv_obj_remove_flag(content_right_, LV_OBJ_FLAG_HIDDEN);
}

void OledDisplay::RemoveChatMessage(const char* role, const char* content) {
    DisplayLockGuard lock(this);
    if (chat_message_label_ == nullptr || content == nullptr) {
        return;
    }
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
    if (face_) {
        ShowEyes(true);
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

    /* Layer 2: Status bar - for center text labels */
    status_bar_ = lv_obj_create(screen);
    lv_obj_set_size(status_bar_, LV_HOR_RES, 16);
    lv_obj_set_style_radius(status_bar_, 0, 0);
    lv_obj_set_style_bg_opa(status_bar_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(status_bar_, 0, 0);
    lv_obj_set_style_pad_all(status_bar_, 0, 0);
    lv_obj_set_scrollbar_mode(status_bar_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_layout(status_bar_, LV_LAYOUT_NONE, 0);
    lv_obj_align(status_bar_, LV_ALIGN_TOP_MID, 0, 0);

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

    /* Content (128x48 below top bar) */
    content_ = lv_obj_create(container_);
    lv_obj_set_scrollbar_mode(content_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_radius(content_, 0, 0);
    lv_obj_set_style_pad_all(content_, 0, 0);
    lv_obj_set_style_border_width(content_, 0, 0);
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

    static lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_delay(&a, 1000);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_obj_set_style_anim(chat_message_label_, &a, LV_PART_MAIN);
    lv_obj_set_style_anim_duration(chat_message_label_, lv_anim_speed_clamped(60, 300, 60000),
                                   LV_PART_MAIN);

    // Initialize full-width animated spline robot eyes inside content_
    InitEyes_128x64();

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
}

void OledDisplay::SetupUI_128x32() {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    auto text_font = lvgl_theme->text_font()->font();
    auto icon_font = lvgl_theme->icon_font()->font();
    auto large_icon_font = lvgl_theme->large_icon_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);

    container_ = lv_obj_create(screen);
    lv_obj_set_size(container_, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_flex_flow(container_, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(container_, 0, 0);
    lv_obj_set_style_border_width(container_, 0, 0);
    lv_obj_set_style_pad_column(container_, 0, 0);

    content_ = lv_obj_create(container_);
    lv_obj_set_size(content_, 32, 32);
    lv_obj_set_style_pad_all(content_, 0, 0);
    lv_obj_set_style_border_width(content_, 0, 0);
    lv_obj_set_style_radius(content_, 0, 0);

    emotion_label_ = lv_label_create(content_);
    lv_obj_set_style_text_font(emotion_label_, large_icon_font, 0);
    lv_label_set_text(emotion_label_, MATERIAL_SYMBOLS_ROBOT_2);
    lv_obj_center(emotion_label_);

    side_bar_ = lv_obj_create(container_);
    lv_obj_set_size(side_bar_, width_ - 32, 32);
    lv_obj_set_flex_flow(side_bar_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(side_bar_, 0, 0);
    lv_obj_set_style_border_width(side_bar_, 0, 0);
    lv_obj_set_style_radius(side_bar_, 0, 0);
    lv_obj_set_style_pad_row(side_bar_, 0, 0);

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

    static lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_delay(&a, 1000);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_obj_set_style_anim(chat_message_label_, &a, LV_PART_MAIN);
    lv_obj_set_style_anim_duration(chat_message_label_, lv_anim_speed_clamped(60, 300, 60000),
                                   LV_PART_MAIN);
}

bool OledDisplay::SetEmotion(const char* emotion) {
    auto lvgl_theme = static_cast<LvglTheme*>(current_theme_);
    const char* utf8 = noto_emoji_get_utf8(emotion);
    const lv_font_t* emotion_font = lvgl_theme->emoji_font()->font();
    if (utf8 == nullptr) {
        utf8 = material_symbols_get_utf8(emotion);
        emotion_font = lvgl_theme->large_icon_font()->font();
    }

    DisplayLockGuard lock(this);

    // Update fallback glyph for 128x32 and system-message mode
    if (emotion_label_ != nullptr) {
        if (utf8 != nullptr) {
            lv_obj_set_style_text_font(emotion_label_, emotion_font, 0);
            lv_label_set_text(emotion_label_, utf8);
        } else {
            lv_obj_set_style_text_font(emotion_label_, lvgl_theme->emoji_font()->font(), 0);
            lv_label_set_text(emotion_label_, NOTO_EMOJI_NEUTRAL);
        }
    }

    // Drive animated spline robot eyes on 128x64 OLED
    if (face_) {
        eEmotions target = eEmotions::Normal;
        bool matched = MapEmotionToFace(emotion, target);
        // When listening, keep attentive Focused eyes unless server explicitly sends a non-neutral emotion
        if (is_listening_ && target == eEmotions::Normal) {
            target = eEmotions::Focused;
        }
        if (last_emotion_ != static_cast<int>(target) || target == eEmotions::Wink) {
            face_->GoToEmotion(target);
            last_emotion_ = static_cast<int>(target);
        }
        if (target == eEmotions::Normal && !is_listening_ && !is_speaking_) {
            face_->RandomBlink = true;
            face_->RandomLook = true;
        } else if (target == eEmotions::Focused && is_listening_) {
            face_->RandomLook = false;
            face_->LookFront();
        }
        if (is_speaking_) {
            ApplySpeakingMotion(true);
        }
        return matched || (utf8 != nullptr);
    }

    return utf8 != nullptr;
}

void OledDisplay::SetTheme(Theme* theme) {
    DisplayLockGuard lock(this);

    auto lvgl_theme = static_cast<LvglTheme*>(theme);
    auto text_font = lvgl_theme->text_font()->font();

    auto screen = lv_screen_active();
    lv_obj_set_style_text_font(screen, text_font, 0);
}

void OledDisplay::SetPowerSaveMode(bool on) {
    power_save_ = on;
    if (panel_) {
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
