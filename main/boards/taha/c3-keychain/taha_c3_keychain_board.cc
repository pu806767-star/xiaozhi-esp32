#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/led.h"

#include <esp_log.h>
#include <esp_netif.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/temperature_sensor.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

#define TAG "TahaC3Keychain"

// Lightweight active-LOW GPIO LED controller for ESP32-C3 SuperMini (GPIO 8).
// Supports voice modes: "on", "off", "blink", "fast_blink", and "auto".
class KeychainLed : public Led {
private:
    gpio_num_t gpio_;
    bool active_low_;
    esp_timer_handle_t timer_ = nullptr;
    std::mutex mutex_;
    std::string mode_ = "auto";
    bool level_on_ = false;

    void ApplyLevel(bool on) {
        level_on_ = on;
        int lvl = active_low_ ? (on ? 0 : 1) : (on ? 1 : 0);
        gpio_set_level(gpio_, lvl);
    }

    void StopTimer() {
        if (timer_) esp_timer_stop(timer_);
    }

    void StartBlink(uint64_t interval_ms) {
        StopTimer();
        ApplyLevel(true);
        if (timer_) esp_timer_start_periodic(timer_, interval_ms * 1000ULL);
    }

    void ApplyModeLocked(const std::string& m) {
        if (m == "on") {
            StopTimer();
            ApplyLevel(true);
        } else if (m == "off") {
            StopTimer();
            ApplyLevel(false);
        } else if (m == "blink") {
            StartBlink(500);
        } else if (m == "fast_blink") {
            StartBlink(120);
        }
    }

public:
    KeychainLed(gpio_num_t gpio, bool active_low) : gpio_(gpio), active_low_(active_low) {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = (1ULL << static_cast<int>(gpio_));
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io_conf);
        ApplyLevel(false);

        esp_timer_create_args_t args = {};
        args.callback = [](void* arg) {
            auto* self = static_cast<KeychainLed*>(arg);
            std::lock_guard<std::mutex> lock(self->mutex_);
            self->ApplyLevel(!self->level_on_);
        };
        args.arg = this;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "kc_led_tmr";
        esp_timer_create(&args, &timer_);
    }

    ~KeychainLed() override {
        if (timer_) {
            esp_timer_stop(timer_);
            esp_timer_delete(timer_);
        }
    }

    bool SetMode(const std::string& mode) {
        if (mode != "on" && mode != "off" && mode != "blink" &&
            mode != "fast_blink" && mode != "auto") {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        mode_ = mode;
        if (mode_ == "auto") {
            StopTimer();
            ApplyLevel(false);
        } else {
            ApplyModeLocked(mode_);
        }
        ESP_LOGI(TAG, "LED GPIO%d mode -> %s", static_cast<int>(gpio_), mode_.c_str());
        return true;
    }

    const char* GetMode() const { return mode_.c_str(); }

    void OnStateChanged() override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (mode_ != "auto") return;  // Keep user's explicit voice LED mode

        auto state = Application::GetInstance().GetDeviceState();
        switch (state) {
            case kDeviceStateStarting:
            case kDeviceStateUpgrading:
                StartBlink(150);
                break;
            case kDeviceStateWifiConfiguring:
            case kDeviceStateActivating:
                StartBlink(500);
                break;
            case kDeviceStateListening:
            case kDeviceStateSpeaking:
            case kDeviceStateNotifying:
                StopTimer();
                ApplyLevel(true);
                break;
            default:
                StopTimer();
                ApplyLevel(false);
                break;
        }
    }
};

class TahaC3KeychainBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2c_master_dev_handle_t mpu_dev_ = nullptr;
    std::mutex i2c_mutex_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    OledDisplay* display_ = nullptr;
    KeychainLed* led_ = nullptr;
    Button boot_button_;
    temperature_sensor_handle_t chip_temp_sensor_ = nullptr;
    esp_timer_handle_t reboot_timer_ = nullptr;

    // MPU-6050 / MPU-6500 (WHO_AM_I 0x70 clone) state on shared GPIO 6/7 I2C bus
    bool mpu_ok_ = false;
    uint8_t mpu_addr_ = 0;
    uint8_t mpu_who_ = 0;
    float gx_bias_ = 0, gy_bias_ = 0, gz_bias_ = 0;
    float ax_ = 0, ay_ = 0, az_ = 1.0f;
    float pitch_ = 0, roll_ = 0, mpu_temp_c_ = 0, accel_g_ = 1.0f;
    float mag_lp_ = 1.0f;
    bool shaking_ = false;
    bool face_down_ = false;
    bool motion_reactions_enabled_ = true;
    uint32_t steps_ = 0;
    uint32_t last_saved_steps_ = 0;
    uint32_t shakes_ = 0;
    int saved_volume_ = 70;
    bool muted_ = false;

    void LoadStepsFromNvs() {
        nvs_handle_t h;
        if (nvs_open("keychain", NVS_READONLY, &h) == ESP_OK) {
            nvs_get_u32(h, "steps", &steps_);
            last_saved_steps_ = steps_;
            nvs_close(h);
        }
    }

    void SaveStepsToNvs() {
        nvs_handle_t h;
        if (nvs_open("keychain", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u32(h, "steps", steps_);
            nvs_commit(h);
            nvs_close(h);
            last_saved_steps_ = steps_;
        }
    }

    void InitializeChipTempSensor() {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
        if (temperature_sensor_install(&cfg, &chip_temp_sensor_) == ESP_OK &&
            temperature_sensor_enable(chip_temp_sensor_) == ESP_OK) {
            ESP_LOGI(TAG, "ESP32-C3 internal temperature sensor ready");
        } else {
            chip_temp_sensor_ = nullptr;
            ESP_LOGW(TAG, "ESP32-C3 internal temperature sensor unavailable");
        }
    }

    float ReadChipTempC() {
        float t = 0.0f;
        if (chip_temp_sensor_ && temperature_sensor_get_celsius(chip_temp_sensor_, &t) == ESP_OK) {
            return t;
        }
        return -999.0f;
    }

    void InitializeI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus_));
        ESP_LOGI(TAG, "Shared I2C bus ready (SDA=GPIO%d, SCL=GPIO%d)",
                 static_cast<int>(DISPLAY_SDA_PIN), static_cast<int>(DISPLAY_SCL_PIN));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };

        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "SSD1306 init failed");
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        ESP_LOGI(TAG, "SSD1306 OLED ready (0x3C, SDA=%d, SCL=%d)",
                 static_cast<int>(DISPLAY_SDA_PIN), static_cast<int>(DISPLAY_SCL_PIN));
    }

    bool MpuWriteReg(uint8_t reg, uint8_t val) {
        if (!mpu_dev_) return false;
        std::lock_guard<std::mutex> lock(i2c_mutex_);
        uint8_t buf[2] = {reg, val};
        return i2c_master_transmit(mpu_dev_, buf, 2, 100) == ESP_OK;
    }

    bool MpuReadRegs(uint8_t reg, uint8_t* out, size_t len) {
        if (!mpu_dev_) return false;
        std::lock_guard<std::mutex> lock(i2c_mutex_);
        return i2c_master_transmit_receive(mpu_dev_, &reg, 1, out, len, 100) == ESP_OK;
    }

    void InitializeMpu6050() {
        const uint8_t candidates[2] = {MPU6050_ADDR_PRIMARY, MPU6050_ADDR_SECONDARY};
        for (uint8_t addr : candidates) {
            esp_err_t probe_res;
            {
                std::lock_guard<std::mutex> lock(i2c_mutex_);
                probe_res = i2c_master_probe(i2c_bus_, addr, 50);
            }
            if (probe_res == ESP_OK) {
                i2c_device_config_t dev_cfg = {};
                dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
                dev_cfg.device_address = addr;
                dev_cfg.scl_speed_hz = 400 * 1000;
                esp_err_t add_res;
                {
                    std::lock_guard<std::mutex> lock(i2c_mutex_);
                    add_res = i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &mpu_dev_);
                }
                if (add_res == ESP_OK) {
                    if (MpuReadRegs(0x75, &mpu_who_, 1)) {
                        mpu_addr_ = addr;
                        break;
                    }
                    std::lock_guard<std::mutex> lock(i2c_mutex_);
                    i2c_master_bus_rm_device(mpu_dev_);
                    mpu_dev_ = nullptr;
                }
            }
        }
        if (!mpu_dev_) {
            ESP_LOGW(TAG, "MPU-6050 not detected on 0x68/0x69 (continuing without IMU)");
            return;
        }
        MpuWriteReg(0x6B, 0x00); // Wake
        vTaskDelay(pdMS_TO_TICKS(30));
        MpuWriteReg(0x1C, 0x08); // +/-4g
        MpuWriteReg(0x1B, 0x08); // +/-500 dps
        MpuWriteReg(0x1A, 0x03); // DLPF ~44 Hz

        // Quick gyro bias calibration
        double sx = 0, sy = 0, sz = 0;
        int ok_cnt = 0;
        uint8_t raw[14];
        for (int i = 0; i < 12; i++) {
            if (MpuReadRegs(0x3B, raw, 14)) {
                sx += static_cast<int16_t>((raw[8] << 8) | raw[9]) / 65.5f;
                sy += static_cast<int16_t>((raw[10] << 8) | raw[11]) / 65.5f;
                sz += static_cast<int16_t>((raw[12] << 8) | raw[13]) / 65.5f;
                ok_cnt++;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (ok_cnt > 0) {
            gx_bias_ = sx / ok_cnt;
            gy_bias_ = sy / ok_cnt;
            gz_bias_ = sz / ok_cnt;
        }
        mpu_ok_ = true;
        ESP_LOGI(TAG, "MPU-6050 ready (addr=0x%02X, WHO_AM_I=0x%02X, shared GPIO6/7)", mpu_addr_, mpu_who_);

        xTaskCreate([](void* arg) {
            static_cast<TahaC3KeychainBoard*>(arg)->ImuTaskLoop();
        }, "imu_task", 3072, this, 3, nullptr);
    }

    const char* GetOrientationName() const {
        if (az_ < -0.65f) return "upside_down";
        if (ax_ > 0.45f) return "tilted_forward";
        if (ax_ < -0.45f) return "tilted_back";
        if (ay_ > 0.45f) return "tilted_right";
        if (ay_ < -0.45f) return "tilted_left";
        return "upright";
    }

    void ImuTaskLoop() {
        bool above_step = false;
        uint8_t shake_hits = 0;
        int64_t last_step_ms = 0, last_shake_ms = 0, shake_win_ms = 0;
        int64_t last_tilt_react_ms = 0;
        int64_t flip_ms = 0;
        float prev_pitch = 0, prev_roll = 0;
        bool init_angles = false;

        while (true) {
            vTaskDelay(pdMS_TO_TICKS(83)); // ~12 Hz (gentle on shared I2C + single-core C3)
            uint8_t raw[14];
            if (!MpuReadRegs(0x3B, raw, 14)) {
                mpu_ok_ = false;
                vTaskDelay(pdMS_TO_TICKS(250));
                continue;
            }
            mpu_ok_ = true;

            int16_t rx = static_cast<int16_t>((raw[0] << 8) | raw[1]);
            int16_t ry = static_cast<int16_t>((raw[2] << 8) | raw[3]);
            int16_t rz = static_cast<int16_t>((raw[4] << 8) | raw[5]);
            int16_t rt = static_cast<int16_t>((raw[6] << 8) | raw[7]);
            int16_t rgx = static_cast<int16_t>((raw[8] << 8) | raw[9]);
            int16_t rgy = static_cast<int16_t>((raw[10] << 8) | raw[11]);

            float nax = rx / 8192.0f;
            float nay = ry / 8192.0f;
            float naz = rz / 8192.0f;
            (void)rgx;
            (void)rgy;

            ax_ = ax_ * 0.65f + nax * 0.35f;
            ay_ = ay_ * 0.65f + nay * 0.35f;
            az_ = az_ * 0.65f + naz * 0.35f;
            mpu_temp_c_ = (rt / 340.0f) + 36.53f;
            pitch_ = std::atan2(-ax_, std::sqrt(ay_ * ay_ + az_ * az_)) * 57.2958f;
            roll_ = std::atan2(ay_, az_) * 57.2958f;

            float mag = std::sqrt(nax * nax + nay * nay + naz * naz);
            accel_g_ = mag;
            float dyn = mag - mag_lp_;
            mag_lp_ = mag_lp_ * 0.85f + mag * 0.15f;
            float abs_dyn = std::fabs(dyn);
            shaking_ = (abs_dyn > 0.80f);
            int64_t now = esp_timer_get_time() / 1000LL;

            if (!init_angles) {
                prev_pitch = pitch_;
                prev_roll = roll_;
                init_angles = true;
            }
            float angle_delta = std::fabs(pitch_ - prev_pitch) + std::fabs(roll_ - prev_roll);
            prev_pitch = pitch_;
            prev_roll = roll_;

            // Step counter
            if (!above_step && dyn > 0.28f && (now - last_step_ms) > 300) {
                above_step = true;
                last_step_ms = now;
                steps_++;
                if (steps_ - last_saved_steps_ >= 50) SaveStepsToNvs();
            } else if (above_step && dyn < 0.08f) {
                above_step = false;
            }

            if (!motion_reactions_enabled_) continue;

            // Flip face-down to mute (DND)
            if (az_ < -0.75f && std::fabs(ax_) < 0.55f && std::fabs(ay_) < 0.55f) {
                if (flip_ms == 0) flip_ms = now;
                else if (!face_down_ && (now - flip_ms) > 1500) {
                    face_down_ = true;
                    Application::GetInstance().Schedule([this]() {
                        auto* codec = GetAudioCodec();
                        if (codec->output_volume() > 0) saved_volume_ = codec->output_volume();
                        codec->SetOutputVolume(0);
                        muted_ = true;
                        if (display_) {
                            display_->SetEmotion("sleepy");
                            display_->ShowNotification("Muted (DND)", 1800);
                        }
                    });
                }
            } else if (az_ > 0.35f) {
                flip_ms = 0;
                if (face_down_) {
                    face_down_ = false;
                    Application::GetInstance().Schedule([this]() {
                        GetAudioCodec()->SetOutputVolume(saved_volume_);
                        muted_ = false;
                        if (display_) {
                            display_->SetEmotion("happy");
                            display_->ShowNotification("Awake!", 1500);
                        }
                    });
                }
            }

            // Shake reaction -> Dizzy / Angry / Surprised
            if (abs_dyn > 0.90f && (now - last_shake_ms) > 2500) {
                shake_hits++;
                shake_win_ms = now;
                if (abs_dyn > 1.65f) {
                    shakes_++;
                    last_shake_ms = now;
                    shake_hits = 0;
                    Application::GetInstance().Schedule([this]() {
                        if (display_) {
                            display_->SetEmotion("dazed");
                            display_->ShowNotification("Whoa! Dizzy", 1800);
                        }
                    });
                    continue;
                }
                if (shake_hits >= 2) {
                    shakes_++;
                    last_shake_ms = now;
                    shake_hits = 0;
                    Application::GetInstance().Schedule([this]() {
                        if (display_) {
                            display_->SetEmotion("surprised");
                            display_->ShowNotification("Shake!", 1500);
                        }
                    });
                    continue;
                }
            }
            if (shake_hits > 0 && (now - shake_win_ms) > 550) shake_hits = 0;

            // Sharp tilt / pickup reaction -> Awe / Surprised
            if (angle_delta > 42.0f && (now - last_tilt_react_ms) > 4000 &&
                (now - last_shake_ms) > 2500 && !face_down_) {
                last_tilt_react_ms = now;
                Application::GetInstance().Schedule([this]() {
                    if (display_) {
                        display_->SetEmotion("awe");
                    }
                });
            }
        }
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        boot_button_.OnLongPress([this]() {
            EnterWifiConfigMode();
        });
    }

    void InitializeMcpTools() {
        auto& mcp = McpServer::GetInstance();

        // ------------------------------------------------------------------
        // 1. OLED Display Controls (self.screen.set_theme is already built-in
        //    in mcp_tools.cc and routed to OledDisplay::SetTheme() hardware invert!)
        // ------------------------------------------------------------------
        mcp.AddTool("self.screen.set_brightness",
            "Set the OLED screen brightness from 0 (dimmest) to 100 (brightest) via SSD1306 contrast register.",
            PropertyList({Property("brightness", kPropertyTypeInteger, 0, 100)}),
            [this](const PropertyList& props) -> ReturnValue {
                uint8_t b = static_cast<uint8_t>(props["brightness"].value<int>());
                return display_ ? display_->SetBrightness(b) : false;
            });

        mcp.AddTool("self.screen.set_power",
            "Turn the OLED screen on (true) or off (false) without turning off the AI assistant.",
            PropertyList({Property("on", kPropertyTypeBoolean)}),
            [this](const PropertyList& props) -> ReturnValue {
                bool on = props["on"].value<bool>();
                return display_ ? display_->SetScreenPower(on) : false;
            });

        // ------------------------------------------------------------------
        // 2. Audio Controls (unique alongside built-in self.audio_speaker.set_volume)
        // ------------------------------------------------------------------
        mcp.AddTool("self.audio.set_volume",
            "Set the MAX98357A speaker volume from 0 to 100.",
            PropertyList({Property("volume", kPropertyTypeInteger, 0, 100)}),
            [this](const PropertyList& props) -> ReturnValue {
                int vol = props["volume"].value<int>();
                if (vol < 0) vol = 0;
                if (vol > 100) vol = 100;
                if (vol > 0) {
                    saved_volume_ = vol;
                    muted_ = false;
                } else {
                    muted_ = true;
                }
                GetAudioCodec()->SetOutputVolume(vol);
                return vol;
            });

        mcp.AddTool("self.audio.set_mute",
            "Mute (true) or unmute (false) the speaker audio output.",
            PropertyList({Property("muted", kPropertyTypeBoolean)}),
            [this](const PropertyList& props) -> ReturnValue {
                bool mute = props["muted"].value<bool>();
                auto* codec = GetAudioCodec();
                if (mute) {
                    if (codec->output_volume() > 0) saved_volume_ = codec->output_volume();
                    codec->SetOutputVolume(0);
                    muted_ = true;
                } else {
                    codec->SetOutputVolume(saved_volume_ > 0 ? saved_volume_ : 70);
                    muted_ = false;
                }
                return muted_;
            });

        // ------------------------------------------------------------------
        // 3. MPU-6050 Motion, Orientation & Temperature (shared GPIO 6/7 I2C)
        // ------------------------------------------------------------------
        mcp.AddTool("self.motion.get_status",
            "Get live MPU-6050 orientation (upright, tilted_left, tilted_right, tilted_forward, tilted_back, upside_down), pitch/roll angles, acceleration, shake state, step count, sensor temperature in C, and motion_reactions enabled status.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                char buf[288];
                snprintf(buf, sizeof(buf),
                    "{\"ok\":%s,\"addr\":\"0x%02X\",\"who\":\"0x%02X\",\"orientation\":\"%s\",\"pitch\":%.1f,\"roll\":%.1f,\"accel_g\":%.2f,\"shaking\":%s,\"steps\":%lu,\"shakes\":%lu,\"temp_c\":%.1f,\"face_down\":%s,\"reactions_enabled\":%s}",
                    mpu_ok_ ? "true" : "false", mpu_addr_, mpu_who_,
                    GetOrientationName(), pitch_, roll_, accel_g_,
                    shaking_ ? "true" : "false",
                    (unsigned long)steps_, (unsigned long)shakes_,
                    mpu_temp_c_,
                    face_down_ ? "true" : "false",
                    motion_reactions_enabled_ ? "true" : "false");
                return std::string(buf);
            });

        mcp.AddTool("self.motion.set_reactions",
            "Enable (true) or disable (false) automatic MPU-6050 motion-triggered face reactions (shake, tilt/pickup, flip mute).",
            PropertyList({Property("enabled", kPropertyTypeBoolean)}),
            [this](const PropertyList& props) -> ReturnValue {
                motion_reactions_enabled_ = props["enabled"].value<bool>();
                ESP_LOGI(TAG, "Motion reactions -> %s", motion_reactions_enabled_ ? "ON" : "OFF");
                return motion_reactions_enabled_;
            });

        mcp.AddTool("self.imu.reset_steps",
            "Reset the pocket keychain step counter to zero.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                steps_ = 0;
                SaveStepsToNvs();
                return true;
            });

        // ------------------------------------------------------------------
        // 4. Onboard LED Control (GPIO 8, active-LOW)
        // ------------------------------------------------------------------
        mcp.AddTool("self.led.set_mode",
            "Control the ESP32-C3 onboard LED on GPIO8. Supported modes: 'on', 'off', 'blink', 'fast_blink', 'auto'.",
            PropertyList({Property("mode", kPropertyTypeString)}),
            [this](const PropertyList& props) -> ReturnValue {
                std::string mode = props["mode"].value<std::string>();
                if (led_ && led_->SetMode(mode)) {
                    return std::string("LED mode set to: ") + mode;
                }
                return std::string("Invalid mode. Use: on, off, blink, fast_blink, auto");
            });

        // ------------------------------------------------------------------
        // 5. ESP32-C3 System Diagnostics & Safe Reboot
        // ------------------------------------------------------------------
        mcp.AddTool("self.device.get_status",
            "Get full ESP32-C3 diagnostics: internal chip temp (C), MPU-6050 temp (C), Wi-Fi RSSI, IP address, uptime seconds, free/min heap RAM, OLED theme, brightness, screen_on, volume, muted, active face mode, LED mode, and motion_reactions.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                wifi_ap_record_t ap = {};
                int rssi = (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) ? ap.rssi : 0;

                char ip_str[16] = "0.0.0.0";
                esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
                if (netif) {
                    esp_netif_ip_info_t ip_info = {};
                    if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK) {
                        snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&ip_info.ip));
                    }
                }

                uint32_t uptime_s = static_cast<uint32_t>(esp_timer_get_time() / 1000000ULL);
                int vol = GetAudioCodec()->output_volume();
                char buf[384];
                snprintf(buf, sizeof(buf),
                    "{\"chip_temp_c\":%.1f,\"mpu_temp_c\":%.1f,\"wifi_rssi\":%d,\"ip\":\"%s\",\"uptime_s\":%lu,\"free_heap\":%lu,\"min_heap\":%lu,\"theme\":\"%s\",\"brightness\":%u,\"screen_on\":%s,\"volume\":%d,\"muted\":%s,\"face_mode\":\"%s\",\"led_mode\":\"%s\",\"motion_reactions\":%s}",
                    ReadChipTempC(), mpu_temp_c_, rssi, ip_str,
                    (unsigned long)uptime_s,
                    (unsigned long)esp_get_free_heap_size(),
                    (unsigned long)esp_get_minimum_free_heap_size(),
                    display_ ? display_->GetThemeName() : "dark",
                    display_ ? display_->GetBrightness() : 100,
                    (display_ && display_->IsScreenOn()) ? "true" : "false",
                    vol, muted_ ? "true" : "false",
                    display_ ? display_->GetActiveFaceMode() : "Normal",
                    led_ ? led_->GetMode() : "auto",
                    motion_reactions_enabled_ ? "true" : "false");
                return std::string(buf);
            });

        mcp.AddTool("self.device.reboot",
            "Safely reboot the ESP32-C3 keychain when explicitly requested by the user.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ESP_LOGW(TAG, "Voice-requested reboot scheduled in 1.5s");
                if (!reboot_timer_) {
                    esp_timer_create_args_t args = {};
                    args.callback = [](void*) { esp_restart(); };
                    args.name = "kc_reboot";
                    esp_timer_create(&args, &reboot_timer_);
                }
                if (reboot_timer_) {
                    esp_timer_stop(reboot_timer_);
                    esp_timer_start_once(reboot_timer_, 1500 * 1000ULL);
                }
                return std::string("Rebooting device in 1.5 seconds.");
            });

        // ------------------------------------------------------------------
        // 6. ESP32_Faces Animated Eye Mode Controls
        // ------------------------------------------------------------------
        mcp.AddTool("self.face.set_mode",
            "Change the OLED robot eye face mode immediately (holds for 25s). Supported: normal, happy, glee, angry, furious, sad, love, star, starstruck, surprised, awe, wink, sleepy, skeptic, focused, scared, wince, squint, worried, annoyed, frustrated, suspicious, unimpressed, content, dazed. Use 'star' for star/sparkle eyes.",
            PropertyList({Property("mode", kPropertyTypeString)}),
            [this](const PropertyList& props) -> ReturnValue {
                std::string mode = props["mode"].value<std::string>();
                ESP_LOGI(TAG, "MCP self.face.set_mode('%s')", mode.c_str());
                if (display_ && display_->SetEmotion(mode.c_str())) {
                    return std::string("Face mode changed to: ") + mode;
                }
                return std::string("Unknown mode '") + mode + "'. Supported: normal, happy, glee, angry, furious, sad, love, star, surprised, awe, wink, sleepy, skeptic, focused, scared, wince, squint";
            });

        mcp.AddTool("self.face.list_modes",
            "List all available OLED animated robot eye face modes and total count.",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                return std::string("{\"count\":24,\"modes\":[\"normal\",\"happy\",\"glee\",\"angry\",\"furious\",\"sad\",\"love\",\"star\",\"surprised\",\"awe\",\"wink\",\"sleepy\",\"skeptic\",\"focused\",\"scared\",\"wince\",\"squint\",\"worried\",\"annoyed\",\"frustrated\",\"suspicious\",\"unimpressed\",\"content\",\"dazed\"],\"note\":\"star uses pulsing 4-point star sparkle eyes (Starstruck); love uses pulsing heart eyes.\"}");
            });
    }

public:
    TahaC3KeychainBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        LoadStepsFromNvs();
        InitializeChipTempSensor();
        led_ = new KeychainLed(BUILTIN_LED_GPIO, true);  // Active-LOW blue LED on GPIO 8
        InitializeI2c();
        InitializeSsd1306Display();
        InitializeMpu6050();
        InitializeButtons();
        InitializeMcpTools();
    }

    virtual Led* GetLed() override {
        return led_;
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecDuplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        if (display_) return display_;
        static NoDisplay fallback;
        return &fallback;
    }
};

DECLARE_BOARD(TahaC3KeychainBoard);
