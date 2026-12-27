#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/gpio_led.h"

#include <esp_log.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cmath>
#include <cstdio>

#define TAG "TahaC3Keychain"

class TahaC3KeychainBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2c_master_dev_handle_t mpu_dev_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    GpioLed* led_ = nullptr;
    Button boot_button_;

    // MPU-6050 / MPU-6500 (WHO_AM_I 0x70 clone) state
    bool mpu_ok_ = false;
    uint8_t mpu_addr_ = 0;
    uint8_t mpu_who_ = 0;
    float gx_bias_ = 0, gy_bias_ = 0, gz_bias_ = 0;
    float ax_ = 0, ay_ = 0, az_ = 1.0f;
    float pitch_ = 0, roll_ = 0, temp_c_ = 0;
    float mag_lp_ = 1.0f;
    uint32_t steps_ = 0;
    uint32_t last_saved_steps_ = 0;
    uint32_t shakes_ = 0;
    bool face_down_ = false;
    int saved_volume_ = 70;
    bool led_on_ = false;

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
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        ESP_LOGI(TAG, "SSD1306 OLED ready (0x3C, SDA=6, SCL=7)");
    }

    bool MpuWriteReg(uint8_t reg, uint8_t val) {
        uint8_t buf[2] = {reg, val};
        return i2c_master_transmit(mpu_dev_, buf, 2, 100) == ESP_OK;
    }

    bool MpuReadRegs(uint8_t reg, uint8_t* out, size_t len) {
        return i2c_master_transmit_receive(mpu_dev_, &reg, 1, out, len, 100) == ESP_OK;
    }

    void InitializeMpu6050() {
        const uint8_t candidates[2] = {MPU6050_ADDR_PRIMARY, MPU6050_ADDR_SECONDARY};
        for (uint8_t addr : candidates) {
            if (i2c_master_probe(i2c_bus_, addr, 50) == ESP_OK) {
                i2c_device_config_t dev_cfg = {};
                dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
                dev_cfg.device_address = addr;
                dev_cfg.scl_speed_hz = 400 * 1000;
                if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &mpu_dev_) == ESP_OK) {
                    if (MpuReadRegs(0x75, &mpu_who_, 1)) {
                        mpu_addr_ = addr;
                        break;
                    }
                    i2c_master_bus_rm_device(mpu_dev_);
                    mpu_dev_ = nullptr;
                }
            }
        }
        if (!mpu_dev_) {
            ESP_LOGW(TAG, "MPU-6050 not detected on 0x68/0x69");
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
        for (int i = 0; i < 16; i++) {
            if (MpuReadRegs(0x3B, raw, 14)) {
                int16_t rgx = (int16_t)((raw[8] << 8) | raw[9]);
                int16_t rgy = (int16_t)((raw[10] << 8) | raw[11]);
                int16_t rgz = (int16_t)((raw[12] << 8) | raw[13]);
                sx += rgx / 65.5f;
                sy += rgy / 65.5f;
                sz += rgz / 65.5f;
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
        ESP_LOGI(TAG, "MPU-6050 ready (addr=0x%02X, WHO_AM_I=0x%02X)", mpu_addr_, mpu_who_);

        xTaskCreate([](void* arg) {
            static_cast<TahaC3KeychainBoard*>(arg)->ImuTaskLoop();
        }, "imu_task", 3072, this, 4, nullptr);
    }

    void ImuTaskLoop() {
        bool above_step = false;
        uint8_t shake_hits = 0;
        int64_t last_step_ms = 0, last_shake_ms = 0, shake_win_ms = 0;
        int64_t last_tap_ms = 0, pending_tap_ms = 0, flip_ms = 0;
        int64_t free_fall_ms = 0, impact_ms = 0;

        while (true) {
            vTaskDelay(pdMS_TO_TICKS(30)); // ~33 Hz
            uint8_t raw[14];
            if (!MpuReadRegs(0x3B, raw, 14)) continue;

            int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t ry = (int16_t)((raw[2] << 8) | raw[3]);
            int16_t rz = (int16_t)((raw[4] << 8) | raw[5]);
            int16_t rt = (int16_t)((raw[6] << 8) | raw[7]);
            int16_t rgx = (int16_t)((raw[8] << 8) | raw[9]);
            int16_t rgy = (int16_t)((raw[10] << 8) | raw[11]);
            int16_t rgz = (int16_t)((raw[12] << 8) | raw[13]);

            float nax = rx / 8192.0f;
            float nay = ry / 8192.0f;
            float naz = rz / 8192.0f;
            float gx = rgx / 65.5f - gx_bias_;
            float gy = rgy / 65.5f - gy_bias_;
            (void)rgz;

            ax_ = ax_ * 0.65f + nax * 0.35f;
            ay_ = ay_ * 0.65f + nay * 0.35f;
            az_ = az_ * 0.65f + naz * 0.35f;
            temp_c_ = (rt / 340.0f) + 36.53f;
            pitch_ = std::atan2(-ax_, std::sqrt(ay_ * ay_ + az_ * az_)) * 57.2958f;
            roll_ = std::atan2(ay_, az_) * 57.2958f;

            float mag = std::sqrt(nax * nax + nay * nay + naz * naz);
            float dyn = mag - mag_lp_;
            mag_lp_ = mag_lp_ * 0.88f + mag * 0.12f;
            float abs_dyn = std::fabs(dyn);
            int64_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;

            // Flip face-down to mute (DND)
            if (az_ < -0.75f && std::fabs(ax_) < 0.55f && std::fabs(ay_) < 0.55f) {
                if (flip_ms == 0) flip_ms = now;
                else if (!face_down_ && (now - flip_ms) > 1500) {
                    face_down_ = true;
                    Application::GetInstance().Schedule([this]() {
                        auto* codec = GetAudioCodec();
                        saved_volume_ = codec->output_volume() > 0 ? codec->output_volume() : 70;
                        codec->SetOutputVolume(0);
                        GetDisplay()->SetEmotion("sleepy");
                        GetDisplay()->ShowNotification("Muted (DND)", 1800);
                    });
                }
            } else if (az_ > 0.35f) {
                flip_ms = 0;
                if (face_down_) {
                    face_down_ = false;
                    Application::GetInstance().Schedule([this]() {
                        GetAudioCodec()->SetOutputVolume(saved_volume_);
                        GetDisplay()->SetEmotion("happy");
                        GetDisplay()->ShowNotification("Awake!", 1500);
                    });
                }
            }

            // Fall / Drop detection
            if (mag < 0.38f) {
                free_fall_ms = now;
            } else if (free_fall_ms > 0 && (now - free_fall_ms) < 900 && mag > 2.25f) {
                impact_ms = now;
                free_fall_ms = 0;
            } else if (free_fall_ms > 0 && (now - free_fall_ms) >= 900) {
                free_fall_ms = 0;
            }
            if (impact_ms > 0 && (now - impact_ms) > 2500) {
                if (abs_dyn < 0.18f && std::fabs(az_) > 0.6f) {
                    Application::GetInstance().Schedule([]() {
                        Application::GetInstance().Alert("Fall", "Fall detected!", "shocked");
                    });
                }
                impact_ms = 0;
            }

            // Shake reactions
            if (abs_dyn > 0.90f && (now - last_shake_ms) > 1200) {
                shake_hits++;
                shake_win_ms = now;
                if (abs_dyn > 1.75f) {
                    shakes_++;
                    last_shake_ms = now;
                    shake_hits = 0;
                    Application::GetInstance().Schedule([this]() {
                        Application::GetInstance().StopListening();
                        GetDisplay()->SetEmotion("confused");
                        GetDisplay()->ShowNotification("Whoa! Dizzy", 1800);
                    });
                    continue;
                }
                if (shake_hits >= 2) {
                    shakes_++;
                    last_shake_ms = now;
                    shake_hits = 0;
                    Application::GetInstance().Schedule([this]() {
                        GetDisplay()->SetEmotion("surprised");
                        GetDisplay()->ShowNotification("Shake!", 1500);
                    });
                    continue;
                }
            }
            if (shake_hits > 0 && (now - shake_win_ms) > 450) shake_hits = 0;

            // Double-tap case -> Toggle XiaoZhi AI voice chat!
            if (abs_dyn > 1.25f && std::fabs(gx) < 160.0f && std::fabs(gy) < 160.0f && (now - last_tap_ms) > 100) {
                last_tap_ms = now;
                if (pending_tap_ms > 0 && (now - pending_tap_ms) >= 110 && (now - pending_tap_ms) <= 460) {
                    pending_tap_ms = 0;
                    Application::GetInstance().Schedule([]() {
                        Application::GetInstance().ToggleChatState();
                    });
                    continue;
                }
                pending_tap_ms = now;
            }
            if (pending_tap_ms > 0 && (now - pending_tap_ms) > 500) {
                pending_tap_ms = 0;
            }

            // Step counter
            if (!above_step && dyn > 0.28f && (now - last_step_ms) > 300) {
                above_step = true;
                last_step_ms = now;
                steps_++;
                if (steps_ - last_saved_steps_ >= 50) SaveStepsToNvs();
            } else if (above_step && dyn < 0.08f) {
                above_step = false;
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

        mcp.AddTool("self.imu.get_status",
            "Read the pocket keychain MPU-6050 motion sensor (steps, shakes, temperature in C, pitch, roll, face_down mute state).",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                char buf[192];
                snprintf(buf, sizeof(buf),
                    "{\"ok\":%s,\"addr\":\"0x%02X\",\"who\":\"0x%02X\",\"steps\":%lu,\"shakes\":%lu,\"temp_c\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"face_down\":%s}",
                    mpu_ok_ ? "true" : "false", mpu_addr_, mpu_who_,
                    (unsigned long)steps_, (unsigned long)shakes_,
                    temp_c_, pitch_, roll_, face_down_ ? "true" : "false");
                return std::string(buf);
            });

        mcp.AddTool("self.imu.reset_steps",
            "Reset the pocket keychain step counter to zero.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                steps_ = 0;
                SaveStepsToNvs();
                return true;
            });

        mcp.AddTool("self.led.set",
            "Turn the ESP32-C3 blue status LED (GPIO8) on or off.",
            PropertyList({Property("on", kPropertyTypeBoolean)}),
            [this](const PropertyList& props) -> ReturnValue {
                led_on_ = props["on"].value<bool>();
                if (led_) {
                    if (led_on_) led_->TurnOn();
                    else led_->TurnOff();
                }
                return led_on_;
            });

        mcp.AddTool("self.face.set_mode",
            "Change the OLED robot eye face mode immediately. Supported modes: normal, happy, glee, angry, furious, sad, love, star, starstruck, surprised, awe, wink, sleepy, skeptic, focused, scared, wince, squint, worried, annoyed, frustrated, suspicious, unimpressed, content, dazed. Use 'star' for star eyes / sparkle mode.",
            PropertyList({Property("mode", kPropertyTypeString)}),
            [this](const PropertyList& props) -> ReturnValue {
                std::string mode = props["mode"].value<std::string>();
                ESP_LOGI(TAG, "MCP self.face.set_mode('%s')", mode.c_str());
                bool ok = false;
                if (display_) {
                    ok = display_->SetEmotion(mode.c_str());
                }
                if (ok) {
                    return std::string("Face mode changed to: ") + mode;
                }
                return std::string("Unknown mode '") + mode + "'. Supported: normal, happy, glee, angry, furious, sad, love, star, surprised, awe, wink, sleepy, skeptic, focused, scared, wince, squint, worried, annoyed, frustrated, suspicious, unimpressed, content, dazed";
            });

        mcp.AddTool("self.face.list_modes",
            "List all available OLED animated robot eye face modes and total count (call this when asked how many face modes exist or what faces you can make).",
            PropertyList(),
            [](const PropertyList&) -> ReturnValue {
                return std::string("{\"count\":24,\"modes\":[\"normal\",\"happy\",\"glee\",\"angry\",\"furious\",\"sad\",\"love\",\"star\",\"surprised\",\"awe\",\"wink\",\"sleepy\",\"skeptic\",\"focused\",\"scared\",\"wince\",\"squint\",\"worried\",\"annoyed\",\"frustrated\",\"suspicious\",\"unimpressed\",\"content\",\"dazed\"],\"note\":\"star uses pulsing 4-point star sparkle eyes (Starstruck); love uses pulsing heart eyes.\"}");
            });

        mcp.AddTool("self.display.set_emotion",
            "Change the OLED animated face emotion (normal, neutral, happy, laughing, glee, funny, sad, crying, angry, furious, love, loving, kissy, delicious, star, starstruck, surprised, shocked, awe, thinking, focused, confused, skeptic, wink, cool, silly, sleepy, embarrassed, wince, scared, squint, worried, annoyed, frustrated, suspicious, unimpressed, content, dazed).",
            PropertyList({Property("emotion", kPropertyTypeString)}),
            [this](const PropertyList& props) -> ReturnValue {
                std::string emo = props["emotion"].value<std::string>();
                ESP_LOGI(TAG, "MCP self.display.set_emotion('%s')", emo.c_str());
                if (display_) display_->SetEmotion(emo.c_str());
                return std::string("ok:") + emo;
            });
    }

public:
    TahaC3KeychainBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        LoadStepsFromNvs();
        led_ = new GpioLed(BUILTIN_LED_GPIO, 1); // Active-LOW blue LED on GPIO8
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
        return display_;
    }
};

DECLARE_BOARD(TahaC3KeychainBoard);
