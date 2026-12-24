#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "assets/lang_config.h"
#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <nvs.h>
#include <cstring>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#ifdef SH1106
#include <esp_lcd_panel_sh1106.h>
#endif
#include "display/haci_motion.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
namespace {
constexpr gpio_num_t HACI_IMU_SDA = GPIO_NUM_8;
constexpr gpio_num_t HACI_IMU_SCL = GPIO_NUM_9;
static_assert(HACI_IMU_SDA != DISPLAY_SDA_PIN && HACI_IMU_SDA != DISPLAY_SCL_PIN &&
              HACI_IMU_SCL != DISPLAY_SDA_PIN && HACI_IMU_SCL != DISPLAY_SCL_PIN,
              "IMU and OLED must use different GPIOs");

// Only this task touches calibration storage; the button requests recalibration.
std::atomic<bool> haci_recalibrate{false};
constexpr char HACI_CAL_NAMESPACE[]="haci_imu";
constexpr char HACI_CAL_KEY[]="cal_v1";
bool LoadHaciCalibration(haci::Calibration& calibration) {
    nvs_handle_t handle;
    auto err=nvs_open(HACI_CAL_NAMESPACE,NVS_READONLY,&handle);
    if(err!=ESP_OK) {
        if(err!=ESP_ERR_NVS_NOT_FOUND)
            ESP_LOGW("HaciIMU","Calibration NVS open: %s",esp_err_to_name(err));
        return false;
    }
    haci::CalibrationRecord record{};
    size_t size=sizeof(record);
    err=nvs_get_blob(handle,HACI_CAL_KEY,&record,&size);
    nvs_close(handle);
    if(err==ESP_OK && size==sizeof(record) && calibration.restore(record)) {
        ESP_LOGI("HaciIMU","Calibration loaded: raw upright Z=%+.3f gravity=%.3f",
                 double(calibration.basis[2][2]),double(calibration.scale));
        return true;
    }
    if(err!=ESP_ERR_NVS_NOT_FOUND)
        ESP_LOGW("HaciIMU","Saved calibration invalid or unreadable; new calibration required");
    return false;
}
bool SaveHaciCalibration(const haci::Calibration& calibration) {
    const auto record=calibration.record();
    if(!calibration.ready || !record.valid())return false;
    nvs_handle_t handle;
    auto err=nvs_open(HACI_CAL_NAMESPACE,NVS_READWRITE,&handle);
    if(err!=ESP_OK){
        ESP_LOGW("HaciIMU","Calibration save open failed: %s",esp_err_to_name(err));
        return false;
    }
    err=nvs_set_blob(handle,HACI_CAL_KEY,&record,sizeof(record));
    if(err==ESP_OK)err=nvs_commit(handle);
    nvs_close(handle);
    if(err!=ESP_OK){
        ESP_LOGW("HaciIMU","Calibration save failed: %s",esp_err_to_name(err));
        return false;
    }
    haci::Calibration verify;
    if(!LoadHaciCalibration(verify)) return false;
    const auto readback=verify.record();
    if(std::memcmp(&record,&readback,sizeof(record))!=0){
        ESP_LOGW("HaciIMU","Calibration write verification failed");
        return false;
    }
    ESP_LOGI("HaciIMU","Calibration saved and verified");
    return true;
}
const char* HaciFaceName(haci::Face face) {
    switch(face) {
        case haci::Face::left: return "left";
        case haci::Face::right: return "right";
        case haci::Face::happy: return "happy";
        case haci::Face::dizzy: return "dizzy";
        case haci::Face::angry: return "angry";
        case haci::Face::surprised: return "surprised";
        case haci::Face::pain: return "pain";
        case haci::Face::curious: return "curious";
        case haci::Face::afraid: return "afraid";
        default: return "normal";
    }
}
void HaciImuTask(void* arg) {
    auto dev = static_cast<i2c_master_dev_handle_t>(arg);
    haci::Motion motion;
    haci::Calibration calibration;
    int failures = 0;
    bool first_sample = true;
    int interval = 0;
    unsigned good = 0, errors = 0, invalid = 0;
    int64_t last_report = esp_timer_get_time();
    int64_t last_warning = -2000000;
    float corrected_z = 0;
    int raw_z = 0;
    haci::current.store(haci::Face::normal);
    bool persisted=LoadHaciCalibration(calibration);
    if(!persisted) ESP_LOGI("HaciIMU", "First calibration: keep robot upright and still until Calibration saved");
    auto publish = [](haci::Face next) {
        if(haci::current.exchange(next) != next) {
            ESP_LOGI("HaciIMU", "Face=%s", HaciFaceName(next));
        }
    };
    while (true) {
        interval += configTICK_RATE_HZ;
        vTaskDelay(interval / 40 > 0 ? interval / 40 : 1);
        interval %= 40;
        uint8_t addr = 0x3b, buf[14] = {};
        auto err = i2c_master_transmit_receive(dev, &addr, 1, buf, sizeof(buf), 120);
        const int64_t now = esp_timer_get_time();
        auto sample = [&](int n) { return int16_t((uint16_t(buf[n]) << 8) | buf[n + 1]); };
        const bool valid = err == ESP_OK && haci::Motion::valid_raw(
            sample(0), sample(2), sample(4), sample(8), sample(10), sample(12));
        const bool idle = Application::GetInstance().GetDeviceState() == kDeviceStateIdle;
        if(haci_recalibrate.exchange(false)) {
            calibration=haci::Calibration{}; motion=haci::Motion{}; persisted=false;
            publish(haci::Face::normal);
            ESP_LOGI("HaciIMU","Recalibration requested: keep robot upright until saved");
            // Retain the previous NVS record until the replacement is successful.
        }
        if (!idle) {
            // Do not carry a motion reaction from the conversation into idle.
            motion = haci::Motion{};
            publish(haci::Face::normal);
        }
        if (!valid) {
            ++errors;
            if(err == ESP_OK) ++invalid;
            if (failures < 1000) ++failures;
            if (now-last_warning >= 1000000) {
                last_warning=now;
                ESP_LOGW("HaciIMU", "Sample error %s, retry #%d",
                         err == ESP_OK ? "invalid sample" : esp_err_to_name(err), failures);
            }
            if(idle && calibration.ready) publish(motion.missing(now/1000));
            else publish(haci::Face::normal);
        } else {
            if (failures > 0) {
                if(failures>=3) ESP_LOGI("HaciIMU", "Read recovered after %d errors", failures);
                failures = 0;
            }
            ++good;
            if (first_sample) {
                ESP_LOGI("HaciIMU", "First sample OK: AX=%d AY=%d AZ=%d GX=%d GY=%d GZ=%d",
                         int(sample(0)), int(sample(2)), int(sample(4)),
                         int(sample(8)), int(sample(10)), int(sample(12)));
                first_sample = false;
            }
            float a=sample(0)/8192.f, b=sample(2)/8192.f, c=sample(4)/8192.f;
            float u=sample(8)/65.5f, v=sample(10)/65.5f, w=sample(12)/65.5f;
            if(calibration.observe(a,b,c,u,v,w,now/1000)) {
                motion=haci::Motion{};
                ESP_LOGI("HaciIMU", "Calibration OK: raw upright Z=%+.3f gravity=%.3f gyro bias=(%.2f,%.2f,%.2f)",
                         double(calibration.basis[2][2]), double(calibration.scale), double(calibration.bias[0]),
                         double(calibration.bias[1]), double(calibration.bias[2]));
                persisted=SaveHaciCalibration(calibration);
            }
            calibration.correct(a,b,c,u,v,w);
            corrected_z=c; raw_z=int(sample(4));
            if(idle && calibration.ready)
                publish(motion.step(a,b,c,u,v,w,now/1000));
            else publish(haci::Face::normal);
        }
        if (now - last_report >= 5000000) {
            ESP_LOGI("HaciIMU", "5s samples: ok=%u errors=%u invalid=%u rawAZ=%d uprightZ=%.3f calibrated=%d saved=%d",
                     good, errors, invalid, raw_z, double(corrected_z), int(calibration.ready), int(persisted));
            last_report = now;
            good = errors = invalid = 0;
        }
        if(!valid) vTaskDelay(pdMS_TO_TICKS(failures >= 10 ? 500 : failures >= 3 ? 150 : 25));
    }
}
void StartHaciImu(i2c_master_bus_handle_t bus) {
    // Dedicated IMU bus; wait for the sensor supply to settle.
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_LOGI("HaciIMU", "V12 dedicated I2C1: SDA=%d SCL=%d, 50kHz, persistent calibration",
             int(HACI_IMU_SDA), int(HACI_IMU_SCL));
    bool sensor_ack = false;
    for (int addr = 0x68; addr <= 0x69; ++addr) {
        auto result = i2c_master_probe(bus, addr, 30);
        ESP_LOGI("HaciIMU", "Probe 0x%02X: %s", unsigned(addr), esp_err_to_name(result));
        if (result != ESP_OK) continue;
        sensor_ack = true;
        i2c_device_config_t cfg{};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = addr;
        cfg.scl_speed_hz = 50000;
        i2c_master_dev_handle_t dev = nullptr;
        result = i2c_master_bus_add_device(bus, &cfg, &dev);
        ESP_LOGI("HaciIMU", "Add device 0x%02X: %s", unsigned(addr), esp_err_to_name(result));
        if (result != ESP_OK) continue;
        uint8_t reg = 0x75, id = 0;
        result = i2c_master_transmit_receive(dev, &reg, 1, &id, 1, 30);
        ESP_LOGI("HaciIMU", "WHO_AM_I 0x%02X: %s, ID=0x%02X",
                 unsigned(addr), esp_err_to_name(result), unsigned(id));
        auto writeReg = [&](uint8_t r, uint8_t v) {
            uint8_t tx[] = {r, v};
            auto err = i2c_master_transmit(dev, tx, 2, 30);
            ESP_LOGI("HaciIMU", "Write reg 0x%02X = 0x%02X: %s",
                     unsigned(r), unsigned(v), esp_err_to_name(err));
            return err == ESP_OK;
        };
        if (result == ESP_OK && (id == 0x68 || id == 0x70) && writeReg(0x6b, 1)) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (writeReg(0x1a, 4) && writeReg(0x19, 9) &&
                writeReg(0x1b, 8) && writeReg(0x1c, 8)) {
                auto task_result = xTaskCreate(HaciImuTask, "haci_imu", 4096, dev, 3, nullptr);
                ESP_LOGI("HaciIMU", "Read task start: %s",
                         task_result == pdPASS ? "OK" : "FAILED");
                if (task_result == pdPASS) {
                    ESP_LOGI("HaciIMU", "%s OK 0x%02X (WHO_AM_I=0x%02X)",
                             id == 0x70 ? "MPU6500" : "MPU6050", unsigned(addr), unsigned(id));
                    return;
                }
            }
        } else if (result == ESP_OK && id != 0x68 && id != 0x70) {
            ESP_LOGW("HaciIMU", "Unexpected WHO_AM_I; driver not started");
        }
        i2c_master_bus_rm_device(dev);
    }
    if (!sensor_ack) {
        ESP_LOGW("HaciIMU", "No ACK at 0x68/0x69; scanning I2C");
        for (int addr = 0x08; addr <= 0x77; ++addr) {
            if (addr == 0x68 || addr == 0x69) continue;
            if (i2c_master_probe(bus, addr, 10) == ESP_OK) {
                ESP_LOGI("HaciIMU", "I2C found 0x%02X", unsigned(addr));
            }
        }
    }
    ESP_LOGW("HaciIMU", "No usable MPU6050/6500, original face active");
}
void InitializeHaciI2c(i2c_master_bus_handle_t& bus) {
    i2c_master_bus_config_t cfg{};
    cfg.i2c_port = (i2c_port_t)1;
    cfg.sda_io_num = HACI_IMU_SDA;
    cfg.scl_io_num = HACI_IMU_SCL;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = 1;
    auto err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGW("HaciIMU", "Dedicated I2C1 init failed: %s; OLED unchanged", esp_err_to_name(err));
        return;
    }
    StartHaciImu(bus);
}

}

#define TAG "CompactWifiBoard"
class CompactWifiBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    i2c_master_bus_handle_t motion_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    OledDisplay* oled_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    // All gesture state is accessed on the application task.
    esp_timer_handle_t touch_timer_ = nullptr;
    int taps_ = 0;
    bool pressed_ = false, held_ = false;
    int64_t deadline_ = 0;
    void ArmTouchTimer(int64_t delay) {
        esp_timer_stop(touch_timer_);
        deadline_ = esp_timer_get_time() + delay;
        ESP_ERROR_CHECK(esp_timer_start_once(touch_timer_, delay));
    }
    void React(int mode) { if (oled_) oled_->ShowLocalReaction(mode); }
    void FinishTaps() {
        int count = taps_;
        taps_ = 0;
        if (count == 1) Application::GetInstance().ToggleChatState();
        else if (count == 3) React(1);
        else if (count >= 5) React(2);
    }
    void TouchTimeout() {
        if (!deadline_ || esp_timer_get_time() < deadline_) return;
        deadline_ = 0;
        if (pressed_) { held_ = true; taps_ = 0; React(3); }
        else FinishTaps();
    }
    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }
    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C, .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1, .dc_bit_offset = 6,
            .lcd_cmd_bits = 8, .lcd_param_bits = 8,
            .on_color_trans_done = nullptr, .user_ctx = nullptr,
            .flags = { .dc_low_on_data = 0, .disable_control_phase = 0 },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = { .height = static_cast<uint8_t>(DISPLAY_HEIGHT) };
        panel_config.vendor_config = &ssd1306_config;
#ifdef SH1106
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize display");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        oled_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        display_ = oled_;
    }
    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) { EnterWifiConfigMode(); return; }
            app.ToggleChatState();
        });
        boot_button_.OnLongPress([this]() {
            Application::GetInstance().Schedule([this]() {
                if(Application::GetInstance().GetDeviceState()!=kDeviceStateIdle) return;
                haci_recalibrate.store(true);
                GetDisplay()->ShowNotification("Kalibrasyon");
            });
        });
        esp_timer_create_args_t timer_args = {};
        timer_args.callback = [](void* arg) {
            auto self = static_cast<CompactWifiBoard*>(arg);
            Application::GetInstance().Schedule([self]() { self->TouchTimeout(); });
        };
        timer_args.arg = this;
        timer_args.name = "touch_gesture";
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &touch_timer_));
        touch_button_.OnPressDown([this]() {
            Application::GetInstance().Schedule([this]() {
                if (pressed_) return;
                if (deadline_ && esp_timer_get_time() >= deadline_) TouchTimeout();
                pressed_ = true; held_ = false;
                ArmTouchTimer(2000000);
            });
        });
        touch_button_.OnPressUp([this]() {
            Application::GetInstance().Schedule([this]() {
                if (!pressed_) return;
                if (deadline_ && esp_timer_get_time() >= deadline_) TouchTimeout();
                pressed_ = false;
                esp_timer_stop(touch_timer_);
                deadline_ = 0;
                if (held_) { held_ = false; return; }
                ++taps_;
                if (taps_ >= 5) FinishTaps();
                else ArmTouchTimer(450000);
            });
        });
        volume_up_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() + 10;
            if (volume > 100) volume = 100;
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });
        volume_up_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(100);
            GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME);
        });
        volume_down_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() - 10;
            if (volume < 0) volume = 0;
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });
        volume_down_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });
    }
    void InitializeTools() { static LampController lamp(LAMP_GPIO); }
public:
    CompactWifiBoard() : boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO, true),
        volume_up_button_(VOLUME_UP_BUTTON_GPIO), volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        InitializeDisplayI2c(); InitializeSsd1306Display(); InitializeButtons(); InitializeTools();
        // OLED and original board functions have priority; IMU is optional.
        InitializeHaciI2c(motion_i2c_bus_);
    }
    virtual Led* GetLed() override { static SingleLed led(BUILTIN_LED_GPIO); return &led; }
    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }
    virtual Display* GetDisplay() override { return display_; }
};
DECLARE_BOARD(CompactWifiBoard);
