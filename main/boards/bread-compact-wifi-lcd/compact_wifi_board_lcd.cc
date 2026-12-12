#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/single_led.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
#define TAG "CompactWifiBoardLCD"

// ===== Wali: control de los 2 motores del K-720 con el TB6612FNG =====
class WaliMotors {
private:
    esp_timer_handle_t stop_timer_ = nullptr;
    bool moving_ = false;
    const char* last_action_ = "quieto";

    static void ConfigOutput(gpio_num_t pin) {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << pin);
        cfg.mode = GPIO_MODE_OUTPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&cfg));
        gpio_set_level(pin, 0);
    }

    static void SetMotor(gpio_num_t in1, gpio_num_t in2, ledc_channel_t ch, int speed, bool invert) {
        if (invert) speed = -speed;
        if (speed > 100) speed = 100;
        if (speed < -100) speed = -100;
        if (speed > 0) {
            gpio_set_level(in1, 1);
            gpio_set_level(in2, 0);
        } else if (speed < 0) {
            gpio_set_level(in1, 0);
            gpio_set_level(in2, 1);
        } else {
            gpio_set_level(in1, 0);
            gpio_set_level(in2, 0);
        }
        uint32_t duty = (uint32_t)((speed < 0 ? -speed : speed) * 1023 / 100);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
    }

    static void StopTimerCb(void* arg) {
        static_cast<WaliMotors*>(arg)->Stop();
    }

public:
    WaliMotors() {
        ConfigOutput(MOTOR_STBY_GPIO);
        ConfigOutput(MOTOR_AIN1_GPIO);
        ConfigOutput(MOTOR_AIN2_GPIO);
        ConfigOutput(MOTOR_BIN1_GPIO);
        ConfigOutput(MOTOR_BIN2_GPIO);

        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_10_BIT;
        timer.timer_num = LEDC_TIMER_1;
        timer.freq_hz = 20000;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));

        ledc_channel_config_t cha = {};
        cha.gpio_num = MOTOR_PWMA_GPIO;
        cha.speed_mode = LEDC_LOW_SPEED_MODE;
        cha.channel = LEDC_CHANNEL_1;
        cha.intr_type = LEDC_INTR_DISABLE;
        cha.timer_sel = LEDC_TIMER_1;
        cha.duty = 0;
        cha.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&cha));

        ledc_channel_config_t chb = cha;
        chb.gpio_num = MOTOR_PWMB_GPIO;
        chb.channel = LEDC_CHANNEL_2;
        ESP_ERROR_CHECK(ledc_channel_config(&chb));

        esp_timer_create_args_t targs = {};
        targs.callback = &WaliMotors::StopTimerCb;
        targs.arg = this;
        targs.name = "wali_stop";
        ESP_ERROR_CHECK(esp_timer_create(&targs, &stop_timer_));

        RegisterTools();
    }

    void Drive(int left, int right, int seconds, const char* action) {
        esp_timer_stop(stop_timer_);
        gpio_set_level(MOTOR_STBY_GPIO, 1);
        SetMotor(MOTOR_AIN1_GPIO, MOTOR_AIN2_GPIO, LEDC_CHANNEL_1, left, MOTOR_A_INVERT);
        SetMotor(MOTOR_BIN1_GPIO, MOTOR_BIN2_GPIO, LEDC_CHANNEL_2, right, MOTOR_B_INVERT);
        moving_ = true;
        last_action_ = action;
        if (seconds < 1) seconds = 1;
        if (seconds > 10) seconds = 10;
        esp_timer_start_once(stop_timer_, (uint64_t)seconds * 1000000ULL);
    }

    void Stop() {
        SetMotor(MOTOR_AIN1_GPIO, MOTOR_AIN2_GPIO, LEDC_CHANNEL_1, 0, false);
        SetMotor(MOTOR_BIN1_GPIO, MOTOR_BIN2_GPIO, LEDC_CHANNEL_2, 0, false);
        gpio_set_level(MOTOR_STBY_GPIO, 0);
        moving_ = false;
        last_action_ = "quieto";
    }

    void RegisterTools() {
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool("self.robot.move_forward",
            "Camina hacia adelante. Usalo cuando Brian diga adelante, avanza, ven o camina.",
            PropertyList({
                Property("seconds", kPropertyTypeInteger, 2, 1, 10),
                Property("speed", kPropertyTypeInteger, 80, 30, 100)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Drive(s, s, p["seconds"].value<int>(), "adelante");
                return true;
            });

        mcp.AddTool("self.robot.move_backward",
            "Camina hacia atras. Usalo cuando Brian diga atras, retrocede o hazte para atras.",
            PropertyList({
                Property("seconds", kPropertyTypeInteger, 2, 1, 10),
                Property("speed", kPropertyTypeInteger, 80, 30, 100)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Drive(-s, -s, p["seconds"].value<int>(), "atras");
                return true;
            });

        mcp.AddTool("self.robot.turn_left",
            "Gira a la izquierda sobre su lugar. Usalo cuando Brian diga izquierda o voltea a la izquierda.",
            PropertyList({
                Property("seconds", kPropertyTypeInteger, 1, 1, 10),
                Property("speed", kPropertyTypeInteger, 80, 30, 100)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Drive(-s, s, p["seconds"].value<int>(), "izquierda");
                return true;
            });

        mcp.AddTool("self.robot.turn_right",
            "Gira a la derecha sobre su lugar. Usalo cuando Brian diga derecha o voltea a la derecha.",
            PropertyList({
                Property("seconds", kPropertyTypeInteger, 1, 1, 10),
                Property("speed", kPropertyTypeInteger, 80, 30, 100)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                int s = p["speed"].value<int>();
                Drive(s, -s, p["seconds"].value<int>(), "derecha");
                return true;
            });

        mcp.AddTool("self.robot.stop",
            "Se detiene de inmediato. Usalo cuando Brian diga alto, para, detente o quieto.",
            PropertyList(),
            [this](const PropertyList& p) -> ReturnValue {
                esp_timer_stop(stop_timer_);
                Stop();
                return true;
            });

        mcp.AddTool("self.robot.get_state",
            "Dice si el robot se esta moviendo y cual fue su ultimo movimiento.",
            PropertyList(),
            [this](const PropertyList& p) -> ReturnValue {
                return std::string("{\"moving\": ") + (moving_ ? "true" : "false") +
                       ", \"action\": \"" + last_action_ + "\"}";
            });

        mcp.AddTool("self.robot.sleep",
            "Apaga al robot (modo dormir). Usalo cuando Brian diga apagate, a dormir o descansa. "
            "Despide a Brian antes de llamarlo. Se despierta con el boton BOOT.",
            PropertyList(),
            [this](const PropertyList& p) -> ReturnValue {
                esp_timer_stop(stop_timer_);
                Stop();
                xTaskCreate([](void*) {
                    vTaskDelay(pdMS_TO_TICKS(4000));
                    esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, 0);
                    esp_deep_sleep_start();
                }, "wali_sleep", 2048, nullptr, 5, nullptr);
                return true;
            });
    }
};

class CompactWifiBoardLCD : public WifiBoard {
private:
 
    Button boot_button_;
    LcdDisplay* display_;

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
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
    }

    // 物联网初始化，添加对 AI 可见设备
    void InitializeTools() {
        static WaliMotors motors;
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTools();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
        
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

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

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);
