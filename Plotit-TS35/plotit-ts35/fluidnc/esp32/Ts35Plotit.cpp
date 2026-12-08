// Plotit touch UI for the MKS DLC32 + MKS TS35-R (480x320 SPI TFT, XPT2046 touch).
//
// This file is the device glue. The screens and logic live in Ts35Ui.h (tested on a PC);
// here we add:
//   * a minimal ILI9488 / ST7796 SPI display driver (18-bit colour, SPI3_HOST / VSPI)
//   * an XPT2046 touch reader with a 2-point calibration screen (saved in NVS)
//   * a FluidNC Channel, so the UI sends commands and receives status like any other sender
//   * a FreeRTOS task that runs it all
//
// The module does nothing unless config.yaml has a "ts35:" section, so a normal FluidNC
// config is not affected.
//
// Copyright: GPLv3, like FluidNC. Not an official FluidNC file.

#include "Module.h"
#include "Channel.h"
#include "Serial.h"  // allChannels
#include "Configuration/Configurable.h"

#include <deque>
#include <mutex>
#include <string>

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>

#include "Ts35Ui.h"

namespace {

using namespace plotit;

// ---------------------------------------------------------------------------------------------
// Ts35Settings (from the "ts35:" section of config.yaml). Defaults are the TS35-R wiring on the
// MKS DLC32, taken from the MKS schematic.
// ---------------------------------------------------------------------------------------------
struct Ts35Settings {
    // pins
    int32_t mosi     = 23;
    int32_t miso     = 19;
    int32_t sck      = 18;
    int32_t dc       = 33;  // LCD_RS
    int32_t cs       = 25;  // LCD_CS
    int32_t touch_cs = 26;
    int32_t rst      = 27;
    int32_t en       = 5;  // LCD_EN / backlight

    // The CS, RST and EN lines go through inverters on the DLC32 board, so the ESP32 pin
    // is HIGH when the display signal is active. Flip these only if your board differs.
    bool cs_active_high       = true;
    bool touch_cs_active_high = true;
    bool rst_active_high      = true;
    bool backlight_on_level   = true;  // level that turns the screen on at pin "en"

    // panel
    bool    st7796   = false;  // false = ILI9488 (most TS35-R), true = ST7796
    bool    invert   = false;  // colours look inverted -> flip this
    bool    bgr      = true;   // red and blue swapped -> flip this
    int32_t rotation = 1;      // 1 or 3 (landscape, 180 degrees apart)
    bool    mirror_x = false;  // text is mirrored left-right -> flip this
    bool    mirror_y = false;  // text is upside down mirrored -> flip this
    int32_t spi_hz   = 20000000;

    // touch
    int32_t touch_hz        = 2000000;
    int32_t touch_threshold = 350;
    bool    touch_swap      = false;  // used only until a calibration is stored
    int32_t touch_x0 = 300, touch_x1 = 3800, touch_y0 = 300, touch_y1 = 3800;
    bool    touch_debug = false;  // log raw touch values (helps with calibration problems)

    bool    probe = false;  // diagnostic: cycle through display settings, see README

    int32_t report_interval_ms = 250;
};

// ---------------------------------------------------------------------------------------------
// Display driver
// ---------------------------------------------------------------------------------------------
class Ts35Panel : public Gfx {
public:
    static constexpr int BUF_BYTES = 4092;  // multiple of 3 (one RGB666 pixel = 3 bytes)

    bool start(const Ts35Settings& s) {
        s_ = s;

        gpio_config_t io = {};
        io.mode          = GPIO_MODE_OUTPUT;
        io.pin_bit_mask  = 0;
        for (int p : { s_.dc, s_.rst, s_.en }) {
            if (p >= 0) {
                io.pin_bit_mask |= 1ULL << p;
            }
        }
        gpio_config(&io);
        gpio_set_level((gpio_num_t)s_.dc, 0);
        set_backlight(false);

        spi_bus_config_t bus = {};
        bus.mosi_io_num      = s_.mosi;
        bus.miso_io_num      = s_.miso;
        bus.sclk_io_num      = s_.sck;
        bus.quadwp_io_num    = -1;
        bus.quadhd_io_num    = -1;
        bus.max_transfer_sz  = BUF_BYTES;
        if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
            return false;
        }
        bus_ok_ = true;

        spi_device_interface_config_t lcd = {};
        lcd.clock_speed_hz                = s_.spi_hz;
        lcd.mode                          = 0;
        lcd.spics_io_num                  = s_.cs;
        lcd.queue_size                    = 2;
        lcd.flags                         = s_.cs_active_high ? SPI_DEVICE_POSITIVE_CS : 0;
        lcd.pre_cb                        = &Ts35Panel::pre_cb;
        lcd.cs_ena_pretrans               = 1;
        lcd.cs_ena_posttrans              = 1;
        if (spi_bus_add_device(SPI3_HOST, &lcd, &lcd_) != ESP_OK) {
            stop();
            return false;
        }

        spi_device_interface_config_t tp = {};
        tp.clock_speed_hz                = s_.touch_hz;
        tp.mode                          = 0;
        tp.spics_io_num                  = s_.touch_cs;
        tp.queue_size                    = 1;
        tp.flags                         = s_.touch_cs_active_high ? SPI_DEVICE_POSITIVE_CS : 0;
        if (spi_bus_add_device(SPI3_HOST, &tp, &tp_) != ESP_OK) {
            stop();
            return false;
        }

        buf_ = (uint8_t*)heap_caps_malloc(BUF_BYTES, MALLOC_CAP_DMA);
        if (!buf_) {
            stop();
            return false;
        }

        // The pin is shared by every transaction through the pre-callback.
        s_dc_ = s_.dc;

        reset_and_init();
        return true;
    }

    // Release the SPI bus so the panel can be started again with other settings.
    void stop() {
        if (lcd_) {
            spi_bus_remove_device(lcd_);
            lcd_ = nullptr;
        }
        if (tp_) {
            spi_bus_remove_device(tp_);
            tp_ = nullptr;
        }
        if (bus_ok_) {
            spi_bus_free(SPI3_HOST);
            bus_ok_ = false;
        }
        if (buf_) {
            heap_caps_free(buf_);
            buf_ = nullptr;
        }
    }

    // Ask the controller for its ID (command 0xD3). ILI9488 answers 00 94 88, ST7796 answers 00 77 96;
    // the first byte is a dummy. All zeros or all ones means nothing answered.
    void read_id(uint8_t out[4]) {
        spi_transaction_t a = {};
        a.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_CS_KEEP_ACTIVE;
        a.length            = 8;
        a.tx_data[0]        = 0xD3;
        a.user              = (void*)0;
        spi_device_transmit(lcd_, &a);
        spi_transaction_t b = {};
        b.flags             = SPI_TRANS_USE_RXDATA;
        b.length            = 32;
        b.rxlength          = 32;
        b.user              = (void*)1;
        spi_device_transmit(lcd_, &b);
        for (int i = 0; i < 4; ++i) {
            out[i] = b.rx_data[i];
        }
    }

    void set_backlight(bool on) {
        if (s_.en >= 0) {
            gpio_set_level((gpio_num_t)s_.en, (on == s_.backlight_on_level) ? 1 : 0);
        }
    }

    // ---- Gfx ----
    void fillRect(int x, int y, int w, int h, uint16_t c) override {
        if (!clip(x, y, w, h)) {
            return;
        }
        uint8_t r, g, b;
        unpack(c, r, g, b);
        size_t total = (size_t)w * h * 3;
        size_t n     = total < (size_t)BUF_BYTES ? total : (size_t)BUF_BYTES;
        for (size_t i = 0; i < n; i += 3) {
            buf_[i]     = r;
            buf_[i + 1] = g;
            buf_[i + 2] = b;
        }
        begin_pixels(x, y, w, h);
        while (total) {
            size_t chunk = total < (size_t)BUF_BYTES ? total : (size_t)BUF_BYTES;
            send_chunk(chunk);
            total -= chunk;
        }
    }

    void glyph(int x, int y, const uint8_t* rows, int scale, uint16_t fg, uint16_t bg) override {
        int w = FONT_W * scale, h = FONT_H * scale;
        int cx = x, cy = y, cw = w, ch = h;
        if (!clip(cx, cy, cw, ch) || cx != x || cy != y || cw != w || ch != h) {
            // partially off-screen glyphs are simply not drawn (the UI never does this)
            return;
        }
        uint8_t fr, fgc, fb, br, bgc, bb;
        unpack(fg, fr, fgc, fb);
        unpack(bg, br, bgc, bb);
        begin_pixels(x, y, w, h);
        size_t n = 0;
        for (int py = 0; py < h; ++py) {
            uint8_t row = rows[py / scale];
            for (int px = 0; px < w; ++px) {
                bool on = row & (0x80 >> (px / scale));
                buf_[n++] = on ? fr : br;
                buf_[n++] = on ? fgc : bgc;
                buf_[n++] = on ? fb : bb;
                if (n >= (size_t)BUF_BYTES) {
                    send_chunk(n);
                    n = 0;
                }
            }
        }
        if (n) {
            send_chunk(n);
        }
    }

    // ---- XPT2046 ----
    uint16_t touch_read(uint8_t cmd) {
        spi_transaction_t t = {};
        t.flags             = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
        t.length            = 24;
        t.tx_data[0]        = cmd;
        t.tx_data[1]        = 0;
        t.tx_data[2]        = 0;
        spi_device_transmit(tp_, &t);
        return (uint16_t)((((t.rx_data[1] << 8) | t.rx_data[2]) >> 3) & 0x0FFF);
    }

    // Returns true while the screen is pressed; raw X/Y are 12-bit ADC values.
    bool touch_raw(int& rx, int& ry, int& rz) {
        int z1 = touch_read(0xB1);
        int z2 = touch_read(0xC1);
        rz     = z1 + 4095 - z2;
        if (rz < s_.touch_threshold) {
            return false;
        }
        int xs[3], ys[3];
        for (int i = 0; i < 3; ++i) {
            xs[i] = touch_read(0xD1);
            ys[i] = touch_read(0x91);
        }
        touch_read(0x90);  // leave the chip in power-down
        rx = median3(xs);
        ry = median3(ys);
        return true;
    }

    const Ts35Settings& settings() const { return s_; }

private:
    Ts35Settings        s_;
    spi_device_handle_t lcd_ = nullptr;
    spi_device_handle_t tp_  = nullptr;
    uint8_t*        buf_     = nullptr;
    bool            bus_ok_  = false;
    bool            first_   = true;
    static int      s_dc_;

    static int median3(const int* v) {
        int a = v[0], b = v[1], c = v[2];
        if (a > b) std::swap(a, b);
        if (b > c) std::swap(b, c);
        if (a > b) std::swap(a, b);
        return b;
    }

    static void IRAM_ATTR pre_cb(spi_transaction_t* t) {
        gpio_set_level((gpio_num_t)s_dc_, (int)(intptr_t)t->user);
    }

    static void unpack(uint16_t c, uint8_t& r, uint8_t& g, uint8_t& b) {
        r = (uint8_t)((c >> 8) & 0xF8);
        g = (uint8_t)((c >> 3) & 0xFC);
        b = (uint8_t)((c << 3) & 0xF8);
    }

    static bool clip(int& x, int& y, int& w, int& h) {
        if (w <= 0 || h <= 0) return false;
        if (x < 0) { w += x; x = 0; }
        if (y < 0) { h += y; y = 0; }
        if (x + w > SCREEN_W) w = SCREEN_W - x;
        if (y + h > SCREEN_H) h = SCREEN_H - y;
        return w > 0 && h > 0;
    }

    void cmd(uint8_t c) {
        spi_transaction_t t = {};
        t.flags             = SPI_TRANS_USE_TXDATA;
        t.length            = 8;
        t.tx_data[0]        = c;
        t.user              = (void*)0;
        spi_device_transmit(lcd_, &t);
    }

    void data(const uint8_t* d, size_t n) {
        if (!n) return;
        spi_transaction_t t = {};
        t.length            = n * 8;
        t.tx_buffer         = d;
        t.user              = (void*)1;
        spi_device_transmit(lcd_, &t);
    }

    void cmd_data(uint8_t c, std::initializer_list<uint8_t> d) {
        cmd(c);
        if (d.size()) {
            uint8_t tmp[16];
            size_t  n = 0;
            for (uint8_t v : d) {
                tmp[n++] = v;
            }
            // small inline-data transaction (<= 4 bytes) or DMA-safe copy for longer ones
            if (n <= 4) {
                spi_transaction_t t = {};
                t.flags             = SPI_TRANS_USE_TXDATA;
                t.length            = n * 8;
                for (size_t i = 0; i < n; ++i) t.tx_data[i] = tmp[i];
                t.user = (void*)1;
                spi_device_transmit(lcd_, &t);
            } else {
                memcpy(buf_, tmp, n);
                data(buf_, n);
            }
        }
    }

    void begin_pixels(int x, int y, int w, int h) {
        int x1 = x + w - 1, y1 = y + h - 1;
        cmd_data(0x2A, { (uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(x1 >> 8), (uint8_t)x1 });
        cmd_data(0x2B, { (uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y1 >> 8), (uint8_t)y1 });
        cmd(0x2C);
        first_ = true;
    }

    // Send n bytes of buf_ as pixel data; later chunks use "write memory continue".
    void send_chunk(size_t n) {
        if (!first_) {
            cmd(0x3C);
        }
        data(buf_, n);
        first_ = false;
    }

    uint8_t madctl() const {
        uint8_t m = (s_.rotation == 3) ? 0xE0 : 0x20;  // MV (+ MX|MY for rotation 3)
        if (s_.bgr) m |= 0x08;
        if (s_.mirror_x) m ^= 0x40;
        if (s_.mirror_y) m ^= 0x80;
        return m;
    }

    void delay_ms(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

    void reset_and_init() {
        // hardware reset (the RST line is inverted on the DLC32, see rst_active_high)
        if (s_.rst >= 0) {
            gpio_set_level((gpio_num_t)s_.rst, s_.rst_active_high ? 0 : 1);
            delay_ms(20);
            gpio_set_level((gpio_num_t)s_.rst, s_.rst_active_high ? 1 : 0);
            delay_ms(20);
            gpio_set_level((gpio_num_t)s_.rst, s_.rst_active_high ? 0 : 1);
            delay_ms(150);
        }
        cmd(0x01);  // software reset
        delay_ms(150);

        if (!s_.st7796) {
            // ILI9488 (values as used by the common TFT_eSPI / Adafruit ILI9488 drivers)
            cmd_data(0xE0, { 0x00, 0x03, 0x09, 0x08, 0x16, 0x0A, 0x3F, 0x78, 0x4C, 0x09, 0x0A, 0x08, 0x16, 0x1A, 0x0F });
            cmd_data(0xE1, { 0x00, 0x16, 0x19, 0x03, 0x0F, 0x05, 0x32, 0x45, 0x46, 0x04, 0x0E, 0x0D, 0x35, 0x37, 0x0F });
            cmd_data(0xC0, { 0x17, 0x15 });
            cmd_data(0xC1, { 0x41 });
            cmd_data(0xC5, { 0x00, 0x12, 0x80 });
            cmd_data(0x36, { madctl() });
            cmd_data(0x3A, { 0x66 });  // 18 bit colour: the only format ILI9488 accepts over SPI
            cmd_data(0xB0, { 0x80 });
            cmd_data(0xB1, { 0xA0 });
            cmd_data(0xB4, { 0x02 });
            cmd_data(0xB6, { 0x02, 0x02 });
            cmd_data(0xE9, { 0x00 });
            cmd_data(0xF7, { 0xA9, 0x51, 0x2C, 0x82 });
            cmd(0x11);
            delay_ms(130);
        } else {
            // ST7796 (values as in TFT_eSPI's ST7796_Init.h)
            cmd(0x11);
            delay_ms(130);
            cmd_data(0xF0, { 0xC3 });
            cmd_data(0xF0, { 0x96 });
            cmd_data(0x36, { madctl() });
            cmd_data(0x3A, { 0x66 });  // 18 bit colour, same pixel format as the ILI9488 path
            cmd_data(0xB4, { 0x01 });
            cmd_data(0xB6, { 0x80, 0x02, 0x3B });
            cmd_data(0xE8, { 0x40, 0x8A, 0x00, 0x00, 0x29, 0x19, 0xA5, 0x33 });
            cmd_data(0xC1, { 0x06 });
            cmd_data(0xC2, { 0xA7 });
            cmd_data(0xC5, { 0x18 });
            delay_ms(120);
            cmd_data(0xE0, { 0xF0, 0x09, 0x0B, 0x06, 0x04, 0x15, 0x2F, 0x54, 0x42, 0x3C, 0x17, 0x14, 0x18, 0x1B });
            cmd_data(0xE1, { 0xE0, 0x09, 0x0B, 0x06, 0x04, 0x03, 0x2B, 0x43, 0x42, 0x3B, 0x16, 0x14, 0x17, 0x1B });
            delay_ms(120);
            cmd_data(0xF0, { 0x3C });
            cmd_data(0xF0, { 0x69 });
            delay_ms(120);
        }
        cmd(s_.invert ? 0x21 : 0x20);
        cmd(0x29);  // display on
        delay_ms(20);
        fillRect(0, 0, SCREEN_W, SCREEN_H, col::BG);
        set_backlight(true);
    }
};
int Ts35Panel::s_dc_ = 33;

// ---------------------------------------------------------------------------------------------
// Touch calibration (stored in NVS so it survives firmware updates)
// ---------------------------------------------------------------------------------------------
struct TouchCal {
    uint32_t magic = 0x504C4F54;  // "PLOT"
    int32_t  x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    int32_t  swap = 0;
};

bool load_cal(TouchCal& c) {
    nvs_handle_t h;
    if (nvs_open("plotit", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t n   = sizeof(TouchCal);
    bool   ok  = nvs_get_blob(h, "touch", &c, &n) == ESP_OK && n == sizeof(TouchCal) && c.magic == 0x504C4F54;
    nvs_close(h);
    return ok;
}

void save_cal(const TouchCal& c) {
    nvs_handle_t h;
    if (nvs_open("plotit", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "touch", &c, sizeof(TouchCal));
    nvs_commit(h);
    nvs_close(h);
}

void erase_cal() {
    nvs_handle_t h;
    if (nvs_open("plotit", NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, "touch");
        nvs_commit(h);
        nvs_close(h);
    }
}

// ---------------------------------------------------------------------------------------------
// The FluidNC channel + module
// ---------------------------------------------------------------------------------------------
class Ts35 : public Channel, public ConfigurableModule {
public:
    Ts35(const char* name) : Channel(name), ConfigurableModule(name) {
        // Only errors and replies reach us; chatty [MSG:...] lines are not needed.
        _message_level = MsgLevelError;
    }
    Ts35(const Ts35&)            = delete;
    Ts35& operator=(const Ts35&) = delete;

    // --- Channel: the UI "types" commands by feeding bytes through read() ---
    int read() override {
        std::lock_guard<std::mutex> lk(out_mx_);
        if (out_.empty()) {
            return -1;
        }
        int c = (uint8_t)out_.front();
        out_.pop_front();
        return c;
    }
    int  peek() override { return -1; }

    // --- Channel: everything FluidNC says to us ends up here, byte by byte ---
    size_t write(uint8_t b) override {
        if (b == '\r') {
            return 1;
        }
        if (b == '\n') {
            std::lock_guard<std::mutex> lk(in_mx_);
            if (in_.size() < 200) {
                in_.push_back(rx_);
            }
            rx_.clear();
            return 1;
        }
        if (rx_.size() < 300) {
            rx_ += (char)b;
        }
        return 1;
    }

    void push_out(const std::string& s) {
        std::lock_guard<std::mutex> lk(out_mx_);
        for (char c : s) {
            out_.push_back(c);
        }
    }
    void push_out(uint8_t c) {
        std::lock_guard<std::mutex> lk(out_mx_);
        out_.push_back((char)c);
    }
    bool pop_in(std::string& s) {
        std::lock_guard<std::mutex> lk(in_mx_);
        if (in_.empty()) {
            return false;
        }
        s = std::move(in_.front());
        in_.pop_front();
        return true;
    }

    // --- Module ---
    void init() override;
    void validate() override {}
    void afterParse() override {
        if (cfg_.rotation != 3) {
            cfg_.rotation = 1;
        }
    }

    void group(Configuration::HandlerBase& handler) override {
        handler.item("mosi_pin", cfg_.mosi, -1, 39);
        handler.item("miso_pin", cfg_.miso, -1, 39);
        handler.item("sck_pin", cfg_.sck, -1, 39);
        handler.item("dc_pin", cfg_.dc, -1, 39);
        handler.item("cs_pin", cfg_.cs, -1, 39);
        handler.item("touch_cs_pin", cfg_.touch_cs, -1, 39);
        handler.item("reset_pin", cfg_.rst, -1, 39);
        handler.item("backlight_pin", cfg_.en, -1, 39);

        handler.item("cs_active_high", cfg_.cs_active_high);
        handler.item("touch_cs_active_high", cfg_.touch_cs_active_high);
        handler.item("reset_active_high", cfg_.rst_active_high);
        handler.item("backlight_on_level", cfg_.backlight_on_level);

        handler.item("st7796", cfg_.st7796);
        handler.item("invert", cfg_.invert);
        handler.item("bgr", cfg_.bgr);
        handler.item("rotation", cfg_.rotation, 0, 3);
        handler.item("mirror_x", cfg_.mirror_x);
        handler.item("mirror_y", cfg_.mirror_y);
        handler.item("spi_hz", cfg_.spi_hz, 1000000, 40000000);

        handler.item("touch_hz", cfg_.touch_hz, 100000, 4000000);
        handler.item("touch_threshold", cfg_.touch_threshold, 50, 3000);
        handler.item("touch_swap", cfg_.touch_swap);
        handler.item("touch_x0", cfg_.touch_x0);
        handler.item("touch_x1", cfg_.touch_x1);
        handler.item("touch_y0", cfg_.touch_y0);
        handler.item("touch_y1", cfg_.touch_y1);
        handler.item("touch_debug", cfg_.touch_debug);

        handler.item("probe", cfg_.probe);
        handler.item("report_interval_ms", cfg_.report_interval_ms, 100, 2000);
    }

    Ts35Settings cfg_;

private:
    std::mutex              out_mx_, in_mx_;
    std::deque<char>        out_;
    std::deque<std::string> in_;
    std::string             rx_;

    static void task_entry(void* self);
    void        run();
};

// Host that sends through the channel
struct ChannelHost : Host {
    Ts35* ch;
    explicit ChannelHost(Ts35* c) : ch(c) {}
    void send_line(const std::string& l) override { ch->push_out(l + "\n"); }
    void realtime(uint8_t c) override { ch->push_out(c); }
};

uint32_t millis32() {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

// Map raw ADC readings to screen pixels with the calibration.
struct TouchMap {
    TouchCal cal;
    void     to_screen(int rx, int ry, int& sx, int& sy) const {
        int a = cal.swap ? ry : rx;
        int b = cal.swap ? rx : ry;
        int dx = cal.x1 - cal.x0, dy = cal.y1 - cal.y0;
        if (dx == 0) dx = 1;
        if (dy == 0) dy = 1;
        sx = (int)(((int64_t)(a - cal.x0) * SCREEN_W) / dx);
        sy = (int)(((int64_t)(b - cal.y0) * SCREEN_H) / dy);
        if (sx < 0) sx = 0;
        if (sy < 0) sy = 0;
        if (sx > SCREEN_W - 1) sx = SCREEN_W - 1;
        if (sy > SCREEN_H - 1) sy = SCREEN_H - 1;
    }
};

void cross(Gfx& g, int x, int y, uint16_t c) {
    g.fillRect(x - 14, y - 1, 29, 3, c);
    g.fillRect(x - 1, y - 14, 3, 29, c);
}

// Wait for a press, return averaged raw reading, then wait for release. false on timeout.
bool wait_touch(Ts35Panel& p, int& rx, int& ry, uint32_t timeout_ms) {
    uint32_t t0 = millis32();
    int      n = 0;
    long     sx = 0, sy = 0;
    // wait for press
    while (millis32() - t0 < timeout_ms) {
        int x, y, z;
        if (p.touch_raw(x, y, z)) {
            sx = sy = 0;
            n       = 0;
            // sample ~300 ms while held
            uint32_t t1 = millis32();
            while (millis32() - t1 < 300) {
                if (p.touch_raw(x, y, z)) {
                    sx += x;
                    sy += y;
                    ++n;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (n < 5) {
        return false;
    }
    rx = (int)(sx / n);
    ry = (int)(sy / n);
    // wait for release
    int x, y, z;
    while (millis32() - t0 < timeout_ms + 5000 && p.touch_raw(x, y, z)) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    vTaskDelay(pdMS_TO_TICKS(200));
    return true;
}

bool calibrate(Ts35Panel& p, TouchCal& out) {
    const int ax = 30, ay = 30, bx = SCREEN_W - 30, by = SCREEN_H - 30;
    int       r1x = 0, r1y = 0, r2x = 0, r2y = 0;

    p.fillRect(0, 0, SCREEN_W, SCREEN_H, col::BG);
    draw_text_center(p, 0, 120, SCREEN_W, "TOUCH SETUP", 3, col::ACCENT, col::BG);
    draw_text_center(p, 0, 190, SCREEN_W, "Tap the centre of each cross", 2, col::TEXT, col::BG);
    cross(p, ax, ay, col::WARN);
    if (!wait_touch(p, r1x, r1y, 60000)) {
        return false;
    }
    p.fillRect(0, 0, SCREEN_W, SCREEN_H, col::BG);
    draw_text_center(p, 0, 140, SCREEN_W, "Now the other corner", 2, col::TEXT, col::BG);
    cross(p, bx, by, col::WARN);
    if (!wait_touch(p, r2x, r2y, 60000)) {
        return false;
    }

    int dxr = r2x - r1x, dyr = r2y - r1y;
    out.swap = (abs(dxr) < abs(dyr)) ? 1 : 0;  // the longer raw span belongs to the longer screen axis
    int a1 = out.swap ? r1y : r1x, a2 = out.swap ? r2y : r2x;  // screen X axis
    int b1 = out.swap ? r1x : r1y, b2 = out.swap ? r2x : r2y;  // screen Y axis
    if (abs(a2 - a1) < 400 || abs(b2 - b1) < 400) {
        return false;  // the two taps were too close together to trust
    }
    // raw value that corresponds to screen pixel 0 and pixel SCREEN_W / SCREEN_H
    double kx = (double)(a2 - a1) / (bx - ax);
    double ky = (double)(b2 - b1) / (by - ay);
    out.x0    = (int)(a1 - ax * kx);
    out.x1    = (int)(a1 + (SCREEN_W - ax) * kx);
    out.y0    = (int)(b1 - ay * ky);
    out.y1    = (int)(b1 + (SCREEN_H - ay) * ky);
    return true;
}

// Diagnostic: try 16 combinations of display settings, 3 seconds each, and show colour bars with
// the combination number. The user reports which numbers show colour.
void run_probe(const Ts35Settings& base) {
    static Ts35Panel panel;
    for (;;) {
        for (int n = 0; n < 16; ++n) {
            Ts35Settings s = base;
            s.st7796          = n & 1;
            s.cs_active_high  = !(n & 2);
            s.touch_cs_active_high = s.cs_active_high;
            s.rst_active_high = !(n & 4);
            s.spi_hz          = (n & 8) ? 8000000 : 20000000;
            log_info("TS35 probe " << n << ": st7796=" << (int)s.st7796 << " cs_active_high=" << (int)s.cs_active_high
                                   << " reset_active_high=" << (int)s.rst_active_high << " spi_hz=" << (int)s.spi_hz);
            if (!panel.start(s)) {
                log_error("TS35 probe " << n << ": SPI start failed");
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            uint8_t id[4];
            panel.read_id(id);
            char hex[40];
            snprintf(hex, sizeof(hex), "%02X %02X %02X %02X", id[0], id[1], id[2], id[3]);
            log_info("TS35 probe " << n << ": controller ID reply " << hex);
            panel.fillRect(0, 0, SCREEN_W / 3, SCREEN_H, rgb565(255, 0, 0));
            panel.fillRect(SCREEN_W / 3, 0, SCREEN_W / 3, SCREEN_H, rgb565(0, 255, 0));
            panel.fillRect(2 * SCREEN_W / 3, 0, SCREEN_W / 3, SCREEN_H, rgb565(0, 0, 255));
            draw_text_center(panel, 0, 140, SCREEN_W, std::string(" PROBE ") + std::to_string(n) + " ", 4, col::TEXT, col::BG);
            vTaskDelay(pdMS_TO_TICKS(3000));
            panel.stop();
        }
    }
}

void Ts35::task_entry(void* self) {
    static_cast<Ts35*>(self)->run();
    vTaskDelete(nullptr);
}

void Ts35::run() {
    if (cfg_.probe) {
        run_probe(cfg_);
        return;
    }
    static Ts35Panel panel;
    if (!panel.start(cfg_)) {
        log_error("TS35: could not start the display (SPI3 busy or pins in use)");
        return;
    }
    log_info("TS35: display started (" << (cfg_.st7796 ? "ST7796" : "ILI9488") << ", rotation " << cfg_.rotation << ")");

    // ---- touch calibration ----
    TouchMap tmap;
    bool     have = load_cal(tmap.cal);
    {
        // finger held on the screen at power-up -> force a new calibration
        int x, y, z;
        vTaskDelay(pdMS_TO_TICKS(300));
        if (panel.touch_raw(x, y, z)) {
            have = false;
            erase_cal();
        }
    }
    if (!have) {
        TouchCal c;
        if (calibrate(panel, c)) {
            tmap.cal = c;
            save_cal(c);
            log_info("TS35: touch calibrated: touch_swap=" << (c.swap ? "true" : "false") << " x0=" << c.x0 << " x1=" << c.x1
                                                              << " y0=" << c.y0 << " y1=" << c.y1);
        } else {
            tmap.cal.swap = cfg_.touch_swap ? 1 : 0;
            tmap.cal.x0   = cfg_.touch_x0;
            tmap.cal.x1   = cfg_.touch_x1;
            tmap.cal.y0   = cfg_.touch_y0;
            tmap.cal.y1   = cfg_.touch_y1;
            log_warn("TS35: touch calibration skipped; using config values (hold a finger on the screen while powering up to retry)");
        }
        panel.fillRect(0, 0, SCREEN_W, SCREEN_H, col::BG);
    }

    ChannelHost host(this);
    Ui          ui(panel, host);

    bool     down      = false;
    int      confirm   = 0;
    uint32_t last_poll = 0;
    for (;;) {
        std::string line;
        int         guard = 0;
        while (guard++ < 40 && pop_in(line)) {
            ui.feed_line(line);
        }

        uint32_t now = millis32();
        if (now - last_poll >= 25) {
            last_poll = now;
            int x, y, z;
            if (panel.touch_raw(x, y, z)) {
                if (cfg_.touch_debug) {
                    log_info("TS35 touch raw x=" << x << " y=" << y << " z=" << z);
                }
                if (!down && ++confirm >= 2) {
                    down = true;
                    int sx, sy;
                    tmap.to_screen(x, y, sx, sy);
                    ui.tap(sx, sy);
                }
            } else {
                confirm = 0;
                down    = false;
            }
        }
        ui.tick(now);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

void Ts35::init() {
    allChannels.registration(this);
    setReportInterval(cfg_.report_interval_ms);
    // Pinned to core 0 (WiFi's core) at low priority; the display never competes with motion.
    xTaskCreatePinnedToCore(&Ts35::task_entry, "plotit_ui", 10240, this, 1, nullptr, 0);
}

ConfigurableModuleFactory::InstanceBuilder<Ts35> ts35_module __attribute__((init_priority(104))) ("ts35");

}  // namespace
