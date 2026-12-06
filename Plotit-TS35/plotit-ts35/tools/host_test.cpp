// Host-side test + screenshot harness for Ts35Ui.h (runs on a PC, no hardware needed).
//   g++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -I../fluidnc/esp32 host_test.cpp -o host_test
//   ./host_test <outdir>        -> runs the tests, writes <outdir>/*.ppm screenshots
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "Ts35Ui.h"

using namespace plotit;

static int g_checks = 0, g_fail = 0;
#define CHECK(cond)                                                                   \
    do {                                                                              \
        ++g_checks;                                                                   \
        if (!(cond)) {                                                                \
            ++g_fail;                                                                 \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                    \
        }                                                                             \
    } while (0)

struct FakeGfx : Gfx {
    std::vector<uint16_t> fb;
    FakeGfx() : fb(SCREEN_W * SCREEN_H, 0) {}
    void put(int x, int y, uint16_t c) {
        if (x < 0 || y < 0 || x >= SCREEN_W || y >= SCREEN_H) {
            printf("FAIL: draw outside screen at %d,%d\n", x, y);
            ++g_fail;
            return;
        }
        fb[y * SCREEN_W + x] = c;
    }
    void fillRect(int x, int y, int w, int h, uint16_t c) override {
        for (int j = 0; j < h; ++j)
            for (int i = 0; i < w; ++i) put(x + i, y + j, c);
    }
    void glyph(int x, int y, const uint8_t* rows, int scale, uint16_t fg, uint16_t bg) override {
        for (int r = 0; r < 16; ++r)
            for (int b = 0; b < 8; ++b) {
                uint16_t c = (rows[r] & (0x80 >> b)) ? fg : bg;
                for (int dy = 0; dy < scale; ++dy)
                    for (int dx = 0; dx < scale; ++dx) put(x + b * scale + dx, y + r * scale + dy, c);
            }
    }
    void dump(const std::string& path) {
        FILE* f = fopen(path.c_str(), "wb");
        fprintf(f, "P6\n%d %d\n255\n", SCREEN_W, SCREEN_H);
        for (uint16_t c : fb) {
            uint8_t px[3] = { (uint8_t)((c >> 8) & 0xF8), (uint8_t)((c >> 3) & 0xFC), (uint8_t)((c << 3) & 0xF8) };
            fwrite(px, 1, 3, f);
        }
        fclose(f);
    }
};

struct FakeHost : Host {
    std::vector<std::string> lines;
    std::vector<int>         rt;
    void send_line(const std::string& l) override { lines.push_back(l); }
    void realtime(uint8_t c) override { rt.push_back(c); }
    void clear() { lines.clear(); rt.clear(); }
};

static void test_parsers() {
    Status st;
    CHECK(parse_status("<Idle|MPos:0.000,0.000,5.000|FS:0,0>", st));
    CHECK(st.state == "Idle" && st.have_pos && st.pos[2] == 5.0f && !st.sd_active);

    CHECK(parse_status("<Run|MPos:101.250,-10.500,0.000|FS:1000,0|SD:45.20,/text.gcode>", st));
    CHECK(st.state == "Run" && st.sd_active && st.pct > 45.19f && st.pct < 45.21f && st.file == "/text.gcode");
    CHECK(st.pos[0] > 101.2f && st.pos[1] < -10.4f);

    CHECK(parse_status("<Hold:0|WPos:1.0,2.0,3.0|FS:0,0|SD:10.00,/a b/c.gcode>", st));
    CHECK(st.state == "Hold" && st.file == "/a b/c.gcode" && st.pos[1] == 2.0f);

    // SD field vanishes -> sd_active reset, position kept
    CHECK(parse_status("<Idle|FS:0,0>", st));
    CHECK(!st.sd_active && st.file.empty() && st.pos[1] == 2.0f);

    CHECK(parse_status("<Alarm|MPos:0,0,0|FS:0,0>", st) && st.state == "Alarm");
    CHECK(!parse_status("ok", st));
    CHECK(!parse_status("[MSG:INFO: hi]", st));
    CHECK(!parse_status("<", st));

    CHECK(normalize_sd_path("/sd/foo.gcode") == "/foo.gcode");
    CHECK(normalize_sd_path("foo.gcode") == "/foo.gcode");
    CHECK(normalize_sd_path("/foo.gcode") == "/foo.gcode");

    CHECK(is_gcode_name("a.gcode") && is_gcode_name("B.NC") && is_gcode_name("x.ngc"));
    CHECK(!is_gcode_name("a.txt") && !is_gcode_name(".gcode") && !is_gcode_name("readme"));

    // Recursive listing: pre-order, depth = leading spaces
    FileListParser p;
    CHECK(p.feed("[FILE: text.gcode|SIZE:1234]"));
    CHECK(p.feed("[DIR:art"));
    CHECK(p.feed("[FILE:  cat.gcode|SIZE:99]"));
    CHECK(p.feed("[DIR: sub"));
    CHECK(p.feed("[FILE:   deep.nc|SIZE:5]"));
    CHECK(p.feed("[FILE:  readme.txt|SIZE:7]"));       // not g-code -> hidden
    CHECK(p.feed("[DIR:.Spotlight-V100"));
    CHECK(p.feed("[FILE:  junk.gcode|SIZE:1]"));       // inside hidden dir -> hidden
    CHECK(p.feed("[FILE: last.gcode|SIZE:3]"));        // back at depth 0
    CHECK(!p.feed("[/sd Free:1GB Used:1MB Total:1GB]"));  // summary line is ignored
    CHECK(!p.done);
    CHECK(p.feed("ok") && p.done && !p.failed);
    CHECK(p.files.size() == 4);
    if (p.files.size() == 4) {
        CHECK(p.files[0].path == "/text.gcode" && p.files[0].size == 1234);
        CHECK(p.files[1].path == "/art/cat.gcode");
        CHECK(p.files[2].path == "/art/sub/deep.nc");
        CHECK(p.files[3].path == "/last.gcode");
    }
    FileListParser e;
    CHECK(e.feed("error:60") && e.done && e.failed);

    WifiInfo w;
    CHECK(parse_wifi_line("[MSG:Mode=STA:SSID=Home Net:Status=Connected:IP=192.168.1.5:MAC=AA-BB-CC]", w));
    CHECK(w.mode == "STA" && w.ssid == "Home Net" && w.ip == "192.168.1.5" && w.status == "Connected" && w.known);
    WifiInfo a;
    CHECK(parse_wifi_line("[MSG:INFO: AP SSID FluidNC IP 192.168.0.1 mask 255.255.255.0 channel 1]", a));
    CHECK(a.mode == "AP" && a.ssid == "FluidNC" && a.ip == "192.168.0.1");
    CHECK(!parse_wifi_line("[MSG:INFO: Telnet started on port 23]", a));

    CHECK(pad_to("abc", 6) == "abc   " && pad_to("abcdefgh", 6) == "abcd..");
    CHECK(rgb565(255, 255, 255) == 0xFFFF && rgb565(0, 0, 0) == 0);
}

static void tap_tab(Ui& ui, int i) { ui.tap(i * 120 + 60, 296); }

static void test_flow(const std::string& out) {
    FakeGfx  gfx;
    FakeHost host;
    Ui       ui(gfx, host);
    uint32_t t = 0;
    auto     step = [&](uint32_t ms = 100) { t += ms; ui.tick(t); };

    step(0);
    CHECK(ui.screen() == Screen::Splash);
    gfx.dump(out + "/1_splash.ppm");
    step(2000);
    CHECK(ui.screen() == Screen::Home);

    // idle
    ui.feed_line("<Idle|MPos:0.000,0.000,5.000|FS:0,0>");
    step();
    gfx.dump(out + "/2_home_idle.ppm");

    // start a job from the files screen
    tap_tab(ui, 1);
    step();
    CHECK(ui.screen() == Screen::Files);
    CHECK(!host.lines.empty() && host.lines.back() == "$SD/List");
    ui.feed_line("[FILE: text.gcode|SIZE:1234]");
    ui.feed_line("[FILE: heart_design_final_v2_long_name.gcode|SIZE:99000]");
    ui.feed_line("[DIR:art");
    ui.feed_line("[FILE:  cat.gcode|SIZE:99]");
    ui.feed_line("[FILE:  dog.nc|SIZE:99]");
    ui.feed_line("[FILE: logo.gcode|SIZE:5]");
    ui.feed_line("[FILE: square.gcode|SIZE:5]");
    ui.feed_line("[/sd Free:1GB Used:1MB Total:1GB]");
    ui.feed_line("ok");
    step();
    CHECK(ui.list().files.size() == 6);
    gfx.dump(out + "/3_files.ppm");

    ui.tap(100, 44 + 44 * 2 + 10);  // third row: art/cat.gcode
    step();
    CHECK(ui.dialog_open());
    gfx.dump(out + "/4_run_dialog.ppm");
    ui.tap(60, 20);  // outside dialog buttons: ignored
    CHECK(ui.dialog_open());
    ui.tap(150, 215);  // RUN
    step();
    CHECK(!ui.dialog_open() && ui.screen() == Screen::Home);
    CHECK(host.lines.back() == "$SD/Run=/art/cat.gcode");
    CHECK(ui.last_file() == "/art/cat.gcode");

    // running
    host.clear();
    ui.feed_line("<Run|MPos:101.250,-10.500,0.000|FS:1000,0|SD:45.20,/art/cat.gcode>");
    step(200);
    gfx.dump(out + "/5_home_running.ppm");
    ui.tap(12 + 70, 230);  // PAUSE
    CHECK(host.rt.size() == 1 && host.rt[0] == '!');
    step(300);

    // hold
    ui.feed_line("<Hold:0|MPos:101.250,-10.500,0.000|FS:0,0|SD:45.20,/art/cat.gcode>");
    step(200);
    gfx.dump(out + "/6_home_hold.ppm");
    host.clear();
    ui.tap(12 + 70, 230);  // RESUME
    CHECK(host.rt.size() == 1 && host.rt[0] == '~');

    // STOP needs two taps
    host.clear();
    ui.tap(12 + 156 + 70, 230);
    CHECK(host.rt.empty());
    step(200);
    gfx.dump(out + "/7_stop_armed.ppm");
    ui.tap(12 + 156 + 70, 230);
    CHECK(host.rt.size() == 1 && host.rt[0] == 0x18);
    CHECK(host.lines.empty());  // $X / pen-up are delayed
    step(700);
    CHECK(host.lines.size() == 1 && host.lines[0] == "$X");
    step(600);
    CHECK(host.lines.size() == 2 && host.lines[1] == "G0 Z5");

    // armed state times out
    host.clear();
    ui.feed_line("<Run|MPos:1,1,0|FS:1000,0|SD:10.00,/art/cat.gcode>");
    step(200);
    ui.tap(12 + 2 * 156 + 70, 230);  // CANCEL armed
    step(3500);                       // timeout
    ui.tap(12 + 2 * 156 + 70, 230);  // arms again, does not fire
    CHECK(host.rt.empty());

    // finish naturally
    ui.feed_line("<Idle|MPos:0,0,5|FS:0,0>");
    step(200);
    gfx.dump(out + "/8_home_done.ppm");
    host.clear();
    ui.tap(240, 230);  // REPRINT (single wide button)
    CHECK(!host.lines.empty() && host.lines.back() == "$SD/Run=/art/cat.gcode");

    // alarm
    host.clear();
    ui.feed_line("<Alarm|MPos:0,0,5|FS:0,0>");
    step(200);
    gfx.dump(out + "/9_home_alarm.ppm");
    ui.tap(12 + 100, 230);  // UNLOCK
    CHECK(host.lines.size() == 1 && host.lines[0] == "$X");

    // wifi
    host.clear();
    tap_tab(ui, 2);
    step();
    CHECK(host.lines.size() == 1 && host.lines[0] == "[ESP420]");
    ui.feed_line("[MSG:Mode=AP:SSID=FluidNC:IP=192.168.0.1:MAC=AA-BB]");
    step();
    gfx.dump(out + "/10_wifi.ppm");

    // tools
    host.clear();
    tap_tab(ui, 3);
    step();
    ui.tap(12 + 156 + 50, 48 + 80 + 30);  // PEN DOWN
    CHECK(host.lines.size() == 1 && host.lines[0] == "G1 Z0 F1000");
    step(300);
    gfx.dump(out + "/11_tools.ppm");

    // files busy while plotting
    ui.feed_line("<Run|MPos:1,1,0|FS:1000,0|SD:10.00,/x.gcode>");
    step();
    host.clear();
    tap_tab(ui, 1);
    step();
    CHECK(host.lines.empty());  // no $SD/List while a job is running
    gfx.dump(out + "/12_files_busy.ppm");
    ui.tap(100, 60);  // where a file row would be: must do nothing while plotting
    step();
    CHECK(!ui.dialog_open());

    // job ends while the Files tab is open -> the card is re-scanned automatically
    ui.feed_line("<Idle|MPos:1,1,0|FS:0,0>");
    step();
    CHECK(!host.lines.empty() && host.lines.back() == "$SD/List");
    ui.feed_line("[FILE: again.gcode|SIZE:1]");
    ui.feed_line("ok");
    step();
    CHECK(ui.list().files.size() == 1);

    // list timeout
    host.clear();
    ui.tap(440, 44 + 136 + 20);  // SCAN
    step();
    CHECK(host.lines.size() == 1 && host.lines.back() == "$SD/List");
    step(9000);
    gfx.dump(out + "/13_files_failed.ppm");
}

// CANCEL: reset, unlock, pen up, then exactly one card re-scan, landing on the Files tab.
static void test_cancel(const std::string& out) {
    FakeGfx  gfx;
    FakeHost host;
    Ui       ui(gfx, host);
    uint32_t t = 0;
    auto     step = [&](uint32_t ms = 100) { t += ms; ui.tick(t); };
    step(0);
    step(2000);
    ui.feed_line("<Run|MPos:1,1,0|FS:1000,0|SD:10.00,/art/cat.gcode>");
    step();
    CHECK(ui.last_file() == "/art/cat.gcode");
    ui.tap(12 + 2 * 156 + 70, 230);  // CANCEL (arm)
    step();
    ui.tap(12 + 2 * 156 + 70, 230);  // CANCEL (confirm)
    CHECK(host.rt.size() == 1 && host.rt[0] == 0x18);
    CHECK(ui.screen() == Screen::Files);
    CHECK(ui.last_file().empty());
    ui.feed_line("<Alarm|MPos:1,1,0|FS:0,0>");  // a reset during motion raises an alarm
    for (int i = 0; i < 40; ++i) step(100);
    int lists = 0, unlocks = 0, penups = 0;
    for (auto& l : host.lines) {
        lists += l == "$SD/List";
        unlocks += l == "$X";
        penups += l == "G0 Z5";
    }
    CHECK(unlocks == 1 && penups == 1);
    CHECK(lists == 1);
    gfx.dump(out + "/14_cancel_files.ppm");
}

int main(int argc, char** argv) {
    std::string out = argc > 1 ? argv[1] : ".";
    test_parsers();
    test_flow(out);
    test_cancel(out);
    printf("%d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
