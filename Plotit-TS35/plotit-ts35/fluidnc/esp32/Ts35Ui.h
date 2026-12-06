// Plotit touch UI for the MKS TS35-R (480x320) - hardware independent.
//
// This header has NO FluidNC / Arduino / ESP-IDF dependencies on purpose: it only talks to
// two tiny interfaces (Gfx for drawing, Host for sending commands). That lets tools/host_test.cpp
// compile it on a PC, unit-test the parsers and render every screen to an image.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "Ts35Font.h"

namespace plotit {

constexpr int SCREEN_W = 480;
constexpr int SCREEN_H = 320;

inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

namespace col {
    const uint16_t BG      = rgb565(10, 14, 30);
    const uint16_t PANEL   = rgb565(20, 28, 52);
    const uint16_t TEXT    = rgb565(235, 240, 255);
    const uint16_t DIM     = rgb565(130, 142, 170);
    const uint16_t ACCENT  = rgb565(80, 200, 255);
    const uint16_t OK      = rgb565(70, 210, 120);
    const uint16_t WARN    = rgb565(255, 190, 60);
    const uint16_t BAD     = rgb565(255, 90, 90);
    const uint16_t BTN     = rgb565(36, 50, 92);
    const uint16_t BTN_ON  = rgb565(60, 110, 200);
    const uint16_t BORDER  = rgb565(70, 90, 150);
    const uint16_t BTN_BAD = rgb565(150, 40, 50);
    const uint16_t BTN_OK  = rgb565(30, 110, 70);
}  // namespace col

// ---------------------------------------------------------------------------------------------
// Interfaces implemented by the device glue (Ts35Plotit.cpp) and by the PC test harness.
// ---------------------------------------------------------------------------------------------
struct Gfx {
    virtual ~Gfx() {}
    virtual void fillRect(int x, int y, int w, int h, uint16_t rgb) = 0;
    // Draw one 8x16 glyph (rows: 16 bytes, MSB = left pixel) scaled by an integer factor,
    // with an opaque background. Cell size is (8*scale) x (16*scale).
    virtual void glyph(int x, int y, const uint8_t* rows16, int scale, uint16_t fg, uint16_t bg) = 0;
};

struct Host {
    virtual ~Host() {}
    virtual void send_line(const std::string& line) = 0;  // run a G-code / $ line through FluidNC
    virtual void realtime(uint8_t c)                = 0;  // '!' hold, '~' resume, 0x18 reset
};

// ---------------------------------------------------------------------------------------------
// Text helpers
// ---------------------------------------------------------------------------------------------
inline void draw_text(Gfx& g, int x, int y, const std::string& s, int scale, uint16_t fg, uint16_t bg) {
    for (size_t i = 0; i < s.size(); ++i) {
        unsigned char c = (unsigned char)s[i];
        if (c < 32 || c > 126) {
            c = '?';
        }
        g.glyph(x + (int)i * FONT_W * scale, y, FONT8X16[c - 32], scale, fg, bg);
    }
}
inline int text_w(const std::string& s, int scale) {
    return (int)s.size() * FONT_W * scale;
}
// Truncate to at most n chars ("..") - no padding.
inline std::string trunc_to(const std::string& s, size_t n) {
    if (s.size() <= n) {
        return s;
    }
    if (n <= 2) {
        return s.substr(0, n);
    }
    return s.substr(0, n - 2) + "..";
}
// Exactly n chars: truncated or space-padded. Drawing it over an opaque background erases old text.
inline std::string pad_to(const std::string& s, size_t n) {
    std::string t = trunc_to(s, n);
    if (t.size() < n) {
        t += std::string(n - t.size(), ' ');
    }
    return t;
}
inline void draw_text_center(Gfx& g, int x, int y, int w, const std::string& s, int scale, uint16_t fg, uint16_t bg) {
    int tw = text_w(s, scale);
    draw_text(g, x + (w - tw) / 2, y, s, scale, fg, bg);
}

// ---------------------------------------------------------------------------------------------
// FluidNC report parsing (pure functions, unit-tested)
// ---------------------------------------------------------------------------------------------
struct Status {
    std::string state = "?";  // Idle Run Hold Alarm Door Jog Home Check Sleep
    float       pos[3] = { 0, 0, 0 };
    bool        have_pos  = false;
    bool        sd_active = false;
    float       pct       = 0;
    std::string file;
};

inline std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    size_t                   start = 0;
    for (;;) {
        size_t p = s.find(sep, start);
        if (p == std::string::npos) {
            out.push_back(s.substr(start));
            break;
        }
        out.push_back(s.substr(start, p - start));
        start = p + 1;
    }
    return out;
}

// Parses "<Idle|MPos:1.000,2.000,3.000|FS:0,0|SD:45.20,/text.gcode>". Returns false if not a status report.
// 'st' keeps its old position when the report has none; the SD fields are always overwritten.
inline bool parse_status(const std::string& line, Status& st) {
    if (line.size() < 3 || line[0] != '<') {
        return false;
    }
    std::string body = line.substr(1);
    while (!body.empty() && (body.back() == '>' || body.back() == '\r' || body.back() == '\n')) {
        body.pop_back();
    }
    auto fields = split(body, '|');
    if (fields.empty()) {
        return false;
    }
    std::string state = fields[0];
    size_t      colon = state.find(':');
    if (colon != std::string::npos) {
        state = state.substr(0, colon);
    }
    st.state     = state;
    st.sd_active = false;
    st.pct       = 0;
    st.file.clear();
    for (size_t i = 1; i < fields.size(); ++i) {
        const std::string& f = fields[i];
        if (f.compare(0, 5, "MPos:") == 0 || f.compare(0, 5, "WPos:") == 0) {
            auto v = split(f.substr(5), ',');
            for (size_t k = 0; k < 3 && k < v.size(); ++k) {
                st.pos[k] = (float)atof(v[k].c_str());
            }
            st.have_pos = true;
        } else if (f.compare(0, 3, "SD:") == 0) {
            std::string v = f.substr(3);
            size_t      c = v.find(',');
            st.pct        = (float)atof(v.substr(0, c).c_str());
            if (c != std::string::npos) {
                st.file = v.substr(c + 1);
            }
            st.sd_active = true;
        }
    }
    return true;
}

// "/sd/foo.gcode" -> "/foo.gcode" (the $SD/Run argument is relative to the card)
inline std::string normalize_sd_path(const std::string& p) {
    if (p.compare(0, 4, "/sd/") == 0) {
        return p.substr(3);
    }
    if (!p.empty() && p[0] != '/') {
        return "/" + p;
    }
    return p;
}

inline std::string lower(std::string s) {
    for (auto& c : s) {
        if (c >= 'A' && c <= 'Z') {
            c = (char)(c - 'A' + 'a');
        }
    }
    return s;
}
inline bool is_gcode_name(const std::string& name) {
    static const char* ext[] = { ".gcode", ".nc", ".gc", ".gco", ".ngc", ".g" };
    std::string        n     = lower(name);
    for (auto e : ext) {
        size_t el = strlen(e);
        if (n.size() > el && n.compare(n.size() - el, el, e) == 0) {
            return true;
        }
    }
    return false;
}

struct FileEntry {
    std::string name;  // file name only
    std::string path;  // full path on the card, starting with '/'
    long        size = 0;
};

// Rebuilds full paths from `$SD/List` output. FluidNC walks the card recursively and prints
//   [DIR:<depth spaces>name          and         [FILE: <depth spaces>name|SIZE:123]
// in pre-order, so a stack of directory names indexed by depth gives each file's path.
struct FileListParser {
    std::vector<std::string> dirs;
    std::vector<FileEntry>   files;
    bool                     done   = false;
    bool                     failed = false;
    static const size_t      MAX_FILES = 100;

    void reset() {
        dirs.clear();
        files.clear();
        done   = false;
        failed = false;
    }

    static std::string strip_end(std::string s) {
        while (!s.empty() && (s.back() == ']' || s.back() == '\r' || s.back() == '\n')) {
            s.pop_back();
        }
        return s;
    }

    // Returns true if the line belonged to the list.
    bool feed(const std::string& raw) {
        if (done) {
            return false;
        }
        if (raw.compare(0, 5, "[DIR:") == 0) {
            std::string rest  = strip_end(raw.substr(5));
            size_t      depth = 0;
            while (depth < rest.size() && rest[depth] == ' ') {
                ++depth;
            }
            std::string name = rest.substr(depth);
            if (dirs.size() > depth) {
                dirs.resize(depth);
            }
            while (dirs.size() < depth) {
                dirs.push_back("");
            }
            dirs.push_back(name);
            return true;
        }
        if (raw.compare(0, 6, "[FILE:") == 0) {
            std::string rest = raw.substr(6);
            if (!rest.empty() && rest[0] == ' ') {
                rest.erase(0, 1);
            }
            size_t depth = 0;
            while (depth < rest.size() && rest[depth] == ' ') {
                ++depth;
            }
            rest             = rest.substr(depth);
            size_t      bar  = rest.find("|SIZE:");
            std::string name = rest.substr(0, bar);
            long        size = 0;
            if (bar != std::string::npos) {
                size = atol(rest.c_str() + bar + 6);
            }
            if (dirs.size() > depth) {
                dirs.resize(depth);
            }
            if (is_gcode_name(name) && name[0] != '.' && files.size() < MAX_FILES) {
                std::string path;
                for (auto& d : dirs) {
                    path += "/" + d;
                }
                path += "/" + name;
                bool hidden = false;
                for (auto& d : dirs) {
                    if (!d.empty() && d[0] == '.') {
                        hidden = true;
                    }
                }
                if (!hidden) {
                    files.push_back({ name, path, size });
                }
            }
            return true;
        }
        if (raw == "ok") {
            done = true;
            return true;
        }
        if (raw.compare(0, 6, "error:") == 0) {
            done   = true;
            failed = true;
            return true;
        }
        return false;
    }
};

struct WifiInfo {
    bool        known = false;
    std::string mode;    // "AP" / "STA"
    std::string ssid;
    std::string ip;
    std::string status;  // STA only
};

// Understands both formats FluidNC prints:
//   Mode=STA:SSID=home:Status=Connected:IP=192.168.1.5:MAC=..      (from [ESP420], wrapped in [MSG:..])
//   [MSG:INFO: AP SSID FluidNC IP 192.168.0.1 mask 255.255.255.0 channel 1]   (boot message)
inline bool parse_wifi_line(const std::string& raw, WifiInfo& w) {
    size_t m = raw.find("Mode=");
    if (m != std::string::npos) {
        std::string body = raw.substr(m);
        while (!body.empty() && (body.back() == ']' || body.back() == '\r' || body.back() == '\n')) {
            body.pop_back();
        }
        WifiInfo n = w;
        for (auto& kv : split(body, ':')) {
            size_t eq = kv.find('=');
            if (eq == std::string::npos) {
                continue;
            }
            std::string k = kv.substr(0, eq), v = kv.substr(eq + 1);
            if (k == "Mode") {
                n.mode = v;
            } else if (k == "SSID") {
                n.ssid = v;
            } else if (k == "IP") {
                n.ip = v;
            } else if (k == "Status") {
                n.status = v;
            }
        }
        if (!n.mode.empty()) {
            n.known = true;
            w       = n;
            return true;
        }
        return false;
    }
    size_t a = raw.find("AP SSID ");
    if (a != std::string::npos) {
        size_t      s0   = a + 8;
        size_t      ipm  = raw.find(" IP ", s0);
        if (ipm == std::string::npos) {
            return false;
        }
        std::string ssid = raw.substr(s0, ipm - s0);
        size_t      i0   = ipm + 4;
        size_t      i1   = raw.find_first_of(" ]", i0);
        w.mode           = "AP";
        w.ssid           = ssid;
        w.ip             = raw.substr(i0, i1 == std::string::npos ? std::string::npos : i1 - i0);
        w.status         = "";
        w.known          = true;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------------------------
// The UI
// ---------------------------------------------------------------------------------------------
enum class Screen { Splash, Home, Files, Wifi, Tools };
enum class Act {
    None, TabHome, TabFiles, TabWifi, TabTools,
    Pause, Resume, Stop, Cancel, Reprint, Unlock, HomeAxes,
    FilesUp, FilesDown, FilesRefresh, FileRow, DialogRun, DialogBack,
    WifiRefresh,
    PenUp, PenDown, SetOrigin, GoOrigin
};

struct Button {
    int         x = 0, y = 0, w = 0, h = 0;
    std::string label;
    Act         act = Act::None;
    int         arg = 0;
    uint16_t    color = col::BTN;
};

class Ui {
public:
    Ui(Gfx& g, Host& h) : g_(g), host_(h) {}

    // ---- inputs ----
    void feed_line(const std::string& line);  // every line FluidNC wrote to our channel
    void tap(int x, int y);                   // touch-down at screen coordinates
    void tick(uint32_t now_ms);               // call every ~50-100 ms

    // ---- state visible to tests ----
    Screen             screen() const { return screen_; }
    const Status&      status() const { return st_; }
    const FileListParser& list() const { return list_; }
    const WifiInfo&    wifi() const { return wifi_; }
    bool               dialog_open() const { return dialog_idx_ >= 0; }
    const std::string& last_file() const { return last_file_; }
    void               force_redraw() { full_ = true; }

private:
    Gfx&  g_;
    Host& host_;

    Screen   screen_ = Screen::Splash;
    uint32_t now_ = 0, boot_ms_ = 0;
    bool     booted_ = false;
    bool     full_ = true;

    Status      st_;
    bool        got_status_ = false;
    bool        was_active_ = false;  // an SD job was active in the previous report
    bool        job_done_ = false;
    bool        job_stopped_ = false;
    std::string last_file_;
    std::string tool_msg_ = "Ready";

    // files
    FileListParser list_;
    enum class ListState { Never, Loading, Ready, Failed, Busy } list_state_ = ListState::Never;
    uint32_t list_req_ms_ = 0;
    int      scroll_ = 0;
    int      dialog_idx_ = -1;

    // wifi
    WifiInfo wifi_;
    uint32_t wifi_req_ms_ = 0;
    bool     wifi_asked_ = false;

    // confirm arming for STOP / CANCEL
    Act      armed_ = Act::None;
    uint32_t armed_ms_ = 0;

    // delayed commands (after a reset: unlock, pen up)
    std::vector<std::pair<uint32_t, std::string>> sched_;

    std::vector<Button> btns_;
    int      flash_idx_ = -1;
    Button   flash_btn_;
    uint32_t flash_until_ = 0;

    // draw caches (strings last drawn) - only changed fields are redrawn
    std::string c_chip_, c_file_, c_pct_, c_msg_, c_pos_[3], c_btnkey_;
    int         c_bar_ = -1;

    static const int ROW_H = 44, ROWS = 5, LIST_Y = 44;

    // layout/draw
    void go(Screen s);
    void layout_buttons();
    void draw_all();
    void draw_topbar();
    void draw_tabbar();
    void draw_button(const Button& b, bool pressed);
    void draw_buttons_only();
    void draw_home_static();
    void draw_home_dynamic();
    void draw_files();
    void draw_dialog();
    void draw_wifi();
    void draw_tools();
    void draw_splash();
    void fill(int x, int y, int w, int h, uint16_t c) { g_.fillRect(x, y, w, h, c); }
    void frame(int x, int y, int w, int h, uint16_t border, uint16_t inner);

    // behaviour
    bool is_running() const { return st_.state == "Run" || st_.state == "Hold" || st_.state == "Door" || st_.state == "Jog"; }
    bool is_job_state() const { return st_.state == "Run" || st_.state == "Hold" || st_.state == "Door"; }
    void do_act(const Button& b);
    void request_files();
    void request_wifi();
    void stop_job(bool cancel);
    void send(const std::string& l) { host_.send_line(l); }
    void after(uint32_t ms, const std::string& l) { sched_.push_back({ now_ + ms, l }); }
    uint16_t state_color() const;
    std::string state_label() const;
    std::string home_message() const;
    std::string button_key() const;
};

// ============================ implementation ==============================================

inline void Ui::frame(int x, int y, int w, int h, uint16_t border, uint16_t inner) {
    fill(x, y, w, h, border);
    fill(x + 2, y + 2, w - 4, h - 4, inner);
}

inline uint16_t Ui::state_color() const {
    const std::string& s = st_.state;
    if (s == "Run") return col::OK;
    if (s == "Hold" || s == "Door") return col::WARN;
    if (s == "Alarm") return col::BAD;
    if (s == "Idle") return col::ACCENT;
    return col::DIM;
}
inline std::string Ui::state_label() const {
    if (!got_status_) return "WAIT";
    std::string s = st_.state;
    for (auto& c : s) {
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    }
    return s;
}

inline void Ui::go(Screen s) {
    screen_      = s;
    full_        = true;
    dialog_idx_  = -1;
    armed_       = Act::None;
    if (s == Screen::Files) {
        if (is_job_state()) {
            list_state_ = ListState::Busy;  // the card is in use while plotting
        } else if (list_state_ == ListState::Never || list_state_ == ListState::Failed || list_state_ == ListState::Busy) {
            request_files();
        }
    }
    if (s == Screen::Wifi && (!wifi_asked_ || now_ - wifi_req_ms_ > 20000)) {
        request_wifi();
    }
}

inline void Ui::request_files() {
    if (is_job_state()) {
        list_state_ = ListState::Busy;  // the card is busy while plotting
        return;
    }
    list_.reset();
    list_state_  = ListState::Loading;
    list_req_ms_ = now_;
    scroll_      = 0;
    send("$SD/List");
}
inline void Ui::request_wifi() {
    wifi_asked_  = true;
    wifi_req_ms_ = now_;
    send("[ESP420]");
}

inline void Ui::stop_job(bool cancel) {
    host_.realtime(0x18);      // soft reset: aborts the job and stops motion
    after(600, "$X");          // clear the alarm a reset during motion leaves behind
    after(1100, "G0 Z5");      // lift the pen
    job_stopped_ = true;
    if (cancel) {
        last_file_.clear();
        go(Screen::Files);
        list_state_ = ListState::Never;
        after(1800, "");       // marker: re-list the card once things have settled (see tick)
    }
}

inline std::string Ui::button_key() const {
    if (screen_ != Screen::Home) return "";
    if (st_.state == "Run") return "run|" + std::string(armed_ == Act::Stop ? "S" : armed_ == Act::Cancel ? "C" : "-");
    if (st_.state == "Hold" || st_.state == "Door") return "hold|" + std::string(armed_ == Act::Stop ? "S" : armed_ == Act::Cancel ? "C" : "-");
    if (st_.state == "Alarm") return "alarm";
    return last_file_.empty() ? "idle" : "idle+file";
}

inline void Ui::layout_buttons() {
    btns_.clear();
    // tab bar (always)
    const char* tabs[4] = { "HOME", "FILES", "WIFI", "TOOLS" };
    Act         tact[4] = { Act::TabHome, Act::TabFiles, Act::TabWifi, Act::TabTools };
    Screen      tscr[4] = { Screen::Home, Screen::Files, Screen::Wifi, Screen::Tools };
    for (int i = 0; i < 4; ++i) {
        Button b;
        b.x = i * 120; b.y = 272; b.w = 120; b.h = 48;
        b.label = tabs[i]; b.act = tact[i];
        b.color = (screen_ == tscr[i]) ? col::BTN_ON : col::PANEL;
        btns_.push_back(b);
    }
    if (dialog_idx_ >= 0) {
        Button r; r.x = 70;  r.y = 190; r.w = 160; r.h = 52; r.label = "RUN";    r.act = Act::DialogRun;  r.color = col::BTN_OK;
        Button c; c.x = 250; c.y = 190; c.w = 160; c.h = 52; c.label = "CANCEL"; c.act = Act::DialogBack; c.color = col::BTN;
        btns_.push_back(r);
        btns_.push_back(c);
        return;
    }
    auto mk = [&](int slot, int slots, const std::string& label, Act a, uint16_t color) {
        int gap = 12, total = 456;
        int w = (total - gap * (slots - 1)) / slots;
        Button b; b.x = 12 + slot * (w + gap); b.y = 214; b.w = w; b.h = 50;
        b.label = label; b.act = a; b.color = color;
        btns_.push_back(b);
    };
    if (screen_ == Screen::Home) {
        if (st_.state == "Run") {
            mk(0, 3, "PAUSE", Act::Pause, col::BTN);
            mk(1, 3, armed_ == Act::Stop ? "SURE?" : "STOP", Act::Stop, armed_ == Act::Stop ? col::BTN_BAD : col::BTN);
            mk(2, 3, armed_ == Act::Cancel ? "SURE?" : "CANCEL", Act::Cancel, armed_ == Act::Cancel ? col::BTN_BAD : col::BTN);
        } else if (st_.state == "Hold" || st_.state == "Door") {
            mk(0, 3, "RESUME", Act::Resume, col::BTN_OK);
            mk(1, 3, armed_ == Act::Stop ? "SURE?" : "STOP", Act::Stop, armed_ == Act::Stop ? col::BTN_BAD : col::BTN);
            mk(2, 3, armed_ == Act::Cancel ? "SURE?" : "CANCEL", Act::Cancel, armed_ == Act::Cancel ? col::BTN_BAD : col::BTN);
        } else if (st_.state == "Alarm") {
            mk(0, 2, "UNLOCK", Act::Unlock, col::BTN_BAD);
            mk(1, 2, "HOME", Act::HomeAxes, col::BTN);
        } else if (!last_file_.empty()) {
            mk(0, 1, "REPRINT", Act::Reprint, col::BTN_OK);
        }
    } else if (screen_ == Screen::Files) {
        Button up; up.x = 416; up.y = LIST_Y;       up.w = 60; up.h = 60; up.label = "UP";   up.act = Act::FilesUp;      btns_.push_back(up);
        Button dn; dn.x = 416; dn.y = LIST_Y + 68;  dn.w = 60; dn.h = 60; dn.label = "DN";   dn.act = Act::FilesDown;    btns_.push_back(dn);
        Button rf; rf.x = 416; rf.y = LIST_Y + 136; rf.w = 60; rf.h = 60; rf.label = "SCAN"; rf.act = Act::FilesRefresh; btns_.push_back(rf);
        for (int i = 0; i < ROWS && list_state_ == ListState::Ready; ++i) {
            int idx = scroll_ + i;
            if (idx >= (int)list_.files.size()) break;
            Button r; r.x = 8; r.y = LIST_Y + i * ROW_H; r.w = 400; r.h = ROW_H - 4;
            r.label = list_.files[idx].name; r.act = Act::FileRow; r.arg = idx; r.color = col::PANEL;
            btns_.push_back(r);
        }
    } else if (screen_ == Screen::Wifi) {
        mk(0, 1, "REFRESH", Act::WifiRefresh, col::BTN);
    } else if (screen_ == Screen::Tools) {
        struct T { const char* l; Act a; uint16_t c; } t[6] = {
            { "UNLOCK", Act::Unlock, col::BTN_BAD }, { "HOME", Act::HomeAxes, col::BTN }, { "SET ORIGIN", Act::SetOrigin, col::BTN },
            { "PEN UP", Act::PenUp, col::BTN },      { "PEN DOWN", Act::PenDown, col::BTN }, { "GO ORIGIN", Act::GoOrigin, col::BTN }
        };
        for (int i = 0; i < 6; ++i) {
            Button b; b.x = 12 + (i % 3) * 156; b.y = 48 + (i / 3) * 80; b.w = 144; b.h = 68;
            b.label = t[i].l; b.act = t[i].a; b.color = t[i].c;
            btns_.push_back(b);
        }
    }
}

inline void Ui::draw_button(const Button& b, bool pressed) {
    uint16_t body = pressed ? col::BTN_ON : b.color;
    frame(b.x, b.y, b.w, b.h, pressed ? col::ACCENT : col::BORDER, body);
    if (b.act == Act::FileRow) {
        draw_text(g_, b.x + 10, b.y + (b.h - 32) / 2, pad_to(b.label, (b.w - 20) / 16), 2, col::TEXT, body);
        return;
    }
    int scale = (text_w(b.label, 2) <= b.w - 8) ? 2 : 1;
    int ty    = b.y + (b.h - FONT_H * scale) / 2;
    draw_text_center(g_, b.x + 2, ty, b.w - 4, b.label, scale, col::TEXT, body);
}

inline void Ui::draw_buttons_only() {
    // wipe the button band of this screen and redraw
    if (screen_ == Screen::Home || screen_ == Screen::Wifi) {
        fill(0, 210, SCREEN_W, 60, col::BG);
    }
    for (auto& b : btns_) {
        if (b.act >= Act::TabHome && b.act <= Act::TabTools) continue;
        if (screen_ == Screen::Files && b.act == Act::FileRow) continue;  // rows drawn by draw_files
        draw_button(b, false);
    }
}

inline void Ui::draw_topbar() {
    fill(0, 0, SCREEN_W, 38, col::PANEL);
    draw_text(g_, 12, 3, "PLOTIT", 2, col::ACCENT, col::PANEL);
    c_chip_.clear();
}

inline void Ui::draw_tabbar() {
    fill(0, 268, SCREEN_W, 4, col::BG);
    for (auto& b : btns_) {
        if (b.act >= Act::TabHome && b.act <= Act::TabTools) draw_button(b, false);
    }
}

inline void Ui::draw_splash() {
    fill(0, 0, SCREEN_W, SCREEN_H, col::BG);
    draw_text_center(g_, 0, 84, SCREEN_W, "PLOTIT", 6, col::ACCENT, col::BG);
    draw_text_center(g_, 0, 200, SCREEN_W, "Pen plotter controller", 2, col::TEXT, col::BG);
    draw_text_center(g_, 0, 252, SCREEN_W, "FluidNC + Plotit touch UI", 1, col::DIM, col::BG);
}

inline void Ui::draw_home_static() {
    fill(0, 38, SCREEN_W, 230, col::BG);
    c_file_.clear(); c_pct_.clear(); c_msg_.clear(); c_bar_ = -1;
    for (auto& p : c_pos_) p.clear();
    c_btnkey_.clear();
}

inline std::string Ui::home_message() const {
    if (!got_status_) return "Connecting to controller...";
    if (st_.state == "Alarm") return "ALARM - tap UNLOCK, then re-check the pen";
    if (st_.state == "Hold" || st_.state == "Door") return "Paused - tap RESUME to continue";
    if (st_.state == "Run") return st_.sd_active ? "Plotting..." : "Running...";
    if (job_done_) return "Job finished";
    if (job_stopped_) return "Job stopped";
    return "Ready";
}

inline void Ui::draw_home_dynamic() {
    char buf[48];
    // state chip
    std::string chip = state_label();
    if (chip != c_chip_) {
        c_chip_ = chip;
        fill(332, 0, 148, 38, col::PANEL);
        fill(372, 3, 104, 32, state_color());
        draw_text_center(g_, 372, 3, 104, chip, 2, col::BG, state_color());
    }
    if (screen_ != Screen::Home) return;

    std::string file = st_.sd_active ? st_.file : (last_file_.empty() ? "No job running" : last_file_);
    file = "File: " + file;
    if (file != c_file_) {
        c_file_ = file;
        draw_text(g_, 12, 46, pad_to(file, 56), 1, col::DIM, col::BG);
    }

    float pct = st_.sd_active ? st_.pct : (job_done_ ? 100.f : 0.f);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    snprintf(buf, sizeof buf, "%3d%%", (int)(pct + 0.5f));
    std::string ps = buf;
    if (ps != c_pct_) {
        c_pct_ = ps;
        draw_text(g_, 12, 66, ps, 5, job_done_ && !st_.sd_active ? col::OK : col::TEXT, col::BG);
    }

    const char* axis[3] = { "X", "Y", "Z" };
    for (int i = 0; i < 3; ++i) {
        snprintf(buf, sizeof buf, "%s %8.2f", axis[i], st_.pos[i]);
        std::string s = buf;
        if (s != c_pos_[i]) {
            c_pos_[i] = s;
            draw_text(g_, 232, 66 + i * 32, s, 2, col::TEXT, col::BG);
        }
    }

    int bar = (int)(pct * 4.56f);  // 456 px wide
    if (bar != c_bar_) {
        c_bar_ = bar;
        frame(10, 164, 460, 24, col::BORDER, col::PANEL);
        if (bar > 0) fill(12, 166, bar > 456 ? 456 : bar, 20, st_.state == "Hold" ? col::WARN : col::OK);
    }

    std::string msg = home_message();
    if (msg != c_msg_) {
        c_msg_ = msg;
        draw_text(g_, 12, 192, pad_to(msg, 56), 1, st_.state == "Alarm" ? col::BAD : col::DIM, col::BG);
    }

    std::string key = button_key();
    if (key != c_btnkey_) {
        c_btnkey_ = key;
        layout_buttons();
        draw_buttons_only();
    }
}

inline void Ui::draw_files() {
    fill(0, 38, SCREEN_W, 230, col::BG);
    layout_buttons();
    // buttons on the right
    for (auto& b : btns_) {
        if (b.act == Act::FilesUp || b.act == Act::FilesDown || b.act == Act::FilesRefresh) draw_button(b, false);
    }
    int n = (int)list_.files.size();
    if (list_state_ == ListState::Ready && n > 0) {
        for (auto& b : btns_) {
            if (b.act == Act::FileRow) draw_button(b, false);
        }
        char buf[40];
        snprintf(buf, sizeof buf, "%d-%d of %d", scroll_ + 1, scroll_ + ROWS > n ? n : scroll_ + ROWS, n);
        draw_text(g_, 416, LIST_Y + 204, pad_to(buf, 8), 1, col::DIM, col::BG);
    } else {
        const char* m = "Reading SD card...";
        if (list_state_ == ListState::Ready) m = "No G-code files on the card";
        if (list_state_ == ListState::Failed) m = "Could not read SD card";
        if (list_state_ == ListState::Busy) m = "Card busy while plotting";
        draw_text(g_, 12, LIST_Y + 80, m, 2, col::DIM, col::BG);
    }
}

inline void Ui::draw_dialog() {
    layout_buttons();
    frame(40, 60, 400, 200, col::ACCENT, col::PANEL);
    draw_text_center(g_, 40, 76, 400, "Start this plot?", 2, col::TEXT, col::PANEL);
    const FileEntry& f = list_.files[dialog_idx_];
    draw_text_center(g_, 40, 120, 400, trunc_to(f.name, 24), 2, col::ACCENT, col::PANEL);
    draw_text_center(g_, 40, 156, 400, trunc_to(f.path, 48), 1, col::DIM, col::PANEL);
    for (auto& b : btns_) {
        if (b.act == Act::DialogRun || b.act == Act::DialogBack) draw_button(b, false);
    }
}

inline void Ui::draw_wifi() {
    fill(0, 38, SCREEN_W, 230, col::BG);
    layout_buttons();
    draw_buttons_only();
    char buf[64];
    int  y = 52;
    auto line = [&](const char* k, const std::string& v, uint16_t c) {
        draw_text(g_, 12, y, pad_to(k, 8), 2, col::DIM, col::BG);
        draw_text(g_, 12 + 8 * 16, y, pad_to(v, 21), 2, c, col::BG);
        y += 34;
    };
    if (!wifi_.known) {
        line("Mode", "reading...", col::DIM);
        line("Name", "-", col::DIM);
        line("IP", "-", col::DIM);
    } else {
        line("Mode", wifi_.mode == "AP" ? "Plotter hotspot (AP)" : "Joined network (STA)", col::TEXT);
        line("Name", wifi_.ssid.empty() ? "-" : wifi_.ssid, col::TEXT);
        line("IP", wifi_.ip.empty() ? "-" : wifi_.ip, col::ACCENT);
    }
    snprintf(buf, sizeof buf, "Plotit app: %s  port 23", wifi_.ip.empty() ? "<IP>" : wifi_.ip.c_str());
    draw_text(g_, 12, y + 8, pad_to(buf, 56), 1, col::DIM, col::BG);
    snprintf(buf, sizeof buf, "Web page:   http://%s", wifi_.ip.empty() ? "<IP>" : wifi_.ip.c_str());
    draw_text(g_, 12, y + 30, pad_to(buf, 56), 1, col::DIM, col::BG);
}

inline void Ui::draw_tools() {
    fill(0, 38, SCREEN_W, 230, col::BG);
    layout_buttons();
    draw_buttons_only();
    draw_text(g_, 12, 220, pad_to("Last: " + tool_msg_, 56), 1, col::DIM, col::BG);
}

inline void Ui::draw_all() {
    if (screen_ == Screen::Splash) {
        draw_splash();
        return;
    }
    layout_buttons();
    draw_topbar();
    draw_tabbar();
    switch (screen_) {
        case Screen::Home: draw_home_static(); break;
        case Screen::Files: {
            int d = dialog_idx_;
            dialog_idx_ = -1;  // draw the list underneath first
            draw_files();
            dialog_idx_ = d;
            if (d >= 0) draw_dialog();
            break;
        }
        case Screen::Wifi: draw_wifi(); break;
        case Screen::Tools: draw_tools(); break;
        default: break;
    }
    draw_home_dynamic();  // chip (+ home fields when on Home)
    full_ = false;
}

inline void Ui::feed_line(const std::string& raw) {
    std::string line = raw;
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
    if (line.empty()) return;

    if (line[0] == '<') {
        Status n = st_;
        if (parse_status(line, n)) {
            bool was = st_.sd_active;
            st_      = n;
            got_status_ = true;
            if (st_.sd_active) {
                job_done_    = false;
                job_stopped_ = false;
                last_file_   = normalize_sd_path(st_.file);
            }
            if (was && !st_.sd_active && st_.state == "Idle") {
                job_done_ = true;  // SD field vanished while idle: the file ran to the end
            }
            if (st_.state == "Alarm") job_done_ = false;
            was_active_ = st_.sd_active;
        }
        return;
    }
    if (list_state_ == ListState::Loading) {
        if (list_.feed(line)) {
            if (list_.done) {
                list_state_ = list_.failed ? ListState::Failed : ListState::Ready;
                if (screen_ == Screen::Files) full_ = true;
            }
            return;
        }
    }
    parse_wifi_line(line, wifi_);
    if (screen_ == Screen::Wifi && wifi_.known) full_ = true;
}

inline void Ui::do_act(const Button& b) {
    switch (b.act) {
        case Act::TabHome: go(Screen::Home); break;
        case Act::TabFiles: go(Screen::Files); break;
        case Act::TabWifi: go(Screen::Wifi); break;
        case Act::TabTools: go(Screen::Tools); break;
        case Act::Pause: host_.realtime('!'); break;
        case Act::Resume: host_.realtime('~'); break;
        case Act::Stop:
        case Act::Cancel:
            if (armed_ == b.act && now_ - armed_ms_ < 3000) {
                armed_ = Act::None;
                stop_job(b.act == Act::Cancel);
            } else {
                armed_ = b.act;
                armed_ms_ = now_;
                c_btnkey_.clear();
            }
            break;
        case Act::Reprint:
            if (!last_file_.empty()) {
                send("$SD/Run=" + last_file_);
                job_done_ = false;
                job_stopped_ = false;
            }
            break;
        case Act::Unlock: send("$X"); tool_msg_ = "$X (unlock)"; break;
        case Act::HomeAxes: send("$H"); tool_msg_ = "$H (home: pen up)"; break;
        case Act::PenUp: send("G0 Z5"); tool_msg_ = "G0 Z5 (pen up)"; break;
        case Act::PenDown: send("G1 Z0 F1000"); tool_msg_ = "G1 Z0 F1000 (pen down)"; break;
        case Act::SetOrigin: send("G10 L20 P1 X0 Y0"); tool_msg_ = "origin set here"; break;
        case Act::GoOrigin: send("G90 G0 X0 Y0"); tool_msg_ = "G0 X0 Y0 (origin)"; break;
        case Act::FilesUp: if (scroll_ > 0) { scroll_ = scroll_ >= ROWS ? scroll_ - ROWS : 0; full_ = true; } break;
        case Act::FilesDown:
            if (scroll_ + ROWS < (int)list_.files.size()) { scroll_ += ROWS; full_ = true; }
            break;
        case Act::FilesRefresh: request_files(); full_ = true; break;
        case Act::FileRow: dialog_idx_ = b.arg; full_ = true; break;
        case Act::DialogRun: {
            std::string path = list_.files[dialog_idx_].path;
            dialog_idx_ = -1;
            last_file_ = path;
            job_done_ = false;
            job_stopped_ = false;
            send("$SD/Run=" + path);
            go(Screen::Home);
            break;
        }
        case Act::DialogBack: dialog_idx_ = -1; full_ = true; break;
        case Act::WifiRefresh: request_wifi(); break;
        default: break;
    }
}

inline void Ui::tap(int x, int y) {
    if (screen_ == Screen::Splash) return;
    layout_buttons();
    for (size_t i = 0; i < btns_.size(); ++i) {
        const Button& b = btns_[i];
        if (x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h) {
            if (b.act != Act::FileRow && b.act != Act::None) {
                draw_button(b, true);
                flash_idx_   = (int)i;
                flash_btn_   = b;
                flash_until_ = now_ + 150;
            }
            Button copy = b;
            do_act(copy);
            return;
        }
    }
}

inline void Ui::tick(uint32_t now) {
    now_ = now;
    if (!booted_) {
        booted_ = true;
        boot_ms_ = now;
    }
    if (screen_ == Screen::Splash) {
        if (full_) { draw_splash(); full_ = false; }
        if (now - boot_ms_ > 1800) go(Screen::Home);
        return;
    }
    // delayed commands
    for (size_t i = 0; i < sched_.size();) {
        if (now >= sched_[i].first) {
            std::string cmd = sched_[i].second;
            sched_.erase(sched_.begin() + (long)i);
            if (cmd.empty()) {
                // post-cancel re-scan (skip if a scan is already running or done)
                if (screen_ == Screen::Files && (list_state_ == ListState::Never || list_state_ == ListState::Failed)) {
                    request_files();
                    full_ = true;
                }
            } else {
                send(cmd);
            }
        } else {
            ++i;
        }
    }
    if (armed_ != Act::None && now - armed_ms_ >= 3000) {
        armed_ = Act::None;
        c_btnkey_.clear();
    }
    // The card is unavailable during a plot (e.g. started from the phone app): follow the job state.
    if (screen_ == Screen::Files && dialog_idx_ < 0 && got_status_) {
        if (is_job_state() && list_state_ != ListState::Busy) {
            list_state_ = ListState::Busy;
            full_       = true;
        } else if (!is_job_state() && list_state_ == ListState::Busy) {
            request_files();
            full_ = true;
        }
    }
    if (list_state_ == ListState::Loading && now - list_req_ms_ > 8000) {
        list_state_ = ListState::Failed;
        if (screen_ == Screen::Files) full_ = true;
    }
    if (flash_idx_ >= 0 && now >= flash_until_) {
        flash_idx_ = -1;
        if (!full_) {
            // Clear the pressed look - but only if that exact button is still on screen.
            layout_buttons();
            for (auto& b : btns_) {
                if (b.x == flash_btn_.x && b.y == flash_btn_.y && b.w == flash_btn_.w && b.h == flash_btn_.h &&
                    b.act == flash_btn_.act) {
                    draw_button(b, false);
                    break;
                }
            }
        }
    }
    if (full_) {
        draw_all();
    } else {
        draw_home_dynamic();
    }
}

}  // namespace plotit
