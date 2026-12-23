#include "widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include "../../third_party/imgui/imgui_internal.h"

namespace ui {

Fonts fonts;

static bool exists(const char* p) { if (FILE* f = std::fopen(p, "rb")) { std::fclose(f); return true; } return false; }

void loadFonts() {
    ImGuiIO& io = ImGui::GetIO();
    auto first = [&](std::initializer_list<const char*> paths, float size) -> ImFont* {
        for (const char* p : paths) if (exists(p)) if (ImFont* f = io.Fonts->AddFontFromFileTTF(p, size)) return f;
        return io.Fonts->AddFontDefault();
    };
    fonts.text = first({"/System/Library/Fonts/SFNS.ttf", "/usr/share/fonts/truetype/inter/Inter-Regular.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"}, 13.0f);
    fonts.bold = first({"/System/Library/Fonts/Supplemental/Arial Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"}, 13.0f);
    fonts.num = first({"/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf"}, 22.0f);
    io.FontDefault = fonts.text;
}

void applyStyle() {
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = 10; s.FrameRounding = 6; s.GrabRounding = 6; s.PopupRounding = 8; s.ScrollbarRounding = 6; s.ScrollbarSize = 8;
    s.WindowPadding = {14, 12}; s.FramePadding = {10, 5}; s.ItemSpacing = {8, 7}; s.WindowBorderSize = 1; s.PopupBorderSize = 1;
    auto c = [&](ImGuiCol k, ImU32 v) { s.Colors[k] = ImGui::ColorConvertU32ToFloat4(v); };
    c(ImGuiCol_WindowBg, kPanel); c(ImGuiCol_PopupBg, rgb(0x1b1e23, 250)); c(ImGuiCol_Border, kEdge); c(ImGuiCol_Text, kInk); c(ImGuiCol_TextDisabled, kInk3);
    c(ImGuiCol_FrameBg, kFill); c(ImGuiCol_FrameBgHovered, kFillHi); c(ImGuiCol_FrameBgActive, kFillHi); c(ImGuiCol_Button, kFill); c(ImGuiCol_ButtonHovered, kFillHi); c(ImGuiCol_ButtonActive, rgb(0xffffff, 50));
    c(ImGuiCol_ScrollbarBg, 0); c(ImGuiCol_ScrollbarGrab, kFillHi); c(ImGuiCol_Header, kFill); c(ImGuiCol_HeaderHovered, kFillHi); c(ImGuiCol_TableBorderLight, kGrid); c(ImGuiCol_TableHeaderBg, 0); c(ImGuiCol_Separator, kGrid);
}

std::string strf(const char* fmt, ...) { char b[256]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a); return b; }

ImVec2 textSize(ImFont* f, float size, const char* s) { return f->CalcTextSizeA(size, FLT_MAX, 0, s); }
void text(ImDrawList* d, ImFont* f, float size, ImVec2 p, ImU32 c, const char* s, float al) {
    if (al > 0) p.x -= textSize(f, size, s).x * al;
    d->AddText(f, size, {std::floor(p.x), std::floor(p.y)}, c, s);
}

bool beginPanel(const char* id, ImVec2 pos, ImVec2 size, bool scroll) {
    ImGui::SetNextWindowPos(pos);
    ImGui::SetNextWindowSize(size);
    return ImGui::Begin(id, nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus | (scroll ? 0 : ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse));
}
void endPanel() { ImGui::End(); }

void heading(const char* s) { ImGui::Dummy({0, 3}); ImGui::PushFont(fonts.bold, 12.5f); ImGui::TextUnformatted(s); ImGui::PopFont(); }
void note(const char* s) { ImGui::PushStyleColor(ImGuiCol_Text, kInk3); ImGui::PushFont(fonts.text, 12.0f); ImGui::TextWrapped("%s", s); ImGui::PopFont(); ImGui::PopStyleColor(); }

bool toggle(const char* label, bool* v) {
    const float w = ImGui::GetContentRegionAvail().x, h = 22;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool hit = ImGui::InvisibleButton(label, {w, h});
    if (hit) *v = !*v;
    ImDrawList* d = ImGui::GetWindowDrawList();
    text(d, fonts.text, 13, {p.x, p.y + 3}, ImGui::IsItemHovered() ? kInk : kInk2, label);
    const float t = *v ? 1.0f : 0.0f, tw = 30, th = 16;
    const ImVec2 q{p.x + w - tw, p.y + 3};
    d->AddRectFilled(q, {q.x + tw, q.y + th}, *v ? kAccent : rgb(0xffffff, 38), th / 2);
    d->AddCircleFilled({q.x + th / 2 + t * (tw - th), q.y + th / 2}, th / 2 - 2, rgb(0xffffff));
    return hit;
}

bool slider(const char* label, double* v, double lo, double hi, const char* fmt, double reset, bool lg) {
    ImGui::PushID(label);
    const float w = ImGui::GetContentRegionAvail().x, h = 34;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("s", {w, h});
    const bool act = ImGui::IsItemActive(), hov = ImGui::IsItemHovered();
    bool ch = false;
    auto to = [&](double x) { return lg ? std::log(x / lo) / std::log(hi / lo) : (x - lo) / (hi - lo); };
    auto from = [&](double t) { return lg ? lo * std::pow(hi / lo, t) : lo + t * (hi - lo); };
    if (act && ImGui::IsMouseDown(0)) { const double t = std::clamp(double((ImGui::GetIO().MousePos.x - p.x - 6) / (w - 12)), 0.0, 1.0); *v = from(t); ch = true; }
    if (hov && ImGui::IsMouseDoubleClicked(0)) { *v = reset; ch = true; }
    ImDrawList* d = ImGui::GetWindowDrawList();
    text(d, fonts.text, 13, {p.x, p.y}, kInk2, label);
    text(d, fonts.text, 13, {p.x + w, p.y}, kInk, strf(fmt, *v).c_str(), 1);
    const float y = p.y + 25, x0 = p.x + 6, x1 = p.x + w - 6, x = x0 + (x1 - x0) * float(std::clamp(to(*v), 0.0, 1.0));
    d->AddLine({x0, y}, {x1, y}, rgb(0xffffff, 36), 3);
    const float xr = x0 + (x1 - x0) * float(std::clamp(to(reset), 0.0, 1.0));
    d->AddLine({xr, y - 5}, {xr, y + 5}, rgb(0xffffff, 60), 1);
    d->AddLine({x0, y}, {x, y}, rgb(0xffffff, 150), 3);
    d->AddCircleFilled({x, y}, act || hov ? 7.0f : 6.0f, act ? kAccent : rgb(0xf2f3f5));
    ImGui::PopID();
    return ch;
}

bool segmented(const char* id, const std::vector<const char*>& it, int* v, float width) {
    ImGui::PushID(id);
    const float w = width > 0 ? width : ImGui::GetContentRegionAvail().x, h = 26;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* d = ImGui::GetWindowDrawList();
    d->AddRectFilled(p, {p.x + w, p.y + h}, kFill, 7);
    float total = 0; std::vector<float> ws;
    for (const char* s : it) { ws.push_back(textSize(fonts.text, 12.5f, s).x + 14); total += ws.back(); }
    const float k = (w - 4) / total, size = k < 1 ? std::max(10.0f, 12.5f * (k * total - 5 * float(it.size())) / (total - 14 * float(it.size()))) : 12.5f;     // shrink before labels touch
    float x = p.x + 2; bool ch = false;
    for (size_t i = 0; i < it.size(); ++i) {
        const float q = ws[i] * k;
        ImGui::SetCursorScreenPos({x, p.y});
        ImGui::PushID(int(i));
        if (ImGui::InvisibleButton("b", {q, h})) { ch = *v != int(i); *v = int(i); }
        const bool on = *v == int(i), hv = ImGui::IsItemHovered();
        ImGui::PopID();
        if (on) d->AddRectFilled({x, p.y + 2}, {x + q, p.y + h - 2}, rgb(0xffffff, 48), 6);
        text(d, fonts.text, std::min(size, 12.5f), {x + q / 2, p.y + 6 + 0.5f * (12.5f - std::min(size, 12.5f))}, on || hv ? kInk : kInk2, it[i], 0.5f);
        x += q;
    }
    ImGui::SetCursorScreenPos({p.x, p.y});
    ImGui::Dummy({w, h});
    ImGui::PopID();
    return ch;
}

bool button(const char* label, ImVec2 size, bool primary) {
    if (primary) { ImGui::PushStyleColor(ImGuiCol_Button, kAccent); ImGui::PushStyleColor(ImGuiCol_ButtonHovered, rgb(0xff8450)); ImGui::PushStyleColor(ImGuiCol_ButtonActive, rgb(0xe45518)); ImGui::PushStyleColor(ImGuiCol_Text, rgb(0x140a05)); }
    const bool r = ImGui::Button(label, size);
    if (primary) ImGui::PopStyleColor(4);
    return r;
}

void row(const char* label, const char* fmt, ...) {
    char b[160]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x;
    ImDrawList* d = ImGui::GetWindowDrawList();
    text(d, fonts.text, 13, p, kInk2, label);
    text(d, fonts.text, 13, {p.x + w, p.y}, kInk, b, 1);
    ImGui::Dummy({w, 13});
}

void meterRow(const char* label, double v, double lo, double hi, double warn, double bad, const char* fmt) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x, t = float(std::clamp((v - lo) / (hi - lo), 0.0, 1.0));
    ImDrawList* d = ImGui::GetWindowDrawList();
    const bool rising = bad > warn;
    const int lev = rising ? (v > bad ? 2 : v > warn ? 1 : 0) : (v < bad ? 2 : v < warn ? 1 : 0);
    text(d, fonts.text, 13, p, kInk2, label);
    const std::string s = strf(fmt, v) + (lev == 2 ? "  critical" : lev == 1 ? "  high" : "");
    text(d, fonts.text, 13, {p.x + w, p.y}, kInk, s.c_str(), 1);
    const ImU32 c = lev == 2 ? kBad : lev == 1 ? kWarn : rgb(0xffffff, 150);
    d->AddRectFilled({p.x, p.y + 17}, {p.x + w, p.y + 20}, rgb(0xffffff, 26), 2);
    d->AddRectFilled({p.x, p.y + 17}, {p.x + std::max(3.0f, w * t), p.y + 20}, c, 2);
    ImGui::Dummy({w, 20});
}

// ---- Plot ---------------------------------------------------------------------------------------------------
static double niceStep(double span, int n) {
    const double raw = span / n, e = std::pow(10, std::floor(std::log10(raw))), f = raw / e;
    return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * e;
}
static std::string tick(double v, double step) {
    if (std::fabs(v) < 1e-9 * step + 1e-12) return "0";
    const int dec = step >= 0.999 ? 0 : step >= 0.0999 ? 1 : 2;
    if (!dec && std::fabs(v) >= 1000) { const int k = int(std::lround(v)); return strf("%d,%03d", k / 1000, std::abs(k) % 1000); }
    return strf("%.*f", dec, v);
}

Plot::Plot(const char* id, const char* title, const char* yUnit, float h, double x0, double x1, double y0, double y1, const char* xLabel, bool lx, bool ly) : d_(ImGui::GetWindowDrawList()), x0_(x0), x1_(x1), y0_(y0), y1_(y1), lx_(lx), ly_(ly) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x;
    ImGui::InvisibleButton(id, {w, h});
    text(d_, fonts.bold, 12.5f, p, kInk, title);
    text(d_, fonts.text, 11.5f, {p.x + textSize(fonts.bold, 12.5f, title).x + 7, p.y + 1}, kInk3, yUnit);
    legendX_ = p.x + w;
    a_ = {p.x + 38, p.y + 22}; b_ = {p.x + w - 6, p.y + h - (xLabel && *xLabel ? 32.0f : 18.0f)};
    auto ticks = [](double lo, double hi, bool lg, int n) { std::vector<double> t; if (lg) { for (double e = std::pow(10, std::floor(std::log10(lo))); e <= hi * 1.001; e *= 10) for (double m : {1.0, 2.0, 5.0}) if (e * m >= lo * 0.999 && e * m <= hi * 1.001) t.push_back(e * m); } else { const double s = niceStep(hi - lo, n); for (double v = std::ceil(lo / s - 1e-6) * s; v <= hi + 1e-9 * s; v += s) t.push_back(v); } return t; };
    const int ny = std::max(2, int((b_.y - a_.y) / 30)), nx = std::max(2, int((b_.x - a_.x) / 58));
    const double sy = niceStep(y1 - y0, ny), sx = niceStep(x1 - x0, nx);
    for (double v : ticks(y0, y1, ly, ny)) { const float y = map(x0, v).y; d_->AddLine({a_.x, y}, {b_.x, y}, kGrid, 1); text(d_, fonts.text, 11, {a_.x - 6, y - 7}, kInk3, tick(v, ly ? v : sy).c_str(), 1); }
    for (double v : ticks(x0, x1, lx, nx)) { const float x = map(v, y0).x; const std::string t = tick(v, lx ? v : sx); const float half = 0.5f * textSize(fonts.text, 11, t.c_str()).x; text(d_, fonts.text, 11, {std::min(x, b_.x + 5 - half), b_.y + 3}, kInk3, t.c_str(), x < a_.x + 4 ? 0.0f : 0.5f); }
    if (xLabel && *xLabel) text(d_, fonts.text, 11, {b_.x, b_.y + 16}, kInk3, xLabel, 1);
    const ImVec2 m = ImGui::GetIO().MousePos;
    hov_ = ImGui::IsItemHovered() && m.x >= a_.x && m.x <= b_.x && m.y >= a_.y - 4 && m.y <= b_.y + 4;
    if (hov_) { const double t = (m.x - a_.x) / (b_.x - a_.x); hx_ = lx ? x0 * std::pow(x1 / x0, t) : x0 + t * (x1 - x0); }
}
Plot::~Plot() {}
ImVec2 Plot::map(double x, double y) const {
    const double u = lx_ ? std::log(std::max(x, 1e-12) / x0_) / std::log(x1_ / x0_) : (x - x0_) / (x1_ - x0_), v = ly_ ? std::log(std::max(y, 1e-12) / y0_) / std::log(y1_ / y0_) : (y - y0_) / (y1_ - y0_);
    return {a_.x + float(u) * (b_.x - a_.x), b_.y - float(v) * (b_.y - a_.y)};
}
void Plot::line(const std::vector<ImVec2>& pts, ImU32 c, float w, bool fill) {
    if (pts.size() < 2) return;
    std::vector<ImVec2> q; q.reserve(pts.size());
    for (const ImVec2& p : pts) q.push_back(map(p.x, p.y));
    d_->PushClipRect({a_.x, a_.y - 1}, {b_.x, b_.y + 1}, true);
    if (fill) {            // no edge smoothing here: neighbouring strips would show as seams
        const ImDrawListFlags keep = d_->Flags;
        d_->Flags &= ~ImDrawListFlags_AntiAliasedFill;
        for (size_t k = 0; k + 1 < q.size(); ++k) if (q[k + 1].x > q[k].x) d_->AddQuadFilled(q[k], q[k + 1], {q[k + 1].x, b_.y}, {q[k].x, b_.y}, (c & 0x00ffffff) | (30u << 24));
        d_->Flags = keep;
    }
    d_->AddPolyline(q.data(), int(q.size()), c, 0, w);
    d_->PopClipRect();
}
void Plot::band(double a, double b, ImU32 c, const char* label) {
    const float xa = std::clamp(map(a, y0_).x, a_.x, b_.x), xb = std::clamp(map(b, y0_).x, a_.x, b_.x);
    if (xb <= xa) return;
    d_->AddRectFilled({xa, a_.y}, {xb, b_.y}, c);
    if (label && textSize(fonts.text, 11, label).x < xb - xa) text(d_, fonts.text, 11, {0.5f * (xa + xb), a_.y + 2}, kInk2, label, 0.5f);
}
void Plot::mark(double x, double y, const char* label, float al) {
    const ImVec2 p = map(x, y);
    d_->AddCircleFilled(p, 6, kPanel); d_->AddCircle(p, 5, kInk, 0, 1.6f);
    if (label) text(d_, fonts.text, 11.5f, {p.x + (al > 0.5f ? 4.0f : -4.0f), p.y - 23}, kInk2, label, al);       // above the marker, clear of the curve
}
void Plot::vline(double x, const char* label) {
    const float px = map(x, y0_).x;
    if (px < a_.x || px > b_.x) return;
    for (float y = a_.y; y < b_.y; y += 10) d_->AddLine({px, y}, {px, std::min(y + 6, b_.y)}, kInk3, 1.2f);
    if (label) text(d_, fonts.text, 11, {px + 4, a_.y}, kInk2, label);
}
void Plot::hline(double y, const char* label) {
    const float py = map(x0_, y).y;
    if (py < a_.y || py > b_.y) return;
    for (float x = a_.x; x < b_.x; x += 10) d_->AddLine({x, py}, {std::min(x + 6, b_.x), py}, kInk2, 1.5f);
    if (label) text(d_, fonts.text, 11, {b_.x, py - 14}, kInk2, label, 1);
}
void Plot::legend(const std::vector<std::pair<const char*, ImU32>>& items) {
    float x = legendX_;
    for (auto it = items.rbegin(); it != items.rend(); ++it) {
        const float w = textSize(fonts.text, 11.5f, it->first).x;
        text(d_, fonts.text, 11.5f, {x - w, a_.y - 21}, kInk2, it->first);
        d_->AddLine({x - w - 18, a_.y - 14}, {x - w - 5, a_.y - 14}, it->second, 2.5f);
        x -= w + 28;
    }
}
void Plot::readout(const std::vector<std::pair<ImU32, std::string>>& rows, const char* head) {
    if (!hov_) return;
    const float px = map(hx_, y0_).x;
    d_->AddLine({px, a_.y}, {px, b_.y}, rgb(0xffffff, 90), 1);
    float w = textSize(fonts.text, 11.5f, head).x;
    for (auto& r : rows) w = std::max(w, textSize(fonts.text, 11.5f, r.second.c_str()).x + 14);
    const float h = 20 + 15 * float(rows.size());
    ImVec2 p{px + 10, a_.y + 4};
    if (p.x + w + 16 > b_.x) p.x = px - w - 26;
    d_->AddRectFilled(p, {p.x + w + 16, p.y + h}, rgb(0x22262c, 248), 6);
    d_->AddRect(p, {p.x + w + 16, p.y + h}, kEdge, 6);
    text(d_, fonts.text, 11.5f, {p.x + 8, p.y + 4}, kInk2, head);
    for (size_t k = 0; k < rows.size(); ++k) { const float y = p.y + 19 + 15 * float(k); d_->AddRectFilled({p.x + 8, y + 4}, {p.x + 15, y + 11}, rows[k].first, 2); text(d_, fonts.text, 11.5f, {p.x + 21, y}, kInk, rows[k].second.c_str()); }
}

void shareBar(const char* id, const std::vector<Share>& s, const char* unit) {
    double total = 0; for (auto& q : s) total += std::max(0.0, q.v);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x, h = 28;
    ImGui::InvisibleButton(id, {w, h});
    ImDrawList* d = ImGui::GetWindowDrawList();
    if (total <= 0) { d->AddRectFilled(p, {p.x + w, p.y + h}, kFill, 4); text(d, fonts.text, 12, {p.x + w / 2, p.y + 7}, kInk3, "No fuel burning", 0.5f); }
    float x = p.x; const ImVec2 m = ImGui::GetIO().MousePos;
    if (total > 0) for (auto& q : s) {
        const float ww = float(std::max(0.0, q.v) / total) * w;
        if (ww < 1) continue;
        d->AddRectFilled({x, p.y}, {x + std::max(1.0f, ww - 2), p.y + h}, q.c, 4);
        const std::string t = strf("%.0f%%", 100 * q.v / total);
        if (textSize(fonts.bold, 12, t.c_str()).x + 14 < ww) text(d, fonts.bold, 12, {x + 7, p.y + 7}, rgb(0xffffff), t.c_str());
        if (ImGui::IsItemHovered() && m.x >= x && m.x < x + ww) ImGui::SetTooltip("%s: %.0f %s (%.1f%%)", q.name, q.v, unit, 100 * q.v / total);
        x += ww;
    }
    ImGui::Dummy({0, 1});
    float lx = p.x, ly = ImGui::GetCursorScreenPos().y;
    for (auto& q : s) {
        const float tw = textSize(fonts.text, 12, q.name).x + 26;
        if (lx + tw > p.x + w) { lx = p.x; ly += 17; }
        d->AddRectFilled({lx, ly + 3}, {lx + 9, ly + 12}, q.c, 2);
        text(d, fonts.text, 12, {lx + 14, ly}, kInk2, q.name);
        lx += tw;
    }
    ImGui::Dummy({w, ly + 17 - ImGui::GetCursorScreenPos().y});
}

}  // namespace ui
