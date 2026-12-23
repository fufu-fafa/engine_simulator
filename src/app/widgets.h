#pragma once
#include <functional>
#include <string>
#include <vector>
#include "../../third_party/imgui/imgui.h"

namespace ui {

// One dark theme, used everywhere. Data colours are the first five slots of a palette checked for colour-blind
// separation against this panel surface; text never wears a data colour.
constexpr ImU32 rgb(unsigned hex, unsigned a = 255) { return IM_COL32((hex >> 16) & 255, (hex >> 8) & 255, hex & 255, a); }
constexpr ImU32 kPanel = rgb(0x15171b, 236), kEdge = rgb(0xffffff, 20), kInk = rgb(0xe9eaec), kInk2 = rgb(0xa3a8b0), kInk3 = rgb(0x737982), kGrid = rgb(0xffffff, 18), kFill = rgb(0xffffff, 14), kFillHi = rgb(0xffffff, 34),
                kAccent = rgb(0xff6a2b), kBlue = rgb(0x338ced), kOrange = rgb(0xe76624), kAqua = rgb(0x00a888), kYellow = rgb(0xd28e05), kMagenta = rgb(0xe24d8b), kGood = rgb(0x0aac23), kWarn = rgb(0xfbb315), kBad = rgb(0xdc3c3d);

struct Fonts { ImFont *text = nullptr, *bold = nullptr, *num = nullptr; };
extern Fonts fonts;
void loadFonts();
void applyStyle();

ImVec2 textSize(ImFont* f, float size, const char* s);
void text(ImDrawList* d, ImFont* f, float size, ImVec2 p, ImU32 c, const char* s, float align = 0);    // align: 0 left, 0.5 centre, 1 right

bool beginPanel(const char* id, ImVec2 pos, ImVec2 size, bool scroll = false);
void endPanel();
void heading(const char* s);
void note(const char* s);
bool toggle(const char* label, bool* v);
bool slider(const char* label, double* v, double lo, double hi, const char* fmt, double reset, bool log = false);
bool segmented(const char* id, const std::vector<const char*>& items, int* v, float width = 0);
bool button(const char* label, ImVec2 size = {0, 0}, bool primary = false);
void row(const char* label, const char* fmt, ...) IM_FMTARGS(2);          // label left, value right
void meterRow(const char* label, double v, double lo, double hi, double warn, double bad, const char* fmt);

// Line chart: hairline grid, labelled ticks, crosshair with a readout.
class Plot {
public:
    Plot(const char* id, const char* title, const char* yUnit, float height, double x0, double x1, double y0, double y1, const char* xLabel, bool logX = false, bool logY = false);
    ~Plot();
    void line(const std::vector<ImVec2>& pts, ImU32 c, float w = 2.0f, bool fill = false);
    void band(double a, double b, ImU32 c, const char* label);              // shaded x interval, named at the top
    void mark(double x, double y, const char* label, float align = 0);        // hollow reference marker
    void vline(double x, const char* label);
    void hline(double y, const char* label);
    void legend(const std::vector<std::pair<const char*, ImU32>>& items);
    bool hovered() const { return hov_; }
    double hoverX() const { return hx_; }
    void readout(const std::vector<std::pair<ImU32, std::string>>& rows, const char* head);
    ImVec2 map(double x, double y) const;

private:
    ImDrawList* d_;
    ImVec2 a_, b_;
    double x0_, x1_, y0_, y1_, hx_ = 0;
    bool hov_ = false, lx_, ly_;
    float legendX_ = 0;
};

// One whole split into named shares.
struct Share { const char* name; double v; ImU32 c; };
void shareBar(const char* id, const std::vector<Share>& s, const char* unit);

std::string strf(const char* fmt, ...) IM_FMTARGS(1);

}  // namespace ui
