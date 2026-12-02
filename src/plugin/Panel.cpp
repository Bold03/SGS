#include "plugin/Panel.h"

#include "XPLMGraphics.h"

#include <algorithm>
#include <cstring>

namespace sgs {

namespace {

constexpr int kWidth = 500;
constexpr int kHeight = 340;
constexpr int kButtonHeight = 34;
constexpr int kButtonBottom = 22;
constexpr int kMargin = 20;
constexpr int kGap = 12;

struct Rect {
    int left;
    int top;
    int right;
    int bottom;
};

Rect callButton(int width) {
    const int buttonWidth = (width - 2 * kMargin - 2 * kGap) / 3;
    return Rect{kMargin, kButtonBottom + kButtonHeight, kMargin + buttonWidth,
                kButtonBottom};
}

Rect cancelButton(int width) {
    const int buttonWidth = (width - 2 * kMargin - 2 * kGap) / 3;
    const int left = kMargin + buttonWidth + kGap;
    return Rect{left, kButtonBottom + kButtonHeight, left + buttonWidth, kButtonBottom};
}

Rect reloadButton(int width) {
    const int buttonWidth = (width - 2 * kMargin - 2 * kGap) / 3;
    const int left = kMargin + 2 * (buttonWidth + kGap);
    return Rect{left, kButtonBottom + kButtonHeight, left + buttonWidth, kButtonBottom};
}

bool inside(const Rect& rect, int x, int y) {
    return x >= rect.left && x < rect.right && y >= rect.bottom && y < rect.top;
}

float* toneColor(PanelTone tone) {
    static float neutral[] = {0.90f, 0.92f, 0.96f};
    static float active[] = {0.42f, 0.95f, 0.55f};
    static float busy[] = {1.00f, 0.78f, 0.30f};
    static float warning[] = {1.00f, 0.44f, 0.44f};
    switch (tone) {
    case PanelTone::Active:
        return active;
    case PanelTone::Busy:
        return busy;
    case PanelTone::Warning:
        return warning;
    case PanelTone::Neutral:
    default:
        return neutral;
    }
}

float* dimColor() {
    static float dim[] = {0.64f, 0.68f, 0.74f};
    return dim;
}

float* whiteColor() {
    static float white[] = {0.96f, 0.97f, 1.00f};
    return white;
}

float* disabledColor() {
    static float disabled[] = {0.40f, 0.42f, 0.46f};
    return disabled;
}

float* pressedColor() {
    static float pressed[] = {1.00f, 0.84f, 0.40f};
    return pressed;
}

void drawText(float* color, int x, int y, const std::string& text,
              XPLMFontID font = xplmFont_Proportional, int* wrapWidth = nullptr) {
    if (text.empty()) {
        return;
    }
    XPLMDrawString(color, x, y, text.c_str(), wrapWidth, font);
}

void drawButton(const Rect& rect, const char* label, bool enabled, bool pressed,
                bool primary) {
    XPLMDrawTranslucentDarkBox(rect.left, rect.top, rect.right, rect.bottom);

    float* color = enabled ? (pressed ? pressedColor() : (primary ? toneColor(PanelTone::Active)
                                                                 : whiteColor()))
                           : disabledColor();

    int charWidth = 0;
    int charHeight = 0;
    XPLMGetFontDimensions(xplmFont_Proportional, &charWidth, &charHeight, nullptr);
    (void)charWidth;

    const int textWidth =
        static_cast<int>(XPLMMeasureString(xplmFont_Proportional, label,
                                           static_cast<int>(std::strlen(label))));
    const int x = rect.left + ((rect.right - rect.left) - textWidth) / 2;
    const int y = rect.bottom + ((rect.top - rect.bottom) - charHeight) / 2 + 1;
    drawText(color, x, y, label);
}

} // namespace

Panel::~Panel() {
    destroy();
}

bool Panel::create(const std::string& title) {
    if (window_) {
        return true;
    }

    int screenLeft = 0;
    int screenTop = 0;
    int screenRight = 0;
    int screenBottom = 0;
    XPLMGetScreenBoundsGlobal(&screenLeft, &screenTop, &screenRight, &screenBottom);

    const int left = screenRight - kWidth - 80;
    const int top = screenTop - 80;

    XPLMCreateWindow_t params{};
    params.structSize = sizeof(params);
    params.left = left;
    params.top = top;
    params.right = left + kWidth;
    params.bottom = top - kHeight;
    params.visible = 1;
    params.drawWindowFunc = &Panel::drawCallback;
    params.handleMouseClickFunc = &Panel::mouseCallback;
    params.handleKeyFunc = &Panel::keyCallback;
    params.handleCursorFunc = &Panel::cursorCallback;
    params.handleMouseWheelFunc = &Panel::wheelCallback;
    params.refcon = this;
    params.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;
    params.layer = xplm_WindowLayerFloatingWindows;
    params.handleRightClickFunc = &Panel::rightClickCallback;

    window_ = XPLMCreateWindowEx(&params);
    if (!window_) {
        return false;
    }

    XPLMSetWindowTitle(window_, title.c_str());
    XPLMSetWindowPositioningMode(window_, xplm_WindowPositionFree, -1);
    XPLMSetWindowResizingLimits(window_, kWidth, kHeight, kWidth, kHeight);
    return true;
}

void Panel::destroy() {
    if (window_) {
        XPLMDestroyWindow(window_);
        window_ = nullptr;
    }
}

void Panel::setActions(Action call, Action cancel, Action reload) {
    callAction_ = std::move(call);
    cancelAction_ = std::move(cancel);
    reloadAction_ = std::move(reload);
}

void Panel::show() {
    if (window_) {
        XPLMSetWindowIsVisible(window_, 1);
    }
}

void Panel::hide() {
    if (window_) {
        XPLMSetWindowIsVisible(window_, 0);
    }
}

void Panel::toggle() {
    if (!window_) {
        return;
    }
    XPLMSetWindowIsVisible(window_, XPLMGetWindowIsVisible(window_) ? 0 : 1);
}

bool Panel::isVisible() const {
    return window_ && XPLMGetWindowIsVisible(window_) != 0;
}

void Panel::drawCallback(XPLMWindowID window, void* refcon) {
    (void)window;
    if (auto* panel = static_cast<Panel*>(refcon)) {
        panel->draw();
    }
}

int Panel::mouseCallback(XPLMWindowID window, int x, int y, XPLMMouseStatus status,
                         void* refcon) {
    (void)window;
    if (auto* panel = static_cast<Panel*>(refcon)) {
        return panel->handleMouse(x, y, status, true);
    }
    return 0;
}

int Panel::rightClickCallback(XPLMWindowID window, int x, int y, XPLMMouseStatus status,
                              void* refcon) {
    (void)window;
    (void)x;
    (void)y;
    (void)status;
    (void)refcon;
    return 1; // consume right clicks inside our window
}

void Panel::keyCallback(XPLMWindowID window, char key, XPLMKeyFlags flags, char virtualKey,
                        void* refcon, int losingFocus) {
    (void)window;
    (void)key;
    (void)flags;
    (void)virtualKey;
    (void)refcon;
    (void)losingFocus;
}

XPLMCursorStatus Panel::cursorCallback(XPLMWindowID window, int x, int y, void* refcon) {
    (void)window;
    (void)x;
    (void)y;
    (void)refcon;
    return xplm_CursorDefault;
}

int Panel::wheelCallback(XPLMWindowID window, int x, int y, int wheel, int clicks,
                         void* refcon) {
    (void)window;
    (void)x;
    (void)y;
    (void)wheel;
    (void)clicks;
    (void)refcon;
    return 1;
}

void Panel::draw() {
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
    XPLMGetWindowGeometry(window_, &left, &top, &right, &bottom);

    const int width = std::max(1, right - left);
    const int height = std::max(1, top - bottom);

    // Modern X-Plane windows draw in global desktop coordinates. Everything is
    // laid out relative to the window origin and then translated.
    const int x0 = left;
    const int y0 = bottom;

    XPLMSetGraphicsState(0, 0, 0, 0, 1, 0, 0);
    XPLMDrawTranslucentDarkBox(x0, y0 + height, x0 + width, y0);

    drawText(whiteColor(), x0 + kMargin, y0 + height - 32, data_.title);
    drawText(dimColor(), x0 + kMargin, y0 + height - 54, data_.configName);

    XPLMDrawTranslucentDarkBox(x0 + kMargin, y0 + height - 74, x0 + width - kMargin,
                               y0 + height - 72);

    drawText(toneColor(data_.tone), x0 + kMargin, y0 + height - 108, data_.state);
    drawText(whiteColor(), x0 + kMargin, y0 + height - 132, data_.detail);
    drawText(dimColor(), x0 + kMargin, y0 + height - 156, data_.serviceLabel);

    int wrap = width - 2 * kMargin;
    drawText(dimColor(), x0 + kMargin, y0 + 78, data_.message, xplmFont_Proportional,
             &wrap);

    const auto offset = [x0, y0](const Rect& rect) {
        return Rect{rect.left + x0, rect.top + y0, rect.right + x0, rect.bottom + y0};
    };

    const Rect call = offset(callButton(width));
    const Rect cancel = offset(cancelButton(width));
    const Rect reload = offset(reloadButton(width));

    drawButton(call, "CALL", data_.canCall, pressedButton_ == 1, true);
    drawButton(cancel, "CANCEL", data_.canCancel, pressedButton_ == 2, false);
    drawButton(reload, "RELOAD", true, pressedButton_ == 3, false);
}

int Panel::handleMouse(int x, int y, XPLMMouseStatus status, bool leftButton) {
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
    XPLMGetWindowGeometry(window_, &left, &top, &right, &bottom);

    const int localX = x - left;
    const int localY = y - bottom;
    const int width = right - left;

    if (localX < 0 || localY < 0 || localX >= width || localY >= top - bottom) {
        return 0;
    }

    if (!leftButton) {
        return 1;
    }

    if (status == xplm_MouseDown) {
        pressedButton_ = hitTest(localX, localY);
        return 1;
    }

    if (status == xplm_MouseDrag) {
        return 1;
    }

    if (status == xplm_MouseUp) {
        const int hit = hitTest(localX, localY);
        const int pressed = pressedButton_;
        pressedButton_ = 0;
        if (pressed != 0 && pressed == hit) {
            trigger(pressed);
        }
        return 1;
    }

    return 1;
}

int Panel::hitTest(int localX, int localY) const {
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
    XPLMGetWindowGeometry(window_, &left, &top, &right, &bottom);
    const int width = right - left;

    if (inside(callButton(width), localX, localY)) {
        return 1;
    }
    if (inside(cancelButton(width), localX, localY)) {
        return 2;
    }
    if (inside(reloadButton(width), localX, localY)) {
        return 3;
    }
    return 0;
}

void Panel::trigger(int button) {
    if (button == 1 && data_.canCall && callAction_) {
        callAction_();
    } else if (button == 2 && data_.canCancel && cancelAction_) {
        cancelAction_();
    } else if (button == 3 && reloadAction_) {
        reloadAction_();
    }
}

} // namespace sgs
