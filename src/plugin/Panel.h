#pragma once

#include "XPLMDisplay.h"

#include <functional>
#include <string>

namespace sgs {

enum class PanelTone {
    Neutral,
    Active,
    Busy,
    Warning,
};

struct PanelData {
    std::string title = "SGS";
    std::string configName = "No SGS scenery";
    std::string serviceLabel;
    std::string state = "Inactive";
    std::string detail;
    std::string message;
    PanelTone tone = PanelTone::Neutral;
    bool canCall = false;
    bool canCancel = false;
    bool available = false;
};

class Panel {
public:
    using Action = std::function<void()>;

    Panel() = default;
    ~Panel();

    Panel(const Panel&) = delete;
    Panel& operator=(const Panel&) = delete;

    bool create(const std::string& title);
    void destroy();

    void setData(const PanelData& data) { data_ = data; }
    const PanelData& data() const { return data_; }

    void setActions(Action call, Action cancel, Action reload);

    void show();
    void hide();
    void toggle();
    bool isVisible() const;

private:
    static void drawCallback(XPLMWindowID window, void* refcon);
    static int mouseCallback(XPLMWindowID window, int x, int y, XPLMMouseStatus status,
                             void* refcon);
    static int rightClickCallback(XPLMWindowID window, int x, int y,
                                  XPLMMouseStatus status, void* refcon);
    static void keyCallback(XPLMWindowID window, char key, XPLMKeyFlags flags,
                            char virtualKey, void* refcon, int losingFocus);
    static XPLMCursorStatus cursorCallback(XPLMWindowID window, int x, int y, void* refcon);
    static int wheelCallback(XPLMWindowID window, int x, int y, int wheel, int clicks,
                             void* refcon);

    void draw();
    int handleMouse(int x, int y, XPLMMouseStatus status, bool leftButton);
    int hitTest(int localX, int localY) const;
    void trigger(int button);

    XPLMWindowID window_ = nullptr;
    PanelData data_;
    Action callAction_;
    Action cancelAction_;
    Action reloadAction_;
    int pressedButton_ = 0;
};

} // namespace sgs
