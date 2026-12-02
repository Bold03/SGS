#include "XPLMPlugin.h"

#include "plugin/SGSPlugin.h"

#include <cstdio>
#include <memory>

namespace {

std::unique_ptr<sgs::SGSPlugin> gPlugin;

void copyString(char* destination, const char* source) {
    if (!destination) {
        return;
    }
    std::snprintf(destination, 256, "%s", source);
}

} // namespace

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc) {
    copyString(outName, "SGS - Scenery Ground Service");
    copyString(outSig, "com.boldstudio31.sgs");
    copyString(outDesc, "Callable scenery ground-service vehicles for X-Plane 11/12");

    gPlugin = std::make_unique<sgs::SGSPlugin>();
    if (!gPlugin->start()) {
        gPlugin.reset();
        return 0;
    }
    return 1;
}

PLUGIN_API int XPluginEnable(void) {
    return gPlugin && gPlugin->enable() ? 1 : 0;
}

PLUGIN_API void XPluginDisable(void) {
    if (gPlugin) {
        gPlugin->disable();
    }
}

PLUGIN_API void XPluginStop(void) {
    if (gPlugin) {
        gPlugin->stop();
        gPlugin.reset();
    }
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID inFrom, int inMessage, void* inParam) {
    (void)inFrom;
    (void)inParam;
    if (gPlugin) {
        gPlugin->onPluginMessage(inMessage);
    }
}
