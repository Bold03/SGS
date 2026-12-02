#pragma once

#include "core/Config.h"
#include "plugin/Panel.h"
#include "plugin/Vehicle.h"

#include "XPLMDataAccess.h"
#include "XPLMMenus.h"
#include "XPLMScenery.h"

#include <memory>
#include <string>
#include <vector>

namespace sgs {

struct ServiceRuntime {
    ServiceConfig config;
    std::vector<std::unique_ptr<Vehicle>> vehicles;
};

class SGSPlugin {
public:
    SGSPlugin() = default;
    ~SGSPlugin();

    bool start();
    bool enable();
    void disable();
    void stop();

    float flightLoop(float dt);
    void onPluginMessage(int message);

private:
    static float flightLoopCallback(float sinceLastCall, float sinceLastLoop, int counter,
                                    void* refcon);
    static void menuHandler(void* menuRef, void* itemRef);

    void createMenu();
    void handleMenu(int item);
    void reloadConfigs();
    void selectConfig(double lat, double lon, bool force);
    void rebuildRuntimes();
    void destroyRuntimes();
    void callService();
    void cancelService();
    void updatePanel();
    void updateMenu();

    std::string resolveModelPath(const ServiceConfig& service,
                                 const SceneryConfig& scenery) const;

    const TrafficRoute* findLane(const SceneryConfig& scenery,
                                 const ServiceConfig& service,
                                 const std::string& specific) const;

    std::string pluginRoot_;
    std::string systemPath_;
    std::string pluginFilePath_;

    std::vector<SceneryConfig> configs_;
    int activeConfig_ = -1;
    std::vector<ServiceRuntime> runtimes_;

    XPLMProbeRef probe_ = nullptr;
    XPLMDataRef latitudeRef_ = nullptr;
    XPLMDataRef longitudeRef_ = nullptr;
    XPLMDataRef elevationRef_ = nullptr;
    XPLMDataRef headingRef_ = nullptr;

    Panel panel_;
    XPLMMenuID menu_ = nullptr;

    bool enabled_ = false;
    bool stopped_ = false;
    bool panelWasVisible_ = true;
    float selectTimer_ = 0.0f;
    float panelTimer_ = 0.0f;
    std::string lastMessage_;
};

} // namespace sgs
