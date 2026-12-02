#include "plugin/SGSPlugin.h"

#include "core/Geo.h"
#include "core/Maneuver.h"
#include "core/Traffic.h"
#include "plugin/Logger.h"

#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <sstream>

#ifndef SGS_VERSION
#define SGS_VERSION "dev"
#endif

namespace fs = std::filesystem;

namespace sgs {

namespace {

std::string findPluginRoot(const std::string& pluginFilePath) {
    std::error_code ec;
    const fs::path file = fs::u8path(pluginFilePath);
    fs::path directory = file.parent_path();

    fs::path candidate = directory;
    for (int i = 0; i < 4; ++i) {
        if (fs::is_directory(candidate / "assets", ec) ||
            fs::is_directory(candidate / "configs", ec)) {
            return candidate.u8string();
        }
        if (!candidate.has_parent_path()) {
            break;
        }
        candidate = candidate.parent_path();
    }
    return directory.u8string();
}

std::string formatDuration(double seconds) {
    if (seconds <= 0.0) {
        return "--:--";
    }
    const int total = static_cast<int>(std::ceil(seconds));
    const int hours = total / 3600;
    const int minutes = (total % 3600) / 60;
    const int secs = total % 60;

    std::ostringstream out;
    if (hours > 0) {
        out << hours << ':' << std::setw(2) << std::setfill('0') << minutes << ':'
            << std::setw(2) << secs;
    } else {
        out << std::setw(2) << std::setfill('0') << minutes << ':' << std::setw(2) << secs;
    }
    return out.str();
}

std::string serviceSummary(const SceneryConfig& config) {
    std::size_t enabled = 0;
    for (const auto& service : config.services) {
        if (service.enabled) {
            ++enabled;
        }
    }
    return std::to_string(enabled) + " service" + (enabled == 1 ? "" : "s");
}

} // namespace

SGSPlugin::~SGSPlugin() {
    stop();
}

bool SGSPlugin::start() {
    char systemPath[1024] = {};
    XPLMGetSystemPath(systemPath);
    systemPath_ = systemPath;

    char pluginName[512] = {};
    char pluginPath[1024] = {};
    char pluginSignature[512] = {};
    XPLMGetPluginInfo(XPLMGetMyID(), pluginName, pluginPath, pluginSignature, nullptr);
    pluginFilePath_ = pluginPath;
    pluginRoot_ = findPluginRoot(pluginFilePath_);

    logInit(pluginRoot_);

    int xplaneVersion = 0;
    int xplmVersion = 0;
    XPLMHostApplicationID host = xplm_Host_Unknown;
    XPLMGetVersions(&xplaneVersion, &xplmVersion, &host);

    logInfo(std::string("SGS ") + SGS_VERSION + " starting");
    logInfo("Plugin root: " + pluginRoot_);
    logInfo("X-System: " + systemPath_);
    logInfo("X-Plane version " + std::to_string(xplaneVersion) + ", XPLM " +
            std::to_string(xplmVersion));

    latitudeRef_ = XPLMFindDataRef("sim/flightmodel/position/latitude");
    longitudeRef_ = XPLMFindDataRef("sim/flightmodel/position/longitude");
    elevationRef_ = XPLMFindDataRef("sim/flightmodel/position/elevation");
    headingRef_ = XPLMFindDataRef("sim/flightmodel/position/true_psi");

    if (!latitudeRef_ || !longitudeRef_) {
        logError("Could not find aircraft position datarefs");
    }

    probe_ = XPLMCreateProbe(xplm_ProbeY);
    if (!probe_) {
        logWarn("Could not create terrain probe; vehicles will use aircraft elevation");
    }

    createMenu();

    if (!panel_.create("SGS - Scenery Ground Service")) {
        logError("Could not create the SGS panel window");
    } else {
        panel_.setActions([this]() { callService(); }, [this]() { cancelService(); },
                          [this]() { reloadConfigs(); });
    }

    reloadConfigs();
    updatePanel();
    return true;
}

bool SGSPlugin::enable() {
    if (enabled_) {
        return true;
    }

    XPLMRegisterFlightLoopCallback(&SGSPlugin::flightLoopCallback, -1.0f, this);
    enabled_ = true;

    if (panelWasVisible_) {
        panel_.show();
    }
    updatePanel();
    logInfo("Enabled");
    return true;
}

void SGSPlugin::disable() {
    if (!enabled_) {
        return;
    }
    XPLMUnregisterFlightLoopCallback(&SGSPlugin::flightLoopCallback, this);
    enabled_ = false;
    panelWasVisible_ = panel_.isVisible();
    panel_.hide();
    logInfo("Disabled");
}

void SGSPlugin::stop() {
    if (stopped_) {
        return;
    }
    stopped_ = true;
    disable();

    if (menu_) {
        XPLMDestroyMenu(menu_);
        menu_ = nullptr;
    }

    panel_.destroy();
    destroyRuntimes();

    if (probe_) {
        XPLMDestroyProbe(probe_);
        probe_ = nullptr;
    }

    configs_.clear();
    logInfo("Stopped");
    logShutdown();
}

float SGSPlugin::flightLoopCallback(float sinceLastCall, float sinceLastLoop, int counter,
                                    void* refcon) {
    (void)sinceLastLoop;
    (void)counter;
    if (auto* plugin = static_cast<SGSPlugin*>(refcon)) {
        return plugin->flightLoop(sinceLastCall);
    }
    return 0.0f;
}

float SGSPlugin::flightLoop(float dt) {
    dt = std::clamp(dt, 0.0f, 0.5f);

    const double latitude =
        latitudeRef_ ? XPLMGetDatad(latitudeRef_) : 0.0;
    const double longitude =
        longitudeRef_ ? XPLMGetDatad(longitudeRef_) : 0.0;
    const double elevation =
        elevationRef_ ? XPLMGetDatad(elevationRef_) : 0.0;

    if (activeConfig_ < 0 && !configs_.empty()) {
        selectTimer_ -= dt;
        if (selectTimer_ <= 0.0f) {
            selectTimer_ = 3.0f;
            selectConfig(latitude, longitude, false);
            if (activeConfig_ >= 0) {
                rebuildRuntimes();
                lastMessage_ = "Activated " + configs_[activeConfig_].name + " (" +
                               serviceSummary(configs_[activeConfig_]) + ")";
                updatePanel();
            }
        }
    }

    for (auto& runtime : runtimes_) {
        for (auto& vehicle : runtime.vehicles) {
            vehicle->update(dt, probe_, elevation);
        }
    }

    panelTimer_ -= dt;
    if (panelTimer_ <= 0.0f) {
        panelTimer_ = 0.25f;
        updatePanel();
    }

    return -1.0f;
}

void SGSPlugin::onPluginMessage(int message) {
    if (message == XPLM_MSG_SCENERY_LOADED || message == XPLM_MSG_AIRPORT_LOADED) {
        if (!enabled_) {
            return;
        }
        for (const auto& runtime : runtimes_) {
            for (const auto& vehicle : runtime.vehicles) {
                if (vehicle->isBusy()) {
                    return; // do not rebuild underneath an active service
                }
            }
        }
        logInfo("Scenery/airport loaded, reloading SGS configuration");
        reloadConfigs();
    }
}

void SGSPlugin::createMenu() {
    menu_ = XPLMCreateMenu("SGS", XPLMFindPluginsMenu(), 0, &SGSPlugin::menuHandler, this);
    if (!menu_) {
        logError("Could not create the SGS menu");
        return;
    }

    XPLMAppendMenuItem(menu_, "Show / hide panel",
                       reinterpret_cast<void*>(static_cast<std::intptr_t>(1)), 0);
    XPLMAppendMenuItem(menu_, "Call ground service",
                       reinterpret_cast<void*>(static_cast<std::intptr_t>(2)), 0);
    XPLMAppendMenuItem(menu_, "Cancel ground service",
                       reinterpret_cast<void*>(static_cast<std::intptr_t>(3)), 0);
    XPLMAppendMenuItem(menu_, "Reload configuration",
                       reinterpret_cast<void*>(static_cast<std::intptr_t>(4)), 0);
    XPLMAppendMenuSeparator(menu_);
}

void SGSPlugin::menuHandler(void* menuRef, void* itemRef) {
    auto* plugin = static_cast<SGSPlugin*>(menuRef);
    const int item = static_cast<int>(reinterpret_cast<std::intptr_t>(itemRef));
    if (plugin) {
        plugin->handleMenu(item);
    }
}

void SGSPlugin::handleMenu(int item) {
    switch (item) {
    case 1:
        panel_.toggle();
        break;

    case 2:
        callService();
        break;

    case 3:
        cancelService();
        break;

    case 4:
        reloadConfigs();
        break;

    default:
        break;
    }
}

void SGSPlugin::reloadConfigs() {
    const double latitude = latitudeRef_ ? XPLMGetDatad(latitudeRef_) : 0.0;
    const double longitude = longitudeRef_ ? XPLMGetDatad(longitudeRef_) : 0.0;

    destroyRuntimes();
    configs_.clear();
    activeConfig_ = -1;

    ConfigLoadResult result = loadConfigs(pluginRoot_, systemPath_);
    configs_ = std::move(result.configs);

    for (const std::string& error : result.errors) {
        logWarn("Config error: " + error);
    }

    if (configs_.empty()) {
        lastMessage_ = "No groundservice.ini found. See docs/AUTHORING.md.";
        logWarn(lastMessage_);
        updatePanel();
        return;
    }

    logInfo("Found " + std::to_string(configs_.size()) + " SGS config(s)");
    selectConfig(latitude, longitude, true);

    if (activeConfig_ < 0) {
        lastMessage_ = "Configs found, but no airport is within range. Press RELOAD to retry.";
        logInfo(lastMessage_);
        updatePanel();
        return;
    }

    rebuildRuntimes();
    lastMessage_ = "Loaded " + configs_[activeConfig_].name + " (" +
                   serviceSummary(configs_[activeConfig_]) + ")";
    logInfo(lastMessage_);
    updatePanel();
}

void SGSPlugin::selectConfig(double lat, double lon, bool force) {
    if (configs_.empty()) {
        activeConfig_ = -1;
        return;
    }

    if (!force && activeConfig_ >= 0 && activeConfig_ < static_cast<int>(configs_.size())) {
        const SceneryConfig& current = configs_[activeConfig_];
        if (!current.hasAnchor ||
            distanceMeters(lat, lon, current.anchor.lat, current.anchor.lon) <=
                current.activationRadiusM) {
            return;
        }
    }

    int best = -1;
    double bestDistance = 1e30;

    for (std::size_t i = 0; i < configs_.size(); ++i) {
        const SceneryConfig& config = configs_[i];
        if (!config.hasAnchor) {
            continue;
        }
        const double distance =
            distanceMeters(lat, lon, config.anchor.lat, config.anchor.lon);
        if (distance <= config.activationRadiusM && distance < bestDistance) {
            bestDistance = distance;
            best = static_cast<int>(i);
        }
    }

    if (best >= 0) {
        logInfo("Selected scenery config: " + configs_[best].name + " (" +
                std::to_string(static_cast<int>(bestDistance)) + " m from anchor)");
    } else {
        logDebug("No scenery config within activation radius of aircraft");
    }

    activeConfig_ = best;
}

void SGSPlugin::destroyRuntimes() {
    runtimes_.clear();
}

void SGSPlugin::rebuildRuntimes() {
    destroyRuntimes();
    if (activeConfig_ < 0 || activeConfig_ >= static_cast<int>(configs_.size())) {
        return;
    }

    const SceneryConfig& scenery = configs_[activeConfig_];

    for (const ServiceConfig& service : scenery.services) {
        if (!service.enabled) {
            continue;
        }

        ServiceRuntime runtime;
        runtime.config = service;
        const std::string modelPath = resolveModelPath(service, scenery);

        // A named ambient lane overrides the legacy [route:<id>] loop.
        ServiceConfig effective = service;
        const std::string& ambientLaneName =
            !service.routeAmbient.empty() ? service.routeAmbient : service.trafficRoute;
        if (!ambientLaneName.empty()) {
            if (const TrafficRoute* lane = scenery.findTrafficRoute(ambientLaneName)) {
                if (lane->points.size() >= 2) {
                    effective.ambientRoute = lane->points;
                    if (lane->speed > 0.0f) {
                        effective.ambientSpeed = lane->speed;
                    }
                }
            } else {
                logWarn("Ambient traffic lane not found: " + ambientLaneName);
            }
        }

        for (int index = 0; index < service.vehicleCount; ++index) {
            const std::string name =
                service.label + " #" + std::to_string(index + 1);
            auto vehicle = std::make_unique<Vehicle>(name);
            vehicle->configure(effective, modelPath);
            runtime.vehicles.push_back(std::move(vehicle));
        }

        runtimes_.push_back(std::move(runtime));
    }

    logInfo("Created " + std::to_string(runtimes_.size()) + " service runtime(s) for " +
            scenery.name);
}

std::string SGSPlugin::resolveModelPath(const ServiceConfig& service,
                                        const SceneryConfig& scenery) const {
    std::string raw = service.model;
    if (raw.empty()) {
        raw = "assets/vehicles/cargo_truck.obj";
    }

    std::error_code ec;
    fs::path rawPath = fs::u8path(raw);

    if (rawPath.is_absolute() && fs::is_regular_file(rawPath, ec)) {
        return rawPath.u8string();
    }

    std::vector<fs::path> candidates;

    if (raw.rfind("builtin:", 0) == 0) {
        std::string name = raw.substr(8);
        fs::path builtin = fs::u8path(name);
        if (builtin.extension().empty()) {
            builtin += ".obj";
        }
        candidates.push_back(fs::u8path(pluginRoot_) / "assets" / "vehicles" / builtin);
    } else {
        const fs::path configDirectory = fs::u8path(scenery.sourcePath).parent_path();
        candidates.push_back(configDirectory / rawPath);
        candidates.push_back(fs::u8path(pluginRoot_) / rawPath);
        candidates.push_back(fs::u8path(pluginRoot_) / "assets" / "vehicles" / rawPath);
    }

    for (const fs::path& candidate : candidates) {
        if (fs::is_regular_file(candidate, ec)) {
            return candidate.u8string();
        }
    }

    logWarn("Model not found for " + service.id + ": " + raw +
            " (using first candidate path for diagnostics)");
    return candidates.empty() ? raw : candidates.front().u8string();
}

const TrafficRoute* SGSPlugin::findLane(const SceneryConfig& scenery,
                                        const ServiceConfig& service,
                                        const std::string& specific) const {
    const std::string& name = !specific.empty() ? specific : service.trafficRoute;
    if (name.empty()) {
        return nullptr;
    }
    const TrafficRoute* lane = scenery.findTrafficRoute(name);
    if (!lane) {
        logWarn("Traffic lane not found: " + name + " (using direct path)");
    }
    return lane;
}

void SGSPlugin::callService() {
    if (runtimes_.empty()) {
        lastMessage_ = "No ground service is available here.";
        updatePanel();
        return;
    }

    const SceneryConfig* scenery =
        (activeConfig_ >= 0 && activeConfig_ < static_cast<int>(configs_.size()))
            ? &configs_[activeConfig_]
            : nullptr;

    const double latitude = latitudeRef_ ? XPLMGetDatad(latitudeRef_) : 0.0;
    const double longitude = longitudeRef_ ? XPLMGetDatad(longitudeRef_) : 0.0;
    // sim/flightmodel/position/true_psi is a float dataref; XPLMGetDatad would
    // read the wrong bytes and return 0.
    const double aircraftHeading =
        headingRef_ ? static_cast<double>(XPLMGetDataf(headingRef_)) : 0.0;
    const bool haveAircraft = latitudeRef_ && longitudeRef_ &&
                              (std::fabs(latitude) > 1e-6 || std::fabs(longitude) > 1e-6);

    int called = 0;
    for (auto& vehicle : runtimes_.front().vehicles) {
        const ServiceConfig& config = vehicle->config();

        ServicePlan plan;
        if (haveAircraft && config.useAircraftPosition) {
            plan.servicePoint =
                offsetPoint(RoutePoint{latitude, longitude}, aircraftHeading,
                            config.serviceOffsetRight, -config.serviceOffsetAft);
            plan.serviceHeading = static_cast<float>(
                normalizeHeading(aircraftHeading + config.serviceHeadingOffset));

            std::ostringstream line;
            line << vehicle->name() << ": service point " << std::fixed
                 << std::setprecision(7) << plan.servicePoint.lat << ", "
                 << plan.servicePoint.lon << " heading " << std::setprecision(1)
                 << plan.serviceHeading;
            logInfo(line.str());
        } else {
            plan.servicePoint = config.stand;
            plan.serviceHeading = config.standHeading;
        }

        if (scenery) {
            // The last leg is always driven straight in along the parking
            // heading, so the vehicle arrives already facing the right way
            // instead of stopping and snapping around.
            const double approach = static_cast<double>(config.approachDistance);
            const RoutePoint baseEntry = offsetPoint(
                config.base, config.baseHeading, 0.0, -approach);
            const RoutePoint standEntry = offsetPoint(
                plan.servicePoint, plan.serviceHeading, 0.0, -approach);

            const auto appendFinal = [](std::vector<RoutePoint>& path,
                                        const RoutePoint& target) {
                if (!path.empty()) {
                    const RoutePoint& last = path.back();
                    if (distanceMeters(last.lat, last.lon, target.lat, target.lon) <
                        0.05) {
                        path.back() = target;
                        return;
                    }
                }
                path.push_back(target);
            };

            if (const TrafficRoute* lane =
                    findLane(*scenery, config, config.routeToCargo)) {
                plan.toBasePath = buildLanePath(*lane, vehicle->position(), baseEntry,
                                                config.routeDirection);
            } else {
                plan.toBasePath = {baseEntry};
            }
            appendFinal(plan.toBasePath, config.base);

            std::vector<RoutePoint> standApproach;
            if (const TrafficRoute* lane =
                    findLane(*scenery, config, config.routeToStand)) {
                standApproach = buildLanePath(*lane, config.base, standEntry,
                                              config.routeDirection);
            } else {
                standApproach = {config.base, standEntry};
            }
            // Replace the tail with a smooth curve that ends on the parking
            // heading. A vehicle arriving facing the wrong way takes a run-up
            // and turns 180 degrees instead of stopping and snapping.
            standApproach = alignApproach(standApproach, standEntry,
                                          plan.serviceHeading,
                                          static_cast<double>(config.maneuverDistance),
                                          static_cast<double>(config.maneuverRadius));
            plan.toStandPath = std::move(standApproach);
            appendFinal(plan.toStandPath, plan.servicePoint);

            if (const TrafficRoute* lane =
                    findLane(*scenery, config, config.routeReturn)) {
                plan.returnPath = buildLanePath(*lane, plan.servicePoint, baseEntry,
                                                config.routeDirection);
            } else {
                plan.returnPath = {baseEntry};
            }
            appendFinal(plan.returnPath, config.base);
        } else {
            const double approach = static_cast<double>(config.approachDistance);
            const RoutePoint baseEntry = offsetPoint(
                config.base, config.baseHeading, 0.0, -approach);
            const RoutePoint standEntry = offsetPoint(
                plan.servicePoint, plan.serviceHeading, 0.0, -approach);
            plan.toBasePath = {baseEntry, config.base};
            plan.toStandPath = {standEntry, plan.servicePoint};
            plan.returnPath = {baseEntry, config.base};
        }

        vehicle->setServicePlan(plan);

        std::ostringstream routeLine;
        routeLine << vehicle->name() << ": route plan, to cargo "
                  << std::fixed << std::setprecision(0)
                  << pathLengthMeters(plan.toBasePath) << " m, to stand "
                  << pathLengthMeters(plan.toStandPath) << " m, return "
                  << pathLengthMeters(plan.returnPath) << " m";
        logInfo(routeLine.str());

        if (vehicle->call()) {
            ++called;
        }
    }

    if (called > 0) {
        lastMessage_ = runtimes_.front().config.label + " requested (" +
                       std::to_string(called) + " vehicle" + (called == 1 ? "" : "s") + ")";
        logInfo(lastMessage_);
    } else {
        lastMessage_ = "All vehicles are busy. Press CANCEL or wait for them to return.";
    }
    updatePanel();
}

void SGSPlugin::cancelService() {
    int cancelled = 0;
    for (auto& runtime : runtimes_) {
        for (auto& vehicle : runtime.vehicles) {
            if (vehicle->cancel()) {
                ++cancelled;
            }
        }
    }

    if (cancelled > 0) {
        lastMessage_ = "Service cancelled; vehicles are returning to base.";
        logInfo(lastMessage_);
    } else {
        lastMessage_ = "Nothing to cancel.";
    }
    updatePanel();
}

void SGSPlugin::updatePanel() {
    PanelData data;
    data.title = "SGS - Scenery Ground Service";
    data.message = lastMessage_;

    if (activeConfig_ < 0 || activeConfig_ >= static_cast<int>(configs_.size()) ||
        runtimes_.empty()) {
        data.configName = "No active SGS scenery";
        data.serviceLabel =
            configs_.empty() ? "Add groundservice.ini to a scenery pack"
                             : "Move the aircraft to the configured airport";
        data.state = "Inactive";
        data.tone = PanelTone::Warning;
        data.detail = "Press RELOAD after editing the configuration";
        data.canCall = false;
        data.canCancel = false;
        data.available = false;
        panel_.setData(data);
        updateMenu();
        return;
    }

    const SceneryConfig& scenery = configs_[activeConfig_];
    data.configName = scenery.name;
    data.available = true;

    ServiceRuntime& runtime = runtimes_.front();
    const ServiceConfig& service = runtime.config;

    int busy = 0;
    int servicing = 0;
    int dispatching = 0;
    int loading = 0;
    int returning = 0;
    int cooling = 0;
    bool canCall = false;
    bool canCancel = false;
    double eta = 0.0;
    bool hasEta = false;

    for (const auto& vehicle : runtime.vehicles) {
        if (vehicle->isBusy()) {
            ++busy;
        }
        const VehicleState state = vehicle->state();
        if (state == VehicleState::Service) {
            ++servicing;
        } else if (state == VehicleState::Dispatch) {
            ++dispatching;
        } else if (state == VehicleState::Loading) {
            ++loading;
        } else if (state == VehicleState::ToBase || state == VehicleState::Return) {
            ++returning;
        } else if (state == VehicleState::Cooldown) {
            ++cooling;
        }

        canCall = canCall || vehicle->canCall();
        canCancel = canCancel || vehicle->canCancel();

        const double vehicleEta = vehicle->etaSeconds();
        if (vehicleEta > 0.0 && (!hasEta || vehicleEta < eta)) {
            eta = vehicleEta;
            hasEta = true;
        }
    }

    data.serviceLabel = service.label + " - " + std::to_string(runtime.vehicles.size()) +
                        " vehicle" + (runtime.vehicles.size() == 1 ? "" : "s");
    data.canCall = canCall;
    data.canCancel = canCancel;

    if (servicing > 0) {
        data.state = "Servicing aircraft";
        data.tone = PanelTone::Active;
    } else if (dispatching > 0) {
        data.state = "Driving to stand";
        data.tone = PanelTone::Busy;
    } else if (loading > 0) {
        data.state = "Loading cargo";
        data.tone = PanelTone::Busy;
    } else if (returning > 0) {
        data.state = "Returning to base";
        data.tone = PanelTone::Busy;
    } else if (cooling > 0 && busy == 0 && !canCall) {
        data.state = "Cooldown";
        data.tone = PanelTone::Neutral;
    } else {
        data.state = service.ambientRoute.size() > 1 ? "Ambient patrol" : "Idle at base";
        data.tone = PanelTone::Neutral;
    }

    if (busy > 0) {
        data.detail = std::to_string(busy) + "/" +
                      std::to_string(runtime.vehicles.size()) + " active";
    } else if (!canCall) {
        data.detail = "Cooling down";
    } else {
        data.detail = "Ready - press CALL";
    }

    if (hasEta) {
        data.detail += "  |  ETA " + formatDuration(eta);
    }

    panel_.setData(data);
    updateMenu();
}

void SGSPlugin::updateMenu() {
    if (!menu_) {
        return;
    }
    // Item 0 is the toggle, 1 is Call, 2 is Cancel, 3 is Reload.
    const bool canCall = activeConfig_ >= 0 && !runtimes_.empty() &&
                         std::any_of(runtimes_.front().vehicles.begin(),
                                     runtimes_.front().vehicles.end(),
                                     [](const std::unique_ptr<Vehicle>& vehicle) {
                                         return vehicle->canCall();
                                     });
    const bool canCancel = activeConfig_ >= 0 && !runtimes_.empty() &&
                           std::any_of(runtimes_.front().vehicles.begin(),
                                       runtimes_.front().vehicles.end(),
                                       [](const std::unique_ptr<Vehicle>& vehicle) {
                                           return vehicle->canCancel();
                                       });
    XPLMEnableMenuItem(menu_, 1, canCall ? 1 : 0);
    XPLMEnableMenuItem(menu_, 2, canCancel ? 1 : 0);
}

} // namespace sgs
