#pragma once

#include <string>

namespace sgs {

// Logger writes to <pluginRoot>/SGS.log and mirrors each line to X-Plane's
// Log.txt through XPLMDebugString.
void logInit(const std::string& pluginRoot);
void logShutdown();

void logInfo(const std::string& message);
void logWarn(const std::string& message);
void logError(const std::string& message);
void logDebug(const std::string& message);

} // namespace sgs
