#include "plugin/Logger.h"

#include "XPLMUtilities.h"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <system_error>

namespace sgs {

namespace {

std::ofstream gLogFile;
bool gInitialised = false;

std::string timestamp() {
    const std::time_t now = std::time(nullptr);
    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &now);
#else
    localtime_r(&now, &local);
#endif
    char buffer[32] = {};
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &local);
    return buffer;
}

void writeLine(const char* level, const std::string& message) {
    const std::string line =
        std::string("[SGS] [") + timestamp() + "] [" + level + "] " + message;

    if (gLogFile.is_open()) {
        gLogFile << line << '\n';
        gLogFile.flush();
    }

    // XPLMDebugString expects a newline-terminated string.
    XPLMDebugString(line.c_str());
    XPLMDebugString("\n");
}

} // namespace

void logInit(const std::string& pluginRoot) {
    if (gInitialised) {
        return;
    }
    gInitialised = true;

    std::error_code ec;
    const std::filesystem::path logPath =
        std::filesystem::u8path(pluginRoot) / "SGS.log";

    // Keep the previous run around if the log grows large.
    const auto size = std::filesystem::file_size(logPath, ec);
    if (!ec && size > 2 * 1024 * 1024) {
        const std::filesystem::path previous = logPath.string() + ".1";
        std::filesystem::remove(previous, ec);
        std::filesystem::rename(logPath, previous, ec);
    }

    gLogFile.open(logPath, std::ios::out | std::ios::app);
    if (!gLogFile.is_open()) {
        XPLMDebugString("[SGS] Could not open SGS.log; logging to Log.txt only.\n");
    }
}

void logShutdown() {
    if (gLogFile.is_open()) {
        gLogFile.flush();
        gLogFile.close();
    }
    gInitialised = false;
}

void logInfo(const std::string& message) {
    writeLine("INFO", message);
}

void logWarn(const std::string& message) {
    writeLine("WARN", message);
}

void logError(const std::string& message) {
    writeLine("ERROR", message);
}

void logDebug(const std::string& message) {
    writeLine("DEBUG", message);
}

} // namespace sgs
