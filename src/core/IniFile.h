#pragma once

#include <string>
#include <vector>

namespace sgs {

struct IniEntry {
    std::string key;   // normalised to lower case
    std::string value; // trimmed original value
};

struct IniSection {
    std::string name; // normalised to lower case
    std::vector<IniEntry> entries;

    const IniEntry* find(const std::string& key) const;
    std::vector<std::string> values(const std::string& key) const;
};

// A small, forgiving INI reader for groundservice.ini.
//
// Supported syntax:
//   [section]
//   key = value
//   ; comment
//   # comment
//
// Section and key names are case-insensitive. Repeated keys are preserved in
// order, which is what the route `point = lat,lon` entries need.
class IniFile {
public:
    bool load(const std::string& path, std::string& error);

    const IniSection* findSection(const std::string& name) const;
    std::string get(const std::string& section, const std::string& key,
                    const std::string& fallback = std::string()) const;
    std::vector<std::string> getAll(const std::string& section,
                                    const std::string& key) const;

    const std::vector<IniSection>& sections() const { return sections_; }

private:
    std::vector<IniSection> sections_;
};

// Shared helpers used by the config parser and tests.
std::string trim(const std::string& text);
std::string toLowerAscii(const std::string& text);

} // namespace sgs
