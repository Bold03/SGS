#include "core/IniFile.h"

#include <cctype>
#include <fstream>

namespace sgs {

namespace {

std::string stripComment(const std::string& line) {
    bool inSingle = false;
    bool inDouble = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (c == '\'' && !inDouble) {
            inSingle = !inSingle;
        } else if (c == '"' && !inSingle) {
            inDouble = !inDouble;
        } else if (!inSingle && !inDouble && (c == ';' || c == '#')) {
            // Only treat a comment marker as a comment when it starts the
            // value or follows whitespace. This keeps paths such as
            // `model = C:/scenery/#1/truck.obj` usable.
            if (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1]))) {
                return line.substr(0, i);
            }
        }
    }
    return line;
}

} // namespace

const IniEntry* IniSection::find(const std::string& key) const {
    const std::string normalised = toLowerAscii(key);
    for (const auto& entry : entries) {
        if (entry.key == normalised) {
            return &entry;
        }
    }
    return nullptr;
}

std::vector<std::string> IniSection::values(const std::string& key) const {
    const std::string normalised = toLowerAscii(key);
    std::vector<std::string> result;
    for (const auto& entry : entries) {
        if (entry.key == normalised) {
            result.push_back(entry.value);
        }
    }
    return result;
}

bool IniFile::load(const std::string& path, std::string& error) {
    std::ifstream input(path);
    if (!input) {
        error = "Cannot open INI file: " + path;
        return false;
    }

    sections_.clear();
    sections_.push_back(IniSection{"", {}}); // implicit global section

    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(input, line)) {
        ++lineNumber;
        if (lineNumber == 1 && line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3); // UTF-8 BOM
        }
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }

        line = trim(stripComment(line));
        if (line.empty()) {
            continue;
        }

        if (line.front() == '[') {
            const std::size_t close = line.find(']');
            if (close == std::string::npos) {
                error = "Malformed section header on line " + std::to_string(lineNumber);
                return false;
            }
            IniSection section;
            section.name = toLowerAscii(trim(line.substr(1, close - 1)));
            sections_.push_back(std::move(section));
            continue;
        }

        const std::size_t equals = line.find('=');
        if (equals == std::string::npos) {
            error = "Expected key = value on line " + std::to_string(lineNumber);
            return false;
        }

        const std::string key = toLowerAscii(trim(line.substr(0, equals)));
        if (key.empty()) {
            error = "Empty key on line " + std::to_string(lineNumber);
            return false;
        }
        sections_.back().entries.push_back(IniEntry{key, trim(line.substr(equals + 1))});
    }

    return true;
}

const IniSection* IniFile::findSection(const std::string& name) const {
    const std::string normalised = toLowerAscii(name);
    for (const auto& section : sections_) {
        if (section.name == normalised) {
            return &section;
        }
    }
    return nullptr;
}

std::string IniFile::get(const std::string& section, const std::string& key,
                         const std::string& fallback) const {
    const IniSection* found = findSection(section);
    if (!found) {
        return fallback;
    }
    const IniEntry* entry = found->find(key);
    return entry ? entry->value : fallback;
}

std::vector<std::string> IniFile::getAll(const std::string& section,
                                         const std::string& key) const {
    const IniSection* found = findSection(section);
    return found ? found->values(key) : std::vector<std::string>{};
}

std::string trim(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return text.substr(begin, end - begin);
}

std::string toLowerAscii(const std::string& text) {
    std::string result = text;
    for (char& c : result) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return result;
}

} // namespace sgs
