// SPDX-License-Identifier: GPL-2.0-only
// Shot mode from the simulator's player information; see shot_mode.h.

#include "shot_mode.h"

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <sstream>
#include <vector>

namespace golf_sim {
namespace shot_mode {

namespace {

std::string Upper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::toupper(c); });
    return s;
}

bool IsWedge(const std::string& code) {
    return code == "PW" || code == "GW" || code == "SW" || code == "LW";
}

std::string OneDecimal(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
}

std::string JsonString(const std::string& s) {
    std::string out = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += static_cast<char>(c);
        } else if (c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
        } else {
            out += static_cast<char>(c);
        }
    }
    return out + "\"";
}

// Top-level {...} objects of text, in order; strings and escapes respected.
std::vector<std::string> SplitObjects(const std::string& text) {
    std::vector<std::string> out;
    int depth = 0;
    bool in_string = false, escape = false;
    std::size_t start = 0;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (in_string) {
            if (escape) escape = false;
            else if (c == '\\') escape = true;
            else if (c == '"') in_string = false;
            continue;
        }
        if (c == '"') {
            if (depth > 0) in_string = true;
        } else if (c == '{') {
            if (depth++ == 0) start = i;
        } else if (c == '}' && depth > 0) {
            if (--depth == 0) out.push_back(text.substr(start, i - start + 1));
        }
    }
    return out;
}

std::optional<double> Distance(const boost::property_tree::ptree& pt) {
    auto raw = pt.get_optional<std::string>("Player.DistanceToTarget");
    if (!raw || raw->empty()) return std::nullopt;
    char* end = nullptr;
    const double v = std::strtod(raw->c_str(), &end);
    if (end == raw->c_str() || *end != '\0' || !std::isfinite(v) || v < 0.0) return std::nullopt;
    return v;
}

}  // namespace

std::string ModeName(Mode mode) {
    switch (mode) {
        case Mode::kPutt: return "putt";
        case Mode::kShort: return "short";
        default: return "full";
    }
}

Mode ModeFor(const std::string& club, std::optional<double> distance_yd) {
    const std::string code = Upper(club);
    if (code == "PT") return Mode::kPutt;
    if (distance_yd && *distance_yd < kShortGameMaxYd) return Mode::kShort;
    if (IsWedge(code) && !distance_yd) return Mode::kShort;
    return Mode::kFull;
}

std::string ModeReason(const std::string& club, std::optional<double> distance_yd) {
    const std::string mode = ModeName(ModeFor(club, distance_yd));
    if (club.empty()) return "no club -> " + mode;
    if (!distance_yd) return club + ", no distance -> " + mode;
    return club + " at " + OneDecimal(*distance_yd) + " yd -> " + mode;
}

PlayerInfo ParsePlayerInfo(const std::string& received) {
    // The LAST 201 wins: GSPro glues replies, and the newer one is the current club (final review I2).
    PlayerInfo info;
    for (const std::string& obj : SplitObjects(received)) {
        try {
            std::stringstream ss(obj);
            boost::property_tree::ptree pt;
            boost::property_tree::read_json(ss, pt);
            if (pt.get<int>("Code", 0) != 201) continue;
            PlayerInfo next;
            next.valid = true;
            next.handed = pt.get<std::string>("Player.Handed", "");
            next.club = pt.get<std::string>("Player.Club", "");
            next.distance_yd = Distance(pt);
            info = next;
        } catch (...) {
            // not a JSON object or a Code that is no number: look at the next one
        }
    }
    return info;
}

bool WriteState(const std::string& path, bool connected, const PlayerInfo& info,
                const std::string& received_at_iso) {
    try {
        const Mode mode = connected ? ModeFor(info.club, info.distance_yd) : Mode::kFull;
        const std::string reason = connected ? ModeReason(info.club, info.distance_yd)
                                             : "simulator disconnected -> full";
        std::ostringstream js;
        js << "{\n"
           << "  \"connected\": " << (connected ? "true" : "false") << ",\n"
           << "  \"handed\": " << JsonString(info.handed) << ",\n"
           << "  \"club\": " << JsonString(info.club) << ",\n"
           << "  \"distance_yd\": " << (info.distance_yd ? OneDecimal(*info.distance_yd) : "null") << ",\n"
           << "  \"mode\": " << JsonString(ModeName(mode)) << ",\n"
           << "  \"mode_reason\": " << JsonString(reason) << ",\n"
           << "  \"received_at\": " << JsonString(received_at_iso) << ",\n"
           << "  \"pid\": " << static_cast<long>(::getpid()) << "\n"
           << "}\n";
        const std::string tmp = path + ".tmp";
        {
            std::ofstream f(tmp, std::ios::trunc);
            if (!f) return false;
            f << js.str();
            f.flush();
            if (!f) {
                std::remove(tmp.c_str());
                return false;
            }
        }
        if (std::rename(tmp.c_str(), path.c_str()) != 0) {
            std::remove(tmp.c_str());
            return false;
        }
        return true;
    } catch (...) {
        return false;
    }
}

void AppendRawLog(const std::string& path, const std::string& received, const std::string& at_iso,
                  std::size_t cap_bytes) {
    try {
        const std::size_t slash = path.find_last_of('/');
        if (slash != std::string::npos && slash > 0) {
            ::mkdir(path.substr(0, slash).c_str(), 0755);   // EEXIST is fine
        }
        std::string one_line = received;
        std::replace(one_line.begin(), one_line.end(), '\n', ' ');
        std::replace(one_line.begin(), one_line.end(), '\r', ' ');
        const std::string line = at_iso + " " + one_line + "\n";
        struct stat st {};
        if (::stat(path.c_str(), &st) == 0 &&
            static_cast<std::size_t>(st.st_size) + line.size() > cap_bytes) {
            std::rename(path.c_str(), (path + ".1").c_str());
        }
        std::ofstream f(path, std::ios::app);
        f << line;
    } catch (...) {
        // the log is a record, never a reason to stop
    }
}

std::string DefaultStatePath() { return "/tmp/jetson_lm_shot_mode.json"; }

std::string DefaultLogPath() {
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "/tmp") + "/.jetsonlm/player_info.log";
}

std::string NowIsoUtc() {
    const std::time_t t = std::time(nullptr);
    std::tm tm {};
    gmtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
    return buf;
}

}  // namespace shot_mode
}  // namespace golf_sim
