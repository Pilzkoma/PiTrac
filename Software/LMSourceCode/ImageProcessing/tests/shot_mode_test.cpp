// SPDX-License-Identifier: GPL-2.0-only
// Shot mode from the simulator's player information (docs/superpowers/specs/2026-11-29-shot-mode-design.md).
#define BOOST_TEST_MODULE shot_mode
#include <boost/test/unit_test.hpp>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <unistd.h>

#include "../shot_mode.h"

using namespace golf_sim::shot_mode;

namespace {

std::string TempPath(const std::string& name) {
    return "/tmp/shot_mode_test_" + std::to_string(::getpid()) + "_" + name;
}

boost::property_tree::ptree ReadJson(const std::string& path) {
    boost::property_tree::ptree pt;
    boost::property_tree::read_json(path, pt);
    return pt;
}

bool Exists(const std::string& path) {
    std::ifstream f(path);
    return f.good();
}

std::size_t FileSize(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    return f.good() ? static_cast<std::size_t>(f.tellg()) : 0;
}

PlayerInfo Info(const std::string& handed, const std::string& club, std::optional<double> d) {
    PlayerInfo i;
    i.valid = true;
    i.handed = handed;
    i.club = club;
    i.distance_yd = d;
    return i;
}

}  // namespace

BOOST_AUTO_TEST_CASE(rule_table) {
    BOOST_TEST((ModeFor("PT", {}) == Mode::kPutt));
    BOOST_TEST((ModeFor("PT", 120.0) == Mode::kPutt));
    BOOST_TEST((ModeFor("PT", 10.0) == Mode::kPutt));
    BOOST_TEST((ModeFor("SW", 31.5) == Mode::kShort));
    BOOST_TEST((ModeFor("SW", {}) == Mode::kShort));
    BOOST_TEST((ModeFor("PW", 43.9) == Mode::kShort));
    BOOST_TEST((ModeFor("LW", 44.0) == Mode::kFull));
    BOOST_TEST((ModeFor("GW", 150.0) == Mode::kFull));
    BOOST_TEST((ModeFor("DR", 10.0) == Mode::kShort));  // changed: any club under 44 yd is short
    BOOST_TEST((ModeFor("I7", 20.0) == Mode::kShort));
    BOOST_TEST((ModeFor("H4", 43.9) == Mode::kShort));
    BOOST_TEST((ModeFor("DR", 44.0) == Mode::kFull));
    BOOST_TEST((ModeFor("I7", {}) == Mode::kFull));
    BOOST_TEST((ModeFor("", {}) == Mode::kFull));
    BOOST_TEST(ModeName(Mode::kPutt) == "putt");
    BOOST_TEST(ModeName(Mode::kShort) == "short");
    BOOST_TEST(ModeName(Mode::kFull) == "full");
}

BOOST_AUTO_TEST_CASE(club_case_and_unknown) {
    BOOST_TEST((ModeFor("sw", 20.0) == Mode::kShort));
    BOOST_TEST((ModeFor("pt", {}) == Mode::kPutt));
    BOOST_TEST((ModeFor("7i", 20.0) == Mode::kShort));  // changed
    BOOST_TEST((ModeFor("XX", 20.0) == Mode::kShort));  // changed
}

BOOST_AUTO_TEST_CASE(reason_text) {
    BOOST_TEST(ModeReason("SW", 31.5) == "SW at 31.5 yd -> short");
    BOOST_TEST(ModeReason("SW", {}) == "SW, no distance -> short");
    BOOST_TEST(ModeReason("", {}) == "no club -> full");
}

BOOST_AUTO_TEST_CASE(parse_201) {
    PlayerInfo i = ParsePlayerInfo(
        "{\"Code\":201,\"Message\":\"GSPro Player Information\","
        "\"Player\":{\"Handed\":\"LH\",\"Club\":\"SW\",\"DistanceToTarget\":31.5}}");
    BOOST_TEST(i.valid);
    BOOST_TEST(i.handed == "LH");
    BOOST_TEST(i.club == "SW");
    BOOST_TEST(i.distance_yd.has_value());
    BOOST_TEST(*i.distance_yd == 31.5);

    PlayerInfo j = ParsePlayerInfo(
        "{\"Code\":201,\"Message\":\"GSPro Player Information\",\"Player\":{\"Handed\":\"RH\",\"Club\":\"DR\"}}");
    BOOST_TEST(j.valid);
    BOOST_TEST(!j.distance_yd.has_value());
}

BOOST_AUTO_TEST_CASE(glued_objects) {
    PlayerInfo i = ParsePlayerInfo(
        "{\"Code\":200,\"Message\":\"Shot received successfully\"}"
        "{\"Code\":201,\"Message\":\"GSPro Player Information\",\"Player\":{\"Handed\":\"RH\",\"Club\":\"PT\"}}");
    BOOST_TEST(i.valid);
    BOOST_TEST(i.club == "PT");
    BOOST_TEST(!ParsePlayerInfo("{\"Code\":200,\"Message\":\"Shot received successfully\"}").valid);
    BOOST_TEST(!ParsePlayerInfo("garbage {\"Code\":201").valid);
}

BOOST_AUTO_TEST_CASE(glued_two_201_the_last_wins) {
    // final review I2: GSPro glues replies; the newer player information must win
    PlayerInfo i = ParsePlayerInfo(
        "{\"Code\":201,\"Player\":{\"Handed\":\"RH\",\"Club\":\"SW\",\"DistanceToTarget\":20}}"
        "{\"Code\":201,\"Player\":{\"Handed\":\"RH\",\"Club\":\"DR\"}}");
    BOOST_TEST(i.valid);
    BOOST_TEST(i.club == "DR");
    BOOST_TEST(!i.distance_yd.has_value());
}

BOOST_AUTO_TEST_CASE(state_file_names_its_writer) {
    // final review I1: a reader must be able to tell that the writer has died
    const std::string p = TempPath("pid.json");
    BOOST_TEST(WriteState(p, true, Info("RH", "PT", {}), "2026-11-29T12:00:00Z"));
    BOOST_TEST(ReadJson(p).get<long>("pid") == static_cast<long>(::getpid()));
    std::remove(p.c_str());
}

BOOST_AUTO_TEST_CASE(bad_distance) {
    BOOST_TEST(!ParsePlayerInfo("{\"Code\":201,\"Player\":{\"Club\":\"SW\",\"DistanceToTarget\":\"far\"}}")
                    .distance_yd.has_value());
    BOOST_TEST(!ParsePlayerInfo("{\"Code\":201,\"Player\":{\"Club\":\"SW\",\"DistanceToTarget\":-3}}")
                    .distance_yd.has_value());
}

BOOST_AUTO_TEST_CASE(state_file) {
    const std::string p = TempPath("state.json");
    BOOST_TEST(WriteState(p, true, Info("RH", "SW", 31.5), "2026-11-29T12:00:00Z"));
    auto pt = ReadJson(p);
    BOOST_TEST(pt.get<bool>("connected") == true);
    BOOST_TEST(pt.get<std::string>("handed") == "RH");
    BOOST_TEST(pt.get<std::string>("club") == "SW");
    BOOST_TEST(pt.get<double>("distance_yd") == 31.5);
    BOOST_TEST(pt.get<std::string>("mode") == "short");
    BOOST_TEST(pt.get<std::string>("mode_reason") == "SW at 31.5 yd -> short");
    BOOST_TEST(pt.get<std::string>("received_at") == "2026-11-29T12:00:00Z");
    BOOST_TEST(!Exists(p + ".tmp"));

    BOOST_TEST(WriteState(p, false, Info("RH", "SW", 31.5), "2026-11-29T12:01:00Z"));
    pt = ReadJson(p);
    BOOST_TEST(pt.get<bool>("connected") == false);
    BOOST_TEST(pt.get<std::string>("mode") == "full");
    BOOST_TEST(pt.get<std::string>("club") == "SW");

    BOOST_TEST(WriteState(p, true, Info("RH", "PW", {}), "2026-11-29T12:02:00Z"));
    std::ifstream f(p);
    std::stringstream ss;
    ss << f.rdbuf();
    BOOST_TEST(ss.str().find("\"distance_yd\": null") != std::string::npos);
    std::remove(p.c_str());
}

BOOST_AUTO_TEST_CASE(unwritable_state_path) {
    BOOST_TEST(!WriteState("/nonexistent_dir_shot_mode/x.json", true, Info("RH", "SW", 31.5),
                           "2026-11-29T12:00:00Z"));
}

BOOST_AUTO_TEST_CASE(raw_log_cap) {
    const std::string p = TempPath("player_info.log");
    std::remove(p.c_str());
    std::remove((p + ".1").c_str());
    const std::string line(40, 'x');   // + timestamp and separators: ~70 bytes per entry
    for (int k = 0; k < 10; ++k) {
        AppendRawLog(p, line, "2026-11-29T12:00:00Z", 200);
    }
    BOOST_TEST(Exists(p + ".1"));
    BOOST_TEST(FileSize(p) <= 200 + 80);
    std::remove(p.c_str());
    std::remove((p + ".1").c_str());
}
