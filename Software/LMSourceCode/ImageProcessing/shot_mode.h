// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shot mode from the simulator's player information (GSPro Open Connect Code 201):
 * putt / short / full, which part 2 turns into a flash pattern.
 * docs/superpowers/specs/2026-11-29-shot-mode-design.md
 *
 * No logging or FSM dependencies, so tests/shot_mode_test.cpp links alone. Nothing here
 * throws: it runs on pitrac_lm's simulator receive thread.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <string>

namespace golf_sim {
namespace shot_mode {

enum class Mode { kPutt, kShort, kFull };

// A wedge below this distance (or with none) is short game; owner 2026-11-29, ~40 m.
constexpr double kShortGameMaxYd = 44.0;

struct PlayerInfo {
    bool valid = false;
    std::string handed;
    std::string club;
    std::optional<double> distance_yd;
};

std::string ModeName(Mode mode);

// PT -> putt; PW/GW/SW/LW below kShortGameMaxYd or without distance -> short; else full.
// Club codes compare case-insensitively.
Mode ModeFor(const std::string& club, std::optional<double> distance_yd);
// e.g. "SW at 31.5 yd -> short", "SW, no distance -> short", "no club -> full".
std::string ModeReason(const std::string& club, std::optional<double> distance_yd);

// The last top-level JSON object with "Code": 201 in received (several objects may arrive
// back to back): Player.Handed, Player.Club, Player.DistanceToTarget (absent, not a number
// or negative -> none). valid is false without such an object.
PlayerInfo ParsePlayerInfo(const std::string& received);

// Atomic (write path.tmp, rename). Disconnected: mode "full", club and distance kept.
// Carries the writer's "pid", so a reader can tell that pitrac_lm has died (final review I1).
// false when it cannot write; never throws.
bool WriteState(const std::string& path, bool connected, const PlayerInfo& info,
                const std::string& received_at_iso);

// One line "<at_iso> <received>" per call; past cap_bytes the file becomes <path>.1
// (replacing an older one) first. Never throws; creates the directory if needed.
void AppendRawLog(const std::string& path, const std::string& received, const std::string& at_iso,
                  std::size_t cap_bytes = 1 << 20);

std::string DefaultStatePath();   // /tmp/jetson_lm_shot_mode.json
std::string DefaultLogPath();     // $HOME/.jetsonlm/player_info.log
std::string NowIsoUtc();          // e.g. 2026-11-29T12:00:00Z

}  // namespace shot_mode
}  // namespace golf_sim
