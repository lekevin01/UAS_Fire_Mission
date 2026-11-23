#pragma once

#include "mission/flight_mission.hpp"

#include <string>
#include <vector>

enum class RunMode
{
    Observe,
    Check,
    Hover,
    Route
};

struct Options
{
    std::string connection_url;
    RunMode mode{RunMode::Observe};
    MissionConfig mission;
    float observe_seconds{10.0f};
    bool execute{};
    bool help{};
};

/** Parsing/validation finishes before main creates or connects a Vehicle. */
Options parse_options(const std::vector<std::string>& arguments);
std::string usage(const std::string& program);
