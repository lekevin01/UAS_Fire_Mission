#include "app/options.hpp"

#include <cmath>
#include <stdexcept>

namespace
{
    float number(const std::string& text)
    {
        std::size_t consumed{};
        float value{};
        try
        {
            value = std::stof(text, &consumed);
        }
        catch (const std::exception&)
        {
            throw std::invalid_argument("Expected a number: " + text);
        }
        if (consumed != text.size() || !std::isfinite(value))
        {
            throw std::invalid_argument("Expected a finite number: " + text);
        }
        return value;
    }

    std::chrono::milliseconds seconds_option(const std::string& text)
    {
        const float value = number(text);
        if (value <= 0.0f || value > 900.0f)
        {
            throw std::invalid_argument("Duration must be greater than zero and at most 900 seconds.");
        }
        return std::chrono::milliseconds(static_cast<long long>(value * 1000.0f));
    }
}

Options parse_options(const std::vector<std::string>& arguments)
{
    Options options;
    if (arguments.size() == 1 && arguments.front() == "--help")
    {
        options.help = true;
        return options;
    }
    if (arguments.empty() || arguments.front().rfind("--", 0) == 0)
    {
        throw std::invalid_argument("Supply the MAVSDK connection URL first.");
    }
    options.connection_url = arguments.front();

    for (std::size_t index = 1; index < arguments.size(); ++index)
    {
        const auto& option = arguments[index];
        if (option == "--execute")
        {
            options.execute = true;
            continue;
        }
        if (option == "--help")
        {
            options.help = true;
            return options;
        }
        if (index + 1 >= arguments.size())
        {
            throw std::invalid_argument("Missing value for " + option);
        }
        const auto& value = arguments[++index];

        if (option == "--mode")
        {
            if (value == "observe")
            {
                options.mode = RunMode::Observe;
            }
            else if (value == "check")
            {
                options.mode = RunMode::Check;
            }
            else if (value == "hover")
            {
                options.mode = RunMode::Hover;
            }
            else if (value == "route")
            {
                options.mode = RunMode::Route;
            }
            else
            {
                throw std::invalid_argument("Mode must be observe, check, hover, or route.");
            }
        }
        else if (option == "--height")
        {
            options.mission.height_m = number(value);
        }
        else if (option == "--hover")
        {
            options.mission.hover_s = number(value);
        }
        else if (option == "--max-radius")
        {
            options.mission.max_radius_m = number(value);
        }
        else if (option == "--max-height")
        {
            options.mission.max_height_m = number(value);
        }
        else if (option == "--max-age")
        {
            options.mission.telemetry_max_age = seconds_option(value);
        }
        else if (option == "--ready-timeout")
        {
            options.mission.ready_timeout = seconds_option(value);
        }
        else if (option == "--observe-seconds")
        {
            options.observe_seconds = number(value);
        }
        else if (option == "--offset")
        {
            const auto comma = value.find(',');
            if (comma == std::string::npos || value.find(',', comma + 1) != std::string::npos)
            {
                throw std::invalid_argument("Offset format: --offset north_metres,east_metres");
            }
            options.mission.route.push_back(RouteOffset
            {
                number(value.substr(0, comma)), number(value.substr(comma + 1))
            });
        }
        else
        {
            throw std::invalid_argument("Unknown option: " + option);
        }
    }

    const bool flight_mode = options.mode == RunMode::Hover || options.mode == RunMode::Route;
    if (flight_mode && !options.execute)
    {
        throw std::invalid_argument("Flight mode selected: --execute is required. Use --mode check to inspect readiness.");
    }
    if (!flight_mode && options.execute)
    {
        throw std::invalid_argument("--execute is only valid with --mode hover or --mode route.");
    }
    if (!options.mission.route.empty() && options.mode != RunMode::Route)
    {
        throw std::invalid_argument("--offset is only valid with --mode route.");
    }
    if (options.mode == RunMode::Route && options.mission.route.empty())
    {
        options.mission.route.push_back(RouteOffset{1.0f, 0.0f});
    }
    if (options.observe_seconds < 0.0f || options.observe_seconds > 3600.0f)
    {
        throw std::invalid_argument("Observation duration must be between 0 and 3600 seconds.");
    }

    const auto error = validate_config(options.mission);
    if (!error.empty())
    {
        throw std::invalid_argument(error);
    }
    return options;
}

std::string usage(const std::string& program)
{
    return "Usage: " + program + " <connection_url> [options]\n"
        "  --mode observe|check|hover|route   Default: observe (no flight commands)\n"
        "  --execute                          Required for hover/route; develop in SITL first\n"
        "  --height METRES                    Local ascent above initial position (default 1)\n"
        "  --hover SECONDS                    Hover duration (default 5)\n"
        "  --offset NORTH,EAST                Repeat for route offsets from launch (metres)\n"
        "  --max-radius METRES                Software envelope (default 3, maximum 10)\n"
        "  --max-height METRES                Above launch (default 2, maximum 2.5)\n"
        "  --max-age SECONDS                  Maximum telemetry receipt age (default 3)\n"
        "  --ready-timeout SECONDS            Initial readiness deadline (default 60)\n"
        "  --observe-seconds SECONDS          Observation duration (default 10)\n"
        "  --help\n\n"
        "Example: " + program + " udpin://0.0.0.0:14540 --mode check\n";
}
