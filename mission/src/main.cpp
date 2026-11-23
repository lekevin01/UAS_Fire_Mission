/**
 * @file main.cpp
 * @brief CLI/startup only. Flight decisions live in mission; SDK calls in Vehicle.
 */

#include "app/options.hpp"
#include "vehicle/vehicle.hpp"

#include <csignal>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace
{
    volatile std::sig_atomic_t stop_requested = 0;

    void request_stop(int)
    {
        stop_requested = 1;
    }

    void print_state(const VehicleState& state)
    {
        std::cout << std::boolalpha << "connected=" << state.connected;
        if (state.armed)
        {
            std::cout << " armed=" << *state.armed;
        }
        if (state.in_air)
        {
            std::cout << " in_air=" << *state.in_air;
        }
        if (state.armable)
        {
            std::cout << " armable=" << *state.armable;
        }
        if (state.local_position_ok)
        {
            std::cout << " local_ok=" << *state.local_position_ok;
        }
        if (state.position)
        {
            const auto& p = *state.position;
            const auto age = std::chrono::duration<double>(SteadyClock::now() - state.motion_received_at).count();
            std::cout << std::fixed << std::setprecision(2)
                      << " N=" << p.north_m << " E=" << p.east_m << " D=" << p.down_m
                      << " motion_age_s=" << age;
        }
        else
        {
            std::cout << " local_position=missing/invalid";
        }
        std::cout << '\n';
    }

    int observe(Vehicle& vehicle, const Options& options)
    {
        const auto duration = std::chrono::duration<float>(options.observe_seconds);
        const auto deadline = SteadyClock::now() + duration;
        std::cout << "Observation only; no arming or movement requests.\n";
        while (SteadyClock::now() < deadline && !stop_requested)
        {
            print_state(vehicle.state());
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            if (SteadyClock::now() < deadline && !stop_requested)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(750));
            }
        }
        if (stop_requested)
        {
            return 130;
        }
        const auto problem = local_readiness_problem(vehicle.state(), SteadyClock::now(),
                                                      options.mission.telemetry_max_age);
        if (!problem.empty())
        {
            std::cerr << "Local-navigation check: " << problem << '\n';
            return 1;
        }
        return 0;
    }

    int check(Vehicle& vehicle, const Options& options)
    {
        const auto deadline = SteadyClock::now() + options.mission.ready_timeout;
        std::string problem;
        while (SteadyClock::now() < deadline && !stop_requested)
        {
            const auto state = vehicle.state();
            problem = local_readiness_problem(state, SteadyClock::now(), options.mission.telemetry_max_age);
            if (problem.empty())
            {
                print_state(state);
                std::cout << "Local telemetry checks passed. Flight execution also requires a disarmed, grounded start.\n";
                return 0;
            }
            std::this_thread::sleep_for(options.mission.poll_interval);
        }
        if (stop_requested)
        {
            return 130;
        }
        std::cerr << "Readiness timed out: " << problem << '\n';
        return 1;
    }
}

int main(int argc, char** argv)
{
    Options options;
    try
    {
        options = parse_options(std::vector<std::string>(argv + 1, argv + argc));
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n' << usage(argv[0]);
        return 2;
    }
    if (options.help)
    {
        std::cout << usage(argv[0]);
        return 0;
    }

    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);

    Vehicle vehicle;
    if (!vehicle.connect(options.connection_url))
    {
        std::cerr << vehicle.last_error() << '\n';
        return 1;
    }
    if (options.mode == RunMode::Observe)
    {
        return observe(vehicle, options);
    }
    if (options.mode == RunMode::Check)
    {
        return check(vehicle, options);
    }

    std::cout << "EXECUTION ENABLED: this run can arm and move the aircraft.\n";
    auto hooks = make_wall_clock_hooks();
    hooks.cancelled = []
    {
        return stop_requested != 0;
    };
    FlightMission mission(vehicle, hooks);
    const auto result = mission.run(options.mission);
    std::cout << result.message << '\n';
    return result.success ? 0 : (stop_requested ? 130 : 1);
}
