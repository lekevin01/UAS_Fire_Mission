/**
 * @file mission_tests.cpp
 * @brief Deterministic controller/CLI checks; these do not validate PX4 physics.
 */

#include "app/options.hpp"
#include "mission/flight_mission.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace
{
    void expect(bool condition, const std::string& message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    class FakeVehicle final : public VehicleInterface
    {
        public:
            VehicleState current;
            LocalPosition origin{10.0f, -4.0f, 5.0f};
            LocalPosition physical{origin};
            LocalTarget target{origin, 17.0f};
            std::vector<LocalTarget> targets;
            std::vector<std::string> events;
            bool active{};
            bool freeze_motion{};
            bool stale_motion{};
            bool missing_motion{};
            bool corrupt_motion{};
            bool jump_frame{};
            bool fail_arm_ack{};
            bool refuse_arm{};
            bool fail_offboard{};
            bool never_land{};
            int arm_calls{};
            int land_calls{};
            int stop_calls{};
            std::optional<TimePoint> grounded_since;

            FakeVehicle()
            {
                current.connected = true;
                current.armable = true;
                current.local_position_ok = true;
                current.armed = false;
                current.in_air = false;
                current.flight_mode = FlightMode::Hold;
                current.yaw_deg = 17.0f;
                advance(std::chrono::milliseconds(0), TimePoint{});
            }

            VehicleState state() const override
            {
                return current;
            }

            CommandResult set_local_target(const LocalTarget& next) override
            {
                target = next;
                targets.push_back(next);
                events.push_back("target");
                return {true, "accepted"};
            }

            CommandResult start_offboard() override
            {
                events.push_back("offboard");
                if (fail_offboard) return {false, "denied"};
                active = true;
                current.flight_mode = FlightMode::Offboard;
                current.armable = true;
                return {true, "accepted"};
            }

            CommandResult stop_offboard() override
            {
                ++stop_calls;
                active = false;
                current.flight_mode = FlightMode::Hold;
                return {true, "accepted"};
            }

            CommandResult arm() override
            {
                ++arm_calls;
                events.push_back("arm");
                if (refuse_arm) return {false, "denied"};
                current.armed = true;
                return {!fail_arm_ack, fail_arm_ack ? "ACK timeout" : "accepted"};
            }

            CommandResult land() override
            {
                ++land_calls;
                events.push_back("land");
                current.flight_mode = FlightMode::Land;
                return {true, "accepted"};
            }

            void release_offboard() override
            {
                active = false;
                events.push_back("release");
            }

            void advance(std::chrono::milliseconds duration, TimePoint now)
            {
                const float dt = std::chrono::duration<float>(duration).count();
                const auto before = physical;
                const bool landing = current.flight_mode == FlightMode::Land;
                if (current.armed.value_or(false))
                {
                    if (landing && !never_land)
                    {
                        physical.down_m = std::min(origin.down_m, physical.down_m + 0.6f * dt);
                    }
                    else if (active && !freeze_motion && !landing)
                    {
                        const float dn = target.position.north_m - physical.north_m;
                        const float de = target.position.east_m - physical.east_m;
                        const float dd = target.position.down_m - physical.down_m;
                        const float length = std::hypot(std::hypot(dn, de), dd);
                        const float scale = length > 0.0f ? std::min(1.0f, 0.6f * dt / length) : 0.0f;
                        physical.north_m += dn * scale;
                        physical.east_m += de * scale;
                        physical.down_m += dd * scale;
                    }
                }
                current.in_air = origin.down_m - physical.down_m > 0.03f;
                if (landing && !*current.in_air && !never_land)
                {
                    if (!grounded_since) grounded_since = now;
                    if (now - *grounded_since >= std::chrono::milliseconds(500)) current.armed = false;
                }
                current.position = physical;
                current.velocity = LocalVelocity{};
                if (dt > 0.0f)
                {
                    current.velocity = LocalVelocity
                    {
                        (physical.north_m - before.north_m) / dt,
                        (physical.east_m - before.east_m) / dt,
                        (physical.down_m - before.down_m) / dt
                    };
                }
                if (missing_motion)
                {
                    current.position.reset();
                    current.velocity.reset();
                }
                if (corrupt_motion && current.position)
                    current.position->north_m = std::numeric_limits<float>::quiet_NaN();
                if (jump_frame && current.position) current.position->north_m += 100.0f;
                if (!stale_motion) current.motion_received_at = now;
                current.attitude_received_at = now;
                current.health_received_at = now;
                current.armed_received_at = now;
                current.in_air_received_at = now;
                current.mode_received_at = now;
            }
    };

    struct Fixture
    {
        FakeVehicle vehicle;
        TimePoint now{};
        MissionConfig config;
        bool cancelled{};
        std::function<void()> on_tick;
        std::function<void(const std::string&)> on_report;

        Fixture()
        {
            config.hover_s = 0.1f;
            config.ready_timeout = std::chrono::milliseconds(800);
            config.transition_timeout = std::chrono::milliseconds(600);
            config.travel_timeout = std::chrono::milliseconds(6000);
            config.landing_timeout = std::chrono::milliseconds(5000);
            config.prestream_duration = std::chrono::milliseconds(1000);
            config.settle_duration = std::chrono::milliseconds(100);
            config.telemetry_max_age = std::chrono::milliseconds(300);
            config.poll_interval = std::chrono::milliseconds(50);
        }

        MissionResult run()
        {
            MissionHooks hooks
            {
                [this] { return now; },
                [this](std::chrono::milliseconds duration)
                {
                    now += duration;
                    vehicle.advance(duration, now);
                    if (on_tick) on_tick();
                },
                [this] { return cancelled; },
                [this](const std::string& text)
                {
                    if (on_report) on_report(text);
                }
            };
            FlightMission mission(vehicle, hooks);
            return mission.run(config);
        }
    };

    void rejects_options(const std::vector<std::string>& args)
    {
        bool rejected = false;
        try { (void)parse_options(args); }
        catch (const std::invalid_argument&) { rejected = true; }
        expect(rejected, "CLI accepted an invalid or unconfirmed request");
    }
}

int main()
{
    const std::vector<std::pair<std::string, std::function<void()>>> tests
    {
        {"hover flight and disarming without GPS fields", []
        {
            Fixture f;
            const auto result = f.run();
            expect(result.success && result.landing_confirmed, result.message);
            expect(f.vehicle.arm_calls == 1 && f.vehicle.land_calls == 1, "Unexpected command count");
            expect(f.vehicle.events[0] == "target" && f.vehicle.events[1] == "offboard"
                && f.vehicle.events[2] == "arm", "Incorrect control preparation order");
        }},
        {"route offsets use launch position and return to launch NE", []
        {
            Fixture f;
            f.config.route = {{1.0f, 0.0f}, {1.0f, 1.0f}};
            const auto result = f.run();
            expect(result.success, result.message);
            expect(f.vehicle.targets.size() == 5, "Incorrect route target count");
            expect(f.vehicle.targets[2].position.north_m == 11.0f, "Offset treated as absolute position");
            expect(f.vehicle.targets[3].position.east_m == -3.0f, "East offset incorrect");
            expect(f.vehicle.targets.back().position.north_m == 10.0f
                && f.vehicle.targets.back().position.down_m == 4.0f, "Return/height incorrect");
        }},
        {"missing motion blocks arming", []
        {
            Fixture f;
            f.vehicle.missing_motion = true;
            f.vehicle.current.position.reset();
            const auto result = f.run();
            expect(!result.success && f.vehicle.arm_calls == 0, "Armed without local motion");
        }},
        {"invalid local health blocks arming", []
        {
            Fixture f;
            f.vehicle.current.local_position_ok = false;
            expect(!f.run().success && f.vehicle.arm_calls == 0, "Armed without local health");
        }},
        {"nonfinite coordinates block readiness", []
        {
            Fixture f;
            f.vehicle.corrupt_motion = true;
            f.vehicle.current.position->north_m = std::numeric_limits<float>::quiet_NaN();
            expect(!f.run().success && f.vehicle.arm_calls == 0, "Armed using NaN position");
        }},
        {"unknown flight mode blocks arming", []
        {
            Fixture f;
            f.vehicle.current.flight_mode = FlightMode::Unknown;
            expect(!f.run().success && f.vehicle.arm_calls == 0, "Armed without a known mode");
        }},
        {"future telemetry timestamp is rejected", []
        {
            FakeVehicle vehicle;
            vehicle.current.motion_received_at = TimePoint{} + std::chrono::seconds(1);
            expect(!local_readiness_problem(vehicle.current, TimePoint{}, std::chrono::seconds(3)).empty(),
                   "Accepted a future receipt timestamp");
        }},
        {"already armed aircraft is rejected without landing it", []
        {
            Fixture f;
            f.vehicle.current.armed = true;
            expect(!f.run().success && f.vehicle.arm_calls == 0 && f.vehicle.land_calls == 0,
                   "Interfered with an already armed aircraft");
        }},
        {"stale local stream during ascent triggers landing", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.arm_calls) f.vehicle.stale_motion = true;
            };
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed && f.vehicle.land_calls == 1, result.message);
        }},
        {"nonfinite update during ascent triggers landing", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.arm_calls) f.vehicle.corrupt_motion = true;
            };
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed, result.message);
        }},
        {"mode takeover is not counteracted with landing", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.current.in_air.value_or(false)) f.vehicle.current.flight_mode = FlightMode::Hold;
            };
            expect(!f.run().success && f.vehicle.land_calls == 0, "Overrode mode takeover");
        }},
        {"lost link cannot be reported as confirmed landing", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.arm_calls) f.vehicle.current.connected = false;
            };
            const auto result = f.run();
            expect(!result.success && !result.landing_confirmed && f.vehicle.land_calls == 0,
                   "Claimed recovery through a lost connection");
        }},
        {"cancellation during hover lands", []
        {
            Fixture f;
            f.on_report = [&](const std::string& text)
            {
                if (text.find("Hovering at") != std::string::npos) f.cancelled = true;
            };
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed, result.message);
        }},
        {"unreachable target times out and recovers", []
        {
            Fixture f;
            f.vehicle.freeze_motion = true;
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed, result.message);
        }},
        {"ambiguous arming ACK still attempts recovery", []
        {
            Fixture f;
            f.vehicle.fail_arm_ack = true;
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed && f.vehicle.land_calls == 1, result.message);
        }},
        {"landing ACK alone is not completion", []
        {
            Fixture f;
            f.vehicle.never_land = true;
            const auto result = f.run();
            expect(!result.success && !result.landing_confirmed, "Mistook ACK for landing completion");
        }},
        {"invalid route is rejected before any flight command", []
        {
            Fixture f;
            f.config.route = {{100.0f, 0.0f}};
            expect(!f.run().success && f.vehicle.targets.empty() && f.vehicle.arm_calls == 0,
                   "Issued commands for an invalid route");
        }},
        {"disarmed preparation cancellation cleans up Offboard", []
        {
            Fixture f;
            f.on_report = [&](const std::string& text)
            {
                if (text.find("Requesting normal arming") != std::string::npos) f.cancelled = true;
            };
            expect(!f.run().success && f.vehicle.arm_calls == 0 && f.vehicle.stop_calls == 1,
                   "Failed to clean up disarmed Offboard mode");
        }},
        {"local frame jump aborts flight", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.current.in_air.value_or(false)) f.vehicle.jump_frame = true;
            };
            const auto result = f.run();
            expect(!result.success && result.landing_confirmed, result.message);
        }},
        {"readiness can recover from Land mode before arming", []
        {
            Fixture f;
            f.vehicle.current.flight_mode = FlightMode::Land;
            f.vehicle.current.armable = false;
            expect(f.run().success, "Did not prepare Offboard before checking arming readiness");
        }},
        {"cancellation before start sends no arm or land", []
        {
            Fixture f;
            f.cancelled = true;
            expect(!f.run().success && f.vehicle.arm_calls == 0 && f.vehicle.land_calls == 0,
                   "Issued a flight command after preflight cancellation");
        }},
        {"mode takeover during landing is respected", []
        {
            Fixture f;
            f.on_tick = [&]
            {
                if (f.vehicle.land_calls) f.vehicle.current.flight_mode = FlightMode::Hold;
            };
            const auto result = f.run();
            expect(!result.success && !result.landing_confirmed && f.vehicle.land_calls == 1,
                   "Counteracted takeover during landing");
        }},
        {"Offboard rejection never arms", []
        {
            Fixture f;
            f.vehicle.fail_offboard = true;
            expect(!f.run().success && f.vehicle.arm_calls == 0, "Armed after Offboard rejection");
        }},
        {"CLI defaults to observation", []
        {
            const auto o = parse_options({"udpin://0.0.0.0:14540"});
            expect(o.mode == RunMode::Observe && !o.execute, "CLI default can fly");
        }},
        {"CLI rejects flight without explicit execution", []
        {
            rejects_options({"udpin://0.0.0.0:14540", "--mode", "hover"});
        }},
        {"CLI rejects NaN, infinity, trailing junk, and missing values", []
        {
            for (const auto& value : {"nan", "inf", "1m"})
                rejects_options({"udpin://0.0.0.0:14540", "--height", value});
            rejects_options({"udpin://0.0.0.0:14540", "--height"});
        }},
        {"CLI accepts multiple finite local offsets", []
        {
            const auto o = parse_options({"udpin://0.0.0.0:14540", "--mode", "route", "--execute",
                                          "--offset", "1,0", "--offset", "0,1"});
            expect(o.mission.route.size() == 2, "Route parsing lost offsets");
        }},
        {"CLI separates observation flags from flight flags", []
        {
            rejects_options({"udpin://0.0.0.0:14540", "--execute"});
            rejects_options({"udpin://0.0.0.0:14540", "--offset", "1,0"});
            expect(parse_options({"--help"}).help, "Help requires an aircraft");
        }}
    };

    int failed = 0;
    for (const auto& [name, test] : tests)
    {
        try
        {
            test();
            std::cout << "PASS: " << name << '\n';
        }
        catch (const std::exception& error)
        {
            ++failed;
            std::cerr << "FAIL: " << name << ": " << error.what() << '\n';
        }
    }
    std::cout << (tests.size() - static_cast<std::size_t>(failed)) << '/' << tests.size() << " tests passed\n";
    return failed == 0 ? 0 : 1;
}
