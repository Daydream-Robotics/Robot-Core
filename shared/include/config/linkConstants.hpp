#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

namespace drivetrain {

enum class Type : std::uint8_t { Differential, HDrive, XDrive };
enum class Layout : std::uint8_t { Arcade, Tank, Holonomic };
struct Group { std::uint8_t count; std::array<std::int8_t, 8> ports; };
struct Configuration { Type type; Layout layout; std::uint8_t groupCount; std::array<Group, 4> groups; };

inline constexpr Configuration CONFIG{
    Type::Differential, Layout::Arcade, 2,
    {{{3, {-14, -12, -13}}, {3, {17, 18, 19}}, {}, {}}}
};

constexpr bool valid(const Configuration& config, std::uint8_t imuPort,
                     std::uint8_t parallelPort, std::uint8_t perpendicularPort) {
    std::size_t expected = 0;
    switch (config.type) {
        case Type::Differential:
            expected = 2;
            if (config.layout != Layout::Arcade && config.layout != Layout::Tank) return false;
            break;
        case Type::HDrive:
            expected = 3;
            if (config.layout != Layout::Holonomic) return false;
            break;
        case Type::XDrive:
            expected = 4;
            if (config.layout != Layout::Holonomic) return false;
            break;
        default: return false;
    }
    if (config.groupCount != expected) return false;
    bool used[22]{};
    for (auto port : {imuPort, parallelPort, perpendicularPort}) {
        if (port == 0 || port > 21 || used[port]) return false;
        used[port] = true;
    }
    for (std::size_t slot = 0; slot < config.groups.size(); ++slot) {
        const auto& group = config.groups[slot];
        if (slot < expected ? group.count == 0 || group.count > group.ports.size() : group.count != 0) return false;
        for (std::size_t index = 0; index < group.ports.size(); ++index) {
            const int port = group.ports[index];
            if (index >= group.count) { if (port != 0) return false; continue; }
            const int absolute = port < 0 ? -port : port;
            if (absolute == 0 || absolute > 21 || used[absolute]) return false;
            used[absolute] = true;
        }
    }
    return true;
}
} // namespace drivetrain

inline constexpr int IMU_PORT = 1;
inline constexpr int PARALLEL_TRACKING_WHEEL_PORT = 6;
inline constexpr int PERPENDICULAR_TRACKING_WHEEL_PORT = 10;
static_assert(drivetrain::valid(drivetrain::CONFIG, IMU_PORT, PARALLEL_TRACKING_WHEEL_PORT,
                                PERPENDICULAR_TRACKING_WHEEL_PORT), "Invalid drivetrain wiring or layout");
