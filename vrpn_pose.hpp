#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

namespace mocap {

struct VrpnPose {
    std::string_view tracker;
    int sensor;
    std::uint64_t timestamp_us;
    std::array<double, 3> position;
    std::array<double, 4> orientation_xyzw;
};

// Callbacks run on the calling thread. The tracker view is valid within on_pose.
// Bare host:port addresses use VRPN's direct TCP transport.
void read_vrpn(const std::string &address,
               const std::function<bool()> &stop,
               const std::function<void(bool)> &on_connection,
               const std::function<void(const VrpnPose &)> &on_pose,
               const std::function<void()> &on_tick = {});

} // namespace mocap
