#include "vrpn_pose.hpp"

#include <vrpn_Connection.h>
#include <vrpn_Shared.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <thread>

namespace mocap {
namespace {

struct Reader {
    vrpn_Connection &connection;
    const std::function<void(const VrpnPose &)> &on_pose;
};

int VRPN_CALLBACK receive_pose(void *context, vrpn_HANDLERPARAM message)
{
    // VRPN Pos_Quat is a sensor ID, alignment padding, XYZ and XYZW.
    if (message.payload_len != 64) {
        return 0;
    }
    auto &reader = *static_cast<Reader *>(context);
    const auto *name = reader.connection.sender_name(message.sender);
    if (!name || !*name) {
        return 0;
    }
    auto *buffer = message.buffer;
    vrpn_int32 sensor, padding;
    vrpn_unbuffer(&buffer, &sensor);
    vrpn_unbuffer(&buffer, &padding);
    if (sensor < 0 || message.msg_time.tv_sec < 0) {
        return 0;
    }
    VrpnPose pose{name, sensor, static_cast<std::uint64_t>(message.msg_time.tv_sec) *
                                    1000000 + message.msg_time.tv_usec, {}, {}};
    for (auto &value : pose.position) {
        vrpn_unbuffer(&buffer, &value);
        if (!std::isfinite(value)) {
            return 0;
        }
    }
    for (auto &value : pose.orientation_xyzw) {
        vrpn_unbuffer(&buffer, &value);
        if (!std::isfinite(value)) {
            return 0;
        }
    }
    reader.on_pose(pose);
    return 0;
}

} // namespace

void read_vrpn(const std::string &address,
               const std::function<bool()> &stop,
               const std::function<void(bool)> &on_connection,
               const std::function<void(const VrpnPose &)> &on_pose,
               const std::function<void()> &on_tick)
{
    using namespace std::chrono_literals;
    const std::string endpoint = "tcp://" + address;
    auto release = [](vrpn_Connection *connection) { connection->removeReference(); };
    std::unique_ptr<vrpn_Connection, decltype(release)> connection(
        vrpn_get_connection_by_name(endpoint.c_str()), release);
    if (!connection) {
        return;
    }
    Reader reader{*connection, on_pose};
    const auto type = connection->register_message_type("vrpn_Tracker Pos_Quat");
    if (type < 0 || connection->register_handler(type, receive_pose, &reader)) {
        throw std::runtime_error("Could not register VRPN pose callback");
    }
    const auto deadline = std::chrono::steady_clock::now() + 4s;
    bool connected = false;
    const timeval timeout{0, 500};
    while (!stop() && connection->doing_okay()) {
        connection->mainloop(&timeout);
        if (on_tick) {
            on_tick();
        }
        if (connection->connected()) {
            if (!connected) {
                connected = true;
                on_connection(true);
            }
        } else if (connected || std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(500us);
    }
    if (connected) {
        on_connection(false);
    }
}

} // namespace mocap
