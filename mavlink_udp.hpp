#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

namespace mocap {

enum class PositionUnit { millimeters, meters };
enum class WorldAxes { ned, enu, frd, flu, x_forward_y_up_z_right };
enum class BodyAxes { frd, flu, x_forward_y_up_z_right };

struct MocapTransform {
    PositionUnit unit;
    WorldAxes world;
    BodyAxes body;
};

struct Px4Pose {
    std::uint64_t timestamp_us; // Unix microseconds, on the sender's clock
    std::array<double, 3> position_m;
    std::array<double, 4> orientation_wxyz; // body FRD to the local frame
    bool north_aligned = false; // true for NED, false for local FRD
    std::uint8_t reset_counter = 0;
};

struct MavlinkLinkStatus {
    bool tx_ok;
    std::uint64_t sent_packets;
    std::uint64_t last_tx_us;
    std::uint64_t received_packets;
    std::uint64_t last_rx_us;
    std::uint64_t last_heartbeat_us;
    int last_message_id;
    double odometry_rate_hz;
};

Px4Pose to_px4_pose(std::uint64_t timestamp_us,
                   const std::array<double, 3> &position,
                   const std::array<double, 4> &orientation_xyzw,
                   MocapTransform transform);

class MavlinkUdpSender {
public:
    MavlinkUdpSender(const std::string &ip, std::uint16_t port,
                     std::uint8_t system_id = 245, std::uint8_t component_id = 197,
                     std::uint16_t max_pose_rate_hz = 0);
    ~MavlinkUdpSender();
    MavlinkUdpSender(const MavlinkUdpSender &) = delete;
    MavlinkUdpSender &operator=(const MavlinkUdpSender &) = delete;

    // Use from one thread. Sends one datagram, dropping it if the socket blocks.
    bool send_pose(const Px4Pose &pose) noexcept;
    // Call regularly on the same thread for heartbeats and PX4 TIMESYNC replies.
    void service() noexcept;
    MavlinkLinkStatus link_status() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mocap
