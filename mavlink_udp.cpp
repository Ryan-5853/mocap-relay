#include "mavlink_udp.hpp"
#include "rate_window.hpp"

#define MAVLINK_COMM_NUM_BUFFERS 1
#include <common/mavlink.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>

namespace mocap {
namespace {

using Quaternion = std::array<double, 4>;
constexpr double half_root_two = 0.7071067811865475244;
constexpr Quaternion identity{1, 0, 0, 0};
constexpr Quaternion flip_yz{0, 1, 0, 0};
constexpr Quaternion enu_to_ned{0, half_root_two, half_root_two, 0};
constexpr Quaternion y_up_to_frd{-half_root_two, half_root_two, 0, 0};
constexpr float unknown = std::numeric_limits<float>::quiet_NaN();

Quaternion multiply(const Quaternion &a, const Quaternion &b)
{
    const auto [w, x, y, z] = a;
    const auto [v, i, j, k] = b;
    return {w*v - x*i - y*j - z*k, w*i + x*v + y*k - z*j,
            w*j - x*k + y*v + z*i, w*k + x*j - y*i + z*v};
}

Quaternion inverse_rotation(Quaternion q)
{
    return {q[0], -q[1], -q[2], -q[3]};
}

struct WorldRotation {
    Quaternion q;
    bool north_aligned;
};

WorldRotation world_rotation(WorldAxes axes)
{
    switch (axes) {
    case WorldAxes::ned: return {identity, true};
    case WorldAxes::enu: return {enu_to_ned, true};
    case WorldAxes::frd: return {identity, false};
    case WorldAxes::flu: return {flip_yz, false};
    case WorldAxes::x_forward_y_up_z_right: return {y_up_to_frd, false};
    }
    return {identity, false};
}

Quaternion body_rotation(BodyAxes axes)
{
    switch (axes) {
    case BodyAxes::frd: return identity;
    case BodyAxes::flu: return flip_yz;
    case BodyAxes::x_forward_y_up_z_right: return y_up_to_frd;
    }
    return identity;
}

int open_socket(const sockaddr_storage &address)
{
    const int family = address.ss_family;
    const int fd = socket(family, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "UDP socket");
    }
    // Binding the local port keeps it stable for heartbeats and TIMESYNC.
    // Unconnected UDP also permits saving routes before the PX4 host comes online.
    int result;
    if (family == AF_INET) {
        sockaddr_in local{};
        local.sin_family = AF_INET;
        result = bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local));
    } else {
        sockaddr_in6 local{};
        local.sin6_family = AF_INET6;
        result = bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local));
    }
    if (result < 0) {
        const int error = errno;
        close(fd);
        throw std::system_error(error, std::generic_category(), "UDP bind");
    }
    return fd;
}

} // namespace

Px4Pose to_px4_pose(std::uint64_t timestamp_us,
                   const std::array<double, 3> &position,
                   const std::array<double, 4> &orientation_xyzw,
                   MocapTransform transform)
{
    const auto [x, y, z, w] = orientation_xyzw;
    const auto [world, north_aligned] = world_rotation(transform.world);
    const auto scale = transform.unit == PositionUnit::millimeters ? 0.001 : 1.0;
    const auto point = multiply(multiply(world, {0, position[0], position[1], position[2]}),
                                inverse_rotation(world));
    const auto orientation =
        multiply(multiply(world, {w, x, y, z}), inverse_rotation(body_rotation(transform.body)));
    return {timestamp_us, {point[1] * scale, point[2] * scale, point[3] * scale},
            orientation, north_aligned};
}

struct MavlinkUdpSender::Impl {
    sockaddr_storage address{};
    socklen_t address_size = 0;
    int fd = -1;
    std::uint8_t system_id;
    std::uint8_t component_id;
    mavlink_status_t outgoing{}, incoming{};
    mavlink_message_t packet{};
    std::chrono::steady_clock::time_point next_heartbeat{}, next_receive{};
    std::atomic<bool> tx_ok{false};
    std::atomic<std::uint64_t> sent_packets{0};
    std::atomic<std::uint64_t> last_tx_us{0};
    std::atomic<std::uint64_t> received_packets{0};
    std::atomic<std::uint64_t> last_rx_us{0};
    std::atomic<std::uint64_t> last_heartbeat_us{0};
    std::atomic<int> last_message_id{-1};
    mocap::RateWindow odometry_rate;
    std::uint16_t max_pose_rate_hz;
    std::chrono::steady_clock::time_point last_pose_sent{};

    Impl(const std::string &ip, std::uint16_t port, std::uint8_t system, std::uint8_t component,
         std::uint16_t max_pose_rate)
        : system_id(system), component_id(component), max_pose_rate_hz(max_pose_rate)
    {
        if (!port || !system || !component || max_pose_rate > 400) {
            throw std::invalid_argument("Invalid UDP port, MAVLink sender ID, or pose rate");
        }
        auto &v4 = reinterpret_cast<sockaddr_in &>(address);
        if (inet_pton(AF_INET, ip.c_str(), &v4.sin_addr) == 1) {
            v4.sin_family = AF_INET;
            v4.sin_port = htons(port);
            address_size = sizeof(v4);
        } else {
            auto &v6 = reinterpret_cast<sockaddr_in6 &>(address);
            if (inet_pton(AF_INET6, ip.c_str(), &v6.sin6_addr) != 1) {
                throw std::invalid_argument("Invalid UDP IP address");
            }
            v6.sin6_family = AF_INET6;
            v6.sin6_port = htons(port);
            address_size = sizeof(v6);
        }
        fd = open_socket(address);
    }

    ~Impl() { close(fd); }

    bool send(const mavlink_message_t &message) noexcept
    {
        std::uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        const auto size = mavlink_msg_to_send_buffer(buffer, &message);
        const bool sent = sendto(fd, buffer, size, MSG_DONTWAIT,
            reinterpret_cast<const sockaddr *>(&address), address_size) == size;
        tx_ok.store(sent, std::memory_order_relaxed);
        if (sent) {
            sent_packets.fetch_add(1, std::memory_order_relaxed);
            last_tx_us.store(std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count(),
                std::memory_order_relaxed);
        }
        return sent;
    }

    bool is_peer(const sockaddr_storage &source) const noexcept
    {
        if (source.ss_family != address.ss_family) {
            return false;
        }
        if (source.ss_family == AF_INET) {
            const auto &a = reinterpret_cast<const sockaddr_in &>(source);
            const auto &b = reinterpret_cast<const sockaddr_in &>(address);
            return a.sin_port == b.sin_port && a.sin_addr.s_addr == b.sin_addr.s_addr;
        }
        const auto &a = reinterpret_cast<const sockaddr_in6 &>(source);
        const auto &b = reinterpret_cast<const sockaddr_in6 &>(address);
        return a.sin6_port == b.sin6_port &&
               std::memcmp(&a.sin6_addr, &b.sin6_addr, sizeof(a.sin6_addr)) == 0;
    }
};

MavlinkUdpSender::MavlinkUdpSender(const std::string &ip, std::uint16_t port,
                                   std::uint8_t system_id, std::uint8_t component_id,
                                   std::uint16_t max_pose_rate_hz)
    : impl_(std::make_unique<Impl>(ip, port, system_id, component_id, max_pose_rate_hz))
{}

MavlinkUdpSender::~MavlinkUdpSender() = default;

MavlinkLinkStatus MavlinkUdpSender::link_status() const noexcept
{
    const auto &link = *impl_;
    return {link.tx_ok.load(std::memory_order_relaxed),
            link.sent_packets.load(std::memory_order_relaxed),
            link.last_tx_us.load(std::memory_order_relaxed),
            link.received_packets.load(std::memory_order_relaxed),
            link.last_rx_us.load(std::memory_order_relaxed),
            link.last_heartbeat_us.load(std::memory_order_relaxed),
            link.last_message_id.load(std::memory_order_relaxed),
            link.odometry_rate.hertz()};
}

bool MavlinkUdpSender::send_pose(const Px4Pose &pose) noexcept
{
    auto &link = *impl_;
    const auto now = std::chrono::steady_clock::now();
    if (link.max_pose_rate_hz) {
        const auto minimum_interval = std::chrono::duration<double>(
            1.0 / link.max_pose_rate_hz);
        if (link.last_pose_sent != std::chrono::steady_clock::time_point{} &&
            now - link.last_pose_sent < minimum_interval) {
            return false;
        }
    }
    constexpr auto largest_float = std::numeric_limits<float>::max();
    if (!pose.timestamp_us || !std::all_of(pose.position_m.begin(), pose.position_m.end(),
        [largest_float](double value) { return std::abs(value) <= largest_float; })) {
        return false;
    }
    const auto [w, x, y, z] = pose.orientation_wxyz;
    const auto norm = std::hypot(std::hypot(w, x), std::hypot(y, z));
    if (!std::isfinite(norm) || norm < 1e-9) {
        return false;
    }
    const float quaternion[] = {float(w/norm), float(x/norm), float(y/norm), float(z/norm)};
    const float covariance[21] = {unknown};
    const auto &p = pose.position_m;
    mavlink_message_t message{};
    mavlink_msg_odometry_pack_status(
        link.system_id, link.component_id, &link.outgoing, &message,
        pose.timestamp_us, pose.north_aligned ? MAV_FRAME_LOCAL_NED : MAV_FRAME_LOCAL_FRD,
        MAV_FRAME_BODY_FRD, p[0], p[1], p[2], quaternion, unknown, unknown, unknown,
        unknown, unknown, unknown, covariance, covariance, pose.reset_counter,
        MAV_ESTIMATOR_TYPE_VISION, 0);
    if (!link.send(message)) {
        return false;
    }
    link.last_pose_sent = now;
    link.odometry_rate.record(now);
    return true;
}

void MavlinkUdpSender::service() noexcept
{
    using namespace std::chrono;
    auto &link = *impl_;
    const auto now = steady_clock::now();
    if (now >= link.next_heartbeat) {
        mavlink_message_t message{};
        mavlink_msg_heartbeat_pack_status(link.system_id, link.component_id, &link.outgoing,
            &message, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        link.send(message);
        link.next_heartbeat = now + seconds(1);
    }
    if (now < link.next_receive) {
        return;
    }
    link.next_receive = now + milliseconds(2);
    for (int datagram = 0; datagram < 4; ++datagram) {
        std::uint8_t buffer[2048];
        sockaddr_storage source{};
        socklen_t source_size = sizeof(source);
        const auto size = recvfrom(link.fd, buffer, sizeof(buffer), MSG_DONTWAIT,
            reinterpret_cast<sockaddr *>(&source), &source_size);
        if (size <= 0) {
            break;
        }
        if (!link.is_peer(source)) {
            continue;
        }
        for (ssize_t i = 0; i < size; ++i) {
            mavlink_message_t message{};
            if (mavlink_frame_char_buffer(&link.packet, &link.incoming, buffer[i], &message,
                                          nullptr) != MAVLINK_FRAMING_OK) {
                continue;
            }
            const auto timestamp_us = duration_cast<microseconds>(
                system_clock::now().time_since_epoch()).count();
            link.received_packets.fetch_add(1, std::memory_order_relaxed);
            link.last_rx_us.store(timestamp_us, std::memory_order_relaxed);
            link.last_message_id.store(message.msgid, std::memory_order_relaxed);
            if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                link.last_heartbeat_us.store(timestamp_us, std::memory_order_relaxed);
                continue;
            }
            if (message.msgid != MAVLINK_MSG_ID_TIMESYNC) {
                continue;
            }
            mavlink_timesync_t request{};
            mavlink_msg_timesync_decode(&message, &request);
            if (request.tc1 != 0 ||
                (request.target_system && request.target_system != link.system_id) ||
                (request.target_component && request.target_component != link.component_id)) {
                continue;
            }
            const auto timestamp = duration_cast<nanoseconds>(system_clock::now().time_since_epoch());
            mavlink_msg_timesync_pack_status(link.system_id, link.component_id, &link.outgoing,
                &message, timestamp.count(), request.ts1, message.sysid, message.compid);
            link.send(message);
        }
    }
}

} // namespace mocap
