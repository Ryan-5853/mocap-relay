#include <vrpn_Connection.h>
#include <vrpn_Shared.h>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {

int VRPN_CALLBACK receive_pose(void *context, vrpn_HANDLERPARAM message)
{
    if (message.payload_len != 64) {
        return 0;
    }

    auto *connection = static_cast<vrpn_Connection *>(context);
    const char *name = connection->sender_name(message.sender);
    if (!name || !*name) {
        return 0;
    }

    const char *buffer = message.buffer;
    vrpn_int32 sensor, padding;
    vrpn_unbuffer(&buffer, &sensor);
    vrpn_unbuffer(&buffer, &padding);
    if (sensor < 0) {
        return 0;
    }

    double pose[7];
    for (double &value : pose) {
        vrpn_unbuffer(&buffer, &value);
        if (!std::isfinite(value)) {
            return 0;
        }
    }

    // Encode the sender bytes so embedded tabs or non-UTF-8 names are safe.
    constexpr char hex[] = "0123456789abcdef";
    std::string sender;
    for (const unsigned char ch : std::string(name)) {
        sender += hex[ch >> 4];
        sender += hex[ch & 15];
    }
    const auto timestamp_us = static_cast<long long>(message.msg_time.tv_sec) *
                                  1000000LL +
                              message.msg_time.tv_usec;
    std::cout << "POSE\t" << sender << '\t' << sensor << '\t' << timestamp_us;
    for (const double value : pose) {
        std::cout << '\t' << value;
    }
    std::cout << '\n' << std::flush;
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    using namespace std::chrono_literals;
    if (argc != 2) {
        std::cerr << "Usage: vrpn-reader host:port\n";
        return 2;
    }
    std::cout << std::setprecision(17);
    const std::string address = std::string("tcp://") + argv[1];
    auto *connection = vrpn_get_connection_by_name(address.c_str());
    if (!connection) {
        return 1;
    }
    const auto type = connection->register_message_type("vrpn_Tracker Pos_Quat");
    if (type < 0 || connection->register_handler(type, receive_pose, connection)) {
        connection->removeReference();
        return 1;
    }

    const auto deadline = std::chrono::steady_clock::now() + 4s;
    bool connected = false;
    while (connection->doing_okay()) {
        connection->mainloop();
        if (connection->connected()) {
            if (!connected) {
                connected = true;
                std::cout << "CONNECTED\n" << std::flush;
            }
        } else if (connected || std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(1ms);
    }
    connection->removeReference();
    return 1;
}
