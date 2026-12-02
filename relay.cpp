#include "mavlink_udp.hpp"
#include "rate_window.hpp"
#include "vrpn_pose.hpp"

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <arpa/inet.h>
#include <unistd.h>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <climits>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <system_error>
#include <thread>

namespace {

using namespace std::chrono;
using namespace std::chrono_literals;
using json = nlohmann::json;
using mocap::BodyAxes;
using mocap::PositionUnit;
using mocap::WorldAxes;
using Tracker = std::pair<std::string, int>;
constexpr auto stream_period = 2500us;
constexpr auto stale_after = 1s;
const std::regex alias_pattern("[A-Za-z0-9][A-Za-z0-9_.-]{0,63}");

const std::map<std::string, PositionUnit> units{
    {"mm", PositionUnit::millimeters}, {"m", PositionUnit::meters}};
const std::map<std::string, WorldAxes> worlds{
    {"ned", WorldAxes::ned}, {"enu", WorldAxes::enu}, {"frd", WorldAxes::frd},
    {"flu", WorldAxes::flu}, {"x-forward-y-up-z-right", WorldAxes::x_forward_y_up_z_right}};
const std::map<std::string, BodyAxes> body_axes{
    {"frd", BodyAxes::frd}, {"flu", BodyAxes::flu},
    {"x-forward-y-up-z-right", BodyAxes::x_forward_y_up_z_right}};

struct HttpError : std::runtime_error {
    int status;
    HttpError(int status, const std::string &message) : std::runtime_error(message), status(status) {}
};

struct Output {
    std::string ip;
    int port;
    int system_id;
    int component_id;
    int rate_hz;
    mocap::MocapTransform transform;
    json config;
};

struct Binding {
    Tracker tracker;
    std::optional<Output> output;
};

using Bindings = std::map<std::string, Binding>;
using Destination = std::pair<std::string, int>;

std::string read_file(const std::filesystem::path &path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("Cannot read " + path.string());
    }
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

int integer(const json &value, int min, int max)
{
    if (!value.is_number_integer() || value < min || value > max) {
        throw std::invalid_argument("数字超出有效范围");
    }
    return value.get<int>();
}

std::string canonical_ip(const std::string &ip)
{
    for (int family : {AF_INET, AF_INET6}) {
        in6_addr address{};
        char formatted[INET6_ADDRSTRLEN];
        if (inet_pton(family, ip.c_str(), &address) == 1 &&
            inet_ntop(family, &address, formatted, sizeof(formatted))) {
            if (family == AF_INET6 && IN6_IS_ADDR_V4MAPPED(&address)) {
                inet_ntop(AF_INET, &address.s6_addr[12], formatted, sizeof(formatted));
            }
            return formatted;
        }
    }
    throw std::invalid_argument("请输入有效的飞控 IPv4 或 IPv6 地址");
}

Output parse_output(const json &value)
{
    if (!value.is_object()) {
        throw std::invalid_argument("MAVLink 配置须为对象");
    }
    auto ip = canonical_ip(value.at("host").get<std::string>());
    const auto port = integer(value.at("port"), 1, 65535);
    const auto system = integer(value.value("system_id", json(245)), 1, 255);
    const auto component = integer(value.value("component_id", json(197)), 1, 255);
    const auto rate = integer(value.value("rate_hz", json(400)), 1, 400);
    const auto unit = value.at("position_unit").get<std::string>();
    const auto world = value.at("world_frame").get<std::string>();
    const auto body = value.at("body_frame").get<std::string>();
    if (!units.count(unit) || !worlds.count(world) || !body_axes.count(body)) {
        throw std::invalid_argument("请选择有效的长度单位、场地坐标和刚体坐标");
    }
    json canonical{{"host", ip}, {"port", port}, {"system_id", system},
                   {"component_id", component}, {"position_unit", unit},
                   {"world_frame", world}, {"body_frame", body}, {"rate_hz", rate}};
    return {std::move(ip), port, system, component, rate,
            {units.at(unit), worlds.at(world), body_axes.at(body)}, std::move(canonical)};
}

Binding parse_binding(const json &value, const Binding *previous = nullptr)
{
    if (!value.is_object() || !value.contains("tracker") || !value.contains("sensor") ||
        value.size() != 2 + std::size_t(value.contains("mavlink"))) {
        throw std::invalid_argument("需要 tracker 和 sensor，可选 mavlink");
    }
    const auto tracker = value.at("tracker").get<std::string>();
    if (tracker.empty() || tracker.size() > 1024 || tracker.find('\0') != std::string::npos) {
        throw std::invalid_argument("tracker 无效");
    }
    Binding binding{{tracker, integer(value.at("sensor"), 0, INT_MAX)}, std::nullopt};
    if (value.contains("mavlink")) {
        if (!value["mavlink"].is_null()) {
            binding.output = parse_output(value["mavlink"]);
        }
    } else if (previous) {
        binding.output = previous->output;
    }
    return binding;
}

json binding_json(const Binding &binding)
{
    json result{{"tracker", binding.tracker.first}, {"sensor", binding.tracker.second}};
    if (binding.output) {
        result["mavlink"] = binding.output->config;
    }
    return result;
}

Bindings load_bindings(const std::filesystem::path &path)
{
    Bindings bindings;
    if (!std::filesystem::exists(path)) {
        return bindings;
    }
    const auto saved = json::parse(read_file(path));
    if (!saved.is_object()) {
        throw std::invalid_argument("Expected a binding object in " + path.string());
    }
    for (const auto &[name, value] : saved.items()) {
        if (!std::regex_match(name, alias_pattern)) {
            throw std::invalid_argument("Invalid alias in " + path.string());
        }
        bindings.emplace(name, parse_binding(value));
    }
    return bindings;
}

void save_bindings(const std::filesystem::path &path, const Bindings &bindings)
{
    auto saved = json::object();
    for (const auto &[alias, binding] : bindings) {
        saved[alias] = binding_json(binding);
    }
    const auto bytes = saved.dump(2) + '\n';
    std::string temp = path.string() + ".XXXXXX";
    const int fd = mkstemp(temp.data());
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "mkstemp");
    }
    std::size_t offset = 0;
    int error = 0;
    while (offset < bytes.size()) {
        const auto length = write(fd, bytes.data() + offset, bytes.size() - offset);
        if (length < 0 && errno == EINTR) {
            continue;
        }
        if (length <= 0) {
            error = length < 0 ? errno : EIO;
            break;
        }
        offset += length;
    }
    if (!error && fsync(fd) != 0) {
        error = errno;
    }
    if (close(fd) != 0 && !error) {
        error = errno;
    }
    if (!error && rename(temp.c_str(), path.c_str()) == 0) {
        return;
    }
    if (!error) {
        error = errno;
    }
    unlink(temp.c_str());
    throw std::system_error(error, std::generic_category(), "save bindings");
}

std::string tracker_name(std::string_view name)
{
    static constexpr std::string_view prefix = "vrpn-bytes:";
    try {
        if (name.substr(0, prefix.size()) != prefix) {
            json(name).dump();
            return std::string(name);
        }
    } catch (const json::type_error &) {
        // Encode names containing bytes that cannot be represented directly in JSON.
    }
    constexpr char hex[] = "0123456789abcdef";
    std::string escaped(prefix);
    for (const unsigned char byte : name) {
        escaped += hex[byte >> 4];
        escaped += hex[byte & 15];
    }
    return escaped;
}

struct Route {
    Tracker tracker;
    Output output;
    std::shared_ptr<mocap::MavlinkUdpSender> sender;
    std::uint8_t reset_counter;
};

using Routes = std::map<Destination, Route>;

std::shared_ptr<const Routes> make_routes(const Bindings &bindings, const Routes &current)
{
    auto routes = std::make_shared<Routes>();
    for (const auto &[alias, binding] : bindings) {
        if (!binding.output) {
            continue;
        }
        const auto &output = *binding.output;
        const Destination destination{output.ip, output.port};
        if (routes->count(destination)) {
            throw std::invalid_argument("同一飞控 UDP 地址只能绑定一个刚体");
        }
        const auto prior = current.find(destination);
        std::uint8_t reset_counter = 0;
        if (prior != current.end()) {
            reset_counter = prior->second.reset_counter;
            if (prior->second.tracker != binding.tracker || prior->second.output.config != output.config) {
                ++reset_counter;
            }
        }
        auto sender = prior != current.end() &&
                      prior->second.output.system_id == output.system_id &&
                      prior->second.output.component_id == output.component_id &&
                      prior->second.output.rate_hz == output.rate_hz
                          ? prior->second.sender
                          : std::make_shared<mocap::MavlinkUdpSender>(
                                output.ip, output.port, output.system_id, output.component_id,
                                output.rate_hz);
        routes->emplace(destination, Route{binding.tracker, output, std::move(sender), reset_counter});
    }
    return routes;
}

struct Sample {
    std::uint64_t timestamp_us;
    std::uint64_t received_at_us;
    std::array<double, 3> position;
    std::array<double, 4> quaternion;
    steady_clock::time_point received;
    std::uint64_t generation;
    std::shared_ptr<mocap::RateWindow> frequency;
};

struct State {
    Bindings bindings;
    std::map<Tracker, Sample> bodies;
    std::string source;
    bool connected = false;
    std::uint64_t generation = 0;
};

json body_json(const State &state, const Tracker &tracker,
               steady_clock::time_point now, bool include_stale)
{
    json body{{"tracker", tracker.first}, {"sensor", tracker.second},
              {"status", "waiting"}, {"pose", nullptr}, {"frequency_hz", 0}};
    if (const auto it = state.bodies.find(tracker); it != state.bodies.end()) {
        const auto &sample = it->second;
        body["frequency_hz"] = sample.frequency->hertz(now);
        const bool live = state.connected && sample.generation == state.generation &&
                          now - sample.received <= stale_after;
        body["status"] = live ? "live" : "stale";
        if (live || include_stale) {
            body["pose"] = {{"timestamp_us", sample.timestamp_us},
                            {"received_at_us", sample.received_at_us},
                            {"position", sample.position}, {"quaternion", sample.quaternion}};
        }
    }
    return body;
}

class Relay {
public:
    Relay(std::filesystem::path file, std::vector<std::string> sources)
        : binding_file_(std::move(file)), sources_(std::move(sources))
    {
        state_.bindings = load_bindings(binding_file_);
        state_.source = sources_.front();
        routes_ = make_routes(state_.bindings, {});
    }

    void read_sources()
    {
        std::size_t next = 0;
        while (!stopping_) {
            set_source(next);
            bool was_connected = false;
            try {
                mocap::read_vrpn(sources_[next], [this] { return stopping_.load(); },
                    [&](bool connected) {
                        was_connected |= connected;
                        set_connected(connected);
                    },
                    [this](const auto &pose) { receive(pose); },
                    [this] { service_outputs(); });
            } catch (const std::exception &error) {
                std::cerr << "VRPN: " << error.what() << '\n';
                set_connected(false);
            }
            next = was_connected ? 0 : (next + 1) % sources_.size();
            const auto retry = steady_clock::now() + (next == 0 ? 1s : 100ms);
            while (!stopping_ && steady_clock::now() < retry) {
                service_outputs();
                std::this_thread::sleep_for(10ms);
            }
        }
    }

    void stop()
    {
        stopping_ = true;
        changed_.notify_all();
    }

    bool stopping() const { return stopping_; }

    json change_binding(const std::string &alias, const json *payload)
    {
        std::lock_guard writes(config_mutex_);
        Bindings bindings;
        {
            std::lock_guard lock(mutex_);
            bindings = state_.bindings;
        }
        json changed = nullptr;
        if (payload) {
            const auto previous = bindings.find(alias);
            auto binding = parse_binding(*payload, previous == bindings.end() ? nullptr : &previous->second);
            {
                std::lock_guard lock(mutex_);
                const bool known = state_.bodies.count(binding.tracker) ||
                    std::any_of(bindings.begin(), bindings.end(), [&](const auto &entry) {
                        return entry.second.tracker == binding.tracker;
                    });
                if (!known) {
                    throw HttpError(404, "该刚体尚未被发现");
                }
            }
            changed = binding_json(binding);
            bindings.insert_or_assign(alias, std::move(binding));
        } else if (!bindings.erase(alias)) {
            throw HttpError(404, "别名不存在");
        }
        const auto routes = make_routes(bindings, *std::atomic_load(&routes_));
        save_bindings(binding_file_, bindings);
        {
            std::lock_guard lock(mutex_);
            state_.bindings = std::move(bindings);
            std::atomic_store(&routes_, routes);
            notify();
        }
        return {{"alias", alias}, {"binding", changed}};
    }

    json snapshot(bool include_bodies = false) const
    {
        State copy;
        {
            std::lock_guard lock(mutex_);
            copy = state_;
        }
        return snapshot(copy, include_bodies);
    }

    std::string stream_snapshot(std::uint64_t &revision, steady_clock::time_point earliest)
    {
        State copy;
        {
            std::unique_lock lock(mutex_);
            changed_.wait_for(lock, 100ms, [&] { return stopping_ || revision_ != revision; });
            if (steady_clock::now() < earliest) {
                changed_.wait_until(lock, earliest, [this] { return stopping_.load(); });
            }
            if (stopping_) {
                return {};
            }
            revision = revision_;
            copy = state_;
        }
        return snapshot(copy, false).dump();
    }

private:
    void set_source(std::size_t index)
    {
        std::lock_guard lock(mutex_);
        state_.source = sources_[index];
        ++state_.generation;
        notify();
    }

    void set_connected(bool connected)
    {
        std::lock_guard lock(mutex_);
        state_.connected = connected;
        std::clog << "VRPN " << (connected ? "connected to " : "disconnected from ")
                  << state_.source << '\n';
        notify();
    }

    void receive(const mocap::VrpnPose &pose)
    {
        const auto received = steady_clock::now();
        const auto timestamp = duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
        auto name = names_.lower_bound(pose.tracker);
        if (name == names_.end() || name->first != pose.tracker) {
            name = names_.emplace_hint(name, std::string(pose.tracker), tracker_name(pose.tracker));
        }
        const Tracker tracker{name->second, pose.sensor};
        // This path sends directly from the VRPN thread, before acquiring the web-state lock.
        const auto routes = std::atomic_load(&routes_);
        for (const auto &[destination, route] : *routes) {
            if (route.tracker == tracker) {
                auto output = mocap::to_px4_pose(timestamp, pose.position,
                    pose.orientation_xyzw, route.output.transform);
                output.reset_counter = route.reset_counter;
                route.sender->send_pose(output);
            }
        }
        std::lock_guard lock(mutex_);
        auto previous = state_.bodies.find(tracker);
        auto frequency = previous == state_.bodies.end()
            ? std::make_shared<mocap::RateWindow>() : previous->second.frequency;
        state_.bodies.insert_or_assign(tracker, Sample{pose.timestamp_us,
            static_cast<std::uint64_t>(timestamp), pose.position, pose.orientation_xyzw,
            received, state_.generation, frequency});
        frequency->record(received);
        if (std::any_of(state_.bindings.begin(), state_.bindings.end(), [&](const auto &entry) {
                return entry.second.tracker == tracker;
            })) {
            notify();
        }
    }

    void service_outputs() const
    {
        const auto routes = std::atomic_load(&routes_);
        for (const auto &[destination, route] : *routes) {
            route.sender->service();
        }
    }

    void notify()
    {
        ++revision_;
        changed_.notify_all();
    }

    json snapshot(const State &state, bool include_bodies) const
    {
        const auto now = steady_clock::now();
        auto poses = json::object();
        auto outputs = json::object();
        auto link_status = json::object();
        const auto routes = std::atomic_load(&routes_);
        const auto wall_now_us = duration_cast<microseconds>(
            system_clock::now().time_since_epoch()).count();
        for (const auto &[alias, binding] : state.bindings) {
            poses[alias] = body_json(state, binding.tracker, now, false);
            if (include_bodies && binding.output) {
                outputs[alias] = binding.output->config;
                const auto route = routes->find({binding.output->ip, binding.output->port});
                if (route != routes->end()) {
                    const auto status = route->second.sender->link_status();
                    const auto age_ms = [wall_now_us](std::uint64_t timestamp) -> json {
                        if (!timestamp || timestamp > static_cast<std::uint64_t>(wall_now_us)) {
                            return nullptr;
                        }
                        return (wall_now_us - timestamp) / 1000;
                    };
                    link_status[alias] = {
                        {"tx_ok", status.tx_ok}, {"sent_packets", status.sent_packets},
                        {"last_tx_age_ms", age_ms(status.last_tx_us)},
                        {"received_packets", status.received_packets},
                        {"last_rx_age_ms", age_ms(status.last_rx_us)},
                        {"last_heartbeat_age_ms", age_ms(status.last_heartbeat_us)},
                        {"last_message_id", status.last_message_id},
                        {"configured_rate_hz", binding.output->rate_hz},
                        {"odometry_rate_hz", status.odometry_rate_hz}
                    };
                }
            }
        }
        json result{{"source", {{"configured", sources_.front()}, {"endpoint", state.source},
                               {"connected", state.connected}}},
                    {"poses", std::move(poses)}};
        if (include_bodies) {
            std::set<Tracker> trackers;
            for (const auto &[key, sample] : state.bodies) {
                trackers.insert(key);
            }
            for (const auto &[alias, binding] : state.bindings) {
                trackers.insert(binding.tracker);
            }
            auto bodies = json::array();
            for (const auto &key : trackers) {
                bodies.push_back(body_json(state, key, now, true));
            }
            result["bodies"] = std::move(bodies);
            result["mavlink"] = std::move(outputs);
            result["mavlink_status"] = std::move(link_status);
        }
        return result;
    }

    const std::filesystem::path binding_file_;
    const std::vector<std::string> sources_;
    std::atomic<bool> stopping_{false};
    mutable std::mutex mutex_;
    std::mutex config_mutex_;
    std::condition_variable changed_;
    std::uint64_t revision_ = 0;
    State state_;
    std::map<std::string, std::string, std::less<>> names_;
    std::shared_ptr<const Routes> routes_;
};

void send_json(httplib::Response &response, const json &data, int status = 200)
{
    response.status = status;
    response.set_content(data.dump(), "application/json; charset=utf-8");
}

void binding_request(Relay &relay, const httplib::Request &request,
                     httplib::Response &response, bool remove)
{
    try {
        const std::string alias = request.matches[1];
        if (!std::regex_match(alias, alias_pattern)) {
            throw HttpError(400, "别名须为 1–64 个英文字母、数字、点、下划线或短横线，并以字母或数字开头");
        }
        if (request.has_header("Origin") &&
            request.get_header_value("Origin") != "http://" + request.get_header_value("Host")) {
            throw HttpError(403, "请从同一站点修改绑定");
        }
        if (remove) {
            send_json(response, relay.change_binding(alias, nullptr));
            return;
        }
        const auto type = request.get_header_value("Content-Type");
        if (type.substr(0, type.find(';')) != "application/json" || request.body.empty()) {
            throw HttpError(400, "需要 application/json 请求体");
        }
        const auto value = json::parse(request.body);
        send_json(response, relay.change_binding(alias, &value));
    } catch (const HttpError &error) {
        send_json(response, {{"error", error.what()}}, error.status);
    } catch (const std::invalid_argument &error) {
        send_json(response, {{"error", error.what()}}, 400);
    } catch (const json::exception &) {
        send_json(response, {{"error", "绑定或 MAVLink 配置字段无效"}}, 400);
    } catch (const std::exception &error) {
        std::cerr << "Could not save binding: " << error.what() << '\n';
        send_json(response, {{"error", "无法保存绑定或打开 UDP 端口"}}, 500);
    }
}

struct Stream {
    std::string previous;
    std::uint64_t revision = UINT64_MAX;
    steady_clock::time_point next{}, sent{};
    bool first = true;

    bool write(Relay &relay, httplib::DataSink &sink)
    {
        using namespace std::string_literals;
        if (first) {
            first = false;
            const auto retry = "retry: 1000\n\n"s;
            return sink.write(retry.data(), retry.size());
        }
        auto data = relay.stream_snapshot(revision, next);
        if (data.empty()) {
            sink.done();
            return true;
        }
        const auto now = steady_clock::now();
        if (data != previous) {
            previous = std::move(data);
            const auto event = "data: " + previous + "\n\n";
            sent = now;
            next = now + stream_period;
            return sink.write(event.data(), event.size());
        }
        if (now - sent >= 5s) {
            const auto keepalive = ": keepalive\n\n"s;
            sent = now;
            return sink.write(keepalive.data(), keepalive.size());
        }
        return true;
    }
};

struct Options {
    std::string listen = "0.0.0.0";
    int port = 8080;
    std::filesystem::path bindings = "bindings.json";
    std::filesystem::path web = "index.html";
    std::vector<std::string> sources;
};

Options options(int argc, char **argv)
{
    Options result;
    for (int i = 1; i < argc; i += 2) {
        if (i + 1 == argc) {
            throw std::invalid_argument("Missing value for " + std::string(argv[i]));
        }
        const std::string option = argv[i];
        const std::string value = argv[i + 1];
        if (option == "--source") {
            result.sources.push_back(value);
        } else if (option == "--port") {
            std::size_t parsed = 0;
            result.port = std::stoi(value, &parsed);
            if (parsed != value.size() || result.port < 1 || result.port > 65535) {
                throw std::invalid_argument("Invalid HTTP port");
            }
        } else if (option == "--listen") {
            result.listen = value;
        } else if (option == "--bindings") {
            result.bindings = value;
        } else if (option == "--web") {
            result.web = value;
        } else {
            throw std::invalid_argument("Unknown option " + option);
        }
    }
    if (result.sources.empty()) {
        throw std::invalid_argument("Specify at least one --source host:port");
    }
    return result;
}

int run(const Options &config)
{
    const auto page = read_file(config.web);
    Relay relay(config.bindings, config.sources);
    std::atomic<int> streams{0};
    httplib::Server server;
    server.new_task_queue = [] { return new httplib::ThreadPool(24, 64); };
    server.set_socket_options([](int fd) {
        const int enabled = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
    });
    server.set_payload_max_length(4096).set_tcp_nodelay(true);
    server.set_write_timeout(5).set_read_timeout(5);
    server.set_default_headers({{"Cache-Control", "no-store"}, {"X-Content-Type-Options", "nosniff"}});
    server.Get("/", [&](const auto &, auto &response) {
        response.set_content(page, "text/html; charset=utf-8");
    });
    server.Get("/api/v1/poses", [&](const auto &, auto &response) { send_json(response, relay.snapshot()); });
    server.Get("/api/v1/state", [&](const auto &, auto &response) { send_json(response, relay.snapshot(true)); });
    server.Get(R"(/api/v1/poses/([^/]+))", [&](const auto &request, auto &response) {
        const std::string alias = request.matches[1];
        auto data = relay.snapshot();
        if (!data["poses"].contains(alias)) {
            send_json(response, {{"error", "别名不存在"}}, 404);
            return;
        }
        auto pose = std::move(data["poses"][alias]);
        pose["alias"] = alias;
        send_json(response, pose);
    });
    server.Get("/api/v1/stream", [&](const auto &, auto &response) {
        if (streams.fetch_add(1) >= 16) {
            --streams;
            send_json(response, {{"error", "实时连接数已达上限"}}, 503);
            return;
        }
        response.set_header("X-Accel-Buffering", "no");
        response.set_chunked_content_provider("text/event-stream",
            [&relay, stream = Stream{}](std::size_t, auto &sink) mutable {
                return stream.write(relay, sink);
            }, [&streams](bool) { --streams; });
    });
    const auto binding_path = R"(/api/v1/bindings/([^/]+))";
    server.Put(binding_path, [&](const auto &request, auto &response) {
        binding_request(relay, request, response, false);
    });
    server.Delete(binding_path, [&](const auto &request, auto &response) {
        binding_request(relay, request, response, true);
    });
    server.set_error_handler([](const auto &, auto &response) {
        if (response.body.empty()) {
            send_json(response, {{"error", "请求未能处理"}}, response.status);
        }
    });
    if (!server.bind_to_port(config.listen, config.port)) {
        throw std::runtime_error("Could not bind HTTP listener");
    }
    std::clog << "Listening on " << config.listen << ':' << config.port << '\n';
    std::thread vrpn([&relay] { relay.read_sources(); });
    const bool result = server.listen_after_bind();
    relay.stop();
    vrpn.join();
    return result ? 0 : 1;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << "Usage: mocap-relay [--listen IP] [--port PORT] [--bindings FILE] "
                     "[--web FILE] --source HOST:PORT [--source HOST:PORT ...]\n";
        return 0;
    }
    try {
        return run(options(argc, argv));
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
