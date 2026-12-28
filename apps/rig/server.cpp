#include "server.hpp"

#include <httplib.h>

#include <atomic>
#include <mutex>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <thread>

namespace pendulum::rig {
namespace {

using nlohmann::json;

constexpr int kMostScreens = 4;  // Each open screen keeps one server thread busy.
constexpr std::size_t kThreads = 12;

/// Rejects names other than this computer, which stops DNS rebinding.
bool localHost(const httplib::Request& request) {
    const std::string host = request.get_header_value("Host");
    const std::string name = host.substr(0, host.rfind(':'));
    return name == "127.0.0.1" || name == "localhost";
}

json toJson(const std::vector<hw::CycleReport>& reports) {
    json message;
    const auto column = [&](const char* key, auto value) {
        json& values = message[key] = json::array();
        for (const hw::CycleReport& r : reports) {
            values.push_back(value(r));
        }
    };
    column("t", [](const auto& r) { return static_cast<double>(r.time) * 1e-6; });
    column("upper", [](const auto& r) { return r.state[0]; });
    column("lower", [](const auto& r) { return r.state[1]; });
    column("upper_speed", [](const auto& r) { return r.state[2]; });
    column("lower_speed", [](const auto& r) { return r.state[3]; });
    column("upper_target", [](const auto& r) { return r.reference[0]; });
    column("lower_target", [](const auto& r) { return r.reference[1]; });
    column("upper_torque", [](const auto& r) { return r.torque[0]; });
    column("lower_torque", [](const auto& r) { return r.torque[1]; });
    const hw::CycleReport& last = reports.back();
    message["mode"] = hw::modeName(last.mode);
    message["faults"] = json::array();
    for (unsigned bit = 0; bit < 32; ++bit) {
        if ((last.faults >> bit & 1U) != 0) {
            message["faults"].push_back(hw::faultNames(1U << bit));
        }
    }
    message["bus"] = last.bus_voltage;
    message["compute"] = last.compute_time;
    message["controller"] = last.controller;
    message["lowering"] = last.lowering;
    message["homed"] = last.homed;
    return message;
}

}  // namespace

struct Server::Impl {
    hw::ControlLoop& loop;
    Backend& backend;
    Telemetry& telemetry;
    ScreenInfo info;
    httplib::Server http;
    std::mutex commands;
    std::atomic<int> screens{0};
    std::atomic<bool> closing{false};
    std::jthread thread;

    Impl(hw::ControlLoop& l, Backend& b, Telemetry& t, const ScreenInfo& i)
        : loop(l), backend(b), telemetry(t), info(i) {}

    json description() const {
        return {{"real", backend.real()},
                {"controllers", loop.names()},
                {"torque_limit", info.limits.torque_limit},
                {"link_speed", info.limits.link_speed},
                {"motion_speed", info.motion.speed},
                {"upper_length", info.upper_length},
                {"lower_length", info.lower_length}};
    }

    /// Adds a request that changes something.
    template <typename Handler>
    void post(const std::string& path, Handler handler) {
        http.Post(path, [handler](const httplib::Request& request, httplib::Response& response) {
            if (request.get_header_value("X-Pendulum") != "operator") {
                response.status = 403;
                return;
            }
            response.status = handler(request) ? 204 : 400;
        });
    }

    void stream(httplib::Response& response) {
        if (++screens > kMostScreens) {
            --screens;
            response.status = 503;
            return;
        }
        response.set_header("Cache-Control", "no-store");
        response.set_chunked_content_provider(
            "text/event-stream",
            [this, next = std::uint64_t{0}](std::size_t, httplib::DataSink& sink) mutable {
                const auto reports = telemetry.waitFor(next, std::chrono::milliseconds(500));
                const std::string text =
                    reports.empty() ? ":\n\n" : "data: " + toJson(reports).dump() + "\n\n";
                return !closing && sink.write(text.data(), text.size());
            },
            [this](bool) { --screens; });
    }

    void addRoutes() {
        http.new_task_queue = [] { return new httplib::ThreadPool(kThreads); };
        http.set_pre_routing_handler(
            [](const httplib::Request& request, httplib::Response& response) {
                if (localHost(request)) {
                    return httplib::Server::HandlerResponse::Unhandled;
                }
                response.status = 403;
                return httplib::Server::HandlerResponse::Handled;
            });
        http.set_default_headers(
            {{"Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'"},
             {"X-Content-Type-Options", "nosniff"}});
        http.Get("/api/info", [this](const httplib::Request&, httplib::Response& response) {
            response.set_content(description().dump(), "application/json");
        });
        http.Get("/api/stream", [this](const httplib::Request&, httplib::Response& response) {
            stream(response);
        });
        post("/api/stop", [this](const auto&) { return loop.requestStop(), true; });
        post("/api/arm", [this](const auto&) { return loop.requestArm(), true; });
        post("/api/reset", [this](const auto&) { return loop.requestReset(), true; });
        post("/api/lower", [this](const auto&) { return loop.requestLower(), true; });
        post("/api/hanging", [this](const auto&) { return loop.confirmHanging(), true; });
        post("/api/alive", [this](const auto&) { return loop.keepAlive(), true; });
        post("/api/move", [this](const httplib::Request& request) {
            const json body = json::parse(request.body, nullptr, false);
            if (!body.is_object() || !body.contains("link") || !body.contains("value") ||
                !body["link"].is_number_integer() || !body["value"].is_number()) {
                return false;
            }
            // Requests arrive on several threads, but the loop takes commands from only one.
            const std::scoped_lock lock(commands);
            return loop.command(
                {body["link"].get<int>(), body.value("spin", false), body["value"].get<double>()});
        });
        post("/api/controller", [this](const httplib::Request& request) {
            return loop.selectController(request.body);
        });
        post("/api/simulate",
             [this](const httplib::Request& request) { return backend.act(request.body); });
    }
};

Server::Server(hw::ControlLoop& loop, Backend& backend, Telemetry& telemetry,
               const ScreenInfo& info)
    : impl_(std::make_unique<Impl>(loop, backend, telemetry, info)) {
    impl_->addRoutes();
    if (!impl_->http.set_mount_point("/", info.ui_folder)) {
        throw std::runtime_error("cannot find the operator screen in " + info.ui_folder);
    }
    if (!impl_->http.bind_to_port("127.0.0.1", info.port)) {
        throw std::runtime_error("port " + std::to_string(info.port) + " is not available");
    }
    impl_->thread = std::jthread([this] { impl_->http.listen_after_bind(); });
    impl_->http.wait_until_ready();
}

Server::~Server() {
    impl_->closing = true;
    impl_->http.stop();
}

}  // namespace pendulum::rig
