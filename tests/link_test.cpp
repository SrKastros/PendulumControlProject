/// The connection to simulators in other processes gives the same motion as the one in memory.
#include "pendulum/sim/link.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>

#include <array>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/control_loop.hpp"
#include "pendulum/hw/external_controller.hpp"

namespace pendulum {
namespace {

using sim::EquationPlant;
using sim::LinkClient;
using sim::LinkServer;

const Rig& values() {
    static const Rig rig = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    return rig;
}

/// Arms, moves both links and returns where they ended.
template <typename Advance>
Vector<4> drive(hw::MotorDrive& motors, hw::EstopContact& estop, const hw::can::Bus* clock,
                const sim::SimRig* rig, Advance advance) {
    std::vector<hw::NamedController> controllers;
    controllers.push_back({"pid", makeController("pid", values(), {})});
    hw::ControlLoop loop(DoublePendulum(values().pendulum), motors, estop, {}, {},
                         std::move(controllers));
    loop.confirmHanging();
    for (int i = 0; i < 400; ++i) {
        loop.keepAlive();
        if (i == 30) {
            loop.requestArm();
        }
        if (i == 60) {
            loop.command({0, false, 2.0});
            loop.command({1, false, -1.0});
        }
        loop.cycle(clock != nullptr ? clock->now() : rig->now());
        advance();
    }
    return clock != nullptr ? dynamic_cast<const LinkClient&>(*clock).truth() : rig->state();
}

/// A simulator in its own thread, with the equations as its physics.
class Simulator {
  public:
    explicit Simulator(LinkServer& server, hw::Micros step = 500)
        : thread_([&server, step](const std::stop_token& stop) {
              EquationPlant plant(DoublePendulum(values().pendulum));
              while (!stop.stop_requested()) {
                  if (server.waiting() && !server.poll(20000)) {
                      continue;
                  }
                  if (server.takeRestart()) {
                      plant.setState(Vector<4>::Zero());
                  }
                  plant.step(server.tick(plant.state(), step), static_cast<double>(step) * 1e-6);
                  server.finish(plant.state());
              }
          }) {}

  private:
    std::jthread thread_;
};

TEST(Link, MovesTheLinksLikeTheSimulationInMemory) {
    LinkServer server({}, 0);
    const Simulator simulator(server);
    LinkClient client(server.port());
    hw::CanDrive driver(client, {});
    client.exchange(10000, true);
    const Vector<4> remote =
        drive(driver, client, &client, nullptr, [&client] { client.exchange(4000); });

    sim::SimRig rig(DoublePendulum(values().pendulum), {}, Vector<4>::Zero(), 1);
    rig.run(10000);
    const Vector<4> local = drive(rig, rig, nullptr, &rig, [&rig] { rig.run(4000); });
    EXPECT_NEAR(remote(0), 2.0, 0.02);
    EXPECT_NEAR(remote(1), -1.0, 0.02);
    EXPECT_LT((remote - local).head<2>().cwiseAbs().maxCoeff(), 0.01);
}

// Compare every cycle at the same 125 us physics step. Only the transport changes.
TEST(Link, EveryExternalModeMatchesInMemoryThroughStop) {
    const DoublePendulum model(values().pendulum);
    for (const auto mode : {ControlMode::Torque, ControlMode::Velocity, ControlMode::Position}) {
        SCOPED_TRACE(controlModeName(mode));
        const auto wanted = JointCommand::fromValues(mode, {0.02, -0.03, 0.1, -0.1, 0.02, -0.01});
        LinkServer server({}, 0);
        const Simulator simulator(server, sim::OdriveModel::kStep);
        LinkClient client(server.port());
        hw::CanDrive driver(client, {});
        sim::SimRig rig(model, {}, Vector<4>::Zero(), 1);
        rig.run(10000);
        client.exchange(10000, true);

        auto controllers = [&] {
            std::vector<hw::NamedController> result;
            auto source = std::make_unique<hw::ExternalController>(mode, std::chrono::seconds(30));
            source->receive(wanted);
            result.push_back({"external", std::move(source)});
            return result;
        };
        hw::ControlLoop local(model, rig, rig, {}, {}, controllers());
        hw::ControlLoop remote(model, driver, client, {}, {}, controllers());
        for (int i = 0; i <= 80; ++i) {
            SCOPED_TRACE(i);
            for (auto* loop : {&local, &remote}) {
                loop->keepAlive();
                if (i == 0) {
                    loop->confirmHanging();
                }
                if (i == 30) {
                    loop->requestArm();
                }
                if (i == 80) {
                    loop->requestStop();
                }
            }
            const auto a = local.cycle(rig.now());
            const auto b = remote.cycle(client.now());
            EXPECT_EQ(a.time, b.time);
            EXPECT_EQ(a.mode, b.mode);
            EXPECT_EQ(a.faults, b.faults);
            EXPECT_EQ(a.command.mode, b.command.mode);
            EXPECT_EQ(a.command.values(), b.command.values());
            EXPECT_EQ(a.action, b.action);
            if (i == 60) {
                ASSERT_EQ(b.mode, hw::Mode::Active);
                EXPECT_EQ(b.command.mode, mode);
                EXPECT_EQ(b.requested.values(), wanted.values());
            } else if (i == 80) {
                EXPECT_EQ(b.action, hw::DriveAction::Estop);
                EXPECT_EQ(b.faults, hw::kOperatorStop);
            }
            rig.run(4000);
            client.exchange(4000);
            ASSERT_TRUE(client.truth().isApprox(rig.state(), 1e-12));
        }
    }
}

TEST(Link, ReportsTheStopButton) {
    LinkServer server({}, 0);
    server.faults.estop_pressed = true;
    const Simulator simulator(server);
    LinkClient client(server.port());
    EXPECT_FALSE(client.released());
    client.exchange(4000);
    EXPECT_FALSE(client.released());
    EXPECT_EQ(client.now(), 4000);
}

TEST(Link, InvalidRequestsDoNotAdvanceTime) {
    LinkServer server({}, 0);
    LinkClient client(server.port());
    for (const auto duration : {-125, 0, 124, 126, 100125}) {
        EXPECT_THROW(client.exchange(duration), std::invalid_argument);
    }
    sim::SimRig rig(DoublePendulum(values().pendulum), {}, Vector<4>::Zero(), 1);
    EXPECT_THROW(rig.run(126), std::invalid_argument);
    EXPECT_EQ(rig.now(), 0);
    EXPECT_EQ(client.now(), 0);
    EXPECT_FALSE(server.poll(0));
    EXPECT_FALSE(client.write({0x00E, 9, {}}));
    EXPECT_THROW(server.tick(Vector<4>::Zero(), 500), std::invalid_argument);
}

TEST(Link, RejectsDelayedRestartsAndStepsOffTheDriveClock) {
    LinkServer server({}, 0);
    hw::FileDescriptor socket(::socket(AF_INET, SOCK_DGRAM, 0));
    ASSERT_GE(socket.get(), 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(server.port());
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const auto send = [&](std::uint32_t sequence, bool reset) {
        // Independent PDL1 fixture with no CAN frames and 500 us due.
        std::array<std::uint8_t, 16> bytes{'P', 'D', 'L', '1'};
        bytes[5] = reset ? 1 : 0;
        for (unsigned i = 0; i < 4; ++i) {
            bytes[8 + i] = static_cast<std::uint8_t>(sequence >> (8 * i));
        }
        bytes[12] = 0xf4;
        bytes[13] = 0x01;
        ASSERT_EQ(::sendto(socket.get(), bytes.data(), bytes.size(), 0,
                           reinterpret_cast<const sockaddr*>(&address), sizeof address),
                  16);
    };
    const Vector<4> zero = Vector<4>::Zero();
    send(0xffffffffU, true);
    ASSERT_TRUE(server.poll(50000));
    ASSERT_TRUE(server.takeRestart());
    for (const auto step : {-125, 0, 124, 126, 501, 625}) {
        EXPECT_THROW(server.tick(zero, step), std::invalid_argument);
    }
    const Vector<4> invalid = Vector<4>::Constant(std::numeric_limits<double>::quiet_NaN());
    EXPECT_THROW(server.tick(invalid, 500), std::invalid_argument);
    server.tick(zero, 500);
    EXPECT_THROW(server.finish(invalid), std::invalid_argument);
    server.finish(zero);
    send(0, false);
    ASSERT_TRUE(server.poll(50000));  // Sequence wraps.
    server.tick(zero, 500);
    server.finish(zero);
    send(0, false);  // Duplicate.
    EXPECT_FALSE(server.poll(50000));
    send(0xffffffffU, true);  // Delayed reset.
    EXPECT_FALSE(server.poll(50000));
    EXPECT_FALSE(server.takeRestart());
    EXPECT_TRUE(server.waiting());
    send(1, false);
    EXPECT_TRUE(server.poll(50000));
}

TEST(Link, SaysWhenNobodyAnswers) {
    std::uint16_t port = 0;
    {
        const LinkServer closed({}, 0);
        port = closed.port();
    }
    LinkClient client(port);
    EXPECT_THROW(client.exchange(4000), std::runtime_error);
}

}  // namespace
}  // namespace pendulum
