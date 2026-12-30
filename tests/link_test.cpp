/// The connection to simulators in other processes gives the same motion as the one in memory.
#include "pendulum/sim/link.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <thread>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/control_loop.hpp"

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
    explicit Simulator(LinkServer& server)
        : thread_([&server](const std::stop_token& stop) {
              EquationPlant plant(DoublePendulum(values().pendulum));
              while (!stop.stop_requested()) {
                  if (server.waiting() && !server.poll(20000)) {
                      continue;
                  }
                  if (server.takeRestart()) {
                      plant.setState(Vector<4>::Zero());
                  }
                  plant.step(server.tick(plant.state(), 500), 500e-6);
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
