/**
 * @file fault_injection.cpp
 * @brief Injects each fault into the simulated rig and checks how the motors are stopped.
 *
 * Usage: fault_injection [--csv]
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/control_loop.hpp"
#include "pendulum/sim/sim_rig.hpp"

using namespace pendulum;
using namespace pendulum::hw;
using sim::OdriveModel;
using sim::SimRig;

namespace {

constexpr double kDeg = kPi / 180.0;
constexpr Micros kPeriod = 4000;

bool csv = false;
bool v051 = false;      ///< Drive firmware under test: 0.5.1 instead of 0.5.6.
bool position = false;  ///< The drive follows the reference itself.
int failures = 0;

const Rig& rigValues() {
    static const Rig rig = loadRig(PENDULUM_RIG_FILE);
    return rig;
}

sim::OdriveConfig driveConfig() {
    sim::OdriveConfig c;
    // Unlike the drive file: encoders that are off zero, and one that counts backwards.
    c.can.mountings = {{{5000, 1}, {12000, -1}}};
    c.can.firmware = v051 ? Firmware::V0_5_1 : Firmware::V0_5_6;
    return c;
}

/// A controller whose output a test can replace.
class Faulty final : public Controller {
  public:
    explicit Faulty(std::function<Vector<2>()>& replacement) : replacement_(replacement) {}
    JointCommand compute(const Vector<4>& state, const Reference& reference) override {
        JointCommand command = follow_->compute(state, reference);
        if (replacement_) {
            // In position mode the torque alone would not move a held link.
            command.torque = replacement_();
            command.position = state.head<2>() + 10.0 * command.torque;
            command.velocity = 10.0 * command.torque;
        }
        return command;
    }
    ControlMode mode() const override { return follow_->mode(); }
    void reset() override { follow_->reset(); }

  private:
    std::function<Vector<2>()>& replacement_;
    std::unique_ptr<Controller> follow_ =
        makeController(position ? "cascade" : "pid", rigValues(), {});
};

std::vector<NamedController> controllers(std::function<Vector<2>()>& replacement) {
    std::vector<NamedController> result;
    result.push_back({"faulty", std::make_unique<Faulty>(replacement)});
    return result;
}

SafetyConfig limits() {
    SafetyConfig c;
    c.torque_limit = rigValues().torque_limits.max(0);
    return c;
}

/// Command with a torque for each motor.
DriveCommand command(DriveAction action, const Vector<2>& torque) {
    DriveCommand result;
    result.action = action;
    result.torque = torque;
    return result;
}

/// Simulated rig with the real control loop. Both links turn while a fault arrives.
struct Bench {
    DoublePendulum model{rigValues().pendulum};
    SimRig rig;
    std::function<Vector<2>()> replacement;  ///< Replaces the output of the controller.
    ControlLoop loop;
    RobotState last;
    bool process_running = true;  ///< False models a crashed program.

    explicit Bench(unsigned seed = 1, const SafetyConfig& config = limits())
        : rig(model, driveConfig(), Vector<4>::Zero(), seed),
          loop(model, rig, rig, config, {}, controllers(replacement)) {}

    void cycle() {
        if (process_running) {
            loop.keepAlive();
            last = loop.cycle(rig.now());
        }
        rig.run(kPeriod);
    }
    void runFor(int ms) {
        for (int i = 0; i < ms / 4; ++i) cycle();
    }
    /// Confirms that the links hang and starts the motors.
    bool arm() {
        loop.confirmHanging();
        runFor(120);
        loop.requestArm();
        runFor(120);
        return last.mode == Mode::Active && rig.armed();
    }
    /// Also turns both links, in opposite directions.
    bool start() {
        const bool armed = arm();
        loop.command({0, true, 3.0});
        loop.command({1, true, -5.0});
        runFor(1000);
        return armed && last.mode == Mode::Active;
    }
    std::uint32_t driveError() const { return rig.drive().error(0) | rig.drive().error(1); }
    bool torqueFree() const {
        return rig.drive().motorTorque(0) == 0.0 && rig.drive().motorTorque(1) == 0.0;
    }
};

void report(const std::string& id, const std::string& what, bool ok, const std::string& detail) {
    if (!ok) ++failures;
    std::printf(csv ? "%s,%s,%s,%s\n" : "%-4s %-46s %-4s %s\n", id.c_str(), what.c_str(),
                ok ? "pass" : "FAIL", detail.c_str());
}

struct Expect {
    double limit_ms;            ///< Longest accepted time from fault to both motors off.
    std::uint32_t pi_fault;     ///< Faults the supervisor must latch, or 0.
    std::uint32_t drive_error;  ///< An error the drive must raise, or 0.
};

/// Runs a fault that must stop both motors.
void stops(const std::string& id, const std::string& what,
           const std::function<void(Bench&)>& inject, const Expect& expect) {
    double worst_ms = 0.0;
    double worst_travel = 0.0;
    std::uint32_t first_pi = 0;
    std::uint32_t first_drive = 0;
    bool ok = true;
    // Eight seeds and moments, so the result does not depend on one lucky phase.
    for (int phase = 0; phase < 8; ++phase) {
        Bench b(10u + static_cast<unsigned>(phase));
        ok = ok && b.start();
        b.runFor(phase * 124);
        const Micros t0 = b.rig.now();
        const Vector<4> before = b.rig.state();
        inject(b);
        while (b.rig.armed() && b.rig.now() - t0 < 1000000) b.cycle();
        const double travel = (b.rig.state() - before).head<2>().cwiseAbs().maxCoeff() / kDeg;
        const double ms = static_cast<double>(b.rig.now() - t0) * 1e-3;
        worst_ms = std::max(worst_ms, ms);
        worst_travel = std::max(worst_travel, travel);
        ok = ok && !b.rig.armed() && ms <= expect.limit_ms;
        b.runFor(20);  // The next heartbeat tells the Pi what the drive noticed first.
        first_pi |= b.last.faults;
        first_drive |= b.driveError();
        ok = ok && (!b.process_running || b.last.mode == Mode::Fault);
        ok = ok && (b.last.faults & expect.pi_fault) == expect.pi_fault;
        ok = ok && (expect.drive_error == 0 || (b.driveError() & expect.drive_error) != 0);
        // They must stay off, whatever the controller asks.
        b.runFor(300);
        ok = ok && !b.rig.armed() && b.torqueFree();
    }
    std::array<char, 200> text{};
    std::snprintf(text.data(), text.size(),
                  csv ? "%.0f,%.0f,%s,0x%x" : "off in %.0f ms, moved %.0f deg, Pi %s, drive 0x%x",
                  worst_ms, worst_travel, faultNames(first_pi).c_str(), first_drive);
    report(id, what, ok, text.data());
}

/// Runs a disturbance that must not stop the motors.
void rides(const std::string& id, const std::string& what,
           const std::function<void(Bench&)>& inject) {
    bool ok = true;
    std::uint32_t pi = 0;
    for (unsigned seed = 0; seed < 8; ++seed) {
        Bench b(100u + seed);
        ok = ok && b.start();
        inject(b);
        b.runFor(10000);
        ok = ok && b.rig.armed() && b.last.mode == Mode::Active;
        pi |= b.last.faults;
    }
    report(id, what, ok, "80 s without a stop expected, Pi " + faultNames(pi));
}

void sensorFaults() {
    for (std::size_t i = 0; i < kMotors; ++i) {
        const std::string number = std::to_string(i + 1);
        const std::string motor = "Encoder " + number;
        const std::uint32_t where = i == 0 ? kAxisUpper : kAxisLower;
        stops(
            "S1." + number, motor + " unplugged",
            [i](Bench& b) { b.rig.faults.axes.at(i).encoder_open = true; },
            v051 ? Expect{20, 0, OdriveModel::kEncoderFailed} : Expect{60, 0, 0});
        stops("S2." + number, motor + " data shorted to ground",
              [i](Bench& b) { b.rig.faults.axes.at(i).encoder_zero = true; }, {60, 0, 0});
        stops("S3." + number, motor + " frozen, frames valid",
              [i](Bench& b) { b.rig.faults.axes.at(i).encoder_frozen = true; }, {60, 0, 0});
        stops("S4." + number, "Link " + number + " blocked by an object",
              [i](Bench& b) { b.rig.faults.axes.at(i).blocked = true; },
              {350, kOffReference | where, 0});
        if (v051) {
            rides("S5." + number, motor + ": 0.2% bad samples",
                  [i](Bench& b) { b.rig.faults.axes.at(i).encoder_loss = 0.002; });
        } else {
            rides("S5." + number, motor + ": 1% bad samples",
                  [i](Bench& b) { b.rig.faults.axes.at(i).encoder_loss = 0.01; });
        }
    }
    {
        // Documents a hazard: the encoders sit on the motors and cannot see a slipping belt.
        Bench b;
        bool ok = b.start();
        for (int i = 0; i < 50; ++i) {
            b.rig.faults.axes[0].belt_slip += 0.24 * kDeg;
            b.cycle();
        }
        b.runFor(2000);
        const double wrong = std::abs(b.last.position(0) - b.rig.state()(0)) / kDeg;
        ok = ok && b.last.mode == Mode::Active && wrong > 10.0;
        report(
            "S6", "Belt slips by four teeth while running", ok,
            "Pi " + faultNames(b.last.faults) + ": the link angle is wrong until the next check");
    }
    {
        // The same slip before a start shows as a link that does not hang where it should.
        Bench b;
        b.rig.faults.axes[1].belt_slip = 9.0 * kDeg;
        const bool ok =
            !b.arm() && (b.last.faults & (kNotHanging | kAxisLower)) == (kNotHanging | kAxisLower);
        report("S7", "Belt slip of three teeth found before a run", ok,
               "Pi " + faultNames(b.last.faults));
    }
}

void linkFaults() {
    stops("C1", "CAN cable unplugged",
          [](Bench& b) { b.rig.faults.to_drive_cut = b.rig.faults.from_drive_cut = true; },
          {28, kMotorAngleLost, OdriveModel::kWatchdog});
    stops("C2", "Only frames to the drive lost", [](Bench& b) { b.rig.faults.to_drive_cut = true; },
          {28, 0, OdriveModel::kWatchdog});
    stops("C3", "Only frames from the drive lost",
          [](Bench& b) { b.rig.faults.from_drive_cut = true; }, {28, kMotorAngleLost, 0});
    rides("C4", "0.5% of all frames lost", [](Bench& b) { b.rig.faults.frame_loss = 0.005; });
    stops("C5", "Drive restarts", [](Bench& b) { b.rig.rebootDrive(); }, {4, 0, 0});
    {
        // The drive comes back idle and healthy, so only the Pi can notice.
        Bench b;
        bool ok = b.start();
        b.rig.rebootDrive();
        b.runFor(24);
        ok = ok && (b.last.faults & kDriveNotArmed) != 0 && !b.rig.armed();
        report("C6", "Drive restart is seen by the Pi", ok, "Pi " + faultNames(b.last.faults));
    }
    stops("C7", "Only heartbeats lost", [](Bench& b) { b.rig.faults.heartbeat_cut = true; },
          {52, kHeartbeatLost, 0});
    // Requests for data must not keep the watchdog fed while the Pi is trying to stop.
    stops("C8", "Pi stops, but its stop frames are lost",
          [](Bench& b) {
              b.rig.faults.stop_frames_lost = true;
              b.replacement = [] { return Vector<2>(std::nan(""), 0.0); };
          },
          {36, kBadCommand, OdriveModel::kWatchdog});
    {
        Bench b;
        bool ok = b.start();
        b.loop.requestStop();
        b.runFor(300);
        const DriveFeedback f = b.rig.feedback();
        ok = ok && !b.rig.armed() && b.rig.now() - f.axes[0].angle_time <= 8000 &&
             b.rig.now() - f.axes[1].angle_time <= 8000 && b.last.homed;
        report("C9", "Angles stay known after a stop", ok, "motors off, angles still arriving");
    }
}

void programFaults() {
    stops("P1", "Control program crashes", [](Bench& b) { b.process_running = false; },
          {28, 0, OdriveModel::kWatchdog});
    stops("P2", "Control loop stalls for 16 ms", [](Bench& b) { b.rig.run(16000); },
          {24, kLoopOverrun, 0});
    {
        // Documents a hazard: any frame feeds the drive watchdog.
        Bench b;
        bool ok = b.start();
        b.rig.faults.foreign_polling = true;
        b.process_running = false;
        b.runFor(100);
        ok = ok && b.rig.armed();
        report("P3", "Crash while another program polls the drive", ok,
               "still armed after 100 ms: hazard reproduced");
    }
    for (int i = 0; i < 2; ++i) {
        stops("P4." + std::to_string(i + 1),
              "Controller returns NaN for motor " + std::to_string(i + 1),
              [i](Bench& b) {
                  b.replacement = [i] {
                      Vector<2> torque = Vector<2>::Zero();
                      torque(i) = std::numeric_limits<double>::quiet_NaN();
                      return torque;
                  };
              },
              {8, kBadCommand, 0});
        stops("P5." + std::to_string(i + 1),
              "Controller asks for full torque, motor " + std::to_string(i + 1),
              [i](Bench& b) {
                  b.replacement = [i] { return Vector<2>(i == 0 ? 100.0 : 0.0, i * 100.0); };
              },
              {250, 0, 0});
    }
    {
        Bench b;
        bool ok = b.arm();
        b.replacement = [] { return Vector<2>(100.0, -100.0); };
        double top = 0.0;
        for (int i = 0; i < 100; ++i) {
            b.cycle();
            top = std::max({top, std::abs(b.last.torque(0)), std::abs(b.last.torque(1))});
        }
        // In position mode the current limit of the drive is the only one: 5 A, belts without loss.
        const AxisTuning tuning;
        const double limit = position ? 3.75 * tuning.torque_limit : limits().torque_limit;
        ok = ok && top <= limit + 1e-9 && top > 0.9 * limit;
        std::array<char, 64> text{};
        std::snprintf(text.data(), text.size(), "highest %.3f N m, limit %.3f", top, limit);
        report("P6", "Torque stays within the limit", ok, text.data());
    }
}

void powerAndStop() {
    stops("E1", "Stop button", [](Bench& b) { b.rig.faults.estop_pressed = true; },
          {8, kEstopOpen, 0});
    stops("E2", "Stop button with the program dead",
          [](Bench& b) {
              b.rig.faults.estop_pressed = true;
              b.process_running = false;
          },
          {28, 0, OdriveModel::kMotorFailed | OdriveModel::kWatchdog});
    stops("E3", "Stop button, only the supply cut works",
          [](Bench& b) {
              b.rig.faults.estop_pressed = true;
              b.rig.faults.estop_to_pi_cut = true;
          },
          {28, 0, 0});
    stops("E4", "Bus voltage 5 V too high", [](Bench& b) { b.rig.faults.bus_voltage_offset = 5.0; },
          {4, 0, OdriveModel::kMotorFailed});
    stops("E5", "Bus voltage 3.5 V too high",
          [](Bench& b) { b.rig.faults.bus_voltage_offset = 3.5; }, {32, kBusVoltage, 0});
    stops("E6", "Bus voltage 5 V too low", [](Bench& b) { b.rig.faults.bus_voltage_offset = -5.0; },
          {32, kBusVoltage, 0});
}

void speedLimits() {
    // Without the supervisor, only the drive limits the speed.
    for (std::size_t i = 0; i < kMotors; ++i) {
        const auto k = static_cast<Eigen::Index>(i);
        SimRig rig(DoublePendulum(rigValues().pendulum), driveConfig(), Vector<4>::Zero(), 5);
        rig.run(1000);
        rig.send(command(DriveAction::EnterClosedLoop, Vector<2>::Zero()));
        double top = 0.0;
        for (int n = 0; n < 2500; ++n) {
            rig.run(4000);
            const double way = rig.state()(k + 2) < 0.0 ? -0.107 : 0.107;
            rig.send(command(DriveAction::Run, way * Vector<2>::Unit(k)));
            top = std::max(top, std::abs(rig.state()(k + 2)));
        }
        // In position mode a link gains 5 rad/s in the 4 ms until the supervisor looks again.
        const double drive = rigValues().velocity_limit * (position ? 1.45 : 1.35);
        std::array<char, 96> text{};
        std::snprintf(text.data(), text.size(), "top speed of the link %.1f rad/s", top);
        report("L1." + std::to_string(i + 1), "Drive alone holds the speed limit",
               top < drive && top > 5.0, text.data());

        SafetyConfig config = limits();
        config.off_reference = 1e9;  // Leaves only the speed limit.
        Bench b(6, config);
        bool ok = b.arm();
        b.replacement = [&b, k] {
            return Vector<2>((b.rig.state()(k + 2) < 0.0 ? -0.4 : 0.4) * Vector<2>::Unit(k));
        };
        double speed = 0.0;
        for (int n = 0; n < 2500 && b.last.mode != Mode::Fault; ++n) {
            b.cycle();
            speed = std::max(speed, std::abs(b.rig.state()(k + 2)));
        }
        ok = ok && b.last.mode == Mode::Fault && speed < drive;
        std::snprintf(text.data(), text.size(), "off at %.1f rad/s, Pi %s, drive 0x%x", speed,
                      faultNames(b.last.faults).c_str(), b.driveError());
        report("L2." + std::to_string(i + 1), "Runaway is stopped", ok, text.data());
    }
}

void restartRules() {
    {
        Bench b;
        bool ok = b.start();
        b.rig.faults.estop_pressed = true;
        b.runFor(100);
        b.loop.requestReset();
        b.runFor(20);
        ok = ok && b.last.mode == Mode::Fault;
        report("R1", "Reset refused while the button is pressed", ok, "stays in Fault");
    }
    {
        Bench b;
        bool ok = b.start();
        b.rig.faults.estop_pressed = true;
        b.runFor(5000);  // Long enough for the links to fall and calm down.
        b.rig.faults.estop_pressed = false;
        b.runFor(500);
        ok = ok && b.last.mode == Mode::Fault && !b.rig.armed();
        b.loop.requestReset();
        b.runFor(300);
        ok = ok && b.last.mode == Mode::Disarmed && !b.rig.armed();
        report("R2", "Releasing the button or a reset never restarts", ok, "needs a new start");
    }
    {
        // A torque left over in the drive must be zero before arming.
        Bench b;
        b.loop.confirmHanging();
        b.runFor(100);
        b.rig.send(command(DriveAction::Run, Vector<2>(0.08, -0.08)));
        b.rig.run(1000);
        const auto kept = [&b](std::size_t motor) { return b.rig.drive().setpoint(motor).torque; };
        bool ok = std::abs(kept(0) - 0.08) < 1e-6 && std::abs(kept(1) - 0.08) < 1e-6;
        b.loop.requestArm();
        double at_arming = -1.0;
        for (int i = 0; i < 100 && at_arming < 0.0; ++i) {
            b.cycle();
            if (b.rig.armed()) {
                at_arming = std::abs(kept(0)) + std::abs(kept(1));
            }
        }
        ok = ok && at_arming == 0.0;
        report("R3", "Old torque is zeroed before arming", ok, "torque inputs 0 when armed");
    }
    {
        Bench b;
        b.loop.confirmHanging();
        b.runFor(100);
        b.rig.faults.to_drive_cut = true;
        b.loop.requestArm();
        b.runFor(400);
        const bool ok = b.last.mode != Mode::Active && !b.rig.armed();
        report("R4", "Drive does not answer the arm request", ok,
               "Pi " + faultNames(b.last.faults));
    }
    {
        // While the drive was silent nobody counted the turns.
        Bench b;
        bool ok = b.start();
        b.loop.requestStop();
        b.runFor(3000);
        b.rig.faults.from_drive_cut = true;
        b.runFor(200);
        b.rig.faults.from_drive_cut = false;
        b.runFor(200);
        ok = ok && !b.last.homed;
        b.loop.requestReset();
        b.runFor(200);
        ok = ok && b.last.faults == kHomeUnknown;
        report("R5", "Hanging must be confirmed after a silent drive", ok,
               "Pi " + faultNames(b.last.faults));
    }
    {
        // Starting in any pose must not make a link jump.
        Bench b;
        bool ok = b.start();
        b.loop.requestStop();
        b.runFor(40);
        b.rig.held = true;
        b.rig.hand_speed = Vector<2>(2.0, -1.0);
        b.runFor(700);
        b.rig.hand_speed.setZero();
        b.loop.requestReset();
        b.runFor(200);
        const Vector<4> before = b.rig.state();
        b.loop.requestArm();
        for (int i = 0; i < 60 && !b.rig.armed(); ++i) b.cycle();
        b.rig.held = false;
        b.runFor(500);
        const double moved = (b.rig.state() - before).head<2>().cwiseAbs().maxCoeff() / kDeg;
        ok = ok && b.last.mode == Mode::Active && moved < 5.0;
        std::array<char, 64> text{};
        std::snprintf(text.data(), text.size(), "moved %.1f deg", moved);
        report("R6", "Starting away from hanging holds the pose", ok, text.data());
    }
}

}  // namespace

int main(int argc, char** argv) {
    csv = argc > 1 && std::strcmp(argv[1], "--csv") == 0;
    for (const bool old_firmware : {false, true}) {
        for (const bool in_drive : {false, true}) {
            v051 = old_firmware;
            position = in_drive;
            std::printf("# Firmware %s, %s mode\n", v051 ? "0.5.1" : "0.5.6",
                        position ? "position" : "torque");
            rides("N0", "Normal running, no fault", [](Bench&) {});
            sensorFaults();
            linkFaults();
            programFaults();
            powerAndStop();
            speedLimits();
            restartRules();
        }
    }
    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
