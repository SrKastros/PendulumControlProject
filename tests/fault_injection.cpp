/// @file fault_injection.cpp
/// @brief Injects each fault into the simulated rig and checks how the motor is stopped.
///
/// Usage: fault_injection [--csv]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/hw/sim_rig.hpp"
#include "pendulum/state_observer.hpp"

using namespace pendulum;
using namespace pendulum::hw;
using sim::SimRig;

namespace {

constexpr double kDeg = kPi / 180.0;

bool csv = false;
bool v051 = false;  ///< Drive firmware under test: 0.5.1 instead of 0.5.6.
int failures = 0;

const Rig& rigValues() {
    static const Rig rig = loadRig(PENDULUM_RIG_FILE);
    return rig;
}

sim::DriveConfig driveConfig() {
    sim::DriveConfig c;
    c.firmware = v051 ? Firmware::V0_5_1 : Firmware::V0_5_6;
    return c;
}

double offUpright(double angle) { return std::abs(wrapAngle(angle - kPi)); }

/// Rig, supervisor, observer and a balancing controller, but no swing-up.
struct Bench {
    DoublePendulum model{rigValues().pendulum};
    SimRig rig;
    SafetySupervisor supervisor;
    StateObserver observer{model, 0.002};
    std::unique_ptr<Controller<4, 1>> controller = makeController("pid", rigValues(), {});
    double sent = 0.0;            ///< Torque sent in the last cycle.
    bool process_running = true;  ///< False models a crashed program.
    bool cable_checked = true;    ///< The operator confirms the cable once.
    bool arm_button = false;
    bool reset_button = false;
    std::function<double(double)> override_torque;

    explicit Bench(unsigned seed = 1, SafetyConfig config = limits())
        : rig(model, driveConfig(), Vector<4>::Zero(), seed), supervisor(config) {}

    static SafetyConfig limits() {
        SafetyConfig c;
        c.balance_window = 30.0 * kDeg;
        return c;
    }

    /// Farthest link from upright [rad].
    double error() const {
        return std::max(offUpright(rig.state()(0)), offUpright(rig.state()(1)));
    }

    void cycle() {
        if (process_running) {
            SupervisorInput in;
            in.now = rig.now();
            in.drive = rig.feedback();
            in.elbow = rig.read();
            in.estop_closed = rig.closed();
            in.arm_request = arm_button;
            in.reset_request = reset_button;
            in.cable_checked = cable_checked;
            cable_checked = false;
            const bool idle = supervisor.mode() != Mode::Active;
            supervisor.observe(in);
            const double shoulder = supervisor.shoulder();
            observer.update({shoulder, shoulder + supervisor.elbow()}, sent);
            if (idle) controller->reset();
            double torque = controller->compute(observer.state())(0);
            if (override_torque) torque = override_torque(torque);
            const SupervisorOutput out = supervisor.decide(torque);
            rig.send(out.action, out.torque);
            sent = out.torque;
        }
        rig.run(2000);
    }

    void run_ms(int ms) {
        for (int i = 0; i < ms / 2; ++i) cycle();
    }

    /// Lets both links hang for the rest check, then lifts them upright by hand.
    void lift(double direction = 1.0) {
        run_ms(1100);
        rig.held = true;
        rig.hand_speed = direction * kPi;
        run_ms(1000);
        rig.hand_speed = 0.0;
        run_ms(100);
    }

    /// Prepares the rig, arms it and lets the controller run.
    bool start(double direction = 1.0) {
        lift(direction);
        rig.held = false;
        arm_button = true;
        for (int i = 0; i < 100 && supervisor.mode() != Mode::Active; ++i) cycle();
        arm_button = false;
        run_ms(1000);
        return supervisor.mode() == Mode::Active && rig.armed();
    }
};

void report(const char* id, const char* what, bool ok, const std::string& detail) {
    if (!ok) ++failures;
    std::printf(csv ? "%s,%s,%s,%s\n" : "%-4s %-44s %-4s %s\n", id, what, ok ? "pass" : "FAIL",
                detail.c_str());
}

struct Expect {
    double limit_ms;            ///< Longest accepted time from fault to motor off.
    std::uint32_t pi_fault;     ///< A fault the supervisor must latch, or 0.
    std::uint32_t drive_error;  ///< An error the drive must raise, or 0.
    double limit_deg = 30.0;    ///< Largest accepted movement of a link before the motor is off.
};

/// Runs a fault that must stop the motor.
void stops(const char* id, const char* what, const std::function<void(Bench&)>& inject,
           const Expect& expect) {
    double worst_ms = 0.0, worst_travel = 0.0;
    std::uint32_t first_pi = 0, first_drive = 0;
    bool ok = true;
    // Eight seeds and times, so the result does not depend on one lucky phase.
    for (int phase = 0; phase < 8; ++phase) {
        Bench b(10u + static_cast<unsigned>(phase));
        ok = ok && b.start();
        b.run_ms(phase * 124);
        ok = ok && b.rig.armed();
        const Micros t0 = b.rig.now();
        const Vector<4> before = b.rig.state();
        inject(b);
        while (b.rig.armed() && b.rig.now() - t0 < 1000000) b.cycle();
        const double travel = (b.rig.state() - before).head<2>().cwiseAbs().maxCoeff() / kDeg;
        const double ms = static_cast<double>(b.rig.now() - t0) * 1e-3;
        worst_ms = std::max(worst_ms, ms);
        worst_travel = std::max(worst_travel, travel);
        first_pi |= b.supervisor.faults();
        first_drive |= b.rig.driveError();
        ok = ok && !b.rig.armed() && ms <= expect.limit_ms && travel <= expect.limit_deg;
        ok = ok && (expect.pi_fault == 0 || (b.supervisor.faults() & expect.pi_fault));
        ok = ok && (expect.drive_error == 0 || (b.rig.driveError() & expect.drive_error));
        // It must stay off, whatever the controller asks.
        b.run_ms(300);
        ok = ok && !b.rig.armed() && b.rig.motorTorque() == 0.0;
    }
    char text[200];
    std::snprintf(text, sizeof text,
                  csv ? "%.1f,%.1f,%s,0x%x" : "off in %.1f ms, moved %.1f deg, Pi %s, drive 0x%x",
                  worst_ms, worst_travel, faultNames(first_pi).c_str(), first_drive);
    report(id, what, ok, text);
}

/// Runs a disturbance that must not stop the motor.
void rides(const char* id, const char* what, const std::function<void(Bench&)>& inject) {
    bool ok = true;
    std::uint32_t pi = 0;
    for (unsigned seed = 0; seed < 8; ++seed) {
        Bench b(100u + seed);
        ok = ok && b.start();
        inject(b);
        b.run_ms(10000);
        ok = ok && b.rig.armed() && b.supervisor.mode() == Mode::Active;
        pi |= b.supervisor.faults();
    }
    report(id, what, ok, "80 s without a stop expected, Pi " + faultNames(pi));
}

void sensor_faults() {
    stops(
        "S1", "Motor encoder unplugged", [](Bench& b) { b.rig.faults.motor_encoder_open = true; },
        v051 ? Expect{8, 0, SimRig::kEncoderFailed} : Expect{30, kEncoderFrozen, 0});
    stops("S2", "Motor encoder data shorted to ground",
          [](Bench& b) { b.rig.faults.motor_encoder_zero = true; },
          {20, 0, SimRig::kControllerFailed});
    stops("S3", "Motor encoder frozen, frames valid",
          [](Bench& b) { b.rig.faults.motor_encoder_frozen = true; }, {30, kEncoderFrozen, 0});
    stops("S4", "Motor magnet slips 10 deg",
          [](Bench& b) { b.rig.faults.motor_magnet_slip = 10.0 * kDeg; },
          {20, 0, SimRig::kControllerFailed});
    if (v051) {
        rides("S5", "Motor encoder: 0.2% bad samples",
              [](Bench& b) { b.rig.faults.motor_encoder_loss = 0.002; });
        // The filtered error rate needs most of a second to cross 0.5%.
        Bench b;
        bool ok = b.start();
        const Micros t0 = b.rig.now();
        b.rig.faults.motor_encoder_loss = 0.01;
        while (b.rig.armed() && b.rig.now() - t0 < 5000000) b.cycle();
        ok = ok && !b.rig.armed() && (b.rig.driveError() & SimRig::kEncoderFailed);
        char text[64];
        std::snprintf(text, sizeof text, "off in %.0f ms",
                      static_cast<double>(b.rig.now() - t0) * 1e-3);
        report("S10", "Motor encoder: 1% bad samples", ok, text);
    } else {
        rides("S5", "Motor encoder: 1% bad samples",
              [](Bench& b) { b.rig.faults.motor_encoder_loss = 0.01; });
    }
    stops("S6", "Elbow encoder unplugged", [](Bench& b) { b.rig.faults.elbow_encoder_open = true; },
          {12, kElbowEncoderLost, 0});
    stops("S7", "Elbow encoder frozen, frames valid",
          [](Bench& b) { b.rig.faults.elbow_encoder_frozen = true; }, {30, kEncoderFrozen, 0});
    stops("S8", "Elbow magnet too weak", [](Bench& b) { b.rig.faults.elbow_magnet_weak = true; },
          {12, kMagnet, 0});
    for (const bool elbow : {false, true}) {
        // Only the average of the lower link shows a magnet that creeps.
        bool ok = true;
        double worst = 0.0;
        for (const double speed : {-5.0, -0.5, 0.5, 5.0}) {
            Bench b;
            ok = ok && b.start();
            double& slip = elbow ? b.rig.faults.elbow_magnet_slip : b.rig.faults.motor_magnet_slip;
            for (int i = 0; i < 5000 && b.rig.armed(); ++i) {
                slip += speed * kDeg * 0.002;
                b.cycle();
            }
            ok = ok && !b.rig.armed() && b.supervisor.faults() == kEncoderDrift;
            worst = std::max(worst, std::abs(slip) / kDeg);
        }
        char text[64];
        std::snprintf(text, sizeof text, "stopped after a slip of %.1f deg at most", worst);
        report(elbow ? "S11" : "S9",
               elbow ? "Elbow magnet creeps slowly" : "Motor magnet creeps slowly",
               ok && worst < 8.0, text);
    }
}

void link_faults() {
    stops("C1", "CAN cable unplugged",
          [](Bench& b) { b.rig.faults.to_drive_cut = b.rig.faults.from_drive_cut = true; },
          {24, kMotorAngleLost, SimRig::kWatchdog});
    stops("C2", "Only frames to the drive lost", [](Bench& b) { b.rig.faults.to_drive_cut = true; },
          {24, 0, SimRig::kWatchdog});
    stops("C3", "Only frames from the drive lost",
          [](Bench& b) { b.rig.faults.from_drive_cut = true; }, {20, kMotorAngleLost, 0});
    rides("C4", "1% of all frames lost", [](Bench& b) { b.rig.faults.frame_loss = 0.01; });
    stops("C5", "Drive restarts", [](Bench& b) { b.rig.rebootDrive(); }, {2, 0, 0});
    {
        // The drive comes back idle and healthy, so only the Pi can notice.
        Bench b;
        bool ok = b.start();
        b.rig.rebootDrive();
        b.run_ms(20);
        ok = ok && (b.supervisor.faults() & kDriveNotArmed) && !b.rig.armed();
        report("C6", "Drive restart is seen by the Pi", ok,
               "Pi " + faultNames(b.supervisor.faults()));
    }
    stops("C7", "Only heartbeats lost", [](Bench& b) { b.rig.faults.heartbeat_cut = true; },
          {50, kHeartbeatLost, 0});
    {
        Bench b;
        bool ok = b.start();
        b.rig.send(DriveAction::Estop, 0.0);  // The drive stops for a reason of its own.
        b.run_ms(20);
        ok = ok && (b.supervisor.faults() & kDriveError);
        report("C8", "Drive error is latched by the Pi", ok,
               "Pi " + faultNames(b.supervisor.faults()));
    }
    // Requests for data must not keep the watchdog fed while the Pi is trying to stop.
    stops("C9", "Pi stops, but its stop frames are lost",
          [](Bench& b) {
              b.rig.faults.stop_frames_lost = true;
              b.override_torque = [](double) { return std::nan(""); };
          },
          {28, kBadCommand, SimRig::kWatchdog});
    {
        Bench b;
        bool ok = b.start();
        b.override_torque = [](double) { return std::nan(""); };
        b.run_ms(300);
        ok = ok && !b.rig.armed() && b.rig.now() - b.rig.feedback().angle_time <= 4000;
        report("C10", "Angle stays visible after a stop", ok, "motor off, angle still arriving");
    }
}

void program_faults() {
    stops("P1", "Control program crashes", [](Bench& b) { b.process_running = false; },
          {24, 0, SimRig::kWatchdog});
    stops("P2", "Control loop stalls for 14 ms", [](Bench& b) { b.rig.run(14000); },
          {18, kLoopOverrun, 0});
    {
        // Documents a hazard: any frame feeds the drive watchdog.
        Bench b;
        bool ok = b.start();
        b.rig.faults.foreign_polling = true;
        b.process_running = false;
        b.run_ms(100);
        ok = ok && b.rig.armed();
        report("P3", "Crash while another program polls the drive", ok,
               "still armed after 100 ms: hazard reproduced");
    }
    stops("P4", "Controller returns NaN",
          [](Bench& b) {
              b.override_torque = [](double) { return std::numeric_limits<double>::quiet_NaN(); };
          },
          {4, kBadCommand, 0});
    {
        // The motor must be off soon after a link passes the window edge.
        bool ok = true;
        double past = 0.0;
        for (int phase = 0; phase < 8; ++phase) {
            Bench b(30u + static_cast<unsigned>(phase));
            ok = ok && b.start();
            b.run_ms(phase * 124);
            b.override_torque = [](double) { return 100.0; };
            for (int i = 0; i < 500 && b.rig.armed(); ++i) b.cycle();
            ok = ok && !b.rig.armed() && (b.supervisor.faults() & kAngleLimit);
            past = std::max(past, (b.error() - Bench::limits().balance_window) / kDeg);
        }
        char text[80];
        std::snprintf(text, sizeof text, "motor off %.1f deg past the window edge", past);
        report("P5", "Controller asks for full torque", ok && past < 8.0, text);
    }
    {
        Bench b;
        bool ok = b.start();
        b.override_torque = [](double) { return 100.0; };
        double top = 0.0;
        for (int i = 0; i < 100; ++i) {
            b.cycle();
            top = std::max(top, std::abs(b.rig.motorTorque()));
        }
        ok = ok && top <= Bench::limits().torque_limit + 1e-4;
        char text[64];
        std::snprintf(text, sizeof text, "highest torque %.3f N m, limit 0.100", top);
        report("P6", "Torque stays within the limit", ok, text);
    }
}

void power_and_estop() {
    stops("E1", "Emergency stop, all three paths",
          [](Bench& b) { b.rig.faults.estop_pressed = true; }, {6, kEstopOpen, 0});
    stops("E2", "Emergency stop with the Pi dead",
          [](Bench& b) {
              b.rig.faults.estop_pressed = true;
              b.process_running = false;
          },
          {8, 0, SimRig::kEndstop});
    stops("E3", "Emergency stop, only the supply cut works",
          [](Bench& b) {
              b.rig.faults.estop_pressed = true;
              b.rig.faults.estop_aux_to_drive = false;
              b.rig.faults.foreign_polling = true;
              b.process_running = false;
          },
          {30, 0, SimRig::kMotorFailed});
    stops("E4", "Bus voltage 3 V too high", [](Bench& b) { b.rig.faults.bus_voltage_offset = 3.0; },
          {2, 0, SimRig::kMotorFailed});
    stops("E5", "Bus voltage 5 V too low", [](Bench& b) { b.rig.faults.bus_voltage_offset = -5.0; },
          {15, kBusVoltage, 0});
}

/// Full torque in the direction of motion, which spins the links ever faster.
double runaway(const SimRig& rig) { return rig.state()(2) < 0.0 ? -0.10 : 0.10; }

void speed_limits() {
    // Without the supervisor, only the drive limits the speed.
    const DoublePendulum model(rigValues().pendulum);
    SimRig rig(model, driveConfig(), Vector<4>::Zero(), 5);
    rig.run(1000);
    rig.send(DriveAction::EnterClosedLoop, 0.0);
    const Micros t0 = rig.now();
    double top = 0.0;
    while (rig.now() - t0 < 10000000) {
        rig.run(2000);
        rig.send(DriveAction::Torque, runaway(rig));
        top = std::max(top, std::abs(rig.state()(2)) / (2.0 * kPi));
    }
    char text[96];
    std::snprintf(text, sizeof text, "top speed %.2f turn/s, drive limit 4.00, trip 4.80", top);
    report("L1", "Drive alone holds the speed limit", top < 5.2 && top > 3.0, text);

    // The same runaway with the supervisor, first with a cable that would never end.
    for (const bool endless : {true, false}) {
        SafetyConfig c;
        c.shoulder_travel = endless ? 1000.0 : c.shoulder_travel;
        Bench b(6, c);
        b.override_torque = [&b](double) { return runaway(b.rig); };
        b.run_ms(1100);
        b.arm_button = true;
        double speed = 0.0, turn = 0.0;
        bool ran = false;
        for (int i = 0; i < 5000 && b.supervisor.mode() != Mode::Fault; ++i) {
            b.cycle();
            ran = ran || b.supervisor.mode() == Mode::Active;
            speed = std::max(speed, std::abs(b.rig.state()(2)));
            turn = std::max(turn, std::abs(b.rig.state()(0)) / kDeg);
        }
        const std::uint32_t expected = endless ? kSpeedLimit : kAngleLimit;
        const bool within = endless ? speed < 26.0 : turn < 345.0;
        std::snprintf(text, sizeof text, "motor off at %.1f rad/s and %.0f deg, Pi %s", speed, turn,
                      faultNames(b.supervisor.faults()).c_str());
        report(endless ? "L2" : "L3",
               endless ? "Supervisor trips on speed" : "Supervisor stops before the cable ends",
               ran && (b.supervisor.faults() & expected) && within, text);
    }
}

void restart_rules() {
    {
        Bench b;
        bool ok = b.start();
        b.rig.faults.estop_pressed = true;
        b.run_ms(100);
        b.reset_button = true;
        b.run_ms(20);
        ok = ok && b.supervisor.mode() == Mode::Fault;
        report("R1", "Reset refused while the button is pressed", ok, "stays in Fault");
    }
    {
        Bench b;
        bool ok = b.start();
        b.rig.faults.estop_pressed = true;
        b.run_ms(600);  // Long enough for the links to fall out of the window.
        b.rig.faults.estop_pressed = false;
        b.arm_button = true;  // Held down across the reset.
        b.run_ms(100);
        ok = ok && b.supervisor.mode() == Mode::Fault && !b.rig.armed();
        // The links fell out of the window, so after the reset the held arm button must do nothing.
        b.reset_button = true;
        b.run_ms(300);
        ok = ok && b.supervisor.mode() == Mode::Disarmed && !b.rig.armed() &&
             (b.supervisor.faults() & kAngleLimit);
        report("R2", "Releasing the button never restarts", ok,
               "after a reset, arming stays blocked");
    }
    {
        // A torque left over in the drive must be zero before arming.
        Bench b;
        b.lift();
        b.rig.send(DriveAction::Torque, 0.08);
        b.rig.run(1000);
        bool ok = b.rig.keptTorqueInput() == 0.08;
        b.run_ms(20);
        b.arm_button = true;
        double at_arming = -1.0;
        for (int i = 0; i < 100 && at_arming < 0.0; ++i) {
            b.cycle();
            if (b.rig.armed()) at_arming = std::abs(b.rig.keptTorqueInput());
        }
        ok = ok && at_arming == 0.0;
        report("R3", "Old torque is zeroed before arming", ok, "torque input 0 when armed");
    }
    {
        Bench b;
        bool ok = b.start();
        b.override_torque = [](double) { return std::nan(""); };
        b.cycle();
        b.cycle();
        ok = ok && b.supervisor.mode() == Mode::Fault;
        b.override_torque = nullptr;
        b.run_ms(8);  // Reset within the window, before the links have fallen far.
        b.reset_button = true;
        b.run_ms(30);
        ok = ok && b.supervisor.mode() == Mode::Disarmed && !b.rig.armed();
        report("R4", "A valid reset ends disarmed, not running", ok, "new arm press needed");
    }
    {
        Bench b;
        b.lift();
        b.rig.faults.to_drive_cut = true;
        b.arm_button = true;
        b.run_ms(400);
        const bool ok = b.supervisor.mode() != Mode::Active && !b.rig.armed();
        report("R5", "Drive does not answer the arm request", ok,
               "Pi " + faultNames(b.supervisor.faults()));
    }
    {
        // A program without the supervisor clears errors and arms with the button held down.
        Bench b;
        bool ok = b.start();
        b.rig.faults.supply_cut_by_estop = false;
        b.rig.faults.estop_pressed = true;
        b.rig.run(10000);
        ok = ok && !b.rig.armed();
        b.rig.send(DriveAction::ClearErrors, 0.0);
        b.rig.run(1000);
        b.rig.send(DriveAction::EnterClosedLoop, 0.0);
        b.rig.run(1000);
        ok = ok && b.rig.armed() == !v051;
        report("R6", "Drive input alone, button held, foreign re-arm", ok,
               v051 ? "refused by the drive" : "drive arms: hazard reproduced");
    }
    {
        Bench b;
        report("R7", "Links lifted from the other side", b.start(-1.0),
               "runs, no false angle limit");
    }
    for (const bool elbow : {false, true}) {
        // A nut or a glued magnet slipped between two runs.
        Bench b;
        (elbow ? b.rig.faults.elbow_magnet_slip : b.rig.faults.motor_magnet_slip) = 5.0 * kDeg;
        b.run_ms(20);
        b.rig.send(DriveAction::ClearErrors, 0.0);  // The jump itself is not under test.
        const bool ok = !b.start() && !b.rig.armed() && b.rig.driveError() == 0 &&
                        b.supervisor.faults() == kRestCheckMissing;
        report(elbow ? "R10" : "R8",
               elbow ? "Elbow slip of 5 deg found before a run"
                     : "Shoulder slip of 5 deg found before a run",
               ok, "Pi " + faultNames(b.supervisor.faults()));
    }
    {
        Bench b;
        bool ok = b.start();
        b.override_torque = [](double) { return std::nan(""); };
        b.run_ms(8);
        b.override_torque = nullptr;
        b.rig.held = true;
        b.rig.hand_speed = 0.0;
        b.reset_button = true;
        b.run_ms(200);
        ok = ok && b.supervisor.mode() == Mode::Disarmed;
        b.arm_button = true;
        b.run_ms(100);
        ok = ok && !b.rig.armed() && b.supervisor.faults() == kRestCheckMissing;
        report("R9", "Every run needs a new rest check", ok, "arming refused");
    }
    {
        // While the drive was silent nobody counted the turns, so the cable may be wound up.
        Bench b(1, SafetyConfig{});
        b.run_ms(1100);
        b.rig.faults.from_drive_cut = true;
        b.run_ms(150);
        b.rig.faults.from_drive_cut = false;
        b.run_ms(1100);
        b.arm_button = true;
        b.run_ms(100);
        const std::string before = faultNames(b.supervisor.faults());
        bool ok = !b.rig.armed() && b.supervisor.faults() == kTurnsUnknown;
        b.arm_button = false;
        b.cable_checked = true;
        b.run_ms(20);
        ok = ok && b.supervisor.faults() == kNone;
        report("R11", "Cable check needed after the drive was silent", ok, "Pi " + before);
    }
}

}  // namespace

int main(int argc, char** argv) {
    csv = argc > 1 && std::strcmp(argv[1], "--csv") == 0;
    for (const bool old_firmware : {false, true}) {
        v051 = old_firmware;
        std::printf("# Firmware %s\n", v051 ? "0.5.1" : "0.5.6");
        rides("N0", "Normal running, no fault", [](Bench&) {});
        sensor_faults();
        link_faults();
        program_faults();
        power_and_estop();
        speed_limits();
        restart_rules();
    }
    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
