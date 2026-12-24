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
#include <string>

#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/hw/sim_rig.hpp"

using namespace pendulum;
using namespace pendulum::hw;
using sim::SimRig;

namespace {

constexpr double kDeg = kPi / 180.0;

bool csv = false;
bool two_encoders = false;  ///< Rig variant under test.
bool v051 = false;          ///< Drive firmware under test: 0.5.1 instead of 0.5.6.
int failures = 0;

sim::DriveConfig driveConfig() {
    sim::DriveConfig c;
    c.firmware = v051 ? Firmware::V0_5_1 : Firmware::V0_5_6;
    return c;
}

/// Rig, supervisor and a simple balancing controller that sways around upright.
struct Bench {
    SimRig rig;
    SafetySupervisor supervisor;
    bool process_running = true;  ///< False models a crashed program.
    bool arm_button = false;
    bool reset_button = false;
    std::function<double(double)> override_torque;

    explicit Bench(unsigned seed = 1) : rig({}, driveConfig(), 0.0, seed), supervisor(limits()) {}

    static SafetyConfig limits() {
        SafetyConfig c;
        c.has_arm_encoder = two_encoders;
        c.angle_min = kPi - 30.0 * kDeg;
        c.angle_max = kPi + 30.0 * kDeg;
        return c;
    }

    double controller() const {
        const double t = static_cast<double>(rig.now()) * 1e-6;
        const double w = 2.0 * kPi * 1.0;
        const double target = 10.0 * kDeg * std::sin(w * t);
        const double rate = 10.0 * kDeg * w * std::cos(w * t);
        const double error = wrapAngle(supervisor.angle() - kPi - target);
        return -0.3 * error - 0.015 * (supervisor.speed() - rate);
    }

    void cycle() {
        if (process_running) {
            SupervisorInput in;
            in.now = rig.now();
            in.drive = rig.feedback();
            in.arm = rig.read();
            in.estop_closed = rig.closed();
            in.arm_request = arm_button;
            in.reset_request = reset_button;
            supervisor.observe(in);
            double torque = controller();
            if (override_torque) torque = override_torque(torque);
            const SupervisorOutput out = supervisor.decide(torque);
            rig.send(out.action, out.torque);
        }
        rig.run(2000);
    }

    void run_ms(int ms) {
        for (int i = 0; i < ms / 2; ++i) cycle();
    }

    /// Lets the arm hang for the rest check, then lifts it upright by hand.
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
    double limit_deg = 30.0;    ///< Largest accepted arm movement before the motor is off.
};

/// Runs a fault that must stop the motor.
void stops(const char* id, const char* what, const std::function<void(Bench&)>& inject,
           const Expect& expect) {
    double worst_ms = 0.0, worst_travel = 0.0;
    std::uint32_t first_pi = 0, first_drive = 0;
    bool ok = true;
    // Eight points of the sway, so the result does not depend on one lucky phase.
    for (int phase = 0; phase < 8; ++phase) {
        Bench b(10u + static_cast<unsigned>(phase));
        ok = ok && b.start();
        b.run_ms(phase * 124);
        ok = ok && b.rig.armed();
        const Micros t0 = b.rig.now();
        const double a0 = b.rig.angle();
        inject(b);
        while (b.rig.armed() && b.rig.now() - t0 < 1000000) b.cycle();
        const double travel = std::abs(b.rig.angle() - a0) / kDeg;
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
    if (!two_encoders) {
        // Documents a hazard: nothing can see a slowly slipping magnet.
        Bench b;
        bool ok = b.start();
        b.rig.faults.motor_magnet_drift = 20.0 * kDeg;
        for (int i = 0; i < 1000 && b.rig.armed(); ++i) b.cycle();
        const std::uint32_t f = b.supervisor.faults();
        ok = ok && b.rig.faults.motor_magnet_slip > 5.0 * kDeg;
        char text[96];
        std::snprintf(text, sizeof text, "slip reached %.0f deg before a stop, Pi %s",
                      b.rig.faults.motor_magnet_slip / kDeg, faultNames(f).c_str());
        report("S9", "Motor magnet creeps at 20 deg/s: hazard", ok, text);
        return;
    }
    stops("S6", "Arm encoder unplugged", [](Bench& b) { b.rig.faults.arm_encoder_open = true; },
          {12, kArmEncoderLost, 0});
    stops("S7", "Arm encoder frozen, frames valid",
          [](Bench& b) { b.rig.faults.arm_encoder_frozen = true; }, {30, kEncoderFrozen, 0});
    stops("S8", "Arm magnet too weak", [](Bench& b) { b.rig.faults.arm_magnet_weak = true; },
          {12, kMagnet, 0});
    stops("S9", "Motor magnet creeps at 20 deg/s",
          [](Bench& b) { b.rig.faults.motor_magnet_drift = 20.0 * kDeg; },
          {300, kEncodersDisagree, 0});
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
        // Start at every point of the sway; the motor must be off soon after the window edge.
        bool ok = true;
        double past = 0.0;
        for (int phase = 0; phase < 8; ++phase) {
            Bench b;
            ok = ok && b.start();
            b.run_ms(phase * 124);
            b.override_torque = [](double) { return 100.0; };
            for (int i = 0; i < 500 && b.rig.armed(); ++i) b.cycle();
            ok = ok && !b.rig.armed() && (b.supervisor.faults() & kAngleLimit);
            past = std::max(past, (b.rig.angle() - Bench::limits().angle_max) / kDeg);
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

void speed_limits() {
    // The arm swings freely past the window, so only the drive limits speed.
    sim::PlantConfig plant;
    SimRig rig(plant, driveConfig(), 0.0, 5);
    rig.run(1000);
    rig.send(DriveAction::EnterClosedLoop, 0.0);
    const Micros t0 = rig.now();
    double top = 0.0;
    while (rig.now() - t0 < 3000000) {
        rig.run(2000);
        rig.send(DriveAction::Torque, 0.10);
        top = std::max(top, std::abs(rig.speed()) / (2.0 * kPi));
    }
    char text[96];
    std::snprintf(text, sizeof text, "top speed %.2f turn/s, drive limit 4.00, trip 4.80", top);
    report("L1", "Drive alone holds the speed limit", top < 4.8 && top > 3.0, text);

    // The same runaway with the supervisor's own speed limit in the loop.
    SafetyConfig c;
    c.has_arm_encoder = two_encoders;
    c.angle_min = -1000.0;
    c.angle_max = 1000.0;
    SimRig rig2(plant, driveConfig(), 0.0, 6);
    SafetySupervisor s(c);
    bool was_active = false;
    double top2 = 0.0;
    for (int i = 0; i < 2100; ++i) {
        SupervisorInput in;
        in.now = rig2.now();
        in.drive = rig2.feedback();
        in.arm = rig2.read();
        in.estop_closed = true;
        in.arm_request = i > 600;
        s.observe(in);
        const SupervisorOutput out = s.decide(0.10);
        rig2.send(out.action, out.torque);
        rig2.run(2000);
        was_active = was_active || s.mode() == Mode::Active;
        if (rig2.armed()) top2 = std::max(top2, std::abs(rig2.speed()));
    }
    std::snprintf(text, sizeof text, "top powered speed %.1f rad/s, limit 22.0, Pi %s", top2,
                  faultNames(s.faults()).c_str());
    report("L2", "Supervisor trips on speed",
           was_active && (s.faults() & kSpeedLimit) && !rig2.armed() && top2 < 24.0, text);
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
        b.run_ms(600);  // Long enough for the arm to fall out of the window.
        b.rig.faults.estop_pressed = false;
        b.arm_button = true;  // Held down across the reset.
        b.run_ms(100);
        ok = ok && b.supervisor.mode() == Mode::Fault && !b.rig.armed();
        // The arm fell out of the window, so after the reset the held arm button must do nothing.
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
        b.run_ms(8);  // Reset within the window, before the arm has fallen far.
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
        report("R7", "Arm lifted from the other side", b.start(-1.0), "runs, no false angle limit");
    }
    {
        // The nut or the glued magnet slipped between two runs.
        Bench b;
        b.rig.faults.motor_magnet_slip = 20.0 * kDeg;
        b.run_ms(20);
        b.rig.send(DriveAction::ClearErrors, 0.0);  // The jump itself is not under test.
        const bool ok =
            !b.start() && !b.rig.armed() && b.rig.driveError() == 0 &&
            b.supervisor.faults() ==
                static_cast<std::uint32_t>(two_encoders ? kEncodersDisagree : kRestCheckMissing);
        report("R8", "Slip of 20 deg found before a run", ok,
               "Pi " + faultNames(b.supervisor.faults()));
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
}

}  // namespace

int main(int argc, char** argv) {
    csv = argc > 1 && std::strcmp(argv[1], "--csv") == 0;
    for (const int variant : {0, 1, 2, 3}) {
        v051 = variant >= 2;
        two_encoders = variant % 2 == 1;
        std::printf("# Firmware %s, %s\n", v051 ? "0.5.1" : "0.5.6",
                    two_encoders ? "two encoders" : "one encoder");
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
