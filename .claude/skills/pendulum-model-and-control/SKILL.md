---
name: pendulum-model-and-control
description: Derive, check or simulate a single, double or rotary pendulum model, and design or review its PID, computed torque, LQR, MPC, swing-up or learned controller.
---

# Pendulum model and control

In this repository the derivation is in `docs/model.md`, the code in `src/`, the tuning in `src/controllers.cpp`, and the checks in `tests/`. The robot is a double pendulum with both joints driven by motors in the tower, through belts, and both links turn without end. It follows reference angles with `pid`, `mpc`, `neural`, `cascade` (loops inside the ODrive) or `rl` (trained with `python/pendulum_lab`, see `docs/simulation.md`). There is no swing-up, because each motor can lift its link. The other layouts below are for new mechanisms and for the first version in the git history.

One model feeds everything: the C++ plant, the MuJoCo and Gazebo files and the controller design. A sign or unit mistake here reaches the motor, so every result below ends with a check that can fail.

## 1. Fix the rig before the maths

Write these down first, and ask if any is unknown. They change the equations.

- **Layout:** motor at the pivot; rotary (Furuta) arm with a passive link; cart; a double pendulum with the motor at the shoulder and a passive elbow; or a double pendulum with both joints driven.
- **Where motor 2 stands:** on the base, through a belt or hollow shaft, or on link 1. This changes the torque terms, see section 2.
- **Travel:** endless or limited, and what limits it: a cable, a stop or nothing.
- **Actuated and measured joints:** list both. Count inputs against degrees of freedom.
- **Parameters:** mass, distance to the centre of mass, inertia about the centre of mass, link length, viscous and Coulomb friction, reflected rotor inertia, torque limit, sample time.

Conventions, used in every file:

- SI units, radians. Zero is hanging straight down, positive is counter-clockwise, upright is pi.
- Double pendulum angles are **absolute**, measured from down. A sensor on the elbow reads the relative angle `q2 - q1`, and one on the base that follows the belt of link 2 reads `q2`. Convert in one place only.
- State order is `[q1, q2, w1, w2]`.

## 2. Models

Single link, with `J = I + m l^2 + J_rotor`:

    J q'' = tau - b q' - tau_c sign(q') - m g l sin(q)

Double pendulum, with real links rather than point masses. `L1` is the length of link 1, `l1` and `l2` are distances to the centres of mass, `I1` and `I2` are about the centres of mass:

    M11 = I1 + m1 l1^2 + m2 L1^2
    M22 = I2 + m2 l2^2
    M12 = M21 = m2 L1 l2 cos(q1 - q2)
    h1 =  m2 L1 l2 sin(q1 - q2) w2^2
    h2 = -m2 L1 l2 sin(q1 - q2) w1^2
    G1 = (m1 l1 + m2 L1) g sin(q1)
    G2 = m2 g l2 sin(q2)
    M q'' + h + G = Q

With joint torques and viscous friction at the joints, the generalised forces for absolute angles are:

    Q1 = tau1 - tau2 - b1 w1 + b2 (w2 - w1)
    Q2 = tau2 - b2 (w2 - w1)

Friction at the elbow depends on the **relative** speed and acts on both links. Using `-b2 w2` alone is a common mistake.

**Both joints driven.** `tau1` and `tau2` are joint torques after the reduction, motor torque times `N`:

- Motor 2 on link 1: the equations above hold, with `Q1 = tau1 - tau2` and `Q2 = tau2`.
- Motor 2 on the base: it turns the absolute angle of link 2, so `Q1 = tau1` and `Q2 = tau2`. The shoulder feels no reaction. The repository puts all friction between each drive and the tower, so on absolute speeds. Friction of the elbow bearings between the links would be relative; it is left out.
- For motors on the base with ratio `N`, add `N^2 J_rotor` to `M11` and to `M22`. A motor carried by link 1 also adds its mass to link 1.
- In MuJoCo the elbow joint is relative. For a base motor use a fixed tendon with coefficients 1 and 1 over both joints, and put the motor and the rotor `armature` on the tendon.

For any other layout, derive with the Lagrangian in SymPy, print `M`, `h` and `G`, and keep the script in the repository.

## 3. Linearise from the model, not by hand

Compute `A` and `B` from the nonlinear function, with SymPy or central differences, at each equilibrium. For point masses about hanging:

    q1'' = [-(m1 + m2) g q1 + m2 g q2] / (m1 L1)
    q2'' = (m1 + m2) g (q1 - q2) / (m1 L2)

The denominators hold `m1`, not `m1 + m2` or `m2`. The project's first Python version, still in the git history, got this wrong.

## 4. Checks that must pass

Add each as an automated test.

1. **Energy:** no friction, no torque. Energy drift stays below a stated bound, and shrinks at the integrator's order when the step is halved.
2. **Independent derivation:** acceleration from the C++ code agrees with SymPy at random states, to about 1e-9 relative.
3. **Linearisation:** analytic `A`, `B` agree with central differences of the nonlinear code.
4. **Small swings:** simulated frequency matches the linear one. For a single link it is `sqrt(m g l / J)`.
5. **Dissipation:** with friction and no torque, energy never rises.
6. **Units:** check every term of every equation by hand once, and write units in the parameter names or comments.
7. **MuJoCo:** `qacc` from `mj_forward` agrees with the model at several states, including one with torque. Set joint `damping`, `armature` and `frictionloss` to the same parameters. For two motors, test each torque alone and both together: this catches a swapped `Q1`.

## 5. Controller order

Move to the next step only after the current one works in simulation with sampling, delay, encoder quantisation, noise, torque limits and 20% parameter error.

1. **PID** about hanging, then upright. Filter the derivative, take it on the measurement, and add anti-windup. A PID on one angle does not stabilise an underactuated double pendulum.
2. **LQR** about upright. Check controllability first. Discretise exactly, with a zero-order hold at the real sample time, and solve the **discrete** Riccati equation. Start from Bryson's rule: `Q_ii = 1 / x_max^2`, `R = 1 / u_max^2`. Confirm all closed-loop eigenvalues lie inside the unit circle.
3. **Observer.** Encoders give angle, not speed. Use a Kalman filter or a filtered difference. At 14 bits and 1 kHz, one count of raw difference is 0.38 rad/s.
4. **Swing-up.** For a double pendulum with a free elbow, plan it by trajectory optimisation and follow it with time-varying LQR. For one link, use energy shaping, then switch to LQR inside a measured region of attraction, with hysteresis. For a single link with `E = J w^2 / 2 - m g l cos(q)` and `E_up = m g l`, use `tau = clip(k (E_up - E) sign(w))` with a kick at rest.
5. **MPC.** Use the discrete model, torque limits as hard constraints, soft angle limits, and the LQR cost matrix `P` as terminal cost. Measure worst-case solve time on the Pi, not on a laptop. Define what happens when the solver is late.
6. **Learning.** Only after LQR sets a baseline. Randomise parameters and delay, keep the same torque clamp and safety supervisor outside the policy, and compare on the same starting states.

### With both joints driven

The mechanism is fully actuated, so the order changes:

1. **Gravity compensation with PD** on both joints, torque clamped. `G(q)` alone must hold every pose within the torque limit.
2. **Computed torque:** `Q = M(q) (a_ref - Kd e_w - Kp e_q) + h + G + friction`. Start slow and keep the bandwidth below a quarter of the first belt resonance.
3. **LQR or MPC** where torque limits matter. Swing-up is needed only if a joint cannot lift its link.
4. **Free elbow as an experiment:** take the belt of link 2 off, or the rotor keeps loading it. Then use the order above. This robot has no sensor at the elbow, so the experiment needs one first.

**Endless rotation.** Keep two numbers for each joint: the count of turns, for logs and moves of several turns, and the wrapped angle for the error. Compute the error as `atan2(sin(q - ref), cos(q - ref))` when only the pose matters. Test the passage through +180° and after many turns, in both directions. With no stop, a speed limit is the only bound on energy.

## 6. Identify the real parameters

The model is linear in its parameters, so fit them by least squares: `Y(q, w, a) p = Q`, with `p = [M11, M22, m2 L1 l2, G1/sin, G2/sin, b1, b2, tau_c1, tau_c2]`.

1. Move both joints together with several sine waves, inside the torque limit, after the person beside the rig says yes.
2. Filter angle, `Y` and torque with the same zero-phase filter, then differentiate.
3. Look at the condition number of the scaled `Y`. If it is high, move more, do not trust the fit.
4. Test on a second run that was not used in the fit, and compare with CAD values.

On simulated logs with 14-bit motor encoders behind 3.75:1 and torque noise, 30 seconds gave every parameter within 4 %. Real belts and cogging will be worse.

## 7. Saturation decides feasibility

The holding torque at horizontal is `m g l`; for link 1 of a double pendulum it is `(m1 l1 + m2 L1) g`. Compare it with the torque limit before tuning anything. If the limit is lower, a swing-up is required and the region LQR can recover from is small: report that region, measured by simulation over a grid.

## 8. Report

Give the parameters with their source (CAD, weighed, identified or assumed), `A`, `B`, gains, closed-loop eigenvalues, peak torque, region of attraction, and which checks ran. Never call a controller stable on hardware from simulation alone.
