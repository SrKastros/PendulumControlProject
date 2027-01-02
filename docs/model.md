# Model and control design

All quantities are in SI units. Angles are absolute, zero hanging down and $`\pi`$ upright, with
counter-clockwise positive.

## Equations of motion

Motor 1 turns link 1 about the shoulder. Motor 2 turns link 2 through a shaft inside the shoulder and a belt inside
link 1. That belt has the same number of teeth at both ends, so motor 2 sets the *absolute* angle of link 2, whatever
link 1 does. Two joints, two motors: the system is fully actuated.

| Symbol | Meaning |
| --- | --- |
| $`m_i, l_i, I_i`$ | mass, joint to centre of mass, inertia about the centre of mass of link $`i`$ |
| $`L_1`$ | shoulder to elbow |
| $`D_i`$ | inertia of drive $`i`$ at the link: motor rotor times the belt ratio squared, pulleys, shafts |
| $`b_i, c_i`$ | viscous and dry friction of drive $`i`$, at the link |
| $`\tau_i`$ | torque of drive $`i`$ at the link: motor torque times the belt ratio, 3.75 |

With $`\Delta = \theta_1 - \theta_2`$, the centre of mass of link 2 has the squared speed

```math
L_1^2\dot\theta_1^2 + l_2^2\dot\theta_2^2 + 2 L_1 l_2\dot\theta_1\dot\theta_2\cos\Delta.
```

Define

```math
\begin{aligned}
J_1 &= I_1 + m_1 l_1^2 + m_2 L_1^2 + D_1, & J_2 &= I_2 + m_2 l_2^2 + D_2, & h &= m_2 L_1 l_2,\\
G_1 &= (m_1 l_1 + m_2 L_1) g, & G_2 &= m_2 l_2 g.
\end{aligned}
```

The kinetic and potential energy are

```math
T = \tfrac12 J_1\dot\theta_1^2 + \tfrac12 J_2\dot\theta_2^2 +
h\dot\theta_1\dot\theta_2\cos\Delta, \qquad
V = G_1(1 - \cos\theta_1) + G_2(1 - \cos\theta_2),
```

and the Euler-Lagrange equations of $`T - V`$ give

```math
\begin{aligned}
J_1\ddot\theta_1 + h\cos\Delta\,\ddot\theta_2 + h\sin\Delta\,\dot\theta_2^2 + G_1\sin\theta_1
&= \tau_1 - f_1,\\
h\cos\Delta\,\ddot\theta_1 + J_2\ddot\theta_2 - h\sin\Delta\,\dot\theta_1^2 + G_2\sin\theta_2
&= \tau_2 - f_2.
\end{aligned}
```

Each friction acts between a drive and the tower, so it depends on the absolute speed of its own link:

```math
f_i = b_i\dot\theta_i + c_i\tanh(\dot\theta_i/\omega_s).
```

The $`\tanh`$ is a smooth stand-in for dry friction. It lets a joint creep where real friction would hold it still.

In short, with the mass matrix $`M(\Delta)`$: $`M\ddot\theta + n(\theta, \dot\theta) = \tau`$.
`DoublePendulum::inverse()` gives the torque of a wanted motion, and `DoublePendulum::linearize()` the exact derivatives at any
state, dry friction left out.

## Values of the robot

From `hardware/generated/plant_parameters.json`, computed from the 3D model:

| Quantity | Value |
| --- | --- |
| $`J_1, J_2, h`$ | 2.95, 0.353 and 0.141 g·m² |
| $`G_1, G_2`$ | 0.203 and 0.0099 N·m |
| Torque limit at each link | 0.40 N·m (about 4.64 A with the ideal ratio and configured torque constant, below the 5 A limit) |
| Dry friction, estimated | 0.019 N·m at each link |

Link 2 is nearly balanced, and its dry friction is larger than its weight. So it can stay where it is when the motors are
off, and the operator has to hang it straight.

## Integration

The simulator uses fourth-order Runge-Kutta with a fixed step of 0.5 ms and constant torque over each 4 ms control
period. A test swings the undamped pendulum for a minute and limits the energy error.

## State observer

The encoders give angles, not speeds, and the difference of two noisy readings is a poor speed. `StateObserver` predicts
each period with the full equations and the torque that was sent, then corrects the prediction with a steady Kalman gain. Besides
the four states it estimates two unexplained accelerations. So friction or weight that the model has wrong shifts these two, not
the speeds.

## Motion

`ReferenceGenerator` turns "go to 90°" or "turn at 5 rad/s" into smooth motion with limited speed (6 rad/s) and
acceleration (18 rad/s²). It takes the shorter way round. Because both links turn without end, there is no travel limit.

## Following it

`pid`, `mpc` and `neural` are the same `TrackingController` with another law for the errors:

```math
\tau = \underbrace{M\ddot\theta_r + n(\theta_r, \dot\theta_r)}_{\text{torque of the wanted motion}} +
v(e) - \hat d, \qquad e = x - x_r, \qquad |\tau_i| \le \tau_{max}.
```

$`\hat d`$ is an estimate of the constant unknown torque: a tenth of each prediction error is added to it every period. It removes steady
errors. The PID leaves it out, because its integral does the same.

### PID

```math
v = -M(\Delta_r)\left(3w\,\dot e_\theta + 3w^2 e_\theta + w^3\!\int\! e_\theta\,dt\right), \qquad w = 20\ \text{rad/s}
```

The mass matrix turns the two coupled links into two simple ones. The gains put all three poles of each at $`-w`$. The integral
stops while its motor is at the limit.

### MPC

Every period the model is linearised about the reference and discretised with steps of 10 ms. The controller solves

```math
\min_v \sum_{k=0}^{9}\left(e_k^\top Q e_k + v_k^\top R v_k\right) + e_{10}^\top P e_{10}
\quad\text{with}\quad e_{k+1} = A e_k + B v_k
```

and with the torque limits, less what the motion itself needs.

- **P** solves the discrete Riccati equation, so away from the limits the result equals LQR.
- **Q and R** are chosen so that one joint alone would return like a critically damped one at 25 rad/s.
- **States are eliminated**, which leaves a problem in 20 torques with simple bounds. A projected Newton method solves it,
  starting from the previous plan. Execution time depends on the host and scheduler. The simulated period does not establish a real-time guarantee on a Raspberry Pi.

### Neural network

The network takes the four errors and the sine and cosine of both reference angles, and has two hidden layers of 32 tanh
neurons. Its output is made odd in the error,

```math
v(e, p) = \tfrac12 S\left(g(e, p) - g(-e, p)\right),
```

so without an error it adds exactly nothing. `train_policy` asks the MPC what it would do for 120,000 random errors at random
poses, and fits the network to the answers with Adam. Its error on new examples is 0.05 and 0.02 N·m for the two motors. The errors
used in training go far beyond those seen in motion.

### Loops inside the drive

`cascade` sends the wanted angle, speed and model torque, and leaves the errors to the ODrive. Its firmware runs, at 8 kHz and in turns
of the motor,

```math
\dot q_w = \dot q_{in} + k_p (q_{in} - q), \qquad
\tau = \tau_{in} + k_v(\dot q_w - \dot q) + k_i\!\int\!(\dot q_w - \dot q)\,dt,
```

with limits on speed and torque. `AxisLaw` repeats it in the simulations, and `pendulum_lab/drive.py` for training. The gains are
in `config/drive.json`. The second axis has about one eighth of the first axis’s effective diagonal inertia, so its $`k_v`$ and $`k_i`$ are four times lower.

### Reinforcement learning

`rl` is a network of two layers of 64 neurons that gives the torque itself, without the model. PPO trained it on robots that all
differ from the model. [simulation.md](simulation.md#the-task) has the observations, rewards and ranges.

## Results

`./build/pendulum_sim --controller all` lets both links go up, fold, stretch out level, turn in opposite ways and come down:

| Controller | Largest error, link 1 / link 2 | With 20 % more mass and friction |
| --- | --- | --- |
| `pid` | 0.30° / 0.28° | 0.73° / 0.46° |
| `mpc` | 0.36° / 0.38° | 0.73° / 0.70° |
| `neural` | 0.35° / 0.39° | 0.72° / 0.71° |
| `cascade` | 1.39° / 1.39° | 1.56° / 1.44° |
| `rl` | 0.73° / 0.43° | 1.06° / 0.55° |

Here every command arrives a whole period late, the worst case expected. At 6 rad/s a link moves 1.4° in that time, which is the error of
`cascade`: it cannot correct for the delay. Without it, its error is 0.3°.

`./build/pendulum_mujoco` repeats this on a MuJoCo model of the same masses. The accelerations differ by less than 1 % and the motion by
less than 0.2°.

## Limits of this model

- Several values are assumed, see [assumptions.md](assumptions.md).
- **Belts are taken as rigid**, and plastic parts too. Real belts stretch, so a link can oscillate a little against its
  motor, and the motor encoder does not see it. If the arm hums, lower the bandwidths in `src/controllers.cpp` and
  `controllers.hpp`.
- The encoder is accurate to about 0.8° at the motor, which is 0.2° at the link.
- The torque is applied instantly. The current loop, back-EMF, cogging and torque ripple are left out.
- Stability is shown in simulation from the tested starts, not proved for every start.
