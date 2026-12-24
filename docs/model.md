# Model and control design

All quantities are in SI units. Angles are absolute, zero hanging down and $`\pi`$ upright, with
counter-clockwise positive.

## Equations of motion

The motor turns link 1 about the shoulder, without a gearbox. Link 2 hangs from the end of link 1
and turns freely about the elbow. Two joints, one motor: the system is underactuated, and is also
known as the Pendubot.

| Symbol | Meaning |
| --- | --- |
| $`m_i, l_i, I_i`$ | mass, joint to centre of mass, inertia about the centre of mass of link $`i`$ |
| $`L_1`$ | shoulder to elbow. $`I_1`$ includes the motor's rotor |
| $`b_i, c_i`$ | viscous and dry friction of joint $`i`$ |
| $`\tau`$ | motor torque |

With $`\Delta = \theta_1 - \theta_2`$, the centre of mass of link 2 has the squared speed

```math
L_1^2\dot\theta_1^2 + l_2^2\dot\theta_2^2 + 2 L_1 l_2\dot\theta_1\dot\theta_2\cos\Delta.
```

Define

```math
\begin{aligned}
J_1 &= I_1 + m_1 l_1^2 + m_2 L_1^2, & J_2 &= I_2 + m_2 l_2^2, & h &= m_2 L_1 l_2,\\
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
&= \tau - f_1 + f_2,\\
h\cos\Delta\,\ddot\theta_1 + J_2\ddot\theta_2 - h\sin\Delta\,\dot\theta_1^2 + G_2\sin\theta_2
&= -f_2.
\end{aligned}
```

Friction acts on the speed of each joint, $`\omega_1 = \dot\theta_1`$ and
$`\omega_2 = \dot\theta_2 - \dot\theta_1`$. So elbow friction pushes the links in opposite
directions:

```math
f_i = b_i\omega_i + c_i\tanh(\omega_i/\omega_s).
```

The $`\tanh`$ is a smooth stand-in for dry friction. It lets a joint creep where real friction
would hold it still.

### Linearisation

`DoublePendulum::linearize()` gives the exact derivatives at any state, moving or not. The swing-up
needs that. At rest upright they reduce to

```math
\begin{bmatrix}J_1 & h\\ h & J_2\end{bmatrix}\delta\ddot\theta =
\begin{bmatrix}G_1 & 0\\ 0 & G_2\end{bmatrix}\delta\theta -
\begin{bmatrix}b_1 + b_2 & -b_2\\ -b_2 & b_2\end{bmatrix}\delta\dot\theta +
\begin{bmatrix}1\\ 0\end{bmatrix}\delta\tau.
```

Both gravity terms push away from upright, so there are two unstable modes. The one motor can still
control all four states. The elbow must be moved *through* the upper link: to push the lower link to
the left, the upper one first moves right.

## Values of the rig

From `hardware/generated/plant_parameters.json`, for the links in the 3D model:

| Quantity | Value |
| --- | --- |
| $`J_1, J_2, h`$ | 1.15, 0.318 and 0.294 g·m² |
| $`G_1, G_2`$ | 0.0795 and 0.0192 N·m |
| Torque limit | 0.10 N·m |
| Unstable modes | 6.6 and 11.2 rad/s, so an error doubles in 0.06 s |
| Dry friction, assumed | 0.008 N·m at the shoulder, 0.0002 N·m at the elbow |

## Integration

The simulator uses fourth-order Runge-Kutta with a fixed step of 0.5 ms and constant torque over
each 2 ms control period. A test swings the undamped pendulum for 60 s and limits the energy error
to one millionth of the starting energy.

## State observer

The encoders give angles, not speeds, and the difference of two noisy readings is a poor speed.
`StateObserver` predicts each period with the full equations and the torque that was sent, then
corrects the prediction:

```math
\hat x_{k+1} = f(\hat x_k, \tau_k) + K\left(y_{k+1} - \begin{bmatrix}I & 0\end{bmatrix}
f(\hat x_k, \tau_k)\right).
```

$`K`$ is the steady Kalman gain of the upright model. The elbow encoder measures the angle between
the links, so $`y_2`$ is the sum of both readings and carries the noise of both.

## Swing-up

The motor cannot lift the links slowly, and a rule such as "add energy" brings only one of the two
angles where it should be. So `plan_swing_up` computes the motion in advance:

```math
\min_{\tau_0\ldots\tau_{N-1}} \;(x_N - x_{up})^\top P_f\,(x_N - x_{up}) +
\sum_{k=0}^{N-1}\left(r\tau_k^2 + \ell(x_k)\right), \qquad |\tau_k| \le 0.75\,\tau_{max}.
```

- $`\ell`$ costs speed, and strongly so beyond 14 rad/s at the shoulder or near the end of its cable.
- Differential dynamic programming with torque limits
  ([Tassa et al. 2014](https://doi.org/10.1109/ICRA.2014.6907001)) improves a sine-shaped first
  guess until it no longer gets better. Most guesses end somewhere else, so 48 are tried and the
  cheapest motion that arrives is kept.
- A quarter of the torque is left for corrections.

The rig follows the plan with a feedback gain for every period, from the Riccati recursion along the
motion (time-varying LQR): $`\tau = \tau_k - K_k(x - x_k)`$. At the end the balancing controller takes
over.

**After a fall**, `SettleController` acts as a spring and a damper on the shoulder, which can only
take energy out. Near hanging, an LQR also calms the lower link. The spring pulls to zero *turns*,
not to the nearest hanging position, so the cable unwinds.

## Balancing

All three controllers get their weights from the same cost, $`Q = \mathrm{diag}(33, 33, 0.25, 0.25)`$
and $`R = 1/\tau_{max}^2`$. In these units, full torque costs as much as an error of 10 degrees or
2 rad/s. Heavier weights would turn encoder noise into torque noise.

**Dry friction.** Uncompensated, the shoulder sticks, the lower link starts to fall, and both sway
for ever by a few degrees. So 80% of the expected friction, $`0.8\,c_1\tanh(\omega_1/0.1)`$, is added
to every torque.

**Reach.** From rest and without encoder noise, every controller catches both links up to 8° to the
same side, or the upper link alone up to 22°. With a swing-up plan, balancing starts within 5.7° of
upright. Farther away the links settle first and swing up.

### PID

```math
\tau = -K_p e_1 - K_i\!\int\! e_1\,dt - K_d\dot\theta_1 - K_{p2}e_2 - K_{d2}\dot\theta_2
```

One PID loop cannot balance two links, so this one adds a PD loop on the lower link. The five gains
come from the LQR of the model with $`\int e_1 dt`$ as a fifth state. The integral lets the shoulder
find the angle at which nothing falls, so a wrong elbow zero hurts it least.

### MPC

The model is discretised exactly for a torque held over each period. Every period the controller
solves

```math
\min_v \sum_{k=0}^{N-1}\left(x_k^\top Q x_k + v_k^\top R v_k\right) + x_N^\top P x_N
\quad\text{with}\quad x_{k+1} = A x_k + B v_k,\quad
|v_k - \hat d| \le \tau_{max}.
```

- **P** solves the discrete Riccati equation, so away from the limits the result equals LQR.
- **States are eliminated**, which leaves a problem in the 50 torques with simple bounds. A projected
  Newton method solves it, starting from the previous plan.
- **The disturbance estimate** $`\hat d`$ adds up a small share of each prediction error. It
  removes the steady error of a constant unknown torque.

### Neural network

The network is a function of the four errors, with two hidden layers of 32 tanh neurons:

```math
g(x) = \tanh\!\left(w_3^\top\tanh\!\left(W_2\tanh(W_1 x + b_1) + b_2\right)\right), \qquad
\tau(x) = \tfrac12\tau_{max}\left(g(x) - g(-x)\right).
```

The second formula makes left and right behave alike, and gives exactly zero torque upright.

`train_policy` teaches it to copy the MPC. Copying only the states that the MPC visits fails,
because small errors lead to states without examples. So the network drives the simulated links, the
MPC says what it would have done in each state reached, and the network is fitted again to all
examples (DAgger, [Ross et al. 2011](https://arxiv.org/abs/1011.0686)). Mass and friction vary by
20% in these runs. The error function is the mean squared torque error, minimised with Adam. The
network only balances. The swing-up is the planned one.

## Limits of this model

- Several values are assumed, see [assumptions.md](assumptions.md).
- The torque is applied instantly. The current loop, back-EMF, cogging and torque ripple are left
  out.
- The cable at the shoulder is a weak spring in reality, and is left out.
- The centres of mass lie about 0.4° beside the lines through the joints. Encoder zeros taken with
  the links hanging include this.
- An error of 1° in the elbow's zero makes the MPC and the network hold the shoulder about 5° off.
- Stability is shown in simulation from the tested starts, not proved for every start.
