# Model and control design

All quantities are in SI units. Angles are absolute, zero hanging down and $`\pi`$ upright, with
counter-clockwise positive.

## Single pendulum

A rigid link turns on a fixed pivot, with the motor shaft fixed to it (no gearbox).

| Symbol | Meaning |
| --- | --- |
| $`m, l_c, I_c`$ | link mass, pivot to centre of mass, inertia about the centre of mass |
| $`J_r`$ | motor rotor inertia |
| $`b, \tau_c, \omega_s`$ | viscous friction, Coulomb friction, speed that smooths its sign change |
| $`\tau`$ | motor torque |

The centre of mass moves on a circle, so its speed is $`l_c\dot\theta`$ and

```math
T = \tfrac12 J\dot\theta^2,\quad J = I_c + m l_c^2 + J_r,\qquad
V = m g l_c (1 - \cos\theta).
```

The motor and friction do the work $`(\tau - \tau_f)\,\delta\theta`$, with
$`\tau_f = b\dot\theta + \tau_c\tanh(\dot\theta/\omega_s)`$. The Euler-Lagrange equation
$`\frac{d}{dt}\frac{\partial L}{\partial\dot\theta} - \frac{\partial L}{\partial\theta} = \tau - \tau_f`$ gives

```math
J\ddot\theta = \tau - b\dot\theta - \tau_c\tanh(\dot\theta/\omega_s) - m g l_c\sin\theta.
```

The $`\tanh`$ is a smooth stand-in for dry friction. It lets the link creep where real friction
would hold it still.

### Linearisation

Holding an angle $`\theta_e`$ takes $`\tau_e = m g l_c\sin\theta_e`$. For small deviations, and
without Coulomb friction,

```math
\frac{d}{dt}\begin{bmatrix}\delta\theta\\ \delta\omega\end{bmatrix} =
\begin{bmatrix}0 & 1\\ -\frac{m g l_c\cos\theta_e}{J} & -\frac{b}{J}\end{bmatrix}
\begin{bmatrix}\delta\theta\\ \delta\omega\end{bmatrix} +
\begin{bmatrix}0\\ \frac1J\end{bmatrix}\delta\tau.
```

Upright, $`\cos\theta_e = -1`$ and the gravity term turns positive, which makes the pendulum
unstable.

### Reach of the motor

At rest, the motor can only bring the link back if its torque exceeds gravity:
$`\tau_{max} > m g l_c|\sin\delta\theta|`$. With less torque than $`m g l_c`$, a link released
beyond that angle falls whatever the controller does, and it needs a swing-up.

## Double pendulum

Link 2 hangs from the end of link 1, at the distance $`L_1`$ from the pivot. With
$`\Delta = \theta_1 - \theta_2`$, the centre of mass of link 2 has the squared speed

```math
L_1^2\dot\theta_1^2 + l_{c2}^2\dot\theta_2^2 +
2 L_1 l_{c2}\dot\theta_1\dot\theta_2\cos\Delta.
```

Define

```math
\begin{aligned}
J_1 &= I_1 + m_1 l_{c1}^2 + m_2 L_1^2, & J_2 &= I_2 + m_2 l_{c2}^2, & h &= m_2 L_1 l_{c2},\\
G_1 &= (m_1 l_{c1} + m_2 L_1) g, & G_2 &= m_2 l_{c2} g.
\end{aligned}
```

The Euler-Lagrange equations are

```math
\begin{aligned}
J_1\ddot\theta_1 + h\cos\Delta\,\ddot\theta_2 + h\sin\Delta\,\dot\theta_2^2 + G_1\sin\theta_1
&= \tau_1 - \tau_2 - b_1\dot\theta_1 + b_2(\dot\theta_2 - \dot\theta_1),\\
h\cos\Delta\,\ddot\theta_1 + J_2\ddot\theta_2 - h\sin\Delta\,\dot\theta_1^2 + G_2\sin\theta_2
&= \tau_2 - b_2(\dot\theta_2 - \dot\theta_1).
\end{aligned}
```

Motor 2 sits between the links. Its torque and friction act on the relative angle
$`\theta_2 - \theta_1`$, so they appear in both equations with opposite signs.

### Linearisation

At an equilibrium the rates and accelerations are zero, so the centrifugal terms and the change of
the mass matrix drop out:

```math
M(\theta_e)\,\delta\ddot\theta = -\begin{bmatrix}G_1\cos\theta_{1e} & 0\\
0 & G_2\cos\theta_{2e}\end{bmatrix}\delta\theta -
\begin{bmatrix}b_1 + b_2 & -b_2\\ -b_2 & b_2\end{bmatrix}\delta\dot\theta +
\begin{bmatrix}1 & -1\\ 0 & 1\end{bmatrix}\delta\tau.
```

Upright, **both** gravity terms change sign.

## Values of the rig

From `hardware/generated/plant_parameters.json`, for the arm in the 3D model:

| Quantity | Value |
| --- | --- |
| Moving mass, pivot to its centre | 0.0739 kg, 0.0998 m |
| Total inertia $`J`$ | 0.001468 kg·m² |
| Largest gravity torque $`m g l_c`$ | 0.0724 N·m |
| Torque limit | 0.10 N·m |
| Fall rate $`\lambda`$ | 7.0 rad/s, so an error doubles in 0.1 s |
| Dry friction, assumed | 0.008 N·m |

## Integration

The simulator uses fourth-order Runge-Kutta with a fixed step of 0.5 ms and constant torque over
each 2 ms control period. The tests swing both undamped pendulums for 60 s and limit the energy
error to 1e-8 (single) and 1e-6 (double) of the starting energy.

## PID

With $`\tau = \tau_e + K_p e + K_i\int e\,dt - K_d\dot\theta`$ and
$`e = \theta_e - \theta`$, the linear loop has the characteristic polynomial

```math
s^3 + (K_d\beta - a_{22})s^2 + (K_p\beta - a_{21})s + K_i\beta, \qquad \beta = 1/J.
```

`designPid()` matches it to $`(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p)`$. Here
$`a_{21}, a_{22}`$ are the entries of the linear model above. The rig uses
$`\omega_n = 12`$ rad/s, $`\zeta = 0.9`$ and $`p = 2`$ rad/s.

## MPC

The model is discretised exactly for a torque held over each period. Every period the controller
solves

```math
\min_v \sum_{k=0}^{N-1}\left(x_k^\top Q x_k + v_k^\top R v_k\right) + x_N^\top P x_N
\quad\text{with}\quad x_{k+1} = A x_k + B v_k,\quad
|\tau_e + v_k - \hat d| \le \tau_{max}.
```

- **P** solves the discrete Riccati equation, so away from the limits the result equals LQR.
- **States are eliminated**, which leaves a problem in the N torques with simple bounds. A projected
  Newton method solves it, starting from the previous plan.
- **The disturbance estimate** $`\hat d`$ adds up a small share of each prediction error. It
  removes the steady error of a constant unknown torque.

The rig uses $`N = 50`$ periods of 2 ms, $`Q = \mathrm{diag}(33, 0.22)`$ and
$`R = 1/\tau_{max}^2`$. In these units, full torque costs as much as an error of 10 degrees or
2 rad/s. Heavier weights would turn encoder noise into torque noise.

The model is linear about upright, but this motor is strong enough to lift the arm directly. While
the arm is far away the best plan is full torque, so the wrong model does no harm there.

## Energy swing-up

Without friction, the energy $`E = \tfrac12 J\dot\theta^2 + m g l_c(1 - \cos\theta)`$ changes only
through the motor: $`\dot E = \tau\dot\theta`$. At rest upright it is $`E_{up} = 2 m g l_c`$. So

```math
\tau = \tau_s\,\mathrm{sat}\!\left(\frac{E_{up} - E}{0.05\,E_{up}}\right)\mathrm{sign}(\dot\theta)
```

adds energy until the arm has just enough to arrive upright. The torque $`\tau_s`$ is 40% of the
limit. It only has to exceed the dry friction, however heavy the arm is.

**The catch.** Near upright and without friction, $`e = \theta - \pi`$ follows
$`\ddot e = \lambda^2 e + \tau/J`$ with $`\lambda = \sqrt{m g l_c/J}`$. Its growing part is

```math
z = e + \dot e/\lambda, \qquad \dot z = \lambda\left(z + \frac{\tau}{m g l_c}\right).
```

The motor can bring $`z`$ back to zero only while $`|z| < \tau_{max}/(m g l_c)`$. The controller
hands over to the MPC at 70% of that range, or of 0.6 rad if the range is larger, because the linear
model holds up to about there. It swings again if the whole range is left.

## Neural network

The network is a function of angle error and speed, with two hidden layers of 32 tanh neurons:

```math
g(x) = \tanh\!\left(w_3^\top\tanh\!\left(W_2\tanh(W_1 x + b_1) + b_2\right)\right), \qquad
\tau(x) = \tfrac12\tau_{max}\left(g(x) - g(-x)\right).
```

The second formula makes left and right behave alike, and gives exactly zero torque upright.

`train_policy` teaches it to copy the MPC. Copying only the states that the MPC visits fails,
because small errors lead to states without examples. So the network drives the simulated arm, the
MPC says what it would have done in each state reached, and the network is fitted again to all
examples (DAgger, [Ross et al. 2011](https://arxiv.org/abs/1011.0686)). Mass and friction vary by
20% in these runs. The error function is the mean squared torque error, minimised with Adam.

The network has no memory, so it cannot estimate a disturbance. Dry friction can then hold the arm
off upright wherever $`|\tau(x) + m g l_c\sin e| < \tau_c`$. In MuJoCo it stops 0.8 degrees off.

## Limits of this model

- Several values are assumed, see [assumptions.md](assumptions.md).
- The torque is applied instantly. The current loop, back-EMF, cogging and torque ripple are left
  out.
- No controller limits speed. The safety supervisor and the drive do.
- No controller can see a constant encoder offset: it holds the link at the wrong angle by that
  amount. Calibrate the zero.
- Stability is shown in simulation from the tested starts, not proved for every start.
