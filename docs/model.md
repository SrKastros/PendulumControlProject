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
$`a_{21}, a_{22}`$ are the entries of the linear model above.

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

## Limits of this model

- The torque is applied instantly. The current loop, back-EMF, cogging and torque ripple are left
  out.
- Neither controller limits speed, and the MPC only limits torque.
- No controller can see a constant encoder offset: it holds the link at the wrong angle by that
  amount. Calibrate the zero.
- Stability is shown in simulation from the tested starts, not proved for every start.
