# Del centro de masa al control

La fuente de parámetros es [plant_parameters.json](../hardware/generated/plant_parameters.json), generado a partir del CAD. Son valores de diseño.

## ¿Qué mide el ángulo del codo?

Mira de frente, con el eje X hacia ti, Y a la derecha y Z hacia arriba. Las coordenadas de control son $`q=(q_1,q_2)`$, **ambas absolutas** desde la vertical hacia abajo, positivas en sentido antihorario. El codo de una cadena articulada convencional, en cambio, gira respecto del primer brazo. Con $`r=(q_1,q_2-q_1)`$:

```math
q=S r,\qquad S=\begin{bmatrix}1&0\\1&1\end{bmatrix},\qquad
\tau^\top\dot q=(S^\top\tau)^\top\dot r.
```

Un par **generalizado** aplicado en coordenadas relativas tiene, por tanto, componentes $`(\tau_1+\tau_2,\tau_2)`$. Si un tendón o un adaptador ya hace esa transformación, repetirla duplicaría la contribución del segundo motor. La correa interior ideal 1∶1 permite usar dos pares independientes en coordenadas absolutas. Los pares del curso ya están referidos a los brazos.

## Construye la energía

Pon $`u(q)=(\sin q,-\cos q)`$ en el plano YZ. Con $`L`$ la distancia hombro–codo y $`l_i`$ la distancia de cada articulación a su centro de masa, las posiciones son $`p_1=l_1u(q_1)`$ y $`p_2=Lu(q_1)+l_2u(q_2)`$. El término cruzado de la velocidad de la segunda masa usa $`u'(q_1)^\top u'(q_2)=\cos(q_1-q_2)`$. Añade las inercias en los centros de masa $`I_i`$ y las de la transmisión reflejadas a cada brazo $`D_i`$.

```math
\begin{aligned}
J_1 &= I_1 + m_1l_1^2 + m_2L^2 + D_1, & J_2 &= I_2 + m_2l_2^2 + D_2, \\
h &= m_2 L l_2, & \Delta &= q_1-q_2, \\
G_1 &= (m_1l_1 + m_2L)g, & G_2 &= m_2 l_2 g,\\
T &= \tfrac12 J_1 w_1^2+\tfrac12 J_2 w_2^2+h\cos\Delta\, w_1w_2, & w &= \dot q,\\
V &= G_1(1-\cos q_1) + G_2(1-\cos q_2).
\end{aligned}
```

La longitud hasta la punta fija el alcance. Sustituir $`l_2`$ por esa longitud falsearía el par de gravedad.

## Fuerzas, acoplamiento y pérdidas

En Euler–Lagrange, $`\frac{d}{dt}\partial_w T-\partial_q T+\partial_q V=\tau-f`$. Por ejemplo, al derivar $`h\cos\Delta\,w_2`$ en la primera fila aparece $`-h\sin\Delta(w_1-w_2)w_2`$. Al restar $`\partial_{q_1}T`$ se cancela el producto de velocidades y queda el término cuadrático positivo. Una elección de matriz de Coriolis y términos centrífugos es

```math
M=\begin{bmatrix}J_1&h\cos\Delta\\ h\cos\Delta&J_2\end{bmatrix},
\quad C=h\sin\Delta\begin{bmatrix}0&w_2\\-w_1&0\end{bmatrix},
\quad \tau=M\ddot q+Cw+g(q)+f(w).
```

- $`g_i(q)=G_i\sin q_i`$. En reposo horizontal el primer brazo necesita aproximadamente 0,203 N·m solo para compensar la gravedad.
- $`f_i=b_i w_i+c_i\tanh(w_i/0{,}05)`$ en C++, con $`w_i`$ en rad/s. Es una aproximación continua al rozamiento seco, sin enclavamiento estático.
- $`\det M\ge J_1J_2-h^2>0`$ para estos parámetros. Las aceleraciones se obtienen resolviendo el sistema lineal.
- $`\dot M-2C`$ es antisimétrica. Entonces $`\dot E=w^\top(\tau-f)`$ para $`E=T+V`$. Con par nulo y fricciones positivas, la energía continua no aumenta.

## Equilibrio y linealización

Para mantener $`q_*`$ en reposo en el modelo continuo se requiere $`\tau_*=g(q_*)`$. Sin par hay cuatro combinaciones de 0 y π módulo una vuelta. Abajo–abajo minimiza la energía potencial. Arriba–arriba la maximiza y es inestable sin control. Las dos posturas mixtas son puntos de silla.

Para $`x=(q,w)`$ y perturbaciones pequeñas de ese equilibrio, el modelo que usa [C++](../src/double_pendulum.cpp) omite la fricción seca y conserva la viscosa:

```math
\delta\dot x=A\delta x+B\delta\tau,\quad
A=\begin{bmatrix}0&I\\-M_*^{-1}K_g&-M_*^{-1}D_v\end{bmatrix},\quad
B=\begin{bmatrix}0\\M_*^{-1}\end{bmatrix},
\quad K_g=\mathrm{diag}(G_i\cos q_{*i}),\quad D_v=\mathrm{diag}(b_i).
```

Linealizar la tanh en cero sumaría $`c_i/0{,}05`$ al término viscoso, una pendiente grande que solo vale muy cerca del reposo. Fuera del equilibrio hay que derivar también la inercia y el acoplamiento. Con $`Ma=\tau-n`$ se obtiene $`M\,\delta a=\delta\tau-\delta n-(\delta M)a`$. En [bench.py](../python/pendulum_lab/bench.py), la demo de Python desactiva ambas fricciones solo para los jacobianos.

## Reproduce la comparación

Desde la raíz, con las dependencias C++ del [README](../README.md#try-it) instaladas:

```sh
cmake -S . -B build -G Ninja
cmake --build build --target pendulum_course pendulum_sim
./build/pendulum_course > build/comparacion.json
./build/pendulum_sim --controller all
./build/pendulum_sim --controller all --mass 1.2 --friction 1.2
```

[El programa](taller.cpp) verifica primero una postura horizontal, el determinante, la identidad de potencia por diferencia central y los jacobianos sin fricción seca en dos estados. Si falla una comprobación se detiene. El JSON incluye longitudes de los brazos en metros, amplitudes del par gravitatorio en N·m, acoplamiento h en kg·m² y los 36 ensayos en la lista `runs`. Cada fila identifica ley, factor físico, semilla y métricas. Para consultar el archivo desde la terminal puedes usar `python3 -m json.tool build/comparacion.json`.

- Se usan los [cinco controladores](../src/controllers.cpp) y un LQR de ejemplo que solo existe en este ejecutable. Cada 4 ms recalcula la ganancia con la referencia actual, la discretización de retención de orden cero y los pesos de `trackingCost` a 25 rad/s. `TrackingController` suma el par de dinámica inversa y limita la salida, sin estimador de perturbaciones en este LQR. El MPC sí usa estimador y predice con pasos de 10 ms.
- Cada ensayo empieza colgando, en reposo. [El recorrido](../src/tour.cpp) dura 14 s con la orden retrasada un periodo y ocho subpasos de integración por periodo. El ruido del encoder, antes de cuantizar y dividir por la relación 3,75, tiene desviación típica de 0,001 rad. Las semillas 1, 7 y 42 cambian el ruido, no la trayectoria ni los pesos aprendidos. La generación de gaussianas puede variar con la biblioteca estándar.
- En el escenario alternativo se multiplican por 1,2 la masa y la inercia en el centro de masa de ambos brazos y ambos términos de rozamiento. Las inercias de transmisión permanecen fijas. El controlador y el observador conservan sus parámetros nominales.
- Por brazo, `error` es el máximo de la diferencia angular absoluta en grados, con vueltas completas. `final` usa solo el último medio segundo, con el extremo izquierdo abierto. `torque` es el valor absoluto máximo de las muestras en N·m, registradas al final de cada periodo. El comparador principal exige error máximo menor de 15° y final menor de 2° en ambos brazos. Su semilla es 1.
- Los resultados usan las políticas guardadas. No son una ejecución de entrenamiento ni validan otros motores de física. Tres semillas y dos escenarios no miden la probabilidad de fallo ni certifican hardware.

[Volver al curso](README.md) · [Contrato de las interfaces](../docs/es/contrato.md) · [Evidencia de ejecución](../docs/es/validacion.md)
