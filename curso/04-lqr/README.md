# 4. LQR

En el PID elegimos la rapidez y salieron las ganancias. LQR pregunta otra cosa: **¿cuánto te molesta el error y cuánto te molesta gastar
par?** De ahí salen ganancias óptimas para el modelo lineal y el coste elegido, sin imponer límites de par.

```sh
python curso/04-lqr/demo.py
```

## Paso 1: linealizar

LQR necesita un modelo lineal. Cerca de una postura, cualquier curva se parece a su tangente:

```math
\dot e = A\,e + B\,v,\qquad A = \frac{\partial f}{\partial x},\quad B = \frac{\partial f}{\partial \tau}
```

De los cuatro polos continuos de la demo arriba, dos son positivos (aproximadamente +8,4 y +5,3 s⁻¹). La componente del modo inestable más rápido crece unas 2,7 veces en 0,12 s cerca del equilibrio. La demo de Python omite toda fricción en el jacobiano. [C++ conserva la viscosa](../taller.md).

## Paso 2: decir qué te importa

```math
\min \sum_k \Big(\underbrace{e_k^\top Q\,e_k}_{\text{error}} + \underbrace{v_k^\top R\,v_k}_{\text{par}}\Big)
```

Regla de Bryson para empezar: $`Q_{ii} = 1/e_{max}^2`$ y $`R_{ii} = 1/\tau_{max}^2`$. Solo importa la relación entre $`Q`$ y $`R`$.

## Paso 3: resolver Riccati

Primero se discretizan A y B con retención constante del par durante 4 ms. En las fórmulas siguientes A y B ya son las matrices discretas. La ecuación de Riccati da $`P`$, el coste que queda por pagar desde cada error. Con ella, el mejor control es una multiplicación:

```math
v = -K e,\qquad K = (R + B^\top P B)^{-1} B^\top P A
```

```python
p = solve_discrete_are(a, b, q, r)
gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
```

Para este ajuste, los polos de $`A-BK`$ quedan dentro del círculo unidad. La demo muestra sus equivalentes continuos $`\log(z)/T`$, con parte real negativa. Este cálculo local no incluye el retraso del banco ni la saturación.

## Experimento 1: sostenerse arriba

Los brazos empiezan a 10° de la vertical, hacia lados contrarios. El título de cada línea es la rapidez que buscan sus pesos:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/vertical-dark.svg">
  <img width="100%" alt="Con 25 rad/s el brazo 1 vuelve en 0,2 s y se queda a medio grado; con 8 rad/s se queda a 4 grados" src="figuras/vertical-light.svg">
</picture>

**No llegan a cero.** El rozamiento seco los para antes y LQR no tiene integral. Por eso el robot añade un estimador de perturbaciones.

## Experimento 2: el precio de exigir más

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/pesos-dark.svg">
  <img width="100%" alt="Error contra cambio del par: de 8 a 40 rad/s el error baja de 1,3 a 0,3 grados; a 60 ya no baja y el ruido sigue subiendo" src="figuras/pesos-light.svg">
</picture>

De 8 a 40 rad/s ganas precisión. De 40 a 60 **solo ganas ruido**. Todo control real tiene esta curva, y ajustar es elegir un punto.
El MPC del robot usa 25.

## En el robot

En el MPC de C++, $`P`$ es el coste terminal. Con idéntico modelo discreto y pesos, sin restricciones activas y con el optimizador convergido, su primera corrección coincide con LQR. La demo y el [LQR del taller](../taller.md) usan 4 ms frente a 10 ms de predicción del MPC. Mira
`solveDare` en [`linear_model.hpp`](../../include/pendulum/linear_model.hpp).

## Prueba tú

1. En `Lqr`, calcula `self.gain` una sola vez, arriba. ¿Sigue el recorrido?
2. ¿Por qué el brazo 2 necesita ganancias unas diez veces menores?

<details><summary>Respuestas</summary>

1. Sí, igual de bien: el par del modelo hace casi todo el trabajo y los brazos están poco acoplados. En un péndulo con un solo motor la
   mejor $`K`$ cambia mucho con la postura.
2. Su inercia es ocho veces menor. El mismo par lo acelera ocho veces más.

</details>

[← Observador](../03-observador/README.md) · [Índice](../README.md) · Siguiente: [MPC →](../05-mpc/README.md)
