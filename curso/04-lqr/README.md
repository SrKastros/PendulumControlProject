# 4. LQR

En el PID elegimos la rapidez y salieron las ganancias. LQR pregunta otra cosa: **¿cuánto te molesta el error y cuánto te molesta gastar
par?** De ahí salen las mejores ganancias posibles, para los dos brazos a la vez.

```sh
python curso/04-lqr/demo.py
```

## Paso 1: linealizar

LQR necesita un modelo lineal. Cerca de una postura, cualquier curva se parece a su tangente:

```math
\dot e = A\,e + B\,v,\qquad A = \frac{\partial f}{\partial x},\quad B = \frac{\partial f}{\partial \tau}
```

Los valores propios de $`A`$ (los *polos*) dicen qué hace el robot solo. Arriba son **+8,4 y +5,3 rad/s**: positivos, se cae. Cada 0,12 s la
caída del brazo 1 se multiplica por 2,7.

## Paso 2: decir qué te importa

```math
\min \sum_k \Big(\underbrace{e_k^\top Q\,e_k}_{\text{error}} + \underbrace{v_k^\top R\,v_k}_{\text{par}}\Big)
```

Regla de Bryson para empezar: $`Q_{ii} = 1/e_{max}^2`$ y $`R_{ii} = 1/\tau_{max}^2`$. Solo importa la relación entre $`Q`$ y $`R`$.

## Paso 3: resolver Riccati

La ecuación de Riccati da $`P`$, el coste que queda por pagar desde cada error. Con ella, el mejor control es una multiplicación:

```math
v = -K e,\qquad K = (R + B^\top P B)^{-1} B^\top P A
```

```python
p = solve_discrete_are(a, b, q, r)
gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
```

Con $`K`$ todos los polos son negativos, de -19 a -42 rad/s: el robot vuelve solo.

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

LQR no aparece con su nombre, pero está dentro: $`P`$ es el coste final del MPC, y lejos de los límites los dos dan lo mismo. Mira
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
