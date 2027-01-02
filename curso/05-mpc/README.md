# 5. MPC

El control predictivo de modelo (MPC) incorpora límites en el plan. La demo impone un límite duro al par y penaliza el exceso de velocidad. **Predice, ajusta el plan, aplica el primer paso y vuelve a empezar** 4 ms después.

```sh
python curso/05-mpc/demo.py
```

Es como conducir: planeas la curva entera, mueves el volante un poco y miras otra vez.

## La idea

```math
\min_{v_0\dots v_{N-1}}\ \sum_{k=0}^{N-1}\left(e_k^\top Q e_k + v_k^\top R v_k\right) + e_N^\top P e_N
\quad\text{con}\quad
\begin{cases}
e_{k+1} = A_k e_k + B_k v_k + c_k & \text{el modelo}\\
|\tau_k| \le 0{,}40 & \text{el motor}\\
|\dot\theta_k| \le \dot\theta_{max} + s_k,\quad s_k\ge 0 & \text{velocidad con holgura}
\end{cases}
```

En la demo se añade al coste de LQR una penalización cuadrática por las holguras, con peso 100. En el código se elimina esa variable al calcular el exceso positivo de velocidad en cada paso predicho. El modelo linealizado y el número limitado de iteraciones tampoco garantizan una cota de velocidad en la planta.

Los cuatro pasos de `Mpc.compute` en [`demo.py`](demo.py):

1. Calcular el movimiento deseado de los próximos 10 pasos de 10 ms.
2. Simular el plan anterior y linealizar **a lo largo de él**.
3. Montar el coste.
4. Resolver el QP con los límites y mandar el primer par.

## Experimento 1: «ve a 120°, sin pasar de 6 rad/s»

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/salto-dark.svg">
  <img width="100%" alt="Sin límite el brazo llega a 13,6 rad/s; con límite la velocidad se queda plana en 6 rad/s y llega 0,12 s después" src="figuras/salto-light.svg">
</picture>

Nadie programó «acelera, mantén y frena». **Sale solo** de decir el límite. Con PID o LQR habría que inventar un truco para cada caso.

## Experimento 2: ¿cuánto hay que mirar hacia delante?

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/horizonte-dark.svg">
  <img width="100%" alt="Sin coste final hacen falta unos 100 ms de horizonte; con el coste final P basta un paso" src="figuras/horizonte-light.svg">
</picture>

- **Sin** $`P`$, el MPC es miope: con 10 ms de vista el error es de 16°. Necesita unos 100 ms.
- **Con** $`P`$, de Riccati, un paso ya funciona: $`P`$ resume todo lo que viene después.

Menos pasos suelen implicar menos cálculo. Confirmar que cabe en un periodo en una Raspberry Pi requiere medirlo en esa plataforma.

## Resultado

| | Mayor error en el recorrido |
| --- | --- |
| MPC de la demo | 0,30° / 0,47° |
| `mpc` en C++ | 0,33° / 0,50° |
| LQR con los mismos pesos | 0,41° / 0,49° |

Aquí MPC **casi no gana** a LQR, y es normal: el recorrido nunca llega a los límites. MPC vale la pena cuando los tocas.

## En el robot

[`src/mpc.cpp`](../../src/mpc.cpp) usa una variante con límite de par y diez pasos de predicción de 10 ms. Linealiza en el movimiento
deseado, no en el plan anterior, y no tiene límite de velocidad: de eso se ocupan el generador de movimiento y el supervisor.

## Prueba tú

1. Pide `top_speed=3`. ¿Cuánto tarda en llegar?
2. Pon `penalty=1` en `solve`. ¿Qué le pasa al límite de velocidad?

<details><summary>Respuestas</summary>

1. Unos 0,75 s: 120° son 2,1 rad, a 3 rad/s son 0,7 s, más arrancar y frenar.
2. Lo pasa: llega a 9 rad/s. Es un límite *blando*, que se paga. El del motor es *duro*: nunca se pasa. Los límites de estado suelen ser blandos para que
   el problema siempre tenga solución.

</details>

[← LQR](../04-lqr/README.md) · [Índice](../README.md) · Siguiente: [Imitación →](../06-imitacion/README.md)
