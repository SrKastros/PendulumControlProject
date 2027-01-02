# 2. PID

El PID mira el error y lo corrige con tres términos.

```sh
python curso/02-pid/demo.py
```

## La idea

```math
\tau = -J\Big(\underbrace{k_p\,e}_{\text{ahora}} + \underbrace{k_i\!\int\! e\,dt}_{\text{pasado}} + \underbrace{k_d\,\dot e}_{\text{hacia dónde va}}\Big),\qquad e = \theta - \theta_{deseado}
```

- **P** es un muelle: tira hacia el objetivo.
- **D** es un amortiguador: frena.
- **I** es memoria: si el error no se va, empuja cada vez más.

## Experimento 1: añadir los términos uno a uno

El brazo 1 salta de 0° a 60°:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/terminos-dark.svg">
  <img width="100%" alt="P oscila cada vez más, PD se queda a 10 grados del objetivo y PID llega" src="figuras/terminos-light.svg">
</picture>

| | Qué pasa | Por qué |
| --- | --- | --- |
| P | Oscila, y cada vez más | Un muelle sin freno. El retraso de 4 ms mete energía |
| PD | Se para 10° antes | El peso tira, y el muelle solo tira si hay error |
| PID | Llega | La integral crece hasta sostener el peso |

## ¿Qué ganancias pongo?

Para una inercia aislada con compensación perfecta, sin retardo ni saturación y en tiempo continuo, el polinomio característico del error es $`(s + w)^3 = 0`$ si

```math
k_p = 3w^2,\qquad k_i = w^3,\qquad k_d = 3w
```

Queda **un solo mando**, $`w`$: la rapidez con la que corrige, en rad/s. El robot usa $`w = 20`$, un valor de diseño. El tiempo de establecimiento depende de la tolerancia y del movimiento.

## Experimento 2: el motor tiene un límite

Con un salto de 170° el motor llega a 0,40 N·m. Mientras tanto la integral sigue sumando un error que no puede corregir:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/windup-dark.svg">
  <img width="100%" alt="Sin anti-windup el brazo se pasa 174 grados y sigue oscilando; con anti-windup se pasa 13" src="figuras/windup-light.svg">
</picture>

Sin protección, el brazo se pasa **174°**. El arreglo es una línea: no integrar mientras el motor está al límite.

```python
free = torque == limited
self.integral += PERIOD * error * free
```

Esa acumulación durante la saturación se llama *windup*.

## Experimento 3: usar el modelo

Un PID espera a que haya error. Pero el modelo de la clase 1 ya sabe qué par necesita el movimiento, así que se suma de antemano:

```math
\tau = \underbrace{M\ddot\theta_r + n(\theta_r,\dot\theta_r)}_{\text{lo que el modelo sabe}} + \underbrace{\text{PID}(e)}_{\text{lo que no sabe}}
```

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/recorrido-dark.svg">
  <img width="100%" alt="En el recorrido, el error del PID llega a 3 grados y el del PID con modelo queda en 0,3" src="figuras/recorrido-light.svg">
</picture>

El mayor error baja de 3,4° a **0,3°**, con las mismas ganancias. Es la mejora más barata del curso.

## En el robot

Es el controlador `pid`: [`src/pid.cpp`](../../src/pid.cpp) corrige y [`src/tracking_controller.cpp`](../../src/tracking_controller.cpp)
suma el par del modelo. El de C++ usa además la matriz $`M`$ completa. Aquí se nota poco, porque los brazos están poco acoplados.

## Prueba tú

1. Sube `w` a 40 en `tour()`. ¿Baja el error? Mira también `run.roughness()`.
2. En `terms()`, usa `Bench(jump=True, delay=False)`. ¿Sigue creciendo la oscilación de P?

<details><summary>Respuestas</summary>

1. El error cambia poco, y el par se vuelve mucho más ruidoso: ganancias altas también amplifican el ruido del encoder.
2. No: baja despacio. Un retraso es como un freno al revés: 4 ms bastan para desestabilizar un lazo sin D.

</details>

[← El modelo](../01-modelo/README.md) · [Índice](../README.md) · Siguiente: [Observador →](../03-observador/README.md)
