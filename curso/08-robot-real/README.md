# 8. Del simulador al robot

Todo lo anterior funciona en un robot que es igual a su modelo. El tuyo no lo será: las masas salen del 3D y el rozamiento es una
estimación. Hay dos defensas: **medir** el robot, y usar un control que **aguante** no conocerlo.

```sh
python curso/08-robot-real/demo.py
```

> El «robot real» de esta demo también es simulado: 20 % más de masa y 50 % más de rozamiento que el modelo.

## Defensa 1: medir (identificar)

Las ecuaciones de la clase 1 son complicadas en los ángulos, pero **lineales en los parámetros**. Se pueden escribir así:

```math
\underbrace{Y(\theta,\dot\theta,\ddot\theta)}_{\text{lo que mido}}\ \underbrace{p}_{J_1, J_2, h, G_1, G_2, b_1, b_2, c_1, c_2} = \underbrace{\tau}_{\text{lo que mando}}
```

Miles de filas y nueve incógnitas: mínimos cuadrados. La demo mueve los brazos 24 s y ajusta:

| | Modelo 3D | Medido | Real |
| --- | --- | --- | --- |
| $`J_1`$, g·m² | 2,95 | 3,53 | 3,49 |
| $`J_2`$, g·m² | 0,353 | 0,375 | 0,371 |
| $`G_1`$, N·m | 0,203 | 0,244 | 0,244 |
| $`c_1`$, N·m | 0,0188 | 0,0285 | 0,0281 |

Tres cosas que deciden si sale bien:

- **Moverse mucho y distinto.** Un brazo quieto no enseña su inercia. El *número de condición* lo mide: aquí es 7; con miles, no te fíes.
- **Filtrar igual los dos lados** de la ecuación.
- **Tirar lo que no informa.** Casi parado, el rozamiento seco puede valer cualquier cosa.

El rozamiento viscoso, $`b`$, sale mal. Es tan pequeño aquí que casi no se nota en el par, y por la misma razón importa poco.

Con el mismo control, un PD más el par del modelo, solo cambiando los números:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/modelo-medido-dark.svg">
  <img width="100%" alt="Con el modelo 3D el error llega a 4,8 grados; con el modelo medido queda en 0,6" src="figuras/modelo-medido-light.svg">
</picture>

El mayor error baja de 4,8° a **0,6°**.

## Defensa 2: aguantar

Los cinco controladores del robot, con el modelo exacto y con 20 % más de masa y rozamiento, sin medir nada:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/comparacion-dark.svg">
  <img width="100%" alt="Mayor error de los cinco controladores con el robot del modelo y con uno más pesado" src="figuras/comparacion-light.svg">
</picture>

| Controlador | Cómo aguanta |
| --- | --- |
| `pid` | La integral |
| `mpc`, `neural` | Un estimador del par que falta |
| `cascade` | La integral dentro del ODrive |
| `rl` | Entrenó con miles de robots distintos |

`cascade` es el menos preciso aquí porque cada orden llega 4 ms tarde y a 6 rad/s eso ya son 1,4°. No porque su lazo sea malo.

## ¿Cuál uso?

| Situación | Empieza por |
| --- | --- |
| Primer día con el robot | `pid`: se entiende, y se nota enseguida qué va mal |
| Importan los límites | MPC |
| El MPC no cabe en el procesador | Imitación |
| No hay un buen modelo, pero sí simulador | Refuerzo |

## Antes de mover un motor

Nada de este curso se ha probado en un robot real. Cuando lo tengas:

1. Lee la [seguridad](../../docs/safety.md) y sigue los pasos 16 a 22 de la [guía para construirlo](../../docs/es/construir.md), en orden.
2. Mide con el controlador `pid` y movimientos lentos. El registro del programa tiene los ángulos y el par que necesita `identify`.
3. Pasa los números a [`plant.py`](../../hardware/analysis/plant.py) y vuelve a entrenar `neural` y `rl`.
4. Compara el robot con la simulación **antes** de subir la velocidad.

## Prueba tú

1. En `excitation`, mueve solo el brazo 1. ¿Qué parámetros salen mal?
2. ¿Cuánta masa de más aguanta `pid` antes de llegar al límite de par?

<details><summary>Respuestas</summary>

1. Los del brazo 2 y el acoplamiento $`h`$: nadie los ha hecho notar. El número de condición es infinito.
2. Un 50 % de más: toca el límite y aún sigue el recorrido, con 1,6° de error. Con un 70 % se pierde. Quieto aguantaría casi el doble de
   peso, pero moverse también cuesta par.

</details>

[← Refuerzo](../07-refuerzo/README.md) · [Índice](../README.md)
