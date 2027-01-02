# 6. Aprender por imitación

El MPC funciona, pero calcula mucho. ¿Y si una red pequeña mira lo que hace y aprende a hacerlo igual?

```sh
python curso/06-imitacion/demo.py
```

## La idea

Es aprendizaje supervisado, como clasificar fotos. Entrada: el estado y el movimiento deseado. Respuesta correcta: el par del experto.

```math
\min_\phi\ \sum_i \left\|\pi_\phi(x_i) - \tau_{experto}(x_i)\right\|^2
```

Se llama *behaviour cloning*, clonar. La red de la demo tiene dos capas de 64 neuronas.

## La trampa

El experto lo hace bien, así que sus datos **nunca muestran cómo corregir un error grande**. La red se desvía un poco, llega a un estado que
no ha visto, se equivoca más y se desvía más.

Es como aprender a conducir viendo solo a alguien que nunca se sale del carril.

## DAgger: que conduzca el alumno

1. El alumno mueve el robot, con sus errores.
2. El experto anota qué habría hecho él en cada uno de esos estados.
3. Se añade a los datos, se entrena otra vez y se repite.

Así los datos salen de donde el alumno se mete de verdad.

## Experimento

El experto demuestra 20 s en un robot perfecto, sin ruido ni retraso. Después cada método dispone del mismo tiempo nominal para generar datos, y se prueba con ruido y retraso. Si el error angular supera 1 rad, `collect` corta ese bloque de muestras. Por eso los segundos del eje no garantizan la misma cantidad de etiquetas útiles.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/dagger-dark.svg">
  <img width="100%" alt="Clonar da errores que suben y bajan, y en el segundo intento pierde el robot; DAgger mejora hasta 1,2 y 2,8 grados" src="figuras/dagger-light.svg">
</picture>

- **Clonar es una lotería.** En el segundo intento, con *más* datos pierde el robot: más de 100° de error.
- **DAgger mejora de forma constante** en los dos intentos.
- Con 60 s, en el segundo intento los dos acaban parecidos. Dos intentos enseñan la idea; no son una estadística.
- Ninguno iguala al experto, que está en 0,5°.

## En el robot

El controlador `neural` va por un tercer camino. Como se le puede preguntar al MPC lo que sea, [`train_policy`](../../apps/train_policy.cpp)
le pregunta por **120 000 errores al azar** en posturas al azar. Además la red solo aprende la corrección, y el modelo pone el resto. Mayor
error de ejemplo en MuJoCo, 0,34° / 0,45°. Un error de seguimiento parecido al del maestro no significa que cada decisión sea idéntica.

Funciona porque el experto es un programa. Con una persona como experta (mover el brazo a mano, teleoperar), solo quedan clonar y DAgger.

## Prueba tú

1. En `collect`, cambia `perfect` por `Bench()`, para que el experto demuestre con ruido y retraso. ¿Mejora clonar?
2. Quita `error` de `features`. ¿Qué aprende la red?

<details><summary>Respuestas</summary>

1. Sí: con los 20 s del principio el error baja de 4° y 13° a 1,4° y 3,1°. El ruido desvía al experto y así enseña a corregir. Por eso a veces se empuja al experto a propósito mientras demuestra.
2. Solo el par del modelo, sin corrección. Arriba el robot es inestable, así que el error crece y se pierde.

</details>

[← MPC](../05-mpc/README.md) · [Índice](../README.md) · Siguiente: [Refuerzo →](../07-refuerzo/README.md)
