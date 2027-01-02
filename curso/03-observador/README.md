# 3. Observador

El término D necesita la velocidad, y los encoders solo dan ángulos. ¿De dónde sale?

```sh
python curso/03-observador/demo.py
```

## El problema

Lo evidente es restar dos lecturas y dividir por 4 ms. Pero dividir por un número pequeño agranda el ruido 250 veces. Filtrar lo quita, a
cambio de llegar tarde.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/velocidad-dark.svg">
  <img width="100%" alt="La resta tiene ruido, la resta filtrada llega tarde, y el filtro de Kalman sigue a la velocidad real" src="figuras/velocidad-light.svg">
</picture>

## La idea: predecir y corregir

Ya tenemos un modelo y sabemos qué par mandamos. Un observador lo aprovecha en dos pasos:

```math
\begin{aligned}
\text{predecir:}\quad & \hat x^- = f(\hat x, \tau)\\
\text{corregir:}\quad & \hat x = \hat x^- + L\,(\theta_{medido} - \hat\theta^-)
\end{aligned}
```

$`L`$ dice de quién te fías. Grande: del encoder, con su ruido. Pequeña: del modelo, con sus errores. El **filtro de Kalman** calcula la
$`L`$ óptima si le dices cuánto se equivoca cada uno:

| Lo que le dices | Valor aquí |
| --- | --- |
| Ruido del ángulo | 0,0004 rad |
| Cuánto puede cambiar de golpe lo que el modelo no explica | 100 (rad/s²) por raíz de segundo |

También estima esa aceleración inexplicada. Así un brazo más pesado de lo previsto no falsea la velocidad.

## Resultado

| Velocidad del brazo 1 | Error RMS |
| --- | --- |
| Resta | 0,095 rad/s |
| Resta filtrada | 0,243 rad/s |
| Kalman de la demo | **0,035 rad/s** |
| Observador en C++ | 0,042 rad/s |

Este filtro sale *peor* que no filtrar: su retraso pesa más que el ruido. Y lo que llega al motor cambia mucho:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/par-dark.svg">
  <img width="100%" alt="Par del motor 1 en reposo: con la resta salta hasta 50 mN m, con el observador la mitad" src="figuras/par-light.svg">
</picture>

Con la resta, el par cambia el doble de un periodo al siguiente. En hardware habría que medir ruido y temperatura para evaluar su efecto.

## En el robot

[`StateObserver`](../../include/pendulum/state_observer.hpp) corre delante de todos los controladores. Es el mismo filtro con los dos
brazos juntos.

## Prueba tú

1. En `kalman_gain`, cambia `load_noise` a 10 y después a 1000. ¿Cuál va mejor? ¿Y con `Bench(mass=1.2, friction=1.5)`?
2. Busca el mejor ancho para `low_pass`. ¿Alcanza a Kalman?

<details><summary>Respuestas</summary>

1. Con 1000 se fía del encoder y hay más ruido. Con 10 se fía del modelo y gana, porque aquí el modelo es casi exacto. Con el otro robot,
   el brazo 2 pierde esa ventaja. El 100 es prudente: nadie ha medido el robot todavía.
2. Con unos 200 rad/s baja a 0,06 rad/s, mejor que la resta. A Kalman no llega: no sabe qué par se está dando.

</details>

[← PID](../02-pid/README.md) · [Índice](../README.md) · Siguiente: [LQR →](../04-lqr/README.md)
