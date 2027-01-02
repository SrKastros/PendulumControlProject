# 1. El modelo

Un modelo responde a una pregunta: si doy este par, ¿cómo se acelera cada brazo? Todo lo demás del curso se apoya en esa respuesta.

```sh
python curso/01-modelo/demo.py
```

## La idea

Para un solo brazo es la ley de Newton para giros:

```math
J\,\ddot\theta = \underbrace{\tau}_{\text{motor}} - \underbrace{G\sin\theta}_{\text{peso}} - \underbrace{b\dot\theta + c\,\tanh(\dot\theta/\omega_s)}_{\text{rozamiento}}
```

Aquí $`\omega_s=0{,}05`$ rad/s. El peso sigue ahí en vertical, pero su par es cero colgando (0°) y arriba (180°). Su magnitud es máxima en horizontal (±90°).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/peso-dark.svg">
  <img width="100%" alt="Par para sostener cada brazo según su ángulo: el brazo 1 necesita hasta 0,20 N m, el brazo 2 casi nada, y el límite es 0,40" src="figuras/peso-light.svg">
</picture>

Mantener el brazo 1 en horizontal requiere unos 0,203 N·m en el modelo ideal frente al límite de 0,40 N·m. Al moverse también hay que vencer el rozamiento y acelerar ambos brazos. El brazo 2 está casi equilibrado.

## Dos brazos a la vez

Con dos brazos, mover uno empuja al otro:

```math
\underbrace{\begin{bmatrix} J_1 & h\cos\Delta\\ h\cos\Delta & J_2\end{bmatrix}}_{M:\ \text{inercia}}
\begin{bmatrix}\ddot\theta_1\\ \ddot\theta_2\end{bmatrix} +
\underbrace{\begin{bmatrix} h\sin\Delta\,\dot\theta_2^2\\ -h\sin\Delta\,\dot\theta_1^2\end{bmatrix}}_{\text{giro del otro brazo}} +
\underbrace{\begin{bmatrix} G_1\sin\theta_1\\ G_2\sin\theta_2\end{bmatrix}}_{\text{peso}} =
\begin{bmatrix}\tau_1 - f_1\\ \tau_2 - f_2\end{bmatrix},\qquad \Delta = \theta_1 - \theta_2
```

| | Brazo 1 | Brazo 2 |
| --- | --- | --- |
| Inercia $`J`$ | 2,95 g·m² | 0,353 g·m² |
| Peso $`G`$ | 0,203 N·m | 0,0099 N·m |
| Rozamiento seco $`c`$, estimado | 0,019 N·m | 0,019 N·m |
| Acoplamiento $`h`$ | 0,141 g·m² | el mismo |

Salen del modelo 3D. La deducción completa está en [model.md](../../docs/model.md).

El péndulo doble pasivo no tiene motor. Con un único actuador sería subactuado. Aquí hay **dos entradas activas** en la torre. La correa 1∶1 hace que el segundo motor gobierne el ángulo absoluto del brazo 2. Eso no elimina el acoplamiento inercial ni garantiza cualquier trayectoria bajo saturación.

La [deducción y el experimento C++](../taller.md) conectan la energía, las fuerzas y la linealización con el código.

## ¿Es correcto?

La demo suelta los brazos desde la horizontal. Compara la integración de las ecuaciones con la de MuJoCo usando las mismas condiciones iniciales.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/caida-dark.svg">
  <img width="100%" alt="Ángulos en caída libre: los puntos de las ecuaciones caen sobre las líneas de MuJoCo; la energía baja sin parar" src="figuras/caida-light.svg">
</picture>

- La diferencia máxima en 2 s es de 2,4°. El tratamiento del rozamiento seco difiere y también pueden influir los métodos numéricos.
- **El brazo 2 casi no cae.** El umbral de par seco estimado (0,019 N·m) supera el par gravitatorio máximo (0,0099 N·m). La aproximación con tanh permite deriva a baja velocidad.
- Sin motor ni fuerza externa, la energía continua solo puede mantenerse o bajar. Si aumenta en los datos, revisa signos, integrador y paso de tiempo.

## Prueba tú

1. Pon `C1 = C2 = 0` en la demo. ¿Qué hace el brazo 2? ¿Siguen coincidiendo las ecuaciones y MuJoCo?
2. ¿Qué par pide el brazo 1 al cruzar la horizontal a velocidad positiva casi constante, con el brazo 2 quieto?

<details><summary>Respuestas</summary>

1. En las ecuaciones cae y se balancea. MuJoCo conserva su rozamiento, así que dejan de coincidir.
2. Unos 0,222 N·m si el giro ya supera varias veces 0,05 rad/s y el término viscoso aún es pequeño. Es una estimación local de carga. La inercia puede ayudar a atravesar la horizontal.

</details>

[Índice](../README.md) · Siguiente: [PID →](../02-pid/README.md)
