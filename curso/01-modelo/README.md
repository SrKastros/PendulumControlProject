# 1. El modelo

Un modelo responde a una pregunta: si doy este par, ¿cómo se acelera cada brazo? Todo lo demás del curso se apoya en esa respuesta.

```sh
python curso/01-modelo/demo.py
```

## La idea

Para un solo brazo es la ley de Newton para giros:

```math
J\,\ddot\theta = \underbrace{\tau}_{\text{motor}} - \underbrace{G\sin\theta}_{\text{peso}} - \underbrace{b\dot\theta + c\,\text{signo}(\dot\theta)}_{\text{rozamiento}}
```

El peso no tira nada colgando (0°) ni arriba (180°), y tira al máximo en horizontal (90°).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/peso-dark.svg">
  <img width="100%" alt="Par para sostener cada brazo según su ángulo: el brazo 1 necesita hasta 0,20 N m, el brazo 2 casi nada, y el límite es 0,40" src="figuras/peso-light.svg">
</picture>

El brazo 1 necesita 0,20 N·m en horizontal y el motor da 0,40. **Sobra la mitad**, así que puede subir directamente, sin
balancearse. El brazo 2 está casi equilibrado.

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

**Una ventaja de este robot:** los dos motores están en la torre, uno por brazo. El péndulo doble clásico tiene un solo motor y es
caótico; este se puede llevar a cualquier postura.

## ¿Es correcto?

La demo suelta los brazos desde la horizontal. Las ecuaciones, escritas en 10 líneas, y MuJoCo, que no las conoce, dan lo mismo:

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/caida-dark.svg">
  <img width="100%" alt="Ángulos en caída libre: los puntos de las ecuaciones caen sobre las líneas de MuJoCo; la energía baja sin parar" src="figuras/caida-light.svg">
</picture>

- La diferencia máxima en 2 s es de 2,4°. Viene del rozamiento seco: las ecuaciones lo suavizan y MuJoCo no.
- **El brazo 2 casi no cae.** Su rozamiento (0,019) es mayor que su peso (0,0099).
- La energía nunca sube. Si subiera, habría un signo mal: es la prueba más barata de un modelo.

## Prueba tú

1. Pon `C1 = C2 = 0` en la demo. ¿Qué hace el brazo 2? ¿Siguen coincidiendo las ecuaciones y MuJoCo?
2. ¿Con qué límite de par ya no podría subir el brazo 1 directamente?

<details><summary>Respuestas</summary>

1. En las ecuaciones cae y se balancea. MuJoCo conserva su rozamiento, así que dejan de coincidir.
2. Por debajo de unos 0,22 N·m: el peso, 0,203, más el rozamiento, 0,019. Entonces tendría que balancearse para ganar energía.

</details>

[Índice](../README.md) · Siguiente: [PID →](../02-pid/README.md)
