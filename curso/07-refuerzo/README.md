# 7. Aprender por refuerzo

La política no necesita consultar un experto ni resolver las ecuaciones en cada decisión. El entorno sí necesita una dinámica. La red prueba, recibe puntos y repite lo que dio más. Esta aprendió a mover el doble péndulo desde cero:

<p align="center"><img width="840" alt="Tres robots hacen el recorrido: la red al azar gira sin control, con 20 iteraciones llega cerca y la entrenada lo sigue" src="figuras/aprender.gif"></p>

```sh
python curso/07-refuerzo/demo.py
```

## La idea

```mermaid
flowchart LR
    red["Política<br>red de 64 + 64"] -->|"acción: par de los motores"| robot["2048 robots<br>MuJoCo"]
    robot -->|"observación: errores, ángulos, movimiento deseado"| red
    robot -->|"recompensa: puntos"| ppo["PPO"] -->|mejora| red
```

Se busca la política que gana más puntos a lo largo del tiempo:

```math
\max_\phi\ \mathbb{E}\Big[\sum_t \gamma^t r_t\Big],\qquad \gamma = 0{,}995
```

$`\gamma`$ dice cuánto importa el futuro. Con 0,995 y pasos de 4 ms, mira unos 0,8 s hacia delante.

## La recompensa es tu forma de pedir

| Puntos | Por qué |
| --- | --- |
| Menos cuanto mayor es el error | Siempre conviene acercarse |
| Más si está a menos de 1° | Premia la precisión |
| Menos por error de velocidad | Llegar sin pasarse |
| Menos por cambiar el par de golpe | Cuidar el motor |
| -10 si se pierde | No rendirse |

## Cómo aprende: PPO

1. **Vivir.** 2048 robots actúan 32 periodos con la política de ahora y un poco de azar.
2. **Comparar.** Otra red, el *crítico*, estima cuántos puntos esperaba. La *ventaja* $`\hat A`$ es cuánto mejor salió.
3. **Mejorar.** Se hacen más probables las acciones con ventaja, **sin alejarse mucho** de la política anterior:

```math
\max_\phi\ \mathbb{E}\left[\min\big(\rho\,\hat A,\ \text{recorta}(\rho,\,0{,}8,\,1{,}2)\,\hat A\big)\right],\qquad
\rho = \frac{\pi_\phi(a\,|\,s)}{\pi_{anterior}(a\,|\,s)}
```

El recorte limita el incentivo de una mejora aparente. No acota estrictamente el cambio de la política. El código también vigila la divergencia KL y ajusta la tasa de aprendizaje.

El algoritmo completo está en [`ppo.py`](ppo.py), en un archivo para leerlo. La duración del entrenamiento depende del equipo. La demo carga pesos guardados y solo se entrena al ejecutar el script de PPO.

```sh
python curso/07-refuerzo/ppo.py
python curso/07-refuerzo/demo.py --red mi_red.json
```

## Experimento 1: de cero a seguir el recorrido

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/etapas-dark.svg">
  <img width="100%" alt="Al azar el brazo se pierde en un segundo, con 20 iteraciones se queda cerca y entrenada sigue la línea" src="figuras/etapas-light.svg">
</picture>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/curva-dark.svg">
  <img width="100%" alt="El error medio baja de 10 grados a unos 0,3 en unas 100 iteraciones y después se mantiene" src="figuras/curva-light.svg">
</picture>

La curva archivada corresponde a un entrenamiento previo. La receta de `pendulum-lab train` propone 500 iteraciones y la de `ppo.py` usa 120 por defecto. Los bultos regulares son los robots que empiezan otra vez, todos a la vez y
mal colocados.

## Experimento 2: la red encuentra lo que olvidaste pedir

La primera red de este proyecto seguía muy bien el recorrido, pero su par temblaba. Nadie se lo había prohibido con bastante fuerza, y en
un simulador temblar es gratis. En un motor es ruido y calor.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="figuras/par-dark.svg">
  <img width="100%" alt="Par del motor 2 en reposo: con el castigo pequeño salta hasta 40 mN m, con el que crece queda como el MPC" src="figuras/par-light.svg">
</picture>

| | Cambio del par, brazo 1 / 2 | Mayor error, brazo 1 / 2 |
| --- | --- | --- |
| Castigo pequeño | 22,7 / 21,9 mN·m | 0,51° / 0,81° |
| **Castigo que crece** | **6,5 / 2,3 mN·m** | 0,63° / 0,43° |
| MPC | 13,2 / 2,2 mN·m | 0,33° / 0,50° |

Diez veces menos temblor en el brazo 2, y casi la misma precisión. El precio: con un robot un 20 % más pesado, su error sube a 1,05°.

Hubo una segunda trampa. La red deja de probar cuando ya lo hace bien, y entonces ningún castigo la cambia. Por eso el azar tiene un
mínimo, `LEAST_SPREAD` en `ppo.py`.

Castigar mucho desde el principio tampoco funciona: tras 120 iteraciones el error medio seguía en 4° y 6°, y no en 0,2°. Por eso el
castigo **crece durante el entrenamiento**: primero aprende a seguir y después a hacerlo suave.

## Robots distintos

Cada uno de los 2048 robots tiene otras masas, rozamiento, retraso y errores de encoder. La intención es reducir la dependencia de un único conjunto de parámetros. Se llama *domain randomization*. No garantiza transferencia al hardware. Lo verás en la clase 8. Los rangos están en
[simulation.md](../../docs/simulation.md#the-task).

## En el robot

`rl` carga [`config/policy_rl.json`](../../config/policy_rl.json). Para entrenar en serio, con RSL-RL, y en una GPU con Isaac Lab:

```sh
pendulum-lab train --sim mujoco --seed 1 --output build-curso/ensayo
pendulum-lab train --sim isaac --device cuda:0 --robots 4096   # Isaac Lab
```

> Usa entornos separados para MuJoCo e Isaac Lab. La opción `--install` sustituye los pesos de `config/policy_rl.json`. Estos experimentos solo cubren simulación.

## Prueba tú

1. En `Rewards`, de [`task.py`](../../python/pendulum_lab/task.py), pon `fine = 0` y entrena con `ppo.py`. ¿Qué pierde?
2. ¿Por qué `rl` necesita 33 millones de muestras y el MPC ninguna?

<details><summary>Respuestas</summary>

1. La mitad de la precisión: tras 120 iteraciones el error medio queda en 0,4° y no en 0,2°. Sin ese premio, el último medio grado apenas
   da puntos.
2. El MPC ya recibe el modelo en ecuaciones. La red tiene que descubrirlo probando. A cambio, serviría aunque no hubiera ecuaciones.

</details>

[← Imitación](../06-imitacion/README.md) · [Índice](../README.md) · Siguiente: [Del simulador al robot →](../08-robot-real/README.md)
