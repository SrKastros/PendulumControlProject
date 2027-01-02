# Curso: aprender control con el doble péndulo

Ocho clases cortas. En cada una lees la idea, ejecutas una demo y cambias algo para ver qué pasa. Las demos de Python usan MuJoCo con parámetros de diseño, todavía sin medición física. El [ejemplo C++](taller.md) compara también LQR, sin Python ni motores.

| | Clase | La pregunta |
| --- | --- | --- |
| 1 | [El modelo](01-modelo/README.md) | ¿Qué par mueve cada brazo? |
| 2 | [PID](02-pid/README.md) | ¿Cómo corrijo un error? |
| 3 | [Observador](03-observador/README.md) | ¿Cómo sé la velocidad si solo mido ángulos? |
| 4 | [LQR](04-lqr/README.md) | ¿Cuáles son las mejores ganancias? |
| 5 | [MPC](05-mpc/README.md) | ¿Y si además hay límites? |
| 6 | [Imitación](06-imitacion/README.md) | ¿Puede una red copiar a un experto? |
| 7 | [Refuerzo](07-refuerzo/README.md) | ¿Puede aprender sola, sin experto? |
| 8 | [Del simulador al robot](08-robot-real/README.md) | ¿Y si el robot no es como el modelo? |

Las dos primeras clases bastan para entender el PID con par anticipado. Para comparar cifras conserva el simulador, la referencia y el criterio de error.

## Preparar

Compila el C++ como dice el [README principal](../README.md#try-it). Después, desde la raíz del repositorio:

```sh
python3 -m venv build-curso
. build-curso/bin/activate
python -m pip install -e 'python[course]'
python curso/01-modelo/demo.py
```

Cada demo escribe sus números en la terminal y vuelve a dibujar los gráficos de su clase. Las gráficas y cifras incluidas son ejemplos previos. Los tiempos dependen del equipo y las semillas no garantizan identidad entre plataformas.

## Una sola orden para todo

Todos los controladores del curso tienen la misma forma, la de `Controller` en C++:

```python
def compute(self, state, reference):
    # state: ángulos y velocidades de los dos brazos.
    # reference: ángulos, velocidades y aceleraciones deseados.
    return torque_command(torque)  # Modo y seis valores en SI, antes del adaptador
```

El banco de pruebas, [`bench.py`](../python/pendulum_lab/bench.py), es siempre el mismo:

```mermaid
flowchart LR
    ley["Tu controlador"] -->|JointCommand| drive["ODrive simulado<br>C++"] -->|par| robot["Robot<br>MuJoCo"]
    robot -->|ángulos con ruido| observer["Observador<br>C++"] -->|estado| ley
```

Por defecto cada orden llega 4 ms tarde y los encoders tienen ruido sintético (semilla 1). Algunas demos desactivan el retraso o usan el estado exacto. Los controladores en C++ entran en el mismo sitio:

```python
from pendulum_lab.bench import Bench
from pendulum_lab.link import Controller

print(Bench().run(Controller("mpc")).largest_error())  # grados, brazo 1 y brazo 2
```

El banco no incluye el supervisor de seguridad. Para que una ley tuya mueva el programa completo, con supervisor, hay dos caminos: escribirla
[en C++](../docs/es/simular.md#probar-tu-propio-algoritmo) o en un [nodo de ROS 2](../docs/ros2.md#your-own-algorithm). La orden es la misma.

## Convenios

- Cero grados es colgando y 180 es arriba. Positivo es contra las agujas del reloj.
- Los dos ángulos se miden desde la vertical, también el del brazo 2.
- El par se da en el brazo, no en el motor. El límite es 0,40 N·m.
- El *recorrido* es la prueba común: subir, plegar, poner en horizontal, girar en sentidos contrarios y bajar, en 14 segundos.
