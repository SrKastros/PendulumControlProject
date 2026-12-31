# Simular y entrenar

El robot existe en cuatro simuladores: el del propio programa, MuJoCo, Isaac Lab y Gazebo. Todos reciben las mismas órdenes que el
ODrive real, así que un algoritmo que pruebes aquí puede pasar al robot sin cambiarlo. La guía completa, con la tarea de
entrenamiento y los resultados, está en inglés: [../simulation.md](../simulation.md).

> Nada de esto se ha probado en un robot real, y el entrenamiento en Isaac Lab todavía no se ha probado en una GPU.

## La orden común

Un controlador devuelve cada 4 ms una `JointCommand` para los dos brazos, en unidades del SI. Su modo tiene el mismo número y el
mismo significado que `control_mode` en el ODrive:

| Modo | El ODrive sigue | Además suma | Mensaje CAN |
| --- | --- | --- | --- |
| `torque`, 1 | el par | | `0x00E` |
| `velocity`, 2 | la velocidad | el par | `0x00D` |
| `position`, 3 | el ángulo | la velocidad y el par | `0x00C` |

En simulación esos mensajes van a un ODrive simulado. El supervisor de seguridad, el driver y los mensajes son el mismo código que
usará el robot. En el robot real solo se permite `torque` hasta que alguien ajuste los lazos internos del ODrive con los motores.

## Instalar

1. Compila el C++ como explica el [README](../../README.md).
2. Con Python 3.12, instala el paquete. Usa un entorno distinto para cada simulador:

   ```sh
   pip install -e 'python[mujoco]'                                  # MuJoCo, sin GPU
   pip install uv && uv pip install --prerelease allow -e 'python[isaac]'   # Isaac Lab, para entrenar en una GPU de NVIDIA
   ```

3. Para Gazebo, instala [Harmonic o Jetty](https://gazebosim.org/docs/latest/install/) y compila su complemento:

   ```sh
   cmake -S . -B build -G Ninja -DPENDULUM_BUILD_GAZEBO=ON && cmake --build build
   ```

## Mover el robot en un simulador

Abre uno de los tres:

```sh
pendulum-lab serve --view          # MuJoCo
pendulum-lab serve --sim isaac     # Isaac Lab
simulators/gazebo/run.sh           # Gazebo
```

En otra terminal, arranca el programa que moverá el robot real y abre <http://localhost:8080>:

```sh
./build/pendulum_rig --backend link
```

## Con ROS 2

Es el mismo programa, con los mismos dos mensajes: `JointCommand` para la orden y `RobotState` para el estado. Necesita ROS 2 Jazzy.

```sh
cd ros2 && colcon build && . install/setup.sh
ros2 launch pendulum_ros pendulum.launch.py backend:=sim controller:=external
ros2 run pendulum_ros external_pid.py     # tu algoritmo: lee el estado y responde con la orden
```

Con `backend:=link` mueve MuJoCo, Isaac Lab o Gazebo. Los temas y servicios están en [../ros2.md](../ros2.md).

## Entrenar

```sh
pendulum-lab train                                             # MuJoCo
pendulum-lab train --sim isaac --device cuda:0 --robots 4096   # Isaac Lab
pendulum-lab evaluate                                          # comprobarla con robots distintos
./build/pendulum_sim --controller all                          # compararla con los demás controladores
```

El resultado es `logs/.../policy.json`. Con `--install` pasa a ser `config/policy_rl.json`, la que usa el controlador `rl`.

## Probar tu propio algoritmo

Para entender los que ya hay, empieza por el [curso](../../curso/README.md): ocho clases con una demo cada una.

- **En C++:** crea una clase que derive de `Controller` y añade su nombre en `src/controllers.cpp`. Aparecerá en todos los
  simuladores y en la pantalla.
- **En pocas líneas de Python:** `pendulum_lab.bench.Bench().run(ley)` mueve un robot en MuJoCo con el driver y el observador de C++.
- **Para entrenar en Python:** usa `MujocoEnv`, que simula miles de robots a la vez, o `gym.make("PendulumTracking-v0")` después de
  `import pendulum_lab.gym_env`.
- **Una red ya entrenada:** guárdala con `Policy.save()` y cárgala con el controlador `rl`.
