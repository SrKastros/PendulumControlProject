# Del objetivo de movimiento a los dos pares

El operador pide una meta para un eslabón. En cada ciclo, el generador produce ángulos, velocidades y aceleraciones de referencia para **los dos eslabones**. El controlador calcula una orden conjunta. El supervisor puede limitarla o sustituirla por una parada. El CSV permite ver cada fase por separado.

## Qué significa cada número

La [definición C++](../../include/pendulum/command.hpp) y el [mensaje ROS 2](../../ros2/pendulum_msgs/msg/JointCommand.msg) mantienen los mismos campos. El índice 0 identifica el eslabón superior y el 1 el inferior. Ambos ángulos son absolutos y conservan vueltas. El cero es la vertical hacia abajo. El sentido positivo, antihorario visto de frente, corresponde al giro de mano derecha sobre +X en el CAD.

| Campo | Unidad y forma | Significado |
| --- | --- | --- |
| `mode` | Un entero para ambos ejes | 1 par, 2 velocidad, 3 posición |
| `position` | Dos radianes | Objetivo en modo 3 |
| `velocity` | Dos valores en rad/s | Objetivo en modo 2, anticipación en modo 3 |
| `torque` | Dos valores en N·m, lado eslabón | Objetivo en modo 1, anticipación en los otros dos |

Incluso los campos inactivos deben ser finitos. El [enlace con Python](../../python/pendulum_lab/link.py) conserva la firma `(mode, numbers)`. La [interfaz C](../../src/sim/c_api.cpp) empaqueta los seis valores con `JointCommand::values()` y los reconstruye con `fromValues()`. El modo viaja aparte. La vista plana es `[q1, q2, dq1, dq2, tau1, tau2]` en doble precisión. El estado que recibe el controlador ocupa cuatro valores `[q1, q2, dq1, dq2]` y la referencia seis `[q1, q2, dq1, dq2, ddq1, ddq2]`. Confundir la referencia con el mando cambia aceleraciones por pares.

En la raíz, tras compilar y activar el entorno del paquete, este ejemplo consulta solo la biblioteca local.

```sh
python - <<'PY'
import numpy as np
from pendulum_lab.link import Controller
with Controller("cascade") as controller:
    goal = np.array([0.2, -0.1, 0.4, -0.2, 0., 0.])
    mode, command = controller.compute(np.zeros(4), goal)
    print(mode, command[:2], command[2:4], command[4:])
PY
```

La interfaz verifica las formas de los vectores antes de acceder a memoria nativa y contrasta modos y periodo con la biblioteca. Recompila `pendulum_c` al actualizar los bindings. Los programas que llaman directamente a la ABI C deben aportar búferes válidos del tamaño documentado.

## Qué cambia al cambiar de simulador

| Entrada | Conversión y recorrido |
| --- | --- |
| `pendulum_rig --backend sim` | El [lazo C++](../../src/hw/control_loop.cpp) pasa por el supervisor, la conversión a motor y las tramas de CanDrive. SimRig reúne bus, variador y planta de ecuaciones en memoria. |
| `--backend mujoco` | El mismo SimRig usa [MujocoPlant](../../src/sim/mujoco_plant.cpp). Las bisagras shoulder y elbow son relativas en serie. El tendón `lower_absolute` del [MJCF](../../hardware/generated/mujoco/pendulum.xml) aplica el segundo par sobre la suma. |
| `--backend link` con MuJoCo o Isaac Lab | [serve.py](../../python/pendulum_lab/serve.py) avanza el motor de física. El [servidor C++](../../src/sim/link.cpp) procesa las tramas y ejecuta el mismo variador. En Isaac la [capa tensorial](../../python/pendulum_lab/isaac_env.py) busca las articulaciones por nombre, suma ángulos y velocidades y reparte el esfuerzo. |
| `--backend link` con Gazebo | El [complemento C++](../../simulators/gazebo/drive_system.cpp) usa LinkServer y las dos articulaciones por nombre. Convierte a esfuerzos de bisagra después de descontar el rozamiento del modelo. |
| ROS 2 | Es otra entrada al lazo. [RosBridge](../../apps/rig/ros_bridge.cpp) recibe `/pendulum/motion` para metas o `/pendulum/joint_command` para el controlador externo y publica `/pendulum/state`. |
| Aprendizaje | Torch opera por lotes para entrenamiento e inferencia vectorizada. La [paridad con C++](../../python/tests/test_task.py) se comprueba aparte para ley de variador, observador y política. |
| Hardware | Queda fuera de esta prueba. La configuración conserva ceros desconocidos y las restricciones del proyecto. |

Para bisagras en serie `s = [hombro, codo_relativo]`, se cumple `q = [s1, s1 + s2]`. La misma suma convierte velocidades y aceleraciones. La transformación dual de par es `u = [tau1 + tau2, tau2]`. Se comprueba por conservación de potencia, `u·ds = tau·dq`. Con 0,2 N·m solo en el eslabón inferior, Gazebo recibe [0,2, 0,2] en las bisagras. MuJoCo recibe [0, 0,2] en sus **actuadores** porque su tendón ya distribuye el esfuerzo. [coordinates.hpp](../../include/pendulum/sim/coordinates.hpp) comparte esta convención entre las plantas C++.

La relación de transmisión es otra transformación. `ControlLoop::toMotors` escala por 3,75 el desplazamiento pendiente y la velocidad y divide el par por 3,75. [CanDrive](../../src/hw/can_drive.cpp) lleva posición y velocidad a vueltas del eje motor y aplica el signo y el cero de su codificador. Una señal de motor por sí sola no permite observar el deslizamiento de la correa.

## Tres relojes

- El intervalo nominal entre órdenes es de 4 ms (250 Hz). El variador simulado actualiza cada 125 µs. El integrado avanza la planta en cada uno de esos 32 pasos. En el enlace habitual hay ocho pasos de física de 500 µs por orden, cada uno con cuatro actualizaciones del variador. La frecuencia de dibujo es independiente.
- El [protocolo PDL1](../../include/pendulum/sim/link.hpp) envía tramas CAN por UDP local, no la memoria de una estructura C++. El cliente solicita 10 ms de inicialización y luego 4 ms por ciclo. La respuesta debe devolver el número de secuencia y el incremento de tiempo exacto. El servidor rechaza avances fuera de la cuadrícula de 125 µs o mayores que el tiempo pendiente. Un duplicado de la última solicitud recupera la respuesta sin avanzar. Se descartan secuencias atrasadas del mismo origen, incluso un reinicio tardío. Otro origen debe comenzar con reinicio. PDL1 carece de identidad de sesión persistente y de autenticación.
- El [controlador externo](../../src/hw/external_controller.cpp) mide la edad desde la recepción local con reloj monótono. En simulación acepta hasta 100 ms inclusive. El puente reserva el emisor durante 500 ms desde su último mensaje. El mensaje ROS actual carece de secuencia y marca de origen. No permite demostrar la antigüedad antes de llegar ni distinguir todas las repeticiones. El sello de cabecera del estado es de publicación y el campo `time` es tiempo del ciclo en segundos.

## Qué deja pasar el supervisor

Valores nominales extraídos de [plant_parameters.json](../../hardware/generated/plant_parameters.json), [drive.json](../../config/drive.json), [safetyLimits](../../src/hw/drive_config.cpp) y [SafetySupervisor](../../src/hw/safety_supervisor.cpp). Son hipótesis del modelo.

| Estado | Guarda o evento | Decisión observable |
| --- | --- | --- |
| Desarmado | Flanco nuevo, origen conocido, realimentación válida, operador presente y ambas velocidades por debajo de 0,5 rad/s | Pasa al armado. Una lectura angular no finita o atrasada invalida el origen. |
| Armado | Cinco ciclos de par nulo, luego petición de lazo cerrado | Espera confirmación de ambos ejes. Si pasan más de 200 ms, enclava fallo. |
| Activo | Modo fijo, periodo positivo de hasta 12 ms, error absoluto hasta 0,6 rad | Recorta cada consigna de velocidad a ±16 rad/s y posición a ±0,6 rad respecto a la lectura. Limita la componente de par a ±0,40 N·m y su pendiente a 40 N·m/s, 0,16 N·m por ciclo nominal. |
| Fallo | Parada prioritaria, pérdida de medida, orden inválida u otro fallo | Tres solicitudes de parada seguidas de silencio. Un mensaje válido posterior no reactiva el lazo. |
| Recuperación | Petición explícita y contacto liberado | Regresa desarmado al desaparecer el fallo o vuelve a fallo al superar 100 ms. |

Los topes anteriores se refieren a consignas. En posición y velocidad el variador suma su corrección y aplica sus propios límites. La comparación rápida `pendulum_sim` no ejercita el supervisor ni la cadena CAN. El ensayo de extremo a extremo usa `pendulum_rig`.

## Cómo leer y repetir las pruebas

```sh
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure -R 'Contract|Supervisor|External|Link|Loop|FaultInjection'
./build/pendulum_rig --backend sim --controller cascade --headless 1 --log build/cascade.csv
./build/tests/fault_injection --csv > build/fallos.csv
python -m pytest -q python/tests/test_contract.py
```

El CSV conserva las 16 columnas iniciales y añade campos para los modos, la posición y la velocidad solicitadas, las tres parejas de la orden autorizada y `drive_action`. Interpreta una fila por su `time_us`. A intervalos de 4000 µs, un salto revela ciclos sin registrar. `*_reference_rad` es la trayectoria deseada, `*_requested_*` sale del algoritmo y `*_command_*` del supervisor. `*_torque_nm` es el par autorizado en modo par o una estimación por corriente en los demás modos. `drive_action` describe la decisión de envío, sin confirmar recepción ni movimiento. En `estop` y `silent` los ceros en la orden son campos sin consigna de movimiento.
