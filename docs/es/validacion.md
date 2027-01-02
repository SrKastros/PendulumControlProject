# Qué se pudo comprobar en simulación

La revisión inicial fue `14f630522892e8c80351ec31cb988914f05d1644` de `main`. Se conservaron los dos ejes activos, las políticas guardadas y el operador existente. El [contrato](contrato.md) fija las unidades y separa la consigna, la decisión del supervisor y la lectura. La [revisión mecánica y eléctrica](auditoria-fisica.md) mantiene abiertas dos objeciones al montaje. Ningún ensayo usó un variador físico.

## Del README al operador

Ubuntu 24.04, GCC 13.3, CMake 3.28, Ninja y C++20. Los paquetes de desarrollo de JSON y cpp-httplib que faltaban se extrajeron en un prefijo local. En la revisión inicial pasaron 108 de 111 pruebas en el entorno restringido. Las otras tres requerían UDP y pasaron al repetirlas con bucle local. El simulador ya llegaba solo a **Ready**. Se corrigió el paso del README que pedía pulsar una confirmación ausente.

Tras recompilar en Release con avisos como errores, MuJoCo y el complemento Gazebo, **120 de 120 pruebas CTest pasaron**. La [prueba del operador](../../tools/check_operator.py) abre Chromium, exige `real=false` y el indicador de simulación, pone en marcha el modelo, solicita ambos brazos arriba e interrumpe el CAN simulado. Se observaron **Ready → Running → Stopped**, con pérdida de ángulo en ambos ejes. La API rechazó la solicitud sin cabecera de operador (403) y los dos argumentos fuera de contrato (400).

En una terminal con las dependencias del [README](../../README.md), los paquetes de [simulación](simular.md) y el entorno de Gazebo Harmonic activos, se puede repetir así. MuJoCo e Isaac usan entornos Python separados. Para el ensayo del operador se requieren Playwright, su Chromium y el puerto local 8080 libre.

```sh
python -m pip install -e 'python[mujoco,test]'
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DPENDULUM_WARNINGS_AS_ERRORS=ON -DPENDULUM_BUILD_GAZEBO=ON \
  -DPENDULUM_MUJOCO_DIR="$(python -c 'import pathlib, mujoco; print(pathlib.Path(mujoco.__file__).parent)')"
cmake --build build
cmake --build build --target pendulum_course
ctest --test-dir build --output-on-failure
python tools/check_operator.py
./build/tests/fault_injection --csv > build/fallos.csv
./build/pendulum_sim --controller all
./build/pendulum_sim --controller all --mass 1.2 --friction 1.2
./build/pendulum_course > build/comparacion.json
```

## Qué compara cada recorrido

El [experimento del curso](../../curso/taller.md) evalúa seis leyes, dos escenarios y tres semillas (1, 7 y 42). Las 36 ejecuciones de 14 s comparten ruido de encoder y un periodo de retardo. La tabla recoge el máximo error absoluto en grados de cada brazo, superior / inferior, con semilla 1. El controlador sigue usando el modelo nominal cuando cambian masa, inercia central y fricción. El LQR es un ejemplo del curso, sin selector en el operador.

| Ley | Nominal | Con aumento del 20 % |
| --- | ---: | ---: |
| PID | 0,30 / 0,28 | 0,73 / 0,46 |
| MPC | 0,36 / 0,38 | 0,73 / 0,70 |
| Imitación | 0,35 / 0,39 | 0,72 / 0,71 |
| Cascada | 1,39 / 1,39 | 1,56 / 1,44 |
| Refuerzo | 0,73 / 0,43 | 1,06 / 0,55 |
| LQR didáctico | 0,45 / 0,51 | 1,81 / 3,71 |

Los cinco controladores del programa conservaron los picos nominales redondeados de la revisión inicial. En una ejecución del comparador, una llamada de refuerzo tardó 4653 µs frente a un periodo de 4000 µs. La planificación del equipo también afecta a estos tiempos. Queda sin demostrar el cumplimiento de plazos en tiempo real.

### Los motores de física por separado

El [ensayo por enlace](../../tools/check_link.sh) mueve el modelo desde el ejecutable C++ durante 14 s. Exige terminar activo y mantener el máximo de ambos errores por debajo de 10° en modo activo. Cada celda da ese máximo en grados. El recorrido cerrado incluye el supervisor y el adaptador. Difiere del experimento anterior en la generación de lecturas y en el lazo que se ejecuta.

| Motor | PID | MPC | Imitación | Cascada | Refuerzo |
| --- | ---: | ---: | ---: | ---: | ---: |
| MuJoCo 4.2.0 | 0,243045 | 0,340628 | 0,345367 | 0,302150 | 0,506139 |
| Gazebo Harmonic 8.11.0 | 0,186915 | 0,260329 | 0,268025 | 0,300420 | 0,513517 |
| [Isaac Lab 3.1 en CPU](isaac.md) | 0,184398 | 0,254503 | 0,275030 | 0,300031 | 0,513627 |

```sh
./build/pendulum_mujoco
tools/check_link.sh pendulum-lab serve
CONTROLLERS=pid tools/check_link.sh pendulum-lab serve --view
tools/check_link.sh simulators/gazebo/run.sh -s
```

La comparación directa en C++ con MuJoCo pasó para las cinco leyes y dio una diferencia máxima del 0,61 % entre aceleraciones y ecuaciones. Se repitió PID con el visor de MuJoCo sobre una pantalla virtual. Gazebo se ejecutó sin interfaz. Isaac usó Newton y MuJoCo Warp en CPU. Quedan sin verificar CUDA, Isaac Sim, PhysX y los visores de Gazebo e Isaac.

### ROS 2 Jazzy

[La compilación con colcon](../ros2.md) terminó para ambos paquetes. Ya existía otro paquete `pendulum_msgs` en la instalación general de Jazzy. Se comprobó que el prefijo activo apuntaba a la copia del proyecto y se limitó el descubrimiento al equipo local. En una terminal dedicada, desde la raíz y tras compilar los paquetes, se usaron estas entradas.

```sh
. /opt/ros/jazzy/setup.sh
. ros2/install/setup.sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=83
ros2 pkg prefix pendulum_msgs
tools/check_ros.sh
ros2 launch pendulum_ros pendulum.launch.py backend:=sim port:=8088
```

Pasaron el seguimiento con MPC (dentro de 0,003 rad) y PID externo (0,057 rad), regreso, parada, recuperación y rechazo del segundo emisor. El lanzamiento independiente respondió a `/api/info` con `real=false` y terminó limpiamente al interrumpirlo. Se probó ROS 2 sobre el simulador integrado. Las pruebas por enlace de la tabla se hicieron desde C++ sin ROS 2.

## Regresión, aprendizaje y fallos

- Pasaron seis pruebas de [contrato Python](../../python/tests/test_contract.py), 26 de tarea y curso y dos de [Isaac](isaac.md). Gymnasium avisó de límites de observación infinitos. Las pruebas comparan también la política, el observador y los tres modos del variador modelado con C++.
- En `pendulum-lab evaluate --robots 128 --seconds 5`, la política de refuerzo distribuida dio medianas de 0,1815° y 0,1701°, percentiles 99 de 0,6505° y 0,9278° y fracción perdida 0 en esa muestra. No es una estimación de fiabilidad física.
- En MuJoCo, 256 entornos por 32 acciones por cinco iteraciones con semilla 1 completaron 40 960 pasos. Se comprobó `--install` en una raíz temporal separada. El JSON exportado y su copia instalada coincidieron. En Isaac se completaron otros 4096 pasos. Ambas son pruebas breves de entrenamiento. Se conservó la política inicial del repositorio y queda pendiente demostrar convergencia con varias semillas.
- En el [lazo simulado](../../tests/control_loop_test.cpp), una lectura NaN del motor inferior con sello reciente a 8 ms permitía iniciar el armado. Ahora se invalida la referencia, se identifica el eje y se inhibe el arranque. El barrido de fallos reprodujo las **184 respuestas esperadas**. [S6 y P3](../safety.md) pasan al reproducir peligros conocidos. Un caso que pasa puede documentar una limitación de detección.
- La [auditoría de montaje](auditoria-fisica.md) describe los ensayos de piezas y el resultado deliberadamente fallido de `check_limiter.py` en el diseño actual. Sigue pendiente la verificación física de holguras, protecciones, transmisión, contención, medidas y parada.

```sh
python -m pytest -q python/tests/test_contract.py python/tests/test_task.py python/tests/test_course.py
pendulum-lab evaluate --robots 128 --seconds 5
pendulum-lab train --robots 256 --iterations 5 --seed 1 --output build/ensayo
```

El último comando guarda la política fuera de la configuración activa. El [informe de Isaac](isaac.md) incluye las instrucciones para su entorno independiente.
