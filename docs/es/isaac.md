# Isaac Lab con el doble péndulo en CPU

La [escena USD](../../hardware/generated/isaac/double_pendulum.usda) define dos articulaciones, `shoulder` y `elbow`. El [adaptador](../../python/pendulum_lab/isaac_env.py) suma las dos lecturas para recuperar el ángulo absoluto inferior y hace lo mismo con las velocidades. Si los pares netos en ejes absolutos son `u₁, u₂`, el par aplicado a la cadena serial es `(u₁ + u₂, u₂)`. Así conserva la potencia mecánica al usar el ángulo relativo del codo. La fricción se calcula antes de cambiar de coordenadas.

## Pruebas y alcance

Se usó Isaac Lab 3.1.0 sobre Newton 1.9.0 con MuJoCo Warp 4.1.0, Warp 1.20.1, Torch 2.11.0+cpu, RSL-RL Extras 6.0.0.2 y Python 3.12.3. La ejecución local se limitó a un núcleo. Warp informó de que no detectaba un dispositivo CUDA. Las comprobaciones se refieren al motor de CPU. Quedan fuera la GPU, Isaac Sim, PhysX, la representación interactiva y la transferencia al banco.

Los [dos ensayos](../../python/tests/test_isaac.py) usan semilla 1 y ocho réplicas nominales. Un paso de física dura 0,5 ms y cada acción cubre ocho pasos, 4 ms en total.

- El primero aplica 0,1 y 0,02 N·m por eslabón durante 200 pasos de física. Compara el estado final con [las ecuaciones en Torch](../../python/pendulum_lab/model.py) y exige errores absolutos de hasta 0,01 rad y 0,05 rad/s. Estos son umbrales de aceptación.
- El segundo revisa las dimensiones de observación, comprueba valores finitos de la entrada del crítico y de las recompensas durante 300 acciones y exige alguna finalización de episodio.

**Las dos pruebas pasaron.** Pytest registró 292,52 s con la caché de Warp inicialmente vacía y 40 advertencias de dependencias, entre ellas avisos de obsolescencia de Torch, Newton e Isaac Lab. El tiempo incluye 55 cargas con compilación. El arranque de la simulación por sí solo duró 136,94 s según Isaac Lab.

El entrenamiento corto con PPO en par, semilla 1, 64 entornos y dos iteraciones de 32 acciones por entorno completó **4096 pasos**. La configuración aleatoriza masa, fricción, par, retardos y ruido. Se guardaron dos puntos de control y una política JSON en `build-audit/isaac-training/`. Los 5411 valores numéricos del JSON resultaron finitos. Con dos actualizaciones no se puede concluir que el control haya convergido. La prueba de enlace usa los controladores C++ y la política que ya estaba en [config/policy_rl.json](../../config/policy_rl.json).

| Archivo | SHA-256 |
| --- | --- |
| `build-audit/isaac-training/policy.json` de 66 532 bytes | `9a3d9f340457087aabaf9a772ad44e07f1ef72b094b9c460a367630878c3d118` |
| `config/policy_rl.json` antes y después del entrenamiento | `8e4d0481df1921fe82a3c36f1d691f936bec9cf8e1f26fbdbc06be4ad34c4ba5` |

## Enlace con el programa C++

La ejecución restringida rechazó el socket UDP. Con el acceso local autorizado, [el servidor](../../python/pendulum_lab/serve.py) creó un robot en CPU y escuchó en bucle local. Reutilizó 53 módulos en caché y el arranque de la simulación tardó 6,42 s según Isaac Lab. Con un solo robot y otra caché, este tiempo no es directamente comparable con el del primer ensayo.

| Caso | Resultado observado |
| --- | --- |
| PID en reposo | El script avanzó a la serie solicitada. Esta preparación no mide el seguimiento de una trayectoria |
| PID | Recorrido completo, activo sin fallos, máximo de 0,184398° |
| Imitación | Recorrido completo, activo sin fallos, máximo de 0,275030° |
| Cascada | Recorrido completo, activo sin fallos, máximo de 0,300031° |
| MPC | Recorrido completo, modo activo, sin fallos informados. Máximo error angular de ambos eslabones frente a la referencia de 0,254503° |
| RL | La primera serie se interrumpió por señal (143). La repetición individual completó el recorrido en activo sin fallos, con error máximo de 0,513627° |

[El programa en modo sin interfaz](../../apps/pendulum_rig.cpp) acumula el máximo de las diferencias angulares absolutas durante el modo activo y comprueba un límite estricto de 10° y estado final activo. Los cinco recorridos completados cumplieron ese criterio. El entrenamiento corto se evaluó por separado.

Los registros locales son `build-audit/isaac-pytest.log`, `build-audit/isaac-train.log`, `build-audit/isaac-server.log`, `build-audit/isaac-link.log` y las repeticiones en `build-deps/isaac-rl.txt` y `build-deps/isaac-resto.txt`. La copia del registro del servidor conserva su arranque. El registro del enlace contiene la salida de los controladores.

## Repetición local

Desde la raíz, con el ejecutable y la biblioteca compartida compilados en `build/`. La [guía de simulación](simular.md) explica cómo crear un entorno Python exclusivo para Isaac. Los extras de Isaac y MuJoCo usan distribuciones diferentes. Conviene guardar la caché de compilación de Warp entre ejecuciones.

```sh
(
unset PYTHONPATH
. build-isaac/bin/activate
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export XDG_CACHE_HOME="$PWD/build-audit/isaac-cache"
export WARP_CACHE_PATH="$XDG_CACHE_HOME/warp"
mkdir -p "$XDG_CACHE_HOME"
python -m pytest -v -s -o cache_dir=build-audit/pytest-cache python/tests/test_isaac.py
pendulum-lab train --sim isaac --robots 64 --iterations 2 --output build-audit/isaac-training
tools/check_link.sh pendulum-lab serve --sim isaac
)
```

El [script de enlace](../../tools/check_link.sh) solicita medio segundo de reposo con PID antes de cada serie. Cada recorrido dura 14 segundos de simulación. La comunicación usa el puerto UDP 47360 del mismo equipo. El tiempo de compilación y ejecución en CPU no demuestra funcionamiento en tiempo real.
