# Del eje al cableado del doble péndulo

**Dictamen digital.** Los dos ejes están representados y las piezas de fabricación se pueden reabrir. El montaje físico sigue pendiente. Hay dos razones concretas para detener la aprobación del diseño actual. El limitador de arranque queda demasiado cerca de un cable y del suelo impreso, y falta demostrar la coordinación entre fuente, fusible, relé, conectores y ramas. Tampoco hay ensayo de resguardo frente a una rotura.

La revisión de partida es `14f630522892e8c80351ec31cb988914f05d1644`. Ninguna prueba de esta página se conectó a un dispositivo. Las distancias son nominales de CAD y los valores térmicos y dinámicos son cálculos. El [contrato de órdenes](contrato.md) describe el lazo en ejecución.

## Qué limita el montaje

La [guía eléctrica](../wiring.md) establece 15 mm entre el limitador E12 y cables o plástico. Es un criterio interno de diseño. No certifica una temperatura. Al reabrir P10 y P11 en STEP y medir contra el encapsulado del proveedor, aparecen dos incumplimientos. La estimación anterior de 17 mm ignoraba la forma inferior del encapsulado. La comprobación de solapes por volumen no detecta este tipo de problema.

| Distancia desde E12 | CAD actual, mm | Estudio, mm | Margen del estudio sobre 15 mm |
| --- | ---: | ---: | ---: |
| W7b, positivo hacia el variador | 10,132 | 17,235 | +2,235 |
| P11, poste del suelo | 14,272 | 16,266 | +1,266 |
| E07, carcasa del relé | 15,373 | 15,713 | +0,713 |
| P10, caja | 18,460 | 16,476 | +1,476 |
| W7a, desde el relé | 21,311 | 23,303 | +8,303 |
| W6, desde el fusible | 24,510 | 26,181 | +11,181 |

[El estudio reproducible](../../hardware/cad/check_limiter.py) desplaza el encapsulado 2 mm hacia +Z y cambia tres vértices de W7b. La ruta pasa de 247,181 a 261,730 mm, con 6,175 mm de radio mínimo en ambos casos. El ensayo mantiene el diseño original como contraprueba. **La variante se conserva separada** porque faltan la longitud útil y retención de las patillas, la trayectoria completa con conectores, la dispersión de fabricación, la temperatura y la comprobación de todos los vecinos del cable trasladado. El margen más pequeño es de solo 0,713 mm sobre el objetivo. Las mallas, fotografías sintéticas y masas siguen correspondiendo al original.

## Cotas, giro y transmisión

La referencia es el hombro en la cara frontal de la torre. X sale hacia el observador, Y apunta a su derecha y Z hacia arriba. [Los parámetros](../../hardware/cad/params.py) están en milímetros. Con los dos ángulos absolutos a cero, la punta está a 249,7 mm por debajo del eje. La mesa nominal está a 279 mm por debajo, así que quedan **29,3 mm para el punto extremo ideal**. Un ángulo positivo pequeño aumenta Y. El codo de una cadena serial mide el segundo ángulo absoluto menos el primero.

| Interfaz | Cálculo o comprobación | Alcance |
| --- | --- | --- |
| B02, 32 y 120 dientes | Reducción 3,75, centros a 68,159 mm. Se estiman 11,7 dientes engranados en la pequeña | Carrera nominal hacia el eje de 2,5 mm y hacia fuera de 2 mm. Falta la curva de tracción y la deformación real |
| B12, dos poleas de 60 dientes | 400 − 2 × 139,7 − 120 = 0,6 mm que debe absorber el tensor B14. Restan 0,164 y 0,495 mm de ajuste en **longitud de correa** | La combinación no deja margen arbitrario para corregir la distancia entre ejes |
| Contraprueba geométrica de B12 | Con paso y longitud de catálogo fijos, los extremos del recorrido admiten 399,836 a 400,495 mm en el nominal. Con 139,5 mm aún entra una correa ideal de 400 mm. Con 139,4 o 139,8 mm queda fuera | Valores alternativos de ensayo digital. Sin elasticidad ni pretensión. Los 0,1 mm adicionales en el último caso ya bastan para perder el ajuste |
| 6702, 6705 y 6707 | `FIT` añade 0,05 mm al diámetro del asiento y `JOURNAL` resta 0,03 mm al eje. Equivalen a 0,025 y 0,015 mm radiales centrados | Solo 0,1 mm de desviación diametral hipotética en una pieza impresa puede invertir el signo de ambas holguras. Faltan redondez y coaxialidad |
| P13 y B05 | Pernos Ø2,2 en agujeros Ø2,45, juego radial de 0,125 mm. Tapa a chip 1,1 mm más labio de 0,8 mm hasta el imán | Sobresale el riesgo de excentricidad. El presupuesto del chip de 0,25 mm, el juego lateral y el descentramiento del imán aún no forman una tolerancia garantizada |
| P21 y juntas tóricas | La holgura central nominal de 0,75 mm aprieta una sección de 1 mm un 25 % | Con el extremo de 1,1 mm contemplado en los comentarios del modelo desaparecería la precarga. El rozamiento supuesto no acota este extremo |
| P21 y P06 | El STEP da 1,41248 mm frente al objetivo de 1,4 mm a 0°, 7,5°, 22,5°, 41,5°, 90° y 135° de giro relativo | Solo sobran 0,01248 mm. Desplazar P06 en +X 0,1 mm en la copia de ensayo reduce la distancia a 1,32753 mm. Con −0,1 mm queda en 1,49743 mm. Se incumpliría el margen en el primer caso aun sin contacto |

**Reapertura.** El [control de exportaciones](../../hardware/cad/check_exports.py) verificó los 24 diseños P00–P23, 30 ejemplares contando la probeta, frente al [manifiesto](../../hardware/printed_parts.csv). Cada STEP entrega un sólido válido y cada STL un único cuerpo cerrado orientado. Tras girar el STEP a la orientación de impresión, la discrepancia máxima de las cajas fue 0,02085 mm en P18 y la de volumen 0,1216 % en P12. Los límites elegidos para el intercambio, 0,05 mm y 0,5 %, no son tolerancias de impresión. La estimación de material suma 2269 g antes de soportes. P10 y P11 dejan solo 3 mm por lado si se centran en la cama teórica de 220 × 220. No hay perfil de máquina, laminado ni medidas de alabeo.

**Cobertura CAD.** Se reconstruyó el conjunto de 193 elementos y se contrastó la lista de piezas. El [archivo de masas e inercias](../../hardware/analysis/mass_properties.json) recalculado coincide byte por byte con el original. Como control positivo, una segunda P09 desplazada solo 0,01 mm en Z intersectó a la primera en 34 766,72 mm³ según la operación booleana. El filtro de cajas descartó la envolvente a 300 mm. El verificador estático ahora devuelve error ante un sólido inválido. El de tornillería también falla ante una obstrucción del eje de un tornillo. No se deduce continuidad del giro de unas pocas vistas.

El [estudio de holguras](../../hardware/cad/check_gaps.py) examinó 87 pares y posiciones tras ampliar las cajas 2,5 mm. Ninguna separación quedó por debajo del objetivo de su grupo. El mínimo junto a rodamiento fue P19 con P06, 0,74 mm sobre un objetivo de 0,6 mm. Entre los demás destacó P21 con P06. El estudio comprueba el segundo eslabón a 0° y 180° y excluye expresamente asientos de rodamientos, rotores, cables y varios componentes fijos.

En el conjunto de origen, el capuchón rojo de E09 pasó de válido a inválido al trasladarlo desde el STEP del proveedor a la base. La [corrección en la importación](../../hardware/cad/assembly.py) se restringe a sólidos inválidos del pulsador ya situado. Comprueba caras, volumen y caja con umbrales de 10⁻⁶ mm³ y 10⁻⁶ mm. Se conservaron los 10 sólidos, las 981 caras y los 61 987,1594 mm³ del conjunto E09. Su masa es una estimación independiente de 70 g. El STEP original no se modifica.

El [ensayo estático](../../hardware/cad/check_static.py) con ambos eslabones colgando falló inicialmente por E09. Se repitió desde la entrada de consola después de la corrección. Los 193 elementos fueron válidos. El filtro de cajas con tolerancia de 0,001 mm retuvo 727 pares de los 18 528 posibles. Ningún volumen común comunicado excedió 0,05 mm³ o el umbral particular de cinco tipos de contacto intencionado de imanes, placa y conectores. La forma nominal no representa el apriete, la deformación ni la rugosidad.

La [comprobación de giro](../../hardware/cad/check_motion.py) dio el mismo resultado antes y después de corregir E09. Cada ejecución evaluó 4194 pares en 108 tareas sin detectar interferencia. Muestreó hombro cada 10° con el brazo recto, codo cada 15°, eje interior y rotores cada 15°. En los rotores se excluye B02. El código también comprueba que el grupo de los cables sea fijo y usa dos cilindros de barrido. El del segundo brazo da un radio de 249,7 mm entre X = 11,4 y 37,2 mm. Son envolventes parciales y muestras discretas. No prueban holgura continua, desalineación bajo carga ni trayectoria de cables flexibles.

## Acceso, cierre y servicio

Se reprodujo [la tabla de 96 tornillos](../../hardware/analysis/results/screws.csv) sin diferencias y sin obstrucciones axiales detectadas. El conteo incluye 27 insertos M3, 23 M4 y 19 tuercas en T. Los rayos del detector no modelan roscas completas, conectores, mano o giro de una llave. En particular, la columna de longitud tras atravesar las piezas no mide por sí misma la rosca útil del motor.

La [prueba de acceso](../../hardware/cad/check_assembly.py) reprodujo [los 20 recorridos del modelo](../../hardware/analysis/results/assembly_path.json) sin colisión detectada ni llaves bloqueadas. Muestrea cada vía a 2, 5, 10, 20, 35, 55, 80 y 120 mm por componente de traslación, con las piezas presentes declaradas en cada paso. Incluye la extracción de los dos módulos sin sus correas y la entrada del suelo con electrónica. Los tramos intermedios, la flexión y los bucles de cable quedan por comprobar.

| Orden de acceso de la [guía](construir.md) | Último punto visible | Riesgo en el retorno |
| --- | --- | --- |
| 1. Módulos P03 y P13 con sus dos B05 | M3×12, 8 mm de cuna y dos arandelas de 0,5 mm dejan 3 mm teóricos en el motor. Foto pendiente de las soldaduras y salida del mazo | Profundidad real de rosca y separación al bobinado sin medir |
| 2. P05, bancada central P18, tope P21 y después P06 y P19 por detrás | La llave de F040–F043 encontraría P06 a 1 mm. El tope precede al eje interior | La tapa P02 libera la vista pero no el acceso a esos cuatro tornillos |
| 3. P07 por delante, antes de P16 y P08 | F044–F047 quedarían tapados por P16. La piel de impresión de P16 de 0,3 mm no está en el montaje | El M5×100 F052 deja 6,4 mm para la tuerca de 5 mm según el modelo. Falta verificar la entrada real del vaso y el anillo de bloqueo |
| 4. P11, rieles y P23, luego relé y mazo W13 antes de E02 | F096 tiene E02 a 21 mm. F084 y F086 quedarán bajo la fuente y la Pi. La placa CAN oculta dos accesos de la Pi | E12 es un bloqueo de diseño. El suelo abierto requiere holgura de servicio y alivio de tracción. Faltan conectores, bridas, radios y reapertura con todo el mazo |
| 5. Cierre y mantenimiento | Haría falta vista lateral del cierre completo y referencias de la posición relativa de poleas y correas | La secuencia inversa requiere soporte de la carga y aislamiento de todas las energías. La ausencia de par permite que el brazo caiga |

La [tabla de cables](../../hardware/electrical/cables.csv) separa ruta dibujada, corte estimado sin bucle, reserva de servicio y total. Las dos guías ya suman una sola vez los 100 mm de W1–W4, W10 y W11. Las fases de W1 y W2 requieren 3 × (370 + 420) = 2370 mm, frente a 2000 mm previstos. La [lista de materiales](../../hardware/parts.csv) reserva 3 m, incorpora W9 y distingue W11 del par CAN. Los precios anteriores de esos lotes requieren revisión. En W6 y W10 faltan, respectivamente, los tramos S1 y S3. W2 tiene un radio modelado de 4,5 mm para un haz de Ø6 mm. El cable real y el conector podrían invalidarlo.

## Cargas y estabilidad

Según los [cálculos regenerados](../../hardware/analysis/results/calculations.md), el peso del eslabón inferior y del superior se transmite al eje hueco, sus dos rodamientos, la torre, el suelo y los apoyos. El segundo motor mueve el eje interior, P16, B12 y P09. La polea del codo gira respecto a P07. La flexión de ejes y la holgura se interponen entre el sensor y la punta.

- En horizontal el término gravitatorio superior vale 0,20333 N·m y el inferior 0,00991 N·m. Con 360 KV, 5 A y rendimiento global supuesto del 95 % se estiman 0,409 N·m. El límite del mando es 0,40. La corriente estática superior se estima en 2,48 A. Faltan curvas de par, rendimiento y temperatura bajo carga. A 16 rad/s la velocidad de motor es 573 rpm. La tracción diferencial teórica de B12 es 22,6 N frente al supuesto de 26,3 N. Con 15 N iniciales por ramal y reparto simétrico, uno tendría unos 26,3 N y el otro 3,7 N. Hace falta distinguir la capacidad de tracción diferencial de la tensión admisible de cada ramal.
- [El informe JSON](../../hardware/analysis/results/calculations.json) antes escribía la altura del hombro, 0,279 m, en el campo de acoplamiento. Se separaron las variables y se usó la gravedad de la planta, 9,80665 m/s². Ahora `h = m₂ L₁ c₂ = 0,0001412146394 kg·m²`. Se mantiene el CAD original. Su centro superior se desplaza unos 0,251 mm en Y respecto al plano ideal del controlador, una corrección de inercia de unos 1,57 × 10⁻⁸ kg·m² y un momento estático residual del orden de 0,00061 N·m.
- La energía potencial entre ambas verticales es 0,426 J. La cifra de 15,4 rad/s exige ambos eslabones alineados con igual velocidad. No acota la velocidad individual en caída libre. Con ambos a 16 rad/s y alineados hay 0,458 J cinéticos y la punta ideal alcanza unos 4 m/s.
- El apoyo de 4,19 kg estimados se evalúa con el brazo levantado y una palanca de 0,5287 m. Las fuerzas horizontales de vuelco calculadas son 9,36 N hacia delante, 11,5 N hacia atrás y 18,1 N hacia el lado más débil. La prueba de carga de 20 N del estudio de resistencia excedería esas tres predicciones en un soporte libre. El centro de masa aproximado depende del relleno, reparto de cables y apoyos efectivos. El coeficiente de adherencia requerido de 0,157 corresponde al escenario centrífugo simplificado, sin golpe, tirón de cable o aceleración de emergencia.
- En los [42 casos de elementos finitos ya archivados](../strength.md), P11 llega a 5,9 MPa a través de las capas frente a 7,5 supuestos. Otro caso de P11 cambió un 123 % al afinar la malla. P07 sin la tapa alcanza 4,49 mm de desplazamiento en una hipótesis de 20 N. La arandela de P16 da 5,48 MPa frente a 6 con la precarga supuesta. Se regeneró el resumen desde los 17 ficheros de resultados existentes. No se repitió el análisis por elementos finitos ni se acredita convergencia, fluencia, fatiga o contención de fragmentos.

## Electricidad y control

El [esquema](../media/wiring-es.svg) resume los [44 registros eléctricos](../../hardware/electrical/wires.csv). Los ensayos de continuidad son comprobaciones de un grafo ideal.

| Circuito | Cálculo o fallo contrastado | Evidencia pendiente |
| --- | --- | --- |
| E01 → E11 → E10 → E07 → E12 → E02 y retorno W8 | 24,7 W de motores más 10,4 W estimados de lógica y relé dan 1,46 A medios de escenario a 24 V, sin todas las pérdidas. Con 5 A uniformes en 1,26 m de cobre de 1,5 mm², caída de 74,8 mV y pérdida de 0,374 W | Conectores, fusible, contactos y NTC añaden resistencia. Faltan arranque, bloqueo simultáneo y calentamiento. No se suman las corrientes de fase como si fueran de bus |
| E10 y ramas | La [fuente GST120A24-P1M](https://www.meanwell.com/Upload/PDF/gst120a/gst120a-spec.pdf) es de 5 A, con protección intermitente por sobrecarga. E10 figura como 7,5 A y E11 como 5 A. Puede faltar corriente sostenida para fundir E10 | Referencia definitiva, curva tiempo-corriente, poder de corte en continua y protección de ramas de menor sección. Una [curva ATO de ejemplo](https://www.littelfuse.com/~/media/automotive/datasheets/fuses/automotive-aftermarket/indicator-fuses/littelfuse_smart_glow_ato_blade_datasheet.pdf) muestra por qué hace falta la de la pieza elegida |
| E12, condensadores y E07 | 24 V / 5 Ω = 4,8 A iniciales ideales en frío. Si coincidiera el consumo estimado de lógica y relé, el total inicial sería 5,23 A, superior a los 5 A nominales | La duración y el reinicio en caliente dependen de la fuente y la curva de la NTC. La marca de 40 A en el relé no prueba maniobra capacitiva ni corte inductivo |
| AUX → W9 → E05 y retorno AUX | 27 V en 2 Ω significarían 13,5 A y 364,5 W a plena conducción frente a 50 W nominales. Si 824 µF absorbieran por sí solos 0,458 J desde 24 V, el bus alcanzaría unos 41,1 V | Faltan duración admisible del pulso, disipador, régimen medio, retardo térmico E06 y vía real de retorno de energía en el variador. No se ha validado la protección regenerativa |
| E08, W13 y W12 | La rama del convertidor permanece conectada cuando abre el relé. A 1,5 A por 0,48 m totales de W12, la caída estimada es 17,1 mV. A 2,5 A serían 28,5 mV | La [referencia de Raspberry Pi 3](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html) es 5,1 V y 2,5 A mediante micro USB. El diseño usa cabecera. Quedan sin demostrar regulación en pines, rizado, protección, retornos por USB y alimentación cruzada con la otra rama abierta |
| Paro y temperatura | Abrir 11–12 o E06 interrumpe la bobina. Si 30–87 queda soldado, la rama del variador permanece conectada. El contacto 13–14 es normalmente abierto hacia GPIO26 con polarización alta. Un cable roto puede parecer reposo | Retardo de descarga y caída del relé con diodo, soldadura, aislamiento, acceso al paro y rearme físico. La lectura del GPIO no confirma la apertura del contacto de potencia |

Las caídas se calcularon con `R = 0,0178 L/A`, `ΔV = IR` y `P = I²R`, con L de ida y vuelta en metros y A en mm². La resistividad procede del supuesto de [calc.py](../../hardware/analysis/calc.py). La cifra de 1,46 A representa solo el caso calculado.

### De cada sensor a la salida

| Canal | Cadena documental | Punto ciego |
| --- | --- | --- |
| Superior | AS5048A 1, CS J3-14 GPIO4, NTC J3-13 GPIO3, nodo 0, M0, W1, P05, P07 | El encóder está en el motor. Un salto de B02 cambia el ángulo real aunque la lectura sea coherente |
| Inferior | AS5048A 2, CS J3-15 GPIO5, NTC J3-12 GPIO2, nodo 1, M1, W2, P06, P16, B12, P09 | La lectura de motor se convierte al ángulo absoluto del segundo eslabón. Una holgura de P16 o un salto de B12 no queda observado |
| Común | SPI de 3,3 V, reloj y MISO compartidos. CAN H/L llega a J3-4/3. Dos terminaciones de 120 Ω en paralelo darían 60 Ω | Falta identificar orientación y variante de las placas, posiciones reales de pads, márgenes lógicos y retorno de masa. El [manual de evaluación AS5048](https://look.ams-osram.com/m/d6b55afbdfe4b3d0/original/AS5048_UG000223_1-00.pdf) no identifica la placa comercial recortada |

La [ficha del AS5048A, figuras 8–10 y 35](https://www.mouser.com/datasheet/2/588/asset_pdf_25493108-3418798.pdf) da, con núcleo a 3,3 V, umbrales de entrada de 2,31 V para alto y 0,99 V para bajo, y salidas MISO de al menos 2,8 V en alto y como máximo 0,4 V en nivel bajo, según las condiciones de ficha. Quedan pendientes los niveles garantizados de la placa XDrive concreta, la carga total de los dos ramales frente a 50 pF y el campo efectivo en el silicio frente a los 30–70 mT de pico requeridos. El hueco de CAD por sí solo no demuestra amplitud de señal.

En [el configurador](../../hardware/odrive/setup_odrive.py), una tensión de bus NaN burlaba la comparación con el medidor. También se trataba una excepción de guardado como un reinicio correcto. Las pruebas inyectaron lecturas no finitas y errores de guardado y reinicio en dobles de placa. Ahora se rechazan esos casos y un guardado solicitado queda pendiente de lectura independiente. Un termistor abierto puede parecer frío tras el arranque. La validación inicial no cubre la avería durante la marcha. No se cargó firmware ni se hizo una identificación por USB. Los ceros de [drive.json](../../config/drive.json) siguen sin establecer.

### Fallos simulados del lazo

Se ejecutó `./build/tests/fault_injection` en la copia de referencia de `main`. Las 184 comprobaciones de los modelos 0.5.1 y 0.5.6 en par y posición cumplieron sus propios criterios. Algunas [pruebas](../../tests/fault_injection.cpp) exigen reproducir el peligro. En S6 se pierde la posición real tras el deslizamiento de cuatro dientes sin que la Pi detecte un fallo. En P3 el variador sigue armado a los 100 ms cuando otro programa mantiene el intercambio.

En el modelo 0.5.1 en par, los máximos de tiempo hasta desarmar fueron 48 ms con encóder congelado, 208 y 128 ms con un eslabón bloqueado, 20 ms con pérdida de CAN y 4 ms ante una orden NaN. El paro simulado tardó 4 ms, o 16 ms con el programa detenido. Cada caso de parada usa ocho fases y semillas 10–17. En L2.2, con la guarda de error de seguimiento anulada para aislar la protección de velocidad, se observaron hasta **21,5 rad/s** en posición. El umbral del supervisor de 16 rad/s no limita instantáneamente la velocidad. [Resultados y alcance](../safety.md).

## Cómo repetir la auditoría digital

Desde la raíz con Python 3.12. Los tres grupos de pruebas unitarias solo necesitan la biblioteca estándar. Para CAD se usó un entorno aislado con build123d 0.13.0, bd_warehouse 0.4.0, cadquery-ocp-novtk 8.0.1.2.0, trimesh 5.2.6 y NumPy 2.6.0. Los generadores de informes escriben en el árbol de trabajo. Para comparar dos revisiones conviene usar copias separadas.

```sh
python3 hardware/analysis/calc.py
python3 hardware/analysis/report.py
python3 -m unittest discover -v -s hardware/analysis
python3 -m unittest discover -v -s hardware/electrical
python3 -m unittest discover -v -s hardware/odrive

(
unset PYTHONPATH  # Aislar el CAD de paquetes de ROS 2 de la sesión
python3 -m venv build-audit/venv
. build-audit/venv/bin/activate
python -m pip install build123d==0.13.0 bd_warehouse==0.4.0 cadquery-ocp-novtk==8.0.1.2.0 trimesh==5.2.6 numpy==2.6.0
python -m pip check
python hardware/cad/check_exports.py
python hardware/cad/check_limiter.py  # Se espera código 1 por los dos incumplimientos actuales
python hardware/cad/check_limiter.py --study
python hardware/cad/lists.py
python hardware/analysis/massprops.py
python hardware/cad/check_screws.py
python hardware/cad/check_assembly.py
python hardware/cad/check_gaps.py 0 1
python hardware/cad/check_static.py 0 1
python hardware/cad/check_motion.py 0 1
)
```

Se completaron 2 pruebas de cálculo, 13 de cableado y 13 de configuración. La placa de prueba es un doble en memoria. Los scripts de CAD y los resultados de la planta tienen propósitos distintos. Una animación sin contacto en el simulador no acredita que la maqueta sea segura.

Los registros locales están en `build-audit/`. La primera serie (`checks.log`) ejecutó las entradas de CAD en una copia aislada y reutilizó el mismo conjunto en memoria, antes de la corrección de E09. Las repeticiones independientes quedaron en `static-final.log` y `motion-final.log`. Otros registros son `exports-final.log`, `limiter-current.log`, `limiter-study.log`, `faults-base.log` y `tests-*.log`. Las órdenes anteriores permiten repetir los cálculos sin esos ficheros.

## Registro físico pendiente

Estas filas reservan evidencia futura para revisión cualificada. Todas quedan sin medida. No se prescribe energización.

| Objeto y estado | Evidencia mínima y criterio | Medida, incertidumbre, archivo y decisión |
| --- | --- | --- |
| P00 y contrapartes sin energía | Diámetros y excentricidad por orientación, tolerancias y juego en ambos sentidos frente a planos, probeta de inserto representativa | Pendiente |
| P07, P16 y correas sin energía | Centros, longitud efectiva y reserva del tensor en ambos extremos, rigidez y salto de diente contrastados con la ficha elegida | Pendiente |
| E12, mazo y tapas sin energía | Galga, foto con referencia de escala y secuencia continua de cierre y reapertura, separación mínima menos incertidumbre ≥ 15 mm y radio según cable | El diseño actual no supera la comparación geométrica |
| E01, E10, E07, E05 y ramas | Fichas exactas, justificación de coordinación de protecciones y disipación en los escenarios anteriores bajo responsabilidad técnica | Pendiente |
| Bastidor y contención | Masa y reparto por apoyo, adherencia, flexión, capacidad de resguardo y parada en los casos de fallo | Pendiente |
| Observación de los dos ejes | Referencia óptica independiente y reloj común con consigna, par y lectura angular. Un mando registrado nunca basta como prueba del movimiento | Pendiente |
