# Construir el doble péndulo

Paso a paso, desde comprar las piezas hasta mover el robot a una posición con PID. Versión inglesa:
[../build.md](../build.md).

> **Prototipo sin construir.** Los cálculos y el CAD cubren cargas y posiciones seleccionadas.
> La [auditoría digital](auditoria-fisica.md) identifica holguras, mazos y protecciones pendientes.
> Los pasos físicos son un borrador sujeto a revisión cualificada. No hay autorización para energizar.

![Todas las piezas en su orden](../media/build/exploded_es.jpg)

Necesitas: impresora de 220 x 220 x 250 mm, soldador con punta para insertos, llaves Allen de 1,3 a 4 mm,
llave de vaso de 8 mm para la tuerca M5, calibre, multímetro, balanza de equipaje, gafas de seguridad y epoxi.
**No hay que serrar, limar ni taladrar nada:** todo se imprime o se compra ya a medida.
Calcula una semana de impresión y dos días de trabajo. Las piezas llevan los números de la [lista de
piezas](../../hardware/parts.csv). En las imágenes, lo nuevo tiene color y lo ya montado es gris.

## 1. Comprar y medir

Pide **todo** lo de la [lista de piezas](../../hardware/parts.csv) antes de imprimir: el orden es comprar, medir lo que llega e imprimir. El
PETG, los rodamientos, los insertos y las placas de encóder hacen falta primero, para la pieza de prueba del paso 2. Las piezas impresas dependen de estas medidas:

| Pieza | Mide | El modelo usa | Si es distinto |
| --- | --- | --- | --- |
| Motor | Los dos círculos de agujeros de la base y los cuatro agujeros de la campana | 16 y 19 mm; 12 mm | `MOTOR` en `hardware/cad/params.py` |
| Motor | Profundidad de las roscas, con un palillo | entran 3 mm de tornillo | Más o menos arandelas. **Un tornillo más largo destruye el bobinado** |
| Motor | Largo desde la base hasta la cara de la campana | 21,3 mm | `MOTOR["face"]` |
| Placa del encóder | Contorno; el chip está en el centro y dice AS5048**A** | Disco de 17,0 mm con dos lados planos a 14,0 mm; chip a menos de 0,25 mm del centro entre los dos agujeros | `AS5048` |
| Imán | Diámetro y grosor | 6,0 x 2,5 mm | `MAG` |
| Rodamientos | Dos de cada: 6707, 6705 y 6702. Gíralos a mano | 35 x 44 x 5, 25 x 32 x 4 y 15 x 21 x 4 mm | `B6707`, `B6705`, `B6702`. Que sean ZZ: los de goma (2RS) frenan más |
| Tuerca M5 autoblocante | Ancho entre caras y altura | 8,0 y 5,0 mm | `NUT5` |
| ODrive (XDrive 3.6) | Que sea [la de dos motores](../xdrive.md). Contorno, cuatro agujeros y lado de los bornes | 140,5 x 49,9 mm; 135,4 x 43,5 mm entre agujeros | `XDRIVE_HOLES` en `boards.py` |
| Fuente | Tamaño; dónde está la toma de red en su extremo; el positivo está en el centro del conector | 167 x 67 x 35 mm, toma en el centro | `PSU`; la abertura es de 46 x 28 mm en `p10_base` |
| Raspberry Pi | Que sea una Pi 3: LAN en la esquina y dos bloques USB al lado | Pi 3 modelo B. La 3 B+ es igual | La Pi 4 tiene LAN y USB en otro sitio: cambia `PI_LAN` y `PI_USB` en `hardware/cad/boards.py` |

Después de un cambio, genera todo otra vez como explica
[hardware/README.md](../../hardware/README.md).

## 2. Imprimir la pieza de prueba

Imprime `P00_test_piece.stl` con el PETG y los ajustes de las piezas reales.

- Un 6702 entra con el pulgar en el asiento redondo pequeño y un 6705 en el grande, y no se caen.
- El saliente con escalones es un trozo de los dos ejes impresos. Un 6702 entra en su escalón fino y un 6705 en el grueso, a
  mano y sin juego que notes.
- El hexágono de la punta entra en el agujero de seis lados con un empujón firme y no gira dentro.
- Mete un inserto M3 y uno M4 con el soldador y tira fuerte de un tornillo: deben aguantar.
- La placa del encóder entra en el hueco redondo con dos lados planos y no se mueve de lado más de 0,2 mm. Si no entra,
  mídela y cambia `AS5048`: es la pieza cuyo tamaño sale de una foto. Una broca de 2,2 mm debe pasar por cada agujero de la
  placa hasta el agujero de detrás: ahí van los pasadores del puente P13.

Si un ajuste no va bien, cambia `FIT` (asientos y hexágono), `JOURNAL` (ejes), `INSERT3` o `INSERT4` en `params.py` y repite la pieza.

## 3. Imprimir las piezas

**No hace falta esperar a tenerlo todo.** Cada pieza espera solo a lo que toca:

| Imprime | Cuando |
| --- | --- |
| P02, P07, P08, P09, P14 a P23 | La pieza de prueba encaja, y los rodamientos y la tuerca M5 miden lo que dice el paso 1 |
| P01, P05, P06, P13 | Además, el largo del motor es correcto |
| P03 | Además, los agujeros de su base y la placa del encóder |
| P04, P12 | Además, los agujeros de la campana y el imán |
| P10 | Has medido la fuente y sabes qué Raspberry Pi es |
| P11, la última | Has medido el ODrive, la fuente y el convertidor de 5 V (63 x 32 x 18 mm; si no, `BUCK`) |

Todo en PETG, capas de 0,2 mm, boquilla de 0,4 mm. Los archivos ya están apoyados en el lado correcto.

| Archivo | Piezas | Paredes, relleno | Soportes | Peso |
| --- | --- | --- | --- | --- |
| P01 torre | 1 | 5, 30 % | bajo los apoyos y las orejas | 482 g |
| P02 tapa trasera | 1 | 3, 20 % | no | 80 g |
| P03 cuna del motor | 2 | 6, 100 % | sí | 49 g cada una |
| P04 polea de 32 dientes | 2 | 4, 100 % | no; capas de 0,12 mm | 6 g cada una |
| P05 eje hueco con 120 dientes | 1 | 6, 100 % | no | 86 g |
| P06 eje interior con 120 dientes | 1 | 6, 100 % | no | 52 g |
| P07 caja del eslabón 1 con el poste del codo | 1 | 6, 100 % | solo en el hueco redondo del hombro | 111 g |
| P08 tapa del eslabón 1 | 1 | 6, 100 % | no | 24 g |
| P09 eslabón 2 con 60 dientes | 1 | 6, 100 % | no | 44 g |
| P10 carcasa de la base | 1 | 4, 20 % | en las aberturas | 453 g |
| P11 suelo | 1 | 4, 30 % | no | 230 g |
| P12 tapa del imán | 2 | 4, 100 % | no; capas de 0,12 mm | 1 g cada una |
| P13 puente del encóder | 2 | 4, 100 % | no | 1 g cada uno |
| P14 tapa con pata | 2 | 5, 40 % | no | 60 g cada una |
| P15 tapa con pata, simétrica | 2 | 5, 40 % | no | 60 g cada una |
| P16 polea de 60 dientes | 1 | 4, 100 % | no; capas de 0,12 mm | 10 g |
| P17 tapa del codo | 1 | 4, 100 % | no | 3 g |
| P18 bancada central | 1 | 5, 100 % | no | 42 g |
| P19 bancada trasera | 1 | 5, 100 % | no | 64 g |
| P20 anillo del rodamiento trasero | 1 | 4, 100 % | no | 4 g |
| P21 anillo de tope del eje hueco | 1 | 4, 100 % | no | 3 g |
| P22 tapa de tope del eje interior | 1 | 4, 100 % | no | 1 g |
| P23 travesaño de los rieles | 1 | 5, 100 % | no | 188 g |

- Son veintitrés diseños y 29 piezas, unos 2,3 kg sin soportes. Compra 3 kg. La base llena una cama de 220 mm: imprímela sin borde.
- **Los ejes se imprimen de pie** (P05, P06, el poste de P07 y el cubo de P09): así salen redondos, pero un tirón de lado abre
  sus capas. Imprímelos macizos, despacio (40 mm/s como máximo por fuera), con temperatura alta y poco ventilador, y pon la
  costura en una sola línea. Raspa esa línea donde va un rodamiento. En P06 deja al menos 10 s por capa.
- **El brazo debe ser macizo** (P05 a P09): su peso está en el programa y su resistencia se calculó así.
- Quita todos los hilos de plástico de los dientes. Prueba una correa en cada polea: debe asentar en toda
  la vuelta.

## 4. Preparar

1. Mete los insertos, rectos y a ras. **M3:** cuatro en el borde trasero de P01, cuatro en cada extremo de
   P05, tres en P19, cuatro en los postes de P07, dos en el brazo del encóder de cada P03 y cuatro en los postes del ODrive de P11. **M4:** cuatro en los apoyos
   interiores de P01, ocho en sus postes para las bancadas, cuatro en sus pies, cuatro en las esquinas de P10, uno en el poste del relé de P11 y dos en P23.
2. Prueba cada rodamiento en su eje impreso y en su asiento antes de montar nada. Si un eje queda grueso, líjalo con una tira
   de papel de grano 240, dando la vuelta. Los cuatro asientos que más cuidado
   piden son los de los ejes: 6707 en P05, 6702 en P06 y en P16, y 6705 en el poste de P07. Rompe con un tornillo M5 la piel de 0,3 mm que cierra el agujero de P16.
3. Suelda 320 mm de cable apantallado al encóder 1 y 300 mm al encóder 2, según la tabla del paso 13.
   Suelda los dos hilos del termistor al mismo cable.

## 5. Dos módulos de motor

![Módulo del motor 1](../media/build/s01_motor_es.jpg)

Hazlo dos veces. Los módulos son iguales.

1. Comprueba el imán: pon otro imán plano encima. Debe hacerlo girar, no solo atraerlo.
![El imán va entre los nervios de la polea y el labio de su tapa](../media/build/magnet_es.jpg)

2. Fija el imán. Límpialo con alcohol, pon una gota **muy pequeña** de epoxi de dos componentes en la pared del hueco de
   P12 y mete el imán a presión por el lado **sin** labio, hasta que apoye en el labio. Sobresale 0,1 mm por detrás. Limpia
   lo que rebose y deja limpio el frente del labio. Sigue con el punto 3 con el epoxi fresco y después déjalo curar.
3. Pon P04 en la campana y P12 sobre P04, con el lado del labio hacia fuera. Los mismos 4 x M3x20 avellanados
   sujetan las dos piezas, y tres nervios pequeños en el extremo de P04 aprietan el imán contra su labio. Aprieta en cruz, a mano. Gira el motor: ninguna debe bailar a la vista.
4. **Pon ahora una correa de 300 mm en la polea.** Después no cabe entre la polea y el encóder.
5. Mete el motor en la cuna de lado, entre la placa y el brazo del encóder, con los cables en la muesca.
   Fíjalo con 4 x M3x12 y **dos arandelas en cada uno**. Gira el motor a mano. **Si roza o se endurece, saca los tornillos de inmediato.**
   Mira por el hueco vacío: el imán debe quedar en medio de sus dos lados planos. Mueve el motor dentro del juego de sus
   tornillos hasta medir con el calibre lo mismo a izquierda y derecha, con 0,2 mm de diferencia como máximo, y aprieta.
![Los dos pasadores del puente cruzan los agujeros de la placa del encóder y entran en la cuna](../media/build/encoder_es.jpg)

6. Deja caer la placa del encóder desde atrás en el hueco del brazo, con el chip hacia el imán y la fila de contactos hacia
   abajo. El hueco tiene la forma de tu placa, redonda con dos lados planos, y la centra por el borde. A través de
   sus dos agujeros debes ver los del brazo. Deja planas las soldaduras: quedan en la ventana entre la placa y el brazo.
7. Pon encima el puente P13, **con sus dos pasadores por los dos agujeros de la placa**, y fíjalo con 2 x M3x8 de cabeza redonda.
   Antes de apretar, el puente queda a 0,2 mm del brazo: esa flexión aprieta la placa. Para cuando lo toque. Si un pasador no
   entra, lima el pasador, nunca la placa. Pasa los cinco hilos y el cable por debajo de la placa y por la ranura y átalo con dos bridas: los tirones los aguantan las bridas, no la soldadura.
8. Pega el termistor a la parte fija del motor, lejos de la campana.

**Comprueba:** alrededor de 1,1 mm de aire entre el chip y la tapa (de 0,8 a 1,6 mm vale; una tarjeta de banco
pasa, tres juntas no). La placa no se mueve al empujarla con un dedo, ni de lado, ni hacia arriba, ni hacia el motor. La campana gira libre. Ningún tornillo toca el
cobre: más de 1 megaohmio entre cualquier fase y los tornillos. **Imán:** con el epoxi curado, y antes de poner la placa,
sujeta el motor y gira otro imán delante de la tapa. El imán de la tapa no debe moverse.

## 6. Torre y eje hueco

![Rodamiento delantero y eje hueco, desde atrás](../media/build/s02_quill_es.jpg)

1. Mete un 6707 en la parte delantera de P01, hasta el escalón. Empuja solo por el aro exterior.
2. Pasa P05 desde atrás hasta que su escalón toque el rodamiento.

**Comprueba:** el eje hueco gira libre. Todavía se inclina: su segundo rodamiento llega en el paso siguiente.

## 7. Motor 1 y bancada central

![Motor 1, desde atrás](../media/build/s03_motor1_es.jpg)

1. Pasa el lado libre de la correa 1 por la polea del eje hueco y mete el módulo desde atrás sobre el
   **apoyo delgado**, a la derecha visto desde atrás. Fíjalo con 2 x M4x16 y arandelas, **sin apretar y empujado hacia el eje**. Las
   correas se tensan al final del paso 10, cuando cada eje ya tiene sus dos rodamientos.

![Bancada central con su rodamiento y el anillo de tope](../media/build/s04_bench1_es.jpg)

2. Mete el otro 6707 en P18 por su cara trasera, la plana, hasta el labio.
3. Pasa P18 por el eje hueco desde atrás. Su cubo entra **dentro** de la polea, y dos pivotes redondos de los postes de la torre entran
   en sus agujeros. Aprieta 4 x M4x16 con arandelas.
4. Pon una junta tórica de 35 mm contra el rodamiento y atornilla el anillo de tope P21 al extremo del eje con 4 x M3x8. Desde ahora el eje no
   puede salirse hacia delante.

**Comprueba:** empuja y tira del eje: no notas juego, 0,2 mm como mucho. Gira libre y la polea no toca la bancada ni la torre: hay al menos
1,4 mm alrededor, y 0,7 mm junto a los rodamientos. Una tira de cartulina pasa.

## 8. Eje interior, motor 2 y bancada trasera

![Todo lo que va en los dos ejes impresos](../media/build/shafts_es.jpg)

En el hombro hay dos ejes impresos, uno dentro del otro, y en el codo un poste impreso. **Cada polea gira alrededor de su propio
rodamiento**, así que la correa no dobla el eje. Cada eje tiene un escalón a un lado de un rodamiento y un tope atornillado al
otro. **Un tornillo M5 de acero con tuerca autoblocante atraviesa el eje interior y otro atraviesa el poste.**

![Eje interior](../media/build/s05_shaft_es.jpg)

1. Pasa P06 por el eje hueco desde atrás.

![Motor 2](../media/build/s06_motor2_es.jpg)

2. Monta el módulo 2 en el apoyo grueso, a la izquierda visto desde atrás: correa 2 sobre P06, 2 x M4x16 con arandelas, sin apretar, como en el paso 7.

![Bancada trasera, anillo del rodamiento, tapa de tope, arandela y tuerca](../media/build/s07_bench2_es.jpg)

3. Mete un 6702 en P19 por su cara trasera, hasta el labio. Atornilla detrás el anillo P20 con 3 x M3x8 avellanados. Su borde sujeta el
   aro exterior.
4. Pasa P19 por el eje interior desde atrás, sobre sus dos pivotes, y aprieta 4 x M4x16 con arandelas.
5. Deja a mano la junta tórica de 15 mm, la tapa de tope P22, la arandela grande y una tuerca M5 autoblocante. Entran en ese orden en
   el paso 10, junto con el tornillo largo.

**Comprueba:** los dos ejes giran por separado. Si sujetas uno, el otro no lo sigue.

![Corte del hombro](../media/build/shoulder_es.jpg)

## 9. Eslabón 1

![Caja del eslabón 1](../media/build/s08_link1_es.jpg)

1. Mete una tuerca M5 autoblocante en el hueco de atrás de P07, detrás del poste, con el nailon hacia atrás.
2. Monta el tensor en P07: M3x16 por el rodamiento 623, las dos arandelas finas y el separador, hasta una tuerca en la
   ranura de atrás. Déjalo flojo y empujado **hacia fuera**.
3. Pon la otra junta tórica de 35 mm en el extremo delantero del eje hueco, contra el rodamiento. Sujeta el eje hueco por su polea,
   pon P07 y aprieta 4 x M3x10 en cruz. Desde ahora el eje tampoco puede irse hacia atrás.

**Comprueba:** no hay juego a lo largo del eje y el eslabón gira libre.

## 10. Eslabón 2, correa del codo, tapa y tensión

![El eslabón 2 es una rueda con dos rodamientos](../media/build/s09_link2_es.jpg)

1. Mete un 6705 en cada lado de P09, hasta el escalón. Empuja solo por el aro exterior.

![La polea, la correa y el eslabón 2 entran juntos](../media/build/s10_front_es.jpg)

2. Tumba la torre sobre su espalda, encima de dos libros, con el brazo hacia arriba y el centro libre por debajo. Pon la correa de 400 mm en P16 y en los dientes de P09. Baja las dos piezas a la
   vez: P16 en el hexágono del eje interior y P09 en el poste. El tensor queda por fuera de la correa.
3. Pon una arandela M5 de 10 mm en el M5x100 y pásalo desde delante por P16 y por el eje interior.
4. Pon la torre de pie. Por detrás, mete en la punta del tornillo, en este orden: la junta tórica de 15 mm, la tapa de tope P22, la arandela grande y la tuerca
   autoblocante. Sujeta la tuerca con una llave de vaso de 8 mm y gira el tornillo con una Allen de 4 mm. Aprieta **suave, 0,3 N·m**: el lado corto de la llave y un dedo. Lo que
   cede es el plástico, no el tornillo. Desde ahora el eje interior está sujeto en los dos sentidos.
5. Pon la junta tórica de 25 mm sobre el rodamiento delantero del eslabón 2 y encima la tapa P17, y atorníllala con M5x30
   avellanado, igual de suave. La tapa apoya en la punta del poste, no en el rodamiento.

**Comprueba:** sujeta el eslabón 1 y da un toque al 2: sigue girando un momento. Tira de él hacia ti: no notas juego, 0,2 mm como mucho.
Si gira duro, la tapa aprieta el rodamiento: mira la tabla del final.

![Corte del codo: el eslabón 2 gira en el poste como una rueda](../media/build/elbow_es.jpg)

![Tapa con el rodamiento delantero del eje interior](../media/build/s11_lid_es.jpg)

6. Mete el segundo 6702 en el cubo que tiene la tapa P08 por detrás.
7. Estira el eslabón 2 en línea con el 1: si está doblado, la tapa no entra. Pon la tapa: su cubo entra en la polea delantera y el rodamiento se
   desliza sobre la punta redonda de esa polea. No la fuerces: gira un poco el eslabón 2 mientras empujas. Aprieta 4 x M3x10 avellanados. El tornillo largo se ve
   por el agujero redondo: puedes apretarlo más adelante sin desmontar nada.
8. **Tensa ahora las correas, primero las de los dos motores:** empuja el motor 1 hacia abajo hasta que un golpecito en la correa suene a unos
   **280 Hz** (lo muestra una aplicación de afinador) y aprieta sus dos M4. Haz lo mismo con el motor 2.
9. Tensa la correa del codo por las dos aberturas de la tapa: mete la llave en el tornillo del tensor, engancha la balanza a la llave,
   cerca de la tapa, tira hacia el centro con **2,8 N (0,29 kg)** y aprieta el tornillo. Da un golpecito a la correa con un
   palillo por la otra abertura: suena a unos **155 Hz**.
10. Da varias vueltas completas a mano a las dos articulaciones. Las correas se quedan en el centro de sus poleas. Una vuelta de la articulación son 3,75 del motor.
11. Pinta una raya fina entre la cabeza de cada M5 y el plástico de al lado. **Al día siguiente aprieta otra vez los dos M5**, igual de suave,
   repasa las rayas y comprueba el sonido de las tres correas: el plástico y las correas ceden un poco las primeras horas. Las tuercas
   autoblocantes no se aflojan solas, y el hexágono lleva el par aunque se pierda ese apriete.

**Comprueba:** nada se toca. El eslabón 1 vuelve a colgar solo. El eslabón 2 puede quedarse donde está: lo
sujetan el motor y las correas, y es normal.

## 11. Base

![Torre sobre la base](../media/build/s14_base_es.jpg)

1. Pon la torre sobre P10 y fíjala desde abajo con 4 x M4x16 y arandelas. Hazlo ahora: después estorba la
   electrónica.
2. Quita el bloque de contactos del botón de paro. Mete la cabeza en el agujero de 22 mm desde arriba y pon
   desde abajo la tuerca y el bloque de contactos.

![Suelo y rieles](../media/build/s12_floor_es.jpg)

3. Atornilla los dos separadores de latón con 2 x M3x5 desde abajo. Hazlo primero.
4. Atornilla los dos rieles de 500 mm atravesados bajo P11 con 7 x M5x10, arandelas y tuercas en T: cuatro delante y
   tres detrás. Centra los rieles: sobresalen 143 mm a cada lado de la base. Comprueba que cada tuerca en T ha girado
   dentro de la ranura.

![Travesaño que une los rieles en H, visto desde abajo](../media/build/s12_cross_es.jpg)

5. **Une los rieles en H.** Mete dos tuercas en T en la ranura de abajo de cada riel, a 27 mm a cada lado del centro. Empuja el
   travesaño P23 sobre los dos rieles desde abajo: sus paredes abrazan cada riel por fuera y su bloque llena el espacio entre
   los dos. Empieza los 4 x M5x10 con arandela desde abajo y los 2 x M4x12 con arandela desde arriba, a través del suelo.
   Después apriétalos, primero los M5.

**Comprueba:** sujeta un riel e intenta torcer el otro. Las tres piezas se mueven como una sola.

## 12. Electrónica

![Electrónica sobre el suelo](../media/build/electronics_es.jpg)

**El enchufe sigue fuera de la red hasta el paso 14.**

![Placas sobre el suelo](../media/build/s13_boards_es.jpg)

1. Fija el relé (M4x10 con arandela), la resistencia de freno sobre sus separadores (2 x M3x6) y la Raspberry Pi (4 x M2.5x8), con las
   tomas LAN y USB hacia atrás. Ata W13 a su puente en el centro del suelo. **Hazlo antes de poner el ODrive:** tapa el tornillo del
   relé y ese puente.
2. Atornilla W1, W2 y W9 en los bornes M0, M1 y AUX del ODrive mientras llegas bien a ellos. Tira de cada hilo. Pega los disipadores
   que trae la placa. No deben tocar ningún contacto. Fija el ODrive (4 x M3x8) sobre sus postes altos: **bornes verdes hacia arriba y
   hacia la fuente, condensadores hacia abajo y el lado corto con DC + y DC − hacia atrás.**
3. Sujeta el corte térmico plano sobre la resistencia con alambre de acero. El pegamento se soltaría con el
   calor.
4. **Punto pendiente en E12.** El CAD incumple la separación de 15 mm respecto a W7b y P11.
   La [variante de estudio](auditoria-fisica.md) es provisional. La imagen de cableado muestra la distribución original.
5. Mete el convertidor en su marco. Pon la fuente en sus rieles, con la toma de red hacia atrás. Cierra las
   dos cintas, con el cable enrollado y el conector DC encima.
6. Pon el conector alto en la Pi y suelda los hilos de W11 y W12 a sus pines libres 4, 6, 37 y 39. Aísla
   cada uno. Después pon la placa CAN.

## 13. Cablear

![Esquema](../media/wiring-es.svg)

![Cables](../media/build/cables_es.jpg)

La lista completa, con los dos extremos de cada hilo, está en
[wires.csv](../../hardware/electrical/wires.csv). Las longitudes de [cables.csv](../../hardware/electrical/cables.csv)
incluyen margen para doblar y pelar y, en W1, W2, W3, W4, W10 y W11, 100 mm por conductor para abrir
el suelo. Falta verificar que los bucles caben. En W6 y W10 solo se suma el tramo dibujado. Quedan por
medir S1 (relé a botón) y S3 (corte térmico a relé).

| Cable | De | A | Hilo | Estimación |
| --- | --- | --- | --- | --- |
| W1 | ODrive M0: A, B, C | motor 1 | 3 x 1,5 mm² silicona | 370 mm |
| W2 | ODrive M1: A, B, C | motor 2 | 3 x 1,5 mm² silicona | 420 mm |
| W3 | encóder y termistor 1 | ODrive J3 | 8 x 0,14 mm² apantallado | 420 mm |
| W4 | encóder y termistor 2 | ODrive J3 | 8 x 0,14 mm² apantallado | 400 mm |
| W5 | conector DC + | fusible | 1,5 mm² rojo | 150 mm |
| W6 | fusible | relé 30 y botón 11 | 1,5 mm² rojo, y 0,5 mm² al botón | 300 mm |
| W7a | relé 87 | NTC 5D-20 | 1,5 mm² rojo | 140 mm |
| W7b | NTC 5D-20 | ODrive DC + | 1,5 mm² rojo | 360 mm |
| W8 | conector DC − | ODrive DC − | 1,5 mm² negro | 310 mm |
| W9 | resistencia de freno | ODrive AUX | 2 x 1 mm² | 270 mm |
| W10 | botón 12 | corte térmico, y de ahí a relé 86 | 0,5 mm² | 270 mm |
| W11 | botón 13 y 14 | Pi, pines 37 y 39 | 2 x 0,25 mm² | 280 mm |
| W12 | convertidor, salida + y − | Pi, pines 4 y 6 | 2 x 0,75 mm² | 240 mm |
| W13 | fusible y conector DC − | convertidor, entrada + y − | 2 x 0,75 mm² | 400 mm |
| W14 | placa CAN, H y L | ODrive J3, pines 4 y 3 | par trenzado 0,25 mm² | 130 mm |
| S4 | relé 85 | ODrive DC − | 0,5 mm² negro | 250 mm |

Guíate por las letras impresas en tu ODrive y no por la imagen: M0, M1, AUX, DC + y DC −. En la
XDrive de Makerbase los bornes están así:

| Borne | Dónde | Va a |
| --- | --- | --- |
| DC + y DC − | solos, en el **lado corto** | los 24 V |
| AUX | el de dos tornillos en el **centro del lado largo** | la resistencia de freno |
| M0 y M1 | los de tres tornillos a los dos lados de AUX; M1 es el más cercano a DC | motor 1 y motor 2 |

**No conectes nunca la resistencia de freno a DC:** quedaría siempre encendida a 24 V, con casi 290 W.

Conector J3 del ODrive. El pin 1 es 3,3 V: **mídelo antes de conectar nada.**

| Pin | Señal | Va a |
| --- | --- | --- |
| 1 | 3,3 V | los dos encóderes: VDD5V, VDD3V y MOSI unidos |
| 2 | 0 V | los dos encóderes |
| 3 y 4 | CAN L y CAN H | L y H de la placa CAN |
| 5 | 0 V | pantallas de W3 y W4 |
| 6 | 3,3 V analógicos | un hilo de cada termistor |
| 7 | 0 V analógicos | dos resistencias de 3,3 kohm, a los pines 12 y 13 |
| 8 y 9 | reloj y MISO | los dos encóderes |
| 12 y 13 | temperatura del motor 2 y del motor 1 | el otro hilo de cada termistor |
| 14 y 15 | selección del encóder 1 y del encóder 2 | CSn de cada placa |

- **Nunca conectes 5 V al encóder** con VDD5V y VDD3V unidos: lo destruye.
- Diodo 1N4007 en el relé: la raya en el terminal 86.
- El interruptor de 120 ohmios del ODrive y el de la placa CAN, activados.
- Punteras en todos los hilos que van a un tornillo. Etiqueta los dos extremos.

Tumba la torre con su base sobre una toalla, con el suelo al lado como un libro abierto. La figura muestra el mazo completo.
Los motores permanecen desconectados por sus conectores de bala durante estas comprobaciones.

**Antes de dar tensión, mide:**

| Entre | Debe dar |
| --- | --- |
| DC + y DC − del ODrive | Sin cortocircuito. El valor sube mientras se cargan los condensadores |
| Salida del fusible y relé 86, botón suelto, resistencia fría | Menos de 1 ohmio |
| Lo mismo, con el botón pulsado | Abierto |
| Pines 37 y 39 de la Pi, botón suelto / pulsado | Abierto / menos de 1 ohmio |
| Pines 3 y 4 de J3 | Unos 60 ohmios |
| Cualquier fase y los tornillos o 0 V | Abierto |

Cierra el suelo con 4 x M4x12 avellanados, sin pillar cables. Después baja la tapa trasera
desde arriba, entre la torre y el botón de paro, y fíjala con 4 x M3x10 avellanados. Solo tapa: ningún eje se apoya en ella, así que
puedes quitarla cuando quieras para mirar las correas.

## 14. Primera tensión, con los motores sin conectar

1. Todos lejos del brazo. Pulsa el paro y enchufa: la Pi arranca y el ODrive sigue apagado.
2. Suelta el paro: suena el relé y se enciende la luz del ODrive. Púlsalo: se apaga.

Si algo huele, echa humo o se calienta, desenchufa primero y piensa después.

## 15. Poner las tapas en los rieles

![Tapas con pata y goma](../media/build/s15_feet_es.jpg)

1. Pega una goma de 20,6 mm en el hueco de cada tapa. Limpia antes el plástico con alcohol y aprieta 30 segundos.
2. Mete una tuerca en T de M5 en la ranura **superior** y otra en la ranura **lateral interior** de cada extremo de los rieles.
3. Empuja cada tapa sobre su extremo hasta el tope. Las patas miran hacia fuera: las dos de delante hacia delante, las dos
   de detrás hacia atrás. P14 y P15 son simétricas: si una pata mira hacia la base, cámbiala de extremo.
4. Fija cada tapa con 2 x M5x10 y arandelas: uno desde arriba y otro por el lado que no tiene pata. Comprueba que las tuercas en T
   han girado.
5. Ponlo en una mesa seca y nivelada. No debe cojear. Si cojea, afloja los tornillos de un riel, deja que se asiente y
   aprieta.
6. Engancha la balanza en lo alto de la torre y tira despacio: con **1 kg** hacia delante, hacia atrás y hacia los lados
   ninguna pata debe levantarse ni deslizarse. Sujeta el robot con la otra mano.
7. Da una vuelta completa a mano a los dos eslabones. No deben acercarse a nada que esté en la mesa.

**Hasta dónde aguanta.** Con el brazo levantado, los valores calculados para volcarlo desde la punta son 9,4 N (0,95 kg)
hacia delante, 11,5 N hacia atrás y 18,1 N hacia los lados. Quedan por verificar el deslizamiento,
los golpes y la aceleración durante un fallo.

**No hay nada entre el brazo y tú.** Esta versión no lleva pantalla. Usa gafas de seguridad, ponte detrás del robot,
junto al botón de paro, y que nadie esté a menos de 2,5 m por delante ni por los lados. Un eslabón roto saldría
hacia un lado o hacia arriba.

## 16. Preparar la Raspberry Pi

Desde aquí, la pantalla del programa está en inglés: los nombres de los botones van tal como los verás.

1. Con Raspberry Pi Imager graba **Ubuntu Server 24.04 LTS de 64 bits** en la microSD, con tu wifi, tu usuario y SSH activado. Entra desde
   tu ordenador con `ssh -L 8080:localhost:8080 USUARIO@IP-DE-LA-PI`. Esa orden también trae la pantalla del robot a tu navegador.
2. Una Pi 3 tiene 1 GB de memoria y compilar pide otro tanto. Dale 2 GB de la tarjeta:

   ```sh
   sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile
   ```

3. Descarga y compila. En una Pi 3 puede tardar más de una hora:

   ```sh
   sudo apt update && sudo apt install -y git g++ cmake ninja-build pkg-config can-utils python3-venv \
       libeigen3-dev nlohmann-json3-dev libcpp-httplib-dev
   git clone https://github.com/SrKastros/PendulumControlProject.git && cd PendulumControlProject
   cmake -S . -B build -G Ninja -DPENDULUM_BUILD_TESTS=OFF && cmake --build build --target pendulum_rig -j 1
   ```

4. Pon los límites del primer día en `config/drive.json`:

   ```json
   "current_a": 4.0, "motion_speed_rad_s": 2.0, "motion_acceleration_rad_s2": 5.0
   ```

5. **Ensaya en simulación.** No toca ningún motor:

   ```sh
   ./build/pendulum_rig --controller pid
   ```

   Abre <http://localhost:8080> en tu ordenador y haz ahí el paso 21 entero. La pantalla y las órdenes serán las mismas con el robot.

**Comprueba:** la pantalla dice PID, y el eslabón va a 90° y vuelve.

## 17. Configurar el ODrive, sin motores

Los motores siguen desenchufados de sus conectores de bala. Los termistores, conectados.

> **Antes de enchufar o quitar algo del ODrive, desenchufa la red y espera un minuto.**

1. Mide con el multímetro la tensión en DC + y DC − y la resistencia de freno con su cable. Usa tus dos números en lugar de `24.1` y `2.0`.
2. Une el USB del ODrive a la Pi e instala la herramienta de su versión:

   ```sh
   python3 -m venv ~/odrive && ~/odrive/bin/pip install odrive==0.5.1.post0
   sudo ~/odrive/bin/odrivetool udev-setup
   ```

3. Pregunta a la placa qué es, comprueba, escribe y vuelve a comprobar:

   ```sh
   ~/odrive/bin/python hardware/odrive/setup_odrive.py --identify
   ~/odrive/bin/python hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0
   ~/odrive/bin/python hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0 --apply
   ~/odrive/bin/python hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0
   ```

Si se pierde la conexión al guardar o reiniciar, la persistencia queda sin confirmar hasta una lectura independiente tras el reinicio.

Este programa nunca mueve un motor y se detiene si no reconoce la placa. No instales otro firmware para saltártelo, y nunca uses
`odrivetool dfu`.

**Comprueba:**

- La última orden termina en "All settings match" y los dos motores marcan la temperatura de la sala.
- Sujeta un termistor entre dos dedos: solo sube la temperatura de ese motor.
- El botón de paro apaga el ODrive, también con la Pi apagada.

## 18. Leer los encóderes por CAN, sin motores

1. Mira el cristal de la placa CAN: `12.000` u `8.000`. Añade esto al final de `/boot/firmware/config.txt`, con `oscillator=8000000` si es
   de 8, y reinicia la Pi:

   ```text
   dtparam=spi=on
   dtoverlay=mcp2515-can0,oscillator=12000000,interrupt=25,spimaxfrequency=2000000
   ```

2. Arranca CAN, cada vez que enciendas la Pi, y mira los encóderes. Este modo no envía órdenes:

   ```sh
   sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
   ./build/pendulum_rig --backend odrive --monitor
   ```

3. Mirando de frente, gira a mano el eslabón 1 contra las agujas del reloj, y después el 2. Si una cuenta baja, pon `"direction": -1` en ese
   motor, en `config/drive.json`.

**Comprueba:**

- Cada cuenta cambia sin saltos en una vuelta entera del motor. En reposo tiembla unas pocas cuentas.
- El eslabón 1 cambia la primera cuenta y el 2, la segunda. Si es al revés, están cruzados los pines 14 y 15 de J3.
- CAN pasa diez minutos sin errores: `ip -details -statistics link show can0`.

## 19. Calibrar los motores, sin correas

Desde aquí **el robot se puede mover.** Hay siempre una segunda persona con la mano junto al paro, y dice que sí antes de cada movimiento.
Lee antes la [seguridad](../safety.md).

1. Desenchufa la red. Quita la tapa trasera, afloja las dos cunas, sube los motores y saca cada correa hacia atrás de su polea grande. Átala
   donde no toque nada. Si una no sale, saca el módulo del motor.
2. Enchufa los motores en sus conectores de bala y vuelve a dar tensión.
3. Abre `~/odrive/bin/odrivetool` y calibra el motor 1. Pita y gira despacio:

   ```python
   odrv0.axis0.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
   dump_errors(odrv0)                              # no debe salir ningún error
   odrv0.axis0.motor.config.pre_calibrated = True
   odrv0.axis0.encoder.config.pre_calibrated = True
   odrv0.save_configuration()
   ```

   Haz lo mismo con el motor 2, con `axis1`.
4. Mira `odrv0.axis0.motor.config.phase_resistance`, y el de `axis1`: cerca de 0,145 ohmios, y los dos iguales con un 10 % de margen.
5. Mueve cada motor con muy poco par y apágalo. Debe girar hacia donde sube `odrv0.axis0.encoder.pos_estimate`:

   ```python
   odrv0.axis0.controller.input_torque = 0.01
   odrv0.axis0.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
   odrv0.axis0.requested_state = AXIS_STATE_IDLE
   ```

6. Cierra `odrivetool`. Activa el vigilante, que apaga los motores si la Pi calla: repite la orden de escribir del paso 17 con
   `--apply --watchdog`.

**Comprueba:** el paro detiene un motor que gira, y tras diez minutos encendidos en reposo ninguno está caliente.

Desenchufa la red, vuelve a poner las correas, ténsalas como en el paso 10 y cierra la tapa trasera.

## 20. Buscar los ceros

El robot solo sabe dónde están los eslabones si le dices dónde es cero.

1. Con los motores apagados, abre otra vez `./build/pendulum_rig --backend odrive --monitor`.
2. Deja colgar los dos eslabones. El 2 puede quedarse torcido por el rozamiento: alinéalo a mano con el borde del 1.
3. Llega a esa posición desde la izquierda y anota las dos cuentas. Después, desde la derecha. Escribe el valor medio de cada una en
   `"zero_count"`, en `config/drive.json`.
4. Da prioridad al programa: añade `USUARIO - rtprio 90` y `USUARIO - memlock unlimited` a `/etc/security/limits.conf`, y vuelve a entrar.

**Comprueba:** con el brazo colgando, `--monitor` da 0° en los dos, con un grado de margen.

## 21. Probar la posición con PID

El PID corre en la Pi: compara cada ángulo con el que pides, 250 veces por segundo, y manda al ODrive el par que lo corrige. El modo de
posición del propio ODrive es otra cosa y sigue bloqueado.

**Antes:** tornillos de las patas y rayas de los dos M5 en su sitio, `odrivetool` cerrado, gafas puestas, nadie a menos de 2,5 m por
delante ni a los lados, tú detrás del robot. Pulsa el paro: la luz del ODrive se apaga. Suéltalo.

1. Arranca con el PID. Sin `--controller pid` empezaría con otro controlador, el MPC:

   ```sh
   ./build/pendulum_rig --backend odrive --controller pid --log pid.csv
   ```

2. En <http://localhost:8080>, comprueba que el controlador es **PID**. La primera vez pide **Clear fault**: es normal.
3. Cuelga los dos eslabones rectos, míralos de frente y pulsa **Both links hang straight**. Si uno cuelga torcido, los ángulos saldrán mal.
4. Espera a **Ready** y pulsa **Start motors**. El brazo debe quedarse quieto.
5. Pide estos ángulos, uno a uno, con **Go**. Pasa al siguiente solo si el anterior sale bien:

   | | Upper link (eslabón 1) | Lower link (eslabón 2) |
   | --- | --- | --- |
   | 1 | 10° y 0° | quieto |
   | 2 | quieto | 10° y 0° |
   | 3 | 30° y 0° | quieto |
   | 4 | quieto | 30° y 0° |
   | 5 | 90° | quieto |
   | 6 | en 90° | 90°, 0° y −90° |
   | 7 | 0° | 0° |

6. Termina siempre con **Lower and switch off**. Al acabar dice **Stopped**, y es normal.

**Está bien si:**

| Qué miras | En simulación | En el robot, acepta |
| --- | --- | --- |
| Diferencia entre la línea y la de puntos, en la gráfica del ángulo | 0,1° | 2° quieto, 5° en movimiento |
| Cuánto tarda en llegar a 10°, 30° y 90° | 0,4, 0,7 y 1,2 s | casi lo mismo |
| Par del eslabón 1 quieto a 90° | 0,20 N·m (término gravitatorio de 0,203 N·m) | 0,18 a 0,30 N·m |
| El nivel de un móvil sobre el eslabón a 90° | | horizontal, con 3° de margen |

La columna del robot es un punto de partida elegido, no una medida: nadie lo ha construido. Esta orden dice el mayor error de cada eslabón, en grados:

```sh
awk -F, '$14=="active" {a=($2-$6)*57.3; b=($3-$7)*57.3; if (a<0) a=-a; if (b<0) b=-b; if (a>A) A=a; if (b>B) B=b} END {print A, B}' pid.csv
```

**Si no sale bien, pulsa el paro.** Quita la fuerza, no frena: el brazo cae.

| Lo que ves | Qué haces |
| --- | --- |
| Un eslabón va al revés | Repite el punto 3 del paso 18 y los ceros |
| Tiembla o zumba | Baja `kPidBandwidth` de 20 a 12 en `src/controllers.cpp` y compila otra vez. En simulación el error sube a 0,6° |
| Llega tarde o no llega | Mira si roza algo o si la correa patina. Si el par pasa de 0,30 N·m a 90°, el brazo pesa más que el modelo |
| Llega, pero el nivel no da horizontal | Los ceros están mal: repite el paso 20 |
| Se para solo | La pantalla dice por qué. Las causas están en [bring-up.md](../bring-up.md#if-something-fails) |

Qué significa cada término y cómo ajustarlo: [clase 2 del curso](../../curso/02-pid/README.md).

## 22. Probar los paros y subir a los límites normales

1. Con el brazo casi colgando, provoca una vez cada fallo. Los motores deben apagarse siempre: botón de paro, navegador cerrado, programa
   terminado con `kill -9`, CAN cortado con `sudo ip link set can0 down`, y un eslabón frenado con un palo acolchado, **nunca con la mano**.
2. Traza una raya a lápiz sobre cada correa y su polea. Tras diez movimientos deben seguir alineadas.
3. Permite 5 A y 10 vueltas por segundo: repite la orden de escribir del paso 17 con `--stage final --watchdog --apply`.
4. Sube en dos o tres veces los límites de `config/drive.json` hasta 5 A, 6 rad/s y 18 rad/s². Repite el paso 21 cada vez.
5. Prueba **Both up** y después **Turn without end**, primero despacio.

**Comprueba:** tras diez minutos los motores siguen por debajo de 50 °C. El PETG se ablanda cerca de 70 °C.

Ya tienes el robot en marcha. Anota lo que mediste en [assumptions.md](../assumptions.md).

## Si algo no encaja

| Lo que ves | Causa probable |
| --- | --- |
| El eslabón 1 tiene juego a lo largo del eje | Falta una junta tórica, la de P07 o la de P21, o un rodamiento no está al fondo |
| El eslabón 2 tiene juego al girarlo | La correa del codo o el M5x100 están flojos, o el hexágono de P16 queda ancho: cambia `FIT` y repite P16 |
| Un eje gira duro | El rodamiento entró torcido, el eje es grueso o el plástico toca los dos aros. Afloja su tope (P17, P21 o P22): si entonces gira libre, falta sitio para la junta. Rebaja 0,2 mm la cara de ese tope, o el borde de P17, con lija sobre una mesa plana |
| Un eje se mueve a lo largo más de 0,2 mm | Falta la junta tórica o le sobra sitio: pon otra junta o un aro fino de papel debajo |
| El motor mueve el eslabón a saltos | Correa floja o un tornillo de polea suelto |
| Una raya de pintura se ha partido | Ese tornillo está flojo. Apriétalo con fijador y repite los ceros |
| La correa del codo sigue floja con el tensor al máximo | Correa más larga de 400 mm o distancia impresa corta. Mídela: 139,7 mm |
| La correa del codo está tensa con el tensor hacia fuera | La distancia impresa es larga. Corrige la escala o agranda la ranura |
| El encóder salta | Imán no magnetizado por el diámetro, más de 1,6 mm de aire hasta la tapa, o el cable va junto a las fases |
