# Construir el doble péndulo

Paso a paso, desde la mesa vacía hasta el primer movimiento con cuidado. Versión inglesa:
[../build.md](../build.md).

> **Nadie lo ha construido todavía.** Cada ajuste, tornillo y recorrido se comprobó en el modelo 3D, y
> cada carga se calculó. Haz que alguien cualificado revise el diseño, el cableado y el apoyo en la mesa
> antes de usarlo.

![Todas las piezas en su orden](../media/build/exploded_es.jpg)

Necesitas: impresora de 220 x 220 x 250 mm, soldador con punta para insertos, llaves Allen de 1,3 a 4 mm,
calibre, multímetro, balanza de equipaje, gafas de seguridad y epoxi.
**No hay que serrar, limar ni taladrar nada:** todo se imprime o se compra ya a medida.
Calcula una semana de impresión y dos días de trabajo. Las piezas llevan los números de la [lista de
piezas](../../hardware/parts.csv). En las imágenes, lo nuevo tiene color y lo ya montado es gris.

## 1. Comprar y medir

Pide lo de la [lista de piezas](../../hardware/parts.csv). Mide esto antes de imprimir, porque las piezas
impresas dependen de ello. La [auditoría](auditoria.md) dice de dónde sale cada medida:

| Pieza | Mide | El modelo usa | Si es distinto |
| --- | --- | --- | --- |
| Motor | Los dos círculos de agujeros de la base y los cuatro agujeros de la campana | 16 y 19 mm; 12 mm | `MOTOR` en `hardware/cad/params.py` |
| Motor | Profundidad de las roscas, con un palillo | entran 3 mm de tornillo | Más o menos arandelas. **Un tornillo más largo destruye el bobinado** |
| Motor | Largo desde la base hasta la cara de la campana | 21,3 mm | `MOTOR["face"]` |
| Placa del encóder | Contorno; el chip está en el centro y dice AS5048**A** | Disco de 17,0 mm con dos lados planos a 14,0 mm; chip a menos de 0,25 mm del centro entre los dos agujeros | `AS5048` |
| Imán | Diámetro y grosor | 6,0 x 2,5 mm | `MAG` |
| Rodamientos | Dos de cada: 6707, 6705 y 6702. Gíralos a mano | 35 x 44 x 5, 25 x 32 x 4 y 15 x 21 x 4 mm | `B6707`, `B6705`, `B6702`. Que sean ZZ: los de goma (2RS) frenan más |
| Tuerca M5 autoblocante | Ancho entre caras y altura | 8,0 y 5,0 mm | `NUT5` |
| ODrive | Contorno, cuatro agujeros y altura | 140,5 x 51,5 mm; 135,5 x 43,5 mm entre agujeros | `ODRIVE_HOLES` en `parts.py` |
| Fuente | Tamaño; el positivo está en el centro del conector | 167 x 67 x 35 mm | `PSU` |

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
  mídela y cambia `AS5048`: es la pieza cuyo tamaño sale de una foto.

Si un ajuste no va bien, cambia `FIT` (asientos y hexágono), `JOURNAL` (ejes), `INSERT3` o `INSERT4` en `params.py` y repite la pieza.

## 3. Imprimir las piezas

Todo en PETG, capas de 0,2 mm, boquilla de 0,4 mm. Los archivos ya están apoyados en el lado correcto.

| Archivo | Piezas | Paredes, relleno | Soportes | Peso |
| --- | --- | --- | --- | --- |
| P01 torre | 1 | 5, 30 % | bajo los apoyos y las orejas | 440 g |
| P02 tapa trasera | 1 | 3, 20 % | no | 80 g |
| P03 cuna del motor | 2 | 6, 100 % | sí | 48 g cada una |
| P04 polea de 32 dientes | 2 | 4, 100 % | no; capas de 0,12 mm | 6 g cada una |
| P05 eje hueco con 120 dientes | 1 | 6, 100 % | no | 84 g |
| P06 eje interior con 120 dientes | 1 | 6, 100 % | no | 47 g |
| P07 caja del eslabón 1 con el poste del codo | 1 | 6, 100 % | solo en el hueco redondo del hombro | 104 g |
| P08 tapa del eslabón 1 | 1 | 6, 100 % | no | 22 g |
| P09 eslabón 2 con 60 dientes | 1 | 6, 100 % | no | 41 g |
| P10 carcasa de la base | 1 | 4, 20 % | en las aberturas | 450 g |
| P11 suelo | 1 | 4, 30 % | no | 230 g |
| P12 tapa del imán | 2 | 4, 100 % | no; capas de 0,12 mm | 1 g cada una |
| P13 puente del encóder | 2 | 4, 100 % | no | 1 g cada uno |
| P14 tapa con pata | 2 | 5, 40 % | no | 60 g cada una |
| P15 tapa con pata, simétrica | 2 | 5, 40 % | no | 60 g cada una |
| P16 polea de 60 dientes | 1 | 4, 100 % | no; capas de 0,12 mm | 13 g |
| P17 tapa del codo | 1 | 4, 100 % | no | 3 g |

- Son diecisiete diseños y 23 piezas, unos 1,9 kg sin soportes. Compra 3 kg. La base llena una cama de 220 mm: imprímela sin borde.
- **Los ejes se imprimen de pie** (P05, P06, el poste de P07 y el cubo de P09): así salen redondos, pero un tirón de lado abre
  sus capas. Imprímelos macizos, despacio (40 mm/s como máximo por fuera), con temperatura alta y poco ventilador, y pon la
  costura en una sola línea. Raspa esa línea donde va un rodamiento. En P06 deja al menos 10 s por capa.
- **El brazo debe ser macizo** (P05 a P09): su peso está en el programa y su resistencia se calculó así.
- Quita todos los hilos de plástico de los dientes. Prueba una correa en cada polea: debe asentar en toda
  la vuelta.

## 4. Preparar

1. Mete los insertos, rectos y a ras. **M3:** cuatro en el borde trasero de P01, cuatro en el extremo de
   P05, cuatro en los postes de P07, dos en el brazo del encóder de cada P03 y cuatro en los postes del ODrive de P11. **M4:** cuatro en los apoyos
   interiores de P01, cuatro en sus pies, cuatro en las esquinas de P10 y uno en el poste del relé de P11.
2. Prueba cada rodamiento en su eje impreso y en su asiento antes de montar nada. Si un eje queda grueso, líjalo con una tira
   de papel de grano 240, dando la vuelta. Rompe con un tornillo M5 la piel de 0,3 mm que cierra el agujero de P16.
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
6. Deja caer la placa del encóder desde atrás en el hueco del brazo, con el chip hacia el imán y la fila de contactos hacia
   abajo. El hueco tiene la forma de tu placa, redonda con dos lados planos, y la centra por el borde. Sus dos agujeros
   quedan vacíos.
7. Pon encima el puente P13 y fíjalo con 2 x M3x8 de cabeza redonda. Para cuando el puente toque el brazo.
   Pasa el cable por la ranura y átalo con dos bridas: los tirones los aguantan las bridas, no la soldadura.
8. Pega el termistor a la parte fija del motor, lejos de la campana.

**Comprueba:** alrededor de 1,1 mm de aire entre el chip y la tapa (de 0,8 a 1,6 mm vale; una tarjeta de banco
pasa, tres juntas no). La placa no se mueve al empujarla con un dedo. La campana gira libre. Ningún tornillo toca el
cobre: más de 1 megaohmio entre cualquier fase y los tornillos. **Imán:** con el epoxi curado, y antes de poner la placa,
sujeta el motor y gira otro imán delante de la tapa. El imán de la tapa no debe moverse.

## 6. Torre y eje hueco

![Rodamientos y eje hueco, desde atrás](../media/build/s02_quill_es.jpg)

1. Mete un 6707 en cada extremo del tubo del hombro de P01, hasta el escalón. El delantero sobresale 1,5 mm más o menos.
   Empuja solo por el aro exterior.
2. Mete un 6702 en cada extremo de P05, hasta el escalón. Los dos quedan a ras del plástico.
3. Pasa P05 por los dos rodamientos grandes desde atrás, hasta que su collar toque el trasero.

**Comprueba:** el eje hueco gira libre y sale por su peso al inclinarlo. Si va duro, lija un poco el tubo.

## 7. Motor 1

![Motor 1, desde atrás](../media/build/s03_motor1_es.jpg)

1. Pasa el lado libre de la correa 1 por la polea del eje hueco y mete el módulo desde atrás sobre el
   **apoyo delgado**, a la derecha visto desde atrás.
2. Fíjalo sin apretar con 2 x M4x16 y arandelas.
3. Empuja el motor hacia abajo hasta que un golpecito en la correa suene a unos **280 Hz** (lo muestra una
   aplicación de afinador) y aprieta.

**Comprueba:** da una vuelta completa al eje hueco. La correa se queda en el centro de las dos poleas. Una
vuelta del eje hueco son 3,75 del motor.

## 8. Eje interior y motor 2

![Todo lo que va en los dos ejes impresos](../media/build/shafts_es.jpg)

En el hombro hay dos ejes impresos, uno dentro del otro, y en el codo un poste impreso. **Un tornillo M5 de acero atraviesa el
eje interior y otro atraviesa el poste.** Aprietan las capas entre sí y sujetarían las piezas si el plástico se agrietara. Cada eje tiene un
escalón a un lado de sus rodamientos y una pieza atornillada al otro, así que no puede salirse hacia ningún lado.

![Eje interior](../media/build/s04_shaft_es.jpg)

1. Mete una tuerca M5 autoblocante en el hueco de seis lados de atrás de P06, con el anillo de nailon hacia atrás.
2. Pasa P06 por el eje hueco desde atrás, hasta que su escalón toque el rodamiento trasero.

![Motor 2](../media/build/s05_motor2_es.jpg)

3. Monta el módulo 2 en el apoyo grueso, a la izquierda visto desde atrás, como en el paso 7: correa 2
   sobre P06, 2 x M4x16, 280 Hz.

**Comprueba:** los dos ejes giran por separado. Si sujetas uno, el otro no lo sigue.

![Corte del hombro](../media/build/shoulder_es.jpg)

## 9. Eslabón 1

![Caja del eslabón 1](../media/build/s06_link1_es.jpg)

1. Mete la segunda tuerca M5 autoblocante en el hueco de atrás de P07, detrás del poste, con el nailon hacia atrás.
2. Monta el tensor en P07: M3x16 por el rodamiento 623, la arandela y el separador, hasta una tuerca en la
   ranura de atrás. Déjalo flojo y empujado **hacia fuera**.
3. Pon la junta tórica de 35 mm en el extremo del eje hueco, contra el rodamiento. Sujeta el eje hueco desde atrás,
   pon P07 y aprieta 4 x M3x10 en cruz. La junta quita el juego.

**Comprueba:** no hay juego a lo largo del eje y el eslabón gira libre.

## 10. Eslabón 2, correa del codo y tapa

![El eslabón 2 es una rueda con dos rodamientos](../media/build/s07_link2_es.jpg)

1. Mete un 6705 en cada lado de P09, hasta el escalón. Empuja solo por el aro exterior.
2. Pon la junta tórica de 15 mm en la punta del eje interior, contra el rodamiento pequeño.

![La polea, la correa y el eslabón 2 entran juntos](../media/build/s08_front_es.jpg)

3. Tumba la torre sobre su espalda, con el brazo hacia arriba. Pon la correa de 400 mm en P16 y en los dientes de P09. Baja las dos piezas a la
   vez: P16 en el hexágono del eje interior y P09 en el poste. El tensor queda por fuera de la correa.
4. Pon la arandela grande en el M5x90, pásalo por P16 y por el eje interior y enróscalo en la tuerca de atrás con una llave de
   4 mm. Sujeta P16. Aprieta **suave, 0,5 N·m**: el lado corto de la llave y un dedo. Lo que cede es el plástico, no el tornillo.
5. Pon la junta tórica de 25 mm sobre el rodamiento delantero del eslabón 2 y encima la tapa P17, y atorníllala con M5x30
   avellanado, igual de suave. La tapa apoya en la punta del poste, no en el rodamiento.

**Comprueba:** sujeta el eslabón 1 y da un toque al 2: sigue girando un momento. Tira de él hacia ti: no notas juego, 0,2 mm como mucho.
Si gira duro, la tapa aprieta el rodamiento: mira la tabla del final.

![Corte del codo: el eslabón 2 gira en el poste como una rueda](../media/build/elbow_es.jpg)

![Tapa](../media/build/s09_lid_es.jpg)

6. Estira el eslabón 2 en línea con el 1: si está doblado, la tapa no entra. Pon la tapa P08, con su arco alrededor de la cabeza del eslabón 2, y aprieta 4 x M3x10 avellanados. El tornillo del eje interior se ve
   por el agujero redondo: puedes apretarlo más adelante sin desmontar nada.
7. Tensa la correa por las dos aberturas de la tapa: mete la llave en el tornillo del tensor, engancha la balanza a la llave,
   cerca de la tapa, tira hacia el centro con **2,8 N (0,29 kg)** y aprieta el tornillo. Da un golpecito a la correa con un
   palillo por la otra abertura: suena a unos **155 Hz**.
8. Da varias vueltas completas a mano a las dos articulaciones.
9. Pinta una raya fina entre la cabeza de cada M5 y el plástico de al lado. **Al día siguiente aprieta otra vez los dos M5**, igual de suave,
   repasa las rayas y comprueba el sonido de las tres correas: el plástico y las correas ceden un poco las primeras horas. Las tuercas
   autoblocantes no se aflojan solas, y el hexágono lleva el par aunque se pierda ese apriete.

**Comprueba:** nada se toca. El eslabón 1 vuelve a colgar solo. El eslabón 2 puede quedarse donde está: lo
sujetan el motor y las correas, y es normal.

## 11. Base

![Torre sobre la base](../media/build/s12_base_es.jpg)

1. Pon la torre sobre P10 y fíjala desde abajo con 4 x M4x16 y arandelas. Hazlo ahora: después estorba la
   electrónica.
2. Quita el bloque de contactos del botón de paro. Mete la cabeza en el agujero de 22 mm desde arriba y pon
   desde abajo la tuerca y el bloque de contactos.

![Suelo y rieles](../media/build/s10_floor_es.jpg)

3. Atornilla los dos separadores de latón con 2 x M3x5 desde abajo. Hazlo primero.
4. Atornilla los dos rieles de 500 mm atravesados bajo P11 con 7 x M5x10, arandelas y tuercas en T: cuatro delante y
   tres detrás. Centra los rieles: sobresalen 143 mm a cada lado de la base. Comprueba que cada tuerca en T ha girado
   dentro de la ranura.

## 12. Electrónica

![Electrónica sobre el suelo](../media/build/electronics_es.jpg)

**El enchufe sigue fuera de la red hasta el paso 14.**

1. Fija el ODrive (4 x M3x8), la Raspberry Pi (4 x M2.5x8), el relé (M4x10 con arandela) y la resistencia
   de freno sobre sus separadores (2 x M3x6).
2. Sujeta el corte térmico plano sobre la resistencia con alambre de acero. El pegamento se soltaría con el
   calor.
3. Mete el convertidor en su marco. Pon la fuente en sus rieles, con la toma de red hacia atrás. Cierra las
   dos cintas, con el cable enrollado y el conector DC encima.
4. Pon el conector alto en la Pi y suelda los hilos de W11 y W12 a sus pines libres 4, 6, 37 y 39. Aísla
   cada uno. Después pon la placa CAN.

## 13. Cablear

![Esquema](../media/wiring-es.svg)

![Cables](../media/build/cables_es.jpg)

La lista completa, con los dos extremos de cada hilo, está en
[wires.csv](../../hardware/electrical/wires.csv). Las longitudes incluyen margen para doblar y pelar.

| Cable | De | A | Hilo | Cortar |
| --- | --- | --- | --- | --- |
| W1 | ODrive M0: A, B, C | motor 1 | 3 x 1,5 mm² silicona | 320 mm |
| W2 | ODrive M1: A, B, C | motor 2 | 3 x 1,5 mm² silicona | 270 mm |
| W3 | encóder y termistor 1 | ODrive J3 | 8 x 0,14 mm² apantallado | 320 mm |
| W4 | encóder y termistor 2 | ODrive J3 | 8 x 0,14 mm² apantallado | 300 mm |
| W5 | conector DC + | fusible | 1,5 mm² rojo | 170 mm |
| W6 | fusible | relé 30 y botón 11 | 1,5 mm² rojo, y 0,5 mm² al botón | 460 mm |
| W7a | relé 87 | NTC 5D-20 | 1,5 mm² rojo | 190 mm |
| W7b | NTC 5D-20 | ODrive DC + | 1,5 mm² rojo | 140 mm |
| W8 | conector DC − | ODrive DC − | 1,5 mm² negro | 180 mm |
| W9 | resistencia de freno | ODrive AUX | 2 x 1 mm² | 240 mm |
| W10 | botón 12 | corte térmico, y de ahí a relé 86 | 0,5 mm² | 160 mm |
| W11 | botón 13 y 14 | Pi, pines 37 y 39 | 2 x 0,25 mm² | 180 mm |
| W12 | convertidor, salida + y − | Pi, pines 4 y 6 | 2 x 0,75 mm² | 210 mm |
| W13 | fusible y conector DC − | convertidor, entrada + y − | 2 x 0,75 mm² | 310 mm |
| W14 | placa CAN, H y L | ODrive J3, pines 4 y 3 | par trenzado 0,25 mm² | 140 mm |
| S4 | relé 85 | ODrive DC − | 0,5 mm² negro | 200 mm |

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
| 14 y 16 | selección del encóder 1 y del encóder 2 | CSn de cada placa |

- **Nunca conectes 5 V al encóder** con VDD5V y VDD3V unidos: lo destruye.
- Diodo 1N4007 en el relé: la raya en el terminal 86.
- El interruptor de 120 ohmios del ODrive y el de la placa CAN, activados.
- Punteras en todos los hilos que van a un tornillo. Etiqueta los dos extremos.

Tumba la torre con su base sobre una toalla, con el suelo al lado como un libro abierto. Motores y
encóderes se conectan al final, antes de cerrar.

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
desde arriba, entre la torre y el botón de paro, y fíjala con 4 x M3x10 avellanados.

## 14. Primera tensión, con los motores sin conectar al ODrive

1. Todos lejos del brazo. Pulsa el paro y enchufa: la Pi arranca y el ODrive sigue apagado.
2. Suelta el paro: suena el relé y se enciende la luz del ODrive. Púlsalo: se apaga.

Si algo huele, echa humo o se calienta, desenchufa primero y piensa después.

## 15. Poner las tapas en los rieles

![Tapas con pata y goma](../media/build/s14_feet_es.jpg)

1. Pega una goma de 20,6 mm en el hueco de cada tapa. Limpia antes el plástico con alcohol y aprieta 30 segundos.
2. Mete una tuerca en T de M5 en la ranura **superior** de cada extremo de los rieles.
3. Empuja cada tapa sobre su extremo hasta el tope. Las patas miran hacia fuera: las dos de delante hacia delante, las dos
   de detrás hacia atrás. P14 y P15 son simétricas: si una pata mira hacia la base, cámbiala de extremo.
4. Fija cada tapa desde arriba con 1 x M5x10 y arandela. Comprueba que la tuerca en T ha girado.
5. Ponlo en una mesa seca y nivelada. No debe cojear. Si cojea, afloja los tornillos de un riel, deja que se asiente y
   aprieta.
6. Engancha la balanza en lo alto de la torre y tira despacio: con **1 kg** hacia delante, hacia atrás y hacia los lados
   ninguna pata debe levantarse ni deslizarse. Sujeta el robot con la otra mano.
7. Da una vuelta completa a mano a los dos eslabones. No deben acercarse a nada que esté en la mesa.

**Hasta dónde aguanta.** Con el brazo levantado, los valores calculados para volcarlo desde la punta son 8,4 N (0,9 kg)
hacia delante, 10,3 N hacia atrás y 16,1 N hacia los lados. Su propio movimiento más rápido queda unas 3 veces por debajo.
Aguanta sus movimientos y un golpe ligero, no a una persona que se apoya o tira de él. Si va a estar donde alguien puede
engancharse, sujeta los rieles a la mesa. Para llevarlo, quita los cuatro tornillos de las tapas o cógelo por los rieles.

**No hay nada entre el brazo y tú.** Esta versión no lleva pantalla. Usa gafas de seguridad, ponte detrás del robot,
junto al botón de paro, y que nadie esté a menos de 2,5 m por delante ni por los lados. Un eslabón roto saldría
hacia un lado o hacia arriba.

## 16. Primer movimiento

Nada se mueve sin un sí de la persona que está al lado. Resumen de [bring-up.md](../bring-up.md), que hay
que seguir completo:

1. Con los motores sin conectar, configura el ODrive con `hardware/odrive/setup_odrive.py`.
2. Lee los encóderes con `./build/pendulum_rig --backend odrive --monitor`. Este modo no envía órdenes.
3. Calibra los motores **sin las correas**.
4. Con el brazo colgando recto, guarda los ceros en `config/drive.json`.
5. Primer movimiento con 4 A y 2 rad/s, una mano junto al paro. Solo después, 5 A y 6 rad/s.

**El paro no frena: quita la fuerza y el brazo cae.**

## Si algo no encaja

| Lo que ves | Causa probable |
| --- | --- |
| El eslabón 1 tiene juego a lo largo del eje | Falta la junta tórica o un rodamiento no está al fondo |
| El eslabón 2 tiene juego al girarlo | La correa del codo o el M5x90 están flojos, o el hexágono de P16 queda ancho: cambia `FIT` y repite P16 |
| Un eje gira duro | El rodamiento entró torcido, el eje es grueso o el plástico toca los dos aros. Afloja el M5 o los cuatro M3: si entonces gira libre, falta sitio para la junta: rebaja 0,2 mm el borde de P17 o de P16 con lija sobre una mesa plana |
| Un eje se mueve a lo largo más de 0,2 mm | Falta la junta tórica o le sobra sitio: pon otra junta o un aro fino de papel debajo |
| El motor mueve el eslabón a saltos | Correa floja o un tornillo de polea suelto |
| Una raya de pintura se ha partido | Ese tornillo está flojo. Apriétalo con fijador y repite los ceros |
| La correa del codo sigue floja con el tensor al máximo | Correa más larga de 400 mm o distancia impresa corta. Mídela: 139,7 mm |
| La correa del codo está tensa con el tensor hacia fuera | La distancia impresa es larga. Corrige la escala o agranda la ranura |
| El encóder salta | Imán no magnetizado por el diámetro, más de 1,6 mm de aire hasta la tapa, o el cable va junto a las fases |
