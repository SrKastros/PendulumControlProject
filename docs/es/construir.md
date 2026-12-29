# Construir el doble péndulo

Paso a paso, desde la mesa vacía hasta el primer movimiento con cuidado. Versión inglesa:
[../build.md](../build.md).

> **Nadie lo ha construido todavía.** Cada ajuste, tornillo y recorrido se comprobó en el modelo 3D, y
> cada carga se calculó. Haz que alguien cualificado revise el diseño, el cableado y el apoyo en la mesa
> antes de usarlo.

![Todas las piezas en su orden](../media/build/exploded_es.jpg)

Necesitas: impresora de 220 x 220 x 250 mm, soldador con punta para insertos, llaves Allen de 1,3 a 3 mm,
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
| Polea de 60 dientes | Brida y altura | 44 mm como máximo, 16 mm | `PULLEY60` |
| Ejes | Diámetro y largo. Cada uno pasa por un rodamiento 688 sin fuerza | 8,0 mm entre esquinas, 7,0 mm entre caras planas; 112 y 40 mm | `REX`. Con una varilla redonda los prisioneros sujetan solo por rozamiento |
| Cubos de metal (acoplamientos de brida para eje de 8 mm) | Peso: unos 10 g en aluminio, 28 g en acero. **Pon uno de aluminio en el eslabón 2.** Brida, parte redonda, altura y agujeros. Prueba un tornillo M4 en un agujero: ¿es liso o roscado? | 32 mm; 16 mm; 13 mm, 3 de ellos de brida; cuatro agujeros de 4 mm en un círculo de 24 mm | `HUB` |
| ODrive | Contorno, cuatro agujeros y altura | 140,5 x 51,5 mm; 135,5 x 43,5 mm entre agujeros | `ODRIVE_HOLES` en `parts.py` |
| Fuente | Tamaño; el positivo está en el centro del conector | 167 x 67 x 35 mm | `PSU` |

Después de un cambio, genera todo otra vez como explica
[hardware/README.md](../../hardware/README.md).

## 2. Imprimir la pieza de prueba

Imprime `P00_test_piece.stl` con el PETG y los ajustes de las piezas reales.

- Un rodamiento 688 entra con el pulgar en el asiento de 16,0 o en el de 16,1 mm y no se cae. Las piezas
  usan 16,05 mm.
- Un rodamiento 6705 entra igual en el asiento de 32,05 mm.
- Mete un inserto M3 y uno M4 con el soldador y tira fuerte de un tornillo: deben aguantar.
- La parte redonda de un cubo de metal entra a mano en el agujero de 16,3 mm. Si no entra, cambia `HUB["hub_d"]`.
- La placa del encóder entra en el hueco redondo con dos lados planos y no se mueve de lado más de 0,2 mm. Si no entra,
  mídela y cambia `AS5048`: es la pieza cuyo tamaño sale de una foto.

Si un ajuste no va bien, cambia `FIT`, `INSERT3` o `INSERT4` en `params.py` y repite la pieza.

## 3. Imprimir las piezas

Todo en PETG, capas de 0,2 mm, boquilla de 0,4 mm. Los archivos ya están apoyados en el lado correcto.

| Archivo | Piezas | Paredes, relleno | Soportes | Peso |
| --- | --- | --- | --- | --- |
| P01 torre | 1 | 5, 30 % | bajo los apoyos y las orejas | 440 g |
| P02 tapa trasera | 1 | 3, 20 % | no | 80 g |
| P03 cuna del motor | 2 | 6, 100 % | sí | 48 g cada una |
| P04 polea de 32 dientes | 2 | 4, 100 % | no; capas de 0,12 mm | 6 g cada una |
| P05 eje hueco con 120 dientes | 1 | 6, 100 % | dentro de la polea | 60 g |
| P06 polea de 120 dientes | 1 | 6, 100 % | no | 33 g |
| P07 caja del eslabón 1 | 1 | 6, 100 % | bajo el asiento del rodamiento | 107 g |
| P08 tapa del eslabón 1 | 1 | 6, 100 % | bajo los dos salientes | 32 g |
| P09 eslabón 2 | 1 | 6, 100 % | no | 25 g |
| P10 carcasa de la base | 1 | 4, 20 % | en las aberturas | 450 g |
| P11 suelo | 1 | 4, 30 % | no | 230 g |
| P12 tapa del imán | 2 | 4, 100 % | no; capas de 0,12 mm | 1 g cada una |
| P13 puente del encóder | 2 | 4, 100 % | no | 1 g cada uno |
| P14 tapa con pata | 2 | 5, 40 % | no | 60 g cada una |
| P15 tapa con pata, simétrica | 2 | 5, 40 % | no | 60 g cada una |

- Son quince diseños y 21 piezas, unos 1,9 kg sin soportes. Compra 3 kg. La base llena una cama de 220 mm: imprímela sin borde.
- **El brazo debe ser macizo** (P05 a P09): su peso está en el programa y su resistencia se calculó así.
- Quita todos los hilos de plástico de los dientes. Prueba una correa en cada polea: debe asentar en toda
  la vuelta.

## 4. Preparar

1. Mete los insertos, rectos y a ras. **M3:** cuatro en el borde trasero de P01, cuatro en el extremo de
   P05, cuatro en los postes de P07, dos en el brazo del encóder de cada P03 y cuatro en los postes del ODrive de P11. **M4:** cuatro en los apoyos
   interiores de P01, cuatro en sus pies, cuatro en las esquinas de P10 y uno en el poste del relé de P11.
2. Deja puesto el clip pequeño del eje de 112 mm: es un tope, así que no hay que medir. **Quita el clip del eje de 40 mm**
   con un destornillador pequeño y guárdalo: vuelve a su sitio en el paso 10. Mete cada eje en un rodamiento 688: debe pasar
   sin golpes. Prueba a mano un tornillo M4 en los extremos del eje de 40 mm. El fabricante dice que llevan rosca, pero no da
   la medida: no la fuerces, mídela.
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

1. Mete un 6705 en cada extremo del tubo del hombro de P01. El delantero sobresale 1,5 mm. Empuja solo por
   el aro exterior.
2. Mete un 688 en el lado de la polea de P05.
3. Pasa P05 por los dos rodamientos desde atrás.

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

![Cada cubo de metal se atornilla a su eje y a su pieza impresa](../media/build/hubs_es.jpg)

Las dos uniones se hacen igual: un cubo de metal comprado se **atornilla al eje** con dos prisioneros, acero contra acero, y
la pieza impresa se **atornilla a la brida** con cuatro M4.

1. En la mesa, mete un cubo de metal en el eje de 112 mm por el extremo largo, con la parte redonda por delante, **hasta que
   haga tope en el clip**.
2. Gira el cubo hasta que un prisionero quede sobre una **cara plana** del eje. Ponle fijador de roscas y apriétalo con
   fuerza. Después aprieta el segundo.
3. Mete P06 por el mismo extremo. La brida entra en el hueco redondo de P06. Pasa 4 x M4x10 de cabeza redonda desde el otro
   lado, con una tuerca M4 cada uno sobre la brida, y aprieta en cruz. Las cabezas quedan hundidas. Si los agujeros de tu
   cubo vienen roscados, no pongas las tuercas.
4. Pon una arandela de 1 mm.

![Eje interior](../media/build/s04_shaft_es.jpg)

5. Pasa el eje por el eje hueco desde atrás, hasta que P06 y su arandela toquen el rodamiento.

![Motor 2](../media/build/s05_motor2_es.jpg)

6. Monta el módulo 2 en el apoyo grueso, a la izquierda visto desde atrás, como en el paso 7: correa 2
   sobre P06, 2 x M4x16, 280 Hz.

**Comprueba:** los dos ejes giran por separado. Si sujetas uno, el otro no lo sigue.

## 9. Eslabón 1

![Caja del eslabón 1](../media/build/s06_link1_es.jpg)

1. Mete un 688 en el asiento inferior de P07.
2. Monta el tensor en P07: M3x16 por el rodamiento 623, la arandela y el separador, hasta una tuerca en la
   ranura de atrás. Déjalo flojo y empujado **hacia fuera**.
3. Pon la junta tórica en el extremo del eje hueco, contra el rodamiento. Sujeta el eje hueco desde atrás,
   pon P07 y aprieta 4 x M3x10 en cruz. La junta empuja el eje hueco suavemente hacia delante.

**Comprueba:** no hay juego a lo largo del eje y el eslabón gira libre.

## 10. Eslabón 2, tapa y correa del codo

Esta mitad del brazo se monta **en la mesa**, donde llegas a todos los tornillos, y después se pone de una pieza.

![Eslabón 2 con su cubo de metal y su eje](../media/build/s07_link2_es.jpg)

1. Pon el segundo cubo de metal en la mesa, **con la brida hacia abajo**. Mete desde arriba el eje de 40 mm, con el extremo
   **sin** ranura por delante, **hasta que toque la mesa**: ese es su sitio, a ras de la brida. Gira el cubo hasta que un
   prisionero quede sobre una cara plana, pon fijador de roscas en los dos y aprieta primero el de la cara plana.
2. Pon la arandela de 12 mm y M4x8 con fijador en la punta del eje y aprieta. Así el cubo no puede salirse aunque se aflojen
   los dos prisioneros.
3. Mete P09 por el otro extremo del eje, con su cara lisa hacia la brida, hasta pasar la parte redonda del cubo. Pon
   4 x M4x12 de cabeza redonda a través de la brida y del eslabón, con tuercas M4 en los huecos de atrás. Aprieta en cruz. Si
   los agujeros de tu cubo vienen roscados, pon desde atrás M4x8 de cabeza cilíndrica, sin tuercas: caben en los mismos huecos.

![Tapa, poleas, correa y clip](../media/build/s08_lid_es.jpg)

4. Mete dos 688 en P08. Pon en el eje corto una arandela de 1 mm y otra de 0,5 mm, y mete el eje en el rodamiento de abajo
   desde el frente, hasta que las arandelas lo toquen.
5. Apoya todo sobre el eslabón 2, con el interior de la tapa hacia arriba. Pon una arandela de 0,5 mm sobre cada rodamiento.
   Pon la correa de 400 mm en las dos poleas de 60 dientes y bájalas con el cubo hacia abajo: una en el eje corto y la otra
   sobre el rodamiento de arriba.
6. **Vuelve a poner el clip en la ranura** del eje corto, detrás de la polea. Empuja la polea contra el clip, gírala hasta que
   un prisionero quede sobre una cara plana y aprieta los dos prisioneros con fijador de roscas.

**Comprueba:** el eje corto gira libre en la tapa y no notas juego a lo largo.

![La tapa con el eslabón 2 se pone sobre el eslabón 1](../media/build/s09_front_es.jpg)

7. Tumba la torre sobre su espalda, con el brazo hacia arriba. Pon la arandela de 0,5 mm en el eje largo. Sujeta la polea de
   arriba con dos dedos y baja todo de una vez: el eje largo pasa por la polea, la arandela y la tapa, y el corto entra en el
   rodamiento de P07. Aprieta 4 x M3x10 avellanados.
8. Por el agujero de 3,4 mm de arriba de la caja, aprieta los prisioneros de la polea de arriba, primero uno sobre una **cara
   plana** del eje. Usa fijador de roscas.
9. Tensa la correa por las dos aberturas de la tapa: mete la llave en el tornillo del tensor, engancha la balanza a la llave,
   cerca de la tapa, tira hacia el centro con **2,8 N (0,29 kg)** y aprieta el tornillo. Da un golpecito a la correa con un
   palillo por la otra abertura: suena a unos **155 Hz**.

![Corte del codo: una pila de metal desde el clip hasta el tornillo de la punta](../media/build/stops_es.jpg)

10. Da varias vueltas completas a mano a las dos articulaciones.
11. Pinta una raya fina que cruce cada pareja: eje y cubo en P06, y tornillo de la punta y cubo en el eslabón 2. Si un día la
    raya se parte, un tornillo está flojo: apriétalo y vuelve a fijar los ceros.
12. **Al día siguiente, aprieta otra vez** los ocho M4 de P06 y del eslabón 2 y comprueba el sonido de las tres correas. El
    plástico y las correas ceden un poco las primeras horas. Los prisioneros aprietan acero contra acero y no tienen ese
    problema.

**Comprueba:** nada se toca. El eslabón 1 vuelve a colgar solo. El eslabón 2 puede quedarse donde está: lo
sujeta el rozamiento de las correas, y es normal.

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

**Hasta dónde aguanta.** Con el brazo levantado, los valores calculados para volcarlo desde la punta son 8,5 N (0,9 kg)
hacia delante, 10,5 N hacia atrás y 16,4 N hacia los lados. Su propio movimiento más rápido queda 2,7 veces por debajo.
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
| El eslabón 2 tiene juego a lo largo del eje | La polea del codo no está apretada contra su clip, o falta una arandela |
| El eslabón 2 tiene juego al girarlo | Un prisionero flojo, del cubo de metal o de una polea de 60 dientes |
| El motor mueve el eslabón a saltos | Correa floja o un tornillo de polea suelto |
| Una raya de pintura se ha partido | Ese tornillo está flojo. Apriétalo con fijador y repite los ceros |
| La correa del codo sigue floja con el tensor al máximo | Correa más larga de 400 mm o distancia impresa corta. Mídela: 139,7 mm |
| La correa del codo está tensa con el tensor hacia fuera | La distancia impresa es larga. Corrige la escala o agranda la ranura |
| El encóder salta | Imán no magnetizado por el diámetro, más de 1,6 mm de aire hasta la tapa, o el cable va junto a las fases |
