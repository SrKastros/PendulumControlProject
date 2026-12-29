# Auditoría de componentes

Revisión K, 29 de diciembre de 2026. Compara cada pieza comprada con su fuente y dice cuáles debes medir.
**Ninguna pieza se ha medido en la mano.** «Alta» es una hoja del fabricante o una norma; «media» es un dibujo o anuncio de
vendedor, o una foto con una medida.

## Mide esto antes de imprimir

| Pieza | El modelo usa | De dónde sale | Confianza | Afecta a |
| --- | --- | --- | --- | --- |
| Encóder | Disco de 17,0 mm, lados planos a 14,0 mm, plano inferior a 7,65 mm del centro | Foto del vendedor con la medida de 14 mm; el resto, a escala | media | P03, P13 |
| Encóder, chip | En el centro, entre los dos agujeros, a menos de 0,25 mm | Supuesto: la foto no muestra esa cara | sin confirmar | P03 |
| Motor 5010, base | M3 en círculos de 16 y 19 mm | Dibujo de un vendedor. La página de uavrc no lo dice | media | P03 |
| Motor 5010, campana | 4 x M3 en un círculo de 12 mm | Dibujo de un vendedor. La página de uavrc no lo dice | media | P04, P12 |
| Motor 5010, largo | 21,3 mm de la base a la cara de la campana; 50 mm de ancho | Dibujo de un vendedor; los 50 mm también en uavrc | media | P03 |
| ODrive 3.6, copia | 140,5 x 51,5 mm; agujeros a 135,5 x 43,5 mm | Modelo oficial de la placa 3.5 y fotos de la copia | media | P11 |
| Rodamientos 6707, 6705 y 6702 | 35 x 44 x 5, 25 x 32 x 4 y 15 x 21 x 4 mm | Medidas normalizadas, y páginas de [Kugellager-Express](https://www.kugellager-express.de/deep-groove-ball-bearing-6707-61707-2rs-35x44x5-mm?cmpscreen) y [Lily Bearing](https://www.lily-bearing.com/products/6702zz/) | alta en las medidas; comprueba que giran suaves | P01, P05 a P09, P16, P18, P19 |
| Convertidor de 5 V | 63 x 32 x 18 mm | Anuncio | media | P11 |
| Fuente, si no es la Mean Well | Hasta 167 x 67 x 35 mm | Hoja de la GST120A24 | alta para ese modelo | P11 |

## Mecánica

| Pieza | Medida usada | Fuente | Resultado |
| --- | --- | --- | --- |
| Rodamiento 6705, codo | 25 x 32 x 4 mm; carga estática 841 N | Lily Bearing | Correcto: el caso peor calculado es 128 N |
| Rodamiento 6707, hombro | 35 x 44 x 5 mm; carga estática 1630 N | Kugellager-Express | Correcto: 98 N en el caso peor |
| Rodamiento 6702, eje interior | 15 x 21 x 4 mm; carga estática 583 N | Lily Bearing | Correcto: 29 N |
| Correas GT2 de 300 y 400 mm | 150 y 200 dientes, paso de 2 mm | Norma GT2 | Correcto; las distancias entre ejes salen de ahí |
| Eje hueco impreso | 35 mm en los rodamientos | Calculado: 1,3 MPa entre capas con 20 N en la punta | Correcto, con límites de 15 y 7,5 |
| Eje interior impreso | 15 mm en los rodamientos, M5x100 de acero dentro | Calculado sin contar el acero: 1,1 y 0,4 MPa siempre puestos por la correa. Con la polea sobre el rodamiento, unas 3 veces menos que en la revisión J | Correcto, con límites de 6 y 3 |
| Poste del codo impreso | 25 mm, M5x30 de acero dentro | Calculado a mano, sin contar el acero: 1,5 MPa entre capas | Correcto, con límite de 7,5 |
| Un eje impreso de 8 mm | No se usa | Calculado: 43,8 MPa entre capas | **Se rompería**: el límite es 7,5. Macizo haría falta un mínimo de 14,4 mm |
| Imán | Cilindro de 6 x 2,5 mm, magnetizado por el diámetro | Hoja del AS5048: de 6 a 8 mm y 2,5 mm de alto como mínimo | Correcto en el mínimo de altura |
| Sujeción del imán | Labio de 0,8 mm delante, polea detrás, tres nervios que aprietan y epoxi | Sin contar el epoxi, el rozamiento aguanta 36 mN·m; el motor podría pedir 0,7 | Correcto en cálculo, con fuerza y campo supuestos. Los imanes no se han probado |
| Aire entre chip y tapa del imán | 1,1 mm; hasta el imán, dentro de 0,5 a 2,5 mm | Hoja del AS5048 | Correcto |
| Imán centrado con el chip | Límite de 0,25 mm; suma estadística 0,23 mm, peor caso 0,55 mm | Cadena de tolerancias calculada | **Hay que alinear** al montar: paso 5 |
| Tornillos | Largo, rosca y paso de llave de cada uno | Comprobados en el modelo 3D | Correcto si las roscas del motor tienen 3 mm |
| Correas de los motores | 10 N en cada tramo, 284 Hz; 11,7 dientes en contacto con la polea pequeña | Calculado | La carrera de la cuna, 2,5 mm hacia dentro y 2 hacia fuera, alcanza. El tirón de trabajo es 11,3 N y la correa admite 26,3 N |
| Correa del codo | 15 N en cada tramo, 155 Hz; el tensor se tira con 2,8 N | Calculado | El tensor recoge de 0,44 a 1,10 mm y la correa pide 0,6 mm. Se tensa por una abertura de la tapa, sin desmontarla |
| Hexágono de la polea P16 | 12,4 mm entre caras; 0,9 MPa de presión con 5 A | Calculado | Correcto, con límite de 6. El par no depende del apriete |
| Rozamiento de los rodamientos | Unos 8 N·mm en el hombro y 8 N·mm en el codo con su eje interior | Estimado con un coeficiente de 0,002, duplicado | Es el 2 % de los 409 N·mm del motor. **Mídelo al montar** |
| Juego de los ejes para sus juntas tóricas | 0,7 mm de hueco para una junta de 1 mm, de 0,6 a 0,9 mm en 997 de cada 1000 casos. En la bancada central, 0,75 mm, de 0,5 a 1,1 | Cadena de tolerancias calculada, con tolerancias supuestas | Correcto en lo normal. En el peor caso la junta quedaría floja: se arregla con un aro de papel |
| Rieles 2020 | 500 mm, ranura de 6 mm | Página de Rat Rig | Correcto; no se cortan |
| Goma de las patas | 20,6 x 20,6 x 7,6 mm, adhesiva | Hoja de 3M y RS | Correcto |
| Vuelco | 8,8 N hacia delante, 10,9 hacia atrás y 17,0 hacia los lados, en la punta del brazo levantado | Calculado con unos 4,0 kg de robot | Aguanta su movimiento con un margen de 3. **No aguanta a una persona que tira** |

## Electrónica

| Pieza | Dato usado | Fuente | Resultado |
| --- | --- | --- | --- |
| Encóder AS5048A | 3,3 V con VDD5V y VDD3V unidos; patas 1, 2, 3, 4, 11, 12, 13 | Hoja del fabricante | Correcto. **El orden de los contactos de tu placa no está publicado: mídelo** |
| ODrive 3.6, copia | 24 V, firmware 0.5.1, conector J3 | Documentación oficial de la v3 | Correcto; comprueba 3,3 V en J3 antes de conectar |
| Fuente | 24 V, 5 A, entrada de 100 a 240 V | Hoja de la GST120A24 | Sirve para los 230 V de España. Lleva cable Schuko a C13 con tierra |
| Resistencia de freno | 2 ohmios, 50 W | Anuncio y medida normalizada | Mide de 1,9 a 2,1 ohmios |
| Relé | Bobina de 24 V, contacto de 40 A | Anuncio | Que no sea el de 12 V |
| Corte térmico | 80 °C, cerrado en frío | Anuncio | Compruébalo con el multímetro |
| Botón de paro LAY37-11ZS | Agujero de 22 mm, un contacto que abre y uno que cierra | Página de nafcom.es | Correcto; mide 11-12 y 13-14 |
| Placa CAN | 65 x 30 mm, agujeros de 3 mm | Waveshare y welectron | Correcto; lee si el cristal es de 12 u 8 MHz |
| Raspberry Pi | 85 x 56 mm, agujeros a 58 x 49 mm | Fabricante | Correcto |
| Termistor | 10 kohmios a 25 °C | Anuncio | Que no sea el de 100 kohmios |
| Fusible | 7,5 A | Calculado para 24 V y 5 A | Correcto |

## Revisión junta por junta

Par máximo en cada articulación: 0,41 N·m. «Forma» quiere decir que la unión no puede girar sin romperse. Solo deben poder moverse
el eslabón 1, el eslabón 2 y el rotor de cada motor.

### Qué impide que cada eje se salga

La regla es la misma en los tres ejes: **un escalón a un lado de un rodamiento, un tope atornillado al otro y una junta tórica que quita el
juego.** No hay clips, prisioneros ni piezas a presión.

| Eje | Hacia delante | Hacia atrás | De lado e inclinarse |
| --- | --- | --- | --- |
| Eje hueco P05, con el eslabón 1 | Anillo de tope P21 con 4 tornillos M3, contra el rodamiento de la bancada central. Con 100 N de tirón, 25 N por tornillo de 250 | Caja del eslabón 1, con 4 tornillos M3, contra el rodamiento de la torre | Dos 6707 a 50,8 mm: torre y bancada central P18 |
| Eje interior P06 | Tapa de tope P22, **arandela de acero de 15 mm y tuerca M5 autoblocante**, contra el rodamiento de la bancada trasera. Con 100 N, 2,5 MPa de 15 | Escalón del eje contra ese mismo rodamiento, y anillo P20 con 3 tornillos M3 que sujeta su aro exterior. Con 100 N, 33 N por tornillo de 250 | Dos 6702: bancada trasera P19 y tapa del eslabón 1 |
| Eslabón 2 P09, sobre el poste del codo | Tapa P17 con tornillo M5x30 y **tuerca M5 autoblocante** detrás de la caja. Con 100 N, 0,8 MPa de 7,5 | Escalón del poste | Dos 6705 a 17,2 mm |

El rodamiento delantero del eje interior puede deslizarse un poco a lo largo, a propósito. Así el eje interior solo se fija en un sitio y
dos piezas impresas no pelean por la misma medida.

### Qué sujeta cada unión

| Unión | Cómo se fija | ¿Puede girar o resbalar? | Cómo se coloca en su sitio |
| --- | --- | --- | --- |
| Eje hueco a eslabón 1 | 4 tornillos M3 en insertos | No: forma. 104 N en el inserto más cargado, de 250 | Centrador redondo y tope plano |
| Eje interior a polea delantera P16 | Hexágono de 12,4 mm. El M5x100 la aprieta contra el eje | No: forma. 0,9 MPa de 6 | Topa en el escalón: una sola altura posible |
| Eje hueco y su polea, eje interior y su polea | Una sola pieza impresa | No hay unión | |
| Eslabón 2 y su polea; poste del codo y caja | Una sola pieza impresa | No hay unión | |
| Bancadas P18 y P19 a la torre | 4 tornillos M4 cada una | No: dos pivotes redondos las centran | Los pivotes solo entran en su sitio |
| Rodamientos en sus asientos | Escalón o labio a un lado, tope al otro | No se salen | Hasta el fondo |
| Tapa del eslabón 1 | 4 tornillos M3 avellanados | No | Borde que encaja en la caja |
| Polea pequeña a la campana del motor | 4 tornillos M3 | No: forma | Cara plana |
| Imán | Labio delante, polea detrás, tres nervios y epoxi | No en el cálculo: 36 mN·m de rozamiento frente a 0,7 | Topa en el labio |
| Encóder | Hueco con la forma de la placa y puente con 2 tornillos | No | El hueco lo centra |
| Correas | Dientes; 11,7 en contacto con la polea pequeña | No, si están tensas | 280 y 155 Hz |
| Motor a su cuna | 4 tornillos M3 con dos arandelas | No | Se centra al montar: paso 5 |
| Cuna a la torre | 2 tornillos M4 en ranuras | Por rozamiento: 280 N frente a 31 de las correas | Debe moverse para tensar |
| Tensor de la correa del codo | Tornillo M3 en ranura | Por rozamiento, con 2,8 N de carga | Debe moverse para tensar |
| Torre a la base, base al suelo | 4 tornillos M4 cada una | No | Caras planas |
| Suelo a los rieles | 7 tornillos M5 en tuercas en T | No | |
| Tapa con pata al riel | Caja alrededor del riel y tornillo M5 | No: forma | Tope en el extremo |

Las dos uniones por rozamiento deben poder moverse para tensar. Si cedieran, la correa se aflojaría: por eso se comprueba su sonido.

### Poleas y rodamientos

Cada polea gira alrededor de su rodamiento. La correa tira casi en el centro de él y ya no dobla el eje.

| Correa | Distancia al centro del rodamiento, revisión J | Revisión K | Quién sujeta el rodamiento |
| --- | --- | --- | --- |
| Motor 1 a eje hueco | 12,5 mm | 1,8 mm | Bancada central |
| Motor 2 a eje interior | 10 mm | 2,3 mm | Bancada trasera |
| Del hombro al codo | 12,5 mm | 3,0 mm | Tapa del eslabón 1 |

### Holguras

Entre piezas que se mueven una respecto a otra hay **1,4 mm o más, y 0,7 mm junto a los rodamientos**. Entre la barra del eslabón 2 y la tapa hay 3 mm.
Los dos eslabones dan la vuelta completa en el modelo sin tocar nada, y ninguna pieza se cruza con otra. Eso no detecta el juego real:
los rodamientos baratos y la impresión dan algo de holgura que solo se ve al montar.

## ¿Giran sin rozamiento?

Sin rozamiento, no: ningún eje real gira así. Lo que se ha comprobado es que **ningún plástico roza con otro**: cada eje toca
solo el aro interior de sus dos rodamientos, y cada asiento solo el exterior.

- El rozamiento estimado de los rodamientos es del 2 % del par del motor. Las correas y los imanes de los motores frenan más: el
  control cuenta con 19 N·mm en cada articulación.
- El peso del eslabón 2 da como mucho 9,9 N·mm. Por eso puede quedarse quieto donde lo dejes con los motores apagados. Es normal.
- Lo que más lo estropearía es apretar de más: los M5 van con 0,3 N·m, y la tapa del codo apoya en el poste, no en el rodamiento.

## Cómo lo hacen otros

| Robot | Ejes | Codo |
| --- | --- | --- |
| [hardwareScara](https://github.com/ChKendel/hardwareScara) | **Coaxiales e impresos**, con los dos motores en la base | La polea del codo está impresa dentro del antebrazo, sobre dos rodamientos 6704 |
| [Actuador de ODRI](https://www.mintlify.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/actuator-modules/core-v1) | Polea de salida impresa sobre dos rodamientos de 25 x 32 x 4 mm | Un motor por módulo, insertos M3 |
| [Luke Metz, brazo con ejes huecos](http://lukemetz.com/mechanical-v2-base/) | Hueco e impreso, entre rodamientos axiales apretados | Cuenta que tenía bastante rozamiento |
| [Pendubot](https://coecsl.ece.illinois.edu/ME598/thesis.pdf), Universidad de Illinois | Eje de metal | Sin motor |
| [DFKI](https://www.dfki.de/fileadmin/user_upload/import/15121_Open_Source_Dual-Purpose_Acrobot_Pendubot_Platform_Benchmarking_Control_Algorithms_for_Underactuated_Robotics.pdf), Alemania | Motor directo | Motor en el codo, con cables por el eslabón 1 |
| [Péndulo de varios brazos sobre carro](https://pmc.ncbi.nlm.nih.gov/articles/PMC10458325/) | Eje a presión y anillos de retención | Sin motor |
| Este robot | **Coaxiales e impresos**, dos rodamientos por eje, tornillo de acero en el centro | Polea impresa dentro del eslabón 2, sobre dos rodamientos 6705 |

De hardwareScara viene la idea de unir polea y eslabón en una pieza. De la experiencia de Luke Metz, no apretar los rodamientos de lado:
aquí una junta blanda los empuja sin aplastarlos.

## ¿Es lo más simple y barato?

| Opción | Por qué no |
| --- | --- |
| Un motor en cada articulación | Es lo más simple de todo, pero los cables del codo no dejan girar sin fin, o piden un anillo colector |
| Ejes de acero con cubos de metal, revisión I | Funciona en cálculo, pero son dos ejes, dos cubos y dos poleas compradas, con prisioneros que revisar |
| Eje impreso de 8 mm | Se rompe: 43,8 MPa frente a 7,5 |
| Poleas al lado de los rodamientos, revisión J | Menos piezas, pero las correas doblan los ejes y las holguras eran pequeñas |
| **Ejes impresos con cada polea sobre su rodamiento** | Elegido, la opción B: cinco piezas impresas más, tres de ellas muy pequeñas, y los mismos rodamientos |

Entre las soluciones que giran sin fin y se pueden imprimir, no encontré una más simple que apoye cada polea. No es prueba de que no exista.

| | Revisión J | Revisión K |
| --- | --- | --- |
| Piezas en el modelo 3D | 160 | 182 |
| Tornillos | 71 | 86 |
| Compra estimada, sin lo que se dice en la lista | 324 EUR | 324 EUR |
| Eslabón 1 y eslabón 2 | 236 g y 61 g | 248 g y 64 g |
| Diseños impresos | 17 | 22 |

## Qué cambió con esta revisión

- Llegan las bancadas P18 y P19, el anillo P20 y los topes P21 y P22. El tornillo largo pasa de M5x90 a M5x100, y hay una junta de 35 mm más.
- Se imprimen otra vez P01, P02, P05, P06, P07, P08, P09, P16 y P17. P00, los motores, la base y las patas no cambian.
- La tapa trasera ya no sujeta nada. Se puede quitar para mirar las correas sin desmontar los ejes.
- Las correas se tensan al final, cuando cada eje ya tiene sus dos rodamientos.
- La primera caja del eslabón 1 de esta revisión quedaba muy justa: 14,5 y 7,0 MPa, con límites de 15 y 7,5. Se reforzaron el pie del poste y el del hombro.
  Ahora da 9,5 y 5,0.

## Lo que queda más justo

- **P09** llega a 11,6 MPa a lo largo de las capas con 20 N de lado en la punta, con límite de 15, y se dobla 3 mm.
- **P19**, la bancada trasera, llega a 11,6 MPa con un tirón de 100 N en el eje, con límite de 15.
- **La arandela del M5x100** aprieta el plástico con 5,5 MPa, con límite de 6. Por eso se aprieta tan suave.
- **Un golpe a toda velocidad** rompería el eslabón 2: se calculan unos 190 N.
- **Las juntas tóricas** cubren las tolerancias supuestas en 997 de cada 1000 casos, no en todos. Si un eje queda con juego o duro, la tabla del final de la
  guía dice qué hacer.
- Los límites suponen una impresión maciza y bien pegada. **Nada se ha impreso ni probado.** Que lo revise una persona cualificada antes de usarlo.
