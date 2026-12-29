# Auditoría de componentes

Revisión J, 29 de diciembre de 2026. Compara cada pieza comprada con su fuente y dice cuáles debes medir.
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
| Rodamientos 6707, 6705 y 6702 | 35 x 44 x 5, 25 x 32 x 4 y 15 x 21 x 4 mm | Medidas normalizadas, y páginas de [Kugellager-Express](https://www.kugellager-express.de/deep-groove-ball-bearing-6707-61707-2rs-35x44x5-mm?cmpscreen) y [Lily Bearing](https://www.lily-bearing.com/products/6702zz/) | alta en las medidas; comprueba que giran suaves | P01, P05, P06, P07, P09 |
| Convertidor de 5 V | 63 x 32 x 18 mm | Anuncio | media | P11 |
| Fuente, si no es la Mean Well | Hasta 167 x 67 x 35 mm | Hoja de la GST120A24 | alta para ese modelo | P11 |

## Mecánica

| Pieza | Medida usada | Fuente | Resultado |
| --- | --- | --- | --- |
| Rodamiento 6705, codo | 25 x 32 x 4 mm; carga estática 841 N | Lily Bearing | Correcto: el caso peor calculado es 153 N |
| Rodamiento 6707, hombro | 35 x 44 x 5 mm; carga estática 1630 N | Kugellager-Express | Correcto: 137 N en el caso peor |
| Rodamiento 6702, eje interior | 15 x 21 x 4 mm; carga estática 583 N | Lily Bearing | Correcto: 37 N |
| Correas GT2 de 300 y 400 mm | 150 y 200 dientes, paso de 2 mm | Norma GT2 | Correcto; las distancias entre ejes salen de ahí |
| Eje hueco impreso | 35 mm en los rodamientos | Calculado: 1,5 MPa a lo largo y 1,1 entre capas con 20 N en la punta | Correcto, con límites de 15 y 7,5 |
| Eje interior impreso | 15 mm en los rodamientos, M5x90 de acero dentro | Calculado sin contar el acero: 2,9 y 1,7 MPa siempre puestos por la correa | Correcto, con límites de 6 y 3 |
| Poste del codo impreso | 25 mm, M5x30 de acero dentro | Calculado a mano, sin contar el acero: 1,5 MPa entre capas | Correcto, con límite de 7,5 |
| Un eje impreso de 8 mm | No se usa | Calculado: 43,8 MPa entre capas | **Se rompería**: el límite es 7,5. Macizo haría falta un mínimo de 14,4 mm |
| Imán | Cilindro de 6 x 2,5 mm, magnetizado por el diámetro | Hoja del AS5048: de 6 a 8 mm y 2,5 mm de alto como mínimo | Correcto en el mínimo de altura |
| Sujeción del imán | Labio de 0,8 mm delante, polea detrás, tres nervios que aprietan y epoxi | Sin contar el epoxi, el rozamiento aguanta 36 mN·m; el motor podría pedir 0,7 | Correcto en cálculo, con fuerza y campo supuestos. Los imanes no se han probado |
| Aire entre chip y tapa del imán | 1,1 mm; hasta el imán, dentro de 0,5 a 2,5 mm | Hoja del AS5048 | Correcto |
| Imán centrado con el chip | Límite de 0,25 mm; suma estadística 0,23 mm, peor caso 0,55 mm | Cadena de tolerancias calculada | **Hay que alinear** al montar: paso 5 |
| Tornillos | Largo, rosca y paso de llave de cada uno | Comprobados en el modelo 3D | Correcto si las roscas del motor tienen 3 mm |
| Correas de los motores | 10 N en cada tramo, 284 Hz; 11,7 dientes en contacto con la polea pequeña | Calculado | La carrera de la cuna, 2,5 mm hacia dentro y 2 hacia fuera, alcanza. El tirón de trabajo es 11,3 N y la correa admite 26,3 N |
| Correa del codo | 15 N en cada tramo, 155 Hz; el tensor se tira con 2,8 N | Calculado | El tensor recoge de 0,44 a 1,10 mm y la correa pide 0,6 mm. Se tensa por una abertura de la tapa, sin desmontarla |
| Hexágono de la polea P16 | 12,4 mm entre caras; 1,1 MPa de presión con 5 A | Calculado | Correcto, con límite de 6. El par no depende del apriete |
| Rozamiento de los rodamientos | Unos 12 N·mm en el hombro y 9 N·mm en el codo con su eje interior | Estimado con un coeficiente de 0,002, duplicado | Es del 2 al 3 % de los 409 N·mm del motor. **Mídelo al montar** |
| Juego del codo para su junta tórica | 0,7 mm de hueco para una junta de 1 mm; de 0,65 a 1,0 mm en el 99,7 % de los casos y de 0,45 a 1,19 en el peor | Cadena de tolerancias calculada, con tolerancias supuestas | Correcto en lo normal. En el peor caso la junta quedaría floja: se arregla con un aro de papel |
| Rieles 2020 | 500 mm, ranura de 6 mm | Página de Rat Rig | Correcto; no se cortan |
| Goma de las patas | 20,6 x 20,6 x 7,6 mm, adhesiva | Hoja de 3M y RS | Correcto |
| Vuelco | 8,4 N hacia delante, 10,3 hacia atrás y 16,1 hacia los lados, en la punta del brazo levantado | Calculado con unos 3,8 kg de robot | Aguanta su movimiento con un margen de 3. **No aguanta a una persona que tira** |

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

## Qué impide que resbale cada unión

Par máximo en cada articulación: 0,41 N·m. «Forma» quiere decir que la unión no puede girar sin romperse.

| Unión | Qué la sujeta | Tipo |
| --- | --- | --- |
| Polea pequeña a la campana del motor | 4 tornillos M3 | Forma |
| Motor a eje hueco, y motor 2 a su polea | Correa dentada con 11,7 dientes en contacto | Forma, si la correa está tensa |
| Eje hueco a eslabón 1 | 4 tornillos M3 en insertos | Forma |
| Eje interior con la polea del motor 2 | Una sola pieza impresa | No hay unión |
| Eje interior a la polea de 60 dientes P16 | Hexágono de 12,4 mm. El tornillo M5 solo la mantiene en su sitio | Forma |
| Eslabón 2 con su polea de 60 dientes | Una sola pieza impresa | No hay unión |
| Poste del codo a la caja del eslabón 1 | Una sola pieza impresa | No hay unión |
| Tapa con pata a riel | Caja alrededor del riel y tornillo M5 | Forma |
| Cuna del motor a la torre | 2 tornillos M4 en ranuras, 280 N frente a 31 N de las correas | Rozamiento, con margen de 9 |
| Tensor de la correa del codo | Tornillo M3 en ranura | Rozamiento, con 2,8 N de carga |

Las dos últimas deben poder moverse para tensar. Si cedieran, la correa se aflojaría: por eso se comprueba su sonido.

## Qué movimientos quedan libres

Solo deben poder moverse tres cosas: el eslabón 1 y el 2 alrededor de su eje, y el rotor de cada motor. Para cada pieza que
gira, esto impide lo demás. La regla es la misma en los tres ejes: **un escalón a un lado, una pieza atornillada al otro y una
junta tórica que quita el juego**. No hay clips, prisioneros ni piezas a presión en los ejes:

| Pieza | Hacia atrás | Hacia delante | Hacia los lados e inclinarse | Girar sobre su eje |
| --- | --- | --- | --- | --- |
| Eslabón 1 y eje hueco | Junta tórica y rodamiento delantero de la torre | Collar del eje hueco contra el rodamiento trasero | Dos rodamientos 6707 a 36,5 mm | 4 tornillos M3 entre los dos |
| Eje interior | Polea P16 y junta tórica contra el rodamiento delantero | Escalón del eje contra el rodamiento trasero | Dos rodamientos 6702, uno en cada punta del eje hueco | La correa de su motor |
| Polea P16 | Apoya en la punta del eje | Tornillo M5x90 con arandela de 15 mm | El hexágono | El hexágono |
| Eslabón 2 | Escalón del poste contra el rodamiento trasero | Tapa P17 y junta tórica, con tornillo M5x30 en una tuerca detrás de la caja | Dos rodamientos 6705 a 14,4 mm | La correa del codo |
| Imán | Extremo de la polea P04 | Labio de P12 | Tres nervios y epoxi | Nervios y epoxi |

En el modelo, los dos eslabones dan la vuelta completa sin tocar nada y ninguna pieza se cruza con otra. Eso no
detecta el juego real ni el rozamiento: los rodamientos baratos y la impresión dan algo de holgura que solo se ve al montar.

## ¿Giran sin rozamiento?

Sin rozamiento, no: ningún eje real gira así. Lo que se ha comprobado es que **ningún plástico roza con otro**: cada eje toca
solo el aro interior de sus dos rodamientos, y cada asiento solo el exterior.

- El rozamiento estimado de los rodamientos es del 2 al 3 % del par del motor. Las correas y los imanes de los motores frenan más: el
  control cuenta con 19 N·mm en cada articulación.
- El peso del eslabón 2 da como mucho 9,9 N·mm. Por eso puede quedarse quieto donde lo dejes con los motores apagados. Es normal.
- Lo que más lo estropearía es apretar de más: los M5 van con 0,5 N·m, y la tapa apoya en el poste, no en el rodamiento.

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
| **Ejes impresos gruesos con un tornillo M5 dentro** | Elegido: la polea y el eje son la misma pieza y casi todas las uniones desaparecen |

Entre las soluciones que giran sin fin y se pueden imprimir, no encontré una más simple. No es prueba de que no exista.

| | Revisión I | Revisión J |
| --- | --- | --- |
| Piezas en el modelo 3D | 183 | 160 |
| Tornillos | 78 | 71 |
| Compra estimada, sin lo que se dice en la lista | 333 EUR | 324 EUR |
| Eslabón 1 y eslabón 2 | 225 g y 97 g | 236 g y 61 g |
| Diseños impresos | 15 | 17 |

## Qué cambió con esta revisión

- Se van los dos ejes de acero, los dos cubos de metal, las dos poleas de 60 dientes, los clips, los rodamientos 688 y todos los prisioneros.
- Llegan dos rodamientos 6707, dos 6702, tres juntas tóricas, un M5x90, un M5x30 y dos tuercas M5. Los 6705 que ya tienes pasan al codo.
- Se imprimen otra vez P00, P01, P02, P05, P06, P07, P08 y P09, y son nuevas P16 y P17. Las demás no cambian.
- El eslabón 2 pesa menos, así que el control tiene más margen. Pasan las pruebas en simulación, también con un 20 % más de masa y rozamiento.
- **Error corregido:** en el cálculo de esfuerzos de la revisión I, el caso del empujón de lado con el brazo recto tenía un momento con el signo
  cambiado, que restaba carga. Está corregido y todas las piezas del brazo se calcularon otra vez.
- El primer eslabón 2 de esta revisión no pasó: 16,2 y 11,0 MPa junto a la cabeza, con límites de 15 y 7,5. Ahora esa zona es maciza: 11,6 y 3,7.

## Lo que queda más justo

- **P07 sin su tapa** llega a 5,7 MPa entre capas con el codo a 90 grados, con límite de 7,5. Con la tapa puesta baja a 3,8.
- **P09** llega a 11,6 MPa a lo largo de las capas con 20 N de lado en la punta, con límite de 15, y se dobla 3 mm.
- **Un golpe a toda velocidad** rompería el eslabón 2: se calculan unos 190 N.
- Los límites suponen una impresión maciza y bien pegada. **Nada se ha impreso ni probado.** Que lo revise una persona cualificada antes de usarlo.
