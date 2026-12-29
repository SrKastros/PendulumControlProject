# Auditoría de componentes

Revisión I, 29 de diciembre de 2026. Compara cada pieza comprada con su fuente y dice cuáles debes medir.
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
| Cubo de metal (2) | Brida de 32 x 3 mm, parte redonda de 16 mm, 13 mm de alto, cuatro agujeros de 4 mm en un círculo de 24 mm | [VXB](https://vxb.com/products/8mm-inner-diameter-rigid-flange-shaft-coupling-for) y [Probots](https://probots.co.in/8mm-rigid-metal-flange-coupler.html) dan las mismas medidas. Con ellas salen 28,4 g de acero, y [UNIT Electronics](https://uelectronics.com/producto/acoplamiento-de-brida-para-eje-de-8mm-y-6mm/) dice 28,23 g | media | P06, P09 |
| Polea de 60 dientes | Brida de 44 mm como máximo, 16 mm de alto, cubo de 25 mm | Dibujo de un vendedor | media | P07, P08 |
| Convertidor de 5 V | 63 x 32 x 18 mm | Anuncio | media | P11 |
| Fuente, si no es la Mean Well | Hasta 167 x 67 x 35 mm | Hoja de la GST120A24 | alta para ese modelo | P11 |

## Mecánica

| Pieza | Medida usada | Fuente | Resultado |
| --- | --- | --- | --- |
| Rodamiento 6705 | 25 x 32 x 4 mm | Medida normalizada | Correcto |
| Rodamiento 688 | 8 x 16 x 5 mm | Medida normalizada | Correcto |
| Correas GT2 de 300 y 400 mm | 150 y 200 dientes, paso de 2 mm | Norma GT2 | Correcto; las distancias entre ejes salen de ahí |
| Ejes | goBILDA REX de 112 y 40 mm: 8 mm redondo con seis caras a 7 mm | Páginas de goBILDA y de Steplab, su distribuidor en Europa. No dan tolerancias | Correcto en las medidas publicadas. La página dice que los extremos llevan rosca, sin dar la medida: M4 es un supuesto. También lo es el clip de 12,3 mm |
| Imán | Cilindro de 6 x 2,5 mm, magnetizado por el diámetro | Hoja del AS5048: de 6 a 8 mm y 2,5 mm de alto como mínimo | Correcto en el mínimo de altura |
| Sujeción del imán | Labio de 0,8 mm delante, polea detrás, tres nervios que aprietan y epoxi | Sin contar el epoxi, el rozamiento aguanta 36 mN·m; el motor podría pedir 0,7 | Correcto en cálculo, con fuerza y campo supuestos. Los imanes no se han probado |
| Aire entre chip y tapa del imán | 1,1 mm; hasta el imán, dentro de 0,5 a 2,5 mm | Hoja del AS5048 | Correcto |
| Imán centrado con el chip | Límite de 0,25 mm; suma estadística 0,23 mm, peor caso 0,55 mm | Cadena de tolerancias calculada | **Hay que alinear** al montar: paso 5 |
| Tornillos | Largo, rosca y paso de llave de cada uno | Comprobados en el modelo 3D | Correcto si las roscas del motor tienen 3 mm |
| Correas de los motores | 10 N en cada tramo, 284 Hz; 11,7 dientes en contacto con la polea pequeña | Calculado | La carrera de la cuna, 2,5 mm hacia dentro y 2 hacia fuera, alcanza. El tirón de trabajo es 11,3 N y la correa admite 26,3 N |
| Correa del codo | 15 N en cada tramo, 155 Hz; el tensor se tira con 2,8 N | Calculado | El tensor recoge de 0,44 a 1,10 mm y la correa pide 0,6 mm. Se tensa por una abertura de la tapa, sin desmontarla |
| Cubo de metal con su eje | Dos prisioneros M4, uno sobre una cara plana: 409 N de empuje con el par máximo; se supone que aguanta 1500 N en aluminio | Calculado, sin contar rozamiento | Correcto en cálculo. Tornillo de acero sobre eje de acero: el plástico no interviene |
| Cubo de metal con P06 y P09 | Cuatro M4 en un círculo de 24 mm: 8,5 N cada uno con el par máximo y 46 N si alguien tira de la punta con 20 N | Calculado, sin contar rozamiento | Correcto, con límite de 200 N. Sirve si los agujeros son lisos y si vienen roscados |
| Poleas de 60 dientes con su eje | Un prisionero sobre una cara plana: 409 N de empuje; se supone que aguanta 1500 N si es M3 | Calculado, sin contar rozamiento | Correcto en cálculo. Comprueba que el prisionero es al menos M3 |
| Rieles 2020 | 500 mm, ranura de 6 mm | Página de Rat Rig | Correcto; no se cortan |
| Goma de las patas | 20,6 x 20,6 x 7,6 mm, adhesiva | Hoja de 3M y RS | Correcto |
| Vuelco | 8,5 N hacia delante, 10,5 hacia atrás y 16,4 hacia los lados, en la punta del brazo levantado | Calculado con unos 3,8 kg de robot | Aguanta su movimiento con un margen de 2,7. **No aguanta a una persona que tira** |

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
| Polea P06 a su cubo de metal | 4 tornillos M4 con tuerca, y la brida encajada en un hueco redondo | Forma |
| Cubo de metal a eje interior | 2 prisioneros M4, uno sobre una cara plana | Forma |
| Poleas de 60 dientes a sus ejes | Prisionero sobre una cara plana | Forma |
| Cubo de metal a eje del codo | 2 prisioneros M4, uno sobre una cara plana | Forma |
| Eslabón 2 a su cubo de metal | 4 tornillos M4 con tuerca, y la parte redonda del cubo dentro del eslabón | Forma |
| Tapa con pata a riel | Caja alrededor del riel y tornillo M5 | Forma |
| Cuna del motor a la torre | 2 tornillos M4 en ranuras, 280 N frente a 31 N de las correas | Rozamiento, con margen de 9 |
| Tensor de la correa del codo | Tornillo M3 en ranura | Rozamiento, con 2,8 N de carga |

Las dos últimas deben poder moverse para tensar. Si cedieran, la correa se aflojaría: por eso se comprueba su sonido.

## Qué movimientos quedan libres

Solo deben poder moverse tres cosas: el eslabón 1 y el 2 alrededor de su eje, y el rotor de cada motor. Para cada pieza que
gira, esto impide lo demás:

| Pieza | Hacia atrás | Hacia delante | Hacia los lados e inclinarse | Girar sobre su eje |
| --- | --- | --- | --- | --- |
| Eslabón 1 y eje hueco | Junta tórica y rodamiento delantero de la torre | Polea del eje hueco contra el rodamiento trasero | Dos rodamientos 6705 a 37,5 mm | 4 tornillos M3 entre los dos |
| Eje interior | Polea de 60 dientes contra la arandela de la caja. Si se soltara, el resalte de la tapa trasera a 1 mm | Clip contra el cubo de metal, y P06 contra su arandela | Dos rodamientos 688 | Prisioneros sobre caras planas |
| Polea P06 | Brida del cubo | Arandela y rodamiento | Brida encajada en P06 | 4 tornillos M4 |
| Eje del codo | Cubo de metal contra sus arandelas y el rodamiento de la tapa | Clip contra la polea, y la polea contra la arandela y el rodamiento | Dos rodamientos 688 a 22,3 mm | Prisioneros sobre caras planas |
| Eslabón 2 | Tuercas M4 | Brida del cubo | Parte redonda del cubo | 4 tornillos M4 |
| Cubo del eslabón 2 | Arandelas y rodamiento | Tornillo M4 con arandela de 12 mm en la punta del eje | El eje | Prisioneros |
| Poleas de 60 dientes | Arandela o clip | Arandela y rodamiento | El eje | Prisionero sobre cara plana |
| Imán | Extremo de la polea P04 | Labio de P12 | Tres nervios y epoxi | Nervios y epoxi |

En el modelo, los dos eslabones dan la vuelta completa sin tocar nada y ninguna pieza se cruza con otra. Eso no
detecta el juego real: los rodamientos baratos y la impresión dan algo de holgura que solo se ve al montar.

## Cómo lo hacen otros dobles péndulos

| Robot | Codo | Unión con el eje |
| --- | --- | --- |
| [Pendubot](https://coecsl.ece.illinois.edu/ME598/thesis.pdf), Universidad de Illinois | Sin motor | El eslabón 2 va a su eje con un acoplamiento |
| [DFKI](https://www.dfki.de/fileadmin/user_upload/import/15121_Open_Source_Dual-Purpose_Acrobot_Pendubot_Platform_Benchmarking_Control_Algorithms_for_Underactuated_Robotics.pdf), Alemania | Motor dentro del codo, sin correa. Sus cables van por el eslabón 1 con una guía | El texto no dice cómo se fijan los eslabones |
| [Péndulo de varios brazos sobre carro](https://pmc.ncbi.nlm.nih.gov/articles/PMC10458325/) | Sin motor | Eje a presión en el brazo, y anillos de retención para que no se salga |
| Este robot | Movido desde la torre con ejes coaxiales, para girar sin fin | Acoplamiento de metal atornillado, anillo de retención y tornillo en la punta |

En ninguna de esas tres descripciones aparece una abrazadera de plástico sobre un eje, y esta revisión tampoco la usa.

## ¿Es lo más simple y barato?

| Opción para unir el eje | Por qué no |
| --- | --- |
| Abrazadera impresa, revisión H | El plástico cede y hay que confiar en que se apriete bien |
| Un tornillo que atraviesa el eje | Hay que taladrar acero |
| Pieza a presión sobre el eje | Pide una prensa y una tolerancia que la impresión no da |
| Cubo original de goBILDA con el mismo perfil | Encaja mejor, pero solo lo encontré en tiendas de goBILDA y de robótica |
| **Acoplamiento de brida de 8 mm** | Elegido: se compra en Amazon y AliExpress, unos 8 EUR los dos (estimado), y no se mecaniza nada |

- **Impresión:** las mismas 21 piezas. P06 y P09 pierden la ranura y la abrazadera.
- **Compra:** dos cubos, seis tornillos y seis tuercas más que en la revisión H. Es el precio de quitar el plástico de las dos
  uniones que preocupaban.
- **Montaje:** el codo se arma en la mesa y se pone de una pieza. El mismo cubo sirve para las dos uniones.
- **Dónde queda gasto:** los dos ejes con caras planas son de goBILDA y no los encontré en Amazon ni AliExpress; se piden a Steplab.
  Una varilla lisa de 8 mm también entra en los cubos, pero entonces los prisioneros sujetan solo por rozamiento.

## Qué cambió con esta revisión

- Los dos cubos impresos con abrazadera se cambian por acoplamientos de brida de metal, de aluminio si se puede: en acero cada uno pesa 19 g más, y en el codo eso resta reserva al motor 1.
- La tapa del eslabón 1 lleva dos aberturas para tensar la correa y oír su tono sin desmontar nada.
- El cubo del codo pesa unos 10 g más que el plástico que sustituye. Con ese peso el control falló la prueba con un 20 % más de masa.
  Se quitó plástico donde carga poco: el eslabón 1 pesa 225 g y el eslabón 2, 97 g. La aceleración máxima baja de 20 a 18 rad/s².
  Con las dos cosas pasan las 87 pruebas en simulación.
- Hay que volver a imprimir P06, P07, P08 y P09, y la pieza de prueba P00. Las demás piezas no cambian.
- Siguen sin serrarse, limarse ni taladrarse piezas.
- Los precios están en euros. En welectron, amazon.de, Steplab y Rat Rig, confirma el coste del envío a España.
