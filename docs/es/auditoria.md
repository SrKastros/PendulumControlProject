# Auditoría de componentes

Revisión F, 29 de diciembre de 2026. Compara cada pieza comprada con su fuente y dice cuáles debes medir.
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
| Polea de 60 dientes | Brida de 44 mm como máximo, 16 mm de alto, cubo de 25 mm | Dibujo de un vendedor | media | P07, P08 |
| Convertidor de 5 V | 63 x 32 x 18 mm | Anuncio | media | P11 |
| Fuente, si no es la Mean Well | Hasta 167 x 67 x 35 mm | Hoja de la GST120A24 | alta para ese modelo | P11 |

## Mecánica

| Pieza | Medida usada | Fuente | Resultado |
| --- | --- | --- | --- |
| Rodamiento 6705 | 25 x 32 x 4 mm | Medida normalizada | Correcto |
| Rodamiento 688 | 8 x 16 x 5 mm | Medida normalizada | Correcto |
| Correas GT2 de 300 y 400 mm | 150 y 200 dientes, paso de 2 mm | Norma GT2 | Correcto; las distancias entre ejes salen de ahí |
| Eje interior | 8 mm h9, 110 mm, cortado por la tienda | Página de HTA3D, España | Correcto; puede llegar algo más largo y hasta 112 mm cabe |
| Eje del codo | Pasador ISO 2338 de 8 h8 x 40 mm | Norma | Correcto. **No uses DIN 6325 ni m6:** queda más grueso que el agujero del rodamiento |
| Imán | Cilindro de 6 x 2,5 mm, magnetizado por el diámetro | Hoja del AS5048: de 6 a 8 mm y 2,5 mm de alto como mínimo | Correcto en el mínimo de altura |
| Aire entre chip y tapa del imán | 1,1 mm; hasta el imán, dentro de 0,5 a 2,5 mm | Hoja del AS5048 | Correcto |
| Imán centrado con el chip | Límite de 0,25 mm; suma estadística 0,23 mm, peor caso 0,55 mm | Cadena de tolerancias calculada | **Hay que alinear** al montar: paso 5 |
| Tornillos | Largo, rosca y paso de llave de cada uno | Comprobados en el modelo 3D | Correcto si las roscas del motor tienen 3 mm |
| Correas de los motores | 10 N en cada tramo, 284 Hz; 11,7 dientes en contacto con la polea pequeña | Calculado | La carrera de la cuna, 2,5 mm hacia dentro y 2 hacia fuera, alcanza. El tirón de trabajo es 11,3 N y la correa admite 26,3 N |
| Correa del codo | 15 N en cada tramo, 155 Hz; el tensor se tira con 2,8 N | Calculado | El tensor recoge de 0,44 a 1,10 mm y la correa pide 0,6 mm |
| Abrazaderas impresas de P06 y P09 | 1,56 y 1,64 N·m por rozamiento; 0,78 y 0,82 si el plástico cede y pierde media fuerza | Calculado; la pérdida es un supuesto | Correcto en cálculo frente a 0,41 N·m. **Aprieta otra vez al día siguiente** |
| Poleas de 60 dientes | Dos prisioneros cada una sobre el eje liso, unos 4 N·m | Supuesto por debajo de las tablas usuales | Correcto en cálculo frente a 0,41 N·m |
| Rieles 2020 | 500 mm, ranura de 6 mm | Página de Rat Rig | Correcto; no se cortan |
| Goma de las patas | 20,6 x 20,6 x 7,6 mm, adhesiva | Hoja de 3M y RS | Correcto |
| Vuelco | 8,6 N hacia delante, 10,5 hacia atrás y 16,4 hacia los lados, en la punta del brazo levantado | Calculado con unos 3,8 kg de robot | Aguanta su movimiento con un margen de 2,7. **No aguanta a una persona que tira** |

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

## Qué cambió con esta revisión

- Ya no hay tablero. Los rieles miden 500 mm y cada extremo lleva una tapa impresa con pata y goma.
- Nada se sierra, se lima ni se taladra. Los ejes se compran a su medida y las abrazaderas sujetan sobre el eje liso.
- Dos tornillos más unen el suelo al riel delantero. Sin ellos y con patas más largas, el suelo pasaba de su límite.
- Los precios están en euros. En welectron, amazon.de, mbo Oßwald y Rat Rig, confirma el envío a España. Mira siempre el
  IVA y los gastos de envío en la cesta.
