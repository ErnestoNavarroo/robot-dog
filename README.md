# robot-dog — perro robot cuadrúpedo

**Un perro robot que anda.** Cuadrúpedo de 12 servos, controlado con un mando de PS4 por Bluetooth y construido en **EspaiTec — Universitat Jaume I** (Castelló de la Plana).

> A walking quadruped robot, remote-controlled with a PS4 gamepad over Bluetooth. Built at EspaiTec — Universitat Jaume I (Spain).

![El perro terminado, sobre la mesa del laboratorio](media/images/perro-final.jpg)

## Qué es y qué hace

Es un cuadrúpedo de cuatro patas con tres grados de libertad por pata: 12 servos en total, todos en un mismo bus serie. **Solo anda**: trota, gira y se mantiene de pie; no corre, no salta ni sube escaleras.

El control es en lazo abierto. El firmware resuelve la cinemática inversa de cada pata para el punto donde debe estar el pie y manda los 12 servos en una sola trama, de forma que las patas se mueven coordinadas.

Lo que sí hace:

- Se pone de pie y mantiene una postura estable con las cuatro patas apoyadas.
- Trota hacia delante y hacia atrás, y gira variando el largo del paso de cada lado.
- Se controla con un mando de PS4 por Bluetooth (Bluepad32 también acepta PS5, Xbox y Switch).
- Sube y baja el cuerpo 10 mm con `R1`/`L1`, entre 210 y 260 mm de altura.
- Busca el suelo con las cuatro patas leyendo la carga de los servos y después se nivela.
- Se para solo si se desconecta el mando.
- También acepta órdenes por el monitor serie a 115200 baudios.

## Vídeos

| Vídeo | Duración | Qué se ve |
| --- | --- | --- |
| [Cuadrado de la pata](media/videos/pata-cuadrado.mp4) | 12 s | La pata del banco dibuja un cuadrado interpolando el camino en tramos de 2 mm. |
| [Recta y posiciones definidas](media/videos/pata-recta-y-posiciones.mp4) | 12 s | La pata va a puntos concretos y recorre una línea recta. |
| [Perro, prueba 1](media/videos/perro-2026-11-25-a.mp4) | 7 s | Primeras pruebas con las cuatro patas ya montadas. |
| [Perro, prueba 2](media/videos/perro-2026-11-25-b.mp4) | 4 s | Otra prueba del cuadrúpedo completo. |
| [Perro, prueba final](media/videos/perro-2026-12-02.mp4) | 12 s | Prueba final del perro montado. |

## Hardware

| Pieza | Detalle |
| --- | --- |
| ESP32 DevKit V1 | Controlador. Genera la marcha, la cinemática y el enlace Bluetooth. |
| Placa Feetech FE-URT-1 | Adaptador entre el TTL del ESP32 y el bus de los servos. |
| 12 × Feetech STS3125 | Servos de bus serie a 1 Mbps, tres por pata, con IDs 1 a 12. |
| Fuente de 7,4 V | Alimentación de los servos; con 12 servos hacen falta varios amperios. |
| Mando de PS4 | Control por Bluetooth. |
| Chasis y patas impresos en 3D | Estructura, montajes de servo y eslabones. |

Cableado:

```text
ESP32 GPIO17 (TX2) -> RX del conector TTL de la URT-1
ESP32 GPIO16 (RX2) <- TX del conector TTL de la URT-1
ESP32 GND          -> GND de la URT-1 (masa común con la fuente)
Fuente 7,4 V       -> entrada de alimentación de servos de la URT-1
```

El USB del ESP32 queda libre para el monitor serie y los servos van por `Serial2`, un puerto hardware propio.

> El ESP32 trabaja a 3,3 V. Conviene medir a qué tensión sale el TX de la URT-1: si son 5 V, hay que poner un divisor (1 kΩ en serie y 2 kΩ a GND).

Las patas se numeran vistas desde arriba, con el robot mirando hacia delante:

| Pata | Nombre | Servos |
| --- | --- | --- |
| 1 | DI — delantera izquierda | 1, 2, 3 |
| 2 | DD — delantera derecha | 4, 5, 6 |
| 3 | TI — trasera izquierda | 7, 8, 9 |
| 4 | TD — trasera derecha | 10, 11, 12 |

## La pata: mecanismo de cinco barras

Cada pata tiene tres motores, pero solo dos articulaciones directas:

| Eje | Movimiento |
| --- | --- |
| `ABD` | Abducción: gira la pata entera hacia el lado. |
| `FEM` | Fémur: sube y baja la rodilla. |
| `MAN` | Manivela: no mueve el tobillo directamente, lo hace a través de una biela. |

La tibia no lleva servo propio. Una manivela (`Lm`) y una biela (`Lb`) cierran la cadena y mueven el tobillo; por eso la pata es un mecanismo de cinco barras. Los puntos del mecanismo son:

- `H`: hombro, origen de la pata.
- `M`: eje de la manivela.
- `B`: unión manivela-biela.
- `R`: rodilla.
- `E`: enganche de la biela en la tibia.
- `P`: pie.

Medidas en milímetros, iguales en las cuatro patas:

| Constante | Valor | Qué es |
| --- | --- | --- |
| `Lf` | 120 | Fémur: de `H` a `R`. |
| `Lt` | 240 | Tibia: de `R` a `P`. |
| `Le` | 75 | Tramo de tibia de `R` a `E`. |
| `ALFA` | 21,011° | Ángulo de la tibia entre `RP` y `RE`. |
| `Lm` | 55 | Manivela: de `M` a `B`. |
| `Lb` | 175 | Biela: de `B` a `E`. |
| `S` | 35 | Separación entre `H` y `M`. |
| `D_ABD` | 62,5 | Altura del eje de abducción sobre el fémur, solo en el robot. |

## Cinemática inversa

`calcularIK(x, y, z, th)` resuelve la pata en tres pasos. Los ejes de cada pata son: `x` hacia delante, `y` hacia abajo y `z` hacia fuera del robot, con el origen en el eje del fémur.

1. **Abducción.** Se pasa la `y` al eje de abducción y se gira la pata en el plano lateral:

   ```text
   yA   = y + D_ABD
   thABD = atan2(z, yA)
   h    = sqrt(yA² + z²) − D_ABD
   ```

2. **Fémur.** Con la pata ya en su plano, el triángulo `H-R-P` se resuelve con el teorema del coseno. Si la distancia `dP` no cae entre `|Lf − Lt|` y `Lf + Lt`, el punto es inalcanzable y la función devuelve `false`:

   ```text
   dP    = sqrt(x² + h²)
   thFEM = atan2(h, x) + acos((Lf² + dP² − Lt²) / (2 · Lf · dP))
   ```

3. **Manivela.** Se calcula la rodilla `R`, se gira la tibia `ALFA` para encontrar `E` y se cierra el cuadrilátero `M-B-E`. Si `k` se sale de `[−1, 1]`, el mecanismo no llega:

   ```text
   Rx = Lf · cos(thFEM)     Ry = Lf · sin(thFEM)
   dir = atan2(h − Ry, x − Rx) + ALFA
   Ex = Rx + Le · cos(dir) − S
   Ey = Ry + Le · sin(dir)
   dE = sqrt(Ex² + Ey²)
   k  = (Lm² + dE² − Lb²) / (2 · Lm · dE)
   thMAN = atan2(Ey, Ex) − acos(k)
   ```

Cada ángulo se convierte en pasos del servo con la postura de montaje como referencia:

```text
pos = 2048 + AJUSTE[pata][eje] + SENTIDO[pata][eje] · (θ − θ_montaje) · 4096 / 2π
```

Antes de mover nada se comprueba que el servo no se aleje más de `RECORRIDO` (1024 pasos) de su centro ni se salga de `0…4095`. Si una sola pata falla, no se mueve ninguna: la orden se descarta entera.

## Marcha: el trote

El perro trota, no camina a cuatro tiempos. Las patas van por parejas en diagonal:

| Pata | Desfase |
| --- | --- |
| DI | 0 |
| DD | 0,5 |
| TI | 0,5 |
| TD | 0 |

Cada pata pasa el 70 % del ciclo apoyada (`apoyo = 0,7`) y el 30 % en el aire. En el apoyo el pie va de delante hacia atrás en línea recta; en el vuelo vuelve de atrás hacia delante con una curva de Bézier cúbica que lo levanta y lo baja suavemente.

Valores de partida en `4_final.ino`:

| Parámetro | Valor | Significado |
| --- | --- | --- |
| `largo` | 40 mm | Avance del pie en cada paso. |
| `alto` | 20 mm | Altura del pie durante el vuelo. |
| `periodo` | 1000 ms | Duración de un ciclo completo. |
| `CADA_MS` | 20 ms | Cada cuánto se recalcula la postura. |
| `SUAVE` | 2 mm | Cambio máximo del paso cada 20 ms (arranque sin tirones). |
| `suelo` | 210…260 mm | Altura del cuerpo. |

Para girar, el mando pide pasos distintos a cada lado: las patas de un lado avanzan más que las del otro y el robot rota. El objetivo cambia poco a poco (`SUAVE`), no de golpe.

Los 12 servos se escriben con un único `SyncWritePosEx`, así que las patas empiezan y acaban el movimiento a la vez en lugar de perseguirse.

## El mando

El enlace es Bluetooth con Bluepad32. La primera vez se empareja manteniendo `Share + PS` hasta que la luz del mando parpadee rápido; después basta con pulsar `PS`.

| Control | Acción |
| --- | --- |
| `cuadrado` + stick | Mantener `cuadrado` y mover un stick: trota. Al soltar, se queda de pie. |
| Stick izquierdo, arriba/abajo | Adelante o atrás. Cuanto más se inclina, más largo es el paso. |
| Stick derecho, izquierda/derecha | Girar. |
| `triángulo` | Ponerse de pie. |
| `cruz` | Parar. |
| `R1` / `L1` | Subir o bajar el cuerpo 10 mm. |
| `L2` | Bajar las cuatro patas hasta tocar el suelo y nivelarse. |

La luz del mando indica el estado: **azul** quieto, **naranja** trotando y **morado** buscando el suelo. Si el mando se desconecta mientras anda, el perro se para.

También se puede controlar por el monitor serie, con la línea terminada en «Nueva línea»:

| Orden | Efecto |
| --- | --- |
| `x y z` | Las cuatro patas a ese punto, en mm y cada una desde su cadera. |
| `n x y z` | Solo la pata `n` (1 DI, 2 DD, 3 TI, 4 TD). Ejemplo: `2 80 250 0`. |
| `r` | De pie. |
| `m` | Postura de montaje: cada servo en `2048 + AJUSTE`. |
| `p` | Leer las posiciones de los 12 servos. |
| `s 250` | Cambiar la altura del suelo (y del cuerpo). |
| `t` / `q` | Trotar / parar. |
| `l 60` | Largo del paso. |
| `h 20` | Altura del vuelo. |
| `c 1000` | Duración del ciclo en ms. |
| `k` | Leer la carga de los servos. |
| `b` | Bajar las patas hasta tocar el suelo. |

## Búsqueda del suelo

Con `L2` (o `b` por serie) el perro baja las cuatro patas de 1 mm en 1 mm. Antes guarda la carga inicial de cada servo; cuando la carga de una pata cambia más de `UMBRAL` (150), esa pata ha tocado. Al terminar, el suelo es la media de las cuatro alturas y cada pata guarda su desviación en `dy[]`, de modo que el robot queda nivelado aunque la superficie no lo esté.

## Estructura del repositorio

```text
robot-dog/
├── firmware/
│   ├── banco_pata/banco_pata.ino        versión de banco: pata + trayectorias (el antiguo main.ino)
│   ├── pata_dia1/pata_dia1.ino          día 1: cinemática inversa y consola serie
│   ├── pata_dia2/pata_dia2.ino          día 2: rectas, cuadrado e ida y vuelta
│   ├── pata_dia3/pata_dia3.ino          día 3: primer paso, cargas y búsqueda de suelo
│   └── perro_dia4/
│       ├── 1_base/1_base.ino            las cuatro patas se ponen de pie
│       ├── 1_base_boceto/…              borrador intermedio de 1_base
│       ├── 2_trote/2_trote.ino          añade el ciclo de trote
│       ├── 3_mando/3_mando.ino          añade el mando Bluetooth
│       └── 4_final/4_final.ino          versión final: trote + mando + nivelado
├── media/
│   ├── images/                          fotos del banco, del perro y del primer chasis
│   └── videos/                          grabaciones de las pruebas
├── docs/                                material del curso y guía del CP210x
└── README.md
```

Cada carpeta de `firmware/` es un sketch de Arduino: el nombre de la carpeta coincide con el del `.ino`, así que se puede abrir directamente. La versión que se carga en el perro es **`firmware/perro_dia4/4_final/4_final.ino`**.

## Cómo compilar y cargar

1. Instalar el paquete de placas **esp32_bluepad32** en el IDE de Arduino y seleccionar la placa **DOIT ESP32 DEVKIT V1**.
2. Instalar las librerías **SCServo** (clase `SMS_STS`) y **Bluepad32**.
3. Abrir la carpeta del sketch, elegir el puerto y cargar a 115200 baudios.
4. Si el puerto no aparece, instalar el driver del chip CP210x; está explicado en [`docs/guia-arduino-ide-cp210x.pdf`](docs/guia-arduino-ide-cp210x.pdf).

Al encender, es recomendable tener el robot sujeto o apoyado sobre una caja: en `setup()` pone las patas en la postura de pie y arranca el Bluetooth. Después conviene comprobar la postura de montaje con `m` y llevar una pata a un punto conocido antes de trotar.

## Calibración

La geometría es común a las cuatro patas, pero cada servo tiene su montaje. `AJUSTE[pata][eje]` son los pasos que se aparta cada servo de 2048 en la postura de montaje:

| Pata | ABD | FEM | MAN |
| --- | --- | --- | --- |
| DI | 0 | −20 | 50 |
| DD | 0 | −80 | 0 |
| TI | 0 | −100 | 70 |
| TD | 0 | 0 | 0 |

`SENTIDO[pata][eje]` corrige el sentido de giro. En el código actual las cuatro patas usan `{1, −1, 1}`; el propio firmware avisa de que hay que comprobar cada pata con `m` y con un punto conocido, porque las patas derechas son el espejo de las izquierdas.

`UMBRAL = 150` es el cambio de carga que se considera «tocar el suelo». También hay que medirlo en la unidad concreta.

## Cómo se hizo

| Día | Qué se añadió | Código |
| --- | --- | --- |
| 1 | La pata de cinco barras, la cinemática inversa y una consola serie para llevar el pie a un punto. | `firmware/pata_dia1` |
| 2 | Trayectorias: línea recta, cuadrado de 130 mm e ida y vuelta, interpolando el camino en pasos de 2 mm cada 40 ms. | `firmware/pata_dia2`, `firmware/banco_pata` |
| 3 | El primer paso: ciclo de apoyo y vuelo con Bézier, lectura de carga de los servos y bajada hasta tocar el suelo con una pata. | `firmware/pata_dia3` |
| 4 | Las cuatro patas, la postura de pie, el trote, el mando Bluetooth y el nivelado final. | `firmware/perro_dia4` |

El `4_final.ino` es la evolución de `3_mando.ino`: baja el centro de gravedad (`suelo` de 220 a 210, `centroX` de 80 a 50), acorta el paso (de 80 a 40 mm), lo hace más rápido (ciclo de 2000 a 1000 ms) y añade la búsqueda de suelo con las cuatro patas.

## Fotos

| Foto | Qué muestra |
| --- | --- |
| [`pata-banco.jpg`](media/images/pata-banco.jpg) | La pata en el banco de pruebas, sobre el soporte naranja, con la proyección de clase sobre interpolación de trayectorias al fondo. |
| [`perro-final.jpg`](media/images/perro-final.jpg) | El cuadrúpedo completo sobre la mesa: patas grises, montajes naranjas y el chasis negro con el cableado. |
| [`prototipo-chasis.jpg`](media/images/prototipo-chasis.jpg) | Versión temprana del chasis, con montajes hexagonales y apoyos esféricos, antes de montar las patas de cinco barras. |

## Limitaciones y siguientes pasos

- **Solo anda.** No hay trote rápido, galope ni salto; tampoco hay sensores de distancia ni IMU, así que no corrige pendientes ni detecta obstáculos.
- El control es en lazo abierto: se ordena una postura y se supone que el servo llega. La única realimentación es la lectura de posición y de carga del propio servo.
- La calibración (`AJUSTE`, `SENTIDO`, `UMBRAL`) es de esta unidad; otra copia del robot necesitará sus propios valores.
- Siguientes pasos razonables: cerrar el lazo con una IMU, adaptar la marcha al terreno, suavizar el apoyo y reducir el consumo de los 12 servos.

## Créditos

Hecho por **Ernesto Navarro** en **EspaiTec — Universitat Jaume I** durante las prácticas de **COORYC**. El material docente del curso está en [`docs/`](docs/) y pertenece a sus autores.
