// =====================================================================
//  El perro con mando · Código final del día 4 · COORYC Robotics
//  Es cuadrupedo_dia4 con un mando de PS4 (o PS5, Xbox, Switch) por Bluetooth.
//  ESP32 DevKit V1 -> FE-URT-1 (lado TTL) -> 12 servos STS3125 en un bus
//  Librerías: SCServo (clase SMS_STS) y Bluepad32
//  Placa: en el IDE, la «DOIT ESP32 DEVKIT V1» del paquete esp32_bluepad32
//
//  Mando:
//    cuadrado     MANTENERLO y mover un stick: trota. Al soltar, de pie.
//    stick izq.   arriba/abajo: adelante o atrás (cuanto más, más largo)
//    stick dcho.  izquierda/derecha: girar
//    triángulo    de pie            cruz       quieto
//    R1 / L1      subir / bajar el cuerpo 10 mm (de 220 a 260)
//    L2           tocar el suelo con las cuatro patas y nivelarse
//  Luz del mando: azul quieto, naranja trotando, morado buscando el suelo.
//  Si el mando se desconecta andando, el perro se para.
//  Emparejar la primera vez: Share + PS hasta que la luz parpadee rápido.
//
//  También por el monitor serie a 115200 baudios con «Nueva línea»:
//    x y z        las cuatro patas a ese punto (mm, cada una desde su cadera)
//    n x y z      solo la pata n: 1 DI, 2 DD, 3 TI, 4 TD (2 80 250 0)
//    r m p        de pie, montaje (2048 + AJUSTE en cada servo), leer posiciones
//    s 250        altura: el suelo pasa a y = 250 y el cuerpo baja
//    t q          trotar / quieto
//    l h c        largo, alto y ciclo (ms) del paso (l 60, c 3000)
//    k b          leer cargas / bajar las patas hasta tocar el suelo
// =====================================================================
#include <SCServo.h>
#include <Bluepad32.h>

// ---------------------------------------------------------------------
// Sección 1 · Conexión: un ESP32, una URT-1 y los 12 servos en el mismo bus
//   ESP32 GPIO17 (TX2) ->  RX del conector TTL de la URT-1
//   ESP32 GPIO16 (RX2) <-  TX del conector TTL de la URT-1
//   ESP32 GND          ->  GND de la URT-1 (masa común con la fuente)
//   Fuente 7,4 V       ->  alimentación de servos (12 servos: varios amperios)
// Patas, vistas desde arriba con el robot mirando hacia delante:
//   1 DI (delantera izquierda)   2 DD (delantera derecha)
//   3 TI (trasera izquierda)     4 TD (trasera derecha)
// Cada pata tiene su abducción, fémur y manivela: IDs 1-3, 4-6, 7-9, 10-12.
// ---------------------------------------------------------------------
const int  PIN_RX = 16;
const int  PIN_TX = 17;
const long BAUD_SERVOS = 1000000;
SMS_STS servos;

const int ABD = 0, FEM = 1, MAN = 2;      // articulación (columna)
const int DI = 0, DD = 1, TI = 2, TD = 3;  // pata (fila)
const char *NOMBRE[4] = {"DI", "DD", "TI", "TD"};
uint8_t ID[4][3] = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}, {10, 11, 12}};

// ---------------------------------------------------------------------
// Sección 2 · Geometría (igual en las cuatro patas) y calibración
// (una fila por pata). Ejes de cada pata: x hacia delante, y hacia
// abajo, z hacia fuera del robot. El origen es el eje del fémur.
// ---------------------------------------------------------------------
const float Lf   = 120;
const float Lt   = 240;
const float Le   = 75;
const float ALFA = 21.011 * DEG_TO_RAD;
const float Lm   = 55;
const float Lb   = 175;
const float S    = 35;
const float D_ABD = 62.5;  // el eje de abducción está 62,5 mm por encima del fémur

const float TH_MONTAJE[3] = {0, 90, 0};  // grados en la postura de montaje
// Las patas derechas son el espejo de las izquierdas: sus servos giran
// al revés. COMPROBAR cada pata con m y con un punto conocido.
const int SENTIDO[4][3] = {{ 1, -1,  1},   // DI
                           {1,  -1,  1},   // DD
                           { 1, -1,  1},   // TI
                           { 1, -1,  1}};  // TD
// AJUSTE: pasos que se aparta cada servo de 2048 en la postura de montaje
// (la orden t de montaje_perro los calcula).
const int AJUSTE[4][3]  = {{0, -20, 50},     // DI
                           {0, -80, 0},       // DD
                           {0, -100, 70},    // TI
                           {0, 0, 0}};       // TD
const int RECORRIDO = 1024;  // topes: pasos a cada lado de la postura de montaje

const int   VELOCIDAD = 1500;  // pasos/s
const int   ACEL      = 50;
const float PASOS_POR_RAD = 4096 / (2 * PI);
const float PASO_MM  = 2;      // movimientos de postura: 2 mm...
const int   PAUSA_MS = 40;     // ...cada 40 ms, unos 50 mm/s

float thRef[3];        // TH_MONTAJE en radianes
bool informar = true;  // false: no se escribe nada al mover
float pie[4][3];       // dónde está cada pie ahora

// ---------------------------------------------------------------------
// Sección 3 · Cinemática inversa (la de la pata del banco, con un cambio:
// en el robot el eje de abducción está D_ABD por encima del fémur)
// ---------------------------------------------------------------------
bool calcularIK(float x, float y, float z, float th[3]) {
  float yA = y + D_ABD;            // y medida desde el eje de abducción
  th[ABD] = atan2(z, yA);
  float h = sqrt(yA * yA + z * z) - D_ABD;  // del fémur al pie, en su plano

  float dP = sqrt(x * x + h * h);
  if (dP > Lf + Lt || dP < fabs(Lf - Lt)) return false;
  th[FEM] = atan2(h, x) + acos((Lf * Lf + dP * dP - Lt * Lt) / (2 * Lf * dP));

  float Rx = Lf * cos(th[FEM]), Ry = Lf * sin(th[FEM]);
  float dir = atan2(h - Ry, x - Rx) + ALFA;
  float Ex = Rx + Le * cos(dir) - S, Ey = Ry + Le * sin(dir);
  float dE = sqrt(Ex * Ex + Ey * Ey);
  float k  = (Lm * Lm + dE * dE - Lb * Lb) / (2 * Lm * dE);
  if (k < -1 || k > 1) return false;
  th[MAN] = atan2(Ey, Ex) - acos(k);
  return true;
}

// ---------------------------------------------------------------------
// Sección 4 · Mover las cuatro patas
// ---------------------------------------------------------------------
// Pasos de los tres servos de la pata p, sin mover nada
bool pasosPata(int p, float x, float y, float z, s16 pos[3]) {
  float th[3];
  if (!calcularIK(x, y, z, th)) {
    Serial.printf("Pata %s: fuera de alcance\n", NOMBRE[p]);
    return false;
  }
  for (int i = 0; i < 3; i++) {
    int centro = 2048 + AJUSTE[p][i];  // este servo en la postura de montaje
    pos[i] = centro + SENTIDO[p][i] * (th[i] - thRef[i]) * PASOS_POR_RAD;
    if (abs(pos[i] - centro) > RECORRIDO || pos[i] < 0 || pos[i] > 4095) {
      Serial.printf("Pata %s: tope en el servo %d\n", NOMBRE[p], ID[p][i]);
      return false;
    }
  }
  return true;
}

// Los 12 servos en una sola trama
void enviarServos(s16 pos[4][3]) {
  u8  ids[12];
  s16 p12[12];
  u16 vel[12];
  u8  acc[12];
  for (int p = 0; p < 4; p++) {
    for (int i = 0; i < 3; i++) {
      int k = p * 3 + i;  // 0..11
      ids[k] = ID[p][i];
      p12[k] = pos[p][i];
      vel[k] = VELOCIDAD;
      acc[k] = ACEL;
    }
  }
  servos.SyncWritePosEx(ids, 12, p12, vel, acc);
}

// Las cuatro patas a la vez. Si una no llega, no se mueve ninguna.
bool moverTodas(float obj[4][3]) {
  s16 pos[4][3];
  for (int p = 0; p < 4; p++) {
    if (!pasosPata(p, obj[p][0], obj[p][1], obj[p][2], pos[p])) return false;
  }
  enviarServos(pos);
  memcpy(pie, obj, sizeof(pie));  // recordar dónde están
  return true;
}

// Ir despacio, en línea recta, de donde están los pies a obj
bool irA(float obj[4][3]) {
  float desde[4][3];
  memcpy(desde, pie, sizeof(desde));
  float mayor = 0;  // el pie que más se mueve marca los pasos
  for (int p = 0; p < 4; p++) {
    for (int i = 0; i < 3; i++) mayor = max(mayor, fabs(obj[p][i] - desde[p][i]));
  }
  int pasos = max(1, (int)ceil(mayor / PASO_MM));
  for (int k = 1; k <= pasos; k++) {
    float t = (float)k / pasos;
    float punto[4][3];
    for (int p = 0; p < 4; p++) {
      for (int i = 0; i < 3; i++) punto[p][i] = desde[p][i] + t * (obj[p][i] - desde[p][i]);
    }
    if (!moverTodas(punto)) return false;
    delay(PAUSA_MS);
  }
  return true;
}

// ---------------------------------------------------------------------
// Sección 5 · Posturas
// ---------------------------------------------------------------------
float suelo   = 210;  // y del suelo: cuanto mayor, más alto está el cuerpo
                      // (210: lo más bajo con centroX 50; más abajo, el fémur
                      //  pasa de su tope al dar pasos de 80 mm girando)
float centroX = 50;   // x de los pies de pie (y centro del paso)
float dy[4] = {0, 0, 0, 0};  // diferencia de suelo de cada pata (práctica 7)

void dePie() {
  float obj[4][3];
  for (int p = 0; p < 4; p++) {
    obj[p][0] = centroX;
    obj[p][1] = suelo + dy[p];
    obj[p][2] = 0;
  }
  Serial.printf("De pie a y = %.0f\n", suelo);
  irA(obj);
}

void modoMontaje() {
  s16 centro[4][3];
  for (int p = 0; p < 4; p++) {
    for (int i = 0; i < 3; i++) centro[p][i] = 2048 + AJUSTE[p][i];
  }
  enviarServos(centro);
  Serial.println("Los 12 servos en la postura de montaje");
}

void leerPosiciones() {
  for (int p = 0; p < 4; p++) {
    Serial.printf("  %s:", NOMBRE[p]);
    for (int i = 0; i < 3; i++) {
      Serial.printf("  %d=%d", ID[p][i], servos.ReadPos(ID[p][i]));  // -1: no responde
    }
    Serial.println();
  }
}

// ---------------------------------------------------------------------
// Sección 6 · El paso (lo mismo que la pata del banco)
// ---------------------------------------------------------------------
float largo   = 40;         // mm que avanza el pie en cada paso
float alto    = 20;         // mm que sube el pie en el vuelo
float periodo = 1000;       // ms que dura un paso completo
const float apoyo = 0.7;    // más de la mitad del ciclo con el pie en el suelo
const int   CADA_MS = 20;

const int QUIETO = 0, ANDANDO = 1, BAJANDO = 2;
int estado = QUIETO;
unsigned long tInicio   = 0;
unsigned long tAnterior = 0;

float mezcla(float a, float b, float t) {
  return a + t * (b - a);
}

float bezier(float p0, float p1, float p2, float p3, float t) {
  float a = mezcla(p0, p1, t);
  float b = mezcla(p1, p2, t);
  float c = mezcla(p2, p3, t);
  float d = mezcla(a, b, t);
  float e = mezcla(b, c, t);
  return mezcla(d, e, t);
}

// l: largo del paso de esta pata (negativo: hacia atrás)
void puntoDelPaso(float fase, float l, float &x, float &y) {
  float atras   = centroX - l / 2;
  float delante = centroX + l / 2;
  if (fase < apoyo) {
    float s = fase / apoyo;
    x = mezcla(delante, atras, s);
    y = suelo;
  } else {
    float s = (fase - apoyo) / (1 - apoyo);
    float yC = suelo - alto * 4 / 3;
    x = bezier(atras, atras, delante, delante, s);
    y = bezier(suelo, yC, yC, suelo, s);
  }
}

// ---------------------------------------------------------------------
// Sección 7 · Trotar: las patas en diagonal van juntas
// DI y TD empiezan el ciclo; DD y TI van medio ciclo por detrás.
// ---------------------------------------------------------------------
const float DESFASE[4] = {0, 0.5, 0.5, 0};  // DI, DD, TI, TD

// Largo del paso de cada lado: iguales, recto; distintos, gira.
// El mando cambia el objetivo y el paso lo alcanza poco a poco.
float pasoIzq = 80, pasoDer = 80;      // los que se usan ahora
float objIzq  = 80, objDer  = 80;      // a los que se quiere llegar
const float SUAVE = 2;                 // mm de cambio cada 20 ms

void parar() {
  estado = QUIETO;
  informar = true;
  Serial.println("Quieto");
  luz();
}

// Dónde va cada pie en este momento del ciclo
void puntosTrote(float fase, float obj[4][3]) {
  for (int p = 0; p < 4; p++) {
    float f = fase + DESFASE[p];
    if (f >= 1) f -= 1;  // vuelve a empezar
    bool izquierda = (p == DI || p == TI);
    puntoDelPaso(f, izquierda ? pasoIzq : pasoDer, obj[p][0], obj[p][1]);
    obj[p][1] += dy[p];
    obj[p][2] = 0;
  }
}

void empezarTrote() {
  pasoIzq = objIzq;  // empieza ya con el largo que se pide
  pasoDer = objDer;
  float obj[4][3];
  puntosTrote(0, obj);  // el primer punto de cada pata
  if (!irA(obj)) return;
  Serial.println("Trotando. Escribe q para parar");
  informar = false;
  tInicio = millis();
  estado = ANDANDO;
}

void actualizarPaso() {
  unsigned long ahora = millis();
  if (ahora - tAnterior < CADA_MS) return;  // aún no toca
  tAnterior = ahora;

  pasoIzq += constrain(objIzq - pasoIzq, -SUAVE, SUAVE);  // sin saltos
  pasoDer += constrain(objDer - pasoDer, -SUAVE, SUAVE);

  float fase = ((ahora - tInicio) % (unsigned long)periodo) / periodo;
  float obj[4][3];
  puntosTrote(fase, obj);
  if (!moverTodas(obj)) parar();
}

// ---------------------------------------------------------------------
// Sección 8 · Tocar el suelo con las cuatro patas
// Cada pata baja hasta que su carga cambia; después el robot se nivela.
// ---------------------------------------------------------------------
const int   UMBRAL   = 150;  // MEDIRLO, como en la pata del banco
const float BAJA_MM  = 1;
const float Y_MAXIMA = 340;
int  cargaInicial[4][3];
bool tocado[4];

void leerCargas() {
  for (int p = 0; p < 4; p++) {
    Serial.printf("  %s:", NOMBRE[p]);
    for (int i = 0; i < 3; i++) Serial.printf("  %d", servos.ReadLoad(ID[p][i]));
    Serial.println();
  }
}

void empezarBajar() {
  for (int p = 0; p < 4; p++) {
    tocado[p] = false;
    for (int i = 0; i < 3; i++) cargaInicial[p][i] = servos.ReadLoad(ID[p][i]);
  }
  Serial.println("Bajando las cuatro patas");
  informar = false;
  estado = BAJANDO;
}

// El suelo es la media; cada pata guarda lo que se separa de ella
void nivelar() {
  float media = (pie[0][1] + pie[1][1] + pie[2][1] + pie[3][1]) / 4;
  suelo = media;
  for (int p = 0; p < 4; p++) dy[p] = pie[p][1] - media;
  Serial.printf("Suelo %.0f. DI %+.0f, DD %+.0f, TI %+.0f, TD %+.0f\n",
                suelo, dy[DI], dy[DD], dy[TI], dy[TD]);
  parar();
}

void actualizarBajar() {
  unsigned long ahora = millis();
  if (ahora - tAnterior < CADA_MS) return;
  tAnterior = ahora;

  float obj[4][3];
  memcpy(obj, pie, sizeof(obj));
  int bajando = 0;
  for (int p = 0; p < 4; p++) {
    if (tocado[p]) continue;
    for (int i = FEM; i <= MAN; i++) {
      if (abs(servos.ReadLoad(ID[p][i]) - cargaInicial[p][i]) > UMBRAL) {
        tocado[p] = true;
        Serial.printf("%s toca en y = %.0f\n", NOMBRE[p], pie[p][1]);
        break;
      }
    }
    if (tocado[p]) continue;
    if (pie[p][1] + BAJA_MM > Y_MAXIMA) {
      Serial.printf("%s no encuentra el suelo\n", NOMBRE[p]);
      parar();
      return;
    }
    obj[p][1] += BAJA_MM;  // esta pata baja 1 mm más
    bajando++;
  }
  if (bajando == 0) {
    nivelar();  // las cuatro han tocado
    return;
  }
  if (!moverTodas(obj)) parar();
}

// ---------------------------------------------------------------------
// Sección 9 · Leer órdenes
// ---------------------------------------------------------------------
void cambiar(char letra, float valor) {
  if (letra == 's') {
    suelo = valor;
    dePie();
  } else if (letra == 'l' || letra == 'h' || letra == 'c') {
    if (letra == 'l') largo = objIzq = objDer = pasoIzq = pasoDer = valor;
    if (letra == 'h') alto = valor;
    if (letra == 'c') periodo = valor;
    Serial.printf("Paso: largo %.0f, alto %.0f, ciclo %.0f ms\n", largo, alto, periodo);
  } else {
    Serial.println("Orden desconocida");
  }
}

void leerOrden() {
  if (!Serial.available()) return;
  String linea = Serial.readStringUntil('\n');
  linea.trim();
  if (linea.length() == 0) return;

  char letra = linea[0];
  if (estado != QUIETO && letra != 'q') {
    Serial.println("Primero q para parar");
    return;
  }
  if (isAlpha(letra)) {
    float valor = linea.substring(1).toFloat();
    if      (letra == 'r') dePie();
    else if (letra == 'm') modoMontaje();
    else if (letra == 'p') leerPosiciones();
    else if (letra == 't') empezarTrote();
    else if (letra == 'q') parar();
    else if (letra == 'k') leerCargas();
    else if (letra == 'b') empezarBajar();
    else if (valor > 0)    cambiar(letra, valor);
    else Serial.println("Orden desconocida");
    return;
  }

  float a, b, c, d;
  int n = sscanf(linea.c_str(), "%f %f %f %f", &a, &b, &c, &d);
  float obj[4][3];
  memcpy(obj, pie, sizeof(obj));
  if (n == 3) {
    for (int p = 0; p < 4; p++) {
      obj[p][0] = a;  obj[p][1] = b;  obj[p][2] = c;
    }
    Serial.printf("Las cuatro a (%.0f, %.0f, %.0f)\n", a, b, c);
    irA(obj);
  } else if (n == 4 && a >= 1 && a <= 4) {
    int p = (int)a - 1;
    obj[p][0] = b;  obj[p][1] = c;  obj[p][2] = d;
    Serial.printf("Pata %s a (%.0f, %.0f, %.0f)\n", NOMBRE[p], b, c, d);
    irA(obj);
  } else {
    Serial.println("Escribe x y z, o n x y z (n de 1 a 4)");
  }
}

// ---------------------------------------------------------------------
// Sección 10 · El mando (Bluepad32)
// Emparejar la primera vez: mantener Share + PS hasta que la luz parpadee
// rápido. Después basta con pulsar PS. Al conectar, la luz se pone azul.
// Con Bluepad32 vale también un mando de PS5, Xbox o Switch: los botones
// se llaman por su sitio (abajo = cruz, derecha = círculo...).
// ---------------------------------------------------------------------
const int   ZONA_MUERTA   = 60;   // de 512: con el stick suelto no se mueve
const float LARGO_MAX     = 60;   // mm, stick izquierdo a tope
const float GIRO_MAX      = 25;   // mm de diferencia por lado, stick derecho a tope
const float PASO_LADO_MAX = 80;   // ningún lado da pasos más largos (topes)
const float SUELO_MIN = 210, SUELO_MAX = 260;  // 210: lo más bajo que cabe al girar
const int   SIGNO_Y = 1;          // si el stick izquierdo va al revés: -1

ControllerPtr mando = nullptr;    // el mando conectado (o ninguno)

const int CRUZ = 0, TRIANGULO = 1, R1 = 2, L1 = 3, L2 = 4;
bool antes[5];                    // botones en la lectura anterior

// Bluepad32 llama a estas dos al conectar y desconectar un mando
void alConectar(ControllerPtr c) {
  if (mando != nullptr) return;   // ya hay uno: solo se usa el primero
  mando = c;
  Serial.printf("Mando conectado: %s\n", c->getModelName().c_str());
  luz();
}

void alDesconectar(ControllerPtr c) {
  if (c != mando) return;
  mando = nullptr;
  Serial.println("Mando desconectado");
  if (estado != QUIETO) parar();  // sin mando, nadie lo controla
}

// true solo en el momento de pulsar, no mientras se mantiene
bool pulsado(int k, bool ahora) {
  bool flanco = ahora && !antes[k];
  antes[k] = ahora;
  return flanco;
}

// Stick de -512..511 a -1..1, con zona muerta en el centro
float stick(int v) {
  if (abs(v) < ZONA_MUERTA) return 0;
  return constrain(v / 511.0, -1, 1);
}

void luz() {
  if (mando == nullptr) return;
  if (estado == ANDANDO)      mando->setColorLED(255, 100, 0);
  else if (estado == BAJANDO) mando->setColorLED(150, 0, 255);
  else                        mando->setColorLED(0, 0, 255);
}

void leerMando() {
  BP32.update();                  // recibe lo nuevo y avisa si conecta alguno
  if (mando == nullptr || !mando->isConnected()) return;

  static unsigned long tMando = 0;
  if (millis() - tMando < CADA_MS) return;
  tMando = millis();

  // Primero se leen todos los botones, después se actúa
  bool cruz = pulsado(CRUZ, mando->a());       // abajo
  bool tri  = pulsado(TRIANGULO, mando->y());  // arriba
  bool sube = pulsado(R1, mando->r1());
  bool baja = pulsado(L1, mando->l1());
  bool tocar = pulsado(L2, mando->l2());
  bool cuadrado = mando->x();                  // izquierda: mientras esté pulsado

  // Sticks: adelante/atrás y girar. En Bluepad32 el stick hacia arriba
  // da números negativos: por eso el menos. Girar a la derecha = pasos
  // más largos con las patas de la izquierda.
  float v = -SIGNO_Y * stick(mando->axisY()) * LARGO_MAX;
  float w = stick(mando->axisRX()) * GIRO_MAX;
  objIzq = constrain(v + w, -PASO_LADO_MAX, PASO_LADO_MAX);
  objDer = constrain(v - w, -PASO_LADO_MAX, PASO_LADO_MAX);

  if (cruz) {
    parar();
    luz();
    return;
  }
  if (estado == BAJANDO) return;  // tocando el suelo, solo vale la cruz

  // Trotar: con el cuadrado pulsado y algún stick movido. Si se suelta
  // cualquiera de los dos, se para y se queda de pie.
  bool trotar = cuadrado && (v != 0 || w != 0);
  if (trotar && estado == QUIETO) {
    empezarTrote();
    luz();
  } else if (!trotar && estado == ANDANDO) {
    parar();
    dePie();
    luz();
  }

  if (estado == QUIETO) {
    if (tri) dePie();
    if (tocar) {  // práctica 7: buscar el suelo
      empezarBajar();
      luz();
    }
    if (sube || baja) {  // la altura, solo quieto
      suelo = constrain(suelo + (sube ? 10 : -10), SUELO_MIN, SUELO_MAX);
      dePie();
    }
  }
}

void empezarMando() {
  BP32.setup(&alConectar, &alDesconectar);
  //BP32.enableVirtualDevice(false);  // el panel táctil no hace de ratón
  const uint8_t *mac = BP32.localBdAddress();
  Serial.printf("Bluetooth del perro: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.println("Mando: Share + PS la primera vez; después, solo PS");
}

// ---------------------------------------------------------------------
// setup: encender con el robot sujeto o apoyado sobre una caja
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(BAUD_SERVOS, SERIAL_8N1, PIN_RX, PIN_TX);
  servos.pSerial = &Serial2;
  for (int i = 0; i < 3; i++) thRef[i] = TH_MONTAJE[i] * DEG_TO_RAD;

  for (int p = 0; p < 4; p++) {  // primera postura: de pie, directamente
    pie[p][0] = centroX;  pie[p][1] = suelo;  pie[p][2] = 0;
  }
  delay(500);
  Serial.println("Listo. Ordenes: x y z, n x y z, r m p, s");
  Serial.println("  t q: trotar, quieto. l h c: el paso");
  Serial.println("  k b: tocar el suelo");
  moverTodas(pie);
  empezarMando();
}

// ---------------------------------------------------------------------
// loop: nunca se para
// ---------------------------------------------------------------------
void loop() {
  leerOrden();
  leerMando();
  if (estado == ANDANDO) actualizarPaso();
  if (estado == BAJANDO) actualizarBajar();
}
