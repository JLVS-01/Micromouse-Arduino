#include "Traccion.h"
#include "Sensores.h"
#include <math.h>

// ==========================================
// DEFINICIÓN DE PINES (AJUSTA SI USAS OTROS)
// ==========================================
const int PIN_PWMA = 32;
const int PIN_AIN1 = 25;
const int PIN_AIN2 = 26;

const int PIN_PWMB = 13;
const int PIN_BIN1 = 27;
const int PIN_BIN2 = 14;

const int PIN_ENC_IZQ_A = 34;
const int PIN_ENC_IZQ_B = 35;
const int PIN_ENC_DER_A = 19;
const int PIN_ENC_DER_B = 23;

// ==========================================
// CONSTANTES FÍSICAS Y DE RAMPA PWM
// ==========================================
const float DIAMETRO_RUEDA_MM     = 45.0f;
const float DISTANCIA_RUEDAS_MM   = 91.0f;
const float PULSOS_POR_REVOLUCION = 1400.0f; // PPR del eje de salida (verificar con prueba de 10 revoluciones)

const float offsetDistancia = -7.0;
const float offsetAngulo = -7.0;

// ==========================================
// CORRECCIÓN LATERAL Y LONGITUDINAL CON TOF
// ==========================================
// Distancia a la pared cuando el robot está centrado en una casilla
// de 150 mm. Solo se usa como referencia cuando hay una única pared.
static const uint16_t DISTANCIA_PARED_OBJETIVO_MM = 39;
// Disparo de la corrección: si algún sensor baja de 25 mm el robot
// está demasiado cerca de la pared y hay que recentrarlo.
static const uint16_t UMBRAL_PARED_CERCA_MM = 25;
// Margen para dar por centrado (diferencia entre laterales o respecto
// al objetivo con una sola pared).
static const uint16_t MARGEN_CENTRADO_MM = 3;
// Por encima de este valor se considera que no hay pared lateral.
static const uint16_t UMBRAL_PARED_LATERAL_MM = 100;
// Ganancia de la corrección: PWM por mm de error.
static const float KP_CORRECCION_LATERAL = 0.5f;
// Límite de PWM que puede aportar la corrección lateral.
static const int SESGO_LATERAL_MAX = 20;
// Intervalo mínimo entre actualizaciones del sesgo.
static const unsigned long INTERVALO_CORRECCION_MS = 50;
// PWM mínimo que se deja a la rueda más lenta al aplicar correcciones.
static const int MIN_PWM_RUEDA_CORRIGIENDO = 15;

// --- Centrado longitudinal con el ToF frontal ---
// Velocidad lenta para los ajustes finos.
static const int VEL_AJUSTE_FRONTAL = 35;
// Límite de pasos y tiempo por paso del ajuste longitudinal.
static const int MAX_PASOS_AJUSTE_FRONTAL = 8;
static const unsigned long TIMEOUT_AJUSTE_FRONTAL_MS = 800;
// Diferencia máxima entre dos lecturas seguidas del frontal para
// considerar que la pared detectada es estable.
static const uint16_t ESTABILIDAD_FRONTAL_MM = 6;

// --- Pre-giro para recentrar antes de avanzar una casilla ---
// Giro fino máximo (protege de lecturas absurdas).
static const float ANGULO_PRE_GIRO_MAX_DEG = 10.0f;
// Ángulo mínimo para no intentar un giro imperceptible.
static const float MIN_ANGULO_GIRO_FINO_DEG = 0.3f;
// Compensación de holgura/fricción de los giros finos, en grados.
// Si el robot gira de menos, súbela; si gira de más, bájala (o ponla
// negativa). A 0 se usa el ángulo geométrico puro.
static const float COMPENSACION_GIRO_FINO_DEG = 0.0f;
// Velocidad de los giros finos (la misma que usa avanzar()).
static const int VEL_GIRO_FINO = 50;

// Distancia mínima al frente para permitir un avance autónomo: si el
// ToF frontal ve una pared más cerca, el robot no avanza (evita chocar
// con paredes que el mapa aún no conoce).
static const uint16_t UMBRAL_SEGURIDAD_FRENTE_MM = 55;


const int PASO_RAMPA_PWM = 6;
const unsigned long INTERVALO_RAMPA_MS = 10;

// Seguridad de movimientos: si no hay progreso durante este tiempo,
// o se supera el maximo absoluto, el movimiento se aborta.
static const unsigned long TIMEOUT_SIN_PROGRESO_MS = 500;
static const unsigned long TIMEOUT_MAX_MOVIMIENTO_MS = 30000;

// Configuración PWM ESP32 (Core v3.x)
static const int FREC_PWM = 20000; // 20 kHz
static const int RES_PWM  = 8;     // 0 a 255

// Contadores de encoders modificados desde ISR
static volatile long pulsosIzq = 0;
static volatile long pulsosDer = 0;

static bool hardwareActivo = false;
static bool falloTraccionActual = false;

// Parada de emergencia y bloqueo por pared (autonomía).
static volatile bool paradaEmergencia = false;
static bool bloqueoParedActual = false;

// Corrección de posición con sensores
static bool correccionSensoresActiva = false;
static bool corrigiendoLateral = false;
static int sesgoLateralActual = 0;
static unsigned long ultimaCorreccionMs = 0;
// Durante una casilla con pre-giro, la corrección continua se desactiva
// para que no pelee con el desplazamiento programado.
static bool preGiroActivo = false;

// Mediana de las últimas 3 lecturas distintas de cada lateral
static uint16_t muestrasLateralIzq[3] = {39, 39, 39};
static uint16_t muestrasLateralDer[3] = {39, 39, 39};
static uint8_t indiceMuestrasIzq = 0;
static uint8_t indiceMuestrasDer = 0;

// Estado de rampa PWM (-255 a 255)
static int velObjetivoIzq = 0;
static int velObjetivoDer = 0;
static int velActualIzq   = 0;
static int velActualDer   = 0;
static unsigned long ultimoPasoRampa = 0;

// ==========================================
// RUTINAS DE INTERRUPCIÓN (ENCODERS)
// ==========================================
void IRAM_ATTR isrEncoderIzqA() {
  if (digitalRead(PIN_ENC_IZQ_A) == digitalRead(PIN_ENC_IZQ_B)) {
    pulsosIzq++;
  } else {
    pulsosIzq--;
  }
}

void IRAM_ATTR isrEncoderDerA() {
  if (digitalRead(PIN_ENC_DER_A) == digitalRead(PIN_ENC_DER_B)) {
    pulsosDer++;
  } else {
    pulsosDer--;
  }
}

// ==========================================
// FUNCIONES INTERNAS DE SALIDA A PUENTE H
// ==========================================
static void escribirSalidaMotorIzq(int vel) {
  vel = constrain(vel, -255, 255);
  if (vel > 0) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    ledcWrite(PIN_PWMA, vel);
  } else if (vel < 0) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    ledcWrite(PIN_PWMA, -vel);
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    ledcWrite(PIN_PWMA, 0);
  }
}

static void escribirSalidaMotorDer(int vel) {
  vel = constrain(vel, -255, 255);
  if (vel > 0) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    ledcWrite(PIN_PWMB, vel);
  } else if (vel < 0) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    ledcWrite(PIN_PWMB, -vel);
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    ledcWrite(PIN_PWMB, 0);
  }
}

static int acercarValor(int actual, int objetivo, int paso) {
  if (actual < objetivo) {
    int siguiente = actual + paso;
    return (siguiente > objetivo) ? objetivo : siguiente;
  } else if (actual > objetivo) {
    int siguiente = actual - paso;
    return (siguiente < objetivo) ? objetivo : siguiente;
  }
  return actual;
}

// Mediana de tres valores (robusta a picos de ruido).
static uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

// Guarda la última lectura de cada lateral en una ventana de 3.
static void registrarMuestrasLateral() {
  muestrasLateralIzq[indiceMuestrasIzq] = obtenerDistanciaIzqMm();
  indiceMuestrasIzq = (indiceMuestrasIzq + 1) % 3;

  muestrasLateralDer[indiceMuestrasDer] = obtenerDistanciaDerMm();
  indiceMuestrasDer = (indiceMuestrasDer + 1) % 3;
}

// Devuelve el sesgo de dirección para centrar el robot.
//   > 0 -> girar a la izquierda
//   < 0 -> girar a la derecha
// Solo empieza a corregir si algún lateral baja del umbral de "pared
// cerca"; una vez disparado, recentra hasta cumplir el margen.
static int calcularSesgoLateral() {
  // Durante una casilla con pre-giro el desplazamiento lateral ya lo
  // aporta el ángulo, así que no se aplica el sesgo continuo.
  if (preGiroActivo) {
    corrigiendoLateral = false;
    sesgoLateralActual = 0;
    return 0;
  }

  registrarMuestrasLateral();

  uint16_t izqMm = mediana3(muestrasLateralIzq[0], muestrasLateralIzq[1], muestrasLateralIzq[2]);
  uint16_t derMm = mediana3(muestrasLateralDer[0], muestrasLateralDer[1], muestrasLateralDer[2]);

  bool izqValida = lecturaIzqReciente();
  bool derValida = lecturaDerReciente();

  // Disparo de la corrección: solo si una pared está muy cerca.
  if (!corrigiendoLateral) {
    if ((izqValida && izqMm < UMBRAL_PARED_CERCA_MM) ||
        (derValida && derMm < UMBRAL_PARED_CERCA_MM)) {
      corrigiendoLateral = true;
      ultimaCorreccionMs = 0; // recalcular de inmediato
    } else {
      sesgoLateralActual = 0;
      return 0;
    }
  }

  // El sesgo se actualiza cada INTERVALO_CORRECCION_MS para no oscilar;
  // entre actualizaciones se mantiene el último valor.
  unsigned long ahora = millis();
  if (ahora - ultimaCorreccionMs < INTERVALO_CORRECCION_MS) {
    return sesgoLateralActual;
  }
  ultimaCorreccionMs = ahora;

  bool paredIzq = izqValida && (izqMm <= UMBRAL_PARED_LATERAL_MM);
  bool paredDer = derValida && (derMm <= UMBRAL_PARED_LATERAL_MM);

  float error = 0.0f;
  bool centrado = false;

  if (paredIzq && paredDer) {
    // Con dos paredes se igualan las lecturas (margen de 3 mm).
    error = (float)izqMm - (float)derMm;
    centrado = fabsf(error) <= (float)MARGEN_CENTRADO_MM;
  } else if (paredIzq) {
    // Una sola pared: referencia de 39 mm.
    error = (float)izqMm - (float)DISTANCIA_PARED_OBJETIVO_MM;
    centrado = fabsf(error) <= (float)MARGEN_CENTRADO_MM;
  } else if (paredDer) {
    error = (float)DISTANCIA_PARED_OBJETIVO_MM - (float)derMm;
    centrado = fabsf(error) <= (float)MARGEN_CENTRADO_MM;
  } else {
    // Sin referencias: se suelta la corrección.
    corrigiendoLateral = false;
    sesgoLateralActual = 0;
    return 0;
  }

  if (centrado) {
    corrigiendoLateral = false;
    sesgoLateralActual = 0;
    return 0;
  }

  int sesgo = (int)(KP_CORRECCION_LATERAL * error);
  sesgoLateralActual = constrain(sesgo, -SESGO_LATERAL_MAX, SESGO_LATERAL_MAX);
  return sesgoLateralActual;
}

// ==========================================
// AJUSTE LONGITUDINAL CON EL TOF FRONTAL
// ==========================================
static bool sensorFrontalListo() {
  return (obtenerEstadoSensores() & 0x02) != 0;
}

// Lectura fresca del frontal: tres llamadas completan el ciclo
// izquierda -> frente -> derecha con los motores detenidos.
static void refrescarSensores() {
  actualizarSensores();
  actualizarSensores();
  actualizarSensores();
}

// Calcula el ángulo de pre-giro para que, tras recorrer la distancia
// indicada en línea recta, el robot quede centrado. Solo actúa si un
// lateral baja del umbral de "pared cerca" (< 25 mm); si no, devuelve 0
// y el avance es recto como sin sensores.
//   Desplazamiento lateral positivo = izquierda.
static float calcularAnguloPreGiro(float distanciaMm) {
  if (distanciaMm < 1.0f) return 0.0f;

  uint16_t izqMm = mediana3(muestrasLateralIzq[0], muestrasLateralIzq[1], muestrasLateralIzq[2]);
  uint16_t derMm = mediana3(muestrasLateralDer[0], muestrasLateralDer[1], muestrasLateralDer[2]);

  bool paredIzq = lecturaIzqReciente() && (izqMm > 0) && (izqMm <= UMBRAL_PARED_LATERAL_MM);
  bool paredDer = lecturaDerReciente() && (derMm > 0) && (derMm <= UMBRAL_PARED_LATERAL_MM);

  // Disparo: solo si alguna pared está muy cerca.
  bool cerca = (paredIzq && izqMm < UMBRAL_PARED_CERCA_MM) ||
               (paredDer && derMm < UMBRAL_PARED_CERCA_MM);
  if (!cerca) return 0.0f;

  float desplazamiento = 0.0f;
  if (paredIzq && paredDer) {
    // Con dos paredes, el centro está en igualar las distancias.
    desplazamiento = ((float)izqMm - (float)derMm) / 2.0f;
  } else if (paredIzq) {
    desplazamiento = (float)izqMm - (float)DISTANCIA_PARED_OBJETIVO_MM;
  } else if (paredDer) {
    desplazamiento = (float)DISTANCIA_PARED_OBJETIVO_MM - (float)derMm;
  } else {
    return 0.0f;
  }

  if (fabsf(desplazamiento) <= (float)MARGEN_CENTRADO_MM) return 0.0f;

  // theta = asin(desplazamiento / distancia recorrida)
  float seno = desplazamiento / distanciaMm;
  seno = constrain(seno, -1.0f, 1.0f);
  float angulo = asinf(seno) * (180.0f / PI);

  return constrain(angulo, -ANGULO_PRE_GIRO_MAX_DEG, ANGULO_PRE_GIRO_MAX_DEG);
}

// Avance recto por un numero de pulsos (para ajustes finos).
static void moverPulsosRecto(long pulsos, int velocidad) {
  if (pulsos <= 0) return;

  long inicialIzq = obtenerPulsosIzq();
  long inicialDer = obtenerPulsosDer();
  unsigned long inicio = millis();

  while (true) {
    if (paradaEmergenciaSolicitada()) {
      falloTraccionActual = true;
      break;
    }

    long avanceIzq = obtenerPulsosIzq() - inicialIzq;
    long avanceDer = obtenerPulsosDer() - inicialDer;
    long avance = (labs(avanceIzq) + labs(avanceDer)) / 2;

    if (avance >= pulsos) break;
    if (millis() - inicio > TIMEOUT_AJUSTE_FRONTAL_MS) break;

    establecerVelocidadMotores(velocidad, velocidad);
    delay(5);
  }

  detener(false);
}

// Si el ToF frontal detecta una pared muy cerca (< 25 mm), retrocede
// en pasos pequenos hasta dejarla a 39 mm +/- 3. Si no hay pared cerca
// no hace nada y manda la odometria. No se calculan casillas.
static void ajustarLongitudinalConFrente() {
  if (!sensorFrontalListo()) return;

  refrescarSensores();
  if (!ultimaLecturaFrenteValida()) return;
  uint16_t frenteInicial = obtenerDistanciaFrenteMm();

  refrescarSensores();
  if (!ultimaLecturaFrenteValida()) return;
  uint16_t frente = obtenerDistanciaFrenteMm();

  // La pared debe estar cerca y ser estable para que no dispare el ruido.
  if (frente >= UMBRAL_PARED_CERCA_MM) return;
  if (abs((int)frente - (int)frenteInicial) > (int)ESTABILIDAD_FRONTAL_MM) return;

  for (int paso = 0; paso < MAX_PASOS_AJUSTE_FRONTAL; paso++) {
    if (paradaEmergenciaSolicitada() || falloTraccionActual) return;

    int error = (int)frente - (int)DISTANCIA_PARED_OBJETIVO_MM;
    if (abs(error) <= (int)MARGEN_CENTRADO_MM) return;

    float mm = fabsf((float)error);
    if (mm > 20.0f) mm = 20.0f;
    if (mm < 1.0f) return;

    long pulsos = lround((mm / (PI * DIAMETRO_RUEDA_MM)) * PULSOS_POR_REVOLUCION);
    int velocidad = (error > 0) ? VEL_AJUSTE_FRONTAL : -VEL_AJUSTE_FRONTAL;
    moverPulsosRecto(pulsos, velocidad);

    refrescarSensores();
    if (!ultimaLecturaFrenteValida()) return;
    frente = obtenerDistanciaFrenteMm();
    // Si la pared se perdio, no seguir corrigiendo.
    if (frente > UMBRAL_PARED_LATERAL_MM) return;
  }
}

// ==========================================
// FUNCIONES PÚBLICAS
// ==========================================
void inicializarTraccion(bool usarSensores) {
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  ledcAttach(PIN_PWMA, FREC_PWM, RES_PWM);
  ledcAttach(PIN_PWMB, FREC_PWM, RES_PWM);

  pinMode(PIN_ENC_IZQ_A, INPUT);
  pinMode(PIN_ENC_IZQ_B, INPUT);
  pinMode(PIN_ENC_DER_A, INPUT);
  pinMode(PIN_ENC_DER_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_IZQ_A), isrEncoderIzqA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_DER_A), isrEncoderDerA, CHANGE);

  correccionSensoresActiva = usarSensores;
  corrigiendoLateral = false;
  sesgoLateralActual = 0;
  ultimaCorreccionMs = 0;
  for (uint8_t i = 0; i < 3; i++) {
    muestrasLateralIzq[i] = DISTANCIA_PARED_OBJETIVO_MM;
    muestrasLateralDer[i] = DISTANCIA_PARED_OBJETIVO_MM;
  }
  indiceMuestrasIzq = 0;
  indiceMuestrasDer = 0;

  desactivarHardware();
}

void activarHardware() {
  hardwareActivo = true;
  falloTraccionActual = false;
  ultimoPasoRampa = millis();
  reiniciarEncoders();
}

void desactivarHardware() {
  detener(false);
  hardwareActivo = false;
}

void actualizarRampaPwm() {
  if (!hardwareActivo) {
    velObjetivoIzq = 0;
    velObjetivoDer = 0;
    velActualIzq   = 0;
    velActualDer   = 0;
    escribirSalidaMotorIzq(0);
    escribirSalidaMotorDer(0);
    return;
  }

  unsigned long ahora = millis();
  if (ahora - ultimoPasoRampa >= INTERVALO_RAMPA_MS) {
    ultimoPasoRampa = ahora;

    velActualIzq = acercarValor(velActualIzq, velObjetivoIzq, PASO_RAMPA_PWM);
    velActualDer = acercarValor(velActualDer, velObjetivoDer, PASO_RAMPA_PWM);

    escribirSalidaMotorIzq(velActualIzq);
    escribirSalidaMotorDer(velActualDer);
  }
}

void esperarFinRampa(unsigned long timeoutMs) {
  unsigned long inicio = millis();
  while ((velActualIzq != velObjetivoIzq || velActualDer != velObjetivoDer) &&
         (millis() - inicio < timeoutMs)) {
    if (paradaEmergencia) break;
    actualizarRampaPwm();
    delay(2);
  }
}

void detener(bool suavizado) {
  velObjetivoIzq = 0;
  velObjetivoDer = 0;

  if (!suavizado || !hardwareActivo) {
    velActualIzq = 0;
    velActualDer = 0;
    escribirSalidaMotorIzq(0);
    escribirSalidaMotorDer(0);
  } else {
    esperarFinRampa(500);
  }

  // Una parada consumida deja el sistema listo para el siguiente comando.
  paradaEmergencia = false;
}

void establecerVelocidadMotores(int velIzq, int velDer) {
  if (!hardwareActivo) {
    detener(false);
    return;
  }
  velObjetivoIzq = constrain(velIzq, -255, 255);
  velObjetivoDer = constrain(velDer, -255, 255);
  actualizarRampaPwm();
}

void reiniciarEncoders() {
  noInterrupts();
  pulsosIzq = 0;
  pulsosDer = 0;
  interrupts();
}

long obtenerPulsosIzq() {
  noInterrupts();
  long copia = pulsosIzq;
  interrupts();
  return copia;
}

long obtenerPulsosDer() {
  noInterrupts();
  long copia = pulsosDer;
  interrupts();
  return copia;
}

bool huboFalloTraccion() {
  return falloTraccionActual;
}

void solicitarParadaEmergencia() {
  paradaEmergencia = true;
}

void limpiarParadaEmergencia() {
  paradaEmergencia = false;
}

bool paradaEmergenciaSolicitada() {
  return paradaEmergencia;
}

bool huboBloqueoPared() {
  return bloqueoParedActual;
}

void avanzarMilimetros(float distanciaMm, int velocidadBase) {
  if (!hardwareActivo || distanciaMm == 0.0f) return;

  const int direccion = (distanciaMm > 0.0f) ? 1 : -1;
  const float distanciaAbs = fabsf(distanciaMm) - fabsf(offsetDistancia);
  if (distanciaAbs < 0.5f) {
    // Mas corto que el offset: no tiene sentido moverse
    detener(false);
    return;
  }

  reiniciarEncoders();
  falloTraccionActual = false;
  bloqueoParedActual = false;

  float circunferenciaMm = PI * DIAMETRO_RUEDA_MM;
  long pulsosObjetivo = lround((distanciaAbs / circunferenciaMm) * PULSOS_POR_REVOLUCION);

  const float kpSync = 1.5f;

  unsigned long inicioMovimiento = millis();
  unsigned long ultimoProgreso = inicioMovimiento;
  long ultimoPromedio = -1;

  while (true) {
    if (paradaEmergenciaSolicitada()) {
      falloTraccionActual = true;
      break;
    }

    long pIzq = labs(obtenerPulsosIzq());
    long pDer = labs(obtenerPulsosDer());
    long promedio = (pIzq + pDer) / 2;

    if (promedio >= pulsosObjetivo) {
      break;
    }

    if (promedio != ultimoPromedio) {
      ultimoPromedio = promedio;
      ultimoProgreso = millis();
    }

    if (millis() - ultimoProgreso > TIMEOUT_SIN_PROGRESO_MS ||
        millis() - inicioMovimiento > TIMEOUT_MAX_MOVIMIENTO_MS) {
      falloTraccionActual = true;
      break;
    }

    long errorSync = pIzq - pDer;
    int ajuste = (int)(kpSync * errorSync);

    if (correccionSensoresActiva) {
      // El loop principal no corre mientras esta funcion bloquea, asi
      // que refrescamos los ToF aqui para poder centrar en movimiento.
      actualizarSensores();
      ajuste += calcularSesgoLateral();
    }

    // Evita que la correccion invierta el sentido de la rueda mas lenta.
    int ajusteMax = velocidadBase - MIN_PWM_RUEDA_CORRIGIENDO;
    if (ajusteMax > 0) {
      ajuste = constrain(ajuste, -ajusteMax, ajusteMax);
    }

    int velIzq = direccion * (velocidadBase - ajuste);
    int velDer = direccion * (velocidadBase + ajuste);

    establecerVelocidadMotores(velIzq, velDer);
    delay(5);
  }

  detener(!falloTraccionActual);

  // Ajuste longitudinal: si el frontal detecta pared muy cerca, recentra.
  if (correccionSensoresActiva && !falloTraccionActual && direccion > 0) {
    ajustarLongitudinalConFrente();
  }
}

// Giro fino por encoder, sin el offset de calibración de girarGrados().
// Se detiene en seco para que la rampa de bajada no añada grados.
static void girarAnguloFino(float anguloGrados, int velocidad) {
  if (!hardwareActivo || fabsf(anguloGrados) < MIN_ANGULO_GIRO_FINO_DEG) return;

  const int sentido = (anguloGrados > 0.0f) ? 1 : -1;
  const float anguloAbs = fabsf(anguloGrados) + COMPENSACION_GIRO_FINO_DEG;
  if (anguloAbs < MIN_ANGULO_GIRO_FINO_DEG) return;

  reiniciarEncoders();
  falloTraccionActual = false;
  bloqueoParedActual = false;

  float arcoRuedaMm = PI * DISTANCIA_RUEDAS_MM * (anguloAbs / 360.0f);
  float circunferenciaMm = PI * DIAMETRO_RUEDA_MM;
  long pulsosObjetivo = lround((arcoRuedaMm / circunferenciaMm) * PULSOS_POR_REVOLUCION);
  if (pulsosObjetivo < 1) return;

  int dirIzq = (sentido > 0) ? -1 : 1;
  int dirDer = -dirIzq;

  unsigned long inicioMovimiento = millis();
  unsigned long ultimoProgreso = inicioMovimiento;
  long ultimoPromedio = -1;

  while (true) {
    if (paradaEmergenciaSolicitada()) {
      falloTraccionActual = true;
      break;
    }

    long pIzq = labs(obtenerPulsosIzq());
    long pDer = labs(obtenerPulsosDer());
    long promedio = (pIzq + pDer) / 2;

    if (promedio >= pulsosObjetivo) break;

    if (promedio != ultimoPromedio) {
      ultimoPromedio = promedio;
      ultimoProgreso = millis();
    }

    if (millis() - ultimoProgreso > TIMEOUT_SIN_PROGRESO_MS ||
        millis() - inicioMovimiento > TIMEOUT_MAX_MOVIMIENTO_MS) {
      falloTraccionActual = true;
      break;
    }

    establecerVelocidadMotores(dirIzq * velocidad, dirDer * velocidad);
    delay(5);
  }

  detener(false);
}

// Avanza una casilla corrigiendo el centrado lateral con un pre-giro:
// gira +theta, recorre la distancia y gira -theta para no acumular rumbo.
// Solo pre-gira si algún lateral baja de 25 mm; si no, avanza recto.
void avanzarCasilla(float distanciaMm, int velocidadBase) {
  if (!hardwareActivo || distanciaMm == 0.0f) return;

  float angulo = 0.0f;

  // En reversa la geometría del desplazamiento cambia; solo se pre-gira
  // en avances hacia adelante.
  if (correccionSensoresActiva && distanciaMm > 0.0f) {
    // Tres ciclos completos llenan la ventana de mediana con lecturas
    // frescas antes de decidir el ángulo.
    for (int i = 0; i < 3; i++) {
      refrescarSensores();
      registrarMuestrasLateral();
    }
    angulo = calcularAnguloPreGiro(distanciaMm);
  }

  bool conPreGiro = fabsf(angulo) >= MIN_ANGULO_GIRO_FINO_DEG;

  if (conPreGiro) {
    girarAnguloFino(angulo, VEL_GIRO_FINO);
    if (falloTraccionActual) return;
  }

  // La corrección continua se desactiva durante esta casilla: el
  // desplazamiento lateral ya lo aporta el pre-giro.
  preGiroActivo = conPreGiro;
  avanzarMilimetros(distanciaMm, velocidadBase);
  preGiroActivo = false;

  if (conPreGiro) {
    // Devuelve el rumbo para no acumular error en la siguiente casilla.
    girarAnguloFino(-angulo, VEL_GIRO_FINO);
  }
}

// Avance autónomo de una casilla: antes de moverse comprueba el ToF
// frontal. Si no hay lectura válida o la pared está a menos de
// UMBRAL_SEGURIDAD_FRENTE_MM no avanza y marca el bloqueo, para que la
// app detenga la misión en lugar de chocar.
void avanzarSeguro(float distanciaMm, int velocidadBase) {
  if (!hardwareActivo) return;

  bloqueoParedActual = false;

  refrescarSensores();
  if (!ultimaLecturaFrenteValida()) {
    falloTraccionActual = true;
    bloqueoParedActual = true;
    detener(false);
    return;
  }

  uint16_t frente = obtenerDistanciaFrenteMm();
  if (frente > 0 && frente < UMBRAL_SEGURIDAD_FRENTE_MM) {
    falloTraccionActual = true;
    bloqueoParedActual = true;
    detener(false);
    return;
  }

  avanzarCasilla(distanciaMm, velocidadBase);
}

void girarGrados(float anguloGrados, int velocidadBase) {
  if (!hardwareActivo || fabsf(anguloGrados) < 0.5f) return;

  const int sentido = (anguloGrados > 0.0f) ? 1 : -1;
  const float anguloAbs = fabsf(anguloGrados) - fabsf(offsetAngulo);
  if (anguloAbs < 0.5f) {
    // Mas pequeño que el offset: no tiene sentido girar
    detener(false);
    return;
  }

  reiniciarEncoders();
  falloTraccionActual = false;
  bloqueoParedActual = false;

  float arcoRuedaMm = (PI * DISTANCIA_RUEDAS_MM * (anguloAbs / 360.0f));
  float circunferenciaMm = PI * DIAMETRO_RUEDA_MM;
  long pulsosObjetivo = lround((arcoRuedaMm / circunferenciaMm) * PULSOS_POR_REVOLUCION);

  int dirIzq = (sentido > 0) ? -1 : 1;
  int dirDer = -dirIzq;

  unsigned long inicioMovimiento = millis();
  unsigned long ultimoProgreso = inicioMovimiento;
  long ultimoPromedio = -1;

  while (true) {
    if (paradaEmergenciaSolicitada()) {
      falloTraccionActual = true;
      break;
    }

    long pIzq = labs(obtenerPulsosIzq());
    long pDer = labs(obtenerPulsosDer());
    long promedio = (pIzq + pDer) / 2;

    if (promedio >= pulsosObjetivo) {
      break;
    }

    if (promedio != ultimoPromedio) {
      ultimoPromedio = promedio;
      ultimoProgreso = millis();
    }

    if (millis() - ultimoProgreso > TIMEOUT_SIN_PROGRESO_MS ||
        millis() - inicioMovimiento > TIMEOUT_MAX_MOVIMIENTO_MS) {
      falloTraccionActual = true;
      break;
    }

    establecerVelocidadMotores(dirIzq * velocidadBase, dirDer * velocidadBase);
    delay(5);
  }
  
  detener(!falloTraccionActual);
}

void girarDerecha() {
  girarGrados(-90.0f, 50);
}

void girarIzquierda() {
  girarGrados(90.0f, 50);
}

void voltearAtras() {
  girarGrados(180.0f, 50);
}

void avanzar() {
  avanzarCasilla(150.0f, 50);
}