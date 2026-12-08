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
// Lectura esperada (mm) a cualquier pared cuando el robot está centrado
// en una casilla de 150 mm (los ToF quedan a 39 mm de las paredes).
static const uint16_t DISTANCIA_PARED_OBJETIVO_MM = 39;
// Por encima de este valor se considera que no hay pared lateral
// (hueco de intersección o pared del otro lado del pasillo).
static const uint16_t UMBRAL_PARED_LATERAL_MM = 100;
// Banda muerta para no corregir ruido de medición.
static const float BANDA_MUERTA_LATERAL_MM = 2.0f;
// Ganancia de la corrección: PWM por mm de error lateral.
static const float KP_CORRECCION_LATERAL = 1.2f;
// Límite de PWM que puede aportar la corrección lateral.
static const int SESGO_LATERAL_MAX = 40;
// Suavizado exponencial de las lecturas laterales (0..1).
static const float ALFA_FILTRO_LATERAL = 0.35f;
// PWM mínimo que se deja a la rueda más lenta al aplicar correcciones.
static const int MIN_PWM_RUEDA_CORRIGIENDO = 15;

// --- Centrado longitudinal con el ToF frontal ---
// Tamaño de casilla del laberinto.
static const uint16_t CASILLA_MM = 150;
// Margen para considerar que un avance termina alineado a una casilla.
static const float TOLERANCIA_CASILLA_MM = 10.0f;
// Corrección longitudinal con el ToF frontal: la distancia a la pared se
// descompone como 39 mm + k casillas completas; el residual es el error
// de posición. Si el residual es muy grande la lectura es ambigua y no
// se corrige. No se usan paredes a más de MAX_CASILLAS_FRONTAL casillas.
static const int MAX_ERROR_FRONTAL_MM = 60;
static const int MAX_CASILLAS_FRONTAL = 6;
// Tolerancia para dar por centrado el eje longitudinal.
static const int FRENTE_TOLERANCIA_MM = 3;
// Velocidad lenta para los ajustes finos.
static const int VEL_AJUSTE_FRONTAL = 35;
// Límite de pasos y tiempo por paso del ajuste longitudinal.
static const int MAX_PASOS_AJUSTE_FRONTAL = 8;
static const unsigned long TIMEOUT_AJUSTE_FRONTAL_MS = 800;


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

// Corrección de posición con sensores
static bool correccionSensoresActiva = false;
static float filtroLateralIzqMm = (float)DISTANCIA_PARED_OBJETIVO_MM;
static float filtroLateralDerMm = (float)DISTANCIA_PARED_OBJETIVO_MM;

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

// Filtro exponencial para las lecturas laterales.
static float filtrarLateral(float anterior, uint16_t lectura) {
  return anterior + ALFA_FILTRO_LATERAL * ((float)lectura - anterior);
}

// Devuelve el sesgo de dirección para centrar el robot.
//   > 0 -> girar a la izquierda
//   < 0 -> girar a la derecha
// Se usan las dos paredes si existen; con una sola se mantiene la
// distancia objetivo; sin paredes no se corrige (solo odometría).
static int calcularSesgoLateral() {
  uint16_t izqMm = obtenerDistanciaIzqMm();
  uint16_t derMm = obtenerDistanciaDerMm();

  bool paredIzq = lecturaIzqReciente() && (izqMm > 0) && (izqMm <= UMBRAL_PARED_LATERAL_MM);
  bool paredDer = lecturaDerReciente() && (derMm > 0) && (derMm <= UMBRAL_PARED_LATERAL_MM);

  // Solo se filtra una lectura si hay pared; si no, el filtro se
  // reinicia al objetivo para no arrastrar lecturas lejanas.
  if (paredIzq) {
    filtroLateralIzqMm = filtrarLateral(filtroLateralIzqMm, izqMm);
  } else {
    filtroLateralIzqMm = (float)DISTANCIA_PARED_OBJETIVO_MM;
  }

  if (paredDer) {
    filtroLateralDerMm = filtrarLateral(filtroLateralDerMm, derMm);
  } else {
    filtroLateralDerMm = (float)DISTANCIA_PARED_OBJETIVO_MM;
  }

  float error = 0.0f;
  if (paredIzq && paredDer) {
    // Con dos paredes basta con igualar las lecturas.
    error = filtroLateralIzqMm - filtroLateralDerMm;
  } else if (paredIzq) {
    // Solo pared izquierda: mantener la distancia objetivo.
    error = filtroLateralIzqMm - (float)DISTANCIA_PARED_OBJETIVO_MM;
  } else if (paredDer) {
    // Solo pared derecha: mantener la distancia objetivo.
    error = (float)DISTANCIA_PARED_OBJETIVO_MM - filtroLateralDerMm;
  } else {
    return 0;
  }

  if (fabsf(error) < BANDA_MUERTA_LATERAL_MM) return 0;

  int sesgo = (int)(KP_CORRECCION_LATERAL * error);
  return constrain(sesgo, -SESGO_LATERAL_MAX, SESGO_LATERAL_MAX);
}

// ==========================================
// AJUSTE LONGITUDINAL CON EL TOF FRONTAL
// ==========================================
// Un avance alineado a casilla termina en el centro de una casilla, asi
// que la pared frontal queda a la distancia objetivo si existe.
static bool movimientoAlineadoACasilla(float distanciaSolicitadaAbs) {
  float resto = fmodf(distanciaSolicitadaAbs, (float)CASILLA_MM);
  return (resto <= TOLERANCIA_CASILLA_MM) ||
         (((float)CASILLA_MM - resto) <= TOLERANCIA_CASILLA_MM);
}

static bool sensorFrontalListo() {
  return (obtenerEstadoSensores() & 0x02) != 0;
}

// Avance recto por un numero de pulsos (para ajustes finos).
static void moverPulsosRecto(long pulsos, int velocidad) {
  if (pulsos <= 0) return;

  long inicialIzq = obtenerPulsosIzq();
  long inicialDer = obtenerPulsosDer();
  unsigned long inicio = millis();

  while (true) {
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

// Centra el robot en el eje de avance usando la pared frontal. La
// distancia se descompone en casillas completas; si el residual es
// pequeño y no ambiguo se corrige, aunque la pared esté a varias
// casillas. Si no hay pared real, manda la odometría.
static void ajustarLongitudinalConFrente() {
  if (!sensorFrontalListo()) return;

  for (int paso = 0; paso < MAX_PASOS_AJUSTE_FRONTAL; paso++) {
    // Tres llamadas completan izq -> frente -> der con motores parados,
    // garantizando una lectura frontal fresca.
    actualizarSensores();
    actualizarSensores();
    actualizarSensores();

    // Si el ultimo intento de leer el frontal fallo, no hay pared real.
    if (!ultimaLecturaFrenteValida()) return;

    uint16_t frente = obtenerDistanciaFrenteMm();

    // Descompone la distancia en casillas completas + residual.
    // Pared centrada = 39 mm + k * 150 mm.
    int casillas = (int)lround(((float)frente - (float)DISTANCIA_PARED_OBJETIVO_MM) /
                               (float)CASILLA_MM);
    if (casillas < 0 || casillas > MAX_CASILLAS_FRONTAL) return;

    float error = (float)frente -
                  ((float)DISTANCIA_PARED_OBJETIVO_MM + casillas * (float)CASILLA_MM);

    if (fabsf(error) <= (float)FRENTE_TOLERANCIA_MM) return;
    if (fabsf(error) > (float)MAX_ERROR_FRONTAL_MM) return; // lectura ambigua

    float mm = fabsf(error) * 0.7f;
    if (mm > 20.0f) mm = 20.0f;
    if (mm < 1.5f) return;

    long pulsos = lround((mm / (PI * DIAMETRO_RUEDA_MM)) * PULSOS_POR_REVOLUCION);
    int velocidad = (error > 0) ? VEL_AJUSTE_FRONTAL : -VEL_AJUSTE_FRONTAL;
    moverPulsosRecto(pulsos, velocidad);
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
  filtroLateralIzqMm = (float)DISTANCIA_PARED_OBJETIVO_MM;
  filtroLateralDerMm = (float)DISTANCIA_PARED_OBJETIVO_MM;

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

void avanzarMilimetros(float distanciaMm, int velocidadBase) {
  if (!hardwareActivo || distanciaMm == 0.0f) return;

  const float distanciaSolicitada = fabsf(distanciaMm);
  const int direccion = (distanciaMm > 0.0f) ? 1 : -1;
  const float distanciaAbs = fabsf(distanciaMm) - fabsf(offsetDistancia);
  if (distanciaAbs < 0.5f) {
    // Mas corto que el offset: no tiene sentido moverse
    detener(false);
    return;
  }

  reiniciarEncoders();
  falloTraccionActual = false;

  float circunferenciaMm = PI * DIAMETRO_RUEDA_MM;
  long pulsosObjetivo = lround((distanciaAbs / circunferenciaMm) * PULSOS_POR_REVOLUCION);

  const float kpSync = 1.5f;

  unsigned long inicioMovimiento = millis();
  unsigned long ultimoProgreso = inicioMovimiento;
  long ultimoPromedio = -1;

  while (true) {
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

  // Centrado longitudinal: si el avance termino alineado a una casilla
  // y hay pared al frente, corrige hasta la distancia objetivo. Si no
  // hay pared (o esta mas alla de la casilla), manda la odometria.
  if (correccionSensoresActiva && !falloTraccionActual && direccion > 0 &&
      movimientoAlineadoACasilla(distanciaSolicitada)) {
    ajustarLongitudinalConFrente();
  }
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

  float arcoRuedaMm = (PI * DISTANCIA_RUEDAS_MM * (anguloAbs / 360.0f));
  float circunferenciaMm = PI * DIAMETRO_RUEDA_MM;
  long pulsosObjetivo = lround((arcoRuedaMm / circunferenciaMm) * PULSOS_POR_REVOLUCION);

  int dirIzq = (sentido > 0) ? -1 : 1;
  int dirDer = -dirIzq;

  unsigned long inicioMovimiento = millis();
  unsigned long ultimoProgreso = inicioMovimiento;
  long ultimoPromedio = -1;

  while (true) {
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
  avanzarMilimetros(150.0f, 50);
}