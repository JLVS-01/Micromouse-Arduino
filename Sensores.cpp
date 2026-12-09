#include "Sensores.h"

// ==========================================
// DEFINICIÓN DE PINES Y DIRECCIONES
// ==========================================
const int PIN_I2C_SDA = 21;
const int PIN_I2C_SCL = 22;

const int PIN_XSHUT_IZQ    = 18;
const int PIN_XSHUT_FRENTE = 17;
const int PIN_XSHUT_DER    = 16;

const uint8_t DIR_TOF_IZQ    = 0x30;
const uint8_t DIR_TOF_FRENTE = 0x31;
const uint8_t DIR_TOF_DER    = 0x32;

static VL53L0X sensorIzq;
static VL53L0X sensorFrente;
static VL53L0X sensorDer;

static bool listoIzq = false;
static bool listoFrente = false;
static bool listoDer = false;

static uint16_t distIzqMm = 8190;
static uint16_t distFrenteMm = 8190;
static uint16_t distDerMm = 8190;

static const float offsetSFRONT =  -82.0f;
static const float offsetSIZQ =  -64.0f;
static const float offsetSDER =  -25.0f;


static uint8_t indiceSensor = 0;

static const uint16_t TIMEOUT_LECTURA_MS = 100;
static const uint16_t DISTANCIA_MAX_VALIDA_MM = 2000;

// Frescura de las lecturas: permite distinguir una pared real de un
// valor viejo retenido tras un timeout.
static const unsigned long VENTANA_LECTURA_RECIENTE_MS = 250;
static unsigned long ultimaValidaIzqMs = 0;
static unsigned long ultimaValidaDerMs = 0;
static unsigned long ultimaValidaFrenteMs = 0;
static bool ultimaFrenteValida = false;

static bool configurarSensor(VL53L0X &sensor, int pinXshut, uint8_t nuevaDir) {
  digitalWrite(pinXshut, HIGH);
  delay(10);

  sensor.setTimeout(TIMEOUT_LECTURA_MS);
  if (!sensor.init()) {
    return false;
  }

  sensor.setAddress(nuevaDir);
  sensor.startContinuous();
  return true;
}

static bool leerRawValido(VL53L0X &sensor, bool habilitado, uint16_t &salida) {
  if (!habilitado) return false;

  uint16_t lectura = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred() || lectura == 0 || lectura > DISTANCIA_MAX_VALIDA_MM) {
    return false;
  }
  salida = lectura;
  return true;
}

static uint16_t aplicarOffset(uint16_t raw, float offset) {
  float valor = (float)raw + offset;
  if (valor < 0.0f) valor = 0.0f;
  if (valor > (float)DISTANCIA_MAX_VALIDA_MM) valor = (float)DISTANCIA_MAX_VALIDA_MM;
  return (uint16_t)valor;
}

bool inicializarSensores() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000); // 400 kHz Fast Mode I2C

  pinMode(PIN_XSHUT_IZQ, OUTPUT);
  pinMode(PIN_XSHUT_FRENTE, OUTPUT);
  pinMode(PIN_XSHUT_DER, OUTPUT);

  // Apaga todos los sensores para asignar direcciones únicas sin colisiones
  digitalWrite(PIN_XSHUT_IZQ, LOW);
  digitalWrite(PIN_XSHUT_FRENTE, LOW);
  digitalWrite(PIN_XSHUT_DER, LOW);
  delay(10);

  listoIzq = configurarSensor(sensorIzq, PIN_XSHUT_IZQ, DIR_TOF_IZQ);
  listoFrente = configurarSensor(sensorFrente, PIN_XSHUT_FRENTE, DIR_TOF_FRENTE);
  listoDer = configurarSensor(sensorDer, PIN_XSHUT_DER, DIR_TOF_DER);

  return (listoIzq && listoFrente && listoDer);
}

void actualizarSensores() {
  // Se actualiza un sensor por llamada para no bloquear el loop
  // esperando a los tres ToF en cada iteracion. El offset se aplica
  // solo a lecturas validas; si falla se conserva el ultimo valor bueno.
  uint16_t raw = 0;
  switch (indiceSensor) {
    case 0:
      if (leerRawValido(sensorIzq, listoIzq, raw)) {
        distIzqMm = aplicarOffset(raw, offsetSIZQ);
        ultimaValidaIzqMs = millis();
      }
      break;
    case 1:
      if (leerRawValido(sensorFrente, listoFrente, raw)) {
        distFrenteMm = aplicarOffset(raw, offsetSFRONT);
        ultimaFrenteValida = true;
        ultimaValidaFrenteMs = millis();
      } else {
        ultimaFrenteValida = false;
      }
      break;
    default:
      if (leerRawValido(sensorDer, listoDer, raw)) {
        distDerMm = aplicarOffset(raw, offsetSDER);
        ultimaValidaDerMs = millis();
      }
      break;
  }
  indiceSensor = (indiceSensor + 1) % 3;
}

uint16_t obtenerDistanciaIzqMm() {
  return distIzqMm;
}

uint16_t obtenerDistanciaFrenteMm() {
  return distFrenteMm;
}

uint16_t obtenerDistanciaDerMm() {
  return distDerMm;
}

uint8_t obtenerEstadoSensores() {
  uint8_t estado = 0;
  if (listoIzq) estado |= 0x01;
  if (listoFrente) estado |= 0x02;
  if (listoDer) estado |= 0x04;
  return estado;
}

bool lecturaIzqReciente() {
  return listoIzq && (ultimaValidaIzqMs != 0) &&
         (millis() - ultimaValidaIzqMs <= VENTANA_LECTURA_RECIENTE_MS);
}

bool lecturaDerReciente() {
  return listoDer && (ultimaValidaDerMs != 0) &&
         (millis() - ultimaValidaDerMs <= VENTANA_LECTURA_RECIENTE_MS);
}

bool ultimaLecturaFrenteValida() {
  return listoFrente && ultimaFrenteValida && (ultimaValidaFrenteMs != 0) &&
         (millis() - ultimaValidaFrenteMs <= VENTANA_LECTURA_RECIENTE_MS);
}

bool hayParedIzq(uint16_t umbralMm) {
  return distIzqMm <= umbralMm;
}

bool hayParedFrente(uint16_t umbralMm) {
  return distFrenteMm <= umbralMm;
}

bool hayParedDer(uint16_t umbralMm) {
  return distDerMm <= umbralMm;
}