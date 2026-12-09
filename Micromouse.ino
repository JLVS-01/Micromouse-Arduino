#include <Arduino.h>
#include <string.h>
#include <ArduinoJson.h>
#include "RedOTA.h"
#include "RedWebSocket.h"
#include "Traccion.h"
#include "Sensores.h"

// ---------------------------------------------------------
// EJECUCIÓN DE PRIMITIVAS
// El robot no decide ni mapea: solo ejecuta lo que manda la app.
// ---------------------------------------------------------
static void ejecutarAccion(JsonObjectConst accion) {
  const char* tipo = accion["accion"] | "";

  if (strcmp(tipo, "avanzar") == 0) {
    avanzar();
  } else if (strcmp(tipo, "avanzar_seguro") == 0) {
    float mm = accion["mm"] | 150.0f;
    int velocidad = accion["velocidad"] | 50;
    avanzarSeguro(mm, velocidad);
  } else if (strcmp(tipo, "retroceder") == 0) {
    avanzarMilimetros(-150.0f, 50);
  } else if (strcmp(tipo, "girar_izq") == 0) {
    girarIzquierda();
  } else if (strcmp(tipo, "girar_der") == 0) {
    girarDerecha();
  } else if (strcmp(tipo, "girar_grados") == 0) {
    float grados = accion["grados"] | 0.0f;
    int velocidad = accion["velocidad"] | 50;
    girarGrados(grados, velocidad);
  } else if (strcmp(tipo, "detener") == 0) {
    detener(true);
  }
}

// Una secuencia se corta si un movimiento falló o se bloqueó por pared.
static bool debeCortarSecuencia() {
  return huboFalloTraccion() || huboBloqueoPared();
}

void enviarJSON(){
  // Enviar JSON cada 150 ms
  static unsigned long ultimoEnvio = 0;
  if (millis() - ultimoEnvio >= 150) {
    ultimoEnvio = millis();
    enviarTelemetriaJson(
      obtenerDistanciaIzqMm(),
      obtenerDistanciaFrenteMm(),
      obtenerDistanciaDerMm(),
      obtenerPulsosIzq(),
      obtenerPulsosDer(),
      obtenerEstadoSensores(),
      huboFalloTraccion(),
      lecturaIzqReciente(),
      lecturaDerReciente(),
      ultimaLecturaFrenteValida(),
      huboBloqueoPared()
    );
  }
}

void recibirJSON(){
  // Leer y parsear JSON recibido desde JS
  if (!hayComandoNuevo()) return;

  String raw = obtenerUltimoComandoJson();
  JsonDocument cmd;
  DeserializationError err = deserializeJson(cmd, raw);
  if (err) return;

  const char* accion = cmd["accion"] | "";
  long id = cmd["id"] | -1;

  // Parada: se limpia la bandera que pudo dejar el callback del WebSocket.
  if (strcmp(accion, "detener") == 0) {
    limpiarParadaEmergencia();
    detener(true);
    registrarAccionEjecutada(id, "detener");
    return;
  }

  // Secuencia: lista de primitivas ejecutadas en orden, con un solo ack.
  if (strcmp(accion, "secuencia") == 0) {
    JsonArray acciones = cmd["acciones"].as<JsonArray>();
    const char* ultima = "secuencia";

    for (JsonObjectConst paso : acciones) {
      if (debeCortarSecuencia() || paradaEmergenciaSolicitada()) break;
      ejecutarAccion(paso);
      const char* tipo = paso["accion"] | "";
      if (tipo[0] != '\0') ultima = tipo;
    }

    registrarAccionEjecutada(id, ultima);
    return;
  }

  // Acción manual suelta.
  ejecutarAccion(cmd.as<JsonObjectConst>());
  registrarAccionEjecutada(id, accion);
}

void setup() {
  Serial.begin(115200);
  inicializarOTA();       // Levanta el WiFi AP y ArduinoOTA
  inicializarSensores();  // El estado se publica por WebSocket
  inicializarTraccion(true); // true: usa los ToF para centrarse en la casilla
  inicializarWebSocket(); // Reutiliza la red ya activa
  activarHardware();      // Deja el driver armado con los motores detenidos
}

void loop() {
  manejarOTA();
  actualizarWebSocket();
  actualizarSensores();
  actualizarRampaPwm();

  enviarJSON();
  recibirJSON();
}
