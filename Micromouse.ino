#include <Arduino.h>
#include <string.h>
#include <ArduinoJson.h>
#include "RedOTA.h"
#include "RedWebSocket.h"
#include "Traccion.h"
#include "Sensores.h"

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
      huboFalloTraccion()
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

  if (strcmp(accion, "avanzar") == 0) {
    avanzar();
  } else if (strcmp(accion, "retroceder") == 0) {
    avanzarMilimetros(-150.0f, 50);
  } else if (strcmp(accion, "girar_izq") == 0) {
    girarIzquierda();
  } else if (strcmp(accion, "girar_der") == 0) {
    girarDerecha();
  } else if (strcmp(accion, "detener") == 0) {
    detener(true);
  }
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