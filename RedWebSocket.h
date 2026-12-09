#pragma once
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

void inicializarWebSocket();
void actualizarWebSocket();

// Telemetría periódica. Incluye frescura de sensores, bloqueo por pared
// y el id/acción del último comando ejecutado (ack para la app).
void enviarTelemetriaJson(uint16_t izqMm, uint16_t frenteMm, uint16_t derMm,
                          long pulsosIzq, long pulsosDer,
                          uint8_t estadoSensores, bool falloTraccion,
                          bool izqReciente, bool derReciente, bool frenteValida,
                          bool bloqueado);

// La app llama (desde .ino) tras ejecutar una acción o secuencia.
void registrarAccionEjecutada(long id, const char* accion);

bool hayComandoNuevo();
String obtenerUltimoComandoJson();
