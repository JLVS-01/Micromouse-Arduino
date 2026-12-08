#pragma once
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

void inicializarWebSocket();
void actualizarWebSocket();
void enviarTelemetriaJson(uint16_t izqMm, uint16_t frenteMm, uint16_t derMm,
                          long pulsosIzq, long pulsosDer,
                          uint8_t estadoSensores, bool falloTraccion);
bool hayComandoNuevo();
String obtenerUltimoComandoJson();