#include "RedWebSocket.h"

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

static volatile bool nuevoComando = false;
static String ultimoComando = "";

static void manejarEventoWs(AsyncWebSocket *servidor,
                            AsyncWebSocketClient *cliente,
                            AwsEventType tipo,
                            void *arg,
                            uint8_t *datos,
                            size_t len) {
  if (tipo == WS_EVT_CONNECT) {
    // Cliente conectado
  } else if (tipo == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      String mensaje = "";
      mensaje.reserve(len + 1);
      for (size_t i = 0; i < len; i++) {
        mensaje += (char)datos[i];
      }
      ultimoComando = mensaje;
      nuevoComando = true;
    }
  }
}

void inicializarWebSocket() {
  // Se asume que WiFi.softAP(...) y ArduinoOTA.begin() ya se iniciaron en tu módulo RedOTA
  ws.onEvent(manejarEventoWs);
  server.addHandler(&ws);
  server.begin();
}

void actualizarWebSocket() {
  ws.cleanupClients();
}

void enviarTelemetriaJson(uint16_t izqMm, uint16_t frenteMm, uint16_t derMm,
                         long pulsosIzq, long pulsosDer,
                         uint8_t estadoSensores, bool falloTraccion) {
  if (ws.count() == 0) return;

  JsonDocument doc;
  doc["izqMm"] = izqMm;
  doc["frenteMm"] = frenteMm;
  doc["derMm"] = derMm;
  doc["pulsosIzq"] = pulsosIzq;
  doc["pulsosDer"] = pulsosDer;
  doc["estadoSensores"] = estadoSensores;
  doc["sensoresOk"] = (estadoSensores == 0x07);
  doc["falloTraccion"] = falloTraccion;

  String salida;
  serializeJson(doc, salida);
  ws.textAll(salida);
}

bool hayComandoNuevo() {
  return nuevoComando;
}

String obtenerUltimoComandoJson() {
  nuevoComando = false;
  return ultimoComando;
}