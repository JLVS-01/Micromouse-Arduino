#include "RedWebSocket.h"
#include "Traccion.h"

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");

static volatile bool nuevoComando = false;
static String ultimoComando = "";

// Ack del último comando ejecutado, para que la app sepa cuándo terminó.
static long ultimoIdEjecutado = -1;
static char ultimaAccionEjecutada[24] = "";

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

      // Parada de emergencia: se atiende aquí porque el loop está
      // bloqueado mientras se ejecuta un movimiento. No hace falta
      // parsear todo el JSON para detectar esta acción.
      if (mensaje.indexOf("\"detener\"") >= 0) {
        solicitarParadaEmergencia();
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
                         uint8_t estadoSensores, bool falloTraccion,
                         bool izqReciente, bool derReciente, bool frenteValida,
                         bool bloqueado) {
  if (ws.count() == 0) return;

  JsonDocument doc;
  doc["izqMm"] = izqMm;
  doc["frenteMm"] = frenteMm;
  doc["derMm"] = derMm;
  doc["pulsosIzq"] = pulsosIzq;
  doc["pulsosDer"] = pulsosDer;
  doc["estadoSensores"] = estadoSensores;
  doc["sensoresOk"] = (estadoSensores == 0x07);
  doc["izqReciente"] = izqReciente;
  doc["derReciente"] = derReciente;
  doc["frenteValida"] = frenteValida;
  doc["falloTraccion"] = falloTraccion;
  doc["bloqueado"] = bloqueado;
  doc["ultimoId"] = ultimoIdEjecutado;
  doc["ultimaAccion"] = ultimaAccionEjecutada;

  String salida;
  serializeJson(doc, salida);
  ws.textAll(salida);
}

void registrarAccionEjecutada(long id, const char* accion) {
  ultimoIdEjecutado = id;
  if (accion == nullptr) accion = "";
  strncpy(ultimaAccionEjecutada, accion, sizeof(ultimaAccionEjecutada) - 1);
  ultimaAccionEjecutada[sizeof(ultimaAccionEjecutada) - 1] = '\0';
}

bool hayComandoNuevo() {
  return nuevoComando;
}

String obtenerUltimoComandoJson() {
  nuevoComando = false;
  return ultimoComando;
}
