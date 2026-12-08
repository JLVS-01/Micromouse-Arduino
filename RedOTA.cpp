#include "RedOTA.h"

void inicializarOTA(const char* ssid,
                    const char* passwordAP,
                    const char* hostname,
                    const char* passwordOTA) {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, passwordAP);

  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP()); // Normalmente 192.168.4.1

  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.setPassword(passwordOTA);

  ArduinoOTA.onStart([]() {
    Serial.println("Iniciando actualizacion OTA...");
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("\nActualizacion OTA completada. Reiniciando...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("Progreso OTA: %u%%\r", (progress * 100) / total);
  });

  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("Error OTA [%u]\n", error);
  });

  ArduinoOTA.begin();
  Serial.println("OTA listo para recibir codigo desde Arduino IDE.");
}

void manejarOTA() {
  ArduinoOTA.handle();
}