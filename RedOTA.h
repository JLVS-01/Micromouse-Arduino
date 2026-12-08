#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>

void inicializarOTA(const char* ssid = "ESP32-AP",
                    const char* passwordAP = "12345678",
                    const char* hostname = "micromouse-esp32",
                    const char* passwordOTA = "12345678");
void manejarOTA();