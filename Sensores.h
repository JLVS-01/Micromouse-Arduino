#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

// ==========================================
// PINES I2C Y XSHUT (AJUSTA SEGÚN TU CABLEADO)
// ==========================================
extern const int PIN_I2C_SDA;
extern const int PIN_I2C_SCL;

extern const int PIN_XSHUT_IZQ;
extern const int PIN_XSHUT_FRENTE;
extern const int PIN_XSHUT_DER;

// Direcciones I2C asignadas a cada sensor
extern const uint8_t DIR_TOF_IZQ;
extern const uint8_t DIR_TOF_FRENTE;
extern const uint8_t DIR_TOF_DER;

// ==========================================
// INTERFAZ DE SENSORES
// ==========================================
bool inicializarSensores();
void actualizarSensores();

uint16_t obtenerDistanciaIzqMm();
uint16_t obtenerDistanciaFrenteMm();
uint16_t obtenerDistanciaDerMm();
uint8_t obtenerEstadoSensores();

// Frescura de lecturas (para distinguir pared real de valor retenido)
bool lecturaIzqReciente();
bool lecturaDerReciente();
bool ultimaLecturaFrenteValida();

bool hayParedIzq(uint16_t umbralMm = 120);
bool hayParedFrente(uint16_t umbralMm = 120);
bool hayParedDer(uint16_t umbralMm = 120);