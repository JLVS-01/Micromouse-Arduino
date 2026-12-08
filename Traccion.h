#pragma once
#include <Arduino.h>

// ==========================================
// PINES TB6612FNG
// ==========================================
extern const int PIN_PWMA;
extern const int PIN_AIN1;
extern const int PIN_AIN2;

extern const int PIN_PWMB;
extern const int PIN_BIN1;
extern const int PIN_BIN2;

// ==========================================
// PINES ENCODERS (MOTORES N20)
// ==========================================
extern const int PIN_ENC_IZQ_A;
extern const int PIN_ENC_IZQ_B;
extern const int PIN_ENC_DER_A;
extern const int PIN_ENC_DER_B;

// ==========================================
// PARÁMETROS MECÁNICOS Y DE RAMPA PWM
// ==========================================
extern const float DIAMETRO_RUEDA_MM;
extern const float DISTANCIA_RUEDAS_MM;
extern const float PULSOS_POR_REVOLUCION;

extern const int PASO_RAMPA_PWM;
extern const unsigned long INTERVALO_RAMPA_MS;

// ==========================================
// INTERFAZ DE TRACCIÓN
// ==========================================
// usarSensores = true -> corrige la trayectoria con los ToF laterales
// para mantener el robot centrado en la casilla.
// Requiere que inicializarSensores() se haya llamado antes.
void inicializarTraccion(bool usarSensores = false);
void activarHardware();
void desactivarHardware();
void detener(bool suavizado = true);

void actualizarRampaPwm();
void esperarFinRampa(unsigned long timeoutMs = 600);
void establecerVelocidadMotores(int velIzq, int velDer); // Rango: -255 a 255

void reiniciarEncoders();
long obtenerPulsosIzq();
long obtenerPulsosDer();
bool huboFalloTraccion();

void avanzarMilimetros(float distanciaMm, int velocidadBase = 130);
void girarGrados(float anguloGrados, int velocidadBase = 110);

void avanzar();
void girarDerecha();
void girarIzquierda();
void voltearAtras();