#include "PIDController.h"

#include <stdint.h>
#include "definitions.h"
#include "Memory.h"
#include "esp_log.h"
#include "esp_timer.h"

extern controlPackage control_package;

// Ordem (kP, kI, kD) — alinhada com PIDController.h
PIDCONTROLLER::PIDCONTROLLER(float _kP, float _kI, float _kD)
{
  kP = _kP;
  kI = _kI;
  kD = _kD;
  error           = 0;
  previousReading = 0;
  reading         = 0;
  P = I = D       = 0;
  goal            = 0;
  lastTime        = 0;
}

PIDCONTROLLER::PIDCONTROLLER()
{
  kP = kI = kD    = 0;
  error           = 0;
  previousReading = 0;
  reading         = 0;
  P = I = D       = 0;
  goal            = 0;
  lastTime        = 0;
}

void PIDCONTROLLER::set_PID(float _kP, float _kI, float _kD)
{
  kP = _kP;
  kI = _kI;
  kD = _kD;

  control_package.KP = _kP;
  control_package.KI = _kI;
  control_package.KD = _kD;

  Memory mem;
  mem.open_handle();
  mem.update_memory(KP_Key, kP);
  mem.update_memory(KI_Key, kI);
  mem.update_memory(KD_Key, kD);
  mem.close_handle();
}

void PIDCONTROLLER::updateReading(float _reading)
{
  previousReading = reading;
  reading         = _reading;
}

void PIDCONTROLLER::setGoal(float _goal)
{
  goal = _goal;
}

void PIDCONTROLLER::updateTime(unsigned long int t)
{
  lastTime = t;
}

void PIDCONTROLLER::load_params()
{
  Memory mem;
  kP  = mem.read_memory(KP_Key);
  kI  = mem.read_memory(KI_Key);
  kD  = mem.read_memory(KD_Key);
  mem.close_handle();
  #ifdef DEBUG
    ESP_LOGI("PID", "P:%f I:%f D:%f", kP, kI, kD);
  #endif
}

float PIDCONTROLLER::control()
{
  float deltaT;
  float lastError = error;

  deltaT = lastTime;
  updateTime(esp_timer_get_time()); // microseconds
  deltaT = (lastTime - deltaT) / 1000000.0f;

  // Evita divisão por zero no primeiro ciclo
  if (deltaT <= 0.0f) return 0.0f;

  error = goal - reading;

  P  = kP * error;
  I += kI * error * deltaT;
  D  = kD * (error - lastError) / deltaT;

  return P + I + D;
}

float PIDCONTROLLER::goal_()
{
  return goal;
}