// sensor + display module
#pragma once
#include <Arduino.h>

extern float warnTemp;
extern float tripTemp;

void sensorBegin();
void sensorUpdate();
float getTemp(int ch);
bool sensorFault(int ch);
bool isOverheat(int ch);
bool isWarning(int ch);
void setTripDisplay(int ch, bool ttripped);
