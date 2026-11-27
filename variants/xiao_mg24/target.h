#pragma once

#define RADIOLIB_STATIC_ONLY 1
#include <RadioLib.h>
#include <helpers/radiolib/RadioLibWrappers.h>
#include "MG24RadioWrapper.h"
#include <helpers/ArduinoHelpers.h>
#include <helpers/SensorManager.h>
#include "MG24Board.h"

extern MG24Board board;
extern WRAPPER_CLASS radio_driver;
extern VolatileRTCClock rtc_clock;
extern SensorManager sensors;

bool radio_init();
mesh::LocalIdentity radio_new_identity();
