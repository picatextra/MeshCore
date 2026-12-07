#include "target.h"

#include <Arduino.h>
#include <helpers/ArduinoHelpers.h>

#ifdef ENV_INCLUDE_GPS
#include <helpers/sensors/MicroNMEALocationProvider.h>
#endif

T114Board board;

#if defined(P_LORA_SCLK)
RADIO_CLASS radio = new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY, SPI);
#else
RADIO_CLASS radio = new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY);
#endif

WRAPPER_CLASS radio_driver(radio, board);

VolatileRTCClock fallback_clock;
AutoDiscoverRTCClock rtc_clock(fallback_clock);

#if ENV_INCLUDE_GPS && defined(GPS_UBX)
// u-blox M10 module in UBX mode (e.g. HGLRC M100 Mini). GPS_UBX_PIN_TX (module TX,
// into the CPU) and GPS_UBX_PIN_RX (module RX) default to the GPS connector.
#include <helpers/sensors/UbxLocationProvider.h>
#ifndef GPS_UBX_PIN_TX
  #define GPS_UBX_PIN_TX PIN_GPS_TX
#endif
#ifndef GPS_UBX_PIN_RX
  #define GPS_UBX_PIN_RX PIN_GPS_RX
#endif
UbxGpsDriver gps_driver(Serial1, GPS_UBX_PIN_TX, GPS_UBX_PIN_RX);
UbxLocationProvider nmea(gps_driver, &rtc_clock);
EnvironmentSensorManager sensors = EnvironmentSensorManager(nmea);
#elif ENV_INCLUDE_GPS
#include <helpers/sensors/MicroNMEALocationProvider.h>
NmeaGpsDriver gps_driver(Serial1);
MicroNMEALocationProvider nmea(gps_driver, &rtc_clock);
EnvironmentSensorManager sensors = EnvironmentSensorManager(nmea);
#else
EnvironmentSensorManager sensors;
#endif

#ifdef DISPLAY_CLASS
DISPLAY_CLASS display;
MomentaryButton user_btn(PIN_USER_BTN, 1000, true);
UITask ui_task(&board, &display);
#endif

bool radio_init() {
  rtc_clock.begin(Wire);

#if defined(P_LORA_SCLK)
  return radio.std_init(&SPI);
#else
  return radio.std_init();
#endif
}

mesh::LocalIdentity radio_new_identity() {
  RadioNoiseListener rng(radio);
  return mesh::LocalIdentity(&rng); // create new random identity
}
