#pragma once

#include <Arduino.h>
#include <MeshCore.h>

#define LED_HEARTBEAT_MILLIS  4000
#define LED_BLINK_MILLIS        50
#define LED_RX_PHASE_MILLIS     80

// Yellow user LED: solid on TX, double flash on RX, short heartbeat when idle.
class MG24Board : public mesh::MainBoard {
  uint32_t _rx_at = 0;
  bool _rx_flashing = false;
  bool _transmitting = false;

  void setLed(bool on) {
    digitalWrite(LED_BUILTIN, on ? LED_BUILTIN_ACTIVE : LED_BUILTIN_INACTIVE);
  }

public:
  void begin() {
    pinMode(LED_BUILTIN, OUTPUT);
    setLed(false);
    pinMode(PIN_USER_BTN, INPUT_PULLUP);
#ifdef BLE_PIN_CODE
    // 2.4GHz antenna switch: power it and select the onboard antenna
    pinMode(PB5, OUTPUT);
    digitalWrite(PB5, HIGH);
    pinMode(PB4, OUTPUT);
    digitalWrite(PB4, LOW);
#endif
    pinMode(PIN_LORA_CE, OUTPUT);
    digitalWrite(PIN_LORA_CE, HIGH);   // radio module LDO enable
    delay(10);
  }

  void onBeforeTransmit() override {
    _transmitting = true;
    setLed(true);
  }
  void onAfterTransmit() override {
    _transmitting = false;
    setLed(false);
  }
  void onPacketReceived() {
    _rx_flashing = true;
    _rx_at = millis();
  }

  void updateLed() {
    if (_transmitting) return;
    uint32_t now = millis();
    if (_rx_flashing) {
      uint32_t phase = (now - _rx_at) / LED_RX_PHASE_MILLIS;
      if (phase < 4) {
        setLed((phase & 1) == 0);
        return;
      }
      _rx_flashing = false;
    }
    setLed(now % LED_HEARTBEAT_MILLIS < LED_BLINK_MILLIS);
  }

  // carrier is powered from 5V, no battery sense
  uint16_t getBattMilliVolts() override { return 0; }
  float getMCUTemperature() override { return getCPUTemp(); }
  const char* getManufacturerName() const override { return "Seeed XIAO MG24"; }
  uint8_t getStartupReason() const override { return BD_STARTUP_NORMAL; }
  void reboot() override { systemReset(); }
};
