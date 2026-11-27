#include <Arduino.h>
#include "target.h"

// Global constructors call millis() before the SDK clocks SYSRTC, which bus faults.
extern "C" uint32_t __real_millis();
extern "C" uint32_t __wrap_millis() {
  return (CMU->CLKEN0 & CMU_CLKEN0_SYSRTC0) ? __real_millis() : 0;
}

MG24Board board;

RADIO_CLASS radio = new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY);

WRAPPER_CLASS radio_driver(radio, board);

// D4/D5 drive the radio, so there is no I2C RTC
VolatileRTCClock rtc_clock;
SensorManager sensors;

// NiceRF LoRa2021F33-2G4: DIO5 2G4 LNA, DIO6 sub-GHz TXEN, DIO7 2G4 PA power, DIO8 2G4 TXEN.
// Sub-GHz only, so the 2G4 front end stays off.
static const uint32_t rfswitch_dios[Module::RFSWITCH_MAX_PINS] = {
  RADIOLIB_LR2021_DIO5, RADIOLIB_LR2021_DIO6, RADIOLIB_LR2021_DIO7, RADIOLIB_LR2021_DIO8, RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table[] = {
  //                    DIO5  DIO6  DIO7 DIO8
  { LR2021::MODE_STBY,  { LOW, LOW,  LOW, LOW } },
  { LR2021::MODE_RX,    { LOW, LOW,  LOW, LOW } },
  { LR2021::MODE_TX,    { LOW, HIGH, LOW, LOW } },
  { LR2021::MODE_RX_HF, { LOW, LOW,  LOW, LOW } },
  { LR2021::MODE_TX_HF, { LOW, LOW,  LOW, LOW } },
  END_OF_MODE_TABLE,
};

bool radio_init() {
  if (!radio.std_init()) return false;
  radio.setRfSwitchTable(rfswitch_dios, rfswitch_table);
  return true;
}

mesh::LocalIdentity radio_new_identity() {
  RadioNoiseListener rng(radio);
  return mesh::LocalIdentity(&rng);
}
