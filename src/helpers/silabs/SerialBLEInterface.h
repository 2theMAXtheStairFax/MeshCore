#pragma once

#include "../BaseSerialInterface.h"
#include <sl_bluetooth.h>

// Nordic UART service over the Silicon Labs BLE stack, with passkey pairing.
// Stack events arrive on the Bluetooth task, so shared state is guarded.
class SerialBLEInterface : public BaseSerialInterface {
  static const uint8_t FRAME_QUEUE_SIZE = 12;
  static const uint8_t NO_CONNECTION = 0xFF;

  struct Frame {
    uint8_t len;
    uint8_t buf[MAX_FRAME_SIZE];
  };

  struct FrameQueue {
    Frame frames[FRAME_QUEUE_SIZE];
    uint8_t head = 0, count = 0;

    bool push(const uint8_t* src, size_t len);
    void pop();
    const Frame& front() const { return frames[head]; }
    void clear() { head = count = 0; }
  };

  FrameQueue _send, _recv;
  char _name[48];
  uint32_t _pin = 0;
  bool _begun = false;
  bool _configured = false;
  bool _enabled = false;
  volatile bool _secured = false;
  volatile uint8_t _conn = NO_CONNECTION;
  uint8_t _adv_set = 0xFF;
  uint16_t _rx_char = 0, _tx_char = 0;
  unsigned long _retry_at = 0;

  void configure();
  void buildGattDb();
  void startAdvertising();

public:
  void begin(const char* prefix, char* name, uint32_t pin_code);
  void onEvent(sl_bt_msg_t* evt);

  void enable() override;
  void disable() override;
  bool isEnabled() const override { return _enabled; }
  bool isConnected() const override { return _secured; }
  bool isWriteBusy() const override { return _send.count >= FRAME_QUEUE_SIZE * 2 / 3; }
  size_t writeFrame(const uint8_t src[], size_t len) override;
  size_t checkRecvFrame(uint8_t dest[]) override;
};
