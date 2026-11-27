#pragma once

#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>

// The core's UART driver holds only 32 bytes (under 3ms at 115200) and is only
// drained when polled. A 1ms task keeps it empty. It must be the sole reader.
class BufferedSerial : public Stream {
  static const uint16_t SIZE = 512;   // power of two
  static const uint16_t STACK_WORDS = 256;

  decltype(Serial)& _port;
  uint8_t _buf[SIZE];
  volatile uint16_t _head = 0, _tail = 0;
  StaticTask_t _task;
  StackType_t _stack[STACK_WORDS];

  static void drain(void* arg) {
    BufferedSerial& self = *static_cast<BufferedSerial*>(arg);
    for (;;) {
      while ((uint16_t)(self._head - self._tail) < SIZE && self._port.available()) {
        self._buf[self._head % SIZE] = self._port.read();
        self._head = self._head + 1;
      }
      vTaskDelay(1);
    }
  }

public:
  BufferedSerial(decltype(Serial)& port) : _port(port) { }

  // call after the port's begin()
  void begin() {
    xTaskCreateStatic(drain, "uart_rx", STACK_WORDS, this, 2, _stack, &_task);
  }

  int available() override { return (uint16_t)(_head - _tail); }
  int peek() override { return available() ? _buf[_tail % SIZE] : -1; }
  int read() override {
    if (!available()) return -1;
    uint8_t c = _buf[_tail % SIZE];
    _tail = _tail + 1;
    return c;
  }
  size_t write(uint8_t c) override { return _port.write(c); }
  size_t write(const uint8_t* data, size_t len) override { return _port.write(data, len); }
  void flush() override { _port.flush(); }
};
