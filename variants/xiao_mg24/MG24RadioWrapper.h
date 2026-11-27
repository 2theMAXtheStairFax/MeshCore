#pragma once

#include <helpers/radiolib/CustomLR2021Wrapper.h>
#include "MG24Board.h"

// Reports radio activity to the status LED.
class MG24RadioWrapper : public CustomLR2021Wrapper {
  MG24Board& _led_board;

public:
  MG24RadioWrapper(CustomLR2021& radio, MG24Board& board)
    : CustomLR2021Wrapper(radio, board), _led_board(board) { }

  int recvRaw(uint8_t* bytes, int sz) override {
    int len = CustomLR2021Wrapper::recvRaw(bytes, sz);
    if (len > 0) _led_board.onPacketReceived();
    return len;
  }

  void loop() override {
    CustomLR2021Wrapper::loop();
    _led_board.updateLed();
  }
};
