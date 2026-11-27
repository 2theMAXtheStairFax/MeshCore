#pragma once

#include <Adafruit_LittleFS.h>

class InternalFileSystem : public Adafruit_LittleFS {
public:
  InternalFileSystem();

  // formats the region if it fails to mount
  bool begin();
};

extern InternalFileSystem InternalFS;
