#pragma once

#include <Arduino.h>
#include <stdarg.h>

// For cores whose Print class has no printf().
__attribute__((format(printf, 2, 3)))
inline void printFormat(Print& out, const char* fmt, ...) {
  char buf[160];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  out.print(buf);
}
