#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ble_remote {
void begin();
char take();

// Nordic UART: single ASCII keys or Bluefruit Control Pad press packets.
inline char decode(const uint8_t* p, size_t n) {
  if (n == 5 && p[0]=='!' && p[1]=='B' && p[2]>='1' && p[2]<='8' && p[3]=='1') {
    if (uint8_t(p[0]+p[1]+p[2]+p[3]+p[4]) != 255) return 0;
    return "PXJKWSAD"[p[2]-'1'];
  }
  while (n && (p[n-1]=='\r' || p[n-1]=='\n')) --n;
  if (n != 1) return 0;
  char c = p[0];
  if (c >= 'a' && c <= 'z') c -= 'a'-'A';
  for (char key : "PXWSADJK+-!") if (c == key) return c;
  return 0;
}
}
