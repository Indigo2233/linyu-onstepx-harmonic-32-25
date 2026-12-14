#pragma once

#include <stddef.h>
#include <stdint.h>

struct RaDriveRun {
  uint16_t duration;
  bool high;
};

// GPIO39 has unequal rising and falling edge delays on the measured board.
// Reconstruct run lengths, then check the complete UART frame.
inline bool decodeRaDriveWaveform(RaDriveRun* runs, size_t count, uint8_t (&frame)[8], size_t& length) {
  length = 0;
  while (count && (runs->high || runs->duration <= 3)) {
    ++runs;
    --count;
  }
  size_t used = 0;
  for (size_t i = 0; i < count; ++i) {
    if (used && runs[used - 1].high == runs[i].high) {
      const unsigned duration = unsigned(runs[used - 1].duration) + runs[i].duration;
      if (duration > UINT16_MAX) return false;
      runs[used - 1].duration = duration;
    } else {
      runs[used++] = runs[i];
    }
  }
  for (size_t i = 1; i + 1 < used;) {
    if (runs[i].duration <= 3 && runs[i - 1].high == runs[i + 1].high) {
      const unsigned duration = unsigned(runs[i - 1].duration) + runs[i].duration + runs[i + 1].duration;
      if (duration > UINT16_MAX) return false;
      runs[i - 1].duration = duration;
      for (size_t j = i; j + 2 < used; ++j) runs[j] = runs[j + 2];
      used -= 2;
    } else {
      ++i;
    }
  }
  if (used && runs[used - 1].high && runs[used - 1].duration >= 3000) --used;

  for (uint8_t& byte : frame) byte = 0;
  unsigned bit = 0;
  for (size_t i = 0; i < used; ++i) {
    constexpr int baud = 9600;
    constexpr int bitScale = 1000000;
    const int adjusted = (int(runs[i].duration) + (runs[i].high ? -30 : 30)) * baud;
    const int span = (adjusted + bitScale / 2) / bitScale;
    const int error = adjusted - span * bitScale;
    if (span < 1 || error < -432000 || error > 432000 || bit + span > 80) return false;
    for (int k = 0; k < span; ++k, ++bit) {
      const unsigned offset = bit % 10;
      if (offset == 0 && runs[i].high) return false;
      if (offset == 9 && !runs[i].high) return false;
      if (offset > 0 && offset < 9 && runs[i].high) frame[bit / 10] |= 1U << (offset - 1);
    }
  }

  // The last high stop bit merges into line idle and hardware may omit that run.
  if (bit % 10 == 9 && used && !runs[used - 1].high) ++bit;
  if (bit == 0 || bit % 10 != 0) return false;
  length = bit / 10;
  return true;
}
