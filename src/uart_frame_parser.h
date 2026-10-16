#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Legacy UART: AA 55 + payload + payload XOR. Sliding resynchronization retains
// embedded headers after a dropped/corrupt byte; timeout never flushes the UART.
template<size_t N>
class UartFrameParser {
  static_assert(N >= 4, "UART frame too small");
public:
  bool push(uint8_t byte, uint32_t now) {
    expire(now);
    ++bytes;
    last_byte_ = now;
    if (used_ == N) { memmove(buffer_, buffer_ + 1, --used_); }
    buffer_[used_++] = byte;
    align();
    if (used_ != N) return false;
    uint8_t checksum = 0;
    for (size_t i = 2; i < N - 1; ++i) checksum ^= buffer_[i];
    if (checksum == buffer_[N - 1]) {
      memcpy(frame_, buffer_, N);
      used_ = 0;
      return true;
    }
    ++checksum_errors;
    memmove(buffer_, buffer_ + 1, --used_);
    align();
    return false;
  }
  void expire(uint32_t now) {
    if (used_ && static_cast<uint32_t>(now - last_byte_) > 50) {
      used_ = 0;
      ++partial_timeouts;
    }
  }
  const uint8_t *data() const { return frame_; }
  uint32_t bytes = 0, checksum_errors = 0, sync_errors = 0, partial_timeouts = 0;
private:
  void align() {
    while (used_ && (buffer_[0] != 0xAA || (used_ > 1 && buffer_[1] != 0x55))) {
      memmove(buffer_, buffer_ + 1, --used_);
      ++sync_errors;
    }
  }
  uint8_t buffer_[N] = {}, frame_[N] = {};
  size_t used_ = 0;
  uint32_t last_byte_ = 0;
};
