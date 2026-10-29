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
  explicit UartFrameParser(uint8_t head2 = 0x55, uint8_t alternate = 0, size_t alternate_size = 0)
    : head2_(head2), alternate_(alternate), alternate_size_(alternate_size >= 4 && alternate_size <= N ? alternate_size : 0) {}
  bool push(uint8_t byte, uint32_t now) {
    expire(now);
    ++bytes;
    last_byte_ = now;
    if (used_ == N) { memmove(buffer_, buffer_ + 1, --used_); }
    buffer_[used_++] = byte;
    align();
    const size_t length = used_ > 1 && alternate_size_ && buffer_[1] == alternate_ ? alternate_size_ : N;
    if (used_ != length) return false;
    uint8_t checksum = 0;
    for (size_t i = 2; i < length - 1; ++i) checksum ^= buffer_[i];
    if (checksum == buffer_[length - 1]) {
      memcpy(frame_, buffer_, length);
      frame_size_ = length;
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
  size_t size() const { return frame_size_; }
  uint32_t bytes = 0, checksum_errors = 0, sync_errors = 0, partial_timeouts = 0;
private:
  uint8_t head2_, alternate_;
  size_t alternate_size_, frame_size_ = 0;
  void align() {
    while (used_ && (buffer_[0] != 0xAA || (used_ > 1 && buffer_[1] != head2_ && !(alternate_size_ && buffer_[1] == alternate_)))) {
      memmove(buffer_, buffer_ + 1, --used_);
      ++sync_errors;
    }
  }
  uint8_t buffer_[N] = {}, frame_[N] = {};
  size_t used_ = 0;
  uint32_t last_byte_ = 0;
};
