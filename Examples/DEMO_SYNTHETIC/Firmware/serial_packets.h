#ifndef SERIAL_PACKETS_H
#define SERIAL_PACKETS_H

#include <Arduino.h>

// ============================================================
// Giao tiếp Serial2 với bảng điều khiển GateWifiButton_2
// Header: 0xAA 0x55 | Checksum: XOR toàn bộ mảng values
// ============================================================

// Gói tin telemetry ESP32 → bảng điều khiển (23 bytes)
// Chỉ gửi những thông tin cần thiết để hiển thị
struct __attribute__((__packed__)) SerialTelemetry
{
    uint8_t head1 = 0xAA;
    uint8_t head2 = 0x55;
    float values[5]; // [0] mode, [1] estimate_depth, [2] lift_filtered, [3] tail_filtered, [4] depth_target
    uint8_t checksum;
};

// Gói tin lệnh bảng điều khiển → ESP32 (11 bytes)
// Chỉ nhận những thông tin cần để điều khiển
struct __attribute__((__packed__)) SerialCommand
{
    uint8_t head1 = 0xAA;
    uint8_t head2 = 0x55;
    float values[2]; // [0] mode, [1] target (AUTO: 5-150, MANUAL: 0-35, PWM: -150-150)
    uint8_t checksum;
};

inline uint8_t calculateChecksumXOR(uint8_t *data, size_t len)
{
    uint8_t checksum = 0;
    for (size_t i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }
    return checksum;
}

#endif
