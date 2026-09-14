#ifndef SERIAL_PACKETS_H
#define SERIAL_PACKETS_H

#include <Arduino.h>

// Cấu trúc gói tin nhị phân gửi lên PC (20 bytes)
struct __attribute__((__packed__)) SensorPacket
{
    uint8_t header1 = 0xAA;
    uint8_t header2 = 0x55;
    int32_t ch0;         // Lifting Arm (WDD35D)
    int32_t ch1;         // Tailboard (Linear 1)
    int32_t ch2;         // Depth (Linear 2)
    int32_t ch3;         // Motor Velocity (Linear 3/PLS)
    uint8_t limitStatus; // Trạng thái giới hạn (Bit 0: Fwd, Bit 1: Rev)
    uint8_t checksum;
};

// Cấu trúc gói tin Telemetry gửi lên PC (60 bytes)
struct __attribute__((__packed__)) ControllerTelemetryPacket
{
    uint8_t header1 = 0xAA;
    uint8_t header2 = 0x56; // 0x56 dùng phân biệt gói telemetry ĐK
    float setpoint;
    float liftingangle;
    float y_pred;
    float e;
    float de;
    float de_raw; // Đạo hàm sai số trước lọc
    float s;
    float u;
    float u_eq;
    float u_sw;
    float u_sw_i;
    float estimate_depth;
    float tailangle;
    float sp_raw;
    uint8_t limitStatus;
    uint8_t checksum;
};

// Cấu trúc gói tin cấu hình nhận từ PC (89 bytes)
struct __attribute__((__packed__)) ControllerParamsPacket
{
    uint8_t header1 = 0xAA;
    uint8_t header2 = 0x57; // 0x57 dùng cho gói thông số bộ điều khiển gửi lên PC
    float depth_target;
    float Kp;
    float Ki;
    float Kd;
    float K1;
    float K2;
    float K;
    float tau1;
    float L;
    float alpha_manual;
    float sp_amp;
    float sp_freq;
    float u_direct;
    float offsetCh0;
    float offsetCh1;
    float userOffsetCh0;
    float userOffsetCh1;
    float fc_lift;
    float fc_tail;
    float fc_de;
    float fc_ref;
    uint8_t mode;
    uint8_t run_state;
    uint8_t checksum;
};

struct __attribute__((__packed__)) ControllerConfigPacket
{
    float depth_target;
    float Kp;
    float Ki;
    float Kd;
    float K1;
    float K2;
    float K;
    float tau1;
    float L;
    float alpha_manual;
    float sp_amp;
    float sp_freq;
    float u_direct;
    float offsetCh0;
    float offsetCh1;
    float userOffsetCh0;
    float userOffsetCh1;
    float fc_lift;
    float fc_tail;
    float fc_de;
    float fc_ref;
    uint8_t mode;
    uint8_t run_state;
};

inline uint8_t calculateChecksum(SensorPacket &packet)
{
    uint8_t *ptr = (uint8_t *)&packet;
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(SensorPacket) - 1; i++)
    {
        sum += ptr[i];
    }
    return sum;
}

inline uint8_t calculateChecksumTelemetry(ControllerTelemetryPacket &packet)
{
    uint8_t *ptr = (uint8_t *)&packet;
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(ControllerTelemetryPacket) - 1; i++)
    {
        sum += ptr[i];
    }
    return sum;
}

inline uint8_t calculateChecksumParams(ControllerParamsPacket &packet)
{
    uint8_t *ptr = (uint8_t *)&packet;
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(ControllerParamsPacket) - 1; i++)
    {
        sum += ptr[i];
    }
    return sum;
}

// Cấu trúc gói tin telemetry cho bảng điều khiển GateWifiButton_2 (155 bytes)
struct __attribute__((__packed__)) SerialTelemetry
{
    uint8_t head1 = 0xAA;
    uint8_t head2 = 0x55;
    float values[38];
    uint8_t checksum;
};

// Cấu trúc gói tin lệnh từ bảng điều khiển GateWifiButton_2 (79 bytes)
struct __attribute__((__packed__)) SerialCommand
{
    uint8_t head1 = 0xAA;
    uint8_t head2 = 0x55;
    float values[19];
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
