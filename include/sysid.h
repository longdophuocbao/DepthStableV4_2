#ifndef SYSID_H
#define SYSID_H

#include <Arduino.h>
#include "config.h"

// Trạng thái chế độ SysID: 0: off/manual, 3: chirp, 4: prbs, 5: aprbs, 6: step
extern int g_sysid_mode;
extern float g_sysid_p1, g_sysid_p2, g_sysid_p3, g_sysid_p4, g_sysid_p5;
extern uint32_t g_sysid_start_time;
extern uint32_t g_sysid_last_clock_time;
extern uint16_t g_sysid_prbs_state;
extern float g_sysid_current_pwm;
extern bool g_sysid_running;

// Hàm khởi tạo/cài đặt nếu cần
void initSysID();

// Nhận và bóc tách các lệnh SysID từ Serial (nếu byte đầu tiên là 0x5C)
void parseSysIDSerialCommand();

// Cập nhật tín hiệu quét SysID (Chirp, PRBS, APRBS, Step) và điều khiển động cơ trong vòng lặp chính
void updateSysIDLoop();

// Gửi gói tin telemetry SysID 12-byte lên Web Dashboard nếu đang chạy quét
void sendSysIDTelemetryIfNeeded(float current_angle);

#endif // SYSID_H
