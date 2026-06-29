#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <Protocentral_ADS1220.h>

// Định nghĩa chân CS và DRDY cho ADS1220
#define ADS1220_CS_PIN 5
#define ADS1220_DRDY_PIN 4

// Định nghĩa chân điều khiển động cơ
#define MOTOR_CONTROL_PIN 25
#define MOTOR_DIR_PIN 26
#define MOTOR_EN_PIN 27

// Dải giới hạn PWM hoạt động thực tế
#define MOTOR_MIN_PWM_ACTIVE 244
#define MOTOR_MAX_PWM_ACTIVE 255

// Chân công tắc giới hạn hành trình
#define LIMIT_SWITCH_FWD_PIN 33
#define LIMIT_SWITCH_REV_PIN 32

// Giới hạn tỷ lệ quy đổi vật lý của cảm biến (Sensor scale limits)
#define SENSOR_LIMIT_CH0 345.0f   // Góc tay nâng (0 - 40 độ)
#define SENSOR_LIMIT_CH1 250.0f   // Góc tấm chắn bùn sau (0 - 40 độ)
#define SENSOR_LIMIT_CH2 250.0f  // Độ sâu cày xới cảm biến tuyến tính (0 - 100%)
#define SENSOR_LIMIT_CH3 60000.0f // Vòng tua động cơ (0 - 60000 RPM)

// Cấu hình đảo chiều kênh cảm biến
#define REVERSE_CH0 1
#define REVERSE_CH1 0
#define REVERSE_CH2 0
#define REVERSE_CH3 0

// Khai báo đối tượng ADS1220 dùng chung
extern Protocentral_ADS1220 ads1220;

#endif
