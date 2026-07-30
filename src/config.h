#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include <Protocentral_ADS1220.h>

// Định nghĩa chân CS và DRDY cho ADS1220
#define ADS1220_CS_PIN 5
#define ADS1220_DRDY_PIN 4

// // Định nghĩa chân điều khiển động cơ
// #define MOTOR_CONTROL_PIN 25
// #define MOTOR_DIR_PIN 26
// #define MOTOR_EN_PIN 27

// // Dải giới hạn PWM hoạt động thực tế
// #define MOTOR_MIN_PWM_ACTIVE 244
// #define MOTOR_MAX_PWM_ACTIVE 255

// H-bridge: 2 kênh PWM độc lập
#define PIN_MOTOR_IN1 25 // chân PWM kênh thuận
#define PIN_MOTOR_IN2 26 // chân PWM kênh nghịch

#define PWM_FREQ_HZ 20000
#define PWM_BITS 10
#define PWM_MAX_ABS 0.95f

// Chân công tắc giới hạn hành trình
#define LIMIT_SWITCH_FWD_PIN 33
#define LIMIT_SWITCH_REV_PIN 32

// Chân ngắt đọc vận tốc động cơ từ driver (3 xung/vòng quay điện).
// Sử dụng GPIO 13 để hỗ trợ điện trở pull-up nội bộ (INPUT_PULLUP) phòng trường hợp ngõ ra driver là Open-Collector.
#define MOTOR_SPEED_INT_PIN 13

// Cấu hình sử dụng giao tiếp Serial với Web Dashboard (data/index.html)
#define USE_WEB_DASHBOARD

// Cấu hình sử dụng cổng Serial2 giao tiếp với bảng điều khiển GateWifiButton_2
// #define USE_SERIAL2_PANEL

#ifdef USE_SERIAL2_PANEL
// Định nghĩa chân UART2 để giao tiếp với GateWifiButton_2 panel
#define RXD2_PIN 16
#define TXD2_PIN 17
#endif

// ==================== CẤU HÌNH NẠP CODE KHÔNG DÂY (OTA) ====================
// #define USE_OTA

#ifdef USE_OTA
// Chế độ Wi-Fi:
// - Định nghĩa OTA_WIFI_AP_MODE để ESP32 tự phát Access Point (phù hợp khi mang ra đồng ruộng)
// - Comment lại để ESP32 kết nối vào mạng Wi-Fi của nhà/xưởng (Station mode)
#define OTA_WIFI_AP_MODE

#ifdef OTA_WIFI_AP_MODE
  #define OTA_AP_SSID "Tractor_AP_OTA"
  #define OTA_AP_PASSWORD "12345678" // Mật khẩu tối thiểu 8 ký tự
#else
  #define OTA_WIFI_SSID "Ten_Wifi_Cua_Ban"
  #define OTA_WIFI_PASSWORD "Mat_Khau_Wifi_Cua_Ban"
#endif
#endif

// Giới hạn tỷ lệ quy đổi vật lý của cảm biến (Sensor scale limits)
#define SENSOR_LIMIT_CH0 345.0f   // Góc tay nâng (0 - 40 độ)
#define SENSOR_LIMIT_CH1 250.0f   // Góc tấm chắn bùn sau (0 - 40 độ)
#define SENSOR_LIMIT_CH2 250.0f  // Độ sâu cày xới cảm biến tuyến tính (0 - 100%)
#define SENSOR_LIMIT_CH3 60000.0f // Vòng tua động cơ (0 - 60000 RPM)

// Cấu hình đảo chiều kênh cảm biến
#define REVERSE_CH0 1
#define REVERSE_CH1 0
#define REVERSE_CH2 1
#define REVERSE_CH3 0

// Khai báo đối tượng ADS1220 dùng chung
extern Protocentral_ADS1220 ads1220;

#endif
