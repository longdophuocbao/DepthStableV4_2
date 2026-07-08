#include <Arduino.h>
#include <SPI.h>
#include <Protocentral_ADS1220.h>
#include "config.h"
#include "serial_packets.h"
#include "filters.h"
#include "model.h"
#include "controller.h"

#ifdef USE_OTA
#include <WiFi.h>
#include <ArduinoOTA.h>
#endif


// Khởi tạo đối tượng ADS1220
Protocentral_ADS1220 ads1220;

// Các biến toàn cục dùng chung cho Sensor & Serial tasks
SensorPacket latestPacket;
SemaphoreHandle_t packetMutex = NULL;
volatile bool triggerParamsSend = false; // Cờ yêu cầu gửi thông số cấu hình ngay lập tức

volatile bool limitFwdActive = false;
volatile bool limitRevActive = false;

volatile uint8_t currentSpeed = 0;
volatile uint8_t currentDir = 1;
volatile bool motorEnabledState = false;

// Các biến toàn cục dùng cho ngắt đo vận tốc động cơ
volatile uint32_t lastPulseTime = 0;
volatile uint32_t pulseInterval = 0;

// ISR cho đọc tốc độ động cơ từ driver (3 xung/vòng quay điện)
void IRAM_ATTR isrMotorSpeed()
{
    uint32_t now = micros();
    uint32_t diff = now - lastPulseTime;
    if (diff > 1000) // Bộ lọc nhiễu: bỏ qua các xung quá gần nhau (< 1ms, tương đương > 20,000 RPM)
    {
        pulseInterval = diff;
        lastPulseTime = now;
    }
}

// ISR cho công tắc hành trình Tiến (Up)
void IRAM_ATTR isrLimitFwd()
{
    limitFwdActive = (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
}

// ISR cho công tắc hành trình Lùi (Down)
void IRAM_ATTR isrLimitRev()
{
    limitRevActive = (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);
}

// Biến toàn cục cho SysID
int g_sysid_mode = 0; // 0: off/manual, 3: chirp, 4: prbs, 5: aprbs, 6: step
float g_sysid_p1 = 0, g_sysid_p2 = 0, g_sysid_p3 = 0, g_sysid_p4 = 0, g_sysid_p5 = 0;
uint32_t g_sysid_start_time = 0;
uint32_t g_sysid_last_clock_time = 0;
uint16_t g_sysid_prbs_state = 1;
float g_sysid_current_pwm = 0.0f;
bool g_sysid_running = false;

// Biến toàn cục cho APRBS (mode 5)
uint32_t g_sysid_aprbs_rand_state = 1;
uint8_t g_sysid_aprbs_hold_min = 1;
uint8_t g_sysid_aprbs_hold_max = 10;
uint32_t g_sysid_aprbs_current_hold_cycles = 0;
uint32_t g_sysid_aprbs_elapsed_cycles = 0;
float g_sysid_aprbs_current_amp = 0.0f;

float lcg_random_minus1_to_1() {
    g_sysid_aprbs_rand_state = g_sysid_aprbs_rand_state * 1664525 + 1013904223;
    return ((float)(g_sysid_aprbs_rand_state & 0xFFFF) / 65535.0f) * 2.0f - 1.0f;
}

uint32_t lcg_random_range(uint32_t min_val, uint32_t max_val) {
    if (min_val >= max_val) return min_val;
    g_sysid_aprbs_rand_state = g_sysid_aprbs_rand_state * 1664525 + 1013904223;
    return min_val + (g_sysid_aprbs_rand_state % (max_val - min_val + 1));
}

#ifdef USE_WEB_DASHBOARD
// Hàm đọc lệnh điều khiển động cơ từ cổng Serial (PC gửi xuống)
void readSerialCommand()
{
    while (Serial.available() > 0)
    {
        if (Serial.peek() == 0x5A)
        {
            if (Serial.available() >= 4)
            {
                Serial.read(); // Đọc bỏ byte start 0x5A
                uint8_t speed = Serial.read();
                uint8_t dir = Serial.read();
                uint8_t endMarker = Serial.read();

                if (endMarker == 0xA5)
                {
                    currentSpeed = speed;
                    currentDir = dir & 0x01; // Bit 0: Chiều quay
                    motorEnabledState = (dir & 0x02) != 0; // Bit 1: Trạng thái Enable động cơ

                    // Đọc trạng thái giới hạn hành trình (kết hợp flag ngắt và đọc chân)
                    bool fwdLimit = limitFwdActive || (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
                    bool revLimit = limitRevActive || (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);
                    limitFwdActive = fwdLimit;
                    limitRevActive = revLimit;

                    // Chỉ cho phép điều khiển thủ công từ Serial nếu Bộ điều khiển không hoạt động
                    if (!g_run_state)
                    {
                        if ((currentDir == 1 && fwdLimit) || (currentDir == 0 && revLimit))
                        {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                            ledcWrite(MOTOR_CONTROL_PIN, 255); // Dừng (mạch ngược)
#else
                            ledcWrite(0, 255);
#endif
                            digitalWrite(MOTOR_EN_PIN, LOW);
                        }
                        else
                        {
                            digitalWrite(MOTOR_DIR_PIN, currentDir ? LOW : HIGH);

                            if (motorEnabledState && currentSpeed > 0)
                            {
                                digitalWrite(MOTOR_EN_PIN, HIGH);
                            }
                            else
                            {
                                digitalWrite(MOTOR_EN_PIN, LOW);
                            }

                            uint8_t pin_pwm = 255;
                            if (currentSpeed > 0)
                            {
                                uint16_t range = MOTOR_MAX_PWM_ACTIVE - MOTOR_MIN_PWM_ACTIVE;
                                uint16_t active_duty = MOTOR_MIN_PWM_ACTIVE + ((uint32_t)(currentSpeed - 1) * range) / 254;
                                pin_pwm = 255 - active_duty;
                            }

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                            ledcWrite(MOTOR_CONTROL_PIN, pin_pwm);
#else
                            ledcWrite(0, pin_pwm);
#endif
                        }
                    }
                }
            }
            else
            {
                break; // Chờ nhận đủ 4 bytes
            }
        }
        else if (Serial.peek() == 0x5B)
        {
            // Nhận gói tin cấu hình bộ điều khiển (89 bytes)
            if (Serial.available() >= 89)
            {
                Serial.read(); // Bỏ đầu 0x5B
                ControllerConfigPacket cfg;
                Serial.readBytes((char *)&cfg, sizeof(ControllerConfigPacket));
                uint8_t checksum = Serial.read();
                uint8_t endMarker = Serial.read();

                // Tính checksum kiểm định
                uint8_t sum = 0x5B;
                uint8_t *ptr = (uint8_t *)&cfg;
                for (size_t i = 0; i < sizeof(ControllerConfigPacket); i++) {
                    sum += ptr[i];
                }
                
                if (checksum == (sum & 0xFF) && endMarker == 0xA5)
                {
                    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
                    {
                        g_depth_target = cfg.depth_target;
                        g_Kp = cfg.Kp;
                        g_Ki = cfg.Ki;
                        g_Kd = cfg.Kd;
                        g_K1 = cfg.K1;
                        g_K2 = cfg.K2;
                        g_K = cfg.K;
                        g_tau1 = cfg.tau1;
                        g_L = cfg.L;
                        g_alpha_manual = cfg.alpha_manual;
                        g_sp_amp = cfg.sp_amp;
                        g_sp_freq = cfg.sp_freq;
                        g_u_direct = cfg.u_direct;
                        g_offsetCh0 = cfg.offsetCh0;
                        g_offsetCh1 = cfg.offsetCh1;
                        g_userOffsetCh0 = cfg.userOffsetCh0;
                        g_userOffsetCh1 = cfg.userOffsetCh1;
                        g_fc_lifting = cfg.fc_lift;
                        g_fc_tailboard = cfg.fc_tail;
                        g_fc_de = cfg.fc_de;
                        g_omega_ref = cfg.fc_ref;
                        g_mode = cfg.mode;
                        g_run_state = (g_mode == 4) ? true : (cfg.run_state != 0);
                        
                        // Cập nhật lại các tham số tần số cắt bộ lọc động
                        filterLifting.reinit(g_fc_lifting, 500.0f);
                        filterTailboard.reinit(g_fc_tailboard, 500.0f);
                        filterAlpha_actual_dot.reinit(g_fc_de, 500.0f);
                        refFilter.reinit(g_omega_ref, 1.0f);

                        g_model_dirty = true;
                        xSemaphoreGive(g_mutex);
                        triggerParamsSend = true; // Yêu cầu gửi lại gói xác nhận tức thời
                    }
                }
            }
            else
            {
                break;
            }
        }
        else if (Serial.peek() == 0x5C)
        {
            // Nhận gói tin lệnh SysID (24 bytes)
            if (Serial.available() >= 24)
            {
                uint8_t buf[24];
                Serial.readBytes(buf, 24);
                
                if (buf[23] == 0xA5)
                {
                    uint8_t sum = 0;
                    for (int i = 0; i < 22; i++) {
                        sum += buf[i];
                    }
                    if (sum == buf[22])
                    {
                        uint8_t sysCmd = buf[1];
                        float p1, p2, p3, p4, p5;
                        memcpy(&p1, &buf[2], 4);
                        memcpy(&p2, &buf[6], 4);
                        memcpy(&p3, &buf[10], 4);
                        memcpy(&p4, &buf[14], 4);
                        memcpy(&p5, &buf[18], 4);
                        
                        if (!g_run_state) // Chỉ chạy SysID khi bộ điều khiển PID không hoạt động
                        {
                            if (sysCmd == 3) // Chirp
                            {
                                g_sysid_mode = 3;
                                g_sysid_p1 = p1;
                                g_sysid_p2 = p2;
                                g_sysid_p3 = p3;
                                g_sysid_p4 = p4;
                                g_sysid_p5 = p5;
                                g_sysid_start_time = millis();
                                g_sysid_running = true;
                            }
                            else if (sysCmd == 4) // PRBS
                            {
                                g_sysid_mode = 4;
                                g_sysid_p1 = p1;
                                g_sysid_p2 = p2;
                                g_sysid_p3 = p3;
                                g_sysid_p4 = p4;
                                g_sysid_p5 = p5;
                                g_sysid_prbs_state = (uint16_t)p5;
                                if (g_sysid_prbs_state == 0) g_sysid_prbs_state = 1;
                                g_sysid_start_time = millis();
                                g_sysid_last_clock_time = millis();
                                g_sysid_running = true;
                            }
                            else if (sysCmd == 5) // APRBS
                            {
                                g_sysid_mode = 5;
                                g_sysid_p1 = p1; // Max Amp
                                g_sysid_p2 = p2; // Deadzone
                                g_sysid_p3 = p3; // Clock period (ms)
                                g_sysid_p4 = p4; // Pack of hold_min and hold_max
                                g_sysid_p5 = p5; // Seed
                                
                                g_sysid_aprbs_rand_state = (uint32_t)p5;
                                if (g_sysid_aprbs_rand_state == 0) g_sysid_aprbs_rand_state = 1;
                                
                                uint16_t combined = (uint16_t)p4;
                                uint8_t hold_min = combined & 0xFF;
                                uint8_t hold_max = (combined >> 8) & 0xFF;
                                if (hold_min == 0) hold_min = 1;
                                if (hold_max < hold_min) hold_max = hold_min;
                                
                                g_sysid_aprbs_hold_min = hold_min;
                                g_sysid_aprbs_hold_max = hold_max;
                                
                                g_sysid_aprbs_current_hold_cycles = lcg_random_range(hold_min, hold_max);
                                g_sysid_aprbs_elapsed_cycles = 0;
                                g_sysid_aprbs_current_amp = lcg_random_minus1_to_1() * p1;
                                
                                g_sysid_start_time = millis();
                                g_sysid_last_clock_time = millis();
                                g_sysid_running = true;
                            }
                            else if (sysCmd == 6) // STEP
                            {
                                g_sysid_mode = 6;
                                g_sysid_p1 = p1; // Amplitude
                                g_sysid_p2 = p2; // Deadzone
                                g_sysid_p3 = p3; // Delay time (ms)
                                g_sysid_p4 = p4; // Duration time (ms)
                                g_sysid_p5 = p5; // Unused
                                g_sysid_start_time = millis();
                                g_sysid_running = true;
                            }
                            else if (sysCmd == 1 || sysCmd == 2) // Manual PWM / Test PWM
                            {
                                g_sysid_mode = 0;
                                g_sysid_running = false;
                                
                                float val = p1;
                                if (val > 1.0f) val = 1.0f;
                                if (val < -1.0f) val = -1.0f;
                                
                                int speed = abs(val * 255.0f);
                                if (speed > 255) speed = 255;
                                int dir = (val >= 0) ? 1 : 0;
                                
                                // Bỏ qua giới hạn hành trình khi test SysID hoặc xử lý thêm nếu cần
                                // Ở đây vẫn cho phép chạy cơ bản
                                digitalWrite(MOTOR_DIR_PIN, dir ? LOW : HIGH);
                                
                                if (speed > 0) {
                                    digitalWrite(MOTOR_EN_PIN, HIGH);
                                } else {
                                    digitalWrite(MOTOR_EN_PIN, LOW);
                                }
                                
                                uint8_t pin_pwm = 255;
                                if (speed > 0) {
                                    uint16_t range = MOTOR_MAX_PWM_ACTIVE - MOTOR_MIN_PWM_ACTIVE;
                                    uint16_t active_duty = MOTOR_MIN_PWM_ACTIVE + ((uint32_t)(speed) * range) / 255;
                                    pin_pwm = 255 - active_duty;
                                }
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                                ledcWrite(MOTOR_CONTROL_PIN, pin_pwm);
#else
                                ledcWrite(0, pin_pwm);
#endif
                            }
                            else if (sysCmd == 0) // Stop
                            {
                                g_sysid_mode = 0;
                                g_sysid_running = false;
                                g_sysid_current_pwm = 0;
                                
                                digitalWrite(MOTOR_EN_PIN, LOW);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                                ledcWrite(MOTOR_CONTROL_PIN, 255);
#else
                                ledcWrite(0, 255);
#endif
                            }
                        }
                    }
                }
            }
            else
            {
                break; // Chờ nhận đủ 24 bytes
            }
        }
        else
        {
            Serial.read(); // Byte rác
        }
    }
}
#endif

// ==================== TÁC VỤ DÀNH CHO CORE 0 (ĐỌC CẢM BIẾN & CHẠY BỘ ĐIỀU KHIỂN) ====================
void sensorReadTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // Chu kỳ 10ms (100Hz)

    for (;;)
    {
        // Đọc tuần tự các kênh từ ADS1220 ở chế độ Single-Ended (bỏ kênh 3 vì đã dùng ngắt đọc tốc độ)
        int32_t raw_ch0 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH0);
        int32_t raw_ch1 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH1);
        int32_t raw_ch2 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH2);

        // Tính toán tốc độ (RPM) từ ngắt ngoài đo tần số (3 xung / vòng quay điện)
        float rpm = 0.0f;
        uint32_t now_micros = micros();
        if (lastPulseTime != 0)
        {
            uint32_t time_since_last = now_micros - lastPulseTime;
            if (time_since_last > 500000) // Không có xung trong 500ms => Coi như dừng hẳn
            {
                rpm = 0.0f;
            }
            else
            {
                uint32_t interval = pulseInterval;
                // Nếu thời gian trôi qua từ xung cuối lớn hơn chu kỳ ghi nhận cuối,
                // ta dùng thời gian này để tính tốc độ giảm dần theo thời gian trôi qua.
                if (time_since_last > interval)
                {
                    interval = time_since_last;
                }
                
                if (interval > 0)
                {
                    // RPM = (Tần số * 60) / 3 = (1,000,000 / interval * 60) / 3 = 20,000,000 / interval
                    rpm = 20000000.0f / (float)interval;
                }
            }
        }

        // Lọc thông thấp bậc 1 (EMA) cho RPM để triệt tiêu các xung nhảy tức thời
        static float rpm_filtered = 0.0f;
        float alpha = 0.08f; // Hệ số lọc (càng nhỏ càng mịn, 0.08 nghĩa là phản hồi 95% sau 30 chu kỳ = 300ms)
        if (rpm == 0.0f)
        {
            rpm_filtered = 0.0f; // Về 0 ngay lập tức khi dừng hẳn
        }
        else
        {
            rpm_filtered = alpha * rpm + (1.0f - alpha) * rpm_filtered;
        }

        if (rpm_filtered < 0.0f) rpm_filtered = 0.0f;
        if (rpm_filtered > SENSOR_LIMIT_CH3) rpm_filtered = SENSOR_LIMIT_CH3;

        // Quy đổi ngược lại sang giá trị raw 24-bit tương tự ADC để đảm bảo tương thích với Web Dashboard
        int32_t raw_ch3 = (int32_t)((rpm_filtered / SENSOR_LIMIT_CH3) * 8388607.0f);

        // Giới hạn giá trị ADC [0, 8388607]
        if (raw_ch0 < 0) raw_ch0 = 0;
        if (raw_ch0 > 8388607) raw_ch0 = 8388607;
        if (raw_ch1 < 0) raw_ch1 = 0;
        if (raw_ch1 > 8388607) raw_ch1 = 8388607;
        if (raw_ch2 < 0) raw_ch2 = 0;
        if (raw_ch2 > 8388607) raw_ch2 = 8388607;
        if (raw_ch3 < 0) raw_ch3 = 0;
        if (raw_ch3 > 8388607) raw_ch3 = 8388607;

        // Đảo chiều cảm biến nếu cấu hình
#if REVERSE_CH0
        raw_ch0 = 8388607 - raw_ch0;
#endif
#if REVERSE_CH1
        raw_ch1 = 8388607 - raw_ch1;
#endif
#if REVERSE_CH2
        raw_ch2 = 8388607 - raw_ch2;
#endif
#if REVERSE_CH3
        raw_ch3 = 8388607 - raw_ch3;
#endif

        // Đóng gói dữ liệu tạm
        SensorPacket tempPacket;
        tempPacket.ch0 = raw_ch0;
        tempPacket.ch1 = raw_ch1;
        tempPacket.ch2 = raw_ch2;
        tempPacket.ch3 = raw_ch3;
        tempPacket.limitStatus = (limitFwdActive ? 0x01 : 0x00) | (limitRevActive ? 0x02 : 0x00);
        tempPacket.checksum = calculateChecksum(tempPacket);

        // Cập nhật an toàn vào biến dùng chung
        if (packetMutex != NULL && xSemaphoreTake(packetMutex, portMAX_DELAY) == pdTRUE)
        {
            latestPacket = tempPacket;
            xSemaphoreGive(packetMutex);
        }

        // Áp dụng offset hiệu chuẩn từ giao diện trước khi lọc
        float ch0_calibrated = (((float)(raw_ch0 - g_offsetCh0) / 8388607.0f) * SENSOR_LIMIT_CH0) + g_userOffsetCh0;
        float ch1_calibrated = (((float)(raw_ch1 - g_offsetCh1) / 8388607.0f) * SENSOR_LIMIT_CH1) + g_userOffsetCh1;

        // Serial.printf("Lifting angle: %.2f \n",ch0_calibrated );
        // Serial.printf("Tailboard angle: %.2f \n",ch1_calibrated );
        if (ch0_calibrated < 0.0f) ch0_calibrated = 0.0f;
        if (ch0_calibrated > SENSOR_LIMIT_CH0) ch0_calibrated = SENSOR_LIMIT_CH0;
        if (ch1_calibrated < 0.0f) ch1_calibrated = 0.0f;
        if (ch1_calibrated > SENSOR_LIMIT_CH1) ch1_calibrated = SENSOR_LIMIT_CH1;

        // Cập nhật bộ lọc tín hiệu cảm biến cho bộ điều khiển
        g_lifting_filtered = filterLifting.update(ch0_calibrated);
        g_tail_filtered = filterTailboard.update(ch1_calibrated);

        // Chạy vòng quét tính toán điều khiển ở Core 0 (tần số 100Hz)
        runController();

        // NẾU BỘ ĐIỀU KHIỂN KHÔNG CHẠY VÀ ĐANG BẬT SYSID (CHIRP/PRBS/APRBS/STEP)
        if (!g_run_state && g_sysid_running && (g_sysid_mode == 3 || g_sysid_mode == 4 || g_sysid_mode == 5 || g_sysid_mode == 6))
        {
            uint32_t now = millis();
            uint32_t t_ms = now - g_sysid_start_time;
            float t_sec = t_ms / 1000.0f;
            float pwm_val = 0.0f;

            if (g_sysid_mode == 3) // Chirp
            {
                float f_start = g_sysid_p1;
                float f_end = g_sysid_p2;
                float amp = g_sysid_p3;
                float deadzone = g_sysid_p4;
                float duration = g_sysid_p5;

                if (t_sec > duration) {
                    g_sysid_mode = 0; // Tự động dừng khi hết thời gian
                    g_sysid_running = false;
                    pwm_val = 0;
                } else {
                    float phase = 2.0f * PI * (f_start * t_sec + (f_end - f_start) * t_sec * t_sec / (2.0f * duration));
                    float base_val = amp * sin(phase);
                    if (base_val > 0) pwm_val = deadzone + base_val;
                    else if (base_val < 0) pwm_val = -deadzone + base_val;
                    else pwm_val = 0;
                }
            }
            else if (g_sysid_mode == 4) // PRBS
            {
                float amp = g_sysid_p1;
                float deadzone = g_sysid_p2;
                uint32_t clock_ms = (uint32_t)g_sysid_p3;
                uint8_t bits = (uint8_t)g_sysid_p4;

                if (now - g_sysid_last_clock_time >= clock_ms) {
                    g_sysid_last_clock_time = now;
                    // Dịch bít bộ ghi dịch (LFSR)
                    uint16_t bit = ((g_sysid_prbs_state >> 0) ^ (g_sysid_prbs_state >> 1)) & 1;
                    g_sysid_prbs_state = (g_sysid_prbs_state >> 1) | (bit << (bits - 1));
                }
                
                float base_val = ((g_sysid_prbs_state & 1) ? 1.0f : -1.0f) * amp;
                if (base_val > 0) pwm_val = deadzone + base_val;
                else if (base_val < 0) pwm_val = -deadzone + base_val;
                else pwm_val = 0;
            }
            else if (g_sysid_mode == 5) // APRBS
            {
                float amp = g_sysid_p1;
                float deadzone = g_sysid_p2;
                uint32_t clock_ms = (uint32_t)g_sysid_p3;

                if (now - g_sysid_last_clock_time >= clock_ms) {
                    g_sysid_last_clock_time = now;
                    g_sysid_aprbs_elapsed_cycles++;
                    
                    if (g_sysid_aprbs_elapsed_cycles >= g_sysid_aprbs_current_hold_cycles) {
                        g_sysid_aprbs_elapsed_cycles = 0;
                        g_sysid_aprbs_current_hold_cycles = lcg_random_range(g_sysid_aprbs_hold_min, g_sysid_aprbs_hold_max);
                        g_sysid_aprbs_current_amp = lcg_random_minus1_to_1() * amp;
                    }
                }
                
                float base_val = g_sysid_aprbs_current_amp;
                if (base_val > 0) pwm_val = deadzone + base_val;
                else if (base_val < 0) pwm_val = -deadzone + base_val;
                else pwm_val = 0;
            }
            else if (g_sysid_mode == 6) // STEP
            {
                float amp = g_sysid_p1;
                float deadzone = g_sysid_p2;
                uint32_t delay_ms = (uint32_t)g_sysid_p3;
                uint32_t duration_ms = (uint32_t)g_sysid_p4;

                if (t_ms < delay_ms) {
                    pwm_val = 0.0f;
                } else if (t_ms < (delay_ms + duration_ms)) {
                    float base_val = amp;
                    if (base_val > 0) pwm_val = deadzone + base_val;
                    else if (base_val < 0) pwm_val = -deadzone + base_val;
                    else pwm_val = 0;
                } else {
                    g_sysid_mode = 0;
                    g_sysid_running = false;
                    pwm_val = 0.0f;
                    Serial.println("# STEP_END");
                }
            }
            
            g_sysid_current_pwm = pwm_val;

            if (g_sysid_running) {
                if (pwm_val > 1.0f) pwm_val = 1.0f;
                if (pwm_val < -1.0f) pwm_val = -1.0f;

                int speed = abs(pwm_val * 255.0f);
                if (speed > 255) speed = 255;
                int dir = (pwm_val >= 0) ? 1 : 0;

                digitalWrite(MOTOR_DIR_PIN, dir ? LOW : HIGH);
                if (speed > 0) {
                    digitalWrite(MOTOR_EN_PIN, HIGH);
                } else {
                    digitalWrite(MOTOR_EN_PIN, LOW);
                }
                
                uint8_t pin_pwm = 255;
                if (speed > 0) {
                    uint16_t range = MOTOR_MAX_PWM_ACTIVE - MOTOR_MIN_PWM_ACTIVE;
                    uint16_t active_duty = MOTOR_MIN_PWM_ACTIVE + ((uint32_t)(speed) * range) / 255;
                    pin_pwm = 255 - active_duty;
                }
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                ledcWrite(MOTOR_CONTROL_PIN, pin_pwm);
#else
                ledcWrite(0, pin_pwm);
#endif
            } else {
                digitalWrite(MOTOR_EN_PIN, LOW);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                ledcWrite(MOTOR_CONTROL_PIN, 255);
#else
                ledcWrite(0, 255);
#endif
            }
        }

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

#ifdef USE_WEB_DASHBOARD
// ==================== TÁC VỤ DÀNH CHO CORE 1 (GIAO TIẾP SERIAL) ====================
void serialCommTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // Chu kỳ 10ms (100Hz)

    for (;;)
    {
        // 1. Đọc và phản hồi lệnh điều khiển từ PC
        readSerialCommand();

        // 2. Liên tục kiểm tra công tắc giới hạn hành trình (Đọc GPIO kết hợp Flag ngắt)
        bool fwdLimit = limitFwdActive || (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
        bool revLimit = limitRevActive || (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);
        limitFwdActive = fwdLimit;
        limitRevActive = revLimit;

        // Kiểm tra trạng thái chạy thực tế của động cơ để ngắt bảo vệ
        bool motorEnabled = (digitalRead(MOTOR_EN_PIN) == HIGH);
        bool motorDirForward = (digitalRead(MOTOR_DIR_PIN) == LOW); // LOW là Tiến, HIGH là Lùi

        if (motorEnabled)
        {
            if ((motorDirForward && fwdLimit) || (!motorDirForward && revLimit))
            {
                // Chỉ ngắt nếu đang cố chạy vào hướng giới hạn hành trình đã chạm
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                ledcWrite(MOTOR_CONTROL_PIN, 255); // PWM = 255 là dừng trong mạch ngược
#else
                ledcWrite(0, 255);
#endif
                digitalWrite(MOTOR_EN_PIN, LOW); // Tắt chân Enable
            }
        }

        // 3. Lấy bản sao dữ liệu cảm biến mới nhất
        SensorPacket txPacket;
        bool hasData = false;

        if (packetMutex != NULL && xSemaphoreTake(packetMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            txPacket = latestPacket;
            hasData = true;
            xSemaphoreGive(packetMutex);
        }

        // 4. Truyền dữ liệu cảm biến lên PC qua Serial
        if (hasData)
        {
            if (!g_run_state && g_sysid_running && (g_sysid_mode == 3 || g_sysid_mode == 4 || g_sysid_mode == 5 || g_sysid_mode == 6))
            {
                // Đang chạy SysID (Chirp/PRBS), gửi gói 12 bytes SysID thay vì gói 20 bytes SensorPacket
                uint8_t sysidBuf[12];
                sysidBuf[0] = 0xAA;
                sysidBuf[1] = 0x55;
                uint32_t t_ms = millis() - g_sysid_start_time;
                memcpy(&sysidBuf[2], &t_ms, 4);
                
                int16_t pwm_raw = (int16_t)(g_sysid_current_pwm * 100.0f);
                memcpy(&sysidBuf[6], &pwm_raw, 2);
                
                float alpha_deg = 0.0f;
                if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    alpha_deg = g_liftingangle;
                    xSemaphoreGive(g_mutex);
                }
                int16_t alpha_raw = (int16_t)(alpha_deg * 100.0f);
                memcpy(&sysidBuf[8], &alpha_raw, 2);
                
                // Mã vòng (CRC16-CCITT) cho 8 byte payload
                uint16_t crc = 0xFFFF;
                for (int i = 2; i < 10; i++) {
                    crc ^= (uint16_t)sysidBuf[i] << 8;
                    for (int j = 0; j < 8; j++) {
                        if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
                        else crc = crc << 1;
                    }
                }
                sysidBuf[10] = crc & 0xFF;
                sysidBuf[11] = (crc >> 8) & 0xFF;
                
                Serial.write(sysidBuf, 12);
            }
            else
            {
                // Trạng thái bình thường: gửi gói SensorPacket 20 bytes
                Serial.write((uint8_t *)&txPacket, sizeof(SensorPacket));
            }
        }

        // 5. Truyền dữ liệu telemetry của bộ điều khiển
        ControllerTelemetryPacket telPacket;
        bool hasTelData = false;
        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            telPacket.setpoint = g_setpoint;
            telPacket.liftingangle = g_liftingangle;
            telPacket.y_pred = g_y_pred;
            telPacket.e = g_e;
            telPacket.de = g_de;
            telPacket.s = g_s;
            telPacket.u = g_u;
            telPacket.u_eq = g_u_eq;
            telPacket.u_sw = g_u_sw;
            telPacket.u_sw_i = g_u_sw_i;
            telPacket.estimate_depth = g_estimate_depth;
            telPacket.tailangle = g_tailboardangle;
            telPacket.limitStatus = (limitFwdActive ? 0x01 : 0x00) | (limitRevActive ? 0x02 : 0x00);
            telPacket.checksum = calculateChecksumTelemetry(telPacket);
            hasTelData = true;
            xSemaphoreGive(g_mutex);
        }

        if (hasTelData)
        {
            Serial.write((uint8_t *)&telPacket, sizeof(ControllerTelemetryPacket));
        }

        // 6. Gửi thông số cấu hình định kỳ (1Hz) hoặc tức thời khi có thay đổi
        static uint16_t configSendCounter = 0;
        configSendCounter++;
        if (configSendCounter >= 100 || triggerParamsSend)
        {
            configSendCounter = 0;
            triggerParamsSend = false;
            ControllerParamsPacket paramPacket;
            bool hasParamData = false;
            
            if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                paramPacket.depth_target = g_depth_target;
                paramPacket.Kp = g_Kp;
                paramPacket.Ki = g_Ki;
                paramPacket.Kd = g_Kd;
                paramPacket.K1 = g_K1;
                paramPacket.K2 = g_K2;
                paramPacket.K = g_K;
                paramPacket.tau1 = g_tau1;
                paramPacket.L = g_L;
                paramPacket.alpha_manual = g_alpha_manual;
                paramPacket.sp_amp = g_sp_amp;
                paramPacket.sp_freq = g_sp_freq;
                paramPacket.u_direct = g_u_direct;
                paramPacket.offsetCh0 = g_offsetCh0;
                paramPacket.offsetCh1 = g_offsetCh1;
                paramPacket.userOffsetCh0 = g_userOffsetCh0;
                paramPacket.userOffsetCh1 = g_userOffsetCh1;
                paramPacket.fc_lift = g_fc_lifting;
                paramPacket.fc_tail = g_fc_tailboard;
                paramPacket.fc_de = g_fc_de;
                paramPacket.fc_ref = g_omega_ref;
                paramPacket.mode = (uint8_t)g_mode;
                paramPacket.run_state = g_run_state ? 1 : 0;
                paramPacket.checksum = calculateChecksumParams(paramPacket);
                hasParamData = true;
                xSemaphoreGive(g_mutex);
            }
            
            if (hasParamData)
            {
                Serial.write((uint8_t *)&paramPacket, sizeof(ControllerParamsPacket));
            }
        }

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
#endif

#ifdef USE_SERIAL2_PANEL
void readSerial2Command()
{
    enum RxState { WAIT_HEAD1, WAIT_HEAD2, READ_PAYLOAD };
    static RxState rxState = WAIT_HEAD1;
    static uint8_t rxBuffer[sizeof(SerialCommand)];
    static int rxIndex = 0;

    int max_bytes = 256;
    while (Serial2.available() > 0 && max_bytes-- > 0)
    {
        uint8_t b = Serial2.read();
        switch (rxState)
        {
        case WAIT_HEAD1:
            if (b == 0xAA)
            {
                rxBuffer[0] = b;
                rxIndex = 1;
                rxState = WAIT_HEAD2;
            }
            break;
        case WAIT_HEAD2:
            if (b == 0x55)
            {
                rxBuffer[1] = b;
                rxIndex = 2;
                rxState = READ_PAYLOAD;
            }
            else if (b == 0xAA)
            {
                rxIndex = 1;
            }
            else
            {
                rxState = WAIT_HEAD1;
            }
            break;
        case READ_PAYLOAD:
            rxBuffer[rxIndex++] = b;
            if (rxIndex == sizeof(SerialCommand))
            {
                SerialCommand *cmd = (SerialCommand *)rxBuffer;
                if (calculateChecksumXOR((uint8_t *)cmd->values, sizeof(cmd->values)) == cmd->checksum)
                {
                    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
                    {
                        g_mode = (int)roundf(cmd->values[1]);
                        g_run_state = (g_mode == 4) ? true : (cmd->values[0] > 0.5f);
                        g_depth_target = cmd->values[2];
                        g_alpha_manual = cmd->values[3];
                        g_sp_amp = cmd->values[4];
                        g_sp_freq = cmd->values[5];
                        g_Kp = cmd->values[6];
                        g_Ki = cmd->values[7];
                        g_Kd = cmd->values[8];
                        g_K1 = cmd->values[9];
                        g_K2 = cmd->values[10];
                        g_K = cmd->values[11];
                        g_tau1 = cmd->values[12];
                        g_L = cmd->values[13] / 1000.0f; // ms to seconds
                        g_fc_lifting = cmd->values[14];
                        g_fc_tailboard = cmd->values[15];
                        g_fc_de = cmd->values[16];
                        g_omega_ref = cmd->values[17];
                        g_u_direct = cmd->values[18] * 255.0f; // Scale normal [-1, 1] to [-255, 255]

                        // Reinitialize filters and model
                        filterLifting.reinit(g_fc_lifting, 500.0f);
                        filterTailboard.reinit(g_fc_tailboard, 500.0f);
                        filterAlpha_actual_dot.reinit(g_fc_de, 500.0f);
                        refFilter.reinit(g_omega_ref, 1.0f);

                        g_model_dirty = true;
                        xSemaphoreGive(g_mutex);
                        triggerParamsSend = true; // Yêu cầu gửi lại gói xác nhận tức thời lên PC
                    }
                }
                rxState = WAIT_HEAD1;
            }
            break;
        }
    }
}

void serial2CommTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 100Hz

    uint8_t telemetrySendCounter = 0;

    for (;;)
    {
        // 1. Đọc lệnh từ bảng điều khiển
        readSerial2Command();

        // 2. Gửi telemetry tới bảng điều khiển với tần số 20Hz (mỗi 50ms)
        telemetrySendCounter++;
        if (telemetrySendCounter >= 5)
        {
            telemetrySendCounter = 0;

            SerialTelemetry txTelemetry;
            txTelemetry.head1 = 0xAA;
            txTelemetry.head2 = 0x55;

            bool hasTelData = false;
            if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                txTelemetry.values[0] = millis() / 1000.0f;
                txTelemetry.values[1] = g_y_pred;
                txTelemetry.values[2] = g_estimate_depth;
                txTelemetry.values[3] = (float)g_mode;

                float raw_ch0 = 0.0f;
                float raw_ch1 = 0.0f;
                if (packetMutex != NULL && xSemaphoreTake(packetMutex, pdMS_TO_TICKS(3)) == pdTRUE)
                {
                    raw_ch0 = (float)latestPacket.ch0;
                    raw_ch1 = (float)latestPacket.ch1;
                    xSemaphoreGive(packetMutex);
                }

                txTelemetry.values[4] = raw_ch0;
                txTelemetry.values[5] = g_liftingangle;
                txTelemetry.values[6] = raw_ch1;
                txTelemetry.values[7] = g_tailboardangle;
                txTelemetry.values[8] = g_dot_alpha_actual_raw;
                txTelemetry.values[9] = g_depth_target;
                txTelemetry.values[10] = g_setpoint;
                txTelemetry.values[11] = g_dot_alpha_ref;
                txTelemetry.values[12] = g_ddot_alpha_ref;
                txTelemetry.values[13] = g_alpha_manual;
                txTelemetry.values[14] = g_omega_ref;
                txTelemetry.values[15] = g_e;
                txTelemetry.values[16] = g_de;
                txTelemetry.values[17] = g_s;
                txTelemetry.values[18] = g_u / 255.0f; // Scale PWM [-255, 255] to normal [-1, 1]
                txTelemetry.values[19] = g_u_eq / 255.0f;
                txTelemetry.values[20] = g_u_sw / 255.0f;
                txTelemetry.values[21] = g_u_sw_i / 255.0f;
                txTelemetry.values[22] = g_Kp;
                txTelemetry.values[23] = g_Ki;
                txTelemetry.values[24] = g_Kd;
                txTelemetry.values[25] = g_K1;
                txTelemetry.values[26] = g_K2;
                txTelemetry.values[27] = g_K;
                txTelemetry.values[28] = g_tau1;
                txTelemetry.values[29] = g_L * 1000.0f; // Convert seconds to ms
                txTelemetry.values[30] = g_fc_lifting;
                txTelemetry.values[31] = g_fc_tailboard;
                txTelemetry.values[32] = g_offsetCh0;
                txTelemetry.values[33] = g_offsetCh1;
                txTelemetry.values[34] = g_e_int;
                txTelemetry.values[35] = g_fc_de;
                txTelemetry.values[36] = g_sp_amp;
                txTelemetry.values[37] = g_sp_freq;

                xSemaphoreGive(g_mutex);
                hasTelData = true;
            }

            if (hasTelData)
            {
                txTelemetry.checksum = calculateChecksumXOR((uint8_t *)txTelemetry.values, sizeof(txTelemetry.values));
                Serial2.write((uint8_t *)&txTelemetry, sizeof(SerialTelemetry));
            }
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
#endif

#ifdef USE_OTA
void setupOTA()
{
#ifdef OTA_WIFI_AP_MODE
    Serial.println("Khoi tao Wi-Fi AP Mode...");
    WiFi.softAP(OTA_AP_SSID, OTA_AP_PASSWORD);
    Serial.print("Access Point SSID: ");
    Serial.println(OTA_AP_SSID);
    Serial.print("AP IP Address: ");
    Serial.println(WiFi.softAPIP());
#else
    Serial.println("Khoi tao Wi-Fi Station Mode...");
    WiFi.mode(WIFI_STA);
    WiFi.begin(OTA_WIFI_SSID, OTA_WIFI_PASSWORD);
    Serial.print("Connecting to Wi-Fi SSID: ");
    Serial.println(OTA_WIFI_SSID);
#endif

    ArduinoOTA.setHostname("Tractor-ESP32-OTA");

    ArduinoOTA.onStart([]() {
        String type;
        if (ArduinoOTA.getCommand() == U_FLASH) {
            type = "sketch";
        } else { // U_SPIFFS
            type = "filesystem";
        }
        Serial.println("Start updating " + type);
        
        // Tắt động cơ để đảm bảo an toàn tuyệt đối khi đang nạp firmware
        digitalWrite(MOTOR_EN_PIN, LOW);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(MOTOR_CONTROL_PIN, 255); // Mạch ngược, 255 là dừng hẳn
#else
        ledcWrite(0, 255);
#endif
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("\nEnd OTA Update.");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    });

    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("Error[%u]: ", error);
        if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
        else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
        else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
        else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

#ifdef OTA_WIFI_AP_MODE
    ArduinoOTA.begin();
    Serial.println("OTA Ready in AP Mode!");
#endif
}
#endif

void setup()
{
    Serial.begin(115200);
    delay(500);
#ifdef USE_SERIAL2_PANEL
    Serial2.begin(250000, SERIAL_8N1, RXD2_PIN, TXD2_PIN);
    delay(500);
#endif
    Serial.println("\n--- Khởi động hệ thống Tractor (Dual-Core + Limit Safety) ---");

#ifdef USE_OTA
    setupOTA();
#endif

    // Khởi tạo chân GPIO cho công tắc giới hạn và đọc tốc độ động cơ từ driver
    pinMode(LIMIT_SWITCH_FWD_PIN, INPUT);
    pinMode(LIMIT_SWITCH_REV_PIN, INPUT);
    pinMode(MOTOR_SPEED_INT_PIN, INPUT_PULLUP);

    // Khởi tạo chân GPIO điều khiển chiều quay động cơ và Enable
    pinMode(MOTOR_DIR_PIN, OUTPUT);
    digitalWrite(MOTOR_DIR_PIN, LOW);
    pinMode(MOTOR_EN_PIN, OUTPUT);
    digitalWrite(MOTOR_EN_PIN, LOW); // Mặc định tắt động cơ khi khởi động
    
    // Đăng ký ngắt ngoài cho công tắc hành trình và chân đọc tốc độ động cơ
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_FWD_PIN), isrLimitFwd, CHANGE);
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_REV_PIN), isrLimitRev, CHANGE);
    attachInterrupt(digitalPinToInterrupt(MOTOR_SPEED_INT_PIN), isrMotorSpeed, RISING);

    // Khởi tạo chân điều khiển động cơ (PWM)
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(MOTOR_CONTROL_PIN, 5000, 8); // 5kHz, 8-bit
    ledcWrite(MOTOR_CONTROL_PIN, 255);      // Mặc định xuất 255 để dừng (mạch ngược)
#else
    ledcSetup(0, 5000, 8); // Kênh 0, 5kHz, 8-bit
    ledcAttachPin(MOTOR_CONTROL_PIN, 0);
    ledcWrite(0, 255);                     // Mặc định xuất 255 để dừng (mạch ngược)
#endif

    // Khởi tạo chip ADS1220
    Serial.println("Đang khởi tạo ADS1220...");
    ads1220.begin(ADS1220_CS_PIN, ADS1220_DRDY_PIN);
    ads1220.ads1220_Reset();
    delay(50);

    ads1220.PGA_OFF();
    ads1220.set_pga_gain(0x00);
    ads1220.set_VREF(0xC0); // Dùng AVDD làm VREF (5V)
    ads1220.set_data_rate(DR_1000SPS);
    ads1220.set_conv_mode_single_shot();

    Serial.println("Cấu hình ADS1220 hoàn tất.");

    // Tạo Mutex bảo vệ dữ liệu dùng chung và dữ liệu bộ điều khiển
    packetMutex = xSemaphoreCreateMutex();
    g_mutex = xSemaphoreCreateMutex();

    // Khởi tạo các bộ lọc và mô hình quán tính
    filterLifting.init(g_fc_lifting, 500.0f);
    filterTailboard.init(g_fc_tailboard, 500.0f);
    filterAlpha_actual_dot.init(g_fc_de, 500.0f);
    refFilter.init(g_omega_ref, 1.0f); // Khởi tạo bộ tạo quỹ đạo mẫu

    medianLifting.init(11.0f);
    medianTailboard.init(11.0f);
    
    g_model_wd.init(DT);
    g_model_nd.init(DT);

    // Khởi tạo các tác vụ FreeRTOS chạy song song trên 2 Core
    xTaskCreatePinnedToCore(
        sensorReadTask,
        "SensorReadTask",
        4096,
        NULL,
        2,
        NULL,
        0);

#ifdef USE_WEB_DASHBOARD
    xTaskCreatePinnedToCore(
        serialCommTask,
        "SerialCommTask",
        4096,
        NULL,
        1,
        NULL,
        1);
#endif

#ifdef USE_SERIAL2_PANEL
    xTaskCreatePinnedToCore(
        serial2CommTask,
        "Serial2CommTask",
        4096,
        NULL,
        1,
        NULL,
        1);
#endif

    Serial.println("Đã khởi tạo các ngắt giới hạn và hệ đa nhân.");
}

void loop()
{
#ifdef USE_OTA
    static bool otaStarted = false;
#ifdef OTA_WIFI_AP_MODE
    if (!otaStarted)
    {
        otaStarted = true; // AP mode khởi tạo sẵn ở setupOTA()
    }
    ArduinoOTA.handle();
#else
    if (WiFi.status() == WL_CONNECTED)
    {
        if (!otaStarted)
        {
            ArduinoOTA.begin();
            otaStarted = true;
            Serial.println("OTA Ready in Station Mode!");
            Serial.print("Local IP Address: ");
            Serial.println(WiFi.localIP());
        }
        ArduinoOTA.handle();
    }
#endif
#endif

    vTaskDelay(pdMS_TO_TICKS(10));
}