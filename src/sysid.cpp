#include "sysid.h"

// Định nghĩa các biến toàn cục
int g_sysid_mode = 0;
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

// Tham chiếu đến trạng thái bộ điều khiển từ main.cpp
extern bool g_run_state;

// LCG PRNG helper functions
static float lcg_random_minus1_to_1() {
    g_sysid_aprbs_rand_state = g_sysid_aprbs_rand_state * 1664525 + 1013904223;
    return ((float)(g_sysid_aprbs_rand_state & 0xFFFF) / 65535.0f) * 2.0f - 1.0f;
}

static uint32_t lcg_random_range(uint32_t min_val, uint32_t max_val) {
    if (min_val >= max_val) return min_val;
    g_sysid_aprbs_rand_state = g_sysid_aprbs_rand_state * 1664525 + 1013904223;
    return min_val + (g_sysid_aprbs_rand_state % (max_val - min_val + 1));
}

void initSysID() {
    // Không cần cấu hình gì đặc biệt thêm ở đây vì pins được cấu hình ở main.cpp
}

void parseSysIDSerialCommand() {
    if (Serial.peek() == 0x5C)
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
    }
}

void updateSysIDLoop() {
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
                g_sysid_mode = 0;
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
}

void sendSysIDTelemetryIfNeeded(float current_angle) {
    if (!g_run_state && g_sysid_running && (g_sysid_mode == 3 || g_sysid_mode == 4 || g_sysid_mode == 5 || g_sysid_mode == 6))
    {
        uint8_t sysidBuf[12];
        sysidBuf[0] = 0xAA;
        sysidBuf[1] = 0x55;
        uint32_t t_ms = millis() - g_sysid_start_time;
        memcpy(&sysidBuf[2], &t_ms, 4);
        
        int16_t pwm_raw = (int16_t)(g_sysid_current_pwm * 100.0f);
        memcpy(&sysidBuf[6], &pwm_raw, 2);
        
        int16_t alpha_raw = (int16_t)(current_angle * 100.0f);
        memcpy(&sysidBuf[8], &alpha_raw, 2);
        
        // CRC16-CCITT for 8 payload bytes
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
}
