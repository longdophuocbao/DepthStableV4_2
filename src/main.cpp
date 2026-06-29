#include <Arduino.h>
#include <SPI.h>
#include <Protocentral_ADS1220.h>
#include "config.h"
#include "serial_packets.h"
#include "filters.h"
#include "model.h"
#include "controller.h"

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
                        g_run_state = (cfg.run_state != 0);
                        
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
        else
        {
            Serial.read(); // Byte rác
        }
    }
}

// ==================== TÁC VỤ DÀNH CHO CORE 0 (ĐỌC CẢM BIẾN & CHẠY BỘ ĐIỀU KHIỂN) ====================
void sensorReadTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // Chu kỳ 10ms (100Hz)

    for (;;)
    {
        // Đọc tuần tự các kênh từ ADS1220 ở chế độ Single-Ended
        int32_t raw_ch0 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH0);
        int32_t raw_ch1 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH1);
        int32_t raw_ch2 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH2);
        int32_t raw_ch3 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH3);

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

        if (ch0_calibrated < 0.0f) ch0_calibrated = 0.0f;
        if (ch0_calibrated > SENSOR_LIMIT_CH0) ch0_calibrated = SENSOR_LIMIT_CH0;
        if (ch1_calibrated < 0.0f) ch1_calibrated = 0.0f;
        if (ch1_calibrated > SENSOR_LIMIT_CH1) ch1_calibrated = SENSOR_LIMIT_CH1;

        // Cập nhật bộ lọc tín hiệu cảm biến cho bộ điều khiển
        g_lifting_filtered = filterLifting.update(ch0_calibrated);
        g_tail_filtered = filterTailboard.update(ch1_calibrated);

        // Chạy vòng quét tính toán điều khiển ở Core 0 (tần số 100Hz)
        runController();

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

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

        if ((currentDir == 1 && fwdLimit) || (currentDir == 0 && revLimit))
        {
            // Đã chạm giới hạn -> Cắt PWM và tắt Enable ngay lập tức để bảo vệ
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
            ledcWrite(MOTOR_CONTROL_PIN, 255); // PWM = 255 là dừng trong mạch ngược
#else
            ledcWrite(0, 255);
#endif
            digitalWrite(MOTOR_EN_PIN, LOW); // Tắt chân Enable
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
            Serial.write((uint8_t *)&txPacket, sizeof(SensorPacket));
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

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n--- Khởi động hệ thống Tractor (Dual-Core + Limit Safety) ---");

    // Khởi tạo chân GPIO cho công tắc giới hạn
    pinMode(LIMIT_SWITCH_FWD_PIN, INPUT);
    pinMode(LIMIT_SWITCH_REV_PIN, INPUT);

    // Khởi tạo chân GPIO điều khiển chiều quay động cơ và Enable
    pinMode(MOTOR_DIR_PIN, OUTPUT);
    digitalWrite(MOTOR_DIR_PIN, LOW);
    pinMode(MOTOR_EN_PIN, OUTPUT);
    digitalWrite(MOTOR_EN_PIN, LOW); // Mặc định tắt động cơ khi khởi động
    
    // Đăng ký ngắt ngoài cho công tắc hành trình
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_FWD_PIN), isrLimitFwd, CHANGE);
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_REV_PIN), isrLimitRev, CHANGE);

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

    xTaskCreatePinnedToCore(
        serialCommTask,
        "SerialCommTask",
        4096,
        NULL,
        1,
        NULL,
        1);

    Serial.println("Đã khởi tạo các ngắt giới hạn và hệ đa nhân.");
}

void loop()
{
    vTaskDelay(portMAX_DELAY);
}