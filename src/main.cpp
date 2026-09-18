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

volatile bool limitFwdActive = false;
volatile bool limitRevActive = false;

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

        // Giới hạn giá trị ADC [0, 8388607]
        if (raw_ch0 < 0) raw_ch0 = 0;
        if (raw_ch0 > 8388607) raw_ch0 = 8388607;
        if (raw_ch1 < 0) raw_ch1 = 0;
        if (raw_ch1 > 8388607) raw_ch1 = 8388607;

        // Đảo chiều cảm biến nếu cấu hình
#if REVERSE_CH0
        raw_ch0 = 8388607 - raw_ch0;
#endif
#if REVERSE_CH1
        raw_ch1 = 8388607 - raw_ch1;
#endif

        // Áp dụng offset hiệu chuẩn
        float ch0_calibrated = (((float)(raw_ch0 - g_offsetCh0) / 8388607.0f) * SENSOR_LIMIT_CH0) + g_userOffsetCh0;
        float ch1_calibrated = (((float)(raw_ch1 - g_offsetCh1) / 8388607.0f) * SENSOR_LIMIT_CH1) + g_userOffsetCh1;

        if (ch0_calibrated < 0.0f) ch0_calibrated = 0.0f;
        if (ch0_calibrated > SENSOR_LIMIT_CH0) ch0_calibrated = SENSOR_LIMIT_CH0;
        if (ch1_calibrated < 0.0f) ch1_calibrated = 0.0f;
        if (ch1_calibrated > SENSOR_LIMIT_CH1) ch1_calibrated = SENSOR_LIMIT_CH1;

        // Cập nhật bộ lọc tín hiệu cảm biến cho bộ điều khiển
        g_lifting_filtered = filterLifting.update(ch0_calibrated);
        g_tail_filtered    = filterTailboard.update(ch1_calibrated);

        // Chạy vòng quét tính toán điều khiển ở Core 0 (tần số 100Hz)
        runController();

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

#ifdef USE_SERIAL2_PANEL

// Đọc lệnh từ bảng điều khiển qua Serial2
// Gói tin nhận: [0xAA][0x55][mode (float)][depth_target (float)][checksum XOR]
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
                        // [0] mode, [1] target
                        g_mode = (int)roundf(cmd->values[0]);
                        float target = cmd->values[1];

                        if (g_mode == 0) // Mode AUTO: depth_target [5, 150] cm
                        {
                            g_depth_target = constrain(target, 5.0f, 150.0f);
                        }
                        else if (g_mode == 1) // Mode MANUAL: alpha_manual [0, 35] deg
                        {
                            g_alpha_manual = constrain(target, 0.0f, 35.0f);
                        }
                        else if (g_mode == 3) // Mode PWM: u_direct [-150, 150]
                        {
                            g_u_direct = constrain(target, -150.0f, 150.0f);
                        }

                        // Cho phép chạy khi mode là 0 (Auto), 1 (Manual), 2 (Home), 3 (Direct PWM)
                        g_run_state = (g_mode == 0 || g_mode == 1 || g_mode == 2 || g_mode == 3);
                        xSemaphoreGive(g_mutex);
                    }
                }
                rxState = WAIT_HEAD1;
            }
            break;
        }
    }
}

// Tác vụ Serial2: nhận lệnh & gửi telemetry tối giản về bảng điều khiển (20Hz)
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

            if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                // [0] mode, [1] estimate_depth, [2] lift_filtered, [3] tail_filtered, [4] target
                txTelemetry.values[0] = (float)g_mode;
                txTelemetry.values[1] = g_estimate_depth;
                txTelemetry.values[2] = g_liftingangle;
                txTelemetry.values[3] = g_tailboardangle;
                if (g_mode == 0)
                    txTelemetry.values[4] = g_depth_target;
                else if (g_mode == 1)
                    txTelemetry.values[4] = g_alpha_manual;
                else if (g_mode == 3)
                    txTelemetry.values[4] = g_u_direct;
                else
                    txTelemetry.values[4] = 0.0f;
                xSemaphoreGive(g_mutex);
            }

            txTelemetry.checksum = calculateChecksumXOR((uint8_t *)txTelemetry.values, sizeof(txTelemetry.values));
            Serial2.write((uint8_t *)&txTelemetry, sizeof(SerialTelemetry));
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

    ArduinoOTA.onStart([]()
                       {
        String type;
        if (ArduinoOTA.getCommand() == U_FLASH) {
            type = "sketch";
        } else {
            type = "filesystem";
        }
        Serial.println("Start updating " + type);
        driveActuator(0.0f); });

    ArduinoOTA.onEnd([](){ Serial.println("\nEnd OTA Update."); });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total)
                          { Serial.printf("Progress: %u%%\r", (progress / (total / 100))); });

    ArduinoOTA.onError([](ota_error_t error)
                       {
        Serial.printf("Error[%u]: ", error);
        if      (error == OTA_AUTH_ERROR)    Serial.println("Auth Failed");
        else if (error == OTA_BEGIN_ERROR)   Serial.println("Begin Failed");
        else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
        else if (error == OTA_END_ERROR)     Serial.println("End Failed"); });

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

    // Khởi tạo động cơ DC 2 chân PWM
    initMotor();

    // Đăng ký ngắt ngoài cho công tắc hành trình và chân đọc tốc độ động cơ
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_FWD_PIN), isrLimitFwd, CHANGE);
    attachInterrupt(digitalPinToInterrupt(LIMIT_SWITCH_REV_PIN), isrLimitRev, CHANGE);
    attachInterrupt(digitalPinToInterrupt(MOTOR_SPEED_INT_PIN), isrMotorSpeed, RISING);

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
    g_mutex = xSemaphoreCreateMutex();

    // Khởi tạo các bộ lọc và mô hình quán tính
    filterLifting.init(g_fc_lifting, 100.0f);
    filterTailboard.init(g_fc_tailboard, 100.0f);
    filterAlpha_actual_dot.init(g_fc_de, 100.0f);
    refFilter.init(g_omega_ref, 1.0f);

    medianLifting.init(11.0f);
    medianTailboard.init(11.0f);

    g_model_wd.K    = -g_K;
    g_model_wd.tau1 = g_tau1;
    g_model_wd.L    = g_L;
    g_model_wd.init(DT);

    g_model_nd.K    = -g_K;
    g_model_nd.tau1 = g_tau1;
    g_model_nd.L    = 0.0f;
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