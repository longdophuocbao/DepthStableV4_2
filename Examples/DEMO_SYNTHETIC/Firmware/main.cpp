#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include "soil_settings.h"
#include <Protocentral_ADS1220.h>
#include "config.h"
#include "serial_packets.h"
#include "uart_frame_parser.h"
#include "filters.h"
#include "model.h"
#include "controller.h"
#include "usb_telemetry.h"
#include "usb_lift.h"
#include <esp_timer.h>
#if USB_EXPERIMENT
#define USB_LOG(method, ...) ((void)0)
#else
#define USB_LOG(method, ...) Serial.method(__VA_ARGS__)
#endif

#ifdef USE_OTA
#include <WiFi.h>
#include <ArduinoOTA.h>
#endif

static Preferences soil_preferences;
static bool soil_storage_ready = false;
static float soil_sequence = 0;

// Khởi tạo đối tượng ADS1220
Protocentral_ADS1220 ads1220;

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

// ==================== TÁC VỤ DÀNH CHO CORE 0 (ĐỌC CẢM BIẾN & CHẠY BỘ ĐIỀU KHIỂN) ====================
#if USB_EXPERIMENT
// Debugger diagnostics only. Count late completions against the scheduled tick.
struct ControlTiming {
    volatile uint32_t cycles, late, maxPeriodErrorUs, maxExecutionUs;
};
ControlTiming controlTiming{};
#endif
void sensorReadTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // Chu kỳ 10ms (100Hz)

    for (;;)
    {
        // Đọc tuần tự các kênh từ ADS1220 ở chế độ Single-Ended
#if USB_EXPERIMENT
        const int64_t sampleUs = esp_timer_get_time();
        static const int64_t originUs = sampleUs;
        capture={};
        static int64_t prevSample=0;
        capture.sample_id=controlTiming.cycles;
        capture.timestamp_us=sampleUs;
        capture.dt_us=prevSample ? sampleUs-prevSample : 0;
        prevSample=sampleUs;
        capture.usb_drop_count=currentDrops();
        const float time_s = (sampleUs - originUs) * 1e-6f;
#else
        const float time_s = 0;
#endif
        int32_t raw_ch0 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH0);
        int32_t raw_ch1 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH1);

#if USB_EXPERIMENT
        capture.adc_ch0_raw=raw_ch0;
        capture.adc_ch1_raw=raw_ch1;
        capture.adc_ch0_valid=raw_ch0>0 && raw_ch0<8388607;
        capture.adc_ch1_valid=raw_ch1>0 && raw_ch1<8388607;
        capture.adc_offset_ch0=g_offsetCh0;
        capture.adc_offset_ch1=g_offsetCh1;
        capture.motor_pulse_interval_us=pulseInterval;
        const uint32_t pulse=lastPulseTime;
        capture.motor_pulse_age_us=pulse ? micros()-pulse : -1;
        auto saveFilter=[](const LPF2ndOrder& f,float &a,float &b,float &c,float &d){
            a=f.x1;b=f.x2;c=f.y1;d=f.y2;
        };
        saveFilter(filterLifting,capture.pre_lift_x1,capture.pre_lift_x2,capture.pre_lift_y1,capture.pre_lift_y2);
        saveFilter(filterTailboard,capture.pre_tail_x1,capture.pre_tail_x2,capture.pre_tail_y1,capture.pre_tail_y2);
        saveFilter(filterAlpha_actual_dot,capture.pre_dot_x1,capture.pre_dot_x2,capture.pre_dot_y1,capture.pre_dot_y2);
        // The ADS library returns zero on conversion timeout.
        const bool sensorOk = raw_ch0>0 && raw_ch1>0 && raw_ch0<8388607 && raw_ch1<8388607
                              && esp_timer_get_time()-sampleUs<10000;
#endif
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
#if USB_EXPERIMENT
        capture.sensor_status=(!capture.adc_ch0_valid) | ((!capture.adc_ch1_valid)<<1) | ((!sensorOk)<<2);
        observedLimits=(digitalRead(LIMIT_SWITCH_FWD_PIN)==HIGH) | ((digitalRead(LIMIT_SWITCH_REV_PIN)==HIGH)<<1);
        if(serviceLift(sensorOk))
#endif
            runController(time_s, ch0_calibrated, ch1_calibrated);

#if USB_EXPERIMENT
        static int64_t previousUs = 0;
        const uint32_t elapsed = esp_timer_get_time() - sampleUs;
        ++controlTiming.cycles;
        if (elapsed > controlTiming.maxExecutionUs) controlTiming.maxExecutionUs = elapsed;
        if (previousUs) {
            const uint32_t error = llabs(sampleUs - previousUs - 10000);
            if (error > controlTiming.maxPeriodErrorUs) controlTiming.maxPeriodErrorUs = error;
        }
        previousUs = sampleUs;
        if (xTaskGetTickCount() - xLastWakeTime >= xFrequency) ++controlTiming.late;
#endif
        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

#ifdef USE_SERIAL2_PANEL

// Đọc lệnh từ bảng điều khiển qua Serial2
// Gói tin nhận: [0xAA][0x55][mode (float)][depth_target (float)][checksum XOR]
void readSerial2Command()
{
    static UartFrameParser<sizeof(SerialCommand)> parser(0x55, SOIL_SETTING_HEAD2, sizeof(SoilSetting));
    parser.expire(millis());
    int budget = 512;
    while (Serial2.available() > 0 && budget-- > 0)
    {
        const uint8_t byte = static_cast<uint8_t>(Serial2.read());
        if (!parser.push(byte, millis())) continue;
        if (parser.data()[1] == SOIL_SETTING_HEAD2) {
            SoilSetting setting{};
            memcpy(&setting, parser.data(), sizeof(setting));
            const float height = setting.values[0], sequence = setting.values[1];
            if (soilValuesValid(height, sequence) && sequence >= 1 && soil_storage_ready) {
                // Save only real changes, never on repeated UART/ESP-NOW frames.
                // Persistence failure must not produce a successful acknowledgement.
                bool locked = g_mutex && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(2)) == pdTRUE;
                if (locked) xSemaphoreGive(g_mutex);
                if (locked && (soil_preferences.getFloat("height_mm", SOIL_HEIGHT_DEFAULT_MM) == height || soil_preferences.putFloat("height_mm", height) == sizeof(float))) {
                    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                        g_height_soil_mm = height;
                        soil_sequence = sequence;
                        xSemaphoreGive(g_mutex);
                    }
                }
            }
            continue;
        }
        SerialCommand command{};
        memcpy(&command, parser.data(), sizeof(command));
        const SerialCommand *cmd = &command;
        if (!isfinite(cmd->values[0]) || !isfinite(cmd->values[1]) ||
            cmd->values[0] < 0 || cmd->values[0] > 3 ||
            cmd->values[0] != roundf(cmd->values[0])) continue;
        if (g_mutex && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
#if USB_EXPERIMENT
            if(!panelAllowed()){
                xSemaphoreGive(g_mutex);
                continue;
            }
#endif
            // [0] mode, [1] target
            g_mode = (int)roundf(cmd->values[0]);
            float target = cmd->values[1];

            if (g_mode == 0) // Mode AUTO: depth_target [5, 150] mm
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
}

// Tác vụ Serial2: nhận lệnh & gửi telemetry tối giản về bảng điều khiển (20Hz)
void serial2CommTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(2);
    uint32_t lastTelemetryMs = millis();

    for (;;)
    {
        // 1. Đọc lệnh từ bảng điều khiển
        readSerial2Command();

        // 2. Gửi telemetry tới bảng điều khiển với tần số 20Hz (mỗi 50ms)
        const uint32_t now = millis();
        if (now - lastTelemetryMs >= 50)
        {
            lastTelemetryMs = now;

            SoilSetting soil_ack{};
            soil_ack.head1 = 0xAA;
            soil_ack.head2 = SOIL_SETTING_HEAD2;
            SerialTelemetry txTelemetry{};
            txTelemetry.head1 = 0xAA;
            txTelemetry.head2 = 0x55;

            if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                soil_ack.values[0] = g_height_soil_mm;
                soil_ack.values[1] = soil_sequence;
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
            else
            {
                vTaskDelayUntil(&xLastWakeTime, xFrequency);
                continue; // Do not publish uninitialized/stale sensor values.
            }

            txTelemetry.checksum = calculateChecksumXOR((uint8_t *)txTelemetry.values, sizeof(txTelemetry.values));
            if (Serial2.availableForWrite() >= static_cast<int>(sizeof(txTelemetry)))
                Serial2.write((uint8_t *)&txTelemetry, sizeof(txTelemetry));
            static uint32_t lastSoilAckMs = 0;
            if (now - lastSoilAckMs >= 200 && Serial2.availableForWrite() >= static_cast<int>(sizeof(soil_ack))) {
                soil_ack.checksum = calculateChecksumXOR(reinterpret_cast<uint8_t *>(soil_ack.values), sizeof(soil_ack.values));
                Serial2.write(reinterpret_cast<uint8_t *>(&soil_ack), sizeof(soil_ack));
                lastSoilAckMs = now;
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
    USB_LOG(println, "Khoi tao Wi-Fi AP Mode...");
    WiFi.softAP(OTA_AP_SSID, OTA_AP_PASSWORD);
    USB_LOG(print, "Access Point SSID: ");
    USB_LOG(println, OTA_AP_SSID);
    USB_LOG(print, "AP IP Address: ");
    USB_LOG(println, WiFi.softAPIP());
#else
    USB_LOG(println, "Khoi tao Wi-Fi Station Mode...");
    WiFi.mode(WIFI_STA);
    WiFi.begin(OTA_WIFI_SSID, OTA_WIFI_PASSWORD);
    USB_LOG(print, "Connecting to Wi-Fi SSID: ");
    USB_LOG(println, OTA_WIFI_SSID);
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
        USB_LOG(println, "Start updating " + type);
        driveActuator(0.0f); });

    ArduinoOTA.onEnd([](){ USB_LOG(println, "\nEnd OTA Update."); });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total)
                          { USB_LOG(printf, "Progress: %u%%\r", (progress / (total / 100))); });

    ArduinoOTA.onError([](ota_error_t error)
                       {
        USB_LOG(printf, "Error[%u]: ", error);
        if      (error == OTA_AUTH_ERROR)    USB_LOG(println, "Auth Failed");
        else if (error == OTA_BEGIN_ERROR)   USB_LOG(println, "Begin Failed");
        else if (error == OTA_CONNECT_ERROR) USB_LOG(println, "Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) USB_LOG(println, "Receive Failed");
        else if (error == OTA_END_ERROR)     USB_LOG(println, "End Failed"); });

#ifdef OTA_WIFI_AP_MODE
    ArduinoOTA.begin();
    USB_LOG(println, "OTA Ready in AP Mode!");
#endif
}
#endif

void setup()
{
#if USB_EXPERIMENT
    Serial.setTxBufferSize(4096);
    Serial.begin(USB_BAUD, SERIAL_8N1);
#else
    Serial.begin(115200);
#endif
    delay(500);

#ifdef USE_SERIAL2_PANEL
    Serial2.setRxBufferSize(2048);
    Serial2.setTxBufferSize(256);
    Serial2.begin(250000, SERIAL_8N1, RXD2_PIN, TXD2_PIN);
    delay(500);
#endif

    USB_LOG(println, "\n--- Khởi động hệ thống Tractor (Dual-Core + Limit Safety) ---");

#ifdef USE_OTA
    setupOTA();
#endif

    // Khởi tạo chân GPIO cho công tắc giới hạn và đọc tốc độ động cơ từ driver
    pinMode(LIMIT_SWITCH_FWD_PIN, INPUT);
    pinMode(LIMIT_SWITCH_REV_PIN, INPUT);
    pinMode(MOTOR_SPEED_INT_PIN, INPUT_PULLUP);

    // Khởi tạo động cơ DC 2 chân PWM
    initMotor();

    // Đăng ký ngắt ngoài cho chân đọc tốc độ động cơ
    attachInterrupt(digitalPinToInterrupt(MOTOR_SPEED_INT_PIN), isrMotorSpeed, RISING);

    // Khởi tạo chip ADS1220
    USB_LOG(println, "Đang khởi tạo ADS1220...");
    ads1220.begin(ADS1220_CS_PIN, ADS1220_DRDY_PIN);
    ads1220.ads1220_Reset();
    delay(50);

    ads1220.PGA_OFF();
    ads1220.set_pga_gain(0x00);
    ads1220.set_VREF(0xC0); // Dùng AVDD làm VREF (5V)
    ads1220.set_data_rate(DR_1000SPS);
    ads1220.set_conv_mode_single_shot();

    USB_LOG(println, "Cấu hình ADS1220 hoàn tất.");

    // Tạo Mutex bảo vệ dữ liệu dùng chung và dữ liệu bộ điều khiển
    g_mutex = xSemaphoreCreateMutex();
    soil_storage_ready = soil_preferences.begin("depth-soil", false);
    const float saved_height = soil_storage_ready ? soil_preferences.getFloat("height_mm", SOIL_HEIGHT_DEFAULT_MM) : SOIL_HEIGHT_DEFAULT_MM;
    g_height_soil_mm = soilValuesValid(saved_height, 0) ? saved_height : SOIL_HEIGHT_DEFAULT_MM;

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
#if USB_EXPERIMENT
    startUsbTelemetry();
#endif
    xTaskCreatePinnedToCore(
        sensorReadTask,
        "SensorReadTask",
        8192,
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

    USB_LOG(println, "Đã khởi tạo các ngắt giới hạn và hệ đa nhân.");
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
            USB_LOG(println, "OTA Ready in Station Mode!");
            USB_LOG(print, "Local IP Address: ");
            USB_LOG(println, WiFi.localIP());
        }
        ArduinoOTA.handle();
    }
#endif
#endif

    vTaskDelay(pdMS_TO_TICKS(10));
}