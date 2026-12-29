#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include "soil_settings.h"
#include <Protocentral_ADS1220.h>
#include "config.h"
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
// Core 0 diagnostics. Count late completions against the scheduled tick.
struct ControlTiming {
    volatile uint32_t cycles, late, maxPeriodErrorUs, maxExecutionUs;
};
ControlTiming controlTiming{};
static uint32_t adcTimeouts=0;
// Shared absolute budget leaves 2 ms of the nominal period for control.
// Preserve the library MUX, START, data read and signed conversion sequence.
static int32_t readChannel(uint8_t channel,int64_t deadline){
    if(esp_timer_get_time()>=deadline)return 0;
    ads1220.select_mux_channels(channel);
    ads1220.Start_Conv();
    while(digitalRead(ADS1220_DRDY_PIN)){
        const int64_t left=deadline-esp_timer_get_time();
        if(left<=0)return 0;
        if(left>1200)vTaskDelay(1);
        else delayMicroseconds(10);
    }
    if(esp_timer_get_time()>=deadline)return 0;
    ads1220.Read_Data();
    return ads1220.DataToInt();
}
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
#if USB_EXPERIMENT
        const int64_t adcDeadline=sampleUs+8000;
        int32_t raw_ch0=readChannel(MUX_SE_CH0,adcDeadline);
        int32_t raw_ch1=readChannel(MUX_SE_CH1,adcDeadline);
        const bool adcOverrun=esp_timer_get_time()>=adcDeadline;
        if(adcOverrun)++adcTimeouts;
#else
        int32_t raw_ch0 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH0);
        int32_t raw_ch1 = ads1220.Read_SingleShot_SingleEnded_WaitForData(MUX_SE_CH1);

#endif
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
        const bool sensorOk = !adcOverrun && raw_ch0>0 && raw_ch1>0 && raw_ch0<8388607 && raw_ch1<8388607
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
        if(controlTiming.cycles%100==0)
            publishTiming(controlTiming.late,controlTiming.maxPeriodErrorUs,
                          controlTiming.maxExecutionUs,adcTimeouts);
#endif
        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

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
    driveActuator(0.0f);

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
    g_height_soil_mm = validSoilHeight(saved_height) ? saved_height : SOIL_HEIGHT_DEFAULT_MM;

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


    USB_LOG(println, "Đã khởi tạo các ngắt giới hạn và hệ đa nhân.");
}

void loop()
{
#if USB_EXPERIMENT
    // Flash writes only with motion inhibited, outside the 100 Hz control task.
    float height;
    if (takeSoilWrite(height)){
        const bool ok=soil_storage_ready &&
            (soil_preferences.getFloat("height_mm",-1.f)==height ||
             soil_preferences.putFloat("height_mm",height)==sizeof(float));
        finishSoilWrite(height,ok);
    }
#endif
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