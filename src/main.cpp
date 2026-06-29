#include <Arduino.h>
#include <SPI.h>
#include <Protocentral_ADS1220.h>

// Định nghĩa chân kết nối ADS1220 với ESP32
#define ADS1220_CS_PIN 5   // Chân Chip Select
#define ADS1220_DRDY_PIN 4 // Chân Data Ready

// Định nghĩa chân xuất tín hiệu điều khiển động cơ (PWM, Chiều & Enable)
#define MOTOR_CONTROL_PIN 25 // Ngõ ra PWM (tốc độ)
#define MOTOR_DIR_PIN 26     // Ngõ ra kích đảo chiều (HIGH = Tiến/Up, LOW = Lùi/Down)
#define MOTOR_EN_PIN         27 // Ngõ ra Enable động cơ (HIGH = Enable, LOW = Disable)

// Cấu hình dải giới hạn PWM hoạt động thực tế của động cơ (để map mượt từ slider 0-255)
#define MOTOR_MIN_PWM_ACTIVE  244 // Giá trị PWM hoạt động tối thiểu (Active duty cycle)
#define MOTOR_MAX_PWM_ACTIVE  255 // Giá trị PWM hoạt động tối đa

// Định nghĩa chân công tắc hành trình giới hạn (Limit Switches) - Đã đảo chân để khớp với chiều động cơ mới
#define LIMIT_SWITCH_FWD_PIN 33 // Chạm ngắt chiều Tiến (Up)
#define LIMIT_SWITCH_REV_PIN 32 // Chạm ngắt chiều Lùi (Down)

// Cấu hình đảo chiều kênh cảm biến (1 = Đảo chiều, 0 = Bình thường)
#define REVERSE_CH0 1 // Đảo chiều cảm biến góc tay nâng (WDD35D)
#define REVERSE_CH1 0 // Đảo chiều cảm biến Tailboard (Linear 1)
#define REVERSE_CH2 0 // Đảo chiều cảm biến Depth (Linear 2)
#define REVERSE_CH3 0 // Đảo chiều cảm biến Motor Speed (Kênh 3)

// Các chân SPI mặc định trên ESP32 (VSPI):
// SCLK -> GPIO 18
// MISO -> GPIO 19
// MOSI -> GPIO 23

// Khởi tạo đối tượng ADS1220
Protocentral_ADS1220 ads1220;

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

// Biến toàn cục chứa dữ liệu cảm biến mới nhất và Mutex bảo vệ
SensorPacket latestPacket;
SemaphoreHandle_t packetMutex = NULL;

// Trạng thái giới hạn hành trình (volatile cho ISR)
volatile bool limitFwdActive = false;
volatile bool limitRevActive = false;

// Trạng thái tốc độ và chiều động cơ hiện tại
volatile uint8_t currentSpeed = 0;
volatile uint8_t currentDir = 1;        // 1 = Tiến/Up, 0 = Lùi/Down
volatile bool motorEnabledState = false; // Trạng thái Enable động cơ (HIGH = Enable, LOW = Disable)

// Tính toán checksum đơn giản (tổng các byte trước)
uint8_t calculateChecksum(SensorPacket &packet)
{
    uint8_t *ptr = (uint8_t *)&packet;
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(SensorPacket) - 1; i++)
    {
        sum += ptr[i];
    }
    return sum;
}

// ISR cho công tắc hành trình Tiến (Up) - Chỉ cập nhật flag cực nhanh
void IRAM_ATTR isrLimitFwd()
{
    limitFwdActive = (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
}

// ISR cho công tắc hành trình Lùi (Down) - Chỉ cập nhật flag cực nhanh
void IRAM_ATTR isrLimitRev()
{
    limitRevActive = (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);
}

// Hàm đọc lệnh điều khiển động cơ từ cổng Serial (PC gửi xuống)
// Định dạng lệnh 4 bytes: 0x5A, speed (0-255), direction (0/1), 0xA5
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
                    currentDir = dir & 0x01;               // Bit 0 là Chiều quay
                    motorEnabledState = (dir & 0x02) != 0; // Bit 1 là Trạng thái Enable động cơ

                    // Đọc trạng thái giới hạn hành trình (kết hợp flag ngắt và đọc chân)
                    bool fwdLimit = limitFwdActive || (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
                    bool revLimit = limitRevActive || (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);
                    limitFwdActive = fwdLimit;
                    limitRevActive = revLimit;

                    // Kiểm tra hướng chạy và giới hạn hành trình
                    if ((currentDir == 1 && fwdLimit) || (currentDir == 0 && revLimit))
                    {
                        // Đã chạm giới hạn -> Cấm quay theo hướng này và tắt Enable
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                        ledcWrite(MOTOR_CONTROL_PIN, 255); // PWM = 255 là dừng trong mạch ngược
#else
                        ledcWrite(0, 255);
#endif
                        digitalWrite(MOTOR_EN_PIN, LOW); // Tắt chân Enable
                    }
                    else
                    {
                        // Hướng an toàn -> Kích hoạt chiều (đã đảo cực) và Enable tương ứng với tốc độ
                        digitalWrite(MOTOR_DIR_PIN, currentDir ? LOW : HIGH);

                        if (motorEnabledState && currentSpeed > 0)
                        {
                            digitalWrite(MOTOR_EN_PIN, HIGH); // Bật Enable khi chạy và được cho phép
                        }
                        else
                        {
                            digitalWrite(MOTOR_EN_PIN, LOW); // Tắt Enable khi dừng hoặc tắt từ PC
                        }

                        uint8_t pin_pwm = 255;
                        if (currentSpeed > 0)
                        {
                            uint16_t range = MOTOR_MAX_PWM_ACTIVE - MOTOR_MIN_PWM_ACTIVE;
                            uint16_t active_duty = MOTOR_MIN_PWM_ACTIVE + ((uint32_t)(currentSpeed - 1) * range) / 254;
                            pin_pwm = 255 - active_duty; // Đảo PWM cho driver kích cực thấp
                        }

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
                        ledcWrite(MOTOR_CONTROL_PIN, pin_pwm);
#else
                        ledcWrite(0, pin_pwm);
#endif
                    }
                }
            }
            else
            {
                break; // Chờ nhận đủ 4 bytes
            }
        }
        else
        {
            Serial.read(); // Loại bỏ byte rác không phải start marker
        }
    }
}

// ==================== TÁC VỤ DÀNH CHO CORE 0 (ĐỌC CẢM BIẾN) ====================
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
        if (raw_ch0 < 0)
            raw_ch0 = 0;
        if (raw_ch0 > 8388607)
            raw_ch0 = 8388607;
        if (raw_ch1 < 0)
            raw_ch1 = 0;
        if (raw_ch1 > 8388607)
            raw_ch1 = 8388607;
        if (raw_ch2 < 0)
            raw_ch2 = 0;
        if (raw_ch2 > 8388607)
            raw_ch2 = 8388607;
        if (raw_ch3 < 0)
            raw_ch3 = 0;
        if (raw_ch3 > 8388607)
            raw_ch3 = 8388607;

// Đảo chiều cảm biến nếu được kích hoạt bằng define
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

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n--- Khởi động hệ thống Tractor (Dual-Core + Limit Safety) ---");

    // Khởi tạo chân GPIO cho công tắc giới hạn với điện trở kéo xuống (INPUT_PULLDOWN)
    pinMode(LIMIT_SWITCH_FWD_PIN, INPUT);
    pinMode(LIMIT_SWITCH_REV_PIN, INPUT);

    // Khởi tạo chân GPIO điều khiển chiều quay động cơ và Enable
    pinMode(MOTOR_DIR_PIN, OUTPUT);
    digitalWrite(MOTOR_DIR_PIN, LOW);
    pinMode(MOTOR_EN_PIN, OUTPUT);
    digitalWrite(MOTOR_EN_PIN, LOW); // Mặc định tắt động cơ khi khởi động

    
    // Đăng ký ngắt ngoài (External Interrupts) cho công tắc hành trình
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

    // Tạo Mutex bảo vệ dữ liệu dùng chung
    packetMutex = xSemaphoreCreateMutex();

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