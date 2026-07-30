import os

file_path = r"C:\Users\admin\Documents\Project\Tractor\Collect_Lift_Tail_Depth\src\main.cpp"

with open(file_path, "r", encoding="utf-8") as f:
    content = f.read()

# 1. Add #include <vector>
include_target = "#include <Protocentral_ADS1220.h>"
include_replacement = """#include <Protocentral_ADS1220.h>
#include <vector>"""

if include_target in content:
    content = content.replace(include_target, include_replacement)
    print("Vector include added.")

# 2. Add classes, globals, runController, helper functions before sensorReadTask
sensor_task_target = "// ==================== TÁC VỤ DÀNH CHO CORE 0 (ĐỌC CẢM BIẾN) ===================="

classes_and_controller_code = """// ==================== BỘ LỌC, MÔ HÌNH VÀ BỘ ĐIỀU KHIỂN PID-SMC ====================

class LowPassFilter {
public:
    float alpha = 0.1f;
    float y = 0.0f;
    bool first = true;

    float update(float input) {
        if (first) {
            y = input;
            first = false;
        } else {
            y = alpha * input + (1.0f - alpha) * y;
        }
        return y;
    }
};

class ReferenceFilter {
public:
    float x1 = 0.0f; // val (alpha_ref)
    float x2 = 0.0f; // dot (dot_alpha_ref)
    float omega = 5.0f; // Natural frequency

    struct FilterOutput {
        float val;
        float dot;
        float ddot;
    };

    FilterOutput update(float input, float dt) {
        float ddot = omega * omega * (input - x1) - 2.0f * omega * x2;
        x2 += ddot * dt;
        x1 += x2 * dt;
        return {x1, x2, ddot};
    }
};

class FirstOrderIntegratedModelWithDelay {
public:
    float K = 1.0f;
    float tau1 = 1.0f;
    float L = 0.0f;
    float y = 0.0f;

    std::vector<float> u_history;
    size_t delay_steps = 0;
    size_t history_index = 0;

    void init(float dt) {
        y = 0.0f;
        if (L > 0.0f && dt > 0.0f) {
            delay_steps = (size_t)roundf(L / dt);
            if (delay_steps < 1) delay_steps = 1;
            u_history.assign(delay_steps, 0.0f);
        } else {
            delay_steps = 0;
            u_history.clear();
        }
        history_index = 0;
    }

    void reset() {
        y = 0.0f;
        std::fill(u_history.begin(), u_history.end(), 0.0f);
        history_index = 0;
    }

    float step(float u_in, float dt) {
        float u_delayed = u_in;
        if (delay_steps > 0) {
            u_delayed = u_history[history_index];
            u_history[history_index] = u_in;
            history_index = (history_index + 1) % delay_steps;
        }

        if (tau1 > 0.0f) {
            float alpha = expf(-dt / tau1);
            y = alpha * y + (1.0f - alpha) * K * u_delayed;
        } else {
            y = K * u_delayed;
        }
        return y;
    }
};

// Cấu trúc gói tin Telemetry gửi lên PC (52 bytes)
struct __attribute__((__packed__)) ControllerTelemetryPacket
{
    uint8_t header1 = 0xAA;
    uint8_t header2 = 0x56; // 0x56 dùng phân biệt gói telemetry ĐK
    float setpoint;
    float liftingangle;
    float y_pred;
    float e;
    float de;
    float s;
    float u;
    float u_eq;
    float u_sw;
    float u_sw_i;
    float estimate_depth;
    float tailangle;
    uint8_t limitStatus;
    uint8_t checksum;
};

// Cấu trúc gói tin cấu hình nhận từ PC (57 bytes)
struct __attribute__((__packed__)) ControllerConfigPacket
{
    float depth_target;
    float Kp;
    float Ki;
    float Kd;
    float K1;
    float K2;
    float K;
    float tau1;
    float L;
    float alpha_manual;
    float sp_amp;
    float sp_freq;
    float u_direct;
    uint8_t mode;
    uint8_t run_state;
};

// Biến toàn cục của bộ điều khiển & mutex
volatile float g_lifting_filtered = 0.0f;
volatile float g_tail_filtered = 0.0f;
volatile float g_depth_target = 20.0f;
volatile float g_Kp = 1.0f;
volatile float g_Ki = 0.0f;
volatile float g_Kd = 0.0f;
volatile float g_K1 = 1.0f;
volatile float g_K2 = 0.5f;
volatile float g_K = 1.0f;
volatile float g_tau1 = 0.5f;
volatile float g_L = 0.1f;
volatile int g_mode = 1; // 1 = Manual mặc định
volatile bool g_run_state = false;
volatile float g_alpha_manual = 20.0f;
volatile float g_sp_amp = 5.0f;
volatile float g_sp_freq = 0.5f;
volatile float g_u_direct = 0.0f;
volatile bool g_model_dirty = true;

volatile float g_sp_raw_val = 0.0f;
volatile float g_e_int = 0.0f;
volatile float g_setpoint = 0.0f;
volatile float g_dot_alpha_ref = 0.0f;
volatile float g_ddot_alpha_ref = 0.0f;
volatile float g_tailboardangle = 0.0f;

volatile float g_liftingangle = 0.0f;
volatile float g_e = 0.0f;
volatile float g_de = 0.0f;
volatile float g_s = 0.0f;
volatile float g_u = 0.0f;
volatile float g_u_eq = 0.0f;
volatile float g_u_sw = 0.0f;
volatile float g_u_sw_i = 0.0f;
volatile float g_estimate_depth = 0.0f;
volatile float g_y_pred = 0.0f;
volatile float g_dot_alpha_actual_raw = 0.0f;

LowPassFilter filterLifting;
LowPassFilter filterTail;
LowPassFilter filterAlpha_actual_dot;
ReferenceFilter refFilter;
FirstOrderIntegratedModelWithDelay g_model_nd;
FirstOrderIntegratedModelWithDelay g_model_wd;
SemaphoreHandle_t g_mutex = NULL;

const float DT = 0.01f;
const float PWM_MAX_ABS = 255.0f;

// Hàm ước lượng hình học
float calculate_estimate_depth(float liftingangle, float tailangle)
{
    // Mô phỏng quan hệ xấp xỉ tuyến tính
    return -1.2f * liftingangle + 0.6f * tailangle + 40.0f;
}

float get_alpha_ref(float liftingangle, float tailangle, float depth_target)
{
    // Giải ngược lấy góc từ độ sâu mục tiêu
    float val = (40.0f + 0.6f * tailangle - depth_target) / 1.2f;
    if (val < 0.0f) val = 0.0f;
    if (val > 40.0f) val = 40.0f;
    return val;
}

// Checksum cho gói tin telemetry
uint8_t calculateChecksumTelemetry(ControllerTelemetryPacket &packet)
{
    uint8_t *ptr = (uint8_t *)&packet;
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(ControllerTelemetryPacket) - 1; i++)
    {
        sum += ptr[i];
    }
    return sum;
}

// Cơ cấu truyền động (Đồng bộ an toàn, giới hạn, và logic nghịch cực)
void driveActuator(float u)
{
    if (u == 0.0f)
    {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(MOTOR_CONTROL_PIN, 255); // Dừng (mạch ngược)
#else
        ledcWrite(0, 255);
#endif
        digitalWrite(MOTOR_EN_PIN, LOW);
        return;
    }

    uint8_t speed = (uint8_t)constrain(fabsf(u), 0.0f, 255.0f);
    uint8_t dir = (u > 0.0f) ? 1 : 0;

    // Đọc trạng thái giới hạn hành trình vật lý
    bool fwdLimit = limitFwdActive || (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
    bool revLimit = limitRevActive || (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);

    if ((dir == 1 && fwdLimit) || (dir == 0 && revLimit))
    {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(MOTOR_CONTROL_PIN, 255); // Dừng (mạch ngược)
#else
        ledcWrite(0, 255);
#endif
        digitalWrite(MOTOR_EN_PIN, LOW); // Khóa
        return;
    }

    // Xuất chiều quay đảo cực và mở Enable
    digitalWrite(MOTOR_DIR_PIN, dir ? LOW : HIGH);
    digitalWrite(MOTOR_EN_PIN, HIGH);

    // Kích hoạt PWM hoạt động nghịch
    uint8_t pin_pwm = 255;
    if (speed > 0)
    {
        uint16_t range = MOTOR_MAX_PWM_ACTIVE - MOTOR_MIN_PWM_ACTIVE;
        uint16_t active_duty = MOTOR_MIN_PWM_ACTIVE + ((uint32_t)(speed - 1) * range) / 254;
        pin_pwm = 255 - active_duty;
    }

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(MOTOR_CONTROL_PIN, pin_pwm);
#else
    ledcWrite(0, pin_pwm);
#endif
}

void runController()
{
    float liftingangle = g_lifting_filtered;
    float tailangle = g_tail_filtered;
    float depth_target, Kp, Ki, Kd, K1, K2, K, tau1, L, alpha_manual, sp_amp, sp_freq, u_direct;
    int mode;
    bool run_state, dirty = false;

    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        depth_target = g_depth_target;
        Kp = g_Kp;
        Ki = g_Ki;
        Kd = g_Kd;
        K1 = g_K1;
        K2 = g_K2;
        K = g_K;
        tau1 = g_tau1;
        L = g_L;
        mode = g_mode;
        run_state = g_run_state;
        alpha_manual = g_alpha_manual;
        sp_amp = g_sp_amp;
        sp_freq = g_sp_freq;
        u_direct = g_u_direct;
        dirty = g_model_dirty;
        g_model_dirty = false;
        xSemaphoreGive(g_mutex);
    }
    else
        return;

    // --- MODE HANDLING ---
    float sp_raw = 20.0f;
    if (mode == 0)
    { // Auto
        sp_raw = (float)get_alpha_ref(liftingangle, tailangle, depth_target);
    }
    else if (mode == 1)
    { // Manual
        sp_raw = alpha_manual;
    }
    else if (mode == 2)
    { // Step Wave
        float period = 1.0f / (sp_freq > 0.001f ? sp_freq : 0.001f);
        float time_in_period = fmodf(millis() / 1000.0f, period);
        sp_raw = alpha_manual + (time_in_period < period / 2.0f ? sp_amp : -sp_amp);
    }
    else if (mode == 3)
    { // Oscillation
        sp_raw = alpha_manual + sp_amp * sinf(2.0f * M_PI * sp_freq * (millis() / 1000.0f));
    }
    else if (mode == 4)
    { // Direct U
        sp_raw = liftingangle; // Giữ setpoint bằng góc thực để e=0
    }
    sp_raw = constrain(sp_raw, 0.0f, 40.0f);
    g_sp_raw_val = sp_raw;

    //  STATICS  khai báo tập trung để dễ quản lý 
    static float u_sw_int = 0.0f;
    static float u_prev = 0.0f;
    static float y_pred_prev = 0.0f;
    static int prev_mode = -1;
    static bool prev_run_state = false;
    static bool first_run = true;

    //  KHỞI TẠO / ĐỔI CHẾ ĐỘ 
    if (first_run || mode != prev_mode || (run_state && !prev_run_state))
    {
        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;
        g_e_int = 0.0f;
        u_sw_int = 0.0f;
        y_pred_prev = liftingangle;
        first_run = false;
    }
    prev_mode = mode;
    prev_run_state = run_state;

    //  KHOÁ TÍCH PHÂN & NEO QUỸ ĐẠO KHI DỪNG (ANTI-WINDUP) 
    if (!run_state)
    {
        g_e_int = 0.0f;
        u_sw_int = 0.0f;
        
        // Ép quỹ đạo mục tiêu bám theo thực tế để khi bật lên, sai số e = 0
        refFilter.x1 = liftingangle; 
        refFilter.x2 = 0.0f;
        
        // Reset luôn cả bộ dự báo của Smith Predictor
        g_model_nd.reset();
        g_model_wd.reset();
        y_pred_prev = liftingangle;
    }

    //  REFERENCE FILTER  để ramp tự nhiên, KHÔNG snap 
    ReferenceFilter::FilterOutput refOut = refFilter.update(sp_raw, DT);
    float alpha_ref = refOut.val, dot_alpha_ref = refOut.dot, ddot_alpha_ref = refOut.ddot;

    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        g_setpoint = alpha_ref;
        g_dot_alpha_ref = dot_alpha_ref;
        g_ddot_alpha_ref = ddot_alpha_ref;
        g_tailboardangle = tailangle;
        xSemaphoreGive(g_mutex);
    }

    if (dirty)
    {
        g_model_wd.K = -K; // u dương -> alpha giảm nên gain âm
        g_model_wd.tau1 = tau1;
        g_model_wd.L = L;
        g_model_wd.init(DT);
        g_model_nd.K = -K;
        g_model_nd.tau1 = tau1;
        g_model_nd.L = 0.0f;
        g_model_nd.init(DT);
    }

    float y_m = g_model_nd.step(u_prev, DT);
    float y_m_d = g_model_wd.step(u_prev, DT);
    float y_pred = liftingangle + (y_m - y_m_d);

    float delta_y = y_pred - y_pred_prev;

    // --- BẮT ĐẦU VÙNG CHẾT (DEADBAND) ---
    if (fabsf(delta_y) < 0.02f)
    {
        delta_y = 0.0f;
    }
    else
    {
        y_pred_prev = y_pred;
    }

    // --- KẾT THÚC VÙNG CHẾT ---

    float alpha_actual_dot_raw = delta_y / DT;
    g_dot_alpha_actual_raw = alpha_actual_dot_raw; // Update global for telemetry
    float alpha_actual_dot = filterAlpha_actual_dot.update(alpha_actual_dot_raw);

    float e = y_pred - alpha_ref, de = alpha_actual_dot - dot_alpha_ref;

    e = constrain(e, -40.0f, 40.0f);
    g_e_int = constrain(g_e_int + e * DT, -2.0f, 2.0f);

    float s = Kp * e + Ki * g_e_int + Kd * de;

    float safe_tau1 = (fabsf(tau1) < 1e-4f) ? 1e-4f : tau1;
    float a1 = 1.0f / safe_tau1, a2 = 0.0f, b = (-K) / safe_tau1;

    float u_eq = 0.0f;
    float safe_Kd = (fabsf(Kd) < 1e-4f) ? ((Kd >= 0.0f) ? 1e-4f : -1e-4f) : Kd;
    if (fabsf(b) > 1e-6f)
    {
        u_eq = (1.0f / b) * (a1 * alpha_actual_dot + a2 * y_pred + ddot_alpha_ref - (Kp / safe_Kd) * de - (Ki / safe_Kd) * e);
    }
    u_eq = constrain(u_eq, -PWM_MAX_ABS, PWM_MAX_ABS);

    float sign_s = (s > 0.0f) ? 1.0f : ((s < 0.0f) ? -1.0f : 0.0f);

    u_sw_int = constrain(u_sw_int - K2 * sign_s * DT, -2.0f, 2.0f);

    float u_sw = 0.0f;
    float b_Kd = b * safe_Kd;
    if (fabsf(b_Kd) > 1e-6f)
    {
        u_sw = (1.0f / b_Kd) * (-K1 * sqrtf(fabsf(s)) * sign_s + u_sw_int);
    }
    u_sw = constrain(u_sw, -PWM_MAX_ABS, PWM_MAX_ABS);

    /***********************************************************************************/
    const float PWM_DEADBAND = 0.1f;
    float u_out = constrain(u_eq + u_sw, -PWM_MAX_ABS, PWM_MAX_ABS);
    if (mode == 4) {
        u_out = u_direct;
    }

    float u_out_hardware = 0.0f;
    if (fabsf(u_out) > 0.05f) // Bỏ qua nhiễu siêu nhỏ
    {
        if (u_out > 0.0f)
            u_out_hardware = u_out + PWM_DEADBAND;
        else
            u_out_hardware = u_out - PWM_DEADBAND;
    }
    
    u_out_hardware = constrain(u_out_hardware, -PWM_MAX_ABS, PWM_MAX_ABS);
    
    if (run_state) {
        driveActuator(u_out_hardware);
        u_prev = u_out;
    } else {
        u_prev = 0.0f;
    }
    /*********************************************************/

    float estimatedepth = (float)calculate_estimate_depth(liftingangle, tailangle);
    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        g_liftingangle = liftingangle;
        g_e = e;
        g_de = de;
        g_s = s;
        g_u = u_out;
        g_u_eq = u_eq;
        g_u_sw = u_sw;
        g_u_sw_i = u_sw_int;
        g_estimate_depth = estimatedepth;
        g_y_pred = y_pred;
        g_dot_alpha_actual_raw = alpha_actual_dot_raw;
        g_dot_alpha_ref = dot_alpha_ref;
        g_ddot_alpha_ref = ddot_alpha_ref;
        xSemaphoreGive(g_mutex);
    }
}
"""

if sensor_task_target in content:
    content = content.replace(sensor_task_target, classes_and_controller_code + "\n" + sensor_task_target)
    print("Classes, global variables, and runController function added.")

# 3. Modify sensorReadTask to update g_lifting_filtered/g_tail_filtered and call runController()
sensor_loop_target = """        // Cập nhật an toàn vào biến dùng chung
        if (packetMutex != NULL && xSemaphoreTake(packetMutex, portMAX_DELAY) == pdTRUE)
        {
            latestPacket = tempPacket;
            xSemaphoreGive(packetMutex);
        }

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);"""

sensor_loop_replacement = """        // Cập nhật an toàn vào biến dùng chung
        if (packetMutex != NULL && xSemaphoreTake(packetMutex, portMAX_DELAY) == pdTRUE)
        {
            latestPacket = tempPacket;
            xSemaphoreGive(packetMutex);
        }

        // Cập nhật bộ lọc tín hiệu cảm biến cho bộ điều khiển
        // Thang đo: CH0 (raw) -> liftingangle (0 đến 40 độ), CH1 (raw) -> tailangle (0 đến 40 độ)
        g_lifting_filtered = filterLifting.update(((float)raw_ch0 / 8388607.0f) * 40.0f);
        g_tail_filtered = filterTail.update(((float)raw_ch1 / 8388607.0f) * 40.0f);

        // Chạy vòng quét tính toán điều khiển ở Core 0 (tần số 100Hz)
        runController();

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);"""

if sensor_loop_target in content:
    content = content.replace(sensor_loop_target, sensor_loop_replacement)
    print("sensorReadTask updated to call runController.")

# 4. Update readSerialCommand() to handle the 0x5B packet (controller configuration)
read_serial_target = """void readSerialCommand()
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
                    currentDir = dir & 0x01; // Bit 0 là Chiều quay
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
}"""

read_serial_replacement = """void readSerialCommand()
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
                    currentDir = dir & 0x01; // Bit 0 là Chiều quay
                    motorEnabledState = (dir & 0x02) != 0; // Bit 1 là Trạng thái Enable động cơ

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
                            ledcWrite(MOTOR_CONTROL_PIN, 255); // Dừng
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
            // Nhận gói tin cấu hình bộ điều khiển (57 bytes)
            if (Serial.available() >= 57)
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
                        g_mode = cfg.mode;
                        g_run_state = (cfg.run_state != 0);
                        g_model_dirty = true;
                        xSemaphoreGive(g_mutex);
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
}"""

if read_serial_target in content:
    content = content.replace(read_serial_target, read_serial_replacement)
    print("readSerialCommand updated to support 0x5B config packets.")

# 5. Update serialCommTask() to transmit ControllerTelemetryPacket (0xAA 0x56) at 50Hz
serial_comm_target = """        // 4. Truyền dữ liệu cảm biến lên PC qua Serial
        if (hasData)
        {
            Serial.write((uint8_t *)&txPacket, sizeof(SensorPacket));
        }

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);"""

serial_comm_replacement = """        // 4. Truyền dữ liệu cảm biến lên PC qua Serial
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

        // Đợi đến chu kỳ tiếp theo
        vTaskDelayUntil(&xLastWakeTime, xFrequency);"""

if serial_comm_target in content:
    content = content.replace(serial_comm_target, serial_comm_replacement)
    print("serialCommTask updated to transmit ControllerTelemetryPacket.")

# 6. Initialize g_mutex, models, and filter settings in setup()
setup_target = """    // Tạo Mutex bảo vệ dữ liệu dùng chung
    packetMutex = xSemaphoreCreateMutex();"""

setup_replacement = """    // Tạo Mutex bảo vệ dữ liệu dùng chung và dữ liệu bộ điều khiển
    packetMutex = xSemaphoreCreateMutex();
    g_mutex = xSemaphoreCreateMutex();

    // Khởi tạo các bộ lọc và mô hình quán tính
    filterLifting.alpha = 0.15f;
    filterTail.alpha = 0.15f;
    filterAlpha_actual_dot.alpha = 0.2f;
    
    g_model_wd.init(DT);
    g_model_nd.init(DT);"""

if setup_target in content:
    content = content.replace(setup_target, setup_replacement)
    print("setup function updated to initialize controller objects.")

with open(file_path, "w", encoding="utf-8") as f:
    f.write(content)

print("C++ file modifications completed successfully!")
