#include "controller.h"
#include "config.h"
#include <ESP32Servo.h>

// Đối tượng điều khiển động cơ DC bằng 2 kênh PWM độc lập
ESP32PWM pwmIN1;
ESP32PWM pwmIN2;

// Định nghĩa các biến toàn cục chia sẻ
volatile float g_lifting_filtered = 0.0f;
volatile float g_tail_filtered = 0.0f;
volatile float g_depth_target = 20.0f;
volatile float g_Kp = 3.2f;//2.34f;
volatile float g_Ki = 0.02f;//0.2f;
volatile float g_Kd = 1.0f;//1.2f;
volatile float g_K1 = 2.7f;//2.32f;
volatile float g_K2 = 0.01f;//0.08f;
volatile float g_K = 13.4f;
volatile float g_tau1 = 0.49f;
volatile float g_L = 0.10f;
volatile int g_mode = 1;
volatile bool g_run_state = false;
volatile float g_alpha_manual = 20.0f;
volatile float g_sp_amp = 5.0f;
volatile float g_sp_freq = 0.5f;
volatile float g_u_direct = 0.0f;
volatile bool g_model_dirty = true;

volatile float g_offsetCh0 = 1947410.0f;
volatile float g_offsetCh1 = 4231062.0f;
// volatile float g_offsetCh0 = 0.0f;
// volatile float g_offsetCh1 = 0.0f;
volatile float g_userOffsetCh0 = 0.0f;
volatile float g_userOffsetCh1 = 0.0f;

volatile float g_sp_raw_val = 0.0f;
volatile float g_e_int = 0.0f;
volatile float g_setpoint = 0.0f;
volatile float g_dot_alpha_ref = 0.0f;
volatile float g_ddot_alpha_ref = 0.0f;
volatile float g_tailboardangle = 0.0f;

volatile float g_fc_lifting = 5.0f, g_fc_tailboard = 5.0f, g_omega_ref = 2.0f, g_fc_de = 4.0f;

volatile float g_liftingangle = 0.0f;
volatile float g_e = 0.0f;
volatile float g_de = 0.0f;
volatile float g_de_raw = 0.0f;
volatile float g_s = 0.0f;
volatile float g_u = 0.0f;
volatile float g_u_eq = 0.0f;
volatile float g_u_sw = 0.0f;
volatile float g_u_sw_i = 0.0f;
volatile float g_estimate_depth = 0.0f;
volatile float g_y_pred = 0.0f;
volatile float g_dot_alpha_actual_raw = 0.0f;

LPF2ndOrder filterLifting;
LPF2ndOrder filterTailboard;
LPF2ndOrder filterAlpha_actual_dot;
MedianFilter medianLifting;
MedianFilter medianTailboard;

ReferenceFilter refFilter;
FirstOrderIntegratedModelWithDelay g_model_nd;
FirstOrderIntegratedModelWithDelay g_model_wd;
SemaphoreHandle_t g_mutex = NULL;

const float DT = 0.01f;

const float C_B2 = -0.03521f, C_B1 = 5.36830f, C_B0 = -48.1255f;
const float C_D2 = -0.03691f, C_D1 = 9.84580f, C_D0 = -75.4150f;
const float GAIN_DD_DB = 1.7314f;
const float GAIN_DA_DD = 0.1172f;

// double calculate_estimate_depth(double liftingange, double tailboardangle)
// {
//     float estimate_depth = 0.0;
//     if (tailboardangle < 0.5)
//         return 0.0;
//     estimate_depth = liftingange * 1.1 + tailboardangle * 2.0;
//     return estimate_depth;
// }

// float get_alpha_ref(float alpha, float beta_actual, float depth_target)
// {
//     float beta_pred = C_B2 * alpha * alpha + C_B1 * alpha + C_B0;
//     float delta_beta = beta_actual - beta_pred;
//     float depth_nom = C_D2 * alpha * alpha + C_D1 * alpha + C_D0;

//     float dDepth_dAlpha = 2.0f * C_D2 * alpha + C_D1;
//     float dBeta_dAlpha = 2.0f * C_B2 * alpha + C_B1;

//     float GAIN_DD_DB_local = dDepth_dAlpha / dBeta_dAlpha;
//     float GAIN_DA_DD_local = 1.0f / dDepth_dAlpha;

//     float depth_est = depth_nom + GAIN_DD_DB_local * delta_beta;
//     float depth_err = depth_target - depth_est;
//     float alpha_ref = alpha + GAIN_DA_DD_local * depth_err;

//     return fmaxf(11.0f, fminf(30.0f, alpha_ref));
//}

float calculate_estimate_depth(float liftingangle, float tailboardangle, float heightsoil)
{
    float depth = 53.76519901f;
    depth += (-0.42598060f) * liftingangle;
    depth += (1.48380231f) * tailboardangle;
    depth += (-0.40170446f) * heightsoil;
    depth += (0.04849764f) * liftingangle * liftingangle;
    depth += (-0.00073745f) * liftingangle * tailboardangle;
    depth += (-0.00000000f) * liftingangle * heightsoil;
    depth += (-0.00101260f) * tailboardangle * tailboardangle;
    depth += (0.00044869f) * tailboardangle * heightsoil;
    depth += (-0.00080609f) * heightsoil * heightsoil;
    depth -=15.0f;
    return depth;
}

float get_alpha_ref(float alpha, float beta_actual, float heightsoil, float depth_target)
{
    if (beta_actual<20.0f)
        return 15.0f;

    // Các hệ số từ hàm calculate_estimate_depth (phiên bản Ràng buộc Vật lý mới)
    const float C1 = -0.42598060f;
    const float C4 = 0.04849764f;  // Coeff: alpha*alpha
    const float C5 = -0.00073745f; // Coeff: alpha*beta
    const float C6 = 0.00000000f;  // Coeff: alpha*heightsoil

    // 1. Tính độ sâu hiện tại từ mô hình đầy đủ (đã bao gồm ảnh hưởng của địa hình qua beta_actual)
    float depth_est = (float)calculate_estimate_depth(alpha, beta_actual, heightsoil);

    // 2. Tính đạo hàm riêng chính xác theo alpha (Dựa trên mô hình đa biến)
    // dDepth/dAlpha = C1 + 2*C4*alpha + C5*beta + C6*heightsoil
    float dDepth_dAlpha = C1 + 2.0f * C4 * alpha + C5 * beta_actual + C6 * heightsoil;

    // Ràng buộc đạo hàm luôn dương (tối thiểu là 0.1) để tránh hiện tượng đảo dấu (phản hồi dương)
    dDepth_dAlpha = fmaxf(0.1f, dDepth_dAlpha);

    // 3. Kiểm soát chia cho 0 (Đã an toàn do ràng buộc >= 0.5f ở trên)
    // if (fabsf(dDepth_dAlpha) < 1e-4f)
    // {
    //     return alpha; // Nếu độ dốc quá nhỏ, giữ nguyên alpha để tránh nhảy vọt
    // }

    // 4. Tính toán sai số và cập nhật
    float depth_err = depth_target - depth_est;

    // Khi đã có Reference Filter làm mượt quỹ đạo ở vòng ngoài, K đặt bằng 1.0f để tìm điểm đích nhanh nhất
    const float K = 0.50f;
    // float alpha_ref = alpha + K * (depth_err / dDepth_dAlpha);
    float delta_alpha =
    K * (depth_err / dDepth_dAlpha);

    // Không cho Newton correction thay đổi quá lớn trong một lần
    delta_alpha = constrain(delta_alpha, -5.0f, 5.0f);

    float alpha_ref = alpha + delta_alpha;
    // 5. Giới hạn vật lý
    return fmaxf(5.0f, fminf(35.0f, alpha_ref));
}

void initMotor()
{
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);
    pwmIN1.attachPin(PIN_MOTOR_IN1, PWM_FREQ_HZ, PWM_BITS);
    pwmIN2.attachPin(PIN_MOTOR_IN2, PWM_FREQ_HZ, PWM_BITS);
}

void driveActuator(float pwm_val)
{
    pwm_val = constrain(pwm_val, -PWM_MAX_ABS, PWM_MAX_ABS);

    bool fwdLimit = limitFwdActive || (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
    bool revLimit = limitRevActive || (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);

    // Bảo vệ hành trình: dừng chiều di chuyển nếu chạm công tắc tương ứng
    if (pwm_val > 0.0f && fwdLimit)
    {
        pwm_val = 0.0f;
    }
    else if (pwm_val < 0.0f && revLimit)
    {
        pwm_val = 0.0f;
    }

    if (pwm_val > 0.0f)
    {
        pwmIN1.writeScaled(pwm_val);
        pwmIN2.writeScaled(0.0f);
    }
    else if (pwm_val < 0.0f)
    {
        pwmIN1.writeScaled(0.0f);
        pwmIN2.writeScaled(fabsf(pwm_val));
    }
    else
    {
        pwmIN1.writeScaled(0.0f);
        pwmIN2.writeScaled(0.0f);
    }

    g_u = pwm_val * 255.0f; // Quy đổi ra dải [-255, 255] để hiển thị lên đồ thị telemetry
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


    static float sp_raw = 20.0f;

    if (mode == 0)
    {
        sp_raw = (float)get_alpha_ref(liftingangle, tailangle, 40.0, depth_target);
    }
    else if (mode == 1)
    {
        sp_raw = alpha_manual;
    }
    else if (mode == 2)
    {
        float period = 1.0f / (sp_freq > 0.001f ? sp_freq : 0.001f);
        float time_in_period = fmodf(millis() / 1000.0f, period);
        sp_raw = alpha_manual + (time_in_period < period / 2.0f ? sp_amp : -sp_amp);
    }
    else if (mode == 3)
    {
        sp_raw = alpha_manual + sp_amp * sinf(2.0f * M_PI * sp_freq * (millis() / 1000.0f));
    }
    else if (mode == 4)
    {
        sp_raw = liftingangle;
    }

    sp_raw = constrain(sp_raw, 0.0f, 40.0f);
    g_sp_raw_val = sp_raw;

    static float u_sw_int = 0.0f;
    static float u_prev = 0.0f;
    static float y_pred_prev = 0.0f;

    static int prev_mode = -1;
    static bool prev_run_state = false;
    static bool first_run = true;

    if (first_run || mode != prev_mode || (run_state && !prev_run_state))
    {
        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;
        g_e_int = 0.0f;
        u_sw_int = 0.0f;
        y_pred_prev = liftingangle;
        first_run = false;
    }
    bool just_stopped = (prev_run_state && !run_state);
    prev_mode = mode;
    prev_run_state = run_state;

    float estimatedepth = (float)calculate_estimate_depth(liftingangle, tailangle, 40.0);

    // =========================================
    // UPDATE MODEL DÙ RUN HAY STOP
    // =========================================
    if (dirty)
    {
        g_model_wd.K = -K;
        g_model_wd.tau1 = tau1;
        g_model_wd.L = L;
        g_model_wd.init(DT);
        g_model_nd.K = -K;
        g_model_nd.tau1 = tau1;
        g_model_nd.L = 0.0f;
        g_model_nd.init(DT);
    }

    if (run_state)
    {

        ReferenceFilter::FilterOutput refOut = refFilter.update(sp_raw, DT);
        float alpha_ref = refOut.val, dot_alpha_ref = refOut.dot, ddot_alpha_ref = refOut.ddot;

        // Giới hạn biên độ gia tốc tham chiếu để tránh ép xi-lanh bão hòa
        // ddot_alpha_ref = constrain(ddot_alpha_ref, -15.0f, 15.0f); // deg/s^2

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_setpoint = alpha_ref;
            g_dot_alpha_ref = dot_alpha_ref;
            g_ddot_alpha_ref = ddot_alpha_ref;
            g_tailboardangle = tailangle;
            xSemaphoreGive(g_mutex);
        }

        // --- Cập nhật khối Smith Predictor ---
        float y_m = g_model_nd.step(u_prev, DT);
        float y_m_d = g_model_wd.step(u_prev, DT);

        float y_pred = liftingangle + (y_m - y_m_d);

        float delta_y = y_pred - y_pred_prev;
        y_pred_prev = y_pred;

        float alpha_actual_dot_raw = delta_y / DT;
        float alpha_actual_dot = filterAlpha_actual_dot.update(alpha_actual_dot_raw);

        // --- Cập nhật sai số dạng e = ref - y ---
        float e = alpha_ref - y_pred;
        float de = dot_alpha_ref - alpha_actual_dot;
        float de_raw = dot_alpha_ref - alpha_actual_dot_raw;

        e = constrain(e, -40.0f, 40.0f);
        g_e_int = constrain(g_e_int + e * DT, -1.0f, 1.0f);

        float s = Kp * e + Ki * g_e_int + Kd * de;

        float safe_tau1 = (fabsf(tau1) < 1e-4f) ? 1e-4f : tau1;

        // Cấu trúc lại bộ điều khiển: s_dot = F(x) + G(x)*u
        float F = Kp * de + Ki * e + Kd * (ddot_alpha_ref + (1.0f / safe_tau1) * alpha_actual_dot);
        float G = (Kd * K) / safe_tau1;

        float u_eq = 0.0f;
        if (fabsf(G) > 1e-6f)
        {
            u_eq = -F / G;
        }
        u_eq = constrain(u_eq, -1.0f, 1.0f);

        float sign_s = (s > 0.0f) ? 1.0f : ((s < 0.0f) ? -1.0f : 0.0f);

        u_sw_int = constrain(u_sw_int - K2 * sign_s * DT, -3.0f, 3.0f);

        float u_sw = 0.0f;
        if (fabsf(G) > 1e-6f)
        {
            u_sw = (1.0f / G) * (-K1 * sqrtf(fabsf(s)) * sign_s + u_sw_int);
        }
        u_sw = constrain(u_sw, -1.0f, 1.0f);

        // Chuẩn hóa tín hiệu điều khiển tổng hợp trong dải [-1.0, 1.0]
        float u_out_normalized = constrain(u_eq + u_sw, -1.0f, 1.0f);

        // Ánh xạ tín hiệu điều khiển từ dải chuẩn hóa [-1, 1] sang dải xung PWM thực tế [-255, 255]
        float u_out_scaled = u_out_normalized * 255.0f;
        float u_normalized = 0.0f;
        if (mode == 4)
        {
            u_out_scaled = u_direct;
            u_normalized = u_direct / 255.0f;
        }
        else
        {
            u_normalized = u_out_normalized;
        }

        // Sử dụng tín hiệu điều khiển tuyến tính trực tiếp để tránh hiện tượng Limit Cycle (dao động quanh điểm đặt)
        float u_out_hardware = u_normalized;
        u_out_hardware = constrain(u_out_hardware, -PWM_MAX_ABS, PWM_MAX_ABS);

        driveActuator(u_out_hardware);
        u_prev = u_out_hardware;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_liftingangle = liftingangle;
            g_e = e;
            g_de = de;
            g_de_raw = de_raw;
            g_s = s;
            g_u = u_out_scaled;           // Quy đổi sang dải PWM thực tế để đẩy lên đồ thị telemetry
            g_u_eq = u_eq * 255.0f;       // Quy đổi thành phần u_eq sang dải PWM
            g_u_sw = u_sw * 255.0f;       // Quy đổi thành phần u_sw sang dải PWM
            g_u_sw_i = u_sw_int * 255.0f; // Quy đổi thành phần tích phân tích lũy sang dải PWM
            g_estimate_depth = estimatedepth;
            g_y_pred = y_pred;
            g_dot_alpha_actual_raw = alpha_actual_dot_raw;
            xSemaphoreGive(g_mutex);
        }
    }
    else
    {
        // Khi dừng (Stop): Reset các biến tích phân và bỏ qua tính toán SMC để tránh windup/bão hòa
        g_e_int = 0.0f;
        u_sw_int = 0.0f;
        u_prev = 0.0f;

        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;

        g_model_nd.reset();
        g_model_wd.reset();
        y_pred_prev = liftingangle;

        if (just_stopped)
        {
            driveActuator(0.0f); // Chỉ ngắt động cơ một lần khi vừa dừng
        }

        float alpha_ref = sp_raw;
        // float e = alpha_ref - liftingangle;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_liftingangle = liftingangle;
            g_e = 0.0f;
            g_de = 0.0f;
            g_de_raw = 0.0f;
            g_s = 0.0f;
            if (just_stopped)
            {
                g_u = 0.0f;
            }
            g_u_eq = 0.0f;
            g_u_sw = 0.0f;
            g_u_sw_i = 0.0f;
            g_estimate_depth = estimatedepth;
            g_y_pred = liftingangle;
            g_dot_alpha_actual_raw = 0.0f;
            g_setpoint = alpha_ref;
            g_dot_alpha_ref = 0.0f;
            g_ddot_alpha_ref = 0.0f;
            g_tailboardangle = tailangle;
            xSemaphoreGive(g_mutex);
        }
    }
}
