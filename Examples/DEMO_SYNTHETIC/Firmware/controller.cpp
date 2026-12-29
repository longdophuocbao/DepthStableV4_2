#include "controller.h"
#include "usb_telemetry.h"
#include "config.h"
#include <ESP32Servo.h>

// Đối tượng điều khiển động cơ DC bằng 2 kênh PWM độc lập
ESP32PWM pwmIN1;
ESP32PWM pwmIN2;

// Định nghĩa các biến toàn cục chia sẻ
volatile float g_lifting_filtered = 0.0f;
volatile float g_tail_filtered    = 0.0f;
volatile float g_depth_target     = 20.0f;
volatile float g_height_soil_mm   = 40.0f;
volatile float g_Kp   = 3.2f;
volatile float g_Ki   = 0.02f;
volatile float g_Kd   = 1.0f;
volatile float g_K1   = 2.7f;
volatile float g_K2   = 0.01f;
volatile float g_K    = 13.4f;
volatile float g_tau1 = 0.49f;
volatile float g_L    = 0.10f;
volatile int   g_mode = 1;
volatile bool  g_run_state    = false;
volatile float g_alpha_manual = 20.0f;
volatile float g_u_direct     = 0.0f;
volatile bool  g_model_dirty  = true;

volatile float g_offsetCh0     = 1947410.0f;
volatile float g_offsetCh1     = 4231062.0f;
volatile float g_userOffsetCh0 = 0.0f;
volatile float g_userOffsetCh1 = 0.0f;

volatile float g_sp_raw_val       = 0.0f;
volatile float g_e_int            = 0.0f;
volatile float g_setpoint         = 0.0f;
volatile float g_dot_alpha_ref    = 0.0f;
volatile float g_ddot_alpha_ref   = 0.0f;
volatile float g_tailboardangle   = 0.0f;

volatile float g_fc_lifting = 5.0f, g_fc_tailboard = 5.0f, g_omega_ref = 2.0f, g_fc_de = 4.0f;

volatile float g_liftingangle         = 0.0f;
volatile float g_e                    = 0.0f;
volatile float g_de                   = 0.0f;
volatile float g_de_raw               = 0.0f;
volatile float g_s                    = 0.0f;
volatile float g_u                    = 0.0f;
volatile float g_u_eq                 = 0.0f;
volatile float g_u_sw                 = 0.0f;
volatile float g_u_sw_i               = 0.0f;
volatile float g_estimate_depth       = 0.0f;
volatile float g_y_pred               = 0.0f;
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

// Tốc độ PWM khi thực hiện Home (giảm lifting về 0)
// Verified Home direction: positive PWM to FWD (GPIO 33).
const float HOME_PWM_SPEED = 0.35f;

const float C_B2 = -0.03521f, C_B1 = 5.36830f, C_B0 = -48.1255f;
const float C_D2 = -0.03691f, C_D1 = 9.84580f, C_D0 = -75.4150f;
const float GAIN_DD_DB = 1.7314f;
const float GAIN_DA_DD = 0.1172f;

// ============================================================
// Ước lượng độ sâu cày từ góc lifting, tailboard, chiều cao đất
// ============================================================
float calculate_estimate_depth(float liftingangle, float tailboardangle, float heightsoil)
{
    float depth = 53.76519901f;
    depth += (-0.42598060f) * liftingangle;
    depth += ( 1.48380231f) * tailboardangle;
    depth += (-0.40170446f) * heightsoil;
    depth += ( 0.04849764f) * liftingangle  * liftingangle;
    depth += (-0.00073745f) * liftingangle  * tailboardangle;
    depth += ( 0.00000000f) * liftingangle  * heightsoil;
    depth += (-0.00101260f) * tailboardangle * tailboardangle;
    depth += ( 0.00044869f) * tailboardangle * heightsoil;
    depth += (-0.00080609f) * heightsoil    * heightsoil;
    depth -= 15.0f;
    return depth;
}

// ============================================================
// Tính góc tay nâng tham chiếu từ độ sâu mục tiêu (Newton step)
// ============================================================
float get_alpha_ref(float alpha, float beta_actual, float heightsoil, float depth_target)
{
    if (beta_actual < 20.0f)
        return 15.0f;

    const float C1 = -0.42598060f;
    const float C4 =  0.04849764f;
    const float C5 = -0.00073745f;
    const float C6 =  0.00000000f;

    float depth_est   = (float)calculate_estimate_depth(alpha, beta_actual, heightsoil);
    float dDepth_dAlpha = C1 + 2.0f * C4 * alpha + C5 * beta_actual + C6 * heightsoil;
    dDepth_dAlpha = fmaxf(0.1f, dDepth_dAlpha);

    float depth_err  = depth_target - depth_est;
    const float K    = 0.50f;
    float delta_alpha = K * (depth_err / dDepth_dAlpha);
    delta_alpha = constrain(delta_alpha, -5.0f, 5.0f);

    float alpha_ref = alpha + delta_alpha;
    return fmaxf(5.0f, fminf(35.0f, alpha_ref));
}

// ============================================================
// Khởi tạo động cơ
// ============================================================
void initMotor()
{
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);
    pwmIN1.attachPin(PIN_MOTOR_IN1, PWM_FREQ_HZ, PWM_BITS);
    pwmIN2.attachPin(PIN_MOTOR_IN2, PWM_FREQ_HZ, PWM_BITS);
}

// ============================================================
// Truyền động cơ — tự bảo vệ hành trình bằng limit switch
// ============================================================
void driveActuator(float pwm_val)
{
    pwm_val = constrain(pwm_val, -PWM_MAX_ABS, PWM_MAX_ABS);

    bool fwdLimit = (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);
    bool revLimit = (digitalRead(LIMIT_SWITCH_REV_PIN) == HIGH);

    if (pwm_val > 0.0f && fwdLimit)
        pwm_val = 0.0f;
    else if (pwm_val < 0.0f && revLimit)
        pwm_val = 0.0f;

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

#if USB_EXPERIMENT
    observedLimits=fwdLimit|(revLimit<<1);
    appliedDuty=pwm_val;
#endif
    g_u = pwm_val * 255.0f; // Quy đổi ra dải [-255, 255] để hiển thị telemetry
}

// ============================================================
// Vòng điều khiển chính — gọi ở 100Hz
// Mode 0: Auto (depth → alpha_ref → PID-SMC)
// Mode 1: Manual (alpha_manual cố định, motor dừng)
// Mode 2: Home (giảm lifting về 0 cho đến khi chạm FWD limit)
// Mode 3: Direct PWM (u_direct trực tiếp)
// ============================================================
void runController(float time_s, float liftRaw, float tailRaw)
{
    float liftingangle = g_lifting_filtered;
    float tailangle    = g_tail_filtered;
    float depth_target, height_soil, Kp, Ki, Kd, K1, K2, K, tau1, L, alpha_manual, u_direct;
    int  mode;
    bool run_state, dirty = false;

    if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        depth_target = g_depth_target;
        height_soil = g_height_soil_mm;
        Kp           = g_Kp;
        Ki           = g_Ki;
        Kd           = g_Kd;
        K1           = g_K1;
        K2           = g_K2;
        K            = g_K;
        tau1         = g_tau1;
        L            = g_L;
        mode         = g_mode;
        run_state    = g_run_state;
        alpha_manual = g_alpha_manual;
        u_direct     = g_u_direct;
        dirty        = g_model_dirty;
        g_model_dirty = false;
        xSemaphoreGive(g_mutex);
    }
    else
        return;

    // --- Tính setpoint thô theo mode ---
    static float sp_raw = 20.0f;

    if (mode == 0) // Auto
    {
        sp_raw = (float)get_alpha_ref(liftingangle, tailangle, height_soil, depth_target);
    }
    else if (mode == 1) // Manual
    {
        sp_raw = alpha_manual;
    }
    else if (mode == 2 || mode == 3) // Home / Direct PWM: setpoint không dùng đến
    {
        sp_raw = liftingangle;
    }

    sp_raw = constrain(sp_raw, 0.0f, 40.0f);
    g_sp_raw_val = sp_raw;

    // --- Biến trạng thái tĩnh ---
    static float u_sw_int    = 0.0f;
    static float u_prev      = 0.0f;
    static float y_pred_prev = 0.0f;

    static int  prev_mode      = -1;
    static bool prev_run_state = false;
    static bool first_run      = true;

#if USB_EXPERIMENT
    auto &r=capture;
    r.height_soil_mm=height_soil;r.run_state=run_state;r.u_direct=u_direct;
    r.sp_raw=sp_raw;r.u_prev=u_prev;
    r.controller_reset=first_run || mode!=prev_mode || (run_state && !prev_run_state);
    r.model_reset=dirty || mode==2 || !run_state;
    r.ref_x1=refFilter.x1;r.ref_x2=refFilter.x2;r.ref_zeta=refFilter.zeta;
    r.ref_vmax=refFilter.vmax;r.ref_amax=refFilter.amax;
    r.pre_y_nd=g_model_nd.y;r.pre_v_nd=g_model_nd.v;
    r.pre_y_wd=g_model_wd.y;r.pre_v_wd=g_model_wd.v;
    r.pre_e_int=g_e_int;r.pre_sw_int=u_sw_int;r.pre_pred=y_pred_prev;
    r.delay_steps=g_model_wd.delay_steps;r.history_index=g_model_wd.history_index;
    memcpy(r.history,g_model_wd.u_history,sizeof(r.history));
#endif
    // Reset khi lần đầu, đổi mode, hoặc khi run vừa được kích hoạt
    if (first_run || mode != prev_mode || (run_state && !prev_run_state))
    {
        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;
        g_e_int      = 0.0f;
        u_sw_int     = 0.0f;
        y_pred_prev  = liftingangle;
        first_run    = false;
    }
    bool just_stopped = (prev_run_state && !run_state);
    prev_mode      = mode;
    prev_run_state = run_state;

    float estimatedepth = (float)calculate_estimate_depth(liftingangle, tailangle, height_soil);

#if USB_EXPERIMENT
    // rxKeys order in MonitorControl.html. Only the control task writes the
    // integral. Filter settings and user angle offsets are fixed at startup.
    const auto publish = [&](float pred, float velocity, float ref, float dref, float ddref,
                             float err, float deriv, float surface, float command,
                             float eq, float sw, float integralSw) {
        const float base[38]={
            time_s, pred, estimatedepth, static_cast<float>(mode),
            liftRaw, liftingangle, tailRaw, tailangle, velocity,
            depth_target, ref, dref, ddref, alpha_manual, g_omega_ref,
            err, deriv, surface, command, eq, sw, integralSw,
            Kp, Ki, Kd, K1, K2, K, tau1, L, g_fc_lifting, g_fc_tailboard,
            g_userOffsetCh0, g_userOffsetCh1, g_e_int, g_fc_de, 0.f, 0.f
        };
        memcpy(r.values,base,sizeof(base));
        r.u_applied=appliedDuty;
        r.pwm_in1=fmaxf(0,appliedDuty);r.pwm_in2=fmaxf(0,-appliedDuty);
        r.limit_fwd=observedLimits&1;r.limit_rev=observedLimits>>1;
        r.home_reached=(mode==2 && r.limit_fwd)||r.control_state==4;
        r.depth_error=depth_target-estimatedepth;
        r.y_model_nd=g_model_nd.y;r.y_model_wd=g_model_wd.y;
        r.v_model_nd=g_model_nd.v;r.v_model_wd=g_model_wd.v;
        r.u_sw_int_raw=u_sw_int;
        r.saturation_flag=(fabsf(r.u_unsat)>1.f) | ((r.u_normalized!=r.u_hardware)<<1) | ((r.u_applied!=r.u_hardware)<<2);
        r.execution_us=esp_timer_get_time()-r.timestamp_us;
        r.deadline_miss=r.execution_us>=10000;
        enqueueUsb(r);
    };
#endif

    // --- Cập nhật mô hình Smith Predictor nếu tham số thay đổi ---
    if (dirty)
    {
        g_model_wd.K    = -K;  g_model_wd.tau1 = tau1;  g_model_wd.L = L;
        g_model_wd.init(DT);
        g_model_nd.K    = -K;  g_model_nd.tau1 = tau1;  g_model_nd.L = 0.0f;
        g_model_nd.init(DT);
    }

    // ============================================================
    // MODE 2: HOME — giảm lifting về 0 cho đến khi chạm FWD limit
    // ============================================================
    if (mode == 2)
    {
        bool homeReached = (digitalRead(LIMIT_SWITCH_FWD_PIN) == HIGH);

#if USB_EXPERIMENT
        r.u_normalized=r.u_hardware=r.u_unsat=homeReached?0.f:HOME_PWM_SPEED;
#endif
        driveActuator(homeReached ? 0.0f : HOME_PWM_SPEED);

        // Reset toàn bộ trạng thái PID để sẵn sàng cho lần chạy tiếp theo
        g_e_int  = 0.0f;
        u_sw_int = 0.0f;
        u_prev   = 0.0f;
        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;
        g_model_nd.reset();
        g_model_wd.reset();
        y_pred_prev = liftingangle;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_liftingangle      = liftingangle;
            g_tailboardangle    = tailangle;
            g_estimate_depth    = estimatedepth;
            g_setpoint          = 0.0f;
            g_e                 = 0.0f;
            g_de                = 0.0f;
            g_de_raw            = 0.0f;
            g_s                 = 0.0f;
            g_u_eq              = 0.0f;
            g_u_sw              = 0.0f;
            g_u_sw_i            = 0.0f;
            g_y_pred            = liftingangle;
            g_dot_alpha_ref     = 0.0f;
            g_ddot_alpha_ref    = 0.0f;
            g_dot_alpha_actual_raw = 0.0f;
            xSemaphoreGive(g_mutex);
        }
#if USB_EXPERIMENT
        publish(liftingangle, 0, 0, 0, 0, 0, 0, 0, g_u, 0, 0, 0);
#endif
        return;
    }

    // ============================================================
    // RUN STATE: PID-SMC (mode 0, 1) hoặc Direct PWM (mode 3)
    // ============================================================
    if (run_state)
    {
        ReferenceFilter::FilterOutput refOut = refFilter.update(sp_raw, DT);
        float alpha_ref      = refOut.val;
        float dot_alpha_ref  = refOut.dot;
        float ddot_alpha_ref = refOut.ddot;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_setpoint       = alpha_ref;
            g_dot_alpha_ref  = dot_alpha_ref;
            g_ddot_alpha_ref = ddot_alpha_ref;
            g_tailboardangle = tailangle;
            xSemaphoreGive(g_mutex);
        }

        // --- Smith Predictor ---
        float y_m   = g_model_nd.step(u_prev, DT);
        float y_m_d = g_model_wd.step(u_prev, DT);
        float y_pred = liftingangle + (y_m - y_m_d);

        float delta_y = y_pred - y_pred_prev;
        y_pred_prev   = y_pred;

        float alpha_actual_dot_raw = delta_y / DT;
        float alpha_actual_dot     = filterAlpha_actual_dot.update(alpha_actual_dot_raw);

        // --- Sai số ---
        float e      = alpha_ref - y_pred;
        float de     = dot_alpha_ref - alpha_actual_dot;
        float de_raw = dot_alpha_ref - alpha_actual_dot_raw;

        e = constrain(e, -40.0f, 40.0f);
        g_e_int = constrain(g_e_int + e * DT, -1.0f, 1.0f);

        float s = Kp * e + Ki * g_e_int + Kd * de;

        float safe_tau1 = (fabsf(tau1) < 1e-4f) ? 1e-4f : tau1;

        // --- Thành phần điều khiển tương đương (u_eq) ---
        float F = Kp * de + Ki * e + Kd * (ddot_alpha_ref + (1.0f / safe_tau1) * alpha_actual_dot);
        float G = (Kd * K) / safe_tau1;

        float u_eq = 0.0f;
        if (fabsf(G) > 1e-6f)
            u_eq = -F / G;
        u_eq = constrain(u_eq, -1.0f, 1.0f);

        // --- Thành phần chuyển mạch STA (u_sw) ---
        float sign_s = (s > 0.0f) ? 1.0f : ((s < 0.0f) ? -1.0f : 0.0f);
        u_sw_int = constrain(u_sw_int - K2 * sign_s * DT, -3.0f, 3.0f);

        float u_sw = 0.0f;
        if (fabsf(G) > 1e-6f)
            u_sw = (1.0f / G) * (-K1 * sqrtf(fabsf(s)) * sign_s + u_sw_int);
        u_sw = constrain(u_sw, -1.0f, 1.0f);

        float u_out_normalized = constrain(u_eq + u_sw, -1.0f, 1.0f);
        float u_out_scaled     = u_out_normalized * 255.0f;
        float u_normalized     = 0.0f;

        // --- Mode 3: Direct PWM ghi đè tín hiệu điều khiển ---
        if (mode == 3)
        {
            u_out_scaled = u_direct;
            u_normalized = u_direct / 255.0f;
        }
        else
        {
            u_normalized = u_out_normalized;
        }

        float u_out_hardware = constrain(u_normalized, -PWM_MAX_ABS, PWM_MAX_ABS);
#if USB_EXPERIMENT
        r.u_unsat=u_eq+u_sw;r.u_normalized=u_normalized;r.u_hardware=u_out_hardware;
        r.dot_alpha_filtered=alpha_actual_dot;r.de_raw=de_raw;
#endif
        driveActuator(u_out_hardware);
        u_prev = u_out_hardware;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_liftingangle         = liftingangle;
            g_e                    = e;
            g_de                   = de;
            g_de_raw               = de_raw;
            g_s                    = s;
            g_u                    = u_out_scaled;
            g_u_eq                 = u_eq * 255.0f;
            g_u_sw                 = u_sw * 255.0f;
            g_u_sw_i               = u_sw_int * 255.0f;
            g_estimate_depth       = estimatedepth;
            g_y_pred               = y_pred;
            g_dot_alpha_actual_raw = alpha_actual_dot_raw;
            xSemaphoreGive(g_mutex);
        }
#if USB_EXPERIMENT
        publish(y_pred, alpha_actual_dot_raw, alpha_ref, dot_alpha_ref, ddot_alpha_ref,
                e, de, s, u_out_scaled, u_eq * 255.f, u_sw * 255.f, u_sw_int * 255.f);
#endif
    }
    else
    {
        // ============================================================
        // STOP STATE: Reset tích phân, dừng động cơ
        // ============================================================
        g_e_int  = 0.0f;
        u_sw_int = 0.0f;
        u_prev   = 0.0f;

        refFilter.x1 = liftingangle;
        refFilter.x2 = 0.0f;

        g_model_nd.reset();
        g_model_wd.reset();
        y_pred_prev = liftingangle;

        if (just_stopped)
            driveActuator(0.0f); // Chỉ ngắt động cơ một lần khi vừa dừng

        float alpha_ref = sp_raw;

        if (g_mutex != NULL && xSemaphoreTake(g_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            g_liftingangle         = liftingangle;
            g_e                    = 0.0f;
            g_de                   = 0.0f;
            g_de_raw               = 0.0f;
            g_s                    = 0.0f;
            if (just_stopped) g_u  = 0.0f;
            g_u_eq                 = 0.0f;
            g_u_sw                 = 0.0f;
            g_u_sw_i               = 0.0f;
            g_estimate_depth       = estimatedepth;
            g_y_pred               = liftingangle;
            g_dot_alpha_actual_raw = 0.0f;
            g_setpoint             = alpha_ref;
            g_dot_alpha_ref        = 0.0f;
            g_ddot_alpha_ref       = 0.0f;
            g_tailboardangle       = tailangle;
            xSemaphoreGive(g_mutex);
        }
#if USB_EXPERIMENT
        publish(liftingangle, 0, alpha_ref, 0, 0, 0, 0, 0, g_u, 0, 0, 0);
#endif
    }
}
