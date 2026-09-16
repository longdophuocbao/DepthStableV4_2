#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <Arduino.h>
#include "filters.h"
#include "model.h"

// ============================================================
// Biến toàn cục chia sẻ giữa main.cpp và controller.cpp
// ============================================================

// --- Đầu vào cảm biến (cập nhật bởi sensorReadTask) ---
extern volatile float g_lifting_filtered;
extern volatile float g_tail_filtered;

// --- Tham số điều khiển (cố định sau khi tune) ---
extern volatile float g_depth_target;
extern volatile float g_Kp;
extern volatile float g_Ki;
extern volatile float g_Kd;
extern volatile float g_K1;
extern volatile float g_K2;
extern volatile float g_K;
extern volatile float g_tau1;
extern volatile float g_L;
extern volatile float g_alpha_manual;
extern volatile float g_sp_amp;
extern volatile float g_sp_freq;
extern volatile float g_u_direct;
extern volatile bool  g_model_dirty;

// --- Offset hiệu chuẩn cảm biến ---
extern volatile float g_offsetCh0;
extern volatile float g_offsetCh1;
extern volatile float g_userOffsetCh0;
extern volatile float g_userOffsetCh1;

// --- Tham số bộ lọc & reference filter ---
extern volatile float g_fc_lifting, g_fc_tailboard, g_omega_ref, g_fc_de;

// --- Trạng thái chạy ---
extern volatile int  g_mode;
extern volatile bool g_run_state;

// --- Đầu ra / trạng thái nội bộ bộ điều khiển ---
extern volatile float g_liftingangle;
extern volatile float g_tailboardangle;
extern volatile float g_estimate_depth;
extern volatile float g_setpoint;
extern volatile float g_e_int;
extern volatile float g_e;
extern volatile float g_de;
extern volatile float g_de_raw;
extern volatile float g_s;
extern volatile float g_u;
extern volatile float g_u_eq;
extern volatile float g_u_sw;
extern volatile float g_u_sw_i;
extern volatile float g_y_pred;
extern volatile float g_sp_raw_val;
extern volatile float g_dot_alpha_ref;
extern volatile float g_ddot_alpha_ref;
extern volatile float g_dot_alpha_actual_raw;

// --- Bộ lọc & mô hình ---
extern LPF2ndOrder filterLifting;
extern LPF2ndOrder filterTailboard;
extern LPF2ndOrder filterAlpha_actual_dot;
extern MedianFilter medianLifting;
extern MedianFilter medianTailboard;
extern ReferenceFilter refFilter;
extern FirstOrderIntegratedModelWithDelay g_model_nd;
extern FirstOrderIntegratedModelWithDelay g_model_wd;
extern SemaphoreHandle_t g_mutex;

extern const float DT;

// --- Trạng thái giới hạn hành trình ---
extern volatile bool limitFwdActive;
extern volatile bool limitRevActive;

// --- Hàm giao diện ---
float calculate_estimate_depth(float liftingangle, float tailboardangle, float heightsoil);
float get_alpha_ref(float alpha, float beta_actual, float heightsoil, float depth_target);
void  initMotor();
void  driveActuator(float u);
void  runController();

#endif
