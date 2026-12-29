#pragma once
#include <Arduino.h>
#include "config.h"
struct UsbSample {
    float values[38];
    uint64_t timestamp_us;
    int32_t sample_id, dt_us, execution_us, deadline_miss, usb_drop_count, adc_ch0_raw, adc_ch1_raw, adc_ch0_valid, adc_ch1_valid, sensor_status, run_state, control_source, control_state, stop_reason, limit_fwd, limit_rev, home_reached, saturation_flag, motor_pulse_interval_us, motor_pulse_age_us, controller_reset, model_reset, delay_steps, history_index;
    float adc_offset_ch0, adc_offset_ch1, height_soil_mm, u_direct, u_unsat, u_normalized, u_hardware, u_applied, pwm_in1, pwm_in2, sp_raw, depth_error, dot_alpha_filtered, de_raw, y_model_nd, y_model_wd, v_model_nd, v_model_wd, u_prev, u_sw_int_raw, ref_x1, ref_x2, ref_zeta, ref_vmax, ref_amax, pre_y_nd, pre_v_nd, pre_y_wd, pre_v_wd, pre_e_int, pre_sw_int, pre_pred, pre_lift_x1, pre_lift_x2, pre_lift_y1, pre_lift_y2, pre_tail_x1, pre_tail_x2, pre_tail_y1, pre_tail_y2, pre_dot_x1, pre_dot_x2, pre_dot_y1, pre_dot_y2;
    float history[64];
};
static_assert(sizeof(UsbSample)==688, "wire layout mismatch");
extern UsbSample capture;
extern float appliedDuty;
extern uint8_t observedLimits;
extern uint32_t currentDrops();
void startUsbTelemetry();
void enqueueUsb(const UsbSample &sample);

inline uint16_t fieldCRC(const uint8_t* p, size_t length){
    uint16_t c=0xffff;
    while(length--){
        c^=uint16_t(*p++)<<8;
        for(int j=0;j<8;j++) c=(c&0x8000)?(c<<1)^0x1021:c<<1;
    }
    return c;
}
struct UsbFrame {
    uint8_t header[4];
    uint8_t payload[sizeof(UsbSample)];
    uint8_t crc[2];
    void encode(const UsbSample& sample){
        header[0]=0xaa;header[1]=0x64;header[2]=sizeof(sample)&255;header[3]=sizeof(sample)>>8;
        memcpy(payload,&sample,sizeof(sample));
        uint16_t sum=fieldCRC(payload,sizeof(sample));
        crc[0]=sum&255;crc[1]=sum>>8;
    }
};
