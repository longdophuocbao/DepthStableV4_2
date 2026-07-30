import os
import sys
import time
import struct
import serial
import serial.tools.list_ports
import numpy as np
import scipy.optimize as opt
import pandas as pd

# Define structures matching ESP32 firmware
# ControllerConfigPacket (86 bytes)
CFG_STRUCT_FORMAT = '<21fBB'  # 21 floats, 2 uint8
CFG_SIZE = struct.calcsize(CFG_STRUCT_FORMAT)

# ControllerTelemetryPacket (56 bytes)
TEL_STRUCT_FORMAT = '<BB13fBB'
TEL_SIZE = struct.calcsize(TEL_STRUCT_FORMAT)

# ControllerParamsPacket (89 bytes)
PARAM_STRUCT_FORMAT = '<BB21fBBB'
PARAM_SIZE = struct.calcsize(PARAM_STRUCT_FORMAT)

def calculate_checksum(data):
    return sum(data) & 0xFF

def scan_esp32_port():
    print("Scanning available COM ports...")
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        print(f"Checking port: {p.device} ({p.description})")
        try:
            ser = serial.Serial()
            ser.port = p.device
            ser.baudrate = 115200
            ser.timeout = 1.0
            ser.dtr = False
            ser.rts = False
            ser.open()
            # Read some bytes to check if it's sending the expected headers
            start_time = time.time()
            buffer = bytearray()
            while time.time() - start_time < 2.0:
                if ser.in_waiting > 0:
                    buffer.extend(ser.read(ser.in_waiting))
                    # Look for 0xAA 0x55 (Sensor) or 0xAA 0x56 (Telemetry) or 0xAA 0x57 (Params)
                    for i in range(len(buffer) - 1):
                        if buffer[i] == 0xAA and buffer[i+1] in [0x55, 0x56, 0x57]:
                            print(f"--> Found ESP32 on port {p.device}!")
                            ser.close()
                            return p.device
            ser.close()
        except serial.SerialException as e:
            print(f"Could not open port {p.device}: {e}")
            if "PermissionError" in str(e) or "Access is denied" in str(e):
                print(f"Warning: Port {p.device} is in use. Please disconnect it in Chrome/Edge Web Dashboard.")
    return None

def collect_data(port):
    print(f"Connecting to {port}...")
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.1
    ser.dtr = False
    ser.rts = False
    ser.open()
    
    # 1. Listen for current offsets from ControllerParamsPacket (0xAA 0x57)
    print("Listening for current calibration offsets from ESP32...")
    offset_ch0 = 1947410.0
    offset_ch1 = 4231062.0
    user_offset_ch0 = 0.0
    user_offset_ch1 = 0.0
    
    start_time = time.time()
    found_offsets = False
    buffer = bytearray()
    
    while time.time() - start_time < 3.0:
        if ser.in_waiting > 0:
            buffer.extend(ser.read(ser.in_waiting))
            while len(buffer) >= PARAM_SIZE:
                idx = -1
                for i in range(len(buffer) - 1):
                    if buffer[i] == 0xAA and buffer[i+1] == 0x57:
                        idx = i
                        break
                if idx == -1:
                    if buffer[-1] == 0xAA:
                        buffer = buffer[-1:]
                    else:
                        buffer.clear()
                    break
                
                if idx > 0:
                    buffer = buffer[idx:]
                    
                if len(buffer) < PARAM_SIZE:
                    break
                
                packet_data = buffer[:PARAM_SIZE]
                checksum_received = packet_data[-1]
                checksum_calc = calculate_checksum(packet_data[:-1])
                
                if checksum_received == checksum_calc:
                    unpacked = struct.unpack(PARAM_STRUCT_FORMAT, packet_data)
                    offset_ch0 = unpacked[15]
                    offset_ch1 = unpacked[16]
                    user_offset_ch0 = unpacked[17]
                    user_offset_ch1 = unpacked[18]
                    print(f"Offsets received: offsetCh0={offset_ch0}, offsetCh1={offset_ch1}, userOffsetCh0={user_offset_ch0}, userOffsetCh1={user_offset_ch1}")
                    found_offsets = True
                    break
                else:
                    buffer = buffer[2:]
            if found_offsets:
                break
                
    if not found_offsets:
        print("Could not read parameters from ESP32, using default calibration offsets.")

    # 2. Construct and send Config Packet to start Manual Mode test
    print("Preparing config packet to run Manual Mode test at angle 20.0...")
    # Noise-robust parameters with Kd=1.0:
    Kp = 4.0000
    Ki = 0.0000
    Kd = 1.0000  # fixed to 1.0
    K1 = 3.0000
    K2 = 0.0100
    K = 8.2286
    tau1 = 0.4861
    L = 0.0330
    fc_lift = 2.2100
    fc_tail = 10.0
    fc_de = 1.0000
    omega_ref = 6.0000
    
    # 21 floats in ControllerConfigPacket
    floats = [
        20.0, Kp, Ki, Kd, K1, K2, K, tau1, L, 20.0, 5.0, 0.1, 0.0,  # alpha_manual = 20.0
        offset_ch0, offset_ch1, user_offset_ch0, user_offset_ch1,
        fc_lift, fc_tail, fc_de, omega_ref
    ]
    mode = 1 # Manual Mode (constant setpoint)
    run_state = 1 # START
    
    cfg_payload = struct.pack(CFG_STRUCT_FORMAT, *floats, mode, run_state)
    sum_bytes = 0x5B + sum(cfg_payload)
    checksum = sum_bytes & 0xFF
    end_marker = 0xA5
    
    config_packet = bytearray([0x5B]) + cfg_payload + bytearray([checksum, end_marker])
    
    # Write to Serial
    ser.reset_input_buffer()
    ser.write(config_packet)
    print("Sent config packet to start test.")
    
    # 3. Log telemetry data for 50 seconds
    LOG_DURATION = 50.0
    print(f"Logging telemetry data for {LOG_DURATION} seconds...")
    telemetry_records = []
    start_time = time.time()
    buffer = bytearray()
    
    while time.time() - start_time < LOG_DURATION:
        if ser.in_waiting > 0:
            buffer.extend(ser.read(ser.in_waiting))
            while len(buffer) >= 56:
                idx = -1
                for i in range(len(buffer) - 1):
                    if buffer[i] == 0xAA and buffer[i+1] == 0x56:
                        idx = i
                        break
                if idx == -1:
                    if buffer[-1] == 0xAA:
                        buffer = buffer[-1:]
                    else:
                        buffer.clear()
                    break
                
                if idx > 0:
                    buffer = buffer[idx:]
                    
                if len(buffer) < 56:
                    break
                
                packet_data = buffer[:56]
                checksum_received = packet_data[-1]
                checksum_calc = calculate_checksum(packet_data[:-1])
                
                if checksum_received == checksum_calc:
                    unpacked = struct.unpack(TEL_STRUCT_FORMAT, packet_data)
                    rec = {
                        'time_s': len(telemetry_records) * 0.01,
                        'sp_ref': unpacked[2],
                        'lift_filt': unpacked[3],
                        'y_pred': unpacked[4],
                        'e': unpacked[5],
                        'de': unpacked[6],
                        'de_raw': unpacked[7],
                        's': unpacked[8],
                        'u': unpacked[9],
                        'u_eq': unpacked[10],
                        'u_sw': unpacked[11],
                        'u_sw_i': unpacked[12],
                        'est_depth': unpacked[13],
                        'tail_filt': unpacked[14],
                        'limitStatus': unpacked[15]
                    }
                    telemetry_records.append(rec)
                    buffer = buffer[56:]
                else:
                    buffer = buffer[2:]
        time.sleep(0.002)
        
    print(f"Logged {len(telemetry_records)} telemetry packets.")
    
    # 4. Stop the controller
    print("Stopping the controller...")
    mode = 1 # Manual
    run_state = 0 # STOP
    cfg_payload = struct.pack(CFG_STRUCT_FORMAT, *floats, mode, run_state)
    sum_bytes = 0x5B + sum(cfg_payload)
    checksum = sum_bytes & 0xFF
    stop_packet = bytearray([0x5B]) + cfg_payload + bytearray([checksum, end_marker])
    
    ser.write(stop_packet)
    ser.close()
    print("Stopped and disconnected.")
    
    # Save to CSV
    df = pd.DataFrame(telemetry_records)
    csv_path = r"C:\Users\admin\Downloads\control_log_auto_latest.csv"
    df.to_csv(csv_path, index=False)
    print(f"Saved log file to {csv_path}")
    return csv_path

# Tuning function using the newly collected CSV and integrating model structure
def tune_parameters(csv_path):
    print(f"\n--- Tuning parameters on latest data: {csv_path} ---")
    df = pd.read_csv(csv_path)
    
    t = df['time_s'].values
    u = df['u'].values / 255.0  # Normalize u
    y = df['lift_filt'].values
    dt = 0.01
    n = len(t)
    
    # Use identified plant dynamics from velocity (very robust)
    K_sys = 8.2286
    tau_sys = 0.4861
    L_sys = 0.0330
    
    # Read the actual starting angle of this test
    initial_y = y[0]
    print(f"Test initial angle: {initial_y:.2f} degrees. Target: 20.0 degrees.")
    
    # Class structures for Sim
    class SecondOrderLPF:
        def __init__(self, fc, fs=100.0):
            self.fc = fc
            self.fs = fs
            self.reinit(fc, fs)
            self.reset()
            
        def reinit(self, fc, fs):
            self.fc = fc
            self.fs = fs
            w0 = 2.0 * np.pi * fc / fs
            cosw0 = np.cos(w0)
            alpha = np.sin(w0) / 1.4142
            a0 = 1.0 + alpha
            self.b0 = ((1.0 - cosw0) / 2.0) / a0
            self.b1 = (1.0 - cosw0) / a0
            self.b2 = ((1.0 - cosw0) / 2.0) / a0
            self.a1 = (-2.0 * cosw0) / a0
            self.a2 = (1.0 - alpha) / a0
            
        def reset(self):
            self.x1 = 0.0
            self.x2 = 0.0
            self.y1 = 0.0
            self.y2 = 0.0
            
        def update(self, x):
            y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2 - self.a1 * self.y1 - self.a2 * self.y2
            self.x2 = self.x1
            self.x1 = x
            self.y2 = self.y1
            self.y1 = y
            return y

    class ModelFirstOrderIntegrated:
        def __init__(self, K, tau1, L, dt=0.01):
            self.K = K
            self.tau1 = tau1
            self.L = L
            self.dt = dt
            self.init()
            
        def init(self):
            self.y_val = 0.0
            self.v_val = 0.0
            if self.L > 0.0 and self.dt > 0.0:
                self.delay_steps = int(round(self.L / self.dt))
                if self.delay_steps < 1:
                    self.delay_steps = 1
                self.u_history = [0.0] * self.delay_steps
            else:
                self.delay_steps = 0
                self.u_history = []
            self.history_index = 0
            
        def reset(self):
            self.y_val = 0.0
            self.v_val = 0.0
            if self.delay_steps > 0:
                self.u_history = [0.0] * self.delay_steps
            self.history_index = 0
            
        def step(self, u_in):
            u_delayed = u_in
            if self.delay_steps > 0:
                u_delayed = self.u_history[self.history_index]
                self.u_history[self.history_index] = u_in
                self.history_index = (self.history_index + 1) % self.delay_steps
                
            if self.tau1 > 0.0:
                alpha = np.exp(-self.dt / self.tau1)
                self.v_val = alpha * self.v_val + (1.0 - alpha) * self.K * u_delayed
            else:
                self.v_val = self.K * u_delayed
            self.y_val += self.v_val * self.dt
            return self.y_val

    class ReferenceFilter:
        def __init__(self, omega, zeta=1.0):
            self.omega = omega
            self.zeta = zeta
            self.x1 = 0.0
            self.x2 = 0.0
            
        def reset(self, val):
            self.x1 = val
            self.x2 = 0.0
            
        def update(self, r, dt):
            error = r - self.x1
            x_ddot = (self.omega * self.omega) * error - (2.0 * self.zeta * self.omega) * self.x2
            self.x2 += x_ddot * dt
            self.x1 += self.x2 * dt
            return self.x1, self.x2, x_ddot

    def simulate_closed_loop(params):
        Kp, Ki, K1, K2, fc_lift, fc_de, omega_ref = params
        Kd = 1.0  # Fixed to 1.0 for noise robustness
        
        # Fixed to identified dynamics
        K = K_sys
        tau1 = tau_sys
        L = L_sys
        
        filterLifting = SecondOrderLPF(max(0.1, fc_lift))
        filterAlpha_actual_dot = SecondOrderLPF(max(0.1, fc_de))
        refFilter = ReferenceFilter(max(0.1, omega_ref))
        
        g_model_wd = ModelFirstOrderIntegrated(-K, tau1, L)
        g_model_nd = ModelFirstOrderIntegrated(-K, tau1, 0.0)
        
        y_plant = initial_y
        v_plant = 0.0
        
        plant_delay_steps = int(round(L_sys / dt))
        u_history = [0.0] * max(1, plant_delay_steps)
        u_history_idx = 0
        
        sim_time = 50.0
        t_sim = np.arange(0.0, sim_time, dt)
        n_sim = len(t_sim)
        
        y_plant_history = np.zeros(n_sim)
        sp_history = np.zeros(n_sim)
        u_history_out = np.zeros(n_sim)
        
        e_int = 0.0
        u_sw_int = 0.0
        u_prev = 0.0
        y_pred_prev = y_plant
        
        filterLifting.y1 = filterLifting.y2 = filterLifting.x1 = filterLifting.x2 = y_plant
        refFilter.reset(y_plant)
        
        # Deterministic noise seed
        np.random.seed(42)
        
        for i in range(n_sim):
            curr_t = t_sim[i]
            # Constant Target at 20.0
            sp_raw = 20.0
            sp_history[i] = sp_raw
            
            # Add sensor noise
            raw_angle = y_plant + np.random.normal(0, 0.02)
            liftingangle = filterLifting.update(raw_angle)
            alpha_ref, dot_alpha_ref, ddot_alpha_ref = refFilter.update(sp_raw, dt)
            
            y_m = g_model_nd.step(u_prev)
            y_m_d = g_model_wd.step(u_prev)
            y_pred = liftingangle + (y_m - y_m_d)
            
            delta_y = y_pred - y_pred_prev
            y_pred_prev = y_pred
            
            alpha_actual_dot_raw = delta_y / dt
            alpha_actual_dot = filterAlpha_actual_dot.update(alpha_actual_dot_raw)
            
            e = y_pred - alpha_ref
            de = alpha_actual_dot - dot_alpha_ref
            
            e_int = e_int + e * dt
            e_int = np.clip(e_int, -1.0, 1.0)
            
            s = Kp * e + Ki * e_int + Kd * de
            
            safe_tau1 = max(1e-4, tau1)
            a1 = 1.0 / safe_tau1
            a2 = 0.0
            b = (-K) / safe_tau1
            
            u_eq = 0.0
            safe_Kd = 1e-4 if np.abs(Kd) < 1e-4 else Kd
            if np.abs(b) > 1e-6:
                u_eq = (1.0 / b) * (a1 * alpha_actual_dot + a2 * y_pred + ddot_alpha_ref - (Kp / safe_Kd) * de - (Ki / safe_Kd) * e)
            u_eq = np.clip(u_eq, -1.0, 1.0)
            
            sign_s = np.sign(s)
            u_sw_int = np.clip(u_sw_int - K2 * sign_s * dt, -3.0, 3.0)
            
            u_sw = 0.0
            b_Kd = b * safe_Kd
            if np.abs(b_Kd) > 1e-6:
                u_sw = (1.0 / b_Kd) * (-K1 * np.sqrt(np.abs(s)) * sign_s + u_sw_int)
            u_sw = np.clip(u_sw, -1.0, 1.0)
            
            u_out_normalized = np.clip(u_eq + u_sw, -1.0, 1.0)
            u_history_out[i] = u_out_normalized
            u_prev = u_out_normalized
            
            u_delayed = u_out_normalized
            if plant_delay_steps > 0:
                u_delayed = u_history[u_history_idx]
                u_history[u_history_idx] = u_out_normalized
                u_history_idx = (u_history_idx + 1) % plant_delay_steps
                
            dv = (-v_plant - K_sys * u_delayed) / tau_sys * dt
            v_plant += dv
            y_plant += v_plant * dt
            y_plant_history[i] = y_plant
            
        return t_sim, sp_history, y_plant_history, u_history_out

    def cost_function(params):
        t_sim, sp, y_sim, u_sim = simulate_closed_loop(params)
        idx = t_sim > 5.0
        
        error = y_sim[idx] - sp[idx]
        rmse = np.sqrt(np.mean(error**2))
        
        # Calculate overshoot relative to 20.0
        if initial_y < 20.0:
            overshoot = max(0.0, np.max(y_sim[idx]) - 20.0)
        else:
            overshoot = max(0.0, 20.0 - np.min(y_sim[idx]))
            
        u_diff = np.diff(u_sim)
        oscillation_penalty = 15.0 * np.mean(u_diff**2)
        
        penalty = 0.0
        Kp, Ki, K1, K2, fc_lift, fc_de, omega_ref = params
        if Kp < 0.5 or Kp > 4.0: penalty += 100.0
        if Ki < 0.0 or Ki > 2.0: penalty += 100.0
        if K1 < 0.5 or K1 > 3.0: penalty += 100.0
        if K2 < 0.01 or K2 > 2.0: penalty += 100.0
        if fc_lift < 2.0 or fc_lift > 15.0: penalty += 100.0
        if fc_de < 1.0 or fc_de > 4.0: penalty += 100.0
        if omega_ref < 6.0 or omega_ref > 20.0: penalty += 100.0
        
        return rmse + 1.0 * overshoot + oscillation_penalty + penalty

    # Initial guess for 7 optimized parameters
    x0 = [2.5, 0.0021, 1.5, 0.1, 8.0, 2.5, 10.0]
    bounds = [
        (0.5, 4.0), (0.0, 2.0), (0.5, 3.0), (0.01, 2.0),
        (2.0, 15.0), (1.0, 4.0), (6.0, 20.0)
    ]
    
    print("Running closed-loop noise-robust optimization for Manual 20.0 Step...")
    res = opt.minimize(cost_function, x0, method='Nelder-Mead', bounds=bounds, options={'maxiter': 1000})
    best_params = res.x
    
    print("\n--- Optimized Telemetry Parameters for Manual 20.0 (Kd=1.0) ---")
    print(f"  Kp: {best_params[0]:.4f}")
    print(f"  Ki: {best_params[1]:.4f}")
    print(f"  Kd: 1.0000 (fixed)")
    print(f"  K1: {best_params[2]:.4f}")
    print(f"  K2: {best_params[3]:.4f}")
    print(f"  fc_lift: {best_params[4]:.4f}")
    print(f"  fc_de: {best_params[5]:.4f}")
    print(f"  omega_ref: {best_params[6]:.4f}")
    
    print(f"  K: {K_sys:.4f} (fixed to K_sys)")
    print(f"  tau1: {tau_sys:.4f} (fixed to tau_sys)")
    print(f"  L: {L_sys:.4f} (fixed to L_sys)")
    
    t_sim, sp, y_sim, u_sim = simulate_closed_loop(best_params)
    idx = t_sim > 5.0
    rmse = np.sqrt(np.mean((y_sim[idx] - sp[idx])**2))
    max_err = np.max(np.abs(y_sim[idx] - sp[idx]))
    print(f"Optimized Simulation Step Performance:")
    print(f"  RMSE: {rmse:.4f} degrees")
    print(f"  Max Error: {max_err:.4f} degrees")

if __name__ == '__main__':
    port = scan_esp32_port()
    if not port:
        print("Error: Could not find ESP32 port. Ensure it is connected and NOT in use.")
        sys.exit(1)
        
    csv_path = collect_data(port)
    tune_parameters(csv_path)
