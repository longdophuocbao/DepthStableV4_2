import os
import numpy as np
import scipy.optimize as opt

# Identified Plant parameters (which are now exactly the model parameters)
K_sys = 8.2286
tau_sys = 0.4861
L_sys = 0.0330
DT = 0.01

# Reference trajectory parameters
SP_FREQ = 0.2
SP_AMP = 5.0
SP_OFFSET = 19.5
SIM_TIME = 30.0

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
    # Only optimize: Kp, Ki, Kd, K1, K2, fc_lift, fc_de, omega_ref
    Kp, Ki, Kd, K1, K2, fc_lift, fc_de, omega_ref = params
    
    # Model parameters are fixed to identified plant parameters:
    K = K_sys
    tau1 = tau_sys
    L = L_sys
    
    filterLifting = SecondOrderLPF(max(0.1, fc_lift))
    filterAlpha_actual_dot = SecondOrderLPF(max(0.1, fc_de))
    refFilter = ReferenceFilter(max(0.1, omega_ref))
    
    # Using the new integrating model class
    g_model_wd = ModelFirstOrderIntegrated(-K, tau1, L)
    g_model_nd = ModelFirstOrderIntegrated(-K, tau1, 0.0)
    
    y_plant = SP_OFFSET
    v_plant = 0.0
    
    plant_delay_steps = int(round(L_sys / DT))
    u_history = [0.0] * max(1, plant_delay_steps)
    u_history_idx = 0
    
    t = np.arange(0.0, SIM_TIME, DT)
    n = len(t)
    
    y_plant_history = np.zeros(n)
    sp_history = np.zeros(n)
    u_history_out = np.zeros(n)
    
    e_int = 0.0
    u_sw_int = 0.0
    u_prev = 0.0
    y_pred_prev = y_plant
    
    filterLifting.y1 = filterLifting.y2 = filterLifting.x1 = filterLifting.x2 = y_plant
    refFilter.reset(y_plant)
    
    for i in range(n):
        curr_t = t[i]
        sp_raw = SP_OFFSET + SP_AMP * np.sin(2.0 * np.pi * SP_FREQ * curr_t)
        sp_history[i] = sp_raw
        
        liftingangle = filterLifting.update(y_plant)
        alpha_ref, dot_alpha_ref, ddot_alpha_ref = refFilter.update(sp_raw, DT)
        
        y_m = g_model_nd.step(u_prev)
        y_m_d = g_model_wd.step(u_prev)
        y_pred = liftingangle + (y_m - y_m_d)
        
        delta_y = y_pred - y_pred_prev
        y_pred_prev = y_pred
        
        alpha_actual_dot_raw = delta_y / DT
        alpha_actual_dot = filterAlpha_actual_dot.update(alpha_actual_dot_raw)
        
        e = y_pred - alpha_ref
        de = alpha_actual_dot - dot_alpha_ref
        
        e_int = e_int + e * DT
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
        u_sw_int = np.clip(u_sw_int - K2 * sign_s * DT, -3.0, 3.0)
        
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
            
        dv = (-v_plant - K_sys * u_delayed) / tau_sys * DT
        v_plant += dv
        y_plant += v_plant * DT
        
        y_plant_history[i] = y_plant
        
    return t, sp_history, y_plant_history, u_history_out

def cost_function(params):
    t, sp, y, u = simulate_closed_loop(params)
    idx = t > 5.0
    rmse = np.sqrt(np.mean((y[idx] - sp[idx])**2))
    
    u_diff = np.diff(u)
    oscillation_penalty = 0.1 * np.mean(u_diff**2)
    
    penalty = 0.0
    Kp, Ki, Kd, K1, K2, fc_lift, fc_de, omega_ref = params
    if Kp < 0.1 or Kp > 10.0: penalty += 100.0
    if Ki < 0.0 or Ki > 5.0: penalty += 100.0
    if Kd < 0.1 or Kd > 5.0: penalty += 100.0
    if K1 < 0.1 or K1 > 15.0: penalty += 100.0
    if K2 < 0.01 or K2 > 5.0: penalty += 100.0
    if fc_lift < 1.0 or fc_lift > 50.0: penalty += 100.0
    if fc_de < 1.0 or fc_de > 50.0: penalty += 100.0
    if omega_ref < 1.0 or omega_ref > 50.0: penalty += 100.0
    
    return rmse + oscillation_penalty + penalty

def optimize():
    # Initial guess for 7 optimized parameters: Kp, Ki, Kd, K1, K2, fc_lift, fc_de, omega_ref
    x0 = [1.8, 0.0, 1.33, 3.5, 0.5, 10.0, 5.0, 8.0]
    
    bounds = [
        (0.1, 10.0),   # Kp
        (0.0, 5.0),    # Ki
        (0.1, 5.0),    # Kd
        (0.1, 15.0),   # K1
        (0.01, 5.0),   # K2
        (1.0, 50.0),   # fc_lift
        (1.0, 50.0),   # fc_de
        (1.0, 50.0)    # omega_ref
    ]
    
    print("Running closed-loop optimization with corrected integrating model...")
    res = opt.minimize(cost_function, x0, method='Nelder-Mead', bounds=bounds, options={'maxiter': 600})
    print("Optimization terminated:")
    print(res)
    
    best_params = res.x
    names = ['Kp', 'Ki', 'Kd', 'K1', 'K2', 'fc_lift', 'fc_de', 'omega_ref']
    print("\n--- Optimal Tuned Parameters for 0.2Hz (Corrected Model) ---")
    for name, val in zip(names, best_params):
        print(f"  {name}: {val:.4f}")
        
    print(f"  K: {K_sys:.4f} (fixed to K_sys)")
    print(f"  tau1: {tau_sys:.4f} (fixed to tau_sys)")
    print(f"  L: {L_sys:.4f} (fixed to L_sys)")
    
    t, sp, y, u = simulate_closed_loop(best_params)
    idx = t > 5.0
    rmse = np.sqrt(np.mean((y[idx] - sp[idx])**2))
    max_err = np.max(np.abs(y[idx] - sp[idx]))
    print(f"\nSimulated steady-state tracking performance:")
    print(f"  RMSE: {rmse:.4f} degrees")
    print(f"  Max Error: {max_err:.4f} degrees")

if __name__ == '__main__':
    optimize()
