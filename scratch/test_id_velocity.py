import os
import pandas as pd
import numpy as np
import scipy.optimize as opt

def identify_velocity():
    filepath = r"C:\Users\admin\Downloads\control_log_auto_latest.csv"
    df = pd.read_csv(filepath)
    
    t = df['time_s'].values
    u = df['u'].values / 255.0  # Normalize u
    y = df['lift_filt'].values
    dt = 0.01
    n = len(t)
    
    # Calculate velocity
    dy = np.diff(y) / dt
    dy_filt = np.zeros_like(y)
    dy_filt[1:] = dy
    dy_filt[0] = dy[0]
    
    # Lowpass filter the velocity to remove noise
    from scipy.signal import butter, filtfilt
    b, a = butter(2, 0.1)
    dy_filt = filtfilt(b, a, dy_filt)
    
    # Simulation of velocity only: tau * dv/dt + v = -K * u_delayed
    def sim_velocity(params):
        K_val, tau_val, L_val = params
        delay_steps = int(round(L_val / dt))
        v_sim = np.zeros(n)
        v_sim[0] = dy_filt[0]
        
        u_delayed = np.zeros(n)
        if delay_steps > 0:
            u_delayed[delay_steps:] = u[:-delay_steps]
        else:
            u_delayed = u
            
        alpha = np.exp(-dt / max(1e-4, tau_val))
        for i in range(1, n):
            v_sim[i] = alpha * v_sim[i-1] + (1 - alpha) * (-K_val) * u_delayed[i-1]
        return v_sim
        
    def cost_velocity(params):
        v_sim = sim_velocity(params)
        return np.sqrt(np.mean((dy_filt - v_sim)**2))
        
    initial_guess = [8.2286, 0.4861, 0.033]
    bounds = [(0.1, 100.0), (0.01, 10.0), (0.0, 0.2)]
    
    print("Running system identification on VELOCITY...")
    res = opt.minimize(cost_velocity, initial_guess, bounds=bounds)
    print("Optimization results:")
    print(res)
    
    K_sys, tau_sys, L_sys = res.x
    print(f"\nIdentified Plant Parameters from Velocity Fit:")
    print(f"  K_sys: {K_sys:.4f}")
    print(f"  tau_sys: {tau_sys:.4f}")
    print(f"  L_sys: {L_sys:.4f}")
    print(f"  Velocity RMSE: {res.fun:.4f} deg/s")

if __name__ == '__main__':
    identify_velocity()
