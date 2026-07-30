import os
import pandas as pd
import numpy as np
import scipy.optimize as opt

def identify_system():
    filepath = r"C:\Users\admin\Downloads\chaythuDapungsinTanso0_07biendo5Goc19_5.csv"
    if not os.path.exists(filepath):
        print(f"Error: File not found at {filepath}")
        return
        
    df = pd.read_csv(filepath)
    print("Columns:", list(df.columns))
    
    # We want to identify the transfer function from u (control input) to y (lift_filt, lifting angle)
    # Note: u is in PWM [-255, 255]. Let's normalize it to [-1, 1] by dividing by 255.
    t = df['time_s'].values
    u = df['u'].values / 255.0  # Normalized control input [-1.0, 1.0]
    y = df['lift_filt'].values  # Output position
    
    dt = 0.01  # sampling time is 10ms
    n = len(t)
    
    # Let's compute numerical derivative of y
    dy_raw = np.diff(y) / dt
    dy = np.zeros_like(y)
    dy[1:] = dy_raw
    dy[0] = dy_raw[0]
    
    # Filter dy to reduce noise
    from scipy.signal import butter, filtfilt
    b_lp, a_lp = butter(2, 0.1) # 2nd order lowpass filter
    dy_filt = filtfilt(b_lp, a_lp, dy)
    
    print(f"Data points: {n}, duration: {t[-1] - t[0]:.2f} s")
    print(f"y range: [{y.min():.2f}, {y.max():.2f}] degrees")
    print(f"u range: [{u.min():.2f}, {u.max():.2f}]")
    print(f"dy/dt range: [{dy_filt.min():.2f}, {dy_filt.max():.2f}] deg/s")
    
    # Let's test the hypothesis: is the system an integrating first-order system?
    # Model 1 (Integrating): tau1 * ddot(y) + dot(y) = -K * u(t - L)
    # Let v = dot(y). Then tau1 * dot(v) + v = -K * u(t - L)
    # This is a first-order lag from u to velocity v!
    
    # Model 2 (Non-integrating): tau1 * dot(y) + y = -K * u(t - L)
    # This is a first-order lag from u to position y!
    
    # Let's perform optimization for both models to see which fits better.
    # We will simulate the models and minimize the RMSE of the output.
    
    # For simulation, we need a solver.
    # 1. Non-integrating simulation:
    def sim_first_order(params):
        K_val, tau_val, L_val = params
        # L_val is in seconds
        delay_steps = int(round(L_val / dt))
        y_sim = np.zeros(n)
        y_sim[0] = y[0]
        
        # Delayed u
        u_delayed = np.zeros(n)
        if delay_steps > 0:
            u_delayed[delay_steps:] = u[:-delay_steps]
        else:
            u_delayed = u
            
        alpha = np.exp(-dt / max(1e-4, tau_val))
        for i in range(1, n):
            # The model is: tau * dy/dt + y = -K * u_delayed => y_sim = alpha*y_sim + (1-alpha)*(-K)*u_delayed
            y_sim[i] = alpha * y_sim[i-1] + (1 - alpha) * (-K_val) * u_delayed[i-1]
        return y_sim

    # 2. Integrating simulation:
    def sim_integrating(params):
        K_val, tau_val, L_val = params
        delay_steps = int(round(L_val / dt))
        y_sim = np.zeros(n)
        y_sim[0] = y[0]
        
        v_sim = np.zeros(n)
        v_sim[0] = dy_filt[0]
        
        u_delayed = np.zeros(n)
        if delay_steps > 0:
            u_delayed[delay_steps:] = u[:-delay_steps]
        else:
            u_delayed = u
            
        alpha = np.exp(-dt / max(1e-4, tau_val))
        for i in range(1, n):
            # Model is: tau * dv/dt + v = -K * u_delayed
            # and dy/dt = v
            v_sim[i] = alpha * v_sim[i-1] + (1 - alpha) * (-K_val) * u_delayed[i-1]
            y_sim[i] = y_sim[i-1] + v_sim[i] * dt
        return y_sim
        
    # Cost functions
    def cost_first_order(params):
        y_sim = sim_first_order(params)
        return np.sqrt(np.mean((y - y_sim)**2))
        
    def cost_integrating(params):
        y_sim = sim_integrating(params)
        return np.sqrt(np.mean((y - y_sim)**2))
        
    # Initial guess
    # From controller params: K=35.0, tau1=1.2, L=0.0
    initial_guess = [35.0, 1.2, 0.033]
    
    print("\n--- Identifying Non-integrating Model (First-Order Lag) ---")
    res_fo = opt.minimize(cost_first_order, initial_guess, bounds=[(0.1, 100), (0.01, 10), (0, 0.2)])
    print("Results:", res_fo)
    y_sim_fo = sim_first_order(res_fo.x)
    rmse_fo = np.sqrt(np.mean((y - y_sim_fo)**2))
    print(f"Identified Params: K={res_fo.x[0]:.4f}, tau={res_fo.x[1]:.4f}, L={res_fo.x[2]:.4f}")
    print(f"RMSE: {rmse_fo:.4f}")
    
    print("\n--- Identifying Integrating Model (Integrator + First-Order Lag) ---")
    res_int = opt.minimize(cost_integrating, initial_guess, bounds=[(0.1, 100), (0.01, 10), (0, 0.2)])
    print("Results:", res_int)
    y_sim_int = sim_integrating(res_int.x)
    rmse_int = np.sqrt(np.mean((y - y_sim_int)**2))
    print(f"Identified Params: K={res_int.x[0]:.4f}, tau={res_int.x[1]:.4f}, L={res_int.x[2]:.4f}")
    print(f"RMSE: {rmse_int:.4f}")

if __name__ == '__main__':
    identify_system()
