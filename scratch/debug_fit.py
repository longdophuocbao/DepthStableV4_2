import os
import pandas as pd
import numpy as np

def check_fit():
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
    from scipy.signal import butter, filtfilt
    b, a = butter(2, 0.1)
    dy_filt = filtfilt(b, a, dy_filt)
    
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
            v_sim[i] = alpha * v_sim[i-1] + (1 - alpha) * (-K_val) * u_delayed[i-1]
            y_sim[i] = y_sim[i-1] + v_sim[i] * dt
        return y_sim, v_sim

    def cost_integrating(params):
        y_sim, _ = sim_integrating(params)
        return np.sqrt(np.mean((y - y_sim)**2))
        
    p1 = [8.2286, 0.4861, 0.033]
    p2 = [0.1, 10.0, 0.033]
    
    cost1 = cost_integrating(p1)
    cost2 = cost_integrating(p2)
    
    print(f"Cost with identified params [8.23, 0.49, 0.033]: {cost1:.4f}")
    print(f"Cost with boundary params [0.1, 10.0, 0.033]: {cost2:.4f}")
    
    # Let's inspect the actual simulated output vs real output for both
    y_sim1, v_sim1 = sim_integrating(p1)
    y_sim2, v_sim2 = sim_integrating(p2)
    
    print("\nFirst 10 values:")
    print("Real y   :", y[:10])
    print("Sim 1 y  :", y_sim1[:10])
    print("Sim 2 y  :", y_sim2[:10])
    print("Real u   :", u[:10])
    print("Sim 1 v  :", v_sim1[:10])
    print("Sim 2 v  :", v_sim2[:10])

if __name__ == '__main__':
    check_fit()
