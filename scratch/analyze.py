import os
import pandas as pd
import numpy as np

def analyze_log(filename):
    # Use absolute path relative to this script
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_dir = os.path.dirname(script_dir)
    filepath = os.path.join(project_dir, filename)
    
    if not os.path.exists(filepath):
        print(f"Error: {filepath} does not exist. Files in {project_dir}: {os.listdir(project_dir)}")
        return
        
    df = pd.read_csv(filepath)
    print(f"=== File: {filename} ===")
    print(f"Number of rows: {len(df)}")
    print(f"Columns: {list(df.columns)}")
    
    # Print average parameters in the log
    params = ['Kp', 'Ki', 'Kd', 'K1', 'K2', 'K', 'tau1', 'L', 'fc_lift', 'fc_tail', 'fc_de', 'omega_ref']
    available_params = [p for p in params if p in df.columns]
    print("\nMean controller parameters in log:")
    for p in available_params:
        print(f"  {p}: {df[p].mean():.4f}")
        
    # Calculate tracking performance
    # Error: e = y_pred - alpha_ref, but we are also interested in actual error: e_act = lift_filt - sp_ref
    if 'lift_filt' in df.columns and 'sp_ref' in df.columns:
        error_actual = df['lift_filt'] - df['sp_ref']
        rmse = np.sqrt(np.mean(error_actual**2))
        max_err = np.max(np.abs(error_actual))
        print(f"\nTracking Performance (lift_filt vs sp_ref):")
        print(f"  RMSE: {rmse:.4f} degrees")
        print(f"  Max Absolute Error: {max_err:.4f} degrees")
        
    if 'y_pred' in df.columns and 'sp_ref' in df.columns:
        error_pred = df['y_pred'] - df['sp_ref']
        rmse_pred = np.sqrt(np.mean(error_pred**2))
        max_err_pred = np.max(np.abs(error_pred))
        print(f"\nPredicted Tracking Performance (y_pred vs sp_ref):")
        print(f"  RMSE: {rmse_pred:.4f} degrees")
        print(f"  Max Absolute Error: {max_err_pred:.4f} degrees")

if __name__ == '__main__':
    analyze_log('chaythuDapungsinTanso0_07biendo5Goc19_5.csv')
    try:
        analyze_log('150_100.csv')
    except Exception as e:
        print("Error reading 150_100.csv:", e)

