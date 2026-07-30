import os
import pandas as pd
import numpy as np

def check():
    filepath = r"C:\Users\admin\Downloads\control_log_auto_latest.csv"
    df = pd.read_csv(filepath)
    print("Columns:", list(df.columns))
    
    t = df['time_s'].values
    u = df['u'].values
    y = df['lift_filt'].values
    sp = df['sp_ref'].values
    
    print("\nData summary:")
    print(f"  Length: {len(t)}")
    print(f"  t: [{t[0]}, {t[-1]}]")
    print(f"  u range: [{u.min()}, {u.max()}]")
    print(f"  y range: [{y.min():.2f}, {y.max():.2f}]")
    print(f"  sp range: [{sp.min():.2f}, {sp.max():.2f}]")
    
    # Check transitions
    # Find where u changes sign or goes from negative to positive
    changes = []
    for i in range(1, len(u)):
        if np.sign(u[i]) != np.sign(u[i-1]) and np.abs(u[i] - u[i-1]) > 100:
            changes.append(i)
            
    print(f"\nSign changes in u: {len(changes)} times")
    for idx in changes[:5]:
        print(f"At t={t[idx]:.2f}s:")
        print(f"  u before: {u[idx-5:idx]}")
        print(f"  u after : {u[idx:idx+5]}")
        print(f"  y around: {y[idx-5:idx+5]}")

if __name__ == '__main__':
    check()
