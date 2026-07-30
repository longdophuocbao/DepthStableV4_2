import asyncio
import json
import sys
import math
import websockets

# Configure stdout to use UTF-8 just in case
try:
    sys.stdout.reconfigure(encoding='utf-8')
except AttributeError:
    pass

# Current active websocket connection
active_ws = None

# Cache of last received telemetry
telemetry_data = {}
packet_count = 0

# History buffers for system identification
history_y = []
history_u = []
MAX_HISTORY_LEN = 2000  # 20 seconds at 100Hz

# Config element mappings in HTML
PARAM_MAPPING = {
    'Kp': 'cfg-Kp',
    'Ki': 'cfg-Ki',
    'Kd': 'cfg-Kd',
    'K1': 'cfg-K1',
    'K2': 'cfg-K2',
    'K': 'cfg-K',
    'tau1': 'cfg-tau1',
    'L': 'cfg-L',
    'depth_target': 'cfg-depth-target',
    'alpha_manual': 'cfg-alpha-manual',
    'sp_amp': 'cfg-sp-amp',
    'sp_freq': 'cfg-sp-freq',
    'u_direct': 'cfg-u-direct',
    'fc_lift': 'cfg-fc-lift',
    'fc_tail': 'cfg-fc-tail',
    'fc_de': 'cfg-fc-de',
    'fc_ref': 'cfg-fc-ref'
}

async def send_action(action_dict):
    global active_ws
    if active_ws:
        try:
            await active_ws.send(json.dumps(action_dict))
        except Exception as e:
            print(f"\n[ERROR] Send command failed: {e}")
    else:
        print("\n[WARN] No connected dashboard! Please open/reload data/index.html in browser.")

async def handle_client(websocket):
    global active_ws, packet_count, telemetry_data, history_y, history_u
    print(f"\n[INFO] Connected to Dashboard: {websocket.remote_address}")
    active_ws = websocket
    packet_count = 0
    try:
        async for message in websocket:
            msg = json.loads(message)
            if msg.get('type') == 'telemetry':
                telemetry_data = msg.get('data', {})
                packet_count += 1
                
                # Append to history for sysid
                y_val = telemetry_data.get('liftingangle', 0.0)
                u_val = telemetry_data.get('u', 0.0) / 255.0  # Normalize u to [-1.0, 1.0]
                history_y.append(y_val)
                history_u.append(u_val)
                if len(history_y) > MAX_HISTORY_LEN:
                    history_y.pop(0)
                    history_u.pop(0)
                
                if packet_count % 100 == 0: # Approx 1 second
                    d = telemetry_data
                    sys.stdout.write(
                        f"\r[STATUS] Ref: {d.get('setpoint', 0.0):.2f} | Lift: {d.get('liftingangle', 0.0):.2f} | "
                        f"Err: {d.get('e', 0.0):.2f} | s: {d.get('s', 0.0):.2f} | u: {d.get('u', 0.0):.1f} | "
                        f"Depth: {d.get('estimate_depth', 0.0):.1f}% | RPM: {d.get('latestMotorRpm', 0.0):.0f}     "
                    )
                    sys.stdout.flush()
    except websockets.exceptions.ConnectionClosedOK:
        print("\n[INFO] Dashboard disconnected.")
    except Exception as e:
        print(f"\n[ERROR] Connection error: {e}")
    finally:
        active_ws = None

def invert_3x3(A):
    # A is a list of 3 lists: [[a00, a01, a02], [a10, a11, a12], [a20, a21, a22]]
    # Compute determinant
    det = (A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
           A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
           A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]))
    if abs(det) < 1e-12:
        return None
    invdet = 1.0 / det
    invA = [
        [
            (A[1][1] * A[2][2] - A[1][2] * A[2][1]) * invdet,
            (A[0][2] * A[2][1] - A[0][1] * A[2][2]) * invdet,
            (A[0][1] * A[1][2] - A[0][2] * A[1][1]) * invdet
        ],
        [
            (A[1][2] * A[2][0] - A[1][0] * A[2][2]) * invdet,
            (A[0][0] * A[2][2] - A[0][2] * A[2][0]) * invdet,
            (A[0][2] * A[1][0] - A[0][0] * A[1][2]) * invdet
        ],
        [
            (A[1][0] * A[2][1] - A[1][1] * A[2][0]) * invdet,
            (A[0][1] * A[2][0] - A[0][0] * A[2][1]) * invdet,
            (A[0][0] * A[1][1] - A[0][1] * A[1][0]) * invdet
        ]
    ]
    return invA

def identify_system():
    global history_y, history_u
    if len(history_y) < 300:
        return f"[ERROR] Not enough data points! Collected: {len(history_y)}/300. Keep the system running."
    
    # Downsample by factor of 10 to avoid numerical instability (oversampling)
    M = 10
    Ts = 0.01 * M  # 0.1s
    
    y_data = list(history_y)[::M]
    u_data = list(history_u)[::M]
    
    best_mse = float('inf')
    best_params = None
    
    # We search delay d from 0 to 7 steps of Ts (0ms to 700ms)
    for d in range(0, 7):
        # 3-Parameter ARX Model: y_k = a * y_{k-1} + b * u_{k-d} + C
        # Build X^T * X matrix (3x3)
        sum_y_prev2 = 0.0
        sum_u_prev2 = 0.0
        sum_y_prev_u_prev = 0.0
        sum_y_prev = 0.0
        sum_u_prev = 0.0
        
        sum_y_prev_y = 0.0
        sum_u_prev_y = 0.0
        sum_y = 0.0
        
        n = 0
        start_idx = max(1, d)
        for i in range(start_idx, len(y_data)):
            y = y_data[i]
            y_prev = y_data[i-1]
            u_prev = u_data[i-d]
            
            sum_y_prev2 += y_prev * y_prev
            sum_u_prev2 += u_prev * u_prev
            sum_y_prev_u_prev += y_prev * u_prev
            sum_y_prev += y_prev
            sum_u_prev += u_prev
            
            sum_y_prev_y += y_prev * y
            sum_u_prev_y += u_prev * y
            sum_y += y
            n += 1
            
        XTX = [
            [sum_y_prev2, sum_y_prev_u_prev, sum_y_prev],
            [sum_y_prev_u_prev, sum_u_prev2, sum_u_prev],
            [sum_y_prev, sum_u_prev, float(n)]
        ]
        
        XTY = [sum_y_prev_y, sum_u_prev_y, sum_y]
        
        invXTX = invert_3x3(XTX)
        if not invXTX:
            continue
            
        a = invXTX[0][0] * XTY[0] + invXTX[0][1] * XTY[1] + invXTX[0][2] * XTY[2]
        b = invXTX[1][0] * XTY[0] + invXTX[1][1] * XTY[1] + invXTX[1][2] * XTY[2]
        C = invXTX[2][0] * XTY[0] + invXTX[2][1] * XTY[1] + invXTX[2][2] * XTY[2]
        
        # Calculate MSE
        sum_err2 = 0.0
        for i in range(start_idx, len(y_data)):
            y = y_data[i]
            y_prev = y_data[i-1]
            u_prev = u_data[i-d]
            err = y - (a * y_prev + b * u_prev + C)
            sum_err2 += err * err
        mse = sum_err2 / n
        
        if mse < best_mse:
            best_mse = mse
            best_params = (a, b, C, d, mse)
            
    if not best_params:
        return "[ERROR] System identification failed to converge."
        
    a, b, C, d, mse = best_params
    
    if a <= 0.0 or a >= 1.0:
        return f"[WARN] Identified unstable dynamic (a={a:.4f}). Try moving the system more."
        
    tau = -Ts / math.log(a)
    K = abs(b) / (1.0 - a)
    delay_ms = d * M * 10
    
    # Calculate steady-state holding voltage (u_hold) when y is at 20 degrees
    # y_ss = a * y_ss + b * u_ss + C  => u_ss = ((1-a)*y_ss - C) / b
    u_hold_20 = 0.0
    if abs(b) > 1e-6:
        u_hold_20 = ((1.0 - a) * 20.0 - C) / b
        
    return {
        "K": K,
        "tau": tau,
        "L_ms": delay_ms,
        "C": C,
        "u_hold_20_pwm": u_hold_20 * 255.0,
        "MSE": mse,
        "a": a,
        "b": b
    }


async def console_input_loop():
    loop = asyncio.get_event_loop()
    print("\n=============================================================")
    print("      PID-SMC ACTIVE CONTROLLER TUNING & MONITOR GATEWAY     ")
    print("=============================================================")
    print("Syntax commands:")
    print("  set <param_name> <value>  (e.g.: set Kp 3.5)")
    print("  run <on|off>             (Start/Stop controller)")
    print("  mode <0|1|2|3|4>         (0: Auto Depth, 1: Manual, 2: Square, 3: Sine, 4: Direct)")
    print("  send                     (Send and apply config to ESP32)")
    print("  status                   (Print detailed telemetry status)")
    print("  sysid                    (Estimate system model parameters K, tau, L)")
    print("  help                     (Show parameter list)")
    print("Parameters: Kp, Ki, Kd, K1, K2, K, tau1, L, depth_target, alpha_manual")
    print("-------------------------------------------------------------\n")
    
    while True:
        line = await loop.run_in_executor(None, sys.stdin.readline)
        if not line:
            break
        parts = line.strip().split()
        if not parts:
            continue
        
        cmd = parts[0].lower()
        if cmd == "help":
            print("[INFO] Available parameters: " + ", ".join(PARAM_MAPPING.keys()))
        elif cmd == "set" and len(parts) >= 3:
            param = parts[1]
            if param in PARAM_MAPPING:
                try:
                    val = float(parts[2])
                    # Send parameter change to dashboard
                    await send_action({
                        "action": "set_param",
                        "id": PARAM_MAPPING[param],
                        "value": val
                    })
                    # Automatically send config to device
                    await send_action({"action": "send_config"})
                    print(f"[OK] Set {param} = {val}")
                except ValueError:
                    print("[ERROR] Value must be a number!")
            else:
                print(f"[ERROR] Invalid parameter '{param}'!")
        elif cmd == "run" and len(parts) >= 2:
            state = parts[1].lower() in ["on", "1", "true", "start"]
            await send_action({
                "action": "set_running",
                "value": state
            })
            print(f"[OK] Set run_state = {state}")
        elif cmd == "mode" and len(parts) >= 2:
            try:
                mode_val = int(parts[1])
                await send_action({
                    "action": "set_mode",
                    "value": mode_val
                })
                print(f"[OK] Switched to mode {mode_val}")
            except ValueError:
                print("[ERROR] Mode must be an integer (0-4)!")
        elif cmd == "send":
            await send_action({"action": "send_config"})
            print("[OK] Sent config request.")
        elif cmd == "sysid":
            res = identify_system()
            if isinstance(res, str):
                print(res)
            else:
                print("\n========= SYSTEM IDENTIFICATION RESULTS =========")
                print(f"Identified Model: G(s) = (K * e^(-L*s)) / (tau * s + 1) + Bias")
                print(f"  * Gain (K)           : {res['K']:.3f}")
                print(f"  * Time Constant (tau): {res['tau']:.4f} seconds")
                print(f"  * Dead Time (L)      : {res['L_ms']} ms")
                print(f"  * Gravity hold at 20°: {res['u_hold_20_pwm']:.1f} PWM")
                print(f"  * Model Fit MSE      : {res['MSE']:.6e}")
                print(f"  * Coefficients       : a={res['a']:.4f}, b={res['b']:.4f}, C={res['C']:.4f}")
                print("-------------------------------------------------")
                
                # Retrieve current config values from UI cache
                d = telemetry_data
                print("Current Configured Model in UI:")
                print(f"  * Config Gain (K)    : {d.get('K', 0.0):.3f}")
                print(f"  * Config Time (tau1) : {d.get('tau1', 0.0):.4f} seconds")
                print(f"  * Config Delay (L)   : {d.get('L', 0.0) * 1000.0:.1f} ms")
                print("=================================================")
        elif cmd == "status":
            d = telemetry_data
            print("\n--------- DETAILED TELEMETRY STATUS ---------")
            print(f"Setpoint angle       : {d.get('setpoint', 0.0):.2f}")
            print(f"Lifting angle actual : {d.get('liftingangle', 0.0):.2f}")
            print(f"Tailboard angle      : {d.get('tailangle', 0.0):.2f}")
            print(f"Estimated depth      : {d.get('estimate_depth', 0.0):.2f}%")
            print(f"Error (e)            : {d.get('e', 0.0):.2f}")
            print(f"Error derivative (de): {d.get('de', 0.0):.2f}/s")
            print(f"Sliding surface (s)  : {d.get('s', 0.0):.2f}")
            print(f"  + P component (Kp*e): {d.get('p_comp', 0.0):.2f}")
            print(f"  + I component       : {d.get('i_comp', 0.0):.2f}")
            print(f"  + D component (Kd*de): {d.get('d_comp', 0.0):.2f}")
            print(f"Control signal (u)   : {d.get('u', 0.0):.2f} (PWM)")
            print(f"  + Equivalent (u_eq) : {d.get('u_eq', 0.0):.2f}")
            print(f"  + Switching (u_sw)  : {d.get('u_sw', 0.0):.2f}")
            print(f"  + Switching Int (u_sw_i): {d.get('u_sw_i', 0.0):.2f}")
            print(f"Motor RPM            : {d.get('latestMotorRpm', 0.0):.0f} RPM")
            print("---------------------------------------------")
        else:
            print(f"[WARN] Unknown command: '{cmd}'")

async def main():
    server = await websockets.serve(handle_client, "localhost", 8765)
    print("[INFO] WebSocket Server running at ws://localhost:8765")
    await asyncio.gather(
        server.wait_closed(),
        console_input_loop()
    )

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] Closing server...")
