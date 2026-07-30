import os
import sys
import time
import struct
import serial
import serial.tools.list_ports

PARAM_STRUCT_FORMAT = '<BB21fBBB'
PARAM_SIZE = struct.calcsize(PARAM_STRUCT_FORMAT)

def calculate_checksum(data):
    return sum(data) & 0xFF

def inspect():
    port = "COM11"
    print(f"Connecting to {port}...")
    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.1
        ser.dtr = False
        ser.rts = False
        ser.open()
    except Exception as e:
        print(f"Error: {e}")
        return

    print("Listening for ControllerParamsPacket (0xAA 0x57)...")
    start_time = time.time()
    buffer = bytearray()
    
    while time.time() - start_time < 5.0:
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
                    print("\nSuccessfully unpacked ControllerParamsPacket:")
                    print(f"  Header: {hex(unpacked[0])} {hex(unpacked[1])}")
                    print("  Floats:")
                    names = [
                        'depth_target', 'Kp', 'Ki', 'Kd', 'K1', 'K2', 'K', 'tau1', 'L', 
                        'alpha_manual', 'sp_amp', 'sp_freq', 'u_direct', 
                        'offsetCh0', 'offsetCh1', 'userOffsetCh0', 'userOffsetCh1', 
                        'fc_lift', 'fc_tail', 'fc_de', 'fc_ref'
                    ]
                    for idx_f in range(21):
                        val = unpacked[2 + idx_f]
                        name = names[idx_f] if idx_f < len(names) else f"float_{idx_f}"
                        print(f"    Index {2 + idx_f} ({name}): {val}")
                    print(f"  Mode: {unpacked[23]}")
                    print(f"  Run State: {unpacked[24]}")
                    print(f"  Checksum: {unpacked[25]}")
                    ser.close()
                    return
                else:
                    buffer = buffer[2:]
        time.sleep(0.01)
        
    ser.close()
    print("Failed to capture a valid parameter packet.")

if __name__ == '__main__':
    inspect()
