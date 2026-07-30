import os
import sys
import time
import struct
import serial
import serial.tools.list_ports

TEL_STRUCT_FORMAT = '<BB13fBB'
TEL_SIZE = struct.calcsize(TEL_STRUCT_FORMAT)

PARAM_STRUCT_FORMAT = '<BB21fBBB'
PARAM_SIZE = struct.calcsize(PARAM_STRUCT_FORMAT)

def calculate_checksum(data):
    return sum(data) & 0xFF

def diagnose():
    port = "COM11"
    print(f"Connecting to {port} for diagnostics...")
    try:
        # Open port without resetting the ESP32 (disable DTR/RTS if possible)
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.1
        ser.dtr = False
        ser.rts = False
        ser.open()
    except Exception as e:
        print(f"Error opening port {port}: {e}")
        return

    print("Listening to telemetry. Printing first 15 valid packets...")
    count = 0
    start_time = time.time()
    buffer = bytearray()
    
    while time.time() - start_time < 5.0 and count < 15:
        if ser.in_waiting > 0:
            buffer.extend(ser.read(ser.in_waiting))
            while len(buffer) >= 56:
                # Find header 0xAA 0x56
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
                    print(f"Packet {count}:")
                    print(f"  Setpoint: {unpacked[2]:.2f}")
                    print(f"  Lifting Angle: {unpacked[3]:.2f}")
                    print(f"  y_pred: {unpacked[4]:.2f}")
                    print(f"  e: {unpacked[5]:.2f}")
                    print(f"  u: {unpacked[9]:.2f}")
                    print(f"  limitStatus: {unpacked[15]}")
                    count += 1
                    buffer = buffer[56:]
                else:
                    buffer = buffer[2:]
        time.sleep(0.01)
        
    ser.close()
    print("Diagnostics complete.")

if __name__ == '__main__':
    diagnose()
