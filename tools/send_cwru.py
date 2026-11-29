"""
send_cwru.py - Send simulated CWRU feature vectors to ESP32-S3 via serial.

Usage:
    python send_cwru.py --port COM3 --baud 115200

The script generates a 3-phase CWRU-like stream:
  Phase 0 [0,700):   normal bearing   (label=0)
  Phase 1 [700,1400): fault severity 1 (label=1)
  Phase 2 [1400,2100): fault severity 2 (label=1)

Each line sent: f0,f1,f2,f3,f4,f5,label

Install dependencies:
    pip install pyserial numpy
"""

import argparse
import time
import numpy as np
import serial

# ---------------------------------------------------------------
# Simulated CWRU feature distributions
# ---------------------------------------------------------------
PHASES = [
    # (mean_6d, std, label)
    (np.array([0.10, 0.50, 0.52, 3.0, 1.4, 1.0]), 0.05, 0),   # normal
    (np.array([0.15, 0.80, 0.82, 5.5, 2.1, 1.6]), 0.05, 1),   # fault sev1
    (np.array([0.20, 1.10, 1.12, 8.0, 2.9, 2.2]), 0.05, 1),   # fault sev2
]

PHASE_LENGTHS = [700, 700, 700]   # samples per phase
DELAY_MS      = 50                # ms between samples (simulates 20 Hz feature rate)


def generate_stream(seed=42):
    rng = np.random.default_rng(seed)
    samples = []
    for (mu, std, label), n in zip(PHASES, PHASE_LENGTHS):
        for _ in range(n):
            feat = mu + rng.normal(0, std, size=6)
            samples.append((feat, label))
    return samples


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port',  default='COM3',   help='Serial port (e.g. COM3 or /dev/ttyUSB0)')
    parser.add_argument('--baud',  default=115200,   type=int)
    parser.add_argument('--delay', default=DELAY_MS, type=int, help='Delay between samples (ms)')
    parser.add_argument('--seed',  default=42,       type=int)
    args = parser.parse_args()

    print(f"Connecting to {args.port} at {args.baud} baud...")
    ser = serial.Serial(args.port, args.baud, timeout=2)
    time.sleep(2)  # wait for ESP32 to boot

    # Drain any boot messages
    while ser.in_waiting:
        print("[ESP32]", ser.readline().decode('utf-8', errors='replace').strip())

    # Start from a fresh model (the board may not reboot when the port opens)
    ser.write(b'RESET\n')
    time.sleep(0.3)
    while ser.in_waiting:
        print("[ESP32]", ser.readline().decode('utf-8', errors='replace').strip())

    samples = generate_stream(args.seed)
    total   = len(samples)

    print(f"\nSending {total} samples ({sum(PHASE_LENGTHS)} total)...")
    print(f"Phase boundaries: normal [0,700) | fault1 [700,1400) | fault2 [1400,2100)")
    print("-" * 60)

    for t, (feat, label) in enumerate(samples):
        # Format: f0,f1,f2,f3,f4,f5,label
        line = ','.join(f'{v:.6f}' for v in feat) + f',{label}\n'
        ser.write(line.encode('utf-8'))

        # Print any response from ESP32
        time.sleep(args.delay / 1000.0)
        while ser.in_waiting:
            resp = ser.readline().decode('utf-8', errors='replace').strip()
            if resp:
                print(f"[ESP32] {resp}")

        # Phase markers
        if t == 700:
            print("\n>>> DRIFT EVENT: fault severity 1 begins <<<\n")
        if t == 1400:
            print("\n>>> DRIFT EVENT: fault severity 2 begins <<<\n")

    # Request final stats
    ser.write(b'STATS\n')
    time.sleep(0.5)
    while ser.in_waiting:
        print("[ESP32]", ser.readline().decode('utf-8', errors='replace').strip())

    ser.close()
    print("\nDone.")


if __name__ == '__main__':
    main()
