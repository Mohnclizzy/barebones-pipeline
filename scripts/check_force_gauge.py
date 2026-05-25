#!/usr/bin/env python3
"""Quick serial sanity check for the Omega force gauge."""

import argparse
import time

import serial


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--count", type=int, default=20)
    args = parser.parse_args()

    with serial.Serial(args.port, baudrate=args.baud, timeout=1) as ser:
        for _ in range(args.count):
            ser.write(b"?C\r")
            time.sleep(0.1)
            print(ser.readline().decode("utf-8", errors="ignore").strip())


if __name__ == "__main__":
    main()
