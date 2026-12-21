#!/usr/bin/env python3
import argparse
import os
import select
import struct
import termios
import time

def open_gimbal(dev="/dev/gimbal"):
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd

def send_cmd(fd, cmd):
    os.write(fd, cmd.encode("ascii"))

def read_ac_frames(fd, duration_s, print_every=0.15):
    buf = b""
    t0 = time.monotonic()
    last_print = -1.0
    latest = None
    count = 0
    while True:
        elapsed = time.monotonic() - t0
        if elapsed >= duration_s:
            break
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            try:
                chunk = os.read(fd, 2048)
                if chunk:
                    buf += chunk
            except BlockingIOError:
                pass
        while True:
            idx = buf.find(b"\xac")
            if idx == -1 or len(buf) - idx < 45:
                if len(buf) > 4096:
                    buf = buf[-256:]
                break
            vals = struct.unpack("<11f", buf[idx+1:idx+45])
            if (
                vals[2] in (0.0, 1.0)
                and vals[6] in (0.0, 1.0)
                and vals[10] in (0.0, 1.0)
                and abs(vals[0]) < 1000.0
                and abs(vals[3]) < 20000.0
                and abs(vals[7]) < 20000.0
            ):
                latest = vals
                count += 1
                buf = buf[idx+45:]
            else:
                buf = buf[idx+1:]
        if latest is not None and (last_print < 0 or elapsed - last_print >= print_every):
            last_print = elapsed
            v = latest
            print(
                f"t={elapsed:4.2f}s | "
                f"ID1(loader): spd={v[0]:+6.2f} tgt={v[1]:+6.2f} on={int(v[2])} | "
                f"ID2(L): rpm={v[3]:+7.1f} cur={v[4]:+6.0f} out={v[5]:+6.0f} on={int(v[6])} | "
                f"ID3(R): rpm={v[7]:+7.1f} cur={v[8]:+6.0f} out={v[9]:+6.0f} on={int(v[10])}",
                flush=True,
            )
    return count, latest

def main():
    ap = argparse.ArgumentParser(description="Diagnose GimbalB friction + loader telemetry")
    ap.add_argument("--loader-only", action="store_true", help="Only spin loader (gb_target=TARGET) without friction wheels")
    ap.add_argument("--target", type=float, default=10.0, help="Target rad/s for --loader-only (can be negative, e.g. -5)")
    ap.add_argument("--seconds", type=float, default=2.5, help="Active test duration")
    args = ap.parse_args()

    fd = open_gimbal()
    try:
        # Pause Unicomm 43B TX temporarily so 100Hz 0xAC GimbalB telemetry streams out
        send_cmd(fd, "yfree=1#plot=1#")
        time.sleep(0.15)
        print("=== Idle check (0.6s) ===", flush=True)
        n, _ = read_ac_frames(fd, 0.6, print_every=0.2)
        if n == 0:
            print("WARNING: No 0xAC frames received! Check /dev/gimbal.", flush=True)

        if args.loader_only:
            print(f"=== Loader-only test: gb_target={args.target:g}# ({args.seconds}s) ===", flush=True)
            send_cmd(fd, f"gb_target={args.target:g}#")
            read_ac_frames(fd, args.seconds, print_every=0.15)
            send_cmd(fd, "gb_target=0#")
        else:
            print(f"=== Full shoot test: gb_shoot=1# ({args.seconds}s) ===", flush=True)
            send_cmd(fd, "gb_shoot=1#")
            read_ac_frames(fd, args.seconds, print_every=0.15)
            send_cmd(fd, "gb_shoot=0#")

        print("=== Post-stop check (0.8s) ===", flush=True)
        read_ac_frames(fd, 0.8, print_every=0.2)
    finally:
        try:
            send_cmd(fd, "gb_target=0#gb_shoot=0#yfree=0#")
        except Exception:
            pass
        os.close(fd)
        print("=== Done (stopped & yaw restored) ===", flush=True)

if __name__ == "__main__":
    main()
