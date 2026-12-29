#!/usr/bin/env python3
"""
PC 侧驱动外骨骼测试脚本

两条链路:
  1) PC --UDP--> ads1298 (192.168.4.1:10456, 源 IP 必须是 192.168.4.2)
     ads1298 --ESP-NOW 广播--> 外骨骼 ESP32-S3 (信道 1)

     UDP 指令 (负载为 ASCII 或原始字节):
       0  IDLE   停止/待机，发 '0'（逻辑电平归 0）
       1  STEP   单步：ads1298 发 '0' -> 300ms -> '1'，外骨骼摆动一次
       2  AUTO   自动循环：立即触发一轮，之后每 7s 一轮
       3  PAUSE  关自动/取消待发，不发包
       4..7      保留（同 PAUSE，仅记录）

  2) PC --USB CDC--> 外骨骼 ESP32-S3 (/dev/ttyACM*)
     外骨骼触发前的本地准备（V2.6 固件要求）:
       p0      台架旁路足底（要求 IDLE 且无 FAULT）
       z       抓零点（要求 ONLINE=YES、GyroCal=YES）
       r       清 FAULT（要求 ONLINE=YES、硬件健康）
       !       软件急停（零力矩 + 锁 FAULT）
       status  打印状态

用法:
  python3 drive_exo.py step                 # UDP 0 -> 1，单次摆动
  python3 drive_exo.py auto                 # UDP 2，自动循环
  python3 drive_exo.py stop                 # UDP 3 再 0
  python3 drive_exo.py raw 5                # UDP 5
  python3 drive_exo.py bench-step           # USB p0 + z -> UDP 1
  python3 drive_exo.py bench-auto           # USB p0 + z -> UDP 2
  python3 drive_exo.py clear-zero           # USB r + p0 + z（清 FAULT 并抓零点）
  python3 drive_exo.py status               # USB status

选项:
  --host 192.168.4.1    ads1298 AP 地址
  --port 10456          ads1298 UDP 指令端口
  --src  192.168.4.2    本机 Wi-Fi 地址（必须匹配固件源 IP 过滤）
  --exo  /dev/ttyACM0   外骨骼 USB CDC 串口（仅 USB 相关子命令需要）
"""

import argparse
import socket
import sys
import threading
import time

UDP_STATE_IDLE = 0
UDP_STATE_STEP = 1
UDP_STATE_AUTO = 2
UDP_STATE_PAUSE = 3


# ============================================================
# UDP -> ads1298
# ============================================================

def send_udp(host, port, src, payload: bytes):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if src:
        s.bind((src, 0))
    n = s.sendto(payload, (host, port))
    s.close()
    return n


def udp_cmd(args, state: int):
    """发送 0..7 状态指令给 ads1298"""
    if not 0 <= state <= 7:
        raise SystemExit("state must be 0..7")
    payload = str(state).encode()
    n = send_udp(args.host, args.port, args.src, payload)
    print(f"UDP -> {args.host}:{args.port} '{payload.decode()}' ({n} bytes, src={args.src or 'auto'})")


# ============================================================
# USB CDC <-> 外骨骼
# ============================================================

class ExoSerial:
    def __init__(self, port: str, baud: int = 115200):
        import serial  # pyserial

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.buf = bytearray()
        self.stop = False
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        while not self.stop:
            try:
                d = self.ser.read(4096)
            except Exception:
                break
            if d:
                with self.lock:
                    self.buf.extend(d)

    def text(self) -> str:
        with self.lock:
            return bytes(self.buf).decode("utf-8", "replace")

    def clear(self):
        with self.lock:
            self.buf.clear()

    def send(self, line: str):
        self.ser.write((line + "\r\n").encode())

    def wait_for(self, substr: str, timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            if substr in self.text():
                return True
            time.sleep(0.05)
        return False

    def status(self, timeout: float = 1.0) -> str:
        self.clear()
        self.send("status")
        end = time.time() + timeout
        while time.time() < end:
            t = self.text()
            if "STATE=" in t and "IMU_CF" in t:
                break
            time.sleep(0.05)
        return self.text()

    def close(self):
        self.stop = True
        time.sleep(0.1)
        try:
            self.ser.close()
        except Exception:
            pass


def _last_line(text: str, prefix: str) -> str:
    lines = [l.strip() for l in text.replace("\r", "").split("\n") if l.strip()]
    for l in reversed(lines):
        if l.startswith(prefix):
            return l
    return ""


def bench_prepare(exo: ExoSerial, need_zero: bool = True):
    """
    外骨骼台架准备：等 ONLINE + GyroCal -> 清 FAULT -> p0 -> z
    """
    print("waiting for exo ONLINE=YES and GyroCal=YES ...")
    deadline = time.time() + 20.0
    st = ""
    while time.time() < deadline:
        st = exo.status(0.8)
        if "ONLINE=YES" in st and "GyroCal=YES" in st:
            break
        time.sleep(0.3)
    else:
        print(st)
        raise SystemExit("timeout: exo ONLINE/GyroCal not ready")

    state_line = _last_line(st, "STATE=")
    print("status:", state_line)

    if "FAULT=YES" in state_line:
        print("clearing FAULT with 'r' ...")
        exo.clear()
        exo.send("r")
        if not exo.wait_for("#FAULT_CLEARED", 2.0):
            print(exo.text())
            raise SystemExit("FAULT clear failed")
        time.sleep(0.3)
        st = exo.status(0.8)
        state_line = _last_line(st, "STATE=")
        print("status:", state_line)

    if "STATE=IDLE" not in state_line:
        raise SystemExit("exo is not IDLE: " + state_line)

    if "PLANTAR=TEST_BYPASS" not in state_line:
        print("sending 'p0' (bench plantar bypass) ...")
        exo.clear()
        exo.send("p0")
        if not exo.wait_for("#PLANTAR_MODE,TEST_BYPASS", 1.5):
            print(exo.text())
            raise SystemExit("p0 failed: " + _last_line(exo.text(), "#PLANTAR_MODE"))
        time.sleep(0.2)

    if need_zero and "ZERO=YES" not in exo.status(0.8):
        print("sending 'z' (capture zero) ...")
        for _ in range(10):
            exo.clear()
            exo.send("z")
            end = time.time() + 0.8
            ok = False
            while time.time() < end:
                t = exo.text()
                if "#ZERO_CAPTURED" in t:
                    ok = True
                    break
                if "#ZERO_BLOCKED" in t:
                    break
                time.sleep(0.05)
            if ok:
                break
            t = exo.text()
            blocked = _last_line(t, "#ZERO_BLOCKED")
            print("  z blocked:", blocked)
            if "FAULT" in blocked:
                raise SystemExit("cannot capture zero: FAULT")
            time.sleep(0.4)
        else:
            raise SystemExit("z failed after retries")

        st = exo.status(0.8)
        state_line = _last_line(st, "STATE=")
        print("status:", state_line)
        if "ZERO=YES" not in state_line:
            raise SystemExit("ZERO not captured: " + state_line)

    print("exo bench-ready: IDLE, ZERO=YES, PLANTAR=TEST_BYPASS, no FAULT")


# ============================================================
# main
# ============================================================

def main():
    ap = argparse.ArgumentParser(description="Drive exoskeleton via ads1298 UDP bridge / exo USB CDC")
    ap.add_argument("cmd", choices=[
        "step", "auto", "stop", "raw",
        "bench-step", "bench-auto", "clear-zero", "status",
    ])
    ap.add_argument("value", nargs="?", type=int, help="raw 子命令的 0..7 值")
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=10456)
    ap.add_argument("--src", default="192.168.4.2")
    ap.add_argument("--exo", default="/dev/ttyACM0")
    args = ap.parse_args()

    if args.cmd == "step":
        udp_cmd(args, UDP_STATE_IDLE)
        time.sleep(0.3)
        udp_cmd(args, UDP_STATE_STEP)      # ads1298: '0' -> 300ms -> '1'
        print("sent: one gait trigger (0 -> 300ms -> 1)")

    elif args.cmd == "auto":
        udp_cmd(args, UDP_STATE_AUTO)
        print("sent: auto loop ON (one gait every ~7s). Use 'stop' to stop.")

    elif args.cmd == "stop":
        udp_cmd(args, UDP_STATE_PAUSE)
        time.sleep(0.2)
        udp_cmd(args, UDP_STATE_IDLE)
        print("sent: auto OFF + idle '0'")

    elif args.cmd == "raw":
        if args.value is None:
            raise SystemExit("raw needs value 0..7")
        udp_cmd(args, args.value)

    elif args.cmd in ("bench-step", "bench-auto", "clear-zero"):
        exo = ExoSerial(args.exo)
        try:
            time.sleep(0.3)
            bench_prepare(exo)
        finally:
            exo.close()
        if args.cmd == "bench-step":
            # 重新打开导致复位时已等待过；这里直接发 UDP 状态 1
            time.sleep(0.2)
            udp_cmd(args, UDP_STATE_STEP)
            print("triggered: one gait via UDP")
        elif args.cmd == "bench-auto":
            time.sleep(0.2)
            udp_cmd(args, UDP_STATE_AUTO)
            print("triggered: auto loop via UDP")
        else:
            print("exo cleared + bench-ready")

    elif args.cmd == "status":
        exo = ExoSerial(args.exo)
        try:
            time.sleep(0.2)
            t = exo.status(1.2)
            print(t.replace("\r", ""))
        finally:
            exo.close()


if __name__ == "__main__":
    main()
