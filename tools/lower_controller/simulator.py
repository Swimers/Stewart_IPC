"""Run the lower-controller simulator with Python 3.10+."""

import ipaddress
import math
import queue
import re
import socket
import threading
import time
import tkinter as tk
from contextlib import ExitStack
from tkinter import ttk

from model import BASE, PLATFORM, Geometry, Motion
from wire import LOWER, ack, decode, feedback, imu_frame


def normalize_com_port(value):
    match = re.fullmatch(r"(?:COM)?([0-9]+)", value.strip(), re.IGNORECASE)
    if match is None or not match[1].strip("0"):
        raise ValueError("请输入 COM 端口名或端口号，例如 COM121 或 121")
    return "COM" + match[1].lstrip("0")


class ImuOutput:
    def __init__(self, port, protocol, rate, noise):
        self.port, self.protocol, self.rate, self.noise = port, protocol, rate, noise
        self.buffer = bytearray()
        self.phase = 0
        self.unlocked = False

    def tick(self, hz, state):
        if self.protocol == "HWT6033" and self.port.in_waiting:
            self.buffer.extend(self.port.read(min(1024, self.port.in_waiting)))
            while len(self.buffer) >= 8:
                if self.buffer[:2] != b"\xff\xaa":
                    del self.buffer[0]
                    continue
                cmd = bytes(self.buffer[:8])
                del self.buffer[:8]
                if cmd == bytes.fromhex("FFAA6988B5000000"):
                    self.unlocked = True
                elif self.unlocked and cmd == bytes.fromhex("FFAA030900000000"):
                    if hz <= 100:
                        raise ValueError("HWT 请求 100 Hz，计算频率必须高于 100 Hz")
                    self.rate = 100
                elif cmd == bytes.fromhex("FFAA000000000000"):
                    self.unlocked = False
                # 0x02 0E selects the already active ACC/GYRO/ANGLE group.
        self.phase += self.rate
        if self.phase >= hz:
            self.phase -= hz
            payload = imu_frame(self.protocol, state, self.noise)
            if self.port.write(payload) != len(payload):
                raise OSError("IMU 串口写入不完整")


def run(geometry, destination, hz, rate, channels, noise, stop, report):
    motion = Motion(geometry)
    try:
        with ExitStack() as stack:
            udp = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            udp.bind(LOWER)
            udp.setblocking(False)
            outputs = []
            for protocol, device in channels:
                try:
                    import serial
                except ImportError as exc:
                    raise ValueError(
                        "启用 IMU 需要 pyserial，请按 README 安装"
                    ) from exc
                try:
                    port = serial.Serial(
                        device,
                        2000000 if protocol == "HWT6033" else 500000,
                        timeout=0,
                        write_timeout=0.2,
                    )
                except serial.SerialException as exc:
                    raise OSError(
                        f"无法打开模拟器侧 {device}。请确认该端口存在且未被占用，"
                        f"上位机应打开虚拟串口对的另一端。系统信息：{exc}"
                    ) from exc
                stack.enter_context(port)
                outputs.append(ImuOutput(port, protocol, rate, noise))
            tick = sent = accepted = drops = phase = 0
            last_issue = ""
            start = time.monotonic()
            report("运行中")
            while not stop.is_set():
                sim_time = tick / hz
                delay = start + sim_time - time.monotonic()
                if delay > 0 and stop.wait(delay):
                    break
                if delay < -1:
                    raise RuntimeError("计算落后实际时间超过 1 秒，请降低频率")
                for _ in range(32):
                    try:
                        packet, peer = udp.recvfrom(65535)
                    except (BlockingIOError, ConnectionResetError):
                        break
                    try:
                        cmd, data, speed = decode(packet)
                        motion.command(cmd, data, speed, sim_time)
                    except (ValueError, OverflowError) as exc:
                        drops += 1
                        last_issue = str(exc)
                        continue
                    # On a shared Windows loopback adapter the wildcard-bound
                    # host can send with the controller's own source address.
                    udp.sendto(ack(cmd), destination if peer == LOWER else peer)
                    accepted += 1
                state = motion.state(sim_time)
                lengths = geometry.lengths(state[0])
                phase += rate
                if phase >= hz:
                    phase -= hz
                    udp.sendto(
                        feedback(motion.cmd, lengths, geometry.home), destination
                    )
                    sent += 1
                for output in outputs:
                    output.tick(hz, state)
                if tick % hz == 0:
                    report(
                        f"运行中  RX {accepted}   TX {sent}   DROP {drops}   {last_issue}"
                    )
                tick += 1
    except Exception as exc:
        report(f"启动或运行失败  {exc}")
    else:
        report("已停止")


class App:
    def __init__(self, root):
        self.root = root
        root.title("Stewart 下平台模拟器")
        root.columnconfigure(0, weight=1)
        self.settings = ttk.Frame(root, padding=12)
        self.settings.grid(sticky="ew")
        self.settings.columnconfigure(1, weight=1)
        self.inputs = []
        for i, (label, value) in enumerate(
            (
                ("上位机 IPv4", "192.168.31.1"),
                ("上位机端口", "8080"),
                ("计算频率（Hz）", "500"),
                ("反馈 / IMU 频率（Hz）", "50"),
                ("IMU 姿态噪声 σ（°）", "0.001"),
            )
        ):
            ttk.Label(self.settings, text=label).grid(row=i, column=0, sticky="w")
            field = ttk.Entry(self.settings)
            field.insert(0, value)
            field.grid(row=i, column=1, sticky="ew")
            self.inputs.append(field)
        self.coords = []
        for i, (name, joints) in enumerate(
            (("基座铰点", BASE), ("动平台局部铰点", PLATFORM))
        ):
            group = ttk.LabelFrame(self.settings, text=name + " XYZ（mm，按腿 1–6）")
            group.grid(row=5, column=i, pady=8, sticky="ew")
            box = tk.Text(group, width=32, height=6, wrap="none")
            box.insert("1.0", "\n".join(" ".join(map(str, p)) for p in joints))
            box.pack(fill="x")
            self.coords.append(box)
        self.channels = []
        for i in range(4):
            group = ttk.Frame(self.settings)
            group.grid(row=6 + i, columnspan=2, sticky="w")
            ttk.Label(group, text=f"IMU {i+1}").pack(side="left")
            protocol = ttk.Combobox(
                group, state="readonly", values=("关闭", "HWT6033", "ANO DT"), width=9
            )
            protocol.current(0)
            protocol.pack(side="left", padx=8)
            ttk.Label(group, text="模拟器侧端口（如 COM121 或 121）").pack(side="left")
            device = ttk.Entry(group, width=12)
            device.pack(side="left", padx=6)
            self.channels.append((protocol, device))
        self.button = ttk.Button(root, text="启动转发", command=self.toggle)
        self.button.grid(pady=4)
        self.status = tk.StringVar(value="已停止")
        ttk.Label(root, textvariable=self.status, wraplength=540).grid(padx=12, pady=6)
        self.events = queue.SimpleQueue()
        self.worker = None
        self.closing = False
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)

    def toggle(self):
        if self.worker:
            self.stop.set()
            return
        try:
            host, port, hz, rate, noise = [entry.get().strip() for entry in self.inputs]
            destination = (str(ipaddress.IPv4Address(host)), int(port))
            hz, rate, noise = int(hz), int(rate), float(noise)
            if not 0 < destination[1] < 65536 or destination == LOWER:
                raise ValueError("请指定有效的上位机接收端点")
            if not 1 <= rate < hz <= 5000 or not math.isfinite(noise) or noise < 0:
                raise ValueError("需要 1 ≤ 发送频率 < 计算频率 ≤ 5000，且噪声非负")
            geometry = Geometry(
                *[
                    [
                        tuple(map(float, line.split()))
                        for line in box.get("1.0", "end").strip().splitlines()
                    ]
                    for box in self.coords
                ]
            )
            channels = []
            ports = set()
            for i, (protocol, device) in enumerate(self.channels, start=1):
                if protocol.current() == 0:
                    continue
                try:
                    port_name = normalize_com_port(device.get())
                except ValueError as exc:
                    raise ValueError(f"IMU {i}：{exc}") from exc
                if port_name in ports:
                    raise ValueError(f"IMU {i}：{port_name} 已分配给另一个模拟器通道")
                ports.add(port_name)
                channels.append((protocol.get(), port_name))
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.stop = threading.Event()
        self.worker = threading.Thread(
            target=run,
            args=(
                geometry,
                destination,
                hz,
                rate,
                channels,
                noise,
                self.stop,
                self.events.put,
            ),
        )
        self.worker.start()
        self.button.configure(text="停止转发")
        self.lock(True)

    def lock(self, active):
        for widget in self.inputs + self.coords + [d for _, d in self.channels]:
            widget.configure(state="disabled" if active else "normal")
        for p, _ in self.channels:
            p.configure(state="disabled" if active else "readonly")

    def close(self):
        self.closing = True
        if self.worker:
            self.stop.set()

    def poll(self):
        while not self.events.empty():
            self.status.set(self.events.get())
        if self.worker and not self.worker.is_alive():
            self.worker.join()
            self.worker = None
            self.button.configure(text="启动转发")
            self.lock(False)
        if self.closing and not self.worker:
            self.root.destroy()
        else:
            self.root.after(100, self.poll)


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
