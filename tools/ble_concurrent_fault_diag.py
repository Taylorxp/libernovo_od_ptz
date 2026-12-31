"""并发运动触发 FOC DRIVE 故障的根因抓取：串口日志 + BLE 状态同步监控。"""
import asyncio
import sys
import time
import threading
from datetime import datetime

import serial
from bleak import BleakClient

sys.path.insert(0, "tools")
from ble_three_axis_probe import Probe, CMD_SESSION, CMD_MOVE, CMD_STOP, PHASE_NAMES, REASON_NAMES

KEYWORDS = ("fault", "disturb", "overspeed", "angle jump", "gap", "i2c", "motor=", "align", "stop")


class Mon:
    def __init__(self, port):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.05
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.lines = []
        self.lock = threading.Lock()
        self.stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        buf = b""
        while not self.stop:
            try:
                d = self.ser.read(4096)
            except Exception:
                break
            if not d:
                continue
            buf += d
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    with self.lock:
                        self.lines.append((time.monotonic(), text))

    def send(self, cmd):
        self.ser.write(cmd.encode() + b"\r\n")

    def snapshot(self):
        with self.lock:
            return list(self.lines)

    def mark(self):
        with self.lock:
            return len(self.lines)

    def stop_watch(self):
        self.stop = True
        try:
            self.ser.close()
        except Exception:
            pass


def telem_state(mon):
    last = {}
    for _, t in mon.snapshot():
        if t.startswith("TELE "):
            p = dict(x.split("=", 1) for x in t.split() if "=" in x)
            last[p.get("id")] = p
    return last


def wait_ready(mon, timeout=8.0):
    end = time.time() + timeout
    while time.time() < end:
        st = telem_state(mon)
        if st.get("1", {}).get("state") == "idle" and st.get("2", {}).get("state") == "idle" and st.get("1", {}).get("foc") == "1":
            return True
        time.sleep(0.1)
    return False


async def main():
    addr = sys.argv[1]
    port = sys.argv[2]
    mon = Mon(port)
    mon.send("TELEM 10")
    time.sleep(0.4)
    st = telem_state(mon)
    print("initial TELE:", {k: (v.get("state"), v.get("stop"), v.get("ang")) for k, v in st.items()})
    # 若 M1/M2 fault 则恢复
    for ax in ("1", "2"):
        if st.get(ax, {}).get("state") == "fault":
            print(f"M{ax} fault, running STOP+ALIGN")
            mon.send(f"M{ax} STOP")
            time.sleep(0.5)
            mon.send(f"M{ax} ALIGN")
            end = time.time() + 8
            while time.time() < end:
                time.sleep(0.5)
                if telem_state(mon).get(ax, {}).get("state") in ("idle",):
                    break
    print("after recovery:", {k: (v.get("state"), v.get("stop")) for k, v in telem_state(mon).items()})

    probe = Probe(addr)
    probe.serial = mon
    async with BleakClient(addr, timeout=15.0) as client:
        probe.client = client
        await client.start_notify("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", probe.on_notify)
        req = await probe.write(CMD_SESSION, body=bytes([1, 3]))
        res = await probe.wait_phase(req, 3.0)
        probe.sid = res["sid"]
        beat = asyncio.create_task(probe.heartbeat())
        try:
            await asyncio.sleep(0.5)
            for rnd in range(12):
                print(f"\n=== concurrent round {rnd} ===")
                mk = mon.mark()
                d2mk = probe.d2_count if hasattr(probe, 'd2_count') else 0
                r1 = await probe.write(CMD_MOVE, mask=1, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (500).to_bytes(4, "little", signed=True))
                r2 = await probe.write(CMD_MOVE, mask=2, body=bytes([1, 1]) + (1800).to_bytes(4, "little") + (1000).to_bytes(4, "little", signed=True))
                r3 = await probe.write(CMD_MOVE, mask=4, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (500).to_bytes(4, "little", signed=True))
                failed = False
                for rid, name, d in ((r1, "yaw", 1200), (r2, "pitch", 1800), (r3, "roll", 1200)):
                    await probe.wait_phase(rid, 3.0)
                    term = await probe.wait_phase(rid, (d + 8000) / 1000.0, terminal_only=True)
                    if term:
                        ph = PHASE_NAMES.get(term["body"][1])
                        rs = REASON_NAMES.get(term["body"][2])
                        print(f"  {name}: {ph}/{rs} cause=0x{term['body'][3]:02X}")
                        if ph != "DONE":
                            failed = True
                    else:
                        print(f"  {name}: NO TERMINAL")
                        failed = True
                await asyncio.sleep(0.8)
                print("  D1:", probe.d1_axes())
                # 打印本轮新增的串口关键行
                for _, text in mon.snapshot()[mk:]:
                    if any(k in text.lower() for k in KEYWORDS) and not text.startswith("TELE"):
                        print("  [serial]", text)
                print("  TELE:", {k: (v.get("state"), v.get("stop"), v.get("ang"), v.get("tgt"), v.get("uq")) for k, v in telem_state(mon).items()})
                if failed:
                    print("  -> fault captured, stopping rounds")
                    break
                # 回到起点
                r1 = await probe.write(CMD_MOVE, mask=1, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (-500).to_bytes(4, "little", signed=True))
                r2 = await probe.write(CMD_MOVE, mask=2, body=bytes([1, 1]) + (1800).to_bytes(4, "little") + (-1000).to_bytes(4, "little", signed=True))
                r3 = await probe.write(CMD_MOVE, mask=4, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (-500).to_bytes(4, "little", signed=True))
                for rid, name in ((r1, "yaw"), (r2, "pitch"), (r3, "roll")):
                    await probe.wait_phase(rid, 3.0)
                    term = await probe.wait_phase(rid, 11.0, terminal_only=True)
                    if term:
                        print(f"  back {name}: {PHASE_NAMES.get(term['body'][1])}/{REASON_NAMES.get(term['body'][2])}")
                await asyncio.sleep(0.8)
        finally:
            probe.running = False
            beat.cancel()
            try:
                await beat
            except asyncio.CancelledError:
                pass
            r = await probe.write(CMD_STOP, mask=7)
            await probe.wait_phase(r, 2.0)
            r = await probe.write(CMD_SESSION, body=bytes([2]))
            await probe.wait_phase(r, 2.0)
            mon.send("TELEM 0")
            await asyncio.sleep(0.1)
            mon.stop_watch()


if __name__ == "__main__":
    asyncio.run(main())
