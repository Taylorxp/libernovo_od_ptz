"""诊断：yaw 保持期间 pitch 运动时 yaw 是否漂移，以及三轴联动失败现场。

串口以 DTR/RTS 拉低方式打开并持续读取 TELE 行，BLE 复用 v3 协议。
用法：python -I tools/ble_diag_yaw_hold.py AC:A7:04:26:69:92 COM11
"""
import asyncio
import sys
import time
import threading
from datetime import datetime

import serial
from bleak import BleakClient

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
CMD_SESSION, CMD_HEARTBEAT, CMD_MOVE, CMD_STOP, CMD_QUERY = 0xC0, 0xC1, 0xC2, 0xC4, 0xC6
NOTIFY_RESULT, NOTIFY_STATE, NOTIFY_DETAIL = 0xD0, 0xD1, 0xD2
PHASE = {1: "ACC", 2: "DONE", 3: "REJ", 4: "FAIL", 5: "CANCEL"}
REASON = {0: "OK", 1: "FORMAT", 2: "RANGE", 4: "SESSION", 5: "NOT_READY", 6: "BUSY", 0x0F: "DRIVE",
          0x13: "MOVE_TIMEOUT", 0x17: "STOPPED", 0x18: "CLOSED", 0x1A: "ZERO_CHANGED"}
STATE = {0: "IDLE", 1: "PREP", 2: "RUN", 3: "SETTLE", 4: "STOP", 5: "HOLD", 6: "FAULT"}


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def pack(cmd, sid, req, mask, body=b""):
    h = bytes([0xA5, cmd, 7 + len(body)]) + sid.to_bytes(2, "little") + req.to_bytes(4, "little") + bytes([mask])
    return h + body + bytes([crc8(h + body)])


def parse(data):
    if len(data) < 11 or data[0] != 0xA5 or len(data) != data[2] + 4:
        return None
    if crc8(data[:-1]) != data[-1]:
        return None
    return {"cmd": data[1], "sid": int.from_bytes(data[3:5], "little"),
            "id": int.from_bytes(data[5:9], "little"), "mask": data[9], "body": data[10:-1]}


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

    def since(self, mark):
        with self.lock:
            return self.lines[mark:]

    def mark(self):
        with self.lock:
            return len(self.lines)


def show_telem(lines, axes=("1", "2")):
    """每轴取最后一条 TELE 的关键字段。"""
    last = {}
    for _, t in lines:
        if t.startswith("TELE "):
            p = dict(x.split("=", 1) for x in t.split() if "=" in x)
            last[p.get("id")] = p
    for ax in axes:
        p = last.get(ax)
        if p:
            print(f"    TELE M{ax}: state={p['state']} ang={p['ang']} tgt={p['tgt']} vel={p['vel']} "
                  f"en={p['en']} uq={p['uq']} fault={p['fault']} stop={p['stop']}")


class Probe:
    def __init__(self, addr, mon):
        self.addr = addr
        self.mon = mon
        self.sid = 0
        self.req = 1
        self.beat = 1
        self.results = {}
        self.last_d1 = None
        self.d2_log = []
        self.running = True

    def notify(self, _, data):
        f = parse(bytes(data))
        if not f:
            return
        b = f["body"]
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        if f["cmd"] == NOTIFY_RESULT and len(b) >= 4:
            print(f"{ts} D0 id={f['id']} mask=0x{f['mask']:02X} {PHASE.get(b[1], b[1])}/{REASON.get(b[2], b[2])} cause=0x{b[3]:02X}")
            self.results.setdefault(f["id"], []).append(f)
        elif f["cmd"] == NOTIFY_STATE and len(b) >= 27:
            self.last_d1 = f
        elif f["cmd"] == NOTIFY_DETAIL and len(b) >= 28 and b[0] == 2:
            self.d2_log.append((time.monotonic(), f["mask"], b[1], b[4], int.from_bytes(b[10:14], "little", signed=True)))

    def d1(self):
        if not self.last_d1:
            return {}
        b = self.last_d1["body"]
        out = {}
        for i, n in enumerate(("yaw", "pitch", "roll")):
            o = i * 9
            out[n] = (int.from_bytes(b[o:o+4], "little", signed=True), STATE.get(b[o+8], b[o+8]),
                      int.from_bytes(b[o+4:o+8], "little"))
        return out

    async def write(self, cmd, mask=0, body=b""):
        r = self.req
        self.req += 1
        await self.client.write_gatt_char(NUS_RX, pack(cmd, self.sid, r, mask, body), response=True)
        return r

    async def beat_loop(self):
        while self.running:
            try:
                if self.sid:
                    await self.write(CMD_HEARTBEAT, body=b"", mask=0)
            except Exception:
                pass
            await asyncio.sleep(0.2)

    async def wait(self, r, timeout=12.0, terminal=False):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            fs = self.results.get(r, [])
            if fs:
                last = fs[-1]["body"][1]
                if terminal and last == 1:
                    await asyncio.sleep(0.02)
                    continue
                return fs[-1]
            await asyncio.sleep(0.02)
        return None

    async def do_move(self, label, mask, payload, dur):
        print(f"\n=== {label} mask=0x{mask:02X} payload={payload.hex(' ')} ===")
        mk = self.mon.mark()
        d2mk = len(self.d2_log)
        r = await self.write(CMD_MOVE, mask=mask, body=payload)
        first = await self.wait(r, 3.0)
        print("  first:", first and (PHASE.get(first['body'][1]), REASON.get(first['body'][2]), first['body'][3]))
        if first and first["body"][1] == 1:
            term = await self.wait(r, (dur + 8000) / 1000.0, terminal=True)
            print("  terminal:", term and (PHASE.get(term['body'][1]), REASON.get(term['body'][2]), term['body'][3]))
        await asyncio.sleep(0.8)
        print("  D1 after:", self.d1())
        d2s = self.d2_log[d2mk:]
        print(f"  D2 pushes={len(d2s)} last={d2s[-3:] if d2s else []}")
        show_telem(self.mon.since(mk))

    async def run(self):
        async with BleakClient(self.addr, timeout=15.0) as c:
            self.client = c
            await c.start_notify(NUS_TX, self.notify)
            r = await self.write(CMD_SESSION, body=bytes([1, 3]))
            res = await self.wait(r, 3.0)
            self.sid = res["sid"]
            print("sid", self.sid)
            task = asyncio.create_task(self.beat_loop())
            try:
                await asyncio.sleep(0.3)
                print("initial D1:", self.d1())
                # 1) yaw 小步定位，进入 HOLDING
                await self.do_move("yaw rel +10°", 1, bytes([1, 1]) + (1500).to_bytes(4, "little") + (1000).to_bytes(4, "little", signed=True), 1500)
                # 2) yaw 不动，pitch +20° 再回 0°
                await self.do_move("pitch abs +20°", 2, bytes([1, 0]) + (2000).to_bytes(4, "little") + (2000).to_bytes(4, "little", signed=True), 2000)
                await self.do_move("pitch abs 0°", 2, bytes([1, 0]) + (2000).to_bytes(4, "little") + (0).to_bytes(4, "little", signed=True), 2000)
                print("\nafter pitch roundtrip D1:", self.d1())
                # 3) 三轴联动 +5°
                body = bytes([1, 1]) + (2000).to_bytes(4, "little")
                for _ in range(3):
                    body += (500).to_bytes(4, "little", signed=True)
                await self.do_move("3-axis rel +5", 7, body, 2000)
                print("final D1:", self.d1())
            finally:
                self.running = False
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
                r = await self.write(CMD_STOP, mask=7)
                await self.wait(r, 2.0)
                r = await self.write(CMD_SESSION, body=bytes([2]))
                await self.wait(r, 2.0)


async def main():
    addr = sys.argv[1]
    port = sys.argv[2]
    mon = Mon(port)
    mon.send("TELEM 20")
    try:
        await Probe(addr, mon).run()
    finally:
        mon.send("TELEM 0")
        await asyncio.sleep(0.1)
        mon.stop = True
        mon.ser.close()


if __name__ == "__main__":
    asyncio.run(main())
