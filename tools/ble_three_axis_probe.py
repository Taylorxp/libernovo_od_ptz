"""BLE v3 三轴实测探针（串口日志同步监控）。

覆盖 yaw/roll 小幅往返、pitch 绝对 ±20° 定位、三轴联动，并汇总到位误差、D2 推送量、
D0 异常和串口捕获的后端故障日志。串口以 DTR/RTS 拉低方式打开，避免复位设备。

用法：python -I tools/ble_three_axis_probe.py [设备地址] [--serial COM11]
"""
import asyncio
import sys
import time
import threading
from datetime import datetime

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

CMD_SESSION = 0xC0
CMD_HEARTBEAT = 0xC1
CMD_MOVE = 0xC2
CMD_STOP = 0xC4
CMD_QUERY = 0xC6

NOTIFY_RESULT = 0xD0
NOTIFY_STATE = 0xD1
NOTIFY_DETAIL = 0xD2

PHASE_NAMES = {1: "ACCEPTED", 2: "DONE", 3: "REJECTED", 4: "FAILED", 5: "CANCELLED"}
REASON_NAMES = {
    0x00: "OK", 0x01: "FORMAT", 0x02: "RANGE", 0x03: "VERSION", 0x04: "SESSION",
    0x05: "NOT_READY", 0x06: "BUSY", 0x07: "UNSUPPORTED", 0x08: "STALE_ID",
    0x09: "NO_RECORD", 0x0A: "RX_OVERFLOW", 0x0B: "FRAGMENT", 0x0C: "FRAG_TIMEOUT",
    0x0D: "ACK_TIMEOUT", 0x0E: "PREP_TIMEOUT", 0x0F: "DRIVE", 0x10: "FEEDBACK",
    0x11: "STALL", 0x12: "OVERCURRENT", 0x13: "MOVE_TIMEOUT", 0x14: "HEARTBEAT_TIMEOUT",
    0x15: "AUTH_TIMEOUT", 0x16: "INPUT_TIMEOUT", 0x17: "STOPPED", 0x18: "CLOSED",
    0x19: "STOP_UNCONFIRMED", 0x1A: "ZERO_CHANGED", 0x1B: "LINK_LOST",
}
STATE_NAMES = {0: "IDLE", 1: "PREPARING", 2: "RUNNING", 3: "SETTLING", 4: "STOPPING", 5: "HOLDING", 6: "FAULT"}
AXIS_NAMES = {1: "yaw", 2: "pitch", 4: "roll"}


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def pack_frame(cmd: int, sid: int, req_id: int, mask: int, body: bytes = b"") -> bytes:
    length = 7 + len(body)
    header = bytes([0xA5, cmd, length]) + sid.to_bytes(2, "little") + req_id.to_bytes(4, "little") + bytes([mask])
    frame = header + body
    return frame + bytes([crc8(frame)])


def parse_frame(data: bytes):
    if len(data) < 11 or data[0] != 0xA5:
        return None
    length = data[2]
    if len(data) != length + 4 or crc8(data[:-1]) != data[-1]:
        return None
    return {
        "cmd": data[1],
        "sid": int.from_bytes(data[3:5], "little"),
        "id": int.from_bytes(data[5:9], "little"),
        "mask": data[9],
        "body": data[10:-1],
    }


def parse_detail(body: bytes):
    if len(body) < 28 or body[0] != 2:
        return None
    return {
        "state": STATE_NAMES.get(body[1], body[1]),
        "mode": body[2],
        "group": body[3],
        "flags": f"0x{body[4]:02X}",
        "fault": body[5],
        "owner": int.from_bytes(body[6:10], "little"),
        "target": int.from_bytes(body[10:14], "little", signed=True),
        "speed_mrpm": int.from_bytes(body[14:18], "little", signed=True),
        "limit": int.from_bytes(body[18:20], "little"),
        "remaining": int.from_bytes(body[20:24], "little"),
        "sample": int.from_bytes(body[24:28], "little"),
    }


class SerialWatch:
    def __init__(self, port):
        self.port = port
        self.ser = None
        self.lines = []
        self.lock = threading.Lock()
        self.stop = False
        self.thread = None

    def start(self):
        import serial
        s = serial.Serial()
        s.port = self.port
        s.baudrate = 115200
        s.timeout = 0.1
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        buf = b""
        while not self.stop:
            try:
                data = self.ser.read(4096)
            except Exception:
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    with self.lock:
                        self.lines.append((time.monotonic(), text))

    def snapshot(self):
        with self.lock:
            return list(self.lines)

    def stop_watch(self):
        self.stop = True
        try:
            self.ser.close()
        except Exception:
            pass


class Probe:
    def __init__(self, address):
        self.address = address
        self.client = None
        self.sid = 0
        self.next_req = 1
        self.next_beat = 1
        self.running = True
        self.results = {}   # req id -> list of D0 frames
        self.details = {}
        self.last_state = None
        self.d2_count = 0
        self.anomalies = []
        self.serial = None

    def on_notify(self, _, data):
        frame = parse_frame(bytes(data))
        if frame is None:
            self.anomalies.append(f"INVALID RX: {bytes(data).hex(' ').upper()}")
            return
        cmd = frame["cmd"]
        body = frame["body"]
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        if cmd == NOTIFY_RESULT and len(body) >= 4:
            original, phase, reason, cause = body[:4]
            text = (f"{ts} D0 id={frame['id']} mask=0x{frame['mask']:02X} orig=0x{original:02X} "
                    f"{PHASE_NAMES.get(phase, phase)} {REASON_NAMES.get(reason, reason)} cause=0x{cause:02X}")
            print(text)
            self.results.setdefault(frame["id"], []).append(frame)
            if phase in (3, 4):
                self.anomalies.append(text)
        elif cmd == NOTIFY_STATE and len(body) >= 27:
            self.last_state = frame
        elif cmd == NOTIFY_DETAIL:
            self.d2_count += 1
            info = parse_detail(body)
            if info:
                self.details[frame["id"]] = (frame["mask"], info)
                if info["fault"]:
                    self.anomalies.append(f"D2 fault axis=0x{frame['mask']:02X} fault=0x{info['fault']:02X} {info}")
        else:
            print(f"{ts} RX cmd=0x{cmd:02X} id={frame['id']} mask=0x{frame['mask']:02X} body={body.hex(' ').upper()}")

    async def write(self, cmd, mask=0, body=b"", req_id=None):
        if req_id is None:
            req_id = self.next_req
            self.next_req += 1
        frame = pack_frame(cmd, self.sid, req_id, mask, body)
        await self.client.write_gatt_char(NUS_RX, frame, response=True)
        return req_id

    async def heartbeat(self):
        while self.running:
            try:
                if self.sid:
                    await self.write(CMD_HEARTBEAT, req_id=self.next_beat)
                    self.next_beat += 1
            except Exception as exc:
                print("heartbeat error:", exc)
            await asyncio.sleep(0.2)

    def phase_of(self, req_id):
        frames = self.results.get(req_id, [])
        return frames[-1]["body"][1] if frames else None

    async def wait_phase(self, req_id, timeout, terminal_only=False):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            phase = self.phase_of(req_id)
            if phase is not None:
                if terminal_only and phase == 1:
                    await asyncio.sleep(0.02)
                    continue
                return self.results[req_id][-1]
            await asyncio.sleep(0.02)
        return None

    async def open_session(self):
        req = await self.write(CMD_SESSION, body=bytes([1, 3]))
        result = await self.wait_phase(req, 3.0)
        if not result or result["body"][1] != 2:
            raise RuntimeError(f"OPEN failed: {result}")
        self.sid = result["sid"]
        print(f"Session opened sid=0x{self.sid:04X}")

    async def close_session(self):
        req = await self.write(CMD_SESSION, body=bytes([2]))
        await self.wait_phase(req, 2.0)
        self.sid = 0

    async def stop_all(self):
        req = await self.write(CMD_STOP, mask=7)
        await self.wait_phase(req, 2.0)

    async def query_axis(self, mask):
        req = await self.write(CMD_QUERY, mask=mask, body=bytes([2]))
        await asyncio.sleep(0.3)
        return self.details.get(req)

    def d1_axes(self):
        if not self.last_state:
            return {}
        body = self.last_state["body"]
        out = {}
        for i, name in enumerate(("yaw", "pitch", "roll")):
            off = i * 9
            out[name] = (
                int.from_bytes(body[off:off+4], "little", signed=True),
                STATE_NAMES.get(body[off+8], body[off+8]),
                int.from_bytes(body[off+4:off+8], "little"),
            )
        return out

    def d2_mark(self):
        return self.d2_count

    async def move(self, label, mask, payload, duration_ms, expected_delta=None):
        """发送 MOVE（mode 1 已在 payload 开头），等待 ACCEPTED 与终态。"""
        print(f"\n=== {label} (mask=0x{mask:02X}) ===")
        before = self.d1_axes()
        d2_before = self.d2_count
        serial_before = len(self.serial.snapshot()) if self.serial else 0
        req = await self.write(CMD_MOVE, mask=mask, body=payload)
        t0 = time.monotonic()
        first = await self.wait_phase(req, 3.0)
        if first is None:
            self.anomalies.append(f"{label}: no response id={req}")
            return None
        phase = first["body"][1]
        if phase != 1:
            reason = REASON_NAMES.get(first["body"][2], first["body"][2])
            print(f"{label}: immediate {PHASE_NAMES.get(phase, phase)}/{reason} id={req}")
            self.anomalies.append(f"{label}: immediate {PHASE_NAMES.get(phase, phase)}/{reason}")
            return first
        terminal = await self.wait_phase(req, (duration_ms + 8000) / 1000.0, terminal_only=True)
        elapsed = time.monotonic() - t0
        if terminal is None:
            self.anomalies.append(f"{label}: no terminal within timeout id={req}")
            return None
        tphase = PHASE_NAMES.get(terminal["body"][1], terminal["body"][1])
        treason = REASON_NAMES.get(terminal["body"][2], terminal["body"][2])
        cause = terminal["body"][3]
        print(f"{label}: {tphase}/{treason} cause=0x{cause:02X} after {elapsed:.2f}s "
              f"(D2 push={self.d2_count - d2_before})")
        if tphase != "DONE":
            self.anomalies.append(f"{label}: terminal {tphase}/{treason} cause=0x{cause:02X}")
        await asyncio.sleep(0.8)
        after = self.d1_axes()
        for ax in ("yaw", "pitch", "roll"):
            if ax in before and ax in after:
                delta = after[ax][0] - before[ax][0]
                print(f"  {ax}: {before[ax][0]/100:+.2f}° -> {after[ax][0]/100:+.2f}° "
                      f"(Δ={delta/100:+.2f}°) state={after[ax][1]} owner={after[ax][2]}")
        if expected_delta:
            for ax, delta in expected_delta.items():
                if ax in before and ax in after:
                    actual = after[ax][0] - before[ax][0]
                    err = actual - delta
                    print(f"  check {ax}: expected Δ={delta/100:+.2f}°, actual Δ={actual/100:+.2f}°, err={err/100:+.2f}°")
                    if abs(err) > 20:
                        self.anomalies.append(f"{label}: {ax} position error {err/100:+.2f}°")
        if self.serial:
            new_lines = self.serial.snapshot()[serial_before:]
            for _, text in new_lines:
                if "fault" in text or "align" in text or "overspeed" in text or "disturb" in text:
                    print("  [serial]", text)
        return terminal

    async def move_relative(self, label, mask, deltas_cdeg, duration_ms=1500):
        payload = bytes([0x01, 0x01]) + duration_ms.to_bytes(4, "little")
        for d in deltas_cdeg:
            payload += int(d).to_bytes(4, "little", signed=True)
        expected = None
        if mask == 0x01:
            expected = {"yaw": deltas_cdeg[0]}
        elif mask == 0x02:
            expected = {"pitch": deltas_cdeg[0]}
        elif mask == 0x04:
            expected = {"roll": deltas_cdeg[0]}
        elif mask == 0x07:
            expected = {"yaw": deltas_cdeg[0], "pitch": deltas_cdeg[1], "roll": deltas_cdeg[2]}
        return await self.move(label, mask, payload, duration_ms, expected)

    async def move_absolute(self, label, mask, positions_cdeg, duration_ms=2000):
        payload = bytes([0x01, 0x00]) + duration_ms.to_bytes(4, "little")
        for p in positions_cdeg:
            payload += int(p).to_bytes(4, "little", signed=True)
        return await self.move(label, mask, payload, duration_ms)

    async def run(self, serial_watch=None):
        self.serial = serial_watch
        print(f"Connecting {self.address}...")
        async with BleakClient(self.address, timeout=15.0) as client:
            self.client = client
            print("MTU:", client.mtu_size)
            await client.start_notify(NUS_TX, self.on_notify)
            await self.open_session()
            beat = asyncio.create_task(self.heartbeat())
            try:
                await asyncio.sleep(0.5)
                print("\n--- Initial axis state ---")
                for mask in (1, 2, 4):
                    print("  query", AXIS_NAMES[mask], await self.query_axis(mask))
                print("  D1:", self.d1_axes())

                await self.move_relative("yaw rel +10°", 0x01, [1000], 1500)
                await self.move_relative("yaw rel -10°", 0x01, [-1000], 1500)

                await self.move_relative("roll rel +10°", 0x04, [1000], 1500)
                await self.move_relative("roll rel -10°", 0x04, [-1000], 1500)

                await self.move_absolute("pitch abs +20°", 0x02, [2000], 2000)
                print("  pitch detail after +20°:", await self.query_axis(2))
                await asyncio.sleep(1.2)
                print("  D1 1.2s after +20°:", self.d1_axes())

                await self.move_absolute("pitch abs -20°", 0x02, [-2000], 2000)
                print("  pitch detail after -20°:", await self.query_axis(2))
                await asyncio.sleep(1.2)
                print("  D1 1.2s after -20°:", self.d1_axes())

                await self.move_absolute("pitch abs 0°", 0x02, [0], 2000)
                print("  D1 after 0°:", self.d1_axes())

                await self.move_relative("3-axis rel +5°/+5°/+5°", 0x07, [500, 500, 500], 2000)
                await self.move_relative("3-axis rel -5°/-5°/-5°", 0x07, [-500, -500, -500], 2000)

                print("\n--- Final axis states ---")
                for mask in (1, 2, 4):
                    print("  query", AXIS_NAMES[mask], await self.query_axis(mask))
                print("  D1:", self.d1_axes())
            finally:
                self.running = False
                beat.cancel()
                try:
                    await beat
                except asyncio.CancelledError:
                    pass
                await self.stop_all()
                await self.close_session()
                await client.stop_notify(NUS_TX)
            print("Disconnected")
            print("\n=== ANOMALIES ===")
            for item in self.anomalies:
                print(item)
            print(f"Total anomalies: {len(self.anomalies)}")


async def find_device():
    devices = await BleakScanner.discover(timeout=5.0)
    for d in devices:
        if d.name == "OD-PTZ":
            return d.address
    return None


async def main():
    args = sys.argv[1:]
    serial_port = None
    if "--serial" in args:
        idx = args.index("--serial")
        serial_port = args[idx + 1]
        del args[idx:idx + 2]
    address = args[0] if args else await find_device()
    if not address:
        print("OD-PTZ not found")
        return
    watch = None
    if serial_port:
        watch = SerialWatch(serial_port)
        watch.start()
        print(f"Serial monitor {serial_port} opened (DTR/RTS low)")
    probe = Probe(address)
    try:
        await probe.run(watch)
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        if watch:
            lines = watch.snapshot()
            faults = [t for _, t in lines if any(k in t for k in ("fault", "fault reason", "overspeed", "disturb", "align"))]
            if faults:
                print("\n=== SERIAL FAULT/ALIGN LINES ===")
                for t in faults:
                    print(t)
            watch.stop_watch()


if __name__ == "__main__":
    asyncio.run(main())
