"""BLE v3 yaw/roll 实机探针：连接 OD-PTZ，打开会话，执行小幅定位并记录问题。

用法：python tools/ble_yaw_roll_probe.py [device_address]
默认地址来自最近一次扫描到的 OD-PTZ。
"""
import asyncio
import sys
import time
from datetime import datetime

from bleak import BleakClient, BleakScanner

NUS_SERVICE = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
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


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8C
            else:
                crc >>= 1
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
    if len(data) != length + 4:
        return None
    if crc8(data[:-1]) != data[-1]:
        return None
    sid = int.from_bytes(data[3:5], "little")
    req_id = int.from_bytes(data[5:9], "little")
    mask = data[9]
    body = data[10:-1]
    return {"cmd": data[1], "sid": sid, "id": req_id, "mask": mask, "body": body, "raw": data}


def hexs(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


class StandProbe:
    def __init__(self, address: str):
        self.address = address
        self.client = None
        self.sid = 0
        self.next_req = 1
        self.next_beat = 1
        self.running = True
        self.results = {}
        self.states = []
        self.details = []
        self.raw_log = []

    def log(self, direction: str, frame: dict):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        entry = (ts, direction, frame)
        self.raw_log.append(entry)
        cmd = frame["cmd"]
        body = frame["body"]
        if cmd == NOTIFY_RESULT and len(body) >= 4:
            original, phase, reason, cause = body[0], body[1], body[2], body[3]
            print(f"{ts} {direction} D0 id={frame['id']} mask=0x{frame['mask']:02X} "
                  f"orig=0x{original:02X} phase={PHASE_NAMES.get(phase, phase)} "
                  f"reason={REASON_NAMES.get(reason, reason)} cause=0x{cause:02X}")
        elif cmd == NOTIFY_STATE and len(body) >= 27:
            beat = frame["id"]
            axes = []
            for i, name in enumerate(("yaw", "pitch", "roll")):
                off = i * 9
                measured = int.from_bytes(body[off:off+4], "little", signed=True)
                owner = int.from_bytes(body[off+4:off+8], "little")
                state = body[off+8]
                valid = bool(frame["mask"] & (1 << i))
                axes.append(f"{name}={measured/100:.2f}°(v={valid}) owner={owner} {STATE_NAMES.get(state, state)}")
            print(f"{ts} {direction} D1 beat={beat} mask=0x{frame['mask']:02X} " + " | ".join(axes))
        elif cmd == NOTIFY_DETAIL:
            print(f"{ts} {direction} D2 id={frame['id']} mask=0x{frame['mask']:02X} body={hexs(body)}")
        else:
            print(f"{ts} {direction} cmd=0x{cmd:02X} id={frame['id']} mask=0x{frame['mask']:02X} body={hexs(body)}")

    def on_notify(self, _, data: bytes):
        frame = parse_frame(bytes(data))
        if frame is None:
            print("RX invalid:", hexs(bytes(data)))
            return
        self.log("RX", frame)
        if frame["cmd"] == NOTIFY_RESULT:
            self.results[frame["id"]] = frame
        elif frame["cmd"] == NOTIFY_STATE:
            self.states.append(frame)
        elif frame["cmd"] == NOTIFY_DETAIL:
            self.details.append(frame)

    async def write(self, cmd: int, mask: int = 0, body: bytes = b"", req_id: int = None):
        if req_id is None:
            req_id = self.next_req
            self.next_req += 1
        frame = pack_frame(cmd, self.sid, req_id, mask, body)
        parsed = parse_frame(frame)
        self.log("TX", parsed)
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
            await asyncio.sleep(0.25)

    async def wait_result(self, req_id: int, timeout: float = 5.0):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if req_id in self.results:
                return self.results[req_id]
            await asyncio.sleep(0.02)
        return None

    async def open_session(self):
        req = await self.write(CMD_SESSION, body=bytes([0x01, 0x03]))
        result = await self.wait_result(req)
        if not result or result["body"][1] != 2:
            raise RuntimeError(f"OPEN failed: {result}")
        self.sid = result["sid"]
        print(f"Session opened sid=0x{self.sid:04X}")
        await asyncio.sleep(0.1)

    async def query_axis(self, mask: int):
        req = await self.write(CMD_QUERY, mask=mask, body=bytes([0x02]))
        await asyncio.sleep(0.2)
        return req

    async def move_relative(self, mask: int, deltas_cdeg: list, duration_ms: int = 500):
        body = bytes([0x01, 0x01]) + duration_ms.to_bytes(4, "little")
        for delta in deltas_cdeg:
            body += int(delta).to_bytes(4, "little", signed=True)
        req = await self.write(CMD_MOVE, mask=mask, body=body)
        accepted = await self.wait_result(req, timeout=2.0)
        if not accepted:
            print(f"MOVE id={req} no response")
            return req, None
        if accepted["body"][1] == 1:
            print(f"MOVE id={req} accepted, waiting for terminal...")
            terminal = await self.wait_result(req, timeout=8.0)
            return req, terminal
        return req, accepted

    async def stop_all(self):
        req = await self.write(CMD_STOP, mask=0x07)
        result = await self.wait_result(req, timeout=2.0)
        print("STOP result:", result)
        return result

    async def close_session(self):
        req = await self.write(CMD_SESSION, body=bytes([0x02]))
        result = await self.wait_result(req, timeout=2.0)
        print("CLOSE result:", result)
        self.sid = 0

    async def run(self):
        print(f"Connecting to {self.address}...")
        async with BleakClient(self.address, timeout=15.0) as client:
            self.client = client
            print("Connected, MTU:", client.mtu_size)
            await client.start_notify(NUS_TX, self.on_notify)
            print("Notify subscribed")
            await self.open_session()

            beat_task = asyncio.create_task(self.heartbeat())
            try:
                await asyncio.sleep(0.5)
                await self.query_axis(0x01)
                await self.query_axis(0x04)

                print("\n=== YAW relative +100 cdeg (1°), 500 ms ===")
                await self.move_relative(0x01, [100], 500)
                await asyncio.sleep(1.0)

                print("\n=== ROLL relative +100 cdeg (1°), 500 ms ===")
                await self.move_relative(0x04, [100], 500)
                await asyncio.sleep(1.0)

                print("\n=== YAW+ROLL relative +100/+100 cdeg, 500 ms ===")
                await self.move_relative(0x05, [100, 100], 500)
                await asyncio.sleep(1.0)

                print("\n=== YAW relative -200 cdeg (-2°), 500 ms ===")
                await self.move_relative(0x01, [-200], 500)
                await asyncio.sleep(1.0)

                print("\n=== ROLL relative -200 cdeg (-2°), 500 ms ===")
                await self.move_relative(0x04, [-200], 500)
                await asyncio.sleep(1.0)

                print("\n=== Final axis queries ===")
                await self.query_axis(0x01)
                await self.query_axis(0x04)
                await asyncio.sleep(0.5)
            finally:
                self.running = False
                beat_task.cancel()
                try:
                    await beat_task
                except asyncio.CancelledError:
                    pass
                await self.stop_all()
                await self.close_session()
                await client.stop_notify(NUS_TX)
            print("Disconnected")


async def find_device():
    print("Scanning for OD-PTZ...")
    devices = await BleakScanner.discover(timeout=5.0)
    for d in devices:
        if d.name == "OD-PTZ":
            print("Found", d.address, d.name)
            return d.address
    return None


async def main():
    address = sys.argv[1] if len(sys.argv) > 1 else None
    if not address:
        address = await find_device()
    if not address:
        print("OD-PTZ not found")
        return
    probe = StandProbe(address)
    try:
        await probe.run()
    except Exception as exc:
        print("Probe failed:", exc)
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    asyncio.run(main())
