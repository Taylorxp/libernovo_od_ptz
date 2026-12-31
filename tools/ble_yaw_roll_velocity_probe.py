"""BLE v3 yaw/roll 速度/停止/冲突实机探针。

覆盖：上电零点复核、定时调速、持续调速心跳续期、C4 停止、轴占用 BUSY。
"""
import asyncio
import sys
import time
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
        "raw": data,
    }


def hexs(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


class Probe:
    def __init__(self, address):
        self.address = address
        self.client = None
        self.sid = 0
        self.next_req = 1
        self.next_beat = 1
        self.keep_ids = []
        self.running = True
        self.results = {}
        self.last_state = None
        self.errors = []

    def log(self, direction, frame):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        cmd = frame["cmd"]
        body = frame["body"]
        if cmd == NOTIFY_RESULT and len(body) >= 4:
            original, phase, reason, cause = body[:4]
            text = (f"{ts} {direction} D0 id={frame['id']} mask=0x{frame['mask']:02X} "
                    f"orig=0x{original:02X} {PHASE_NAMES.get(phase, phase)} "
                    f"{REASON_NAMES.get(reason, reason)} cause=0x{cause:02X}")
            print(text)
            if phase in (3, 4, 5):
                self.errors.append(text)
        elif cmd == NOTIFY_STATE and len(body) >= 27:
            self.last_state = frame
            if frame["id"] % 4 == 0:
                axes = []
                for i, name in enumerate(("yaw", "pitch", "roll")):
                    off = i * 9
                    measured = int.from_bytes(body[off:off+4], "little", signed=True)
                    owner = int.from_bytes(body[off+4:off+8], "little")
                    state = body[off+8]
                    axes.append(f"{name}={measured/100:.2f}°/{STATE_NAMES.get(state, state)}/o={owner}")
                print(f"{ts} {direction} D1 beat={frame['id']} " + " | ".join(axes))
        elif cmd == NOTIFY_DETAIL:
            print(f"{ts} {direction} D2 id={frame['id']} mask=0x{frame['mask']:02X} body={hexs(body)}")
        else:
            print(f"{ts} {direction} cmd=0x{cmd:02X} id={frame['id']} mask=0x{frame['mask']:02X} body={hexs(body)}")

    def on_notify(self, _, data):
        frame = parse_frame(bytes(data))
        if frame is None:
            print("RX invalid:", hexs(bytes(data)))
            return
        self.log("RX", frame)
        if frame["cmd"] == NOTIFY_RESULT:
            self.results[frame["id"]] = frame

    async def write(self, cmd, mask=0, body=b"", req_id=None):
        if req_id is None:
            req_id = self.next_req
            self.next_req += 1
        frame = pack_frame(cmd, self.sid, req_id, mask, body)
        self.log("TX", parse_frame(frame))
        await self.client.write_gatt_char(NUS_RX, frame, response=True)
        return req_id

    async def heartbeat(self):
        while self.running:
            try:
                if self.sid:
                    body = b"".join(i.to_bytes(4, "little") for i in self.keep_ids)
                    await self.write(CMD_HEARTBEAT, body=body, req_id=self.next_beat)
                    self.next_beat += 1
            except Exception as exc:
                print("heartbeat error:", exc)
            await asyncio.sleep(0.25)

    async def wait_result(self, req_id, timeout=5.0):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if req_id in self.results:
                return self.results[req_id]
            await asyncio.sleep(0.02)
        return None

    async def open_session(self):
        req = await self.write(CMD_SESSION, body=bytes([1, 3]))
        result = await self.wait_result(req)
        if not result or result["body"][1] != 2:
            raise RuntimeError(f"OPEN failed: {result}")
        self.sid = result["sid"]
        print(f"Session sid=0x{self.sid:04X}")

    async def close_session(self):
        req = await self.write(CMD_SESSION, body=bytes([2]))
        print("CLOSE:", await self.wait_result(req, 2.0))
        self.sid = 0

    async def stop(self, mask=7):
        req = await self.write(CMD_STOP, mask=mask)
        result = await self.wait_result(req, 2.0)
        print(f"STOP mask=0x{mask:02X} result={result}")
        return result

    async def velocity(self, mask, rpms, duration_ms):
        body = bytes([3]) + duration_ms.to_bytes(4, "little")
        for rpm in rpms:
            body += int(rpm).to_bytes(2, "little", signed=True)
        req = await self.write(CMD_MOVE, mask=mask, body=body)
        result = await self.wait_result(req, 2.0)
        if result and result["body"][1] == 1:
            print(f"VELOCITY id={req} accepted")
            if duration_ms == 0:
                self.keep_ids.append(req)
            return req, result
        print(f"VELOCITY id={req} immediate result={result}")
        return req, result

    async def wait_terminal(self, req, timeout=8.0):
        result = await self.wait_result(req, timeout)
        print(f"Terminal id={req}: {result}")
        if req in self.keep_ids:
            self.keep_ids.remove(req)
        return result

    async def query(self, mask):
        req = await self.write(CMD_QUERY, mask=mask, body=bytes([2]))
        await asyncio.sleep(0.2)
        return req

    async def run(self):
        print(f"Connecting {self.address}...")
        async with BleakClient(self.address, timeout=15.0) as client:
            self.client = client
            print("MTU:", client.mtu_size)
            await client.start_notify(NUS_TX, self.on_notify)
            await self.open_session()
            beat = asyncio.create_task(self.heartbeat())
            try:
                await asyncio.sleep(0.5)
                print("\n--- Initial zero/position ---")
                await self.query(1)
                await self.query(4)
                await asyncio.sleep(0.3)

                print("\n--- Timed velocity yaw +10 RPM 800 ms ---")
                req, _ = await self.velocity(1, [10], 800)
                await self.wait_terminal(req, 5.0)
                await asyncio.sleep(0.5)

                print("\n--- Timed velocity roll -10 RPM 800 ms ---")
                req, _ = await self.velocity(4, [-10], 800)
                await self.wait_terminal(req, 5.0)
                await asyncio.sleep(0.5)

                print("\n--- Continuous velocity yaw +5 RPM, keepalive, then STOP ---")
                req, _ = await self.velocity(1, [5], 0)
                await asyncio.sleep(1.5)
                await self.stop(1)
                await self.wait_terminal(req, 3.0)
                await asyncio.sleep(0.5)

                print("\n--- Continuous velocity roll -5 RPM, keepalive, then STOP ALL ---")
                req, _ = await self.velocity(4, [-5], 0)
                await asyncio.sleep(1.5)
                await self.stop(7)
                await self.wait_terminal(req, 3.0)
                await asyncio.sleep(0.5)

                print("\n--- Busy conflict: yaw moving, second yaw command must REJECT/BUSY ---")
                first, _ = await self.velocity(1, [5], 1500)
                await asyncio.sleep(0.2)
                second, result = await self.velocity(1, [8], 500)
                if result and result["body"][1] == 3 and result["body"][2] == 6:
                    print("BUSY conflict correctly rejected")
                else:
                    print("UNEXPECTED busy result:", result)
                    self.errors.append(f"Busy not rejected: {result}")
                await self.wait_terminal(first, 5.0)
                await asyncio.sleep(0.5)

                print("\n--- Final state ---")
                await self.query(1)
                await self.query(4)
                await asyncio.sleep(0.3)
            finally:
                self.running = False
                beat.cancel()
                try:
                    await beat
                except asyncio.CancelledError:
                    pass
                await self.stop(7)
                await self.close_session()
                await client.stop_notify(NUS_TX)
            print("Disconnected")
            print("\n=== ERRORS/ABNORMAL ===")
            for e in self.errors:
                print(e)
            print(f"Total abnormal results: {len(self.errors)}")


async def find_device():
    devices = await BleakScanner.discover(timeout=5.0)
    for d in devices:
        if d.name == "OD-PTZ":
            return d.address
    return None


async def main():
    address = sys.argv[1] if len(sys.argv) > 1 else await find_device()
    if not address:
        print("OD-PTZ not found")
        return
    probe = Probe(address)
    try:
        await probe.run()
    except Exception as exc:
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    asyncio.run(main())
