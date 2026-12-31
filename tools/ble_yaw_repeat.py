"""重复 yaw 定位与三轴联动，统计终态与到位误差。"""
import asyncio
import sys
import time

sys.path.insert(0, "tools")
from ble_three_axis_probe import Probe, SerialWatch, CMD_MOVE, CMD_HEARTBEAT, CMD_SESSION, CMD_STOP, PHASE_NAMES, REASON_NAMES
from bleak import BleakClient


async def move_and_wait(probe, mask, payload, duration_ms, label):
    before = probe.d1_axes()
    req = await probe.write(CMD_MOVE, mask=mask, body=payload)
    t0 = time.monotonic()
    first = await probe.wait_phase(req, 3.0)
    if first is None:
        print(f"{label}: NO RESPONSE")
        return False, 0, None
    if first["body"][1] != 1:
        print(f"{label}: {PHASE_NAMES.get(first['body'][1])}/{REASON_NAMES.get(first['body'][2])}")
        return False, 0, first
    term = await probe.wait_phase(req, (duration_ms + 8000) / 1000.0, terminal_only=True)
    dt = time.monotonic() - t0
    if term is None:
        print(f"{label}: NO TERMINAL after {dt:.2f}s")
        return False, dt, None
    phase = PHASE_NAMES.get(term["body"][1], term["body"][1])
    reason = REASON_NAMES.get(term["body"][2], term["body"][2])
    await asyncio.sleep(0.5)
    after = probe.d1_axes()
    errs = []
    for ax in ("yaw", "pitch", "roll"):
        if ax in before and ax in after:
            errs.append(f"{ax} Δ={(after[ax][0]-before[ax][0])/100:+.2f}°")
    print(f"{label}: {phase}/{reason} after {dt:.2f}s | " + " | ".join(errs))
    return phase == "DONE", dt, term


async def main():
    addr = sys.argv[1]
    watch = SerialWatch("COM11")
    watch.start()
    probe = Probe(addr)
    probe.serial = watch
    async with BleakClient(addr, timeout=15.0) as client:
        probe.client = client
        await client.start_notify("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", probe.on_notify)
        req = await probe.write(CMD_SESSION, body=bytes([1, 3]))
        res = await probe.wait_phase(req, 3.0)
        probe.sid = res["sid"]
        beat = asyncio.create_task(probe.heartbeat())
        try:
            await asyncio.sleep(0.5)
            print("start D1:", probe.d1_axes())
            results = []
            print("\n--- yaw rel +/-5° x 8 ---")
            for i in range(8):
                delta = 500 if i % 2 == 0 else -500
                payload = bytes([1, 1]) + (1200).to_bytes(4, "little") + delta.to_bytes(4, "little", signed=True)
                ok, dt, _ = await move_and_wait(probe, 1, payload, 1200, f"yaw {i} rel {delta/100:+.0f}°")
                results.append(("yaw", ok, dt))
            print("\n--- 3-axis rel ±500 cdeg x 3 cycles ---")
            for i in range(3):
                for sign in (1, -1):
                    body = bytes([1, 1]) + (1500).to_bytes(4, "little")
                    for _ in range(3):
                        body += (sign * 500).to_bytes(4, "little", signed=True)
                    ok, dt, _ = await move_and_wait(probe, 7, body, 1500, f"3axis {i} {'+' if sign>0 else '-'}5°")
                    results.append(("3axis", ok, dt))
            print("\n--- concurrent yaw+roll+pitch (3 independent groups) ---")
            for i in range(2):
                r1 = await probe.write(CMD_MOVE, mask=1, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (500).to_bytes(4, "little", signed=True))
                r2 = await probe.write(CMD_MOVE, mask=2, body=bytes([1, 1]) + (1800).to_bytes(4, "little") + (1000).to_bytes(4, "little", signed=True))
                r3 = await probe.write(CMD_MOVE, mask=4, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (500).to_bytes(4, "little", signed=True))
                for rid, name, d in ((r1, "yaw+5", 1200), (r2, "pitch+10", 1800), (r3, "roll+5", 1200)):
                    await probe.wait_phase(rid, 3.0)
                    term = await probe.wait_phase(rid, (d + 8000) / 1000.0, terminal_only=True)
                    if term:
                        print(f"  concurrent {i} {name}: {PHASE_NAMES.get(term['body'][1])}/{REASON_NAMES.get(term['body'][2])}")
                    else:
                        print(f"  concurrent {i} {name}: NO TERMINAL")
                await asyncio.sleep(0.8)
                print("  D1:", probe.d1_axes())
                # 回到起点：反向各 -5/-10/-5
                r1 = await probe.write(CMD_MOVE, mask=1, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (-500).to_bytes(4, "little", signed=True))
                r2 = await probe.write(CMD_MOVE, mask=2, body=bytes([1, 1]) + (1800).to_bytes(4, "little") + (-1000).to_bytes(4, "little", signed=True))
                r3 = await probe.write(CMD_MOVE, mask=4, body=bytes([1, 1]) + (1200).to_bytes(4, "little") + (-500).to_bytes(4, "little", signed=True))
                for rid in (r1, r2, r3):
                    await probe.wait_phase(rid, 3.0)
                    await probe.wait_phase(rid, 11.0, terminal_only=True)
                await asyncio.sleep(0.8)
            print("\n--- SUMMARY ---")
            for kind in ("yaw", "3axis"):
                rs = [r for r in results if r[0] == kind]
                print(f"{kind}: {sum(1 for r in rs if r[1])}/{len(rs)} DONE, max time {max((r[2] for r in rs), default=0):.2f}s")
            fails = [r for r in results if not r[1]]
            print("failed:", fails)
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
            watch.stop_watch()


if __name__ == "__main__":
    asyncio.run(main())
