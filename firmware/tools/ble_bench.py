#!/usr/bin/env python3
"""Bluetooth LE throughput of the unit's Nordic UART Service (bt_nus.h).

Runs on a Linux host with BlueZ and bleak (Debian: bluez, python3-bleak) as the
central, in place of SW Maps. The unit must be on the pole platform, which
starts Bluetooth.

TX (unit -> host): subscribes to NUS TX for --secs and timestamps every
notification. Reports the average rate (bounded by how much NMEA the unit
has to send) and the peak rate inside bursts, where the 1 Hz GSA / GSV
pass-through is drained as fast as the link allows.

RX (unit <- host): writes zero bytes to NUS RX for --secs each, as write
with response (MTU - 3 bytes), long write (500 bytes, Prepare + Execute) and
write without response (MTU - 3). Zero bytes hold no RTCM preamble, so
nothing reaches the receiver. BlueZ accepts writes without response much
faster than the link carries them and queues them, so the host count means
little there: with --url the script reads the unit's own bt.rx_bytes and
bt.rx_overflow from status.json, which is the real throughput, and waits for
the queue to drain before the next test. status.json is refreshed once a
second, so unit_Bps is good to about 1 s over --secs; use 20 s or more for
a figure to quote.

  python3 ble_bench.py --url http://<unit address> [--secs 10]

Each result is one JSON line. The connection interval and the data length
are the central's choice: watch them with `sudo btmon` (LE Connection
Complete, LE Data Length Change).
"""
import argparse
import asyncio
import json
import time
import urllib.request

from bleak import BleakClient, BleakScanner

NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
BURST_GAP_S = 0.06  # notifications closer than this belong to one burst


def unit_bt(url):
    """The unit's bt object from status.json, or None."""
    if not url:
        return None
    try:
        with urllib.request.urlopen(url.rstrip("/") + "/status.json", timeout=3) as r:
            return json.load(r)["bt"]
    except Exception:
        return None


async def tx_test(c, secs):
    stamps = []
    await c.start_notify(NUS_TX, lambda _, data: stamps.append((time.monotonic(), len(data))))
    await asyncio.sleep(secs)
    await c.stop_notify(NUS_TX)
    if len(stamps) < 2:
        return {"notifications": len(stamps)}
    total = sum(n for _, n in stamps)
    dur = stamps[-1][0] - stamps[0][0]
    bursts, cur = [], [stamps[0]]
    for s in stamps[1:]:
        if s[0] - cur[-1][0] < BURST_GAP_S:
            cur.append(s)
        else:
            bursts.append(cur)
            cur = [s]
    bursts.append(cur)
    best = max(bursts, key=lambda b: sum(n for _, n in b))
    bt = best[-1][0] - best[0][0]
    after_first = sum(n for _, n in best[1:])  # bytes that arrived during bt
    gaps = sorted(b[0] - a[0] for a, b in zip(stamps, stamps[1:]))
    return {
        "notifications": len(stamps), "bytes": total, "secs": round(dur, 2),
        "avg_Bps": round(total / dur), "max_len": max(n for _, n in stamps),
        "burst_bytes": sum(n for _, n in best), "burst_notifs": len(best),
        "burst_secs": round(bt, 4), "burst_Bps": round(after_first / bt) if bt > 0 else None,
        "min_gap_ms": round(gaps[0] * 1e3, 2), "median_gap_ms": round(gaps[len(gaps) // 2] * 1e3, 2),
    }


async def wait_drained(url, quiet_s=1.5, limit_s=120):
    """Waits until the unit's rx_bytes stops growing (BlueZ queue empty)."""
    last, t0 = unit_bt(url), time.monotonic()
    while last and time.monotonic() - t0 < limit_s:
        await asyncio.sleep(quiet_s)
        now = unit_bt(url)
        if not now or now["rx_bytes"] == last["rx_bytes"]:
            return now
        last = now
    return last


async def rx_test(c, secs, chunk, response, url):
    before = unit_bt(url)
    buf = bytes(chunk)
    sent, t0 = 0, time.monotonic()
    while time.monotonic() - t0 < secs:
        try:
            await asyncio.wait_for(c.write_gatt_char(NUS_RX, buf, response=response), 5)
        except asyncio.TimeoutError:
            print(json.dumps({"warning": "write stalled over 5 s", "after_bytes": sent}), flush=True)
            break
        sent += chunk
    dt = time.monotonic() - t0
    r = {"mode": "with_response" if response else "without_response", "chunk": chunk,
         "host_sent": sent, "secs": round(dt, 2), "host_Bps": round(sent / dt)}
    if before:
        # Throughput over the test window only; then drain the rest.
        mid = unit_bt(url)
        after = await wait_drained(url)
        if mid and after:
            got = mid["rx_bytes"] - before["rx_bytes"]
            r.update(unit_rx=got, unit_Bps=round(got / dt),
                     unit_rx_total=after["rx_bytes"] - before["rx_bytes"],
                     unit_overflow=after["rx_overflow"] - before["rx_overflow"],
                     unit_long_writes=after["rx_long_writes"] - before["rx_long_writes"])
    return r


async def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--name", default="OpenGINS", help="advertised name prefix")
    ap.add_argument("--url", help="the unit's web address, for its own byte counters")
    ap.add_argument("--secs", type=float, default=10, help="length of each test")
    a = ap.parse_args()
    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: (d.name or "").startswith(a.name), timeout=15)
    if not dev:
        raise SystemExit(f"no device named {a.name}* found")
    async with BleakClient(dev) as c:
        try:
            await c._backend._acquire_mtu()  # BlueZ: learn the negotiated MTU
        except Exception:
            pass
        mtu = c.mtu_size
        print(json.dumps({"device": dev.address, "name": dev.name, "mtu": mtu}), flush=True)
        print(json.dumps({"test": "tx", **await tx_test(c, a.secs)}), flush=True)
        st = unit_bt(a.url)
        if st:
            keys = ("tx_bytes", "nmea_dropped", "pass_dropped", "late_dropped")
            print(json.dumps({"unit": {k: st[k] for k in keys if k in st}}), flush=True)
        payload = max(20, mtu - 3)
        for chunk, resp in ((payload, True), (500, True), (payload, False)):
            print(json.dumps({"test": "rx", **await rx_test(c, a.secs, chunk, resp, a.url)}), flush=True)


if __name__ == "__main__":
    asyncio.run(main())
