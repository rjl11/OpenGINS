#!/usr/bin/env python3
"""Firmware update over the network (plans/ota-update.md).

Sends a UF2 built with OTA=on to the unit's POST /update, which writes it
into the partition not running and reboots into it, then waits for the unit
to come back and prints what runs. Python standard library only.

    python firmware/tools/ota_upload.py [host] [file.uf2]

host defaults to opengins.local, the file to firmware/build/app.uf2. The unit
must be on the station network (an update over its open access point is
refused) and have the partition table (BUILDING.md, "Flash").
"""

import argparse
import http.client
import json
import os
import sys
import time

CHUNK = 4096


def get_status(host, timeout=3.0):
    c = http.client.HTTPConnection(host, 80, timeout=timeout)
    try:
        c.request("GET", "/status.json")
        r = c.getresponse()
        if r.status != 200:
            raise OSError(f"/status.json: HTTP {r.status}")
        return json.loads(r.read())
    finally:
        c.close()


def describe(st):
    ota = st.get("ota") or {}
    return (f"firmware {st.get('fw', '?')} ({st.get('fw_date', '?')}), "
            f"partition {ota.get('partition', '?')}, up {st.get('uptime_s', '?')} s")


def upload(host, data):
    c = http.client.HTTPConnection(host, 80, timeout=30)
    c.putrequest("POST", "/update")
    c.putheader("Content-Type", "application/octet-stream")
    c.putheader("Content-Length", str(len(data)))
    c.endheaders()
    t0 = time.monotonic()
    sent = 0
    while sent < len(data):
        c.send(data[sent:sent + CHUNK])
        sent += min(CHUNK, len(data) - sent)
        dt = max(time.monotonic() - t0, 1e-3)
        print(f"\r  sent {sent // 1024} / {len(data) // 1024} KB  ({sent / dt / 1024:.0f} KB/s)",
              end="", flush=True)
    print()
    r = c.getresponse()
    body = r.read()
    c.close()
    if r.status != 200:
        raise OSError(f"HTTP {r.status}")
    return json.loads(body), time.monotonic() - t0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("host", nargs="?", default="opengins.local")
    ap.add_argument("uf2", nargs="?", default=os.path.join("firmware", "build", "app.uf2"))
    ap.add_argument("--wait", type=float, default=90.0, help="seconds to wait for the reboot")
    a = ap.parse_args()

    with open(a.uf2, "rb") as f:
        data = f.read()
    if len(data) == 0 or len(data) % 512:
        sys.exit(f"{a.uf2}: not a UF2 file")

    try:
        st = get_status(a.host)
    except OSError as e:
        sys.exit(f"{a.host}: no answer ({e})")
    ota = st.get("ota")
    print(f"{a.host}: {describe(st)}")
    if ota is None:
        sys.exit("this firmware has no network update (built with OTA=off, or older): use USB once")
    if not ota.get("ready"):
        sys.exit(f"update not possible now: {ota.get('why') or ota.get('error') or ota.get('state')}")
    old_uptime = st.get("uptime_s", 0)

    print(f"sending {a.uf2} ({len(data) // 1024} KB)")
    try:
        reply, dt = upload(a.host, data)
    except OSError as e:
        # A 400 at the start: the reason is in the status.
        try:
            why = (get_status(a.host).get("ota") or {}).get("error")
        except OSError:
            why = None
        sys.exit(f"upload failed: {why or e}")
    if not reply.get("ok"):
        sys.exit(f"update failed: {reply.get('error')}")
    print(f"written: {reply.get('written_kb')} KB into partition {reply.get('partition')} in {dt:.1f} s; "
          f"rebooting")

    t0 = time.monotonic()
    time.sleep(3)
    while time.monotonic() - t0 < a.wait:
        try:
            st = get_status(a.host, timeout=2)
        except (OSError, ValueError):
            time.sleep(1)
            continue
        up = st.get("uptime_s", 1e9)
        ota = st.get("ota") or {}
        # Back after the reboot, and past the trial: bought, or fallen back
        # to the previous image (which then reboots once more first).
        if (up < old_uptime or up < 60) and not ota.get("trial"):
            print(f"back: {describe(st)}")
            if ota.get("last"):
                print(f"  {ota['last']}")
            if ota.get("partition") != reply.get("partition"):
                sys.exit("the unit runs the previous image: the new one was rejected or fell back")
            return
        time.sleep(1)
    sys.exit(f"no answer from {a.host} within {a.wait:.0f} s; it may have moved to the access point")


if __name__ == "__main__":
    main()
