#!/usr/bin/env python3
"""Push a firmware image to a Fugu device over BLE (no WiFi).

Mirrors the trigger/poll structure of ota.py, but the host *pushes* the image over the BLE NUS link
instead of the device pulling it over HTTP. The device must run a WITH_BLE build with the `ble`
service enabled.

The link is either a direct bleak connection (default) or — with `--ble-proxy HOST` — an ESPHome
`bluetooth_proxy` (active connections), which lets you OTA a device that's only in range of the
proxy, not the host. The proxy path talks the ESPHome native API (plaintext, no noise PSK) and
reuses the same NUS RX/TX + OTA FW characteristics over the proxied GATT connection.

Protocol (device side in src/etc/ota_ble.cpp):
  host -> RX  : "ota-ble begin <size> <sha256hex>\n" arm + erase passive partition
  dev  -> TX  : "OTAB READY ..."                    erased, ready to receive
  dev  -> TX  : "OTAB CRED <G>"                      may stream up to cumulative byte offset G
  host -> FW  : raw firmware bytes (write-no-response), throttled to the credit window
  dev  -> TX  : "OTAB PROG <w>/<size>" ...           progress
  host -> RX  : "ota-ble end\n"                       finalize
  dev  -> TX  : "OTAB OK rebooting" | "OTAB FAIL <reason>"

Usage:
    python -m etc.ota_ble [-f|--force] [build/fugu-firmware.bin] [device-name-or-address]
    python -m etc.ota_ble -n fry build/fugu-firmware.bin                   # name as a flag
    python -m etc.ota_ble --ble-proxy 192.168.1.231 --name fry            # via ESPHome proxy (by name)
    python -m etc.ota_ble --ble-proxy 192.168.1.231 --address AA:BB:..    # via ESPHome proxy (by MAC)

Skips the push if the device already reports the image's version (probed via `uptime` over the
BLE console); pass --force to push regardless. Asks before pushing across a gate-driver change
(image vs. a read-only `pwm-freq` probe; --allow-driver-change to skip). Requires: pip install bleak (and aioesphomeapi for
--ble-proxy).
"""
import argparse
import asyncio
import hashlib

# The link/protocol module ships with the device-side receiver.
import os as _os, sys as _sys
_HERE = _os.path.dirname(_os.path.abspath(__file__))
for _cand in (_os.environ.get("ESP_OTA_BLE_HOST", ""),
              _os.path.join(_HERE, "..", "..", "esp-ota-ble", "host"),
              _os.path.join(_HERE, "..", "managed_components", "esp-ota-ble", "host"),
              _os.path.expanduser("~/dev/pv/esp-ota-ble/host"),
              _HERE):
    if all(_os.path.isfile(_os.path.join(_cand, name))
           for name in ("esp_ota_ble.py", "esp_ota_ble_transport.py")):
        _sys.path.insert(0, _cand)
        break
import esp_ota_ble as O
import esp_ota_ble_transport as T
_sys.path.append(_HERE)
from ota_common import (archive_elf, build_gate_driver, build_is_plant_sim, confirm, device_driver_label,
                        gate_driver_verdict, is_current, parse_device_gate_driver,
                        parse_device_version, read_local_app_desc, require_elf_archive,
                        snapshot_image, store_image)
import os
import re
import sys

require_elf_archive()  # vendored submodule (etc/idf-devtools); fail before any push

NUS_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # write: console commands
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notify: status/log mirror
FW_UUID = "6e400004-b5a3-f393-e0a9-e50e24dcca9e"  # write-no-response: firmware bytes
ESPHOME_API_PORT = 6053

# Strings present only in a WITH_BLE build: the otab receiver + NUS console (both #ifdef WITH_BLE) and
# the NimBLE host (absent when CONFIG_BT_ENABLED is off). Flashing an image missing all of these over
# BLE would disable the very console/OTA path we're using — so we warn before doing it.
#
# ANY of them, not all: they are alternatives, and a build that carries one carries BLE. The node's
# marker set is read with mode="all" because its two markers are both required. That difference is
# why O.image_keeps_the_push_path() takes the quantifier as an argument instead of picking one.
BLE_SIGNATURES = (b"OTAB CRED", b"OTAB READY", b"(NUS console)", b"BLE_HS")

# Seconds a freshly booted image stays PENDING_VERIFY before the firmware confirms it. Until then
# esp_ota_begin refuses with ESP_ERR_OTA_ROLLBACK_INVALID_STATE. Mirrors OTA_VALIDATE_UPTIME_MS in
# the firmware (src/main.cpp); only used to bound how long a push waits for the window to pass.
OTA_CONFIRM_S = 20.0


def image_has_ble(data):
    """Heuristic: does this firmware image look like a BLE-enabled (WITH_BLE) build?"""
    return O.image_keeps_the_push_path(data, BLE_SIGNATURES, mode="any")


def progress_bar(done, total, label, width=30):
    frac = done / total if total else 0
    filled = int(frac * width)
    bar = "#" * filled + "-" * (width - filled)
    sys.stdout.write(f"\r  {label} [{bar}] {frac * 100:5.1f}% {done}/{total}")
    sys.stdout.flush()
    if done >= total:
        sys.stdout.write("\n")
        sys.stdout.flush()


class BleakLink:
    """Direct GATT link using shared transport sizing and flow control."""

    def __init__(self, name_or_addr, options=None):
        self.target = name_or_addr
        self.mtu = 23
        self._cb = None
        self._link = T.DirectLink(RX_UUID, TX_UUID, FW_UUID, options=options)
        self.disconnected = self._link.disconnected
        self._link._feed = lambda payload: self._cb(bytes(payload)) if self._cb else None

    def set_notify(self, cb):
        self._cb = cb

    @property
    def chunk(self):
        return self._link.chunk

    async def prepare_transfer(self):
        await self._link.prepare_transfer()

    # Scan bound, not scan duration -- see _find. Generous on purpose: a 15 s discover() once missed
    # fugu-flu outright where a 30 s one found it at RSSI -69, same room, board fine (2026-09-03).
    SCAN_TIMEOUT = 30.0
    # After an exact name match, keep listening this long before committing, purely so two boards
    # advertising the SAME name are still reported as ambiguous rather than silently picking one.
    SCAN_SETTLE = 0.5

    @staticmethod
    async def _find(name_or_addr, timeout=None, *, scanner_cls=None, adapter=None):
        from bleak import BleakScanner
        BleakScanner = scanner_cls or BleakScanner
        scan_args = {"adapter": adapter} if adapter else {}
        timeout = BleakLink.SCAN_TIMEOUT if timeout is None else timeout
        if name_or_addr and re.fullmatch(r"[0-9A-Fa-f:\-]{11,}", name_or_addr):
            return await BleakScanner.find_device_by_address(name_or_addr, timeout=timeout, **scan_args)

        # Collect sightings live and STOP EARLY once the name we want has appeared. discover() cannot
        # do that -- it always sleeps out its whole timeout -- and that was pure waiting: measured
        # 2026-09-08, fugu-flu is first seen 0.31/0.36/0.94 s into a scan, so a 15 s discover() spent
        # ~14 s of every push on nothing. Matching still happens locally against BOTH names, because
        # CoreBluetooth frequently omits the advertised local_name and sets only the cached d.name,
        # which is why bleak's own find_device_by_name misses devices discover() plainly sees.
        names = lambda d, ad: [n for n in ((d.name or ""), (ad.local_name or "")) if n]
        seen, exact = {}, asyncio.Event()

        def on_seen(d, ad):
            seen[d.address] = (d, ad)
            if name_or_addr and name_or_addr in names(d, ad):
                exact.set()

        scanner = BleakScanner(detection_callback=on_seen, **scan_args)
        await scanner.start()
        try:
            if name_or_addr:
                await asyncio.wait_for(exact.wait(), timeout=timeout)
                await asyncio.sleep(BleakLink.SCAN_SETTLE)
            else:
                # No name to wait for: nothing can end this scan early, and the ambiguity checks
                # below are the whole point of it, so it has to run to completion.
                await asyncio.sleep(timeout)
        except asyncio.TimeoutError:
            pass  # nothing matched exactly; fall through to the substring/ambiguity paths
        finally:
            await scanner.stop()

        items = list(seen.values())
        if name_or_addr:
            hits = [d for d, ad in items if name_or_addr in names(d, ad)]  # prefer exact
            if not hits:
                hits = [d for d, ad in items if any(name_or_addr in n for n in names(d, ad))]
            if len(hits) > 1:
                lst = ", ".join(f"{d.name} [{d.address}]" for d in hits)
                raise RuntimeError(f"{name_or_addr!r} matches several devices — be more specific: {lst}")
            return hits[0] if hits else None
        # No name given: restrict to fugu peripherals (firmware always advertises a `fugu-` name) so we
        # don't grab some other NUS device. Refuse to guess when several are in range — one may be a live
        # converter — and make the user disambiguate with a name/address.
        fugu = [d for d, ad in items
                if NUS_SVC in (s.lower() for s in (ad.service_uuids or []))
                and (d.name or ad.local_name or "").startswith("fugu-")]
        if len(fugu) > 1:
            lst = ", ".join(f"{d.name} [{d.address}]" for d in fugu)
            raise RuntimeError(f"multiple fugu devices in range — pass a name to pick one: {lst}")
        return fugu[0] if fugu else None

    async def open(self):
        dev = await self._link.scan(self._find, self.target)
        if not dev:
            raise RuntimeError("no fugu BLE device found (advertising? ble service enabled?)")
        self.target = dev.address
        print(f"connecting to {dev.name or dev.address} ...")
        await self._link.open(dev)
        self.mtu = self._link.mtu

    async def write_cmd(self, data):
        await self._link.write_cmd(data)

    async def write_fw(self, data):
        await self._link.write_fw(data)

    async def release(self):
        await self._link.release()

    async def verify(self, image=None, before=None, total_timeout=60.0):
        if image is None or not before or not before.get("run") or not O.image_id(image):
            raise O.OtaBleError("exact boot verification needs the image and previous slot")
        await self.release()
        deadline = asyncio.get_running_loop().time() + total_timeout
        while asyncio.get_running_loop().time() < deadline:
            try:
                await self.open()
                info = await O.query_info(O.adapt_link(self), cmd_prefix="ota-ble ")
                if (info and info.get("base") == O.image_id(image) and info.get("run")
                        and info["run"] != before["run"]):
                    return True
            except Exception as exc:
                print("  verification retry:", exc)
            finally:
                await self.release()
            await asyncio.sleep(.3)
        return False

    async def aclose(self):
        await self.release()


class ProxyLink:
    """NUS + OTA FW link reached through an ESPHome `bluetooth_proxy` (active connections).

    Talks the ESPHome native API (aioesphomeapi, plaintext) to a proxy at <host:port>, opens an
    active GATT connection to the target peripheral by MAC (`address`) or by scanning the proxy's
    advertisements for `name`/NUS, and exposes the same write_cmd/write_fw/notify surface as
    BleakLink over the proxied connection.
    """

    def __init__(self, host, port, password, address, name, address_type=0):
        self.host = host
        self.port = port
        self.password = password or ""
        self.address = address
        self.name = name
        self.address_type = address_type
        self.mtu = 23
        self.disconnected = asyncio.Event()
        self._api = None
        self._addr = None
        self._cb = None
        self._stop_notify = None
        self._closing = False
        self._rx = self._tx = self._fw = None

    def set_notify(self, cb):
        self._cb = cb

    @staticmethod
    def _mac_to_int(mac):
        return int(str(mac).replace(":", "").replace("-", ""), 16)

    @staticmethod
    def _parse_adv(data):
        """Parse BLE AD structures → (local_name, [128-bit-uuid-str, …]).

        Modern ESPHome proxies forward raw advertisement bytes; pull out the local name (AD types
        0x08/0x09) and the 128-bit service-UUID lists (0x06/0x07) so name/NUS matching still works.
        """
        name, uuids = "", []
        i, n = 0, len(data)
        while i + 1 < n:
            ln = data[i]
            if ln == 0 or i + 1 + ln > n:
                break
            typ, val = data[i + 1], data[i + 2:i + 1 + ln]
            if typ in (0x08, 0x09):
                name = val.decode("utf-8", "replace")
            elif typ in (0x06, 0x07):
                for off in range(0, len(val) - 15, 16):
                    h = val[off:off + 16][::-1].hex()
                    uuids.append(f"{h[:8]}-{h[8:12]}-{h[12:16]}-{h[16:20]}-{h[20:]}")
            i += 1 + ln
        return name, uuids

    async def _scan(self, timeout=15.0):
        """Scan the proxy's raw advertisements; return (address, address_type, name)."""
        want = (self.name or "").lower()
        fut = asyncio.get_running_loop().create_future()

        def on_raw(resp):
            if fut.done():
                return
            for a in resp.advertisements:
                name, uuids = self._parse_adv(bytes(a.data))
                ok = (want in name.lower()) if want else (NUS_SVC in uuids)
                if ok:
                    fut.set_result((a.address, a.address_type, name))
                    return

        unsub = self._api.subscribe_bluetooth_le_raw_advertisements(on_raw)
        try:
            return await asyncio.wait_for(fut, timeout)
        finally:
            unsub()

    async def open(self):
        from aioesphomeapi import APIClient, BluetoothProxyFeature
        self._api = APIClient(self.host, self.port, self.password or None)
        await self._api.connect(login=True)
        info = await self._api.device_info()
        flags = info.bluetooth_proxy_feature_flags_compat(self._api.api_version)
        if not flags & BluetoothProxyFeature.ACTIVE_CONNECTIONS:
            raise RuntimeError(
                f"{self.host} is a passive bluetooth_proxy — needs `bluetooth_proxy: active: true`")
        if self.address:
            self._addr, addr_type = self._mac_to_int(self.address), self.address_type
        else:
            self._addr, addr_type, dev_name = await self._scan()
            print(f"  proxy {self.host} saw {dev_name}")
        await self._bringup(flags, addr_type)

    async def _bringup(self, flags, addr_type):
        # bluetooth_device_connect resolves on the first connection response (success OR failure),
        # so capture the outcome+MTU via the state callback and re-raise a failure ourselves.
        state = asyncio.get_running_loop().create_future()

        def on_state(connected, mtu, error):
            self.mtu = mtu or self.mtu
            if not state.done():
                if connected:
                    state.set_result(True)
                else:
                    state.set_exception(RuntimeError(f"BLE connect rejected (gatt error {error})"))
            elif not connected and not self._closing:
                self.disconnected.set()

        await self._api.bluetooth_device_connect(
            self._addr, on_state, timeout=20, feature_flags=flags,
            has_cache=False, address_type=addr_type)
        await state

        svcs = await self._api.bluetooth_gatt_get_services(self._addr)
        for s in svcs.services:
            for c in s.characteristics:
                u = c.uuid.lower()
                if u == RX_UUID:
                    self._rx = c.handle
                elif u == TX_UUID:
                    self._tx = c.handle
                elif u == FW_UUID:
                    self._fw = c.handle
        if None in (self._rx, self._tx, self._fw):
            raise RuntimeError("peripheral missing NUS RX/TX or OTA FW characteristic")
        self._stop_notify, _ = await self._api.bluetooth_gatt_start_notify(
            self._addr, self._tx, lambda h, d: self._cb(bytes(d)))

    async def write_cmd(self, data):
        await self._api.bluetooth_gatt_write(self._addr, self._rx, data, True)

    async def write_fw(self, data):
        await self._api.bluetooth_gatt_write(self._addr, self._fw, data, False)

    async def release(self):
        # Drop the peripheral GATT link (it's about to reboot) but keep the API up for verify().
        self._closing = True
        for coro in (self._stop_notify() if self._stop_notify else None,
                     self._api.bluetooth_device_disconnect(self._addr)
                     if (self._api and self._addr is not None) else None):
            if coro is None:
                continue
            try:
                await coro
            except Exception:
                pass
        self._stop_notify = None

    async def verify(self):
        if not self._api:
            return False
        self._closing = True
        try:
            await self._scan(timeout=40)
            return True
        except Exception:
            return False

    async def aclose(self):
        self._closing = True
        if self._api:
            try:
                await self._api.disconnect()
            except Exception:
                pass
            self._api = None


async def probe_gate_driver(ml, rx_lines, timeout=3.0):
    """Running gate driver via a no-arg (read-only) `pwm-freq`: 'mcpwm', 'other' or None."""
    rx_lines.clear()
    await ml.write_cmd("pwm-freq")
    deadline = asyncio.get_event_loop().time() + timeout
    while asyncio.get_event_loop().time() < deadline:
        for i, l in enumerate(rx_lines):
            ok, err = "OK: pwm-freq" in l, "ERR: pwm-freq" in l
            if ok or err:
                return parse_device_gate_driver(rx_lines[:i], ok, err)
        await asyncio.sleep(0.05)
    return None


async def push(bin_path, link, force=False, assume_yes=False, xform="auto", base_dirs=(), archive_as=None,
               allow_driver_change=False):
    data = open(bin_path, "rb").read()
    sha = hashlib.sha256(data).hexdigest()
    local_ver = (read_local_app_desc(bin_path) or {}).get("version")
    snap = snapshot_image(bin_path, indent="  ") if archive_as else None
    if snap and snap.bin_sha256 != sha:
        print("  WARN: the image changed while it was read; this push will not be archived")
        snap = None
    if snap:
        store_image(snap, indent="  ")  # before anything is sent
    print(f"image {bin_path}: {len(data)} bytes, sha256={sha}, version={local_ver}")

    # Pushing a non-BLE image over BLE bricks the BLE console/OTA on the device (serial or WiFi to
    # recover) — confirm before doing something self-defeating.
    if not image_has_ble(data):
        print("⚠️  this image looks like a build WITHOUT BLE (no NUS console / otab receiver found).")
        print("    Flashing it over BLE will disable the BLE console and BLE-OTA on the device —")
        print("    you'd then need serial or WiFi to recover it.")
        if not confirm("    Continue anyway? [y/N] ",
                       "    non-interactive; aborting (pass -y/--yes to override).",
                       accept=assume_yes and "    -y/--yes given, proceeding anyway.",
                       aborted="    aborted."):
            return False

    sim = build_is_plant_sim(bin_path)
    if sim is not False:
        print("⛔  PLANT-SIMULATION image (CONFIG_FUGU_WITH_VCONV=y): a real converter makes 0 W" if sim else
              "⚠️  cannot tell whether this is a plant-simulation image (no config/sdkconfig.json in the image directory)")
        if not confirm("    Continue anyway? [y/N] ",
                       "    non-interactive; aborting (pass -y/--yes to override).",
                       accept=assume_yes and "    -y/--yes given, proceeding anyway.",
                       aborted="    aborted."):
            return False

    # THE PROTOCOL NOW COMES FROM THE SHARED MODULE in the esp-ota-ble repo -
    # the same repo as the device-side receiver this is talking to. What is
    # left here is fugu's own: the BLE-image guard above, the version probe
    # below, and the two transports, one of which is an ESPHome bluetooth
    # proxy that the module deliberately does not know about.
    #
    # adapt_link() bridges this file's transport shape (set_notify with raw
    # payloads) to the module's, so ProxyLink keeps working untouched.
    ml = O.adapt_link(link)

    rx_lines = []

    def line(text):
        rx_lines.append(text)
        print("  <", text)

    ml.set_line_handler(line)

    try:
        await link.open()
    except Exception as e:
        print(f"link setup failed: {e}")
        await link.aclose()
        return False

    print(f"connected, mtu={ml.mtu}, chunk={ml.chunk}")

    try:
        await ml.write_cmd("ping")

        # Skip the push if the device already runs this exact version. Under --force the answer
        # cannot change what we do, so do not spend a round trip asking.
        if not force:
            rx_lines.clear()
            await ml.write_cmd("uptime")
            # Wait for the ANSWER, not for a fixed delay. This used to be a flat 2 s sleep, which
            # is most of a second-and-a-half more than the reply actually takes and was paid on
            # every push.
            dev_ver = None
            deadline = asyncio.get_event_loop().time() + 3.0
            while asyncio.get_event_loop().time() < deadline:
                dev_ver = parse_device_version(rx_lines)
                if dev_ver:
                    break
                await asyncio.sleep(0.05)
            print(f"  device version: {dev_ver or '?'}")
            if is_current(local_ver, dev_ver):
                print(f"  \u2611\ufe0f skip: already at {local_ver} (use --force to push anyway)")
                return True

        # A wrong gate driver switches the half-bridge with the wrong timing and dead-time model.
        img_drv = build_gate_driver(bin_path)
        dev_drv = await probe_gate_driver(ml, rx_lines)
        verdict = gate_driver_verdict(img_drv, dev_drv)
        if verdict != "ok":
            print(f"⚠️  gate driver {verdict.upper()}: image {img_drv or 'unknown'}, "
                  f"device {device_driver_label(dev_drv)} (Kconfig FUGU_GATE_DRIVER)")
            # off the event loop: the link stays serviced while the prompt waits
            if not await asyncio.to_thread(
                    confirm, "    Continue anyway? [y/N] ",
                    "    non-interactive; aborting (pass --allow-driver-change to override).",
                    accept=allow_driver_change and "    --allow-driver-change given, proceeding anyway.",
                    aborted="    aborted."):
                return False

        # Ask what the device is running before deciding what to send it. A
        # delta needs the exact base image; tamp needs only that the receiver
        # was built with it. Both fall back to a full raw push rather than
        # failing, so a device on older firmware behaves exactly as before.
        rx_lines.clear()
        info = await O.query_info(ml, cmd_prefix="ota-ble ")
        if isinstance(link, BleakLink) and (not info or not info.get("base") or not info.get("run") or not O.image_id(data)):
            raise O.OtaBleError("image or running receiver identity is unverified")
        if xform != "raw":
            if info is None:
                # No answer is not the same fact as a refusal, even though both end in a raw push.
                print("  device did not answer the info probe; pushing raw")
            elif not info.get("xforms"):
                print("  receiver predates payload transforms; pushing raw")
            else:
                print(f"  device runs {info.get('run')}, offers {','.join(info['xforms'])}")

        wire_xform, payload = O.choose_payload(
            data, info, prefer=xform, base_dirs=base_dirs,
            on_note=lambda m: print(f"  {m}"))
        if wire_xform == "raw":
            out_size = None
        else:
            out_size = len(data)
            print(f"  {wire_xform}: {len(payload)} bytes on the wire "
                  f"({100.0 * len(payload) / len(data):.1f}% of the image)")

        ml.set_line_handler(line)
        # A freshly booted image is PENDING_VERIFY until the firmware confirms itself at 20 s
        # uptime, and esp_ota_begin refuses until then. Back-to-back pushes used to clear that
        # window by accident, because the host spent ~19 s scanning before every push; now that it
        # does not, waiting has to be deliberate. Retried only for THIS failure -- everything else
        # is a real refusal and must surface immediately.
        # Bounded by TIME, not by a retry count. Three tries 8 s apart looks like plenty and is
        # not: starting ~3 s after the device booted, the attempts land at 3 s, 11 s and 19 s of
        # uptime and the last one misses the 20 s gate by 0.6 s -- measured, and it fails the whole
        # push. The window is a fixed property of the device, so wait it out from wherever we
        # started rather than counting attempts.
        gate_deadline = asyncio.get_event_loop().time() + OTA_CONFIRM_S + 8.0
        while True:
            try:
                ok = await O.push_image(
                    ml, payload, cmd_prefix="ota-ble ",
                    xform=wire_xform, out_size=out_size,
                    on_line=line,
                    on_progress=lambda s, t: progress_bar(s, t, "upload"))
                break
            except O.OtaBleError as exc:
                if ("ROLLBACK_INVALID_STATE" not in str(exc)
                        or asyncio.get_event_loop().time() >= gate_deadline):
                    raise
                print("  device is still confirming its current image; retrying in 4 s")
                await asyncio.sleep(4)
        if ok:
            print("\ndevice accepted the image and is rebooting; waiting for it to advertise again")
            verified = (await link.verify(image=data, before=info) if isinstance(link, BleakLink)
                        else await link.verify())
            if verified:
                print("  exact image verified on the new slot" if isinstance(link, BleakLink)
                      else "  device is advertising again (proxy verification)")
                O.cache_image(data)
                if snap:
                    archive_elf(archive_as, "ota", local_ver, indent="  ", snap=snap)
                    snap.close()
            else:
                # FAIL, do not just warn. Before the module conversion this
                # returned False here, and it must keep doing so: the shared
                # push_image() treats a link drop after `end` as success, which
                # is a guess - the receiver selects the boot slot AFTER the last
                # PROG - so re-advertising is the only evidence this tool has
                # that the device came back at all. Printing a warning and
                # returning success made that guess authoritative.
                print("  device did NOT come back within the wait - check it")
                return False
        return ok
    except O.OtaBleError as exc:
        print(f"\nOTA over BLE failed: {exc}")
        return False
    finally:
        await link.aclose()



def make_link(args):
    options = T.from_arguments(args)
    if args.ble_proxy:
        if options.backend not in ("auto", "bleak") or options != T.Options(backend=options.backend):
            raise ValueError("direct BLE tuning is unavailable through --ble-proxy")
        host, _, port = args.ble_proxy.partition(":")
        port = int(port) if port else ESPHOME_API_PORT
        target = args.address or f"name~{(args.name or 'fugu')!r}"
        print(f"OTA via ESPHome bluetooth_proxy {host}:{port} → BLE NUS ({target})")
        return ProxyLink(host, port, args.proxy_password, args.address, args.name or "fugu")
    return BleakLink(args.address or args.name, options=options)


def main():
    ap = argparse.ArgumentParser(description="Push firmware to a Fugu device over BLE")
    ap.add_argument("bin", nargs="?", default="build/fugu-firmware.bin",
                    help="firmware image (default build/fugu-firmware.bin)")
    ap.add_argument("name", nargs="?", default=None,
                    help="device name (or BLE address) filter (positional; or use -n/--name)")
    ap.add_argument("-n", "--name", dest="name_opt", metavar="NAME",
                    default=os.environ.get("BLE_NAME"),
                    help="device name (or BLE address) filter (default $BLE_NAME)")
    ap.add_argument("-f", "--force", action="store_true",
                    help="push even if the device already reports this version")
    ap.add_argument("-y", "--yes", action="store_true",
                    help="skip the confirmation prompts (non-BLE image, plant-sim image)")
    ap.add_argument("--allow-driver-change", action="store_true",
                    help="push even if the image's gate driver differs from the device's, or "
                         "either can't be determined")
    ap.add_argument("--ble-proxy", metavar="HOST[:PORT]",
                    help="reach the device through an ESPHome bluetooth_proxy at this host "
                         "(plaintext API, no noise); scans by name unless --address is given")
    ap.add_argument("--address", help="target BLE address/MAC (direct or via --ble-proxy)")
    ap.add_argument("--proxy-password", default=os.environ.get("ESPHOME_API_PASSWORD", ""),
                    help="ESPHome API password for --ble-proxy (default: $ESPHOME_API_PASSWORD)")
    ap.add_argument("--xform", choices=("auto", "raw", "tamp", "delta"), default="auto",
                    help="wire payload: 'delta' sends a patch against the image the device is "
                         "already running (~9%% of it), 'tamp' a compressed full image (~69%%), "
                         "'raw' the image itself. 'auto' (default) takes the smallest one the "
                         "device offers and the host can build, falling back to raw. 'delta' and "
                         "'tamp' named explicitly do NOT fall back.")
    ap.add_argument("--base-dir", action="append", default=[], metavar="DIR",
                    help="also look here for the image the device is running, to use as a delta "
                         "base (repeatable). Pushed images are remembered automatically; this is "
                         "for the first delta to a device, whose image is still in a build tree.")
    T.add_arguments(ap)
    args = ap.parse_args()
    args.name = args.name or args.name_opt  # positional takes precedence over -n/--name/$BLE_NAME

    if not os.path.exists(args.bin):
        print(f"no such file: {args.bin}"); return 1
    # The image being pushed usually sits beside the one the device is running.
    base_dirs = list(args.base_dir) + [os.path.dirname(os.path.abspath(args.bin))]
    try:
        link = make_link(args)
    except ValueError as exc:
        ap.error(str(exc))
    ok = asyncio.run(push(args.bin, link, force=args.force, assume_yes=args.yes,
                          xform=args.xform, base_dirs=base_dirs,
                          archive_as=(args.name or "").removeprefix("fugu-") or args.address or "ble",
                          allow_driver_change=args.allow_driver_change))
    print("OTA over BLE:", "✅ success (device rebooting)" if ok else "❌ failed")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
