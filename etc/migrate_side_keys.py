#!/usr/bin/env python3
"""Migrate sensor.conf and limits.conf from role keys to HV/LV side keys, move the INA226
measurement keys (ina226_resistor, ina226_conv_time_us, ina226_ov) from board.conf to sensor.conf,
rename the board.conf backflow switch pins panel_en/panel_sd to bflow_en/bflow_sd, rename the
INA226 keys ina22x_* to ina226_* (board.conf alert/addr, sensor.conf resistor/conv_time_us/ov), and
rename board.conf adc_fake_freq, the vconv.conf keys and the converter.conf PV emulator keys pv_* to
pvemu_* (RENAMED_KEYS) with mode=pv to mode=pvemu, and move the wired-sync keys of converter.conf
(sync_role, sync_phase_deg/_ns -> wired_*) and all of bsync.conf into sync.conf (SYNC_KEYS).
setup_blockers() lists the keys a given image fails setup on (etc/ota_mqtt.py pre-flight).

Firmware from the sensor-hv-lv change on reads only side keys (src/converter/conv_side.h). A sensor.conf or
limits.conf that still has a role key (vin_ch, iout_factor, vin_max, ...) fails setup at boot, so
migrate every config BEFORE it meets the new firmware.

Mapping, by converter.conf topo (absent = buck, as the firmware reads it):
  buck:  vin_/iin_ -> hv_v_/hv_i_   vout_/iout_ -> lv_v_/lv_i_   vin_max -> hv_max  iout_max -> lv_i_max ...
  boost: vin_/iin_ -> lv_v_/lv_i_   vout_/iout_ -> hv_v_/hv_i_   vin_max -> lv_max  iout_max -> hv_i_max ...
Side current factors are positive HV->LV, so a boost's current *_factor changes sign. Every other
key (ntc_*, vin_min, iout_short, p_max, charger.conf vout_max, ...) is left alone. Firmware that reads
the INA226 keys from sensor.conf fails setup while board.conf still has one of them, unless
sensor.conf holds the same value (then it only warns); earlier firmware reads them only from
board.conf. Firmware that reads bflow_en/bflow_sd fails setup on a board.conf with panel_en/panel_sd
but not its replacement; with both it warns and uses the new key.

Offline, rewrite conf directories in place (comments, order and inline comments are kept; already
migrated files are left unchanged; a role key next to its own side key is refused; ina22x_* lines are
renamed in place first, so a board.conf ina22x_resistor moves to sensor.conf as ina226_resistor; moved
INA226 lines are appended to sensor.conf with their comments; panel_en/panel_sd lines are renamed in
place, or dropped when the new key already holds the same value; converter.conf sync_* lines and
bsync.conf move to sync.conf, bsync.conf is deleted):
  etc/migrate_side_keys.py dir config/lab/buck_bench [more dirs...] [--topo buck|boost] [--check]

Live board, still on the old firmware: capture the configs, then print the console commands:
  get-config converter.conf / get-config sensor.conf / get-config limits.conf / get-config board.conf
  / get-config bsync.conf / get-config sync.conf -> save to board.log
  etc/migrate_side_keys.py live board.log [--topo buck|boost] [--rollback]
Run the printed set-config/del-config lines over BLE or telnet, then OTA straight away: after role
key deletes the old firmware keeps its sensors only until the next reboot (no config suits both
firmwares there). The INA226 keys and panel_en/panel_sd get two steps: step 1, before the OTA, only
adds the sensor.conf INA226 copies, the bflow_* keys and sync.conf, which the old firmware ignores; step 2,
once the board runs the new image and bootinfo shows it VALID, deletes the board.conf INA226 keys,
panel_*, converter.conf sync_* and the bsync.conf keys. Between the steps either firmware boots. An INA226 key whose sensor.conf value differs
from board.conf is flagged (the new firmware would fail setup); step 1 overwrites it with the
board.conf value, the one the old firmware uses. --rollback prints the inverse sequence for the
same capture.
"""
import argparse
import re
import sys
from pathlib import Path

ROLE_CHANNELS = ("vin", "vout", "iin", "iout")
SENSOR_SUFFIXES = ("adc", "ch", "rh", "rl", "factor", "midpoint", "filt_len", "gain", "offset")  # conv_side.h SensorKeySuffixes
LIMIT_KEYS = ("vin_max", "vout_max", "iin_max", "iout_max")
MOVED_KEYS = ("ina226_resistor", "ina226_conv_time_us", "ina226_ov")  # board.conf -> sensor.conf
# old -> new, per file. panel_*: src/pwm/backflow.h. ina22x_* -> ina226_*: the part number used
# everywhere else (ADC_INA226, sensor.conf adc=ina226); src/adc/ina226.h, sensor_setup.cpp
INA_KEYS = {"ina22x_alert": "ina226_alert", "ina22x_addr": "ina226_addr",
            "ina22x_resistor": "ina226_resistor", "ina22x_conv_time_us": "ina226_conv_time_us",
            "ina22x_ov": "ina226_ov"}
RENAMED_KEYS = {
    "board.conf": {"panel_en": "bflow_en", "panel_sd": "bflow_sd", "adc_fake_freq": "adc_freq", **INA_KEYS},
    "sensor.conf": dict(INA_KEYS),
    # read only by CONFIG_FUGU_WITH_VCONV builds (src/adc/sensor_setup.cpp)
    "vconv.conf": {"bf_model": "bflow_model", "bf_stuck": "bflow_stuck", "isc": "pv_isc", "voc": "pv_voc",
                   "c_in": "plant_c_in", "c_out": "plant_c_out"},
    "converter.conf": {f"pv_{k}": f"pvemu_{k}" for k in ("isc", "voc", "k", "slew", "shade", "iout_span")},
}
# converter.conf mode values: old -> new (src/control/mppt.cpp)
RENAMED_MODES = {"pv": "pvemu"}

# src/converter/buck.h: moved to sync.conf, {file: {old: new}}; every bsync.conf key keeps its name
SYNC_KEYS = {"converter.conf": {"sync_role": "wired_role", "sync_phase_deg": "wired_phase_deg",
                                "sync_phase_ns": "wired_phase_ns"}}


class MigrationError(Exception):
    pass


def side_of(input_role, boost):
    return "hv" if input_role != boost else "lv"


def side_key(file, key, boost):
    """Side key replacing role key `key` in `file`, or None if `key` is not a mapped role key."""
    if file == "sensor.conf":
        role, _, sfx = key.partition("_")
        if role in ROLE_CHANNELS and sfx in SENSOR_SUFFIXES:
            return f"{side_of(role[1] == 'i', boost)}_{role[0]}_{sfx}"
    elif file == "limits.conf" and key in LIMIT_KEYS:
        return side_of(key[1] == "i", boost) + ("_i_max" if key[0] == "i" else "_max")
    return None


def flips_sign(file, key, boost):
    return boost and file == "sensor.conf" and key in ("iin_factor", "iout_factor")


def negate(value):
    v = value.strip()
    float(v)  # ValueError on a non-number
    if v.startswith("-"):
        return v[1:]
    return "-" + (v[1:] if v.startswith("+") else v)


def topo_of(converter_kv, forced):
    """boost? from converter.conf's key/values (None = file absent) and an optional --topo."""
    topo = None if converter_kv is None else converter_kv.get("topo", "buck")
    if topo is None and forced is None:
        raise MigrationError("converter.conf not given: pass --topo buck|boost")
    if topo is not None and forced is not None and topo != forced:
        raise MigrationError(f"converter.conf topo={topo} contradicts --topo {forced}")
    topo = topo or forced
    if topo not in ("buck", "boost"):
        raise MigrationError(f"converter.conf: topo must be buck|boost, got '{topo}'")
    return topo == "boost"


def plan(file, kv, boost):
    """[(role_key, side_key, old_value, new_value)] for the role keys in `kv` (key -> value)."""
    out = []
    for key, val in kv.items():
        new = side_key(file, key, boost)
        if new is None:
            continue
        if new in kv:
            raise MigrationError(f"{file}: has both {key} and {new}; delete the one that is wrong, then rerun")
        try:
            nval = negate(val) if flips_sign(file, key, boost) else val
        except ValueError:
            raise MigrationError(f"{file}: {key}={val!r} is not a number, cannot flip its sign for topo=boost")
        out.append((key, new, val, nval))
    return out


# ---- offline: conf directories

LINE = re.compile(r"^(?P<pre>\s*(?:#\s*)?)(?P<key>[^\s=#]+)(?P<eq>\s*=\s*)(?P<val>[^#]*?)(?P<post>\s*(?:#.*)?)$")


def parse_conf(text):
    """key -> value as ConfFile reads it: '#' starts a comment, the last duplicate wins."""
    kv = {}
    for line in text.splitlines():
        code = line.split("#", 1)[0].strip()
        if "=" in code:
            k, v = code.split("=", 1)
            kv[k.strip()] = v.strip()
    return kv


def rewrite(file, text, boost):
    """(new text, plan) with every role key line renamed, commented-out lines included."""
    changes = plan(file, parse_conf(text), boost)
    out = []
    for line in text.splitlines(keepends=True):
        body = line.rstrip("\r\n")
        m = LINE.match(body)
        new = m and side_key(file, m["key"], boost)
        if new:
            val = m["val"]
            if flips_sign(file, m["key"], boost):
                try:
                    val = negate(val)
                except ValueError:
                    if not m["pre"].lstrip().startswith("#"):
                        raise  # plan() has already refused an active one
            line = m["pre"] + new + m["eq"] + val + m["post"] + line[len(body):]
        out.append(line)
    return "".join(out), changes


def same_value(a, b):
    """Equal as the firmware compares the INA226 keys (getFloat), e.g. 0.5e-3 == 0.0005."""
    try:
        return float(a) == float(b)
    except ValueError:
        return a == b


def moves(board_kv, sensor_kv):
    """[(key, board value, sensor value or None)] for the MOVED_KEYS in board.conf."""
    return [(k, board_kv[k], sensor_kv.get(k)) for k in MOVED_KEYS if k in board_kv]


def differ_msg(k, bv, sv):
    return f"board.conf {k}={bv} and sensor.conf {k}={sv} differ"


def move_lines(board_text, sensor_text):
    """(board text, sensor text, [(key, value)]) with the MOVED_KEYS lines, commented-out ones too,
    cut from board.conf and appended to sensor.conf unless sensor.conf already has the key."""
    active = parse_conf(sensor_text)
    changes = []
    for k, bv, sv in moves(parse_conf(board_text), active):
        if sv is not None and not same_value(bv, sv):
            raise MigrationError(differ_msg(k, bv, sv) + "; delete the wrong one, then rerun")
        changes.append((k, bv))
    listed = {m["key"] for m in map(LINE.match, sensor_text.splitlines()) if m}
    keep, moved, cut = [], [], False
    for line in board_text.splitlines(keepends=True):
        m = LINE.match(line.rstrip("\r\n"))
        if m and m["key"] in MOVED_KEYS:
            cut = True
            if m["key"] not in (listed if "#" in m["pre"] else active):
                moved.append(line if line.endswith("\n") else line + "\n")
        else:
            keep.append(line)
    if not cut:
        return board_text, sensor_text, changes
    if moved:
        sep = "" if not sensor_text or sensor_text.endswith("\n") else "\n"
        sensor_text += sep + ("\n" if sensor_text else "") + "# INA226\n" + "".join(moved)
    return "".join(keep), sensor_text, changes


def renames(file, kv):
    """[(old, new, value)] for the renamed keys of `file` in `kv`; new == old value is fine."""
    table = RENAMED_KEYS.get(file, {})
    out = []
    for old, new in table.items():
        if old not in kv:
            continue
        if new in kv and kv[new] != kv[old]:
            raise MigrationError(f"{file} {old}={kv[old]} and {new}={kv[new]} differ; "
                                 "delete the wrong one, then rerun")
        out.append((old, new, kv[old]))
    return out


def rename_lines(file, text):
    """(text, [(old, new, value)]) with the renamed lines of `file`, commented-out ones too, renamed
    in place; an active old line is dropped when the new key is already set."""
    table = RENAMED_KEYS.get(file, {})
    active = parse_conf(text)
    changes = renames(file, active)
    out = []
    for line in text.splitlines(keepends=True):
        body = line.rstrip("\r\n")
        m = LINE.match(body)
        new = m and table.get(m["key"])
        if new:
            if "#" not in m["pre"] and new in active:
                continue
            line = m["pre"] + new + m["eq"] + m["val"] + m["post"] + line[len(body):]
        out.append(line)
    return "".join(out), changes


def rename_mode_lines(text):
    """(text, [(old, new)]) with converter.conf mode values in RENAMED_MODES renamed, commented-out lines too."""
    out, changes = [], []
    for line in text.splitlines(keepends=True):
        body = line.rstrip("\r\n")
        m = LINE.match(body)
        new = m and m["key"] == "mode" and RENAMED_MODES.get(m["val"])
        if new:
            if "#" not in m["pre"]:
                changes.append((m["val"], new))
            line = m["pre"] + m["key"] + m["eq"] + new + m["post"] + line[len(body):]
        out.append(line)
    return "".join(out), changes


def sync_new(file, key):
    return key if file == "bsync.conf" else SYNC_KEYS.get(file, {}).get(key)


def sync_moves(files):
    """[(file, old, new, value)] for the keys `files` ({file: {key: value}}) has to move to sync.conf."""
    sync = files.get("sync.conf", {})
    out = []
    for file in ("converter.conf", "bsync.conf"):
        for k, v in files.get(file, {}).items():
            if (n := sync_new(file, k)) is None:
                continue
            if n in sync and sync[n] != v:
                raise MigrationError(f"{file} {k}={v} and sync.conf {n}={sync[n]} differ; "
                                     "delete the wrong one, then rerun")
            out.append((file, k, n, v))
    return out


def sync_merge(texts):
    """{file: text} -> ({file: new text, or None to delete it}, [(file, old, new, value)]): the sync keys
    of converter.conf, commented-out lines too, and all of bsync.conf (comments kept) renamed and
    appended to sync.conf; bsync.conf is deleted."""
    sync_text = texts.get("sync.conf") or ""
    changes = sync_moves({f: parse_conf(t) for f, t in texts.items() if t is not None})
    have = parse_conf(sync_text)
    listed = {m["key"] for m in map(LINE.match, sync_text.splitlines()) if m}
    out = {}
    for file, title in (("converter.conf", "# wired sync"), ("bsync.conf", "# beacon sync (bsync service)")):
        text = texts.get(file)
        if text is None:
            continue
        whole = file == "bsync.conf"
        keep, moved = [], []
        for line in text.splitlines(keepends=True):
            m = LINE.match(line.rstrip("\r\n"))
            n = m and sync_new(file, m["key"])
            if n:
                if n not in (listed if "#" in m["pre"] else have):
                    moved.append(m["pre"] + n + m["eq"] + m["val"] + m["post"] + "\n")
            elif whole:
                moved.append(line if line.endswith("\n") else line + "\n")
            else:
                keep.append(line)
        if whole:
            out[file] = None
        elif len(keep) != len(text.splitlines()):
            out[file] = "".join(keep)
        if "".join(moved).strip():
            sep = "" if not sync_text or sync_text.endswith("\n") else "\n"
            sync_text += sep + ("\n" if sync_text else "") + title + "\n" + "".join(moved).strip("\n") + "\n"
    if sync_text != (texts.get("sync.conf") or ""):
        out["sync.conf"] = sync_text
    return out, changes

def conf_dir(path):
    p = Path(path)
    return p / "conf" if not (p / "sensor.conf").exists() and (p / "conf").is_dir() else p


def migrate_dir(path, forced_topo=None, write=True):
    """Rewrite sensor.conf and limits.conf of one conf dir and merge the sync keys into sync.conf.
    Returns [(file, role, side, old, new)]."""
    d = conf_dir(path)
    conv = d / "converter.conf"
    conv_kv = parse_conf(conv.read_text()) if conv.exists() else None
    if conv_kv is None and forced_topo is None:
        conv_kv = {}  # no converter.conf on the board either: the firmware runs it as a buck
    boost = topo_of(conv_kv, forced_topo)
    done, texts = [], {}
    for file in ("sensor.conf", "limits.conf"):
        f = d / file
        if not f.exists():
            continue
        text, changes = rewrite(file, f.read_text(), boost)
        texts[f] = text
        done += [(file,) + c for c in changes]
    board = d / "board.conf"
    sensor = d / "sensor.conf"
    # rename sensor.conf first, so the move below sees the new names
    if sensor.exists():
        stext, changes = rename_lines("sensor.conf", texts.get(sensor, sensor.read_text()))
        if changes:
            texts[sensor] = stext
            done += [("sensor.conf", o, n, v, v) for o, n, v in changes]
    if board.exists():
        orig = board.read_text()
        btext, changes = rename_lines("board.conf", orig)
        done += [("board.conf", o, n, v, v) for o, n, v in changes]
        cur = texts[sensor] if sensor in texts else (sensor.read_text() if sensor.exists() else "")
        btext, stext, changes = move_lines(btext, cur)
        if btext != orig:
            texts[sensor] = stext
            texts[board] = btext
        done += [("board.conf", k, "sensor.conf", v, v) for k, v in changes]
    vconv = d / "vconv.conf"
    if vconv.exists():
        vtext, changes = rename_lines("vconv.conf", vconv.read_text())
        if changes:
            texts[vconv] = vtext
            done += [("vconv.conf", o, n, v, v) for o, n, v in changes]
    if conv.exists():
        ctext, changes = rename_lines("converter.conf", conv.read_text())
        ctext, mchanges = rename_mode_lines(ctext)
        if changes or mchanges:
            texts[conv] = ctext
            done += [("converter.conf", o, n, v, v) for o, n, v in changes]
            done += [("converter.conf", "mode", "mode", o, n) for o, n in mchanges]
    files = {n: (texts[d / n] if d / n in texts else (d / n).read_text()) if (d / n).exists() else None
             for n in ("converter.conf", "bsync.conf", "sync.conf")}
    new, changes = sync_merge(files)
    for n, text in new.items():
        texts[d / n] = text
    done += [(f, o, "sync.conf " + n, v, v) for f, o, n, v in changes]
    if write:
        for f, text in texts.items():
            if text is not None and (not f.exists() or f.read_text() != text):
                f.write_text(text)
        for f, text in texts.items():  # deletes last: bsync.conf goes once sync.conf is written
            if text is None:
                f.unlink(missing_ok=True)
    return done


# ---- live: get-config output -> console commands

CONF_LINE = re.compile(r"Conf '(?:[^':]*/)?(?P<file>[\w.-]+\.conf):(?P<key>[^']*)' = '(?P<val>.*)'")
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def parse_get_config(text):
    files = {}
    for line in text.splitlines():
        m = CONF_LINE.search(ANSI.sub("", line).rstrip())
        if m:
            files.setdefault(m["file"], {})[m["key"]] = m["val"]
    return files


def live_steps(text, forced_topo=None, rollback=False, warnings=None):
    """(step 1: before the OTA, step 2: after it) console commands. Notes needing attention are
    appended to `warnings` (a list) if given."""
    warn = warnings.append if warnings is not None else lambda _: None
    files = parse_get_config(text)
    if not {"sensor.conf", "limits.conf", "board.conf", "converter.conf", "bsync.conf"} & files.keys():
        raise MigrationError("no sensor.conf, limits.conf, board.conf, converter.conf or bsync.conf lines "
                             "in the get-config output")
    sets, dels, after = [], [], []
    board_raw = files.get("board.conf", {})
    sens_raw = files.get("sensor.conf", {})
    # renames first: step 1 adds the new name, step 2 drops the old one, so either firmware boots
    # in between (the old one ignores the unknown new key)
    for file, raw in (("board.conf", board_raw), ("sensor.conf", sens_raw),
                      ("vconv.conf", files.get("vconv.conf", {})),
                      ("converter.conf", files.get("converter.conf", {}))):
        for old, new, v in renames(file, raw):
            if rollback:
                sets.append(f"set-config {file} {old} {v}")
                if new not in raw:
                    after.append(f"del-config {file} {new}")
            else:
                if new not in raw:
                    sets.append(f"set-config {file} {new} {v}")
                after.append(f"del-config {file} {old}")
    # a renamed mode value: each firmware reads only its own, so the new one fails setup until step 2
    mode = files.get("converter.conf", {}).get("mode", "").strip()
    if not rollback and mode in RENAMED_MODES:
        after.append(f"set-config converter.conf mode {RENAMED_MODES[mode]}")
        warn(f"converter.conf mode={mode}: the new firmware fails setup until step 2 sets "
             f"mode={RENAMED_MODES[mode]}; restart after step 2")
    elif rollback and mode in RENAMED_MODES.values():
        old = next(o for o, n in RENAMED_MODES.items() if n == mode)
        sets.append(f"set-config converter.conf mode {old}")
    # the move step works on the renamed view, so a board.conf ina22x_resistor moves as ina226_resistor
    board = {RENAMED_KEYS["board.conf"].get(k, k): v for k, v in board_raw.items()}
    sens = {RENAMED_KEYS["sensor.conf"].get(k, k): v for k, v in sens_raw.items()}
    # INA226 keys: the old firmware reads board.conf only, the new one sensor.conf and tolerates an
    # equal board.conf copy. Deletes wait for step 2 so either firmware boots in between.
    # a sensor.conf key the rename rollback restores under its old name must not also be re-created
    # under the new one, or the new firmware would later read that stale copy
    sens_renamed = {new for old, new in RENAMED_KEYS["sensor.conf"].items() if old in sens_raw}
    for k, v, sv in moves(board, sens):
        differs = sv is not None and not same_value(v, sv)
        if rollback:
            sets.append(f"set-config board.conf {k} {v}")
            if sv is None:
                after.append(f"del-config sensor.conf {k}")
            elif differs and k not in sens_renamed:
                after.append(f"set-config sensor.conf {k} {sv}")
        else:
            if differs:
                warn(f"{differ_msg(k, v, sv)}: the new firmware would fail setup. The old firmware uses "
                     f"board.conf's {v}; step 1 sets sensor.conf to it. Check which value is right first.")
            if sv is None or differs:
                sets.append(f"set-config sensor.conf {k} {v}")
            after.append(f"del-config board.conf {k}")
    # sync keys: sync.conf is new, so step 1 only adds it; step 2 drops the old copies
    sync_had = files.get("sync.conf", {})
    for file, old, new, v in sync_moves(files):
        if rollback:
            sets.append(f"set-config {file} {old} {v}")
            if new not in sync_had:
                after.append(f"del-config sync.conf {new}")
        else:
            if new not in sync_had:
                sets.append(f"set-config sync.conf {new} {v}")
            after.append(f"del-config {file} {old}")
    roles = [f for f in ("sensor.conf", "limits.conf") if f in files]
    boost = topo_of(files.get("converter.conf"), forced_topo) if roles else False
    for file in roles:
        for role, side, old, new in plan(file, files.get(file, {}), boost):
            if rollback:
                sets.append(f"set-config {file} {role} {old}")
                dels.append(f"del-config {file} {side}")
            else:
                sets.append(f"set-config {file} {side} {new}")
                dels.append(f"del-config {file} {role}")
    # all sets first: an interrupted run leaves the old keys, which the old firmware still reads
    return sets + dels, after


# ---- setup check: the keys a firmware image fails setup on

# Byte strings only an image with that rule has (src/adc/sensor_setup.cpp, src/converter/conv_side.h,
# src/pwm/backflow.h); image=None applies every rule but GATE_NO_WIRE (guard-less images are the exception).
GATE_INA = b"ina22x_* was renamed to ina226_*"
GATE_MOVED = b" is no longer read, move it to sensor.conf"
GATE_ROLE = b" is no longer read; with topo="
GATE_ALIAS = b" and its old name "  # ConfFile::aliasKey
GATE_SYNC = b" was moved to sync.conf "
GATE_NO_WIRE = b"wire_protect=2 needs CONFIG_FUGU_WITH_WIRE_GUARD"  # only in guard-less images
GATE_NO_HA_BMS = b"bms_source=ha needs a build with CONFIG_FUGU_WITH_HA_BMS"  # only in images without HA BMS
GATE_MODE = b"mode=pv was renamed to mode=pvemu"
# renamed keys an image still reads under the old name alone, but fails setup on with both set: {file: {old: new}}.
# Not limits.conf iout_max (a removed role key, see LIMIT_KEYS); mqtt.conf ibat_lim_topic -> iout_lim_topic never fails.
ALIAS_KEYS = {"charger.conf": {"ibat_max": "iout_max"}}
# A plain new-key literal is not unique for these: adc_freq is also a vconv.conf key, pv_isc was a
# converter.conf key, bflow_<en|sd> is built at run time.
RENAME_GATES = {"adc_fake_freq": b"adc_fake_freq was renamed to adc_freq",
                "panel_en": b"bflow_\0", "panel_sd": b"bflow_\0",
                "isc": b"plant_c_in\0", "voc": b"plant_c_in\0"}


def conf_byte(v):
    """ConfFile::getByte of a conf value (0b/0x/leading-0 octal, truncated to uint8), None if unparsable."""
    v = v.strip()
    base, off = (2, 2) if v.startswith("0b") and len(v) > 2 else (16, 2) if v.startswith("0x") and len(v) > 2 \
        else (8, 1) if len(v) > 1 and v[0] == "0" and "." not in v and "e" not in v else (10, 0)
    try:
        return int(v[off:], base) & 0xff
    except ValueError:
        return None


def _gate(image, lit):
    return image is None or lit in image


def setup_blockers(files, image=None):
    """Messages for the keys in `files` ({file: {key: value}}, as parse_get_config) that make
    `image` (the app .bin bytes) fail setup, the firmware's rules: a renamed key without its new
    name, an INA226 key left in board.conf without an equal sensor.conf copy, any role key,
    a converter.conf sync_* or bsync.conf key without the same value in sync.conf, wire_protect=2 for
    an image without the wire guard, bms_source=ha for one without HA BMS."""
    out = []
    board, sens = files.get("board.conf", {}), files.get("sensor.conf", {})
    if _gate(image, GATE_INA):
        for old, new in INA_KEYS.items():
            if (old in board or old in sens) and new not in board and new not in sens:
                out.append(f"{old} was renamed to {new}")
    for file in ("board.conf", "vconv.conf", "converter.conf"):
        kv = files.get(file, {})
        for old, new in RENAMED_KEYS[file].items():
            if old in INA_KEYS:
                continue
            gate = RENAME_GATES.get(old, new.encode() + b"\0")
            if old in kv and new not in kv and _gate(image, gate):
                out.append(f"{file}: {old} was renamed to {new}")
    mode = files.get("converter.conf", {}).get("mode", "").strip()
    if mode in RENAMED_MODES and _gate(image, GATE_MODE):
        out.append(f"converter.conf: mode={mode} was renamed to mode={RENAMED_MODES[mode]}")
    if _gate(image, GATE_MOVED):
        for k in MOVED_KEYS:
            if k in board and (k not in sens or not same_value(board[k], sens[k])):
                out.append(f"board.conf {k} is no longer read, move it to sensor.conf")
    if _gate(image, GATE_SYNC):
        sync = files.get("sync.conf", {})
        for file in ("converter.conf", "bsync.conf"):
            for k, v in files.get(file, {}).items():
                if (n := sync_new(file, k)) and sync.get(n) != v:
                    out.append(f"{file}: {k} was moved to sync.conf {n}")
    if _gate(image, GATE_ALIAS):
        for file, ren in ALIAS_KEYS.items():
            kv = files.get(file, {})
            for old, new in ren.items():
                if old in kv and new in kv:
                    out.append(f"{file}: {new} and its old name {old} are both set (del-config {file} {old})")
    if image is not None and GATE_NO_WIRE in image and \
            conf_byte(files.get("limits.conf", {}).get("wire_protect", "")) == 2:
        out.append("limits.conf: wire_protect=2 but the image is built without CONFIG_FUGU_WITH_WIRE_GUARD "
                   "(set-config limits.conf wire_protect 1, or use an image with the guard)")
    if image is not None and GATE_NO_HA_BMS in image and \
            files.get("charger.conf", {}).get("bms_source", "").strip() == "ha":
        out.append("charger.conf: bms_source=ha but the image is built without CONFIG_FUGU_WITH_HA_BMS "
                   "(set-config charger.conf bms_source mqtt, or use an image with HA BMS)")
    if _gate(image, GATE_ROLE):
        try:
            boost = topo_of(files.get("converter.conf", {}), None)
        except MigrationError as e:
            return out + [str(e)]
        for file in ("sensor.conf", "limits.conf"):
            for key in files.get(file, {}):
                if side := side_key(file, key, boost):
                    out.append(f"{file}: {key} is no longer read, use {side}")
    return out


def live_commands(text, forced_topo=None, rollback=False):
    now, after = live_steps(text, forced_topo, rollback)
    return now + after


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    a = sub.add_parser("dir", help="rewrite conf directories in place")
    a.add_argument("dirs", nargs="+", help="conf dir, or a profile dir with conf/")
    a.add_argument("--topo", choices=("buck", "boost"), help="topo when converter.conf is absent (default buck, "
                   "as the firmware); else must match it")
    a.add_argument("--check", action="store_true", help="write nothing, exit 1 if anything needs migrating")
    b = sub.add_parser("live", help="print console commands from a get-config capture")
    b.add_argument("log", nargs="?", default="-", help="get-config output (default stdin)")
    b.add_argument("--topo", choices=("buck", "boost"), help="needed when converter.conf was not captured")
    b.add_argument("--rollback", action="store_true", help="print the inverse sequence (side -> role keys, bflow_* -> panel_*, "
                   "ina226_* -> ina22x_*, INA226 keys back to board.conf, sync.conf back to converter.conf/bsync.conf)")
    args = ap.parse_args(argv)

    try:
        if args.mode == "live":
            text = sys.stdin.read() if args.log == "-" else Path(args.log).read_text()
            warnings = []
            now, after = live_steps(text, args.topo, args.rollback, warnings)
            if after:
                ota = "the downgrade" if args.rollback else "the OTA"
                now = ([f"# step 1: now, before {ota}"] + (now or ["# (nothing)"]) +
                       [f"# step 2: after {ota}, once bootinfo shows that image VALID"] + after)
            for w in warnings:
                print(f"migrate_side_keys: WARNING: {w}", file=sys.stderr)
            print("\n".join([f"# WARNING: {w}" for w in warnings] + now) if now else "# nothing to migrate", flush=True)
            return 0
        pending = False
        for d in args.dirs:
            changes = migrate_dir(d, args.topo, write=not args.check)
            for file, role, side, old, new in changes:
                flip = f" ({old} -> {new})" if old != new else ""
                print(f"{d}: {file} {role} -> {side}{flip}")
            pending |= bool(changes)
        return 1 if args.check and pending else 0
    except MigrationError as e:
        print(f"migrate_side_keys: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
