---
title: Setup wizard
sidebar_position: 5
---

# Setup wizard

The [setup wizard](pathname:///tools/setup.html) configures battery charging on a provisioned buck converter from a
browser. It sets the LFP charge parameters, the BMS link and the battery temperature source, then checks the
result on the device. For the other settings use the [config editor](../../reference/config-editor.md).

## Requirements

- Chrome or Edge on a computer or an Android phone. Web Serial and Web Bluetooth are not available in Firefox,
  Safari or on iOS.
- A converter with its board configuration [provisioned](provisioning.md) and the `topo` key in
  [`converter.conf`](../../reference/config/converter.md) set to `buck`. The wizard stops on a boost converter.
- The battery connected, so the wizard can check the measured voltage against the cell count.
- Firmware with the staged configuration commands (`conf-stage`, `conf-commit`).

## Connection

Connect over USB or Bluetooth.

The first Bluetooth pairing with a device needs no code. Once a computer or phone is bonded, a new pairing asks
for the device's 6-digit setup code. Read the code with the `setup-code` command on the USB console. The command
is refused on Bluetooth, telnet and MQTT. See [BLE](../connecting.md#ble) for the console itself.

## Steps

After the connection, the wizard goes through these steps:

| Step | What the wizard does |
|---|---|
| Device | Reads the name, the firmware version, `topo`, [`limits.conf`](../../reference/config/limits.md) and `status` |
| Battery | Battery type (LFP only for now), cell count, capacity, max charge current |
| Temp. | Low temperature cut-off: pack temperature source, or a statement that the BMS blocks cold charging |
| BMS | None, or MQTT topics; a Bluetooth BMS is not available yet |
| Wi-Fi | Optional: adds a Wi-Fi network with `wifi-add` |
| Review | The charge settings, then every key of `charger.conf` and `mqtt.conf` with the action and the reason |
| Apply | Writes the keys as one transaction, restarts and checks `status` |

### Battery

Choose the cell chemistry; LFP is the only one offered so far. Its per-cell charge voltages come from a
fixed preset.

The cell count in series (4 for a 12 V pack, 8 for 24 V, 16 for 48 V) is pre-filled with an estimate from the
measured battery voltage. The estimate prefers 4, 8 or 16 cells and names other counts that also fit. Confirm the
count against the pack label or the cell count the BMS shows; the confirmation is never pre-ticked. The measured
voltage is only a plausibility check; the page shows next to the field whether it fits. The wizard refuses to continue when no voltage is measured, when the voltage
is still changing, or when it lies outside N × 2.5 V to N × 3.65 V.

The max charge current limits this converter's output current. It is pre-filled with 0.5 C of the capacity and
must not exceed the converter's output current limit (`lv_i_max`). Choose it no higher than the cable, the fuse and
the battery's max charge current allow. With several chargers on one pack, their limits add up.

A preview below the fields shows the absorption voltage (the pack charge voltage), the max charge current and
the capacity, with the preset's end-of-charge, float, tail current and recharge values derived for this pack.

The wizard writes these [`charger.conf`](../../reference/config/charger.md) keys:

| Key | Value |
|---|---|
| `cv_eoc` | 3.57 V |
| `cv_float` | 3.37 V |
| `tail_c_rate` | 0.05 |
| `recharge_dod` | 0.2 |
| `vout_max` | N × `cv_eoc` |
| `bat_c` | capacity in Ah |
| `ibat_max` | charge current |

[Termination](../charging/termination.md) explains how the charger uses `cv_eoc`, `cv_float`, `tail_c_rate` and
`recharge_dod`.

The firmware derives the cell count as ⌊`vout_max` / `cv_eoc`⌋ in single precision. Where the plain product
rounds down to N − 1 (for example 3 × 3.65 V), the wizard raises the last decimal of `vout_max` by at most 5 mV.
The wizard refuses a cell count whose `vout_max` exceeds the converter's output voltage limit (`lv_max`).

### Temperature

LFP cells must not be charged below 0 °C. Choose one:

- MQTT: the BMS publishes the pack temperature. The wizard sets `bat_temp_topic` in
  [`mqtt.conf`](../../reference/config/mqtt.md) and `bat_temp_min`, `bat_temp_derate` and `bat_temp_max` in
  `charger.conf`.
- No source: you confirm that the BMS blocks charging below 0 °C itself. The wizard removes the
  `bat_temp_*` keys.

The second choice leaves the converter with no pack temperature telemetry. The pack can still be protected, but
the cold protection then comes from the BMS alone.

### BMS

With MQTT, the wizard sets `cell_voltages_max_topic`, optionally `ibat_topic`, and the broker in `mqtt.conf`. An
empty password field keeps the stored password. Topics, the URI, the user name and the password can't contain `#`,
`"`, or leading, trailing or double spaces. See [BMS integration](../charging/bms-integration.md) for the topics.

With no BMS, the wizard removes `cell_voltages_max_topic`, `ibat_topic`, `bat_charge_topic`, `bat_voltage_topic`
and `cell_voltages_delta_topic`, and `bat_temp_topic` unless it is the temperature source. The charger then works
from the pack voltage alone, as described in [LFP charging](../charging/lfp-charging.md).

### Review

The review lists every key of `charger.conf` and `mqtt.conf` with one of three actions:

- **set:** the new value, the old value and the reason;
- **reset to default:** the key is deleted;
- **keep:** the key stays as it is. These rows are collapsed under "other settings stay as they are".

Each row names the setting in installer terms, such as "Absorption voltage, pack", with the key below it.
The same preview as in the Battery step sits above the table, with the temperature source and the BMS link.

Three keys override the preset and are deleted unless you tick **Keep**: `cv_ceiling` and `vout_max_fallback` in
`charger.conf`, and `ibat_lim_topic` in `mqtt.conf`. Keys the wizard does not handle, such as `partial_charge`,
stay as they are.

## Apply

Select **Write to controller** on the Review step to start.

1. The wizard sends `conf-abort` to drop staged files an interrupted run left, then stages each key with
   `conf-stage` or `conf-stage-del`. Staged files are copies; the live files stay unchanged.
2. `conf-commit` validates all staged files and replaces the live ones.
3. The wizard reads the files back with `get-config` and compares them with the plan.
4. If you entered a Wi-Fi network, it sends `wifi-add`.
5. It sends `restart`, reconnects to the device with the same name, checks with `uptime` that it rebooted, and
   polls `status`.

When a staged key or the commit is refused, the wizard sends `conf-abort`, names the key or the reason, and
applies nothing. When `conf-commit` gets no answer, the result is unknown: reconnect and check the files before
restarting.

The check after the restart passes when all of these hold:

- `status` shows no `setup: FAILED` line;
- the cell count and `Vbat_max` equal the intended values;
- with a BMS, the cell voltage age is a number below 180 s (`never` fails) and, with `ibat_topic`, the battery
  current is past its warm-up.

The wizard waits up to 90 s for the BMS data. When the check fails, the new configuration is in place but needs
attention. Fix the cause in the [config editor](../../reference/config-editor.md) or on the console.
