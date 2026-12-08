---
title: Setup wizard
sidebar_position: 5
---

# Setup wizard

The [setup wizard](pathname:///tools/setup.html) configures battery charging on a provisioned buck converter from a
browser. It sets the LFP charge parameters, Wi-Fi, the BMS link and the battery temperature source, then checks the
result on the device. For the other settings use the [config editor](../../reference/config-editor.md).

## Requirements

- Chrome or Edge on a computer or an Android phone. Web Serial and Web Bluetooth are not available in Firefox,
  Safari or on iOS.
- A converter with its board configuration [provisioned](provisioning.md) and the `topo` key in
  [`converter.conf`](../../reference/config/converter.md) set to `buck`. The wizard stops on a boost converter.
- The battery connected, so the wizard can check the measured voltage against the cell count.
- Firmware with the staged configuration commands (`conf-stage`, `conf-commit`). The topic picker needs the
  `mqtt scan` command; without it the wizard asks for the topics as text. The network list in the Wi-Fi step needs
  `wifi scan`; without it the wizard shows the plain form. The Home Assistant BMS source needs a build with
  `CONFIG_FUGU_WITH_HA_BMS`, which the wizard detects with `ha`. Other features are detected from `status`, see
  [Firmware features](#firmware-features).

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
| Wi-Fi | Optional: shows the current network and nearby ones, adds a network with `wifi add`, at once |
| BMS | None, MQTT or Home Assistant: writes the broker, or the Home Assistant address and token, at once on a new installation, then offers the topics or entities found; a Bluetooth BMS is not available yet |
| Temp. | Low temperature cut-off: pack temperature topics or entities, or a statement that the BMS blocks cold charging |
| Review | The charge settings, then every key of `charger.conf`, `mqtt.conf` and `ha.conf` with the action and the reason |
| Apply | Writes the keys as one transaction, restarts and checks `status` |

The wizard writes Wi-Fi during its own step. It writes the MQTT broker, or the Home Assistant address and token,
during the BMS step, which needs the controller online to list the topics or entities; on a controller that already has BMS topics, a changed broker is
written at the end instead, see [BMS](#bms). All battery and charge keys, including the BMS topics, are written only
at the end, after the review.

### Battery

Choose the cell chemistry; LFP is the only one offered so far. Its per-cell charge voltages come from a
fixed preset.

The cell count in series (4 for a 12 V pack, 8 for 24 V, 16 for 48 V) is pre-filled with an estimate from the
measured battery voltage. The estimate prefers 4, 8 or 16 cells and names other counts that also fit; check it
against the pack label or the cell count the BMS shows. The measured voltage is only a plausibility check; the page
shows next to the field whether it fits. The wizard refuses to continue when no voltage is measured, when the voltage
is still changing, or when it lies outside N × 2.5 V to N × 3.65 V.

If the capacity is not known, tick **I don't know the capacity**. The controller then takes it from the BMS:
the wizard writes `bat_c=auto` and asks for a capacity topic in the BMS step. The option appears only on firmware
that supports `bat_c=auto`.

The max charge current limits this converter's output current. It is pre-filled with 0.5 C of the capacity, also
of a capacity topic chosen later in the BMS step, until you type a current. It must not exceed the converter's output current limit (`lv_i_max`). Choose it no higher than the cable, the fuse and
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
| `bat_c` | capacity in Ah, or `auto` |
| `iout_max` | charge current (older firmware: `ibat_max`, its old name) |

[Termination](../charging/lfp-charging.md) explains how the charger uses `cv_eoc`, `cv_float`, `tail_c_rate` and
`recharge_dod`.

The firmware derives the cell count as ⌊`vout_max` / `cv_eoc`⌋ in single precision. Where the plain product
rounds down to N − 1 (for example 3 × 3.65 V), the wizard raises the last decimal of `vout_max` by at most 5 mV.
The wizard refuses a cell count whose `vout_max` exceeds the converter's output voltage limit (`lv_max`).

### Wi-Fi

On entering the step, the wizard reads the Wi-Fi state (`wifi`) and scans for networks (`wifi scan`, a few
seconds).

- **Current network:** when the controller is connected, the step names the network, its signal and the IP address,
  and pre-fills its name. Next keeps it without sending the password again.
- **Network list:** nearby networks, strongest first, with a signal indicator and a lock for secured ones. Choosing
  one fills in its name. An open network needs no password. **Scan again** repeats the scan.
- **Hidden network:** type its name in the name field.

**Connect now** sends `wifi add` and waits up to 20 s for an IP address (`ip`). Next does the same when a
network is entered but not yet added. A network that does not connect in time stays stored; the controller keeps
trying. Leave both fields empty to skip the step. A name can't contain `:`, `"` or `\`.

Firmware without `wifi scan` shows the plain form and gets `wifi-add`; when it is connected, the step shows its IP
address.

### BMS

The wizard pre-selects the BMS source in use: Home Assistant when `charger.conf` has `bms_source=ha`, else MQTT
when `mqtt.conf` has a `cell_voltages_max_topic`.

#### MQTT

BMS over MQTT needs Wi-Fi. Without a network in the Wi-Fi step and none stored on the controller, the option is
off and links to the Wi-Fi step; the temperature step then follows the no-BMS rules. With a network added but not
connected yet, the wizard stages the broker with the other keys and asks for the topics as text: they can be listed
once the controller is online.

With MQTT, enter the broker URI and, if needed, the user name and password. An empty password field keeps the
stored password. **Connect and find topics** writes the broker keys that changed with `set-config`, restarts the
MQTT service (`svc rs mqtt`) and repeats `mqtt scan 12` for up to 20 s until the controller is connected. A broker
that is already configured and connected is not written again; the wizard lists its topics as soon as you choose
MQTT.

A changed broker (URI, user name or a typed password) is written at once only when `mqtt.conf` has no BMS topics
yet. On a running installation the controller would otherwise lose its BMS data before the new settings are
committed, so the wizard stages the broker with the other keys and asks for the topics as text.

Scans last 12 s because batmon-ha publishes a value only when it changes and does not retain it; an idle pack
voltage can stay silent for several seconds. `mqtt scan` lists at most 48 topics. When the list is full, the wizard
scans again for 12 s with the batmon-ha filters `+/cell_voltages/max`, `+/soc/#`, `+/temperatures/#` and
`+/mosfet_status/capacity_ah` (one scan per filter on firmware that takes one filter), and merges the results.

The wizard then offers the topics it found for each setting, with their current value:

| Setting | Key in [`mqtt.conf`](../../reference/config/mqtt.md) | Pre-selected batmon-ha topic | Plausible values |
|---|---|---|---|
| Highest cell voltage | `cell_voltages_max_topic` | `<dev>/cell_voltages/max` | 2.0 to 4.5 V |
| Battery current | `ibat_topic` | `<dev>/soc/current` | −500 to 500 A |
| Battery capacity | `bat_capacity_topic` | `<dev>/soc/aged_capacity`, else `<dev>/soc/capacity` | 1 to 10000 Ah |
| Remaining charge | `bat_charge_topic` | `<dev>/mosfet_status/capacity_ah` | 0 to 10000 Ah |
| Pack voltage | `bat_voltage_topic` | `<dev>/soc/total_voltage` | within 15 % of the measured voltage |

Only these exact topics are pre-selected. Topics with a similar name are listed under **Other topics** and never
pre-selected; other batmon-ha topics with a different meaning, such as `cell_voltages/max_index`,
`soc/cycle_capacity` or energy counters, are not offered. A value counts only when the whole payload is a number,
as the firmware reads it: `280Ah` is not offered.

Each setting gets a list whenever the broker has value topics. The topic in `mqtt.conf` is pre-selected; when the
scan did not see it, it is listed as "(current setting)". Otherwise an exact topic is pre-selected, or a required
setting shows **Choose a topic …**. When the broker has no value topics, the wizard says so and shows text fields.

The wizard asks for a capacity topic only when the capacity is unknown. Without one the charge cannot end on the
tail current, so the wizard does not continue. Remaining charge and pack voltage appear only when the broker has
such a topic. A topic set to **None**, or not offered, is removed from `mqtt.conf`, so a topic of a previous
battery does not stay subscribed.

When several BMS devices publish on the broker, choose the device first; the lists then show that device's
topics. **Enter a topic …** in each list switches to manual entry.

**Max battery charge current (all chargers)** is optional, needs the battery current topic and appears only on
firmware that supports it. It is written as
`charger.conf::ibat_pack_max`: every charger on the battery reduces its output when the BMS measures more, see
[Total charge current](../../reference/config/charger.md#total-charge-current). An empty field removes the key; the
review shows the value.

Firmware without `mqtt scan` shows text fields only and writes the broker with the other keys at the end.

Topics, the URI, the user name and the password can't contain `#`, `"`, or leading, trailing or double spaces.
See [BMS integration](../charging/bms-integration.md) for the topics.

#### Home Assistant

**BMS from Home Assistant** reads the BMS values from Home Assistant entities, for example from BMS_BLE-HA,
esphome-jk-bms or batmon-ha, see [`ha.conf`](../../reference/config/ha.md). It appears only on firmware with the
Home Assistant BMS source and needs the controller online. For the other direction, the converter's own values in Home
Assistant, see [Telemetry & Home Assistant](../telemetry/index.md).

When no address is stored, the wizard runs `ha find` and fills in the address Home Assistant announces; with
several instances it offers a list. Otherwise enter the address as `http://host:port`; Home Assistant usually
listens on port 8123. The controller connects without TLS, so an `https://` address is refused. The access token
is a long-lived token, created in Home Assistant under the user profile, tab Security. A stored token is not shown
again; leave the field empty to keep it.

**Connect and find entities** writes a changed address and token with `set-config` and runs `ha scan`, which lists
the sensors with a number state and a unit of voltage, current, charge or temperature. When the list is truncated,
the wizard scans again for the cell entities, then for all entities of up to four BMS devices found that way. While
`bms_source=ha` already feeds the charger, the wizard writes a changed address or token with the other keys at the
end instead, and you type the entities. When the scan fails, the wizard names the reason and you can type the entities instead.
Listing needs the token of a Home Assistant administrator; with another user's token the scan is refused, while the
BMS link itself works.

The wizard takes the BMS device from the cell entity: the part of its id before the suffix. With several devices,
choose the device first. These entities of that device are pre-selected:

| Setting | Key in [`ha.conf`](../../reference/config/ha.md) | Pre-selected entity `sensor.<dev>_…` |
|---|---|---|
| Highest cell voltage | `cell_voltages_max_entity` | `cell_voltages_max`, `highest_cell_voltage`, `max_cell_voltage` |
| Battery current | `ibat_entity` | `current` |
| Battery capacity | `bat_capacity_entity` | `aged_capacity`, `capacity`, `design_capacity`, `total_battery_capacity_setting` |
| Remaining charge | `bat_charge_entity` | `charge`, `capacity_remaining` |
| Pack voltage | `bat_voltage_entity` | `voltage`, `total_voltage` |

The wizard converts values in mV, mA, mAh, °F or K, then checks them against the plausible values of the
[MQTT table](#mqtt). Other entities of the device in the setting's unit are listed under **Other entities in this
unit**. Cell statistics other than the maximum, cycle capacity, MOSFET temperature and balancer entities are not
offered.

The cell and current entities are required. BMS_BLE-HA creates its highest cell voltage entity disabled; when the
scan finds no such entity, the wizard says so. Enable it in Home Assistant, then find entities again.

The wizard writes the entities to `ha.conf`, sets `bms_source=ha` in `charger.conf` and `enabled=1` in `ha.conf`,
and removes the BMS topics and `bat_temp_topic` from `mqtt.conf`. A later run that chooses MQTT or no BMS deletes
`bms_source` and `ha.conf::enabled`.

#### Capacity check

With a remaining charge chosen, the BMS step warns when it is more than 2 % above the capacity entered in the
Battery step. When the BMS also reports a capacity at least as large as the remaining charge, **Use … Ah from the
BMS** copies it to the Battery step.

#### No BMS

With no BMS, the wizard removes `cell_voltages_max_topic`, `ibat_topic`, `bat_charge_topic`, `bat_voltage_topic`,
`bat_capacity_topic` and `cell_voltages_delta_topic`. The charger then works from the pack voltage alone, as
described in [LFP charging](../charging/lfp-charging.md).

Without cell data the pack is charged to a fixed voltage and held there. The BMS step asks for that voltage per cell
(3.35 to 3.50 V, default 3.45 V) and writes cells × that value as `vout_max_fallback`. Above 3.45 V per cell an
unbalanced cell can overcharge without the controller seeing it.

### Temperature

LFP cells must not be charged below 0 °C. Choose one:

- From the BMS: the BMS publishes the pack temperature. The wizard offers the temperature topics it found
  (`<dev>/temperatures/<n>` first, −30 to 90 °C) as checkboxes, up to 4, and pre-ticks the best matches. It sets
  `bat_temp_topic` in `mqtt.conf` and `bat_temp_min`, `bat_temp_derate` and `bat_temp_max` in `charger.conf`.
  With Home Assistant the list holds the device's temperature entities (`<dev>_temperatures_<n>`,
  `<dev>_temperature_sensor_<n>`, `<dev>_sensor_<n>_cell_temperature`) and the wizard sets `bat_temp_entity` in
  `ha.conf` instead of the topic.
  After another BMS device or broker is chosen, its topics replace the ticked ones; a typed topic stays unless
  another device on the broker publishes it.
  This choice needs a BMS connection; with **No BMS connection** it is disabled.
- No source: you confirm that the BMS blocks charging below 0 °C itself. The wizard removes the
  `bat_temp_*` keys and `bat_temp_topic`.

The second choice leaves the converter with no pack temperature telemetry. The pack can still be protected, but
the cold protection then comes from the BMS alone.

### Review

On the way to the review, and again before writing, the wizard checks every earlier step once more: going back
and changing an answer can change what a later one derived. The first step that no longer fits opens with the reason.

The review lists every key of `charger.conf`, `mqtt.conf` and, on firmware with the Home Assistant source,
`ha.conf` with one of three actions:

- **set:** the new value, the old value and the reason;
- **reset to default:** the key is deleted;
- **keep:** the key stays as it is. These rows are collapsed under "other settings stay as they are".

Each row names the setting in installer terms, such as "Absorption voltage, pack", with the key below it.
The same preview as in the Battery step sits above the table, with the temperature source and the BMS link. With
the capacity from the BMS, the preview shows the capacity topic's current value. The Wi-Fi network, and the broker or the
Home Assistant address and token when they were written in the BMS step, are listed as already written.

With a BMS, three keys override the preset and are deleted unless you tick **Keep**: `cv_ceiling` and
`vout_max_fallback` in `charger.conf`, and `iout_lim_topic` (or its old name `ibat_lim_topic`) in `mqtt.conf`. With
no BMS, `cv_ceiling` and the current limit topic are deleted without a **Keep** option, and `vout_max_fallback` is set
from the charge voltage per cell. On firmware that reads
`iout_max`, the wizard deletes an old `ibat_max`, since both set fails setup; on older firmware it keeps `ibat_max`. Keys the wizard does not handle, such as `partial_charge`,
stay as they are.

## Apply

Select **Write to controller** on the Review step to start.

1. The wizard sends `conf-abort` to drop staged files an interrupted run left, then stages each key with
   `conf-stage` or `conf-stage-del`. Staged files are copies; the live files stay unchanged.
2. `conf-commit` validates all staged files and replaces the live ones.
3. The wizard reads the files back with `get-config` and compares them with the plan.
4. It sends `restart`, reconnects to the device with the same name, checks with `uptime` that it rebooted, and
   polls `status`.

When a staged key or the commit is refused, the wizard sends `conf-abort`, names the key or the reason, and
applies nothing. Firmware that does not support `bat_c=auto` rejects it at the commit; enter the capacity in Ah
then. When `conf-commit` gets no answer, the result is unknown: reconnect and check the files before
restarting.

The check after the restart passes when all of these hold:

- `status` shows no `setup: FAILED` line;
- the cell count and `Vbat_max` equal the intended values;
- with a BMS, the cell voltage age is a number below 180 s (`never` fails) and, with `ibat_topic`, the battery
  current is past its warm-up. With Home Assistant, a failing check names the link state from `ha`; `auth refused`
  ends the check at once;
- `Iout_lim` equals the charge current, unless a kept `iout_lim_topic` may change it.

The wizard waits up to 90 s for the BMS data. When the check fails, the new configuration is in place but needs
attention. Fix the cause in the [config editor](../../reference/config-editor.md) or on the console.

With the capacity from the BMS, the wizard also waits for a number in the `Cbat` line of `status`. When none has
arrived after 90 s, it reports the settings as written with the capacity pending. The charger then cannot end the
charge on the tail current: check that the capacity topic publishes a plain number, then the `Cbat` line.

## Firmware features

The wizard reads these features from the `status` reply of the Device step and offers only what the firmware
supports:

| `status` shows | Feature |
|---|---|
| `Iout_lim=` (older firmware: `Ibat_lim=`) | the charge current key `iout_max`; otherwise the wizard writes `ibat_max` |
| `Cbat=… (conf)`, `(auto…)` or `(bms…)` | `bat_c=auto`: the **I don't know the capacity** option |
| `Ibat_pack_max=` | **Max battery charge current (all chargers)** |
