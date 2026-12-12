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
  Safari or on iOS. The [setup access point](#setup-access-point) needs neither.
- A converter with its board configuration [provisioned](provisioning.md) and the `topo` key in
  [`converter.conf`](../../reference/config/converter.md) set to `buck`. The wizard stops on a boost converter.
- The battery connected, so the wizard can check the measured voltage against the cell count.
- Firmware with the staged configuration commands (`conf-stage`, `conf-commit`); without them the wizard cannot
  apply anything. Firmware without `mqtt scan`, `wifi scan` or the Home Assistant source gets a reduced wizard, see
  [Firmware features](../../reference/setup-wizard.md#firmware-features).

Have ready: the pack's cell count and capacity (or a BMS that reports the capacity), its maximum charge current,
the Wi-Fi name and password, and for a BMS either the MQTT broker address and login or the Home Assistant address
and a long-lived access token.

## Connection

Connect over USB or Bluetooth, or join the controller's setup access point.

The first Bluetooth pairing with a device needs no code. Once a computer or phone is bonded, a new pairing asks
for the device's 6-digit setup code. Read the code with the `setup-code` command on the USB console. The command
is refused on Bluetooth, telnet and MQTT. See [BLE](../connecting.md#ble) for the console itself.

### Setup access point

Builds with `CONFIG_FUGU_WITH_PORTAL` serve the wizard from the controller itself. The page talks to the controller
over plain HTTP, so it needs neither Web Serial nor Web Bluetooth. The controller opens a Wi-Fi network named after it (`fugu-…`) when it has no network stored, after 10
minutes without a connection, or on `wifi ap on`. Its password is `fugu` followed by the setup code.

The access point needs heap that Bluetooth also uses. When Bluetooth is on, the network may open only on
`wifi ap on`, and joining it turns Bluetooth off until the next restart. See
[Heap and Bluetooth](../../reference/config/portal.md#heap-and-bluetooth).

1. Join the network. Most phones then open the wizard as a sign-in page; otherwise open `http://192.168.4.1/`.
2. The wizard connects on its own and continues with the device step.

The network stays up across the wizard's restart, and the wizard reconnects to it. Phones may leave a network without
internet access: keep the phone on it until the wizard has finished. When the Wi-Fi step adds a network on another
channel, the access point moves to that channel and the phone reconnects. See [`portal.conf`](../../reference/config/portal.md)
for when the access point closes and its security limits.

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

The wizard writes Wi-Fi during its own step, and the broker or Home Assistant login during the BMS step on a new
installation. All battery and charge keys, including the BMS topics, are written only at the end, after the review.

Things to check along the way:

- **Cell count.** The wizard pre-fills an estimate from the measured voltage; check it against the pack label or
  the BMS. It refuses to continue while the voltage is missing, still changing, or outside N × 2.5 V to N × 3.65 V.
- **Max charge current.** It limits this converter's output; keep it within the cable, fuse and battery ratings.
  With several chargers on one pack, their limits add up.
- **BMS topics or entities.** The wizard pre-selects the usual batmon-ha topics or Home Assistant entities; check
  the shown values are plausible before you continue. [BMS](../../reference/setup-wizard.md#bms) lists what it
  offers and why.
- **No BMS.** The pack is charged to a fixed voltage per cell (default 3.45 V) and held there; above 3.45 V an
  unbalanced cell can overcharge unseen.
- **Temperature.** LFP must not be charged below 0 °C: either pick the BMS temperature sources or confirm that the
  BMS blocks cold charging itself.

## Apply

**Write to controller** on the Review step stages every key, commits them as one transaction, reads the files
back, restarts the device and checks `status`. A refused key or commit applies nothing. The check passes when setup
succeeded, the cell count, charge voltage (`Vbat_max`) and current limit are as planned, and BMS data arrives within
90 s (a capacity still missing from the BMS is reported as pending). When the
check fails, the new configuration is in place but needs attention: fix the cause in the
[config editor](../../reference/config-editor.md) or on the console.

## Further reading

- [Setup wizard reference](../../reference/setup-wizard.md): what each step reads, offers and writes, the review
  rules and the post-restart check.
- [LFP charging](../charging/lfp-charging.md) and [BMS integration](../charging/bms-integration.md): what the written
  keys do.
- [Home Assistant BMS source](../../reference/config/ha.md) and [`mqtt.conf`](../../reference/config/mqtt.md).
- [Telemetry & Home Assistant](../telemetry/index.md) for the converter's own values in Home Assistant.
