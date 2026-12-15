---
title: extport.conf
sidebar_position: 14.5
---

# extport.conf

`extport.conf` configures the external comms port (service `extport`). The service exists only in builds with
`CONFIG_FUGU_WITH_EXTPORT=y` (off by default). `enabled` (0/1) and `log_level` (`error`, `warn` or `info`) are the common
service keys. For details, see [Service architecture](../services.md#per-service-conf-file).

| key         | unit | type | default | description |
|-------------|------|------|---------|-------------|
| `mode`      | `off`, `vedirect` | enum | off     | `off`: the service runs and the port stays idle. `vedirect`: [VE.Direct output](#vedirect-output). Any other value fails the service start |
| `tx_pin`    |      | int  | —       | GPIO of the port's TX line. Required: a missing or invalid pin, or the same pin as `rx_pin`, fails the service start |
| `rx_pin`    |      | int  | -1      | GPIO of the port's RX line, used by the [wrong-adapter guard](#wrong-adapter-guard). -1 = no guard |
| `pid`       |      | int  | 0xA056  | Product ID sent in the `PID` field. The default is the SmartSolar MPPT 100/30 |
| `enabled`   |      | bool | 0       | Start this service at boot |
| `log_level` | `error`, `warn`, `info` | enum | info    | Verbosity |

`mode`, `tx_pin`, `rx_pin` and `pid` are read when the service starts (`svc rs extport`). A failed start shows `Failed` in `svc list`, with the reason in the log.

The TX and RX pins must be separate from the gate-driver and backflow enable pins. The service checks the board wiring on each start.

## Examples

To send VE.Direct output, set the mode and both pins. `<tx>` and `<rx>` stand for the GPIO numbers of
your board's port; there is no default pin:

```ini title="extport.conf"
mode=vedirect
tx_pin=<tx>
rx_pin=<rx>
```

From the console, `svc on extport` saves `enabled=1` and starts the service. On a service that is already enabled,
`svc rs extport` re-reads the keys instead:

```
set-config extport.conf mode vedirect
set-config extport.conf tx_pin <tx>
set-config extport.conf rx_pin <rx>
svc on extport
```

On a successful start with the default `pid`, the log shows `vedirect tx=<tx> rx=<rx> pid=0xA056`, and `svc list` counts the blocks sent
(`vedirect <n> blocks`). Without `rx_pin`, the start also logs the warning `no rx_pin: wrong-adapter guard off`.

## VE.Direct output {#vedirect-output}

With `mode=vedirect` the port sends one VE.Direct text-mode block per second on UART1 at 19200 baud, 8N1, as
specified in Victron's VE.Direct Protocol 3.34. Each block ends in a `Checksum` field that makes the sum of all its
bytes 0 mod 256. HEX mode is not implemented.

| field | value |
|---|---|
| `PID` | `pid` key |
| `FW` | firmware version, e.g. `210` for 2.1.0 |
| `SER#` | `FG` plus the last four bytes of the MAC address |
| `V`, `I` | output (battery) voltage in mV and current in mA, EWM-filtered; `I` > 0 while charging |
| `VPV`, `PPV` | input (panel) voltage in mV; power in W, measured on the side with the physical current sensor (output power on boards with an output shunt) |
| `CS` | 0 off, 3 bulk, 4 absorption (CV control or CV hold), 5 float (charge terminated), 252 manual duty (`dc`) |
| `MPPT` | 0 off, 1 voltage or current limited, 2 tracking (MPPT or sweep) |
| `OR` | off reason while the converter is stopped: `0x00000001` input too low, `0x00000010` protection (backoff, temperature, fault inhibits), else 0 |
| `ERR` | always 0 |
| `H19` | total yield, 0.01 kWh |
| `H20`, `H21` | yield today (0.01 kWh) and maximum power today (W) |
| `H22`, `H23` | the same for the most recent stored day |
| `HSDS` | number of stored days, modulo 365 |

The port sends its first block once the sensor filters hold finite values.

## Wrong-adapter guard

A VE.Direct peer either stays silent or sends HEX frames (`:`, uppercase hex digits, `\n`). With `rx_pin` set, the first
received byte outside that set turns TX off and leaves it off until `svc rs extport`. A CAN transceiver echoing TX
trips the guard on the first block. `svc list` shows `refused: rx 0x..` with the offending byte.

The guard cannot detect an adapter that stays silent. Connect only VE.Direct devices or cables to this port.
