---
title: Services
sidebar_position: 11
---

# Services

*Configuration: [`mqtt.conf`](../reference/config/mqtt.md), [`tele.conf`](../reference/config/tele.md), [`ftp.conf`](../reference/config/ftp.md), [`http.conf`](../reference/config/http.md), [`portal.conf`](../reference/config/portal.md), [`telnet.conf`](../reference/config/telnet.md), [`tlscon.conf`](../reference/config/tlscon.md), [`ha.conf`](../reference/config/ha.md), [`lcd.conf`](../reference/config/lcd.md), [`extport.conf`](../reference/config/extport.md), [`scope.conf`](../reference/config/scope.md), [`ble.conf`](../reference/config/ble.md), [`sync.conf`](../reference/config/sync.md), [`wifi.conf`](../reference/config/wifi.md)*

Everything outside the real-time control path runs on core 0: the consoles, Wi-Fi, MQTT, telemetry, file access,
the display and BLE. Most of these subsystems are wrapped as *services* with a common lifecycle, so they can be
started, stopped and inspected at runtime without touching the control loop on core 1.

This page covers how the core-0 side is organised. The [Service architecture](../reference/services.md) reference
documents the `Service` API, the network watchdog and the per-service conf keys in detail.

## Core-0 loop

Arduino's `loop()` runs on core 0 (`CONFIG_ARDUINO_RUNNING_CORE=0`) and calls `loopNetwork_task()` once per
iteration. The function asserts that it runs on core 0 and does its work in a fixed order:

1. **Idle power profile** (`idleProfileTick`): runs first, so a converter start leaves the low-clock profile before
   any long job below.
2. **Serial consoles** (`loopUart`): reads and dispatches UART input, and USB input while a host is connected.
   With a current sensor set up, the self-test fault record, the backflow-switch test and the night current
   re-zero take their step here too.
3. **RT log queue** (`flush_async_uart_log`): formats lines that core 1 queued and writes them to the UART, telnet,
   MQTT and BLE mirrors. At most 32 lines per call; the rest wait for the next iteration.
4. **Deferred calls** (`process_queued_tasks`): runs calls handed over from core 1 and commands queued by the
   telnet and MQTT consoles.
5. **Wi-Fi** (`networkLoopTick`): reconnect, the Wi-Fi-up and Wi-Fi-down edges, the network watchdog and modem
   power save. See [Wi-Fi](#wi-fi).
6. **Service ticks** (`g_services.tickAll()`): one `onTick()` per Running service, in registration order. Then the
   MQTT telemetry stream (`teleMqttTick`), the reboot after a finished BLE OTA, and a 100 ms re-read of a stale
   temperature sensor.
7. **Low-frequency work** (`loopLF`): every 3 s, the sampler and stuck watchdogs, low-frequency control, OTA
   image confirmation, energy metering, the status line and the LED. See [Protection](protection.md).
8. **Yield**: `vTaskDelay(1 ms)`, unless a scope client is attached; the scope pump then blocks for about one tick
   and serves as the yield.

Console commands from telnet and MQTT never run inside the network callback that received them. They are queued and
run in step 4, so a command that tears down its own transport (`svc off mqtt`, `wifi off`, `restart`) does not free
the connection it is executing on.

## Service model

A service (`src/service.h`) wraps one subsystem behind `start()`, `stop()`, `restart()` and a periodic `tick()`. The
concrete class implements `onStart()`, `onStop()` and optionally `onTick()`.

| State | Meaning |
|---|---|
| `Stopped` | Initial state, and the state after `stop()`. A stopped service does not tick. |
| `Running` | `onStart()` returned true. `tick()` calls `onTick()` on every loop iteration. |
| `Failed` | `onStart()` returned false or threw, or `onTick()` threw. `stop()` clears it to `Stopped`. |

`start()`, `stop()` and `tick()` catch every exception, so a misbehaving subsystem cannot take down the network loop.
An exception in `start()` or `tick()` moves the service to `Failed`.

Each service has its own conf file under `/littlefs/conf/`. Two keys there belong to the service layer:

- `enabled` (0/1): start the service at boot. The default comes from the service's constructor.
- `log_level` (`error`, `warn`, `info`): the ESP-IDF log level of the service's tag, which equals its name.

`ServiceManager g_services` is the registry. `setup()` registers every compiled-in service after the initial Wi-Fi
connect attempt, which reads both keys, and then starts the enabled ones. Registration order is tick order.

## Service list

The table lists the services in registration order. Each wrapper lives in its own header next to the module it
wraps; `src/setup.cpp` only registers them.

| Name | Subsystem | Needs Wi-Fi | Enabled by default | Build option | Conf |
|---|---|---|---|---|---|
| `mqtt` | MQTT client: BMS data, console input, log mirror, Home Assistant | yes | yes | `FUGU_WITH_NETW` | [mqtt.conf](../reference/config/mqtt.md) |
| `tele` | InfluxDB telemetry over UDP | yes | no | `FUGU_WITH_NETW` | [tele.conf](../reference/config/tele.md) |
| `ftp` | FTP access to the conf partition | yes | yes | `FUGU_WITH_FTP` | [ftp.conf](../reference/config/ftp.md) |
| `http` | HTTP file endpoint for the conf partition | yes | yes | `FUGU_WITH_HTTP_CONF` (off by default) | [http.conf](../reference/config/http.md) |
| `portal` | Setup Wi-Fi access point with captive DNS and the setup wizard | no | yes | `FUGU_WITH_PORTAL` (off by default) | [portal.conf](../reference/config/portal.md) |
| `telnet` | Telnet console and log sink, port 23 | yes | no | `FUGU_WITH_TELNET` | [telnet.conf](../reference/config/telnet.md) |
| `tlscon` | TLS-PSK console, port 992 | yes | no | `FUGU_WITH_TLS_CONSOLE` (off by default) | [tlscon.conf](../reference/config/tlscon.md) |
| `ha` | BMS values from Home Assistant entities (WebSocket API) | yes | no | `FUGU_WITH_HA_BMS` (off by default) | [ha.conf](../reference/config/ha.md) |
| `lcd` | I²C character display | no | no | always | [lcd.conf](../reference/config/lcd.md) |
| `extport` | External comms port: VE.Direct text output | no | no | `FUGU_WITH_EXTPORT` (off by default) | [extport.conf](../reference/config/extport.md) |
| `scope` | Raw ADC stream over TCP, port 24 | yes | yes | `FUGU_WITH_SCOPE` | [scope.conf](../reference/config/scope.md) |
| `ble` | BLE console (NUS), BLE OTA, BLE telemetry | no | no | `FUGU_WITH_BLE` | [ble.conf](../reference/config/ble.md) |
| `bsync` | [Switching-clock sync](../development/sync/beacon-sync.md) to Wi-Fi beacons | no | no | `FUGU_WITH_BSYNC` (off by default; needs NETW and MCPWM) | [sync.conf](../reference/config/sync.md) |

The build options of the network services (`FUGU_WITH_FTP`, `FUGU_WITH_HTTP_CONF`, `FUGU_WITH_PORTAL`,
`FUGU_WITH_TELNET`, `FUGU_WITH_TLS_CONSOLE`, `FUGU_WITH_HA_BMS`, `FUGU_WITH_SCOPE`) depend on `FUGU_WITH_NETW`.
`bsync` sniffs beacons without associating, so it does not wait for Wi-Fi. See
[Build options](../guide/getting-started/build-options.md) for the Kconfig switches.

### Per-service notes

- **mqtt**: `MqttService` (`src/mqtt/mqtt.*`) is the MQTT module itself. Its `preStart` hook, set in `setup()`, runs
  inside every `onStart()` and wires the charger's BMS subscriptions and the Home Assistant discovery callback. This
  keeps those dependencies out of the MQTT code, and `svc restart mqtt` re-subscribes. A second hook, `tickHook`,
  publishes the Home Assistant power value at most every 3 s. Without a `mqtt.conf` the service runs idle.
- **tele**: `onStart()` loads `tele.conf` and creates a flush task on core 0. `onTick()` only produces points; the
  flush task compresses and sends them. `onStop()` asks the task to stop, waits up to 1 s for it to park between
  two flushes and deletes it there, so no encode or send is cut off with its heap or stack still in use. A task
  that does not park in time is kept, and the next start refuses until it has parked. The flush task
  takes the pmini and tamp scratch memory from RTC fast RAM first, which is not DMA-capable and otherwise unused,
  leaving DMA memory to Wi-Fi and lwIP.
- **telnet**: the connected client is also a log sink; `onStop()` drops the sink before the server stops.
- **ha**: `onStart()` validates `ha.conf`, builds the subscription and starts a task on core 0 that connects,
  authenticates, subscribes and feeds the charger. `onStop()` sets a stop flag and waits up to 8 s for the task to
  close its socket (reads time out after 0.5 s; DNS, connect and handshake steps take longer). A task still running
  after that makes the next `onStart()` fail. A refused token reports `Failed` until `svc rs ha`.
- **lcd**: `onStart()` probes the display; `onTick()` refreshes Vin, Vout, Iin, Iout and temperature.
- **extport**: `onStart()` installs the UART1 driver on the configured pins; `onTick()` checks RX and sends one
  VE.Direct block per second.
- **scope**: the data channel is registered during sensor setup; the service only owns the TCP server and its
  pump. The sampling path reaches the scope through a plain pointer and does not depend on the service layer.

## Wi-Fi

Wi-Fi is a precondition for the network services, not a service itself. `setup()` starts a connect and waits up to
6 s for it before registering services. `startEnabledAtBoot()` then skips network services if Wi-Fi is not up yet, so they
stay `Stopped` rather than fail.

On every loop iteration `networkLoopTick()` handles the transitions:

| Event | Action |
|---|---|
| Wi-Fi comes up | `startEnabledNetworkServices()` starts every enabled network service that is not Running. |
| Wi-Fi up, every 30 s | The network watchdog restarts enabled network services that are `Failed` or `Stopped`. |
| `wifi off` | `stopNetworkServices()` runs while the netif is still valid, then Wi-Fi disconnects. |
| `wifi off <minutes>` expires | Wi-Fi reconnects; services follow on the up edge. |

`wifi off` only sets a flag; the teardown happens in the network loop on the next iteration. Tearing down from
inside the console callback that received the command would free sockets that the command's own reply still uses.
`svc off` persists `enabled = 0`, so the watchdog does not restart a service that was stopped on purpose.

Other Wi-Fi housekeeping in the same function:

- Reconnect attempts run only while the MCU die temperature is below 80 °C and, in a `FUGU_WITH_PORTAL` build, while
  the setup page is not in use. An attempt blocks the network loop for up to 6 s. See [wifi.conf](../reference/config/wifi.md) for network selection.
- After 5 minutes without conversion (below 10 W), the modem switches to maximum power save; it returns to minimum
  power save as soon as conversion resumes.
- The network watchdog also re-initialises a disconnected MQTT client with growing gaps and reboots the device when
  MQTT stays down; it holds both while the broker refuses connections. See
  [Network watchdog](../reference/services.md#network-watchdog).

## BLE

The `ble` service runs the NimBLE NUS console. It is off by default because it exposes the console. It does not need
Wi-Fi, so it remains reachable when Wi-Fi, MQTT or the heap are gone. The device advertises
under its hostname, with `fugu-` prepended if missing; `ble_security` and `ble_passkey` in `ble.conf` select the pairing mode.

`onStop()` aborts a BLE OTA in progress, stops advertising and disconnects the client, but leaves the BLE stack
initialised, because the Arduino BLE wrapper cannot be re-initialised cleanly. Only an `ota <url>` update frees the
stack, and the device then reboots (see [OTA and rollback](ota.md#ota-command)). The controller and the NimBLE host
are pinned to core 0.

The service's `onTick()` drives all BLE traffic:

| Step | Function | Active when |
|---|---|---|
| Console input | `loopConsole` | A client writes to the RX characteristic |
| Console output | `bleTxDrain` | Output is queued; paced by NimBLE buffer availability |
| Firmware upload | `otaBleTick` | A [BLE OTA](../guide/updating/ota-ble.md) transfer is in progress |
| Telemetry stream | `teleBleTick` | `FUGU_WITH_BLE_TELE` build and `tele-ble 1` |
| Telemetry broadcast | `teleAdvTick` | `FUGU_WITH_BLE_ADV` build and `tele.conf::adv_ms` above 0 |
| BMS advert scan | `bmsAdvTick` | `FUGU_WITH_BMS_ADV` build and `ble.conf::bms_adv_key` set |

The telemetry paths and the BMS advert scan therefore stop with the `ble` service. The telemetry stream uses the
binary wire on its own notify characteristic; the broadcast puts a packed snapshot in the advertising data, readable
without a connection. See [GATT layout](../reference/ble/gatt.md).

## Console commands

The `svc` command (alias `service`) manages services from any console. See
[Service commands](../reference/console.md#service-commands).

| Command | Effect |
|---|---|
| `svc` / `svc list` | Name, state, log level, enabled flag and a live detail (client address, `connected`) |
| `svc on <name>` | Persist `enabled = 1` and start |
| `svc off <name>` | Persist `enabled = 0` and stop |
| `svc restart <name>` / `svc rs <name>` | Stop, then start; re-reads the service's own conf keys. Refused while disabled |
| `svc log <name> <error\|warn\|info>` | Set and persist the log level |

`svc on` and `svc off` refuse and leave the service unchanged when the conf file cannot be written.

## Shutdown

`systemRestart()` disables the converter, saves a learned `pv_substrings` count, a pending rect-cal result and the
energy counters, half-closes the telnet connection and waits up to 2 s for the client to close, then calls
`g_services.stopAll()` while Wi-Fi is still up. Stopping MQTT before Wi-Fi drops ends its task cleanly instead of
letting it run into transport errors during the reset.

A restart requested on the real-time core does not run the teardown there, because the network loop on core 0 is
still using the services it stops. `systemRestart()` on the real-time core only blocks converter starts, disables the
converter and queues the rest for the network loop. Other callers run it on their own task: the network loop, or the
OTA watchdog task when an update over Wi-Fi hangs.

The real-time loop resets the chip itself when the network loop has not started the teardown within 5 s, or has not
finished it, including the saves before it, within 20 s. That reset skips ESP-IDF's shutdown handlers
(`esp_restart_noos()`, from IRAM), since they could wait on whatever holds up core 0. A pending restart and a
bootloader copy claim the same flag, so neither starts while the other holds it.

Stopping MQTT starts by closing the client to new work. It clears the token that publishes and MQTT event handlers
check, marks the client disconnected and removes the console log mirror. Each publish and handler counts itself in
before it checks the token, so one that starts later returns without touching the client. The stop then waits up to
1 s for those already running, before any call into the MQTT client: a running publish holds the client's lock, and a
running event handler holds the event loop's lock. When they have finished, the stop publishes the retained `offline`
status, which a disconnected client drops, and frees the client, which stops it with a clean disconnect. Events that
arrive during that stop find the token cleared and change nothing.

A publish or handler can still be running after 1 s, for example a publish of the log replay on connect that waits on
the socket. The stop then makes no call into the client (`publish still in flight, client retired`) and keeps the
client, together with its TLS certificate. A retired client keeps its task and can reconnect under its client ID, but
its events change nothing.

The network loop checks the retired client every second in any service state, and each start of the service checks
it first:

- Once nothing runs in it, the client is freed with the `offline` status. Freeing is synchronous: it waits for the
  client's task, which can span several network waits with no overall deadline. A task stuck inside the client holds
  the network loop there, before the 60 s restart check below. Each free logs how long it took
  (`client closed in N ms`), as a warning above 2 s (`client close took N ms`).
- Until then each start attempt fails instead of starting a second client with the same client ID
  (`previous client still busy, not starting`); a stopped service stays Stopped until such an attempt.
- If the client is still busy after 60 s, the device requests a restart (`retired client busy 60 s, restarting`) once
  the network watchdog would allow its own reboot: more than 5 min after boot, with no flash write or BLE update
  running.
