---
title: TLS heap
sidebar_position: 9.5
description: "Internal heap that TLS connections and an https:// OTA download need, with static and dynamic mbedTLS buffers."
---

# TLS heap

*Configuration: [`CONFIG_FUGU_WITH_HTTPS`](../guide/getting-started/build-options.md#feature-flags), [`mqtt.conf`](../reference/config/mqtt.md#tls), [`tlscon.conf`](../reference/config/tlscon.md)*

These measurements back the TLS settings in [Build options](../guide/getting-started/build-options.md#tls-heap).

## Connection cost

Each TLS connection (an `mqtts://` broker, an `https://` OTA download, a `tlscon` session) allocates its record
buffers from the internal heap. With the default static buffers (16 KB in, 4 KB out), an `mqtts://` connection costs
far more heap than plain MQTT. The figures below were measured on an ESP32-S3 at steady state, as internal heap
free / minimum ever free / largest free block, in bytes:

| mbedTLS buffers                                   | plain MQTT             | `mqtts://`             |
|---------------------------------------------------|------------------------|------------------------|
| static, 16 KB in / 4 KB out (default)             | 40 300 / 37 500 / 29 700 | 29 200 / 19 700 / 8 200  |
| static, 4 KB in / 2 KB out                        | 40 400 / 36 100 / 29 700 | 28 600 / 20 600 / 13 800 |
| `CONFIG_MBEDTLS_DYNAMIC_BUFFER=y`                 | 40 500 / 33 100 / 29 700 | 34 600 / 24 700 / 22 500 |

Dynamic buffers give the smallest steady-state cost, about 6 KB free and 8 KB minimum. Smaller static buffers help
little, because the handshake still needs room for the server's full certificate chain. A broker that fails
verification (wrong `ca_file`) makes the client retry the handshake every few seconds, and each attempt drives the
minimum free heap down to about 9 KB.

An open `tlscon` session costs about 2 KB with dynamic buffers and about 24.6 KB with static buffers. Its handshake
peaks at about 11 KB with dynamic and 29–33.5 KB with static buffers. The service therefore accepts a client only
above about 37.6 KB of free heap and a largest free block of about 16.9 KB with the default static buffers, and above
24 KB of free heap with dynamic buffers.

## Static or dynamic buffers

Static buffers are allocated once per connection and held until it closes. Dynamic buffers are allocated per record
and released after it, so an idle connection holds almost nothing. The cost is fragmentation: every incoming record
needs one contiguous block of about 16.4 KB (`Dynamic Impl: alloc(16749 bytes) failed` when the largest free block is
smaller).

`CONFIG_MBEDTLS_DYNAMIC_BUFFER=y` is the recommended setting for `HTTPS` builds that keep a TLS connection open (an
`mqtts://` broker, `tlscon`). With BLE released for the download, an `https://` OTA works with either setting.

## `https://` OTA

The `ota <url>` command shuts BLE down before the download (see
[OTA over Wi-Fi](../guide/updating/ota-wifi.md#manual-update)). The command takes about 1.9 KB before the release,
and the release then raises the free heap from about 42 800 to 106 300 bytes. Measured on an ESP32-S3 (`HTTPS` and
`tlscon` compiled in, plain MQTT connected, a simulated converter, a 1.86 MB image at 63–67 KB/s, two runs per
setting), internal heap in bytes:

| mbedTLS buffers | before the command, free / largest | after the BLE release, free / largest | after the TLS connect, free | lowest sampled during the download, internal / DMA | result |
|---|---|---|---|---|---|
| static | 44 600–44 700 / 31 700 | 106 200–106 300 / 49 200 | 74 500–74 600 | 61 100–63 200 / 53 300–55 400 | 2 of 2 |
| dynamic | 44 700–44 800 / 31 700 | 106 400 / 49 200 | 96 600 | 65 700–67 700 / 58 000–59 900 | 2 of 2 |

The values after the connect and during the download are samples, taken once the handshake completes and at every
10 % of the download. The heap's minimum over the whole command never falls below about 42 800, its value just
before the release: that bounds the handshake from below but does not measure its peak.

At the sampled points the download holds about 43–45 KB of the heap the release returns with static buffers, and
39–41 KB with dynamic buffers. The largest free block falls from 49 200 to 31 700 bytes during the download, with
static buffers already at the connect.

Firmware that kept BLE running during the download had about 40 KB free and a 29 KB largest block (the time of that
reading was not recorded). There, an `https://` OTA with dynamic buffers failed every time on the 16.4 KB record
buffer, and with static buffers it succeeded only with the MQTT service stopped; with MQTT running, certificate
verification ran out of memory.

The same limits still apply when BLE is kept:

- `ota bootloader <url>` does not release it;
- `ota <url>` keeps it when a connected BLE client does not disconnect within 5 s, or while a failed bootloader update
  blocks restart.

The download verifies the server against the built-in CA bundle and checks its host name. `mqtt.conf` `ca_file`
applies to the broker only, so a server with a certificate from a private CA cannot serve OTA images. The build
disables the P-384 curve (`CONFIG_MBEDTLS_ECP_DP_SECP384R1_ENABLED=n`), which the certificate chain of `github.com`
(and so of release downloads) needs: such URLs fail with `-0x3A00`. `raw.githubusercontent.com` works.

