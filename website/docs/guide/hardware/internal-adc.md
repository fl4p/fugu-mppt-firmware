---
title: "Internal ADC"
sidebar_position: 3
description: "Using the ESP32 internal ADC instead of an ADS1x15: wiring, configuration and limits."
---

# Internal ADC

The ESP32's own ADC1 can replace the external ADS1015/ADS1115 on the original Fugu board. The firmware samples it
continuously and averages the samples, which removes most of the noise that single `analogRead()` calls show, and
applies the ESP-IDF calibration for linearity.

## Wiring

*This applies to the original fugu PCB design with either ESP32 or ESP32-S3*

To use the internal ADC1 of the ESP32/ESP32-S3, omit or remove the ADS1015 or ADS1115 (U10) and the ALERT 10k pull-up
resistor (R31) next to it. Then use thin cables or isolated copper wire to connect the analog signals directly with
the ESP32 chip.

### ESP32-S3-WROOM-1

```
A2 (solar current) ---> GPIO4 (ADC1_CHANNEL_3)
A3 (solar voltage) ---> GPIO5 (ADC1_CHANNEL_4)
A4 (bat voltage)   ---> GPIO6 (ADC1_CHANNEL_5) (originally ADC-ALERT)
```

### ESP32-WROOM-32

```
A2 (solar current) ---> GPIO36 / SENSOR_VP (ADC1_CHANNEL_0)
A3 (solar voltage) ---> GPIO34 (ADC1_CHANNEL_6) (originally ADC-ALERT)
A4 (bat voltage)   ---> GPIO39 / SENSOR_VN (ADC1_CHANNEL_3) 
```

## Configuration

Select the internal ADC explicitly in `sensor.conf` (`adc = esp32adc1` for all channels, or `<side>_adc = esp32adc1`
per channel, see the [bare ESP32-S3 example](../../reference/config/examples.md#bare-esp32-s3-example)).
`config/fugu1/fugu_int_adc` is a complete profile for the ESP32 wiring above. If the configured ADC fails to
initialise, sensor setup fails. There is no automatic fallback.

`sensor.conf::esp32adc1_sr` and `esp32adc1_avg` set the continuous sampling rate and the averaging; the shipped
profiles mostly use 22000 Hz and 32. The rate is shared by all channels, so with three channels at the ESP32-S3
maximum of 83.3 kHz each channel gets about 868 samples/s.

The firmware picks one attenuation for all channels from the highest voltage any channel can see at its pin.
Setup fails when a channel's highest pin voltage exceeds 3.548 V, and it logs a warning above 2.87 V: choose the
dividers so the pin stays below that at the channel's `limits.conf` maximum.

## Further reading

- [Internal ADC internals](../../internals/internal-adc.md): linearity and noise, attenuation and calibration,
  sampling patterns with an NTC channel, measured rates and latency.
- [`sensor.conf`](../../reference/config/sensor.md): every ADC key, including the optional INL, gain and offset
  corrections.
- [Sensors](../../internals/sensors.md) and [Supported boards](supported-boards.md).
