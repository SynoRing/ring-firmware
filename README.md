# SynoRing ring firmware

Firmware for the SynoRing developer ring: a BLE peripheral that streams IMU
data, on-device orientation and capacitive touch, built on the
[nRF Connect SDK](https://www.nordicsemi.com/Products/Development-software/nRF-Connect-SDK)
(Zephyr).

Host SDKs (Python, C++) and the wire protocol live in
[SynoRing/sdk](https://github.com/SynoRing/sdk). The protocol specification is
[`proto/PROTOCOL.md`](https://github.com/SynoRing/sdk/blob/main/proto/PROTOCOL.md)
there; `proto/` in this repository is a copy pinned to an SDK release (see
[Protocol](#protocol)).

## Hardware

One board is supported: `ringv4/nrf54l15/cpuapp`.

| Part | Role |
| --- | --- |
| nRF54L15 (WLCSP) | MCU and BLE radio |
| LSM6DSV16BX | 6-axis IMU with on-chip sensor fusion, on its own I2C bus (400 kHz) |
| CY8CMBR3108 | Capacitive touch controller, 6 electrodes |
| BQ25155 | Charger, power path and battery ADC |

## What it does

- IMU stream at 30, 60, 120, 240, 480 or 960 Hz with selectable full scale,
  timestamped on the device clock.
- Optional orientation quaternion per sample from the IMU's 6-axis fusion
  (accelerometer + gyroscope, no magnetometer: heading is relative and
  drifts). Up to 480 Hz; at 960 Hz each value covers two samples.
- Touch frames: position along the strip plus per-electrode counts.
- Stream profiles for low latency, loss-free recording, or a caller-defined
  link, including a motion gate that pauses the stream while the ring rests.
- Clock synchronization, device naming, battery and charger status.
- Standby with wake on touch, motion or charger; ship mode.
- Firmware update over BLE (MCUboot + MCUmgr SMP).

## Security: this is developer firmware

The default configuration is open on purpose, so that you can build and flash
your own firmware. That has consequences you should know before using it
outside a lab:

- Images are signed with **MCUboot's default development key**, whose private
  half ships with the MCUboot sources. The signature does not stop anyone from
  building an image the bootloader accepts.
- The BLE link is **not paired or encrypted**, and firmware update over BLE is
  **not authenticated**. Any BLE host in range can connect to a ring that is
  not currently connected, read its data, send commands and install firmware.
- The **debug port is left unlocked**.

The ring accepts one connection at a time, so a ring connected to its own
host cannot be reached by a second one.

## Build

Requirements: nRF Connect SDK **v3.3.1** with its toolchain. The board
definition is in this repository, so point `BOARD_ROOT` at it.

```sh
# from an nRF Connect SDK v3.3.1 shell (west and the toolchain on PATH)
west build --sysbuild -b ringv4/nrf54l15/cpuapp -d build /path/to/ring-firmware \
    -- -DBOARD_ROOT=/path/to/ring-firmware
```

Outputs in `build/` (the application directory is named after the source
directory, `ring-firmware` here):

| File | Use |
| --- | --- |
| `merged_ringv4_nrf54l15_cpuapp.hex` | Bootloader + application, for a debug probe |
| `ring-firmware/zephyr/zephyr.signed.bin` | Application image for BLE update |
| `dfu_application.zip` | The same image packaged for nRF tools |

## Flash with a debug probe

With a CMSIS-DAP probe and pyOCD (the `nrf54l` target needs pyOCD 0.42 or
newer):

```sh
west flash -r pyocd -d build
```

A J-Link works through the default `nrfutil` or `jlink` runners.

## Update over BLE

With the Python SDK (`pip install "synosdk[ota]"`):

```sh
synosdk ota build/ring-firmware/zephyr/zephyr.signed.bin
```

Any MCUmgr client that speaks SMP over BLE works as well. The ring swaps
images on the next reset and reverts if the new image is not confirmed.

## Protocol

`proto/synoring.proto` and `proto/synoring.options` are copied from
[SynoRing/sdk](https://github.com/SynoRing/sdk) and must not be edited here:
change the protocol in the SDK repository, then run
`tools/ringfw sync-proto <path-to-sdk-checkout>` and commit the result. CI fails
if the copy differs from the SDK revision named in `proto/SDK_REF` (a tag, or
`main` between releases).

## Developer tools

`tools/ringfw` is a small command-line tool for working on the firmware
(`python tools/ringfw ...` on Windows):

| Command | Does |
| --- | --- |
| `ringfw log` | Follows the ring's log over SWD until Ctrl+C, across reboots and power drops. `--key` keeps only the lines that tell a boot's story, `--save FILE` also writes them to a file |
| `ringfw capture` | Captures the log for a fixed time, locating it through the linker map of the image on the ring; `--touch-debug` turns on the touch controller's diagnostics meanwhile |
| `ringfw sync-proto <sdk>` | Copies `proto/` from an SDK checkout; `--check` only compares |

`log` and `capture` need a CMSIS-DAP probe and pyOCD 0.42 or newer. They
attach without resetting or halting the ring.

## Tests

Host tests compile parts of the firmware with a host C compiler and run them
against fakes:

```sh
python -m pytest tests/host
```

Tests that need the generated protobuf code look for it in
`build/ring-firmware/proto` (set `SYNORING_PROTO_GEN` to override) and need
`NANOPB_ROOT` to point at `modules/lib/nanopb` of the nRF Connect SDK.

## Hardware validation status

The following were added for the first public release and build cleanly, but
have **not yet been exercised on a ring**:

- 480 Hz and 960 Hz sample rates, which read the IMU FIFO in one burst.
- Orientation output (on-chip fusion enable, FIFO layout, axis convention,
  convergence time, heading drift, added supply current).
- The advertising layout with the service UUID in the advertising packet and
  the name in the scan response.

Everything else is unchanged from firmware that has been running on rings.

## License

Apache-2.0, see [LICENSE](LICENSE).

The build links Nordic Semiconductor's SoftDevice Controller and MPSL, which
are distributed as binaries under Nordic's own license and may only be used on
Nordic devices. Zephyr and MCUboot are Apache-2.0.
