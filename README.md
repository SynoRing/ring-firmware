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
- Optional Qvar (electrostatic charge variation) value per sample from the
  IMU's Qvar channel, at IMU rates up to 240 Hz.
- Touch frames: position along the strip plus per-electrode counts. Touch
  thresholds, sensitivity and a per-electrode sensitivity step and gain are
  adjustable and stored; the baselines can be retaken on command.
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

## Releases

Released firmware is on the
[releases page](https://github.com/SynoRing/ring-firmware/releases). A release
carries, for each board:

| File | Contents |
| --- | --- |
| `synoring-<board>-<version>.bin` | Application image for update over BLE |
| `synoring-<board>-<version>-full.hex` | Bootloader + application, for a debug probe |
| `synoring-<board>-<version>-dfu.zip` | The update image packaged for nRF tools |
| `manifest.json` | Describes the files above, for updaters |

### The manifest

The manifest of the latest release is always at

```
https://github.com/SynoRing/ring-firmware/releases/latest/download/manifest.json
```

Pre-releases (a version with a suffix, such as `0.3.0-rc1`) are never the
latest release.

```json
{
  "schema": 1,
  "version": "0.2.0",
  "tag": "v0.2.0",
  "prerelease": false,
  "date": "2027-01-01T00:00:00Z",
  "commit": "<git commit the release was built from>",
  "protocol": { "version": "0.1.1", "wire": 101 },
  "notes": "https://github.com/SynoRing/ring-firmware/releases/tag/v0.2.0",
  "images": [
    {
      "board": "ringv4",
      "model": "SynoRing",
      "hw_revisions": ["v4"],
      "ota": { "file": "...", "url": "https://...", "size": 270978, "sha256": "...", "image_hash": "..." },
      "full": { "file": "...", "url": "https://...", "size": 828155, "sha256": "..." },
      "dfu_zip": { "file": "...", "url": "https://...", "size": 271763, "sha256": "..." }
    }
  ]
}
```

- `version` is what a ring running this release reports as
  `DeviceInfo.fw_version`; `protocol.wire` is its `DeviceInfo.proto_version`.
- An image is for a ring whose `DeviceInfo.model` equals `model` and whose
  `DeviceInfo.hw_revision` is listed in `hw_revisions`.
- `sha256` is the SHA-256 of the file. `image_hash` is the hash MCUboot keeps
  for the image, which the ring reports for each image slot: after an update,
  the active slot of the ring has this hash.
- `schema` grows by one when a change could break a reader. Readers ignore
  fields they do not know and stop at a `schema` they do not know.

### Updating a ring from an application

1. Fetch the manifest and take the entry of `images` that matches the ring's
   `model` and `hw_revision`. No entry: this release is not for that ring.
2. Offer the update when `version` is newer than the ring's `fw_version`, and
   only when the application speaks `protocol.wire` (the SDKs accept every
   protocol version with the same major and minor number as their own).
3. Download `ota.url` and check `ota.size` and `ota.sha256` before sending
   anything to the ring.
4. Upload the file to the ring over MCUmgr SMP (image upload, mark for test,
   reset), as `synosdk ota` does. Keep the ring on its charger meanwhile.
5. Reconnect. The update is complete when the ring reports `version`; the new
   image confirms itself once it runs, and MCUboot returns to the previous
   image when it does not.

GitHub serves release files without CORS headers, so a web page cannot fetch
them directly: download them from a native process (in Electron, the main
process) or through a server of your own.

### Cutting a release

1. Set `VERSION` to the version to release, with an empty `EXTRAVERSION` (or
   a suffix such as `rc1` for a pre-release), and commit.
2. Tag that commit `v<version>` and push the tag:
   `git tag v0.2.0 && git push origin v0.2.0`.
3. The release workflow checks that the tag names the version in `VERSION`,
   runs CI, and publishes the release with its files and manifest.
4. Afterwards move `VERSION` on, for example to `0.3.0` with `EXTRAVERSION`
   `dev`, so that builds from `main` are not mistaken for the release.

`tools/ringfw release` writes the same files and manifest from a local build.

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
| `ringfw version` | Prints the version in `VERSION`; `--tag v0.2.0` fails unless the tag names it |
| `ringfw release` | Names a build's files for a release and writes `manifest.json` |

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

## License

Apache-2.0, see [LICENSE](LICENSE).

The build links Nordic Semiconductor's SoftDevice Controller and MPSL, which
are distributed as binaries under Nordic's own license and may only be used on
Nordic devices. Zephyr and MCUboot are Apache-2.0.
