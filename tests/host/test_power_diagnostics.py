"""Compile production diagnostic code against destructive RC and platform fakes."""
import os
import subprocess
from pathlib import Path

import pytest

from test_touch_save import find_cc

STALE = pytest.mark.skip(reason="host fakes predate the nRF54L15 port (devicetree GPIO and nrfx helpers)")

ROOT = Path(__file__).resolve().parents[2]
# nanopb output of a firmware build; `west build --sysbuild -d build` puts it here.
GENERATED = Path(os.environ.get("SYNORING_PROTO_GEN", ROOT / "build/ring-firmware/proto"))


def nanopb_root():
    """The nanopb runtime sources (pb.h, pb_encode.c, ...); skips the test when not configured."""
    root = os.environ.get("NANOPB_ROOT")
    if not root:
        pytest.skip("NANOPB_ROOT is not set: point it at the nanopb sources "
                    "(modules/lib/nanopb in an nRF Connect SDK tree)")
    return Path(root)


def compile_run(tmp_path, source, extra_sources=(), definitions=(), run_args=()):
    nanopb = nanopb_root()
    cc = find_cc()
    if cc is None:
        pytest.skip("No host C compiler")
    assert (GENERATED / "synoring.pb.h").exists(), "Run west build (canonical nanopb generation) first"
    for name in ("zephyr/kernel.h", "zephyr/init.h", "zephyr/settings/settings.h",
                 "zephyr/sys/printk.h", "zephyr/device.h", "zephyr/drivers/i2c.h",
                 "hal/nrf_power.h", "hal/nrf_gpio.h", "helpers/nrfx_reset_reason.h", "zephyr/sys/reboot.h",
                 "zephyr/sys/poweroff.h", "zephyr/bluetooth/bluetooth.h"):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('#include "power_fake.h"\n', encoding="utf8")
    exe = tmp_path / "diagnostics.exe"
    args = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare"]
    # POSIX errno values absent from Microsoft's CRT but supplied by Zephyr.
    if os.name == "nt":
        args += ["-DESTALE=116", "-DENOBUFS=105"]
    for define in definitions:
        args += ["-D" + define]
    for include in (tmp_path, ROOT / "tests/host", ROOT / "include", GENERATED, GENERATED.parent, nanopb):
        args += ["-I", str(include)]
    args += [str(source), *map(str, extra_sources), "-o", str(exe)]
    subprocess.run(args, check=True)
    result = subprocess.run([str(exe), *run_args], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    print(result.stdout, end="")


@STALE
@pytest.mark.parametrize("no_p1", [False, True])
def test_owner_rc_cache_boot_and_nvs(tmp_path, no_p1):
    compile_run(tmp_path, ROOT / "tests/host/power_diagnostics_test.c",
                [ROOT / "src/power_diagnostics_core.c"], ["TEST_NO_P1"] if no_p1 else [])


def test_status_max_mtu_and_long_read(tmp_path):
    nanopb = nanopb_root()
    compile_run(tmp_path, ROOT / "tests/host/status_transport_test.c", [
        ROOT / "src/status_transport.c", ROOT / "src/proto_io.c", GENERATED / "synoring.pb.c",
        nanopb / "pb_common.c", nanopb / "pb_encode.c", nanopb / "pb_decode.c",
    ])


@STALE
@pytest.mark.parametrize("case", ["safety-persistence", "safety-recovery",
                                 "watchdog-verification", "ldo-history"])
def test_fault_recovery(tmp_path, case):
    compile_run(tmp_path, ROOT / "tests/host/power_diagnostics_test.c",
                [ROOT / "src/power_diagnostics_core.c"], run_args=[case])


@STALE
def test_power_action_outcomes(tmp_path):
    compile_run(tmp_path, ROOT / "tests/host/power_actions_test.c")
