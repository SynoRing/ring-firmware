"""The release commands of tools/ringfw: version check, image reading, manifest."""
import hashlib
import importlib.machinery
import importlib.util
import json
import struct
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def load_ringfw():
    loader = importlib.machinery.SourceFileLoader("ringfw", str(ROOT / "tools" / "ringfw"))
    spec = importlib.util.spec_from_loader("ringfw", loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def mcuboot_image(version, payload=b"firmware" * 50, header_size=64, protected=b""):
    """A minimal MCUboot image: header, payload, optional protected records, hash record."""
    header = struct.pack("<IIHHIIBBHI", 0x96F3B83D, 0, header_size, len(protected),
                         len(payload), 0, version[0], version[1], version[2], 7)
    body = header.ljust(header_size, b"\0") + payload + protected
    digest = hashlib.sha256(body).digest()
    records = struct.pack("<HH", 0x10, 32) + digest + struct.pack("<HH", 0x22, 4) + b"sign"
    return body + struct.pack("<HH", 0x6907, 4 + len(records)) + records, digest.hex()


@pytest.fixture
def tree(tmp_path, monkeypatch):
    """A stand-in repository and build that ringfw reads instead of this checkout."""
    ringfw = load_ringfw()
    root = tmp_path / "repo"
    (root / "proto").mkdir(parents=True)
    (root / "boards/synoring/ringv4").mkdir(parents=True)
    (root / "proto/synoring.proto").write_text(
        "enum ProtocolVersion { PROTO_UNSPECIFIED = 0; PROTO_VERSION = 10203; }\n")
    (root / "boards/synoring/ringv4/Kconfig.ringv4").write_text(
        'config SYNORING_HW_REV\n\tstring "Ring hardware revision"\n\tdefault "v4"\n')
    build = tmp_path / "build"
    (build / "ring-firmware/zephyr").mkdir(parents=True)
    image, image_hash = mcuboot_image((1, 4, 2))
    (build / "ring-firmware/zephyr/zephyr.signed.bin").write_bytes(image)
    (build / "merged_ringv4_nrf54l15_cpuapp.hex").write_bytes(b":00000001FF\n")
    (build / "dfu_application.zip").write_bytes(b"PK\x05\x06" + bytes(18))
    monkeypatch.setattr(ringfw, "ROOT", root)

    def set_version(extra="", tweak=0, numbers=(1, 4, 2)):
        (root / "VERSION").write_text(
            "VERSION_MAJOR = %d\nVERSION_MINOR = %d\nPATCHLEVEL = %d\n" % numbers
            + "VERSION_TWEAK = %d\nEXTRAVERSION = %s\n" % (tweak, extra))

    set_version()
    return ringfw, build, tmp_path / "dist", set_version, image, image_hash


def release(ringfw, build, out, tag):
    return ringfw.main(["release", "--tag", tag, "--repo", "example/ring", "--build", str(build),
                        "--out", str(out), "--commit", "abc123", "--date", "2030-01-02T03:04:05Z"])


def test_this_checkout_has_a_version_and_a_protocol():
    ringfw = load_ringfw()
    version, numbers = ringfw.read_version()
    assert version.split("-")[0] == "%d.%d.%d" % numbers
    text, wire = ringfw.read_protocol()
    assert wire >= 100 and text == "%d.%d.%d" % (wire // 10000, wire // 100 % 100, wire % 100)
    for board in ringfw.BOARDS:
        assert ringfw.read_hw_revision(board)


def test_tag_must_name_the_version(tree, capsys):
    ringfw, _build, _out, set_version, _image, _hash = tree
    assert ringfw.main(["version"]) == 0
    assert capsys.readouterr().out.strip() == "1.4.2"
    assert ringfw.main(["version", "--tag", "v1.4.2"]) == 0
    for tag in ("1.4.2", "v1.4.3", "v1.4.2-rc1", "v1.4"):
        with pytest.raises(SystemExit) as failure:
            ringfw.main(["version", "--tag", tag])
        assert "expected v1.4.2" in str(failure.value)
    set_version(extra="rc1")
    assert ringfw.main(["version", "--tag", "v1.4.2-rc1"]) == 0
    with pytest.raises(SystemExit):
        ringfw.main(["version", "--tag", "v1.4.2"])
    set_version(tweak=3)
    with pytest.raises(SystemExit) as failure:
        ringfw.main(["version"])
    assert "VERSION_TWEAK" in str(failure.value)


def test_release_writes_the_files_and_a_manifest(tree):
    ringfw, build, out, _set_version, image, image_hash = tree
    assert release(ringfw, build, out, "v1.4.2") == 0
    assert sorted(path.name for path in out.iterdir()) == [
        "manifest.json", "synoring-ringv4-1.4.2-dfu.zip", "synoring-ringv4-1.4.2-full.hex",
        "synoring-ringv4-1.4.2.bin"]
    manifest = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["schema"] == 1
    assert manifest["version"] == "1.4.2" and manifest["tag"] == "v1.4.2"
    assert manifest["prerelease"] is False
    assert manifest["date"] == "2030-01-02T03:04:05Z" and manifest["commit"] == "abc123"
    assert manifest["protocol"] == {"version": "1.2.3", "wire": 10203}
    assert manifest["notes"] == "https://github.com/example/ring/releases/tag/v1.4.2"
    (entry,) = manifest["images"]
    assert entry["board"] == "ringv4" and entry["model"] == "SynoRing"
    assert entry["hw_revisions"] == ["v4"]
    assert entry["ota"] == {
        "file": "synoring-ringv4-1.4.2.bin",
        "url": "https://github.com/example/ring/releases/download/v1.4.2/synoring-ringv4-1.4.2.bin",
        "size": len(image),
        "sha256": hashlib.sha256(image).hexdigest(),
        "image_hash": image_hash,
    }
    for key in ("ota", "full", "dfu_zip"):
        data = (out / entry[key]["file"]).read_bytes()
        assert entry[key]["size"] == len(data)
        assert entry[key]["sha256"] == hashlib.sha256(data).hexdigest()
        assert entry[key]["url"].endswith("/v1.4.2/" + entry[key]["file"])


def test_a_version_with_a_suffix_is_a_prerelease(tree):
    ringfw, build, out, set_version, _image, _hash = tree
    set_version(extra="rc1")
    assert release(ringfw, build, out, "v1.4.2-rc1") == 0
    manifest = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["version"] == "1.4.2-rc1" and manifest["prerelease"] is True
    assert manifest["images"][0]["ota"]["file"] == "synoring-ringv4-1.4.2-rc1.bin"


def test_release_refuses_what_does_not_belong_together(tree):
    ringfw, build, out, set_version, image, _hash = tree
    image_path = build / "ring-firmware/zephyr/zephyr.signed.bin"

    with pytest.raises(SystemExit) as failure:  # the tag names another version
        release(ringfw, build, out, "v1.4.3")
    assert "expected v1.4.2" in str(failure.value)

    set_version(numbers=(1, 5, 0))  # the image was built from another version
    with pytest.raises(SystemExit) as failure:
        release(ringfw, build, out, "v1.5.0")
    assert "is version 1.4.2" in str(failure.value)
    set_version()

    damaged = bytearray(image)
    damaged[100] ^= 0xFF
    image_path.write_bytes(bytes(damaged))
    with pytest.raises(SystemExit) as failure:
        release(ringfw, build, out, "v1.4.2")
    assert "does not match its contents" in str(failure.value)

    image_path.write_bytes(b"not an image at all, just some bytes of text")
    with pytest.raises(SystemExit) as failure:
        release(ringfw, build, out, "v1.4.2")
    assert "not an MCUboot image" in str(failure.value)

    image_path.write_bytes(image)
    (build / "dfu_application.zip").unlink()
    with pytest.raises(SystemExit) as failure:
        release(ringfw, build, out, "v1.4.2")
    assert "missing from the build" in str(failure.value)


def test_image_with_protected_records(tree):
    ringfw = tree[0]
    protected = struct.pack("<HH", 0x6908, 16) + struct.pack("<HHQ", 0x50, 8, 1)
    image, image_hash = mcuboot_image((2, 0, 9), protected=protected)
    assert ringfw.read_image(image) == {"version": (2, 0, 9), "build": 7, "hash": image_hash}
