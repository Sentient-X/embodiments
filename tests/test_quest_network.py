"""The Quest network driver reads what a real headset prints, without a headset."""

import os
import shutil
import subprocess
from pathlib import Path

import pytest

from sx_embodiments.quest_capture import QuestUnavailableError
from sx_embodiments.quest_network import (
    CAPTURE_PACKAGES,
    AdbHeadset,
    QuestNetwork,
    Transport,
    parse_adb_devices,
    parse_ping,
    parse_take_age,
    parse_wifi_info,
)

# A Quest 3S on the floor (2026-11-26, Rig 17 on router 1's 5 GHz radio).
JOINED = (
    'mWifiInfo SSID: "Robotics_5G", BSSID: 76:7f:f0:57:ee:44, MAC: 2c:26:17:aa:bb:cc, '
    "IP: /192.168.0.217, Security type: 2, Supplicant state: COMPLETED, Wi-Fi standard: 11ax, "
    "RSSI: -41, Link speed: 1201Mbps, Tx Link speed: 1201Mbps, Max Supported Tx Link speed: "
    "1201Mbps, Rx Link speed: 1080Mbps, Max Supported Rx Link speed: 1201Mbps, Frequency: "
    "5180MHz, Net ID: 3, Metered hint: false, score: 60, isUsable: true"
)
GONE = (
    "mWifiInfo SSID: <unknown ssid>, BSSID: <none>, MAC: 2c:26:17:aa:bb:cc, IP: null, "
    "Security type: -1, Supplicant state: DISCONNECTED, Wi-Fi standard: legacy, RSSI: -127, "
    "Link speed: -1Mbps, Tx Link speed: -1Mbps, Rx Link speed: -1Mbps, Frequency: -1MHz, "
    "Net ID: -1"
)


def test_adb_devices_keeps_ready_headsets_and_tells_wifi_from_usb() -> None:
    text = (
        "List of devices attached\n"
        "192.168.0.217:5555     device product:eureka model:Quest_3S device:eureka transport_id:4\n"
        "3487C10J2S0LDW         device usb:1-2 product:eureka model:Quest_3S transport_id:7\n"
        "192.168.0.221:5555     offline transport_id:5\n"
        "340YC10GBL0P7T         unauthorized usb:1-3 transport_id:8\n"
        "\n"
    )
    assert parse_adb_devices(text) == [
        AdbHeadset("192.168.0.217:5555", Transport.WIFI, "192.168.0.217:5555"),
        AdbHeadset("3487C10J2S0LDW", Transport.USB, None),
    ]


def test_wifi_info_reads_the_joined_link() -> None:
    wifi = parse_wifi_info("some header\n" + JOINED + "\n")
    assert wifi.connected
    assert wifi.ssid == "Robotics_5G"
    assert wifi.bssid == "76:7f:f0:57:ee:44"
    assert wifi.signal_dbm == -41
    assert wifi.link_mbit_s == 1201.0
    assert wifi.frequency_mhz == 5180


def test_wifi_info_reads_android_unknowns_as_absent() -> None:
    wifi = parse_wifi_info(GONE)
    assert not wifi.connected
    assert (wifi.ssid, wifi.bssid, wifi.signal_dbm, wifi.link_mbit_s, wifi.frequency_mhz) == (
        None,
        None,
        None,
        None,
        None,
    )


def test_wifi_info_without_the_line_is_unavailable() -> None:
    with pytest.raises(QuestUnavailableError):
        parse_wifi_info("Wi-Fi is disabled\n")


def test_ping_summary_gives_loss_and_mean_round_trip() -> None:
    text = (
        "PING 192.168.0.222 (192.168.0.222) 56(84) bytes of data.\n"
        "64 bytes from 192.168.0.222: icmp_seq=1 ttl=64 time=3.12 ms\n"
        "\n--- 192.168.0.222 ping statistics ---\n"
        "5 packets transmitted, 4 received, 20% packet loss, time 4006ms\n"
        "rtt min/avg/max/mdev = 3.120/8.442/21.003/7.113 ms\n"
    )
    result = parse_ping(text)
    assert result.loss == pytest.approx(0.2)
    assert result.rtt_ms == pytest.approx(8.442)


def test_ping_with_nothing_back_is_all_lost() -> None:
    text = (
        "--- 192.168.0.222 ping statistics ---\n"
        "10 packets transmitted, 0 received, 100% packet loss, time 9213ms\n"
    )
    assert parse_ping(text).loss == 1.0
    assert parse_ping(text).rtt_ms is None
    assert parse_ping("ping: unknown host nas\n").loss == 1.0


def test_take_age_is_the_headset_clock_less_the_newest_write_in_any_capture_app() -> None:
    oqc, unity = "com.samusynth.OpenQuestCapture", "io.sentientx.capture.quest"
    assert parse_take_age(f"1764590000\n{oqc} 1764589998 0 0\n") == 2.0
    # The take is in the other capture app's folder: it still counts.
    assert parse_take_age(f"1764590000\n{oqc} 1764500000 0 0\n{unity} 1764589999 0 0\n") == 1.0


@pytest.mark.parametrize(
    "said",
    [
        "",  # nothing at all
        "1764590000\n",  # no capture app's files folder: nobody can tell
        "1764590000\ncom.samusynth.OpenQuestCapture 1 124\n",  # nothing was read
        "1764590000\ncom.samusynth.OpenQuestCapture stat: missing\n",
        "1764590000\ncom.samusynth.OpenQuestCapture 1764589998\n",  # no exits
        "1764590000\ncom.example.other 1764589998 0 0\n",
        "soon\ncom.samusynth.OpenQuestCapture 1764589998 0 0\n",
        # Read only in part: an old number beside a failed find or xargs is never an answer.
        "1764590000\ncom.samusynth.OpenQuestCapture 1000000000 1 0\n",  # a folder unread
        "1764590000\ncom.samusynth.OpenQuestCapture 1000000000 0 123\n",  # a stat failed
        "1764590000\ncom.samusynth.OpenQuestCapture 1000000000 0 124\n",  # a batch aborted
        "1764590000\ncom.samusynth.OpenQuestCapture 1000000000 0 125\n",  # a batch killed
    ],
)
def test_a_take_that_cannot_be_read_is_never_idle(said: str) -> None:
    with pytest.raises(QuestUnavailableError):
        parse_take_age(said)


def test_take_age_reads_every_file_however_many_the_headset_holds() -> None:
    # The Quest's toybox `find -exec ... {} +` fails past its argument limit and reads only the
    # first batch (Rig 12, 2026-12-02: 452 of 20 019 entries, a recording headset read as idle).
    # Paths go through `xargs -0`, which splits them.
    from sx_embodiments.quest_network import _TAKE_AGE  # pyright: ignore[reportPrivateUsage]

    assert "-exec" not in _TAKE_AGE
    assert _TAKE_AGE.count("-print0") == _TAKE_AGE.count("xargs -0 stat -c %Y") == len(
        CAPTURE_PACKAGES
    )


def _gnu_stat() -> str | None:
    """A `stat -c` like the headset's toybox one: GNU stat, or Homebrew's `gstat` on a Mac."""
    for name in ("stat", "gstat"):
        path = shutil.which(name)
        if path and subprocess.run([path, "-c", "%Y", "."], capture_output=True).returncode == 0:
            return path
    return None


def _old_take_tree(root: Path, entries: int) -> Path:
    """A capture app's files folder of `entries` old files; returns the one that sorts last."""
    files = root / "com.samusynth.OpenQuestCapture" / "files"
    take = files / "20261119_110631"
    take.mkdir(parents=True)
    paths = [take / f"chunk_{n:05d}.bin" for n in range(entries)]
    for path in paths:
        path.touch()
    for path in [*paths, take, files]:
        os.utime(path, (1_000_000_000, 1_000_000_000))
    return paths[-1]


def _run_take_age(root: Path, bin_dir: Path) -> str:
    from sx_embodiments.quest_network import _TAKE_AGE  # pyright: ignore[reportPrivateUsage]

    command = _TAKE_AGE.replace("/sdcard/Android/data", str(root))
    env = {**os.environ, "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}"}
    # The headset's `adb shell` is mksh; bash has the same PIPESTATUS.
    return subprocess.run(
        ["bash", "-c", command], capture_output=True, text=True, check=True, env=env
    ).stdout


@pytest.mark.skipif(_gnu_stat() is None, reason="needs a `stat -c` (GNU or gstat), as on the headset")
def test_take_age_finds_a_write_deep_in_thousands_of_files(tmp_path: Path) -> None:
    # The newest write is an append to a file late in the walk, with every folder's mtime old:
    # an answer from any first batch, or from the folders alone, reads hours idle.
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "stat").symlink_to(str(_gnu_stat()))
    last = _old_take_tree(tmp_path / "data", 3000)
    with last.open("a") as handle:
        handle.write("pose\n")
    assert parse_take_age(_run_take_age(tmp_path / "data", bin_dir)) < 60


@pytest.mark.skipif(_gnu_stat() is None, reason="needs a `stat -c` (GNU or gstat), as on the headset")
def test_a_stat_batch_that_dies_is_never_read_as_idle(tmp_path: Path) -> None:
    # Every file is old, so a partial read would say "idle for years". The shim answers its
    # batch and then exits 255, as a dying stat does: xargs aborts the rest, and the read must
    # refuse instead of passing on what the first batch said.
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "stat").write_text(f'#!/bin/sh\n"{_gnu_stat()}" "$@"\nexit 255\n')
    (bin_dir / "stat").chmod(0o755)
    _old_take_tree(tmp_path / "data", 3000)
    with pytest.raises(QuestUnavailableError, match="read only in part"):
        parse_take_age(_run_take_age(tmp_path / "data", bin_dir))


class Adb:
    """A headset's adb as a script of answers; records what was asked."""

    def __init__(self, answers: dict[str, list[object]]) -> None:
        self.answers = answers
        self.asked: list[str] = []

    def __call__(self, quest: QuestNetwork, *args: str, timeout: float = 0.0) -> str:
        key = " ".join(args)
        self.asked.append(key)
        for prefix, queue in self.answers.items():
            if key.startswith(prefix) and queue:
                answer = queue.pop(0) if len(queue) > 1 else queue[0]
                if isinstance(answer, Exception):
                    raise answer
                return str(answer)
        raise AssertionError(f"unexpected adb {key}")


def test_wifi_off_and_on_runs_only_over_usb_and_always_turns_it_back_on(monkeypatch) -> None:
    monkeypatch.setattr("sx_embodiments.quest_network.time.sleep", lambda _s: None)
    over_wifi = QuestNetwork("192.168.0.217:5555")
    adb = Adb({})
    monkeypatch.setattr(
        QuestNetwork, "_adb", lambda self, *a, timeout=0.0: adb(self, *a, timeout=timeout)
    )
    with pytest.raises(QuestUnavailableError):
        over_wifi.reconnect_wifi()
    assert adb.asked == []

    adb = Adb(
        {
            "shell dumpsys wifi": [JOINED],
            "shell svc wifi disable": [QuestUnavailableError("adb: device offline")],
            "shell svc wifi enable": ["ok"],
        }
    )
    monkeypatch.setattr(
        QuestNetwork, "_adb", lambda self, *a, timeout=0.0: adb(self, *a, timeout=timeout)
    )
    done = QuestNetwork("2G0YC5ZG8L05ZM").reconnect_wifi()
    assert done.error is not None and done.after is not None and done.after.connected
    assert "shell svc wifi enable" in adb.asked


def test_a_restart_is_judged_by_the_uptime_not_the_exit_code(monkeypatch) -> None:
    monkeypatch.setattr("sx_embodiments.quest_network.time.sleep", lambda _s: None)
    adb = Adb(
        {
            "shell cat /proc/uptime": ["5000.0 100.0", QuestUnavailableError("gone"), "12.5 1.0"],
            "reboot": [QuestUnavailableError("adb: device offline")],
        }
    )
    monkeypatch.setattr(
        QuestNetwork, "_adb", lambda self, *a, timeout=0.0: adb(self, *a, timeout=timeout)
    )
    done = QuestNetwork("2G0YC5ZG8L05ZM").reboot()
    assert done.restarted and done.back and done.error == "adb: device offline"


def test_ping_refuses_anything_but_a_plain_host() -> None:
    with pytest.raises(ValueError):
        QuestNetwork("192.168.0.217:5555").ping("nas; reboot")
