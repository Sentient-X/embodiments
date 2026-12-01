"""A Quest headset on the floor's network, read and acted on over adb.

The sibling of `quest_capture.QuestLink`: the same `adb` program, the same refusal
(`QuestUnavailableError`). `QuestLink` drives the capture app; this driver reads what the
headset's OS says about its Wi-Fi, its path to a host on the LAN and whether a take is being
written now, and carries the two network actions a floor watcher may run on it (reconnect its
Wi-Fi, reboot it). Every read is safe on a worn headset in the middle of a take: nothing is
launched, stopped or relaunched. The actions are not; whoever calls them checks
`take_written_within` first.

The parsers are pure and take the text the headset prints, so they are tested without one.
"""

from __future__ import annotations

import re
import statistics
import subprocess
import time
from dataclasses import dataclass
from enum import StrEnum
from typing import Final

from sx_embodiments.quest_capture import ADB_TIMEOUT_S, QUEST_FILES_DIR, QuestUnavailableError

#: How long a `ping` from the headset may take in all.
PING_TIMEOUT_S: Final = 20.0
#: How long a reconnected headset may take to rejoin and answer adb again.
REJOIN_TIMEOUT_S: Final = 60.0
#: How long Wi-Fi stays off during a reconnect.
WIFI_OFF_S: Final = 3
_TAKE_FOLDER: Final = re.compile(r"^\d{8}_\d{6}$")
_ADDRESS: Final = re.compile(r"^(?P<host>[0-9.]+):(?P<port>\d+)$")


class Transport(StrEnum):
    """How adb holds the headset."""

    USB = "usb"
    WIFI = "wifi"


@dataclass(frozen=True, slots=True)
class AdbHeadset:
    """One headset `adb devices -l` lists as ready (state `device`)."""

    serial: str
    transport: Transport
    #: `ip:port` for a Wi-Fi headset; None on USB.
    address: str | None


@dataclass(frozen=True, slots=True)
class QuestWifi:
    """The headset's Wi-Fi link as its OS says it (`dumpsys wifi`, `mWifiInfo`). A field the OS
    did not say, or said as its own "unknown" value, is None."""

    connected: bool
    ssid: str | None
    bssid: str | None
    signal_dbm: int | None
    link_mbit_s: float | None
    frequency_mhz: int | None


@dataclass(frozen=True, slots=True)
class PingResult:
    """Pings from the headset to a host: the share lost (0 to 1) and the mean round trip of
    those answered (None when none were)."""

    loss: float
    rtt_ms: float | None


@dataclass(frozen=True, slots=True)
class WifiReconnect:
    """What a Wi-Fi reconnect read before and after. `after` is None when the headset did not
    answer adb again within `REJOIN_TIMEOUT_S`."""

    before: QuestWifi
    after: QuestWifi | None


def parse_adb_devices(text: str) -> list[AdbHeadset]:
    """The ready devices of `adb devices -l`; an `offline` or `unauthorized` one is left out
    (adb cannot reach it). A serial of the form `ip:port` is a Wi-Fi device."""
    found: list[AdbHeadset] = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 2 or parts[1] != "device" or line.startswith("List of devices"):
            continue
        serial = parts[0]
        if _ADDRESS.match(serial):
            found.append(AdbHeadset(serial=serial, transport=Transport.WIFI, address=serial))
        else:
            found.append(AdbHeadset(serial=serial, transport=Transport.USB, address=None))
    return found


def _wifi_field(line: str, name: str) -> str | None:
    match = re.search(rf"(?:^|[,\s]){re.escape(name)}: ([^,]*)", line)
    if match is None:
        return None
    value = match.group(1).strip().strip('"')
    return value or None


def parse_wifi_info(text: str) -> QuestWifi:
    """The `mWifiInfo` line of `dumpsys wifi`. Android writes, for example:

    ``mWifiInfo SSID: "Robotics_5G", BSSID: 76:7f:f0:57:ee:44, MAC: ..., Supplicant state:
    COMPLETED, Wi-Fi standard: 11ax, RSSI: -41, Link speed: 1201Mbps, Tx Link speed: 1201Mbps,
    Max Supported Tx Link speed: 1201Mbps, Rx Link speed: 1080Mbps, ..., Frequency: 5180MHz, ...``

    A disconnected headset says `<unknown ssid>`, BSSID `<none>` or `02:00:00:00:00:00`, RSSI
    -127 and link speed -1: those read as None.
    """
    line = next((row for row in text.splitlines() if "mWifiInfo" in row), "")
    if not line:
        raise QuestUnavailableError("dumpsys wifi printed no mWifiInfo line")
    ssid = _wifi_field(line, "SSID")
    if ssid is not None and ssid.startswith("<"):
        ssid = None
    bssid = _wifi_field(line, "BSSID")
    if bssid is not None and (bssid.startswith("<") or bssid == "02:00:00:00:00:00"):
        bssid = None
    rssi_text = _wifi_field(line, "RSSI")
    signal: int | None = None
    if rssi_text is not None and re.fullmatch(r"-?\d+", rssi_text):
        value = int(rssi_text)
        signal = value if -127 < value <= 0 else None
    link: float | None = None
    link_text = _wifi_field(line, "Link speed")
    if link_text is not None:
        match = re.fullmatch(r"(-?\d+(?:\.\d+)?)\s*Mbps", link_text)
        if match is not None and float(match.group(1)) >= 0:
            link = float(match.group(1))
    frequency: int | None = None
    frequency_text = _wifi_field(line, "Frequency")
    if frequency_text is not None:
        match = re.fullmatch(r"(\d+)\s*MHz", frequency_text)
        if match is not None and int(match.group(1)) > 0:
            frequency = int(match.group(1))
    state = _wifi_field(line, "Supplicant state")
    connected = bssid is not None and (state is None or state == "COMPLETED")
    return QuestWifi(
        connected=connected,
        ssid=ssid,
        bssid=bssid,
        signal_dbm=signal,
        link_mbit_s=link,
        frequency_mhz=frequency,
    )


def parse_ping(text: str) -> PingResult:
    """Toybox `ping` on the headset. Its summary is, for example:

    ``5 packets transmitted, 4 received, 20% packet loss, time 4006ms``
    ``rtt min/avg/max/mdev = 3.120/8.442/21.003/7.113 ms``

    With no summary (the command could not resolve or send), everything was lost.
    """
    loss = 1.0
    transmitted = re.search(r"(\d+) packets transmitted, (\d+) (?:packets )?received", text)
    if transmitted is not None:
        sent, got = int(transmitted.group(1)), int(transmitted.group(2))
        loss = 1.0 if sent == 0 else max(0.0, min(1.0, (sent - got) / sent))
    rtt: float | None = None
    average = re.search(r"= [\d.]+/([\d.]+)/[\d.]+", text)
    if average is not None and loss < 1.0:
        rtt = float(average.group(1))
    elif loss < 1.0:
        times = [float(value) for value in re.findall(r"time=([\d.]+) ?ms", text)]
        rtt = statistics.fmean(times) if times else None
    return PingResult(loss=loss, rtt_ms=rtt)


def parse_take_age(text: str) -> float | None:
    """Seconds since the newest take folder was last written, from `_TAKE_AGE`'s output: the
    headset's clock now, then the newest folder's name and the newest mtime in it. None when
    the headset holds no take folder."""
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if len(lines) < 3 or not _TAKE_FOLDER.match(lines[1]):
        return None
    try:
        now, written = int(lines[0]), int(lines[2])
    except ValueError as error:
        raise QuestUnavailableError(f"unreadable take times: {lines!r}") from error
    return float(max(0, now - written))


#: The newest `yyyyMMdd_HHmmss` take folder of the capture app and the newest mtime of any
#: file in it, both on the headset's own clock (`headset-device` skill, recording watch).
_TAKE_AGE: Final = (
    f"date +%s; d=$(ls -1 {QUEST_FILES_DIR} 2>/dev/null | grep -E '^[0-9]{{8}}_[0-9]{{6}}$' "
    f'| sort | tail -1); [ -n "$d" ] || exit 0; echo $d; '
    f"find {QUEST_FILES_DIR}/$d -type f -exec stat -c %Y {{}} + | sort -n | tail -1"
)


class QuestNetwork:
    """One headset adb holds (`serial`: its USB serial or its `ip:port`)."""

    def __init__(self, serial: str) -> None:
        self._serial = serial

    @property
    def serial(self) -> str:
        return self._serial

    def _adb(self, *args: str, timeout: float = ADB_TIMEOUT_S) -> str:
        command = ["adb", "-s", self._serial, *args]
        try:
            result = subprocess.run(
                command, capture_output=True, text=True, timeout=timeout, check=False
            )
        except FileNotFoundError as exc:
            raise QuestUnavailableError("adb is not installed on this computer") from exc
        except subprocess.TimeoutExpired as exc:
            raise QuestUnavailableError(f"adb timed out: {' '.join(args)}") from exc
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip()
            raise QuestUnavailableError(f"adb {' '.join(args)} failed: {detail}")
        return result.stdout

    def device_serial(self) -> str:
        """The headset's own serial (`ro.serialno`), whatever adb calls it."""
        value = self._adb("shell", "getprop", "ro.serialno", timeout=10.0).strip()
        if not value:
            raise QuestUnavailableError("the headset did not say its serial")
        return value

    def wifi(self) -> QuestWifi:
        return parse_wifi_info(self._adb("shell", "dumpsys wifi | grep -m1 mWifiInfo"))

    def ping(self, host: str, count: int = 5) -> PingResult:
        if not re.fullmatch(r"[A-Za-z0-9.:-]{1,253}", host) or not 1 <= count <= 20:
            raise ValueError("ping takes a plain host name or address and 1 to 20 tries")
        out = self._adb(
            "shell", f"ping -c {count} -i 0.2 -W 2 {host} 2>&1; true", timeout=PING_TIMEOUT_S
        )
        return parse_ping(out)

    def take_written_within(self, seconds: float) -> bool | None:
        """Whether the newest take was written to in the last `seconds` (a take recording now
        writes every second). None when the headset holds no take."""
        age = parse_take_age(self._adb("shell", _TAKE_AGE, timeout=15.0))
        return None if age is None else age <= seconds

    def reconnect_wifi(self) -> WifiReconnect:
        """Turn Wi-Fi off and on again. The off-and-on runs detached on the headset, so it
        finishes even when adb itself rides that Wi-Fi and drops; then adb reconnects (Wi-Fi)
        and the link is read again within `REJOIN_TIMEOUT_S`."""
        before = self.wifi()
        self._adb(
            "shell",
            "nohup sh -c 'svc wifi disable; sleep "
            f"{WIFI_OFF_S}; svc wifi enable' >/dev/null 2>&1 &",
            timeout=10.0,
        )
        return WifiReconnect(before=before, after=self._rejoined())

    def reboot(self) -> None:
        """Restart the headset. adb drops; the headset comes back by itself."""
        self._adb("reboot", timeout=15.0)

    def _rejoined(self) -> QuestWifi | None:
        deadline = time.monotonic() + REJOIN_TIMEOUT_S
        time.sleep(WIFI_OFF_S + 2)
        while time.monotonic() < deadline:
            if _ADDRESS.match(self._serial):
                _run_adb("connect", self._serial, timeout=10.0)
            try:
                wifi = self.wifi()
            except QuestUnavailableError:
                time.sleep(3)
                continue
            if wifi.connected:
                return wifi
            time.sleep(3)
        return None


def _run_adb(*args: str, timeout: float = ADB_TIMEOUT_S) -> str:
    """adb for no one headset (`devices`, `connect`); a failure says what adb said."""
    try:
        result = subprocess.run(
            ["adb", *args], capture_output=True, text=True, timeout=timeout, check=False
        )
    except FileNotFoundError as exc:
        raise QuestUnavailableError("adb is not installed on this computer") from exc
    except subprocess.TimeoutExpired as exc:
        raise QuestUnavailableError(f"adb timed out: {' '.join(args)}") from exc
    if result.returncode != 0:
        raise QuestUnavailableError(
            f"adb {' '.join(args)} failed: {(result.stderr or result.stdout).strip()}"
        )
    return result.stdout


def adb_headsets() -> list[AdbHeadset]:
    """Every headset adb holds ready now, by USB or Wi-Fi."""
    return parse_adb_devices(_run_adb("devices", "-l", timeout=10.0))
