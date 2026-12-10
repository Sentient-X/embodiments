"""A Quest headset on the floor's network, read and acted on over adb.

The sibling of `quest_capture.QuestLink`: the same `adb` program, the same refusal
(`QuestUnavailableError`). `QuestLink` drives the capture app; this driver reads what the
headset's OS says about its Wi-Fi, its path to a host on the LAN and whether a take is being
written now, and carries the two network actions a floor watcher may run on it (reconnect its
Wi-Fi, reboot it). Every read is safe on a worn headset in the middle of a take: nothing is
launched, stopped or relaunched. The actions are not; whoever calls them checks
`take_written_within` first, right before acting, and acts only on False.

Each action is judged by what the headset says afterwards, never by adb's exit code: a reboot
or a Wi-Fi toggle can happen and still exit non-zero when adb loses the headset under it. A Wi-Fi
off-and-on runs only over USB adb, in one session that turns Wi-Fi back on whatever happens; over
Wi-Fi adb nothing could turn it back on once it is off.

The parsers are pure and take the text the headset prints, so they are tested without one.
"""

from __future__ import annotations

import contextlib
import re
import statistics
import subprocess
import time
from dataclasses import dataclass
from enum import StrEnum
from typing import Final

from sx_embodiments.quest_capture import ADB_TIMEOUT_S, QUEST_PACKAGE, QuestUnavailableError

#: How long a `ping` from the headset may take in all.
PING_TIMEOUT_S: Final = 20.0
#: How long a reconnected headset may take to rejoin and answer adb again.
REJOIN_TIMEOUT_S: Final = 60.0
#: How long Wi-Fi stays off during a reconnect.
WIFI_OFF_S: Final = 3
#: How long a restarted headset may take to answer adb again with a fresh uptime.
REBOOT_BACK_S: Final = 120.0
#: A headset still up this long after `adb reboot` with its old uptime did not restart.
REBOOT_GONE_S: Final = 30.0
#: Every capture app a headset may record with: OpenQuestCapture (the rigs'), and the Unity
#: capture app for Quest and PICO (`headset-device` skill). A take in any of them counts.
CAPTURE_PACKAGES: Final = (QUEST_PACKAGE, "io.sentientx.capture.quest", "io.sentientx.capture.pico")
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
    answer adb again within `REJOIN_TIMEOUT_S`; `error` is what adb said if the toggle itself
    failed (it may still have happened: `after` says)."""

    before: QuestWifi
    after: QuestWifi | None
    error: str | None = None


@dataclass(frozen=True, slots=True)
class Restart:
    """What `reboot` saw. `restarted`: the headset answered with a fresh uptime, or left adb.
    `back`: it answered adb again within `REBOOT_BACK_S`. `error`: what `adb reboot` said."""

    restarted: bool
    back: bool
    error: str | None = None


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


def parse_take_age(text: str) -> float:
    """Seconds since anything in a capture app's files folder was last written, from
    `_TAKE_AGE`'s output: the headset's clock now, then one `<package> <newest mtime> <find exit>
    <xargs exit>` line per capture app whose files folder exists. The newest mtime counts the
    folder itself and every folder and file in it, so a take folder made a moment ago with
    nothing in it yet is a write.

    Fails closed (`QuestUnavailableError`): no capture app's folder at all, any line it cannot
    read, or a `find` or `xargs` that did not exit 0 (a folder it could not read, a stat batch
    that died or aborted the rest) means nobody can tell that the headset is idle: the files
    it missed may hold the newest write."""
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines:
        raise QuestUnavailableError("the headset said nothing about its takes")
    try:
        now = int(lines[0])
    except ValueError as error:
        raise QuestUnavailableError(f"unreadable headset clock: {lines[0]!r}") from error
    newest: list[int] = []
    for line in lines[1:]:
        fields = line.split()
        if (
            len(fields) != 4
            or fields[0] not in CAPTURE_PACKAGES
            or not all(field.isdigit() for field in fields[1:])
        ):
            raise QuestUnavailableError(f"unreadable take times: {line!r}")
        if fields[2:] != ["0", "0"]:
            raise QuestUnavailableError(
                f"the take times were read only in part (find exit {fields[2]}, xargs exit "
                f"{fields[3]}): {fields[0]}"
            )
        newest.append(int(fields[1]))
    if not newest:
        raise QuestUnavailableError("no capture app's files folder on the headset")
    return float(max(0, now - max(newest)))


#: Per capture app with a files folder: its package, the newest mtime of the folder and
#: everything in it on the headset's own clock (`headset-device` skill, recording watch), and
#: the exit of `find` and `xargs`. Paths stream through `xargs`, which splits them under the
#: argument limit. The Quest's toybox `find -exec stat {} +` does not: on Rig 12 (20 019
#: entries, 2026-12-02) it failed with "Argument list too long" after 452, its error went to
#: /dev/null, and the newest write it saw was 5.9 h old while a take was being written, so a
#: recording headset read as idle. The exits travel with the number for the same reason: an
#: error is never allowed to leave a plausible old answer. `adb shell` is mksh, which has
#: PIPESTATUS; the line is unquoted on purpose, so the newline before the exits becomes a space.
_TAKE_AGE: Final = "date +%s; " + " ".join(
    f'd=/sdcard/Android/data/{package}/files; if [ -d "$d" ]; then '
    f'r=$(find "$d" -print0 2>/dev/null | xargs -0 stat -c %Y 2>/dev/null | sort -n | tail -1; '
    f'echo " ${{PIPESTATUS[0]}} ${{PIPESTATUS[1]}}"); echo {package} $r; fi;'
    for package in CAPTURE_PACKAGES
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

    def take_written_within(self, seconds: float) -> bool:
        """Whether any capture app wrote to its files folder in the last `seconds` (a take
        recording now writes every second). Raises `QuestUnavailableError` when that cannot be
        read: never read as idle."""
        return parse_take_age(self._adb("shell", _TAKE_AGE, timeout=15.0)) <= seconds

    @property
    def on_usb(self) -> bool:
        return not _ADDRESS.match(self._serial)

    def reconnect_wifi(self) -> WifiReconnect:
        """Turn Wi-Fi off and on again, over USB adb only, in one session: Wi-Fi is turned on
        again even if the wait fails. Then the link is read until it has rejoined, within
        `REJOIN_TIMEOUT_S`. Raises `QuestUnavailableError` over Wi-Fi adb, before touching
        anything: once Wi-Fi is off, nothing could reach the headset to turn it back on."""
        if not self.on_usb:
            raise QuestUnavailableError(
                "Wi-Fi off and on needs the headset on USB adb: over Wi-Fi adb nothing could "
                "turn it back on"
            )
        before = self.wifi()
        error: str | None = None
        try:
            self._adb(
                "shell",
                f"svc wifi disable; sleep {WIFI_OFF_S}; svc wifi enable",
                timeout=WIFI_OFF_S + 20.0,
            )
        except QuestUnavailableError as failed:
            error = str(failed)
            with contextlib.suppress(QuestUnavailableError):
                self._adb("shell", "svc wifi enable", timeout=10.0)
        return WifiReconnect(before=before, after=self._rejoined(), error=error)

    def _uptime_s(self) -> float:
        text = self._adb("shell", "cat /proc/uptime", timeout=10.0).split()
        try:
            return float(text[0])
        except (IndexError, ValueError) as error:
            raise QuestUnavailableError(f"unreadable uptime: {text!r}") from error

    def reboot(self) -> Restart:
        """Restart the headset and see it happen: a fresh uptime, or the headset leaving adb.
        A headset on Wi-Fi adb does not come back on it (Wi-Fi adb is off after a restart), so
        `back` is False for it even when the restart went well."""
        before = self._uptime_s()
        error: str | None = None
        try:
            self._adb("reboot", timeout=15.0)
        except QuestUnavailableError as failed:
            error = str(failed)
        started = time.monotonic()
        went_away = False
        while time.monotonic() - started < REBOOT_BACK_S:
            time.sleep(5)
            if not self.on_usb:
                with contextlib.suppress(QuestUnavailableError):
                    _run_adb("connect", self._serial, timeout=10.0)
            try:
                now = self._uptime_s()
            except QuestUnavailableError:
                went_away = True
                continue
            if now < before:
                return Restart(restarted=True, back=True, error=error)
            if not went_away and time.monotonic() - started >= REBOOT_GONE_S:
                return Restart(restarted=False, back=True, error=error)
        return Restart(restarted=went_away, back=False, error=error)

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
