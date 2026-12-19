"""74HC164N shift-register bus monitor for Raspberry Pi Pico W (MicroPython).

RP2040 PIO captures the ~611 kHz serial bus into an RX FIFO; asyncio decodes
the display/LEDs, serves the local web UI (Romanian), and sends ntfy alerts.
"""

from array import array
import gc
import json
import socket
import struct
import time

try:
    import select
except ImportError:
    select = None

try:
    import ssl
except ImportError:
    ssl = None

try:
    import asyncio
except ImportError:
    import uasyncio as asyncio

import machine
import micropython
import network
import rp2
from machine import Pin

WIFI_SSID = "YOUR_WIFI_SSID"
WIFI_PASS = "YOUR_WIFI_PASSWORD"
HOSTNAME = "centrala"          # http://centrala.local

AP_SSID = "Boiler_Monitor"
AP_PASS = "change_me_1234"     # min 8 chars, or "" for open AP

WIFI_CONNECT_TIMEOUT_S = 15    # Initial STA connection timeout on boot
WIFI_RETRY_INTERVAL_S = 15     # Wi-Fi link check / reconnect interval
WIFI_FAILS_BEFORE_AP = 3       # Consecutive failures before enabling AP fallback
WIFI_PROBE_INTERVAL_S = 60     # Active gateway probe interval when no HTTP traffic occurs
WIFI_PROBE_FAILS_RESET = 3     # Silent probes before performing a full CYW43439 radio reset
HTTP_MAX_CONCURRENT = 3        # Concurrent HTTP connection cap (protects lwIP sockets)
HTTP_IO_TIMEOUT_S = 2.0        # Timeout on writer.drain() (prevents stalled sockets)
ENABLE_WDT = True              # 8s hardware watchdog for 24/7 operation (armed after WDT_BOOT_DELAY_S)
WDT_BOOT_DELAY_S = 15          # 15s boot grace window so you can hit Stop in Thonny if needed

# 3.3V max on all inputs; use dividers on 5V control boards.
PIN_CLK = 2       # GP2 -> Shift-register clock (~611 kHz). Update PIO wait() if changed!
PIN_DATA = 3      # GP3 -> Serial data into 74HC164N
PIN_SEL1 = 4      # GP4 -> Units digit select (active LOW)
PIN_SEL2 = 5      # GP5 -> Tens digit select (active LOW)
PIN_SEL_LED = 6   # GP6 -> Status LEDs bank select (active LOW)

# (json_key, ui_label, bit_index, color) - active LOW
LED_CONFIG = (
    ("flame", "Flacara", 1, "#f97316"),            # Pin 4  (Q1 -> b1)
    ("fan", "Ventilator", 0, "#38bdf8"),           # Pin 3  (Q0 -> b0)
    ("pump", "Pompa", 7, "#22c55e"),               # Pin 13 (Q7 -> b7)
    ("intervention", "Interventie", 6, "#a78bfa"), # Pin 12 (Q6 -> b6)
    ("temperature", "Temperatura", 5, "#ef4444"),  # Pin 11 (Q5 -> b5)
    ("temp_prot", "Temp. Prot.", 4, "#f59e0b"),    # Pin 10 (Q4 -> b4)
)

# Q2/Q3 (b2/b3) may toggle in standby (e.g. 11111011); mask them high.
LED_UNUSED_MASK = 0x0C  # 0b00001100 (ignore b3 and b2)

# Per-LED blink detection (~0.5-5+ Hz); "flame" blink flags door_open.
DOOR_ALERT_LED_KEY = "flame"
BLINK_WINDOW_MS = 3000      # Sliding window for edge counting (covers down to ~0.7 Hz)
BLINK_MIN_EDGES = 4         # Minimum 4 edges (2 full cycles) — ignores single-pulse glitches
BLINK_MIN_EDGE_GAP_MS = 55  # Reject edges faster than 55 ms (allows 5 Hz = 100 ms half-period)
BLINK_HOLD_MS = 1400        # Clear blinking state after 1.4s without edges

# Hardware PIO frame filter (164 Hz -> 1 frame ~= 6.1 ms)
FRAME_CONFIRM_DIGITS = 2    # 2 consecutive identical frames (~12 ms) for Units/Tens
FRAME_CONFIRM_LED = 3       # 3 consecutive identical frames (~18 ms) for LEDs
FRAME_BLANK_COUNT = 20      # 20 consecutive 0xFF frames (~120 ms) before reporting blank/dimming
UNKNOWN_CONFIRM_POLLS = 6   # 6 consecutive identical polls before showing '?'

BLANK_TIMEOUT_MS = 1500     # Ignore transient 0xFF on units (dimming); clear display after 1.5s
BUS_TIMEOUT_MS = 1000       # Mark bus_ok = False if no SEL frames arrive for > 1s
DECODER_POLL_MS = 6         # Drain PIO RX FIFO (8 words) every 6 ms
DECODE_INTERVAL_MS = 30     # Decode/update state every 30 ms (~33 Hz; avoids RAM churn)
DEBUG_SERIAL = True         # Print state changes to the serial/Thonny console

# 24h temperature history (5-minute sampling, circular overwrite after 24h)
HISTORY_INTERVAL_S = 300      # 5 minutes (300 s)
HISTORY_MAX_POINTS = 288      # 24 hours = 288 points at 5-min intervals
HISTORY_RECENT_TEMP_S = 60    # Keep last valid temperature seen within 60s of sample tick
HISTORY_WARMUP_S = 2          # Wait 2s of valid readings after boot before first point
NTP_HOSTS = ("pool.ntp.org", "time.google.com", "162.159.200.1", "216.239.35.0")
NTP_RESYNC_INTERVAL_S = 21600  # Re-sync NTP every 6 hours

# Optional ntfy.sh push alerts
NTFY_ENABLED = True
NTFY_HOST = "ntfy.sh"
NTFY_PORT = 443
NTFY_USE_HTTPS = True
NTFY_TOPIC = ""                                    # private ntfy.sh topic name

ALERT_DOOR_DELAY_S = 180      # Door-open alert after 3 min of continuous flame LED blinking
ALERT_DOOR_COOLDOWN_S = 600   # Repeat at most once every 10 min
ALERT_DOOR_PRIORITY = "low"   # "low" = silent; "high" = sound
ALERT_OVERTEMP_C = None       # Disabled: over-temperature is driven by the panel's "temperature" LED
ALERT_OVERTEMP_HYST_C = 3     # Hysteresis (used only if numeric ALERT_OVERTEMP_C is enabled)
ALERT_OVERTEMP_DELAY_S = 5    # Must stay >= threshold for at least 5s
ALERT_OVERTEMP_COOLDOWN_S = 300
ALERT_LED_ONCE_KEYS = ("intervention",)               # Send once while active (out of wood)
ALERT_LED_ONCE_PRIORITY = "low"                       # "low" = silent for intervention alert
ALERT_LED_REPEAT_KEYS = ("temperature", "temp_prot")  # Repeat every 5 min while active (urgent)
ALERT_LED_REPEAT_PRIORITY = "urgent"                  # "urgent" = loud + MacroDroid trigger ("URGENT:")
ALERT_LED_DELAY_S = 5         # Must stay active for at least 5s before alerting
ALERT_LED_COOLDOWN_S = 300    # Repeat every 5 min for critical LEDs (temperature / temp_prot)
ALERT_LED_OFF_RESET_S = 10    # One-shot LED alert re-arms after 10s continuously OFF
ALERT_LOWTEMP_C = None        # Optional (e.g. 45 C = fire out); None = disabled
ALERT_LOWTEMP_ARM_C = 55      # Only arms after boiler reached >= 55 C
ALERT_ON_BOOT = False         # Set True to send an ntfy alert on Pico W boot / reset

UNITS_DP_MASK = 0x80  # b7 = decimal point on SEL1 (Units)
TENS_DP_MASK = 0x08   # b3 = decimal point on SEL2 (Tens)

_UNITS_SEG_BITS = {
    "a": 5, "b": 6, "c": 0, "d": 2, "e": 3, "f": 4, "g": 1,
}
_TENS_SEG_BITS = {
    "a": 5, "b": 4, "c": 2, "d": 1, "e": 0, "f": 7, "g": 6,
}

# Digits and common fault/menu glyphs
_CHAR_SEGMENTS = (
    ("0", "abcdef"),
    ("1", "bc"),
    ("2", "abdeg"),
    ("3", "abcdg"),
    ("4", "bcfg"),
    ("5", "acdfg"),
    ("6", "acdefg"),
    ("6", "cdefg"),   # 6 without segment 'a'
    ("7", "abc"),
    ("8", "abcdefg"),
    ("9", "abcdfg"),
    ("9", "abcfg"),   # 9 without segment 'd'
    ("-", "g"),
    ("_", "d"),
    ("E", "adefg"),
    ("F", "aefg"),
    ("A", "abcefg"),
    ("P", "abefg"),
    ("H", "bcefg"),
    ("h", "cefg"),
    ("C", "adef"),
    ("c", "deg"),
    ("L", "def"),
    ("U", "bcdef"),
    ("u", "cde"),
    ("r", "eg"),
    ("d", "bcdeg"),
    ("o", "cdeg"),
    ("n", "ceg"),
    ("t", "defg"),
)

def _build_7seg_map(seg_bits, dp_mask):
    table = {0xFF: ""}
    for ch, segs in _CHAR_SEGMENTS:
        val = 0xFF
        for seg in segs:
            val &= ~(1 << seg_bits[seg])
        val |= dp_mask
        if val not in table:
            table[val] = ch
    return table

UNITS_MAP = _build_7seg_map(_UNITS_SEG_BITS, UNITS_DP_MASK)
TENS_MAP = _build_7seg_map(_TENS_SEG_BITS, TENS_DP_MASK)

_ticks_ms = getattr(time, "ticks_ms", lambda: int(time.monotonic() * 1000))
_ticks_diff = getattr(time, "ticks_diff", lambda a, b: a - b)

# MicroPython on RP2040 uses epoch 2000-01-01; CPython uses 1970-01-01.
_UNIX_EPOCH_OFFSET = 946684800 if time.gmtime(0)[0] == 2000 else 0
_NTP_DELTA = 2208988800  # Seconds between 1900-01-01 and 1970-01-01
_ntp_synced = False
_time_source = "none"  # "none" | "browser" | "ntp"

def get_unix_time():
    if not _ntp_synced:
        return None
    ts = int(time.time()) + _UNIX_EPOCH_OFFSET
    return ts if ts > 1700000000 else None

_uptime_last_ms = _ticks_ms()
_uptime_acc_ms = 0

def get_uptime_s():
    global _uptime_last_ms, _uptime_acc_ms
    now = _ticks_ms()
    delta = _ticks_diff(now, _uptime_last_ms)
    if delta > 0:
        _uptime_acc_ms += delta
    _uptime_last_ms = now
    return _uptime_acc_ms // 1000

async def _sleep_ms(ms):
    fn = getattr(asyncio, "sleep_ms", None)
    if fn is not None:
        await fn(ms)
    else:
        await asyncio.sleep(ms / 1000.0)

def _get_mem_free():
    fn = getattr(gc, "mem_free", None)
    return fn() if fn is not None else None

def _fmt_hex(val):
    return "--" if val is None else "0x{:02X}".format(val & 0xFF)

def _fmt_bin(val):
    if val is None:
        return "--------"
    b = "{:08b}".format(val & 0xFF)
    return b[:4] + "." + b[4:]

def _decode_bytes(data):
    try:
        return data.decode("utf-8")
    except Exception:
        return "".join(chr(b) for b in data if 32 <= b < 127)

class BoilerDecoder:

    def __init__(
        self,
        blank_timeout_ms=BLANK_TIMEOUT_MS,
        bus_timeout_ms=BUS_TIMEOUT_MS,
        blink_window_ms=BLINK_WINDOW_MS,
        blink_min_edges=BLINK_MIN_EDGES,
        blink_hold_ms=BLINK_HOLD_MS,
        blink_min_edge_gap_ms=BLINK_MIN_EDGE_GAP_MS,
        unknown_confirm_polls=UNKNOWN_CONFIRM_POLLS,
    ):
        self.blank_timeout_ms = blank_timeout_ms
        self.bus_timeout_ms = bus_timeout_ms
        self.blink_window_ms = blink_window_ms
        self.blink_min_edges = blink_min_edges
        self.blink_hold_ms = blink_hold_ms
        self.blink_min_edge_gap_ms = blink_min_edge_gap_ms
        self.unknown_confirm_polls = unknown_confirm_polls

        self._last_seq_u = 0
        self._last_seq_t = 0
        self._last_seq_led = 0

        self._cand_u = None
        self._cand_u_cnt = 0
        self._cand_t = None
        self._cand_t_cnt = 0
        self._cand_led = None

        self._u_blank_since = None
        self._led_prev = {cfg[0]: None for cfg in LED_CONFIG}
        self._led_edges = {cfg[0]: [] for cfg in LED_CONFIG}

        self.stable_u = None
        self.stable_t = None
        self.stable_led = None
        self.last_raw_led = None

    def update(self, raw_u, seq_u, raw_t, seq_t, raw_led, seq_led, now_ms, last_rx_ms, dropped_frames=0, fifo_counts=None):
        # --- Units (SEL1) with anti-dimming 0xFF timeout + stricter voting for unknown glyphs ---
        if seq_u != self._last_seq_u and raw_u >= 0:
            self._last_seq_u = seq_u
            masked_u_in = raw_u | UNITS_DP_MASK
            if masked_u_in == 0xFF:
                if self._u_blank_since is None:
                    self._u_blank_since = now_ms
                elif _ticks_diff(now_ms, self._u_blank_since) >= self.blank_timeout_ms:
                    self.stable_u = 0xFF
                    self._cand_u = 0xFF
                    self._cand_u_cnt = 2
            else:
                self._u_blank_since = None
                req = 2 if (masked_u_in in UNITS_MAP) else self.unknown_confirm_polls
                if raw_u == self._cand_u:
                    self._cand_u_cnt += 1
                else:
                    self._cand_u = raw_u
                    self._cand_u_cnt = 1
                if self._cand_u_cnt >= req:
                    self.stable_u = raw_u

        # --- Tens (SEL2) with stricter voting for unknown glyphs ---
        if seq_t != self._last_seq_t and raw_t >= 0:
            self._last_seq_t = seq_t
            masked_t_in = raw_t | TENS_DP_MASK
            req = 2 if (masked_t_in in TENS_MAP) else self.unknown_confirm_polls
            if raw_t == self._cand_t:
                self._cand_t_cnt += 1
            else:
                self._cand_t = raw_t
                self._cand_t_cnt = 1
            if self._cand_t_cnt >= req:
                self.stable_t = raw_t

        # --- Status LEDs (SEL_LED) with unused bits masked high ---
        if seq_led != self._last_seq_led and raw_led >= 0:
            self._last_seq_led = seq_led
            self.last_raw_led = raw_led
            masked_led = raw_led | LED_UNUSED_MASK
            if masked_led == self._cand_led:
                self.stable_led = masked_led
            else:
                self._cand_led = masked_led

        # --- 7-segment decoding ---
        dp_t = False
        char_t = ""
        if self.stable_t is not None:
            masked_t = self.stable_t | TENS_DP_MASK
            if masked_t != 0xFF:
                dp_t = not bool(self.stable_t & TENS_DP_MASK)
                char_t = TENS_MAP.get(masked_t, "?")

        dp_u = False
        char_u = ""
        if self.stable_u is not None:
            masked_u = self.stable_u | UNITS_DP_MASK
            if masked_u != 0xFF:
                dp_u = not bool(self.stable_u & UNITS_DP_MASK)
                char_u = UNITS_MAP.get(masked_u, "?")

        if self.stable_u is not None and self.stable_t is not None:
            display = self._format_display(char_t, dp_t, char_u, dp_u)
            temperature, numeric_value = self._parse_numbers(char_t, dp_t, char_u, dp_u)
        else:
            display = "--"
            temperature, numeric_value = None, None

        bus_ok = last_rx_ms > 0 and _ticks_diff(now_ms, last_rx_ms) < self.bus_timeout_ms

        if not bus_ok:
            for cfg in LED_CONFIG:
                self._led_edges[cfg[0]] = []
                self._led_prev[cfg[0]] = None

        # --- LED decoding + per-LED blink detection ---
        leds_list = []
        leds_map = {}
        leds_blinking = {}
        for key, label, bit, color in LED_CONFIG:
            active = False
            if self.stable_led is not None:
                active = not bool(self.stable_led & (1 << bit))

            blinking = False
            blink_hz = 0.0
            if self.stable_led is not None and bus_ok:
                edges = self._led_edges[key]
                prev = self._led_prev[key]
                if prev is not None and active != prev:
                    if not edges or _ticks_diff(now_ms, edges[-1]) >= self.blink_min_edge_gap_ms:
                        edges.append(now_ms)
                        if len(edges) > 32:
                            edges = edges[-32:]
                self._led_prev[key] = active
                edges = [t for t in edges if _ticks_diff(now_ms, t) <= self.blink_window_ms]
                self._led_edges[key] = edges
                if len(edges) >= self.blink_min_edges and _ticks_diff(now_ms, edges[-1]) <= self.blink_hold_ms:
                    blinking = True
                    span_ms = _ticks_diff(edges[-1], edges[0])
                    if span_ms > 0:
                        half_period_ms = span_ms / (len(edges) - 1)
                        blink_hz = round(max(0.3, min(10.0, 500.0 / half_period_ms)), 1)
                    else:
                        blink_hz = 1.0

            led_state = "blinking" if blinking else ("on" if active else "off")
            leds_map[key] = active
            leds_blinking[key] = blinking
            leds_list.append({
                "key": key,
                "label": label,
                "bit": bit,
                "color": color,
                "on": active,
                "blinking": blinking,
                "blink_hz": blink_hz,
                "state": led_state,
            })

        door_open = leds_blinking.get(DOOR_ALERT_LED_KEY, False)

        return {
            "display": display,
            "tens": char_t,
            "units": char_u,
            "dp_tens": dp_t,
            "dp_units": dp_u,
            "temperature": temperature,
            "numeric_value": numeric_value,
            "door_open": door_open,
            "leds": leds_list,
            "leds_map": leds_map,
            "leds_blinking": leds_blinking,
            "bus_ok": bus_ok,
            "frames": {
                "units": seq_u,
                "tens": seq_t,
                "led": seq_led,
                "dropped": dropped_frames,
                "fifo": fifo_counts if fifo_counts is not None else [0, 0, 0],
            },
            "raw": {
                "units": _fmt_hex(self.stable_u),
                "units_bin": _fmt_bin(self.stable_u),
                "tens": _fmt_hex(self.stable_t),
                "tens_bin": _fmt_bin(self.stable_t),
                "led": _fmt_hex(self.stable_led),
                "led_bin": _fmt_bin(self.stable_led),
                "led_unmasked": _fmt_hex(self.last_raw_led),
                "led_unmasked_bin": _fmt_bin(self.last_raw_led),
            },
        }

    @staticmethod
    def _format_display(char_t, dp_t, char_u, dp_u):
        if not char_t and not char_u:
            return "--"
        out = ""
        if char_t:
            out += char_t
            if dp_t:
                out += "."
        if char_u:
            out += char_u
            if dp_u:
                out += "."
        return out

    @staticmethod
    def _parse_numbers(char_t, dp_t, char_u, dp_u):
        # A tens digit without a units digit (e.g. SEL2 confirming before SEL1 on boot)
        # is never a valid temperature reading.
        if not char_u:
            return None, None
        digits = char_t + char_u
        if not digits.isdigit():
            return None, None
        if not dp_t and not dp_u:
            val = int(digits)
            return val, val
        if dp_t and char_t and not dp_u:
            return None, float(char_t + "." + char_u)
        return None, None

_TS_NONE = 0
_TEMP_NONE = -32768

class TemperatureHistory:

    def __init__(
        self,
        interval_s=HISTORY_INTERVAL_S,
        max_points=HISTORY_MAX_POINTS,
        recent_grace_s=HISTORY_RECENT_TEMP_S,
        warmup_s=HISTORY_WARMUP_S,
    ):
        self.interval_s = interval_s
        self.max_points = max_points
        self.recent_grace_s = recent_grace_s
        self.warmup_s = warmup_s
        self._ts = array("I", [_TS_NONE] * max_points)
        self._uptime = array("I", [0] * max_points)
        self._temp = array("h", [_TEMP_NONE] * max_points)
        self._head = 0
        self._count = 0
        self._last_sample_uptime = None
        self._first_valid_uptime = None
        self._recent_temp = None
        self._recent_temp_uptime = None
        self.time_synced = False
        self.version = 0

    def __len__(self):
        return self._count

    def iter_points(self):
        for i in range(self._count):
            idx = (self._head + i) % self.max_points
            ts_raw = self._ts[idx]
            t_raw = self._temp[idx]
            yield (
                None if ts_raw == _TS_NONE else ts_raw,
                self._uptime[idx],
                None if t_raw == _TEMP_NONE else t_raw,
            )

    @property
    def _points(self):
        return [[ts, up, temp] for ts, up, temp in self.iter_points()]

    def _append_point(self, unix_ts, uptime_s, temp):
        ts_val = int(unix_ts) if unix_ts is not None else _TS_NONE
        up_val = max(0, int(uptime_s))
        temp_val = int(temp) if temp is not None else _TEMP_NONE
        if self._count < self.max_points:
            idx = (self._head + self._count) % self.max_points
            self._count += 1
        else:
            idx = self._head
            self._head = (self._head + 1) % self.max_points
        self._ts[idx] = ts_val
        self._uptime[idx] = up_val
        self._temp[idx] = temp_val
        self.version += 1

    def record(self, temp, bus_ok, now_uptime_s, unix_ts=None):
        if bus_ok and temp is not None:
            self._recent_temp = temp
            self._recent_temp_uptime = now_uptime_s

        if self._last_sample_uptime is None:
            if bus_ok and temp is not None:
                if self._first_valid_uptime is None:
                    self._first_valid_uptime = now_uptime_s
                if (now_uptime_s - self._first_valid_uptime) >= self.warmup_s:
                    self._last_sample_uptime = now_uptime_s
                    self._append_point(unix_ts, now_uptime_s, temp)
            else:
                self._first_valid_uptime = None
            return

        if (now_uptime_s - self._last_sample_uptime) >= self.interval_s:
            self._last_sample_uptime = now_uptime_s
            sample_val = None
            if bus_ok and temp is not None:
                sample_val = temp
            elif (
                self._recent_temp is not None
                and self._recent_temp_uptime is not None
                and (now_uptime_s - self._recent_temp_uptime) <= self.recent_grace_s
            ):
                sample_val = self._recent_temp
            self._append_point(unix_ts, now_uptime_s, sample_val)

    def on_ntp_sync(self, unix_ts, now_uptime_s):
        was_synced = self.time_synced
        self.time_synced = True
        updated = False
        for i in range(self._count):
            idx = (self._head + i) % self.max_points
            if self._ts[idx] == _TS_NONE:
                self._ts[idx] = max(1, int(unix_ts - (now_uptime_s - self._uptime[idx])))
                updated = True
        if updated or not was_synced:
            self.version += 1

    def to_dict(self, now_ts, now_uptime_s):
        return {
            "interval_s": self.interval_s,
            "max_points": self.max_points,
            "time_synced": self.time_synced,
            "time_source": _time_source,
            "now_ts": now_ts,
            "now_uptime_s": int(now_uptime_s),
            "version": self.version,
            "points": [[ts, temp, up] for ts, up, temp in self.iter_points()],
        }

def parse_ntp_response(data):
    if not data or len(data) < 48:
        return None
    sec = struct.unpack("!I", data[40:44])[0]
    unix_ts = sec - _NTP_DELTA
    return unix_ts if unix_ts > 1700000000 else None

def _set_rtc_from_unix(unix_ts):
    try:
        tm = time.gmtime(unix_ts - _UNIX_EPOCH_OFFSET)
        machine.RTC().datetime((tm[0], tm[1], tm[2], tm[6], tm[3], tm[4], tm[5], 0))
    except Exception:
        pass

async def _fetch_ntp_unix_time(wdt=None):
    req = b"\x1b" + b"\x00" * 47
    for host in NTP_HOSTS:
        _feed_opt_wdt(wdt)
        sock = None
        try:
            addr = socket.getaddrinfo(host, 123)[0][-1]
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.sendto(req, addr)
            deadline = _ticks_ms() + 2000
            while _ticks_diff(deadline, _ticks_ms()) > 0:
                _feed_opt_wdt(wdt)
                try:
                    data = sock.recv(48)
                    unix_ts = parse_ntp_response(data)
                    if unix_ts is not None:
                        return unix_ts
                except OSError:
                    pass
                await _sleep_ms(50)
        except Exception:
            pass
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass
    return None

_history = TemperatureHistory()

async def ntp_sync_task(wifi_mgr, history, wdt=None):
    global _ntp_synced, _time_source
    while True:
        try:
            if wifi_mgr.mode == "STA" and wifi_mgr.sta.isconnected():
                unix_ts = await _fetch_ntp_unix_time(wdt)
                if unix_ts is not None:
                    _set_rtc_from_unix(unix_ts)
                    _ntp_synced = True
                    _time_source = "ntp"
                    history.on_ntp_sync(unix_ts, get_uptime_s())
                    tm = time.gmtime(unix_ts - _UNIX_EPOCH_OFFSET)
                    print("[NTP] Time synchronized (UTC): {:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
                        tm[0], tm[1], tm[2], tm[3], tm[4], tm[5]
                    ))
                    await asyncio.sleep(NTP_RESYNC_INTERVAL_S)
                    continue
                await asyncio.sleep(15)
            else:
                await asyncio.sleep(5)
        except Exception as exc:
            print("[NTP] Task error:", exc)
            await asyncio.sleep(15)

def build_ntfy_request(host, topic, title, message, priority="default", tags=""):
    clean_topic = topic.strip().lstrip("/")
    body = message.encode("utf-8")
    lines = [
        "POST /{} HTTP/1.1".format(clean_topic),
        "Host: {}".format(host),
        "User-Agent: BoilerMonitorPicoW/1.0",
        "Title: {}".format(title),
        "Priority: {}".format(priority),
    ]
    if tags:
        lines.append("Tags: {}".format(tags))
    lines.append("Content-Type: text/plain; charset=utf-8")
    lines.append("Content-Length: {}".format(len(body)))
    lines.append("Connection: close")
    lines.append("")
    lines.append("")
    return ("\r\n".join(lines)).encode("utf-8") + body

class AlertManager:

    def __init__(
        self,
        door_delay_s=ALERT_DOOR_DELAY_S,
        door_cooldown_s=ALERT_DOOR_COOLDOWN_S,
        door_priority=ALERT_DOOR_PRIORITY,
        overtemp_c=ALERT_OVERTEMP_C,
        overtemp_hyst_c=ALERT_OVERTEMP_HYST_C,
        overtemp_delay_s=ALERT_OVERTEMP_DELAY_S,
        overtemp_cooldown_s=ALERT_OVERTEMP_COOLDOWN_S,
        led_once_keys=ALERT_LED_ONCE_KEYS,
        led_once_priority=ALERT_LED_ONCE_PRIORITY,
        led_repeat_keys=ALERT_LED_REPEAT_KEYS,
        led_repeat_priority=ALERT_LED_REPEAT_PRIORITY,
        led_delay_s=ALERT_LED_DELAY_S,
        led_cooldown_s=ALERT_LED_COOLDOWN_S,
        led_off_reset_s=ALERT_LED_OFF_RESET_S,
        lowtemp_c=ALERT_LOWTEMP_C,
        lowtemp_arm_c=ALERT_LOWTEMP_ARM_C,
    ):
        self.door_delay_s = door_delay_s
        self.door_cooldown_s = door_cooldown_s
        self.door_priority = door_priority
        self.overtemp_c = overtemp_c
        self.overtemp_hyst_c = overtemp_hyst_c
        self.overtemp_delay_s = overtemp_delay_s
        self.overtemp_cooldown_s = overtemp_cooldown_s
        self.led_once_keys = led_once_keys
        self.led_once_priority = led_once_priority
        self.led_repeat_keys = led_repeat_keys
        self.led_repeat_priority = led_repeat_priority
        self.led_delay_s = led_delay_s
        self.led_cooldown_s = led_cooldown_s
        self.led_off_reset_s = led_off_reset_s
        self.lowtemp_c = lowtemp_c
        self.lowtemp_arm_c = lowtemp_arm_c

        self._door_since = None
        self._door_off_since = None
        self._door_last_alert = None

        self._overtemp_since = None
        self._overtemp_last_alert = None
        self._overtemp_latched = False

        self._led_once_since = {k: None for k in led_once_keys}
        self._led_once_off_since = {k: None for k in led_once_keys}
        self._led_once_sent = {k: False for k in led_once_keys}
        self._led_rep_since = {k: None for k in led_repeat_keys}
        self._led_rep_last_alert = {k: None for k in led_repeat_keys}

        self._lowtemp_armed = False
        self._lowtemp_since = None

    @staticmethod
    def _led_label(leds_list, key):
        for item in leds_list:
            if item.get("key") == key:
                return item.get("label", key)
        return key

    def evaluate(self, state, now_s):
        alerts = []
        bus_ok = state.get("bus_ok", False)
        temp = state.get("temperature")
        disp = state.get("display", "--")

        # 1. Door open (continuous flame LED blinking)
        if bus_ok and state.get("door_open"):
            self._door_off_since = None
            if self._door_since is None:
                self._door_since = now_s
            if (now_s - self._door_since) >= self.door_delay_s:
                if self._door_last_alert is None or (now_s - self._door_last_alert) >= self.door_cooldown_s:
                    mins = max(1, int((now_s - self._door_since) // 60))
                    alerts.append((
                        "Centrala: Usa deschisa",
                        "Usa centralei este deschisa de ~{} min (afisaj: {}).".format(mins, disp),
                        self.door_priority,
                        "warning,fire",
                    ))
                    self._door_last_alert = now_s
        elif not bus_ok:
            self._door_since = None
            self._door_off_since = None
        elif self._door_since is not None:
            if self._door_off_since is None:
                self._door_off_since = now_s
            elif (now_s - self._door_off_since) >= 10:
                self._door_since = None
                self._door_off_since = None

        # 2. Numeric over-temperature (optional; disabled when overtemp_c is None)
        if self.overtemp_c is not None and bus_ok and temp is not None:
            if temp >= self.overtemp_c:
                if self._overtemp_since is None:
                    self._overtemp_since = now_s
                if (now_s - self._overtemp_since) >= self.overtemp_delay_s:
                    if not self._overtemp_latched or (
                        self._overtemp_last_alert is None
                        or (now_s - self._overtemp_last_alert) >= self.overtemp_cooldown_s
                    ):
                        alerts.append((
                            "URGENT: Supratemperatura!",
                            "Temperatura centrala: {} C (prag {} C).".format(temp, self.overtemp_c),
                            "urgent",
                            "rotating_light,thermometer",
                        ))
                        self._overtemp_latched = True
                        self._overtemp_last_alert = now_s
            else:
                self._overtemp_since = None
                if temp <= (self.overtemp_c - self.overtemp_hyst_c):
                    self._overtemp_latched = False
        else:
            self._overtemp_since = None

        # 3a. One-shot LED alerts (e.g. intervention = out of wood)
        leds_map = state.get("leds_map", {})
        leds_blinking = state.get("leds_blinking", {})
        leds_list = state.get("leds", [])
        for key in self.led_once_keys:
            active = bus_ok and bool(leds_map.get(key) or leds_blinking.get(key))
            if active:
                self._led_once_off_since[key] = None
                if self._led_once_since[key] is None:
                    self._led_once_since[key] = now_s
                if not self._led_once_sent[key] and (now_s - self._led_once_since[key]) >= self.led_delay_s:
                    label = self._led_label(leds_list, key)
                    alerts.append((
                        "Centrala: Alerta {}".format(label),
                        "Martorul {} este activ (afisaj: {}).".format(label, disp),
                        self.led_once_priority,
                        "warning",
                    ))
                    self._led_once_sent[key] = True
            elif not bus_ok:
                self._led_once_since[key] = None
                self._led_once_off_since[key] = None
            else:
                self._led_once_since[key] = None
                if self._led_once_sent[key]:
                    if self._led_once_off_since[key] is None:
                        self._led_once_off_since[key] = now_s
                    elif (now_s - self._led_once_off_since[key]) >= self.led_off_reset_s:
                        self._led_once_sent[key] = False
                        self._led_once_off_since[key] = None

        # 3b. Repeating critical LED alerts (e.g. temperature / temp_prot every 5 min)
        for key in self.led_repeat_keys:
            if bus_ok and (leds_map.get(key) or leds_blinking.get(key)):
                if self._led_rep_since[key] is None:
                    self._led_rep_since[key] = now_s
                if (now_s - self._led_rep_since[key]) >= self.led_delay_s:
                    last_a = self._led_rep_last_alert[key]
                    if last_a is None or (now_s - last_a) >= self.led_cooldown_s:
                        label = self._led_label(leds_list, key)
                        if key == "temperature":
                            title = "URGENT: Supratemperatura!"
                            tags = "rotating_light,thermometer"
                        else:
                            title = "URGENT: Alerta {}".format(label)
                            tags = "rotating_light"
                        alerts.append((
                            title,
                            "Martorul {} este activ (afisaj: {}).".format(label, disp),
                            self.led_repeat_priority,
                            tags,
                        ))
                        self._led_rep_last_alert[key] = now_s
            else:
                self._led_rep_since[key] = None

        # 4. Low temperature (optional)
        if self.lowtemp_c is not None and bus_ok and temp is not None:
            if temp >= self.lowtemp_arm_c:
                self._lowtemp_armed = True
                self._lowtemp_since = None
            elif self._lowtemp_armed and temp <= self.lowtemp_c:
                if self._lowtemp_since is None:
                    self._lowtemp_since = now_s
                if (now_s - self._lowtemp_since) >= 10:
                    alerts.append((
                        "Centrala: Temperatura scazuta",
                        "Temperatura a scazut la {} C (sub {} C).".format(temp, self.lowtemp_c),
                        "default",
                        "snowflake",
                    ))
                    self._lowtemp_armed = False
                    self._lowtemp_since = None
            else:
                self._lowtemp_since = None

        return alerts

_ntfy_queue = []
_ntfy_status = {
    "enabled": bool(NTFY_ENABLED),
    "configured": bool(NTFY_ENABLED and NTFY_TOPIC.strip()),
    "sent": 0,
    "last": "Neconfigurat (NTFY_TOPIC gol)" if not (NTFY_ENABLED and NTFY_TOPIC.strip()) else "Pregatit",
}

def enqueue_ntfy(title, message, priority="default", tags=""):
    if not (NTFY_ENABLED and NTFY_TOPIC.strip()):
        return False
    if len(_ntfy_queue) >= 4:
        del _ntfy_queue[0]
    _ntfy_queue.append((title, message, priority, tags))
    return True

def _send_ntfy_once(title, message, priority, tags):
    raw_sock = None
    io_sock = None
    try:
        gc.collect()
        addr = socket.getaddrinfo(NTFY_HOST, NTFY_PORT)[0][-1]
        raw_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        raw_sock.settimeout(4)
        raw_sock.connect(addr)
        if NTFY_USE_HTTPS:
            if ssl is None:
                return False, "Lipseste modulul ssl"
            gc.collect()
            io_sock = ssl.wrap_socket(raw_sock, server_hostname=NTFY_HOST)
            payload = build_ntfy_request(NTFY_HOST, NTFY_TOPIC, title, message, priority, tags)
            io_sock.write(payload)
            status_line = _decode_bytes(io_sock.readline()).strip()
        else:
            payload = build_ntfy_request(NTFY_HOST, NTFY_TOPIC, title, message, priority, tags)
            raw_sock.sendall(payload)
            status_line = _decode_bytes(raw_sock.recv(128)).split("\r\n")[0].strip()

        ok = (" 200 " in status_line) or (" 201 " in status_line) or (" 204 " in status_line)
        return ok, status_line or "Fara raspuns"
    except Exception as exc:
        return False, str(exc)
    finally:
        if io_sock is not None:
            try:
                io_sock.close()
            except Exception:
                pass
        if raw_sock is not None:
            try:
                raw_sock.close()
            except Exception:
                pass
        gc.collect()

_wdt = None

def _feed_opt_wdt(wdt=None):
    target = wdt if wdt is not None else _wdt
    if target is not None:
        try:
            target.feed()
        except Exception:
            pass

async def _process_one_ntfy(wifi_mgr, wdt=None):
    if not (_ntfy_queue and wifi_mgr.mode == "STA" and wifi_mgr.sta.isconnected()):
        return False

    for _ in range(15):
        if _active_http <= 0:
            break
        _feed_opt_wdt(wdt)
        await _sleep_ms(100)

    if not (_ntfy_queue and wifi_mgr.mode == "STA" and wifi_mgr.sta.isconnected()):
        return False

    title, message, priority, tags = _ntfy_queue.pop(0)
    _feed_opt_wdt(wdt)
    gc.collect()
    ok, info = _send_ntfy_once(title, message, priority, tags)
    _feed_opt_wdt(wdt)

    if not ok and ("ENOMEM" in info or "Errno 12" in info or "memory" in info.lower()):
        print("[NTFY] ENOMEM - freeing memory and retrying...")
        for _ in range(3):
            _feed_opt_wdt(wdt)
            await _sleep_ms(500)
        gc.collect()
        ok, info = _send_ntfy_once(title, message, priority, tags)
        _feed_opt_wdt(wdt)

    if ok:
        _ntfy_status["sent"] += 1
        _ntfy_status["last"] = "OK: " + title
        print("[NTFY] Sent:", title)
    else:
        _ntfy_status["last"] = "Eroare: " + info
        print("[NTFY] Failed:", info)
    return True

async def ntfy_worker_task(wifi_mgr, wdt=None):
    while True:
        try:
            if await _process_one_ntfy(wifi_mgr, wdt):
                await asyncio.sleep(1)
            else:
                await _sleep_ms(500)
        except Exception as exc:
            _ntfy_status["last"] = "Eroare: " + str(exc)
            await asyncio.sleep(2)

SEL_UNITS = 0b110  # 6 -> GP4=0 (SEL1), GP5=1, GP6=1
SEL_TENS = 0b101   # 5 -> GP5=0 (SEL2), GP4=1, GP6=1
SEL_LED = 0b011    # 3 -> GP6=0 (SEL_LED), GP4=1, GP5=1

# Captures 8 data bits (GP3 on GP2 rising edge) + active-LOW SEL (GP4..GP6) -> (byte << 3) | sel.
# gpio 2 is hardcoded for PIN_CLK=2; in_base=GP3, jmp_pin=GP2.
@rp2.asm_pio(
    in_shiftdir=rp2.PIO.SHIFT_LEFT,
    out_shiftdir=rp2.PIO.SHIFT_RIGHT,
    autopush=False,
    fifo_join=rp2.PIO.JOIN_RX,
)
def _frame_sniffer():
    set(y, 7)                  # 0b111 = all SEL lines inactive (HIGH)
    label("sync_low")          # Initial sync: wait for any SEL LOW (CLK idle)
    mov(osr, pins)
    out(null, 1)
    out(x, 3)
    jmp(x_not_y, "synced")
    jmp("sync_low")
    label("synced")

    wrap_target()
    wait(0, gpio, 2)           # Wait for CLK LOW (start of burst)
    label("start_burst")
    set(x, 7)                  # 8 bits (7..0)
    mov(isr, null)

    label("bitloop")
    wait(1, gpio, 2)           # CLK rising edge
    in_(pins, 1)               # Sample GP3 (DATA)
    jmp(x_dec, "next_bit")
    jmp("wait_sel")
    label("next_bit")
    wait(0, gpio, 2)
    jmp("bitloop")

    label("wait_sel")          # Wait for SEL LOW (~80 ns/cycle) or next CLK LOW
    mov(osr, pins)             # OSR[0]=GP3, OSR[1]=GP4(SEL1), OSR[2]=GP5(SEL2), OSR[3]=GP6(SEL_LED)
    out(null, 1)
    out(x, 3)
    jmp(x_not_y, "got_sel")
    jmp(pin, "wait_sel")       # CLK (GP2) still HIGH -> keep waiting for SEL
    jmp("start_burst")         # CLK went LOW (blanking byte without SEL) -> new burst

    label("got_sel")
    in_(x, 3)                  # Pack word: bits [10:3] = byte, bits [2:0] = sel_bits
    push(noblock)
    wrap()

class FrameFilter:

    def __init__(
        self,
        confirm_digits=FRAME_CONFIRM_DIGITS,
        confirm_led=FRAME_CONFIRM_LED,
        blank_frames=FRAME_BLANK_COUNT,
    ):
        self.confirm_digits = confirm_digits
        self.confirm_led = confirm_led
        self.blank_frames = blank_frames

        self.raw_units = -1
        self.raw_tens = -1
        self.raw_led = -1
        self.seq_units = 0
        self.seq_tens = 0
        self.seq_led = 0
        self.last_rx_ms = 0
        self.dropped = 0

        self._cand_units = -1
        self._cnt_units = 0
        self._blank_units = 0

        self._cand_tens = -1
        self._cnt_tens = 0
        self._blank_tens = 0

        self._cand_led = -1
        self._cnt_led = 0

    def feed_word(self, word, now_ms):
        sel = word & 0x07
        val = (word >> 3) & 0xFF

        if sel == SEL_UNITS:
            self.last_rx_ms = now_ms
            if (val | UNITS_DP_MASK) == 0xFF:
                self._blank_units += 1
                if self._blank_units >= self.blank_frames:
                    self._cand_units = -1
                    self._cnt_units = 0
                    self.raw_units = 0xFF
                    self.seq_units += 1
                return True
            self._blank_units = 0
            if val == self._cand_units:
                if self._cnt_units < self.confirm_digits:
                    self._cnt_units += 1
            else:
                self._cand_units = val
                self._cnt_units = 1
            if self._cnt_units >= self.confirm_digits:
                self.raw_units = val
                self.seq_units += 1
            return True

        if sel == SEL_TENS:
            self.last_rx_ms = now_ms
            if (val | TENS_DP_MASK) == 0xFF:
                self._blank_tens += 1
                if self._blank_tens >= self.blank_frames:
                    self._cand_tens = -1
                    self._cnt_tens = 0
                    self.raw_tens = 0xFF
                    self.seq_tens += 1
                return True
            self._blank_tens = 0
            if val == self._cand_tens:
                if self._cnt_tens < self.confirm_digits:
                    self._cnt_tens += 1
            else:
                self._cand_tens = val
                self._cnt_tens = 1
            if self._cnt_tens >= self.confirm_digits:
                self.raw_tens = val
                self.seq_tens += 1
            return True

        if sel == SEL_LED:
            self.last_rx_ms = now_ms
            masked = val | LED_UNUSED_MASK
            if masked == self._cand_led:
                if self._cnt_led < self.confirm_led:
                    self._cnt_led += 1
            else:
                self._cand_led = masked
                self._cnt_led = 1
            if self._cnt_led >= self.confirm_led:
                self.raw_led = val
                self.seq_led += 1
            return True

        self.dropped += 1
        return False

_sm = None

def init_sniffer_hardware():
    global _sm
    micropython.alloc_emergency_exception_buf(100)

    pin_clk = Pin(PIN_CLK, Pin.IN)
    pin_data = Pin(PIN_DATA, Pin.IN)
    Pin(PIN_SEL1, Pin.IN)
    Pin(PIN_SEL2, Pin.IN)
    Pin(PIN_SEL_LED, Pin.IN)

    # 62.5 MHz (16 ns/cycle) samples DATA ~48-64 ns after CLK rising edge.
    _sm = rp2.StateMachine(
        0,
        _frame_sniffer,
        freq=62_500_000,
        in_base=pin_data,
        jmp_pin=pin_clk,
    )
    _sm.active(1)

_MDNS_ADDR = "224.0.0.251"
_MDNS_PORT = 5353

def _encode_dns_name(name):
    out = bytearray()
    for part in name.strip(".").split("."):
        encoded = part.encode("utf-8")
        out.append(len(encoded))
        out.extend(encoded)
    out.append(0)
    return bytes(out)

def _decode_dns_name(packet, offset):
    labels = []
    jumped = False
    end_offset = offset
    seen = set()
    pos = offset
    plen = len(packet)

    while pos < plen:
        length = packet[pos]
        if length == 0:
            if not jumped:
                end_offset = pos + 1
            break
        if (length & 0xC0) == 0xC0:
            if pos + 1 >= plen:
                return "", plen
            ptr = ((length & 0x3F) << 8) | packet[pos + 1]
            if ptr in seen or ptr >= plen:
                return "", plen
            seen.add(ptr)
            if not jumped:
                end_offset = pos + 2
                jumped = True
            pos = ptr
            continue
        pos += 1
        if pos + length > plen:
            return "", plen
        labels.append(_decode_bytes(packet[pos:pos + length]))
        pos += length
        if not jumped:
            end_offset = pos

    return ".".join(labels).lower(), end_offset

def parse_mdns_query_matches(packet, hostname):
    if len(packet) < 12:
        return False, False
    _tid, flags, qdcount, _an, _ns, _ar = struct.unpack(">HHHHHH", packet[:12])
    if (flags & 0x8000) != 0 or qdcount == 0:
        return False, False

    target = hostname.lower() + ".local"
    offset = 12
    for _ in range(min(qdcount, 16)):
        qname, offset = _decode_dns_name(packet, offset)
        if offset + 4 > len(packet):
            break
        qtype, qclass = struct.unpack(">HH", packet[offset:offset + 4])
        offset += 4
        if qname == target and qtype in (1, 255) and (qclass & 0x7FFF) in (1, 255):
            return True, bool(qclass & 0x8000)
    return False, False

def build_mdns_response(hostname, ip_str, ttl=300):
    header = struct.pack(">HHHHHH", 0, 0x8400, 0, 1, 0, 0)
    qname = _encode_dns_name(hostname + ".local")
    ip_bytes = bytes(int(part) for part in ip_str.split("."))
    rdata = struct.pack(">HHIH", 1, 0x8001, ttl, 4) + ip_bytes
    return header + qname + rdata

_last_http_ok_ms = 0

async def _probe_gateway_once(gw_ip, dns_ip=None, timeout_ms=2500):
    if not gw_ip or gw_ip == "0.0.0.0":
        return False

    # 1. Non-blocking TCP probe to gateway:80 (even RST / ECONNREFUSED proves the router answered)
    s = None
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setblocking(False)
        try:
            s.connect((gw_ip, 80))
            return True
        except OSError as exc:
            err = getattr(exc, "errno", exc.args[0] if exc.args else None)
            if err == 111:
                return True
            if err in (115, 119, 11, 10035, 10036):
                poller = None
                if select is not None and hasattr(select, "poll"):
                    try:
                        poller = select.poll()
                        poller.register(s, select.POLLOUT | select.POLLERR | select.POLLHUP)
                    except Exception:
                        poller = None
                deadline = _ticks_ms() + timeout_ms
                while _ticks_diff(deadline, _ticks_ms()) > 0:
                    _feed_opt_wdt()
                    if poller is not None:
                        events = poller.poll(0)
                        if events:
                            ev = events[0][1]
                            if ev & select.POLLOUT:
                                return True
                            if ev & (select.POLLERR | select.POLLHUP):
                                try:
                                    s.send(b"")
                                    return True
                                except OSError as e2:
                                    e2_no = getattr(e2, "errno", e2.args[0] if e2.args else None)
                                    return e2_no in (111, 104, 32, 107)
                    elif select is not None and hasattr(select, "select"):
                        try:
                            _, w, x = select.select([], [s], [s], 0)
                            if w:
                                return True
                            if x:
                                try:
                                    s.send(b"")
                                    return True
                                except OSError as e2:
                                    e2_no = getattr(e2, "errno", e2.args[0] if e2.args else None)
                                    return e2_no in (111, 104, 32, 107)
                        except Exception:
                            pass
                    await _sleep_ms(100)
    except Exception:
        pass
    finally:
        if s is not None:
            try:
                s.close()
            except Exception:
                pass

    # 2. Fallback UDP DNS probe to router/DNS (in case TCP port 80 is silently dropped)
    target_dns = dns_ip if (dns_ip and dns_ip != "0.0.0.0") else gw_ip
    udp_sock = None
    try:
        udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp_sock.setblocking(False)
        dns_q = b"\x12\x34\x01\x00\x00\x01\x00\x00\x00\x00\x00\x00\x01a\x00\x00\x01\x00\x01"
        udp_sock.sendto(dns_q, (target_dns, 53))
        deadline = _ticks_ms() + 1500
        while _ticks_diff(deadline, _ticks_ms()) > 0:
            _feed_opt_wdt()
            try:
                data = udp_sock.recv(64)
                if data:
                    return True
            except OSError:
                pass
            await _sleep_ms(50)
    except Exception:
        pass
    finally:
        if udp_sock is not None:
            try:
                udp_sock.close()
            except Exception:
                pass

    return False

class WifiManager:

    def __init__(self):
        self.sta = network.WLAN(network.STA_IF)
        self.ap = network.WLAN(network.AP_IF)
        self.led = Pin("LED", Pin.OUT)
        self.mode = "INIT"
        self.ip = "0.0.0.0"
        self._sta_fails = 0
        self.net_gen = 0
        self._probe_fails = 0
        self._last_probe_ms = _ticks_ms()
        self.radio_resets = 0
        self._wdt = None
        self._has_real_ssid = bool(WIFI_SSID and WIFI_SSID != "YOUR_WIFI_SSID")

    def set_wdt(self, wdt):
        self._wdt = wdt

    def _feed_wdt(self):
        if self._wdt is not None:
            try:
                self._wdt.feed()
            except Exception:
                pass

    def _set_hostname(self):
        try:
            network.hostname(HOSTNAME)
        except Exception:
            pass

    def _sta_link_ok(self):
        try:
            if not self.sta.isconnected():
                return False
            st_fn = getattr(self.sta, "status", None)
            if st_fn is not None:
                st = st_fn()
                if isinstance(st, int) and st < 3:
                    return False
            return self.sta.ifconfig()[0] != "0.0.0.0"
        except Exception:
            return False

    def _apply_sta_success(self):
        try:
            self.sta.config(pm=0xA11140)  # Disable aggressive power-save after reconnect
        except Exception:
            pass
        self.ip = self.sta.ifconfig()[0]
        self.mode = "STA"
        self._sta_fails = 0
        self._probe_fails = 0
        self._last_probe_ms = _ticks_ms()
        self.net_gen += 1
        self.led.value(1)
        print("[WiFi] Connected! IP: {} | URL: http://{}.local".format(self.ip, HOSTNAME))

    def connect_sta(self, timeout_s=WIFI_CONNECT_TIMEOUT_S):
        if not self._has_real_ssid:
            return False

        self.ap.active(False)
        self._set_hostname()
        self.sta.active(True)
        try:
            self.sta.config(pm=0xA11140)
        except Exception:
            pass

        if not self._sta_link_ok():
            print("[WiFi] Connecting to '{}'...".format(WIFI_SSID))
            try:
                self.sta.disconnect()
                time.sleep_ms(200)
            except Exception:
                pass
            self.sta.connect(WIFI_SSID, WIFI_PASS)
            deadline = _ticks_ms() + timeout_s * 1000
            blink = 0
            while not self._sta_link_ok() and _ticks_diff(deadline, _ticks_ms()) > 0:
                blink ^= 1
                self.led.value(blink)
                self._feed_wdt()
                time.sleep_ms(250)

        if self._sta_link_ok():
            self._apply_sta_success()
            return True

        print("[WiFi] Failed to connect to '{}'.".format(WIFI_SSID))
        self.led.value(0)
        return False

    async def connect_sta_async(self, timeout_s=12):
        if not self._has_real_ssid:
            return False

        self.ap.active(False)
        self._set_hostname()
        self.sta.active(True)
        try:
            self.sta.config(pm=0xA11140)
        except Exception:
            pass

        if not self._sta_link_ok():
            print("[WiFi] Reconnecting to '{}'...".format(WIFI_SSID))
            try:
                self.sta.disconnect()
                await _sleep_ms(300)
            except Exception:
                pass
            self.sta.connect(WIFI_SSID, WIFI_PASS)
            deadline = _ticks_ms() + timeout_s * 1000
            blink = 0
            while not self._sta_link_ok() and _ticks_diff(deadline, _ticks_ms()) > 0:
                blink ^= 1
                self.led.value(blink)
                self._feed_wdt()
                await _sleep_ms(250)

        if self._sta_link_ok():
            self._apply_sta_success()
            return True

        self.led.value(0)
        return False

    async def hard_reset_sta_async(self, timeout_s=12):
        self.radio_resets += 1
        print("[WiFi] Full radio interface reset (reset #{})...".format(self.radio_resets))
        try:
            self.sta.disconnect()
        except Exception:
            pass
        try:
            self.sta.active(False)
        except Exception:
            pass
        for _ in range(8):
            self._feed_wdt()
            await _sleep_ms(250)
        return await self.connect_sta_async(timeout_s=timeout_s)

    def start_ap(self):
        try:
            self.sta.active(False)
        except Exception:
            pass
        self._set_hostname()
        self.ap.active(True)
        if AP_PASS and len(AP_PASS) >= 8:
            self.ap.config(essid=AP_SSID, password=AP_PASS)
        else:
            self.ap.config(essid=AP_SSID, security=0)
        self.ip = self.ap.ifconfig()[0]
        self.mode = "AP"
        self._probe_fails = 0
        self._last_probe_ms = _ticks_ms()
        self.net_gen += 1
        self.led.value(1)
        print("[WiFi] AP mode active: '{}' | URL: http://{}".format(AP_SSID, self.ip))

    def start_initial(self):
        if not self.connect_sta():
            self.start_ap()

    def _ap_client_count(self):
        try:
            stations = self.ap.status("stations")
            return len(stations) if stations is not None else 0
        except Exception:
            return 0

    async def watchdog_task(self):
        while True:
            try:
                await asyncio.sleep(WIFI_RETRY_INTERVAL_S)
                if self.mode == "STA":
                    if self._sta_link_ok():
                        self.ip = self.sta.ifconfig()[0]
                        self._sta_fails = 0
                        self.led.value(1)

                        now_ms = _ticks_ms()
                        no_recent_http = (_last_http_ok_ms == 0) or (
                            _ticks_diff(now_ms, _last_http_ok_ms) >= WIFI_PROBE_INTERVAL_S * 1000
                        )
                        if no_recent_http and _ticks_diff(now_ms, self._last_probe_ms) >= WIFI_PROBE_INTERVAL_S * 1000:
                            self._last_probe_ms = now_ms
                            cfg = self.sta.ifconfig()
                            gw_ip = cfg[2] if len(cfg) >= 3 else None
                            dns_ip = cfg[3] if len(cfg) >= 4 else None
                            if gw_ip and gw_ip != "0.0.0.0":
                                alive = await _probe_gateway_once(gw_ip, dns_ip)
                                if alive:
                                    self._probe_fails = 0
                                else:
                                    self._probe_fails += 1
                                    print("[WiFi] Gateway {} unresponsive ({}/{}).".format(
                                        gw_ip, self._probe_fails, WIFI_PROBE_FAILS_RESET))
                                    if self._probe_fails >= WIFI_PROBE_FAILS_RESET:
                                        self._probe_fails = 0
                                        if not await self.hard_reset_sta_async(timeout_s=12):
                                            self._sta_fails += 1
                                            if self._sta_fails >= WIFI_FAILS_BEFORE_AP:
                                                print("[WiFi] Switching to fallback AP mode.")
                                                self.start_ap()
                    else:
                        self._sta_fails += 1
                        print("[WiFi] Connection lost (attempt {}/{}).".format(
                            self._sta_fails, WIFI_FAILS_BEFORE_AP))
                        if self._sta_fails >= 2:
                            ok = await self.hard_reset_sta_async(timeout_s=12)
                        else:
                            ok = await self.connect_sta_async(timeout_s=12)
                        if ok:
                            continue
                        if self._sta_fails >= WIFI_FAILS_BEFORE_AP:
                            print("[WiFi] Switching to fallback AP mode.")
                            self.start_ap()
                elif self.mode == "AP" and self._has_real_ssid:
                    if self._ap_client_count() == 0:
                        if await self.connect_sta_async(timeout_s=12):
                            continue
                        self.start_ap()
            except Exception as exc:
                print("[WiFi] Watchdog error:", exc)
                await asyncio.sleep(5)

async def mdns_responder_task(wifi_mgr):
    sock = None
    joined_ip = None
    last_announce_ms = 0

    def _open_socket(ip_str):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("0.0.0.0", _MDNS_PORT))
        mreq = bytes((224, 0, 0, 251)) + bytes(int(p) for p in ip_str.split("."))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        s.setblocking(False)
        return s

    while True:
        try:
            if wifi_mgr.mode not in ("STA", "AP") or wifi_mgr.ip == "0.0.0.0":
                await _sleep_ms(500)
                continue

            if sock is None or joined_ip != wifi_mgr.ip:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass
                    sock = None
                try:
                    sock = _open_socket(wifi_mgr.ip)
                    joined_ip = wifi_mgr.ip
                    pkt = build_mdns_response(HOSTNAME, wifi_mgr.ip)
                    sock.sendto(pkt, (_MDNS_ADDR, _MDNS_PORT))
                    last_announce_ms = _ticks_ms()
                except OSError:
                    # Port 5353 may already be owned by lwIP native mDNS
                    sock = None
                    await asyncio.sleep(10)
                    continue

            now = _ticks_ms()
            if _ticks_diff(now, last_announce_ms) >= 45000:
                try:
                    sock.sendto(build_mdns_response(HOSTNAME, wifi_mgr.ip), (_MDNS_ADDR, _MDNS_PORT))
                    last_announce_ms = now
                except OSError:
                    pass

            for _ in range(12):
                try:
                    data, addr = sock.recvfrom(512)
                    matched, unicast = parse_mdns_query_matches(data, HOSTNAME)
                    if matched:
                        resp = build_mdns_response(HOSTNAME, wifi_mgr.ip)
                        dest = addr if unicast else (_MDNS_ADDR, _MDNS_PORT)
                        sock.sendto(resp, dest)
                except OSError:
                    break
        except Exception:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass
                sock = None
            await asyncio.sleep(2)

        await _sleep_ms(35)

def render_html_page():
    return """<!DOCTYPE html>
<html lang="ro">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Monitor Centrala Termica</title>
<style>
:root{--bg:#0b1120;--card:#111827;--border:#1f2937;--text:#f8fafc;--muted:#94a3b8}
*{box-sizing:border-box}
body{margin:0;padding:16px;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--text);display:flex;justify-content:center}
.wrap{width:100%;max-width:520px;display:flex;flex-direction:column;gap:14px}
.card{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px}
.head{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap}
.title{font-size:1.05rem;font-weight:700;letter-spacing:.02em}
.pill{font-size:.75rem;padding:4px 10px;border-radius:999px;background:#1e293b;color:var(--muted);border:1px solid var(--border)}
.pill.ok{color:#4ade80;border-color:#14532d;background:#052e16}
.pill.err{color:#f87171;border-color:#7f1d1d;background:#450a0a}
.disp-box{display:flex;flex-direction:column;align-items:center;justify-content:center;padding:22px 12px;background:#050811;border-radius:12px;border:1px solid #1e293b;margin-top:12px}
.disp{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:4.4rem;font-weight:800;letter-spacing:.08em;line-height:1;color:#fb7185;text-shadow:0 0 18px rgba(251,113,133,.35)}
.disp.off{color:#334155;text-shadow:none}
.sub{margin-top:8px;font-size:.82rem;color:var(--muted)}
.leds{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.led-item{display:flex;align-items:center;gap:12px;padding:10px 12px;border-radius:12px;background:#0f172a;border:1px solid var(--border);transition:border-color .15s}
.led-icon{width:44px;height:44px;border-radius:50%;background:#090d16;border:2px solid #334155;color:#475569;display:flex;align-items:center;justify-content:center;flex-shrink:0;transition:all .15s}
.led-icon svg{width:26px;height:26px;display:block}
.led-meta{display:flex;flex-direction:column;gap:3px;min-width:0}
.led-label{font-size:.9rem;font-weight:600;color:var(--muted)}
.led-item.on .led-label,.led-item.blinking .led-label{color:var(--text)}
.led-item.on .led-icon{color:var(--led-color);border-color:var(--led-color);background:#111827;box-shadow:0 0 14px var(--led-color)}
.led-item.blinking{border-color:var(--led-color)}
.led-item.blinking .led-icon{animation:led-blink var(--blink-dur,0.7s) ease-in-out infinite}
@keyframes led-blink{0%,45%{color:var(--led-color);border-color:var(--led-color);background:#111827;box-shadow:0 0 14px var(--led-color)}55%,100%{color:#475569;border-color:#334155;background:#090d16;box-shadow:none}}
.blink-tag{display:none;align-self:flex-start;font-size:.66rem;font-weight:700;letter-spacing:.04em;padding:2px 7px;border-radius:999px;background:#451a03;color:#fde68a;border:1px solid #d97706}
.led-item.blinking .blink-tag{display:inline-block}
.alert{display:none;align-items:center;gap:10px;padding:12px 16px;border-radius:12px;background:#451a03;border:1px solid #f59e0b;color:#fef3c7;font-weight:700;font-size:.95rem}
.alert-dot{width:12px;height:12px;border-radius:50%;background:#f59e0b;box-shadow:0 0 10px #f59e0b;flex-shrink:0;animation:pulse 1s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.25}}
.chart-stats{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;font-size:.78rem;color:var(--muted);margin:8px 0}
.chart-stats b{color:var(--text)}
.chart-wrap{position:relative;width:100%;height:190px;background:#050811;border:1px solid #1e293b;border-radius:10px;padding:6px}
#tempChart{width:100%;height:100%;display:block;touch-action:none}
.btn-test{margin-top:10px;padding:8px 12px;border-radius:8px;border:1px solid #334155;background:#1e293b;color:var(--text);font-size:.8rem;font-weight:600;cursor:pointer}
.btn-test:active{opacity:.8}
details summary{cursor:pointer;font-size:.85rem;color:var(--muted);font-weight:600;user-select:none}
.dbg{margin-top:10px;font-family:ui-monospace,monospace;font-size:.78rem;display:grid;grid-template-columns:auto 1fr;gap:6px 12px;color:#cbd5e1}
.dbg span:nth-child(odd){color:var(--muted)}
.foot{text-align:center;font-size:.74rem;color:var(--muted)}
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <div class="head">
      <div class="title">Centrala Termica</div>
      <div id="busPill" class="pill">Conectare...</div>
    </div>
    <div class="disp-box">
      <div id="dispVal" class="disp off">--</div>
      <div id="dispSub" class="sub">Asteptare date de pe magistrala</div>
    </div>
  </div>

  <div id="doorAlert" class="alert" role="status">
    <span class="alert-dot"></span>
    <span>Usa deschisa</span>
  </div>

  <div class="card">
    <div class="head" style="margin-bottom:10px">
      <div class="title">Martori Status (6 LED)</div>
      <div id="wifiPill" class="pill">--</div>
    </div>
    <div id="ledsGrid" class="leds"></div>
  </div>

  <div class="card">
    <div class="head">
      <div class="title">Istoric Temperatura (24h · 5 min)</div>
      <div id="histPill" class="pill">0 / 288</div>
    </div>
    <div class="chart-stats">
      <span>Min: <b id="statMin">--</b> · Max: <b id="statMax">--</b> · Ultima: <b id="statLast">--</b></span>
      <span id="hoverInfo">Atinge graficul pentru detalii</span>
    </div>
    <div class="chart-wrap">
      <canvas id="tempChart"></canvas>
    </div>
  </div>

  <div class="card">
    <details>
      <summary>Debug magistrala (raw hex / binar)</summary>
      <div class="dbg">
        <span>SEL1 (Unitati):</span><span id="rawU">--</span>
        <span>SEL2 (Zeci):</span><span id="rawZ">--</span>
        <span>SEL_LED (mascat):</span><span id="rawL">--</span>
        <span>SEL_LED (brut):</span><span id="rawLU">--</span>
        <span>Cadre (U/Z/L · respinse):</span><span id="frames">--</span>
        <span>Notificari ntfy:</span><span id="ntfyStat">--</span>
        <span>RAM liber:</span><span id="memFree">--</span>
        <span>Reseturi WiFi:</span><span id="wifiResets">0</span>
      </div>
      <div style="display:flex;gap:8px;flex-wrap:wrap">
        <button id="btnTestNtfy" class="btn-test" type="button" onclick="testNtfy(false)">Test silentios</button>
        <button id="btnTestUrgent" class="btn-test" type="button" style="border-color:#991b1b;color:#fecaca" onclick="testNtfy(true)">Test alarma URGENT</button>
      </div>
    </details>
  </div>
  <div class="foot">Endpoint JSON: <a href="/data" style="color:#60a5fa">/data</a></div>
</div>
<script>
const $ = id => document.getElementById(id);
const ICONS = {
  flame: '<svg viewBox="0 0 32 32" fill="currentColor"><path d="M16 4.5C16 4.5 22.5 11.5 22.5 16.5A6.5 6.5 0 1 1 9.5 16.5C9.5 11.5 16 4.5 16 4.5Z"/><rect x="8.5" y="24.2" width="15" height="3.2" rx="1.6"/></svg>',
  fan: '<svg viewBox="0 0 32 32" fill="currentColor"><circle cx="16" cy="16" r="2.8" fill="none" stroke="currentColor" stroke-width="2.4"/><path d="M15.2 13.2C14.5 8.2 18.5 4.2 23 5.2C24.6 5.6 24.4 7.6 22.2 8.4C19.2 9.4 18.3 11.3 18.1 13.9Z"/><path d="M15.2 13.2C14.5 8.2 18.5 4.2 23 5.2C24.6 5.6 24.4 7.6 22.2 8.4C19.2 9.4 18.3 11.3 18.1 13.9Z" transform="rotate(120 16 16)"/><path d="M15.2 13.2C14.5 8.2 18.5 4.2 23 5.2C24.6 5.6 24.4 7.6 22.2 8.4C19.2 9.4 18.3 11.3 18.1 13.9Z" transform="rotate(240 16 16)"/></svg>',
  pump: '<svg viewBox="0 0 32 32" fill="none" stroke="currentColor"><circle cx="16" cy="16" r="10.2" stroke-width="2.6"/><polyline points="8.8,21.5 16,6.8 23.2,21.5" stroke-width="2.8" stroke-linecap="round" stroke-linejoin="round"/></svg>',
  intervention: '<svg viewBox="0 0 32 32" fill="none" stroke="currentColor"><path d="M8.5 16H23.5V19C23.5 23.2 20.1 26.2 16 26.2C11.9 26.2 8.5 23.2 8.5 19Z" stroke-width="2.6" stroke-linejoin="round"/><path d="M11.5 12V6.5M16 12V4.5M20.5 12V6.5" stroke-width="2.4" stroke-linecap="round"/></svg>',
  temperature: '<svg viewBox="0 0 32 32" fill="currentColor"><rect x="9.8" y="5.5" width="3.4" height="15" rx="1.7"/><circle cx="11.5" cy="22.5" r="3.8"/><rect x="19.8" y="7" width="3.2" height="11.5" rx="1.6"/><circle cx="21.4" cy="22.8" r="1.9"/></svg>',
  temp_prot: '<svg viewBox="0 0 32 32" fill="none" stroke="currentColor"><path d="M11.5 10H7.5V25.5H24.5V10H20.5" stroke-width="2.7" stroke-linecap="round" stroke-linejoin="round"/><path d="M16 19.5V5.5M11.8 9.8L16 5.2L20.2 9.8" stroke-width="2.7" stroke-linecap="round" stroke-linejoin="round"/></svg>'
};
function renderLeds(leds){
  const g = $('ledsGrid');
  if(!g.children.length){
    g.innerHTML = leds.map(l =>
      `<div id="l_${l.key}" class="led-item" style="--led-color:${l.color}"><div class="led-icon">${ICONS[l.key] || ''}</div><div class="led-meta"><div class="led-label">${l.label}</div><div class="blink-tag"></div></div></div>`
    ).join('');
  }
  leds.forEach(l => {
    const el = $('l_' + l.key);
    if(!el) return;
    const tag = el.querySelector('.blink-tag');
    if(l.blinking){
      const hz = l.blink_hz || 1.0;
      const dur = Math.max(0.2, Math.min(2.0, 1.0 / hz)).toFixed(2) + 's';
      if(el.dataset.blinkDur !== dur){
        el.style.setProperty('--blink-dur', dur);
        el.dataset.blinkDur = dur;
      }
      el.classList.add('blinking');
      el.classList.remove('on');
      el.style.borderColor = l.color;
      tag.textContent = `LICARE · ${hz.toFixed(1)} Hz`;
    }else if(l.on){
      el.classList.remove('blinking');
      el.classList.add('on');
      el.style.borderColor = l.color;
    }else{
      el.classList.remove('blinking', 'on');
      el.style.borderColor = '';
    }
  });
}
let browserTimeSent = false;
async function fetchWithTimeout(url, ms){
  const ctrl = (typeof AbortController !== 'undefined') ? new AbortController() : null;
  const tid = ctrl ? setTimeout(() => ctrl.abort(), ms) : null;
  try{
    return await fetch(url, ctrl ? {cache:'no-store', signal: ctrl.signal} : {cache:'no-store'});
  }finally{
    if(tid !== null) clearTimeout(tid);
  }
}
async function poll(){
  try{
    const r = await fetchWithTimeout('/data', 3500);
    const d = await r.json();
    const bp = $('busPill');
    bp.textContent = d.bus_ok ? 'Magistrala activa' : 'Fara semnal';
    bp.className = 'pill ' + (d.bus_ok ? 'ok' : 'err');
    const dv = $('dispVal');
    dv.textContent = d.display || '--';
    dv.className = 'disp' + (d.display === '--' ? ' off' : '');
    if(d.temperature !== null) $('dispSub').textContent = 'Temperatura: ' + d.temperature + ' °C';
    else if(d.numeric_value !== null) $('dispSub').textContent = 'Valoare: ' + d.numeric_value;
    else $('dispSub').textContent = d.display === '--' ? 'Display stins / standby' : 'Cod afisat: ' + d.display;
    if(d.wifi) $('wifiPill').textContent = `${d.wifi.mode} · ${d.wifi.ip}`;
    $('doorAlert').style.display = d.door_open ? 'flex' : 'none';
    if(d.leds) renderLeds(d.leds);
    if(d.raw){
      $('rawU').textContent = `${d.raw.units} (${d.raw.units_bin})`;
      $('rawZ').textContent = `${d.raw.tens} (${d.raw.tens_bin})`;
      $('rawL').textContent = `${d.raw.led} (${d.raw.led_bin})`;
      $('rawLU').textContent = `${d.raw.led_unmasked} (${d.raw.led_unmasked_bin})`;
    }
    if(d.frames) $('frames').textContent = `${d.frames.units} / ${d.frames.tens} / ${d.frames.led} · ${d.frames.dropped || 0}`;
    if(d.ntfy) $('ntfyStat').textContent = `${d.ntfy.last} (trimise: ${d.ntfy.sent || 0})`;
    if(d.mem_free !== undefined && d.mem_free !== null) $('memFree').textContent = `${(d.mem_free / 1024).toFixed(1)} KB`;
    if(d.wifi && d.wifi.resets !== undefined) $('wifiResets').textContent = String(d.wifi.resets);
    if(!d.time_synced && !browserTimeSent){
      browserTimeSent = true;
      fetchWithTimeout('/settime?ts=' + Math.floor(Date.now() / 1000), 2500).then(() => fetchHistory()).catch(() => {});
    }else if(histData === null || (d.history_ver !== undefined && d.history_ver !== lastHistVer)){
      lastHistVer = d.history_ver;
      await fetchHistory();
    }
  }catch(e){
    const bp = $('busPill');
    bp.textContent = 'Eroare Pico W';
    bp.className = 'pill err';
  }finally{
    setTimeout(poll, 750);
  }
}
let histData = null;
let lastHistVer = -1;
let hoverIdx = -1;
function fmtTime(pt, data){
  if(pt[0] !== null){
    const dt = new Date(pt[0] * 1000);
    return dt.toLocaleTimeString('ro-RO', {hour:'2-digit', minute:'2-digit'});
  }
  const ageMin = Math.max(0, Math.round(((data.now_uptime_s || 0) - pt[2]) / 60));
  if(ageMin === 0) return 'acum';
  if(ageMin < 60) return `-${ageMin}m`;
  const h = Math.floor(ageMin / 60), m = ageMin % 60;
  return m ? `-${h}h${m}m` : `-${h}h`;
}
function drawChart(){
  const c = $('tempChart');
  if(!c) return;
  const r = c.getBoundingClientRect();
  if(!r.width || !r.height) return;
  const dpr = window.devicePixelRatio || 1;
  c.width = Math.round(r.width * dpr);
  c.height = Math.round(r.height * dpr);
  const ctx = c.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const W = r.width, H = r.height;
  ctx.clearRect(0, 0, W, H);
  const pts = (histData && histData.points) ? histData.points : [];
  const valid = pts.filter(p => p[1] !== null).map(p => p[1]);
  if(!valid.length){
    ctx.fillStyle = '#64748b';
    ctx.font = '12px system-ui,sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('Asteptare prima citire de temperatura...', W / 2, H / 2);
    $('statMin').textContent = '--';
    $('statMax').textContent = '--';
    $('statLast').textContent = '--';
    return;
  }
  const mn = Math.min(...valid), mx = Math.max(...valid);
  $('statMin').textContent = mn + ' °C';
  $('statMax').textContent = mx + ' °C';
  $('statLast').textContent = valid[valid.length - 1] + ' °C';
  const span = mx - mn;
  const step = span <= 8 ? 2 : (span <= 24 ? 5 : 10);
  let yMin = Math.floor((mn - 2) / step) * step;
  let yMax = Math.ceil((mx + 2) / step) * step;
  while((yMax - yMin) / step < 4){
    if(yMin >= step) yMin -= step;
    else yMax += step;
  }
  const padL = 36, padR = 12, padT = 14, padB = 22;
  const pw = Math.max(10, W - padL - padR), ph = Math.max(10, H - padT - padB);
  const xOf = i => pts.length <= 1 ? padL + pw / 2 : padL + (i / (pts.length - 1)) * pw;
  const yOf = v => padT + (1 - (v - yMin) / (yMax - yMin)) * ph;

  ctx.strokeStyle = 'rgba(148,163,184,0.18)';
  ctx.lineWidth = 1;
  ctx.fillStyle = '#94a3b8';
  ctx.font = '10px ui-monospace,monospace';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for(let v = yMin; v <= yMax; v += step){
    const y = Math.round(yOf(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
    ctx.fillText(v + '°', padL - 6, y);
  }
  ctx.fillStyle = '#64748b';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  const xTicks = pts.length <= 1 ? [0] : [0, Math.floor((pts.length - 1) / 2), pts.length - 1];
  [...new Set(xTicks)].forEach(i => {
    const x = xOf(i);
    ctx.fillText(fmtTime(pts[i], histData), Math.min(W - 18, Math.max(padL + 14, x)), H - padB + 6);
  });

  if(pts.length > 1){
    const grad = ctx.createLinearGradient(0, padT, 0, padT + ph);
    grad.addColorStop(0, 'rgba(251,113,133,0.32)');
    grad.addColorStop(1, 'rgba(251,113,133,0.0)');
    let seg = [];
    const flushSeg = () => {
      if(seg.length >= 2){
        ctx.beginPath();
        ctx.moveTo(seg[0][0], padT + ph);
        seg.forEach(([x, y]) => ctx.lineTo(x, y));
        ctx.lineTo(seg[seg.length - 1][0], padT + ph);
        ctx.closePath();
        ctx.fillStyle = grad;
        ctx.fill();
        ctx.beginPath();
        seg.forEach(([x, y], idx) => idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y));
        ctx.strokeStyle = '#fb7185';
        ctx.lineWidth = 2.2;
        ctx.lineJoin = 'round';
        ctx.stroke();
      }else if(seg.length === 1){
        ctx.beginPath();
        ctx.arc(seg[0][0], seg[0][1], 3.5, 0, Math.PI * 2);
        ctx.fillStyle = '#fb7185';
        ctx.fill();
      }
      seg = [];
    };
    pts.forEach((p, i) => {
      if(p[1] === null) flushSeg();
      else seg.push([xOf(i), yOf(p[1])]);
    });
    flushSeg();
  }

  let lastIdx = -1;
  for(let i = pts.length - 1; i >= 0; i--){ if(pts[i][1] !== null){ lastIdx = i; break; } }
  const hi = (hoverIdx >= 0 && hoverIdx < pts.length && pts[hoverIdx][1] !== null) ? hoverIdx : lastIdx;
  if(hi >= 0){
    const hx = xOf(hi), hy = yOf(pts[hi][1]);
    ctx.save();
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = 'rgba(251,113,133,0.45)';
    ctx.beginPath(); ctx.moveTo(padL, hy); ctx.lineTo(hx, hy); ctx.stroke();
    ctx.strokeStyle = 'rgba(148,163,184,0.35)';
    ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, padT + ph); ctx.stroke();
    ctx.restore();
    ctx.beginPath(); ctx.arc(hx, hy, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = '#fb7185'; ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.fillStyle = '#fecdd3';
    ctx.font = 'bold 10px ui-monospace,monospace';
    ctx.textAlign = hx > W - 52 ? 'right' : 'left';
    ctx.textBaseline = hy < padT + 14 ? 'top' : 'bottom';
    ctx.fillText(pts[hi][1] + '°C', hx + (hx > W - 52 ? -7 : 7), hy + (hy < padT + 14 ? 7 : -6));
    $('hoverInfo').textContent = `${fmtTime(pts[hi], histData)} · ${pts[hi][1]} °C`;
  }
}
async function fetchHistory(){
  try{
    const r = await fetchWithTimeout('/history', 3500);
    histData = await r.json();
    const hp = $('histPill');
    const n = (histData.points || []).length;
    const tsrc = histData.time_source === 'ntp' ? 'NTP OK' : (histData.time_source === 'browser' ? 'Ora browser' : 'Fara ora');
    hp.textContent = `${n} / ${histData.max_points} · ${tsrc}`;
    hp.className = 'pill ' + (histData.time_synced ? 'ok' : '');
    drawChart();
  }catch(e){}
}
const tc = $('tempChart');
const pickPoint = ev => {
  if(!histData || !histData.points || !histData.points.length) return;
  const rect = tc.getBoundingClientRect();
  const cx = ev.touches ? ev.touches[0].clientX : ev.clientX;
  const rel = Math.max(0, Math.min(1, (cx - rect.left - 36) / Math.max(10, rect.width - 48)));
  hoverIdx = Math.round(rel * (histData.points.length - 1));
  drawChart();
};
tc.addEventListener('pointermove', pickPoint);
tc.addEventListener('touchstart', pickPoint, {passive:true});
tc.addEventListener('mouseleave', () => { hoverIdx = -1; drawChart(); });
window.addEventListener('resize', drawChart);
async function testNtfy(urgent){
  const btn = $(urgent ? 'btnTestUrgent' : 'btnTestNtfy');
  const origTxt = urgent ? 'Test alarma URGENT' : 'Test silentios';
  btn.disabled = true;
  btn.textContent = 'Se trimite...';
  try{
    const r = await fetchWithTimeout(urgent ? '/test-ntfy?mode=urgent' : '/test-ntfy', 3500);
    const d = await r.json();
    $('ntfyStat').textContent = d.ok ? 'Trimis in coada spre ntfy.sh' : (d.error || 'Eroare');
  }catch(e){
    $('ntfyStat').textContent = 'Eroare comunicare Pico W';
  }finally{
    setTimeout(() => { btn.disabled = false; btn.textContent = origTxt; }, 1500);
  }
}
poll();
</script>
</body>
</html>"""

_HTML_BYTES = render_html_page().encode("utf-8")
_HTML_VIEW = memoryview(_HTML_BYTES)

_latest_state = {
    "display": "--",
    "tens": "",
    "units": "",
    "dp_tens": False,
    "dp_units": False,
    "temperature": None,
    "numeric_value": None,
    "door_open": False,
    "leds": [],
    "leds_map": {},
    "leds_blinking": {},
    "bus_ok": False,
    "history_ver": 0,
    "history_count": 0,
    "time_synced": False,
    "time_source": "none",
    "mem_free": _get_mem_free(),
    "ntfy": _ntfy_status,
    "frames": {"units": 0, "tens": 0, "led": 0, "dropped": 0},
    "raw": {},
    "wifi": {"mode": "INIT", "ip": "0.0.0.0", "hostname": HOSTNAME + ".local", "resets": 0},
}
_latest_json_bytes = json.dumps(_latest_state).encode("utf-8")
_active_http = 0
gc.collect()

async def _drain_with_timeout(writer, timeout_s=HTTP_IO_TIMEOUT_S):
    await asyncio.wait_for(writer.drain(), timeout_s)

async def _stream_history_response(writer, history, now_ts, now_uptime_s):
    now_ts_json = "null" if now_ts is None else str(int(now_ts))
    head = (
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: application/json; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Connection: close\r\n\r\n"
        '{{"interval_s":{},"max_points":{},"time_synced":{},"time_source":{},'
        '"now_ts":{},"now_uptime_s":{},"version":{},"points":['
    ).format(
        history.interval_s,
        history.max_points,
        "true" if history.time_synced else "false",
        json.dumps(_time_source),
        now_ts_json,
        int(now_uptime_s),
        history.version,
    ).encode("utf-8")
    writer.write(head)
    await _drain_with_timeout(writer)

    batch = []
    first = True
    for ts, up, temp in history.iter_points():
        ts_s = "null" if ts is None else str(ts)
        temp_s = "null" if temp is None else str(temp)
        item = "[{},{},{}]".format(ts_s, temp_s, up)
        batch.append(item if first else "," + item)
        first = False
        if len(batch) >= 16:
            writer.write("".join(batch).encode("utf-8"))
            batch.clear()
            await _drain_with_timeout(writer)

    if batch:
        writer.write("".join(batch).encode("utf-8"))
        batch.clear()
        await _drain_with_timeout(writer)

    writer.write(b"]}")
    await _drain_with_timeout(writer)

async def _close_writer_safe(writer):
    try:
        writer.close()
    except Exception:
        pass
    try:
        await asyncio.wait_for(writer.wait_closed(), 1.0)
    except Exception:
        pass

async def _write_chunked(writer, data, chunk_size=1400, timeout_s=HTTP_IO_TIMEOUT_S):
    mv = memoryview(data)
    total = len(mv)
    for pos in range(0, total, chunk_size):
        writer.write(mv[pos:pos + chunk_size])
        await _drain_with_timeout(writer, timeout_s)

def _write_json_bytes(writer, body):
    headers = (
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: application/json; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Content-Length: {}\r\n"
        "Connection: close\r\n\r\n"
    ).format(len(body)).encode("utf-8")
    writer.write(headers)
    writer.write(body)

def _parse_query_ts(query_str):
    for pair in query_str.split("&"):
        if pair.startswith("ts="):
            try:
                return int(pair[3:])
            except Exception:
                return None
    return None

async def _handle_http_client(reader, writer):
    global _ntp_synced, _time_source, _active_http, _last_http_ok_ms
    if _active_http >= HTTP_MAX_CONCURRENT:
        try:
            writer.write(b"HTTP/1.1 503 Busy\r\nContent-Length: 4\r\nConnection: close\r\n\r\nBusy")
            await _drain_with_timeout(writer, 1.0)
        except Exception:
            pass
        finally:
            await _close_writer_safe(writer)
        return

    _active_http += 1
    try:
        req_line = await asyncio.wait_for(reader.readline(), 1.0)
        if not req_line:
            return
        for _ in range(24):
            hdr = await asyncio.wait_for(reader.readline(), 0.5)
            if not hdr or hdr == b"\r\n":
                break

        parts = _decode_bytes(req_line).split()
        raw_url = parts[1] if len(parts) >= 2 else "/"
        if "?" in raw_url:
            path, query = raw_url.split("?", 1)
        else:
            path, query = raw_url, ""

        if path == "/data":
            _write_json_bytes(writer, _latest_json_bytes)
            await _drain_with_timeout(writer)
        elif path == "/history":
            await _stream_history_response(writer, _history, get_unix_time(), get_uptime_s())
        elif path == "/favicon.ico":
            writer.write(b"HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n")
            await _drain_with_timeout(writer)
        elif path == "/settime":
            ts = _parse_query_ts(query)
            ok = False
            if ts is not None and 1700000000 < ts < 2200000000 and _time_source != "ntp":
                _set_rtc_from_unix(ts)
                _ntp_synced = True
                _time_source = "browser"
                _history.on_ntp_sync(ts, get_uptime_s())
                ok = True
            _write_json_bytes(writer, json.dumps({"ok": ok, "time_source": _time_source}).encode("utf-8"))
            await _drain_with_timeout(writer)
        elif path == "/test-ntfy":
            if not (NTFY_ENABLED and NTFY_TOPIC.strip()):
                resp = {"ok": False, "error": "Completeaza NTFY_TOPIC in main.py"}
            else:
                if "mode=urgent" in query:
                    enqueue_ntfy(
                        "URGENT: Test alarma!",
                        "Test alarma critica (trebuie sa sune si pe silentios via MacroDroid).",
                        "urgent",
                        "rotating_light",
                    )
                else:
                    enqueue_ntfy(
                        "Centrala Termica: Test",
                        "Test notificare silentioasa (fara sunet).",
                        "low",
                        "white_check_mark",
                    )
                resp = {"ok": True}
            _write_json_bytes(writer, json.dumps(resp).encode("utf-8"))
            await _drain_with_timeout(writer)
        elif path in ("/", "/index.html"):
            headers = (
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: text/html; charset=utf-8\r\n"
                "Cache-Control: no-store\r\n"
                "Content-Length: {}\r\n"
                "Connection: close\r\n\r\n"
            ).format(len(_HTML_BYTES)).encode("utf-8")
            writer.write(headers)
            await _drain_with_timeout(writer)
            await _write_chunked(writer, _HTML_VIEW)
        else:
            body = b"404 Not Found"
            writer.write(
                b"HTTP/1.1 404 Not Found\r\nContent-Length: 13\r\nConnection: close\r\n\r\n" + body
            )
            await _drain_with_timeout(writer)

        _last_http_ok_ms = _ticks_ms()
    except MemoryError:
        gc.collect()
    except Exception:
        pass
    finally:
        _active_http -= 1
        await _close_writer_safe(writer)

async def _decoder_task(wifi_mgr, wdt=None):
    global _latest_state, _latest_json_bytes, _wdt
    frame_filter = FrameFilter()
    decoder = BoilerDecoder()
    alert_mgr = AlertManager()
    last_log_sig = None
    last_json_sig = None
    last_json_ms = _ticks_ms()
    last_restart_ms = _ticks_ms()
    last_decode_ms = _ticks_ms() - DECODE_INTERVAL_MS
    last_alert_s = -1
    gc_counter = 0
    wdt_failed = False

    while True:
        try:
            if ENABLE_WDT and _wdt is None and not wdt_failed and get_uptime_s() >= WDT_BOOT_DELAY_S:
                try:
                    _wdt = machine.WDT(timeout=8000)
                    wifi_mgr.set_wdt(_wdt)
                    print("[SYS] Hardware watchdog active (8s).")
                except Exception:
                    wdt_failed = True
            _feed_opt_wdt(wdt)
            now_ms = _ticks_ms()
            drained = 0
            while _sm.rx_fifo() and drained < 16:
                frame_filter.feed_word(_sm.get(), now_ms)
                drained += 1

            # Re-sync PIO automatically if the bus has been silent for > 2s
            if (
                drained == 0
                and (frame_filter.last_rx_ms == 0 or _ticks_diff(now_ms, frame_filter.last_rx_ms) > 2000)
                and _ticks_diff(now_ms, last_restart_ms) > 2000
            ):
                _sm.restart()
                last_restart_ms = now_ms

            if _ticks_diff(now_ms, last_decode_ms) >= DECODE_INTERVAL_MS:
                last_decode_ms = now_ms
                state = decoder.update(
                    frame_filter.raw_units,
                    frame_filter.seq_units,
                    frame_filter.raw_tens,
                    frame_filter.seq_tens,
                    frame_filter.raw_led,
                    frame_filter.seq_led,
                    now_ms,
                    frame_filter.last_rx_ms,
                    frame_filter.dropped,
                )
                uptime_s = get_uptime_s()
                _history.record(state["temperature"], state["bus_ok"], uptime_s, get_unix_time())
                if uptime_s != last_alert_s:
                    last_alert_s = uptime_s
                    for title, msg, prio, tags in alert_mgr.evaluate(state, uptime_s):
                        enqueue_ntfy(title, msg, prio, tags)

                state["history_ver"] = _history.version
                state["history_count"] = len(_history)
                state["time_synced"] = _history.time_synced
                state["time_source"] = _time_source
                state["mem_free"] = _get_mem_free()
                state["ntfy"] = dict(_ntfy_status)
                state["wifi"] = {
                    "mode": wifi_mgr.mode,
                    "ip": wifi_mgr.ip,
                    "hostname": HOSTNAME + ".local",
                    "resets": wifi_mgr.radio_resets,
                }
                _latest_state = state

                blink_flags = tuple(l["blinking"] for l in state["leds"])
                json_sig = (
                    state["display"],
                    state["raw"]["led"],
                    blink_flags,
                    state["bus_ok"],
                    state["history_ver"],
                    state["time_synced"],
                    _time_source,
                    _ntfy_status["sent"],
                    _ntfy_status["last"],
                )
                if json_sig != last_json_sig or _ticks_diff(now_ms, last_json_ms) >= 500:
                    _latest_json_bytes = json.dumps(state).encode("utf-8")
                    last_json_sig = json_sig
                    last_json_ms = now_ms

                if DEBUG_SERIAL:
                    sig = (state["display"], state["raw"]["led"], blink_flags, state["bus_ok"])
                    if sig != last_log_sig:
                        last_log_sig = sig
                        active_parts = []
                        for l in state["leds"]:
                            if l["blinking"]:
                                active_parts.append("{}[BLINK {}Hz]".format(l["key"], l["blink_hz"]))
                            elif l["on"]:
                                active_parts.append(l["key"])
                        door_txt = " | DOOR OPEN" if state["door_open"] else ""
                        print("[SNIFFER] bus={} | display='{}' (T={} U={}) | LED={} ({}){}".format(
                            "OK" if state["bus_ok"] else "NO_SIG",
                            state["display"],
                            state["raw"]["tens"],
                            state["raw"]["units"],
                            ",".join(active_parts) if active_parts else "none",
                            state["raw"]["led"],
                            door_txt,
                        ))

                gc_counter += 1
                if gc_counter >= 15 or (state["mem_free"] is not None and state["mem_free"] < 80000):
                    gc_counter = 0
                    gc.collect()
        except Exception as exc:
            print("[DECODER] Error:", exc)

        await _sleep_ms(DECODER_POLL_MS)

async def _http_server_supervisor(wifi_mgr):
    server = None
    bound_gen = -1
    try:
        while True:
            try:
                if server is None or bound_gen != wifi_mgr.net_gen:
                    if server is not None:
                        try:
                            server.close()
                            if hasattr(server, "wait_closed"):
                                await asyncio.wait_for(server.wait_closed(), 1.0)
                        except Exception:
                            pass
                        server = None
                        gc.collect()
                        await _sleep_ms(150)

                    gen = wifi_mgr.net_gen
                    try:
                        server = await asyncio.start_server(_handle_http_client, "0.0.0.0", 80, backlog=4)
                    except TypeError:
                        server = await asyncio.start_server(_handle_http_client, "0.0.0.0", 80)
                    bound_gen = gen
                    print("[HTTP] Server listening on port 80 (gen={}, {}: {}).".format(
                        bound_gen, wifi_mgr.mode, wifi_mgr.ip
                    ))
            except Exception as exc:
                print("[HTTP] Server error (retrying):", exc)
                if server is not None:
                    try:
                        server.close()
                    except Exception:
                        pass
                    server = None
            await asyncio.sleep(1)
    finally:
        if server is not None:
            try:
                server.close()
            except Exception:
                pass

async def main():
    init_sniffer_hardware()
    wifi_mgr = WifiManager()
    wifi_mgr.start_initial()
    if ALERT_ON_BOOT:
        enqueue_ntfy(
            "Centrala Termica: Pornire",
            "Pico W a pornit ({}: {}).".format(wifi_mgr.mode, wifi_mgr.ip),
            "default",
            "information_source",
        )

    if ENABLE_WDT:
        print("[SYS] Hardware watchdog armed in {}s...".format(WDT_BOOT_DELAY_S))

    await asyncio.gather(
        _decoder_task(wifi_mgr),
        wifi_mgr.watchdog_task(),
        mdns_responder_task(wifi_mgr),
        ntp_sync_task(wifi_mgr, _history),
        ntfy_worker_task(wifi_mgr),
        _http_server_supervisor(wifi_mgr),
    )

if __name__ == "__main__":
    try:
        asyncio.run(main())
    finally:
        asyncio.new_event_loop()
