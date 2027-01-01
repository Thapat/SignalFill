"""SignalFill: check the analog inputs and outputs of an I/O module over Modbus.

    python signalfill.py          (Mac: python3 signalfill.py)

A handheld calibrator is connected by USB, the module by Modbus. Press Start on a port,
click a cell in a spreadsheet, then press the shortcut key: the number beside the mouse
pointer is pasted. The window can stay on top of all other programs.

  Inputs    the calibrator sends V, mA or    the pasted number is the raw Modbus value
            a sensor signal (PT100, TC ...)
  Outputs   Modbus sends V or mA, with a     the pasted number is the calibrator reading
            scale to the register value

Needs: pyserial, pynput.
"""
import configparser
import ctypes
import json
import locale
import math
import os
import queue
import re
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import traceback
import uuid
from collections import deque, namedtuple

APP = "SignalFill"
VERSION = "2.6.0"
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(HERE, "signalfill_settings.json")
LOG_FILE = os.path.join(HERE, "signalfill_log.txt")
LOCK_PORT = 8549                        # shows that the program already runs

# The calibrator is found by the USB number of its maker and the start of its model name.
CALIBRATOR_USB, CALIBRATOR_MODEL = 0x0B21, "CA5"

# What the calibrator can send to an input. low and high are its limits. function and range
# are its commands, digits the decimals it takes, first the values to begin with.
Signal = namedtuple("Signal", "name unit low high function range digits first")
SIGNALS = {
    "V": Signal("V", "V", -33, 33, "SF0", "SR2", 3, "0 2.5 5 7.5 10"),
    "I": Signal("mA", "mA", -24, 24, "SF1", "SR0", 3, "0 5 10 15 20"),
    "PT100": Signal("PT100", "°C", -200, 800, "SF4", "SR0", 1, "0 100 200 300 400"),
    "PT1000": Signal("PT1000", "°C", -200, 630, "SF4", "SR6", 1, "0 100 200 300 400"),
    "J": Signal("TC type J", "°C", -210, 1200, "SF3", "SR2", 1, "0 200 400 600 800"),
    "K": Signal("TC type K", "°C", -200, 1372, "SF3", "SR0", 1, "0 300 600 900 1200"),
    "N": Signal("TC type N", "°C", -200, 1300, "SF3", "SR7", 1, "0 300 600 900 1200"),
    "R": Signal("TC type R", "°C", -20, 1767, "SF3", "SR4", 1, "0 400 800 1200 1600"),
    "S": Signal("TC type S", "°C", -20, 1768, "SF3", "SR6", 1, "0 400 800 1200 1600"),
    "T": Signal("TC type T", "°C", -250, 400, "SF3", "SR3", 1, "-100 0 100 200 300"),
    "B": Signal("TC type B", "°C", 600, 1820, "SF3", "SR5", 1, "600 900 1200 1500 1800"),
    "E": Signal("TC type E", "°C", -250, 1000, "SF3", "SR1", 1, "0 200 400 600 800"),
}
OUTPUTS = {"V": 55, "I": 60}            # what it can measure at an output, plus and minus
FORMATS = {"uint16": ">H", "int16": ">h", "uint32": ">I", "int32": ">i", "float32": ">f"}

DEFAULTS = {
    "inputs": [{"id": "a1", "name": "AI 1", "signal": "V", "area": "holding", "register": 0,
                "type": "float32"}],
    "outputs": [],
    # inputs: V, mA or °C for the calibrator to send. outputs: V or mA for Modbus to send
    "steps": {**{"in" + kind: s.first for kind, s in SIGNALS.items()}, "outV": "0 2 4 6 8 10",
              "outI": "4 8 12 16 20"},
    # outputs: low to high in V or mA is first to last in the register. This is 1 to 1
    "scale": {"V_low": 0, "V_high": 10, "V_first": 0, "V_last": 10,
              "I_low": 0, "I_high": 20, "I_first": 0, "I_last": 20},
    # inputs: optional, only to show the register in V, mA or °C too. Empty is raw values only
    "in_scale": {f"{kind}_{end}": value for kind in SIGNALS for end, value in (
        ("low", 4 if kind == "I" else 0), ("high", {"V": 10, "I": 20}.get(kind, 100)),
        ("first", ""), ("last", ""))},
    "modbus": {"role": "client", "link": "tcp", "host": "192.168.1.100", "port": 502,
               "serial": "", "baud": 9600, "parity": "N", "stopbits": 1, "unit": 1,
               "order": "CDAB", "timeout": 3},
    "calibrator": "auto", "socket": "A",
    "hotkey": "F9", "move": "down", "advance": True, "settle": 2, "on_top": True,
}
CHOICES = {"role": ("client", "server"), "link": ("tcp", "rtu"), "parity": ("N", "E", "O"),
           "stopbits": (1, 2), "order": ("ABCD", "CDAB", "BADC", "DCBA"),
           "hotkey": ("F9", "Shift", "Control"), "move": ("down", "right", "stay"),
           "socket": ("A", "B")}


class DeviceError(RuntimeError):
    pass


class Refused(DeviceError):
    """The device answered, but it did not accept the request."""

    def __init__(self, text, code=0):
        super().__init__(text)
        self.code = code


class Closed(DeviceError):
    """The other side has closed the connection."""


def log(text):
    """Details of unexpected errors, for the person who looks after the program."""
    if text == log.last:                # the same problem again and again
        return
    log.last = text
    try:
        big = os.path.exists(LOG_FILE) and os.path.getsize(LOG_FILE) > 200_000
        with open(LOG_FILE, "w" if big else "a", encoding="utf-8") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  version {VERSION}\n{text}\n")
    except OSError:
        pass


log.last = ""


# ---------------------------------------------------------------- settings
def load_config():
    cfg = json.loads(json.dumps(DEFAULTS))
    try:
        with open(CONFIG_FILE, encoding="utf-8-sig") as f:
            merge(cfg, json.load(f))
    except FileNotFoundError:
        pass
    except (OSError, ValueError, AttributeError) as e:
        log(f"The settings file cannot be read, so the defaults are used: {e}")
        try:                            # keep it: the next change makes a new file
            os.replace(CONFIG_FILE, CONFIG_FILE + ".damaged")
        except OSError:
            pass
    return cfg


def merge(cfg, new):
    """Copy known settings. Anything that makes no sense is left out."""
    def usable(key, value):
        if key in CHOICES:
            return value in CHOICES[key]
        return isinstance(value, (str, int, float))
    for key, value in new.items():
        if key in ("steps", "modbus", "scale", "in_scale"):
            if isinstance(value, dict):
                cfg[key].update({k: v for k, v in value.items()
                                 if k in cfg[key] and usable(k, v)})
        elif key in ("inputs", "outputs"):
            if isinstance(value, list):
                cfg[key] = clean_rows(value, SIGNALS if key == "inputs" else OUTPUTS)
        elif key in cfg and usable(key, value):
            cfg[key] = value


def clean_rows(rows, signals):
    result, ids = [], set()
    for r in rows:
        if not isinstance(r, dict):
            continue
        name = str(r.get("id") or "")
        if not name or name in ids:
            name = uuid.uuid4().hex[:8]
        ids.add(name)
        register = r.get("register", "")
        result.append({"id": name, "name": str(r.get("name", "")).strip(),
                       "signal": r["signal"] if r.get("signal") in tuple(signals) else "V",
                       "area": "input" if r.get("area") == "input" else "holding",
                       "register": register if isinstance(register, (str, int, float)) else "",
                       "type": r["type"] if r.get("type") in tuple(FORMATS) else "uint16"})
    return result


def save_config(cfg):
    temporary = CONFIG_FILE + ".tmp"
    with open(temporary, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)
    for n in range(5):
        try:
            os.replace(temporary, CONFIG_FILE)
            return
        except PermissionError:         # a virus scanner or a backup program reads the file
            if n == 4:
                raise
            time.sleep(0.05)


# ---------------------------------------------------------------- ports as an .ini file
SCALE = ("low", "high", "first", "last")
INI_HEAD = """; SignalFill ports. You can change this file in a text editor and import it again.
; signal:        {}
;                (outputs: V or mA)
; output scale:  V or mA = register. Without it the scale is 1 to 1
; input scale:   V, mA or °C = register, to see these units too. Without it you see raw values
; register type: holding or input (only for inputs)
; data type:     {}
"""


def ports_to_ini(cfg):
    """All ports, and the values to send for the kinds of signal that they have."""
    lines, values = [], []
    for side, title, short in (("inputs", "Input", "in"), ("outputs", "Output", "out")):
        for n, r in enumerate(cfg[side], 1):
            lines += ["", f"[{title} {n}]", "name = " + " ".join(r["name"].split()),
                      f"signal = {SIGNALS[r['signal']].name}"]
            if side == "inputs":
                lines.append(f"register type = {r['area']}")
            lines += [f"register = {r['register']}", f"data type = {r['type']}"]
        for kind, s in SIGNALS.items():
            if any(r["signal"] == kind for r in cfg[side]):
                text = " ".join(str(cfg["steps"][short + kind]).split())
                values.append(f"{side} {s.name} = {text}")
    head = INI_HEAD.format(", ".join(s.name for s in SIGNALS.values()), ", ".join(FORMATS))
    lines += ["", "[Values to send]"] + values
    for side, name, title in (("outputs", "scale", "[Output scale]"),
                              ("inputs", "in_scale", "[Input scale]")):
        used = [k for k in SIGNALS if any(r["signal"] == k for r in cfg[side])
                and (side == "outputs" or in_unit(cfg, k, 0))]
        if used:
            lines += ["", title]
        for kind in used:
            a, b, c, d = (str(cfg[name][f"{kind}_{end}"]).strip() for end in SCALE)
            unit = SIGNALS[kind].unit
            lines.append(f"{SIGNALS[kind].name} = {a} to {b} {unit} = register {c} to {d}")
    return head + "\n".join(lines) + "\n"


def ports_from_ini(text):
    """{"inputs": rows, "outputs": rows, "steps": values, "scale": ..., "in_scale": ...}. A
    ValueError tells what is wrong. A wrong register or value is no error here: the window marks
    it in red."""
    ini = configparser.ConfigParser(interpolation=None, default_section="\0")
    try:
        ini.read_string(text)
    except configparser.DuplicateSectionError as e:
        raise ValueError(f"[{e.section}] is in the file two times.") from None
    except configparser.DuplicateOptionError as e:
        raise ValueError(f"[{e.section}] has two lines with \"{e.option}\".") from None
    except configparser.Error:
        raise ValueError("This is not a ports file of SignalFill.") from None
    names = {}
    for kind, s in SIGNALS.items():
        names[kind.lower()] = names[s.name.lower()] = kind
        if s.name.startswith("TC"):
            names[f"tc {kind}".lower()] = kind
    found = {"inputs": [], "outputs": [], "steps": {}, "scale": {},
             "in_scale": dict(DEFAULTS["in_scale"])}     # no line in the file: no scale

    def one_of(section, key, known):
        value = " ".join(ini[section].get(key, "").split())
        if value.lower() not in known:
            raise ValueError(f"[{section}] {key}: " + (
                f"\"{value[:30]}\" is not known." if value else "nothing is given."))
        return known[value.lower()]
    for section in ini.sections():
        title = " ".join(section.lower().split())
        if title == "values to send":
            for key, value in ini[section].items():
                side, _, name = " ".join(key.split()).partition(" ")
                kind = names.get(name)
                if side not in ("inputs", "outputs") or not kind or (
                        side == "outputs" and kind not in OUTPUTS):
                    raise ValueError(f"[{section}] \"{key[:30]}\" is not known.")
                found["steps"][("in" if side == "inputs" else "out") + kind] = " ".join(
                    value.split())
            continue
        if title in ("output scale", "input scale"):
            known, name = (OUTPUTS, "scale") if title == "output scale" else (SIGNALS, "in_scale")
            for key, value in ini[section].items():
                kind = names.get(" ".join(key.split()))
                m = re.fullmatch(r"(\S+) to (\S+)(?: \S{0,3}[vac])? ?= ?(?:register )?"
                                 r"(\S+) to (\S+)", " ".join(value.lower().split()))
                if kind not in known or not m:
                    raise ValueError(f"[{section}] {key[:30]}: write it like this: "
                                     "0 to 10 V = register 0 to 27648")
                found[name].update({f"{kind}_{end}": m[n] for n, end in enumerate(SCALE, 1)})
            continue
        m = re.fullmatch(r"(input|output) ?\d+", title)
        if not m:
            raise ValueError(f"The section [{section[:30]}] is not known.")
        inputs = m[1] == "input"
        for key in ini[section]:
            if key not in ("name", "signal", "register type", "register", "data type"):
                raise ValueError(f"[{section}] \"{key[:30]}\" is not known.")
        found[m[1] + "s"].append({
            "name": " ".join(ini[section].get("name", "").split()),
            "signal": one_of(section, "signal", {
                k: v for k, v in names.items() if inputs or v in OUTPUTS}),
            "area": one_of(section, "register type", {"holding": "holding", "input": "input"})
            if inputs and "register type" in ini[section] else "holding",
            "register": ini[section].get("register", ""),
            "type": one_of(section, "data type", {k: k for k in FORMATS})})
    if not found["inputs"] and not found["outputs"]:
        raise ValueError("There are no ports in this file.")
    for kind in OUTPUTS:                # a file from before version 2.5: its numbers went to the
        if "out" + kind in found["steps"] and kind + "_low" not in found["scale"]:
            found["scale"].update({k: v for k, v in DEFAULTS["scale"].items()
                                   if k[0] == kind})        # register as they are, so 1 to 1
    for side in ("inputs", "outputs"):
        found[side] = clean_rows(found[side], SIGNALS if side == "inputs" else OUTPUTS)
    return found


def read_text(path):
    """A text file, also when an editor has saved it in another encoding."""
    with open(path, "rb") as f:
        data = f.read(1_000_001)
    if len(data) > 1_000_000:
        raise ValueError("This file is too big for a ports file.")
    if data[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return data.decode("utf-16", "replace")
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError:
        return data.decode(locale.getpreferredencoding(False), "replace")


def size_of(row):
    return struct.calcsize(FORMATS[row["type"]]) // 2


def is_whole(value, low, high):
    try:
        return float(value) == int(float(value)) and low <= int(float(value)) <= high
    except (TypeError, ValueError, OverflowError):
        return False


def whole(value):
    """'502' -> 502. Use is_whole() first."""
    return int(float(value))


def numbers(text):
    """'0 2.5; 5' -> [0.0, 2.5, 5.0]. In '0 2,5 5' the comma is a decimal sign."""
    text = str(text).strip()
    if re.search(r"[\s;]", text) and "." not in text:
        text = re.sub(r"(?<=\d),(?=\d)", ".", text)
    values = [float(x) for x in re.split(r"[\s;,]+", text) if x]
    if not all(math.isfinite(v) for v in values):
        raise ValueError("not a number")
    return values


def scale_of(cfg, kind, name="scale"):
    """(low, high, first, last): low to high in V, mA or °C is first to last in the register."""
    scale = tuple(float(str(cfg[name][f"{kind}_{end}"]).replace(",", ".")) for end in SCALE)
    if not all(map(math.isfinite, scale)) or scale[0] == scale[1] or scale[2] == scale[3]:
        raise ValueError("no scale")
    return scale


def in_unit(cfg, kind, raw):
    """The register value of an input in V, mA or °C, with 13825 -> "12.001 mA". It is "" when
    this kind of input has no scale, or when there is no value yet."""
    try:
        low, high, first, last = scale_of(cfg, kind, "in_scale")
        value = low + (float(raw) - first) * (high - low) / (last - first)
    except (ValueError, TypeError):
        return ""
    if not math.isfinite(value):
        return ""
    unit, digits = SIGNALS[kind].unit, SIGNALS[kind].digits
    if unit == "°C" and abs((high - low) / (last - first)) < 0.05:
        digits = 2                      # the register holds hundredths of a degree
    text = f"{value:.{digits}f}" if abs(value) < 1e6 else f"{value:.3g}"
    return f"{text if float(text) else text.lstrip('-')} {unit}"


def to_register(row, value, scale):
    """The register value for V or mA. It is refused if a whole number can't hold it well."""
    low, high, first, last = scale
    number = first + (value - low) * (last - first) / (high - low)
    if not math.isfinite(number):
        raise Refused("The scale gives no usable register value.")
    if row["type"] != "float32":
        exact, number = number, int(round(number))
        if abs(exact - number) > 0.0005 * abs(last - first):    # 0.05 % of the scale
            raise Refused(f"{plain(float(value))} {SIGNALS[row['signal']].unit} would be "
                          f"{plain(round(exact, 4))} in the register, but this data type has only "
                          "whole numbers. Choose Float32 or set the scale.")
    pack(row, number)                   # refuses a number that does not fit
    return number


def check(cfg):
    """Return {field: problem} for everything that is not right yet."""
    bad, names, used = {}, {}, {}
    server = cfg["modbus"]["role"] == "server"
    for side in ("inputs", "outputs"):
        for row in cfg[side]:
            key, name = f"{side}.{row['id']}", row["name"]
            if not name:
                bad[key + ".name"] = "Type a name."
            elif name.lower() in names:
                bad[key + ".name"] = "This name is already used."
            names[name.lower()] = True
            if not is_whole(row["register"], 0, 65536 - size_of(row)):
                bad[key + ".register"] = "Type a whole number from 0 to 65535."
                continue
            first = whole(row["register"])
            area = "all" if server else row["area"] if side == "inputs" else "out"
            for a in range(first, first + size_of(row)):
                if (area, a) in used:
                    bad[key + ".register"] = f"Register {a} is already used by {used[area, a]}."
                used.setdefault((area, a), name or "another port")
    for key, text in cfg["steps"].items():
        try:
            values = numbers(text)
        except ValueError:
            bad["steps." + key] = "Use numbers with a space between them."
            continue
        if key.startswith("in"):
            s = SIGNALS[key[2:]]
            if not values or not all(s.low <= v <= s.high for v in values):
                bad["steps." + key] = f"{s.name}: use values from {s.low} to {s.high} {s.unit}."
        elif not all(abs(v) <= OUTPUTS[key[3:]] for v in values):
            unit, most = SIGNALS[key[3:]].unit, OUTPUTS[key[3:]]
            bad["steps." + key] = (f"{unit} outputs: type the values in {unit}, from -{most} to {most}. "
                                   "The scale makes the register value.")
    for kind in OUTPUTS:
        for end in SCALE:
            try:
                scale_of({"scale": {**DEFAULTS["scale"], f"{kind}_{end}":
                                    cfg["scale"][f"{kind}_{end}"]}}, kind)
            except ValueError:
                bad[f"scale.{kind}_{end}"] = "Scale: type a number."
        try:
            scale = scale_of(cfg, kind)
        except ValueError:
            bad.setdefault(f"scale.{kind}_high", "Scale: use two different numbers on each side.")
            continue
        if "steps.out" + kind not in bad:
            for row in cfg["outputs"]:
                try:
                    for v in numbers(cfg["steps"]["out" + kind]) if row["signal"] == kind else ():
                        to_register(row, v, scale)
                except Refused as e:
                    bad[f"outputs.{row['id']}.type"] = f"{row['name']}: {e}"
    for kind in SIGNALS:                # the scale of an input is optional
        boxes = {end: str(cfg["in_scale"][f"{kind}_{end}"]).strip() for end in SCALE}
        if not boxes["first"] and not boxes["last"]:
            continue
        wrong = []
        for end, text in boxes.items():
            try:
                if not math.isfinite(float(text.replace(",", "."))):
                    wrong.append(end)
            except ValueError:
                wrong.append(end)
        for end in wrong:
            bad[f"in_scale.{kind}_{end}"] = ("Scale: type a number, or leave both register boxes "
                                             "empty.")
        if not wrong and not in_unit(cfg, kind, 0):
            bad[f"in_scale.{kind}_high"] = "Scale: use two different numbers on each side."
    m = cfg["modbus"]
    if m["link"] == "tcp":
        if m["role"] == "client" and not str(m["host"]).strip():
            bad["modbus.host"] = "Type the IP address of the module."
        elif m["role"] == "client" and re.search(r"[\s/:]|\.\.|^\.", str(m["host"]).strip()):
            bad["modbus.host"] = "Type only the IP address, for example 192.168.1.100."
        if not is_whole(m["port"], 1, 65535):
            bad["modbus.port"] = "Type a number from 1 to 65535."
    else:
        if not m["serial"]:
            bad["modbus.serial"] = "Choose the port of the RS-485 adapter."
        if not is_whole(m["baud"], 300, 1000000):
            bad["modbus.baud"] = "Type the baud rate."
    low, high = (0, 255) if m["link"] == "tcp" else (1, 247)
    if not is_whole(m["unit"], low, high):
        bad["modbus.unit"] = f"Type a number from {low} to {high}."
    for key, holder, low, high in (("modbus.timeout", m, 0.2, 60), ("settle", cfg, 0, 60)):
        try:
            if not low <= float(holder[key.split(".")[-1]]) <= high:
                raise ValueError
        except (TypeError, ValueError):
            bad[key] = f"Type a number from {low} to {high}."
    return bad


# ------------------------------------------------------------------ Modbus
def open_serial(m, timeout):
    import serial
    try:
        return serial.Serial(m["serial"], whole(m["baud"]), parity=m["parity"],
                             stopbits=m["stopbits"], timeout=timeout, write_timeout=2)
    except (serial.SerialException, OSError, ValueError) as e:
        raise DeviceError(f"Cannot open {m['serial']}. Is the adapter connected, and is no "
                          "other program using it?") from e


def quiet_time(m):
    """RTU needs a pause of 3.5 characters between two messages."""
    return max(0.004, 38.5 / whole(m["baud"]))


class Modbus:
    """Small Modbus client: functions 3, 4, 6 and 16, over TCP or RTU."""
    ERRORS = {1: "function not supported", 2: "register address does not exist",
              3: "value not accepted", 4: "device failure", 6: "device busy",
              10: "the gateway cannot reach the module",
              11: "the module behind the gateway does not answer"}
    alive = True

    def __init__(self, m):
        """m is the "modbus" part of the settings."""
        self.m, self.unit, self.tcp = dict(m), whole(m["unit"]), m["link"] == "tcp"
        self.timeout, self.tid, self.used = float(m["timeout"]), 0, time.monotonic()
        self.only_16 = False            # the module does not know function 6
        self.open()

    def open(self):
        if not self.tcp:
            self.link = open_serial(self.m, self.timeout)
            return
        host = str(self.m["host"]).strip()
        try:
            self.link = socket.create_connection((host, whole(self.m["port"])), self.timeout)
        except (OSError, UnicodeError) as e:
            raise DeviceError(f"No answer from {host}, port {self.m['port']}. Check the address "
                              "and the network cable.") from e

    @staticmethod
    def crc(data):
        value = 0xFFFF
        for byte in data:
            value ^= byte
            for _ in range(8):
                value = (value >> 1) ^ 0xA001 if value & 1 else value >> 1
        return struct.pack("<H", value)

    def _recv(self, n):
        data = b""
        while len(data) < n:
            part = self.link.recv(n - len(data)) if self.tcp else self.link.read(n - len(data))
            if not part and self.tcp:
                raise ConnectionResetError
            if not part:
                raise socket.timeout
            data += part
        return data

    def _ask_tcp(self, pdu):
        self.tid = self.tid % 65535 + 1
        self.link.sendall(struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, self.unit) + pdu)
        while True:                     # skip late answers to old requests
            tid, protocol, length, _ = struct.unpack(">HHHB", self._recv(7))
            if protocol or not 3 <= length <= 254:
                raise DeviceError("The answer is not Modbus. Check the address and the port.")
            reply = self._recv(length - 1)
            if tid == self.tid:
                return reply

    def _ask_rtu(self, pdu):
        frame = bytes([self.unit]) + pdu
        time.sleep(quiet_time(self.m))
        self.link.reset_input_buffer()
        self.link.write(frame + self.crc(frame))
        head = self._recv(3)
        more = 2 if head[1] & 0x80 else head[2] + 2 if pdu[0] in (3, 4) else 5
        frame = head + self._recv(more)
        if self.crc(frame[:-2]) != frame[-2:] or frame[0] != self.unit:
            raise DeviceError("Corrupted Modbus reply. Check baud rate, parity and wiring.")
        return frame[1:-2]

    def _ask(self, pdu):
        """One question and its answer, with every problem in plain words."""
        try:
            return self._ask_tcp(pdu) if self.tcp else self._ask_rtu(pdu)
        except DeviceError:
            raise
        except socket.timeout as e:
            raise DeviceError("The module did not answer. Check the cable and the unit ID.") from e
        except Exception as e:          # also what serial ports raise when they are unplugged
            raise Closed("The module closed the connection. Perhaps it allows only one program "
                         "at a time." if self.tcp else
                         "The RS-485 adapter was disconnected.") from e

    def request(self, fc, body):
        """Ask, and ask once more if that can help: a disturbed line, a busy module, or a
        connection that the module has closed because it was not used for a while."""
        pdu = bytes([fc]) + body
        idle = time.monotonic() - self.used > 5
        for last in (False, True):
            try:
                reply = self._ask(pdu)
            except DeviceError as e:
                gone = isinstance(e, Closed)
                if last or self.tcp and not (idle or gone):
                    raise
                time.sleep(0.1)
                if self.tcp or gone:
                    self.close()
                    self.open()
                continue
            if reply[0] == fc | 0x80 and len(reply) > 1 and reply[1] == 6 and not last:
                time.sleep(0.3)
                continue
            break
        self.used = time.monotonic()
        if reply[0] == fc | 0x80 and len(reply) > 1:
            raise Refused(f"The module refused the request: "
                          f"{self.ERRORS.get(reply[1], 'error')} (code {reply[1]}).", reply[1])
        if reply[0] != fc:
            raise DeviceError("Unexpected Modbus reply.")
        return reply[1:]

    def read(self, area, address, count):
        data = self.request(3 if area == "holding" else 4, struct.pack(">HH", address, count))
        if len(data) != 1 + 2 * count:
            raise DeviceError("Unexpected Modbus reply length.")
        return data[1:]

    def write(self, address, data):
        if len(data) == 2 and not self.only_16:
            try:
                self.request(6, struct.pack(">H", address) + data)
                return
            except Refused as e:
                if e.code != 1:
                    raise
                self.only_16 = True
        self.request(16, struct.pack(">HHB", address, len(data) // 2, len(data)) + data)

    def wait(self):
        pass                            # each write was already confirmed

    def written(self, address, count):
        return math.inf                 # each reading comes straight from the module

    def close(self):
        self.link.close()


class ModbusServer:
    """Registers of this computer when another system (PLC, SCADA) is the client.

    The other system writes the module inputs here and reads the outputs from here.
    Input and holding registers are the same memory. The subclasses add TCP or RTU.
    """

    def __init__(self, m):
        self.regs, self.written_at, self.read_at, self.pending = {}, {}, {}, {}
        self.lock, self.timeout = threading.Lock(), float(m["timeout"])
        self.last_request, self.alive, self.closed = -1e9, True, False

    def connected(self):
        return time.monotonic() - self.last_request < max(5.0, self.timeout)

    def _load(self, address, count):
        self.read_at.update(dict.fromkeys(range(address, address + count), time.monotonic()))
        return bytes([2 * count]) + b"".join(
            struct.pack(">H", self.regs.get(a, 0)) for a in range(address, address + count))

    def _store(self, address, data):
        for a, (v,) in enumerate(struct.iter_unpack(">H", data), address):
            self.regs[a], self.written_at[a] = v, time.monotonic()

    def _answer(self, pdu):
        """Reply to one request: functions 3, 4, 6, 16 and 23."""
        fc = pdu[0]

        def refuse(code):
            return bytes([fc | 0x80, code])
        if fc not in (3, 4, 6, 16, 23):
            return refuse(1)
        if len(pdu) < 5:
            return refuse(3)
        address, count = struct.unpack(">HH", pdu[1:5])
        to, data = address, pdu[3:5]                        # function 6
        if fc in (3, 4, 23) and not 1 <= count <= 125:
            return refuse(3)
        if fc != 6 and address + count > 65536:
            return refuse(2)
        if fc in (16, 23):
            head = 6 if fc == 16 else 10
            if len(pdu) < head:
                return refuse(3)
            to, n = struct.unpack(">HH", pdu[head - 5:head - 1])
            data = pdu[head:]
            if not 1 <= n <= 123 or len(data) != 2 * n or pdu[head - 1] != 2 * n:
                return refuse(3)
            if to + n > 65536:
                return refuse(2)
        with self.lock:
            self.last_request = time.monotonic()
            if fc in (6, 16, 23):
                self._store(to, data)
            return pdu[:5] if fc in (6, 16) else bytes([fc]) + self._load(address, count)

    def read(self, area, address, count):
        """The registers as the other system wrote them. Gives it time for the first write."""
        start, span = time.monotonic(), range(address, address + count)
        while True:
            if not self.alive:
                raise DeviceError("The RS-485 adapter was disconnected.")
            if not self.connected():
                raise Refused("Nothing has connected to this computer by Modbus yet.")
            with self.lock:
                if all(a in self.written_at for a in span):
                    return b"".join(struct.pack(">H", self.regs[a]) for a in span)
            if time.monotonic() - start > self.timeout:
                raise Refused(f"The other system has not written register {address} yet.")
            time.sleep(0.05)

    def written(self, address, count):
        """When the oldest of these registers was written."""
        with self.lock:
            return min(self.written_at.get(a, -1e9) for a in range(address, address + count))

    def write(self, address, data):
        with self.lock:
            for a, (v,) in enumerate(struct.iter_unpack(">H", data), address):
                self.regs[a] = v
            self.pending[address] = time.monotonic()

    def wait(self):
        """Wait until the client has read every value written since the last call."""
        start = time.monotonic()
        while time.monotonic() - start < self.timeout:
            with self.lock:
                self.pending = {a: t for a, t in self.pending.items()
                                if self.read_at.get(a, 0) <= t}
                if not self.pending:
                    return
            time.sleep(0.02)
        late, self.pending = sorted(self.pending), {}
        raise Refused(f"The other system did not read register {late[0]}, so the output "
                      "may not have changed.")


class TcpServer(ModbusServer):
    def __init__(self, m):
        super().__init__(m)
        self.clients = set()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.bind(("0.0.0.0", whole(m["port"])))
            self.sock.listen(5)
        except (OSError, OverflowError) as e:
            self.sock.close()
            raise DeviceError(f"Port {m['port']} is not free on this computer. Close the "
                              "other Modbus program, or use another port.") from e
        threading.Thread(target=self._accept, daemon=True).start()

    def connected(self):
        return bool(self.clients)

    def _accept(self):
        while True:
            try:
                client, _ = self.sock.accept()
            except OSError:             # closed by us, or a client that left too early
                if self.closed:
                    return
                time.sleep(0.05)
                continue
            self.clients.add(client)
            threading.Thread(target=self._serve, args=(client,), daemon=True).start()

    @staticmethod
    def _recv(client, n):
        data = b""
        while len(data) < n:
            part = client.recv(n - len(data))
            if not part:
                raise OSError("closed")
            data += part
        return data

    def _serve(self, client):
        try:
            while True:
                tid, proto, length, unit = struct.unpack(">HHHB", self._recv(client, 7))
                if proto != 0 or not 2 <= length <= 254:
                    return
                reply = self._answer(self._recv(client, length - 1))
                client.sendall(struct.pack(">HHHB", tid, 0, len(reply) + 1, unit) + reply)
        except OSError:
            pass
        finally:
            self.clients.discard(client)
            client.close()

    def close(self):
        self.closed = True
        try:                            # wakes accept(), so the port is free at once
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        for client in list(self.clients):
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class RtuServer(ModbusServer):
    def __init__(self, m):
        super().__init__(m)
        self.unit, self.pause = whole(m["unit"]), quiet_time(m)
        self.link = open_serial(m, 0.05)
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    @staticmethod
    def _length(buf):
        """Length of the request at the start of buf, or None if not known yet."""
        if len(buf) < 2:
            return None
        if buf[1] in (16, 23):
            at = 6 if buf[1] == 16 else 10
            return at + 3 + buf[at] if len(buf) > at else None
        return 8 if buf[1] <= 6 else None

    def _find(self, buf):
        """The first complete request for this unit in buf, and what comes after it.
        The line also carries requests to other units and their answers."""
        for n in range(len(buf) - 7):
            if buf[n] == self.unit:
                need = self._length(buf[n:])
                frame = buf[n:n + need] if need else b""
                if need and len(frame) == need and Modbus.crc(frame[:-2]) == frame[-2:]:
                    return frame, buf[n + need:]
        return None, buf

    def _serve(self):
        buf = b""
        try:
            while not self.closed:
                data = self.link.read(max(1, self.link.in_waiting))
                buf = (buf + data)[-600:]
                frame, buf = self._find(buf)
                if frame:
                    reply = frame[:1] + self._answer(frame[1:-2])
                    time.sleep(self.pause)
                    self.link.write(reply + Modbus.crc(reply))
                elif not data:                      # a pause ends every request
                    buf = b""
        except Exception:                           # the port was closed or unplugged
            self.alive = False

    def close(self):
        self.closed = True
        self.thread.join(timeout=1)
        self.link.close()


# -------------------------------------------------------------- calibrator
def find_calibrator(choice):
    """Open the calibrator. choice is "auto" or the name of a serial port."""
    from serial.tools import list_ports
    found = [p for p in list_ports.comports()
             if (p.vid == CALIBRATOR_USB if choice == "auto" else p.device == choice)]
    # It has two ports, which Windows names UART and MODEM. We need the first.
    found.sort(key=lambda p: ("UART" not in str(p.description), "MODEM" in str(p.description),
                              p.device))
    if not found:
        raise DeviceError("No calibrator found" + (f" on {choice}" if choice != "auto" else "")
                          + ". Connect its USB cable and switch it on.")
    problem = None
    for p in found:
        device = None
        try:
            device = Calibrator(p.device)
            name = device.cmd("*IDN?")
            if CALIBRATOR_MODEL in name:
                device.output_off()
                return device, name
            problem = problem or DeviceError(f"The device on {p.device} is not a supported "
                                             "calibrator.")
        except DeviceError as e:
            problem = problem or e
        if device:
            device.close()
    raise problem


class Calibrator:
    """Commands and answers are lines of text. FUNCTION 2 sends, FUNCTION 1 measures."""

    def __init__(self, port):
        import serial
        try:
            self.ser = serial.Serial(port, 9600, timeout=2, write_timeout=2)
        except (serial.SerialException, OSError, ValueError) as e:
            raise DeviceError(f"The calibrator on {port} is used by another program. Close that "
                              "program.") from e
        time.sleep(0.3)
        self.range = None

    def cmd(self, text):
        try:
            self.ser.reset_input_buffer()
            self.ser.write((text + "\r\n").encode("ascii"))
            reply = self.ser.readline().decode("ascii", "replace").strip()
        except Exception as e:          # serial ports raise many things when unplugged
            raise Closed("The connection to the calibrator was lost. Check the USB "
                         "cable.") from e
        if not reply:
            raise DeviceError("The calibrator did not answer. Check the USB cable, or switch "
                              "the calibrator off and on.")
        if reply.upper().replace(" ", "").startswith("ERR"):
            raise Refused(f"The calibrator refused the command {text} ({reply}).")
        return reply

    def output_off(self):
        self.cmd("SO0")

    def setting(self, text):
        """A setting that only matters sometimes. Older calibrators do not know them all."""
        try:
            self.cmd(text)
        except Refused:
            pass

    # FUNCTION 2: source
    def prepare_source(self, kind, socket):
        self.output_off()
        self.cmd(SIGNALS[kind].function)
        self.setting("SSC0")            # normal display, not percent
        if SIGNALS[kind].name.startswith("TC"):
            self.setting("TM1" if socket == "A" else "TM0")     # small plug, or H and L
            self.setting("JC1")         # compensate the temperature of H and L
        self.range = None

    def source(self, kind, value):
        signal = SIGNALS[kind]
        wanted, digits = signal.range, signal.digits
        if kind == "V" and abs(value) <= 5:
            wanted, digits = "SR1", 4   # the 5 V range is far more accurate than the 30 V range
        text = f"{value:.{digits}f}"
        text = text if float(text) else text.lstrip("-")
        if wanted != self.range or not self.sending():
            self.range = None
            self.output_off()           # change range with the output off
            self.cmd(wanted)
            self.cmd("SD" + text)
            self.cmd("SO1")
            self.range = wanted
        else:
            self.cmd("SD" + text)

    def sending(self):
        """It switches its output off by itself, for example when a mA loop is open."""
        return self.cmd("SO?").replace(" ", "") != "SO0"

    # FUNCTION 1: measure
    def prepare_measure(self, kind):
        self.output_off()
        self.cmd("MF0,0" if kind == "V" else "MF0,1")
        self.setting("HD0")             # no held reading
        self.setting("MSC0")            # normal display, not percent
        self.range = None
        try:
            if self.cmd("VO?").replace(" ", "") != "VO0":
                self.cmd("VO0")         # 24 V loop supply off
        except Refused as e:
            if "ERR13" not in str(e).upper().replace(" ", ""):
                raise                   # 13: not possible in this state, so it is off

    def measure(self, kind):
        """The reading as text, with the digits of the calibrator. None while it changes."""
        if self.range is None:
            self.cmd("MR0,0")                       # 5 V, or 50 mA
            self.range = "MR0,0"
            return None
        reply = self.cmd("OD0")
        m = re.search(r"([+-]?\s*\d+\.?\d*)\s*E([+-]\d+)", reply)
        if not m:
            return None
        text, exponent = m.group(1).replace(" ", ""), int(m.group(2))
        value, over = float(text), abs(float(text)) >= 99999
        if kind == "V":
            # The 5 V range reads to 6 V and is much more accurate than the 50 V range.
            volts = 99 if over else abs(value * 10 ** exponent)
            wanted = "MR0,2" if volts > 5.8 else "MR0,0" if volts < 5.2 else self.range
            if wanted != self.range:
                self.cmd(wanted)
                self.range = wanted
                return None
        if over:
            return "over"
        if exponent != (0 if kind == "V" else -3):
            text = f"{value * 10 ** exponent * (1000 if kind == 'I' else 1):.4f}"
        return text.lstrip("+")

    def close(self):
        self.ser.close()


# ------------------------------------------------------------- one register
def swap(data, order):
    if len(data) == 4 and order in ("CDAB", "DCBA"):
        data = data[2:] + data[:2]
    if order in ("BADC", "DCBA"):
        data = b"".join(data[n:n + 2][::-1] for n in range(0, len(data), 2))
    return data


def plain(value):
    """A raw value as text. Floats get 7 digits, as many as a 32-bit float holds."""
    if isinstance(value, int) or value == 0:
        return str(int(value))
    text = f"{value:.7g}"
    if "e+" in text:
        return f"{value:.0f}"
    if "e" in text or len(text.split(".")[-1]) > 9:
        text = f"{value:.9f}".rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


class Module:
    def __init__(self, m):
        self.order, self.server = m["order"], m["role"] == "server"
        kind = (TcpServer if m["link"] == "tcp" else RtuServer) if self.server else Modbus
        self.bus = kind(m)

    def read(self, row):
        data = self.bus.read(row["area"], whole(row["register"]), size_of(row))
        return struct.unpack(FORMATS[row["type"]], swap(data, self.order))[0]

    def written(self, row):
        """When the value of this port was written, if another system writes it."""
        return self.bus.written(whole(row["register"]), size_of(row))

    def write(self, row, value):
        self.bus.write(whole(row["register"]), swap(pack(row, value), self.order))
        self.bus.wait()

    def close(self):
        self.bus.close()


def pack(row, value):
    try:
        return struct.pack(FORMATS[row["type"]],
                           value if row["type"] == "float32" else int(round(value)))
    except (struct.error, OverflowError, ValueError):
        raise Refused(f"{plain(float(value))} does not fit in a {row['type']} register.") from None


# ------------------------------------------------------------------ engine
class Steady:
    """Says when a value has come to rest. Noise does not matter, but creeping does: a slow
    module can need many seconds to reach its final value."""

    def __init__(self, still, refresh):
        """still: seconds to watch. refresh: seconds until the device has a new reading."""
        self.still, self.refresh, self.state, self.calm = still, refresh, "moving", 0
        self.last, self.many = deque(), deque(maxlen=8)

    def add(self, now, value, small):
        """A new reading. small is a change without a meaning. The answer is "still",
        "noise" for strong noise without a direction, or "moving"."""
        self.last.append((now, value))
        while len(self.last) > 1 and now - self.last[1][0] >= self.still:
            self.last.popleft()
        if not self.many or now - self.many[-1][0] >= self.refresh:
            self.many.append((now, value))
        last, many = [v for _, v in self.last], [v for _, v in self.many]
        if now - self.last[0][0] < self.still:
            self.state = "moving"
        elif max(last) - min(last) <= small * (3 if self.state == "still" else 1):
            self.state, self.calm = "still", 3
        else:                           # compare the older half with the newer half
            half, spread = len(many) // 2, max(many) - min(many)
            drift = abs(sum(many[half:]) / (len(many) - half) - sum(many[:half]) / max(half, 1))
            limit = 0.25 if self.state == "moving" else 0.4
            self.calm = self.calm + 1 if len(many) > 5 and drift <= limit * spread else 0
            self.state = "moving" if self.calm < 3 else (
                "still" if spread <= 25 * small else "noise")
        return self.state


class Engine(threading.Thread):
    """Owns the devices. Everything that touches them runs in this one thread."""
    LOST = {"calibrator": "The connection to the calibrator was lost. Check the USB cable.",
            "modbus": "The Modbus connection was lost. Check the cable and the module."}
    # The calibrator refreshes its reading once per second. A value must rest for longer.
    REFRESH, STILL = 1.0, 1.2

    def __init__(self, cfg):
        super().__init__(daemon=True)
        self.cfg, self.jobs, self.finished = cfg, queue.Queue(), threading.Event()
        self.calibrator = self.modbus = None
        self.used = {}                  # settings that the open connections were made with
        self.status = {"calibrator": ["off", ""], "modbus": ["off", ""]}
        self.busy_with = "calibrator"   # the device in use, to know which one was lost
        self.active = None              # what is being measured, see job_start()
        self.next = None                # (side, port id) that comes after a finished port
        self.waiting = False            # the shortcut key may start that port
        self.steady, self.changed, self.kept = None, 0.0, 0.0
        self.value, self.ready = None, False
        self.pasted = {}                # port id -> {step number: pasted text}
        self.message, self.warning, self.news = "", "", ""      # two problems, one good news
        self.app_focus, self.app_over, self.flash = True, False, None
        self.keys = Helper("--keys", self.from_keys)
        self.pointer = Helper("--pointer")
        self.key_state = {"trusted": True, "error": ""}
        self.paste_done = queue.Queue()

    # ---- called from other threads
    def do(self, name, *args):
        self.jobs.put((name, args))

    def snapshot(self):
        a = self.active
        return {
            "calibrator": self.status["calibrator"], "modbus": self.modbus_status(),
            "active": a and {k: a[k] for k in (
                "side", "id", "step", "steps", "sent", "manual", "register")},
            "next": self.next, "waiting": self.waiting,
            "value": self.value, "ready": self.ready, "pasted": self.pasted,
            "slow": bool(a) and not self.ready and (
                time.monotonic() - self.changed > a["settle"] + 5),
            "message": self.message, "warning": self.warning, "news": self.news,
            "keys": {**self.key_state, "running": self.keys.running()},
            "pointer": self.pointer.running()}

    def from_keys(self, data):
        """A line from the shortcut-key helper."""
        if "hotkey" in data:
            self.do("hotkey")
        elif "pasted" in data:
            self.paste_done.put(data["pasted"])
        else:
            self.key_state.update(data)

    # ---- main loop
    def run(self):
        self.keys.send({"hotkey": self.cfg["hotkey"]})
        while not self.finished.is_set():
            try:
                name, args = self.jobs.get(
                    timeout=0.15 if self.active or self.waiting or self.flash else 0.4)
            except queue.Empty:
                name = None
            try:
                if name:
                    getattr(self, "job_" + name)(*args)
                elif self.active:
                    self.poll()
            except Exception as e:
                self.failed(e)
            self.show_pointer()

    def failed(self, e):
        """Stop, and mark the device that caused the error."""
        if isinstance(e, DeviceError):
            text = str(e)
        elif isinstance(e, OSError):
            text = self.LOST[self.busy_with]
        else:
            text = f"Something went wrong. The details are in {os.path.basename(LOG_FILE)}."
            log(traceback.format_exc())
        self.end(text)
        if not isinstance(e, Refused):
            self.drop(self.busy_with, text)

    # ---- connections
    def drop(self, which, text="", status="error"):
        device = getattr(self, which)
        setattr(self, which, None)
        self.status[which] = [status, text]
        if device:
            try:
                device.close()
            except Exception:
                pass

    def modbus_status(self):
        """For a server, say whether the other system has connected."""
        status, bus = self.status["modbus"], getattr(self.modbus, "bus", None)
        if isinstance(bus, ModbusServer):
            if not bus.alive:
                return ["error", "The RS-485 adapter was disconnected."]
            return ["on", "Connected"] if bus.connected() else ["connecting", status[1]]
        return status

    def wanted(self, which):
        return json.dumps(self.cfg[which])

    def connect(self, which):
        """Open one device, unless it is open with the same settings."""
        device = getattr(self, which)
        if device and self.used.get(which) == self.wanted(which) and getattr(
                getattr(device, "bus", None), "alive", True):
            return True
        self.drop(which, "", "connecting")
        self.used[which] = self.wanted(which)
        try:
            if which == "calibrator":
                device, text = find_calibrator(self.cfg["calibrator"])
                text = " ".join(x.strip() for x in text.split(",")[1:3])
            else:
                m = self.cfg["modbus"]
                problem = next((t for k, t in check(self.cfg).items()
                                if k.startswith("modbus.")), None)
                if problem:
                    raise DeviceError(problem)
                device = Module(m)
                where = m["serial"] if m["link"] == "rtu" else str(m["host"]).strip()
                text = where if m["role"] == "client" else (
                    f"Waiting on port {m['port']}" if m["link"] == "tcp" else f"Waiting on {where}")
            setattr(self, which, device)
            self.status[which] = ["on", text]
            return True
        except ImportError:
            self.status[which] = ["error", "Python package pyserial is missing."]
        except Exception as e:
            if not isinstance(e, DeviceError):
                log(traceback.format_exc())
            self.status[which] = ["error", str(e)]
        return False

    def job_connect(self):
        if self.active:                 # never leave a running signal without its connection
            self.message = "Press Stop first."
            return
        self.message = ""
        for which in ("calibrator", "modbus"):
            self.connect(which)

    def job_disconnect(self):
        self.end("")
        for which in ("calibrator", "modbus"):
            self.drop(which, "", "off")

    def job_config(self, new):
        merge(self.cfg, new)
        self.keys.send({"hotkey": self.cfg["hotkey"]})
        if self.next and not self.port(*self.next):
            self.job_forget()           # the port was removed

    # ---- measuring
    def port(self, side, port):
        return next((r for r in self.cfg[side] if r["id"] == port), None)

    def job_start(self, side, port):
        """Start one port."""
        self.flash = None
        self.end("")
        self.job_forget()
        row = self.port(side, port)
        if not row:
            return
        kind, key = row["signal"], ("in" if side == "inputs" else "out") + row["signal"]
        for field, text in check(self.cfg).items():
            if field.startswith(f"{side}.{port}.") or field == "steps." + key:
                raise Refused(text if text.startswith(f"{row['name']}: ") else
                              f"{row['name'] or 'This port'}: {text}")
            if side == "outputs" and field.startswith(f"scale.{kind}_"):
                raise Refused(f"{SIGNALS[kind].name} outputs: {text}")
            if field == "settle":
                raise Refused(f"Waiting time: {text}")
        for last in (False, True):
            calibrator, module = self.connect("calibrator"), self.connect("modbus")
            if side == "inputs" and not module:
                raise Refused("Modbus is not connected. " + self.status["modbus"][1])
            if side == "outputs" and not calibrator:
                raise Refused("The calibrator is not connected. " + self.status["calibrator"][1])
            manual = not (calibrator if side == "inputs" else module)   # the sender is missing
            steps = [] if manual else numbers(self.cfg["steps"][key])
            if not manual and not steps:
                raise Refused(f"Type the values to send for {SIGNALS[kind].name} outputs in "
                              "Ports.")
            self.busy_with = "calibrator"
            try:
                if side == "outputs":
                    self.calibrator.prepare_measure(kind)
                elif calibrator:
                    self.calibrator.prepare_source(kind, self.cfg["socket"])
                break
            except DeviceError as e:    # the USB cable was out for a moment: open it again
                if last or isinstance(e, Refused):
                    raise
                self.drop("calibrator", "", "connecting")
        self.warning = ""
        settle, watch = float(self.cfg["settle"]), (self.STILL, 0)
        if side == "outputs":
            settle, watch = max(settle, 1.5 * self.REFRESH), (self.STILL, self.REFRESH)
        self.active = {"side": side, "id": port, "row": row, "kind": kind, "steps": steps,
                       "step": None, "sent": None, "manual": manual, "touched": False,
                       "settle": settle, "watch": watch, "register": None,
                       "scale": scale_of(self.cfg, kind) if side == "outputs" else None}
        self.pasted[port] = {}
        self.value, self.ready = None, False
        self.steady, self.changed = Steady(*watch), time.monotonic()
        if steps:
            self.send(0, steps[0])

    def send(self, step, value):
        """Send one value. step is None for a value that the user typed."""
        a = self.active
        if self.finished.is_set():
            raise DeviceError("The program is closing.")
        self.value, self.ready = None, False
        a["step"], a["sent"] = step, value
        if a["side"] == "outputs":
            a["register"] = to_register(a["row"], value, a["scale"])
        self.busy_with = "calibrator" if a["side"] == "inputs" else "modbus"
        try:
            if a["side"] == "inputs":
                self.calibrator.source(a["kind"], value)
            else:
                self.modbus.write(a["row"], a["register"])
            a["touched"] = True
        except Refused:                 # nothing was changed by this value
            raise
        except Exception:
            a["touched"] = True         # it may have arrived
            raise
        self.steady = Steady(*a["watch"])
        self.changed = self.kept = time.monotonic()

    def job_step(self, n):
        a = self.active
        if a and 0 <= n < len(a["steps"]):
            self.message = ""
            self.send(n, a["steps"][n])

    def job_send(self, text):
        a = self.active
        if not a or a["manual"]:
            return
        try:
            value = float(text.strip().replace(",", "."))
            if not math.isfinite(value):
                raise ValueError
        except ValueError:
            self.message = "Type a number."
            return
        s = SIGNALS[a["kind"]]
        if a["side"] == "inputs" and not s.low <= value <= s.high:
            self.message = f"Use a value from {s.low} to {s.high} {s.unit}."
            return
        if a["side"] == "outputs":
            if abs(value) > OUTPUTS[a["kind"]]:
                self.message = f"Use a value from -{OUTPUTS[a['kind']]} to {OUTPUTS[a['kind']]} " \
                               f"{s.unit}."
                return
            try:
                to_register(a["row"], value, a["scale"])
            except Refused as e:        # no reason to stop
                self.message = str(e)
                return
        self.message = ""
        self.send(None, value)

    def poll(self):
        """Take one reading."""
        a, now, fresh = self.active, time.monotonic(), True
        if a["side"] == "inputs":
            if not a["manual"]:
                self.busy_with = "calibrator"
                if not self.calibrator.sending():
                    raise Refused("The calibrator has switched its output off. Check the leads, "
                                  "then press Start.")
            self.busy_with = "modbus"
            number = self.modbus.read(a["row"])
            if not math.isfinite(number):
                raise Refused("The register holds no valid number. Check the data type and the "
                              "byte order.")
            text = plain(number)
            # Another system writes this register: wait until it has seen the new signal.
            fresh = a["manual"] or self.modbus.written(a["row"]) >= self.changed
        else:
            if not a["manual"] and now - self.kept > 2:
                # Finds a lost connection, and keeps a module with a watchdog awake.
                self.busy_with, self.kept = "modbus", now
                self.modbus.write(a["row"], a["register"])
            self.busy_with = "calibrator"
            text = self.calibrator.measure(a["kind"])
            if text in (None, "over"):
                self.steady = Steady(*a["watch"])
                self.value, self.ready = text and "Too high", False
                return
            number = float(text)
        self.value = text
        small = 3 if isinstance(number, int) else 0.002 if a["kind"] in OUTPUTS else 0.1
        state = self.steady.add(now, number, max(small, abs(number) * 0.0003))
        waited = now - self.changed
        late = waited > a["settle"] + 6
        self.ready = waited >= a["settle"] and (
            state == "still" and (fresh or late) or state == "noise" and late)

    def end(self, message):
        """Switch the signal off and stop measuring."""
        if self.active:
            self.ready = False
            self.signal_off(self.active)    # first, so the window never says "off" too early
        self.active, self.message, self.news = None, message, ""
        self.value, self.ready = None, False

    def signal_off(self, a):
        """The calibrator stops sending, or the output gets its lowest value."""
        if a["manual"] or not a["touched"]:
            return
        try:
            if a["side"] == "inputs":
                self.calibrator.output_off()
            else:
                self.modbus.write(a["row"], to_register(
                    a["row"], min(a["steps"], key=abs), a["scale"]))
            self.warning = ""
        except Exception:
            self.warning = (
                "The calibrator may still be sending. Press OUTPUT ON/OFF on it."
                if a["side"] == "inputs" else
                f"{a['row']['name']} may still be on. Check the module before you touch the leads.")

    def job_stop(self):
        self.end("")
        self.job_forget()

    def job_forget(self):
        """Do not wait for the next port any longer."""
        self.next, self.waiting, self.news = None, False, ""

    # ---- the shortcut key
    def job_hotkey(self):
        a = self.active
        if not a and not self.waiting:
            return
        if self.app_focus:
            self.message = "Click a cell in your spreadsheet first, then press the shortcut key."
            return
        if not a:
            self.job_start(*self.next)
            return
        if not self.ready or self.value is None:
            self.flash = ("Wait", time.monotonic() + 0.8)
            return
        text = self.value
        while not self.paste_done.empty():
            self.paste_done.get_nowait()
        self.keys.send({"paste": text, "move": self.cfg["move"]})
        try:
            problem = self.paste_done.get(timeout=5)
        except queue.Empty:
            problem = "the shortcut-key helper does not answer"
        if problem:
            self.message = f"Not pasted: {problem}."
            return
        self.message = ""
        if a["step"] is not None:
            self.pasted.setdefault(a["id"], {})[str(a["step"])] = text
        if a["steps"] and a["step"] is not None and self.cfg["advance"]:
            self.advance()

    def advance(self):
        """Next value, or the next port when this one is finished."""
        a = self.active
        if a["step"] + 1 < len(a["steps"]):
            self.send(a["step"] + 1, a["steps"][a["step"] + 1])
            return
        rows = self.cfg[a["side"]]
        n = next((i for i, r in enumerate(rows) if r["id"] == a["id"]), len(rows))
        self.end("")
        following = rows[n + 1] if n + 1 < len(rows) else None
        if not following:
            self.flash = ("All done", time.monotonic() + 4)
            self.news = "All ports are done."
            return
        self.next = (a["side"], following["id"])
        self.waiting = following["signal"] == a["kind"]
        if not self.waiting:
            # The leads change on the calibrator too, so the user must look at the screen.
            self.flash = (f"Continue in {APP}", time.monotonic() + 5)
            self.news = (f"Next is {following['name']}, which uses "
                         f"{SIGNALS[following['signal']].name}. Check the wiring, then press "
                         "Start.")

    # ---- the number beside the mouse pointer
    def show_pointer(self):
        a, now, show = self.active, time.monotonic(), None
        if self.flash and now > self.flash[1]:
            self.flash = None
        following = self.port(*self.next) if self.waiting and self.next else None
        if self.app_over or self.app_focus and (a or self.waiting):
            pass                        # the window shows the same
        elif self.flash:
            show = [self.flash[0], "", "wait" if self.flash[0] == "Wait" else "info"]
        elif a:
            sub = a["row"]["name"]
            if a["sent"] is not None:
                sub += f"   {plain(float(a['sent']))} {SIGNALS[a['kind']].unit}"
            seen = in_unit(self.cfg, a["kind"], self.value) if a["side"] == "inputs" else ""
            if seen:
                sub += ("   " if a["sent"] is None else " → ") + seen
            show = [self.value or "...", sub, "ready" if self.ready else "wait"]
        elif following:
            show = [f"Move the leads to {following['name']}",
                    f"then press {self.cfg['hotkey']}", "info"]
        self.pointer.send({"show": show})

    def close(self):
        """Called once at the end of the program."""
        self.finished.set()
        self.join(timeout=6)
        self.end("")
        for which in ("calibrator", "modbus"):
            self.drop(which, "", "off")
        self.keys.close()
        self.pointer.close()


# ----------------------------------------------------------------- helpers
class Helper:
    """A small second process. The pointer label and the keyboard each need the main
    thread of a process on a Mac, so they cannot live in this one."""

    def __init__(self, mode, receive=None):
        self.last, self.receive = None, receive
        flags = {"creationflags": 0x08000000} if sys.platform == "win32" else {}
        self.process = subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), mode], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, encoding="utf-8",
            **flags)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            try:
                data = json.loads(line)
            except ValueError:
                continue
            if self.receive:
                self.receive(data)

    def send(self, data):
        line = json.dumps(data)
        if line == self.last and "paste" not in data:
            return
        self.last = line
        try:
            self.process.stdin.write(line + "\n")
            self.process.stdin.flush()
        except (OSError, ValueError):
            pass                        # it has stopped, and running() tells the window

    def running(self):
        return self.process.poll() is None

    def close(self):
        try:
            self.process.stdin.close()
            self.process.wait(timeout=2)
        except (OSError, subprocess.TimeoutExpired):
            self.process.kill()


def report(**data):
    print(json.dumps(data), flush=True)


def pointer_main():
    """The label that follows the mouse pointer."""
    try:
        import tkinter as tk
    except ImportError:
        return                          # the window tells the user
    if sys.platform == "win32":
        try:
            from ctypes import windll
            windll.shcore.SetProcessDpiAwareness(2)
        except (ImportError, AttributeError, OSError):
            pass
    lines = queue.Queue()

    def read():
        for line in sys.stdin:
            lines.put(json.loads(line))
        lines.put(None)
    threading.Thread(target=read, daemon=True).start()

    root = tk.Tk()
    root.withdraw()
    box = tk.Toplevel(root, bg=METER, highlightthickness=2, highlightbackground=METER_SOFT)
    if sys.platform == "darwin":
        try:                            # a window that never takes the keyboard
            root.tk.call("::tk::unsupported::MacWindowStyle", "style", box._w, "help",
                         "noActivates")
        except tk.TclError:
            pass
    box.overrideredirect(True)
    box.attributes("-topmost", True)
    big = tk.Label(box, bg=METER, padx=10, anchor="w")
    small = tk.Label(box, bg=METER, fg=METER_SOFT, font=(FACE, 10), padx=10, anchor="w")
    big.pack(fill="x", pady=(4, 0))
    small.pack(fill="x", pady=(0, 5))
    colours = {"ready": METER_GREEN, "wait": METER_AMBER, "info": METER_INK}
    state = {"show": None, "place": "", "lift": False}

    def tick():
        while not lines.empty():
            data = lines.get()
            if data is None:
                root.destroy()
                return
            show = data["show"]
            if show and not state["show"]:
                state["lift"] = True
            state["show"] = show
            if show:
                number = show[0][-1:].isdigit() and show[2] != "info"
                big.config(text=show[0], fg=colours[show[2]],
                           font=(DIGITS if number else FACE, 18 if number else 14, "bold"))
                box.config(highlightbackground=colours[show[2]])
                small.config(text=show[1])
        if state["show"]:
            x, y = root.winfo_pointerxy()
            w, h = box.winfo_reqwidth(), box.winfo_reqheight()
            right = root.winfo_vrootx() + max(root.winfo_vrootwidth(), root.winfo_screenwidth())
            low = root.winfo_vrooty() + max(root.winfo_vrootheight(), root.winfo_screenheight())
            x = x - w - 14 if x + 18 + w > right else x + 18
            y = y - h - 14 if y + 22 + h > low else y + 22
            place = f"+{x}+{y}"
        else:
            place = "+-9000+-9000"          # hidden without a change of focus
        if place != state["place"]:
            state["place"] = place
            box.geometry(place)
        if state["lift"] and state["show"]:     # above windows that were opened later
            state["lift"] = False
            box.update_idletasks()              # first move, then lift: the other way round,
            box.lift()                          # Tk on Linux leaves the window hidden
        root.after(25, tick)
    tick()
    root.mainloop()


def copy_text(text):
    """Put text on the clipboard, and make sure that it is there: otherwise the number before
    this one would be pasted. Another program may block the clipboard for a moment."""
    command, more = ["xclip", "-selection", "clipboard"], {}
    if sys.platform == "win32":
        command, more = ["clip"], {"creationflags": 0x08000000}
    elif sys.platform == "darwin":
        command = ["pbcopy"]
    for _ in range(3):
        try:
            subprocess.run(command, input=text.encode("ascii"), check=True, timeout=1,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **more)
        except FileNotFoundError:
            raise RuntimeError(f"the program {command[0]} is missing") from None
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            pass
        for _ in range(8):
            if clipboard_text() == text:
                return
            time.sleep(0.03)
    raise RuntimeError("another program blocks the clipboard")


def clipboard_text():
    """The text on the clipboard, or None."""
    if sys.platform == "win32":
        user, kernel = ctypes.WinDLL("user32"), ctypes.WinDLL("kernel32")
        user.GetClipboardData.restype = kernel.GlobalLock.restype = ctypes.c_void_p
        kernel.GlobalLock.argtypes = kernel.GlobalUnlock.argtypes = [ctypes.c_void_p]
        if not user.OpenClipboard(None):
            return None
        try:
            data = user.GetClipboardData(13)        # CF_UNICODETEXT
            place = kernel.GlobalLock(data) if data else None
            text = ctypes.wstring_at(place) if place else None
            if place:
                kernel.GlobalUnlock(data)
            return text
        finally:
            user.CloseClipboard()
    command = ["pbpaste"] if sys.platform == "darwin" else ["xclip", "-selection", "clipboard",
                                                            "-o"]
    try:
        return subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              timeout=1).stdout.decode("utf-8", "replace")
    except (OSError, subprocess.TimeoutExpired):
        return None


def decimal_sign():
    """The decimal sign that spreadsheets on this computer expect: a point or a comma."""
    try:
        if sys.platform == "win32":
            import winreg
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Control Panel\International") as k:
                sign = winreg.QueryValueEx(k, "sDecimal")[0]
        elif sys.platform == "darwin":
            from Foundation import NSLocale
            sign = NSLocale.currentLocale().decimalSeparator()
        else:
            locale.setlocale(locale.LC_NUMERIC, "")
            sign = locale.localeconv()["decimal_point"]
    except Exception:
        sign = "."
    return "," if sign == "," else "."


def mouse_watch():
    """Return a function that says if the mouse was used since its last call. Shift and
    click, for example, must not count as the shortcut key."""
    try:
        if sys.platform == "win32":
            user = ctypes.WinDLL("user32")
            # a list, so that each of the three buttons is asked
            return lambda: any([user.GetAsyncKeyState(button) & 1 for button in (1, 2, 4)])
        if sys.platform == "darwin":
            import Quartz
            kinds, last = (Quartz.kCGEventLeftMouseDown, Quartz.kCGEventRightMouseDown,
                           Quartz.kCGEventScrollWheel), [0]

            def used():
                before, last[0] = last[0], sum(Quartz.CGEventSourceCounterForEventType(
                    Quartz.kCGEventSourceStateCombinedSessionState, kind) for kind in kinds)
                return last[0] != before
            return used
    except Exception:
        pass
    return lambda: False


def keys_main():
    """The shortcut key, and Ctrl+V or Cmd+V in the program that has the keyboard."""
    try:
        from pynput import keyboard
    except ImportError:
        report(error="Python package pynput is missing.")
        return
    import logging
    logging.disable(logging.CRITICAL)   # the window explains a missing permission
    K, mac = keyboard.Key, sys.platform == "darwin"
    if mac:
        import HIServices
        report(trusted=bool(HIServices.AXIsProcessTrusted()))
    board = keyboard.Controller()
    # The physical V key, so that paste also works with a Thai keyboard layout.
    v_key = (keyboard.KeyCode.from_vk(0x56) if sys.platform == "win32" else
             keyboard.KeyCode.from_vk(0x09) if mac else keyboard.KeyCode.from_char("v"))
    sign, mouse_used = decimal_sign(), mouse_watch()
    groups = {"F9": {K.f9}, "Shift": {K.shift, K.shift_l, K.shift_r},
              "Control": {K.ctrl, K.ctrl_l, K.ctrl_r}}
    state = {"hotkey": "F9", "down": 0.0, "clean": False, "pasting": False}

    def on_press(key):
        if state["pasting"]:
            return
        if key in groups[state["hotkey"]]:
            if not state["down"]:
                state["down"], state["clean"] = time.monotonic(), True
                mouse_used()
        else:
            state["clean"] = False      # Shift + letter is typing, not the shortcut

    def on_release(key):
        if key in groups[state["hotkey"]] and state["down"]:
            held, state["down"] = time.monotonic() - state["down"], 0.0
            if state["clean"] and not state["pasting"] and (
                    state["hotkey"] == "F9" or held < 0.4 and not mouse_used()):
                report(hotkey=True)

    def tap(key):                       # Controller.tap is missing in older pynput versions
        board.press(key)
        board.release(key)

    def paste(data):
        state["pasting"] = True
        try:
            copy_text(data["paste"].replace(".", sign))
            with board.pressed(K.cmd if mac else K.ctrl):
                time.sleep(0.02)
                tap(v_key)
                time.sleep(0.02)
            time.sleep(0.15)
            if data["move"] != "stay":
                tap(K.down if data["move"] == "down" else K.right)
                time.sleep(0.05)
            report(pasted="")
        except Exception as e:
            report(pasted=str(e) or type(e).__name__)
        finally:
            state["pasting"], state["down"] = False, 0.0

    def read():
        for line in sys.stdin:
            data = json.loads(line)
            if "paste" in data:
                paste(data)
            elif data.get("hotkey") in groups:
                state["hotkey"], state["down"] = data["hotkey"], 0.0
        os._exit(0)                     # the main program has ended
    threading.Thread(target=read, daemon=True).start()
    while True:                         # on a Mac this returns until access is allowed
        keyboard.Listener(on_press=on_press, on_release=on_release).run()
        time.sleep(2)
        if mac:
            report(trusted=bool(HIServices.AXIsProcessTrusted()))


# ----------------------------------------------------------------- window
# Plain grey like a control-room screen: strong colours are only used for a state.
FACE = {"win32": "Segoe UI", "darwin": "Helvetica Neue"}.get(sys.platform, "DejaVu Sans")
DIGITS = {"win32": "Consolas", "darwin": "Menlo"}.get(sys.platform, "DejaVu Sans Mono")
PAGE, CARD, FIELD, STRIP, LINE = "#d5d9dd", "#eceef0", "#ffffff", "#bcc4cb", "#8c969f"
INK, SOFT, OFF, BAR = "#15202a", "#44505a", "#7f8a93", "#24323f"
BLUE, GREEN, RED = "#0b5688", "#12803a", "#b3211b"
TEAL, YELLOW = "#2f8ba0", "#e0a100"             # FUNCTION 1 and 2 on the calibrator
METER, METER_INK, METER_SOFT = "#0f171e", "#f2f5f7", "#9fabb5"
METER_GREEN, METER_AMBER = "#3fe07a", "#ffb52e"
TYPES = {"UInt16": "uint16", "Int16": "int16", "UInt32": "uint32", "Int32": "int32",
         "Float32": "float32"}
ORDERS = {"ABCD (big endian)": "ABCD", "CDAB (word swap)": "CDAB", "BADC (byte swap)": "BADC",
          "DCBA (little endian)": "DCBA"}


def serial_ports():
    """{text for the user: port name}"""
    try:
        from serial.tools import list_ports
    except ImportError:
        return {}
    return {(p.description if p.device in str(p.description) else f"{p.device}  {p.description}"):
            p.device for p in list_ports.comports()}


def own_address():
    """The address of this computer on the network. Nothing is sent."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return ""


def new_row(cfg, side):
    """The next port: same settings as the last one, with the next name and register."""
    rows = cfg[side]
    names = {r["name"].lower() for r in cfg["inputs"] + cfg["outputs"]}
    if not rows:
        first = cfg["inputs"][0]["type"] if cfg["inputs"] else "uint16"
        return {"id": uuid.uuid4().hex[:8], "name": "AI 1" if side == "inputs" else "AO 1",
                "signal": "V", "area": "holding", "register": 0, "type": first}
    last = rows[-1]
    m = re.match(r"(.*?)(\d+)$", last["name"])
    base, digits = m.groups() if m else (last["name"] + " ", "1")
    n = int(digits) + 1
    while f"{base}{n:0{len(digits)}d}".lower() in names:
        n += 1
    register = last["register"]
    if is_whole(register, 0, 65535):
        register = int(float(register)) + size_of(last)
    return {**last, "id": uuid.uuid4().hex[:8], "name": f"{base}{n:0{len(digits)}d}",
            "register": register}


class Desk:
    """Knows which program is in front, and gives the keyboard back to it."""
    # the Windows taskbar, desktop, Start menu and Alt+Tab list: nobody pastes there
    SHELL = {"Shell_TrayWnd", "Shell_SecondaryTrayWnd", "NotifyIconOverflowWindow", "Progman",
             "TopLevelWindowForOverflowXamlIsland", "WorkerW", "Windows.UI.Core.CoreWindow",
             "XamlExplorerHostIslandWindow", "MultitaskingViewFrame", "ForegroundStaging"}

    def __init__(self):
        self.last = None

    def look(self):
        """Is this program in front? If not, remember which one is. None if not known."""
        try:
            if sys.platform == "win32":
                user, owner = ctypes.windll.user32, ctypes.c_ulong()
                name = ctypes.create_unicode_buffer(80)
                user.GetForegroundWindow.restype = ctypes.c_void_p
                window = ctypes.c_void_p(user.GetForegroundWindow())
                user.GetWindowThreadProcessId(window, ctypes.byref(owner))
                user.GetClassNameW(window, name, 80)
                if window.value and owner.value != os.getpid() and name.value not in self.SHELL:
                    self.last = window
                return owner.value == os.getpid()
            if sys.platform == "darwin":
                from AppKit import NSWorkspace
                front = NSWorkspace.sharedWorkspace().frontmostApplication()
                own = bool(front) and front.processIdentifier() == os.getpid()
                if front and not own:
                    self.last = front
                return own
        except Exception:
            self.last = None            # only a convenience
        return None

    def give_back(self):
        try:
            if self.last and sys.platform == "win32":
                ctypes.windll.user32.SetForegroundWindow(self.last)
            elif self.last and sys.platform == "darwin":
                self.last.activateWithOptions_(2)
        except Exception:
            pass


def app_main():
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    if sys.platform == "win32":
        try:                            # sharp text on high-resolution screens
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except (AttributeError, OSError):
            pass
    root = tk.Tk()
    root.withdraw()
    root.title(APP)
    scale = 1.0 if sys.platform == "darwin" else root.winfo_fpixels("1i") / 96

    def px(n):
        return int(round(n * scale))

    def font(size, weight="normal"):
        return (FACE, -px(size), weight)

    # ---- drawn shapes with smooth edges
    pictures = {}

    def shape(w, h, r, fill, back, clear=False):
        """A filled box with round corners on a background colour, or with clear corners."""
        key = (w, h, r, fill, back, clear)
        if key in pictures:
            return pictures[key]
        r = min(r, w // 2, h // 2)
        a, b = ([int(c[n:n + 2], 16) for n in (1, 3, 5)] for c in (fill, back))
        rows = []
        for y in range(r):
            left = []
            for x in range(r):
                inside = sum((r - x - (i + .5) / 4) ** 2 + (r - y - (j + .5) / 4) ** 2 <= r * r
                             for i in range(4) for j in range(4)) / 16
                left.append("#%02x%02x%02x" % tuple(
                    round(p * inside + q * (1 - inside)) for p, q in zip(a, b)))
            rows.append("{" + " ".join(left + [fill] * (w - 2 * r) + left[::-1]) + "}")
        full = "{" + " ".join([fill] * w) + "}"
        image = tk.PhotoImage(master=root, width=w, height=h)
        image.put(" ".join(rows + [full] * (h - 2 * r) + rows[::-1]))
        for y in range(r if clear else 0):
            for x in range(r):
                if (r - x - .5) ** 2 + (r - y - .5) ** 2 > (r + .7) ** 2:
                    for u, v in ((x, y), (w - 1 - x, y), (x, h - 1 - y), (w - 1 - x, h - 1 - y)):
                        root.tk.call(image, "transparency", "set", u, v, 1)
        pictures[key] = image
        return image

    def on_click(widget, action):
        """Call action for a press and a release on the same widget. Tk for Windows can send
        a release alone, when the pointer comes back from a click in another program."""
        pressed = []

        def release(e):
            if pressed and 0 <= e.x < widget.winfo_width() and 0 <= e.y < widget.winfo_height():
                pressed.clear()
                action(e)
            pressed.clear()
        widget.bind("<Button-1>", lambda e: pressed.append(True))
        widget.bind("<ButtonRelease-1>", release)

    class Button(tk.Canvas):
        """A flat key with a frame."""

        def __init__(self, parent, text, command, w=90, h=28, fill=CARD, ink=INK, size=13,
                     weight="bold"):
            super().__init__(parent, width=px(w), height=px(h), bg=parent["bg"],
                             highlightthickness=0, cursor="hand2")
            self.command, self.enabled, self.now = command, True, None
            self.box = self.create_rectangle(0, 0, px(w) - 1, px(h) - 1)
            self.words = self.create_text(px(w) // 2, px(h) // 2, font=font(size, weight))
            self.set(text, fill, ink)
            on_click(self, self.press)
            self.bind("<Enter>", lambda e: self.itemconfig(
                self.box, outline=INK if self.enabled else LINE))
            self.bind("<Leave>", lambda e: self.itemconfig(self.box, outline=LINE))

        def press(self, _):
            if self.enabled:
                self.command()

        def set(self, text=None, fill=None, ink=None, enabled=None):
            old = self.now or ("", CARD, INK, True)
            now = tuple(o if n is None else n for n, o in zip((text, fill, ink, enabled), old))
            if now == self.now:
                return
            self.now, self.enabled = now, now[3]
            self.itemconfig(self.box, fill=now[1] if now[3] else PAGE, outline=LINE)
            self.itemconfig(self.words, text=now[0], fill=now[2] if now[3] else OFF)
            self.config(cursor="hand2" if now[3] else "")

    class Pick(tk.Canvas):
        """A row of choices, one of them selected. tabs: the choices are the pages."""

        def __init__(self, parent, choices, value, command, w=80, h=28, tabs=False):
            self.choices, self.command, self.enabled = choices, command, True
            self.w, self.value, self.tabs = px(w), None, tabs
            super().__init__(parent, width=self.w * len(choices) + 1, height=px(h),
                             bg=parent["bg"], highlightthickness=0, cursor="hand2")
            self.boxes = [self.create_rectangle(
                self.w * n, 0, self.w * (n + 1), px(h) - (0 if tabs else 1),
                width=0 if tabs else 1, outline=LINE) for n in range(len(choices))]
            self.mark = self.create_rectangle(0, 0, 0, 0, fill=YELLOW, width=0)
            self.words = [self.create_text(self.w * n + self.w // 2, px(h) // 2, text=text)
                          for n, (_, text) in enumerate(choices)]
            on_click(self, self.press)
            self.show(value)

        def show(self, value, enabled=True):
            if (value, enabled) == (self.value, self.enabled):
                return
            self.value, self.enabled = value, enabled
            fill, ink = (PAGE, INK) if self.tabs else (BLUE, FIELD)
            rest, soft = (BAR, "#d3dae0") if self.tabs else (CARD, INK)
            for n, (key, _) in enumerate(self.choices):
                chosen = key == value
                if chosen and self.tabs:
                    self.coords(self.mark, self.w * n, 0, self.w * (n + 1), px(3))
                self.itemconfig(self.boxes[n], fill=fill if chosen else rest)
                self.itemconfig(self.words[n], font=font(13, "bold" if chosen else "normal"),
                                fill=ink if chosen else soft if enabled else OFF)

        def press(self, e):
            n = e.x // self.w
            if self.enabled and 0 <= n < len(self.choices) and self.choices[n][0] != self.value:
                self.show(self.choices[n][0])
                self.command(self.value)

    class Switch(tk.Canvas):
        """A box with a check mark."""

        def __init__(self, parent, value, command):
            super().__init__(parent, width=px(20), height=px(20), bg=parent["bg"],
                             highlightthickness=0, cursor="hand2")
            self.value, self.command = value, command
            self.create_rectangle(1, 1, px(20) - 2, px(20) - 2, fill=FIELD, outline=LINE)
            self.mark = self.create_line(px(5), px(10), px(9), px(14), px(15), px(6), fill=BLUE,
                                         width=px(2.6))
            on_click(self, self.press)
            self.draw()

        def draw(self):
            self.itemconfig(self.mark, state="normal" if self.value else "hidden")

        def press(self, _):
            self.value = not self.value
            self.draw()
            self.command(self.value)

    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure("TCombobox", fieldbackground=FIELD, background=CARD, bordercolor=LINE,
                    lightcolor=FIELD, darkcolor=FIELD, arrowcolor=INK, foreground=INK,
                    padding=px(3), arrowsize=px(12), selectbackground=FIELD,
                    selectforeground=INK)
    style.map("TCombobox", fieldbackground=[("disabled", PAGE), ("readonly", FIELD)],
              foreground=[("disabled", SOFT)], bordercolor=[("focus", BLUE)],
              lightcolor=[("disabled", PAGE)], darkcolor=[("disabled", PAGE)],
              arrowcolor=[("disabled", OFF)],
              selectbackground=[("disabled", PAGE), ("readonly", FIELD)],
              selectforeground=[("disabled", SOFT), ("readonly", INK)])
    style.map("Wrong.TCombobox", fieldbackground=[("readonly", "#fbdedb")],
              selectbackground=[("readonly", "#fbdedb")], bordercolor=[("readonly", RED)])
    style.configure("Vertical.TScrollbar", background=STRIP, troughcolor=PAGE, bordercolor=LINE,
                    lightcolor=STRIP, darkcolor=STRIP, arrowcolor=INK, arrowsize=px(12))
    root.option_add("*TCombobox*Listbox.font", font(13))
    root.option_add("*TCombobox*Listbox.selectBackground", BLUE)
    root.option_add("*TCombobox*Listbox.selectForeground", FIELD)
    for event in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
        root.unbind_class("TCombobox", event)   # scrolling the page must not change a list
    root.configure(bg=PAGE)

    def label(parent, text="", size=13, weight="normal", ink=INK, **more):
        return tk.Label(parent, text=text, font=font(size, weight), fg=ink, bg=parent["bg"],
                        **more)

    def frame(parent, back=None):
        return tk.Frame(parent, bg=back or parent["bg"])

    def panel(parent, back=CARD):
        """An area with a thin frame."""
        return tk.Frame(parent, bg=back, highlightthickness=1, highlightbackground=LINE)

    def strip(parent, text):
        """The title line of a panel."""
        line = frame(parent, STRIP)
        label(line, text, 12, "bold").pack(side="left", padx=px(8), pady=px(2))
        return line

    class App:
        def __init__(self):
            self.cfg = load_config()
            self.engine = Engine(json.loads(json.dumps(self.cfg)))
            self.desk, self.side, self.chosen = Desk(), "inputs", {}
            self.errors, self.fields, self.waiting = check(self.cfg), {}, None
            self.page = self.followed = None
            self.before = self.menu = None  # what File, Undo brings back, and that menu
            self.fits, self.views, self.turned = [], [], 0
            self.closing = threading.Event()
            root.report_callback_exception = lambda *e: log(
                "".join(traceback.format_exception(*e)))
            head = frame(root, BAR)
            head.pack(fill="x", pady=(0, px(10)))
            self.tabs = Pick(head, [("measure", "Measure"), ("ports", "Ports"),
                                    ("connection", "Connection")], "measure", self.show, 98, 34,
                             tabs=True)
            self.tabs.pack(side="left", padx=(px(12), 0), pady=(px(6), 0))
            Switch(head, self.cfg["on_top"], self.set_on_top).pack(side="right",
                                                                   padx=(0, px(12)))
            label(head, "On top", ink="#d3dae0").pack(side="right", padx=(px(14), px(7)))
            self.body = frame(root)
            self.body.pack(fill="both", expand=True)
            for event in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                root.bind(event, self.wheel)
            self.show("measure")
            self.set_on_top(self.cfg["on_top"], save=False)
            root.resizable(False, False)
            root.protocol("WM_DELETE_WINDOW", self.quit)
            root.protocol("WM_SAVE_YOURSELF", lambda: self.quit(ask=False))     # Windows ends
            root.deiconify()
            self.engine.start()
            if os.path.exists(CONFIG_FILE):
                self.engine.do("connect")
            self.tick()

        def set_on_top(self, on, save=True):
            root.attributes("-topmost", bool(on))
            if save:
                self.cfg["on_top"] = bool(on)
                self.save_now()
                if on:
                    self.desk.give_back()
                else:                   # stay in front until the user clicks another window
                    root.lift()

        def show(self, page):
            """Build one of the three pages."""
            if self.waiting:
                self.save_now()
            top = self.views[0].canvasy(0) if page == self.page and self.views else 0
            self.page, self.fields, self.fits, self.views = page, {}, [], []
            self.tabs.show(page)
            root.geometry(f"{root.winfo_width()}x{root.winfo_height()}")    # does not flicker
            for w in self.body.winfo_children():
                w.destroy()
            getattr(self, "build_" + page)()
            self.mark_errors()
            for fit in self.fits:
                root.update_idletasks()
                fit()
            root.update_idletasks()
            if top:                     # the same page again: stay at the same place
                view = self.views[0]
                view.yview_moveto(top / float(view.cget("scrollregion").split()[3]))
            root.geometry("")           # the window takes the size of the page

        # ---- settings: every change is saved by itself
        def save_soon(self):
            if self.waiting:
                root.after_cancel(self.waiting)
            self.waiting = root.after(350, self.save_now)

        def save_now(self):
            if self.waiting:
                root.after_cancel(self.waiting)
                self.waiting = None
            self.errors = check(self.cfg)
            try:
                save_config(self.cfg)
            except OSError as e:
                self.engine.message = f"The settings are not saved: {e}"
            self.engine.do("config", json.loads(json.dumps(self.cfg)))
            self.mark_errors()

        def mark_errors(self):
            """A red frame around wrong boxes, and the first problem in words."""
            first = ""
            for key, box in self.fields.items():
                problem = self.errors.get(key, "")
                first = first or problem
                if not isinstance(box, ttk.Combobox):
                    colour = RED if problem else LINE
                    box.config(bg="#fbdedb" if problem else FIELD,
                               highlightbackground=colour, highlightcolor=RED if problem
                               else BLUE)
                else:
                    box.config(style="Wrong.TCombobox" if problem else "TCombobox")
            if self.page in ("ports", "connection"):
                self.problem.config(text=first, fg=RED)

        def entry(self, parent, key, holder, name, width=12, face=DIGITS):
            """A text box that writes to holder[name]."""
            text = tk.StringVar(root, str(holder[name]))
            box = tk.Entry(parent, textvariable=text, width=width, font=(face, -px(13)), bg=FIELD,
                           fg=INK, insertbackground=INK, relief="flat", bd=px(3),
                           highlightthickness=max(1, px(1)), highlightbackground=LINE,
                           highlightcolor=BLUE, disabledbackground=PAGE)

            def changed(*_):
                holder[name] = text.get().strip()
                self.save_soon()
            text.trace_add("write", changed)
            box.variable = text
            self.fields[key] = box
            return box

        def choice(self, parent, holder, name, choices, width=9, after=None):
            """A list of choices. choices is {text: value}."""
            box = ttk.Combobox(parent, values=list(choices), state="readonly", width=width,
                               height=12, font=font(13))
            box.set(next((t for t, v in choices.items() if str(v) == str(holder[name])),
                         str(holder[name])))

            def changed(_):
                holder[name] = choices[box.get()]
                box.selection_clear()
                self.save_now()
                if after:
                    after()
            box.bind("<<ComboboxSelected>>", changed)
            return box

        def scroll_area(self, parent, w, h, rest, back=CARD):
            """A frame that scrolls, at most h high. rest is the height of everything else,
            so that the window fits on a small screen. Returns the frame to fill."""
            h = max(120, min(h, root.winfo_screenheight() / scale - rest))
            outer = frame(parent)
            outer.pack(fill="both", expand=True)
            view = tk.Canvas(outer, width=px(w), height=1, bg=back, highlightthickness=0,
                             yscrollincrement=px(14))
            bar = ttk.Scrollbar(outer, command=view.yview)
            view.configure(yscrollcommand=bar.set)
            view.pack(side="left", fill="both", expand=True)
            inner = frame(view, back)
            item = view.create_window(0, 0, window=inner, anchor="nw", width=px(w))

            def fit(_=None):
                need, across = inner.winfo_reqheight(), max(px(w), inner.winfo_reqwidth())
                view.itemconfig(item, width=max(across, view.winfo_width()))    # fill the page
                view.configure(scrollregion=(0, 0, across, max(need, 1)), width=across,
                               height=min(need, px(h)))
                if need > px(h):
                    bar.pack(side="right", fill="y")
                else:
                    bar.pack_forget()
            inner.bind("<Configure>", fit)
            view.bind("<Configure>", lambda e: view.itemconfig(
                item, width=max(px(w), inner.winfo_reqwidth(), e.width)))
            self.fits.append(fit)
            self.views.append(view)
            inner.view = view
            return inner

        def wheel(self, e):
            x, y = root.winfo_pointerxy()
            views = [v for v in self.views if v.winfo_exists() and v.yview() != (0.0, 1.0)]
            view = next((v for v in views if 0 <= x - v.winfo_rootx() < v.winfo_width()
                         and 0 <= y - v.winfo_rooty() < v.winfo_height()), None)
            if not view:
                return
            if e.num in (4, 5):
                self.turned += 120 if e.num == 4 else -120
            else:                       # a touchpad sends many small steps
                self.turned += e.delta * (120 if sys.platform == "darwin"
                                          and tk.TkVersion < 8.7 else 1)
            steps = int(self.turned / 40)
            self.turned -= steps * 40
            view.yview_scroll(-steps, "units")

        # ---- page 1: measure
        def build_measure(self):
            page = frame(self.body)
            page.pack(padx=px(12), pady=(0, px(10)))
            wide = 440
            row = frame(page)
            row.pack(fill="x", pady=(0, px(8)))
            self.side_pick = Pick(row, [("inputs", "Inputs"), ("outputs", "Outputs")],
                                  self.side, self.set_side, 78)
            self.side_pick.pack(side="left")
            Button(row, "▶", lambda: self.next_port(1), 30, 28, size=11).pack(side="right")
            self.port_box = ttk.Combobox(row, state="readonly", width=14, height=16,
                                         font=font(13, "bold"))
            self.port_box.pack(side="right", padx=px(4))
            self.port_box.bind("<<ComboboxSelected>>", self.port_chosen)
            Button(row, "◀", lambda: self.next_port(-1), 30, 28, size=11).pack(side="right")

            # the wiring: the sockets of the calibrator, and where the leads go
            wiring = panel(page)
            wiring.pack(fill="x")
            head = strip(wiring, "Wiring")
            head.pack(fill="x")
            self.details = label(head, "", 11, ink=SOFT)
            self.details.pack(side="right", padx=px(8))
            card = self.card = tk.Canvas(wiring, width=px(wide) - 2, height=px(72), bg=CARD,
                                         highlightthickness=0)
            card.pack()
            self.jacks = {}
            for x0, name, colour, words in ((10, "FUNCTION 1", TEAL, ("mA", "H", "L")),
                                            (116, "FUNCTION 2", YELLOW, ("A", "H", "L"))):
                w = 32 * len(words)
                card.create_rectangle(px(x0), px(8), px(x0 + w), px(66), outline=LINE)
                card.create_rectangle(px(x0), px(8), px(x0 + w), px(12), fill=colour, width=0)
                for n, word in enumerate(words):
                    x = x0 + 32 * n + 16
                    card.create_text(px(x), px(23), text=word, font=font(11, "bold"), fill=SOFT)
                    ring = px(4) if name[-1] + word == "2A" else px(12)
                    card.create_image(px(x), px(47), image=shape(px(24), px(24), ring, LINE,
                                                                 CARD))
                    self.jacks[name[-1] + word] = card.create_image(px(x), px(47))
            self.leads = card.create_text(px(224), px(37), anchor="w", width=px(wide - 232),
                                          font=font(12), fill=INK)

            # two panel meters
            row = frame(page)
            row.pack(fill="x", pady=px(8))
            self.meters, self.sent_wide, self.read_wide = [], 176, 258
            for w, side in ((self.sent_wide, "left"), (self.read_wide, "right")):
                meter = tk.Canvas(row, width=px(w), height=px(92), bg=METER,
                                  highlightthickness=0)
                meter.pack(side=side)
                meter.title = meter.create_text(px(10), px(8), anchor="nw", font=font(12),
                                                fill=METER_SOFT)
                meter.value = meter.create_text(px(w - 10), px(49), anchor="e", fill=METER_INK)
                meter.state = meter.create_text(px(w - 10), px(85), anchor="se",
                                                font=font(11, "bold"), fill=METER_SOFT)
                meter.register = meter.create_text(px(10), px(85), anchor="sw",
                                                   font=font(11, "bold"), fill=METER_SOFT)
                self.meters.append(meter)
            meter.itemconfig(meter.register, font=(DIGITS, -px(15), "bold"), fill=METER_INK)

            # the list of values
            table = panel(page)
            table.pack(fill="x")
            head = tk.Canvas(table, width=px(wide) - 2, height=px(22), bg=STRIP,
                             highlightthickness=0)
            head.pack(anchor="w")
            self.columns, self.seen_at = (px(28), px(200), px(wide - 26)), px(wide - 118)
            self.heads = [head.create_text(x, px(11), anchor="e", font=font(11, "bold"), fill=INK,
                                           text=text)
                          for x, text in zip(self.columns, ("No.", "", ""))]
            self.list_head = head
            self.chips = self.scroll_area(table, wide - 2, 7 * 24, 560, FIELD)
            self.chips.view.config(yscrollincrement=px(24))
            self.chip, self.chip_key, self.shown_step = [], None, None

            row = frame(page)
            row.pack(fill="x", pady=(px(8), 0))
            label(row, "Other value", 12, ink=INK).pack(side="left")
            self.other = tk.Entry(row, width=12, font=(DIGITS, -px(13)), bg=FIELD, fg=INK,
                                  bd=px(3), insertbackground=INK, relief="flat",
                                  disabledbackground=PAGE, highlightthickness=max(1, px(1)),
                                  highlightbackground=LINE, highlightcolor=BLUE)
            self.other.pack(side="left", padx=px(8))
            self.other.bind("<Return>", self.send_other)
            self.other_send = Button(row, "Send", self.send_other, 60, 26, size=12)
            self.other_send.pack(side="left")
            row = frame(page)
            row.pack(fill="x", pady=(px(10), 0))
            self.main = Button(row, "Start", self.start_or_stop, 116, 38, BLUE, FIELD, 15)
            self.main.pack(side="left")
            self.cancel = Button(row, "Cancel", self.forget, 74, 38)
            self.hint = label(row, size=12, justify="left", anchor="w", wraplength=px(306))
            self.hint.pack(side="left", padx=(px(12), 0))
            self.note = label(page, size=12, ink=RED, justify="left", anchor="w",
                              wraplength=px(wide))

            self.lights = tk.Frame(self.body, bg=STRIP)     # the status bar
            self.lights.pack(fill="x", side="bottom")
            self.light = {}
            for which, text in (("calibrator", "Calibrator"), ("modbus", "Modbus")):
                dot = tk.Canvas(self.lights, width=px(11), height=px(11), bg=OFF,
                                highlightthickness=1, highlightbackground=INK)
                dot.pack(side="left", padx=(px(12), px(6)), pady=px(6))
                words = label(self.lights, text, 12)
                words.pack(side="left", padx=(0, px(8)))
                self.light[which] = (dot, words)
            self.drawn = None
            self.draw_measure()

        def show_value(self, meter, wide, text, colour):
            """The digits are as large as the meter allows."""
            size = min(32, int((wide - 20) / 0.61 / max(len(text), 1)))
            meter.itemconfig(meter.value, text=text, fill=colour, font=(DIGITS, -px(size),
                                                                        "bold"))

        def row(self):
            rows = self.cfg[self.side]
            return next((r for r in rows if r["id"] == self.chosen.get(self.side)),
                        rows[0] if rows else None)

        def choose(self, side, port=None):
            """The user picks a port by hand."""
            self.side = side
            if port:
                self.chosen[side] = port
            if not self.engine.active:
                self.engine.do("forget")
            self.draw_measure()
            self.desk.give_back()

        def set_side(self, side):
            self.choose(side)

        def port_chosen(self, _):
            self.port_box.selection_clear()
            self.choose(self.side, self.cfg[self.side][self.port_box.current()]["id"])

        def next_port(self, step):
            rows, row = self.cfg[self.side], self.row()
            if row and not self.engine.active:
                n = min(max(rows.index(row) + step, 0), len(rows) - 1)
                self.choose(self.side, rows[n]["id"])
            else:
                self.desk.give_back()

        def forget(self):
            self.engine.do("forget")
            self.desk.give_back()

        def start_or_stop(self):
            row = self.row()
            if self.engine.active:
                self.engine.do("stop")
            elif row:
                self.engine.do("start", self.side, row["id"])
            else:
                self.show("ports")
                return
            self.desk.give_back()

        def go_to(self, n):
            self.engine.do("step", n)
            self.desk.give_back()

        def send_other(self, _=None):
            self.engine.do("send", self.other.get())
            self.other.delete(0, "end")
            self.desk.give_back()

        def draw_measure(self):
            """Update the page. Slow parts are only drawn again when they changed."""
            s, (sent, read) = self.engine.snapshot(), self.meters
            on = s["active"]
            if on:
                self.side, self.chosen[on["side"]] = on["side"], on["id"]
            if s["next"] != self.followed:
                self.followed = s["next"]
                if self.followed:               # select the port that comes next
                    self.side = self.followed[0]
                    self.chosen[self.side] = self.followed[1]
            row, inputs = self.row(), self.side == "inputs"
            unit = SIGNALS[row["signal"]].unit if row else ""
            steps = on["steps"] if on else self.steps_of(row)
            done = s["pasted"].get(row["id"], {}) if row else {}
            seen = {n: in_unit(self.cfg, row["signal"], text) for n, text in done.items()
                    } if inputs else {}
            key = json.dumps([self.side, row, self.cfg[self.side], steps, done, seen, s["waiting"],
                              self.cfg["hotkey"], self.cfg["socket"],
                              s["slow"], on and [on["step"], on["manual"]]])
            if key != self.drawn:
                self.drawn = key
                self.draw_port(row, inputs, on, s["waiting"], s["slow"], steps)
                self.draw_chips(steps, done, seen, on, " " + unit)
            self.show_value(sent, self.sent_wide, "–" if not on or on["sent"] is None else plain(
                float(on["sent"])) + " " + unit, METER_INK)
            sent.itemconfig(sent.state, text="" if not on or on["sent"] is None else
                            "Other value" if on["step"] is None else
                            f"No. {on['step'] + 1} of {len(steps)}" if inputs else
                            f"{on['step'] + 1} of {len(steps)}")
            sent.itemconfig(sent.register, text="" if not on or on["register"] is None else
                            "Register " + plain(float(f"{on['register']:.7g}")))
            value = "–" if not on else s["value"] or "…"
            self.show_value(read, self.read_wide, value + (
                " " + unit if on and not inputs and value[-1].isdigit() else ""),
                METER_INK if not on else METER_GREEN if s["ready"] else METER_AMBER)
            value = in_unit(self.cfg, row["signal"], s["value"]) if on and inputs else ""
            read.itemconfig(read.register, text=value and "= " + value)
            read.itemconfig(read.state, fill=METER_GREEN if s["ready"] else METER_AMBER,
                            text="" if not on else "Stable" if s["ready"] else "Not stable yet")
            self.draw_note(s)
            for which, (dot, words) in self.light.items():
                status = s[which][0]
                dot.config(bg={"on": GREEN, "error": RED, "connecting": YELLOW}.get(status, PAGE))
                words.config(text=which.capitalize() + {
                    "on": "", "connecting": " waiting"}.get(
                        status, " not connected"))

        def draw_port(self, row, inputs, on, waiting, slow, steps):
            """The choice of the port, its wiring, and what to do now."""
            card, names = self.card, [r["name"] or "No name" for r in self.cfg[self.side]]
            self.side_pick.show(self.side, not on)
            self.port_box.config(values=names, state="disabled" if on or not names
                                 else "readonly")
            self.port_box.set(names[self.cfg[self.side].index(row)] if row else "")
            kind, name = row["signal"] if row else "", row["name"] if row else ""
            short = name if len(name) < 25 else name[:23] + "…"
            plug = inputs and SIGNALS[kind].name.startswith("TC") if row else False
            used = [] if not row else (["2A"] if plug and self.cfg["socket"] == "A" else [
                "2H", "2L"]) if inputs else ["1mA" if kind == "I" else "1H", "1L"]
            for jack, item in self.jacks.items():
                colour = CARD if jack not in used else INK if jack in ("1L", "2L", "2A") else "#d42a20"
                card.itemconfig(item, image=shape(px(20), px(20), px(3 if jack == "2A" else 10),
                                                  colour, LINE, True))
            text = f"Leads from FUNCTION {'2 (yellow)' if inputs else '1 (blue)'} to {short}"
            if plug:
                text = (f"Type {kind} cable from " + (
                    "socket A (small plug)" if self.cfg["socket"] == "A" else
                    "H and L of FUNCTION 2 (yellow)") + f" to {short}")
            elif kind.startswith("PT"):
                text += ". 3 wires: two on L. 4 wires: two on H, two on L"
            card.itemconfig(self.leads, text=text if row else "")
            names = ("Calibrator sends", "Modbus reads") if inputs else (
                "Modbus sends", "Calibrator reads")
            for meter, item, text in zip(self.meters, self.heads[1:], names):
                meter.itemconfig(meter.title, text=text)
                self.list_head.itemconfig(item, text=text)
            kinds = {value: text for text, value in TYPES.items()}
            self.details.config(text="" if not row else "   ".join((
                SIGNALS[kind].name, ("Input register " if inputs and row["area"] == "input" else
                                     "Holding register ") + str(row["register"])[:8],
                kinds[row["type"]])))
            self.main.set(*(("Stop", RED, FIELD) if on else ("Start", BLUE, FIELD) if row
                            else ("Add ports", BLUE, FIELD)))
            key = self.cfg["hotkey"]
            if waiting:
                text = f"Signal off. Move the leads to {short}, then press {key}."
                self.cancel.pack(side="left", padx=(px(8), 0), before=self.hint)
            else:
                self.cancel.pack_forget()
                text = (f"Add the {self.side} of your module first." if not row else
                        "The value still moves. Wait until it is green." if slow else
                        ("Set the signal by hand. " if on["manual"] else "")
                        + f"Click a cell in your spreadsheet, then press {key} to paste." if on else
                        f"The list goes to {plain(max(steps, key=abs))} V. Can {short} take that?"
                        if inputs and kind == "V" and max(map(abs, steps), default=0) > 10 else
                        "Press Start, then click the first cell in your spreadsheet." if inputs else
                        "The output will change. Disconnect other equipment from it first.")
            self.hint.config(text=text, wraplength=px(224 if waiting else 306))

        def draw_note(self, s):
            """A problem in red, or a message in black, below the Start button."""
            keys = s["keys"]
            problem = " ".join(x for x in (s["message"], s["warning"]) if x) or keys["error"] or (
                "The shortcut key is blocked. In System Settings, Privacy & Security, allow "
                "Terminal in Accessibility and in Input Monitoring. Then start SignalFill again."
                if not keys["trusted"] else
                "The shortcut key has stopped. Start SignalFill again." if not keys["running"]
                else "The number beside the pointer has stopped. Start SignalFill again."
                if not s["pointer"] else "")
            text = problem or s["news"]
            if text != self.note["text"]:
                self.note.config(text=text, fg=RED if problem else INK)
                self.note.pack(fill="x", pady=(px(10), 0)) if text else self.note.pack_forget()

        def steps_of(self, row):
            if not row:
                return []
            try:
                return numbers(self.cfg["steps"][
                    ("in" if self.side == "inputs" else "out") + row["signal"]])
            except ValueError:
                return []

        def draw_chips(self, steps, done, seen, on, unit):
            """The values to send, one line for each, with the pasted number beside it. seen is
            the same number in V, mA or °C."""
            key = json.dumps([steps, unit, bool(on)])
            if key != self.chip_key:
                self.chip_key, self.chip, self.shown_step = key, [], None
                for w in self.chips.winfo_children():
                    w.destroy()
                self.chips.config(height=1)     # an empty frame keeps its old height
                h, (x0, x1, x2) = px(24), self.columns
                for n, v in enumerate(steps):
                    c = tk.Canvas(self.chips, width=px(438), height=h, bg=FIELD,
                                  highlightthickness=0, cursor="hand2" if on else "")
                    c.create_line(0, h - 1, px(2000), h - 1, fill=STRIP)
                    self.chip.append([c, c.create_text(x0, h // 2, anchor="e", font=font(12),
                                                       text=str(n + 1)),
                                      c.create_text(x1, h // 2, anchor="e", text=plain(v) + unit,
                                                    font=(DIGITS, -px(13), "bold")),
                                      c.create_text(x2, h // 2, anchor="e",
                                                    font=(DIGITS, -px(13), "bold")),
                                      c.create_text(self.seen_at, h // 2, anchor="e",
                                                    font=(DIGITS, -px(12))), None])
                    c.pack(fill="x")
                    if on:
                        on_click(c, lambda e, n=n: self.go_to(n))
                if not steps:
                    label(self.chips, "Set the signal by hand." if on else "No values to send.",
                          12, ink=SOFT).pack(anchor="w", padx=px(10), pady=px(3))
            for n, chip in enumerate(self.chip):
                look = (bool(on) and on["step"] == n, done.get(str(n), ""), seen.get(str(n), ""))
                if look != chip[5]:
                    chip[5], (now, text, same) = look, look
                    c, number, words, read, other = chip[:5]
                    c.config(bg=BLUE if now else FIELD)
                    c.itemconfig(number, fill=FIELD if now else SOFT)
                    c.itemconfig(words, fill=FIELD if now else INK if on else SOFT)
                    c.itemconfig(read, text=text, fill=FIELD if now else INK)
                    c.itemconfig(other, text=same, fill=FIELD if now else SOFT)
            step = on["step"] if on else 0
            if self.chip and step is not None and step != self.shown_step:
                self.shown_step = step          # a long list scrolls to the current value
                self.chips.view.yview_moveto(max(0, step - 2) / len(steps))
            usable = bool(on) and not on["manual"]
            self.other.config(state="normal" if usable else "disabled")
            self.other_send.set(enabled=usable)

        # ---- page 2: ports
        def build_ports(self):
            wide = 640
            page = frame(self.body)
            page.pack(padx=px(12), pady=(0, px(12)))
            head = frame(page)
            head.pack(fill="x", pady=(0, px(8)))
            Pick(head, [("inputs", "Inputs"), ("outputs", "Outputs")], self.side,
                 self.ports_side, 78).pack(side="left")
            self.file = Button(head, "File  ▾", self.file_menu, 70)
            self.file.pack(side="right", padx=(px(14), 0))
            Button(head, "+", lambda: self.resize(1), 30, 28, size=16).pack(side="right")
            self.count = tk.Label(head, font=(DIGITS, -px(15), "bold"), fg=INK, bg=PAGE, width=4)
            self.count.pack(side="right")
            Button(head, "−", lambda: self.resize(-1), 30, 28, size=16).pack(side="right")
            label(head, f"Number of {self.side}").pack(side="right", padx=px(8))
            table = panel(page)
            table.pack(fill="x")
            self.table = self.scroll_area(table, wide, 330, 400)
            self.problem = label(page, size=12, ink=RED, anchor="w", justify="left",
                                 wraplength=px(wide))
            self.problem.pack(fill="x", pady=px(6))
            table = panel(page)
            table.pack(fill="x")
            strip(table, "Values to send, and scale").pack(fill="x")
            self.send, self.send_kinds = self.scroll_area(table, wide, 4 * 34, 620), None
            label(page, "Put a space between the values. The scale is optional: with it you also "
                  "see the register value in V, mA or °C. Without it, leave the register boxes "
                  "empty. The pasted value is always the raw one." if self.side == "inputs" else
                  "The first scale is 1 to 1: 10 V sends 10. Your module may need, for example, 0 to "
                  "10 V = register 0 to 27648. Stop sends the value nearest to 0.", 12, ink=SOFT,
                  justify="left", wraplength=px(wide)).pack(anchor="w", pady=(px(5), 0))
            self.fill_table()

        def fill_send(self):
            """One line of values for each kind of signal that the ports have."""
            used = {r["signal"] for r in self.cfg[self.side]}
            kinds = [kind for kind in SIGNALS if kind in used]
            if kinds == self.send_kinds:
                return
            self.send_kinds = kinds
            for w in self.send.winfo_children():
                w.destroy()
            self.send.config(height=1)          # an empty frame keeps its old height
            self.fields = {k: v for k, v in self.fields.items()
                           if not k.startswith(("steps.", "scale.", "in_scale."))}
            who, which, scales = ("Calibrator", "in", "in_scale") if self.side == "inputs" else (
                "Modbus", "out", "scale")
            for n, kind in enumerate(kinds):
                s = SIGNALS[kind]
                text = f"{who} sends to {s.name} {self.side}" + (", °C" if s.unit == "°C" else "")
                label(self.send, text).grid(row=2 * n, column=0, sticky="w", padx=(px(10), 0),
                                            pady=px(3))
                self.entry(self.send, "steps." + which + kind, self.cfg["steps"], which + kind,
                           34).grid(row=2 * n, column=1, padx=px(12), pady=px(3), sticky="w")
                label(self.send, f"Scale for {s.name} {self.side}").grid(
                    row=2 * n + 1, column=0, sticky="w", padx=(px(10), 0), pady=px(3))
                line = frame(self.send)
                line.grid(row=2 * n + 1, column=1, padx=px(12), pady=px(3), sticky="w")
                for end, after in zip(SCALE, ("to", f"{s.unit}  =  register", "to", "")):
                    name = f"{kind}_{end}"
                    self.entry(line, f"{scales}.{name}", self.cfg[scales], name, 6).pack(
                        side="left")
                    label(line, after).pack(side="left", padx=px(4))
            self.mark_errors()

        def ports_side(self, side):
            self.side = side
            self.show("ports")

        def fill_table(self):
            for w in self.table.winfo_children():
                w.destroy()
            self.fields = {k: v for k, v in self.fields.items()
                           if k.startswith(("steps.", "scale.", "in_scale."))}
            rows, inputs = self.cfg[self.side], self.side == "inputs"
            self.count.config(text=str(len(rows)))
            heads = ["", "Name", "Signal"] + (["Register type"] if inputs else []) + [
                "Register", "Data type", ""]
            for c, text in enumerate(heads):    # the cells touch each other, like a spreadsheet
                tk.Label(self.table, text=text, font=font(12, "bold"), fg=INK, bg=STRIP,
                         anchor="w", padx=px(6), pady=px(3)).grid(row=0, column=c, sticky="nsew")
            self.table.columnconfigure(1, weight=1)
            if not rows:
                label(self.table, f"No {self.side} yet. Press + to add one.", ink=SOFT).grid(
                    row=1, column=0, columnspan=7, padx=px(14), pady=px(20))
            for n, r in enumerate(rows, 1):
                key = f"{self.side}.{r['id']}."
                cells = [label(self.table, str(n), ink=SOFT, width=4),
                         self.entry(self.table, key + "name", r, "name", 17, FACE),
                         self.choice(self.table, r, "signal", {
                             SIGNALS[k].name: k for k in (SIGNALS if inputs else OUTPUTS)},
                             10 if inputs else 5, self.fill_send)]
                if inputs:
                    cells.append(self.choice(self.table, r, "area", {
                        "Holding": "holding", "Input": "input"}, 8))
                kind = self.fields[key + "type"] = self.choice(self.table, r, "type", TYPES, 8)
                cells += [self.entry(self.table, key + "register", r, "register", 8), kind,
                          Button(self.table, "×", lambda i=r["id"]: self.remove(i), 28, 24,
                                 size=15)]
                for c, w in enumerate(cells):
                    last = c == len(cells) - 1
                    w.grid(row=n, column=c, padx=px(6) if last else 0, pady=px(1) if last else 0,
                           sticky="w" if last else "nsew")
            self.fill_send()
            self.mark_errors()

        def locked(self):
            """Nothing important changes while a signal is on."""
            if self.engine.active:
                self.problem.config(text="Press Stop in Measure first.")
            return bool(self.engine.active)

        def resize(self, step):
            rows = self.cfg[self.side]
            if self.locked() or (step < 0 and not rows):
                return
            if step < 0:
                self.remove(rows[-1]["id"])
                return
            rows.append(new_row(self.cfg, self.side))
            self.before = None
            self.save_now()
            self.fill_table()
            root.update_idletasks()
            self.table.view.yview_moveto(1)

        def remove(self, port):
            if self.locked():
                return
            name = next((r["name"] for r in self.cfg[self.side] if r["id"] == port), "") or "port"
            self.before = (f"Undo: remove {name[:24]}", self.side,
                           {self.side: list(self.cfg[self.side])})
            self.cfg[self.side] = [r for r in self.cfg[self.side] if r["id"] != port]
            self.save_now()
            self.fill_table()
            if not self.problem["text"]:
                self.tell(f"{name[:24]} is removed. To get it back: File, Undo.")

        def undo_last(self):
            """Bring back the ports from before the last import or the last removed port."""
            if self.before and not self.locked():
                _, self.side, old = self.before
                self.before = None
                self.cfg.update(old)
                self.save_now()
                self.show("ports")

        def file_menu(self):
            """Everything for the whole list of ports, in one drop-down below the button."""
            if self.menu:
                self.menu.destroy()
            self.menu = tk.Menu(root, tearoff=0, font=font(13), bg=FIELD, fg=INK, bd=1,
                                relief="solid", activebackground=BLUE, activeforeground=FIELD,
                                disabledforeground=OFF, activeborderwidth=px(3))
            self.menu.add_command(label="Import ports (.ini)...", command=self.import_ports)
            self.menu.add_command(label="Export ports (.ini)...", command=self.export_ports)
            self.menu.add_separator()
            self.menu.add_command(label=self.before[0] if self.before else "Undo",
                                  command=self.undo_last,
                                  state="normal" if self.before else "disabled")
            try:
                self.menu.tk_popup(self.file.winfo_rootx(),
                                   self.file.winfo_rooty() + self.file.winfo_height())
            finally:
                self.menu.grab_release()

        def tell(self, text, bad=False):
            self.problem.config(text=text, fg=RED if bad else INK)

        def export_ports(self):
            path = filedialog.asksaveasfilename(
                parent=root, title="Export ports", initialfile="signalfill_ports.ini",
                defaultextension=".ini", filetypes=[("Ports file", "*.ini")])
            if not path:
                return
            try:                        # with a mark, so that editors see that it is UTF-8
                with open(path, "w", encoding="utf-8-sig") as f:
                    f.write(ports_to_ini(self.cfg))
            except OSError as e:
                self.tell(f"Not exported: {e.strerror or e}", True)
                return
            self.tell(f"Exported to {os.path.basename(path)}.")

        def import_ports(self):
            """Replace all ports by those of a file. Undo brings the old ones back."""
            if self.locked():
                return
            path = filedialog.askopenfilename(
                parent=root, title="Import ports",
                filetypes=[("Ports file", "*.ini"), ("All files", "*")])
            if not path or self.locked():
                return
            try:
                new = ports_from_ini(read_text(path))
            except (OSError, ValueError) as e:
                self.tell(f"Not imported. {getattr(e, 'strerror', None) or e}", True)
                return
            self.before = ("Undo: import", self.side, {
                k: self.cfg[k] for k in ("inputs", "outputs", "steps", "scale", "in_scale")})
            self.cfg.update(new, steps={**self.cfg["steps"], **new["steps"]},
                            scale={**self.cfg["scale"], **new["scale"]})
            self.save_now()
            self.show("ports")
            other = "outputs" if self.side == "inputs" else "inputs"
            if not self.problem["text"] and any(
                    k.startswith((other + ".", *(("steps.out", "scale.") if other == "outputs"
                                                 else ("in_scale.",)))) for k in self.errors):
                self.tell(f"Imported, but something is not right yet in the {other}.", True)
            elif not self.problem["text"]:
                self.tell("Imported: {} inputs, {} outputs.".format(
                    len(new["inputs"]), len(new["outputs"])))

        # ---- page 3: connection
        def build_connection(self):
            page = frame(self.body)
            page.pack(padx=px(12), pady=(0, px(12)))
            m, cfg = self.cfg["modbus"], self.cfg
            tcp, server = m["link"] == "tcp", m["role"] == "server"
            head = frame(page)
            head.pack(fill="x", pady=(0, px(8)))
            self.connect_on = Button(head, "Connect", self.connect, 104, 30)
            self.connect_on.pack(side="left")
            self.connect_off = Button(head, "Disconnect", lambda: self.engine.do("disconnect"),
                                      104, 30)
            self.connect_off.pack(side="left", padx=(0, px(8)))
            self.link_text = label(head, size=12, justify="left", anchor="w",
                                   wraplength=px(300))
            self.link_text.pack(side="left", padx=px(4))
            outer = panel(page)
            outer.pack(fill="both", expand=True)
            area = self.scroll_area(outer, 560, 470, 240)
            area.columnconfigure(0, weight=1)
            self.line = 0

            def title(text):
                strip(area, text).grid(row=self.line, column=0, columnspan=2, sticky="ew",
                                       pady=(px(8) if self.line else 0, px(3)))
                self.line += 1

            def item(text, more, make):
                left = frame(area)
                left.grid(row=self.line, column=0, sticky="w", padx=px(10), pady=px(4))
                label(left, text).pack(anchor="w")
                if more:
                    label(left, more, 12, ink=SOFT, justify="left",
                          wraplength=px(270)).pack(anchor="w")
                w = make(area)
                w.grid(row=self.line, column=1, sticky="e", padx=px(10), pady=px(4))
                self.line += 1

            def box(key, holder, name, width=20):
                return lambda p: self.entry(p, key, holder, name, width)

            def pick(holder, name, choices, w=80):
                def chosen(value):
                    fixed = holder is m or name == "socket"     # while a signal is on
                    if not (fixed and self.engine.active):
                        holder[name] = value
                        self.save_now()
                    self.show("connection")
                    if fixed:
                        self.locked()
                return lambda p: Pick(p, choices, holder[name], chosen, w)

            ports = serial_ports()

            def port_list(value, first):
                known = {**first, **ports}
                if value not in known.values():
                    known[f"{value} (not connected)"] = value
                return known

            title("Calibrator")
            item("USB port", "", lambda p: self.choice(p, cfg, "calibrator", port_list(
                cfg["calibrator"], {"Automatic": "auto"}), 24))
            item("Thermocouple socket", "A: the small plug. B: the sockets H and L of FUNCTION 2",
                 pick(cfg, "socket", [("A", "A"), ("B", "B")], 50))
            title("Modbus")
            item("Connection", "", pick(m, "link", [("tcp", "Ethernet"), ("rtu", "RS-485")]))
            address = own_address() if server and tcp else ""
            item("This computer is", (
                "The other system (PLC, SCADA) is the client and connects to this computer"
                + (f" at {address}" if address else "") + ". An output register is 0 until you "
                "press Start.") if server else
                "The module, PLC or gateway is the server. This computer connects to it.",
                pick(m, "role", [("client", "Client"), ("server", "Server")]))
            if tcp:
                if not server:
                    item("IP address", "", box("modbus.host", m, "host"))
                item("Port", "", box("modbus.port", m, "port"))
            else:
                item("RS-485 adapter", "", lambda p: self.choice(p, m, "serial", port_list(
                    m["serial"], {"Choose": ""}), 24))
                item("Baud rate", "", box("modbus.baud", m, "baud"))
                item("Parity", "", pick(m, "parity", [("N", "None"), ("E", "Even"),
                                                      ("O", "Odd")], 60))
                item("Stop bits", "", lambda p: self.choice(p, m, "stopbits", {"1": 1, "2": 2},
                                                            4))
            if not (server and tcp):
                item("Unit ID", "", box("modbus.unit", m, "unit"))
            item("Byte order", "", lambda p: self.choice(p, m, "order", ORDERS, 20))
            item("Time-out", "Seconds to wait for an answer", box("modbus.timeout", m,
                                                                  "timeout", 8))
            title("Paste")
            item("Shortcut key", "Some laptops need Fn and F9" if cfg["hotkey"] == "F9" else
                 "Press and release it alone", pick(cfg, "hotkey", [
                     ("F9", "F9"), ("Shift", "Shift"), ("Control", "Control")], 66))
            item("After paste, move", "Selects the next cell in the spreadsheet", pick(
                cfg, "move", [("down", "Down"), ("right", "Right"), ("stay", "Stay")], 66))
            item("Next value after paste", "On: the next value is sent by itself. Off: you "
                 "choose the next value.", lambda p: Switch(p, cfg["advance"], lambda v: (
                     cfg.update(advance=v), self.save_now())))
            item("Waiting time", "Seconds before a new value can be pasted",
                 box("settle", cfg, "settle", 8))
            label(area, f"Version {VERSION}", 12, ink=SOFT).grid(
                row=self.line, column=0, sticky="w", padx=px(10), pady=px(10))
            self.problem = label(page, size=12, ink=RED, anchor="w", justify="left",
                                 wraplength=px(550))
            self.problem.pack(fill="x", pady=(px(8), 0))
            self.draw_connection()

        def connect(self):
            if not self.locked():
                self.save_now()
                self.engine.do("connect")

        def draw_connection(self):
            s, lines = self.engine.snapshot(), []
            for which, name in (("calibrator", "Calibrator"), ("modbus", "Modbus")):
                status, text = s[which]
                lines.append(f"{name}: " + {"on": text or "connected", "off": "not connected",
                                            "connecting": text or "connecting..."}.get(
                                                status, text))
            # like a switch with two positions: the blue one is the state now
            on = any(s[which][0] in ("on", "connecting") for which in ("calibrator", "modbus"))
            for button, now in ((self.connect_on, on), (self.connect_off, not on)):
                button.set(fill=BLUE if now else CARD, ink=FIELD if now else INK)
            text = "\n".join(lines)
            if text != self.link_text["text"]:
                self.link_text.config(text=text)

        # ---- eight times a second
        def tick(self):
            if self.closing.is_set():
                self.quit(ask=False)
                return
            try:
                self.update()
            except Exception:           # one bad moment must not stop the window for good
                log(traceback.format_exc())
            root.after(120, self.tick)

        def update(self):
            focus = self.desk.look()
            if focus is None:
                try:
                    focus = root.focus_displayof() is not None
                except (KeyError, tk.TclError):     # the list of a combobox is open
                    focus = True
            self.engine.app_focus = focus
            # The label at the pointer hides over this window, if the window can be seen there.
            try:
                over = (focus or self.cfg["on_top"]) and (
                    root.winfo_containing(*root.winfo_pointerxy()) is not None)
            except (KeyError, tk.TclError):
                over = False
            self.engine.app_over = over
            if self.page == "measure":
                self.draw_measure()
            elif self.page == "connection":
                self.draw_connection()

        def raise_window(self):
            root.deiconify()
            root.attributes("-topmost", True)
            root.attributes("-topmost", bool(self.cfg["on_top"]))
            root.lift()

        def quit(self, ask=True):
            if ask and self.engine.active and not messagebox.askokcancel(
                    APP, "Close SignalFill? The signal is switched off.", parent=root):
                return
            if self.waiting:
                self.save_now()
            root.withdraw()
            self.engine.close()
            warning = self.engine.warning
            if warning:
                messagebox.showwarning(APP, warning)
            root.destroy()

    app = App()
    for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: app.closing.set())
    return root, app


# ------------------------------------------------------------------- start
def only_one():
    """Return a socket that marks this program as running, None if it runs already, or
    False if another program uses the port."""
    lock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        lock.bind(("127.0.0.1", LOCK_PORT))
        lock.listen(1)
        return lock
    except OSError:
        lock.close()
    try:                                # ask the running one to show its window
        with socket.create_connection(("127.0.0.1", LOCK_PORT), 2) as s:
            return None if s.recv(20) == APP.encode() else False
    except OSError:
        return False


def main():
    lock = only_one()
    if lock is None:
        return
    try:
        root, app = app_main()
    except Exception as e:
        log(traceback.format_exc())
        if sys.platform == "win32":     # there may be no console to show it
            ctypes.windll.user32.MessageBoxW(None, f"{APP} cannot start.\n\n{e}", APP, 0x10)
        raise
    calls = queue.Queue()

    def listen():
        while True:
            try:
                other = lock.accept()[0]
                other.sendall(APP.encode())
                other.close()
                calls.put(True)
            except OSError:
                time.sleep(1)
    if lock:
        threading.Thread(target=listen, daemon=True).start()

    def look():
        while not calls.empty():
            calls.get()
            app.raise_window()
        root.after(300, look)
    look()
    root.mainloop()


if __name__ == "__main__":
    if "--pointer" in sys.argv:
        pointer_main()
    elif "--keys" in sys.argv:
        keys_main()
    else:
        main()
