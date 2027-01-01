"""Tests without hardware and without a window. In the folder of signalfill.py:

    python -m unittest discover tests

A pretend calibrator (commands and limits typed from its manual, not from the program), a
pretend module and a pretend PLC check the way from the settings to the pasted number.
"""
import json
import math
import os
import random
import socket
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import serial                           # noqa: E402
from serial.tools import list_ports     # noqa: E402
import signalfill as sf                 # noqa: E402


class PretendCalibrator:
    """Behaves like the serial port of the calibrator."""
    TC = {"0": ("K", -200, 1372), "1": ("E", -250, 1000), "2": ("J", -210, 1200),
          "3": ("T", -250, 400), "4": ("R", -20, 1767), "5": ("B", 600, 1820),
          "6": ("S", -20, 1768), "7": ("N", -200, 1300)}
    RTD = {"0": ("PT100", -200, 800), "6": ("PT1000", -200, 630)}
    PLAIN = {("0", "1"): ("V", -6, 6, 4), ("0", "2"): ("V", -33, 33, 3),
             ("1", "0"): ("I", -24, 24, 3)}

    def __init__(self):
        self.on, self.function, self.range, self.value = 0, "7", "0", 0.0
        self.measures, self.scale, self.input, self.socket = "0", "0", 0.0, None
        self.hold = self.percent = 1        # left like this by the last user
        self.loop_open = self.unplugged = self.silent = self.old = False
        self.log, self.out = [], []

    def what(self):
        """(kind of signal, lowest, highest, decimals)"""
        table = {"3": self.TC, "4": self.RTD}.get(self.function)
        if table:
            return (*table.get(self.range, ("?", 0, 0)), 1)
        return self.PLAIN.get((self.function, self.range), ("?", 0, 0, 0))

    def answer(self, c):
        self.log.append(c)
        if c == "*IDN?":
            return "MAKER,CA5xx,000000000,2.05.000"
        if c == "SO?":
            return f"SO{self.on}"
        if c == "VO?":
            return "ERR13"
        if c[:2] in ("TM", "JC") and self.old:
            return "ERR11"
        if c == "OD0":
            v, small = self.input, self.scale == "0"
            if self.hold or self.percent:
                return " 1.2345E+0"
            if self.measures == "1":
                return f"{v:8.3f}E-3"
            return "99999.E+3" if small and abs(v) > 6 or abs(v) > 55 else (
                f"{v:8.4f}E+0" if small else f"{v:8.3f}E+0")
        if c in ("SO0", "SO1"):
            self.on = int(c[2])
            if self.loop_open and self.function == "1":
                self.on = 0
        elif c[:2] == "SF":
            self.function = c[2:]
        elif c[:2] == "SR":
            if self.on:
                return "ERR13"
            self.range = c[2:]
        elif c[:2] == "SD":
            _, low, high, digits = self.what()
            if not low <= float(c[2:]) <= high or len(c.partition(".")[2]) != digits:
                return "ERR12"
            self.value = float(c[2:])
        elif c[:2] == "TM":
            self.socket = "BA"[int(c[2])]
        elif c[:3] in ("MF0", "MR0"):
            if c[1] == "F":
                self.measures = c[4:]
            else:
                self.scale = c[4:]
        elif c == "HD0":
            self.hold = 0
        elif c == "MSC0":
            self.percent = 0
        elif c not in ("JC1", "SSC0"):
            return "ERR11"
        return c

    # what the program uses of a serial port
    def __call__(self, port, *_, **__):
        if self.unplugged or port != "COM6":
            raise serial.SerialException("not there")
        return self

    def reset_input_buffer(self):
        if self.unplugged:
            raise OSError("gone")
        self.out.clear()

    def write(self, data):
        if self.unplugged:
            raise OSError("gone")
        if not self.silent:
            self.out.append(self.answer(data.decode("ascii")[:-2]))

    def readline(self):
        return (self.out.pop(0) + "\r\n").encode() if self.out else b""

    def close(self):
        pass


class PretendModule:
    """A Modbus TCP module. function(address) gives a register that is read."""

    def __init__(self):
        self.registers, self.mode, self.links, self.asked = {}, "", [], []
        self.function = lambda a: self.registers.get(a, 0)
        self.sock = socket.create_server(("127.0.0.1", 0))
        self.port = self.sock.getsockname()[1]
        threading.Thread(target=self.accept, daemon=True).start()

    def accept(self):
        while True:
            try:
                link = self.sock.accept()[0]
            except OSError:
                return
            self.links.append(link)
            threading.Thread(target=self.serve, args=(link,), daemon=True).start()

    def drop(self):
        for link in self.links:
            try:
                link.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def serve(self, link):
        with link, link.makefile("rb") as stream:
            while True:
                try:
                    head = stream.read(7)
                    if len(head) < 7 or self.mode == "close":
                        return
                    tid, _, length, unit = struct.unpack(">HHHB", head)
                    reply = self.answer(stream.read(length - 1))
                    if self.mode != "silent":
                        link.sendall(struct.pack(">HHHB", tid, 0, len(reply) + 1, unit) + reply)
                except (OSError, ValueError):
                    return

    def answer(self, pdu):
        fc, (address, n) = pdu[0], struct.unpack(">HH", pdu[1:5])
        self.asked.append(fc)
        if self.mode == "busy once":
            self.mode = ""
            return bytes([fc | 128, 6])
        if address >= 500:
            return bytes([fc | 128, 2])
        if fc in (3, 4):
            return bytes([fc, 2 * n]) + struct.pack(
                f">{n}H", *(self.function(address + k) & 65535 for k in range(n)))
        if fc == 6 and self.mode != "no 6":
            self.registers[address] = n
            return pdu
        if fc == 16:
            self.registers.update(enumerate(struct.unpack(f">{n}H", pdu[6:]), address))
            return pdu[:5]
        return bytes([fc | 128, 1])


class PretendHelper:
    """Instead of the two helper programs: every paste works and is noted."""
    pasted = []

    def __init__(self, mode, receive=None):
        self.receive = receive

    def send(self, data):
        if "paste" in data:
            self.pasted.append(data["paste"])
            self.receive({"pasted": ""})

    def running(self):
        return True

    def close(self):
        pass


def row(name, signal="V", register=0, kind="uint16", area="holding"):
    return {"id": name, "name": name, "signal": signal, "area": area, "register": register,
            "type": kind}


class Settings(unittest.TestCase):
    def test_numbers(self):
        for text, values in (("0 2.5; 5", [0, 2.5, 5]), ("0, 2.5, 5", [0, 2.5, 5]),
                             ("0,5,10", [0, 5, 10]), ("0 2,5 5", [0, 2.5, 5]), ("", []),
                             (" -10  10 ", [-10, 10])):
            self.assertEqual(sf.numbers(text), values, text)
        for text in ("a", "1 nan", "inf", "1..2"):
            self.assertRaises(ValueError, sf.numbers, text)

    def test_plain(self):
        for value, text in ((5, "5"), (5.0, "5"), (0.1 + 0.2, "0.3"), (123456789.0, "123456789"),
                            (-0.0, "0"), (0.004000123, "0.004000123"), (1e-12, "0"),
                            (1234567.0, "1234567"), (-2.5, "-2.5"), (float("nan"), "nan")):
            self.assertEqual(sf.plain(value), text)

    def test_defaults_are_right(self):
        self.assertEqual(sf.check(sf.DEFAULTS), {})
        for kind, s in sf.SIGNALS.items():
            self.assertTrue(all(s.low <= v <= s.high for v in sf.numbers(s.first)), kind)

    def test_check(self):
        cfg = json.loads(json.dumps(sf.DEFAULTS))
        cfg["inputs"] = [row("AI 1", register=5, kind="float32"), row("AI 1", register=6),
                         row("", register="x")]
        cfg["steps"]["inB"], cfg["settle"], cfg["modbus"]["host"] = "0", "", "http://x"
        self.assertEqual(set(sf.check(cfg)), {
            "inputs.AI 1.name", "inputs.AI 1.register", "inputs..name", "inputs..register",
            "steps.inB", "settle", "modbus.host"})
        cfg["modbus"]["unit"] = 0                   # allowed for Ethernet only
        self.assertNotIn("modbus.unit", sf.check(cfg))
        cfg["modbus"]["link"] = "rtu"
        self.assertIn("modbus.unit", sf.check(cfg))

    def test_strange_files(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "s.json")
            with mock.patch.object(sf, "CONFIG_FILE", path), mock.patch.object(
                    sf, "LOG_FILE", os.path.join(folder, "log.txt")):
                self.assertEqual(sf.load_config(), sf.DEFAULTS)
                for text in ("", "[]", "5", "{", '{"inputs": 5, "steps": [], "modbus": null}',
                             '{"hotkey": "F7", "socket": 3, "settle": {}, "demo": true}'):
                    with open(path, "w", encoding="utf-8") as f:
                        f.write(text)
                    self.assertEqual(sf.load_config(), sf.DEFAULTS, text)
                with open(path, "w", encoding="utf-8-sig") as f:
                    json.dump({"hotkey": "Shift", "yes": 1, "inputs": [
                        row("ช่อง 1", "K"), row("ช่อง 1", "?"), 7]}, f)
                cfg = sf.load_config()
                sf.save_config(cfg)
                self.assertEqual(sf.load_config(), cfg)
        self.assertEqual([r["signal"] for r in cfg["inputs"]], ["K", "V"])
        self.assertNotEqual(cfg["inputs"][0]["id"], cfg["inputs"][1]["id"])
        self.assertEqual((cfg["hotkey"], "yes" in cfg), ("Shift", False))

    def test_ports_file(self):
        cfg = json.loads(json.dumps(sf.DEFAULTS))
        cfg["inputs"] = [row("ช่อง 1 = 50 % ; #x", "K", 3, "float32", "input"), row("", "I", "x")]
        cfg["outputs"] = [row("AO 1", "I", 100, "int16")]
        cfg["steps"].update(inK="0 500", outI="4 20")
        cfg["scale"].update(I_low="4", I_high="20", I_first="5530", I_last="27648")
        cfg["in_scale"].update(K_low="-50", K_high="150,5", K_first="-500", K_last="1505",
                               V_first="0", V_last="5")     # no port uses V: not in the file
        text = sf.ports_to_ini(cfg)
        self.assertIn("TC type K = -50 to 150,5 °C = register -500 to 1505", text)
        cfg["in_scale"].update(V_first="", V_last="")
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "p.ini")
            for code in ("utf-8", "utf-8-sig", "utf-16"):
                with open(path, "w", encoding=code) as f:
                    f.write(text)
                new = sf.ports_from_ini(sf.read_text(path))
                for side in ("inputs", "outputs"):
                    self.assertEqual([{**r, "id": 0, "register": str(r["register"])}
                                      for r in cfg[side]], [{**r, "id": 0} for r in new[side]])
                self.assertEqual(new["steps"], {"inK": "0 500", "inI": cfg["steps"]["inI"],
                                                "outI": "4 20"})
                self.assertEqual(new["scale"], {k: v for k, v in cfg["scale"].items()
                                                if k[0] == "I"})
                self.assertEqual(new["in_scale"], cfg["in_scale"])
        port = "[INPUT 1]\nName=a\nSignal=tc k\nRegister=1\nData Type=UINT16\n"
        new = sf.ports_from_ini(port)
        self.assertEqual((new["inputs"][0]["signal"], new["outputs"]), ("K", []))
        self.assertEqual(new["in_scale"], sf.DEFAULTS["in_scale"])      # no scale: it is off
        new = sf.ports_from_ini(port + "[input scale]\nTC  K = 0 to 100 = 0 to 1000")
        self.assertEqual(sf.in_unit(new, "K", 253), "25.3 °C")
        for text, problem in (
                ("", "no ports"), ("hello", "not a ports file"), (port + port, "two times"),
                (port + "name=b", "two lines"), (port.replace("tc k", "TC X"), "TC X"),
                (port.replace("INPUT", "output"), "signal"), (port + "scale=2", "scale"),
                (port.replace("Data", "x"), "not known"), (port + "[Inptu 2]", "Inptu 2"),
                (port.replace("UINT16", ""), "nothing is given"),
                (port + "[Input scale]\nmA = 5", "write it like this"),
                (port + "[Output scale]\nPT100 = 0 to 1 = 0 to 1", "write it like this"),
                (port + "[Values to send]\noutputs PT100 = 1", "outputs pt100")):
            with self.assertRaisesRegex(ValueError, problem):
                sf.ports_from_ini(text)

    def test_scale(self):
        one, whole = row("AO 1", kind="float32"), row("AO 1", kind="int16")
        cfg = json.loads(json.dumps(sf.DEFAULTS))
        for kind in ("V", "I"):                     # the default is 1 to 1
            for v in (0, 2.5, 10, -3.3, 20):
                self.assertAlmostEqual(sf.to_register(one, v, sf.scale_of(cfg, kind)), v)
        self.assertEqual(sf.to_register(whole, 10, sf.scale_of(cfg, "V")), 10)
        with self.assertRaisesRegex(sf.Refused, "2.5 V would be 2.5 .* whole numbers"):
            sf.to_register(whole, 2.5, sf.scale_of(cfg, "V"))
        for v, raw in ((0, 0), (2.5, 6912), (3.3, 9124), (10, 27648), (-10, -27648)):
            self.assertEqual(sf.to_register(whole, v, (0, 10, 0, 27648)), raw)
        self.assertEqual([sf.to_register(whole, v, (4, 20, 0, 27648)) for v in (4, 12, 20)],
                         [0, 13824, 27648])
        with self.assertRaisesRegex(sf.Refused, "does not fit"):
            sf.to_register(whole, 20, (0, 10, 0, 27648))
        cfg["outputs"] = [whole, {**one, "id": "b", "name": "AO 2", "register": 2}]
        self.assertEqual(sf.check(cfg), {})
        cfg["steps"]["outV"] = "0 2.5"              # only the port with whole numbers is wrong
        self.assertEqual(set(sf.check(cfg)), {"outputs.AO 1.type"})
        cfg["scale"]["V_last"] = "27648"
        self.assertEqual(sf.check(cfg), {})
        for name, value in (("V_last", "0"), ("V_low", "x"), ("V_high", ""), ("V_first", "nan")):
            wrong = {**cfg, "scale": {**cfg["scale"], name: value}}
            self.assertTrue(any(k.startswith("scale.V_") for k in sf.check(wrong)), name)

    def test_input_scale(self):
        cfg = json.loads(json.dumps(sf.DEFAULTS))
        self.assertEqual([sf.in_unit(cfg, kind, 13825) for kind in sf.SIGNALS], [""] * 12)
        cfg["in_scale"].update(I_first="0", I_last="27648", PT100_first="0", PT100_last="1000",
                               K_low="-100", K_first="-10000", K_last="1e4", V_low="-10",
                               V_first="-27648", V_last="27648", J_low="x")
        for kind, raw, text in (
                ("I", "13825", "12.001 mA"), ("I", 0, "4.000 mA"), ("I", 5530, "7.200 mA"),
                ("PT100", "253", "25.3 °C"), ("K", "-2504", "-25.04 °C"),
                ("V", -6912, "-2.500 V"), ("V", "-0.1", "0.000 V"), ("I", None, ""),
                ("I", "…", ""), ("J", 5, "")):
            self.assertEqual(sf.in_unit(cfg, kind, raw), text, (kind, raw))
        self.assertEqual(sf.check(cfg), {})         # J has no numbers for the register: it is off
        again = json.loads(json.dumps(sf.DEFAULTS))
        sf.merge(again, cfg)                        # as after a new start
        self.assertEqual(again["in_scale"], cfg["in_scale"])
        for name, value in (("I_last", ""), ("I_low", "x"), ("I_high", "4"), ("I_first", "nan"),
                            ("I_first", "27648")):
            wrong = {**cfg, "in_scale": {**cfg["in_scale"], name: value}}
            self.assertEqual(sf.in_unit(wrong, "I", 0), "", name)
            self.assertEqual([k[:11] for k in sf.check(wrong)], ["in_scale.I_"], name)

    def test_values_from_older_versions(self):
        old = {"outputs": [row("AO 1", kind="int16")], "steps": {"outV": "0 13824 27648"}}
        cfg = json.loads(json.dumps(sf.DEFAULTS))
        sf.merge(cfg, old)                          # raw values are marked, and never sent
        self.assertIn("type the values in V, from -55 to 55", sf.check(cfg)["steps.outV"])
        port = "[Output 1]\nname=a\nsignal=V\nregister=1\ndata type=int16\n[Values to send]\n"
        new = sf.ports_from_ini(port + "outputs V = 0 5")
        self.assertEqual([new["scale"]["V_" + x] for x in sf.SCALE], [0, 10, 0, 10])
        new = sf.ports_from_ini(port + "outputs V = 0 5\n[Output scale]\nV = 0 to 10 = 0 to 4095")
        self.assertEqual([new["scale"]["V_" + x] for x in sf.SCALE], ["0", "10", "0", "4095"])
        with self.assertRaisesRegex(ValueError, "write it like this"):
            sf.ports_from_ini(port + "[Output scale]\nV = 27648")

    def test_new_row(self):
        cfg = {"inputs": [row("AI 09", register=4, kind="float32")], "outputs": []}
        new = sf.new_row(cfg, "inputs")
        self.assertEqual((new["name"], new["register"]), ("AI 10", 6))
        self.assertEqual(sf.new_row(cfg, "outputs")["name"], "AO 1")


class Bus(unittest.TestCase):
    VALUES = {"uint16": (0, 65535), "int16": (-32768, 32767), "uint32": (65536, 4294967295),
              "int32": (-2147483648, 5), "float32": (-1.5, 1234567.0)}

    def settings(self, port, **more):
        return {**sf.DEFAULTS["modbus"], "host": "127.0.0.1", "port": port, "timeout": 0.4,
                **more}

    def test_byte_orders(self):
        self.assertEqual([sf.swap(b"ABCD", order) for order in ("ABCD", "CDAB", "BADC", "DCBA")],
                         [b"ABCD", b"CDAB", b"BADC", b"DCBA"])

    def test_client(self):
        module = PretendModule()
        for order in ("ABCD", "CDAB", "BADC", "DCBA"):
            m = sf.Module(self.settings(module.port, order=order))
            for kind, values in self.VALUES.items():
                for value in values:
                    m.write(row("x", register=7, kind=kind), value)
                    self.assertEqual(m.read(row("x", register=7, kind=kind)), value)
            m.close()

    def test_client_and_a_difficult_module(self):
        module = PretendModule()
        m, x = sf.Module(self.settings(module.port)), row("x", register=3)
        module.registers[3] = 42
        self.assertEqual(m.read(x), 42)
        module.drop()                               # an idle connection was closed
        self.assertEqual(m.read(x), 42)
        module.mode = "busy once"
        self.assertEqual(m.read(x), 42)
        module.mode = "no 6"
        m.write(x, 43)
        self.assertEqual((module.registers[3], module.asked[-2:]), (43, [6, 16]))
        with self.assertRaisesRegex(sf.Refused, "address does not exist"):
            m.read(row("x", register=600))
        module.mode = "silent"
        with self.assertRaisesRegex(sf.DeviceError, "did not answer"):
            m.read(x)
        module.mode = "close"
        with self.assertRaisesRegex(sf.DeviceError, "closed the connection"):
            m.read(x)
        m.close()

    def test_server(self):
        with socket.create_server(("127.0.0.1", 0)) as free:
            port = free.getsockname()[1]
        m, x = sf.Module(self.settings(port, role="server")), row("x", register=9)
        with self.assertRaisesRegex(sf.Refused, "Nothing has connected"):
            m.read(x)
        plc = sf.Module(self.settings(port))        # the program is client and server here
        plc.write(x, 77)
        self.assertEqual(m.read(x), 77)
        self.assertLess(time.monotonic() - m.written(x), 1)
        with self.assertRaisesRegex(sf.Refused, "did not read register 9"):
            m.write(x, 78)
        threading.Timer(0.1, plc.read, [x]).start()
        m.write(x, 79)
        self.assertEqual(plc.read(x), 79)
        plc.close()
        m.close()

    def test_requests_between_those_of_other_units(self):
        server = sf.RtuServer.__new__(sf.RtuServer)
        server.unit = 5

        def frame(*data):
            return bytes(data) + sf.Modbus.crc(bytes(data))
        mine, other = frame(5, 3, 0, 1, 0, 1), frame(7, 3, 4, 5, 3, 0, 1)
        self.assertEqual(server._find(other + b"\x05" + mine + b"rest"), (mine, b"rest"))
        self.assertEqual(server._find(mine[:5])[0], None)
        self.assertEqual(sf.Modbus.crc(b"\x01\x03\x00\x00\x00\x01"), b"\x84\x0a")


class Resting(unittest.TestCase):
    """When may a value be pasted? Simulated time, one reading every 0.16 seconds."""

    def first(self, constant, noise, refresh=0):
        """(time, error) of the first resting value after a step from 0 to 20000."""
        steady, dice, shown, value = sf.Steady(1.2, refresh), random.Random(3), -9, 0
        for n in range(1, 2000):
            t = n * 0.16
            if t - shown >= refresh:                # the device shows a new reading
                shown = t
                value = round(20000 * (1 - math.exp(-t / constant)) + dice.gauss(0, noise))
            if steady.add(t, value, max(3, value * 0.0003)) == "still" and t >= 2:
                return t, abs(value - 20000)
        self.fail("never still")

    def test_fast_module(self):
        for noise in (0, 1.5, 4):
            t, error = self.first(0.05, noise)
            self.assertLess(t, 5, noise)
            self.assertLessEqual(error, 4 * noise, noise)

    def test_slow_module(self):
        for constant in (1, 3, 10):
            for noise in (0, 2):
                for refresh in (0, 1):
                    self.assertLess(self.first(constant, noise, refresh)[1], 100,
                                    (constant, noise, refresh))     # 100 is 0.5 %

    def test_strong_noise(self):
        steady, dice, seen = sf.Steady(1.2, 0), random.Random(4), set()
        for n in range(200):
            seen.add(steady.add(n * 0.16, 1000 + dice.gauss(0, 300), 3))
        self.assertEqual(seen, {"moving", "noise"})


class Measuring(unittest.TestCase):
    """The complete way, with short waiting times."""

    def setUp(self):
        self.cal, self.module = PretendCalibrator(), PretendModule()
        PretendHelper.pasted = self.pasted = []
        ports = [types.SimpleNamespace(device="COM4", vid=0x0B21, description="USB MODEM"),
                 types.SimpleNamespace(device="COM6", vid=0x0B21, description="USB UART")]
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.log = os.path.join(folder.name, "log.txt")
        for target, name, new in (
                (serial, "Serial", self.cal), (list_ports, "comports", lambda: ports),
                (sf, "Helper", PretendHelper), (sf.Engine, "STILL", 0.3),
                (sf.Engine, "REFRESH", 0.3), (sf, "LOG_FILE", self.log)):
            patch = mock.patch.object(target, name, new)
            patch.start()
            self.addCleanup(patch.stop)
        self.cfg = json.loads(json.dumps(sf.DEFAULTS))
        self.cfg.update(settle=0.2, inputs=[
            row("AI 1", "V", 0), row("AI 2", "V", 1), row("AI 3", "K", 2, "int16")],
            outputs=[row("AO 1", "V", 100, "int16"), row("AO 2", "I", 101, "int16")])
        self.cfg["modbus"].update(host="127.0.0.1", port=self.module.port, timeout=0.4)
        self.cfg["steps"].update(inV="0 5 10", inK="0 1372", outV="0 10", outI="4 20")
        self.cfg["scale"].update(V_last=27648, I_low=4, I_first=5530, I_last=27648)
        self.module.function = lambda a: self.module.registers.get(a, 0) if a >= 100 else (
            round(self.cal.value * 10) if self.cal.on else 0)
        self.engine = sf.Engine(self.cfg)
        self.engine.app_focus = False
        self.engine.start()
        self.addCleanup(self.engine.close)

    def until(self, wish, seconds=6):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = self.engine.snapshot()
            if wish(s):
                return s
            time.sleep(0.02)
        self.fail(f"waited too long: {self.engine.snapshot()}")

    def run_port(self, count):
        for n in range(count):
            self.until(lambda s, n=n: s["ready"] and s["active"]["step"] == n)
            self.engine.do("hotkey")
        return self.until(lambda s: not s["active"])

    def problem(self):
        return self.until(lambda s: s["message"] and not s["active"])

    def test_inputs(self):
        self.engine.do("start", "inputs", "AI 1")
        s = self.run_port(3)
        self.assertEqual((s["waiting"], s["next"], self.cal.on), (True, ("inputs", "AI 2"), 0))
        self.engine.do("hotkey")                    # the next port of the same kind
        self.until(lambda s: s["active"])
        s = self.run_port(3)
        self.assertEqual((s["waiting"], s["next"]), (False, ("inputs", "AI 3")))
        self.assertIn("uses TC type K", s["news"])
        self.engine.do("start", "inputs", "AI 3")
        self.until(lambda s: s["active"])
        self.assertEqual((self.cal.what()[0], self.cal.socket), ("K", "A"))
        s = self.run_port(2)
        self.assertEqual(self.pasted, ["0", "50", "100"] * 2 + ["0", "13720"])
        self.assertEqual((s["news"], self.cal.on), ("All ports are done.", 0))
        self.assertFalse(os.path.exists(self.log))

    def test_input_scale_is_only_shown(self):
        """The mouse label shows V, mA or °C too, but the raw value is pasted."""
        shown = []
        self.engine.pointer.send = lambda data: shown.append((data["show"] or [""] * 2)[:2])
        self.cfg["in_scale"].update(V_first="0", V_last="100")
        self.cfg["inputs"] = self.cfg["inputs"][:1]
        self.engine.do("start", "inputs", "AI 1")
        self.run_port(3)
        self.assertEqual(self.pasted, ["0", "50", "100"])
        self.assertIn(["50", "AI 1   5 V → 5.000 V"], shown)
        self.cfg["in_scale"].update(V_last="x")     # a wrong scale never stops the work
        self.engine.do("start", "inputs", "AI 1")
        self.until(lambda s: s["ready"])
        self.until(lambda s: shown[-1] == ["0", "AI 1   0 V"])
        self.cfg["in_scale"].update(V_last="100")
        self.engine.do("start", "outputs", "AO 1")  # the calibrator already reads in V
        self.until(lambda s: s["ready"] and s["active"]["side"] == "outputs")
        self.until(lambda s: shown[-1] == ["0.0000", "AO 1   0 V"])

    def test_all_signals(self):
        for kind, s in sf.SIGNALS.items():
            self.cfg["inputs"][0].update(signal=kind, type="int16")
            self.cfg["steps"]["in" + kind] = f"{s.low} {s.high}"
            self.engine.do("start", "inputs", "AI 1")
            for n, value in enumerate((s.low, s.high)):
                self.until(lambda x, n=n: x["ready"] and x["active"]["step"] == n)
                self.assertEqual((self.cal.what()[0], self.cal.value, self.cal.on),
                                 (kind, value, 1))
                self.engine.do("step", 1)
            self.engine.do("stop")
            self.until(lambda x: not x["active"])

    def test_outputs(self):
        def leads():                                # 27648 is 10 V or 20 mA
            while not self.engine.finished.is_set():
                a = self.engine.active
                if a:
                    self.cal.input = self.module.registers.get(a["row"]["register"], 0) / (
                        2764.8 if a["kind"] == "V" else 1382.4)
                time.sleep(0.01)
        threading.Thread(target=leads, daemon=True).start()
        self.engine.do("start", "outputs", "AO 1")
        self.run_port(2)
        self.assertEqual(self.module.registers[100], 0)
        self.engine.do("start", "outputs", "AO 2")
        self.until(lambda s: s["active"])
        self.run_port(2)
        self.assertEqual(self.pasted, ["0.0000", "10.000", "4.000", "20.000"])
        self.assertEqual(self.module.registers[101], 5530)      # the value nearest to 0

    def test_signal_off_when_a_device_is_lost(self):
        self.engine.do("start", "outputs", "AO 1")
        self.until(lambda s: s["ready"])
        self.engine.do("step", 1)
        self.until(lambda s: s["ready"] and s["active"]["step"] == 1)
        self.cal.unplugged = True
        s = self.problem()
        self.assertIn("connection to the calibrator was lost", s["message"])
        self.assertEqual(self.module.registers[100], 0)
        self.cal.unplugged = False
        self.engine.do("start", "inputs", "AI 1")   # connects again by itself
        self.until(lambda s: s["ready"])
        self.module.mode = "silent"
        s = self.problem()
        self.assertIn("did not answer", s["message"])
        self.assertEqual((self.cal.on, s["warning"]), (0, ""))

    def test_warning_when_the_signal_may_stay_on(self):
        self.engine.do("start", "outputs", "AO 1")
        self.until(lambda s: s["ready"])
        self.module.mode = "silent"
        self.assertIn("AO 1 may still be on", self.problem()["warning"])
        self.module.mode = ""
        self.engine.do("start", "inputs", "AI 1")
        self.until(lambda s: s["ready"])
        self.cal.unplugged = True
        self.assertIn("calibrator may still be sending", self.problem()["warning"])

    def test_server_waits_for_the_other_system(self):
        """The PLC writes every 1.2 seconds. Until then the register holds the old value."""
        with socket.create_server(("127.0.0.1", 0)) as free:
            port = free.getsockname()[1]
        self.cfg["modbus"].update(role="server", port=port)
        self.engine.do("connect")
        self.until(lambda s: s["modbus"][0] == "connecting")
        plc = sf.Module({**sf.DEFAULTS["modbus"], "host": "127.0.0.1", "port": port})
        self.addCleanup(plc.close)

        def cycle():
            while not self.engine.finished.is_set():
                plc.write(self.cfg["inputs"][0], self.module.function(0))
                self.engine.finished.wait(1.2)
        threading.Thread(target=cycle, daemon=True).start()
        self.until(lambda s: s["modbus"][0] == "on")
        self.engine.do("start", "inputs", "AI 1")
        self.run_port(3)
        self.assertEqual(self.pasted, ["0", "50", "100"])

    def test_calibrator_switches_off_by_itself(self):
        self.cfg["inputs"][0]["signal"], self.cal.loop_open = "I", True
        self.engine.do("start", "inputs", "AI 1")
        self.assertIn("switched its output off", self.problem()["message"])

    def test_no_valid_number(self):
        self.cfg["inputs"][0]["type"] = "float32"
        self.module.function = lambda a: 0x7FC0     # this is not a number
        self.engine.do("start", "inputs", "AI 1")
        self.assertIn("no valid number", self.problem()["message"])
        self.assertEqual(self.cal.on, 0)

    def test_old_calibrator(self):
        self.cal.old = True
        self.engine.do("start", "inputs", "AI 3")
        self.until(lambda s: s["ready"])

    def test_waits_until_the_value_is_steady(self):
        end = time.monotonic() + 1.5                # a slow module: it creeps to 50

        def creep(_):
            return round(50 - 200 * max(0, end - time.monotonic()))
        self.module.function = creep
        self.engine.do("start", "inputs", "AI 1")
        self.until(lambda s: s["value"])
        self.engine.do("hotkey")
        time.sleep(0.3)
        self.assertEqual(self.pasted, [])
        s = self.until(lambda s: s["ready"])
        self.assertEqual(s["value"], "50")
        self.engine.do("hotkey")
        self.until(lambda s: s["active"]["step"] == 1)
        self.assertEqual(self.pasted, ["50"])

    def test_nothing_is_pasted_into_the_program_itself(self):
        self.engine.do("start", "inputs", "AI 1")
        self.engine.app_focus = True
        self.until(lambda s: s["ready"])
        self.engine.do("hotkey")
        self.until(lambda s: "spreadsheet first" in s["message"])
        self.assertEqual(self.pasted, [])

    def test_other_value(self):
        self.engine.do("start", "inputs", "AI 1")
        self.until(lambda s: s["ready"])
        for text, problem in (("40", "from -33 to 33"), ("x", "Type a number"), ("nan", "Type a")):
            self.engine.do("send", text)
            self.until(lambda s, problem=problem: problem in s["message"])
        self.engine.do("send", "7,25")
        self.until(lambda s: s["ready"] and s["active"]["sent"] == 7.25)
        self.assertEqual((self.cal.value, self.cal.range), (7.25, "2"))

    def test_closing_switches_off(self):
        self.engine.do("start", "inputs", "AI 1")
        self.until(lambda s: s["ready"])
        self.engine.close()
        self.assertEqual(self.cal.on, 0)


if __name__ == "__main__":
    unittest.main()
