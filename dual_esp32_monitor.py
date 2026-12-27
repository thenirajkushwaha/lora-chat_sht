#!/usr/bin/env python3
"""
ISDC-2027 Single/Dual ESP32 Serial Monitor, LoRa Verifier & Messenger
=====================================================================
Operates cleanly with ONE LoRa/ESP32 connected OR TWO ESP32s connected.
Cross-platform across Linux (/dev/ttyUSB*, /dev/ttyACM*) & Windows 11 (COM*).

Features:
  - Auto & Manual ESP32 port selection mapped to Module Role
    (Hardware Tester [Blink+Chat], Spotter TX Flight, Drone RX Pixhawk)
  - Dedicated Auto Connect button, Flash Role buttons, Auto Flash & Connect
  - Full 4-Stage SX1278 Hardware Verification + 5x Blue LED Blink (2.0s period)
  - Over-the-Air 433.92 MHz LoRa Free-Text Messenger + Delivery ACK + RTT/RSSI/SNR
  - End-to-End RF Ping-Pong + 5-Packet RF Stress Test + Live Link Quality Bar
  - GUI (Tkinter), --verify, --send, --flash, --cli, and --pins modes
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
import queue
import re
import subprocess
import sys
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]
    list_ports = None  # type: ignore[assignment]

PROJECT_ROOT = Path(__file__).resolve().parents[1]
TESTER_SKETCH_DIR = PROJECT_ROOT / "esp32_lora_tester" / "lora_hardware_tester"
SPOTTER_SKETCH_DIR = (
    PROJECT_ROOT / "archive" / "esp32_offloaded_v1" / "esp32" / "lora_kill_switch" / "kill_tx_spotter"
)
DRONE_RX_SKETCH_DIR = (
    PROJECT_ROOT / "archive" / "esp32_offloaded_v1" / "esp32" / "lora_kill_switch" / "kill_rx_drone"
)
LOG_DIR = PROJECT_ROOT / "esp32_lora_tester" / "logs"

ROLE_TESTER = "Hardware Tester (Blink+Chat)"
ROLE_SPOTTER_TX = "Spotter TX (Flight)"
ROLE_DRONE_RX = "Drone RX (Pixhawk LAND)"
NONE_PORT = "<None>"

ROLE_SKETCHES: Dict[str, Path] = {
    ROLE_TESTER: TESTER_SKETCH_DIR,
    ROLE_SPOTTER_TX: SPOTTER_SKETCH_DIR,
    ROLE_DRONE_RX: DRONE_RX_SKETCH_DIR,
}

PIN_CONFIG_LINES: List[Tuple[str, str, str]] = [
    ("SX1278 Power", "VCC -> 3.3V (NEVER 5V!), GND -> GND", "Spotter TX & Drone RX"),
    ("SX1278 SPI", "SCK=GPIO18, MISO=GPIO19, MOSI=GPIO23, NSS/CS=GPIO5", "Both ESP32 boards"),
    ("SX1278 Ctrl", "RESET=GPIO14, DIO0=GPIO26", "Both ESP32 boards"),
    ("Blue Status LED", "GPIO2 (5 blinks @ 2.0s period: 1s ON / 1s OFF)", "Verify confirmation"),
    ("Safety Toggle", "GPIO27 <-> GND (0/LOW=Safe, 1/HIGH=Trigger LAND)", "Spotter TX ESP32"),
    ("Pixhawk UART2", "TX2=GPIO17 -> PixRX, RX2=GPIO16 -> PixTX, HW_KILL=GPIO25", "Drone RX ESP32"),
]

_DIAG_RE = re.compile(
    r"VER=0x([0-9A-Fa-f]+)\s+OP=0x([0-9A-Fa-f]+).*?FRF=0x([0-9A-Fa-f]+)"
)
_RF_METRICS_RE = re.compile(r"RSSI=(-?\d+)\s*dBm.*?SNR=(-?\d+(?:\.\d+)?)", re.IGNORECASE)
_RTT_RE = re.compile(r"RTT=(\d+)\s*ms", re.IGNORECASE)
_SW_RE = re.compile(r"SW(?:27)?=(?:0\(?SAFE|1\(?OPEN|([01]))", re.IGNORECASE)


@dataclass
class PortDescriptor:
    device: str
    busnum: Optional[int]
    devnum: Optional[int]
    description: str
    hwid: str = ""
    manufacturer: str = ""
    serial_number: str = ""
    location: str = ""

    @property
    def is_esp_uart(self) -> bool:
        hay = f"{self.description} {self.manufacturer} {self.hwid}".upper()
        return any(
            k in hay
            for k in (
                "CP210",
                "CH340",
                "CH341",
                "CH910",
                "FTDI",
                "ESP32",
                "ESPRESSIF",
                "10C4:EA60",
                "1A86:",
                "303A:",
                "0403:6001",
                "USB SERIAL",
                "USB-SERIAL",
                "UART",
            )
        )

    @property
    def vid_pid(self) -> str:
        m = re.search(r"VID:PID=([0-9A-Fa-f]{4}:[0-9A-Fa-f]{4})", self.hwid or "", re.IGNORECASE)
        return m.group(1).upper() if m else ""

    @property
    def label(self) -> str:
        details: List[str] = []
        desc = (self.description or self.manufacturer or "Serial Device").strip()
        # Avoid repeating the COM port inside description if Windows already appends "(COMx)"
        desc_clean = re.sub(rf"\s*\({re.escape(self.device)}\)\s*$", "", desc, flags=re.IGNORECASE).strip()
        details.append(desc_clean or "Serial Device")
        if self.vid_pid:
            details.append(self.vid_pid)
        if self.busnum is not None:
            details.append(f"USB Bus {self.busnum}")
        elif self.location:
            details.append(f"Loc {self.location}")
        if self.serial_number:
            details.append(f"SN:{self.serial_number[:10]}")
        return f"{self.device} | {' | '.join(details)}"


@dataclass
class BoardHealth:
    connected_serial: bool = False
    lora_state: str = "UNKNOWN"  # UNKNOWN | PASS | FAIL
    last_ver_hex: str = "-"
    last_op_hex: str = "-"
    rf_verified: bool = False
    last_rssi: Optional[int] = None
    last_snr: Optional[float] = None
    last_rtt_ms: Optional[int] = None
    switch_state: str = "-"
    note: str = "Not checked"
    lines_rx: int = 0
    history: List[str] = field(default_factory=list)


def _sysfs_usb_bus_dev(dev_path: str) -> Tuple[Optional[int], Optional[int]]:
    if not dev_path.startswith("/dev/"):
        return None, None
    name = Path(dev_path).name
    sys_tty = Path("/sys/class/tty") / name / "device"
    if not sys_tty.exists():
        return None, None
    cur = sys_tty.resolve()
    while cur != cur.parent:
        bus_file = cur / "busnum"
        dev_file = cur / "devnum"
        if bus_file.exists() and dev_file.exists():
            try:
                return int(bus_file.read_text().strip()), int(dev_file.read_text().strip())
            except ValueError:
                return None, None
        cur = cur.parent
    return None, None


def _port_sort_key(desc: PortDescriptor) -> Tuple[int, str]:
    # Put likely ESP32 USB-UART bridges first, sorted deterministically by COM number / device name
    m = re.search(r"(\d+)$", desc.device)
    num = int(m.group(1)) if m else 999
    return (0 if desc.is_esp_uart else 1, f"{num:04d}_{desc.device}")


def extract_device_name(selection: str) -> str:
    """Extract raw OS device path/COM port (e.g. 'COM5' or '/dev/ttyUSB0') from dropdown text."""
    text = (selection or "").strip()
    if not text or text == NONE_PORT:
        return NONE_PORT
    return text.split("|", 1)[0].strip()


def discover_esp32_ports(include_all_ports: bool = False) -> List[PortDescriptor]:
    """Scan all live OS-connected serial hardware dynamically (zero pre-baked port list)."""
    found: List[PortDescriptor] = []
    seen = set()
    if list_ports is not None:
        for p in list_ports.comports():
            dev = (p.device or "").strip()
            if not dev:
                continue
            hwid = (getattr(p, "hwid", "") or "").strip()
            # Filter out dummy Linux /dev/ttyS* kernel placeholders unless include_all_ports is set
            is_real_os_port = hwid.lower() not in ("", "n/a") or dev.upper().startswith("COM") or "/dev/ttyUSB" in dev or "/dev/ttyACM" in dev or "/dev/cu." in dev
            if not include_all_ports and not is_real_os_port:
                continue
            bus, dnum = _sysfs_usb_bus_dev(dev)
            desc = (getattr(p, "description", "") or getattr(p, "product", "") or getattr(p, "manufacturer", "") or "Serial Port").strip()
            found.append(
                PortDescriptor(
                    device=dev,
                    busnum=bus,
                    devnum=dnum,
                    description=desc,
                    hwid=hwid,
                    manufacturer=(getattr(p, "manufacturer", "") or "").strip(),
                    serial_number=(getattr(p, "serial_number", "") or "").strip(),
                    location=(getattr(p, "location", "") or "").strip(),
                )
            )
            seen.add(dev)

    # Also check dereferenced /dev/serial/by-id/* links and /dev/ttyUSB*/ttyACM* if pyserial didn't list them
    for by_id_dir in (Path("/dev/serial/by-id"),):
        if by_id_dir.exists():
            for link in sorted(by_id_dir.iterdir()):
                try:
                    real_dev = str(link.resolve())
                except Exception:
                    continue
                if real_dev not in seen and Path(real_dev).exists():
                    bus, dnum = _sysfs_usb_bus_dev(real_dev)
                    found.append(PortDescriptor(real_dev, bus, dnum, link.name.replace("_", " "), ""))
                    seen.add(real_dev)

    if Path("/dev").exists():
        for pattern in ("ttyUSB*", "ttyACM*"):
            for node in sorted(Path("/dev").glob(pattern)):
                s = str(node)
                if s not in seen:
                    bus, dnum = _sysfs_usb_bus_dev(s)
                    found.append(PortDescriptor(s, bus, dnum, "USB Serial", ""))
                    seen.add(s)

    found.sort(key=_port_sort_key)
    return found


def select_port_for_role(
    ports: List[PortDescriptor],
    role: str,
    exclude_port: Optional[str] = None,
    slot_index: int = 0,
) -> Optional[str]:
    """Select from currently connected ports ONLY based on adapter priority and role."""
    excl = extract_device_name(exclude_port or "")
    candidates = [p for p in ports if p.device != excl]
    if not candidates:
        return None
    esp_cands = [p for p in candidates if p.is_esp_uart] or candidates
    if role == ROLE_DRONE_RX and len(esp_cands) > 1:
        return esp_cands[-1].device
    idx = min(slot_index, len(esp_cands) - 1)
    return esp_cands[idx].device


def pick_default_tx_rx(ports: List[PortDescriptor]) -> Tuple[Optional[str], Optional[str]]:
    a = select_port_for_role(ports, ROLE_SPOTTER_TX, exclude_port=None, slot_index=0)
    b = select_port_for_role(ports, ROLE_DRONE_RX, exclude_port=a, slot_index=0)
    return a, b


def update_health_from_line(health: BoardHealth, line: str) -> None:
    health.lines_rx += 1
    health.history.append(line)
    if len(health.history) > 500:
        del health.history[:-500]

    m_diag = _DIAG_RE.search(line)
    if m_diag:
        ver = m_diag.group(1).upper()
        op = m_diag.group(2).upper()
        health.last_ver_hex = f"0x{ver}"
        health.last_op_hex = f"0x{op}"
        if ver == "12" and op in ("89", "8D", "8B", "88"):
            health.lora_state = "PASS"
            health.note = f"SX1278 OK (VER=0x{ver} OP=0x{op})"
        elif ver == "0":
            health.lora_state = "FAIL"
            health.note = "VER=0x0 (unwired or 3.3V brownout)"
        else:
            health.lora_state = "FAIL"
            health.note = f"Unexpected VER=0x{ver} OP=0x{op}"

    m_sw = _SW_RE.search(line)
    if m_sw:
        if "SAFE" in line.upper() or "=0" in line:
            health.switch_state = "0 (SAFE)"
        elif "OPEN" in line.upper() or "TRIGGER" in line.upper() or "=1" in line:
            health.switch_state = "1 (TRIGGER)"

    if "[PASS] SX1278 LoRa VERIFIED" in line or "SX1278 Ready: YES" in line:
        health.lora_state = "PASS"
        health.note = "SX1278 SPI & 433.92 MHz verified"
    elif "Radio=RX_LISTENING" in line:
        health.lora_state = "PASS"
        health.note = "RX Listening (433.92 MHz)"
    elif "[FAIL]" in line or "SX1278 Ready: NO" in line or "dropped out in RX" in line:
        health.lora_state = "FAIL"
        health.note = line.strip()[:90]

    if any(tok in line for tok in ("[RF PASS]", "[ACK OK]", "[TX PONG]", "[TX ACK]", "[RX]", "[CHAT RX", "[CHAT ACK")):
        health.rf_verified = True
        m_rf = _RF_METRICS_RE.search(line)
        if m_rf:
            health.last_rssi = int(m_rf.group(1))
            health.last_snr = float(m_rf.group(2))
        m_rtt = _RTT_RE.search(line)
        if m_rtt:
            health.last_rtt_ms = int(m_rtt.group(1))


def classify_line_tag(line: str) -> str:
    if any(k in line for k in ("[FAIL]", "[ERR]", "[WARN]", "TIMEOUT", "No ACK", "Ready: NO", "[FLASH ERR")):
        return "err"
    if any(k in line for k in ("[PASS]", "[RF PASS]", "[ACK OK]", "[FLASH PASS]", "Ready: YES")):
        return "ok"
    if "[CHAT " in line:
        return "chat"
    if any(k in line for k in ("[RX]", "[TX", "PONG", "PING")):
        return "rf"
    if "[LED]" in line:
        return "led"
    return "norm"


class Esp32PortSession:
    """Thread-safe pyserial monitor session for one ESP32 board."""

    def __init__(
        self,
        slot_name: str,
        on_line: Callable[[str, str], None],
        on_status: Callable[[str, str], None],
    ) -> None:
        self.slot_name = slot_name
        self.on_line = on_line
        self.on_status = on_status
        self.port: str = ""
        self.baud: int = 115200
        self.ser: Optional["serial.Serial"] = None
        self.health = BoardHealth()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._write_lock = threading.Lock()

    def connect(self, port: str, baud: int = 115200) -> bool:
        self.disconnect()
        if serial is None:
            self.on_status(self.slot_name, "pyserial missing (run pip install -r requirements.txt)")
            return False
        if not port or port == NONE_PORT:
            self.on_status(self.slot_name, "Idle (No port)")
            return False
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.08
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
        except Exception as exc:
            self.health = BoardHealth(connected_serial=False, note=str(exc))
            self.on_line(self.slot_name, f"[HOST ERR] Failed opening {port}: {exc}")
            self.on_status(self.slot_name, f"ERR: {exc}")
            return False

        self.port = port
        self.baud = baud
        self.ser = ser
        self.health = BoardHealth(connected_serial=True, note=f"Open {port} @ {baud}")
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self.on_status(self.slot_name, f"Connected {port}@{baud}")
        return True

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._thread = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.health.connected_serial = False
        self.on_status(self.slot_name, "Disconnected")

    def reset_board(self) -> None:
        if self.ser is None:
            return
        with self._write_lock:
            try:
                self.ser.dtr = False
                self.ser.rts = True
                time.sleep(0.08)
                self.ser.rts = False
                self.on_line(self.slot_name, f"[HOST] Hardware RTS reset pulsed on {self.port}")
            except Exception as exc:
                self.on_line(self.slot_name, f"[HOST ERR] Reset failed: {exc}")

    def send_command(self, cmd: str) -> bool:
        if self.ser is None or not self.ser.is_open:
            self.on_line(self.slot_name, f"[HOST WARN] Port not open; cannot send '{cmd.strip()}'")
            return False
        payload = (cmd.rstrip("\r\n") + "\n").encode("utf-8")
        with self._write_lock:
            try:
                self.ser.write(payload)
                self.ser.flush()
                return True
            except Exception as exc:
                self.on_line(self.slot_name, f"[HOST ERR] Write failed: {exc}")
                return False

    def send_lora_message(self, message: str) -> bool:
        clean = message.strip().replace("\r", " ").replace("\n", " ")
        if not clean:
            return False
        return self.send_command(f">{clean}")

    def _reader_loop(self) -> None:
        buf = bytearray()
        while not self._stop.is_set() and self.ser is not None:
            try:
                chunk = self.ser.read(512)
            except Exception as exc:
                if not self._stop.is_set():
                    self.on_line(self.slot_name, f"[HOST ERR] Serial read error: {exc}")
                    self.health.connected_serial = False
                    self.on_status(self.slot_name, "Link Lost")
                break
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                raw, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                if line:
                    update_health_from_line(self.health, line)
                    self.on_line(self.slot_name, line)


def flash_role_targets(
    targets: List[Tuple[str, str]],
    log_cb: Callable[[str], None],
) -> bool:
    """Compile distinct sketches once and upload each (port, role) target."""
    valid = [(p, r) for p, r in targets if p and p != NONE_PORT]
    if not valid:
        log_cb("[FLASH ERR] No target ESP32 ports selected.")
        return False

    compiled_sketches = set()
    all_ok = True
    for port, role in valid:
        sketch_dir = ROLE_SKETCHES.get(role, TESTER_SKETCH_DIR)
        if not sketch_dir.exists():
            log_cb(f"[FLASH ERR] Missing sketch dir for {role}: {sketch_dir}")
            all_ok = False
            continue
        if str(sketch_dir) not in compiled_sketches:
            log_cb(f"[FLASH] Compiling {sketch_dir.name} ({role}) ...")
            try:
                comp = subprocess.run(
                    ["arduino-cli", "compile", "--fqbn", "esp32:esp32:esp32", str(sketch_dir)],
                    capture_output=True,
                    text=True,
                )
            except FileNotFoundError:
                log_cb("[FLASH ERR] 'arduino-cli' not installed in PATH. Install arduino-cli to flash.")
                return False
            if comp.returncode != 0:
                log_cb(f"[FLASH ERR] Compile failed ({sketch_dir.name}):\n{comp.stdout}\n{comp.stderr}")
                all_ok = False
                continue
            compiled_sketches.add(str(sketch_dir))
            log_cb(f"[FLASH] Compile OK: {sketch_dir.name}")

        log_cb(f"[FLASH] Uploading {sketch_dir.name} -> {port} ...")
        up = subprocess.run(
            ["arduino-cli", "upload", "-p", port, "--fqbn", "esp32:esp32:esp32", str(sketch_dir)],
            capture_output=True,
            text=True,
        )
        if up.returncode != 0:
            log_cb(f"[FLASH ERR] Upload failed on {port}:\n{up.stdout}\n{up.stderr}")
            all_ok = False
        else:
            log_cb(f"[FLASH PASS] Uploaded {sketch_dir.name} cleanly to {port}")
    return all_ok


def format_pinout_banner() -> str:
    lines = ["=== ISDC-2027 ESP32 <-> SX1278 PIN CONFIGURATION ==="]
    for sec, pins, role in PIN_CONFIG_LINES:
        lines.append(f"  {sec:<16}: {pins}  [{role}]")
    lines.append("  Device Scan     : Dynamically lists all currently plugged USB/COM serial ports")
    return "\n".join(lines)


def run_headless_verify(
    port_a: Optional[str],
    port_b: Optional[str],
    baud: int,
    send_msg: Optional[str] = None,
) -> int:
    """Supports 1-board standalone verification OR 2-board RF end-to-end verification."""
    print(format_pinout_banner())
    targets = [(name, p) for name, p in (("ESP32_A", port_a), ("ESP32_B", port_b)) if p and p != NONE_PORT]
    if not targets:
        print("[ERROR] No ESP32 serial ports detected.")
        return 2

    def on_line(slot: str, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        print(f"[{ts}][{slot}] {text}")

    def on_status(slot: str, status: str) -> None:
        print(f"[STATUS][{slot}] {status}")

    sessions: List[Esp32PortSession] = []
    for name, dev in targets:
        s = Esp32PortSession(name, on_line, on_status)
        if s.connect(dev, baud):
            sessions.append(s)

    if not sessions:
        return 1

    try:
        time.sleep(0.3)
        for s in sessions:
            s.send_command("D")
            s.send_command("CHECK")
        time.sleep(0.8)

        for s in sessions:
            if s.health.lora_state == "PASS":
                s.send_command("B")

        if send_msg:
            sessions[0].send_lora_message(send_msg)
            time.sleep(0.9)

        if len(sessions) >= 2:
            print("\n--- Testing Over-The-Air 433.92 MHz LoRa Ping-Pong (End A -> End B) ---")
            sessions[0].send_command("P")
            time.sleep(1.3)

        print("\n================ VERIFICATION SUMMARY ================")
        all_spi_ok = True
        for s in sessions:
            h = s.health
            print(
                f"  {s.slot_name} ({s.port}): LoRa={h.lora_state} VER={h.last_ver_hex} OP={h.last_op_hex} | "
                f"RF={'PASS' if h.rf_verified else 'IDLE'} | {h.note}"
            )
            if h.lora_state != "PASS":
                all_spi_ok = False

        if len(sessions) == 1:
            print("  SINGLE-NODE MODE: 1 LoRa board tested cleanly.")
            return 0 if all_spi_ok else 1

        rf_both = all(s.health.rf_verified for s in sessions)
        print(f"  DUAL END-TO-END RF LINK: {'CONFIRMED' if rf_both else 'NOT CONFIRMED'}")
        return 0 if (all_spi_ok and rf_both) else 1
    finally:
        for s in sessions:
            s.disconnect()


def run_cli_monitor(port_a: Optional[str], port_b: Optional[str], baud: int) -> int:
    print(format_pinout_banner())

    def on_line(slot: str, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        print(f"[{ts}][{slot}] {text}")

    def on_status(slot: str, status: str) -> None:
        print(f"[SYS][{slot}] {status}")

    sa = Esp32PortSession("A", on_line, on_status)
    sb = Esp32PortSession("B", on_line, on_status)
    if port_a and port_a != NONE_PORT:
        sa.connect(port_a, baud)
    if port_b and port_b != NONE_PORT:
        sb.connect(port_b, baud)
    print(
        "Dual/Single CLI Monitor. Commands: 'verify' | 'blink' | 'rf' | 'msg <text>' | '@a <cmd>' | '@b <cmd>' | 'pins' | 'quit'"
    )
    try:
        while True:
            raw = input("").strip()
            low = raw.lower()
            if low in ("quit", "exit", "q"):
                break
            elif low == "pins":
                print(format_pinout_banner())
            elif low == "verify":
                for s in (sa, sb):
                    if s.health.connected_serial:
                        s.send_command("D"); s.send_command("CHECK")
            elif low == "blink":
                for s in (sa, sb):
                    if s.health.connected_serial:
                        s.send_command("B")
            elif low == "rf":
                target = sa if sa.health.connected_serial else sb
                target.send_command("P")
            elif low.startswith("msg "):
                target = sa if sa.health.connected_serial else sb
                target.send_lora_message(raw[4:])
            elif raw.startswith("@a "):
                sa.send_command(raw[3:])
            elif raw.startswith("@b "):
                sb.send_command(raw[3:])
            elif raw:
                for s in (sa, sb):
                    if s.health.connected_serial:
                        s.send_command(raw)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        sa.disconnect()
        sb.disconnect()
    return 0


class DualEsp32MonitorApp:
    """Dark-themed Tkinter GUI supporting 1-board OR 2-board ESP32 LoRa workflow."""

    def __init__(self, initial_a: Optional[str], initial_b: Optional[str], baud: int) -> None:
        import tkinter as tk
        from tkinter import scrolledtext, ttk

        self.tk = tk
        self.ttk = ttk
        self.scrolledtext = scrolledtext
        self.root = tk.Tk()
        self.root.title("ISDC-2027 Single/Dual ESP32 Serial Monitor, Flasher & LoRa Messenger")
        self.root.geometry("1460x900")
        self.root.configure(bg="#0f172a")

        self.events: "queue.Queue[Tuple[str, str, str]]" = queue.Queue()
        self.autoscroll = tk.BooleanVar(value=True)
        self.show_all_ports = tk.BooleanVar(value=False)
        self.baud_var = tk.StringVar(value=str(baud))

        self.role_a_var = tk.StringVar(value=ROLE_TESTER)
        self.role_b_var = tk.StringVar(value=ROLE_TESTER)
        self.mode_a_var = tk.StringVar(value="Auto")
        self.mode_b_var = tk.StringVar(value="Auto")
        self.port_a_var = tk.StringVar(value=initial_a or NONE_PORT)
        self.port_b_var = tk.StringVar(value=initial_b or NONE_PORT)

        self.status_a_var = tk.StringVar(value="Disconnected")
        self.status_b_var = tk.StringVar(value="Disconnected")
        self.summary_var = tk.StringVar(value="Ready: Works with 1 or 2 ESP32/LoRa boards")
        self.metrics_var = tk.StringVar(value="Link Mode: Waiting | RSSI: - dBm | SNR: - dB | RTT: - ms")

        self.sa = Esp32PortSession("A", self._enqueue_line, self._enqueue_status)
        self.sb = Esp32PortSession("B", self._enqueue_line, self._enqueue_status)

        self._build_ui()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(40, self._drain_events)

    def _enqueue_line(self, slot: str, text: str) -> None:
        self.events.put(("line", slot, text))

    def _enqueue_status(self, slot: str, text: str) -> None:
        self.events.put(("status", slot, text))

    def _build_ui(self) -> None:
        tk = self.tk
        ttk = self.ttk

        # Toolbar Row 1: Quick Auto Connect / Flash / Verify / Blink / Stress
        bar = tk.Frame(self.root, bg="#172554", padx=10, pady=7)
        bar.pack(fill="x")

        tk.Label(bar, text="Baud:", bg="#172554", fg="#e2e8f0", font=("Consolas", 9, "bold")).pack(side="left")
        ttk.Combobox(bar, textvariable=self.baud_var, values=("115200", "57600", "921600"), width=7, font=("Consolas", 9)).pack(side="left", padx=(2, 8))

        btns = [
            ("Scan Devices", self.refresh_ports, "#334155"),
            ("Auto Connect", self.auto_connect, "#16a34a"),
            ("Disconnect All", self.disconnect_both, "#dc2626"),
            ("Verify Connected", self.verify_connected, "#2563eb"),
            ("Blink Blue 5x (2s)", self.blink_connected, "#0284c7"),
            ("RF Ping-Pong", self.rf_ping_test, "#7c3aed"),
            ("RF 5x Burst", self.rf_burst_async, "#6d28d9"),
            ("Flash Selected Roles", self.flash_selected_async, "#d97706"),
            ("Auto Flash + Connect", self.auto_flash_and_connect_async, "#b45309"),
            ("Save Log", self.save_logs, "#475569"),
        ]
        for label, fn, color in btns:
            tk.Button(
                bar, text=label, command=fn, bg=color, fg="white",
                activebackground="#475569", relief="flat", padx=8, pady=4,
                font=("Segoe UI", 9, "bold"),
            ).pack(side="left", padx=2)

        tk.Checkbutton(
            bar, text="All OS Ports", variable=self.show_all_ports, command=self.refresh_ports,
            bg="#172554", fg="#cbd5e1", selectcolor="#0f172a", font=("Segoe UI", 8, "bold"),
        ).pack(side="right", padx=4)

        # Live Link Status Strip
        mbar = tk.Frame(self.root, bg="#0b1120", padx=10, pady=4)
        mbar.pack(fill="x")
        self.summary_lbl = tk.Label(mbar, textvariable=self.summary_var, bg="#0b1120", fg="#fde047", font=("Consolas", 9, "bold"))
        self.summary_lbl.pack(side="left")
        tk.Label(mbar, textvariable=self.metrics_var, bg="#0b1120", fg="#38bdf8", font=("Consolas", 9, "bold")).pack(side="right")

        # Pinout strip
        pin_text = (
            "PINOUT | VCC=3.3V (NO 5V) GND=GND | SCK=18 MISO=19 MOSI=23 CS=5 RST=14 DIO0=26 | "
            "BlueLED=GPIO2 (5x @ 2s) | Sw=GPIO27->GND | Pixhawk TX2=17 RX2=16"
        )
        tk.Label(self.root, text=pin_text, bg="#020617", fg="#94a3b8", font=("Consolas", 8), pady=3).pack(fill="x")

        # Main Dual Panes (each independently operable!)
        panes = tk.PanedWindow(self.root, orient="horizontal", bg="#0f172a", sashwidth=6)
        panes.pack(fill="both", expand=True, padx=8, pady=4)

        self.pane_a = self._build_monitor_pane(
            panes, "ESP32 SLOT A (Primary / Single-Node)", "A", "#1e3a8a",
            self.role_a_var, self.mode_a_var, self.port_a_var, self.status_a_var,
        )
        self.pane_b = self._build_monitor_pane(
            panes, "ESP32 SLOT B (Optional 2nd End)", "B", "#14532d",
            self.role_b_var, self.mode_b_var, self.port_b_var, self.status_b_var,
        )

        # Broadcast Serial Bar
        bot = tk.Frame(self.root, bg="#1e293b", padx=10, pady=6)
        bot.pack(fill="x")
        tk.Label(bot, text="Serial Cmd -> Connected:", bg="#1e293b", fg="#f8fafc", font=("Consolas", 9, "bold")).pack(side="left")
        self.both_in = tk.Entry(bot, bg="#0f172a", fg="#f8fafc", insertbackground="white", font=("Consolas", 10))
        self.both_in.pack(side="left", fill="x", expand=True, padx=8)
        self.both_in.bind("<Return>", lambda _e: self._send_connected())
        tk.Button(bot, text="Send Serial Cmd", command=self._send_connected, bg="#2563eb", fg="white", relief="flat", padx=9).pack(side="left", padx=2)
        tk.Button(bot, text="Clear Monitors", command=self._clear_both, bg="#475569", fg="white", relief="flat", padx=9).pack(side="left", padx=2)
        tk.Checkbutton(bot, text="Autoscroll", variable=self.autoscroll, bg="#1e293b", fg="#e2e8f0", selectcolor="#0f172a").pack(side="right", padx=6)

    def _build_monitor_pane(
        self, parent, title: str, slot: str, hdr_bg: str,
        role_var, mode_var, port_var, status_var,
    ) -> dict:
        tk = self.tk
        ttk = self.ttk
        frame = tk.Frame(parent, bg="#020617", bd=1, relief="solid")
        parent.add(frame, stretch="always")

        hdr = tk.Frame(frame, bg=hdr_bg, padx=8, pady=5)
        hdr.pack(fill="x")
        tk.Label(hdr, text=title, bg=hdr_bg, fg="white", font=("Segoe UI", 10, "bold")).pack(side="left")
        badge = tk.Label(hdr, text="LoRa: UNKNOWN", bg="#334155", fg="#e2e8f0", padx=8, pady=2, font=("Consolas", 9, "bold"))
        badge.pack(side="right", padx=3)
        tk.Label(hdr, textvariable=status_var, bg=hdr_bg, fg="#cbd5e1", font=("Consolas", 9)).pack(side="right", padx=6)

        # Role + Auto/Manual Port Selection Row
        sel = tk.Frame(frame, bg="#0f172a", padx=6, pady=5)
        sel.pack(fill="x")
        tk.Label(sel, text="Use As:", bg="#0f172a", fg="#cbd5e1", font=("Consolas", 8, "bold")).pack(side="left")
        role_box = ttk.Combobox(
            sel, textvariable=role_var,
            values=(ROLE_TESTER, ROLE_SPOTTER_TX, ROLE_DRONE_RX),
            state="readonly", width=26, font=("Consolas", 8),
        )
        role_box.pack(side="left", padx=4)
        role_box.bind("<<ComboboxSelected>>", lambda _e, s=slot: self._on_role_or_mode_change(s))

        for m_label in ("Auto", "Manual"):
            tk.Radiobutton(
                sel, text=m_label, variable=mode_var, value=m_label,
                command=lambda s=slot: self._on_role_or_mode_change(s),
                bg="#0f172a", fg="#e2e8f0", selectcolor="#1e293b", font=("Consolas", 8),
            ).pack(side="left", padx=2)

        port_box = ttk.Combobox(sel, textvariable=port_var, width=26, font=("Consolas", 8), postcommand=self._refresh_dropdown_lists)
        port_box.pack(side="left", padx=4)
        port_box.bind("<<ComboboxSelected>>", lambda _e, m=mode_var: m.set("Manual"))

        tk.Button(sel, text="Connect", command=lambda s=slot: self.connect_slot(s), bg="#15803d", fg="white", relief="flat", padx=6, pady=1, font=("Consolas", 8, "bold")).pack(side="left", padx=2)
        tk.Button(sel, text="Disc", command=lambda s=slot: self._session(s).disconnect(), bg="#991b1b", fg="white", relief="flat", padx=5, pady=1, font=("Consolas", 8, "bold")).pack(side="left", padx=1)
        tk.Button(sel, text="Flash", command=lambda s=slot: self.flash_slot_async(s), bg="#d97706", fg="white", relief="flat", padx=6, pady=1, font=("Consolas", 8, "bold")).pack(side="right", padx=2)

        # Quick device commands row
        qbar = tk.Frame(frame, bg="#020617", padx=6, pady=3)
        qbar.pack(fill="x")
        for label, cmd in [("CHECK", "CHECK"), ("BLINK 5x", "B"), ("DIAG", "D"), ("PING", "P"), ("LAND", "L"), ("PINS", "PINS")]:
            tk.Button(
                qbar, text=label, command=lambda s=slot, c=cmd: self._session(s).send_command(c),
                bg="#1e293b", fg="#e2e8f0", relief="flat", padx=6, pady=2, font=("Consolas", 8, "bold"),
            ).pack(side="left", padx=2)
        tk.Button(
            qbar, text="RTS Reset", command=lambda s=slot: self._session(s).reset_board(),
            bg="#7f1d1d", fg="white", relief="flat", padx=6, pady=2, font=("Consolas", 8, "bold"),
        ).pack(side="right", padx=2)

        # Over-the-Air LoRa Chat / Message Row (send text message to other LoRa end!)
        chat_row = tk.Frame(frame, bg="#172554", padx=6, pady=4)
        chat_row.pack(fill="x")
        tk.Label(chat_row, text="LoRa Msg -> Peer:", bg="#172554", fg="#93c5fd", font=("Consolas", 8, "bold")).pack(side="left")
        msg_entry = tk.Entry(chat_row, bg="#0f172a", fg="#f8fafc", insertbackground="white", font=("Consolas", 9))
        msg_entry.pack(side="left", fill="x", expand=True, padx=6)
        msg_entry.bind("<Return>", lambda _e, s=slot, en=msg_entry: self._send_lora_msg_entry(s, en))
        tk.Button(
            chat_row, text="Send Over LoRa",
            command=lambda s=slot, en=msg_entry: self._send_lora_msg_entry(s, en),
            bg="#0284c7", fg="white", relief="flat", padx=8, pady=1, font=("Consolas", 8, "bold"),
        ).pack(side="right")

        # Console Output
        txt = self.scrolledtext.ScrolledText(
            frame, bg="#020617", fg="#e2e8f0", insertbackground="white",
            font=("Consolas", 9), wrap="word", state="disabled",
        )
        txt.pack(fill="both", expand=True, padx=4, pady=4)
        txt.tag_configure("ok", foreground="#4ade80")
        txt.tag_configure("err", foreground="#f87171")
        txt.tag_configure("rf", foreground="#38bdf8")
        txt.tag_configure("chat", foreground="#facc15")
        txt.tag_configure("led", foreground="#60a5fa")
        txt.tag_configure("norm", foreground="#cbd5e1")

        # Raw Serial Input Row
        inp_row = tk.Frame(frame, bg="#0f172a", padx=6, pady=4)
        inp_row.pack(fill="x")
        serial_entry = tk.Entry(inp_row, bg="#1e293b", fg="white", insertbackground="white", font=("Consolas", 9))
        serial_entry.pack(side="left", fill="x", expand=True, padx=(0, 6))
        serial_entry.bind("<Return>", lambda _e, s=slot, en=serial_entry: self._submit_serial_entry(s, en))
        tk.Button(
            inp_row, text=f"Serial Send {slot}",
            command=lambda s=slot, en=serial_entry: self._submit_serial_entry(s, en),
            bg="#334155", fg="white", relief="flat", padx=8,
        ).pack(side="right")

        return {"txt": txt, "badge": badge, "port_box": port_box, "msg_entry": msg_entry}

    def _session(self, slot: str) -> Esp32PortSession:
        return self.sa if slot == "A" else self.sb

    def _on_role_or_mode_change(self, slot: str) -> None:
        self.refresh_ports()

    def _send_lora_msg_entry(self, slot: str, entry) -> None:
        txt = entry.get().strip()
        if txt:
            self._session(slot).send_lora_message(txt)
            entry.delete(0, "end")

    def _submit_serial_entry(self, slot: str, entry) -> None:
        val = entry.get().strip()
        if val:
            self._session(slot).send_command(val)
            entry.delete(0, "end")

    def _send_connected(self) -> None:
        val = self.both_in.get().strip()
        if not val:
            return
        sent_any = False
        for s in (self.sa, self.sb):
            if s.health.connected_serial:
                s.send_command(val)
                sent_any = True
        if not sent_any:
            self.summary_var.set("Connect at least 1 ESP32 first.")
        else:
            self.both_in.delete(0, "end")

    def _clear_both(self) -> None:
        for pane in (self.pane_a, self.pane_b):
            t = pane["txt"]
            t.configure(state="normal")
            t.delete("1.0", "end")
            t.configure(state="disabled")

    def _refresh_dropdown_lists(self) -> List[PortDescriptor]:
        ports = discover_esp32_ports(include_all_ports=bool(self.show_all_ports.get()))
        choices = [p.label for p in ports] + [NONE_PORT]
        self.pane_a["port_box"]["values"] = choices
        self.pane_b["port_box"]["values"] = choices
        return ports

    def refresh_ports(self) -> None:
        ports = self._refresh_dropdown_lists()
        by_dev = {p.device: p.label for p in ports}

        exclude_for_b = None
        if self.mode_a_var.get() == "Auto":
            sel_a = select_port_for_role(ports, self.role_a_var.get(), exclude_port=None, slot_index=0)
            self.port_a_var.set(by_dev[sel_a] if sel_a and sel_a in by_dev else NONE_PORT)
            exclude_for_b = sel_a
        else:
            cur_a = extract_device_name(self.port_a_var.get())
            if cur_a != NONE_PORT and cur_a in by_dev:
                self.port_a_var.set(by_dev[cur_a])
                exclude_for_b = cur_a
            elif cur_a == NONE_PORT:
                self.port_a_var.set(NONE_PORT)

        if self.mode_b_var.get() == "Auto":
            sel_b = select_port_for_role(ports, self.role_b_var.get(), exclude_port=exclude_for_b, slot_index=0)
            self.port_b_var.set(by_dev[sel_b] if sel_b and sel_b in by_dev else NONE_PORT)
        else:
            cur_b = extract_device_name(self.port_b_var.get())
            if cur_b != NONE_PORT and cur_b in by_dev:
                self.port_b_var.set(by_dev[cur_b])
            elif cur_b == NONE_PORT:
                self.port_b_var.set(NONE_PORT)

        if not ports:
            self.summary_var.set("0 live serial devices found — plug in ESP32 and click Scan Devices")
        elif len(ports) == 1:
            self.summary_var.set(f"Single Live Device: {ports[0].label}")
        else:
            self.summary_var.set(f"Detected {len(ports)} Devices: " + " || ".join(p.label for p in ports[:2]))

    def _get_baud(self) -> int:
        try:
            return int(self.baud_var.get().strip())
        except ValueError:
            return 115200

    def connect_slot(self, slot: str) -> bool:
        baud = self._get_baud()
        if slot == "A":
            return self.sa.connect(extract_device_name(self.port_a_var.get()), baud)
        return self.sb.connect(extract_device_name(self.port_b_var.get()), baud)

    def auto_connect(self) -> None:
        self.refresh_ports()
        baud = self._get_baud()
        pa = extract_device_name(self.port_a_var.get())
        pb = extract_device_name(self.port_b_var.get())
        if pa and pa != NONE_PORT:
            self.sa.connect(pa, baud)
        if pb and pb != NONE_PORT and pb != pa:
            self.sb.connect(pb, baud)
        self.root.after(250, self._refresh_badges)

    def disconnect_both(self) -> None:
        self.sa.disconnect()
        self.sb.disconnect()
        self._refresh_badges()

    def _connected_sessions(self) -> List[Esp32PortSession]:
        return [s for s in (self.sa, self.sb) if s.health.connected_serial]

    def verify_connected(self) -> None:
        conns = self._connected_sessions()
        if not conns:
            self.auto_connect()
            conns = self._connected_sessions()
        for s in conns:
            s.health.lora_state = "UNKNOWN"
            s.send_command("D")
            s.send_command("CHECK")
        self.root.after(700, self._refresh_badges)

    def blink_connected(self) -> None:
        for s in self._connected_sessions():
            s.send_command("B")

    def rf_ping_test(self) -> None:
        conns = self._connected_sessions()
        if not conns:
            self.summary_var.set("Connect 1 or 2 boards first.")
            return
        for s in conns:
            s.health.rf_verified = False
        conns[0].send_command("P")
        self.root.after(1000, self._refresh_badges)

    def rf_burst_async(self) -> None:
        conns = self._connected_sessions()
        if not conns:
            self.summary_var.set("Connect 1 or 2 boards first.")
            return
        sender = conns[0]

        def worker() -> None:
            for i in range(1, 6):
                if not sender.health.connected_serial:
                    break
                self._enqueue_line(sender.slot_name, f"[BURST {i}/5] Sending RF PING...")
                sender.send_command("P")
                time.sleep(1.0)

        threading.Thread(target=worker, daemon=True).start()

    def flash_slot_async(self, slot: str) -> None:
        port = extract_device_name((self.port_a_var if slot == "A" else self.port_b_var).get())
        role = (self.role_a_var if slot == "A" else self.role_b_var).get()
        if not port or port == NONE_PORT:
            self.summary_var.set(f"Slot {slot}: select a port first.")
            return
        self._session(slot).disconnect()

        def worker() -> None:
            ok = flash_role_targets([(port, role)], lambda m: self._enqueue_line(slot, m))
            self._enqueue_status("SYS", f"Flash Slot {slot} {'OK' if ok else 'Failed'}")

        threading.Thread(target=worker, daemon=True).start()

    def flash_selected_async(self, auto_reconnect: bool = False) -> None:
        targets: List[Tuple[str, str, str]] = []
        pa = extract_device_name(self.port_a_var.get())
        pb = extract_device_name(self.port_b_var.get())
        if pa and pa != NONE_PORT:
            targets.append(("A", pa, self.role_a_var.get()))
        if pb and pb != NONE_PORT and pb != pa:
            targets.append(("B", pb, self.role_b_var.get()))
        if not targets:
            self.refresh_ports()
            pa = extract_device_name(self.port_a_var.get())
            pb = extract_device_name(self.port_b_var.get())
            if pa and pa != NONE_PORT:
                targets.append(("A", pa, self.role_a_var.get()))
            if pb and pb != NONE_PORT and pb != pa:
                targets.append(("B", pb, self.role_b_var.get()))
        if not targets:
            self.summary_var.set("No connected ESP32 ports to flash.")
            return

        self.disconnect_both()

        def worker() -> None:
            def log_all(msg: str) -> None:
                for slot_id, _, _ in targets:
                    self._enqueue_line(slot_id, msg)

            ok = flash_role_targets([(p, r) for _, p, r in targets], log_all)
            if ok and auto_reconnect:
                time.sleep(0.4)
                self._enqueue_status("AUTO_RECONNECT", "1")
            else:
                self._enqueue_status("SYS", "Flash Complete — Click Auto Connect" if ok else "Flash Failed")

        threading.Thread(target=worker, daemon=True).start()

    def auto_flash_and_connect_async(self) -> None:
        self.refresh_ports()
        self.flash_selected_async(auto_reconnect=True)

    def save_logs(self) -> None:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = LOG_DIR / f"esp32_monitor_{ts}.log"
        lines = [
            format_pinout_banner(),
            f"\n--- SLOT A ({self.sa.port}, Role={self.role_a_var.get()}) ---",
            *self.sa.health.history,
            f"\n--- SLOT B ({self.sb.port}, Role={self.role_b_var.get()}) ---",
            *self.sb.health.history,
        ]
        out.write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.summary_var.set(f"Saved log -> {out.name}")

    def _refresh_badges(self) -> None:
        conns = self._connected_sessions()
        for s, pane in ((self.sa, self.pane_a), (self.sb, self.pane_b)):
            badge = pane["badge"]
            if not s.health.connected_serial:
                badge.configure(text="DISCONNECTED", bg="#1e293b", fg="#94a3b8")
                continue
            st = s.health.lora_state
            rf = " | RF OK" if s.health.rf_verified else ""
            if st == "PASS":
                badge.configure(text=f"LoRa: PASS{rf}", bg="#16a34a", fg="white")
            elif st == "FAIL":
                badge.configure(text="LoRa: FAIL", bg="#dc2626", fg="white")
            else:
                badge.configure(text="LoRa: CHECK...", bg="#334155", fg="#e2e8f0")

        # Metrics bar update
        rssi_vals = [s.health.last_rssi for s in conns if s.health.last_rssi is not None]
        snr_vals = [s.health.last_snr for s in conns if s.health.last_snr is not None]
        rtt_vals = [s.health.last_rtt_ms for s in conns if s.health.last_rtt_ms is not None]
        mode_lbl = "Idle" if not conns else ("Single-Node (1 LoRa)" if len(conns) == 1 else "Dual-Node (2 LoRas)")
        rssi_s = f"{rssi_vals[-1]} dBm" if rssi_vals else "- dBm"
        snr_s = f"{snr_vals[-1]:.2f} dB" if snr_vals else "- dB"
        rtt_s = f"{rtt_vals[-1]} ms" if rtt_vals else "- ms"
        self.metrics_var.set(f"Mode: {mode_lbl} | RSSI: {rssi_s} | SNR: {snr_s} | RTT: {rtt_s}")

        if len(conns) == 1:
            s0 = conns[0]
            if s0.health.lora_state == "PASS":
                self.summary_var.set(f"SINGLE LORA VERIFIED on {s0.port} (send msgs or attach 2nd board)")
                self.summary_lbl.configure(fg="#4ade80")
            else:
                self.summary_var.set(f"Single Node {s0.port}: {s0.health.note}")
                self.summary_lbl.configure(fg="#fde047")
        elif len(conns) == 2:
            both_spi = all(s.health.lora_state == "PASS" for s in conns)
            both_rf = all(s.health.rf_verified for s in conns)
            if both_spi and both_rf:
                self.summary_var.set("BOTH LoRa MODULES + END-TO-END RF LINK VERIFIED")
                self.summary_lbl.configure(fg="#4ade80")
            elif both_spi:
                self.summary_var.set("BOTH LoRa SPI VERIFIED — Click 'RF Ping-Pong' or Send Over LoRa")
                self.summary_lbl.configure(fg="#38bdf8")
            else:
                self.summary_var.set(f"A: {self.sa.health.note} | B: {self.sb.health.note}")
                self.summary_lbl.configure(fg="#fde047")

    def _drain_events(self) -> None:
        dirty = False
        while True:
            try:
                kind, slot, text = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                widget = (self.pane_a if slot == "A" else self.pane_b)["txt"]
                ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                tag = classify_line_tag(text)
                widget.configure(state="normal")
                widget.insert("end", f"[{ts}] {text}\n", tag)
                if self.autoscroll.get():
                    widget.see("end")
                widget.configure(state="disabled")
                dirty = True
            elif kind == "status":
                if slot == "AUTO_RECONNECT":
                    self.auto_connect()
                elif slot == "A":
                    self.status_a_var.set(text)
                elif slot == "B":
                    self.status_b_var.set(text)
                else:
                    self.summary_var.set(text)
                dirty = True
        if dirty:
            self._refresh_badges()
        self.root.after(45, self._drain_events)

    def _on_close(self) -> None:
        self.disconnect_both()
        self.root.destroy()

    def run(self) -> int:
        self.root.mainloop()
        return 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ISDC-2027 Single/Dual ESP32 Serial Monitor & LoRa Tester")
    p.add_argument("--port-a", help="Serial port for ESP32 Slot A")
    p.add_argument("--port-b", help="Serial port for ESP32 Slot B (optional for single-node)")
    p.add_argument("--role-a", default=ROLE_TESTER, choices=list(ROLE_SKETCHES.keys()))
    p.add_argument("--role-b", default=ROLE_TESTER, choices=list(ROLE_SKETCHES.keys()))
    p.add_argument("--baud", type=int, default=115200, help="UART baud rate (default 115200)")
    p.add_argument("--cli", action="store_true", help="Run interactive terminal monitor")
    p.add_argument("--verify", action="store_true", help="Run 1-or-2 board LoRa SPI + blink + RF check")
    p.add_argument("--send", help="Send a custom LoRa text message during --verify")
    p.add_argument("--flash", action="store_true", help="Compile & upload firmware for detected ESP32(s)")
    p.add_argument("--scan", action="store_true", help="List all currently detected serial devices and exit")
    p.add_argument("--all-ports", action="store_true", help="Include all OS serial nodes without hardware ID filtering")
    p.add_argument("--pins", action="store_true", help="Print exact ESP32 <-> SX1278 GPIO pinout and exit")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.pins:
        print(format_pinout_banner())
        return 0

    ports = discover_esp32_ports(include_all_ports=args.all_ports)
    if args.scan:
        if not ports:
            print("No live serial devices detected.")
        else:
            for p in ports:
                print(f"  {p.label}")
        return 0

    port_a = extract_device_name(args.port_a) if args.port_a else select_port_for_role(ports, args.role_a, exclude_port=None, slot_index=0)
    port_b = extract_device_name(args.port_b) if args.port_b else select_port_for_role(ports, args.role_b, exclude_port=port_a, slot_index=0)

    if args.flash:
        targets = []
        if port_a:
            targets.append((port_a, args.role_a))
        if port_b and port_b != port_a:
            targets.append((port_b, args.role_b))
        if not targets:
            print("[FLASH ERR] No ESP32 serial devices connected.")
            return 2
        return 0 if flash_role_targets(targets, print) else 1

    if args.verify:
        return run_headless_verify(port_a, port_b, args.baud, send_msg=args.send)
    if args.cli:
        return run_cli_monitor(port_a, port_b, args.baud)

    try:
        app = DualEsp32MonitorApp(port_a, port_b, args.baud)
    except Exception as exc:
        print(f"[INFO] Tkinter GUI unavailable ({exc}); falling back to CLI monitor.")
        return run_cli_monitor(port_a, port_b, args.baud)
    return app.run()


if __name__ == "__main__":
    raise SystemExit(main())
