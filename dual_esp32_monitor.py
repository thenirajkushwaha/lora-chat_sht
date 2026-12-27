#!/usr/bin/env python3
"""
ISDC-2027 LoRa Wireless Chat Messenger & Dual/Single ESP32 Hardware Studio
==========================================================================
Literal bidirectional 433.92 MHz LoRa Chat application + universal ESP32 flasher.
Operates cleanly with ONE ESP32/LoRa connected (Node-to-Remote) OR TWO on one PC.
Cross-platform across Windows 11 (COM*) and Linux (/dev/ttyUSB*, /dev/ttyACM*).

Key Features:
  - True Chat Conversation UI with Sent/Received timestamps & live Delivery ACKs
    (Sending -> Delivered RSSI/SNR/RTT, zero command collision on typed messages)
  - Universal Flashing via bundled merged binary + `esptool` (works on any Win11
    or Linux computer with Python even WITHOUT Arduino IDE or arduino-cli!)
  - Live OS Hardware Port Scanning (zero pre-baked ports) + Auto/Manual selection
    per slot based on selected Module Role
  - 4-Stage SX1278 LoRa verification & 5x Blue LED Blink (GPIO 2 @ 2.0s period)
  - Collapsible Hardware Log drawer for raw serial / register diagnostics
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
FIRMWARE_DIR = PROJECT_ROOT / "esp32_lora_tester" / "firmware"
BUNDLED_MERGED_BIN = FIRMWARE_DIR / "lora_hardware_tester.ino.merged.bin"
TESTER_SKETCH_DIR = PROJECT_ROOT / "esp32_lora_tester" / "lora_hardware_tester"
SPOTTER_SKETCH_DIR = (
    PROJECT_ROOT / "archive" / "esp32_offloaded_v1" / "esp32" / "lora_kill_switch" / "kill_tx_spotter"
)
DRONE_RX_SKETCH_DIR = (
    PROJECT_ROOT / "archive" / "esp32_offloaded_v1" / "esp32" / "lora_kill_switch" / "kill_rx_drone"
)
LOG_DIR = PROJECT_ROOT / "esp32_lora_tester" / "logs"

ROLE_MESSENGER = "LoRa Chat Messenger (Universal .bin)"
ROLE_SPOTTER_TX = "Spotter TX Flight (.ino)"
ROLE_DRONE_RX = "Drone RX Pixhawk LAND (.ino)"
NONE_PORT = "<None>"

ROLE_SKETCHES: Dict[str, Path] = {
    ROLE_MESSENGER: TESTER_SKETCH_DIR,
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
        desc = (self.description or self.manufacturer or "Serial Device").strip()
        desc_clean = re.sub(rf"\s*\({re.escape(self.device)}\)\s*$", "", desc, flags=re.IGNORECASE).strip()
        parts = [desc_clean or "Serial Device"]
        if self.vid_pid:
            parts.append(self.vid_pid)
        if self.busnum is not None:
            parts.append(f"USB Bus {self.busnum}")
        elif self.location:
            parts.append(f"Loc {self.location}")
        if self.serial_number:
            parts.append(f"SN:{self.serial_number[:10]}")
        return f"{self.device} | {' | '.join(parts)}"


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
    note: str = "Not checked"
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
    m = re.search(r"(\d+)$", desc.device)
    num = int(m.group(1)) if m else 999
    return (0 if desc.is_esp_uart else 1, f"{num:04d}_{desc.device}")


def extract_device_name(selection: str) -> str:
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
            is_real_os_port = (
                hwid.lower() not in ("", "n/a")
                or dev.upper().startswith("COM")
                or "/dev/ttyUSB" in dev
                or "/dev/ttyACM" in dev
                or "/dev/cu." in dev
            )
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

    by_id_dir = Path("/dev/serial/by-id")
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
    a = select_port_for_role(ports, ROLE_MESSENGER, exclude_port=None, slot_index=0)
    b = select_port_for_role(ports, ROLE_MESSENGER, exclude_port=a, slot_index=0)
    return a, b


def parse_chat_protocol_line(line: str) -> Optional[Tuple[str, tuple]]:
    """Parse structured @RX / @ACK / @NACK / @SENT / @HEALTH / @PONG protocol events."""
    if line.startswith("@RX|"):
        parts = line.split("|", 4)
        if len(parts) == 5:
            _, msg_id, rssi_s, snr_s, body = parts
            return ("chat_rx", (msg_id, rssi_s, snr_s, body))
    elif line.startswith("@ACK|"):
        parts = line.split("|", 4)
        if len(parts) == 5:
            _, msg_id, rtt_s, rssi_s, snr_s = parts
            return ("chat_ack", (msg_id, rtt_s, rssi_s, snr_s))
    elif line.startswith("@SENT|"):
        parts = line.split("|", 2)
        if len(parts) == 3:
            return ("chat_sent", (parts[1], parts[2]))
    elif line.startswith("@NACK|"):
        parts = line.split("|", 2)
        if len(parts) == 3:
            return ("chat_nack", (parts[1], parts[2]))
    elif line.startswith("@HEALTH|"):
        parts = line.split("|", 2)
        if len(parts) >= 2:
            return ("health", (parts[1], parts[2] if len(parts) > 2 else ""))
    elif line.startswith("@PONG|"):
        parts = line.split("|", 3)
        if len(parts) == 4:
            return ("pong", (parts[1], parts[2], parts[3]))
    return None


def update_health_from_line(health: BoardHealth, line: str) -> None:
    health.history.append(line)
    if len(health.history) > 500:
        del health.history[:-500]

    parsed = parse_chat_protocol_line(line)
    if parsed:
        kind, data = parsed
        if kind == "health":
            state, reason = data
            health.lora_state = "PASS" if state == "OK" else "FAIL"
            health.note = reason or state
            return
        if kind == "chat_ack":
            _, rtt_s, rssi_s, snr_s = data
            health.rf_verified = True
            try:
                health.last_rtt_ms = int(rtt_s)
                health.last_rssi = int(rssi_s)
                health.last_snr = float(snr_s)
            except ValueError:
                pass
            return
        if kind == "chat_rx":
            _, rssi_s, snr_s, _ = data
            health.rf_verified = True
            try:
                health.last_rssi = int(rssi_s)
                health.last_snr = float(snr_s)
            except ValueError:
                pass
            return
        if kind == "pong":
            rtt_s, rssi_s, snr_s = data
            health.rf_verified = True
            try:
                health.last_rtt_ms = int(rtt_s)
                health.last_rssi = int(rssi_s)
                health.last_snr = float(snr_s)
            except ValueError:
                pass
            return

    m_diag = _DIAG_RE.search(line)
    if m_diag:
        ver, op = m_diag.group(1).upper(), m_diag.group(2).upper()
        health.last_ver_hex = f"0x{ver}"
        health.last_op_hex = f"0x{op}"
        if ver == "12" and op in ("89", "8D", "8B", "88"):
            health.lora_state = "PASS"
            health.note = f"SX1278 OK (VER=0x{ver} OP=0x{op})"
        elif ver == "0":
            health.lora_state = "FAIL"
            health.note = "VER=0x0 (unwired or 3.3V brownout)"

    if "[PASS]" in line or "SX1278 Ready: YES" in line or "Radio=RX_LISTENING" in line:
        health.lora_state = "PASS"
    elif "[FAIL]" in line or "SX1278 Ready: NO" in line:
        health.lora_state = "FAIL"
        health.note = line.strip()[:90]

    m_rf = _RF_METRICS_RE.search(line)
    if m_rf:
        health.rf_verified = True
        health.last_rssi = int(m_rf.group(1))
        health.last_snr = float(m_rf.group(2))


def classify_line_tag(line: str) -> str:
    if any(k in line for k in ("@HEALTH|FAIL", "@NACK|", "[FAIL]", "[ERR]", "[WARN]", "[FLASH ERR", "TIMEOUT")):
        return "err"
    if any(k in line for k in ("@HEALTH|OK", "@ACK|", "@PONG|", "[PASS]", "[FLASH PASS]")):
        return "ok"
    if line.startswith("@RX|") or line.startswith("@SENT|") or "[CHAT " in line:
        return "chat"
    if "[LED]" in line:
        return "led"
    return "norm"


class Esp32PortSession:
    """Thread-safe pyserial bridge for one ESP32 board."""

    def __init__(
        self,
        slot_name: str,
        on_event: Callable[[str, str], None],
        on_status: Callable[[str, str], None],
    ) -> None:
        self.slot_name = slot_name
        self.on_event = on_event
        self.on_status = on_status
        self.port: str = ""
        self.baud: int = 115200
        self.ser: Optional["serial.Serial"] = None
        self.health = BoardHealth()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._write_lock = threading.Lock()
        self._msg_counter = 0

    def connect(self, port: str, baud: int = 115200) -> bool:
        self.disconnect()
        if serial is None:
            self.on_status(self.slot_name, "pyserial missing (run setup)")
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
            self.on_event(self.slot_name, f"[HOST ERR] Cannot open {port}: {exc}")
            self.on_status(self.slot_name, f"ERR: {exc}")
            return False

        self.port = port
        self.baud = baud
        self.ser = ser
        self.health = BoardHealth(connected_serial=True, note=f"Connected {port}")
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self.on_status(self.slot_name, f"Connected {port}")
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
            except Exception as exc:
                self.on_event(self.slot_name, f"[HOST ERR] Reset failed: {exc}")

    def send_raw(self, line: str) -> bool:
        if self.ser is None or not self.ser.is_open:
            return False
        payload = (line.rstrip("\r\n") + "\n").encode("utf-8")
        with self._write_lock:
            try:
                self.ser.write(payload)
                self.ser.flush()
                return True
            except Exception as exc:
                self.on_event(self.slot_name, f"[HOST ERR] Write failed: {exc}")
                return False

    def send_chat(self, message: str) -> Optional[str]:
        """Transmit literal text message over LoRa with unique ID; returns msg_id or None."""
        clean = message.strip().replace("\r", " ").replace("\n", " ")
        if not clean:
            return None
        self._msg_counter += 1
        msg_id = f"{self.slot_name}{self._msg_counter}"
        ok = self.send_raw(f"@MSG {msg_id}|{clean}")
        return msg_id if ok else None

    def _reader_loop(self) -> None:
        buf = bytearray()
        while not self._stop.is_set() and self.ser is not None:
            try:
                chunk = self.ser.read(512)
            except Exception as exc:
                if not self._stop.is_set():
                    self.on_event(self.slot_name, f"[HOST ERR] Link lost: {exc}")
                    self.health.connected_serial = False
                    self.on_status(self.slot_name, "Disconnected")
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
                    self.on_event(self.slot_name, line)


def _flash_bundled_binary_esptool(port: str, log_cb: Callable[[str], None]) -> bool:
    """Universal Python esptool flasher — works on Windows 11 & Linux without Arduino IDE."""
    if not BUNDLED_MERGED_BIN.exists():
        return False
    esptool_base: Optional[List[str]] = None
    try:
        import esptool  # noqa: F401
        esptool_base = [sys.executable, "-m", "esptool"]
    except ImportError:
        pass
    if esptool_base is None:
        import glob, shutil
        cli_exe = shutil.which("esptool") or shutil.which("esptool.py")
        if cli_exe:
            esptool_base = [cli_exe]
        else:
            arduino_esptools = sorted(
                glob.glob(str(Path.home() / ".arduino15/packages/esp32/tools/esptool_py/*/esptool*"))
            )
            if arduino_esptools:
                esptool_base = [arduino_esptools[-1]]
    if esptool_base is None:
        return False

    log_cb(f"[FLASH] Writing universal LoRa Messenger firmware to {port} via esptool...")
    for baud_rate in ("460800", "115200"):
        for subcmd in ("write-flash", "write_flash"):
            cmd = [
                *esptool_base,
                "--chip", "esp32",
                "--port", port,
                "--baud", baud_rate,
                "--before", "default-reset",
                "--after", "hard-reset",
                subcmd, "-z",
                "0x0", str(BUNDLED_MERGED_BIN),
            ]
            proc = subprocess.run(cmd, capture_output=True, text=True)
            if proc.returncode == 0:
                log_cb(f"[FLASH PASS] Flashed LoRa Messenger cleanly to {port} (@ {baud_rate} baud)!")
                return True
    log_cb(f"[FLASH WARN] esptool failed on {port}: {proc.stderr or proc.stdout}")
    return False


def flash_role_targets(
    targets: List[Tuple[str, str]],
    log_cb: Callable[[str], None],
) -> bool:
    valid = [(extract_device_name(p), r) for p, r in targets if extract_device_name(p) != NONE_PORT]
    if not valid:
        log_cb("[FLASH ERR] No ESP32 port selected to flash.")
        return False

    compiled_sketches = set()
    all_ok = True
    for port, role in valid:
        # Universal zero-IDE path for Messenger firmware when bundled binary is present
        if role == ROLE_MESSENGER and BUNDLED_MERGED_BIN.exists():
            if _flash_bundled_binary_esptool(port, log_cb):
                continue

        sketch_dir = ROLE_SKETCHES.get(role, TESTER_SKETCH_DIR)
        if str(sketch_dir) not in compiled_sketches:
            log_cb(f"[FLASH] Compiling {sketch_dir.name} via arduino-cli ...")
            try:
                comp = subprocess.run(
                    ["arduino-cli", "compile", "--fqbn", "esp32:esp32:esp32", str(sketch_dir)],
                    capture_output=True,
                    text=True,
                )
            except FileNotFoundError:
                log_cb("[FLASH ERR] Neither bundled firmware nor 'arduino-cli' found.")
                return False
            if comp.returncode != 0:
                log_cb(f"[FLASH ERR] Compile failed:\n{comp.stdout}\n{comp.stderr}")
                all_ok = False
                continue
            compiled_sketches.add(str(sketch_dir))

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
    lines.append("  Device Scan     : Dynamically scans live OS USB/COM serial ports")
    return "\n".join(lines)


def run_headless_verify(
    port_a: Optional[str],
    port_b: Optional[str],
    baud: int,
    send_msg: Optional[str] = None,
) -> int:
    print(format_pinout_banner())
    targets = [(name, extract_device_name(p or "")) for name, p in (("A", port_a), ("B", port_b)) if p and extract_device_name(p) != NONE_PORT]
    if not targets:
        print("[ERROR] No live ESP32 serial ports detected.")
        return 2

    def on_event(slot: str, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        print(f"[{ts}][{slot}] {text}")

    def on_status(slot: str, status: str) -> None:
        print(f"[STATUS][{slot}] {status}")

    sessions: List[Esp32PortSession] = []
    for name, dev in targets:
        s = Esp32PortSession(name, on_event, on_status)
        if s.connect(dev, baud):
            sessions.append(s)

    if not sessions:
        return 1

    try:
        time.sleep(0.35)
        for s in sessions:
            s.send_raw("@CHECK")
        time.sleep(0.9)

        if send_msg:
            sessions[0].send_chat(send_msg)
            time.sleep(1.0)
        elif len(sessions) >= 2:
            print("\n--- Testing Over-The-Air LoRa Chat Delivery (Node A -> Node B) ---")
            sessions[0].send_chat("ISDC LoRa Chat Link Check")
            time.sleep(1.2)

        print("\n================ VERIFICATION SUMMARY ================")
        all_spi_ok = True
        for s in sessions:
            h = s.health
            print(f"  Node {s.slot_name} ({s.port}): LoRa={h.lora_state} | RF={'PASS' if h.rf_verified else 'IDLE'} | {h.note}")
            if h.lora_state != "PASS":
                all_spi_ok = False
        if len(sessions) == 1:
            return 0 if all_spi_ok else 1
        rf_both = all(s.health.rf_verified for s in sessions)
        print(f"  END-TO-END LORA CHAT: {'CONFIRMED' if rf_both else 'NOT CONFIRMED'}")
        return 0 if (all_spi_ok and rf_both) else 1
    finally:
        for s in sessions:
            s.disconnect()


def run_cli_monitor(port_a: Optional[str], port_b: Optional[str], baud: int) -> int:
    print(format_pinout_banner())

    def on_event(slot: str, text: str) -> None:
        parsed = parse_chat_protocol_line(text)
        ts = datetime.now().strftime("%H:%M:%S")
        if parsed:
            kind, data = parsed
            if kind == "chat_rx":
                _, rssi, snr, body = data
                print(f"[{ts}][Node {slot} RX ({rssi} dBm)] Peer: {body}")
                return
            if kind == "chat_ack":
                msg_id, rtt, rssi, _ = data
                print(f"[{ts}][Node {slot}] Delivered #{msg_id} ({rtt}ms, {rssi} dBm)")
                return
        print(f"[{ts}][Node {slot}] {text}")

    sa = Esp32PortSession("A", on_event, lambda s, st: print(f"[SYS][{s}] {st}"))
    sb = Esp32PortSession("B", on_event, lambda s, st: print(f"[SYS][{s}] {st}"))
    if port_a and extract_device_name(port_a) != NONE_PORT:
        sa.connect(extract_device_name(port_a), baud)
    if port_b and extract_device_name(port_b) != NONE_PORT:
        sb.connect(extract_device_name(port_b), baud)

    print("LoRa Chat CLI ready. Type any message + Enter to send over LoRa!")
    print("Meta commands: /check | /blink | /ping | /pins | @b <msg> | /quit")
    try:
        while True:
            raw = input("").strip()
            low = raw.lower()
            if not raw:
                continue
            if low in ("/quit", "/exit", "/q"):
                break
            elif low == "/pins":
                print(format_pinout_banner())
            elif low == "/check":
                for s in (sa, sb):
                    if s.health.connected_serial:
                        s.send_raw("@CHECK")
            elif low == "/blink":
                for s in (sa, sb):
                    if s.health.connected_serial:
                        s.send_raw("@BLINK")
            elif low == "/ping":
                (sa if sa.health.connected_serial else sb).send_raw("@PING")
            elif raw.startswith("@b "):
                sb.send_chat(raw[3:])
            else:
                target = sa if sa.health.connected_serial else sb
                target.send_chat(raw)
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        sa.disconnect()
        sb.disconnect()
    return 0


class LoRaChatMessengerApp:
    """True Dark-Mode LoRa Chat App (1-board full view OR 2-board side-by-side) + Hardware Bar."""

    def __init__(self, initial_a: Optional[str], initial_b: Optional[str], baud: int) -> None:
        import tkinter as tk
        from tkinter import scrolledtext, ttk

        self.tk = tk
        self.ttk = ttk
        self.scrolledtext = scrolledtext
        self.root = tk.Tk()
        self.root.title("ISDC-2027 LoRa Wireless Chat Messenger")
        self.root.geometry("1380x880")
        self.root.configure(bg="#0b141a")

        self.events: "queue.Queue[Tuple[str, str, str]]" = queue.Queue()
        self.show_hw_drawer = tk.BooleanVar(value=False)
        self.show_all_ports = tk.BooleanVar(value=False)
        self.baud_var = tk.StringVar(value=str(baud))

        self.role_a_var = tk.StringVar(value=ROLE_MESSENGER)
        self.role_b_var = tk.StringVar(value=ROLE_MESSENGER)
        self.mode_a_var = tk.StringVar(value="Auto")
        self.mode_b_var = tk.StringVar(value="Auto")
        self.port_a_var = tk.StringVar(value=initial_a or NONE_PORT)
        self.port_b_var = tk.StringVar(value=initial_b or NONE_PORT)

        self.status_a_var = tk.StringVar(value="Offline")
        self.status_b_var = tk.StringVar(value="Offline")
        self.summary_var = tk.StringVar(value="Connect 1 ESP32 (chat with remote PC) or 2 ESP32s (test both ends)")
        self.metrics_var = tk.StringVar(value="Link: Idle | RSSI: - dBm | SNR: - dB | RTT: - ms")

        self.sa = Esp32PortSession("A", self._enqueue_line, self._enqueue_status)
        self.sb = Esp32PortSession("B", self._enqueue_line, self._enqueue_status)

        self._msg_marks: Dict[str, Tuple[object, str]] = {}  # msg_id -> (text_widget, mark_name)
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

        # Top Action Bar
        top = tk.Frame(self.root, bg="#1f2c34", padx=10, pady=8)
        top.pack(fill="x")

        tk.Label(top, text="LoRa Chat", bg="#1f2c34", fg="#00a884", font=("Segoe UI", 13, "bold")).pack(side="left", padx=(0, 12))

        for label, fn, bg in [
            ("Scan Devices", self.refresh_ports, "#2a3942"),
            ("Auto Connect", self.auto_connect, "#00a884"),
            ("Disconnect", self.disconnect_both, "#b91c1c"),
            ("Flash Messenger", self.auto_flash_and_connect_async, "#d97706"),
            ("Verify LoRa", self.verify_connected, "#2563eb"),
            ("Blink Blue 5x (2s)", self.blink_connected, "#0284c7"),
            ("Save Chat", self.save_logs, "#374151"),
        ]:
            tk.Button(
                top, text=label, command=fn, bg=bg, fg="white",
                activebackground="#475569", relief="flat", padx=9, pady=4,
                font=("Segoe UI", 9, "bold"),
            ).pack(side="left", padx=3)

        tk.Checkbutton(
            top, text="Show HW Log", variable=self.show_hw_drawer, command=self._toggle_hw_drawer,
            bg="#1f2c34", fg="#cbd5e1", selectcolor="#0b141a", font=("Segoe UI", 9),
        ).pack(side="right", padx=6)
        tk.Checkbutton(
            top, text="All OS Ports", variable=self.show_all_ports, command=self.refresh_ports,
            bg="#1f2c34", fg="#cbd5e1", selectcolor="#0b141a", font=("Segoe UI", 9),
        ).pack(side="right", padx=4)

        # Status & RF Signal Strip
        sbar = tk.Frame(self.root, bg="#111b21", padx=10, pady=4)
        sbar.pack(fill="x")
        self.summary_lbl = tk.Label(sbar, textvariable=self.summary_var, bg="#111b21", fg="#e9edef", font=("Segoe UI", 9, "bold"))
        self.summary_lbl.pack(side="left")
        tk.Label(sbar, textvariable=self.metrics_var, bg="#111b21", fg="#53bdeb", font=("Consolas", 9, "bold")).pack(side="right")

        # Main Chat Split Area
        self.panes = tk.PanedWindow(self.root, orient="horizontal", bg="#0b141a", sashwidth=5)
        self.panes.pack(fill="both", expand=True, padx=8, pady=6)

        self.chat_a = self._build_chat_pane(
            self.panes, "My ESP32 (Chat Node A)", "A", "#202c33",
            self.role_a_var, self.mode_a_var, self.port_a_var, self.status_a_var,
        )
        self.chat_b = self._build_chat_pane(
            self.panes, "2nd ESP32 (Optional Peer B)", "B", "#1d282f",
            self.role_b_var, self.mode_b_var, self.port_b_var, self.status_b_var,
        )

        # Collapsible Hardware / Pinout / Raw Serial Drawer (tucked away by default!)
        self.hw_frame = tk.Frame(self.root, bg="#020617", bd=1, relief="solid")
        tk.Label(
            self.hw_frame,
            text="PINS: VCC=3.3V GND=GND | SCK=18 MISO=19 MOSI=23 CS=5 RST=14 DIO0=26 | BlueLED=GPIO2 (5x @ 2.0s) | Sw=27 | UART2 TX17/RX16",
            bg="#0f172a", fg="#38bdf8", font=("Consolas", 8), pady=3,
        ).pack(fill="x")
        self.raw_txt = self.scrolledtext.ScrolledText(
            self.hw_frame, height=7, bg="#020617", fg="#94a3b8", font=("Consolas", 8), state="disabled",
        )
        self.raw_txt.pack(fill="x", padx=4, pady=2)
        self.raw_txt.tag_configure("ok", foreground="#4ade80")
        self.raw_txt.tag_configure("err", foreground="#f87171")
        self.raw_txt.tag_configure("led", foreground="#60a5fa")
        self.raw_txt.tag_configure("norm", foreground="#94a3b8")

    def _build_chat_pane(
        self, parent, title: str, slot: str, hdr_bg: str,
        role_var, mode_var, port_var, status_var,
    ) -> dict:
        tk = self.tk
        ttk = self.ttk
        frame = tk.Frame(parent, bg="#0b141a", bd=1, relief="solid")
        parent.add(frame, stretch="always")

        # Chat Header + Status Badge
        hdr = tk.Frame(frame, bg=hdr_bg, padx=10, pady=6)
        hdr.pack(fill="x")
        tk.Label(hdr, text=title, bg=hdr_bg, fg="#e9edef", font=("Segoe UI", 10, "bold")).pack(side="left")
        badge = tk.Label(hdr, text="OFFLINE", bg="#374151", fg="#cbd5e1", padx=8, pady=2, font=("Consolas", 8, "bold"))
        badge.pack(side="right", padx=4)
        tk.Label(hdr, textvariable=status_var, bg=hdr_bg, fg="#8696a0", font=("Consolas", 8)).pack(side="right", padx=6)

        # Compact Device Selector Bar
        dev_bar = tk.Frame(frame, bg="#111b21", padx=6, pady=4)
        dev_bar.pack(fill="x")
        role_box = ttk.Combobox(
            dev_bar, textvariable=role_var,
            values=(ROLE_MESSENGER, ROLE_SPOTTER_TX, ROLE_DRONE_RX),
            state="readonly", width=25, font=("Segoe UI", 8),
        )
        role_box.pack(side="left", padx=(0, 4))
        role_box.bind("<<ComboboxSelected>>", lambda _e: self.refresh_ports())

        for m_lbl in ("Auto", "Manual"):
            tk.Radiobutton(
                dev_bar, text=m_lbl, variable=mode_var, value=m_lbl, command=self.refresh_ports,
                bg="#111b21", fg="#e9edef", selectcolor="#202c33", font=("Segoe UI", 8),
            ).pack(side="left")

        port_box = ttk.Combobox(dev_bar, textvariable=port_var, width=25, font=("Consolas", 8), postcommand=self._refresh_dropdown_lists)
        port_box.pack(side="left", padx=4)
        port_box.bind("<<ComboboxSelected>>", lambda _e, m=mode_var: m.set("Manual"))

        tk.Button(dev_bar, text="Connect", command=lambda s=slot: self.connect_slot(s), bg="#00a884", fg="white", relief="flat", padx=7, font=("Segoe UI", 8, "bold")).pack(side="left", padx=2)
        tk.Button(dev_bar, text="Flash", command=lambda s=slot: self.flash_slot_async(s), bg="#d97706", fg="white", relief="flat", padx=6, font=("Segoe UI", 8, "bold")).pack(side="right", padx=2)

        # Literal Chat Feed Canvas/Text
        chat_box = self.scrolledtext.ScrolledText(
            frame, bg="#0b141a", fg="#e9edef", insertbackground="white",
            font=("Segoe UI", 10), wrap="word", padx=12, pady=10, spacing1=4, spacing3=6, state="disabled",
        )
        chat_box.pack(fill="both", expand=True)
        chat_box.tag_configure("me_hdr", justify="right", foreground="#53bdeb", font=("Segoe UI", 8, "bold"))
        chat_box.tag_configure("me_msg", justify="right", background="#005c4b", foreground="#ffffff", font=("Segoe UI", 11))
        chat_box.tag_configure("me_ack", justify="right", foreground="#8696a0", font=("Consolas", 8))
        chat_box.tag_configure("me_err", justify="right", foreground="#f87171", font=("Consolas", 8, "bold"))
        chat_box.tag_configure("peer_hdr", justify="left", foreground="#00a884", font=("Segoe UI", 8, "bold"))
        chat_box.tag_configure("peer_msg", justify="left", background="#202c33", foreground="#e9edef", font=("Segoe UI", 11))
        chat_box.tag_configure("sys_note", justify="center", foreground="#8696a0", font=("Segoe UI", 9, "italic"))

        # Message Composer (Bottom Chat Bar)
        comp = tk.Frame(frame, bg="#202c33", padx=8, pady=7)
        comp.pack(fill="x")
        msg_in = tk.Entry(comp, bg="#2a3942", fg="#e9edef", insertbackground="white", relief="flat", font=("Segoe UI", 11))
        msg_in.pack(side="left", fill="x", expand=True, ipady=6, padx=(4, 8))
        msg_in.insert(0, "")
        msg_in.bind("<Return>", lambda _e, s=slot, en=msg_in: self._send_chat_from_box(s, en))
        tk.Button(
            comp, text="Send  \u27a4",
            command=lambda s=slot, en=msg_in: self._send_chat_from_box(s, en),
            bg="#00a884", fg="white", activebackground="#0284c7", relief="flat", padx=14, pady=5,
            font=("Segoe UI", 10, "bold"),
        ).pack(side="right")

        return {"chat": chat_box, "badge": badge, "port_box": port_box, "msg_in": msg_in}

    def _toggle_hw_drawer(self) -> None:
        if self.show_hw_drawer.get():
            self.hw_frame.pack(fill="x", padx=8, pady=(0, 6))
        else:
            self.hw_frame.pack_forget()

    def _session(self, slot: str) -> Esp32PortSession:
        return self.sa if slot == "A" else self.sb

    def _pane(self, slot: str) -> dict:
        return self.chat_a if slot == "A" else self.chat_b

    def _append_chat_system(self, slot: str, text: str) -> None:
        cb = self._pane(slot)["chat"]
        cb.configure(state="normal")
        cb.insert("end", f"— {text} —\n", "sys_note")
        cb.see("end")
        cb.configure(state="disabled")

    def _append_outgoing_bubble(self, slot: str, msg_id: str, text: str) -> None:
        cb = self._pane(slot)["chat"]
        ts = datetime.now().strftime("%H:%M:%S")
        mark_name = f"ack_{msg_id}"
        cb.configure(state="normal")
        cb.insert("end", f"You  •  {ts}\n", "me_hdr")
        cb.insert("end", f"  {text}  \n", "me_msg")
        cb.insert("end", "Sending over 433.92 MHz...\n", ("me_ack", mark_name))
        cb.see("end")
        cb.configure(state="disabled")
        self._msg_marks[msg_id] = (cb, mark_name)

    def _update_delivery_status(self, msg_id: str, text: str, tag: str = "me_ack") -> None:
        entry = self._msg_marks.get(msg_id)
        if not entry:
            return
        cb, mark_name = entry
        ranges = cb.tag_ranges(mark_name)
        if len(ranges) >= 2:
            cb.configure(state="normal")
            cb.delete(ranges[0], ranges[1])
            cb.insert(ranges[0], text + "\n", (tag, mark_name))
            cb.see("end")
            cb.configure(state="disabled")

    def _append_incoming_bubble(self, slot: str, rssi_s: str, snr_s: str, text: str) -> None:
        cb = self._pane(slot)["chat"]
        ts = datetime.now().strftime("%H:%M:%S")
        cb.configure(state="normal")
        cb.insert("end", f"Peer  •  {ts}  (RSSI {rssi_s} dBm, SNR {snr_s})\n", "peer_hdr")
        cb.insert("end", f"  {text}  \n", "peer_msg")
        cb.see("end")
        cb.configure(state="disabled")

    def _send_chat_from_box(self, slot: str, entry) -> None:
        text = entry.get().strip()
        if not text:
            return
        sess = self._session(slot)
        if not sess.health.connected_serial:
            # Auto-connect slot if user already picked a port
            if not self.connect_slot(slot):
                self._append_chat_system(slot, "Connect an ESP32 board first (click Auto Connect)")
                return
        msg_id = sess.send_chat(text)
        if msg_id:
            self._append_outgoing_bubble(slot, msg_id, text)
            entry.delete(0, "end")

    def _refresh_dropdown_lists(self) -> List[PortDescriptor]:
        ports = discover_esp32_ports(include_all_ports=bool(self.show_all_ports.get()))
        choices = [p.label for p in ports] + [NONE_PORT]
        self.chat_a["port_box"]["values"] = choices
        self.chat_b["port_box"]["values"] = choices
        return ports

    def refresh_ports(self) -> None:
        ports = self._refresh_dropdown_lists()
        by_dev = {p.device: p.label for p in ports}

        excl = None
        if self.mode_a_var.get() == "Auto":
            sel_a = select_port_for_role(ports, self.role_a_var.get(), exclude_port=None, slot_index=0)
            self.port_a_var.set(by_dev[sel_a] if sel_a and sel_a in by_dev else NONE_PORT)
            excl = sel_a
        else:
            cur_a = extract_device_name(self.port_a_var.get())
            if cur_a in by_dev:
                self.port_a_var.set(by_dev[cur_a])
                excl = cur_a

        if self.mode_b_var.get() == "Auto":
            sel_b = select_port_for_role(ports, self.role_b_var.get(), exclude_port=excl, slot_index=0)
            self.port_b_var.set(by_dev[sel_b] if sel_b and sel_b in by_dev else NONE_PORT)
        else:
            cur_b = extract_device_name(self.port_b_var.get())
            if cur_b in by_dev:
                self.port_b_var.set(by_dev[cur_b])

        if not ports:
            self.summary_var.set("0 live USB serial devices — plug ESP32 and click Scan Devices")
        elif len(ports) == 1:
            self.summary_var.set(f"1 live board: {ports[0].label}")
        else:
            self.summary_var.set(f"{len(ports)} live boards: {ports[0].device} & {ports[1].device}")

    def connect_slot(self, slot: str) -> bool:
        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            baud = 115200
        port = extract_device_name((self.port_a_var if slot == "A" else self.port_b_var).get())
        ok = self._session(slot).connect(port, baud)
        if ok:
            self._append_chat_system(slot, f"Connected on {port} @ {baud}")
        return ok

    def auto_connect(self) -> None:
        self.refresh_ports()
        pa = extract_device_name(self.port_a_var.get())
        pb = extract_device_name(self.port_b_var.get())
        if pa != NONE_PORT:
            self.connect_slot("A")
        if pb != NONE_PORT and pb != pa:
            self.connect_slot("B")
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
            s.send_raw("@CHECK")

    def blink_connected(self) -> None:
        for s in self._connected_sessions():
            s.send_raw("@BLINK")
            self._append_chat_system(s.slot_name, "Blue LED blinking 5x (2.0s period)")

    def flash_slot_async(self, slot: str) -> None:
        port = extract_device_name((self.port_a_var if slot == "A" else self.port_b_var).get())
        role = (self.role_a_var if slot == "A" else self.role_b_var).get()
        if port == NONE_PORT:
            self._append_chat_system(slot, "Select a USB port before flashing.")
            return
        self._session(slot).disconnect()
        self._append_chat_system(slot, f"Flashing {role} to {port}...")

        def worker() -> None:
            ok = flash_role_targets([(port, role)], lambda m: self._enqueue_line(slot, m))
            self._enqueue_status("AUTO_RECONNECT" if ok else "SYS", "Flash failed" if not ok else "1")

        threading.Thread(target=worker, daemon=True).start()

    def auto_flash_and_connect_async(self) -> None:
        self.refresh_ports()
        targets: List[Tuple[str, str, str]] = []
        pa = extract_device_name(self.port_a_var.get())
        pb = extract_device_name(self.port_b_var.get())
        if pa != NONE_PORT:
            targets.append(("A", pa, self.role_a_var.get()))
        if pb != NONE_PORT and pb != pa:
            targets.append(("B", pb, self.role_b_var.get()))
        if not targets:
            self.summary_var.set("No live ESP32 USB ports detected to flash.")
            return
        self.disconnect_both()
        for sid, p, _ in targets:
            self._append_chat_system(sid, f"Flashing LoRa Messenger firmware onto {p}...")

        def worker() -> None:
            ok = flash_role_targets([(p, r) for _, p, r in targets], lambda m: self._enqueue_line(targets[0][0], m))
            if ok:
                time.sleep(0.4)
                self._enqueue_status("AUTO_RECONNECT", "1")
            else:
                self._enqueue_status("SYS", "Flash error — inspect Show HW Log")

        threading.Thread(target=worker, daemon=True).start()

    def save_logs(self) -> None:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = LOG_DIR / f"lora_chat_{ts}.log"
        lines = [format_pinout_banner(), "--- NODE A ---", *self.sa.health.history, "--- NODE B ---", *self.sb.health.history]
        out.write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.summary_var.set(f"Saved chat transcript -> {out.name}")

    def _refresh_badges(self) -> None:
        conns = self._connected_sessions()
        for s, pane in ((self.sa, self.chat_a), (self.sb, self.chat_b)):
            badge = pane["badge"]
            if not s.health.connected_serial:
                badge.configure(text="OFFLINE", bg="#374151", fg="#cbd5e1")
            elif s.health.lora_state == "PASS":
                badge.configure(text="LORA READY", bg="#00a884", fg="white")
            elif s.health.lora_state == "FAIL":
                badge.configure(text="LORA ERROR", bg="#dc2626", fg="white")
            else:
                badge.configure(text="CONNECTED", bg="#2563eb", fg="white")

        rssi_vals = [s.health.last_rssi for s in conns if s.health.last_rssi is not None]
        snr_vals = [s.health.last_snr for s in conns if s.health.last_snr is not None]
        rtt_vals = [s.health.last_rtt_ms for s in conns if s.health.last_rtt_ms is not None]
        mode_s = "Idle" if not conns else ("Single ESP32" if len(conns) == 1 else "Dual ESP32s")
        self.metrics_var.set(
            f"Link: {mode_s} | RSSI: {rssi_vals[-1] if rssi_vals else '-'} dBm | "
            f"SNR: {f'{snr_vals[-1]:.2f}' if snr_vals else '-'} dB | RTT: {rtt_vals[-1] if rtt_vals else '-'} ms"
        )

    def _drain_events(self) -> None:
        dirty = False
        while True:
            try:
                kind, slot, text = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                self.raw_txt.configure(state="normal")
                self.raw_txt.insert("end", f"[{slot}] {text}\n", classify_line_tag(text))
                self.raw_txt.see("end")
                self.raw_txt.configure(state="disabled")

                parsed = parse_chat_protocol_line(text)
                if parsed:
                    pk, data = parsed
                    if pk == "chat_rx":
                        _, rssi_s, snr_s, body = data
                        self._append_incoming_bubble(slot, rssi_s, snr_s, body)
                    elif pk == "chat_ack":
                        msg_id, rtt_s, rssi_s, _ = data
                        self._update_delivery_status(msg_id, f"\u2713\u2713 Delivered ({rtt_s} ms | {rssi_s} dBm)")
                    elif pk == "chat_sent":
                        msg_id, reason = data
                        self._update_delivery_status(msg_id, f"\u2713 Sent over LoRa ({reason})")
                    elif pk == "chat_nack":
                        msg_id, reason = data
                        self._update_delivery_status(msg_id, f"\u2717 Failed: {reason}", tag="me_err")
                    elif pk == "health":
                        st, reason = data
                        self._append_chat_system(slot, f"LoRa {st}: {reason}")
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
        self.root.after(40, self._drain_events)

    def _on_close(self) -> None:
        self.disconnect_both()
        self.root.destroy()

    def run(self) -> int:
        self.root.mainloop()
        return 0


DualEsp32MonitorApp = LoRaChatMessengerApp


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ISDC-2027 LoRa Chat Messenger & ESP32 Workbench")
    p.add_argument("--port-a", help="Serial port for ESP32 Node A")
    p.add_argument("--port-b", help="Serial port for ESP32 Node B (optional)")
    p.add_argument("--role-a", default=ROLE_MESSENGER, choices=list(ROLE_SKETCHES.keys()))
    p.add_argument("--role-b", default=ROLE_MESSENGER, choices=list(ROLE_SKETCHES.keys()))
    p.add_argument("--baud", type=int, default=115200, help="UART baud rate (default 115200)")
    p.add_argument("--cli", action="store_true", help="Interactive terminal LoRa Chat")
    p.add_argument("--verify", action="store_true", help="Run 1-or-2 board LoRa check + Chat link verify")
    p.add_argument("--send", help="Send a literal chat message over LoRa during --verify")
    p.add_argument("--flash", action="store_true", help="Flash Messenger firmware onto detected ESP32(s)")
    p.add_argument("--scan", action="store_true", help="List all currently attached serial devices and exit")
    p.add_argument("--all-ports", action="store_true", help="Include all OS serial nodes without HWID filtering")
    p.add_argument("--pins", action="store_true", help="Print ESP32 <-> SX1278 pinout and exit")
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
        app = LoRaChatMessengerApp(port_a, port_b, args.baud)
    except Exception as exc:
        print(f"[INFO] Tkinter GUI unavailable ({exc}); falling back to CLI chat.")
        return run_cli_monitor(port_a, port_b, args.baud)
    return app.run()


if __name__ == "__main__":
    raise SystemExit(main())
