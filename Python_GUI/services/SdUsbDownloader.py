"""
Download the Teensy SD-card logs (LOGnnn.BIN) through the USB cable.

Uses the USB serial commands of ExoCode/src/SdDownload.cpp:
    OEX LS / OEX GET <name> / OEX DEL <name>
Requires pyserial (pip install pyserial). The trial must be stopped.
"""
import os
import time
import zlib

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # the GUI still runs; the button reports the missing package
    serial = None

from PySide6 import QtCore

TEENSY_USB_VID = 0x16C0  # PJRC


def pyserial_available() -> bool:
    return serial is not None


def list_ports():
    """Return [(device, description, is_teensy)], Teensy ports first."""
    if serial is None:
        return []
    out = []
    for p in serial.tools.list_ports.comports():
        out.append((p.device, p.description or "", p.vid == TEENSY_USB_VID))
    out.sort(key=lambda x: not x[2])
    return out


def _read_line(port, timeout=10.0):
    end = time.time() + timeout
    buf = bytearray()
    while time.time() < end:
        c = port.read(1)
        if not c:
            continue
        if c == b"\n":
            line = buf.decode(errors="replace").strip()
            buf.clear()
            if line.startswith("OEX"):
                return line
            continue  # firmware debug output
        buf += c
    raise TimeoutError("No answer from the Teensy (wrong port, or the trial is still running?)")


def _command(port, text):
    port.reset_input_buffer()
    port.write((text + "\n").encode())
    port.flush()


def _check_error(line):
    if line.startswith("OEXERR"):
        reason = line.split(" ", 1)[1] if " " in line else line
        if reason == "stop_the_trial_first":
            raise RuntimeError("Stop the trial (motors off and logger stopped) before downloading.")
        if reason == "no_sd":
            raise RuntimeError("The Teensy has no SD card (or it could not be read).")
        raise RuntimeError(line)


class SdUsbDownloadWorker(QtCore.QObject):
    """Runs in a QThread. Copies every LOG*.BIN not yet in dest_dir."""

    progress = QtCore.Signal(str, int, int)   # file name, bytes received, file size
    message = QtCore.Signal(str)
    finished = QtCore.Signal(list)            # list of copied file paths
    failed = QtCore.Signal(str)

    def __init__(self, port_name: str, dest_dir: str, delete_after: bool = False):
        super().__init__()
        self._port_name = port_name
        self._dest = dest_dir
        self._delete = delete_after
        self._cancel = False

    def cancel(self):
        self._cancel = True

    @QtCore.Slot()
    def run(self):
        copied = []
        try:
            if serial is None:
                raise RuntimeError("pyserial is not installed: pip install pyserial")
            os.makedirs(self._dest, exist_ok=True)
            with serial.Serial(self._port_name, 115200, timeout=0.5) as port:
                time.sleep(0.3)
                _command(port, "OEX LS")
                files = {}
                while True:
                    line = _read_line(port)
                    _check_error(line)
                    if line == "OEXLSEND":
                        break
                    if line.startswith("OEXF "):
                        _, name, size = line.split(" ", 2)
                        files[name] = int(size)
                        _sizes[name] = int(size)
                logs = sorted(n for n in files if n.upper().startswith("LOG") and n.upper().endswith(".BIN"))
                if not logs:
                    self.message.emit("No LOG*.BIN files on the SD card.")
                for name in logs:
                    if self._cancel:
                        break
                    dest = os.path.join(self._dest, name)
                    if os.path.exists(dest) and os.path.getsize(dest) == files[name]:
                        self.message.emit(f"{name}: already copied")
                    else:
                        self._get(port, name, dest)
                        copied.append(dest)
                    if self._delete and not self._cancel:
                        _command(port, "OEX DEL " + name)
                        line = _read_line(port)
                        _check_error(line)
            self.finished.emit(copied)
        except Exception as e:
            self.failed.emit(str(e))

    def _get(self, port, name, dest):
        """Fetch the file in chunks; each chunk is CRC-checked and retried."""
        size = None
        tmp = dest + ".part"
        got = 0
        last_emit = 0.0
        with open(tmp, "wb") as f:
            while size is None or got < size:
                if self._cancel:
                    break
                data, total = None, None
                for attempt in range(MAX_RETRIES):
                    try:
                        data, total = _get_chunk(port, name, got, CHUNK_BYTES)
                        break
                    except (TimeoutError, ChunkError) as e:
                        self.message.emit(f"{name}: retrying at {got/1e6:.1f} MB ({e})")
                        _drain(port)
                if data is None:
                    raise RuntimeError(f"{name}: transfer failed at {got/1e6:.1f} MB after {MAX_RETRIES} attempts")
                if size is None:
                    size = got + total   # total = bytes from this offset to the end of file
                f.write(data)
                got += len(data)
                now = time.time()
                if now - last_emit > 0.1 or got >= size:
                    self.progress.emit(name, got, size)
                    last_emit = now
                if len(data) == 0:
                    break
        if self._cancel:
            os.remove(tmp)
            raise RuntimeError("Download cancelled")
        os.replace(tmp, dest)


CHUNK_BYTES = 1 << 20      # 1 MB per request
MAX_RETRIES = 5
CHUNK_TIMEOUT_S = 10.0


class ChunkError(Exception):
    pass


def _drain(port, quiet_s=0.3):
    """Discard whatever is still arriving (a failed chunk) before retrying."""
    end = time.time() + 5.0
    last = time.time()
    while time.time() < end and time.time() - last < quiet_s:
        if port.read(65536):
            last = time.time()
    port.reset_input_buffer()


def _get_chunk(port, name, offset, length):
    """One ranged GET. Returns (bytes, bytes_left_in_file_from_offset)."""
    # Ask for the remaining size first time through: the firmware clamps length.
    _command(port, f"OEX GET {name} {offset} {length}")
    line = _read_line(port)
    _check_error(line)
    parts = line.split(" ")
    if parts[0] != "OEXDATA" or len(parts) < 4:
        raise ChunkError("unexpected header")
    n = int(parts[2])
    buf = bytearray()
    deadline = time.time() + CHUNK_TIMEOUT_S
    while len(buf) < n:
        chunk = port.read(min(65536, n - len(buf)))
        if chunk:
            buf += chunk
            deadline = time.time() + CHUNK_TIMEOUT_S
        elif time.time() > deadline:
            raise TimeoutError("data stopped")
    end = _read_line(port, CHUNK_TIMEOUT_S)
    if end.startswith("OEXERR"):
        raise ChunkError(end)
    if not end.startswith("OEXEND ") or int(end.split(" ")[1], 16) != (zlib.crc32(buf) & 0xFFFFFFFF):
        raise ChunkError("CRC")
    remaining = _remaining(port, name, offset, n)
    return bytes(buf), remaining


_sizes = {}


def _remaining(port, name, offset, n):
    """Bytes from offset to the end of file, from the size listed by OEX LS."""
    return _sizes.get(name, offset + n) - offset
