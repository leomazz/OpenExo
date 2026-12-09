#!/usr/bin/env python3
"""
Download the OpenExo SD-card logs (LOGnnn.BIN) through the Teensy USB cable.

Requirements: pip install pyserial
Usage:
    python oex_sd_download.py COM5                # Windows (see Device Manager)
    python oex_sd_download.py /dev/ttyACM0        # Linux
    python oex_sd_download.py COM5 --out dados    # destination folder (default: .)
    python oex_sd_download.py COM5 --list         # only list the files on the card
    python oex_sd_download.py COM5 --delete       # delete each LOG after a verified copy

The trial must be stopped in the app (motors off). Files already copied with
the same size are skipped. Files come in 1 MB chunks, each checked with CRC-32
and retried if it fails.
Close the Arduino Serial Monitor first: only one program can open the port.
"""
import argparse
import os
import sys
import time
import zlib

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")


def read_line(port, timeout=10.0):
    """Read one text line, skipping firmware debug output."""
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
            continue
        buf += c
    raise TimeoutError("no answer from the Teensy (wrong port? trial running?)")


def command(port, text):
    port.reset_input_buffer()
    port.write((text + "\n").encode())
    port.flush()


def list_files(port):
    command(port, "OEX LS")
    files = {}
    while True:
        line = read_line(port)
        if line.startswith("OEXERR"):
            raise RuntimeError(line)
        if line == "OEXLSEND":
            return files
        if line.startswith("OEXF "):
            _, name, size = line.split(" ", 2)
            files[name] = int(size)


CHUNK_BYTES = 1 << 20      # 1 MB per request
MAX_RETRIES = 5
CHUNK_TIMEOUT_S = 10.0


def drain(port, quiet_s=0.3):
    end = time.time() + 5.0
    last = time.time()
    while time.time() < end and time.time() - last < quiet_s:
        if port.read(65536):
            last = time.time()
    port.reset_input_buffer()


def get_chunk(port, name, offset, length):
    command(port, f"OEX GET {name} {offset} {length}")
    line = read_line(port)
    if line.startswith("OEXERR"):
        raise RuntimeError(line)
    parts = line.split(" ")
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
    end = read_line(port, CHUNK_TIMEOUT_S)
    if not end.startswith("OEXEND ") or int(end.split(" ")[1], 16) != (zlib.crc32(buf) & 0xFFFFFFFF):
        raise ValueError("bad chunk: " + end)
    return bytes(buf)


def get_file(port, name, size, dest):
    """Fetch in 1 MB chunks; each chunk is CRC-checked and retried."""
    tmp = dest + ".part"
    got = 0
    t0 = time.time()
    with open(tmp, "wb") as f:
        while got < size:
            for attempt in range(MAX_RETRIES):
                try:
                    data = get_chunk(port, name, got, min(CHUNK_BYTES, size - got))
                    break
                except (TimeoutError, ValueError) as e:
                    print(f"\n  {name}: retry at {got/1e6:.1f} MB ({e})")
                    drain(port)
            else:
                os.remove(tmp)
                raise RuntimeError(f"{name}: failed at {got/1e6:.1f} MB")
            f.write(data)
            got += len(data)
            print(f"\r  {name}: {got/1e6:7.1f} / {size/1e6:.1f} MB ({100.0*got/size:5.1f} %)", end="")
    print(f"  {time.time()-t0:.0f} s")
    os.replace(tmp, dest)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--out", default=".")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--delete", action="store_true")
    a = ap.parse_args()

    port = serial.Serial(a.port, 115200, timeout=0.5)  # USB: baud rate is ignored
    time.sleep(0.5)
    files = list_files(port)
    logs = sorted(n for n in files if n.upper().startswith("LOG") and n.upper().endswith(".BIN"))
    for n in sorted(files):
        print(f"{n:20s} {files[n]/1e6:9.2f} MB")
    if a.list:
        return
    os.makedirs(a.out, exist_ok=True)
    for n in logs:
        dest = os.path.join(a.out, n)
        if os.path.exists(dest) and os.path.getsize(dest) == files[n]:
            print(f"  {n}: already copied")
        else:
            get_file(port, n, files[n], dest)
        if a.delete:
            command(port, "OEX DEL " + n)
            print("  " + read_line(port))
    print("Done. Convert with: python oexlog_to_csv.py <file.BIN>")


if __name__ == "__main__":
    main()
