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
the same size are skipped. Each copy is checked with CRC-32 before it is kept.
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


def get_file(port, name, dest):
    command(port, "OEX GET " + name)
    line = read_line(port)
    if line.startswith("OEXERR"):
        raise RuntimeError(line)
    _, _, size = line.split(" ", 2)
    size = int(size)
    tmp = dest + ".part"
    crc = 0
    got = 0
    t0 = time.time()
    with open(tmp, "wb") as f:
        while got < size:
            chunk = port.read(min(65536, size - got))
            if not chunk:
                if time.time() - t0 > 30 and got == 0:
                    raise TimeoutError("transfer did not start")
                continue
            f.write(chunk)
            crc = zlib.crc32(chunk, crc)
            got += len(chunk)
            pct = 100.0 * got / size if size else 100.0
            print(f"\r  {name}: {got/1e6:7.1f} / {size/1e6:.1f} MB ({pct:5.1f} %)", end="")
    end = read_line(port, 30)
    print(f"  {time.time()-t0:.0f} s")
    if not end.startswith("OEXEND "):
        os.remove(tmp)
        raise RuntimeError("unexpected end of transfer: " + end)
    if int(end.split(" ")[1], 16) != (crc & 0xFFFFFFFF):
        os.remove(tmp)
        raise RuntimeError(f"CRC mismatch for {name}; file discarded, try again")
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
            get_file(port, n, dest)
        if a.delete:
            command(port, "OEX DEL " + n)
            print("  " + read_line(port))
    print("Done. Convert with: python oexlog_to_csv.py <file.BIN>")


if __name__ == "__main__":
    main()
