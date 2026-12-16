#!/usr/bin/env python3
"""
tara_dump_to_hex.py - convert a TARA emulator memory dump (CSV) into two
Logisim hex image files: one for EVEN addresses, one for ODD addresses.

Byte-addressed memory, little-endian words: the word at even address A has its
low byte at A (even file) and its high byte at A+1 (odd file). Word index i in
each output file corresponds to byte addresses 2*i (even) and 2*i+1 (odd).

Accepted CSV layouts (header lines and blank lines are skipped):
  1. "address,value" per row   (e.g.  0x0004,0x4B  or  4,75)
  2. a single "value" column  (row n = byte at address n)

Usage:
  python3 tara_dump_to_hex.py dump.csv                 # -> dump_even.hex, dump_odd.hex
  python3 tara_dump_to_hex.py dump.csv -o progs/prog1  # -> progs/prog1_even.hex, ..._odd.hex
  python3 tara_dump_to_hex.py dump.csv --radix 10      # if the CSV values are decimal
  python3 tara_dump_to_hex.py dump.csv --size 1024     # words per RAM chip (default 1024)
"""
import argparse, csv, sys, os

def parse_int(tok, radix):
    t = tok.strip().lower()
    if t.startswith("0x"):
        return int(t, 16)
    return int(t, radix)

def read_dump(path, radix):
    mem = {}
    with open(path, newline="") as f:
        rows = [r for r in csv.reader(f) if any(c.strip() for c in r)]
    seq = 0
    for r in rows:
        cells = [c.strip() for c in r if c.strip()]
        try:
            if len(cells) >= 2:
                addr, val = parse_int(cells[0], radix), parse_int(cells[1], radix)
            else:
                addr, val = seq, parse_int(cells[0], radix)
        except ValueError:
            continue                      # header or text row
        mem[addr] = val & 0xFF
        seq = addr + 1
    return mem

def write_image(path, values):
    with open(path, "w") as f:
        f.write("v2.0 raw\n")
        for i in range(0, len(values), 8):
            f.write(" ".join("%02x" % v for v in values[i:i+8]) + "\n")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("-o", "--out", help="output prefix (default: input name without .csv)")
    ap.add_argument("--radix", type=int, default=16, choices=(10, 16),
                    help="radix of CSV numbers without 0x prefix (default 16)")
    ap.add_argument("--size", type=int, default=1024, help="words per RAM chip (default 1024)")
    a = ap.parse_args()

    mem = read_dump(a.csv, a.radix)
    if not mem:
        sys.exit("error: no data rows found in " + a.csv)
    if max(mem) >= 2 * a.size:
        sys.exit("error: address 0x%X does not fit in %d words per chip" % (max(mem), a.size))

    even = [mem.get(2 * i, 0) for i in range(a.size)]
    odd  = [mem.get(2 * i + 1, 0) for i in range(a.size)]
    prefix = a.out or os.path.splitext(a.csv)[0]
    d = os.path.dirname(prefix)
    if d: os.makedirs(d, exist_ok=True)
    write_image(prefix + "_even.hex", even)
    write_image(prefix + "_odd.hex", odd)
    print("wrote %s_even.hex (low bytes) and %s_odd.hex (high bytes); %d bytes read"
          % (prefix, prefix, len(mem)))

if __name__ == "__main__":
    main()
