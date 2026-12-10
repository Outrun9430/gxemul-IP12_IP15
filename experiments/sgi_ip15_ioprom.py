#!/usr/bin/env python3
#
#  sgi_ip15_ioprom.py: checks, compares and normalizes images of the POWER
#  Series IO2/IO3 boards' boot monitor PROMs (GXemul's ip15 slot 0 image).
#  See "Real IO3 monitor PROMs" in IP15.md.
#
#  The image is what the IP7 CPU board's PROM makes of the four 64 KB PROMs:
#  it copies them to memory at 0xb0600000, one PROM (one byte lane of the
#  board's words) to each 64 KB, so the image is the four PROMs' contents one
#  after another, 256 KB.  A dump of that memory copy (over the serial port,
#  from the running monitor) has the same layout.
#
#    check IMAGE
#	Checks it the way the CPU PROM does before it starts the monitor:
#	not all zero in the first 128 KB ("Zero data from I/O prom"), and 8
#	pairs of words at the start, each a jump (j) whose upper half is
#	0x0818, i.e. to 0x?0600000-0x?063ffff ("Jump instruction missing at
#	..."), then a 0 ("NOOP instruction missing at ...").  It also lists
#	the jumps' targets, each PROM's checksums, and the loader's table if
#	the image was made by sgi_ip15_mkioprom.py.  Exit status 1 if the CPU
#	PROM would print "Bad I/O Prom's data".
#
#    diff IO2.bin IO3.bin [-o NORMAL.bin] [--diffs DIFFS.json] [--keep K]
#	Two dumps of the same PROMs, one made on (or for) an IO2 board and one
#	on an IO3: lists every byte that differs (offset in the image, which
#	PROM and its address, the memory address, both values and the bits
#	that differ).  -o writes a normalized image: the dumps' common bytes,
#	and where they differ K: "and" (default; bits that only one board
#	type sets are cleared), "or", "io2" or "io3".  --diffs saves the
#	differences, for normalize.
#
#    normalize DUMP --board io2|io3 --diffs DIFFS.json -o NORMAL.bin [--keep K]
#	One dump, made on a known board type: puts back the normalized value
#	at each offset that diff found, after checking that the dump has the
#	value expected for that board type there.
#
#    join P0.bin P1.bin P2.bin P3.bin -o IMAGE.bin
#	Four 64 KB PROM dumps (from a PROM reader) in byte lane order (the
#	most significant byte of the board's words first) into one image.
#
#  Without real dumps at hand, this was tested on sgi_ip15_mkioprom.py's
#  images only.
#

import argparse, json, struct, sys, zlib

CHIP = 0x10000		# one PROM
NCHIPS = 4
SIZE = NCHIPS * CHIP	# what the CPU PROM copies
BASE = 0xb0600000	# where it copies it
NONZERO_SPAN = 0x20000	# it looks for a non-zero word in this much
NVEC = 8		# jump + nop pairs at the start
JUMP_HI = 0x0818	# a jump's upper 16 bits


def load(path, quiet=False):
	d = open(path, "rb").read()
	if len(d) != SIZE and not quiet:
		print("note: %s is %d bytes, not %d; the CPU PROM copies %d "
		    "(missing bytes read as 0, extra bytes are ignored)" % (
		    path, len(d), SIZE, SIZE))
	return bytearray(d[:SIZE].ljust(SIZE, b"\0"))


def where(off):
	return "PROM %d +0x%04x (0x%08x)" % (off // CHIP, off % CHIP,
	    BASE + off)


def validate(img):
	"""The CPU PROM's checks; returns a list of its error messages."""
	errs = []
	if not any(img[:NONZERO_SPAN]):
		errs.append("Zero data from I/O prom")
		return errs
	for k in range(NVEC):
		j, nop = struct.unpack_from(">II", img, 8 * k)
		if j >> 16 != JUMP_HI:
			errs.append("Jump instruction missing at 0x%x" %
			    (BASE + 8 * k))
			break
		if nop != 0:
			errs.append("NOOP instruction missing at 0x%x" %
			    (BASE + 8 * k + 4))
			break
	return errs


def cmd_check(a):
	img = load(a.image)
	errs = validate(img)
	print("%s: %d bytes as the CPU PROM sees them" % (a.image, SIZE))
	for k in range(NVEC):
		j, nop = struct.unpack_from(">II", img, 8 * k)
		t = 0xa0000000 | ((j & 0x03ffffff) << 2)
		ok = j >> 16 == JUMP_HI and nop == 0
		line = "  vector %d at 0x%08x: %08x %08x" % (k, BASE + 8 * k, j,
		    nop)
		if j >> 26 == 2:
			off = t - BASE
			line += "  j 0x%08x" % t
			if 0 <= off < SIZE:
				w = struct.unpack_from(">I", img, off & ~3)[0]
				line += " (image +0x%05x: %08x)" % (off, w)
		print(line + ("" if ok else "  <- rejected"))
	for c in range(NCHIPS):
		p = img[c * CHIP:(c + 1) * CHIP]
		used = len(p.rstrip(b"\0"))
		print("  PROM %d: byte sum 0x%04x, crc32 %08x, %d bytes up to "
		    "the last non-zero" % (c, sum(p) & 0xffff,
		    zlib.crc32(p) & 0xffffffff, used))
	print("  image: crc32 %08x" % (zlib.crc32(img) & 0xffffffff))
	# sgi_ip15_mkioprom.py's loader: its table at 0x100
	if struct.unpack_from(">I", img, 0)[0] == 0x08000000 | \
	    (((BASE + 0x40) & 0x0fffffff) >> 2):
		print("  made by sgi_ip15_mkioprom.py: entry 0x%08x, argc %d" %
		    (struct.unpack_from(">I", img, 0xfc)[0],
		    struct.unpack_from(">I", img, 0xf8)[0]))
		o = 0x100
		while True:
			dst, src, n = struct.unpack_from(">III", img, o)
			if n == 0:
				break
			print("    0x%08x: %s, %d bytes" % (dst, "zeroes" if
			    src == 0xffffffff else "image +0x%05x" % src, n))
			o += 12
	if errs:
		for e in errs:
			print("REJECTED: %s" % e)
		print("The CPU PROM would print \"Bad I/O Prom's data\".")
		return 1
	print("OK: the CPU PROM would accept it and jump to vector 0.")
	return 0


def keep_value(a2, a3, keep):
	return {"and": a2 & a3, "or": a2 | a3, "io2": a2, "io3": a3}[keep]


def cmd_diff(a):
	io2, io3 = load(a.io2), load(a.io3)
	diffs = [o for o in range(SIZE) if io2[o] != io3[o]]
	print("%s (IO2) and %s (IO3): %d byte(s) differ" % (a.io2, a.io3,
	    len(diffs)))
	for o in diffs:
		x = io2[o] ^ io3[o]
		bits = [b for b in range(8) if x >> b & 1]
		print("  +0x%05x  %s  IO2 %02x  IO3 %02x  bit%s %s%s" % (o,
		    where(o), io2[o], io3[o], "s" if len(bits) > 1 else "",
		    ",".join(map(str, bits)), "  (in the jump vectors)" if
		    o < 8 * NVEC else ""))
	for name, img in (("IO2", io2), ("IO3", io3)):
		e = validate(img)
		print("  %s dump: %s" % (name, "; ".join(e) if e else
		    "passes the CPU PROM's checks"))
	if a.diffs:
		json.dump({"io2": a.io2, "io3": a.io3, "diffs": [
		    {"offset": o, "io2": io2[o], "io3": io3[o]} for o in diffs]},
		    open(a.diffs, "w"), indent=1)
		print("differences saved in %s" % a.diffs)
	if a.output:
		out = bytearray(io2)
		for o in diffs:
			out[o] = keep_value(io2[o], io3[o], a.keep)
		open(a.output, "wb").write(out)
		print("normalized image (%s where they differ): %s, crc32 %08x" %
		    (a.keep, a.output, zlib.crc32(out) & 0xffffffff))
	return 0


def cmd_normalize(a):
	img = load(a.dump)
	d = json.load(open(a.diffs))["diffs"]
	bad = 0
	for e in d:
		o, want = e["offset"], e[a.board]
		if img[o] != want:
			print("  +0x%05x  %s: dump has %02x, an %s dump has %02x" %
			    (o, where(o), img[o], a.board.upper(), want))
			bad += 1
		img[o] = keep_value(e["io2"], e["io3"], a.keep)
	if bad:
		print("%d of %d byte(s) are not what an %s dump has there; not "
		    "written (another PROM version, or not an %s dump?)" % (bad,
		    len(d), a.board.upper(), a.board.upper()))
		return 1
	open(a.output, "wb").write(img)
	print("%s: %d byte(s) normalized (%s), crc32 %08x" % (a.output,
	    len(d), a.keep, zlib.crc32(img) & 0xffffffff))
	return 0


def cmd_join(a):
	out = bytearray()
	for p in a.proms:
		d = open(p, "rb").read()
		if len(d) != CHIP:
			sys.exit("%s is %d bytes, not %d" % (p, len(d), CHIP))
		out += d
	open(a.output, "wb").write(out)
	print("%s: %d bytes" % (a.output, len(out)))
	return 0


def main():
	p = argparse.ArgumentParser(description="IO2/IO3 boot monitor PROM "
	    "images for GXemul's ip15")
	sub = p.add_subparsers(dest="cmd", required=True)
	s = sub.add_parser("check", help="check an image like the CPU PROM")
	s.add_argument("image")
	s.set_defaults(f=cmd_check)
	s = sub.add_parser("diff", help="compare an IO2 and an IO3 dump")
	s.add_argument("io2")
	s.add_argument("io3")
	s.add_argument("-o", "--output", help="write a normalized image")
	s.add_argument("--diffs", help="save the differences (JSON)")
	s.add_argument("--keep", choices=("and", "or", "io2", "io3"),
	    default="and")
	s.set_defaults(f=cmd_diff)
	s = sub.add_parser("normalize", help="normalize one dump")
	s.add_argument("dump")
	s.add_argument("--board", choices=("io2", "io3"), required=True)
	s.add_argument("--diffs", required=True, help="from diff --diffs")
	s.add_argument("-o", "--output", required=True)
	s.add_argument("--keep", choices=("and", "or", "io2", "io3"),
	    default="and")
	s.set_defaults(f=cmd_normalize)
	s = sub.add_parser("join", help="four PROM dumps into one image")
	s.add_argument("proms", nargs=4)
	s.add_argument("-o", "--output", required=True)
	s.set_defaults(f=cmd_join)
	a = p.parse_args()
	return a.f(a)


if __name__ == "__main__":
	sys.exit(main())
