# Makes a boot image for the IO3 board's monitor PROMs of an emulated
# POWER Series (GXemul's ip15 model) from a standalone ECOFF program, such as
# sash.IP7 from an IRIX 3.3.2 4D1 distribution (stand/sash.IP7).
#
# usage: python sgi_ip15_mkioprom.py PROGRAM OUTPUT.bin [ARG ...]
#
# ARGs are the program's arguments (argv[1] on; argv[0] is "sash").  sash
# loads and starts its first argument, so "dksc(0,1,0)unix" boots IRIX from
# the disk at SCSI ID 1 at power-on; without one, it gives its prompt.
#
# The CPU board's PROM copies the 256 KB of the IO3's PROMs to 0xb0600000,
# checks that they start with 8 jumps (j 0x?060xxxx, then a 0 word), and
# starts the first.  Here, the jumps go to a loader that copies the
# program's sections (and zeroes its bss) where it is linked, and jumps to
# its entry point, with a stack below 0xb0600000.  The output is that 256 KB, in order; the emulator
# lays it out in the PROMs as the board has them.
import struct, sys

SIZE = 0x40000
BASE = 0xb0600000
LOADER = 0x40
TABLE = 0x100          # (destination, source offset or -1 = zeroes, length)
ENTRY = 0xfc           # the program's entry point
ARGC = 0xf8            # its argc; argv is at ARGV, and the strings after it
ARGV = 0x200
ENVP = 0x1f0           # an empty environment
PAYLOAD = 0x400

R = {n: i for i, n in enumerate(
    'zero at v0 v1 a0 a1 a2 a3 t0 t1 t2 t3 t4 t5 t6 t7 s0 s1 s2 s3 s4 s5 s6 s7 '
    't8 t9 k0 k1 gp sp fp ra'.split())}

def i_type(op, rs, rt, imm):
    return (op << 26) | (R[rs] << 21) | (R[rt] << 16) | (imm & 0xffff)

def r_type(funct, rs='zero', rt='zero', rd='zero'):
    return (R[rs] << 21) | (R[rt] << 16) | (R[rd] << 11) | funct

def lui(rt, imm): return i_type(15, 'zero', rt, imm)
def addiu(rt, rs, imm): return i_type(9, rs, rt, imm)
def lw(rt, off, rs): return i_type(35, rs, rt, off)
def sw(rt, off, rs): return i_type(43, rs, rt, off)
def addu(rd, rs, rt): return r_type(0x21, rs, rt, rd)
def jr(rs): return r_type(0x08, rs)
NOP = 0

def assemble():
    """The loader; branches are resolved from labels."""
    prog = [
        ('', lui('t0', BASE >> 16)),
        ('', addiu('t1', 't0', TABLE)),
        # A stack under the copy of the PROMs, away from where programs
        # load (the PROM's is in the first 128 KB):
        ('', addiu('sp', 't0', -64)),
        ('loop', lw('t2', 0, 't1')),
        ('', lw('t3', 4, 't1')),
        ('', lw('t4', 8, 't1')),
        ('', ('beq', 't4', 'zero', 'done')),
        ('', addiu('t1', 't1', 12)),
        ('', addiu('at', 'zero', -1)),
        ('', ('beq', 't3', 'at', 'zero_loop')),
        ('', addu('t3', 't3', 't0')),
        ('copy', lw('t5', 0, 't3')),
        ('', addiu('t3', 't3', 4)),
        ('', sw('t5', 0, 't2')),
        ('', addiu('t4', 't4', -4)),
        ('', ('bgtz', 't4', 'zero', 'copy')),
        ('', addiu('t2', 't2', 4)),
        ('', ('beq', 'zero', 'zero', 'loop')),
        ('', NOP),
        ('zero_loop', sw('zero', 0, 't2')),
        ('', addiu('t4', 't4', -4)),
        ('', ('bgtz', 't4', 'zero', 'zero_loop')),
        ('', addiu('t2', 't2', 4)),
        ('', ('beq', 'zero', 'zero', 'loop')),
        ('', NOP),
        ('done', lw('t5', ENTRY, 't0')),
        ('', lw('a0', ARGC, 't0')),
        ('', addiu('a1', 't0', ARGV)),
        ('', addiu('a2', 't0', ENVP)),
        ('', jr('t5')),
        ('', NOP),
    ]
    labels = {l: i for i, (l, _) in enumerate(prog) if l}
    words = []
    for i, (_, w) in enumerate(prog):
        if isinstance(w, tuple):
            op, rs, rt, target = w
            off = labels[target] - (i + 1)
            w = i_type({'beq': 4, 'bgtz': 7}[op], rs, rt, off)
        words.append(w)
    return words

def sections(b):
    if struct.unpack('>H', b[0:2])[0] not in (0x160, 0x162):
        sys.exit('not a big-endian MIPS ECOFF file')
    nscns = struct.unpack('>H', b[2:4])[0]
    opthdr = struct.unpack('>H', b[16:18])[0]
    entry = struct.unpack('>I', b[20 + 16:20 + 20])[0]
    out = []
    o = 20 + opthdr
    for i in range(nscns):
        name = b[o:o + 8].rstrip(b'\0').decode()
        paddr, vaddr, size, scnptr = struct.unpack('>IIII', b[o + 8:o + 24])
        out.append((name, vaddr, size, scnptr))
        o += 40
    return entry, out

def main():
    b = open(sys.argv[1], 'rb').read()
    entry, secs = sections(b)
    img = bytearray(SIZE)
    for j in range(8):
        target = BASE + LOADER
        struct.pack_into('>II', img, j * 8,
                         0x08000000 | ((target & 0x0fffffff) >> 2), 0)
    for k, w in enumerate(assemble()):
        struct.pack_into('>I', img, LOADER + 4 * k, w)
    assert LOADER + 4 * len(assemble()) <= ENTRY
    struct.pack_into('>I', img, ENTRY, entry)

    args = ['sash'] + sys.argv[3:]
    struct.pack_into('>I', img, ARGC, len(args))
    strs = ARGV + 4 * (len(args) + 1)
    for k, a in enumerate(args):
        struct.pack_into('>I', img, ARGV + 4 * k, BASE + strs)
        img[strs:strs + len(a)] = a.encode()
        strs += len(a) + 1
    if strs > PAYLOAD:
        sys.exit('the arguments are too long')

    table, pos = [], PAYLOAD
    for name, vaddr, size, scnptr in secs:
        if size == 0:
            continue
        n = (size + 3) & ~3
        if name in ('.bss', '.sbss') or scnptr == 0:
            table.append((vaddr, 0xffffffff, n))
            continue
        if pos + n > SIZE:
            sys.exit('%s does not fit in the PROMs' % sys.argv[1])
        img[pos:pos + size] = b[scnptr:scnptr + size]
        table.append((vaddr, pos, n))
        pos += n
    if TABLE + 12 * (len(table) + 1) > ENVP:
        sys.exit('too many sections')
    for k, t in enumerate(table + [(0, 0, 0)]):
        struct.pack_into('>III', img, TABLE + 12 * k, *t)
    open(sys.argv[2], 'wb').write(img)
    for name, vaddr, size, scnptr in secs:
        print('%-8s %08x %6x' % (name, vaddr, size))
    print('entry %08x, %d of %d bytes used' % (entry, pos, SIZE))

main()
