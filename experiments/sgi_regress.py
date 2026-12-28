#!/usr/bin/env python3
#
#  sgi_regress.py: boot/regression test for GXemul's SGI machines with IRIX:
#  ip15 (POWER Series), ip12 (Personal IRIS 4D/35) and ip6 (4D/20).
#  See "Regression test" in IP15.md and IP12.md.
#
#  usage: python sgi_regress.py --machine ip15|ip12|ip6 GXEMUL.EXE DISK.IMG [options]
#  (sgi_ip15_regress.py is this with --machine ip15.)
#
#  Each run copies DISK.IMG to a scratch folder (the source image is never
#  written), boots it headless with GXemul's control socket, answers the PROM
#  menu ("Option?" -> 1) and lboot's reconfiguration question (n), logs in as
#  root on the serial console and checks hinv (CPUs, FPU, memory), awk, bc, a
#  ping of the NAT gateway and a telnet login from the host through a NAT port
#  forward (on ip6 only if /etc/hosts has the NAT address), and on ip15
#  mpadmin -s, for each of --cpus.  Then, unless --no-display, it boots once
#  with the display: on ip15 it waits for the GT textport's login prompt (read
#  from a screendump with the textport font), on ip12 for 4Sight's graphical
#  login (recognised by its colours, and its pandora process); it saves a PNG
#  and checks hinv's graphics line through telnet.
#
#  It prints one PASS/FAIL/SKIP line per check and a summary, and exits with 1
#  if any check failed.  With one CPU, a telnet login that lost its prompt to a
#  race in IRIX is tried once more: a RETRY line, and again in the summary.
#  Every wait has a timeout.  It only stops the emulator processes that it
#  started itself (by their process handle).
#
#  After a run where every check passed it deletes what it made in the
#  scratch folder (the disk copies, logs, the PNG), and the folder itself if
#  it made it.  After a failed or interrupted run (Ctrl-C) it keeps them, for
#  debugging, unless --clean-on-fail; --keep keeps them always.  It never
#  deletes anything else: each item is first moved into a trash folder inside
#  the scratch folder (.sgi-regress-trash, with Ctrl-C held off), then that is
#  deleted; a delete that is interrupted leaves only the trash folder, which
#  the next run with that scratch folder removes.  (A file that stays locked,
#  for example by a virus scanner, is kept and reported.)
#
#  Before it starts an emulator it checks that every port it will use (the
#  control ports PORT.. and NAT forward ports PORT+10.., see --port) is free,
#  and fails at once, naming the port, if one is not.
#
#  The firmware folder (--firmware) holds, per machine:
#    ip15: ip15prom.bin, nvram-ip15.bin, ioprom-boot.bin; for the display
#          ioprom-gfx.bin (made with "console=g"), optionally nvram-ip15-gfx.bin
#    ip12: ip12prom.bin, nvram-ip12.net.bin (serial console); for the display
#          nvram-ip12.gfx.bin (console=g)
#    ip6:  ip6prom.bin, nvram-ip6.net.bin (serial console)
#  SDL2.dll is taken from next to the executable or from the firmware folder.
#

import argparse, json, os, re, shutil, signal, socket, struct, subprocess, sys
import threading, time, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
FONT_C = os.path.join(HERE, "..", "src", "devices", "fonts", "font8x16.c")

results = []		# (name, ok, detail); ok None = skipped
retries = []		# the runs whose telnet login needed a second try
logf = None

#  The machines.  "console": the serial console's name in the control
#  socket's console list (None: the default one).
PROFILES = {
    "ip15": {
	"model": "ip15", "memory_mb": 32, "cpus": "1,2,4", "rom": "ip15prom.bin",
	"nvram": "nvram-ip15.bin", "slot": "ioprom-boot.bin",
	"gfx_nvram": "nvram-ip15-gfx.bin", "gfx_nvram_optional": True,
	"gfx_slot": "ioprom-gfx.bin", "display": "textport",
	"mac": "08:00:69:3d:a9:5b", "cpu": "IP7", "mpadmin": True,
	"console": None, "net": "always", "graphics": r"\bGT\b",
    },
    "ip12": {
	"model": "ip12", "memory_mb": 16, "cpus": "1", "rom": "ip12prom.bin",
	"nvram": "nvram-ip12.net.bin", "slot": None,
	"gfx_nvram": "nvram-ip12.gfx.bin", "gfx_nvram_optional": False,
	"gfx_slot": None, "display": "4sight",
	"mac": "08:00:69:17:fe:a6", "cpu": "IP12", "mpadmin": False,
	"console": "serial port 1", "net": "always", "graphics": r"GR1|[Gg]raphics",
    },
    "ip6": {
	"model": "ip6", "memory_mb": 16, "cpus": "1", "rom": "ip6prom.bin",
	"nvram": "nvram-ip6.net.bin", "slot": None,
	"gfx_nvram": None, "display": None,
	"mac": "08:00:69:86:72:d1", "cpu": "IP6", "mpadmin": False,
	"console": "serial port 1", "net": "if-configured", "graphics": None,
    },
}


def log(s):
	if logf:
		logf.write(s + "\n")
		logf.flush()


def check(name, ok, detail=""):
	detail = re.sub(r"[^\x20-\x7e]", "", detail).strip()
	results.append((name, ok, detail))
	line = "%s  %s%s" % ("SKIP" if ok is None else
	    "PASS" if ok else "FAIL", name,
	    ("  (" + detail + ")") if detail else "")
	print(line, flush=True)
	log(line)
	return ok


class Fail(Exception):
	pass


class LostPrompt(Fail):
	"""telnet: the greeting came, but login's prompt did not."""


# ---------------------------------------------------------------------------
#  The emulator and its control socket

class Emu:
	def __init__(self, exe, cfg, rundir, port, dllpath, console=None):
		self.port = port
		env = dict(os.environ)
		if dllpath:
			env["PATH"] = dllpath + os.pathsep + env.get("PATH", "")
		self.logname = os.path.join(rundir, "gxemul.log")
		self.out = open(self.logname, "wb")
		#  (On Windows in a process group of its own, so that a Ctrl-C
		#  reaches only this script, which then stops the emulator.)
		self.proc = subprocess.Popen([exe, "-q", "--control",
		    "tcp:%d" % port, "-v", cfg], cwd=rundir, env=env,
		    stdin=subprocess.DEVNULL, stdout=self.out,
		    stderr=subprocess.STDOUT,
		    creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0))
		log("started pid %d: %s %s" % (self.proc.pid, exe, cfg))
		self.sock = None
		try:
			self.connect(port, console)
		except BaseException:
			self.stop()		# (gone before its folder is deleted)
			raise

	def connect(self, port, console):
		end = time.time() + 60
		while time.time() < end:
			if self.proc.poll() is not None:
				raise Fail("gxemul exited at start (see %s)" %
				    self.logname)
			try:
				self.sock = socket.create_connection(
				    ("127.0.0.1", port), timeout=5)
				break
			except OSError:
				time.sleep(0.5)
		if self.sock is None:
			raise Fail("no control socket on port %d" % port)
		self.sock.settimeout(None)
		self.f = self.sock.makefile("rwb")
		self.lock = threading.Lock()
		self.consoles = self.req({"cmd": "hello"})["result"].get(
		    "consoles", [])
		self.con = self.console_id(console) if console else None
		if console and self.con is None:
			raise Fail("no console named %r" % console)

	def send(self, o):
		self.f.write((json.dumps(o) + "\n").encode())
		self.f.flush()

	def readmsg(self, deadline):
		#  The emulator answers or sends an event; a dead emulator or a
		#  stuck socket must not hang the test.
		self.sock.settimeout(max(1, deadline - time.time()))
		try:
			line = self.f.readline()
		except socket.timeout:
			raise Fail("control socket timed out")
		if not line:
			raise Fail("control socket closed (emulator died?)")
		return json.loads(line)

	def req(self, o, tmo=60):
		self.send(o)
		end = time.time() + tmo
		while True:
			m = self.readmsg(end)
			if "event" not in m:
				return m

	def wait_stop(self, tmo):
		end = time.time() + tmo
		while True:
			m = self.readmsg(end)
			if m.get("event") in ("stopped", "exited"):
				return m

	def console_id(self, name):
		for c in self.consoles:
			if c.get("name") == name:
				return c["id"]
		return None

	def read_console(self, since):
		r = {"cmd": "console_read", "since": since, "max": 4000000}
		if self.con:
			r["console"] = self.con
		r = self.req(r)
		return r["result"]["data"].replace("\r", "")

	def run_until(self, patterns, inp=None, tmo=600):
		"""Runs until one of the patterns appears on the serial
		console; returns (matched, output since the start)."""
		c = {"pattern": patterns}
		if self.con:
			c["console"] = self.con
		if inp:
			c["input"] = inp
		r = self.req({"cmd": "run_until", "console": c,
		    "timeout_ms": int(tmo * 1000)})
		if not r.get("ok"):
			raise Fail("run_until: %s" % r)
		off = r["result"].get("console_offset", 0)
		e = self.wait_stop(tmo + 60)
		out = self.read_console(off)
		log(out)
		if e.get("event") == "exited":
			raise Fail("emulator exited")
		return (e.get("match") if e.get("condition") == "console"
		    else None), out

	def run_for(self, seconds):
		self.req({"cmd": "run_until", "timeout_ms": int(seconds * 1000)})
		self.wait_stop(seconds + 60)

	def run_while(self, fn, tmo):
		"""Lets the guest run while fn() runs in a thread (talking to
		it over the network); stops it when fn returns or after tmo."""
		box = {}

		def t():
			try:
				box["r"] = fn()
			except Exception as ex:
				box["e"] = ex
		th = threading.Thread(target=t, daemon=True)
		r = self.req({"cmd": "run_until", "timeout_ms": int(tmo * 1000)})
		th.start()
		th.join(tmo + 5)
		if th.is_alive() or "r" in box or "e" in box:
			self.send({"cmd": "pause"})
		#  Read the stop event and the pause's answer, in either order:
		end = time.time() + 60
		got_ev = got_ans = False
		while not (got_ev and got_ans):
			m = self.readmsg(end)
			if m.get("event") in ("stopped", "exited"):
				got_ev = True
			elif "event" not in m:
				got_ans = True
		if "e" in box:
			raise box["e"]
		return box.get("r")

	def type_cmd(self, cmd, tmo=120):
		"""Types a shell command at the root prompt, returns its output
		(up to an end marker that the shell echoes)."""
		tag = "END%05d" % (int(time.time() * 1000) % 100000)
		line = cmd + "; echo " + tag[:3] + "''" + tag[3:] + "\r"
		#  The serial input buffer is small: type long lines in pieces.
		chunks = [line[i:i + 32] for i in range(0, len(line), 32)]
		for ch in chunks[:-1]:
			self.run_until([ch[-6:]], ch, 30)
		m, out = self.run_until([tag], chunks[-1], tmo)
		if m is None:
			raise Fail("command timed out: %s" % cmd)
		#  Drop the rest of the echoed command line:
		out = out[out.find("\n") + 1:]
		return out[:out.rfind(tag)]

	def screendump(self, path):
		r = self.req({"cmd": "screendump",
		    "file": os.path.abspath(path).replace(os.sep, "/")})
		return r.get("ok"), r

	def stop(self):
		#  (A Ctrl-C now would leave the emulator running.)
		try:
			old = signal.signal(signal.SIGINT, signal.SIG_IGN)
		except ValueError:		# (not the main thread)
			old = None
		try:
			self.stop2()
		finally:
			if old is not None:
				signal.signal(signal.SIGINT, old)

	def stop2(self):
		try:
			if self.sock is not None:
				self.sock.settimeout(10)
				self.send({"cmd": "quit"})
				self.proc.wait(15)
		except Exception:
			pass
		if self.proc.poll() is None:
			log("killing pid %d" % self.proc.pid)
			self.proc.kill()
			try:
				self.proc.wait(15)
			except Exception:
				pass
		try:
			if self.sock is not None:
				self.sock.close()
		except Exception:
			pass
		self.out.close()


# ---------------------------------------------------------------------------
#  Booting and logging in

def boot_serial(emu, tmo):
	"""Boots to the serial login prompt, answering lboot's
	reconfiguration question with n."""
	end = time.time() + tmo
	while time.time() < end:
		m, out = emu.run_until(["login:", "(y or n)", "Option?"],
		    tmo=max(10, end - time.time()))
		if m == "Option?":
			log("starting the system from the PROM menu")
			emu.run_until(["\n"], "1\r", 30)
			continue
		if m == "(y or n)":
			log("answering n to the reconfiguration question")
			emu.run_until(["\n"], "n\r", 30)
			continue
		return m == "login:"
	return False


def login_serial(emu):
	m, out = emu.run_until(["TERM", "# "], "root\r", 120)
	if m == "TERM":
		m, out = emu.run_until(["# "], "vt100\r", 120)
	return m == "# "


# ---------------------------------------------------------------------------
#  Telnet from the host

#  IRIX's telnetd and login race: telnetd starts login on a pty, and only then
#  sets the pty to packet mode (TIOCPKT).  If login gets the CPU first and has
#  written "login: " by then, telnetd takes the "l" for packet mode's control
#  byte: "ogin: " arrives, or nothing.  Which of them runs first depends on the
#  clock ticks that telnetd was charged with before.  Mostly these are too few
#  on the emulator, but not if the host is busy; with only 12.5 million
#  instructions a second (a 4D/20's clock rate), most logins lose the prompt.
#  If nothing arrives, login gives up after 60 seconds.  A connection that is
#  closed much sooner has another reason, and is a failure.
#  So with one CPU a login that failed in just this way is tried once more,
#  and that is reported.  Not with more CPUs: there it was the emulator's
#  fault once (too long turns of the CPUs), and should show.

LOGIN_GIVES_UP = 45	# seconds; 60, less some for a slow guest clock

def telnet_run(port, cmd, tmo=120):
	"""Logs in as root through the NAT forward, runs cmd, returns its
	output (or raises)."""
	s = socket.create_connection(("127.0.0.1", port), timeout=30)
	buf = bytearray()
	start = time.time()
	end = start + tmo

	def recv_until(pats):
		while time.time() < end:
			s.settimeout(1)
			try:
				b = s.recv(65536)
			except socket.timeout:
				continue
			if not b:
				if pats == ["login:"] and b"IRIX" in buf and \
				    time.time() - start >= LOGIN_GIVES_UP:
					raise LostPrompt("telnet connection "
					    "closed, no login prompt")
				raise Fail("telnet connection closed")
			i = 0
			while i < len(b):
				if b[i] == 255 and i + 2 < len(b) and \
				    b[i + 1] in (251, 252, 253, 254):
					if b[i + 1] in (251, 253):
						s.sendall(bytes([255,
						    252 if b[i + 1] == 253
						    else 254, b[i + 2]]))
					i += 3
					continue
				buf.append(b[i])
				i += 1
			t = buf.decode("latin-1")
			for p in pats:
				if p in t:
					return p
			if pats == ["login:"] and "ogin: " in t:
				raise LostPrompt("telnet login prompt "
				    "without its first byte")
		raise Fail("telnet timed out waiting for %s" % pats)
	try:
		recv_until(["login:"])
		s.sendall(b"root\r\n")
		if recv_until(["TERM", "# "]) == "TERM":
			s.sendall(b"vt100\r\n")
			buf.clear()
			recv_until(["# "])
		buf.clear()
		s.sendall((cmd + "; echo TEL''END\r\n").encode())
		recv_until(["TELEND"])
		t = buf.decode("latin-1").replace("\r", "")
		s.sendall(b"exit\r\n")
		return t
	finally:
		s.close()


def telnet_check(emu, tag, cpus, port, cmd):
	"""telnet_run() while the guest runs; with one CPU, a second try
	after a lost prompt (see above)."""
	def run():
		return emu.run_while(lambda: telnet_run(port, cmd), 180)
	try:
		return run()
	except LostPrompt as ex:
		if cpus != 1:
			raise
		retries.append(tag)
		line = "RETRY %s telnet login (%s; the guest's telnetd/" \
		    "login race)" % (tag, ex)
		print(line, flush=True)
		log(line)
	return run()


# ---------------------------------------------------------------------------
#  Reading the GT textport from a screendump

def png_rgb(path):
	d = open(path, "rb").read()
	if d[:8] != b"\x89PNG\r\n\x1a\n":
		raise Fail("not a PNG")
	pos, idat, w = 8, b"", 0
	while pos < len(d):
		n, t = struct.unpack(">I4s", d[pos:pos + 8])
		c = d[pos + 8:pos + 8 + n]
		if t == b"IHDR":
			w, h, depth, ctype = struct.unpack(">IIBB", c[:10])
			bpp = {2: 3, 6: 4}[ctype]
		elif t == b"IDAT":
			idat += c
		pos += 12 + n
	raw = zlib.decompress(idat)
	stride = w * bpp
	rows, prev, p = [], bytearray(stride), 0
	for y in range(h):
		ft = raw[p]
		line = bytearray(raw[p + 1:p + 1 + stride])
		p += 1 + stride
		for i in range(stride):
			a = line[i - bpp] if i >= bpp else 0
			b = prev[i]
			c = prev[i - bpp] if i >= bpp else 0
			if ft == 1:
				line[i] = (line[i] + a) & 255
			elif ft == 2:
				line[i] = (line[i] + b) & 255
			elif ft == 3:
				line[i] = (line[i] + (a + b) // 2) & 255
			elif ft == 4:
				pa, pb, pc = abs(b - c), abs(a - c), \
				    abs(a + b - 2 * c)
				pr = a if pa <= pb and pa <= pc else \
				    (b if pb <= pc else c)
				line[i] = (line[i] + pr) & 255
		rows.append(line)
		prev = line
	return w, h, bpp, rows


def load_font():
	txt = open(FONT_C).read()
	txt = txt[txt.find("{"):]
	vals = [int(x, 0) for x in re.findall(r"0x[0-9a-fA-F]+|\d+", txt)]
	glyphs = {}
	for ch in range(32, 127):
		g = tuple(vals[ch * 16:ch * 16 + 16])
		glyphs.setdefault(g, chr(ch))
	return glyphs


def textport_text(path):
	"""The 80x40 textport (in the middle of the 1280x1024 screen) as
	text; '?' for cells that are not a plain character."""
	w, h, bpp, rows = png_rgb(path)
	glyphs = load_font()
	x0, y0 = (w - 80 * 8) // 2, (h - 40 * 16) // 2
	lines = []
	for r in range(40):
		s = ""
		for c in range(80):
			cell = []
			for y in range(16):
				row = rows[y0 + r * 16 + y]
				bits = 0
				for x in range(8):
					i = (x0 + c * 8 + x) * bpp
					if row[i] > 0x80:
						bits |= 0x80 >> x
				cell.append(bits)
			cell = tuple(cell)
			if cell in glyphs:
				s += glyphs[cell]
			else:
				inv = tuple(b ^ 0xff for b in cell)
				s += glyphs.get(inv, "?")
		lines.append(s.rstrip())
	return "\n".join(lines)


# ---------------------------------------------------------------------------
#  The runs

def is_4sight_login(path):
	"""4Sight's login screen (pandora): mostly its grey background, the
	light grey login panel, and the pink user name field."""
	w, h, bpp, rows = png_rgb(path)
	n = bg = panel = pink = 0
	for y in range(0, h, 8):
		row = rows[y]
		for x in range(0, w, 8):
			c = tuple(row[x * bpp:x * bpp + 3])
			n += 1
			bg += c == (173, 173, 173)
			panel += c == (224, 224, 224)
			pink += c == (220, 158, 158)
	return bg > n * 0.5 and panel > n * 0.15 and pink > 20


def make_config(a, path, cpus, nvram, slot, fwd, display):
	P = a.profile
	cfg = {
	    "gxemul": 1,
	    "name": "%s regression, %d CPU(s)%s" % (P["model"], cpus,
		", display" if display else ""),
	    "machine": {"type": "sgi", "model": P["model"],
		"memory_mb": P["memory_mb"]},
	    "boot": {"prom_emulation": False, "rom": P["rom"],
		"nvram": nvram},
	    "drives": [{"file": "disk.img", "kind": "disk", "id": 1}],
	    "display": {"enabled": display},
	    "network": {"mac": P["mac"], "nat": {"enabled": True,
		"net": "10.0.0.0/8", "gateway": "10.0.0.254",
		"forwards": ["tcp:127.0.0.1:%d-10.0.0.1:23" % fwd]}},
	}
	if P["model"] == "ip15":
		cfg["machine"]["cpus"] = cpus
		if a.io_board:
			cfg["machine"]["io_board"] = a.io_board
	if slot:
		cfg["slots"] = {"0": slot}
	with open(path, "w") as f:
		json.dump(cfg, f, indent=2)


def prepare(a, name, display):
	"""A fresh run folder with copies of the firmware and the disk;
	returns (folder, nvram file, slot 0 file)."""
	P = a.profile
	rundir = os.path.join(a.scratch, name)
	if not inside(a.scratch, rundir):
		raise Fail("%s is not in the scratch folder" % rundir)
	if inside(rundir, a.disk):
		raise Fail("the disk %s is in the run folder %s, which is "
		    "replaced" % (a.disk, rundir))
	if os.path.isdir(rundir):
		shutil.rmtree(rundir)
	os.makedirs(rundir)
	made(a, rundir)
	fw = a.firmware
	nvram = P["nvram"]
	slot = P["gfx_slot"] if display else P["slot"]
	if display:
		g = P["gfx_nvram"]
		if os.path.exists(os.path.join(fw, g)) or \
		    not P["gfx_nvram_optional"]:
			nvram = g
	for n in [P["rom"], nvram] + ([slot] if slot else []):
		shutil.copy(os.path.join(fw, n), rundir)
	log("copying %s" % a.disk)
	shutil.copyfile(a.disk, os.path.join(rundir, "disk.img"))
	return rundir, nvram, slot


def hinv_checks(tag, P, out, cpus):
	m = re.search(r"(\d+) \d+ MHZ %s Processor" % P["cpu"], out)
	n = int(m.group(1)) if m else 0
	check("%s hinv CPUs" % tag, n == cpus, m.group(0) if m else
	    "no %s processor line" % P["cpu"])
	m = re.search(r"^FPU:.*$", out, re.M)
	check("%s hinv FPU" % tag, m is not None,
	    m.group(0)[:60] if m else "no FPU line")
	m = re.search(r"Main memory size: (\d+) Mbytes", out)
	check("%s hinv memory" % tag, m is not None and
	    int(m.group(1)) == P["memory_mb"],
	    m.group(0) if m else "no memory line")


#  The emulator logs once per run when it met a rare case of the IP15's SCSI
#  interrupts (see scsi_hold() in dev_sgi_ip15.c).  These are shown, but are
#  not checks: which run meets them is chance.

def notes_start(emu, P):
	emu.debuglog = None
	if P["model"] == "ip15":
		emu.debuglog = emu.logname.replace("gxemul.log", "debug.log")
		emu.req({"cmd": "raw", "line": "verbosity sgi_ip15 info"})
		emu.req({"cmd": "raw", "line": "log file " +
		    emu.debuglog.replace("\\", "/")})


def notes(emu):
	if not getattr(emu, "debuglog", None) or \
	    not os.path.exists(emu.debuglog):
		return
	with open(emu.debuglog, errors="replace") as f:
		for l in f:
			if "(logged once)" in l:
				line = "NOTE  " + l.strip()
				print(line, flush=True)
				log(line)


def run_serial(a, cpus, port, fwd):
	P = a.profile
	tag = "%s cpus=%d" % (P["model"], cpus)
	rundir, nvram, slot = prepare(a, "%s-cpus%d" % (P["model"], cpus),
	    False)
	cfg = os.path.join(rundir, "test.json")
	make_config(a, cfg, cpus, nvram, slot, fwd, False)
	print("--- %s (%s)" % (tag, rundir), flush=True)
	t0 = time.time()
	emu = Emu(a.gxemul, cfg, rundir, port, a.dllpath, P["console"])
	try:
		notes_start(emu, P)
		if not check("%s boot to login" % tag,
		    boot_serial(emu, a.boot_timeout),
		    "%d s" % (time.time() - t0)):
			return
		if not check("%s root login" % tag, login_serial(emu)):
			return

		hinv_checks(tag, P, emu.type_cmd("hinv"), cpus)

		if P["mpadmin"]:
			out = emu.type_cmd("mpadmin -s")
			m = re.search(r"^processors:(.*)$", out, re.M)
			procs = m.group(1).split() if m else []
			check("%s mpadmin -s CPUs" % tag, len(procs) == cpus,
			    "processors: %s" % " ".join(procs) if m else
			    " ".join(out.split())[:60])

		out = emu.type_cmd("echo 1 2 | awk '{print $1+$2}'", 60)
		check("%s awk" % tag, out.strip() == "3", repr(out.strip()))

		out = emu.type_cmd("echo 'scale=4; 12345*6789+22/7' | bc", 60)
		check("%s bc" % tag, out.strip() == "83810208.1428",
		    repr(out.strip()))

		if P["net"] == "if-configured":
			out = emu.type_cmd("grep -c '^10\\.0\\.0\\.1[ 	]' "
			    "/etc/hosts", 60)
			if out.strip() in ("", "0"):
				check("%s ping gateway" % tag, None,
				    "no 10.0.0.1 in /etc/hosts")
				check("%s telnet login" % tag, None,
				    "no 10.0.0.1 in /etc/hosts")
				return

		out = emu.type_cmd("/usr/etc/ping -c 3 10.0.0.254", 90)
		m = re.search(r"\d+ packets transmitted, (\d+) packets received",
		    out)
		check("%s ping gateway" % tag, m is not None and
		    int(m.group(1)) > 0, m.group(0) if m else
		    " ".join(out.split())[-60:])

		try:
			out = telnet_check(emu, tag, cpus, fwd,
			    "echo tel''net-ok-`hostname`")
			m = re.search(r"telnet-ok-\w+", out or "")
			check("%s telnet login" % tag, m is not None,
			    m.group(0) if m else "timed out")
		except Fail as ex:
			check("%s telnet login" % tag, False, str(ex))
	except Fail as ex:
		check("%s run" % tag, False, str(ex))
	finally:
		emu.stop()
		notes(emu)


def run_display(a, cpus, port, fwd):
	P = a.profile
	tag = "%s display" % P["model"]
	try:
		rundir, nvram, slot = prepare(a, "%s-display" % P["model"], True)
	except OSError as ex:
		check("%s firmware" % tag, False, str(ex))
		return
	cfg = os.path.join(rundir, "test.json")
	make_config(a, cfg, cpus, nvram, slot, fwd, True)
	print("--- %s (%s)" % (tag, rundir), flush=True)
	png = os.path.join(a.scratch, "%s-screen.png" % P["model"])
	emu = Emu(a.gxemul, cfg, rundir, port, a.dllpath)
	try:
		notes_start(emu, P)
		kb = emu.console_id("SGI keyboard")
		t0, text, found, answered = time.time(), "", False, False
		while time.time() - t0 < a.boot_timeout:
			emu.run_for(15)
			ok, r = emu.screendump(png)
			if ok:
				made(a, png)
			if not ok:
				raise Fail("screendump: %s" % r)
			if P["display"] == "4sight":
				if is_4sight_login(png):
					found = True
					break
				continue
			text = textport_text(png)
			last = [l for l in text.split("\n") if l.strip()]
			last = last[-1] if last else ""
			if "(y or n)" in last and not answered and kb:
				emu.req({"cmd": "console_write", "console": kb,
				    "data": "n\r"})
				answered = True
			if re.search(r"login:\s*$", last):
				found = True
				break
		if text:
			txt = os.path.join(a.scratch, "%s-screen.txt" %
			    P["model"])
			made(a, txt)
			with open(txt, "w") as f:
				f.write(text + "\n")
		check("%s %s login" % (tag, P["display"]), found,
		    "%d s, %s" % (time.time() - t0, png))
		if not found:
			return
		cmd = "hinv"
		if P["display"] == "4sight":
			cmd = "hinv; ps -e | grep pandora"
		try:
			out = telnet_check(emu, tag, cpus, fwd, cmd) or ""
			g = re.search(r"^.*(%s).*$" % P["graphics"], out, re.M)
			check("%s hinv graphics (telnet)" % tag, g is not None,
			    g.group(0).strip()[:60] if g else "no line")
			if P["display"] == "4sight":
				check("%s pandora running (telnet)" % tag,
				    "pandora" in out)
		except Fail as ex:
			check("%s hinv graphics (telnet)" % tag, False, str(ex))
	except Fail as ex:
		check("%s run" % tag, False, str(ex))
	finally:
		emu.stop()
		notes(emu)


# ---------------------------------------------------------------------------
#  The scratch folder

TRASH = ".sgi-regress-trash"


def made(a, path):
	"""Remember a file or folder that this run made in the scratch
	folder (only those are deleted afterwards)."""
	if path not in a.made:
		a.made.append(path)


def inside(folder, path):
	"""True if path is in folder (and not folder itself), links resolved."""
	f, p = os.path.realpath(folder), os.path.realpath(path)
	return p != f and os.path.commonpath([f, p]) == f


def is_link(path):
	"""A symbolic link, or on Windows a junction."""
	return os.path.islink(path) or (hasattr(os.path, "isjunction") and
	    os.path.isjunction(path))


def trash_ok(scratch, trash):
	"""The trash folder is a real folder in the scratch folder."""
	return os.path.isdir(trash) and not is_link(trash) and \
	    inside(scratch, trash)


def remove_trash(scratch):
	trash = os.path.join(scratch, TRASH)
	if trash_ok(scratch, trash):
		shutil.rmtree(trash)


def warn(s):
	print("warning: " + s, flush=True)
	log("warning: " + s)


def move_retry(src, dst, tries=5):
	"""os.replace, retried while the file is locked (a virus scanner, or
	handles not released yet).  (An emulator that IRIX restarted when it
	rebooted is not one this script started, and may hold the folder for
	longer: then the item is kept.)"""
	for k in range(tries):
		try:
			os.replace(src, dst)
			return True
		except PermissionError:
			if k + 1 < tries:
				time.sleep(1)
		except OSError:
			break
	return False


def clean_scratch(a):
	"""Delete what this run made in the scratch folder, and the folder
	if this run made it.  Returns the paths it could not delete."""
	trash = os.path.join(a.scratch, TRASH)
	kept = []
	old = signal.signal(signal.SIGINT, signal.SIG_IGN)
	try:
		os.makedirs(trash, exist_ok=True)
		if not trash_ok(a.scratch, trash):
			warn("%s is a link or not in the scratch folder; "
			    "nothing deleted" % trash)
			return [p for p in a.made if os.path.lexists(p)]
		for i, p in enumerate(a.made):
			if not os.path.lexists(p):
				continue
			if not inside(a.scratch, p) or not move_retry(p,
			    os.path.join(trash, "%d-%s" % (i, os.path.basename(p)))):
				kept.append(p)
	finally:
		signal.signal(signal.SIGINT, old)
	try:
		remove_trash(a.scratch)
	except OSError as ex:
		warn("could not delete all of %s: %s" % (trash, ex))
		kept.append(trash)
	if a.scratch_made and not kept:
		try:
			os.rmdir(a.scratch)	# (only if empty)
		except OSError:
			pass
	return kept


def ports_used(a, cpus_list):
	"""The control and NAT forward ports that the runs will use."""
	ports = []
	for i in range(len(cpus_list)):
		ports += [a.port + i, a.port + 10 + i]
	if not a.no_display and a.profile["display"]:
		ports += [a.port + 9, a.port + 19]
	return sorted(ports)


def port_taken(port):
	"""Something is bound to (or listening on) the local TCP port.  (The
	emulator binds 127.0.0.1 with SO_REUSEADDR, which on Windows succeeds
	beside another listener, which then gets the connections.)"""
	for addr in ("127.0.0.1", "0.0.0.0"):
		s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
		try:
			if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
				s.setsockopt(socket.SOL_SOCKET,
				    socket.SO_EXCLUSIVEADDRUSE, 1)
			s.bind((addr, port))
		except OSError:
			return True
		finally:
			s.close()
	return False


def main(argv=None):
	global logf
	p = argparse.ArgumentParser(description="SGI (ip15, ip12, ip6) "
	    "boot/regression test")
	p.add_argument("gxemul", help="the gxemul executable to test")
	p.add_argument("disk", help="IRIX disk image (only read; copied)")
	p.add_argument("--machine", choices=sorted(PROFILES), default="ip15")
	p.add_argument("--firmware", default=".",
	    help="folder with the PROM, NVRAM and IO PROM files (see the "
	    "header of this script) and SDL2.dll")
	p.add_argument("--scratch", default="sgi-regress",
	    help="work folder (disk copies, logs, the PNG)")
	p.add_argument("--cpus", default=None,
	    help="CPU counts to test, comma-separated (ip15: 1,2,4)")
	p.add_argument("--display-cpus", type=int, default=1)
	p.add_argument("--io-board", choices=["io3", "io2"], default=None,
	    help="ip15: the IO board (default: the emulator's, an IO3)")
	p.add_argument("--no-display", action="store_true")
	p.add_argument("--port", type=int, default=2380,
	    help="first control port; NAT forwards use PORT+10 and up (all "
	    "within PORT..PORT+19; checked to be free before the run)")
	p.add_argument("--boot-timeout", type=int, default=1500)
	p.add_argument("--keep", action="store_true",
	    help="keep the scratch files (disk copies, logs) even after a "
	    "run that passed")
	p.add_argument("--clean-on-fail", action="store_true",
	    help="delete the scratch files after a failed or interrupted "
	    "run too")
	a = p.parse_args(argv)
	a.made = []

	a.profile = P = PROFILES[a.machine]
	if a.cpus is None:
		a.cpus = P["cpus"]
	a.gxemul = os.path.abspath(a.gxemul)
	a.disk = os.path.abspath(a.disk)
	a.firmware = os.path.abspath(a.firmware)
	a.scratch = os.path.abspath(a.scratch)
	a.scratch_made = not os.path.isdir(a.scratch)
	os.makedirs(a.scratch, exist_ok=True)
	try:
		remove_trash(a.scratch)	# (left by an interrupted delete)
	except OSError as ex:
		print("warning: could not delete the old %s: %s" % (TRASH, ex),
		    flush=True)
	a.dllpath = None
	if sys.platform == "win32" and not os.path.exists(os.path.join(
	    os.path.dirname(a.gxemul), "SDL2.dll")) and os.path.exists(
	    os.path.join(a.firmware, "SDL2.dll")):
		a.dllpath = a.firmware
	logname = os.path.join(a.scratch, "regress-%s.log" % a.machine)
	made(a, logname)
	logf = open(logname, "w", encoding="utf-8", errors="replace")
	print("machine: %s\ngxemul:  %s\ndisk:    %s\nlog:     %s" % (
	    a.machine, a.gxemul, a.disk, logf.name), flush=True)
	t0 = time.time()
	cpus_list = [int(x) for x in a.cpus.split(",") if x]
	if P["model"] != "ip15" and cpus_list != [1]:
		p.error("%s has one CPU" % P["model"])
	interrupted = False
	try:
		taken = [x for x in ports_used(a, cpus_list) if port_taken(x)]
		if taken:
			raise Fail("port %s in use (this run uses %s); choose "
			    "another --port" % (", ".join(map(str, taken)),
			    ", ".join(map(str, ports_used(a, cpus_list)))))
		for i, n in enumerate(cpus_list):
			run_serial(a, n, a.port + i, a.port + 10 + i)
		if not a.no_display and P["display"]:
			run_display(a, a.display_cpus, a.port + 9, a.port + 19)
	except (Fail, OSError) as ex:	# (gxemul or a file missing)
		check("%s run" % P["model"], False, str(ex))
	except KeyboardInterrupt:
		interrupted = True
		print("interrupted", flush=True)
		log("interrupted")

	bad = [r for r in results if r[1] is False]
	skipped = [r for r in results if r[1] is None]
	print("=== %s: %d checks, %d passed, %d failed, %d skipped (%d min)%s" % (
	    a.machine, len(results), len(results) - len(bad) - len(skipped),
	    len(bad), len(skipped), (time.time() - t0) / 60,
	    ", interrupted" if interrupted else ""))
	for r in bad:
		print("    FAILED: %s" % r[0])
	for t in retries:
		print("    telnet login tried twice: %s" % t)
	failed = bool(bad or not results or interrupted)

	logf.close()
	logf = None
	if a.keep or (failed and not a.clean_on_fail):
		print("scratch kept: %s" % a.scratch, flush=True)
	else:
		kept = clean_scratch(a)
		if kept:
			print("scratch cleaned, except (could not delete): %s" %
			    ", ".join(kept), flush=True)
		else:
			print("scratch cleaned: %s" % a.scratch, flush=True)
	if interrupted:
		return 130
	return 1 if failed else 0


if __name__ == "__main__":
	sys.exit(main())
