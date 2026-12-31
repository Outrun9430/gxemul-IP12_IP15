# GXemul for SGI IRIS: 4D/20, 4D/35 and POWER Series

This is a fork of [GXemul](https://github.com/rpajarola/gxemul) 1.0.36 that adds
emulation of early SGI IRIS workstations and servers. It runs their real PROMs and
boots IRIX 3.3.2 unmodified:

- **IP6, Personal IRIS 4D/20**: R2000A, GR1 graphics, Ethernet; IRIX 3.3.2 and 4.0.5
  with their window systems.
- **IP12, Personal IRIS 4D/30 and 4D/35**: R3000, GR1 graphics up to the 4Sight
  graphical login (Alias 3.1 runs), Ethernet, and DSP56001 audio.
- **IP15, POWER Series 4D/420 and 4D/440**: 2 or 4 CPUs (1 to 8 in the
  configuration), both SCSI controllers, Ethernet, and the GT graphics' textport and
  4Sight, with part of the GL drawn at a high level.

Everything else GXemul emulates is still here; see the upstream [README](README) and
the [documentation](doc/index.html).

## Machines

Detailed notes, configurations and known problems: [doc/machine_sgi_ip6.html](doc/machine_sgi_ip6.html)
(4D/20), [IP12.md](IP12.md) (4D/35) and [IP15.md](IP15.md) (POWER Series).

### IP6: Personal IRIS 4D/20 (`"model": "ip6"`)

| Part | Status |
|---|---|
| Real PROM (4D1-3.1 Rev C), power-on tests | Works (no PROM emulation; needs a PROM image) |
| IRIX 3.3.2, IRIX 4.0.5 (X, 4Dwm, IRIS GL demos) | Works |
| WD33C93 SCSI: disks and QIC-150 tape | Works |
| AMD 7990 (LANCE) Ethernet | Works |
| DUARTs: serial ports, keyboard, mouse | Works |
| GR1 graphics (HQ1 runs the loaded microcode) | Works |
| Turbo option, antialiased lines and zoom, VME bus, audio | Not emulated |

### IP12: Personal IRIS 4D/35 (`"model": "ip12"`)

| Part | Status |
|---|---|
| Real PROM (070-8086-002, 4.0.1 Rev C): diagnostics, menu, command monitor | Works |
| IRIX 3.3.2 to the 4Sight graphical login | Works |
| SCSI disk and tape (WD33C93, HPC1 DMA), NVRAM, EEPROM, timers | Works |
| Keyboard and mouse (Z85C30) | Works |
| GR1 graphics with DMA: 4Sight, window manager, Alias 3.1 | Works |
| SEEQ 8003 Ethernet: ping, telnet, SMTP, file transfer | Works |
| DSP56001 audio: playback and recording, 8 to 48 kHz, through SDL2 | Works |
| Digital (AES) audio input: always locked, fed from `GXEMUL_AUDIO_IN` (opt-in) | Works |
| Data cache contents (the PROM cache test passes) | Works |

### IP15: POWER Series 4D/420, 4D/440 (`"model": "ip15"`)

| Part | Status |
|---|---|
| Real CPU board PROM (Version 4.0 IP7 OPT): all power-on diagnostics by default (`GXEMUL_IP15_SWITCHES=0x84` gives the old NODIAG fast boot), MP debugger | Works |
| Memory: the PROM sizes all of it (32 MB in the example configuration; at most 256 MB) | Works |
| IO3 boot monitor PROMs | Replaced by a sash image from `experiments/sgi_ip15_mkioprom.py` (real dumps untried) |
| IRIX 3.3.2, multi-user, serial console | Works |
| Multiprocessing: 2 CPUs (4D/420) and 4 CPUs (4D/440), `mpadmin`, `runon` | Works |
| Both WD33C93A SCSI controllers, IO3 DMA mapper | Works |
| LANCE Ethernet on the IO3: ping, telnet, data transfer | Works |
| SBCC, IO3 interrupts, 8254 timers, lock array, NVRAM and clock, DUARTs | Works |
| GT textport (80×40 on 1280×1024) for the PROM, sash and IRIX | Works |
| 4Sight and the GL, drawn at a high level | Partial: desktop, shells, menus, popup and overlay planes; demos such as Cube, Insect, Jello, Flip Logo, ButtonFly, Arena, Flight, newave, sview, snoop and ipaint run. Antialiased lines and points and blending work, with the exact coverage rule partly inferred; so does depth cueing. Shading follows the GT's own rules (`shademodel()` counts for meshes only) |
| IRIX 5.3's X desktop and GL programs on the GT | Works, drawn the same way: login, desktop, menus, windows, `jot`, `showcase`, buttonfly, bongo, screen blanking |
| GL lighting: specular highlights, local lights with attenuation, local viewer, `lmcolor()` | Works in RGB mode and in colour map mode (there with infinite lights), for text too |
| Pixel, z-buffer and overlay plane reads, drawing into z (`zdraw()`), z-tested text, image transfers (`lrectwrite()`, `writepixels()`, `writeRGB()`, rectcopy) with `rectzoom()`, `mapcolor` recolouring | Works; `feedback()` with its record layout partly inferred; some other readbacks are missing |
| 8254 CPU speed timing: 40 MHz on every CPU, also after a reboot from IRIX | Works |
| VGX graphics instead of the GT (`"graphics": "vgx"`; needs a disk with the VGX's files) | Partial: textport, 4Sight, GL demos, textures, IRIX 5.3's X desktop and OpenGL, drawn at a high level; not compared with a real VGX |
| VME boards (bus is empty), the GT's and VGX's own processors | Not emulated |
| Data cache contents (the PROM data cache tests pass) | Works |
| Instruction cache contents (the PROM I-cache test passes) | Works |

## Download

Windows x86-64 builds are on the [latest release](https://github.com/Outrun9430/gxemul-IP12_IP15/releases/latest):
unpack `gxemul-rp-<version>-windows-x86_64.zip` and run `gxemul.exe` (it comes with
`SDL2.dll`, `IP12.md` and `IP15.md`).

Release tags are `v<upstream GXemul version>-sgi.N`: `1.0.36` is the GXemul release
the fork is based on and `N` counts the fork's releases, which cover the IP6, IP12 and
IP15 together. They follow the older `v1.0.36-ip12…` and `v1.0.36-ip15…` tags; the
newest is on the [releases page](https://github.com/Outrun9430/gxemul-IP12_IP15/releases).
`gxemul` reports the tag without the `v` as its version. Each release's notes on GitHub
list what changed in it.

## Get IRIX running

GXemul does not include SGI's PROMs or IRIX. Ready-to-boot IRIX 3.3.2 disk images,
PROM images and machine configurations are collected in
[Outrun9430/alias31-irix-rescue](https://github.com/Outrun9430/alias31-irix-rescue)
(the 4D/20 and the 4D/35 with Alias 3.1, and a POWER Series 4D/420 and 4D/440 package).

Then run `gxemul machine.json`. Example configurations, and how the disks were
installed, are in [IP12.md](IP12.md) and [IP15.md](IP15.md).

## Build from source

**Windows** (how the releases are built), in an [MSYS2](https://www.msys2.org) UCRT64
shell with gcc, make and SDL2 for UCRT64:

```
pacman -S make mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-sdl2-compat
SDL2_CONFIG=/ucrt64/bin/sdl2-config GXEMUL_VERSION=1.0.36-sgi.13 \
  CC=gcc CC_FOR_BUILD=gcc ./configure
make
```

This builds `gxemul.exe` in the top folder; it needs `SDL2.dll` next to it or on
`PATH`. `packaging/release.sh TAG PREV_ZIP [OUTDIR]` does the same from a clean
checkout of a tag and packs a release zip, using the previous release's zip as the
template; it creates no tags and pushes nothing. `packaging/build-win.sh` builds a zip
with the official SDL2 mingw build instead (see [packaging/README.md](packaging/README.md)).

**Linux and macOS**: `./configure && make`, with SDL2 for the display (on Debian or
Ubuntu: `build-essential pkg-config libsdl2-dev zlib1g-dev`; on macOS with Homebrew:
`pkgconf sdl2`). This is the upstream build, as documented in
[packaging/README.md](packaging/README.md); the SGI machines are developed and tested on
Windows only.

## Testing

`experiments/sgi_regress.py` boots a copy of an IRIX disk headless (the source image is
only read) and checks hinv, `awk`, `bc`, ping and telnet through GXemul's NAT, then the
graphics console (4Sight's login on the 4D/35, the GT textport on the POWER Series):

```
python experiments/sgi_regress.py --machine ip15 path/to/gxemul.exe irix-ip15.img --firmware FW --scratch WORK
python experiments/sgi_regress.py --machine ip12 path/to/gxemul.exe irix35.img --firmware FW --scratch WORK
python experiments/sgi_regress.py --machine ip6  path/to/gxemul.exe irix.img --firmware FW --scratch WORK
```

`FW` holds the PROM and NVRAM images; which ones each machine needs, and the options
(`--cpus`, `--no-display`, `--port`), are described in the "Regression test" sections of
[IP12.md](IP12.md) and [IP15.md](IP15.md).

After a run where every check passed, the script deletes what it made in `WORK` (the disk
copies, logs and screenshots), and `WORK` itself if it created it. After a failed or
interrupted run it keeps them for debugging; `--clean-on-fail` deletes them anyway and
`--keep` always keeps them. Before booting, it checks that its ports (`--port` to
`--port`+19) are free, and fails at once, naming the port, if one is taken.

## Credits

GXemul is Anders Gavare's emulator, continued in
[rpajarola/gxemul](https://github.com/rpajarola/gxemul), on which this fork is based
(the [upstream README](README) and [HISTORY](HISTORY) describe that work). Like it, this
fork relies on today's availability of installation media, real ROM dumps,
documentation, fast host machines, and coding assistance through AI. The SGI machine
code is in `src/devices/dev_sgi_ip6.c`, `dev_sgi_ip12.c`, `dev_sgi_ip15.c`,
`dev_sgi_gr1.c`, `dev_sgi_gm.c`, `dev_sgi_gt.c`, `dsp56k.c` and
`src/machines/machine_sgi.c`; [IP12.md](IP12.md) and [IP15.md](IP15.md) list the rest.

License: see [LICENSE](LICENSE).
