/*
 *  Values that no GL program should send to a VGX, and ends of gselect()
 *  without a start: the emulator (dev_sgi_vgxgl.c) must live through them,
 *  and not write more to the guest than it has.
 *
 *  In IRIX 3.3.2 on ip15 with "graphics": "vgx", from a 4Sight shell or with
 *  4Sight running:
 *
 *	cc -o sgi_vgx_limits sgi_vgx_limits.c -lgl_s -lm -lc_s
 *	./sgi_vgx_limits [read | split | select | sizes | coords | entry |
 *	    surfaces | smooth | loops]
 *
 *  It prints a line for each test, and "end".  The pipe is at 0x1000 in a
 *  GL program: a command is a store to 0x1000 + op, its further words go to
 *  0x1800.
 */
#include <gl.h>
#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/times.h>

#define	OP(op)		(*(volatile unsigned long *) (0x1000 + (op)))
#define	OPF(op)		(*(volatile float *) (0x1000 + (op)))
#define	ARG		(*(volatile unsigned long *) 0x1800)
#define	ARGF		(*(volatile float *) 0x1800)

static long im[512 * 512];
static short sb[600];
static char rb[70000];
extern char *sbrk();
static int bad = 0;

static tri()
{
	static float v[3][2] = { { 10., 10. }, { 200., 20. }, { 50., 200. } };

	bgnpolygon(); v2f(v[0]); v2f(v[1]); v2f(v[2]); endpolygon();
}

static result(name, ok)
char *name; int ok;
{
	finish();
	printf("%s %s\n", ok ? "PASS" : "FAIL", name);
	fflush(stdout);
	if (!ok)
		bad++;
}

/*  Is a plain rectangle still drawn where it should be?  */
static int works()
{
	unsigned long p[4];

	cpack(0); clear();
	cpack(0x00ff8040); rectfi(20, 20, 30, 30);
	lrectread(25, 25, 25, 25, p);
	if ((p[0] & 0xffffff) != 0xff8040)
		return 0;
	lrectread(40, 25, 40, 25, p);
	return (p[0] & 0xffffff) == 0;
}

/*  An IMP program's number out of range; 0x14 is libgl's for RGB  */
static entry()
{
	static unsigned long e[4] = { 0x10000000, 0x7fffff80, 0xf0000000, 0xffffffff };
	int i;

	for (i = 0; i < 4; i++) {
		OPF(0x470) = 1.;
		OP(0x5c8) = e[i]; ARG = 0;
		OP(0x5d0) = e[i]; ARG = 0;
		tri();
		OPF(0x470) = 0.;
		OP(0x6a0) = 0x14; ARG = 0x17;
		OP(0x6a0) = e[i]; ARG = 0;
		tri();
		OP(0x6a0) = 0x14; ARG = 0x17;
	}
	result("entry: lives", 1);
}

/*  The pipe's end of gselect() without a start.  (endselect() itself refuses
    that, so this is a store to the pipe.)  Then gselect() must still work.  */
static ends()
{
	int i, k, n, ok = 1;

	for (k = 1; k <= 200; k += 199) {
		gselect(sb + 8, 500L); initnames(); pushname(1);
		for (i = 0; i < k; i++) {
			loadname(i + 1); rectfi(20, 20, 30, 30);
		}
		n = endselect(sb + 8);
		OPF(0x380) = 0.;
		finish();
		sginap(20);
		OPF(0x650) = 0.;
		finish();
		sginap(20);
		printf("select: %d hits\n", n); fflush(stdout);
		if (n != k)
			ok = 0;
	}
	for (i = 0; i < 600; i++)
		sb[i] = 0x5a5a;
	gselect(sb + 8, 500L); initnames(); pushname(7);
	rectfi(20, 20, 30, 30);
	n = endselect(sb + 8);
	if (n != 1 || sb[8] != 1 || sb[9] != 7 || sb[10] != 0x5a5a ||
	    sb[7] != 0x5a5a)
		ok = 0;
	result("select: ends without a start", ok);
}

static int ticks()
{
	struct tms t;

	return times(&t);
}

/*  Large zooms, points and lines; in 1/100 s (by the guest's clock)  */
static sizes()
{
	int i, t;
	static float p[2] = { 100., 100. }, q[2] = { 200., 150. };

	for (i = 0; i < 512 * 512; i++)
		im[i] = 0x808080;
	t = ticks();
	rectzoom(1000., 1000.); lrectwrite(0, 0, 511, 511, im); rectzoom(1., 1.);
	finish();
	printf("sizes: zoom %d\n", ticks() - t); fflush(stdout); t = ticks();
	OPF(0x3c0) = 30000.;
	bgnpoint(); for (i = 0; i < 40; i++) v2f(p); endpoint();
	OPF(0x3c0) = 1.;
	finish();
	printf("sizes: point %d\n", ticks() - t); fflush(stdout); t = ticks();
	OPF(0x3b8) = 1000000.;
	bgnline(); v2f(p); v2f(q); endline();
	OPF(0x3b8) = 1.;
	finish();
	printf("sizes: line %d\n", ticks() - t); fflush(stdout);
	result("sizes: still draws", works());
}

/*  A viewport that puts everything beyond an int  */
static coords()
{
	static float big[3] = { 1e30, -1e30, 1e10 };
	int i, k;
	static float p[2] = { 100., 100. }, q[2] = { 200., 150. };

	for (i = 0; i < 3; i++)
		for (k = 0; k < 2; k++) {
			OPF(0x240) = 1.;
			ARGF = k ? 0. : big[i]; ARGF = big[i];
			ARGF = k ? big[i] : 0.; ARGF = big[i];
			ARGF = 8388607.; ARGF = 0.;
			tri();
			bgnline(); v2f(p); v2f(q); endline();
			bgnpoint(); v2f(p); endpoint();
		}
	viewport(0, 299, 0, 299);
	ortho2(-0.5, 299.5, -0.5, 299.5);
	result("coords: still draws", works());
}

/*  Is the 128x128 picture of setrd() at b, and nothing around it changed?  */
static int rdok(b)
unsigned char *b;
{
	int i, ok = 1;

	for (i = 0; i < 128 * 128; i++)
		if (b[4 * i + 1] != 0x30 || b[4 * i + 2] != 0x50 ||
		    b[4 * i + 3] != 0x70)
			ok = 0;
	for (i = 1; i < 32; i++)
		if (b[-i] != 0x5a || b[4 * 128 * 128 + i - 1] != 0x5a)
			ok = 0;
	return ok;
}

/*  lrectread() over many pages  */
static rdtest()
{
	int k, ok = 1;

	cpack(0x00305070); clear();
	for (k = 0; k < 8; k += 4) {
		memset(rb, 0x5a, sizeof(rb));
		lrectread(0, 0, 127, 127, rb + 64 + k);
		if (!rdok(rb + 64 + k))
			ok = 0;
	}
	result("read: many pages", ok);
}

/*  The same to addresses that aren't a multiple of 4: pixels lie over the
    ends of pages then.  lrectread() refuses those, so this asks the kernel
    for it as lrectread() does.  An emulator that writes such a pixel to the
    next page in physical memory is only wrong if that isn't the buffer's next
    page, so the buffer's pages are new ones, first used in a mixed order.  */
static split()
{
	int i, k, ok = 1;
	long a[32], x, y;
	char *sp;

	sp = sbrk(21 * 4096);
	sp += -(long) sp & 4095;
	for (i = 0; i < 19; i++)
		sp[i * 7 % 19 * 4096] = 1;
	cpack(0x00305070); clear();
	getorigin(&x, &y);
	for (k = 0; k < 4; k++) {
		lrectread(0, 0, 0, 0, rb);	/*  the modes for reading  */
		memset(sp, 0x5a, 19 * 4096);
		OP(0x610) = 0; ARGF = x - 0.5;
		OP(0x610) = 1; ARGF = y - 0.5;
		OP(0x610) = 2; ARGF = x + 127.5;
		OP(0x610) = 3; ARGF = y + 127.5;
		a[0] = a[5] = (long) (sp + 64 + k);
		a[1] = 128 * 128 * 4;
		a[2] = 1; a[3] = 0xc3; a[4] = 0; a[19] = 2;
		sgigsc(0x86, a);
		i = rdok(sp + 64 + k);
		printf("split: offset %d: %s\n", k, i ? "right" : "wrong");
		if (!i)
			ok = 0;
	}
	result("split: pixels over the ends of pages", ok);
}

/*  NURBS surfaces: a map's orders, points and range, strips and meshes that
    libgl wouldn't send  */
static float nasty[6] = { 1e30, -1e30, 1e-30, 0., 0., 0. };

static map(which, uo, vo, op, npts, x)
int which, uo, vo, op, npts; double x;
{
	int i, k, n = op == 0x410 ? 2 : op == 0x418 ? 3 : op == 0x420 ? 4 : 5;

	OP(0x3e0) = which; ARG = uo; ARG = vo;
	for (i = 0; i < npts; i++) {
		OPF(op) = i & 1 ? x : -x;
		for (k = 1; k < n; k++)
			ARGF = k == 1 ? (i & 2 ? x : -x) : 1.;
	}
}

static range(which, a, b, c, d)
int which; double a, b, c, d;
{
	OP(0x400) = which; ARGF = a; ARGF = b; ARGF = c; ARGF = d;
}

static sstrip(u, v, un, vn, du, n)
double u, v, un, vn, du; int n;
{
	OPF(0x3f0) = u; ARGF = v; ARGF = un; ARGF = vn; ARGF = du; ARG = n;
}

/*  The longest strips on all of the screen, as huge points and lines, and
    smooth but beside the mask.  Without a limit each is minutes of drawing,
    in which the emulator does nothing else (the guest's clock may not show
    it).  */
static hugestrips()
{
	static float p[4][2] = { { 10., 10. }, { 1270., 10. }, { 10., 1010. },
	    { 1270., 1010. } };
	int i, k;

	winposition(0L, 1279L, 0L, 1023L);
	reshapeviewport();
	ortho2(-0.5, 1279.5, -0.5, 1023.5);
	cpack(0x00ffffff);
	OP(0x3e0) = 0; ARG = 2; ARG = 2;
	for (i = 0; i < 4; i++) {
		OPF(0x418) = p[i][0]; ARGF = p[i][1]; ARGF = 0.;
	}
	range(0, 0., 1., 0., 1.);
	for (k = 0; k < 4; k++) {
		if (k == 2) pntsmooth(SMP_ON);	/*  (this sets the size)  */
		OPF(0x3c0) = 30000.; OPF(0x3b8) = 1000000.;
		if (k < 3) OP(0x378) = k == 1 ? 3 : 2;
		else { scrmask(1275, 1279, 0, 1023); OP(0x3d8) = 1; }
		sstrip(0., 1., 1., 0., .001, 1000);
		if (k == 2) pntsmooth(SMP_OFF);
		OP(0x378) = 1; OP(0x3d8) = 0;
		OPF(0x3c0) = 1.; OPF(0x3b8) = 1.;
		finish();
		printf("surfaces: huge strip %d\n", k); fflush(stdout);
	}
	OP(0x3e8) = 0;
	winposition(100L, 399L, 300L, 599L);
	reshapeviewport();
	ortho2(-0.5, 299.5, -0.5, 299.5);
}

static surfaces()
{
	static int o[7] = { 0, 1, 8, 9, 1000, 0x7fffffff, 0x80000000 };
	int i, k, t;

	*(long *) &nasty[4] = 0x7f800000;		/*  infinity  */
	*(long *) &nasty[5] = 0x7fc00001;		/*  not a number  */
	/*  a strip and a mesh without a map at all  */
	OP(0x3e8) = 0;
	sstrip(0., 1., .5, 0., .1, 10);
	OP(0x3f8) = 0;
	for (i = 0; i < 4; i++) { OPF(0x410) = i & 1; ARGF = i >> 1; }
	OP(0x0c8) = 0;
	/*  orders and map numbers, with too few and too many points  */
	for (i = 0; i < 7; i++)
		for (k = 0; k < 7; k++) {
			map(i % 4 ? 0 : o[k], o[i], o[k], 0x410 + 8 * (k & 3),
			    k & 1 ? 3 : 100, 100.);
			range(0, 0., 1., 0., 1.);
			range(o[i], 0., 1., 0., 1.);
			OP(0x408) = o[k]; ARG = 1;
			sstrip(0., 1., .1, 0., .1, 10);
			OP(0x3f8) = 0;
			OPF(0x410) = 0.; ARGF = 0.;
			OPF(0x410) = 1.; ARGF = 0.;
			OPF(0x410) = 0.; ARGF = 1.;
			OP(0x0c8) = 0;
			OP(0x3e8) = 0; OP(0x408) = 0; ARG = 0;
		}
	OP(0x408) = 1; ARG = 0;		/*  not rational, for what follows  */
	/*  points, ranges and steps  */
	for (i = 0; i < 6; i++) {
		map(0, 2, 2, 0x418, 4, nasty[i]);
		range(0, 0., 1., 0., 1.);
		sstrip(0., 1., .1, 0., .1, 10);
		map(0, 2, 2, 0x418, 4, 100.);
		sstrip(0., 1., .1, 0., .1, 10);
		range(0, nasty[i], nasty[i], nasty[i], nasty[i]);
		sstrip(0., 1., .1, 0., .1, 10);
		range(0, 0., 1., 0., 1.);
		sstrip(nasty[i], nasty[i], 0., nasty[i], nasty[i], 10);
		OP(0x3e8) = 0;
	}
	result("surfaces: lives", works());
	/*  how many: 1000 at most from libgl  */
	t = ticks();
	map(0, 2, 2, 0x418, 4, 1000.);
	range(0, 0., 1., 0., 1.);
	for (i = 0; i < 7; i++)
		sstrip(0., 1., .1, 0., .1, o[i]);
	/*  to and fro over all of the window  */
	for (i = 0; i < 20; i++)
		sstrip(0., 1., 1., 0., i & 1 ? 1e6 : 1., 1000);
	OP(0x3e8) = 0;
	finish();
	printf("surfaces: strips %d\n", ticks() - t); fflush(stdout);
	cpack(0); clear(); cpack(0x00ff8040);
	map(0, 2, 2, 0x418, 4, 1000.);
	range(0, 0., 1., 0., 1.);
	sstrip(0., 1., 1., 0., .1, 10);
	OP(0x3e8) = 0;
	{
		unsigned long p;

		lrectread(150, 150, 150, 150, &p);
		result("surfaces: the strips draw", (p & 0xffffff) == 0xff8040);
	}
	hugestrips();
	/*  a control point that isn't one, and libgl's own surface after it  */
	OPF(0x428) = 1.; ARGF = 1.; ARGF = 1.; ARGF = 1.; ARGF = 1.;
	{
		static double kn[4] = { 0., 0., 1., 1. };
		static double c[2][2][3] = { 20., 20., 0., 60., 20., 0.,
		    20., 60., 0., 60., 60., 0. };
		unsigned long p[2];

		cpack(0); clear(); cpack(0x00ff8040);
		bgnsurface();
		nurbssurface(4L, kn, 4L, kn, 24L, 48L, c, 2L, 2L, N_V3D);
		endsurface();
		lrectread(40, 40, 40, 40, p); lrectread(80, 40, 80, 40, p + 1);
		result("surfaces: a right one after them",
		    (p[0] & 0xffffff) == 0xff8040 && (p[1] & 0xffffff) == 0);
	}
	result("surfaces: still draws", works());
}

/*  polysmooth() and polymode(): modes there aren't, and huge polygons  */
static smooth()
{
	static unsigned long m[4] = { 3, 0x10000, 0x7fffffff, 0xffffffff };
	float v[4][2];
	int i, k, t = ticks();

	*(long *) &nasty[4] = 0x7f800000;
	*(long *) &nasty[5] = 0x7fc00001;
	for (i = 0; i < 4; i++) {
		OP(0x3d8) = m[i]; tri(); OP(0x3d8) = 0;
		OP(0x378) = m[i]; tri(); OP(0x378) = 1;
	}
	for (k = 0; k < 6; k++) {
		if (k < 3) polysmooth((long) k); else polymode((long) k - 1);
		for (i = 0; i < 6; i++) {
			v[0][0] = v[0][1] = 10.; v[1][0] = nasty[i];
			v[1][1] = 20.; v[2][0] = 100.; v[2][1] = nasty[i];
			v[3][0] = 5.; v[3][1] = -nasty[i];
			bgnpolygon(); v2f(v[0]); v2f(v[1]); v2f(v[2]);
			v2f(v[3]); endpolygon();
			bgntmesh(); v2f(v[0]); v2f(v[1]); v2f(v[2]);
			v2f(v[3]); endtmesh();
		}
		v[0][0] = v[0][1] = v[1][1] = v[3][0] = -1e6;
		v[1][0] = v[2][0] = v[2][1] = v[3][1] = 1e6;
		for (i = 0; i < 20; i++) {
			bgnpolygon(); v2f(v[0]); v2f(v[1]); v2f(v[2]);
			v2f(v[3]); endpolygon();
		}
		polysmooth(PYSM_OFF); polymode(PYM_FILL);
	}
	finish();
	printf("smooth: polygons %d\n", ticks() - t); fflush(stdout);
	result("smooth: still draws", works());
}

/*  The vertex DMA armed, as v3f() does, and then a loop, not vertices: the
    clock must go on, so that the alarm ends it.  kind 0: only a loop, 1: with
    vertices (of a command that does nothing now, passthrough()), 2: with an
    arm in it too.  (If the time stops, so does this program, for ever.)  */
#define	ARM		(*(volatile long *) 0x5000 = 0)

static volatile int rang;
static short vdata[2] = { 0x1234, 0x5678 };

static ring()
{
	rang = 1;
}

static loops()
{
	int kind, ok = 1;
	long t;
	register volatile short *p = vdata;
	register volatile int *q = &rang;

	for (kind = 0; kind < 3; kind++) {
		finish();
		rang = 0;
		signal(SIGALRM, ring);
		t = time((long *) 0);
		alarm(3);
		if (kind == 0) {
			ARM;
			while (!*q)
				;
		} else if (kind == 1) {
			ARM;
			while (!*q)
				*p = (short) (0x658 / 8 << 8);
		} else
			while (!*q) {
				ARM;
				*p = (short) (0x658 / 8 << 8);
			}
		t = time((long *) 0) - t;
		printf("loops: %d: %ld s\n", kind, t); fflush(stdout);
		if (t < 2 || t > 5 || vdata[0] != 0x1234)
			ok = 0;
	}
	result("loops: the time goes on, and no store to memory", ok);
}

main(argc, argv)
int argc; char **argv;
{
	char *a = argc > 1 ? argv[1] : "";
	int all = argc < 2;

	foreground(); prefposition(100, 399, 300, 599); winopen("limits");
	RGBmode(); gconfig();
	ortho2(-0.5, 299.5, -0.5, 299.5);
	result("draws", works());
	if (all || strcmp(a, "read") == 0) rdtest();
	if (all || strcmp(a, "split") == 0) split();
	if (all || strcmp(a, "select") == 0) ends();
	if (all || strcmp(a, "sizes") == 0) sizes();
	if (all || strcmp(a, "coords") == 0) coords();
	if (all || strcmp(a, "entry") == 0) entry();
	if (all || strcmp(a, "surfaces") == 0) surfaces();
	if (all || strcmp(a, "smooth") == 0) smooth();
	if (all || strcmp(a, "loops") == 0) loops();
	if (all) result("draws, at the end", works());
	printf("end, %d failed\n", bad);
	exit(bad != 0);
}
