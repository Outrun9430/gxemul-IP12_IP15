/*
 *  Copyright (C) 2026  Antoni Sawicki.  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *  3. The name of the author may not be used to endorse or promote products
 *     derived from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 *  ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 *  OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 *  HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 *  OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 *  SUCH DAMAGE.
 *
 *
 *
 *  COMMENT: SGI VGX graphics: the pipe, by high-level emulation
 *
 *  dev_sgi_vgx.c has the Graphics Manager and the registers; it gives this
 *  file every word written to the pipe.  Nothing runs the microcode of the
 *  Geometry Engines, the raster managers (IMP) or the span processors: this
 *  does what the commands of IRIX 3.3.2's libgl (STAPUFTIP7GT) and kernel
 *  (bn_dev) mean, found by reading those two.  "Inferred" says that a
 *  meaning is guessed from its use.
 *
 *  A command is a store to the pipe's address + op (op < 0x800, 8 bytes
 *  apart); the word stored is its first argument.  Further arguments are
 *  stored to the pipe + 0x800.
 *
 *  The frame buffer, as libgl sees it: two banks, A and B, of 32 bits (RGB
 *  and alpha, or a colour index in the low 12 bits), 24 bits of z, 4 aux
 *  planes (popup menus, overlay, underlay) and window ID planes.  The IMP
 *  registers 0x22 to 0x24 say which planes the first, second and third
 *  write of the IMP's program for a pixel goes to.
 *
 *  Screen coordinates here: x from the left, y from the bottom.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"

void mips32_pc_to_pointers(struct cpu *cpu);
void mips_pc_to_pointers(struct cpu *cpu);

#define	XS		1280
#define	YS		1024
#define	MAXWORDS	32		/*  of a command  */
#define	NCX		16
#define	CMAPSIZE	4096
#define	NSTACK		40
#define	MAXPOLY		260
#define	CURSOR		64
#define	NRQ		64
#define	NSAVED		64	/*  contexts in main memory  */
#define	STATE_MAGIC	0x56475843
#define	GMBUF		1024
#define	KBUF		512	/*  a part of the kernel's page list  */
#define	NPAGES		4097	/*  the kernel copies less than 16 MB  */
#define	GMSTAT_FEEDP	(0x1000 + 0x1400 + 0x58)  /*  readback buffers  */
#define	GMSTAT_VSYNC	0x1148	/*  IRIX 5.3: how many retraces  */
#define	GMSTAT_PICKREADY (0x1000 + 0x1400 + 0x10)
#define	GMMSG_FEEDBACK	61
#define	GMMSG_COPYDONE	66
#define	GMMSG_RETRACE	67	/*  IRIX 5.3: data: the event's number  */
#define	GMMSG_VSYNC	71	/*  IRIX 5.3: a retrace, see GMSTAT_VSYNC  */
#define	MAXNAMES	999		/*  inferred: as on the GT  */
#define	RECPART		4080		/*  sent at once  */
#define	RECMAX		(8 << 20)
#define	MAXLIGHTS	32
#define	ZMIN		(-0x800000)
#define	ZMAX		0x7fffff
#define	TEXBANK		0x20000		/*  words, more than enough  */
#define	NIMP		0x800		/*  instructions of IMP microcode  */
#define	MAXORDER	8		/*  GD_NURBS_ORDER  */
#define	MAXSTRIP	1000		/*  libgl's longest strip of a surface  */
#define	STRIPPIXELS	(32 * XS * YS)	/*  drawn for one, at most  */
#define	ROWCOST		8		/*  a polygon's row, in pixels  */

/*  Attributes of a vertex, interpolated; the first NFLAT are a polygon's or
    line's last vertex's with shademodel(FLAT):  */
enum { A_R, A_G, A_B, A_A, A_CI, A_S, A_T, A_Q, A_FOG, NATTR };
#define	NFLAT	(A_CI + 1)

struct vtx {
	float	x, y, z, w;		/*  clip coordinates  */
	float	a[NATTR];
	float	back[5];		/*  the other side's r,g,b,a,index  */
	float	cd[6];			/*  distances to clipplane()s  */
	float	sx, sy, sz;		/*  screen  */
};

enum record { R_NONE, R_SELECT, R_FEEDBACK, R_BBOX };

enum prim { P_NONE, P_POINT, P_LINE, P_CLOSED, P_POLY, P_OLDPOLY, P_TMESH,
	P_QSTRIP };

/*  The planes that an IMP bank register selects:  */
enum plane { PL_NONE, PL_A, PL_B, PL_Z, PL_AUX, PL_WID, PL_WID2, PL_OVA,
	PL_OVB, PL_ZCOL };

/*  polymode()  */
enum { PYM_FILL = 1, PYM_POINT, PYM_LINE, PYM_HOLLOW };

/*  polysmooth()  */
enum { PYSM_OFF, PYSM_ON, PYSM_SHRINK };

/*  One patch of a NURBS surface: what it gives, and its control points.  */
enum { M_POS, M_TEX, M_COLOR, NMAPS };

struct patch {
	int	on, rational;
	int	uo, vo;			/*  orders  */
	int	n;			/*  points received  */
	float	p[MAXORDER * MAXORDER][5];
	float	u[2], v[2];		/*  offset and scale, to 0..1  */
};

struct light {
	float	col[3], pos[4], dir[3];
	float	scale, start;		/*  for the table  */
	int	spot, next;		/*  spot: -1 or which table  */
};

struct mat {
	float	emission[3], ambient[3], diffuse[4], specular[3];
	float	scale, start;		/*  for the table of the highlights  */
	float	ci[3];			/*  ambient, diffuse, specular  */
};

struct vcx {
	int	wid;
	uint32_t dispmode;

	/*  Matrices, row vectors: v' = v * M  */
	int	mm;			/*  mmode()  */
	int	ci_last;		/*  the colour is an index  */
	float	mv[NSTACK][16], proj[16], tex[16], total[16];
	int	nmode;
	int	mvp, total_ok;

	/*  The viewport's centre and half sizes, and the screenmask; as the
	    program gave them, relative to the window, in vp[] and mask[].  */
	float	vcx, vcy, vhx, vhy, vzh, vzc;
	int	mx0, my0, mx1, my1;
	int	ox, oy;				/*  the window's origin  */
	float	vp[4];
	int	mask[4];

	/*  Colours, 0 to 255:  */
	float	col[4], ci, st[2];
	float	lastcol[4];		/*  also if it went to the material  */
	float	n[3];			/*  the normal, in eye coordinates  */
	float	n0[3];			/*  and as it came  */
	int	flat, backface, frontface, concave, subpixel, polymode;
	uint32_t rmode;
	uint32_t pat[32];
	uint32_t ls;
	int	lsrep;
	float	lw, ptsize;
	int	zbuffer, cue, ptsmooth, lnsmooth, pysmooth;
	int	fog;			/*  fogvertex()  */
	float	fogd, fogc[3];
	int	fogtype;		/*  IRIX 5.3: see fog_factor()  */
	float	fogp[2];
	float	cr[8];			/*  lRGBrange(), lshaderange()  */

	/*  Lighting:  */
	int	lit, litcol, lmcolor, nlights, first, sel, localviewer;
	int	twoside, backmat;
	float	ambsum[3], att[3];
	struct mat mat[2];
	struct light light[MAXLIGHTS];
	int	ltgt;
	float	hltab[2][256];		/*  see table()  */
	float	spottab[MAXLIGHTS][32];
	int	tabno, tabpos;		/*  where command 260 goes on  */

	int	clip_on;
	float	clip[6][4];

	/*  Textures: texbind()'s, as commands 470 and 478 gave them, and where
	    the kernel put it; texgen(), whose planes are in eye coordinates
	    for TG_CONTOUR.  */
	int	tx_on, tx_w, tx_h, tx_max, tx_entmin;
	uint32_t tx_wrap, tx_base;
	int	tg_on[2], tg_eye[2];
	float	tg_plane[2][4];

	/*  The IMP's registers and program, and where that starts.  (Each
	    process loads its own at the same addresses.)  */
	uint32_t imp[64];
	uint32_t impcode[NIMP][2];

	/*  Vertex DMA that was stopped: the arm, its registers, and where and
	    with which registers to go on (see dev_sgi_vgxgl_dma()):  */
	uint32_t dma_pc, dma_gpr[32], dma_at, dma_r[32];
	int	entry;

	/*  NURBS surfaces: the maps, and the one whose points come next, or
	    -1:  */
	struct patch patch[NMAPS];
	int	loading;

	/*  Primitive assembly:  */
	enum prim prim;
	struct vtx v[MAXPOLY], tm[3], first_v;
	int	nv, tmn, tmp;
	float	gpos[4];		/*  move(), draw(): object coord.  */
	float	rpos[4];

	/*  The character position, and the character being drawn:  */
	float	cx, cy, cz, ceye[4];
	int	cvalid;
	int	ch_h, ch_wpr, ch_n;
	float	ch_x, ch_y, ch_mx, ch_my;

	/*  pixmode() and pixel transfers:  */
	uint32_t pm[16];
	float	pc[16];
	int	px_on, px_x, px_y;
	int	px_skip;		/*  bits at a row's start  */
	int	px_cpos;		/*  writepixels()  */

	/*  pick(), gselect(), feedback() and bbox2(); see record_end():  */
	enum record rec;
	int	hit, nnames;
	uint16_t names[MAXNAMES];

	/*  What had come of a command at a context switch, see
	    dev_sgi_vgxgl_write():  */
	int	cut_op, cut_n, cut_want;
	uint32_t cut_w[MAXWORDS];

	/*  Data for the GM (cursors), and the host's pages for a copy.  A
	    program's data come in several commands, and a context switch
	    can come between them:  */
	uint32_t gmbuf[GMBUF], pages[NPAGES];
	int	ngmbuf, npages;

	/*  IRIX 5.3: the kernel's own part of a page list (0x6b8), and the
	    window's size, if the kernel has said where it is:  */
	uint32_t kbuf[KBUF];
	int	nkbuf, placed, ww, wh;
	int	nomask;			/*  no screen mask: 0x588  */
};

/*  What they have recorded, on its way to the host; by context.  */
struct recbuf {
	uint8_t	*b;
	int	n, size, pos, sent, busy, last;
};

struct vgx_gl {
	struct vfb_data	*fb;
	int		subsys;
	void		*extra;
	void		(*mem)(void *, uint32_t, void *, size_t, int);
	void		(*msg)(void *, uint32_t, const void *, uint32_t);
	FILE		*trace;		/*  for debugging  */

	uint32_t	*pl[2];		/*  banks A and B  */
	int32_t		*z;
	uint8_t		*aux, *wid, *wid2;

	uint8_t		gamma[3][256];	/*  only 5.3 sets it  */
	uint8_t		cmap[CMAPSIZE][3], auxmap[16][3], curmap[4][3];
	uint8_t		ovmap[256][3];
	uint32_t	widmode[256];
	int		cmap_dirty;

	int		cx;		/*  the current context  */
	struct vcx	*c;
	struct vcx	cxs[NCX];

	/*  The command being received:  */
	int		op, n, want;
	uint32_t	w[MAXWORDS];
	int		switching;	/*  the kernel changes the context  */
	uint8_t		count[0x100];	/*  words of each command  */

	uint32_t	*texram, texptr;	/*  texture memory, and where
					    its data go  */

	uint32_t	swap_wait;	/*  bit n: context n; IRIX 5.3: window
					    ID n  */

	/*  IRIX 5.3, see dev_sgi_vgxgl_rel53():  */
	int		rel53;
	struct vgx_rq {			/*  what waits for the retrace  */
		uint32_t	code, a[3];
	} rq[NRQ];
	int		n_rq;
	uint8_t		curs[256][CURSOR][CURSOR];	/*  the cursors  */
	int		cur_id;
	int		blank;		/*  1 of these:  */
	int		kblank, glblank;
	int		vsync;		/*  count the retraces for the host  */
	uint32_t	vsync_count;
	struct vgx_saved {
		uint32_t	gen;	/*  0: free  */
		struct vcx	c;
		struct recbuf	recbuf;
	} *saved[NSAVED];
	uint32_t	savedgen;
	struct recbuf	recbuf[NCX];

	/*  What the raster state means, made when it has changed:  */
	int		rs_ok;
	int		nw;
	enum plane	wr[3];
	enum plane	zcol;		/*  zsource(ZSRC_COLOR), see below  */
	enum plane	rdbank;		/*  what blending reads  */
	int		widtest, wid_cmp, ztest, zfunc, blend, atest;
	int		lop;		/*  -1: none, see logic_op()  */

	/*  To draw each pixel of a polygon and its outline once:  */
	uint32_t	*stamp, once, nstamp;

	/*  How fill() draws, if not every pixel in full; and how much work
	    all drawing was, in pixels, about (those outside of the mask that
	    take time count too):  */
	enum { F_ALL, F_SHRINK, F_MARK, F_HOLLOW } fmode;
	int64_t		filled;

	/*  With a texture: its components, the environment, and how fast
	    s, t and q change along x and y:  */
	int		tx_nc, tx_env, tx_lin[2];
	float		tx_d[2][3];

	/*  The screen:  */
	int		shown;
	int		dx0, dy0, dx1, dy1;	/*  y from the top here  */
	uint8_t		cur[CURSOR][CURSOR];
	int		cur_on, cur_drawn, cur_moved, cur_x, cur_y;
	uint8_t		opwarned[0x100];
};


/*****************************************************************************/
/*  Matrices  */


static void m_ident(float *m)
{
	int i;

	for (i = 0; i < 16; i++)
		m[i] = i % 5 == 0;
}

/*  r = a * b  */
static void m_mult(float *r, const float *a, const float *b)
{
	float t[16];
	int i, j;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 4; j++)
			t[4 * i + j] = a[4 * i] * b[j] +
			    a[4 * i + 1] * b[4 + j] + a[4 * i + 2] * b[8 + j] +
			    a[4 * i + 3] * b[12 + j];
	memcpy(r, t, sizeof(t));
}

static void m_vec(float *r, const float *v, const float *m)
{
	float t[4];
	int j;

	for (j = 0; j < 4; j++)
		t[j] = v[0] * m[j] + v[1] * m[4 + j] + v[2] * m[8 + j] +
		    v[3] * m[12 + j];
	memcpy(r, t, sizeof(t));
}

/*  The matrix that loadmatrix() and the like change:  */
static float *cur_matrix(struct vcx *c)
{
	return c->mm == 1? c->proj : c->mm == 3? c->tex : c->mv[c->mvp];
}

static void pre_mult(struct vcx *c, const float *m)
{
	float *cm = cur_matrix(c);

	m_mult(cm, m, cm);
	c->total_ok = 0;
}

static void m_rot(struct vcx *c, int axis, float deg)
{
	float m[16], s = sin(deg * M_PI / 180), k = cos(deg * M_PI / 180);
	int a = (axis + 1) % 3, b = (axis + 2) % 3;

	m_ident(m);
	m[4 * a + a] = m[4 * b + b] = k;
	m[4 * a + b] = s;
	m[4 * b + a] = -s;
	pre_mult(c, m);
}

/*  The product of the matrices, and the one for normals: the inverse
    transpose of the upper left of the ModelView matrix.  */
static void m_update(struct vcx *c)
{
	const float *m = c->mv[c->mvp];

	if (c->total_ok)
		return;
	c->total_ok = 1;
	if (c->mm == 0)
		memcpy(c->total, m, sizeof(c->total));
	else
		m_mult(c->total, m, c->proj);
}

/*  n3f(): the normal goes to eye coordinates by the inverse transpose of the
    matrix, at once (inferred: crv() then multiplies the matrix by its own,
    and the curve is still lit).  nmode(3G): unless told to always make it
    unit length, the GL does so only if the matrix isn't orthonormal; that a
    uniform scale is taken out is inferred.  */
static void normal(struct vcx *c, const float *n)
{
	const float *m = c->mv[c->mvp];
	float t[9], det, l[3], len = 0, s;
	int i, j, ortho = 1;

	memcpy(c->n0, n, sizeof(c->n0));

	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++) {
			int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
			int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
			t[3 * i + j] = m[4 * i1 + j1] * m[4 * i2 + j2] -
			    m[4 * i1 + j2] * m[4 * i2 + j1];
		}
	det = m[0] * t[0] + m[1] * t[1] + m[2] * t[2];
	for (i = 0; i < 3; i++) {
		int k = (i + 1) % 3;
		float d = m[4 * i] * m[4 * k] + m[4 * i + 1] * m[4 * k + 1] +
		    m[4 * i + 2] * m[4 * k + 2];
		l[i] = m[4 * i] * m[4 * i] + m[4 * i + 1] * m[4 * i + 1] +
		    m[4 * i + 2] * m[4 * i + 2];
		if (fabsf(d) > 1e-3f * l[i])
			ortho = 0;
	}
	if (fabsf(l[0] - l[1]) > 2e-3f * l[0] ||
	    fabsf(l[0] - l[2]) > 2e-3f * l[0])
		ortho = 0;
	for (i = 0; i < 3; i++) {
		c->n[i] = n[0] * t[i] + n[1] * t[3 + i] + n[2] * t[6 + i];
		len += c->n[i] * c->n[i];
	}
	/*  The cofactors of a matrix with scale s are s * s times a
	    rotation.  */
	s = ortho && !c->nmode? l[0] : sqrtf(len);
	if (det < 0)
		s = -s;
	for (i = 0; i < 3 && s != 0; i++)
		c->n[i] /= s;
}


/*****************************************************************************/
/*  Pixels  */


static void dirty(struct vgx_gl *g, int x0, int y0, int x1, int y1)
{
	int t = YS - 1 - y1, b = YS - 1 - y0;

	if (x0 < g->dx0) g->dx0 = x0;
	if (x1 > g->dx1) g->dx1 = x1;
	if (t < g->dy0) g->dy0 = t;
	if (b > g->dy1) g->dy1 = b;
}

static void dirty_all(struct vgx_gl *g)
{
	g->dx0 = g->dy0 = 0;
	g->dx1 = XS - 1; g->dy1 = YS - 1;
}

static int clampi(int v, int lo, int hi)
{
	return v < lo? lo : v > hi? hi : v;
}

/*  A guest's coordinate, size or number: they can be anything, also inf or
    not a number, which a cast alone must not get.  */
static int to_int(double f)
{
	return f >= 1000000? 1000000 : f <= -1000000? -1000000 :
	    f == f? (int) f : 0;
}

/*  The planes that a bank register's value v writes: bits 19 to 26, from
    the values that libgl's drawmode(), frontbuffer(), backbuffer() and
    zdraw() give; what else the bits do is not known.  */
static enum plane plane_of(const struct vgx_gl *g, uint32_t v)
{
	/*  IRIX 5.3's X server has these for the two banks (vgxPaintWindow-
	    Background()):  */
	if (g->rel53 && (v & ~0x200000) == 0xff)
		return v & 0x200000? PL_B : PL_A;

	switch ((v >> 19) & 0xff) {
	case 0x01:	return PL_A;
	case 0x05:	return PL_B;
	case 0x09:			/*  zclear(), zdraw()  */
	case 0x89:
	case 0x88:	return PL_Z;
	case 0x42:	return PL_AUX;
	case 0x83:	return PL_WID;
	case 0x03:	return PL_WID2;
	case 0x81:	return PL_OVA;
	case 0x85:	return PL_OVB;
	}
	return PL_NONE;
}

/*
 *  The IMP runs a small program for each group of pixels: libgl loads one
 *  that fits its zbuffer(), wmpack(), blendfunction(), frontbuffer() and so
 *  on.  What the program writes is read from it: an instruction with 0x180
 *  and without 0x400 in its second word writes the planes of bank register
 *  0x22 + (bits 12-13), and with 0x580 it reads them: register 0x24's for
 *  the z test, 0x22's for blending.  An instruction with 0x49 in bits
 *  16 to 23 is the last.  (Inferred, from libgl's 70 programs.)
 */
enum { TV_NONE, TV_MODULATE, TV_BLEND, TV_DECAL };

static void tex_state(struct vgx_gl *g)
{
	struct vcx *c = g->c;
	uint32_t (*p)[2] = &c->impcode[0x94], a, b;
	int i;

	g->nw = 1;
	g->wr[0] = plane_of(g, c->imp[0x22]);
	g->ztest = c->imp[0x28] & 1;
	if (g->ztest)
		g->wr[g->nw++] = plane_of(g, c->imp[0x24]);
	g->blend = c->impcode[0x80][1] != 0x003e0000;
	g->atest = 0;
	for (i = 0; i < 16; i++) {
		if ((p[i][0] & 0xf00) == 0xe00 && p[i][0] != 0xce3e5e0b)
			g->atest = 1;
		if ((p[i][1] & 0x00ff0000) == 0x00490000)
			break;
	}
	/*  libgl has another set of programs for use with fogvertex(),
	    whose colours are the vertices' here as without a texture.  Most
	    are the usual ones after one more instruction (with afunction()
	    and three components, three).  */
	if (p[0][0] == 0x03880d09 || p[0][0] == 0x03880004) {
		p ++;
		if (p[2][0] == 0x00041d09)
			p += 2;
	}
	a = p[0][0]; b = p[1][0];
	if (a == 0x03880d06)
		a = 0x00080d06;
	g->tx_env = TV_MODULATE;
	switch (a) {
	case 0x01c84d49: g->tx_nc = 2; break;		/*  with fog  */
	case 0x01e84d47:
	case 0x01c81d03:
		g->tx_env = TV_BLEND;
		g->tx_nc = p[2][0] == 0x00a80d47? 2 : 1;
		break;
	case 0x00860004: g->tx_nc = 2; break;
	case 0x00041d09:
		g->tx_nc = b == 0x000c0004 || b == 0x04cc0004 ||
		    b == 0x04cc0e04? 4 : 3;
		break;
	case 0x00a84d47:
	case 0x00881d03:
		g->tx_env = TV_BLEND;
		g->tx_nc = p[2][0] == 0x00280d47? 2 : 1;
		break;
	case 0x00080d06:
	case 0x80280e06:
		g->tx_env = TV_DECAL;
		g->tx_nc = b == 0x01c80cc9? 4 : 3;
		break;
	default: g->tx_nc = 1;
	}
	/*  Bilinear samples, for magnifying and for minifying:  */
	g->tx_lin[0] = (c->impcode[c->entry][0] & 0xff) == 0x1c;
	g->tx_lin[1] = (c->impcode[c->tx_entmin][0] & 0xff) == 0x1c;
}

/*
 *  IRIX 5.3: does the program at entry e do a logic operation with what is
 *  there?  Then two instructions one after the other have it in bits 6 to 11
 *  of their first word (patchcop() in its X server puts it there, from a table by
 *  X's GXclear to GXset).  Returns that number, or -1.
 */
static int logic_op(const struct vcx *c, int e)
{
	static const uint8_t code[16] = { 0, 0x38, 0x36, 0x34, 0x37, 0x35, 0x3f,
	    0x3c, 0x39, 0x3e, 0x33, 0x3a, 0x32, 0x3b, 0x3d, 0x30 };
	int i, k;

	for (i = 0; i < 64 && e < NIMP - 1; i++, e++) {
		uint32_t a = c->impcode[e][0], b = c->impcode[e + 1][0];

		if ((a & 0xfffff03f) == 0x00085003 &&
		    (b & 0xfffff03f) == 0x00080007 && !((a ^ b) & 0xfc0))
			for (k = 0; k < 16; k++)
				if (code[k] == ((a >> 6) & 0x3f))
					return k;
		if ((c->impcode[e][1] & 0x00ff0000) == 0x00490000)
			break;
	}
	return -1;
}

static uint32_t logic(int op, uint32_t s, uint32_t d)
{
	return (op & 1? s & d : 0) | (op & 2? s & ~d : 0) |
	    (op & 4? ~s & d : 0) | (op & 8? ~s & ~d : 0);
}

static void raster_state(struct vgx_gl *g)
{
	struct vcx *c = g->c;
	int i, e, wrote[4], rd[4], atest = 0, zcol = 0;

	if (g->rs_ok)
		return;
	g->rs_ok = 1;
	memset(wrote, 0, sizeof(wrote));
	memset(rd, 0, sizeof(rd));
	for (e = c->entry, i = 0; i < 64 && e < NIMP; i++, e++) {
		uint32_t w1 = g->c->impcode[e][1];
		if (g->c->impcode[e][0] == 0x0e180e04)
			atest = 1;	/*  afunction(0, AF_NOTEQUAL)  */
		if (g->c->impcode[e][0] == 0x28181d07)
			zcol = 1;	/*  zsource(ZSRC_COLOR)  */
		if ((w1 & 0x580) == 0x180)
			wrote[(w1 >> 12) & 3] = 1;
		if ((w1 & 0x580) == 0x580)
			rd[(w1 >> 12) & 3] = 1;
		if ((w1 & 0x00ff0000) == 0x00490000)
			break;
	}
	g->atest = atest;
	g->nw = 0;
	for (i = 0; i < 3; i++)
		if (wrote[i]) {
			enum plane p = plane_of(g, c->imp[0x22 + i]);
			if (p == PL_Z && i < 2)
				p = PL_ZCOL;	/*  zdraw()  */
			if (p != PL_NONE)
				g->wr[g->nw++] = p;
		}
	g->widtest = (c->imp[0x28] & 4) && (c->imp[0x22] & 0x24800);
	g->wid_cmp = c->wid;
	g->ztest = rd[2] && (c->imp[0x28] & 1);
	g->zfunc = c->imp[0x26] & 7;
	g->zcol = zcol? plane_of(g, c->imp[0x22]) : PL_NONE;
	g->blend = rd[0] && !zcol;
	g->lop = g->rel53 && rd[0]? logic_op(c, c->entry) : -1;
	if (g->lop >= 0)
		g->blend = 0;
	g->rdbank = plane_of(g, c->imp[0x22]);
	if (g->rdbank == PL_Z)
		g->rdbank = PL_ZCOL;
	g->tx_env = TV_NONE;
	if (c->tx_on)
		tex_state(g);
}

static int z_pass(int f, int32_t z, int32_t old)
{
	return ((f & 1) && z < old) || ((f & 2) && z == old) ||
	    ((f & 4) && z > old);
}

/*
 *  zsource(ZSRC_COLOR):  libgl loads two IMP programs of its own for this, for
 *  one and for two banks, and puts 0xfff in register 0x21 (gl_loadimpwcode()).
 *  They read the bank of register 0x22, as those for blending do, and don't
 *  write z.  The VGX supports this in colour index mode only (zsource(3G),
 *  BUGS).  With blending, or two banks and a writemask, libgl stays with the
 *  programs that compare z.
 *  Inferred: that it holds for all that is drawn (libgl loads the programs
 *  whatever that is, and the page limits only the GT to smooth lines), and
 *  that register 0x21 says which bits of both values are compared (also in
 *  RGB mode, where libgl does the same though it isn't supported).  That fits
 *  stensize(), which takes the stencil planes, the low bits of z, out of it.
 *  stencil() isn't done, nor this mask for the z test.
 */
static int zcol_pass(struct vgx_gl *g, int o, uint32_t v)
{
	uint32_t m = g->c->imp[0x21], old;

	switch (g->zcol) {
	case PL_A:
	case PL_B:	old = g->pl[g->zcol == PL_B][o]; break;
	case PL_Z:	old = g->z[o]; break;		/*  zdraw()  */
	default:	return 1;
	}
	return z_pass(g->zfunc, v & m, old & m);
}

/*  blendfunction()'s factors, from IMP register 0x10: libgl's value for
    each is in its table, see blendfunction().  */
static float blend_f(int which, int inv, const float *s, const float *d,
	int i, int src)
{
	float f;

	switch (which) {
	case 1:	f = src? d[i] : s[i]; break;
	case 2: f = s[3]; break;
	case 3: f = d[3]; break;
	default: f = 0;
	}
	f /= 255;
	return inv? 1 - f : f;
}

static uint32_t blend(struct vgx_gl *g, uint32_t new, uint32_t old)
{
	uint32_t r = g->c->imp[0x10], v = 0;
	float s[4], d[4];
	int i, sw, dw;

	for (i = 0; i < 4; i++) {
		s[i] = (new >> (8 * i)) & 0xff;
		d[i] = (old >> (8 * i)) & 0xff;
	}
	sw = (r & 0x80)? 0 : (r & 0xe000) == 0x8000? 1 :
	    (r & 0xe000) == 0x6000? 2 : 3;
	dw = (r & 0x100)? 0 : ((r >> 18) & 0xf) == 1? 1 :
	    ((r >> 18) & 0xf) == 7? 2 : 3;
	for (i = 0; i < 4; i++) {
		float fs, fd, x;
		if ((r & 0xffffff) == 0x3c7020) {	/*  BF_MIN_SA_MDA  */
			fs = s[3] < 255 - d[3]? s[3] / 255 : 1 - d[3] / 255;
			fd = 1;
		} else {
			fs = blend_f(sw, r & 0x20, s, d, i, 1);
			fd = blend_f(dw, r & 0x40, s, d, i, 0);
		}
		x = s[i] * fs + d[i] * fd + 0.5;
		v |= (uint32_t) (x < 0? 0 : x > 255? 255 : x) << (8 * i);
	}
	return v;
}

static int patbit(struct vcx *c, int x, int y)
{
	return !(c->rmode & 0x20) ||
	    ((c->pat[x & 31] >> (y & 31)) & 1);	/*  (transposed)  */
}

/*  A value for the overlay and popup planes: for the popup planes alone it can
    also be 0 to 3.  */
static uint32_t aux_value(const struct vcx *c, uint32_t v)
{
	return (c->imp[0x1f] & 3) == 0 && v < 4? v << 2 : v;
}

/*  One pixel: a value for each of the planes that the IMP writes.  */
static void pixel_v(struct vgx_gl *g, int x, int y, int32_t z, uint32_t v)
{
	struct vcx *c = g->c;
	int o = (YS - 1 - y) * XS + x, i;
	uint32_t m, *p, mix = v, aux = aux_value(c, v);

	if (g->widtest && g->wid[o] != g->wid_cmp)
		return;
	if (g->once) {			/*  the pattern is the outline's too  */
		if (g->stamp[o] == g->once || !patbit(c, x, y))
			return;
		g->stamp[o] = g->once;
	}
	if (g->ztest && !(g->zcol != PL_NONE? zcol_pass(g, o, v) :
	    z_pass(g->zfunc, z, g->z[o])))
		return;
	/*  "Only a single location can be read" (blendfunction(3G)), so with two
	    banks both get the mix with the old value of register 0x22's:  */
	if (g->blend && !(c->rmode & 8))
		switch (g->rdbank) {
		case PL_A:
		case PL_B:
			mix = blend(g, v, g->pl[g->rdbank == PL_B][o]);
			break;
		case PL_ZCOL:		/*  (no alpha there; inferred: 255)  */
			mix = blend(g, v, (g->z[o] & 0xffffff) | 0xff000000);
			break;
		default:
			break;
		}
	if (g->lop >= 0)
		switch (g->rdbank) {
		case PL_A:
		case PL_B:
			mix = logic(g->lop, v, g->pl[g->rdbank == PL_B][o]);
			break;
		case PL_AUX:
			aux = logic(g->lop, aux, g->aux[o]);
			break;
		default:
			break;
		}
	for (i = 0; i < g->nw; i++)
		switch (g->wr[i]) {
		case PL_A:
		case PL_B:
			p = &g->pl[g->wr[i] == PL_B][o];
			m = c->imp[0x19];
			*p = (*p & ~m) | (mix & m);
			break;
		case PL_OVA:
		case PL_OVB:
			p = &g->pl[g->wr[i] == PL_OVB][o];
			m = c->imp[0x19] & 0xff000000;
			*p = (*p & ~m) | ((v << 24) & m);
			break;
		case PL_Z:
			if (c->imp[0x1c])
				g->z[o] = z;
			break;
		case PL_ZCOL:
			m = c->imp[0x19] & 0xffffff;
			g->z[o] = (int32_t) (((g->z[o] & ~m) | (mix & m)) << 8)
			    >> 8;
			break;
		case PL_AUX:
			m = c->imp[0x1f] & 0xf;
			g->aux[o] = (g->aux[o] & ~m) | (aux & m);
			break;
		case PL_WID:
			g->wid[o] = v;
			break;
		case PL_WID2:
			g->wid2[o] = v;
			break;
		default:
			break;
		}
}

/*
 *  Textures.  The kernel puts them in the texture RAM (a word per texel, all
 *  levels, each with a border of one texel all round) and says where; the
 *  bank and the way a word is used come with that (command 080).  A word is:
 *  for 1 component that of the texel in the low 8 bits (and of its
 *  neighbours to the right and above, in the others), for 2 intensity and
 *  alpha in bits 0 and 8 (and the right neighbour's), else r, g, b and a from
 *  bit 0 on.  (Found with a texture of numbered texels.)
 */
static uint32_t *tex_at(struct vgx_gl *g, uint32_t base, int o)
{
	return &g->texram[(base & ~(TEXBANK - 1)) | ((base + o) &
	    (TEXBANK - 1))];
}

/*
 *  IRIX 5.3: the kernel keeps several textures there.  When it loads one, it
 *  gives the bank with command 090, and the address in it with 060; libgl
 *  gives both for the one in use, with IMP register 0x25 and command 698.
 *  This is where bank v begins.
 */
static uint32_t tex_bank53(uint32_t v)
{
	return ((v >> 21 & 7) | (v >> 26 & 8)) * TEXBANK;
}

static int tex_wrap(int i, int n, int clamp)
{
	if (clamp)
		return i < 0? 0 : i >= n? n - 1 : i;
	return i & (n - 1);
}

static void tex_fetch(struct vgx_gl *g, int lev, int i, int j, float f,
	float *t)
{
	struct vcx *c = g->c;
	int o = 0, l, w = c->tx_w, h = c->tx_h;
	uint32_t v;

	for (l = 0; l < lev; l++) {
		o += (w + 2) * (h + 2);
		w = w > 1? w >> 1 : 1;
		h = h > 1? h >> 1 : 1;
	}
	i = tex_wrap(i, w, c->tx_wrap & 0x04000000);
	j = tex_wrap(j, h, c->tx_wrap & 0x00000500);
	v = *tex_at(g, c->tx_base, o + (j + 1) * (w + 2) + i + 1);
	if (g->tx_nc < 3) {
		t[0] += f * (v & 0xff);
		t[3] += f * (g->tx_nc == 2? (v >> 8) & 0xff : 255);
	} else {
		t[0] += f * (v & 0xff);
		t[1] += f * ((v >> 8) & 0xff);
		t[2] += f * ((v >> 16) & 0xff);
		t[3] += f * (g->tx_nc == 4? v >> 24 : 255);
	}
}

static void tex_level(struct vgx_gl *g, int lev, int lin, float s, float t,
	float f, float *r)
{
	struct vcx *c = g->c;
	int w = c->tx_w >> lev, h = c->tx_h >> lev, i, j;
	float fi, fj;

	s *= w > 0? w : 1;
	t *= h > 0? h : 1;
	if (lin)
		s -= 0.5f, t -= 0.5f;
	if (!(fabsf(s) < 1e6f && fabsf(t) < 1e6f))
		s = t = 0;
	i = (int) floorf(s); j = (int) floorf(t);
	if (!lin) {
		tex_fetch(g, lev, i, j, f, r);
		return;
	}
	fi = s - i; fj = t - j;
	tex_fetch(g, lev, i, j, f * (1 - fi) * (1 - fj), r);
	tex_fetch(g, lev, i + 1, j, f * fi * (1 - fj), r);
	tex_fetch(g, lev, i, j + 1, f * (1 - fi) * fj, r);
	tex_fetch(g, lev, i + 1, j + 1, f * fi * fj, r);
}

/*  a[] a pixel's colour, before and after; s and t are over w there.  */
static void texture(struct vgx_gl *g, float *a)
{
	struct vcx *c = g->c;
	float iq = a[A_Q] != 0? 1 / a[A_Q] : 1, s = a[A_S] * iq, t = a[A_T] * iq;
	float r[4] = { 0, 0, 0, 0 }, m = 0, lod;
	int i, minify;

	for (i = 0; i < 2; i++) {
		float ds = (g->tx_d[i][0] - s * g->tx_d[i][2]) * iq * c->tx_w;
		float dt = (g->tx_d[i][1] - t * g->tx_d[i][2]) * iq * c->tx_h;
		if (ds * ds + dt * dt > m)
			m = ds * ds + dt * dt;
	}
	minify = m > 1.0001f;
	if (minify && c->tx_max > 0) {
		lod = 0.5f * log2f(m);
		if (lod > c->tx_max)
			lod = c->tx_max;
		if (c->tx_on == 3) {		/*  between two levels  */
			int l = (int) lod;
			lod -= l;
			tex_level(g, l, g->tx_lin[1], s, t, 1 - lod, r);
			if (lod > 0)
				tex_level(g, l + 1, g->tx_lin[1], s, t, lod, r);
		} else
			tex_level(g, (int) (lod + 0.5f), g->tx_lin[1], s, t,
			    1, r);
	} else
		tex_level(g, 0, g->tx_lin[minify], s, t, 1, r);

	if (g->tx_nc < 3)
		r[1] = r[2] = r[0];
	for (i = 0; i < 4; i++)
		r[i] /= 255;
	switch (g->tx_env) {
	case TV_MODULATE:
		for (i = 0; i < 4; i++)
			a[i] *= r[i];
		break;
	case TV_BLEND:
		for (i = 0; i < 3; i++)
			a[i] += r[i] * (((c->imp[8] >> (8 * i)) & 0xff) - a[i]);
		a[A_A] *= r[3];
		break;
	case TV_DECAL:		/*  (libgl has multiplied r, g, b by a)  */
		for (i = 0; i < 3; i++)
			a[i] += 255 * r[i] - r[3] * a[i];
		break;
	}
}

/*  How s, t and q change over the polygon's plane; along a line, just by
    its direction.  */
static void tex_slopes(struct vgx_gl *g, const struct vtx *v, int n)
{
	static const int at[3] = { A_S, A_T, A_Q };
	int i, k;

	memset(g->tx_d, 0, sizeof(g->tx_d));
	if (n == 2) {
		float dx = v[1].sx - v[0].sx, dy = v[1].sy - v[0].sy;
		float l = fabsf(dx) > fabsf(dy)? fabsf(dx) : fabsf(dy);
		for (k = 0; k < 3 && l > 0; k++)
			g->tx_d[0][k] = (v[1].a[at[k]] - v[0].a[at[k]]) / l;
		return;
	}
	for (i = 1; i + 1 < n; i++) {
		float x1 = v[i].sx - v[0].sx, y1 = v[i].sy - v[0].sy;
		float x2 = v[i + 1].sx - v[0].sx, y2 = v[i + 1].sy - v[0].sy;
		float d = x1 * y2 - x2 * y1;
		if (fabsf(d) < 1e-3f)
			continue;
		for (k = 0; k < 3; k++) {
			float a1 = v[i].a[at[k]] - v[0].a[at[k]];
			float a2 = v[i + 1].a[at[k]] - v[0].a[at[k]];
			g->tx_d[0][k] = (a1 * y2 - a2 * y1) / d;
			g->tx_d[1][k] = (a2 * x1 - a1 * x2) / d;
		}
		return;
	}
}

/*  One pixel: a[] its attributes (colours 0 to 255).  */
static void pixel(struct vgx_gl *g, int x, int y, float zf, const float *a)
{
	float b[NATTR];
	int32_t z = zf <= ZMIN? ZMIN : zf >= ZMAX? ZMAX : (int32_t)
	    floorf(zf + 0.5f);
	uint32_t v = 0;
	int i;

	if (g->tx_env != TV_NONE) {
		memcpy(b, a, sizeof(b));
		texture(g, b);
		a = b;
	}
	if (g->atest && a[A_A] < 0.5f)
		return;
	if (g->c->rmode & 8)
		v = a[A_CI] <= 0? 0 : (uint32_t) a[A_CI];
	else if (g->c->fog) {
		float f = a[A_FOG];
		for (i = 0; i < 4; i++) {
			float t = i < 3? a[i] + f * (g->c->fogc[i] - a[i]) :
			    a[i];
			v |= (uint32_t) (t <= 0? 0 : t >= 255? 255 :
			    t + 0.5f) << (8 * i);
		}
	} else
		for (i = 0; i < 4; i++)
			v |= (uint32_t) (a[i] <= 0? 0 : a[i] >= 255? 255 :
			    a[i] + 0.5f) << (8 * i);
	pixel_v(g, x, y, z, v);
}

/*  depthcue() at screen z.  */
static void cue(struct vcx *c, float z, float *a)
{
	int i;

	if (!c->cue)
		return;
	if (z < c->cr[0]) z = c->cr[0];
	if (z > c->cr[1]) z = c->cr[1];
	if (c->rmode & 8)
		a[A_CI] = c->cr[2] * z + c->cr[5];
	else
		for (i = 0; i < 3; i++)
			a[i] = c->cr[2 + i] * z + c->cr[5 + i];
}

/*  A row of pixels with constant attributes.  */
static void hline(struct vgx_gl *g, int x0, int x1, int y, float z,
	const float *a)
{
	struct vcx *c = g->c;
	int x;

	if (y < c->my0 || y > c->my1)
		return;
	if (x0 < c->mx0) x0 = c->mx0;
	if (x1 > c->mx1) x1 = c->mx1;
	if (x0 > x1)
		return;
	for (x = x0; x <= x1; x++)
		if (patbit(c, x, y))
			pixel(g, x, y, z, a);
	dirty(g, x0, y, x1, y);
}

static void plot(struct vgx_gl *g, int x, int y, float z, const float *a)
{
	struct vcx *c = g->c;

	if (x < c->mx0 || x > c->mx1 || y < c->my0 || y > c->my1)
		return;
	pixel(g, x, y, z, a);
	dirty(g, x, y, x, y);
}


/*  A pixel of which linesmooth() or pntsmooth() covers a part: that scales
    alpha, or becomes the low 4 bits of a colour index.  */
static void plot_cov(struct vgx_gl *g, int x, int y, float z,
	const float *a, float cov)
{
	float t[NATTR];

	if (cov <= 0)
		return;
	memcpy(t, a, sizeof(t));
	if (g->c->rmode & 8)
	{
		int i = (int) (cov * 15 + 0.5f);
		if (i == 0)
			return;
		t[A_CI] = (float) (((int) t[A_CI] & ~15) | i);
	} else
		t[A_A] *= cov;
	plot(g, x, y, z, t);
}


/*****************************************************************************/
/*  Primitives in screen coordinates  */


/*  Up to a pixel centre; what is meant to be halfway goes up.  */
static float snap(float f)
{
	return floorf(f + 0.502f);
}

/*  The first pixel to the right of an edge's crossing with row y.  One that
    the edge goes through belongs to the polygon with the point a little to
    the right of the centre and (a little more) above.  */
static int right_of(double x, double slope)
{
	double c = ceil(x);

	return to_int(c) + (c == x && slope >= 1);
}

/*  Where a polygon's edges cross a row, from the left.  */
#define	MAXCROSS	32
struct cross {
	double	x;
	float	z, a[NATTR];
	int	ix;
};

static int crossings(const struct vtx *v, int n, float y, struct cross *cr)
{
	struct cross t;
	int i, j, k, nc = 0;

	for (i = 0; i < n; i++) {
		const struct vtx *p = &v[i], *q = &v[(i + 1) % n];
		float f;
		if (p->sy > q->sy) {
			const struct vtx *s = p; p = q; q = s;
		}
		if (!(p->sy <= y && q->sy > y) || nc >= MAXCROSS)
			continue;
		f = (y - p->sy) / (q->sy - p->sy);
		t.x = p->sx + ((double) y - p->sy) *
		    ((double) q->sx - p->sx) / ((double) q->sy - p->sy);
		t.ix = right_of(t.x, ((double) q->sx - p->sx) /
		    ((double) q->sy - p->sy));
		t.z = p->sz + f * (q->sz - p->sz);
		for (k = 0; k < NATTR; k++)
			t.a[k] = p->a[k] + f * (q->a[k] - p->a[k]);
		for (j = nc++; j > 0 && (cr[j - 1].x > t.x ||
		    (cr[j - 1].x == t.x && cr[j - 1].ix > t.ix)); j--)
			cr[j] = cr[j - 1];
		cr[j] = t;
	}
	return nc;
}

/*  Of polymode(PYM_HOLLOW), is a filled pixel at the polygon's edge?  */
static int at_edge(struct vgx_gl *g, int x, int y)
{
	struct vcx *c = g->c;
	const uint32_t *p = &g->stamp[(YS - 1 - y) * XS + x];

	return (x > c->mx0 && p[-1] != g->nstamp) ||
	    (x < c->mx1 && p[1] != g->nstamp) ||
	    (y > c->my0 && p[XS] != g->nstamp) ||
	    (y < c->my1 && p[-XS] != g->nstamp);
}

/*  How far x, y is from the nearest edge, up to 1.  */
static float edge_dist(const struct vtx *v, int n, int x, int y)
{
	float m = 1;
	int i;

	for (i = 0; i < n; i++) {
		const struct vtx *p = &v[i], *q = &v[(i + 1) % n];
		float dx = q->sx - p->sx, dy = q->sy - p->sy;
		float ex = x - p->sx, ey = y - p->sy, l = dx * dx + dy * dy;
		float t = l > 0? (ex * dx + ey * dy) / l : 0, d;
		t = t > 0? (t < 1? t : 1) : 0;
		d = hypotf(ex - t * dx, ey - t * dy);
		if (d < m)
			m = d;
	}
	return m;
}

/*  A pixel in a polygon that isn't just filled.  */
static void fill_pixel(struct vgx_gl *g, const struct vtx *v, int n, int x,
	int y, float z, const float *a)
{
	if (g->fmode == F_MARK)
		g->stamp[(YS - 1 - y) * XS + x] = g->nstamp;
	else if (g->fmode == F_SHRINK)
		plot_cov(g, x, y, z, a, edge_dist(v, n, x, y));
	else if (at_edge(g, x, y))
		pixel(g, x, y, z, a);
}

/*  A polygon, convex or not, by its crossings of each row of pixel
    centres.  */
static void fill(struct vgx_gl *g, struct vtx *v, int n)
{
	struct vcx *c = g->c;
	struct cross cr[MAXCROSS];
	float ymin = 1e9, ymax = -1e9;
	int i, k, y, y0, y1;

	if (n < 3)
		return;
	raster_state(g);
	if (g->tx_env != TV_NONE)
		tex_slopes(g, v, n);
	for (i = 0; i < n; i++) {
		if (v[i].sy < ymin) ymin = v[i].sy;
		if (v[i].sy > ymax) ymax = v[i].sy;
	}
	y0 = ymin < c->my0? c->my0 : to_int(ceilf(ymin));
	y1 = ymax > c->my1 + 1? c->my1 : to_int(ceilf(ymax)) - 1;
	for (y = y0; y <= y1; y++) {
		int nc = crossings(v, n, y, cr);
		g->filled += ROWCOST;
		for (i = 0; i + 1 < nc; i += 2) {
			struct cross *l = &cr[i], *r = &cr[i + 1];
			float dx = r->x - l->x, d[NATTR], a[NATTR], z, dz, o;
			int x0 = l->ix < c->mx0? c->mx0 : l->ix;
			int x1 = r->ix > c->mx1 + 1? c->mx1 : r->ix - 1, x;
			if (x0 > x1)
				continue;
			o = x0 - l->x;
			dz = dx > 0? (r->z - l->z) / dx : 0;
			z = l->z + dz * o;
			if (dx <= 0)
				dx = 1;
			for (k = 0; k < NATTR; k++) {
				d[k] = (r->a[k] - l->a[k]) / dx;
				a[k] = l->a[k] + d[k] * o;
			}
			for (x = x0; x <= x1; x++) {
				if (g->fmode == F_MARK || patbit(c, x, y)) {
					if (g->fmode == F_ALL)
						pixel(g, x, y, z, a);
					else
						fill_pixel(g, v, n, x, y, z, a);
				}
				z += dz;
				for (k = 0; k < NATTR; k++)
					a[k] += d[k];
			}
			g->filled += x1 - x0 + 1;
			dirty(g, x0, y, x1, y);
		}
	}
}

/*  A part of an edge, over dy of a row's height, from x0 to x1 (0 is the left
    side of the first of the row's w pixels): what is to the right of it, as
    the changes from each pixel to the next.  */
static void edge_cover(double *d, int w, double x0, double x1, double dy)
{
	double x, e, h;
	int i;

	if (x0 > x1) {
		x = x0; x0 = x1; x1 = x;
	}
	if (x0 >= w)
		return;
	if (x1 <= 0) {
		d[0] += dy;
		return;
	}
	h = x1 > x0? dy / (x1 - x0) : 0;
	if (x0 < 0) {
		d[0] += h * -x0;
		dy -= h * -x0;
		x0 = 0;
	}
	if (x1 > w)
		x1 = w;
	for (x = x0, i = (int) x0; i < w; i++, x = e) {
		double part;
		e = x1 < i + 1? x1 : i + 1;
		part = h != 0? h * (e - x) : dy;
		d[i] += part * (1 - ((x + e) / 2 - i));
		d[i + 1] += part * ((x + e) / 2 - i);
		if (e >= x1)
			break;
	}
}

/*
 *  polysmooth(PYSM_ON):  each pixel that the polygon touches, with the part
 *  of it (a square around its centre) that is covered.  Two polygons with a
 *  common edge cover its pixels to 100% together, as the GL Programming Guide
 *  (vol. II, 15.3.3) wants for blendfunction(BF_MIN_SA_MDA, BF_ONE).
 *
 *  Where the centre is outside, the colour and z are those of the nearest
 *  place in the polygon, along the row (inferred).
 */
static void fill_smooth(struct vgx_gl *g, struct vtx *v, int n)
{
	struct vcx *c = g->c;
	struct cross cr[MAXCROSS];
	double d[XS + 1];
	float ymin = 1e9, ymax = -1e9;
	int i, k, x, y, y0, y1, w = c->mx1 - c->mx0 + 1;

	if (n < 3 || w <= 0)
		return;
	for (i = 0; i < n; i++) {
		if (!(fabsf(v[i].sx) < 1e6f && fabsf(v[i].sy) < 1e6f)) {
			fill(g, v, n);
			return;
		}
		if (v[i].sy < ymin) ymin = v[i].sy;
		if (v[i].sy > ymax) ymax = v[i].sy;
	}
	raster_state(g);
	if (g->tx_env != TV_NONE)
		tex_slopes(g, v, n);
	y0 = clampi((int) floorf(ymin + 0.5f), c->my0, YS);
	y1 = clampi((int) ceilf(ymax - 0.5f), -1, c->my1);
	memset(d, 0, (w + 1) * sizeof(d[0]));
	for (y = y0; y <= y1; y++) {
		double sum = 0, xmin = w, xmax = 0;
		float cy = y;
		int nc, x0, x1;

		g->filled += ROWCOST;
		for (i = 0; i < n; i++) {
			const struct vtx *p = &v[i], *q = &v[(i + 1) % n];
			double sign = 1, a, b, xa, xb, m;
			if (p->sy > q->sy) {
				const struct vtx *t = p; p = q; q = t;
				sign = -1;
			}
			a = p->sy > y - 0.5? p->sy : y - 0.5;
			b = q->sy < y + 0.5? q->sy : y + 0.5;
			if (!(a < b))
				continue;
			m = ((double) q->sx - p->sx) / ((double) q->sy - p->sy);
			xa = p->sx + (a - p->sy) * m + 0.5 - c->mx0;
			xb = p->sx + (b - p->sy) * m + 0.5 - c->mx0;
			if (xa < xmin) xmin = xa;
			if (xb < xmin) xmin = xb;
			if (xa > xmax) xmax = xa;
			if (xb > xmax) xmax = xb;
			edge_cover(d, w, xa, xb, sign * (b - a));
		}
		x0 = xmin > 0? (int) xmin : 0;
		x1 = xmax < w? (int) xmax : w - 1;
		if (x0 > x1)
			continue;

		/*  The last row that crosses the polygon, or the first:  */
		if (cy >= ymax) cy = nextafterf(ymax, ymin);
		if (cy < ymin) cy = ymin;
		nc = crossings(v, n, cy, cr);
		for (x = x0; x <= x1; x++) {
			float cov, best = 1e9, f = 0, a[NATTR], z;
			struct cross *l = NULL;
			sum += d[x];
			cov = fabs(sum);
			if (cov < 1.0f / 512 || !patbit(c, x + c->mx0, y))
				continue;
			for (i = 0; i + 1 < nc; i += 2) {
				double px = x + c->mx0, len;
				float o = px < cr[i].x? cr[i].x - px :
				    px > cr[i + 1].x? px - cr[i + 1].x : 0;
				if (l != NULL && o >= best)
					continue;
				best = o;
				l = &cr[i];
				len = l[1].x - l->x;
				f = len > 0? (px - l->x) / len : 0;
				f = f > 0? (f < 1? f : 1) : 0;
			}
			if (l == NULL)
				continue;
			z = l->z + f * (l[1].z - l->z);
			for (k = 0; k < NATTR; k++)
				a[k] = l->a[k] + f * (l[1].a[k] - l->a[k]);
			plot_cov(g, x + c->mx0, y, z, a, cov > 0.999f? 1 : cov);
		}
		/*  (edge_cover() changed no others)  */
		memset(d + x0, 0, (x1 - x0 + 2) * sizeof(d[0]));
		g->filled += x1 - x0 + 1;
	}
}

/*  A line, both ends included.  The line style starts anew with each: that
    is resetls(TRUE), the default (FALSE isn't done).

    A smooth line is always one pixel wide.  The width that comes with it isn't
    linewidth()'s, which libgl keeps back until linesmooth(SML_OFF), but how many
    pixels to touch at each step: linesmooth() sends 2, or 3 with SML_SMOOTHER.
    The coverage is that of a rectangle around the line (GL Programming Guide
    vol. II, 15.3.2).  Its width is along the minor axis, or with SML_SMOOTHER,
    where the VGX goes by the slope (linesmooth(3G)), across the line; both, and
    that the areas are exact, are inferred.

    Without SML_ENDCORRECT a smooth line has a whole number of steps, from one
    end's pixel to the one before the other's.  With it, it is as long as its
    ends say (linesmooth(3G)), in RGB mode only: libgl always sends the hint, so
    it is the board that ignores it for colour indices.  A step then counts for
    the part of it that the line goes over; that this is an exact share too, and
    that the ends are cut along the minor axis, as the sides are measured, is
    inferred.  */
static void line(struct vgx_gl *g, struct vtx *p, struct vtx *q)
{
	struct vcx *c = g->c;
	float x0 = p->sx, y0 = p->sy, dx = q->sx - x0, dy = q->sy - y0;
	float l = fabsf(dx) > fabsf(dy)? fabsf(dx) : fabsf(dy), a[NATTR];
	int i, k, k0, k1, n, w = to_int(c->lw + 0.5f);
	int x, y, sx, sy, ex, ey, err;
	int steep = fabsf(dy) > fabsf(dx);
	int smooth = c->lnsmooth && (c->rmode & 2);
	int ends = smooth && (c->lnsmooth & 4) && !(c->rmode & 8);
	float half = 0.5f;		/*  half a smooth line's width  */

	if (w < 1) w = 1;
	if (!(l <= 8 * XS))		/*  (or not a number)  */
		return;
	raster_state(g);
	if (g->tx_env != TV_NONE) {
		struct vtx e[2];
		e[0] = *p; e[1] = *q;
		tex_slopes(g, e, 2);
	}
	if (!smooth) {
		x = to_int(floorf(x0 + 0.5f)); y = to_int(floorf(y0 + 0.5f));
		ex = to_int(floorf(q->sx + 0.5f)) - x;
		ey = to_int(floorf(q->sy + 0.5f)) - y;
		sx = ex > 0? 1 : -1; sy = ey > 0? 1 : -1;
		ex = abs(ex); ey = abs(ey);
		n = ex > ey? ex : ey;
		err = ex - ey;
	} else {		/*  (without the right or top end)  */
		if ((steep? dy : dx) < 0) {
			struct vtx *t = p; p = q; q = t;
			x0 = p->sx; y0 = p->sy; dx = -dx; dy = -dy;
		}
		x = y = sx = sy = ex = ey = err = 0;
		if (w > 2 && l > 0)
			half = 0.5f * hypotf(dx, dy) / l;
		l = steep? floorf(y0 + 0.5f) - y0 : floorf(x0 + 0.5f) - x0;
		n = to_int(steep? floorf(q->sy + 0.5f) - floorf(y0 + 0.5f) :
		    floorf(q->sx + 0.5f) - floorf(x0 + 0.5f)) - 1 + ends;
	}
	g->filled += n + 1;
	for (i = 0; i <= n; i++) {
		float f = n? (float) i / n : 0, m = 0, part = 1;
		if (smooth) {
			float len = steep? dy : dx, at = i + l;
			if (ends) {	/*  what the line covers of the step  */
				float lo = at - 0.5f, hi = at + 0.5f;
				if (lo < 0) lo = 0;
				if (hi > len) hi = len;
				part = hi - lo;
				if (!(part > 0))
					continue;
				at = (lo + hi) / 2;
			}
			f = at / len;
			m = steep? x0 + f * dx : y0 + f * dy;
			/*  A pixel's centre can be beyond the line's end; the
			    colour and z there are those of the end:  */
			f = f < 0? 0 : f > 1? 1 : f;
			x = to_int(floorf(x0 + 0.5f)) + (steep? 0 : i);
			y = to_int(floorf(y0 + 0.5f)) + (steep? i : 0);
		} else if (i > 0) {	/*  Bresenham's  */
			int e2 = 2 * err;
			if (e2 >= -ey) { err -= ey; x += sx; }
			if (e2 <= ex) { err += ex; y += sy; }
		}
		if (c->ls != 0xffff) {
			int on = c->ls & (0x8000 >>	/*  bit 15 first  */
			    ((i / c->lsrep) & 15));
			if (!on)
				continue;
		}
		for (k = 0; k < NATTR; k++)
			a[k] = p->a[k] + f * (q->a[k] - p->a[k]);
		if (smooth) {
			int im = to_int(floorf(m - half + 0.5f));
			g->filled += 2;		/*  (3 pixels a step)  */
			for (k = im; k < im + 3; k++) {
				float lo = m - half, hi = m + half;
				if (lo < k - 0.5f) lo = k - 0.5f;
				if (hi > k + 0.5f) hi = k + 0.5f;
				plot_cov(g, steep? k : x, steep? y : k,
				    p->sz + f * (q->sz - p->sz), a,
				    hi <= lo? 0 : (hi - lo) * part);
			}
			continue;
		}
		/*  Only what is in the mask of a wide line:  */
		if (steep? y < c->my0 || y > c->my1 : x < c->mx0 || x > c->mx1)
			continue;
		k0 = (steep? c->mx0 - x : c->my0 - y);
		k1 = (steep? c->mx1 - x : c->my1 - y);
		if (k0 < -(w / 2)) k0 = -(w / 2);
		if (k1 > w - w / 2 - 1) k1 = w - w / 2 - 1;
		if (k1 >= k0)
			g->filled += k1 - k0 + 1;
		for (k = k0; k <= k1; k++)
			plot(g, steep? x + k : x, steep? y : y + k,
			    p->sz + f * (q->sz - p->sz), a);
	}
}

/*  The part of the circle one pixel across, centred on px, py, that is in the
    pixel x, y.  */
static float circle_cover(float px, float py, int x, int y)
{
	float lo = y - 0.5f > py - 0.5f? y - 0.5f : py - 0.5f;
	float hi = y + 0.5f < py + 0.5f? y + 0.5f : py + 0.5f;
	float h = (hi - lo) / 64, sum = 0;
	int i;

	if (!(h > 0))
		return 0;
	for (i = 0; i < 64; i++) {
		float d = lo + (i + 0.5f) * h - py, w, l, r;
		w = sqrtf(d * d < 0.25f? 0.25f - d * d : 0);
		l = px - w > x - 0.5f? px - w : x - 0.5f;
		r = px + w < x + 0.5f? px + w : x + 0.5f;
		if (r > l)
			sum += r - l;
	}
	return sum * h;
}

static void point(struct vgx_gl *g, struct vtx *p)
{
	struct vcx *c = g->c;
	int w = to_int(c->ptsize + 0.5f), x, y, x1, y1;
	int x0 = to_int(snap(p->sx)), y0 = to_int(snap(p->sy));

	if (w < 1) w = 1;
	raster_state(g);
	memset(g->tx_d, 0, sizeof(g->tx_d));
	/*  A smooth point: a circle one pixel across (GL Programming Guide vol. II,
	    15.3.1).  As for lines, the size that pntsmooth() sends, 2 or with
	    SMP_SMOOTHER 3, isn't the circle's; what the latter does isn't
	    known, so that hint is ignored.  */
	if (c->ptsmooth && (c->rmode & 1)) {
		float px = c->subpixel? p->sx : x0, py = c->subpixel? p->sy : y0;
		x0 = to_int(floorf(px)); y0 = to_int(floorf(py));
		for (y = y0; y <= y0 + 1; y++)
			for (x = x0; x <= x0 + 1; x++) {
				if (x < c->mx0 || x > c->mx1 ||
				    y < c->my0 || y > c->my1)
					continue;
				g->filled += 16;	/*  (the time it takes)  */
				plot_cov(g, x, y, p->sz, p->a,
				    circle_cover(px, py, x, y));
			}
		return;
	}
	/*  (Only what is in the mask of a large one.)  */
	x1 = clampi(x0 + w / 2, -1, c->mx1);
	y1 = clampi(y0 + w / 2, -1, c->my1);
	x0 = clampi(x0 - (w - 1) / 2, c->mx0, XS);
	y0 = clampi(y0 - (w - 1) / 2, c->my0, YS);
	if (x1 >= x0 && y1 >= y0)
		g->filled += (int64_t) (x1 - x0 + 1) * (y1 - y0 + 1);
	for (y = y0; y <= y1; y++)
		for (x = x0; x <= x1; x++)
			plot(g, x, y, p->sz, p->a);
}


/*****************************************************************************/
/*  Vertices  */


/*  Highlights and spotlights fall off as a power of a cosine.  libgl works
    that out (gl_compute_specular_table(), gl_compute_spotlight_table()) and
    sends tables: 256 values for each side of the material, 32 for a light, that
    go from a cosine called "start" here, below which there is nothing, to 1.
    A scale makes steps of the cosine less start: 256 to the end for the
    material and 30.999 for a light.  So the first is inferred to be looked up
    as it is and the second with interpolation, as only that never needs a
    value after the last.  */
static float table(const float *t, int n, float scale, float start, float x)
{
	float p = (x - start) * scale;
	int i;

	if (!(p >= 0))
		return 0;
	i = p < n - 1? (int) p : n - 1;
	if (n == 32 && i < n - 1)
		return t[i] + (p - i) * (t[i + 1] - t[i]);
	return t[i];
}

/*  out: r, g, b, alpha and the colour index  */
static void light_side(struct vcx *c, const float *pos, const float *n,
	const struct mat *m, float *out)
{
	int i, k, l = c->first;
	float di = 0, si = 0;

	for (i = 0; i < 3; i++)
		out[i] = m->emission[i] + m->ambient[i] * c->ambsum[i];
	out[3] = m->diffuse[3];
	for (k = 0; k < c->nlights && l >= 0 && l < 32; k++) {
		struct light *li = &c->light[l];
		float d[3], len = 0, nl = 0, nh = 0, h[3], e[3] = { 0, 0, 1 };
		float att = 1, hl = 0;
		for (i = 0; i < 3; i++) {
			d[i] = li->pos[i];
			if (li->pos[3] != 0)
				d[i] = d[i] / li->pos[3] - pos[i];
			len += d[i] * d[i];
		}
		len = sqrtf(len);
		if (len > 0)
			for (i = 0; i < 3; i++) d[i] /= len;
		if (li->pos[3] != 0) {
			att = c->att[0] + c->att[1] * len +
			    c->att[2] * len * len;
			att = att > 0? 1 / att : 1;
		}
		if (li->spot >= 0) {
			float cs = -(d[0] * li->dir[0] + d[1] * li->dir[1] +
			    d[2] * li->dir[2]);
			att *= table(c->spottab[li->spot], 32, li->scale,
			    li->start, cs);
		}
		if (c->localviewer) {
			float el = sqrtf(pos[0] * pos[0] + pos[1] * pos[1] +
			    pos[2] * pos[2]);
			if (el > 0)
				for (i = 0; i < 3; i++) e[i] = -pos[i] / el;
		}
		for (i = 0; i < 3; i++) {
			nl += n[i] * d[i];
			h[i] = d[i] + e[i];
			hl += h[i] * h[i];
		}
		hl = sqrtf(hl);
		for (i = 0; i < 3 && hl > 0; i++)
			nh += n[i] * h[i] / hl;
		if (nl > 0) {
			float s = att * table(c->hltab[m != &c->mat[0]], 256,
			    m->scale, m->start, nh);
			for (i = 0; i < 3; i++)
				out[i] += (att * nl * m->diffuse[i] +
				    s * m->specular[i]) * li->col[i];
			/*  the colour index takes no notice of the light's
			    colour (Programming Guide, 9)  */
			di += att * nl;
			si += s;
		}
		l = li->next;
	}
	di = di > 1? 1 : di;
	si = si > 1? 1 : si;
	/*  libgl sends the diffuse and specular index less the ambient one.
	    That the specular light takes the place of the diffuse is inferred
	    from that.  */
	out[4] = m->ci[0] + di * (1 - si) * m->ci[1] + si * m->ci[2];
	for (i = 0; i < 4; i++)
		out[i] = out[i] <= 0? 0 : out[i] * 255;
}

/*  lmcolor():  libgl sends gl.h's number as it is.  While lighting is on, an
    RGB colour sets a part of the material instead of the current colour, unless
    the mode is LMC_COLOR (lmcolor(3G)).  */
enum { LMC_COLOR, LMC_EMISSION, LMC_AMBIENT, LMC_DIFFUSE, LMC_SPECULAR, LMC_AD,
	LMC_NULL };

/*  Is a vertex lit?  With LMC_COLOR only if a normal came after the colour.  */
static int is_lit(const struct vcx *c)
{
	return c->lit && (c->litcol || c->lmcolor != LMC_COLOR);
}

/*  The fog at z in eye coordinates (Graphics Library Programming Guide, vol.
    II, 13.2.3).  IRIX 3.3 has the first kind only.  5.3's libgl sends the
    other ones, too, and FG_PIX_... as types 2 and 3; the guide says that only
    the SkyWriter and the RealityEngine do fog by the pixel.  */
static float fog_factor(const struct vcx *c, float z)
{
	float f;

	switch (c->fogtype) {
	case 0: return 1 - expf(5.5f * c->fogd * z);
	case 1: return 1 - expf(5.5f * c->fogp[0] * z * z);	/*  (< 0)  */
	default:
		f = c->fogp[1] - c->fogp[0];
		f = f == 0? 0 : 1 - (c->fogp[1] + z) / f;
		return f > 1? 1 : f;
	}
}

/*  A vertex in object coordinates, with the current attributes.  */
static void make_vertex(struct vgx_gl *g, struct vtx *v, const float *p)
{
	struct vcx *c = g->c;
	float r[4];
	int i;

	m_update(c);
	m_vec(r, p, c->total);
	v->x = r[0]; v->y = r[1]; v->z = r[2]; v->w = r[3];
	for (i = 0; i < 4; i++)
		v->a[i] = c->col[i];
	v->a[A_CI] = c->ci;
	v->a[A_FOG] = 0;
	r[0] = c->st[0]; r[1] = c->st[1]; r[2] = 0; r[3] = 1;
	for (i = 0; i < 2; i++)
		if (c->tg_on[i]) {
			float e[4];
			if (c->tg_eye[i])
				m_vec(e, p, c->mv[c->mvp]);
			else
				memcpy(e, p, sizeof(e));
			r[i] = e[0] * c->tg_plane[i][0] + e[1] *
			    c->tg_plane[i][1] + e[2] * c->tg_plane[i][2] +
			    e[3] * c->tg_plane[i][3];
		}
	m_vec(r, r, c->tex);
	v->a[A_S] = r[0]; v->a[A_T] = r[1]; v->a[A_Q] = r[3];
	if (is_lit(c)) {
		float e[4], n[3];
		m_vec(e, p, c->mv[c->mvp]);
		light_side(c, e, c->n, &c->mat[0], v->a);
		if (c->twoside) {
			for (i = 0; i < 3; i++) n[i] = -c->n[i];
			light_side(c, e, n, &c->mat[c->backmat], v->back);
		}
	}
	if (c->fog) {
		float e[4];
		m_vec(e, p, c->mv[c->mvp]);
		v->a[A_FOG] = fog_factor(c, e[2]);
		if (v->a[A_FOG] < 0)
			v->a[A_FOG] = 0;
	}
	if (c->clip_on) {
		float e[4];
		m_vec(e, p, c->mv[c->mvp]);
		for (i = 0; i < 6; i++)
			v->cd[i] = e[0] * c->clip[i][0] +
			    e[1] * c->clip[i][1] + e[2] * c->clip[i][2] +
			    e[3] * c->clip[i][3];
	}
}

/*  A plane of clipplane() or texgen() to eye coordinates: multiplied by the
    inverse of the matrix in use, so this solves mv * e = p.  */
static void eye_plane(struct vcx *c, float *r, const float *p)
{
	double a[4][5], t;
	int i, j, l;

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 4; j++)
			a[i][j] = c->mv[c->mvp][4 * i + j];
		a[i][4] = p[i];
	}
	for (i = 0; i < 4; i++) {
		for (l = i, j = i + 1; j < 4; j++)
			if (fabs(a[j][i]) > fabs(a[l][i]))
				l = j;
		if (a[l][i] == 0)
			return;
		for (j = 0; j < 5; j++) {
			t = a[i][j]; a[i][j] = a[l][j]; a[l][j] = t;
		}
		for (l = 0; l < 4; l++) {
			t = a[l][i] / a[i][i];
			for (j = i; l != i && j < 5; j++)
				a[l][j] -= t * a[i][j];
		}
	}
	for (i = 0; i < 4; i++)
		r[i] = a[i][4] / a[i][i];
}

/*  To the screen, and depthcue().  */
static void project(struct vcx *c, struct vtx *v, int dosnap)
{
	float iw = v->w != 0? 1 / v->w : 1;

	v->sx = v->x * iw * c->vhx + c->vcx;
	v->sy = v->y * iw * c->vhy + c->vcy;
	v->sz = v->z * iw * c->vzh + c->vzc;
	if (dosnap && !c->subpixel) {
		v->sx = snap(v->sx);
		v->sy = snap(v->sy);
	}
	cue(c, v->sz, v->a);
	v->a[A_S] *= iw; v->a[A_T] *= iw; v->a[A_Q] *= iw;

	/*  Colours are cut at 1.0 only now, after the clipping (K. Akeley and
	    T. Jermoluk, High-Performance Polygon Rendering, 3.2.2, about the
	    GT; inferred for the VGX).  */
	if (!(c->rmode & 8)) {
		int i;
		for (i = 0; i < 4; i++) {
			if (v->a[i] > 255) v->a[i] = 255;
			if (v->back[i] > 255) v->back[i] = 255;
		}
	}
}

/*  The distance to clipping plane k: x, y, z >= -w and <= w, and from 6 on
    those of clipplane().  */
#define	NCLIP(c)	((c)->clip_on? 12 : 6)
#define	CLIPPED(c, k)	((k) < 6 || ((c)->clip_on & (1 << ((k) - 6))))
static float cdist(const struct vtx *v, int k)
{
	float t = k < 2? v->x : k < 4? v->y : v->z;

	if (k >= 6)
		return v->cd[k - 6];

	return k & 1? v->w - t : v->w + t;
}

static void lerp(struct vtx *r, const struct vtx *p, const struct vtx *q,
	float f)
{
	int i;

	r->x = p->x + f * (q->x - p->x);
	r->y = p->y + f * (q->y - p->y);
	r->z = p->z + f * (q->z - p->z);
	r->w = p->w + f * (q->w - p->w);
	for (i = 0; i < NATTR; i++)
		r->a[i] = p->a[i] + f * (q->a[i] - p->a[i]);
	for (i = 0; i < 5; i++)
		r->back[i] = p->back[i] + f * (q->back[i] - p->back[i]);
	for (i = 0; i < 6; i++)
		r->cd[i] = p->cd[i] + f * (q->cd[i] - p->cd[i]);
}


/*
 *  pick(), gselect(), feedback() and bbox2():  nothing is drawn then, and
 *  the GM keeps records of what would have been.
 *
 *  For pick() and gselect() (command 380) that is the name stack, whenever
 *  the names change or picking ends and something was hit since the last
 *  change: the number of names and the names, 16 bits each.  For feedback()
 *  and bbox2() (command 650) it is 32-bit floats: the type, the number of
 *  floats that follow, and for each vertex x, y, z, r, g, b, a, s and t
 *  (Graphics Library Programming Guide, vol. II, 007-1702-020, 17.3);
 *  polygons come as triangles, which bbox2() in libgl relies on.
 *
 *  They go to the host in the context's readback buffer, after a word that
 *  is not 0 and the length in bytes.  bbox2() waits for that word itself;
 *  the others are asleep in the kernel, which wants message 61 with the
 *  context and whether this was the last part, and then sets the buffer's
 *  first word, or the context's word of pickready[], to 0.
 */
enum { FB_POINT = 1, FB_LINE, FB_POLYGON, FB_CMOV, FB_PASSTHROUGH };

static void rec_put(struct vgx_gl *g, uint32_t v, int bytes)
{
	struct recbuf *r = &g->recbuf[g->cx];

	if (r->n + bytes > r->size) {
		if (r->size >= RECMAX)
			return;
		r->size = r->size? 2 * r->size : 4096;
		CHECK_ALLOCATION(r->b = (uint8_t *) realloc(r->b, r->size));
	}
	while (bytes-- > 0)
		r->b[r->n++] = v >> (8 * bytes);
}

static void rec_float(struct vgx_gl *g, float f)
{
	uint32_t v;

	memcpy(&v, &f, 4);
	rec_put(g, v, 4);
}

/*  Something was hit; n vertices of it, in screen coordinates.  */
static void record(struct vgx_gl *g, int type, const struct vtx *v, int n)
{
	int i, k, ci = g->c->rmode & 8;

	g->c->hit = 1;
	if (g->c->rec == R_SELECT)
		return;
	rec_float(g, type);
	rec_float(g, 9 * n);
	for (i = 0; i < n; i++, v++) {
		rec_float(g, v->sx);
		rec_float(g, v->sy);
		rec_float(g, v->sz);
		for (k = 0; k < 4; k++)
			rec_float(g, ci? (k? 0 : v->a[A_CI]) : v->a[k]);
		rec_float(g, v->a[A_S]);
		rec_float(g, v->a[A_T]);
	}
}

/*  Before the names change, and at the end.  */
static void record_names(struct vgx_gl *g)
{
	struct vcx *c = g->c;
	int i;

	if (c->rec == R_SELECT && c->hit) {
		rec_put(g, c->nnames, 2);
		for (i = 0; i < c->nnames; i++)
			rec_put(g, c->names[i], 2);
	}
	c->hit = 0;
}

static uint32_t rd32(struct vgx_gl *g, uint32_t a)
{
	uint8_t b[4];

	g->mem(g->extra, a, b, 4, 0);
	return ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

static void wr32(struct vgx_gl *g, uint32_t a, uint32_t v)
{
	uint8_t b[4] = { v >> 24, v >> 16, v >> 8, v };

	g->mem(g->extra, a, b, 4, 1);
}

/*  Sends the next part, when the host has taken the one before.  */
static void record_send(struct vgx_gl *g, int cx)
{
	struct recbuf *r = &g->recbuf[cx];
	uint32_t p = rd32(g, GMSTAT_FEEDP + 4 * cx), ready;
	uint8_t m[8];
	int n = r->n - r->pos;

	ready = GMSTAT_PICKREADY + 4 * cx;
	if (r->sent && rd32(g, p) != 0 && rd32(g, ready) != 0)
		return;
	if ((r->sent && n <= 0) || p == 0) {
		r->n = r->pos = r->sent = r->busy = 0;
		return;
	}
	if (n > RECPART)
		n = RECPART;
	if (n > 0)
		g->mem(g->extra, p + 8, r->b + r->pos, n, 1);
	r->pos += n;
	r->last = n;
	r->sent = 1;
	wr32(g, p + 4, n);
	wr32(g, ready, 1);
	wr32(g, p, 1);
	memset(m, 0, 8);
	m[3] = cx;
	m[7] = r->pos == r->n;
	g->msg(g->extra, GMMSG_FEEDBACK, m, 8);
}

/*  Context cx is stored, to go on in another one, with another buffer: a part
    that the host hasn't taken is sent again from there.  */
static void record_untaken(struct vgx_gl *g, int cx)
{
	struct recbuf *r = &g->recbuf[cx];
	uint32_t p = rd32(g, GMSTAT_FEEDP + 4 * cx);

	if (!r->busy || !r->sent || p == 0 || rd32(g, p) == 0 ||
	    rd32(g, GMSTAT_PICKREADY + 4 * cx) == 0)
		return;
	r->pos -= r->last;
	r->sent = 0;
	wr32(g, GMSTAT_PICKREADY + 4 * cx, 0);
	wr32(g, p, 0);
}

static void record_start(struct vgx_gl *g, enum record rec)
{
	struct recbuf *r = &g->recbuf[g->cx];

	g->c->rec = rec;
	g->c->hit = 0;
	r->n = r->pos = r->sent = r->busy = 0;
}

static void record_end(struct vgx_gl *g)
{
	struct recbuf *r = &g->recbuf[g->cx];
	enum record rec = g->c->rec;
	uint32_t p = rd32(g, GMSTAT_FEEDP + 4 * g->cx);

	record_names(g);
	g->c->rec = R_NONE;
	if (rec == R_BBOX) {
		if (p == 0)
			return;
		if (r->n > RECPART)
			r->n = RECPART;
		if (r->n > 0)
			g->mem(g->extra, p + 8, r->b, r->n, 1);
		wr32(g, p + 4, r->n);
		wr32(g, p, 1);
		r->n = 0;
	} else {
		/*  Without a start the host waits too: for nothing, not for
		    what is left of the last time.  */
		if (rec == R_NONE)
			r->n = r->pos = r->sent = 0;
		r->busy = 1;
		record_send(g, g->cx);
	}
}

/*  To be called now and then.  */
static void record_poll(struct vgx_gl *g)
{
	int i;

	for (i = 0; i < NCX; i++)
		if (g->recbuf[i].busy)
			record_send(g, i);
}

static void do_line(struct vgx_gl *g, const struct vtx *pp,
	const struct vtx *qq)
{
	struct vcx *c = g->c;
	struct vtx p = *pp, q = *qq, t;
	int k;

	if (c->flat)
		memcpy(p.a, q.a, NFLAT * sizeof(float));
	for (k = 0; k < NCLIP(c); k++) {
		if (!CLIPPED(c, k))
			continue;
		/*  A little more than the viewport: rounding must not lose
		    the lines on its edge.  The cut is at the edge itself: a
		    little outside, snap() would take the end past the left or
		    bottom edge.  At the right and top the edge is halfway to the
		    next pixel, and the end does go there: the viewport is up to
		    but without right + 0.5 (GL Programming Guide vol. I, 7).  What
		    a VGX does with that end isn't known.  */
		float dp = cdist(&p, k), dq = cdist(&q, k);
		int op = dp < -1e-5f * fabsf(p.w), oq = dq < -1e-5f * fabsf(q.w);
		if (op && oq)
			return;
		if (op) {
			lerp(&t, &p, &q, dq > 0? dp / (dp - dq) : 1); p = t;
		} else if (oq) {
			lerp(&t, &p, &q, dp > 0? dp / (dp - dq) : 0); q = t;
		}
	}
	project(c, &p, !c->rec);
	project(c, &q, !c->rec);
	if (c->rec) {
		struct vtx v[2];
		v[0] = p; v[1] = q;
		record(g, FB_LINE, v, 2);
	} else
		line(g, &p, &q);
}

static void do_point(struct vgx_gl *g, const struct vtx *pp)
{
	struct vtx p = *pp;
	int k;

	for (k = 0; k < NCLIP(g->c); k++)
		if (CLIPPED(g->c, k) && cdist(&p, k) < -1e-5f * fabsf(p.w))
			return;
	project(g->c, &p, 0);
	if (g->c->rec)
		record(g, FB_POINT, &p, 1);
	else
		point(g, &p);
}

static int convex(const struct vtx *v, int n)
{
	int i, sign = 0, turns = 0, dir = 0;

	for (i = 0; i < n; i++) {
		const struct vtx *a = &v[i], *b = &v[(i + 1) % n];
		const struct vtx *c = &v[(i + 2) % n];
		float x = (b->sx - a->sx) * (c->sy - b->sy) -
		    (b->sy - a->sy) * (c->sx - b->sx);
		int s = x > 0? 1 : x < 0? -1 : 0;
		int d = b->sy > a->sy? 1 : b->sy < a->sy? -1 : 0;
		if (s != 0 && sign == -s)
			return 0;
		if (s != 0)
			sign = s;
		if (d != 0 && dir != 0 && d != dir)
			turns ++;
		if (d != 0)
			dir = d;
	}
	return turns <= 2;
}

static void do_poly(struct vgx_gl *g, const struct vtx *pv, int n,
	int outline)
{
	struct vcx *c = g->c;
	static struct vtx b[2][MAXPOLY + 8];
	int i, k, m, cur = 0;

	if (n > MAXPOLY)
		n = MAXPOLY;
	if (n < 1)
		return;
	memcpy(b[0], pv, n * sizeof(struct vtx));
	if (c->flat)
		for (i = 0; i + 1 < n; i++)
			memcpy(b[0][i].a, b[0][n - 1].a, NFLAT * sizeof(float)),
			memcpy(b[0][i].back, b[0][n - 1].back,
			    sizeof(b[0][i].back));
	for (k = 0; k < NCLIP(c) && n > 0; k++) {
		struct vtx *s = b[cur], *d = b[cur ^ 1];
		if (!CLIPPED(c, k))
			continue;
		for (i = 0; i < n; i++)
			if (cdist(&s[i], k) < -1e-5f * fabsf(s[i].w))
				break;
		if (i == n)
			continue;
		for (i = m = 0; i < n; i++) {
			struct vtx *p = &s[i], *q = &s[(i + 1) % n];
			float dp = cdist(p, k), dq = cdist(q, k);
			if (dp >= 0 && m < MAXPOLY + 8)
				d[m++] = *p;
			if ((dp >= 0) != (dq >= 0) && m < MAXPOLY + 8)
				lerp(&d[m++], p, q, dp / (dp - dq));
		}
		n = m;
		cur ^= 1;
	}
	if (n < 1)
		return;
	for (i = 0; i < n; i++)
		project(c, &b[cur][i], !c->rec);
	if (c->backface || c->frontface || (c->twoside && c->lit)) {
		float area = 0;
		for (i = 0; i < n; i++) {
			struct vtx *p = &b[cur][i], *q = &b[cur][(i + 1) % n];
			area += p->sx * q->sy - q->sx * p->sy;
		}
		if ((c->backface && area <= 0) || (c->frontface && area >= 0))
			return;
		if (c->twoside && is_lit(c) && area < 0)
			for (i = 0; i < n; i++)
				memcpy(b[cur][i].a, b[cur][i].back,
				    sizeof(b[cur][i].back));
	}
	if (c->rec) {
		struct vtx t[3];
		t[0] = b[cur][0];
		for (i = 1; i + 1 < n; i++) {
			t[1] = b[cur][i]; t[2] = b[cur][i + 1];
			record(g, FB_POLYGON, t, 3);
		}
		return;
	}
	if (c->polymode == PYM_POINT) {
		for (i = 0; i < n; i++)
			point(g, &b[cur][i]);
		return;
	}
	if (c->polymode == PYM_LINE) {
		for (i = 0; i < n; i++)
			line(g, &b[cur][i], &b[cur][(i + 1) % n]);
		return;
	}
	if (c->polymode == PYM_HOLLOW) {
		/*  (A VGX uses the stencil for this.)  */
		if (++g->nstamp == 0)
			g->nstamp = 1;
		g->fmode = F_MARK;
		fill(g, b[cur], n);
		g->fmode = F_HOLLOW;
		fill(g, b[cur], n);
		g->fmode = F_ALL;
		return;
	}
	if (c->pysmooth && !(c->rmode & 8)) {
		/*  In RGB mode only.  An edge that is drawn already isn't
		    drawn again (inferred).  */
		outline = 0;
		if (c->pysmooth == PYSM_ON) {
			fill_smooth(g, b[cur], n);
			return;
		}
		/*  PYSM_SHRINK: only the pixels that would be filled, less of
		    those near an edge; and that of the triangles that the
		    polygon is made of (polysmooth(3G), BUGS).  How much less is
		    inferred: as if the edge were half a pixel further in.  */
		g->fmode = F_SHRINK;
	}
	if (outline) {
		if (++g->nstamp == 0)
			g->nstamp = 1;
		g->once = g->nstamp;
	}
	if (n > 3 && convex(b[cur], n)) {
		/*  (The microcode makes triangles of polygons, as feedback()
		    shows; which ones is inferred.)  */
		struct vtx t[3];
		t[0] = b[cur][0];
		for (i = 1; i + 1 < n; i++) {
			t[1] = b[cur][i]; t[2] = b[cur][i + 1];
			fill(g, t, 3);
		}
	} else
		fill(g, b[cur], n);
	g->fmode = F_ALL;
	if (outline) {
		uint32_t ls = c->ls;
		float lw = c->lw;
		int smooth = c->lnsmooth;
		c->lnsmooth = 0;
		c->ls = 0xffff;
		c->lw = 1;
		for (i = 0; i < n; i++)
			line(g, &b[cur][i], &b[cur][(i + 1) % n]);
		c->ls = ls;
		c->lw = lw;
		c->lnsmooth = smooth;
		g->once = 0;
	}
}

static void begin(struct vgx_gl *g, enum prim p)
{
	g->c->prim = p;
	g->c->nv = 0;
	g->c->tmn = g->c->tmp = 0;
}

static void end(struct vgx_gl *g)
{
	struct vcx *c = g->c;

	if (c->prim == P_CLOSED && c->nv > 1)
		do_line(g, &c->v[0], &c->first_v);
	if (c->prim == P_POLY || c->prim == P_OLDPOLY)
		do_poly(g, c->v, c->nv, c->prim == P_OLDPOLY);
	c->prim = P_NONE;
	c->nv = 0;
}

static void vertex(struct vgx_gl *g, float x, float y, float z, float w)
{
	struct vcx *c = g->c;
	float p[4] = { x, y, z, w };
	struct vtx v, q[4];

	memcpy(c->rpos, p, sizeof(p));
	make_vertex(g, &v, p);
	switch (c->prim) {
	case P_POINT:
		do_point(g, &v);
		break;
	case P_LINE:
	case P_CLOSED:
		if (c->nv == 0)
			c->first_v = v;
		else
			do_line(g, &c->v[0], &v);
		c->v[0] = v;
		if (c->nv < 2)
			c->nv ++;
		break;
	case P_POLY:
	case P_OLDPOLY:
		if (c->nv < MAXPOLY)
			c->v[c->nv++] = v;
		break;
	case P_TMESH:
		if (c->tmn < 2) {
			c->tm[c->tmn++] = v;
			break;
		}
		q[0] = c->tm[0]; q[1] = c->tm[1]; q[2] = v;
		do_poly(g, q, 3, 0);
		c->tm[c->tmp] = v;
		c->tmp ^= 1;
		break;
	case P_QSTRIP:
		if (c->tmn < 3) {
			c->tm[c->tmn++] = v;
			break;
		}
		q[0] = c->tm[0]; q[1] = c->tm[1]; q[2] = v; q[3] = c->tm[2];
		if (c->flat)
			memcpy(q[3].a, v.a, NFLAT * sizeof(float));
		do_poly(g, q, 4, 0);
		c->tm[0] = c->tm[2];
		c->tm[1] = v;
		c->tmn = 2;
		break;
	default:
		break;
	}
}

static void move_to(struct vcx *c, float x, float y, float z)
{
	c->gpos[0] = x; c->gpos[1] = y; c->gpos[2] = z; c->gpos[3] = 1;
}

static void draw_to(struct vgx_gl *g, float x, float y, float z)
{
	struct vcx *c = g->c;
	struct vtx p, q;

	make_vertex(g, &p, c->gpos);
	move_to(c, x, y, z);
	make_vertex(g, &q, c->gpos);
	do_line(g, &p, &q);
}


/*  curveit(), and the last part of crv() and the like: the matrix's rows are
    the third, second and first differences and the point; step it and draw to
    it, n times (Graphics Library Programming Guide, vol. II, 14.2).  */
static void curve(struct vgx_gl *g, int n)
{
	struct vcx *c = g->c;
	float save[16], *m = c->mv[c->mvp];
	static const float o[4] = { 0, 0, 0, 1 };
	struct vtx p, q;
	int j;

	if (n <= 0 || n > 10000)
		return;
	memcpy(save, m, sizeof(save));
	make_vertex(g, &p, c->gpos);
	while (n-- > 0) {
		for (j = 0; j < 4; j++) {
			m[12 + j] += m[8 + j];
			m[8 + j] += m[4 + j];
			m[4 + j] += m[j];
		}
		c->total_ok = 0;
		make_vertex(g, &q, o);
		do_line(g, &p, &q);
		p = q;
	}
	memcpy(m, save, sizeof(save));
	c->total_ok = 0;
}


/*****************************************************************************/
/*  Clearing, characters, pixels  */


/*  The current colour as a pixel's value.  */
static uint32_t cur_value(struct vcx *c)
{
	uint32_t v = 0;
	int i;

	/*  (libgl's clear() turns bit 3 off, for colour indices too)  */
	if ((c->rmode & 8) || c->ci_last)
		return c->ci <= 0? 0 : (uint32_t) c->ci;
	for (i = 0; i < 4; i++)
		v |= (uint32_t) (c->col[i] <= 0? 0 : c->col[i] >= 255? 255 :
		    c->col[i] + 0.5f) << (8 * i);
	return v;
}

/*  clear(), zclear(), czclear(): one of these for each bank.  The area is
    the viewport's, in the screenmask.  */
static void clear(struct vgx_gl *g, const uint32_t *w)
{
	struct vcx *c = g->c;
	enum plane p = plane_of(g, w[4]);
	int x0 = to_int(ceilf(c->vcx - fabsf(c->vhx)));
	int x1 = to_int(ceilf(c->vcx + fabsf(c->vhx))) - 1;
	int y0 = to_int(ceilf(c->vcy - fabsf(c->vhy)));
	int y1 = to_int(ceilf(c->vcy + fabsf(c->vhy))) - 1;
	int x, y, test = (w[4] & 0x24800) != 0, wid = c->wid;
	uint32_t v, m = w[0];

	if (c->rec)
		return;

	/*  0.0: the value given  */
	v = (w[10] == 0? w[11] : cur_value(c)) << (w[12] & 31);
	if (x0 < c->mx0) x0 = c->mx0;
	if (x1 > c->mx1) x1 = c->mx1;
	if (y0 < c->my0) y0 = c->my0;
	if (y1 > c->my1) y1 = c->my1;
	if (x0 > x1 || y0 > y1)
		return;
	if (p == PL_NONE)
		debugmsg(g->subsys, "", VERBOSITY_WARNING,
		    "clear of unknown planes 0x%08x", w[4]);
	for (y = y0; y <= y1; y++) {
		int o = (YS - 1 - y) * XS;
		for (x = x0; x <= x1; x++) {
			uint32_t *q;
			if (test && g->wid[o + x] != wid)
				continue;
			if (w[10] != 0 && !patbit(c, x, y))
				continue;
			switch (p) {
			case PL_A:
			case PL_B:
				q = &g->pl[p == PL_B][o + x];
				*q = (*q & ~m) | (v & m);
				break;
			case PL_Z:	/*  24 bits, signed  */
				g->z[o + x] = (int32_t) (v << 8) >> 8;
				break;
			case PL_AUX:
				g->aux[o + x] = (g->aux[o + x] & ~w[1]) |
				    (v & w[1] & 0xf);
				break;
			case PL_WID:
				g->wid[o + x] = v;
				break;
			case PL_WID2:
				g->wid2[o + x] = v;
				break;
			default:
				break;
			}
		}
	}
	if (p != PL_Z)
		dirty(g, x0, y0, x1, y1);
}

/*  The character position, from object coordinates.  */
static void cmov(struct vgx_gl *g, float x, float y, float z)
{
	struct vcx *c = g->c;
	float p[4] = { x, y, z, 1 }, r[4];
	struct vtx v;
	int k;

	m_update(c);
	m_vec(c->ceye, p, c->mv[c->mvp]);
	m_vec(r, p, c->total);
	v.x = r[0]; v.y = r[1]; v.z = r[2]; v.w = r[3];
	c->cvalid = 1;
	for (k = 0; k < 6; k++)
		if (cdist(&v, k) < -1e-5f * fabsf(v.w))
			c->cvalid = 0;
	if (v.w == 0)
		v.w = 1;
	c->cx = v.x / v.w * c->vhx + c->vcx;
	c->cy = v.y / v.w * c->vhy + c->vcy;
	c->cz = v.z / v.w * c->vzh + c->vzc;
	if (c->rec && c->cvalid) {
		c->hit = 1;
		if (c->rec == R_FEEDBACK) {
			rec_float(g, FB_CMOV);
			rec_float(g, 3);
			rec_float(g, c->cx);
			rec_float(g, c->cy);
			rec_float(g, c->cz);
		}
	}
}

/*  The next 16 bits of a character: rows from the bottom, ch_wpr halfwords
    each.  */
static void charbits(struct vgx_gl *g, unsigned bits)
{
	struct vcx *c = g->c;
	int row, col, i, x, y, env;
	float a[NATTR];

	if (c->ch_wpr <= 0 || c->ch_n >= c->ch_h * c->ch_wpr)
		return;
	row = c->ch_n / c->ch_wpr;
	col = c->ch_n % c->ch_wpr;
	c->ch_n ++;
	if (!c->cvalid || bits == 0 || c->rec)
		return;
	memset(a, 0, sizeof(a));
	for (i = 0; i < 4; i++)
		a[i] = c->col[i];
	a[A_CI] = c->ci;
	if (is_lit(c))		/*  lit too, says lmbind(3G)  */
		light_side(c, c->ceye, c->n, &c->mat[0], a);
	env = g->tx_env;
	g->tx_env = TV_NONE;
	x = to_int(floorf(c->ch_x + 0.502f)) + 16 * col;
	y = to_int(floorf(c->ch_y + 0.502f)) + row;
	for (i = 0; i < 16; i++)
		if (bits & (0x8000 >> i))
			plot(g, x + i, y, c->cz, a);
	g->tx_env = env;
}

/*  libgl has two IMP programs for reading (at register 0x2a): one for the
    colour banks and z, and this one for the other planes.  */
static int rd_other(struct vcx *c)
{
	uint32_t e = 0x80 + c->imp[0x2a] + 1;

	return e < NIMP && c->impcode[e][1] == 0x003f9580;
}

/*  A pixel of the planes that a read takes the pixels from, by a bank
    register's value cfg.  */
static uint32_t rd_pixel(struct vgx_gl *g, uint32_t cfg, int x, int y)
{
	int o;

	if (x < 0 || y < 0 || x >= XS || y >= YS)
		return 0;
	o = (YS - 1 - y) * XS + x;
	if (rd_other(g->c))
		switch ((cfg >> 25) & 3) {
		case 0:		return g->wid2[o];
		case 1:		return g->aux[o];
		case 2:		return g->wid[o];
		default:	return 0;
		}
	switch ((cfg >> 21) & 3) {
	case 0:		return g->pl[0][o];
	case 1:		return g->pl[1][o];
	case 2:		return g->z[o] & 0xffffff;
	}
	return 0;
}

static void put_pixel(struct vgx_gl *g, int x, int y, uint32_t v)
{
	struct vcx *c = g->c;

	if (x < c->mx0 || x > c->mx1 || y < c->my0 || y > c->my1 || c->rec)
		return;
	pixel_v(g, x, y, (int32_t) (v << 8) >> 8, v);
}

/*  Pixel i of row j of a rectangle from x0, y0, zoomed.  */
static void put_zoomed(struct vgx_gl *g, float x0, float y0, int i, int j,
	uint32_t v)
{
	struct vcx *c = g->c;
	float zx = c->pc[6], zy = c->pc[7];
	int xa, xb, ya, yb, x, y;

	xa = clampi(to_int(floorf(x0 + i * zx + 0.5f)), c->mx0, XS);
	xb = clampi(to_int(floorf(x0 + (i + 1) * zx + 0.5f)), 0, c->mx1 + 1);
	ya = clampi(to_int(floorf(y0 + j * zy + 0.5f)), c->my0, YS);
	yb = clampi(to_int(floorf(y0 + (j + 1) * zy + 0.5f)), 0, c->my1 + 1);
	for (y = ya; y < yb; y++)
		for (x = xa; x < xb; x++)
			put_pixel(g, x, y, v);
}

static int px_w(struct vcx *c)
{
	return to_int(floorf(c->pc[2] - c->pc[0] + 0.5f));
}

static int px_h(struct vcx *c)
{
	return to_int(floorf(c->pc[3] - c->pc[1] + 0.5f));
}

static void px_dirty(struct vgx_gl *g, float x, float y, int w, int h)
{
	struct vcx *c = g->c;
	float zx = c->pc[6] < 1? 1 : ceilf(c->pc[6]);
	float zy = c->pc[7] < 1? 1 : ceilf(c->pc[7]);

	dirty(g, to_int(x) - 1, to_int(y) - 1, to_int(x + w * zx) + 1,
	    to_int(y + h * zy) + 1);
}

/*  A word of the pixels of lrectwrite(), rectwrite() or writepixels().  */
static void px_word(struct vgx_gl *g, uint32_t v)
{
	struct vcx *c = g->c;
	int w = px_w(c), h = px_h(c), size = c->pm[5], b = 0;

	if (!c->px_on || w <= 0 || size <= 0 || size > 32)
		return;
	raster_state(g);
	while (b < 32 && c->px_y < h) {
		uint32_t p;
		int i, j;
		if (c->px_skip > 0) {
			b += c->px_skip;
			c->px_skip = 0;
			continue;
		}
		if (b + size > 32)
			break;
		p = v << b;
		if (size < 32)
			p >>= 32 - size;
		b += size;
		p >>= c->pm[0] & 31;
		if (c->pm[1])			/*  expand 1 bit  */
			p = p & 1? cur_value(c) : 0;
		i = c->pm[9]? w - 1 - c->px_x : c->px_x;
		j = c->pm[8]? h - 1 - c->px_y : c->px_y;
		/*  writepixels() and writeRGB() give one more, to be left out:
		    libgl makes it 0xbad0beef.  */
		if (!c->px_cpos || c->px_x < w - 1)
			put_zoomed(g, c->pc[0] + 0.5f, c->pc[1] + 0.5f, i, j,
			    p + c->pm[4]);
		if (++c->px_x >= w) {
			c->px_x = 0;
			c->px_y ++;
			if (c->pm[7] != 1) {	/*  a row starts a new word  */
				c->px_skip = c->pm[6];
				break;
			}
		}
	}
	if (c->px_y >= h) {
		c->px_on = 0;
		px_dirty(g, c->pc[0], c->pc[1], w, h);
		if (c->px_cpos)
			c->cx += w - 1;
	}
}

/*  rectcopy()  */
static void px_copy(struct vgx_gl *g, uint32_t cfg)
{
	struct vcx *c = g->c;
	int w = px_w(c), h = px_h(c), x, y;
	int sx = to_int(floorf(c->pc[0] + 1)), sy = to_int(floorf(c->pc[1] + 1));
	uint32_t *buf;

	if (w <= 0 || h <= 0 || w > XS || h > YS)
		return;
	raster_state(g);
	CHECK_ALLOCATION(buf = (uint32_t *) malloc(w * h * 4));
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			buf[y * w + x] = rd_pixel(g, cfg, sx + x, sy + y);
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			put_zoomed(g, c->pc[4] + 0.5f, c->pc[5] + 0.5f,
			    c->pm[9] != c->pm[11]? w - 1 - x : x,
			    c->pm[8] != c->pm[10]? h - 1 - y : y,
			    buf[y * w + x]);
	free(buf);
	px_dirty(g, c->pc[4], c->pc[5], w, h);
}

static void put32(struct vgx_gl *g, uint32_t paddr, uint32_t v)
{
	uint8_t b[4];

	b[0] = v >> 24; b[1] = v >> 16; b[2] = v >> 8; b[3] = v;
	g->mem(g->extra, paddr, b, 4, 1);
}

static uint32_t get32(struct vgx_gl *g, uint32_t paddr)
{
	uint8_t b[4];

	g->mem(g->extra, paddr, b, 4, 0);
	return ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

/*  To the host's memory, in the pages of the list that the kernel sent
    before (bn_loadmap()).  */
static void host_write(struct vgx_gl *g, uint32_t ofs, uint8_t *b, int n)
{
	struct vcx *c = g->c;
	uint32_t a = (c->pages[0] & 0xfff) + ofs;

	while (n > 0 && a / 4096 < (uint32_t) c->npages) {
		int k = 4096 - (a & 0xfff);	/*  to the page's end  */
		if (k > n)
			k = n;
		g->mem(g->extra, (c->pages[a / 4096] & ~0xfff) + (a & 0xfff),
		    b, k, 1);
		a += k; b += k; n -= k;
	}
}

/*  rectread() and lrectread(): returns the number of pixels.  */
static int px_read(struct vgx_gl *g, uint32_t len)
{
	struct vcx *c = g->c;
	int w = px_w(c), h = px_h(c), size = c->pm[5], x, y, i, nb;
	int sx = to_int(floorf(c->pc[0] + 1)), sy = to_int(floorf(c->pc[1] + 1));
	uint32_t ofs = 0, cfg = c->imp[0x23];
	int npix = 0;

	if (size != 8 && size != 16)
		size = 32;
	nb = size / 8;
	if (len > (uint32_t) c->npages * 4096)
		len = c->npages * 4096;
	for (y = 0; y < h && w > 0 && ofs + nb <= len; y++) {
		for (x = 0; x < w && ofs + nb <= len; x++, ofs += nb) {
			uint8_t b[4];
			uint32_t v = rd_pixel(g, cfg,
			    sx + (c->pm[9]? w - 1 - x : x),
			    sy + (c->pm[8]? h - 1 - y : y)) >> (c->pm[0] & 31);
			for (i = 0; i < nb; i++)
				b[i] = v >> (8 * (nb - 1 - i));
			host_write(g, ofs, b, nb);
			npix ++;
		}
		if (c->pm[7] != 1)
			ofs = (ofs + 3) & ~3;
	}
	debugmsg(g->subsys, "", VERBOSITY_DEBUG,
	    "read %ix%i, %i bits, from %i,%i, planes 0x%x", w, h, size, sx,
	    sy, cfg);
	return npix;
}

/*
 *  IRIX 5.3: a read of few pixels, for which the kernel sent no page list.
 *  They go to the two last pages of the context's readback buffer; its first
 *  one gets the size, with that page, and two words of the command, of which
 *  libgl's readRGB() takes the first as the number of pixels (what the board's
 *  microcode puts there is inferred from that).
 */
static void px_read_small(struct vgx_gl *g, uint32_t len)
{
	struct vcx *c = g->c;
	uint32_t p = get32(g, GMSTAT_FEEDP + 4 * g->cx);
	int n;

	if (p == 0)
		return;
	c->pages[0] = (p & ~0xfff) + 0x1000;
	c->pages[1] = c->pages[0] + 0x1000;
	c->npages = 2;
	n = px_read(g, len);
	c->npages = 0;
	put32(g, p + 4, len + 0x1000);
	put32(g, p + 8, n);
	put32(g, p + 12, 0);
	put32(g, p, 1);
}


/*****************************************************************************/
/*  Commands  */


static float fl(uint32_t w)
{
	float f;

	memcpy(&f, &w, 4);
	return f;
}

static double db(const uint32_t *w)
{
	uint64_t u = ((uint64_t) w[0] << 32) | w[1];
	double d;

	memcpy(&d, &u, 8);
	return d;
}

/*  A reply in the context's readback buffer: the length, the data and the
    word that the program waits for.  */
static void readback(struct vgx_gl *g, const uint32_t *w, int n)
{
	uint8_t b[8 + 32 * 4], a[4];
	uint32_t p;
	int i;

	g->mem(g->extra, GMSTAT_FEEDP + 4 * g->cx, a, 4, 0);
	p = ((uint32_t) a[0] << 24) | (a[1] << 16) | (a[2] << 8) | a[3];
	if (p == 0)
		return;
	memset(b, 0, 8);
	b[3] = 1;
	b[7] = 4 * n;
	for (i = 0; i < n; i++) {
		b[8 + 4 * i] = w[i] >> 24; b[9 + 4 * i] = w[i] >> 16;
		b[10 + 4 * i] = w[i] >> 8; b[11 + 4 * i] = w[i];
	}
	g->mem(g->extra, p + 4, b + 4, 4 + 4 * n, 1);
	g->mem(g->extra, p, b, 4, 1);
}

/*  Floats go back in the GM's own format (the VAX's): the exponent 2 more
    and the halfwords exchanged (libgl changes them back). There's no minus
    zero in it: libgl makes a NaN of a sign bit with an exponent of 0.  */
static void readback_f(struct vgx_gl *g, const float *f, int n)
{
	uint32_t w[16];
	uint32_t e;
	int i;

	for (i = 0; i < n; i++) {
		memcpy(&w[i], &f[i], 4);
		e = (w[i] >> 23) & 0xff;
		if (f[i] != f[i])
			w[i] = 0x80000000;
		else if (e == 0)
			w[i] = 0;
		else if (e > 253)
			w[i] |= 0x7fffffff;
		else
			w[i] += 2 << 23;
		w[i] = (w[i] << 16) | (w[i] >> 16);
	}
	readback(g, w, n);
}

/*  After viewport(), scrmask() or a move of the window.  */
static void set_view(struct vcx *c)
{
	c->vcx = (c->vp[0] + c->vp[1]) / 2 + c->ox;
	c->vcy = (c->vp[2] + c->vp[3]) / 2 + c->oy;
	c->vhx = (c->vp[1] - c->vp[0] + 1) / 2;
	c->vhy = (c->vp[3] - c->vp[2] + 1) / 2;
	c->mx0 = clampi(c->mask[0] + c->ox, 0, XS);
	c->my0 = clampi(c->mask[1] + c->oy, 0, YS);
	c->mx1 = clampi(c->mask[2] + c->ox, -1, XS - 1);
	c->my1 = clampi(c->mask[3] + c->oy, -1, YS - 1);

	if (c->nomask) {
		c->mx0 = c->my0 = 0;
		c->mx1 = XS - 1;
		c->my1 = YS - 1;
	}

	/*  No further than the window: also if its ID doesn't count, which
	    is so when nothing covers it.  */
	if (c->placed) {
		c->mx0 = clampi(c->mx0, c->ox, XS);
		c->my0 = clampi(c->my0, c->oy, YS);
		c->mx1 = clampi(c->mx1, -1, c->ox + c->ww - 1);
		c->my1 = clampi(c->my1, -1, c->oy + c->wh - 1);
	}
}

static void cx_reset(struct vcx *c)
{
	int i, wid = c->wid, ox = c->ox, oy = c->oy;
	uint32_t mode = c->dispmode;

	memset(c, 0, sizeof(*c));
	c->wid = wid;
	c->ox = ox;
	c->oy = oy;
	c->dispmode = mode;
	m_ident(c->mv[0]);
	m_ident(c->proj);
	m_ident(c->tex);
	c->vp[1] = c->mask[2] = XS - 1;
	c->vp[3] = c->mask[3] = YS - 1;
	c->vzh = ZMAX + 0.5;
	set_view(c);
	c->ls = 0xffff;
	c->lsrep = 1;
	c->lw = c->ptsize = 1;
	c->pc[6] = c->pc[7] = 1;
	c->pm[5] = 32;
	c->n[2] = 1;
	c->att[0] = 1;
	c->first = -1;
	c->polymode = PYM_FILL;
	c->loading = -1;
	memset(c->pat, 0xff, sizeof(c->pat));
	c->imp[0x19] = 0xffffffff;
	c->imp[0x1f] = 0xf;
	c->imp[0x1c] = 0xffffff;
	c->imp[0x26] = 3;
	for (i = 0; i < 2; i++)
		c->mat[i].diffuse[3] = c->mat[i].start = 1;
	for (i = 0; i < MAXLIGHTS; i++) {
		c->light[i].next = c->light[i].spot = -1;
		c->light[i].pos[2] = 1;
		c->light[i].dir[2] = -1;
	}
}

/*  The mode of a window: which buffer is seen, and how.  */
static void set_widmode(struct vgx_gl *g, int wid, uint32_t mode)
{
	if (g->widmode[wid & 0xff] != mode) {
		g->widmode[wid & 0xff] = mode;
		dirty_all(g);
	}
	g->shown = 1;
}

static void set_dispmode(struct vgx_gl *g, uint32_t mode)
{
	g->c->dispmode = mode;
	set_widmode(g, g->c->wid, mode);
}

static void load_cursor(struct vgx_gl *g, uint8_t cur[CURSOR][CURSOR])
{
	struct vcx *c = g->c;
	int x, y;

	for (y = 0; y < CURSOR; y++)
		for (x = 0; x < CURSOR; x++) {
			int i = 2 * y + x / 32;
			uint32_t b = 0x80000000U >> (x % 32);
			cur[y][x] = (i < c->ngmbuf && (c->gmbuf[i] & b)?
			    1 : 0) | (128 + i < c->ngmbuf &&
			    (c->gmbuf[128 + i] & b)? 2 : 0);
		}
	g->cur_moved = 1;
}

static void setmap(uint8_t *p, uint32_t abgr)
{
	p[0] = abgr; p[1] = abgr >> 8; p[2] = abgr >> 16;
}

/*  The number of words of each command, with the first one, if not 1.  */
static const struct { uint16_t op; uint8_t n; } counts[] = {
	{ 0x068, 1 }, { 0x080, 2 }, { 0x0e8, 2 }, { 0x0f0, 4 }, { 0x0f8, 2 }, { 0x108, 2 },
	{ 0x110, 3 }, { 0x118, 6 }, { 0x120, 3 }, { 0x128, 2 }, { 0x130, 2 },
	{ 0x138, 4 }, { 0x140, 8 }, { 0x148, 4 }, { 0x150, 2 }, { 0x158, 3 },
	{ 0x160, 2 }, { 0x168, 2 }, { 0x170, 3 }, { 0x178, 3 }, { 0x180, 7 },
	{ 0x188, 7 }, { 0x190, 3 },
	{ 0x198, 3 }, { 0x1a0, 3 }, { 0x1a8, 2 }, { 0x1b0, 4 }, { 0x1b8, 4 },
	{ 0x1c0, 2 }, { 0x1f8, 16 }, { 0x200, 16 }, { 0x220, 3 },
	{ 0x228, 3 }, { 0x240, 7 }, { 0x248, 4 }, { 0x250, 2 }, { 0x258, 5 },
	{ 0x260, 16 }, { 0x268, 3 }, { 0x270, 3 }, { 0x278, 4 }, { 0x280, 3 },
	{ 0x288, 3 }, { 0x290, 3 }, { 0x298, 4 }, { 0x2a0, 3 }, { 0x2a8, 3 },
	{ 0x2b0, 3 }, { 0x2b8, 4 }, { 0x2c0, 3 }, { 0x2c8, 2 }, { 0x2e0, 5 },
	{ 0x2f0, 14 }, { 0x2f8, 6 }, { 0x300, 2 }, { 0x308, 3 },
	{ 0x310, 3 }, { 0x318, 3 }, { 0x320, 3 }, { 0x328, 3 }, { 0x330, 3 },
	{ 0x338, 3 }, { 0x340, 3 }, { 0x358, 2 }, { 0x3a0, 8 }, { 0x3b0, 2 },
	{ 0x3e0, 3 }, { 0x3f0, 6 }, { 0x400, 5 }, { 0x408, 2 }, { 0x410, 2 },
	{ 0x418, 3 }, { 0x420, 4 }, { 0x428, 5 }, { 0x430, 2 }, { 0x438, 4 },
	{ 0x440, 2 }, { 0x450, 2 }, { 0x478, 6 }, { 0x480, 7 },
	{ 0x488, 2 }, { 0x490, 6 }, { 0x4d0, 4 }, { 0x4d8, 3 }, { 0x4e0, 8 },
	{ 0x4e8, 6 }, { 0x500, 16 }, { 0x510, 2 }, { 0x518, 3 },
	{ 0x520, 5 }, { 0x528, 9 }, { 0x538, 2 }, { 0x548, 3 }, { 0x550, 16 },
	{ 0x578, 32 }, { 0x580, 4 }, { 0x598, 2 }, { 0x5b0, 2 }, { 0x5b8, 2 },
	{ 0x5c8, 2 }, { 0x5d0, 2 }, { 0x5d8, 3 }, { 0x5e0, 5 }, { 0x5e8, 9 },
	{ 0x5f0, 17 }, { 0x5f8, 2 }, { 0x600, 3 }, { 0x608, 2 }, { 0x610, 2 },
	{ 0x618, 3 }, { 0x628, 2 }, { 0x630, 2 },
	{ 0x648, 3 }, { 0x688, 2 }, { 0x690, 2 }, { 0x6a0, 2 }, { 0x6b0, 2 },
};

/*  Those that are only in IRIX 5.3, or not the same there.  */
static const struct { uint16_t op; uint8_t n; } counts53[] = {
	{ 0x038, 2 }, { 0x090, 2 }, { 0x3b0, 6 }, { 0x558, 3 }, { 0x698, 2 },
	{ 0x6b8, 16 }, { 0x6c8, 2 }, { 0x6f0, 2 }, { 0x6f8, 8 }, { 0x700, 5 },
	{ 0x708, 3 },
};

/*  mapcolor(), and the maps of the other planes from 0x1000.  */
static void mapcolor(struct vgx_gl *g, unsigned i, uint32_t v)
{
	if (i < CMAPSIZE)
		setmap(g->cmap[i], v);
	else if (i < CMAPSIZE + 256) {
		setmap(g->ovmap[i & 255], v);
		if (i < CMAPSIZE + 16)
			setmap(g->auxmap[i & 15], v);
	}
	g->cmap_dirty = 1;
}

/*  getmcolors(): n colours from the i'th, of the colour map or the overlay's,
    go to the context's readback buffer, three pages, after its first two
    words.  (Inferred: that all colours can be read back.)  */
static void read_map(struct vgx_gl *g, int ov, uint32_t i, uint32_t n)
{
	uint32_t k, p = get32(g, GMSTAT_FEEDP + 4 * g->cx);

	if (p == 0)
		return;
	if (n > (3 * 4096 - 8) / 4)
		n = (3 * 4096 - 8) / 4;
	for (k = 0; k < n; k++, i++) {
		const uint8_t *q = ov? g->ovmap[i & 255] :
		    g->cmap[i % CMAPSIZE];
		put32(g, p + 8 + 4 * k, (q[2] << 16) | (q[1] << 8) | q[0]);
	}
	put32(g, p + 4, 4 * n);
	put32(g, p, 1);
}

/*
 *  IRIX 5.3's kernel and X server.
 *
 *  Their microcode (gm3.u) has another set of GM commands than 3.3.2's; the
 *  rest of the pipe is the same, but for a few new commands.  What is done here
 *  was read in gm3.u's _gmcmd() and _vbintr_head(), which have their symbols,
 *  and in the kernel's driver (vgx.a):
 *
 *  -	Some commands wait for the next vertical retrace, in order
 *	(_vert_retrace_ops): 1, an event, answered with message 67 and its
 *	number; 0x0b, a window ID's display mode (3.3.2: the context's);
 *	2 (pipe command 0x558), a swap: window ID, the number of the retrace
 *	that it must not come before, and the display mode.  Message 55 then
 *	has a mask of window IDs, not of contexts, and the retrace's number.
 *	3 and 6 let the swaps of one ID, or of a mask of them, go at once.
 *  -	The kernel tells where a window is and how large with 0x6f8 (x, y,
 *	width, height, ID, covered, and two unused words; <sys/rrm.h>), and
 *	its ID with GM command 0x94.
 *  -	Cursors are kept, 256 of them (4: which).  The one to show, its colours
 *	and whether there is one are in the status block, see
 *	dev_sgi_vgxgl_cursor53().
 *  -	0x97 has the retraces counted in the status block, with message 71
 *	at each.
 *  -	Page lists come with 0x6b8 and command 0x50 instead of 0x500 and 0x538.
 *  -	A 17th context: 0x84 stores the state of one in main memory, 0x85 loads
 *	it into another, both answered with message 66 and the size.  The memory
 *	only gets a mark here; what a context is made of stays with us until it
 *	is loaded.  (The state of a program that is killed before that stays,
 *	too, until NSAVED are waiting: then the oldest goes.)
 */

static void rq_do(struct vgx_gl *g, const struct vgx_rq *r)
{
	uint8_t m[4];
	int i;

	switch (r->code) {
	case 0x01:
		for (i = 0; i < 4; i++)
			m[i] = r->a[0] >> (24 - 8 * i);
		g->msg(g->extra, GMMSG_RETRACE, m, 4);
		break;
	case 0x02:
		g->swap_wait |= 1U << (r->a[0] & 31);
		set_widmode(g, r->a[0], r->a[2]);
		break;
	case 0x0b:
		set_widmode(g, r->a[0], r->a[1]);
		break;
	}
}

static void rq_add(struct vgx_gl *g, uint32_t code, const uint32_t *a, int n)
{
	struct vgx_rq r;
	int i;

	r.code = code;
	for (i = 0; i < 3; i++)
		r.a[i] = i < n? a[i] : 0;
	if (g->n_rq < NRQ)
		g->rq[g->n_rq++] = r;
	else
		rq_do(g, &r);
}

static void cx_moved(struct vgx_gl *g, uint32_t bytes)
{
	uint8_t m[4];

	m[0] = bytes >> 24; m[1] = bytes >> 16; m[2] = bytes >> 8; m[3] = bytes;
	g->msg(g->extra, GMMSG_COPYDONE, m, 4);
}

static void cx_store(struct vgx_gl *g, uint32_t cx)
{
	int i, slot = 0;
	uint32_t page = g->c->pages[0];

	if (cx >= NCX || g->c->npages < 1) {
		cx_moved(g, 0);
		return;
	}
	/*  The list was for this command only: it must not be stored, too, if
	    this is the current context.  */
	g->c->npages = 0;
	record_untaken(g, cx);
	for (i = 0; i < NSAVED; i++) {
		if (g->saved[i] == NULL || g->saved[i]->gen == 0) {
			slot = i;
			break;
		}
		if (g->saved[i]->gen < g->saved[slot]->gen)
			slot = i;
	}
	if (g->saved[slot] == NULL)
		CHECK_ALLOCATION(g->saved[slot] = (struct vgx_saved *)
		    calloc(1, sizeof(struct vgx_saved)));
	if (++g->savedgen == 0)
		g->savedgen = 1;
	g->saved[slot]->gen = g->savedgen;
	g->saved[slot]->c = g->cxs[cx];
	free(g->saved[slot]->recbuf.b);
	g->saved[slot]->recbuf = g->recbuf[cx];
	memset(&g->recbuf[cx], 0, sizeof(g->recbuf[cx]));
	put32(g, page, STATE_MAGIC);
	put32(g, page + 4, slot);
	put32(g, page + 8, g->savedgen);
	debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i stored (%u)",
	    (int) cx, (unsigned) g->savedgen);
	cx_moved(g, 12);
}

static void cx_load(struct vgx_gl *g, uint32_t cx)
{
	uint32_t slot = NSAVED, gen = 0;

	if (g->c->npages > 0 && get32(g, g->c->pages[0]) == STATE_MAGIC) {
		slot = get32(g, g->c->pages[0] + 4);
		gen = get32(g, g->c->pages[0] + 8);
	}
	if (cx < NCX && slot < NSAVED && gen != 0 && g->saved[slot] != NULL &&
	    g->saved[slot]->gen == gen) {
		g->cxs[cx] = g->saved[slot]->c;
		free(g->recbuf[cx].b);
		g->recbuf[cx] = g->saved[slot]->recbuf;
		memset(&g->saved[slot]->recbuf, 0, sizeof(struct recbuf));
		g->saved[slot]->gen = 0;
		g->rs_ok = 0;
		debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i loaded "
		    "(%u)", (int) cx, (unsigned) gen);
	} else {
		debugmsg(g->subsys, "", VERBOSITY_WARNING, "context %i: the "
		    "state to load (%u) is not known", (int) cx,
		    (unsigned) gen);
		/*  At least not what the last program there has left:  */
		if (cx < NCX) {
			struct vcx *c = &g->cxs[cx];
			int placed = c->placed, ww = c->ww, wh = c->wh;

			cx_reset(c);
			c->placed = placed;
			c->ww = ww;
			c->wh = wh;
			c->entry = 0x80;
			set_view(c);
			g->recbuf[cx].busy = 0;
			g->rs_ok = 0;
		}
	}
	g->c->npages = 0;
	cx_moved(g, 12);
}

/*  The commands that are done only for IRIX 5.3: 3.3.2 wasn't seen to send
    them.  */
static int only53(int op)
{
	switch (op) {
	case 0x038: case 0x6b8: case 0x6c0: case 0x6c8: case 0x6f0: case 0x6f8:
	case 0x700: case 0x708: case 0x710: case 0x718: case 0x720: case 0x728:
		return 1;
	}
	return 0;
}

static void not_done(struct vgx_gl *g, int op, const uint32_t *w, int n)
{
	if (g->opwarned[op / 8])
		return;
	g->opwarned[op / 8] = 1;
	debugmsg(g->subsys, "", VERBOSITY_WARNING, "pipe command 0x%03x "
	    "(0x%08x, %i words) not done", op, w[0], n);
}

/*  0x6f8: where the current context's window is.  */
static void window53(struct vgx_gl *g, const uint32_t *w)
{
	struct vcx *c = g->c;

	c->ox = (int32_t) w[0];
	c->oy = (int32_t) w[1];
	c->ww = (int32_t) w[2];
	c->wh = (int32_t) w[3];
	c->placed = 1;
	set_view(c);
}

/*  A part of a page list: see 0x538 in execute().  */
static void page_list(struct vcx *c, uint32_t part, const uint32_t *p, int n)
{
	int i;

	if (part == 0)
		c->npages = 0;
	for (i = 0; i < n && c->npages < NPAGES; i++)
		c->pages[c->npages++] = p[i];
}

/*  Returns 0 if the command is as in 3.3.2.  */
static int gm_command53(struct vgx_gl *g, const uint32_t *w, int n)
{
	int i;

	switch (w[0]) {
	case 0x01:
	case 0x0b:
		rq_add(g, w[0], w + 1, n - 1);
		return 1;
	case 0x03:
	case 0x06:
		for (i = 0; i < g->n_rq; i++)
			if (g->rq[i].code == 0x02 && (w[0] == 0x03?
			    g->rq[i].a[0] == w[1] :
			    (w[1] >> (g->rq[i].a[0] & 31)) & 1))
				g->rq[i].a[1] = 0;
		return 1;
	case 0x04:
		load_cursor(g, g->curs[w[1] & 0xff]);
		if ((int) (w[1] & 0xff) == g->cur_id)
			g->cur_id = -1;		/*  to be shown anew  */
		g->c->ngmbuf = 0;
		return 1;
	case 0x05:			/*  the gamma table: 256 bytes for r,
					    for g and for b  */
		for (i = 0; i < 768 && i < 4 * g->c->ngmbuf; i++)
			g->gamma[i / 256][i % 256] =
			    g->c->gmbuf[i / 4] >> (24 - 8 * (i % 4));
		dirty_all(g);
		return 1;
	case 0x50:
		page_list(g->c, w[1] >> 24, g->c->kbuf, g->c->nkbuf);
		g->c->nkbuf = 0;
		return 1;
	case 0x0a:			/*  blankscreen(); see cursor53()  */
		g->glblank = w[1] == 0;
		return 1;
	case 0x24:
		read_map(g, w[1] != 0, w[2], w[3]);
		return 1;
	case 0x32:			/*  a number that feedback gives  */
	case 0x63:				/*  nothing: fills the pipe  */
	case 0x66:				/*  the colour map is loaded  */
		return 1;
	case 0x84:
		cx_store(g, w[1]);
		return 1;
	case 0x85:
		cx_load(g, w[1]);
		return 1;
	case 0x97:
		g->vsync = w[1] != 0xffffffff;
		g->vsync_count = w[1];
		put32(g, GMSTAT_VSYNC, w[1]);
		return 1;
	case 0x94:
		g->c->wid = w[1] & 0xff;
		g->rs_ok = 0;
		return 1;
	}
	return 0;
}

/*  The GM's own commands (510 to 528): a code and arguments.  */
static void gm_command(struct vgx_gl *g, const uint32_t *w, int n)
{
	if (g->rel53 && gm_command53(g, w, n))
		return;
	switch (w[0]) {
	case 0x03:			/*  the cursor, 0: none  */
		g->cur_on = w[1] != 0;
		g->cur_moved = 1;
		break;
	case 0x07:
		setmap(g->curmap[w[1] & 3], w[2]);
		g->cur_moved = 1;
		break;
	case 0x08:
		setmap(g->auxmap[w[1] & 15], w[2]);
		g->cmap_dirty = 1;
		break;
	case 0x0b:
		set_dispmode(g, w[1]);
		break;
	case 0x28:			/*  context, window ID  */
		if (n > 2 && w[1] < NCX) {
			g->cxs[w[1]].wid = w[2] & 0xff;
			g->widmode[w[2] & 0xff] = g->cxs[w[1]].dispmode;
			g->rs_ok = 0;
			dirty_all(g);
		}
		break;
	case 0x2a:			/*  context, window: x, y, size  */
		if (n > 3 && w[1] < NCX) {
			g->cxs[w[1]].ox = (int32_t) w[2];
			g->cxs[w[1]].oy = (int32_t) w[3];
			set_view(&g->cxs[w[1]]);
		}
		break;
	default:
		debugmsg(g->subsys, "", VERBOSITY_DEBUG,
		    "GM command 0x%x (0x%x) not done", (int) w[0],
		    n > 1? (int) w[1] : 0);
	}
}

/*  Command 2c8: one of the lighting parameters.  */
static void light_param(struct vgx_gl *g, int what, float v)
{
	struct vcx *c = g->c;
	struct light *l = &c->light[c->ltgt & 31];

	switch (what) {
	case 0x02: c->mat[0].scale = v; break;
	case 0x03: c->mat[0].start = v; break;
	case 0x04: c->first = (int) v; break;
	case 0x05: c->ltgt = (int) v; break;
	case 0x06: l->next = (int) v; break;
	/*  lmdef()'s ATTENUATION, for lights with a place; 1c is
	    ATTENUATION2's, for the square of the distance:  */
	case 0x08: c->att[0] = v; break;
	case 0x09: c->att[1] = v; break;
	case 0x1c: c->att[2] = v; break;
	case 0x0a: c->nlights = clampi(to_int(v), 0, MAXLIGHTS); break;
	case 0x0b: c->lit = v != 0; break;
	case 0x0d: c->localviewer = v != 0; break;
	case 0x0e: c->twoside = v != 0; break;
	case 0x0f: c->backmat = v != 0; break;
	case 0x12: case 0x13: case 0x14:
		c->mat[0].ci[what - 0x12] = v; break;
	case 0x15: case 0x16: case 0x17:
		c->mat[1].ci[what - 0x15] = v; break;
	case 0x07: c->tabno = to_int(v); c->tabpos = 0; break;
	case 0x18: c->mat[1].scale = v; break;
	case 0x19: c->mat[1].start = v; break;
	case 0x1d: l->scale = v; break;
	case 0x1e: l->start = v; break;
	case 0x1f:		/*  the light's number, or -1: not a spotlight  */
		l->spot = v >= 0 && v < MAXLIGHTS? (int) v : -1;
		break;
	case 0x0c:		/*  how many lights have a place  */
	case 0x11: case 0x1a: case 0x1b:	/*  1 while there is light  */
		break;
	default:
		debugmsg(g->subsys, "", VERBOSITY_DEBUG,
		    "lighting parameter 0x%x (%g) not done", what, v);
	}
}

/*  Command 260: 16 values of a table.  Parameter 7 said which: 0 and 1 for the
    material's front and back, 2 and up for the lights.  */
static void load_table(struct vcx *c, const uint32_t *w)
{
	int i, t = c->tabno, n = t < 2? 256 : 32;
	float *d;

	if (t < 0 || t >= 2 + MAXLIGHTS || c->tabpos + 16 > n)
		return;
	d = (t < 2? c->hltab[t] : c->spottab[t - 2]) + c->tabpos;
	for (i = 0; i < 16; i++)
		d[i] = fl(w[i]);
	c->tabpos += 16;
}

static void vec(float *d, const uint32_t *w, int n)
{
	while (n-- > 0)
		*d++ = fl(*w++);
}

/*  A light's position or, with n = 3, direction: to eye coordinates.  lmbind()
    sends them in object coordinates, not transformed (only a position is
    divided by its w, or made a unit vector), and "the current ModelView
    matrix" transforms them then (lmdef(3G)).  */
static void light_vec(struct vcx *c, float *d, const uint32_t *w, int n)
{
	float v[4] = { 0, 0, 0, 0 }, r[4], l;
	int i;

	vec(v, w, n);
	m_vec(r, v, c->mv[c->mvp]);
	if (n == 3) {
		l = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
		for (i = 0; i < 3 && l > 0; i++)
			r[i] /= l;
	}
	memcpy(d, r, n * sizeof(d[0]));
}

static void set_color(struct vcx *c, const float *f)
{
	struct mat *m = &c->mat[0];
	int i, mode = c->lit? c->lmcolor : LMC_COLOR;

	memcpy(c->lastcol, f, sizeof(c->lastcol));
	if (mode == LMC_COLOR) {
		memcpy(c->col, f, sizeof(c->col));
		c->ci_last = 0;
		c->litcol = 0;
		return;
	}
	for (i = 0; i < 3; i++) {
		float v = f[i] / 255;
		if (mode == LMC_EMISSION)
			m->emission[i] = v;
		if (mode == LMC_AMBIENT || mode == LMC_AD)
			m->ambient[i] = v;
		if (mode == LMC_DIFFUSE || mode == LMC_AD)
			m->diffuse[i] = v;
		if (mode == LMC_SPECULAR)
			m->specular[i] = v;
	}
	if (mode == LMC_DIFFUSE || mode == LMC_AD)
		m->diffuse[3] = f[3] / 255;
}

/*
 *  NURBS surfaces:  libgl's bgnsurface() to endsurface() cut the surface into
 *  Bezier patches and each patch into strips and, at its sides and where it is
 *  trimmed, meshes; the board works out the points on it.
 *
 *  A patch has up to three maps: its position, texture coordinates and
 *  colour.  For each come 3e0 (the map, its orders in u and v), the control
 *  points (410 to 428: 2 to 5 floats; v is the faster index) and 400 (the map,
 *  and the offset and scale of u and v that make the patch's part 0 to 1).
 *  408 with 2 or 4 says that there is a texture or a colour map, and with one
 *  more than the map's number * 2, whether it is rational.  3f0 is a strip
 *  between two values of v; 3f8 starts a mesh of single points u, v (410).
 *  (From libgl's nurbsback.o, and gl.h.)
 */
static void map_start(struct vcx *c, const uint32_t *w)
{
	struct patch *m;

	c->loading = -1;
	if (w[0] >= NMAPS)
		return;
	m = &c->patch[w[0]];
	m->n = m->uo = m->vo = 0;
	if (w[1] < 1 || w[1] > MAXORDER || w[2] < 1 || w[2] > MAXORDER)
		return;
	m->uo = w[1];
	m->vo = w[2];
	m->u[0] = m->v[0] = 0;
	m->u[1] = m->v[1] = 1;
	c->loading = w[0];
}

static void map_point(struct vcx *c, const uint32_t *w, int n)
{
	struct patch *m;

	if (c->loading < 0)
		return;
	m = &c->patch[c->loading];
	memset(m->p[m->n], 0, sizeof(m->p[0]));
	vec(m->p[m->n], w, n);
	if (++m->n >= m->uo * m->vo)
		c->loading = -1;
}

static void map_range(struct vcx *c, const uint32_t *w)
{
	if (w[0] < NMAPS) {
		vec(c->patch[w[0]].u, w + 1, 2);
		vec(c->patch[w[0]].v, w + 3, 2);
	}
}

/*  No texture and colour map.  (Inferred: libgl doesn't turn them off, but
    sends 408 0 0 before the first one of a surface, and 3e8 after it.)  */
static void map_reset(struct vcx *c)
{
	c->patch[M_TEX].on = c->patch[M_COLOR].on = 0;
	c->loading = -1;
}

static void map_param(struct vcx *c, const uint32_t *w)
{
	if (w[0] == 0)
		map_reset(c);
	else if (w[0] < 2 * NMAPS) {
		if (w[0] & 1)
			c->patch[w[0] / 2].rational = w[1] & 1;
		else
			c->patch[w[0] / 2].on = w[1] & 1;
	}
}

/*  Bernstein's polynomials of an order at t, and their derivatives.  */
static void bernstein(int order, float t, float *b, float *d)
{
	int i, k;

	b[0] = 1;
	d[0] = 0;
	for (k = 1; k < order; k++) {
		b[k] = 0;
		for (i = k; i >= 0; i--) {	/*  order k, still in b[]  */
			float l = i > 0? b[i - 1] : 0;
			d[i] = k * (l - b[i]);
			b[i] = (1 - t) * b[i] + t * l;
		}
	}
}

/*  r[0] a map's value at u, v, r[1] and r[2] how it changes along them.
    (A trimmed patch's points can be a little outside of it.)  */
static int map_eval(const struct patch *m, float u, float v, float r[3][5])
{
	float bu[MAXORDER], du[MAXORDER], bv[MAXORDER], dv[MAXORDER];
	int i, j, k;

	memset(r, 0, 3 * sizeof(r[0]));
	if (m->uo == 0 || m->n < m->uo * m->vo)
		return 0;
	bernstein(m->uo, u * m->u[1] + m->u[0], bu, du);
	bernstein(m->vo, v * m->v[1] + m->v[0], bv, dv);
	for (i = 0; i < m->uo; i++)
		for (j = 0; j < m->vo; j++) {
			const float *p = m->p[i * m->vo + j];
			for (k = 0; k < 5; k++) {
				r[0][k] += bu[i] * bv[j] * p[k];
				r[1][k] += du[i] * bv[j] * p[k];
				r[2][k] += bu[i] * dv[j] * p[k];
			}
		}
	return 1;
}

/*  The normal is the product of the changes along u and v (inferred that it
    isn't the other way round).  r[] is from map_eval(); 0 if there is none
    here, such as at a pole.  */
static int surf_normal(const struct patch *m, float r[3][5], float *n)
{
	float d[2][3], l;
	int i, k;

	for (i = 0; i < 2; i++)
		for (k = 0; k < 3; k++)
			d[i][k] = m->rational? r[i + 1][k] * r[0][3] -
			    r[0][k] * r[i + 1][3] : r[i + 1][k];
	for (k = 0; k < 3; k++)
		n[k] = d[0][(k + 1) % 3] * d[1][(k + 2) % 3] -
		    d[0][(k + 2) % 3] * d[1][(k + 1) % 3];
	l = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
	if (!(l > 1e-12f && l < 1e30f))
		return 0;
	for (k = 0; k < 3; k++)
		n[k] /= l;
	return 1;
}

/*  A point of the surface: like t2f(), c4f(), n3f() and v4f() of what the
    maps give there.  */
static void surf_vertex(struct vgx_gl *g, float u, float v)
{
	struct vcx *c = g->c;
	const struct patch *m = &c->patch[M_TEX];
	float r[3][5], n[3], f[4], w;
	int i;

	if (m->on && map_eval(m, u, v, r)) {
		w = m->rational && r[0][2] != 0? r[0][2] : 1;
		c->st[0] = r[0][0] / w;
		c->st[1] = r[0][1] / w;
	}
	m = &c->patch[M_COLOR];
	if (m->on && map_eval(m, u, v, r)) {
		w = m->rational && r[0][4] != 0? r[0][4] : 1;
		for (i = 0; i < 4; i++)
			f[i] = r[0][i] / w * 255;
		set_color(c, f);
	}
	m = &c->patch[M_POS];
	if (!map_eval(m, u, v, r))
		return;
	for (i = 0; i < 4; i++)
		f[i] = i < 3 || m->rational? r[0][i] : 1;
	i = surf_normal(m, r, n);
	if (!i && m->u[1] != 0 && m->v[1] != 0) {
		/*  A little nearer to the patch's middle (inferred):  */
		float mu = (0.5f - m->u[0]) / m->u[1];
		float mv = (0.5f - m->v[0]) / m->v[1];
		map_eval(m, u + (mu - u) * 0.01f, v + (mv - v) * 0.01f, r);
		i = surf_normal(m, r, n);
	}
	if (i)
		normal(c, n);
	c->litcol = 1;
	vertex(g, f[0], f[1], f[2], f[3]);
}

/*  A strip: u, v, the next u, the next v, the step of u and how many.  libgl
    goes from the larger v to the smaller.  The meshes that it makes itself
    for a trimmed edge are counterclockwise in u and v, so the strips are too:
    the side that the normal is on is the front.  */
static void strip(struct vgx_gl *g, const uint32_t *w)
{
	float u = fl(w[0]), du = fl(w[4]);
	int i, n = (int32_t) w[5];

	if (n < 1 || n > MAXSTRIP)
		return;
	begin(g, P_TMESH);
	g->filled = 0;
	/*  (A surface that folds back on itself all the way could keep us busy
	    for a very long time.)  */
	for (i = 0; i <= n && g->filled < STRIPPIXELS; i++) {
		surf_vertex(g, u + i * du, fl(w[1]));
		surf_vertex(g, u + i * du, fl(w[3]));
	}
	end(g);
}

#define	S16HI(w)	((float) (int16_t) ((w) >> 16))
#define	S16LO(w)	((float) (int16_t) (w))
#define	I32(w)		((float) (int32_t) (w))

/*  The commands that draw or set colours; returns 0 if op isn't one.  */
static int exec_draw(struct vgx_gl *g, int op, const uint32_t *w, int n)
{
	struct vcx *c = g->c;
	const float *r = c->rpos, *p = c->gpos;
	float f[4];
	int i;

	switch (op) {
	case 0x098: begin(g, P_POINT); break;
	case 0x0a0: begin(g, P_LINE); break;
	case 0x0a8: begin(g, P_CLOSED); break;
	case 0x0b0: begin(g, P_POLY); break;
	case 0x0b8: begin(g, P_TMESH); break;
	case 0x0c0: begin(g, P_QSTRIP); break;
	case 0x0d0: begin(g, P_OLDPOLY); break;
	case 0x0c8:
	case 0x0d8: end(g); break;
	case 0x0e0:			/*  swaptmesh()  */
		/*  OpenGL's library sends each polygon as a mesh with this
		    between all vertices, and means a fan: so it has no effect
		    before there are two.  */
		if (c->tmn == 2 || !g->rel53)
			c->tmp ^= 1;
		break;

	case 0x0e8: vertex(g, fl(w[0]), fl(w[1]), 0, 1); break;
	case 0x0f0: vertex(g, db(w), db(w + 2), 0, 1); break;
	case 0x0f8: vertex(g, I32(w[0]), I32(w[1]), 0, 1); break;
	case 0x100: vertex(g, S16HI(w[0]), S16LO(w[0]), 0, 1); break;
	case 0x108: vertex(g, S16LO(w[0]), S16HI(w[1]), 0, 1); break;
	case 0x110: vertex(g, fl(w[0]), fl(w[1]), fl(w[2]), 1); break;
	case 0x118: vertex(g, db(w), db(w + 2), db(w + 4), 1); break;
	case 0x120: vertex(g, I32(w[0]), I32(w[1]), I32(w[2]), 1); break;
	case 0x128: vertex(g, S16HI(w[0]), S16LO(w[0]), S16HI(w[1]), 1);
		break;
	case 0x130: vertex(g, S16LO(w[0]), S16HI(w[1]), S16LO(w[1]), 1);
		break;
	case 0x138: vertex(g, fl(w[0]), fl(w[1]), fl(w[2]), fl(w[3])); break;
	case 0x140: vertex(g, db(w), db(w + 2), db(w + 4), db(w + 6)); break;
	case 0x148: vertex(g, I32(w[0]), I32(w[1]), I32(w[2]), I32(w[3]));
		break;
	case 0x150: vertex(g, S16HI(w[0]), S16LO(w[0]), S16HI(w[1]),
		    S16LO(w[1])); break;
	case 0x158: vertex(g, S16LO(w[0]), S16HI(w[1]), S16LO(w[1]),
		    S16HI(w[2])); break;
	case 0x160: vertex(g, r[0] + fl(w[0]), r[1] + fl(w[1]), r[2], 1);
		break;
	case 0x168: vertex(g, r[0] + I32(w[0]), r[1] + I32(w[1]), r[2], 1);
		break;
	case 0x170: vertex(g, r[0] + fl(w[0]), r[1] + fl(w[1]),
		    r[2] + fl(w[2]), 1); break;
	case 0x178: vertex(g, r[0] + I32(w[0]), r[1] + I32(w[1]),
		    r[2] + I32(w[2]), 1); break;
	case 0x180:	/*  In an object: n3f(), a word to skip, and v3f().  */
	case 0x190:
		vec(f, w, 3);
		normal(c, f);
		c->litcol = 1;
		if (op == 0x180)
			vertex(g, fl(w[4]), fl(w[5]), fl(w[6]), 1);
		break;
	case 0x188:	/*  The same with c3f().  */
		f[3] = 255;
		for (i = 0; i < 3; i++)
			f[i] = fl(w[i]) * 255;
		set_color(c, f);
		vertex(g, fl(w[4]), fl(w[5]), fl(w[6]), 1);
		break;

	case 0x198: case 0x1b0:
		f[3] = 255;
		for (i = 0; i < n; i++)
			f[i] = fl(w[i]) * 255;
		set_color(c, f);
		break;
	case 0x1a0: case 0x1b8:
		f[3] = 255;
		for (i = 0; i < n; i++)
			f[i] = I32(w[i]);
		set_color(c, f);
		break;
	case 0x1a8: case 0x1c0:
		f[0] = S16HI(w[0]); f[1] = S16LO(w[0]);
		f[2] = S16HI(w[1]);
		f[3] = op == 0x1c0? S16LO(w[1]) : 255;
		set_color(c, f);
		break;
	case 0x1c8:
		for (i = 0; i < 4; i++)
			f[i] = (w[0] >> (8 * i)) & 0xff;
		set_color(c, f);
		break;
	case 0x1d0: c->ci = I32(w[0]); c->ci_last = 1; break;
	case 0x1d8: c->ci = fl(w[0]); c->ci_last = 1; break;

	case 0x308: draw_to(g, fl(w[0]), fl(w[1]), fl(w[2])); break;
	case 0x310: draw_to(g, I32(w[0]), I32(w[1]), I32(w[2])); break;
	case 0x318: move_to(c, fl(w[0]), fl(w[1]), fl(w[2])); break;
	case 0x320: move_to(c, I32(w[0]), I32(w[1]), I32(w[2])); break;
	case 0x328: draw_to(g, p[0] + fl(w[0]), p[1] + fl(w[1]),
		    p[2] + fl(w[2])); break;
	case 0x330: draw_to(g, p[0] + I32(w[0]), p[1] + I32(w[1]),
		    p[2] + I32(w[2])); break;
	case 0x338: move_to(c, p[0] + fl(w[0]), p[1] + fl(w[1]),
		    p[2] + fl(w[2])); break;
	case 0x340: move_to(c, p[0] + I32(w[0]), p[1] + I32(w[1]),
		    p[2] + I32(w[2])); break;

	/*  A NURBS surface's control points, or 410 in a mesh or line:  */
	case 0x3f8: begin(g, P_TMESH); break;
	case 0x410:
		if (c->loading < 0) {
			surf_vertex(g, fl(w[0]), fl(w[1]));
			break;
		}
		/*  FALLTHROUGH  */
	case 0x418: case 0x420: case 0x428:
		map_point(c, w, n);
		break;

	case 0x430: c->st[0] = fl(w[0]); c->st[1] = fl(w[1]); break;
	case 0x438: c->st[0] = db(w); c->st[1] = db(w + 2); break;
	case 0x440: c->st[0] = I32(w[0]); c->st[1] = I32(w[1]); break;
	case 0x448: c->st[0] = S16HI(w[0]); c->st[1] = S16LO(w[0]); break;
	case 0x450: c->st[0] = S16LO(w[0]); c->st[1] = S16HI(w[1]); break;

	default:
		return 0;
	}
	return 1;
}

/*  A rectangle in screen coordinates.  */
static void scrrect(struct vgx_gl *g, const uint32_t *w)
{
	struct vcx *c = g->c;
	float a[NATTR];
	int i, y, y0 = w[1], y1 = w[3];

	memset(a, 0, sizeof(a));
	for (i = 0; i < 4; i++)
		a[i] = c->col[i];
	a[A_CI] = c->ci;
	if (c->rec)
		return;
	raster_state(g);
	if (y0 < c->my0) y0 = c->my0;
	if (y1 > c->my1) y1 = c->my1;
	for (y = y0; y <= y1; y++)
		hline(g, w[0], w[2], y, 0, a);
}

/*  IRIX 5.3's X server: a line, from x, y to x, y, with both ends.  (The fifth
    word is its length in pixels, less 1.)  */
static void scrline(struct vgx_gl *g, const uint32_t *w)
{
	struct vtx v[2];
	int i, k;

	memset(v, 0, sizeof(v));
	for (k = 0; k < 2; k++) {
		for (i = 0; i < 4; i++)
			v[k].a[i] = g->c->col[i];
		v[k].a[A_CI] = g->c->ci;
		v[k].sx = I32(w[2 * k]);
		v[k].sy = I32(w[2 * k + 1]);
	}
	if (!g->c->rec)
		line(g, &v[0], &v[1]);
}

static void execute(struct vgx_gl *g, int op, const uint32_t *w, int n)
{
	struct vcx *c = g->c;
	float m[16];
	uint32_t v[4];
	int i;

	if (exec_draw(g, op, w, n))
		return;
	if (!g->rel53 && only53(op)) {
		not_done(g, op, w, n);
		return;
	}

	switch (op) {

	/*  The kernel's context switches (see dev_sgi_vgxgl_write()):  */
	case 0x1008:			/*  the start  */
		if (g->switching)
			break;
		c->cut_op = g->op;
		c->cut_n = g->n;
		c->cut_want = g->want;
		memcpy(c->cut_w, g->w, sizeof(g->w));
		g->op = g->n = g->want = 0;
		g->switching = 1;
		break;
	case 0x000:			/*  the end  */
		if (!g->switching)
			break;
		g->op = c->cut_op;
		g->n = c->cut_n;
		g->want = c->cut_want;
		memcpy(g->w, c->cut_w, sizeof(g->w));
		c->cut_op = c->cut_n = c->cut_want = 0;
		g->switching = 0;
		break;
	case 0x008: case 0x010: case 0x018: case 0x030: case 0x048:
		break;
	case 0x020:			/*  a new context  */
	case 0x028:			/*  another context  */
		g->cx = w[0] % NCX;
		g->c = &g->cxs[g->cx];
		if (op == 0x020) {
			if (g->rel53)
				g->c->wid = g->c->ox = g->c->oy = 0;
			cx_reset(g->c);
			/*  5.3's X server never chooses a program, and has
			    the one for drawing at 0x80.  */
			if (g->rel53)
				g->c->entry = 0x80;
		}
		g->rs_ok = 0;
		g->shown = 1;
		break;

	case 0x1e0: case 0x350: break;
	case 0x1e8:
		/*  Out of MSINGLE, libgl takes the stack as new (one matrix,
		    gl_init_matrixstack()), and sends only the matrices that
		    the program then loads: the others are the identity
		    (inferred).  */
		if (c->mm == 0 && (w[0] & 3) != 0) {
			c->mvp = 0;
			m_ident(c->mv[0]);
			m_ident(c->proj);
			m_ident(c->tex);
		}
		c->mm = w[0] & 3;
		c->total_ok = 0;
		break;
	case 0x1f0: c->nmode = w[0]; break;
	case 0x1f8:
		vec(cur_matrix(c), w, 16);
		c->total_ok = 0;
		break;
	case 0x200:
		vec(m, w, 16);
		pre_mult(c, m);
		break;
	case 0x208: case 0x210: case 0x218:
		m_rot(c, (op - 0x208) / 8, fl(w[0]));
		break;
	case 0x220:
		m_ident(m);
		vec(m + 12, w, 3);
		pre_mult(c, m);
		break;
	case 0x228:
		m_ident(m);
		for (i = 0; i < 3; i++)
			m[5 * i] = fl(w[i]);
		pre_mult(c, m);
		break;
	case 0x230:
		if (c->mvp < NSTACK - 1) {
			memcpy(c->mv[c->mvp + 1], c->mv[c->mvp],
			    sizeof(c->mv[0]));
			c->mvp ++;
		}
		break;
	case 0x238:
		if (c->mvp > 0)
			c->mvp --;
		c->total_ok = 0;
		break;
	case 0x240:
		vec(c->vp, w + 1, 4);
		set_view(c);
		c->vzh = fl(w[5]);
		c->vzc = fl(w[6]);
		break;
	case 0x248:
		for (i = 0; i < 4; i++)
			c->mask[i] = clampi(w[i], -0x8000, 0x7fff);
		set_view(c);
		break;
	case 0x250:
		if (w[1] < 6)
			c->clip_on = fl(w[0]) != 0?
			    c->clip_on | (1 << w[1]) :
			    c->clip_on & ~(1 << w[1]);
		break;
	case 0x258:
		if (w[0] < 6)
		{
			vec(m, w + 1, 4);
			eye_plane(c, c->clip[w[0]], m);
		}
		break;

	/*  Lighting:  */
	case 0x260: load_table(c, w); break;
	case 0x268: vec(c->mat[0].emission, w, 3); break;
	case 0x270: vec(c->mat[0].ambient, w, 3); break;
	case 0x278: vec(c->mat[0].diffuse, w, 4); break;
	case 0x280: vec(c->mat[0].specular, w, 3); break;
	case 0x288: vec(c->mat[1].emission, w, 3); break;
	case 0x290: vec(c->mat[1].ambient, w, 3); break;
	case 0x298: vec(c->mat[1].diffuse, w, 4); break;
	case 0x2a0: vec(c->mat[1].specular, w, 3); break;
	case 0x2a8: vec(c->ambsum, w, 3); break;
	case 0x2b0: vec(c->light[c->ltgt & 31].col, w, 3); break;
	case 0x2b8: light_vec(c, c->light[c->ltgt & 31].pos, w, 4); break;
	case 0x2c0: light_vec(c, c->light[c->ltgt & 31].dir, w, 3); break;
	case 0x2c8: light_param(g, w[0], fl(w[1])); break;
	case 0x2d0: c->lmcolor = w[0]; break;
	case 0x2d8: break;

	case 0x2e0: scrrect(g, w); break;
	case 0x2f0: clear(g, w); break;
	case 0x300: mapcolor(g, w[0], w[1]); break;
	case 0x358:
		c->backface = fl(w[0]) != 0;
		c->frontface = fl(w[1]) != 0;
		break;
	case 0x360: c->concave = w[0]; break;
	case 0x368: c->subpixel = w[0]; break;
	case 0x370: c->flat = fl(w[0]) != 0; break;
	case 0x378: c->polymode = clampi(w[0], PYM_FILL, PYM_HOLLOW); break;
	case 0x380:			/*  pick(), gselect()  */
		if (fl(w[0]) != 0)
			record_start(g, R_SELECT);
		else
			record_end(g);
		break;
	case 0x650:
		if (fl(w[0]) != 0)
			record_start(g, fl(w[0]) < 0? R_BBOX : R_FEEDBACK);
		else
			record_end(g);
		break;
	case 0x658:
		if (c->rec == R_FEEDBACK) {
			rec_float(g, FB_PASSTHROUGH);
			rec_float(g, 1);
			rec_float(g, I32(w[0]));
		}
		break;
	case 0x660:			/*  initnames()  */
		record_names(g);
		c->nnames = 0;
		break;
	case 0x668:
		record_names(g);
		if (c->nnames > 0)
			c->nnames --;
		c->names[c->nnames++] = w[0];
		break;
	case 0x670:
		record_names(g);
		if (c->nnames < MAXNAMES)
			c->names[c->nnames++] = w[0];
		break;
	case 0x678:
		record_names(g);
		if (c->nnames > 0)
			c->nnames --;
		break;
	case 0x388: break;	/*  resetls(); see line()  */
	case 0x390: c->zbuffer = fl(w[0]) != 0; break;
	case 0x3a8: c->fog = fl(w[0]) != 0; break;
	case 0x3b0:
		if (g->rel53) {
			/*  Linear: start, end, colour; else the density (or
			    -density * density), colour, density.  */
			i = to_int(fl(w[0])) & 1;
			c->fogtype = i? 2 : fl(w[1]) < 0;
			c->fogd = c->fogp[0] = fl(w[1]);
			c->fogp[1] = fl(w[2]);
			vec(c->fogc, w + 2 + i, 3);
			for (i = 0; i < 3; i++)
				c->fogc[i] *= 255;
			break;
		}
		c->fogd = fl(w[0]);
		for (i = 0; i < 3; i++)
			c->fogc[i] = (w[1] >> (8 * i)) & 0xff;
		break;
	case 0x348: curve(g, (int32_t) w[0]); break;
	case 0x398: c->cue = fl(w[0]) != 0; break;
	case 0x3a0: vec(c->cr, w, 8); break;
	case 0x3b8: c->lw = fl(w[0]); break;
	case 0x3c0: c->ptsize = fl(w[0]); break;
	case 0x3c8: c->lnsmooth = w[0]; break;	/*  the hints, too  */
	case 0x3d0: c->ptsmooth = w[0] != 0; break;
	/*  libgl sends PYSM_OFF while there is a texture or a polymode()  */
	case 0x3d8: c->pysmooth = w[0] <= PYSM_SHRINK? w[0] : PYSM_OFF; break;

	/*  NURBS surfaces:  */
	case 0x3e0: map_start(c, w); break;
	case 0x3e8: map_reset(c); break;
	case 0x3f0: strip(g, w); break;
	case 0x400: map_range(c, w); break;
	case 0x408: map_param(c, w); break;

	/*  Reading back:  */
	case 0x498:
		v[0] = c->ci;
		readback(g, v, 1);
		break;
	case 0x4a0:
		m_update(c);
		m_vec(m, c->gpos, c->total);
		readback_f(g, m, 4);
		break;
	case 0x4a8:
		v[0] = (int32_t) floorf(c->cx + 0.5f);
		v[1] = (int32_t) floorf(c->cy + 0.5f);
		readback(g, v, 2);
		break;
	case 0x4b0: readback_f(g, cur_matrix(c), 16); break;
	case 0x4b8: readback_f(g, c->mv[c->mvp], 16); break;
	case 0x4c0: readback_f(g, c->proj, 16); break;
	case 0x4c8: readback_f(g, c->tex, 16); break;
	case 0x6a8:
		v[0] = c->mask[0]; v[1] = c->mask[2];
		v[2] = c->mask[1]; v[3] = c->mask[3];
		readback(g, v, 4);
		break;
	case 0x508:			/*  "finish"  */
	case 0x680:
		readback(g, w, 1);
		break;

	/*  Characters:  */
	case 0x4d0: cmov(g, fl(w[0]), fl(w[1]), fl(w[2])); break;
	case 0x4d8:
		c->cx = I32(w[0]); c->cy = I32(w[1]); c->cz = I32(w[2]);
		c->cvalid = 1;
		break;
	case 0x4e0:
		for (i = 0; i < 16; i++)
			charbits(g, (w[i / 2] >> (i & 1? 0 : 16)) & 0xffff);
		break;
	case 0x4e8:
		raster_state(g);
		c->ch_h = w[0]; c->ch_wpr = w[1]; c->ch_n = 0;
		c->ch_x = c->cx + fl(w[2]);
		c->ch_y = c->cy + fl(w[3]);
		c->cx += fl(w[4]);
		c->cy += fl(w[5]);
		break;
	case 0x4f0:
	case 0x4f8:
	case 0x560: c->rmode = w[0]; break;

	/*  The GM's:  */
	case 0x500:
		for (i = 0; i < 16 && c->ngmbuf < GMBUF; i++)
			c->gmbuf[c->ngmbuf++] = w[i];
		break;
	case 0x530:
		if (g->rel53) {
			if (w[0] == 0x65)		/*  a sync  */
				readback(g, NULL, 0);
			else
				gm_command(g, w, n);
		} else if (w[0] == 4)
			load_cursor(g, g->cur);
		c->ngmbuf = 0;
		break;
	case 0x538:
		if (g->rel53 && w[0] == 4) {
			gm_command53(g, w, n);
			break;
		}
		/*  A part of the kernel's page list.  The top byte of the second
		    word is the part's number (bn_loadmap()), so 0 begins a list;
		    pages of one whose copy never came aren't this one's.  */
		if (w[1] >> 24 == 0)
			c->npages = 0;
		for (i = 0; i < c->ngmbuf && c->npages < NPAGES; i++)
			c->pages[c->npages++] = c->gmbuf[i];
		c->ngmbuf = 0;
		break;
	case 0x510: case 0x518: case 0x520: case 0x528:
		gm_command(g, w, n);
		break;
	case 0x558:			/*  swapbuffers()  */
		if (g->rel53) {
			rq_add(g, 0x02, w, n);
			break;
		}
		set_dispmode(g, w[0]);
		g->swap_wait |= 1 << g->cx;
		break;

	/*  IRIX 5.3 only:  */
	case 0x6b8:
		for (i = 0; i < 16 && i < n && c->nkbuf < KBUF; i++)
			c->kbuf[c->nkbuf++] = w[i];
		break;
	case 0x6c0: break;
	case 0x038: break;		/*  the highest x and y  */
	case 0x700: scrline(g, w); break;
	case 0x708:			/*  a span: y, x, width  */
		v[0] = w[1]; v[1] = v[3] = w[0];
		v[2] = w[1] + w[2] - 1;
		if (I32(w[2]) > 0)
			scrrect(g, v);
		break;
	case 0x710: break;		/*  before spans and lines  */
	case 0x718:	/*  OpenGL's: the current colour, 0 to 1 as it came (libGL
			    keeps it and sends it again), index and normal  */
		for (i = 0; i < 4; i++)
			m[i] = c->lastcol[i] / 255;
		readback_f(g, m, 4);
		break;
	case 0x720: readback_f(g, &c->ci, 1); break;
	case 0x728: readback_f(g, c->n0, 3); break;
	/*  RAMs and registers of the boards, IMP programs that the raster boards
	    keep, how polygons are subdivided: none is needed here.  */
	case 0x548: case 0x550: case 0x598: case 0x5a0: case 0x5a8: case 0x5b8:
	case 0x600: case 0x638: case 0x640: case 0x648:
		break;
	case 0x6c8: case 0x6f0:
		gm_command(g, w, n);
		break;
	case 0x6f8:
		if (n >= 4)
			window53(g, w);
		break;

	/*  Raster state:  */
	case 0x568: c->ls = w[0] & 0xffff; break;
	case 0x570: c->lsrep = (int32_t) w[0] >= 0? w[0] + 1 : 1; break;
	case 0x578: memcpy(c->pat, w, sizeof(c->pat)); break;
	case 0x580:			/*  span processors  */
		c->tx_wrap = w[0];
		break;
	case 0x588:			/*  0x40: scrmask() counts  */
		if (g->rel53) {
			c->nomask = !(w[0] & 0x40);
			set_view(c);
		}
		break;
	case 0x5b0:
		if (w[0] < 64)
			c->imp[w[0]] = w[1];
		if (g->rel53 && w[0] == 0x29)	/*  the drawing program  */
			c->entry = 0x80 + w[1] % (NIMP - 0x80);
		g->rs_ok = 0;
		break;
	/*  Textures:  */
	case 0x058: case 0x068: case 0x070: case 0x078: break;
	case 0x080:			/*  the bank  */
		g->texptr = ((w[1] >> 29) * 2 + ((w[1] >> 21) & 1)) * TEXBANK;
		break;
	case 0x060:
		g->texptr = (g->texptr & ~(TEXBANK - 1)) |
		    (w[0] & (TEXBANK - 1));
		if (!g->rel53)
			c->tx_base = g->texptr;
		break;
	case 0x090:
		if (g->rel53 && w[0] == 0x35)
			g->texptr = tex_bank53(w[1]);
		break;
	case 0x698:
		if (g->rel53)
			c->tx_base = tex_bank53(c->imp[0x25]) |
			    (w[0] & (TEXBANK - 1));
		break;
	case 0x470:
		c->tx_on = (int) fl(w[0]);
		g->rs_ok = 0;
		break;
	case 0x478:
		c->tx_w = clampi(w[1], 1, 1024);
		c->tx_h = clampi(w[2], 1, 1024);
		c->tx_max = clampi(w[4], 0, 10);
		break;
	case 0x480: case 0x6b0: break;
	case 0x488:
		c->tg_on[w[0] & 1] = fl(w[1]) != 0;
		break;
	case 0x490:			/*  TG_CONTOUR is 2, TG_LINEAR 3  */
		vec(m, w + 2, 4);
		c->tg_eye[w[0] & 1] = w[1] == 2;
		if (w[1] == 2)
			eye_plane(c, c->tg_plane[w[0] & 1], m);
		else
			memcpy(c->tg_plane[w[0] & 1], m, 4 * sizeof(float));
		break;
	case 0x5d0:			/*  the same for minified textures  */
		c->tx_entmin = 0x80 + w[0] % 0x80;
		g->rs_ok = 0;
		break;

	case 0x5c8: case 0x6a0:		/*  the IMP program for drawing  */
		c->entry = 0x80 + w[0] % (NIMP - 0x80);
		g->rs_ok = 0;
		break;
	case 0x5d8: case 0x5e0: case 0x5e8: case 0x5f0:
		for (i = 0; 2 * i + 2 < n; i++)
			if (w[0] / 2 + i < NIMP) {
				g->c->impcode[w[0] / 2 + i][0] = w[2 * i + 1];
				g->c->impcode[w[0] / 2 + i][1] = w[2 * i + 2];
			}
		g->rs_ok = 0;
		break;
	case 0x5f8: break;

	/*  Pixels:  */
	case 0x608:
		if (w[0] < 16)
			c->pm[w[0]] = w[1];
		break;
	case 0x610:
		if (w[0] < 16)
			c->pc[w[0]] = fl(w[1]);
		/*  IRIX 5.3's corners count from the window's:  */
		if (g->rel53 && w[0] < 6)
			c->pc[w[0]] += w[0] & 1? c->oy : c->ox;
		c->px_cpos = 0;
		break;
	case 0x628:
		if (w[0] < 16)
			c->pc[w[0]] = c->cx + fl(w[1]);
		c->px_cpos = 1;
		break;
	case 0x630:
		if (w[0] < 16)
			c->pc[w[0]] = c->cy + fl(w[1]);
		c->px_cpos = 1;
		break;
	case 0x618:
		switch (w[0]) {
		case 0:
			if (g->rel53 && c->npages == 0) {
				px_read_small(g, w[2]);
				break;
			}
			px_read(g, w[2]);
			c->npages = 0;
			g->msg(g->extra, GMMSG_COPYDONE, NULL, 0);
			break;
		case 1:
			c->px_on = 1;
			c->px_x = c->px_y = 0;
			c->px_skip = c->pm[6];
			break;
		case 2:
		case 4:
			px_copy(g, w[2]);
			break;
		}
		break;

	default:
		not_done(g, op, w, n);
	}
}

/*
 *  dev_sgi_vgxgl_write():
 *
 *  A word to the pipe, at offset ofs from its start.
 *
 *  A program's words come one by one, so IRIX can switch to another context
 *  in the middle of a command, or of the pixels after 0x620: when the
 *  program's time is over, or while it waits for a page that the next word is
 *  in.  The rest comes when it runs again.  The kernel (bn_switch_cx() and
 *  bn_init_cx() in 3.3.2, which nothing else interrupts for another context)
 *  begins a switch with 0x1008, and ends it with command 0.  So what had come
 *  is kept in the context then, and goes on after that.  (0x020, a new
 *  context, forgets it.)
 *
 *  A program can store to 0x1008, too: libgl's gl_forceswitch(), which
 *  nothing in libgl calls, sends such a sequence, and it works in the same
 *  way.  If a program doesn't send command 0 after it, the next switch ends
 *  it, and what had come of the program's own command then is lost, once.
 */
void dev_sgi_vgxgl_write(struct vgx_gl *g, uint32_t ofs, uint32_t v)
{
	ofs &= 0x1ff8;
	if (g->trace != NULL)
		fprintf(g->trace, "%s%03x %08x", ofs == 0x800? " " : "\n",
		    ofs, v);
	if (ofs == 0x800) {
		if (g->op == 0x620)
			px_word(g, v);
		if (g->op == 0x068) {
			*tex_at(g, g->texptr, 0) = v;
			g->texptr = (g->texptr & ~(TEXBANK - 1)) |
			    ((g->texptr + 1) & (TEXBANK - 1));
		}
		if (g->n >= g->want)
			return;
		g->w[g->n++] = v;
	} else if (ofs < 0x800) {
		g->op = ofs;
		g->n = g->want = 0;
		if (g->op == 0x620) {
			px_word(g, v);
			return;
		}
		g->n = 1;
		g->want = g->count[ofs / 8];
		g->w[0] = v;
	} else {
		if (ofs == 0x1008)
			execute(g, ofs, &v, 1);
		return;
	}
	if (g->n == g->want) {
		g->n = g->want = 0;
		execute(g, g->op, g->w, g->count[g->op / 8]);
		if (g->trace != NULL)
			fflush(g->trace);
	}
}


/*****************************************************************************/
/*  Vertex DMA  */


static int vread32(struct cpu *cpu, uint32_t a, uint32_t *v)
{
	unsigned char b[4];

	if (!cpu->memory_rw(cpu, cpu->mem, (int64_t) (int32_t) a, b, 4,
	    MEM_READ, CACHE_DATA | NO_EXCEPTIONS))
		return 0;
	*v = ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
	return 1;
}

#define	DMA_ARM		0xac005000	/*  sw zero,0x5000(zero)  */
#define	DMA_JR_RA	0x03e00008
#define	DMA_MAXWORDS	0x20000
#define	DMA_MAXMARKS	0x4000
#define	DMA_MINSTEPS	64

/*  A branch at pc, from the registers r: 1 and the next pc after the delay
    slot, 2 for "jr ra", 0 if it is none (of the kinds known here).  */
static int dma_branch(uint32_t iw, uint32_t pc, const uint32_t *r,
	uint32_t *t)
{
	int32_t a = r[(iw >> 21) & 31], b = r[(iw >> 16) & 31];
	int rt = (iw >> 16) & 31, taken;

	if (iw == DMA_JR_RA) {
		*t = r[31];
		return 2;
	}
	switch (iw >> 26) {
	case 1:
		if (rt > 1)
			return 0;
		taken = rt? a >= 0 : a < 0;
		break;
	case 4:	taken = a == b; break;
	case 5: taken = a != b; break;
	case 6: taken = a <= 0; break;
	case 7: taken = a > 0; break;
	default: return 0;
	}
	*t = taken? pc + 4 + 4 * (int16_t) iw : pc + 8;
	return 1;
}

struct dma_mark { uint16_t op, n; };

/*  Is iw, with the registers r, a store that arms the DMA?  IRIX 5.3's libgl
    has the page at 0x6000, and its X server the address in a register: there it
    is any "sw zero" to the address *arm, which the first one sets.  */
static int dma_is_arm(const struct vgx_gl *g, uint32_t iw, const uint32_t *r,
	uint32_t *arm)
{
	uint32_t a = r[(iw >> 21) & 31] + (int16_t) iw;

	if (!g->rel53)
		return iw == DMA_ARM;
	if ((iw & 0xfc1f0000) != 0xac000000 || (*arm != 0 && a != *arm))
		return 0;
	*arm = a;
	return 1;
}

static void dma_send(struct vgx_gl *g, const struct dma_mark *m, int nm,
	const uint32_t *w)
{
	int k;

	for (; nm > 0; w += m->n, m++, nm--) {
		dev_sgi_vgxgl_write(g, m->op, w[0]);
		for (k = 1; k < m->n; k++)
			dev_sgi_vgxgl_write(g, 0x800, w[k]);
	}
}

/*
 *  dev_sgi_vgxgl_dma():
 *
 *  A store to the pipe page's 0x5000 arms the DMA: the board then takes the
 *  halfword stores that follow, which are to the data of v3f() and the like,
 *  as "read this for me": (op / 8) << 8 | (words - 1), or with 0x80 for the
 *  other cache lines of the same data.  They must not reach memory, so the
 *  code after the arm, to its "jr ra" or to something that is not known
 *  here, is done by this function.  Only libgl_s has such code.
 *
 *  A TLB miss must be taken by the guest, which then runs an arm again: the
 *  last one, or if there was only the first, that, and it goes on from where
 *  it was stopped.  It is the same when the CPU's turn is over: each step
 *  counts as an instruction, so that a program that arms the DMA and then
 *  loops doesn't stop the machine's time.
 */
void dev_sgi_vgxgl_dma(struct vgx_gl *g, struct cpu *cpu)
{
	static uint32_t words[DMA_MAXWORDS];
	static struct dma_mark marks[DMA_MAXMARKS];
	struct vcx *c = g->c;
	uint32_t r[32], armr[32], armpc, pc = cpu->pc, iw, v, t = 0;
	uint32_t first = pc, miss = 0, arm = 0;
	int maxsteps = cpu->dyntrans_chunk - cpu->n_translated_instrs;
	uint64_t paddr;
	int i, k, nw = 0, nm = 0, armnm = 0, steps, ds = cpu->delay_slot, b = 0;

	for (i = 0; i < 32; i++)
		r[i] = cpu->cd.mips.gpr[i];
	if (!vread32(cpu, pc, &iw) || !dma_is_arm(g, iw, r, &arm) || (ds &&
	    (!vread32(cpu, pc - 4, &iw) ||
	    (b = dma_branch(iw, pc - 4, r, &t)) == 0))) {
		debugmsg_cpu(cpu, g->subsys, "", VERBOSITY_WARNING,
		    "vertex DMA from an unknown place, pc 0x%08x", pc);
		return;
	}
	armpc = 0;
	pc = ds? t : pc + 4;
	if (maxsteps < DMA_MINSTEPS)
		maxsteps = DMA_MINSTEPS;

	/*  A signal's handler may have drawn since the stop: a state that isn't
	    this arm's is kept.  (k0 and k1 are the kernel's.)  */
	for (i = 1; i < 32; i++)
		if (r[i] != c->dma_gpr[i] && i != 26 && i != 27)
			break;
	if (c->dma_pc == first && i == 32) {
		for (i = 1; i < 32; i++)
			if (i != 26 && i != 27)
				r[i] = c->dma_r[i];
		pc = c->dma_at;
		b = 0;
		c->dma_pc = 0;
	}

	for (steps = 0; b != 2; steps++) {
		int op, rs, rt, rd, f, sa;
		int32_t imm;

		if (steps >= maxsteps)
			goto stop;
		if (!vread32(cpu, miss = pc, &iw))
			goto stop;
		/*  A branch and its delay slot are done together:  */
		b = dma_branch(iw, pc, r, &t);
		if (b && !vread32(cpu, miss = pc + 4, &iw))
			goto stop;
		op = iw >> 26; rs = (iw >> 21) & 31; rt = (iw >> 16) & 31;
		rd = (iw >> 11) & 31; sa = (iw >> 6) & 31; f = iw & 0x3f;
		imm = (int16_t) iw;
		if (dma_is_arm(g, iw, r, &arm) && !b) {
			armpc = pc;
			armnm = nm;
			memcpy(armr, r, sizeof(r));
		} else if (iw == 0 || dma_is_arm(g, iw, r, &arm))
			;
		else if (op == 0x09)
			r[rt] = r[rs] + imm;
		else if (op == 0x0a)
			r[rt] = (int32_t) r[rs] < imm;
		else if (op == 0x0b)
			r[rt] = r[rs] < (uint32_t) imm;
		else if (op == 0x0c)
			r[rt] = r[rs] & (uint16_t) imm;
		else if (op == 0x0d)
			r[rt] = r[rs] | (uint16_t) imm;
		else if (op == 0x0f)
			r[rt] = (uint32_t) imm << 16;
		else if (op == 0 && f == 0x21)
			r[rd] = r[rs] + r[rt];
		else if (op == 0 && f == 0x23)
			r[rd] = r[rs] - r[rt];
		else if (op == 0 && f == 0x24)
			r[rd] = r[rs] & r[rt];
		else if (op == 0 && f == 0x25)
			r[rd] = r[rs] | r[rt];
		else if (op == 0 && f == 0x00)
			r[rd] = r[rt] << sa;
		else if (op == 0 && f == 0x02)
			r[rd] = r[rt] >> sa;
		else if (op == 0 && f == 0x03)
			r[rd] = (int32_t) r[rt] >> sa;
		else if (op == 0x23) {			/*  lw  */
			if (!vread32(cpu, miss = r[rs] + imm, &v))
				goto stop;
			r[rt] = v;
		} else if (op == 0x29) {		/*  sh  */
			uint32_t code = r[rt] & 0xffff;
			uint32_t a = (r[rs] + imm) & ~3;
			int cnt = (code & 0x1f) + 1;
			if (code & 0x80)
				cnt = 0;
			else if (nm >= DMA_MAXMARKS ||
			    nw + cnt > DMA_MAXWORDS) {
				/*  Full.  The arms until now are done:  */
				dma_send(g, marks, nm, words);
				nm = nw = 0;
				armpc = 0;
			}
			for (k = 0; k < cnt; k++)
				if (!vread32(cpu, miss = a + 4 * k,
				    &words[nw + k]))
					goto stop;
			if (cnt > 0) {
				marks[nm].op = (code >> 8) << 3;
				marks[nm++].n = cnt;
				nw += cnt;
			}
		} else {
			if (b)
				b = 0;
			break;
		}
		r[0] = 0;
		pc = b? t : pc + 4;
		miss = 0;
	}
	dma_send(g, marks, nm, words);
	goto done;

stop:
	if (armpc != 0) {
		/*  The guest runs the last arm, and has a miss there.  */
		dma_send(g, marks, armnm, words);
		pc = armpc;
		memcpy(r, armr, sizeof(r));
		goto done;
	}
	dma_send(g, marks, nm, words);
	c->dma_pc = first;
	c->dma_at = pc;
	memcpy(c->dma_r, r, sizeof(r));
	for (i = 0; i < 32; i++)
		c->dma_gpr[i] = cpu->cd.mips.gpr[i];
	if (steps < maxsteps) {
		if (!cpu->translate_v2p(cpu, (int64_t) (int32_t) miss,
		    &paddr, 0)) {
			cpu->n_translated_instrs += steps;
			return;
		}
		c->dma_pc = 0;		/*  no miss: the guest shall see  */
	} else {
		pc = ds? first - 4 : first;
		memcpy(r, c->dma_gpr, sizeof(r));
	}
done:
	for (i = 1; i < 32; i++)
		if (r[i] != (uint32_t) cpu->cd.mips.gpr[i])
			cpu->cd.mips.gpr[i] = (int64_t) (int32_t) r[i];
	/*  As in dev_sgi_gm.c's gm_dma_skip().  */
	cpu->delay_slot = NOT_DELAYED;
	cpu->pc = (int64_t) (int32_t) pc;
	if (cpu->is_32bit)
		mips32_pc_to_pointers(cpu);
	else
		mips_pc_to_pointers(cpu);
	if (ds)
		cpu->delay_slot = EXCEPTION_IN_DELAY_SLOT;
	cpu->n_translated_instrs += steps;
	if (cpu->n_translated_instrs >= cpu->dyntrans_chunk)
		mips_cpu_stop_after_instr(cpu);		/*  (at pc)  */
}


/*****************************************************************************/
/*  The screen  */


static void show(struct vgx_gl *g, int x0, int y0, int x1, int y1)
{
	struct vfb_data *fb = g->fb;
	int x, y;

	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 >= XS) x1 = XS - 1;
	if (y1 >= YS) y1 = YS - 1;
	if (x0 > x1 || y0 > y1)
		return;
	for (y = y0; y <= y1; y++) {
		int o = y * XS + x0;
		unsigned char *p = fb->framebuffer + o * 3;
		if (g->blank) {
			memset(p, 0, (x1 - x0 + 1) * 3);
			continue;
		}
		for (x = x0; x <= x1; x++, o++, p += 3) {
			uint32_t mode = g->widmode[g->wid[o]];
			uint32_t v = g->pl[(mode >> 2) & 1][o];
			int aux = g->aux[o], a = 0, ci = mode & 3;
			uint8_t rgb[3], *q = rgb;

			if (mode & 0x60)		/*  popup  */
				a = aux & 0xc;
			if (mode & 0x18)		/*  overlay  */
				a |= aux & 3;
			if (ci)
				v &= ci == 3? 0xff : 0xfff;
			if (a)
				q = g->auxmap[a];
			else if (!ci && (mode & 0x4000) && (v >> 24))
				q = g->ovmap[v >> 24];
			else if ((v & 0xffffff) == 0 && (mode & 0x80) &&
			    (aux & 3))			/*  underlay  */
				q = g->auxmap[aux & 3];
			else if (ci)
				q = g->cmap[v];
			else
				setmap(rgb, v);
			for (a = 0; a < 3; a++)
				p[a] = g->gamma[a][q[a]];
		}
	}
	if (fb->update_x1 == -1 || fb->update_x1 > x0)
		fb->update_x1 = x0;
	if (fb->update_x2 == -1 || fb->update_x2 < x1)
		fb->update_x2 = x1;
	if (fb->update_y1 == -1 || fb->update_y1 > y0)
		fb->update_y1 = y0;
	if (fb->update_y2 == -1 || fb->update_y2 < y1)
		fb->update_y2 = y1;
}

/*
 *  dev_sgi_vgxgl_flush():
 *
 *  To be called at each tick.  If now is set, brings the framebuffer up to
 *  date, with the cursor at cx, cy (from the top).  Returns 0 if graphics
 *  hasn't started.
 */
int dev_sgi_vgxgl_flush(struct vgx_gl *g, int now, int cx, int cy)
{
	int x, y;

	record_poll(g);
	if (!g->shown)
		return 0;
	if (!now)
		return 1;
	if (g->cmap_dirty)
		dirty_all(g);
	g->cmap_dirty = 0;
	if (cx != g->cur_x || cy != g->cur_y)
		g->cur_moved = 1;
	if (g->dx0 > g->dx1 && !g->cur_moved)
		return 1;
	if (g->cur_drawn)
		show(g, g->cur_x - CURSOR / 2, g->cur_y - CURSOR / 2,
		    g->cur_x + CURSOR / 2, g->cur_y + CURSOR / 2);
	show(g, g->dx0, g->dy0, g->dx1, g->dy1);
	g->dx0 = XS; g->dy0 = YS;
	g->dx1 = g->dy1 = -1;
	g->cur_x = cx; g->cur_y = cy;
	g->cur_moved = 0;
	g->cur_drawn = g->cur_on;
	if (!g->cur_on || g->blank)
		return 1;
	cx -= CURSOR / 2; cy -= CURSOR / 2;
	show(g, cx, cy, cx + CURSOR - 1, cy + CURSOR - 1);
	for (y = 0; y < CURSOR; y++)
		for (x = 0; x < CURSOR; x++)
			if (g->cur[y][x] && cx + x >= 0 && cx + x < XS &&
			    cy + y >= 0 && cy + y < YS)
				memcpy(g->fb->framebuffer + ((cy + y) * XS +
				    cx + x) * 3, g->curmap[g->cur[y][x]], 3);
	return 1;
}

/*
 *  dev_sgi_vgxgl_retrace():
 *
 *  The contexts that wait for a swapbuffers() since the last retrace, bit n
 *  for context n.
 */
uint32_t dev_sgi_vgxgl_retrace(struct vgx_gl *g)
{
	uint32_t w = g->swap_wait;

	g->swap_wait = 0;
	return w;
}

/*
 *  dev_sgi_vgxgl_rel53():
 *
 *  The microcode that starts is IRIX 5.3's, or not.
 */
void dev_sgi_vgxgl_rel53(struct vgx_gl *g, int on)
{
	size_t i;

	g->rel53 = on;
	for (i = 0; i < 768; i++)
		g->gamma[i / 256][i % 256] = i;
	memset(g->count, 1, sizeof(g->count));
	for (i = 0; i < sizeof(counts) / sizeof(counts[0]); i++)
		g->count[counts[i].op / 8] = counts[i].n;
	for (i = 0; on && i < sizeof(counts53) / sizeof(counts53[0]); i++)
		g->count[counts53[i].op / 8] = counts53[i].n;
}

/*
 *  dev_sgi_vgxgl_retrace53():
 *
 *  IRIX 5.3's vertical retrace, number count: does what waited for it, and
 *  returns the mask of the window IDs whose buffers were swapped.  room is how
 *  many messages the host can be sent now; what needs more waits on.
 */
uint32_t dev_sgi_vgxgl_retrace53(struct vgx_gl *g, uint32_t count, int room)
{
	int i, n = 0;
	uint32_t w;

	for (i = 0; i < g->n_rq; i++) {
		struct vgx_rq r = g->rq[i];

		if (room <= 0 || (r.code == 0x02 && r.a[1] > count)) {
			g->rq[n++] = r;
			continue;
		}
		if (r.code == 0x01)
			room --;
		rq_do(g, &r);
	}
	g->n_rq = n;
	if (g->vsync) {
		put32(g, GMSTAT_VSYNC, ++g->vsync_count);
		if (room > 0)
			g->msg(g->extra, GMMSG_VSYNC, NULL, 0);
	}
	w = g->swap_wait;
	g->swap_wait = 0;
	return w;
}

/*
 *  dev_sgi_vgxgl_cursor53():
 *
 *  The cursor's mode (0: none), number and three colours, from the status
 *  block (struct cursorstuff_s in <sys/gmhost.h>), and if the screen is blank.
 */
void dev_sgi_vgxgl_cursor53(struct vgx_gl *g, int mode, int id,
	const uint32_t *colors, int blank)
{
	uint8_t rgb[3];
	int i;

	if (g->cur_on != (mode != 0)) {
		g->cur_on = mode != 0;
		g->cur_moved = 1;
	}
	if (id != g->cur_id) {
		g->cur_id = id;
		memcpy(g->cur, g->curs[id & 0xff], sizeof(g->cur));
		g->cur_moved = 1;
	}
	for (i = 0; i < 3; i++) {
		setmap(rgb, colors[i]);
		if (memcmp(rgb, g->curmap[i + 1], 3) != 0) {
			memcpy(g->curmap[i + 1], rgb, 3);
			g->cur_moved = 1;
		}
	}
	/*  The kernel's (blank) or a program's; that the kernel's ends also ends
	    a program's.  (_do_blank_screen(), and the retrace.)  */
	if (g->kblank && !blank)
		g->glblank = 0;
	g->kblank = blank;
	blank = blank || g->glblank;
	if (g->blank != blank) {
		g->blank = blank;
		dirty_all(g);
	}
}

/*
 *  dev_sgi_vgxgl_reset():
 *
 *  The GM was reset, or shows its textport.
 */
void dev_sgi_vgxgl_reset(struct vgx_gl *g)
{
	int i;

	g->shown = 0;
	g->cur_on = 0;
	g->swap_wait = 0;
	g->n_rq = 0;
	g->cur_id = -1;
	g->blank = g->kblank = g->glblank = 0;
	g->vsync = 0;
	g->op = g->n = g->want = 0;
	g->switching = 0;
	for (i = 0; i < NCX; i++)
		cx_reset(&g->cxs[i]);
	g->c = &g->cxs[g->cx = 0];
	g->rs_ok = 0;
}

/*
 *  dev_sgi_vgxgl_init():
 *
 *  mem() reads or writes main memory for the GM; msg() sends the host a
 *  message.
 */
struct vgx_gl *dev_sgi_vgxgl_init(struct vfb_data *fb, int subsys,
	void *extra, void (*mem)(void *, uint32_t, void *, size_t, int),
	void (*msg)(void *, uint32_t, const void *, uint32_t))
{
	struct vgx_gl *g;
	const char *s = getenv("GXEMUL_VGX_TRACE");
	size_t i;

	CHECK_ALLOCATION(g = (struct vgx_gl *) malloc(sizeof(*g)));
	memset(g, 0, sizeof(*g));
	g->fb = fb;
	g->subsys = subsys;
	g->extra = extra;
	g->mem = mem;
	g->msg = msg;
	for (i = 0; i < 2; i++)
		CHECK_ALLOCATION(g->pl[i] = (uint32_t *) calloc(XS * YS, 4));
	CHECK_ALLOCATION(g->z = (int32_t *) calloc(XS * YS, 4));
	CHECK_ALLOCATION(g->stamp = (uint32_t *) calloc(XS * YS, 4));
	CHECK_ALLOCATION(g->texram = (uint32_t *) calloc(16 * TEXBANK, 4));
	CHECK_ALLOCATION(g->aux = (uint8_t *) calloc(XS * YS, 1));
	CHECK_ALLOCATION(g->wid = (uint8_t *) calloc(XS * YS, 1));
	CHECK_ALLOCATION(g->wid2 = (uint8_t *) calloc(XS * YS, 1));
	dev_sgi_vgxgl_rel53(g, 0);
	if (s != NULL)
		g->trace = fopen(s, "w");
	dirty_all(g);
	dev_sgi_vgxgl_reset(g);
	return g;
}
