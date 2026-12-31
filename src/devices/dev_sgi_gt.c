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
 *  COMMENT: SGI GT graphics: drawing the GL's tokens, high level
 *
 *  dev_sgi_gm.c takes the tokens of the GT's pipe apart (an opcode, a
 *  format and up to four words); this draws them, in C, the way the
 *  geometry engines, the polygon processor and the raster boards
 *  would.  What the tokens mean was found from IRIX 3.3.2's libgl_s:
 *
 *	0x01-0x04  (4 floats)  the rows of the current matrix (a vertex
 *		   is a row vector: v' = v M)
 *	0x2d	   (4 floats)  viewport: x half size, x centre, y half
 *		   size, y centre, in screen pixels
 *	0x14	   a vertex: 2 or 3 integers (format 9, 10), 2, 3 or 4
 *		   floats (format 1, 2, 3); 0x16 the same, 4 integers (v4s)
 *	0x17	   a vertex relative to the last one (rmv2i, rdr2i: 2
 *		   integers or floats); 0x18 the same in 3D (rmv, rdr)
 *	0x42	   the next vertex moves (move2i, and before draw2i)
 *	0x3d	   the next vertex draws a line from the last one
 *	0x43	   the next vertex sets the character position (cmov)
 *	0x19	   a filled polygon starts; 0x4c fills it (rectfi is a
 *		   polygon of four vertices), endpolygon()'s 0x1c too
 *	0x1f	   colour index: an integer (format 8, color()) or a float
 *		   (format 0, colorf()); 0x20 (4 integers) RGB colour
 *	0x7a	   writemask; 0x7b (4 integers, or one packed) RGB writemask
 *
 *  IRIX 5.3's differences are listed at dev_sgi_gt_rel53().
 *
 *  Each of the GM's 16 graphics contexts (IRIX switches them with the
 *  token at 0xc4) has its own state.  Pixels are 24-bit RGB, in the
 *  framebuffer that the textport also uses; y is from the bottom.
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "devices.h"
#include "misc.h"


#define	GT_XSIZE	1280
#define	GT_YSIZE	1024
#define	GT_NCX		16
#define	GT_MAXPOLY	256
#define	GT_CMAPSIZE	4096
#define	GT_NOCI		0xffff

enum { V_MOVE, V_DRAW, V_POLY, V_CMOV, V_OUTLINE, V_TMESH, V_LINE, V_POINT };

#define	GT_MSTACK	32
#define	GT_NLIGHTS	8
#define	GT_SPECTAB	64
#define	GT_MAXNAMES	999		/*  of the name stack, as in gm.u  */
#define	GT_MAXHITS	32769		/*  halfwords: one more than IRIX's
					    largest buffer, so that it sees
					    when more did not fit  */
#define	GT_MAXBOX	11		/*  4 corners, and one more from each of
					    the clipping planes  */

struct gt_cx {
	float		m[4][4];
	float		r[4][4];	/*  rows of a matrix to multiply by  */
	float		stack[GT_MSTACK][4][4];
	float		nm[3][3];	/*  the normal matrix  */
	float		nr[3][3];	/*  rows of one to multiply by  */
	float		nstack[GT_MSTACK][3][3];
	int		renorm;		/*  nm changes a normal's length: make it 1
					    again (token 0xf); not on the stack:
					    libgl keeps its level  */
	/*  Lighting.  The host keeps the bound lights in entries 0 to
	    nlights - 1 of the GE's table (entry n is at address 113 +
	    16 n): the direction in eye coordinates of a light at
	    infinity, or a local light's position, and its colour.  The
	    table of (N.H)^shininess starts at address 0, with a scale
	    and offset from N.H to an entry's number.  */
	int		lit;		/*  lighting is on  */
	int		nlights;
	int		lviewer;	/*  the viewer is at the eye's origin  */
	float		lpos[GT_NLIGHTS][3];
	int		llocal[GT_NLIGHTS];	/*  lpos is a position  */
	float		lightcol[GT_NLIGHTS][3];
	float		att[2];		/*  of local lights: constant, linear  */
	float		mdiff[3], mspec[3], mamb[3], memis[3];
	float		samb[3];	/*  the scene's and the lights' ambient  */
	float		spectab[GT_SPECTAB];
	float		spec_scale, spec_off;
	int		addr28;		/*  the last token 0x28's address  */
	int		lcolor;		/*  the colour comes from nrm  */
	int		lmc;		/*  lmcolor() is not LMC_COLOR: RGB
					    colours set lmc_mat, or nothing  */
	uint8_t		lmc_mat[4];	/*  the material's diffuse, specular,
					    ambient, emission  */
	float		eye[2][3];	/*  screen to eye coordinates: x / w, y / w,
					    z / w times eye[0], plus eye[1]  */
	int		sp;
	float		vp[4];		/*  x half, x centre, y half, y centre  */
	float		vz[2];		/*  z half, z centre (token 0x2e), what
					    lsetdepth() sets: see GT_ZMAX  */
	int		auxsh;		/*  aux planes drawn: 2 popup (token
					    0x41 is 4), 0 over/underlay (1)  */
	int		auxmode;	/*  its window's auxmode[]  */
	uint8_t		cur[3], alpha;	/*  the current colour  */
	float		curf[4];	/*  the same, r, g, b, alpha, but can be
					    above 255: see gt_clampcol()  */
	float		vcol[4];	/*  the last vertex's colour, lit or not:
					    r, g, b (can be above 255), and the
					    index or alpha  */
	float		malpha;		/*  the diffuse colour's alpha, which
					    is a lit vertex's  */
	int		lci;		/*  light colour indices, not RGB:  */
	float		cidx[4];	/*  the material's ambient index, from there
					    to the diffuse one, from that to the
					    specular one, and the specular one  */
	uint8_t		mask[3], amask;
	int		mode;
	float		lx, ly;		/*  the last vertex, on the screen  */
	int		npoly;
	float		px[GT_MAXPOLY], py[GT_MAXPOLY];	/*  on the screen  */
	float		hx[GT_MAXPOLY], hy[GT_MAXPOLY], hw[GT_MAXPOLY];
	float		hz[GT_MAXPOLY], pz[GT_MAXPOLY];
	float		hcol[GT_MAXPOLY][4], pcol[GT_MAXPOLY][4];
					/*  each vertex's r, g, b, and index
					    or alpha (gt_curcol())  */
	int		nh;		/*  vertices, homogeneous (before clipping)  */
	float		lhx, lhy, lhw, lhz;	/*  the last vertex, homogeneous  */
	float		lcol[4];	/*  and its colour  */
	float		tm[2][8];	/*  a triangle mesh's two vertices
					    (x, y, z, w, colour), older first  */
	int		tm_n;		/*  how many of them there are  */
	int		tm_odd;		/*  the older came second in the last
					    triangle: the next one's vertices
					    run the other way  */
	int		cull;		/*  backface() or frontface() is on:  */
	int		cull_front;	/*  frontface()  */
	int		cull_all;	/*  both  */
	int		oldpoly;	/*  polf(), rectf() and the like have an
					    outline: glcompat()  */
	int		rev;		/*  gt_fill(): the vertices are in the
					    reverse order (tm_odd)  */
	int		line_first;	/*  bgnline(): no vertex yet  */
	float		go[4];		/*  the current graphics position, in
					    object coordinates: the last vertex
					    (not cmov, not a curve's steps);
					    rmv and rdr add to it  */
	float		nrm[3];		/*  the current normal (n3f)  */
	int		gouraud;	/*  shademodel(GOURAUD): token 0x50 -2;
					    for meshes only, see gt_fill()  */
	int		cimode;		/*  the colour was last set as an index  */
	double		(*cv)[2][5];	/*  sgi_gt's, while a polygon needs it  */
	int		sh_on;		/*  the primitive's colour varies:  */
	float		sa[4], sb[4], sc[4];	/*  colour = sa x + sb y + sc,  */
	float		smin[4], smax[4];	/*  kept to its vertices' range  */
	float		cmovx, cmovy;	/*  the character position  */
	float		cmovz;		/*  and its z / w, for the z buffer
					    and depthcue()  */
	float		cmovw;		/*  and w, for the lights  */
	int		str;		/*  in a charstr(), whose colour is  */
	float		strcol[4];
	int		cmov_wrap;	/*  after token 0xd0, before 0xd1: a
					    0x43 there is a cmov(), not a
					    point (see token 0x43)  */
	int		cmov_out;	/*  it was clipped away, beyond the near
					    or far plane: no characters  */
	int		mx0, mx1, my0, my1;	/*  screen mask, inclusive  */
	/*  IRIX 5.3's: the kernel says where the window is (token 0xd5: left,
	    right, bottom, top), and libgl's viewport and screen mask are
	    from its corner.  See gt_window53().  */
	int		win[4];
	float		wvp[4];		/*  left, right, bottom, top  */
	float		wmsk[4];
	int		wid53;		/*  token 0xd6, 0: see reg_f  */
	uint32_t	gwmask;		/*  tokens 0x7a and 0x7b's, which  */
	uint8_t		gmask[3];	/*  register 0 can differ from  */
	uint32_t	ci;		/*  colour index  */
	uint32_t	wmask;		/*  writemask(): the index bits written  */
	uint32_t	reg_a;		/*  raster register 0xa: bits 0-3, the
					    buffers written (front, back, z,
					    and alone, the aux planes)  */
	uint32_t	reg_f;		/*  register 0xf: 0x10, draws only
					    where the WID is the context's  */
	int		wid;		/*  draws where the WID is this; -1: all  */
	int		pat_on;		/*  a fill pattern (GM command 0xc)  */
	int		filling;	/*  a polygon or clear(): the pattern
					    counts  */
	int		zcol;		/*  gt_span() compares colours, not z:
					    see gt_zcolor()  */
	int		zsrc_depth;	/*  zsource() == ZSRC_DEPTH: GM variable
					    0xfa2 is 0 (zbuffer(TRUE) sends it
					    too; zbuffer(FALSE) and winopen()
					    send 1)  */
	uint32_t	reg_5;		/*  GM register 5: the raster mode;
					    0x200, draws in the WID planes  */
	uint32_t	reg_7;		/*  GM command 7's value: 0x20000 is
					    zbuffer() in RGB programs  */
	int		dbl;		/*  has drawn to the back buffer  */
	int		clr_pend;	/*  token 0x23 seen, see gt_clear23()  */
	uint16_t	ls;		/*  the line style (GM variable 0xfaa)  */
	int		lsrep;		/*  pixels a bit of it (0xfa6 + 1)  */
	int		lw;		/*  linewidth() (0xfa7), 1 to GT_MAXLW  */
	/*  linesmooth(), pntsmooth() and subpixel(), see gt_aaline():  */
	int		aaline, aapoint, subpix;	/*  attributes 11,
					    12 and 16  */
	int		aaline_ci;	/*  GM variable 0xfa3 is 0  */
	/*  depthcue(), see gt_cue():  */
	int		cue;		/*  attribute 0  */
	float		cuez[2];	/*  token 0x2b: z is kept in this range  */
	float		cuem[3], cuea[3];	/*  token 0x2c: r (or the index),
					    g, b = cuem z + cuea  */
	int		cov;		/*  gt_span() draws a pixel of one,
					    covered so much: 1 to 255; 0: all
					    of the pixel, not a smooth one  */
	int		zon;		/*  the primitive has a z plane:  */
	double		za, zb, zc;	/*  z = za x + zb y + zc, as in zbuf,  */
	double		zmin, zmax;	/*  kept to its vertices' range  */
	uint32_t	reg_0;		/*  register 0, the planes written:
					    czclear() sets bits 24-31 for an
					    RGB colour, not for an index  */
	int		clr_set;	/*  GM command 0xd fills with clr, not
					    with the current colour:  */
	uint32_t	clr;		/*  GM command 0x10's value  */
	uint32_t	pat[32];	/*  see GT_PATTERN()  */
	/*  pick(), gselect() and feedback(), see dev_sgi_gt_names():  */
	int		pick;		/*  one of them is on (GM variable
					    0xfa1 is 0): nothing is drawn  */
	int		feedback;	/*  it is feedback()  */
	int		hit;		/*  a hit since the names changed  */
	int		nnames, nhits;
	uint16_t	names[GT_MAXNAMES];
	uint16_t	hits[GT_MAXHITS];	/*  the records so far  */
	/*  bbox2(), see gt_bbox():  */
	int		bbox;		/*  GM variable 0xfa5 is 0  */
	int		nbox;
	uint16_t	box[8 * GT_MAXBOX];	/*  8 halfwords a corner  */
};

/*  Where a context draws, as libgl sets it for the GT's raster board (with
    no such board it uses register 0xf's bits 0x1e0 instead).  */
#define	GT_AUX(c)	(((c)->reg_a & 0xf) == 8)
#define	GT_WIDS(c)	((c)->reg_5 & 0x200)
/*  What it reads (register 0xa's bits 0x300, setreadbank() in libgl):
    bank A, bank B, the z buffer, or the aux planes.  */
#define	GT_READSRC(c)	(((c)->reg_a >> 8) & 3)
enum { GT_READA, GT_READB, GT_READZ, GT_READAUX };

#define	GT_CURSOR	64

struct sgi_gt {
	double		cv[GT_XSIZE][2][5];	/*  gt_columns(): for a column,
					    r, g, b, index or alpha, and z at
					    y = 0, and their slopes in y  */
	struct vfb_data	*fb;
	/*  The colour planes: two banks, A and B.  Register 0xa's bits 0
	    and 1 say which a context draws to; each window ID shows one
	    (disp), which swapbuffers changes.  */
	uint8_t		img[GT_YSIZE][GT_XSIZE][3];	/*  bank A  */
	uint8_t		imgb[GT_YSIZE][GT_XSIZE][3];	/*  bank B  */
	uint8_t		disp[256];
	/*  Each colour-plane pixel's colour index, per bank, or GT_NOCI
	    where an RGB colour was drawn: mapcolor() changes how those
	    pixels look, and readpixels() reads them.  */
	uint16_t	cia[GT_YSIZE][GT_XSIZE], cib[GT_YSIZE][GT_XSIZE];
	uint8_t		cmap_chg[GT_CMAPSIZE / 8];	/*  since the last flush  */
	int		cmap_dirty;
	/*  How many pixels (both banks) hold each index, and the rows (from
	    the top) they may be in, so that a mapcolor() of an index no
	    pixel holds costs nothing and one that some do repaints only
	    their rows.  gt_ci_set() keeps them.  The rows only grow while
	    the count is above 0.  */
	uint32_t	ci_count[GT_CMAPSIZE];
	int16_t		ci_y0[GT_CMAPSIZE], ci_y1[GT_CMAPSIZE];
	int		cmap_y0, cmap_y1;		/*  the rows to repaint  */
	uint32_t	zbuf[GT_YSIZE][GT_XSIZE];	/*  0 .. GT_ZMAX  */
	/*  A blended polygon draws no pixel twice: once is its number (0:
	    not one), in onceid where it has drawn.  */
	uint32_t	once, lastonce;
	uint32_t	onceid[GT_YSIZE][GT_XSIZE];

	/*  The cursor: 64 x 64, two planes, rows from the top; colour 0
	    is transparent.  Its hot spot is pixel (32, 32).  */
	uint8_t		cur[GT_CURSOR][GT_CURSOR];
	uint8_t		curmap[4][3];
	int		cur_loaded, cur_x, cur_y;	/*  screen, from the top  */
	int		cur_drawn, cur_dx, cur_dy;	/*  where it is in fb  */
	int		cx;
	struct gt_cx	c[GT_NCX];
	/*  Each context's state as gl_storestate() last read it (token
	    0xc7), for gl_loadstate() to give to another context.  */
	struct gt_cx	saved[GT_NCX];
	int		saved_ok[GT_NCX];
	uint32_t	saved_gen[GT_NCX];	/*  in the record, see 0xc7  */
	uint32_t	gen;
	int		disp_cx[256];	/*  1 + the context that last set disp[]  */
	int		subsys;		/*  the GM's, for debug messages  */
	uint8_t		cmap[GT_CMAPSIZE][3];
	uint8_t		wid[GT_YSIZE][GT_XSIZE];	/*  window IDs  */

	/*  The aux planes, 4 bits: popup (0xc), overlay or underlay (0x3).
	    0 shows the colour planes, others the colour auxmapcolor()
	    gave them.  auxmode: what each WID shows, from GM function
	    0x26 (gl_auxresolve): the planes << 3, 0x80 for underlay.  */
	uint8_t		auxmode[256];
	uint8_t		smallmap[256];	/*  5.3: 0x10 + the colour map, if the
					    ID is in multimap() mode  */
	int		blank;		/*  the screen is black (5.3)  */
	uint8_t		ovl[GT_YSIZE][GT_XSIZE];
	uint8_t		auxmap[16][3];
	int		dx0, dy0, dx1, dy1;	/*  dirty, fb coordinates  */
	int		shown;		/*  the image is on the screen  */
	int		rel53;		/*  IRIX 5.3's microcode, see
					    dev_sgi_gt_rel53()  */
	uint8_t		gamma[3][256];	/*  what the DACs make of r, g, b: only
					    with that  */
};


static float f32(uint32_t w)
{
	union { uint32_t u; float f; } x;
	x.u = w;
	return x.f;
}

/*  Something the guest sent that cannot be right: to stderr, at most
    20 times, since a looping program could repeat it every frame.  */
static void gt_warn(const char *fmt, ...)
{
	static int count = 0;
	va_list ap;

	if (count >= 20)
		return;
	count ++;
	va_start(ap, fmt);
	fprintf(stderr, "[ sgi_gt: ");
	vfprintf(stderr, fmt, ap);
	fprintf(stderr, "%s ]\n", count == 20? " (no more of these)" : "");
	va_end(ap);
}

/*  Which aux planes a new context's window shows: none (gm.u's _init_context(),
    0x980603b0, starts its window mode as 1, with bits 3-7 0).  libgl's
    gl_auxresolve() turns them on when a program opens a window: all four, no
    underlay, in every program seen.  */
#define	GT_AUXMODE	0
#define	GT_AUXALL	0x78

/*
 *  The z buffer has 23 bits (getgdesc()'s GD_ZMIN is 0, GD_ZMAX 0x7fffff).
 *  lsetdepth(near, far) maps z / w = -1 (the near clipping plane) to near
 *  and 1 (the far one) to far: libgl sends (far - near) / 2 and
 *  (near + far) / 2 + 0.5 in token 0x2e, each time with the viewport.
 *  near may be greater than far.
 */
#define	GT_ZMAX		0x7fffff

/*  The widest line drawn (linewidth()'s values are guest halfwords).  */
#define	GT_MAXLW	256

static void gt_reset_cx(struct gt_cx *c)
{
	int i;

	memset(c, 0, sizeof(*c));
	for (i = 0; i < 4; i++)
		c->m[i][i] = 1.0;
	for (i = 0; i < 3; i++)
		c->nm[i][i] = 1.0;
	c->vp[0] = GT_XSIZE / 2.0; c->vp[1] = GT_XSIZE / 2.0;
	c->vp[2] = GT_YSIZE / 2.0; c->vp[3] = GT_YSIZE / 2.0;
	c->vz[0] = GT_ZMAX / 2.0; c->vz[1] = GT_ZMAX / 2.0 + 0.5;
	c->mask[0] = c->mask[1] = c->mask[2] = c->amask = 0xff;
	c->reg_a = 0x841;
	c->wmask = GT_CMAPSIZE - 1;
	c->ls = 0xffff;
	c->lsrep = 1;
	c->lw = 1;
	c->oldpoly = 1;
	c->wid = -1;
	c->auxmode = GT_AUXMODE;
	c->go[3] = 1.0;
	for (i = 0; i < 3; i++)
		c->eye[0][i] = 1.0;
	c->att[0] = 1.0;
	c->malpha = 1.0;
	c->mx0 = 0; c->mx1 = GT_XSIZE - 1;
	c->my0 = 0; c->my1 = GT_YSIZE - 1;
	c->win[1] = c->wvp[1] = c->wmsk[1] = GT_XSIZE - 1;
	c->win[3] = c->wvp[3] = c->wmsk[3] = GT_YSIZE - 1;
	c->gwmask = GT_CMAPSIZE - 1;
	c->gmask[0] = c->gmask[1] = c->gmask[2] = 0xff;
}

struct sgi_gt *dev_sgi_gt_init(struct vfb_data *fb, int subsys)
{
	struct sgi_gt *g;
	int i;

	CHECK_ALLOCATION(g = (struct sgi_gt *) malloc(sizeof(struct sgi_gt)));
	memset(g, 0, sizeof(*g));
	g->fb = fb;
	g->subsys = subsys;
	for (i = 0; i < GT_NCX; i++)
		gt_reset_cx(&g->c[i]);
	g->dx0 = g->dy0 = GT_XSIZE;
	g->dx1 = g->dy1 = -1;

	for (i = 0; i < GT_XSIZE * GT_YSIZE; i++) {
		(&g->zbuf[0][0])[i] = GT_ZMAX;
		(&g->cia[0][0])[i] = (&g->cib[0][0])[i] = GT_NOCI;
	}
	memset(g->auxmode, GT_AUXMODE, sizeof(g->auxmode));
	/*  The popup colours, each 4 entries (any overlay bits below).
	    4Sight draws its menus' text and shadows in 2 and fills them
	    with 3, black and white in its litemenu.ps, but sets neither
	    here; it sets 1 (4 to 7) itself.  */
	memset(g->auxmap[1 << 2], 0x80, 4 * 3);
	memset(g->auxmap[3 << 2], 0xff, 4 * 3);
	return g;
}


/*****************************************************************************/
/*  Pixels  */


static void gt_setauxmode(struct sgi_gt *g, struct gt_cx *c);
static void gt_clear(struct sgi_gt *g, struct gt_cx *c, int x0, int y0,
	int x1, int y1);
static void gt_clearrect(struct sgi_gt *g, struct gt_cx *c, int x0, int y0,
	int x1, int y1);

static void gt_dirty(struct sgi_gt *g, int x0, int y0, int x1, int y1)
{
	if (x0 < g->dx0) g->dx0 = x0;
	if (y0 < g->dy0) g->dy0 = y0;
	if (x1 > g->dx1) g->dx1 = x1;
	if (y1 > g->dy1) g->dy1 = y1;
}

/*  A primitive's z plane, for z / w = a x + b y + d: in the units of the
    z buffer.  Its vertices' z / w are from lo to hi.  (The plane of a thin
    polygon or a short line can be so steep that it is far outside them at
    a pixel's centre.)  */
static void gt_zplane(struct gt_cx *c, double a, double b, double d,
	double lo, double hi)
{
	double z0 = c->vz[0] * lo + c->vz[1], z1 = c->vz[0] * hi + c->vz[1];

	c->zmin = z0 < z1? z0 : z1;
	c->zmax = z0 < z1? z1 : z0;
	c->za = c->vz[0] * a;
	c->zb = c->vz[0] * b;
	c->zc = c->vz[0] * d + c->vz[1];
	c->zon = 1;
}

/*
 *  The z test: z of the new pixel, and the z buffer's.  With zbuffer()
 *  on (GM command 7), register 5's low bits are zfunction()'s: 0 never,
 *  1 <, 2 =, 3 <=, 4 >, 5 !=, 6 >=, 7 always.
 */
static int gt_ztest(struct gt_cx *c, uint32_t z, uint32_t zb)
{
	if (!(c->reg_7 & 0x20000))
		return z <= zb;
	switch (c->reg_5 & 7) {
	case 0: return 0;
	case 1: return z < zb;
	case 2: return z == zb;
	case 4: return z > zb;
	case 5: return z != zb;
	case 6: return z >= zb;
	case 7: return 1;
	default: return z <= zb;
	}
}

/*  A horizontal span, GL coordinates (y from the bottom), x1 included.  */
/*  blendfunction(): register 5 bit 0x8000 turns it on; the source's factor
    is in bits 3-5 and the destination's in bits 6-8: 0 zero, 1 the source's
    alpha, 2 the destination's, 3 the other one's colour, and 4 more for
    one minus that.  (Other raster boards have logicop() at that bit;
    libgl's does nothing for the GT's.)  */
#define	GT_BLEND_ON	0x8000

static inline unsigned gt_factor(unsigned f, unsigned sa, unsigned other)
{
	unsigned v = 0;

	switch (f & 3) {
	case 1: v = sa; break;
	case 2: v = 255; break;		/*  no alpha planes  */
	case 3: v = other; break;
	}
	return f & 4? 255 - v : v;
}

/*  The bank a blend and rectcopy() read is the one register 0xa's bits
    0x300 say: libgl keeps them at the bank drawn to.  0x200 is the z
    buffer, as colours.  */
static void gt_blend_dst(struct sgi_gt *g, struct gt_cx *c, int x, int fy,
	uint8_t *d)
{
	if (GT_READSRC(c) == GT_READZ) {
		uint32_t z = g->zbuf[fy][x];
		d[0] = z; d[1] = z >> 8; d[2] = z >> 16;
	} else
		memcpy(d, GT_READSRC(c) == GT_READB? g->imgb[fy][x] :
		    g->img[fy][x], 3);
}

/*  Blends s (r, g, b, alpha) into the pixel x, row fy: the result, still
    to be written, is left in s.  */
static void gt_blend(struct sgi_gt *g, struct gt_cx *c, int x, int fy,
	uint8_t *s)
{
	uint8_t d[3];
	int i;

	gt_blend_dst(g, c, x, fy, d);
	for (i = 0; i < 3; i++) {
		unsigned v = s[i] * gt_factor(c->reg_5 >> 3, s[3], d[i]) +
		    d[i] * gt_factor(c->reg_5 >> 6, s[3], s[i]);
		v = (v + 127) / 255;
		s[i] = v > 255? 255 : v;
	}
}

/*  Every write to cia or cib: v (an index or GT_NOCI) into *ip, a pixel
    of row fy (from the top), keeping the indices' counts and rows.  */
static inline void gt_ci_set(struct sgi_gt *g, uint16_t *ip, unsigned v,
	int fy)
{
	if (*ip == v)
		return;
	if (*ip != GT_NOCI)
		g->ci_count[*ip]--;
	if (v != GT_NOCI) {
		if (g->ci_count[v]++ == 0)
			g->ci_y0[v] = g->ci_y1[v] = fy;
		else if (fy < g->ci_y0[v])
			g->ci_y0[v] = fy;
		else if (fy > g->ci_y1[v])
			g->ci_y1[v] = fy;
	}
	*ip = v;
}

/*  A colour-index pixel of one bank, row fy: its index at *ip, colour
    at p.  */
static inline void gt_ci_put(struct sgi_gt *g, struct gt_cx *c, uint16_t *ip,
	unsigned char *p, unsigned ix, int fy)
{
	unsigned old = *ip == GT_NOCI? 0 : *ip;
	unsigned v = ((old & ~c->wmask) | (ix & c->wmask)) & (GT_CMAPSIZE - 1);

	gt_ci_set(g, ip, v, fy);
	memcpy(p, g->cmap[v], 3);
}

/*  zdraw(): the z buffer is a third bank of colour planes (register 0xa
    bit 4).  v is 0xBBGGRR or, in colour map mode, an index with 0 above its
    12 bits (color(2) writes 2s, says the guide), or a pixel's bits as they
    are.  The current writemask applies, not zwritemask().  */
static inline void gt_zput(struct sgi_gt *g, struct gt_cx *c, int x, int fy,
	uint32_t v)
{
	uint32_t m = c->cimode? c->wmask | ~(GT_CMAPSIZE - 1) :
	    c->mask[0] | c->mask[1] << 8 | (uint32_t) c->mask[2] << 16;
	uint32_t *z = &g->zbuf[fy][x];

	*z = ((*z & ~m) | (v & m)) & GT_ZMAX;
}

/*  An 8-bit coverage in the 4 bits of a colour index.  */
#define	GT_COV4(cov)	(((cov) * 15 + 127) / 255)

/*  The primitive's colour i (3: the index, or alpha) at a pixel.  A pixel
    can be a little outside the vertices (a line's end is moved to a pixel,
    and see gt_fill()): its colour is kept between theirs, or an index could
    leave the program's ramp, or wrap at 4096.  (Also for a NaN.)  */
static int gt_shade(struct gt_cx *c, int i, int x, int y, int mul)
{
	float v = c->cv != NULL? c->cv[x][0][i] + c->cv[x][1][i] * y :
	    c->sa[i] * x + c->sb[i] * y + c->sc[i];

	v = !(v > c->smin[i])? c->smin[i] : v > c->smax[i]? c->smax[i] : v;
	return (int) (v * mul + 0.5);
}

/*  The z test of a pixel, row fy, and the write to the z buffer if it
    passes.  */
static int gt_zpass(struct sgi_gt *g, struct gt_cx *c, int x, int y, int fy)
{
	double zd;
	uint32_t z;

	if (!(c->zsrc_depth || (c->reg_7 & 0x20000)) || !c->zon)
		return 1;
	zd = c->cv != NULL? c->cv[x][0][4] + c->cv[x][1][4] * y :
	    c->za * x + c->zb * y + c->zc;
	if (zd < c->zmin) zd = c->zmin;
	if (zd > c->zmax) zd = c->zmax;
	z = !(zd > 0.0)? 0 : zd >= GT_ZMAX? GT_ZMAX : (uint32_t) zd;
	if (!gt_ztest(c, z, g->zbuf[fy][x]))
		return 0;
	/*  0x40 is zwritemask()'s bit.  */
	if ((c->reg_7 & 0x20000) && (c->reg_a & 0x40))
		g->zbuf[fy][x] = z;
	return 1;
}

/*
 *  zsource(ZSRC_COLOR) with zbuffer(TRUE): GM variable 0xfa2 is 1, and
 *  register 0xa's bits 0xc00 say what the new pixel is compared with, bank
 *  A (0) or B (0x400), not z (0x800).  BUGS in linesmooth(3G): on the GT
 *  only for smooth lines in colour map mode without subpixel().  The z
 *  buffer is not changed.
 */
static int gt_zcolor(struct gt_cx *c)
{
	return c->cimode && c->aaline_ci && (c->reg_7 & 0x20000) &&
	    !c->zsrc_depth && !(c->reg_a & 0x800);
}

/*  setpattern(): is the pixel drawn?  pat has 32 columns, whose bottom pixel
    is bit 0; they start at the lower left corner of the screen.  Patterns are
    for polygons, not for points, lines, characters or pixels (defpattern(3G)),
    and for clear() (clear(3G)).  */
#define	GT_PATTERN(c,x,y) (!(c)->pat_on || !(c)->filling || \
	(((c)->pat[(x) & 31] >> ((y) & 31)) & 1))

static void gt_span(struct sgi_gt *g, struct gt_cx *c, int x0, int x1, int y)
{
	unsigned char *p, *q, col[4];
	uint16_t *ia, *ib;
	int x, fy, i;

	if (y < c->my0 || y > c->my1 || c->pick)
		return;
	if (x0 < c->mx0) x0 = c->mx0;
	if (x1 > c->mx1) x1 = c->mx1;
	if (x0 > x1)
		return;

	fy = GT_YSIZE - 1 - y;

	/*  5.3's X server draws window IDs with register 5's bit 0x200 only,
	    and register 0 for the planes.  */
	if (g->rel53 && GT_WIDS(c)) {
		for (x = x0; x <= x1; x++)
			if (GT_PATTERN(c, x, y))
				g->wid[fy][x] = (g->wid[fy][x] & ~c->wmask) |
				    (c->ci & c->wmask);
		gt_dirty(g, x0, fy, x1, fy);
		return;
	}

	/*  The aux planes: popup menus, overlay and underlay.  */
	if (GT_AUX(c)) {
		unsigned wm = (c->wmask << c->auxsh) & 0xf;
		for (x = x0; x <= x1; x++) {
			unsigned old = g->ovl[fy][x], ix;
			if ((c->reg_f & 0x10) && c->wid >= 0 &&
			    g->wid[fy][x] != c->wid)
				continue;
			/*  (Tested with the normal z buffer: BUG in
			    zbuffer(3G).)  */
			if (!GT_PATTERN(c, x, y) || !gt_zpass(g, c, x, y, fy))
				continue;
			/*  Lighting and most ways of drawing are common to all
			    framebuffers, says drawmode(3G), and names only
			    the Personal Iris as one that doesn't shade here.
			    So the low bits of the lit or shaded index count.
			    (Inferred: that the GE has multiplied the corners'
			    ones by 4 for the popup planes; and an RGB colour
			    from the lights has no index.)  */
			ix = c->ci << c->auxsh;
			if (c->sh_on && c->cimode)
				ix = gt_shade(c, 3, x, y, 1 << c->auxsh);
			g->ovl[fy][x] = (old & ~wm) | (ix & wm);
		}
		gt_dirty(g, x0, fy, x1, fy);
		return;
	}

	/*  Not to the colour planes: the window ID planes, or nothing.  */
	if ((c->reg_a & 0xf) == 0) {
		if (GT_WIDS(c))
			for (x = x0; x <= x1; x++)
				g->wid[fy][x] = c->ci;
		return;
	}

	p = g->img[fy][x0];
	q = g->imgb[fy][x0];
	ia = &g->cia[fy][x0];
	ib = &g->cib[fy][x0];
	for (x = x0; x <= x1; x++, p += 3, q += 3, ia++, ib++) {
		if (c->wid >= 0 && g->wid[fy][x] != c->wid)
			continue;
		if (!GT_PATTERN(c, x, y))
			continue;
		if (g->once) {
			if (g->onceid[fy][x] == g->once)
				continue;
			g->onceid[fy][x] = g->once;
		}
		if (!c->zcol && !gt_zpass(g, c, x, y, fy))
			continue;
		if (c->cimode) {
			/*  A colour index: the writemask works on the
			    index, which the colour map shows.  */
			unsigned ix = c->ci;
			if (c->sh_on) {
				int v = gt_shade(c, 3, x, y, 1);
				ix = v < 0? 0 : v;
			}
			/*  A smooth line's or point's coverage replaces
			    the index's low 4 bits.  */
			if (c->cov > 0)
				ix = (ix & ~15) | GT_COV4(c->cov);
			/*  All 24 planes are compared: an RGB colour in
			    the way counts with all its bits.  */
			if (c->zcol) {
				uint16_t old = c->reg_a & 0x400? *ib : *ia;
				uint8_t *e = c->reg_a & 0x400? q : p;
				if (!gt_ztest(c, ix & (GT_CMAPSIZE - 1),
				    old != GT_NOCI? old : e[0] | e[1] << 8 |
				    (uint32_t) e[2] << 16))
					continue;
			}
			if (c->reg_a & 1)
				gt_ci_put(g, c, ia, p, ix, fy);
			if (c->reg_a & 2)
				gt_ci_put(g, c, ib, q, ix, fy);
			if (c->reg_a & 4)
				gt_zput(g, c, x, fy, ix & (GT_CMAPSIZE - 1));
			continue;
		}
		if (c->reg_a & 1) gt_ci_set(g, ia, GT_NOCI, fy);
		if (c->reg_a & 2) gt_ci_set(g, ib, GT_NOCI, fy);
		memcpy(col, c->cur, 3);
		col[3] = c->alpha;
		if (c->sh_on)
			for (i = 0; i < 4; i++) {
				int v = gt_shade(c, i, x, y, 1);
				col[i] = v < 0? 0 : v > 255? 255 : v;
			}
		if (c->cov > 0)		/*  it scales alpha  */
			col[3] = (col[3] * c->cov + 127) / 255;
		if (c->reg_5 & GT_BLEND_ON)
			gt_blend(g, c, x, fy, col);
		for (i = 0; i < 3; i++) {
			if (c->reg_a & 1)
				p[i] = (p[i] & ~c->mask[i]) |
				    (c->mask[i] & col[i]);
			if (c->reg_a & 2)
				q[i] = (q[i] & ~c->mask[i]) |
				    (c->mask[i] & col[i]);
		}
		if (c->reg_a & 4)
			gt_zput(g, c, x, fy, col[0] | col[1] << 8 |
			    (uint32_t) col[2] << 16);
	}
	gt_dirty(g, x0, fy, x1, fy);
}

/*
 *  The pixel centre nearest to a screen coordinate, where the GT moves
 *  vertices: subpixel(3G), and see gt_fill().  Halfway goes up (inferred).
 *  The coordinates are floats, so what is meant to be halfway is often a
 *  little less: that counts as halfway, or a polygon with corners between
 *  the pixels would be a pixel larger or smaller by chance.
 */
static int gt_snap(double v)
{
	v = floor(v + 0.5 + 1.0 / 2048);
	/*  (Also for a NaN.)  */
	return !(v > -1e6)? -1000000 : v > 1e6? 1000000 : (int) v;
}

/*
 *  A line w pixels wide.  SGI's Graphics Library Programming Guide (vol. I,
 *  2.1.3) measures the width along x or y, whichever the line's ends differ
 *  less in: each pixel of the one-pixel line becomes w pixels in that
 *  direction.  The rest is inferred: the w pixels run from w / 2 below (or
 *  left of) the line's pixel (libgl sends w / 2 in GM variable 0xf96), so
 *  an even width has its extra pixel below or left; the ends are square,
 *  with no caps, and lines meet without joins; the line style counts the
 *  steps along the line, and a step's w pixels are drawn or not together.
 *  A line as long in x as in y is widened in y.
 */
static void gt_line(struct sgi_gt *g, struct gt_cx *c, float fx0, float fy0,
	float fx1, float fy1, int w)
{
	int x0 = gt_snap(fx0), y0 = gt_snap(fy0);
	int x1 = gt_snap(fx1), y1 = gt_snap(fy1);
	int dx = abs(x1 - x0), dy = -abs(y1 - y0);
	int sx = x0 < x1? 1 : -1, sy = y0 < y1? 1 : -1, err = dx + dy, n = 0, e2;
	int xmajor = dx >= -dy, k;

	for (;;) {
		/*  The line style: bit 15 first, lsrep pixels a bit.  */
		if (c->ls & (0x8000 >> ((n / c->lsrep) & 15))) {
			if (w <= 1)
				gt_span(g, c, x0, x0, y0);
			else if (xmajor)
				for (k = 0; k < w; k++)
					gt_span(g, c, x0, x0, y0 - w / 2 + k);
			else
				gt_span(g, c, x0 - w / 2, x0 - w / 2 + w - 1,
				    y0);
		}
		if ((x0 == x1 && y0 == y1) || ++n > 4 * (GT_XSIZE + GT_YSIZE))
			break;
		e2 = 2 * err;		/*  both tests on the same error  */
		if (e2 >= dy) { err += dy; x0 += sx; }
		if (e2 <= dx) { err += dx; y0 += sy; }
	}
}

/*
 *  Smooth (antialiased) lines and points.  What libgl sends:
 *
 *	attribute 11	a smooth line
 *	attribute 16	and its ends are not moved to pixel centres (subpixel())
 *	variable 0xfa3	0: a smooth line in colour map mode without subpixel()
 *			(attribute 11 is off then)
 *	attribute 12	a smooth point: only with subpixel()
 *
 *  linesmooth(3G) and pntsmooth(3G) (April 1990) say what the GT's hardware
 *  does with a pixel's coverage: in colour map mode it replaces the index's
 *  low 4 bits, in RGB mode an 8-bit value scales alpha, which
 *  blendfunction() then uses.  The coverage is of a rectangle one pixel
 *  wide around the line, or of a circle one pixel across around the point
 *  (Programming Guide, vol. II, chapter 15).  The GT has neither "smoother"
 *  lines (whose width does not depend on their slope) nor "end-corrected"
 *  ones (cut at their exact ends), so: the width is measured along the
 *  minor axis, and the line has whole steps along the major one, from the
 *  pixel nearest to one end up to, not including, the one nearest to the
 *  right (or top) end; smooth lines are half open, says subpixel(3G).  In
 *  each step the two pixels nearest to the line share the coverage.  The
 *  hardware's own precision, and its rounding, are not known.
 */
static void gt_cover(struct sgi_gt *g, struct gt_cx *c, int x, int y,
	double cov)
{
	/*  Not covered: neither the colour nor z is written.  */
	c->cov = (int) (cov * 255.0 + 0.5);
	if (c->cimode? GT_COV4(c->cov) > 0 : c->cov > 0)
		gt_span(g, c, x, x, y);
	c->cov = 0;
}

static void gt_aaline(struct sgi_gt *g, struct gt_cx *c, double ax, double ay,
	double bx, double by)
{
	int xmajor, i, i1, lo, hi;
	double t, slope;

	if (!c->aaline || !c->subpix) {
		ax = gt_snap(ax); ay = gt_snap(ay);
		bx = gt_snap(bx); by = gt_snap(by);
	}
	/*  Let x be the major axis, from left to right.  */
	xmajor = fabs(bx - ax) >= fabs(by - ay);
	if (!xmajor) {
		t = ax; ax = ay; ay = t;
		t = bx; bx = by; by = t;
	}
	if (ax > bx) {
		t = ax; ax = bx; bx = t;
		t = ay; ay = by; by = t;
	}
	lo = xmajor? c->mx0 : c->my0;
	hi = xmajor? c->mx1 : c->my1;
	/*  (Also false for a NaN, and before the casts.)  */
	if (!(bx > ax) || !(bx >= lo) || !(ax <= hi + 1))
		return;
	slope = (by - ay) / (bx - ax);
	c->zcol = gt_zcolor(c);
	i = ax < lo? lo : (int) floor(ax + 0.5);
	i1 = bx > hi + 1? hi + 1 : (int) floor(bx + 0.5);
	for (; i < i1; i++) {
		double m = ay + (i - ax) * slope, f = floor(m);
		int j = (int) f;
		if (xmajor) {
			gt_cover(g, c, i, j, 1.0 - (m - f));
			gt_cover(g, c, i, j + 1, m - f);
		} else {
			gt_cover(g, c, j, i, 1.0 - (m - f));
			gt_cover(g, c, j + 1, i, m - f);
		}
	}
	c->zcol = 0;
}

/*  The area of a circle one pixel across, centred on 0, 0, where x <= u
    and y <= v (both within -0.5 to 0.5).  */
static double gt_circle(double u, double v)
{
	double a = 0.0, w = (u + 0.5) / 64;
	int i;

	for (i = 0; i < 64; i++) {
		double x = -0.5 + (i + 0.5) * w, h = sqrt(0.25 - x * x);
		a += v >= h? 2 * h : v <= -h? 0.0 : v + h;
	}
	return a * w;
}

/*  A smooth point: up to 2 x 2 pixels.  */
static void gt_aapoint(struct sgi_gt *g, struct gt_cx *c, double x, double y)
{
	double fx = floor(x), fy = floor(y);
	double u = fx + 0.5 - x, v = fy + 0.5 - y;
	double l = gt_circle(u, 0.5), b = gt_circle(0.5, v);
	double lb = gt_circle(u, v);
	int i, j;

	/*  (Points are clipped in z only; also false for a NaN.)  */
	if (!(fabs(x) < 2 * GT_XSIZE && fabs(y) < 2 * GT_YSIZE))
		return;
	i = (int) fx; j = (int) fy;
	gt_cover(g, c, i, j, lb);
	gt_cover(g, c, i + 1, j, b - lb);
	gt_cover(g, c, i, j + 1, l - lb);
	gt_cover(g, c, i + 1, j + 1, gt_circle(0.5, 0.5) - l - b + lb);
}

/*  A line that a program draws.  A smooth one is one pixel wide and
    solid: linesmooth(3G) asks for that.  (Only in the colour planes.)  */
static void gt_glline(struct sgi_gt *g, struct gt_cx *c, float ax, float ay,
	float bx, float by)
{
	if ((c->aaline || c->aaline_ci) && !GT_AUX(c) && !GT_WIDS(c))
		gt_aaline(g, c, ax, ay, bx, by);
	else
		gt_line(g, c, ax, ay, bx, by, c->lw);
}

/*  Fits v = a x + b y + c over the polygon's screen vertices (Newell's
    normal).  0 if the polygon has no area.  */
static int gt_planefit(struct gt_cx *c, const float *v, int stride,
	float *pa, float *pb, float *pc)
{
	float nx = 0, ny = 0, nz = 0;
	int i, j, n = c->npoly;

	for (i = 0, j = n - 1; i < n; j = i++) {
		float vi = v[i * stride], vj = v[j * stride];
		nx += (c->py[j] - c->py[i]) * (vj + vi);
		ny += (vj - vi) * (c->px[j] + c->px[i]);
		nz += (c->px[j] - c->px[i]) * (c->py[j] + c->py[i]);
	}
	if (nz < 1e-6 && nz > -1e-6)
		return 0;
	*pa = -nx / nz; *pb = -ny / nz;
	*pc = v[0] - *pa * c->px[0] - *pb * c->py[0];
	return 1;
}

/*  The polygon's z plane.  (More exactly than gt_planefit(): the z buffer
    has 23 bits.)  */
static void gt_polyz(struct gt_cx *c)
{
	double nx = 0, ny = 0, nz = 0, a = 0, b = 0;
	double lo = c->pz[0], hi = c->pz[0];
	int i, j, n = c->npoly;

	for (i = 0, j = n - 1; i < n; j = i++) {
		double xi = (double) c->px[i] - c->px[0];
		double xj = (double) c->px[j] - c->px[0];
		double yi = (double) c->py[i] - c->py[0];
		double yj = (double) c->py[j] - c->py[0];
		double zi = (double) c->pz[i] - c->pz[0];
		double zj = (double) c->pz[j] - c->pz[0];
		nx += (yj - yi) * (zj + zi);
		ny += (zj - zi) * (xj + xi);
		nz += (xj - xi) * (yj + yi);
		if (c->pz[i] < lo) lo = c->pz[i];
		if (c->pz[i] > hi) hi = c->pz[i];
	}
	/*  (No area: a rectangle one pixel wide, for instance.)  */
	if (nz >= 1e-6 || nz <= -1e-6) {
		a = -nx / nz;
		b = -ny / nz;
	}
	gt_zplane(c, a, b, c->pz[0] - a * c->px[0] - b * c->py[0], lo, hi);
}

/*  How far v (x, y, z, w) is inside plane p of the view volume.  */
static float gt_volume(int p, const float *v)
{
	return p & 1? v[3] - v[p >> 1] : v[3] + v[p >> 1];
}

/*
 *  While picking: a point, line or polygon (n vertices: 1, 2 or more; or
 *  a closed line) is a hit if some of it is inside the view volume, which
 *  pick() makes the region around the cursor by a matrix of its own.
 *  That is so if one of its edges is, or if what the volume cuts out of
 *  a polygon has an area.  (The GT's polygon processor reports whatever
 *  the geometry engines' clipping leaves.)
 */
static void gt_pick(struct gt_cx *c, const float (*v)[4], int n, int closed)
{
	float a[GT_MAXPOLY][4], b[GT_MAXPOLY][4], nrm[3] = { 0, 0, 0 };
	float (*in)[4] = a, (*out)[4] = b, (*t)[4];
	int i, j, k, p, m;

	if (c->hit || n < 1 || n > GT_MAXPOLY)
		return;
	/*  NaN would pass every test below; nothing is drawn of it.  */
	for (i = 0; i < n; i++)
		for (k = 0; k < 4; k++)
			if (!isfinite(v[i][k]))
				return;
	for (i = 0; i < (n > 2? n : 1); i++) {
		float t0 = 0, t1 = 1;
		j = (i + 1) % n;
		for (p = 0; p < 6; p++) {
			float da = gt_volume(p, v[i]), db = gt_volume(p, v[j]);
			if (da < 0 && db < 0)
				break;
			if (da < 0 && da / (da - db) > t0)
				t0 = da / (da - db);
			if (db < 0 && da / (da - db) < t1)
				t1 = da / (da - db);
		}
		if (p == 6 && t0 <= t1) {
			c->hit = 1;
			return;
		}
	}
	if (n < 3 || closed)
		return;

	memcpy(a, v, n * sizeof(a[0]));
	for (p = 0; p < 6 && n > 0; p++) {
		for (m = i = 0; i < n; i++) {
			float di, dj;
			j = (i + 1) % n;
			di = gt_volume(p, in[i]);
			dj = gt_volume(p, in[j]);
			if (di >= 0 && m < GT_MAXPOLY)
				memcpy(out[m++], in[i], sizeof(in[i]));
			if ((di >= 0) != (dj >= 0) && m < GT_MAXPOLY) {
				for (k = 0; k < 4; k++)
					out[m][k] = in[i][k] + di / (di - dj) *
					    (in[j][k] - in[i][k]);
				m ++;
			}
		}
		t = in; in = out; out = t;
		n = m;
	}
	for (i = 0; i < n; i++)
		for (k = 0; k < 3; k++)
			in[i][k] /= in[i][3] > 0? in[i][3] : 1;
	for (i = 0; i < n; i++)
		for (j = (i + 1) % n, k = 0; k < 3; k++)
			nrm[k] += in[i][(k + 1) % 3] * in[j][(k + 2) % 3] -
			    in[i][(k + 2) % 3] * in[j][(k + 1) % 3];
	if (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2] > 1e-8)
		c->hit = 1;
}

/*  The same for the polygon or closed line in hx, hy, hz, hw.  */
static void gt_pick_poly(struct gt_cx *c, int closed)
{
	float v[GT_MAXPOLY][4];
	int i;

	for (i = 0; i < c->nh; i++) {
		v[i][0] = c->hx[i]; v[i][1] = c->hy[i];
		v[i][2] = c->hz[i]; v[i][3] = c->hw[i];
	}
	gt_pick(c, (const float (*)[4]) v, c->nh, closed);
}

static void gt_feed_poly(struct gt_cx *c);

static void gt_onecol(struct gt_cx *c, const float *col);
static void gt_colrange(struct gt_cx *c, const float (*col)[4], int n);
static void gt_flat(struct gt_cx *c, float z, float w, const float *col);
static void gt_shade_line(struct gt_cx *c, float ax, float ay, const float *ca,
	float bx, float by, const float *cb);
static void gt_linez(struct gt_cx *c, float ax, float ay, float az,
	float bx, float by, float bz);

/*
 *  Where row y crosses the edge from corner i to corner j (pixel centres):
 *  *x gets the first pixel right of it.  Or with col, where column y
 *  crosses it, and the first pixel above.  0 if it does not.
 *
 *  A pixel whose centre is exactly on an edge belongs to the polygon that
 *  has the point just above and right of the centre, as far above as right:
 *  so an edge steeper than 45 degrees gives its pixels to the polygon on its
 *  right, any other one to the polygon above it.  (On a slope of exactly 1:
 *  above, inferred.)
 */
static int gt_cross(struct gt_cx *c, int i, int j, int y, int *x, int col)
{
	const float *px = col? c->py : c->px, *py = col? c->px : c->py;
	int64_t x0, y0, dx, dy, num, q;

	if (py[i] > py[j]) {
		int t = i; i = j; j = t;
	}
	if (y < py[i] || y >= py[j])
		return 0;
	x0 = px[i]; y0 = py[i];
	dx = (int64_t) px[j] - x0; dy = (int64_t) py[j] - y0;
	num = (y - y0) * dx;
	q = num / dy;
	if (num % dy != 0)
		q += num > 0;		/*  (rounded up)  */
	else
		q += col? dx > dy : dx >= dy;
	*x = x0 + q;
	return 1;
}

/*
 *  The colours and z of a polygon with four corners or more that don't lie
 *  in one plane (lit ones, and those whose corners moved to pixel centres).
 *  The guide (1990, 4.3) interpolates along the edges first, then inside.
 *  Akeley and Jermoluk of SGI describe the GT ("High-Performance Polygon
 *  Rendering", SIGGRAPH 1988, 3.3): the polygon processor sorts the corners
 *  from left to right and makes trapezoids, the edge processor goes along
 *  their top and bottom edges, and the span processors fill the vertical
 *  spans between.  So: along the top and the bottom edge to a column, then
 *  between them.  Neighbours agree along an edge that they share.  (There
 *  the edges' y has 1/8 pixel; here all is exact.)
 *
 *  Fills in cv for the columns of the polygon on the screen, if draw is 0,
 *  and returns 0 if a column has more than two edges (a concave polygon).
 *  With draw it draws such a polygon, column by column.
 *
 *  The cost is the columns times the corners, for most 3D polygons with four
 *  corners or more.  Measured: about 1000 cycles each in flip, 7 to 9% of
 *  the time in gt_fill(), and 3% in flight.
 */
static int gt_columns(struct sgi_gt *g, struct gt_cx *c, int draw)
{
	struct { double y, v[5]; int first; } e[GT_MAXPOLY], t;
	int n = c->npoly, i, j, k, m, x, y, x0, x1;

	x0 = x1 = c->px[0];
	for (i = 1; i < n; i++) {
		if (c->px[i] < x0) x0 = c->px[i];
		if (c->px[i] > x1) x1 = c->px[i];
	}
	if (x0 < c->mx0) x0 = c->mx0;
	if (x1 > c->mx1 + 1) x1 = c->mx1 + 1;
	for (x = x0; x < x1; x++) {
		for (k = i = 0; i < n; i++) {
			double f, za, zb;
			j = i + 1 < n? i + 1 : 0;
			if (!gt_cross(c, i, j, x, &e[k].first, 1))
				continue;
			f = (x - c->px[i]) / ((double) c->px[j] - c->px[i]);
			e[k].y = c->py[i] + f * ((double) c->py[j] - c->py[i]);
			for (m = 0; m < 4; m++)
				e[k].v[m] = c->pcol[i][m] + f *
				    ((double) c->pcol[j][m] - c->pcol[i][m]);
			za = c->vz[0] * (double) c->pz[i] + c->vz[1];
			zb = c->vz[0] * (double) c->pz[j] + c->vz[1];
			e[k++].v[4] = za + f * (zb - za);
		}
		if (k > 2 && !draw)
			return 0;
		/*  sort  */
		for (i = 1; i < k; i++)
			for (j = i; j > 0 && (e[j - 1].first > e[j].first ||
			    (e[j - 1].first == e[j].first &&
			    e[j - 1].y > e[j].y)); j--) {
				t = e[j]; e[j] = e[j - 1]; e[j - 1] = t;
			}
		for (i = 0; i + 1 < k; i += 2) {
			double dy = e[i + 1].y - e[i].y;
			for (m = 0; m < 5; m++) {
				double s = dy > 0.0? (e[i + 1].v[m] -
				    e[i].v[m]) / dy : 0.0;
				g->cv[x][0][m] = e[i].v[m] - s * e[i].y;
				g->cv[x][1][m] = s;
			}
			if (!draw)
				continue;
			y = e[i].first < c->my0? c->my0 : e[i].first;
			for (; y < e[i + 1].first && y <= c->my1; y++)
				gt_span(g, c, x, x, y);
		}
	}
	return 1;
}

/*  Do the corners' z and (if shaded) colours lie in the planes that
    gt_polyz() and gt_planefit() found?  */
static int gt_planar(struct gt_cx *c)
{
	int i, k;

	for (i = 0; i < c->npoly && c->npoly > 3; i++) {
		double x = c->px[i], y = c->py[i];
		if (fabs(c->za * x + c->zb * y + c->zc - (c->vz[0] *
		    (double) c->pz[i] + c->vz[1])) > 0.5)
			return 0;
		for (k = 0; k < 4 && c->sh_on; k++)
			if (fabs(c->sa[k] * x + c->sb[k] * y + c->sc[k] -
			    c->pcol[i][k]) > 1.0 / 64)
				return 0;
	}
	return 1;
}

/*  Which way the polygon's corners run on the screen, in whole pixels: > 0
    counterclockwise, < 0 clockwise, 0 all in one line (it is drawn).  By
    _backface() in gm.u (0x9805f332; _findThree() at 0x9805f014): the turn at
    the top corner, which is never a concave polygon's inner one, from the
    nearest corner before it that isn't in one line with it and the next one.
    (Inferred: that the polygon processor does likewise with the polygons that
    it doesn't leave to the GM.)  */
static int64_t gt_turn(struct gt_cx *c)
{
	int n = c->npoly, i, t = 0, x, y, nx = 0, ny = 0, px, py;
	int64_t a;

	for (i = 1; i < n; i++)
		if (gt_snap(c->py[i]) > gt_snap(c->py[t]))
			t = i;
	x = gt_snap(c->px[t]);
	y = gt_snap(c->py[t]);
	for (i = 1; i < n && nx == 0 && ny == 0; i++) {
		nx = gt_snap(c->px[(t + i) % n]) - x;
		ny = gt_snap(c->py[(t + i) % n]) - y;
	}
	for (i = 1; i < n; i++) {
		px = x - gt_snap(c->px[(t + n - i) % n]);
		py = y - gt_snap(c->py[(t + n - i) % n]);
		a = (int64_t) px * ny - (int64_t) nx * py;
		if (a != 0)
			return a;
	}
	return 0;
}

/*
 *  Fills the polygon (even-odd).  Which pixels: subpixel(3G) says that the
 *  GT and GTX have no subpixel positioned polygons, so the corners always
 *  move to the nearest pixel centres; then a pixel is drawn if its centre is
 *  inside.  For one that is exactly on an edge the Programming Guide (1990,
 *  2.2.1) only promises the left and bottom sides of an upright rectangle
 *  and not the right and top ones, and calls the rest hardware-dependent.
 *  The rule in gt_cross() is inferred: it gives all the pixels of the
 *  guide's figures 2-8 to 2-10, and each pixel to exactly one of the
 *  polygons that share an edge or a corner.
 *
 *  outline: also a line around it.  The guide (2.4) says that the older
 *  subroutines (polf(), rectf(), circf(), arcf(), pclos() ...) draw one
 *  unless glcompat(GLC_OLDPOLYGON, 0) turns it off.  They end with token
 *  0x4c, endpolygon() with 0x1c.  Inferred: the line is one pixel wide and
 *  solid, whatever linewidth() and setlinestyle() say.
 *
 *  Shading: shademodel(3G) (April 1990) says that the GT follows the shade
 *  model for triangle meshes only, that independent polygons and lines drawn
 *  with v commands are always Gouraud shaded, and that lines drawn with
 *  move and draw are always flat (see gt_draw_to()).
 */
static void gt_fill(struct sgi_gt *g, struct gt_cx *c, int outline)
{
	int n = c->npoly, i, j, y, k, y0, y1, xs[GT_MAXPOLY], area = 1;
	int planar, bycol = 0;

	if (n < 3)
		return;

	/*  backface(): not if the corners run clockwise on the screen.  */
	if (c->cull) {
		int64_t a = gt_turn(c);
		if (c->rev)
			a = -a;
		if (c->cull_all || (c->cull_front? a > 0 : a < 0)) {
			c->zon = c->sh_on = 0;
			return;
		}
	}
	if (c->pick) {
		if (c->feedback)
			gt_feed_poly(c);
		else
			gt_pick_poly(c, 0);
		c->zon = c->sh_on = 0;
		return;
	}
	/*  A blend must not draw a pixel twice: the edges go over the
	    spans below.  */
	if (c->reg_5 & GT_BLEND_ON)
		g->once = g->lastonce = g->lastonce % 0xffffffff + 1;
	for (i = 0; i < n; i++) {
		c->px[i] = gt_snap(c->px[i]);
		c->py[i] = gt_snap(c->py[i]);
	}
	/*  The polygon's z plane, and with Gouraud shading its colours'.  */
	gt_polyz(c);
	c->sh_on = 0;
	if (c->gouraud || c->mode != V_TMESH) {
		c->sh_on = 1;
		for (i = 0; i < 4; i++)
			if (!gt_planefit(c, &c->pcol[0][i], 4, &c->sa[i],
			    &c->sb[i], &c->sc[i]))
				area = 0;
	}
	/*  (No area: maybe it crosses itself, and its parts cancel out.)  */
	planar = area && gt_planar(c);
	if (c->sh_on)
		gt_colrange(c, (const float (*)[4]) c->pcol, n);
	else
		gt_flat(c, c->hz[c->nh - 1], c->hw[c->nh - 1],
		    c->hcol[c->nh - 1]);
	c->filling = 1;
	if (!planar) {
		bycol = !gt_columns(g, c, 0);
		c->cv = g->cv;
		if (bycol)
			gt_columns(g, c, 1);
	}

	y0 = y1 = c->py[0];
	for (i = 1; i < n; i++) {
		if (c->py[i] < y0) y0 = c->py[i];
		if (c->py[i] > y1) y1 = c->py[i];
	}
	if (y0 < c->my0) y0 = c->my0;
	if (y1 > c->my1 + 1) y1 = c->my1 + 1;

	for (y = y0; y < y1 && !bycol; y++) {
		for (k = i = 0; i < n; i++)
			if (gt_cross(c, i, i + 1 < n? i + 1 : 0, y, &xs[k],
			    0))
				k ++;
		/*  sort  */
		for (i = 1; i < k; i++)
			for (j = i; j > 0 && xs[j - 1] > xs[j]; j--) {
				int t = xs[j]; xs[j] = xs[j - 1]; xs[j - 1] = t;
			}
		for (i = 0; i + 1 < k; i += 2)
			gt_span(g, c, xs[i], xs[i + 1] - 1, y);
	}

	c->cv = NULL;

	if (outline) {
		uint32_t ls = c->ls;
		c->ls = 0xffff;
		for (i = 0, j = n - 1; i < n; j = i++) {
			/*  Each edge's own colours and z, if they are not in
			    one plane.  (Nor has a rectangle one pixel wide,
			    for instance, which has no area.)  */
			if (!area || !planar) {
				gt_shade_line(c, c->px[j], c->py[j], c->pcol[j],
				    c->px[i], c->py[i], c->pcol[i]);
				gt_linez(c, c->px[j], c->py[j], c->pz[j],
				    c->px[i], c->py[i], c->pz[i]);
			}
			gt_line(g, c, c->px[j], c->py[j], c->px[i], c->py[i], 1);
		}
		c->ls = ls;
	}
	c->filling = 0;
	g->once = 0;
	c->zon = 0;
	c->sh_on = 0;
}


/*****************************************************************************/
/*  Tokens  */


#define	GT_WMIN		1e-5

/*  z / w as the z buffer gets it.  */
static uint32_t gt_screenz(struct gt_cx *c, double z)
{
	z = c->vz[0] * z + c->vz[1];
	return !(z > 0.0)? 0 : z >= GT_ZMAX? GT_ZMAX : (uint32_t) z;
}

/*
 *  depthcue(): a vertex's colour comes from its screen z, instead of from
 *  the current colour or the lights.  libgl makes a z range (the lower end
 *  first), slopes and offsets of what lshaderange() and lRGBrange() are
 *  given; both set the same ones, and lshaderange() sets the slopes and
 *  offsets of green and blue to 0.  It adds 0.25 to each offset, which
 *  makes sense if the result is then cut to an integer, as here.  z / w is
 *  that of a clipped vertex, which is what the guide (vol. II, 13.1.2) and
 *  the manual's "screen z" suggest: between the vertices the colour is
 *  interpolated.  Alpha stays the vertex's own.
 */
static void gt_cue(struct gt_cx *c, double z, float *col)
{
	int i, max = c->cimode? GT_CMAPSIZE - 1 : 255;

	z = gt_screenz(c, z);
	if (z < c->cuez[0]) z = c->cuez[0];
	if (z > c->cuez[1]) z = c->cuez[1];
	for (i = 0; i < (c->cimode? 1 : 3); i++) {
		double v = c->cuem[i] * z + c->cuea[i];
		/*  (0 for a NaN: lshaderange() with znear == zfar.)  */
		col[c->cimode? 3 : i] = !(v > 0.0)? 0 : v >= max? max : (int) v;
	}
}

/*  The range of the colours at a primitive's n vertices.  */
static void gt_colrange(struct gt_cx *c, const float (*col)[4], int n)
{
	int i, k;

	for (k = 0; k < 4; k++) {
		c->smin[k] = c->smax[k] = col[0][k];
		for (i = 1; i < n; i++) {
			if (col[i][k] < c->smin[k]) c->smin[k] = col[i][k];
			if (col[i][k] > c->smax[k]) c->smax[k] = col[i][k];
		}
	}
}

/*  A primitive of one colour that is not the current one.  */
static void gt_onecol(struct gt_cx *c, const float *col)
{
	int i;

	for (i = 0; i < 4; i++) {
		c->sa[i] = c->sb[i] = 0.0;
		c->sc[i] = c->smin[i] = c->smax[i] = col[i];
	}
	c->sh_on = 1;
}

/*  Colours stop at 255 in the last geometry engine, after the clipping
    (Akeley and Jermoluk, see gt_columns(), 3.2.2): a line from 1.5, say, that
    is clipped where it has 1.2 is as bright there as can be.  This is so for
    lit colours and for the program's (c(3G)).  Nothing is said to stop below 0
    (lmdef(3G), BUGS); here gt_light() and gt_color() do that.  */
static void gt_clampcol(struct gt_cx *c, float *col)
{
	int i;

	for (i = 0; i < (c->cimode? 3 : 4); i++)
		if (col[i] > 255.0)
			col[i] = 255.0;
}

/*  The colour of a flat primitive: that of its last vertex, col, clipped away
    or not, or its depth-cued one.  (What is not in front of the eye counts as
    near.)  */
static void gt_flat(struct gt_cx *c, float z, float w, const float *col)
{
	float v[4];

	memcpy(v, col, sizeof(v));
	gt_clampcol(c, v);
	if (c->cue)
		gt_cue(c, w >= GT_WMIN? z / w : -1.0, v);
	gt_onecol(c, v);
}

/*  Homogeneous x, y, w to the screen.  */
static void gt_project(struct gt_cx *c, float x, float y, float w,
	float *sx, float *sy)
{
	*sx = c->vp[1] + x / w * c->vp[0];
	*sy = c->vp[3] + y / w * c->vp[2];
}

/*  Between the near and far planes (-w <= z <= w; with a little room, for
    what lies in one of them), and w > 0.  */
#define	GT_ZROOM	1.000001f
#define	GT_INZ(z, w)	((w) >= GT_WMIN && fabsf(z) <= (w) * GT_ZROOM)

/*  The clip planes, as distances that are >= 0 inside: w > 0, and the six
    sides of the view volume.  (Not somewhere outside the viewport, with the
    screen mask doing the rest: the colours of what is cut off can be above 255,
    and then it matters where: see gt_clampcol().)  */
#define	GT_NPLANES	7
static float gt_plane(int p, const float *v)
{
	switch (p) {
	case 0: return v[3] * GT_ZROOM + v[2];
	case 1: return v[3] - GT_WMIN;
	case 2: return v[3] - v[0];
	case 3: return v[3] + v[0];
	case 4: return v[3] - v[1];
	case 5: return v[3] + v[1];
	default: return v[3] * GT_ZROOM - v[2];
	}
}

/*  Clips the polygon's vertices to the view volume and puts them on the
    screen, in px, py, pz and npoly.  */
static void gt_poly_project(struct gt_cx *c)
{
	float a[GT_MAXPOLY][8], b[GT_MAXPOLY][8];
	float (*in)[8] = a, (*out)[8] = b, (*t)[8];
	int i, j, k, p, n = c->nh, m;

	for (i = 0; i < n; i++) {
		a[i][0] = c->hx[i]; a[i][1] = c->hy[i];
		a[i][2] = c->hz[i]; a[i][3] = c->hw[i];
		memcpy(&a[i][4], c->hcol[i], sizeof(c->hcol[i]));
	}
	for (p = 0; p < GT_NPLANES && n > 0; p++) {
		m = 0;
		for (i = 0; i < n; i++) {
			float di, dj;
			j = (i + 1) % n;
			di = gt_plane(p, in[i]);
			dj = gt_plane(p, in[j]);
			if (di >= 0 && m < GT_MAXPOLY)
				memcpy(out[m++], in[i], sizeof(in[i]));
			if ((di >= 0) != (dj >= 0) && m < GT_MAXPOLY) {
				float f = di / (di - dj);
				for (k = 0; k < 8; k++)
					out[m][k] = in[i][k] + f * (in[j][k] - in[i][k]);
				m ++;
			}
		}
		t = in; in = out; out = t;
		n = m;
	}
	for (i = 0; i < n; i++) {
		gt_project(c, in[i][0], in[i][1], in[i][3], &c->px[i], &c->py[i]);
		c->pz[i] = in[i][2] / in[i][3];
		memcpy(c->pcol[i], &in[i][4], sizeof(c->pcol[i]));
		gt_clampcol(c, c->pcol[i]);
		if (c->cue)
			gt_cue(c, c->pz[i], c->pcol[i]);
	}
	c->npoly = n;
}

/*  Clips the line a-b (x, y, z, w) to the view volume; 0 if nothing is
    left.  */
static int gt_line_clip(float *a, float *b)
{
	float t0 = 0, t1 = 1, d[8];
	int p, k;

	for (p = 0; p < GT_NPLANES; p++) {
		float da = gt_plane(p, a), db = gt_plane(p, b);
		if (da < 0 && db < 0)
			return 0;
		if (da < 0) {
			float t = da / (da - db);
			if (t > t0) t0 = t;
		} else if (db < 0) {
			float t = da / (da - db);
			if (t < t1) t1 = t;
		}
	}
	if (t0 > t1)
		return 0;
	for (k = 0; k < 8; k++)
		d[k] = b[k] - a[k];
	for (k = 0; k < 8; k++) {
		b[k] = a[k] + t1 * d[k];
		a[k] = a[k] + t0 * d[k];
	}
	return 1;
}

/*
 *  feedback(): records in the GT's layout (Graphics Library Programming
 *  Guide, vol. II, 007-1702-020, 17.1): the type, the number of halfwords
 *  that follow (8 a vertex), and for each vertex x, y + 1024 (screen
 *  coordinates), z's high and low halfwords, r, g, b and alpha (0 to 255),
 *  or in colour map mode the index in r.  The GM forwards what the
 *  polygon processor makes (_feed_host() in gm.u); how it makes it is not
 *  documented, so what follows is inferred, the simplest choice: one
 *  record a point, a line segment, a polygon after clipping to the view
 *  volume, or a triangle of a mesh; nothing for what is clipped away; x
 *  and y rounded to the nearest pixel; z the value the z-buffer would get
 *  (lsetdepth()'s range, 0 to GT_ZMAX); the vertices in the order they
 *  came, a clipped polygon's from the first vertex kept, as the clipping
 *  below goes.
 */
#define	FB_POINT	1
#define	FB_LINE		2
#define	FB_POLYGON	3
#define	FB_CMOV		4
#define	FB_PASSTHROUGH	5

/*  The view volume's planes, and w > 0: >= 0 inside.  */
#define	GT_FBPLANES	7
static float gt_fbplane(int p, const float *v)
{
	return p < 6? gt_volume(p, v) : v[3] - GT_WMIN;
}

static void gt_fb_put(struct gt_cx *c, unsigned v)
{
	if (c->bbox) {
		if (c->nbox < 8 * GT_MAXBOX)
			c->box[c->nbox++] = v;
		return;
	}
	if (c->nhits < GT_MAXHITS)
		c->hits[c->nhits++] = v;
}

static int gt_fb_byte(float v)
{
	return !(v > 0.0f)? 0 : v >= 255.0f? 255 : (int) (v + 0.5f);
}

/*  A vertex (x, y, z, w, r, g, b, index; inside the view volume).  */
static void gt_fb_vertex(struct gt_cx *c, const float *v)
{
	float sx, sy, col[4];
	uint32_t z = gt_screenz(c, (double) v[2] / v[3]);

	memcpy(col, &v[4], sizeof(col));
	if (c->cue)
		gt_cue(c, (double) v[2] / v[3], col);
	gt_project(c, v[0], v[1], v[3], &sx, &sy);
	gt_fb_put(c, gt_snap(sx));
	gt_fb_put(c, gt_snap(sy) + 1024);
	gt_fb_put(c, z >> 16);
	gt_fb_put(c, z & 0xffff);
	if (c->cimode) {
		gt_fb_put(c, (int) floorf(col[3] + 0.5f) & (GT_CMAPSIZE - 1));
		gt_fb_put(c, 0); gt_fb_put(c, 0); gt_fb_put(c, 0);
	} else {
		gt_fb_put(c, gt_fb_byte(col[0]));
		gt_fb_put(c, gt_fb_byte(col[1]));
		gt_fb_put(c, gt_fb_byte(col[2]));
		gt_fb_put(c, gt_fb_byte(col[3]));
	}
}

/*  A point (n = 1, or cmov: FB_CMOV), a line segment (2) or a polygon:
    clipped, then a record of what is left, if anything.  */
static void gt_feed(struct gt_cx *c, int type, const float (*v)[8], int n)
{
	float a[GT_MAXPOLY + GT_FBPLANES][8], b[GT_MAXPOLY + GT_FBPLANES][8];
	float (*in)[8] = a, (*out)[8] = b, (*t)[8];
	int i, j, k, p, m;

	if (n < 1 || n > GT_MAXPOLY)
		return;
	for (i = 0; i < n; i++)
		for (k = 0; k < 8; k++)
			if (!isfinite(v[i][k]))
				return;
	memcpy(a, v, n * sizeof(a[0]));
	if (n == 1) {
		for (p = 0; p < GT_FBPLANES; p++)
			if (gt_fbplane(p, a[0]) < 0)
				return;
	} else if (n == 2) {
		float t0 = 0, t1 = 1, d[8];
		for (p = 0; p < GT_FBPLANES; p++) {
			float da = gt_fbplane(p, a[0]), db = gt_fbplane(p, a[1]);
			if (da < 0 && db < 0)
				return;
			/*  Touching a plane from outside (da = 0, db < 0) leaves
			    t0 = t1 below: no record, as for a polygon.  */
			if (da < 0 && da / (da - db) > t0)
				t0 = da / (da - db);
			if (db < 0 && da / (da - db) < t1)
				t1 = da / (da - db);
		}
		if (t0 >= t1)
			return;
		for (k = 0; k < 8; k++) {
			d[k] = a[1][k] - a[0][k];
			a[1][k] = a[0][k] + t1 * d[k];
			a[0][k] = a[0][k] + t0 * d[k];
		}
	} else {
		for (p = 0; p < GT_FBPLANES && n > 0; p++) {
			for (m = i = 0; i < n; i++) {
				float di, dj;
				j = (i + 1) % n;
				di = gt_fbplane(p, in[i]);
				dj = gt_fbplane(p, in[j]);
				/*  A vertex on the plane is kept, and is
				    not made again as a crossing: one is
				    made only for a strict change of side.
				    Each plane adds at most one vertex to
				    a convex polygon, so the arrays always
				    hold one; a concave one that grows
				    past them makes no record.  */
				if (di >= 0) {
					if (m >= GT_MAXPOLY + GT_FBPLANES)
						return;
					memcpy(out[m++], in[i], sizeof(in[i]));
				}
				if ((di > 0 && dj < 0) || (di < 0 && dj > 0)) {
					float f = di / (di - dj);
					if (m >= GT_MAXPOLY + GT_FBPLANES)
						return;
					for (k = 0; k < 8; k++)
						out[m][k] = in[i][k] + f *
						    (in[j][k] - in[i][k]);
					m ++;
				}
			}
			t = in; in = out; out = t;
			n = m;
		}
		if (n < 3)
			return;
	}
	if (!c->bbox) {
		gt_fb_put(c, type);
		gt_fb_put(c, 8 * n);
	}
	for (i = 0; i < n; i++)
		gt_fb_vertex(c, in[i]);
}

/*  The polygon (or mesh triangle) in hx, hy, hz, hw, hcol.  A mesh's
    triangles keep the way of the first, as they are drawn (see
    V_TMESH): the two older vertices swap for every other one.  */
static void gt_feed_poly(struct gt_cx *c)
{
	float v[GT_MAXPOLY][8];
	int i, j;

	for (i = 0; i < c->nh; i++) {
		j = c->rev && i < 2? 1 - i : i;
		v[i][0] = c->hx[j]; v[i][1] = c->hy[j];
		v[i][2] = c->hz[j]; v[i][3] = c->hw[j];
		memcpy(&v[i][4], c->hcol[j], sizeof(c->hcol[j]));
	}
	gt_feed(c, FB_POLYGON, (const float (*)[8]) v, c->nh);
}

/*
 *  bbox2(): is an object's box on the screen, and large enough?  libgl sends
 *
 *	GM variable 0xfa5 = 0, GM function 0x44
 *	the box as a polygon (tokens 0x19, four 0x14, 0x1c)
 *	GM variable 0xfa5 = 1, GM function 0x45
 *
 *  and waits in gl_feedback() for the answer in the context's readback buffer:
 *  a number of bytes, and what is left of the polygon after clipping, 16 bytes
 *  a corner, of which it looks at the first two halfwords, x and y.  In gm.u's
 *  passthru() function 0x44 sets the number to 0, and 0x45 says that the
 *  answer is there; what the polygon processor makes in between is copied to
 *  the buffer as it is, without a record's type and count.  (Which of its
 *  interrupts does that is inferred.)
 *
 *  Nothing left: libgl skips the rest of the object.  Also if the box is
 *  narrower than xmin and lower than ymin, in pixels, last - first + 1.  So the
 *  culling is libgl's own work, and is of the clipped box.
 */
static void gt_bbox(struct gt_cx *c)
{
	int rev = c->rev;

	c->rev = 0;
	gt_feed_poly(c);
	c->rev = rev;
}

/*  The vertex's colour: r, g, b, and the index in colour map mode, or
    alpha.  */
static void gt_curcol(struct gt_cx *c, float *col)
{
	memcpy(col, c->vcol, sizeof(c->vcol));
}

/*  A vertex (or text) that is not lit.  */
static void gt_unlit(struct gt_cx *c)
{
	memcpy(c->vcol, c->curf, sizeof(c->vcol));
	if (c->cimode)
		c->vcol[3] = c->ci;
}

/*  How a value that goes from 0 at a to 1 at b changes in x and y on a
    line: along its major axis only, as its pixels step (so that the w
    pixels across a wide line have the same colour and z).  */
static void gt_line_grad(double dx, double dy, double *gx, double *gy)
{
	*gx = *gy = 0.0;
	if (fabs(dx) >= fabs(dy)) {
		if (fabs(dx) > 1e-3)
			*gx = 1.0 / dx;
	} else if (fabs(dy) > 1e-3)
		*gy = 1.0 / dy;
}

/*  A Gouraud shaded line's colour goes from ca at a to cb at b.  */
static void gt_shade_line(struct gt_cx *c, float ax, float ay, const float *ca,
	float bx, float by, const float *cb)
{
	double gx, gy;
	float v[2][4];
	int i;

	gt_line_grad(bx - ax, by - ay, &gx, &gy);
	if (gx == 0.0 && gy == 0.0) {
		gt_onecol(c, cb);
		return;
	}
	memcpy(v[0], ca, sizeof(v[0]));
	memcpy(v[1], cb, sizeof(v[1]));
	gt_colrange(c, (const float (*)[4]) v, 2);
	for (i = 0; i < 4; i++) {
		float d = cb[i] - ca[i];
		c->sa[i] = d * gx; c->sb[i] = d * gy;
		c->sc[i] = ca[i] - c->sa[i] * ax - c->sb[i] * ay;
	}
	c->sh_on = 1;
}

/*  A line's z: from az at a to bz at b.  */
static void gt_linez(struct gt_cx *c, float ax, float ay, float az,
	float bx, float by, float bz)
{
	double a, b;

	gt_line_grad(bx - ax, by - ay, &a, &b);
	a *= (double) bz - az;
	b *= (double) bz - az;
	gt_zplane(c, a, b, az - a * ax - b * ay, az < bz? az : bz,
	    az < bz? bz : az);
}

/*  A shaded line from la to lb (x, y, z, w, colour), clipped to the view
    volume.  With flat it has that colour, a vertex's at lb.  */
static void gt_segment(struct sgi_gt *g, struct gt_cx *c, float *la, float *lb,
	const float *flat)
{
	float ax, ay, bx, by, z = lb[2], w = lb[3];
	float cx, cy, dx, dy;

	if (!gt_line_clip(la, lb))
		return;
	gt_project(c, la[0], la[1], la[3], &ax, &ay);
	gt_project(c, lb[0], lb[1], lb[3], &bx, &by);
	/*  subpixel(3G): the ends themselves move to pixel centres, always so on
	    the GT if the line isn't smooth (see gt_glline()).  So the colours
	    and z go from there to there.  (With the ends where they were, a line of nearly 45
	    degrees could be widened along one axis and shaded along the
	    other.)  */
	cx = ax; cy = ay; dx = bx; dy = by;
	if (!c->aaline || !c->subpix || GT_AUX(c) || GT_WIDS(c)) {
		cx = gt_snap(ax); cy = gt_snap(ay);
		dx = gt_snap(bx); dy = gt_snap(by);
	}
	if (flat != NULL)
		gt_flat(c, z, w, flat);
	else {
		gt_clampcol(c, &la[4]);
		gt_clampcol(c, &lb[4]);
		if (c->cue) {
			gt_cue(c, (double) la[2] / la[3], &la[4]);
			gt_cue(c, (double) lb[2] / lb[3], &lb[4]);
		}
		gt_shade_line(c, cx, cy, &la[4], dx, dy, &lb[4]);
	}
	gt_linez(c, cx, cy, la[2] / la[3], dx, dy, lb[2] / lb[3]);
	gt_glline(g, c, ax, ay, bx, by);
	c->sh_on = c->zon = 0;
}

/*  A line from the last vertex to (tx, ty, tz, tw).  */
static void gt_draw_to(struct sgi_gt *g, struct gt_cx *c, float tx, float ty,
	float tz, float tw)
{
	float la[8], lb[8];
	la[0] = c->lhx; la[1] = c->lhy; la[2] = c->lhz;
	la[3] = c->lhw;
	lb[0] = tx; lb[1] = ty; lb[2] = tz; lb[3] = tw;
	if (c->pick && c->feedback) {
		float v[2][8];
		memcpy(v[0], la, 4 * sizeof(float));
		memcpy(&v[0][4], c->lcol, sizeof(c->lcol));
		memcpy(v[1], lb, 4 * sizeof(float));
		gt_curcol(c, &v[1][4]);
		gt_feed(c, FB_LINE, (const float (*)[8]) v, 2);
		return;
	}
	if (c->pick) {
		float v[2][4];
		memcpy(v[0], la, sizeof(v[0]));
		memcpy(v[1], lb, sizeof(v[1]));
		gt_pick(c, (const float (*)[4]) v, 2, 0);
		return;
	}
	memcpy(&la[4], c->lcol, sizeof(c->lcol));
	gt_curcol(c, &lb[4]);
	/*  move() and draw(), rmv() and rdr(): flat, in the colour at the
	    draw(), whatever the shade model is.  */
	gt_segment(g, c, la, lb, c->mode == V_DRAW? c->vcol : NULL);
}

static void gt_vertex_t(struct sgi_gt *g, struct gt_cx *c, float tx, float ty,
	float tz, float tw);

static void gt_light(struct gt_cx *c, const float *eye);

/*  The colour of a vertex at tx, ty, tz, tw (clip coordinates): the current
    one, or a lit one.  (With lmcolor() not LMC_COLOR it does not matter
    whether a normal or a colour came last, unless that was a colour
    index.)  */
static void gt_vertex_color(struct gt_cx *c, float tx, float ty, float tz,
	float tw)
{
	float t[3] = { tx, ty, tz }, e[3];
	int i;

	if (!c->lcolor && !(c->lit && c->lmc && !c->cimode)) {
		gt_unlit(c);
		return;
	}
	/*  libgl's numbers (token 0x27) are for coordinates divided by w.  With
	    a perspective projection they give x and y at z = -1, so the depth
	    is still missing: w, inferred.  (That is right for the projections
	    libgl makes, but not for the points of a rational curve.)  */
	if (tw == 0.0)
		tw = 1.0;
	for (i = 0; i < 3; i++)
		e[i] = c->eye[0][2] == 0.0? t[i] * c->eye[0][i] +
		    tw * c->eye[1][i] : t[i] / tw * c->eye[0][i] +
		    c->eye[1][i];
	gt_light(c, e);
}

static void gt_vertex(struct sgi_gt *g, struct gt_cx *c, float x, float y,
	float z, float w)
{
	float tx, ty, tz, tw;

	/*  cmov sets the character position, not the graphics position  */
	if (c->mode != V_CMOV) {
		c->go[0] = x; c->go[1] = y; c->go[2] = z; c->go[3] = w;
	}
	tx = x * c->m[0][0] + y * c->m[1][0] + z * c->m[2][0] + w * c->m[3][0];
	ty = x * c->m[0][1] + y * c->m[1][1] + z * c->m[2][1] + w * c->m[3][1];
	tz = x * c->m[0][2] + y * c->m[1][2] + z * c->m[2][2] + w * c->m[3][2];
	tw = x * c->m[0][3] + y * c->m[1][3] + z * c->m[2][3] + w * c->m[3][3];
	gt_vertex_color(c, tx, ty, tz, tw);
	gt_vertex_t(g, c, tx, ty, tz, tw);
}

/*  An RGB colour command, 0 to 255.  While lighting is on, lmcolor() can
    make it set colours of the material (not clamped to 1.0, says c(3G))
    instead of the current colour.  v[3] is alpha.  */
static void gt_color(struct gt_cx *c, const float *v)
{
	float a = !(v[3] > 0)? 0 : v[3] > 255? 255 : v[3];
	int i;

	c->cimode = 0;
	if (!c->lit || !c->lmc) {
		c->alpha = a;
		c->curf[3] = !(v[3] > 0)? 0 : v[3];
	} else if (c->lmc_mat[0])
		c->malpha = v[3] / 255.0;
	for (i = 0; i < 3; i++) {
		if (!c->lit || !c->lmc) {
			c->cur[i] = !(v[i] > 0)? 0 :
			    v[i] > 255? 255 : v[i];
			c->curf[i] = v[i] > 255? v[i] : c->cur[i];
			continue;
		}
		if (c->lmc_mat[0])
			c->mdiff[i] = v[i] / 255.0;
		if (c->lmc_mat[1])
			c->mspec[i] = v[i] / 255.0;
		if (c->lmc_mat[2])
			c->mamb[i] = v[i] / 255.0;
		if (c->lmc_mat[3])
			c->memis[i] = v[i] / 255.0;
	}
	if (!c->lit || !c->lmc)
		c->lcolor = 0;
}

/*  The light at an address in the GE's lighting tables, or -1.  */
static int gt_light_entry(int addr)
{
	int j = addr - 113;

	return j >= 0 && (j & 15) == 0 && j / 16 < GT_NLIGHTS? j / 16 : -1;
}

static float gt_dot(const float *a, const float *b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*  Makes a vector's length 1, and returns what it was.  */
static float gt_normalize(float *v)
{
	float len = sqrtf(gt_dot(v, v));
	int i;

	for (i = 0; i < 3 && len > 0.0; i++)
		v[i] /= len;
	return len;
}

/*
 *  Sets vcol, the lit colour for the normal c->nrm at a vertex (eye coordinates):
 *  emission + ambient * the scene's, plus for each light its colour *
 *  (diffuse * N.L + specular * (N.H)^shininess), H being halfway between
 *  the directions to the light and to the viewer.  Both are at infinity
 *  (the viewer on the z axis) unless they are local.
 *
 *  In colour map mode the result is an index (the Programming Guide of 1990,
 *  9.8): the material's ambient index without a light, the diffuse one where a
 *  light is brightest without a highlight, the specular one where that is
 *  brightest, too.  Every light counts in full, whatever its colour, and the
 *  specular index is the most.  In between: libgl sends the differences of the
 *  indices, so they are the two terms' factors.  Inferred: the limit is before
 *  the clipping (it is among the lighting variables).  The index is rounded at
 *  the vertex: a GT doesn't shade with fractions of an index (color(3G)).
 */
static void gt_light(struct gt_cx *c, const float *eye)
{
	float col[3], l[3], h[3], e[3] = { 0.0, 0.0, 1.0 }, d, s, a, x;
	int i, j;

	float ix = c->cidx[0];

	for (i = 0; i < 3; i++)
		col[i] = c->memis[i] + c->mamb[i] * c->samb[i];
	if (c->lviewer) {
		for (i = 0; i < 3; i++)
			e[i] = -eye[i];
		gt_normalize(e);
	}
	for (j = 0; j < c->nlights; j++) {
		a = 1.0;
		for (i = 0; i < 3; i++)
			l[i] = c->lpos[j][i] - (c->llocal[j]? eye[i] : 0.0);
		if (c->llocal[j]) {
			a = c->att[0] + c->att[1] * gt_normalize(l);
			a = a > 0.0? 1.0 / a : 1.0;
		}
		d = gt_dot(c->nrm, l);
		if (!(d > 0.0))			/*  also a NaN  */
			continue;
		for (i = 0; i < 3; i++)
			h[i] = l[i] + e[i];
		gt_normalize(h);
		/*  Between the table's entries in a straight line.  */
		x = gt_dot(c->nrm, h) * c->spec_scale + c->spec_off;
		if (!(x > 0.0))			/*  also a NaN  */
			s = x > -1.0? c->spectab[0] * (x + 1.0) : 0.0;
		else if (x >= GT_SPECTAB - 1)
			s = c->spectab[GT_SPECTAB - 1];
		else
			s = c->spectab[(int) x] + (x - (int) x) *
			    (c->spectab[(int) x + 1] - c->spectab[(int) x]);
		for (i = 0; i < 3; i++)
			col[i] += a * c->lightcol[j][i] *
			    (c->mdiff[i] * d + c->mspec[i] * s);
		ix += c->cidx[1] * d + c->cidx[2] * s;
	}
	c->cimode = c->lci;
	if (c->lci) {
		if (ix > c->cidx[3])
			ix = c->cidx[3];
		c->vcol[0] = c->vcol[1] = c->vcol[2] = 0.0;
		c->vcol[3] = !(ix > 0.0)? 0.0 : floorf(ix + 0.5);
		return;
	}
	for (i = 0; i < 4; i++) {
		x = 255.0 * (i < 3? col[i] : c->malpha);
		/*  (See gt_clampcol().  The limit is for infinities.)  */
		c->vcol[i] = !(x > 0.0)? 0.0 : x > 1e6? 1e6 : floorf(x + 0.5);
	}
}

/*  The colour of a string that starts at the character position: the lights
    count "at the origin of text strings" (lmdef(3G)), with the normal and the
    colours there are when it is drawn.  (Inferred: at charstr(), not at cmov(),
    since the current colour is taken there, too.)  The position moves with the
    characters: back from the screen.  */
static void gt_string(struct gt_cx *c)
{
	float w = c->cmovw;

	gt_vertex_color(c, (c->cmovx - c->vp[1]) / c->vp[0] * w,
	    (c->cmovy - c->vp[3]) / c->vp[2] * w, c->cmovz * w, w);
	gt_curcol(c, c->strcol);
}

/*  A vertex already transformed (clip coordinates).  */
static void gt_vertex_t(struct sgi_gt *g, struct gt_cx *c, float tx, float ty,
	float tz, float tw)
{
	float ax, ay;

	/*  (cmov() is how text is hit: the polygon processor reports it
	    (FB_CMOV in feedback mode), but not the characters.)  */
	if (c->pick && c->feedback &&
	    (c->mode == V_POINT || c->mode == V_CMOV)) {
		float v[1][8] = { { tx, ty, tz, tw } };
		gt_curcol(c, &v[0][4]);
		gt_feed(c, c->mode == V_POINT? FB_POINT : FB_CMOV,
		    (const float (*)[8]) v, 1);
	} else if (c->pick && (c->mode == V_POINT || c->mode == V_CMOV)) {
		float v[1][4] = { { tx, ty, tz, tw } };
		gt_pick(c, (const float (*)[4]) v, 1, 0);
	}

	switch (c->mode) {
	case V_DRAW:
		gt_draw_to(g, c, tx, ty, tz, tw);
		c->mode = V_MOVE;
		break;
	case V_POLY:
	case V_OUTLINE:
		if (c->nh < GT_MAXPOLY) {
			c->hx[c->nh] = tx; c->hy[c->nh] = ty;
			c->hw[c->nh] = tw; c->hz[c->nh] = tz;
			gt_curcol(c, c->hcol[c->nh]);
			c->nh ++;
		}
		break;
	case V_LINE:
		if (!c->line_first)
			gt_draw_to(g, c, tx, ty, tz, tw);
		c->line_first = 0;
		break;
	case V_POINT:
		if (GT_INZ(tz, tw)) {
			gt_project(c, tx, ty, tw, &ax, &ay);
			gt_zplane(c, 0.0, 0.0, tz / tw, tz / tw, tz / tw);
			gt_flat(c, tz, tw, c->vcol);
			if (c->aapoint && !GT_AUX(c) && !GT_WIDS(c))
				gt_aapoint(g, c, ax, ay);
			else
				gt_span(g, c, gt_snap(ax), gt_snap(ax),
				    gt_snap(ay));
			c->zon = c->sh_on = 0;
		}
		break;
	case V_TMESH:
		/*  Each vertex after the first two makes a triangle with
		    them, and replaces the older one.  On the GT they stay
		    in two registers, which take turns, so all triangles
		    run the way of the first: the order here is older
		    first, the reverse for every other one.  */
		{
			float *v = c->tm[c->tm_n < 2? c->tm_n : 1];
			int i;
			if (c->tm_n == 2) {
				for (i = 0; i < 2; i++) {
					c->hx[i] = c->tm[i][0];
					c->hy[i] = c->tm[i][1];
					c->hz[i] = c->tm[i][2];
					c->hw[i] = c->tm[i][3];
					memcpy(c->hcol[i], &c->tm[i][4],
					    sizeof(c->hcol[i]));
				}
				c->hx[2] = tx; c->hy[2] = ty; c->hz[2] = tz;
				c->hw[2] = tw;
				gt_curcol(c, c->hcol[2]);
				c->nh = 3;
				gt_poly_project(c);
				c->rev = c->tm_odd;
				gt_fill(g, c, 0);
				c->rev = 0;
				c->tm_odd = !c->tm_odd;
				c->npoly = 0;
				memcpy(c->tm[0], c->tm[1], sizeof(c->tm[0]));
			} else
				c->tm_n ++;
			v[0] = tx; v[1] = ty; v[2] = tz; v[3] = tw;
			gt_curcol(c, &v[4]);
		}
		break;
	case V_CMOV:
		c->cmov_out = !GT_INZ(tz, tw);
		if (!c->cmov_out) {
			gt_project(c, tx, ty, tw, &c->cmovx, &c->cmovy);
			c->cmovz = tz / tw;
			c->cmovw = tw;
		}
		c->mode = V_MOVE;
		break;
	}
	c->lhx = tx; c->lhy = ty; c->lhw = tw; c->lhz = tz;
	gt_curcol(c, c->lcol);
	if (GT_INZ(tz, tw))
		gt_project(c, tx, ty, tw, &c->lx, &c->ly);
}

/*
 *  clear() in the GE: token 0x23 clears the viewport in the current
 *  colour, in the colour planes or the aux planes.  4Sight also sends it
 *  with register 0xf 0 and for the WID planes: not done.  (What looked
 *  like wsh clearing white, then black, was charstr(): see
 *  dev_sgi_gt_token().)
 */
static void gt_clear23(struct sgi_gt *g, struct gt_cx *c)
{
	int x0 = (int) (c->vp[1] - c->vp[0] + 0.5);
	int y0 = (int) (c->vp[3] - c->vp[2] + 0.5);
	int x1 = (int) (c->vp[1] + c->vp[0] - 0.5);
	int y1 = (int) (c->vp[3] + c->vp[2] - 0.5);

	/*  The aux planes (drawmode(), popup menus).  */
	if (GT_AUX(c)) {
		/*  The viewport comes from guest floats: a short loop.  */
		if (x0 < 0) x0 = 0;
		if (y0 < 0) y0 = 0;
		if (x1 > GT_XSIZE - 1) x1 = GT_XSIZE - 1;
		if (y1 > GT_YSIZE - 1) y1 = GT_YSIZE - 1;
		c->filling = 1;
		for (; y0 <= y1; y0++)
			gt_span(g, c, x0, x1, y0);
		c->filling = 0;
		return;
	}
	if (GT_WIDS(c) || (c->reg_f & 0x50) != 0x10)
		return;
	gt_clear(g, c, x0, y0, x1, y1);
}

/*  The viewport and the screen mask on the screen, from the window's.  */
static void gt_window53(struct gt_cx *c)
{
	const float *v = c->wvp, *m = c->wmsk;
	int k[4], i;

	c->vp[0] = (v[1] - v[0] + 1.0) / 2;
	c->vp[1] = (v[1] + v[0]) / 2 + c->win[0];
	c->vp[2] = (v[3] - v[2] + 1.0) / 2;
	c->vp[3] = (v[3] + v[2]) / 2 + c->win[2];
	for (i = 0; i < 4; i++) {
		float x = !(m[i] > -1e4)? -1e4 : m[i] > 1e4? 1e4 : m[i];
		k[i] = (int) x + c->win[i & 2];
		/*  (No further than the window: also if its ID doesn't count,
		    which is so when nothing covers it.)  */
		if (i & 1? k[i] > c->win[i] : k[i] < c->win[i])
			k[i] = c->win[i];
	}
	c->mx0 = k[0] < 0? 0 : k[0];
	c->mx1 = k[1] > GT_XSIZE - 1? GT_XSIZE - 1 : k[1];
	c->my0 = k[2] < 0? 0 : k[2];
	c->my1 = k[3] > GT_YSIZE - 1? GT_YSIZE - 1 : k[3];
}

/*  Where the current context's window is, for token 0x9c.  */
void dev_sgi_gt_origin(struct sgi_gt *g, int *x, int *y)
{
	*x = g->c[g->cx].win[0];
	*y = g->c[g->cx].win[2];
}

/*  A clear in the viewport: with GM command 0x10's value, or the current
    colour.  */
static void gt_clear53(struct sgi_gt *g, struct gt_cx *c)
{
	float x0 = c->vp[1] - c->vp[0] + 0.5, x1 = c->vp[1] + c->vp[0] + 0.5;
	float y0 = c->vp[3] - c->vp[2] + 0.5, y1 = c->vp[3] + c->vp[2] + 0.5;

	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > GT_XSIZE) x1 = GT_XSIZE;
	if (y1 > GT_YSIZE) y1 = GT_YSIZE;
	if (x0 < x1 && y0 < y1)
		gt_clearrect(g, c, (int) x0, (int) y0, (int) x1, (int) y1);
}

/*  Token 0x9d: from the X server's c2HSolidZeroSeg() and
    c2SolidFillSpans().  Both ends are drawn; the pattern counts.  */
static void gt_pixels53(struct sgi_gt *g, struct gt_cx *c, int x0, int y0,
	int x1, int y1)
{
	int t;

	if (x0 > x1) { t = x0; x0 = x1; x1 = t; }
	if (y0 > y1) { t = y0; y0 = y1; y1 = t; }
	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > GT_XSIZE - 1) x1 = GT_XSIZE - 1;
	if (y1 > GT_YSIZE - 1) y1 = GT_YSIZE - 1;
	c->filling = 1;
	for (; y0 <= y1 && x0 <= x1; y0++)
		gt_span(g, c, x0, x1, y0);
	c->filling = 0;
}

/*  The end of a filled polygon, with (0x4c) or without (0x1c) an outline.  */
static void gt_endpoly(struct sgi_gt *g, struct gt_cx *c, int outline)
{
	if (c->mode == V_POLY) {
		gt_poly_project(c);
		gt_fill(g, c, outline);
	}
	c->mode = V_MOVE;
	c->npoly = 0;
}

#define	NUM(i)	((intmask & (1 << (i)))? (float) (int32_t) w[i] : f32(w[i]))

void dev_sgi_gt_token(struct sgi_gt *g, uint32_t op, uint32_t fmt,
	const uint32_t *w, int n, int intmask)
{
	struct gt_cx *c = &g->c[g->cx];
	float t[4][4];
	int i, j, k;

	/*  (0xc2, 0xc4 and 0xc5 come from IRIX between a program's tokens:
	    they decide nothing about its pending 0x23.)  */
	if (c->clr_pend && op != 0xc2 && op != 0xc4 && op != 0xc5) {
		/*  charstr() sends 0x23 too (gl_beginstring), then for
		    each character a cmov wrapped in tokens 0xd0 / 0xd1 and
		    its bitmap (GM command 0x65 or 0x13), and GM command
		    0x66 at the end (alone for an empty string).  */
		c->clr_pend = 0;
		if (op != 0xd0 && (op != 0x37 || n < 1 ||
		    (w[n - 1] != 0x65 && w[n - 1] != 0x13 &&
		    w[n - 1] != 0x66)))
			gt_clear23(g, c);
		else {
			gt_string(c);
			c->str = 1;
		}
	}

	switch (op) {
	case 0x01: case 0x02: case 0x03: case 0x04:	/*  loadmatrix  */
		if (n == 4)
			for (i = 0; i < 4; i++)
				c->m[op - 1][i] = NUM(i);
		break;
	case 0x05: case 0x06: case 0x07: case 0x08:	/*  multmatrix  */
		if (n != 4)
			break;
		for (i = 0; i < 4; i++)
			c->r[op - 5][i] = NUM(i);
		if (op != 0x08)
			break;
		/*  Row vectors: the new matrix applies first.  */
		for (i = 0; i < 4; i++)
			for (j = 0; j < 4; j++) {
				t[i][j] = 0.0;
				for (k = 0; k < 4; k++)
					t[i][j] += c->r[i][k] * c->m[k][j];
			}
		memcpy(c->m, t, sizeof(t));
		break;
	case 0x09: case 0x0a: case 0x0b:	/*  the normal matrix  */
		if (n == 3)
			for (i = 0; i < 3; i++)
				c->nm[op - 0x09][i] = NUM(i);
		break;
	case 0x0c: case 0x0d: case 0x0e:	/*  multiplied  */
		if (n != 3)
			break;
		for (i = 0; i < 3; i++)
			c->nr[op - 0x0c][i] = NUM(i);
		if (op != 0x0e)
			break;
		for (i = 0; i < 3; i++)
			for (j = 0; j < 3; j++) {
				t[i][j] = 0.0;
				for (k = 0; k < 3; k++)
					t[i][j] += c->nr[i][k] * c->nm[k][j];
			}
		for (i = 0; i < 3; i++)
			for (j = 0; j < 3; j++)
				c->nm[i][j] = t[i][j];
		break;
	case 0x0f:		/*  the normal matrix isn't orthonormal: 2; -2  */
		if (n >= 1)
			c->renorm = NUM(0) > 0;
		break;
	case 0x37:		/*  a GM command; 0x66, a string's end  */
		if (n >= 1 && w[n - 1] == 0x66)
			c->str = 0;
		break;
	case 0x28:		/*  an address in the GE's lighting tables  */
		if (n >= 1)
			c->addr28 = (int) NUM(0);
		break;
	case 0x29:		/*  4 values there: the specular table  */
		if (n != 4 || c->addr28 < 0 || c->addr28 > GT_SPECTAB - 4)
			break;
		for (i = 0; i < 4; i++)
			c->spectab[c->addr28++] = NUM(i);
		break;
	case 0x25:		/*  a lighting variable: address, value  */
		if (n == 2 && NUM(0) == 107)	/*  lmcolor(LMC_COLOR)  */
			c->lmc = !(NUM(1) > 0);
		if (n != 4)
			break;
		switch ((int) NUM(0)) {
		case 0x40:
			c->nlights = (int) NUM(1) + 1;
			if (c->nlights < 0 || c->nlights > GT_NLIGHTS)
				c->nlights = 0;
			break;
		case 0x41: c->spec_off = NUM(1); break;
		case 0x42: c->spec_scale = NUM(1); break;
		case 0x49: c->lviewer = NUM(1) != 0.0; break;
		case 0x52:
			c->lit = NUM(1) != 0.0;
			if (!c->lit)
				c->lcolor = 0;
			break;
		case 0x57: c->lci = NUM(1) != 0.0; break;
		case 0x5b: c->cidx[3] = NUM(1); break;
		}
		break;
	case 0x27:		/*  three: the material's indices, or how to get
				    from clip to eye coordinates.  The second is
				    libgl's gl_projmat_invert() (0x0f023540),
				    when the projection changes: of an ortho()
				    matrix P it sends P33 / Pii and -P3i / Pii,
				    of a perspective one -P23 / Pii (0 for z)
				    and P2i / Pii (-1 for z).  Nothing else of P
				    counts.  */
		if (n != 4)
			break;
		if (NUM(0) == 0x58)
			for (i = 0; i < 3; i++)
				c->cidx[i] = NUM(i + 1);
		if (NUM(0) == 74 || NUM(0) == 77)
			for (i = 0; i < 3; i++)
				c->eye[NUM(0) == 77][i] = NUM(i + 1);
		break;
	case 0x26:		/*  two: the attenuation of local lights  */
		if (n == 4 && NUM(0) == 0x50) {
			c->att[0] = NUM(1);
			c->att[1] = NUM(2);
		}
		break;
	case 0x38:		/*  a light's direction, at that address  */
	case 0x39:		/*  a local light's position  */
		j = gt_light_entry(c->addr28);
		if (n < 3 || j < 0)
			break;
		c->llocal[j] = op == 0x39;
		for (i = 0; i < 3; i++)
			c->lpos[j][i] = NUM(i);
		break;
	case 0x3b:		/*  moves a light by so many entries: the others
				    when one is bound or unbound  */
		if (n != 4 || (j = gt_light_entry((int) NUM(0))) < 0)
			break;
		k = j + (int) NUM(1);
		if (k < 0 || k >= GT_NLIGHTS)
			break;
		c->llocal[k] = c->llocal[j];
		for (i = 0; i < 3; i++) {
			c->lpos[k][i] = c->lpos[j][i];
			c->lightcol[k][i] = c->lightcol[j][i];
		}
		break;
	case 0x9b:		/*  a light's entry and colour  */
		j = (int) NUM(0);
		if (n == 4 && j >= 0 && j < GT_NLIGHTS)
			for (i = 0; i < 3; i++)
				c->lightcol[j][i] = NUM(i + 1);
		break;
	case 0x95:		/*  the other lmcolor() modes: for each of
				    tokens 0x96 to 0x99, 2 if an RGB colour
				    sets it, or -2; LMC_NULL: all -2  */
		if (n != 4)
			break;
		c->lmc = 1;
		for (i = 0; i < 4; i++)
			c->lmc_mat[i] = NUM(i) > 0;
		break;
	case 0x96:		/*  the material's diffuse colour  */
		if (n >= 3)
			for (i = 0; i < 3; i++)
				c->mdiff[i] = NUM(i);
		c->malpha = n > 3? NUM(3) : 1.0;
		break;
	case 0x97:		/*  specular  */
		if (n >= 3)
			for (i = 0; i < 3; i++)
				c->mspec[i] = NUM(i);
		break;
	case 0x98:		/*  ambient  */
		if (n >= 3)
			for (i = 0; i < 3; i++)
				c->mamb[i] = NUM(i);
		break;
	case 0x99:		/*  emission  */
		if (n >= 3)
			for (i = 0; i < 3; i++)
				c->memis[i] = NUM(i);
		break;
	case 0x9a:		/*  the scene's and the lights' ambient  */
		if (n >= 3)
			for (i = 0; i < 3; i++)
				c->samb[i] = NUM(i);
		break;
	case 0x11:					/*  pushmatrix  */
		if (c->sp < GT_MSTACK) {
			memcpy(c->nstack[c->sp], c->nm, sizeof(c->nm));
			memcpy(c->stack[c->sp++], c->m, sizeof(c->m));
		}
		break;
	case 0x12:					/*  popmatrix  */
		if (c->sp > 0) {
			memcpy(c->m, c->stack[--c->sp], sizeof(c->m));
			memcpy(c->nm, c->nstack[c->sp], sizeof(c->nm));
		}
		break;
	case 0x15:		/*  a vertex of poly() and polf(), 3D  */
		if (n >= 2)
			gt_vertex(g, c, NUM(0), NUM(1), n > 2? NUM(2) : 0.0,
			    n > 3? NUM(3) : 1.0);
		break;
	case 0x1a:		/*  poly(): an outline  */
		c->mode = V_OUTLINE;
		c->nh = 0;
		break;
	case 0x1d:
		/*  In feedback, a closed line's segments, the last one back
		    to the first vertex.  */
		if (c->mode == V_OUTLINE && c->pick && c->feedback &&
		    c->nh > 1)
			for (i = 0; i < c->nh; i++) {
				float v[2][8];
				for (k = 0; k < 2; k++) {
					j = (i + k) % c->nh;
					v[k][0] = c->hx[j]; v[k][1] = c->hy[j];
					v[k][2] = c->hz[j]; v[k][3] = c->hw[j];
					memcpy(&v[k][4], c->hcol[j],
					    sizeof(c->hcol[j]));
				}
				gt_feed(c, FB_LINE, (const float (*)[8]) v, 2);
			}
		else if (c->mode == V_OUTLINE && c->pick)
			gt_pick_poly(c, 1);
		/*  Its sides are clipped one by one: a polygon's clipping
		    would add lines along the edge of the viewport.  */
		if (c->mode == V_OUTLINE && !c->pick && c->nh > 1)
			for (i = 0, j = c->nh - 1; i < c->nh; j = i++) {
				float v[2][8];
				for (k = 0; k < 2; k++) {
					int q = k? i : j;
					v[k][0] = c->hx[q]; v[k][1] = c->hy[q];
					v[k][2] = c->hz[q]; v[k][3] = c->hw[q];
					memcpy(&v[k][4], c->hcol[q],
					    sizeof(c->hcol[q]));
				}
				gt_segment(g, c, v[0], v[1], NULL);
			}
		c->mode = V_MOVE;
		c->npoly = 0;
		break;
	case 0x2a:		/*  an attribute: number, on (2.0) or off (-2.0)  */
		if (n != 2)
			break;
		switch ((int) NUM(0)) {
		case 0: c->cue = NUM(1) > 0; break;
		case 10: c->oldpoly = NUM(1) > 0; break;
		case 11: c->aaline = NUM(1) > 0; break;
		case 12: c->aapoint = NUM(1) > 0; break;
		case 16: c->subpix = NUM(1) > 0; break;
		case 13: c->cull = NUM(1) > 0; break;
		case 14: c->cull_front = NUM(1) > 0; break;
		case 15: c->cull_all = NUM(1) > 0; break;
		}
		break;
	case 0x2b:		/*  depthcue(): address 1, the z range  */
		if (n == 3 && NUM(0) == 1)
			for (i = 0; i < 2; i++)
				c->cuez[i] = NUM(i + 1);
		break;
	case 0x2c:		/*  address 3, the slopes; 6, the offsets  */
		if (n == 4 && (NUM(0) == 3 || NUM(0) == 6))
			for (i = 0; i < 3; i++)
				(NUM(0) == 3? c->cuem : c->cuea)[i] = NUM(i + 1);
		break;
	case 0x2d:
		if (g->rel53 && n == 4) {
			/*  Its left, right, bottom and top pixels (libgl's
			    gl_do_viewport(), as integers, and the X server,
			    as floats).  */
			for (i = 0; i < 4; i++)
				c->wvp[i] = NUM(i);
			gt_window53(c);
		} else if (fmt == 3 && n == 4)
			for (i = 0; i < 4; i++)
				c->vp[i] = f32(w[i]);
		break;
	case 0x2e:		/*  the viewport's z range: lsetdepth()  */
		if (fmt == 1 && n == 2)
			for (i = 0; i < 2; i++)
				c->vz[i] = f32(w[i]);
		break;
	case 0x14:
	case 0x16:		/*  v4s  */
		if (n >= 2)
			gt_vertex(g, c, NUM(0), NUM(1), n > 2? NUM(2) : 0.0,
			    n > 3? NUM(3) : 1.0);
		else if (op == 0x14 && fmt == 0xc && n == 1)
			/*  No coordinates (the one word is what was written
			    to send the token): a curve's first point, which
			    is where its matrix puts 0, 0, 0 (see 0x13).  */
			gt_vertex(g, c, 0.0, 0.0, 0.0, 1.0);
		break;
	case 0x17:		/*  a relative vertex: rmv2, rdr2 and the like  */
		if (n == 2)
			gt_vertex(g, c, c->go[0] + NUM(0), c->go[1] + NUM(1),
			    c->go[2], c->go[3]);
		else if (fmt != 0)	/*  (format 0: the GM test at boot)  */
			gt_warn("relative vertex (0x17) of %i words", n);
		break;
	case 0x18:		/*  rmv(), rdr(): 3D  */
		if (n == 3)
			gt_vertex(g, c, c->go[0] + NUM(0), c->go[1] + NUM(1),
			    c->go[2] + NUM(2), c->go[3]);
		else if (fmt != 0)
			gt_warn("relative 3D vertex (0x18) of %i words", n);
		break;
	case 0x1b:	/*  a curve's line (crv() and the like)  */
		if (n == 1) {
			c->mode = V_LINE;
			c->line_first = 1;
		}
		break;
	case 0x1e:
		if (n == 1 && c->mode == V_LINE)
			c->mode = V_MOVE;
		break;
	case 0x13:
		/*  Curve iteration: libgl has multiplied the matrix by the
		    control points and by the basis and the forward
		    difference matrix of curveprecision(), whose rows are
		    the third, second and first differences and the point.
		    The point is the w row: step it and draw to it, n times
		    (the guide's vol. II, 14.2).  crv() and the like send the
		    first point (0x14); curveit() doesn't, the program's
		    move(0, 0, 0) before it does, so the line starts at the
		    last vertex.  Each point is lit like any other vertex, by
		    the current normal: "any GL primitive that uses the
		    current color can also be lighted" (vol. I, 9.2).  */
		if (n == 1 && (int32_t) w[0] > 0 && (int32_t) w[0] <= 4096 &&
		    (c->mode == V_LINE || c->mode == V_MOVE ||
		    c->mode == V_DRAW)) {
			float d[4][4];
			memcpy(d, c->m, sizeof(d));
			c->line_first = 0;
			for (k = (int32_t) w[0]; k > 0; k--) {
				for (j = 0; j < 4; j++) {
					d[3][j] += d[2][j];
					d[2][j] += d[1][j];
					d[1][j] += d[0][j];
				}
				gt_vertex_color(c, d[3][0], d[3][1], d[3][2],
				    d[3][3]);
				gt_vertex_t(g, c, d[3][0], d[3][1], d[3][2],
				    d[3][3]);
			}
		}
		break;
	case 0x42:
		c->mode = V_MOVE;
		break;
	case 0x3d:
		c->mode = V_DRAW;
		break;
	case 0x43:
		/*  bgnpoint (pnt() too: 0x42, 0x43, the vertex, 0x3f);
		    cmov() is the same between tokens 0xd0 and 0xd1.  Those
		    also bracket pmv()..pclos() and poly(), polf() and splf(),
		    so a pnt() after a pmv() with no pclos() yet (not valid
		    GL) is taken for a cmov().  */
		c->mode = c->cmov_wrap? V_CMOV : V_POINT;
		break;
	case 0x3f:
		if (c->mode == V_POINT)
			c->mode = V_MOVE;
		break;
	case 0xd0:
	case 0xd1:
		c->cmov_wrap = op == 0xd0;
		break;
	case 0x19:
		c->mode = V_POLY;
		c->nh = 0;
		break;
	case 0x4c:
		gt_endpoly(g, c, c->oldpoly);
		break;
	case 0x1c:
		/*  In the pipe only bbox2() is known to send it, for its box,
		    which is not drawn.  (And the test at boot, with no
		    corners.)  */
		if (c->mode == V_POLY && c->bbox) {
			gt_bbox(c);
			c->mode = V_MOVE;
			c->nh = 0;
		} else {
			static int warned = 0;
			if (c->mode == V_POLY && c->nh > 0 && !warned) {
				gt_warn("endpolygon (0x1c) in the pipe, not in "
				    "bbox2()");
				warned = 1;
			}
			gt_endpoly(g, c, 0);
		}
		break;
	case 0x50:		/*  shademodel(): 2 flat, -2 Gouraud  */
		if (n == 1)
			c->gouraud = (int32_t) w[0] < 0;
		break;
	case 0x41:		/*  drawmode(): 4 the popup planes, 1 others  */
		if (n == 1)
			c->auxsh = w[0] == 4? 2 : 0;
		break;
	case 0x1f:
		c->lcolor = 0;
		if (n == 1) {
			/*  colorf() (libgl_s 0x0f002118; in objects 0x0f00218c)
			    sends a float.  It is rounded here, not in the
			    pixels: color(3G) says that a GT doesn't shade with
			    fractions of an index.  Then it is as color()'s.
			    (Also for a NaN.)  */
			float v = NUM(0);
			uint32_t ix = intmask & 1? w[0] : !(v > 0.0)? 0 :
			    v >= GT_CMAPSIZE? GT_CMAPSIZE : (uint32_t) (v + 0.5);
			const uint8_t *e;

			/*  color(3G): larger indices count as the largest.  */
			if (ix > GT_CMAPSIZE - 1)
				ix = GT_CMAPSIZE - 1;
			e = g->cmap[ix];
			c->cimode = 1;
			c->ci = ix;
			for (i = 0; i < 3; i++)
				c->curf[i] = c->cur[i] = e[i];
		}
		break;
	case 0x20:
		if (fmt == 0xb && n == 4) {
			for (i = 0; i < 3; i++)
				t[0][i] = w[i] & 0xff;
			t[0][3] = w[3] & 0xff;
			gt_color(c, t[0]);
		} else if (fmt == 0xf && n == 1) {	/*  cpack(): 0xAABBGGRR  */
			for (i = 0; i < 3; i++)
				t[0][i] = (w[0] >> (8 * i)) & 0xff;
			t[0][3] = w[0] >> 24;
			gt_color(c, t[0]);
		} else
			c->lcolor = c->cimode = 0;
		break;
	case 0x7a:		/*  writemask(), colour index  */
		if (n == 1)
			c->wmask = c->gwmask = w[0] & (GT_CMAPSIZE - 1);
		break;
	case 0x7b:
		if (fmt == 0xb && n == 4) {
			for (i = 0; i < 3; i++)
				c->mask[i] = w[i];
			c->amask = w[3];
		} else if (fmt == 0xf && n == 1) {	/*  wmpack()  */
			for (i = 0; i < 3; i++)
				c->mask[i] = w[0] >> (8 * i);
			c->amask = w[0] >> 24;
		}
		memcpy(c->gmask, c->mask, sizeof(c->gmask));
		break;
	case 0x23:	/*  clear(), or the start of charstr()  */
		if (g->rel53) {
			/*  Only gives the current colour to what the GE
			    doesn't draw itself: strings, clear().  */
			c->clr_set = 0;
			gt_string(c);
			c->str = 1;
			break;
		}
		c->clr_pend = 1;
		c->clr_set = 0;
		break;
	case 0x4a:		/*  5.3: the colours are indices, or RGB (-2)  */
		if (g->rel53 && n == 1)
			c->cimode = (int32_t) w[0] > 0;
		break;
	case 0x79:		/*  5.3: scrmask()  */
		if (g->rel53 && n == 4) {
			for (i = 0; i < 4; i++)
				c->wmsk[i] = NUM(i);
			gt_window53(c);
		}
		break;
	case 0xd5:		/*  5.3's kernel, with each context switch: the
				    window's left, right, bottom, top  */
		if (g->rel53 && n == 4 && intmask == 0xf) {
			for (i = 0; i < 4; i++)
				c->win[i] = (int32_t) w[i];
			gt_window53(c);
		}
		break;
	case 0xd6:		/*  the same: 0, its window ID; 1, 0x10 if that
				    counts (register 0xf for the RV1: also from
				    libgl's gl_setwidreg()); 2, not known  */
		if (!g->rel53 || n != 2)
			break;
		if (w[0] == 0)
			c->wid53 = w[1] & 0xff;
		else if (w[0] == 1)
			c->reg_f = w[1];
		c->wid = (c->reg_f & 0x10)? c->wid53 : -1;
		break;
	case 0x7c: case 0x7d: case 0x7e:
		/*  5.3's clear(), zclear() and czclear(), in the viewport:
		    register 5's values for the big blocks, for the edges.  */
		if (g->rel53 && n >= 1)
			gt_clear53(g, c);
		break;
	case 0x9e:		/*  5.3: the writemask again, after register 0  */
		if (g->rel53) {
			c->wmask = c->gwmask;
			memcpy(c->mask, c->gmask, sizeof(c->mask));
		}
		break;
	case 0x9d:		/*  5.3's X server: a line of pixels, across or
				    up, from x, y to x, y on the screen  */
		if (g->rel53 && n == 4)
			gt_pixels53(g, c, (int32_t) w[0], (int32_t) w[1],
			    (int32_t) w[2], (int32_t) w[3]);
		break;
	case 0xc4:
		if (n == 1 && w[0] < GT_NCX)
			g->cx = w[0];
		break;
	case 0xc2:
		/*  IRIX made context w[0] for a new GL program: nothing of
		    the slot's last program (lights, z mode, matrices ...)
		    carries over.  */
		if (fmt == 8 && n == 1 && w[0] < GT_NCX)
			gt_reset_cx(&g->c[w[0]]);
		break;
	}
}

/*
 *  The GT's vertex DMA (dev_sgi_gm.c decodes it): what is one of
 *  GT_DMA_VERTEX (n coordinates), GT_DMA_POLYVERTEX (a polygon's first
 *  vertex), GT_DMA_NORMAL, GT_DMA_COLOR (r, g, b in 0..255) or the GE
 *  operation of a begin or end (bgntmesh 0x40, swaptmesh 0x48, endtmesh
 *  0x3e, bgnline 0x1b, endline 0x1e, bgnpoint 0x43, endpoint 0x3f,
 *  bgnclosedline 0x1a, endclosedline 0x1d, endpolygon 0x1c).
 */
void dev_sgi_gt_dma(struct sgi_gt *g, int what, const float *v, int n)
{
	struct gt_cx *c = &g->c[g->cx];
	float t[8];
	int i;

	switch (what) {
	case GT_DMA_POLYVERTEX:
		c->mode = V_POLY;
		c->nh = 0;
		/*  FALLTHROUGH  */
	case GT_DMA_VERTEX:
		gt_vertex(g, c, v[0], v[1], n > 2? v[2] : 0.0,
		    n > 3? v[3] : 1.0);
		break;
	case GT_DMA_NORMAL:
		/*  The vertices that follow get the lit colour (with
		    lighting off, a normal does nothing).  */
		for (i = 0; i < 3; i++)
			c->nrm[i] = v[0] * c->nm[0][i] + v[1] * c->nm[1][i] +
			    v[2] * c->nm[2][i];
		/*  Only if the matrix changes its length: a normal that the
		    program gives another length than 1 keeps it, and the
		    surface is brighter or darker.  nmode(3G): the GT has no
		    nmode(), only what its default does.  */
		if (c->renorm)
			gt_normalize(c->nrm);
		c->lcolor = c->lit;
		break;
	case GT_DMA_COLOR:
		for (i = 0; i < 4; i++)		/*  c3*(): alpha is 1.0  */
			t[i] = i < n? v[i] : 255.0;
		gt_color(c, t);
		break;
	case 0x40:
		c->mode = V_TMESH;
		c->tm_n = c->tm_odd = 0;
		break;
	case 0x48:
		memcpy(t, c->tm[0], sizeof(t));
		memcpy(c->tm[0], c->tm[1], sizeof(t));
		memcpy(c->tm[1], t, sizeof(t));
		c->tm_odd = !c->tm_odd;
		break;
	case 0x1b:
		c->mode = V_LINE;
		c->line_first = 1;
		break;
	case 0x43:
		c->mode = V_POINT;
		break;
	case 0x3e:
	case 0x1e:
	case 0x3f:
		c->mode = V_MOVE;
		break;
	case 0x1a:
	case 0x1d:
		dev_sgi_gt_token(g, what, 8, NULL, 0, 0);
		break;
	case 0x1c:
		gt_endpoly(g, c, 0);
		break;
	}
}

/*  What a program that reads the z buffer (readsource(SRC_ZBUFFER)) or the
    aux planes (drawmode() of the popup, overlay or underlay planes, which
    ignores readsource()) gets: all their bits, so a popup colour is times
    4.  0 if it reads a colour bank.  */
static int gt_readraw(struct sgi_gt *g, struct gt_cx *c, int x, int fy,
	uint32_t *v)
{
	/*  5.3's gl_readdisplay() reads the window IDs by a pixel DMA, too:
	    see dev_sgi_gt_readrow().  */
	if (g->rel53 && GT_WIDS(c)) {
		*v = g->wid[fy][x];
		return 1;
	}
	switch (GT_READSRC(c)) {
	case GT_READZ: *v = g->zbuf[fy][x]; return 1;
	case GT_READAUX: *v = g->ovl[fy][x]; return 1;
	}
	return 0;
}

/*  A colour plane pixel as a 32-bit read gets it, 0xAABBGGRR.  Its bits come
    as they are: where an index was drawn, that is the index, in the low 12
    bits (5.3's gl_readdisplay() looks it up in the colour map itself).  Bits
    12 to 23 are 0 then and the top byte is 0xff as for RGB, both inferred:
    on a GT, bits without bitplanes are undefined (lrectread(3G)).  */
static uint32_t gt_read32(const uint8_t *e, unsigned ix)
{
	return 0xff000000 | (ix != GT_NOCI? ix : e[0] | e[1] << 8 |
	    (uint32_t) e[2] << 16);
}

/*
 *  The screen mask (the GM's command 0xf; y comes with 0x400 added),
 *  for the current context.
 */
/*  A pixel of the colour planes for a pixel DMA: x, y from the bottom;
    p is 0xAABBGGRR, big-endian.  There are no alpha planes: alpha reads
    as 1.0, which is also what a blend takes for the destination's.  */
void dev_sgi_gt_readpixel(struct sgi_gt *g, int x, int y, uint8_t *p)
{
	int fy = GT_YSIZE - 1 - y;

	p[0] = 0; p[1] = p[2] = p[3] = 0;
	if (x < 0 || x >= GT_XSIZE || fy < 0 || fy >= GT_YSIZE)
		return;
	{
		struct gt_cx *c = &g->c[g->cx];
		uint32_t v;
		if (gt_readraw(g, c, x, fy, &v)) {
			p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
			return;
		}
		v = GT_READSRC(c) == GT_READB?
		    gt_read32(g->imgb[fy][x], g->cib[fy][x]) :
		    gt_read32(g->img[fy][x], g->cia[fy][x]);
		p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
	}
}

/*  The same for writing.  In colour map mode the colour banks get the low 12
    bits as an index, so that what lrectread() saved can be put back; z
    (zdraw()) gets all bits in either mode.  */
void dev_sgi_gt_writepixel(struct sgi_gt *g, int x, int y, const uint8_t *p)
{
	struct gt_cx *c = &g->c[g->cx];
	int fy = GT_YSIZE - 1 - y;
	uint8_t s[4];
	int i;

	if (c->pick || x < c->mx0 || x > c->mx1 || y < c->my0 || y > c->my1 ||
	    x < 0 || x >= GT_XSIZE || fy < 0 || fy >= GT_YSIZE)
		return;
	/*  lrectwrite() in the aux planes: the low 4 bits, as rectwrite().  */
	if (GT_AUX(c)) {
		dev_sgi_gt_writeindex(g, x, y, p[3]);
		return;
	}
	if (c->wid >= 0 && g->wid[fy][x] != c->wid)
		return;
	if (c->cimode && (c->reg_a & 3)) {
		uint32_t reg_a = c->reg_a;
		c->reg_a &= ~4;
		dev_sgi_gt_writeindex(g, x, y, (p[2] << 8 | p[3]) &
		    (GT_CMAPSIZE - 1));
		c->reg_a = reg_a;
	}
	s[0] = p[3]; s[1] = p[2]; s[2] = p[1]; s[3] = p[0];
	if (c->reg_5 & GT_BLEND_ON)
		gt_blend(g, c, x, fy, s);
	for (i = 0; i < 2; i++) {
		uint8_t *e = i? g->imgb[fy][x] : g->img[fy][x];
		int k;
		if (c->cimode || !(c->reg_a & (1 << i)))
			continue;
		for (k = 0; k < 3; k++) {
			unsigned m = c->mask[k];
			e[k] = (e[k] & ~m) | (s[k] & m);
		}
		gt_ci_set(g, i? &g->cib[fy][x] : &g->cia[fy][x], GT_NOCI, fy);
	}
	if (c->reg_a & 4)
		gt_zput(g, c, x, fy, s[0] | s[1] << 8 | (uint32_t) s[2] << 16);
	gt_dirty(g, x, fy, x, fy);
}

/*  A colour index from a pixel DMA: drawn like a one-pixel span, with the
    writemask, but no pattern, shading or z.  It doesn't pass the GE, which
    multiplies the popup planes' colours by 4, and the GM doesn't either
    (_writerect_int() in gm.u): rectwrite() leaves it to the program.  */
void dev_sgi_gt_writeindex(struct sgi_gt *g, int x, int y, unsigned v)
{
	struct gt_cx *c = &g->c[g->cx];
	int ci = c->ci, cimode = c->cimode, pat_on = c->pat_on;
	int sh_on = c->sh_on, zon = c->zon;

	if (x < 0 || x >= GT_XSIZE || y < 0 || y >= GT_YSIZE)
		return;
	c->cimode = 1;
	c->pat_on = c->sh_on = c->zon = 0;
	c->ci = GT_AUX(c)? v >> c->auxsh : v;
	gt_span(g, c, x, x, y);
	c->ci = ci; c->cimode = cimode; c->pat_on = pat_on;
	c->sh_on = sh_on; c->zon = zon;
}

/*  A pixel of writepixels() or writeRGB(), 0x00BBGGRR or an index: which it
    is, only the program's colour mode says.  It goes "directly into the
    bitplanes" (writeRGB(3G)): through the writemask, but no blend (its
    alpha is 0).  */
void dev_sgi_gt_writeraw(struct sgi_gt *g, int x, int y, uint32_t v)
{
	struct gt_cx *c = &g->c[g->cx];
	uint32_t reg_5 = c->reg_5;
	uint8_t p[4];

	if (c->cimode || GT_AUX(c)) {
		dev_sgi_gt_writeindex(g, x, y, v);
		return;
	}
	p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
	c->reg_5 &= ~GT_BLEND_ON;
	dev_sgi_gt_writepixel(g, x, y, p);
	c->reg_5 = reg_5;
}

/*  The current context's matrix, as getmatrix() reads it, 16 words, and its
    normal matrix after it, 9 words.  */
void dev_sgi_gt_getmatrix(struct sgi_gt *g, uint32_t *m)
{
	struct gt_cx *c = &g->c[g->cx];
	int i;

	for (i = 0; i < 16; i++) {
		union { uint32_t u; float f; } x;
		x.f = c->m[i / 4][i % 4];
		m[i] = x.u;
	}
	for (i = 0; i < 9; i++) {
		union { uint32_t u; float f; } x;
		x.f = c->nm[i / 3][i % 3];
		m[16 + i] = x.u;
	}
}

/*  The current character position, as getcpos() reads it: screen
    coordinates, y from the bottom.  Returns 0 if it was clipped away.  */
int dev_sgi_gt_getcpos(struct sgi_gt *g, int *x, int *y)
{
	struct gt_cx *c = &g->c[g->cx];

	*x = (int) (c->cmovx + 0.5);
	*y = (int) (c->cmovy + 0.5);
	return !c->cmov_out;
}

/*
 *  What token 0x22 reads back (getcolor(), gRGBcolor(), getwritemask(),
 *  and libgl's drawmode() saving them): the colour, then the writemask,
 *  each as four halfwords: an index and three zeros, or r, g, b, a.
 */
void dev_sgi_gt_getstate(struct sgi_gt *g, uint16_t *h)
{
	struct gt_cx *c = &g->c[g->cx];

	memset(h, 0, 8 * sizeof(uint16_t));
	if (c->cimode) {
		/*  (The popup planes' values are times 4: libgl shifts
		    them back.)  */
		h[0] = c->ci << c->auxsh;
		h[4] = c->wmask << c->auxsh;
	} else {
		h[0] = c->cur[0]; h[1] = c->cur[1]; h[2] = c->cur[2];
		h[3] = c->alpha;
		h[4] = c->mask[0]; h[5] = c->mask[1]; h[6] = c->mask[2];
		h[7] = c->amask;
	}
}

/*  getgpos(): the current graphics position, transformed by the
    current matrix (x, y, z, w, floats).  */
void dev_sgi_gt_getgpos(struct sgi_gt *g, uint32_t *f)
{
	struct gt_cx *c = &g->c[g->cx];
	float v[4];
	int i;

	v[0] = c->lhx; v[1] = c->lhy; v[2] = c->lhz; v[3] = c->lhw;
	for (i = 0; i < 4; i++) {
		union { uint32_t u; float f; } x;
		x.f = v[i];
		f[i] = x.u;
	}
}

/*  GM command 0x11: the character position on the screen, y from the
    bottom.  */
void dev_sgi_gt_setcpos(struct sgi_gt *g, int x, int y)
{
	struct gt_cx *c = &g->c[g->cx];

	c->cmovx = x;
	c->cmovy = y;
	c->cmov_out = 0;
}

/*  readpixels(), writepixels() and the like move the character position
    past what they read or wrote.  */
void dev_sgi_gt_movecpos(struct sgi_gt *g, int dx)
{
	g->c[g->cx].cmovx += dx;
}

/*  The bank the current context reads, as pointers to a pixel's colour
    and index.  */
static int gt_readbank(struct sgi_gt *g, struct gt_cx *c, int x, int fy,
	uint8_t **e, uint16_t **ip)
{
	int b = GT_READSRC(c) == GT_READB;

	if (x < 0 || x >= GT_XSIZE || fy < 0 || fy >= GT_YSIZE)
		return 0;
	*e = b? g->imgb[fy][x] : g->img[fy][x];
	*ip = b? &g->cib[fy][x] : &g->cia[fy][x];
	return 1;
}

/*  A pixel for rectread() and readpixels() (its colour index; 0 where an
    RGB colour was drawn) or readRGB() (0xAABBGGRR, alpha 1.0; where an index
    was drawn, the index: see gt_read32()).  Of z, the
    16-bit reads get the low bits.  */
uint32_t dev_sgi_gt_readpix(struct sgi_gt *g, int x, int y, int rgb)
{
	uint8_t *e;
	uint16_t *ip;
	uint32_t v;

	if (!gt_readbank(g, &g->c[g->cx], x, GT_YSIZE - 1 - y, &e, &ip))
		return 0;
	if (gt_readraw(g, &g->c[g->cx], x, GT_YSIZE - 1 - y, &v))
		return rgb? v : v & 0xffff;
	if (rgb)
		return gt_read32(e, *ip);
	return *ip == GT_NOCI? 0 : *ip;
}

/*  The same for GM command 0xa, readpixels() and readRGB(), which can read
    the window IDs, too: gl_readscreen() does after it has set register 5's
    bit 0x200 (gl_dm_load(1000)).  The bank then stays what it was, so it
    doesn't count (inferred).  Pixel DMAs and rectcopy() heed the bit only
    with IRIX 5.3, whose libgl needs it for the first.  (So the GT may well
    do that with 3.3.2, too, but there nothing shows it.)  */
uint32_t dev_sgi_gt_readrow(struct sgi_gt *g, int x, int y, int rgb)
{
	if (GT_WIDS(&g->c[g->cx]) && x >= 0 && x < GT_XSIZE && y >= 0 &&
	    y < GT_YSIZE)
		return g->wid[GT_YSIZE - 1 - y][x];
	return dev_sgi_gt_readpix(g, x, y, rgb);
}

/*
 *  rectcopy() (GM command 9): w x h pixels from sx, sy to dx, dy, screen
 *  coordinates from the bottom, from the bank read to the banks drawn,
 *  through the screen mask, the window IDs and the writemasks.  The
 *  rectangles may overlap.  The bits are copied as they are (BUGS in
 *  rectcopy(3G)): z becomes a colour, or an index in a colour map program.
 *
 *  rectzoom(): each pixel becomes xz x yz pixels (libgl keeps both between
 *  1 and 256).  With down the rows go from the top one down, to dy + dh - 1
 *  and below: when a zoomed copy overlaps its source, libgl sends it in two
 *  parts, the lower rows up from dy, then the upper ones down from the top.
 */
void dev_sgi_gt_rectcopy(struct sgi_gt *g, int sx, int sy, int w, int h,
	int dx, int dy, int xz, int yz, int dh, int down)
{
	struct gt_cx *c = &g->c[g->cx];
	uint8_t *col, *e, s[4];
	uint16_t *ix, *ip, idx;
	uint32_t raw;
	int x, y, i, n, x0, x1, y0, y1, tx, ty;

	if (c->pick || w <= 0 || h <= 0 || w > GT_XSIZE || h > GT_YSIZE ||
	    xz <= 0 || yz <= 0)
		return;
	/*  Where it goes, inclusive, inside the screen mask.  (The products
	    of guest halfwords fit in an int: w, h <= 1280.)  */
	if (down)
		dy += dh - h * yz;
	x0 = dx; x1 = dx + w * xz - 1;
	y0 = dy; y1 = dy + h * yz - 1;
	if (x0 < c->mx0) x0 = c->mx0;
	if (y0 < c->my0) y0 = c->my0;
	if (x1 > c->mx1) x1 = c->mx1;
	if (y1 > c->my1) y1 = c->my1;
	if (x0 > x1 || y0 > y1)
		return;
	n = w * h;
	CHECK_ALLOCATION(col = (uint8_t *) malloc(n * 3));
	CHECK_ALLOCATION(ix = (uint16_t *) malloc(n * sizeof(uint16_t)));
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++) {
			i = y * w + x;
			if (gt_readbank(g, c, sx + x, GT_YSIZE - 1 - (sy + y),
			    &e, &ip)) {
				memcpy(col + 3 * i, e, 3);
				ix[i] = *ip;
				if (gt_readraw(g, c, sx + x,
				    GT_YSIZE - 1 - (sy + y), &raw)) {
					col[3 * i] = raw;
					col[3 * i + 1] = raw >> 8;
					col[3 * i + 2] = raw >> 16;
					ix[i] = GT_NOCI;
				}
			} else {
				memset(col + 3 * i, 0, 3);
				ix[i] = GT_NOCI;
			}
		}
	for (ty = y0; ty <= y1; ty++) {
		int fy = GT_YSIZE - 1 - ty;
		for (tx = x0; tx <= x1; tx++) {
			int b;
			i = (ty - dy) / yz * w + (tx - dx) / xz;
			if (GT_AUX(c)) {
				unsigned wm = (c->wmask << c->auxsh) & 0xf;
				if (!(c->reg_f & 0x10) || c->wid < 0 ||
				    g->wid[fy][tx] == c->wid)
					g->ovl[fy][tx] = (g->ovl[fy][tx] &
					    ~wm) | (col[3 * i] & wm);
				continue;
			}
			if (c->wid >= 0 && g->wid[fy][tx] != c->wid)
				continue;
			idx = ix[i];
			memcpy(s, col + 3 * i, 3);
			s[3] = 255;	/*  (no alpha planes)  */
			raw = idx != GT_NOCI? idx : s[0] | s[1] << 8 |
			    (uint32_t) s[2] << 16;
			if (GT_READSRC(c) == GT_READZ && c->cimode)
				idx = raw & (GT_CMAPSIZE - 1);
			if (idx == GT_NOCI && (c->reg_5 & GT_BLEND_ON)) {
				gt_blend(g, c, tx, fy, s);
				raw = s[0] | s[1] << 8 | (uint32_t) s[2] << 16;
			}
			if (c->reg_a & 4)
				gt_zput(g, c, tx, fy, raw);
			for (b = 0; b < 2; b++) {
				uint8_t *p = b? g->imgb[fy][tx] : g->img[fy][tx];
				uint16_t *q = b? &g->cib[fy][tx] : &g->cia[fy][tx];
				int k;
				if (!(c->reg_a & (1 << b)))
					continue;
				if (idx != GT_NOCI) {
					unsigned old = *q == GT_NOCI? 0 : *q;
					gt_ci_set(g, q, ((old & ~c->wmask) |
					    (idx & c->wmask)) &
					    (GT_CMAPSIZE - 1), fy);
					memcpy(p, g->cmap[*q], 3);
				} else {
					gt_ci_set(g, q, GT_NOCI, fy);
					for (k = 0; k < 3; k++)
						p[k] = (p[k] & ~c->mask[k]) |
						    (s[k] & c->mask[k]);
				}
			}
		}
		gt_dirty(g, x0, fy, x1, fy);
	}
	free(col);
	free(ix);
}

/*  A fill pattern (GM command 0xc), after two zeros, or none to stop.  libgl
    turns defpattern()'s rows, whose left pixel is bit 15, into columns, whose
    bottom pixel is bit 0: 16 of them, or for a 32 x 32 one four times 16, the
    lower left quarter, the lower right, the upper left, the upper right.  (It
    sends 64 x 64 ones as 256 halfwords.  The GT has none, says getgdesc().)  */
void dev_sgi_gt_pattern(struct sgi_gt *g, const uint16_t *a, int n)
{
	struct gt_cx *c = &g->c[g->cx];
	int i;

	c->pat_on = n >= 18;
	for (i = 0; i < 32 && c->pat_on; i++)
		if (n == 2 + 64)
			c->pat[i] = a[2 + i] | (uint32_t) a[2 + 32 + i] << 16;
		else
			c->pat[i] = a[2 + (i & 15)] * 0x10001U;
}

/*  GM commands 0x71 and 0x72 (5.3's X server, c2EnablePattern() and
    c2DisablePattern()): the last pattern on or off.  */
void dev_sgi_gt_pattern_on(struct sgi_gt *g, int on)
{
	g->c[g->cx].pat_on = on;
}

void dev_sgi_gt_scrmask(struct sgi_gt *g, int x0, int x1, int y0, int y1)
{
	struct gt_cx *c = &g->c[g->cx];

	y0 -= 0x400; y1 -= 0x400;
	c->mx0 = x0 < 0? 0 : x0;
	c->mx1 = x1 >= GT_XSIZE? GT_XSIZE - 1 : x1;
	c->my0 = y0 < 0? 0 : y0;
	c->my1 = y1 >= GT_YSIZE? GT_YSIZE - 1 : y1;
}

/*
 *  A bitmap at the character position (the GM's command 0x65, from
 *  charstr() and the like): its x and y offset from the position, the
 *  height, the number of 16-bit words in a row, how far it moves the
 *  position in x and y, then the rows from the bottom one, the leftmost
 *  pixel in the top bit.  (Offsets and moves are signed.)
 */
void dev_sgi_gt_bitmap(struct sgi_gt *g, const uint16_t *a, int n)
{
	struct gt_cx *c = &g->c[g->cx];
	int h, wpr, row, word, bit, x0, y0;

	if (n < 6)
		return;
	h = a[2]; wpr = a[3];
	if (h <= 0 || wpr <= 0)
		return;
	/*  Both are guest halfwords: bound them before h * wpr.  */
	if (h > GT_YSIZE || wpr > GT_XSIZE / 16 + 1 || 6 + h * wpr > n) {
		gt_warn("bitmap of %i rows of %i words, %i halfwords: "
		    "ignored", h, wpr, n);
		return;
	}
	if (c->cmov_out)
		return;
	if (!c->str)
		gt_string(c);
	gt_flat(c, c->cmovz, 1.0, c->strcol);
	/*  All of it has the z of the cmov().  */
	gt_zplane(c, 0.0, 0.0, c->cmovz, c->cmovz, c->cmovz);
	x0 = (int) (c->cmovx + 0.5) + (int16_t) a[0];
	y0 = (int) (c->cmovy + 0.5) + (int16_t) a[1];
	for (row = 0; row < h; row++) {
		int y = y0 + row;
		for (word = 0; word < wpr; word++) {
			uint16_t bits = a[6 + row * wpr + word];
			for (bit = 0; bit < 16; bit++)
				if (bits & (0x8000 >> bit)) {
					int x = x0 + word * 16 + bit;
					gt_span(g, c, x, x, y);
				}
		}
	}
	c->sh_on = c->zon = 0;
	c->cmovx += (int16_t) a[4];
	c->cmovy += (int16_t) a[5];
}

/*  The bank that the window shows: 0 is A, 1 is B.  */
static void gt_setdisp(struct sgi_gt *g, struct gt_cx *c, int d)
{
	if (c->wid < 0 || c->wid > 255 || g->disp[c->wid] == d)
		return;
	/*  (Each swap comes here: say only when another context than the
	    last one picks the bank.)  */
	if (g->disp_cx[c->wid] != g->cx + 1)
		debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i shows "
		    "WID %i's bank %c (before: context %i)", g->cx, c->wid,
		    d? 'B' : 'A', g->disp_cx[c->wid] - 1);
	g->disp_cx[c->wid] = g->cx + 1;
	g->disp[c->wid] = d;
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  swapbuffers() (GM function 0xa, from the kernel; also sent by gconfig()
    and for a new window): the new register 0xa, and the bank to show.  */
void dev_sgi_gt_swap(struct sgi_gt *g, uint32_t mode, int bank)
{
	struct gt_cx *c = &g->c[g->cx];

	c->reg_a = mode;
	gt_setdisp(g, c, bank);
}

/*  Clears a rectangle (screen coordinates from the bottom, inclusive) in
    the buffers that register 0xa says, in the current colour, z too
    (clear() with zdraw() on); or for zclear() and czclear(), z to their
    value.  */
static void gt_clear(struct sgi_gt *g, struct gt_cx *c, int x0, int y0,
	int x1, int y1)
{
	int x, y, zon = c->zon;
	uint32_t reg_a = c->reg_a;

	/*  The viewport comes from guest floats: keep the loops short.  */
	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > GT_XSIZE - 1) x1 = GT_XSIZE - 1;
	if (y1 > GT_YSIZE - 1) y1 = GT_YSIZE - 1;
	if (x0 > x1 || y0 > y1 || c->pick)
		return;
	if (c->wid < 0 && (c->reg_a & 7) &&
	    (x1 - x0 + 1) * (y1 - y0 + 1) > GT_XSIZE * GT_YSIZE / 2)
		debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i, with no "
		    "WID, clears %i,%i to %i,%i (register 0xa 0x%x)", g->cx,
		    x0, y0, x1, y1, (unsigned) c->reg_a);
	/*  (Not stopped by zwritemask(), register 0xa's bit 0x40: libgl sends
	    just 4 for zclear() and for czclear()'s z, whatever the mask.)  */
	if (c->clr_set && (c->reg_a & 4)) {
		for (y = y0; y <= y1; y++) {
			int fy = GT_YSIZE - 1 - y;
			if (y < c->my0 || y > c->my1)
				continue;
			for (x = x0 < c->mx0? c->mx0 : x0;
			    x <= x1 && x <= c->mx1; x++)
				if (c->wid < 0 || g->wid[fy][x] == c->wid)
					g->zbuf[fy][x] = c->clr & GT_ZMAX;
		}
		c->reg_a &= ~4;		/*  done  */
	}
	if ((c->reg_a & 7) || GT_AUX(c)) {
		uint32_t reg_5 = c->reg_5;
		c->zon = 0;
		/*  No blending.  For GM command 0xd libgl has already
		    turned it off (register 5's bits 14-16 are 5 or 0);
		    token 0x23 comes without that, but the guide's
		    examples clear to 0 (alpha 0) with
		    blendfunction(BF_SA, BF_MSA) on.  */
		c->reg_5 &= ~GT_BLEND_ON;
		c->filling = 1;
		for (y = y0; y <= y1; y++)
			gt_span(g, c, x0, x1, y);
		c->filling = 0;
		c->zon = zon;
		c->reg_5 = reg_5;
	}
	c->reg_a = reg_a;
}

/*  GM command 0x10, the value that zclear() and czclear() clear to, until
    the next clear(): the colour (0xAABBGGRR or an index), or z.  */
void dev_sgi_gt_clearvalue(struct sgi_gt *g, uint32_t value)
{
	struct gt_cx *c = &g->c[g->cx];

	c->clr = value;
	c->clr_set = 1;
}

/*
 *  GM command 0xd fills a rectangle: libgl's clear(), zclear() and
 *  czclear() send it for the part of the viewport inside the screen mask,
 *  x1 and y1 not included.  With 5 in register 5's bits 14-16 x1 counts
 *  blocks of 64 pixels from x0: libgl sends x0, x0 + 5 for 320 pixels.
 *  czclear() writes colour and z together if their values are the same,
 *  and otherwise one after the other.
 */
void dev_sgi_gt_clear(struct sgi_gt *g, int x0, int y0, int x1, int y1)
{
	struct gt_cx *c = &g->c[g->cx];

	if ((c->reg_5 & 0x1c000) == 0x14000)
		x1 = x0 + (x1 - x0) * 64;
	gt_clearrect(g, c, x0, y0, x1, y1);
}

static void gt_clearrect(struct sgi_gt *g, struct gt_cx *c, int x0, int y0,
	int x1, int y1)
{
	struct gt_cx old = *c;

	if (c->clr_set) {
		/*  Writemask and pattern don't matter.  */
		c->cimode = !(c->reg_0 >> 24);
		c->ci = c->clr & (GT_CMAPSIZE - 1);
		c->cur[0] = c->clr; c->cur[1] = c->clr >> 8;
		c->cur[2] = c->clr >> 16;
		c->mask[0] = c->mask[1] = c->mask[2] = 0xff;
		c->wmask = GT_CMAPSIZE - 1;
		c->pat_on = 0;
	}
	c->sh_on = 0;
	gt_clear(g, c, x0, y0, x1 - 1, y1 - 1);
	*c = old;
}

/*  A raster register (the GM's command 0x16).  */
void dev_sgi_gt_register(struct sgi_gt *g, int reg, uint32_t value)
{
	struct gt_cx *c = &g->c[g->cx];

	switch (reg) {
	case 0xa:
		if (value == 0xffffffff)	/*  the first of each pair  */
			break;
		c->reg_a = value;
		if (value & 2)
			c->dbl = 1;
		break;
	case 0:
		c->reg_0 = value;
		/*  The planes that are written: 5.3's X server sets them only
		    here, not with tokens 0x7a and 0x7b.  */
		if (g->rel53) {
			int i;
			c->wmask = value & (GT_CMAPSIZE - 1);
			for (i = 0; i < 3; i++)
				c->mask[i] = value >> (8 * i);
		}
		break;
	case 0xf: c->reg_f = value; break;
	case 5: c->reg_5 = value; break;
	}
}

/*  GM command 7, the mode: 0x20000 is zbuffer() in RGB programs.  (Not
    raster register 7, GM command 0x16, which is something else.)  */
void dev_sgi_gt_mode(struct sgi_gt *g, uint32_t value)
{
	g->c[g->cx].reg_7 = value;
}

/*  GM command 8: a GM variable for the context.  */
void dev_sgi_gt_variable(struct sgi_gt *g, int var, uint32_t value)
{
	struct gt_cx *c = &g->c[g->cx];

	switch (var) {
	case 0xfa1:		/*  0: pick(), gselect() or feedback() is on  */
		c->pick = value == 0;
		break;
	case 0xfa5:		/*  0: a polygon is bbox2()'s box  */
		c->bbox = value == 0;
		break;
	case 0xfa2:		/*  zsource(): 0 is ZSRC_DEPTH  */
		c->zsrc_depth = value == 0;
		break;
	case 0xfa6:		/*  lsrepeat(), less 1  */
		c->lsrep = (value & 0xff) + 1;
		break;
	case 0xfa3:		/*  see gt_aaline()  */
		c->aaline_ci = value == 0;
		break;
	case 0xfaa:		/*  setlinestyle(): the pattern  */
		c->ls = value & 0xffff;
		break;
	case 0xfa7:		/*  linewidth(): 0 for 1, else 2 and more  */
		c->lw = value < 2? 1 : value > GT_MAXLW? GT_MAXLW : (int) value;
		break;
	}
}

/*
 *  pick(), gselect() and the name stack, as in the GM's microcode
 *  (passthru() and ret_namestack() in gm.u): while GM variable 0xfa1 is 0
 *  the polygon processor draws nothing but says when something reached
 *  it, and the GM notes a hit.  The next GM function that changes the
 *  names, or ends picking, first writes the names there were then, after
 *  their number; so several hits in between make one record.
 */
void dev_sgi_gt_names(struct sgi_gt *g, int fn, unsigned name)
{
	struct gt_cx *c = &g->c[g->cx];
	int i;

	debugmsg(g->subsys, "", VERBOSITY_DEBUG, "context %i: function "
	    "0x%x %u, %s%s, %i names, %i halfwords of hits", (int) g->cx, fn,
	    name, c->pick? "picking" : "not picking", c->hit? ", a hit" : "",
	    c->nnames, c->nhits);
	if (fn == GT_FN_FEEDBACK) {
		c->feedback = 1;
		return;
	}
	/*  passthrough(): only in feedback, the value and 7 halfwords that
	    are whatever the GM's buffer held (here 0).  */
	if (fn == GT_FN_PASSTHROUGH) {
		if (c->feedback) {
			gt_fb_put(c, FB_PASSTHROUGH);
			gt_fb_put(c, 8);
			gt_fb_put(c, name & 0xffff);
			for (i = 0; i < 7; i++)
				gt_fb_put(c, 0);
		}
		return;
	}
	if (c->hit && !c->feedback)
		for (i = -1; i < c->nnames && c->nhits < GT_MAXHITS; i++)
			c->hits[c->nhits++] = i < 0? c->nnames : c->names[i];
	c->hit = 0;

	switch (fn) {
	case GT_FN_INITNAMES:
		c->nnames = 0;
		break;
	case GT_FN_LOADNAME:
		if (c->nnames > 0)
			c->nnames --;
		/*  (An empty stack gets the name, too.)  */
		/*  FALLTHROUGH  */
	case GT_FN_PUSHNAME:
		if (c->nnames < GT_MAXNAMES)
			c->names[c->nnames++] = name;
		break;
	case GT_FN_POPNAME:
		if (c->nnames > 0)
			c->nnames --;
		break;
	case GT_FN_ENDPICK:
		c->feedback = 0;
		break;
	}
}

/*  bbox2()'s box, see gt_bbox(): GM function 0x44 starts it, with h NULL;
    0x45 takes the halfwords, up to max.  */
int dev_sgi_gt_box(struct sgi_gt *g, uint16_t *h, int max)
{
	struct gt_cx *c = &g->c[g->cx];
	int n = c->nbox < max? c->nbox : max;

	if (h != NULL)
		memcpy(h, c->box, n * sizeof(h[0]));
	c->nbox = 0;
	return n;
}

/*  Takes up to max bytes of context cx's records (big-endian) into p;
    *left says how many more there are.  */
int dev_sgi_gt_takehits(struct sgi_gt *g, int cx, uint8_t *p, int max, int *left)
{
	struct gt_cx *c = &g->c[cx];
	int i, n = c->nhits < max / 2? c->nhits : max / 2;

	for (i = 0; i < n; i++) {
		p[2 * i] = c->hits[i] >> 8;
		p[2 * i + 1] = c->hits[i];
	}
	c->nhits -= n;
	memmove(c->hits, c->hits + n, c->nhits * sizeof(c->hits[0]));
	*left = 2 * c->nhits;
	return 2 * n;
}

/*  gmloadwid(): context cx draws only where the WID is wid.  (Not
    always the current context: the window manager sends it for a
    context that gl_loadstate() has just given a state.)  */
void dev_sgi_gt_loadwid(struct sgi_gt *g, int cx, int wid)
{
	if (cx < 0 || cx >= GT_NCX)
		return;
	debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i gets WID %i "
	    "(from context %i)", cx, wid, g->cx);
	g->c[cx].wid = wid;
	gt_setauxmode(g, &g->c[cx]);
}

/*
 *  The window manager moves a GL program to another context (seen for
 *  Flip: 0xc7 3, gl_destroycontext(3), gl_loadstate() into 4, then
 *  gl_expandcontext()): gl_storestate() reads the old context's state
 *  (token 0xc7, see dev_sgi_gm.c), then gl_loadstate() gives it to the
 *  new one and loads its WID.  What the GM hands out as the state is
 *  its own business; here it is a copy of the context, kept until the
 *  load.
 */
uint32_t dev_sgi_gt_storecx(struct sgi_gt *g, int cx)
{
	if (cx < 0 || cx >= GT_NCX)
		return 0;
	g->saved[cx] = g->c[cx];
	g->saved_ok[cx] = 1;
	g->saved_gen[cx] = ++g->gen;
	return g->gen;
}

/*  Context cx gets the state saved from context from, if the record's
    generation gen is still that state's.  from < 0: a record that is
    not ours or is cut short.  A state that can't be loaded leaves cx
    as a new context, not with what its last program left.  */
void dev_sgi_gt_loadcx(struct sgi_gt *g, int cx, int from, uint32_t gen)
{
	const char *why = NULL;

	if (cx < 0 || cx >= GT_NCX)
		return;
	if (from < 0 || from >= GT_NCX)
		why = "not our record";
	else if (!g->saved_ok[from])
		why = "nothing saved";
	else if (g->saved_gen[from] != gen)
		why = "an old record";
	if (why != NULL) {
		debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i's state "
		    "from context %i (generation %u): %s, reset", cx, from,
		    (unsigned) gen, why);
		gt_reset_cx(&g->c[cx]);
		/*  Its program has opened its window long ago, and won't ask
		    for the aux planes again: without them menus would be
		    hidden there.  */
		g->c[cx].auxmode = GT_AUXALL;
		return;
	}
	debugmsg(g->subsys, "", VERBOSITY_INFO, "context %i gets context "
	    "%i's state (generation %u)", cx, from, (unsigned) gen);
	g->c[cx] = g->saved[from];
	g->c[cx].wid = -1;		/*  gmloadwid() follows  */
	g->c[cx].clr_pend = 0;
}

/*  The same for IRIX 5.3, whose kernel itself takes contexts away from
    programs and gives them back when there are more than 16: a copy of
    context cx, and back.  */
size_t dev_sgi_gt_cxsize(void)
{
	return sizeof(struct gt_cx);
}

void dev_sgi_gt_copycx(struct sgi_gt *g, int cx, void *buf, int load)
{
	if (load)
		memcpy(&g->c[cx], buf, sizeof(struct gt_cx));
	else
		memcpy(buf, &g->c[cx], sizeof(struct gt_cx));
}

/*  mapcolor(), from the GM command that carries it.  */
void dev_sgi_gt_mapcolor(struct sgi_gt *g, uint32_t index, uint32_t abgr)
{
	uint8_t *e = g->cmap[index % GT_CMAPSIZE];
	int i;

	if (e[0] == (abgr & 0xff) && e[1] == ((abgr >> 8) & 0xff) &&
	    e[2] == ((abgr >> 16) & 0xff))
		return;
	e[0] = abgr; e[1] = abgr >> 8; e[2] = abgr >> 16;
	index %= GT_CMAPSIZE;
	/*  In multimap() mode pixels don't hold the whole index.  */
	for (i = 0; i < 256; i++)
		if (g->smallmap[i] == (0x10 | index >> 8)) {
			g->dx0 = g->dy0 = 0;
			g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
			break;
		}
	/*  No pixel holds it: nothing to repaint.  */
	if (g->ci_count[index] == 0)
		return;
	if (!g->cmap_dirty || g->ci_y0[index] < g->cmap_y0)
		g->cmap_y0 = g->ci_y0[index];
	if (!g->cmap_dirty || g->ci_y1[index] > g->cmap_y1)
		g->cmap_y1 = g->ci_y1[index];
	g->cmap_chg[index / 8] |= 1 << (index % 8);
	g->cmap_dirty = 1;
}

/*  After mapcolor(): the pixels drawn in the indices it changed take
    their new colours, in the rows where those indices may be.  */
static void gt_cmap_apply(struct sgi_gt *g)
{
	int x, y, b;

	for (b = 0; b < 2; b++)
		for (y = g->cmap_y0; y <= g->cmap_y1; y++) {
			uint16_t *ip = b? g->cib[y] : g->cia[y];
			uint8_t *p = b? g->imgb[y][0] : g->img[y][0];
			int x0 = -1, x1 = -1;
			for (x = 0; x < GT_XSIZE; x++, ip++, p += 3) {
				unsigned v = *ip;
				if (v == GT_NOCI ||
				    !(g->cmap_chg[v / 8] & (1 << (v % 8))))
					continue;
				memcpy(p, g->cmap[v], 3);
				if (x0 < 0) x0 = x;
				x1 = x;
			}
			if (x0 >= 0)
				gt_dirty(g, x0, y, x1, y);
		}
	memset(g->cmap_chg, 0, sizeof(g->cmap_chg));
	g->cmap_dirty = 0;
}

/*  Marks fb's area x0..x1, y0..y1 (from the top, inclusive) changed.  */
static void gt_fb_update(struct vfb_data *fb, int x0, int y0, int x1, int y1)
{
	if (fb->update_x1 == -1 || fb->update_x1 > x0)
		fb->update_x1 = x0;
	if (fb->update_x2 == -1 || fb->update_x2 < x1)
		fb->update_x2 = x1;
	if (fb->update_y1 == -1 || fb->update_y1 > y0)
		fb->update_y1 = y0;
	if (fb->update_y2 == -1 || fb->update_y2 < y1)
		fb->update_y2 = y1;
}

/*  A pixel in multimap() mode: the lower 8 bits of its index, in one of 16
    maps of 256 colours.  */
static void gt_multimap(struct sgi_gt *g, int x, int y, unsigned char *p)
{
	int id = g->wid[y][x];
	unsigned ci = g->disp[id]? g->cib[y][x] : g->cia[y][x];

	if (ci == GT_NOCI)
		memcpy(p, g->disp[id]? g->imgb[y][x] : g->img[y][x], 3);
	else
		memcpy(p, g->cmap[(g->smallmap[id] & 0xf) << 8 | (ci & 0xff)],
		    3);
}

/*  Copies the image to the framebuffer, x0..x1, y0..y1 (from the top).  */
static void gt_copy(struct sgi_gt *g, int x0, int y0, int x1, int y1)
{
	int y;

	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 >= GT_XSIZE) x1 = GT_XSIZE - 1;
	if (y1 >= GT_YSIZE) y1 = GT_YSIZE - 1;
	if (x0 > x1 || y0 > y1)
		return;
	for (y = y0; y <= y1; y++) {
		unsigned char *p = g->fb->framebuffer + (y * GT_XSIZE + x0) * 3;
		int x;
		if (g->blank) {
			memset(p, 0, (x1 - x0 + 1) * 3);
			continue;
		}
		for (x = x0; x <= x1; x++, p += 3) {
			int m = g->auxmode[g->wid[y][x]];
			int o = g->ovl[y][x] & ((m >> 3) & 0xf);
			if (o == 0 && (m & 0x80) && (g->ovl[y][x] & 3)) {
				/*  The underlay shows where the colour
				    planes are 0.  */
				int b = g->disp[g->wid[y][x]];
				uint8_t *e = b? g->imgb[y][x] : g->img[y][x];
				unsigned ci = b? g->cib[y][x] : g->cia[y][x];
				if (ci == GT_NOCI? !(e[0] | e[1] | e[2]) : !ci)
					o = g->ovl[y][x] & 3;
			}
			if (o != 0)
				memcpy(p, g->auxmap[o], 3);
			else if (g->smallmap[g->wid[y][x]])
				gt_multimap(g, x, y, p);
			else if (g->disp[g->wid[y][x]])
				memcpy(p, g->imgb[y][x], 3);
			else
				memcpy(p, g->img[y][x], 3);
			if (g->rel53) {
				p[0] = g->gamma[0][p[0]];
				p[1] = g->gamma[1][p[1]];
				p[2] = g->gamma[2][p[2]];
			}
		}
	}
	gt_fb_update(g->fb, x0, y0, x1, y1);
}

static void gt_draw_cursor(struct sgi_gt *g)
{
	int x0 = g->cur_x - GT_CURSOR / 2, y0 = g->cur_y - GT_CURSOR / 2;
	int x, y;

	if (g->blank)
		return;
	for (y = 0; y < GT_CURSOR; y++) {
		int fy = y0 + y;
		if (fy < 0 || fy >= GT_YSIZE)
			continue;
		for (x = 0; x < GT_CURSOR; x++) {
			int fx = x0 + x, v = g->cur[y][x];
			unsigned char *p;
			if (v == 0 || fx < 0 || fx >= GT_XSIZE)
				continue;
			p = g->fb->framebuffer + (fy * GT_XSIZE + fx) * 3;
			p[0] = g->curmap[v][0];
			p[1] = g->curmap[v][1];
			p[2] = g->curmap[v][2];
		}
	}
	g->cur_drawn = 1;
	g->cur_dx = x0; g->cur_dy = y0;
	gt_fb_update(g->fb, x0 < 0? 0 : x0, y0 < 0? 0 : y0,
	    x0 + GT_CURSOR - 1 >= GT_XSIZE? GT_XSIZE - 1 : x0 + GT_CURSOR - 1,
	    y0 + GT_CURSOR - 1 >= GT_YSIZE? GT_YSIZE - 1 : y0 + GT_CURSOR - 1);
}

/*
 *  Shows what changed: the image where it was drawn, and the cursor at
 *  (x, y), screen coordinates from the top.  The textport (dev_sgi_gm.c)
 *  owns the framebuffer while show is 0; becoming 1 shows all of it.
 */
void dev_sgi_gt_flush(struct sgi_gt *g, int show, int x, int y)
{
	int moved;

	if (!show) {
		g->shown = 0;
		g->cur_drawn = 0;
		return;
	}
	if (g->cmap_dirty)
		gt_cmap_apply(g);
	if (!g->shown) {
		g->shown = 1;
		g->dx0 = g->dy0 = 0;
		g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
	}

	if (x < 0) x = 0;
	if (x >= GT_XSIZE) x = GT_XSIZE - 1;
	if (y < 0) y = 0;
	if (y >= GT_YSIZE) y = GT_YSIZE - 1;
	moved = x != g->cur_x || y != g->cur_y;

	if (g->dx1 < 0 && !moved && (g->cur_drawn || !g->cur_loaded))
		return;

	/*  Take the cursor away, show the changes, then the cursor.  */
	if (g->cur_drawn)
		gt_copy(g, g->cur_dx, g->cur_dy, g->cur_dx + GT_CURSOR - 1,
		    g->cur_dy + GT_CURSOR - 1);
	g->cur_drawn = 0;
	if (g->dx1 >= 0)
		gt_copy(g, g->dx0, g->dy0, g->dx1, g->dy1);
	g->dx0 = g->dy0 = GT_XSIZE;
	g->dx1 = g->dy1 = -1;

	g->cur_x = x; g->cur_y = y;
	if (g->cur_loaded)
		gt_draw_cursor(g);
}

/*  A cursor's glyph (GM function 0x27): 64 rows of 4 words, two planes.  */
void dev_sgi_gt_loadcursor(struct sgi_gt *g, const uint16_t *a, int n)
{
	int x, y;

	if (a == NULL) {		/*  no cursor  */
		g->cur_loaded = 0;
		if (g->shown && g->cur_drawn)
			gt_copy(g, g->cur_dx, g->cur_dy, g->cur_dx +
			    GT_CURSOR - 1, g->cur_dy + GT_CURSOR - 1);
		g->cur_drawn = 0;
		return;
	}
	if (n < 512)
		return;
	for (y = 0; y < GT_CURSOR; y++)
		for (x = 0; x < GT_CURSOR; x++) {
			int w = y * 4 + x / 16, b = 0x8000 >> (x % 16);
			g->cur[y][x] = ((a[w] & b)? 1 : 0) |
			    ((a[256 + w] & b)? 2 : 0);
		}
	g->cur_loaded = 1;
	g->cur_drawn = 0;
	if (g->shown)
		gt_copy(g, g->cur_dx, g->cur_dy, g->cur_dx + GT_CURSOR - 1,
		    g->cur_dy + GT_CURSOR - 1);
}

/*  A window ID shows what its context's auxmode says.  */
static void gt_setauxmode(struct sgi_gt *g, struct gt_cx *c)
{
	if (c->wid < 0 || c->wid > 255 || g->auxmode[c->wid] == c->auxmode)
		return;
	g->auxmode[c->wid] = c->auxmode;
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  Which aux planes the current context's window shows (function 0x26).  */
void dev_sgi_gt_auxmode(struct sgi_gt *g, uint32_t mode)
{
	struct gt_cx *c = &g->c[g->cx];

	c->auxmode = mode & 0xff;
	gt_setauxmode(g, c);
}

/*
 *  IRIX 5.3's microcode runs, or not any more.  The tokens are those of
 *  3.3.2 but for:
 *
 *	0x23	doesn't clear, see above
 *	0x2d	the viewport's edges
 *	0x4a	colour indices or RGB
 *	0x79	scrmask()
 *	0x7c	to 0x7e: clear(), zclear(), czclear()
 *	0x9c	arguments of a GM command, x and y in the window
 *	0x9d	a line of pixels
 *	0x9e	the writemask again
 *	0xd5	where the window is
 *	0xd6	its ID
 *
 *  The mode of a window ID (GM functions 0x33 and 0x34) comes with the
 *  bank that it shows; the colours go through a gamma table.
 */
void dev_sgi_gt_rel53(struct sgi_gt *g, int on)
{
	int i;

	g->rel53 = on;
	memset(g->smallmap, 0, sizeof(g->smallmap));
	for (i = 0; i < 256; i++)
		g->gamma[0][i] = g->gamma[1][i] = g->gamma[2][i] = i;
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  _doxmapmode() in gm2_7.u: bits 0 and 1, how the colour planes are shown
    (1 indices, 0 RGB: here each pixel knows itself; 3 indices with multimap());
    2, bank B; 3 to 6, the aux planes; 7, the lower two of these are an
    underlay; 8 to 11, setmap()'s map.  */
void dev_sgi_gt_displaymode(struct sgi_gt *g, unsigned id, uint32_t mode)
{
	int bank = (mode & 4) != 0;
	int map = (mode & 3) == 3? 0x10 | ((mode >> 8) & 0xf) : 0;

	if (id > 255 || (g->auxmode[id] == (mode & 0xf8) &&
	    g->disp[id] == bank && g->smallmap[id] == map))
		return;
	g->smallmap[id] = map;
	g->auxmode[id] = mode & 0xf8;
	g->disp[id] = bank;
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  _setsmallmap() in gm2_7.u, for cyclemap(): another map for a window ID.
    (Without multimap() mode it isn't seen.)  */
void dev_sgi_gt_smallmap(struct sgi_gt *g, unsigned id, int map)
{
	if (id > 255 || g->smallmap[id] == 0 ||
	    g->smallmap[id] == (0x10 | (map & 0xf)))
		return;
	g->smallmap[id] = 0x10 | (map & 0xf);
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  Blanks the screen, or shows it again.  What is drawn is kept.  */
void dev_sgi_gt_blank(struct sgi_gt *g, int on)
{
	if (g->blank == on)
		return;
	g->blank = on;
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  gammaramp() (GM function 0x1d in 5.3).  */
void dev_sgi_gt_gamma(struct sgi_gt *g, const uint16_t *ramp)
{
	int i;

	for (i = 0; i < 3 * 256; i++)
		g->gamma[i >> 8][i & 255] = ramp[i];
	g->dx0 = g->dy0 = 0;
	g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
}

/*  An entry of the colour map, or of the aux planes' (GM function 9 in
    5.3), 0x00BBGGRR.  */
uint32_t dev_sgi_gt_getmap(struct sgi_gt *g, unsigned index, int aux)
{
	const uint8_t *e = aux? g->auxmap[index & 15] :
	    g->cmap[index % GT_CMAPSIZE];

	return e[0] | e[1] << 8 | (uint32_t) e[2] << 16;
}

/*  auxmapcolor() (GM function 0x14): an overlay colour.  */
void dev_sgi_gt_auxcolor(struct sgi_gt *g, uint32_t index, uint32_t abgr)
{
	uint8_t *e = g->auxmap[index & 15];

	e[0] = abgr; e[1] = abgr >> 8; e[2] = abgr >> 16;
	if (g->shown) {
		g->dx0 = g->dy0 = 0;
		g->dx1 = GT_XSIZE - 1; g->dy1 = GT_YSIZE - 1;
	}
}

/*  cursormapcolor() (GM function 0x19).  */
void dev_sgi_gt_cursorcolor(struct sgi_gt *g, uint32_t index, uint32_t abgr)
{
	uint8_t *e = g->curmap[index & 3];

	e[0] = abgr; e[1] = abgr >> 8; e[2] = abgr >> 16;
}
