/*
 *  Copyright (C) 2003-2021  Anders Gavare.  All rights reserved.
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
 *  Included from dev_fb.c.
 *
 *  FB_SCALEDOWN should be defined if d->vfb_scaledown > 1.
 */


#ifdef macro_put_pixel
#undef macro_put_pixel
#endif

/*  Combine the color into a 0x00RRGGBB pixel, and put it in the window:  */
#define macro_put_pixel							\
	if (x>=0 && x<d->win_xsize && y>=0 && y<d->win_ysize)		\
		d->fb_window->pixels[y * d->fb_window->xsize + x] =	\
		    ((r << 16) + (g << 8) + b) & 0xffffff;


void REDRAW(struct vfb_data *d, int addr, int len)
{
	int x, y, pixel, npixels;

#ifndef FB_SCALEDOWN

	/*  Which framebuffer pixel does addr correspond to?  */
	pixel = addr * 8 / d->bit_depth;
	y = pixel / d->xsize;
	x = pixel % d->xsize;

	/*  How many framebuffer pixels? (len doesn't include the last pixel)  */
	npixels = len * 8 / d->bit_depth;
	npixels += d->bit_depth >= 8 ? 1 : (8 / d->bit_depth);

	if (d->bit_depth < 8) {
		for (pixel=0; pixel<npixels; pixel++) {
			int c, r, g, b;
			size_t fb_addr = (y * d->xsize + x) * d->bit_depth;
			/*  fb_addr is now which _bit_ in the framebuffer  */

			c = d->framebuffer[fb_addr >> 3];
			fb_addr &= 7;

			/*  HPC is reverse:  */
			if (d->vfb_type == VFB_HPC || d->vfb_type == VFB_REVERSEBITS)
				fb_addr = 8 - d->bit_depth - fb_addr;

			c = (c >> fb_addr) & ((1<<d->bit_depth) - 1);
			/*  c <<= (8 - d->bit_depth);  */

			r = d->rgb_palette[c*3 + 0];
			g = d->rgb_palette[c*3 + 1];
			b = d->rgb_palette[c*3 + 2];

			macro_put_pixel;
			x++;
		}
	} else if (d->bit_depth == 8) {
		for (pixel=0; pixel<npixels; pixel++) {
			int c, r, g, b;
			size_t fb_addr = y * d->xsize + x;
			/*  fb_addr is now which byte in framebuffer  */

			c = d->framebuffer[fb_addr];
			r = d->rgb_palette[c*3 + 0];
			g = d->rgb_palette[c*3 + 1];
			b = d->rgb_palette[c*3 + 2];

			macro_put_pixel;
			x++;
		}
	} else if (d->bit_depth == 24) {
		/*
		 *  A row of r,g,b bytes.  This is most of the work when a
		 *  whole screen is redrawn, so it is done without looking at
		 *  the format and the window's edges for each pixel:  four
		 *  bytes at a time, which compilers make one load of.  The
		 *  last pixel has no byte after it.
		 */
		if (y < d->win_ysize && x < d->win_xsize) {
			const unsigned char *p = d->framebuffer +
			    (size_t) y * d->bytes_per_line + x * 3;
			uint32_t *out = d->fb_window->pixels +
			    (size_t) y * d->fb_window->xsize + x;

			if (npixels > d->win_xsize - x)
				npixels = d->win_xsize - x;
			for (pixel=0; pixel<npixels-1; pixel++, p+=3)
				out[pixel] = (((uint32_t) p[0] << 24) |
				    ((uint32_t) p[1] << 16) |
				    ((uint32_t) p[2] << 8) | p[3]) >> 8;
			out[pixel] = (p[0] << 16) | (p[1] << 8) | p[2];
		}
	} else {	/*  d->bit_depth > 8  */
		for (pixel=0; pixel<npixels; pixel++) {
			int r, g, b;
			size_t fb_addr = (y * d->xsize + x) * d->bit_depth;
			/*  fb_addr is now which byte in framebuffer  */

			/*  > 8 bits color.  */
			fb_addr >>= 3;
			switch (d->bit_depth) {
			case 24:
			case 32:
				r = d->framebuffer[fb_addr];
				g = d->framebuffer[fb_addr + 1];
				b = d->framebuffer[fb_addr + 2];
				break;
			case 16:
				if (d->vfb_type == VFB_HPC) {
					b = d->framebuffer[fb_addr] +
					    (d->framebuffer[fb_addr+1] << 8);

					if (d->color32k) {
						r = b >> 11;
						g = b >> 5;
						r = r & 31;
						g = (g & 31) * 2;
						b = b & 31;
					} else if (d->psp_15bit) {
						int tmp;
						r = (b >> 10) & 0x1f;
						g = (b >>  5) & 0x1f;
						b = b & 0x1f;
						g <<= 1;
						tmp = r; r = b; b = tmp;
					} else {
						r = (b >> 11) & 0x1f;
						g = (b >>  5) & 0x3f;
						b = b & 0x1f;
					}
				} else {
				    r = d->framebuffer[fb_addr] >> 3;
/*  HUH? TODO:  */
				    g = (d->framebuffer[fb_addr] << 5) +
				      (d->framebuffer[fb_addr + 1] >>5);
				    b = d->framebuffer[fb_addr + 1]&31;
				}

				r *= 8;
				g *= 4;
				b *= 8;
				break;
			default:
				r = g = b = random() & 255;
			}

			macro_put_pixel;
			x++;
		}
	}

#else	/*  FB_SCALEDOWN  */

	/*  scaledown > 1:  */
	int scaledown = d->vfb_scaledown;
	int scaledownXscaledown = scaledown * scaledown;

	/*  Which framebuffer pixel does addr correspond to?  */
	pixel = addr * 8 / d->bit_depth;
	y = pixel / d->xsize;
	x = pixel % d->xsize;

	/*  How many framebuffer pixels?  */
	npixels = len * 8 / d->bit_depth;

	/*  Which window pixel?  */
	x /= scaledown;
	y /= scaledown;

	/*  How many window pixels:  */
	npixels /= scaledown;
	if (npixels == 0)
		npixels = 1;

	if (d->bit_depth < 8) {
		for (pixel=0; pixel<npixels; pixel++) {
			int subx, suby, r, g, b;
			int64_t color_r = 0, color_g = 0, color_b = 0;
			for (suby=0; suby<scaledown; suby++)
			    for (subx=0; subx<scaledown; subx++) {
				int fb_x, fb_y, fb_addr, c;

				fb_x = x * scaledown + subx;
				fb_y = y * scaledown + suby;
				fb_addr = fb_y * d->xsize + fb_x;
				fb_addr = fb_addr * d->bit_depth;
				/*  fb_addr is now which _bit_ in
				    the framebuffer  */

				c = d->framebuffer[fb_addr >> 3];
				fb_addr &= 7;

				/*  HPC is reverse:  */
				if (d->vfb_type == VFB_HPC || d->vfb_type == VFB_REVERSEBITS)
					fb_addr = 8 - d->bit_depth - fb_addr;

				c = (c >> fb_addr) & ((1<<d->bit_depth) - 1);
				/*  c <<= (8 - d->bit_depth);  */

				r = d->rgb_palette[c*3 + 0];
				g = d->rgb_palette[c*3 + 1];
				b = d->rgb_palette[c*3 + 2];

				color_r += r;
				color_g += g;
				color_b += b;
			    }

			r = color_r / scaledownXscaledown;
			g = color_g / scaledownXscaledown;
			b = color_b / scaledownXscaledown;
			macro_put_pixel;
			x++;
		}
	} else if (d->bit_depth == 8) {
		for (pixel=0; pixel<npixels; pixel++) {
			int subx, suby, r, g, b;
			int64_t color_r = 0, color_g = 0, color_b = 0;
			for (suby=0; suby<scaledown; suby++)
			    for (subx=0; subx<scaledown; subx++) {
				int fb_x, fb_y, fb_addr, c;

				fb_x = x * scaledown + subx;
				fb_y = y * scaledown + suby;
				fb_addr = fb_y * d->xsize + fb_x;
				/*  fb_addr is which _byte_ in framebuffer  */
				c = d->framebuffer[fb_addr] * 3;
				r = d->rgb_palette[c + 0];
				g = d->rgb_palette[c + 1];
				b = d->rgb_palette[c + 2];
				color_r += r;
				color_g += g;
				color_b += b;
			    }

			r = color_r / scaledownXscaledown;
			g = color_g / scaledownXscaledown;
			b = color_b / scaledownXscaledown;
			macro_put_pixel;
			x++;
		}
	} else {
		/*  Generic > 8 bit bit-depth:  */
		for (pixel=0; pixel<npixels; pixel++) {
			int subx, suby, r, g, b;
			int64_t color_r = 0, color_g = 0, color_b = 0;
			for (suby=0; suby<scaledown; suby++)
			    for (subx=0; subx<scaledown; subx++) {
				int fb_x, fb_y, fb_addr;

				fb_x = x * scaledown + subx;
				fb_y = y * scaledown + suby;
				fb_addr = fb_y * d->xsize + fb_x;
				fb_addr = (fb_addr * d->bit_depth) >> 3;
				/*  fb_addr is which _byte_ in framebuffer  */

				/*  > 8 bits color.  */
				switch (d->bit_depth) {
				case 24:
				case 32:
					r = d->framebuffer[fb_addr];
					g = d->framebuffer[fb_addr + 1];
					b = d->framebuffer[fb_addr + 2];
					break;
				case 16:
					if (d->vfb_type == VFB_HPC) {
						b = d->framebuffer[fb_addr] +
						    (d->framebuffer[fb_addr+1] << 8);

						if (d->color32k) {
							r = b >> 11;
							g = b >> 5;
							r = r & 31;
							g = (g & 31) * 2;
							b = b & 31;
						} else if (d->psp_15bit) {
							int tmp;
							r = (b >> 10) & 0x1f;
							g = (b >>  5) & 0x1f;
							b = b & 0x1f;
							g <<= 1;
							tmp = r; r = b; b = tmp;
						} else {
							r = (b >> 11) & 0x1f;
							g = (b >>  5) & 0x3f;
							b = b & 0x1f;
						}
					} else {
					    r = d->framebuffer[fb_addr] >> 3;
/*  HUH? TODO:  */
					    g = (d->framebuffer[fb_addr] << 5) +
					      (d->framebuffer[fb_addr + 1] >>5);
					    b = d->framebuffer[fb_addr + 1]&31;
					}

					r *= 8;
					g *= 4;
					b *= 8;
					break;
				default:
					r = g = b = random() & 255;
				}
				color_r += r;
				color_g += g;
				color_b += b;
			    }
			r = color_r / scaledownXscaledown;
			g = color_g / scaledownXscaledown;
			b = color_b / scaledownXscaledown;
			macro_put_pixel;
			x++;
		}
	}
#endif	/*  FB_SCALEDOWN  */
}

