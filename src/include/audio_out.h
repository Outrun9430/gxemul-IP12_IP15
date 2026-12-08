#ifndef	AUDIO_OUT_H
#define	AUDIO_OUT_H

/*
 *  Host audio output for emulated sound hardware.
 *
 *  Samples go to the host's sound device through SDL2 (if GXemul was
 *  built with it), and/or to a WAV file.  Environment variables:
 *
 *	GXEMUL_AUDIO=off	no sound on the host
 *	GXEMUL_WAV=file.wav	also write everything played to a file
 *	GXEMUL_AUDIO_LATENCY=ms	target queue length (default 120)
 */

#include <stdint.h>

struct audio_out;

struct audio_out *audio_out_new(void);

/*  Interleaved signed 16-bit stereo frames at the given rate.  */
void audio_out_write(struct audio_out *a, const int16_t *lr, int frames,
	int rate);

/*  Finishes the WAV file (also done at exit).  */
void audio_out_close(struct audio_out *a);

#endif	/*  AUDIO_OUT_H  */
