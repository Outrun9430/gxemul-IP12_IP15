/*
 *  Copyright (C) 2026  Anders Gavare and contributors.  All rights reserved.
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
 *  Host audio output (see audio_out.h).
 *
 *  The emulated hardware produces samples in emulated time, which the
 *  IP12 keeps close to the host's real time.  The SDL queue is kept near
 *  a target length: when it runs dry, playback waits for the target to
 *  fill again (rather than clicking on every short underrun), and when
 *  it grows far past it, samples are dropped.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "audio_out.h"

#ifdef	WITH_SDL
#define	SDL_MAIN_HANDLED
#include <SDL.h>
#endif


struct audio_out {
	int		enabled;

	/*  SDL  */
	int		sdl_ok;
#ifdef	WITH_SDL
	SDL_AudioDeviceID dev;
#endif
	int		rate;
	int		latency_ms;
	int		playing;

	/*  WAV capture  */
	FILE		*wav;
	int		wav_rate;
	uint32_t	wav_bytes;
	uint32_t	wav_since_flush;
	double		wav_pos;	/*  resampling: input position  */
	int16_t		wav_prev[2];	/*  the last input frame  */
};


static struct audio_out *all_outputs[4];


static void put_le32(unsigned char *p, uint32_t v)
{
	p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static void wav_header(struct audio_out *a)
{
	unsigned char h[44];

	memcpy(h, "RIFF", 4);
	put_le32(h + 4, 36 + a->wav_bytes);
	memcpy(h + 8, "WAVEfmt ", 8);
	put_le32(h + 16, 16);
	h[20] = 1; h[21] = 0;			/*  PCM  */
	h[22] = 2; h[23] = 0;			/*  stereo  */
	put_le32(h + 24, a->wav_rate);
	put_le32(h + 28, a->wav_rate * 4);
	h[32] = 4; h[33] = 0;
	h[34] = 16; h[35] = 0;
	memcpy(h + 36, "data", 4);
	put_le32(h + 40, a->wav_bytes);

	fseek(a->wav, 0, SEEK_SET);
	fwrite(h, 1, sizeof(h), a->wav);
	fseek(a->wav, 0, SEEK_END);
	fflush(a->wav);
}

static void audio_out_atexit(void)
{
	int i;
	for (i = 0; i < 4; i++)
		if (all_outputs[i] != NULL)
			audio_out_close(all_outputs[i]);
}


struct audio_out *audio_out_new(void)
{
	struct audio_out *a;
	const char *s;
	static int atexit_done = 0;
	int i;

	CHECK_ALLOCATION(a = (struct audio_out *) malloc(sizeof(*a)));
	memset(a, 0, sizeof(*a));

	s = getenv("GXEMUL_AUDIO");
	a->enabled = !(s != NULL && (strcmp(s, "off") == 0 ||
	    strcmp(s, "0") == 0 || strcmp(s, "none") == 0));

	s = getenv("GXEMUL_AUDIO_LATENCY");
	a->latency_ms = s != NULL? atoi(s) : 120;
	if (a->latency_ms < 20)
		a->latency_ms = 20;

	s = getenv("GXEMUL_WAV");
	if (s != NULL && s[0]) {
		a->wav = fopen(s, "w+b");
		if (a->wav == NULL)
			perror(s);
	}

	for (i = 0; i < 4; i++)
		if (all_outputs[i] == NULL) {
			all_outputs[i] = a;
			break;
		}
	if (!atexit_done) {
		atexit(audio_out_atexit);
		atexit_done = 1;
	}

	return a;
}


#ifdef	WITH_SDL
static void sdl_open(struct audio_out *a, int rate)
{
	SDL_AudioSpec want, have;

	if (a->dev != 0) {
		SDL_CloseAudioDevice(a->dev);
		a->dev = 0;
	}
	a->playing = 0;

	if (!SDL_WasInit(SDL_INIT_AUDIO) &&
	    SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
		fprintf(stderr, "[ audio: SDL_InitSubSystem: %s ]\n",
		    SDL_GetError());
		a->enabled = 0;
		return;
	}

	memset(&want, 0, sizeof(want));
	want.freq = rate;
	want.format = AUDIO_S16SYS;
	want.channels = 2;
	want.samples = 1024;
	want.callback = NULL;		/*  SDL_QueueAudio  */

	a->dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
	if (a->dev == 0) {
		fprintf(stderr, "[ audio: SDL_OpenAudioDevice: %s ]\n",
		    SDL_GetError());
		a->enabled = 0;
		return;
	}
	a->sdl_ok = 1;
}
#endif


void audio_out_write(struct audio_out *a, const int16_t *lr, int frames,
	int rate)
{
	if (frames <= 0 || rate <= 0)
		return;

	if (a->wav != NULL) {
		if (a->wav_rate == 0) {
			a->wav_rate = 48000;	/*  everything is resampled to it  */
			wav_header(a);
		}
		/*  Linear resampling to the file's rate:  */
		{
			double step = (double) rate / a->wav_rate;
			int maxout = (int)(frames / step) + 2, n = 0, k;
			unsigned char *buf = (unsigned char *) malloc(maxout * 4);
			if (buf != NULL) {
				/*  wav_pos is relative to wav_prev (= index -1).  */
				while (a->wav_pos < frames && n < maxout) {
					int i = (int) a->wav_pos;
					double f = a->wav_pos - i;
					for (k = 0; k < 2; k++) {
						int x0 = i == 0? a->wav_prev[k] :
						    lr[(i - 1) * 2 + k];
						int x1 = lr[i * 2 + k];
						int v = (int)(x0 + (x1 - x0) * f);
						buf[n*4 + k*2] = v;
						buf[n*4 + k*2 + 1] = (uint16_t)v >> 8;
					}
					n ++;
					a->wav_pos += step;
				}
				a->wav_pos -= frames;
				a->wav_prev[0] = lr[(frames - 1) * 2];
				a->wav_prev[1] = lr[(frames - 1) * 2 + 1];
				fwrite(buf, 1, n * 4, a->wav);
				free(buf);
			}
			a->wav_bytes += n * 4;
			a->wav_since_flush += n;
			if (a->wav_since_flush >= (uint32_t)a->wav_rate) {
				a->wav_since_flush = 0;
				wav_header(a);
			}
		}
	}

#ifdef	WITH_SDL
	if (!a->enabled)
		return;

	if (rate != a->rate) {
		a->rate = rate;
		sdl_open(a, rate);
	}
	if (a->dev == 0)
		return;

	{
		uint32_t queued = SDL_GetQueuedAudioSize(a->dev);
		uint32_t target = (uint32_t)((int64_t)rate * 4 *
		    a->latency_ms / 1000);

		if (queued > target * 3)
			return;			/*  far ahead: drop  */

		SDL_QueueAudio(a->dev, lr, frames * 4);
		queued += frames * 4;

		if (!a->playing && queued >= target) {
			SDL_PauseAudioDevice(a->dev, 0);
			a->playing = 1;
		} else if (a->playing && queued < (uint32_t)frames * 4) {
			/*  Ran dry: wait until the target fills again.  */
			SDL_PauseAudioDevice(a->dev, 1);
			a->playing = 0;
		}
	}
#endif
}


void audio_out_close(struct audio_out *a)
{
	int i;

	if (a->wav != NULL) {
		wav_header(a);
		fclose(a->wav);
		a->wav = NULL;
	}
#ifdef	WITH_SDL
	if (a->dev != 0) {
		SDL_CloseAudioDevice(a->dev);
		a->dev = 0;
	}
#endif
	for (i = 0; i < 4; i++)
		if (all_outputs[i] == a)
			all_outputs[i] = NULL;
}
