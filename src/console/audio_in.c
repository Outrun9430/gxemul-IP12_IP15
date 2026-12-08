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
 *  Host audio input (see audio_in.h).
 *
 *  The emulated hardware asks for samples in emulated time, which the
 *  IP12 keeps close to the host's real time.  For the microphone, SDL's
 *  capture queue is kept near a target length: input starts once the
 *  target has filled, gives silence (and waits to refill) when it runs
 *  dry, and drops the oldest samples when it grows far past it.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "audio_in.h"

#ifdef	WITH_SDL
#define	SDL_MAIN_HANDLED
#include <SDL.h>
#endif

#define	IN_NONE		0
#define	IN_MIC		1
#define	IN_FILE		2

#define	STAGE_FRAMES	512


struct audio_in {
	int		mode;

	/*  WAV file, as stereo 16-bit frames  */
	int16_t		*wav;
	uint32_t	wav_frames;
	uint32_t	wav_pos;

	/*  Microphone  */
#ifdef	WITH_SDL
	SDL_AudioDeviceID dev;
#endif
	int		latency_ms;
	int		primed;
	int16_t		stage[STAGE_FRAMES * 2];
	int		stage_n, stage_i;

	/*  Resampling from src_rate  */
	int		src_rate;
	double		pos;
	int16_t		prev[2], cur[2];
};


static uint32_t get_le32(const unsigned char *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int get_le16(const unsigned char *p)
{
	return p[0] | (p[1] << 8);
}


/*  Loads a PCM WAV file.  Returns 0 on failure.  */
static int load_wav(struct audio_in *a, const char *fname)
{
	FILE *f = fopen(fname, "rb");
	unsigned char *d = NULL;
	long len;
	uint32_t off, fmt_off = 0, data_off = 0, data_len = 0, i;
	int channels, bits, rate, fmt;

	if (f == NULL) {
		perror(fname);
		return 0;
	}
	fseek(f, 0, SEEK_END);
	len = ftell(f);
	fseek(f, 0, SEEK_SET);
	if (len < 44 || (d = (unsigned char *) malloc(len)) == NULL ||
	    fread(d, 1, len, f) != (size_t) len) {
		fclose(f);
		free(d);
		fprintf(stderr, "[ audio in: %s: cannot read ]\n", fname);
		return 0;
	}
	fclose(f);

	if (memcmp(d, "RIFF", 4) != 0 || memcmp(d + 8, "WAVE", 4) != 0)
		goto bad;
	for (off = 12; off + 8 <= (uint32_t) len; ) {
		uint32_t clen = get_le32(d + off + 4);
		if (memcmp(d + off, "fmt ", 4) == 0 && clen >= 16)
			fmt_off = off + 8;
		if (memcmp(d + off, "data", 4) == 0) {
			data_off = off + 8;
			data_len = clen;
			if (data_off + data_len > (uint32_t) len)
				data_len = len - data_off;
		}
		off += 8 + clen + (clen & 1);
	}
	if (fmt_off == 0 || data_off == 0)
		goto bad;

	fmt = get_le16(d + fmt_off);
	channels = get_le16(d + fmt_off + 2);
	rate = get_le32(d + fmt_off + 4);
	bits = get_le16(d + fmt_off + 14);
	if ((fmt != 1 && fmt != 0xfffe) || channels < 1 || channels > 2 ||
	    (bits != 8 && bits != 16) || rate < 1000 || rate > 200000)
		goto bad;

	a->wav_frames = data_len / (channels * bits / 8);
	if (a->wav_frames == 0)
		goto bad;
	CHECK_ALLOCATION(a->wav = (int16_t *) malloc(a->wav_frames * 4));
	for (i = 0; i < a->wav_frames; i++) {
		int c;
		for (c = 0; c < 2; c++) {
			int ch = channels == 2? c : 0;
			const unsigned char *p = d + data_off +
			    (i * channels + ch) * (bits / 8);
			a->wav[i * 2 + c] = bits == 16? (int16_t) get_le16(p) :
			    (int16_t) ((p[0] - 128) << 8);
		}
	}
	a->src_rate = rate;
	free(d);
	fprintf(stderr, "[ audio in: %s, %d Hz, %d-bit, %s ]\n", fname, rate,
	    bits, channels == 2? "stereo" : "mono");
	return 1;

bad:
	free(d);
	fprintf(stderr, "[ audio in: %s: not a PCM WAV file (8 or 16-bit, "
	    "mono or stereo) ]\n", fname);
	return 0;
}


#ifdef	WITH_SDL
static int open_mic(struct audio_in *a)
{
	SDL_AudioSpec want, have;

	if (!SDL_WasInit(SDL_INIT_AUDIO) &&
	    SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
		fprintf(stderr, "[ audio in: SDL_InitSubSystem: %s ]\n",
		    SDL_GetError());
		return 0;
	}

	memset(&want, 0, sizeof(want));
	want.freq = 48000;
	want.format = AUDIO_S16SYS;
	want.channels = 2;
	want.samples = 512;
	want.callback = NULL;		/*  SDL_DequeueAudio  */

	a->dev = SDL_OpenAudioDevice(NULL, 1, &want, &have, 0);
	if (a->dev == 0) {
		fprintf(stderr, "[ audio in: cannot open the recording device:"
		    " %s ]\n", SDL_GetError());
		return 0;
	}
	a->src_rate = have.freq;
	SDL_PauseAudioDevice(a->dev, 0);
	fprintf(stderr, "[ audio in: recording from the host's default "
	    "recording device ]\n");
	return 1;
}

/*  Refills the staging buffer from the capture queue.  */
static void mic_refill(struct audio_in *a)
{
	uint32_t queued = SDL_GetQueuedAudioSize(a->dev);
	uint32_t target = (uint32_t)((int64_t) a->src_rate * 4 *
	    a->latency_ms / 1000);
	uint32_t got;

	a->stage_n = a->stage_i = 0;

	if (!a->primed) {
		if (queued < target)
			return;
		a->primed = 1;
	}

	/*  Far behind the host: drop the oldest samples.  */
	while (queued > target * 3) {
		uint32_t n = queued - target;
		if (n > sizeof(a->stage))
			n = sizeof(a->stage);
		n &= ~3;
		SDL_DequeueAudio(a->dev, a->stage, n);
		queued -= n;
	}

	got = SDL_DequeueAudio(a->dev, a->stage, sizeof(a->stage));
	a->stage_n = got / 4;
	if (a->stage_n == 0)
		a->primed = 0;		/*  ran dry: wait for the target  */
}
#endif


/*  The next frame at src_rate.  */
static void next_frame(struct audio_in *a, int16_t *fr)
{
	switch (a->mode) {
	case IN_FILE:
		fr[0] = a->wav[a->wav_pos * 2];
		fr[1] = a->wav[a->wav_pos * 2 + 1];
		if (++a->wav_pos >= a->wav_frames)
			a->wav_pos = 0;
		return;
#ifdef	WITH_SDL
	case IN_MIC:
		if (a->stage_i >= a->stage_n)
			mic_refill(a);
		if (a->stage_i < a->stage_n) {
			fr[0] = a->stage[a->stage_i * 2];
			fr[1] = a->stage[a->stage_i * 2 + 1];
			a->stage_i ++;
			return;
		}
		break;
#endif
	}
	fr[0] = fr[1] = 0;
}


struct audio_in *audio_in_new(void)
{
	struct audio_in *a;
	const char *s = getenv("GXEMUL_AUDIO_IN");
	int ok = 0;

	if (s == NULL || !s[0] || strcmp(s, "off") == 0 ||
	    strcmp(s, "0") == 0 || strcmp(s, "none") == 0)
		return NULL;

	CHECK_ALLOCATION(a = (struct audio_in *) malloc(sizeof(*a)));
	memset(a, 0, sizeof(*a));

	if (strcmp(s, "mic") == 0) {
		const char *l = getenv("GXEMUL_AUDIO_LATENCY");
		a->latency_ms = l != NULL? atoi(l) : 120;
		if (a->latency_ms < 20)
			a->latency_ms = 20;
#ifdef	WITH_SDL
		a->mode = IN_MIC;
		ok = open_mic(a);
#else
		fprintf(stderr, "[ audio in: built without SDL2, "
		    "no microphone ]\n");
#endif
	} else {
		a->mode = IN_FILE;
		ok = load_wav(a, s);
	}

	if (!ok) {
		free(a->wav);
		free(a);
		return NULL;
	}
	a->pos = 1.0;
	return a;
}


void audio_in_read(struct audio_in *a, int16_t *lr, int frames, int rate)
{
	double step;
	int i, c;

	if (a == NULL || rate <= 0) {
		memset(lr, 0, frames * 4);
		return;
	}

	/*  Linear interpolation between prev and cur.  */
	step = (double) a->src_rate / rate;
	for (i = 0; i < frames; i++) {
		while (a->pos >= 1.0) {
			a->prev[0] = a->cur[0];
			a->prev[1] = a->cur[1];
			next_frame(a, a->cur);
			a->pos -= 1.0;
		}
		for (c = 0; c < 2; c++)
			lr[i * 2 + c] = (int16_t)(a->prev[c] +
			    (a->cur[c] - a->prev[c]) * a->pos);
		a->pos += step;
	}
}
