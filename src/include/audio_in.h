#ifndef	AUDIO_IN_H
#define	AUDIO_IN_H

/*
 *  Host audio input for emulated sound hardware.
 *
 *  Off unless asked for, so that the emulator never opens the host's
 *  microphone by itself.  Environment variable:
 *
 *	GXEMUL_AUDIO_IN=mic	the host's default recording device (SDL2)
 *	GXEMUL_AUDIO_IN=file.wav	a PCM WAV file (8/16-bit, mono or
 *				stereo, any rate), played in a loop
 *
 *  Without it (or if the device cannot be opened) the input is silence.
 */

#include <stdint.h>

struct audio_in;

/*  Returns NULL when there is no input; audio_in_read() accepts NULL.  */
struct audio_in *audio_in_new(void);

/*  Fills 'frames' interleaved signed 16-bit stereo frames at 'rate'.  */
void audio_in_read(struct audio_in *a, int16_t *lr, int frames, int rate);

#endif	/*  AUDIO_IN_H  */
