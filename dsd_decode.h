/*
 *  DSF and DFF (DSDIFF) reader and DSD to PCM conversion.
 *
 *  This side only sees dsd2pcm, not GPAC, so it also builds natively, which is
 *  how it was checked against other decoders.
 */
#ifndef DSD_DECODE_H
#define DSD_DECODE_H

#include <stddef.h>
#include <stdint.h>

#define DSD_MAX_CHANNELS 6

/* Loudspeakers, in the order the channels come out. */
enum
{
	DSD_FRONT_LEFT = 1,
	DSD_FRONT_RIGHT = 2,
	DSD_FRONT_CENTER = 4,
	DSD_LFE = 8,
	DSD_SURROUND_LEFT = 16,
	DSD_SURROUND_RIGHT = 32,
};

enum
{
	DSD_OK = 0,
	DSD_ERR_MEMORY = -1,
	DSD_ERR_NOT_DSD = -2,
	DSD_ERR_HEADER = -3,
	DSD_ERR_DST = -4,
	DSD_ERR_LAYOUT = -5,
};

typedef struct
{
	const char *container; /* "DSF" or "DFF" */
	unsigned dsd_rate;     /* 1-bit samples per second and channel */
	unsigned sample_rate;  /* of the PCM output */
	unsigned channels;
	unsigned speakers;     /* DSD_* mask; 0 when the file does not say */
	int truncated;         /* the file is shorter than its header says */
	uint64_t frames;       /* PCM output */
} dsd_info;

typedef struct dsd_file dsd_file;

/* data must stay valid until dsd_close(). */
dsd_file *dsd_open(const unsigned char *data, size_t size, int *err);
const dsd_info *dsd_get_info(const dsd_file *f);

/* Writes up to max_frames interleaved frames; returns how many, 0 at the end. */
int dsd_decode(dsd_file *f, int16_t *out, int max_frames);
void dsd_close(dsd_file *f);

/* For checks: bytes per channel, and one byte of DSD, first bit in the most
 * significant position. Channels are in output order. */
size_t dsd_bytes(const dsd_file *f);
unsigned char dsd_byte(const dsd_file *f, unsigned channel, size_t index);

#endif
