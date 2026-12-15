/*
 *  DSF and DFF (DSDIFF) reader and DSD to PCM conversion.
 *
 *  DSD is one bit per sample at 64 times 44.1 kHz or more, with its
 *  quantisation noise pushed above the audible band. Going to PCM is a lowpass
 *  filter and a decimation, done here in two steps:
 *
 *  1. dsd2pcm (Sebastian Gesemann): 96 taps, one float per 8 bits, that is
 *     352.8 kHz for DSD64, flat up to 48 kHz;
 *  2. a Kaiser-windowed lowpass below, down to 88.2 kHz (96 kHz for the
 *     48 kHz family): flat to 0.3 times the output rate (26 kHz), 110 dB down
 *     from half of it on, so that nothing folds back.
 *
 *  Why 88.2 kHz: 44.1 kHz would need a steep filter right at the edge of the
 *  audible band, and the rates above carry little but the shaped noise.
 *
 *  Both filters have linear phase and their delay is taken out: output frame
 *  n is the sound at n / sample_rate, to a 64th of a frame. Full-scale
 *  modulation maps to full-scale PCM, so the 0 dB of an SACD (50%
 *  modulation) comes out at -6 dBFS and nothing clips.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <dsd2pcm.h>

#include "dsd_decode.h"

#define STAGE1_DELAY 5   /* dsd2pcm: 40.5 bits, in samples of 8 bits */
#define CHUNK 4096       /* stage 1 samples computed at a time */
#define SILENCE 0x69     /* the idle pattern dsd2pcm starts from */

struct dsd_file
{
	dsd_info info;
	const unsigned char *data;
	size_t bytes;        /* per channel */
	size_t block;        /* DSF: bytes of one channel in a row; DFF: 0 */
	int lsb_first;
	unsigned map[DSD_MAX_CHANNELS]; /* output channel -> channel in the file */

	dsd2pcm_ctx *ctx[DSD_MAX_CHANNELS];
	float *pcm[DSD_MAX_CHANNELS];   /* stage 1 output */
	size_t len, pos;     /* valid samples in pcm[], start of the next window */
	size_t in;           /* next byte to convert; runs past the end to flush */
	double *fir;
	int taps, decim;
	uint64_t done;
};

static uint32_t le32(const unsigned char *p)
{
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static uint64_t le64(const unsigned char *p)
{
	return le32(p) | (uint64_t)le32(p + 4) << 32;
}
static uint32_t be32(const unsigned char *p)
{
	return p[3] | (uint32_t)p[2] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[0] << 24;
}
static uint64_t be64(const unsigned char *p)
{
	return be32(p + 4) | (uint64_t)be32(p) << 32;
}

/* speakers[i]: the loudspeaker of channel i of the file. Orders the output the
 * way masks are, and gives up on the layout if one is unknown or repeated. */
static void set_layout(dsd_file *f, const unsigned *speakers)
{
	unsigned i, n = 0, bit, mask = 0;
	for (i = 0; i < f->info.channels; i++)
	{
		if (!speakers[i] || (mask & speakers[i]))
		{
			for (n = 0; n < f->info.channels; n++)
				f->map[n] = n;
			f->info.speakers = 0;
			return;
		}
		mask |= speakers[i];
	}
	for (bit = DSD_FRONT_LEFT; bit <= DSD_SURROUND_RIGHT; bit <<= 1)
		for (i = 0; i < f->info.channels; i++)
			if (speakers[i] == bit)
				f->map[n++] = i;
	f->info.speakers = mask;
}

static int open_dsf(dsd_file *f, const unsigned char *d, size_t size)
{
	enum { L = DSD_FRONT_LEFT, R = DSD_FRONT_RIGHT, C = DSD_FRONT_CENTER, W = DSD_LFE,
	       SL = DSD_SURROUND_LEFT, SR = DSD_SURROUND_RIGHT };
	/* by channel type, 1 to 7 */
	static const unsigned layouts[8][DSD_MAX_CHANNELS] = {
		{0}, {C}, {L, R}, {L, R, C}, {L, R, SL, SR}, {L, R, C, W}, {L, R, C, SL, SR}, {L, R, C, W, SL, SR}};
	static const unsigned counts[8] = {0, 1, 2, 3, 4, 4, 5, 6};
	static const unsigned none[DSD_MAX_CHANNELS] = {0};
	uint64_t fmt_at, fmt_size, samples, avail;
	uint32_t type, bits;

	if (size < 28 + 52 + 12)
		return DSD_ERR_HEADER;
	fmt_at = le64(d + 4);
	if (fmt_at < 28 || fmt_at > size - 52 - 12 || memcmp(d + fmt_at, "fmt ", 4))
		return DSD_ERR_HEADER;
	d += fmt_at;
	size -= (size_t)fmt_at;
	fmt_size = le64(d + 4);
	if (fmt_size < 52 || fmt_size > size - 12 || memcmp(d + fmt_size, "data", 4))
		return DSD_ERR_HEADER;
	if (le32(d + 16) != 0) /* format id: 0 is raw DSD, the only one defined */
		return DSD_ERR_HEADER;

	type = le32(d + 20);
	f->info.container = "DSF";
	f->info.channels = le32(d + 24);
	f->info.dsd_rate = le32(d + 28);
	bits = le32(d + 32);
	samples = le64(d + 36);
	f->block = le32(d + 44);
	if (!f->info.channels || !f->block || (bits != 1 && bits != 8))
		return DSD_ERR_HEADER;
	if (f->info.channels > DSD_MAX_CHANNELS)
		return DSD_ERR_LAYOUT;
	f->lsb_first = (bits == 1);
	set_layout(f, (type < 8 && counts[type] == f->info.channels) ? layouts[type] : none);

	f->data = d + fmt_size + 12;
	avail = (size - fmt_size - 12) / f->info.channels / f->block * f->block;
	f->bytes = (size_t)(samples / 8);
	if (samples / 8 > avail)
	{
		f->bytes = (size_t)avail;
		f->info.truncated = 1;
	}
	return DSD_OK;
}

static int open_dff(dsd_file *f, const unsigned char *d, size_t size)
{
	static const struct { char id[5]; unsigned speaker; } ids[] = {
		{"SLFT", DSD_FRONT_LEFT}, {"SRGT", DSD_FRONT_RIGHT}, {"MLFT", DSD_FRONT_LEFT}, {"MRGT", DSD_FRONT_RIGHT},
		{"C   ", DSD_FRONT_CENTER}, {"LFE ", DSD_LFE}, {"LS  ", DSD_SURROUND_LEFT}, {"RS  ", DSD_SURROUND_RIGHT}};
	unsigned speakers[DSD_MAX_CHANNELS] = {0};
	int dst = 0;
	size_t at = 16;

	f->info.container = "DFF";
	while (size - at >= 12)
	{
		const unsigned char *c = d + at;
		uint64_t len = be64(c + 4);
		size_t left = size - at - 12;

		if (!memcmp(c, "DSD ", 4))
		{
			if (!f->info.channels || !f->info.dsd_rate)
				return DSD_ERR_HEADER;
			if (len > left)
			{
				len = left;
				f->info.truncated = 1;
			}
			f->data = c + 12;
			f->bytes = (size_t)len / f->info.channels;
			set_layout(f, speakers);
			return DSD_OK;
		}
		if (!memcmp(c, "DST ", 4) || dst)
			return DSD_ERR_DST;
		if (len > left)
			return DSD_ERR_HEADER;

		if (!memcmp(c, "PROP", 4) && len >= 4 && !memcmp(c + 12, "SND ", 4))
		{
			size_t p = 4, end = (size_t)len;
			const unsigned char *b = c + 12;
			while (end - p >= 12)
			{
				uint64_t n = be64(b + p + 4);
				const unsigned char *v = b + p + 12;
				if (n > end - p - 12)
					return DSD_ERR_HEADER;
				if (!memcmp(b + p, "FS  ", 4) && n >= 4)
					f->info.dsd_rate = be32(v);
				else if (!memcmp(b + p, "CMPR", 4) && n >= 4)
					dst = memcmp(v, "DSD ", 4) != 0;
				else if (!memcmp(b + p, "CHNL", 4) && n >= 2)
				{
					unsigned i, k;
					f->info.channels = v[0] << 8 | v[1];
					if (f->info.channels > DSD_MAX_CHANNELS)
						return DSD_ERR_LAYOUT;
					if (!f->info.channels || n < 2 + 4 * (uint64_t)f->info.channels)
						return DSD_ERR_HEADER;
					for (i = 0; i < f->info.channels; i++)
						for (k = 0; k < sizeof(ids) / sizeof(*ids); k++)
							if (!memcmp(v + 2 + 4 * i, ids[k].id, 4))
								speakers[i] = ids[k].speaker;
					if (f->info.channels == 1)
						speakers[0] = DSD_FRONT_CENTER;
				}
				n += n & 1;
				if (n > end - p - 12)
					break;
				p += 12 + (size_t)n;
			}
		}
		len += len & 1;
		if (len > left)
			break;
		at += 12 + (size_t)len;
	}
	return DSD_ERR_HEADER;
}

static double bessel_i0(double x)
{
	double sum = 1, term = 1;
	int k;
	for (k = 1; k < 60; k++)
	{
		term *= (x / (2 * k)) * (x / (2 * k));
		sum += term;
	}
	return sum;
}

static int design(dsd_file *f)
{
	const double pi = 3.14159265358979323846, beta = 0.1102 * (110 - 8.7);
	double sum = 0;
	int i, half;

	/* 110 dB over a transition of 0.2 times the output rate */
	half = 18 * f->decim;
	f->taps = 2 * half + 1;
	f->fir = (double *)malloc(sizeof(double) * f->taps);
	if (!f->fir)
		return DSD_ERR_MEMORY;
	for (i = 0; i < f->taps; i++)
	{
		double t = i - half, r = t / half, fc = 2 * 0.4 / f->decim;
		f->fir[i] = (t ? sin(pi * fc * t) / (pi * t) : fc) * bessel_i0(beta * sqrt(1 - r * r)) / bessel_i0(beta);
		sum += f->fir[i];
	}
	for (i = 0; i < f->taps; i++)
		f->fir[i] /= sum;
	return DSD_OK;
}

/* Runs stage 1 over the next n bytes of every channel, silence past the end. */
static void stage1(dsd_file *f, size_t n, float *const *dst)
{
	static const unsigned char idle = SILENCE;
	unsigned ch;
	size_t k;
	for (k = 0; k < n;)
	{
		size_t run = n - k, in = f->in + k, limit;
		if (in >= f->bytes)
		{
			for (ch = 0; ch < f->info.channels; ch++)
				dsd2pcm_translate(f->ctx[ch], run, &idle, 0, 0, dst[ch] + k, 1);
			break;
		}
		limit = f->bytes - in;
		if (f->block && f->block - in % f->block < limit)
			limit = f->block - in % f->block;
		if (run > limit)
			run = limit;
		for (ch = 0; ch < f->info.channels; ch++)
		{
			const unsigned char *src = f->block
				? f->data + (in / f->block * f->info.channels + f->map[ch]) * f->block + in % f->block
				: f->data + in * f->info.channels + f->map[ch];
			dsd2pcm_translate(f->ctx[ch], run, src, f->block ? 1 : (ptrdiff_t)f->info.channels, f->lsb_first, dst[ch] + k, 1);
		}
		k += run;
	}
	f->in += n;
}

dsd_file *dsd_open(const unsigned char *data, size_t size, int *err)
{
	dsd_file *f;
	unsigned ch, rate;
	float skip[DSD_MAX_CHANNELS][STAGE1_DELAY], *skips[DSD_MAX_CHANNELS];

	f = (dsd_file *)calloc(1, sizeof(dsd_file));
	if (!f)
	{
		*err = DSD_ERR_MEMORY;
		return NULL;
	}
	if (size >= 16 && !memcmp(data, "DSD ", 4))
		*err = open_dsf(f, data, size);
	else if (size >= 16 && !memcmp(data, "FRM8", 4) && !memcmp(data + 12, "DSD ", 4))
		*err = open_dff(f, data, size);
	else
		*err = DSD_ERR_NOT_DSD;
	if (*err)
		goto fail;

	/* 64 to 1024 times 44.1 or 48 kHz */
	if (f->info.dsd_rate < 64 * 44100 || f->info.dsd_rate > 1024 * 48000 || f->info.dsd_rate % 64)
	{
		*err = DSD_ERR_HEADER;
		goto fail;
	}
	rate = f->info.dsd_rate / 8;
	for (f->decim = 4; rate / (2 * f->decim) >= 88200; f->decim *= 2)
		;
	f->info.sample_rate = rate / f->decim;
	f->info.frames = ((uint64_t)f->bytes + f->decim - 1) / f->decim;

	*err = design(f);
	if (*err)
		goto fail;
	*err = DSD_ERR_MEMORY;
	for (ch = 0; ch < f->info.channels; ch++)
	{
		f->ctx[ch] = dsd2pcm_init();
		f->pcm[ch] = (float *)calloc(f->taps + CHUNK, sizeof(float));
		if (!f->ctx[ch] || !f->pcm[ch])
			goto fail;
		skips[ch] = skip[ch];
	}
	/* the first window is centred on the first sample: half of it is the
	   silence before the sound, left at zero by calloc */
	f->len = f->taps / 2;
	stage1(f, STAGE1_DELAY, skips);
	*err = DSD_OK;
	return f;

fail:
	dsd_close(f);
	return NULL;
}

const dsd_info *dsd_get_info(const dsd_file *f)
{
	return &f->info;
}

int dsd_decode(dsd_file *f, int16_t *out, int max_frames)
{
	int n;
	unsigned ch;
	for (n = 0; n < max_frames && f->done < f->info.frames; n++, f->done++)
	{
		if (f->pos + f->taps > f->len)
		{
			float *dst[DSD_MAX_CHANNELS];
			size_t keep = f->pos < f->len ? f->len - f->pos : 0;
			for (ch = 0; ch < f->info.channels; ch++)
			{
				memmove(f->pcm[ch], f->pcm[ch] + f->pos, keep * sizeof(float));
				dst[ch] = f->pcm[ch] + keep;
			}
			stage1(f, CHUNK, dst);
			f->len = keep + CHUNK;
			f->pos = 0;
		}
		for (ch = 0; ch < f->info.channels; ch++)
		{
			const float *x = f->pcm[ch] + f->pos;
			double acc = 0;
			long v;
			int i;
			for (i = 0; i < f->taps; i++)
				acc += f->fir[i] * x[i];
			v = lrint(acc * 32768);
			*out++ = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
		}
		f->pos += f->decim;
	}
	return n;
}

void dsd_close(dsd_file *f)
{
	unsigned ch;
	if (!f)
		return;
	for (ch = 0; ch < DSD_MAX_CHANNELS; ch++)
	{
		if (f->ctx[ch])
			dsd2pcm_destroy(f->ctx[ch]);
		free(f->pcm[ch]);
	}
	free(f->fir);
	free(f);
}

size_t dsd_bytes(const dsd_file *f)
{
	return f->bytes;
}

unsigned char dsd_byte(const dsd_file *f, unsigned channel, size_t i)
{
	unsigned char b, r = 0;
	int k;
	channel = f->map[channel];
	if (!f->block)
		b = f->data[i * f->info.channels + channel];
	else
		b = f->data[(i / f->block * f->info.channels + channel) * f->block + i % f->block];
	if (!f->lsb_first)
		return b;
	for (k = 0; k < 8; k++)
		r |= ((b >> k) & 1) << (7 - k);
	return r;
}
