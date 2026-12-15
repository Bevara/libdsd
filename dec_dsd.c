/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / DSD decoder filter, based on dsd2pcm by
 *  Sebastian Gesemann (BSD-2-Clause).
 *
 *  Direct Stream Digital, the 1-bit audio of Super Audio CD, in DSF and DFF
 *  (DSDIFF) files. The whole file arrives as one packet; dsd_decode.c reads
 *  the container and converts to 16-bit PCM at 88.2 or 96 kHz; this file only
 *  sees GPAC. DFF files compressed with DST are refused.
 *
 *  DSD files are large (21 MB a minute for DSD64 stereo), so the input packet
 *  is kept and converted about a second of sound per call: the PCM leaves as
 *  it is made instead of piling up.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>
#include <stdlib.h>

#include "dsd_decode.h"

typedef struct
{
	GF_FilterPid *ipid, *opid;
	dsd_file *file;
	u64 cts;
} GF_DSDDecCtx;

static void dsddec_close(GF_DSDDecCtx *ctx)
{
	if (ctx->file)
		dsd_close(ctx->file);
	ctx->file = NULL;
}

static GF_Err dsddec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_DSDDecCtx *ctx = (GF_DSDDecCtx *)gf_filter_get_udta(filter);
	if (is_remove)
	{
		dsddec_close(ctx);
		if (ctx->opid)
		{
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	ctx->ipid = pid;
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);

	if (!ctx->opid)
		ctx->opid = gf_filter_pid_new(filter);

	/* Everything the graph needs is set here, before any data has been read:
	   GPAC resolves the graph from these properties. Rate and channel count
	   are placeholders, corrected in process() once the header is read. */
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_AUDIO));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_RAW));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_AUDIO_FORMAT, &PROP_UINT(GF_AUDIO_FMT_S16));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_SAMPLE_RATE, &PROP_UINT(88200));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_TIMESCALE, &PROP_UINT(88200));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_NUM_CHANNELS, &PROP_UINT(2));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CHANNEL_LAYOUT, &PROP_LONGUINT(GF_AUDIO_CH_FRONT_LEFT | GF_AUDIO_CH_FRONT_RIGHT));
	return GF_OK;
}

static const char *dsddec_error(int err)
{
	switch (err)
	{
	case DSD_ERR_NOT_DSD: return "not a DSF or DFF file";
	case DSD_ERR_DST: return "DST-compressed DFF files are not supported";
	case DSD_ERR_LAYOUT: return "more than 6 channels";
	case DSD_ERR_MEMORY: return "out of memory";
	default: return "invalid or unsupported header";
	}
}

static u64 dsddec_layout(const dsd_info *info)
{
	static const u64 by_bit[6] = {GF_AUDIO_CH_FRONT_LEFT, GF_AUDIO_CH_FRONT_RIGHT, GF_AUDIO_CH_FRONT_CENTER,
	                              GF_AUDIO_CH_LFE, GF_AUDIO_CH_SURROUND_LEFT, GF_AUDIO_CH_SURROUND_RIGHT};
	u64 mask = 0;
	u32 i;
	for (i = 0; i < 6; i++)
		if (info->speakers & (1 << i))
			mask |= by_bit[i];
	return mask;
}

static GF_Err dsddec_open(GF_DSDDecCtx *ctx, const u8 *data, u32 size)
{
	int err = 0;
	u64 layout;
	const dsd_info *info;

	ctx->file = dsd_open(data, size, &err);
	if (!ctx->file)
	{
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[DSDDec] %s\n", dsddec_error(err)));
		if (err == DSD_ERR_MEMORY)
			return GF_OUT_OF_MEM;
		return (err == DSD_ERR_DST || err == DSD_ERR_LAYOUT) ? GF_NOT_SUPPORTED : GF_NON_COMPLIANT_BITSTREAM;
	}
	info = dsd_get_info(ctx->file);
	GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[DSDDec] %s, %u channel(s), 1 bit at %u Hz, to PCM at %u Hz\n",
	                                   info->container, info->channels, info->dsd_rate, info->sample_rate));
	if (info->truncated)
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[DSDDec] the file is truncated\n"));

	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_SAMPLE_RATE, &PROP_UINT(info->sample_rate));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_TIMESCALE, &PROP_UINT(info->sample_rate));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_NUM_CHANNELS, &PROP_UINT(info->channels));
	layout = dsddec_layout(info);
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CHANNEL_LAYOUT, layout ? &PROP_LONGUINT(layout) : NULL);
	ctx->cts = 0;
	return GF_OK;
}

static GF_Err dsddec_process(GF_Filter *filter)
{
	GF_FilterPacket *pck, *dst_pck;
	u8 *output;
	u32 frames, channels, rate;
	const dsd_info *info;
	GF_DSDDecCtx *ctx = (GF_DSDDecCtx *)gf_filter_get_udta(filter);

	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			gf_filter_pid_set_eos(ctx->opid);
			return GF_EOS;
		}
		return GF_OK;
	}
	if (!ctx->file)
	{
		u32 size;
		const u8 *data = gf_filter_pck_get_data(pck, &size);
		GF_Err e = (data && size) ? dsddec_open(ctx, data, size) : GF_IO_ERR;
		if (e)
		{
			gf_filter_pid_drop_packet(ctx->ipid);
			return e;
		}
	}

	info = dsd_get_info(ctx->file);
	channels = info->channels;
	rate = info->sample_rate;
	frames = (info->frames - ctx->cts > rate) ? rate : (u32)(info->frames - ctx->cts);
	if (frames)
	{
		dst_pck = gf_filter_pck_new_alloc(ctx->opid, frames * channels * 2, &output);
		if (!dst_pck)
			return GF_OUT_OF_MEM;
		dsd_decode(ctx->file, (int16_t *)output, (int)frames);
		gf_filter_pck_set_cts(dst_pck, ctx->cts);
		gf_filter_pck_set_duration(dst_pck, frames);
		gf_filter_pck_set_sap(dst_pck, GF_FILTER_SAP_1);
		gf_filter_pck_send(dst_pck);
		ctx->cts += frames;
	}
	if (ctx->cts < info->frames)
	{
		/* same input packet, next second */
		gf_filter_post_process_task(filter);
		return GF_OK;
	}

	dsddec_close(ctx);
	gf_filter_pid_drop_packet(ctx->ipid);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static void dsddec_finalize(GF_Filter *filter)
{
	dsddec_close((GF_DSDDecCtx *)gf_filter_get_udta(filter));
}

static const char *dsddec_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if (size >= 12 && !memcmp(data, "DSD \x1c\0\0\0\0\0\0\0", 12))
	{
		*score = GF_FPROBE_SUPPORTED;
		return "audio/x-dsf";
	}
	if (size >= 16 && !memcmp(data, "FRM8", 4) && !memcmp(data + 12, "DSD ", 4))
	{
		*score = GF_FPROBE_SUPPORTED;
		return "audio/x-dff";
	}
	return NULL;
}

static const GF_FilterCapability DSDDecCaps[] =
	{
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "dsf|dff"),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "audio/x-dsf|audio/dsf|audio/x-dff|audio/dff|audio/x-dsdiff"),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_AUDIO),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_RAW),
};

GF_FilterRegister DSDDecoderRegister = {
	.name = "dsddec",
	GF_FS_SET_DESCRIPTION("DSD decoder (DSF, DFF)")
		GF_FS_SET_HELP("This filter converts Direct Stream Digital audio, the 1-bit format of Super Audio CD, from DSF and DFF (DSDIFF) files to 16-bit PCM at 88.2 kHz (96 kHz for the rates of the 48 kHz family), with dsd2pcm and a second lowpass filter. DFF files compressed with DST are not supported.")
			.private_size = sizeof(GF_DSDDecCtx),
	SETCAPS(DSDDecCaps),
	.configure_pid = dsddec_configure_pid,
	.process = dsddec_process,
	.finalize = dsddec_finalize,
	.probe_data = dsddec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE dsddec_register(GF_FilterSession *session)
{
	return &DSDDecoderRegister;
}

#include "filter_register.h"
__attribute__((constructor))
void register_dsddec(void) {
    gf_filter_auto_register("dsddec", dsddec_register);
}
