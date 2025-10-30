// MVE info: https://fallout.wiki/wiki/MVE_File_Format

#include "parse_video.h"
#include "parse_opcodes.h"
#include "parse_audio_pipewire.h"

#include <pipewire/log.h>

// Pipewire stuff
#include <spa/param/audio/format-utils.h>
#include <spa/utils/ringbuffer.h>
#include <pipewire/pipewire.h>

#define DEFAULT_RATE            (22050)
#define DEFAULT_CHANNELS        (2)
#define DEFAULT_VOLUME          (0.7f)
#define BUFFER_SIZE             (8*1024)
#define MIN_SIZE                (256)
#define MAX_SIZE                BUFFER_SIZE

struct pipewire_data {
    struct pw_thread_loop *thread_loop;
    struct pw_loop *loop;
    struct pw_stream *stream;
    int eventfd;
    bool running;

    struct spa_ringbuffer ring;
    int16_t buffer[BUFFER_SIZE * DEFAULT_CHANNELS];
};

//static int16_t samples[BUFFER_SIZE * DEFAULT_CHANNELS];

int delta_table_p[256] = {
        0,      1,      2,      3,      4,      5,      6,      7,      8,      9,     10,     11,     12,     13,     14,     15,
       16,     17,     18,     19,     20,     21,     22,     23,     24,     25,     26,     27,     28,     29,     30,     31,
       32,     33,     34,     35,     36,     37,     38,     39,     40,     41,     42,     43,     47,     51,     56,     61,
       66,     72,     79,     86,     94,    102,    112,    122,    133,    145,    158,    173,    189,    206,    225,    245,
      267,    292,    318,    348,    379,    414,    452,    493,    538,    587,    640,    699,    763,    832,    908,    991,
     1081,   1180,   1288,   1405,   1534,   1673,   1826,   1993,   2175,   2373,   2590,   2826,   3084,   3365,   3672,   4008,
     4373,   4772,   5208,   5683,   6202,   6767,   7385,   8059,   8794,   9597,  10472,  11428,  12471,  13609,  14851,  16206,
    17685,  19298,  21060,  22981,  25078,  27367,  29864,  32589, -29973, -26728, -23186, -19322, -15105, -10503,  -5481,     -1,
        1,      1,   5481,  10503,  15105,  19322,  23186,  26728,  29973, -32589, -29864, -27367, -25078, -22981, -21060, -19298,
   -17685, -16206, -14851, -13609, -12471, -11428, -10472,  -9597,  -8794,  -8059,  -7385,  -6767,  -6202,  -5683,  -5208,  -4772,
    -4373,  -4008,  -3672,  -3365,  -3084,  -2826,  -2590,  -2373,  -2175,  -1993,  -1826,  -1673,  -1534,  -1405,  -1288,  -1180,
    -1081,   -991,   -908,   -832,   -763,   -699,   -640,   -587,   -538,   -493,   -452,   -414,   -379,   -348,   -318,   -292,
     -267,   -245,   -225,   -206,   -189,   -173,   -158,   -145,   -133,   -122,   -112,   -102,    -94,    -86,    -79,    -72,
      -66,    -61,    -56,    -51,    -47,    -43,    -42,    -41,    -40,    -39,    -38,    -37,    -36,    -35,    -34,    -33,
      -32,    -31,    -30,    -29,    -28,    -27,    -26,    -25,    -24,    -23,    -22,    -21,    -20,    -19,    -18,    -17,
      -16,    -15,    -14,    -13,    -12,    -11,    -10,     -9,     -8,     -7,     -6,     -5,     -4,     -3,     -2,     -1
};

#pragma pack(push,1)
struct audio_frame {
    uint16_t index;
    uint16_t mask;
    uint16_t length;
    uint8_t data[];
};
#pragma pack(pop)


/* this can be called from any thread with a block of samples to write into
 * the ringbuffer. It will block until all data has been written */
static void pipewire_push_samples(void *userdata, int16_t *samples, uint32_t n_samples)
{
    struct pipewire_data *data = (pipewire_data *) userdata;
    int32_t filled;
    uint32_t index;
    uint32_t avail;
    uint32_t stride = sizeof(int16_t) * DEFAULT_CHANNELS;
    uint64_t count;
    int16_t *s = samples;

    while (n_samples > 0) {
        while (true) {
            filled = spa_ringbuffer_get_write_index(&data->ring, &index);
            /* we xrun, this can not happen because we never read more
             * than what there is in the ringbuffer and we never write more than
             * what is left */
            spa_assert(filled >= 0);
            spa_assert(filled <= BUFFER_SIZE);

            /* this is how much samples we can write */
            avail = BUFFER_SIZE - filled;
            if (avail > 0)
                break;

            /* no space.. block and wait for free space */
            spa_system_eventfd_read(data->loop->system, data->eventfd, &count);
        }
        if (avail > n_samples)
            avail = n_samples;

        spa_ringbuffer_write_data(&data->ring,
                                  data->buffer, BUFFER_SIZE * stride,
                                  (index % BUFFER_SIZE) * stride,
                                  s, avail * stride);

        s += avail * DEFAULT_CHANNELS;
        n_samples -= avail;

        /* and advance the ringbuffer */
        spa_ringbuffer_write_update(&data->ring, index + avail);
    }

}

/* our data processing function is in general:
 *
 *  struct pw_buffer *b;
 *  b = pw_stream_dequeue_buffer(stream);
 *
 *  .. generate stuff in the buffer ...
 *  In this case we read samples from a ringbuffer. The ringbuffer is
 *  filled up by another thread.
 *
 *  pw_stream_queue_buffer(stream, b);
 */
static void pipewire_on_process(void *userdata)
{
    struct pipewire_data *data = (pipewire_data *) userdata;
    struct pw_buffer *b;
    struct spa_buffer *buf;
    uint8_t *p;
    uint32_t index, to_read, to_silence;
    int32_t avail, n_frames, stride;

    if ((b = pw_stream_dequeue_buffer(data->stream)) == NULL) {
        pw_log_warn("out of buffers: %m");
        return;
    }

    buf = b->buffer;
    if ((p = (uint8_t *) buf->datas[0].data) == NULL)
        return;

    /* the amount of space in the ringbuffer and the read index */
    avail = spa_ringbuffer_get_read_index(&data->ring, &index);

    stride = sizeof(int16_t) * DEFAULT_CHANNELS;
    n_frames = buf->datas[0].maxsize / stride;
    if (b->requested)
        n_frames = SPA_MIN((int32_t)b->requested, n_frames);

    /* we can read if there is something available */
    to_read = avail > 0 ? SPA_MIN(avail, n_frames) : 0;
    /* and fill the remainder with silence */
    to_silence = n_frames - to_read;

    if (to_read > 0) {
        /* read data into the buffer */
        spa_ringbuffer_read_data(&data->ring,
                                 data->buffer, BUFFER_SIZE * stride,
                                 (index % BUFFER_SIZE) * stride,
                                 p, to_read * stride);
        /* update the read pointer */
        spa_ringbuffer_read_update(&data->ring, index + to_read);
    }
    if (to_silence > 0)
        /* set the rest of the buffer to silence */
        memset(SPA_PTROFF(p, to_read * stride, void), 0, to_silence * stride);

    buf->datas[0].chunk->offset = 0;
    buf->datas[0].chunk->stride = stride;
    buf->datas[0].chunk->size = n_frames * stride;

    pw_stream_queue_buffer(data->stream, b);

    /* signal the main thread to fill the ringbuffer, we can only do this, for
     * example when the available ringbuffer space falls below a certain
     * level. */
    spa_system_eventfd_write(data->loop->system, data->eventfd, 1);
}

static const struct pw_stream_events stream_events = {
    PW_VERSION_STREAM_EVENTS,
    .process = pipewire_on_process,
};

extern video video_buffer;
static struct pipewire_data data_global;

int pipewire_init(void)
{
#if 1
    // NOTE: Set some sane default values for testing
    //       Setting these dynamically is not implemented!
    video_buffer.audio_channels = 2;
    video_buffer.audio_rate     = 22050;
    video_buffer.audio_bits     = 16;
    video_buffer.audio_compress = 1;

    int fps = 15;
    int samples_per_frame = video_buffer.audio_rate / fps;
    video_buffer.audio_samples_per_frame = samples_per_frame;

    // NOTE: Static value copied from ALSA player side
    int buff_size = 88280;

    //allocate buffer
    if (!video_buffer.audio_buff) {
        video_buffer.audio_buff = (int16_t*) calloc(buff_size * sizeof(int16_t), 1);
    }

    video_buffer.audio_buff_size = buff_size;
#endif


    // Pipewire specific stuff starts here
    memset(&data_global, 0, sizeof(data_global));

    const struct spa_pod *params[1];
    uint8_t buffer[1024];
    struct pw_properties *props;
    struct spa_pod_builder b = SPA_POD_BUILDER_INIT(buffer, sizeof(buffer));

    //setenv("PIPEWIRE_DEBUG", "4", 1);  // must be before pw_init()
    pw_init(0, NULL);
    //pw_log_set_level(SPA_LOG_LEVEL_DEBUG);

    data_global.thread_loop = pw_thread_loop_new("audio-src", NULL);
    data_global.loop = pw_thread_loop_get_loop(data_global.thread_loop);
    data_global.running = true;

    pw_thread_loop_lock(data_global.thread_loop);
    //pw_loop_add_signal(data_global.loop, SIGINT, do_quit, &data_global);
    //pw_loop_add_signal(data_global.loop, SIGTERM, do_quit, &data_global);

    spa_ringbuffer_init(&data_global.ring);
    if ((data_global.eventfd = spa_system_eventfd_create(data_global.loop->system, SPA_FD_CLOEXEC)) < 0)
        return data_global.eventfd;

    pw_thread_loop_start(data_global.thread_loop);

    props = pw_properties_new(PW_KEY_MEDIA_TYPE, "Audio",
                              PW_KEY_MEDIA_CATEGORY, "Playback",
                              PW_KEY_MEDIA_ROLE, "Music",
                              NULL);

    data_global.stream = pw_stream_new_simple(
        data_global.loop,
        "audio-src-ring",
        props,
        &stream_events,
        &data_global);

    /* Make one parameter with the supported formats. The SPA_PARAM_EnumFormat
     * id means that this is a format enumeration (of 1 value). */
    struct spa_audio_info_raw spa_raw_thingie = {
        .format     = SPA_AUDIO_FORMAT_S16,
        .flags      = 0,
        .rate       = DEFAULT_RATE,
        .channels   = DEFAULT_CHANNELS,
        .position   = {}
    };

    params[0] = spa_format_audio_raw_build(&b, SPA_PARAM_EnumFormat, &spa_raw_thingie);

    /* Now connect this stream. We ask that our process function is
     * called in a realtime thread. */
    pw_stream_connect(data_global.stream,
                      PW_DIRECTION_OUTPUT,
                      PW_ID_ANY,
                      (pw_stream_flags) (PW_STREAM_FLAG_AUTOCONNECT |
                      PW_STREAM_FLAG_MAP_BUFFERS |
                      PW_STREAM_FLAG_RT_PROCESS),
                      params, 1);

    /* prefill the ringbuffer */
    // Do we need this?
    //int16_t empty_samples[BUFFER_SIZE * DEFAULT_CHANNELS] = {0};
    //pipewire_push_samples(&data_global, empty_samples, BUFFER_SIZE);

    pw_thread_loop_start(data_global.thread_loop);
    pw_thread_loop_unlock(data_global.thread_loop);

    return 0;
}

#if 0 // NOTE: Needs refactoring!
int pipewire_shutdown(void)
{
    pw_thread_loop_lock(data.thread_loop);
    pw_stream_destroy(data.stream);
    pw_thread_loop_unlock(data.thread_loop);
    pw_thread_loop_destroy(data.thread_loop);
    close(data.eventfd);
    pw_deinit();
}
#endif

void decompress_16_p(uint8_t* buff, int len)
{
    int16_t* buff_16 = (int16_t*)buff;
    int16_t* audio_buff = video_buffer.audio_buff;
    if (video_buffer.audio_channels == 1) {     //mono
        // int16_t last = buff_16[0];
        // for (int i = 0; i < len; i++)
        // {
        //     int16_t curr = delta_table_p[buff[i]] + last;
        //     audio_buff[i] = curr*video_buffer.audio_volume/8;
        //     last = curr;
        // }

        int16_t l_last = buff_16[0];
        int16_t r_last = buff_16[0];
        for (int i = 0; i < len; i++)
        {
            int idx   = i*2;
            int val_l = buff[i];
            // int val_r = buff[idx+1];
            int16_t l_curr = delta_table_p[val_l] + l_last;
            int16_t r_curr = delta_table_p[val_l] + r_last;

            audio_buff[idx +0] = l_curr *video_buffer.audio_volume; // /8;
            audio_buff[idx +1] = r_curr *video_buffer.audio_volume; // /8;

            l_last = l_curr;
            r_last = r_curr;
        }

    }
    if (video_buffer.audio_channels == 2) {     //stereo
        int16_t l_last = buff_16[0];
        int16_t r_last = buff_16[1];

        for (int i = 2; i < len/2; i++)
        {
            int idx   = i*2;
            int val_l = buff[idx+0];
            int val_r = buff[idx+1];
            int16_t l_curr = delta_table_p[val_l] + l_last;
            int16_t r_curr = delta_table_p[val_r] + r_last;

            audio_buff[idx +0] = l_curr *video_buffer.audio_volume; // /8;
            audio_buff[idx +1] = r_curr *video_buffer.audio_volume; // /8;

            l_last = l_curr;
            r_last = r_curr;
        }
    }

}

//stereo
void decompress_8_p(uint8_t* buff, int len)
{
    int8_t* audio_buff = (int8_t*)video_buffer.audio_buff;
    if (video_buffer.audio_channels == 1) {     //mono
        static int8_t last = buff[0];
        for (int i = 0; i < len; i++)
        {
            int8_t curr = delta_table_p[buff[i]] + last;
            audio_buff[i] = curr*video_buffer.audio_volume; // /8;
            last = curr;
        }
    }

    if (video_buffer.audio_channels == 2) {     //stereo
        static int8_t l_last = buff[0];
        static int8_t r_last = buff[1];
        for (int i = 2; i < len; i++)
        {
            int8_t l_curr = delta_table_p[buff[i*2 +0]] + l_last;
            int8_t r_curr = delta_table_p[buff[i*2 +1]] + r_last;

            audio_buff[i*2 +0] = (l_curr)*video_buffer.audio_volume; // /8;
            audio_buff[i*2 +1] = (r_curr)*video_buffer.audio_volume; // /8;

            l_last = l_curr;
            r_last = r_curr;
        }
    }

}

void pipewire_process_audio(uint8_t* buffer, opcodeinfo op)
{
    audio_frame* frame = (audio_frame*)buffer;
    //TODO: docs are wrong for frame.length
    //      actual input length is frame.length/(bytes per channel)
    //      actual output length is frame.length

    // video_buffer.audio_calc_rate += frame->length;
    if (video_buffer.audio_compress == 0) {
        // memcpy(video_buffer.audio_buff, frame->data, op.size-8);
        int8_t* audio_buff_8 = (int8_t*)video_buffer.audio_buff;
        if (video_buffer.audio_bits == 8) {
            if (video_buffer.audio_channels == 1) {
                for (int i = 0; i < op.size-8; i++)
                {
                    int8_t sample = frame->data[i];
                    audio_buff_8[i] = sample*video_buffer.audio_volume;
                }
            }
            if (video_buffer.audio_channels == 2) {
                for (int i = 0; i < (op.size-8)/2; i++)
                {
                    int8_t l_curr = frame->data[i*2 +0];
                    int8_t r_curr = frame->data[i*2 +1];
                    audio_buff_8[i*2 +0] = l_curr*video_buffer.audio_volume;
                    audio_buff_8[i*2 +1] = r_curr*video_buffer.audio_volume;
                }
            }
        }
        // for (int i = 0; i < op.size-8; i++)
        // {
        //     int16_t sample = *(int16_t*)frame->data[i];
        //     video_buffer.audio_buff[i] = sample*video_buffer.audio_volume/8;
        // }
    }

    // if (video_buffer.audio_compress == 1) {
    uint8_t decompress_buff[65536] = {0};
    memcpy(decompress_buff, frame->data, op.size-8);
    if (video_buffer.audio_bits == 8 ) {
        decompress_8_p(decompress_buff, op.size-8);
    }
    if (video_buffer.audio_bits == 16) {
        decompress_16_p(decompress_buff, op.size-8);
    }
    // }

    int len = frame->length / 4;  //total number of samples in this chunk
    int16_t* audio_buff = (int16_t*)video_buffer.audio_buff;

    fprintf(stderr, "audio_buff len: %d\n", len);
    pipewire_push_samples(&data_global, audio_buff, len);
}
