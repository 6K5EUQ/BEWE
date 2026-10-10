/* BEWE stub: PulseAudio 대체 (미사용 경로). */
#ifndef BEWE_STUB_PULSE_SIMPLE_H
#define BEWE_STUB_PULSE_SIMPLE_H
#include <stdint.h>
#include <stddef.h>
typedef enum { PA_SAMPLE_S16NE=3, PA_SAMPLE_FLOAT32NE=5 } pa_sample_format_t;
typedef struct pa_sample_spec { pa_sample_format_t format; uint32_t rate; uint8_t channels; } pa_sample_spec;
typedef struct pa_buffer_attr { uint32_t maxlength, tlength, prebuf, minreq, fragsize; } pa_buffer_attr;
typedef struct pa_channel_map { uint8_t channels; int map[32]; } pa_channel_map;
typedef enum { PA_STREAM_NODIRECTION=0, PA_STREAM_PLAYBACK=1, PA_STREAM_RECORD=2 } pa_stream_direction_t;
typedef struct pa_simple pa_simple;
typedef uint64_t pa_usec_t;
#ifdef __cplusplus
extern "C" {
#endif
pa_simple* pa_simple_new(const char* server, const char* name, pa_stream_direction_t dir, const char* dev,
    const char* stream_name, const pa_sample_spec* ss, const pa_channel_map* map, const pa_buffer_attr* attr, int* error);
void pa_simple_free(pa_simple* s);
int pa_simple_write(pa_simple* s, const void* data, size_t bytes, int* error);
int pa_simple_read(pa_simple* s, void* data, size_t bytes, int* error);
int pa_simple_drain(pa_simple* s, int* error);
int pa_simple_flush(pa_simple* s, int* error);
pa_usec_t pa_simple_get_latency(pa_simple* s, int* error);
#ifdef __cplusplus
}
#endif
#endif
