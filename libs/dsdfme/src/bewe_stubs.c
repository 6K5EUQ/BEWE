/* BEWE: dsd-fme 가 링크하던 외부 라이브러리(libsndfile·PulseAudio·ncurses) 대체.
 * bewe_dsd_run 설정(입력 99, 출력 null, ncurses off)에선 호출되지 않는다. */
#include "dsd.h"

const char GIT_TAG[] = "bewe-vendored";

SNDFILE* sf_open (const char* p, int m, SF_INFO* i) { (void)p; (void)m; (void)i; return NULL; }
SNDFILE* sf_open_fd (int fd, int m, SF_INFO* i, int c) { (void)fd; (void)m; (void)i; (void)c; return NULL; }
int sf_close (SNDFILE* f) { (void)f; return 0; }
sf_count_t sf_read_short (SNDFILE* f, short* p, sf_count_t n) { (void)f; (void)p; (void)n; return 0; }
sf_count_t sf_write_short (SNDFILE* f, const short* p, sf_count_t n) { (void)f; (void)p; return n; }
sf_count_t sf_read_float (SNDFILE* f, float* p, sf_count_t n) { (void)f; (void)p; (void)n; return 0; }
sf_count_t sf_write_float (SNDFILE* f, const float* p, sf_count_t n) { (void)f; (void)p; return n; }
sf_count_t sf_readf_short (SNDFILE* f, short* p, sf_count_t n) { (void)f; (void)p; (void)n; return 0; }
sf_count_t sf_writef_short (SNDFILE* f, const short* p, sf_count_t n) { (void)f; (void)p; return n; }
void sf_write_sync (SNDFILE* f) { (void)f; }
const char* sf_strerror (SNDFILE* f) { (void)f; return "sndfile unavailable"; }

pa_simple* pa_simple_new (const char* s, const char* n, pa_stream_direction_t d, const char* dev, const char* sn,
  const pa_sample_spec* ss, const pa_channel_map* m, const pa_buffer_attr* a, int* e)
{ (void)s; (void)n; (void)d; (void)dev; (void)sn; (void)ss; (void)m; (void)a; if (e) *e = -1; return NULL; }
void pa_simple_free (pa_simple* s) { (void)s; }
int pa_simple_write (pa_simple* s, const void* d, size_t b, int* e) { (void)s; (void)d; (void)b; (void)e; return 0; }
int pa_simple_read (pa_simple* s, void* d, size_t b, int* e) { (void)s; (void)d; (void)b; (void)e; return -1; }
int pa_simple_drain (pa_simple* s, int* e) { (void)s; (void)e; return 0; }
int pa_simple_flush (pa_simple* s, int* e) { (void)s; (void)e; return 0; }
pa_usec_t pa_simple_get_latency (pa_simple* s, int* e) { (void)s; (void)e; return 0; }
const char* pa_strerror (int e) { (void)e; return "pulseaudio unavailable"; }
int pulse_list () { return 0; }

void ncursesOpen (dsd_opts* o, dsd_state* s) { (void)o; (void)s; }
void ncursesClose (void) { }
void ncursesPrinter (dsd_opts* o, dsd_state* s) { (void)o; (void)s; }
