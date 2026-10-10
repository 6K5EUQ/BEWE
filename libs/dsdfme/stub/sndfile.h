/* BEWE stub: libsndfile 대체 (dsd-fme 벤더링용). BEWE 구동 모드에선 파일 I/O 미사용 → 전부 no-op. */
#ifndef BEWE_STUB_SNDFILE_H
#define BEWE_STUB_SNDFILE_H
#include <stdint.h>
typedef int64_t sf_count_t;
typedef struct SNDFILE_tag SNDFILE;
typedef struct SF_INFO { sf_count_t frames; int samplerate; int channels; int format; int sections; int seekable; } SF_INFO;
enum { SF_FORMAT_WAV=0x010000, SF_FORMAT_RAW=0x040000, SF_FORMAT_PCM_16=0x0002, SF_FORMAT_FLOAT=0x0006,
       SF_ENDIAN_LITTLE=0x10000000, SFM_READ=0x10, SFM_WRITE=0x20, SFM_RDWR=0x30 };
#ifdef __cplusplus
extern "C" {
#endif
SNDFILE* sf_open(const char* path, int mode, SF_INFO* info);
SNDFILE* sf_open_fd(int fd, int mode, SF_INFO* info, int close_desc);
int sf_close(SNDFILE* f);
sf_count_t sf_read_short(SNDFILE* f, short* p, sf_count_t n);
sf_count_t sf_write_short(SNDFILE* f, const short* p, sf_count_t n);
sf_count_t sf_read_float(SNDFILE* f, float* p, sf_count_t n);
sf_count_t sf_write_float(SNDFILE* f, const float* p, sf_count_t n);
sf_count_t sf_readf_short(SNDFILE* f, short* p, sf_count_t n);
sf_count_t sf_writef_short(SNDFILE* f, const short* p, sf_count_t n);
void sf_write_sync(SNDFILE* f);
const char* sf_strerror(SNDFILE* f);
#ifdef __cplusplus
}
#endif
#endif
