/* BEWE: dsd-fme C 소스에 강제 include (-include). 디코더가 BEWE 프로세스 안의 스레드로 돌므로
 *  - 콘솔 출력(stderr/stdout)은 버린다. 인자는 그대로 평가해 부수효과는 원본과 같다.
 *  - exit() 는 프로세스를 끝내지 않고 bewe_dsd_run 으로 되돌아간다 (longjmp).
 *  - localtime() 은 공유 정적 버퍼라 스레드별 버퍼(localtime_r)로 바꾼다. */
#ifndef BEWE_DSD_QUIET_H
#define BEWE_DSD_QUIET_H
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

int  bewe_dsd_printf (const char * fmt, ...);
int  bewe_dsd_fprintf (FILE * f, const char * fmt, ...);
int  bewe_dsd_fputc (int c, FILE * f);
void bewe_dsd_perror (const char * s);
void bewe_dsd_exit_code (int code) __attribute__((noreturn));
struct tm * bewe_dsd_localtime (const time_t * t);

#define printf(...)     bewe_dsd_printf (__VA_ARGS__)
#define fprintf(f, ...) bewe_dsd_fprintf ((f), __VA_ARGS__)
#define fputc(c, f)     bewe_dsd_fputc ((c), (f))
#define perror(s)       bewe_dsd_perror (s)
#define exit(c)         bewe_dsd_exit_code (c)
#define localtime(t)    bewe_dsd_localtime (t)

#endif
