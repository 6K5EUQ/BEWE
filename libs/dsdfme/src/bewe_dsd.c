/* BEWE: dsd-fme 를 DMR 전용·무출력장치로 구동 (입력 = bewe_dsd_read_sample).
 * 호출 스레드 안에서 돈다. opts/state 는 힙, 종료(exit)는 longjmp 로 여기로 돌아온다. */
#include "dsd.h"
#include "bewe_dsd.h"
#include <setjmp.h>
#include <stdarg.h>

static BEWE_TLS jmp_buf * exit_jb;

void bewe_dsd_exit_code (int code)
{
  (void)code;
  if (exit_jb) longjmp (*exit_jb, 1);
  abort ();                       /* bewe_dsd_run 밖에서 dsd 코드가 exit 를 부른 경우 */
}

int bewe_dsd_printf (const char * fmt, ...) { (void)fmt; return 0; }

int bewe_dsd_fprintf (FILE * f, const char * fmt, ...)
{
  if (f == stderr || f == stdout) return 0;
  va_list ap; va_start (ap, fmt);
  int n = vfprintf (f, fmt, ap);
  va_end (ap);
  return n;
}

#undef fputc
int bewe_dsd_fputc (int c, FILE * f) { return (f == stderr || f == stdout) ? c : fputc (c, f); }

void bewe_dsd_perror (const char * s) { (void)s; }

struct tm * bewe_dsd_localtime (const time_t * t)
{
  static BEWE_TLS struct tm tmv;
  return localtime_r (t, &tmv);
}

static void free_state (dsd_state * s)
{
  free (s->dibit_buf); free (s->dmr_payload_buf);
  free (s->audio_out_buf); free (s->audio_out_bufR);
  free (s->audio_out_float_buf); free (s->audio_out_float_bufR);
  free (s->cur_mp); free (s->prev_mp); free (s->prev_mp_enhanced);
  free (s->cur_mp2); free (s->prev_mp2); free (s->prev_mp_enhanced2);
  free (s->group_array); free (s->event_history_s);
}

void bewe_dsd_run (void)
{
  dsd_opts * opts = calloc (1, sizeof (dsd_opts));
  dsd_state * state = calloc (1, sizeof (dsd_state));
  if (!opts || !state) { free (opts); free (state); return; }
  jmp_buf jb;
  exit_jb = &jb;
  if (setjmp (jb) == 0)
  {
    initOpts (opts);
    initState (state);
    /* DMR 만 (dsd-fme -fs 와 동일 프레임 선택) */
    opts->frame_dstar = 0; opts->frame_x2tdma = 0; opts->frame_p25p1 = 0; opts->frame_p25p2 = 0;
    opts->frame_nxdn48 = 0; opts->frame_nxdn96 = 0; opts->frame_dmr = 1; opts->frame_dpmr = 0;
    opts->frame_provoice = 0; opts->frame_ysf = 0; opts->frame_m17 = 0;
    opts->audio_in_type = 99;        /* bewe_dsd_read_sample */
    opts->audio_out_type = 9;        /* null — PCM 은 bewe_dsd_voice 로만 */
    opts->use_ncurses_terminal = 0;
    state->samplesPerSymbol = 10;
    state->symbolCenter = 4;
    liveScanner (opts, state);
    cleanupAndExit (opts, state);    /* 루프가 그냥 끝나도 같은 정리 경로 */
  }
  exit_jb = NULL;
  free_state (state);
  free (opts); free (state);
}
