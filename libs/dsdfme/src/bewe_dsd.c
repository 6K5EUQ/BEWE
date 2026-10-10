/* BEWE: dsd-fme 를 DMR 전용·무출력장치로 구동 (입력 = bewe_dsd_read_sample). */
#include "dsd.h"
#include "bewe_dsd.h"

void bewe_dsd_run (void)
{
  static dsd_opts opts;
  static dsd_state state;
  initOpts (&opts);
  initState (&state);
  /* DMR 만 (dsd-fme -fs 와 동일 프레임 선택) */
  opts.frame_dstar = 0; opts.frame_x2tdma = 0; opts.frame_p25p1 = 0; opts.frame_p25p2 = 0;
  opts.frame_nxdn48 = 0; opts.frame_nxdn96 = 0; opts.frame_dmr = 1; opts.frame_dpmr = 0;
  opts.frame_provoice = 0; opts.frame_ysf = 0; opts.frame_m17 = 0;
  opts.audio_in_type = 99;        /* bewe_dsd_read_sample */
  opts.audio_out_type = 9;        /* null — PCM 은 bewe_dsd_voice 로만 */
  opts.use_ncurses_terminal = 0;
  state.samplesPerSymbol = 10;
  state.symbolCenter = 4;
  liveScanner (&opts, &state);
}
