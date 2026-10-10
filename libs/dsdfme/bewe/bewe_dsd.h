/* BEWE ↔ 벤더링된 dsd-fme DMR 디코더 경계.
 * 호스트(BEWE)가 bewe_dsd_read_sample / bewe_dsd_voice 를 제공하고 bewe_dsd_run 을 호출한다.
 * dsd-fme 는 전역 상태·exit() 를 쓰므로 한 프로세스에 디코더 1개만 돌린다. */
#ifndef BEWE_DSD_H
#define BEWE_DSD_H
#ifdef __cplusplus
extern "C" {
#endif
/* 호스트 제공: FM 판별기 출력 48 kHz s16 샘플 1개. 1 = 샘플 있음, 0 = 입력 끝. */
int  bewe_dsd_read_sample (short * out);
/* 호스트 제공: AMBE 1프레임 합성 직후. slot 0/1, pcm 8 kHz 160샘플(보코더 원출력),
 * errs2 = AMBE FEC 오류수, muted = 암호화로 dsd 가 묵음 처리하는 프레임. */
void bewe_dsd_voice (int slot, const float * pcm160, int errs2, int muted);
/* 호스트 제공: 입력 끝으로 dsd 가 종료할 때 호출. 반환하지 않아야 한다 (예: _exit). */
void bewe_dsd_exit (void);
/* 라이브러리 제공: DMR 전용 설정으로 디코드 루프 실행. 입력 끝에서 반환 또는 exit(0). */
void bewe_dsd_run (void);
#ifdef __cplusplus
}
#endif
#endif
