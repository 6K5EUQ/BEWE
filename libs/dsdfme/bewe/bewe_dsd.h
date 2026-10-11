/* BEWE ↔ 벤더링된 dsd-fme DMR 디코더 경계.
 * 호스트(BEWE)가 bewe_dsd_read_sample / bewe_dsd_voice 를 제공하고 bewe_dsd_run 을 호출한다.
 * 디코더 1개 = 스레드 1개. dsd-fme 의 실행 중 바뀌는 전역은 스레드별(BEWE_TLS)이고
 * opts/state 는 호출마다 힙에 새로 잡으므로 한 프로세스에 여러 디코더를 동시에 돌릴 수 있다.
 * 훅은 bewe_dsd_run 을 부른 스레드에서 호출된다. */
#ifndef BEWE_DSD_H
#define BEWE_DSD_H
#ifdef __cplusplus
extern "C" {
#endif
/* 호스트 제공: FM 판별기 출력 48 kHz s16 샘플 1개. 1 = 샘플 있음, 0 = 입력 끝(디코더 종료). */
int  bewe_dsd_read_sample (short * out);
/* 호스트 제공: AMBE 1프레임 합성 직후. slot 0/1, pcm 8 kHz 160샘플(보코더 원출력),
 * errs2 = AMBE FEC 오류수, muted = 암호화로 dsd 가 묵음 처리하는 프레임. */
void bewe_dsd_voice (int slot, const float * pcm160, int errs2, int muted);
/* 라이브러리 제공: DMR 전용 설정으로 디코드 루프 실행. 입력 끝에서 반환한다. */
void bewe_dsd_run (void);
#ifdef __cplusplus
}
#endif
#endif
