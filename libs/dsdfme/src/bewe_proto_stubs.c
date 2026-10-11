/* BEWE: DMR 전용 빌드에서 뺀 프로토콜(P25·NXDN·D-STAR·YSF·M17·EDACS·dPMR·ProVoice·X2-TDMA)의
 * 진입점 대체. bewe_dsd_run 은 frame_dmr 만 켜므로 dsd 코어의 프로토콜 분기에서만 참조되고
 * DMR 디코드 중에는 호출되지 않는다. */
#include "dsd.h"

void processYSF (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processX2TDMAvoice (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processX2TDMAdata (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processTSBK (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processTDULC (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processTDU (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processProVoice (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processP2 (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processMPDU (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processM17STR (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processLDU2 (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processLDU1 (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processHDU (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processDSTAR_HD (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processDSTAR (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void processdPMRvoice (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void nxdn_frame (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void edacs (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void eot_cc (dsd_opts * o, dsd_state * s) { (void)o; (void)s; }
void p25_lcw (dsd_opts * o, dsd_state * s, uint8_t b[], uint8_t e) { (void)o; (void)s; (void)b; (void)e; }
void pdu_scrambler_keystream_creation (uint8_t * ks, int lfsr, int len) { (void)ks; (void)lfsr; (void)len; }
void lfsr_64_to_128 (uint8_t * iv) { (void)iv; }
void LFSRN (char * in, char * out, dsd_state * s) { (void)in; (void)out; (void)s; }
void LFSR128npdu (dsd_state * s) { (void)s; }
int getAfsString (dsd_state * s, char * buf, int a, int f, int x) { (void)s; (void)a; (void)f; (void)x; if (buf) buf[0] = 0; return 0; }
int check_NID (char * bch, int * nac, char * duid, unsigned char parity) { (void)bch; (void)nac; (void)duid; (void)parity; return 0; }
