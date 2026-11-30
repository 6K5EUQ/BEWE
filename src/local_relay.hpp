#pragma once
// LOCAL 기지 (cli_host --local) 전용 중계.
//
// 평소 기지는 방송을 Central 한 곳에만 보내고 Central 이 JOIN 들에게 나눠 준다.
// LOCAL 기지는 Central 에 절대 붙지 않으므로, Central 이 하던 일 가운데 "이 기지에
// 붙은 JOIN 에게 전달" 하는 최소한만 HOST 안에서 대신한다:
//   - 방송 패킷을 루프백 직결 JOIN 에게 전달 (오디오는 audio_mask, FFT 는 일시정지 반영)
//   - Central 로만 가던 패킷(HIST LIVE, 미션 파일 push, 모듈 아카이브)은 버린다
//   - 모듈 파이프: 채널 목록 응답, Recv 구독, 데이터 전달
// Central 의 저장 기능(DB, 미션 아카이브, 모듈 이력)은 없다 — 요청은 빈 응답으로 끝난다.
class FFTViewer;
class NetServer;

// srv 콜백(on_module_pipe 포함)을 다 건 뒤, srv->start() 전에 부른다.
void local_relay_attach(FFTViewer& v, NetServer* srv, const char* station_id);
// 새 JOIN 인증 직후 (op_index 재사용 대비: 이전 접속의 구독을 지운다).
void local_relay_on_auth(int op_index);
