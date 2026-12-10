#pragma once
// 콜드 데이터 zstd 보관 (Central 디스크 전용, 와이어 무변경).
// 논리 경로 P 의 실제 파일은 P(평문) 또는 P.zst 다. 둘 다 있으면 평문이 정본
// (압축 커밋 직전·직후의 짧은 창). 모든 읽기는 Reader 로 해서 JOIN/HOST 는
// 항상 원본 바이트·원본 크기만 본다.
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <string>
#include <vector>

struct ZSTD_DCtx_s;

namespace cold {

// 압축본 접미사
constexpr const char* ZST = ".zst";

// name 이 ".zst" 로 끝나면 logical 에 접미사를 뗀 이름을 넣고 true.
bool strip_zst(const std::string& name, std::string& logical);
// P 또는 P.zst 가 정규 파일로 있나
bool exists(const std::string& p);
// 논리 크기·mtime (압축본이면 프레임 헤더의 원본 크기, mtime 은 압축 시 원본 값을 보존)
bool stat_logical(const std::string& p, uint64_t& size, time_t& mtime);
// .zst 파일 프레임 헤더의 원본 크기
bool zst_content_size(const std::string& zpath, uint64_t& size);
// P 와 P.zst 모두 삭제. 하나라도 지웠으면 0, 아니면 -1 (errno 는 평문 쪽 결과).
int  remove(const std::string& p);
// P 가 없고 P.zst 만 있으면 P 로 풀어 둔다 (append/덮어쓰기 전). 평문이 이미 있거나
// 둘 다 없으면 true(할 일 없음). 해제 실패 시 false.
bool restore(const std::string& p);
// restore 후 "ab" 로 연다 (압축기 커밋과 원자적). 실패 시 nullptr.
FILE* open_append(const std::string& p);
// 커밋 락 (remove/restore/open_append 와 직렬화). 잡은 채 위 함수 호출 금지 (비재귀).
std::unique_lock<std::mutex> commit_lock();

// 평문/압축본 투명 순차 리더.
class Reader {
public:
    Reader() = default;
    ~Reader();
    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;
    bool     open(const std::string& logical_path);     // P → P.zst 순으로
    bool     open_zst(const std::string& zpath);        // 압축본 직접 (검증용)
    uint64_t size() const { return size_; }             // 논리 크기
    size_t   read(void* buf, size_t n);                  // 0 = EOF 또는 오류
    bool     skip(uint64_t n);
    bool     error() const { return err_; }
    void     close();
private:
    FILE*       fp_   = nullptr;
    bool        z_    = false;
    ZSTD_DCtx_s* dctx_ = nullptr;
    std::vector<uint8_t> in_;
    size_t      in_pos_ = 0, in_len_ = 0;
    bool        in_eof_ = false;
    bool        frame_end_ = false;   // 마지막 해제 호출이 프레임을 끝냈나 (잘린 파일 판별)
    uint64_t    size_ = 0;
    bool        err_  = false;
};

// 논리 경로 전체 읽기 (평문/압축 투명)
bool read_all(const std::string& p, std::string& out);

enum class Result { OK, SKIP, FAIL };
// path(평문) → path.zst. 전량 해제 비교로 검증한 뒤에만 원본을 지운다 (mtime 보존).
// max_ratio: 압축 후 크기가 원본×max_ratio 를 넘으면 이득 없음으로 SKIP.
// stop 이 true 가 되면 중단(FAIL, 원본 유지).
Result compress_file(const std::string& path, int level, double max_ratio,
                     const std::atomic<bool>* stop = nullptr);

// 주기 압축 스레드 본체 (central_main 에서 기동). stop=true 면 종료.
//  · ~/BEWE/modules/<mod>/<mod>_YYYYMMDD.dat           : 오늘(KST) 이전 (L19)
//  · ~/BEWE/modules/<mod>/archive/<YYYYMMDD>/<stn>.jsonl : 2일 이상 지난 것 (L19)
//  · ~/BEWE/DataBase/iq/*.sigmf-data                    : mtime 7일 초과 (L3)
//  · ~/BEWE/DataBase/missions/*/*/*/iq/*.sigmf-data     : mtime 7일 초과 (L3)
void compaction_thread(const std::atomic<bool>& stop);

} // namespace cold
