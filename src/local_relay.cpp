#include "local_relay.hpp"
#include "fft_viewer.hpp"
#include "net_server.hpp"
#include "net_protocol.hpp"
#include "module_api.hpp"
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <vector>

namespace {

FFTViewer*  g_v   = nullptr;
NetServer*  g_srv = nullptr;
char        g_station[24] = {};

std::mutex g_recv_mtx;
std::set<std::pair<int, std::string>> g_recv;   // (op_index, mod_id) — Recv 켠 JOIN

constexpr uint32_t ALL_OPS = 0xFFFFFFFFu;

uint32_t recv_bits(const char* mod){
    uint32_t bits = 0;
    std::lock_guard<std::mutex> lk(g_recv_mtx);
    for(auto& r : g_recv)
        if(r.second == mod && r.first >= 0 && r.first < 32) bits |= (1u << r.first);
    return bits;
}

std::vector<uint8_t> make_mp(const char* mod, uint8_t kind, const void* d, size_t n){
    std::vector<uint8_t> body(sizeof(PktModulePipe) + n);
    auto* h = reinterpret_cast<PktModulePipe*>(body.data());
    memset(h, 0, sizeof(*h));
    memcpy(h->mod_id, mod, strnlen(mod, 8));
    h->kind = kind; h->data_len = (uint32_t)n;
    if(n) memcpy(body.data() + sizeof(PktModulePipe), d, n);
    return make_packet(PacketType::MODULE_PIPE, body.data(), (uint32_t)body.size());
}

void send_mp(uint32_t op_bits, const char* mod, uint8_t kind, const void* d, size_t n){
    if(!op_bits) return;
    auto pkt = make_mp(mod, kind, d, n);
    g_srv->send_direct(pkt.data(), pkt.size(), op_bits, false, false);
}

// ── HOST → JOIN 모듈 파이프 (Central handle_host_module_pipe 의 LOCAL 판) ──
void host_module_pipe(const uint8_t* pkt, size_t len){
    if(len < (size_t)PKT_HDR_SIZE + sizeof(PktModulePipe)) return;
    auto* h = reinterpret_cast<const PktModulePipe*>(pkt + PKT_HDR_SIZE);
    if((size_t)PKT_HDR_SIZE + sizeof(PktModulePipe) + h->data_len > len) return;
    char mod[9] = {}; memcpy(mod, h->mod_id, 8);
    const uint8_t* d = pkt + PKT_HDR_SIZE + sizeof(PktModulePipe);

    switch(h->kind){
    case BEWE_MK_STATE:
        g_srv->send_direct(pkt, len, ALL_OPS, false, false);
        break;
    case BEWE_MK_DATA:
    case BEWE_MK_REC_DATA:
        if(uint32_t bits = recv_bits(mod))
            g_srv->send_direct(pkt, len, bits, false, false);
        break;
    case BEWE_MK_DDATA: {
        // 기지 간 중복 판정은 비교할 다른 기지가 없다 — 봉투만 MpData 로 바꿔 그대로 전달
        if(h->data_len < sizeof(MpDData)) break;
        uint32_t bits = recv_bits(mod);
        if(!bits) break;
        size_t pn = h->data_len - sizeof(MpDData);
        std::vector<uint8_t> body(sizeof(MpData) + pn);
        memcpy(body.data(), d, sizeof(MpData));               // station[24] 이 두 봉투의 선두
        memcpy(body.data() + sizeof(MpData), d + sizeof(MpDData), pn);
        send_mp(bits, mod, BEWE_MK_DATA, body.data(), body.size());
        break;
    }
    default: break;   // ARCH_* / RARCH_* : Central 저장 전용
    }
}

// ── HOST → JOIN 방송 (Central dispatch_to_joins 의 LOCAL 판) ──────────────
void on_broadcast(const uint8_t* pkt, size_t len, bool /*no_drop*/){
    if(len < (size_t)PKT_HDR_SIZE) return;
    switch(static_cast<PacketType>(pkt[4])){
    case PacketType::FFT_FRAME:
        g_srv->send_direct(pkt, len, ALL_OPS, true, false);
        break;
    case PacketType::AUDIO_FRAME: {
        if(len < (size_t)PKT_HDR_SIZE + 1) break;
        uint8_t ch = pkt[PKT_HDR_SIZE];
        if(ch >= MAX_CHANNELS) break;
        uint32_t mask = g_v->channels[ch].audio_mask.load(std::memory_order_relaxed) & ~0x1u;
        if(mask) g_srv->send_direct(pkt, len, mask, false, true);
        break;
    }
    case PacketType::MODULE_PIPE:
        host_module_pipe(pkt, len);
        break;
    case PacketType::IQ_CHUNK:
        g_srv->send_direct(pkt, len, ALL_OPS, false, false, /*block=*/true);
        break;
    // Central 저장 전용 — 받을 곳이 없다
    case PacketType::LWF_LIVE_START:
    case PacketType::LWF_LIVE_STOP:
    case PacketType::MISSION_FILE_PUSH_META:
    case PacketType::MISSION_FILE_PUSH_DATA:
    case PacketType::HIST_STAT_REQ:
    case PacketType::DB_SAVE_META:
    case PacketType::DB_SAVE_DATA:
    case PacketType::DB_DOWNLOAD_REQ:
    case PacketType::DB_DELETE_REQ:
        break;
    default:
        g_srv->send_direct(pkt, len, ALL_OPS, false, false);
        break;
    }
}

// ── JOIN → HOST 모듈 파이프 가운데 Central 이 답하던 것 ───────────────────
// 처리했으면 true (HOST 의 bewe_mod_route 로 넘기지 않는다).
bool join_module_pipe(const uint8_t* pl, uint32_t len){
    if(len < sizeof(PktModulePipe)) return true;
    auto* h = reinterpret_cast<const PktModulePipe*>(pl);
    if(sizeof(PktModulePipe) + h->data_len > len) return true;
    char mod[9] = {}; memcpy(mod, h->mod_id, 8);
    const uint8_t* d = pl + sizeof(PktModulePipe);
    int op = NetServer::current_op();
    if(op < 0 || op >= 32) return true;
    uint32_t me = 1u << op;

    switch(h->kind){
    case BEWE_MK_CH_LIST_REQ: {
        FFTViewer& v = *g_v;
        uint64_t mmask = bewe_mod_host_mask(mod);
        float cf_mhz  = (float)(v.live_cf_hz.load() / 1e6);
        float sr_msps = (float)(v.header.sample_rate / 1e6);
        std::vector<MpChEntry> list;
        for(int i = 0; i < MAX_CHANNELS; i++){
            const Channel& c = v.channels[i];
            if(!c.filter_active) continue;
            MpChEntry e{};
            memcpy(e.station, g_station, sizeof(e.station));
            e.ch = (uint8_t)i; e.mode = (uint8_t)c.mode;
            e.lo = c.s; e.hi = c.e;
            e.decode_on = ((mmask >> i) & 1) ? 1 : 0;
            e.hold = c.dem_paused.load(std::memory_order_relaxed) ? 1 : 0;
            e.dnum = (uint8_t)v.freq_sorted_display_num(i);
            e.cf_mhz = cf_mhz; e.sr_msps = sr_msps;
            uint32_t dc = 0, dr = 0; bewe_mod_host_ch_decstat(i, dc, dr);
            e.dec_count = dc; e.dec_runtime_s = dr;
            e.det = !c.det_on.load(std::memory_order_relaxed) ? 0
                  : (c.det_locked.load(std::memory_order_relaxed) ? 2 : 1);
            list.push_back(e);
        }
        send_mp(me, mod, BEWE_MK_CH_LIST, list.data(), list.size() * sizeof(MpChEntry));
        return true;
    }
    case BEWE_MK_RECV: {
        if(h->data_len < sizeof(MpRecv)) return true;
        bool on = reinterpret_cast<const MpRecv*>(d)->on != 0;
        {
            std::lock_guard<std::mutex> lk(g_recv_mtx);
            if(on) g_recv.insert({op, mod}); else g_recv.erase({op, mod});
        }
        if(on){   // 저장된 이력 없음 — 빈 스트림으로 로딩을 끝낸다 (이후 라이브만)
            MpHistMeta meta{};
            send_mp(me, mod, BEWE_MK_HIST_META, &meta, sizeof(meta));
            send_mp(me, mod, BEWE_MK_HIST_DONE, nullptr, 0);
        }
        return true;
    }
    case BEWE_MK_HLIST_REQ:
        send_mp(me, mod, BEWE_MK_HLIST, nullptr, 0);
        return true;
    case BEWE_MK_HFETCH: {
        if(h->data_len < sizeof(MpHFetch)) return true;
        MpHistMeta meta{}; meta.stream_kind = 2;
        meta.req_id = reinterpret_cast<const MpHFetch*>(d)->gen;
        send_mp(me, mod, BEWE_MK_HIST_META, &meta, sizeof(meta));
        send_mp(me, mod, BEWE_MK_HIST_DONE, nullptr, 0);
        return true;
    }
    case BEWE_MK_VHIST_REQ: {
        MpHistMeta meta{}; meta.stream_kind = 1;
        send_mp(me, mod, BEWE_MK_HIST_META, &meta, sizeof(meta));
        send_mp(me, mod, BEWE_MK_HIST_DONE, nullptr, 0);
        return true;
    }
    default: return false;
    }
}

} // namespace

void local_relay_attach(FFTViewer& v, NetServer* srv, const char* station_id){
    g_v = &v; g_srv = srv;
    memset(g_station, 0, sizeof(g_station));
    strncpy(g_station, station_id, sizeof(g_station) - 1);
    srv->enable_local_fanout();
    srv->cb.on_relay_broadcast = on_broadcast;
    auto host_route = srv->cb.on_module_pipe;
    srv->cb.on_module_pipe = [host_route](const uint8_t* pl, uint32_t len){
        if(join_module_pipe(pl, len)) return;
        if(host_route) host_route(pl, len);
    };
}

void local_relay_on_auth(int op_index){
    std::lock_guard<std::mutex> lk(g_recv_mtx);
    for(auto it = g_recv.begin(); it != g_recv.end(); )
        it = (it->first == op_index) ? g_recv.erase(it) : std::next(it);
}
