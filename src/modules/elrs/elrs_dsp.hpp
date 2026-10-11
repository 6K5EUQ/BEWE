#pragma once
// ── ELRS LoRa 수동 해독 DSP 코어 (FFTW 비의존) ──────────────────────────────
// 검증된 오프라인 파이프(uav_elrs/elrs_demod_r.c, cr_li_model.py)를 C++ 로 옮긴 것.
//   · FHSS: LCG(214013/2531011/2^31) + per-block Fisher-Yates 홉 시퀀스
//   · chirp 디처프(자체 radix-2 FFT) + gray decode → 심볼
//   · CR_LI: 대수적 affine GF(2) 맵 O = c ⊕ G·p → H 로 payload 역산, P 로 parity
//   · OTA CRC16(poly 0x3D65) + nonce brute
//   · 블라인드 UID2,3 복구(2^16 brute) — SYNC 가 준 UID4,5 기준
//   · MAVLink2 재조립 + 콕핏 필드 추출
// 암호 없음(SX1280 LoRa). 유일한 "키" = bind phrase 파생 6바이트 UID 이고, UID2..5 만
// 복구하면 링크를 따라가고 해독할 수 있다. UID0/1 은 전파로 안 나가 불가(불필요).
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <complex>
#include <algorithm>

namespace elrs_dsp {

// ── FHSS / ISM2G4 도메인 ────────────────────────────────────────────────────
static constexpr int      FC_N   = 80;
static constexpr int      SYNC_CH = FC_N/2;           // 40
static constexpr int      SEQ_LEN = (256/FC_N)*FC_N;  // 240
static constexpr long long FREQ_START = 2400400000LL; // ch0 중심
static constexpr long long FREQ_STEP  = 1000000LL;    // 1 MHz 간격
static constexpr uint32_t LCG_A = 214013u, LCG_C = 2531011u, LCG_M = 2147483648u;

inline long long channel_hz(int ch){ return FREQ_START + (long long)ch*FREQ_STEP; }

// uid_to_seed: seed = (UID2<<24)|(UID3<<16)|(UID4<<8)|(UID5^4), & (2^31-1)
inline uint32_t uid_to_seed(int u2,int u3,int u4,int u5){
    uint32_t s=((uint32_t)u2<<24)|((uint32_t)u3<<16)|((uint32_t)u4<<8)|((uint32_t)(u5^4));
    return s & 0x7FFFFFFFu;
}
// FHSSrandomiseFHSSsequenceBuild → seq[SEQ_LEN]
inline void build_sequence(uint32_t seed, int* seq){
    uint32_t g=seed;
    auto rngN=[&](uint32_t m){ g=(LCG_A*g+LCG_C)%LCG_M; return (g>>16)%m; };
    for(int i=0;i<SEQ_LEN;i++){ int m=i%FC_N;
        seq[i]= (m==0)?SYNC_CH : (m==SYNC_CH)?0 : m; }
    for(int i=0;i<SEQ_LEN;i++){
        if(i%FC_N!=0){ int off=(i/FC_N)*FC_N; int r=rngN(FC_N-1)+1;
            int t=seq[i]; seq[i]=seq[off+r]; seq[off+r]=t; }
    }
}

inline int gray_decode(int x){ int m=x; while(x>0){ x>>=1; m^=x; } return m; }

// ── 자체 radix-2 FFT (len = 2^k) ────────────────────────────────────────────
typedef std::complex<double> cd;
inline void fft(cd* a, int n, int inv){
    for(int i=1,j=0;i<n;i++){ int bit=n>>1; for(;j&bit;bit>>=1) j^=bit; j^=bit;
        if(i<j){ cd t=a[i]; a[i]=a[j]; a[j]=t; } }
    for(int len=2;len<=n;len<<=1){ double ang=2*M_PI/len*(inv?1:-1); cd wl(cos(ang),sin(ang));
        for(int i=0;i<n;i+=len){ cd w(1,0);
            for(int k=0;k<len/2;k++){ cd u=a[i+k], v=a[i+k+len/2]*w;
                a[i+k]=u+v; a[i+k+len/2]=u-v; w*=wl; } } }
}

// ── LoRa 심볼 디처프 ────────────────────────────────────────────────────────
// SF/OS 는 레이트별 가변 → 런타임 생성 chirp 참조. N=1<<SF, NSYM=N*OS.
struct Chirp {
    int sf=0, N=0, OS=4, NSYM=0;
    std::vector<cd> up, dn;    // conj(up-chirp), conj(down-chirp)
    void init(int sf_, int os_=4){
        sf=sf_; OS=os_; N=1<<sf; NSYM=N*OS;
        up.resize(NSYM); dn.resize(NSYM);
        for(int k=0;k<NSYM;k++){
            double t=(double)k/OS;
            double ph=2*M_PI*((t*t)/(2.0*N) - t/2.0);
            up[k]=std::conj(cd(cos(ph),sin(ph)));
            dn[k]=std::conj(cd(cos(-ph),sin(-ph)));
        }
    }
    // seg(NSYM) × ref → (bin, snr). ref = up(디코드) 또는 dn(SFD).
    // 핫패스: 창당 수백만 회 호출 → thread_local 스크래치 재사용(호출마다 할당 금지).
    int dechirp(const cd* seg, const cd* ref, double* snr_out) const {
        static thread_local std::vector<cd> buf; static thread_local std::vector<double> g, t;
        if((int)buf.size()<NSYM) buf.resize(NSYM);
        if((int)g.size()<N){ g.resize(N); t.resize(N); }
        for(int k=0;k<NSYM;k++) buf[k]=seg[k]*ref[k];
        fft(buf.data(),NSYM,0);
        for(int b=0;b<N;b++) g[b]=0.0;
        for(int o=0;o<OS;o++) for(int b=0;b<N;b++) g[b]+=std::abs(buf[o*N+b]);
        int bb=0; double mx=0; for(int b=0;b<N;b++) if(g[b]>mx){ mx=g[b]; bb=b; }
        if(snr_out){ for(int b=0;b<N;b++) t[b]=g[b]; std::nth_element(t.begin(),t.begin()+N/2,t.begin()+N);
            double med=t[N/2]; *snr_out=mx/(med+1e-12); }
        return bb;
    }
};

// ── CR_LI 대수적 맵 (GF(2)) ─────────────────────────────────────────────────
// bit 행렬은 uint8(0/1) 로. build → (c, G, H, P). decode: payload = H·(O⊕c),
// parity_ok = (P·(O⊕c) == 0). SF5/6/7/8, CR_LI_4_8 / 4_6.
struct BitMat { int rows=0, cols=0; std::vector<uint8_t> d;   // row-major
    void init(int r,int c){ rows=r; cols=c; d.assign((size_t)r*c,0); }
    uint8_t& at(int r,int c){ return d[(size_t)r*cols+c]; }
    uint8_t  at(int r,int c) const { return d[(size_t)r*cols+c]; }
};

// 고정 상수 payload (c = G·p0; 생성식 미상, 측정 바이트). 앞 payload_bytes 바이트만.
static const uint8_t ELRS_P0_SEQ[13] = {0xff,0xfe,0xfc,0xf8,0xf0,0xe1,0xc2,0x85,0x0b,0x17,0x2f,0x5e,0xbc};
static const int ELRS_PARITY_EXCL[4] = {3,0,2,1};   // pA,pC,pB,pD → exclude d3,d0,d2,d1

struct CrLi {
    int sf=0, cr_den=0, plen=0;
    int nb=0, nO=0, nsym=0;
    std::vector<uint8_t> c;    // nO
    BitMat G, H, P;            // G: nO×nb, H: nb×nO, P: (nO-nb)×nO
    bool ready=false;

    // GF(2) n×n 역행렬 (Gauss-Jordan). 특이면 false.
    static bool gf2_inv(const BitMat& S, BitMat& inv){
        int n=S.rows; BitMat A; A.init(n,2*n);
        for(int i=0;i<n;i++){ for(int j=0;j<n;j++) A.at(i,j)=S.at(i,j); A.at(i,n+i)=1; }
        for(int col=0;col<n;col++){
            int p=-1; for(int r=col;r<n;r++) if(A.at(r,col)){ p=r; break; }
            if(p<0) return false;
            if(p!=col) for(int j=0;j<2*n;j++){ uint8_t t=A.at(col,j); A.at(col,j)=A.at(p,j); A.at(p,j)=t; }
            for(int r=0;r<n;r++){ if(r==col||!A.at(r,col)) continue;
                for(int j=0;j<2*n;j++) A.at(r,j)^=A.at(col,j); }
        }
        inv.init(n,n);
        for(int i=0;i<n;i++) for(int j=0;j<n;j++) inv.at(i,j)=A.at(i,n+j);
        return true;
    }

    bool build(int sf_,int cr_den_,int plen_){
        sf=sf_; cr_den=cr_den_; plen=plen_;
        if(cr_den!=6 && cr_den!=8) return false;
        nb=plen*8; int nnib=plen*2;
        // plane-major Hamming 스트림: 각 슬롯이 참조하는 payload bit 인덱스 목록
        std::vector<std::vector<int>> stream;
        for(int plane=0;plane<cr_den;plane++) for(int n=0;n<nnib;n++){
            int db[4]={4*n,4*n+1,4*n+2,4*n+3};
            if(plane<4) stream.push_back({db[plane]});
            else { int ex=ELRS_PARITY_EXCL[plane-4]; std::vector<int> v;
                for(int j=0;j<4;j++) if(j!=ex) v.push_back(db[j]); stream.push_back(v); }
        }
        int coded=(int)stream.size();
        nsym=2 + (coded + sf - 1)/sf;
        nO=nsym*sf;
        // 예약 슬롯 배치 (SF 두 레짐: ≤6 = 앞 2 심볼 전부 / ≥7 = 앞 8 심볼 k=0,1 열)
        const int HDR_SYMS=8, LOW_SF_MAX=6;
        auto reserved=[&](int s,int k)->bool{
            if(sf<=LOW_SF_MAX) return s<2;
            return s<HDR_SYMS && k<2;
        };
        // W 그리드 (nO×nb) 채우기 — 비예약 슬롯에 symbol-major 로 스트림 배치, 꼬리는 idx1 부터 반복
        BitMat W; W.init(nO,nb);
        std::vector<std::pair<int,int>> freeslots;
        for(int s=0;s<nsym;s++) for(int k=0;k<sf;k++) if(!reserved(s,k)) freeslots.push_back({s,k});
        std::vector<int> slot_src(nO,-1);   // (s*sf+k) → stream idx
        for(int idx=0;idx<(int)freeslots.size();idx++){
            int s=freeslots[idx].first, k=freeslots[idx].second, row=s*sf+k;
            const std::vector<int>* src = (idx<coded)? &stream[idx]
                                        : &stream[1+(idx-coded)];
            for(int b:*src) W.at(row,b)^=1;
            if(idx<coded) slot_src[row]=idx;
        }
        // sum rows (SF≥7): 예약 k=1 열 = 그 심볼의 데이터 슬롯(k=2..sf-1) XOR
        if(sf>LOW_SF_MAX){
            for(int s=0;s<HDR_SYMS;s++){ int row=s*sf+1;
                for(int k=2;k<sf;k++){ int sr=slot_src[s*sf+k];
                    if(sr>=0) for(int b:stream[sr]) W.at(row,b)^=1; }
            }
        }
        // step4: O = D^2·W (stride-2 suffix XOR) → G
        G.init(nO,nb);
        for(int s=0;s<nsym;s++){ int base=s*sf;
            for(int m=0;m<sf;m++){ for(int t=m;t<sf;t+=2)
                for(int b=0;b<nb;b++) G.at(base+m,b)^=W.at(base+t,b); }
        }
        // c = G·p0 (고정 payload 앞 plen 바이트, little-endian 비트)
        c.assign(nO,0);
        for(int by=0;by<plen && by<13;by++) for(int bit=0;bit<8;bit++){
            if((ELRS_P0_SEQ[by]>>bit)&1){ int col=by*8+bit;
                for(int r=0;r<nO;r++) c[r]^=G.at(r,col); }
        }
        // 좌역행렬 H + parity P (G^T 에서 pivot 열 nb 개 선택 → Sinv)
        return left_inverse_parity(G);
    }

    bool left_inverse_parity(const BitMat& G){
        BitMat M; M.init(nO,nb);   // M = G^T (nb×nO) 를 행연산 — 여기선 G 복사 후 열선택
        // G^T = (nb×nO). pivot 열(원래 G 의 행) 추적.
        BitMat Gt; Gt.init(nb,nO);
        for(int i=0;i<nO;i++) for(int j=0;j<nb;j++) Gt.at(j,i)=G.at(i,j);
        BitMat A=Gt; std::vector<int> piv; int r=0;
        for(int col=0;col<nO && r<nb;col++){
            int p=-1; for(int rr=r;rr<nb;rr++) if(A.at(rr,col)){ p=rr; break; }
            if(p<0) continue;
            if(p!=r) for(int j=0;j<nO;j++){ uint8_t t=A.at(r,j); A.at(r,j)=A.at(p,j); A.at(p,j)=t; }
            for(int rr=0;rr<nb;rr++){ if(rr==r||!A.at(rr,col)) continue;
                for(int j=0;j<nO;j++) A.at(rr,j)^=A.at(r,j); }
            piv.push_back(col); r++;
        }
        if(r!=nb) return false;
        // S = G[piv rows] (nb×nb), Sinv
        BitMat S; S.init(nb,nb);
        for(int i=0;i<nb;i++) for(int j=0;j<nb;j++) S.at(i,j)=G.at(piv[i],j);
        BitMat Sinv; if(!gf2_inv(S,Sinv)) return false;
        // H (nb×nO): H[:,piv] = Sinv
        H.init(nb,nO);
        for(int i=0;i<nb;i++) for(int k=0;k<nb;k++) H.at(i,piv[k])=Sinv.at(i,k);
        // P: 비피벗 열 j 마다 한 행 — prow[j]=1, prow[piv] ^= G[j]·Sinv
        std::vector<char> ispiv(nO,0); for(int p:piv) ispiv[p]=1;
        std::vector<std::vector<uint8_t>> prows;
        for(int j=0;j<nO;j++){ if(ispiv[j]) continue;
            std::vector<uint8_t> coef(nb,0);
            for(int k=0;k<nb;k++){ uint8_t a=0; for(int i=0;i<nb;i++) a^=G.at(j,i)&Sinv.at(i,k); coef[k]=a; }
            std::vector<uint8_t> prow(nO,0); prow[j]=1;
            for(int k=0;k<nb;k++) if(coef[k]) prow[piv[k]]^=1;
            prows.push_back(std::move(prow));
        }
        P.init((int)prows.size(),nO);
        for(int i=0;i<(int)prows.size();i++) for(int j=0;j<nO;j++) P.at(i,j)=prows[i][j];
        ready=true; return true;
    }

    // O(nO bits) → payload bytes(plen). parity_ok 반환.
    bool decode(const uint8_t* O, uint8_t* payload, bool* parity_ok) const {
        if(!ready) return false;
        std::vector<uint8_t> e(nO);
        for(int i=0;i<nO;i++) e[i]=O[i]^c[i];
        bool pok=true;
        for(int i=0;i<P.rows && pok;i++){ uint8_t a=0; for(int j=0;j<nO;j++) a^=P.at(i,j)&e[j]; if(a) pok=false; }
        if(parity_ok) *parity_ok=pok;
        memset(payload,0,plen);
        for(int i=0;i<nb;i++){ uint8_t a=0; for(int j=0;j<nO;j++) a^=H.at(i,j)&e[j];
            if(a) payload[i>>3] |= (uint8_t)(1u<<(i&7)); }   // little-endian per byte
        return true;
    }
};

// ── OTA CRC16 (poly 0x3D65) ─────────────────────────────────────────────────
struct Crc16 {
    uint16_t tab[256];
    void init(uint16_t poly=0x3D65){
        for(int i=0;i<256;i++){ uint16_t r=(uint16_t)(i<<8);
            for(int k=0;k<8;k++) r=(uint16_t)((r<<1)^((r&0x8000)?poly:0));
            tab[i]=r; }
    }
    uint16_t calc(const uint8_t* d,int n,uint16_t crc) const {
        for(int i=0;i<n;i++) crc=(uint16_t)((crc<<8)^tab[((crc>>8)^d[i])&0xFF]);
        return crc;
    }
};

} // namespace elrs_dsp
