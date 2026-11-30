#include "sat_spec.hpp"
#include "sigmf.hpp"
#include <fftw3.h>
#include "fftw_lock.hpp"
#include <png.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace SatSpec {

// 검정 → 파랑 → 청록 → 노랑 → 흰색 (BEWE 워터폴 계열)
static void color(float v, png_byte* px){
    static const float K[5][3] = {{0,0,0},{0,0,160},{0,170,200},{240,220,0},{255,255,255}};
    v = std::min(1.f, std::max(0.f, v)) * 4.f;
    int i = std::min(3, (int)v); float f = v - i;
    for(int c = 0; c < 3; c++) px[c] = (png_byte)(K[i][c] + (K[i+1][c] - K[i][c]) * f);
}

bool write_png(const std::string& path, const std::string& png_path){
    SigMF::Meta meta;
    if(!SigMF::read_meta(path, meta) || meta.sample_rate == 0) return false;
    const uint32_t sr = meta.sample_rate;
    int fd = open(path.c_str(), O_RDONLY);
    if(fd < 0) return false;
    struct stat st{};
    fstat(fd, &st);
    const size_t n = (size_t)st.st_size / 4;
    const size_t rows = n / sr;
    if(rows < 1){ close(fd); return false; }
    void* map = mmap(nullptr, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if(map == MAP_FAILED) return false;
    const int16_t* x = (const int16_t*)map;

    const int N = 1024;
    const int AVG = std::max(1, (int)(sr / N));
    std::vector<float> win(N);
    for(int i = 0; i < N; i++) win[i] = 0.5f - 0.5f*cosf(2.f*(float)M_PI*i/(N-1));
    fftwf_complex* in  = fftwf_alloc_complex(N);
    fftwf_complex* out = fftwf_alloc_complex(N);
    fftwf_plan plan = bewe_fftw_locked([&]{ return fftwf_plan_dft_1d(N, in, out, FFTW_FORWARD, FFTW_ESTIMATE); });
    std::vector<float> D(rows * (size_t)N, 0.f);       // fftshift 순서, dB
    for(size_t r = 0; r < rows; r++){
        float* row = &D[r*(size_t)N];
        int got = 0;
        for(int a = 0; a < AVG; a++){
            size_t s0 = r*(size_t)sr + (size_t)a*N;
            if(s0 + N > n || s0 + N > (r+1)*(size_t)sr) break;
            for(int i = 0; i < N; i++){
                in[i][0] = x[2*(s0+i)]   * win[i];
                in[i][1] = x[2*(s0+i)+1] * win[i];
            }
            fftwf_execute(plan);
            for(int i = 0; i < N; i++){
                int k = (i + N/2) % N;
                row[i] += out[k][0]*out[k][0] + out[k][1]*out[k][1];
            }
            got++;
        }
        for(int i = 0; i < N; i++) row[i] = 10.f * log10f(row[i] / std::max(1, got) + 1e-12f);
    }
    bewe_fftw_destroy(plan); fftwf_free(in); fftwf_free(out);
    munmap(map, (size_t)st.st_size);

    // 채널 LPF 가 양끝을 깎은 모양을 지운다: bin 별 시간축 10번째 백분위를 뺀다 (sat_trim 과 같은 방법)
    {
        std::vector<float> col(rows);
        for(int i = 0; i < N; i++){
            for(size_t r = 0; r < rows; r++) col[r] = D[r*(size_t)N + i];
            std::nth_element(col.begin(), col.begin() + rows/10, col.end());
            const float f = col[rows/10];
            for(size_t r = 0; r < rows; r++) D[r*(size_t)N + i] -= f;
        }
    }
    std::vector<float> s(D);
    std::nth_element(s.begin(), s.begin() + s.size()/20, s.end());
    const float lo = s[s.size()/20];
    std::nth_element(s.begin(), s.begin() + s.size()*999/1000, s.end());
    const float hi = std::max(lo + 6.f, s[s.size()*999/1000]);

    FILE* fo = fopen(png_path.c_str(), "wb");
    if(!fo) return false;
    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    png_infop info = png ? png_create_info_struct(png) : nullptr;
    if(!info || setjmp(png_jmpbuf(png))){
        png_destroy_write_struct(&png, info ? &info : nullptr); fclose(fo); remove(png_path.c_str()); return false;
    }
    png_init_io(png, fo);
    png_set_IHDR(png, info, N, (png_uint_32)rows, 8, PNG_COLOR_TYPE_RGB, PNG_INTERLACE_NONE,
                 PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);
    std::vector<png_byte> line(N * 3);
    for(size_t r = 0; r < rows; r++){
        for(int i = 0; i < N; i++) color((D[r*(size_t)N + i] - lo) / (hi - lo), &line[i*3]);
        png_write_row(png, line.data());
    }
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    fclose(fo);
    return true;
}

} // namespace SatSpec
