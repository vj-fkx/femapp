// Compiled with AVX2 and FMA, unlike the rest: nothing but intrinsics here. An
// inline function of a library, compiled here, could be the copy the linker
// keeps for the whole program, which must run without AVX2 too.
#include <immintrin.h>

#include <cstdint>

namespace fem::core::detail {

void kernelAvx2(std::int64_t depth, const double* a, const double* b, double* c,
                std::int64_t stride);

void kernelAvx2(std::int64_t depth, const double* a, const double* b, double* c,
                std::int64_t stride)
{
    __m256d c00 = _mm256_setzero_pd();
    __m256d c01 = _mm256_setzero_pd();
    __m256d c02 = _mm256_setzero_pd();
    __m256d c10 = _mm256_setzero_pd();
    __m256d c11 = _mm256_setzero_pd();
    __m256d c12 = _mm256_setzero_pd();
    __m256d c20 = _mm256_setzero_pd();
    __m256d c21 = _mm256_setzero_pd();
    __m256d c22 = _mm256_setzero_pd();
    __m256d c30 = _mm256_setzero_pd();
    __m256d c31 = _mm256_setzero_pd();
    __m256d c32 = _mm256_setzero_pd();
    for (std::int64_t k = 0; k < depth; ++k) {
        const __m256d a0 = _mm256_loadu_pd(a);
        const __m256d a1 = _mm256_loadu_pd(a + 4);
        const __m256d a2 = _mm256_loadu_pd(a + 8);
        __m256d x = _mm256_broadcast_sd(b);
        c00 = _mm256_fmadd_pd(a0, x, c00);
        c01 = _mm256_fmadd_pd(a1, x, c01);
        c02 = _mm256_fmadd_pd(a2, x, c02);
        x = _mm256_broadcast_sd(b + 1);
        c10 = _mm256_fmadd_pd(a0, x, c10);
        c11 = _mm256_fmadd_pd(a1, x, c11);
        c12 = _mm256_fmadd_pd(a2, x, c12);
        x = _mm256_broadcast_sd(b + 2);
        c20 = _mm256_fmadd_pd(a0, x, c20);
        c21 = _mm256_fmadd_pd(a1, x, c21);
        c22 = _mm256_fmadd_pd(a2, x, c22);
        x = _mm256_broadcast_sd(b + 3);
        c30 = _mm256_fmadd_pd(a0, x, c30);
        c31 = _mm256_fmadd_pd(a1, x, c31);
        c32 = _mm256_fmadd_pd(a2, x, c32);
        a += 12;
        b += 4;
    }
    _mm256_storeu_pd(c, _mm256_sub_pd(_mm256_loadu_pd(c), c00));
    _mm256_storeu_pd(c + 4, _mm256_sub_pd(_mm256_loadu_pd(c + 4), c01));
    _mm256_storeu_pd(c + 8, _mm256_sub_pd(_mm256_loadu_pd(c + 8), c02));
    c += stride;
    _mm256_storeu_pd(c, _mm256_sub_pd(_mm256_loadu_pd(c), c10));
    _mm256_storeu_pd(c + 4, _mm256_sub_pd(_mm256_loadu_pd(c + 4), c11));
    _mm256_storeu_pd(c + 8, _mm256_sub_pd(_mm256_loadu_pd(c + 8), c12));
    c += stride;
    _mm256_storeu_pd(c, _mm256_sub_pd(_mm256_loadu_pd(c), c20));
    _mm256_storeu_pd(c + 4, _mm256_sub_pd(_mm256_loadu_pd(c + 4), c21));
    _mm256_storeu_pd(c + 8, _mm256_sub_pd(_mm256_loadu_pd(c + 8), c22));
    c += stride;
    _mm256_storeu_pd(c, _mm256_sub_pd(_mm256_loadu_pd(c), c30));
    _mm256_storeu_pd(c + 4, _mm256_sub_pd(_mm256_loadu_pd(c + 4), c31));
    _mm256_storeu_pd(c + 8, _mm256_sub_pd(_mm256_loadu_pd(c + 8), c32));
}

} // namespace fem::core::detail
