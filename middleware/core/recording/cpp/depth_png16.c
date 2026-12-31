/* Optional lossless 16-bit depth PNG decoder for 640x400 and 640x480 cameras.
 * Caller owns one decoder per thread. No file I/O or process configuration. */
#include <libdeflate.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#if defined(__aarch64__) && !defined(PNG16_SCALAR)
#include <arm_neon.h>
#elif defined(__SSE2__) && !defined(PNG16_SCALAR)
#include <emmintrin.h>
#endif

enum { W = 640, MAX_H = 480, MAX_IN = 1024*1024, STRIDE = W*2+1 };
struct decoder {
    struct libdeflate_decompressor *z;
    uint8_t idat[MAX_IN], rows[MAX_H*STRIDE];
};
void *png16_new(void) {
    struct decoder *d = (struct decoder*)malloc(sizeof(*d));
    if (!d) return NULL;
    d->z = libdeflate_alloc_decompressor();
    if (!d->z) { free(d); return NULL; }
    return d;
}
void png16_free(struct decoder *d) {
    if (d) { libdeflate_free_decompressor(d->z); free(d); }
}
static inline uint32_t be32(const uint8_t *p) {
    return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | (uint32_t)p[2]<<8 | p[3];
}
/* PNG Sub adds each byte lane separately modulo 256. Prefix-sum 8 pixels
 * per vector, then propagate only the final high/low pair to the next group. */
static inline void sub_row(const uint8_t *src, uint16_t *out) {
#if defined(__aarch64__) && !defined(PNG16_SCALAR)
    const uint8x16_t zero = vdupq_n_u8(0);
    uint8x16_t carry = zero;
    for (int x = 0; x < W; x += 8) {
        uint8x16_t v = vld1q_u8(src + x*2);
        v = vaddq_u8(v, vextq_u8(zero, v, 14));
        v = vaddq_u8(v, vextq_u8(zero, v, 12));
        v = vaddq_u8(v, vextq_u8(zero, v, 8));
        v = vaddq_u8(v, carry);
        carry = vreinterpretq_u8_u16(vdupq_laneq_u16(vreinterpretq_u16_u8(v), 7));
        vst1q_u8((uint8_t*)(out+x), vrev16q_u8(v));
    }
#elif defined(__SSE2__) && !defined(PNG16_SCALAR)
    __m128i carry = _mm_setzero_si128();
    for (int x = 0; x < W; x += 8) {
        __m128i v = _mm_loadu_si128((const __m128i*)(src+x*2));
        v = _mm_add_epi8(v, _mm_slli_si128(v,2));
        v = _mm_add_epi8(v, _mm_slli_si128(v,4));
        v = _mm_add_epi8(v, _mm_slli_si128(v,8));
        v = _mm_add_epi8(v, carry);
        carry = _mm_shufflehi_epi16(v, 255);
        carry = _mm_unpackhi_epi64(carry, carry);
        _mm_storeu_si128((__m128i*)(out+x), _mm_or_si128(_mm_slli_epi16(v,8),_mm_srli_epi16(v,8)));
    }
#else
    uint8_t hi=0, lo=0;
    for (int x=0; x<W; x++) {
        hi += src[2*x]; lo += src[2*x+1];
        out[x] = ((uint16_t)hi<<8) | lo;
    }
#endif
}
/* Zero alone indicates success. On any other result discard the destination. */
int png16_decode(struct decoder *d, const uint8_t *src, size_t n, uint16_t *dst, size_t samples) {
    static const uint8_t signature[] = {137,80,78,71,13,10,26,10};
    if (!d || !src || !dst || n < 57 || n > MAX_IN || memcmp(src,signature,8)) return 1;
    if (be32(src+8)!=13 || memcmp(src+12,"IHDR",4) || be32(src+16)!=W ||
        src[24]!=16 || src[25] || src[26] || src[27] || src[28]) return 2;
    uint32_t h = be32(src+20);
    if ((h!=400 && h!=MAX_H) || samples != W*h) return 3;
    size_t pos=8, packed=0;
    int ended=0;
    while (n-pos >= 12) {
        const uint8_t *p = src+pos;
        size_t len = be32(p);
        if (len > n-pos-12) return 4;
        if (libdeflate_crc32(0, p+4, len+4) != be32(p+8+len)) return 5;
        if (pos==8) { /* already validated IHDR */ }
        else if (!memcmp(p+4,"IDAT",4)) {
            if (len > MAX_IN-packed) return 6;
            memcpy(d->idat+packed, p+8, len);
            packed += len;
        } else if (!memcmp(p+4,"IEND",4) && len==0 && pos+12==n) {
            ended=1; break;
        } else return 7;
        pos += len+12;
    }
    if (!ended || !packed) return 8;
    size_t used=0, produced=0, expected=(size_t)STRIDE*h;
    if (libdeflate_zlib_decompress_ex(d->z,d->idat,packed,d->rows,expected,
            &used,&produced)!=LIBDEFLATE_SUCCESS || used!=packed || produced!=expected) return 9;
    for (unsigned y=0; y<h; ++y) {
        const uint8_t *row = d->rows + STRIDE*y;
        uint16_t *out = dst+W*y;
        if (row[0]==1) sub_row(row+1,out);
        else if (row[0]==0) {
            for (unsigned x=0; x<W; x++) out[x]=((uint16_t)row[1+x*2]<<8)|row[2+x*2];
        } else return 10;
    }
    return 0;
}
