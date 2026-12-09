#define _POSIX_C_SOURCE 200809L

#include "sim_mods.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* ============================================================================
 * String, File & Config Parsing Helpers
 * ============================================================================ */

static void sm_str_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static char *sm_trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = '\0';
    return s;
}

static void sm_lower_copy(char *dst, size_t cap, const char *src) {
    if (!dst || cap == 0) return;
    size_t i = 0;
    if (src) {
        for (; src[i] != '\0' && i + 1 < cap; ++i) {
            dst[i] = (char)tolower((unsigned char)src[i]);
        }
    }
    dst[i] = '\0';
}

static bool sm_ends_with_ci(const char *s, const char *suf) {
    size_t ls = strlen(s), lf = strlen(suf);
    if (ls < lf) return false;
    const char *p = s + (ls - lf);
    for (size_t i = 0; i < lf; ++i) {
        if (tolower((unsigned char)p[i]) != tolower((unsigned char)suf[i])) return false;
    }
    return true;
}

static bool sm_file_exists(const char *path) {
    struct stat st;
    return (path && stat(path, &st) == 0 && S_ISREG(st.st_mode));
}

static bool sm_dir_exists(const char *path) {
    struct stat st;
    return (path && stat(path, &st) == 0 && S_ISDIR(st.st_mode));
}

static void sm_default_ui_theme(SimUiTheme *t) {
    t->accent_rgb[0] = 0.22f; t->accent_rgb[1] = 0.72f; t->accent_rgb[2] = 0.98f;
    t->bg_rgba[0]    = 0.03f; t->bg_rgba[1]    = 0.05f; t->bg_rgba[2]    = 0.09f; t->bg_rgba[3] = 0.78f;
    t->text_rgb[0]   = 0.92f; t->text_rgb[1]   = 0.97f; t->text_rgb[2]   = 1.00f;
}

const char *sim_part_category_name(SimPartCategory cat) {
    switch (cat) {
    case SIM_CAT_PODS:            return "PODS";
    case SIM_CAT_FUEL:            return "FUEL";
    case SIM_CAT_ENGINES:         return "ENGINES";
    case SIM_CAT_CONTROL:         return "CONTROL";
    case SIM_CAT_STRUCTURAL:      return "STRUCT";
    case SIM_CAT_AERO_GROUND:     return "AERO/GND";
    case SIM_CAT_UTILITY_SCIENCE: return "UTILITY";
    default:                      return "PARTS";
    }
}

const char *sim_part_skin_name(SimPartSkin skin) {
    switch (skin) {
    case SIM_SKIN_WHITE:    return "WHITE";
    case SIM_SKIN_ORANGE:   return "CRYO-ORANGE";
    case SIM_SKIN_STEEL:    return "STAINLESS";
    case SIM_SKIN_GOLD_MLI: return "GOLD-MLI";
    case SIM_SKIN_CARBON:   return "CARBON";
    default:                return "WHITE";
    }
}

void sim_part_skin_color(SimPartSkin skin, float out_rgb[3]) {
    switch (skin) {
    case SIM_SKIN_ORANGE:   out_rgb[0] = 0.84f; out_rgb[1] = 0.42f; out_rgb[2] = 0.16f; break;
    case SIM_SKIN_STEEL:    out_rgb[0] = 0.56f; out_rgb[1] = 0.59f; out_rgb[2] = 0.64f; break;
    case SIM_SKIN_GOLD_MLI: out_rgb[0] = 0.88f; out_rgb[1] = 0.72f; out_rgb[2] = 0.22f; break;
    case SIM_SKIN_CARBON:   out_rgb[0] = 0.16f; out_rgb[1] = 0.17f; out_rgb[2] = 0.20f; break;
    case SIM_SKIN_WHITE:
    default:                out_rgb[0] = 0.92f; out_rgb[1] = 0.93f; out_rgb[2] = 0.95f; break;
    }
}

/* ============================================================================
 * Pure-C Zero-Dependency Image Loader: PNG (RFC 1950/1951), BMP, TGA, PPM, RAW
 * ============================================================================ */

typedef struct {
    const uint8_t *buf;
    size_t len;
    size_t byte_pos;
    uint32_t bit_buf;
    int bit_cnt;
} SmBitReader;

static uint32_t sm_br_bits(SmBitReader *br, int n) {
    while (br->bit_cnt < n) {
        if (br->byte_pos >= br->len) return 0;
        br->bit_buf |= ((uint32_t)br->buf[br->byte_pos++]) << br->bit_cnt;
        br->bit_cnt += 8;
    }
    uint32_t v = br->bit_buf & ((1U << n) - 1U);
    br->bit_buf >>= n;
    br->bit_cnt -= n;
    return v;
}

static void sm_br_align(SmBitReader *br) {
    int rem = br->bit_cnt & 7;
    if (rem > 0) {
        br->bit_buf >>= rem;
        br->bit_cnt -= rem;
    }
}

#define SM_HUFF_MAXBITS 15
#define SM_HUFF_MAXSYMS 288

typedef struct {
    int count[SM_HUFF_MAXBITS + 1];
    int first_code[SM_HUFF_MAXBITS + 1];
    int first_sym[SM_HUFF_MAXBITS + 1];
    uint16_t syms[SM_HUFF_MAXSYMS];
} SmHuff;

static bool sm_huff_build(SmHuff *h, const uint8_t *lengths, int nsyms) {
    memset(h, 0, sizeof(*h));
    for (int i = 0; i < nsyms; ++i) {
        if (lengths[i] > SM_HUFF_MAXBITS) return false;
        h->count[lengths[i]]++;
    }
    h->count[0] = 0;
    int code = 0;
    int off = 0;
    int offsets[SM_HUFF_MAXBITS + 1];
    offsets[0] = 0;
    for (int bits = 1; bits <= SM_HUFF_MAXBITS; ++bits) {
        code = (code + h->count[bits - 1]) << 1;
        h->first_code[bits] = code;
        h->first_sym[bits]  = off;
        offsets[bits]       = off;
        off += h->count[bits];
    }
    if (off > SM_HUFF_MAXSYMS) return false;
    for (int i = 0; i < nsyms; ++i) {
        int l = lengths[i];
        if (l > 0) {
            h->syms[offsets[l]++] = (uint16_t)i;
        }
    }
    return true;
}

static int sm_huff_decode(SmBitReader *br, const SmHuff *h) {
    int code = 0;
    for (int bits = 1; bits <= SM_HUFF_MAXBITS; ++bits) {
        code = (code << 1) | (int)sm_br_bits(br, 1);
        int cnt = h->count[bits];
        if (cnt > 0 && code - h->first_code[bits] < cnt) {
            return (int)h->syms[h->first_sym[bits] + (code - h->first_code[bits])];
        }
    }
    return -1;
}

static bool sm_zlib_inflate(const uint8_t *src, size_t src_len,
                            uint8_t **out_buf, size_t *out_len) {
    if (src_len < 6) return false;
    uint8_t cmf = src[0], flg = src[1];
    if ((cmf & 0x0F) != 8 || (((uint32_t)cmf * 256U + flg) % 31U) != 0) return false;
    size_t pos = 2;
    if (flg & 0x20) pos += 4;
    if (pos >= src_len) return false;

    SmBitReader br = { src + pos, src_len - pos, 0, 0, 0 };
    size_t cap = src_len * 4U;
    if (cap < 4096U) cap = 4096U;
    uint8_t *dst = (uint8_t *)malloc(cap);
    if (!dst) return false;
    size_t dlen = 0;

    static const uint16_t len_base[29] = {
        3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258
    };
    static const uint8_t len_ext[29] = {
        0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0
    };
    static const uint16_t dist_base[30] = {
        1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,
        1025,1537,2049,3073,4097,6145,8193,12289,16385,24577
    };
    static const uint8_t dist_ext[30] = {
        0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13
    };
    static const uint8_t cl_order[19] = {
        16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15
    };

    bool final_blk = false;
    while (!final_blk) {
        final_blk = (sm_br_bits(&br, 1) != 0);
        uint32_t btype = sm_br_bits(&br, 2);
        if (btype == 0) {
            sm_br_align(&br);
            uint32_t len = sm_br_bits(&br, 16);
            uint32_t nlen = sm_br_bits(&br, 16);
            if ((len ^ 0xFFFFU) != nlen) { free(dst); return false; }
            if (dlen + len > cap) {
                while (dlen + len > cap) cap *= 2U;
                uint8_t *nd = (uint8_t *)realloc(dst, cap);
                if (!nd) { free(dst); return false; }
                dst = nd;
            }
            for (uint32_t i = 0; i < len; ++i) {
                dst[dlen++] = (uint8_t)sm_br_bits(&br, 8);
            }
        } else if (btype == 1 || btype == 2) {
            SmHuff lit_h, dist_h;
            uint8_t lit_l[288], dist_l[32];
            if (btype == 1) {
                for (int i = 0; i < 144; ++i) lit_l[i] = 8;
                for (int i = 144; i < 256; ++i) lit_l[i] = 9;
                for (int i = 256; i < 280; ++i) lit_l[i] = 7;
                for (int i = 280; i < 288; ++i) lit_l[i] = 8;
                for (int i = 0; i < 32; ++i) dist_l[i] = 5;
                sm_huff_build(&lit_h, lit_l, 288);
                sm_huff_build(&dist_h, dist_l, 32);
            } else {
                int hlit  = (int)sm_br_bits(&br, 5) + 257;
                int hdist = (int)sm_br_bits(&br, 5) + 1;
                int hclen = (int)sm_br_bits(&br, 4) + 4;
                if (hlit > 286 || hdist > 30) { free(dst); return false; }
                uint8_t cl_l[19];
                memset(cl_l, 0, sizeof(cl_l));
                for (int i = 0; i < hclen; ++i) cl_l[cl_order[i]] = (uint8_t)sm_br_bits(&br, 3);
                SmHuff cl_h;
                if (!sm_huff_build(&cl_h, cl_l, 19)) { free(dst); return false; }

                uint8_t all_l[320];
                int idx = 0, total = hlit + hdist;
                while (idx < total) {
                    int sym = sm_huff_decode(&br, &cl_h);
                    if (sym < 0) { free(dst); return false; }
                    if (sym < 16) {
                        all_l[idx++] = (uint8_t)sym;
                    } else if (sym == 16) {
                        if (idx == 0) { free(dst); return false; }
                        int rep = (int)sm_br_bits(&br, 2) + 3;
                        uint8_t prev = all_l[idx - 1];
                        while (rep-- > 0 && idx < total) all_l[idx++] = prev;
                    } else if (sym == 17) {
                        int rep = (int)sm_br_bits(&br, 3) + 3;
                        while (rep-- > 0 && idx < total) all_l[idx++] = 0;
                    } else if (sym == 18) {
                        int rep = (int)sm_br_bits(&br, 7) + 11;
                        while (rep-- > 0 && idx < total) all_l[idx++] = 0;
                    }
                }
                if (!sm_huff_build(&lit_h, all_l, hlit) ||
                    !sm_huff_build(&dist_h, all_l + hlit, hdist)) {
                    free(dst); return false;
                }
            }

            for (;;) {
                int sym = sm_huff_decode(&br, &lit_h);
                if (sym < 0) { free(dst); return false; }
                if (sym < 256) {
                    if (dlen + 1U > cap) {
                        cap *= 2U;
                        uint8_t *nd = (uint8_t *)realloc(dst, cap);
                        if (!nd) { free(dst); return false; }
                        dst = nd;
                    }
                    dst[dlen++] = (uint8_t)sym;
                } else if (sym == 256) {
                    break;
                } else {
                    int li = sym - 257;
                    if (li < 0 || li >= 29) { free(dst); return false; }
                    uint32_t length = len_base[li] + sm_br_bits(&br, len_ext[li]);
                    int di = sm_huff_decode(&br, &dist_h);
                    if (di < 0 || di >= 30) { free(dst); return false; }
                    uint32_t dist = dist_base[di] + sm_br_bits(&br, dist_ext[di]);
                    if (dist == 0 || dist > dlen) { free(dst); return false; }
                    if (dlen + length > cap) {
                        while (dlen + length > cap) cap *= 2U;
                        uint8_t *nd = (uint8_t *)realloc(dst, cap);
                        if (!nd) { free(dst); return false; }
                        dst = nd;
                    }
                    for (uint32_t k = 0; k < length; ++k) {
                        dst[dlen] = dst[dlen - dist];
                        dlen++;
                    }
                }
            }
        } else {
            free(dst);
            return false;
        }
    }

    *out_buf = dst;
    *out_len = dlen;
    return true;
}

static uint32_t sm_read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint32_t sm_read_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t sm_read_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint8_t sm_paeth(int a, int b, int c) {
    int p = a + b - c;
    int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    if (pa <= pb && pa <= pc) return (uint8_t)a;
    if (pb <= pc) return (uint8_t)b;
    return (uint8_t)c;
}

static bool sm_decode_png(const uint8_t *data, size_t sz,
                          uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    static const uint8_t sig[8] = { 137, 80, 78, 71, 13, 10, 26, 10 };
    if (sz < 33 || memcmp(data, sig, 8) != 0) return false;

    uint32_t w = 0, h = 0;
    uint8_t bit_depth = 0, col_type = 0, interlace = 0;
    uint8_t pal[256 * 3];
    bool has_pal = false;

    uint8_t *idat = NULL;
    size_t idat_len = 0, idat_cap = 0;

    size_t pos = 8;
    while (pos + 12 <= sz) {
        uint32_t clen = sm_read_be32(data + pos);
        const uint8_t *ctype = data + pos + 4;
        const uint8_t *cdata = data + pos + 8;
        if (pos + 12 + clen > sz) break;

        if (memcmp(ctype, "IHDR", 4) == 0 && clen >= 13) {
            w = sm_read_be32(cdata + 0);
            h = sm_read_be32(cdata + 4);
            bit_depth = cdata[8];
            col_type  = cdata[9];
            interlace = cdata[12];
        } else if (memcmp(ctype, "PLTE", 4) == 0 && clen <= sizeof(pal)) {
            memcpy(pal, cdata, clen);
            has_pal = true;
        } else if (memcmp(ctype, "IDAT", 4) == 0 && clen > 0) {
            if (idat_len + clen > idat_cap) {
                size_t ncap = idat_cap ? idat_cap * 2U : (clen * 2U);
                while (ncap < idat_len + clen) ncap *= 2U;
                uint8_t *ni = (uint8_t *)realloc(idat, ncap);
                if (!ni) { free(idat); return false; }
                idat = ni;
                idat_cap = ncap;
            }
            memcpy(idat + idat_len, cdata, clen);
            idat_len += clen;
        } else if (memcmp(ctype, "IEND", 4) == 0) {
            break;
        }
        pos += 12 + (size_t)clen;
    }

    if (w == 0 || h == 0 || w > 8192 || h > 8192 || bit_depth != 8 || interlace != 0 || !idat) {
        free(idat);
        return false;
    }

    uint32_t bpp = 0;
    if (col_type == 0) bpp = 1;
    else if (col_type == 2) bpp = 3;
    else if (col_type == 3 && has_pal) bpp = 1;
    else if (col_type == 4) bpp = 2;
    else if (col_type == 6) bpp = 4;
    else { free(idat); return false; }

    uint8_t *raw = NULL;
    size_t raw_len = 0;
    bool ok_inf = sm_zlib_inflate(idat, idat_len, &raw, &raw_len);
    free(idat);
    size_t stride = (size_t)w * bpp;
    if (!ok_inf || raw_len < (stride + 1U) * (size_t)h) {
        free(raw);
        return false;
    }

    uint8_t *rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4U);
    uint8_t *prev = (uint8_t *)calloc(stride, 1);
    uint8_t *curr = (uint8_t *)calloc(stride, 1);
    if (!rgba || !prev || !curr) {
        free(raw); free(rgba); free(prev); free(curr);
        return false;
    }

    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t *row = raw + (size_t)y * (stride + 1U);
        uint8_t ftype = row[0];
        const uint8_t *in = row + 1;
        for (size_t i = 0; i < stride; ++i) {
            uint8_t a = (i >= bpp) ? curr[i - bpp] : 0;
            uint8_t b = prev[i];
            uint8_t c = (i >= bpp) ? prev[i - bpp] : 0;
            uint8_t v = in[i];
            if (ftype == 1)      v = (uint8_t)(v + a);
            else if (ftype == 2) v = (uint8_t)(v + b);
            else if (ftype == 3) v = (uint8_t)(v + ((a + b) >> 1));
            else if (ftype == 4) v = (uint8_t)(v + sm_paeth(a, b, c));
            curr[i] = v;
        }
        uint8_t *dst_row = rgba + (size_t)y * (size_t)w * 4U;
        for (uint32_t x = 0; x < w; ++x) {
            uint8_t *d = dst_row + (size_t)x * 4U;
            if (col_type == 6) {
                memcpy(d, curr + (size_t)x * 4U, 4);
            } else if (col_type == 2) {
                d[0] = curr[x * 3 + 0]; d[1] = curr[x * 3 + 1]; d[2] = curr[x * 3 + 2]; d[3] = 255;
            } else if (col_type == 0) {
                d[0] = d[1] = d[2] = curr[x]; d[3] = 255;
            } else if (col_type == 4) {
                d[0] = d[1] = d[2] = curr[x * 2 + 0]; d[3] = curr[x * 2 + 1];
            } else if (col_type == 3) {
                uint8_t idx = curr[x];
                d[0] = pal[idx * 3 + 0]; d[1] = pal[idx * 3 + 1]; d[2] = pal[idx * 3 + 2]; d[3] = 255;
            }
        }
        uint8_t *tmp = prev; prev = curr; curr = tmp;
    }

    free(raw); free(prev); free(curr);
    *out_rgba = rgba;
    *out_w = w;
    *out_h = h;
    return true;
}

static bool sm_decode_bmp(const uint8_t *data, size_t sz,
                          uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    if (sz < 54 || data[0] != 'B' || data[1] != 'M') return false;
    uint32_t px_off = sm_read_le32(data + 10);
    int32_t w = (int32_t)sm_read_le32(data + 18);
    int32_t h_raw = (int32_t)sm_read_le32(data + 22);
    uint16_t bpp = sm_read_le16(data + 28);
    uint32_t comp = sm_read_le32(data + 30);
    bool top_down = (h_raw < 0);
    int32_t h = top_down ? -h_raw : h_raw;
    if (w <= 0 || h <= 0 || w > 8192 || h > 8192 || (bpp != 24 && bpp != 32) || comp != 0) return false;

    uint32_t bytes_pp = bpp / 8U;
    size_t row_stride = (((size_t)w * bytes_pp + 3U) & ~3U);
    if ((size_t)px_off + row_stride * (size_t)h > sz) return false;

    uint8_t *rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4U);
    if (!rgba) return false;
    for (int32_t y = 0; y < h; ++y) {
        int32_t sy = top_down ? y : (h - 1 - y);
        const uint8_t *src = data + px_off + (size_t)sy * row_stride;
        uint8_t *dst = rgba + (size_t)y * (size_t)w * 4U;
        for (int32_t x = 0; x < w; ++x) {
            dst[x * 4 + 0] = src[x * bytes_pp + 2];
            dst[x * 4 + 1] = src[x * bytes_pp + 1];
            dst[x * 4 + 2] = src[x * bytes_pp + 0];
            dst[x * 4 + 3] = (bytes_pp == 4) ? src[x * bytes_pp + 3] : 255U;
        }
    }
    *out_rgba = rgba; *out_w = (uint32_t)w; *out_h = (uint32_t)h;
    return true;
}

static bool sm_decode_tga(const uint8_t *data, size_t sz,
                          uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    if (sz < 18 || data[2] != 2) return false; /* Uncompressed true-color TGA */
    uint32_t id_len = data[0];
    uint32_t w = sm_read_le16(data + 12);
    uint32_t h = sm_read_le16(data + 14);
    uint32_t bpp = data[16];
    bool top_down = ((data[17] & 0x20U) != 0);
    if (w == 0 || h == 0 || w > 8192 || h > 8192 || (bpp != 24 && bpp != 32)) return false;
    uint32_t bytes_pp = bpp / 8U;
    size_t px_off = 18U + id_len;
    if (px_off + (size_t)w * (size_t)h * bytes_pp > sz) return false;

    uint8_t *rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4U);
    if (!rgba) return false;
    for (uint32_t y = 0; y < h; ++y) {
        uint32_t sy = top_down ? y : (h - 1U - y);
        const uint8_t *src = data + px_off + (size_t)sy * (size_t)w * bytes_pp;
        uint8_t *dst = rgba + (size_t)y * (size_t)w * 4U;
        for (uint32_t x = 0; x < w; ++x) {
            dst[x * 4 + 0] = src[x * bytes_pp + 2];
            dst[x * 4 + 1] = src[x * bytes_pp + 1];
            dst[x * 4 + 2] = src[x * bytes_pp + 0];
            dst[x * 4 + 3] = (bytes_pp == 4) ? src[x * bytes_pp + 3] : 255U;
        }
    }
    *out_rgba = rgba; *out_w = w; *out_h = h;
    return true;
}

static bool sm_decode_ppm(const uint8_t *data, size_t sz,
                          uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    if (sz < 12 || data[0] != 'P' || data[1] != '6') return false;
    size_t pos = 2;
    uint32_t hdr[3] = {0, 0, 0};
    int hi = 0;
    while (pos < sz && hi < 3) {
        while (pos < sz && isspace(data[pos])) pos++;
        if (pos < sz && data[pos] == '#') {
            while (pos < sz && data[pos] != '\n') pos++;
            continue;
        }
        uint32_t val = 0;
        bool any = false;
        while (pos < sz && isdigit(data[pos])) {
            val = val * 10U + (uint32_t)(data[pos++] - '0');
            any = true;
        }
        if (!any) return false;
        hdr[hi++] = val;
    }
    if (hi < 3 || pos >= sz || hdr[0] == 0 || hdr[1] == 0 || hdr[0] > 8192 || hdr[1] > 8192 || hdr[2] != 255) {
        return false;
    }
    pos++; /* Single whitespace delimiter */
    uint32_t w = hdr[0], h = hdr[1];
    if (pos + (size_t)w * (size_t)h * 3U > sz) return false;
    uint8_t *rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4U);
    if (!rgba) return false;
    const uint8_t *src = data + pos;
    for (size_t i = 0; i < (size_t)w * (size_t)h; ++i) {
        rgba[i * 4 + 0] = src[i * 3 + 0];
        rgba[i * 4 + 1] = src[i * 3 + 1];
        rgba[i * 4 + 2] = src[i * 3 + 2];
        rgba[i * 4 + 3] = 255U;
    }
    *out_rgba = rgba; *out_w = w; *out_h = h;
    return true;
}

static bool sm_decode_raw(const uint8_t *data, size_t sz, uint32_t hint_w, uint32_t hint_h,
                          uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    /* Optional 12-byte ORAW header: "ORAW" + uint32 w + uint32 h + RGBA8 payload */
    if (sz >= 12 && memcmp(data, "ORAW", 4) == 0) {
        uint32_t w = sm_read_le32(data + 4);
        uint32_t h = sm_read_le32(data + 8);
        if (w > 0 && h > 0 && w <= 8192 && h <= 8192 && sz >= 12U + (size_t)w * (size_t)h * 4U) {
            uint8_t *rgba = (uint8_t *)malloc((size_t)w * (size_t)h * 4U);
            if (!rgba) return false;
            memcpy(rgba, data + 12, (size_t)w * (size_t)h * 4U);
            *out_rgba = rgba; *out_w = w; *out_h = h;
            return true;
        }
    }
    uint32_t w = hint_w, h = hint_h;
    if (w == 0 || h == 0) {
        /* Infer common square (N x N) or equirectangular (2N x N) RGBA8 sizes */
        uint32_t px4 = (uint32_t)(sz / 4U);
        uint32_t sq = (uint32_t)(sqrt((double)px4) + 0.5);
        uint32_t eq = (uint32_t)(sqrt((double)(px4 / 2U)) + 0.5);
        if ((size_t)sq * sq * 4U == sz && sq > 0) { w = sq; h = sq; }
        else if ((size_t)(eq * 2U) * eq * 4U == sz && eq > 0) { w = eq * 2U; h = eq; }
        else return false;
    }
    size_t n_px = (size_t)w * (size_t)h;
    if (sz == n_px * 4U) {
        uint8_t *rgba = (uint8_t *)malloc(n_px * 4U);
        if (!rgba) return false;
        memcpy(rgba, data, n_px * 4U);
        *out_rgba = rgba; *out_w = w; *out_h = h;
        return true;
    }
    if (sz == n_px * 3U) {
        uint8_t *rgba = (uint8_t *)malloc(n_px * 4U);
        if (!rgba) return false;
        for (size_t i = 0; i < n_px; ++i) {
            rgba[i * 4 + 0] = data[i * 3 + 0];
            rgba[i * 4 + 1] = data[i * 3 + 1];
            rgba[i * 4 + 2] = data[i * 3 + 2];
            rgba[i * 4 + 3] = 255U;
        }
        *out_rgba = rgba; *out_w = w; *out_h = h;
        return true;
    }
    return false;
}

bool sim_mods_load_image_rgba(const char *path, uint32_t hint_w, uint32_t hint_h,
                              uint8_t **out_rgba, uint32_t *out_w, uint32_t *out_h) {
    if (!path || !out_rgba || !out_w || !out_h) return false;
    *out_rgba = NULL; *out_w = 0; *out_h = 0;

    FILE *f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    long lsz = ftell(f);
    if (lsz <= 0 || lsz > 64L * 1024L * 1024L) { fclose(f); return false; }
    rewind(f);
    size_t sz = (size_t)lsz;
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) { fclose(f); return false; }
    if (fread(buf, 1, sz, f) != sz) { free(buf); fclose(f); return false; }
    fclose(f);

    bool ok = false;
    if (sm_ends_with_ci(path, ".png"))      ok = sm_decode_png(buf, sz, out_rgba, out_w, out_h);
    else if (sm_ends_with_ci(path, ".bmp")) ok = sm_decode_bmp(buf, sz, out_rgba, out_w, out_h);
    else if (sm_ends_with_ci(path, ".tga")) ok = sm_decode_tga(buf, sz, out_rgba, out_w, out_h);
    else if (sm_ends_with_ci(path, ".ppm")) ok = sm_decode_ppm(buf, sz, out_rgba, out_w, out_h);
    else if (sm_ends_with_ci(path, ".raw")) ok = sm_decode_raw(buf, sz, hint_w, hint_h, out_rgba, out_w, out_h);
    else {
        ok = sm_decode_png(buf, sz, out_rgba, out_w, out_h) ||
             sm_decode_bmp(buf, sz, out_rgba, out_w, out_h) ||
             sm_decode_tga(buf, sz, out_rgba, out_w, out_h) ||
             sm_decode_ppm(buf, sz, out_rgba, out_w, out_h) ||
             sm_decode_raw(buf, sz, hint_w, hint_h, out_rgba, out_w, out_h);
    }
    free(buf);
    return ok;
}

/* Bilinear resample RGBA8 into dst_w x dst_h; channel_mask selects channels to overwrite (bit 0..3) */
static void sm_blit_resample_rgba(const uint8_t *src, uint32_t sw, uint32_t sh,
                                  uint8_t *dst, uint32_t dw, uint32_t dh,
                                  uint32_t channel_mask, int src_single_ch, int dst_single_ch) {
    if (!src || !dst || sw == 0 || sh == 0 || dw == 0 || dh == 0) return;
    for (uint32_t y = 0; y < dh; ++y) {
        float fy = ((float)y + 0.5f) * ((float)sh / (float)dh) - 0.5f;
        int y0 = (int)floorf(fy);
        float ty = fy - (float)y0;
        if (y0 < 0) { y0 = 0; ty = 0.0f; }
        int y1 = y0 + 1;
        if (y1 >= (int)sh) y1 = (int)sh - 1;

        for (uint32_t x = 0; x < dw; ++x) {
            float fx = ((float)x + 0.5f) * ((float)sw / (float)dw) - 0.5f;
            int x0 = (int)floorf(fx);
            float tx = fx - (float)x0;
            if (x0 < 0) { x0 = 0; tx = 0.0f; }
            int x1 = x0 + 1;
            if (x1 >= (int)sw) x1 = (int)sw - 1;

            const uint8_t *p00 = src + ((size_t)y0 * sw + (size_t)x0) * 4U;
            const uint8_t *p10 = src + ((size_t)y0 * sw + (size_t)x1) * 4U;
            const uint8_t *p01 = src + ((size_t)y1 * sw + (size_t)x0) * 4U;
            const uint8_t *p11 = src + ((size_t)y1 * sw + (size_t)x1) * 4U;
            uint8_t *out = dst + ((size_t)y * dw + (size_t)x) * 4U;

            if (src_single_ch >= 0 && dst_single_ch >= 0) {
                float a = (float)p00[src_single_ch] * (1.0f - tx) + (float)p10[src_single_ch] * tx;
                float b = (float)p01[src_single_ch] * (1.0f - tx) + (float)p11[src_single_ch] * tx;
                float v = a * (1.0f - ty) + b * ty;
                out[dst_single_ch] = (uint8_t)(v + 0.5f);
            } else {
                for (int c = 0; c < 4; ++c) {
                    if ((channel_mask & (1U << c)) == 0) continue;
                    float a = (float)p00[c] * (1.0f - tx) + (float)p10[c] * tx;
                    float b = (float)p01[c] * (1.0f - tx) + (float)p11[c] * tx;
                    float v = a * (1.0f - ty) + b * ty;
                    out[c] = (uint8_t)(v + 0.5f);
                }
            }
        }
    }
}

/* ============================================================================
 * Rich Stock Part Catalog (36 KSP-Grade Parts across 7 VAB/SPH Categories)
 * ============================================================================ */

static SimPartCatalogEntry *sm_add_catalog_part(SimModManager *mgr, const char *id,
                                                const char *title, const char *desc,
                                                const char *mod_src, SimPartCategory cat,
                                                SimPartSkin skin, SimPartType ptype,
                                                float r_bot, float r_top, float h,
                                                double dry_kg, double fuel_kg,
                                                double thr_sl, double thr_vac,
                                                double isp_sl, double isp_vac) {
    /* Override existing entry if ID already exists (enables mod part rebalancing!) */
    SimPartCatalogEntry *dst = NULL;
    for (uint32_t i = 0; i < mgr->catalog_count; ++i) {
        if (strcmp(mgr->catalog[i].id, id) == 0) {
            dst = &mgr->catalog[i];
            break;
        }
    }
    if (!dst) {
        if (mgr->catalog_count >= SIM_MODS_MAX_PARTS) return NULL;
        dst = &mgr->catalog[mgr->catalog_count++];
    }
    memset(dst, 0, sizeof(*dst));
    sm_str_copy(dst->id, sizeof(dst->id), id);
    sm_str_copy(dst->title, sizeof(dst->title), title);
    sm_str_copy(dst->desc, sizeof(dst->desc), desc);
    sm_str_copy(dst->mod_source, sizeof(dst->mod_source), mod_src);
    dst->category = cat;
    dst->default_skin = skin;
    dst->stack_attachable = true;

    dst->spec.type = ptype;
    dst->spec.radius_m = r_bot;
    dst->spec.top_radius_m = r_top;
    dst->spec.height_m = h;
    dst->spec.symmetry = 1;
    sim_part_skin_color(skin, dst->spec.color);
    dst->spec.dry_mass_kg = dry_kg;
    dst->spec.fuel_cap_kg = fuel_kg;
    dst->spec.thrust_sl_n = thr_sl;
    dst->spec.thrust_vac_n = thr_vac;
    dst->spec.isp_sl_s = isp_sl;
    dst->spec.isp_vac_s = isp_vac;
    return dst;
}

static void sm_populate_stock_catalog(SimModManager *mgr) {
    SimPartCatalogEntry *e;

    /* 1. PODS (Command Capsules, Probes, Spaceplane Cockpit) */
    e = sm_add_catalog_part(mgr, "pod_mk1", "Mk1 Command Pod", "1-crew reentry capsule with gyro",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_WHITE, SIM_PART_CAPSULE,
                            0.625f, 0.312f, 1.45f, 840.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 5.0; e->electric_cap_ec = 50.0; e->monoprop_cap_kg = 40.0; }

    e = sm_add_catalog_part(mgr, "pod_mk3", "Mk3 Crew Capsule", "3-crew heavy orbital capsule + TPS",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_WHITE, SIM_PART_CAPSULE,
                            1.85f, 0.48f, 3.60f, 4200.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 18.0; e->electric_cap_ec = 200.0; e->monoprop_cap_kg = 180.0; }

    e = sm_add_catalog_part(mgr, "pod_dragon", "Orion-X Crew Pod", "2.5m 4-crew deep-space capsule + IDSS nose",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_WHITE, SIM_PART_CAPSULE,
                            1.25f, 0.42f, 2.75f, 2650.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 15.0; e->electric_cap_ec = 180.0; e->monoprop_cap_kg = 140.0; }

    e = sm_add_catalog_part(mgr, "probe_okto", "OKTO Probe Core", "Uncrewed autonomous avionics core",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_GOLD_MLI, SIM_PART_CAPSULE,
                            0.45f, 0.45f, 0.55f, 120.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 2.0; e->electric_cap_ec = 60.0; }

    e = sm_add_catalog_part(mgr, "pod_lander", "Mk2 Lander Can", "Lightweight 2-crew lunar lander cabin",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_GOLD_MLI, SIM_PART_CAPSULE,
                            1.25f, 1.05f, 1.85f, 1450.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 12.0; e->electric_cap_ec = 140.0; e->monoprop_cap_kg = 110.0; }

    e = sm_add_catalog_part(mgr, "cockpit_sph", "Mk2 Spaceplane Cockpit", "Aerodynamic 2-crew SPH flight deck",
                            "Stock", SIM_CAT_PODS, SIM_SKIN_WHITE, SIM_PART_CAPSULE,
                            1.25f, 0.30f, 3.80f, 2100.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 14.0; e->electric_cap_ec = 150.0; e->lift_area_m2 = 2.8; }

    /* 2. FUEL TANKS (0.625m / 1.25m / 2.5m / 3.75m, Adapters, MonoProp, Xenon) */
    sm_add_catalog_part(mgr, "tank_0625", "FT-100 Micro Tank", "0.625m satellite propellant tank",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_GOLD_MLI, SIM_PART_TANK,
                        0.3125f, 0.3125f, 1.8f, 140.0, 1200.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_125_short", "FT-400 Medium Tank", "1.25m LFO tank (4.5t fuel)",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        0.625f, 0.625f, 3.6f, 450.0, 4500.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_125_long", "FT-800 Long Tank", "1.25m long stage tank (12t fuel)",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        0.625f, 0.625f, 7.2f, 1100.0, 12000.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_250_std", "X200-32 Core Tank", "2.5m orbital core tank (48t fuel)",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        1.25f, 1.25f, 10.5f, 3200.0, 48000.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_250_orange", "Jumbo-64 Cryo Tank", "2.5m orange foam cryogenic tank (96t)",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_ORANGE, SIM_PART_TANK,
                        1.25f, 1.25f, 16.0f, 5400.0, 96000.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_375_heavy", "S3-14400 Heavy Tank", "3.75m super-heavy booster tank (280t)",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        1.875f, 1.875f, 22.0f, 14500.0, 280000.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_adapter_25_125", "C7 Adapter 2.5->1.25m", "2.5m to 1.25m tapered fuel adapter",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        1.25f, 0.625f, 3.0f, 780.0, 8400.0, 0, 0, 0, 0);
    sm_add_catalog_part(mgr, "tank_adapter_375_25", "S3 Adapter 3.75->2.5m", "3.75m to 2.5m heavy tapered fuel adapter",
                        "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                        1.875f, 1.25f, 3.6f, 1650.0, 24000.0, 0, 0, 0, 0);
    e = sm_add_catalog_part(mgr, "tank_monoprop", "FL-R25 RCS Tank", "Pressurized MonoPropellant tank (450kg)",
                            "Stock", SIM_CAT_FUEL, SIM_SKIN_WHITE, SIM_PART_TANK,
                            1.25f, 1.25f, 1.2f, 180.0, 0.0, 0, 0, 0, 0);
    if (e) { e->monoprop_cap_kg = 450.0; }
    e = sm_add_catalog_part(mgr, "tank_xenon", "PB-X750 Xenon Tank", "High-pressure Xenon gas for ion drives",
                            "Stock", SIM_CAT_FUEL, SIM_SKIN_STEEL, SIM_PART_TANK,
                            0.625f, 0.625f, 1.0f, 95.0, 620.0, 0, 0, 0, 0);
    if (e) { e->xenon_cap_kg = 620.0; }

    /* 3. ENGINES (Atmospheric TVC, Cluster, Vacuum, SRBs, Ion, Turbojet) */
    sm_add_catalog_part(mgr, "eng_swivel", "LV-T45 Swivel", "1.25m gimbaled TVC atmospheric LFO engine",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        0.58f, 0.625f, 1.65f, 950.0, 0.0, 420.0e3, 495.0e3, 285.0, 325.0);
    sm_add_catalog_part(mgr, "eng_terrier", "LV-909 Terrier", "1.25m high-Isp vacuum lander engine",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        0.52f, 0.625f, 1.15f, 420.0, 0.0, 95.0e3, 210.0e3, 220.0, 355.0);
    sm_add_catalog_part(mgr, "eng_mainsail", "RE-M3 Mainsail", "2.5m high-thrust core booster engine",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        1.15f, 1.25f, 2.40f, 3400.0, 0.0, 2.85e6, 3.25e6, 290.0, 328.0);
    sm_add_catalog_part(mgr, "eng_poodle", "RE-L10 Poodle", "2.5m orbital transfer vacuum engine",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        1.05f, 1.25f, 1.85f, 1250.0, 0.0, 380.0e3, 860.0e3, 240.0, 375.0);
    sm_add_catalog_part(mgr, "eng_cluster9", "Octa-9 Heavy Cluster", "3.75m 9-nozzle booster cluster with roll TVC",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        1.70f, 1.875f, 2.80f, 5200.0, 0.0, 7.60e6, 8.45e6, 292.0, 328.0);
    sm_add_catalog_part(mgr, "eng_spark", "48-7S Spark Micro", "0.625m compact probe & lander engine",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_CARBON, SIM_PART_ENGINE,
                        0.30f, 0.32f, 0.72f, 130.0, 0.0, 28.0e3, 62.0e3, 265.0, 330.0);
    sm_add_catalog_part(mgr, "eng_nerv", "LV-N Nerv Nuclear", "1.25m 800s Isp nuclear thermal transfer drive",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_STEEL, SIM_PART_ENGINE,
                        0.58f, 0.625f, 2.65f, 2900.0, 0.0, 40.0e3, 160.0e3, 185.0, 800.0);
    sm_add_catalog_part(mgr, "eng_draco_ntp", "DRACO-250 Nuclear", "2.5m 850s Isp heavy Mars/Jupiter NTP drive",
                        "Stock", SIM_CAT_ENGINES, SIM_SKIN_STEEL, SIM_PART_ENGINE,
                        1.10f, 1.25f, 3.85f, 6400.0, 0.0, 95.0e3, 520.0e3, 195.0, 850.0);
    e = sm_add_catalog_part(mgr, "srb_hammer", "RT-10 Hammer SRB", "Solid rocket booster (radial/inline)",
                            "Stock", SIM_CAT_ENGINES, SIM_SKIN_ORANGE, SIM_PART_BOOSTER,
                            0.625f, 0.625f, 9.0f, 1100.0, 14000.0, 680.0e3, 760.0e3, 255.0, 280.0);
    if (e) { e->radial_attachable = true; }
    e = sm_add_catalog_part(mgr, "srb_thumper", "BACC Thumper SRB", "Mid-size high-impulse solid side booster",
                            "Stock", SIM_CAT_ENGINES, SIM_SKIN_ORANGE, SIM_PART_BOOSTER,
                            0.78f, 0.78f, 13.0f, 2100.0, 28000.0, 1.35e6, 1.52e6, 260.0, 286.0);
    if (e) { e->radial_attachable = true; }
    e = sm_add_catalog_part(mgr, "srb_clydesdale", "S2-33 Clydesdale SRB", "Heavy shuttle-class solid booster",
                            "Stock", SIM_CAT_ENGINES, SIM_SKIN_ORANGE, SIM_PART_BOOSTER,
                            0.95f, 0.95f, 17.5f, 3800.0, 48000.0, 2.25e6, 2.55e6, 265.0, 292.0);
    if (e) { e->radial_attachable = true; }
    e = sm_add_catalog_part(mgr, "eng_ion_dawn", "IX-6315 Dawn Ion", "Ultra-high 4200s Isp Xenon ion thruster",
                            "Stock", SIM_CAT_ENGINES, SIM_SKIN_STEEL, SIM_PART_ENGINE,
                            0.3125f, 0.3125f, 0.65f, 180.0, 0.0, 2.0e3, 18.0e3, 1200.0, 4200.0);
    if (e) { e->is_ion_engine = true; }
    e = sm_add_catalog_part(mgr, "eng_turbojet", "J-404 Panther Turbojet", "High-efficiency atmospheric jet for SPH planes",
                            "Stock", SIM_CAT_ENGINES, SIM_SKIN_STEEL, SIM_PART_ENGINE,
                            0.625f, 0.625f, 2.20f, 1150.0, 0.0, 320.0e3, 12.0e3, 3800.0, 150.0);
    if (e) { e->is_jet_engine = true; e->radial_attachable = true; }

    /* 4. CONTROL & DOCKING (Reaction Wheels, RCS, Docking Ports) */
    e = sm_add_catalog_part(mgr, "rw_250", "Adv. Reaction Wheel", "High-torque 2.5m attitude stabilizer",
                            "Stock", SIM_CAT_CONTROL, SIM_SKIN_CARBON, SIM_PART_DECOUPLER,
                            1.25f, 1.25f, 0.55f, 240.0, 0.0, 0, 0, 0, 0);
    if (e) { e->torque_knm = 35.0; }
    e = sm_add_catalog_part(mgr, "rcs_quad", "RV-105 RCS Thruster", "4-way MonoProp maneuvering block",
                            "Stock", SIM_CAT_CONTROL, SIM_SKIN_STEEL, SIM_PART_RCS_BLOCK,
                            0.18f, 0.14f, 0.42f, 45.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; }
    e = sm_add_catalog_part(mgr, "dock_jr", "Clamp-O-Tron Jr.", "0.625m IDSS magnetic docking port",
                            "Stock", SIM_CAT_CONTROL, SIM_SKIN_STEEL, SIM_PART_DOCKING_PORT,
                            0.35f, 0.3125f, 0.30f, 80.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_docking_port = true; }
    e = sm_add_catalog_part(mgr, "dock_std", "Clamp-O-Tron Port", "1.25m NASA IDSS orbital docking port",
                            "Stock", SIM_CAT_CONTROL, SIM_SKIN_STEEL, SIM_PART_DOCKING_PORT,
                            0.625f, 0.60f, 0.42f, 180.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_docking_port = true; }
    e = sm_add_catalog_part(mgr, "dock_sr", "Clamp-O-Tron Sr.", "2.5m heavy ISS station docking ring",
                            "Stock", SIM_CAT_CONTROL, SIM_SKIN_STEEL, SIM_PART_DOCKING_PORT,
                            1.25f, 1.20f, 0.55f, 420.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_docking_port = true; }

    /* 5. STRUCTURAL, DECOUPLERS & THERMAL (Inline, Ring, Radial Decouplers, Heat Shields, Fairings) */
    e = sm_add_catalog_part(mgr, "dec_0625", "TD-06 Micro Decoupler", "0.625m lightweight probe separator",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_DECOUPLER,
                            0.3125f, 0.3125f, 0.42f, 45.0, 0.0, 0, 0, 0, 0);
    if (e) { e->eject_force_kn = 55.0; }
    e = sm_add_catalog_part(mgr, "dec_125", "TD-12 Decoupler", "1.25m pyrotechnic stage separator",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_DECOUPLER,
                            0.625f, 0.625f, 0.75f, 120.0, 0.0, 0, 0, 0, 0);
    if (e) { e->eject_force_kn = 120.0; }
    e = sm_add_catalog_part(mgr, "sep_ring_250", "TS-25 Slim Separator", "2.5m low-profile dual-sided separator ring",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_STEEL, SIM_PART_DECOUPLER,
                            1.25f, 1.25f, 0.52f, 260.0, 0.0, 0, 0, 0, 0);
    if (e) { e->eject_force_kn = 210.0; }
    e = sm_add_catalog_part(mgr, "dec_250", "TD-25 Interstage", "2.5m aerodynamic interstage decoupler",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_DECOUPLER,
                            1.25f, 1.25f, 1.80f, 480.0, 0.0, 0, 0, 0, 0);
    if (e) { e->eject_force_kn = 280.0; }
    e = sm_add_catalog_part(mgr, "dec_375", "TD-37 Heavy Skirt", "3.75m heavy interstage pyro ring",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_DECOUPLER,
                            1.875f, 1.875f, 2.60f, 1100.0, 0.0, 0, 0, 0, 0);
    if (e) { e->eject_force_kn = 520.0; }
    e = sm_add_catalog_part(mgr, "dec_rad_tt38k", "TT-38K Radial Decoupler", "Side hydraulic decoupler for SRBs & tanks",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_STEEL, SIM_PART_RADIAL_DECOUPLER,
                            0.24f, 0.24f, 1.45f, 65.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->eject_force_kn = 140.0; }
    e = sm_add_catalog_part(mgr, "dec_rad_tt70", "TT-70 Heavy Radial Pylon", "Extended heavy-duty booster separation pylon",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_STEEL, SIM_PART_RADIAL_DECOUPLER,
                            0.36f, 0.36f, 2.20f, 140.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->eject_force_kn = 260.0; }
    e = sm_add_catalog_part(mgr, "shield_125", "Heat Shield 1.25m", "Ablative reentry thermal shield for Mk1 pods",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_HEAT_SHIELD,
                            0.65f, 0.625f, 0.34f, 160.0, 0.0, 0, 0, 0, 0);
    e = sm_add_catalog_part(mgr, "shield_250", "Heat Shield 2.5m", "Orion-class ablative TPS dome (Earth/Mars)",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_HEAT_SHIELD,
                            1.30f, 1.25f, 0.48f, 420.0, 0.0, 0, 0, 0, 0);
    e = sm_add_catalog_part(mgr, "shield_375", "Heat Shield 3.75m", "Super-heavy interplanetary aerobraking shield",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_CARBON, SIM_PART_HEAT_SHIELD,
                            1.92f, 1.875f, 0.62f, 950.0, 0.0, 0, 0, 0, 0);
    e = sm_add_catalog_part(mgr, "fairing_250", "AE-FF2 Fairing", "2.5m clamshell payload fairing (jettisonable)",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_WHITE, SIM_PART_FAIRING,
                            1.30f, 0.18f, 6.20f, 650.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_fairing = true; e->eject_force_kn = 85.0; }
    e = sm_add_catalog_part(mgr, "fairing_375", "AE-FF3 Heavy Fairing", "3.75m von Karman ogive clamshell fairing",
                            "Stock", SIM_CAT_STRUCTURAL, SIM_SKIN_WHITE, SIM_PART_FAIRING,
                            1.92f, 0.24f, 8.40f, 1450.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_fairing = true; e->eject_force_kn = 140.0; }

    /* 6. AERO & GROUND (Lunar Landing Legs, Wings, Fins, Grid Fins, Wheels) */
    e = sm_add_catalog_part(mgr, "gear_leg_lt1", "LT-1 Micro Landing Leg", "Compact folding strut for probes & mini-landers",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_WHITE, SIM_PART_LANDING_LEG,
                            0.18f, 0.10f, 1.85f, 75.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_landing_gear = true; }
    e = sm_add_catalog_part(mgr, "gear_leg", "LT-2 Lunar Landing Leg", "Telescopic shock-absorbing lunar landing leg",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_STEEL, SIM_PART_LANDING_LEG,
                            0.24f, 0.14f, 2.75f, 150.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_landing_gear = true; }
    e = sm_add_catalog_part(mgr, "gear_leg_heavy", "LT-5 Heavy Lander Leg", "Reinforced planetary landing leg for Mars/Earth",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_STEEL, SIM_PART_LANDING_LEG,
                            0.34f, 0.20f, 3.85f, 310.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_landing_gear = true; }
    e = sm_add_catalog_part(mgr, "aero_fin", "AV-T1 Stabilizer Fin", "Aerodynamic tail fin for ascent stability",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_CARBON, SIM_PART_FIN,
                            0.24f, 0.06f, 2.40f, 140.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->lift_area_m2 = 2.6; }
    e = sm_add_catalog_part(mgr, "aero_wing", "Delta-Deluxe Wing", "Swept lifting wing with elevon control (SPH)",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_WHITE, SIM_PART_FIN,
                            0.30f, 0.10f, 5.20f, 380.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->lift_area_m2 = 12.5; }
    e = sm_add_catalog_part(mgr, "aero_gridfin", "Ti-Grid Fin", "Titanium waffle grid fin for booster landing",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_STEEL, SIM_PART_FIN,
                            0.28f, 0.28f, 1.35f, 190.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->lift_area_m2 = 1.8; }
    e = sm_add_catalog_part(mgr, "gear_wheel", "LY-35 Retractable Wheel", "Runway tricycle landing gear for SPH planes",
                            "Stock", SIM_CAT_AERO_GROUND, SIM_SKIN_CARBON, SIM_PART_LANDING_LEG,
                            0.26f, 0.22f, 1.45f, 180.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_landing_gear = true; }

    /* 7. UTILITY & SCIENCE (Parachutes, Folding Solar Panels, RTG, Science) */
    e = sm_add_catalog_part(mgr, "chute_mk16", "Mk16 Main Parachute", "Reefed + full recovery canopy for safe landing",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_ORANGE, SIM_PART_PARACHUTE,
                            0.44f, 0.28f, 0.65f, 160.0, 0.0, 0, 0, 0, 0);
    if (e) { e->chute_area_m2 = 420.0; e->radial_attachable = true; }
    e = sm_add_catalog_part(mgr, "chute_drogue", "Mk25 Drogue Parachute", "High-altitude supersonic braking chute",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_ORANGE, SIM_PART_PARACHUTE,
                            0.36f, 0.22f, 0.55f, 110.0, 0.0, 0, 0, 0, 0);
    if (e) { e->chute_area_m2 = 160.0; e->radial_attachable = true; }
    e = sm_add_catalog_part(mgr, "solar_ox_stat", "OX-STAT Static Solar", "Compact hull-mounted photovoltaic panel (35W)",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_CARBON, SIM_PART_SOLAR_PANEL,
                            0.14f, 0.14f, 0.85f, 25.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_solar_panel = true; e->power_gen_w = 35.0; }
    e = sm_add_catalog_part(mgr, "solar_ox4l", "OX-4L Folding Solar Wing", "Animated 4-segment unfolding solar wing (110W)",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_CARBON, SIM_PART_SOLAR_PANEL,
                            0.20f, 0.20f, 1.85f, 95.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_solar_panel = true; e->power_gen_w = 110.0; }
    e = sm_add_catalog_part(mgr, "solar_gigantor", "Gigantor XL Solar Array", "Massive unfolding 6-panel station wing (280W)",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_CARBON, SIM_PART_SOLAR_PANEL,
                            0.28f, 0.28f, 3.10f, 260.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->stack_attachable = false; e->is_solar_panel = true; e->power_gen_w = 280.0; }
    e = sm_add_catalog_part(mgr, "power_rtg", "PB-NUK MMRTG", "8-fin nuclear radioisotope generator (80W)",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_STEEL, SIM_PART_RTG,
                            0.20f, 0.20f, 0.85f, 90.0, 0.0, 0, 0, 0, 0);
    if (e) { e->radial_attachable = true; e->power_gen_w = 80.0; }
    e = sm_add_catalog_part(mgr, "sci_pack", "Orbital Science Bay", "Compact sensor & experiment bay (1.25m)",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_GOLD_MLI, SIM_PART_SCIENCE_LAB,
                            0.625f, 0.625f, 0.90f, 180.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_science = true; e->electric_cap_ec = 120.0; }
    e = sm_add_catalog_part(mgr, "lab_science_xl", "MPL-250 Science Lab", "2.5m ISS-class lab w/ cupola & radiators",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_WHITE, SIM_PART_SCIENCE_LAB,
                            1.25f, 1.25f, 4.60f, 3400.0, 0.0, 0, 0, 0, 0);
    if (e) { e->is_science = true; e->electric_cap_ec = 450.0; }
    e = sm_add_catalog_part(mgr, "hab_lunar_base", "Luna-Hab Base Module", "2.5m pressurized lunar/orbital hab + airlock",
                            "Stock", SIM_CAT_UTILITY_SCIENCE, SIM_SKIN_GOLD_MLI, SIM_PART_HAB_MODULE,
                            1.25f, 1.25f, 4.20f, 3900.0, 0.0, 0, 0, 0, 0);
    if (e) { e->electric_cap_ec = 500.0; e->monoprop_cap_kg = 120.0; }

    mgr->stock_part_count = mgr->catalog_count;
}

/* ============================================================================
 * Config Parsers for Mods (mod.cfg, parts/<id>.cfg, planets/<id>.cfg) & Texturepacks
 * ============================================================================ */

static SimPartCategory sm_parse_category(const char *val) {
    char low[32]; sm_lower_copy(low, sizeof(low), val);
    if (strstr(low, "pod"))    return SIM_CAT_PODS;
    if (strstr(low, "fuel"))   return SIM_CAT_FUEL;
    if (strstr(low, "eng"))    return SIM_CAT_ENGINES;
    if (strstr(low, "ctrl") || strstr(low, "control") || strstr(low, "dock")) return SIM_CAT_CONTROL;
    if (strstr(low, "struct") || strstr(low, "dec")) return SIM_CAT_STRUCTURAL;
    if (strstr(low, "aero") || strstr(low, "wing") || strstr(low, "gear")) return SIM_CAT_AERO_GROUND;
    return SIM_CAT_UTILITY_SCIENCE;
}

static SimPartType sm_parse_part_type(const char *val) {
    char low[32]; sm_lower_copy(low, sizeof(low), val);
    if (strstr(low, "cap") || strstr(low, "pod")) return SIM_PART_CAPSULE;
    if (strstr(low, "eng"))    return SIM_PART_ENGINE;
    if (strstr(low, "boost") || strstr(low, "srb")) return SIM_PART_BOOSTER;
    if (strstr(low, "dec") || strstr(low, "sep")) return SIM_PART_DECOUPLER;
    if (strstr(low, "fair"))   return SIM_PART_FAIRING;
    if (strstr(low, "fin") || strstr(low, "wing")) return SIM_PART_FIN;
    if (strstr(low, "chute") || strstr(low, "para")) return SIM_PART_PARACHUTE;
    if (strstr(low, "leg") || strstr(low, "gear"))   return SIM_PART_LANDING_LEG;
    if (strstr(low, "solar"))                        return SIM_PART_SOLAR_PANEL;
    if (strstr(low, "shield") || strstr(low, "heat")) return SIM_PART_HEAT_SHIELD;
    if (strstr(low, "raddec") || strstr(low, "pylon")) return SIM_PART_RADIAL_DECOUPLER;
    if (strstr(low, "dock"))                           return SIM_PART_DOCKING_PORT;
    if (strstr(low, "lab") || strstr(low, "sci"))      return SIM_PART_SCIENCE_LAB;
    if (strstr(low, "hab"))                            return SIM_PART_HAB_MODULE;
    if (strstr(low, "rtg"))                            return SIM_PART_RTG;
    if (strstr(low, "rcs"))                            return SIM_PART_RCS_BLOCK;
    return SIM_PART_TANK;
}

static SimPartSkin sm_parse_skin(const char *val) {
    char low[32]; sm_lower_copy(low, sizeof(low), val);
    if (strstr(low, "orange") || strstr(low, "cryo")) return SIM_SKIN_ORANGE;
    if (strstr(low, "steel") || strstr(low, "metal")) return SIM_SKIN_STEEL;
    if (strstr(low, "gold") || strstr(low, "mli"))    return SIM_SKIN_GOLD_MLI;
    if (strstr(low, "carb") || strstr(low, "dark"))   return SIM_SKIN_CARBON;
    return SIM_SKIN_WHITE;
}

static SimSurfaceType sm_parse_surface(const char *val) {
    char low[32]; sm_lower_copy(low, sizeof(low), val);
    if (strstr(low, "earth"))  return SIM_SURF_EARTH_LIKE;
    if (strstr(low, "mars"))   return SIM_SURF_MARS_LIKE;
    if (strstr(low, "venus"))  return SIM_SURF_VENUS_CLOUD;
    if (strstr(low, "jup"))    return SIM_SURF_GAS_JUPITER;
    if (strstr(low, "sat"))    return SIM_SURF_GAS_SATURN;
    if (strstr(low, "uran"))   return SIM_SURF_ICE_URANUS;
    if (strstr(low, "nept"))   return SIM_SURF_ICE_NEPTUNE;
    if (strstr(low, "io") || strstr(low, "lava")) return SIM_SURF_VOLCANIC_IO;
    if (strstr(low, "euro") || strstr(low, "ice")) return SIM_SURF_ICE_EUROPA;
    return SIM_SURF_ROCKY_CRATERED;
}

static int32_t sm_find_body_by_name(const char *name) {
    static const char *names[SIM_BODY_COUNT] = {
        "sun","mercury","venus","earth","moon","mars","phobos",
        "jupiter","io","europa","saturn","uranus","neptune"
    };
    char low[32]; sm_lower_copy(low, sizeof(low), name);
    for (int32_t i = 0; i < SIM_BODY_COUNT; ++i) {
        if (strcmp(low, names[i]) == 0) return i;
    }
    return -1;
}

static bool sm_parse_part_cfg(SimModManager *mgr, const char *mod_name,
                              const char *mod_dir, const char *cfg_path) {
    FILE *f = fopen(cfg_path, "r");
    if (!f) return false;

    SimPartCatalogEntry tmp;
    memset(&tmp, 0, sizeof(tmp));
    sm_str_copy(tmp.mod_source, sizeof(tmp.mod_source), mod_name);
    tmp.category = SIM_CAT_FUEL;
    tmp.default_skin = SIM_SKIN_WHITE;
    tmp.stack_attachable = true;
    tmp.spec.type = SIM_PART_TANK;
    tmp.spec.radius_m = 1.25f;
    tmp.spec.top_radius_m = 1.25f;
    tmp.spec.height_m = 3.0f;
    tmp.spec.symmetry = 1;
    tmp.spec.dry_mass_kg = 500.0;
    sim_part_skin_color(SIM_SKIN_WHITE, tmp.spec.color);

    bool has_top_r = false;
    bool has_color = false;
    char line[384];
    while (fgets(line, sizeof(line), f)) {
        char *hash = strchr(line, '#');
        if (hash) *hash = '\0';
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char *k = sm_trim(line);
        char *v = sm_trim(eq + 1);
        if (!k[0] || !v[0]) continue;

        char kl[48]; sm_lower_copy(kl, sizeof(kl), k);
        if (strcmp(kl, "id") == 0)                sm_str_copy(tmp.id, sizeof(tmp.id), v);
        else if (strcmp(kl, "title") == 0 || strcmp(kl, "name") == 0) sm_str_copy(tmp.title, sizeof(tmp.title), v);
        else if (strcmp(kl, "description") == 0 || strcmp(kl, "desc") == 0) sm_str_copy(tmp.desc, sizeof(tmp.desc), v);
        else if (strcmp(kl, "category") == 0)     tmp.category = sm_parse_category(v);
        else if (strcmp(kl, "type") == 0)         tmp.spec.type = sm_parse_part_type(v);
        else if (strcmp(kl, "skin") == 0)         { tmp.default_skin = sm_parse_skin(v); if (!has_color) sim_part_skin_color(tmp.default_skin, tmp.spec.color); }
        else if (strcmp(kl, "radius") == 0)       tmp.spec.radius_m = (float)atof(v);
        else if (strcmp(kl, "top_radius") == 0)   { tmp.spec.top_radius_m = (float)atof(v); has_top_r = true; }
        else if (strcmp(kl, "height") == 0)       tmp.spec.height_m = (float)atof(v);
        else if (strcmp(kl, "dry_mass") == 0)     tmp.spec.dry_mass_kg = atof(v);
        else if (strcmp(kl, "fuel") == 0)         tmp.spec.fuel_cap_kg = atof(v);
        else if (strcmp(kl, "thrust_sl") == 0)    tmp.spec.thrust_sl_n = atof(v);
        else if (strcmp(kl, "thrust_vac") == 0)   tmp.spec.thrust_vac_n = atof(v);
        else if (strcmp(kl, "isp_sl") == 0)       tmp.spec.isp_sl_s = atof(v);
        else if (strcmp(kl, "isp_vac") == 0)      tmp.spec.isp_vac_s = atof(v);
        else if (strcmp(kl, "monoprop") == 0)     tmp.monoprop_cap_kg = atof(v);
        else if (strcmp(kl, "xenon") == 0)        tmp.xenon_cap_kg = atof(v);
        else if (strcmp(kl, "electric") == 0)     tmp.electric_cap_ec = atof(v);
        else if (strcmp(kl, "power_w") == 0)      tmp.power_gen_w = atof(v);
        else if (strcmp(kl, "torque") == 0)       tmp.torque_knm = atof(v);
        else if (strcmp(kl, "eject_force") == 0)  tmp.eject_force_kn = atof(v);
        else if (strcmp(kl, "lift_area") == 0)    tmp.lift_area_m2 = atof(v);
        else if (strcmp(kl, "chute_area") == 0)   tmp.chute_area_m2 = atof(v);
        else if (strcmp(kl, "radial") == 0)       tmp.radial_attachable = (atoi(v) != 0 || tolower((unsigned char)v[0]) == 't');
        else if (strcmp(kl, "stack") == 0)        tmp.stack_attachable = (atoi(v) != 0 || tolower((unsigned char)v[0]) == 't');
        else if (strcmp(kl, "is_jet") == 0)       tmp.is_jet_engine = (atoi(v) != 0);
        else if (strcmp(kl, "is_ion") == 0)       tmp.is_ion_engine = (atoi(v) != 0);
        else if (strcmp(kl, "is_dock") == 0)      tmp.is_docking_port = (atoi(v) != 0);
        else if (strcmp(kl, "is_gear") == 0)      tmp.is_landing_gear = (atoi(v) != 0);
        else if (strcmp(kl, "is_solar") == 0)     tmp.is_solar_panel = (atoi(v) != 0);
        else if (strcmp(kl, "is_science") == 0)   tmp.is_science = (atoi(v) != 0);
        else if (strcmp(kl, "is_fairing") == 0)   tmp.is_fairing = (atoi(v) != 0);
        else if (strcmp(kl, "color") == 0) {
            float r = 0.9f, g = 0.9f, b = 0.9f;
            if (sscanf(v, "%f,%f,%f", &r, &g, &b) == 3 || sscanf(v, "%f %f %f", &r, &g, &b) == 3) {
                tmp.spec.color[0] = r; tmp.spec.color[1] = g; tmp.spec.color[2] = b;
                has_color = true;
            }
        } else if (strcmp(kl, "texture") == 0) {
            snprintf(tmp.custom_tex_path, sizeof(tmp.custom_tex_path), "%.160s/%.90s", mod_dir, v);
        }
    }
    fclose(f);

    if (!tmp.id[0]) return false;
    if (!tmp.title[0]) sm_str_copy(tmp.title, sizeof(tmp.title), tmp.id);
    if (!has_top_r) tmp.spec.top_radius_m = tmp.spec.radius_m;

    SimPartCatalogEntry *dst = NULL;
    for (uint32_t i = 0; i < mgr->catalog_count; ++i) {
        if (strcmp(mgr->catalog[i].id, tmp.id) == 0) { dst = &mgr->catalog[i]; break; }
    }
    if (!dst) {
        if (mgr->catalog_count >= SIM_MODS_MAX_PARTS) return false;
        dst = &mgr->catalog[mgr->catalog_count++];
    }
    *dst = tmp;
    return true;
}

static bool sm_parse_planet_cfg(SimModManager *mgr, const char *mod_name,
                                const char *mod_dir, const char *cfg_path) {
    if (mgr->mod_body_count >= SIM_MODS_MAX_BODIES) return false;
    FILE *f = fopen(cfg_path, "r");
    if (!f) return false;

    SimModBodyDef bd;
    memset(&bd, 0, sizeof(bd));
    bd.active = true;
    bd.target_body_idx = -1;
    bd.parent_idx = SIM_BODY_SUN;
    bd.surface_type = SIM_SURF_ROCKY_CRATERED;
    sm_str_copy(bd.mod_source, sizeof(bd.mod_source), mod_name);

    char line[384];
    while (fgets(line, sizeof(line), f)) {
        char *hash = strchr(line, '#');
        if (hash) *hash = '\0';
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char *k = sm_trim(line);
        char *v = sm_trim(eq + 1);
        if (!k[0] || !v[0]) continue;

        char kl[48]; sm_lower_copy(kl, sizeof(kl), k);
        if (strcmp(kl, "id") == 0)                sm_str_copy(bd.id, sizeof(bd.id), v);
        else if (strcmp(kl, "name") == 0)         sm_str_copy(bd.name, sizeof(bd.name), v);
        else if (strcmp(kl, "override") == 0)     bd.target_body_idx = sm_find_body_by_name(v);
        else if (strcmp(kl, "parent") == 0)       { int32_t pi = sm_find_body_by_name(v); if (pi >= 0) bd.parent_idx = pi; }
        else if (strcmp(kl, "surface") == 0)      bd.surface_type = sm_parse_surface(v);
        else if (strcmp(kl, "radius_m") == 0)     bd.radius_m = atof(v);
        else if (strcmp(kl, "mu") == 0)           bd.mu_m3s2 = atof(v);
        else if (strcmp(kl, "rot_period_s") == 0) bd.rot_period_s = atof(v);
        else if (strcmp(kl, "obliquity_deg") == 0)bd.obliquity_deg = atof(v);
        else if (strcmp(kl, "atmo_height_m") == 0)bd.atmo_height_m = atof(v);
        else if (strcmp(kl, "a_m") == 0)          bd.a_m = atof(v);
        else if (strcmp(kl, "ecc") == 0)          bd.ecc = atof(v);
        else if (strcmp(kl, "inc_deg") == 0)      bd.inc_deg = atof(v);
        else if (strcmp(kl, "lan_deg") == 0)      bd.lan_deg = atof(v);
        else if (strcmp(kl, "argp_deg") == 0)     bd.argp_deg = atof(v);
        else if (strcmp(kl, "m0_deg") == 0)       bd.m0_deg = atof(v);
        else if (strcmp(kl, "atmo_strength") == 0)bd.atmo_strength = (float)atof(v);
        else if (strcmp(kl, "atmo_rgb") == 0)     sscanf(v, "%f,%f,%f", &bd.atmo_rgb[0], &bd.atmo_rgb[1], &bd.atmo_rgb[2]);
        else if (strcmp(kl, "orbit_rgb") == 0)    sscanf(v, "%f,%f,%f", &bd.orbit_color[0], &bd.orbit_color[1], &bd.orbit_color[2]);
        else if (strcmp(kl, "albedo") == 0)       snprintf(bd.albedo_path, sizeof(bd.albedo_path), "%.160s/%.90s", mod_dir, v);
        else if (strcmp(kl, "normal") == 0)       snprintf(bd.normal_path, sizeof(bd.normal_path), "%.160s/%.90s", mod_dir, v);
        else if (strcmp(kl, "clouds") == 0)       snprintf(bd.clouds_path, sizeof(bd.clouds_path), "%.160s/%.90s", mod_dir, v);
        else if (strcmp(kl, "night") == 0)        snprintf(bd.night_path,  sizeof(bd.night_path),  "%.160s/%.90s", mod_dir, v);
    }
    fclose(f);

    if (!bd.name[0] && bd.target_body_idx < 0) return false;
    if (!bd.id[0]) sm_str_copy(bd.id, sizeof(bd.id), bd.name[0] ? bd.name : "mod_body");
    mgr->mod_bodies[mgr->mod_body_count++] = bd;
    return true;
}

static bool sm_find_tex_in_dir(const char *dir, const char *stem, char *out_path, size_t cap) {
    static const char *exts[5] = { "png", "bmp", "tga", "ppm", "raw" };
    char cand[384];
    for (int i = 0; i < 5; ++i) {
        snprintf(cand, sizeof(cand), "%s/%s.%s", dir, stem, exts[i]);
        if (sm_file_exists(cand)) {
            sm_str_copy(out_path, cap, cand);
            return true;
        }
    }
    return false;
}

static void sm_scan_texturepacks(SimModManager *mgr) {
    char prev_active[48] = {0};
    if (mgr->active_pack_idx >= 0 && (uint32_t)mgr->active_pack_idx < mgr->pack_count) {
        sm_str_copy(prev_active, sizeof(prev_active), mgr->packs[mgr->active_pack_idx].name);
    }
    mgr->pack_count = 0;
    mgr->active_pack_idx = -1;

    DIR *d = opendir(mgr->packs_root);
    if (!d) return;

    struct dirent *de;
    while ((de = readdir(d)) != NULL && mgr->pack_count < SIM_MODS_MAX_PACKS) {
        if (de->d_name[0] == '.') continue;
        char pdir[SIM_MODS_PATH_MAX];
        snprintf(pdir, sizeof(pdir), "%.120s/%.120s", mgr->packs_root, de->d_name);
        if (!sm_dir_exists(pdir)) continue;

        SimTexturePackInfo *pk = &mgr->packs[mgr->pack_count++];
        memset(pk, 0, sizeof(*pk));
        pk->present = true;
        sm_str_copy(pk->name, sizeof(pk->name), de->d_name);
        sm_str_copy(pk->author, sizeof(pk->author), "Community");
        sm_str_copy(pk->description, sizeof(pk->description), "Custom texturepack");
        sm_str_copy(pk->dir_path, sizeof(pk->dir_path), pdir);
        sm_default_ui_theme(&pk->ui_theme);

        /* Optional pack.cfg metadata & UI theme colors */
        char cfg_p[320];
        snprintf(cfg_p, sizeof(cfg_p), "%s/pack.cfg", pdir);
        FILE *f = fopen(cfg_p, "r");
        if (f) {
            char line[256];
            while (fgets(line, sizeof(line), f)) {
                char *eq = strchr(line, '=');
                if (!eq) continue;
                *eq = '\0';
                char *k = sm_trim(line);
                char *v = sm_trim(eq + 1);
                char kl[32]; sm_lower_copy(kl, sizeof(kl), k);
                if (strcmp(kl, "name") == 0)        sm_str_copy(pk->name, sizeof(pk->name), v);
                else if (strcmp(kl, "author") == 0) sm_str_copy(pk->author, sizeof(pk->author), v);
                else if (strcmp(kl, "desc") == 0 || strcmp(kl, "description") == 0)
                    sm_str_copy(pk->description, sizeof(pk->description), v);
                else if (strcmp(kl, "ui_accent") == 0)
                    sscanf(v, "%f,%f,%f", &pk->ui_theme.accent_rgb[0], &pk->ui_theme.accent_rgb[1], &pk->ui_theme.accent_rgb[2]);
                else if (strcmp(kl, "ui_bg") == 0)
                    sscanf(v, "%f,%f,%f,%f", &pk->ui_theme.bg_rgba[0], &pk->ui_theme.bg_rgba[1],
                           &pk->ui_theme.bg_rgba[2], &pk->ui_theme.bg_rgba[3]);
                else if (strcmp(kl, "ui_text") == 0)
                    sscanf(v, "%f,%f,%f", &pk->ui_theme.text_rgb[0], &pk->ui_theme.text_rgb[1], &pk->ui_theme.text_rgb[2]);
            }
            fclose(f);
        }

        /* Probe available overrides */
        char dummy[SIM_MODS_PATH_MAX];
        pk->has_skybox = sm_find_tex_in_dir(pdir, "skybox", dummy, sizeof(dummy));
        pk->has_craft_atlas = sm_find_tex_in_dir(pdir, "craft_albedo", dummy, sizeof(dummy)) ||
                              sm_find_tex_in_dir(pdir, "craft_orm", dummy, sizeof(dummy)) ||
                              sm_find_tex_in_dir(pdir, "craft_normal", dummy, sizeof(dummy));

        static const char *bnames[SIM_BODY_COUNT] = {
            "sun","mercury","venus","earth","moon","mars","phobos",
            "jupiter","io","europa","saturn","uranus","neptune"
        };
        for (int b = 0; b < SIM_BODY_COUNT; ++b) {
            char stem[48];
            snprintf(stem, sizeof(stem), "%s_albedo", bnames[b]);
            if (sm_find_tex_in_dir(pdir, stem, dummy, sizeof(dummy))) pk->planet_tex_count++;
        }

        if (prev_active[0] && strcmp(prev_active, pk->name) == 0) {
            mgr->active_pack_idx = (int32_t)(mgr->pack_count - 1U);
        }
    }
    closedir(d);
}

static void sm_scan_mods_dir(SimModManager *mgr) {
    /* Remember previously disabled mods across rescan */
    char disabled[SIM_MODS_MAX_MODS][48];
    uint32_t dis_cnt = 0;
    for (uint32_t i = 0; i < mgr->mod_count; ++i) {
        if (!mgr->mods[i].enabled && dis_cnt < SIM_MODS_MAX_MODS) {
            sm_str_copy(disabled[dis_cnt++], 48, mgr->mods[i].name);
        }
    }
    mgr->mod_count = 0;

    DIR *d = opendir(mgr->mods_root);
    if (!d) return;

    struct dirent *de;
    while ((de = readdir(d)) != NULL && mgr->mod_count < SIM_MODS_MAX_MODS) {
        if (de->d_name[0] == '.') continue;
        char mdir[SIM_MODS_PATH_MAX];
        snprintf(mdir, sizeof(mdir), "%.120s/%.120s", mgr->mods_root, de->d_name);
        if (!sm_dir_exists(mdir)) continue;

        SimModInfo *mi = &mgr->mods[mgr->mod_count++];
        memset(mi, 0, sizeof(*mi));
        mi->present = true;
        mi->enabled = true;
        sm_str_copy(mi->name, sizeof(mi->name), de->d_name);
        sm_str_copy(mi->version, sizeof(mi->version), "1.0");
        sm_str_copy(mi->author, sizeof(mi->author), "Modder");
        sm_str_copy(mi->description, sizeof(mi->description), "OrbitSim community mod");
        sm_str_copy(mi->dir_path, sizeof(mi->dir_path), mdir);

        char cfg_p[320];
        snprintf(cfg_p, sizeof(cfg_p), "%s/mod.cfg", mdir);
        FILE *f = fopen(cfg_p, "r");
        if (f) {
            char line[256];
            while (fgets(line, sizeof(line), f)) {
                char *eq = strchr(line, '=');
                if (!eq) continue;
                *eq = '\0';
                char *k = sm_trim(line);
                char *v = sm_trim(eq + 1);
                char kl[32]; sm_lower_copy(kl, sizeof(kl), k);
                if (strcmp(kl, "name") == 0)         sm_str_copy(mi->name, sizeof(mi->name), v);
                else if (strcmp(kl, "version") == 0) sm_str_copy(mi->version, sizeof(mi->version), v);
                else if (strcmp(kl, "author") == 0)  sm_str_copy(mi->author, sizeof(mi->author), v);
                else if (strcmp(kl, "desc") == 0 || strcmp(kl, "description") == 0)
                    sm_str_copy(mi->description, sizeof(mi->description), v);
                else if (strcmp(kl, "enabled") == 0) mi->enabled = (atoi(v) != 0);
            }
            fclose(f);
        }

        for (uint32_t k = 0; k < dis_cnt; ++k) {
            if (strcmp(disabled[k], mi->name) == 0) { mi->enabled = false; break; }
        }
    }
    closedir(d);
}

static void sm_scan_craft_folder(SimModManager *mgr, const char *dir_path,
                                 const char *source_label, uint32_t *out_added) {
    DIR *d = opendir(dir_path);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d)) != NULL && mgr->craft_count < SIM_MODS_MAX_CRAFTS) {
        if (de->d_name[0] == '.' || !sm_ends_with_ci(de->d_name, ".craft")) continue;
        SimModCraftEntry *ce = &mgr->crafts[mgr->craft_count++];
        memset(ce, 0, sizeof(*ce));
        ce->active = true;
        sm_str_copy(ce->mod_source, sizeof(ce->mod_source), source_label);
        snprintf(ce->file_path, sizeof(ce->file_path), "%.160s/%.90s", dir_path, de->d_name);
        /* Strip .craft extension for display name */
        size_t nl = strlen(de->d_name);
        if (nl > 6) nl -= 6;
        if (nl >= sizeof(ce->name)) nl = sizeof(ce->name) - 1;
        memcpy(ce->name, de->d_name, nl);
        ce->name[nl] = '\0';
        if (out_added) (*out_added)++;
    }
    closedir(d);
}

void sim_mods_rebuild_catalog(SimModManager *mgr) {
    if (!mgr) return;
    mgr->catalog_count  = 0;
    mgr->mod_body_count = 0;
    mgr->craft_count    = 0;
    mgr->sound_count    = 0;

    sm_populate_stock_catalog(mgr);
    sm_scan_craft_folder(mgr, mgr->crafts_root, "User", NULL);

    for (uint32_t i = 0; i < mgr->mod_count; ++i) {
        SimModInfo *mi = &mgr->mods[i];
        mi->parts_loaded = mi->bodies_loaded = mi->crafts_loaded = mi->sounds_loaded = 0;
        if (!mi->present || !mi->enabled) continue;

        /* 1. Load parts/<id>.cfg AND root part.cfg */
        char pdir[320];
        snprintf(pdir, sizeof(pdir), "%s/parts", mi->dir_path);
        DIR *pd = opendir(pdir);
        if (pd) {
            struct dirent *de;
            while ((de = readdir(pd)) != NULL) {
                if (de->d_name[0] == '.' || !sm_ends_with_ci(de->d_name, ".cfg")) continue;
                char fp[384];
                snprintf(fp, sizeof(fp), "%.280s/%.96s", pdir, de->d_name);
                if (sm_parse_part_cfg(mgr, mi->name, mi->dir_path, fp)) mi->parts_loaded++;
            }
            closedir(pd);
        }
        char root_part[320];
        snprintf(root_part, sizeof(root_part), "%s/part.cfg", mi->dir_path);
        if (sm_file_exists(root_part) && sm_parse_part_cfg(mgr, mi->name, mi->dir_path, root_part)) {
            mi->parts_loaded++;
        }

        /* 2. Load planets/<id>.cfg AND root planet.cfg */
        char bdir[320];
        snprintf(bdir, sizeof(bdir), "%s/planets", mi->dir_path);
        DIR *bd = opendir(bdir);
        if (bd) {
            struct dirent *de;
            while ((de = readdir(bd)) != NULL) {
                if (de->d_name[0] == '.' || !sm_ends_with_ci(de->d_name, ".cfg")) continue;
                char fp[384];
                snprintf(fp, sizeof(fp), "%.280s/%.96s", bdir, de->d_name);
                if (sm_parse_planet_cfg(mgr, mi->name, mi->dir_path, fp)) mi->bodies_loaded++;
            }
            closedir(bd);
        }
        char root_planet[320];
        snprintf(root_planet, sizeof(root_planet), "%s/planet.cfg", mi->dir_path);
        if (sm_file_exists(root_planet) && sm_parse_planet_cfg(mgr, mi->name, mi->dir_path, root_planet)) {
            mi->bodies_loaded++;
        }

        /* 3. Load mod crafts/<name>.craft */
        char cdir[320];
        snprintf(cdir, sizeof(cdir), "%s/crafts", mi->dir_path);
        sm_scan_craft_folder(mgr, cdir, mi->name, &mi->crafts_loaded);

        /* 4. Load mod sounds/<event>.wav */
        char sdir[320];
        snprintf(sdir, sizeof(sdir), "%s/sounds", mi->dir_path);
        DIR *sd = opendir(sdir);
        if (sd) {
            struct dirent *de;
            while ((de = readdir(sd)) != NULL && mgr->sound_count < SIM_MODS_MAX_SOUNDS) {
                if (de->d_name[0] == '.' || !sm_ends_with_ci(de->d_name, ".wav")) continue;
                SimModSoundEntry *se = &mgr->sounds[mgr->sound_count++];
                memset(se, 0, sizeof(*se));
                se->active = true;
                sm_str_copy(se->mod_source, sizeof(se->mod_source), mi->name);
                snprintf(se->file_path, sizeof(se->file_path), "%.160s/%.90s", sdir, de->d_name);
                size_t kl = strlen(de->d_name);
                if (kl > 4) kl -= 4;
                if (kl >= sizeof(se->event_key)) kl = sizeof(se->event_key) - 1;
                for (size_t k = 0; k < kl; ++k) se->event_key[k] = (char)tolower((unsigned char)de->d_name[k]);
                se->event_key[kl] = '\0';
                mi->sounds_loaded++;
            }
            closedir(sd);
        }
    }

    if (mgr->active_pack_idx >= 0 && (uint32_t)mgr->active_pack_idx < mgr->pack_count) {
        mgr->active_ui_theme = mgr->packs[mgr->active_pack_idx].ui_theme;
    } else {
        sm_default_ui_theme(&mgr->active_ui_theme);
    }
}

void sim_mods_init(SimModManager *mgr, const char *mods_dir,
                   const char *packs_dir, const char *crafts_dir) {
    if (!mgr) return;
    memset(mgr, 0, sizeof(*mgr));
    sm_str_copy(mgr->mods_root,   sizeof(mgr->mods_root),   (mods_dir && mods_dir[0]) ? mods_dir : "mods");
    sm_str_copy(mgr->packs_root,  sizeof(mgr->packs_root),  (packs_dir && packs_dir[0]) ? packs_dir : "texturepacks");
    sm_str_copy(mgr->crafts_root, sizeof(mgr->crafts_root), (crafts_dir && crafts_dir[0]) ? crafts_dir : "crafts");
    mgr->active_pack_idx = -1;
    sm_default_ui_theme(&mgr->active_ui_theme);
    sim_mods_rescan(mgr);
}

void sim_mods_rescan(SimModManager *mgr) {
    if (!mgr) return;
    sm_scan_texturepacks(mgr);
    sm_scan_mods_dir(mgr);
    sim_mods_rebuild_catalog(mgr);
}

bool sim_mods_toggle_mod(SimModManager *mgr, uint32_t mod_idx) {
    if (!mgr || mod_idx >= mgr->mod_count) return false;
    mgr->mods[mod_idx].enabled = !mgr->mods[mod_idx].enabled;
    sim_mods_rebuild_catalog(mgr);
    mgr->tex_reload_pending = true;
    return true;
}

bool sim_mods_select_pack(SimModManager *mgr, int32_t pack_idx) {
    if (!mgr) return false;
    if (pack_idx < -1 || (pack_idx >= 0 && (uint32_t)pack_idx >= mgr->pack_count)) return false;
    mgr->active_pack_idx = pack_idx;
    if (pack_idx >= 0) mgr->active_ui_theme = mgr->packs[pack_idx].ui_theme;
    else sm_default_ui_theme(&mgr->active_ui_theme);
    mgr->tex_reload_pending = true;
    return true;
}

const SimPartCatalogEntry *sim_mods_find_part(const SimModManager *mgr, const char *part_id) {
    if (!mgr || !part_id) return NULL;
    for (uint32_t i = 0; i < mgr->catalog_count; ++i) {
        if (strcmp(mgr->catalog[i].id, part_id) == 0) return &mgr->catalog[i];
    }
    return NULL;
}

const char *sim_mods_find_sound_path(const SimModManager *mgr, const char *event_key) {
    if (!mgr || !event_key) return NULL;
    char low[32]; sm_lower_copy(low, sizeof(low), event_key);
    /* Last enabled mod wins */
    for (int32_t i = (int32_t)mgr->sound_count - 1; i >= 0; --i) {
        if (mgr->sounds[i].active && strcmp(mgr->sounds[i].event_key, low) == 0) {
            return mgr->sounds[i].file_path;
        }
    }
    return NULL;
}

void sim_mods_apply_solar_overrides(const SimModManager *mgr, SimSolarSystem *sys) {
    if (!mgr || !sys) return;
    for (uint32_t i = 0; i < mgr->mod_body_count; ++i) {
        const SimModBodyDef *md = &mgr->mod_bodies[i];
        if (!md->active || md->target_body_idx < 0 || md->target_body_idx >= SIM_BODY_COUNT) continue;
        SimCelestialBody *b = &sys->bodies[md->target_body_idx];
        if (md->radius_m > 100.0)      b->radius_m = md->radius_m;
        if (md->mu_m3s2 > 1.0)         b->mu_m3s2 = md->mu_m3s2;
        if (fabs(md->rot_period_s) > 1.0) b->rot_period_s = md->rot_period_s;
        if (md->atmo_height_m >= 0.0 && md->atmo_strength > 0.0f) {
            b->atmo_height_m = md->atmo_height_m;
            b->atmo_strength = md->atmo_strength;
            b->atmo_rgb[0] = md->atmo_rgb[0];
            b->atmo_rgb[1] = md->atmo_rgb[1];
            b->atmo_rgb[2] = md->atmo_rgb[2];
        }
        if (md->a_m > 1000.0 && b->parent_idx >= 0) {
            b->a_m = md->a_m;
            double mu_p = sys->bodies[b->parent_idx].mu_m3s2;
            b->mean_motion_rads = sqrt(mu_p / (b->a_m * b->a_m * b->a_m));
            b->period_s = 2.0 * SIM_PI / b->mean_motion_rads;
            b->soi_radius_m = b->a_m * pow(b->mu_m3s2 / mu_p, 0.4);
        }
    }
    sim_solar_update(sys, 0.0);
}

/* ============================================================================
 * Texturepack & Mod Texture Override Applicators (Planets, Craft Atlas, Skybox)
 * ============================================================================ */

bool sim_mods_apply_planet_textures(const SimModManager *mgr, SimBodyId body_id,
                                    const char *body_name, SimPlanetTextures *inout_tex) {
    if (!mgr || !inout_tex || !inout_tex->albedo_spec || !inout_tex->detail_aux) return false;
    bool applied = false;
    char low[32]; sm_lower_copy(low, sizeof(low), body_name ? body_name : "");

    /* 1. Active texturepack overrides (<pack>/<body_lower>_albedo / _clouds / _night / _normal) */
    if (mgr->active_pack_idx >= 0 && (uint32_t)mgr->active_pack_idx < mgr->pack_count && low[0]) {
        const char *pdir = mgr->packs[mgr->active_pack_idx].dir_path;
        char stem[64], path[SIM_MODS_PATH_MAX];
        uint8_t *img = NULL; uint32_t iw = 0, ih = 0;

        snprintf(stem, sizeof(stem), "%s_albedo", low);
        if (sm_find_tex_in_dir(pdir, stem, path, sizeof(path)) &&
            sim_mods_load_image_rgba(path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->albedo_spec,
                                  inout_tex->width, inout_tex->height, 0x07U, -1, -1);
            free(img); applied = true;
        }
        snprintf(stem, sizeof(stem), "%s_clouds", low);
        if (sm_find_tex_in_dir(pdir, stem, path, sizeof(path)) &&
            sim_mods_load_image_rgba(path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux,
                                  inout_tex->width, inout_tex->height, 0x04U, 0, 2);
            free(img); applied = true;
        }
        snprintf(stem, sizeof(stem), "%s_night", low);
        if (sm_find_tex_in_dir(pdir, stem, path, sizeof(path)) &&
            sim_mods_load_image_rgba(path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux,
                                  inout_tex->width, inout_tex->height, 0x08U, 0, 3);
            free(img); applied = true;
        }
        snprintf(stem, sizeof(stem), "%s_normal", low);
        if (sm_find_tex_in_dir(pdir, stem, path, sizeof(path)) &&
            sim_mods_load_image_rgba(path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux,
                                  inout_tex->width, inout_tex->height, 0x03U, -1, -1);
            free(img); applied = true;
        }
    }

    /* 2. Enabled mod planetary texture overrides */
    for (uint32_t i = 0; i < mgr->mod_body_count; ++i) {
        const SimModBodyDef *md = &mgr->mod_bodies[i];
        if (!md->active || md->target_body_idx != (int32_t)body_id) continue;
        uint8_t *img = NULL; uint32_t iw = 0, ih = 0;
        if (md->albedo_path[0] && sim_mods_load_image_rgba(md->albedo_path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->albedo_spec, inout_tex->width, inout_tex->height, 0x07U, -1, -1);
            free(img); applied = true;
        }
        if (md->normal_path[0] && sim_mods_load_image_rgba(md->normal_path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux, inout_tex->width, inout_tex->height, 0x03U, -1, -1);
            free(img); applied = true;
        }
        if (md->clouds_path[0] && sim_mods_load_image_rgba(md->clouds_path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux, inout_tex->width, inout_tex->height, 0x04U, 0, 2);
            free(img); applied = true;
        }
        if (md->night_path[0] && sim_mods_load_image_rgba(md->night_path, inout_tex->width, inout_tex->height, &img, &iw, &ih)) {
            sm_blit_resample_rgba(img, iw, ih, inout_tex->detail_aux, inout_tex->width, inout_tex->height, 0x08U, 0, 3);
            free(img); applied = true;
        }
    }
    return applied;
}

bool sim_mods_apply_craft_atlas(const SimModManager *mgr, SimCraftAtlas *inout_atlas) {
    if (!mgr || !inout_atlas || !inout_atlas->albedo || mgr->active_pack_idx < 0 ||
        (uint32_t)mgr->active_pack_idx >= mgr->pack_count) {
        return false;
    }
    const char *pdir = mgr->packs[mgr->active_pack_idx].dir_path;
    char path[SIM_MODS_PATH_MAX];
    uint8_t *img = NULL; uint32_t iw = 0, ih = 0;
    bool applied = false;

    if (sm_find_tex_in_dir(pdir, "craft_albedo", path, sizeof(path)) &&
        sim_mods_load_image_rgba(path, inout_atlas->size, inout_atlas->size, &img, &iw, &ih)) {
        sm_blit_resample_rgba(img, iw, ih, inout_atlas->albedo, inout_atlas->size, inout_atlas->size, 0x0FU, -1, -1);
        free(img); applied = true;
    }
    if (sm_find_tex_in_dir(pdir, "craft_normal", path, sizeof(path)) &&
        sim_mods_load_image_rgba(path, inout_atlas->size, inout_atlas->size, &img, &iw, &ih)) {
        sm_blit_resample_rgba(img, iw, ih, inout_atlas->normal, inout_atlas->size, inout_atlas->size, 0x0FU, -1, -1);
        free(img); applied = true;
    }
    if (sm_find_tex_in_dir(pdir, "craft_orm", path, sizeof(path)) &&
        sim_mods_load_image_rgba(path, inout_atlas->size, inout_atlas->size, &img, &iw, &ih)) {
        sm_blit_resample_rgba(img, iw, ih, inout_atlas->orm, inout_atlas->size, inout_atlas->size, 0x0FU, -1, -1);
        free(img); applied = true;
    }
    return applied;
}

bool sim_mods_find_skybox_path(const SimModManager *mgr, char *out_path, size_t cap) {
    if (!mgr || !out_path || cap == 0) return false;
    if (mgr->active_pack_idx < 0 || (uint32_t)mgr->active_pack_idx >= mgr->pack_count) return false;
    return sm_find_tex_in_dir(mgr->packs[mgr->active_pack_idx].dir_path, "skybox", out_path, cap);
}

/* ============================================================================
 * Human-Readable Rocket / Spaceplane Blueprint Save & Load (crafts/<name>.craft)
 * ============================================================================ */

bool sim_mods_save_craft(const char *file_path, const SimCraftBlueprint *bp,
                         bool is_sph, const SimPartSkin *part_skins) {
    if (!file_path || !bp || bp->part_count <= 0) return false;
    /* Ensure parent directory exists if path contains '/' */
    const char *sl = strrchr(file_path, '/');
    if (sl && sl > file_path) {
        char dpath[256];
        size_t dl = (size_t)(sl - file_path);
        if (dl < sizeof(dpath)) {
            memcpy(dpath, file_path, dl);
            dpath[dl] = '\0';
            mkdir(dpath, 0755);
        }
    }

    FILE *f = fopen(file_path, "w");
    if (!f) return false;
    fprintf(f, "# OrbitSim Stage 6 Craft Blueprint\n");
    fprintf(f, "name = %s\n", (bp->name && bp->name[0]) ? bp->name : "CustomCraft");
    fprintf(f, "mode = %s\n", is_sph ? "SPH" : "VAB");
    for (int i = 0; i < bp->part_count; ++i) {
        const SimPartSpec *p = &bp->parts[i];
        int skin = part_skins ? (int)part_skins[i] : 0;
        fprintf(f, "PART %d %d %.4f %.4f %.4f %.4f %.4f %d %.3f %.3f %.3f %.2f %.2f %.1f %.1f %.1f %.1f %d\n",
                (int)p->type, (int)p->stage_idx,
                p->radius_m, p->top_radius_m, p->height_m, p->y_bottom_m, p->radial_offset_m,
                (int)p->symmetry, p->color[0], p->color[1], p->color[2],
                p->dry_mass_kg, p->fuel_cap_kg, p->thrust_sl_n, p->thrust_vac_n,
                p->isp_sl_s, p->isp_vac_s, skin);
    }
    fclose(f);
    return true;
}

bool sim_mods_load_craft(const char *file_path, SimCraftBlueprint *out_bp,
                         char *out_name_buf, size_t name_cap,
                         bool *out_is_sph, SimPartSkin *out_part_skins) {
    if (!file_path || !out_bp) return false;
    FILE *f = fopen(file_path, "r");
    if (!f) return false;

    memset(out_bp, 0, sizeof(*out_bp));
    if (out_name_buf && name_cap > 0) sm_str_copy(out_name_buf, name_cap, "CustomCraft");
    if (out_is_sph) *out_is_sph = false;

    char line[384];
    while (fgets(line, sizeof(line), f)) {
        char *t = sm_trim(line);
        if (!t[0] || t[0] == '#') continue;

        if (strncmp(t, "PART ", 5) == 0 && out_bp->part_count < SIM_MAX_PARTS) {
            SimPartSpec p;
            memset(&p, 0, sizeof(p));
            int ptype = 0, stg = 0, sym = 1, skin = 0;
            int got = sscanf(t + 5,
                             "%d %d %f %f %f %f %f %d %f %f %f %lf %lf %lf %lf %lf %lf %d",
                             &ptype, &stg,
                             &p.radius_m, &p.top_radius_m, &p.height_m, &p.y_bottom_m, &p.radial_offset_m,
                             &sym, &p.color[0], &p.color[1], &p.color[2],
                             &p.dry_mass_kg, &p.fuel_cap_kg, &p.thrust_sl_n, &p.thrust_vac_n,
                             &p.isp_sl_s, &p.isp_vac_s, &skin);
            if (got >= 17) {
                p.type = (SimPartType)ptype;
                p.stage_idx = stg;
                p.symmetry = (sym > 0) ? sym : 1;
                int idx = out_bp->part_count++;
                out_bp->parts[idx] = p;
                if (out_part_skins) {
                    out_part_skins[idx] = (skin >= 0 && skin < SIM_SKIN_COUNT)
                                              ? (SimPartSkin)skin : SIM_SKIN_WHITE;
                }
            }
        } else {
            char *eq = strchr(t, '=');
            if (!eq) continue;
            *eq = '\0';
            char *k = sm_trim(t);
            char *v = sm_trim(eq + 1);
            char kl[32]; sm_lower_copy(kl, sizeof(kl), k);
            if (strcmp(kl, "name") == 0 && out_name_buf && name_cap > 0) {
                sm_str_copy(out_name_buf, name_cap, v);
            } else if (strcmp(kl, "mode") == 0 && out_is_sph) {
                *out_is_sph = (tolower((unsigned char)v[0]) == 's');
            }
        }
    }
    fclose(f);

    if (out_bp->part_count <= 0) return false;
    out_bp->name = (out_name_buf && name_cap > 0) ? out_name_buf : "CustomCraft";
    sim_bp_finalize(out_bp);
    return true;
}
