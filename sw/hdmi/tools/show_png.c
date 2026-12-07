/*
 * show_png.c - show a PNG from the SD card on the ZedBoard HDMI output.
 *
 * What it does:
 *   1. Decodes the PNG (built-in decoder, no libraries needed).
 *   2. Scales it to the screen size (720p or 1080p) and blends any
 *      transparency onto black.
 *   3. Writes it into the reserved frame buffer in DDR (default 0x1F000000),
 *      4 bytes per pixel G, B, R, 0 (Xilinx AXI4-Stream video order:
 *      tdata[7:0]=G, [15:8]=B, [23:16]=R; byte 3 unused).
 *   4. Starts the AXI VDMA read channel so the FPGA shows that buffer.
 *
 * Needs (see README.md):
 *   - The bitstream with VDMA + VTC + AXI4-Stream to Video Out loaded.
 *   - The top of RAM kept away from Linux (bootarg mem=496M).
 *
 * Usage (as root):
 *   ./show_png [options] picture.png
 *     -r 720p | 1080p    screen size, must match the VTC preset (default 720p)
 *     -m fit | fill | stretch | none
 *                        fit     = whole image, black bars if needed (default)
 *                        fill    = fill the screen, crop the overflow
 *                        stretch = fill the screen, ignore aspect ratio
 *                        none    = 1:1 pixels, centred, cropped
 *     -f ADDR            frame buffer address (default 0x1F000000)
 *     -d ADDR            VDMA register address from the Address Editor
 *                        (default 0x43000000)
 *     -o out.ppm         test mode: write the result to a PPM image instead
 *                        of the hardware (works on any PC)
 *     -p ORDER           colour of byte 0,1,2 of each pixel in memory, e.g.
 *                        GBR (default, Xilinx order), RGB, BGR, ... Use this
 *                        if colours come out swapped on the screen.
 *     -b 4 | 3           bytes per pixel in memory: 4 for a 32-bit VDMA stream
 *                        (default; byte 3 unused), 3 for a 24-bit stream
 *     -F                 skip the safety checks (FPGA loaded, RAM reserved)
 *
 * Build (static, like hdmi_init):
 *   arm-linux-gnueabihf-gcc -O2 -static -o show_png show_png.c -lm
 * Test on a PC:
 *   gcc -O2 -o show_png show_png.c -lm && ./show_png -o out.ppm picture.png
 */
#define _FILE_OFFSET_BITS 64
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define DEFAULT_FB_ADDR   0x1F000000UL
#define DEFAULT_VDMA_ADDR 0x43000000UL
#define MAX_DIM           8192            /* refuse larger PNGs */

static void die(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "show_png: ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
    exit(1);
}

static void *xmalloc(size_t n)
{
    void *p = malloc(n ? n : 1);
    if (!p) die("out of memory (%zu bytes)", n);
    return p;
}

static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* ===================================================================== */
/* Inflate (zlib / DEFLATE decompression), after Mark Adler's "puff".     */
/* ===================================================================== */

typedef struct {
    const uint8_t *in;
    size_t in_len, in_pos;
    uint32_t bitbuf;
    int bitcnt;
    uint8_t *out;
    size_t out_len, out_pos;
} inflater;

typedef struct {
    short count[16];    /* number of codes of each length */
    short symbol[288];  /* symbols ordered by code */
} huffman;

static int getbits(inflater *s, int need)
{
    uint32_t val = s->bitbuf;
    while (s->bitcnt < need) {
        if (s->in_pos >= s->in_len)
            die("PNG image data is cut short");
        val |= (uint32_t)s->in[s->in_pos++] << s->bitcnt;
        s->bitcnt += 8;
    }
    s->bitbuf = val >> need;
    s->bitcnt -= need;
    return (int)(val & ((1UL << need) - 1));
}

static int decode_sym(inflater *s, const huffman *h)
{
    int code = 0, first = 0, index = 0;
    for (int len = 1; len < 16; len++) {
        code |= getbits(s, 1);
        int count = h->count[len];
        if (code - count < first)
            return h->symbol[index + (code - first)];
        index += count;
        first += count;
        first <<= 1;
        code <<= 1;
    }
    die("corrupt PNG data (bad Huffman code)");
    return -1;
}

/* Returns 0 for a complete code, <0 over-subscribed, >0 incomplete. */
static int construct(huffman *h, const short *length, int n)
{
    short offs[16];
    for (int len = 0; len < 16; len++) h->count[len] = 0;
    for (int sym = 0; sym < n; sym++) h->count[length[sym]]++;
    if (h->count[0] == n) return 0;
    int left = 1;
    for (int len = 1; len < 16; len++) {
        left <<= 1;
        left -= h->count[len];
        if (left < 0) return left;
    }
    offs[1] = 0;
    for (int len = 1; len < 15; len++) offs[len + 1] = offs[len] + h->count[len];
    for (int sym = 0; sym < n; sym++)
        if (length[sym] != 0) h->symbol[offs[length[sym]]++] = (short)sym;
    return left;
}

static void inflate_codes(inflater *s, const huffman *lencode, const huffman *distcode)
{
    static const short lbase[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
                                     35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
    static const short lext[29]  = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
                                     3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
    static const short dbase[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
                                     257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
                                     8193, 12289, 16385, 24577 };
    static const short dext[30]  = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
                                     7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };
    for (;;) {
        int sym = decode_sym(s, lencode);
        if (sym < 256) {
            if (s->out_pos >= s->out_len) die("PNG has more image data than expected");
            s->out[s->out_pos++] = (uint8_t)sym;
        } else if (sym == 256) {
            return;
        } else {
            sym -= 257;
            if (sym >= 29) die("corrupt PNG data (bad length code)");
            size_t len = (size_t)lbase[sym] + (size_t)getbits(s, lext[sym]);
            int dsym = decode_sym(s, distcode);
            if (dsym >= 30) die("corrupt PNG data (bad distance code)");
            size_t dist = (size_t)dbase[dsym] + (size_t)getbits(s, dext[dsym]);
            if (dist > s->out_pos) die("corrupt PNG data (distance too far back)");
            if (s->out_pos + len > s->out_len) die("PNG has more image data than expected");
            uint8_t *p = s->out + s->out_pos;
            for (size_t i = 0; i < len; i++) p[i] = p[i - dist];
            s->out_pos += len;
        }
    }
}

static void inflate_stored(inflater *s)
{
    s->bitbuf = 0;          /* skip to the next byte boundary */
    s->bitcnt = 0;
    if (s->in_pos + 4 > s->in_len) die("PNG image data is cut short");
    const uint8_t *p = s->in + s->in_pos;
    unsigned len  = p[0] | (p[1] << 8);
    unsigned nlen = p[2] | (p[3] << 8);
    if (len != (~nlen & 0xFFFFu)) die("corrupt PNG data (stored block)");
    s->in_pos += 4;
    if (s->in_pos + len > s->in_len) die("PNG image data is cut short");
    if (s->out_pos + len > s->out_len) die("PNG has more image data than expected");
    memcpy(s->out + s->out_pos, s->in + s->in_pos, len);
    s->in_pos += len;
    s->out_pos += len;
}

static void inflate_fixed(inflater *s)
{
    static int built = 0;
    static huffman lencode, distcode;
    if (!built) {
        short lengths[288];
        int sym = 0;
        for (; sym < 144; sym++) lengths[sym] = 8;
        for (; sym < 256; sym++) lengths[sym] = 9;
        for (; sym < 280; sym++) lengths[sym] = 7;
        for (; sym < 288; sym++) lengths[sym] = 8;
        construct(&lencode, lengths, 288);
        for (sym = 0; sym < 30; sym++) lengths[sym] = 5;
        construct(&distcode, lengths, 30);
        built = 1;
    }
    inflate_codes(s, &lencode, &distcode);
}

static void inflate_dynamic(inflater *s)
{
    static const short order[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
    short lengths[320];
    huffman lencode, distcode;

    int nlen  = getbits(s, 5) + 257;
    int ndist = getbits(s, 5) + 1;
    int ncode = getbits(s, 4) + 4;
    if (nlen > 286 || ndist > 30) die("corrupt PNG data (bad block header)");

    int index;
    for (index = 0; index < ncode; index++) lengths[order[index]] = (short)getbits(s, 3);
    for (; index < 19; index++) lengths[order[index]] = 0;
    if (construct(&lencode, lengths, 19) != 0) die("corrupt PNG data (bad code lengths)");

    index = 0;
    while (index < nlen + ndist) {
        int sym = decode_sym(s, &lencode);
        if (sym < 16) {
            lengths[index++] = (short)sym;
        } else {
            short len = 0;
            int rep;
            if (sym == 16) {
                if (index == 0) die("corrupt PNG data (repeat with no previous length)");
                len = lengths[index - 1];
                rep = 3 + getbits(s, 2);
            } else if (sym == 17) {
                rep = 3 + getbits(s, 3);
            } else {
                rep = 11 + getbits(s, 7);
            }
            if (index + rep > nlen + ndist) die("corrupt PNG data (too many lengths)");
            while (rep--) lengths[index++] = len;
        }
    }
    if (lengths[256] == 0) die("corrupt PNG data (no end-of-block code)");

    int err = construct(&lencode, lengths, nlen);
    if (err < 0 || (err > 0 && nlen - lencode.count[0] != 1))
        die("corrupt PNG data (bad literal/length code)");
    err = construct(&distcode, lengths + nlen, ndist);
    if (err < 0 || (err > 0 && ndist - distcode.count[0] != 1))
        die("corrupt PNG data (bad distance code)");

    inflate_codes(s, &lencode, &distcode);
}

/* Decompress a zlib stream into out[0..out_len). */
static void zlib_inflate(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_len)
{
    if (in_len < 2) die("PNG has no image data");
    unsigned cmf = in[0], flg = in[1];
    if ((cmf & 0x0F) != 8 || ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20))
        die("PNG image data is not a valid zlib stream");

    inflater s = { in, in_len, 2, 0, 0, out, out_len, 0 };
    int last;
    do {
        last = getbits(&s, 1);
        int type = getbits(&s, 2);
        if (type == 0)      inflate_stored(&s);
        else if (type == 1) inflate_fixed(&s);
        else if (type == 2) inflate_dynamic(&s);
        else die("corrupt PNG data (bad block type)");
    } while (!last);

    if (s.out_pos != out_len) die("PNG has less image data than expected");
}

/* ===================================================================== */
/* PNG                                                                    */
/* ===================================================================== */

typedef struct {
    uint32_t w, h;
    uint8_t *rgb;   /* w*h*3, transparency already blended onto black */
} image;

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static unsigned sample(const uint8_t *row, size_t i, int depth)
{
    switch (depth) {
    case 8:  return row[i];
    case 16: return ((unsigned)row[2 * i] << 8) | row[2 * i + 1];
    default: {
        size_t bit = i * (size_t)depth;
        return (row[bit >> 3] >> (8 - depth - (bit & 7))) & ((1u << depth) - 1);
    }
    }
}

static unsigned to8(unsigned v, int depth)
{
    if (depth == 8)  return v;
    if (depth == 16) return v >> 8;
    return v * 255u / ((1u << depth) - 1);
}

static uint8_t blend(unsigned c, unsigned a)
{
    return (uint8_t)((c * a + 127) / 255);
}

static uint8_t paeth(int a, int b, int c)
{
    int p = a + b - c;
    int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    if (pa <= pb && pa <= pc) return (uint8_t)a;
    if (pb <= pc) return (uint8_t)b;
    return (uint8_t)c;
}

static image load_png(const char *path)
{
    /* --- read the whole file --- */
    FILE *f = fopen(path, "rb");
    if (!f) die("cannot open %s: %s", path, strerror(errno));
    if (fseek(f, 0, SEEK_END) != 0) die("cannot read %s", path);
    long fsize = ftell(f);
    if (fsize < 0) die("cannot read %s", path);
    rewind(f);
    uint8_t *file = xmalloc((size_t)fsize);
    if (fread(file, 1, (size_t)fsize, f) != (size_t)fsize) die("cannot read %s", path);
    fclose(f);
    size_t len = (size_t)fsize;

    static const uint8_t sig[8] = { 137, 'P', 'N', 'G', 13, 10, 26, 10 };
    if (len < 8 || memcmp(file, sig, 8) != 0) die("%s is not a PNG file", path);

    /* --- walk the chunks --- */
    uint32_t w = 0, h = 0;
    int depth = 0, ctype = -1, interlace = 0;
    uint8_t pal[256][4];
    int npal = 0;
    int has_key = 0;
    unsigned key[3] = { 0, 0, 0 };
    uint8_t *idat = NULL;
    size_t idat_len = 0, idat_cap = 0;
    int seen_ihdr = 0, seen_iend = 0;

    for (int i = 0; i < 256; i++) { pal[i][0] = pal[i][1] = pal[i][2] = 0; pal[i][3] = 255; }

    size_t pos = 8;
    while (pos + 8 <= len && !seen_iend) {
        uint32_t clen = be32(file + pos);
        const uint8_t *type = file + pos + 4;
        const uint8_t *data = file + pos + 8;
        if (clen > len || pos + 12 + clen > len) die("%s is cut short or corrupt", path);

        if (!memcmp(type, "IHDR", 4)) {
            if (clen != 13) die("bad IHDR chunk");
            w = be32(data);
            h = be32(data + 4);
            depth = data[8];
            ctype = data[9];
            if (data[10] != 0 || data[11] != 0) die("unsupported PNG compression/filter method");
            interlace = data[12];
            seen_ihdr = 1;
        } else if (!memcmp(type, "PLTE", 4)) {
            npal = (int)(clen / 3);
            if (npal > 256) die("bad palette");
            for (int i = 0; i < npal; i++) {
                pal[i][0] = data[3 * i];
                pal[i][1] = data[3 * i + 1];
                pal[i][2] = data[3 * i + 2];
            }
        } else if (!memcmp(type, "tRNS", 4)) {
            if (ctype == 3) {
                for (uint32_t i = 0; i < clen && i < 256; i++) pal[i][3] = data[i];
            } else if (ctype == 0 && clen >= 2) {
                has_key = 1;
                key[0] = ((unsigned)data[0] << 8) | data[1];
            } else if (ctype == 2 && clen >= 6) {
                has_key = 1;
                for (int c = 0; c < 3; c++) key[c] = ((unsigned)data[2 * c] << 8) | data[2 * c + 1];
            }
        } else if (!memcmp(type, "IDAT", 4)) {
            if (idat_len + clen > idat_cap) {
                idat_cap = (idat_len + clen) * 2;
                idat = realloc(idat, idat_cap);
                if (!idat) die("out of memory");
            }
            memcpy(idat + idat_len, data, clen);
            idat_len += clen;
        } else if (!memcmp(type, "IEND", 4)) {
            seen_iend = 1;
        }
        pos += 12 + clen;   /* length + type + data + CRC */
    }
    free(file);

    if (!seen_ihdr) die("%s has no IHDR chunk", path);
    if (w == 0 || h == 0 || w > MAX_DIM || h > MAX_DIM)
        die("image size %ux%u not supported (max %dx%d)", w, h, MAX_DIM, MAX_DIM);
    if (interlace)
        die("interlaced PNGs are not supported - re-save the image without interlacing");

    int channels;
    switch (ctype) {
    case 0: channels = 1; if (depth != 1 && depth != 2 && depth != 4 && depth != 8 && depth != 16) ctype = -1; break;
    case 2: channels = 3; if (depth != 8 && depth != 16) ctype = -1; break;
    case 3: channels = 1; if (depth != 1 && depth != 2 && depth != 4 && depth != 8) ctype = -1;
            if (npal == 0) die("palette PNG without a palette");
            break;
    case 4: channels = 2; if (depth != 8 && depth != 16) ctype = -1; break;
    case 6: channels = 4; if (depth != 8 && depth != 16) ctype = -1; break;
    default: channels = 0; ctype = -1;
    }
    if (ctype < 0) die("invalid PNG colour type / bit depth combination");

    size_t bits_pp = (size_t)channels * (size_t)depth;
    size_t rowbytes = ((size_t)w * bits_pp + 7) / 8;
    size_t fbpp = bits_pp >= 8 ? bits_pp / 8 : 1;       /* filter byte distance */
    size_t raw_len = (rowbytes + 1) * (size_t)h;

    /* --- decompress --- */
    uint8_t *raw = xmalloc(raw_len);
    zlib_inflate(idat, idat_len, raw, raw_len);
    free(idat);

    /* --- undo the per-row filters (in place) --- */
    uint8_t *prev = NULL;
    for (uint32_t y = 0; y < h; y++) {
        uint8_t *line = raw + (size_t)y * (rowbytes + 1);
        uint8_t ft = line[0];
        uint8_t *r = line + 1;
        switch (ft) {
        case 0: break;
        case 1: for (size_t i = fbpp; i < rowbytes; i++) r[i] += r[i - fbpp]; break;
        case 2: if (prev) for (size_t i = 0; i < rowbytes; i++) r[i] += prev[i]; break;
        case 3:
            for (size_t i = 0; i < rowbytes; i++) {
                unsigned a = i >= fbpp ? r[i - fbpp] : 0;
                unsigned b = prev ? prev[i] : 0;
                r[i] += (uint8_t)((a + b) >> 1);
            }
            break;
        case 4:
            for (size_t i = 0; i < rowbytes; i++) {
                int a = i >= fbpp ? r[i - fbpp] : 0;
                int b = prev ? prev[i] : 0;
                int c = (prev && i >= fbpp) ? prev[i - fbpp] : 0;
                r[i] += paeth(a, b, c);
            }
            break;
        default: die("corrupt PNG data (bad row filter %u)", ft);
        }
        prev = r;
    }

    /* --- convert every format to 8-bit RGB on black --- */
    image img = { w, h, xmalloc((size_t)w * h * 3) };
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *r = raw + (size_t)y * (rowbytes + 1) + 1;
        uint8_t *o = img.rgb + (size_t)y * w * 3;
        for (uint32_t x = 0; x < w; x++, o += 3) {
            unsigned R, G, B, A = 255;
            size_t i = (size_t)x * channels;
            switch (ctype) {
            case 0: {
                unsigned g = sample(r, i, depth);
                if (has_key && g == key[0]) A = 0;
                R = G = B = to8(g, depth);
                break;
            }
            case 2: {
                unsigned rr = sample(r, i, depth), gg = sample(r, i + 1, depth), bb = sample(r, i + 2, depth);
                if (has_key && rr == key[0] && gg == key[1] && bb == key[2]) A = 0;
                R = to8(rr, depth); G = to8(gg, depth); B = to8(bb, depth);
                break;
            }
            case 3: {
                unsigned idx = sample(r, i, depth);
                if ((int)idx >= npal) { R = G = B = 0; break; }
                R = pal[idx][0]; G = pal[idx][1]; B = pal[idx][2]; A = pal[idx][3];
                break;
            }
            case 4:
                R = G = B = to8(sample(r, i, depth), depth);
                A = to8(sample(r, i + 1, depth), depth);
                break;
            default: /* 6 */
                R = to8(sample(r, i, depth), depth);
                G = to8(sample(r, i + 1, depth), depth);
                B = to8(sample(r, i + 2, depth), depth);
                A = to8(sample(r, i + 3, depth), depth);
                break;
            }
            o[0] = blend(R, A);
            o[1] = blend(G, A);
            o[2] = blend(B, A);
        }
    }
    free(raw);
    return img;
}

/* ===================================================================== */
/* Scaling into the frame (G,B,R byte order)                              */
/* ===================================================================== */

enum { MODE_FIT, MODE_FILL, MODE_STRETCH, MODE_NONE };

/* Which colour goes in byte 0, 1, 2 of each pixel (0=R, 1=G, 2=B).
 * Default "GBR" = Xilinx AXI4-Stream video order. Change with -p. */
static int byte_order[3] = { 1, 2, 0 };

/* Bytes per pixel in the frame buffer: 4 (32-bit VDMA stream, default) or 3. */
static int bpp = 4;

/* For each output column (or row) work out which source pixels feed it. */
typedef struct { int i0, i1; float frac; } span;

static span *make_spans(int n_out, int origin, double scale, int n_src, int box)
{
    span *s = xmalloc(sizeof(span) * (size_t)n_out);
    for (int d = 0; d < n_out; d++) {
        double u0 = (d - origin) / scale;          /* source edges of this pixel */
        double u1 = (d - origin + 1) / scale;
        if (box) {                                 /* shrinking: average a box */
            int a = (int)floor(u0), b = (int)ceil(u1);
            if (b <= a) b = a + 1;
            if (a < 0) a = 0;
            if (b > n_src) b = n_src;
            if (a >= n_src) a = n_src - 1;
            if (b <= a) b = a + 1;
            s[d].i0 = a; s[d].i1 = b; s[d].frac = 0;
        } else {                                   /* enlarging: bilinear */
            double c = (u0 + u1) / 2 - 0.5;
            if (c < 0) c = 0;
            if (c > n_src - 1) c = n_src - 1;
            int a = (int)floor(c);
            int b = a + 1 < n_src ? a + 1 : a;
            s[d].i0 = a; s[d].i1 = b; s[d].frac = (float)(c - a);
        }
    }
    return s;
}

/* Fills frame (W*H*bpp bytes, G,B,R[,0]) with the image; area outside is black. */
static void render(const image *img, uint8_t *frame, int W, int H, int mode)
{
    double sx, sy;
    switch (mode) {
    case MODE_FIT:     sx = sy = fmin((double)W / img->w, (double)H / img->h); break;
    case MODE_FILL:    sx = sy = fmax((double)W / img->w, (double)H / img->h); break;
    case MODE_STRETCH: sx = (double)W / img->w; sy = (double)H / img->h; break;
    default:           sx = sy = 1.0; break;
    }
    int dw = (int)lround(img->w * sx), dh = (int)lround(img->h * sy);
    if (dw < 1) dw = 1;
    if (dh < 1) dh = 1;
    sx = (double)dw / img->w;
    sy = (double)dh / img->h;
    int ox = (W - dw) / 2, oy = (H - dh) / 2;      /* may be negative (crop) */

    int box = sx <= 1.0 && sy <= 1.0;             /* shrinking in both directions */
    span *xs = make_spans(W, ox, sx, (int)img->w, box);
    span *ys = make_spans(H, oy, sy, (int)img->h, box);

    memset(frame, 0, (size_t)W * H * bpp);
    int x_lo = ox > 0 ? ox : 0, x_hi = ox + dw < W ? ox + dw : W;
    int y_lo = oy > 0 ? oy : 0, y_hi = oy + dh < H ? oy + dh : H;

    for (int y = y_lo; y < y_hi; y++) {
        uint8_t *o = frame + ((size_t)y * W + x_lo) * bpp;
        for (int x = x_lo; x < x_hi; x++, o += bpp) {
            float rgb[3];
            if (box) {
                unsigned sum[3] = { 0, 0, 0 }, n = 0;
                for (int v = ys[y].i0; v < ys[y].i1; v++) {
                    const uint8_t *p = img->rgb + ((size_t)v * img->w + xs[x].i0) * 3;
                    for (int u = xs[x].i0; u < xs[x].i1; u++, p += 3) {
                        sum[0] += p[0]; sum[1] += p[1]; sum[2] += p[2]; n++;
                    }
                }
                for (int c = 0; c < 3; c++) rgb[c] = (float)sum[c] / n;
            } else {
                const uint8_t *p00 = img->rgb + ((size_t)ys[y].i0 * img->w + xs[x].i0) * 3;
                const uint8_t *p01 = img->rgb + ((size_t)ys[y].i0 * img->w + xs[x].i1) * 3;
                const uint8_t *p10 = img->rgb + ((size_t)ys[y].i1 * img->w + xs[x].i0) * 3;
                const uint8_t *p11 = img->rgb + ((size_t)ys[y].i1 * img->w + xs[x].i1) * 3;
                float fx = xs[x].frac, fy = ys[y].frac;
                for (int c = 0; c < 3; c++) {
                    float top = p00[c] + (p01[c] - p00[c]) * fx;
                    float bot = p10[c] + (p11[c] - p10[c]) * fx;
                    rgb[c] = top + (bot - top) * fy;
                }
            }
            /* byte k of each pixel gets colour byte_order[k] (default G,B,R) */
            for (int k = 0; k < 3; k++)
                o[k] = (uint8_t)(rgb[byte_order[k]] + 0.5f);
        }
    }
    free(xs);
    free(ys);
}

/* ===================================================================== */
/* Hardware                                                               */
/* ===================================================================== */

/* AXI VDMA read-channel (MM2S) registers, from Xilinx PG020 */
#define MM2S_VDMACR        0x00
#define MM2S_VDMASR        0x04
#define VDMA_VERSION       0x2C
#define MM2S_VSIZE         0x50
#define MM2S_HSIZE         0x54
#define MM2S_FRMDLY_STRIDE 0x58
#define MM2S_START_ADDR1   0x5C

static volatile uint32_t *vdma;
static inline uint32_t vrd(unsigned off)             { return vdma[off / 4]; }
static inline void     vwr(unsigned off, uint32_t v) { vdma[off / 4] = v; }

static void check_fpga_loaded(void)
{
    char st[64] = "";
    FILE *f = fopen("/sys/class/fpga_manager/fpga0/state", "r");
    if (f) {
        if (!fgets(st, sizeof st, f)) st[0] = 0;
        fclose(f);
    }
    if (strncmp(st, "operating", 9) != 0)
        die("the FPGA is not programmed (fpga0 state: '%s').\n"
            "Load the overlay first (hdmi_start.sh). Touching the VDMA without a\n"
            "bitstream would hang the board.", st[0] ? strtok(st, "\n") : "unknown");
}

/* Refuse to write over RAM that Linux is using. */
static void check_fb_not_linux_ram(unsigned long fb, size_t size)
{
    FILE *f = fopen("/proc/iomem", "r");
    if (!f) die("cannot read /proc/iomem to check the frame buffer address");
    char line[256];
    int ok = 1;
    while (fgets(line, sizeof line, f)) {
        unsigned long a, b;
        if (line[0] == ' ') continue;                       /* only top-level entries */
        if (!strstr(line, "System RAM")) continue;
        if (sscanf(line, "%lx-%lx", &a, &b) != 2) continue;
        if (a == 0 && b == 0) die("run show_png as root (needed to read /proc/iomem)");
        if (fb <= b && fb + size - 1 >= a) ok = 0;
    }
    fclose(f);
    if (!ok)
        die("frame buffer 0x%08lX-0x%08lX is inside Linux's RAM.\n"
            "Add mem=496M to the kernel bootargs (see README.md) - writing\n"
            "there now would corrupt the running system.", fb, (unsigned long)(fb + size - 1));
}

static void show_on_hdmi(const uint8_t *frame, int W, int H,
                         unsigned long fb_addr, unsigned long vdma_addr, int force)
{
    size_t bytes = (size_t)W * H * bpp;         /* multiple of 4 for 720p and 1080p */
    long page = sysconf(_SC_PAGESIZE);
    size_t map_len = (bytes + page - 1) / page * page;

    if ((fb_addr % page) || (vdma_addr % page)) die("addresses must be page aligned");
    if (!force) {
        check_fpga_loaded();
        check_fb_not_linux_ram(fb_addr, map_len);
    }

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) die("open /dev/mem: %s (run as root)", strerror(errno));

    /* 1. Copy the picture into the frame buffer. The mapping is uncached, so
     *    write whole aligned 32-bit words (unaligned access would fault). */
    void *fbm = mmap(NULL, map_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)fb_addr);
    if (fbm == MAP_FAILED) die("mmap frame buffer at 0x%08lX: %s", fb_addr, strerror(errno));
    volatile uint32_t *dst = fbm;
    const uint8_t *src = frame;
    for (size_t i = 0; i < bytes / 4; i++, src += 4) {
        uint32_t w;
        memcpy(&w, src, 4);
        dst[i] = w;
    }
    munmap(fbm, map_len);

    /* 2. Program the VDMA read channel. */
    void *vm = mmap(NULL, 0x10000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)vdma_addr);
    if (vm == MAP_FAILED) die("mmap VDMA at 0x%08lX: %s", vdma_addr, strerror(errno));
    vdma = vm;

    uint32_t ver = vrd(VDMA_VERSION);
    printf("VDMA at 0x%08lX, version register 0x%08X\n", vdma_addr, ver);
    if (ver == 0 || ver == 0xFFFFFFFF)
        fprintf(stderr, "Warning: that does not look like an AXI VDMA. Check the address (-d)\n"
                        "in Vivado's Address Editor.\n");

    /* Stop cleanly first: clear "run" and wait until the VDMA reports halted,
     * so no memory reads are left half-finished in the HP0 port. A reset in the
     * middle of a transfer can leave stale data there, which the restarted VDMA
     * would take as its first pixels: the picture shifts right. */
    if (!(vrd(MM2S_VDMASR) & 1u)) {
        vwr(MM2S_VDMACR, vrd(MM2S_VDMACR) & ~1u);
        for (int i = 0; i < 1000 && !(vrd(MM2S_VDMASR) & 1u); i++) usleep(100);
        if (!(vrd(MM2S_VDMASR) & 1u))
            fprintf(stderr, "Warning: VDMA did not halt cleanly before restart\n");
    }
    vwr(MM2S_VDMACR, 1u << 2);                         /* soft reset */
    for (int i = 0; i < 1000 && (vrd(MM2S_VDMACR) & (1u << 2)); i++) usleep(100);
    if (vrd(MM2S_VDMACR) & (1u << 2)) die("VDMA reset did not finish - is the stream clock running?");

    vwr(MM2S_VDMACR, (1u << 0) | (1u << 1));           /* run, circular over the frame stores */
    vwr(MM2S_START_ADDR1, (uint32_t)fb_addr);
    vwr(MM2S_FRMDLY_STRIDE, (uint32_t)(W * bpp));      /* bytes from one line to the next */
    vwr(MM2S_HSIZE, (uint32_t)(W * bpp));              /* bytes per line */
    vwr(MM2S_VSIZE, (uint32_t)H);                      /* lines - this write starts it */

    usleep(100000);
    uint32_t sr = vrd(MM2S_VDMASR);
    printf("VDMA status 0x%08X:%s%s%s%s\n", sr,
           (sr & 1) ? " HALTED" : " running",
           (sr & (1u << 4)) ? " INTERNAL-ERROR" : "",
           (sr & (1u << 5)) ? " SLAVE-ERROR" : "",
           (sr & (1u << 6)) ? " DECODE-ERROR" : "");
    if (sr & (1u << 4))
        fprintf(stderr, "Internal error usually means HSIZE/VSIZE do not match the VDMA settings\n"
                        "(VDMA stream width must be 32 bits, or use -b 3 for a 24-bit VDMA).\n");
    if (sr & ((1u << 5) | (1u << 6)))
        fprintf(stderr, "Slave/decode error: the frame buffer address is not reachable through\n"
                        "S_AXI_HP0 - check the Address Editor.\n");

    munmap(vm, 0x10000);
    close(fd);
}

static void write_ppm(const char *path, const uint8_t *frame, int W, int H)
{
    FILE *f = fopen(path, "wb");
    if (!f) die("cannot create %s: %s", path, strerror(errno));
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (size_t i = 0; i < (size_t)W * H; i++) {
        const uint8_t *p = frame + i * bpp;             /* G, B, R -> R, G, B */
        uint8_t rgb[3];
        for (int k = 0; k < 3; k++) rgb[byte_order[k]] = p[k];
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
}

/* ===================================================================== */

static void usage(void)
{
    fprintf(stderr,
        "usage: show_png [-r 720p|1080p] [-m fit|fill|stretch|none] [-f fb_addr]\n"
        "                [-d vdma_addr] [-p GBR] [-b 4|3] [-o test.ppm] [-F] picture.png\n");
    exit(2);
}

int main(int argc, char **argv)
{
    int W = 1280, H = 720, mode = MODE_FIT, force = 0;
    unsigned long fb_addr = DEFAULT_FB_ADDR, vdma_addr = DEFAULT_VDMA_ADDR;
    const char *ppm = NULL;
    int opt;

    while ((opt = getopt(argc, argv, "r:m:f:d:p:b:o:Fh")) != -1) {
        switch (opt) {
        case 'r':
            if (!strcmp(optarg, "720p"))       { W = 1280; H = 720; }
            else if (!strcmp(optarg, "1080p")) { W = 1920; H = 1080; }
            else usage();
            break;
        case 'm':
            if (!strcmp(optarg, "fit"))          mode = MODE_FIT;
            else if (!strcmp(optarg, "fill"))    mode = MODE_FILL;
            else if (!strcmp(optarg, "stretch")) mode = MODE_STRETCH;
            else if (!strcmp(optarg, "none"))    mode = MODE_NONE;
            else usage();
            break;
        case 'f': fb_addr = strtoul(optarg, NULL, 0); break;
        case 'd': vdma_addr = strtoul(optarg, NULL, 0); break;
        case 'o': ppm = optarg; break;
        case 'p': {
            const char *names = "RGB";
            int seen = 0;
            if (strlen(optarg) != 3) usage();
            for (int k = 0; k < 3; k++) {
                const char *c = strchr(names, optarg[k] & ~0x20);   /* upper-case */
                if (!c || !optarg[k]) usage();
                byte_order[k] = (int)(c - names);
                seen |= 1 << byte_order[k];
            }
            if (seen != 7) usage();                                 /* each of R, G, B once */
            break;
        }
        case 'b':
            bpp = atoi(optarg);
            if (bpp != 3 && bpp != 4) usage();
            break;
        case 'F': force = 1; break;
        default: usage();
        }
    }
    if (optind != argc - 1) usage();

    double t0 = now_ms();
    image img = load_png(argv[optind]);
    double t1 = now_ms();
    printf("Decoded %s: %ux%u in %.0f ms\n", argv[optind], img.w, img.h, t1 - t0);

    uint8_t *frame = xmalloc((size_t)W * H * bpp);
    render(&img, frame, W, H, mode);
    double t2 = now_ms();
    printf("Scaled to %dx%d in %.0f ms\n", W, H, t2 - t1);
    free(img.rgb);

    if (ppm) {
        write_ppm(ppm, frame, W, H);
        printf("Wrote %s (test mode, hardware not touched)\n", ppm);
    } else {
        show_on_hdmi(frame, W, H, fb_addr, vdma_addr, force);
        printf("Done in %.0f ms total.\n", now_ms() - t0);
    }
    free(frame);
    return 0;
}
