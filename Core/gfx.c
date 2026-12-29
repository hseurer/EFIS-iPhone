// gfx.c - anti-aliased shapes and text.  Co-ordinates are instrument units
// (466 across the display); g->s is pixels per unit.
#include "efis.h"
#include <math.h>
#include <string.h>
#include "font_data.h"

static inline void blend(uint32_t *p, uint32_t c, int a) {     // a: 0..256
    if (a <= 0) return;
    if (a >= 256) { *p = c | 0xFF000000u; return; }
    uint32_t d = *p, rb = d & 0xFF00FF, g = d & 0xFF00;
    rb = (rb + ((((c & 0xFF00FF) - rb) * (uint32_t)a) >> 8)) & 0xFF00FF;
    g = (g + ((((c & 0xFF00) - g) * (uint32_t)a) >> 8)) & 0xFF00;
    *p = 0xFF000000u | rb | g;
}
static int imax(int a, int b) { return a > b ? a : b; }
static int imin(int a, int b) { return a < b ? a : b; }

void g_origin(gfx_t *g, float ox, float oy) { g->ox = ox; g->oy = oy; }
void g_noclip(gfx_t *g) { g->cx0 = g->cy0 = 0; g->cx1 = g->w; g->cy1 = g->h; }
void g_clip(gfx_t *g, float x, float y, float w, float h) {
    g->cx0 = imax(0, (int)lroundf(g->ox + x * g->s));
    g->cy0 = imax(0, (int)lroundf(g->oy + y * g->s));
    g->cx1 = imin(g->w, (int)lroundf(g->ox + (x + w) * g->s));
    g->cy1 = imin(g->h, (int)lroundf(g->oy + (y + h) * g->s));
}

static uint32_t mix(uint32_t a, uint32_t b, float t) {
    int k = (int)(fminf(1, fmaxf(0, t)) * 256);
    blend(&a, b, k);
    return a | 0xFF000000u;
}

// nx*x + ny*y + d = units above the horizon.  Fills the clip rectangle.
void g_horizon(gfx_t *g, float nx, float ny, float d, uint32_t st, uint32_t sl, uint32_t gt, uint32_t gl) {
    uint32_t lut[1024];
    for (int i = 0; i < 1024; i++) {
        float h = (i - 511.5f) * 0.5f;
        lut[i] = h > 0 ? mix(sl, st, h / 200) : mix(gt, gl, -h / 200);
    }
    float k = 2.0f / g->s;
    int32_t step = (int32_t)(nx * k * 65536);
    for (int y = g->cy0; y < g->cy1; y++) {
        float h0 = (nx * (g->cx0 + 0.5f - g->ox) + ny * (y + 0.5f - g->oy)) * k + d * 2 + 512;
        int64_t h = (int64_t)(h0 * 65536);
        uint32_t *p = g->px + (long)y * g->w + g->cx0;
        for (int x = g->cx0; x < g->cx1; x++, h += step) {
            int i = (int)(h >> 16);
            *p++ = lut[i < 0 ? 0 : i > 1023 ? 1023 : i];
        }
    }
}

static void poly_px(gfx_t *g, uint32_t col, const float *x, const float *y, int n) {
    float area = 0, x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f, ea[8], eb[8], ec[8];
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        area += x[i] * y[j] - x[j] * y[i];
        x0 = fminf(x0, x[i]); x1 = fmaxf(x1, x[i]); y0 = fminf(y0, y[i]); y1 = fmaxf(y1, y[i]);
    }
    float sg = area >= 0 ? 1 : -1;
    int m = 0;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        float dx = x[j] - x[i], dy = y[j] - y[i], l = hypotf(dx, dy);
        if (l < 1e-3f) continue;
        ea[m] = -dy / l * sg;
        eb[m] = dx / l * sg;
        ec[m] = -(ea[m] * x[i] + eb[m] * y[i]) + 0.5f;
        m++;
    }
    if (m < 3 || !(x1 - x0 < 2e4f) || !(y1 - y0 < 2e4f)) return;
    int iy0 = imax(g->cy0, (int)floorf(y0 - 1)), iy1 = imin(g->cy1, (int)ceilf(y1 + 1));
    int ix0 = imax(g->cx0, (int)floorf(x0 - 1)), ix1 = imin(g->cx1, (int)ceilf(x1 + 1));
    for (int py = iy0; py < iy1; py++) {
        float lo = ix0, hi = ix1 - 1;
        for (int k = 0; k < m; k++) {
            float c = eb[k] * (py + 0.5f) + ec[k] + ea[k] * 0.5f;
            if (ea[k] > 1e-6f) lo = fmaxf(lo, -c / ea[k]);
            else if (ea[k] < -1e-6f) hi = fminf(hi, -c / ea[k]);
            else if (c <= 0) hi = lo - 1;
        }
        if (!(hi >= lo)) continue;
        uint32_t *row = g->px + (long)py * g->w;
        for (int px = (int)ceilf(lo), xe = (int)floorf(hi); px <= xe; px++) {
            float c = 1;
            for (int k = 0; k < m; k++) c = fminf(c, ea[k] * (px + 0.5f) + eb[k] * (py + 0.5f) + ec[k]);
            blend(row + px, col, (int)(c * 256));
        }
    }
}

void g_poly(gfx_t *g, uint32_t c, const float *xy, int n) {
    float x[8], y[8];
    if (n > 8) n = 8;
    for (int i = 0; i < n; i++) { x[i] = g->ox + xy[2 * i] * g->s; y[i] = g->oy + xy[2 * i + 1] * g->s; }
    poly_px(g, c, x, y, n);
}
void g_line(gfx_t *g, uint32_t c, float x0, float y0, float x1, float y1, float w) {
    float dx = x1 - x0, dy = y1 - y0, l = hypotf(dx, dy);
    if (l < 1e-4f) return;
    float ox = -dy / l * w / 2, oy = dx / l * w / 2;
    g_poly(g, c, (float[]){x0 + ox, y0 + oy, x1 + ox, y1 + oy, x1 - ox, y1 - oy, x0 - ox, y0 - oy}, 4);
}
void g_rect(gfx_t *g, uint32_t c, float x, float y, float w, float h, int alpha) {
    int x0 = imax(g->cx0, (int)lroundf(g->ox + x * g->s)), x1 = imin(g->cx1, (int)lroundf(g->ox + (x + w) * g->s));
    int y0 = imax(g->cy0, (int)lroundf(g->oy + y * g->s)), y1 = imin(g->cy1, (int)lroundf(g->oy + (y + h) * g->s));
    int a = alpha >= 255 ? 256 : alpha;
    for (int j = y0; j < y1; j++)
        for (int i = x0; i < x1; i++) blend(g->px + (long)j * g->w + i, c, a);
}
void g_ring(gfx_t *g, uint32_t c, float ux, float uy, float ur, float uw) {
    float cx = g->ox + ux * g->s, cy = g->oy + uy * g->s, ro = (ur + uw / 2) * g->s, ri = (ur - uw / 2) * g->s;
    for (int y = imax(g->cy0, (int)(cy - ro - 1)); y < imin(g->cy1, (int)(cy + ro + 2)); y++) {
        float dy = y + 0.5f - cy, o2 = (ro + 1) * (ro + 1) - dy * dy, i2 = (ri - 1) * (ri - 1) - dy * dy;
        if (o2 <= 0) continue;
        int a = (int)floorf(cx - sqrtf(o2)), b = (int)ceilf(cx + sqrtf(o2));
        int ha = b, hb = b;                         // hole
        if (ri > 1 && i2 > 0) { ha = (int)ceilf(cx - sqrtf(i2)); hb = (int)floorf(cx + sqrtf(i2)); }
        for (int x = imax(g->cx0, a); x < imin(g->cx1, b + 1); x++) {
            if (x > ha && x < hb) { x = hb - 1; continue; }
            float d = hypotf(x + 0.5f - cx, dy), v = ro - d;
            if (ri > 0) v = fminf(v, d - ri);
            blend(g->px + (long)y * g->w + x, c, (int)(fminf(v + 0.5f, 1) * 256));
        }
    }
}

float g_width(int font, const char *s) {
    float w = 0;
    for (; *s; s++) {
        int k = (uint8_t)*s - FONT_FIRST;
        if (k >= 0 && k < FONT_GLYPHS) w += fonts[font].g[k].adv;
    }
    return w / FONT_SCALE;
}

// (x, y): vertical centre of the capitals.  align 0 left, 1 centre, 2 right.
void g_text(gfx_t *g, int font, const char *s, float x, float y, uint32_t col, int align, float sn, float cs) {
    const font_t *f = &fonts[font];
    float k = g->s / FONT_SCALE, ik = 1 / k, X = g->ox + x * g->s, Y = g->oy + y * g->s;
    if (!(fabsf(X) < 2e4f) || !(fabsf(Y) < 2e4f)) return;
    float pen = align ? -g_width(font, s) * FONT_SCALE * (align == 1 ? 0.5f : 1) : 0;
    for (; *s; s++) {
        int q = (uint8_t)*s - FONT_FIRST;
        if (q < 0 || q >= FONT_GLYPHS) continue;
        const glyph_t *c = &f->g[q];
        const uint8_t *bits = f->bits + c->off;
        if (c->w) {
            float hw = c->w * 0.5f, hh = c->h * 0.5f, mx = (pen + c->x + hw) * k, my = (c->y + hh) * k;
            float px = X + mx * cs - my * sn, py = Y + mx * sn + my * cs;
            float ex = (fabsf(hw * cs) + fabsf(hh * sn)) * k + 1, ey = (fabsf(hw * sn) + fabsf(hh * cs)) * k + 1;
            for (int j = imax(g->cy0, (int)floorf(py - ey)); j < imin(g->cy1, (int)ceilf(py + ey)); j++)
                for (int i = imax(g->cx0, (int)floorf(px - ex)); i < imin(g->cx1, (int)ceilf(px + ex)); i++) {
                    float dx = i + 0.5f - X, dy = j + 0.5f - Y;
                    float u = (dx * cs + dy * sn) * ik - pen - c->x - 0.5f, v = (dy * cs - dx * sn) * ik - c->y - 0.5f;
                    int iu = (int)floorf(u), iv = (int)floorf(v);
                    if (iu < -1 || iv < -1 || iu >= c->w || iv >= c->h) continue;
                    float fu = u - iu, fv = v - iv, acc = 0;
                    for (int n = 0; n < 4; n++) {
                        int uu = iu + (n & 1), vv = iv + (n >> 1);
                        if (uu >= 0 && vv >= 0 && uu < c->w && vv < c->h)
                            acc += bits[vv * c->w + uu] * ((n & 1) ? fu : 1 - fu) * ((n >> 1) ? fv : 1 - fv);
                    }
                    blend(g->px + (long)j * g->w + i, col, (int)(acc * 1.004f + 0.5f));
                }
        }
        pen += c->adv;
    }
}
