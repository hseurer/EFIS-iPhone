// map.c - moving chart: tile cache, drawing, and choosing tiles to store.
// Tiles are 256-pixel Web Mercator squares.  The platform side loads them:
// it asks map_want() what is needed and hands pixels back through map_put().
#include "efis.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef __APPLE__
#include <dispatch/dispatch.h>
#endif
#define SLOTS 192                       // 48 MB of decoded tiles at most
#define GRID 40
enum { FREE, WANTED, LOADING, READY, MISSING, FAILED };

typedef struct { tile_t t; int state; bool old; long used; double retry, near; uint32_t *px; } slot_t;
static slot_t slot[SLOTS];
static long frame, gen;
static double now;
static struct { const uint32_t *px; uint32_t ox, oy; int sh; } grid[GRID * GRID];
static int gw, gh;

void map_project(double lat, double lon, double *x, double *y) {
    lat = fmax(-85, fmin(85, lat)) * M_PI / 180;
    *x = (lon + 180) / 360;
    *y = (1 - asinh(tan(lat)) / M_PI) / 2;
}
void map_unproject(double x, double y, double *lat, double *lon) {
    *lon = x * 360 - 180;
    *lat = atan(sinh(M_PI * (1 - 2 * y))) * 180 / M_PI;
}
int map_min_level(int chart) { return chart == CH_IFR ? 7 : 8; }

static slot_t *find(tile_t t) {
    for (int i = 0; i < SLOTS; i++)
        if (slot[i].state != FREE && slot[i].t.x == t.x && slot[i].t.y == t.y && slot[i].t.z == t.z && slot[i].t.chart == t.chart)
            return &slot[i];
    return NULL;
}
static slot_t *need(tile_t t, double near) {
    slot_t *s = find(t);
    if (!s) {
        for (int i = 0; i < SLOTS; i++) {           // a free slot, else the longest unused
            slot_t *c = &slot[i];
            if (c->state == LOADING || (c->state != FREE && c->used >= frame)) continue;
            if (!s || c->state == FREE || (s->state != FREE && c->used < s->used)) s = c;
            if (s->state == FREE) break;
        }
        if (!s) return NULL;
        s->t = t;
        s->state = WANTED;
    }
    if (s->state == FAILED && now > s->retry) s->state = WANTED;
    s->used = frame;
    s->near = near;
    return s;
}

bool map_want(tile_t *t) {
    slot_t *b = NULL;
    for (int i = 0; i < SLOTS; i++)     // only what the last frame asked for, middle first
        if (slot[i].state == WANTED && slot[i].used == frame && (!b || slot[i].near < b->near)) b = &slot[i];
    if (!b) return false;
    b->state = LOADING;
    *t = b->t;
    return true;
}
void map_put(tile_t t, int result, const uint32_t *px) {
    slot_t *s = find(t);
    if (!s || s->state != LOADING) return;
    bool ok = result == TILE_OK || result == TILE_OLD;
    if (ok && px && !s->px) s->px = malloc(256 * 256 * 4);
    if (ok && px && s->px) {
        memcpy(s->px, px, 256 * 256 * 4);
        s->old = result == TILE_OLD;
        s->state = READY;
    } else {
        s->state = result == TILE_NONE ? MISSING : FAILED;
        s->retry = now + 15;
    }
    gen++;
}
void map_forget(void) {                 // new chart edition, or stored charts deleted
    for (int i = 0; i < SLOTS; i++) slot[i].state = FREE;
    gen++;
}

// ---- drawing ---------------------------------------------------------------
typedef struct { uint32_t *out; int w, y0, y1; int32_t u, v, ux, uy, vx, vy; } job_t;
#define BG 0xFF3A4048u

static void rows(void *ctx, size_t k) {
    const job_t *j = ctx;
    int a = j->y0 + (int)k * 32, b = a + 32 < j->y1 ? a + 32 : j->y1;
    for (int y = a; y < b; y++) {
        int32_t u = j->u + (int32_t)((int64_t)j->uy * (y - j->y0)), v = j->v + (int32_t)((int64_t)j->vy * (y - j->y0));
        uint32_t *o = j->out + (long)y * j->w;
        for (int x = 0; x < j->w; x++, u += j->ux, v += j->vx) {
            int c = u >> 24, r = v >> 24;
            if ((unsigned)c >= (unsigned)gw || (unsigned)r >= (unsigned)gh || !grid[r * GRID + c].px) { *o++ = BG; continue; }
            int g = r * GRID + c, sh = grid[g].sh;
            uint32_t uu = (((uint32_t)u & 0xFFFFFF) + grid[g].ox) >> sh, vv = (((uint32_t)v & 0xFFFFFF) + grid[g].oy) >> sh;
            uint32_t iu = uu >> 16, iv = vv >> 16, fu = uu >> 8 & 255, fv = vv >> 8 & 255;
            uint32_t du = iu < 255, dv = iv < 255 ? 256 : 0;
            const uint32_t *p = grid[g].px + iv * 256 + iu;
            uint32_t p0 = p[0], p1 = p[du], p2 = p[dv], p3 = p[dv + du], m = 0xFF00FF;
            uint32_t t0 = ((p0 & m) * (256 - fu) + (p1 & m) * fu) >> 8 & m, t1 = ((p0 >> 8 & m) * (256 - fu) + (p1 >> 8 & m) * fu) >> 8 & m;
            uint32_t b0 = ((p2 & m) * (256 - fu) + (p3 & m) * fu) >> 8 & m, b1 = ((p2 >> 8 & m) * (256 - fu) + (p3 >> 8 & m) * fu) >> 8 & m;
            *o++ = 0xFF000000u | ((t0 * (256 - fv) + b0 * fv) >> 8 & m) | (((t1 * (256 - fv) + b1 * fv) >> 8 & m) << 8);
        }
    }
}

int map_draw(uint32_t *px, int w, int h, int y0, const mapview_t *m, double t) {
    static uint32_t *buf;
    static int bw, bh;
    static mapview_t last;
    static long last_gen;
    static int last_y0, note;
    now = t;
    frame++;
    if (y0 < 0 || y0 >= h) return 0;
    if (w != bw || h != bh) {
        free(buf);
        buf = malloc((size_t)w * (size_t)h * 4);
        bw = buf ? w : 0;
        bh = h;
        last_y0 = -1;
    }
    if (!buf) return 0;
    // pick the level whose pixels are enlarged 1.25 to 2.5 times: sharp but legible
    int z = (int)floor(log2(m->scale / 256 / 1.25));
    z = z < map_min_level(m->chart) ? map_min_level(m->chart) : z > MAP_MAX_LEVEL ? MAP_MAX_LEVEL : z;
    double n = (double)(1 << z), k = 256 * n / m->scale, sn = sin(m->rot), cs = cos(m->rot);
    // tiles under the four corners
    double x0 = 1e18, x1 = -1e18, ty0 = 1e18, ty1 = -1e18;
    for (int i = 0; i < 4; i++) {
        double dx = (i & 1 ? w : 0) - m->sx, dy = (i & 2 ? h : y0) - m->sy;
        double u = m->cx * n + (dx * cs - dy * sn) * k / 256, v = m->cy * n + (dx * sn + dy * cs) * k / 256;
        x0 = fmin(x0, u); x1 = fmax(x1, u); ty0 = fmin(ty0, v); ty1 = fmax(ty1, v);
    }
    int gx = (int)floor(x0) - 1, gy = (int)floor(ty0) - 1;
    gw = (int)floor(x1) + 2 - gx;
    gh = (int)floor(ty1) + 2 - gy;
    if (gw > GRID) gw = GRID;
    if (gh > GRID) gh = GRID;
    note = 0;
    int cxi = (int)floor(m->cx * n), cyi = (int)floor(m->cy * n);
    for (int r = 0; r < gh; r++)
        for (int c = 0; c < gw; c++) {
            int g = r * GRID + c, N = 1 << z;
            grid[g].px = NULL;
            int ty = gy + r, tx = ((gx + c) % N + N) % N;
            if (r == 0 || c == 0 || r == gh - 1 || c == gw - 1 || ty < 0 || ty >= N) continue;
            // turned chart: skip squares that are wholly off the screen
            double ex = (gx + c + 0.5 - m->cx * n) * 256 / k, ey = (ty + 0.5 - m->cy * n) * 256 / k, rad = 182 / k;
            double qx = m->sx + ex * cs + ey * sn, qy = m->sy - ex * sn + ey * cs;
            if (qx < -rad || qx > w + rad || qy < y0 - rad || qy > h + rad) continue;
            bool ask = true;
            for (int sh = 0; z - sh >= map_min_level(m->chart) && sh <= 5; sh++) {     // coarser stand-ins
                tile_t q = { m->chart, z - sh, tx >> sh, ty >> sh };
                // the next level out is always fetched too: it is the one stored for offline use
                slot_t *s = ask || sh == 1 ? need(q, hypot(ex, ey) + sh) : find(q);
                if (!s) continue;
                if (!ask) s->used = frame;
                if (s->state == READY) {
                    grid[g].px = s->px;
                    grid[g].sh = sh;
                    grid[g].ox = (uint32_t)(tx & ((1 << sh) - 1)) << 24;
                    grid[g].oy = (uint32_t)(ty & ((1 << sh) - 1)) << 24;
                    if (s->old) note |= MAP_OLD;
                    break;
                }
                if (ask && gx + c == cxi && ty == cyi)
                    note |= s->state == MISSING ? MAP_NONE : s->state == FAILED ? MAP_OFFLINE : MAP_LOADING;
                if (s->state != MISSING && s->state != FAILED) ask = false;     // still coming
            }
            if (gx + c == cxi && ty == cyi && grid[g].px) note &= ~(MAP_NONE | MAP_OFFLINE | MAP_LOADING);
        }
    bool same = last_y0 == y0 && last_gen == gen && last.chart == m->chart && last.scale == m->scale &&
                last.sx == m->sx && last.sy == m->sy && fabs(remainder(last.rot - m->rot, 2 * M_PI)) < 0.0015 &&
                hypot(last.cx - m->cx, last.cy - m->cy) * m->scale < 0.3;
    if (!same) {
        double dx = 0.5 - m->sx, dy = y0 + 0.5 - m->sy;
        double u = (m->cx * n - gx) * 256 + (dx * cs - dy * sn) * k - 0.5, v = (m->cy * n - gy) * 256 + (dx * sn + dy * cs) * k - 0.5;
        job_t j = { buf, w, y0, h, (int32_t)(u * 65536), (int32_t)(v * 65536), (int32_t)lround(cs * k * 65536),
                    (int32_t)lround(-sn * k * 65536), (int32_t)lround(sn * k * 65536), (int32_t)lround(cs * k * 65536) };
        size_t jobs = (size_t)(h - y0 + 31) / 32;
#ifdef __APPLE__
        dispatch_apply_f(jobs, dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0), &j, rows);
#else
        for (size_t i = 0; i < jobs; i++) rows(&j, i);
#endif
        last = *m;
        last_gen = gen;
        last_y0 = y0;
    }
    memcpy(px + (long)y0 * w, buf + (long)y0 * w, (size_t)w * (size_t)(h - y0) * 4);
    return note;
}

// ---- tiles to store for a flight -------------------------------------------
int map_plan(int chart, double la0, double lo0, double la1, double lo1, double side, double ends, tile_t *out, int max) {
    enum { P = 600 };
    static double px[P], py[P], pr[P];
    double nm;
    int cnt = 0;
    nav_vector(la0, lo0, la1, lo1, &nm, NULL);
    int np = (int)fmin(P, fmax(1, ceil(nm / 4) + 1));
    for (int i = 0; i < np; i++) {
        double la, lo, d = np > 1 ? nm * i / (np - 1) : 0;
        nav_between(la0, lo0, la1, lo1, np > 1 ? (double)i / (np - 1) : 0, &la, &lo);
        map_project(la, lo, &px[i], &py[i]);
        double r = fmax(side, ends - fmin(d, nm - d));      // wider around both ends
        pr[i] = r / (21600 * cos(la * M_PI / 180));         // NM to map units
    }
    for (int z = map_min_level(chart); z <= MAP_STORE_LEVEL; z++) {
        double n = 1 << z, x0 = 2, x1 = -1, y0 = 2, y1 = -1;
        for (int i = 0; i < np; i++) {
            x0 = fmin(x0, px[i] - pr[i]); x1 = fmax(x1, px[i] + pr[i]);
            y0 = fmin(y0, py[i] - pr[i]); y1 = fmax(y1, py[i] + pr[i]);
        }
        for (int y = (int)fmax(0, floor(y0 * n)); y <= (int)fmin(n - 1, floor(y1 * n)); y++)
            for (int x = (int)fmax(0, floor(x0 * n)); x <= (int)fmin(n - 1, floor(x1 * n)); x++) {
                bool in = false;
                for (int i = 0; i < np && !in; i++) {
                    double ex = fmax(0, fmax(x / n - px[i], px[i] - (x + 1) / n)), ey = fmax(0, fmax(y / n - py[i], py[i] - (y + 1) / n));
                    in = ex * ex + ey * ey <= pr[i] * pr[i];
                }
                if (in && cnt < max) out[cnt++] = (tile_t){ chart, z, x, y };
            }
    }
    return cnt;
}
