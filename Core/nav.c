// nav.c - Direct-To navigation, airport search, magnetic variation.
#include "efis.h"
#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>
#define K (M_PI / 180.0)
#define NM 3440.065

#define VREC 40
#define FREC 16
static int cnt, vcnt, fcnt;
static char cycle[13];
static const char *idents, *names;
static const uint8_t *pos, *order, *var, *vor, *fix;

static int32_t rd32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
static int rd16u(const uint8_t *p) { return p[0] | p[1] << 8; }
static int rd16s(const uint8_t *p) { return (int16_t)rd16u(p); }

bool db_load(const void *d, long size) {
    const uint8_t *p = d;
    cnt = vcnt = fcnt = 0;
    if (!p || size < 28 || memcmp(p, "EFN3", 4)) return false;
    int n = rd32(p + 4), m = rd32(p + 8), k = rd32(p + 12);
    if (n < 0 || n > 65535 || m < 0 || m > 65535 || k < 0 || k > 1000000 ||
        size != 28 + n * 34L + 41 * 73 * 2 + m * (long)VREC + k * (long)FREC) return false;
    idents = (const char *)p + 28;
    pos = p + 28 + n * 4L;
    order = pos + n * 8L;
    names = (const char *)order + n * 2L;
    var = (const uint8_t *)names + n * 20L;
    vor = var + 41 * 73 * 2;
    cnt = n;
    vcnt = m;
    fix = vor + m * (long)VREC;
    fcnt = k;
    memcpy(cycle, p + 16, 12);
    return true;
}
int db_count(void) { return cnt; }

static void trim(char *o, const char *s, int n) {
    memcpy(o, s, (size_t)n);
    o[n] = 0;
    while (n && o[n - 1] == ' ') o[--n] = 0;
}
waypoint_t db_airport(int i) {
    waypoint_t w;
    memset(&w, 0, sizeof w);
    if (i < 0 || i >= cnt) return w;
    trim(w.ident, idents + i * 4, 4);
    trim(w.name, names + i * 20, 20);
    w.lat = rd32(pos + i * 8) * 1e-5;
    w.lon = rd32(pos + i * 8 + 4) * 1e-5;
    return w;
}

void nav_vector(double la1, double lo1, double la2, double lo2, double *nm, double *brg) {
    double dla = (la2 - la1) * K, dlo = remainder(lo2 - lo1, 360) * K;
    double c1 = cos(la1 * K), c2 = cos(la2 * K), a = sin(dla / 2), b = sin(dlo / 2);
    if (nm) *nm = 2 * asin(fmin(1, sqrt(a * a + c1 * c2 * b * b))) * NM;
    if (brg) *brg = fmod(atan2(sin(dlo) * c2, sin(dla) + 2 * sin(la1 * K) * c2 * b * b) / K + 360, 360);
}

typedef struct { double d; int i; } near_t;
static int cmp(const void *a, const void *b) {
    double x = ((const near_t *)a)->d - ((const near_t *)b)->d;
    return x < 0 ? -1 : x > 0;
}
static int nearest(double lat, double lon, int *out, int want, const uint8_t *at, int stride, int count,
                   bool (*keep)(int, int), int which) {
    near_t *t = malloc(sizeof *t * (size_t)(count + 1));
    if (!t) return 0;
    int m = 0;
    for (int i = 0; i < count; i++) {
        if (keep && !keep(i, which)) continue;
        t[m].i = i;
        nav_vector(lat, lon, rd32(at + i * (long)stride) * 1e-5, rd32(at + i * (long)stride + 4) * 1e-5, &t[m].d, NULL);
        m++;
    }
    count = m;
    qsort(t, (size_t)count, sizeof *t, cmp);
    int n = want < count ? want : count;
    for (int i = 0; i < n; i++) out[i] = t[i].i;
    free(t);
    return n;
}
int db_nearest(double lat, double lon, int *out, int want) { return nearest(lat, lon, out, want, pos, 8, cnt, NULL, 0); }

int db_vor_count(void) { return vcnt; }
int db_vor_nearest(double lat, double lon, int *out, int want) { return nearest(lat, lon, out, want, vor + 4, VREC, vcnt, NULL, 0); }
waypoint_t db_vor(int i) {
    waypoint_t w;
    memset(&w, 0, sizeof w);
    if (i < 0 || i >= vcnt) return w;
    const uint8_t *p = vor + i * (long)VREC;
    trim(w.ident, (const char *)p, 4);
    w.lat = rd32(p + 4) * 1e-5;
    w.lon = rd32(p + 8) * 1e-5;
    w.khz = rd32(p + 12);
    trim(w.name, (const char *)p + 16, 20);
    w.type = rd32(p + 36);
    return w;
}
int db_vor_search(const char *q, int *out, int want) {
    int n = 0;
    size_t len = strlen(q);
    for (int pass = 0; pass < 2 && len; pass++)         // identifiers first, then names
        for (int i = 0; i < vcnt && n < want; i++) {
            waypoint_t w = db_vor(i);
            bool id = !strncasecmp(w.ident, q, len);
            if (pass ? len >= 3 && !id && strcasestr(w.name, q) : id) out[n++] = i;
        }
    return n;
}
int db_fix_count(void) { return fcnt; }
const char *db_cycle(void) { return cycle; }
static bool fix_keep(int i, int which) {
    bool vfr = fix[i * (long)FREC + 5] == 0;
    return which == FIX_ALL || vfr == (which == FIX_VFR);
}
waypoint_t db_fix(int i) {
    static const char *const kind[] = { "VFR waypoint", "RNAV waypoint", "Reporting point", "NRS waypoint",
                                        "Military waypoint", "Military rep. point", "Radar fix" };
    waypoint_t w;
    memset(&w, 0, sizeof w);
    if (i < 0 || i >= fcnt) return w;
    const uint8_t *p = fix + i * (long)FREC;
    trim(w.ident, (const char *)p, 5);
    snprintf(w.name, sizeof w.name, "%s, %.2s", kind[p[5] > 6 ? 6 : p[5]], (const char *)p + 6);
    w.lat = rd32(p + 8) * 1e-5;
    w.lon = rd32(p + 12) * 1e-5;
    return w;
}
int db_fix_nearest(double lat, double lon, int which, int *out, int want) {
    return nearest(lat, lon, out, want, fix + 8, FREC, fcnt, fix_keep, which);
}
int db_fix_search(const char *q, int which, int *out, int want) {
    int n = 0;
    size_t len = strlen(q);
    for (int i = 0; i < fcnt && n < want && len && len <= 5; i++)
        if (!strncasecmp((const char *)fix + i * (long)FREC, q, len) && fix_keep(i, which)) out[n++] = i;
    return n;
}
int db_search(const char *q, int *out, int want) {
    int n = 0, len = (int)strlen(q);
    if (!len) return 0;
    for (int k = 0; k < cnt && n < want && len <= 4; k++) {     // ident order
        int i = rd16u(order + k * 2);
        if (!strncasecmp(idents + i * 4, q, (size_t)len)) out[n++] = i;
    }
    if (len >= 3)
        for (int k = 0; k < cnt && n < want; k++) {
            int i = rd16u(order + k * 2);
            waypoint_t w = db_airport(i);
            if (strcasestr(w.name, q) && strncasecmp(w.ident, q, (size_t)len)) out[n++] = i;
        }
    return n;
}

double nav_variation(double lat, double lon) {
    if (!cnt) return 0;
    double y = fmin(39.999, fmax(0, (lat + 80) / 4)), x = fmin(71.999, fmax(0, (lon + 180) / 5));
    int i = (int)y, j = (int)x;
    const uint8_t *p = var + (i * 73 + j) * 2;
    double fy = y - i, fx = x - j;
    return ((rd16s(p) * (1 - fx) + rd16s(p + 2) * fx) * (1 - fy) +
            (rd16s(p + 146) * (1 - fx) + rd16s(p + 148) * fx) * fy) * 0.01;
}

// a point part of the way along the great circle
void nav_between(double la1, double lo1, double la2, double lo2, double f, double *lat, double *lon) {
    double nm;
    nav_vector(la1, lo1, la2, lo2, &nm, NULL);
    double d = nm / NM, a = d < 1e-9 ? 1 - f : sin((1 - f) * d) / sin(d), b = d < 1e-9 ? f : sin(f * d) / sin(d);
    double x = a * cos(la1 * K) * cos(lo1 * K) + b * cos(la2 * K) * cos(lo2 * K);
    double y = a * cos(la1 * K) * sin(lo1 * K) + b * cos(la2 * K) * sin(lo2 * K);
    *lat = atan2(a * sin(la1 * K) + b * sin(la2 * K), hypot(x, y)) / K;
    *lon = atan2(y, x) / K;
}

void nav_go(nav_t *n, const waypoint_t *w) {
    memset(n, 0, sizeof *n);
    if (w) { n->dest = *w; n->has_dest = true; }
}

void nav_update(nav_t *n, double lat, double lon, double track) {
    if (!n->has_dest) return;
    nav_vector(lat, lon, n->dest.lat, n->dest.lon, &n->dist, &n->brg);
    if (!n->has_org) {
        n->has_org = true;
        n->olat = lat;
        n->olon = lon;
        n->crs = n->dist > 0.1 ? n->brg : track;
    }
    double e, f, c = n->crs * K, la = n->olat * K;
    nav_vector(n->olat, n->olon, lat, lon, &e, &f);
    e /= NM;
    double a = f * K - c, g = atan2(sin(e) * cos(a), cos(e));
    n->xtk = asin(sin(e) * sin(a)) * NM;
    n->dtk = fmod(atan2(sin(c) * cos(la), cos(c) * cos(la) * cos(g) - sin(la) * sin(g)) / K + 360, 360);
    n->to = fabs(remainder(n->brg - n->dtk, 360)) < 90;
    n->ok = true;
}
