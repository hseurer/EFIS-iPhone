// Flies the recorded simulation through the exact code that ships in the app.
#include "../Core/efis.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static double (*I)[10]; static double (*Gp)[9]; static long ni, ng;
static void *rd(const char *p, long *n, int w) { FILE *f = fopen(p, "rb"); fseek(f, 0, 2); long z = ftell(f); rewind(f); void *b = malloc(z); if (fread(b, 1, z, f) != (size_t)z) exit(1); fclose(f); *n = z / (8 * w); return b; }
static uint32_t *px; static int W = 1179, H = 2556;
static void shot(const char *n, double t) { char p[99]; efis_render(px, t); sprintf(p, "test/out/%s.bgr", n); FILE *f = fopen(p, "wb"); fwrite(px, 4, W * H, f); fclose(f); }
static double opt(int c, char **v, const char *k, double d) { for (int i = 1; i < c; i++) if (!strncmp(v[i], k, strlen(k))) return atof(v[i] + strlen(k)); return d; }
int main(int c, char **v) {
    double lat = opt(c, v, "lat=", .3), tau = opt(c, v, "tau=", 0), hz = opt(c, v, "hz=", 1), o0 = opt(c, v, "o0=", 1e9), o1 = opt(c, v, "o1=", 1e9), baro = opt(c, v, "baro=", 1), shots = opt(c, v, "shots=", 0), lerr = opt(c, v, "lerr=", 0);
    long nd; void *db = rd("Resources/navdata.bin", &nd, 1);
    FILE *f = fopen("Resources/navdata.bin", "rb"); fseek(f, 0, 2); long sz = ftell(f); fclose(f); free(db); f = fopen("Resources/navdata.bin", "rb"); db = malloc(sz); if (fread(db, 1, sz, f) != (size_t)sz) return 1; fclose(f);
    if (!db_load(db, sz)) return puts("db"), 1;
    I = rd("test/out/imu.f64", &ni, 10); Gp = rd("test/out/gps.f64", &ng, 9); px = malloc(4L * W * H);
    efis_init(NULL); efis_layout(W, H, 177, 102);
    long g = 0; double sn = 0, se = 0, R = 0, Pp = 0, mr = 0, mp = 0, tr = 0, tp = 0, my = 0; long n = 0; int lv = -1, aided = 0; double nextb = 1, hs = 0, hm = 0, ht = 0; long hn = 0;
    const struct { double t; const char *n; } S[] = {{3.5,"level"},{30,"parked"},{165,"turn"},{230,"direct"},{335,"steep"},{600,"land"}}; int si = 0;
    for (long i = 0; i < ni; i++) {
        double t = I[i][0];
        efis_imu(t, &I[i][1], &I[i][4]);
        if (i % 4 == 0) {   // earth's field at Hillsboro: 52 uT, dip 67, through the true attitude, plus noise
            double D = 1 / 57.29578, r = I[i][7] * D, p = I[i][8] * D, y = (I[i][9] - nav_variation(45.54, -122.95)) * D, H = 52 * cos(67 * D), V = 52 * sin(67 * D);
            double n[3] = { H * cos(y), -H * sin(y), V };       // north seen from the heading frame
            double bx = n[0] * cos(p) - n[2] * sin(p), z1 = n[0] * sin(p) + n[2] * cos(p), by = n[1] * cos(r) + z1 * sin(r), bz = -n[1] * sin(r) + z1 * cos(r);
            double a = 20 * D, u = -bz, o = -bx, e = opt(c, v, "iron=", 0), b[3] = { by + e, cos(a) * u - sin(a) * o, sin(a) * u + cos(a) * o };
            for (int j = 0; j < 3; j++) b[j] += .6 * (rand() / (double)RAND_MAX - .5) * 2;
            efis_mag(t, b, 2);
            double hd; if (t > 14 && efis_heading(t, &hd)) { double q = fabs(remainder(hd - (I[i][9] - nav_variation(45.54, -122.95)), 360)); hs += q * q; hn++; if (q > hm) hm = q, ht = t; }
        }
        if (t > 5 && lv) { lv = efis_level(); }
        while (g < ng && Gp[g][0] + lat <= t) {
            double *q = Gp[g], k = tau > 0 ? .1 / (tau + .1) : 1; sn += k * (q[6] - sn); se += k * (q[7] - se);
            if (g % (int)(10 / hz + .5) == 0 && !(q[0] > o0 && q[0] < o1)) { double sp = hypot(sn, se); efis_gps(q[0] + lerr, t, q[1], q[2], sp, sp > .5 ? fmod(atan2(se, sn) * 57.29578 + 360, 360) : -1, q[5], .4); }
            if (baro && t > nextb) { nextb += 1; efis_baro(t, q[5] + .15 * (rand() / (double)RAND_MAX - .5)); }
            g++;
        }
        const ahrs_t *a = efis_ahrs();
        if (t > 14 && a->mode != AH_ALIGN) { double r = a->roll * 57.29578 - I[i][7], p = a->pitch * 57.29578 - I[i][8]; R += r * r; Pp += p * p; n++; aided += a->mode == AH_AIDED;
            if (fabs(r) > mr) mr = fabs(r), tr = t; if (fabs(p) > mp) mp = fabs(p), tp = t;
            if (t > 100 && t < 590) my = fmax(my, fabs(remainder(a->yaw * 57.29578 - I[i][9], 360))); }
        if (shots && t > 200 && !efis_nav()->has_dest) { double la, lo; efis_position(&la, &lo); int k[50]; db_nearest(la, lo, k, 50); db_fix_nearest(la, lo, FIX_VFR, k, 50); waypoint_t w = db_fix(k[0]); efis_direct(&w); efis_settings()->bug = 330; }
        if (shots && si < 6 && t > S[si].t) { shot(S[si].n, t); si++; }
    }
    printf("level %d roll rms %.2f max %.1f @%.0f  pitch rms %.2f max %.1f @%.0f  yaw max %.0f aided %ld%%\n", lv, sqrt(R / n), mr, tr, sqrt(Pp / n), mp, tp, my, 100L * aided / n); printf("%36scompass rms %.1f max %.1f @%.0f\n", "", sqrt(hs / hn), hm, ht);
}
