#include "../Core/efis.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int bad; static double T = 100; static const int W = 1179, H = 2556;
#define OK(n, c) do { int ok_ = !!(c); printf("%s %s\n", ok_ ? "ok  " : "FAIL", n); bad += !ok_; } while (0)
static float S, OX, AY, HY;
static uint32_t *px;
static void feed(double dt, double spd) { static double tg; for (double e = T + dt; T < e; T += .01) { double a[3] = {0, 9.80665, 0}, w[3] = {0}; efis_imu(T, a, w); if (T - tg > 1) { tg = T; efis_gps(T, T, 45.54, -122.95, spd, spd > 0 ? 100 : -1, 60, .3); } } efis_render(px, T); }
static void at(int ph, int hsi, float x, float y) { efis_touch(ph, OX + x * S, (hsi ? HY : AY) + y * S, T); }
static void tap(int hsi, float x, float y) { at(0, hsi, x, y); feed(.08, 0); at(2, hsi, x, y); feed(.05, 0); }
static void arc(double a0, double a1, double sec) { int n = (int)(sec * 60); for (int i = 0; i <= n; i++) { double a = (a0 + (a1 - a0) * i / n) / 57.29578; at(i ? 1 : 0, 1, 233 + 165 * sin(a), 245 - 165 * cos(a)); T += sec / n; } at(2, 1, 0, 0); }
int main(void) {
    FILE *f = fopen("Resources/navdata.bin", "rb"); fseek(f, 0, 2); long z = ftell(f); rewind(f); void *d = malloc(z); if (fread(d, 1, z, f) != (size_t)z) return 1; OK("database", db_load(d, z)); OK("bad database refused", !db_load(d, z - 1)); db_load(d, z);
    px = malloc(4L * W * H); efis_init(NULL); efis_layout(W, H, 177, 102);
    S = W / 466.f; float slack = H - 279 - S * 852; OX = 0; AY = 177 + 36 * S + slack * .25f; HY = H - 102 - 430 * S - slack * .25f;
    settings_t *s = efis_settings(); efis_render(px, T); feed(5, 0); efis_events();
    OK("set level when still", efis_level() == 0 && s->levelled); feed(3, 0); OK("level shows level", fabs(efis_ahrs()->roll) < .01 && fabs(efis_ahrs()->pitch) < .01); efis_events();
    efis_touch(0, 90, 90, T); feed(.05, 0); efis_touch(2, 90, 90, T); OK("MENU", efis_events() & EV_MENU);
    tap(1, 233, 245); OK("centre with no waypoint opens Direct-To", efis_events() & EV_DIRECT);
    tap(1, 416, 55); OK("waypoint box opens Direct-To", efis_events() & EV_DIRECT);
    int k[50]; OK("search KHIO", db_search("khio", k, 50) >= 1 && !strcmp(db_airport(k[0]).ident, "KHIO")); waypoint_t w = db_airport(k[0]); printf("     %s %s %.4f %.4f\n", w.ident, w.name, w.lat, w.lon);
    int n = db_search("portland", k, 50); OK("search by name", n > 1); for (int i = 0; i < n && i < 4; i++) printf("     %s %s\n", db_airport(k[i]).ident, db_airport(k[i]).name);
    n = db_vor_nearest(45.54, -122.95, k, 50); OK("50 nearest VORs, closest first", n == 50 && !strcmp(db_vor(k[0]).ident, "UBG")); for (int i = 0; i < 4; i++) { waypoint_t q = db_vor(k[i]); double nm; nav_vector(45.54, -122.95, q.lat, q.lon, &nm, NULL); printf("     %s %s %.2f %.1f NM\n", q.ident, q.name, q.khz / 1000., nm); }
    OK("VOR search ident", db_vor_search("btg", k, 50) == 1 && db_vor(k[0]).khz == 116600); OK("VOR search name", db_vor_search("newberg", k, 50) == 1); OK("lists separate", db_search("UBG", k, 50) == 0 && db_vor_search("KHIO", k, 50) == 0);
    n = db_fix_nearest(45.54, -122.95, FIX_VFR, k, 50); OK("50 nearest VFR waypoints", n == 50); for (int i = 0; i < 3; i++) { waypoint_t q = db_fix(k[i]); double nm; nav_vector(45.54, -122.95, q.lat, q.lon, &nm, NULL); printf("     %s %s %.1f NM\n", q.ident, q.name, nm); }
    for (int i = 0; i < n; i++) if (strncmp(db_fix(k[i]).name, "VFR", 3)) bad++;
    n = db_fix_nearest(45.54, -122.95, FIX_IFR, k, 50); OK("50 nearest IFR waypoints", n == 50); for (int i = 0; i < 3; i++) printf("     %s %s\n", db_fix(k[i]).ident, db_fix(k[i]).name); for (int i = 0; i < n; i++) if (!strncmp(db_fix(k[i]).name, "VFR", 3)) bad++;
    OK("find NOONS", db_fix_search("noons", FIX_ALL, k, 50) == 1 && fabs(db_fix(k[0]).lat - 45.54) < .1); OK("filter: NOONS is not VFR", db_fix_search("NOONS", FIX_VFR, k, 50) == 0); OK("prefix VPP, VFR", db_fix_search("VPP", FIX_VFR, k, 50) > 5);
    OK("PDX VOR retired, UBG kept", db_vor_search("PDX", k, 50) == 0 && db_vor_search("UBG", k, 50) == 1); OK("Canadian VOR kept", db_vor_search("YVR", k, 50) == 1);
    efis_direct(&w); OK("direct turns CDI on", s->cdi && s->has_dest); feed(2, 30);
    tap(1, 233, 245); OK("centre tap hides CDI", !s->cdi); tap(1, 37, 55); OK("CDI button shows it", s->cdi);
    s->bug = 100; arc(30, 47, 1); OK("turn ring 17 deg slowly", s->bug == 117); int b = s->bug; arc(90, 60, .1); printf("     fast -30: %d -> %d\n", b, s->bug); OK("fast spin lands on fives", s->bug % 5 == 0 && abs(b - 30 - s->bug) <= 3);
    s->bug = 358; arc(350, 370, 1); OK("wraps through north", s->bug == 18);
    s->bug = 0; tap(1, 380, 406); OK("minus", s->bug == 359); tap(1, 436, 406); OK("plus", s->bug == 0);
    at(0, 1, 436, 406); for (int i = 0; i < 40; i++) feed(.033, 30); at(2, 1, 436, 406); OK("hold plus runs in fives", s->bug >= 15 && s->bug % 5 == 0);
    feed(3, 30); at(0, 1, 233, 245); for (int i = 0; i < 35; i++) feed(.033, 30); int e = efis_events(); at(2, 1, 233, 245); OK("hold centre: bug to track, CDI unchanged", (e & EV_THUD) && abs(s->bug - (int)(efis_shown_bearing(100) + .5)) <= 1 && s->cdi);
    efis_bright_delta(); efis_events(); at(0, 0, 200, 300); for (int i = 1; i < 10; i++) { T += .02; at(1, 0, 200, 300 - i * 10); } at(2, 0, 200, 210); OK("drag up = brighter", (efis_events() & EV_BRIGHT) && efis_bright_delta() > .15);
    at(0, 0, 233, 300); for (int i = 0; i < 35; i++) feed(.033, 0); OK("hold attitude opens menu", efis_events() & EV_MENU); at(2, 0, 233, 300);
    efis_toggle_diag(); feed(.1, 0); tap(1, 233, 245); OK("tap closes diagnostics", !(efis_events() & (EV_DIRECT | EV_MENU)));
    // every screen size: nothing may write outside the buffer (ASan), and save the small one
    const int L[][4] = {{750,1334,40,0},{1125,2436,132,102},{1206,2622,186,102},{1320,2868,186,102},{1080,2340,150,102}};
    for (int i = 0; i < 5; i++) { uint32_t *q = malloc(4L * L[i][0] * L[i][1]); efis_layout(L[i][0], L[i][1], L[i][2], L[i][3]); efis_render(q, T); efis_toggle_diag(); efis_render(q, T); efis_toggle_diag(); efis_render(q, T); if (!i) { f = fopen("test/out/se.bgr", "wb"); fwrite(q, 4, 750 * 1334, f); fclose(f); } free(q); }
    efis_layout(W, H, 177, 102); efis_toggle_diag(); efis_render(px, T); f = fopen("test/out/diag.bgr", "wb"); fwrite(px, 4, (long)W * H, f); fclose(f);
    printf("%d failures\n", bad); return bad;
}
