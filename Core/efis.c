// efis.c - ties sensors, filter and navigation to the two instruments, lays
// them out for any phone in portrait, and turns touches into actions.
#include "efis.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define R2D (180.0 / M_PI)
#define G0 9.80665

#define WHITE 0xFFFFFF
#define BLACK 0x000000
#define YELLOW 0xFFD800
#define AMBER 0xFFA800
#define RED 0xFF2020
#define GREEN 0x30E060
#define CYAN 0x30D8FF
#define MAGENTA 0xFF50FF
#define GREY 0xB0B8C0
#define BTN 0x203040
#define PPD 7.2f                    // units per degree of pitch
#define SIGMA_WARN 3.0
#define SIGMA_FAIL 8.0
#define CROSS_WARN 14.0
#define CDI_FAR 2.0
#define CDI_NEAR 1.0

#define RING 256                    // about 2.5 s of samples, for levelling
#define BATCH 4                     // IMU samples per filter step (25 Hz)

static struct {
    settings_t set;
    ahrs_t ah;
    nav_t nav;
    // sensors
    double ring[RING][6];
    long nring;
    double batch[BATCH][6];
    int nb;
    double t_imu, t_batch;
    bool have_imu;
    // gps / baro
    bool have_pos, trk_ok;
    double lat, lon, var, gs, trk, alt, t_fix, sacc;
    double baro_t, baro_z, vs;
    bool have_baro;
    double alt_t, alt_z;
    double t_mag, hdg, field;       // compass: magnetic heading, degrees, before offset
    int mag_acc;
    bool have_mag;
    int gs_shown, alt_shown;
    // layout, pixels
    int w, h;
    float s, ox, ay, hy, split;     // scale, left edge, attitude and HSI origins
    float mx, my;                   // MENU button, top left corner
    float top, bot;                 // safe area
    // map
    double mapx, mapy;              // centre when it is not following the aircraft
    bool panned, panned0;
    mapview_t view;
    char date[CH_COUNT][12];
    int btn, note;
    float batt;                     // phone battery, 0..1, negative = unknown
    bool charging;
    int swipe;                      // 0 undecided, 1 sideways, 2 not
    // touch
    int zone;                       // 0 none, else Z_*
    float x0, y0, move;
    double t0, ang, accum, t_ang, rate, bug0;
    bool used;
    int events;
    float bright, bright_shown;
    double t_pop;
    bool diag;
    double t_draw, fps;
    uint32_t *px;
} E;
enum { Z_NONE, Z_MENU, Z_ATT, Z_ROSE, Z_RING, Z_WPT, Z_CDI, Z_MINUS, Z_PLUS, Z_EDGE, Z_MAP, Z_MBTN };
enum { B_NONE, B_CHART, B_UP, B_WPT, B_FULL, B_CTR, B_OUT, B_IN };

static double wrap360(double a) { a = fmod(a, 360); return a < 0 ? a + 360 : a; }
static double clampd(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

// ---- set-up ----------------------------------------------------------------
void efis_init(const settings_t *s) {
    memset(&E, 0, sizeof E);
    E.set = (settings_t){ .version = 3, .haptic = true, .bug = -1,
                          .zoom = 11.7,
                          .rot = { 0, 0, -1, 1, 0, 0, 0, -1, 0 } };     // upright, screen facing aft
    if (s && s->version == 3) E.set = *s;
    if (E.set.chart != CH_IFR) E.set.chart = CH_SEC;
    if (!(E.set.zoom >= 8 && E.set.zoom <= 14.5)) E.set.zoom = 11.7;
    if (E.set.has_dest) nav_go(&E.nav, &E.set.dest);
    ahrs_init(&E.ah, E.set.have_bias ? E.set.bias : NULL);
    E.t_fix = -1e9;
    E.t_pop = -1e9;
    E.batt = -1;
}
void efis_battery(float level, bool charging) { E.batt = level > 1 ? 1 : level; E.charging = charging; }
settings_t *efis_settings(void) { return &E.set; }
const ahrs_t *efis_ahrs(void) { return &E.ah; }
const nav_t *efis_nav(void) { return &E.nav; }
bool efis_position(double *lat, double *lon) { *lat = E.lat; *lon = E.lon; return E.have_pos; }
static double var_shown(void) { return E.set.true_north ? 0 : E.var; }
double efis_shown_bearing(double d) { return wrap360(d - var_shown()); }
bool efis_moving(void) { return E.gs > 2.5; }
void efis_chart_date(int c, const char *d) { if (c >= 0 && c < CH_COUNT) snprintf(E.date[c], sizeof E.date[c], "%s", d ? d : ""); }
void efis_toggle_diag(void) { E.diag = !E.diag; }
int efis_events(void) { int e = E.events; E.events = 0; return e; }
float efis_bright_delta(void) { float b = E.bright; E.bright = 0; return b; }
void efis_set_brightness_shown(float v) { E.bright_shown = v; }

static void restart(void) {
    ahrs_t old = E.ah;
    ahrs_init(&E.ah, old.bias_known ? old.bg : E.set.have_bias ? E.set.bias : NULL);
    E.ah.speed = old.speed;
    E.ah.vdot = old.vdot;
    E.ah.moved = old.moved;
    E.ah.t_fix = old.t_fix;
    E.nb = 0;
}
void efis_realign(void) { restart(); }

int efis_level(void) {
    // The phone faces the pilot, so "forward" is into the screen once the lean
    // of the mount is taken out.  One still reading is all that is needed.
    if (E.nring < 150) return 3;
    double m[6] = {0}, v[6] = {0};
    int n = 150;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 6; j++) m[j] += E.ring[(E.nring - 1 - i) % RING][j] / n;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 6; j++) v[j] = fmax(v[j], fabs(E.ring[(E.nring - 1 - i) % RING][j] - m[j]));
    if (fmax(v[0], fmax(v[1], v[2])) > 0.8 || fmax(v[3], fmax(v[4], v[5])) > 0.06) return 1;
    double g = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    if (fabs(g - G0) > 1) return 1;
    double d[3] = { -m[0] / g, -m[1] / g, -m[2] / g };          // down
    double f[3] = { d[2] * d[0], d[2] * d[1], -1 + d[2] * d[2] };
    double l = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    if (l < 0.5) return 2;                                      // lying too flat
    for (int i = 0; i < 3; i++) f[i] /= l;
    double r[3] = { d[1] * f[2] - d[2] * f[1], d[2] * f[0] - d[0] * f[2], d[0] * f[1] - d[1] * f[0] };
    for (int i = 0; i < 3; i++) { E.set.rot[i] = f[i]; E.set.rot[3 + i] = r[i]; E.set.rot[6 + i] = d[i]; }
    E.set.levelled = true;
    E.set.pitch_trim = 0;
    E.set.have_bias = false;        // bias is stored in aircraft axes, which just moved
    ahrs_init(&E.ah, NULL);
    E.nb = 0;
    E.events |= EV_SAVE | EV_THUD;
    return 0;
}

// ---- sensors ---------------------------------------------------------------
void efis_imu(double t, const double a[3], const double w[3]) {
    double *r = E.ring[E.nring++ % RING];
    for (int i = 0; i < 3; i++) { r[i] = a[i]; r[3 + i] = w[i]; }
    if (!E.have_imu || t - E.t_imu > 0.5 || t <= E.t_imu) {     // first, or back from background
        if (E.have_imu) restart();
        E.have_imu = true;
        E.t_imu = E.t_batch = t;
        E.nb = 0;
        return;
    }
    E.t_imu = t;
    const double *R = E.set.rot;
    double *b = E.batch[E.nb++];
    for (int i = 0; i < 3; i++) {
        b[i] = R[3 * i] * a[0] + R[3 * i + 1] * a[1] + R[3 * i + 2] * a[2];
        b[3 + i] = R[3 * i] * w[0] + R[3 * i + 1] * w[1] + R[3 * i + 2] * w[2];
    }
    if (E.nb < BATCH) return;
    ahrs_step(&E.ah, (const double (*)[6])E.batch, BATCH, (t - E.t_batch) / BATCH, t);
    if (E.have_mag) E.hdg = wrap360(E.hdg + E.ah.turn * R2D * (t - E.t_batch));  // gyro carries it between readings
    E.t_batch = t;
    E.nb = 0;
    if (E.ah.mode == AH_AIDED) {
        // between GPS fixes the filter's own velocity gives a smooth speed and track
        E.gs = hypot(E.ah.v[0], E.ah.v[1]);
        if (E.gs > 1.5) E.trk = wrap360(atan2(E.ah.v[1], E.ah.v[0]) * R2D);
        E.trk_ok = E.gs > (E.trk_ok ? 1.5 : 2.5);
    }
    if (E.ah.bias_known && !E.ah.moved && !E.set.have_bias && E.ah.still > 10) {
        memcpy(E.set.bias, E.ah.bg, sizeof E.set.bias);
        E.set.have_bias = true;
        E.events |= EV_SAVE;
    }
}

// Compass.  The field is levelled with the filter's own roll and pitch, which are
// not upset by turns or acceleration, so this avoids most of the turning and
// acceleration errors of a magnetic compass.  The gyro smooths it.
void efis_mag(double t, const double b[3], int acc) {
    const double *R = E.set.rot;
    double m[3], r = E.ah.roll, p = E.ah.pitch;
    E.mag_acc = acc;
    E.field = sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    // Earth's field is 22 to 67 uT everywhere; outside that, something is disturbing it
    if (acc < 0 || E.field < 20 || E.field > 72 || E.ah.mode == AH_ALIGN) return;
    for (int i = 0; i < 3; i++) m[i] = R[3 * i] * b[0] + R[3 * i + 1] * b[1] + R[3 * i + 2] * b[2];
    double x = m[0] * cos(p) + (m[1] * sin(r) + m[2] * cos(r)) * sin(p), y = m[1] * cos(r) - m[2] * sin(r);
    if (hypot(x, y) < 5) return;                    // field nearly vertical: no direction in it
    double h = atan2(-y, x) * R2D, e = remainder(h - E.hdg, 360), dt = clampd(t - E.t_mag, 0, 0.2);
    if (!E.have_mag || t - E.t_mag > 2 || fabs(e) > 60) E.hdg = wrap360(h);
    else E.hdg = wrap360(E.hdg + e * dt / (1.5 + dt));
    E.have_mag = true;
    E.t_mag = t;
}
bool efis_heading(double t, double *deg) {
    *deg = wrap360(E.hdg + E.set.hdg_offset);
    return E.have_mag && t - E.t_mag < 1.5 && E.ah.mode != AH_ALIGN;
}
bool efis_compass_match(void) {
    double h;
    if (!efis_heading(E.t_imu, &h) || !E.trk_ok || E.t_draw - E.t_fix > 3.5 || fabs(E.ah.turn) > 0.03) return false;
    double o = remainder(E.trk - E.var - E.hdg, 360);
    if (fabs(o) > 45) return false;                 // that is a fault, not an offset
    E.set.hdg_offset = round(o);
    E.events |= EV_SAVE | EV_THUD;
    return true;
}

void efis_baro(double t, double z) {
    if (E.have_baro) {
        double d = t - E.baro_t;
        if (d < 0.3) return;
        if (d < 5) E.vs += (d / (1.0 + d)) * ((z - E.baro_z) / d - E.vs);
        else E.vs = 0;
    }
    E.have_baro = true;
    E.baro_t = t;
    E.baro_z = z;
}

void efis_gps(double t, double now, double lat, double lon, double speed, double course, double alt, double sacc) {
    E.lat = lat;
    E.lon = lon;
    E.have_pos = true;
    E.t_fix = now;
    E.sacc = sacc;
    E.var = nav_variation(lat, lon);
    if (!E.have_baro) {
        double d = t - E.alt_t;
        if (d > 0.7 && d < 5) E.vs += 0.4 * ((alt - E.alt_z) / d - E.vs);
    }
    E.alt_t = t;
    E.alt_z = alt;
    E.alt = fabs(alt - E.alt) > 60 ? alt : E.alt + 0.6 * (alt - E.alt);
    bool has_course = course >= 0;
    if (speed >= 0 && (has_course || speed < 1)) {
        double c = has_course ? course / R2D : 0;
        ahrs_gps(&E.ah, speed * cos(c), speed * sin(c), -E.vs, t, fmax(0.5, sacc > 0 ? sacc : 0.5), 1.5);
        if (E.ah.mode != AH_AIDED) {
            E.gs = speed;
            E.trk_ok = has_course && speed > (E.trk_ok ? 1.5 : 2.5);
            if (E.trk_ok) E.trk = wrap360(course);
        }
    }
    nav_update(&E.nav, lat, lon, E.trk);
}

void efis_direct(const waypoint_t *w) {
    nav_go(&E.nav, w);
    E.set.has_dest = true;
    E.set.dest = *w;
    E.set.cdi = true;
    if (E.have_pos) nav_update(&E.nav, E.lat, E.lon, E.trk);
    E.events |= EV_SAVE | EV_THUD;
}

// ---- drawing: attitude -----------------------------------------------------
static gfx_t *g;
static const float CX = 233, CY = 233, HX = 233, HY = 245, RR = 164, DOT = 32;

static void txt(int f, const char *s, float x, float y, uint32_t c) { g_text(g, f, s, x, y, c, 1, 0, 1); }
static void flag(const char *s, uint32_t c, float y) {
    float n = g_width(F_M, s) + 16;
    g_rect(g, BLACK, CX - n / 2, y - 16, n, 32, 215);
    txt(F_M, s, CX, y, c);
}
static void deg3(char *o, double v) { int d = (int)(wrap360(v) + 0.5) % 360; snprintf(o, 8, "%03d", d ? d : 360); }

static void attitude(double roll, double pitch) {
    float s = (float)sin(roll / R2D), c = (float)cos(roll / R2D), ux = -s, uy = -c, rx = c, ry = -s;
    float h = (float)clampd(pitch * PPD, -196, 196);
    g_horizon(g, ux, uy, h - ux * CX - uy * CY, 0x0838B0, 0x3890F0, 0x9A6428, 0x4A2C10);
    float x = CX - ux * h, y = CY - uy * h;
    g_line(g, WHITE, x - rx * 420, y - ry * 420, x + rx * 420, y + ry * 420, 2.5f);
    float top = E.split;
    g_clip(g, 112, 88, 242, 262);
    for (int i = (int)ceil((pitch - 20) / 2.5); i * 2.5 <= pitch + 20; i++) {
        float k = (float)(i * 2.5 - pitch) * PPD;
        int m = i < 0 ? -i : i;
        if (!i || m > 36 || k <= -132 || k >= 122) continue;
        x = CX + ux * k;
        y = CY + uy * k;
        float w = m % 4 == 0 ? 46 : m % 2 == 0 ? 26 : 12;
        g_line(g, WHITE, x - rx * w, y - ry * w, x + rx * w, y + ry * w, 2.2f);
        if (m % 4 == 0) {
            char t[8];
            snprintf(t, sizeof t, "%d", m * 5 / 2);
            g_text(g, F_S, t, x - rx * 62, y - ry * 62, WHITE, 1, ry, rx);
            g_text(g, F_S, t, x + rx * 62, y + ry * 62, WHITE, 1, ry, rx);
        }
    }
    g_noclip(g);
    g->cy1 = (int)top;
    if (pitch > 30 || pitch < -25) {
        float q = pitch < 0 ? 1 : -1;
        for (int o = -60; o <= -20; o += 40)
            for (int e = -1; e < 2; e += 2)
                g_line(g, RED, CX + ux * q * o + rx * e * 55, CY + uy * q * o + ry * e * 55,
                       CX + ux * q * (o + 80), CY + uy * q * (o + 80), 9);
    }
    static const int mark[10] = { -60, -45, -30, -20, -10, 10, 20, 30, 45, 60 };
    for (int i = 0; i < 10; i++) {
        float t = (float)((mark[i] - roll) / R2D), a = sinf(t), b = -cosf(t);
        float n = mark[i] % 30 ? 10 : 16;
        if (b < -0.2f) g_line(g, WHITE, CX + a * 203, CY + b * 203, CX + a * (203 + n), CY + b * (203 + n), 3);
    }
    float px = -uy, py = ux;
    g_poly(g, WHITE, (float[]){ CX + ux * 203, CY + uy * 203, CX + ux * 220 + px * 11, CY + uy * 220 + py * 11,
                                CX + ux * 220 - px * 11, CY + uy * 220 - py * 11 }, 3);
    g_poly(g, BLACK, (float[]){ CX, 29, CX - 13, 53, CX + 13, 53 }, 3);
    g_poly(g, YELLOW, (float[]){ CX, 33, CX - 10, 51, CX + 10, 51 }, 3);
    for (int k = 0; k < 2; k++) {
        uint32_t col = k ? YELLOW : BLACK;
        float e = k ? 0 : 1.6f;
        for (int d = -1; d < 2; d += 2) {
            g_line(g, col, CX + d * (112 + e), CY, CX + d * (56 - e), CY, 6 + 2 * e);
            g_line(g, col, CX + d * 58, CY - 3 - e, CX + d * 58, CY + 14 + e, 6 + 2 * e);
        }
        g_rect(g, col, CX - 4 - e, CY - 4 - e, 8 + 2 * e, 8 + 2 * e, 255);
    }
}

static void box(float x, float w, const char *t, int f, uint32_t c, const char *label) {
    g_rect(g, BLACK, x, 210, w, 46, 175);
    txt(f, t, x + w / 2, 233, c);
    float n = g_width(F_S, label) + 8;
    g_rect(g, BLACK, x + (w - n) / 2, 190, n, 20, 130);
    txt(F_S, label, x + w / 2, 200, GREY);
}

// Full-width strip above the attitude, just under the phone's camera cut-out.
// Heading from the compass; the HSI below shows GPS track.
#define TAPE_Y -16
static void heading_tape(double deg, bool ok, bool weak) {
    const float y = TAPE_Y, k = 8;          // units per degree: about 58 degrees across the screen
    float x0 = -g->ox / g->s, w = g->w / g->s;          // the whole screen width
    char t[8];
    int save0 = g->cy0, save1 = g->cy1;
    g_rect(g, BLACK, x0, y - 18, w, 38, 175);
    if (ok) {
        g_clip(g, x0, y - 18, w, 38);
        int a = ((int)deg / 10 - 8) * 10;
        for (int i = 0; i < 18; i++, a += 10) {
            float x = CX + (float)(a - deg) * k;
            int n = (a + 360) % 360;
            for (int d = 0; d < 10; d++)        // every degree, longer at 5 and longest at 10
                g_line(g, d % 5 ? GREY : WHITE, x + d * k, y + 20, x + d * k, y + (d == 0 ? 7 : d == 5 ? 10 : 15), d % 5 ? 1.3f : 2.4f);
            snprintf(t, sizeof t, "%03d", n);
            txt(F_M, n % 90 ? t : n == 0 ? "N" : n == 90 ? "E" : n == 180 ? "S" : "W", x, y - 6, n % 90 ? WHITE : YELLOW);
        }
        if (E.set.bug >= 0) {           // parks at the edge when it is off the strip
            float x = CX + (float)clampd(remainder(E.set.bug - deg, 360) * k, x0 - CX + 14, x0 + w - CX - 14);
            g_poly(g, CYAN, (float[]){ x - 10, y - 18, x + 10, y - 18, x + 10, y - 9, x, y - 2, x - 10, y - 9 }, 5);
        }
        g_noclip(g);
        g->cy0 = save0;
        g->cy1 = save1;
    }
    // the value: large and bold, with a degree sign (\177 in this font)
    const float half = 46;
    g_rect(g, WHITE, CX - half, y - 20, 2 * half, 41, 255);
    g_rect(g, BLACK, CX - half + 1.5f, y - 18.5f, 2 * half - 3, 38, 255);
    deg3(t, deg);
    strcat(t, "\177");
    txt(F_L, ok ? t : "---", CX, y, ok && !weak ? WHITE : AMBER);
    g_rect(g, BLACK, 398, 24, 62, 30, 130);
    txt(F_S, E.set.true_north ? "HDG T" : "HDG M", 429, 39, ok && !weak ? WHITE : AMBER);
    if (ok && E.set.bug >= 0) {         // near the nose the box would hide the bug: ride on top of it
        float x = CX + (float)remainder(E.set.bug - deg, 360) * k;
        if (fabsf(x - CX) < half + 6)
            g_poly(g, CYAN, (float[]){ x - 9, y - 29, x + 9, y - 29, x + 9, y - 25, x, y - 19, x - 9, y - 25 }, 5);
    }
}

static const char *UNIT[3] = { "KT", "MPH", "KMH" };
static const double UK[3] = { 1.943844, 2.236936, 3.6 };

static void draw_attitude(double t, bool gps_ok) {
    const ahrs_t *a = &E.ah;
    double sig = ahrs_tilt_sigma(a) * R2D;
    bool stale = !E.have_imu || t - E.t_imu > 0.6;
    char s[24];
    g_noclip(g);
    g->cy1 = (int)E.split;
    if (stale || sig > SIGMA_FAIL) {
        g_rect(g, BLACK, -400, -400, 1300, 1300, 255);
        g_line(g, RED, 78, 78, 388, 388, 8);
        g_line(g, RED, 388, 78, 78, 388, 8);
        flag("ATTITUDE FAIL", RED, 165);
    } else if (a->mode == AH_ALIGN) {
        g_rect(g, BLACK, -400, -400, 1300, 1300, 255);
        flag(a->moved ? "ALIGNING" : "ALIGNING - HOLD STILL", AMBER, 150);
    } else {
        attitude(a->roll * R2D, a->pitch * R2D + E.set.pitch_trim);
        // slip ball and turn rate
        g_rect(g, BLACK, 173, 347, 120, 22, 150);
        g_ring(g, WHITE, CX - (float)clampd(a->slip * R2D * 4, -46, 46), 358, 5, 10);
        g_line(g, WHITE, CX - 13, 347, CX - 13, 369, 2);
        g_line(g, WHITE, CX + 13, 347, CX + 13, 369, 2);
        g_rect(g, BLACK, 153, 380, 160, 12, 150);
        float w = (float)clampd(a->turn * R2D * 18, -78, 78);
        g_rect(g, MAGENTA, CX + fminf(0, w), 383, fabsf(w), 6, 255);
        for (int m = -54; m <= 54; m += 54) g_line(g, WHITE, CX + m, 379, CX + m, 393, 2);
        g_rect(g, BLACK, 40, 260, 60, 24, 130);
        snprintf(s, sizeof s, "%.1fG", a->g_load);
        txt(F_S, s, 70, 272, WHITE);
        if (!E.set.levelled) flag("MENU: SET LEVEL FIRST", AMBER, 108);
        else if (a->cross * R2D > CROSS_WARN || sig > SIGMA_WARN) flag("CHECK ATTITUDE", AMBER, 108);
        else if (!gps_ok) flag("NO GPS - ATT DEGRADED", AMBER, 108);
    }
    double v = E.gs * UK[E.set.unit % 3], ft = E.alt * 3.28084, fpm = E.vs * 196.85;
    if (fabs(v - E.gs_shown) > 0.65) E.gs_shown = (int)(v + 0.5);
    if (fabs(ft - E.alt_shown) > 7) E.alt_shown = (int)lround(ft / 10) * 10;
    char lab[16];
    snprintf(lab, sizeof lab, "GS %s", UNIT[E.set.unit % 3]);
    snprintf(s, sizeof s, "%d", E.gs_shown);
    box(12, 92, gps_ok ? s : "---", F_L, gps_ok ? WHITE : AMBER, lab);
    snprintf(s, sizeof s, "%d", E.alt_shown);
    box(354, 100, gps_ok ? s : "----", strlen(s) < 5 ? F_L : F_M, gps_ok ? WHITE : AMBER, "GPS ALT");
    if (gps_ok) {
        int r = (int)((fabs(fpm) + 25) / 50) * 50;
        g_rect(g, BLACK, 366, 260, 76, 24, 130);
        snprintf(s, sizeof s, r ? "%+d" : "0", fpm > 0 ? r : -r);
        txt(F_S, s, 404, 272, GREEN);
    }
    double hdg;
    bool hok = efis_heading(t, &hdg);
    heading_tape(wrap360(hdg + (E.set.true_north ? E.var : 0)), hok, E.mag_acc < 1);
    if (t - E.t_pop < 1.5) {
        g_rect(g, BLACK, 133, 286, 200, 58, 235);
        g_rect(g, CYAN, 133, 285, 200, 2, 255);
        g_rect(g, CYAN, 133, 343, 200, 2, 255);
        txt(F_S, "BRIGHTNESS", CX, 301, GREY);
        snprintf(s, sizeof s, "%d%%", (int)lroundf(E.bright_shown * 100));
        txt(F_M, s, CX, 325, CYAN);
    }
    float ox = g->ox, oy = g->oy;
    g_origin(g, E.mx, E.my);
    g_rect(g, BTN, 0, 0, 66, 30, 255);
    txt(F_S, "MENU", 33, 15, WHITE);
    g_origin(g, ox, oy);
}

// ---- drawing: HSI ----------------------------------------------------------
static void quad(float s, float c, float r0, float r1, float t0, float t1) {
    float x = -c, y = s;
    g_poly(g, CYAN, (float[]){ HX + s * r0 + x * t0, HY + c * r0 + y * t0, HX + s * r1 + x * t0, HY + c * r1 + y * t0,
                               HX + s * r1 + x * t1, HY + c * r1 + y * t1, HX + s * r0 + x * t1, HY + c * r0 + y * t1 }, 4);
}

static void cdi(double trk, double scale, bool ok) {
    const nav_t *n = &E.nav;
    if (!ok || !n->ok) { flag("NAV", AMBER, 292); return; }
    float a = (float)((efis_shown_bearing(n->dtk) - trk) / R2D), s = sinf(a), c = -cosf(a), x = -c, y = s;
    for (int i = -2; i < 3; i++) if (i) g_ring(g, WHITE, HX + x * i * DOT, HY + y * i * DOT, 4, 2);
    g_line(g, MAGENTA, HX + s * 74, HY + c * 74, HX + s * 90, HY + c * 90, 5);
    g_poly(g, MAGENTA, (float[]){ HX + s * 108, HY + c * 108, HX + s * 89 + x * 9, HY + c * 89 + y * 9,
                                  HX + s * 89 - x * 9, HY + c * 89 - y * 9 }, 3);
    g_line(g, MAGENTA, HX - s * 74, HY - c * 74, HX - s * 106, HY - c * 106, 5);
    // the needle shows where the course lies: fly toward it
    float o = -(float)clampd(n->xtk / scale, -1.15, 1.15) * 2 * DOT, px = HX + x * o, py = HY + y * o;
    g_line(g, fabs(n->xtk) <= scale ? MAGENTA : AMBER, px - s * 68, py - c * 68, px + s * 68, py + c * 68, 5);
    float q = n->to ? 1 : -1, bx = HX + s * q * 34 + x * 40, by = HY + c * q * 34 + y * 40;
    g_poly(g, WHITE, (float[]){ bx + s * q * 11, by + c * q * 11, bx - s * q * 6 + x * 10, by - c * q * 6 + y * 10,
                                bx - s * q * 6 - x * 10, by - c * q * 6 - y * 10 }, 3);
}

static void button(float x, float y, float w, float h, const char *t, uint32_t c) {
    g_rect(g, BTN, x, y, w, h, 255);
    txt(F_M, t, x + w / 2, y + h / 2, c);
}

static void draw_hsi(bool gps_ok) {
    const nav_t *n = &E.nav;
    double trk = efis_shown_bearing(E.trk), scale = n->dist > 30 ? CDI_FAR : CDI_NEAR;
    bool ok = gps_ok && E.trk_ok, nok = gps_ok && n->ok;
    char s[32];
    g_ring(g, 0x101418, HX, HY, RR / 2, RR);
    g_ring(g, GREY, HX, HY, RR, 2);
    uint32_t col = ok ? WHITE : GREY;
    for (int i = 0; i < 72; i++) {
        float a = (float)((i * 5 - trk) / R2D), sn = sinf(a), c = -cosf(a), l = i & 1 ? 9 : 18;
        g_line(g, col, HX + sn * (RR - l), HY + c * (RR - l), HX + sn * (RR - 1), HY + c * (RR - 1), i & 1 ? 1.6f : 2.6f);
        if (i % 6 == 0) {
            snprintf(s, sizeof s, "%d", i / 2);
            const char *t = i == 0 ? "N" : i == 18 ? "E" : i == 36 ? "S" : i == 54 ? "W" : s;
            g_text(g, F_L, t, HX + sn * (RR - 37), HY + c * (RR - 37), i % 18 == 0 && ok ? YELLOW : col, 1, sn, -c);
        }
    }
    if (E.set.cdi && n->has_dest) cdi(trk, scale, ok);
    for (int k = 0; k < 2; k++) {
        uint32_t c = k ? YELLOW : BLACK;
        float w = k ? 5 : 9;
        g_line(g, c, HX, HY - 19, HX, HY + 19, w);
        g_line(g, c, HX - 21, HY + 1, HX + 21, HY + 1, w);
        g_line(g, c, HX - 9, HY + 17, HX + 9, HY + 17, w);
    }
    if (E.set.bug >= 0) {
        float a = (float)((E.set.bug - trk) / R2D), sn = sinf(a), c = -cosf(a);
        quad(sn, c, RR + 1, RR + 14, 4, 15);
        quad(sn, c, RR + 1, RR + 14, -4, -15);
        quad(sn, c, RR + 8, RR + 14, -15, 15);
    }
    g_poly(g, BLACK, (float[]){ HX - 12, HY - RR - 20, HX + 12, HY - RR - 20, HX, HY - RR + 6 }, 3);
    g_poly(g, ok ? WHITE : AMBER, (float[]){ HX - 9, HY - RR - 18, HX + 9, HY - RR - 18, HX, HY - RR + 1 }, 3);

    snprintf(s, sizeof s, "TRK %s", E.set.true_north ? "T" : "M");
    txt(F_S, s, HX, 23, GREY);
    deg3(s, trk);
    txt(F_M, ok ? s : "---", HX, 45, ok ? WHITE : AMBER);
    snprintf(s, sizeof s, "GS %s", UNIT[E.set.unit % 3]);
    txt(F_S, s, 45, 385, GREY);
    snprintf(s, sizeof s, "%d", E.gs_shown);
    txt(F_M, gps_ok ? s : "---", 45, 408, gps_ok ? WHITE : AMBER);
    txt(F_S, "HDG", 409, 349, CYAN);
    deg3(s, E.set.bug);
    txt(F_M, E.set.bug < 0 ? "---" : s, 409, 371, CYAN);
    button(356, 388, 48, 36, "-", CYAN);
    button(412, 388, 48, 36, "+", CYAN);

    // top corners: CDI switch, waypoint
    uint32_t c = nok ? WHITE : AMBER;
    if (n->has_dest) button(6, 40, 62, 30, "CDI", E.set.cdi ? MAGENTA : GREY);
    float bw = n->has_dest ? fmaxf(76, g_width(F_M, n->dest.ident) + 12) : 88;     // right-aligned, grows for five letters
    button(460 - bw, 40, bw, 30, n->has_dest ? n->dest.ident : "D> TO", MAGENTA);
    if (n->has_dest) {
        snprintf(s, sizeof s, n->dist < 99.95 ? "DIS %.1f" : "DIS %.0f", n->dist);
        txt(F_S, nok ? s : "DIS ---", 422, 86, c);
        if (n->dest.khz) {              // VOR: its frequency, for tuning the radio
            snprintf(s, sizeof s, "%.2f", n->dest.khz / 1000.0);
            txt(F_S, s, 422, 106, GREY);
        }
        txt(F_S, "BRG", 32, 214, GREY);
        deg3(s, efis_shown_bearing(n->brg));
        txt(F_S, nok ? s : "---", 32, 236, c);
        if (E.set.cdi) {
            if (nok) txt(F_S, n->to ? "TO" : "FROM", 32, 264, MAGENTA);
            double x = fabs(n->xtk);
            txt(F_S, "XTK", 433, 214, GREY);
            snprintf(s, sizeof s, x < 9.995 ? "%.2f%c" : "%.0f%c", x, n->xtk < 0 ? 'L' : 'R');
            txt(F_S, nok ? s : "---", 433, 236, c);
            snprintf(s, sizeof s, "FS %.1f", scale);
            txt(F_S, s, 433, 264, GREY);
        }
    }
    if (!gps_ok) flag("NO GPS", AMBER, 200);
    else if (!E.trk_ok) flag("NO TRACK - STOPPED", AMBER, 200);
}

// ---- the map page -----------------------------------------------------------
static bool full_map(void) { return E.set.map && E.set.map_full && !E.diag; }
static float bar_y(void) { return E.h - E.bot * 0.7f - 46 * E.s; }       // data strip along the bottom
static float row_y(void) { return full_map() ? E.top + 8 * E.s : E.split + 8 * E.s; }
static void follow_off(void) { E.events |= EV_TICK; }

typedef struct { int id; float x, y, w; const char *t; uint32_t c; } mbtn_t;
static int map_buttons(mbtn_t *b) {         // x in units, y in pixels; all 34 units high
    const nav_t *n = &E.nav;
    float up = row_y(), lo = bar_y() - 42 * E.s, wp = n->has_dest ? fmaxf(76, g_width(F_M, n->dest.ident) + 12) : 88;
    int k = 0;
    b[k++] = (mbtn_t){ B_CHART, 6, up, 74, E.set.chart == CH_IFR ? "IFR" : "SECT", CYAN };
    b[k++] = (mbtn_t){ B_UP, 86, up, 92, E.set.map_up ? "TRK UP" : "N UP", CYAN };
    b[k++] = (mbtn_t){ B_WPT, 460 - wp, up, wp, n->has_dest ? n->dest.ident : "D> TO", MAGENTA };
    b[k++] = (mbtn_t){ B_FULL, 6, lo, 74, E.set.map_full ? "SPLIT" : "FULL", CYAN };
    if (E.panned) b[k++] = (mbtn_t){ B_CTR, 86, lo, 92, "CENTER", YELLOW };
    b[k++] = (mbtn_t){ B_OUT, 356, lo, 48, "-", CYAN };
    b[k++] = (mbtn_t){ B_IN, 412, lo, 48, "+", CYAN };
    return k;
}
static int map_button(float px, float py) {
    mbtn_t b[8];
    for (int i = 0, n = map_buttons(b); i < n; i++) {
        float x = (px - E.ox) / E.s - b[i].x, y = (py - b[i].y) / E.s;
        if (x > -3 && x < b[i].w + 3 && y > -7 && y < 41) return b[i].id;
    }
    return B_NONE;
}
static void set_zoom(double z) {
    E.set.zoom = clampd(z, 8.4, 14.5);
    E.events |= EV_SAVE;
}
static void press(int b) {
    E.events |= EV_TICK;
    if (b == B_WPT) { E.events |= EV_DIRECT; return; }
    if (b == B_CHART) E.set.chart = E.set.chart == CH_SEC ? CH_IFR : CH_SEC;
    if (b == B_UP) E.set.map_up = !E.set.map_up;
    if (b == B_FULL) E.set.map_full = !E.set.map_full;
    if (b == B_CTR) E.panned = false;
    if (b == B_IN) set_zoom(E.set.zoom + 0.5);
    if (b == B_OUT) set_zoom(E.set.zoom - 0.5);
    E.events |= EV_SAVE;
}
void efis_set_page(bool map) {
    E.set.map = map;
    E.diag = false;
    E.panned = false;
    E.events |= EV_SAVE;
}
void efis_pinch(float r, float px, float py) {
    if (!E.set.map || E.diag || !(r > 0.2f && r < 5) || (py < E.split && !E.set.map_full)) return;
    double z = E.set.zoom;
    set_zoom(z + log2(r));
    if (E.panned) {             // keep the chart under the fingers still
        double dx = px - E.view.sx, dy = py - E.view.sy, s = sin(E.view.rot), c = cos(E.view.rot);
        double k = (1 - exp2(z - E.set.zoom)) / E.view.scale;
        E.mapx += (dx * c - dy * s) * k;
        E.mapy = clampd(E.mapy + (dx * s + dy * c) * k, 0.05, 0.95);
        E.view.cx = E.mapx;
        E.view.cy = E.mapy;
        E.view.scale *= exp2(E.set.zoom - z);
    }
}

static void map_xy(double lat, double lon, double *x, double *y) {      // to screen pixels
    const mapview_t *m = &E.view;
    double u, v;
    map_project(lat, lon, &u, &v);
    u = remainder(u - m->cx, 1) * m->scale;
    v = (v - m->cy) * m->scale;
    *x = m->sx + u * cos(m->rot) + v * sin(m->rot);
    *y = m->sy - u * sin(m->rot) + v * cos(m->rot);
}
// a line given in pixels, cut to the screen first so far-off ends stay exact
static void map_line(uint32_t c, double x0, double y0, double x1, double y1, float w) {
    double a = 0, b = 1, d[2] = { x1 - x0, y1 - y0 }, p[2] = { x0, y0 }, hi[2] = { E.w + 60, E.h + 60 };
    for (int i = 0; i < 2; i++) {
        if (fabs(d[i]) < 1e-9) { if (p[i] < -60 || p[i] > hi[i]) return; continue; }
        double q = (-60 - p[i]) / d[i], r = (hi[i] - p[i]) / d[i];
        a = fmax(a, fmin(q, r));
        b = fmin(b, fmax(q, r));
    }
    if (a >= b) return;
    g_line(g, c, (float)((x0 + a * d[0] - g->ox) / g->s), (float)((y0 + a * d[1] - g->oy) / g->s),
           (float)((x0 + b * d[0] - g->ox) / g->s), (float)((y0 + b * d[1] - g->oy) / g->s), w);
}
static void plate(int f, const char *s, float x, float y, uint32_t c, int align) {  // text on a dark patch
    float n = g_width(f, s) + 10;
    g_rect(g, BLACK, align == 1 ? x - n / 2 : x, y - 11, n, 22, 190);
    g_text(g, f, s, align == 1 ? x : x + 5, y, c, align, 0, 1);
}

static void draw_map(double t, bool gps_ok) {
    const nav_t *n = &E.nav;
    int y0 = full_map() ? 0 : (int)E.split;
    float bar = bar_y();
    char s[32];
    mapview_t *m = &E.view;
    m->chart = E.set.chart;
    m->rot = E.set.map_up && E.trk_ok ? E.trk / R2D : E.set.map_up ? m->rot : 0;
    m->scale = 256 * exp2(E.set.zoom) * E.s / 2.53;
    m->sx = E.w / 2.0;
    m->sy = (y0 + bar) / 2;
    if (E.panned) { m->cx = E.mapx; m->cy = E.mapy; }
    else {
        if (E.have_pos) map_project(E.lat, E.lon, &m->cx, &m->cy);
        else if (n->has_dest) map_project(n->dest.lat, n->dest.lon, &m->cx, &m->cy);
        else map_project(39.5, -98.3, &m->cx, &m->cy);
        if (E.set.map_up && E.have_pos) m->sy = y0 + (bar - y0) * 0.68;         // more chart ahead
    }
    E.note = map_draw(E.px, E.w, E.h, y0, m, t);

    g_origin(g, E.ox, 0);
    g->cy0 = y0;
    // Direct-To: the course from where it was started, drawn as a great circle
    if (n->has_dest) {
        double x, y, la, lo, qx = 0, qy = 0, nm;
        map_xy(n->dest.lat, n->dest.lon, &x, &y);
        if (n->has_org) {
            nav_vector(n->olat, n->olon, n->dest.lat, n->dest.lon, &nm, NULL);
            int k = (int)clampd(nm / 5, 1, 400);
            for (int pass = 0; pass < 2; pass++)
                for (int i = 0; i <= k; i++) {
                    nav_between(n->olat, n->olon, n->dest.lat, n->dest.lon, (double)i / k, &la, &lo);
                    double u, v;
                    map_xy(la, lo, &u, &v);
                    if (i && hypot(u - qx, v - qy) < m->scale / 2)
                        map_line(pass ? MAGENTA : WHITE, qx, qy, u, v, pass ? 5 : 9);
                    qx = u;
                    qy = v;
                }
        }
        if (fabs(x) < 9000 && fabs(y) < 9000) {
            float dx = (float)(x - E.ox) / E.s, dy = (float)y / E.s;
            g_ring(g, WHITE, dx, dy, 12, 8);
            g_ring(g, MAGENTA, dx, dy, 12, 5);
            plate(F_S, n->dest.ident, dx, dy - 28, MAGENTA, 1);
        }
    }
    if (E.have_pos) {
        double x, y;
        map_xy(E.lat, E.lon, &x, &y);
        if (fabs(x) < 9000 && fabs(y) < 9000) {
            float ax = (float)(x - E.ox) / E.s, ay = (float)y / E.s;
            float a = (float)(E.trk / R2D - m->rot), fx = sinf(a), fy = -cosf(a), rx = -fy, ry = fx;
            for (int k = 0; k < 2; k++) {           // black outline, then the aircraft
                uint32_t c = k ? gps_ok ? YELLOW : AMBER : BLACK;
                float w = k ? 6 : 11, o = k ? 0 : 2.5f;
                if (!E.trk_ok) { g_ring(g, c, ax, ay, 9, w); continue; }
#define PT(f, r) ax + fx * (f) + rx * (r), ay + fy * (f) + ry * (r)
                g_line(g, c, PT(22 + o, 0), PT(-20 - o, 0), w);
                g_line(g, c, PT(4, -25 - o), PT(4, 25 + o), w);
                g_line(g, c, PT(-17, -10 - o), PT(-17, 10 + o), w);
#undef PT
            }
        }
    }

    // data strip
    float by = bar / E.s;
    g_rect(g, BLACK, -400, by, 1300, 400, 242);
    bool nok = gps_ok && n->ok;
    static const char *const lab[5] = { "GS", "TRK", "BRG", "DIS", "ETE" };
    for (int i = 0; i < 5; i++) {
        float x = 46.6f + 93.2f * i;
        bool ok = i < 2 ? gps_ok : nok;
        strcpy(s, "---");
        if (i == 0) {
            double v = E.gs * UK[E.set.unit % 3];
            if (E.set.map_full && fabs(v - E.gs_shown) > 0.65) E.gs_shown = (int)(v + 0.5);
            if (ok) snprintf(s, sizeof s, "%d", E.gs_shown);
        } else if (i == 1) { ok = ok && E.trk_ok; if (ok) deg3(s, efis_shown_bearing(E.trk)); }
        else if (i == 2) { if (ok) deg3(s, efis_shown_bearing(n->brg)); }
        else if (i == 3) { if (ok) snprintf(s, sizeof s, n->dist < 99.95 ? "%.1f" : "%.0f", n->dist); }
        else {
            ok = ok && E.gs > 5;
            int min = ok ? (int)fmin(5999, n->dist * 1852 / E.gs / 60 + 0.5) : 0;
            if (ok) snprintf(s, sizeof s, "%d:%02d", min / 60, min % 60);
        }
        char l[12];
        snprintf(l, sizeof l, i == 0 ? "%s %s" : i < 3 ? "%s %s" : "%s", lab[i], i == 0 ? UNIT[E.set.unit % 3] : E.set.true_north ? "T" : "M");
        txt(F_S, l, x, by + 11, GREY);
        txt(F_M, s, x, by + 32, ok ? i < 2 ? WHITE : MAGENTA : (i > 1 && !n->has_dest) ? GREY : AMBER);
    }

    mbtn_t b[8];
    for (int i = 0, k = map_buttons(b); i < k; i++) button(b[i].x, b[i].y / E.s, b[i].w, 34, b[i].t, b[i].c);
    if (full_map()) {
        g_rect(g, BTN, (E.mx - E.ox) / E.s, E.my / E.s, 66, 30, 255);
        txt(F_S, "MENU", (E.mx - E.ox) / E.s + 33, E.my / E.s + 15, WHITE);
    }

    // scale bar: a round number of miles, 70 to 175 units long
    double la, lo;
    map_unproject(m->cx, m->cy, &la, &lo);
    double per = m->scale / (21600 * cos(la / R2D)) / E.s, mile = 1;     // units per NM
    static const double step[] = { 0.5, 1, 2, 5, 10, 20, 50, 100, 200 };
    for (int i = 0; i < 9; i++) { mile = step[i]; if (mile * per >= 70) break; }
    float len = (float)(mile * per), ly = by - 12, lx = 268 - len / 2;
    g_rect(g, BLACK, lx - 6, ly - 25, len + 12, 34, 190);
    g_line(g, WHITE, lx, ly, lx + len, ly, 3);
    g_line(g, WHITE, lx + 1, ly - 6, lx + 1, ly + 5, 2);
    g_line(g, WHITE, lx + len - 1, ly - 6, lx + len - 1, ly + 5, 2);
    snprintf(s, sizeof s, "%g NM", mile);
    txt(F_S, s, 268, ly - 14, WHITE);

    // edition, then anything wrong
    float ny = row_y() / E.s + 50;
    if (full_map() && E.my > row_y()) ny = E.my / E.s + 47;     // home-button phones: MENU is in between
    snprintf(s, sizeof s, "FAA %s", E.note & MAP_OLD ? "superseded" : E.date[E.set.chart][0] ? E.date[E.set.chart] : "date unknown");
    plate(F_S, s, 6, ny, E.note & MAP_OLD ? AMBER : WHITE, 0);
    ny += 34;
    const char *bad = E.note & MAP_OFFLINE ? "CHART NOT STORED - NO INTERNET" : E.note & MAP_NONE ? "NO CHART HERE"
                    : E.note & MAP_OLD ? "OLD CHART EDITION" : E.note & MAP_LOADING ? "LOADING CHART" : NULL;
    if (!gps_ok) { flag("NO GPS", AMBER, ny); ny += 36; }
    if (bad) flag(bad, E.note & (MAP_OFFLINE | MAP_NONE | MAP_OLD) ? AMBER : WHITE, ny);
}

// Phone battery, top right: level with MENU, on the other side of the camera cut-out.
static void draw_battery(void) {
    if (!(E.batt >= 0)) return;
    char s[8];
    snprintf(s, sizeof s, "%d%%", (int)lroundf(E.batt * 100));
    bool ear = E.mx > E.ox + 10 * E.s || E.my < E.ay;
    float tw = g_width(F_S, s), w = tw + 56;
    g_noclip(g);
    // phones without that space: under the HDG label, or under the buttons of the full map
    g_origin(g, ear ? E.w - 20 * E.s - w * E.s : E.ox + (460 - w) * E.s, ear ? E.my + 2 * E.s : E.ay + 58 * E.s);
    g_rect(g, BLACK, 0, 0, w, 26, full_map() ? 215 : 150);
    g_text(g, F_S, s, 7, 13, WHITE, 0, 0, 1);
    float x = tw + 13, y = 5;
    const float bw = 32, bh = 16;
    bool low = E.batt <= 0.2f && !E.charging;
    g_rect(g, GREY, x + 1.5f, y, bw - 3, bh, 255);              // shell with clipped corners
    g_rect(g, GREY, x, y + 1.5f, bw, bh - 3, 255);
    g_rect(g, GREY, x + bw + 1, y + 5, 2.5f, bh - 10, 255);     // terminal
    g_rect(g, BLACK, x + 1.6f, y + 1.6f, bw - 3.2f, bh - 3.2f, 255);
    g_rect(g, low ? RED : GREEN, x + 3, y + 3, fmaxf(1.2f, (bw - 6) * E.batt), bh - 6, 255);
    if (E.charging) {
        float cx = x + bw / 2, cy = y + bh / 2;
        for (int k = 0; k < 2; k++) {                           // dark edge, then the bolt
            float e = k ? 0 : 1.6f;
            uint32_t c = k ? YELLOW : BLACK;
            g_poly(g, c, (float[]){ cx + 4 + e, cy - 11 - e, cx + 1 + e, cy + 1.5f + e, cx - 7 - 2 * e, cy + 1.5f + e }, 3);
            g_poly(g, c, (float[]){ cx - 4 - e, cy + 11 + e, cx - 1 - e, cy - 1.5f - e, cx + 7 + 2 * e, cy - 1.5f - e }, 3);
        }
    }
}

static void draw_diag(double t, bool gps_ok) {
    const ahrs_t *a = &E.ah;
    char s[64];
    float y = 60;
    txt(F_M, "DIAGNOSTICS", CX, 34, CYAN);
#define ROW(...) do { snprintf(s, sizeof s, __VA_ARGS__); txt(F_S, s, CX, y, WHITE); y += 28; } while (0)
    ROW("roll %.1f  pitch %.1f  +-%.1f", a->roll * R2D, a->pitch * R2D, ahrs_tilt_sigma(a) * R2D);
    ROW("mode %s  xchk %.1f", a->mode == AH_ALIGN ? "ALIGN" : a->mode == AH_AIDED ? "GPS AIDED" : "BACKUP", a->cross * R2D);
    ROW("gyro bias %.2f %.2f %.2f d/s", a->bg[0] * R2D, a->bg[1] * R2D, a->bg[2] * R2D);
    ROW("vibration %.2f m/s2 rms", a->vib);
    ROW("wind %.0f %s  est hdg %.0f", hypot(a->wind[0], a->wind[1]) * UK[E.set.unit % 3], UNIT[E.set.unit % 3], efis_shown_bearing(a->yaw * R2D));
    ROW("GPS %s  age %.1f s  speed +-%.1f m/s", gps_ok ? "OK" : "NO", fmin(99, t - E.t_fix), E.sacc);
    if (E.have_pos) ROW("%.5f  %.5f  var %+.1f", E.lat, E.lon, E.var); else ROW("no position");
    ROW("pressure sensor %s", E.have_baro ? "ok" : "none");
    double hd;
    bool hok = efis_heading(t, &hd);
    static const char *const ACC[4] = { "uncal", "low", "medium", "high" };
    if (hok) ROW("compass %.0f  offset %+.0f  %.0f uT  %s", hd, E.set.hdg_offset, E.field, ACC[E.mag_acc < -1 || E.mag_acc > 2 ? 0 : E.mag_acc + 1]);
    else ROW("compass not usable  %.0f uT  %s", E.field, ACC[E.mag_acc < -1 || E.mag_acc > 2 ? 0 : E.mag_acc + 1]);
    ROW("%d airports  %d VORs  %d waypoints", db_count(), db_vor_count(), db_fix_count());
    ROW("%.0f frames/s   FAA data %s", E.fps, db_cycle());
    txt(F_S, "tap to close", CX, y + 12, GREY);
}

// ---- layout and frame ------------------------------------------------------
void efis_layout(int w, int h, float top, float bot) {
    // Attitude with its track strip uses -36..400 units, the HSI 14..430.
    float avail = h - top - bot, s = w / 466.0f;
    if (s * 852 > avail) s = avail / 852;
    float slack = avail - s * 852;
    E.w = w;
    E.h = h;
    E.top = top;
    E.bot = bot;
    E.s = s;
    E.ox = (w - 466 * s) / 2;
    E.ay = top + 36 * s + slack * 0.25f;
    // MENU goes in the corner beside the camera cut-out, clear of the rounded glass.
    // Phones with a home button have no such space: there it sits under the strip.
    bool ear = top > 50 * s;
    E.mx = ear ? 20 * s : E.ox + 6 * s;
    E.my = ear ? fmaxf(8 * s, top - 46 * s) : E.ay + 24 * s;
    E.split = E.ay + 400 * s + slack * 0.2f;
    E.hy = h - bot - 430 * s - slack * 0.25f;
}

void efis_render(uint32_t *px, double t) {
    static gfx_t G;
    g = &G;
    E.px = px;
    G = (gfx_t){ .px = px, .w = E.w, .h = E.h, .s = E.s };
    if (t > E.t_draw && t - E.t_draw < 1) E.fps += 0.05 * (1 / (t - E.t_draw) - E.fps);
    E.t_draw = t;
    // a held touch acts without waiting for the finger to lift
    if (E.zone && !E.used && E.move < 12 && t - E.t0 > 0.8) {
        if (E.zone == Z_ATT) { E.used = true; E.events |= EV_MENU; }
        if (E.zone == Z_ROSE && E.trk_ok) {
            E.used = true;
            E.set.bug = (int)(efis_shown_bearing(E.trk) + 0.5) % 360;
            E.events |= EV_THUD | EV_SAVE;
        }
    }
    if (E.zone == Z_MINUS || E.zone == Z_PLUS) {        // hold to repeat, in fives
        if (t - E.t0 > 0.5 && t - E.t_ang > 0.15 && E.set.bug >= 0) {
            E.t_ang = t;
            int b = E.set.bug;
            b = E.zone == Z_PLUS ? (b / 5 + 1) * 5 : (b + 4) / 5 * 5 - 5;
            E.set.bug = (b + 360) % 360;
            E.events |= EV_TICK | EV_SAVE;
        }
    }
    bool gps_ok = t - E.t_fix < 3.5;
    if (!full_map()) {
        g_origin(g, E.ox, E.ay);
        draw_attitude(t, gps_ok);
        draw_battery();
    }
    g_noclip(g);
    if (E.set.map && !E.diag) {
        draw_map(t, gps_ok);
        if (full_map()) draw_battery();
        return;
    }
    g->cy0 = (int)E.split;
    for (long i = (long)g->cy0 * E.w, e = (long)E.w * E.h; i < e; i++) px[i] = 0xFF000000u;
    g_origin(g, E.ox, E.hy);
    if (E.diag) draw_diag(t, gps_ok);
    else draw_hsi(gps_ok);
}

// ---- touch -----------------------------------------------------------------
static void step_bug(int b) {
    b = (b % 360 + 360) % 360;
    if (b == E.set.bug) return;
    E.set.bug = b;
    E.events |= EV_TICK | EV_SAVE;
}
static int bug_now(void) { return E.set.bug >= 0 ? E.set.bug : (int)(efis_shown_bearing(E.trk) + 0.5) % 360; }

void efis_touch(int phase, float px, float py, double t) {
    float x = (px - E.ox) / E.s, y = (py - E.hy) / E.s;
    if (phase == TOUCH_DOWN) {
        E.swipe = 0;
        E.panned0 = E.panned;
        E.x0 = px; E.y0 = py; E.move = 0; E.t0 = E.t_ang = t; E.used = false; E.rate = 0; E.accum = 0;
        float d = hypotf(x - HX, y - HY);
        float edge = 30 * E.s;
        bool side = px < edge || px > E.w - edge;
        if (full_map() && py < E.split) {
            float bx = (px - E.mx) / E.s, by = (py - E.my) / E.s;
            if (bx > -30 && bx < 74 && by > -40 && by < 34) { E.zone = Z_MENU; return; }
        }
        if (E.set.map && !E.diag && (py >= E.split || E.set.map_full)) {
            E.btn = map_button(px, py);
            E.zone = E.btn ? Z_MBTN : side || py > bar_y() ? Z_EDGE : Z_MAP;
            return;
        }
        if (py < E.split) {
            float bx = (px - E.mx) / E.s, by = (py - E.my) / E.s;       // generous target
            E.zone = bx > -30 && bx < 82 && by > -40 && by < 42 ? Z_MENU : Z_ATT;
        }
        else if (E.diag) E.zone = Z_NONE, E.diag = false;
        else if (y > 380 && x > 350) E.zone = x < 408 ? Z_MINUS : Z_PLUS;
        else if (y < 96 && x > 350) E.zone = Z_WPT;
        else if (y < 80 && x < 90 && E.nav.has_dest) E.zone = Z_CDI;
        else if (side) E.zone = Z_EDGE;
        else if (d < 95) E.zone = Z_ROSE;
        else if (d < 225) {
            E.zone = Z_RING;
            E.ang = atan2(y - HY, x - HX) * R2D;
            E.bug0 = bug_now();
        } else E.zone = Z_NONE;
        if (E.zone == Z_MINUS || E.zone == Z_PLUS) step_bug(bug_now() + (E.zone == Z_PLUS ? 1 : -1));
        return;
    }
    E.move = fmaxf(E.move, hypotf(px - E.x0, py - E.y0) / E.s);
    if (phase == TOUCH_MOVE) {
        if (!E.swipe && E.move > 14 && (E.zone == Z_ATT || E.zone == Z_EDGE || E.zone == Z_ROSE || E.zone == Z_NONE))
            E.swipe = fabsf(px - E.x0) > 1.3f * fabsf(py - E.y0) ? 1 : 2;
        if (E.zone == Z_MAP && (E.move > 6 || E.accum != 0)) {      // drag the chart
            if (E.accum == 0) { E.accum = 1; E.mapx = E.view.cx; E.mapy = E.view.cy; E.panned = true; follow_off(); }
            double dx = px - E.x0, dy = py - E.y0, s = sin(E.view.rot), c = cos(E.view.rot);
            E.x0 = px;
            E.y0 = py;
            E.mapx -= (dx * c - dy * s) / E.view.scale;
            E.mapy = clampd(E.mapy - (dx * s + dy * c) / E.view.scale, 0.05, 0.95);
            E.mapx -= floor(E.mapx);
        }
        if (E.zone == Z_ATT && E.swipe != 1 && !E.used && (E.move > 14 || E.accum != 0)) {
            float d = (E.y0 - py) / E.s;                // up is brighter
            if (E.accum == 0) d -= d > 0 ? 14 : -14;
            E.accum = 1;
            E.y0 = py;
            E.bright += d / 300;
            E.events |= EV_BRIGHT;
            E.t_pop = t;
        }
        if (E.zone == Z_RING && E.move > 6) {           // the ring is the knob
            double a = atan2(y - HY, x - HX) * R2D, d = remainder(a - E.ang, 360), dt = t - E.t_ang;
            E.ang = a;
            E.t_ang = t;
            E.accum += d;
            if (dt > 0) E.rate += 0.4 * (fabs(d) / dt - E.rate);
            double b = E.bug0 + E.accum;
            step_bug((int)(E.rate > 150 ? floor(b / 5 + 0.5) * 5 : floor(b + 0.5)));
        }
        return;
    }
    if (phase == TOUCH_UP && E.swipe == 1 && fabsf(px - E.x0) > 60 * E.s) {
        efis_set_page(!E.set.map);
        E.events |= EV_THUD;
    }
    if (phase == TOUCH_UP && !E.used && E.move < 12) {
        if (E.zone == Z_MBTN) press(E.btn);
        if (E.zone == Z_MENU) E.events |= EV_MENU | EV_TICK;
        if (E.zone == Z_WPT) E.events |= EV_DIRECT | EV_TICK;
        if (E.zone == Z_CDI || (E.zone == Z_ROSE && E.nav.has_dest)) {
            E.set.cdi = !E.set.cdi;
            E.events |= EV_TICK | EV_SAVE;
        } else if (E.zone == Z_ROSE) {
            E.events |= EV_DIRECT | EV_TICK;
        }
    }
    if (phase == TOUCH_CANCEL && E.zone == Z_MAP && !E.panned0) E.panned = false;     // it became a pinch: keep following
    E.zone = Z_NONE;
}
