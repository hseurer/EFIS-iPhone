// ahrs.c - GPS-aided attitude filter (error-state Kalman filter).
// Same algorithm and tuning as ahrs.py on the ESP32 unit.
//
// Body: x forward, y right wing, z down.  Nav: north, east, down.
// The accelerometer is not used as a level: it is integrated to a velocity and
// compared with GPS velocity.  Real acceleration appears in both and cancels;
// what is left is tilt error or gyro bias, and only that is corrected.
// States: tilt/heading error 3, velocity 3, gyro bias 3, wind north/east 2.
#include "efis.h"
#include <math.h>
#include <string.h>
#define G 9.80665
#define D2R (M_PI / 180.0)
#define N 11
#define GYRO_NOISE (0.10 * D2R)
#define GYRO_SCALE 0.012
#define ACC_NOISE 0.30
#define BIAS_WALK (0.008 * D2R)
#define WIND_WALK 0.12
#define GPS_TIMEOUT 2.6
#define YAW_ALIGN_SPEED 7.0
#define AIR_SPEED 18.0

static double sq(double x) { return x * x; }
static double clampd(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
static double wrap(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

static void quat(double *q, double r, double p, double y) {
    double cr = cos(r / 2), sr = sin(r / 2), cp = cos(p / 2), sp = sin(p / 2), cy = cos(y / 2), sy = sin(y / 2);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

static void dcm(ahrs_t *a) {
    double q0 = a->q[0], q1 = a->q[1], q2 = a->q[2], q3 = a->q[3], *C = a->C;
    C[0] = 1 - 2 * (q2 * q2 + q3 * q3); C[1] = 2 * (q1 * q2 - q0 * q3); C[2] = 2 * (q1 * q3 + q0 * q2);
    C[3] = 2 * (q1 * q2 + q0 * q3); C[4] = 1 - 2 * (q1 * q1 + q3 * q3); C[5] = 2 * (q2 * q3 - q0 * q1);
    C[6] = 2 * (q1 * q3 - q0 * q2); C[7] = 2 * (q2 * q3 + q0 * q1); C[8] = 1 - 2 * (q1 * q1 + q2 * q2);
}

void ahrs_init(ahrs_t *a, const double *bias) {
    memset(a, 0, sizeof *a);
    a->q[0] = a->C[0] = a->C[4] = a->C[8] = 1;
    a->t_gps = a->t_fix = -1e9;
    a->t0 = -1;
    a->g_load = 1;
    if (bias) {
        a->have_bias0 = true;
        memcpy(a->bg, bias, sizeof a->bg);
        memcpy(a->bias0, bias, sizeof a->bias0);
    }
}

double ahrs_tilt_sigma(const ahrs_t *a) { return sqrt(fmax(a->P[0][0], a->P[1][1])); }

static void outputs(ahrs_t *a, double T) {
    const double *C = a->C, *f = a->fwd;
    a->pitch = asin(clampd(-C[6], -1, 1));
    a->roll = atan2(C[7], C[8]);
    a->yaw = atan2(C[3], C[0]);
    a->turn = (f[4] * sin(a->roll) + f[5] * cos(a->roll)) / fmax(0.2, cos(a->pitch));
    a->g_load = -f[2] / G;
    a->slip += T / (0.7 + T) * (atan2(f[1], fmax(1.0, -f[2])) - a->slip);
}

static void clear_cross(ahrs_t *a, int lo, int hi) {
    for (int i = lo; i < hi; i++)
        for (int j = 0; j < N; j++) a->P[i][j] = a->P[j][i] = 0;
}

static void set_velocity(ahrs_t *a, double vn, double ve, double vd) {
    a->v[0] = vn; a->v[1] = ve; a->v[2] = vd;
    a->nhist = 0;
    clear_cross(a, 3, 6);
    for (int i = 3; i < 6; i++) a->P[i][i] = 1;
}

static void set_yaw(ahrs_t *a, double yaw, double vn, double ve, double vd) {
    quat(a->q, a->roll, a->pitch, yaw);
    dcm(a);
    clear_cross(a, 2, 3);
    clear_cross(a, 9, 11);
    a->P[2][2] = sq((a->speed > AIR_SPEED ? 20 : 7) * D2R);
    a->P[9][9] = a->P[10][10] = 64;
    a->wind[0] = a->wind[1] = 0;
    set_velocity(a, vn, ve, vd);
    a->yaw_ok = true;
    outputs(a, 0);
}

static int update(ahrs_t *a, int n, const int *idx, const double *co, double z, double R, double gate) {
    double PH[N] = {0}, S = R;
    for (int k = 0; k < n; k++) {
        z -= co[k] * a->x[idx[k]];
        for (int i = 0; i < N; i++) PH[i] += a->P[idx[k]][i] * co[k];
    }
    for (int k = 0; k < n; k++) S += co[k] * PH[idx[k]];
    if (z * z > gate * S) return 0;
    for (int i = 0; i < N; i++) {
        double K = PH[i] / S;
        a->x[i] += K * z;
        for (int j = i; j < N; j++) a->P[j][i] = a->P[i][j] = a->P[i][j] - K * PH[j];
        if (a->P[i][i] < 1e-10) a->P[i][i] = 1e-10;
    }
    return 1;
}

static void inject(ahrs_t *a) {
    double *x = a->x, *q = a->q, u = x[0] / 2, v = x[1] / 2, w = x[2] / 2;
    double r[4] = { q[0] - u * q[1] - v * q[2] - w * q[3], q[1] + u * q[0] + v * q[3] - w * q[2],
                    q[2] + v * q[0] + w * q[1] - u * q[3], q[3] + w * q[0] + u * q[2] - v * q[1] };
    double m = 1 / sqrt(sq(r[0]) + sq(r[1]) + sq(r[2]) + sq(r[3]));
    for (int i = 0; i < 4; i++) q[i] = r[i] * m;
    dcm(a);
    for (int i = 0; i < 3; i++) {
        a->v[i] += x[3 + i];
        for (int k = 0; k < a->nhist; k++) a->hist[k][i + 1] += x[3 + i];
        a->bg[i] = clampd(a->bg[i] + x[6 + i], -15 * D2R, 15 * D2R);
    }
    a->wind[0] += x[9];
    a->wind[1] += x[10];
    memset(x, 0, sizeof a->x);
}

static void align(ahrs_t *a, const double (*s)[6], int n, double t) {
    if (a->t0 < 0) a->t0 = t;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 6; j++) { a->acc[j] += s[i][j]; a->sq[j] += sq(s[i][j]); }
    a->nacc += n;
    if (t - a->t0 < 2.0) return;
    double m[6], sd = 0, big = 0;
    for (int j = 0; j < 6; j++) m[j] = a->acc[j] / a->nacc;
    for (int j = 3; j < 6; j++) {
        sd = fmax(sd, sqrt(fmax(0, a->sq[j] / a->nacc - sq(m[j]))));
        big = fmax(big, fabs(m[j]));
    }
    bool still = sd < 0.25 * D2R && big < 12 * D2R && a->speed < 2;
    double sb = (a->have_bias0 ? 1.0 : 4.0) * D2R;
    if (still) {
        memcpy(a->bg, m + 3, sizeof a->bg);
        a->bias_known = true;
        sb = 0.05 * D2R;
    } else if (a->have_bias0) {         // restarted in flight: allow for the turn being flown
        m[0] -= a->vdot;
        m[1] -= (m[5] - a->bg[2]) * a->speed;
        m[2] += (m[4] - a->bg[1]) * a->speed;
    }
    quat(a->q, atan2(-m[1], -m[2]), atan2(m[0], sqrt(sq(m[1]) + sq(m[2]))), 0);
    dcm(a);
    double st = (still ? 1 : 12) * D2R, d[N] = { st, st, 0.5, 5, 5, 5, sb, sb, sb, 8, 8 };
    memset(a->P, 0, sizeof a->P);
    for (int i = 0; i < N; i++) a->P[i][i] = d[i] * d[i];
    for (int i = 0; i < 3; i++) { a->fwd[i] = m[i]; a->fwd[i + 3] = 0; }
    a->mode = AH_BACKUP;
    a->t_grav = a->t_slip = t;
    outputs(a, 0.02);
}

static void strapdown(ahrs_t *a, const double (*s)[6], int n, double dt, double *dv) {
    dv[0] = dv[1] = dv[2] = 0;
    for (int i = 0; i < n; i++) {
        dcm(a);
        const double *C = a->C, *f = s[i];
        for (int r = 0; r < 3; r++) dv[r] += (C[3 * r] * f[0] + C[3 * r + 1] * f[1] + C[3 * r + 2] * f[2]) * dt;
        double h[3], m = 0, *q = a->q;
        for (int k = 0; k < 3; k++) { h[k] = (f[k + 3] - a->bg[k]) * dt / 2; m += h[k] * h[k]; }
        double w = 1 - m / 2, k = 1 - m / 6, x = h[0] * k, y = h[1] * k, z = h[2] * k;
        double r[4] = { q[0] * w - q[1] * x - q[2] * y - q[3] * z, q[1] * w + q[0] * x + q[2] * z - q[3] * y,
                        q[2] * w + q[0] * y + q[3] * x - q[1] * z, q[3] * w + q[0] * z + q[1] * y - q[2] * x };
        m = 1 / sqrt(sq(r[0]) + sq(r[1]) + sq(r[2]) + sq(r[3]));
        for (int j = 0; j < 4; j++) q[j] = r[j] * m;
    }
    dcm(a);
    a->v[0] += dv[0];
    a->v[1] += dv[1];
    a->v[2] += dv[2] + n * dt * G;
}

static void predict(ahrs_t *a, const double *dv, double T, const double *m) {
    double F[N][N] = {{0}}, A[N][N];
    for (int i = 0; i < N; i++) F[i][i] = 1;
    F[3][1] = dv[2]; F[3][2] = -dv[1];
    F[4][2] = dv[0]; F[4][0] = -dv[2];
    F[5][0] = dv[1]; F[5][1] = -dv[0];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) F[i][6 + j] = -a->C[3 * i + j] * T;
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            double s = 0;
            for (int k = 0; k < N; k++) if (F[i][k] != 0) s += F[i][k] * a->P[k][j];
            A[i][j] = s;
        }
    for (int i = 0; i < N; i++)
        for (int j = i; j < N; j++) {
            double s = 0;
            for (int k = 0; k < N; k++) if (F[j][k] != 0) s += A[i][k] * F[j][k];
            a->P[i][j] = a->P[j][i] = s;
        }
    double g = GYRO_NOISE * (1 + 0.3 * a->vib) + GYRO_SCALE * (fabs(m[3]) + fabs(m[4]) + fabs(m[5]));
    double c = ACC_NOISE * (1 + 0.2 * a->vib);
    for (int i = 0; i < 3; i++) {
        a->P[i][i] += g * g * T;
        a->P[3 + i][3 + i] += c * c * T;
        a->P[6 + i][6 + i] += BIAS_WALK * BIAS_WALK * T;
    }
    if (a->P[9][9] < 100)
        for (int i = 9; i < 11; i++) a->P[i][i] += WIND_WALK * WIND_WALK * T;
}

static void gravity(ahrs_t *a, double dt) {
    // Backup level reference: accelerometer minus the acceleration that a
    // co-ordinated aircraft at this speed must have.
    const double *f = a->fwd, *C = a->C;
    bool fresh = a->t - a->t_fix < GPS_TIMEOUT;
    double V = a->speed, b[3] = { f[0] - (fresh ? a->vdot : 0), f[1] - f[5] * V, f[2] + f[4] * V };
    double n = sqrt(sq(b[0]) + sq(b[1]) + sq(b[2]));
    if (n < 3) return;
    double g[3];
    for (int r = 0; r < 3; r++) g[r] = -(C[3 * r] * b[0] + C[3 * r + 1] * b[1] + C[3 * r + 2] * b[2]) / n;
    double k = dt / (12 + dt);
    a->gx += k * (g[0] - a->gx);
    a->gy += k * (g[1] - a->gy);
    a->cross = hypot(a->gx, a->gy);
    if (a->mode != AH_BACKUP) return;
    double s = 0.06 + 3 * fabs(n / G - 1) + 0.25 * (fabs(f[3]) + fabs(f[4]) + fabs(f[5]));
    if (!fresh && a->still < 1) s += 0.10;
    update(a, 2, (int[]){1, 2}, (double[]){g[2], -g[1]}, -g[0], s * s, 25);
    update(a, 2, (int[]){0, 2}, (double[]){-g[2], g[0]}, -g[1], s * s, 25);
    inject(a);
}

static void no_sideslip(ahrs_t *a) {
    // Nose into the airflow in the air, along the wheels on the ground.
    bool air = a->speed > AIR_SPEED;
    if (!air && a->speed < 5) return;
    double u[3] = { a->v[0], a->v[1], a->v[2] }, c0 = a->C[1], c1 = a->C[4], c2 = a->C[7];
    if (air) { u[0] -= a->wind[0]; u[1] -= a->wind[1]; }
    double h[8] = { c1 * u[2] - c2 * u[1], c2 * u[0] - c0 * u[2], c0 * u[1] - c1 * u[0], c0, c1, c2, -c0, -c1 };
    double s = fmax(a->speed, 10) * 0.09;
    update(a, air ? 8 : 6, (int[]){0, 1, 2, 3, 4, 5, 9, 10}, h, -(c0 * u[0] + c1 * u[1] + c2 * u[2]), s * s, 16);
    inject(a);
}

static void still_bias(ahrs_t *a, const double *m, double T) {
    bool fresh = a->t - a->t_fix < GPS_TIMEOUT;
    bool parked = (fresh && a->speed < 0.8) || (!fresh && !a->moved);
    double e = 0;
    for (int i = 0; i < 3; i++) e = fmax(e, fabs(m[3 + i] - a->bg[i]));
    if (!parked || e > 0.6 * D2R) { a->still = 0; return; }
    a->still += T;
    if (a->still > 3 && a->t - a->t_still > 0.5) {
        a->t_still = a->t;
        for (int i = 0; i < 3; i++)
            update(a, 1, (int[]){6 + i}, (double[]){1}, m[3 + i] - a->bg[i], sq(0.12 * D2R), 25);
        inject(a);
        a->bias_known = true;
    }
}

void ahrs_step(ahrs_t *a, const double (*s)[6], int n, double dt, double t) {
    if (n <= 0) return;
    double m[6] = {0}, r = 0, dv[3], T = n * dt;
    a->t = t;
    for (int i = 0; i < n; i++) for (int j = 0; j < 6; j++) m[j] += s[i][j] / n;
    for (int i = 0; i < n; i++) r += sq(s[i][2] - m[2]) / n;
    a->vib += 0.03 * (sqrt(r) - a->vib);
    if (a->mode == AH_ALIGN) { align(a, s, n, t); return; }
    strapdown(a, s, n, dt, dv);
    predict(a, dv, T, m);
    double k = T / (0.35 + T);
    for (int i = 0; i < 3; i++) {
        a->fwd[i] += k * (m[i] - a->fwd[i]);
        a->fwd[i + 3] += k * (m[i + 3] - a->bg[i] - a->fwd[i + 3]);
    }
    if (a->nhist == AH_HIST) memmove(a->hist[0], a->hist[1], sizeof a->hist[0] * (size_t)(--a->nhist));
    double *h = a->hist[a->nhist++];
    h[0] = t;
    memcpy(h + 1, a->v, sizeof a->v);
    if (t - a->t_gps < GPS_TIMEOUT && a->yaw_ok) {
        a->mode = AH_AIDED;
    } else {
        if (a->mode == AH_AIDED) {
            clear_cross(a, 3, 6);
            for (int i = 3; i < 6; i++) a->P[i][i] = 25;
        }
        a->mode = AH_BACKUP;
    }
    if (t - a->t_grav >= 0.2) { gravity(a, t - a->t_grav); a->t_grav = t; }
    if (a->mode == AH_AIDED && t - a->t_slip >= 0.5) { a->t_slip = t; no_sideslip(a); }
    still_bias(a, m, T);
    outputs(a, T);
}

static void vel_at(const ahrs_t *a, double t, double *o) {
    int n = a->nhist;
    if (!n) { memcpy(o, a->v, sizeof a->v); return; }
    if (t >= a->hist[n - 1][0]) { memcpy(o, a->hist[n - 1] + 1, sizeof a->v); return; }
    for (int i = n - 1; i > 0; i--) {
        const double *p = a->hist[i - 1], *q = a->hist[i];
        if (t >= p[0]) {
            double k = (t - p[0]) / (q[0] - p[0] + 1e-9);
            for (int j = 0; j < 3; j++) o[j] = p[j + 1] + k * (q[j + 1] - p[j + 1]);
            return;
        }
    }
    memcpy(o, a->hist[0] + 1, sizeof a->v);
}

void ahrs_gps(ahrs_t *a, double vn, double ve, double vd, double t_valid, double sig_h, double sig_v) {
    double sp = hypot(vn, ve);
    if (a->nspeed == 16) memmove(a->speed_hist[0], a->speed_hist[1], sizeof a->speed_hist[0] * (size_t)(--a->nspeed));
    a->speed_hist[a->nspeed][0] = t_valid;
    a->speed_hist[a->nspeed++][1] = sp;
    while (a->nspeed > 2 && t_valid - a->speed_hist[0][0] > 1.2)
        memmove(a->speed_hist[0], a->speed_hist[1], sizeof a->speed_hist[0] * (size_t)(--a->nspeed));
    double d = t_valid - a->speed_hist[0][0];
    a->vdot = d > 0.25 && d < 4 ? (sp - a->speed_hist[0][1]) / d : 0;
    a->speed = sp;
    a->t_fix = t_valid;
    if (sp > 3) a->moved = true;
    if (a->mode == AH_ALIGN) return;
    if (sp > YAW_ALIGN_SPEED) {
        double trk = atan2(ve, vn);
        if (!a->yaw_ok || fabs(wrap(trk - a->yaw)) > 1.4) {
            set_yaw(a, trk, vn, ve, vd);
            a->t_gps = a->t;
            return;
        }
    }
    if (!a->yaw_ok) return;
    if (a->t - a->t_gps > GPS_TIMEOUT) { set_velocity(a, vn, ve, vd); a->t_gps = a->t; return; }
    double p[3], z[3];
    vel_at(a, t_valid, p);
    z[0] = vn - p[0]; z[1] = ve - p[1]; z[2] = vd - p[2];
    int ok = 0;
    for (int i = 0; i < 3; i++)
        ok += update(a, 1, (int[]){3 + i}, (double[]){1}, z[i], sq(i < 2 ? sig_h : sig_v), 30);
    inject(a);
    if (ok >= 2) { a->t_gps = a->t; a->reject = 0; return; }
    if (++a->reject > 4) {              // persistent: we are wrong, not GPS
        a->P[0][0] += sq(5 * D2R);
        a->P[1][1] += sq(5 * D2R);
        set_velocity(a, vn, ve, vd);
        a->reject = 0;
    }
}
