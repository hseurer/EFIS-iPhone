// efis.h - platform-independent flight core.  No iOS calls in here, so the
// attitude filter, navigation, touch logic and every pixel can be tested on a PC.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

// ---- ahrs.c : GPS-aided attitude filter ------------------------------------
enum { AH_ALIGN, AH_AIDED, AH_BACKUP };
#define AH_HIST 64
typedef struct {
    int mode;
    double q[4], C[9], v[3], bg[3], bias0[3], wind[2], P[11][11], x[11];
    bool have_bias0, yaw_ok, bias_known, moved;
    double t, t_gps, t_fix, hist[AH_HIST][4], fwd[6];
    int nhist, nspeed, reject;
    double speed, vdot, speed_hist[16][2];
    double vib, roll, pitch, yaw, turn, slip, g_load, cross, gx, gy;
    double acc[6], sq[6], t0, t_grav, t_slip, t_still, still;
    long nacc;
} ahrs_t;
void ahrs_init(ahrs_t *a, const double *bias /* 3 or NULL */);
void ahrs_step(ahrs_t *a, const double (*s)[6], int n, double dt, double t);
void ahrs_gps(ahrs_t *a, double vn, double ve, double vd, double t_valid, double sig_h, double sig_v);
double ahrs_tilt_sigma(const ahrs_t *a);

// ---- nav.c : Direct-To, airports, magnetic variation -----------------------
typedef struct {
    char ident[8];
    double lat, lon;
    char name[24];
    int khz, type;                      // VOR: frequency and 0 VOR, 1 VOR-DME, 2 VORTAC; otherwise 0
} waypoint_t;
typedef struct {
    bool has_dest, has_org, ok, to;
    waypoint_t dest;
    double olat, olon, crs;
    double dist, brg, dtk, xtk;         // nm and true degrees
} nav_t;
bool db_load(const void *data, long size);      // navdata.bin, must stay in memory
int db_count(void);
waypoint_t db_airport(int i);
int db_nearest(double lat, double lon, int *out, int want);
int db_search(const char *text, int *out, int want);    // ident prefix, then name
int db_vor_count(void);                 // VORs are a separate list from airports
waypoint_t db_vor(int i);
int db_vor_nearest(double lat, double lon, int *out, int want);
int db_vor_search(const char *text, int *out, int want);
// Waypoints and fixes, a third separate list.  which: 0 all, 1 VFR only, 2 IFR only
enum { FIX_ALL, FIX_VFR, FIX_IFR };
int db_fix_count(void);
waypoint_t db_fix(int i);
int db_fix_nearest(double lat, double lon, int which, int *out, int want);
int db_fix_search(const char *text, int which, int *out, int want);
const char *db_cycle(void);             // effective date of the FAA data, YYYY-MM-DD
void nav_vector(double la1, double lo1, double la2, double lo2, double *nm, double *brg);
double nav_variation(double lat, double lon);
void nav_go(nav_t *n, const waypoint_t *w);
void nav_update(nav_t *n, double lat, double lon, double track);

void nav_between(double la1, double lo1, double la2, double lo2, double f, double *lat, double *lon);

// ---- map.c : chart tiles ---------------------------------------------------
enum { CH_SEC, CH_IFR, CH_COUNT };
enum { TILE_OK, TILE_OLD, TILE_NONE, TILE_FAIL };       // current, superseded edition, outside coverage, could not load
enum { MAP_OLD = 1, MAP_NONE = 2, MAP_OFFLINE = 4, MAP_LOADING = 8 };
#define MAP_MAX_LEVEL 12
#define MAP_STORE_LEVEL 11              // finest level stored ahead for a flight
typedef struct { int chart, z, x, y; } tile_t;
typedef struct { int chart; double cx, cy, scale, rot, sx, sy; } mapview_t;  // map 0..1, pixels per map width, up direction, screen centre
void map_project(double lat, double lon, double *x, double *y);
void map_unproject(double x, double y, double *lat, double *lon);
int map_min_level(int chart);
bool map_want(tile_t *t);               // next tile to load
void map_put(tile_t t, int result, const uint32_t *px /* 256 x 256 BGRX */);
void map_forget(void);
int map_draw(uint32_t *px, int w, int h, int y0, const mapview_t *m, double t);
int map_plan(int chart, double la0, double lo0, double la1, double lo1, double side_nm, double ends_nm, tile_t *out, int max);

// ---- gfx.c : anti-aliased drawing into a 32-bit BGRX buffer ----------------
typedef struct { uint32_t *px; int w, h; float s, ox, oy; int cx0, cy0, cx1, cy1; } gfx_t;
enum { F_S, F_M, F_L };
void g_origin(gfx_t *g, float ox, float oy);    // in pixels
void g_clip(gfx_t *g, float x, float y, float w, float h);
void g_noclip(gfx_t *g);
void g_horizon(gfx_t *g, float nx, float ny, float d, uint32_t st, uint32_t sl, uint32_t gt, uint32_t gl);
void g_poly(gfx_t *g, uint32_t c, const float *xy, int n);
void g_line(gfx_t *g, uint32_t c, float x0, float y0, float x1, float y1, float w);
void g_rect(gfx_t *g, uint32_t c, float x, float y, float w, float h, int alpha);
void g_ring(gfx_t *g, uint32_t c, float cx, float cy, float r, float w);
float g_width(int font, const char *s);
void g_text(gfx_t *g, int font, const char *s, float x, float y, uint32_t c, int align, float sn, float cs);

// ---- efis.c : instrument logic, layout, touch ------------------------------
typedef struct {
    int version;
    bool levelled, have_bias, haptic, true_north, cdi, has_dest;
    int unit;                           // 0 kt, 1 mph, 2 km/h
    int bug;                            // degrees, -1 = none
    double rot[9], bias[3], pitch_trim, hdg_offset;
    waypoint_t dest;
    // added with the map; earlier saved settings end here
    double zoom;
    int chart;
    bool map, map_full, map_up;         // map page showing, whole screen, track up
} settings_t;
#define SETTINGS_OLD offsetof(settings_t, zoom)

enum { EV_TICK = 1, EV_THUD = 2, EV_MENU = 4, EV_DIRECT = 8, EV_SAVE = 16, EV_BRIGHT = 32 };
enum { TOUCH_DOWN, TOUCH_MOVE, TOUCH_UP, TOUCH_CANCEL };

void efis_init(const settings_t *s /* or NULL */);
settings_t *efis_settings(void);
void efis_layout(int w_px, int h_px, float safe_top_px, float safe_bottom_px);
// acc: specific force in the phone's own axes (x right, y up, z out of the
// screen), m/s2, +9.8 along whichever axis points up.  gyro: rad/s.  t: seconds.
void efis_imu(double t, const double acc[3], const double gyro[3]);
void efis_gps(double t_valid, double t_now, double lat, double lon, double speed, double course,
              double alt_m, double speed_acc);
void efis_baro(double t, double rel_alt_m);
// Calibrated magnetic field in the phone's axes, microtesla.
// accuracy: -1 uncalibrated, 0 low, 1 medium, 2 high.
void efis_mag(double t, const double field[3], int accuracy);
bool efis_heading(double t, double *magnetic_deg);      // false if not usable
bool efis_compass_match(void);          // set the offset so heading = GPS track now
int efis_level(void);                   // 0 done, 1 moving, 2 not upright, 3 no data
void efis_realign(void);
void efis_direct(const waypoint_t *w);
bool efis_position(double *lat, double *lon);
double efis_shown_bearing(double true_deg);
bool efis_moving(void);
void efis_battery(float level /* 0..1, negative = unknown */, bool charging);
void efis_toggle_diag(void);
void efis_touch(int phase, float x_px, float y_px, double t);
void efis_pinch(float ratio, float x_px, float y_px);
void efis_set_page(bool map);
void efis_chart_date(int chart, const char *date);      // posted date, shown on the map
int efis_events(void);                  // returns and clears EV_ bits
float efis_bright_delta(void);          // valid with EV_BRIGHT, -1..1
void efis_set_brightness_shown(float v);
void efis_render(uint32_t *px, double t);
const ahrs_t *efis_ahrs(void);
const nav_t *efis_nav(void);
#ifdef __cplusplus
}
#endif
