/*
 * cpnav - CarPlay route guidance -> SYNC 3 instrument cluster bridge (test build)
 *
 * Reads Apple route-guidance data that mm-ipod publishes in PPS (needs the
 * [gdisplay]/[guidance] iap2 settings) and feeds it to the cluster through the
 * same path Android Auto uses: a 0x118-byte "GAL nav" message sent to
 * MM_GalService's nav-data sink (McSend to "GAL Application", cmd 0x3018),
 * which forwards it to the projection service and on to VS_ClusterProxyServer.
 *
 * Usage: cpnav <logfile> [--demo SECONDS] [--run SECONDS]
 *   --demo N : send a fixed sequence of test arrows for N seconds (no phone needed)
 *   --run N  : bridge live CarPlay guidance for N seconds (0 = forever)
 */
#include <stdio.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdarg.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <pthread.h>

/* Ford message-queue API (plain C exports of libNS_FrameworkUnified.so) */
extern void *McOpenSender(const char *name);
extern int   McSend(void *h, const char *src, unsigned int cmd, unsigned int len, const void *data);
extern int   McClose(void *h);

#define PPS_GUID  "/pps/services/multimedia/ipod-cp/guidance"
#define PPS_MAN   "/pps/services/multimedia/ipod-cp/guidance_maneuver"
#define MSG_LEN   0x118
#define CMD_GAL_NAV 0x3018

static FILE *g_log;
static const char *g_logpath = NULL;
static void logf_(const char *fmt, ...) {
    if (!g_log) return;
    time_t t = time(NULL); struct tm tmv; localtime_r(&t, &tmv);
    fprintf(g_log, "[%02d:%02d:%02d] ", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    va_list ap; va_start(ap, fmt); vfprintf(g_log, fmt, ap); va_end(ap);
    fputc('\n', g_log); fflush(g_log);
    if (g_logpath && ftell(g_log) > 1000000) {      /* keep the log under ~1 MB (it lives in RAM) */
        FILE *f = freopen(g_logpath, "w", g_log); g_log = f;
    }
}

/* ---------- sending ---------- */
static int send_msg(const uint8_t *buf, const char *what) {
    void *h = McOpenSender("GAL Application");
    if (!h) { logf_("McOpenSender failed (%s)", what); return -1; }
    int r = McSend(h, "GalManager", CMD_GAL_NAV, MSG_LEN, buf);
    McClose(h);
    logf_("sent %s type=0x%04x rc=%d", what, *(const uint32_t *)buf, r);
    return r;
}

static void send_status(int active) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    *(uint32_t *)m = 0x500B;
    m[8] = active ? 1 : 0;               /* Ford: 1 active, 0 inactive (cluster treats any non-zero as active) */
    send_msg(m, active ? "status ACTIVE" : "status INACTIVE");
}

static void send_road(const char *road) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    *(uint32_t *)m = 0x500A;
    strncpy((char *)m + 8, road ? road : "", 255);
    send_msg(m, "road");
}

/* Native nav-manager path: cmd 0x5002 straight to the cluster program (attached on NS_ANY_SRC).
 * Message 0x1a88 bytes: u32 id at +0, payload at +8. Used only for 0x500f (distance/time to
 * destination), which the Android Auto path cannot carry (it always sends 0 = "at destination"). */
#define NAV_LEN 0x1a88
static volatile sig_atomic_t g_alarm = 0;
static int g_native_off = 0;
static void on_alarm(int sig) { (void)sig; g_alarm = 1; }
static int send_native(uint32_t id, const void *payload, unsigned plen, const char *what) {
    static uint8_t m[NAV_LEN];
    if (g_native_off) return -1;
    memset(m, 0, sizeof m);
    memcpy(m, &id, 4);
    if (plen > NAV_LEN - 8) plen = NAV_LEN - 8;
    memcpy(m + 8, payload, plen);
    /* never let this path block the bridge: 2 s limit, and give up on it after any failure */
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = on_alarm; sigaction(SIGALRM, &sa, NULL);
    g_alarm = 0; alarm(2);
    void *h = McOpenSender("VS_CLUSTER_PROXY");
    int r = -1;
    if (h && !g_alarm) { r = McSend(h, "CPNAV", 0x5002, NAV_LEN, m); }
    alarm(0);
    if (h) McClose(h);
    if (!h || r || g_alarm) {
        logf_("native path disabled (%s): open=%s rc=%d timeout=%d", what, h ? "ok" : "fail", r, (int)g_alarm);
        g_native_off = 1; return -1;
    }
    static int n_ok = 0;
    if (r || n_ok++ % 30 == 0) logf_("sent %s native id=0x%x rc=%d", what, id, r);
    return r;
}
static void send_dist_to_dest(uint32_t secs, uint64_t dist_m) {
    uint8_t p[16]; memset(p, 0, sizeof p);
    memcpy(p, &secs, 4); memcpy(p + 8, &dist_m, 8);
    send_native(0x500f, p, sizeof p, "dist-to-dest");
}

/* 0x5008: current street (NavClusterCurStreetInfo at +8: u8 speed limit, name at +0x10) */
static void send_curr_street(const char *name) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    *(uint32_t *)m = 0x5008;
    m[8] = 0;                            /* speed limit unknown */
    strncpy((char *)m + 0x10, name ? name : "", 255 - 8);
    send_msg(m, "current street");
}

/* 0x5007: destination name (as MM_GalService sends it: string at +8) */
static void send_dest(const char *name, uint32_t dist_m, uint32_t secs) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    *(uint32_t *)m = 0x5007;
    strncpy((char *)m + 8, name ? name : "", 255);
    /* NavClusterDestInfo: +0x100 distance to destination (m), +0x104 time to destination (s).
     * v3 left these 0 = "arrived", so the cluster flashed its destination/goal view. */
    memcpy(m + 8 + 0x100, &dist_m, 4);
    memcpy(m + 8 + 0x104, &secs, 4);
    send_msg(m, "destination");
}

typedef struct {
    uint8_t  seg;       /* +0x14: 1 normal, 2 ramp/fork */
    uint8_t  dir;       /* +0x15: direction byte (CCW angle * 256/360) */
    uint32_t code;      /* +0x18: Ford maneuver element */
    uint8_t  exitb;     /* +0x1c: exit direction for ramps/forks */
    uint8_t  kind;      /* +0x1d: 10 ramp, 9 fork */
    uint32_t side;      /* +0x24: 0 right-hand traffic, 1 left-hand traffic */
} sym_t;

static void send_symbol(const sym_t *s, uint64_t dist_m, int gunit, double disp) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    *(uint32_t *)m = 0x5009;
    memcpy(m + 0x08, &dist_m, 8);
    m[0x14] = s->seg; m[0x15] = s->dir;
    memcpy(m + 0x18, &s->code, 4);
    m[0x1c] = s->exitb; m[0x1d] = s->kind;
    memcpy(m + 0x24, &s->side, 4);
    /* units, replicating MM_GalService's conversion */
    long e3 = (long)(disp * 1000.0 + 0.5);
    uint8_t ucode; uint16_t val;
    if (gunit == 6 || gunit == 7) { ucode = 7; val = (uint16_t)(e3 / 5000); if (gunit == 7) val = (uint16_t)(val * 3); }
    else if (gunit == 4 || gunit == 5) { ucode = 3; val = (uint16_t)(e3 / 100); }
    else if (gunit == 2 || gunit == 3) { ucode = 1; val = (uint16_t)(e3 / 100); }
    else { ucode = dist_m < 400 ? 4 : 5; val = (uint16_t)(e3 / 5000); }  /* Ford nav: 4 = approach (centre view + name) */
    m[0x28] = gunit > 3; m[0x29] = ucode; memcpy(m + 0x2a, &val, 2);
    char what[96];
    snprintf(what, sizeof what, "symbol code=%u dir=0x%02x side=%u dist=%llum unit=%d disp=%.1f",
             s->code, s->dir, s->side, (unsigned long long)dist_m, gunit, disp);
    send_msg(m, what);
}

/* ---------- Apple maneuver -> Ford symbol ---------- */
static uint8_t dir_from_apple_angle(int a) {      /* Apple: +90 = right; Ford byte: CCW */
    int ccw = (-a) % 360; if (ccw < 0) ccw += 360;
    return (uint8_t)((ccw * 256 + 180) / 360);
}

static sym_t map_maneuver(int t, int lht, int exit_angle, int have_angle) {
    sym_t s = {1, 0, 0, 0, 0, (uint32_t)(lht ? 1 : 0)};
    switch (t) {
    case 1: case 20: s.code = 6; s.dir = 0x40; break;            /* left */
    case 2: case 21: s.code = 2; s.dir = 0xC0; break;            /* right */
    case 47: s.code = 5; s.dir = 0x60; break;                    /* sharp left */
    case 48: s.code = 3; s.dir = 0xA0; break;                    /* sharp right */
    case 49: s.code = 7; s.dir = 0x20; break;                    /* slight left */
    case 50: s.code = 1; s.dir = 0xF0; break;                    /* slight right */
    case 4: case 18: case 26: s.code = 4; s.dir = 0xFF; break;   /* U-turn */
    case 6: s.code = 20; break;                                  /* enter roundabout */
    case 7: s.code = 20; s.dir = lht ? 0xE0 : 0x20; break;       /* exit roundabout */
    case 19: s.code = 20; s.dir = 0x80; break;                   /* U-turn at roundabout */
    case 8: case 9: case 22: case 23: {                          /* ramps */
        int left = (t == 22) || ((t == 8 || t == 9) && lht);
        s.seg = 2; s.kind = 10; s.code = left ? 12 : 13; s.exitb = left ? 0x20 : 0xE0; break; }
    case 13: case 52: s.seg = 2; s.kind = 9; s.code = 26; s.exitb = 0x40; break; /* keep left */
    case 14: case 53: s.seg = 2; s.kind = 9; s.code = 27; s.exitb = 0xC0; break; /* keep right */
    case 24: s.code = 17; s.dir = 0x40; break;                   /* arrive, left */
    case 25: s.code = 18; s.dir = 0xC0; break;                   /* arrive, right */
    case 10: case 12: case 27: s.code = 19; break;               /* arrive */
    default:
        if (t >= 28 && t <= 46) {                                /* roundabout exit N */
            s.code = 20;
            s.dir = have_angle ? dir_from_apple_angle(exit_angle) : 0;
        } else s.code = 0;                                       /* straight / follow road */
    }
    return s;
}

/* ---------- PPS helpers ---------- */
#define MAXKV 40
typedef struct { char k[48]; char v[160]; } kv_t;
typedef struct { int n; kv_t kv[MAXKV]; } obj_t;

static const char *obj_get(const obj_t *o, const char *k) {
    for (int i = 0; i < o->n; i++) if (!strcmp(o->kv[i].k, k)) return o->kv[i].v;
    return NULL;
}
static void obj_set(obj_t *o, const char *k, const char *v) {
    for (int i = 0; i < o->n; i++) if (!strcmp(o->kv[i].k, k)) { snprintf(o->kv[i].v, sizeof o->kv[i].v, "%s", v); return; }
    if (o->n < MAXKV) { snprintf(o->kv[o->n].k, 48, "%s", k); snprintf(o->kv[o->n].v, 160, "%s", v); o->n++; }
}
static void obj_del(obj_t *o, const char *k) {
    for (int i = 0; i < o->n; i++) if (!strcmp(o->kv[i].k, k)) { o->kv[i] = o->kv[--o->n]; return; }
}
/* apply PPS text ("[n]@obj\nkey:enc:value\n-key\n...") onto o */
static void obj_apply(obj_t *o, char *txt) {
    for (char *line = strtok(txt, "\n"); line; line = strtok(NULL, "\n")) {
        if (line[0] == '@' || line[0] == '[' || line[0] == 0) continue;
        if (line[0] == '-') { obj_del(o, line + 1); continue; }
        char *c1 = strchr(line, ':'); if (!c1) continue;
        char *c2 = strchr(c1 + 1, ':'); if (!c2) continue;
        *c1 = 0; obj_set(o, line, c2 + 1);
    }
}
static int read_obj(const char *path, obj_t *o) {
    int fd = open(path, O_RDONLY); if (fd < 0) return -1;
    char buf[4096]; int n = read(fd, buf, sizeof buf - 1); close(fd);
    if (n <= 0) return -1;
    buf[n] = 0; o->n = 0; obj_apply(o, buf); return 0;
}
static int geti(const obj_t *o, const char *k, int def) { const char *v = obj_get(o, k); return v ? atoi(v) : def; }

/* maneuver cache filled by a PPS delta subscriber thread */
#define MAXMAN 64
typedef struct { int valid; int type; int side; int angle; int have_angle; char road[160]; } man_t;
static man_t g_man[MAXMAN];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;

static void *man_thread(void *arg) {
    { sigset_t ss; sigemptyset(&ss); sigaddset(&ss, SIGALRM); pthread_sigmask(SIG_BLOCK, &ss, NULL); }
    (void)arg;
    obj_t cur; cur.n = 0;
    for (;;) {
        int fd = open(PPS_MAN "?wait,delta", O_RDONLY);
        if (fd < 0) { sleep(1); continue; }
        char buf[4096];
        for (;;) {
            int n = read(fd, buf, sizeof buf - 1);
            if (n <= 0) break;
            buf[n] = 0; obj_apply(&cur, buf);
            int idx = geti(&cur, "Index", -1);
            if (idx >= 0 && idx < MAXMAN) {
                man_t m; memset(&m, 0, sizeof m);
                m.valid = 1;
                m.type = geti(&cur, "ManeuverType", 0);
                m.side = geti(&cur, "DrivingSide", 0);
                const char *ang = obj_get(&cur, "JunctionElementExitAngle");
                m.have_angle = ang != NULL; m.angle = ang ? atoi(ang) : 0;
                const char *r = obj_get(&cur, "AfterManeuverRoadName");
                if (!r || !*r) r = obj_get(&cur, "ManeuverDescription");
                snprintf(m.road, sizeof m.road, "%s", r ? r : "");
                pthread_mutex_lock(&g_mu); g_man[idx] = m; pthread_mutex_unlock(&g_mu);
                logf_("maneuver[%d] type=%d side=%d angle=%s road=%s", idx, m.type, m.side,
                      ang ? ang : "-", m.road);
            }
        }
        close(fd); sleep(1);
    }
    return NULL;
}

static int apple_units_to_google(int u) {
    switch (u) { case 0: return 2; case 1: return 4; case 2: return 1; case 3: return 7; case 4: return 6; }
    return 1;
}

/* ---------- modes ---------- */
static void run_demo(int secs) {
    /* v6: right turn onto "TEST ST" from 700 m to 0 in 50 m steps (approach view below 400 m),
     * distance-to-destination counting down, then the destination flag and the arrival screen. */
    logf_("demo (v6) for %d s", secs);
    send_status(1);
    sym_t r = map_maneuver(2, 1, 90, 1), f = map_maneuver(12, 1, 0, 0);
    time_t start = time(NULL), end = start + secs, last_road = 0;
    int arrived = 0;
    while (time(NULL) < end) {
        int el = (int)(time(NULL) - start);
        if (el < 30) {                                   /* 700 -> 0 m in 30 s */
            int dist = 700 - el * 25; if (dist < 0) dist = 0;
            dist -= dist % 50;
            send_symbol(&r, dist, 1, dist);
            if (time(NULL) - last_road >= 4) { send_road("TEST ST"); last_road = time(NULL); }
            send_dist_to_dest(300 - el, 1500 - el * 25);
        } else if (el < 45) {                            /* destination ahead 300 -> 0 m */
            int dist = 300 - (el - 30) * 20; if (dist < 0) dist = 0;
            dist -= dist % 50;
            send_symbol(&f, dist, 1, dist);
            if (time(NULL) - last_road >= 4) { send_road("TEST DEST"); last_road = time(NULL); }
            send_dist_to_dest(45 - el, dist);
        } else if (!arrived) {
            send_symbol(&f, 0, 1, 0);
            send_dist_to_dest(0, 0);
            send_dest("TEST DEST", 1500, 60);            /* Ford sends this once, on arrival */
            arrived = 1; logf_("demo arrived");
        }
        sleep(1);
    }
    send_status(0);
}

static int g_last_type_arrive = 0;
static void run_live(int secs) {
    logf_("live mode for %d s (0 = forever)", secs);
    pthread_t th; pthread_create(&th, NULL, man_thread, NULL);
    time_t end = secs ? time(NULL) + secs : 0;
    int active = 0, last_idx = -1; char last_road[160] = "";
    char last_cur[160] = "", last_dst[160] = "";
    time_t last_sym = 0, last_txt = 0, inactive_since = 0, arrived_at = 0, trip_start = 0;
    long trip_dist0 = -1; int arrival_sent = 0; time_t last_dsec = 0;
    while (!end || time(NULL) < end) {
        obj_t g; g.n = 0;
        int ok = read_obj(PPS_GUID, &g) == 0;
        int state = ok ? geti(&g, "RouteGuidanceState", 0) : 0;
        int want = ok && state != 0 && state != 2 && obj_get(&g, "DistanceToNextManeuver") != NULL;
        time_t tnow = time(NULL);
        if (want) inactive_since = 0;
        else if (!inactive_since) inactive_since = tnow;
        /* Apple often never reports Arrived (e.g. stopping in a car park). Treat "final maneuver
         * and under 30 m to go" as arrival too. */
        int near_end = ok && want && geti(&g, "DistanceRemaining", 99999) <= 30 && g_last_type_arrive;
        if (near_end) want = 0;
        if (active && ok && (state == 2 || near_end) && !arrived_at) {
            /* Apple says Arrived: show the destination flag at 0 m for 15 s */
            arrived_at = tnow; logf_("arrived");
            if (!arrival_sent) {
                const char *dst = obj_get(&g, "DestinationName");
                long rem = geti(&g, "DistanceRemaining", 0);
                long trav = trip_dist0 > rem ? trip_dist0 - rem : 0;
                send_dist_to_dest(0, 0);
                send_dest(dst ? dst : "", (uint32_t)trav, (uint32_t)(trip_start ? tnow - trip_start : 0));
                arrival_sent = 1;
            }
        }
        if (want && !near_end) arrived_at = 0;
        int now_active = want;
        if (!want && active) {
            if (arrived_at && tnow - arrived_at < 15) {
                sym_t f = map_maneuver(12, 1, 0, 0);
                if (tnow != last_sym) { send_symbol(&f, 0, 1, 0); last_sym = tnow; }
                now_active = 1;
            } else if (!arrived_at && tnow - inactive_since < 10) {
                now_active = 1;            /* brief drop-outs (rerouting): keep the last arrow */
            }
        }
        if (now_active != active) {
            logf_("guidance state=%d -> %s", state, now_active ? "ACTIVE" : "INACTIVE");
            send_status(now_active); active = now_active; last_idx = -1; last_road[0] = 0;
            last_cur[0] = 0; last_dst[0] = 0;
            if (active) { trip_start = tnow; trip_dist0 = geti(&g, "DistanceRemaining", -1); arrival_sent = 0; }
        }
        if (active && want) {
            const char *lst = obj_get(&g, "RouteGuidanceManeuverCurrentList");
            int idx = -1;
            if (lst) { const char *p = strchr(lst, '['); if (p) idx = atoi(p + 1); }
            man_t m; memset(&m, 0, sizeof m);
            pthread_mutex_lock(&g_mu); if (idx >= 0 && idx < MAXMAN) m = g_man[idx]; pthread_mutex_unlock(&g_mu);
            if (m.valid) {
                if (idx != last_idx || strcmp(m.road, last_road)) {
                    send_road(m.road); snprintf(last_road, sizeof last_road, "%s", m.road); last_idx = idx;
                }
                uint64_t d = (uint64_t)geti(&g, "DistanceToNextManeuver", 0);
                const char *ds = obj_get(&g, "DistanceToNextManeuverDisplayStr");
                int gu = apple_units_to_google(geti(&g, "DistanceToNextManeuverDisplayUnits", 2));
                double disp = ds ? atof(ds) : (double)d;
                time_t now = time(NULL);
                if (now != last_sym) {
                    sym_t s = map_maneuver(m.type, m.side == 1, m.angle, m.have_angle);
                    send_symbol(&s, d, gu, disp); last_sym = now;
                }
                int refresh = now - last_txt >= 4;   /* Ford nav resends the next street every 4 s */
                (void)last_cur; (void)last_dst;
                if (refresh) { send_road(m.road); last_txt = now; }
                if (now != last_dsec) {
                    send_dist_to_dest((uint32_t)geti(&g, "TimeRemainingToDestination", 0),
                                      (uint64_t)geti(&g, "DistanceRemaining", 0));
                    last_dsec = now;
                }
                g_last_type_arrive = (m.type == 10 || m.type == 12 || m.type == 24 || m.type == 25 || m.type == 27);
            } else if (idx != last_idx) {
                logf_("current maneuver %d not cached yet", idx); last_idx = idx;
            }
        }
        usleep(250000);
    }
    if (active) send_status(0);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: %s <logfile> [--demo N] [--run N]\n", argv[0]); return 1; }
    if (strcmp(argv[1], "-")) { g_log = fopen(argv[1], "a"); g_logpath = argv[1]; }
    logf_("cpnav start (CarPlay cluster bridge 1.0)");
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--demo") && i + 1 < argc) run_demo(atoi(argv[++i]));
        else if (!strcmp(argv[i], "--run") && i + 1 < argc) run_live(atoi(argv[++i]));
    }
    logf_("cpnav exit");
    return 0;
}
