/*
 * cpnav - CarPlay route guidance -> SYNC 3.4 instrument cluster bridge
 * Part of "CarPlay Cluster Directions" by EliAnt.
 *
 * Reads the route guidance that SYNC's iPhone driver (mm-ipod) publishes in PPS once the
 * [gdisplay]/[guidance] iAP2 settings are on, and feeds it to the cluster program
 * (VS_ClusterProxyServer) the way Ford's own software does:
 *   - arrows, distance and next street: the Android Auto ("GAL") path, a 0x118-byte message
 *     sent to MM_GalService (McSend to "GAL Application", cmd 0x3018);
 *   - distance/time to destination and "route ended": Ford nav's own path (cmd 0x5002 to
 *     VS_CLUSTER_PROXY), which the Android Auto path can't carry;
 *   - hybrid (analogue) clusters: while guiding, the projection-navigation status that
 *     Android Auto uses (cmd 0x4005); SYNC's own status is put back when guidance ends.
 *
 * Usage: cpnav <logfile|-> [--demo SECONDS] [--run SECONDS]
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

#define CPNAV_VERSION "1.1.4-dev"

/* Ford message-queue API (plain C exports of libNS_FrameworkUnified.so) */
extern void *McOpenSender(const char *name);
extern int   McSend(void *h, const char *src, unsigned int cmd, unsigned int len, const void *data);
extern int   McClose(void *h);

#define PPS_GUID  "/pps/services/multimedia/ipod-cp/guidance"
#define PPS_MAN   "/pps/services/multimedia/ipod-cp/guidance_maneuver"
#define MSG_LEN   0x118
#define CMD_GAL_NAV 0x3018

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

/* ---------- log (shared by both threads; lives in RAM, kept under ~1 MB) ---------- */
static FILE *g_log;
static const char *g_logpath = NULL;
static pthread_mutex_t g_logmu = PTHREAD_MUTEX_INITIALIZER;
static void logf_(const char *fmt, ...) {
    pthread_mutex_lock(&g_logmu);
    if (g_log) {
        time_t t = time(NULL); struct tm tmv; localtime_r(&t, &tmv);
        fprintf(g_log, "[%02d:%02d:%02d] ", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
        va_list ap; va_start(ap, fmt); vfprintf(g_log, fmt, ap); va_end(ap);
        fputc('\n', g_log); fflush(g_log);
        if (g_logpath && ftell(g_log) >= 500000) {
            char backup[512];
            int n = snprintf(backup, sizeof backup, "%s.1", g_logpath);
            /* Keep the old truncation fallback if rename isn't possible. */
            if (n > 0 && (size_t)n < sizeof backup) rename(g_logpath, backup);
            g_log = freopen(g_logpath, "w", g_log);
        }
    }
    pthread_mutex_unlock(&g_logmu);
}

/* ---------- sending: Android Auto (GAL) path ---------- */
static int send_msg(const uint8_t *buf, const char *what) {
    void *h = McOpenSender("GAL Application");
    if (!h) { logf_("McOpenSender failed (%s)", what); return -1; }
    int r = McSend(h, "GalManager", CMD_GAL_NAV, MSG_LEN, buf);
    McClose(h);
    if (r || get32(buf) != 0x5009) logf_("sent %s type=0x%04x rc=%d", what, get32(buf), r);
    return r;
}

/* ---------- hybrid-cluster fix: projection navigation status (cmd 0x4005) ----------
 * The hybrid cluster shows only "Apple CarPlay" while the projection-navigation status
 * says CarPlay; with Android Auto's status it shows the arrows. So while guiding we send
 * Android Auto's status, and when guidance ends we put SYNC's own status back.
 * SYNC's own status is read (read-only) from MM_ProjectionService's memory: its
 * CClusterInfo object (gClusterInfo) stores every status it sends at +0x848,
 * just before sending it (CClusterInfo::SendNaviStatus). We use the fix only after that
 * memory has once held a valid CarPlay status, and we always restore what SYNC last sent -
 * read at restore time, so a phone unplugged during guidance is restored correctly too. */
#include "ps_layout.h"
static int g_proj_aa = 0; static time_t g_proj_last = 0;
static int g_arrive_aa = 0; static time_t g_restore_at = 0;   /* CPNAV_ARRIVE_AA=1: test option */
static uint8_t g_cp_status[16]; static int g_have_cp = 0, g_cp_addr_ok = 0;
static time_t g_cp_try = 0; static int g_cp_quiet = 0;          /* log the first failure per trip only */

static int ps_read(uint8_t b[16]) {
    const char *pid = getenv("CPNAV_PS_PID");
    memset(b, 0, 16);
    if (!pid || !*pid) return -1;
    static int checked = 0;
    static uint32_t address;
    if (!checked) {
        address = ps_address();
        checked = 1;
        logf_("projection status address 0x%x (0 = unverified layout)", address);
    }
    if (!address) return -4;
    char path[64]; snprintf(path, sizeof path, "/proc/%s/as", pid);
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -2;
    int ok = lseek(fd, (off_t)address, SEEK_SET) == (off_t)address && read(fd, b, 16) == 16;
    close(fd);
    return ok ? 0 : -3;
}
static int is_carplay_status(const uint8_t b[16]) {
    uint64_t sup; memcpy(&sup, b + 8, 8);
    return get32(b) == 0 && b[4] == 1 && sup == 0x2000ULL;   /* DeviceType 0 (CarPlay), active */
}
/* Called at the start of a trip and then every 5 s until it succeeds. */
static int check_carplay_status(void) {
    uint8_t b[16]; int r = ps_read(b);
    if (r == 0 && is_carplay_status(b)) {
        memcpy(g_cp_status, b, 16); g_cp_addr_ok = 1;
        logf_("SYNC CarPlay status read: b5=%d b6=%d", b[5], b[6]);
        return 1;
    }
    if (!g_cp_quiet) {
        if (r == -1) logf_("hybrid fix off: no projection service pid");
        else if (r) logf_("hybrid fix off for now: cannot read projection service (%d)", r);
        else logf_("hybrid fix off for now: status %02x%02x%02x%02x %02x %02x %02x is not CarPlay",
                   b[0], b[1], b[2], b[3], b[4], b[5], b[6]);
    }
    g_cp_quiet = 1;
    return 0;
}
static int send_status_4005(const uint8_t m[16], const char *what) {
    void *h = McOpenSender("VS_CLUSTER_PROXY");
    int r = h ? McSend(h, "ProjectionManager", 0x4005, 16, m) : -1;
    if (h) McClose(h);
    if (r || strcmp(what, "android-auto") || !g_proj_aa) logf_("projection nav status -> %s rc=%d", what, r);
    g_proj_last = time(NULL);
    return r;
}
static void proj_aa(void) {
    uint8_t m[16]; memset(m, 0, sizeof m);
    uint64_t sup = 0x0e3fa070ULL;
    put32(m, 1); m[4] = 1; m[5] = 1; memcpy(m + 8, &sup, 8);   /* Android Auto, active */
    if (!send_status_4005(m, "android-auto")) g_proj_aa = 1;
}
static void proj_restore(void) {
    if (!g_proj_aa) return;
    uint8_t b[16];
    int rc = -1;
    if (g_cp_addr_ok && ps_read(b) == 0) {
        char what[64];
        snprintf(what, sizeof what, "SYNC's current (type %u, active %u)", get32(b), b[4]);
        rc = send_status_4005(b, what);
    } else if (g_cp_addr_ok) {
        rc = send_status_4005(g_cp_status, "SYNC's CarPlay (saved copy)");
    }
    if (rc) g_restore_at = time(NULL) + 5;
    else { g_proj_aa = 0; g_restore_at = 0; }
}
static void proj_restore_due(void) {
    if (g_restore_at && time(NULL) >= g_restore_at) { g_restore_at = 0; proj_restore(); }
}
static void proj_keepalive(void) {
    if (g_restore_at) return;
    if (g_proj_aa && time(NULL) - g_proj_last >= 5) proj_aa();
}

/* ---------- sending: Ford nav's own path ----------
 * cmd 0x5002 straight to the cluster program (attached on NS_ANY_SRC). Message 0x1a88 bytes:
 * u32 id at +0, payload at +8. Used for 0x500f (distance/time to destination) and 0x500b
 * (route status). The 2 s alarm is best effort (a REPLY-blocked sender on an
 * _NTO_CHF_UNBLOCK channel still needs the server). After a failure it
 * pauses for 60 s, and after 3 timeouts it stays off. */
#define NAV_LEN 0x1a88
static volatile sig_atomic_t g_alarm = 0;
static time_t g_native_pause_until = 0; static int g_native_timeouts = 0;
static void on_alarm(int sig) { (void)sig; g_alarm = 1; }
static int send_native(uint32_t id, const void *payload, unsigned plen, const char *what) {
    static uint8_t m[NAV_LEN];
    static int n_ok = 0;
    if (g_native_timeouts >= 3) return -1;
    if (g_native_pause_until && time(NULL) < g_native_pause_until) return -1;
    memset(m, 0, sizeof m);
    put32(m, id);
    if (plen > NAV_LEN - 8) plen = NAV_LEN - 8;
    memcpy(m + 8, payload, plen);
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = on_alarm; sigaction(SIGALRM, &sa, NULL);
    g_alarm = 0; alarm(2);
    void *h = McOpenSender("VS_CLUSTER_PROXY");
    int r = -1;
    if (h && !g_alarm) r = McSend(h, "CPNAV", 0x5002, NAV_LEN, m);
    alarm(0);
    if (h) McClose(h);
    if (!h || r || g_alarm) {
        if (g_alarm) g_native_timeouts++;
        g_native_pause_until = time(NULL) + 60;
        logf_("native path paused (%s): open=%s rc=%d timeout=%d%s", what, h ? "ok" : "fail", r, (int)g_alarm,
              g_native_timeouts >= 3 ? " - off until restart" : " - retry in 60 s");
        return -1;
    }
    g_native_pause_until = 0;
    if (n_ok++ % 30 == 0) logf_("sent %s native id=0x%x rc=%d", what, id, r);
    return 0;
}
static void send_dist_to_dest(uint32_t secs, uint64_t dist_m) {
    uint8_t p[16]; memset(p, 0, sizeof p);
    memcpy(p, &secs, 4); memcpy(p + 8, &dist_m, 8);
    send_native(0x500f, p, sizeof p, "dist-to-dest");
}
static void send_route_ended_native(void) {
    /* Ford nav ends a route with ActiveStatus 0 on its own path ("Nav Active route status: 0") */
    uint8_t p[8]; memset(p, 0, sizeof p);
    send_native(0x500b, p, sizeof p, "route-status 0");
}

/* ---------- GAL messages ---------- */
static int send_status(int active) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    put32(m, 0x500B);
    m[8] = active ? 1 : 0;               /* 1 active, 0 inactive (the cluster treats any non-zero as active) */
    int rc = send_msg(m, active ? "status ACTIVE" : "status INACTIVE");
    if (active && rc) return rc;
    if (active) {
        /* check SYNC's status afresh for every trip */
        g_restore_at = 0; g_cp_quiet = 0; g_cp_try = time(NULL);
        g_have_cp = check_carplay_status();
        if (g_have_cp) proj_aa();
    } else if (g_proj_aa) {
        if (g_arrive_aa) g_restore_at = time(NULL) + 5;
        else proj_restore();
    }
    return rc;
}

static int send_road(const char *road) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    put32(m, 0x500A);
    strncpy((char *)m + 8, road ? road : "", 255);
    return send_msg(m, "road");
}

/* 0x5007 destination info. Ford nav sends it once, on arrival: name at +8 (char[256]),
 * +0x100 total distance travelled (m), +0x104 total time (s).
 * (0x5008, current street, is never sent: Ford nav always sends it blank, and a non-empty one
 * makes the cluster pop up the text.) */
static void send_dest(const char *name, uint32_t dist_m, uint32_t secs) {
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    put32(m, 0x5007);
    strncpy((char *)m + 8, name ? name : "", 255);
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

/* Close-up (centre) view: Ford nav switches about 30 s before the turn (400 m in town,
 * ~700 m on faster roads). g_speed is estimated from the falling distance; the switch is
 * latched per maneuver so it doesn't flicker if you slow down. */
static double g_speed = 0; static int g_approach = 0;
static double now_s(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec + ts.tv_nsec / 1e9; }
static uint64_t approach_dist(void) {
    double d = g_speed * 30.0;
    if (d < 400) d = 400;
    if (d > 1000) d = 1000;
    return (uint64_t)d;
}
static int send_symbol(const sym_t *s, uint64_t dist_m, int gunit, double disp, int report) {
    proj_keepalive();
    uint8_t m[MSG_LEN]; memset(m, 0, sizeof m);
    put32(m, 0x5009);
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
    else {
        if (dist_m < approach_dist()) g_approach = 1;
        ucode = g_approach ? 4 : 5;                 /* Ford nav: 4 = close-up (centre view + name) */
        val = (uint16_t)(e3 / 5000);
    }
    m[0x28] = gunit > 3; m[0x29] = ucode; memcpy(m + 0x2a, &val, 2);
    int rc = send_msg(m, "symbol");
    if (report || rc)
        logf_("symbol t=%.3f code=%u dir=0x%02x side=%u dist=%llum unit=%d disp=%.3f view=%u rc=%d",
              now_s(), s->code, s->dir, s->side, (unsigned long long)dist_m, gunit, disp, ucode, rc);
    return rc;
}

/* ---------- Apple maneuver -> Ford symbol ---------- */
static uint8_t roundabout_dir(int a, int lht) {   /* Apple: +90 = right; Ford byte: CCW */
    int ccw = -(a % 360); if (ccw < 0) ccw += 360;
    int step = ((ccw + 22) / 45) % 8;              /* Ford cluster accepts 45-degree steps */
    if (step == 4)
        step = ccw > 180 ? 5 : ccw < 180 ? 3 : (lht ? 5 : 3);
    return (uint8_t)(step << 5);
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
    case 19: s.code = 20; s.dir = roundabout_dir(180, lht); break; /* U-turn at roundabout */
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
            s.dir = have_angle ? roundabout_dir(exit_angle, lht) : 0;
        } else s.code = 0;                                       /* straight / follow road */
    }
    return s;
}
static int is_arrive_type(int t) { return t == 10 || t == 12 || t == 24 || t == 25 || t == 27; }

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
/* Apply PPS text ("@obj\nkey:enc:value\n-key\n...") onto o. Both threads call this, so it
 * splits lines itself (strtok keeps hidden state and isn't safe across threads).
 * Returns the number of attributes set or deleted, or -1 if the text says the whole object
 * was deleted ("-@obj", sent to delta readers). */
static int obj_apply(obj_t *o, char *txt) {
    int changes = 0;
    char *line = txt;
    while (line && *line) {
        char *nl = strchr(line, '\n');
        if (nl) *nl = 0;
        if (line[0] == '-' && line[1] == '@') return -1;
        if (line[0] == '-') { obj_del(o, line + 1); changes++; }
        else if (line[0] != '@' && line[0] != '[' && line[0] != 0) {
            char *c1 = strchr(line, ':');
            char *c2 = c1 ? strchr(c1 + 1, ':') : NULL;
            if (c2) { *c1 = 0; obj_set(o, line, c2 + 1); changes++; }
        }
        line = nl ? nl + 1 : NULL;
    }
    return changes;
}
static int read_obj(const char *path, obj_t *o) {
    int fd = open(path, O_RDONLY); if (fd < 0) return -1;
    char buf[4096]; int n = read(fd, buf, sizeof buf - 1); close(fd);
    if (n <= 0) return -1;
    buf[n] = 0; o->n = 0; obj_apply(o, buf); return 0;
}
static int geti(const obj_t *o, const char *k, int def) { const char *v = obj_get(o, k); return v ? atoi(v) : def; }
/* Display strings may use a decimal comma ("1,3") depending on the iPhone's region. */
static double getdisp(const char *s) {
    char t[32]; snprintf(t, sizeof t, "%s", s);
    for (char *p = t; *p; p++) if (*p == ',') *p = '.';
    return atof(t);
}
/* JaNeinHub, issue #3: on 21194 and 23188 the list prints only the
 * first decimal digit of each uint16 index. The individual Index is intact.
 * Validate the entire list. A multi-digit token rules out that formatter. */
static int number(const char **pp) {
    const char *p = *pp;
    while (*p == ' ') p++;
    if (*p < '0' || *p > '9') return -1;
    int n = 0;
    do {
        n = n * 10 + *p++ - '0';
        if (n > 65535) return -1;
    } while (*p >= '0' && *p <= '9');
    while (*p == ' ') p++;
    *pp = p;
    return n;
}
static int index_attr(const obj_t *o, const char *key) {
    const char *p = obj_get(o, key);
    if (!p) return -1;
    int n = number(&p);
    return *p ? -1 : n;
}
#define AMBIGUOUS (-2)
static int current_index(const obj_t *g, int *minimum) {
    const char *p = obj_get(g, "RouteGuidanceManeuverCurrentList");
    int count = index_attr(g, "RouteGuidanceManeuverCount");
    int first = -1, full = 0;
    if (!p) return -1;
    while (*p == ' ') p++;
    if (*p++ != '[') return -1;
    for (;;) {
        int n = number(&p);
        if (n < 0 || (count >= 0 && n >= count)) return -1;
        if (first < 0) first = n;
        if (n >= 10) full = 1;
        if (*p != ',') break;
        p++;
    }
    if (*p++ != ']') return -1;
    while (*p == ' ') p++;
    if (*p) return -1;
    if (full || !first) {
        *minimum = first;
        return first;
    }
    /* A missing object isn't evidence against an index. Intersect all prefix
     * ranges with the remaining route, even across ring wrap and skipped turns.
     * Don't assume consecutive list entries, five cached ahead, or a GPS jump. */
    int limit = count < 0 ? 65536 : count, candidate = -1;
    for (int scale = 1; first * scale < limit; scale *= 10) {
        int lo = first * scale, hi = lo + scale;
        if (lo < *minimum) lo = *minimum;
        if (hi > limit) hi = limit;
        if (lo >= hi) continue;
        if (candidate >= 0) return AMBIGUOUS;
        candidate = *minimum = lo;
        if (hi - lo > 1) return AMBIGUOUS;
    }
    return candidate;
}

/* Maneuver cache filled by a PPS delta subscriber thread. Apple numbers the maneuvers of a
 * route from 0 and sends a few ahead; long routes can have hundreds, so this is a ring keyed
 * by index (each entry remembers its full index). */
#define MAXMAN 128
typedef struct { int valid; int idx; int type; int side; int angle; int have_angle; char road[160]; uint64_t serial; } man_t;
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static man_t g_man[MAXMAN];
/* Keep objects delivered since the previous guidance snapshot. A five-second
 * time window could admit the previous route's turn with the same index. */
static uint64_t g_serial, g_route_reset;
static uint64_t snapshot(void) {
    pthread_mutex_lock(&g_mu);
    uint64_t serial = g_serial;
    pthread_mutex_unlock(&g_mu);
    return serial;
}
static void route_changed_at(const char *why, uint64_t serial) {
    pthread_mutex_lock(&g_mu);
    if (serial > g_route_reset) g_route_reset = serial;
    pthread_mutex_unlock(&g_mu);
    logf_("route changed (%s): older maneuver details dropped", why);
}
/* A route count that conflicts with even one live cache entry cannot
 * safely rule out longer prefixes. Don't let a stale count select turn 1. */
static int man_lookup(int idx, int count, man_t *out) {
    int ok = 0;
    if (idx < 0) return 0;
    pthread_mutex_lock(&g_mu);
    if (idx > 0 && idx < 10 && count > 0) {
        for (int i = 0; i < MAXMAN; i++) {
            if (g_man[i].serial > g_route_reset && g_man[i].idx >= count) {
                pthread_mutex_unlock(&g_mu);
                return -1;
            }
        }
    }
    const man_t *e = &g_man[idx % MAXMAN];
    if (e->valid && e->idx == idx && e->serial > g_route_reset) { *out = *e; ok = 1; }
    pthread_mutex_unlock(&g_mu);
    return ok;
}

static void cache_maneuver(const obj_t *cur) {
    int idx = index_attr(cur, "Index");
    if (idx < 0) return;
    man_t m; memset(&m, 0, sizeof m);
    m.idx = idx;
    m.type = index_attr(cur, "ManeuverType");
    m.valid = m.type >= 0;
    m.side = geti(cur, "DrivingSide", 0);
    const char *ang = obj_get(cur, "JunctionElementExitAngle");
    m.have_angle = ang != NULL;
    m.angle = ang ? atoi(ang) : 0;
    if (m.angle > 32767) m.angle -= 65536;  /* published as unsigned 16-bit: 65446 = -90 */
    const char *r = obj_get(cur, "AfterManeuverRoadName");
    if (!r || !*r) r = obj_get(cur, "ManeuverDescription");
    snprintf(m.road, sizeof m.road, "%s", r ? r : "");
    pthread_mutex_lock(&g_mu);
    man_t *old = &g_man[idx % MAXMAN];
    int changed = old->serial <= g_route_reset || old->idx != idx || old->type != m.type ||
                  old->side != m.side || old->angle != m.angle || old->have_angle != m.have_angle ||
                  strcmp(old->road, m.road);
    m.serial = ++g_serial;
    *old = m;
    pthread_mutex_unlock(&g_mu);
    if (!changed) return;
    logf_("maneuver[%d] type=%d side=%d angle=%s road=%s", idx, m.type, m.side,
          ang ? ang : "-", m.road);
}

static void *man_thread(void *arg) {
    { sigset_t ss; sigemptyset(&ss); sigaddset(&ss, SIGALRM); pthread_sigmask(SIG_BLOCK, &ss, NULL); }
    (void)arg;
    static obj_t cur;
    static char buf[4096];
    for (;;) {
        int fd = open(PPS_MAN "?wait,delta", O_RDONLY);
        if (fd < 0) { sleep(1); continue; }
        cur.n = 0;                                  /* the first read returns the whole object */
        for (;;) {
            int n = read(fd, buf, sizeof buf - 1);
            if (n <= 0) break;
            buf[n] = 0;
            int ch = obj_apply(&cur, buf);
            /* the iPhone driver deleted the object (e.g. iPhone unplugged): this handle would
             * never see the new one, so open it again once it's back */
            if (ch < 0) {
                route_changed_at("maneuver object deleted", snapshot());
                break;
            }
            /* nothing changed: don't re-date the last maneuver (it would get past the
             * route-change cut-off as if it were new) */
            if (ch == 0) continue;
            cache_maneuver(&cur);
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
    /* Right turn onto "TEST ST" from 700 m to 0 (close-up view from 400 m), distance to
     * destination counting down, then the destination flag held at 0 m, then route ended. */
    logf_("demo for %d s", secs);
    send_status(1);
    sym_t r = map_maneuver(2, 1, 90, 1), f = map_maneuver(12, 1, 0, 0);
    time_t start = time(NULL), end = start + secs, last_road = 0;
    int arrived = 0, part2 = 0;
    while (time(NULL) < end) {
        int el = (int)(time(NULL) - start);
        if (el < 30) {                                   /* 700 -> 0 m in 30 s */
            int dist = 700 - el * 25; if (dist < 0) dist = 0;
            dist -= dist % 50;
            send_symbol(&r, dist, 1, dist, 1);
            if (time(NULL) - last_road >= 4) { send_road("TEST ST"); last_road = time(NULL); }
            send_dist_to_dest(300 - el, 1500 - el * 25);
        } else if (el < 45) {                            /* destination ahead 300 -> 0 m */
            if (!part2) { g_approach = 0; part2 = 1; }  /* (a slow send can skip second 30) */
            int dist = 300 - (el - 30) * 20; if (dist < 0) dist = 0;
            dist -= dist % 50;
            send_symbol(&f, dist, 1, dist, 1);
            if (time(NULL) - last_road >= 4) { send_road("TEST DEST"); last_road = time(NULL); }
            send_dist_to_dest(45 - el, dist);
        } else if (!arrived) {
            send_dist_to_dest(0, 0);
            send_dest("TEST DEST", 1500, 60);
            send_symbol(&f, 0, 1, 0, 1);
            arrived = 1; logf_("demo arrived");
        } else {
            send_symbol(&f, 0, 1, 0, 0);                    /* hold the flag at 0 m, as on a real trip */
        }
        proj_restore_due();
        sleep(1);
    }
    if (arrived) send_route_ended_native();
    send_status(0);
    if (g_restore_at) { g_restore_at = 0; proj_restore(); }
}

static void run_live(int secs) {
    logf_("live mode for %d s (0 = forever)", secs);
    pthread_t th; pthread_create(&th, NULL, man_thread, NULL);
    time_t end = secs ? time(NULL) + secs : 0;
    int active = 0, visible = 0, clearing = 0, minimum = 0;
    uint64_t previous = 0, stopped = 0;
    int cur_idx = -3, road_sent = 0, nc_logged = 0, lht = 1, last_arrive = 0, arrived_close = 0;
    char last_road[160] = "", last_list[160] = "";
    time_t last_sym = 0, last_txt = 0, last_dsec = 0, arrived_at = 0, trip_start = 0;
    uint64_t sent_d = (uint64_t)-1;
    double sent_disp = -1.0;
    int sent_gu = -1, sent_type = -1, sent_idx = -1;
    int sent_side = -1, sent_angle = 0, sent_have = 0, retry = 0;
    double last_sample = -1;
    time_t raw_off_since = 0;
    long trip_dist0 = -1; int arrival_sent = 0;
    static char last_dst_rc[160] = ""; int last_cnt = -1, last_state = -1;
    int last_phase = -1;
    int sp_idx = -1; uint64_t sp_d = 0; double sp_t = 0;
    while (!end || time(NULL) < end) {
        proj_restore_due();
        static obj_t g; g.n = 0;
        int ok = read_obj(PPS_GUID, &g) == 0;
        uint64_t before = snapshot();
        int state = ok ? geti(&g, "RouteGuidanceState", 0) : 0;
        time_t tnow = time(NULL);
        const char *change = NULL;
        if (ok) {
            const char *dn = obj_get(&g, "DestinationName");
            int cnt = index_attr(&g, "RouteGuidanceManeuverCount");
            if (dn && strcmp(dn, last_dst_rc)) {
                if (active && last_dst_rc[0]) change = "destination";
                snprintf(last_dst_rc, sizeof last_dst_rc, "%s", dn);
            }
            if (cnt >= 0 && cnt != last_cnt && active && last_cnt > 0) change = "maneuver count";
            if (cnt >= 0) last_cnt = cnt;
        }
        if (state != last_state) {
            logf_("Apple guidance state %d -> %d", last_state, state);
            if (active && (state == 3 || state == 5)) change = "recalculating";
            last_state = state;
        }
        int raw_want = ok && state != 0 && state != 2;
        int have_distance = geti(&g, "DistanceToNextManeuver", -1) >= 0;
        if (!raw_want) {
            if (!raw_off_since) { raw_off_since = tnow; stopped = previous; }
        } else if (raw_off_since) {
            route_changed_at("guidance resumed", stopped);
            raw_off_since = 0;
            minimum = 0;
        }
        /* A definite backward jump can also mark a reroute with unchanged
         * destination and count. A truncated prefix alone cannot prove one. */
        if (!change && raw_want && minimum > 0) {
            int probe = 0;
            int exact = current_index(&g, &probe);
            if (exact >= 0 && exact < minimum) change = "index reset";
        }
        if (change) {
            route_changed_at(change, previous);
            minimum = 0; cur_idx = -3; last_arrive = 0; sp_idx = -1; g_speed = 0;
        }
        previous = before;
        int want = raw_want && have_distance;
        /* Apple often never reports Arrived (e.g. stopping in a car park): treat "final maneuver
         * and within 30 m" as arrival too. Once arrived that way, stay arrived until 80 m away,
         * so GPS jitter while parked can't restart the guidance. */
        int rem = ok ? geti(&g, "DistanceRemaining", 99999) : 99999;
        int idx = -1;
        if (want) {
            if (arrived_at && !arrived_close) minimum = 0;
            idx = current_index(&g, &minimum);
        }
        int near_end = want && last_arrive && (arrived_close || (idx >= 0 && idx == cur_idx)) &&
                       rem <= (arrived_close ? 80 : 30);
        if (!near_end) arrived_close = 0;
        if (near_end) want = 0;
        if (active && ok && (state == 2 || near_end) && !arrived_at) {
            arrived_at = tnow; arrived_close = near_end; last_sym = 0;
            logf_("arrived (%s)", near_end ? "within 30 m of the destination" : "Apple says arrived");
            if (!arrival_sent) {
                const char *dst = obj_get(&g, "DestinationName");
                long trav = trip_dist0 > rem ? trip_dist0 - rem : 0;
                send_dist_to_dest(0, 0);
                send_dest(dst ? dst : "", (uint32_t)trav, (uint32_t)(trip_start ? tnow - trip_start : 0));
                arrival_sent = 1;
            }
        }
        if (want && arrived_at) {                        /* next leg, or driving on */
            arrived_at = 0;
            if (active) {
                /* it started while the destination flag was held, so the trip never went
                 * inactive: start the leg here as a new trip would start, or its arrival would
                 * send no destination details */
                logf_("next leg (destination flag was held)");
                last_arrive = 0;
                cur_idx = -3; road_sent = 0; nc_logged = 0; last_road[0] = 0;
                trip_start = tnow; trip_dist0 = geti(&g, "DistanceRemaining", -1); arrival_sent = 0;
            }
        }
        if (visible && want && !g_have_cp && tnow - g_cp_try >= 5) {
            /* the check at the start of the trip failed (e.g. the phone was still connecting) */
            g_cp_try = tnow;
            if ((g_have_cp = check_carplay_status())) proj_aa();
        }
        if (visible && want && g_have_cp && !g_proj_aa && tnow - g_proj_last >= 5) proj_aa();   /* next leg after a stop */
        int now_active = want;
        if (!want && active) {
            if (arrived_at && tnow - arrived_at < 15) {
                /* hold the destination flag at 0 m for 15 s (or until the next leg starts) */
                sym_t f = map_maneuver(12, lht, 0, 0);
                if (visible && tnow != last_sym && !send_symbol(&f, 0, 1, 0, last_sym == 0))
                    last_sym = tnow;
                now_active = 1;
            } else if (arrived_at) {
                send_route_ended_native();               /* as Ford nav does when the route ends */
                now_active = 0;
            } else if (raw_want || (raw_off_since && tnow - raw_off_since < 10)) {
                now_active = 1;                          /* keep trip bookkeeping through brief drop-outs */
            }
        }
        if (now_active != active) {
            logf_("trip state=%d -> %s", state, now_active ? "ACTIVE" : "INACTIVE");
            active = now_active;
            if (!active) minimum = 0;
            sp_idx = -1; g_speed = 0;
            cur_idx = -3; road_sent = 0; nc_logged = 0; last_road[0] = 0;
            /* (last_arrive is kept while inactive: it holds the arrival until 80 m away) */
            if (active) { trip_start = tnow; trip_dist0 = geti(&g, "DistanceRemaining", -1); arrival_sent = 0; last_arrive = 0; }
        }
        if (!want) idx = -1;
        const char *list = obj_get(&g, "RouteGuidanceManeuverCurrentList");
        if (!list) list = "-";
        int phase = geti(&g, "ManeuverState", -1);
        if (want && phase != last_phase) {
            logf_("maneuver state=%d list=%s distance=%d", phase, list, geti(&g, "DistanceToNextManeuver", -1));
            last_phase = phase;
        }
        if (want && strcmp(list, last_list)) {
            snprintf(last_list, sizeof last_list, "%s", list);
            nc_logged = 0;
        }
        man_t m;
        int lookup = man_lookup(idx, index_attr(&g, "RouteGuidanceManeuverCount"), &m);
        int known = lookup > 0;
        if (known && m.serial > previous) previous = m.serial;
        int hold = active && !want && arrived_at;
        if (!hold && (idx != cur_idx || (!known && visible))) {
            cur_idx = idx; g_approach = 0; road_sent = 0; nc_logged = 0;
            sent_idx = -1; retry = 0;
            if (want) last_arrive = 0;
        }
        /* INACTIVE (zero) clears the previous GAL instruction. Never reactivate
         * over a failed clear. A successful McSend is queue acceptance only. */
        if (visible && !known && !hold) {
            send_road("");
            clearing = 1; visible = 0; last_sym = 0;
        }
        if (clearing && !send_status(0)) clearing = 0;
        if (active && want) {
            time_t now = time(NULL);
            if (known && !clearing && !visible && !send_status(1)) visible = 1;
            if (known && visible) {
                uint64_t d = (uint64_t)geti(&g, "DistanceToNextManeuver", 0);
                /* speed: how fast the distance to the turn falls, measured between two of Apple's
                 * distance updates at least 2 s apart (sub-second clock); decays when standing still */
                {
                    double tn = now_s();
                    if (idx != sp_idx || d > sp_d) { sp_idx = idx; sp_d = d; sp_t = tn; }
                    else if (d < sp_d && tn - sp_t >= 2.0) {
                        double v = (double)(sp_d - d) / (tn - sp_t);
                        if (v < 60) g_speed = g_speed ? 0.6 * g_speed + 0.4 * v : v;
                        sp_d = d; sp_t = tn;
                    } else if (d == sp_d && tn - sp_t >= 5.0) {
                        g_speed *= 0.6; sp_t = tn;
                    }
                }
                const char *ds = obj_get(&g, "DistanceToNextManeuverDisplayStr");
                int gu = apple_units_to_google(geti(&g, "DistanceToNextManeuverDisplayUnits", 2));
                double disp = ds ? getdisp(ds) : (double)d;
                lht = (m.side == 1);
                int turn = idx != sent_idx || m.type != sent_type || m.side != sent_side ||
                           m.angle != sent_angle || m.have_angle != sent_have;
                int close = gu == 1 && !g_approach && d < approach_dist();
                int distance = d != sent_d || disp != sent_disp;
                int road = !road_sent || strcmp(m.road, last_road);
                int failed = 0;
                if (road || now - last_txt >= 4) {
                    if (!send_road(m.road)) {
                        snprintf(last_road, sizeof last_road, "%s", m.road);
                        road_sent = 1; last_txt = now;
                    } else if (road) failed = 1;
                    else last_txt = now; /* keep the periodic refresh cadence */
                }
                if (!failed && (turn || distance || gu != sent_gu || close || retry || now != last_sym)) {
                    sym_t s = map_maneuver(m.type, lht, m.angle, m.have_angle);
                    double tn = now_s();
                    int report = turn || close || retry || gu != sent_gu ||
                                 (distance && tn - last_sample >= 1.0);
                    if (turn) logf_("current maneuver %d type=%d side=%d angle=%d present=%d",
                                    idx, m.type, m.side, m.angle, m.have_angle);
                    retry = send_symbol(&s, d, gu, disp, report) != 0;
                    if (!retry) {
                        if (report) last_sample = tn;
                        last_sym = now; sent_idx = idx; sent_d = d; sent_disp = disp;
                        sent_gu = gu; sent_type = m.type; sent_side = m.side;
                        sent_angle = m.angle; sent_have = m.have_angle;
                    } else if (turn || road) failed = 1;
                }
                if (failed) {
                    /* Avoid mixing a new name with the previous turn or vice versa. */
                    send_road("");
                    clearing = send_status(0) != 0;
                    visible = 0; sent_idx = -1; road_sent = 0; last_arrive = 0;
                } else last_arrive = is_arrive_type(m.type);
            } else if (!known && !nc_logged) {
                logf_("guidance withheld: %s idx=%d list=%s count=%d minimum=%d",
                      lookup < 0 ? "inconsistent count" : idx == AMBIGUOUS ? "ambiguous" : idx < 0 ? "invalid list" : "missing maneuver",
                      idx, list, index_attr(&g, "RouteGuidanceManeuverCount"), minimum);
                nc_logged = 1;
            }
            if (now != last_dsec) {                      /* distance/time to destination, every second */
                send_dist_to_dest((uint32_t)geti(&g, "TimeRemainingToDestination", 0),
                                  (uint64_t)geti(&g, "DistanceRemaining", 0));
                last_dsec = now;
            }
        }
        usleep(active ? 100000 : 250000);
    }
    if (visible || clearing) send_status(0);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: %s <logfile|-> [--demo N] [--run N]\n", argv[0]); return 1; }
    if (strcmp(argv[1], "-")) { g_log = fopen(argv[1], "a"); g_logpath = argv[1]; }
    { const char *e = getenv("CPNAV_ARRIVE_AA"); g_arrive_aa = e && *e == '1'; }
    logf_("cpnav start (CarPlay cluster bridge " CPNAV_VERSION ")");
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--demo") && i + 1 < argc) run_demo(atoi(argv[++i]));
        else if (!strcmp(argv[i], "--run") && i + 1 < argc) run_live(atoi(argv[++i]));
    }
    logf_("cpnav exit");
    return 0;
}
