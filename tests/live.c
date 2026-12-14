/* Run the live loop on a deterministic clock. Feed actual PPS text and
 * observe the messages handed to McSend. No QNX or Ford libraries needed. */
#include <assert.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <string.h>

static long ms;
static int poll_no;
static char guidance[1024];
static void (*feed)(int);
static time_t test_time(time_t *out) {
    time_t t = 1000 + ms/1000;
    if (out) *out = t;
    return t;
}
static int test_clock(clockid_t id, struct timespec *ts) {
    (void)id;
    ts->tv_sec = ms/1000;
    ts->tv_nsec = ms%1000 * 1000000;
    return 0;
}
static int test_sleep(unsigned us) {
    assert(us == 100000 || us == 250000);
    ms += us/1000;
    poll_no++;
    return 0;
}
static int test_open(const char *path, int flags, ...) {
    assert(flags == O_RDONLY && strstr(path, "/guidance"));
    feed(poll_no);
    return 42;
}
static ssize_t test_read(int fd, void *buf, size_t size) {
    assert(fd == 42 && strlen(guidance) < size);
    strcpy(buf, guidance);
    return strlen(guidance);
}
static int test_close(int fd) { assert(fd == 42); return 0; }
static int test_create(pthread_t *t, const pthread_attr_t *a, void *(*fn)(void *), void *arg) {
    (void)t; (void)a; (void)fn; (void)arg;
    return 0;
}
#define main cpnav_main
#define time test_time
#define clock_gettime test_clock
#define usleep test_sleep
#define open test_open
#define read test_read
#define close test_close
#define pthread_create test_create
#include "../src/cpnav.c"
#undef main
#undef open
#undef read
#undef close

static int on, starts, stops, roads, symbols, dest, dist, ended, failed, fail_id;
static uint8_t sym[MSG_LEN];
static char street[256];
static uint64_t remaining;
static unsigned seconds;
void *McOpenSender(const char *name) { return (void *)name; }
int McClose(void *h) { (void)h; return 0; }
int McSend(void *h, const char *src, unsigned cmd, unsigned len, const void *data) {
    (void)h; (void)src;
    const uint8_t *p = data;
    int id = get32(p);
    if (cmd == 0x5002) {
        assert(len == NAV_LEN);
        if (id == 0x500f) {
            dist++; seconds = get32(p+8); memcpy(&remaining, p+16, 8);
        } else { assert(id == 0x500b); ended++; }
        return 0;
    }
    assert(cmd == CMD_GAL_NAV && len == MSG_LEN);
    if (id == fail_id) { failed++; fail_id = 0; return -7; }
    switch (id) {
    case 0x500b:
        on = p[8];
        if (on) starts++; else stops++;
        break;
    case 0x5009: assert(on); symbols++; memcpy(sym, p, sizeof sym); break;
    case 0x500a: assert(on); roads++; strcpy(street, (const char *)p+8); break;
    case 0x5007: dest++; break;
    default: assert(0);
    }
    return 0;
}
static void route(int state, int count, const char *list, int d, int rem, const char *dst) {
    snprintf(guidance, sizeof guidance, "@guidance\nRouteGuidanceState:n:%d\n"
             "RouteGuidanceManeuverCount:n:%d\nRouteGuidanceManeuverCurrentList:json:%s\n"
             "DistanceToNextManeuver:n:%d\nDistanceRemaining:n:%d\n"
             "TimeRemainingToDestination:n:321\nDestinationName::%s\n",
             state, count, list, d, rem, dst);
}
static void turn(int idx, int type, int side, const char *angle, const char *road) {
    obj_t o = {0};
    char text[512];
    snprintf(text, sizeof text, "@guidance_maneuver\nIndex:n:%d\nManeuverType:n:%d\n"
             "DrivingSide:n:%d\nAfterManeuverRoadName::%s\n", idx, type, side, road);
    assert(obj_apply(&o, text) == 4);
    if (angle) obj_set(&o, "JunctionElementExitAngle", angle);
    cache_maneuver(&o);
}
static void run(void (*scenario)(int), int duration) {
    assert(!on);
    starts = stops = roads = symbols = dest = dist = ended = failed = poll_no = ms = 0;
    memset(g_man, 0, sizeof g_man);
    feed = scenario;
    run_live(duration);
    assert(!on && !fail_id);
}
static void ambiguity(int n) {
    switch (n) {
    case 0:
        turn(1,1,0,NULL,"Wrong"); turn(9,2,0,NULL,"Nine"); turn(10,1,0,NULL,"Ten");
        route(1,35,"[9,1]",600,5000,"A"); break;
    case 1:
        assert(on && symbols == 1 && !strcmp(street,"Nine"));
        route(1,35,"[1,1]",700,4900,"A"); fail_id = 0x500b; break;
    case 2: assert(failed && !*street); break;
    case 3:
        assert(!on && stops == 1 && symbols == 1);
        route(1,35,"[12,13]",50,4800,"A"); break;
    case 4: assert(!on); turn(12,1,0,NULL,"Twelve"); break;
    case 5:
        assert(on && symbols == 2 && !strcmp(street,"Twelve"));
        route(1,35,"[2]",90,4500,"A"); break;
    case 6:
        assert(!on); route(1,35,"[23]",90,4200,"A"); turn(23,2,0,NULL,"23"); break;
    case 7:
        assert(on && !strcmp(street,"23"));
        route(3,35,"[0]",90,4200,"A"); break;
    case 8: assert(!on); turn(0,1,0,NULL,"Reroute"); break;
    case 9: assert(on && !strcmp(street,"Reroute")); route(1,35,"[0]",90,4200,"B"); break;
    case 10: assert(!on); break;
    }
}
static void latency(int n) {
    switch (n) {
    case 0:
        route(1,4,"[0]",400,900,"X"); turn(0,30,0,"65438","A"); break;
    case 1:
        assert(seconds == 321 && remaining == 900 && sym[0x29] == 5 && sym[0x15] == 0x40);
        turn(0,30,1,"65438","A"); break;
    case 2: assert(symbols == 2 && sym[0x24] == 1); turn(0,30,1,"180","A"); break;
    case 3: assert(sym[0x15] == 0xa0); turn(0,30,1,NULL,"A"); break;
    case 4: assert(sym[0x15] == 0); route(1,4,"[0]",399,899,"X"); fail_id = 0x5009; break;
    case 5: assert(failed == 1 && symbols == 4); break;
    case 6: assert(symbols == 5 && sym[0x29] == 4); route(1,4,"[0]",401,900,"X"); break;
    case 7: assert(sym[0x29] == 4); strcat(guidance,"DistanceToNextManeuverDisplayUnits:n:1\nDistanceToNextManeuverDisplayStr::1,3\n"); break;
    case 8: assert(sym[0x28] && sym[0x29] == 3 && sym[0x2a] == 13);
        strcat(guidance,"DistanceToNextManeuverDisplayStr::1,4\n"); break;
    case 9: assert(sym[0x2a] == 14 && dist == 1 && roads == 1); break;
    case 10:
        turn(1,8,0,NULL,"Ramp"); route(1,4,"[1]",500,890,"X"); fail_id = 0x500a; break;
    case 11: assert(!on && failed == 2); break;
    case 12: assert(on && !strcmp(street,"Ramp") && sym[0x1d] == 10);
        turn(1,13,0,NULL,"Fork"); fail_id = 0x5009; break;
    case 13: assert(!on && failed == 3); break;
    case 14: assert(on && sym[0x1d] == 9 && !strcmp(street,"Fork")); break;
    }
}
static void cold(int n) {
    switch (n) {
    case 0: turn(4,2,0,NULL,"Later"); route(1,5,"[0]",100,800,"X"); break;
    case 10: assert(!starts && !symbols); turn(0,1,0,NULL,"Early"); fail_id = 0x500b; break;
    case 11: assert(!on); break;
    case 12: assert(on && !strcmp(street,"Early")); guidance[0] = 0; break;
    case 13: assert(!on && !*street); break;
    case 120: route(1,5,"[0]",100,800,"X"); break;
    case 121: assert(!on); turn(0,2,0,NULL,"Replug"); break;
    case 122: assert(on && !strcmp(street,"Replug")); route(0,5,"[]",0,0,"X"); break;
    case 123: assert(!on); break;
    }
}
static void legs(int n) {
    if (!n) { turn(0,12,0,NULL,"Stop"); route(1,1,"[0]",40,40,"Stop"); }
    if (n == 1) route(2,1,"[]",0,0,"Stop");
    if (n == 2) {
        assert(dest == 1 && !remaining && !seconds);
        turn(0,24,1,NULL,"Final"); route(1,1,"[0]",200,200,"Final");
    }
    if (n == 3) { assert(starts == 1 && !stops && !strcmp(street,"Final")); route(1,1,"[0]",20,20,"Final"); }
    if (n == 4) { assert(dest == 2 && !remaining); route(1,1,"[0]",50,50,"Final"); }
    if (n == 151) assert(!on && ended == 1 && dest == 2);
}
static void constant(int n) {
    if (!n) { turn(0,2,1,NULL,"Steady"); route(1,3,"[0]",500,900,"X"); }
}
int main(int argc, char **argv) {
    assert(argc == 2);
    unsetenv("CPNAV_PS_PID");
    g_logpath = argv[1]; g_log = fopen(g_logpath,"a"); assert(g_log);
    run(ambiguity, 2);
    run(latency, 2);
    run(cold, 16);
    run(legs, 18);
    run(constant, 3600);
    assert(poll_no == 36000 && symbols == 3600 && roads == 900 && dist == 3600);
    assert(ftell(g_log) < 100000);
    for (int i = 0; i < 40000; i++) logf_("rotation test %d ABCDEFGHIJKLMNOPQRSTUVWXYZ", i);
    assert(ftell(g_log) < 500000);
    fclose(g_log); g_log = NULL;
    logf_("logging disabled");
    puts("live PPS simulations OK");
}
