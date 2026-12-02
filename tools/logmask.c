/* logmask: turn VS_ClusterProxyServer's NS log zones on/off by writing its
 * g_PasLogParams control mask (16 words at +0x2f14) through /proc/<pid>/as.
 * usage: logmask <pid> on <savefile>   - saves current mask, sets all zones
 *        logmask <pid> restore <savefile>
 *        logmask <pid> show                                               */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdint.h>
#define MASK_ADDR (0x17f258 + 0x2f14)   /* VS_ClusterProxyServer, this unit's build */
#define MASK_LEN  64
#define METH_ADDR 0x17f258          /* g_PasLogParams byte 0: log method bits (1 stdout, 2 paslog queue, 4 slog) */
static int rw(int fd, int wr, uint8_t *b) {
    if (lseek(fd, MASK_ADDR, SEEK_SET) != MASK_ADDR) return -1;
    return (wr ? write(fd, b, MASK_LEN) : read(fd, b, MASK_LEN)) == MASK_LEN ? 0 : -1;
}
static int rwb(int fd, int wr, uint8_t *b) {
    if (lseek(fd, METH_ADDR, SEEK_SET) != METH_ADDR) return -1;
    return (wr ? write(fd, b, 1) : read(fd, b, 1)) == 1 ? 0 : -1;
}
static void dump(const char *t, const uint8_t *b) {
    printf("%s:", t);
    for (int i = 0; i < MASK_LEN; i += 4) { uint32_t w; memcpy(&w, b + i, 4); printf(" %08x", w); }
    printf("\n");
}
int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage\n"); return 2; }
    char p[64]; snprintf(p, sizeof p, "/proc/%s/as", argv[1]);
    int fd = open(p, O_RDWR);
    if (fd < 0) { perror(p); return 1; }
    uint8_t cur[MASK_LEN];
    if (rw(fd, 0, cur)) { perror("read"); return 1; }
    uint8_t meth;
    if (rwb(fd, 0, &meth)) { perror("read method"); return 1; }
    dump("current", cur); printf("method: %02x\n", meth);
    if (!strcmp(argv[2], "show")) return 0;
    if (argc < 4) return 2;
    if (!strcmp(argv[2], "on")) {
        FILE *f = fopen(argv[3], "rb");
        if (!f) {                              /* save original only once */
            f = fopen(argv[3], "wb"); if (!f) { perror("save"); return 1; }
            fwrite(cur, 1, MASK_LEN, f); fwrite(&meth, 1, 1, f); fclose(f);
        } else fclose(f);
        uint8_t on[MASK_LEN]; memset(on, 0xff, sizeof on);
        if (rw(fd, 1, on)) { perror("write"); return 1; }
        uint8_t m2 = meth | 4;                 /* also copy every line into the system log */
        if (rwb(fd, 1, &m2)) { perror("write method"); return 1; }
    } else if (!strcmp(argv[2], "restore")) {
        uint8_t old[MASK_LEN + 1]; FILE *f = fopen(argv[3], "rb");
        if (!f || fread(old, 1, MASK_LEN + 1, f) != MASK_LEN + 1) { if (f) fclose(f); fprintf(stderr, "no save file\n"); return 1; }
        fclose(f);
        if (rw(fd, 1, old)) { perror("write"); return 1; }
        if (rwb(fd, 1, old + MASK_LEN)) { perror("write method"); return 1; }
    } else return 2;
    if (rw(fd, 0, cur) || rwb(fd, 0, &meth)) { perror("reread"); return 1; }
    dump("now", cur); printf("method: %02x\n", meth);
    return 0;
}
