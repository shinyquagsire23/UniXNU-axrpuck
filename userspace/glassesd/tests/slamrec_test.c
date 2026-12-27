// Host test of slamrec.h: a made-up head that is bumped once at 31 s and makes quick turns from 80 s on; sends to stdout for slamrec.py (build.sh).
#define SLAMREC_PAUSE 0
#include "../slamrec.h"
static int waited;
static void tell(const char *line) {printf("GLS %s\n", line); waited += strstr(line, "too few") != NULL;}
int main(void) {
    static struct SlamRec r = {.on = 1, .say = tell};
    const float q[4] = {0, 0, 0, 1}, accel[3] = {0, 9.8f, 0};
    for (uint64_t n = 1; n < 130000 && r.on != 3; ++n) {
        const int quick = n < 100 || (n > 31000 && n < 31300) || (n > 80000 && n / 500 % 6 == 0);   // the one right after the start does not count
        const float gyro[3] = {0, quick ? 3.f : 0.2f, 0};
        if (n % 33 == 0) slamrec_picture(&r, n * 1000000, n * 1000000 + 5, q);
        if (n % 33 == 5) {struct SlamRecResult x = {.type = 'R', .ns = n * 1000000, .fit = 1}; slamrec_add(&r, &x, sizeof x);}
        slamrec_sample(&r, n * 1000000, gyro, accel);
    }
    if (r.on != 3 || waited != 1 || r.start < 80000000000ull || r.start > 84000000000ull || r.turns < 10) return 1;
    for (int n = 0; n < 1000 && !__atomic_load_n(&r.sent, __ATOMIC_ACQUIRE); ++n) usleep(10000);
    return !r.sent;
}
