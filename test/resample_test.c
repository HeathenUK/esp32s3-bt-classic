/* SPDX-License-Identifier: MIT */
/* Compare each mono and stereo rate conversion with a double-precision reference.
 * Splitting the input at random positions must preserve the samples and the frame count. */
#include "resample.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum { N = 20000 };
static int16_t in[N * 2], one[N * 8 * 2], pieces[N * 8 * 2];

static uint32_t gcd(uint32_t a, uint32_t b) {
    while (b) {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

/* The reference: the box average (down) or linear interpolation (up) of the
 * input, in double. */
static double reference(uint32_t ih, uint32_t oh, unsigned ch, unsigned k, unsigned c) {
    uint32_t g = gcd(ih, oh), I = ih / g, O = oh / g;
    if (I == O)
        return in[k * ch + (ch == 2 ? c : 0)];
    if (O < I) { /* output k covers units [k*I, (k+1)*I) */
        double sum = 0;
        uint64_t a = (uint64_t)k * I, b = a + I;
        for (uint64_t j = a / O; j * O < b; j++) {
            uint64_t s = j * O > a ? j * O : a, e = (j + 1) * O < b ? (j + 1) * O : b;
            sum += (double)in[j * ch + (ch == 2 ? c : 0)] * (double)(e - s);
        }
        return sum / I;
    }
    /* up: output k sits at unit k*I, between input j and j+1 (one frame behind:
     * the first output repeats input 0). */
    uint64_t t = (uint64_t)k * I;
    uint64_t j = t / O;
    double f = (double)(t - j * O) / O;
    double x0 = j == 0 ? in[c * (ch == 2)] : in[(j - 1) * ch + (ch == 2 ? c : 0)];
    double x1 = in[j * ch + (ch == 2 ? c : 0)];
    return x0 + (x1 - x0) * f;
}

int main(void) {
    static const uint32_t ins[] = {8000, 11025, 16000, 22050, 24000, 32000, 44100, 48000};
    static const uint32_t outs[] = {16000, 32000, 44100, 48000};
    int fails = 0;
    srand(1);
    for (unsigned ii = 0; ii < sizeof ins / sizeof *ins; ii++)
        for (unsigned oi = 0; oi < sizeof outs / sizeof *outs; oi++)
            for (unsigned ch = 1; ch <= 2; ch++) {
                uint32_t ih = ins[ii], oh = outs[oi];
                for (unsigned i = 0; i < N * ch; i++) /* a sweep plus noise, near full scale */
                    in[i] = (int16_t)(26000 * sin(i * (0.001 + i * 1e-7)) + (rand() % 13000) - 6500);
                s3bt_resampler_t a, b;
                if (!s3bt_rs_init(&a, ih, ch, oh) || !s3bt_rs_init(&b, ih, ch, oh)) {
                    puts("init");
                    return 1;
                }
                unsigned used = N;
                unsigned made = s3bt_rs_run(&a, in, &used, one, N * 8);
                /* the same in random pieces */
                unsigned at = 0, got = 0;
                while (at < N) {
                    unsigned n = 1 + rand() % 700, cap = 1 + rand() % 300;
                    if (n > N - at)
                        n = N - at;
                    unsigned u = n;
                    got += s3bt_rs_run(&b, in + at * ch, &u, pieces + got * 2, cap);
                    at += u;
                }
                double worst = 0;
                for (unsigned k = 0; k < made && k < got; k++)
                    for (unsigned c = 0; c < 2; c++) {
                        if (one[2 * k + c] != pieces[2 * k + c]) {
                            fails++;
                            printf("piece mismatch %u->%u ch%u at %u\n", ih, oh, ch, k);
                            goto next;
                        }
                        double e = fabs(one[2 * k + c] - reference(ih, oh, ch, k, c));
                        if (e > worst)
                            worst = e;
                    }
                {
                    /* expected output count: down floor(N*O/I); up ceil(N*O/I) */
                    uint32_t g = gcd(ih, oh), I = ih / g, O = oh / g;
                    unsigned want = O < I   ? (unsigned)((uint64_t)N * O / I)
                                    : O > I ? (unsigned)(((uint64_t)N * O + I - 1) / I)
                                            : N;
                    /* down: rounded average (0.5) plus reciprocal error; up: Q15 weight */
                    if (made != got || made != want || worst > (O > I ? 2.0 : 1.0) || used != N) {
                        fails++;
                        printf("FAIL %5u -> %5u ch%u made %u pieces %u want %u worst %.2f\n", ih, oh, ch,
                               made, got, want, worst);
                    } else
                        printf("ok   %5u -> %5u ch%u frames %u worst error %.2f LSB\n", ih, oh, ch, made,
                               worst);
                }
            next:;
            }
    /* bounds: full-scale constant input stays in range */
    for (unsigned i = 0; i < N * 2; i++)
        in[i] = (i / 300) & 1 ? 32767 : -32768;
    s3bt_resampler_t r;
    s3bt_rs_init(&r, 44100, 2, 16000);
    unsigned u = N, m = s3bt_rs_run(&r, in, &u, one, N * 8);
    for (unsigned k = 0; k < m * 2; k++)
        if (one[k] > 32767 || one[k] < -32768)
            fails++;
    if (s3bt_rs_init(&r, 3000, 2, 44100) || s3bt_rs_init(&r, 44100, 3, 48000)) {
        puts("range check");
        fails++;
    }
    printf("%s\n", fails ? "FAILED" : "all passed");
    return fails != 0;
}
