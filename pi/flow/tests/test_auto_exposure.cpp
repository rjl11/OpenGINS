// Tests for the exposure control (src/auto_exposure.hpp) on a simulated
// camera. Exit code 0 when everything passes.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>

#include "auto_exposure.hpp"

static int g_fails = 0;

#define CHECK(c)                                                     \
    do {                                                             \
        if (!(c)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            g_fails++;                                               \
        }                                                            \
    } while (0)

struct Sim {
    flow::AutoExposure ae;
    double             light;  // grey level per us of exposure at gain 1
    int                us = 2000;
    float              gain = 4;
    int                changes = 0;
    int64_t            t = 0;
    double             mean = 0;
    struct Set {
        int   us;
        float gain;
    };
    std::deque<Set> queue;  // new values show 9 frames later

    Sim(const flow::AutoExposureParams& p, double l) : ae(p), light(l), queue(9, Set{2000, 4}) {}
    void run(int frames)
    {
        for (int i = 0; i < frames; i++, t += 10'000'000) {
            const Set now = queue.front();
            queue.pop_front();
            queue.push_back({us, gain});
            const double raw = light * now.us * static_cast<double>(now.gain);
            mean = std::min(raw, 255.0);
            // Pixels spread evenly from 0.5 to 1.5 times the mean.
            const double white = 100.0 * std::clamp(1.5 - flow::AutoExposure::kWhite / raw, 0.0, 1.0);
            if (!ae.due(t)) continue;
            int   u = 0;
            float g = 0;
            if (ae.update(t, mean, white, now.us, now.gain, &u, &g)) {
                us = u;
                gain = g;
                changes++;
                CHECK(u >= 30 && u <= 2000 && g >= 1.0f && g <= 15.9f);
                CHECK(g == 1.0f || u == 2000);  // gain only at the longest exposure
            }
        }
    }
};

int main()
{
    const flow::AutoExposureParams p;
    // Full sun to dusk: settles within 2 s, then leaves it alone.
    for (double light : {1.0, 0.2, 0.05, 0.0125, 0.005}) {
        Sim s(p, light);
        s.run(200);
        CHECK(s.mean > p.target / p.dead_band - 1 && s.mean < p.target * p.dead_band + 1);
        const int n = s.changes;
        s.run(1000);
        CHECK(s.changes == n);
    }
    // Shade to sun, 10 times brighter, and back.
    Sim s(p, 0.05);
    s.run(200);
    s.light = 0.5;
    s.run(200);
    CHECK(s.mean < 130 && s.gain == 1.0f);
    s.light = 0.05;
    s.run(200);
    CHECK(s.mean > 75);
    // Night: at both limits, and no endless changes.
    Sim d(p, 0.0001);
    d.run(300);
    CHECK(d.us == 2000 && d.gain > 15.8f);
    const int n = d.changes;
    d.run(500);
    CHECK(d.changes == n);
    // Too much white wins over a dark mean; a little white only stops it from
    // getting brighter.
    flow::AutoExposure a(p);
    int                us = 0;
    float              g = 0;
    CHECK(a.update(0, 50, 10, 1000, 1, &us, &g) && us == 700);
    CHECK(!a.update(0, 50, 3, 1000, 1, &us, &g));
    CHECK(a.update(0, 50, 0, 1000, 1, &us, &g) && us == 2000 && g == 1.0f);
    std::printf(g_fails ? "test_auto_exposure: %d FAILED\n" : "test_auto_exposure: OK\n", g_fails);
    return g_fails ? 1 : 0;
}
