// Desktop test harness for KidYin.h (clean-room YIN).
// Compiles the firmware header with a host g++ and runs it on synthetic
// signals. This does NOT prove on-device behaviour, but it catches
// algorithm bugs (wrong period, octave errors, false positives on noise)
// before the code ever reaches a Daisy Seed.
// Compile: g++ -O2 -std=c++14 -I../code/src test_yin.cpp -o test_yin -lm  (run from firmware/chompi-kid/tests/)
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <vector>
#include "KidYin.h"

using namespace chompi;

static const float SR = 48000.f;

// Build a stereo int16 buffer (seconds long) from a mono float generator.
typedef float (*GenFn)(float t, void* ctx);
static std::vector<int16_t> MakeStereo(float seconds, GenFn gen, void* ctx)
{
    const size_t frames = (size_t)(seconds * SR);
    std::vector<int16_t> buf(frames * 2);
    for(size_t i = 0; i < frames; i++)
    {
        const float t = (float)i / SR;
        float s = gen(t, ctx);
        if(s > 1.f) s = 1.f;
        if(s < -1.f) s = -1.f;
        const int16_t v = (int16_t)(s * 32767.f);
        buf[i * 2] = v;
        buf[i * 2 + 1] = v;
    }
    return buf;
}

static float GenSine(float t, void* ctx)
{
    const float f = *(float*)ctx;
    return 0.8f * sinf(2.f * (float)M_PI * f * t);
}
struct ChordCtx { float f1, f2; };
static float GenChord(float t, void* ctx)
{
    ChordCtx* c = (ChordCtx*)ctx;
    return 0.5f * sinf(2.f * (float)M_PI * c->f1 * t)
         + 0.5f * sinf(2.f * (float)M_PI * c->f2 * t);
}
static float GenNoise(float t, void* ctx)
{
    (void)t; (void)ctx;
    return ((float)rand() / (float)RAND_MAX) * 2.f - 1.f;
}
static float GenSilence(float t, void* ctx)
{
    (void)t; (void)ctx;
    return 0.f;
}
// Decaying pluck: sine with exponential decay (like a ukulele note).
struct PluckCtx { float f; float decay; };
static float GenPluck(float t, void* ctx)
{
    PluckCtx* c = (PluckCtx*)ctx;
    return 0.8f * sinf(2.f * (float)M_PI * c->f * t) * expf(-c->decay * t);
}
// Sawtooth (fundamental + harmonics) — a harmonically rich real note.
static float GenSaw(float t, void* ctx)
{
    const float f = *(float*)ctx;
    float s = 0.f;
    for(int h = 1; h <= 8; h++)
        s += sinf(2.f * (float)M_PI * f * h * t) / (float)h;
    return 0.5f * s;
}

// Dec 3 harder cases ("fix the yin tuner").
// A note whose 2nd harmonic carries the energy (voice / low note, small mic).
static float GenWeakFund(float t, void* ctx)
{
    const float f = *(float*)ctx;
    const float w = 2.f * (float)M_PI * f * t;
    return 0.2f * (.05f * sinf(w) + sinf(2.f * w) + .8f * sinf(3.f * w) + .6f * sinf(4.f * w));
}
// A sung note that scoops up 100 cents into pitch over 0.3 s, with vibrato.
static float GenScoop(float t, void* ctx)
{
    const float f = *(float*)ctx;
    // phase of a pitch rising linearly in cents: integrate numerically-free
    // by using the closed form of a short glide (small enough to treat as
    // linear in frequency).
    const float T = 0.3f, f0 = f * powf(2.f, -100.f / 1200.f);
    float ph;
    if(t < T) ph = 2.f * (float)M_PI * (f0 * t + 0.5f * (f - f0) * t * t / T);
    else ph = 2.f * (float)M_PI * (f0 * T + 0.5f * (f - f0) * T + f * (t - T));
    ph -= (0.006f * f / 5.5f) * cosf(2.f * (float)M_PI * 5.5f * t);
    float s = 0.f;
    const float a[] = {1.f, .7f, .5f, .3f, .2f};
    for(int h = 1; h <= 5; h++) s += a[h - 1] * sinf(h * ph);
    return 0.2f * s;
}

static int failures = 0;
static void Check(const char* name, KidYinResult r, bool expect_pitch,
                  float expect_freq, float tol_cents)
{
    printf("%-28s has_pitch=%d freq=%7.2f cents=%+6.1f conf=%.2f  ",
           name, (int)r.has_pitch, r.freq_hz, r.cents, r.confidence);
    bool ok = true;
    if(expect_pitch)
    {
        if(!r.has_pitch)
        {
            ok = false;
            printf("FAIL (expected a pitch)\n");
        }
        else
        {
            const float cents = 1200.f * log2f(r.freq_hz / expect_freq);
            if(fabsf(cents) > tol_cents)
            {
                ok = false;
                printf("FAIL (off by %.1f cents, want %.1f Hz)\n", cents, expect_freq);
            }
            else
                printf("OK (%.1f cents off)\n", cents);
        }
    }
    else
    {
        if(r.has_pitch)
        {
            ok = false;
            printf("FAIL (expected NO pitch, got %.1f Hz)\n", r.freq_hz);
        }
        else
            printf("OK (no pitch, as expected)\n");
    }
    if(!ok)
        failures++;
}

int main()
{
    float scratch_win[kYinWindow];
    float scratch_cmnd[kYinCmndSize];
    srand(12345);

    // 1. Clean sine A4 440 Hz — expect 440 Hz.
    {
        float f = 440.f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 440 (A4)", r, true, 440.f, 10.f);
    }
    // 2. Clean sine C4 261.63 Hz.
    {
        float f = 261.63f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 261.63 (C4)", r, true, 261.63f, 10.f);
    }
    // 3. Clean sine E4 329.63 Hz.
    {
        float f = 329.63f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 329.63 (E4)", r, true, 329.63f, 10.f);
    }
    // 4. Flat A4: 428 Hz (-47 cents from 440). Expect freq ~428 and
    //    cents ~-47. The check below applies the detected offset as a
    //    speed factor and expects it to land on 440 — that only validates
    //    the detected offset; the firmware does NOT correct playback
    //    (no auto-tuning).
    {
        float f = 428.f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 428 (flat A4)", r, true, 428.f, 10.f);
        if(r.has_pitch)
        {
            const float corr = powf(2.f, -r.cents / 1200.f);
            printf("%-28s offset x%.4f -> %.1f Hz (want 440)\n",
                   "  (offset check)", corr, r.freq_hz * corr);
            if(fabsf(r.freq_hz * corr - 440.f) > 2.f)
            {
                failures++;
                printf("  FAIL: detected offset does not land on 440\n");
            }
        }
    }
    // 5. Sharp C4: 277 Hz (+100 cents from C4 261.63, i.e. C#4). Expect ~277.
    {
        float f = 277.18f; // C#4
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 277.18 (C#4)", r, true, 277.18f, 10.f);
    }
    // 6. Low note: 130.81 Hz (C3).
    {
        float f = 130.81f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 130.81 (C3)", r, true, 130.81f, 10.f);
    }
    // 7. High note: 880 Hz (A5).
    {
        float f = 880.f;
        auto buf = MakeStereo(2.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 880 (A5)", r, true, 880.f, 10.f);
    }
    // 8. Decaying pluck at 440 Hz (ukulele-like) — expect 440 Hz.
    {
        PluckCtx c = {440.f, 2.0f};
        auto buf = MakeStereo(2.0f, GenPluck, &c);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("pluck 440 decay 2/s", r, true, 440.f, 15.f);
    }
    // 9. White noise — expect NO pitch.
    {
        auto buf = MakeStereo(2.0f, GenNoise, nullptr);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("white noise", r, false, 0.f, 0.f);
    }
    // 10. Silence — expect NO pitch.
    {
        auto buf = MakeStereo(2.0f, GenSilence, nullptr);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("silence", r, false, 0.f, 0.f);
    }
    // 11. Chord C4+E4 (261.63 + 329.63) — polyphonic; expect NO pitch
    //     (or at worst one of the two notes, but the gate should reject).
    //     We assert no pitch: a chord must not get a spurious pitch.
    {
        ChordCtx c = {261.63f, 329.63f};
        auto buf = MakeStereo(2.0f, GenChord, &c);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("chord C4+E4", r, false, 0.f, 0.f);
    }
    // 12. Short recording (0.3 s sine 440) — windows must fit; expect 440.
    {
        float f = 440.f;
        auto buf = MakeStereo(0.3f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 440, 0.3 s", r, true, 440.f, 15.f);
    }
    // 13. Very short recording (0.1 s sine 440) — too short for 3
    //     windows; expect NO pitch (safe fallback, not a guess).
    {
        float f = 440.f;
        auto buf = MakeStereo(0.1f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sine 440, 0.1 s", r, false, 0.f, 0.f);
    }
    // 14. C major triad (C4+E4+G4) — polyphonic; expect NO pitch.
    {
        // Three sines mixed: reuse GenChord twice via a sum is awkward,
        // so build it inline here.
        const size_t frames = (size_t)(2.0f * SR);
        std::vector<int16_t> buf(frames * 2);
        for(size_t i = 0; i < frames; i++)
        {
            const float t = (float)i / SR;
            float s = 0.33f * sinf(2.f * (float)M_PI * 261.63f * t)
                    + 0.33f * sinf(2.f * (float)M_PI * 329.63f * t)
                    + 0.33f * sinf(2.f * (float)M_PI * 392.00f * t);
            const int16_t v = (int16_t)(s * 32767.f);
            buf[i * 2] = v;
            buf[i * 2 + 1] = v;
        }
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("chord C+E+G triad", r, false, 0.f, 0.f);
    }
    // 15. Sawtooth at 440 Hz (harmonically rich real note) — the
    //     fundamental gate must NOT reject a real note with harmonics.
    {
        float f = 440.f;
        auto buf = MakeStereo(2.0f, GenSaw, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("sawtooth 440", r, true, 440.f, 15.f);
    }
    // Dec 3: weak fundamental (used to get no pitch at all).
    {
        float f = 130.81f;
        auto buf = MakeStereo(1.5f, GenWeakFund, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("weak fundamental C3", r, true, 130.81f, 10.f);
    }
    // Dec 3: a scooped sung note reads its steady pitch, not the scoop
    // (it read -35 cents when only the first ~0.2 s was analysed).
    {
        float f = 220.f;
        auto buf = MakeStereo(1.5f, GenScoop, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("scooped sung A3", r, true, 220.f, 10.f);
    }
    // Dec 3: a high whistle (above the old 2 kHz limit), to the cent.
    {
        float f = 2349.32f; // D7
        auto buf = MakeStereo(1.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("whistle D7 2349 Hz", r, true, 2349.32f, 5.f);
    }
    {
        float f = 1318.51f; // E6: high notes stay precise
        auto buf = MakeStereo(1.0f, GenSine, &f);
        KidYinResult r = KidYinDetect(buf.data(), buf.size() / 2, SR,
                                      0.f, 1.f, scratch_win, scratch_cmnd);
        Check("high note E6 1319 Hz", r, true, 1318.51f, 5.f);
    }

    printf("\n%s: %d failure(s)\n", failures == 0 ? "PASS" : "FAIL", failures);
    return failures == 0 ? 0 : 1;
}
