/** @file KidYin.h
 *  @brief Clean-room YIN pitch detector (de Cheveigné & Kawahara 2002).
 *
 *  Direct (non-FFT) YIN, one-shot offline use: detect the pitch of a
 *  single recorded note (ukulele, voice) when a recording stops, so the
 *  sample can be corrected to play in tune and the pitch guide can show
 *  its true pitch. Runs in the main loop, never in the audio ISR.
 *
 *  The algorithm is from the 2002 paper (unlicensed as an algorithm);
 *  this implementation was written from the paper's six steps, not copied
 *  from any existing codebase. In particular it is NOT aubio (GPLv3) and
 *  NOT the Ashok Fernandez file (licence unverified) — those were read as
 *  references only for the threshold/confidence conventions.
 *
 *  Pipeline (per the research report):
 *   - Windows of 2048 samples from the loud steady part of the note,
 *     skipping the first ~50 ms after the detected sound start.
 *   - Per window: DC-remove, normalise to peak 1, RMS gate, direct YIN
 *     (difference function -> CMND -> absolute threshold 0.15 -> parabolic
 *     interpolation). No fallback to the global minimum: if no dip is
 *     below threshold, the window has no pitch.
 *   - Confidence = 1 - CMND at the chosen period. A window counts only
 *     if confidence >= 0.90 (CMND <= 0.10) and the frequency is in range.
 *   - Agreement: >= 3 confident windows within +/-20 cents; take the
 *     median as the note's pitch. Otherwise: no confident pitch.
 *   - Fundamental check: the detected pitch must actually be present
 *     in the signal (a Goertzel energy ratio at the median frequency).
 *     A chord's spurious common period passes YIN confidently but has
 *     no partial there, so it fails this gate.
 *
 *  Cost: direct YIN on 2048 samples / tau_max ~738 is ~1.2M inner
 *  iterations per window (~10 ms @ 480 MHz); 7 windows worst case is
 *  well under a second, run once per recording. Buffers are caller-owned
 *  (engine members) so nothing is allocated here.
 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <cmath>

namespace chompi
{

// ---- YIN config (starting points from the research report; calibrate
// on real device recordings) -----------------------------------------------
static constexpr size_t kYinWindow     = 2048; // samples per analysis window
static constexpr float  kYinFreqMin    = 65.f;  // lag range, low end (Hz)
static constexpr float  kYinFreqMax    = 4000.f;// lag range, high end (Hz);
    // was 2000 — a whistle or a high toy note (Dec 3) got no pitch
static constexpr float  kYinThreshold  = 0.15f; // CMND threshold for a dip
static constexpr float  kYinConfMin    = 0.90f; // confidence gate (CMND <= 0.10)
static constexpr float  kYinFundMin    = 0.05f; // fundamental-energy gate:
    // fraction of a window's energy that must sit at the detected pitch.
    // A real note carries its fundamental (a pure sine ~0.5); a chord's
    // spurious common period (its GCD) has almost no energy at that
    // frequency, so it fails this gate even though YIN is confident
    // about the period. Starting point — calibrate on device recordings.
static constexpr size_t kYinMaxWindows = 12;    // windows per recording, spread
    // over the whole sound (Dec 3: they used to be the first ~0.2 s only,
    // so a sung note that scoops into pitch read as its scoop)
static constexpr size_t kYinHop        = 1024;  // window spacing (samples)
static constexpr size_t kYinCmndSize   = 740;   // CMND scratch: tau_max+1
                                                // (738 @ 48 kHz) + margin
static constexpr float  kYinSkipMs     = 50.f;  // skip after sound start (ms)
static constexpr float  kYinRmsMin     = 0.003f;// RMS gate (~-50 dBFS)
static constexpr float  kYinAgreeCents = 20.f;  // window agreement (+/- cents)
static constexpr size_t kYinMinWindows = 3;     // confident windows required

struct KidYinResult
{
    bool  has_pitch = false;
    float freq_hz = 0.f;    // median detected frequency (Hz)
    float cents = 0.f;      // cents off the nearest semitone (-50..+50)
    float confidence = 0.f; // median confidence (1 - CMND) of agreeing windows
};

namespace yin_detail
{

inline float ClampF(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// Goertzel magnitude at frequency f0 for a mono float window (n samples),
// as an energy ratio: |X(f0)|^2 / (n * sum(x^2)). For a pure sine at f0
// the ratio is ~0.5; for a signal with no energy at f0 it is ~0.
// Used to reject a chord's spurious common period (its GCD): YIN is
// confident about the period because the combined signal repeats there,
// but there is no partial at that frequency, so the ratio is ~0.
inline float FundamentalEnergyRatio(const float* x, size_t n,
                                    float f0, float sr);
// Energy at the pitch's first three harmonics (f0, 2 f0, 3 f0), as a
// fraction of the window's energy. Dec 3: the gate used f0 alone, so a
// note whose fundamental is weak (a voice or a low note through the small
// mic, where the 2nd harmonic carries most of the energy) got no pitch at
// all. A chord's spurious common period still fails: its partials sit at
// the 4th, 5th and 6th harmonics of that period, not the first three.
inline float LowHarmonicEnergyRatio(const float* x, size_t n,
                                    float f0, float sr)
{
    float sum = 0.f;
    for(int h = 1; h <= 3; h++)
    {
        const float fh = f0 * (float)h;
        if(fh >= sr * .45f)
            break;
        sum += FundamentalEnergyRatio(x, n, fh, sr);
    }
    return sum;
}
inline float FundamentalEnergyRatio(const float* x, size_t n,
                                    float f0, float sr)
{
    const float w = 2.f * (float)M_PI * f0 / sr;
    const float coeff = 2.f * cosf(w);
    float s1 = 0.f, s2 = 0.f;
    float energy = 0.f;
    for(size_t i = 0; i < n; i++)
    {
        const float v = x[i];
        const float s = v + coeff * s1 - s2;
        s2 = s1;
        s1 = s;
        energy += v * v;
    }
    if(energy <= 0.f)
        return 0.f;
    const float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return power / ((float)n * energy);
}

// Single-window YIN. x = mono float window (n samples, DC-removed and
// normalised to peak 1). Returns the period in samples (float,
// parabolically interpolated), or -1 if no dip is below threshold.
// Sets *cmnd_out to the CMND at the chosen period (confidence = 1 - cmnd).
// scratch: float buffer of at least (tau_max + 1) entries; holds the
// difference function, converted in place to CMND.
inline float YinPeriod(const float* x, size_t n, float threshold,
                       size_t tau_min, size_t tau_max,
                       float* scratch, float* cmnd_out)
{
    // Step 1 (paper §II.A): difference function
    //   d(tau) = sum_{j=0}^{n-1-tau} (x[j] - x[j+tau])^2
    // d(0) = 0 by definition.
    scratch[0] = 0.f;
    for(size_t tau = 1; tau <= tau_max; tau++)
    {
        float d = 0.f;
        const size_t lim = n - tau;
        for(size_t j = 0; j < lim; j++)
        {
            const float diff = x[j] - x[j + tau];
            d += diff * diff;
        }
        scratch[tau] = d;
    }
    // Step 2 (paper §II.B): cumulative mean normalized difference,
    //   d'(tau) = d(tau) / ((1/tau) * sum_{j=1..tau} d(j)),
    // computed in place. d'(0) = 1.
    scratch[0] = 1.f;
    float running = 0.f;
    for(size_t tau = 1; tau <= tau_max; tau++)
    {
        running += scratch[tau];
        // running > 0 here (a silent window is rejected by the RMS gate
        // before this runs; guard anyway against a divide by zero).
        scratch[tau] = (running > 0.f)
                           ? scratch[tau] * (float)tau / running
                           : 1.f;
    }
    // Step 3 (paper §II.C): absolute threshold — the smallest tau whose
    // local minimum of d' is below threshold. No fallback to the global
    // minimum: if nothing qualifies, return -1 (no pitch). This is the
    // deliberate difference from aubio, whose pitchyin_do() falls back
    // to the global minimum and always returns *some* pitch, even for
    // noise — exactly what the no-pitch gate must not do.
    for(size_t tau = tau_min; tau <= tau_max; tau++)
    {
        const float c = scratch[tau];
        if(c >= threshold)
            continue;
        // Local minimum? (At tau_max only the left neighbour exists.)
        const float prev = scratch[tau - 1];
        const float next = (tau < tau_max) ? scratch[tau + 1] : c;
        if(c <= prev && c <= next)
        {
            // Step 4 (paper §II.D): parabolic interpolation around the
            // minimum. The vertex offset of the parabola through
            // (prev, c, next) is 0.5*(prev-next)/(prev-2c+next).
            float period = (float)tau;
            const float denom = prev - 2.f * c + next;
            if(fabsf(denom) > 1e-9f)
            {
                const float shift = 0.5f * (prev - next) / denom;
                period = (float)tau + ClampF(shift, -0.5f, 0.5f);
            }
            if(cmnd_out != nullptr)
                *cmnd_out = c;
            // Refine (Dec 3): a short period (a high note) spans few
            // samples, so the interpolated dip is off by tens of cents.
            // The signal repeats at every multiple of the period too, so
            // measure the dip near the largest multiple m*period that
            // fits and divide by m: the error shrinks m-fold.
            const int m = (int)((float)(tau_max - 1) / period);
            if(m >= 2)
            {
                const float target = period * (float)m;
                const int lo = (int)(target - .5f * period);
                const int hi = (int)(target + .5f * period);
                size_t best = 0;
                float best_c = threshold;
                for(int k = (lo < (int)tau_min ? (int)tau_min : lo);
                    k <= hi && k < (int)tau_max; k++)
                {
                    if(scratch[k] < best_c)
                    {
                        best_c = scratch[k];
                        best = (size_t)k;
                    }
                }
                if(best > tau_min && best < tau_max)
                {
                    const float p = scratch[best - 1], q = scratch[best + 1];
                    const float d2 = p - 2.f * best_c + q;
                    float fine = (float)best;
                    if(fabsf(d2) > 1e-9f)
                        fine += ClampF(0.5f * (p - q) / d2, -0.5f, 0.5f);
                    const float refined = fine / (float)m;
                    if(fabsf(refined - period) < .25f * period / (float)m + .5f)
                        period = refined;
                }
            }
            return period;
        }
    }
    return -1.f;
}


// One window (controls-43: shared by KidYinDetect and the live note).
// w: kYinWindow mono samples, -1..1. DC-removes it and normalises it to
// peak 1 in place, then runs YIN with the RMS (on the un-normalised
// window), dip, confidence and range gates. Returns the frequency, or 0.
inline float WindowFreq(float* w, float sr, size_t tau_min, size_t tau_max,
                        float* scratch_cmnd, float* conf_out, size_t n = kYinWindow,
                        float thr = kYinThreshold, float conf_min = kYinConfMin)
{
    float mean = 0.f;
    for(size_t i = 0; i < n; i++)
        mean += w[i];
    mean /= (float)n;
    float peak = 0.f;
    float rms = 0.f;
    for(size_t i = 0; i < n; i++)
    {
        w[i] -= mean;
        const float a = fabsf(w[i]);
        if(a > peak)
            peak = a;
        rms += w[i] * w[i];
    }
    rms = sqrtf(rms / (float)n);
    if(rms < kYinRmsMin || peak <= 0.f)
        return 0.f; // too quiet: not a confident window
    const float inv_peak = 1.f / peak;
    for(size_t i = 0; i < n; i++)
        w[i] *= inv_peak;
    float cmnd = 1.f;
    const float period = YinPeriod(w, n, thr,
                                   tau_min, tau_max, scratch_cmnd, &cmnd);
    if(period <= 0.f)
        return 0.f; // no dip below threshold
    const float conf = 1.f - cmnd;
    if(conf < conf_min)
        return 0.f; // not confident enough
    const float freq = sr / period;
    if(freq < kYinFreqMin || freq > kYinFreqMax)
        return 0.f; // out of range
    if(conf_out != nullptr)
        *conf_out = conf;
    return freq;
}
} // namespace yin_detail

// Multi-window YIN over a stereo int16 recording.
//   stereo: interleaved L/R int16, `frames` samples.
//   sound_start_frac / sound_end_frac: detected sound boundaries (0..1)
//     from the statistical auto-trim; windows are placed inside the sound.
//   sr: sample rate (48000).
//   scratch_win: float[kYinWindow] (mono window, DC-removed + normalised).
//   scratch_cmnd: float[tau_max + 1] for the difference/CMND function.
// Returns the pitch (median of agreeing confident windows) or
// has_pitch=false. Never guesses: drums, chords, noise and silence fail
// the gates and return no pitch.
inline KidYinResult KidYinDetect(const int16_t* stereo, size_t frames,
                                 float sr,
                                 float sound_start_frac,
                                 float sound_end_frac,
                                 float* scratch_win,
                                 float* scratch_cmnd)
{
    KidYinResult res;
    if(stereo == nullptr || frames < kYinWindow || sr <= 0.f
       || scratch_win == nullptr || scratch_cmnd == nullptr)
        return res;

    const size_t sound_start = (size_t)(sound_start_frac * (float)frames);
    const size_t sound_end = (size_t)(sound_end_frac * (float)frames);
    if(sound_end <= sound_start || sound_end > frames)
        return res;

    const size_t tau_min = (size_t)(sr / kYinFreqMax); // 24 @ 48 kHz
    const size_t tau_max = (size_t)(sr / kYinFreqMin); // 738 @ 48 kHz
    if(tau_min < 2 || tau_max <= tau_min)
        return res;

    // Window starts: skip ~50 ms after the sound start (pluck transient),
    // then hop 1024 samples, at most kYinMaxWindows, each fitting inside
    // the sound. Windows come from the loud early part of the note, never
    // the decaying tail.
    const size_t skip = (size_t)(sr * kYinSkipMs / 1000.f);
    const size_t first = sound_start + skip;

    float freqs[kYinMaxWindows];
    float confs[kYinMaxWindows];
    size_t starts[kYinMaxWindows];
    size_t nconf = 0;

    // Spread the windows over the whole sound, at least kYinHop apart.
    // The quiet tail is dropped by the RMS and confidence gates.
    size_t nwin = 0, hop = kYinHop;
    if(first + kYinWindow <= sound_end)
    {
        const size_t span = sound_end - kYinWindow - first;
        nwin = span / kYinHop + 1;
        if(nwin > kYinMaxWindows)
        {
            nwin = kYinMaxWindows;
            hop = span / (kYinMaxWindows - 1);
        }
    }
    for(size_t w = 0; w < nwin; w++)
    {
        const size_t ws = first + w * hop;
        if(ws + kYinWindow > sound_end)
            break; // window must fit inside the sound

        // Mono downmix (L+R)/2; WindowFreq does the rest.
        for(size_t i = 0; i < kYinWindow; i++)
            scratch_win[i] = ((float)stereo[(ws + i) * 2]
                            + (float)stereo[(ws + i) * 2 + 1])
                           * 0.5f * (1.f / 32768.f);
        float conf = 0.f;
        const float freq = yin_detail::WindowFreq(
            scratch_win, sr, tau_min, tau_max, scratch_cmnd, &conf);
        if(freq <= 0.f)
            continue; // quiet, no dip, not confident, or out of range
        freqs[nconf] = freq;
        confs[nconf] = conf;
        starts[nconf] = ws;
        nconf++;
    }

    if(nconf < kYinMinWindows)
        return res; // need >= 3 confident windows

    // Agreement: largest cluster of frequencies within +/-kYinAgreeCents
    // (a 2*agree-cent spread). Sort (insertion sort; nconf <= 7), then a
    // sliding window. The median of the cluster is the note's pitch; a
    // single window jumping an octave cannot survive the median.
    for(size_t i = 1; i < nconf; i++)
    {
        const float v = freqs[i];
        const float c = confs[i];
        const size_t st = starts[i];
        size_t j = i;
        while(j > 0 && freqs[j - 1] > v)
        {
            freqs[j] = freqs[j - 1];
            confs[j] = confs[j - 1];
            starts[j] = starts[j - 1];
            j--;
        }
        freqs[j] = v;
        confs[j] = c;
        starts[j] = st;
    }
    const float max_ratio = powf(2.f, (2.f * kYinAgreeCents) / 1200.f);
    size_t best_lo = 0, best_n = 0;
    size_t lo = 0;
    for(size_t hi = 0; hi < nconf; hi++)
    {
        while(freqs[hi] / freqs[lo] > max_ratio)
            lo++;
        if(hi - lo + 1 > best_n)
        {
            best_n = hi - lo + 1;
            best_lo = lo;
        }
    }
    if(best_n < kYinMinWindows)
        return res;

    // Median frequency and median confidence of the agreeing cluster.
    float med_freq, med_conf;
    if((best_n & 1) != 0)
    {
        med_freq = freqs[best_lo + best_n / 2];
        med_conf = confs[best_lo + best_n / 2];
    }
    else
    {
        med_freq = 0.5f * (freqs[best_lo + best_n / 2 - 1]
                         + freqs[best_lo + best_n / 2]);
        med_conf = 0.5f * (confs[best_lo + best_n / 2 - 1]
                         + confs[best_lo + best_n / 2]);
    }

    // Fundamental check: the detected pitch must actually be present in
    // the signal. A chord's spurious common period (its GCD) passes YIN
    // confidently — the combined signal repeats there — but there is no
    // partial at that frequency. Re-extract the agreeing window closest
    // to the median and measure the energy at the median frequency; if
    // almost none of the window's energy sits there, it is not a note.
    {
        size_t best_idx = best_lo;
        float best_diff = fabsf(log2f(freqs[best_lo] / med_freq));
        for(size_t i = best_lo + 1; i < best_lo + best_n; i++)
        {
            const float d = fabsf(log2f(freqs[i] / med_freq));
            if(d < best_diff)
            {
                best_diff = d;
                best_idx = i;
            }
        }
        const size_t ws = starts[best_idx];
        float mean = 0.f;
        for(size_t i = 0; i < kYinWindow; i++)
        {
            const float s = ((float)stereo[(ws + i) * 2]
                           + (float)stereo[(ws + i) * 2 + 1])
                          * 0.5f * (1.f / 32768.f);
            scratch_win[i] = s;
            mean += s;
        }
        mean /= (float)kYinWindow;
        float peak = 0.f;
        for(size_t i = 0; i < kYinWindow; i++)
        {
            scratch_win[i] -= mean;
            const float a = fabsf(scratch_win[i]);
            if(a > peak)
                peak = a;
        }
        if(peak <= 0.f)
            return res;
        const float inv_peak = 1.f / peak;
        for(size_t i = 0; i < kYinWindow; i++)
            scratch_win[i] *= inv_peak;
        const float fund = yin_detail::LowHarmonicEnergyRatio(
            scratch_win, kYinWindow, med_freq, sr);
        if(fund < kYinFundMin)
            return res; // no partial at the detected pitch: not a note
    }

    res.has_pitch = true;
    res.freq_hz = med_freq;
    res.confidence = med_conf;
    // Cents off the nearest semitone (for the pitch guide only — no auto-tuning).
    const float midi = 69.f + 12.f * log2f(med_freq / 440.f);
    const float nearest = roundf(midi);
    const float nearest_freq = 440.f * powf(2.f, (nearest - 69.f) / 12.f);
    res.cents = 1200.f * log2f(med_freq / nearest_freq);
    return res;
}

// The live note (controls-43): one window, the latest kYinWindow samples
// of a recording in progress (mono, -1..1, overwritten). Same gates as a
// window of KidYinDetect, plus its fundamental check. One window can't
// be outvoted, so the caller holds a note briefly rather than trusting a
// single read. Returns the frequency, or 0 (no clear pitch).
inline float KidYinLive(float* win, float sr, float* scratch_cmnd)
{
    if(win == nullptr || scratch_cmnd == nullptr || sr <= 0.f)
        return 0.f;
    const size_t tau_min = (size_t)(sr / kYinFreqMax);
    const size_t tau_max = (size_t)(sr / kYinFreqMin);
    if(tau_min < 2 || tau_max <= tau_min || tau_max + 1 > kYinCmndSize)
        return 0.f;
    const float freq = yin_detail::WindowFreq(win, sr, tau_min, tau_max,
                                              scratch_cmnd, nullptr);
    if(freq <= 0.f)
        return 0.f;
    if(yin_detail::LowHarmonicEnergyRatio(win, kYinWindow, freq, sr) < kYinFundMin)
        return 0.f; // no partial at the detected pitch: not a note
    return freq;
}


// ---- controls-79: a strummed chord's root (Steve Dec 17: "let's try
// chord-root reader and autotune (no ui)") ------------------------------------
// YIN gives a chord no note on purpose. This reads which notes sound
// instead: the take, a quarter of its rate (12 kHz), Hann-windowed 2048
// samples (170 ms) at a time, a few times through its loud start; the
// level at every note from C3 to E6 at five tunings 20 cents apart. The
// tuning with the most is the chord's own (it may be out of tune as a
// whole); the levels there, folded into the 12 note names, are matched
// against a major and a minor triad on each root. The root goes back as
// the take's pitch (in the octave of its lowest strong note), so the keys
// play the chord in tune with its root on the key named after it.
// Never guesses: noise (a drum) has no tuning that stands out, and two
// roots that fit about as well (C major against A minor) give nothing.
static constexpr int   kChordLo = 48, kChordHi = 88; // C3..E6
static constexpr int   kChordNotes = kChordHi - kChordLo + 1;
static constexpr int   kChordTunings = 5;            // -40..+40 cents
static constexpr float kChordTuneStep = 20.f;
static constexpr float kChordShareMin = .5f;   // the triad's share of the notes
static constexpr float kChordMargin = .06f;    // over the next best root
static constexpr float kChordPeakMin = 1.25f;  // best tuning over the worst
static constexpr size_t kChordWindows = 3;
static constexpr size_t kChordN = 2048;        // at 12 kHz

struct KidChordResult
{
    bool  found = false;
    int   root_pc = -1;   // 0 = C
    bool  minor = false;
    float freq_hz = 0.f;  // the root, in its lowest strong octave, as tuned
    float cents = 0.f;    // the chord's tuning, off the grid
};

inline KidChordResult KidChordDetect(const int16_t* stereo, size_t frames,
                                     float sr, float sound_start_frac,
                                     float sound_end_frac, float* scratch /* kChordN */)
{
    KidChordResult res;
    if(stereo == nullptr || scratch == nullptr || sr <= 0.f) return res;
    const size_t dec = 4;
    const float fs = sr / (float)dec;
    const size_t span = kChordN * dec;
    const size_t s0 = (size_t)(sound_start_frac * (float)frames) + (size_t)(sr * .05f);
    const size_t s1 = (size_t)(sound_end_frac * (float)frames);
    if(s1 > frames || s0 + span > s1) return res;
    float mag[kChordTunings][kChordNotes];
    for(int o = 0; o < kChordTunings; o++)
        for(int n = 0; n < kChordNotes; n++) mag[o][n] = 0.f;
    size_t nw = 0;
    for(size_t w = 0; w < kChordWindows; w++)
    {
        const size_t ws = s0 + w * span;
        if(ws + span > s1) break;
        float mean = 0.f;
        for(size_t i = 0; i < kChordN; i++)
        {
            float a = 0.f;
            for(size_t k = 0; k < dec; k++)
            {
                const size_t f = ws + i * dec + k;
                a += (float)stereo[f * 2] + (float)stereo[f * 2 + 1];
            }
            scratch[i] = a * (1.f / (2.f * (float)dec * 32768.f));
            mean += scratch[i];
        }
        mean /= (float)kChordN;
        float rms = 0.f;
        for(size_t i = 0; i < kChordN; i++)
        {
            const float hw = .5f - .5f * cosf(6.2831853f * (float)i / (float)(kChordN - 1));
            scratch[i] = (scratch[i] - mean) * hw;
            rms += scratch[i] * scratch[i];
        }
        if(sqrtf(rms / (float)kChordN) < kYinRmsMin * .5f) continue; // quiet
        for(int o = 0; o < kChordTunings; o++)
        {
            const float off = ((float)o - 2.f) * kChordTuneStep;
            for(int n = 0; n < kChordNotes; n++)
            {
                const float f0 = 440.f * powf(2.f, ((float)(kChordLo + n) - 69.f + off * .01f) / 12.f);
                const float c = 2.f * cosf(6.2831853f * f0 / fs);
                float q1 = 0.f, q2 = 0.f;
                for(size_t i = 0; i < kChordN; i++)
                {
                    const float q = scratch[i] + c * q1 - q2;
                    q2 = q1;
                    q1 = q;
                }
                const float pw = q1 * q1 + q2 * q2 - c * q1 * q2;
                mag[o][n] += sqrtf(pw > 0.f ? pw : 0.f);
            }
        }
        nw++;
    }
    if(nw == 0) return res;
    // The chord's own tuning.
    float S[kChordTunings];
    int best = 0;
    float worst = 1e30f;
    for(int o = 0; o < kChordTunings; o++)
    {
        S[o] = 0.f;
        for(int n = 0; n < kChordNotes; n++) S[o] += mag[o][n];
        if(S[o] > S[best]) best = o;
        if(S[o] < worst) worst = S[o];
    }
    if(worst <= 0.f || S[best] < kChordPeakMin * worst) return res; // nothing tonal
    float off = ((float)best - 2.f) * kChordTuneStep;
    if(best > 0 && best < kChordTunings - 1)
    {
        const float a = S[best - 1], b = S[best], c = S[best + 1];
        const float d = a - 2.f * b + c;
        if(fabsf(d) > 1e-9f) off += yin_detail::ClampF(.5f * (a - c) / d, -.5f, .5f) * kChordTuneStep;
    }
    // Folded into the 12 note names.
    float chroma[12] = {0.f};
    float tot = 0.f;
    for(int n = 0; n < kChordNotes; n++)
    {
        chroma[(kChordLo + n) % 12] += mag[best][n];
        tot += mag[best][n];
    }
    if(tot <= 0.f) return res;
    for(int i = 0; i < 12; i++) chroma[i] /= tot;
    float rs[12];
    bool rmin[12];
    for(int r = 0; r < 12; r++)
    {
        const float mj = chroma[r] + chroma[(r + 4) % 12] + chroma[(r + 7) % 12];
        const float mn = chroma[r] + chroma[(r + 3) % 12] + chroma[(r + 7) % 12];
        rs[r] = mj >= mn ? mj : mn;
        rmin[r] = mn > mj;
    }
    int r1 = 0;
    for(int r = 1; r < 12; r++) if(rs[r] > rs[r1]) r1 = r;
    float second = 0.f;
    for(int r = 0; r < 12; r++) if(r != r1 && rs[r] > second) second = rs[r];
    if(rs[r1] < kChordShareMin || rs[r1] - second < kChordMargin) return res;
    // The root's lowest strong octave.
    float pk = 0.f;
    for(int n = 0; n < kChordNotes; n++)
        if((kChordLo + n) % 12 == r1 && mag[best][n] > pk) pk = mag[best][n];
    int note = -1;
    for(int n = 0; n < kChordNotes && note < 0; n++)
        if((kChordLo + n) % 12 == r1 && mag[best][n] >= .3f * pk) note = kChordLo + n;
    if(note < 0) return res;
    res.found = true;
    res.root_pc = r1;
    res.minor = rmin[r1];
    res.cents = off;
    res.freq_hz = 440.f * powf(2.f, ((float)note - 69.f + off * .01f) / 12.f);
    return res;
}

// ---- controls-79: note-by-note pitch (Steve Dec 17, "autotune (no ui)") ---
// One window of a take's note track: 2048 frames from ws, at half rate
// (1024 samples at 24 kHz), the same gates as the take's own pitch. Returns
// the note as a MIDI number (fractional), or 0 for no clear note.
static constexpr size_t kTuneWinFrames = 2048;
static constexpr float kTuneYinThreshold = 0.25f;
static constexpr float kTuneYinConfMin = 0.75f;
inline float KidTuneWindow(const int16_t* stereo, size_t ws, float sr,
                           float* win /* 1024 */, float* cmnd /* kYinCmndSize */)
{
    const size_t n = kTuneWinFrames / 2;
    for(size_t i = 0; i < n; i++)
    {
        const size_t f = ws + i * 2;
        win[i] = ((float)stereo[f * 2] + (float)stereo[f * 2 + 1]
                  + (float)stereo[f * 2 + 2] + (float)stereo[f * 2 + 3]) * (1.f / (4.f * 32768.f));
    }
    const float fs = sr * .5f;
    const size_t tau_min = (size_t)(fs / kYinFreqMax) < 2 ? 2 : (size_t)(fs / kYinFreqMax);
    const size_t tau_max = (size_t)(fs / kYinFreqMin);
    if(tau_max + 1 > kYinCmndSize || tau_max >= n) return 0.f;
    // controls-81 (Steve Dec 17: "Do the sung fix"): looser than a whole
    // take's pitch (a dip under .25, confidence .75 for .90): a voice's
    // breath and roughness no longer drop half its windows. Drums and
    // strums still read as no note.
    const float f = yin_detail::WindowFreq(win, fs, tau_min, tau_max, cmnd, nullptr, n,
                                           kTuneYinThreshold, kTuneYinConfMin);
    if(f <= 0.f) return 0.f;
    if(yin_detail::LowHarmonicEnergyRatio(win, n, f, fs) < kYinFundMin) return 0.f;
    return 69.f + 12.f * log2f(f / 440.f);
}

} // namespace chompi
