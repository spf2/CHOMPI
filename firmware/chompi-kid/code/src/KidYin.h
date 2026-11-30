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
static constexpr float  kYinFreqMax    = 2000.f;// lag range, high end (Hz)
static constexpr float  kYinThreshold  = 0.15f; // CMND threshold for a dip
static constexpr float  kYinConfMin    = 0.90f; // confidence gate (CMND <= 0.10)
static constexpr float  kYinFundMin    = 0.05f; // fundamental-energy gate:
    // fraction of a window's energy that must sit at the detected pitch.
    // A real note carries its fundamental (a pure sine ~0.5); a chord's
    // spurious common period (its GCD) has almost no energy at that
    // frequency, so it fails this gate even though YIN is confident
    // about the period. Starting point — calibrate on device recordings.
static constexpr size_t kYinMaxWindows = 7;     // windows per recording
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
            return period;
        }
    }
    return -1.f;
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

    for(size_t w = 0; w < kYinMaxWindows; w++)
    {
        const size_t ws = first + w * kYinHop;
        if(ws + kYinWindow > sound_end)
            break; // window must fit inside the sound

        // Mono downmix (L+R)/2, DC-remove, normalise to peak 1.
        // The RMS gate runs on the un-normalised window.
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
        float rms = 0.f;
        for(size_t i = 0; i < kYinWindow; i++)
        {
            scratch_win[i] -= mean;
            const float a = fabsf(scratch_win[i]);
            if(a > peak)
                peak = a;
            rms += scratch_win[i] * scratch_win[i];
        }
        rms = sqrtf(rms / (float)kYinWindow);
        if(rms < kYinRmsMin || peak <= 0.f)
            continue; // too quiet: not a confident window
        const float inv_peak = 1.f / peak;
        for(size_t i = 0; i < kYinWindow; i++)
            scratch_win[i] *= inv_peak;

        float cmnd = 1.f;
        const float period = yin_detail::YinPeriod(
            scratch_win, kYinWindow, kYinThreshold,
            tau_min, tau_max, scratch_cmnd, &cmnd);
        if(period <= 0.f)
            continue; // no dip below threshold
        const float conf = 1.f - cmnd;
        if(conf < kYinConfMin)
            continue; // not confident enough
        const float freq = sr / period;
        if(freq < kYinFreqMin || freq > kYinFreqMax)
            continue; // out of range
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
        const float fund = yin_detail::FundamentalEnergyRatio(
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

} // namespace chompi
