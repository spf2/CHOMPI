/** @file KidEngine.h
 *  @brief KID firmware audio engine — minimal sampler + looper + recorder.
 *
 *  25 RAM slots (one per key, shared across chromatic and per-key modes):
 *   - Mic-sourced slots are RAM-loaded (~7 s each), loaded from
 *     kid_01..kid_25.wav at boot, written back to SD only on an explicit
 *     store. An empty key plays the theremin (chromatic) or nothing
 *     (per-key).
 *   - Loop-sourced slots are STREAMED from SD (TAPE-style): the file is
 *     read in 8192-frame chunks by the main loop into per-voice ring
 *     buffers, so a stored loop is not capped by the ~7 s RAM slot size.
 *     Which slots are loop-sourced (and their trim/boundaries/waveform/
 *     pitch/volume/attack/decay) is persisted in kid_meta.dat, read at boot.
 *   - A slot holding a saved loop LOOPS when its key is pressed (press
 *     again to stop); a slot holding a mic recording plays ONCE through
 *     to its end — lifting the key never cuts it off (ring-out); only
 *     the theremin (empty key) stops on release. The temp recording is a
 *     one-shot too: it plays once, like the mic slot it will become.
 *     Behaviour follows the sound, not the key.
 *   - Per-slot volume (knob 6, press-and-turn on the selected slot):
 *     each slot has its own volume (0..3, default 1), set on the
 *     selected slot and stored in kid_meta.dat. It scales the voice in
 *     the mix, inside the master volume cap. A playing voice follows
 *     the knob live. At store time the volume is set by gentle
 *     auto-balance (see BalanceGainForPeak): only recordings far
 *     outside a comfortable peak range get corrected, and only by a
 *     limited amount — a quiet whisper is lifted a bit, never made as
 *     loud as a loud bang; a loud bang is tamed, never silenced. The
 *     auto-balance gain is just the starting point — knob 6 overrides
 *     it. So a slot CAN play louder than its raw recording (up to 3x,
 *     only via auto-balance or the knob), unlike the original 0..1
 *     cap; the master cap (0.7) and the final limiter still bound
 *     the output.
 *   - Per-slot envelope (knobs 2/3, second page): push either knob to
 *     switch the pair from trim (start/end) to envelope — knob 2 =
 *     attack (fade-in at the sample start, 0..1 s), knob 3 = decay
 *     (fade-out at the sample end, 5 ms..2 s, default 75 ms). The loop
 *     has no envelope (it is a mix, not a voice). Attack/decay are
 *     stored per slot in kid_meta.dat; the rings turn cyan on the
 *     envelope page (trim page is yellow/orange).
 *   - A temp record buffer (hold CHOMPI): mic, line-in (jack detect), or
 *     the master output when a loop is playing (automatic resample).
 *     Immediately playable. Auto-trimmed (statistical, non-destructive)
 *     the moment recording stops. YIN pitch detection runs at the same
 *     moment (main loop, never the ISR): a confident pitch is stored in
 *     the temp/slot meta and drives the pitch guide and knob 1's landing
 *     on a note. Playback is never retuned: a flat recording plays flat
 *     until he tunes it. No confident pitch (drums, chords, noise) leaves
 *     the guide neutral. Loop-sourced slots never get a pitch.
 *   - A one-button looper with layers: each overdub is a level of its
 *     own (the loop as heard, copied, with the new layer on top), so
 *     layers can be turned off and back on (StepLoopLayers); the first
 *     loop + 8 layers, then the oldest merges into the first loop. The
 *     loop starts at the FIRST key press (not the yellow tap) and always
 *     closes on a whole beat (always-extend snapping). Tempo 60-140 BPM,
 *     default 100.
 *   - FX knob (knob 4) with 4 pages: echo (delay+reverb), lo-fi, filter,
 *     warble. All default to OFF; one plays at a time. controls-32: the
 *     effect is on what's on CHOMPI only (or the picked loop), and saving
 *     bakes it into the sound (BakeFx), so the knob starts clean again.
 *
 *  Threading: the audio ISR calls Prepare() then Process(). The main loop
 *  (KidPage / chompi_main) calls the setters and the file state machines
 *  (BeginSlotLoad/PollSlotLoad, BeginStore/PollStore, PollStreams).
 *  Voice start/stop goes through a request FIFO (main loop pushes, ISR
 *  pops) so the ISR never touches a voice while the main loop is editing
 *  it. Knob/param changes are plain float writes (single-word, atomic on
 *  Cortex-M7). Slot buffers are only written by the main loop; the ISR
 *  reads slot->length_frames (volatile) and goes silent if it is 0, so a
 *  store/load can never tear a voice — at worst one block of silence.
 *  File I/O (FatFs) is main-loop only, except for the stream chunk reads
 *  in PollStreams (also main loop). The ISR only reads the stream chunk
 *  buffers, never the SD card.
 *
 *  Volume cap: master gain is capped at kKidMasterGainCap (0.501, -6 dB) in firmware.
 *  With the headphone output gain of 0.2, the loudest possible headphone
 *  signal is 0.14 of full scale (~-17 dBFS) — comfortable, not painful,
 *  even with the volume knob all the way up. A limiter sits on the final
 *  output as a second safety net.
 *
 *  Trim convention: start_trim / end_trim are fractions of the FULL
 *  recording length cut from the start and from the end — start_frame =
 *  start_trim * len, end_frame = (1 - end_trim) * len — and always leave
 *  at least kKidMinTrimWindow between them (ClampTrimPair).
 */
#pragma once
// kid_log.txt (a text log on the card, for debugging on the device) is off
// in the shipped firmware (Steve Dec 5, at the PR 6 merge). Build with
// -DKID_LOG=1 (or set it to 1 here) to write it again.
#ifndef KID_LOG
#define KID_LOG 0
#endif
#include "daisy.h"
#include "daisysp.h"
#include "fatfs.h"
#include "reverb.h"
#include "InterpolatedDelayLine.h"
#include "DJFilter.h"
#include "limiter.h"
#include "Warble.h"
#include "KidYin.h"
#include <atomic>
// controls-94: the cycle counter, for where each audio block's time goes
// (0 on the host tests).
#if defined(__arm__) && defined(DWT)
#define KID_CYC() ((uint32_t)DWT->CYCCNT)
#else
#define KID_CYC() 0u
#endif
#include <new>
#include <algorithm>

namespace chompi
{

// ---- fixed config ---------------------------------------------------------
static constexpr float  kKidSampleRate    = 48000.f;
static constexpr size_t kKidNumSlots      = 25;
static constexpr size_t kKidSlotSec       = 7;  // seconds per RAM slot / temp
static constexpr size_t kKidSlotFrames    = 48000 * kKidSlotSec;
static constexpr size_t kKidTuneFrames    = 1024; // controls-79: a tuning step
static constexpr size_t kKidTuneSteps     = kKidSlotFrames / kKidTuneFrames + 1;
// controls-80: a sung take's pitch marks (one a period of its voice, one
// every kKidMarkUnv frames where it has no note), for harmonizing.
static constexpr size_t kKidMarkCap       = 4096;
// The buffers with a note reading: the keys, CHOMPI's and (controls-121)
// the dry take's.
static constexpr size_t kKidTuneBufs      = kKidNumSlots + 2;
// controls-121: the live reading's room (KidEngine::SetStreamMem): two
// floats a hiss block, one a note window, and one window of audio.
static constexpr size_t kKidStreamBlocks  = 1400;
static constexpr size_t kKidStreamWins    = kKidSlotFrames / 2048 + 1;
static constexpr size_t kKidStreamFloats  = kKidStreamBlocks * 2 + kKidStreamWins * 2;
static constexpr size_t kKidStreamRing    = 16384; // frames (8 note windows), a power of 2
static constexpr uint32_t kKidMarkVoiced  = 0x80000000u;
static constexpr uint32_t kKidMarkMute    = 0x40000000u; // a lip smack: no grain
static constexpr uint32_t kKidMarkLvl     = 0x0FF00000u; // its level, while worked out
static constexpr uint32_t kKidMarkFrame   = 0x000FFFFFu;
static constexpr int kKidMarkUnv          = 240;
static constexpr int kKidGrains           = 8; // grains a harmonized voice can have going
// controls-119 (Steve Dec 31: "guitar sustain should ensure volume is high
// on new notes and fade older notes subtly"): a new note on the keys eases
// every older recorded note still sounding down by 2 dB (6 dB at most) over
// about 0.4 s; letting go of the newer note doesn't bring it back up.
static constexpr float kKidStackStep = .794f;  // -2 dB a newer note
static constexpr float kKidStackFloor = .501f; // -6 dB
static constexpr float kKidStackSec = .4f;
static constexpr size_t kKidLoopSec       = 12; // seconds per loop / snapshot
static constexpr size_t kKidLoopFrames    = 48000 * kKidLoopSec;
// Loop layers (Dec 4, Steve: hold blue + turn the big knob peels them).
// Each level is its own buffer. controls-48 (Steve Dec 13: "link these?
// so 10 layers each fades 10%, and then it's gone one you add the 11th.
// fifo", then "Even loudness steps"): ten levels, each one step quieter
// per newer level above it, and an 11th drops the oldest.
static constexpr int    kKidLoopLevels    = 10;
// Loop memory: one buffer per layer, plus one for the mixdown a keep
// writes to a key (controls-23: layers are summed live, so what's heard
// is no longer one buffer).
static constexpr int    kKidLoopBuffers   = kKidLoopLevels + 1;
static constexpr int    kKidLoopXfadeFrames = 480; // 10 ms fade when a layer goes on/off
static constexpr int    kKidSnapXfadeFrames = 480; // 10 ms: a knob 1 octave jump (controls-43)
static constexpr size_t kKidMaxPoly       = 12; // voices; was 7 — a kid
                                                   // mashing keys with two
                                                   // hands (10 fingers) stole
                                                   // the quietest voice on
                                                   // the 8th key, cutting it
                                                   // off mid-note (an
                                                   // audible click/pop).
                                                   // 12 covers two-handed
                                                   // play; the limiter still
                                                   // bounds the summed mix.
static constexpr size_t kKidDelayFrames   = 48000; // 1 s stereo delay line
static constexpr float  kKidLoopSeamSec   = .003f; // held-key loop seam fade
// controls-112 (Steve Dec 30: a quick tap "dies fast"; "All three"): a
// tapped note rings on round its sustain loop at its own fade, and a sound
// that doesn't fade by itself is gone (-30 dB) within this many seconds.
static constexpr float  kKidTapRingSec    = 3.f;
// controls-112: a note on CHOMPI's changed copy fades this fast (time
// constant) when the focus moves to another pad, not the 4 ms cut.
static constexpr float  kKidRetempFadeSec = .06f;
// Held keys loop the whole trimmed sound, start to end, while the key is
// down (controls-10, Dec 4, Steve: "held key loops whole sound", as TAPE
// does with its auto-loop and sustain on). A quick tap plays it once.
static constexpr bool   kKidHeldKeysLoop  = true;
// Smart sustain (Dec 3, Steve picked the "smart tail loop"): a held key
// plays the attack once, then loops the steady part after it. Dec 4 it
// looped a ~0.1 s slice, a stutter on a voice, and was turned off, so a
// held sung note replayed its attack every pass. controls-16 (Dec 4,
// Steve: "the sustain for a singing note doesn't work well. you hear the
// attack too much", "we agreed that if it could detect a note, that it
// would use some smart sustain logic"): back on for sounds with a pitch,
// looping up to 1 s of the steady part (whole pitch periods, cut where
// the waveform matches, 30 ms crossfade), so the note holds without the
// stutter. Sounds with no pitch keep looping the whole trimmed sound.
static constexpr bool   kKidSmartSustain  = true;
static constexpr bool   kKidSusUnpitched  = false; // no pitch: whole-sound loop
static constexpr float  kKidSusChordTop   = 130.8f; // controls-80: chord root loops below this
static constexpr size_t kKidSusBlock      = 256;   // level scan block, frames
static constexpr float  kKidSusXfadeSec   = .08f;  // pitched loop crossfade (controls-21: was 30 ms)
static constexpr float  kKidSusMinLoopSec = .3f;   // shorter: whole-sound loop instead
static constexpr float  kKidSusMaxFadeDbS = 30.f;  // fastest held fade, dB/s
// controls-68 (Steve Dec 15, a held uke chord: "it's like it's playing
// again"): a looped stretch of a plucked note is brighter where it starts
// than where it ends (the high strings die first), so each pass sounded
// like a new pluck. controls-70 (Steve, on 69's short frozen loop:
// "sustain is better, but can you pick a longer slice or somehow
// something more natural sounding?"): a pitched sound that fades faster
// than kKidSusPluckDbS loops a stretch (0.8 s since controls-105) from just after its attack,
// and each pass the stretch slides on through the tail by a fifth of its
// length (whole periods). The held note goes on changing like the string,
// about five times slower, with no jump back to the bright start. At the
// end of the tail it holds there and fades at kKidSusPluckFadeDbS.
static constexpr float  kKidSusPluckDbS     = 3.f;  // faster than this = a pluck
static constexpr float  kKidSusPluckFadeDbS = 6.f;  // controls-105: a held pluck fades this fast (was kKidSusPluckDbS, 3)
static constexpr float  kKidSusPluckLoopSec = .8f;  // the stretch (found: 70-100% of it); controls-105 (was .3, Steve: "uke does indeed sound like an organ")
static constexpr float  kKidSusPluckStep    = .2f;  // slide per pass, of the stretch
static constexpr float  kKidSusHeldLoopSec  = 1.5f; // controls-110: a darkening held note loops at least its tail's last 1.5 s
// controls-77 (Steve Dec 16, a held uke chord: "it makes a sample from a
// uke sound like an organ, but organs have nicer harmonics", "i feel like
// adding some variance to the harmonics? or slight misalignment?"): once a
// held note loops, it comes alive the way the stock CHOMPI sound does
// (its left side plays a little sharp of its right). Each held note gets
// its own few cents off, drifting slowly, its right side reads a hair
// behind its left on a slow swing, and it darkens over a few seconds held,
// as a string loses its overtones. A tap, and a note's start, are as
// recorded.
// controls-78: no note is put off its pitch any more (chords sounded bitter).
// Every held note's left side is as recorded; only its right side swings a
// few cents either way, the same for every note, so a chord stays in tune.
// controls-104 (Steve Dec 22, a sampled voice held, and as a chord: "a
// little too processed", "its not bad, just seems like an fx you should ask
// for and not be the clean behavior", then "take both off"): the swing and
// the darkening are off; a held note repeats its own tail as recorded.
static constexpr bool   kKidSusAlive = false;
static constexpr float  kKidSusSplitFrames = 64.f;    // right behind left, up to 2x this
static constexpr float  kKidSusSwingHz     = .2f;     // one swing every 5 s
static constexpr float  kKidSusModRampSec  = .5f;     // comes in once it loops
static constexpr float  kKidSusDarkSec     = 4.f;     // to closed
static constexpr float  kKidSusDarkFloor   = .2f;     // one-pole coefficient, ~1.5 kHz
// Echo delay time (knob 4, hold-and-rotate on the echo page): 0.1..1 s,
// default 0.375 s. Fits the 1 s delay line.
static constexpr float kKidDelayMinSec = 0.1f;
static constexpr float kKidDelayMaxSec = 1.0f;
static constexpr float kKidDelayDefSec = 0.375f;
static constexpr float kKidMinTrimWindow = 0.01f; // trim window >= 1% of the recording
static constexpr size_t kKidMinLoopWindowFrames = 2400; // loop window >= 50 ms
static constexpr size_t kKidFileChunkFrames = 16384; // 32 KB per file-I/O chunk
// Streaming: per-voice chunk buffers, 8192 stereo frames (~170 ms) each.
static constexpr size_t kKidStreamChunkFrames = 8192;
static constexpr size_t kKidMaxStreams    = kKidMaxPoly;
static constexpr size_t kKidWaveSlices    = 15; // timing-display slices (white keys)
// controls-38 (Dec 5, Steve: "I like that"): long takes and the song.
// A hands-free CHOMPI take (three taps) that runs past the 7 s in RAM
// goes on writing to the card, up to 60 s; the song (yellow held 1 s, controls-41)
// writes the CHOMPI's whole output to the card, up to 3 minutes. Both
// pass through a 4 s ring in SDRAM, so a slow card write never stops
// the audio. They land on CHOMPI and play streamed from the card; RAM
// keeps the first 7 s as a preview (pitch, auto-trim).
static constexpr size_t kKidLongTakeFrames = 48000 * 60;
static constexpr size_t kKidSongFrames     = 48000 * 180;
static constexpr size_t kKidLongRingFrames = 48000 * 4;
static constexpr size_t kKidLongPeakFrames = 12000; // 0.25 s per level step
static constexpr size_t kKidLongPeaks      = kKidSongFrames / kKidLongPeakFrames;
static constexpr int    kKidTempTag        = -2; // stream tag: CHOMPI's long sound
// The live note (controls-43): the last two YIN windows of a recording in
// progress, mono, written in the ISR (the main loop reads the newer one).
static constexpr size_t kKidLiveRingFrames = 2 * kYinWindow;
static constexpr size_t kKidLiveHopFrames  = 4800;  // a check every 100 ms
static constexpr size_t kKidLiveHoldFrames = 12000; // dark after 0.25 s with no clear pitch

// Volume cap (see header comment). Knob 6 maps 0..1 -> gain 0..kKidMasterGainCap.
// controls-55 (Dec 14, Steve: "the volume should be a tad lower"):
// 0.7 -> 0.56, 2 dB down across the whole knob.
// controls-76 (Steve Dec 16: "initial volume is too high. we may also want
// to bring down max", "Queue both"): 0.56 -> 0.398, 3 dB down at the top
// (-8 dB); the knob starts 6 dB under that (-14 dB).
static constexpr float kKidMasterGainCap = 0.501f; // controls-77 (Steve: "maybe a notch louder all around"): -6 dB
static constexpr float kKidMasterBootGain = 0.2512f; // -12 dB: 6 dB under the top, where the knob starts
static constexpr float kKidHpGain        = 0.2f; // headphone out gain
static constexpr float kKidLineGain      = 0.3f; // master/line out gain
static constexpr float kKidAwakeFloor    = 4e-5f; // never exact silence (+-2e-5, about -94 dBFS)
static constexpr float kKidMicGain       = 3.0f; // mic preamp gain for recording
// controls-63: a 2nd-order (Butterworth) high-pass for the mic.
struct KidHighPass
{
    float b0 = 1.f, b1 = 0.f, b2 = 0.f, a1 = 0.f, a2 = 0.f;
    float x1 = 0.f, x2 = 0.f, y1 = 0.f, y2 = 0.f;
    void Init(float hz, float sr)
    {
        const float w = 2.f * 3.14159265f * hz / sr;
        const float cw = cosf(w), al = sinf(w) / (2.f * 0.70710678f);
        const float a0 = 1.f + al;
        b0 = (1.f + cw) * .5f / a0;
        b1 = -(1.f + cw) / a0;
        b2 = b0;
        a1 = -2.f * cw / a0;
        a2 = (1.f - al) / a0;
        x1 = x2 = y1 = y2 = 0.f;
    }
    inline float Process(float x)
    {
        const float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        x2 = x1; x1 = x; y2 = y1; y1 = y;
        return y;
    }
};
static constexpr float kKidMicMonitor    = 0.25f; // mic level in headphones while recording
static constexpr float kKidLineGainRec   = 1.0f; // line-in record gain
static constexpr float kKidLineMonitor   = 0.25f; // line-in level in headphones while recording

// Tempo (knob 1 while recording a loop).
static constexpr float kKidTempoMinBpm = 60.f;
static constexpr float kKidTempoMaxBpm = 140.f;
static constexpr float kKidTempoDefBpm = 100.f;

// Per-slot envelope (knobs 2/3, second page): attack = fade-in at the
// sample start, decay = fade-out at the sample end. Stored in seconds
// in the slot meta (kid_meta.dat v4). Knob position maps quadratically
// (pos^2) so the useful short times get most of the knob's travel.
// Attack 0 = immediate (a 2 ms de-click floor); decay defaults to a
// gentle 75 ms tail — not the abrupt ~5 ms cut the old fixed fade gave.
static constexpr float kKidAttackMinSec = 0.002f; // de-click floor
static constexpr float kKidAttackMaxSec = 1.0f;   // attack range 0..1 s
static constexpr float kKidDecayMinSec  = 0.005f; // decay range 5 ms..2 s
static constexpr float kKidDecayMaxSec  = 2.0f;
static constexpr float kKidDecayDefSec  = 0.075f;
// Fast release for a voice that is cut short (the same key pressed again
// while it still sounds): a short fade instead of a hard cut to zero, so
// there is no pop.
static constexpr float kKidFastReleaseSec = 0.004f;

// ---- a bounded stereo int16 buffer in SDRAM --------------------------------
struct KidBuffer
{
    int16_t* mem = nullptr; // stereo interleaved, capacity_frames * 2 int16
    size_t   capacity_frames = 0;
    volatile size_t length_frames = 0; // valid frames; main loop writes, ISR reads
    // Bumped on every Clear(). A voice remembers the generation it started
    // on; if the buffer is cleared under it (a new recording into temp, a
    // store into the slot), the voice stops reading instead of playing the
    // new data from its old position (garbled audio).
    volatile uint32_t gen = 0;
    // controls-79: note-by-note tuning, a step for each kKidTuneFrames of
    // the take (cents, -50..50), good while tune_gen == gen and tune_ok.
    int8_t* tune = nullptr;
    volatile uint32_t tune_gen = 0;
    volatile uint8_t tune_ok = 0;
    float tune_f0 = 0.f; // the take pitch it was worked out for
    // controls-80: a sung take (two or more notes one after another, not a
    // chord) and its pitch marks, good while marks_gen == gen and marks_ok.
    uint32_t* marks = nullptr;
    int8_t* note = nullptr; // the note sung at each tuning step (MIDI, -1 none)
    volatile uint32_t nmarks = 0;
    volatile uint32_t marks_gen = 0;
    volatile uint8_t marks_ok = 0;
    volatile uint8_t sung = 0;
    // controls-119: how much its grains lose moved up or down, as the gain
    // back to the recording's level at 2^(k/2 - 2)x; good while gm_gen == gen.
    float gm_tab[8] = {};
    volatile uint32_t gm_gen = 0;
    volatile uint8_t gm_ok = 0;

    void Init(int16_t* m, size_t cap)
    {
        mem = m;
        capacity_frames = cap;
        length_frames = 0;
    }
    inline bool   Empty() const { return length_frames == 0; }
    inline void   Clear()
    {
        length_frames = 0;
        gen = gen + 1;
    }
    inline size_t Length() const { return length_frames; }
};

// ---- per-slot / per-temp metadata ------------------------------------------
// source: where the sound came from (decides playback + storage).
enum class KidSlotSource : uint8_t { EMPTY = 0, MIC = 1, LOOP = 2 };

// sound_start/sound_end: detected sound boundaries (fractions of the
// recording), from the statistical auto-trim. start_trim/end_trim: the
// trim offsets (fractions of the full length) — preset by auto-trim,
// adjustable with knobs 2/3, inherited by a slot on store.
// has_pitch/pitch_freq/pitch_cents: YIN pitch detection, run when the
// recording stops (alongside auto-trim). pitch_freq is the median detected
// frequency (Hz); pitch_cents is its offset from the nearest semitone
// (-50..+50). The pitch feeds the pitch guide and, since controls-12,
// the autotune: in chromatic mode a new pitched sound starts with knob 1
// at the speed that puts it on the keys' notes (KidPage, TunedSpeedForBase).
// No confident pitch -> has_pitch false, 1x as before.
// volume: per-slot playback volume (0..3, default 1). Set by knob 6 in
// sample mode (selected slot, chromatic only) — press-and-turn — and by
// gentle auto-balance at store time (see BalanceGainForPeak); applied
// live in the voice mix, so a playing voice follows the knob; persisted
// in kid_meta.dat.
// attack/decay: per-slot envelope, seconds. Attack = fade-in at the
// sample start (0 = immediate, natural onset); decay = fade-out at the
// sample end (default 75 ms — a gentle tail). Set by knobs 2/3 on their
// envelope page (push either knob to switch from trim); applied live to
// the voice envelope, so a playing voice's tail follows the knob;
// persisted in kid_meta.dat.
// wave_peaks: per-slice peak amplitude (0..1, normalised to the loudest
// slice) for the timing display; cached so a streamed slot needs no file
// read to draw its waveform. file_frames: frames in the slot's WAV file
// (loop-sourced slots only; 0 for RAM slots).
// Per-sound playback settings that the knobs change but that aren't
// part of the recording: speed (knob 1 position) and FX (page, bypass,
// each page's amount). Each slot remembers its own (Dec 3, Steve: each
// sample keeps its own speed and FX; switching restores them). A new
// recording starts from the defaults (1x, FX off).
struct KidSoundSettings
{
    float   speed_knob = .5f;     // knob 1 position; .5 = 1x
    uint8_t fx_page = 0;
    uint8_t fx_bypass = 0;
    float   fx_amount[4] = {0.f, 0.f, 0.f, 0.f};
};

// controls-87 (Steve Dec 18: "why don't we have edits in perkey operate on
// last played sample? they'd stay edited in ram until you save."): a key's
// unsaved edits, kept in RAM when the focus moves on. parked: they are also
// in its slot meta, so the pad plays them out of focus (CHOMPI's copy was
// the key's own sound); otherwise (a dry take) only once it's back in focus.
struct KidPendEdit
{
    uint8_t on = 0, parked = 0;
    float st = 0.f, et = 0.f, atk = 0.f, dec = 0.f, speed = .5f, dial = .5f;
    float sv_st = 0.f, sv_et = 0.f, sv_atk = 0.f, sv_dec = 0.f, sv_speed = .5f; // as saved
};
struct KidSavedFields { float st, et, atk, dec, speed; };

struct KidSlotMeta
{
    KidSlotSource source = KidSlotSource::EMPTY;
    bool  has_sound = false;
    float sound_start = 0.f;
    float sound_end = 1.f;
    float start_trim = 0.f;
    float end_trim = 0.f;
    bool  has_pitch = false;
    uint8_t chord = 0;    // controls-79: the pitch is a strummed chord's root (in padding)
    float pitch_freq = 0.f;
    float pitch_cents = 0.f;
    float volume = 1.f;
    float attack = 0.f;
    float decay = kKidDecayDefSec;
    float wave_peaks[kKidWaveSlices] = {0.f};
    size_t file_frames = 0;
    KidSoundSettings settings;
};

// ---- a kept loop's layers on the card (controls-26) ------------------------
// Dec 5, Steve: "Look into it", then "Build it": a loop kept on a key also
// keeps its layers, so CHOMPI, then that key, puts it back in the looper
// with every layer (muted ones too) and its trim. kid_NN.lay holds this
// header, then each kept level, oldest first, the whole loop each
// (length_frames stereo int16 frames). kid_NN.wav (the loop as heard,
// trimmed) is still what a tap on the key streams.
struct KidLayerFileHeader
{
    char     magic[4];      // "KLAY"
    uint32_t version;       // 1
    uint32_t count;         // levels kept (first loop + layers), 1..10
    uint32_t mask;          // which levels are on
    uint32_t length_frames; // the whole loop, every level
    uint32_t start_frame;   // trim window
    uint32_t end_frame;
    uint32_t auto_end;      // auto trim's end (0 = the whole loop)
    uint32_t beat_frames;   // the loop's beat
    float    tempo_bpm;
    float    loop_vol;
    uint8_t  fx_pre;
    int8_t   shift_c[3];    // controls-79: levels 7-9's pitch (was reserved, 0)
    float    old_fade;      // controls-29..47: the loop fade; not read since
                            // controls-48 (the fade is the levels' age)
    uint8_t  flags;         // bit 0 = auto beat's beat (controls-31)
    uint8_t  layer_vol[9];  // controls-35: each level's volume x100 + 1
                            // (0 in older files = 1.0)
    uint8_t  beat_str;      // controls-40: auto beat strength x100 + 1
                            // (0 in older files = 75%)
    int8_t   shift_d;       // controls-79: level 10's pitch (was reserved, 0)
    // version 2 (controls-36): each level's own effects, played live
    uint8_t  fx_page[9];    // the page knob 4 last showed for it
    uint8_t  fx_amt[9][5];  // each page's amount x254 + 1 (0 = none),
                            // pages as kFxEcho.. (controls-37: five)
    uint8_t  bend[9];       // controls-45: each level's bend (0 = 1x, 1 = 2x,
                            // 2 = 0.5x, 3..5 the same backwards)
    uint8_t  reserved1;
    // version 3 (controls-48): the tenth level's, as above
    uint8_t  vol10;
    uint8_t  fx_page10;
    uint8_t  fx_amt10[5];
    uint8_t  bend10;
    // controls-53: each level's own length, 0 = the loop's, else the
    // loop's halved (code - 1) times; and where it began in that length,
    // in eighths of it. (Each level is still written the whole loop long,
    // repeating, so older firmware reads it as before.)
    uint8_t  len_code[10];
    uint8_t  head_code[10];
    int8_t   shift_a[4];    // controls-79: levels 1-4's pitch, semitones (was reserved, 0)
    // version 4 (controls-78): each level's trim, in beats of the loop:
    // its whole take and the part that plays (trim_hi 0 = not trimmed).
    uint8_t  take_beats[10];
    uint8_t  trim_lo[10];
    uint8_t  trim_hi[10];
    int8_t   shift_b[2];    // controls-79: levels 5-6's pitch
};
static_assert(sizeof(KidLayerFileHeader) == 192, "layer file header is 192 bytes");
// controls-123 (Steve Jan 2, "Sounds right, build it", to new loop saves
// keeping what he played, so knobs 2 and 3 work on a loop brought back):
// after the levels, a file whose header has flags bit 1 goes on with each
// level's take as played and its hits and turns, newest level first.
// Older firmware reads only the levels and stops there (the version stays
// 6); a file without the bit (every save before 123) comes back as before,
// its knobs 2 and 3 blinking amber.
struct KidHitTail
{
    char     magic[4];   // "KHIT"
    uint32_t n;          // levels with a take kept, below
    uint32_t hits1;      // the first loop's hits (when it's one of them)
    float    b1, P;      // its beat 1 and beat (frames)
    uint32_t avail;      // its take's length
    uint32_t on1[96];
    uint8_t  snd1[96];
};
struct KidHitRec // then that many of these, each followed by its take
{
    uint8_t  lv, kind;   // the level; 1 the first loop, 2 a layer
    int8_t   dens, sub;  // knob 3
    uint32_t off, frames; // where its take sits in a level buffer
    uint32_t L, n;
    float    P, k2, swing, sync, help; // knob 2
    uint8_t  at_start, pad[3];
    uint32_t on[96];     // a layer's hits, its sounds
    uint8_t  snd[96];
};
static_assert(sizeof(KidHitTail) == 504 && sizeof(KidHitRec) == 524, "hits tail");
static constexpr size_t kKidLayerHdrV1 = 64;  // version 1 files: the first 64
static constexpr size_t kKidLayerHdrV2 = 128; // version 2 files: the first 128
static constexpr size_t kKidLayerHdrV3 = 160; // version 3 files: the first 160
// controls-79: level i's pitch shift, in the bytes that were reserved (so
// older files read as no shift).
inline int8_t& KidHdrShift(KidLayerFileHeader& h, int i)
{
    if(i < 4) return h.shift_a[i];
    if(i < 6) return h.shift_b[i - 4];
    if(i < 9) return h.shift_c[i - 6];
    return h.shift_d;
}
// Level i's per-level bytes in the header (the tenth is in the v3 tail).
struct KidLayerHdrLevel { uint8_t* vol; uint8_t* page; uint8_t* amt; uint8_t* bend; };
inline KidLayerHdrLevel KidHdrLevel(KidLayerFileHeader& h, int i)
{
    if(i < 9) return {&h.layer_vol[i], &h.fx_page[i], h.fx_amt[i], &h.bend[i]};
    return {&h.vol10, &h.fx_page10, h.fx_amt10, &h.bend10};
}

// ---- stream channel (loop-sourced slot playback) ---------------------------
// One per voice (at most kKidMaxPoly). The main loop (PollStreams) fills
// the two chunk buffers from the slot's WAV file; the ISR only reads them.
// A channel is FREE -> ACTIVE (claimed by the main loop when a note starts)
// -> CLOSING (marked by the ISR when its voice ends) -> FREE (the main
// loop closes the file). File I/O never happens in the ISR.
// Pads a 32-byte-aligned FIL out to the next cache-line boundary.
#define KID_FIL_PAD(name) uint8_t name[(32 - sizeof(FIL) % 32) % 32]

struct KidStreamChannel
{
    enum class State : uint8_t { FREE, ACTIVE, CLOSING };
    State  state = State::FREE;
    int    slot = -1;
    // The SD driver cleans and then invalidates whole 32-byte cache lines
    // around the FIL's sector buffer. Aligning the FIL and padding it to a
    // line boundary keeps neighbouring fields (like the next channel's
    // state, which the audio ISR writes) out of those lines.
    alignas(32) FIL file;
    KID_FIL_PAD(file_pad_);
    uint32_t data_start = 0;   // byte offset of the data chunk in the file
    uint32_t total_frames = 0; // frames in the file
    int16_t* buf[2] = {nullptr, nullptr}; // chunk buffers (8192 frames each)
    int    chunk[2] = {-1, -1}; // chunk index in each buffer, -1 = empty
};

// ---- one voice -------------------------------------------------------------
struct KidVoice
{
    bool active = false;
    int  key = -1; // SwId of the key playing this voice
    const KidBuffer* src = nullptr; // RAM source (nullptr = sine / stream)
    int  stream_ch = -1; // >= 0: reads from this stream channel, not src
    int  slot = -1;      // slot this voice plays (-1 = temp / sine)
    bool is_temp = false;
    bool sine = false;
    bool oneshot = false; // mic slot: play once through, then stop
    bool held = false;    // one-shot whose key is still down: loops (Dec 3)
    bool wrapped = false; // a held one-shot has looped at least once
    bool sus = false;     // held: loop the tail slice below (smart sustain)
    float sus_ls = 0.f, sus_le = 0.f, sus_xf = 0.f, sus_lnk = 0.f, sus_lev = 0.f;
    float sus_step = 0.f, sus_off = 0.f; // controls-70: the slide so far
    float sus_gain = 1.f; // the held tail's slow fade
    float tmul = 1.f;     // controls-79: the note's tuning, eased
    // controls-80: a sung take plays as grains a period long, one per mark
    // in time (pos runs a frame a frame) and spaced for the pitch, so its
    // timing stays his and only the note changes.
    bool psola = false;
    float gr_next = 0.f;  // frames until the next grain starts
    uint32_t mk = 0;      // the mark at or before pos
    int32_t gr_mofs = 0;  // controls-110: held, grains sit this far off the marks
    bool gr_jump = false; //   since a loop pass, so they follow on from the blend
    float stk = 1.f, stk_t = 1.f; // controls-119: eased down under newer notes
    // controls-119 (Steve Dec 31: "i think higher notes might have lower
    // volume"): grains keep the tone's shape, so a note moved up loses what
    // sat under its new fundamental; it plays this much louder, set when it
    // starts from its take's table (gm_tab), so it's as loud as the take.
    float gm_g = 1.f;
    struct Grain { int32_t src; int32_t lo, hi; float ph, inc_l, inc_r, g; uint8_t half; };
    Grain gr[kKidGrains];
    uint8_t ngr = 0;
    float lvl = 0.f;      // controls-80: how loud it plays (its key's light)
    bool sus_keep = false; // let go mid-loop: keep looping while it fades
    bool soft_rel = false; // controls-111: let go of a held sound: the synth's fade
    bool tap_ring = false; // controls-112: a tap rings on past its recording
    bool retemp_fade = false; // controls-112: CHOMPI's changed copy, left: a short soft fade
    float sus_ph = 0.f; // controls-78: the right side's swing
    float sus_mod = 0.f, sus_lpa = 1.f, sus_yl = 0.f, sus_yr = 0.f; // ramp in, darkening
    bool looping = false; // loop-sourced slot: loops; re-press stops it
    double pos = 0.0;       // read position, stereo frames. Double: at
                            // very slow speeds a float position past a
                            // few seconds rounds the step (0.01 frame)
                            // away and the sound stalls or stair-steps.
    float speed = 1.f;      // signed playback speed; negative = reverse
    float ratio = 1.f;      // key transposition; speed = knob speed x ratio
    float own_speed = 1.f;  // per-key: the slot's own saved speed (signed)
    float start_frame = 0.f, end_frame = 0.f;
    // controls-43: a knob 1 jump crossfades from the old speed (a second
    // read head that fades out) instead of sliding through the notes.
    double xf_pos = 0.0;
    float xf_speed = 0.f;
    int xf_left = 0;        // frames of the crossfade left (0 = none)
    float env = 0.f;        // amplitude envelope 0..1
    float env_target = 0.f; // 1 = sounding, 0 = releasing
    bool  fast_release = false; // cut short: release in kKidFastReleaseSec
    uint32_t src_gen = 0;   // src->gen when the voice started
    float tail_frames = 0.f; // one-shot end fade length, source frames
    uint32_t seq = 0;       // start order (newest voice = highest), for
                            // the timing display's playhead
    bool at_end = false;    // controls-97: its end already counted (TrimPassEnd)
};

// A held key's sustain loop for one sound (a slot or the temp), worked
// out in the main loop for the sound's current trims and pitch. The key
// fields say which version of the sound it was computed for.
struct KidSustain
{
    uint32_t gen = 0, len = 0;
    int32_t  s = -1, e = -1;  // trim window, frames
    float    f0 = 0.f;        // detected pitch it used (0 = none)
    bool     ok = false;      // false: plain loop of the window
    bool     pitched = false;
    float    ls = 0.f, le = 0.f; // loop start / end, source frames
    float    xf = 0.f;           // crossfade before le, source frames
    float    lnk = 0.f;          // ln(gain) per source frame while held (<= 0)
    float    lev = 0.f;          // ln(level) slope across the loop: evens it out (any sign)
    float    step = 0.f, se = 0.f; // controls-70: a pluck's loop slides on by step a pass, its end up to se
};

// A look-ahead limiter (controls-54, the loop's record tap; controls-68
// also the output, Steve Dec 15: "if i smash a lot of keys i hear some
// clipping"). Up to 98% of top the sound passes untouched. Above that one
// gain for both sides turns it down: it looks 1 ms ahead (what comes out
// is 1 ms late) so it's down before the loud part arrives, holds and
// comes back slowly, so the wave keeps its shape and nothing is cut flat.
// The record tap holds 25 ms and comes back over 0.3 s. The output holds
// 0.5 s and comes back over about 2 s: a chord's beats would otherwise
// pump the gain up and down (six loud keys: 10% distortion at 25 ms, under
// 0.7% now). The output's old limiter rode the gain within each wave and
// rounded off every crest over 0.75: six loud keys came out with 17%.
struct KidLookLim
{
    static constexpr int kAhead = 48;           // looks 1 ms ahead
    const int kHold;                            // how long a peak holds, frames
    const float kRelease;                       // per frame, after the hold
    KidLookLim(int hold_frames, float release) : kHold(hold_frames), kRelease(release) {}
    float env = 0.f, g = 1.f;
    int hold = 0, at = 0;
    float dl[kAhead][2] = {};
    void Reset()
    {
        env = 0.f;
        g = 1.f;
        memset(dl, 0, sizeof(dl));
    }
    // il/ir may be ol/or (in place). The aim is 2% under top: a crest
    // still rising while the gain comes down can overshoot a hair.
    __attribute__((noinline)) void Run(const float* il, const float* ir, float* ol, float* orr,
                                       size_t n, float top)
    {
        const float aim = top * .98f;
        for(size_t i = 0; i < n; i++)
        {
            // controls-93 (Steve Dec 20: a pop, then "all keys are silent
            // until reboot"): a junk sample (huge, or not a number) set
            // the peak so high the gain stayed near zero for minutes.
            // Nothing real is ever this loud: it plays as silence.
            float xl = il[i], xr = ir[i];
            if(!(fabsf(xl) < 64.f)) xl = 0.f;
            if(!(fabsf(xr) < 64.f)) xr = 0.f;
            const float a = fmaxf(fabsf(xl), fabsf(xr));
            if(a >= env) { env = a; hold = kHold; }
            else if(hold > 0) hold--;
            else env *= kRelease;
            const float t = env > aim ? aim / env : 1.f;
            g = t < g ? fmaxf(t, g - 1.f / (float)kAhead) : t;
            const int j = at;
            const float dl0 = dl[j][0], dr0 = dl[j][1];
            dl[j][0] = xl;
            dl[j][1] = xr;
            at = j + 1 < kAhead ? j + 1 : 0;
            ol[i] = daisysp::fclamp(dl0 * g, -top, top);
            orr[i] = daisysp::fclamp(dr0 * g, -top, top);
        }
    }
};

struct KidKeyRequest
{
    enum class Type { START, STOP, STOP_ALL, RETEMP }; // RETEMP: controls-87
    Type type_ = Type::STOP_ALL;
    int  key_ = -1;
    int  midi_note_ = 60;
    int  stream_ch_ = -1; // stream channel claimed for this note (main loop)
    KidKeyRequest() {}
    KidKeyRequest(Type t, int k, int n, int s = -1)
        : type_(t), key_(k), midi_note_(n), stream_ch_(s) {}
};

// The note queue from the main loop (KidPage) to the audio interrupt
// (controls-16, Dec 4, Steve: the theremin "got stuck once").
// daisy::FIFO isn't safe across the interrupt: PushBack bumps its write
// index past the end and only then wraps it, so an audio interrupt that
// lands between the two sees a write index that the read index can never
// reach. It then pops stale requests forever (the audio freezes on its
// last buffer: a stuck tone), and a request can also be read before it
// is fully written (an old note-on in place of a note-off). This is a
// single-writer, single-reader ring: the writer fills the slot and only
// then publishes the new index (release), the reader sees the index
// before reading the slot (acquire), and neither index is ever out of
// range. Full: the request is dropped (KidPage's key watch re-sends a
// lost note-off).
template <typename T, uint32_t N>
class KidSpscQueue
{
public:
    bool Push(const T& t)
    {
        const uint32_t w = w_.load(std::memory_order_relaxed);
        const uint32_t next = (w + 1) % N;
        if(next == r_.load(std::memory_order_acquire))
            return false;
        buf_[w] = t;
        w_.store(next, std::memory_order_release);
        return true;
    }
    bool Pop(T* t)
    {
        const uint32_t r = r_.load(std::memory_order_relaxed);
        if(r == w_.load(std::memory_order_acquire))
            return false;
        *t = buf_[r];
        r_.store((r + 1) % N, std::memory_order_release);
        return true;
    }
    bool Empty() const
    {
        return r_.load(std::memory_order_acquire) == w_.load(std::memory_order_acquire);
    }
private:
    T buf_[N];
    std::atomic<uint32_t> w_{0};
    std::atomic<uint32_t> r_{0};
};

enum class KidLoopState { EMPTY, ARMED, RECORDING, PLAYING, PAUSED, OVERDUBBING };
enum class KidRecordSource : uint8_t { MIC, LINE_IN, RESAMPLE };

// Knob 4's effect pages (controls-37, Dec 5, Steve: most fun first;
// reverb its own effect; every effect set plays at once, stacked).
// controls-80 (Steve Dec 17: "the echo is too weak"): the echo's repeats,
// CHOMPI's (times the amount) and the layers' shared echo (out of it).
static constexpr float kKidWarbleTop = .85f;   // controls-80: the dial's strongest warble, full depth
// controls-81 (Steve Dec 17: "fx knob should stretch the echo the more you
// turn so you can dial in the right echo"): the echo's time steps with
// its amount, on the beat: a 16th, an 8th, a dotted 8th, a beat, two
// beats (those that fit the 1 s line). The amount's range (0..its dial
// top) is cut into that many equal zones.
// controls-91 (Steve Dec 20: "echo should increase in duration as you keep
// turning right and should start faster"): an eighth of a beat first.
static constexpr int kKidEchoSteps = 6;
static constexpr float kKidEchoBeats[kKidEchoSteps] = {.125f, .25f, .5f, .75f, 1.f, 2.f};
static constexpr float kKidEchoTop = .85f;      // the dial's echo at its strongest
static constexpr size_t kKidFoldPerBlock = 240; // controls-94: seam frames folded a block (10x the play head)
static constexpr float kKidEchoXfadeSec = .03f; // a new time crossfades in, no pitch glide
static constexpr float kKidEchoWet = .8f;      // was .5
static constexpr float kKidLayerEchoOut = .8f; // was .5
enum : int { kFxEcho = 0, kFxWarble = 1, kFxReverb = 2, kFxLofi = 3, kFxFilter = 4, kFxPages = 5 };
static constexpr float kKidReverbTime = .8f; // a big, dreamy space
static constexpr float kKidReverbMix = .7f;  // the wet share at full
// controls-92 (Steve Dec 20: "the samples can play in parallel, so it
// makes sense that the fx chains are parallel. once they stop sounding then
// they can be discarded ... let's say it's 4 and usr plays a 5th. i'd just
// drop the oldest played sample that's still ringing"): per-key, up to 4
// pads ring through effect chains of their own at once (2 while the audio
// interrupt is running hot). A chain is let go once its pad has no notes
// and its echo has died out (quiet for kKidPadFxQuietSec).
static constexpr int kKidPadFxChains = 4;
static constexpr int kKidPadFxMin = 2;
// controls-96: notes at once under load (see VoiceCap).
static constexpr float kKidVoiceLoadSoft = .65f;
static constexpr float kKidVoiceLoadHard = .8f;
static constexpr size_t kKidVoicesSoft = 7;
static constexpr size_t kKidVoicesHard = 4;
// controls-97: a block this close to its time cuts the oldest note.
static constexpr float kKidShedLoad = .9f;
static constexpr float kKidPadFxLoadCap = .8f;   // over this share of a block: 2 chains
static constexpr float kKidPadFxQuietSec = 1.1f;
static constexpr float kKidPadFxFadeSec = .005f; // a dropped pad fades out this fast
// controls-93: a reverb's 32768-word line is cleared this much a block.
static constexpr size_t kKidRevClearPart = 4096;

// Main-loop code that runs rarely: kept small (the ISR's stays fast).
#define KID_SMALL __attribute__((noinline, optimize("Os")))
// controls-114: main-loop work (no audio) built for size, to make room.
#define KID_OS __attribute__((optimize("Os")))
#if defined(__clang__)
#define KID_NOCLONE
#else
#define KID_NOCLONE __attribute__((noclone))
#endif

class KidEngine
{
public:
    // controls-36: a loop layer's effects (see lfx_), and as played.
    struct LayerFx { float amt[kFxPages]; float cur[kFxPages]; uint8_t page; };
    static constexpr float kFilterFadeGain = 25.f; // controls-86: the filter is all in .04 from its middle
    struct LayerFxRt { uint8_t on; float drive, q, comp, echo, rev, dry, fmix; DjFilter* f; Warble* w; };
    KID_SMALL KidEngine() {} // (its member set-up, once at power on, built for size)
    ~KidEngine() {}

    KID_SMALL void Init(float samplerate,
              daisysp::Reverb* reverb,
              chompi::InterpolatedDelayLine::AudioSample* del_mem,
              int16_t* slot_mem, // kKidNumSlots * kKidSlotFrames * 2 int16
              int16_t* temp_mem,
              int16_t* loop_mem, // kKidLoopLevels * kKidLoopFrames * 2 int16
              int16_t* stream_mem, // kKidMaxStreams * 2 * kKidStreamChunkFrames * 2
              int16_t* preroll_mem = nullptr) // kKidSlotFrames * 2 int16
    {
        sr_ = samplerate;
        for(int i = 0; i <= 257; i++) // controls-80: grain windows
            hann_[i] = i >= 256 ? 1.f : .5f - .5f * cosf(3.14159265f * (float)i / 256.f);

        for(size_t s = 0; s < kKidNumSlots; s++)
            slots_[s].Init(&slot_mem[s * kKidSlotFrames * 2], kKidSlotFrames);
        temp_.Init(temp_mem, kKidSlotFrames);
        if(preroll_mem != nullptr)
            preroll_.Init(preroll_mem, kKidSlotFrames);
        lvl_pool_ = loop_mem;
        for(int i = 0; i < kKidLoopLevels; i++)
            lvl_mem_[i] = &loop_mem[(size_t)i * kKidLoopFrames * 2];
        loop_mix_mem_ = &loop_mem[(size_t)kKidLoopLevels * kKidLoopFrames * 2];
        loop_.Init(lvl_mem_[0], kKidLoopFrames);
        ResetLoopLevels();
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            streams_[c].buf[0] = &stream_mem[(c * 2 + 0) * kKidStreamChunkFrames * 2];
            streams_[c].buf[1] = &stream_mem[(c * 2 + 1) * kKidStreamChunkFrames * 2];
            streams_[c].chunk[0] = streams_[c].chunk[1] = -1;
            streams_[c].state = KidStreamChannel::State::FREE;
            streams_[c].slot = -1;
        }

        reverb_ = reverb;
        InitReverb(reverb_, samplerate);
        reverb_->SetAmount(0.f);

        del_.Init(del_mem, kKidDelayFrames);
        del_.SetDelay(delay_time_ * sr_); // default 0.375 s echo

        filter_.Init(samplerate);
        filter_.SetControl(.5f);
        filter_.SetRes(filter_res_);
        for(size_t q = 0; q < kKidNumSlots; q++) PadFxForget((int)q); // controls-92

        warble_.Init(samplerate);
        warble_.SetFreq(0.f);
        warble_.SetDepth(warble_depth_);
        for(int b = 0; b <= kKidLoopLevels; b++)
        {
            lfilt_[b].Init(samplerate);
            lfilt_[b].SetControl(.5f);
            if(lwarb_ != nullptr)
            {
                lwarb_[b].Init(samplerate);
                lwarb_[b].SetFreq(0.f);
            }
        }

        dcblock_mic_.Init(samplerate);
        mic_hp_.Init(80.f, samplerate);
        dcblock_line_l_.Init(samplerate);
        dcblock_line_r_.Init(samplerate);

        out_lim_.Reset();
        rec_lim_.Reset(); // controls-54

        // defaults (knobs at boot)
        speed_ = 1.f; reverse_ = false; speed_glide_ = 1.f;
        fx_page_ = 0;
        for(int p = 0; p < kFxPages; p++) fx_amount_[p] = fx_cur_[p] = FxNeutral(p);
        fx_bypassed_ = false;
        loop_speed_ = 1.f; loop_reverse_ = false; loop_speed_glide_ = 1.f;
        // controls-76: the page sets its knobs before this runs at power
        // on, so the boot volume is set here too (it was 0.7, -3 dB, not
        // the knob's 0.39: the "initial volume is too high" Steve heard).
        master_vol_ = master_vol_target_ = kKidMasterBootGain;
        loop_vol_ = .8f; loop_vol_target_ = .8f;
        selected_slot_ = 0;
        picked_ = false;
        per_key_mode_ = false;
        tempo_bpm_ = kKidTempoDefBpm;
        loop_tempo_bpm_ = kKidTempoDefBpm;
        temp_waiting_ = false;
        temp_origin_ = -1; temp_edited_ = false;
        recording_ = false; record_source_ = KidRecordSource::MIC;
        loop_state_ = KidLoopState::EMPTY;
        loop_pos_ = 0.f;
        loop_start_frame_ = 0; loop_end_frame_ = 0;
        loop_start_beat_ = 0; loop_end_beat_ = 0;
        close_pending_ = false; close_target_frames_ = 0;
        close_len_ = 0; close_bf_ = 0; loop_bf_ = 0; onset_count_ = 0;
        loop_blank_from_ = 0;
        rec_env_ = rec_env_target_ = 1.f;
        for(size_t s = 0; s < kKidNumSlots; s++)
            slot_meta_[s] = KidSlotMeta();
        temp_meta_ = KidSlotMeta(); temp_vol_set_ = false;

        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            voices_[i].active = false;
            voices_[i].key = -1;
            voices_[i].stream_ch = -1;
            voices_[i].env = 0.f;
            voices_[i].env_target = 0.f;
        }

        load_slot_ = 0;
        load_open_ = false;
        store_active_ = false;
        store_kind_ = StoreKind::NONE;
    }

    // ---- the tape synth (empty keys) ----
    // controls-78 (Steve Dec 16: "we might also bring back the tape default
    // synth. the prob with theremin is that it's not supposed to be played
    // in chords"): an empty key plays the stock CHOMPI tape sound, a 3 s
    // triangle at middle C with its left side 1% sharp, flat for half a
    // second, then fading. Held, it sustains (loops its flat part); let go,
    // it fades out softly.
    static constexpr size_t kSynthFrames = 144000;  // 3 s
    static constexpr float  kSynthFlatEnd = 24000.f; // where the fade begins
    // 100 cycles of the right side = 101 of the left: jumping back this far
    // lands on the very same waveform on both sides.
    static constexpr double kSynthLoop = 100.0 * 48000.0 / (.5 * 523.2511);
    static constexpr float  kSynthAtk = .12f, kSynthRel = .12f; // soft in and out
    void SetSynthMem(int16_t* m)
    {
        synth_buf_.Init(m, kSynthFrames);
        const float kTwoPi = 6.2831853f;
        float ra = 1.f, rb = 0.f;
        const float inc_r = .5f * 523.2511f * (kTwoPi / sr_);
        const float inc_l = inc_r * 1.01f;
        for(size_t i = 0; i < kSynthFrames; i++)
        {
            const float env = i > 24000 ? expf(-0.00007195578f * (float)(i - 24000)) : 1.f;
            const float gain = i < 2000 ? (float)i / 2000.f : 1.f;
            ra += inc_l;
            if(ra >= kTwoPi) ra -= kTwoPi;
            rb += inc_r;
            if(rb >= kTwoPi) rb -= kTwoPi;
            const float tl = 2.f * fabsf(ra / kTwoPi - .5f) - 1.f;
            const float tr = 2.f * fabsf(rb / kTwoPi - .5f) - 1.f;
            synth_buf_.mem[2 * i] = (int16_t)(gain * .4f * tl * env * 32767.f);
            synth_buf_.mem[2 * i + 1] = (int16_t)(gain * .4f * tr * env * 32767.f);
        }
        synth_buf_.length_frames = kSynthFrames;
    }

    // ---- UI-facing setters (main loop; plain float writes, ISR-safe) --------
    // ---- speed knob curve (knob 1 and the loop's knob 5) ----
    // Centre = 1x (the kid default), right half 1x..2x as before. The
    // left half reaches TAPE's low end (Dec 3, Steve: "doesn't go down
    // to low frequencies the way it does in tape"): it slows smoothly
    // to a near-stop and turns around through zero, and reverse then
    // speeds up to 2x, like TAPE (Dec 3, Steve: "reverse also seems
    // weird ... it stops varying pitch when it's going backwards" —
    // reverse was only the last 8 clicks and topped out at 1x).
    //   1.00 .. 0.50  forward 1x .. 2x      (log, as before)
    //   0.50 .. 0.35  forward 1x .. 0.5x    (log)
    //   0.35 .. 0.22  forward 0.5x .. 0.01x (linear, TAPE's bottom)
    //   0.22 .. 0     reverse 0.01x .. 2x   (the same shape, mirrored:
    //                 linear to 0.5x, log to 1x, log to 2x)
    static constexpr float kSpeedRevEdge = .22f;
    static constexpr float kSpeedHalfEdge = .35f;
    static constexpr float kSpeedMin = .01f;
    // controls-43 (Steve Dec 9): knob 1 reaches 4x for a take held in
    // memory, 2x for one played from the card (a long take), which reads
    // the card faster as it speeds up. Past the knob's old end (1 = 2x)
    // the same log curve runs on to 1.5 = 4x; the loop's knob stops at 1.
    static constexpr float kSpeedTopRam = 4.f;
    static constexpr float kSpeedTopCard = 2.f;
    // controls-43 (Steve Dec 9: "we just want to swap quickly (avoiding
    // any artifacts) not glide"): knob 1's octave clicks jump. Call after
    // the knob is set; the voices crossfade from the old speed.
    inline void SnapSpeed() { speed_snap_ = true; }
    // controls-94: knob 1 is on another sound now: its speed, at once.
    inline void JumpSpeedKnob(float v)
    {
        SetSpeedKnob(v);
        speed_jump_ = true;
    }
    static constexpr float kKnobTop = 1.5f;
    // The slow end (0.01x .. 0.5x), t = 0 at the slowest. Logarithmic,
    // so every knob click is the same pitch step (Steve Dec 3: "the knob
    // gets quantized" at very low speeds — the old linear map jumped
    // 0.01x -> 0.05x -> 0.09x, over two octaves on the first click).
    static float SlowSpeed(float t)
    {
        return kSpeedMin * powf(.5f / kSpeedMin, daisysp::fclamp(t, 0.f, 1.f));
    }
    static float SlowSpeedToT(float ratio)
    {
        const float r = daisysp::fclamp(ratio, kSpeedMin, .5f);
        return logf(r / kSpeedMin) / logf(.5f / kSpeedMin);
    }
    // Knob step per click for the speed knobs: .01, but finer in the slow
    // zone (0.01x .. 0.5x, either direction) so a click there is under
    // 2 semitones. The zone is judged both where the knob is and where a
    // coarse step would land, so the click into the zone is fine too.
    static bool InSlowZone(float v)
    {
        return v < kSpeedHalfEdge && v > kSpeedRevEdge * (1.f - .35f);
    }
    static float SpeedKnobStep(float v, int dir)
    {
        const float probe = v + (float)dir * .01f;
        if(!InSlowZone(v) && !InSlowZone(probe))
            return .01f;
        // Reverse's slow zone is narrower on the knob, so finer steps.
        return (v < kSpeedRevEdge || probe < kSpeedRevEdge) ? .002f : .0033f;
    }
    static float KnobToSpeed(float v, bool* reverse)
    {
        v = daisysp::fclamp(v, 0.f, kKnobTop);
        if(v < kSpeedRevEdge)
        {
            *reverse = true;
            const float u = (kSpeedRevEdge - v) / kSpeedRevEdge; // 0 at edge, 1 at end
            if(u < .35f)
                return SlowSpeed(u / .35f);
            if(u < .65f)
                return powf(2.f, (u - .65f) / .3f);       // .5x .. 1x
            return powf(2.f, (u - .65f) / .35f);          // 1x .. 2x
        }
        *reverse = false;
        if(v < kSpeedHalfEdge)
            return SlowSpeed((v - kSpeedRevEdge) / (kSpeedHalfEdge - kSpeedRevEdge));
        if(v < .5f)
            return powf(2.f, (v - .5f) / (.5f - kSpeedHalfEdge));
        return powf(2.f, (v - .5f) * 2.f);
    }
    // Inverse of the forward part (for syncing the knob to a quantized
    // ratio).
    static float SpeedToKnob(float ratio)
    {
        if(ratio >= 1.f)
            return daisysp::fclamp(.5f + log2f(ratio) * .5f, .5f, kKnobTop);
        if(ratio >= .5f)
            return .5f + log2f(ratio) * (.5f - kSpeedHalfEdge);
        return kSpeedRevEdge + SlowSpeedToT(ratio) * (kSpeedHalfEdge - kSpeedRevEdge);
    }

    // Knob position for a signed speed (negative = reverse): the exact
    // inverse of KnobToSpeed over the whole knob, reverse included.
    static float SignedSpeedToKnob(float signed_ratio)
    {
        if(signed_ratio >= 0.f)
            return SpeedToKnob(signed_ratio);
        const float r = daisysp::fclamp(-signed_ratio, kSpeedMin, 2.f);
        float u; // 0 at the reverse edge, 1 at the far end (2x reverse)
        if(r <= .5f)
            u = .35f * SlowSpeedToT(r);
        else if(r <= 1.f)
            u = .65f + .3f * log2f(r);
        else
            u = .65f + .35f * log2f(r);
        return daisysp::fclamp(kSpeedRevEdge - u * kSpeedRevEdge, 0.f, kSpeedRevEdge);
    }
    // Knob 1's tuning path (plain turns): a position in semitones, so
    // every click moves the pitch the same musical amount wherever the
    // knob is (Dec 3, Steve: "tuning is too coarse. can't find some
    // notes" — on the knob curve a click was up to 1.8 semitones below
    // 1x and in reverse). 0 = the slowest forward speed (0.01x), up =
    // faster; below 0 is reverse, getting faster further down. A click
    // is a quarter semitone from 0.25x to 2x (BendStep, controls-14),
    // and a whole semitone below 0.25x, so every note is reachable and
    // none is ever skipped.
    static constexpr float kTuneTop = 91.7262f; // 12*log2(2 / 0.01): 2x (and reverse's end)
    static constexpr float kTuneTop4 = 103.7262f; // 12*log2(4 / 0.01): 4x, forward only
    static constexpr float kTuneRevGap = .01f;  // keeps 0.01x reverse below 0
    static float TunePathFromSpeed(float signed_speed)
    {
        const float a = 12.f * log2f(daisysp::fclamp(fabsf(signed_speed), kSpeedMin,
                                                     signed_speed < 0.f ? 2.f : kSpeedTopRam) / kSpeedMin);
        return signed_speed < 0.f ? -a - kTuneRevGap : a;
    }
    static float SpeedFromTunePath(float p)
    {
        const bool rev = p < 0.f;
        const float a = daisysp::fclamp(rev ? -p - kTuneRevGap : p, 0.f, rev ? kTuneTop : kTuneTop4);
        const float sp = kSpeedMin * powf(2.f, a / 12.f);
        return rev ? -sp : sp;
    }
    // controls-14: knob 1 bends freely (no landing on notes), a quarter
    // semitone a click (four clicks = one note, an octave in 48).
    // controls-16 (Dec 4, Steve: "speed dial takes a long time to switch
    // from forward to reverse"): from 1x to reverse was about 150 clicks
    // (a quarter note a click all the way down to 0.25x). Now a quarter
    // note a click from 0.5x to 2x (the tuning range, an octave each
    // way), a note a click from 0.25x to 0.5x, and 4 notes a click below
    // 0.25x, where it's a growl, not a tune: about 85 slow clicks, and
    // a fast spin gets there in about 20.
    static constexpr float kBendFineFrom = .5f;  // quarter notes from here up
    static float BendStep(float p, int dir, float top_p = kTuneTop)
    {
        const float mag = fabsf(SpeedFromTunePath(p));
        const float step = mag >= kBendFineFrom - .0001f ? .25f
                         : (mag >= .2499f ? 1.f : 4.f);
        return daisysp::fclamp(p + (float)dir * step, -kTuneTop - kTuneRevGap, top_p);
    }
    // Autotune (controls-12, Dec 4, Steve: "autotune the mapping to
    // chromatic keyboard"): the knob-1 speed that makes a sound of pitch
    // base_midi play each chromatic key's labeled note. Key m plays
    // base + (m - 60) + 12*log2(speed) semitones, so the speed shifts the
    // sound by 60 - base, folded into one octave around 1x (-6..+6
    // semitones) so it changes the sound's character as little as
    // possible. The key named after the sound's own note plays it at
    // (almost) natural speed, with its cents corrected.
    static float TunedShiftForBase(float base_midi)
    {
        float d = 60.f - base_midi;
        d -= 12.f * floorf((d + 6.f) / 12.f); // into [-6, 6)
        return d;
    }
    static float TunedSpeedForBase(float base_midi)
    {
        return powf(2.f, TunedShiftForBase(base_midi) / 12.f);
    }
    // Every pitched sound is in tune (controls-41, Steve Dec 8: "auto
    // tune at sample time and all tunable samples are always in tune,
    // period"; modes differ only in how the keys play back). Knob 1 holds
    // the chromatic speed: the autotune times his own bend. The autotune
    // is a whole number of notes (folded into half an octave) plus the
    // cents that put the sound on its nearest note. A per-key pad takes
    // the whole notes back out (PadShiftForBase, always a whole number)
    // and keeps the cents, so it plays the note nearest the one he
    // recorded, exactly, plus only a bend he made, whichever mode he
    // recorded and saved in. The audio itself is never changed.
    static float PadShiftForBase(float base_midi)
    {
        return roundf(TunedShiftForBase(base_midi) + base_midi - roundf(base_midi));
    }
    static bool MetaBaseMidi(const KidSlotMeta& m, float* base)
    {
        if(!m.has_pitch || m.pitch_freq <= 0.f)
            return false;
        *base = 69.f + 12.f * log2f(m.pitch_freq / 440.f);
        return true;
    }
    // What a per-key pad divides knob 1's speed by. 1 with no pitch.
    static float MetaTune(const KidSlotMeta& m)
    {
        float base = 0.f;
        if(!MetaBaseMidi(m, &base))
            return 1.f;
        return powf(2.f, PadShiftForBase(base) / 12.f);
    }
    // The autotuned speed (knob 1's home). 1 with no pitch.
    static float MetaTunedSpeed(const KidSlotMeta& m)
    {
        float base = 0.f;
        if(!MetaBaseMidi(m, &base))
            return 1.f;
        return TunedSpeedForBase(base);
    }

    // controls-43: how fast knob 1 may go for what's on CHOMPI: 4x for a
    // take in memory, 2x for one streamed from the card or the theremin.
    inline float KnobOneTopSpeed() const
    {
        return (temp_waiting_ && !temp_.Empty() && !TempLong()) ? kSpeedTopRam : kSpeedTopCard;
    }
    void SetSpeedKnob(float v)
    {
        speed_ = KnobToSpeed(v, &reverse_);
    }
    inline float GetSpeedMagnitude() const { return speed_; }
    inline bool  GetReverse() const { return reverse_; }
    // Knob 1 while recording a loop: tempo, 60-140 BPM.
    inline void  SetTempoBpm(float bpm)
    {
        tempo_bpm_ = daisysp::fclamp(bpm, kKidTempoMinBpm, kKidTempoMaxBpm);
    }
    inline float GetTempoBpm() const { return tempo_bpm_; }
    inline float GetLoopTempoBpm() const { return loop_tempo_bpm_; }
    // Beat length in frames at a tempo (the snap grid + loop trim unit).
    inline size_t BeatFrames(float bpm) const
    {
        return (size_t)(sr_ * 60.f / bpm);
    }
    // Knob 5: loop speed, same curve as knob 1.
    void SetLoopSpeedKnob(float v)
    {
        loop_speed_ = KnobToSpeed(v, &loop_reverse_);
    }
    inline float GetLoopSpeedMagnitude() const { return loop_speed_; }
    inline bool  GetLoopReverse() const { return loop_reverse_; }
    // Set the loop speed directly from a ratio (forward only).
    // Used by the hold-and-rotate pitch quantize on knob 5 while the
    // loop is playing (TAPE quantizes the looper pitch too).
    void SetLoopSpeedRatio(float ratio)
    {
        loop_reverse_ = false;
        loop_speed_ = daisysp::fclamp(ratio, kSpeedMin, 4.f);
    }
    // Scrub while paused (like TAPE): accumulate knob turns; the audio
    // path converts them to a scrub speed each block, so the playhead
    // follows the knob and the audio under it is heard. The stored loop
    // speed is untouched, so resuming plays at the old speed from the
    // scrubbed position.
    void ScrubLoop(float turns)
    {
        if(loop_state_ != KidLoopState::PAUSED || loop_.Empty()) return;
        loop_scrub_turns_ += turns;
    }
    // ---- trim setters (per target; KidPage picks the target) ---------------
    // Fractions of the full recording length: start = cut from the start,
    // end = cut from the end. The two never cross: the window that is
    // left is always at least kKidMinTrimWindow of the recording (Dec 3:
    // they used to clamp at 0.9 each, so start + end could pass 1 and
    // the voice fell back to playing the WHOLE recording from the start
    // point — turning a trim knob far enough made the sound long again).
    // A voice already playing the target follows the new window live.
    static void ClampTrimPair(float* start, float* end)
    {
        *start = daisysp::fclamp(*start, 0.f, 1.f - kKidMinTrimWindow);
        *end = daisysp::fclamp(*end, 0.f, 1.f - kKidMinTrimWindow - *start);
    }
    inline void SetTempTrim(float start, float end)
    {
        ClampTrimPair(&start, &end);
        temp_meta_.start_trim = start;
        temp_meta_.end_trim = end;
        ApplyTrimToVoices(true, -1);
    }
    inline void SetSlotTrim(int slot, float start, float end)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        ClampTrimPair(&start, &end);
        slot_meta_[slot].start_trim = start;
        slot_meta_[slot].end_trim = end;
        ApplyTrimToVoices(false, slot);
    }
    // Move the window of every voice playing the temp (is_temp) or a
    // slot, so turning a trim knob is heard (and the playhead on the
    // keys stays inside the window) without retriggering. The render
    // clamps the read position into the new window.
    void ApplyTrimToVoices(bool is_temp, int slot)
    {
        const KidSlotMeta* meta = is_temp ? &temp_meta_ : &slot_meta_[slot];
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            KidVoice& v = voices_[i];
            if(!v.active || v.sine) continue;
            if(is_temp ? !v.is_temp : (v.is_temp || v.slot != slot))
                continue;
            float total = 0.f;
            if(v.stream_ch >= 0)
                total = (float)streams_[v.stream_ch].total_frames;
            else if(v.src != nullptr)
                total = (float)v.src->Length();
            if(total <= 0.f) continue;
            const float s = meta->start_trim * total;
            const float e = total - meta->end_trim * total;
            if(e <= s) continue;
            v.start_frame = s;
            v.end_frame = e;
        }
    }
    inline float GetTempTrimStart() const { return temp_meta_.start_trim; }
    inline float GetTempTrimEnd() const { return temp_meta_.end_trim; }
    inline float GetSlotTrimStart(int slot) const
    {
        return (slot >= 0 && slot < (int)kKidNumSlots)
                   ? slot_meta_[slot].start_trim : 0.f;
    }
    inline float GetSlotTrimEnd(int slot) const
    {
        return (slot >= 0 && slot < (int)kKidNumSlots)
                   ? slot_meta_[slot].end_trim : 0.f;
    }
    // Per-slot volume (0..3, default 1). Set by knob 6 press-and-turn
    // on the selected slot (chromatic only) and by auto-balance at
    // store time; applied live in the voice mix, so a playing voice
    // follows the knob. Persisted by SaveSlotMeta (KidPage saves it,
    // debounced, after the knob stops moving). The range is 0..3, not
    // 0..1: auto-balance may lift a quiet recording up to 3x, and the
    // knob can adjust a slot through that whole range — but the knob
    // position for the sample target is on the same 0..3 scale, so the
    // volume never jumps when the knob syncs to a boosted slot.
    inline void SetSlotVol(int slot, float v)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        v = daisysp::fclamp(v, 0.f, 3.f);
        slot_meta_[slot].volume = v;
    }
    inline float GetSlotVol(int slot) const
    {
        return (slot >= 0 && slot < (int)kKidNumSlots)
                   ? slot_meta_[slot].volume : 1.f;
    }
    // The waiting sound's volume (Dec 4, Steve: knob 6 press-and-turn
    // "should apply to the current loop or sample"). Same 0..3 scale as a
    // slot. Untouched, the sound plays at 1 and gets the gentle
    // auto-balance when it's kept; once turned, keeping it keeps the
    // volume he set.
    inline void SetTempVol(float v)
    {
        temp_meta_.volume = daisysp::fclamp(v, 0.f, 3.f);
        temp_vol_set_ = true;
    }
    inline float GetTempVol() const { return temp_meta_.volume; }
    inline void ResetTempVol()
    {
        temp_meta_.volume = 1.f;
        temp_vol_set_ = false;
    }
    // Per-slot envelope (seconds). Attack 0..1 s (0 = immediate, natural
    // onset); decay 5 ms..2 s (default 75 ms — a gentle tail). Set by
    // knobs 2/3 on their envelope page (temp / selected slot); applied
    // live to the voice envelope, so a playing voice's tail follows the
    // knob. Persisted by SaveSlotMeta (KidPage saves it, debounced,
    // after the knob stops moving).
    inline void SetTempAttack(float sec)
    {
        temp_meta_.attack = daisysp::fclamp(sec, 0.f, kKidAttackMaxSec);
    }
    inline void SetTempDecay(float sec)
    {
        temp_meta_.decay =
            daisysp::fclamp(sec, kKidDecayMinSec, kKidDecayMaxSec);
    }
    inline void SetSlotAttack(int slot, float sec)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        sec = daisysp::fclamp(sec, 0.f, kKidAttackMaxSec);
        slot_meta_[slot].attack = sec;
    }
    inline void SetSlotDecay(int slot, float sec)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        sec = daisysp::fclamp(sec, kKidDecayMinSec, kKidDecayMaxSec);
        slot_meta_[slot].decay = sec;
    }
    inline float GetTempAttack() const { return temp_meta_.attack; }
    inline float GetTempDecay() const { return temp_meta_.decay; }
    inline float GetSlotAttack(int slot) const
    {
        return (slot >= 0 && slot < (int)kKidNumSlots)
                   ? slot_meta_[slot].attack : 0.f;
    }
    inline float GetSlotDecay(int slot) const
    {
        return (slot >= 0 && slot < (int)kKidNumSlots)
                   ? slot_meta_[slot].decay : kKidDecayDefSec;
    }
    // Knob position (0..1) <-> envelope seconds. Quadratic (pos^2) so
    // the useful short times get most of the knob's travel.
    static float AttackFromKnob(float pos)
    {
        const float p = daisysp::fclamp(pos, 0.f, 1.f);
        return p * p * kKidAttackMaxSec;
    }
    static float KnobFromAttack(float sec)
    {
        return sqrtf(daisysp::fclamp(sec / kKidAttackMaxSec, 0.f, 1.f));
    }
    static float DecayFromKnob(float pos)
    {
        const float p = daisysp::fclamp(pos, 0.f, 1.f);
        return kKidDecayMinSec
               + p * p * (kKidDecayMaxSec - kKidDecayMinSec);
    }
    static float KnobFromDecay(float sec)
    {
        return sqrtf(daisysp::fclamp((sec - kKidDecayMinSec)
                                         / (kKidDecayMaxSec - kKidDecayMinSec),
                                     0.f, 1.f));
    }
    // The loop window as fractions of the loop: start point, and the
    // fraction cut from the end (same convention as the sample trims).
    inline float GetLoopTrimStartFrac() const
    {
        const size_t len = loop_.Length();
        return len > 0 ? (float)loop_start_frame_ / (float)len : 0.f;
    }
    inline float GetLoopTrimEndFrac() const
    {
        const size_t len = loop_.Length();
        return len > 0 ? 1.f - (float)loop_end_frame_ / (float)len : 0.f;
    }
    // Loop trim, fine (Steve Dec 3: "same fix for the tape loop" — the
    // loop trims like a sample now, not in whole-beat jumps). start and
    // end are POINTS in the loop (0..1). The window never collapses: it
    // stays at least kKidMinTrimWindow of the loop and at least
    // kKidMinLoopWindowFrames long; the moving point stops at the other
    // (move_end says which one is moving). The playhead follows live: if
    // the window moves off it, playback carries on from the new start.
    void SetLoopWindow(float start, float end, bool move_end)
    {
        const size_t len = loop_.Length();
        if(len == 0) return;
        size_t min_win = (size_t)(kKidMinTrimWindow * (float)len);
        if(min_win < kKidMinLoopWindowFrames) min_win = kKidMinLoopWindowFrames;
        if(min_win > len) min_win = len;
        size_t sf = (size_t)(daisysp::fclamp(start, 0.f, 1.f) * (float)len);
        size_t ef = (size_t)(daisysp::fclamp(end, 0.f, 1.f) * (float)len);
        if(ef > len) ef = len;
        if(move_end)
        {
            if(sf > len - min_win) sf = len - min_win;
            if(ef < sf + min_win) ef = sf + min_win;
        }
        else
        {
            if(ef < min_win) ef = min_win;
            if(sf + min_win > ef) sf = ef - min_win;
        }
        loop_start_frame_ = sf;
        loop_end_frame_ = ef;
        if(loop_pos_ < (float)loop_start_frame_ || loop_pos_ >= (float)loop_end_frame_)
            loop_pos_ = (float)loop_start_frame_;
    }
    // Hold knob 2 or 3 on the loop (Dec 4, Steve: "reseting trim on loop
    // should reset to the autoloop / autotime"): that point goes back to
    // where auto loop put it, exactly, in frames: the start to the top,
    // the end to the auto-loop length (or auto trim's end, if it cut a
    // late tap's dead air). The other point stays where he put it.
    void ResetLoopTrimPoint(bool end)
    {
        const size_t len = loop_.Length();
        if(len == 0) return;
        size_t min_win = (size_t)(kKidMinTrimWindow * (float)len);
        if(min_win < kKidMinLoopWindowFrames) min_win = kKidMinLoopWindowFrames;
        if(min_win > len) min_win = len;
        if(end)
        {
            size_t ef = (loop_auto_end_ > 0 && loop_auto_end_ <= len) ? loop_auto_end_ : len;
            if(ef < loop_start_frame_ + min_win) ef = loop_start_frame_ + min_win;
            if(ef > len) ef = len;
            loop_end_frame_ = ef;
        }
        else
        {
            size_t sf = 0;
            if(sf + min_win > loop_end_frame_)
                sf = loop_end_frame_ > min_win ? loop_end_frame_ - min_win : 0;
            loop_start_frame_ = sf;
        }
        if(loop_pos_ < (float)loop_start_frame_ || loop_pos_ >= (float)loop_end_frame_)
            loop_pos_ = (float)loop_start_frame_;
    }
    inline size_t GetLoopStartFrame() const { return loop_start_frame_; }
    inline size_t GetLoopEndFrame() const { return loop_end_frame_; }
    inline size_t GetLoopAutoEndFrame() const { return loop_auto_end_ > 0 ? loop_auto_end_ : loop_.Length(); }
    inline int LoopTotalBeats() const
    {
        const size_t bf = loop_bf_ > 0 ? loop_bf_ : BeatFrames(loop_tempo_bpm_);
        if(bf == 0 || loop_.Length() == 0) return 0;
        return (int)(loop_.Length() / bf);
    }
    inline size_t GetLoopWindowFrames() const
    {
        return loop_end_frame_ > loop_start_frame_
                   ? loop_end_frame_ - loop_start_frame_ : 0;
    }
    // ---- FX -----------------------------------------------------------------
    inline void SetFxPage(int p)
    {
        const int b = FxBuf();
        if(b >= 0) { lfx_[b].page = (uint8_t)(p % kFxPages); return; } // controls-36
        // controls-37: the effects stack, so a page change only moves
        // what the knob edits (no tails are cleared).
        fx_page_ = p % kFxPages;
    }
    // Each page's "no effect" amount: 0, except the filter, whose
    // middle is open (0 = dark low-pass, 1 = bright high-pass).
    static float FxNeutral(int page) { return (page % kFxPages) == kFxFilter ? .5f : 0.f; }
    // CHOMPI's reverb and the loop's are set up alike.
    static void InitReverb(daisysp::Reverb* r, float sr)
    {
        r->Init(sr);
        // controls-57 (Steve Dec 15: "when first turn fx to left there's a
        // lot of static but it goes away"): the reverb's memory isn't zeroed
        // at power on (fast RAM the start-up code leaves as it was), so the
        // first reverb turn played that leftover as noise until it rang out.
        r->Clear();
        r->SetInputGain(.3f);
        r->SetLowpass(1.f);
        r->SetTime(kKidReverbTime);
        r->SetDiffusion(.6f);
    }
    // The hold-and-rotate settings back to their defaults (reset all).
    void ResetFxParams()
    {
        SetDelayTime(kKidDelayDefSec);
        SetFilterRes(.35f);
        SetWarbleDepth(1.f);
    }
    inline int  GetFxPage() const
    {
        const int b = FxBuf();
        return b >= 0 ? lfx_[b].page : fx_page_;
    }
    // ---- controls-36: the loop's effects are each layer's own ----
    // While the knobs are on the loop, knob 4 edits one layer: the one
    // picked by a long press (under held yellow), else the newest. The
    // settings play live and are kept with the loop; nothing is baked.
    int FxBuf() const
    {
        if(!fx_on_loop_ || lvl_count_ < 1 || loop_.Empty()) return -1;
        const int i = (fx_layer_ >= 0 && fx_layer_ < lvl_count_) ? fx_layer_ : lvl_count_ - 1;
        return BufIdx(lvl_mem_[i]);
    }
    // Changes when knob 4's target or its settings change underneath it.
    uint32_t FxKey() const { return (fx_gen_ << 4) + (uint32_t)(FxBuf() + 1); }
    inline void SetFxLayer(int i) { fx_layer_ = i; }
    // Tests: a level's effect setting.
    float GetLayerFx(int i, int page) const
    {
        return (i >= 0 && i < lvl_count_) ? lfx_[BufIdx(lvl_mem_[i])].amt[page % kFxPages] : 0.f;
    }
    // The loop's echo (and the mixdown's) memory: two 1 s stereo lines.
    // controls-37: and the loop's reverb (the mixdown borrows it).
    void SetLoopEchoMem(InterpolatedDelayLine::AudioSample* live, InterpolatedDelayLine::AudioSample* mix,
                        daisysp::Reverb* rev = nullptr)
    {
        if(rev != nullptr)
        {
            InitReverb(rev, sr_);
            rev->SetAmount(1.f); // all wet: the layers' sends are its input
            lrev_ = rev;
        }
        ldel_.Init(live, kKidDelayFrames);
        mix_del_.Init(mix, kKidDelayFrames);
        ldel_ok_ = true;
        SetDelayTime(delay_time_);
    }
    // controls-81: the beat the echo steps on: the loop's, else the tempo.
    inline size_t EchoBeatFrames() const
    {
        if(!loop_.Empty() && loop_bf_ > 0) return loop_bf_;
        return BeatFrames(tempo_bpm_);
    }
    // How many of the echo's steps fit the delay line at this beat.
    inline int EchoZones() const
    {
        const size_t bf = EchoBeatFrames();
        int n = 0;
        while(n < kKidEchoSteps && (float)bf * kKidEchoBeats[n] <= (float)(kKidDelayFrames - 4)) n++;
        return n < 1 ? 1 : n;
    }
    // The step an echo amount sits on (-1: no echo).
    inline int EchoStep(float a) const
    {
        if(a <= .001f) return -1;
        const int n = EchoZones();
        // controls-91: each step gets the same turn of the dial. The dial
        // brings the echo in on a quarter sine (KidPage::FxOuterCurve), so
        // going by the amount itself rushed through the short steps and
        // sat on the longest for most of the turn.
        const float t = asinf(fminf(1.f, a * (1.f / kKidEchoTop))) * (2.f / 3.14159265f);
        const int z = (int)(t * (float)n);
        return z < 0 ? 0 : (z >= n ? n - 1 : z);
    }
    // Its time, in frames (fits the line).
    inline float EchoFrames(float a) const
    {
        const int z = EchoStep(a);
        if(z < 0) return delay_time_ * sr_;
        const float f = (float)EchoBeatFrames() * kKidEchoBeats[z];
        return fminf(fmaxf(f, 64.f), (float)(kKidDelayFrames - 4));
    }
    // Main loop: CHOMPI's echo and the loop's shared echo follow their
    // amounts (the loop's: its strongest layer echo). The ISR crossfades
    // to a new time over 30 ms, so a step never glides in pitch.
    KID_SMALL void PollEchoTime()
    {
        chompi_tap_.want = EchoFrames(fx_amount_[kFxEcho]);
        float mx = 0.f;
        for(int i = 0; i < lvl_count_; i++)
        {
            const float a = lfx_[BufIdx(lvl_mem_[i])].amt[kFxEcho];
            if(a > mx) mx = a;
        }
        loop_tap_.want = EchoFrames(mx);
    }
    // controls-93: written counts the frames put in the line since it was
    // last let go (Forget). A read further back than that plays silence,
    // so an echo line never has to be cleared (a whole line cleared
    // inside one audio block took longer than the block: a load spike).
    struct EchoTap
    {
        volatile float want = 0.f;
        float cur = 0.f, old = 0.f, x = 1.f;
        uint32_t written = 0;
        inline void Forget() { written = 0; }
        inline void Wrote() { if(written < kKidDelayFrames) written++; }
        inline float Gate(float d) const { return (d + 2.f) <= (float)written ? 1.f : 0.f; }
    };
    // ISR: one read of an echo line at its tap's time, crossfading from
    // the old time when it has just stepped.
    inline InterpolatedDelayLine::AudioSample TapRead(InterpolatedDelayLine& d, EchoTap& t, float xstep)
    {
        if(t.x >= 1.f && t.want > 0.f && t.want != t.cur)
        {
            t.old = t.cur > 0.f ? t.cur : t.want;
            t.cur = t.want;
            t.x = 0.f;
        }
        const float c = t.cur > 0.f ? t.cur : delay_time_ * sr_;
        InterpolatedDelayLine::AudioSample a = d.Read(c);
        const float g = t.Gate(c);
        if(t.x < 1.f)
        {
            const InterpolatedDelayLine::AudioSample o = d.Read(t.old);
            const float go = t.Gate(t.old) * (1.f - t.x);
            const float ga = g * t.x;
            a.l = (int16_t)((float)o.l * go + (float)a.l * ga);
            a.r = (int16_t)((float)o.r * go + (float)a.r * ga);
            t.x = fminf(1.f, t.x + xstep);
            return a;
        }
        if(g < 1.f) a.l = a.r = 0;
        return a;
    }
    inline float GetChompiEchoSec() const { return chompi_tap_.cur / sr_; }
    inline float GetLoopEchoSec() const { return loop_tap_.cur / sr_; }
    // Echo delay time, seconds (0.1..1, default 0.375). Set by holding
    // knob 4 and turning it on the echo page; live — the delay line
    // retunes as you turn. Session-only (resets to 0.375 s at boot).
    inline void SetDelayTime(float sec)
    {
        delay_time_ = daisysp::fclamp(sec, kKidDelayMinSec, kKidDelayMaxSec);
        del_.SetDelay(delay_time_ * sr_);
        if(ldel_ok_)
        {
            ldel_.SetDelay(delay_time_ * sr_);
            mix_del_.SetDelay(delay_time_ * sr_);
        }
    }
    inline float GetDelayTime() const { return delay_time_; }
    // Warble depth, 0..1 (default 1 = the full 100–980 sample delay
    // range). Set by holding knob 4 and turning it on the warble page;
    // live — the pitch excursion follows the knob. Session-only
    // (resets to 1 at boot).
    inline void SetWarbleDepth(float d)
    {
        warble_depth_ = daisysp::fclamp(d, 0.f, 1.f);
        warble_.SetDepth(warble_depth_);
    }
    inline float GetWarbleDepth() const { return warble_depth_; }
    // Filter resonance, 0..0.9 (default 0.35). Set by holding knob 4 and
    // turning it on the filter page; live — the filter follows the knob.
    // Session-only (resets to 0.35 at boot).
    inline void SetFilterRes(float r)
    {
        filter_res_ = daisysp::fclamp(r, 0.f, 0.9f);
        filter_.SetRes(filter_res_);
    }
    inline float GetFilterRes() const { return filter_res_; }
    inline void SetFxAmount(int page, float v)
    {
        const int b = FxBuf();
        if(b >= 0)
        {
            lfx_[b].amt[page % kFxPages] = daisysp::fclamp(v, 0.f, 1.f);
            loop_changed_ = true; // no longer the loop on its key
            return;
        }
        fx_amount_[page % kFxPages] = daisysp::fclamp(v, 0.f, 1.f);
    }
    inline float GetFxAmount(int page) const
    {
        const int b = FxBuf();
        return b >= 0 ? lfx_[b].amt[page % kFxPages] : fx_amount_[page % kFxPages];
    }
    inline void SetFxBypass(bool b) { fx_bypassed_ = b; }
    // controls-63 (Dec 15, Steve: "it seems like the fact that you can save
    // it means it should reset"): a sound brought to CHOMPI (or the
    // theremin) starts dry. A kept sound's effect is already baked into its
    // audio, so dry is its own effect. CHOMPI's effects only; a loop
    // layer's are its own and stay.
    void ResetSoundFx()
    {
        for(int p = 0; p < kFxPages; p++) fx_amount_[p] = FxNeutral(p);
        fx_page_ = 0;
        fx_bypassed_ = false;
        ResetFxParams();
        chompi_fx_dial_ = .5f;
    }
    // ---- controls-63: the dry take kept beside the wet copy ----
    // (Dec 15, Steve: "you could save original take and also cache fx in
    // another copy", "in general we should save dry takes so we can always
    // get back to original"). Knob 4's effect is the one edit a save
    // renders into a sound's audio; trims, volume, the fades and knob 1
    // are settings beside it. So a sound kept with an effect writes two
    // files: key_N.wav, the wet copy the key plays, and key_N.dry, the
    // take as it was (a WAV, with the knob 4 setting and the take's own
    // trims in a "kmet" chunk). After the save CHOMPI goes on holding the
    // dry take with knob 4 where it was; bringing the key back to CHOMPI
    // reads key_N.dry, so turning knob 4 to dry gives the original.
    // A sound kept dry is its own original: no .dry file. Long takes
    // (from the card) still bake, as before.
    inline void SetDryMem(int16_t* m) { dry_.Init(m, kKidSlotFrames); }
    // controls-78: the per-layer warble delay lines live in SDRAM. raw holds
    // kKidLoopLevels + 1 Warbles; built here, after the SDRAM is up.
    void SetWarbMem(void* raw)
    {
        Warble* w = static_cast<Warble*>(raw);
        for(int b = 0; b <= kKidLoopLevels; b++)
        {
            new(&w[b]) Warble();
            w[b].Init(sr_);
            w[b].SetFreq(0.f);
        }
        lwarb_ = w;
    }
    inline void SetChompiFxDial(float v) { chompi_fx_dial_ = v; }
    inline uint32_t DryRestoreCount() const { return dry_restore_count_; }
    inline float DryRestoreDial() const { return dry_restore_dial_; }
    inline bool DryLoading() const { return dry_loading_; }
    inline bool GetFxBypass() const { return fx_bypassed_; }
    inline void SetMasterVol(float v) { master_vol_target_ = daisysp::fclamp(v, 0.f, 1.f) * kKidMasterGainCap; }
    inline void SetLoopVol(float v)   { loop_vol_target_ = daisysp::fclamp(v, 0.f, 1.f); }
    inline void SetPlayVol(float v)   { play_vol_target_ = daisysp::fclamp(v, 0.f, 1.f); }
    inline float GetPlayVol() const   { return play_vol_target_; }
    inline float GetLoopVolTarget() const { return loop_vol_target_; }

    // ---- keyboard mode --------------------------------------------------------
    inline void SetPerKeyMode(bool per_key)
    {
        per_key_mode_ = per_key;
    }
    inline bool GetPerKeyMode() const { return per_key_mode_; }
    // controls-28: the pad a fresh take waiting on CHOMPI plays on in
    // per-key mode (-1: none). Set by the page each pass.
    inline void SetTempPad(int pad) { temp_pad_ = pad; }
    // Slot a key press plays: per-key mode = that key's own slot
    // (MIDI 48..72 -> slot 0..24); chromatic = the selected slot.
    inline int GetSlotForKey(int midi_note) const
    {
        if(per_key_mode_)
        {
            const int s = midi_note - 48;
            return (s >= 0 && s < (int)kKidNumSlots) ? s : 0;
        }
        return selected_slot_;
    }

    // ---- slots ---------------------------------------------------------------
    inline int  GetSelectedSlot() const { return selected_slot_; }
    inline bool SlotHasRecording(int s) const
    {
        return s >= 0 && s < (int)kKidNumSlots
            && slot_meta_[s].source != KidSlotSource::EMPTY;
    }
    inline KidSlotSource GetSlotSource(int s) const
    {
        return (s >= 0 && s < (int)kKidNumSlots)
                   ? slot_meta_[s].source : KidSlotSource::EMPTY;
    }
    inline const KidSlotMeta& GetSlotMeta(int s) const
    {
        static const KidSlotMeta empty_meta;
        return (s >= 0 && s < (int)kKidNumSlots) ? slot_meta_[s] : empty_meta;
    }
    inline const KidSlotMeta& GetTempMeta() const { return temp_meta_; }
    inline bool TempWaiting() const { return temp_waiting_; }
    // The waiting temp's pitch is known (detection ran). False while a
    // filled-buffer recording still waits for PollAutoTrim.
    inline bool TempPitchReady() const { return temp_waiting_ && !auto_trim_pending_ && !TempMelodyPending(); }
    inline uint32_t MelodyCount() const { return melody_count_; }
    inline float GetTempSeconds() const { return (float)temp_.Length() / sr_; }
    // Seconds of room left in the 7 s temp buffer while recording.
    inline float TempSecondsLeft() const
    {
        if(lt_mode_ == 1) // controls-38: a hands-free take runs to 60 s
            return (float)(kKidLongTakeFrames - (lt_spill_ ? lt_base_ + lt_w_ : temp_.Length())) / sr_;
        return (float)(temp_.capacity_frames - temp_.Length()) / sr_;
    }

    // Base pitch (MIDI note, float) for the pitch guide: the detected
    // pitch of the current sound — the waiting temp, else the selected
    // slot. Returns false if that sound has no detected pitch, in which
    // case the guide shows neutral (nothing lit — do not guess). An empty
    // slot (sine) returns middle C (60): the sine is exactly in tune.
    // The guide adds the knob-1 shift on top of this base.
    bool GetGuideBaseMidi(float* midi) const
    {
        const KidSlotMeta* meta = nullptr;
        const bool temp = temp_waiting_ && !temp_.Empty();
        if(temp)
            meta = &temp_meta_;
        else
            meta = &slot_meta_[selected_slot_];
        if(meta == nullptr || midi == nullptr)
            return false;
        // The temp's meta never gets a source (that is set when it is
        // stored), so the EMPTY check must not apply to it — before Dec 3
        // it did, and the guide stayed dark for a fresh recording, the
        // very moment you'd want to tune it (Steve: the tuner "just never
        // seemed to work").
        if(!temp && meta->source == KidSlotSource::EMPTY)
        {
            // No sample: the sine is always exactly on-note (synthesized
            // at the key's pitch), so there is nothing to tune. Don't show
            // the pitch guide for an empty slot.
            return false;
        }
        if(!meta->has_pitch)
            return false;
        *midi = 69.f + 12.f * log2f(meta->pitch_freq / 440.f);
        return true;
    }

    // The live speed/FX settings, mirrored here by the page whenever they
    // change, so a store can give them to the slot it writes.
    inline void SetCurrentSettings(const KidSoundSettings& st) { cur_settings_ = st; }
    inline const KidSoundSettings& GetSlotSettings(int slot) const
    {
        static const KidSoundSettings kDefault;
        if(slot < 0 || slot >= (int)kKidNumSlots) return kDefault;
        return slot_meta_[slot].settings;
    }
    // Remember the live settings on a slot (main loop; the caller asks
    // for the deferred meta save).
    inline void SetSlotSettings(int slot, const KidSoundSettings& st)
    {
        if(slot >= 0 && slot < (int)kKidNumSlots && SlotHasRecording(slot))
            slot_meta_[slot].settings = st;
    }

    // Tap, then hold CHOMPI 2 s: throw the waiting sound away. Its notes
    // stop; the keys go back to the picked sound (or the synth).
    void DiscardTemp()
    {
        if(!temp_waiting_ || bake_kind_ == BakeKind::TEMP) return;
        temp_waiting_ = false;
        temp_origin_ = -1; temp_edited_ = false;
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
    }
    // Select a slot for playback. Discards a waiting temp recording (per brief).
    void SelectSlot(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        selected_slot_ = slot;
        picked_ = true;
        temp_waiting_ = false;
        temp_origin_ = -1; temp_edited_ = false;
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
    }
    // controls-55 (Dec 14, Steve: "i don't think it should remember the
    // last selected sample when it boots"): once the keys are loaded,
    // nothing is picked, so the keys play the theremin (an empty key,
    // the highest one, as when CHOMPI is emptied). It used to be key 1.
    void BootSelectEmpty()
    {
        if(picked_ || temp_waiting_) return;
        int e = (int)kKidNumSlots - 1;
        while(e > 0 && SlotHasRecording(e)) e--;
        selected_slot_ = e;
    }
    // controls-77: unsaved work isn't kept over a restart any more
    // (controls-66 and 72 are off); a copy left on the card by 66 to 76
    // is removed at power on.
    KID_SMALL void BootDropUnsaved()
    {
        f_unlink("chompi.wav");
        f_unlink("loop.lay");
    }
    inline bool ReopenWasKept() const { return reopen_slot_ == (int)kKidNumSlots; }
    // The sound the knobs edit, or -1. Chromatic: the selected slot.
    // Per-key: the slot picked with CHOMPI + key (or just stored), so
    // the knobs never edit a sound nobody chose (Dec 3, Steve: "i want
    // to be able to adjust samples from per-key mode", option 1).
    // controls-24 (Dec 5, Steve: "yeah let's try this", the CHOMPI
    // workbench): the knobs edit only what's on CHOMPI, never a kept
    // sound in place, so there is no edit slot any more.
    inline int GetEditSlot() const { return -1; }
    // The kept sound the keys play when nothing is on CHOMPI (one sound
    // across the keys), or -1: its saved pitch is what knob 1 shows.
    inline int GetPlaySlot() const
    {
        return (!per_key_mode_ && SlotHasRecording(selected_slot_)) ? selected_slot_ : -1;
    }
    // The key whose sound was copied onto CHOMPI to edit, or -1 (a new
    // recording, or nothing on CHOMPI).
    inline int GetTempOrigin() const { return temp_waiting_ ? temp_origin_ : -1; }
    // controls-46 (Dec 13, Steve: "Sounds right"): a sound brought from a
    // key and then changed with a knob is an unsaved edit: CHOMPI breathes
    // blue as for a fresh take, and a 2 s hold can write it over a key.
    // Bringing, saving or a new take ends it.
    // controls-77 (Steve Dec 16: "the thrub should be smart enough to know
    // if i've returned to the same state"): it breathes only while what's
    // on CHOMPI differs from its key: turned back to the same click, or
    // tapped back to the key's own setting, it stops.
    // controls-112 (Steve Dec 30: A A B cut A's ring off; "All three"):
    // per-key, the pad CHOMPI's sound came from plays CHOMPI's copy only
    // once it's been changed (a knob turned, or its volume); untouched, it
    // plays its own saved sound, so playing another pad can't cut it.
    inline bool PadPlaysCopy(int slot) const
    {
        if(temp_origin_ < 0) return slot == temp_pad_;
        return slot == temp_origin_ && slot < (int)kKidNumSlots
            && (temp_edited_ || fabsf(temp_meta_.volume - slot_meta_[slot].volume) > 1e-4f);
    }
    inline bool TempEdited() const
    {
        return temp_waiting_ && temp_origin_ >= 0 && temp_edited_ && TempDiffers();
    }
    KID_SMALL bool TempDiffers() const
    {
        // A key's sound always comes to CHOMPI dry (its effects are baked
        // in), so an effect away from dry is a change; the rest compares
        // with what the key keeps.
        // controls-87: with the key's edits kept in RAM, what it has on
        // the card.
        const KidSavedFields k = SavedFields(temp_origin_);
        const KidSoundSettings& a = cur_settings_;
        auto ne = [](float x, float y) { return fabsf(x - y) > 1e-4f; };
        if(ne(temp_meta_.start_trim, k.st) || ne(temp_meta_.end_trim, k.et)
           || ne(temp_meta_.attack, k.atk) || ne(temp_meta_.decay, k.dec)
           || ne(a.speed_knob, k.speed))
            return true;
        for(int i = 0; i < kFxPages; i++)
            if(ne(fx_amount_[i], FxNeutral(i))) return true;
        return false;
    }
    // controls-99 (Steve Dec 21: "i don' think edits should require a long
    // press", "that rule makes sense for wavs, but i'm thinking about
    // metadata only", then "Yes, tap saves"): CHOMPI holding its own key's
    // audio with only settings changed (knob 1, the trims and fades,
    // volume; knob 4 dry), a tap on that key saves them. Only the settings
    // file changes: the key's audio is the same audio, so nothing is moved
    // aside and no wav is written. An effect on CHOMPI, a dry take or a
    // long sound still needs the 2 s hold (new audio). Safe from the ISR:
    // RAM only; the card write runs in PollSaveMeta.
    bool TapSaveSettings(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots || !temp_waiting_ || temp_origin_ != slot)
            return false;
        if(!SlotHasRecording(slot) || !TempIsSlotAudio() || FocusBusy())
            return false;
        if(store_active_ || store_request_slot_ >= 0 || IsBaking() || dry_writing_
           || dry_write_pending_ || tap_save_slot_ >= 0)
            return false;
        for(int i = 0; i < kFxPages; i++)
            if(fabsf(fx_amount_[i] - FxNeutral(i)) > 1e-4f) return false;
        KidSlotMeta& k = slot_meta_[slot];
        const bool vol = fabsf(temp_meta_.volume - k.volume) > 1e-4f;
        if(!TempEdited() && !vol)
            return false; // nothing to save: the tap just brings, as before
        k.start_trim = temp_meta_.start_trim;
        k.end_trim = temp_meta_.end_trim;
        k.attack = temp_meta_.attack;
        k.decay = temp_meta_.decay;
        k.volume = temp_meta_.volume;
        k.settings = cur_settings_;
        pend_[slot] = KidPendEdit();
        PadFxForget(slot);
        temp_edited_ = false;
        last_saved_slot_ = slot;
        tap_save_slot_ = slot;
        return true;
    }
    // controls-99 (Steve Dec 21: "i think the ux should be the same for fx
    // as for other metadata"): an effect edit, or edits on a dry take, also
    // save with a tap on CHOMPI's own key. That save is the hold's own keep:
    // the take before the effect goes to key_N.dry with knob 4's setting,
    // and the wet copy the key plays is written beside it (memory is gone
    // at power off, so the key plays it without the effect running). A long
    // sound, a fresh take or another key still needs the 2 s hold.
    bool TapKeepOk(int slot) const
    {
        return slot >= 0 && slot < (int)kKidNumSlots && temp_waiting_ && temp_origin_ == slot
            && SlotHasRecording(slot) && !TempLong() && TempEdited() && !FocusBusy()
            && !StorePending() && !IsBaking() && !dry_writing_ && !dry_write_pending_;
    }
    inline void MarkTempEdited()
    {
        TempUnalias(true); // controls-90 (Steve Dec 19: "Copy on first turn")
        if(temp_waiting_ && temp_origin_ >= 0) temp_edited_ = true;
    }
    // ---- controls-90: per-key, a pad's sound is copied on the first edit ----
    // (Steve Dec 19, asked "what's deal with extra copy in per key", then
    // "Copy on first turn"). A pad played in per-key comes to CHOMPI with
    // CHOMPI's buffer pointing at the key's own audio: nothing is copied.
    // The first knob edit copies it (the same audio, so notes ringing on it
    // go on), as does anything that writes CHOMPI's buffer or the key's.
    inline bool TempAliased() const { return temp_alias_ >= 0; }
    inline uint32_t TempCopyCount() const { return temp_copies_; }
    void TempUnalias(bool keep)
    {
        // controls-105: no MipDrop here. A knob turn copies the key's audio
        // over unchanged, so the smoothed copies still hold; they follow it
        // to CHOMPI's own memory. (104 dropped them on every knob edit, so
        // high keys played full rate while they were made again: Steve's
        // bell "gets loud and lower for a fraction of a second".) Whatever
        // really writes CHOMPI's audio drops them itself.
        if(temp_alias_ < 0) return;
        const int s = temp_alias_;
        if(keep)
        {
            const size_t n = temp_.length_frames;
            main_busy_ = true;
            std::copy(&slots_[s].mem[0], &slots_[s].mem[n * 2], &temp_own_[0]);
            main_busy_ = false;
            temp_copies_++;
        }
        const bool follow = keep && mip_buf_ == &temp_ && mip_src_ == temp_.mem;
        temp_.mem = temp_own_;
        if(follow) mip_src_ = temp_own_; // same audio, now in CHOMPI's memory
        temp_alias_ = -1;
    }
    // Every emptying of CHOMPI's buffer: first its generation (a voice on
    // it stops reading), then its own memory back.
    void TempClear()
    {
        MipDrop(&temp_); // controls-105
        temp_.Clear();
        TempUnalias(false);
        st_on_ = st_ok_ = false; // controls-121
    }
    // A key's audio is about to change: CHOMPI takes its own copy first.
    inline void SlotWillChange(int s)
    {
        MipDrop(&slots_[s]); // controls-104
        if(temp_alias_ == s) TempUnalias(true);
        PadFxForget(s); // controls-92: its effect goes with it
    }

    // ---- controls-87: per-key, the knobs follow the last pad played ----
    // (Steve Dec 18: "it's just natural to start playing with the knobs and
    // surprisingly they don't do anything to the sample you're playing on
    // per key unless you've selected it", then "Build it".) A press on a
    // lit sample pad puts its sound on CHOMPI as a bring does, but nothing
    // is cut: notes still ringing on CHOMPI's old copy move onto their own
    // key's sound first (RETEMP, in the audio interrupt), and the new pad's
    // first note plays from its key. The pad it leaves keeps its edits.
    inline KidSavedFields SavedFields(int s) const
    {
        const KidSlotMeta& k = slot_meta_[s];
        const KidPendEdit& p = pend_[s];
        if(p.on && p.parked) return {p.sv_st, p.sv_et, p.sv_atk, p.sv_dec, p.sv_speed};
        return {k.start_trim, k.end_trim, k.attack, k.decay, k.settings.speed_knob};
    }
    // A key with edits not yet saved (it breathes; a save clears them).
    inline bool SlotPending(int s) const
    {
        return s >= 0 && s < (int)kKidNumSlots && pend_[s].on && SlotHasRecording(s);
    }
    // CHOMPI holds exactly the key's own sound (not a dry take or a bake).
    inline bool TempIsSlotAudio() const
    {
        const int o = temp_origin_;
        return o >= 0 && o < (int)kKidNumSlots && temp_copy_slot_ == o
            && temp_.gen == temp_copy_gen_ && slots_[o].gen == temp_copy_sgen_
            && temp_.Length() == slots_[o].Length() && !TempLong();
    }
    inline bool TempOpen() const { return focus_slot_ < 0 && !dry_swap_wait_; }
    inline bool FocusBusy() const { return focus_slot_ >= 0 || dry_swap_wait_ || dry_loading_; }
    inline uint32_t FocusCount() const { return focus_count_; }
    inline const KidSoundSettings& FocusSettings() const { return focus_settings_; }
    inline float FocusDial() const { return focus_dial_; }
    // The key in focus as it stands, edits and all, ready for a save.
    inline bool FocusSettled(int s) const
    {
        return temp_waiting_ && temp_origin_ == s && !FocusBusy();
    }
    // controls-111: a tap on CHOMPI's own key: its edit is dropped, so the
    // bring that follows copies the key's saved sound back.
    void DropEdit(int s) { temp_edited_ = false; Unpend(s); }
    void Unpend(int s)
    {
        KidPendEdit& p = pend_[s];
        if(p.on && p.parked)
        {
            KidSlotMeta& k = slot_meta_[s];
            k.start_trim = p.sv_st; k.end_trim = p.sv_et;
            k.attack = p.sv_atk; k.decay = p.sv_dec;
            k.settings.speed_knob = p.sv_speed;
        }
        p = KidPendEdit();
        PadFxForget(s);
    }
    // The focus leaves CHOMPI's key: keep what was changed (or, turned
    // back to the key's own setting, nothing).
    void ParkFocus()
    {
        const int o = temp_origin_;
        if(!temp_waiting_ || o < 0 || o >= (int)kKidNumSlots || !SlotHasRecording(o)
           || !TempOpen())
            return;
        // Its dry take still on the way: the edits kept stay as they were.
        if(dry_loading_ && dry_load_slot_ == o) return;
        // controls-95 (Steve Dec 20: "if mash a bunch of keys then the fx
        // knob led doesn't come back on"; "first time it's playing dry after
        // switching keys"): the page hasn't put the knobs on this pad yet
        // (ApplyFocus), so what they hold is the last pad's. Its edits kept
        // stay as they were; they mustn't be overwritten with those.
        if(!fx_live_ok_) return;
        KidPendEdit& p = pend_[o];
        if(!TempEdited())
        {
            Unpend(o);
            return;
        }
        if(!p.on)
        {
            const KidSlotMeta& k = slot_meta_[o];
            p.sv_st = k.start_trim; p.sv_et = k.end_trim;
            p.sv_atk = k.attack; p.sv_dec = k.decay;
            p.sv_speed = k.settings.speed_knob;
        }
        p.on = 1;
        p.st = temp_meta_.start_trim; p.et = temp_meta_.end_trim;
        p.atk = temp_meta_.attack; p.dec = temp_meta_.decay;
        p.speed = cur_settings_.speed_knob;
        p.dial = chompi_fx_dial_;
        if(TempIsSlotAudio())
        {
            KidSlotMeta& k = slot_meta_[o];
            k.start_trim = p.st; k.end_trim = p.et;
            k.attack = p.atk; k.decay = p.dec;
            k.settings.speed_knob = p.speed;
            p.parked = 1;
            // controls-92: its effect goes on playing on it, in its own
            // chain, as long as anything of it rings.
            for(int q = 0; q < kFxPages; q++)
                pad_fx_amt_[o][q] = fx_bypassed_ ? FxNeutral(q) : fx_amount_[q];
        }
        else
            PadFxForget(o);
    }
    // Just copied onto CHOMPI: the edits it had come back, and the page
    // gets the knobs to set (FocusSettings, FocusDial).
    void RestorePend(int s)
    {
        focus_settings_ = slot_meta_[s].settings;
        focus_dial_ = .5f;
        KidPendEdit& p = pend_[s];
        if(!p.on) return;
        temp_edited_ = true;
        focus_settings_.speed_knob = p.speed;
        if(dry_loading_ && dry_load_slot_ == s)
            return; // trims and knob 4 come with the dry take (SwapInDry)
        temp_meta_.start_trim = p.st; temp_meta_.end_trim = p.et;
        temp_meta_.attack = p.atk; temp_meta_.decay = p.dec;
        focus_dial_ = p.dial;
    }
    // Per-key: a lit sample pad was pressed. False if the focus stays.
    bool RequestFocus(int slot)
    {
        if(!per_key_mode_ || slot < 0 || slot >= (int)kKidNumSlots) return false;
        if(slot_meta_[slot].source != KidSlotSource::MIC || slots_[slot].Empty()
           || MetaLong(slot_meta_[slot]))
            return false;
        if(recording_ || prerolling_ || store_active_ || store_request_slot_ >= 0 || IsBaking()
           || bake_kind_ == BakeKind::TEMP || dry_writing_ || dry_write_pending_)
            return false;
        if(temp_waiting_ && temp_origin_ < 0 && !temp_.Empty())
            return false; // a fresh take waits on CHOMPI: it keeps it
        // The key of the loop in the looper plays its mix over it; it stays
        // the loop's (green in the save window), not CHOMPI's.
        if(slot == loop_pad_ && !loop_.Empty()) return false;
        if(focus_slot_ >= 0) { focus_slot_ = slot; return true; } // chord: the last one
        if(temp_waiting_ && temp_origin_ == slot) return false;    // already
        if(TempLong() && TempVoicesSounding()) return false;
        ParkFocus();
        fx_live_ok_ = false; // controls-92: knob 4 is the next pad's once it has its settings
        AbortDryLoad();
        const int back = (temp_waiting_ && dry_swap_wait_ == false && TempIsSlotAudio())
                             ? temp_origin_ : -1;
        dry_swap_wait_ = false;
        focus_slot_ = slot;
        PushRetemp(back);
        return true;
    }
    void PollFocus()
    {
        if(focus_slot_ < 0) return;
        const int s = focus_slot_;
        if(!per_key_mode_ || recording_ || prerolling_ || IsBaking() || store_active_
           || !SlotHasRecording(s) || slot_meta_[s].source != KidSlotSource::MIC)
        {
            focus_slot_ = -1;
            fx_live_ok_ = true; // the focus stays: knob 4 is still its
            return;
        }
        if(!RetempDone()) return;
        // controls-94: the speed it plays at (RestorePend's), set the moment
        // its notes join the knob, so a bend on the pad it left doesn't
        // glide into it.
        const float sk = pend_[s].on ? pend_[s].speed : slot_meta_[s].settings.speed_knob;
        const bool ok = CopySlotToTemp(s, false, true); // controls-90: copied on the first edit
        focus_slot_ = -1;
        if(!ok) { fx_live_ok_ = true; return; }
        JumpSpeedKnob(sk);
        BeginDryLoad(s);
        RestorePend(s);
        focus_count_++;
    }
    void PushRetemp(int slot)
    {
        retemp_sent_++;
        retemp_ms_ = daisy::System::GetNow();
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::RETEMP, slot, 0));
    }
    // The interrupt has moved CHOMPI's notes and they're gone from it (or
    // it took too long: the copy then cuts what's left).
    bool RetempDone() const
    {
        if(daisy::System::GetNow() - retemp_ms_ > kRetempTimeoutMs) return true;
        return retemp_ack_ == retemp_sent_ && !TempVoicesSounding();
    }
    bool TempVoicesSounding() const
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if((v.active || v.env > .0005f) && v.is_temp && !v.sine) return true;
        }
        return false;
    }
    // Audio interrupt: each note on CHOMPI's copy goes on playing from its
    // key's own sound (the same audio, so nothing is heard), at the speed
    // it had; one that can't (a dry take, a sung take, a long one) fades.
    void RetargetTempVoices(int slot)
    {
        const bool can = slot >= 0 && slot < (int)kKidNumSlots && !slots_[slot].Empty()
                         && slots_[slot].Length() == temp_.Length();
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            KidVoice& v = voices_[i];
            if(!(v.active || v.env > .0005f) || !v.is_temp || v.sine) continue;
            // controls-108: a single note's grains go on too, when the key
            // has the same marks (its own audio, worked out the same).
            const bool grains_ok = !v.psola
                || (can && !BufferSung(temp_) && BufferGrains(slots_[slot]) && slots_[slot].nmarks == temp_.nmarks);
            if(can && v.stream_ch < 0 && v.src == &temp_ && grains_ok && v.src_gen == temp_.gen)
            {
                v.own_speed = v.ratio != 0.f ? v.speed / v.ratio : 1.f;
                v.src = &slots_[slot];
                v.src_gen = slots_[slot].gen;
                v.slot = slot;
                v.is_temp = false;
            }
            else
            {
                v.held = false;
                v.env_target = 0.f;
                v.retemp_fade = true; // controls-112: was the 4 ms cut
            }
        }
        retemp_ack_ = retemp_ack_ + 1;
    }
    // CHOMPI, then a key with a sound (controls-24): copy that sound onto
    // CHOMPI with everything it keeps (trims, pitch, fades, volume, its
    // speed), so the knobs edit the copy and the key keeps the original
    // until a save. A kept loop streams from the card and won't fit, so
    // it can't go on CHOMPI (returns false). Main loop only.
    KID_OS bool LoadSlotToTemp(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots || recording_ || store_active_
           || bake_kind_ == BakeKind::TEMP)
            return false;
        if(slot_meta_[slot].source != KidSlotSource::MIC || slots_[slot].Empty())
            return false;
        if(per_key_mode_) ParkFocus(); // controls-87: the pad it leaves keeps its edits
        focus_slot_ = -1;
        dry_swap_wait_ = false;
        const float sk = pend_[slot].on ? pend_[slot].speed : slot_meta_[slot].settings.speed_knob;
        if(!CopySlotToTemp(slot))
            return false;
        JumpSpeedKnob(sk);  // controls-94: no glide from the last sound's bend
        BeginDryLoad(slot); // controls-63: its dry take, if it has one
        RestorePend(slot);  // controls-87: and the edits it had
        focus_count_++;
        return true;
    }
    // controls-120 (Steve Jan 1: a guitar brought back sounded "heavily
    // processed until i play a chord", only the first time): CHOMPI's copy
    // is the key's own audio, so it takes the key's note reading with it,
    // instead of playing on tape at the wrong speed while it is read again.
    KID_OS void CopyAnalysis(KidBuffer& d, const KidBuffer& s)
    {
        if(s.tune != nullptr && d.tune != nullptr && s.tune_ok && s.tune_gen == s.gen)
        {
            std::copy(s.tune, s.tune + kKidTuneSteps, d.tune);
            d.tune_f0 = s.tune_f0; d.tune_gen = d.gen; d.tune_ok = 1;
        }
        if(s.marks != nullptr && d.marks != nullptr && BufferGrains(s))
        {
            std::copy(s.marks, s.marks + s.nmarks, d.marks);
            if(s.note != nullptr && d.note != nullptr) std::copy(s.note, s.note + kKidTuneSteps, d.note);
            d.nmarks = s.nmarks; d.sung = s.sung; d.marks_gen = d.gen; d.marks_ok = 1;
            if(s.gm_ok && s.gm_gen == s.gen)
            {
                for(int i = 0; i < 8; i++) d.gm_tab[i] = s.gm_tab[i];
                d.gm_gen = d.gen; d.gm_ok = 1;
            }
        }
    }
    bool CopySlotToTemp(int slot, bool stop = true, bool alias = false)
    {
        if(slot_meta_[slot].source != KidSlotSource::MIC || slots_[slot].Empty())
            return false;
        if(stop) StopAllVoices(); // controls-87: a focus move cuts nothing
        prerolling_ = false;
        temp_waiting_ = false; // no voice reads it while it's copied
        TempClear();
        const size_t frames = slots_[slot].Length() < temp_.capacity_frames
                                  ? slots_[slot].Length() : temp_.capacity_frames;
        if(alias)
        {
            // controls-90: no copy yet; CHOMPI reads the key's own audio
            // until the first edit (TouchTemp) or anything that writes it.
            temp_own_ = temp_.mem;
            temp_.mem = slots_[slot].mem;
            temp_alias_ = slot;
        }
        else
        {
            std::copy(&slots_[slot].mem[0], &slots_[slot].mem[frames * 2], &temp_.mem[0]);
            temp_copies_++;
        }
        temp_.length_frames = frames;
        temp_meta_ = slot_meta_[slot];
        temp_meta_.source = KidSlotSource::EMPTY; // a temp has no source until kept
        if(frames == slots_[slot].Length()) CopyAnalysis(temp_, slots_[slot]);
        // controls-38: a long key's copy plays from the key's own file.
        temp_long_ = slot_meta_[slot].file_frames > 0;
        temp_long_gen_ = temp_.gen;
        SlotFile(slot, "wav", temp_file_, sizeof(temp_file_));
        temp_vol_set_ = true; // keep its own volume when it's kept
        auto_trim_pending_ = false;
        selected_slot_ = slot;
        picked_ = true;
        temp_origin_ = slot; temp_edited_ = false;
        temp_copy_slot_ = slot; temp_copy_gen_ = temp_.gen; temp_copy_sgen_ = slots_[slot].gen;
        temp_waiting_ = true;
        return true;
    }
    inline bool HasPick() const { return picked_; }
    // Host tests: the signed speed of the voice a key is playing (0 if none).
    float VoiceSpeedForKey(int key) const
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
            if(voices_[i].active && voices_[i].key == key)
                return voices_[i].speed;
        return 0.f;
    }
    // Per-key mode: each key plays at its own sound's saved speed; only
    // the sound being edited (and a waiting temp) follows knob 1 live.
    inline bool VoiceFollowsKnob(const KidVoice& v) const
    {
        return !per_key_mode_ || v.is_temp || v.slot < 0
            || (picked_ && v.slot == selected_slot_);
    }
    inline float SlotOwnSpeed(int s) const
    {
        if(s < 0 || s >= (int)kKidNumSlots)
            return 1.f;
        bool rev = false;
        const float m = KnobToSpeed(slot_meta_[s].settings.speed_knob, &rev);
        return rev ? -m : m;
    }

    // ---- note input (via FIFO; KidPage pushes, Prepare() pops in the ISR) ---
    void QueueNoteOn(int key, int midi_note, int stream_ch = -1)
    {
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::START, key, midi_note, stream_ch));
    }
    void QueueNoteOff(int key)
    {
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::STOP, key, 0));
    }
    void StopAllVoices()
    {
        request_fifo.Push(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
    }
    // Key watch (controls-16): true while a voice on this key is still
    // waiting for its key to be let go: the theremin before its release,
    // or a held recording that loops until release. KidPage re-sends the
    // note-off for a key that is up but still has one of these.
    bool KeyAwaitsRelease(int key) const
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(v.active && v.key == key
               && ((v.sine && v.env_target > 0.f) || (v.oneshot && v.held)))
                return true;
        }
        return false;
    }
    bool IsKeyPlaying(int key) const
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
            if(voices_[i].active && voices_[i].key == key)
                return true;
        return false;
    }

    // Called from the audio callback before Process().
    void Prepare()
    {
        cyc_[0] = KID_CYC();
        // Sounding notes follow the speed knob live, like TAPE's global
        // pitch (Dec 3: before, a note kept the speed it started with,
        // so turning the knob — forward or reverse — only changed the
        // next note). Crossing into reverse turns a sounding note around.
        {
            // Glide (~40 ms) toward the knob, so each click is a smooth
            // slide instead of a step (Steve Dec 3: the knob sounded
            // quantized at the slow end). Same for the loop speed.
            const float coef = GlideCoef();
            const float knob_target = reverse_ ? -speed_ : speed_;
            if(speed_snap_)
            {
                // controls-43: a jump, not a slide (SnapSpeed). Each voice
                // on the knob keeps a second read head at its old speed
                // and fades it out over 10 ms while the new one fades in.
                speed_snap_ = false;
                for(size_t i = 0; i < kKidMaxPoly; i++)
                {
                    KidVoice& v = voices_[i];
                    if(v.active && VoiceFollowsKnob(v) && !v.psola) // controls-80: grains glide
                    {
                        v.xf_pos = v.pos;
                        v.xf_speed = v.speed;
                        v.xf_left = kKidSnapXfadeFrames;
                    }
                }
                speed_glide_ = knob_target;
            }
            else if(speed_jump_)
            {
                // controls-94 (Steve Dec 20: "after bending one sample, then
                // playing another sample, i hear a quick ramp down to the
                // second samples tone"): the knob moved to another sound,
                // so it's at that sound's speed at once. Nothing on the knob
                // is sounding at the old speed, so no crossfade either.
                speed_jump_ = false;
                speed_glide_ = knob_target;
            }
            else
                speed_glide_ += coef * (knob_target - speed_glide_);
            const float loop_target = loop_reverse_ ? -loop_speed_ : loop_speed_;
            loop_speed_glide_ += coef * (loop_target - loop_speed_glide_);
            const float knob_speed = speed_glide_;
            // A per-key take's pitch can be found after its pad starts:
            // its autotune is divided out live (MetaTune).
            const float temp_pad_ratio = per_key_mode_ ? 1.f / MetaTune(temp_meta_) : 1.f;
            for(size_t i = 0; i < kKidMaxPoly; i++)
            {
                KidVoice& v = voices_[i];
                if(v.active && per_key_mode_ && v.is_temp && !v.sine)
                    v.ratio = temp_pad_ratio;
                if(v.active)
                    v.speed = (VoiceFollowsKnob(v) ? knob_speed : v.own_speed)
                            * v.ratio;
            }
        }
        KidKeyRequest req;
        while(request_fifo.Pop(&req))
        {
            if(req.type_ == KidKeyRequest::Type::START)
            {
                NoteIsr(kIsrNote);
                StartVoice(req.key_, req.midi_note_, req.stream_ch_);
            }
            else if(req.type_ == KidKeyRequest::Type::STOP)
                StopVoice(req.key_);
            else if(req.type_ == KidKeyRequest::Type::RETEMP)
            {
                NoteIsr(kIsrFocus);
                RetargetTempVoices(req.key_);
            }
            else
            {
                for(size_t i = 0; i < kKidMaxPoly; i++)
                    voices_[i].env_target = 0.f;
            }
        }
        // controls-51 (Steve Dec 14, finding 14: "recording captured a
        // sound that was still ringing from before record started"): a
        // layer starting cuts what still rings from keys already let go.
        if(cut_ringing_)
        {
            cut_ringing_ = false;
            CutRinging();
        }
        if(cut_voices_)
        {
            cut_voices_ = false;
            for(size_t i = 0; i < kKidMaxPoly; i++)
            {
                voices_[i].env_target = 0.f;
                voices_[i].fast_release = true;
            }
        }
    }

    // ---- temp recording ------------------------------------------------------
    // controls-38: a long take still being finished on the card counts
    // as recording, so nothing new starts until it lands on CHOMPI.
    inline bool IsRecording() const { return recording_ || lt_mode_ == 1; }
    // How loud the take being recorded is now, 0..1 (controls-33).
    inline float GetRecordLevel() const { return recording_ ? rec_level_ : 0.f; }
    inline KidRecordSource GetRecordSource() const { return record_source_; }

    // source: MIC (in[0]), LINE_IN (in[2]/in[3] stereo), RESAMPLE (master).
    // Pre-roll (Dec 3, Steve: recording "feels a little janky bc key
    // doesn't respond for 1s"). A CHOMPI press could be a tap (pick a
    // sound) or the start of a hold (record), and only 1 s tells them
    // apart. So the press starts capturing at once into a second buffer,
    // leaving any waiting sound alone; if it becomes a hold, that buffer
    // becomes the recording, so it begins at the press, not 1 s later.
    // A tap throws it away.
    void BeginPreroll(KidRecordSource source)
    {
        MipDropAll(); // controls-104: the smoothed copies live in this buffer
        rec_long_ok_ = false;
        if(preroll_.mem == nullptr || recording_ || lt_mode_ != 0)
            return;
        preroll_.Clear();
        preroll_source_ = source;
        rec_env_target_ = 1.f;
        rec_env_ = 0.f;
        prerolling_ = true;
        // The mic hears the speaker: a note still sounding (a ringing
        // theremin above all) was recorded at the start of the new sound
        // (Dec 4, Steve: "the theramin is somehow slapped on the front of
        // the voice sample"). Cut every note quickly as capture starts.
        // A resample keeps them: they're what it records.
        if(source != KidRecordSource::RESAMPLE)
            cut_voices_ = true;
    }
    void CancelPreroll() { prerolling_ = false; hf_armed_ = false; rec_long_ok_ = false; }
    // controls-40 (Dec 7, study, Steve: "All of them"): a CHOMPI press of
    // ~0.4 to 1 s (a tap is shorter, a hold longer) that caught a loud
    // sound keeps it as a take: a kid's quick "press and shout". The tap's
    // own click (the first 0.3 s) and the release click (the last 0.1 s)
    // don't count, and the release click is cut off. Main loop.
    // controls-57: ignore > 0 (a press over a playing loop) also skips
    // what the mic heard before the loop dipped, and cuts it from the take.
    KID_SMALL bool KeepLoudPreroll(size_t ignore = 0)
    {
        if(!prerolling_ || hf_armed_ || recording_ || preroll_.mem == nullptr) return false;
        const size_t skip = ignore > kHfIgnoreFrames ? ignore : (size_t)kHfIgnoreFrames;
        const size_t tail = (size_t)(sr_ * .1f);
        size_t len = preroll_.Length();
        if(len <= skip + tail) return false;
        len -= tail;
        const int thr = (int)(kHfThreshold * 32767.f);
        bool loud = false;
        for(size_t j = skip * 2; j < len * 2 && !loud; j++)
        {
            const int v = preroll_.mem[j];
            loud = v > thr || v < -thr;
        }
        if(!loud) return false;
        preroll_.length_frames = len;
        StartTempRecord(preroll_source_);
        CutPressClick(ignore);
        StopTempRecord();
        return true;
    }
    // controls-41 (Dec 8, Steve: "yes on click trim"): a take that starts
    // at the CHOMPI press (the pre-roll) opens with the button's own click
    // in the mic. Its first 60 ms are made silent, then fade back in over
    // 10 ms, before auto-trim looks at it. Mic only (line-in can't hear
    // the button); a hands-free take starts at a sound, not the press, so
    // it never comes here. Main loop: the ISR writes well past these.
    static constexpr size_t kPressClickFrames = 2880; // 60 ms
    static constexpr size_t kPressFadeFrames = 480;   // 10 ms
    // controls-57: frames > 0 silences that much instead (a press over a
    // playing loop: what the mic heard before the loop dipped), line-in too.
    KID_SMALL void CutPressClick(size_t frames = 0)
    {
        TempUnalias(true); // controls-90
        MipDrop(&temp_);   // controls-105: writes CHOMPI's audio in place
        const size_t cut = frames > 0 ? frames : kPressClickFrames;
        if((frames == 0 && record_source_ != KidRecordSource::MIC)
           || temp_.Length() < cut + kPressFadeFrames)
            return;
        int16_t* m = temp_.mem;
        std::fill(m, m + cut * 2, (int16_t)0);
        for(size_t i = 0; i < kPressFadeFrames; i++)
        {
            const float g = (float)(i + 1) / (float)(kPressFadeFrames + 1);
            int16_t* f = m + (cut + i) * 2;
            f[0] = (int16_t)(f[0] * g);
            f[1] = (int16_t)(f[1] * g);
        }
    }

    // controls-68 (Steve Dec 15: "when i triple click to arm for a
    // sample, then hit chompi again after recording, the final click is
    // audible"): a hands-free take ends at a CHOMPI tap, so its last 60 ms
    // (the tap) are dropped and the 10 ms before fade out. Mic only.
    KID_SMALL void CutStopClick()
    {
        TempUnalias(true); // controls-90
        MipDrop(&temp_);   // controls-105: writes CHOMPI's audio in place
        const size_t len = temp_.Length();
        if(record_source_ != KidRecordSource::MIC || len < 2 * kPressClickFrames) return;
        const size_t end = len - kPressClickFrames;
        int16_t* m = temp_.mem + (end - kPressFadeFrames) * 2;
        for(size_t i = 0; i < kPressFadeFrames * 2; i++)
            m[i] = (int16_t)(m[i] * ((float)(kPressFadeFrames - i / 2) / (float)(kPressFadeFrames + 1)));
        temp_.length_frames = end;
    }

    // Hands-free recording (three CHOMPI taps): armed, it keeps a short
    // pre-roll running and starts the recording at the first loud sound,
    // keeping ~40 ms before it so the attack isn't lost. The 7 s buffer
    // then counts from that sound. Ten seconds of quiet disarms it.
    void ArmHandsFree(KidRecordSource source)
    {
        if(recording_ || preroll_.mem == nullptr || lt_mode_ != 0)
            return;
        BeginPreroll(source);
        hf_quiet_frames_ = 0;
        hf_armed_ = true;
        rec_long_ok_ = true; // controls-38: this take may run on to the card
    }
    void DisarmHandsFree()
    {
        rec_long_ok_ = false;
        if(hf_armed_)
        {
            hf_armed_ = false;
            prerolling_ = false;
        }
    }
    inline bool IsHandsFreeArmed() const { return hf_armed_; }
    inline bool IsPrerolling() const { return prerolling_; }

    void StartTempRecord(KidRecordSource source)
    {
        if(bake_kind_ == BakeKind::TEMP || lt_mode_ != 0) return; // controls-32: being baked
        if(per_key_mode_) ParkFocus(); // controls-87: the pad in focus keeps its edits
        focus_slot_ = -1;
        dry_swap_wait_ = false;
        // controls-38: a hands-free take may run past 7 s onto the card.
        if(rec_long_ok_ && lt_ring_ != nullptr)
        {
            LtReset();
            lt_base_ = temp_.capacity_frames;
            lt_max_ = kKidLongTakeFrames - lt_base_;
            lt_mode_ = 1;
        }
        hf_take_ = rec_long_ok_; // controls-68: a hands-free take ends at a tap
        rec_long_ok_ = false;
        if(prerolling_ && source == preroll_source_ && preroll_.mem != nullptr)
        {
            // The pre-roll becomes the temp: swap the two buffers (no
            // copy; Draw runs in the audio ISR, so nothing reads them
            // halfway). Clear() bumps the temp's generation, so a voice
            // still playing the old temp stops reading it. Other voices
            // keep playing: they are already part of a resample.
            TempClear();
            int16_t* m = temp_.mem;
            temp_.mem = preroll_.mem;
            temp_.length_frames = preroll_.length_frames;
            preroll_.mem = m;
            preroll_.Clear();
            prerolling_ = false;
            temp_meta_ = KidSlotMeta(); temp_vol_set_ = false;
            temp_origin_ = -1; temp_edited_ = false;
            record_source_ = source;
            rec_env_target_ = 1.f; // keep rec_env_: it is mid-recording
            LiveReset();
            StreamStart(); // controls-121
            recording_ = true;
            return;
        }
        prerolling_ = false;
        // Stop any voice currently playing from the temp buffer BEFORE
        // clearing it: a temp voice reads temp_.mem in the ISR, and if a
        // new recording overwrites the buffer under it, the voice plays
        // back a corrupted mix of the old temp and the new recording
        // (garbled, harsh audio that lasts the voice's full duration).
        // StopAllVoices pushes a STOP_ALL to the note FIFO; the ISR's
        // Prepare() silences the voices on the next block, and the loop
        // (not a voice) keeps playing — which is what a resample records.
        StopAllVoices();
        if(source != KidRecordSource::RESAMPLE)
            cut_voices_ = true; // see BeginPreroll: the mic hears the speaker
        TempClear();
        temp_meta_ = KidSlotMeta(); temp_vol_set_ = false; // fresh temp: no boundaries, no trim
        temp_origin_ = -1; temp_edited_ = false;
        record_source_ = source;
        // Fade in from 0 to full (avoids a click at the start): rec_env_
        // starts at 0 and slews up to rec_env_target_ = 1 in Process().
        // (Was 0, which pinned the recorded input at silence — the temp
        // filled with zeros, then overrode every key with silence.)
        rec_env_target_ = 1.f;
        rec_env_ = 0.f;
        LiveReset();
        StreamStart(); // controls-121
        recording_ = true;
    }
    void StopTempRecord()
    {
        recording_ = false;
        if(lt_mode_ == 1)
        {
            // controls-38: past 7 s, the card has the rest: it lands on
            // CHOMPI once written (PollLong). Under 7 s it's a plain take.
            if(lt_spill_ || lt_end_)
            {
                lt_end_ = true;
                rec_env_target_ = 1.f;
                return;
            }
            lt_mode_ = 0;
        }
        if(hf_take_) CutStopClick();
        hf_take_ = false;
        temp_waiting_ = temp_.Length() > 0;
        rec_env_target_ = 1.f;
        if(temp_waiting_)
        {
            RunAutoTrim(); // statistical, non-destructive: presets the offsets
            CleanHiss();   // controls-67
            RunPitchDetect(); // YIN, on the sound auto-trim just found
            MarkTakeNote();
            FinishTakeReading(); // controls-121
        }
    }
    // controls-67 (Steve Dec 15, "Add the filter"): the CHOMPI mic's own
    // hiss is the same in every take (the mic part's noise, fixed 10x
    // preamp, no gain to change). Once, as a mic take closes, its top
    // (above ~3 kHz) is turned down wherever the take has no highs of
    // its own over that hiss: a uke's fading note, a drum's tail. A
    // strum's attack, a bell's ring and anything bright pass as recorded.
    // The highs are found with a steep filter, so the note's own body
    // never holds the gate open. Main loop only; nothing at playback.
    KID_SMALL void CleanHiss()
    {
        TempUnalias(true); // controls-90
        MipDrop(&temp_);   // controls-105: writes CHOMPI's audio in place
        const size_t len = temp_.Length(), blk = 512, nb = len / blk;
        const bool clean = record_source_ == KidRecordSource::MIC && nb >= 2 && nb <= kHissMaxBlocks;
        StreamSeal(clean); // controls-121: before its audio changes
        if(!clean) return;
        int16_t* m = temp_.mem;
        HissState s0;
        HissRun(m, nullptr, 0, len, nb, trim_peaks_, s0, false);
        // Open a block early, close over ~50 ms.
        for(size_t k = 1; k < nb; k++) trim_peaks_[k] = fmaxf(trim_peaks_[k], trim_peaks_[k - 1] * .8f);
        for(size_t k = nb - 1; k > 0; k--) trim_peaks_[k - 1] = fmaxf(trim_peaks_[k - 1], trim_peaks_[k] * .5f);
        // controls-121: the reading made while it recorded used these.
        for(size_t k = 0; k < st_nq_ && st_ok_; k++)
            if(trim_peaks_[k] != st_q_[k]) st_ok_ = false;
        HissState s1;
        s1.gp = trim_peaks_[0];
        HissRun(m, m, 0, len, nb, trim_peaks_, s1, true);
    }
    // controls-121: one pass of the hiss cleaning over frames [f0, f1) of
    // a mic take (the left channel): the first (out false) measures each
    // block's highs into g; the second writes the cleaned frames to dst
    // (frame f at dst[(f - doff) * 2]), gated by g. The state carries
    // from one call to the next, so a take cleaned a piece at a time as
    // it records comes out the same as one cleaned whole.
    static constexpr size_t kHissMaxBlocks = 1400;
    struct HissState { float l1 = 0.f, l2 = 0.f, h1 = 0.f, h2 = 0.f, e = 0.f, gp = 0.f; };
    KID_SMALL KID_NOCLONE static void HissRun(const int16_t* src, int16_t* dst, size_t f0, size_t f1,
                                              size_t nb, float* g, HissState& s, bool out, size_t doff = 0)
    {
        const size_t blk = 512;
        const float a = .324f;                 // one pole at 3 kHz
        const float thr = 512.f * 27.f * 27.f; // 6x the mic's hiss, over a block
        for(size_t f = f0; f < f1; f++)
        {
            const size_t b = f / blk < nb ? f / blk : nb - 1;
            const float x = src[f * 2];
            s.l1 += a * (x - s.l1);
            s.l2 += a * (s.l1 - s.l2);
            const float hi = x - s.l2;
            if(!out)
            {
                s.h1 += a * (hi - s.h1);
                const float d1 = hi - s.h1;
                s.h2 += a * (d1 - s.h2);
                s.e += (d1 - s.h2) * (d1 - s.h2);
                if(f % blk == blk - 1 && f / blk < nb)
                {
                    g[b] = s.e < thr ? s.e / thr : 1.f; // (level/thr)^2: 1:3 below
                    s.e = 0.f;
                }
            }
            else
            {
                s.gp += (g[b] - s.gp) * .002f; // ~10 ms glide
                int16_t* d = dst + (f - doff) * 2;
                d[0] = d[1] = (int16_t)daisysp::fclamp(s.l2 + s.gp * hi, -32768.f, 32767.f);
            }
        }
    }
    // One note window's reading (the job's and the live reading's alike).
    KID_SMALL KID_NOCLONE float TuneWin(const int16_t* mem, size_t ws)
    {
        return KidTuneWindow(mem, ws, sr_, yin_win_, yin_cmnd_);
    }

    // controls-121 (Steve Jan 1, "Fix all four"): a take's note windows
    // are read while it records, from its audio as the hiss cleaning will
    // leave it (cleaned here a piece at a time, into a window's room only:
    // the take itself is cleaned as before once it closes). So a key
    // played the moment it closes, or a sung take's autotune, no longer
    // waits for them. Only what the close can't change is read: not the
    // last 90 ms (a hands-free take's stop click is cut there), and a
    // block's hiss gate only once no later block can open it. At the close
    // the take's audio and gates are checked against what was read; if
    // anything differs (or there is no room), the windows are read after,
    // as before. The keys' readings wait while a take records.
    static constexpr size_t kStreamMargin = 4096;
    // Its pitch marks follow (MarkStep, on the notes as they are so far,
    // from the last 8 windows' cleaned audio kept in a ring), as far as
    // the notes and audio are settled; at the close, if the notes came out
    // the same, the marks carry on from there.
    void SetStreamMem(float* f /* kKidStreamFloats */, int16_t* ring /* kKidStreamRing * 2 */)
    {
        static_assert(kKidStreamBlocks == kHissMaxBlocks && kKidStreamWins == kTuneMaxWin
                      && kKidStreamRing % kTuneWinFrames == 0
                      && (kKidStreamRing & (kKidStreamRing - 1)) == 0, "stream room");
        st_p_ = f; st_q_ = f + kKidStreamBlocks; st_raw_ = f + 2 * kKidStreamBlocks;
        st_shp_ = st_raw_ + kKidStreamWins; st_ring_ = ring;
    }
    void StreamStart()
    {
        st_on_ = st_p_ != nullptr;
        st_ok_ = false;
        st_mic_ = record_source_ == KidRecordSource::MIC;
        st_f0_ = st_f1_ = st_hf_ = 0;
        st_pk_ = st_nq_ = st_nw_ = 0;
        st_hash_ = 2166136261u;
        st_h0_ = HissState();
        st_h1_ = HissState();
        st_fw_ = 0;
        st_mk_on_ = st_on_ && temp_.marks != nullptr;
        st_mk_at_ = temp_.marks;
        st_mk_cur_ = 0; st_mk_lm_ = -1; st_mk_lv_ = false; st_mk_n_ = 0;
        // The marks below use the job's note table: a key's reading under
        // way starts over once the take has closed.
        if(st_on_) { tune_buf_ = nullptr; tune_mk_on_ = false; }
    }
    // The windows so far shaped as the close will shape them (a copy: the
    // shaping changes them): how many are settled.
    KID_SMALL void StreamShape()
    {
        for(size_t w = 0; w < st_nw_; w++) st_shp_[w] = st_raw_[w];
        st_fw_ = (size_t)TuneShape(st_shp_, (int)st_nw_, false, [](int, int, float, int) {});
    }
    // A few of the take's pitch marks, where its notes and audio are settled.
    KID_SMALL void StreamMarks()
    {
        if(!st_mk_on_ || st_fw_ == 0) return;
        const int64_t wr = (int64_t)(st_nw_ * kTuneWinFrames); // read (cleaned) so far
        int64_t lim = (int64_t)(st_fw_ * kTuneWinFrames);
        if(lim > wr) lim = wr;
        tune_mk_cur_ = st_mk_cur_; tune_mk_lm_ = st_mk_lm_; tune_mk_lv_ = st_mk_lv_; tune_mk_n_ = st_mk_n_;
        mk_notes_ = st_shp_;
        mk_ring_ = st_mic_ ? st_ring_ : nullptr;
        mk_lim_ = lim;
        mk_lo_ = st_mic_ ? wr - (int64_t)kKidStreamRing : INT64_MIN;
        const size_t nw = tune_nw_;
        tune_nw_ = st_nw_; // (its windows so far; the marks stop short of them)
        const bool done = MarkStep(temp_);
        tune_nw_ = nw;
        mk_notes_ = nullptr; mk_ring_ = nullptr;
        st_mk_cur_ = tune_mk_cur_; st_mk_lm_ = tune_mk_lm_; st_mk_lv_ = tune_mk_lv_; st_mk_n_ = tune_mk_n_;
        if(done) st_mk_on_ = false;
    }
    // controls-121: with its reading done as it recorded, what's left (the
    // last windows and marks, its grains' level) is done as it closes,
    // before a key can play it: a key played the moment it closes sounds as
    // it will from then on. A few passes' worth at most; anything more
    // (the reading couldn't keep up) carries on a pass at a time.
    bool TempReadingPending() const
    {
        return tune_buf_ == &temp_ || gm_buf_ == &temp_
               || (TuneWants(temp_, temp_meta_, true) && !TuneFresh(temp_, temp_meta_));
    }
    KID_SMALL void FinishTakeReading()
    {
        if(!st_ok_ || st_gen_ != temp_.gen) return;
        for(int i = 0; i < 32 && TempReadingPending(); i++) PollTune();
    }
    // At the marks' start: do the ones read as it recorded still hold?
    bool StreamMarksFit(const KidBuffer& b) const
    {
        if(!st_ok_ || &b != &temp_ || b.gen != st_gen_ || b.Length() != st_len_
           || b.marks != st_mk_at_ || st_fw_ > tune_nw_ || st_mk_n_ == 0)
            return false;
        for(size_t w = 0; w < st_fw_; w++)
            if(!(tune_m_[w] == st_shp_[w])) return false;
        return true;
    }
    KID_SMALL static uint32_t StreamHash(uint32_t h, const int16_t* m, size_t f0, size_t f1)
    {
        for(size_t i = f0 * 2; i < f1 * 2; i++) h = (h ^ (uint16_t)m[i]) * 16777619u;
        return h;
    }
    KID_SMALL void StreamStep()
    {
        if(lt_spill_) { st_on_ = false; return; }
        const size_t len = temp_.length_frames;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        StreamMarks(); // (first: the ring moves on with each window)
        if(len <= kStreamMargin || st_nw_ >= kTuneMaxWin) return;
        const size_t lim = len - kStreamMargin;
        const size_t ws = st_nw_ * kTuneWinFrames, we = ws + kTuneWinFrames;
        if(!st_mic_)
        {
            if(we > lim) return;
            if(we > st_hf_) { st_hash_ = StreamHash(st_hash_, temp_.mem, st_hf_, we); st_hf_ = we; }
            st_raw_[st_nw_++] = TuneWin(temp_.mem, ws);
            StreamShape();
            return;
        }
        // The highs of each block, a piece at a time.
        const size_t to = lim < st_f0_ + 4096 ? lim : st_f0_ + 4096;
        if(to > st_f0_)
        {
            st_hash_ = StreamHash(st_hash_, temp_.mem, st_hf_, to);
            st_hf_ = to;
            HissRun(temp_.mem, nullptr, st_f0_, to, kHissMaxBlocks, st_p_, st_h0_, false);
            st_f0_ = to;
            size_t kn = st_f0_ / 512;
            if(kn > kHissMaxBlocks) kn = kHissMaxBlocks;
            for(; st_pk_ < kn; st_pk_++)
                if(st_pk_ > 0) st_p_[st_pk_] = fmaxf(st_p_[st_pk_], st_p_[st_pk_ - 1] * .8f);
        }
        // The gates no later block can raise: each is open at least as far
        // as any later block could open it (halving a block, 1 at most).
        const size_t kn = st_pk_;
        if(kn > st_nq_)
        {
            st_q_[kn - 1] = st_p_[kn - 1];
            for(size_t k = kn - 1; k > st_nq_; k--) st_q_[k - 1] = fmaxf(st_p_[k - 1], st_q_[k] * .5f);
            while(st_nq_ < kn)
            {
                const size_t d = kn - st_nq_;
                if(st_q_[st_nq_] < ldexpf(1.f, -(int)(d < 126 ? d : 126))) break;
                st_nq_++;
            }
        }
        // The next window, once its blocks' gates are settled (cleaned into
        // the ring, where the marks read it).
        if(st_nq_ * 512 < we) return;
        if(st_f1_ == 0) st_h1_.gp = st_q_[0];
        const size_t at = ws & (kKidStreamRing - 1);
        HissRun(temp_.mem, st_ring_, ws, we, kHissMaxBlocks, st_q_, st_h1_, true, ws - at);
        st_f1_ = we;
        st_raw_[st_nw_++] = TuneWin(st_ring_ + at * 2, 0);
        StreamShape();
    }
    // At the close (before the audio changes): is what was read still so?
    KID_SMALL void StreamSeal(bool clean)
    {
        st_ok_ = false;
        if(!st_on_) return;
        st_on_ = false;
        const size_t len = temp_.Length();
        if(st_mic_ != clean || st_hf_ > len || st_nw_ == 0
           || StreamHash(2166136261u, temp_.mem, 0, st_hf_) != st_hash_)
            return;
        st_ok_ = true;
        st_len_ = len;
        st_gen_ = temp_.gen;
        // CHOMPI's take reads first: a key's reading under way starts over.
        if(tune_buf_ != nullptr && tune_buf_ != &temp_) tune_buf_ = nullptr;
    }
    // Main loop: run a deferred auto-trim (set when the temp buffer filled
    // mid-record in the ISR, where RunAutoTrim must never run).
    KID_OS void PollAutoTrim()
    {
        PollLiveNote();
#ifndef __arm__
        if(loop_bars_fixed_) PollLoopAutoClose(); // controls-44: host tests' fixed bars
        else
#endif
        PollLiveTake();      // controls-114
        PollPattern();       // controls-114: knobs 1 to 3 on a kept first loop
        PollLoopDrop();      // controls-48
        if(lt_mode_ != 0) auto_trim_pending_ = false; // controls-38: LtLand does it
        // (Two audio blocks after the close, so the ISR has let go of the
        // buffers the last loop used: auto beat may write one of them.)
        if(loop_state_ == KidLoopState::OVERDUBBING && od_done_)
            StopOverdub(); // controls-53: the layer closed: fold it, it plays
        PollLayerEdit();   // controls-53: a layer being shortened
        PollEchoTime();    // controls-81: the echo's time follows its amount
        PollShift();       // controls-79: a layer's pitch
        if(loop_trim_pending_ && fold_w_ == 0 && (int32_t)(isr_blocks_ - loop_close_block_) >= 2)
        {
            loop_trim_pending_ = false;
            // A re-played beat 1 inside a loop that was extended to its
            // beat: fade it out (the playhead is at the start, far away).
            if(loop_blank_from_ > 0 && loop_blank_from_ < loop_.Length())
                FadeLoopTail(loop_blank_from_, loop_.Length());
            loop_blank_from_ = 0;
            main_busy_ = true;
#ifndef __arm__
            if(loop_bars_fixed_) RunFirstTakeAutoBeat(); // host tests' fixed bars
#endif
            ComputeWaveform(&loop_, loop_wave_peaks_); // controls-93: was in the ISR
            main_busy_ = false;
            // controls-51 (Steve Dec 14: "the loop that plays back is far
            // shorter than what i recorded"): no auto trim of the loop's
            // end. A loop is its bar count, rests and all.
        }
        if(auto_trim_pending_)
        {
            auto_trim_pending_ = false;
            if(temp_waiting_ && !temp_.Empty())
            {
                main_busy_ = true;
                RunAutoTrim();
                CleanHiss();
                RunPitchDetect();
                MarkTakeNote();
                FinishTakeReading(); // controls-121
                main_busy_ = false;
            }
        }
    }

    // YIN pitch detection (runs the moment recording stops, on the waiting
    // temp, alongside auto-trim — main loop only, never the ISR). Uses the
    // sound boundaries auto-trim just found, so windows come from the loud
    // steady part of the note. The result lands in temp_meta_ and is
    // inherited by a slot on store; a loop-sourced slot never gets one
    // (loops are polyphonic — YIN is not run on them). No confident pitch
    // -> has_pitch false, guide neutral, no autotune. The pitch feeds
    // the guide and the autotune (knob 1's starting speed).
    void RunPitchDetect()
    {
        DetectPitch(temp_, &temp_meta_);
        if(!temp_meta_.has_pitch && !TempLong()) ReadChordRoot(temp_, &temp_meta_);
        // controls-81: no one pitch, or a chord: read note by note before
        // the keys are tuned (it may be a sung melody).
        melody_pend_ = !TempLong() && (!temp_meta_.has_pitch || temp_meta_.chord)
                       && temp_.Length() <= kKidSlotFrames && temp_.Length() >= 4 * kTuneWinFrames
                       && temp_.tune != nullptr;
        melody_pend_gen_ = temp_.gen;
    }
    // controls-79 (Steve Dec 17: "let's try chord-root reader and autotune
    // (no ui)"): a take with no note may be a strummed chord. Its root
    // becomes its pitch, so it is tuned like a note: the keys play the
    // chord in tune with its root on the key named after it. Only at
    // record time (a kept key's pitch never changes under it).
    void ReadChordRoot(const KidBuffer& buf, KidSlotMeta* meta)
    {
        const KidChordResult c = KidChordDetect(buf.mem, buf.Length(), sr_, meta->sound_start,
                                                meta->sound_end, yin_win_);
        meta->chord = 0;
        if(!c.found) return;
        meta->has_pitch = true;
        meta->chord = 1;
        meta->pitch_freq = c.freq_hz;
        meta->pitch_cents = c.cents;
        chord_count_++;
    }
    inline uint32_t ChordCount() const { return chord_count_; }

    // ---- controls-79: note by note (Steve Dec 17, "autotune (no ui)") ----
    // The whole take is already moved onto its nearest note (a pitch
    // setting, the audio untouched). Now each note in it is too: its notes
    // are read every 43 ms, grouped into notes (a new note where the pitch
    // moves more than 3/4 of a semitone), and each note gets the step that
    // puts its middle on the grid, kept as a small table beside the take
    // (a step a 1024 frames). The voice reads the take a touch faster or
    // slower there, easing between notes; inside a note nothing changes, so
    // a scoop or vibrato stays his. Nothing rendered: the dry take is what
    // plays, and the table is worked out again for any pitched take that
    // turns up in a buffer (a new take, a key brought back, the keys at
    // power on), a window a main-loop pass. Not for chords, drums, the
    // unpitched, long takes, loops or layers.
    void SetTuneMem(int8_t* m)
    {
        for(size_t s = 0; s < kKidNumSlots; s++) slots_[s].tune = m + s * kKidTuneSteps;
        temp_.tune = m + kKidNumSlots * kKidTuneSteps;
        dry_.tune = m + (kKidNumSlots + 1) * kKidTuneSteps; // controls-121
    }
    // controls-80: room for each buffer's pitch marks (kKidMarkCap each).
    void SetMarkMem(uint32_t* m, int8_t* notes)
    {
        for(size_t s = 0; s < kKidNumSlots; s++)
        {
            slots_[s].marks = m + s * kKidMarkCap;
            slots_[s].note = notes + s * kKidTuneSteps;
        }
        temp_.marks = m + kKidNumSlots * kKidMarkCap;
        temp_.note = notes + kKidNumSlots * kKidTuneSteps;
        dry_.marks = m + (kKidNumSlots + 1) * kKidMarkCap; // controls-121
        dry_.note = notes + (kKidNumSlots + 1) * kKidTuneSteps;
    }
    static constexpr size_t kTuneMaxWin = kKidSlotFrames / kTuneWinFrames + 1;
    // controls-81 (Steve Dec 17: "it's too hard to get it to recognize a
    // song", "Do the sung fix"): a fresh take with no one pitch (a melody
    // with vibrato rarely has one) or read as a chord is read note by note
    // too; if he sang (two notes or more, each held), its most held note
    // becomes its pitch and it's read again as a pitched take.
    bool TempMelodyPending() const { return melody_pend_ && melody_pend_gen_ == temp_.gen; }
    bool TuneWants(const KidBuffer& b, const KidSlotMeta& m, bool temp) const
    {
        if(b.tune == nullptr || b.Empty() || b.Length() > kKidSlotFrames || b.Length() < 4 * kTuneWinFrames)
            return false;
        const bool pitched = m.has_pitch && !m.chord && m.pitch_freq > 0.f;
        if(temp)
            return temp_waiting_ && !recording_ && !TempLong() && !prerolling_
                   && (pitched || TempMelodyPending());
        return pitched && m.source == KidSlotSource::MIC && m.file_frames == 0;
    }
    inline bool TuneFresh(const KidBuffer& b, const KidSlotMeta& m) const
    {
        return b.tune_gen == b.gen && b.tune_f0 == m.pitch_freq;
    }
    // controls-121: the loaded dry take still being read (its notes, then
    // its grains' levels), or waiting its turn.
    bool DryReading() const
    {
        if(!dry_read_ || !TuneWants(dry_, dry_rmeta_, false)) return false;
        if(!TuneFresh(dry_, dry_rmeta_) || tune_buf_ == &dry_ || gm_buf_ == &dry_) return true;
        return false;
    }
    // controls-119: how loud its grains play moved up or down against the
    // take itself, one step of 2^(1/2) a call: 0.25 s of grains made off to
    // the side from its loudest part on (the pluck, which is most of how
    // loud a note sounds), against the take there.
    KidBuffer* gm_buf_ = nullptr;
    int gm_k_ = 0;
    uint32_t gm_w0_ = 0, gm_gen_ = 0;
    KidVoice gm_v_;
    KID_OS void GmStep(KidBuffer& b)
    {
        const uint32_t len = (uint32_t)b.Length();
        constexpr uint32_t kSkip = 960, kRun = 12000 + kSkip, kBlk = 2400;
        if(gm_k_ == 0)
        {
            if(!BufferGrains(b) || len < kRun + kBlk * 3) { gm_buf_ = nullptr; return; }
            double best = -1.0; uint32_t at = 0;
            for(uint32_t f = 0; f + kBlk <= len - kRun - kBlk * 2; f += kBlk)
            {
                double e = 0.0;
                for(uint32_t i = f; i < f + kBlk; i++) { const float v = (float)b.mem[i * 2] + (float)b.mem[i * 2 + 1]; e += (double)(v * v); }
                if(e > best) { best = e; at = f; }
            }
            gm_w0_ = at >= kSkip ? at - kSkip : 0; // from its loudest 50 ms on
            gm_gen_ = b.gen;
        }
        if(b.gen != gm_gen_ || !BufferGrains(b)) { gm_buf_ = nullptr; return; }
        KidVoice& v = gm_v_;
        v = KidVoice();
        v.src = &b;
        v.psola = true;
        v.stream_ch = 0; // no tuning
        v.speed = exp2f(.5f * (float)gm_k_ - 2.f);
        v.start_frame = 0.f;
        v.end_frame = (float)len;
        v.pos = (double)gm_w0_;
        double ps = 0.0, po = 0.0;
        for(uint32_t i = 0; i < kRun; i++)
        {
            const uint32_t pi = (uint32_t)v.pos;
            float l = 0.f, r = 0.f;
            RenderPsola(v, &l, &r);
            if(i < kSkip) continue;
            const float sv = ((float)b.mem[pi * 2] + (float)b.mem[pi * 2 + 1]) * (1.f / 32768.f), ov = l + r;
            ps += (double)(sv * sv);
            po += (double)(ov * ov);
        }
        b.gm_tab[gm_k_] = po > 1e-12 ? daisysp::fclamp(sqrtf((float)(ps / po)), .5f, 4.f) : 1.f;
        if(++gm_k_ >= 8)
        {
            b.gm_gen = gm_gen_;
            b.gm_ok = 1;
            gm_buf_ = nullptr;
        }
    }
    KID_OS void PollTune()
    {
        // controls-110 (Steve Dec 29: saves blinked red from 108 on, which
        // first read a single note's pitch marks; "Build 110"): no note
        // reading while a save goes to the card; it carries on after.
        if(store_active_) return;
        if(recording_ && st_on_) { StreamStep(); return; } // controls-121
        if(gm_buf_ != nullptr && tune_buf_ == nullptr)
        {
            GmStep(*gm_buf_);
            return;
        }
        if(tune_buf_ == nullptr)
        {
            // Next: CHOMPI's take first, then the keys in turn.
            KidBuffer* pick = nullptr;
            if(TuneWants(temp_, temp_meta_, true) && !TuneFresh(temp_, temp_meta_))
            {
                pick = &temp_;
                tune_meta_ = &temp_meta_;
            }
            else if(dry_read_ && TuneWants(dry_, dry_rmeta_, false) && !TuneFresh(dry_, dry_rmeta_))
            {
                pick = &dry_; // controls-121: before it swaps onto CHOMPI
                tune_meta_ = &dry_rmeta_;
            }
            else if(!IsLoadingSlots() && !store_active_)
                for(size_t k = 0; k < kKidNumSlots && pick == nullptr; k++)
                {
                    const size_t s = (tune_scan_ + k) % kKidNumSlots;
                    if(TuneWants(slots_[s], slot_meta_[s], false) && !TuneFresh(slots_[s], slot_meta_[s]))
                    {
                        pick = &slots_[s];
                        tune_meta_ = &slot_meta_[s];
                        tune_scan_ = (s + 1) % kKidNumSlots;
                    }
                }
            if(pick == nullptr) return;
            tune_buf_ = pick;
            tune_job_gen_ = pick->gen;
            tune_job_f0_ = tune_meta_->pitch_freq;
            pick->tune_ok = 0;
            pick->marks_ok = 0;
            pick->sung = 0;
            tune_w_ = 0;
            tune_mk_on_ = false;
            const size_t len = pick->Length();
            tune_nw_ = (len - kTuneWinFrames) / kTuneWinFrames + 1;
            if(tune_nw_ > kTuneMaxWin) tune_nw_ = kTuneMaxWin;
            // controls-121: the windows read while it recorded.
            if(pick == &temp_ && st_ok_ && temp_.gen == st_gen_ && len == st_len_)
            {
                tune_w_ = st_nw_ < tune_nw_ ? st_nw_ : tune_nw_;
                for(size_t w = 0; w < tune_w_; w++) tune_m_[w] = st_raw_[w];
            }
            return;
        }
        KidBuffer& b = *tune_buf_;
        const bool temp = tune_buf_ == &temp_;
        if(b.gen != tune_job_gen_ || tune_meta_->pitch_freq != tune_job_f0_
           || !TuneWants(b, *tune_meta_, temp))
        {
            tune_buf_ = nullptr; // it changed under the job: start again
            return;
        }
        if(tune_w_ < tune_nw_)
        {
            const size_t ws = tune_w_ * kTuneWinFrames;
            tune_m_[tune_w_] = ws + kTuneWinFrames <= b.Length()
                                   ? TuneWin(b.mem, ws) : 0.f;
            tune_w_++;
            return;
        }
        if(!tune_mk_on_)
        {
            if(temp && TempMelodyPending())
            {
                // controls-81: a take with no one pitch, read note by note.
                // Sung: its most held note is its pitch (the next pass reads
                // it again as a pitched take). Not: it stays as it was, no
                // tuning.
                float home = 0.f;
                const int held = TuneFinish(b, 0.f, &home);
                melody_pend_ = false;
                const bool strum = held >= 2 && home > 0.f && NotesRingOver(b); // controls-83
                if(strum) strum_count_++;
                if(held >= 2 && home > 0.f && !strum)
                {
                    KidSlotMeta& tm = temp_meta_;
                    const float near = roundf(home);
                    tm.has_pitch = true;
                    tm.chord = 0;
                    tm.pitch_freq = 440.f * powf(2.f, (home - 69.f) / 12.f);
                    tm.pitch_cents = 100.f * (home - near);
                    melody_count_++;
                    MarkTakeNote();
                }
                for(size_t e = 0; e < kKidTuneSteps; e++) b.tune[e] = 0;
                b.tune_f0 = tune_job_f0_; // a new pitch: read again
                b.tune_gen = tune_job_gen_;
                b.tune_ok = 0;
                tune_buf_ = nullptr;
                return;
            }
            // controls-80: sung (two notes or more, one after another):
            // its pitch marks next, a few a pass, while tune_m_ still
            // holds its notes. controls-81: each held about 0.2 s.
            const int held = TuneFinish(b, tune_meta_->pitch_freq);
            if(held >= 2 && NotesRingOver(b))
            {
                // controls-83: a strum, not singing: no note-by-note
                // tuning (as for a chord); it plays as recorded.
                for(size_t e = 0; e < kKidTuneSteps; e++) b.tune[e] = 0;
                if(b.note != nullptr) for(size_t e = 0; e < kKidTuneSteps; e++) b.note[e] = -1;
                strum_count_++;
            }
            else if(held >= 1 && b.marks != nullptr)
            {
                // controls-108 (Steve Dec 26: "i recorded a distorted
                // electric guitar. it didn't sound natural like the uke
                // did when played across the chromatic keyboard."; "Build
                // 108"): a single held note gets pitch marks too, so the
                // keys move its note and keep its tone (no lip smacks, no
                // sung key lights, and held it sustains on its tail).
                tune_mk_on_ = true;
                tune_mk_sung_ = held >= 2;
                tune_mk_ph_ = 0;
                tune_mk_cur_ = 0;
                tune_mk_lm_ = -1;
                tune_mk_lv_ = false;
                tune_mk_n_ = 0;
                if(StreamMarksFit(b)) // controls-121: the ones read as it recorded
                {
                    tune_mk_cur_ = st_mk_cur_; tune_mk_lm_ = st_mk_lm_;
                    tune_mk_lv_ = st_mk_lv_; tune_mk_n_ = st_mk_n_;
                }
                return;
            }
        }
        else
        {
            if(tune_mk_ph_ == 0)
            {
                if(!MarkStep(b))
                    return;
                tune_mk_ph_ = 1;
                tune_mk_i_ = 0;
                tune_mk_top_ = 0;
                if(tune_mk_sung_ && tune_mk_n_ > 0 && tune_mk_n_ < kKidMarkCap)
                    return; // the lip smacks next
            }
            else if(!SmackStep(b))
                return;
            tune_mk_on_ = false;
            if(tune_mk_n_ > 0 && tune_mk_n_ < kKidMarkCap)
            {
                b.nmarks = tune_mk_n_;
                b.marks_gen = tune_job_gen_;
                b.sung = tune_mk_sung_ ? 1 : 0;
                b.marks_ok = 1;
                if(tune_mk_sung_) sung_done_++; else mono_done_++;
                b.gm_ok = 0; // controls-119: its grains' levels next
                gm_buf_ = &b;
                gm_k_ = 0;
            }
        }
        b.tune_f0 = tune_job_f0_;
        b.tune_gen = tune_job_gen_;
        b.tune_ok = 1;
        tune_done_++;
        tune_buf_ = nullptr;
    }
    // controls-83 (Steve Dec 18, a strum then a trim: "one time the second
    // strum was a totally different pitch. another time it was like all
    // out of tune"; "another time some audio artifacts"): a strum can pass
    // the singing test (two notes, each held 0.2 s) when one string, then
    // another, rings loudest. Singing has one note at a time; a strum
    // leaves the earlier strings ringing under each new note. So after
    // the notes are read: for each held note, how much of the one or two
    // held before it is still there (its level at its own pitch, against
    // its level while it was the note: a fading string keeps a good part,
    // a voice that moved on keeps almost none). Most still ringing: a
    // strum (a uke strum keeps about -8 dB; singing stays under -20). A pair
    // where one note sits on a harmonic of the other can't tell, and is
    // left out; with none left, it stays singing. Main loop, once a take.
    static constexpr size_t kRingWin = 2 * kTuneWinFrames; // 85 ms, 12 Hz bins
    static constexpr float kRingLevel = .03f; // -15 dB
    static constexpr float kRingGhost = .003f; // -25 dB
    // A window's level at f (power, Hann, one Goertzel).
    float RingShareAt(const KidBuffer& b, size_t a, float f) const
    {
        const size_t N = kRingWin;
        if(a + N > b.Length()) return -1.f;
        const float k = 2.f * cosf(2.f * 3.14159265f * f / sr_);
        const float dc = cosf(2.f * 3.14159265f / (float)N), ds = sinf(2.f * 3.14159265f / (float)N);
        float c = 1.f, sn = 0.f, s1 = 0.f, s2 = 0.f;
        double en = 0.0;
        for(size_t i = 0; i < N; i++)
        {
            const float x = ((float)b.mem[(a + i) * 2] + (float)b.mem[(a + i) * 2 + 1]) * (.5f - .5f * c);
            const float s0 = x + k * s1 - s2;
            s2 = s1;
            s1 = s0;
            en += (double)x * x;
            const float cn = c * dc - sn * ds;
            sn = sn * dc + c * ds;
            c = cn;
        }
        if(en <= 1e3) return -1.f;
        const float p = s1 * s1 + s2 * s2 - k * s1 * s2;
        return p / ((float)N * (float)N);
    }
    // The median level at f over up to 7 windows spread over [w0, w1).
    float RingShareRun(const KidBuffer& b, int w0, int w1, float f) const
    {
        float v[7];
        int n = 0;
        const int span = w1 - w0;
        if(span <= 0) return -1.f;
        const int cnt = span < 7 ? span : 7;
        for(int i = 0; i < cnt; i++)
        {
            const int w = w0 + (int)((long)i * span / cnt);
            const float sh = RingShareAt(b, (size_t)w * kTuneWinFrames, f);
            if(sh >= 0.f) v[n++] = sh;
        }
        if(n == 0) return -1.f;
        std::sort(v, v + n);
        return v[n / 2];
    }
    KID_OS bool NotesRingOver(const KidBuffer& b) const
    {
        const int nw = (int)tune_nw_;
        int rs[16], re[16];
        float rf[16], own[16];
        int nr = 0;
        for(int w = 0; w < nw && nr < 16;)
        {
            const int8_t note = tune_note_[w];
            if(note < 0) { w++; continue; }
            int e = w;
            while(e < nw && tune_note_[e] == note) e++;
            if(e - w >= kSungHeldWin)
            {
                float sum = 0.f;
                int c = 0;
                for(int k = w; k < e; k++) if(tune_m_[k] > 0.f) { sum += tune_m_[k]; c++; }
                if(c > 0)
                {
                    rs[nr] = w;
                    re[nr] = e;
                    rf[nr] = 440.f * powf(2.f, (sum / (float)c - 69.f) / 12.f);
                    own[nr] = RingShareRun(b, w, e, rf[nr]);
                    nr++;
                }
            }
            w = e;
        }
        const float bin = sr_ / (float)kRingWin;
        int tested = 0, rang = 0;
        // A held note with almost nothing at its own pitch (under -25 dB of
        // the loudest held note) is no note at all: the common period of
        // a chord's strings. That counts as a strum too.
        float top = 0.f;
        for(int i = 0; i < nr; i++) if(own[i] > top) top = own[i];
        for(int i = 0; i < nr; i++)
            if(own[i] >= 0.f && own[i] < kRingGhost * top) { tested++; rang++; }
        for(int i = 1; i < nr; i++)
            for(int j = i - 2 < 0 ? 0 : i - 2; j < i; j++)
            {
                const float fa = rf[j], fb = rf[i];
                if(own[j] <= 0.f || own[i] < kRingGhost * top || fabsf(12.f * log2f(fa / fb)) < .75f) continue;
                bool near = false; // fa on (or beside) a harmonic of the new note
                for(int h = 1; h <= 8 && !near; h++) if(fabsf(fa - h * fb) < 2.5f * bin) near = true;
                if(near) continue;
                const int b0 = rs[i] + 2 < re[i] ? rs[i] + 2 : rs[i]; // past the change
                const float sh = RingShareRun(b, b0, re[i], fa);
                if(sh < 0.f) continue;
                tested++;
                if(sh > kRingLevel * own[j]) rang++;
            }
        return tested > 0 && 2 * rang >= tested;
    }
    inline uint32_t StrumCount() const { return strum_count_; }
    // Notes from the windows, then each table step's cents.
    // controls-81 (Steve Dec 17: "Do the sung fix"): returns how many
    // different notes are each held about 0.2 s (5 windows) or more; two
    // or more is singing. *home: the most held one's MIDI note. Gaps
    // inside a note (a breath, a rough patch) take the note's pitch, so
    // the whole note moves with the key.
    static constexpr int kSungHeldWin = 5;
    // controls-121: the note windows shaped (a lone octave slip dropped,
    // runs of one note found, the gaps inside a run filled with its note),
    // each run handed to on_run(start, end, its note, its windows). The
    // same for a whole take (all) and, while it records, for the windows
    // so far: then nw_slip windows are known, the last isn't checked for a
    // slip, and the run still going isn't closed. Returns the first window
    // whose value may still change (nw_slip for a whole take).
    template<class F>
    int TuneShape(float* m, int nw, bool all, F&& on_run)
    {
        // A lone window far from both neighbours (an octave slip): dropped.
        for(int w = 1; w + 1 < nw; w++)
            if(m[w] > 0.f && m[w - 1] > 0.f && m[w + 1] > 0.f && fabsf(m[w] - m[w - 1]) > 1.f
               && fabsf(m[w] - m[w + 1]) > 1.f && fabsf(m[w - 1] - m[w + 1]) < .5f)
                m[w] = 0.f;
        const int nr = all ? nw : nw - 1; // (the last one's slip check waits for the next)
        // Runs: a note goes on while the pitch stays within 3/4 of a
        // semitone of its mean so far, across gaps of up to 2 windows.
        int rs = -1, gap = 0, cnt = 0;
        float sum = 0.f;
        auto close = [&](int end) {
            if(rs >= 0 && cnt >= 2)
            {
                float v[kTuneMaxWin];
                int k = 0;
                for(int w = rs; w < end; w++) if(m[w] > 0.f) v[k++] = m[w];
                for(int i = 1; i < k; i++) { const float t = v[i]; int j = i; while(j > 0 && v[j - 1] > t) { v[j] = v[j - 1]; j--; } v[j] = t; }
                const float med = (k & 1) ? v[k / 2] : .5f * (v[k / 2 - 1] + v[k / 2]);
                for(int w = rs; w < end; w++) if(m[w] <= 0.f) m[w] = med; // controls-81
                on_run(rs, end, med, cnt);
            }
            rs = -1; cnt = 0; sum = 0.f; gap = 0;
        };
        for(int w = 0; w < nr; w++)
        {
            if(m[w] <= 0.f)
            {
                if(rs >= 0 && ++gap > 2) close(w - gap + 1);
                continue;
            }
            if(rs >= 0 && fabsf(m[w] - sum / (float)cnt) > .75f) close(w - gap);
            if(rs < 0) rs = w;
            gap = 0;
            cnt++;
            sum += m[w];
        }
        if(all) { close(nw); return nw; }
        // Still going: its windows with a note are settled, the gaps in it
        // aren't (filled only once it ends).
        int f = rs >= 0 ? rs : nr;
        while(f < nr && m[f] > 0.f) f++;
        return f;
    }
    KID_OS int TuneFinish(KidBuffer& b, float f0, float* home = nullptr)
    {
        int held = 0;           // controls-81: distinct notes held 0.2 s
        float held_med[8];
        int home_cnt = 0;
        if(home != nullptr) *home = 0.f;
        const int nw = (int)tune_nw_;
        // controls-81: no pitch for the whole take yet (a melody): the A440
        // grid, worked out again once its home note is its pitch.
        const float base = f0 > 0.f ? 69.f + 12.f * log2f(f0 / 440.f) : 69.f;
        int8_t* step = tune_step_; // per window: the note's cents, or 127 = none
        for(int w = 0; w < nw; w++) step[w] = 127;
        for(int w = 0; w < nw; w++) tune_note_[w] = -1; // controls-80
        TuneShape(tune_m_, nw, true, [&](int rs, int end, float med, int cnt) {
            if(cnt >= kSungHeldWin)
            {
                bool fresh = true;
                for(int h = 0; h < held && h < 8; h++)
                    if(fabsf(held_med[h] - med) < .75f) fresh = false;
                if(fresh && held < 8) held_med[held++] = med;
                if(cnt > home_cnt && home != nullptr) { home_cnt = cnt; *home = med; }
            }
            const float x = med - base; // the whole take's step is already in
            float c = 100.f * (roundf(x) - x);
            c = c > 50.f ? 50.f : (c < -50.f ? -50.f : c);
            for(int w = rs; w < end; w++) step[w] = (int8_t)lroundf(c);
            for(int w = rs; w < end && w < (int)kTuneMaxWin; w++) tune_note_[w] = (int8_t)lroundf(base + roundf(x));
        });
        // Between notes and after the last, the note before holds (its
        // ring); before the first, the first.
        int8_t first = 0;
        for(int w = 0; w < nw; w++) if(step[w] != 127) { first = step[w]; break; }
        int8_t hold = first;
        size_t e = 0;
        for(int w = 0; w < nw; w++)
        {
            if(step[w] != 127) hold = step[w];
            for(size_t k = 0; k < kTuneWinFrames / kKidTuneFrames && e < kKidTuneSteps; k++)
            {
                if(b.note != nullptr) b.note[e] = tune_note_[w];
                b.tune[e++] = hold;
            }
        }
        while(e < kKidTuneSteps)
        {
            if(b.note != nullptr) b.note[e] = -1;
            b.tune[e++] = hold;
        }
        return held;
    }
    // controls-80: pitch marks, one a period of the voice where tune_m_
    // has a note (each found by lining the next period up with the last),
    // one every kKidMarkUnv frames where it has none. A few a pass;
    // true when the take is done (or the cap is hit: tune_mk_n_ = cap).
    inline float MarkMono(const KidBuffer& b, int64_t f) const
    {
        if(f < 0 || f >= (int64_t)b.Length()) return 0.f;
        const int16_t* m = b.mem;
        if(mk_ring_ != nullptr) { m = mk_ring_; f &= (int64_t)kKidStreamRing - 1; } // controls-121
        return (float)m[f * 2] + (float)m[f * 2 + 1];
    }
    __attribute__((noinline)) KID_NOCLONE bool MarkStep(KidBuffer& b)
    {
        const float* nm = mk_notes_ != nullptr ? mk_notes_ : tune_m_; // controls-121
        const int64_t len = (int64_t)b.Length();
        int work = 0; // multiply-adds this pass (about a millisecond's worth)
        for(int it = 0; it < 64 && work < 200000; it++)
        {
            if(tune_mk_cur_ >= len || tune_mk_n_ >= kKidMarkCap)
                return true;
            size_t w = (size_t)tune_mk_cur_ / kTuneWinFrames;
            if(w >= tune_nw_) w = tune_nw_ - 1;
            const float note = nm[w];
            if(mk_notes_ != nullptr)
            {
                // controls-121: while it records, only where all this mark
                // reads is settled (and still in the ring).
                const int64_t reach = note > 0.f
                    ? 2 * (int64_t)(sr_ / (440.f * powf(2.f, (note - 69.f) / 12.f))) + 4
                    : (int64_t)kKidMarkUnv + 1;
                const int64_t base = tune_mk_lm_ >= 0 ? tune_mk_lm_ : tune_mk_cur_;
                if(tune_mk_cur_ + reach > mk_lim_ || (note > 0.f && base - reach < mk_lo_))
                    return false;
            }
            int64_t mark;
            bool voiced = false;
            if(note > 0.f)
            {
                const float P = sr_ / (440.f * powf(2.f, (note - 69.f) / 12.f));
                const int Pi = (int)P;
                voiced = true;
                if(!tune_mk_lv_ || tune_mk_lm_ < 0)
                {
                    // A voiced stretch starts: its first mark on the
                    // period's biggest swing.
                    int64_t from = tune_mk_cur_;
                    if(tune_mk_lm_ >= 0 && from < tune_mk_lm_ + Pi / 2) from = tune_mk_lm_ + Pi / 2;
                    mark = from;
                    float best = -1.f;
                    for(int64_t f = from; f < from + Pi && f < len; f++)
                    {
                        const float a = fabsf(MarkMono(b, f));
                        if(a > best) { best = a; mark = f; }
                    }
                }
                else
                {
                    // The next period: where it best matches the last one.
                    const int64_t pred = tune_mk_lm_ + Pi;
                    const int sr = Pi / 5 > 2 ? Pi / 5 : 2;
                    const int h = Pi / 2;
                    mark = pred;
                    work += (2 * sr + 1) * h;
                    float best = -1e30f;
                    for(int d = -sr; d <= sr; d++)
                    {
                        const int64_t c = pred + d;
                        float xy = 0.f, yy = 1.f;
                        for(int i = -h; i < h; i += 2)
                        {
                            const float x = MarkMono(b, tune_mk_lm_ + i), y = MarkMono(b, c + i);
                            xy += x * y;
                            yy += y * y;
                        }
                        const float sc = xy / sqrtf(yy);
                        if(sc > best) { best = sc; mark = c; }
                    }
                }
            }
            else
                mark = tune_mk_lm_ < 0 ? tune_mk_cur_
                                      : std::max(tune_mk_cur_, tune_mk_lm_ + (int64_t)kKidMarkUnv);
            if(mark >= len) { tune_mk_cur_ = len; return true; }
            if(tune_mk_lm_ >= 0 && mark <= tune_mk_lm_) mark = tune_mk_lm_ + 1;
            b.marks[tune_mk_n_++] = (uint32_t)mark | (voiced ? kKidMarkVoiced : 0u);
            tune_mk_lm_ = mark;
            tune_mk_lv_ = voiced;
            tune_mk_cur_ = mark + 1;
        }
        return false;
    }
    // controls-80 (Steve: "while you're autotuning, can you also strip out
    // lip smacks"): each mark's level (8 log2 of the loudest of its
    // grain) goes in its spare bits, a few hundred a pass; then one sweep
    // mutes the marks of a short burst (5 unvoiced marks, about 25 ms, or
    // fewer) with quiet on both sides, in a gap at least 80 ms from any
    // note, and one mark either side of it. The take itself is untouched
    // (marks are worked out again whenever it turns up in a buffer).
    bool SmackStep(KidBuffer& b)
    {
        const uint32_t n = tune_mk_n_;
        int work = 0;
        while(tune_mk_i_ < n && work < 200000)
        {
            const uint32_t i = tune_mk_i_++;
            const int64_t c = (int64_t)(b.marks[i] & kKidMarkFrame);
            float pk = 0.f;
            for(int64_t f = c - kKidMarkUnv / 2; f < c + kKidMarkUnv / 2; f++)
            {
                const float x = fabsf(MarkMono(b, f));
                if(x > pk) pk = x;
            }
            work += kKidMarkUnv;
            const uint32_t code = (uint32_t)std::min(255.f, 8.f * log2f(1.f + pk));
            b.marks[i] = (b.marks[i] & ~(kKidMarkLvl | kKidMarkMute)) | (code << 20);
            if(code > tune_mk_top_) tune_mk_top_ = code;
        }
        if(tune_mk_i_ < n)
            return false;
        const uint32_t thr = tune_mk_top_ > 43 ? tune_mk_top_ - 43 : 0; // about 32 dB down
        auto voiced = [&](int64_t i) { return (b.marks[i] & kKidMarkVoiced) != 0; };
        auto fr = [&](int64_t i) { return (int64_t)(b.marks[i] & kKidMarkFrame); };
        auto loud = [&](int64_t i) { return ((b.marks[i] & kKidMarkLvl) >> 20) > thr; };
        const int64_t far = (int64_t)(.08f * sr_), half = kKidMarkUnv / 2;
        int64_t prev_v = -(int64_t)1 << 40;
        int64_t i = 0;
        while(i < (int64_t)n)
        {
            if(voiced(i)) { prev_v = fr(i); i++; continue; }
            int64_t j = i;
            while(j < (int64_t)n && !voiced(j)) j++;
            const int64_t next_v = j < (int64_t)n ? fr(j) : (int64_t)1 << 40;
            for(int64_t k = i; k < j;)
            {
                if(!loud(k)) { k++; continue; }
                int64_t e = k;
                while(e < j && loud(e)) e++;
                bool ok = e - k <= 5 && fr(k) - half - prev_v > far && next_v - (fr(e - 1) + half) > far;
                for(int64_t d = 1; ok && d <= 2; d++)
                {
                    if(k - d >= 0 && (k - d < i || loud(k - d))) ok = false;
                    if(e - 1 + d < (int64_t)n && (e - 1 + d >= j || loud(e - 1 + d))) ok = false;
                }
                if(ok)
                    for(int64_t m = std::max(i, k - 1); m <= std::min(j - 1, e); m++)
                        b.marks[m] |= kKidMarkMute;
                k = e;
            }
            i = j;
        }
        for(uint32_t m = 0; m < n; m++) b.marks[m] &= ~kKidMarkLvl;
        return true;
    }
    inline uint32_t SmackCount(const KidBuffer& b) const
    {
        uint32_t c = 0;
        for(uint32_t m = 0; m < b.nmarks; m++) c += (b.marks[m] & kKidMarkMute) ? 1 : 0;
        return c;
    }
    uint32_t TempSmackMarks() const { return BufferSung(temp_) ? SmackCount(temp_) : 0; }
    inline uint32_t SungCount() const { return sung_done_; }
    // controls-80 (Steve Dec 17: "thinking about sung autotune lighting up
    // keys as you sing", on playback; "Yes, add it to 80"): the note the
    // newest harmonizing voice sings right now (MIDI, after the key and
    // knob 1) and how loud, chromatic only. False in a gap or with none.
    bool SungNoteNow(int* midi, float* level)
    {
        if(per_key_mode_) return false;
        const KidVoice* best = nullptr;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(v.active && v.psola && v.env_target > 0.f && v.src != nullptr
               && BufferSung(*v.src) && (best == nullptr || v.seq > best->seq))
                best = &v;
        }
        if(best == nullptr || best->src->note == nullptr || best->src->gen != best->src_gen) return false;
        size_t i = best->pos <= 0.0 ? 0 : (size_t)best->pos / kKidTuneFrames;
        if(i >= kKidTuneSteps) i = kKidTuneSteps - 1;
        const int n = best->src->note[i];
        if(n < 0) return false;
        float r = fabsf(best->speed);
        r = r < .25f ? .25f : (r > 3.f ? 3.f : r);
        const int shift = (int)lroundf(12.f * log2f(r));
        // controls-82 (Steve Dec 18: "it shows the lowest matching notes on
        // the keyboard. if i start at c (key 8) it plays all other notes on
        // the left side"): the take's home note (its most held one, the
        // note the autotune puts on the key) shows on the key pressed,
        // whole octaves moved, so the tune sits around that key: notes
        // above it light to its right, notes below to its left. The note
        // names stay what's heard.
        int oct = 0;
        if(best->ratio > 0.f)
        {
            uint16_t cnt[128] = {};
            const size_t j0 = best->start_frame <= 0.f ? 0 : (size_t)best->start_frame / kKidTuneFrames;
            size_t j1 = (size_t)best->end_frame / kKidTuneFrames + 1;
            if(j1 > kKidTuneSteps) j1 = kKidTuneSteps;
            int home = -1;
            for(size_t j = j0; j < j1; j++)
            {
                const int q = best->src->note[j];
                if(q < 0 || q > 127) continue;
                if(++cnt[q] > (home < 0 ? 0 : cnt[home])) home = q;
            }
            if(home >= 0)
            {
                const int key_midi = 60 + (int)lroundf(12.f * log2f(best->ratio));
                oct = 12 * (int)floorf((float)(key_midi - (home + shift)) / 12.f + .5f);
            }
        }
        *midi = n + shift + oct;
        *level = best->lvl;
        return true;
    }
    // controls-108: a single note's pitch marks, or a sung take's: it
    // plays as grains on the keys.
    inline bool BufferGrains(const KidBuffer& b) const
    {
        return b.marks_ok && b.marks_gen == b.gen && b.nmarks > 0;
    }
    inline uint32_t MonoCount() const { return mono_done_; }
    bool TempGrains() const { return BufferGrains(temp_); }
    bool SlotGrains(int s) const { return s >= 0 && s < (int)kKidNumSlots && BufferGrains(slots_[s]); }
    inline bool BufferSung(const KidBuffer& b) const
    {
        return b.sung && b.marks_ok && b.marks_gen == b.gen && b.nmarks > 0;
    }
    bool TempSung() const { return BufferSung(temp_); }
    // controls-103: the waiting take has a note (a pitch, a chord's root,
    // or a sung tune), as opposed to a drum hit, click or noise.
    bool TempPitched() const { return temp_meta_.has_pitch || TempSung(); }
    bool SlotSung(int s) const { return s >= 0 && s < (int)kKidNumSlots && BufferSung(slots_[s]); }
    uint32_t TempMarkCount() const { return BufferSung(temp_) ? temp_.nmarks : 0; }
    inline uint32_t TuneDoneCount() const { return tune_done_; }
    inline bool TuneReady(const KidBuffer& b) const { return b.tune_ok && b.tune_gen == b.gen; }
    // ISR: what a voice's speed is multiplied by at its read position.
    inline float TuneStep(KidVoice& v) const
    {
        const KidBuffer* b = v.src;
        float want = 1.f;
        if(b != nullptr && v.stream_ch < 0 && b->tune_ok && b->tune_gen == b->gen)
        {
            size_t i = v.pos <= 0.0 ? 0 : (size_t)v.pos / kKidTuneFrames;
            if(i >= kKidTuneSteps) i = kKidTuneSteps - 1;
            const float c = (float)b->tune[i];
            want = 1.f + c * (5.7762265e-4f + c * 1.6682e-7f); // 2^(c/1200)
        }
        v.tmul += (want - v.tmul) * kTuneEase;
        return v.tmul;
    }
    static constexpr float kTuneEase = 1.f / 480.f; // ~10 ms between notes

    // ---- controls-104: smoothed slower copies of the sound the keys play ----
    // (Steve Dec 22, bells in chromatic: "on higher notes it seems to get
    // lower. happens on key 12", then "Build it".) Key 12 plays a sound at
    // its own speed; every key above reads it faster, and a bell's top
    // overtones go past half the sample rate and fold back down as lower
    // tones, lower the higher the key. Reading faster can't be fixed after
    // the read, so the main loop keeps two copies of that sound made ahead:
    // half as many samples (highs above ~10 kHz smoothed out first), and a
    // quarter. A key above 1.41x reads the half copy at half the speed, one
    // above 2.83x the quarter copy; the fold that's left lands above ~14 kHz.
    // The copies sit in the pre-roll buffer while it's idle (the SDRAM is
    // full); a CHOMPI press or a song takes it back, and they're made again
    // when it's free. Only CHOMPI's sound (or, with CHOMPI empty in
    // chromatic, the picked key's), as that's what the keys play faster.
    static constexpr int    kMipHalfTaps = 12;   // odd taps each side (47-tap halfband)
    static constexpr size_t kMipChunk    = 4096; // output frames a main-loop pass
    static constexpr float  kMipUp1      = 1.4142f;
    static constexpr float  kMipUp2      = 2.8284f;
    void MipDrop(const KidBuffer* b)
    {
        if(mip_buf_ == b) MipDropAll();
    }
    void MipDropAll()
    {
        mip_ok_ = 0;
        mip_job_ = false;
        std::atomic_signal_fence(std::memory_order_seq_cst);
    }
    const KidBuffer* MipWants() const
    {
        if(temp_waiting_ && !temp_.Empty() && !TempLong())
            return &temp_;
        if(!temp_waiting_ && !per_key_mode_ && selected_slot_ >= 0 && selected_slot_ < (int)kKidNumSlots
           && slot_meta_[selected_slot_].source == KidSlotSource::MIC
           && !MetaLong(slot_meta_[selected_slot_]) && !slots_[selected_slot_].Empty())
            return &slots_[selected_slot_];
        return nullptr;
    }
    inline bool MipFresh(const KidBuffer* b) const
    {
        return b == mip_buf_ && b->gen == mip_gen_ && b->Length() == mip_len_
               && b->mem == mip_src_ && preroll_.mem == mip_mem_;
    }
    KID_SMALL void MipTaps()
    {
        if(mip_taps_ok_) return;
        // Windowed sinc at a quarter of the rate (Blackman), its odd taps;
        // the even ones are zero, the centre a half. Summed to unity.
        float sum = .5f;
        for(int k = 0; k < kMipHalfTaps; k++)
        {
            const int n = 2 * k + 1;
            const float x = 3.14159265f * (float)n;
            const float w = .42f + .5f * cosf(x / (float)(2 * kMipHalfTaps - 1))
                            + .08f * cosf(2.f * x / (float)(2 * kMipHalfTaps - 1));
            mip_h_[k] = sinf(x * .5f) / x * w;
            sum += 2.f * mip_h_[k];
        }
        for(int k = 0; k < kMipHalfTaps; k++) mip_h_[k] /= sum;
        mip_c_ = .5f / sum;
        mip_taps_ok_ = true;
    }
    // y[i] = the smoothed x at 2i (no delay), for i in [i0, i1).
    KID_SMALL void MipHalve(const int16_t* x, size_t nx, int16_t* y, size_t i0, size_t i1) const
    {
        for(size_t i = i0; i < i1; i++)
        {
            const long c = (long)(2 * i);
            for(int ch = 0; ch < 2; ch++)
            {
                const size_t cc = (size_t)c < nx ? (size_t)c : nx - 1;
                float acc = mip_c_ * (float)x[cc * 2 + ch];
                for(int k = 0; k < kMipHalfTaps; k++)
                {
                    const long d = 2 * k + 1;
                    long a = c - d, b = c + d;
                    if(a < 0) a = 0;
                    if(b >= (long)nx) b = (long)nx - 1;
                    acc += mip_h_[k] * (float)(x[a * 2 + ch] + x[b * 2 + ch]);
                }
                y[i * 2 + ch] = (int16_t)daisysp::fclamp(roundf(acc), -32768.f, 32767.f);
            }
        }
    }
    KID_SMALL void PollMip()
    {
        if(mip_off_ || preroll_.mem == nullptr || recording_ || prerolling_ || hf_armed_ || lt_mode_ != 0
           || IsBaking() || IsLoadingSlots() || store_active_)
            return;
        const KidBuffer* b = MipWants();
        if(b == nullptr || b->Length() < 8 || (b->Length() * 3 + 3) / 4 + 2 > preroll_.capacity_frames)
            return;
        if(mip_ok_ && MipFresh(b))
            return;
        if(!mip_job_ || !MipFresh(b))
        {
            MipDropAll();
            MipTaps();
            mip_buf_ = b;
            mip_gen_ = b->gen;
            mip_len_ = b->Length();
            mip_src_ = b->mem;
            mip_mem_ = preroll_.mem;
            mip_n1_ = (mip_len_ + 1) / 2;
            mip_n2_ = (mip_n1_ + 1) / 2;
            mip_w_ = 0;
            mip_job_ = true;
            return;
        }
        int16_t* half = mip_mem_;
        int16_t* quarter = mip_mem_ + mip_n1_ * 2;
        if(mip_w_ < mip_n1_)
        {
            const size_t e = std::min(mip_n1_, mip_w_ + kMipChunk);
            MipHalve(b->mem, mip_len_, half, mip_w_, e);
            mip_w_ = e;
            return;
        }
        const size_t q = mip_w_ - mip_n1_;
        if(q < mip_n2_)
        {
            const size_t e = std::min(mip_n2_, q + kMipChunk);
            MipHalve(half, mip_n1_, quarter, q, e);
            mip_w_ = mip_n1_ + e;
            if(e < mip_n2_) return;
        }
        std::atomic_signal_fence(std::memory_order_seq_cst);
        mip_job_ = false;
        mip_ok_ = 1;
        mip_made_++;
    }
    inline uint32_t MipMadeCount() const { return mip_made_; }
    inline bool MipReady() const { return mip_ok_ && !mip_job_; }
    // ISR: read a voice from a smoothed copy when it plays fast enough to
    // need one. false: read the sound itself.
    inline bool MipRead(const KidVoice& v, const KidBuffer* src, double fpos, float start, float end,
                        float* l, float* r) const
    {
        if(!mip_ok_ || src != mip_buf_ || prerolling_ || lt_mode_ != 0 || !MipFresh(src))
            return false;
        const float sp = fabsf(v.speed * v.tmul);
        if(sp <= kMipUp1) return false;
        const int lv = sp > kMipUp2 ? 2 : 1;
        const double scale = lv == 2 ? .25 : .5;
        const int16_t* m = lv == 2 ? mip_mem_ + mip_n1_ * 2 : mip_mem_;
        const size_t n = lv == 2 ? mip_n2_ : mip_n1_;
        const double q = fpos * scale;
        size_t s = (size_t)((double)start * scale);
        size_t e = (size_t)((double)end * scale);
        if(e >= n) e = n - 1;
        if(s > e) s = e;
        size_t p0 = (size_t)q;
        if(p0 < s) p0 = s;
        if(p0 > e) p0 = e;
        const float frac = (float)(q - (double)(size_t)q);
        const size_t pm = p0 > s ? p0 - 1 : p0;
        const size_t p1 = p0 + 1 <= e ? p0 + 1 : p0;
        const size_t p2 = p1 + 1 <= e ? p1 + 1 : p1;
        *l = CubicInterp(m[pm * 2], m[p0 * 2], m[p1 * 2], m[p2 * 2], frac) * (1.f / 32768.f);
        *r = CubicInterp(m[pm * 2 + 1], m[p0 * 2 + 1], m[p1 * 2 + 1], m[p2 * 2 + 1], frac) * (1.f / 32768.f);
        mip_reads_++;
        return true;
    }

    // ---- the live note (controls-43, Dec 9, Steve: "i want live capture
    // to indicate the note captured on the key", chromatic only) ----
    // While CHOMPI records, every 100 ms, one YIN window on the newest
    // 2048 samples. The key is the one that will play the take at its own
    // speed: the note he sings, in the octave the autotune puts it in
    // (F#3..F#4, around middle C). No clear pitch for 0.25 s: no key.
    // Main loop only (yin_win_ is its scratch); per-key mode skips it.
    inline void SetLiveMem(int16_t* ring) { live_ring_ = ring; }
    inline int LiveNoteKey() const { return live_key_; }
    // The take's note, once its pitch is read (the key that plays it at
    // its own speed), and a count that moves each time a pitched take
    // lands, so the page can flash it once.
    inline int TakeNoteKey() const { return take_note_key_; }
    inline uint32_t TakeNoteSeq() const { return take_note_seq_; }
    static int KeyForMidi(float midi)
    {
        return (int)roundf(60.f - TunedShiftForBase(midi));
    }
    void LiveReset()
    {
        live_w_ = 0;
        live_next_ = kYinWindow;
        live_ok_at_ = 0;
        live_key_ = -1;
    }
    void PollLiveNote()
    {
        if(!recording_ || per_key_mode_ || live_ring_ == nullptr)
        {
            live_key_ = -1;
            return;
        }
        const uint32_t w = live_w_;
        if(w < kYinWindow || (int32_t)(w - live_next_) < 0)
            return;
        live_next_ = w + kKidLiveHopFrames;
        // The newest window ends at w; the ISR writes ahead of it into the
        // ring's other half, never over these samples.
        const uint32_t start = w - kYinWindow;
        for(size_t i = 0; i < kYinWindow; i++)
            yin_win_[i] = (float)live_ring_[(start + i) % kKidLiveRingFrames]
                        * (1.f / 32768.f);
        const float f = KidYinLive(yin_win_, sr_, yin_cmnd_);
        if(f > 0.f)
        {
            live_key_ = KeyForMidi(69.f + 12.f * log2f(f / 440.f));
            live_ok_at_ = w;
        }
        else if(w - live_ok_at_ >= kKidLiveHoldFrames)
            live_key_ = -1;
    }
    void MarkTakeNote()
    {
        float base = 0.f;
        if(!MetaBaseMidi(temp_meta_, &base))
            return;
        take_note_key_ = KeyForMidi(base);
        take_note_seq_++;
    }
    void DetectPitch(const KidBuffer& buf, KidSlotMeta* meta)
    {
        const size_t len = buf.Length();
        meta->has_pitch = false;
        meta->pitch_freq = 0.f;
        meta->pitch_cents = 0.f;
        if(len == 0)
            return;
        const KidYinResult r = KidYinDetect(buf.mem, len, sr_,
                                            meta->sound_start,
                                            meta->sound_end,
                                            yin_win_, yin_cmnd_);
        meta->has_pitch = r.has_pitch;
        meta->pitch_freq = r.freq_hz;
        meta->pitch_cents = r.cents;
    }

    // Pitch for sounds already on the card (Dec 3, Steve: the tuner "just
    // never seemed to work"). YIN only ever ran when a recording stopped,
    // so a slot recorded before pitch detection existed, or one the old,
    // stricter detector gave up on, never had a pitch — and the guide
    // stays dark for a sound with no pitch. After the slots load, every
    // recorded (mic) slot without a pitch is checked again, one slot per
    // main-loop pass so the UI stays alive; any new pitch is saved to
    // kid_meta.dat. Main loop only.
    void PollPitchBackfill()
    {
        PollTune(); // controls-79
        PollMip();  // controls-104
        if(IsLoadingSlots() || store_active_)
            return;
        if(!pitch_backfill_started_)
        {
            pitch_backfill_started_ = true;
            for(size_t i = 0; i < kKidNumSlots; i++)
                if(slot_meta_[i].source == KidSlotSource::MIC
                   && !slots_[i].Empty() && !slot_meta_[i].has_pitch)
                    pitch_backfill_mask_ |= (1u << i);
        }
        if(pitch_backfill_mask_ == 0)
            return;
        size_t i = 0;
        while(!(pitch_backfill_mask_ & (1u << i)))
            i++;
        pitch_backfill_mask_ &= ~(1u << i);
        if(slot_meta_[i].source == KidSlotSource::MIC && !slots_[i].Empty()
           && !slot_meta_[i].has_pitch)
        {
            DetectPitch(slots_[i], &slot_meta_[i]);
            if(slot_meta_[i].has_pitch)
                pitch_backfill_found_ = true;
        }
        if(pitch_backfill_mask_ == 0 && pitch_backfill_found_)
        {
            pitch_backfill_found_ = false;
            RequestSaveSlotMeta("pitch");
        }
    }

    // ---- smart sustain (Dec 3, Steve: "can we be smarter?") ---------------
    // A held recording plays its attack once, then loops a slice of its
    // ringing tail: whole pitch periods when the tuner found a pitch, cut
    // where the waveform matches and crossfaded, so there's no seam. It
    // fades at the recording's own rate, so a guitar rings out instead of
    // droning. Without a pitch it loops from the end of the attack to
    // where the tail has faded, with a 50 ms crossfade. Worked out here,
    // in the main loop, one sound per pass, whenever a sound, its trims
    // or its pitch change; the audio ISR only reads the result.
    void PollSustain()
    {
        // Held keys play once (controls-10): nothing reads the tail loop,
        // so don't spend main-loop time working it out.
        if(!kKidSmartSustain || IsLoadingSlots() || store_active_)
            return;
        for(size_t n = 0; n <= kKidNumSlots; n++)
        {
            const int idx = sus_next_;
            sus_next_ = (sus_next_ + 1) % (int)(kKidNumSlots + 1);
            const KidBuffer* b = nullptr;
            const KidSlotMeta* m = nullptr;
            if(idx == (int)kKidNumSlots)
            {
                if(!temp_waiting_ || recording_ || temp_.Empty() || TempLong())
                    continue;
                b = &temp_;
                m = &temp_meta_;
            }
            else
            {
                if(slot_meta_[idx].source != KidSlotSource::MIC
                   || slots_[idx].Empty() || slot_meta_[idx].file_frames > 0)
                    continue;
                b = &slots_[idx];
                m = &slot_meta_[idx];
            }
            KidSustain key;
            SustainKey(*b, *m, &key);
            const KidSustain& cur = sus_cache_[idx][sus_active_[idx]];
            if(cur.gen == key.gen && cur.len == key.len && cur.s == key.s
               && cur.e == key.e && cur.f0 == key.f0)
                continue;
            const int nxt = 1 - sus_active_[idx];
            ComputeSustain(*b, key, &sus_cache_[idx][nxt]);
            sus_active_[idx] = (uint8_t)nxt; // the ISR sees it from now on
            return; // one sound per main-loop pass
        }
    }
    // Tests: the sustain worked out for a slot (kKidNumSlots = the temp).
    inline const KidSustain& GetSustain(int idx) const
    {
        return sus_cache_[idx][sus_active_[idx]];
    }

    static void SustainKey(const KidBuffer& b, const KidSlotMeta& m,
                           KidSustain* k)
    {
        k->gen = b.gen;
        k->len = (uint32_t)b.Length();
        const float total = (float)k->len;
        float st = m.start_trim * total;
        float en = total - m.end_trim * total;
        if(en <= st)
        {
            st = 0.f;
            en = total;
        }
        k->s = (int32_t)st;
        k->e = (int32_t)en;
        k->f0 = m.has_pitch ? m.pitch_freq : 0.f;
        // controls-80 (Steve Dec 17, chords: "they should sustain so you
        // don't need to know"): a chord loops on its root dropped to
        // 65-130 Hz. Its notes line up again about once a low-root period,
        // so whole low periods keep the chord's shape at the join.
        if(m.has_pitch && m.chord && k->f0 > 0.f)
            while(k->f0 >= kKidSusChordTop) k->f0 *= .5f;
    }

    void ComputeSustain(const KidBuffer& b, const KidSustain& key,
                        KidSustain* out)
    {
        *out = key;
        out->ok = false;
        out->pitched = false;
        const int16_t* mem = b.mem;
        auto x = [mem](int32_t i) -> float {
            return ((float)mem[i * 2] + (float)mem[i * 2 + 1]) * .5f;
        };
        const int32_t s = key.s, e = key.e;
        const int32_t B = (int32_t)kKidSusBlock;
        const int32_t nb = (e - s) / B;
        if(nb < 8 || nb > (int32_t)kKidSusMaxBlocks)
            return;
        // controls-21 (Dec 4, Steve: "sustain still broken for notes with
        // audio on them. now it's repeating the whole thing again. i want
        // you to detect the attack and long tail, trim off attack, and
        // blend the long tail"). The old version took the loudest moment
        // of the whole sound as the attack. A real sung note is often
        // loudest late (it swells), so the "attack" landed near the end,
        // nothing was left to loop and the key fell back to repeating
        // the whole sound. Now the attack is found from the start of the
        // sound, by how fast the level changes, and the tail runs until
        // the sound really ends (or has faded well down).
        //
        // Level per block: RMS, smoothed over ~30 ms so a vibrato or one
        // loud cycle doesn't look like an edge.
        float top = 0.f;
        for(int32_t k = 0; k < nb; k++)
        {
            double acc = 0.0;
            const int32_t a = s + k * B;
            for(int32_t i = a; i < a + B; i++)
            {
                const float v = x(i);
                acc += (double)v * v;
            }
            sus_lvl_[k] = sqrtf((float)(acc / B));
        }
        {
            const int32_t sm = 3; // +-3 blocks, ~35 ms
            for(int32_t k = 0; k < nb; k++)
            {
                float sum = 0.f;
                int32_t cnt = 0;
                for(int32_t j = k - sm; j <= k + sm; j++)
                    if(j >= 0 && j < nb)
                    {
                        sum += sus_lvl_[j];
                        cnt++;
                    }
                sus_env_[k] = sum / (float)cnt;
                if(sus_env_[k] > top)
                    top = sus_env_[k];
            }
        }
        if(top < 60.f) // silence
            return;
        const float bps = sr_ / (float)B; // blocks per second
        // Onset: the first block at a quarter of the loudest level.
        int32_t kon = 0;
        while(kon < nb && sus_env_[kon] < .25f * top)
            kon++;
        // The attack is over once the level has stopped jumping: within
        // ~10% of the level 40 ms on (rising slowly, steady or fading
        // slowly all count). At least 150 ms after the onset, so a
        // consonant or breath at the start of a word is never in the
        // loop; at most 600 ms.
        const int32_t ahead = (int32_t)(.04f * bps + .5f);
        const int32_t amin = kon + (int32_t)(.15f * bps + .5f);
        const int32_t amax = kon + (int32_t)(.6f * bps + .5f);
        int32_t t0b = amin;
        while(t0b < amax && t0b + ahead < nb)
        {
            const float r = sus_env_[t0b + ahead] / (sus_env_[t0b] + 1.f);
            if(r > .9f && r < 1.12f)
                break;
            t0b++;
        }
        if(t0b >= nb - 4)
            return; // no tail to loop
        // The body level: the median level from there on.
        float body;
        {
            const int32_t n = nb - t0b;
            for(int32_t k = 0; k < n; k++)
                sus_tmp_[k] = sus_env_[t0b + k];
            std::nth_element(sus_tmp_, sus_tmp_ + n / 2, sus_tmp_ + n);
            body = sus_tmp_[n / 2];
        }
        // The tail ends where the sound has stopped (a singer stops, a
        // word ends) or faded well down: the last block still at 60% of
        // the body level, less 30 ms, so the loop never reaches the
        // release.
        int32_t t1b = nb - 1;
        while(t1b > t0b && sus_env_[t1b] < .6f * body)
            t1b--;
        t1b -= (int32_t)(.03f * bps + .5f);
        if(t1b <= t0b)
            return;
        float T0 = (float)(s + t0b * B);
        const float T1 = (float)(s + t1b * B);
        // How the level moves across the tail: a straight line through
        // ln(level), so a slow swell or wobble doesn't throw it off.
        // lev evens the loop out (any direction), so where it wraps the
        // level matches; lnk (fades only) lets a ringing sound die away
        // at its own rate while held.
        float lev = 0.f;
        {
            double sx = 0, sy = 0, sxx = 0, sxy = 0;
            int32_t n = 0;
            for(int32_t k = t0b; k <= t1b; k++)
            {
                if(sus_env_[k] <= 1.f)
                    continue;
                const double xk = (double)(k - t0b), yk = (double)logf(sus_env_[k]); // (logf: log pulls a 2 KB table)
                sx += xk; sy += yk; sxx += xk * xk; sxy += xk * yk;
                n++;
            }
            const double den = (double)n * sxx - sx * sx;
            if(n >= 4 && den > 0.0)
                lev = (float)(((double)n * sxy - sx * sy) / den) / (float)B;
            const float lev_max = kKidSusMaxFadeDbS * 0.11512925f / sr_;
            if(lev > lev_max) lev = lev_max;
            if(lev < -lev_max) lev = -lev_max;
        }
        float lnk = lev < 0.f ? lev : 0.f;
        out->lnk = lnk;
        out->lev = lev;
        float avail = T1 - T0;
        // Pitched: whole periods, cut where the waveform matches.
        if(key.f0 >= 40.f && key.f0 <= 4000.f)
        {
            const float pl = kKidSusPluckDbS * 0.11512925f / sr_;
            const bool pluck = lev < -pl;
            if(pluck)
            {
                if(avail > kKidSusPluckLoopSec * sr_) avail = kKidSusPluckLoopSec * sr_;
                out->step = kKidSusPluckStep;
                out->se = T1;
                out->lnk = -kKidSusPluckFadeDbS * 0.11512925f / sr_; // controls-105
            }
            else
            {
                // controls-110 (Steve Dec 29, his electric guitar on 109:
                // "i still hear the attack with electric guitar"): a note
                // that keeps its level but darkens (a distorted guitar)
                // looped from just after the pick to its end jumps back to
                // the bright tone by the pick at each pass. Its loop starts
                // where the tone is within 2 dB of the tail's end (upper
                // against all, 20 ms), at the latest 1.5 s before the end;
                // a steady tone (a sung note) keeps its long loop.
                const int32_t Wb = (int32_t)(.02f * sr_);
                auto tone = [&](int32_t a, float* d, float* en) {
                    float sd = 0.f, se = 0.f;
                    for(int32_t i = a; i < a + Wb; i++)
                    {
                        const float v = x(i), q = v - x(i - 1);
                        sd += q * q;
                        se += v * v;
                    }
                    *d = sd;
                    *en = se + 1.f;
                };
                float d1, e1;
                tone((int32_t)T1 - Wb, &d1, &e1);
                const float lim = T1 - kKidSusHeldLoopSec * sr_;
                while(T0 < lim)
                {
                    float d0, e0;
                    tone((int32_t)T0, &d0, &e0);
                    const float r = d0 * e1, q = d1 * e0;
                    if(r <= 1.585f * q && r >= .631f * q)
                        break;
                    T0 += .05f * sr_;
                }
                avail = T1 - T0;
            }
            const float P = sr_ / key.f0;
            // Too short a steady part (a word that dies away fast, like
            // "key"): a short loop is a stutter, so the held key loops
            // the whole sound instead.
            if(!pluck && avail < kKidSusMinLoopSec * sr_)
                return;
            // Start on a rising zero crossing just after the attack.
            int32_t ls = (int32_t)T0;
            for(int32_t i = (int32_t)T0 + 1; i < (int32_t)(T0 + P) && i < e; i++)
                if(x(i - 1) < 0.f && x(i) >= 0.f)
                {
                    ls = i;
                    break;
                }
            // Where to cut back to ls: a whole number of periods on, as
            // long as the tail allows (70-100% of it), at the spot whose
            // last ~15 ms sound most like the 15 ms before ls, so the
            // blend joins two stretches of the same shape (a vibrato or
            // a slow wobble lines up too, not just one cycle).
            const int32_t W = 32;
            const int32_t half = (int32_t)(P * .5f) + 1;
            const int32_t LW = (int32_t)(.015f * sr_);
            int32_t best = -1;
            float best_score = 0.f;
            const int32_t nmax = (int32_t)(avail / P);
            const int32_t nmin = (int32_t)(nmax * .7f);
            for(int32_t N = (nmax > 1 ? nmax : 1); N >= (nmin > 1 ? nmin : 1); N--)
            {
                const int32_t c0 = ls + (int32_t)(N * P + .5f);
                int32_t cb = -1;
                float ce = 0.f;
                for(int32_t c = c0 - half; c <= c0 + half; c++)
                {
                    if(c - W < ls + 1 || c + W >= e || c > (int32_t)T1 + half)
                        continue;
                    float err = 0.f;
                    for(int32_t w = -W; w < W; w++)
                    {
                        const float d = x(ls + w) - x(c + w);
                        err += d * d;
                    }
                    if(cb < 0 || err < ce)
                    {
                        cb = c;
                        ce = err;
                    }
                }
                if(cb < 0 || ls - LW <= s || cb - LW <= ls)
                    continue;
                // Longer look: normalised difference of the 15 ms before
                // each point.
                float d2 = 0.f, p2 = 0.f;
                for(int32_t w = 1; w <= LW; w++)
                {
                    const float a = x(ls - w), c = x(cb - w);
                    d2 += (a - c) * (a - c);
                    p2 += a * a + c * c;
                }
                const float score = d2 / (p2 + 1.f);
                if(best < 0 || score < best_score)
                {
                    best = cb;
                    best_score = score;
                }
            }
            if(best > ls)
            {
                const float L = (float)(best - ls);
                // Blend the join over ~80 ms (was 30 ms).
                float xf = kKidSusXfadeSec * sr_;
                if(xf < P)
                    xf = P;
                if(xf > L * .5f)
                    xf = L * .5f;
                if(xf > (float)(ls - s))
                    xf = (float)(ls - s);
                out->ls = (float)ls;
                out->le = (float)best;
                out->xf = xf;
                if(out->step > 0.f) // a whole number of periods, at least one
                {
                    const float Pn = sr_ / key.f0;
                    float k = roundf(out->step * L / Pn);
                    out->step = (k < 1.f ? 1.f : k) * Pn;
                }
                out->pitched = true;
                out->ok = true;
                return;
            }
        }
        // No pitch (or no room for one period): the held key loops the
        // whole sound (controls-10) unless kKidSusUnpitched.
        if(!kKidSusUnpitched)
            return;
        // Loop the tail as it is, from the end of the attack to where it
        // has faded.
        float ls = T0, le = T1;
        if(le - ls < .03f * sr_)
            le = (float)e;
        if(le - ls < .03f * sr_)
            return;
        float xf = .05f * sr_;
        if(xf > (le - ls) * .5f)
            xf = (le - ls) * .5f;
        if(xf > ls - (float)s)
            xf = ls - (float)s;
        if(xf < 1.f)
            return;
        out->ls = ls;
        out->le = le;
        out->xf = xf;
        out->ok = true;
    }

    // Check a slot's pitch again (tests).
    void QueuePitchCheck(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        slot_meta_[slot].has_pitch = false;
        pitch_backfill_started_ = true;
        pitch_backfill_mask_ |= (1u << slot);
    }

    // Statistical auto-trim (runs the moment recording stops, on the waiting
    // temp). Dead air is NOT cut — the full recording stays in the buffer;
    // the START/END points are preset to the detected sound, so turning
    // knobs 2/3 back out recovers the dead air. No sound -> full recording.
    //
    // Reworked Dec 3 (Steve: "review the existing code that's supposed to
    // trim dead space"). The old version (threshold = 4x the 20th
    // percentile, capped at HALF the loudest block, 5 ms pad) cut real
    // sound: a recording that was mostly sound put the threshold at half
    // the peak, so a decaying note lost its whole tail below -6 dB and a
    // slow attack lost its start; any blip at the very end (the CHOMPI
    // release click, a bump) counted as sound and kept all the dead air
    // before it. Now:
    //   - noise floor = 10th percentile of 5 ms block peaks;
    //   - if even that is loud (> 1/4 of the peak) there is no dead air:
    //     keep everything;
    //   - threshold = 4x floor, at least -26 dB under the peak, at most
    //     -12 dB under it;
    //   - sound = runs over the threshold, merged across gaps < 150 ms;
    //     a run < 30 ms at either edge, apart from the rest, is a click
    //     and is ignored;
    //   - the start walks back over the onset while it is still above
    //     the floor (<= 100 ms), then 10 ms pad;
    //   - the end walks forward over the decay tail while it is still
    //     above the floor (<= 1.5 s), then 20 ms pad.
    void RunAutoTrim()
    {
        const size_t len = temp_.Length();
        if(len == 0)
            return;
        float ss = 0.f, se = 1.f;
        const bool has = DetectSound(&temp_, 0, len, &ss, &se);
        // controls-41: digital silence at the start (the press click's
        // cut) is never sound, even in a take loud enough to keep it all;
        // the start goes to 10 ms before the sound, as auto-trim pads.
        if(has)
        {
            size_t z = 0;
            while(z < len && temp_.mem[z * 2] == 0 && temp_.mem[z * 2 + 1] == 0)
                z++;
            if(z > kPressFadeFrames && ss * (float)len < (float)(z - kPressFadeFrames))
                ss = (float)(z - kPressFadeFrames) / (float)len;
        }
        temp_meta_.has_sound = has;
        temp_meta_.sound_start = has ? ss : 0.f;
        temp_meta_.sound_end = has ? se : 1.f;
        temp_meta_.start_trim = temp_meta_.sound_start;
        temp_meta_.end_trim = 1.f - temp_meta_.sound_end;
        ComputeWaveform(&temp_, temp_meta_.wave_peaks);
    }

    // Find the sound in buf[from, to) (frames). On success writes the
    // sound's start/end as fractions of (to - from) and returns true.
    // Main loop only (scans the buffer).
    bool DetectSound(const KidBuffer* buf, size_t from, size_t to,
                     float* start_frac, float* end_frac)
    {
        static constexpr size_t kTrimBlock = 240;      // 5 ms at 48 kHz
        static constexpr size_t kMaxBlocks = 1400;     // scratch size
        static constexpr size_t kGapBlocks = 30;       // 150 ms
        static constexpr size_t kClickBlocks = 6;      // 30 ms
        static constexpr size_t kOnsetBlocks = 20;     // 100 ms
        static constexpr size_t kTailBlocks = 300;     // 1.5 s
        static constexpr size_t kStartPad = 2;         // 10 ms
        static constexpr size_t kEndPad = 4;           // 20 ms
        const size_t len = (to > from) ? to - from : 0;
        // Blocks may cover more than 5 ms for a long window (a loop):
        // keep the count inside the scratch arrays.
        size_t blk = kTrimBlock;
        if(len / blk > kMaxBlocks) blk = (len + kMaxBlocks - 1) / kMaxBlocks;
        const size_t nblocks = len / blk;
        if(nblocks < 4)
            return false;
        const float ms_per_block = (float)blk * 1000.f / sr_;
        auto blocks_for = [&](size_t five_ms_blocks) -> size_t {
            size_t n = (size_t)((float)five_ms_blocks * 5.f / ms_per_block + .5f);
            return n < 1 ? 1 : n;
        };
        const size_t gap = blocks_for(kGapBlocks);
        const size_t click = blocks_for(kClickBlocks);
        const size_t onset = blocks_for(kOnsetBlocks);
        const size_t tail = blocks_for(kTailBlocks);
        const size_t spad = blocks_for(kStartPad);
        const size_t epad = blocks_for(kEndPad);

        float max_peak = 0.f;
        for(size_t b = 0; b < nblocks; b++)
        {
            float peak = 0.f;
            const size_t base = from + b * blk;
            for(size_t i = 0; i < blk; i++)
            {
                const float l = fabsf((float)buf->mem[(base + i) * 2] * (1.f / 32768.f));
                const float r = fabsf((float)buf->mem[(base + i) * 2 + 1] * (1.f / 32768.f));
                if(l > peak) peak = l;
                if(r > peak) peak = r;
            }
            trim_peaks_[b] = peak;
            trim_sorted_[b] = peak;
            if(peak > max_peak) max_peak = peak;
        }
        if(max_peak < .003f)
            return false; // nothing but hiss
        // 10th percentile = the noise floor (insertion sort, <= 1400).
        for(size_t i = 1; i < nblocks; i++)
        {
            const float v = trim_sorted_[i];
            size_t j = i;
            while(j > 0 && trim_sorted_[j - 1] > v)
            {
                trim_sorted_[j] = trim_sorted_[j - 1];
                j--;
            }
            trim_sorted_[j] = v;
        }
        const float noise_floor = trim_sorted_[nblocks / 10];
        if(noise_floor > max_peak * .25f)
        {
            // Sound all the way through: no dead air to trim.
            *start_frac = 0.f;
            *end_frac = 1.f;
            return true;
        }
        float threshold = noise_floor * 4.f;
        if(threshold < max_peak * .05f) threshold = max_peak * .05f;
        if(threshold > max_peak * .25f) threshold = max_peak * .25f;
        if(threshold < .003f) threshold = .003f;
        // controls-63 (Steve Dec 15: the hiss "amplifies toward the end"):
        // the end stops once the decay is within 4x (12 dB) of the hiss,
        // not 2x, so a fading note's last stretch of plain hiss is cut.
        // A note still ringing well above the hiss is kept (the 1% of the
        // peak floor below is unchanged).
        const float tail_level = (noise_floor * 4.f > max_peak * .01f)
                                     ? noise_floor * 4.f : max_peak * .01f;

        // Runs over the threshold, gaps < `gap` merged. Track the first
        // and second run from the front and the last two from the back,
        // so a lone click at either edge can be skipped.
        size_t run_s[2] = {nblocks, nblocks}, run_e[2] = {0, 0};
        size_t last_s[2] = {nblocks, nblocks}, last_e[2] = {0, 0};
        size_t nruns = 0;
        size_t cur_s = nblocks, cur_e = 0;
        bool in_run = false;
        for(size_t b = 0; b <= nblocks; b++)
        {
            const bool above = (b < nblocks) && trim_peaks_[b] >= threshold;
            if(above)
            {
                if(in_run && b - cur_e <= gap)
                    cur_e = b;
                else
                {
                    if(in_run)
                    {
                        if(nruns < 2) { run_s[nruns] = cur_s; run_e[nruns] = cur_e; }
                        last_s[0] = last_s[1]; last_e[0] = last_e[1];
                        last_s[1] = cur_s; last_e[1] = cur_e;
                        nruns++;
                    }
                    in_run = true;
                    cur_s = cur_e = b;
                }
            }
            if(b == nblocks && in_run)
            {
                if(nruns < 2) { run_s[nruns] = cur_s; run_e[nruns] = cur_e; }
                last_s[0] = last_s[1]; last_e[0] = last_e[1];
                last_s[1] = cur_s; last_e[1] = cur_e;
                nruns++;
            }
        }
        if(nruns == 0)
            return false;
        size_t first = run_s[0];
        size_t last = last_e[1];
        if(nruns >= 2)
        {
            // A short burst at an edge, apart from the rest = a click.
            if(run_e[0] - run_s[0] + 1 < click) first = run_s[1];
            if(last_e[1] - last_s[1] + 1 < click) last = last_e[0];
            if(first > last) { first = run_s[0]; last = last_e[1]; }
        }
        // Onset: walk back while still above the floor.
        size_t sb = first;
        for(size_t n = 0; n < onset && sb > 0 && trim_peaks_[sb - 1] > tail_level; n++)
            sb--;
        sb = (sb > spad) ? sb - spad : 0;
        // Tail: walk forward while the decay is still above the floor.
        size_t eb = last;
        for(size_t n = 0; n < tail && eb + 1 < nblocks && trim_peaks_[eb + 1] > tail_level; n++)
            eb++;
        eb += 1 + epad; // end is exclusive
        size_t start_frame = sb * blk;
        size_t end_frame = eb * blk;
        if(end_frame > len) end_frame = len;
        if(end_frame <= start_frame)
            return false;
        *start_frac = (float)start_frame / (float)len;
        *end_frac = (float)end_frame / (float)len;
        return true;
    }

    // 15 slice peaks over a RAM buffer, normalised to the loudest slice
    // (so a quiet recording still draws a visible waveform).
    static void ComputeWaveform(const KidBuffer* buf, float* peaks)
    {
        for(size_t s = 0; s < kKidWaveSlices; s++)
            peaks[s] = 0.f;
        const size_t len = buf ? buf->Length() : 0;
        if(len == 0 || buf->mem == nullptr)
            return;
        const size_t per = len / kKidWaveSlices;
        float max_peak = 0.f;
        for(size_t s = 0; s < kKidWaveSlices; s++)
        {
            const size_t base = s * per;
            const size_t end = (s == kKidWaveSlices - 1) ? len : base + per;
            float peak = 0.f;
            for(size_t i = base; i < end; i++)
            {
                const float l = fabsf((float)buf->mem[i * 2] * (1.f / 32768.f));
                const float r = fabsf((float)buf->mem[i * 2 + 1] * (1.f / 32768.f));
                if(l > peak) peak = l;
                if(r > peak) peak = r;
            }
            peaks[s] = peak;
            if(peak > max_peak) max_peak = peak;
        }
        if(max_peak > 0.f)
        {
            for(size_t s = 0; s < kKidWaveSlices; s++)
                peaks[s] /= max_peak;
        }
    }

    // ---- gentle auto-balance (Steve Dec 1) ----------------------------------
    // Peak amplitude of a buffer window (0..1, int16 samples, stereo
    // interleaved). Used at store time to balance a slot's volume.
    static float BufferPeak(const KidBuffer* buf, size_t start_frame,
                            size_t frames)
    {
        if(buf == nullptr || buf->mem == nullptr || frames == 0)
            return 0.f;
        const size_t total = buf->Length();
        if(start_frame >= total)
            return 0.f;
        if(start_frame + frames > total)
            frames = total - start_frame;
        int32_t peak = 0;
        const int16_t* p = &buf->mem[start_frame * 2];
        const size_t n = frames * 2;
        for(size_t i = 0; i < n; i++)
        {
            const int32_t v = p[i] < 0 ? -(int32_t)p[i] : (int32_t)p[i];
            if(v > peak) peak = v;
        }
        return (float)peak * (1.f / 32768.f);
    }

    // Gentle auto-balance gain for a recording peak (Steve Dec 1 — he
    // is worried about surprising results, so this is deliberately
    // NOT a full normalisation to equal loudness):
    //   - Deadband: a peak already in [0.25, 0.7] is fine as-is — the
    //     slot volume stays 1.0, no change at all. Most normal
    //     recordings land here and are untouched.
    //   - Outside the deadband, the gain pulls the peak toward 0.5,
    //     but clamped to [0.5, 2.0] (controls-63; was 3.0): a whisper (peak 0.1) is
    //     lifted 2x to ~0.2 — louder, but still clearly quieter than
    //     a loud sound; a loud bang (peak 1.0) is cut to 0.5x — tamed,
    //     never silenced. A quiet sound never becomes as loud as a
    //     loud one, so the balance never surprises.
    //   - The gain is the slot's starting volume (stored in the
    //     existing per-slot volume field, kid_meta.dat v3 — no new
    //     field, no version bump). Knob 6 press-and-turn overrides it
    //     any time, on the same 0..3 scale.
    static float BalanceGainForPeak(float peak)
    {
        if(peak >= 0.25f && peak <= 0.7f) return 1.f; // deadband
        if(peak <= 0.f) return 1.f; // silence: nothing to balance
        // controls-63 (Steve Dec 15, a quiet uke take was "really loud"
        // and hissy: "build it all"): a quiet take is lifted at most 2x
        // (was 3x), so its hiss is lifted less.
        return daisysp::fclamp(0.5f / peak, 0.5f, 2.f);
    }

    // ---- looper ---------------------------------------------------------------
    inline KidLoopState GetLoopState() const { return loop_state_; }
    inline bool IsLoopEmpty() const    { return loop_state_ == KidLoopState::EMPTY; }
    inline bool IsLoopArmed() const    { return loop_state_ == KidLoopState::ARMED; }
    inline bool IsLoopPlaying() const  { return loop_state_ == KidLoopState::PLAYING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline bool IsLoopPaused() const   { return loop_state_ == KidLoopState::PAUSED; }
    inline bool IsLoopRecording() const{ return loop_state_ == KidLoopState::RECORDING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline bool IsLoopClosing() const  { return close_pending_; }
    // Where the playing loop is in its beat, 0..1 from each beat's start
    // (controls-33: yellow pulses on the beat). False with no beat.
    inline bool GetLoopBeatPhase(float* ph) const
    {
        if((loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::OVERDUBBING) || loop_bf_ == 0) return false;
        double rel = (double)loop_pos_ - (double)loop_start_frame_;
        if(rel < 0.) rel = 0.;
        const double beats = rel / (double)loop_bf_;
        *ph = (float)(beats - (double)(uint32_t)beats);
        return true;
    }
    // controls-84: where the playing loop is in its bar (4 beats), 0..1
    // from each bar line. False with no beat.
    inline bool GetLoopBarPhase(float* ph) const
    {
        if((loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::OVERDUBBING) || loop_bf_ == 0) return false;
        double rel = (double)loop_pos_ - (double)loop_start_frame_;
        if(rel < 0.) rel = 0.;
        const double bars = rel / (4. * (double)loop_bf_);
        *ph = (float)(bars - (double)(uint32_t)bars);
        return true;
    }
    inline uint32_t GetLoopBeatMs() const { return (uint32_t)(loop_bf_ * 1000.f / sr_); }
    // Playhead position inside the loop's trim window, 0..1.
    inline float GetLoopPosition() const
    {
        if(loop_end_frame_ <= loop_start_frame_) return 0.f;
        float p = (float)((loop_pos_ - (double)loop_start_frame_)
                / (double)(loop_end_frame_ - loop_start_frame_));
        return daisysp::fclamp(p, 0.f, 1.f);
    }

    // Yellow tap with an empty loop: ARM the recorder. The loop itself
    // starts at the FIRST key press (beat 1); dead space before it is
    // discarded. The metronome blink starts at that first note, not here.
    void StartLoopRecord()
    {
        if(LoopLocked()) return; // controls-26: the loop is going to or from a key
        ResetLoopForNew();
        click_frame_ = 0; // controls-112: the click starts at the yellow tap
        loop_state_ = KidLoopState::ARMED;
    }
    // controls-41 (Dec 8, Steve: "yes", to double tap = clear on every
    // button): two yellow taps throw the loop and its layers away. Its
    // key, if it has one, keeps its copy.
    void EraseLoop()
    {
        if(LoopLocked()) return;
        ResetLoopForNew();
        loop_state_ = KidLoopState::EMPTY; fold_w_ = 0;
    }
    void ResetLoopForNew()
    {
        loop_.Clear();
        // (A loop being written to a key is written from the mixdown
        // buffer, never a layer, so a new loop can't overwrite the file.)
        ResetLoopLevels(); // a new loop: the old one and its layers are gone
        loop_pos_ = 0.f;
        loop_start_frame_ = 0;
        loop_end_frame_ = 0;
        loop_start_beat_ = 0;
        loop_end_beat_ = 0;
        close_pending_ = false;
        close_len_ = 0;
        close_bf_ = 0;
        close_fold_ = false;
        close_beat_found_ = false;
        onset_count_ = 0;
        played_n_ = 0;
        four_uneven_ = false;
        played_bf_ = 0;
        rec_last_ = 0;
        key_last_ = 0;
        loop_blank_from_ = 0;
        loop_trim_pending_ = false;
        // controls-30: a fresh loop can start from a stopped (or
        // stopping) one, so drop any wind-down: the ISR must not flip the
        // armed looper to PAUSED when the old ramp reaches 0.
        loop_pause_pending_ = false;
        loop_speed_target_ = 1.f;
        loop_speed_eff_ = 1.f;
    }
    // Stopped, or winding down after a blue tap (controls-30): yellow
    // then starts a fresh loop rather than a layer.
    inline bool IsLoopStopping() const
    {
        return loop_state_ == KidLoopState::PAUSED
               || (loop_state_ == KidLoopState::PLAYING && loop_pause_pending_);
    }
    // Yellow tap while armed (no notes yet): no loop at all.
    void CancelLoopRecord()
    {
        if(loop_state_ != KidLoopState::ARMED) return;
        loop_state_ = KidLoopState::EMPTY; fold_w_ = 0;
        loop_.Clear();
        ResetLoopLevels();
        loop_pos_ = 0.f;
    }
    // controls-51: keys already let go stop ringing now (a 4 ms fade),
    // so a recording starts clean. Keys still down keep sounding.
    void CutRinging()
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
            if(voices_[i].active && voices_[i].env_target == 0.f)
                voices_[i].fast_release = true;
    }
    // First note while armed: the loop starts here (beat 1, metronome anchor).
    void BeginLoopRecord()
    {
        CutRinging(); // ISR: before the first note's own voice starts
        PtReset();
        loop_state_ = KidLoopState::RECORDING; fold_w_ = 0;
        record_start_ms_ = daisy::System::GetNow();
        click_frame_ = 0;
    }
    // controls-49 (Dec 13, Steve: "drop it", "Ignore it"): no tap closes
    // the first take any more; it always closes itself at the bar count.
    // controls-71 (Dec 15, Steve on a steady drum whose seam didn't line
    // up: "we want it just to do what he expects as much as possible. when
    // it works well, it feels like a robot starts playing the thing you
    // just played."): once the presses keep a steady beat (4 or more), the
    // bar count is counted in HIS beat (the one of its doublings or halves
    // nearest the knob's), so the loop ends where his next beat 1 would
    // be. Not steady (yet): the knob's beat, as before. Once steady, a
    // stray press later doesn't undo it. The knob tempo now
    // only sets the count-in and that fallback.
#ifndef __arm__ // controls-114: the host tests' fixed bar count only
    KID_SMALL void PollLoopAutoClose()
    {
        if(loop_state_ != KidLoopState::RECORDING || close_pending_) return;
        size_t bf = 0;
        size_t L = AutoCloseFrames(&bf);
        const size_t len = loop_.Length();
        if(L == 0) return;
        const int n = onset_count_;
        if(n != played_n_)
        {
            played_n_ = n;
            // A later stray press keeps the beat he already set up.
            float P = (n >= 4 && loop_bars_fixed_) ? FindLoopPulse(len) : 0.f; // controls-112: tests only
            // Steady means every press lands within 15% of a beat of the
            // grid, and the grid isn't much finer than his playing (at
            // most 2 grid beats per press), else any presses would fit.
            if(P > 0.f)
            {
                const float last = (float)onset_frames_[n - 1];
                if(last / P > 2.f * (float)(n - 1) + .5f) P = 0.f;
                for(int i = 1; i < n && P > 0.f; i++)
                {
                    const float o = (float)onset_frames_[i];
                    if(fabsf(o - roundf(o / P) * P) > .15f * P) P = 0.f;
                }
            }
            // controls-99 (Steve Dec 21: "i'm still finding it really hard
            // to hit 4 drum slaps and get a 4 beat measure", "i get 4
            // knocks, then it pauses for 4"; then "the "most loopers"
            // thing sounds like what we want"): his beat is the beat, as
            // he plays it, 40 to 240 BPM. It used to be pulled to within
            // half an octave of the knob's tempo, so quick slaps (over 140
            // BPM) counted as half beats: four of them filled half a bar.
            // Once he has a beat, a stray press that only a finer grid
            // explains (half beats) doesn't split it.
            if(P > 0.f && played_bf_ > 0 && P < .75f * (float)played_bf_) P = 0.f;
            if(P > 0.f)
            {
                while(P < sr_ * kHisBeatMin) P *= 2.f;
                while(P > sr_ * kHisBeatMax) P *= .5f;
                played_bf_ = (size_t)(P + .5f);
            }
        }
        if(loop_bars_fixed_) // the host tests' fixed bar count (no device caller)
        {
            if(played_bf_ > 0) { L = (L / bf) * played_bf_; bf = played_bf_; }
            if(len + (size_t)(sr_ * kAutoCloseLeadSec) < L) return;
            close_beat_found_ = played_bf_ > 0;
            CloseLoopAt(len, L, bf);
            auto_close_count_++;
            return;
        }
    }
#endif
    // ---- controls-114: the live first take -----------------------------------
    KID_SMALL void PtReset()
    {
        aud_st_ = 0;
        aud_commit_ = false;
        pt_w_ = 0;
        pt_full_ = pt_tap_ = pt_want_ = pt_sched_ = pt_ring_ = pt_held_ = false;
        pt_n_ = pt_hits_ = 0;
        pt_close_ = -1;
        pt_P_ = pt_b1_ = 0.f;
        pt_L_ = 0;
        rend_x_ = 0;
        pat_at_start_ = true; pat_help_ = .5f; pat_k2_ = 0.f; pat_swing_ = 0.f; pat_sync_ = 0.f; // controls-115: tidied
        pat_dens_ = 0; pat_d3_sub_ = 0;
        pat_L_ = 0;
        shp_ = 0;
        pat_dirty_ = pat_lvl_want_ = false;
    }
    // Steve Dec 30-31 ("i'd like to be able to play any kind of bar length
    // starting at any time and have the idea get played correctly. if the
    // processing is not what i wanted (too little or too much) then i'm at
    // knobs"; "it should just feel much more live and natural"; "Build
    // 114"): after each hit his beat, beat 1 and the bars are worked out
    // again from the whole take (a grid search, 50 to 240 BPM, 105 the
    // likeliest), and if he stops the loop comes in on the next beat 1. It
    // plays from a spare buffer while the take records on (the voices
    // only, so none of the loop goes into it). Playing on within a bar of
    // it coming in takes it out (5 ms) and the take goes on; a bar with no
    // hit keeps it. A hit on the bar line is beat 1 played again: the loop
    // comes in a beat or so after it, in time. A yellow tap ends the take
    // at once, any number of beats.
    static constexpr float kPtWin = .25f;      // beats: this near the bar line is beat 1 again
    static constexpr int kPatMaxSteps = 192;   // 16ths in the longest loop (12 s at 240 BPM)
    static constexpr long kPatRamp = 240;      // 5 ms crossfade, just before each hit
    struct PtFit { float s, ph, fb; };
    // How well the hits (s) sit on an 8th grid of beat P (s), at the best
    // of 24 phases: the score, the beats' phase, the share on the beats.
    KID_SMALL static PtFit PtGrid(const float* t, int n, float P)
    {
        const float g = .5f * P;
        const float inv = g / (2.f * fmaxf(.02f, .1f * P));
        PtFit best{-1.f, 0.f, 0.f};
        for(int k = 0; k < 24; k++)
        {
            const float ph = (float)k * g * (1.f / 24.f);
            float s = 0.f, w0 = 0.f, w1 = 0.f;
            for(int i = 0; i < n; i++)
            {
                const float r = (t[i] - ph) / g, rr = floorf(r + .5f);
                const float d = (r - rr) * inv;
                const float w = 1.f - d * d;
                if(w <= 0.f) continue;
                s += w;
                if(((int)rr) & 1) w1 += w;
                else w0 += w;
            }
            if(s > best.s)
            {
                best.s = s;
                best.ph = w0 >= w1 ? ph : ph + g;
                best.fb = fmaxf(w0, w1) / (s + 1e-9f);
            }
        }
        best.s /= (float)n;
        return best;
    }
    static float PtBeatAt(int i) { return .25f * powf(4.8f, (float)i * (1.f / 139.f)); }
    // His likeliest beats (s), best first, each tuned to the hits (least
    // squares on each one's 8th), with their phase. Returns how many.
    KID_SMALL static int PtBeats(const float* t, int n, float* Ps, float* phs, int max)
    {
        float sc[140];
        for(int i = 0; i < 140; i++)
        {
            const float P = PtBeatAt(i);
            const PtFit f = PtGrid(t, n, P);
            const float l = log2f(60.f / (P * 105.f)) * (1.f / .7f);
            sc[i] = f.s * (.6f + .4f * f.fb) * (.5f + .5f * expf(-.5f * l * l));
        }
        uint8_t used[140] = {};
        int m = 0;
        while(m < max)
        {
            int bi = -1;
            for(int i = 0; i < 140; i++)
                if(!used[i] && (i == 0 || sc[i] >= sc[i - 1]) && (i == 139 || sc[i] >= sc[i + 1])
                   && (bi < 0 || sc[i] > sc[bi]))
                    bi = i;
            if(bi < 0) break;
            used[bi] = 1;
            float P = PtBeatAt(bi), ph = PtGrid(t, n, P).ph;
            const float g = .5f * P;
            float sm = 0.f, st = 0.f, smm = 0.f, smt = 0.f;
            for(int i = 0; i < n; i++)
            {
                const float q = floorf((t[i] - ph) / g + .5f);
                sm += q; st += t[i]; smm += q * q; smt += q * t[i];
            }
            const float den = (float)n * smm - sm * sm;
            if(den > 0.f)
            {
                const float g2 = ((float)n * smt - sm * st) / den;
                if(g2 > .9f * g && g2 < 1.1f * g) { P = 2.f * g2; ph = (st - g2 * sm) / (float)n; }
            }
            bool dup = false;
            for(int j = 0; j < m; j++) dup |= fabsf(P / Ps[j] - 1.f) < .04f;
            if(dup) continue;
            Ps[m] = P;
            phs[m] = ph;
            m++;
        }
        return m;
    }
    // Whole bars of P from b1 holding everything to `last` (s), within the
    // take's room.
    float PtBars(float P, float b1, float last) const
    {
        int K = (int)ceilf((last + .25f * P - b1) / (4.f * P));
        if(K < 1) K = 1;
        const float cap = (float)loop_.capacity_frames / sr_ - .05f;
        while(K > 1 && b1 + 4.f * P * (float)K > cap) K--;
        float L = 4.f * P * (float)K;
        while(L > P && b1 + L > cap) L -= P;
        return L;
    }
    // The loop if the take ended now, from its first n hits (and a key
    // held to `held`, s).
    // controls-115 (Steve Dec 31: "i think we're a little off the mark now
    // with "start at beat 1". how does one even know that."; "Build 115"):
    // the loop starts at his first hit and keeps every hit. It is whole
    // bars of his beat holding everything he played, or, when a bar would
    // leave more air at the end than any gap he played, whole beats (a
    // little over the last hit, or a held note's end).
    KID_SMALL void PtPlan(int n, float held)
    {
        float* t = pt_t_;
        for(int i = 0; i < n; i++) t[i] = (float)onset_frames_[i] / sr_;
        float P = 60.f / tempo_bpm_;
        const float b1 = t[0], last = t[n - 1];
        // held < 0: the last key was held, and let go at -held (s)
        const bool rel = held < 0.f;
        const float end = rel ? fmaxf(-held, last) : (held > last ? held : last);
        float L;
        float gmax = 0.f;
        for(int i = 1; i < n; i++) gmax = fmaxf(gmax, t[i] - t[i - 1]);
        if(n == 2)
        {
            const float d = t[1] - t[0];
            P = d;
            while(P > 1.2f) P *= .5f;
            while(P < .25f) P *= 2.f;
            L = 2.f * d;
            if(held > t[1] + d || b1 + L > (float)loop_.capacity_frames / sr_ - .05f)
                L = PtBars(P, b1, end);
        }
        else
        {
            if(n >= 3)
            {
                float ph = 0.f;
                PtBeats(t, n, &P, &ph, 1);
            }
            // (a held note let go near a beat ends there: that beat)
            L = PtBars(P, b1, rel ? fmaxf(last, end - .5f * P) : end);
            if(n >= 3 && !pt_ring_ && L - (end - b1) > gmax + .5f * P)
            {
                // more air than any gap he played: whole beats
                float m = ceilf((last - b1) / P + .75f - 1e-4f);
                const float mh = rel ? floorf((end - b1) / P + .5f) : ceilf((end - b1) / P + .5f - 1e-4f);
                if(mh > m) m = mh;
                if(m < 1.f) m = 1.f;
                if(m * P < L) L = m * P;
            }
        }
        pt_P_ = P * sr_;
        pt_b1_ = b1 * sr_;
        pt_L_ = (uint32_t)(L * sr_ + .5f);
        pt_hits_ = n;
        pt_dg_ = (fmaxf(1.f, gmax / P) + kPtWin) * P * sr_;
#ifndef __arm__
        if(getenv("PTDBG")) printf("    plan %d: last %.3f P %.3f b1 %.3f L %.3f (held %.3f)\n", n, last, P, b1, L, held);
#endif
    }
    // The loop comes in at take frame E, at its frame p0.
    KID_SMALL void PtSchedule(float E, float p0)
    {
        uint8_t one = 1;
        if(!__atomic_compare_exchange_n(&aud_st_, &one, (uint8_t)0, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)
           && aud_st_ == 2)
            aud_st_ = 3; // it came in just now: out, then the new one
        const uint32_t L = pt_L_;
        aud_L_ = L;
        aud_at_ = E < 0.f ? 0u : (uint32_t)E;
        long p = (long)p0 % (long)L;
        if(p < 0) p += (long)L;
        aud_p0_ = (uint32_t)p;
        pat_L_ = L;
        PatSrc(lvl_mem_[0], (uint32_t)loop_.Length(), false);
        PatStruck(L, pt_b1_, pt_P_);
        pt_want_ = true;
        pt_sched_ = true;
    }
    // Main loop, while the first take records.
    KID_SMALL void PollLiveTake()
    {
        if(loop_state_ != KidLoopState::RECORDING) return;
        const size_t len = loop_.Length();
        const int n = onset_count_;
        const float W = kPtWin * pt_P_;
        bool plan = false;
        while(pt_n_ < n && !pt_tap_)
        {
            const int j = pt_n_++;
            const float t = (float)onset_frames_[j];
            if(pt_close_ >= 0 && aud_st_ != 2)
            {
                // he went on after what looked like beat 1 again, before
                // the loop came in: it was just a hit (nothing heard)
                PtPlan(j, 0.f);
                pt_close_ = -1;
            }
            // controls-115: his first key again, where the first hit comes
            // round (whole bars on, everything before inside them): the loop
            // closes there and comes in a little after it, without that hit
            // (if it came in just before his hit, it goes out at once).
            if(j >= 3 && pt_hits_ == j && pt_close_ < 0 && onset_key_[j] == onset_key_[0])
            {
                const float B = 4.f * pt_P_;
                const float K = floorf((t - pt_b1_) / B + .5f);
                const float bl = pt_b1_ + K * B;
                if(K >= 1.f && fabsf(t - bl) <= W && (float)onset_frames_[j - 1] + W <= bl
                   && bl <= (float)loop_.capacity_frames)
                {
                    pt_close_ = j;
                    pt_L_ = (uint32_t)(K * B + .5f);
                    PtSchedule(t + pt_dg_, t + pt_dg_ - bl);
                    continue;
                }
            }
            if(aud_st_ == 2) aud_st_ = 3; // he plays on: the loop out, the take goes on
            pt_close_ = -1;
            pt_ring_ = pt_held_ = false;
            plan = true;
        }
        // A key held on keeps the take open past the bar line (controls-99).
        const bool held = key_last_ >= len && pt_n_ > 0 && !pt_tap_ && pt_close_ < 0;
        if(held && aud_st_ != 2 && (float)len + .25f * pt_P_ >= pt_b1_ + (float)pt_L_) { plan = true; pt_held_ = true; }
        // controls-115: let go: the loop ends on the beat nearest where (if
        // that has passed, it comes in now, in time)
        if(!held && !plan && pt_held_ && aud_st_ != 2 && pt_close_ < 0 && !pt_tap_ && pt_n_ > 0)
        {
            pt_held_ = false;
            PtPlan(pt_n_, -(float)key_last_ / sr_);
            PtSchedule(pt_b1_ + (float)pt_L_, 0.f);
        }
        // (controls-115: a held last note past whole beats moves it on too)
        // controls-115: a tune ending on a long note: when whole beats
        // would bring the loop in while his last note still sounds near
        // full, it's whole bars (it rings through the rest, no dead air).
        if(!plan && !held && !pt_ring_ && pt_n_ >= 3 && pt_close_ < 0 && !pt_tap_ && aud_st_ != 2
           && (float)len + .25f * pt_P_ >= pt_b1_ + (float)pt_L_ && LastNoteRings(len))
        {
            pt_ring_ = true;
            PtPlan(pt_n_, 0.f);
            if(pt_ring_ && (float)pt_L_ > (float)len - pt_b1_) PtSchedule(pt_b1_ + (float)pt_L_, 0.f);
        }
        if(plan && pt_n_ > 0)
        {
            PtPlan(pt_n_, held ? (float)len / sr_ : 0.f);
            PtSchedule(pt_b1_ + (float)pt_L_, 0.f);
        }
        if(pt_want_ && aud_st_ == 0)
        {
            rend_x_ = 0;
            pt_want_ = false;
            aud_mem_ = lvl_mem_[1];
            aud_st_ = 1;
        }
        if(!pt_want_ && aud_st_ != 3 && pt_sched_)
            PatRender(aud_mem_, lvl_mem_[0], len, 16384, !pt_full_);
        // A bar with no hit after it came in: the loop is his.
        if(aud_st_ == 2 && !aud_commit_ && (pt_tap_ || pt_full_ || (float)pt_w_ >= (float)aud_at_ + 4.f * pt_P_))
            aud_commit_ = true;
        if(pt_full_ && !pt_tap_ && aud_st_ != 2) CloseTakeAt(0); // the take is full
    }
    // His last hit's sound now (the take's last 10 ms) still within about
    // 9 dB of how loud it started.
    KID_SMALL bool LastNoteRings(size_t len) const
    {
        const int16_t* m = loop_.mem;
        const size_t o = onset_frames_[pt_n_ - 1];
        if(m == nullptr || len < o + 2400) return false;
        int pk = 0, now = 0;
        for(size_t f = o; f < o + 4800 && f < len; f += 2) pk = std::max(pk, abs((int)m[f * 2]));
        for(size_t f = len - 480; f < len; f += 2) now = std::max(now, abs((int)m[f * 2]));
#ifndef __arm__
        if(getenv("PTDBG")) printf("    rings? at %.3f: peak %d now %d\n", len / sr_, pk, now);
#endif
        return pk > 400 && 3 * now > pk;
    }
    // controls-114: a yellow tap while the first take records ends it
    // there, any number of his beats (`ms_ago` = when it was pressed).
    KID_SMALL void CloseTakeNow(uint32_t ms_ago)
    {
        if(loop_state_ != KidLoopState::RECORDING || pt_tap_) return;
#ifndef __arm__
        if(loop_bars_fixed_) return;
#endif
        PollLiveTake(); // his hits so far (it may close a full take itself)
        CloseTakeAt(ms_ago);
    }
    KID_SMALL void CloseTakeAt(uint32_t ms_ago)
    {
        if(loop_state_ != KidLoopState::RECORDING || pt_tap_) return;
        pt_tap_ = true;
        if(aud_st_ == 2 || pt_close_ >= 0 || pt_n_ == 0)
        {
            aud_commit_ = true; // what's coming in (or in) stays
            return;
        }
        const float len = (float)pt_w_;
        const float back = (float)ms_ago * sr_ * .001f;
        const float tap = len > back ? len - back : 0.f;
        const float P = pt_P_;
        int N = (int)floorf((tap - pt_b1_) / P + .5f);
        if(N < 1) N = 1;
        while(N > 1 && pt_b1_ + P * (float)N > (float)loop_.capacity_frames) N--;
        pt_L_ = (uint32_t)(P * (float)N + .5f);
        const float bl = pt_b1_ + (float)pt_L_;
        const float E = bl > len ? bl : len;
        PtSchedule(E, E - bl);
        aud_commit_ = true;
    }
    // ISR, each frame of the first take: the loop, once it has come in.
    inline void AudFrame(float& l, float& r)
    {
        uint8_t st = aud_st_;
        if(st == 1)
        {
            const uint32_t w = pt_w_;
            if(w < aud_at_) return;
            const uint32_t p = (aud_p0_ + (w - aud_at_)) % aud_L_;
            if(p >= rend_x_) return; // not drawn yet: comes in a moment later, in time
            aud_pos_ = p;
            aud_g_ = p > 0 ? 0.f : 1.f; // (controls-115: in late, faded in)
            aud_st_ = st = 2;
        }
        float g = aud_g_;
        if(st == 3)
        {
            g -= 1.f / (float)kPatRamp;
            if(g <= 0.f)
            {
                aud_g_ = 0.f;
                aud_st_ = 0;
                return;
            }
        }
        else if(g < 1.f)
            g = fminf(1.f, g + 1.f / (float)kPatRamp);
        aud_g_ = g;
        const uint32_t p = aud_pos_;
        if(p < rend_x_)
        {
            const float k = g * loop_vol_ * (1.f / 32768.f);
            l = (float)aud_mem_[p * 2] * k;
            r = (float)aud_mem_[p * 2 + 1] * k;
        }
        aud_pos_ = p + 1 >= aud_L_ ? 0 : p + 1;
    }
    // ISR, top of the block: the loop he's kept becomes the loop.
    KID_SMALL void CommitTake()
    {
        aud_commit_ = false;
        int16_t* take = lvl_mem_[0];
        int16_t* m = aud_mem_;
        for(int j = 1; j < kKidLoopLevels; j++)
            if(lvl_mem_[j] == m) lvl_mem_[j] = take;
        lvl_mem_[0] = m;
        pat_avail_ = loop_.Length();
        loop_.length_frames = aud_L_;
        close_bf_ = (size_t)(pt_P_ + .5f);
        close_beat_found_ = true;
        StopLoopRecord();
        loop_pos_ = (double)aud_pos_;
        beat_orig_ = take; // as played, for knobs 1 to 3 until a layer
        shp_ = 1;
        aud_st_ = 0;
        pat_L_ = aud_L_;
        pat_lvl_want_ = true;
        auto_close_count_++;
    }
    // ---- controls-114: the patterns (knob 2) and density (knob 3) -------------
    // Steve Dec 30 ("maybe the left trim knob cycles though some patterns,
    // and the right changes the density"; "neutral is the guess at what you
    // meant. left gets you close to original take, right is something more
    // processed"): knob 2 left 2 as played, left 1 halfway, middle each hit
    // on its nearest 8th (a clash moves to a free 16th), right 1 even, right
    // 2 bounce; knob 3 keeps fewer hits by how strong their place in the bar
    // is, or plays the one before again in more. Each hit plays its own
    // piece of the take, to its next hit as played or the next one struck.
    // controls-115 (Steve Dec 31: "really that seems like it shoudl be
    // continuuos. left is no help, right is a lot of help"): knob 2 is one
    // sweep. Its three places (as played, tidied, even) are worked out,
    // and the strikes slide from one to the next, each click the same
    // share of how far they all move in all, so tidied sits where the
    // tidying ends. Strikes stay in his order.
    KID_SMALL void PatStruck(uint32_t L, float b1, float P, bool lay = false)
    {
        PatSweep(L, b1, P, lay);
        pat_swingable_ = 0;
        pat_syncable_ = 0;
        if(pat_help_ < 1.f) return; // the feel only goes on at even
        int S = (int)((float)L * 4.f / P + .5f);
        if(S < 2) S = 2;
        if(S > kPatMaxSteps) S = kPatMaxSteps;
        const float g = (float)L / (float)S;
        PatSync(g);    // controls-117 (Steve Dec 31: "syncopatd should come first? seems les noticeable")
        PatSwing(L, g); // then the swing, on top: it swings the early notes too
    }
    // controls-116 (Steve Dec 31, "oh swing is good"): knob 2 past even
    // swings. controls-117: after the syncopation, so a beat 3 brought in
    // early to the and of 2 swings with the rest. A note between the beats (an off 8th) comes in
    // later, up to a triplet's (2/3 of the beat), a little more each
    // click. Knob 3's added notes swing too. A note only moves if the
    // next one is later still, so his order holds. Counts the notes it
    // could swing (none: knob 2 skips the swing stretch). Returns how far
    // an off 8th is swung now, in frames.
    KID_SMALL float PatSwing(uint32_t L, float g)
    {
        const float sw = 2.f * g / 3.f, d = pat_swing_ * sw;
        int n = 0;
        for(int k = st_m_ - 1; k >= 1; k--)
        {
            const float t = (float)st_at_[k];
            const int st = (int)(t / g + .5f);
            if(st % 4 != 2 || fabsf(t - (float)st * g) > 4.f) continue;
            const float nx = k + 1 < st_m_ ? (float)st_at_[k + 1] : (float)L;
            if(nx <= t + sw + 1.f) continue;
            n++;
            st_at_[k] = (uint32_t)(t + d + .5f);
        }
        pat_swingable_ = (int16_t)n;
        return d;
    }
    // controls-116 (Steve Dec 31, "Only syncopation", then swing too):
    // controls-117 (Steve: "syncopatd should come first? seems les
    // noticeable"): first past even, beat 3 of a bar comes in early, on
    // the and of 2 (the swing that comes after swings it there too; a
    // 16th early when the beat is slower than 700 ms, so a slow tune
    // doesn't stumble), the last bar first, as the
    // end of a phrase is where it's felt most. Each glides in turn as
    // the knob goes, so the knob never jumps. Downbeats stay (the loop
    // keeps its one), and a note only moves into a free place after the
    // one before it, so his order holds. Counts the notes it could move
    // (none: knob 2 skips the syncopation stretch).
    KID_SMALL void PatSync(float g)
    {
        const bool e8 = 2.f * g <= .35f * 48000.f;
        const float sh = e8 ? 2.f * g : g;
        int c[kPatMaxSteps / 16 + 1];
        int K = 0;
        for(int k = st_m_ - 1; k >= 1 && K < kPatMaxSteps / 16 + 1; k--)
        {
            const float t = (float)st_at_[k];
            const int st = (int)(t / g + .5f);
            if(st % 16 != 8 || fabsf(t - (float)st * g) > 4.f) continue;
            if((float)st_at_[k - 1] >= t - sh - 1.f) continue;
            c[K++] = k;
        }
        pat_syncable_ = (int16_t)K;
        for(int i = 0; i < K; i++)
        {
            float f = pat_sync_ * (float)K - (float)i;
            if(f <= 0.f) break;
            if(f > 1.f) f = 1.f;
            st_at_[c[i]] = (uint32_t)((float)st_at_[c[i]] - f * sh + .5f);
        }
    }
    KID_SMALL void PatSweep(uint32_t L, float b1, float P, bool lay)
    {
        constexpr int N = kPatMaxSteps + kOnsetMax;
        uint32_t at[3][N];
        uint8_t hh[3][N];
        int m[3];
        for(int q = 0; q < 3; q++)
        {
            PatStruck1(L, b1, P, lay, q);
            m[q] = st_m_;
            for(int k = 0; k < st_m_; k++){ at[q][k] = st_at_[k]; hh[q][k] = st_hit_[k]; }
        }
        // how far one list is from the next, round the loop (the best of
        // three turns, so a hit just before the loop's start pairs with it)
        int rot[2] = {0, 0};
        float dist[2] = {0.f, 0.f};
        for(int q = 0; q < 2; q++)
        {
            const int n = m[q];
            if(n != m[q + 1] || n == 0) { dist[q] = n == m[q + 1] ? 0.f : -1.f; continue; }
            float best = -1.f;
            for(int r = -1; r <= 1; r++)
            {
                float sum = 0.f;
                for(int k = 0; k < n; k++)
                    sum += fabsf(PatCirc((float)at[q + 1][k] - (float)at[q][(k + r + n) % n], L));
                if(best < 0.f || sum < best) { best = sum; rot[q] = r; }
            }
            dist[q] = best;
        }
        const float d1 = dist[0] < 0.f ? 0.f : dist[0], d2 = dist[1] < 0.f ? 0.f : dist[1];
        const float D = d1 + d2;
        const float h0 = D > 0.f ? d1 / D : .5f;
        // controls-116 (Steve Dec 31, "better"): knob 2 has a fixed middle,
        // like knob 4's dry spot: tidied, on every take. Left of it back to
        // as played, right of it on to even, 20 clicks each; a side that
        // moves nothing (under 1 ms in all) is skipped.
        if(pat_at_start_) pat_k2_ = 0.f;
        pat_wl_ = d1 > 48.f;
        pat_wr_ = d2 > 48.f;
        pat_help_ = pat_k2_ < 0.f ? h0 * (1.f + pat_k2_) : (pat_wr_ ? h0 + (1.f - h0) * pat_k2_ : 1.f);
        const float x = pat_help_ * D;
        int q = 0;
        float t = 0.f;
        if(D <= 0.f) { q = 0; t = 1.f; } // nothing moves: as played is tidied
        else if(x <= d1) { q = 0; t = d1 > 0.f ? x / d1 : 1.f; }
        else { q = 1; t = d2 > 0.f ? (x - d1) / d2 : 1.f; }
        st_m_ = 0;
        const int n = m[q];
        if(dist[q] < 0.f || n == 0)
        {
            // (the two lists differ in size: no slide, the nearer one)
            const int w = t < .5f ? q : q + 1;
            for(int k = 0; k < m[w]; k++) PatPut(at[w][k], hh[w][k], L);
            return;
        }
        for(int k = 0; k < n; k++)
        {
            const int ka = (k + rot[q] + n) % n;
            const float a = (float)at[q][ka];
            float v = a + t * PatCirc((float)at[q + 1][k] - a, L);
            while(v < 0.f) v += (float)L;
            while(v >= (float)L) v -= (float)L;
            PatPut((uint32_t)v, t < .5f ? hh[q][ka] : hh[q + 1][k], L);
        }
    }
    static float PatCirc(float d, uint32_t L)
    {
        const float h = .5f * (float)L;
        while(d > h) d -= (float)L;
        while(d < -h) d += (float)L;
        return d;
    }
    KID_SMALL void PatStruck1(uint32_t L, float b1, float P, bool lay, int pos)
    {
        static const uint8_t kPatMetric[16] = {0, 8, 4, 12, 2, 6, 10, 14, 1, 3, 5, 7, 9, 11, 13, 15};
        int n = 0;
        uint32_t rel[kOnsetMax];
        const int nh = lay ? shp_n_ : pt_hits_;
        for(int i = 0; i < nh && n < kOnsetMax; i++)
        {
            if(lay)
            {
                // controls-115: a layer's hits, where they are in it
                hon_[n] = shp_on_[i];
                psnd_[n] = shp_snd_[i];
                rel[n++] = shp_on_[i] % L;
                continue;
            }
            float r = (float)onset_frames_[i] - b1;
            if(r > (float)L - .25f * P) continue; // the first key again, or past the loop
            if(r < 0.f) r += (float)L;
            hon_[n] = (uint32_t)onset_frames_[i];
            psnd_[n] = onset_snd_[i];
            rel[n] = r >= (float)L ? L - 1 : (uint32_t)r;
            n++;
        }
        hon_n_ = n;
        st_m_ = 0;
        if(n == 0) return;
        int S = (int)((float)L * 4.f / P + .5f);
        if(S < 2) S = 2;
        if(S > kPatMaxSteps) S = kPatMaxSteps;
        const float g16 = (float)L / (float)S;
        // Each hit's place: its nearest 8th, or (controls-115: it never
        // goes before the hit played before it) the next free 16th after
        // that one's. None left before the end: it stays as played (-1).
        int16_t step[kOnsetMax], base[kPatMaxSteps];
        int prev = -1;
        for(int i = 0; i < n; i++)
        {
            int st = 2 * (int)((float)rel[i] / (2.f * g16) + .5f);
            if(st <= prev) st = prev + 1;
            if(st >= S) st = -1;
            else prev = st;
            step[i] = (int16_t)st;
        }
        // Knob 2: 0 as played, 1 tidied (his hits on those places), 2 even.
        for(int st = 0; st < S; st++) base[st] = -1;
        for(int i = 0; i < n; i++)
            if(step[i] >= 0) base[step[i]] = (int16_t)i;
        if(pos == 0) PatRoles(n, step); // controls-122 (the same for all three)
        uint8_t want[kPatMaxSteps]; // the part a fill there plays (3: the hit before)
        memset(want, 3, sizeof want);
        // Knob 3: each bar keeps its hits on the strongest places (fewer),
        // or the hit before plays again on the next strongest empty ones
        // (more). As played, a repeat is off its place as that hit is.
        // controls-117 (Steve Dec 31: "it doesn't fill empty measures! it
        // just fills inside the bars that already have beats"): more fills
        // a bar he left empty too, from the nearest bar he played (the one
        // before on a tie): its rhythm and its notes first, strongest
        // places first, then the rest. A bar under a note still ringing
        // isn't empty (his note still a fifth as loud halfway in): it stays his held note.
        // controls-119 (Steve Dec 31: "knob3 should first try to fill
        // measure with steady beat, then add fill beats"): past the
        // missing bars, each bar's empty beats come next, then the places
        // between them. A beat he played a little early or late (within a
        // 16th and a quarter) is already there; one under a note still
        // ringing waits for the fills, so a held note isn't chopped.
        bool qok[kPatMaxSteps / 4];
        for(int qi = 0; qi < (S + 3) / 4; qi++)
        {
            const float x = (float)(qi * 4) * g16;
            bool cov = false;
            for(int i = 0; i < n && !cov; i++) cov = fabsf(PatCirc((float)rel[i] - x, L)) <= 1.25f * g16;
            qok[qi] = !cov && (pos >= 2 || !PatRinging(n, rel, x, g16, L));
        }
        constexpr int NB = kPatMaxSteps / 16 + 1;
        uint8_t keep[kPatMaxSteps] = {}, rank[kPatMaxSteps];
        uint8_t nbb[NB], rb[NB], ncp[NB], nq[NB];
        int8_t from[NB];
        const int nbars = (S + 15) / 16;
        int empty = 0, ring = 0;
        for(int bi = 0; bi < nbars; bi++)
        {
            const int s0 = bi * 16, sl = S - s0 < 16 ? S - s0 : 16;
            int16_t hits[16];
            int nb = 0;
            for(int st = s0; st < s0 + sl; st++)
                if(base[st] >= 0) hits[nb++] = base[st];
            nbb[bi] = (uint8_t)nb;
            rb[bi] = 0;
            ncp[bi] = 0;
            nq[bi] = 0;
            from[bi] = -1;
            if(nb == 0) continue;
            uint8_t* rk = rank + s0;
            int r = 0;
            if(pos < 2)
            {
                // his hits, then the empty beats (controls-119), then the rest
                for(int pass = 0; pass < 3; pass++)
                {
                    for(int j = 0; j < 16; j++)
                    {
                        const int pl = kPatMetric[j];
                        if(pl >= sl) continue;
                        const bool hit = base[s0 + pl] >= 0, beat = !hit && pl % 4 == 0 && qok[(s0 + pl) / 4];
                        if(pass == 0 ? hit : pass == 1 ? beat : !hit && !beat) rk[r++] = (uint8_t)pl;
                    }
                    if(pass == 1) nq[bi] = (uint8_t)(r - nb);
                }
            }
            else
            {
                // even: his hits, in order, on the bar's strongest places
                uint16_t on = 0;
                for(int j = 0; j < 16; j++)
                    if(kPatMetric[j] < sl)
                    {
                        if(r < nb) on |= (uint16_t)(1u << kPatMetric[j]);
                        rk[r++] = kPatMetric[j];
                    }
                int h = 0;
                for(int st = 0; st < sl; st++) base[s0 + st] = (on >> st & 1) ? hits[h++] : (int16_t)-1;
            }
            rb[bi] = (uint8_t)PatGrvCap(bi, pos, nb + (pos < 2 ? nq[bi] : pat_nq_[bi]), PatGrvOrder(rk, nb + (pos < 2 ? nq[bi] : pat_nq_[bi]), r, want + s0), r);
        }
        for(int bi = 0; bi < nbars; bi++)
        {
            if(nbb[bi] > 0) continue;
            empty++;
            const int s0 = bi * 16, sl = S - s0 < 16 ? S - s0 : 16;
            if(PatRinging(n, rel, (float)(s0 + sl / 2) * g16, (float)(sl < 8 ? sl / 2 : 4) * g16, L)) { ring++; continue; } // still sounding halfway into the bar
            int src = -1;
            for(int dd = 1; dd < nbars && src < 0; dd++)
            {
                const int a = (bi - dd + nbars) % nbars, c = (bi + dd) % nbars;
                if(nbb[a] > 0) src = a;
                else if(nbb[c] > 0) src = c;
            }
            if(src < 0) continue;
            from[bi] = (int8_t)src;
            const int ss = src * 16, ssl = S - ss < 16 ? S - ss : 16;
            uint8_t* rk = rank + s0;
            int r = 0;
            for(int pass = 0; pass < 3; pass++)
            {
                for(int j = 0; j < 16; j++)
                {
                    const int pl = kPatMetric[j];
                    if(pl >= sl) continue;
                    const bool hit = pl < ssl && base[ss + pl] >= 0;
                    const bool beat = !hit && pl % 4 == 0 && (pl < ssl ? qok[(ss + pl) / 4] : true); // as the bar it copies
                    if(pass == 0 ? hit : pass == 1 ? beat : !hit && !beat) rk[r++] = (uint8_t)pl;
                }
                if(pass == 0) ncp[bi] = (uint8_t)r; // his notes it copies
                if(pass == 1) nq[bi] = (uint8_t)(r - ncp[bi]);
            }
            rb[bi] = (uint8_t)PatGrvCap(bi, pos, ncp[bi] + nq[bi], PatGrvOrder(rk, ncp[bi] + nq[bi], r, want + s0), r);
        }
        pat_empty_ = (int8_t)empty;
        pat_ring_ = (int8_t)ring;
        // controls-119: even takes the empty beats' count from tidied (its
        // hits sit on the strongest places, the beats first), so all three
        // lists add the same notes a click and knob 2 still slides
        for(int bi = 0; bi < nbars; bi++)
        {
            if(pos < 2) pat_nq_[bi] = nq[bi];
            else nq[bi] = pat_nq_[bi];
        }
        // controls-117 (Steve Dec 31: "knob3 should be about filling in
        // missing measures first, then adding beats to populated measures
        // next"): past the middle, first the missing bars, all together,
        // each click one more of the notes of the bar it copies, strongest
        // first, until each is a full copy (s1 clicks); then each click one
        // more note in every bar, copies too, on its next strongest place,
        // so a copy gets the same extras as its bar. Left: fewer, as before.
        // controls-119: then the empty beats (sq clicks, every bar
        // together, one a click), then the rest.
        int dlo = 0, s1 = 0, sq = 0, s2 = 0;
        for(int bi = 0; bi < nbars; bi++)
        {
            if(nbb[bi] > 0 && 1 - nbb[bi] < dlo) dlo = 1 - nbb[bi];
            if(ncp[bi] > s1) s1 = ncp[bi];
            if(rb[bi] > 0 && nq[bi] > sq) sq = nq[bi];
            const int b0 = nbb[bi] > 0 ? nbb[bi] : ncp[bi];
            if(rb[bi] > 0 && rb[bi] - b0 - nq[bi] > s2) s2 = rb[bi] - b0 - nq[bi];
        }
        const int d = pat_dens_;
        for(int bi = 0; bi < nbars; bi++)
        {
            const int nb = nbb[bi], r = rb[bi];
            if(r == 0) continue;
            int k;
            if(d <= 0) k = nb == 0 ? 0 : (nb + d < 1 ? 1 : nb + d);
            else
            {
                const int b0 = nb > 0 ? nb : ncp[bi], e = d - s1;
                if(nb == 0 && d < ncp[bi]) k = d;
                else if(e <= 0) k = b0;
                else k = b0 + (e <= sq ? (e < nq[bi] ? e : nq[bi]) : nq[bi] + e - sq);
            }
            if(k > r) k = r;
            for(int j = 0; j < k; j++) keep[bi * 16 + rank[bi * 16 + j]] = 1;
        }
        pat_dlo_ = (int8_t)(dlo < -15 ? -15 : dlo);
        pat_dhi_ = (int8_t)(s1 + sq + s2);
        pat_s1_ = (int8_t)s1;
        int last = -1;
        for(int st = S - 1; st >= 0 && last < 0; st--) last = base[st];
        for(int i = 0; i < n; i++)
            if(step[i] < 0) PatPut(rel[i], (uint8_t)i, L); // no place: as played, always
        if(last < 0) return;
        for(int st = 0; st < S; st++)
        {
            if(base[st] >= 0) last = base[st];
            const int fb = from[st / 16];
            if(fb >= 0)
            {
                // a copy plays as the bar it copies: the note before that bar, then its notes
                const int ss = fb * 16 + st % 16;
                if(st % 16 == 0)
                    for(int q = 1; q <= S; q++)
                    {
                        const int v = base[(ss - q + S) % S];
                        if(v >= 0) { last = v; break; }
                    }
                if(ss < S && base[ss] >= 0) last = base[ss];
            }
            if(!keep[st]) continue;
            int h = last;
            if(want[st] < 3 && base[st] < 0)
            {
                // controls-122: the groove's part there, his nearest hit of it before
                const int from0 = fb >= 0 && fb * 16 + st % 16 < S ? fb * 16 + st % 16 : st;
                for(int q = 0; q < S; q++)
                {
                    const int v = base[(from0 - q + S) % S];
                    if(v >= 0 && pat_role_[v] == want[st]) { h = v; break; }
                }
            }
            float at = (float)st * g16;
            if(pos == 0) at += (float)rel[h] - (float)step[h] * g16; // his own place, or the nudge of the hit it repeats
            long a = (long)at;
            while(a < 0) a += (long)L;
            while(a >= (long)L) a -= (long)L;
            PatPut((uint32_t)a, (uint8_t)h, L);
        }
    }
    // controls-122 (Steve Jan 1: "maybe bring in some common musical
    // patterns?", then "grooves are better. we only want these when filling
    // in beats - when you turn knob 3 right"): past the empty beats, knob 3's
    // fills go where a common groove has its notes, each on his own sound
    // for that part (PatRoles). Fewer than three pads, or chromatic: as before. Written
    // for CHOMPI from common styles (none taken from another instrument):
    // rock, four on the floor, boom bap, funk, half time, dembow, tresillo,
    // march, break. Each step 2 bits: 3 core, 2 usual, 1 extra, 0 none.
    static int GrvW(int g, int r, int p)
    {
        static const uint32_t kPatGrv[9][3] = {
            {0x00131003u, 0x43000300u, 0x22222222u},
            {0x03030303u, 0x03000300u, 0x74747474u},
            {0x40204003u, 0x03000300u, 0x66666666u},
            {0x04202003u, 0x43044300u, 0xAAAAAAAAu},
            {0x10200003u, 0x00030000u, 0x22222222u},
            {0x03030303u, 0x30C030C0u, 0x20202020u},
            {0x20032003u, 0x01800180u, 0x22222222u},
            {0x00030003u, 0x03000300u, 0x12121212u},
            {0x00700023u, 0x43044300u, 0x22222222u},
        };
        return (int)(kPatGrv[g][r] >> (2 * p) & 3u);
    }
#ifdef DBG122
    int dbg_why_ = 0; float dbg_fit_ = 0.f;
#define WHY122(x) dbg_why_ = (x)
#else
#define WHY122(x)
#endif
    // Which part each of this level's hits plays (pat_role_) and the groove
    // (pat_grv_), or none (-1): fewer than three pads, a tune (every pad
    // with a note) or CHOMPI's sound. Otherwise always the nearest groove.
    // controls-123 (Steve Jan 1, on his own pads: "it just hammers our
    // faster beats, but doesn't arrange them"): the parts come from how he
    // played his three most used pads, not how they sound (his pads were
    // two clicks and a bright one, and a loop's sound under a ringing tail
    // read differently every take): the pads on the parts that fit one
    // groove best. (Other levels' sounds don't help: a level can only play
    // its own, and a beat built a sound a layer has no sound of its own to
    // fill with past the beats, as the tests show.)
    KID_SMALL void PatRoles(int n, const int16_t* step)
    {
        WHY122(0);
        pat_grv_ = -1;
        memset(pat_role_, 3, sizeof pat_role_);
        constexpr int G = 12;
        uint8_t gc[G], gk[G], myg[kOnsetMax];
        int ng = 0;
        for(int i = 0; i < n; i++)
        {
            if(psnd_[i] & 0x80) { WHY122(1); return; } // CHOMPI's sound: one sound
            int g = 0;
            while(g < ng && gk[g] != psnd_[i]) g++;
            if(g == ng)
            {
                if(ng == G) { WHY122(2); return; }
                gk[g] = psnd_[i]; gc[g] = 0; ng++;
            }
            myg[i] = (uint8_t)g;
            gc[g]++;
        }
        // a tune: every pad has a note (a beat has at least one without)
        bool drum = false;
        for(int g = 0; g < ng && !drum; g++)
        {
            const int sl = gk[g] - 48;
            drum = sl < 0 || sl >= (int)kKidNumSlots || !slot_meta_[sl].has_pitch || slot_meta_[sl].chord;
        }
        if(!drum) { WHY122(3); return; }
        if(ng < 3) { WHY122(4); return; }
        // his three most used pads (the first played on a tie)
        uint8_t top[3];
        for(int t = 0; t < 3; t++)
        {
            int b = -1;
            for(int g = 0; g < ng; g++)
                if((t < 1 || g != top[0]) && (t < 2 || g != top[1]) && (b < 0 || gc[g] > gc[b])) b = g;
            top[t] = (uint8_t)b;
        }
        // each groove, each way round of the three parts: the closest
        static const uint8_t kPerm[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
        int best = -1, bp = 0; float bs = 0.f;
        for(int g = 0; g < 9; g++)
            for(int pp = 0; pp < 6; pp++)
            {
                int sc = 0, c = 0;
                uint16_t has[3] = {0, 0, 0};
                for(int i = 0; i < n; i++)
                {
                    if(step[i] < 0) continue;
                    int r = 3;
                    for(int t = 0; t < 3; t++) if(myg[i] == top[t]) r = kPerm[pp][t];
                    if(r > 2) continue;
                    const int w = GrvW(g, r, step[i] % 16);
                    has[r] |= (uint16_t)(1u << (step[i] % 16));
                    sc += w ? w : -2;
                    c++;
                }
                // a core note of the groove he has none of that part on counts against it
                for(int r = 0; r < 3; r++)
                    for(int q = 0; q < 16; q++)
                        if(GrvW(g, r, q) == 3 && !(has[r] >> q & 1)) c++;
                const float f = c > 0 ? (float)sc / (float)(3 * c) : 0.f;
                if(best < 0 || f > bs) { best = g; bp = pp; bs = f; }
            }
#ifdef DBG122
        dbg_fit_ = bs;
#endif
        pat_grv_ = (int8_t)best;
        for(int i = 0; i < n; i++)
            for(int t = 0; t < 3; t++) if(myg[i] == top[t]) pat_role_[i] = kPerm[bp][t];
    }
    // The fills after rank place a in this bar, strongest in the groove for
    // this level's own parts first, then as before; each place's part.
    // controls-123: the count of those the groove has a note on (the fills
    // stop there: knob 3 far right is the whole groove, its extras last,
    // not every 16th).
    KID_SMALL int PatGrvOrder(uint8_t* rk, int a, int r, uint8_t* want)
    {
        if(pat_grv_ < 0) return 16;
        bool own[3] = {false, false, false};
        for(int i = 0; i < hon_n_; i++)
            if(pat_role_[i] < 3) own[pat_role_[i]] = true;
        uint8_t w[16];
        int c = 0;
        for(int j = a; j < r; j++)
        {
            const int p = rk[j];
            int bw = 0, br = own[2] ? 2 : 3;
            for(int q = 0; q < 3; q++)
                if(own[q] && GrvW(pat_grv_, q, p) > bw) { bw = GrvW(pat_grv_, q, p); br = q; }
            w[p] = (uint8_t)bw;
            want[p] = (uint8_t)br;
            if(bw) c++;
        }
        for(int j = a + 1; j < r; j++) // steady: places of the same weight keep their order
        {
            const uint8_t v = rk[j];
            int k = j;
            while(k > a && w[rk[k - 1]] < w[v]) { rk[k] = rk[k - 1]; k--; }
            rk[k] = v;
        }
        return c;
    }
    // controls-123: a bar's places, up to the last the groove has a note on
    // (as tidied counts them, so knob 2's three lists add the same notes)
    KID_SMALL int PatGrvCap(int bi, int pos, int a, int c, int r)
    {
        if(pat_grv_ < 0) return r;
        if(pos < 2) pat_gn_[bi] = (uint8_t)c;
        return a + pat_gn_[bi] < r ? a + pat_gn_[bi] : r;
    }
    // controls-117: is the note before loop place x0 still sounding over
    // [x0, x0 + span)? Its loudest there at least a fifth (-14 dB) of its
    // first 50 ms. (No take to look at: no.)
    KID_SMALL bool PatRinging(int n, const uint32_t* rel, float x0, float span, uint32_t L)
    {
        if(pat_rsrc_ == nullptr || n == 0) return false;
        int i = -1;
        for(int j = 0; j < n; j++)
            if((float)rel[j] < x0 && (i < 0 || rel[j] > rel[i])) i = j;
        if(i < 0)
            for(int j = 0; j < n; j++)
                if(i < 0 || rel[j] > rel[i]) i = j; // round from the end
        float off = x0 - (float)rel[i];
        if(off < 0.f) off += (float)L;
        const uint32_t on = hon_[i], a = on + (uint32_t)off, w = (uint32_t)span;
        if(!pat_rwrap_ && (size_t)a + w >= pat_rn_) return false;
        int po = 0, pb = 0;
        for(uint32_t f = on; f < on + 2400; f += 4)
        {
            const uint32_t q = pat_rwrap_ ? f % L : f;
            if(!pat_rwrap_ && q >= pat_rn_) break;
            const int v = abs((int)pat_rsrc_[q * 2]);
            if(v > po) po = v;
        }
        for(uint32_t f = a; f < a + w; f += 16)
        {
            const int v = abs((int)pat_rsrc_[(pat_rwrap_ ? f % L : f) * 2]);
            if(v > pb) pb = v;
        }
        return po > 300 && pb * 5 >= po;
    }
    KID_SMALL void PatSrc(const int16_t* s, uint32_t n, bool wrap) { pat_rsrc_ = s; pat_rn_ = n; pat_rwrap_ = wrap; }
    // One strike into the sorted list.
    KID_SMALL void PatPut(uint32_t t, uint8_t h, uint32_t L)
    {
        if(st_m_ >= kPatMaxSteps + kOnsetMax) return;
        if(t >= L) t = L - 1;
        int k = st_m_++;
        while(k > 0 && st_at_[k - 1] > t)
        {
            st_at_[k] = st_at_[k - 1];
            st_hit_[k] = st_hit_[k - 1];
            k--;
        }
        st_at_[k] = t;
        st_hit_[k] = h;
    }
    // Writes the loop into dst, from rend_x_ on, as far as the take has
    // reached (avail, take frames) and `budget` frames.
    KID_SMALL void PatRender(int16_t* dst, const int16_t* src, size_t avail, uint32_t budget, bool live, long wrap = 0)
    {
        const long L = (long)pat_L_, R = kPatRamp;
        const int m = st_m_;
        uint32_t x = rend_x_;
        while(x < (uint32_t)L && budget > 0)
        {
            const long x0 = (long)x, x1 = x0 + 1024 < L ? x0 + 1024 : L;
            for(int pass = 0; pass < 2; pass++)
            {
                if(pass) memset(dst + x0 * 2, 0, (size_t)(x1 - x0) * 4);
                for(int j = 0; j < m; j++)
                {
                    const long a = (long)st_at_[j];
                    const int h = st_hit_[j];
                    const long on = (long)hon_[h];
                    // controls-123 (Steve Jan 1: "it doesn't seem to recognize
                    // the tss and kind of cuts it short a lot"): a hit rings on
                    // under the next one, as it did when he played it, until
                    // the same key strikes again (as a key pressed again cuts
                    // its own note) or the take's next hit comes in.
                    long gap = L;
                    for(int k = 1; k < m; k++)
                    {
                        const int q = (j + k) % m;
                        if(psnd_[st_hit_[q]] != psnd_[h]) continue;
                        gap = (long)st_at_[q] + (j + k >= m ? L : 0) - a;
                        break;
                    }
                    if(gap <= 0) gap = L;
                    const long nat = h + 1 < hon_n_ ? (long)hon_[h + 1] - on : (long)hon_[0] + L - on;
                    const long pl = nat < gap ? nat : gap;
                    for(long sh = -L; sh <= L; sh += L)
                    {
                        const long lo = a - R + sh > x0 ? a - R + sh : x0;
                        const long hi = a + pl + sh < x1 ? a + pl + sh : x1;
                        if(lo >= hi) continue;
                        if(!pass)
                        {
                            if(live && on + (hi - 1 - sh - a) >= (long)avail) return; // not played yet
                            continue;
                        }
                        for(long xx = lo; xx < hi; xx++)
                        {
                            const long u = xx - sh - a;
                            long sf = on + u;
                            if(wrap > 0) sf = ((sf % wrap) + wrap) % wrap; // controls-115: a layer, round it
                            else if(sf < 0 || sf >= (long)avail) continue;
                            long gw = R;
                            if(u < 0) gw = u + R;
                            if(pl - u < gw) gw = pl - u;
                            for(int c = 0; c < 2; c++)
                            {
                                const long v = (long)dst[xx * 2 + c] + (long)src[sf * 2 + c] * gw / R;
                                dst[xx * 2 + c] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
                            }
                        }
                    }
                }
            }
            budget = budget > (uint32_t)(x1 - x0) ? budget - (uint32_t)(x1 - x0) : 0;
            x = (uint32_t)x1;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            rend_x_ = x;
        }
    }
    // A kept first loop (no layer yet, its take as played still here): the
    // knobs can still change how it plays.
    // controls-115 (Steve Dec 31: "the knobs should only about the loop
    // after recording one right?"; "Build 115"): or the newest layer, its
    // take as played kept in the free buffer above it (the mixdown's
    // buffer is the spare to draw into when no other is free). Nine levels
    // at most, so there always is one.
    KID_SMALL bool PatLive() const
    {
        if(pat_L_ == 0 || mix_done_ || LoopLocked()) return false;
        if(loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::PAUSED) return false;
        if(shp_ == 1 && beat_orig_ != nullptr) return lvl_count_ == 1 && lay_overdub_ == nullptr;
        return shp_ != 0 && LvlOf(shp_mem_) >= 0 && sorig_[BufIdx(shp_mem_)] != nullptr;
    }
    inline int ShapeKind() const { return PatLive() ? shp_ : 0; }
    // controls-120: the level knobs 2 and 3 are on (-1 none)
    KID_SMALL int ShapeLevel() const { return shp_ == 1 && beat_orig_ != nullptr ? 0 : LvlOf(shp_mem_); }
    KID_SMALL int LvlOf(const int16_t* m) const
    {
        for(int i = 0; i < lvl_count_; i++)
            if(lvl_mem_[i] == m) return i;
        return -1;
    }
    struct ShpSv // a level's turns and hits, while the knobs are on another
    {
        uint32_t on[96]; // (kOnsetMax, declared further down)
        uint8_t snd[96]; // controls-122: their sounds
        uint32_t L;
        float P, k2, swing, sync, help;
        int n;
        int8_t dens, sub;
        uint8_t kind;
        bool at_start, dirty;
    };
    ShpSv shp_sv_[kKidLoopBuffers]; // (AXI SRAM: 4.7 KB of its ~14 KB free)
    ShpSv* ShpSlots() { return shp_sv_; }
    KID_SMALL void ShpStash()
    {
        if(shp_ == 0 || LvlOf(shp_mem_) < 0) return;
        ShpStashTo(BufIdx(shp_mem_));
    }
    KID_SMALL void ShpStashTo(int b)
    {
        static_assert(sizeof(ShpSv::on) == sizeof(shp_on_), "hits");
        ShpSv& v = ShpSlots()[b];
        v.kind = shp_; v.L = pat_L_; v.P = shp_P_; v.n = shp_n_;
        memcpy(v.on, shp_on_, sizeof(v.on));
        memcpy(v.snd, shp_snd_, sizeof(v.snd));
        v.k2 = pat_k2_; v.swing = pat_swing_; v.sync = pat_sync_; v.help = pat_help_;
        v.dens = pat_dens_; v.sub = pat_d3_sub_; v.at_start = pat_at_start_; v.dirty = pat_dirty_;
    }
    // The take the knobs' level plays from, and its hits placed for them.
    KID_SMALL const int16_t* ShpPrep(const int16_t* cur)
    {
        const bool lay = shp_ == 2;
        const int16_t* src = shp_ == 1 && beat_orig_ != nullptr ? beat_orig_ : sorig_[BufIdx(cur)];
        PatSrc(src + (lay ? loop_start_frame_ * 2 : 0), lay ? pat_L_ : pat_avail_, lay);
        if(lay) PatStruck(pat_L_, 0.f, shp_P_, true);
        else PatStruck(pat_L_, pt_b1_, pt_P_);
        return src;
    }
    // Knobs 2 and 3 on level lv (-1: the newest). Not while the last
    // turn is still being drawn (the page asks again). A level with no
    // take as played kept can't be shaped (ShapeKind 0). True if moved.
    KID_SMALL bool ShapePick(int lv)
    {
        // (one level: only one left with its take kept; not the first loop alone)
        if(lvl_count_ == 0 || (lvl_count_ == 1 && sorig_[BufIdx(lvl_mem_[0])] == nullptr)) return false;
        if(pat_apply_ || shp_fade_mem_ != nullptr || (pat_dirty_ && PatLive())) return false;
        if(lv < 0 || lv >= lvl_count_) lv = lvl_count_ - 1;
        int16_t* m = lvl_mem_[lv];
        if(m == shp_mem_) return false;
        ShpStash();
        shp_mem_ = m;
        const int b = BufIdx(m);
        const ShpSv& v = ShpSlots()[b];
        shp_ = sorig_[b] != nullptr ? v.kind : 0;
        if(shp_ == 0) return true;
        pat_L_ = v.L; shp_P_ = v.P; shp_n_ = v.n;
        memcpy(shp_on_, v.on, sizeof(v.on));
        memcpy(shp_snd_, v.snd, sizeof(v.snd));
        pat_k2_ = v.k2; pat_swing_ = v.swing; pat_sync_ = v.sync; pat_help_ = v.help;
        pat_dens_ = v.dens; pat_d3_sub_ = v.sub; pat_at_start_ = v.at_start; pat_dirty_ = v.dirty;
        ShpPrep(m); // (knob 3's ends, what knob 2 can move)
        return true;
    }
    // A free level buffer holding no level's take (nor a), its place, or -1.
    KID_SMALL int SpareLvl(const int16_t* a) const
    {
        for(int j = lvl_count_; j < kKidLoopLevels; j++)
        {
            const int16_t* p = lvl_mem_[j];
            bool kept = p == a || p == drop_mem_;
            for(int b = 0; b < kKidLoopBuffers && !kept; b++) kept = sorig_[b] == p;
            if(!kept) return j;
        }
        return -1;
    }
    // One for a new layer, or its take: the oldest level with its take
    // kept lets it go, if need be (it plays on as it sounds).
    KID_SMALL int16_t* TakeSpare()
    {
        for(;;)
        {
            const int j = SpareLvl(nullptr);
            if(j >= 0) return lvl_mem_[j];
            int i = 0;
            while(i < lvl_count_ && sorig_[BufIdx(lvl_mem_[i])] == nullptr) i++;
            if(i >= lvl_count_) return nullptr;
            sorig_[BufIdx(lvl_mem_[i])] = nullptr;
        }
    }
    KID_SMALL void ShpClear()
    {
        for(int b = 0; b < kKidLoopBuffers; b++) sorig_[b] = nullptr;
        shp_mem_ = nullptr;
        shp_ = 0;
    }
    inline float GetDensityLevel() const
    {
        return pat_dhi_ > pat_dlo_ ? ((float)(pat_dens_ - pat_dlo_) + (float)pat_d3_sub_ / (float)kDensClicks) / (float)(pat_dhi_ - pat_dlo_) : 0.f;
    }
    inline float GetHelp() const { return pat_help_; } // knob 2: 0 as played .. 1 even
    inline float GetKnob2() const { return pat_k2_; }  // knob 2: -1 as played, 0 tidied (the middle), 1 even
    inline float GetSwing() const { return pat_swing_; } // knob 2 past the syncopation: 0 straight .. 1 triplet swing
    inline float GetSync() const { return pat_sync_; } // knob 2 past even: 0 none .. 1 every beat 3 early
    inline bool HelpAtStart() const { return pat_at_start_; }
    inline int GetDensity() const { return pat_dens_; }
    inline int GetDensitySub() const { return pat_d3_sub_; }
    // Knob 2 (by amt, of the whole sweep) / knob 3 (a click, dir).
    // False only if the loop can't be shaped; at the ends they stop
    // (controls-115, Steve Dec 31: "you're just turning it into its rail").
    KID_SMALL bool StepPattern(int knob, int dir, float amt = 0.f)
    {
        if(!PatLive()) return false;
        if(knob == 2)
        {
            // One sweep: as played, tidied in the middle, even, then
            // syncopated, then swing on top (controls-117; each stretch skipped
            // when it has no note to move). Left takes them off in the
            // same order backwards; below even there's no feel. A turn
            // that reaches the middle or even stops there, so a click
            // never runs on into a stretch not yet worked out.
            float a = amt, k = pat_k2_, w = pat_swing_, y = pat_sync_;
            const float Wl = pat_wl_ ? kSideSpan : 0.f, Wr = pat_wr_ ? kSideSpan : 0.f;
            const float Ws = pat_swingable_ > 0 ? kSwingSpan : 0.f, Wy = pat_syncable_ > 0 ? kSyncSpan : 0.f;
            if(a > 0.f)
            {
                if(k < 0.f) { k = Wl > 0.f ? fminf(0.f, k + a / Wl) : 0.f; a = 0.f; }
                else if(k < 1.f && Wr > 0.f) { k = fminf(1.f, k + a / Wr); a = 0.f; } // (tidied is even: the middle is even)
                if(Wy > 0.f && a > 0.f) { const float t = fminf(a, (1.f - y) * Wy); y += t / Wy; a -= t; }
                if(Ws > 0.f && a > 0.f && (y >= 1.f || Wy == 0.f)) { const float t = fminf(a, (1.f - w) * Ws); w += t / Ws; }
            }
            else
            {
                a = -a;
                if(Ws == 0.f) w = 0.f; // (knob 3 took away the notes it swung)
                if(Ws > 0.f) { const float t = fminf(a, w * Ws); w -= t / Ws; a -= t; }
                if(Wy > 0.f && a > 0.f) { const float t = fminf(a, y * Wy); y -= t / Wy; a -= t; }
                if(a > 0.f)
                {
                    if(k > 0.f) k = Wr > 0.f ? fmaxf(0.f, k - a / Wr) : 0.f;
                    else if(Wl > 0.f) k = fmaxf(-1.f, k - a / Wl);
                    if(k < (Wr > 0.f ? 1.f : 0.f)) { w = 0.f; y = 0.f; }
                }
            }
            // (a float's crumbs: the ends are the ends)
            if(fabsf(k) < 1e-4f) k = 0.f;
            if(k > 1.f - 1e-4f) k = 1.f;
            if(k < -1.f + 1e-4f) k = -1.f;
            if(w < 1e-4f) w = 0.f;
            if(w > 1.f - 1e-4f) w = 1.f;
            if(y < 1e-4f) y = 0.f;
            if(y > 1.f - 1e-4f) y = 1.f;
            if(k == pat_k2_ && w == pat_swing_ && y == pat_sync_) return true;
            pat_k2_ = k;
            pat_swing_ = w;
            pat_sync_ = y;
            pat_at_start_ = false;
        }
        else
        {
            // controls-119: kDensClicks clicks a note; the light moves on
            // each (GetDensityLevel), so a click that adds none yet isn't dead
            const int nx = pat_d3_sub_ + dir;
            if((nx > 0 && pat_dens_ >= pat_dhi_) || (nx < 0 && pat_dens_ <= pat_dlo_)) return true;
            if(nx > -kDensClicks && nx < kDensClicks){ pat_d3_sub_ = (int8_t)nx; return true; }
            pat_d3_sub_ = 0;
            pat_dens_ = (int8_t)(pat_dens_ + dir);
        }
        pat_dirty_ = true;
        loop_changed_ = true;
        return true;
    }
    // A tap: knob 2 back to tidied, knob 3 to his hits. False if it was
    // there already (nothing to reset).
    KID_SMALL bool ResetPattern(int knob)
    {
        if(!PatLive()) return false;
        if(knob == 2)
        {
            if(pat_at_start_) return false;
            pat_at_start_ = true;
            pat_k2_ = 0.f;
            pat_swing_ = 0.f;
            pat_sync_ = 0.f;
        }
        else
        {
            if(pat_dens_ == 0 && pat_d3_sub_ == 0) return false;
            pat_dens_ = 0;
            pat_d3_sub_ = 0;
        }
        pat_dirty_ = true;
        loop_changed_ = true;
        return true;
    }
    // Knob 1 on a kept first loop: its other likely lengths, shortest to
    // the left (his top beats, 1 to 4 bars of each, long enough to hold
    // what he played). Returns how many; *cur = where it is now.
    KID_SMALL int PtLengths(float* cl, float* cb, float* cp, int* cur)
    {
        const int n = pt_hits_;
        float Ps[4], phs[4];
        const int np = n >= 3 ? PtBeats(pt_t_, n, Ps, phs, 4) : 0;
        int m = 0;
        const float cap = (float)loop_.capacity_frames / sr_ - .02f; // past the take: rests
        const float b1 = pt_t_[0], span = pt_t_[n - 1] - b1;
        for(int i = 0; i < np; i++)
        {
            // controls-115: from his first hit, whole bars holding it all,
            // or a whole number of beats a little over his last hit
            float Ls[6];
            int nl = 0;
            for(int k = 1; k <= 4; k++) Ls[nl++] = 4.f * Ps[i] * (float)k;
            const float m0 = ceilf(span / Ps[i] + .25f);
            Ls[nl++] = m0 * Ps[i];
            Ls[nl++] = (m0 + 1.f) * Ps[i];
            for(int q = 0; q < nl; q++)
            {
                const float L = Ls[q];
                if(span + .25f * Ps[i] > L || b1 + L > cap) continue;
                bool dup = false;
                for(int j = 0; j < m; j++) dup |= fabsf(L / cl[j] - 1.f) < .03f;
                if(dup || m >= 16) continue;
                cl[m] = L; cb[m] = b1; cp[m] = Ps[i];
                m++;
            }
        }
        const float now = (float)pat_L_ / sr_;
        *cur = -1;
        for(int j = 0; j < m; j++)
            if(fabsf(cl[j] / now - 1.f) < .03f) *cur = j;
        if(*cur < 0)
        {
            cl[m] = now; cb[m] = pt_b1_ / sr_; cp[m] = pt_P_ / sr_;
            *cur = m++;
        }
        int below = 0;
        for(int j = 0; j < m; j++) below += cl[j] < cl[*cur] * .99f;
        pat_len_lvl_ = m > 1 ? (float)below / (float)(m - 1) : 0.f;
        return m;
    }
    inline bool CanStepLoopLength() const { return shp_ == 1 && beat_orig_ != nullptr && PatLive() && pt_hits_ >= 3 && pat_L_ > 0; }
    inline float GetLoopLengthLevel() const { return pat_len_lvl_; }
    // Main loop: the loop again with the knobs' settings, into a free
    // buffer, swapped in by the ISR at the top of a block (two blocks
    // after the last swap, so the ISR has let go of what it swapped out).
    KID_SMALL void PollPattern()
    {
        if(pat_lvl_want_ && PatLive() && shp_ == 1)
        {
            pat_lvl_want_ = false;
            float cl[17], cb[17], cp[17];
            int cur = 0;
            PtLengths(cl, cb, cp, &cur);
        }
        if(!pat_dirty_ || pat_apply_ || (int32_t)(isr_blocks_ - pat_block_) < 2) return;
        if(shp_fade_mem_ != nullptr) return; // (the last one still fading out: its buffer is the next to draw into)
        if(!PatLive())
        {
            if(shp_ == 0 || loop_.Empty()) pat_dirty_ = false; // (else once it's settled)
            return;
        }
        pat_dirty_ = false;
        const bool lay = shp_ == 2;
        // controls-120: the first loop alone is swapped by the ISR (its
        // length can change); any level with others, here
        const bool isr = shp_ == 1 && beat_orig_ != nullptr;
        const int k = isr ? 0 : LvlOf(shp_mem_);
        int16_t* cur = lvl_mem_[k];
        const int jj = SpareLvl(isr ? beat_orig_ : cur);
        if(isr && jj < 0) return;
        int16_t* dst = jj >= 0 ? lvl_mem_[jj] : loop_mix_mem_;
        const size_t o = lay ? loop_start_frame_ * 2 : 0;
        main_busy_ = true;
        const int16_t* src = ShpPrep(cur);
        rend_x_ = 0;
        PatRender(dst + o, src + o, pat_avail_, 0xffffffffu, false, lay ? (long)pat_L_ : 0);
        main_busy_ = false;
        const int bd = BufIdx(dst), bc = BufIdx(cur);
        BufVol(dst) = BufVol(cur);
        lfx_[bd] = lfx_[bc];
        lfilt_[bd] = lfilt_[bc];
        bhead_[bd] = bhead_[bc];
        ttake_[bd] = ttake_[bc];
        tlo_[bd] = tlo_[bc];
        thi_[bd] = thi_[bc];
        brep_[bd] = brep_[bc];
        boff_[bd] = boff_[bc];
        bend_rate_[bd] = bend_rate_[bc];
        bend_want_[bd] = bend_want_[bc];
        bend_off_[bd] = bend_off_[bc];
        bend_snap_[bd] = bend_snap_[bc];
        bend_dip_[bd] = bend_dip_[bc];
        buf_peak_[bd] = buf_peak_[bc];
        {
            const int8_t sh = pwant_[bc];
            ClearBufShift(bd);
            pwant_[bd] = sh;
        }
        fx_gen_++;
        if(!isr)
        {
            // a layer: swapped here, the ISR takes it with the next plan
            blen_[bd] = blen_[bc];
            bfold_[bd] = 0;
            bmute_[bd] = 0;
            bexp_[bd] = bexpl_[bd] = 0;
            if(jj >= 0) lvl_mem_[jj] = cur;
            else loop_mix_mem_ = cur;
            lvl_mem_[k] = dst;
            if(k == 0) loop_.mem = dst;
            sorig_[bd] = sorig_[bc];
            sorig_[bc] = nullptr;
            shp_mem_ = dst;
            if(lay_overdub_ == cur) lay_overdub_ = dst;
            mix_done_ = false;
            StartShapeFade(cur, dst);
            PostLayerPlan();
            loop_peaks_dirty_ = true;
            pat_block_ = isr_blocks_;
            return;
        }
        pat_dst_ = dst;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        pat_apply_ = true;
    }
    // ISR, top of the block.
    KID_SMALL void ApplyPattern()
    {
        int16_t* cur = lvl_mem_[0];
        int16_t* dst = pat_dst_;
        for(int j = 1; j < kKidLoopLevels; j++)
            if(lvl_mem_[j] == dst) lvl_mem_[j] = cur;
        lvl_mem_[0] = dst;
        loop_.mem = dst;
        const size_t L = pat_L_;
        blen_[BufIdx(dst)] = (uint32_t)L;
        if(L == loop_.Length()) StartShapeFade(cur, dst); // (a new length starts over: no fade)
        if(L != loop_.Length())
        {
            loop_.length_frames = L;
            loop_start_frame_ = 0;
            loop_end_frame_ = L;
            loop_bf_ = (size_t)(pt_P_ + .5f);
            loop_tempo_bpm_ = sr_ * 60.f / pt_P_;
            loop_end_beat_ = (int)(L / loop_bf_);
            while(loop_pos_ >= (double)L) loop_pos_ -= (double)L;
        }
        PostLayerPlan();
        loop_peaks_dirty_ = true;
        pat_block_ = isr_blocks_;
        pat_apply_ = false;
    }
    // controls-114: the take's beat (ms), his from the third hit (the
    // knob's before), and where its beat 1 was (ms, on the clock).
    KID_SMALL uint32_t GetRecordBeatMs() const
    {
#ifndef __arm__
        if(loop_bars_fixed_ && played_bf_ > 0) return (uint32_t)(played_bf_ * 1000.f / sr_); // host tests' fixed bars
#endif
        const uint32_t b = pt_hits_ >= 3 && pt_P_ > 0.f ? (uint32_t)(pt_P_ * 1000.f / sr_)
                                                         : (uint32_t)(60000.f / tempo_bpm_);
        return b > 0 ? b : 1;
    }
    KID_SMALL uint32_t GetLoopRecordStartMs() const
    {
        int32_t f = pt_hits_ < 3 ? 0 : (int32_t)(pt_b1_ * 1000.f / sr_);
        while(f > (int32_t)(daisy::System::GetNow() - record_start_ms_)) f -= (int32_t)GetRecordBeatMs();
        return record_start_ms_ + (uint32_t)f;
    }
    // The fixed-bar length at the knob tempo, in frames (and its beat).
    size_t AutoCloseFrames(size_t* bf_out = nullptr) const
    {
        const size_t bf = BeatFrames(tempo_bpm_);
        if(bf_out) *bf_out = bf;
        if(bf == 0) return 0;
        size_t beats = (size_t)loop_bars_ * 4;
        if(beats * bf > loop_.capacity_frames)
            beats = BarBeatsFloor(loop_.capacity_frames / bf);
        return beats * bf;
    }
    // controls-44: 1, 2 or 4 bars for the next loop. controls-98: the most
    // the first take can be (it closes itself a quiet bar after he stops).
    // Pins the first take to n bars, as before controls-98 (host tests
    // only; nothing on the device calls it).
    void SetLoopBars(int n) { loop_bars_ = n <= 1 ? 1 : (n >= 4 ? 4 : 2); loop_bars_fixed_ = true; }
    void SetLoopBarsAuto() { loop_bars_ = 4; loop_bars_fixed_ = false; }
    inline int GetLoopBars() const { return loop_bars_; }
    // controls-44 (Steve: "last SAVED key"): the key a sound or loop was
    // last saved to, -1 if none (or it was cleared). Kept over a power off.
    inline int GetLastSavedSlot() const
    {
        return (last_saved_slot_ >= 0 && SlotHasRecording(last_saved_slot_)) ? last_saved_slot_ : -1;
    }
    inline uint32_t GetAutoCloseCount() const { return auto_close_count_; }
#ifndef __arm__ // controls-114: host tests' fixed bars only
    // A close at L frames on a beat of bf (the tap's, or the bar count's).
    __attribute__((noinline)) void CloseLoopAt(size_t len, size_t L, size_t bf)
    {
        if(bf == 0) bf = 1;
        if(L > loop_.capacity_frames)
            L = (close_beat_found_ ? BarBeatsFloor(loop_.capacity_frames / bf)
                                   : loop_.capacity_frames / bf) * bf;
        if(L == 0) L = len;
        close_bf_ = bf;
        // A note played on the beat the loop ends on is beat 1 again (a kid
        // often hits the first key once more as they close): it would play
        // twice, so it is faded out of the loop's end.
        size_t again = 0;
        {
            const int n = onset_count_;
            const size_t slack = (bf * 3) / 20; // 15% of a beat early
            for(int i = 1; i < n; i++)
            {
                if(onset_frames_[i] + slack >= L)
                {
                    again = onset_frames_[i];
                    break;
                }
            }
        }
        if(L >= len)
        {
            loop_blank_from_ = again; // applied once the take has closed
            close_len_ = 0;
            close_target_frames_ = L;
            close_fold_ = false;
            // controls-51 (Steve Dec 14, finding 8: "a pop at the end of
            // the loop"): a note ringing at the loop's end was cut there
            // and the loop jumped back to beat 1, a click every pass. The
            // take now runs 40 ms past the end, and that tail is mixed,
            // fading out, over the start (as when a take ran long), so the
            // seam is smooth. Not when beat 1 was played again at the end.
            const size_t fold = (size_t)(sr_ * .04f);
            if(again == 0 && L + fold + 1 < loop_.capacity_frames)
            {
                close_len_ = L;
                close_target_frames_ = L + fold;
                close_fold_ = true;
            }
        }
        else
        {
            // The take already runs past the loop's end: what rings on past
            // it fades out over the start (the next time round), so the
            // seam doesn't click. Safe here: the recorder only writes past
            // len. (It used to be folded on whole, up to a re-played beat
            // 1: a note still ringing then hung over beat 1 on every pass,
            // controls-32, Dec 5, Steve: "an unpleasant hold of a note".)
            if(again > 0 && again < L)
                FadeLoopTail(again, L);
            const size_t wrap_end = (again >= L) ? again : len;
            WrapLoopTail(L, wrap_end);
            loop_blank_from_ = 0;
            close_len_ = L;
            close_target_frames_ = 0; // close on the next frame
            close_fold_ = false;
        }
        std::atomic_signal_fence(std::memory_order_seq_cst);
        close_pending_ = true;
    }
#endif
    // ISR: a key went down at frame f of the first take.
    // Returns which press it counts as (the chord's), -1 if none.
    int LogLoopOnset(size_t f, uint8_t key = 0)
    {
        const int n = onset_count_;
        if(n > 0 && f < onset_frames_[n - 1] + (size_t)(sr_ * .06f))
            return n - 1; // same chord
        if(n >= kOnsetMax) return -1;
        onset_frames_[n] = f;
        onset_pitched_[n] = 0;
        onset_key_[n] = key; // controls-115: the same key as the first closes it
        onset_snd_[n] = (uint8_t)(key & 0x7F) | (per_key_mode_ ? 0 : 0x80);
        std::atomic_signal_fence(std::memory_order_seq_cst);
        onset_count_ = n + 1;
        return n;
    }
    static constexpr float kHisBeatMin = .25f; // s: 240 BPM (controls-99)
    static constexpr float kHisBeatMax = 1.5f; // s: 40 BPM
    static size_t BarBeatsFloor(size_t m)
    {
        return m >= 4 ? (m / 4) * 4 : (m >= 2 ? 2 : 1);
    }
    // The steady beat in the key presses, in frames, or 0 if there isn't
    // one. Each beat length from 0.2 s to 2 s is scored by how near the
    // presses land to its grid (anchored on the first press); of the good
    // fits the LONGEST beat wins (a beat's halves fit too), then the beat
    // is fine-tuned to the presses by least squares.
#ifndef __arm__ // controls-113: host tests only
    __attribute__((noinline)) float FindLoopPulse(size_t len)
    {
        const int n = onset_count_;
        if(n < 2) return 0.f;
        float pmin = sr_ * .2f;
        float pmax = sr_ * 2.f;
        if(pmax > (float)len) pmax = (float)len;
        if(pmax < pmin) return 0.f;
        static constexpr float kStep = 1.004f;
        static constexpr int kMaxCand = 600;
        static float fit[kMaxCand]; // main loop only: off the stack
        static float per[kMaxCand];
        int nc = 0;
        for(float P = pmin; P <= pmax && nc < kMaxCand; P *= kStep)
        {
            float f = 0.f;
            const float inv = 1.f / P;
            for(int i = 1; i < n; i++)
            {
                const float o = (float)onset_frames_[i];
                const float e = (o - roundf(o * inv) * P) * inv; // in beats
                const float z = e * 10.f; // sigma = a tenth of a beat
                f += expf(-.5f * z * z);
            }
            per[nc] = P;
            fit[nc] = f;
            nc++;
        }
        if(nc == 0) return 0.f;
        float best = 0.f;
        for(int j = 0; j < nc; j++)
            if(fit[j] > best) best = fit[j];
        float P = 0.f;
        for(int j = nc - 1; j >= 0; j--) // longest first
        {
            const bool peak = (j == 0 || fit[j] >= fit[j - 1])
                              && (j == nc - 1 || fit[j] >= fit[j + 1]);
            if(peak && fit[j] >= .9f * best)
            {
                P = per[j];
                break;
            }
        }
        if(P <= 0.f) return 0.f;
        // Fine-tune: the beat that best fits the presses it explains.
        for(int it = 0; it < 3; it++)
        {
            double num = 0.0, den = 0.0;
            for(int i = 1; i < n; i++)
            {
                const float o = (float)onset_frames_[i];
                const float k = roundf(o / P);
                if(k < 1.f) continue;
                if(fabsf(o - k * P) > .25f * P) continue;
                num += (double)k * o;
                den += (double)k * k;
            }
            if(den <= 0.0) break;
            P = (float)(num / den);
        }
        // Enough of the presses must sit on the beat, or it's not a beat.
        int on = 0;
        for(int i = 1; i < n; i++)
        {
            const float o = (float)onset_frames_[i];
            if(fabsf(o - roundf(o / P) * P) <= .2f * P) on++;
        }
        if(on * 10 < (n - 1) * 6) return 0.f;
        if(P < pmin * .9f || P > sr_ * 2.2f) return 0.f;
        return P;
    }
#endif
    // ---- Auto beat (controls-31) ----
    // Steve: "fix a wobbly beat analogous to auto tune fixing a wobbly
    // note". When the first take closes, its audio is cut at each key
    // press and each piece slides 75% of the way to the nearest half beat
    // of the loop's grid (beat 1 = frame 0). Guards (Steve's yes, Dec 5):
    // every cut is a 5 ms crossfade; a move under 20 ms is skipped (it
    // already sounds on time); and a press made while the sound before it
    // still rings isn't moved (controls-32). Layers are left as played
    // (controls-32, Steve: "should we only auto loop the first loop?"). Pieces keep their order; a gap
    // a piece leaves is silence, an overlap cuts the earlier piece short.
    static constexpr float kAutoBeatStrength  = .75f;
    static constexpr float kAutoBeatMinMove   = .020f; // s
    static constexpr float kAutoBeatXfade     = .005f; // s
    static constexpr float kAutoBeatMinGap    = .030f; // s, pieces stay apart
    static constexpr float kAutoBeatChord     = .060f; // s, presses this close are one

    // Wrap p into the loop window [cs, ce) (p is never more than a loop out).
    static inline size_t AutoBeatWrap(int32_t p, int32_t cs, int32_t ce)
    {
        const int32_t n = ce - cs;
        while(p < cs) p += n;
        while(p >= ce) p -= n;
        return (size_t)p;
    }
    __attribute__((noinline))
    static int AutoBeatPeak(const int16_t* m, int32_t from, int32_t to, int32_t cs, int32_t ce)
    {
        int pk = 0;
        for(int32_t p = from; p < to; p++)
        {
            const size_t f = AutoBeatWrap(p, cs, ce);
            for(int c = 0; c < 2; c++)
            {
                int a = m[f * 2 + c];
                if(a < 0) a = -a;
                if(a > pk) pk = a;
            }
        }
        return pk;
    }
    // Sorts the presses, folds presses closer than a chord into one and
    // drops those outside the window. Returns how many are left.
    __attribute__((noinline))
    static int AutoBeatPrepare(size_t* on, int n, size_t cs, size_t ce, float sr)
    {
        int k = 0;
        for(int i = 0; i < n; i++)
        {
            if(on[i] < cs || on[i] >= ce) continue;
            const size_t v = on[i]; // insertion sort (at most 96)
            int j = k++;
            while(j > 0 && on[j - 1] > v) { on[j] = on[j - 1]; j--; }
            on[j] = v;
        }
        n = k;
        const size_t chord = (size_t)(sr * kAutoBeatChord);
        k = 0;
        for(int i = 0; i < n; i++)
            if(k == 0 || on[i] >= on[k - 1] + chord) on[k++] = on[i];
        // The last press may be a chord with the first, round the loop.
        if(k > 1 && on[0] + (ce - cs) < on[k - 1] + chord) k--;
        return k;
    }
    // How far each piece moves, in frames (0 = stays). g = the half beat.
    // Returns true if anything moves.
    __attribute__((noinline))
    static bool AutoBeatShifts(const int16_t* m, size_t cs_, size_t ce_, const size_t* on,
                               int n, float g, float sr, float str, int32_t* sh,
                               int32_t win = 0, const uint8_t* keep = nullptr)
    {
        const int32_t cs = (int32_t)cs_, ce = (int32_t)ce_;
        if(n < 1 || g < sr * .05f || ce <= cs) return false;
        const int32_t min_move = (int32_t)(sr * kAutoBeatMinMove);
        const int32_t pre = (int32_t)(sr * .015f), att = (int32_t)(sr * .040f);
        for(int i = 0; i < n; i++)
        {
            const float o = (float)on[i];
            const float t = (float)(int32_t)(o / g + .5f) * g; // nearest half beat
            int32_t s = (int32_t)((t - o) * str);
            // controls-59: a layer's press further than win from the grid
            // stays as played.
            if(win > 0 && (t - o > (float)win || o - t > (float)win)) s = 0;
            if(keep != nullptr && keep[i]) s = 0; // controls-60: a note, as played
            if(s > -min_move && s < min_move) s = 0;
            if(s != 0)
            {
                // Still ringing: the sound just before the press is above a
                // tenth of the new hit (and not near silence).
                const int32_t p = (int32_t)on[i];
                const int before = AutoBeatPeak(m, p - pre, p, cs, ce);
                const int hit = AutoBeatPeak(m, p, p + att, cs, ce);
                // controls-32 (Dec 5, Steve: "an unpleasant hold of a
                // note"): a ringing note isn't moved at all (it was moved
                // up to 25 ms, which cut into the note still sounding).
                if(before > 300 && before * 10 > hit)
                    s = 0;
            }
            sh[i] = s;
        }
        // Keep the pieces in order and apart (a piece that would crowd the
        // one before it moves with it instead). Twice, for the wrap.
        const int32_t gap = (int32_t)(sr * kAutoBeatMinGap);
        const int32_t N = ce - cs;
        for(int pass = 0; pass < 2; pass++)
        {
            for(int i = 1; i < n; i++)
                if((int32_t)on[i] + sh[i] < (int32_t)on[i - 1] + sh[i - 1] + gap)
                    sh[i] = sh[i - 1];
            if(n > 1 && (int32_t)on[0] + N + sh[0] < (int32_t)on[n - 1] + sh[n - 1] + gap)
                sh[0] = sh[n - 1];
        }
        bool any = false;
        for(int i = 0; i < n; i++)
        {
            const int32_t next = (i + 1 < n) ? (int32_t)on[i + 1] + sh[i + 1]
                                             : (int32_t)on[0] + N + sh[0];
            if(next < (int32_t)on[i] + sh[i] + gap) return false; // can't keep order: leave it
            if(sh[i] != 0) any = true;
        }
        return any;
    }
#ifndef __arm__ // controls-114: host tests only (the first take's auto beat)
    // Writes the straightened take into dst (len frames, stereo int16).
    // Outside the window it is copied as it was.
    __attribute__((noinline))
    static void AutoBeatApply(const int16_t* src, int16_t* dst, size_t len, size_t cs_, size_t ce_,
                              const size_t* on, int n, const int32_t* sh, float sr)
    {
        const int32_t cs = (int32_t)cs_, ce = (int32_t)ce_;
        for(size_t j = 0; j < cs_ * 2; j++) dst[j] = src[j];
        for(size_t j = ce_ * 2; j < len * 2; j++) dst[j] = src[j];
        for(size_t j = cs_ * 2; j < ce_ * 2; j++) dst[j] = 0;
        const int32_t N = ce - cs;
        const int32_t xf = (int32_t)(sr * kAutoBeatXfade);
        const float inv = 1.f / (float)(xf + 1);
        for(int i = 0; i < n; i++)
        {
            const int32_t o = (int32_t)on[i];
            const int32_t o_next = (i + 1 < n) ? (int32_t)on[i + 1] : (int32_t)on[0] + N;
            const int32_t d0 = o + sh[i];
            const int32_t d_next = o_next + ((i + 1 < n) ? sh[i + 1] : sh[0]);
            const int32_t src_len = o_next - o;
            const int32_t dst_len = d_next - d0;
            const int32_t L = src_len < dst_len ? src_len : dst_len;
            // From xf before the press (still the sound before it, so the
            // fade in meets the piece before at the same audio), to where
            // the next piece starts, fading out over the last xf.
            const int32_t W = xf + L;
            size_t fs = AutoBeatWrap(o - xf, cs, ce);
            size_t fd = AutoBeatWrap(d0 - xf, cs, ce);
            for(int32_t k = 0; k < W; k++)
            {
                float gn = 1.f;
                if(k < xf) gn = (float)(k + 1) * inv;
                else if(k >= W - xf) gn = (float)(W - k) * inv;
                for(int c = 0; c < 2; c++)
                {
                    float v = (float)dst[fd * 2 + c] + gn * (float)src[fs * 2 + c];
                    v += v >= 0.f ? .5f : -.5f;
                    dst[fd * 2 + c] = (int16_t)(v > 32767.f ? 32767.f : (v < -32768.f ? -32768.f : v));
                }
                if(++fs >= (size_t)ce) fs = (size_t)cs;
                if(++fd >= (size_t)ce) fd = (size_t)cs;
            }
        }
    }
#endif
    // controls-59: the same as AutoBeatApply over one loop window m[0, N),
    // but in place, with only a little memory: head and ring hold R frames
    // each (stereo). Every shift must be within R - 1 frames. Pieces are
    // walked in order from where the first one starts; what a piece reads
    // that was already written comes from the ring (the last R frames as
    // they were) or, past the end, from the head (the first R frames as
    // they were). Shifts stay under R minus a crossfade. Same sums in the same order, so the same result.
    __attribute__((noinline, optimize("O2")))
    static bool AutoBeatApplyInPlace(int16_t* m, size_t N_, const size_t* on, int n,
                                     const int32_t* sh, float sr, int16_t* head,
                                     int16_t* ring, int32_t R)
    {
        const int32_t N = (int32_t)N_;
        if(n < 1 || N <= 0) return false;
        const int32_t xf = (int32_t)(sr * kAutoBeatXfade);
        for(int i = 0; i < n; i++) // the tail of the last piece reads xf further
            if(sh[i] >= R - xf || sh[i] <= -(R - xf)) return false;
        if(N <= 2 * R) return false;
        const float inv = 1.f / (float)(xf + 1);
        auto S = [&](int i) { return (int32_t)on[i] + sh[i] - xf; };
        auto Wd = [&](int i) {
            const int32_t o = (int32_t)on[i];
            const int32_t o_next = (i + 1 < n) ? (int32_t)on[i + 1] : (int32_t)on[0] + N;
            const int32_t d_next = o_next + ((i + 1 < n) ? sh[i + 1] : sh[0]);
            const int32_t src_len = o_next - o, dst_len = d_next - (o + sh[i]);
            return xf + (src_len < dst_len ? src_len : dst_len);
        };
        const int32_t X0 = S(0);
        auto wrap = [&](int32_t p) {
            while(p < 0) p += N;
            while(p >= N) p -= N;
            return p;
        };
        for(int32_t j = 0; j < R; j++)
        {
            const int32_t p = wrap(X0 + j);
            head[j * 2] = m[p * 2];
            head[j * 2 + 1] = m[p * 2 + 1];
        }
        // The frame of channel c at unwrapped place r, as it was, while
        // the walk is at u.
        auto rd = [&](int32_t r, int32_t u, int c) -> int16_t {
            if(r >= X0 + N) return head[(r - X0 - N) * 2 + c];
            if(r >= X0 && r < u) return ring[((r - X0) % R) * 2 + c];
            return m[wrap(r) * 2 + c];
        };
        auto add = [&](float* v, int i, int32_t k, int32_t r, int32_t u) {
            const int32_t W = Wd(i);
            if(k < 0 || k >= W) return;
            float gn = 1.f;
            if(k < xf) gn = (float)(k + 1) * inv;
            else if(k >= W - xf) gn = (float)(W - k) * inv;
            for(int c = 0; c < 2; c++)
            {
                float x = v[c] + gn * (float)rd(r - sh[i], u, c);
                x += x >= 0.f ? .5f : -.5f;
                v[c] = (float)(int16_t)(x > 32767.f ? 32767.f : (x < -32768.f ? -32768.f : x));
            }
        };
        int cur = 0;
        for(int32_t u = X0; u < X0 + N; u++)
        {
            while(cur + 1 < n && S(cur + 1) <= u) cur++;
            float v[2] = {0.f, 0.f};
            if(cur > 0) add(v, cur - 1, u - S(cur - 1), u, u);
            add(v, cur, u - S(cur), u, u);
            if(u < X0 + xf) add(v, n - 1, u + N - S(n - 1), u + N, u);
            const int32_t p = wrap(u);
            const int32_t q = ((u - X0) % R) * 2;
            ring[q] = m[p * 2];
            ring[q + 1] = m[p * 2 + 1];
            m[p * 2] = (int16_t)v[0];
            m[p * 2 + 1] = (int16_t)v[1];
        }
        return true;
    }
    // controls-59 (Steve Dec 14: "can we guess when to auto align
    // analogously to how we guess when to auto tune?"; "Build it"): a new
    // layer is lined up as it closes. Each press within 60 ms of a half
    // beat is pulled onto it at the auto beat strength (hold yellow + knob
    // 1); a press further off stays as played; a ringing note isn't moved;
    // a layer whose presses are mostly further off (swing, triplets) is
    // left alone. In place, once: a later strength change doesn't redo it.
    static constexpr float kLayerAlignWin = .060f; // s
    static constexpr int32_t kAlignScratchFrames = 3200;
    KID_SMALL bool AlignNewLayer(int16_t* s, size_t L)
    {
        if(align_mem_ == nullptr || beat_str_ <= 0.f || loop_bf_ == 0 || L == 0) return false;
        const int nr = lay_on_n_ > kOnsetMax ? kOnsetMax : (int)lay_on_n_;
        for(int i = 0; i < nr; i++) beat_on_[i] = lay_on_[i] % L;
        const int n = AutoBeatPrepare(beat_on_, nr, 0, L, sr_);
        if(n < 1) return false;
        // controls-60: only the drum hits (no note) are pulled.
        const int perc = AutoBeatKeepMask(beat_on_, n, lay_on_, lay_pitched_, nr, L, sr_, beat_keep_);
        if(perc < 1) return false;
        const float g = (float)loop_bf_ * .5f;
        float wf = sr_ * kLayerAlignWin;
        if(wf > g * .25f) wf = g * .25f;
        const float cap = (float)kAlignScratchFrames - sr_ * kAutoBeatXfade - 2.f;
        if(wf > cap) wf = cap;
        const int32_t win = (int32_t)wf;
        int off = 0;
        for(int i = 0; i < n; i++)
        {
            if(beat_keep_[i]) continue;
            const float o = (float)beat_on_[i];
            const float t = (float)(int32_t)(o / g + .5f) * g;
            if(t - o > (float)win || o - t > (float)win) off++;
        }
        if(off * 2 > perc) return false; // mostly off the grid: as played
        if(!AutoBeatShifts(s, 0, L, beat_on_, n, g, sr_, beat_str_, beat_shift_, win, beat_keep_))
            return false;
        return AutoBeatApplyInPlace(s, L, beat_on_, n, beat_shift_, sr_, align_mem_,
                                    align_mem_ + kAlignScratchFrames * 2, kAlignScratchFrames);
    }
    // ISR: a key went down while a layer records (after BeginLayerAtKey):
    // where it is over the longest the layer can be.
    int LogLayerOnset(uint8_t key = 0)
    {
        const int n = lay_on_n_;
        if(n >= kOnsetMax || od_lmax_ == 0) return -1;
        double t = LoopClock();
        const double lm = (double)od_lmax_;
        t -= floor(t / lm) * lm;
        lay_on_[n] = (size_t)t;
        lay_pitched_[n] = 0;
        lay_snd_[n] = (uint8_t)(key & 0x7F) | (per_key_mode_ ? 0 : 0x80); // controls-122
        std::atomic_signal_fence(std::memory_order_seq_cst);
        lay_on_n_ = n + 1;
        return n;
    }
    inline void SetAlignMem(int16_t* m) { align_mem_ = m; } // 2 x kAlignScratchFrames stereo
    inline uint32_t GetLayerAlignCount() const { return layer_align_count_; }
    // controls-60: which prepared presses stay as played: any whose chord
    // (within 60 ms, round the loop) holds a pitched press. raw/pitched are
    // the presses as logged (taken mod N).
    __attribute__((noinline))
    static int AutoBeatKeepMask(const size_t* on, int n, const size_t* raw, const uint8_t* pitched,
                                int nr, size_t N, float sr, uint8_t* keep)
    {
        const size_t chord = (size_t)(sr * kAutoBeatChord);
        int perc = 0;
        for(int i = 0; i < n; i++)
        {
            keep[i] = 0;
            for(int r = 0; r < nr && !keep[i]; r++)
            {
                if(!pitched[r]) continue;
                const size_t f = raw[r] % N;
                const size_t d = f >= on[i] ? f - on[i] : f + N - on[i];
                if(d < chord || d + chord > N) keep[i] = 1;
            }
            if(!keep[i]) perc++;
        }
        return perc;
    }
#ifndef __arm__ // controls-114: host tests' fixed bars only; the device has knobs 1 to 3
    // controls-40 (Dec 7, study, Steve: "All of them"): the strength is a
    // setting, hold blue + turn knob 1, 0 (off) to 100%, saved with the
    // loop. The first take as played is kept in a free level buffer
    // (beat_orig_) until a layer needs it, so the strength can be turned
    // and heard, off included, until the first layer starts. A new loop
    // starts at the last strength set (75% after power on).
    // The first take, right after it closes (PollAutoTrim). Its grid is the
    // one auto loop fit to these same presses.
    __attribute__((noinline))
    void RunFirstTakeAutoBeat()
    {
        beat_orig_ = nullptr;
        if(!loop_beat_found_ || lvl_count_ != 1 || loop_bf_ == 0) return;
        int n = onset_count_;
        if(n < 2) return;
        if(n > kOnsetMax) n = kOnsetMax;
        for(int i = 0; i < n; i++) beat_on_[i] = onset_frames_[i];
        beat_n_ = AutoBeatPrepare(beat_on_, n, 0, loop_.Length(), sr_);
        AutoBeatKeepMask(beat_on_, beat_n_, onset_frames_, onset_pitched_, n, loop_.Length(), sr_, beat_keep_);
        beat_orig_ = lvl_mem_[0];
        if(ApplyBeatStrength()) auto_beat_count_++;
    }
    // Writes the take at the strength into a free level buffer and swaps it
    // in (the ISR never reads a half-written take); at 0 (or when nothing
    // would move) the take as played goes back. Main loop. True if the
    // take now differs from as played.
    KID_SMALL bool ApplyBeatStrength()
    {
        if(beat_orig_ == nullptr || lvl_count_ != 1 || lay_overdub_ != nullptr
           || LoopLocked() || mix_done_)
            return false;
        const size_t len = loop_.Length();
        int16_t* cur = lvl_mem_[0];
        int16_t* dst = beat_orig_;
        const bool moved = beat_str_ > 0.f
            && AutoBeatShifts(beat_orig_, 0, len, beat_on_, beat_n_, (float)loop_bf_ * .5f,
                              sr_, beat_str_, beat_shift_, 0, beat_keep_);
        int j = 1;
        if(moved)
        {
            if(lvl_mem_[j] == beat_orig_) j = 2;
            dst = lvl_mem_[j];
            AutoBeatApply(beat_orig_, dst, len, 0, len, beat_on_, beat_n_, beat_shift_, sr_);
        }
        else
        {
            if(cur == beat_orig_) return false;
            while(lvl_mem_[j] != beat_orig_) j++;
        }
        BufVol(dst) = BufVol(cur);
        lfx_[BufIdx(dst)] = lfx_[BufIdx(cur)];
        blen_[BufIdx(dst)] = blen_[BufIdx(cur)]; // controls-53
        bhead_[BufIdx(dst)] = bhead_[BufIdx(cur)];
        ttake_[BufIdx(dst)] = ttake_[BufIdx(cur)]; // controls-78
        tlo_[BufIdx(dst)] = tlo_[BufIdx(cur)];
        thi_[BufIdx(dst)] = thi_[BufIdx(cur)];
        brep_[BufIdx(dst)] = brep_[BufIdx(cur)]; // controls-81
        boff_[BufIdx(dst)] = boff_[BufIdx(cur)];
        {
            const int8_t sh = pwant_[BufIdx(cur)]; // controls-79: worked out again
            ClearBufShift(BufIdx(dst));
            pwant_[BufIdx(dst)] = sh;
        }
        fx_gen_++;
        lvl_mem_[j] = cur;
        lvl_mem_[0] = dst;
        loop_.mem = dst;
        PostLayerPlan();
        loop_peaks_dirty_ = true;
        beat_block_ = isr_blocks_;
        return moved;
    }
    inline float GetBeatStrength() const { return beat_str_; }
    // Page: hold blue + knob 1. Heard at once while the take as played is
    // still kept; otherwise it is the setting for this loop and the next.
    void SetBeatStrength(float v)
    {
        v = daisysp::fclamp(v, 0.f, 1.f);
        if(v == beat_str_) return;
        beat_str_ = v;
        beat_apply_ = true;
        if(!loop_.Empty()) loop_changed_ = true;
    }
    // Main loop: one rebuild at a time, two audio blocks apart, so the ISR
    // has let go of the buffer the last one swapped out.
    void PollBeatStrength()
    {
        if(!beat_apply_ || (int32_t)(isr_blocks_ - beat_block_) < 2) return;
        beat_apply_ = false;
        ApplyBeatStrength();
    }
    inline uint32_t GetAutoBeatCount() const { return auto_beat_count_; }
#endif

    // Mix the first 40 ms of loop audio past `from` (up to `to`) onto the
    // loop's start, fading it out, so a note ringing at the seam ends
    // smoothly instead of being cut or hanging over beat 1. Main loop.
    void WrapLoopTail(size_t from, size_t to, bool isr = false)
    {
        if(to <= from) return;
        size_t w = to - from;
        if(w > from) w = from;
        const size_t fold = (size_t)(sr_ * .04f);
        if(w > fold) w = fold;
        // controls-94: from the audio interrupt (the first take closing),
        // done a piece each block, well ahead of the play head (StepFold),
        // so the close isn't one long block (107% in Steve's load log).
        // From the main loop it's all done at once.
        if(!isr)
        {
            FoldPart(from, w, 0, w);
            return;
        }
        fold_from_ = from;
        fold_at_ = FoldPart(from, w, 0, kKidFoldPerBlock);
        fold_w_ = fold_at_ >= w ? 0 : w;
    }
    // ISR: the next piece of the seam fold.
    void StepFold()
    {
        fold_at_ = FoldPart(fold_from_, fold_w_, fold_at_, kKidFoldPerBlock);
        if(fold_at_ >= fold_w_) fold_w_ = 0;
    }
    size_t FoldPart(size_t from, size_t w, size_t j, size_t n)
    {
        const size_t stop = (j + n < w) ? j + n : w;
        for(; j < stop; j++)
        {
            const float g = (float)(w - j) / (float)(w + 1);
            for(int c = 0; c < 2; c++)
            {
                const int32_t v = (int32_t)loop_.mem[j * 2 + c]
                                  + (int32_t)((float)loop_.mem[(from + j) * 2 + c] * g);
                loop_.mem[j * 2 + c] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
            }
        }
        return j;
    }
    // Fade loop audio out from frame `from` (5 ms) and silence it to `to`.
    void FadeLoopTail(size_t from, size_t to)
    {
        const size_t fade = 240;
        const size_t f0 = from > fade ? from - fade : 0;
        for(size_t j = f0; j < to; j++)
        {
            float g = 0.f;
            if(j < from) g = (float)(from - j) / (float)(fade + 1);
            loop_.mem[j * 2] = (int16_t)((float)loop_.mem[j * 2] * g);
            loop_.mem[j * 2 + 1] = (int16_t)((float)loop_.mem[j * 2 + 1] * g);
        }
    }
    void StopLoopRecord()
    {
        if(loop_state_ != KidLoopState::RECORDING) return;
        NoteIsr(kIsrLoop);
        loop_state_ = KidLoopState::PLAYING;
        loop_pos_ = 0.f;
        close_pending_ = false;
        lvl_count_ = 1; // the first loop, on
        lvl_on_ = 1;
        beat_orig_ = nullptr; // controls-40: set again once auto beat runs
        lay_mask_ = 1;
        loop_.mem = lvl_mem_[0];
        lay_overdub_ = nullptr;
        PostLayerPlan();
        // Fresh loop plays at full speed (no stale wind-down).
        loop_speed_eff_ = 1.f;
        loop_speed_target_ = 1.f;
        loop_pause_pending_ = false;
        loop_scrub_ = 0.f;
        loop_scrub_turns_ = 0.f;
        // The loop's beat: the one auto loop found, else the knob tempo.
        loop_bf_ = close_bf_ > 0 ? close_bf_ : BeatFrames(tempo_bpm_);
        close_bf_ = 0;
        loop_beat_found_ = close_beat_found_ && loop_bf_ > 0;
        close_beat_found_ = false;
        loop_close_block_ = isr_blocks_;
        loop_tempo_bpm_ = loop_bf_ > 0 ? sr_ * 60.f / (float)loop_bf_ : tempo_bpm_;
        // controls-99: the metronome follows him from here (the next
        // count-in, the echo), as near as the tempo knob reaches.
        if(loop_beat_found_) SetTempoBpm(loop_tempo_bpm_);
        // Trim window = the whole loop; trims shrink it later (fine, like a sample).
        loop_start_frame_ = 0;
        loop_end_frame_ = loop_.Length();
        blen_[BufIdx(lvl_mem_[0])] = (uint32_t)loop_.Length(); // controls-53
        loop_auto_end_ = 0; // the full auto-loop length until auto trim says less
        const size_t bf = loop_bf_;
        loop_start_beat_ = 0;
        loop_end_beat_ = (bf > 0) ? (int)(loop_.Length() / bf) : 0;
        if(loop_end_beat_ < 1) loop_end_beat_ = 1;
        // controls-93: its waveform is drawn by the main loop (below). Read
        // here, in the audio interrupt, the whole loop took 35 blocks' time
        // (the 3525% in Steve's load log, Dec 20, as the first take closed).
        // Trailing dead air (a late tap on yellow) is trimmed from the
        // main loop — the scan must never run in the audio ISR.
        loop_trim_pending_ = true;
    }
    // Start overdubbing (recording on top of playback) as a new layer.
    // Controls-23 (Steve: "maybe they should be interactive? ... select
    // any track to enable/disable"): each layer keeps only its own audio
    // and the ISR plays the sum of the layers that are on, so any layer
    // can be muted. A new layer records into a fresh, silent buffer.
    // Main loop only.
    // controls-45 (Steve Dec 13: "that seems ok. we can add a delete
    // gesture after it's identified as an annoyance"): a muted layer is
    // only muted. It keeps its place, on or muted, until the loop is
    // cleared or (controls-48) it's the oldest of ten and a new layer
    // pushes it out.
    inline bool LoopLayersFull() const
    {
        return lvl_count_ >= kKidLoopLevels - 1; // controls-115: nine
    }
    // controls-99 (Steve Dec 21: "it shoudl stop me from making another
    // layer after maxing out"): ten levels is the most. A full loop takes
    // no new layer (no rolling off the oldest); false, and yellow blinks
    // amber. Deleting a layer frees its place. False too when the looper
    // can't take one now.
    // controls-99 (Steve Dec 21: "i've turned down the loop volume so it
    // plays loud live, but then gets recorded super quiet ... i wanted the
    // new loop to be loud against the quieter older layers"): the loop
    // volume is folded into the layers there now, and the loop volume goes
    // back to full, so they sound the same and the new layer plays back as
    // loud as it was played.
    KID_SMALL bool StartOverdub()
    {
        if(loop_.Empty() || lvl_count_ == 0 || lay_mask_ == 0) return false;
        if(LoopLocked()) return false; // controls-26: its levels are being written
        if(LoopLayersFull()) return false; // controls-99: no FIFO
        // (the first loop's new shape not in yet: the ISR takes it within a block)
#ifdef __arm__
        for(const uint32_t t0 = daisy::System::GetNow(); pat_apply_;)
            if(daisy::System::GetNow() - t0 > 5) return false;
#else
        if(pat_apply_) return false; // (the host's ISR runs between its steps)
#endif
        FoldLoopVol();
        RefitLoopLength(); // controls-53: the oldest may have been the longest
        loop_changed_ = true; // a layer: no longer the loop on its key
        // controls-120: the first loop keeps its take as played (and the
        // level the knobs were on, its turns) while there's room.
        if(shp_ == 1 && beat_orig_ != nullptr)
        {
            shp_mem_ = lvl_mem_[0];
            sorig_[BufIdx(shp_mem_)] = beat_orig_;
        }
        ShpStash();
        beat_orig_ = nullptr; // controls-40: a layer may need its buffer
        shp_ = 0;
        shp_mem_ = nullptr;
        // The ISR writes no overdub until it has the new layer (its old
        // pointer is the layer below, which must stay as it was).
        isr_overdub_mem_ = nullptr;
        // controls-45: the muted layers stay, muted, below the new one.
        int16_t* nb = TakeSpare(); // a free buffer (controls-120: the oldest kept take may go)
        for(int j = lvl_count_; j < kKidLoopLevels; j++)
            if(lvl_mem_[j] == nb) { lvl_mem_[j] = lvl_mem_[lvl_count_]; lvl_mem_[lvl_count_] = nb; }
        // controls-53: the bars it can have; it's written over the
        // longest, folded down to its own length when it closes.
        LayerGrid(&od_bf_, &od_maxbars_);
        od_lmax_ = (size_t)od_maxbars_ * od_bf_;
        std::fill(nb, nb + (loop_start_frame_ + od_lmax_) * 2, (int16_t)0);
        BufVol(nb) = 1.f;
        ResetBufFx(BufIdx(nb));
        lay_mask_ = (uint16_t)(lay_mask_ | (1u << lvl_count_));
        lvl_count_++;
        lvl_on_++;
        lay_overdub_ = nb;
        PostLayerPlan();
        fold_new_ = 1.f;
        BeginOverdubPlay();
        return true;
    }
    void BeginOverdubPlay()
    {
        // From paused (or mid wind-down): play and layer, like TAPE. The
        // tape is put straight to full speed so the first layer isn't
        // squashed onto the stopped spot (Dec 3: before, yellow while
        // paused layered everything onto one frozen position).
        if(loop_state_ == KidLoopState::PAUSED || loop_pause_pending_)
        {
            loop_pause_pending_ = false;
            loop_speed_eff_ = 1.f;
        }
        loop_speed_target_ = 1.f;
        // controls-51 (Steve Dec 14: "the first time it stops
        // automatically, but on subsequent layers it doesnt"; "yeah i
        // think that's right"): a layer records one pass of the loop,
        // then stops by itself, like the first take.
        // controls-53: armed; the first key starts it (StartVoice), and
        // cuts what still rings then.
        od_travel_ = 0.0;
        od_key_ = 0.0;
        od_snd_ = 0.0;
        od_held_ = false;
        od_off_ = 0.0;
        od_stop_at_ = -1.0;
        od_stop_req_ = false;
        od_done_ = false;
        lay_on_n_ = 0; // controls-59
        od_armed_ = true;
        loop_state_ = KidLoopState::OVERDUBBING;
        loop_peaks_dirty_ = true; // the overdub changes the waveform
    }
    // The gain each kept layer plays at: a layer on plays one age step
    // quieter for every level above it, on or muted (controls-48), times
    // its own volume; off = 0.
    void LayerTargets(float* g) const
    {
        for(int i = 0; i < lvl_count_; i++)
            g[i] = (lay_mask_ & (1u << i)) ? std::min(kLayerMixMax, LoopAgeGain(lvl_count_ - 1 - i) * LvlVol(i)) : 0.f;
    }
    // Hand the ISR the layers as they are now (it swaps them in at the
    // start of its next block, keeping each buffer's own fade).
    void PostLayerPlan()
    {
        // controls-99: a fold the ISR hasn't taken yet rides on this plan.
        const bool unapplied = __atomic_exchange_n(&plan_ready_flag_, false, __ATOMIC_SEQ_CST);
        std::atomic_signal_fence(std::memory_order_seq_cst);
        plan_.fold = (unapplied ? plan_.fold : 1.f) * fold_new_;
        fold_new_ = 1.f;
        int n = lvl_count_;
        LayerTargets(plan_.target);
        for(int i = 0; i < n; i++)
            plan_.mem[i] = lvl_mem_[i];
        if(drop_mem_ != nullptr) // controls-48: fading out at 0
        {
            plan_.mem[n] = drop_mem_;
            plan_.target[n] = 0.f;
            n++;
        }
        if(shp_fade_mem_ != nullptr && n < kKidLoopBuffers) // controls-115: the shape before, fading out
        {
            plan_.mem[n] = shp_fade_mem_;
            plan_.target[n] = 0.f;
            n++;
        }
        plan_.fresh = shp_fresh_;
        plan_.count = n;
        plan_.overdub = lay_overdub_;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        plan_ready_flag_ = true;
    }
    // ISR, at the top of Process().
    void ApplyLayerPlan()
    {
        if(!plan_ready_flag_) return;
        // controls-99: the loop volume folded into the layers, in the same
        // block: what's there sounds the same.
        if(plan_.fold != 1.f)
        {
            for(int j = 0; j < isr_count_; j++) isr_gain_[j] *= plan_.fold;
            loop_vol_ = plan_.fold > 0.f ? std::min(1.f, loop_vol_ / plan_.fold) : 1.f;
        }
        float g[kKidLoopBuffers];
        const int n = plan_.count;
        for(int i = 0; i < n; i++)
        {
            g[i] = plan_.target[i]; // a buffer new to the ISR starts at its level
            if(plan_.mem[i] == plan_.fresh) g[i] = 0.f; // controls-115: a reshape fades in over the one before
            for(int j = 0; j < isr_count_; j++)
                if(isr_mem_[j] == plan_.mem[i]) { g[i] = isr_gain_[j]; break; }
        }
        for(int i = 0; i < n; i++)
        {
            isr_mem_[i] = plan_.mem[i];
            isr_gain_[i] = g[i];
            isr_target_[i] = plan_.target[i];
        }
        isr_count_ = n;
        isr_overdub_mem_ = plan_.overdub;
        plan_ready_flag_ = false;
    }
    // controls-48 (FIFO): a full loop drops its oldest level, on or muted,
    // to make room for a new layer. It fades out over the ISR's 10 ms
    // glide (it was the quietest), and its buffer is the next mixdown's
    // once it has (PollLoopDrop). The mixdown's buffer takes its place.
    // controls-99: the loop volume into each layer's own volume, the loop
    // volume back to full; the ISR does the same to what it plays.
    void FoldLoopVol()
    {
        const float v = loop_vol_target_;
        if(v >= .9999f) return;
        if(v <= 0.f) return; // a silent loop stays as it is
        for(int i = 0; i < lvl_count_; i++) LvlVol(i) *= v;
        loop_vol_target_ = 1.f;
        fold_new_ *= v;
    }
    void DropOldestLevel()
    {
        int16_t* old = lvl_mem_[0];
        for(int i = 0; i + 1 < lvl_count_; i++) lvl_mem_[i] = lvl_mem_[i + 1];
        lvl_count_--;
        lvl_mem_[lvl_count_] = loop_mix_mem_;
        loop_mix_mem_ = old;
        if(lay_mask_ & 1u) lvl_on_--;
        lay_mask_ = (uint16_t)(lay_mask_ >> 1);
        loop_.mem = lvl_mem_[0];
        drop_mem_ = old;
        drop_block_ = isr_blocks_;
        mix_done_ = false;
    }
    // controls-52 (Steve Dec 14, A12: "double tap on yellow after a bad
    // take should delete it from buffer just like with a bad sample",
    // "just the new layer"): the newest layer goes, a layer being
    // recorded first. With fade, it fades out over the ISR's glide as a
    // dropped oldest level does; without (a layer only just started,
    // still silent) it goes at once. The last one left empties the loop.
    // False if the looper is busy (saving, loading, a level still fading).
    KID_SMALL bool RemoveNewestLevel(bool fade = true)
    {
        if(loop_.Empty() || lvl_count_ == 0) return false;
        if(fade && LoopLocked()) return false;
        if(lvl_count_ == 1)
        {
            if(LoopLocked()) return false;
            EraseLoop();
            return true;
        }
        if(loop_state_ == KidLoopState::OVERDUBBING)
            loop_state_ = KidLoopState::PLAYING;
        od_armed_ = false;
        od_stop_req_ = false;
        lay_overdub_ = nullptr;
        lvl_count_--;
        int16_t* nw = lvl_mem_[lvl_count_]; // it stays the next free buffer
        // controls-120: its take as played goes with it; the others keep theirs
        sorig_[BufIdx(nw)] = nullptr;
        if(nw == shp_mem_) { shp_ = 0; shp_mem_ = nullptr; }
        if(len_edit_b_ == BufIdx(nw)) { bmute_[len_edit_b_] = 0; len_edit_b_ = -1; }
        if(lay_mask_ & (1u << lvl_count_)) lvl_on_--;
        lay_mask_ = (uint16_t)(lay_mask_ & ~(1u << lvl_count_));
        if(lay_mask_ == 0) // every one left was muted: hear the newest
        {
            lay_mask_ = (uint16_t)(1u << (lvl_count_ - 1));
            lvl_on_ = 1;
        }
        if(fade)
        {
            drop_mem_ = nw;
            drop_block_ = isr_blocks_;
        }
        mix_done_ = false;
        loop_changed_ = true;
        loop_peaks_dirty_ = true;
        PostLayerPlan();
        RefitLoopLength(); // controls-53: it may have been the longest
        return true;
    }
    // controls-76 (Steve Dec 16, under held blue: "double tap a layer key
    // deletes that layer"): any layer goes, fading out as the newest does.
    // It's moved to the newest place first; the others keep their order,
    // their settings and their tape-fade steps as they shift up.
    KID_SMALL bool RemoveLevel(int i)
    {
        if(i < 0 || i >= lvl_count_ || loop_.Empty() || LoopLocked()) return false;
        if(loop_state_ == KidLoopState::OVERDUBBING) StopOverdub();
        // controls-120: each level keeps its take as played and its knobs
        if(lvl_count_ > 1)
        {
            int16_t* m = lvl_mem_[i];
            const uint16_t bit = (uint16_t)((lay_mask_ >> i) & 1u);
            const uint16_t lo = (uint16_t)(lay_mask_ & ((1u << i) - 1u));
            const uint16_t hi = (uint16_t)(lay_mask_ >> (i + 1));
            for(int j = i; j + 1 < lvl_count_; j++) lvl_mem_[j] = lvl_mem_[j + 1];
            lvl_mem_[lvl_count_ - 1] = m;
            lay_mask_ = (uint16_t)(lo | (hi << i) | (bit << (lvl_count_ - 1)));
            loop_.mem = lvl_mem_[0];
        }
        return RemoveNewestLevel(true);
    }
    // Main loop: once the dropped level has faded (a few blocks past its
    // 10 ms glide), the ISR lets go of it.
    void PollLoopDrop()
    {
        // controls-115: a reshaped level's old one, faded (10 ms) out
        if(shp_fade_mem_ != nullptr && (int32_t)(isr_blocks_ - shp_fade_block_) >= kShapeFadeBlocks && !plan_ready_flag_)
            EndShapeFade();
        if(drop_mem_ != nullptr && (int32_t)(isr_blocks_ - drop_block_) >= 64 && !plan_ready_flag_)
        {
            drop_mem_ = nullptr;
            PostLayerPlan();
        }
    }
    // controls-115: knobs 2 and 3 on a loop swap in its new shape with a
    // 10 ms crossfade (each click while turning would click otherwise);
    // the old buffer plays on, fading, then is let go.
    static constexpr int kShapeFadeBlocks = 26; // 24-frame blocks: past the 480-frame glide
    void EndShapeFade()
    {
        if(shp_fade_mem_ == nullptr) return;
        shp_fade_mem_ = nullptr;
        shp_fresh_ = nullptr;
        PostLayerPlan();
    }
    void StartShapeFade(int16_t* old, const int16_t* nw)
    {
#ifndef __arm__
        if(test_no_fade_) return; // (host tests: the hard swap, to compare)
#endif
        shp_fade_mem_ = old;
        shp_fresh_ = nw;
        shp_fade_block_ = isr_blocks_;
    }
    // Mix the layers as heard into dst (main loop). controls-36: with
    // fx, only the layers with no effect (the mix job adds the others).
    __attribute__((noinline)) void MixdownLoop(int16_t* dst, bool fx = false)
    {
        if(shp_fade_mem_ == dst) EndShapeFade(); // (a keep at once after a click)
        ExpandLayers(); // controls-53: shorter layers written out, repeating
        float g[kKidLoopLevels];
        LayerTargets(g);
        if(fx)
            for(int i = 0; i < lvl_count_; i++)
                if(BufFxOn(BufIdx(lvl_mem_[i]))) g[i] = 0.f;
        // controls-45: a bent layer goes in as it plays the loop's first
        // pass (a half speed layer is heard over two passes; the key's
        // sound keeps the first).
        float br[kKidLoopLevels];
        for(int i = 0; i < lvl_count_; i++) br[i] = bend_want_[BufIdx(lvl_mem_[i])];
        const long s0 = (long)loop_start_frame_;
        const long w = (long)loop_end_frame_ - s0;
        const size_t n = loop_.Length() * 2;
        for(size_t j = 0; j < n; j++)
        {
            float v = 0.f;
            for(int i = 0; i < lvl_count_; i++)
            {
                if(g[i] <= 0.f) continue;
                size_t src = j;
                float tg = 1.f;
                if(br[i] != 1.f && w > 0)
                {
                    long q = (long)floorf((float)((long)(j >> 1) - s0) * br[i]) % w;
                    if(q < 0) q += w;
                    src = (size_t)(s0 + q) * 2 + (j & 1);
                }
                const int tb = BufIdx(lvl_mem_[i]);
                if(ttake_[tb] && (long)(src >> 1) >= s0) // controls-78: trimmed
                {
                    size_t f = 0;
                    tg = TrimMap(tb, ((src >> 1) - (size_t)s0) % blen_[tb], &f);
                    src = (s0 + f) * 2 + (src & 1);
                }
                if(ShiftOn(tb) && (long)(src >> 1) >= s0) // controls-79
                {
                    float sl = 0.f, sr = 0.f;
                    ShiftRead(lvl_mem_[i] + s0 * 2, tb, (float)(((src >> 1) - (size_t)s0) % ptake_[tb]), &sl, &sr);
                    v += g[i] * tg * ((src & 1) ? sr : sl);
                    continue;
                }
                v += g[i] * tg * (float)lvl_mem_[i][src];
            }
            dst[j] = (int16_t)daisysp::fclamp(v, -32768.f, 32767.f);
        }
    }
    // ---- controls-36: a kept loop sounds as heard, effects and all ----
    // Before a loop is kept, each layer with an effect is rendered into
    // the mixdown, a chunk per main-loop pass: its effects and its echo
    // (the echo is the same for the layers summed or one by one), after
    // 3 s round the loop to wind them up, as they ring when it plays.
    KID_SMALL bool StartMixJob()
    {
        mix_done_ = false;
        if(!ldel_ok_ || store_active_ || !LoopSendable() || LoopLocked()) return false;
        LayerTargets(mix_g_);
        float mx = 0.f;
        bool any = false;
        for(int i = 0; i < lvl_count_; i++)
        {
            const int b = BufIdx(lvl_mem_[i]);
            if(mix_g_[i] <= 0.f || !BufFxOn(b)) continue;
            any = true;
            if(lfx_[b].amt[0] > mx) mx = lfx_[b].amt[0];
        }
        if(!any) return false;
        if(loop_state_ == KidLoopState::OVERDUBBING) StopOverdub();
        mix_fb_ = mx * .6f;
        mix_del_.SetDelay(EchoFrames(mx)); // controls-81: the time it plays at
        MixdownLoop(loop_mix_mem_, true);
        mix_lvl_ = -1;
        // controls-37: the job borrows the loop's reverb, so the ISR
        // leaves it alone meanwhile (a brief dropout of the loop's
        // reverb while it is kept; two blocks to be sure).
        mix_block_ = isr_blocks_;
        mix_job_ = true;
        NextMixLayer();
        return true;
    }
    KID_SMALL void NextMixLayer()
    {
        while(++mix_lvl_ < lvl_count_)
        {
            const int b = BufIdx(lvl_mem_[mix_lvl_]);
            if(mix_g_[mix_lvl_] <= 0.f || !BufFxOn(b)) continue;
            mix_filt_.Init(sr_);
            mix_warb_.Init(sr_);
            mix_del_.FullClear();
            mix_rclear_ = true; // the reverb starts empty for each layer
            LayerFxParams(mix_rt_, lfx_[b].amt, lfx_[b].amt, &mix_filt_, &mix_warb_);
            const size_t len = loop_.Length();
            mix_left_ = (size_t)(sr_ * 3.f);
            mix_pos_ = (len - mix_left_ % len) % len;
            mix_wind_ = true;
            return;
        }
        if(lrev_ != nullptr) lrev_->Clear(); // the live reverb starts again
        std::atomic_signal_fence(std::memory_order_seq_cst);
        mix_job_ = false;
        mix_done_ = true;
    }
    KID_SMALL void PollMixJob()
    {
        if(!mix_job_) return;
        if((int32_t)(isr_blocks_ - mix_block_) < 2) return;
        if(mix_rclear_)
        {
            if(lrev_ != nullptr) lrev_->Clear();
            mix_rclear_ = false;
        }
        const size_t len = loop_.Length();
        const int16_t* src = lvl_mem_[mix_lvl_];
        int16_t* dst = loop_mix_mem_;
        const float g = mix_g_[mix_lvl_];
        const LayerFxRt& f = mix_rt_;
        for(int n = 0; n < 4800; n++) // ~0.1 s of audio a pass
        {
            size_t sp = mix_pos_;
            float tg = 1.f / 32768.f;
            const int tb = BufIdx(lvl_mem_[mix_lvl_]);
            if(ttake_[tb] && sp >= loop_start_frame_) // controls-78: trimmed
            {
                size_t tf = 0;
                tg *= TrimMap(tb, (sp - loop_start_frame_) % blen_[tb], &tf);
                sp = loop_start_frame_ + tf;
            }
            float l, r;
            if(ShiftOn(tb) && sp >= loop_start_frame_) // controls-79
            {
                ShiftRead(src + loop_start_frame_ * 2, tb, (float)((sp - loop_start_frame_) % ptake_[tb]), &l, &r);
                l *= tg;
                r *= tg;
            }
            else
            {
                l = (float)src[sp * 2] * tg;
                r = (float)src[sp * 2 + 1] * tg;
            }
            LayerFxSample(f, l, r);
            l *= g;
            r *= g;
            float ol = l * f.dry, or_ = r * f.dry;
            if(f.on & 8)
            {
                const InterpolatedDelayLine::AudioSample d = mix_del_.Read();
                const float dl = s162f(d.l), dr = s162f(d.r);
                const float din = (l + r) * .5f * f.echo + dr * mix_fb_;
                const InterpolatedDelayLine::AudioSample w = {
                    (int16_t)f2s16(daisysp::fclamp(din, -1.f, 1.f)),
                    (int16_t)f2s16(daisysp::fclamp(dl, -1.f, 1.f))};
                mix_del_.Write(w);
                ol += dl * kKidLayerEchoOut; // controls-80: as heard live
                or_ += dr * kKidLayerEchoOut;
            }
            if(f.on & 16)
            {
                float wl = l * f.rev, wr = r * f.rev;
                lrev_->Process(&wl, &wr);
                ol += wl;
                or_ += wr;
            }
            l = ol;
            r = or_;
            if(mix_wind_)
            {
                if(++mix_pos_ >= len) mix_pos_ = 0;
                if(--mix_left_ == 0) mix_wind_ = false; // at the loop's top
                continue;
            }
            int16_t* o = &dst[mix_pos_ * 2];
            o[0] = (int16_t)daisysp::fclamp((float)o[0] + l * 32768.f, -32768.f, 32767.f);
            o[1] = (int16_t)daisysp::fclamp((float)o[1] + r * 32768.f, -32768.f, 32767.f);
            if(++mix_pos_ >= len)
            {
                NextMixLayer();
                return;
            }
        }
    }
    // The waveform of the loop as heard.
    void ComputeLoopPeaks()
    {
        ExpandLayers(); // controls-53
        if(lvl_count_ == 1 && lay_mask_ == 1)
        {
            ComputeWaveform(&loop_, loop_wave_peaks_);
            return;
        }
        float g[kKidLoopLevels];
        LayerTargets(g);
        for(size_t s = 0; s < kKidWaveSlices; s++) loop_wave_peaks_[s] = 0.f;
        const size_t len = loop_.Length();
        const size_t per = len / kKidWaveSlices;
        if(per == 0) return;
        float max_peak = 0.f;
        for(size_t s = 0; s < kKidWaveSlices; s++)
        {
            const size_t base = s * per;
            const size_t end = (s == kKidWaveSlices - 1) ? len : base + per;
            float peak = 0.f;
            // Every 8th frame: plenty for 15 lights, and 9 layers of
            // SDRAM stay quick to scan in the main loop.
            for(size_t f = base; f < end; f += 8)
                for(int c = 0; c < 2; c++)
                {
                    float v = 0.f;
                    for(int i = 0; i < lvl_count_; i++)
                        if(g[i] > 0.f) v += g[i] * (float)lvl_mem_[i][f * 2 + c];
                    v = fabsf(v) * (1.f / 32768.f);
                    if(v > peak) peak = v;
                }
            loop_wave_peaks_[s] = peak;
            if(peak > max_peak) max_peak = peak;
        }
        if(max_peak > 0.f)
            for(size_t s = 0; s < kKidWaveSlices; s++) loop_wave_peaks_[s] /= max_peak;
    }
    // controls-34: a second yellow tap right after the first drops the
    // layer the first one started (the double tap sends the loop out).
    void CancelOverdub()
    {
        if(loop_state_ != KidLoopState::OVERDUBBING) return;
        loop_state_ = KidLoopState::PLAYING; // the ISR stops writing first
        if(lay_overdub_ == nullptr || lvl_count_ < 2 || lvl_mem_[lvl_count_ - 1] != lay_overdub_)
            return;
        isr_overdub_mem_ = nullptr;
        lay_overdub_ = nullptr;
        lvl_count_--;
        lay_mask_ = (uint16_t)(lay_mask_ & ((1u << lvl_count_) - 1u));
        lvl_on_ = 0;
        for(int i = 0; i < lvl_count_; i++)
            if(lay_mask_ & (1u << i)) lvl_on_++;
        PostLayerPlan();
        loop_peaks_dirty_ = true;
    }
    // A loop that can go to a key: one is heard (playing, layering or
    // paused).
    inline bool LoopSendable() const
    {
        return !loop_.Empty() && !IsLoopSilent() && (IsLoopPlaying() || IsLoopPaused());
    }
    // controls-53: armed, the layer goes (nothing was played into it);
    // recording, the ISR closes it at the bar he's in (a 40 ms fade), and
    // the next pass here folds it to its length and it plays.
    KID_SMALL void StopOverdub()
    {
        if(loop_state_ != KidLoopState::OVERDUBBING) return;
        if(od_armed_)
        {
            od_armed_ = false;
            RemoveNewestLevel(false);
            return;
        }
        if(!od_done_)
        {
            od_stop_req_ = true;
            return;
        }
        FinishLayer();
    }
    inline bool IsLayerArmed() const
    {
        return loop_state_ == KidLoopState::OVERDUBBING && od_armed_;
    }
    // ---- controls-53: each layer's own length ---------------------------
    // The loop's length now (its window).
    inline size_t LoopWidth() const
    {
        return loop_end_frame_ > loop_start_frame_ ? loop_end_frame_ - loop_start_frame_ : 0;
    }
    // A buffer's length, frames (its own, else the loop's).
    inline size_t BufLen(int b) const
    {
        const size_t w = LoopWidth();
        const size_t l = blen_[b];
        return (l == 0 || l > w) ? w : l;
    }
    // A bar of this loop, and the most bars a layer can have: a power of
    // two, at most 8, that fits a loop buffer (12 s). A loop whose length
    // isn't whole bars of its beat (one kept before bars) counts as one
    // bar.
    KID_SMALL void LayerGrid(size_t* bf_out, int* max_out) const
    {
        const size_t w = LoopWidth();
        size_t bf = loop_bf_ * 4;
        if(loop_bf_ == 0 || bf == 0 || bf > w || w % bf != 0) bf = w;
        else
        {
            size_t n = w / bf;
            if((n & (n - 1)) != 0) bf = w; // not 1, 2, 4 or 8 bars (8: older loops)
        }
        int mb = 1;
        while(mb < 4 && bf > 0 && loop_start_frame_ + (size_t)(mb * 2) * bf <= kKidLoopFrames)
            mb *= 2;
        if(bf == 0) mb = 1;
        *bf_out = bf;
        *max_out = mb;
    }
    inline int GetLoopMaxBars() const
    {
        size_t bf = 0;
        int mb = 1;
        LayerGrid(&bf, &mb);
        return mb;
    }
    // Level i's length in bars of the loop (0 = no such level).
    KID_SMALL int GetLayerBars(int i) const
    {
        const int b = LayerBuf(i);
        if(b < 0) return 0;
        size_t bf = 0;
        int mb = 1;
        LayerGrid(&bf, &mb);
        if(bf == 0) return 0;
        return (int)(BufLen(b) / bf);
    }
    inline int GetLoopLengthBars() const
    {
        size_t bf = 0;
        int mb = 1;
        LayerGrid(&bf, &mb);
        return bf ? (int)(LoopWidth() / bf) : 0;
    }
    // The loop is as long as its longest level (main loop: the ISR takes
    // the new length at the top of its next block).
    KID_SMALL void RefitLoopLength()
    {
        size_t w = 0;
        for(int i = 0; i < lvl_count_; i++)
        {
            const int b = BufIdx(lvl_mem_[i]);
            if(lvl_mem_[i] == lay_overdub_ && loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
                continue; // still being recorded: it has no length yet
            const size_t l = blen_[b] != 0 ? blen_[b] : LoopWidth();
            if(l > w) w = l;
        }
        if(w > 0 && w != LoopWidth())
            want_w_ = (uint32_t)w;
    }
    // ISR: the loop's length becomes w, the playhead keeping its place in
    // the beat (every level is a power of two bars, so each one carries
    // on where it was).
    __attribute__((noinline)) void ApplyLoopWidth(size_t w)
    {
        if(w == 0 || loop_.Empty()) return;
        const double t = LoopClock();
        const double wd = (double)w;
        const double c = floor(t / wd);
        const size_t s0 = loop_start_frame_;
        loop_end_frame_ = s0 + w;
        if(loop_end_frame_ > loop_.length_frames || s0 == 0)
            loop_.length_frames = loop_end_frame_;
        loop_cycles_ = (int32_t)c;
        loop_pos_ = (double)s0 + (t - c * wd);
        if(loop_pos_ >= (double)loop_end_frame_) loop_pos_ = (double)s0;
        loop_end_beat_ = loop_bf_ > 0 ? (int)(w / loop_bf_) : 1;
        if(loop_end_beat_ < 1) loop_end_beat_ = 1;
        loop_peaks_dirty_ = true;
        mix_done_ = false;
    }
    // ISR: the first key into an armed layer. It begins at the bar line
    // before the key; the key stays where it was played.
    // controls-100 (Steve Dec 22, a layer on a 1-bar beat: "first time it
    // left a gap in the first measure"; "fix both"): a first key just
    // ahead of a bar line (a quarter beat, 150 ms at most) is that bar's
    // beat 1 played early. It begins there; the key stays where it was
    // played (the end of the bar before, over the layer's end). It began a
    // whole bar early: an empty bar, and the loop twice as long.
    __attribute__((noinline)) void BeginLayerAtKey()
    {
        const double t = LoopClock();
        const double bf = (double)(od_bf_ > 0 ? od_bf_ : 1);
        double t0 = floor(t / bf) * bf;
        double early = (double)(loop_bf_ / 4);
        if(early > (double)sr_ * .15) early = (double)sr_ * .15;
        if(t0 + bf - t <= early) t0 += bf;
        od_t0_ = t0;
        od_off_ = t - t0;
        od_key_ = od_off_;
        od_snd_ = od_off_;
        od_travel_ = 0.0;
        od_stop_at_ = -1.0;
        od_armed_ = false;
        cut_ringing_ = true; // what still rings from before isn't in it
    }
    // ISR: the layer is over. nb = the bars it covers; its length is that
    // rounded up to 1, 2, 4 or 8. A layer longer than the loop makes the
    // loop that long (the shorter ones repeat under it).
    __attribute__((noinline)) void CloseLayer(int nb)
    {
        // controls-54 (Steve Dec 14: one bell at the end of the loop rang
        // every bar; "Change it"): a new layer is never shorter than the
        // loop, only longer. What he played stays where he played it (the
        // layer is read at the loop's own clock). Shorter: blue + knob 1.
        const int wb = od_bf_ > 0 ? (int)(LoopWidth() / od_bf_) : 1;
        if(nb < wb) nb = wb;
        if(nb < 1) nb = 1;
        if(nb > od_maxbars_) nb = od_maxbars_;
        int pw = 1;
        while(pw < nb) pw *= 2;
        const size_t L = (size_t)pw * od_bf_;
        int16_t* lay = isr_overdub_mem_;
        od_done_ = true;
        if(lay == nullptr || L == 0) return;
        const int b = BufIdx(lay);
        const double ld = (double)L;
        double h = od_t0_ - floor(od_t0_ / ld) * ld;
        if(h < 0.0 || h >= ld) h = 0.0;
        bhead_[b] = (uint32_t)h;
        bfold_[b] = (uint8_t)(od_lmax_ / L);
        blen_[b] = (uint32_t)L;
        if(L > LoopWidth()) ApplyLoopWidth(L);
        loop_peaks_dirty_ = true;
    }
    // ISR, a frame of the layer being recorded: the record tap goes in
    // where the loop is, over the longest a layer can be (folded down to
    // its own length when it closes). It closes a whole bar after the
    // last key (40 ms faded into that), or at the bar he stopped it in.
    static constexpr float kLayerSoundOn = .003f; // controls-74: about -50 dB
    __attribute__((noinline)) void WriteLayerFrame(float spd, float rl, float rr)
    {
        int16_t* lay = isr_overdub_mem_;
        if(lay == nullptr || od_bf_ == 0 || od_lmax_ == 0) return;
        const double bfd = (double)od_bf_;
        const double e = od_off_ + od_travel_;
        // controls-74 (Steve Dec 15: "the sample can get truncated even
        // though it should really echo through the loop ... it doesn't
        // seem to consider the length of the sample, only when the user
        // taps keys"): a sound still playing into the layer (a held key,
        // a long sample, its echo) counts like a key, so the layer closes
        // a bar after it goes quiet, not a bar after the last press.
        // controls-100 (Steve Dec 22, "fix both"): as the first take
        // (controls-99), its bars are the bars he played keys in (a key held
        // on counts); a sound only ringing on keeps it open to the end of
        // its bar, and rings over the start. A beat's last hit rang past
        // the bar line and made a 1-bar beat a 2-bar layer.
        {
            const float al = rl < 0.f ? -rl : rl, ar = rr < 0.f ? -rr : rr;
            if((al > ar ? al : ar) > kLayerSoundOn) od_snd_ = e;
            if(od_held_) od_key_ = e;
        }
        const double xf = (double)(sr_ * .04f);
        const int kb = od_key_ > 0.0 ? (int)(od_key_ / bfd) : 0;
        int cb = kb + 2;
        const int sb = od_snd_ > 0.0 ? (int)(od_snd_ / bfd) + 1 : 1;
        if(sb > cb) cb = sb;
        if(cb > od_maxbars_ + 1) cb = od_maxbars_ + 1;
        double close_at = (double)cb * bfd;
        int nb = kb + 1;
        if(od_stop_req_ && od_stop_at_ < 0.0)
        {
            od_stop_at_ = e + xf;
            int sb = (int)floor(e / bfd + .5);
            od_stop_bars_ = sb > nb ? sb : nb;
        }
        if(od_stop_at_ >= 0.0 && od_stop_at_ < close_at)
        {
            close_at = od_stop_at_;
            nb = od_stop_bars_;
        }
        if(e >= close_at)
        {
            CloseLayer(nb);
            return;
        }
        float og = 1.f;
        const double fi = (double)(sr_ * .004f);
        if(od_travel_ < fi) og = (float)(od_travel_ / fi);
        const double rem = close_at - e;
        if(rem < xf) og *= (float)(rem / xf);
        // Where the frame just read is, over the longest a layer can be:
        // the loop's place plus whole loops (the loop divides it).
        const size_t w = LoopWidth();
        const int32_t r = w > 0 ? (int32_t)(od_lmax_ / w) : 1;
        int32_t cy = r > 0 ? loop_cycles_ % r : 0;
        if(cy < 0) cy += r;
        double q = (loop_pos_ - (double)spd) - (double)loop_start_frame_ + (double)cy * (double)w;
        const double lm = (double)od_lmax_;
        while(q < 0.0) q += lm;
        while(q >= lm) q -= lm;
        const float gn = .8f * og;
        const float vl = daisysp::fclamp(rl, -kRecTop, kRecTop) * 32767.f * gn;
        const float vr = daisysp::fclamp(rr, -kRecTop, kRecTop) * 32767.f * gn;
        const double a = spd < 0.f ? -(double)spd : (double)spd;
        if(a > .999 && a < 1.001)
        {
            const size_t p = loop_start_frame_ + (size_t)q;
            const int32_t ol = (int32_t)lay[p * 2] + (int32_t)vl;
            const int32_t orr = (int32_t)lay[p * 2 + 1] + (int32_t)vr;
            lay[p * 2] = (int16_t)daisysp::fclamp((float)ol, -32768.f, 32767.f);
            lay[p * 2 + 1] = (int16_t)daisysp::fclamp((float)orr, -32768.f, 32767.f);
        }
        else
        {
            // controls-73 (Steve Dec 15, the Quasimoto trick: "Fix it"):
            // off normal speed the playhead covers |speed| of a frame per
            // sample. Each sample is spread over the frames it covers, by
            // how much of each, so a slow pass no longer adds two samples
            // into one frame (twice as loud, and a buzz at speeds like
            // 0.75x); every frame ends up with one sample's worth, the
            // slow pass averaged (smooth) and a fast pass held.
            const double lo = spd >= 0.f ? q : q + (double)spd + 1.0;
            const double hi = lo + a;
            const int64_t L = (int64_t)od_lmax_;
            for(int64_t k = (int64_t)floor(lo); (double)k < hi; k++)
            {
                const double ov = (hi < (double)(k + 1) ? hi : (double)(k + 1))
                                - (lo > (double)k ? lo : (double)k);
                if(ov <= 0.0) continue;
                int64_t ki = k % L;
                if(ki < 0) ki += L;
                const size_t p = loop_start_frame_ + (size_t)ki;
                const float f = (float)ov;
                const int32_t ol = (int32_t)lay[p * 2] + (int32_t)lrintf(vl * f);
                const int32_t orr = (int32_t)lay[p * 2 + 1] + (int32_t)lrintf(vr * f);
                lay[p * 2] = (int16_t)daisysp::fclamp((float)ol, -32768.f, 32767.f);
                lay[p * 2 + 1] = (int16_t)daisysp::fclamp((float)orr, -32768.f, 32767.f);
            }
        }
        od_travel_ += a;
    }
    // Main loop, once the ISR has closed it: fold the recording down to
    // its length (it played meanwhile as the sum of the folds).
    KID_SMALL void FinishLayer()
    {
        loop_state_ = KidLoopState::PLAYING;
        od_stop_req_ = false;
        if(lay_overdub_ == nullptr) return;
        const int b = BufIdx(lay_overdub_);
        const size_t L = blen_[b];
        const int m = bfold_[b];
        if(L > 0 && m > 1)
        {
            // controls-57 (Steve Dec 14: "still distorting on boomy samples
            // when creating a layer on a loop"): a long ringing note runs
            // past the layer's end and folds back onto its start, where the
            // two add up. That sum was clipped flat. Now, if it would pass
            // full scale, the whole layer is turned down just enough: one
            // gain, no clipping.
            int16_t* s = lay_overdub_ + loop_start_frame_ * 2;
            int32_t pk = 0;
            for(size_t d = 0; d < L * 2; d++)
            {
                int32_t v = 0;
                for(int k = 0; k < m; k++) v += s[d + (size_t)k * L * 2];
                if(v < 0) v = -v;
                if(v > pk) pk = v;
            }
            const float g = pk > 32000 ? 32000.f / (float)pk : 1.f;
            for(size_t d = 0; d < L * 2; d++)
            {
                int32_t v = 0;
                for(int k = 0; k < m; k++) v += s[d + (size_t)k * L * 2];
                const float x = (float)v * g;
                s[d] = (int16_t)(x > 32767.f ? 32767.f : (x < -32768.f ? -32768.f : x));
            }
            for(size_t i = L * 2; i < (size_t)m * L * 2; i++)
                s[i] = 0;
        }
        bfold_[b] = 0;
        // controls-115 (Steve Dec 31, "Build 115"): it keeps its take as
        // played in the free buffer above it, for knobs 2 and 3, and plays
        // tidied (as the first loop does). In place of controls-59's
        // auto-align.
        // controls-120: as the others keep theirs, the oldest letting go first
        ShpStash();
        shp_ = 0;
        shp_mem_ = nullptr;
        const int nl = lay_on_n_ > kOnsetMax ? kOnsetMax : (int)lay_on_n_;
        int16_t* o = nullptr;
        if(L > 0 && nl > 0 && lvl_mem_[lvl_count_ - 1] == lay_overdub_ && (o = TakeSpare()) != nullptr)
        {
            memcpy(o + loop_start_frame_ * 2, lay_overdub_ + loop_start_frame_ * 2, L * 4);
            // its hits, in order round it, a chord (60 ms) once
            int n = 0;
            for(int i = 0; i < nl; i++)
            {
                const uint32_t v = (uint32_t)(lay_on_[i] % L);
                int k = n++;
                while(k > 0 && shp_on_[k - 1] > v) { shp_on_[k] = shp_on_[k - 1]; shp_snd_[k] = shp_snd_[k - 1]; k--; }
                shp_on_[k] = v;
                shp_snd_[k] = lay_snd_[i];
            }
            const uint32_t ch = (uint32_t)(sr_ * .06f);
            int m = 0;
            for(int i = 0; i < n; i++)
                if(m == 0 || shp_on_[i] >= shp_on_[m - 1] + ch) { shp_snd_[m] = shp_snd_[i]; shp_on_[m++] = shp_on_[i]; }
            shp_n_ = m;
            shp_P_ = (float)(loop_bf_ > 0 ? loop_bf_ : (size_t)(sr_ * .6f));
            sorig_[b] = o;
            shp_mem_ = lay_overdub_;
            shp_ = 2;
            pat_L_ = (uint32_t)L;
            pat_at_start_ = true; pat_help_ = .5f; pat_k2_ = 0.f; pat_swing_ = 0.f; pat_sync_ = 0.f;
            pat_dens_ = 0; pat_d3_sub_ = 0;
            PatSrc(o + loop_start_frame_ * 2, (uint32_t)L, true);
            PatStruck(pat_L_, 0.f, shp_P_, true); // knob 3's ends
            pat_dirty_ = true;
            pat_block_ = isr_blocks_ - 2;
            layer_align_count_++;
        }
        bexp_[b] = bexpl_[b] = 0;
        mix_done_ = false;
        loop_peaks_dirty_ = true;
        RefitLoopLength();
    }
    // Main loop: each shorter level written out over the loop's whole
    // length (it repeats), for what reads the buffers as one loop (the
    // mixdown, the waveform, the card). Only past each level's own
    // length, which the ISR doesn't read.
    KID_SMALL void ExpandLayers()
    {
        const size_t w = LoopWidth();
        const size_t s0 = loop_start_frame_;
        for(int i = 0; i < lvl_count_; i++)
        {
            int16_t* m = lvl_mem_[i];
            const int b = BufIdx(m);
            if(bfold_[b] > 1) continue; // not folded yet
            if(ttake_[b]) continue; // controls-78: its whole take stays
            if(m == lay_overdub_ && loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
                continue;
            const size_t L = BufLen(b);
            if(L == 0 || L >= w) continue;
            if(bexp_[b] >= w && bexpl_[b] == L) continue;
            for(size_t f = L; f < w; f += L)
            {
                const size_t n = (w - f) < L ? (w - f) : L;
                memcpy(m + (s0 + f) * 2, m + s0 * 2, n * 4);
            }
            bexp_[b] = (uint32_t)w;
            bexpl_[b] = (uint32_t)L;
        }
    }
    // ---- controls-79: a layer's start and length ----------------------------
    // Steve Dec 16 ("i think we mostly just want to change what bar it starts
    // on?", "knob3 could be length. if we run out of recording we could fill
    // with looping", "Queue it for 79"): hold blue, knob 2 moves where the
    // layer's take starts a bar at a time (wrapping round it), knob 3 sets
    // how long it plays, 1, 2 or 4 bars; past the end of the take it carries
    // on from its start. The take itself is kept whole (ttake_), so either
    // can always go back (a tap). The loop follows its longest layer.
    // (controls-78's beat brackets, with a silent cut part, are gone.)
    static constexpr size_t kTrimFadeFrames = 240; // 5 ms where the take is cut
    // The take a layer plays from: its own (once moved), else its length.
    inline size_t TakeLen(int b) const { return ttake_[b] ? ttake_[b] : BufLen(b); }
    // Window position o (0..blen_) of a moved layer: the take frame that
    // plays there (*f) and its gain (a short fade where the take is cut).
    inline float TrimMap(int b, size_t o, size_t* f) const
    {
        const size_t tk = ttake_[b], ln = blen_[b];
        const size_t R = brep_[b];
        if(R > 0)
        {
            // controls-81: knob 3's repeat. The chunk from boff_ (just
            // before the hit) plays at its own place and again every R.
            long d = ((long)o - (long)boff_[b]) % (long)R;
            if(d < 0) d += (long)R;
            *f = (tlo_[b] + boff_[b] + (size_t)d) % tk;
            float g = 1.f;
            if((size_t)d < kTrimFadeFrames) g = (float)d * (1.f / kTrimFadeFrames);
            else if((size_t)d + kTrimFadeFrames > R) g = (float)(R - (size_t)d) * (1.f / kTrimFadeFrames);
            return g;
        }
        *f = (tlo_[b] + o) % tk;
        if(ln == 0 || ln % tk == 0) return 1.f; // whole takes: no cut
        if(o < kTrimFadeFrames) return (float)o * (1.f / kTrimFadeFrames);
        if(o + kTrimFadeFrames > ln) return (float)(ln - o) * (1.f / kTrimFadeFrames);
        return 1.f;
    }
    // The layer's bar, take, start and length in frames. False if it can't
    // be moved (no such layer, the loop not in whole bars, or busy).
    KID_SMALL bool GetLayerWindow(int i, size_t* bar, size_t* take, size_t* lo, size_t* ln) const
    {
        const int b = LayerBuf(i);
        size_t br = 0;
        int mb = 1;
        LayerGrid(&br, &mb);
        if(b < 0 || loop_bf_ == 0 || br != loop_bf_ * 4 || bfold_[b] > 1) return false;
        if(lvl_mem_[i] == lay_overdub_ && loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
            return false;
        *bar = br;
        *take = TakeLen(b);
        *lo = ttake_[b] ? tlo_[b] : 0;
        *ln = BufLen(b);
        if(len_edit_b_ == b)
        {
            // controls-80: a move still dipping out (10 ms): the next click
            // goes on from where it will be, so a quick turn loses none.
            *lo = tr_take_ ? tr_lo_ : 0;
            *ln = len_edit_to_;
        }
        return *take > 0;
    }
    // controls-81: the layer's repeat (0 = dry), as it will be.
    KID_SMALL size_t LayerRep(int b) const
    {
        if(b < 0) return 0;
        return len_edit_b_ == b ? tr_rep_ : brep_[b];
    }
    // controls-81: where the layer's hit falls in its window from lo (the
    // first frame at half the take's peak), in frames; false if silent.
    KID_SMALL bool LayerHitOffset(int i, size_t lo, size_t take, size_t* h) const
    {
        const int16_t* x = lvl_mem_[i] + loop_start_frame_ * 2;
        int pk = 0;
        for(size_t o = 0; o < take; o += 4)
        {
            const size_t f = (lo + o) % take;
            const int v = abs((int)x[f * 2]) + abs((int)x[f * 2 + 1]);
            if(v > pk) pk = v;
        }
        if(pk < 66) return false; // silent (under -60 dBFS)
        for(size_t o = 0; o < take; o += 4)
        {
            const size_t f = (lo + o) % take;
            if((abs((int)x[f * 2]) + abs((int)x[f * 2 + 1])) * 2 >= pk) { *h = o; return true; }
        }
        return false;
    }
    // controls-81: where a repeat of R frames starts in the window from lo:
    // a moment (25 ms, at most an eighth of R) before the hit, so the hit
    // keeps its place and its attack is whole; each copy runs on to just
    // before the next hit.
    KID_SMALL size_t RepAnchor(int i, size_t lo, size_t take, size_t R) const
    {
        size_t h = 0;
        if(R == 0 || take == 0 || !LayerHitOffset(i, lo, take, &h)) return 0;
        size_t lead = (size_t)(sr_ * .025f);
        if(lead > R / 8) lead = R / 8;
        return (h + take - lead) % take;
    }
    KID_SMALL bool SetLayerWindow(int i, size_t lo, size_t ln) { return SetLayerWindow(i, lo, ln, LayerRep(LayerBuf(i))); }
    KID_SMALL bool SetLayerWindow(int i, size_t lo, size_t ln, size_t rep)
    {
        size_t bar = 0, take = 0, olo = 0, oln = 0;
        const int b = LayerBuf(i);
        // Locked, unless only by this layer's own move still dipping out.
        const bool locked = len_edit_b_ == b
            ? ((store_active_ && lay_store_) || reopen_active_ || reopen_request_slot_ >= 0
               || bake_kind_ == BakeKind::LOOP || mix_job_ || drop_mem_ != nullptr || want_w_ != 0)
            : LoopLocked();
        if(locked || !GetLayerWindow(i, &bar, &take, &olo, &oln)) return false;
        if(prend_b_ == b && prend_done_) return false; // its pitch is swapping in
        if(lo == olo && ln == oln && rep == LayerRep(b)) return true;
        const size_t off = rep ? RepAnchor(i, lo, take, rep) : 0;
        len_edit_b_ = b;
        len_edit_to_ = (uint32_t)ln;
        tr_take_ = (lo == 0 && ln == take && rep == 0) ? 0u : (uint32_t)take;
        tr_lo_ = (uint32_t)lo;
        tr_hi_ = (uint32_t)take;
        tr_rep_ = (uint32_t)rep;
        tr_off_ = (uint32_t)off;
        bmute_[b] = 1; // PollLayerEdit does it once it's silent (10 ms)
        return true;
    }
    // Knob 2: the start a beat on (dir > 0) or back, round the take.
    // controls-80 (Steve Dec 17, placing a single drum hit against a rap
    // layer: "i also like moving to beats btw"): a beat, not a bar, so a
    // hit can land on any beat; it stays on the grid.
    KID_SMALL bool MoveLayerStart(int i, int dir, float* share = nullptr)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        const size_t beat = bar / 4;
        const size_t rp = LayerRep(LayerBuf(i));
        if(beat == 0 || bar % 4 != 0 || take <= beat || (rp > 0 && rp <= beat)) return false;
        lo = (lo + take + (dir > 0 ? beat : take - beat)) % take;
        lo -= lo % beat;
        // A repeating layer keeps its hit inside every copy: nothing drops out.
        if(share != nullptr) *share = rp ? 1.f : LayerWindowShare(i, lo, ln);
        return SetLayerWindow(i, lo, ln);
    }
    // controls-80 (Steve Dec 17: "at least flash amber if sample has moved
    // off the loop"): how much of the take's sound the window from lo, ln
    // frames long, plays: its energy there over the whole take's (0..1).
    // 1 when the window holds the whole take (it repeats past its end), or
    // when the take is near silent. Every 4th frame, so a 4-bar take is a
    // ms or two of reading, once a click.
    KID_SMALL float LayerWindowShare(int i, size_t lo, size_t ln) const
    {
        const int b = LayerBuf(i);
        if(b < 0) return 1.f;
        const size_t take = TakeLen(b);
        if(take == 0 || ln >= take) return 1.f;
        const int16_t* x = lvl_mem_[i] + loop_start_frame_ * 2;
        double all = 0, in = 0;
        for(size_t f = 0; f < take; f += 4)
        {
            const double v = (double)x[f * 2] + (double)x[f * 2 + 1];
            const double e = v * v;
            all += e;
            // Inside the window: from lo, round the take, for ln frames.
            if((f + take - lo) % take < ln) in += e;
        }
        // Near silent take (under -60 dBFS on average): nothing to lose.
        if(all < (double)(take / 4) * 4.0 * 32.8 * 32.8) return 1.f;
        return (float)(in / all);
    }
    KID_SMALL float GetLayerShare(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return 1.f;
        return LayerWindowShare(i, lo, ln);
    }
    // Knob 3: the length up (dir > 0) or down through 1, 2 and 4 bars.
    KID_SMALL bool StepLayerLength(int i, int dir)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        size_t mbf = 0;
        int mb = 1;
        LayerGrid(&mbf, &mb);
        const int nb = (int)(ln / bar);
        int to = 0;
        if(dir > 0) to = nb < 2 ? 2 : (nb < 4 ? 4 : 0);
        else to = nb > 2 ? 2 : (nb > 1 ? 1 : 0);
        if(to == 0 || to > mb || (size_t)to * bar > kKidLoopFrames - loop_start_frame_) return false;
        return SetLayerWindow(i, lo, (size_t)to * bar);
    }
    // controls-81 (Steve Dec 17: "for a single hit, knob 2 should say what
    // beat it comes in on, and knob3 should how it repeats. initially it's
    // dry so it doesn't repeat, but as you turn it, repeat on each bar,
    // beat, etc"): knob 3 steps the layer from dry (as recorded) through
    // repeating every 4 bars, 2 bars, bar, half bar and beat, keeping only
    // the ones shorter than the layer. Right = more often.

    KID_SMALL int LayerRepSteps(size_t bar, size_t take, size_t ln, size_t* r) const
    {
        const size_t beat = bar / 4, top = ln < take ? ln : take;
        int n = 0;
        if(beat == 0 || bar % 4 != 0) return 0;
        static const uint8_t kRepBeats[5] = {16, 8, 4, 2, 1};
        for(int k = 0; k < 5; k++)
            if(beat * (size_t)kRepBeats[k] < top) r[n++] = beat * (size_t)kRepBeats[k];
        return n;
    }
    KID_SMALL bool StepLayerRepeat(int i, int dir)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        size_t r[5] = {};
        const int n = LayerRepSteps(bar, take, ln, r);
        const size_t cur = LayerRep(LayerBuf(i));
        int at = 0; // 0 = dry, k = r[k - 1]
        for(int k = 0; k < n; k++)
            if(r[k] == cur) at = k + 1;
        at += dir > 0 ? 1 : -1;
        if(at < 0 || at > n) return false;
        return SetLayerWindow(i, lo, ln, at == 0 ? 0 : r[at - 1]);
    }
    KID_SMALL bool CanStepLayerRepeat(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        size_t r[5] = {};
        return LayerRepSteps(bar, take, ln, r) > 0;
    }
    KID_SMALL bool ResetLayerRepeat(int i)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        return SetLayerWindow(i, lo, ln, 0);
    }
    // For tests: the repeat in beats (0 = dry, -1 = can't).
    KID_SMALL int GetLayerRepBeats(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln) || bar < 4) return -1;
        return (int)(LayerRep(LayerBuf(i)) / (bar / 4));
    }
    // controls-81 (Steve Dec 17: "rule: if not active, they should be
    // dark"): whether knob 2 / knob 3 can move this layer at all (its
    // lights go dark when not).
    // controls-81 (Steve Dec 17: "i can't hear anything moving around";
    // "Add the jump to 81"): knob 2 under blue moved layer i: the loop
    // jumps to a beat before its hit (the first frame at half the window's
    // peak), in the pass now playing, so the hit is heard landing at once
    // against the other layers. Backwards: a beat after it. The ISR dips
    // the loop out for 5 ms around the jump, so it never clicks.
    KID_SMALL bool CueLayerHit(int i)
    {
        if(loop_state_ != KidLoopState::PLAYING || loop_pause_pending_ || jump_to_ >= 0) return false;
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln) || take == 0 || ln == 0) return false;
        const size_t wid = LoopWidth(), beat = bar / 4;
        if(wid == 0 || beat == 0) return false;
        const int16_t* x = lvl_mem_[i] + loop_start_frame_ * 2;
        const size_t n = ln < wid ? ln : wid;
        int pk = 0;
        for(size_t o = 0; o < n; o += 4)
        {
            const size_t f = (lo + o) % take;
            const int v = abs((int)x[f * 2]) + abs((int)x[f * 2 + 1]);
            if(v > pk) pk = v;
        }
        if(pk < 66) return false; // silent (under -60 dBFS)
        size_t hit = 0;
        for(size_t o = 0; o < n; o += 4)
        {
            const size_t f = (lo + o) % take;
            if((abs((int)x[f * 2]) + abs((int)x[f * 2 + 1])) * 2 >= pk) { hit = o; break; }
        }
        // The repeat of the layer that plays in this pass of the loop.
        const size_t cur = loop_pos_ > (double)loop_start_frame_ ? (size_t)(loop_pos_ - (double)loop_start_frame_) % wid : 0;
        size_t at = (cur / n) * n + hit;
        if(at >= wid) at = hit;
        const bool rev = GetLoopReverse();
        at = rev ? (at + beat) % wid : (at + wid - beat % wid) % wid;
        jump_to_ = (int32_t)(loop_start_frame_ + at);
        hit_jumps_++;
        return true;
    }
    inline uint32_t HitJumps() const { return hit_jumps_; }
    KID_SMALL bool CanMoveLayerStart(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        const size_t beat = bar / 4;
        const size_t rp = LayerRep(LayerBuf(i));
        // Repeating every beat: no beat to move it to (knob 2 dark).
        return beat > 0 && bar % 4 == 0 && take > beat && !(rp > 0 && rp <= beat);
    }
    KID_SMALL bool CanStepLayerLength(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        size_t mbf = 0;
        int mb = 1;
        LayerGrid(&mbf, &mb);
        const int nb = (int)(ln / bar);
        const int up = nb < 2 ? 2 : (nb < 4 ? 4 : 0);
        const int dn = nb > 2 ? 2 : (nb > 1 ? 1 : 0);
        auto fits = [&](int to) { return to != 0 && to <= mb && (size_t)to * bar <= kKidLoopFrames - loop_start_frame_; };
        return fits(up) || fits(dn);
    }
    KID_SMALL bool ResetLayerStart(int i)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        return SetLayerWindow(i, 0, ln);
    }
    KID_SMALL bool ResetLayerLength(int i)
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return false;
        return SetLayerWindow(i, lo, take);
    }
    // For tests and the lights: start bar and length in bars (-1: can't).
    KID_SMALL int GetLayerStartBar(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return -1;
        return (int)(lo / bar);
    }
    KID_SMALL int GetLayerStartBeat(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln) || bar < 4) return -1;
        return (int)(lo / (bar / 4));
    }
    KID_SMALL int GetLayerLenBars(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return -1;
        return (int)(ln / bar);
    }
    KID_SMALL int GetLayerTakeBars(int i) const
    {
        size_t bar = 0, take = 0, lo = 0, ln = 0;
        if(!GetLayerWindow(i, &bar, &take, &lo, &ln)) return -1;
        return (int)(take / bar);
    }

    // ---- controls-79: a layer's pitch, its length kept ---------------------
    // Steve Dec 16 ("now i'm interested in real pitch shift", "let's try it
    // on the layers under blue press and i'll see how i like it"): hold
    // blue, knob 1 moves the layer a semitone a click, up to an octave each
    // way, without changing its length or where its notes fall. The take
    // stays as recorded (dry); the shift is a setting. It plays as grains of
    // the take (~11 ms), each read at the new speed and crossfaded with the
    // one before. Where each grain starts is worked out once, when the knob
    // settles, so that it carries on from the last one (WSOLA): a small
    // table per layer, nothing rendered, so it costs no audio memory. Until
    // the table is ready the layer plays as before; then it dips out and back
    // (10 ms each way) with the new pitch.
    static constexpr int kShiftMaxGrains = 1200; // 12 s of take at ~10 ms
    static constexpr int kShiftMax = 12;          // semitones each way
    static constexpr uint32_t kShiftSettleMs = 250;
    static constexpr int kShiftScratch = 1024 + 256;
    void SetShiftMem(int16_t* m) { pdel_mem_ = m; }
    inline int16_t* ShiftTable(int b) const { return pdel_mem_ + (size_t)b * kShiftMaxGrains; }
    inline int16_t* ShiftScratch() const { return pdel_mem_ + (size_t)(kKidLoopLevels + 1) * kShiftMaxGrains; }
    KID_SMALL int GetLayerShift(int i) const
    {
        const int b = LayerBuf(i);
        return b < 0 ? 0 : pwant_[b];
    }
    // True once the layer plays at the pitch asked for.
    KID_SMALL bool LayerShiftReady(int i) const
    {
        const int b = LayerBuf(i);
        return b < 0 || (pshift_[b] == pwant_[b] && (pshift_[b] == 0 || ptake_[b] == TakeLen(b)));
    }
    KID_SMALL bool SetLayerShift(int i, int s)
    {
        const int b = LayerBuf(i);
        if(b < 0 || pdel_mem_ == nullptr || s < -kShiftMax || s > kShiftMax) return false;
        if(lvl_mem_[i] == lay_overdub_ && loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
            return false;
        pwant_[b] = (int8_t)s;
        pwant_ms_ = daisy::System::GetNow();
        return true;
    }
    // ISR: a shifted layer's frame at take position t (0..take).
    inline void ShiftRead(const int16_t* x, int b, float t, float* ol, float* orr) const
    {
        const float T = (float)ptake_[b];
        const float H = phop_[b], r = prate_[b];
        const int K = pgrains_[b];
        const int16_t* d = ShiftTable(b);
        int k = (int)(t / H);
        if(k >= K) k = K - 1;
        if(k < 0) k = 0;
        const float lt = t - (float)k * H;
        const int kp = k > 0 ? k - 1 : K - 1;
        float a = (float)k * H + (float)d[k] + lt * r;
        float c = (float)kp * H + (float)d[kp] + (lt + H) * r;
        while(a >= T) a -= T;
        while(a < 0.f) a += T;
        while(c >= T) c -= T;
        while(c < 0.f) c += T;
        const size_t tk = ptake_[b];
        size_t ia = (size_t)a, ic = (size_t)c;
        if(ia >= tk) ia = tk - 1;
        if(ic >= tk) ic = tk - 1;
        const size_t ja = ia + 1 < tk ? ia + 1 : 0, jc = ic + 1 < tk ? ic + 1 : 0;
        const float fa = a - (float)ia, fc = c - (float)ic;
        float u = lt / H;
        if(u > 1.f) u = 1.f;
        const float w = u * u * (3.f - 2.f * u); // the new grain fades in
        const float wa0 = w * (1.f - fa), wa1 = w * fa;
        const float wc0 = (1.f - w) * (1.f - fc), wc1 = (1.f - w) * fc;
        *ol = (float)x[ia * 2] * wa0 + (float)x[ja * 2] * wa1 + (float)x[ic * 2] * wc0 + (float)x[jc * 2] * wc1;
        *orr = (float)x[ia * 2 + 1] * wa0 + (float)x[ja * 2 + 1] * wa1 + (float)x[ic * 2 + 1] * wc0
               + (float)x[jc * 2 + 1] * wc1;
    }
    inline bool ShiftOn(int b) const
    {
        return pshift_[b] != 0 && ptake_[b] != 0 && ptake_[b] == TakeLen(b);
    }
    KID_SMALL bool BufIsLevel(int b) const
    {
        for(int i = 0; i < lvl_count_; i++)
            if(BufIdx(lvl_mem_[i]) == b) return true;
        return false;
    }
    // Main loop: a mono copy of take frames [from, from + n), round it.
    KID_SMALL void ShiftMono(const int16_t* x, size_t T, long from, int n, int16_t* out) const
    {
        long p = from % (long)T;
        if(p < 0) p += (long)T;
        for(int j = 0; j < n; j++)
        {
            out[j] = (int16_t)(((int)x[p * 2] + (int)x[p * 2 + 1]) >> 1);
            if(++p >= (long)T) p = 0;
        }
    }
    // Main loop: the next few grains' starts (WSOLA: each one where it best
    // carries on from the last, within half a grain of its own place).
    KID_SMALL void ShiftGrains(int n)
    {
        const int b = prend_b_;
        const int16_t* x = lvl_mem_[0];
        for(int i = 0; i < lvl_count_; i++)
            if(BufIdx(lvl_mem_[i]) == b) x = lvl_mem_[i];
        x += loop_start_frame_ * 2;
        const size_t T = prend_take_;
        const float H = prend_H_, r = prend_r_;
        int16_t* sc = ShiftScratch();
        const int N = 256;
        int D = (int)(H * .5f);
        if(D > 384) D = 384;
        D &= ~3;
        for(int c = 0; c < n && prend_k_ < prend_K_; c++, prend_k_++)
        {
            const int k = prend_k_;
            if(k == 0 || D < 4)
            {
                sc[k] = 0;
                continue;
            }
            const float sprev = (float)(k - 1) * H + (float)sc[k - 1];
            const long t0 = (long)(sprev + H * r);
            const long nom = (long)((float)k * H);
            ShiftMono(x, T, t0, N, shift_a_);
            ShiftMono(x, T, nom - D, 2 * D + N, shift_c_);
            int bd = 0;
            float best = -1e30f;
            for(int dd = -D; dd <= D; dd += 4) // coarse, a quarter of the points
            {
                const int16_t* cc = shift_c_ + (dd + D);
                float xy = 0.f, yy = 1.f;
                for(int j = 0; j < N; j += 4)
                {
                    const float cv = (float)cc[j];
                    xy += (float)shift_a_[j] * cv;
                    yy += cv * cv;
                }
                const float s = xy / sqrtf(yy);
                if(s > best) { best = s; bd = dd; }
            }
            const int lo = bd - 3 < -D ? -D : bd - 3, hi = bd + 3 > D ? D : bd + 3;
            best = -1e30f;
            int fd = bd;
            for(int dd = lo; dd <= hi; dd++) // then every point near it
            {
                const int16_t* cc = shift_c_ + (dd + D);
                float xy = 0.f, yy = 1.f;
                for(int j = 0; j < N; j++)
                {
                    const float cv = (float)cc[j];
                    xy += (float)shift_a_[j] * cv;
                    yy += cv * cv;
                }
                const float s = xy / sqrtf(yy);
                if(s > best) { best = s; fd = dd; }
            }
            sc[k] = (int16_t)fd;
        }
        if(prend_k_ >= prend_K_) prend_done_ = true;
    }
    // Main loop: work out and swap in the pitch a layer was asked for.
    KID_SMALL void PollShift()
    {
        if(pdel_mem_ == nullptr) return;
        if(prend_b_ >= 0)
        {
            const int b = prend_b_;
            if(!BufIsLevel(b) || pwant_[b] != prend_s_ || TakeLen(b) != prend_take_ || bfold_[b] > 1)
            {
                if(bmute_[b] && len_edit_b_ != b) bmute_[b] = 0;
                prend_b_ = -1; // asked again: start over
                return;
            }
            if(!prend_done_)
            {
                ShiftGrains(24);
                return;
            }
            if(len_edit_b_ >= 0 || mix_job_ || (store_active_ && lay_store_)) return;
            if(!bmute_[b])
            {
                bmute_[b] = 1;
                return;
            }
            if(bend_dip_[b] > 0.f && isr_count_ > 0 && IsLoopPlaying())
            {
                for(int k = 0; k < isr_count_; k++)
                    if(isr_bi_[k] == b) return; // still dipping out
            }
            if(prend_s_ != 0)
            {
                memcpy(ShiftTable(b), ShiftScratch(), (size_t)prend_K_ * sizeof(int16_t));
                pgrains_[b] = (uint16_t)prend_K_;
                phop_[b] = prend_H_;
                prate_[b] = prend_r_;
                ptake_[b] = (uint32_t)prend_take_;
            }
            else
                ptake_[b] = 0;
            pshift_[b] = prend_s_;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            bmute_[b] = 0;
            prend_b_ = -1;
            mix_done_ = false;
            return;
        }
        if((uint32_t)(daisy::System::GetNow() - pwant_ms_) < kShiftSettleMs) return;
        for(int i = 0; i < lvl_count_; i++)
        {
            const int b = BufIdx(lvl_mem_[i]);
            if(bfold_[b] > 1 || len_edit_b_ == b) continue;
            if(lvl_mem_[i] == lay_overdub_ && loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
                continue;
            const size_t T = TakeLen(b);
            if(pwant_[b] == pshift_[b] && (pshift_[b] == 0 || ptake_[b] == T)) continue;
            prend_b_ = b;
            prend_s_ = pwant_[b];
            prend_take_ = T;
            prend_k_ = 0;
            prend_done_ = false;
            if(T < 2048) pwant_[b] = prend_s_ = 0; // too short to have grains
            if(prend_s_ == 0)
            {
                prend_K_ = 0;
                prend_done_ = true;
                return;
            }
            int K = (int)((T + 256) / 512);
            if(K > kShiftMaxGrains) K = kShiftMaxGrains;
            if(K < 2) K = 2;
            prend_K_ = K;
            prend_H_ = (float)T / (float)K;
            prend_r_ = powf(2.f, (float)prend_s_ / 12.f);
            return;
        }
    }
    void ClearBufShift(int b)
    {
        pshift_[b] = pwant_[b] = 0;
        ptake_[b] = 0;
        if(prend_b_ == b) prend_b_ = -1;
    }
    KID_SMALL void PollLayerEdit()
    {
        if(len_edit_b_ < 0) return;
        const int b = len_edit_b_;
        if(bend_dip_[b] > 0.f && bmute_[b] && isr_count_ > 0)
        {
            bool playing = false;
            for(int k = 0; k < isr_count_; k++)
                if(isr_bi_[k] == b) playing = true;
            if(playing && IsLoopPlaying()) return; // still dipping out
        }
        blen_[b] = len_edit_to_;
        ttake_[b] = tr_take_;
        tlo_[b] = tr_lo_;
        thi_[b] = tr_hi_;
        brep_[b] = tr_rep_;
        boff_[b] = tr_off_;
        bexp_[b] = bexpl_[b] = 0;
        len_edit_b_ = -1;
        bmute_[b] = 0;
        mix_done_ = false;
        loop_changed_ = true;
        loop_peaks_dirty_ = true;
        RefitLoopLength();
    }
    // A layer closing, folding, being shortened, or the loop changing
    // length: the looper waits for it.
    KID_SMALL bool LayerSettling() const
    {
        if(want_w_ != 0 || len_edit_b_ >= 0) return true;
        for(int i = 0; i <= kKidLoopLevels; i++)
            if(bfold_[i] > 1) return true;
        return false;
    }
    void ToggleLoopPlay()
    {
        if(loop_.Empty()) return;
        if(loop_state_ == KidLoopState::ARMED)
            return; // no loop to play yet
        if(loop_state_ == KidLoopState::RECORDING)
            return; // controls-49: the first take closes itself at the bar count
        if(loop_state_ == KidLoopState::OVERDUBBING)
        {
            StopOverdub();
            return;
        }
        if(loop_state_ == KidLoopState::PLAYING)
        {
            if(loop_pause_pending_)
            {
                // Pressed again mid-wind-down: cancel, wind back up.
                loop_pause_pending_ = false;
                loop_speed_target_ = 1.f;
            }
            else
            {
                // Tape wind-down: ramp the speed to 0 (~0.5 s); the audio
                // path flips the state to PAUSED once the ramp reaches 0.
                loop_speed_target_ = 0.f;
                loop_pause_pending_ = true;
            }
        }
        else if(loop_state_ == KidLoopState::PAUSED)
        {
            // Tape wind-up: resume playing and ramp the speed back to 1.
            loop_state_ = KidLoopState::PLAYING;
            loop_speed_target_ = 1.f;
        }
    }
    // ---- loop layers (hold blue + turn the big knob) ----
    inline int  GetLoopLayerCount() const { return lvl_count_; } // levels kept (first loop + layers)
    inline int  GetLoopLayersOn() const   { return lvl_on_; }    // layers heard, 0 = silent
    inline bool IsLoopSilent() const      { return lvl_count_ > 0 && lvl_on_ == 0; }
    inline bool GetLoopLayerOn(int i) const { return i >= 0 && i < lvl_count_ && (lay_mask_ & (1u << i)); }
    // The gain layer i plays at now (0 = off), for the layer keys.
    // controls-35 (Dec 5, Steve): one layer's own volume, 0..2 (knob 6,
    // pressed, with the layer picked by a long press under yellow).
    float GetLayerVol(int i) const { return (i >= 0 && i < lvl_count_) ? LvlVol(i) : 1.f; }
    // ---- controls-45: one layer's bend (Steve's plan, Dec 10) ----
    // A layer can play at its own speed against the loop: turned freely
    // while the purple knob is pressed, then snapped on the let go to
    // exactly 0.5x, 1x or 2x, forward or backwards ("only exact"), so it
    // always lines up with the loop again.
    int LayerBuf(int i) const { return (i >= 0 && i < lvl_count_) ? BufIdx(lvl_mem_[i]) : -1; }
    float GetLayerBend(int i) const
    {
        const int b = LayerBuf(i);
        return b < 0 ? 1.f : bend_want_[b];
    }
    bool LayerBent(int i) const { return GetLayerBend(i) != 1.f; }
    KID_SMALL void SetLayerBend(int i, float r)
    {
        const int b = LayerBuf(i);
        if(b < 0 || LoopLocked() || bend_snap_[b]) return;
        const float m = daisysp::fclamp(fabsf(r), kSpeedMin, 2.f);
        bend_want_[b] = r < 0.f ? -m : m;
        loop_changed_ = true;
    }
    // The exact speed nearest the bend: 0.5x, 1x or 2x, same direction.
    static float SnapBend(float r)
    {
        const float e = daisysp::fclamp(roundf(log2f(fmaxf(fabsf(r), 1e-3f))), -1.f, 1.f);
        const float m = e < 0.f ? .5f : (e > 0.f ? 2.f : 1.f);
        return r < 0.f ? -m : m;
    }
    void SnapLayerBend(int i) { BendTo(i, SnapBend(GetLayerBend(i))); }
    void SnapLayerBendTo(int i, float r) { BendTo(i, SnapBend(r)); }
    void ResetLayerBend(int i) { BendTo(i, 1.f); }
    KID_SMALL void ResetAllBends()
    {
        for(int i = 0; i < lvl_count_; i++)
            if(LayerBent(i)) ResetLayerBend(i);
    }
    // Where the layer is in its own pass, 0..1 (the loop's place when it
    // isn't bent): the purple knob's lights.
    KID_SMALL float GetLayerPosition(int i) const
    {
        const int b = LayerBuf(i);
        if(b < 0 || loop_end_frame_ <= loop_start_frame_
           || (bend_rate_[b] == 1.f && bend_off_[b] == 0.0))
            return GetLoopPosition();
        const double w = (double)(loop_end_frame_ - loop_start_frame_);
        double p = LoopClock() * (double)bend_rate_[b] + bend_off_[b];
        p -= floor(p / w) * w;
        return daisysp::fclamp((float)(p / w), 0.f, 1.f);
    }
    // controls-78: the purple knob's beat. Where the loop (or a layer, on its
    // own clock) is in its beat, 0..1 from the beat's start in the way it
    // plays, whether that beat is the loop's first, and whether it plays
    // backwards. False when the loop isn't playing.
    KID_SMALL bool GetPurpleBeat(int layer, float* ph, bool* first, bool* rev) const
    {
        if((loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::OVERDUBBING)
           || loop_bf_ == 0 || loop_end_frame_ <= loop_start_frame_)
            return false;
        const double w = (double)(loop_end_frame_ - loop_start_frame_);
        const double beats = (double)(layer >= 0 ? GetLayerPosition(layer) : GetLoopPosition())
                             * w / (double)loop_bf_;
        const uint32_t bi = (uint32_t)beats;
        float f = (float)(beats - (double)bi);
        bool r = loop_reverse_;
        if(layer >= 0 && GetLayerBend(layer) < 0.f) r = !r;
        *rev = r;
        *ph = r ? 1.f - f : f;
        *first = bi == 0;
        return true;
    }
    // How loud the layer is playing right now, 0..1 (its key's light). The
    // ISR keeps each layer's peak; each read lets it fall back.
    float GetLayerLevel(int i)
    {
        const int b = LayerBuf(i);
        if(b < 0) return 0.f;
        const float v = buf_peak_[b];
        buf_peak_[b] = v * .8f;
        return daisysp::fclamp(v * (1.f / 32768.f), 0.f, 1.f);
    }
    // controls-78: how loud a key's sound is playing right now, 0..1 (its
    // light while it plays). The ISR keeps each key's peak; a read lets it
    // fall back.
    float GetSlotLevel(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return 0.f;
        const float v = slot_peak_[slot];
        slot_peak_[slot] = v * .8f;
        return daisysp::fclamp(v, 0.f, 1.f);
    }
    KID_SMALL void BendTo(int i, float r)
    {
        const int b = LayerBuf(i);
        if(b < 0 || LoopLocked()) return;
        bend_want_[b] = r;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        bend_snap_[b] = 1; // the ISR dips it out, locks it at r, dips it back
        loop_changed_ = true;
    }
    void SetLayerVol(int i, float v)
    {
        if(i < 0 || i >= lvl_count_ || LoopLocked()) return;
        LvlVol(i) = daisysp::fclamp(v, 0.f, kLayerVolMax);
        loop_changed_ = true;
        PostLayerPlan();
        loop_peaks_dirty_ = true;
    }
    // controls-48 (Steve Dec 13: "what of a layer is decaying and you want
    // to bring it back?"): knob 6 sets a picked layer's level as heard,
    // 0 to full (0 dB, never more). controls-99 (Steve Dec 21: "if you have a
    // quiet layer, it's hard to make it louder after the fact"; "yes that
    // works" to boost past full): up to kLayerMixMax (+12 dB), the output
    // limiter catching the peaks. Its own volume is that over its age
    // step, so it still steps down as newer layers come, and drops out in
    // its turn.
    float GetLayerMix(int i) const
    {
        if(i < 0 || i >= lvl_count_) return 0.f;
        return std::min(kLayerMixMax, LoopAgeGain(lvl_count_ - 1 - i) * LvlVol(i));
    }
    void SetLayerMix(int i, float lvl)
    {
        if(i < 0 || i >= lvl_count_) return;
        SetLayerVol(i, daisysp::fclamp(lvl, 0.f, kLayerMixMax) / LoopAgeGain(lvl_count_ - 1 - i));
    }
    float GetLoopLayerGain(int i) const
    {
        if(i < 0 || i >= lvl_count_) return 0.f;
        float g[kKidLoopLevels];
        LayerTargets(g);
        return g[i];
    }
    // Hold blue + tap a layer's key (controls-23): turn that one layer
    // off or back on, any layer, oldest first from the left. A layer
    // being recorded is finished first. Returns true if it changed.
    bool ToggleLoopLayer(int i)
    {
        if(i < 0 || i >= lvl_count_ || loop_.Empty()) return false;
        if(loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::PAUSED
           && loop_state_ != KidLoopState::OVERDUBBING)
            return false;
        if(loop_state_ == KidLoopState::OVERDUBBING)
            StopOverdub();
        SetLayerMask((uint16_t)(lay_mask_ ^ (1u << i)));
        return true;
    }
    // Tests (the old big-knob peel): the first `on` layers on, the rest off.
    bool StepLoopLayers(int delta)
    {
        if(lvl_count_ == 0 || loop_.Empty()) return false;
        if(loop_state_ != KidLoopState::PLAYING && loop_state_ != KidLoopState::PAUSED
           && loop_state_ != KidLoopState::OVERDUBBING)
            return false;
        if(loop_state_ == KidLoopState::OVERDUBBING)
            StopOverdub();
        int on = lvl_on_ + delta;
        if(on < 0) on = 0;
        if(on > lvl_count_) on = lvl_count_;
        if(on == lvl_on_) return false;
        SetLayerMask((uint16_t)((1u << on) - 1u));
        return true;
    }
    void SetLayerMask(uint16_t m)
    {
        lay_mask_ = m;
        int on = 0;
        for(int i = 0; i < lvl_count_; i++) if(m & (1u << i)) on++;
        lvl_on_ = on;
        PostLayerPlan(); // the ISR fades each layer in or out over 10 ms
        loop_peaks_dirty_ = true;
    }
    // Tests: a level's buffer.
    inline const int16_t* GetLoopLevelMem(int i) const { return (i >= 0 && i < kKidLoopLevels) ? lvl_mem_[i] : nullptr; }
    void ClearLoop()
    {
        loop_state_ = KidLoopState::EMPTY; fold_w_ = 0;
        loop_.Clear();
        ResetLoopLevels();
        loop_pos_ = 0.f;
        loop_start_frame_ = 0;
        loop_end_frame_ = 0;
        loop_start_beat_ = 0;
        loop_end_beat_ = 0;
        close_pending_ = false;
        loop_scrub_ = 0.f;
        loop_scrub_turns_ = 0.f;
    }
    // ---- long takes and the song (controls-38, Dec 5, Steve: "I like
    // that") ----------------------------------------------------------------
    // Both write a WAV to the card from the main loop, out of a 4 s ring
    // the audio ISR fills (a take keeps its first 7 s in temp_ and spills
    // only what comes after; the song writes all of itself, and its first
    // 7 s also go to the pre-roll buffer for CHOMPI's preview). When the
    // file is done it becomes kid_tk.wav and lands on CHOMPI, which plays
    // it streamed. A take that ends by 7 s stays a plain RAM take.
    inline void SetLongMem(int16_t* ring, int16_t* scratch)
    {
        lt_ring_ = ring;
        lt_scratch_ = scratch;
    }
    inline bool TempLong() const { return temp_long_ && temp_.gen == temp_long_gen_; }
    static bool MetaLong(const KidSlotMeta& m)
    {
        return m.source == KidSlotSource::MIC && m.file_frames > 0;
    }
    inline bool SlotLong(int slot) const
    {
        return slot >= 0 && slot < (int)kKidNumSlots && MetaLong(slot_meta_[slot]);
    }
    // Seconds of CHOMPI's sound (the whole long take, not the preview).
    inline float TempTotalSeconds() const
    {
        return (TempLong() ? (float)temp_meta_.file_frames : (float)temp_.Length()) / sr_;
    }
    // The song (yellow held 1 s): the CHOMPI's whole output, no mic.
    KID_SMALL bool StartSong()
    {
        if(lt_ring_ == nullptr || preroll_.mem == nullptr || lt_mode_ != 0
           || recording_ || prerolling_ || hf_armed_)
            return false;
        MipDropAll(); // controls-104: the song's preview goes where the copies were
        LtReset();
        preroll_.Clear();
        lt_base_ = 0;
        lt_max_ = kKidSongFrames;
        rec_env_ = 0.f;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        lt_mode_ = 2;
        return true;
    }
    inline void StopSong() { if(lt_mode_ == 2) lt_end_ = true; }
    inline bool IsSongRecording() const { return lt_mode_ == 2 && !lt_end_; }
    inline bool IsSongBusy() const { return lt_mode_ == 2; }
    inline float SongSeconds() const { return lt_mode_ == 2 ? (float)lt_w_ / sr_ : 0.f; }
    inline uint32_t SongLandedCount() const { return song_landed_; }
    // Main loop: write what the ISR has put in the ring; when the take
    // or the song has ended and all of it is on the card, land it.
    KID_SMALL void PollLong()
    {
        // controls-63: a failure's log line waits until the card takes it
        // (a try every half second, for ten seconds).
        if(lt_log_tries_ > 0 && (int32_t)(daisy::System::GetNow() - lt_log_at_) >= 0)
        {
            lt_log_tries_ = AppendLog(lt_log_, true) ? 0 : lt_log_tries_ - 1;
            lt_log_at_ = daisy::System::GetNow() + 500;
        }
        const uint8_t mode = lt_mode_;
        if(mode == 0 || (mode == 1 && !lt_spill_ && !lt_end_))
            return;
        UINT bw = 0;
        // controls-63: after a write error, try again from the last sync
        // every 50 ms, three times, before giving up.
        if(lt_broken_)
        {
            if((int32_t)(daisy::System::GetNow() - lt_retry_at_) < 0)
                return;
            // controls-75: the card's own error and step go in the log
            // (code 7 used to be this code's "ring moved on", which hid
            // it), and three tries in a row without a sync is the end.
            if(lt_retries_ >= 3 || lt_w_ - lt_sync_r_ >= kKidLongRingFrames)
                return LtFail(lt_err_step_, lt_err_code_, 0);
            const FRESULT rr = LtRecover();
            if(rr == FR_OK)
            {
                lt_broken_ = false;
                char line[64];
                snprintf(line, sizeof(line), "%s: %s error, code %d, retried\r\n",
                         mode == 2 ? "song" : "long take", lt_err_step_, (int)lt_err_code_);
                AppendLog(line, true);
            }
            else // the log keeps the write's own error; reopening is only a try
                lt_retry_at_ = daisy::System::GetNow() + 50;
            return;
        }
        if(!lt_open_)
        {
            f_unlink(kLtTmp);
            const FRESULT fo = f_open(&lt_file_, kLtTmp, FA_CREATE_ALWAYS | FA_WRITE);
            if(fo != FR_OK)
                return LtFail("open", fo, 0);
            WriteWavHeader(&lt_file_, 0);
            const FRESULT fh = f_sync(&lt_file_);
            if(fh != FR_OK)
            {
                f_close(&lt_file_);
                return LtFail("header", fh, 0);
            }
            lt_open_ = true;
            lt_out_ = 0;
            lt_sync_out_ = 0;
            lt_sync_r_ = lt_r_;
            lt_retries_ = 0;
            lt_broken_ = false;
        }
        // A take: its first 7 s from RAM, then the ring.
        const size_t head = mode == 1 ? lt_base_ : 0;
        const int16_t* src = nullptr;
        size_t n = 0;
        const bool from_ram = lt_out_ < head;
        if(from_ram)
        {
            n = head - lt_out_;
            if(n > 8192) n = 8192;
            src = &temp_.mem[lt_out_ * 2];
        }
        else
        {
            const bool ending = lt_end_;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            const uint32_t avail = lt_w_ - lt_r_;
            if(avail >= 4096 || (ending && avail > 0))
            {
                n = avail < 8192 ? avail : 8192;
                const size_t at = lt_r_ % kKidLongRingFrames;
                if(at + n > kKidLongRingFrames) n = kKidLongRingFrames - at;
                src = &lt_ring_[at * 2];
            }
            else if(!ending)
                return;
        }
        if(n > 0)
        {
            FRESULT fw = f_write(&lt_file_, src, n * 4, &bw);
            lt_err_step_ = "write";
            if(fw == FR_OK && bw == n * 4)
            {
                PeakScan(lt_pk_, src, n, lt_out_);
                lt_out_ += n;
                if(!from_ram)
                    lt_r_ = lt_r_ + n;
                // controls-63: about once a second the card's directory
                // catches up, so a write error can go back to here.
                if(lt_out_ - lt_sync_out_ < (uint32_t)sr_)
                    return;
                fw = f_sync(&lt_file_);
                lt_err_step_ = "sync";
                if(fw == FR_OK)
                {
                    lt_sync_out_ = lt_out_;
                    lt_sync_r_ = lt_r_;
                    lt_retries_ = 0; // it got on: three fresh tries
                    return;
                }
            }
            // controls-63 (Steve Dec 15: the song's card write failed with
            // a loop playing): a write error gets three more tries from
            // the last synced point, while the ring still holds it.
            if(fw == FR_OK || lt_w_ - lt_sync_r_ >= kKidLongRingFrames)
                return LtFail(lt_err_step_, fw, bw);
            lt_err_code_ = (uint8_t)fw;
            lt_broken_ = true;
            lt_retry_at_ = daisy::System::GetNow() + 50;
            return;
        }
        // All of it is on the card: the header gets its length, and it
        // becomes CHOMPI's sound.
        f_lseek(&lt_file_, 0);
        WriteWavHeader(&lt_file_, lt_out_);
        const bool ok = f_close(&lt_file_) == FR_OK;
        lt_open_ = false;
        CloseSlotStreams(kKidTempTag);
        f_unlink(kLtWav);
        if(!ok)
            return LtFail("close", FR_DISK_ERR, 0);
        const FRESULT fr = f_rename(kLtTmp, kLtWav);
        if(fr != FR_OK)
            return LtFail("rename", fr, 0);
        LtLand(lt_out_);
    }
private:
    static constexpr const char* kLtTmp = "kid_tk.tmp";
    static constexpr const char* kLtWav = "kid_tk.wav";
    void LtReset()
    {
        lt_w_ = 0;
        lt_r_ = 0;
        lt_out_ = 0;
        lt_spill_ = false;
        lt_end_ = false;
        lt_broken_ = false;
        memset(lt_pk_, 0, sizeof(lt_pk_));
    }
    inline bool LtPush(int16_t l, int16_t r)
    {
        const uint32_t w = lt_w_;
        if(w >= lt_max_ || w - lt_r_ >= kKidLongRingFrames)
            return false;
        const size_t i = (w % kKidLongRingFrames) * 2;
        lt_ring_[i] = l;
        lt_ring_[i + 1] = r;
        lt_w_ = w + 1;
        return true;
    }
    // Loudness per quarter second (0..255), for the end of the sound and
    // the waveform on the keys.
    static void PeakScan(uint8_t* pk, const int16_t* m, size_t n, size_t at)
    {
        size_t b = at / kKidLongPeakFrames, k = at % kKidLongPeakFrames;
        for(size_t i = 0; i < n && b < kKidLongPeaks; i++)
        {
            const int a = abs((int)m[i * 2]), c = abs((int)m[i * 2 + 1]);
            const uint8_t u = (uint8_t)((a > c ? a : c) >> 7);
            if(u > pk[b]) pk[b] = u;
            if(++k == kKidLongPeakFrames) { k = 0; b++; }
        }
    }
    // The card let it down: a take keeps its first 7 s (in RAM); a song
    // is lost. Logged, and CHOMPI flashes red like a failed save.
    uint32_t lt_fail_until_ = 0;
    bool lt_fail_song_ = false;
  public:
    // A long take or song that couldn't write to the card, recently.
    inline bool LongFailedRecently(uint32_t now, bool* song, uint32_t* until) const
    {
        if(lt_fail_until_ == 0 || (int32_t)(lt_fail_until_ - now) <= 0) return false;
        *song = lt_fail_song_;
        *until = lt_fail_until_;
        return true;
    }
  private:
    // Reopens the file and cuts it back to the last synced point; the
    // writes after it come again from the ring (or a take's RAM head).
    KID_SMALL FRESULT LtRecover()
    {
        lt_retries_++;
        f_close(&lt_file_);
        FRESULT fr = f_open(&lt_file_, kLtTmp, FA_OPEN_EXISTING | FA_WRITE);
        if(fr != FR_OK)
            return fr;
        fr = f_lseek(&lt_file_, 44 + (FSIZE_t)lt_sync_out_ * 4);
        if(fr == FR_OK)
            fr = f_truncate(&lt_file_);
        if(fr != FR_OK)
        {
            f_close(&lt_file_);
            lt_open_ = false;
            return fr;
        }
        lt_out_ = lt_sync_out_;
        lt_r_ = lt_sync_r_;
        return FR_OK;
    }
    // controls-63 (Steve Dec 15: the song's card write failed with a loop
    // playing): one line in kid_log.txt, always, with the step, FatFS's
    // code, how far it got and the card's free space, so the cause can be
    // read off the card.
    KID_SMALL void LtFail(const char* step, int fr, uint32_t bw)
    {
        const uint8_t mode = lt_mode_;
        {
            DWORD fre = 0;
            FATFS* fs = nullptr;
            const bool got = f_getfree("", &fre, &fs) == FR_OK && fs != nullptr;
            const unsigned long free_mb = got ? (unsigned long)(((uint64_t)fre * fs->csize * 512u) >> 20) : 0ul;
            const unsigned long tenths = (unsigned long)(lt_w_ * 10ull / (uint32_t)sr_);
            char* line = lt_log_;
            snprintf(line, sizeof(lt_log_), "%s: %s failed, code %d, this write %lu B, %lu B on card, %lu.%lu s in, %lu MB free%s\r\n",
                     mode == 2 ? "song" : "long take", step, fr, (unsigned long)bw,
                     (unsigned long)(lt_out_ * 4), tenths / 10, tenths % 10, free_mb,
                     got ? "" : " (?)");
            lt_log_tries_ = 20;
            lt_log_at_ = daisy::System::GetNow();
        }
        recording_ = false;
        lt_end_ = true;
        if(lt_open_) f_close(&lt_file_);
        lt_open_ = false;
        f_unlink(kLtTmp);
        QueueLog(mode == 2 ? "song: card write failed\r\n" : "long take: card write failed\r\n");
        // controls-42: a fault (yellow for the song, CHOMPI for a take).
        lt_fail_until_ = daisy::System::GetNow() + kFaultMs;
        lt_fail_song_ = mode == 2;
        lt_mode_ = 0;
        lt_broken_ = false;
        lt_spill_ = false;
        lt_end_ = false;
        if(mode == 1)
        {
            temp_long_ = false;
            temp_waiting_ = temp_.Length() > 0;
            if(temp_waiting_) { RunAutoTrim(); CleanHiss(); RunPitchDetect(); }
        }
    }
    // The long sound lands on CHOMPI: its first 7 s are the RAM preview
    // (auto-trim and pitch run there), its end and waveform come from
    // the levels written to the card.
    KID_SMALL void LtLand(size_t total)
    {
        const uint8_t mode = lt_mode_;
        if(mode == 2)
        {
            // The preview: swap in the song's first 7 s (the old sound's
            // voices stop: Clear() bumps the generation).
            TempClear();
            int16_t* m = temp_.mem;
            temp_.mem = preroll_.mem;
            temp_.length_frames = preroll_.length_frames;
            preroll_.mem = m;
            preroll_.Clear();
        }
        temp_meta_ = KidSlotMeta();
        temp_vol_set_ = false;
        temp_origin_ = -1; temp_edited_ = false;
        RunAutoTrim();
        if(mode == 1) { RunPitchDetect(); MarkTakeNote(); } // a song has many notes: no pitch
        const size_t len = temp_.Length();
        temp_long_ = false;
        if(total > len && len > 0)
        {
            const float k = (float)len / (float)total;
            temp_meta_.sound_start *= k;
            temp_meta_.start_trim = temp_meta_.sound_start;
            const size_t nb = (total + kKidLongPeakFrames - 1) / kKidLongPeakFrames;
            float end = LongShape(lt_pk_, nb < kKidLongPeaks ? nb : kKidLongPeaks, total,
                                  temp_meta_.wave_peaks, &temp_long_peak_);
            if(end < temp_meta_.sound_start + .01f) end = 1.f;
            // controls-68: a long take ends at a CHOMPI tap; its click
            // stays past the end (the end fade sits before it).
            if(mode == 1 && record_source_ == KidRecordSource::MIC)
                end = fminf(end, 1.f - (float)kPressClickFrames / (float)total);
            temp_meta_.sound_end = end;
            temp_meta_.end_trim = 1.f - end;
            temp_meta_.file_frames = total;
            strcpy(temp_file_, kLtWav);
            temp_long_gen_ = temp_.gen;
            temp_long_ = true;
        }
        else
        {
            f_unlink(kLtWav);
        }
        std::atomic_signal_fence(std::memory_order_seq_cst);
        temp_waiting_ = len > 0;
        auto_trim_pending_ = false;
        lt_spill_ = false;
        lt_end_ = false;
        lt_mode_ = 0;
        if(mode == 2) song_landed_++;
    }
  public:
    // ---- controls-89: the loop copied onto CHOMPI as a sample ----
    // Steve Dec 19: "another idea is to copy an loop into a sample. this
    // can be done as blue+yellow chord, then chompi, then key", and "when
    // the chord is copied to chompi, chompi should transition from
    // blinking green to blinking blue." The loop as heard (every layer
    // that's on, with its effects, its trim window) is mixed down once
    // and lands on CHOMPI as a new, unsaved take; a loop over 7 s goes to
    // the card first and plays from there past 7 s, like a long take.
    // The looper keeps the loop. False if it can't now.
    bool RequestLoopToChompi()
    {
        if(lc_phase_ != 0 || !LoopSendable() || LoopLocked() || StoreBusy() || lt_mode_ != 0
           || recording_ || prerolling_ || IsBaking() || temp_.mem == nullptr)
            return false;
        lc_phase_ = 1;
        return true;
    }
    inline bool LoopCopyBusy() const { return lc_phase_ != 0; }
    inline uint32_t LoopCopiedCount() const { return lc_landed_; }
  private:
    static constexpr const char* kLcTmp = "kid_lc.tmp";
    KID_SMALL void PollLoopCopy()
    {
        switch(lc_phase_)
        {
        case 1: // mix it down (its effects rendered by the mix job)
            if(loop_state_ == KidLoopState::OVERDUBBING || LayerSettling())
            {
                StopOverdub();
                return;
            }
            if(!LoopSendable())
            {
                lc_phase_ = 0;
                return;
            }
            lc_phase_ = 2; // (LoopLocked holds: StartMixJob must see it free)
            {
                const uint8_t ph = lc_phase_;
                lc_phase_ = 0;
                const bool job = StartMixJob();
                lc_phase_ = ph;
                if(job) return;
            }
            MixdownLoop(loop_mix_mem_);
            LcBegin();
            return;
        case 2: // the mix job rendering the layers with effects
            if(mix_job_) return;
            mix_done_ = false;
            LcBegin();
            return;
        case 3: // a long loop going to the card
            LcWrite();
            return;
        default:
            return;
        }
    }
    KID_SMALL void LcBegin()
    {
        lc_src_ = loop_mix_mem_;
        lc_s0_ = loop_start_frame_;
        lc_n_ = loop_end_frame_ > loop_start_frame_ ? loop_end_frame_ - loop_start_frame_ : 0;
        if(lc_n_ == 0)
        {
            lc_phase_ = 0;
            return;
        }
        if(lc_n_ <= temp_.capacity_frames)
        {
            LcLand(false);
            return;
        }
        if(f_open(&store_file_, kLcTmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
            return LcFail(false);
        WriteWavHeader(&store_file_, lc_n_);
        memset(job_pk_, 0, sizeof(job_pk_));
        lc_out_ = 0;
        lc_phase_ = 3;
    }
    KID_SMALL void LcWrite()
    {
        if(recording_ || lt_mode_ != 0)
            return LcFail(true); // a new take: it's CHOMPI's now
        const size_t left = lc_n_ - lc_out_;
        const size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        const int16_t* m = &lc_src_[(lc_s0_ + lc_out_) * 2];
        UINT bw = 0;
        if(f_write(&store_file_, m, want * 4, &bw) != FR_OK || bw != want * 4)
            return LcFail(true);
        PeakScan(job_pk_, m, want, lc_out_);
        lc_out_ += want;
        if(lc_out_ < lc_n_) return;
        f_sync(&store_file_);
        if(f_close(&store_file_) != FR_OK)
            return LcFail(false);
        LcLand(true);
    }
    KID_SMALL void LcFail(bool open)
    {
        if(open) f_close(&store_file_);
        f_unlink(kLcTmp);
        lc_phase_ = 0;
        QueueLog("loop to CHOMPI: card write failed\r\n");
        lt_fail_until_ = daisy::System::GetNow() + kFaultMs;
        lt_fail_song_ = false;
    }
    KID_SMALL void LcLand(bool file)
    {
        CloseSlotStreams(kKidTempTag);
        if(file)
        {
            f_unlink(kLtWav);
            if(f_rename(kLcTmp, kLtWav) != FR_OK)
                return LcFail(false);
        }
        if(per_key_mode_) ParkFocus(); // controls-87: the pad in focus keeps its edits
        focus_slot_ = -1;
        dry_swap_wait_ = false;
        AbortDryLoad();
        StopAllVoices();
        prerolling_ = false;
        temp_waiting_ = false; // no voice reads it while it's copied
        TempClear();
        const size_t n = lc_n_ < temp_.capacity_frames ? lc_n_ : temp_.capacity_frames;
        std::copy(&lc_src_[lc_s0_ * 2], &lc_src_[(lc_s0_ + n) * 2], &temp_.mem[0]);
        temp_.length_frames = n;
        temp_meta_ = KidSlotMeta();
        temp_meta_.has_sound = true; // the whole loop, no trim: it repeats as it did
        temp_vol_set_ = false;
        temp_origin_ = -1; temp_edited_ = false;
        temp_copy_slot_ = -1;
        auto_trim_pending_ = false;
        temp_long_ = false;
        if(file)
        {
            const size_t nb = (lc_n_ + kKidLongPeakFrames - 1) / kKidLongPeakFrames;
            LongShape(job_pk_, nb < kKidLongPeaks ? nb : kKidLongPeaks, lc_n_,
                      temp_meta_.wave_peaks, &temp_long_peak_);
            temp_meta_.file_frames = lc_n_;
            strcpy(temp_file_, kLtWav);
            temp_long_gen_ = temp_.gen;
            temp_long_ = true;
        }
        else
            ComputeWaveform(&temp_, temp_meta_.wave_peaks);
        std::atomic_signal_fence(std::memory_order_seq_cst);
        temp_waiting_ = true;
        lc_phase_ = 0;
        lc_landed_++;
    }
    // From quarter-second levels: the waveform (15 slices, as
    // ComputeWaveform), the loudest level (0..1), and where the sound
    // ends (the last quarter second above 5% of the loudest), 0..1.
    KID_SMALL static float LongShape(const uint8_t* pk, size_t nb, size_t total, float* wave, float* loud)
    {
        uint8_t mx = 0;
        size_t last = 0;
        for(size_t b = 0; b < nb; b++)
            if(pk[b] > mx) mx = pk[b];
        for(size_t b = 0; b < nb; b++)
            if(pk[b] > mx / 20) last = b;
        for(size_t s = 0; s < kKidWaveSlices; s++)
        {
            const size_t b0 = s * nb / kKidWaveSlices;
            size_t b1 = (s + 1) * nb / kKidWaveSlices;
            if(b1 <= b0) b1 = b0 + 1;
            uint8_t p = 0;
            for(size_t b = b0; b < b1 && b < nb; b++)
                if(pk[b] > p) p = pk[b];
            wave[s] = mx > 0 ? (float)p / (float)mx : 0.f;
        }
        *loud = (float)mx / 255.f;
        const float end = (float)((last + 1) * kKidLongPeakFrames) / (float)total;
        return end > 1.f ? 1.f : end;
    }
public:
    // ---- streaming (loop-sourced slots) ---------------------------------------
    // Claim a channel for a loop-sourced slot (main loop only: opens the
    // file). Returns the channel index, or -1 if none is free / open fails.
    int ClaimStreamChannel(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return -1;
        char name[16];
        SlotFile(slot, "wav", name, sizeof(name));
        return ClaimStreamFile(name, slot);
    }
    // controls-38: any file, tagged (a slot, or kKidTempTag for CHOMPI's
    // long sound) so a rename can close what reads it.
    int ClaimStreamFile(const char* name, int tag)
    {
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            if(streams_[c].state != KidStreamChannel::State::FREE)
                continue;
            KidStreamChannel& ch = streams_[c];
            if(f_open(&ch.file, name, FA_READ) != FR_OK)
            {
                stream_open_failed_ = true; // controls-42: a fault, not a full set of channels
                return -1;
            }
            uint32_t data_bytes = 0;
            if(!ParseWavHeader(&ch.file, &data_bytes))
            {
                f_close(&ch.file);
                stream_open_failed_ = true;
                return -1;
            }
            ch.data_start = f_tell(&ch.file);
            ch.total_frames = data_bytes / 4;
            ch.slot = tag;
            ch.chunk[0] = ch.chunk[1] = -1;
            ch.state = KidStreamChannel::State::ACTIVE;
            return (int)c;
        }
        return -1;
    }
    // controls-38: the stream a key press needs, if any: CHOMPI's long
    // sound, a long recorded key, or a kept loop (main loop only).
    // controls-42: the last ClaimNoteStream couldn't open or read its
    // file (a fault: the key blinks red), not just no free channel.
    bool stream_open_failed_ = false;
    inline bool StreamOpenFailed() const { return stream_open_failed_; }
    // controls-42: the card didn't mount at boot (missing or unreadable).
    bool card_ok_ = true;
    inline void SetCardOk(bool ok) { card_ok_ = ok; }
    inline bool CardOk() const { return card_ok_; }
    // controls-42: a press on this key in per-key plays nothing (an empty
    // pad with no waiting take on it), so the page can say so.
    inline bool PadIsSilent(int midi) const
    {
        if(!per_key_mode_) return false;
        const int slot = GetSlotForKey(midi);
        const bool temp_key = temp_origin_ >= 0 ? slot == temp_origin_ : slot == temp_pad_;
        if(temp_waiting_ && !temp_.Empty() && temp_origin_ < 0 && temp_key) return false;
        return slot >= 0 && slot < (int)kKidNumSlots && !SlotHasRecording(slot);
    }
    KID_SMALL int ClaimNoteStream(int midi)
    {
        stream_open_failed_ = false;
        const int slot = GetSlotForKey(midi);
        const bool temp_key = !per_key_mode_ || PadPlaysCopy(slot);
        if(temp_waiting_ && !temp_.Empty() && temp_key)
            return TempLong() ? ClaimStreamFile(temp_file_, kKidTempTag) : -1;
        if(slot < 0 || slot >= (int)kKidNumSlots)
            return -1;
        if(slot_meta_[slot].source == KidSlotSource::LOOP || MetaLong(slot_meta_[slot]))
            return ClaimStreamChannel(slot);
        return -1;
    }
    // Mark a channel for closing (ISR-safe: only sets a flag; PollStreams
    // does the f_close on the main loop).
    void MarkStreamClosing(int ch)
    {
        if(ch >= 0 && ch < (int)kKidMaxStreams
           && streams_[ch].state == KidStreamChannel::State::ACTIVE)
            streams_[ch].state = KidStreamChannel::State::CLOSING;
    }
    // Main loop: close finished channels, and keep every active stream's
    // chunk buffers filled around its voice's read position.
    void PollStreams()
    {
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            KidStreamChannel& ch = streams_[c];
            if(ch.state == KidStreamChannel::State::CLOSING)
            {
                f_close(&ch.file);
                ch.state = KidStreamChannel::State::FREE;
                ch.slot = -1;
                ch.chunk[0] = ch.chunk[1] = -1;
                continue;
            }
            if(ch.state != KidStreamChannel::State::ACTIVE)
                continue;
            // Find the voice reading this channel (one voice per channel).
            const KidVoice* voice = nullptr;
            for(size_t v = 0; v < kKidMaxPoly; v++)
            {
                if(voices_[v].active && voices_[v].stream_ch == (int)c)
                {
                    voice = &voices_[v];
                    break;
                }
            }
            if(voice == nullptr)
                continue; // claimed but its voice hasn't started yet
            FillStreamChunks(ch, voice);
        }
    }
    // Read one stereo frame from a stream channel at a file position.
    // Returns silence if that chunk isn't loaded yet (the main loop fills
    // it within a few ms; the voice never blocks on the SD card).
    // True when the chunk holding file position `pos` is loaded (ISR-safe).
    bool StreamReady(int ch, float pos) const
    {
        if(ch < 0 || ch >= (int)kKidMaxStreams) return false;
        const KidStreamChannel& c = streams_[ch];
        if(c.state != KidStreamChannel::State::ACTIVE) return false;
        const float fp = pos < 0.f ? 0.f : pos;
        const int chunk = (int)((size_t)fp / kKidStreamChunkFrames);
        return c.chunk[0] == chunk || c.chunk[1] == chunk;
    }
    void ReadStreamFrame(int ch, size_t file_pos, int16_t* l, int16_t* r) const
    {
        *l = 0;
        *r = 0;
        if(ch < 0 || ch >= (int)kKidMaxStreams) return;
        const KidStreamChannel& c = streams_[ch];
        if(c.state != KidStreamChannel::State::ACTIVE) return;
        if(file_pos >= c.total_frames) return;
        const int chunk = (int)(file_pos / kKidStreamChunkFrames);
        const size_t off = file_pos % kKidStreamChunkFrames;
        for(int b = 0; b < 2; b++)
        {
            if(c.chunk[b] == chunk)
            {
                *l = c.buf[b][off * 2];
                *r = c.buf[b][off * 2 + 1];
                return;
            }
        }
    }

private:
    // Ensure the channel holds the chunk at file position `pos` and the next
    // chunk in the direction of travel (accounting for the trim-window wrap,
    // so the wrap-around chunk is loaded before the voice gets there).
    void FillStreamChunks(KidStreamChannel& ch, const KidVoice* voice)
    {
        const float pos = voice->pos;
        const float spd = voice->speed;
        const float start = voice->start_frame;
        const float end = voice->end_frame;
        float next = pos + (spd >= 0.f ? (float)kKidStreamChunkFrames
                                       : -(float)kKidStreamChunkFrames);
        if(spd >= 0.f && next >= end)
            next = start + (next - end);
        else if(spd < 0.f && next < start)
            next = end - (start - next);
        const int want[2] = {(int)(pos / (float)kKidStreamChunkFrames),
                             (int)(next / (float)kKidStreamChunkFrames)};
        for(int w = 0; w < 2; w++)
        {
            const int chunk = want[w];
            if(chunk < 0) continue;
            bool have = false;
            for(int b = 0; b < 2; b++)
            {
                if(ch.chunk[b] == chunk)
                {
                    have = true;
                    break;
                }
            }
            if(have) continue;
            // Load it into a buffer whose chunk isn't wanted.
            int slot_b = -1;
            for(int b = 0; b < 2; b++)
            {
                if(ch.chunk[b] != want[0] && ch.chunk[b] != want[1])
                {
                    slot_b = b;
                    break;
                }
            }
            if(slot_b < 0) slot_b = 0;
            LoadStreamChunk(ch, chunk, slot_b);
        }
    }
    void LoadStreamChunk(KidStreamChannel& ch, int chunk, int buf_idx)
    {
        int16_t* dst = ch.buf[buf_idx];
        const uint32_t total_chunks =
            (ch.total_frames + kKidStreamChunkFrames - 1) / kKidStreamChunkFrames;
        if(chunk < 0 || (uint32_t)chunk >= total_chunks)
        {
            ch.chunk[buf_idx] = chunk; // past the end: silence, don't retry
            for(size_t i = 0; i < kKidStreamChunkFrames * 2; i++)
                dst[i] = 0;
            return;
        }
        const size_t frames_in_chunk =
            (size_t)((chunk + 1) * (int)kKidStreamChunkFrames <= (int)ch.total_frames)
                ? kKidStreamChunkFrames
                : ch.total_frames - (size_t)chunk * kKidStreamChunkFrames;
        const uint32_t byte_off = ch.data_start + (uint32_t)chunk * kKidStreamChunkFrames * 4;
        // The buffer is about to be overwritten: take its old chunk index
        // off first, so the ISR never reads the new data as the old chunk
        // while the read is in progress (a burst of wrong audio).
        ch.chunk[buf_idx] = -1;
        if(f_lseek(&ch.file, byte_off) != FR_OK)
        {
            ch.chunk[buf_idx] = chunk;
            for(size_t i = 0; i < kKidStreamChunkFrames * 2; i++)
                dst[i] = 0;
            return;
        }
        UINT br = 0;
        const FRESULT fr = f_read(&ch.file, dst, frames_in_chunk * 4, &br);
        const size_t got = br / 4;
        for(size_t i = got * 2; i < kKidStreamChunkFrames * 2; i++)
            dst[i] = 0; // zero-fill the tail of a partial last chunk
        (void)fr;
        ch.chunk[buf_idx] = chunk;
    }

public:
    // ---- slot file I/O (main loop only; chunked so the UI stays alive) ------
    // Load kid_01..kid_25.wav into RAM (mic slots) or register them as
    // streamed (loop slots, from kid_meta.dat). Call once at boot, then
    // PollSlotLoad() each main-loop iteration until it returns true.
    void BeginSlotLoad()
    {
        LoadSlotMeta(); // slots default to EMPTY if there is no meta file
        // controls-83 (Steve Dec 18: "it starts synth, then sample, then
        // synth"; "sample seems to be key 1"): the keys start on an empty
        // key, the theremin, so key 1 doesn't play once it has loaded and
        // the page's BootSelectEmpty then move off it.
        BootSelectEmpty();
        f_unlink(kLtWav); // controls-38: an unkept long take is gone at power off
        f_unlink(kLtTmp);
        load_slot_ = 0;
        load_open_ = false;
        load_frames_read_ = 0;
        // One directory scan to learn which kid_XX.wav files exist, so
        // PollSlotLoad can skip the f_open entirely for missing files
        // (no SD I/O at all for empty slots). FatFS short names are
        // upper-case ("KID_01.WAV"); match case-insensitively.
        load_exists_ = 0;
        lslot_exists_ = 0;
        uint32_t key_lay = 0;
        DIR dir;
        if(f_opendir(&dir, "/") == FR_OK)
        {
            FILINFO fno;
            while(f_readdir(&dir, &fno) == FR_OK && fno.fname[0] != 0)
            {
                if(fno.fattrib & AM_DIR)
                    continue;
                // controls-63: "key_2_3.wav" (any case) is that key's.
                const int s = SlotFromFileName(fno.fname);
                if(s >= 0)
                    load_exists_ |= (1u << s);
                const int k = SlotFromName(fno.fname, "key", "lay");
                if(k >= 0) key_lay |= (1u << k);
                const int l = SlotFromName(fno.fname, "loop", "lay");
                if(l >= 0) lslot_exists_ |= (1u << l);
            }
            f_closedir(&dir);
        }
        // controls-89: a loop saved on a key before controls-83 (its
        // layers in key_N.lay) becomes that key's loop in the chord
        // window; the key keeps the loop's mix as its sound.
        for(int s = 0; s < (int)kKidNumSlots; s++)
        {
            const uint32_t bit = 1u << s;
            if(!(key_lay & bit) || (lslot_exists_ & bit)) continue;
            char a[16], b[16];
            LayName(a, s);
            LoopSlotFile(s, "lay", b, sizeof(b));
            if(f_rename(a, b) == FR_OK) lslot_exists_ |= bit;
        }
    }
    // Returns true when all slots are loaded (or found missing).
    KID_SMALL bool PollSlotLoad()
    {
        if(load_slot_ >= (int)kKidNumSlots)
            return true;

        SlotWillChange(load_slot_); // controls-90
        KidBuffer& slot = slots_[load_slot_];
        KidSlotMeta& meta = slot_meta_[load_slot_];

        if(!load_open_)
        {
            // No file on the card for this slot (per the BeginSlotLoad
            // directory scan) — skip the f_open entirely, no SD I/O.
            if(!(load_exists_ & (1u << load_slot_)))
            {
                slot.Clear();
                meta = KidSlotMeta();
                load_slot_++;
                return false;
            }
            char name[16];
            SlotFile(load_slot_, "wav", name, sizeof(name));
            if(f_open(&load_file_, name, FA_READ) != FR_OK)
            {
                // File vanished between the scan and the open (or the
                // scan missed it) — empty slot, move on.
                slot.Clear();
                meta = KidSlotMeta();
                load_slot_++;
                return false;
            }
            // Parse the WAV header (chunk-walking; tolerates extra chunks).
            if(!ParseWavHeader(&load_file_, &load_data_bytes_))
            {
                f_close(&load_file_);
                slot.Clear();
                meta = KidSlotMeta();
                load_slot_++;
                return false;
            }
            // controls-83: a loop key kept before is a sound now (its
            // mix, flattened, as it always played); its layers file stays.
            if(meta.source == KidSlotSource::LOOP)
                meta.source = KidSlotSource::MIC;
            // Mic slot (or a v1 card with no meta file): load into RAM.
            if(meta.source == KidSlotSource::EMPTY)
                meta.source = KidSlotSource::MIC; // backward compat: v1 slots
            // controls-38: a take longer than RAM holds streams from the
            // card; RAM keeps its first 7 s (its waveform is in the meta).
            meta.file_frames = load_data_bytes_ / 4 > slot.capacity_frames
                                   ? load_data_bytes_ / 4 : 0;
            slot.Clear();
            load_frames_read_ = 0;
            load_open_ = true;
        }

        // Read one chunk.
        const size_t frames_left = (load_data_bytes_ / 4) - load_frames_read_;
        size_t want = frames_left < kKidFileChunkFrames ? frames_left : kKidFileChunkFrames;
        const size_t room = slot.capacity_frames - load_frames_read_;
        if(want > room) want = room;

        if(want == 0)
        {
            f_close(&load_file_);
            load_open_ = false;
            if(meta.file_frames == 0)
                ComputeWaveform(&slot, meta.wave_peaks);
            load_slot_++;
            return false;
        }

        UINT br = 0;
        FRESULT fr = f_read(&load_file_, &slot.mem[load_frames_read_ * 2],
                            want * 4, &br);
        const size_t got_frames = br / 4;
        load_frames_read_ += got_frames;
        slot.length_frames = load_frames_read_;

        if(fr != FR_OK || got_frames < want || load_frames_read_ >= (load_data_bytes_ / 4))
        {
            f_close(&load_file_);
            load_open_ = false;
            if(slot.Empty())
                meta = KidSlotMeta(); // file unreadable -> empty slot
            else if(meta.file_frames == 0)
                ComputeWaveform(&slot, meta.wave_peaks);
            load_slot_++;
        }
        return false;
    }

    enum class StoreKind { NONE, TEMP, LOOP, CLEAR };
    // Store result, for the UI to show success/failure on the slot key:
    // green flash on success, red flash on failure. Set by BeginStore /
    // PollStore (main loop only); read by KidPage::DrawLeds (any context —
    // plain values, a stale read for one frame is harmless). The result
    // stays until its timestamp passes; a new store clears it.
    enum class StoreResult { NONE, OK, FAIL };
    StoreResult store_result_ = StoreResult::NONE;
    int store_result_slot_ = -1;
    uint32_t store_result_until_ = 0; // System::GetNow() ms
    // How long the result shows: success 2 s. A failure is a fault
    // (controls-42, Steve Dec 8: "blinking red for longer to indicate
    // some kind of 500-like error that's not the users mistake"): the
    // page blinks the key red, slowly, for kFaultMs. The sample still
    // plays from RAM, but it won't survive a power cycle.
    static constexpr uint32_t kStoreOkMs = 2000;
    static constexpr uint32_t kFaultMs = 3000; // controls-114: 3 s of fast red blinks (controls-63: 1 s)
    static constexpr uint32_t kStoreFailMs = kFaultMs;
    inline StoreResult GetStoreResult(int* slot, uint32_t* until) const
    {
        if(slot) *slot = store_result_slot_;
        if(until) *until = store_result_until_;
        return store_result_;
    }
    // controls-110 (Steve Dec 29: "once i save it, it offers another
    // breathing blue key to save it to", and the key had blinked red): a
    // key save's card error goes in kid_log.txt always, as the song's do.
    KID_SMALL void SaveLog(const char* step, int fr)
    {
        snprintf(lt_log_, sizeof(lt_log_), "key %d save: %s failed, code %d, try %d\r\n",
                 store_slot_ + 1, step, fr, store_tries_ + 1);
        lt_log_tries_ = 20;
        lt_log_at_ = daisy::System::GetNow();
    }
    // A fresh take that never reached the card leaves its dark key dark
    // again: CHOMPI goes on breathing and offers that same key.
    KID_SMALL void DropFailedKey()
    {
        if(!store_was_dark_ || store_kind_ != StoreKind::TEMP || store_slot_ != temp_origin_)
            return;
        SlotWillChange(store_slot_);
        slots_[store_slot_].Clear();
        slot_meta_[store_slot_] = KidSlotMeta();
    }
    inline void SetStoreResult(StoreResult r, int slot, uint32_t until)
    {
        if(slot == loop_pad_) loop_pad_ = -1; // its key changed
        // controls-42: a take that didn't reach the card isn't saved, so
        // it goes on breathing on CHOMPI (the key keeps a RAM copy).
        if(r == StoreResult::FAIL && slot >= 0 && slot == temp_origin_)
        {
            temp_origin_ = -1;
            temp_edited_ = false;
        }
        store_result_ = r;
        store_result_slot_ = slot;
        store_result_until_ = until;
        store_result_lslot_ = false;
    }
    // controls-89: a loop slot's store or clear (no key, no CHOMPI).
    inline void SetLoopSlotResult(StoreResult r, int slot, uint32_t until)
    {
        store_result_ = r;
        store_result_slot_ = slot;
        store_result_until_ = until;
        store_result_lslot_ = true;
    }
    // What the page asked a store to do. KEEP puts the waiting sound (or
    // the picked loop, as heard) on a key, over whatever it had. CLEAR
    // empties a key and leaves any waiting sound waiting. Returns false
    // if there is nothing to do.
    enum class StoreRequest : uint8_t { KEEP, CLEAR };
    KID_SMALL bool BeginLoopSlotStore(int slot, StoreRequest req)
    {
        store_lslot_req_ = false;
        if(slot < 0 || slot >= (int)kKidNumSlots || store_active_)
            return false;
        const uint32_t bit = 1u << slot;
        if(req == StoreRequest::CLEAR)
        {
            if(!(lslot_exists_ & bit)) return false;
            char n[16];
            LoopSlotFile(slot, "lay", n, sizeof(n));
            const bool ok = f_unlink(n) == FR_OK;
            if(ok) lslot_exists_ &= ~bit;
            if(ok && loop_lslot_ == slot) loop_lslot_ = -1;
            SetLoopSlotResult(ok ? StoreResult::OK : StoreResult::FAIL, slot,
                              daisy::System::GetNow() + (ok ? kStoreOkMs : kStoreFailMs));
            return true;
        }
        if(!LoopSendable()) return false;
        if(loop_state_ == KidLoopState::OVERDUBBING) StopOverdub();
        store_slot_ = slot;
        store_kind_ = StoreKind::LOOP;
        lay_only_ = true;
        store_t0_ = daisy::System::GetNow();
        store_wav_ms_ = 0;
        store_total_frames_ = 0;
        FillLayerHeader();
        lay_store_ = true;
        store_active_ = true;
        SetLoopSlotResult(StoreResult::NONE, slot, 0);
        if(!BeginLayerStore())
        {
            lay_only_ = false;
            store_active_ = false;
            store_kind_ = StoreKind::NONE;
            SetLoopSlotResult(StoreResult::FAIL, slot, daisy::System::GetNow() + kStoreFailMs);
        }
        return true;
    }
    KID_SMALL bool BeginStore(int slot, StoreRequest req)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots || store_active_)
            return false;

        pend_[slot] = KidPendEdit(); // controls-87: what it gets now is what it keeps
        PadFxForget(slot); // controls-92: its effect is in its audio now
        store_slot_ = slot;
        if(req == StoreRequest::KEEP)
        {
            // CHOMPI, then hold a key: keeps the waiting sound there,
            // over whatever the key had.
            // controls-34: CHOMPI sends only its sound, yellow only the
            // loop (both can be there at once).
            if(!store_keep_loop_ && temp_waiting_ && !temp_.Empty())
                store_kind_ = StoreKind::TEMP;
            else if(store_keep_loop_ && LoopSendable())
                store_kind_ = StoreKind::LOOP; // what's heard: the levels that are on
            else
                return false;
        }
        else
        {
            if(!SlotHasRecording(slot))
                return false;
            store_kind_ = StoreKind::CLEAR;
        }

        SlotWillChange(slot); // controls-90
        KidBuffer& dst = slots_[slot];
        KidSlotMeta& meta = slot_meta_[slot];

        if(store_kind_ == StoreKind::CLEAR)
        {
            // Stop any voice on this slot and empty it (controls-41: for
            // good, no undo).
            StopAllVoices();
            MoveSlotAside(slot);
            dst.Clear();
            meta = KidSlotMeta();
            if(last_saved_slot_ == slot) last_saved_slot_ = -1;
            // A waiting sound stays waiting, so it can go on this key.
            save_reason_ = "clear";
            const bool saved = SaveSlotMetaOrRetry();
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            SetStoreResult(saved ? StoreResult::OK : StoreResult::FAIL, slot,
                           daisy::System::GetNow() + (saved ? kStoreOkMs : kStoreFailMs));
            return true;
        }

        StopAllVoices();
        store_was_dark_ = !SlotHasRecording(slot); // controls-110
        store_tries_ = 0;
        // Over a sound: its file is moved out of the way first.
        if(SlotHasRecording(slot))
            MoveSlotAside(slot);
        DropDry(slot); // controls-63: a dry take left from before goes
        if(store_kind_ == StoreKind::TEMP)
        {
            // Mic recording: RAM-loaded. Copy to the slot, inherit the temp's
            // boundaries/trims/waveform.
            dst.Clear(); // ISR voices go silent while we copy
            const size_t frames = temp_.Length();
            std::copy(&temp_.mem[0], &temp_.mem[frames * 2], &dst.mem[0]);
            dst.length_frames = frames;
            // controls-121 (Steve Jan 1, "Fix all four"): the key takes
            // CHOMPI's note reading with it, so it isn't read again (from
            // after the card write) while it plays on tape.
            CopyAnalysis(dst, temp_);
            meta = temp_meta_;
            meta.source = KidSlotSource::MIC;
            // Gentle auto-balance: the slot's starting volume, from the
            // recording's own peak (deadband + gain limits — see
            // BalanceGainForPeak), unless knob 6 already set the waiting
            // sound's volume. Knob 6 can change it any time.
            if(!temp_vol_set_)
                meta.volume = BalanceGainForPeak(TempLong() ? temp_long_peak_
                                                 : BufferPeak(&temp_, 0, frames));
            meta.file_frames = TempLong() ? temp_meta_.file_frames : 0;
            // controls-24, CHOMPI is the workbench: the sound stays on
            // CHOMPI after it's saved, now as a copy of this key, so he
            // can go on tweaking it and save again.
            temp_waiting_ = true;
            temp_origin_ = slot; temp_edited_ = false;
            temp_copy_slot_ = slot; temp_copy_gen_ = temp_.gen; temp_copy_sgen_ = dst.gen; // controls-87
            temp_meta_.volume = meta.volume;
            temp_vol_set_ = true;
            meta.settings = cur_settings_; // it keeps the speed/FX it had
            // The slot just written is now the current sound (chromatic),
            // so the keys keep playing it and a CHOMPI tap shows it blue
            // (Dec 3, Steve: "the old sample should be blue after i tap
            // the chompi key ... after overwrite"). Before, the keys went
            // back to the previously selected slot.
            selected_slot_ = slot; // per-key too: it's now the picked sound
            picked_ = true;
            // Write from the slot's own copy, not the temp: a new
            // recording can start while this one is still being written
            // (the temp is cleared, or swapped with the pre-roll), and
            // the file then held the new sound after a power cycle.
            store_src_ = &dst;
            store_src_offset_ = 0;
            store_total_frames_ = frames;
            lay_store_ = false;
            if(dry_stashed_ && !TempLong())
                RestoreDryToTemp(); // controls-63: CHOMPI keeps the dry take
            dry_stashed_ = false;
            if(TempLong())
                return BeginLongStore(slot);
        }
        else // LOOP: streamed from SD. The stored file is the loop as heard
             // (its trim window); the slot keeps no RAM copy.
        {
            // A layer being recorded is finished first, so the layers
            // written to the card are the ones heard.
            if(loop_state_ == KidLoopState::OVERDUBBING)
                StopOverdub();
            dst.Clear();
            meta = KidSlotMeta();
            // controls-83 (Steve Dec 18: "so we could use the chompi to
            // save the loop as a sample, and then later add the chord to
            // save the loop as an editable object", then "yes that seems
            // right"): the key keeps the loop as one sound, flattened with
            // its effects, like any sample. Its layers still go to the
            // card dry beside it (kid_NN.lay), for a later level.
            meta.source = KidSlotSource::MIC;
            meta.has_sound = true;
            meta.sound_start = 0.f;
            meta.sound_end = 1.f;
            meta.start_trim = 0.f;
            meta.end_trim = 0.f;
            meta.file_frames = loop_end_frame_ - loop_start_frame_;
            // Gentle auto-balance over the stored trim window (the loop
            // as heard), same as a temp recording.
            // The loop as heard (every layer that's on) is mixed down once
            // and written from that copy, so layering or muting while it
            // writes can't change the file.
            if(!mix_done_) MixdownLoop(loop_mix_mem_);
            mix_done_ = false;
            loop_store_view_.mem = loop_mix_mem_;
            loop_store_view_.capacity_frames = loop_.capacity_frames;
            loop_store_view_.length_frames = loop_.Length();
            meta.volume = BalanceGainForPeak(
                BufferPeak(&loop_store_view_, loop_start_frame_,
                           loop_end_frame_ - loop_start_frame_));
            ComputeWaveformWindow(&loop_store_view_, loop_start_frame_, loop_end_frame_,
                                 meta.wave_peaks);
            loop_store_view_.capacity_frames = loop_.capacity_frames;
            loop_store_view_.length_frames = loop_.Length();
            store_src_ = &loop_store_view_;
            store_src_offset_ = loop_start_frame_;
            store_total_frames_ = loop_end_frame_ - loop_start_frame_;
            // RAM keeps the first 7 s for the key, as for any sound; a
            // longer loop plays the rest from the card (a long sound).
            {
                const size_t n = store_total_frames_ < dst.capacity_frames
                                     ? store_total_frames_ : dst.capacity_frames;
                std::copy(&loop_mix_mem_[loop_start_frame_ * 2],
                          &loop_mix_mem_[(loop_start_frame_ + n) * 2], &dst.mem[0]);
                dst.length_frames = n;
                meta.file_frames = store_total_frames_ > dst.capacity_frames
                                       ? (uint32_t)store_total_frames_ : 0;
            }
            // controls-26: then every kept level, muted ones too, the
            // whole loop each, so the key can go back in the looper.
            lay_store_ = true;
            lay_phase_ = false;
            FillLayerHeader();
        }

        // Write the WAV in the background (tmp file, then rename, so a power
        // cut mid-write can never corrupt the previous good file).
        char tmp[16], name[16];
        SlotFile(slot, "tmp", tmp, sizeof(tmp));
        SlotFile(slot, "wav", name, sizeof(name));
        strcpy(store_final_name_, name);
        store_t0_ = daisy::System::GetNow();
        // controls-110: a card error is tried again, three times in all.
        FRESULT ofr;
        while((ofr = f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE)) != FR_OK && ++store_tries_ < 3)
            SaveLog("open", ofr);
        if(ofr != FR_OK)
        {
            SaveLog("open", ofr);
            DropFailedKey();
            lay_store_ = false;
            // The RAM copy (TEMP) already done; the slot plays fine, it just
            // won't survive a power cycle. Show it as a failure so the
            // missing save is visible (red flash on the slot key).
            SetStoreResult(StoreResult::FAIL, slot,
                           daisy::System::GetNow() + kStoreFailMs);
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            return true;
        }
        WriteWavHeader(&store_file_, store_total_frames_);
        store_frames_written_ = 0;
        store_active_ = true;
        SetStoreResult(StoreResult::NONE, slot, 0); // new store clears old result
        return true;
    }
    // CHOMPI, then hold a key 1 s: keep the waiting sound there.
    void RequestKeep(int slot, bool loop = false)
    {
        if(slot >= 0 && slot < (int)kKidNumSlots)
        {
            store_lslot_req_ = false;
            store_keep_loop_ = loop;
            store_request_kind_ = StoreRequest::KEEP;
            store_bake_checked_ = false;
            store_request_slot_ = slot;
        }
    }
    // CHOMPI, then a 2 s hold on a key with a sound: clear it.
    void RequestClear(int slot)
    {
        if(slot >= 0 && slot < (int)kKidNumSlots)
        {
            store_lslot_req_ = false;
            store_request_kind_ = StoreRequest::CLEAR;
            store_request_slot_ = slot;
        }
    }
    // ---- controls-89: loops in their own slots (the chord window) ----
    // Steve Dec 18: "wondering if we can enable loop saving simply by
    // adding the yellow/blue chord and copying behavior from sample
    // saving", then Dec 19 "yeah that's good". A loop slot holds the
    // loop's layers only (loop_N.lay, dry, as controls-26 wrote them
    // beside a key); nothing plays it but the looper.
    void RequestKeepLoopSlot(int slot)
    {
        if(slot >= 0 && slot < (int)kKidNumSlots)
        {
            store_lslot_req_ = true;
            store_keep_loop_ = true;
            store_request_kind_ = StoreRequest::KEEP;
            store_bake_checked_ = false;
            store_request_slot_ = slot;
        }
    }
    void RequestClearLoopSlot(int slot)
    {
        if(slot >= 0 && slot < (int)kKidNumSlots)
        {
            store_lslot_req_ = true;
            store_keep_loop_ = false;
            store_request_kind_ = StoreRequest::CLEAR;
            store_request_slot_ = slot;
        }
    }
    // Puts a saved loop back in the looper, every layer as it was saved;
    // it plays from the top of its window. False if it can't now.
    bool RequestLoopSlotReopen(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots || !LoopSlotHas(slot)
           || LoopLocked() || StoreBusy() || lc_phase_ != 0)
            return false;
        reopen_lslot_ = true;
        beat_orig_ = nullptr;
        reopen_request_slot_ = slot;
        return true;
    }
    inline bool LoopSlotHas(int slot) const
    {
        return slot >= 0 && slot < (int)kKidNumSlots && (lslot_exists_ & (1u << slot));
    }
    // The loop slot the loop in the looper came from (or was saved to).
    inline int GetLoopSlot() const { return loop_lslot_; }
    // The last store's slot was a loop slot.
    inline bool StoreResultLoopSlot() const { return store_result_lslot_; }
    // A store or clear asked for or still writing.
    inline bool StoreBusy() const { return store_active_ || store_request_slot_ >= 0; }

    // Before a clear or an overwrite (controls-41, Dec 8, Steve: "drop
    // undo entirely"): the key's old file is moved aside to kid_old.wav,
    // replacing the last one there, and its layers file is deleted. The
    // move keeps a long copy of this key on CHOMPI playing (it follows
    // the file, so a long copy can go back over its own key); a long copy
    // still on the older file lets go of CHOMPI. Nothing brings it back.
    KID_OS void MoveSlotAside(int slot)
    {
        DropDry(slot); // controls-63
        char name[16];
        SlotFile(slot, "wav", name, sizeof(name));
        CloseSlotStreams(slot);
        if(TempLong())
        {
            CloseSlotStreams(kKidTempTag);
            if(strcmp(temp_file_, kOldFile) == 0)
            {
                temp_waiting_ = false;
                TempClear();
                temp_origin_ = -1; temp_edited_ = false;
            }
            else if(strcmp(temp_file_, name) == 0)
                strcpy(temp_file_, kOldFile);
        }
        f_unlink(kOldFile);
        f_rename(name, kOldFile);
        // A kept loop's layers belong to the old sound (controls-26).
        LayName(name, slot);
        f_unlink(name);
    }
    // A slot's file is about to be renamed: no stream may keep reading it.
    void CloseSlotStreams(int slot)
    {
        for(size_t c = 0; c < kKidMaxStreams; c++)
            if(streams_[c].slot == slot)
                MarkStreamClosing((int)c);
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            KidStreamChannel& ch = streams_[c];
            if(ch.state == KidStreamChannel::State::CLOSING && ch.slot == slot)
            {
                // controls-38: a voice still on it lets go now, so it never
                // reads the channel once another file reuses it.
                for(size_t v = 0; v < kKidMaxPoly; v++)
                    if(voices_[v].stream_ch == (int)c)
                    {
                        voices_[v].stream_ch = -1;
                        voices_[v].active = false;
                    }
                f_close(&ch.file);
                ch.state = KidStreamChannel::State::FREE;
                ch.slot = -1;
                ch.chunk[0] = ch.chunk[1] = -1;
            }
        }
    }
    // Main loop only: perform a pending store start. Returns true if a
    // store was started (or if none was pending). Never call this from
    // Draw() / the audio ISR.
    bool PollBeginStore()
    {
        PollBake();
        PollMixJob();
        if(store_request_slot_ < 0)
            return true;
        // controls-53: a loop kept while a layer is open waits for it to
        // close (it ends at the bar he's in) and settle.
        if(store_keep_loop_ && store_request_kind_ == StoreRequest::KEEP
           && (loop_state_ == KidLoopState::OVERDUBBING || LayerSettling()))
        {
            StopOverdub();
            return false;
        }
        // controls-32: a keep first bakes the effect into a sound kept.
        // controls-36: a loop's layers keep theirs (played live), and the
        // mixdown the key plays is rendered with them.
        if(store_request_kind_ == StoreRequest::KEEP && !store_bake_checked_)
        {
            if(dry_writing_ || dry_write_pending_)
                return false; // controls-63: the last dry take is still going out
            AbortDryLoad();
            store_bake_checked_ = true;
            dry_stashed_ = false;
            if(!store_keep_loop_ && RequestBake(BakeKind::TEMP))
            {
                StashDry(); // controls-63: the take before the bake
                return false;
            }
            if(store_keep_loop_ && !store_lslot_req_ && StartMixJob())
                return false;
        }
        if(IsBaking() || mix_job_ || lc_phase_ != 0)
            return false;
        // controls-38: a long take still going onto the card lands first;
        // a long sound kept from its file waits for the card to be free.
        if(lt_mode_ == 1 || (store_request_kind_ == StoreRequest::KEEP && !store_keep_loop_
                             && TempLong() && (store_active_ || IsLoadingSlots())))
            return false;
        store_bake_checked_ = false;
        const int slot = store_request_slot_;
        const StoreRequest req = store_request_kind_;
        store_request_slot_ = -1;
        if(store_lslot_req_)
            return BeginLoopSlotStore(slot, req);
        return BeginStore(slot, req);
    }
    // Writes the next chunk of the pending store. Returns true when done
    // (or when no store is pending).
    KID_SMALL bool PollStore()
    {
        PollLoopReopen(); // controls-26: a loop key read back runs here too
        PollLong();       // controls-38: a long take or the song, to the card
        PollDryLoad();    // controls-63: a brought key's dry take
        PollFocus();      // controls-87: the focus moving to the last pad played
        PollLoopCopy();   // controls-89: the loop going onto CHOMPI
        // controls-77 (Steve Dec 16: "are we being silly to auto-save
        // layers? maybe we turn that off and also chompi buffer. if you
        // want to save, learn to save."): nothing unsaved goes to the card
        // any more (controls-66 and 72 are off).
        if(!store_active_)
            return true;
        if(lay_phase_)
            return PollLayerStore();
        if(store_from_file_)
            return PollLongStore();

        const size_t left = store_total_frames_ - store_frames_written_;
        size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        if(want > 0)
        {
            UINT bw = 0;
            // A failed write (disk error — e.g. the SD write DMA timing
            // out after SD_TIMEOUT, 30 s) used to be ignored: bw stayed 0,
            // the frame count never advanced, and the main loop retried
            // the same chunk forever, wedging the UI in repeated 30 s
            // blocks. Abort the store instead: the RAM copy (TEMP) is
            // already in the slot, so it still plays — it just won't
            // survive a power cycle. The tmp file is removed below.
            const FRESULT wr = f_write(&store_file_,
                    &store_src_->mem[(store_src_offset_ + store_frames_written_) * 2],
                    want * 4, &bw);
            if(wr != FR_OK || bw == 0)
            {
                f_close(&store_file_);
                char tmp[16];
                SlotFile(store_slot_, "tmp", tmp, sizeof(tmp));
                SaveLog("write", wr);
                // controls-110: a card error starts the file again, three
                // tries in all, before the save counts as failed.
                if(!dry_writing_ && ++store_tries_ < 3
                   && f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK)
                {
                    WriteWavHeader(&store_file_, store_total_frames_);
                    store_frames_written_ = 0;
                    return false;
                }
                if(!dry_writing_)
                    DropFailedKey();
                f_unlink(tmp);
                store_active_ = false;
                store_kind_ = StoreKind::NONE;
                lay_store_ = false;
                dry_writing_ = dry_write_pending_ = false;
                SetStoreResult(StoreResult::FAIL, store_slot_,
                               daisy::System::GetNow() + kStoreFailMs);
                return true;
            }
            store_frames_written_ += bw / 4;
        }

        if(store_frames_written_ >= store_total_frames_)
        {
            f_sync(&store_file_);
            f_close(&store_file_);
            // Atomic-ish publish: the tmp file becomes the slot file.
            f_unlink(store_final_name_);
            char tmp[16];
            SlotFile(store_slot_, "tmp", tmp, sizeof(tmp));
            f_rename(tmp, store_final_name_);
            store_wav_ms_ = daisy::System::GetNow() - store_t0_;
            // controls-26: a loop goes on to write its layers.
            if(lay_store_ && BeginLayerStore())
                return false;
            if(!lay_store_)
            {
                // A sound, not a loop: no layers may be left from before.
                char lay[16];
                LayName(lay, store_slot_);
                f_unlink(lay);
            }
            // controls-63: a sound kept with an effect then writes its
            // dry take (key_N.dry) from the stash.
            if(dry_write_pending_)
            {
                dry_write_pending_ = false;
                if(BeginDryWrite())
                    return false;
            }
            dry_writing_ = false;
            FinishStore();
            return true;
        }
        return false;
    }
    // ---- keeping a long sound (controls-38) ---------------------------------
    // The take's own file just changes its name; a copy of another key's
    // long sound, or one with its effect, is written from the card a chunk
    // per main-loop pass (the effect rendered as a bake would, with its
    // echo's tail). RAM keeps the first 7 s for the key, as for any sound.
    KID_SMALL bool BeginLongStore(int slot)
    {
        char tmp[16];
        SlotFile(slot, "tmp", tmp, sizeof(tmp));
        SlotFile(slot, "wav", store_final_name_, sizeof(store_final_name_));
        store_t0_ = daisy::System::GetNow();
        const bool fx = FxIsOn();
        CloseSlotStreams(kKidTempTag);
        store_active_ = true;
        if(!fx && strcmp(temp_file_, kLtWav) == 0)
        {
            f_unlink(store_final_name_);
            if(f_rename(kLtWav, store_final_name_) != FR_OK)
                return LongStoreFail(false);
            strcpy(temp_file_, store_final_name_);
            char lay[16];
            LayName(lay, slot);
            f_unlink(lay);
            FinishStore();
            return true;
        }
        uint32_t bytes = 0;
        if(f_open(&load_file_, temp_file_, FA_READ) != FR_OK)
            return LongStoreFail(false);
        if(!ParseWavHeader(&load_file_, &bytes)
           || f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
        {
            f_close(&load_file_);
            return LongStoreFail(false);
        }
        const size_t total = bytes / 4;
        size_t a = 0, b = total;
        if(fx)
        {
            // The effect bakes the trimmed window (and its tail), as a
            // RAM sound's does; the trims then open fully.
            a = (size_t)(temp_meta_.start_trim * (float)total);
            b = total - (size_t)(temp_meta_.end_trim * (float)total);
            if(b <= a || b > total) { a = 0; b = total; }
            f_lseek(&load_file_, f_tell(&load_file_) + a * 4);
            SlotWillChange(slot); // controls-90
            slots_[slot].Clear(); // the preview becomes the baked start
            fx_hold_ = true;
            bake_kind_ = BakeKind::FILE;
            memset(job_pk_, 0, sizeof(job_pk_));
        }
        WriteWavHeader(&store_file_, 0);
        store_total_frames_ = b - a;
        store_frames_written_ = 0;
        store_out_ = 0;
        store_from_file_ = true;
        store_fx_ = fx;
        store_fx_phase_ = fx ? 0 : 1;
        store_fx_block_ = isr_blocks_;
        SetStoreResult(StoreResult::NONE, slot, 0);
        return true;
    }
    KID_SMALL bool PollLongStore()
    {
        if(store_fx_phase_ == 0)
        {
            if((int32_t)(isr_blocks_ - store_fx_block_) < 2)
                return false; // the ISR lets go of the effect first
            ClearFxTails();
            for(int p = 0; p < kFxPages; p++) fx_cur_[p] = fx_amount_[p];
            store_fx_phase_ = 1;
        }
        int16_t* m = lt_scratch_;
        size_t n = 0;
        UINT bx = 0;
        if(store_fx_phase_ == 1)
        {
            const size_t left = store_total_frames_ - store_frames_written_;
            n = left < 4096 ? left : 4096;
            if(n > 0 && (f_read(&load_file_, m, n * 4, &bx) != FR_OK || bx != n * 4))
                return LongStoreFail(true);
            store_frames_written_ += n;
            if(n == 0)
            {
                if(!store_fx_)
                    return LongStoreDone();
                store_fx_phase_ = 2;
                store_quiet_ = 0;
                store_tail_end_ = store_out_ + (size_t)(sr_ * 3.f);
            }
        }
        if(store_fx_phase_ == 2)
        {
            const size_t left = store_tail_end_ - store_out_;
            n = left < 4096 ? left : 4096;
            memset(m, 0, n * 4);
        }
        if(store_fx_)
        {
            const float g = temp_meta_.volume > .01f ? temp_meta_.volume : .01f;
            float bl[64], br[64];
            for(size_t o = 0; o < n; o += 64)
            {
                const size_t k = n - o < 64 ? n - o : 64;
                for(size_t i = 0; i < k; i++)
                {
                    bl[i] = (float)m[(o + i) * 2] * (g / 32768.f);
                    br[i] = (float)m[(o + i) * 2 + 1] * (g / 32768.f);
                }
                ApplyFx(bl, br, k);
                float pk = 0.f;
                for(size_t i = 0; i < k; i++)
                {
                    m[(o + i) * 2] = f2s16(daisysp::fclamp(bl[i] / g, -1.f, 1.f));
                    m[(o + i) * 2 + 1] = f2s16(daisysp::fclamp(br[i] / g, -1.f, 1.f));
                    pk = fmaxf(pk, fmaxf(fabsf(bl[i]), fabsf(br[i])));
                }
                if(store_fx_phase_ == 2)
                    store_quiet_ = pk < .0005f ? store_quiet_ + k : 0;
            }
            // The key's RAM preview: the baked start.
            KidBuffer& dst = slots_[store_slot_];
            if(store_out_ < dst.capacity_frames)
            {
                const size_t c = dst.capacity_frames - store_out_ < n
                                     ? dst.capacity_frames - store_out_ : n;
                memcpy(&dst.mem[store_out_ * 2], m, c * 4);
            }
            PeakScan(job_pk_, m, n, store_out_);
        }
        if(n > 0)
        {
            if(f_write(&store_file_, m, n * 4, &bx) != FR_OK || bx != n * 4)
                return LongStoreFail(true);
            store_out_ += n;
        }
        if(store_fx_phase_ == 2
           && (n == 0 || store_out_ >= store_tail_end_ || store_quiet_ >= (size_t)(sr_ * .1f)))
            return LongStoreDone();
        return false;
    }
    KID_SMALL bool LongStoreDone()
    {
        const size_t total = store_out_ - (store_fx_ ? store_quiet_ : 0);
        f_close(&load_file_);
        f_lseek(&store_file_, 0);
        WriteWavHeader(&store_file_, total);
        char tmp[16];
        SlotFile(store_slot_, "tmp", tmp, sizeof(tmp));
        if(f_close(&store_file_) != FR_OK)
            return LongStoreFail(false);
        f_unlink(store_final_name_);
        if(f_rename(tmp, store_final_name_) != FR_OK)
            return LongStoreFail(false);
        KidSlotMeta& meta = slot_meta_[store_slot_];
        KidBuffer& dst = slots_[store_slot_];
        if(store_fx_)
        {
            dst.length_frames = total < dst.capacity_frames ? total : dst.capacity_frames;
            meta.file_frames = total > dst.capacity_frames ? total : 0;
            meta.start_trim = meta.end_trim = 0.f;
            meta.sound_start = 0.f;
            const size_t nb = (total + kKidLongPeakFrames - 1) / kKidLongPeakFrames;
            float loud = 0.f;
            meta.sound_end = LongShape(job_pk_, nb < kKidLongPeaks ? nb : kKidLongPeaks,
                                       total, meta.wave_peaks, &loud);
            EndFileBake();
            CopySlotToTemp(store_slot_); // CHOMPI keeps the key's copy, baked
        }
        else if(TempLong())
        {
            strcpy(temp_file_, store_final_name_);
        }
        store_from_file_ = false;
        char lay[16];
        LayName(lay, store_slot_);
        f_unlink(lay);
        FinishStore();
        return true;
    }
    // The card failed: the key keeps the first 7 s in RAM (it won't
    // survive a power cycle), and shows red like any failed save.
    KID_SMALL bool LongStoreFail(bool open)
    {
        if(open)
        {
            f_close(&load_file_);
            f_close(&store_file_);
            char tmp[16];
            SlotFile(store_slot_, "tmp", tmp, sizeof(tmp));
            f_unlink(tmp);
        }
        slot_meta_[store_slot_].file_frames = 0;
        if(store_fx_ && bake_kind_ == BakeKind::FILE)
            EndFileBake();
        store_from_file_ = false;
        store_active_ = false;
        store_kind_ = StoreKind::NONE;
        QueueLog("long sound: card write failed\r\n");
        SetStoreResult(StoreResult::FAIL, store_slot_, daisy::System::GetNow() + kStoreFailMs);
        return true;
    }
    KID_SMALL void EndFileBake()
    {
        for(int p = 0; p < kFxPages; p++) fx_amount_[p] = FxNeutral(p);
        ClearFxTails();
        bake_kind_ = BakeKind::NONE;
        bake_count_++;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        fx_hold_ = false;
    }
    // controls-26: the levels and header a loop key's layers file gets
    KID_SMALL void FillLayerHeader()
    {
        ExpandLayers(); // controls-53: each level the whole loop long
        lay_count_ = lvl_count_;
        for(int i = 0; i < kKidLoopLevels; i++)
            lay_src_[i] = i < lvl_count_ ? lvl_mem_[i] : nullptr;
        KidLayerFileHeader& h = lay_hdr_;
        memset(&h, 0, sizeof(h));
        memcpy(h.magic, "KLAY", 4);
        h.version = 6; // controls-78: trims; controls-79: pitch, start and length; controls-81: repeat
        h.count = (uint32_t)lvl_count_;
        h.mask = lay_mask_;
        h.length_frames = (uint32_t)loop_.Length();
        // controls-78: a trimmed take longer than the loop (it shrank to
        // the trim) is written whole, so the cut part comes back too.
        for(int i = 0; i < lvl_count_; i++)
        {
            const uint32_t tk = ttake_[BufIdx(lvl_mem_[i])];
            if(tk > h.length_frames && tk <= kKidLoopFrames) h.length_frames = tk;
        }
        h.start_frame = (uint32_t)loop_start_frame_;
        h.end_frame = (uint32_t)loop_end_frame_;
        h.auto_end = (uint32_t)loop_auto_end_;
        h.beat_frames = (uint32_t)loop_bf_;
        h.tempo_bpm = loop_tempo_bpm_;
        h.loop_vol = loop_vol_target_;
        h.fx_pre = 0; // controls-32: effects are baked in, never live on a kept loop
        h.flags = loop_beat_found_ ? 1u : 0u; // controls-31: bit 0 = auto beat's beat
        h.beat_str = (uint8_t)(beat_str_ * 100.f + 1.5f); // controls-40
        for(int i = 0; i < lvl_count_; i++)
        {
            const KidLayerHdrLevel e = KidHdrLevel(h, i);
            *e.vol = LayerVolCode(LvlVol(i));
            const LayerFx& x = lfx_[BufIdx(lvl_mem_[i])];
            *e.page = x.page;
            *e.bend = BendCode(bend_want_[BufIdx(lvl_mem_[i])]);
            {
                // controls-53: its length and where it began
                const int b = BufIdx(lvl_mem_[i]);
                const size_t w = LoopWidth(), L = BufLen(b);
                uint8_t k = 1; // halvings of the loop
                while(L > 0 && k < 4 && (L << k) < w) k++;
                h.len_code[i] = (L > 0 && L < w) ? (uint8_t)(k + 1) : 0;
                h.head_code[i] = (L >= 8 && L < w) ? (uint8_t)((bhead_[b] % L) / (L / 8)) : 0;
                KidHdrShift(h, i) = pwant_[b]; // controls-79
                // controls-78: its trim (the take as far as the file holds it);
                // controls-79: trim_lo is where it starts, trim_hi the take's end
                if(ttake_[b] && loop_bf_ > 0)
                {
                    const size_t tk = std::min<size_t>(ttake_[b], h.length_frames) / loop_bf_;
                    const size_t lo = tlo_[b] / loop_bf_, hi = tk;
                    if(tk <= 255 && hi > lo)
                    {
                        h.take_beats[i] = (uint8_t)tk;
                        h.trim_lo[i] = (uint8_t)lo;
                        // controls-81 (version 6): trim_hi holds knob 3's
                        // repeat in beats (0 = dry); the take's end is
                        // take_beats. Where its chunk starts is worked out
                        // again from the hit on reopening.
                        h.trim_hi[i] = (uint8_t)(brep_[b] / loop_bf_);
                    }
                }
            }
            for(int p = 0; p < kFxPages; p++)
                e.amt[p] = (uint8_t)(1.5f + 254.f * x.amt[p]);
        }
        HitPlan(); // controls-123
        if(hit_n_ > 0) h.flags |= 2u;
    }
    // controls-123: which levels keep their take as played in the file,
    // newest first (they get the spare buffers first when it comes back).
    KID_SMALL void HitPlan()
    {
        hit_n_ = 0;
        hit_k_ = -1;
        hit_f_ = -1;
        const bool first = shp_ == 1 && beat_orig_ != nullptr && lvl_count_ >= 1;
        if(first) ShpStashTo(BufIdx(lvl_mem_[0])); // the first loop alone: its turns
        else ShpStash(); // the level the knobs are on now: its turns
        for(int i = lvl_count_ - 1; i >= 0; i--)
        {
            const int b = BufIdx(lvl_mem_[i]);
            const ShpSv& v = shp_sv_[b];
            const int16_t* t = (i == 0 && first) ? beat_orig_ : sorig_[b];
            uint32_t off = 0, fr = 0;
            if(v.kind == 2) { off = (uint32_t)loop_start_frame_; fr = v.L; }
            else if(v.kind == 1) fr = pat_avail_;
            if(t == nullptr || fr == 0 || (uint64_t)off + fr > kKidLoopFrames || v.n < 0 || v.n > kOnsetMax)
                continue;
            hit_lv_[hit_n_] = (int8_t)i;
            hit_src_[hit_n_] = t;
            hit_off_[hit_n_] = off;
            hit_fr_[hit_n_] = fr;
            hit_n_++;
        }
    }
    // Writes the next piece of the takes after the levels. False if the
    // card failed.
    KID_SMALL bool PollHitStore()
    {
        UINT bw = 0;
        if(hit_k_ < 0)
        {
            KidHitTail& t = hit_io_.t;
            memset(&t, 0, sizeof(t));
            memcpy(t.magic, "KHIT", 4);
            t.n = (uint32_t)hit_n_;
            t.hits1 = (uint32_t)(pt_hits_ < 0 ? 0 : (pt_hits_ > kOnsetMax ? kOnsetMax : pt_hits_));
            t.b1 = pt_b1_;
            t.P = pt_P_;
            t.avail = pat_avail_;
            for(int i = 0; i < kOnsetMax; i++) t.on1[i] = (uint32_t)onset_frames_[i];
            memcpy(t.snd1, onset_snd_, sizeof(t.snd1));
            if(f_write(&store_file_, &t, sizeof(t), &bw) != FR_OK || bw != sizeof(t)) return false;
            hit_k_ = 0;
            hit_f_ = -1;
            return true;
        }
        if(hit_f_ < 0)
        {
            const int i = hit_lv_[hit_k_];
            const ShpSv& v = shp_sv_[BufIdx(lvl_mem_[i])];
            KidHitRec& r = hit_io_.r;
            memset(&r, 0, sizeof(r));
            r.lv = (uint8_t)i;
            r.kind = v.kind;
            r.dens = v.dens;
            r.sub = v.sub;
            r.off = hit_off_[hit_k_];
            r.frames = hit_fr_[hit_k_];
            r.L = v.L;
            r.n = (uint32_t)v.n;
            r.P = v.P; r.k2 = v.k2; r.swing = v.swing; r.sync = v.sync; r.help = v.help;
            r.at_start = v.at_start ? 1 : 0;
            memcpy(r.on, v.on, sizeof(r.on));
            memcpy(r.snd, v.snd, sizeof(r.snd));
            if(f_write(&store_file_, &r, sizeof(r), &bw) != FR_OK || bw != sizeof(r)) return false;
            hit_f_ = 0;
            return true;
        }
        const uint32_t fr = hit_fr_[hit_k_];
        const uint32_t left = fr - (uint32_t)hit_f_;
        const uint32_t want = left < kKidFileChunkFrames ? left : (uint32_t)kKidFileChunkFrames;
        if(f_write(&store_file_, hit_src_[hit_k_] + ((size_t)hit_off_[hit_k_] + (size_t)hit_f_) * 2,
                   want * 4, &bw) != FR_OK || bw == 0)
            return false;
        hit_f_ += (int32_t)(bw / 4);
        if((uint32_t)hit_f_ >= fr)
        {
            hit_k_++;
            hit_f_ = -1;
        }
        return true;
    }
    KID_SMALL static uint8_t BendCode(float r)
    {
        const float m = SnapBend(r);
        const float a = fabsf(m);
        const uint8_t c = a > 1.5f ? 1 : (a < .75f ? 2 : 0);
        return (uint8_t)(m < 0.f ? c + 3 : c);
    }
    static float BendFromCode(uint8_t c)
    {
        static const float k[6] = {1.f, 2.f, .5f, -1.f, -2.f, -.5f};
        return c < 6 ? k[c] : 1.f;
    }
    // controls-63 (Steve Dec 15: "let's number the wavs so we can find
    // them again. the white keys have numbers. so let's use those numbers
    // for the slots. for black keys, maybe do 2_3"): a key's files are
    // named for the number printed on it, key_1.wav to key_15.wav, a black
    // key by the two white keys around it (key_2_3.wav). The old
    // kid_NN.wav files aren't read or touched (no migration, his call).
    static const char* SlotKeyName(int slot)
    {
        static const char* const kNames[kKidNumSlots] = {
            "1", "1_2", "2", "2_3", "3", "4", "4_5", "5", "5_6", "6", "6_7", "7",
            "8", "8_9", "9", "9_10", "10", "11", "11_12", "12", "12_13", "13", "13_14", "14", "15"};
        return (slot >= 0 && slot < (int)kKidNumSlots) ? kNames[slot] : "x";
    }
    static void SlotFile(int slot, const char* ext, char* out, size_t n)
    {
        snprintf(out, n, "key_%s.%s", SlotKeyName(slot), ext);
    }
    // The slot whose file this is ("key_2_3.wav", any case), else -1.
    static int SlotFromFileName(const char* f) { return SlotFromName(f, "key", "wav"); }
    // controls-89: a saved loop's file, "loop_2_3.lay", by the key it's
    // shown on in the chord window (loops have their own slots).
    static void LoopSlotFile(int slot, const char* ext, char* out, size_t n)
    {
        snprintf(out, n, "loop_%s.%s", SlotKeyName(slot), ext);
    }
    static int SlotFromName(const char* f, const char* pre, const char* ext)
    {
        for(int s = 0; s < (int)kKidNumSlots; s++)
        {
            char want[16];
            snprintf(want, sizeof(want), "%s_%s.%s", pre, SlotKeyName(s), ext);
            int i = 0;
            for(; want[i] != 0; i++)
            {
                char c = f[i];
                if(c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
                if(c != want[i]) break;
            }
            if(want[i] == 0 && f[i] == 0)
                return s;
        }
        return -1;
    }
    static void LayName(char* out, int slot)
    {
        SlotFile(slot, "lay", out, 16);
    }
    // The key's file (and its layers) are on the card: save the metadata.
    // If it can't be written, the save failed as far as a power cycle is
    // concerned: show it.
    void FinishStore()
    {
        if(lay_only_)
        {
            // controls-89: a loop slot is its layers file and nothing else.
            const bool ok = lay_store_;
            lay_only_ = false;
            lay_store_ = false;
            lay_phase_ = false;
            store_active_ = false;
            store_kind_ = StoreKind::NONE;
            if(ok)
            {
                lslot_exists_ |= 1u << store_slot_;
                loop_lslot_ = store_slot_;
                loop_changed_ = false;
            }
            SetLoopSlotResult(ok ? StoreResult::OK : StoreResult::FAIL, store_slot_,
                              daisy::System::GetNow() + (ok ? kStoreOkMs : kStoreFailMs));
            return;
        }
        const bool was_loop = store_kind_ == StoreKind::LOOP;
        store_active_ = false;
        store_kind_ = StoreKind::NONE;
        lay_phase_ = false;
        if(lay_store_)
        {
            // The card's real speed (controls-26), for kid_log.txt.
            const uint32_t all_ms = daisy::System::GetNow() - store_t0_;
            const uint32_t mix_kb = (uint32_t)(store_total_frames_ * 4 / 1024);
            const uint32_t lay_kb = (uint32_t)((uint64_t)lay_count_ * lay_hdr_.length_frames * 4 / 1024);
            const uint32_t lay_ms = all_ms - store_wav_ms_;
            char line[112];
            snprintf(line, sizeof(line),
                     "loop key %d saved: mix %lu KB in %lu ms, %d levels %lu KB in %lu ms\r\n",
                     store_slot_ + 1, (unsigned long)mix_kb, (unsigned long)store_wav_ms_,
                     lay_count_, (unsigned long)lay_kb, (unsigned long)lay_ms);
            QueueLog(line);
        }
        lay_store_ = false;
        save_reason_ = "store";
        last_saved_slot_ = store_slot_; // controls-44: winks, kept in kid_meta
        const bool saved = SaveSlotMetaOrRetry();
        SetStoreResult(saved ? StoreResult::OK : StoreResult::FAIL, store_slot_,
                       daisy::System::GetNow() + (saved ? kStoreOkMs : kStoreFailMs));
        if(was_loop && saved)
        {
            loop_pad_ = store_slot_; // the loop, as it is, is on this key
            loop_changed_ = false;
        }
    }
    // controls-26: open kid_NN.lyt and write the header. False if the
    // card won't take it (the key still plays the mix; it just reopens
    // as one level).
    // The layer store's files: the key's.
    void LayStoreNames(char* tmp, char* lay) const
    {
        if(lay_only_)
        {
            LoopSlotFile(store_slot_, "lyt", tmp, 16);
            LoopSlotFile(store_slot_, "lay", lay, 16);
            return;
        }
        SlotFile(store_slot_, "lyt", tmp, 16);
        LayName(lay, store_slot_);
    }
    bool BeginLayerStore()
    {
        char tmp[16], lay[16];
        LayStoreNames(tmp, lay);
        f_unlink(lay); // the old layers belong to the old sound
        UINT bw = 0;
        if(f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
        {
            QueueLog("loop layers: open failed\r\n");
            lay_store_ = false;
            return false;
        }
        if(f_write(&store_file_, &lay_hdr_, sizeof(lay_hdr_), &bw) != FR_OK
           || bw != sizeof(lay_hdr_))
        {
            f_close(&store_file_);
            f_unlink(tmp);
            QueueLog("loop layers: header write failed\r\n");
            lay_store_ = false;
            return false;
        }
        lay_phase_ = true;
        lay_idx_ = 0;
        lay_frames_ = 0;
        return true;
    }
    bool PollLayerStore()
    {
        char tmp[16], lay[16];
        LayStoreNames(tmp, lay);
        const size_t len = lay_hdr_.length_frames;
        if(lay_idx_ < lay_count_ && len > 0)
        {
            const size_t left = len - lay_frames_;
            const size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
            UINT bw = 0;
            const FRESULT wr = f_write(&store_file_, &lay_src_[lay_idx_][lay_frames_ * 2],
                                       want * 4, &bw);
            if(wr != FR_OK || bw == 0)
            {
                f_close(&store_file_);
                f_unlink(tmp);
                QueueLog("loop layers: write failed (the key keeps the mix)\r\n");
                lay_store_ = false;
                FinishStore();
                return true;
            }
            lay_frames_ += bw / 4;
            if(lay_frames_ >= len)
            {
                lay_idx_++;
                lay_frames_ = 0;
            }
        }
        // controls-123: then each level's take as played
        if(lay_idx_ >= lay_count_ && len > 0 && hit_n_ > 0 && hit_k_ < hit_n_)
        {
            if(!PollHitStore())
            {
                f_close(&store_file_);
                f_unlink(tmp);
                QueueLog("loop takes: write failed\r\n");
                lay_store_ = false;
                FinishStore();
                return true;
            }
            if(hit_k_ < hit_n_) return false;
        }
        if(lay_idx_ >= lay_count_ || len == 0)
        {
            f_sync(&store_file_);
            f_close(&store_file_);
            f_unlink(lay);
            f_rename(tmp, lay);
            FinishStore();
            return true;
        }
        return false;
    }
    // controls-26: the looper's buffers are being written to a key or read
    // back from one: no new loop or layer until it's done.
    inline bool LoopLocked() const
    {
        return (store_active_ && lay_store_) || reopen_active_ || reopen_request_slot_ >= 0
            || bake_kind_ == BakeKind::LOOP // controls-32: its levels are being baked
            || mix_job_ // controls-36: its effects are being rendered
            || drop_mem_ != nullptr // controls-48: a dropped level still fading
            || LayerSettling() // controls-53: a layer folding, a length changing
            || lc_phase_ != 0; // controls-89: the loop going onto CHOMPI
    }
    inline bool IsLoopReopening() const { return reopen_active_ || reopen_request_slot_ >= 0; }
    inline int GetReopenSlot() const { return reopen_active_ ? reopen_slot_ : reopen_request_slot_; }
    inline uint32_t LoopReopenCount() const { return reopen_count_; }
    inline int ReopenTakes() const { return reopen_takes_; } // controls-123
    // controls-83 (Steve Dec 18: "the urgent issue is how you can
    // accidentally pick a loop and get totally surprising behavior today"):
    // no key puts a loop back in the looper any more. A saved loop is a
    // sound on its key; only the loop kept at power off comes back (below).
    inline bool LoopUnkept() const
    {
        return !loop_.Empty() && lvl_count_ > 0 && !IsLoopSilent()
            && ((loop_pad_ < 0 && loop_lslot_ < 0) || loop_changed_);
    }
    inline bool LoopChanged() const { return loop_changed_; }
    // controls-35's per-key green pads (a tap swapped their loop in) are
    // gone with controls-83: a loop's key is a sound like any other.
    inline int GetLoopPad() const { return loop_pad_; }
    // Reading a loop's layers back from the card (kid_NN.lay) into the
    // looper. controls-83: nothing asks for it now (no key reopens a loop,
    // and controls-77 dropped the power-off keep); it stays for the later
    // level that brings a saved loop's layers back on purpose.
    void PollLoopReopen()
    {
        if(reopen_request_slot_ >= 0 && !reopen_active_)
            BeginLoopReopen();
        else if(reopen_active_)
            ReadLoopReopen();
    }
    void BeginLoopReopen()
    {
        const int slot = reopen_request_slot_;
        reopen_slot_ = slot;
        reopen_t0_ = daisy::System::GetNow();
        // The loop playing now goes; nothing reads its buffers after this
        // (the first read waits a few ms, so the ISR is past any block
        // that still wrote to them).
        StopAllVoices();
        ClearLoop();
        reopen_start_at_ = reopen_t0_ + 3;
        KidLayerFileHeader& h = reopen_hdr_;
        memset(&h, 0, sizeof(h));
        bool ok = false;
        reopen_flat_ = false;
        char name[16];
        LayName(name, slot);
        if(slot == kLoopKeepSlot) strcpy(name, kLoopKeepLay); // controls-72
        if(reopen_lslot_) LoopSlotFile(slot, "lay", name, sizeof(name)); // controls-89
        if(f_open(&reopen_file_, name, FA_READ) == FR_OK)
        {
            UINT br = 0, br2 = 0;
            if(f_read(&reopen_file_, &h, kKidLayerHdrV1, &br) == FR_OK && br == kKidLayerHdrV1
               && memcmp(h.magic, "KLAY", 4) == 0 && h.version >= 1 && h.version <= 6
               && (h.version == 1
                   || (f_read(&reopen_file_, (uint8_t*)&h + kKidLayerHdrV1, HdrSize(h.version) - kKidLayerHdrV1, &br2) == FR_OK
                       && br2 == HdrSize(h.version) - kKidLayerHdrV1))
               && h.count >= 1 && h.count <= (h.version >= 3 ? (uint32_t)kKidLoopLevels : 9u)
               && h.length_frames > 0 && h.length_frames <= kKidLoopFrames
               && h.end_frame <= h.length_frames && h.start_frame < h.end_frame
               && f_size(&reopen_file_) >= HdrSize(h.version)
                                               + (FSIZE_t)h.count * h.length_frames * 4)
                ok = true;
            else
                f_close(&reopen_file_);
        }
        if(!ok && slot < kLoopKeepSlot && !reopen_lslot_)
        {
            // No layers kept (a loop key from before controls-26): the mix
            // comes back as the first loop, one level.
            SlotFile(slot, "wav", name, sizeof(name));
            uint32_t bytes = 0;
            if(f_open(&reopen_file_, name, FA_READ) == FR_OK)
            {
                if(ParseWavHeader(&reopen_file_, &bytes) && bytes >= 4)
                {
                    size_t frames = bytes / 4;
                    if(frames > kKidLoopFrames) frames = kKidLoopFrames;
                    memcpy(h.magic, "KLAY", 4);
                    h.version = 1;
                    h.count = 1;
                    h.mask = 1;
                    h.length_frames = (uint32_t)frames;
                    h.start_frame = 0;
                    h.end_frame = (uint32_t)frames;
                    h.auto_end = 0;
                    h.beat_frames = (uint32_t)BeatFrames(tempo_bpm_);
                    h.tempo_bpm = tempo_bpm_;
                    h.loop_vol = loop_vol_target_;
                    h.fx_pre = 0;
                    reopen_flat_ = true;
                    ok = true;
                }
                else
                    f_close(&reopen_file_);
            }
        }
        reopen_request_slot_ = -1;
        if(!ok)
        {
            QueueLog("loop key reopen: no file\r\n");
            if(reopen_lslot_)
            {
                reopen_lslot_ = false;
                SetLoopSlotResult(StoreResult::FAIL, slot, daisy::System::GetNow() + kStoreFailMs);
            }
            else if(slot < kLoopKeepSlot)
                SetStoreResult(StoreResult::FAIL, slot, daisy::System::GetNow() + kStoreFailMs);
            return;
        }
        reopen_idx_ = 0;
        reopen_frames_ = 0;
        reopen_active_ = true;
        reopen_tail_ = false;
        reopen_takes_ = 0;
        ShpClear();          // controls-115: a loop brought back keeps no take as played,
    }
    // controls-53: each reopened level's own length (older files: the loop's).
    KID_SMALL void ReopenLayerLengths(const KidLayerFileHeader& h)
    {
        const uint32_t w = h.end_frame - h.start_frame;
        for(int i = 0; i < (int)h.count && i < kKidLoopLevels; i++)
        {
            const int b = BufIdx(lvl_mem_[i]);
            const uint8_t c = h.version >= 3 ? h.len_code[i] : 0;
            uint32_t L = (c >= 2 && c <= 4) ? (w >> (c - 1)) : w;
            if(L == 0) L = w;
            blen_[b] = L;
            bhead_[b] = (c >= 2 && c <= 4) ? (uint32_t)(h.head_code[i] % 8) * (L / 8) : 0;
            bfold_[b] = 0;
            bmute_[b] = 0;
            bexp_[b] = w; // the file had it written out
            bexpl_[b] = L;
            // controls-78: its trim (older files: none). controls-79: the
            // take and where it starts (a controls-78 file's cut part plays).
            ttake_[b] = tlo_[b] = thi_[b] = 0;
            const uint32_t bf = h.beat_frames;
            brep_[b] = boff_[b] = 0;
            const bool v6 = h.version >= 6 && h.take_beats[i] > h.trim_lo[i];
            if(h.version >= 4 && bf > 0 && h.take_beats[i] * bf <= h.length_frames
               && (v6 || (h.trim_hi[i] > h.trim_lo[i] && h.trim_hi[i] <= h.take_beats[i])))
            {
                ttake_[b] = h.take_beats[i] * bf;
                tlo_[b] = h.trim_lo[i] * bf;
                thi_[b] = ttake_[b];
                // controls-81: its repeat, its chunk found again from the hit.
                const uint8_t rb = v6 ? h.trim_hi[i] : 0;
                if(rb == 1 || rb == 2 || rb == 4 || rb == 8 || rb == 16)
                {
                    const size_t R = (size_t)rb * bf;
                    if(R < ttake_[b] && R < L)
                    {
                        brep_[b] = (uint32_t)R;
                        boff_[b] = (uint32_t)RepAnchor(i, tlo_[b], ttake_[b], R);
                    }
                }
            }
            ClearBufShift(b); // controls-79: its pitch, worked out again
            if(h.version >= 5)
            {
                int sh = KidHdrShift(const_cast<KidLayerFileHeader&>(h), i);
                if(sh >= -kShiftMax && sh <= kShiftMax) pwant_[b] = (int8_t)sh;
            }
        }
        len_edit_b_ = -1;
        want_w_ = 0;
        od_armed_ = false;
        od_stop_req_ = false;
    }
    static size_t HdrSize(uint32_t v)
    {
        return v == 1 ? kKidLayerHdrV1 : (v == 2 ? kKidLayerHdrV2
                                         : (v == 3 ? kKidLayerHdrV3 : sizeof(KidLayerFileHeader)));
    }
    KID_OS void ReadLoopReopen()
    {
        if((int32_t)(daisy::System::GetNow() - reopen_start_at_) < 0)
            return;
        const KidLayerFileHeader& h = reopen_hdr_;
        if(reopen_tail_)
        {
            // controls-123: the takes after the levels. A card error or a
            // file cut short only loses the takes not in yet.
            if(!PollHitRead())
            {
                reopen_tail_ = false;
                f_close(&reopen_file_);
                FinishLoopReopen();
            }
            return;
        }
        const size_t len = h.length_frames;
        const size_t left = len - reopen_frames_;
        const size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        UINT br = 0;
        const FRESULT fr = f_read(&reopen_file_, &lvl_mem_[reopen_idx_][reopen_frames_ * 2],
                                  want * 4, &br);
        if(fr != FR_OK || br != want * 4)
        {
            f_close(&reopen_file_);
            reopen_active_ = false;
            QueueLog("loop key reopen: read failed\r\n");
            if(reopen_lslot_)
            {
                reopen_lslot_ = false;
                SetLoopSlotResult(StoreResult::FAIL, reopen_slot_, daisy::System::GetNow() + kStoreFailMs);
            }
            else if(reopen_slot_ < kLoopKeepSlot)
                SetStoreResult(StoreResult::FAIL, reopen_slot_, daisy::System::GetNow() + kStoreFailMs);
            return;
        }
        reopen_frames_ += want;
        if(reopen_frames_ < len)
            return;
        reopen_frames_ = 0;
        if(++reopen_idx_ < (int)h.count)
            return;
        if(!reopen_flat_ && h.version >= 6 && (h.flags & 2u))
        {
            reopen_tail_ = true; // controls-123: its takes as played follow
            rh_k_ = -1;
            rh_f_ = -1;
            return;
        }
        f_close(&reopen_file_);
        FinishLoopReopen();
    }
    // controls-123: a level buffer no level or kept take has (past the
    // levels read back), or null.
    KID_SMALL int16_t* HitSpare(int count) const
    {
        for(int j = count; j < kKidLoopLevels; j++)
        {
            const int16_t* p = lvl_mem_[j];
            bool kept = p == drop_mem_;
            for(int b = 0; b < kKidLoopBuffers && !kept; b++) kept = sorig_[b] == p;
            if(!kept) return lvl_mem_[j];
        }
        return nullptr;
    }
    // The next piece of the takes. False when they're all in, or the rest
    // can't be read.
    KID_SMALL bool PollHitRead()
    {
        const KidLayerFileHeader& h = reopen_hdr_;
        UINT br = 0;
        if(rh_k_ < 0)
        {
            KidHitTail& t = hit_io_.t;
            if(f_read(&reopen_file_, &t, sizeof(t), &br) != FR_OK || br != sizeof(t)
               || memcmp(t.magic, "KHIT", 4) != 0 || t.n > (uint32_t)kKidLoopLevels
               || t.hits1 > (uint32_t)kOnsetMax)
                return false;
            // the first loop's hits, for its level (if it kept its take)
            pt_hits_ = (int)t.hits1;
            pt_b1_ = t.b1;
            pt_P_ = t.P;
            pat_avail_ = t.avail <= kKidLoopFrames ? t.avail : (uint32_t)kKidLoopFrames;
            for(int i = 0; i < kOnsetMax; i++) onset_frames_[i] = t.on1[i];
            memcpy(onset_snd_, t.snd1, sizeof(onset_snd_));
            rh_n_ = (int)t.n;
            rh_k_ = 0;
            rh_f_ = -1;
            return rh_n_ > 0;
        }
        if(rh_f_ < 0)
        {
            KidHitRec& r = hit_io_.r;
            if(f_read(&reopen_file_, &r, sizeof(r), &br) != FR_OK || br != sizeof(r)
               || r.lv >= h.count || (r.kind != 1 && r.kind != 2) || r.frames == 0
               || (uint64_t)r.off + r.frames > kKidLoopFrames || r.n > (uint32_t)kOnsetMax || r.L == 0)
                return false;
            rh_lv_ = r.lv;
            rh_fr_ = r.frames;
            rh_off_ = r.off;
            const bool fits = r.kind == 2 ? (r.off == h.start_frame && r.frames == r.L) : r.off == 0;
            rh_dst_ = fits ? HitSpare((int)h.count) : nullptr;
            if(rh_dst_ == nullptr)
            {
                // no room for it (its level blinks amber): past its take
                if(f_lseek(&reopen_file_, f_tell(&reopen_file_) + (FSIZE_t)r.frames * 4) != FR_OK)
                    return false;
                return ++rh_k_ < rh_n_;
            }
            ShpSv& v = shp_sv_[BufIdx(lvl_mem_[r.lv])];
            v.kind = r.kind;
            v.L = r.L;
            v.n = (int)r.n;
            v.P = r.P; v.k2 = r.k2; v.swing = r.swing; v.sync = r.sync; v.help = r.help;
            v.dens = r.dens;
            v.sub = r.sub;
            v.at_start = r.at_start != 0;
            v.dirty = false; // the level was saved as the knobs had it
            memcpy(v.on, r.on, sizeof(v.on));
            memcpy(v.snd, r.snd, sizeof(v.snd));
            rh_f_ = 0;
            return true;
        }
        const uint32_t left = rh_fr_ - (uint32_t)rh_f_;
        const uint32_t want = left < kKidFileChunkFrames ? left : (uint32_t)kKidFileChunkFrames;
        if(f_read(&reopen_file_, rh_dst_ + ((size_t)rh_off_ + (size_t)rh_f_) * 2, want * 4, &br) != FR_OK
           || br != want * 4)
            return false;
        rh_f_ += (int32_t)want;
        if((uint32_t)rh_f_ < rh_fr_) return true;
        sorig_[BufIdx(lvl_mem_[rh_lv_])] = rh_dst_;
        reopen_takes_++;
        rh_f_ = -1;
        return ++rh_k_ < rh_n_;
    }
    // Every level is in: the loop plays from the top of its window, as it
    // was kept (layers on and off, trim, beat, volume).
    void FinishLoopReopen()
    {
        KidLayerFileHeader& h = reopen_hdr_;
        loop_pos_ = (double)h.start_frame;
        loop_start_frame_ = h.start_frame;
        loop_end_frame_ = h.end_frame;
        loop_auto_end_ = h.auto_end <= h.length_frames ? h.auto_end : 0;
        loop_bf_ = h.beat_frames > 0 ? h.beat_frames : BeatFrames(tempo_bpm_);
        loop_tempo_bpm_ = h.tempo_bpm > 0.f ? h.tempo_bpm
                          : (loop_bf_ > 0 ? sr_ * 60.f / (float)loop_bf_ : tempo_bpm_);
        loop_start_beat_ = 0;
        loop_end_beat_ = loop_bf_ > 0 ? (int)(h.length_frames / loop_bf_) : 1;
        if(loop_end_beat_ < 1) loop_end_beat_ = 1;
        // (reserved[0] bit 0, controls-31: auto loop found a beat. Layers
        // no longer go onto it, controls-32, so it isn't read back.)
        loop_beat_found_ = false;
        // controls-40: the loop's auto beat strength (older files: 75%).
        beat_str_ = h.beat_str ? (float)(h.beat_str - 1) * .01f : kAutoBeatStrength;
        beat_orig_ = nullptr;
        // (controls-48: a fade kept before the fade was the levels' age
        // isn't read; the levels play by age like any loop.)
        if(h.loop_vol > 0.f) loop_vol_target_ = daisysp::fclamp(h.loop_vol, 0.f, 1.f);
        loop_speed_eff_ = 1.f;
        loop_speed_target_ = 1.f;
        loop_pause_pending_ = false;
        loop_cycles_ = 0; // controls-45: a bent layer starts on its first pass
        loop_scrub_ = 0.f;
        loop_scrub_turns_ = 0.f;
        close_pending_ = false;
        loop_trim_pending_ = false;
        lvl_count_ = (int)h.count;
        for(int i = 0; i < lvl_count_; i++)
        {
            const KidLayerHdrLevel e = KidHdrLevel(h, i);
            LvlVol(i) = LayerVolFromCode(*e.vol);
            LayerFx& x = lfx_[BufIdx(lvl_mem_[i])];
            x.page = (uint8_t)(*e.page % kFxPages); // a version 1 file: zeros, none
            {
                const int b = BufIdx(lvl_mem_[i]);
                bend_rate_[b] = bend_want_[b] = BendFromCode(*e.bend);
                bend_off_[b] = 0.0;
                bend_snap_[b] = 0;
                bend_dip_[b] = 1.f;
            }
            for(int p = 0; p < kFxPages; p++)
                x.amt[p] = x.cur[p] = e.amt[p] ? (float)(e.amt[p] - 1) * (1.f / 254.f)
                                               : FxNeutral(p);
        }
        fx_gen_++;
        ReopenLayerLengths(h); // controls-53
        uint16_t mask = (uint16_t)(h.mask & ((1u << lvl_count_) - 1u));
        lay_overdub_ = nullptr;
        loop_.mem = lvl_mem_[0];
        loop_.length_frames = h.length_frames;
        lay_mask_ = mask;
        loop_pad_ = reopen_slot_; // controls-35: its key's loop, as kept
        loop_changed_ = false;
        const bool kept = reopen_slot_ == kLoopKeepSlot; // controls-72: unsaved, stopped
        if(kept) loop_pad_ = -1;
        if(reopen_lslot_)
        {
            // controls-89: a loop slot's loop, as saved; no key holds it.
            loop_pad_ = -1;
            loop_lslot_ = reopen_slot_;
            reopen_lslot_ = false;
        }
        int on = 0;
        for(int i = 0; i < lvl_count_; i++) if(mask & (1u << i)) on++;
        lvl_on_ = on;
        PostLayerPlan();
        ComputeLoopPeaks();
        std::atomic_signal_fence(std::memory_order_seq_cst);
        loop_state_ = kept ? KidLoopState::PAUSED : KidLoopState::PLAYING;
        reopen_active_ = false;
        reopen_count_ = reopen_count_ + 1;
        char line[96];
        const uint32_t kb = (uint32_t)((uint64_t)h.count * h.length_frames * 4 / 1024);
        snprintf(line, sizeof(line), "loop key %d reopened: %lu levels%s, %d takes, %lu KB in %lu ms\r\n",
                 reopen_slot_ + 1, (unsigned long)h.count, reopen_flat_ ? " (mix only)" : "", reopen_takes_,
                 (unsigned long)kb, (unsigned long)(daisy::System::GetNow() - reopen_t0_));
        QueueLog(line);
    }
    // controls-78 (Steve Dec 16: "blinks that indicate saves should not be
    // fixed length"): pending from the request on, through any bake or
    // mixdown before the write, until the card is done.
    inline bool StorePending() const { return store_active_ || store_request_slot_ >= 0 || tap_save_slot_ >= 0; }
    // Slot-load progress (MainLoop loads kid_01..kid_25.wav at boot).
    // Returns the number of slots processed so far (0..25); 25 = done.
    // The UI shows this as a progress bar while loading, so the device
    // doesn't look frozen on a static frame while the SD card is read.
    inline int GetLoadProgress() const { return load_slot_; }
    // Fine-grained load progress (0.0..25.0): slots done plus the fraction
    // of the current slot already read. The bar uses this — a large file
    // in one slot loads chunk-by-chunk (16k frames per PollSlotLoad pass),
    // and the slot-count alone would sit still for seconds while it does.
    // load_frames_read_ resets to 0 when a file is opened; load_data_bytes_
    // is that file's total data size from its WAV header.
    inline float GetLoadProgressFrac() const
    {
        float p = (float)load_slot_;
        if(load_slot_ < (int)kKidNumSlots && load_data_bytes_ > 0)
            p += (float)(load_frames_read_ * 4) / (float)load_data_bytes_;
        return p;
    }
    inline bool IsLoadingSlots() const { return load_slot_ < (int)kKidNumSlots; }

    // ---- slot metadata file (kid_meta.dat) -----------------------------------
    // Per-slot source, sound boundaries, trims and waveform peaks. Written
    // on every store/clear; read once at boot. A missing/corrupt file means
    // "all slots empty" (v1 cards: existing WAVs load as mic slots).
    //
    // FIX (Dec 2, 2026 — boot freeze): SaveSlotMeta() does synchronous
    // FatFS I/O (f_open/f_write/f_sync/f_close), but FatFS is configured
    // non-reentrant (_FS_REENTRANT 0) and SDMMC I/O must never run inside
    // the audio ISR. KidPage::Draw() calls MaybeSaveTrim/Env/SampleVol,
    // which called SaveSlotMeta() directly — and Draw() runs inside
    // ui.Process(), invoked from BOTH the AudioCallback ISR and MainLoop.
    // At boot, KidPage::Init calls ApplyKnob(1)/(2), which sets
    // trim_dirty_ for the (empty) selected slot; 1 s later MaybeSaveTrim
    // fired, and when that Draw happened to run in the ISR, the SD write
    // hung/corrupted FatFS, the ISR never returned cleanly, Draw stopped,
    // and the DMA kept outputting the last LED frame (all LEDs stuck solid
    // white/purple, device unresponsive). The fix: the UI only *requests*
    // a save (sets a flag — safe from any context); the actual file I/O
    // happens in PollSaveMeta(), called from MainLoop only.
    // Request a deferred metadata save (safe from ISR or main loop).
    void RequestSaveSlotMeta(const char* why = "ui")
    {
        save_reason_ = why;
        save_meta_pending_ = true;
    }
    // ---- kid_log.txt (debug, Dec 3; off unless KID_LOG) -------------------
    // Settings weren't surviving a power cycle on Steve's device and the
    // card gave no clue why, so this build writes a short log: a line at
    // every boot (build tag, what the meta load found), one when the
    // slots finish loading, one for every settings save (why, and ok or
    // the failing step), and one when a settings change had no slot to
    // be kept on. QueueLog is safe from any context (the UI's Draw runs
    // in the audio ISR); the lines are written from the main loop.
    static constexpr const char* kKidFwTag = "controls-123"; // the build, in the card log (bump with each build)
    void QueueLog(const char* line)
    {
#if !KID_LOG
        (void)line;
        return;
#endif
        const int i = log_q_head_;
        const int next = (i + 1) % kLogQueue;
        if(next == log_q_tail_)
            return; // full: drop
        strncpy(log_q_[i], line, sizeof(log_q_[i]) - 1);
        log_q_[i][sizeof(log_q_[i]) - 1] = 0;
        log_q_head_ = next;
    }
    void PollLog()
    {
        while(log_q_tail_ != log_q_head_)
        {
            AppendLog(log_q_[log_q_tail_]);
            log_q_tail_ = (log_q_tail_ + 1) % kLogQueue;
        }
        if(!load_logged_ && !IsLoadingSlots())
        {
            load_logged_ = true;
            int n = 0;
            for(size_t s = 0; s < kKidNumSlots; s++)
                if(SlotHasRecording((int)s)) n++;
            char line[80];
            snprintf(line, sizeof(line), "slots loaded: %d with a recording, selected slot %d\r\n",
                     n, selected_slot_ + 1);
            AppendLog(line);
        }
    }
    // Main loop only: perform a pending metadata save. Never call this
    // from Draw() / the audio ISR — it does synchronous FatFS I/O.
    // A failed save is retried (2 s apart, up to 3 more tries) so a
    // passing SD hiccup doesn't lose the settings.
    void PollSaveMeta()
    {
        PollLog();
        PollLoadLog(); // controls-92
        const uint32_t now = daisy::System::GetNow();
        if(tap_save_slot_ >= 0)
        {
            // controls-99: a tap save (TapSaveSettings), now on the card.
            const int s = tap_save_slot_;
            save_reason_ = "tap save";
            save_meta_pending_ = false; // this write carries any other change too
            const bool saved = SaveSlotMetaOrRetry();
            SetStoreResult(saved ? StoreResult::OK : StoreResult::FAIL, s,
                           now + (saved ? kStoreOkMs : kStoreFailMs));
            tap_save_slot_ = -1;
        }
        if(save_meta_pending_)
        {
            save_meta_pending_ = false;
            meta_retries_ = 0;
            if(!SaveSlotMeta())
                meta_retry_at_ = now + 2000, meta_retries_ = 1;
        }
        else if(meta_retries_ > 0 && (int32_t)(now - meta_retry_at_) >= 0)
        {
            if(SaveSlotMeta() || meta_retries_ >= 3)
                meta_retries_ = 0;
            else
                meta_retry_at_ = now + 2000, meta_retries_++;
        }
    }
    // Save now; on failure, retry from PollSaveMeta.
    bool SaveSlotMetaOrRetry()
    {
        // controls-110: three tries now before the save counts as failed.
        if(SaveSlotMeta() || SaveSlotMeta() || SaveSlotMeta())
            return true;
        meta_retry_at_ = daisy::System::GetNow() + 2000;
        meta_retries_ = 1;
        return false;
    }
    // The last metadata save failed recently: the page shows the CHOMPI
    // LED red for 3 s, so a lost save is visible.
    inline bool MetaSaveFailedRecently(uint32_t now) const
    {
        return meta_fail_until_ != 0 && (int32_t)(meta_fail_until_ - now) > 0;
    }
    inline bool MetaSaveFailedRecently(uint32_t now, uint32_t* until) const
    {
        *until = meta_fail_until_;
        return MetaSaveFailedRecently(now);
    }
    inline uint32_t GetMetaSaveFailCount() const { return meta_fail_count_; }
    // The file object and the write buffer are members, not locals
    // (Dec 3, Steve: "i don't think the metadata is saving"). The Daisy's
    // stack is in DTCM, and the SD card's DMA cannot reach DTCM: a local
    // FIL (whose sector buffer the card reads and writes) and a 3 KB
    // local struct written whole made every save fail on the device, and
    // the load at boot then found no valid file, so every slot came back
    // with default trims, volume, envelope, speed, FX and no pitch. The
    // engine lives in AXI SRAM, which the DMA can reach.
    // Saved the way the slot WAVs are (Dec 3, Steve: the meta file was
    // 0 bytes on his card): written to kid_meta.tmp in small pieces, so
    // every byte goes through FatFS's own sector buffer (the path the
    // WAV header takes) rather than straight from this struct; synced,
    // closed, read back and compared; only then renamed over
    // kid_meta.dat. A failed save leaves the old file as it was, is
    // retried, shows red on CHOMPI, and adds a line to kid_log.txt
    // saying which step failed and FatFS's code. Returns true when the
    // file on the card matches.
    bool SaveSlotMeta()
    {
        KidMetaFile& mf = meta_buf_;
        memcpy(mf.magic, "KIDM", 4);
        mf.version = 6;
        mf.reserved[0] = mf.reserved[1] = mf.reserved[2] = 0;
        // controls-44: the last saved key, + 1 (0 = none). Older files
        // wrote 0 here, so they load as none.
        mf.reserved[0] = (uint8_t)(last_saved_slot_ + 1);
        for(size_t s = 0; s < kKidNumSlots; s++)
        {
            KidSlotMetaFile& d = mf.slots[s];
            const KidSlotMeta& m = slot_meta_[s];
            d.source = (uint8_t)m.source;
            d.has_sound = m.has_sound ? 1 : 0;
            d.sound_start = m.sound_start;
            d.sound_end = m.sound_end;
            d.start_trim = m.start_trim;
            d.end_trim = m.end_trim;
            for(size_t i = 0; i < kKidWaveSlices; i++)
                d.wave_peaks[i] = m.wave_peaks[i];
            d.has_pitch = m.has_pitch ? 1 : 0;
            d.reserved_pitch = m.chord ? 1 : 0; // controls-79: a chord's root
            d.pitch_freq = m.pitch_freq;
            d.pitch_cents = m.pitch_cents;
            d.volume = m.volume;
            d.attack = m.attack;
            d.decay = m.decay;
            d.speed_knob = m.settings.speed_knob;
            d.fx_page = m.settings.fx_page;
            d.fx_bypass = m.settings.fx_bypass;
            d.reserved_fx[0] = d.reserved_fx[1] = 0;
            for(int i = 0; i < 4; i++)
                d.fx_amount[i] = m.settings.fx_amount[i];
            // controls-87: a key's unsaved edits live only in RAM; the card
            // keeps what was saved.
            if(pend_[s].on && pend_[s].parked)
            {
                const KidPendEdit& pe = pend_[s];
                d.start_trim = pe.sv_st;
                d.end_trim = pe.sv_et;
                d.attack = pe.sv_atk;
                d.decay = pe.sv_dec;
                d.speed_knob = pe.sv_speed;
            }
        }
        const uint8_t* bytes = (const uint8_t*)&mf;
        const UINT total = (UINT)sizeof(mf);
        const UINT piece = 128; // well under a sector: always buffered
        FIL& f = meta_file_;
        FRESULT fr = f_open(&f, "kid_meta.tmp", FA_CREATE_ALWAYS | FA_WRITE);
        if(fr != FR_OK)
            return MetaSaveFailed("open", fr);
        for(UINT off = 0; off < total; off += piece)
        {
            const UINT n = (total - off) < piece ? (total - off) : piece;
            UINT bw = 0;
            fr = f_write(&f, bytes + off, n, &bw);
            if(fr != FR_OK || bw != n)
            {
                f_close(&f);
                return MetaSaveFailed("write", fr);
            }
        }
        fr = f_sync(&f);
        if(fr != FR_OK)
        {
            f_close(&f);
            return MetaSaveFailed("sync", fr);
        }
        fr = f_close(&f);
        if(fr != FR_OK)
            return MetaSaveFailed("close", fr);
        // Read it back: the card must hold exactly what was written.
        fr = f_open(&f, "kid_meta.tmp", FA_READ);
        if(fr != FR_OK)
            return MetaSaveFailed("reopen", fr);
        for(UINT off = 0; off < total; off += piece)
        {
            const UINT n = (total - off) < piece ? (total - off) : piece;
            UINT br = 0;
            fr = f_read(&f, meta_check_, n, &br);
            if(fr != FR_OK || br != n || memcmp(meta_check_, bytes + off, n) != 0)
            {
                f_close(&f);
                return MetaSaveFailed(fr != FR_OK ? "readback" : "verify", fr);
            }
        }
        f_close(&f);
        // Publish: the checked file replaces the old one.
        // kid_meta.dat, never .bin: the bootloader flashes the first
        // *.bin in the card's top folder, so an old kid_meta.bin listed
        // before CHOMPI.bin blocked every firmware update (Dec 4: white
        // eyes after flashing). The old name is removed once saved.
        f_unlink("kid_meta.dat");
        fr = f_rename("kid_meta.tmp", "kid_meta.dat");
        if(fr == FR_OK)
            f_unlink("kid_meta.bin");
        if(fr != FR_OK)
            return MetaSaveFailed("rename", fr);
        meta_fail_until_ = 0;
        {
            char line[80];
            snprintf(line, sizeof(line), "save (%s): ok, %u bytes\r\n",
                     save_reason_ ? save_reason_ : "?", (unsigned)total);
            AppendLog(line);
        }
        return true;
    }
    bool MetaSaveFailed(const char* step, FRESULT fr)
    {
        meta_fail_count_++;
        meta_fail_until_ = daisy::System::GetNow() + kFaultMs;
        if(meta_fail_until_ == 0) meta_fail_until_ = 1;
        // controls-110: in kid_log.txt always, once the card takes it.
        snprintf(lt_log_, sizeof(lt_log_), "save (%s): FAILED at %s, code %d (#%lu)\r\n",
                 save_reason_ ? save_reason_ : "?", step, (int)fr,
                 (unsigned long)meta_fail_count_);
        lt_log_tries_ = 20;
        lt_log_at_ = daisy::System::GetNow();
        return false;
    }
    // controls-92 (Steve Dec 20: "Add the logging"): how hard the audio
    // interrupt works, on the card in kid_load.txt: every 10 s a line with
    // the average and the peak share of an audio block it used, and how
    // many pad chains and loop layers were playing at the peak; plus the
    // peak since power on. A peak at 100% or more is a block that ran
    // late (a crackle). Written only while nothing else uses the card
    // (no recording, save, load, long take, song or streamed sound), so it
    // never holds anything up. Capped at 64 KB.
    KID_SMALL void PollLoadLog()
    {
        if(!card_ok_ || load_blocks_ == 0) return;
        const uint32_t now = daisy::System::GetNow();
        if(load_log_ms_ == 0) { load_log_ms_ = now; return; }
        if(now - load_log_ms_ < 10000) return;
        if(recording_ || prerolling_ || store_active_ || store_request_slot_ >= 0 || lt_mode_ != 0
           || LoopCopyBusy() || dry_writing_ || dry_loading_ || IsLoadingSlots() || IsBaking())
            return;
        for(size_t c = 0; c < kKidMaxStreams; c++)
            if(streams_[c].state != KidStreamChannel::State::FREE) return;
        const uint32_t n = load_blocks_;
        const double sum = load_sum_;
        const float pk = load_peak_;
        const int pp = load_peak_pads_, pl = load_peak_layers_;
        const int pn = load_peak_notes_, mn = load_most_notes_;
        const float pc = load_peak_cubic_;
        const uint32_t sh = load_shed_;
        load_most_notes_ = 0;
        load_shed_ = 0;
        const uint32_t tg = load_peak_tag_;
        load_blocks_ = 0;
        load_sum_ = 0.0;
        load_peak_ = 0.f;
        load_log_ms_ = now;
        char line[256];
        if(!load_log_started_)
        {
            snprintf(line, sizeof(line), "--- boot, firmware %s, up to %d pad chains ---\r\n", kKidFwTag, kKidPadFxChains);
            AppendLoadLog(line);
            load_log_started_ = true;
        }
        // controls-93: what the peak block was doing: a note starting, a
        // pad chain starting, one taken from an older pad, the focus
        // moving to another pad, a reverb being cleared, a loop or layer
        // closing, the main loop busy reading or copying audio.
        char what[64];
        what[0] = 0;
        static const char* const names[] = {"note", "chain", "steal", "focus", "clear", "loop", "main"};
        for(int b = 0; b < 7; b++)
            if(tg & (1u << b))
            {
                strncat(what, what[0] ? " " : "; ", sizeof(what) - strlen(what) - 1);
                strncat(what, names[b], sizeof(what) - strlen(what) - 1);
            }
        // controls-94: and its two biggest parts: the buttons read, the
        // note list, the notes, the effects (pad chains), the loop, the
        // master echo and reverb, the input and recording, the output.
        static const char* const parts[kLoadParts] = {"keys", "start", "notes", "fx", "loop", "master", "rec", "out"};
        char where[40];
        where[0] = 0;
        {
            float pt[kLoadParts];
            for(int i = 0; i < kLoadParts; i++) pt[i] = load_peak_part_[i];
            for(int r = 0; r < 2; r++)
            {
                int bi = 0;
                for(int i = 1; i < kLoadParts; i++) if(pt[i] > pt[bi]) bi = i;
                if(pt[bi] < .05f) break;
                char one[20];
                snprintf(one, sizeof(one), "%s%s %d%%", r ? ", " : " [", parts[bi], (int)(pt[bi] * 100.f + .5f));
                strncat(where, one, sizeof(where) - strlen(where) - 1);
                pt[bi] = 0.f;
            }
            if(where[0]) strncat(where, "]", sizeof(where) - strlen(where) - 1);
        }
        snprintf(line, sizeof(line),
                 "%lus: avg %d%% peak %d%%%s (%d pads, %d layers, %d notes, %d.%d cubic%s) | notes at most %d, cut %lu | since on: peak %d%% (%d pads, %d layers), late blocks %lu\r\n",
                 (unsigned long)(now / 1000), (int)(100.0 * sum / (double)(n ? n : 1) + .5),
                 (int)(pk * 100.f + .5f), where, pp, pl, pn, (int)pc, (int)(pc * 10.f + .5f) % 10, what, mn, (unsigned long)sh, (int)(load_boot_peak_ * 100.f + .5f),
                 (int)load_boot_pads_, (int)load_boot_layers_, (unsigned long)load_over_);
        AppendLoadLog(line);
    }
    bool AppendLoadLog(const char* line)
    {
        FIL& f = log_file_;
        if(f_open(&f, "kid_load.txt", FA_OPEN_ALWAYS | FA_WRITE) != FR_OK)
            return false;
        bool ok = true;
        if(f_size(&f) < 65536)
        {
            f_lseek(&f, f_size(&f));
            const UINT n = (UINT)strlen(line);
            const UINT m = n < sizeof(log_buf_) ? n : sizeof(log_buf_);
            UINT bw = 0;
            memcpy(log_buf_, line, m);
            ok = f_write(&f, log_buf_, m, &bw) == FR_OK;
        }
        return f_close(&f) == FR_OK && ok;
    }
    // A short text log on the card (kid_log.txt), for problems that are
    // otherwise invisible. Capped at 16 KB. Main loop only.
    bool AppendLog(const char* line, bool always = false)
    {
        (void)always;
#if !KID_LOG
        if(!always)
            return true;
#endif
        FIL& f = log_file_;
        if(f_open(&f, "kid_log.txt", FA_OPEN_ALWAYS | FA_WRITE) != FR_OK)
            return false;
        bool ok = true;
        if(f_size(&f) < 16384)
        {
            f_lseek(&f, f_size(&f));
            const UINT n = (UINT)strlen(line);
            UINT bw = 0;
            memcpy(log_buf_, line, n < sizeof(log_buf_) ? n : sizeof(log_buf_));
            ok = f_write(&f, log_buf_, n < sizeof(log_buf_) ? n : sizeof(log_buf_), &bw) == FR_OK;
        }
        return f_close(&f) == FR_OK && ok;
    }
    // kid_meta.dat, or kid_meta.tmp if a save was cut off between
    // removing the old file and renaming the new one (the tmp was
    // already checked by then).
    bool LoadSlotMeta()
    {
        char line[96];
        snprintf(line, sizeof(line), "--- boot, firmware %s ---\r\n", kKidFwTag);
        AppendLog(line);
        if(LoadSlotMetaFrom("kid_meta.dat"))
            return true;
        if(LoadSlotMetaFrom("kid_meta.tmp"))
            return true;
        return LoadSlotMetaFrom("kid_meta.bin"); // the old name
    }
    // One line per load attempt: what the file held and what was used.
    bool MetaLoadResult(const char* name, const char* what, long a, long b, bool ok)
    {
        char line[96];
        snprintf(line, sizeof(line), "load %s: %s (%ld, %ld)\r\n", name, what, a, b);
        AppendLog(line);
        if(!ok)
            for(size_t s = 0; s < kKidNumSlots; s++)
                slot_meta_[s] = KidSlotMeta();
        return ok;
    }
    KID_OS bool LoadSlotMetaFrom(const char* name)
    {
        for(size_t s = 0; s < kKidNumSlots; s++)
            slot_meta_[s] = KidSlotMeta();
        FIL& f = meta_file_; // not a local: see SaveSlotMeta
        const FRESULT ofr = f_open(&f, name, FA_READ);
        if(ofr != FR_OK)
            return MetaLoadResult(name, "can't open, code/size", (long)ofr, 0, false);
        const long fsize = (long)f_size(&f);
        // Header first (magic + version), so a v1 file (shorter slots)
        // is read with the v1 layout instead of failing the size check.
        uint8_t hdr[8];
        UINT br = 0;
        if(f_read(&f, hdr, 8, &br) != FR_OK || br != 8
           || memcmp(hdr, "KIDM", 4) != 0)
        {
            f_close(&f);
            return MetaLoadResult(name, "no valid header; size, bytes read", fsize, (long)br, false);
        }
        const uint8_t version = hdr[4];
        last_saved_slot_ = (int)hdr[5] - 1;
        if(last_saved_slot_ >= (int)kKidNumSlots) last_saved_slot_ = -1;
        if(version < 1 || version > 6)
        {
            f_close(&f);
            return MetaLoadResult(name, "unknown version; size, version", fsize, (long)version, false);
        }
        for(size_t s = 0; s < kKidNumSlots; s++)
        {
            KidSlotMeta& m = slot_meta_[s];
            if(version == 1)
            {
                KidSlotMetaFileV1 d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return MetaLoadResult(name, "cut short; size, at slot", fsize, (long)s + 1, false);
                }
                m.source = (KidSlotSource)d.source;
                if(m.source != KidSlotSource::MIC && m.source != KidSlotSource::LOOP)
                    m.source = KidSlotSource::EMPTY;
                m.has_sound = d.has_sound != 0;
                m.sound_start = d.sound_start;
                m.sound_end = d.sound_end;
                m.start_trim = d.start_trim;
                m.end_trim = d.end_trim;
                for(size_t i = 0; i < kKidWaveSlices; i++)
                    m.wave_peaks[i] = d.wave_peaks[i];
                m.file_frames = 0; // set from the WAV header at load
                m.has_pitch = false; // v1 had no pitch detection
                m.pitch_freq = 0.f;
                m.pitch_cents = 0.f;
                m.volume = 1.f; // v1 had no per-slot volume
                m.attack = 0.f; // v1 had no envelope
                m.decay = kKidDecayDefSec;
            }
            else if(version == 2)
            {
                KidSlotMetaFileV2 d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return MetaLoadResult(name, "cut short; size, at slot", fsize, (long)s + 1, false);
                }
                m.source = (KidSlotSource)d.source;
                if(m.source != KidSlotSource::MIC && m.source != KidSlotSource::LOOP)
                    m.source = KidSlotSource::EMPTY;
                m.has_sound = d.has_sound != 0;
                m.sound_start = d.sound_start;
                m.sound_end = d.sound_end;
                m.start_trim = d.start_trim;
                m.end_trim = d.end_trim;
                for(size_t i = 0; i < kKidWaveSlices; i++)
                    m.wave_peaks[i] = d.wave_peaks[i];
                m.file_frames = 0; // set from the WAV header at load
                m.has_pitch = d.has_pitch != 0;
                m.chord = d.reserved_pitch == 1 ? 1 : 0;
                m.pitch_freq = d.pitch_freq;
                m.pitch_cents = d.pitch_cents;
                m.volume = 1.f; // v2 had no per-slot volume
                m.attack = 0.f; // v2 had no envelope
                m.decay = kKidDecayDefSec;
            }
            else if(version == 3) // volume appended; no envelope yet
            {
                KidSlotMetaFileV3 d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return MetaLoadResult(name, "cut short; size, at slot", fsize, (long)s + 1, false);
                }
                m.source = (KidSlotSource)d.source;
                if(m.source != KidSlotSource::MIC && m.source != KidSlotSource::LOOP)
                    m.source = KidSlotSource::EMPTY;
                m.has_sound = d.has_sound != 0;
                m.sound_start = d.sound_start;
                m.sound_end = d.sound_end;
                m.start_trim = d.start_trim;
                m.end_trim = d.end_trim;
                for(size_t i = 0; i < kKidWaveSlices; i++)
                    m.wave_peaks[i] = d.wave_peaks[i];
                m.file_frames = 0; // set from the WAV header at load
                m.has_pitch = d.has_pitch != 0;
                m.chord = d.reserved_pitch == 1 ? 1 : 0;
                m.pitch_freq = d.pitch_freq;
                m.pitch_cents = d.pitch_cents;
                m.volume = daisysp::fclamp(d.volume, 0.f, 3.f);
                m.attack = 0.f; // v3 had no envelope
                m.decay = kKidDecayDefSec;
            }
            else if(version == 4) // attack/decay appended
            {
                KidSlotMetaFileV4 d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return MetaLoadResult(name, "cut short; size, at slot", fsize, (long)s + 1, false);
                }
                m.source = (KidSlotSource)d.source;
                if(m.source != KidSlotSource::MIC && m.source != KidSlotSource::LOOP)
                    m.source = KidSlotSource::EMPTY;
                m.has_sound = d.has_sound != 0;
                m.sound_start = d.sound_start;
                m.sound_end = d.sound_end;
                m.start_trim = d.start_trim;
                m.end_trim = d.end_trim;
                for(size_t i = 0; i < kKidWaveSlices; i++)
                    m.wave_peaks[i] = d.wave_peaks[i];
                m.file_frames = 0; // set from the WAV header at load
                m.has_pitch = d.has_pitch != 0;
                m.chord = d.reserved_pitch == 1 ? 1 : 0;
                m.pitch_freq = d.pitch_freq;
                m.pitch_cents = d.pitch_cents;
                m.volume = daisysp::fclamp(d.volume, 0.f, 3.f);
                m.attack = daisysp::fclamp(d.attack, 0.f, kKidAttackMaxSec);
                m.decay = daisysp::fclamp(d.decay, kKidDecayMinSec,
                                          kKidDecayMaxSec);
                // v4 had no per-slot speed/FX: defaults.
            }
            else // version 5 and 6: per-slot speed and FX appended
            {
                KidSlotMetaFile d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return MetaLoadResult(name, "cut short; size, at slot", fsize, (long)s + 1, false);
                }
                m.source = (KidSlotSource)d.source;
                if(m.source != KidSlotSource::MIC && m.source != KidSlotSource::LOOP)
                    m.source = KidSlotSource::EMPTY;
                m.has_sound = d.has_sound != 0;
                m.sound_start = d.sound_start;
                m.sound_end = d.sound_end;
                m.start_trim = d.start_trim;
                m.end_trim = d.end_trim;
                for(size_t i = 0; i < kKidWaveSlices; i++)
                    m.wave_peaks[i] = d.wave_peaks[i];
                m.file_frames = 0;
                m.has_pitch = d.has_pitch != 0;
                m.chord = d.reserved_pitch == 1 ? 1 : 0;
                m.pitch_freq = d.pitch_freq;
                m.pitch_cents = d.pitch_cents;
                m.volume = daisysp::fclamp(d.volume, 0.f, 3.f);
                m.attack = daisysp::fclamp(d.attack, 0.f, kKidAttackMaxSec);
                m.decay = daisysp::fclamp(d.decay, kKidDecayMinSec,
                                          kKidDecayMaxSec);
                m.settings.speed_knob = daisysp::fclamp(d.speed_knob, 0.f, kKnobTop);
                m.settings.fx_page = d.fx_page % 4;
                m.settings.fx_bypass = d.fx_bypass ? 1 : 0;
                for(int i = 0; i < 4; i++)
                    m.settings.fx_amount[i] = daisysp::fclamp(d.fx_amount[i], 0.f, 1.f);
            }
        }
        f_close(&f);
        // Version 6 (controls-41): knob 1 always holds the autotune on a
        // pitched sound, since a per-key pad now divides its whole notes
        // back out. A pitched sound saved before at plain 1x (recorded in
        // per-key mode, or before autotune) was never bent: it gets the
        // autotune, so its pad plays its nearest note and the chromatic
        // keys play their notes.
        // A bent one is pulled onto its nearest note (Steve Dec 8: "all
        // tunable samples are always in tune, period").
        if(version < 6)
            for(size_t s = 0; s < kKidNumSlots; s++)
            {
                KidSlotMeta& m = slot_meta_[s];
                if(!m.has_pitch)
                    continue;
                const float tuned = MetaTunedSpeed(m);
                if(m.settings.speed_knob == .5f)
                {
                    m.settings.speed_knob = SignedSpeedToKnob(tuned);
                    continue;
                }
                bool rev = false;
                const float mag = KnobToSpeed(m.settings.speed_knob, &rev);
                const float bend = roundf(12.f * log2f(mag / tuned));
                const float snapped = tuned * powf(2.f, bend / 12.f);
                m.settings.speed_knob = SignedSpeedToKnob(rev ? -snapped : snapped);
            }
        return MetaLoadResult(name, "ok; size, version", fsize, (long)version, true);
    }

    // ---- timing display helpers (main loop) -----------------------------------
    // Waveform slices for a display target: the loop (live), the temp, or a
    // slot (RAM peaks, or the cached peaks for a streamed slot).
    enum class DisplayTarget { NONE, LOOP, TEMP, SLOT };
    KID_OS bool GetWaveformPeaks(DisplayTarget target, int slot, float* peaks)
    {
        for(size_t s = 0; s < kKidWaveSlices; s++)
            peaks[s] = 0.f;
        if(target == DisplayTarget::LOOP)
        {
            if(loop_.Empty()) return false;
            if(IsLoopSilent()) return true; // every layer off: flat
            // The cached peaks (computed when the loop closes / an
            // overdub ends). Recomputing here scanned the whole loop in
            // SDRAM on every trim-knob detent, stalling the UI loop.
            // After an overdub the cache is refreshed once, here.
            if(loop_peaks_dirty_ && loop_state_ != KidLoopState::OVERDUBBING)
            {
                loop_peaks_dirty_ = false;
                ComputeLoopPeaks();
            }
            for(size_t s = 0; s < kKidWaveSlices; s++)
                peaks[s] = loop_wave_peaks_[s];
            return true;
        }
        if(target == DisplayTarget::TEMP)
        {
            if(temp_.Empty()) return false;
            for(size_t s = 0; s < kKidWaveSlices; s++)
                peaks[s] = temp_meta_.wave_peaks[s];
            return true;
        }
        if(target == DisplayTarget::SLOT
           && slot >= 0 && slot < (int)kKidNumSlots
           && slot_meta_[slot].source != KidSlotSource::EMPTY)
        {
            for(size_t s = 0; s < kKidWaveSlices; s++)
                peaks[s] = slot_meta_[slot].wave_peaks[s];
            return true;
        }
        return false;
    }
    // Trim window of a display target, as fractions of the full recording
    // (0..1). Slices outside the window draw dark.
    void GetDisplayWindow(DisplayTarget target, int slot,
                          float* start_frac, float* end_frac) const
    {
        *start_frac = 0.f;
        *end_frac = 1.f;
        if(target == DisplayTarget::LOOP)
        {
            const size_t len = loop_.Length();
            if(len > 0)
            {
                *start_frac = (float)loop_start_frame_ / (float)len;
                *end_frac = (float)loop_end_frame_ / (float)len;
            }
        }
        else if(target == DisplayTarget::TEMP)
        {
            *start_frac = temp_meta_.start_trim;
            *end_frac = 1.f - temp_meta_.end_trim;
        }
        else if(target == DisplayTarget::SLOT
                && slot >= 0 && slot < (int)kKidNumSlots)
        {
            *start_frac = slot_meta_[slot].start_trim;
            *end_frac = 1.f - slot_meta_[slot].end_trim;
        }
    }
    // Playhead position (0..1 inside the display target's window), or -1
    // when the target isn't currently playing.
    float GetDisplayPlayhead(DisplayTarget target, int slot) const
    {
        if(target == DisplayTarget::LOOP)
        {
            if(!IsLoopPlaying()) return -1.f;
            return GetLoopPosition();
        }
        // Temp / slot: the position of the NEWEST sounding voice playing
        // that source (an older one may still be ringing out; following
        // it made the playhead jump backwards on a re-press).
        const KidVoice* best = nullptr;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(!v.active || v.sine || v.env_target <= 0.f) continue;
            const bool match =
                (target == DisplayTarget::TEMP && v.is_temp)
                || (target == DisplayTarget::SLOT && !v.is_temp && v.slot == slot);
            if(!match) continue;
            if(best == nullptr || v.seq > best->seq)
                best = &v;
        }
        if(best == nullptr || best->end_frame <= best->start_frame)
            return -1.f;
        const float p = (best->pos - best->start_frame)
                        / (best->end_frame - best->start_frame);
        return daisysp::fclamp(p, 0.f, 1.f);
    }

    // How long the newest voice playing a temp / slot target takes to play
    // its trimmed window at its speed, in seconds (0 when none plays). The
    // tape head shows only on sounds longer than 1 s (Dec 4, Steve).
    float GetDisplayPlaySeconds(DisplayTarget target, int slot) const
    {
        if(target == DisplayTarget::LOOP)
            return 0.f;
        const KidVoice* best = nullptr;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(!v.active || v.sine || v.env_target <= 0.f) continue;
            const bool match =
                (target == DisplayTarget::TEMP && v.is_temp)
                || (target == DisplayTarget::SLOT && !v.is_temp && v.slot == slot);
            if(!match) continue;
            if(best == nullptr || v.seq > best->seq)
                best = &v;
        }
        if(best == nullptr || best->end_frame <= best->start_frame)
            return 0.f;
        const float sp = fabsf(best->speed) > .01f ? fabsf(best->speed) : .01f;
        return (best->end_frame - best->start_frame) / (sr_ * sp);
    }

    // ---- the audio callback ---------------------------------------------------
    // Signal flow (per block):
    //   voices -> mix ; the voices playing what's on CHOMPI (the waiting
    //   sound, or the theremin) go through the FX first, unless the loop is
    //   picked (controls-32) ; loop playback -> loopmix (dry, through the FX
    //   only while picked; overdub writes old*0.9 + tap*0.8 at the same
    //   position) ; loop first-record and overdub write the voices as heard
    //   (the tap) ; master = mix + loopmix * loop_vol ; temp record takes the
    //   master (resample), the mic, or the line-in ; final gain (capped) +
    //   limiter -> headphone + line out. The FX is stateful and is applied
    //   exactly once per block.
    void Process(const float* const* in, float** out, size_t size)
    {
        block_frames_ = size; // controls-101: for the load log's cubic count
        // Working mix buffers (block size is 24; 64 is a safe margin).
        float mix_l[64], mix_r[64];
        float loop_l[64], loop_r[64];
        float chm_l[64], chm_r[64]; // controls-32: the voices playing what's on CHOMPI
        // controls-92: per-key, each ringing pad plays through its own
        // effect chain (PadFx); the pad in focus follows knob 4 live.
        const int fx_live = PadFxLiveSlot();
        bool chm_used = false;
        for(int c = 0; c < kKidPadFxChains; c++) pfx_[c].voices = 0;
        last_block_ = size;
        if(size > 64) size = 64;
        isr_blocks_ = isr_blocks_ + 1;
        if(aud_commit_ && aud_st_ == 2 && loop_state_ == KidLoopState::RECORDING)
            CommitTake(); // controls-114: the loop he kept
        if(pat_apply_) ApplyPattern(); // controls-114: knobs 1 to 3
        ApplyLayerPlan(); // loop layers changed in the main loop (controls-23)
        if(want_w_ != 0) // controls-53: the loop follows its longest layer
        {
            ApplyLoopWidth(want_w_);
            want_w_ = 0;
        }

        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] = 0.f;
            mix_r[i] = 0.f;
            chm_l[i] = 0.f;
            chm_r[i] = 0.f;
            for(int c = 0; c < kKidPadFxChains; c++) pfx_[c].l[i] = pfx_[c].r[i] = 0.f;
            loop_l[i] = 0.f;
            loop_r[i] = 0.f;
        }

        // --- voices (dry) ---
        cyc_[1] = KID_CYC();
        for(size_t v = 0; v < kKidMaxPoly; v++)
        {
            KidVoice& voice = voices_[v];
            if(!voice.active && voice.env < .001f)
                continue;
            // Per-slot envelope, read live (a playing voice's tail
            // follows knobs 2/3 on the envelope page). Attack = rise
            // rate at voice start; decay = fall rate on release (sine /
            // stopped voices) and the length of a one-shot's end fade.
            // The envelope is smoothed PER SAMPLE: stepping it once per
            // 24-sample block put a small jump in the level at every block
            // boundary (zipper clicks on attack and release). Attack 0 is
            // immediate apart from a 2 ms de-click floor. A voice cut short
            // by a retrigger releases in kKidFastReleaseSec.
            const KidSlotMeta* emeta = (voice.slot >= 0)
                ? &slot_meta_[voice.slot]
                : (voice.is_temp ? &temp_meta_ : nullptr);
            float atk_sec = emeta ? emeta->attack : 0.f;
            float dec_sec = emeta ? emeta->decay : kKidDecayDefSec;
            if(voice.sine)
            {
                // Theremin: a soft swell in, and a release from short
                // to ringing on knob 3. dec_sec here is the fade's time
                // constant: the tone is gone (-60 dB) after about 7 of
                // them. controls-16 (Dec 4, Steve: "the theremin tone
                // doesn't stop"): it was .06 to 3.06 s, so a ringing
                // theremin took up to 20 s to die away; now it is gone in
                // about 0.15 s (short) to 4 s (ringing).
                // controls-35 (Dec 5, Steve: "more ethereal and chill"):
                // a slower swell (was .02 + .06 x wobble) and a softer
                // release (was .02 + .55 x ring^2).
                atk_sec = kSynthAtk; // controls-78: the tape synth
                dec_sec = kSynthRel;
            }
            const float a = (atk_sec <= 0.f) ? kKidAttackMinSec : atk_sec;
            const float r = voice.fast_release ? kKidFastReleaseSec
                          : voice.retemp_fade ? kKidRetempFadeSec
                          : voice.soft_rel && dec_sec < kSynthRel ? kSynthRel : dec_sec;
            const float up_coef = 1.f - expf(-1.f / (a * sr_));
            const float dn_coef = 1.f - expf(-1.f / (r * sr_));
            // One-shot end fade, in source frames (live: follows knob 3),
            // never longer than half the playback window.
            if(voice.oneshot)
            {
                const float window = voice.end_frame - voice.start_frame;
                float tail = dec_sec * sr_ * (voice.psola ? 1.f : fabsf(voice.speed));
                if(tail > window * .5f)
                    tail = window * .5f;
                voice.tail_frames = tail > 0.f ? tail : 0.f;
            }
            else
            {
                voice.tail_frames = 0.f;
            }
            // Smart sustain: while the key is held, take the tail loop
            // worked out for this sound's current trims (if it's ready
            // and the voice plays forward); after release keep the last
            // one, so letting go never jumps.
            if(kKidSmartSustain && voice.held && voice.oneshot && voice.src != nullptr)
            {
                voice.sus = false;
                const int idx = voice.is_temp ? (int)kKidNumSlots : voice.slot;
                // controls-82 (Steve Dec 17: "singing should repeat whole
                // sample, not sustain"): a sung take held replays the whole
                // take from its start (RenderPsola), never a tail loop.
                // controls-108: a single note played as grains sustains on
                // its tail like a tape note.
                if(idx >= 0 && idx <= (int)kKidNumSlots && voice.speed >= 0.f
                   && !(voice.psola && BufferSung(*voice.src)))
                {
                    const KidSustain& c = sus_cache_[idx][sus_active_[idx]];
                    const bool same = c.gen == voice.src->gen
                       && c.len == (uint32_t)voice.src->Length()
                       && c.s == (int32_t)voice.start_frame
                       && c.e == (int32_t)voice.end_frame;
                    if(c.ok && same
                       && c.le <= voice.end_frame
                       && c.ls - c.xf >= voice.start_frame)
                    {
                        voice.sus = true;
                        voice.sus_ls = c.ls + voice.sus_off;
                        voice.sus_le = c.le + voice.sus_off;
                        voice.sus_xf = c.xf;
                        voice.sus_lnk = c.lnk;
                        voice.sus_lev = c.lev;
                        // controls-70: sliding, the tail's own fade; at
                        // the end of the tail, the slow held fade.
                        voice.sus_step = voice.sus_le + c.step <= c.se ? c.step : 0.f;
                        if(voice.sus_step > 0.f) voice.sus_lnk = 0.f;
                    }
                }
            }
            // The held tail fades at the recording's own rate; when it
            // has faded away, the voice ends even with the key down.
            if(voice.sus && voice.wrapped && (voice.held || voice.tap_ring))
            {
                float k = voice.sus_lnk * (voice.psola ? 1.f : fabsf(voice.speed));
                if(voice.tap_ring)
                    k = fminf(k, -3.5065579f / (kKidTapRingSec * sr_)); // ln(.03)
                voice.sus_gain *= expf(k * (float)size);
                if(voice.sus_gain < .03f)
                {
                    voice.tap_ring = false;
                    voice.held = false;
                    voice.sus_keep = true;
                    voice.env_target = 0.f;
                }
            }
            // controls-38: its file was closed under it (renamed, or a new
            // sound): it can't wait for audio that won't come.
            if(voice.stream_ch >= 0
               && streams_[voice.stream_ch].state != KidStreamChannel::State::ACTIVE)
            {
                voice.stream_ch = -1;
                voice.active = false;
                continue;
            }
            // Per-slot volume, read live: a voice follows knob 6 while
            // it plays. Temp voices use the waiting sound's volume.
            const float slot_vol = (voice.slot >= 0) ? slot_meta_[voice.slot].volume
                                 : voice.is_temp ? temp_meta_.volume : 1.f;
            // controls-32 (Dec 5, Steve: "effects should apply to what's in
            // the chompi editor, not everything"): only CHOMPI's sound (or
            // the theremin, when CHOMPI is empty) goes through the effect.
            // controls-76 (Steve Dec 15, knob 4 went dark while the echo
            // played on): CHOMPI's effect stays on CHOMPI's sound while the
            // loop has the knobs, played live, never baked in.
            // controls-92 (Steve Dec 20: "the samples can play in parallel,
            // so it makes sense that the fx chains are parallel"): per-key,
            // a pad's notes, CHOMPI's copy of it included, go through the
            // pad's own chain, while it has an effect.
            const int pkey = VoicePadKey(voice);
            const int pc = pkey >= 0 ? PadFxFor(pkey, voice, fx_live) : -1;
            if(pc == -2) continue; // its chain is on the way (a ringing pad is let go first)
            const bool on_chompi = pkey < 0 && (voice.is_temp || voice.sine);
            if(on_chompi) chm_used = true;
            if(pc >= 0) pfx_[pc].voices++;
            float* vl = pc >= 0 ? pfx_[pc].l : on_chompi ? chm_l : mix_l;
            float* vr = pc >= 0 ? pfx_[pc].r : on_chompi ? chm_r : mix_r;
            float vpk = 0.f; // controls-78: how loud this voice is, for its key
            const float stk_c = 1.f / (kKidStackSec * sr_); // controls-119
            for(size_t i = 0; i < size; i++)
            {
                // A streamed (loop-slot) voice waits for its audio: until
                // the chunk under the play position is loaded from the card,
                // it holds its position and doesn't start its attack. (It
                // used to play silence and then jump in at full level part
                // way through — a click and a late, chopped start.)
                if(voice.stream_ch >= 0 && voice.env_target > 0.f
                   && !StreamReady(voice.stream_ch, voice.pos))
                    continue;
                const float coef =
                    (voice.env_target > voice.env) ? up_coef : dn_coef;
                voice.env += coef * (voice.env_target - voice.env);
                float s_l = 0.f, s_r = 0.f;
                RenderVoiceSample(voice, &s_l, &s_r);
                if(voice.xf_left > 0)
                    SnapCrossfade(voice, &s_l, &s_r);
                voice.stk += stk_c * (voice.stk_t - voice.stk);
                vl[i] += s_l * voice.env * slot_vol * voice.stk;
                vr[i] += s_r * voice.env * slot_vol * voice.stk;
                vpk = fmaxf(vpk, fabsf(s_l * voice.env));
            }
            if(voice.slot >= 0 && voice.slot < (int)kKidNumSlots && vpk > slot_peak_[voice.slot])
                slot_peak_[voice.slot] = vpk;
            voice.lvl = vpk > voice.lvl ? vpk : voice.lvl * .97f; // controls-80
            if(voice.env < .001f && voice.env_target == 0.f)
            {
                if(voice.stream_ch >= 0)
                {
                    MarkStreamClosing(voice.stream_ch);
                    voice.stream_ch = -1;
                }
                voice.active = false;
            }
        }

        // --- the effect: on CHOMPI's voices, or on the picked loop ---
        cyc_[2] = KID_CYC();
        // (controls-32). Voices are heard (and recorded into the loop) as
        // they sound: the dry ones plus CHOMPI's through the effect. While
        // a bake runs (fx_hold_), the effect is the bake's: all dry.
        RunPadFx(mix_l, mix_r, size, fx_live); // controls-92
        if(fx_hold_)
            ;
        else if(!chm_used && fx_live >= 0)
            IdleFx(); // its pad plays in its own chain: nothing on CHOMPI's
        else
            ApplyFx(chm_l, chm_r, size);
        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] += chm_l[i];
            mix_r[i] += chm_r[i];
        }
        // controls-51 (Steve Dec 14, finding 25): press and turn on the
        // volume knob sets how loud the keys play, not the loop. What's
        // played goes into a layer as it's heard.
        daisysp::fonepole(play_vol_, play_vol_target_, .05f);
        if(play_vol_ != 1.f)
            for(size_t i = 0; i < size; i++)
            {
                mix_l[i] *= play_vol_;
                mix_r[i] *= play_vol_;
            }
        // controls-52 (Steve Dec 14, A5 and A8: clicks on key presses in
        // the loop, static on a 3-note chord in a layer, not heard live)
        // and controls-54 (Steve Dec 14: one note in a new layer "sounds
        // like butthole", fine live). The record tap is the voices before
        // the volume knob, so a loud key goes in hotter than it's heard.
        // 52's limiter turned the gain up and down within each wave (a
        // fast release) and rounded off everything over 0.85: a loud note
        // came out fuzzy (2% distortion on a pure tone). Now the tap is
        // untouched up to what the loop can hold (a layer is kept at 0.8,
        // so 1.2 is 0.96 of full scale; the first take is kept as is, so
        // 1). Above that one gain for both sides turns it down: it looks
        // 1 ms ahead (what goes in is 1 ms late) so it's down before the
        // loud part arrives, holds 25 ms and comes back over 0.3 s, so
        // the wave keeps its shape and nothing is cut flat.
        float rec_tl[64], rec_tr[64];
        const bool rec_on = loop_state_ == KidLoopState::RECORDING
                         || loop_state_ == KidLoopState::OVERDUBBING;
        const float rec_top = loop_state_ == KidLoopState::RECORDING ? 1.f : kRecTop;
        if(rec_on)
            rec_lim_.Run(mix_l, mix_r, rec_tl, rec_tr, size, rec_top);
        else if(rec_lim_.env != 0.f)
            rec_lim_.Reset(); // the next recording starts clean
        const float* rec_l = rec_on ? rec_tl : mix_l;
        const float* rec_r = rec_on ? rec_tr : mix_r;

        PrepLayerFx(); // controls-36: each layer's own effects
        // --- looper playback (dry) + overdub write ---
        cyc_[3] = KID_CYC();
        if(fold_w_ > 0) StepFold(); // controls-94: the seam, a piece a block
        // The overdub write uses the record tap (not the loop playback),
        // so the loop never feeds back into itself. Read and write share
        // one position advance.
        if(IsLoopPlaying() && !loop_.Empty())
        {
            // Tape wind-down / wind-up: ramp the effective speed toward
            // its target (~0.5 s, linear). The pitch follows the speed,
            // like tape slowing down / speeding up. The step is computed
            // from the block size so the time is 0.5 s at any block size.
            const float ramp_step = (float)size / (sr_ * (loop_quick_stop_ ? .03f : 0.5f));
            if(loop_speed_eff_ < loop_speed_target_)
            {
                loop_speed_eff_ += ramp_step;
                if(loop_speed_eff_ > loop_speed_target_)
                    loop_speed_eff_ = loop_speed_target_;
            }
            else if(loop_speed_eff_ > loop_speed_target_)
            {
                loop_speed_eff_ -= ramp_step;
                if(loop_speed_eff_ < loop_speed_target_)
                    loop_speed_eff_ = loop_speed_target_;
            }
            // controls-46: a quick wind-up is quick once.
            if(loop_quick_stop_ && !loop_pause_pending_ && loop_speed_eff_ >= loop_speed_target_)
                loop_quick_stop_ = false;
            if(loop_pause_pending_ && loop_speed_eff_ <= 0.f)
            {
                loop_pause_pending_ = false;
                loop_quick_stop_ = false;
                loop_state_ = KidLoopState::PAUSED;
            }
            const float spd = loop_speed_glide_ * loop_speed_eff_;
            const bool overdub = (loop_state_ == KidLoopState::OVERDUBBING);
            for(size_t i = 0; i < size; i++)
            {
                float l = 0.f, r = 0.f;
                ReadLoopSample(spd, &l, &r);
                if(overdub && !od_done_ && !od_armed_)
                {
                    if(i == 0) // controls-100: a key held on keeps counting
                    {
                        bool held = false;
                        for(size_t v = 0; v < kKidMaxPoly && !held; v++)
                            held = voices_[v].active && voices_[v].env_target > 0.f;
                        od_held_ = held;
                    }
                    WriteLayerFrame(spd, rec_l[i], rec_r[i]);
                }
                loop_l[i] = l * loop_vol_;
                loop_r[i] = r * loop_vol_;
            }
        }

        // --- looper scrub while paused ---
        // Turning knob 5 while paused scrubs (like TAPE): the accumulated
        // turns become a target speed each block (each turn = 0.2x, clamped
        // to +/-2x), the effective speed slews toward it, and the playhead
        // moves at that speed — so the audio under the playhead is heard
        // and its pitch follows how fast you turn. Stop turning and it
        // slews back to silence. Resuming plays from the scrubbed position.
        if(loop_state_ == KidLoopState::PAUSED && !loop_.Empty())
        {
            const float turns = loop_scrub_turns_;
            loop_scrub_turns_ -= turns;
            const float scrub_target =
                daisysp::fclamp(turns * 0.2f, -2.f, 2.f);
            daisysp::fonepole(loop_scrub_, scrub_target, 0.02f);
            if(loop_scrub_ > -0.001f && loop_scrub_ < 0.001f)
                loop_scrub_ = 0.f;
            if(loop_scrub_ != 0.f)
            {
                for(size_t i = 0; i < size; i++)
                {
                    float l = 0.f, r = 0.f;
                    ReadLoopSample(loop_scrub_, &l, &r);
                    loop_l[i] = l * loop_vol_;
                    loop_r[i] = r * loop_vol_;
                }
            }
        }
        daisysp::fonepole(loop_vol_, loop_vol_target_, .001f);

        // --- looper first record: the record tap (the voices as heard) ---
        if(loop_state_ == KidLoopState::RECORDING)
        {
            // controls-99: a key still held counts toward the loop's
            // length; a sound only ringing on keeps it open, no longer.
            // controls-115: a recording tapped rings on through its sustain
            // (controls-112) with its key up: that is ringing, not held.
            bool held = false;
            for(size_t v = 0; v < kKidMaxPoly && !held; v++)
                held = voices_[v].active && (voices_[v].oneshot ? voices_[v].held : voices_[v].env_target > 0.f);
            if(held && !close_pending_) key_last_ = loop_.Length() + size;
            for(size_t i = 0; i < size; i++)
            {
                // controls-114: the loop, once it has come in (the take
                // goes on under it, the voices only).
                float al = 0.f, ar = 0.f;
                AudFrame(al, ar);
                loop_l[i] = al;
                loop_r[i] = ar;
                pt_w_ = pt_w_ + 1;
                if(loop_.Length() >= loop_.capacity_frames)
                {
#ifndef __arm__
                    if(loop_bars_fixed_)
                    {
                        // Full: snap to the last whole beat and close.
                        const size_t bf = BeatFrames(tempo_bpm_);
                        if(bf > 0)
                            loop_.length_frames = (loop_.Length() / bf) * bf;
                        StopLoopRecord();
                        break;
                    }
#endif
                    pt_full_ = true; // the main loop closes it
                    continue;
                }
                const size_t w = loop_.Length();
                // controls-98: a sound still playing in keeps the take open
                if(!close_pending_ && (fabsf(rec_l[i]) > kLayerSoundOn || fabsf(rec_r[i]) > kLayerSoundOn))
                    rec_last_ = w;
                loop_.mem[w * 2] = f2s16(daisysp::fclamp(rec_l[i], -1.f, 1.f));
                loop_.mem[w * 2 + 1] = f2s16(daisysp::fclamp(rec_r[i], -1.f, 1.f));
                loop_.length_frames = w + 1;
                // Always-extend close: keep recording until the next beat.
                if(close_pending_ && loop_.Length() >= close_target_frames_)
                {
                    if(close_len_ > 0 && close_len_ < loop_.length_frames)
                    {
                        if(close_fold_) // controls-51: the seam's tail over the start
                            WrapLoopTail(close_len_, loop_.length_frames, true);
                        loop_.length_frames = close_len_; // auto loop cut back
                    }
                    close_fold_ = false;
                    close_len_ = 0;
                    StopLoopRecord();
                    break;
                }
            }
        }

        cyc_[4] = KID_CYC();
        // --- master: the loop, with its echo (controls-36: the layers'
        // other effects are already on them) ---
        StepLoopFxGate(size);
        RunLoopReverb(loop_l, loop_r, size); // before the echo clears the sends
        RunLoopEcho(loop_l, loop_r, size);
        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] += loop_l[i];
            mix_r[i] += loop_r[i];
        }

        cyc_[5] = KID_CYC();
        // --- input (mic / line-in), DC-blocked ONCE per sample ---
        // The recorder and the headphone monitor both use it. Each used to
        // run the DC blockers itself, so every input sample went through
        // the filters twice — the recording came out subtly filtered.
        float in_l[64], in_r[64];
        const KidRecordSource live_src =
            recording_ ? record_source_ : preroll_source_;
        const bool capturing = recording_ || prerolling_;
        const bool input_live =
            capturing && live_src != KidRecordSource::RESAMPLE;
        if(input_live)
        {
            for(size_t i = 0; i < size; i++)
            {
                if(live_src == KidRecordSource::LINE_IN)
                {
                    in_l[i] = dcblock_line_l_.Process(in[2][i] * kKidLineGainRec);
                    in_r[i] = dcblock_line_r_.Process(in[3][i] * kKidLineGainRec);
                }
                else
                {
                    // controls-63: below 80 Hz cut (the CHOMPI's own hum
                    // near 57 Hz, heard in every take, even silence).
                    in_l[i] = in_r[i] =
                        mic_hp_.Process(dcblock_mic_.Process(in[0][i] * kKidMicGain));
                }
            }
        }

        // --- temp recording: the post-FX master (resample), the mic, or line-in ---
        // (or the CHOMPI pre-roll, into its own buffer: see BeginPreroll)
        if(recording_ || prerolling_)
        {
            KidBuffer& rb = recording_ ? temp_ : preroll_;
            const KidRecordSource rsrc = recording_ ? record_source_ : preroll_source_;
            // Record fade-in, per sample, ~20 ms to full (5 ms time
            // constant). It used to step once per block with coefficient
            // .001 — a time constant of ~1000 blocks, i.e. half a second,
            // so the first second or so of every recording swelled in
            // from near-silence instead of the intended ~20 ms de-click.
            const float rec_coef = 1.f - expf(-1.f / (.005f * sr_));
            float hf_peak = 0.f;
            uint32_t lw = live_w_; // controls-43: the live note's ring
            for(size_t i = 0; i < size; i++)
            {
                rec_env_ += rec_coef * (rec_env_target_ - rec_env_);
                if(!recording_ && rb.Length() >= rb.capacity_frames)
                {
                    prerolling_ = false;
                    break;
                }
                if(recording_ && !lt_spill_ && temp_.Length() >= temp_.capacity_frames)
                {
                    // controls-38: a hands-free take goes on, onto the card.
                    if(lt_mode_ == 1 && !lt_end_)
                        lt_spill_ = true;
                }
                if(recording_ && !lt_spill_ && temp_.Length() >= temp_.capacity_frames)
                {
                    recording_ = false;
                    temp_waiting_ = temp_.Length() > 0;
                    rec_env_target_ = 1.f;
                    // Buffer filled: auto-trim is deferred to the main loop
                    // (RunAutoTrim scans the whole buffer; never run it in
                    // the ISR). PollAutoTrim() picks it up.
                    if(temp_waiting_)
                        auto_trim_pending_ = true;
                    break;
                }
                int16_t l, r;
                if(rsrc == KidRecordSource::RESAMPLE)
                {
                    l = f2s16(daisysp::fclamp(mix_l[i] * rec_env_, -1.f, 1.f));
                    r = f2s16(daisysp::fclamp(mix_r[i] * rec_env_, -1.f, 1.f));
                }
                else if(rsrc == KidRecordSource::LINE_IN)
                {
                    l = f2s16(daisysp::fclamp(in_l[i] * rec_env_, -1.f, 1.f));
                    r = f2s16(daisysp::fclamp(in_r[i] * rec_env_, -1.f, 1.f));
                }
                else
                {
                    const float m = daisysp::fclamp(in_l[i] * rec_env_, -1.f, 1.f);
                    l = f2s16(m);
                    r = f2s16(m);
                }
                if(recording_ && live_ring_ != nullptr)
                {
                    live_ring_[lw % kKidLiveRingFrames] = (int16_t)(((int32_t)l + (int32_t)r) / 2);
                    lw++;
                }
                if(recording_ && lt_spill_)
                {
                    if(!LtPush(l, r))
                    {
                        // 60 s, or the card fell 4 s behind: the take ends.
                        recording_ = false;
                        lt_end_ = true;
                        rec_env_target_ = 1.f;
                        break;
                    }
                }
                else
                {
                    const size_t w = rb.Length();
                    rb.mem[w * 2] = l;
                    rb.mem[w * 2 + 1] = r;
                    rb.length_frames = w + 1;
                }
                {
                    const float a = fabsf((float)l) > fabsf((float)r)
                                        ? fabsf((float)l) : fabsf((float)r);
                    if(a > hf_peak) hf_peak = a;
                }
            }
            live_w_ = lw;
            if(hf_armed_ && prerolling_ && !recording_)
                HandsFreeBlock(hf_peak * (1.f / 32768.f), size);
            // controls-33: the level CHOMPI's red follows (a peak that
            // falls back over ~150 ms), from the pre-roll on, so it's
            // there the moment a hold turns into a recording.
            {
                const float pk = hf_peak * (1.f / 32768.f);
                const float held = rec_level_ * expf(-(float)size / (.15f * sr_));
                rec_level_ = pk > held ? pk : held;
            }
        }

        // --- the song (controls-38): the whole output, to the card ---
        if(lt_mode_ == 2 && !lt_end_)
        {
            for(size_t i = 0; i < size; i++)
            {
                rec_env_ += (1.f - rec_env_) * .02f; // ~1 ms de-click in
                const int16_t l = f2s16(daisysp::fclamp(mix_l[i] * rec_env_, -1.f, 1.f));
                const int16_t r = f2s16(daisysp::fclamp(mix_r[i] * rec_env_, -1.f, 1.f));
                // The first 7 s also go to the pre-roll buffer: CHOMPI's
                // preview when the song lands (CHOMPI may be playing now).
                const size_t w = preroll_.Length();
                if(w < preroll_.capacity_frames)
                {
                    preroll_.mem[w * 2] = l;
                    preroll_.mem[w * 2 + 1] = r;
                    preroll_.length_frames = w + 1;
                }
                if(!LtPush(l, r))
                {
                    lt_end_ = true;
                    break;
                }
            }
        }

        cyc_[6] = KID_CYC();
        // --- final gain (capped) + limiter -> headphone + line out ---
        // Voices simply sum, as in TAPE. There used to be a mix-bus
        // "gain compensation" here that scaled the whole mix by 1/sqrt(N)
        // for N sounding voices, added to tame clipping when a second key
        // was played. It made every held key duck each time another key
        // went down (Steve Dec 3: "something going on with volume when
        // multiple keys are played"), and the clipping it covered for is
        // gone (the onset/steal clicks were fixed separately). Headroom
        // now comes from the master cap (0.7) and the peak limiter below,
        // which only turns the mix down when it really goes past full
        // scale (many loud keys at once), then soft-limits.
        daisysp::fonepole(master_vol_, master_vol_target_, .001f);
        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] *= master_vol_;
            mix_r[i] *= master_vol_;
        }
        out_lim_.Run(mix_l, mix_r, mix_l, mix_r, size, 1.f); // controls-68
        for(size_t i = 0; i < size; i++)
        {
            const float l = mix_l[i], r = mix_r[i];
            // Keep-awake floor (controls-21, Dec 4, Steve: "after some
            // inactivity the first tap on the keyboard seems to not quite
            // land, like you caught it with volume down"). With nothing
            // playing the output was exactly zero, sample after sample;
            // a converter or amp that mutes itself on digital silence
            // then needs a moment to wake, and eats the start of the
            // first note. A dither far below hearing (about -94 dB)
            // means the output is never exact silence.
            dith_ = dith_ * 1664525u + 1013904223u;
            const float d = ((float)(dith_ >> 9) * (1.f / 8388608.f) - .5f) * kKidAwakeFloor;
            dith_ = dith_ * 1664525u + 1013904223u;
            const float d2 = ((float)(dith_ >> 9) * (1.f / 8388608.f) - .5f) * kKidAwakeFloor;
            out[0][i] = l * kKidHpGain + d;
            out[1][i] = r * kKidHpGain + d2;
            out[2][i] = l * kKidLineGain + d;
            out[3][i] = r * kKidLineGain + d2;
        }

        // Loop click (Dec 4 controls): while the first take of a loop
        // records, a soft tick in the headphones on every beat (a little
        // louder on beat 1 of each bar), so loops land on time. Headphones
        // only, after the recorder: it's never in the loop or line out.
        // (controls-113: while recording only again; 112's count-in from
        // the yellow tap went to headphones he never plugs in.)
        if(loop_state_ == KidLoopState::RECORDING)
        {
            const size_t bf = BeatFrames(tempo_bpm_);
            for(size_t i = 0; i < size && bf > 0; i++)
            {
                const size_t ph = click_frame_ % bf;
                if(ph < kClickFrames)
                {
                    const bool bar = ((click_frame_ / bf) % 4) == 0;
                    const float t = (float)ph;
                    const float c = (bar ? .06f : .035f) * expf(-t * (1.f / 90.f))
                                    * sinf(t * (TWOPI_F * 1600.f / 48000.f));
                    out[0][i] += c;
                    out[1][i] += c;
                }
                click_frame_++;
            }
        }

        // Input monitor into the headphones only, while recording from mic
        // or line-in. (Never into the mix/loop — the input is not in the
        // output path. Resample has nothing to monitor.)
        if(input_live)
        {
            const float mon = (live_src == KidRecordSource::LINE_IN)
                ? kKidLineMonitor : kKidMicMonitor;
            for(size_t i = 0; i < size; i++)
            {
                out[0][i] += in_l[i] * mon * master_vol_;
                out[1][i] += in_r[i] * mon * master_vol_;
            }
        }
    }

private:
    // ---- voice rendering ------------------------------------------------------
    // Renders one sample of a voice. The sine is stereo with the left
    // detuned slightly sharp (x1.01), like TAPE's default sample — the
    // two sides beat gently against each other instead of a flat mono
    // tone, which sounds much nicer.
    // One interpolated stereo frame from a RAM buffer (smart sustain).
    static inline void ReadSrcFrame(const KidBuffer* src, double pos,
                                    float* l, float* r)
    {
        const size_t len = src->Length();
        if(pos < 0.0)
            pos = 0.0;
        size_t i0 = (size_t)pos;
        if(i0 >= len)
            i0 = len - 1;
        const size_t i1 = (i0 + 1 < len) ? i0 + 1 : i0;
        const float f = (float)(pos - (double)i0);
        *l = ((float)src->mem[i0 * 2] * (1.f - f)
              + (float)src->mem[i1 * 2] * f) * (1.f / 32768.f);
        *r = ((float)src->mem[i0 * 2 + 1] * (1.f - f)
              + (float)src->mem[i1 * 2 + 1] * f) * (1.f / 32768.f);
    }

    // Smart sustain's read at p: evened out once round (exp(lnk * (le - p))
    // cancels the fade the recording has between p and le), crossfaded by
    // t into the same place one loop back (back = L - step).
    inline void SusRead(const KidVoice& v, double p, float t, double back, bool even,
                        float* l, float* r) const
    {
        float al, ar;
        // controls-104: a held note read fast takes the smoothed copy too.
        const float wl = 0.f, we = (float)v.src->Length() - 1.f;
        if(!MipRead(v, v.src, p < 0.0 ? 0.0 : p, wl, we, &al, &ar))
            ReadSrcFrame(v.src, p, &al, &ar);
        if(even && v.wrapped)
        {
            const float g = expf(v.sus_lev * (float)(v.sus_le - p));
            al *= g;
            ar *= g;
        }
        if(t > 0.f)
        {
            float bl, br;
            const double pb = p - back;
            if(!MipRead(v, v.src, pb < 0.0 ? 0.0 : pb, wl, we, &bl, &br))
                ReadSrcFrame(v.src, pb, &bl, &br);
            if(even)
            {
                const float g = expf(v.sus_lev * (float)(v.sus_le - p + back));
                bl *= g;
                br *= g;
            }
            al += (bl - al) * t;
            ar += (br - ar) * t;
        }
        *l = al;
        *r = ar;
    }
    // controls-78: a new note's held-note state.
    static inline void SusVary(KidVoice& v)
    {
        v.sus_ph = 0.f;
        v.sus_mod = 0.f;
        v.sus_lpa = 1.f;
        v.sus_yl = v.sus_yr = 0.f;
    }
    // Sine of x in [0, 2pi), parabolic with one refinement step: about
    // 0.1% error, a fraction of the cost of sinf.
    static inline float FastSin(float x)
    {
        const float kPi = 3.14159265f;
        if(x > kPi) x -= 2.f * kPi;
        const float B = 4.f / kPi, C = -4.f / (kPi * kPi);
        float y = B * x + C * x * fabsf(x);
        return .225f * (y * fabsf(y) - y) + y;
    }

    // Hands-free, per audio block while armed: start at a loud sound,
    // else keep the pre-roll short, and give up after 10 s of quiet.
    void HandsFreeBlock(float peak, size_t size)
    {
        KidBuffer& pb = preroll_;
        const bool listening = hf_quiet_frames_ >= kHfIgnoreFrames;
        if(listening && peak > kHfThreshold)
        {
            // Keep the last 40 ms plus this block, then make it the take.
            const size_t keep = kHfPreFrames + size;
            const size_t len = pb.Length();
            if(len > keep)
            {
                memmove(pb.mem, pb.mem + (len - keep) * 2, keep * 2 * sizeof(int16_t));
                pb.length_frames = keep;
            }
            hf_armed_ = false;
            StartTempRecord(preroll_source_);
            return;
        }
        hf_quiet_frames_ += (uint32_t)size;
        if(hf_quiet_frames_ >= kHfTimeoutFrames)
        {
            hf_armed_ = false;
            prerolling_ = false;
            rec_long_ok_ = false;
            return;
        }
        if(pb.Length() >= kHfSlideFrames)
        {
            const size_t len = pb.Length();
            memmove(pb.mem, pb.mem + (len - kHfPreFrames) * 2,
                    kHfPreFrames * 2 * sizeof(int16_t));
            pb.length_frames = kHfPreFrames;
        }
    }

    // controls-43: the old read head of a knob 1 jump, fading out under
    // the new one (linear: both read the same sound at the same spot).
    void SnapCrossfade(KidVoice& v, float* l, float* r)
    {
        const float g = (float)v.xf_left / (float)kKidSnapXfadeFrames; // the old's share
        float ol = 0.f, or_ = 0.f;
        if(v.xf_pos >= (double)v.start_frame && v.xf_pos <= (double)v.end_frame)
        {
            if(v.stream_ch >= 0)
            {
                int16_t a = 0, b = 0;
                ReadStreamFrame(v.stream_ch, (size_t)v.xf_pos, &a, &b);
                ol = (float)a * (1.f / 32768.f);
                or_ = (float)b * (1.f / 32768.f);
            }
            else if(v.sine)
                ReadSrcFrame(&synth_buf_, v.xf_pos, &ol, &or_); // controls-78
            else if(v.src != nullptr && !v.src->Empty() && v.src->gen == v.src_gen)
                ReadSrcFrame(v.src, v.xf_pos, &ol, &or_);
            ol *= v.sus_gain;
            or_ *= v.sus_gain;
        }
        *l = *l * (1.f - g) + ol * g;
        *r = *r * (1.f - g) + or_ * g;
        v.xf_pos += v.xf_speed;
        v.xf_left--;
    }
    // controls-80 (Steve Dec 17: "thinking now maybe speed dial should not
    // affect pacing, but only if it's singing ... this way you can
    // harmonoze with yourself from samples"; "ok then i think this all
    // works. go for it."): a sung take plays as grains, each two periods of
    // his voice around one of its pitch marks under a raised cosine. Time
    // (pos) runs a frame a frame, so his timing stays; grains start a
    // period apart divided by the pitch ratio, so the note moves. Where
    // the take has no note, grains are kKidMarkUnv apart at their own
    // pitch. The ratio is knob 1 times the key times the note's tuning,
    // backwards or not (a sung take always plays forwards).
    inline uint32_t MarkAt(const KidBuffer* b, uint32_t i) const { return b->marks[i] & kKidMarkFrame; }
    // the mark nearest t, from i (the last at or before t)
    inline uint32_t NearMark(const KidBuffer* b, uint32_t i, double t) const
    {
        return (i + 1 < b->nmarks && (double)MarkAt(b, i + 1) - t < t - (double)MarkAt(b, i)) ? i + 1 : i;
    }
    void StartGrain(KidVoice& v, float ratio)
    {
        const KidBuffer* b = v.src;
        const uint32_t n = b->nmarks;
        const double t = v.pos;
        if(v.mk >= n || (double)MarkAt(b, v.mk) > t)
        {
            uint32_t lo = 0, hi = n; // the last mark at or before t
            while(hi - lo > 1)
            {
                const uint32_t mid = (lo + hi) / 2;
                if((double)MarkAt(b, mid) <= t) lo = mid; else hi = mid;
            }
            v.mk = lo;
        }
        while(v.mk + 1 < n && (double)MarkAt(b, v.mk + 1) <= t) v.mk++;
        uint32_t i = NearMark(b, v.mk, t);
        const int32_t ci = (int32_t)MarkAt(b, i);
        int32_t pl = i > 0 ? ci - (int32_t)MarkAt(b, i - 1) : -1;
        int32_t pr = i + 1 < n ? (int32_t)MarkAt(b, i + 1) - ci : -1;
        if(pl < 0) pl = pr > 0 ? pr : kKidMarkUnv;
        if(pr < 0) pr = pl;
        pl = pl < 24 ? 24 : (pl > 1200 ? 1200 : pl);
        pr = pr < 24 ? 24 : (pr > 1200 ? 1200 : pr);
        // controls-110: the loop length is a whole number of periods, but
        // not of the marks there, so the first grains after a pass would
        // land up to half a period off the blend's (a comb on the upper
        // harmonics for a moment). They, and all after them, keep the
        // blend's offset off the marks, less any whole period.
        const int32_t Lr = (int32_t)lrintf(v.sus_le - v.sus_ls - v.sus_step);
        if(v.gr_jump)
        {
            v.gr_jump = false;
            uint32_t j = 0;
            {
                uint32_t lo = 0, hi = n;
                const double u = t + (double)Lr;
                while(hi - lo > 1)
                {
                    const uint32_t mid = (lo + hi) / 2;
                    if((double)MarkAt(b, mid) <= u) lo = mid; else hi = mid;
                }
                j = NearMark(b, lo, u);
            }
            int32_t o = (int32_t)MarkAt(b, j) + v.gr_mofs - Lr - ci;
            while(o > pr / 2) o -= pr;
            while(o < -pr / 2) o += pr;
            v.gr_mofs = o;
        }
        const int32_t c = ci + v.gr_mofs;
        const bool voiced = (b->marks[i] & kKidMarkVoiced) != 0;
        const float rt = voiced ? ratio : 1.f;
        const float spacing = (float)pr / rt;
        v.gr_next += spacing;
        if(b->marks[i] & kKidMarkMute) return; // a lip smack: left out
        if(v.ngr >= kKidGrains) return; // all busy: this one is skipped
        KidVoice::Grain& g = v.gr[v.ngr++];
        g.src = c - pl;
        g.lo = (int32_t)v.start_frame;
        g.hi = (int32_t)v.end_frame;
        g.ph = 0.f;
        g.inc_l = 256.f / (float)pl;
        g.inc_r = 256.f / (float)pr;
        g.g = spacing / (float)pr; // the windows overlap ratio times
        // controls-108: held round its tail, each grain evened out to the
        // loop end's level, as on tape (SusRead), so a fading note doesn't
        // swell at each pass; per grain, so the grains still sounding from
        // before a jump keep their own level.
        if(v.sus && v.wrapped && v.sus_lev != 0.f)
            g.g *= expf(v.sus_lev * (v.sus_le - (float)c));
        g.half = 0;
        // controls-109 (Steve Dec 28, 108 on the device: "now i hear the
        // attack when i try to sustain"): held, the grains blend into the
        // loop's start over its last xf frames, as tape does (SusRead), so
        // each pass doesn't jump back onto the brighter part by the pick.
        const double xs = (double)(v.sus_le - v.sus_xf);
        if(v.sus && (v.held || v.sus_keep) && v.sus_xf > 0.f && t > xs && v.ngr < kKidGrains)
        {
            float a = (float)((t - xs) / (double)v.sus_xf);
            a = a > 1.f ? 1.f : a;
            // the same grain one loop back: the loop is cut where the
            // waveform matches, so the two stay in phase
            const int32_t c2 = c - Lr;
            KidVoice::Grain& h = v.gr[v.ngr++];
            h = g;
            h.src = c2 - pl;
            h.g = spacing / (float)pr * a;
            if(v.sus_lev != 0.f)
                h.g *= expf(v.sus_lev * (v.sus_le - (float)c2));
            g.g *= 1.f - a;
        }
    }
    void RenderPsola(KidVoice& voice, float* l, float* r)
    {
        const KidBuffer* src = voice.src;
        const double start = (double)voice.start_frame, end = (double)voice.end_frame;
        if(voice.pos >= end)
        {
            if(voice.held && voice.oneshot)
            {
                voice.pos = start + (voice.pos - end);
                voice.wrapped = true;
                TrimPassWrap(voice);
            }
            else
            {
                TrimPassEnd(voice);
                voice.env_target = 0.f;
                voice.env = 0.f;
                *l = *r = 0.f;
                return;
            }
        }
        if(voice.pos < start) voice.pos = start;
        const float tm = TuneStep(voice);
        float ratio = fabsf(voice.speed) * tm;
        ratio = ratio < .25f ? .25f : (ratio > 3.f ? 3.f : ratio);
        voice.gr_next -= 1.f;
        if(voice.gr_next <= 0.f)
            StartGrain(voice, ratio);
        float al = 0.f, ar = 0.f;
        const int16_t* m = src->mem;
        const int32_t len = (int32_t)src->Length();
        for(int k = 0; k < voice.ngr;)
        {
            KidVoice::Grain& g = voice.gr[k];
            const float x = g.ph;
            const int xi = (int)x;
            const float fr = x - (float)xi;
            float w = hann_[xi] + (hann_[xi + 1] - hann_[xi]) * fr;
            if(g.half) w = 1.f - w; // the falling side
            if(g.src >= g.lo && g.src < g.hi && g.src < len)
            {
                const float ww = w * g.g;
                al += ww * (float)m[g.src * 2];
                ar += ww * (float)m[g.src * 2 + 1];
            }
            g.src++;
            g.ph += g.half ? g.inc_r : g.inc_l;
            if(g.ph >= 256.f)
            {
                if(g.half == 0) { g.half = 1; g.ph -= 256.f; g.ph *= g.inc_r / g.inc_l; }
                else { voice.gr[k] = voice.gr[--voice.ngr]; continue; }
            }
            k++;
        }
        *l = al * (voice.gm_g / 32768.f);
        *r = ar * (voice.gm_g / 32768.f);
        // The end: the decay's fade, or the held loop's seam; the slow held
        // fade.
        const float to_end = (float)(end - voice.pos);
        if(voice.oneshot && !voice.held && voice.tail_frames > 0.f && to_end < voice.tail_frames)
        {
            const float gg = to_end / voice.tail_frames;
            *l *= gg;
            *r *= gg;
        }
        // controls-82: held, the whole take repeats; a short fade at each
        // end of it, so the seam doesn't click.
        if(voice.oneshot && voice.held)
        {
            const float seam = kKidLoopSeamSec * sr_;
            const float from_start = (float)(voice.pos - start);
            float gg = to_end < seam ? to_end / seam : 1.f;
            if(voice.wrapped && from_start < seam) gg = fminf(gg, from_start / seam);
            gg = gg < 0.f ? 0.f : gg;
            *l *= gg;
            *r *= gg;
        }
        if(voice.sus_gain < 1.f)
        {
            *l *= voice.sus_gain;
            *r *= voice.sus_gain;
        }
        voice.pos += 1.0;
        // Held: round its sustain loop (whole periods of the tail), grains
        // carrying on across the jump; a pluck's loop slides on (controls-70).
        if(voice.sus && (voice.held || voice.sus_keep) && voice.pos >= (double)voice.sus_le
           && voice.sus_le > voice.sus_ls)
        {
            const float st = voice.sus_step;
            voice.pos -= (double)(voice.sus_le - voice.sus_ls - st);
            voice.sus_off += st;
            voice.sus_ls += st;
            voice.sus_le += st;
            voice.wrapped = true;
            voice.gr_jump = true;
        }
        if(voice.oneshot && !voice.held && voice.pos >= end)
        {
            voice.env_target = 0.f;
            TrimPassEnd(voice);
        }
    }
    void RenderVoiceSample(KidVoice& voice, float* l, float* r)
    {
        if(voice.sine)
        {
            // controls-78: the tape synth, read like a recording. Held, it
            // jumps back a whole number of cycles at the start of its fade,
            // so it sustains; let go (env_target 0) it plays on into it.
            const double len = (double)synth_buf_.Length();
            if(len <= 0.0)
            {
                *l = *r = 0.f;
                return;
            }
            const bool held = voice.env_target > 0.f;
            if(voice.speed >= 0.f)
            {
                if(held && voice.pos >= kSynthFlatEnd)
                    voice.pos -= kSynthLoop;
                if(voice.pos >= len - 1.0)
                {
                    voice.env_target = 0.f;
                    voice.env = 0.f;
                    *l = *r = 0.f;
                    return;
                }
            }
            else
            {
                if(held && voice.pos < kSynthFlatEnd - kSynthLoop)
                    voice.pos += kSynthLoop;
                if(voice.pos <= 0.0)
                {
                    voice.env_target = 0.f;
                    voice.env = 0.f;
                    *l = *r = 0.f;
                    return;
                }
            }
            ReadSrcFrame(&synth_buf_, voice.pos, l, r);
            voice.pos += voice.speed;
            return;
        }

        const bool streamed = voice.stream_ch >= 0;
        if(streamed && voice.is_temp && voice.src_gen != temp_.gen)
        {
            voice.env_target = 0.f; // controls-38: CHOMPI has a new sound
            voice.env = 0.f;
            *l = *r = 0.f;
            return;
        }
        if(!streamed)
        {
            const KidBuffer* src = voice.src;
            if(src == nullptr || src->Empty())
            {
                *l = *r = 0.f;
                return;
            }
            if(src->gen != voice.src_gen)
            {
                // The buffer was cleared under this voice (a new recording
                // or a store is overwriting it): stop reading it, rather
                // than play the new data from the old position for the
                // rest of the release (garbled audio).
                voice.env_target = 0.f;
                voice.env = 0.f;
                *l = *r = 0.f;
                return;
            }
        }

        const float start = voice.start_frame;
        const float end = voice.end_frame;
        if(end <= start)
        {
            *l = *r = 0.f;
            return;
        }
        if(voice.psola)
        {
            RenderPsola(voice, l, r);
            return;
        }

        // Smart sustain: a held key loops the tail slice [ls, le), with
        // a crossfade over the last xf frames into the frames just
        // before ls (the same waveform, one loop earlier).
        if(voice.sus && (voice.held || voice.sus_keep) && voice.speed >= 0.f && !streamed)
        {
            const double L = (double)(voice.sus_le - voice.sus_ls);
            // controls-70: a pluck's loop slides on through its tail each
            // pass, so the held note keeps changing like the string.
            const double St = voice.sus_step;
            if(voice.pos >= voice.sus_le)
            {
                voice.pos -= L - St;
                voice.sus_off += (float)St;
                voice.sus_ls += (float)St;
                voice.sus_le += (float)St;
                voice.wrapped = true;
            }
            // The loop is long (most of the steady part), so a fading
            // recording would swell back up at each pass. Once round, each
            // frame is evened out to the level of the loop's end (see
            // SusRead); sus_gain then fades the whole at the recording's
            // own rate.
            const bool even = voice.sus_lev != 0.f;
            const double xs = (double)(voice.sus_le - voice.sus_xf);
            const float t = (voice.pos > xs && voice.sus_xf > 0.f)
                                ? (float)((voice.pos - xs) / (double)voice.sus_xf) : 0.f;
            float al, ar, bl, br;
            SusRead(voice, voice.pos, t, L - St, even, &al, &ar);
            // controls-78: alive once it loops (see kKidSusSwingHz).
            // controls-104: off (kKidSusAlive).
            if(kKidSusAlive && voice.wrapped)
            {
                if(voice.sus_mod < 1.f)
                    voice.sus_mod = std::min(1.f, voice.sus_mod + 1.f / (kKidSusModRampSec * sr_));
                voice.sus_lpa = std::max(kKidSusDarkFloor, voice.sus_lpa * sus_dark_k_);
                float ph = voice.sus_ph + sus_dph_;
                if(ph >= 6.2831853f) ph -= 6.2831853f;
                voice.sus_ph = ph;
                float ph2 = ph + 4.7123890f; // 1 - cos: starts at no split
                if(ph2 >= 6.2831853f) ph2 -= 6.2831853f;
                const double off = (double)(voice.sus_mod * kKidSusSplitFrames * (1.f + FastSin(ph2)));
                SusRead(voice, voice.pos - off, t, L - St, even, &bl, &br);
                ar = br;
            }
            const float a = voice.sus_lpa;
            voice.sus_yl += a * (al - voice.sus_yl);
            voice.sus_yr += a * (ar - voice.sus_yr);
            *l = voice.sus_yl * voice.sus_gain;
            *r = voice.sus_yr * voice.sus_gain;
            voice.pos += voice.speed * TuneStep(voice);
            return;
        }
        // Advance within [start, end]: looping voices wrap; one-shot voices
        // stop at the end (env_target -> 0, the envelope fades them out).
        if(voice.speed >= 0.f)
        {
            if(voice.pos >= end)
            {
                if(voice.oneshot && !voice.held)
                {
                    TrimPassEnd(voice);
                    voice.pos = end;
                    voice.env_target = 0.f;
                    voice.env = 0.f; // faded out by the tail
                    *l = *r = 0.f;
                    return;
                }
                voice.pos = start + (voice.pos - end);
                voice.wrapped = true;
                if(voice.oneshot) TrimPassWrap(voice);
            }
            if(voice.pos < start)
                voice.pos = start;
        }
        else
        {
            if(voice.pos <= start)
            {
                if(voice.oneshot && !voice.held)
                {
                    TrimPassEnd(voice);
                    voice.pos = start;
                    voice.env_target = 0.f;
                    voice.env = 0.f; // faded out by the tail
                    *l = *r = 0.f;
                    return;
                }
                voice.pos = end - (start - voice.pos);
                voice.wrapped = true;
                if(voice.oneshot) TrimPassWrap(voice);
            }
            if(voice.pos > end)
                voice.pos = end;
        }

        const double fpos = voice.pos < 0.0 ? 0.0 : voice.pos;
        const size_t ipos = (size_t)fpos;
        // Interpolation partner: wrap to the window start for looping
        // voices (so the loop seam interpolates across the boundary);
        // clamp for one-shots.
        size_t inext;
        if(voice.oneshot && !voice.held)
        {
            inext = (ipos + 1 < (size_t)end) ? ipos + 1 : ipos;
        }
        else
        {
            inext = (ipos + 1 < (size_t)end) ? ipos + 1 : (size_t)start;
        }
        const float frac = (float)(fpos - (double)ipos);
        if(streamed)
        {
            int16_t al = 0, ar = 0, bl = 0, br = 0;
            ReadStreamFrame(voice.stream_ch, ipos, &al, &ar);
            ReadStreamFrame(voice.stream_ch, inext, &bl, &br);
            *l = ((float)al * (1.f - frac) + (float)bl * frac) * (1.f / 32768.f);
            *r = ((float)ar * (1.f - frac) + (float)br * frac) * (1.f / 32768.f);
        }
        else
        {
            const KidBuffer* src = voice.src;
            const size_t len = src->Length();
            const size_t p0 = ipos < len ? ipos : len - 1;
            const size_t p1 = inext < len ? inext : len - 1;
            const int16_t* m = src->mem;
            if(MipRead(voice, src, fpos, start, end, l, r)) {} else
            // controls-101 (Steve Dec 20, slowed sleigh bells: "unrelated
            // very-high-pitched sounds"): between samples, a cubic through
            // four neighbours rather than a line through two. A line lets
            // mirror images of high partials through when a sound is
            // slowed, heard as a whistle that doesn't follow the sound
            // down; the cubic keeps them 5 to 15 dB lower. On a whole
            // sample (frac 0) both are that sample. A tiny window, or a
            // one-shot at its very ends, keeps its neighbours clamped.
            if(frac == 0.f)
            {
                *l = (float)m[p0 * 2] * (1.f / 32768.f);
                *r = (float)m[p0 * 2 + 1] * (1.f / 32768.f);
            }
            else
            {
                const size_t s = (size_t)start;
                size_t e = (size_t)end;
                if(e > len) e = len;
                const bool wrap = !(voice.oneshot && !voice.held) && e > s + 3;
                size_t pm = p0 > s ? p0 - 1 : (wrap ? e - 1 : p0);
                size_t p2 = p1 + 1 < e ? p1 + 1 : (wrap ? s : p1);
                if(pm >= len) pm = len - 1;
                if(p2 >= len) p2 = len - 1;
                *l = CubicInterp(m[pm * 2], m[p0 * 2], m[p1 * 2], m[p2 * 2], frac) * (1.f / 32768.f);
                *r = CubicInterp(m[pm * 2 + 1], m[p0 * 2 + 1], m[p1 * 2 + 1], m[p2 * 2 + 1], frac) * (1.f / 32768.f);
                cubic_reads_++;
            }
        }
        // One-shot tail: fade to zero over the last tail_frames before the
        // trim end (the slot's decay, knob 3), so the sound ends smoothly
        // instead of being cut mid-waveform at the trim point.
        if(voice.oneshot && voice.held)
        {
            // Looping while held: a short (~3 ms) fade at each end of the
            // window, so the loop seam doesn't click.
            const float seam = kKidLoopSeamSec * sr_ * fabsf(voice.speed);
            const float to_end = (float)((voice.speed >= 0.f)
                ? ((double)end - voice.pos) : (voice.pos - (double)start));
            const float from_start = (float)((voice.speed >= 0.f)
                ? (voice.pos - (double)start) : ((double)end - voice.pos));
            float g = 1.f;
            if(seam > 0.f && to_end < seam)
                g = to_end / seam;
            if(seam > 0.f && voice.wrapped && from_start < seam)
                g = fminf(g, from_start / seam);
            g = daisysp::fclamp(g, 0.f, 1.f);
            *l *= g;
            *r *= g;
        }
        else if(voice.oneshot && voice.tail_frames > 0.f)
        {
            const float remaining = (float)((voice.speed >= 0.f)
                ? ((double)end - voice.pos) : (voice.pos - (double)start));
            if(remaining < voice.tail_frames)
            {
                const float g = daisysp::fclamp(
                    remaining / voice.tail_frames, 0.f, 1.f);
                *l *= g;
                *r *= g;
            }
        }
        if(voice.sus_gain < 1.f)
        {
            *l *= voice.sus_gain;
            *r *= voice.sus_gain;
        }
        voice.pos += voice.speed * (streamed ? 1.f : TuneStep(voice));
        // One-shot: reached the end while advancing -> release (unless
        // held: it wraps on the next frame).
        if(voice.oneshot && !voice.held)
        {
            if((voice.speed >= 0.f && voice.pos >= end)
               || (voice.speed < 0.f && voice.pos <= start))
            {
                voice.env_target = 0.f;
                TrimPassEnd(voice);
            }
        }
    }
    // controls-97 (Steve Dec 21: "a white waveform that moves from one dial
    // to the next"): each time a sound on CHOMPI or a key starts playing
    // (knob 2's point) and reaches its end (knob 3's), counted per sound
    // for the trim knobs' flashes. A held note going round its whole sound
    // passes both; one on its sustain loop passes neither. Only sounds that
    // take a second or more to play (as the tape head, kTapeHeadMinSec).
    static constexpr float kKidTrimFlashMinSec = 1.f;
    inline int TrimPassIdx(const KidVoice& v) const
    {
        if(v.sine) return -1;
        if(v.is_temp) return (int)kKidNumSlots;
        return v.slot >= 0 && v.slot < (int)kKidNumSlots ? v.slot : -1;
    }
    inline bool TrimPassLong(const KidVoice& v) const
    {
        const float w = v.end_frame - v.start_frame;
        const float sp = v.psola ? 1.f : fmaxf(fabsf(v.speed), .01f);
        return w >= kKidTrimFlashMinSec * sr_ * sp;
    }
    inline void TrimPassStart(KidVoice& v)
    {
        v.at_end = false;
        const int i = TrimPassIdx(v);
        if(i >= 0 && TrimPassLong(v)) trim_starts_[i] = trim_starts_[i] + 1;
    }
    inline void TrimPassEnd(KidVoice& v)
    {
        if(v.at_end) return;
        v.at_end = true;
        const int i = TrimPassIdx(v);
        if(i >= 0 && TrimPassLong(v)) trim_ends_[i] = trim_ends_[i] + 1;
    }
    inline void TrimPassWrap(KidVoice& v)
    {
        TrimPassEnd(v);
        TrimPassStart(v);
    }
public:
    // The counts for a trim target: CHOMPI's waiting sound (temp) or a slot.
    inline uint16_t TrimStarts(bool temp, int slot) const
    {
        const int i = temp ? (int)kKidNumSlots : slot;
        return i >= 0 && i <= (int)kKidNumSlots ? trim_starts_[i] : 0;
    }
    inline uint16_t TrimEnds(bool temp, int slot) const
    {
        const int i = temp ? (int)kKidNumSlots : slot;
        return i >= 0 && i <= (int)kKidNumSlots ? trim_ends_[i] : 0;
    }
private:

    void StartVoice(int key, int midi_note, int stream_ch)
    {
        // A loop-sourced slot re-pressed while it's looping: stop it
        // (toggle), don't retrigger. The claimed channel is released.
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            if(voices_[i].active && voices_[i].key == key && voices_[i].looping)
            {
                voices_[i].env_target = 0.f;
                if(stream_ch >= 0)
                    MarkStreamClosing(stream_ch);
                return;
            }
            // controls-82 (Steve: "ok let's try it"): a long take or a
            // song (a one-shot streamed from the card) pressed again while
            // it plays stops, like a loop key; the next press starts it
            // from the top. Short samples still restart (below). Detached
            // from the key, so the release never touches the fade.
            if(voices_[i].active && voices_[i].key == key && voices_[i].oneshot
               && voices_[i].stream_ch >= 0 && voices_[i].env_target != 0.f)
            {
                voices_[i].key = -1;
                voices_[i].held = false;
                voices_[i].soft_rel = false; // a stop, not a let-go
                voices_[i].tap_ring = false;
                voices_[i].env_target = 0.f;
                if(stream_ch >= 0)
                    MarkStreamClosing(stream_ch);
                return;
            }
        }
        // Per-key: an empty pad is silent and dark (Dec 4, Steve:
        // "Silent", "Lit means full"); the theremin plays only in
        // chromatic mode.
        // A fresh take waiting on CHOMPI plays only on the pad the page
        // names (controls-28); a copy of a pad (controls-24) only on that pad.
        const int pk_slot = GetSlotForKey(midi_note);
        // controls-87: while CHOMPI's sound changes hands (the focus moves
        // to another pad, or a dry take swaps in), nothing new starts on it.
        const bool temp_key = TempOpen() && (!per_key_mode_ || PadPlaysCopy(pk_slot));
        // controls-32: CHOMPI's sound is silent while its effect is baked
        // in (a moment, at a keep).
        if(bake_kind_ == BakeKind::TEMP && TempOpen() && (!per_key_mode_
            || (temp_origin_ >= 0 ? pk_slot == temp_origin_ : pk_slot == temp_pad_)))
        {
            if(stream_ch >= 0)
                MarkStreamClosing(stream_ch);
            return;
        }
        if(per_key_mode_ && !(temp_waiting_ && !temp_.Empty() && temp_origin_ < 0 && temp_key))
        {
            const int s = GetSlotForKey(midi_note);
            if(!SlotHasRecording(s))
            {
                if(stream_ch >= 0)
                    MarkStreamClosing(stream_ch);
                return;
            }
        }
        // Same key already playing (other sources)? Retrigger: the old
        // voice is let go with a quick fade (detached from the key, so a
        // key release or the next press never touches it), and the new
        // note starts on a fresh voice. Reusing the old voice in place
        // snapped it from full level to zero mid-waveform — the pop on
        // every repeated key press.
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            if(voices_[i].active && voices_[i].key == key)
            {
                voices_[i].key = -1;
                voices_[i].held = false;
                voices_[i].env_target = 0.f;
                voices_[i].fast_release = true;
            }
        }
        // controls-96: under load the oldest notes give way (a quick fade),
        // so a mash over a big loop thins out instead of popping.
        LimitVoicesForLoad();
        int free_idx = -1;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            if(!voices_[i].active)
            {
                free_idx = (int)i;
                break;
            }
        }
        if(free_idx < 0)
        {
            // Steal: prefer a voice that is already fading out (the
            // quietest of those), else the quietest voice overall.
            free_idx = -1;
            for(size_t i = 0; i < kKidMaxPoly; i++)
            {
                if(voices_[i].env_target != 0.f)
                    continue;
                if(free_idx < 0 || voices_[i].env < voices_[free_idx].env)
                    free_idx = (int)i;
            }
            if(free_idx < 0)
            {
                free_idx = 0;
                for(size_t i = 1; i < kKidMaxPoly; i++)
                {
                    if(voices_[i].env < voices_[free_idx].env)
                        free_idx = (int)i;
                }
            }
        }

        // controls-51: a key in the 40 ms the take runs past its end is
        // beat 1 played again: close now, so it isn't folded over the start.
        if(loop_state_ == KidLoopState::RECORDING && close_fold_ && close_len_ > 0
           && loop_.Length() >= close_len_)
            close_target_frames_ = loop_.Length();
        // controls-53: the first key into an armed layer starts it; each
        // key after keeps it open (it closes a bar after the last).
        if(loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
        {
            if(od_armed_) BeginLayerAtKey();
            else od_key_ = od_off_ + od_travel_;
            LogLayerOnset((uint8_t)midi_note); // controls-59
        }
        // First note while the looper is armed: the loop starts here.
        if(loop_state_ == KidLoopState::ARMED)
            BeginLoopRecord();
        // Auto loop (controls-23): note when each key goes down while the
        // first take records, so the close can find the beat. A chord
        // (presses within 60 ms) counts once.
        if(loop_state_ == KidLoopState::RECORDING && !close_pending_)
        {
            LogLoopOnset(loop_.Length(), (uint8_t)midi_note);
            rec_last_ = loop_.Length(); // controls-98
            key_last_ = loop_.Length(); // controls-99
        }

        KidVoice& voice = voices_[free_idx];
        // A stolen voice may hold a stream channel: release it.
        if(voice.active && voice.stream_ch >= 0 && voice.stream_ch != stream_ch)
            MarkStreamClosing(voice.stream_ch);

        const float ratio = powf(2.f, (float)(midi_note - 60) / 12.f);
        const float knob_speed = speed_glide_; // signed knob speed (glided)

        voice.key = key;
        voice.seq = ++voice_seq_;
        voice.stream_ch = -1;
        voice.slot = -1;
        voice.is_temp = false;
        voice.sine = false;
        voice.oneshot = false;
        voice.looping = false;
        voice.fast_release = false;
        voice.soft_rel = false;
        voice.tap_ring = false;
        voice.retemp_fade = false;
        voice.tmul = 1.f;
        voice.src_gen = 0;
        voice.tail_frames = 0.f;
        voice.xf_left = 0;
        voice.psola = false; // controls-80
        voice.ngr = 0;
        voice.gr_next = 0.f;
        voice.mk = 0;
        voice.lvl = 0.f;

        // Resolve the source: the waiting temp overrides everything (both
        // modes — it's the sound just recorded, and it must be audible);
        // otherwise the key's slot (per-key) or the selected slot (chromatic).
        const KidBuffer* src = nullptr;
        const KidSlotMeta* meta = nullptr;
        bool use_temp = false;
        // Per-key: the waiting sound plays only on empty pads; a pad with
        // a sound keeps playing its own (Dec 4, Steve: one sound goes to
        // the one key you pick).
        // controls-24: the pad copied onto CHOMPI plays the copy, so its
        // edits are heard on it before they're saved.
        bool long_failed = false;
        if(temp_waiting_ && !temp_.Empty() && temp_key)
        {
            use_temp = true;
            src = &temp_;
            meta = &temp_meta_;
            if(TempLong())
            {
                // controls-38: a long take plays from the card.
                src = nullptr;
                if(stream_ch >= 0 && streams_[stream_ch].slot == kKidTempTag)
                    voice.stream_ch = stream_ch;
                else
                    long_failed = true;
                voice.src_gen = temp_.gen;
            }
        }
        else
        {
            const int slot = GetSlotForKey(midi_note);
            voice.slot = slot;
            const KidSlotSource ssrc = slot_meta_[slot].source;
            meta = &slot_meta_[slot];
            if(ssrc == KidSlotSource::LOOP)
            {
                // Streamed: the voice reads from the channel claimed by the
                // main loop when the key was pressed.
                voice.stream_ch = stream_ch;
                voice.looping = true;
                voice.src = nullptr;
            }
            else if(ssrc == KidSlotSource::MIC && !slots_[slot].Empty())
            {
                src = &slots_[slot];
                voice.oneshot = true; // mic recordings play once
                if(MetaLong(slot_meta_[slot]))
                {
                    src = nullptr; // controls-38: a long take, from the card
                    if(stream_ch >= 0 && streams_[stream_ch].slot == slot)
                        voice.stream_ch = stream_ch;
                    else
                        long_failed = true;
                }
            }
            else
            {
                // Empty slot -> the tape synth (controls-78), for as long
                // as the key is held.
                src = nullptr;
                voice.sine = true;
            }
        }

        voice.src = src;
        voice.is_temp = use_temp;
        // controls-60 pulled only sounds with no note onto the beat;
        // controls-68 (Steve Dec 15: "let's always auto-beat, not just for
        // percussion"): every press is, pitched or not. The onset is the
        // key press itself, so a slow attack isn't found late.
        // The temp is a mic recording in waiting: it plays once, like
        // the mic slot it will become (ring-out — key release never
        // cuts it, and it stops at its trim end, not by wrapping).
        if(use_temp)
            voice.oneshot = true;
        // Held keys loop (Dec 3, Steve: "Yes, loop when held", like TAPE):
        // a one-shot recording loops between its trims while the key is
        // down; a quick tap still plays it through once. The empty-key
        // tone is a decaying pluck, so it isn't looped.
        // controls-10 (Dec 4, Steve: "holding a key does like a really
        // fast repeat, not waiting to the end of the sample"): the smart
        // sustain looped a ~0.1 s slice just after the attack, which on
        // a voice is a stutter. controls-10 (Steve: "held key loops whole
        // sound"): a held key loops the whole trimmed sound instead.
        voice.held = kKidHeldKeysLoop && voice.oneshot;
        voice.wrapped = false;
        voice.sus = false;
        voice.sus_keep = false;
        voice.sus_off = 0.f;
        voice.sus_gain = 1.f;
        voice.stk = voice.stk_t = 1.f;
        voice.gm_g = 1.f;
        voice.gr_mofs = 0;
        voice.gr_jump = false;
        SusVary(voice); // controls-77
        // The real-time sine is retired — empty slots now play the
        // pre-rendered default tone (above). A loop slot whose stream
        // failed to open stays silent (it has a recording; a tone
        // would lie that the slot is empty).
        const bool stream_failed = long_failed ||
            (!use_temp && slot_meta_[voice.slot].source == KidSlotSource::LOOP
             && voice.stream_ch < 0);
        // A channel claimed for a sound this press didn't end up playing.
        if(stream_ch >= 0 && voice.stream_ch != stream_ch)
            MarkStreamClosing(stream_ch);
        if(src != nullptr)
            voice.src_gen = src->gen;
        {
            // Sample pitch = knob speed x semitone ratio (varispeed).
            // Chromatic transposes by the key. Tuning lives in knob 1's
            // speed: the autotune (controls-12) picks knob 1's starting
            // speed for a new pitched sound (KidPage), so a chromatic
            // voice plays speed x key ratio. A per-key pad plays its
            // nearest note: its ratio divides the autotune's whole notes
            // back out (MetaTune, controls-41), leaving the cents and his
            // bend. The sign
            // (reverse) survives: the speed is signed, the ratio positive.
            // The theremin always pitches to the pressed key: an empty
            // key has no "natural pitch", so he hears the note he pressed.
            const float play_ratio = voice.sine
                ? ratio
                : (per_key_mode_ ? (meta != nullptr ? 1.f / MetaTune(*meta) : 1.f) : ratio);
            voice.ratio = play_ratio;
            voice.own_speed = SlotOwnSpeed(voice.slot);
            voice.speed = (VoiceFollowsKnob(voice) ? knob_speed : voice.own_speed)
                        * play_ratio;
            if(voice.stream_ch >= 0)
            {
                // Streamed slot: positions are file frames.
                const KidStreamChannel& ch = streams_[voice.stream_ch];
                const float total = (float)ch.total_frames;
                voice.start_frame = meta->start_trim * total;
                voice.end_frame = total - meta->end_trim * total;
                if(voice.end_frame <= voice.start_frame)
                    voice.end_frame = total;
                voice.pos = (voice.speed >= 0.f) ? voice.start_frame : voice.end_frame;
            }
            else if(voice.sine)
            {
                // controls-78: the tape synth, middle C at 1x, from its
                // start (backwards: from the start of its fade).
                voice.start_frame = 0.f;
                voice.end_frame = (float)kSynthFrames;
                voice.pos = (voice.speed >= 0.f) ? 0.0 : (double)kSynthFlatEnd;
            }
            else if(src != nullptr) // a long sound whose file failed has none
            {
                const size_t len = src->Length();
                voice.start_frame = meta->start_trim * (float)len;
                voice.end_frame = (float)len - meta->end_trim * (float)len;
                if(voice.end_frame <= voice.start_frame)
                    voice.end_frame = (float)len;
                voice.pos = (voice.speed >= 0.f) ? voice.start_frame : voice.end_frame;
                // controls-80: a sung take harmonizes, forwards. controls-102
                // (Steve: "bug: i tried to reverse a recorded sung tune, and
                // it didn't reverse"): knob 1 backwards plays it backwards
                // on tape, like any other sound.
                // controls-108: a single note too, within the grains' reach
                // (.25x to 3x); past it, tape.
                if(BufferGrains(*src) && voice.speed >= 0.f
                   && (BufferSung(*src) || (voice.speed >= .25f && voice.speed <= 3.f)))
                {
                    voice.psola = true;
                    voice.pos = voice.start_frame;
                }
            }
        }
        voice.env = 0.f;
        if(stream_failed)
        {
            // Nothing to play (the slot's file couldn't be opened): don't
            // hold a silent voice forever.
            voice.env_target = 0.f;
            voice.active = false;
            voice.key = -1;
            return;
        }
        voice.env_target = 1.f;
        voice.active = true;
        if(voice.oneshot)
            for(size_t i = 0; i < kKidMaxPoly; i++)
            {
                KidVoice& o = voices_[i];
                if(&o != &voice && o.active && o.oneshot && o.env_target > 0.f)
                    o.stk_t = fmaxf(o.stk_t * kKidStackStep, kKidStackFloor);
            }
        if(voice.psola && voice.src->gm_ok && voice.src->gm_gen == voice.src->gen)
        {
            // controls-119: as loud as the take, from its table
            float x = 2.f * log2f(fabsf(voice.speed)) + 4.f;
            x = x < 0.f ? 0.f : (x > 7.f ? 7.f : x);
            const int xi = x >= 7.f ? 6 : (int)x;
            const float* t = voice.src->gm_tab;
            voice.gm_g = t[xi] + (t[xi + 1] - t[xi]) * (x - (float)xi);
        }
        TrimPassStart(voice); // controls-97
        const int pk = VoicePadKey(voice); // controls-92: the order pads were played in
        if(pk >= 0) slot_hit_[pk] = ++hit_seq_;
    }

    void StopVoice(int key)
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            KidVoice& v = voices_[i];
            // Ring-out: one-shot (mic/temp) and looping (loop-slot)
            // voices play through / toggle on re-press — key release
            // never cuts them. Only the sine (empty slot) stops on
            // release. (Loop toggle is in StartVoice, not here.)
            if(v.active && v.key == key && !v.oneshot && !v.looping)
                v.env_target = 0.f;
            // A held one-shot: let go before its end, it plays through as
            // before; let go after it has looped, it fades out with the
            // sound's decay (knob 3), like TAPE.
            if(v.active && v.key == key && v.oneshot && v.held)
            {
                v.held = false;
                // controls-111 (Steve Dec 30: "guitar dies after letting
                // go"; "maybe it could fade more like the default synth?";
                // "Build 111"): it fades out at least as softly as the synth.
                v.soft_rel = true;
                // Let go inside the first pass's end fade: the tail gain
                // would jump in; fade from here with the decay instead.
                const float remaining = (float)((v.speed >= 0.f || v.psola)
                    ? ((double)v.end_frame - v.pos)
                    : (v.pos - (double)v.start_frame));
                // On the smart sustain loop (or inside its crossfade):
                // keep looping while the decay fades it out.
                if(v.sus && (v.speed >= 0.f || v.psola)
                   && (v.wrapped || v.pos > (double)(v.sus_le - v.sus_xf)))
                {
                    v.sus_keep = true;
                    v.env_target = 0.f;
                }
                else if(v.wrapped || remaining < v.tail_frames)
                    v.env_target = 0.f;
                // controls-112: a tap (let go before its sustain loop):
                // it plays on, then rings round that loop at its own fade
                // instead of stopping where the recording ends.
                else if(v.sus && v.stream_ch < 0 && (v.speed >= 0.f || v.psola))
                {
                    v.sus_keep = true;
                    v.tap_ring = true;
                }
            }
        }
    }

    // ---- looper helpers --------------------------------------------------------
    // controls-45: the loop's clock in frames, counting whole cycles, so a
    // bent layer knows where it is: it plays at u x its speed (plus the
    // offset its bend left), wrapped into the loop.
    double LoopClock() const
    {
        return (loop_pos_ - (double)loop_start_frame_)
               + (double)loop_cycles_ * (double)(loop_end_frame_ - loop_start_frame_);
    }
    void BentFrame(double p, size_t len, size_t* i0, size_t* i1, float* fr) const
    {
        // controls-53: wrapped into the layer's own length.
        const double w = (double)len;
        p -= floor(p / w) * w;
        const double fp = (double)loop_start_frame_ + p;
        const size_t end = loop_start_frame_ + len;
        size_t i = (size_t)fp;
        if(i >= end) i = end - 1;
        *i0 = i;
        *fr = (float)(fp - (double)i);
        *i1 = (i + 1 < end) ? i + 1 : loop_start_frame_;
    }
    __attribute__((noinline))
    // controls-101: Catmull-Rom cubic between x1 and x2 (x0, x3 their
    // outer neighbours), frac in [0,1). frac 0 gives x1, 1 gives x2, and
    // a straight line passes through unchanged. It can overshoot a little
    // past full scale on a sharp edge; the output limiter takes that.
    static inline float CubicInterp(float x0, float x1, float x2, float x3, float frac)
    {
        const float a = -.5f * x0 + 1.5f * x1 - 1.5f * x2 + .5f * x3;
        const float b = x0 - 2.5f * x1 + 2.f * x2 - .5f * x3;
        const float c = .5f * (x2 - x0);
        return ((a * frac + b) * frac + c) * frac + x1;
    }
    void ReadLoopSample(float spd, float* l, float* r)
    {
        const size_t len = loop_.Length();
        if(len == 0 || loop_end_frame_ <= loop_start_frame_)
        {
            *l = *r = 0.f;
            return;
        }
        const float start = (float)loop_start_frame_;
        const float end = (float)loop_end_frame_;
        if(spd >= 0.f)
        {
            if(loop_pos_ >= end)
            {
                loop_pos_ = start + (loop_pos_ - end);
                loop_cycles_++; // controls-45: the bent layers' clock
            }
            if(loop_pos_ < start) loop_pos_ = start;
        }
        else
        {
            if(loop_pos_ < start)
            {
                loop_pos_ = end - (start - loop_pos_);
                loop_cycles_--;
            }
            if(loop_pos_ >= end) loop_pos_ = end - 1.f;
        }
        // controls-81: a knob 2 hit audition: out 5 ms, jump, back in.
        if(jump_to_ >= 0)
        {
            jump_g_ -= kJumpStep;
            if(jump_g_ <= 0.f)
            {
                jump_g_ = 0.f;
                if((size_t)jump_to_ >= loop_start_frame_ && (size_t)jump_to_ < loop_end_frame_)
                    loop_pos_ = (double)jump_to_;
                jump_to_ = -1;
            }
        }
        else if(jump_g_ < 1.f)
            jump_g_ = std::min(1.f, jump_g_ + kJumpStep);
        const double fpos = loop_pos_ < 0.0 ? 0.0
                          : (loop_pos_ > (double)(len - 1) ? (double)(len - 1) : loop_pos_);
        const size_t ipos = (size_t)fpos;
        const size_t inext = (ipos + 1 < len) ? ipos + 1 : (size_t)start;
        const float frac = (float)(fpos - (double)ipos);
        // Controls-23: the sum of the layers, each at its own gain, which
        // glides to its target over 10 ms so a layer never clicks on or off.
        float nl = 0.f, nr = 0.f, el = 0.f, er = 0.f, rl = 0.f, rr = 0.f;
        const int n = isr_count_;
        const float step = 1.f / (float)kKidLoopXfadeFrames;
        double u = -1.0; // controls-45: the loop's clock, when a layer is bent
        const size_t s0 = loop_start_frame_;
        const size_t wid = loop_end_frame_ - loop_start_frame_;
        // controls-53: a layer being recorded is silent until it closes.
        const int16_t* rec_mem = (loop_state_ == KidLoopState::OVERDUBBING && !od_done_)
                                     ? isr_overdub_mem_ : nullptr;
        for(int k = 0; k < n; k++)
        {
            float g = isr_gain_[k];
            const float t = isr_target_[k];
            if(g != t)
            {
                g = (g < t) ? std::min(t, g + step) : std::max(t, g - step);
                isr_gain_[k] = g;
            }
            // controls-45: a bend snapping to its exact speed dips the
            // layer out and back in (10 ms each way), so the jump to its
            // locked place never clicks.
            const int b = isr_bi_[k];
            float& dip = bend_dip_[b];
            if(bend_snap_[b])
            {
                dip -= step;
                if(dip <= 0.f)
                {
                    dip = 0.f;
                    bend_rate_[b] = bend_want_[b];
                    bend_off_[b] = 0.0;
                    bend_snap_[b] = 0;
                }
            }
            else if(bmute_[b]) // controls-53: out for a length change
                dip = std::max(0.f, dip - step);
            else if(dip < 1.f)
                dip = std::min(1.f, dip + step);
            g *= dip;
            if(g == 0.f) continue;
            const int16_t* m = isr_mem_[k];
            if(m == rec_mem) continue;
            size_t i0 = ipos, i1 = inext;
            float fr = frac;
            // controls-53: a layer shorter than the loop repeats under it.
            size_t ln = blen_[b];
            if(ln == 0 || ln > wid) ln = wid;
            if(bend_rate_[b] != 1.f || bend_off_[b] != 0.0)
            {
                if(u < 0.0) u = LoopClock();
                BentFrame(u * (double)bend_rate_[b] + bend_off_[b], ln, &i0, &i1, &fr);
            }
            else if(ln < wid && ipos >= s0)
            {
                const size_t o = (ipos - s0) % ln;
                i0 = s0 + o;
                i1 = (o + 1 < ln) ? i0 + 1 : s0;
            }
            float f0 = 1.f - fr, f1 = fr;
            bool trimmed = false;
            if(ttake_[b] && i0 >= s0 && i1 >= s0) // controls-78: trimmed
            {
                trimmed = true;
                size_t t0 = 0, t1 = 0;
                f0 *= TrimMap(b, (i0 - s0) % ln, &t0);
                f1 *= TrimMap(b, (i1 - s0) % ln, &t1);
                i0 = s0 + t0;
                i1 = s0 + t1;
            }
            float sl, sr;
            if(ShiftOn(b) && i0 >= s0) // controls-79: its pitch moved
            {
                ShiftRead(m + s0 * 2, b, (float)(i0 - s0) + fr, &sl, &sr);
                sl *= f0 + f1;
                sr *= f0 + f1;
            }
            else if(fr != 0.f && !trimmed && i1 == i0 + 1 && i0 > s0 && i1 + 1 < s0 + ln)
            {
                // controls-101: a slowed (or sped) layer reads between its
                // samples with a cubic too, as a note does. Only where its
                // four neighbours run straight on inside the layer; at its
                // seam, bent, trimmed or shifted, it stays a line. At 1x
                // (fr 0) it's the sample itself, as before.
                sl = CubicInterp(m[(i0 - 1) * 2], m[i0 * 2], m[i1 * 2], m[(i1 + 1) * 2], fr);
                sr = CubicInterp(m[(i0 - 1) * 2 + 1], m[i0 * 2 + 1], m[i1 * 2 + 1], m[(i1 + 1) * 2 + 1], fr);
                cubic_reads_++;
            }
            else
            {
                sl = (float)m[i0 * 2] * f0 + (float)m[i1 * 2] * f1;
                sr = (float)m[i0 * 2 + 1] * f0 + (float)m[i1 * 2 + 1] * f1;
            }
            for(int fo = 1; fo < (int)bfold_[b]; fo++) // just closed, not folded yet
            {
                const size_t d = (size_t)fo * ln;
                sl += (float)m[(i0 + d) * 2] * (1.f - fr) + (float)m[(i1 + d) * 2] * fr;
                sr += (float)m[(i0 + d) * 2 + 1] * (1.f - fr) + (float)m[(i1 + d) * 2 + 1] * fr;
            }
            const LayerFxRt& f = isr_fx_[k];
            if(f.on)
            {
                // controls-36: the layer's own effects, then its echo send.
                sl *= (1.f / 32768.f);
                sr *= (1.f / 32768.f);
                LayerFxSample(f, sl, sr);
                if(f.on & 8)
                {
                    el += g * sl * f.echo;
                    er += g * sr * f.echo;
                }
                if(f.on & 16) // controls-37: its reverb send
                {
                    rl += g * sl * f.rev;
                    rr += g * sr * f.rev;
                }
                sl *= f.dry;
                sr *= f.dry;
                sl *= 32768.f;
                sr *= 32768.f;
            }
            nl += g * sl;
            nr += g * sr;
            // controls-45: how loud it is right now, for its key's light.
            const float pk = g * (fabsf(sl) + fabsf(sr)) * .5f;
            if(pk > buf_peak_[b]) buf_peak_[b] = pk;
        }
        nl *= jump_g_ * (1.f / 32768.f);
        nr *= jump_g_ * (1.f / 32768.f);
        *l = nl;
        *r = nr;
        el *= jump_g_; er *= jump_g_; rl *= jump_g_; rr *= jump_g_;
        if(lsend_n_ < 64)
        {
            lsend_l_[lsend_n_] = el;
            lsend_r_[lsend_n_] = er;
            lrsend_l_[lsend_n_] = rl;
            lrsend_r_[lsend_n_] = rr;
            lsend_n_++;
        }
        loop_pos_ += spd;
    }

    // ---- controls-36: the layers' effects -------------------------------------
    // A layer's lo-fi, filter and warble on one frame (in -1..1), as the
    // effect on CHOMPI does them.
    __attribute__((noinline))
    static void LayerFxSample(const LayerFxRt& f, float& l, float& r)
    {
        if(f.on & 1)
        {
            l = roundf(daisysp::SoftClip(l * f.drive) * f.q) / f.q * f.comp;
            r = roundf(daisysp::SoftClip(r * f.drive) * f.q) / f.q * f.comp;
        }
        if(f.on & 2)
        {
            // controls-86 (Steve Dec 18: "there's a pop in fx when turning
            // left"): the filter isn't see-through even at its middle, so
            // switching it in and out at dry made a step. It fades in by
            // how far it is from the middle instead.
            float fl, fr;
            f.f->Process(l, r, &fl, &fr);
            l += f.fmix * (fl - l);
            r += f.fmix * (fr - r);
        }
        if(f.on & 4) f.w->Process(l, r, &l, &r);
    }
    // One layer's settings as played (a = each page's amount).
    KID_SMALL void LayerFxParams(LayerFxRt& f, const float* a, const float* t, DjFilter* flt, Warble* w)
    {
        f.on = 0;
        f.dry = 1.f;
        if(fx_bypassed_) return;
        const float lo = a[kFxLofi], fl = a[kFxFilter], wa = a[kFxWarble];
        const float ec = a[kFxEcho], rv = a[kFxReverb];
        if(lo > .001f || t[kFxLofi] > .001f)
        {
            f.on |= 1;
            // controls-51 (Steve Dec 14: "most users (including 4yo)
            // would think this effect was just 'volume'"): a crunch, not
            // a boost. Little drive, the bits go from 12 down to 4.
            f.drive = 1.f + lo * 1.5f;
            f.q = powf(2.f, 11.f - lo * 8.f);
            f.comp = 1.f - lo * .15f;
        }
        if(fabsf(fl - .5f) > .001f || fabsf(t[kFxFilter] - .5f) > .001f)
        {
            f.on |= 2;
            f.f = flt;
            f.fmix = fminf(1.f, fabsf(fl - .5f) * kFilterFadeGain);
            flt->SetControl(fl);
            flt->SetRes(filter_res_);
        }
        if(wa > .001f || t[kFxWarble] > .001f)
        {
            f.on |= 4;
            f.w = w;
            w->SetFreq(wa);
            w->SetDepth(warble_depth_ * (wa >= kKidWarbleTop ? 1.f : wa / kKidWarbleTop)); // controls-80: deeper as it turns
        }
        if(ldel_ok_ && (ec > .001f || t[kFxEcho] > .001f))
        {
            f.on |= 8;
            f.echo = ec;
            f.dry *= 1.f - ec * .25f;
        }
        if(lrev_ != nullptr && (rv > .001f || t[kFxReverb] > .001f))
        {
            f.on |= 16;
            f.rev = rv * kKidReverbMix;
            f.dry *= 1.f - f.rev;
        }
    }
    // Once a block, before the loop is read: each playing layer's effects.
    __attribute__((noinline))
    void PrepLayerFx()
    {
        lsend_n_ = 0;
        float mx = 0.f, mr = 0.f;
        double u = -1.0;
        for(int k = 0; k < isr_count_; k++)
        {
            const int b = BufIdx(isr_mem_[k]);
            isr_bi_[k] = b;
            // controls-45: a bend being turned moves on from where the
            // layer is, so it never jumps (the offset keeps its place).
            if(!bend_snap_[b] && bend_rate_[b] != bend_want_[b])
            {
                if(u < 0.0) u = LoopClock();
                const float w = bend_want_[b];
                bend_off_[b] += u * (double)(bend_rate_[b] - w);
                bend_rate_[b] = w;
            }
            LayerFx& x = lfx_[b];
            for(int p = 0; p < kFxPages; p++) daisysp::fonepole(x.cur[p], x.amt[p], .002f);
            LayerFxParams(isr_fx_[k], x.cur, x.amt, &lfilt_[b], &lwarb_[b]);
            if(isr_target_[k] <= 0.f) continue;
            if((isr_fx_[k].on & 8) && x.cur[kFxEcho] > mx) mx = x.cur[kFxEcho];
            if((isr_fx_[k].on & 16) && x.cur[kFxReverb] > mr) mr = x.cur[kFxReverb];
        }
        lbus_target_ = mx;
        lrev_target_ = mr;
    }
    // controls-37: the loop's reverb, what the layers sent this block, at
    // the loop's volume. It rings on 8 s after the last reverb is turned
    // down, then is cleared. A keep's mixdown borrows it (mix_job_): the
    // loop's reverb drops out meanwhile.
    size_t lrev_clear_at_ = 0;
    bool lrev_clearing_ = false;
    void StepLoopRevClear()
    {
        if(!lrev_clearing_) return;
        NoteIsr(kIsrClear);
        lrev_clearing_ = !lrev_->ClearPart(lrev_clear_at_, kKidRevClearPart);
    }
    __attribute__((noinline))
    void RunLoopReverb(float* ll, float* lr, size_t size)
    {
        if(lrev_ == nullptr || mix_job_) return;
        if(LoopFxGateShut())
        {
            // paused: the tail is gone (controls-93: a part a block)
            if(lrev_on_) { lrev_clear_at_ = 0; lrev_clearing_ = true; }
            lrev_on_ = false;
            lrev_tail_ = 0;
            StepLoopRevClear();
            return;
        }
        if(lrev_target_ > .001f)
            lrev_tail_ = (int32_t)(sr_ * 8.f);
        else if(lrev_tail_ <= 0)
        {
            if(lrev_on_)
            {
                lrev_clear_at_ = 0;
                lrev_clearing_ = true;
                lrev_on_ = false;
            }
            StepLoopRevClear();
            return;
        }
        else
            lrev_tail_ -= (int32_t)size;
        if(lrev_clearing_) // back before it was all cleared: the rest now
        {
            NoteIsr(kIsrClear);
            lrev_->ClearPart(lrev_clear_at_, 1u << 20);
            lrev_clearing_ = false;
        }
        lrev_on_ = true;
        const float out = loop_vol_;
        for(size_t i = 0; i < size; i++)
        {
            float sl = i < lsend_n_ ? lrsend_l_[i] : 0.f;
            float sr = i < lsend_n_ ? lrsend_r_[i] : 0.f;
            lrev_->Process(&sl, &sr);
            ll[i] += sl * out * lfx_gate_;
            lr[i] += sr * out * lfx_gate_;
        }
    }
    // controls-57 (Steve Dec 15: "pause loop causes echo"): while the loop
    // is paused or winding down, its echo and reverb fade out in about
    // 0.1 s and are cleared, so a pause is quiet and a resume starts with
    // no old echo. Run once a block, before the reverb and echo.
    void StepLoopFxGate(size_t size)
    {
        const bool paused = loop_state_ == KidLoopState::PAUSED || loop_pause_pending_;
        const float step = (float)size / (sr_ * .1f);
        lfx_gate_ = paused ? fmaxf(0.f, lfx_gate_ - step) : fminf(1.f, lfx_gate_ + step);
    }
    inline bool LoopFxGateShut() const { return lfx_gate_ <= 0.f; }
    // The loop's echo: what the layers sent this block, at the loop's
    // volume. It rings on 4 s after the last echo is turned down, then is
    // cleared (so turning one up later doesn't replay old audio).
    __attribute__((noinline))
    void RunLoopEcho(float* ll, float* lr, size_t size)
    {
        if(!ldel_ok_) return;
        if(LoopFxGateShut())
        {
            if(lbus_on_) loop_tap_.Forget(); // paused: the echo is gone, once
            lbus_on_ = false;
            lbus_lvl_ = 0.f;
            lbus_tail_ = 0;
            lsend_n_ = 0;
            return;
        }
        if(lbus_target_ > .001f)
            lbus_tail_ = (int32_t)(sr_ * 4.f);
        else if(lbus_tail_ <= 0)
        {
            if(lbus_on_)
            {
                loop_tap_.Forget(); // controls-93: was a whole-line clear
                lbus_on_ = false;
                lbus_lvl_ = 0.f;
            }
            lsend_n_ = 0;
            return;
        }
        else
            lbus_tail_ -= (int32_t)size;
        lbus_on_ = true;
        daisysp::fonepole(lbus_lvl_, lbus_target_, .002f);
        const float fb = lbus_lvl_ * .6f;
        const float xstep = 1.f / (kKidEchoXfadeSec * sr_);
        const float out = loop_vol_ * kKidLayerEchoOut; // controls-80: was .5
        for(size_t i = 0; i < size; i++)
        {
            const float sl = i < lsend_n_ ? lsend_l_[i] : 0.f;
            const float sr = i < lsend_n_ ? lsend_r_[i] : 0.f;
            const InterpolatedDelayLine::AudioSample d = TapRead(ldel_, loop_tap_, xstep); // controls-81
            const float dl = s162f(d.l), dr = s162f(d.r);
            const float din = (sl + sr) * .5f + dr * fb;
            const InterpolatedDelayLine::AudioSample w = {
                (int16_t)f2s16(daisysp::fclamp(din, -1.f, 1.f)),
                (int16_t)f2s16(daisysp::fclamp(dl, -1.f, 1.f))};
            ldel_.Write(w);
            loop_tap_.Wrote();
            ll[i] += dl * out * lfx_gate_;
            lr[i] += dr * out * lfx_gate_;
        }
        lsend_n_ = 0;
    }

    // ---- FX ---------------------------------------------------------------------
    // controls-84 (Steve Dec 18: "heard some popping after turning fx knob
    // to right on synth"): the echo's 1 s line (in SDRAM) was cleared all at
    // once inside the audio block whenever the echo turned off, far longer
    // than a block, so the sound dropped out with a pop. It is cleared a
    // little each block instead, while the echo is off.
    // controls-93: no clearing at all now; the line is let go (its tap
    // reads silence until written again), even when the echo comes back
    // at once (84 then cleared the rest of the line in one block).
    void StartDelClear() { chompi_tap_.Forget(); }
    struct PadFx
    {
        int slot = -1;      // the pad it plays, -1: free
        int next = -1;      // dying: the pad waiting for it
        bool dying = false; // its pad was dropped: fading out
        bool ok = false;    // has its memory
        bool echo_on = false;
        int voices = 0;     // notes in it this block
        int32_t quiet = 0;     // frames with no notes and nothing heard
        float gain = 1.f;
        float pk = 0.f;     // its loudest this block
        float cur[kFxPages] = {0.f, 0.f, 0.f, 0.f, .5f};
        DjFilter filt;
        Warble* w = nullptr;
        InterpolatedDelayLine del;
        EchoTap tap;
        float l[64], r[64];
    };
    // ---- controls-92: the pads' own effect chains (PadFx) ----
public:
    // Memory: 4 echo lines (kKidDelayFrames each), 4 Warbles, a reverb.
    KID_SMALL void SetPadFxMem(InterpolatedDelayLine::AudioSample* echo, void* warb_raw, daisysp::Reverb* rev)
    {
        Warble* w = static_cast<Warble*>(warb_raw);
        for(int c = 0; c < kKidPadFxChains; c++)
        {
            PadFx& x = pfx_[c];
            x.del.Init(&echo[(size_t)c * kKidDelayFrames], kKidDelayFrames);
            new(&w[c]) Warble();
            x.w = &w[c];
            x.w->Init(sr_);
            x.w->SetFreq(0.f);
            x.filt.Init(sr_);
            x.filt.SetControl(.5f);
            x.filt.SetRes(filter_res_);
            x.slot = x.next = -1;
            x.dying = false;
            x.ok = true;
        }
        InitReverb(rev, sr_);
        rev->SetAmount(1.f); // all wet: the pads' sends are its input
        prev_ = rev;
        pfx_ready_ = true;
    }
    // The page has set knob 4 for the pad in focus.
    // controls-96: only for the focus the page has the knobs on. A pad
    // pressed since (its focus still moving, or done but not yet on the
    // knobs) waits for its own turn, or the pad it moves from would save
    // the knobs of the pad before it (a fast mash).
    inline void SetFxLive(uint32_t seen)
    {
        if(focus_slot_ < 0 && seen == focus_count_) fx_live_ok_ = true;
    }
    // The pad whose chain follows knob 4 as it turns (-1: none).
    inline int PadFxLiveSlot() const
    {
        return (fx_live_ok_ && per_key_mode_ && temp_waiting_ && focus_slot_ < 0 && TempIsSlotAudio())
                   ? temp_origin_ : -1;
    }
    // A pad's effect settings as it plays them out of focus.
    inline float PadFxAmount(int s, int page) const
    {
        return (s >= 0 && s < (int)kKidNumSlots) ? pad_fx_amt_[s][page % kFxPages] : FxNeutral(page);
    }
    inline int PadFxSlot(int c) const { return pfx_[c].dying ? -1 : pfx_[c].slot; }
    inline int PadFxCount() const
    {
        int n = 0;
        for(int c = 0; c < kKidPadFxChains; c++) n += pfx_[c].slot >= 0 ? 1 : 0;
        return n;
    }
    // controls-96 (Steve Dec 20: "unpleasant poping and artifacts when
    // mashing on keys with many layers"): each ringing note costs a share
    // of the block; with many layers the loop already takes about a third
    // of it, and a mash on top ran over (late blocks: the pops). Over this
    // load, fewer notes ring at once: the oldest goes (fast fade) as a new
    // one starts.
    inline size_t VoiceCap() const
    {
        return load_avg_ > kKidVoiceLoadHard ? kKidVoicesHard
             : load_avg_ > kKidVoiceLoadSoft ? kKidVoicesSoft : kKidMaxPoly;
    }
    // controls-97 (Steve Dec 21: "playing chords over 10 layers with fx
    // does make it fuzz out"): every note still sounding counts, a key let
    // go and ringing out included (96 counted only notes not yet let go,
    // so a run of chords piled up tails). A note already cut short (its
    // 4 ms fade) is on its way out and doesn't.
    static inline bool VoiceRinging(const KidVoice& v)
    {
        return v.active && !(v.env_target == 0.f && v.fast_release);
    }
    // The oldest ringing note, or -1.
    int OldestRinging(size_t* count = nullptr) const
    {
        size_t n = 0;
        int old = -1;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(!VoiceRinging(v)) continue;
            n++;
            if(old < 0 || (int32_t)(v.seq - voices_[old].seq) < 0) old = (int)i;
        }
        if(count) *count = n;
        return old;
    }
    inline void CutVoice(KidVoice& o)
    {
        o.key = -1;
        o.held = false;
        o.env_target = 0.f;
        o.fast_release = true;
    }
    void LimitVoicesForLoad()
    {
        const size_t cap = VoiceCap();
        if(cap >= kKidMaxPoly) return;
        for(;;)
        {
            size_t n = 0;
            const int old = OldestRinging(&n);
            if(n < cap || old < 0) return;
            CutVoice(voices_[old]);
        }
    }
    // controls-97: the safety valve. A block that ran (nearly) out of time
    // cuts the oldest ringing note at once, one at a time (the next once
    // the last one's fade is most of the way down, about 10 ms), so the
    // notes thin out until the blocks fit again. Without it a run of late
    // blocks left the main loop no time: key releases never got through,
    // held notes went on, and it never recovered (Steve Dec 21's lockup).
    void ShedForLate(float x)
    {
        if(x < kKidShedLoad) return;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(v.active && v.env_target == 0.f && v.fast_release && v.env >= .1f) return; // one already going (most of its 4 ms fade)
        }
        const int old = OldestRinging();
        if(old < 0) return;
        CutVoice(voices_[old]);
        load_shed_ = load_shed_ + 1;
    }
    inline int RingingCount() const
    {
        int n = 0;
        for(size_t i = 0; i < kKidMaxPoly; i++)
            if(voices_[i].active) n++;
        return n;
    }
    inline int PadFxLimit() const { return load_avg_ > kKidPadFxLoadCap ? kKidPadFxMin : kKidPadFxChains; }
    // Its effect goes with it (no more edits kept, or new audio).
    void PadFxForget(int s)
    {
        if(s < 0 || s >= (int)kKidNumSlots) return;
        for(int p = 0; p < kFxPages; p++) pad_fx_amt_[s][p] = FxNeutral(p);
    }
    // The audio interrupt's load, each block (the callback's share of its
    // block, from chompi_main).
    void NoteAudioLoad(float x, uint32_t dt = 0)
    {
        const uint32_t tag = isr_tag_ | (main_busy_ ? kIsrMain : 0u);
        isr_tag_ = 0;
        load_last_ = x;
        load_avg_ = load_avg_ + (x - load_avg_) * .01f;
        // controls-97: how many notes this block played, and the valve.
        const int nv = RingingCount();
        if(nv > load_most_notes_) load_most_notes_ = nv;
        // controls-101: how many notes and layers read with the cubic,
        // on average over this block's frames.
        const float cub = block_frames_ ? (float)cubic_reads_ / (float)block_frames_ : 0.f;
        cubic_reads_ = 0;
        ShedForLate(x);
        load_sum_ += x;
        load_blocks_ = load_blocks_ + 1;
        if(x >= 1.f) load_over_ = load_over_ + 1;
        if(x > load_peak_)
        {
            load_peak_ = x;
            load_peak_pads_ = PadFxCount();
            load_peak_layers_ = lvl_count_;
            load_peak_notes_ = nv;
            load_peak_cubic_ = cub;
            load_peak_tag_ = tag;
            // controls-94: and where its time went, as shares of the block:
            // [0] the buttons and knobs read before the engine, then each
            // part of it (cyc_ stamps), [7] the end of Process.
            const uint32_t end = KID_CYC();
            for(int i = 0; i < kLoadParts; i++) load_peak_part_[i] = 0.f;
            if(dt > 0)
            {
                const float k = x / (float)dt;
                const uint32_t eng = end - cyc_[0];
                load_peak_part_[0] = eng < dt ? k * (float)(dt - eng) : 0.f;
                uint32_t prev = cyc_[0];
                for(int i = 1; i < kLoadParts; i++)
                {
                    const uint32_t t = i < 7 ? cyc_[i] : end;
                    const uint32_t d = t - prev;
                    if((int32_t)d < 0 || d > dt) continue; // a part this block skipped
                    load_peak_part_[i] = k * (float)d;
                    prev = t;
                }
            }
        }
        if(x > load_boot_peak_)
        {
            load_boot_peak_ = x;
            load_boot_pads_ = PadFxCount();
            load_boot_layers_ = lvl_count_;
        }
    }
    inline float AudioLoadAvg() const { return load_avg_; }
    // controls-93: what a block did, for the load log.
    static constexpr uint32_t kIsrNote = 1, kIsrChain = 2, kIsrSteal = 4, kIsrFocus = 8,
                              kIsrClear = 16, kIsrLoop = 32, kIsrMain = 64;
    inline void NoteIsr(uint32_t t) { isr_tag_ = isr_tag_ | t; }
    static constexpr int kLoadParts = 8;
    inline float AudioLoadPeak() const { return load_boot_peak_; }
private:
    static bool FxAllNeutral(const float* a)
    {
        for(int p = 0; p < kFxPages; p++)
            if(fabsf(a[p] - FxNeutral(p)) > .001f) return false;
        return true;
    }
    // The pad a note's chain is keyed by (-1: not a pad's, or chromatic
    // CHOMPI's). CHOMPI's copy of the pad in focus is that pad's.
    inline int VoicePadKey(const KidVoice& v) const
    {
        if(!pfx_ready_ || v.sine || v.stream_ch >= 0) return -1;
        if(v.is_temp)
            return (per_key_mode_ && temp_waiting_ && TempIsSlotAudio()) ? temp_origin_ : -1;
        return (v.slot >= 0 && v.slot < (int)kKidNumSlots) ? v.slot : -1;
    }
    inline const float* PadFxTarget(int s, int live) const
    {
        return s == live ? fx_amount_ : pad_fx_amt_[s];
    }
    void PadFxTake(PadFx& x, int s, bool fresh, int live)
    {
        NoteIsr(kIsrChain);
        x.slot = s;
        x.next = -1;
        x.dying = false;
        x.gain = 1.f;
        x.tap.Forget();
        x.quiet = 0;
        x.echo_on = false;
        x.tap.want = 0.f;
        x.tap.cur = x.tap.old = 0.f;
        x.tap.x = 1.f;
        const float* t = PadFxTarget(s, live);
        // A pad's first note plays as it was set (wet at once); one already
        // ringing dry fades into it as knob 4 turns.
        for(int p = 0; p < kFxPages; p++) x.cur[p] = fresh ? t[p] : FxNeutral(p);
        x.filt.Init(sr_);
        x.filt.SetControl(x.cur[kFxFilter]);
        x.filt.SetRes(filter_res_);
        x.w->Init(sr_);
        x.w->SetFreq(0.f);
    }
    // ISR: the chain for a note of pad s: its index, -1 to play it dry, -2
    // to hold it a moment (a chain is being let go for it).
    int PadFxFor(int s, KidVoice& v, int live)
    {
        int free_c = -1, used = 0;
        for(int c = 0; c < kKidPadFxChains; c++)
        {
            PadFx& x = pfx_[c];
            if(!x.ok) continue;
            if(x.slot == s && !x.dying) return c;
            if(x.dying && x.next == s)
                return (v.env < .01f && v.env_target > 0.f) ? -2 : -1;
            if(x.slot < 0) { if(free_c < 0) free_c = c; }
            else used++;
        }
        // A new chain only for a note starting (or still held), per-key,
        // for a pad that has an effect.
        if(!per_key_mode_ || v.env_target <= 0.f || FxAllNeutral(PadFxTarget(s, live)))
            return -1;
        const bool fresh = v.env < .01f;
        if(free_c >= 0 && used < PadFxLimit())
        {
            PadFxTake(pfx_[free_c], s, fresh, live);
            return free_c;
        }
        // All taken: the pad played longest ago is let go (its notes fade
        // fast and its chain fades out), and the new pad gets its chain.
        int old_c = -1;
        uint32_t old_t = 0xffffffffu;
        for(int c = 0; c < kKidPadFxChains; c++)
        {
            const PadFx& x = pfx_[c];
            if(!x.ok || x.slot < 0 || x.dying) continue;
            const uint32_t t = slot_hit_[x.slot];
            if(t < old_t) { old_t = t; old_c = c; }
        }
        if(old_c < 0) return -1;
        PadFx& o = pfx_[old_c];
        NoteIsr(kIsrSteal);
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            KidVoice& u = voices_[i];
            if(!(u.active || u.env > .0005f) || &u == &v) continue;
            if(VoicePadKey(u) != o.slot) continue;
            u.held = false;
            u.env_target = 0.f;
            u.fast_release = true;
        }
        o.dying = true;
        o.next = s;
        return fresh ? -2 : -1;
    }
    // ISR, after the notes: each chain's effect on its pad's notes, into
    // the mix; then the shared reverb; then chains let go.
    __attribute__((noinline))
    void RunPadFx(float* mix_l, float* mix_r, size_t size, int live)
    {
        if(!pfx_ready_) return;
        bool any_rev = false;
        for(size_t i = 0; i < size; i++) prsend_l_[i] = prsend_r_[i] = 0.f;
        const float xstep = 1.f / (kKidEchoXfadeSec * sr_);
        const float fstep = 1.f / (kKidPadFxFadeSec * sr_);
        for(int c = 0; c < kKidPadFxChains; c++)
        {
            PadFx& x = pfx_[c];
            if(x.slot < 0) continue;
            const float* t = x.dying ? x.cur : PadFxTarget(x.slot, live);
            for(int p = 0; p < kFxPages; p++) daisysp::fonepole(x.cur[p], t[p], .002f);
            LayerFxRt f;
            LayerFxParams(f, x.cur, t, &x.filt, x.w);
            f.on &= 7;
            const float e = fx_bypassed_ ? 0.f : x.cur[kFxEcho];
            const bool echo = !fx_bypassed_ && (e > .001f || t[kFxEcho] > .001f);
            if(!echo) x.tap.Forget(); // what's in the line is old from here
            else if(!x.dying) x.tap.want = EchoFrames(t[kFxEcho]);
            x.echo_on = echo;
            const float rv = fx_bypassed_ ? 0.f : x.cur[kFxReverb];
            const bool rev = prev_ != nullptr && !fx_bypassed_ && (rv > .001f || t[kFxReverb] > .001f);
            const float ra = rv * kKidReverbMix;
            if(rev) any_rev = true;
            const float fb = e * .6f;
            const float wet = e * kKidEchoWet;
            float pk = 0.f;
            bool bad = false;
            for(size_t i = 0; i < size; i++)
            {
                float l = x.l[i], r = x.r[i];
                if(f.on) LayerFxSample(f, l, r);
                // controls-93: a chain that goes wrong plays silence and
                // starts over; it never sends junk on into the mix.
                if(!(fabsf(l) < 64.f) || !(fabsf(r) < 64.f)) { l = r = 0.f; bad = true; }
                if(echo)
                {
                    const InterpolatedDelayLine::AudioSample d = TapRead(x.del, x.tap, xstep);
                    const float dl = s162f(d.l), dr = s162f(d.r);
                    const float din = (l + r) * .5f + dr * fb;
                    const InterpolatedDelayLine::AudioSample w = {
                        (int16_t)f2s16(daisysp::fclamp(din, -1.f, 1.f)),
                        (int16_t)f2s16(daisysp::fclamp(dl, -1.f, 1.f))};
                    x.del.Write(w);
                    x.tap.Wrote();
                    l = l * (1.f - wet * .5f) + dl * wet;
                    r = r * (1.f - wet * .5f) + dr * wet;
                }
                if(x.dying) x.gain = fmaxf(0.f, x.gain - fstep);
                if(rev)
                {
                    prsend_l_[i] += l * ra * x.gain;
                    prsend_r_[i] += r * ra * x.gain;
                    l *= 1.f - ra;
                    r *= 1.f - ra;
                }
                l *= x.gain;
                r *= x.gain;
                mix_l[i] += l;
                mix_r[i] += r;
                pk = fmaxf(pk, fmaxf(fabsf(l), fabsf(r)));
            }
            if(bad)
            {
                x.filt.Init(sr_);
                x.filt.SetControl(x.cur[kFxFilter]);
                x.filt.SetRes(filter_res_);
                x.w->Init(sr_);
                x.tap.Forget();
                pad_fx_resets_++;
            }
            // Let go: dropped and faded out; or no notes and quiet long
            // enough for its echo to have died; or set back to no effect
            // (then it's see-through, its notes go on dry).
            x.pk = pk;
            bool done = false;
            if(x.dying)
                done = x.gain <= 0.f;
            else if(FxAllNeutral(x.cur) && FxAllNeutral(t))
                done = true;
            else
            {
                x.quiet = (x.voices == 0 && pk < 1e-3f) ? x.quiet + (int32_t)size : 0;
                done = x.quiet >= (int32_t)(kKidPadFxQuietSec * sr_);
            }
            if(!done) continue;
            if(x.dying)
            {
                // Its pad's last notes are gone with it.
                const int old = x.slot;
                for(size_t i = 0; i < kKidMaxPoly; i++)
                {
                    KidVoice& u = voices_[i];
                    if(u.env_target > 0.f || VoicePadKey(u) != old) continue;
                    u.env = 0.f;
                    u.active = false;
                }
                const int n = x.next;
                if(n >= 0) PadFxTake(x, n, true, live);
                else x.slot = -1;
                x.dying = false;
            }
            else
                x.slot = -1;
        }
        // The pads' reverb: what they sent this block. It rings on 8 s
        // after the last send, then is cleared.
        if(prev_ == nullptr) return;
        if(any_rev)
            prev_tail_ = (int32_t)(sr_ * 8.f);
        else if(prev_tail_ <= 0)
        {
            // controls-93: cleared a part each block (all of it at once
            // was most of a block).
            if(prev_on_) { prev_on_ = false; prev_clear_at_ = 0; prev_clearing_ = true; }
            if(prev_clearing_) { NoteIsr(kIsrClear); prev_clearing_ = !prev_->ClearPart(prev_clear_at_, kKidRevClearPart); }
            return;
        }
        else
            prev_tail_ -= (int32_t)size;
        if(prev_clearing_) // back before it was all cleared: the rest now
        {
            NoteIsr(kIsrClear);
            prev_->ClearPart(prev_clear_at_, 1u << 20);
            prev_clearing_ = false;
        }
        prev_on_ = true;
        for(size_t i = 0; i < size; i++)
        {
            float sl = prsend_l_[i], sr = prsend_r_[i];
            if(!(fabsf(sl) < 64.f)) sl = 0.f; // controls-93: never junk into it
            if(!(fabsf(sr) < 64.f)) sr = 0.f;
            prev_->Process(&sl, &sr);
            mix_l[i] += sl;
            mix_r[i] += sr;
        }
    }
    // ISR: CHOMPI's effect has nothing to play (its pad is in its own
    // chain): it follows knob 4, and its tails go.
    void IdleFx()
    {
        for(int p = 0; p < kFxPages; p++) daisysp::fonepole(fx_cur_[p], fx_amount_[p], .002f);
        if(fx_echo_on_) { StartDelClear(); fx_echo_on_ = false; }
        if(fx_rev_on_) { StartRevClear(); fx_rev_on_ = false; }
        StepRevClear();
    }
    // controls-96: CHOMPI's reverb cleared a part each block, like the
    // pads' (controls-93). All of it at once was the "fx" spike in Steve's
    // load log (Dec 20: 56 to 71% of a block, popping with many layers):
    // it ran each time CHOMPI's effect went quiet or its pad moved to its
    // own chain.
    size_t rev_clear_at_ = 0;
    volatile bool rev_clearing_ = false;
    void StartRevClear() { rev_clear_at_ = 0; rev_clearing_ = true; }
    void StepRevClear()
    {
        if(!rev_clearing_) return;
        NoteIsr(kIsrClear);
        rev_clearing_ = !reverb_->ClearPart(rev_clear_at_, kKidRevClearPart);
    }
    void FinishRevClear() // wanted back before it was all cleared: the rest now
    {
        if(!rev_clearing_) return;
        NoteIsr(kIsrClear);
        reverb_->ClearPart(rev_clear_at_, 1u << 20);
        rev_clearing_ = false;
    }
public:
    void ClearFxTails(bool isr = false)
    {
        StartDelClear();
        if(isr)
            StartRevClear();
        else
        {
            reverb_->Clear(); // main loop (a bake starts or ends)
            rev_clearing_ = false;
        }
        warble_.Init(sr_);
        warble_.SetFreq(0.f);
        warble_.SetDepth(warble_depth_);
        // Start from each effect's own "off" so it fades in from no
        // effect (the filter used to sweep up from dark low-pass).
        for(int p = 0; p < kFxPages; p++) fx_cur_[p] = FxNeutral(p);
        fx_echo_on_ = fx_rev_on_ = false;
        fx_active_ = false;
    }

    // ---- Effects bake (controls-32, Dec 5, Steve: "effects should apply
    // to what's in the chompi editor, not everything") ----
    // The effect is live only on what's on CHOMPI. Keeping it on a key
    // (and picking something else after the loop) renders the effect into
    // the audio, a chunk per main-loop pass, with the engine's own effect
    // (the ISR leaves it alone meanwhile: fx_hold_, two blocks to be
    // sure), then sets the knob's effect back to none. A sound gets its
    // trimmed window plus the echo's tail (up to 3 s, while room is left)
    // and its trims open fully; a loop's levels are each rendered round
    // the loop (the end's tail runs on over the start).
public:
    enum class BakeKind : uint8_t { NONE, TEMP, LOOP, FILE };
    inline void SetFxOnLoop(bool b) { fx_on_loop_ = b; }
    inline bool IsBaking() const { return bake_kind_ != BakeKind::NONE; }
    inline uint32_t BakeCount() const { return bake_count_; }
    bool FxIsOn() const
    {
        if(fx_bypassed_) return false;
        for(int p = 0; p < kFxPages; p++)
            if(fabsf(fx_amount_[p] - FxNeutral(p)) > .001f) return true;
        return false;
    }
    bool RequestBake(BakeKind k)
    {
        if(IsBaking() || !FxIsOn()) return false;
        if(k == BakeKind::TEMP)
        {
            // controls-38: a long sound's effect is baked as it's kept,
            // from the card (store_fx_), not here.
            if(!temp_waiting_ || temp_.Empty() || recording_ || TempLong()) return false;
            TempUnalias(true); // controls-90: the bake writes it in place
            MipDrop(&temp_);   // controls-105
            temp_.gen = temp_.gen + 1; // voices stop reading it
        }
        else
        {
            if(!fx_on_loop_ || loop_.Empty() || lvl_count_ < 1 || LoopLocked()
               || loop_state_ == KidLoopState::RECORDING || loop_state_ == KidLoopState::ARMED)
                return false;
            if(loop_state_ == KidLoopState::OVERDUBBING) StopOverdub();
            loop_changed_ = true; // no longer the loop on its key
        }
        fx_hold_ = true;
        bake_block_ = isr_blocks_;
        bake_phase_ = 0;
        bake_lvl_ = 0;
        bake_kind_ = k;
        return true;
    }
    __attribute__((noinline))
    KID_OS void PollBake()
    {
        if(!IsBaking() || bake_kind_ == BakeKind::FILE) return; // FILE: PollLongStore
        if(bake_phase_ == 0)
        {
            if((int32_t)(isr_blocks_ - bake_block_) < 2) return;
            BakeStart();
        }
        float bl[64], br[64];
        const bool loop = bake_kind_ == BakeKind::LOOP;
        int16_t* m = loop ? lvl_mem_[bake_lvl_] : temp_.mem;
        const size_t cap = loop ? loop_.Length() : temp_.capacity_frames;
        const float g = bake_gain_ > .01f ? bake_gain_ : .01f;
        for(int chunk = 0; chunk < 75; chunk++) // ~0.1 s of audio a pass
        {
            // Phase 1: the loop's last stretch, to wind the effect up (not
            // written). Phase 2: the audio. Phase 3: a sound's echo tail.
            size_t n = 64;
            if(bake_phase_ != 3 && bake_end_ - bake_pos_ < n) n = bake_end_ - bake_pos_;
            if(bake_phase_ == 3 && cap - bake_w_ < n) n = cap - bake_w_;
            for(size_t i = 0; i < n; i++)
            {
                if(bake_phase_ == 3) { bl[i] = br[i] = 0.f; continue; }
                bl[i] = (float)m[(bake_pos_ + i) * 2] * (g / 32768.f);
                br[i] = (float)m[(bake_pos_ + i) * 2 + 1] * (g / 32768.f);
            }
            if(n > 0) ApplyFx(bl, br, n);
            float pk = 0.f;
            if(bake_phase_ != 1)
                for(size_t i = 0; i < n; i++)
                {
                    m[(bake_w_ + i) * 2] = f2s16(daisysp::fclamp(bl[i] / g, -1.f, 1.f));
                    m[(bake_w_ + i) * 2 + 1] = f2s16(daisysp::fclamp(br[i] / g, -1.f, 1.f));
                    pk = fmaxf(pk, fmaxf(fabsf(bl[i]), fabsf(br[i])));
                }
            bake_pos_ += n;
            if(bake_phase_ != 1) bake_w_ += n;
            if(bake_phase_ == 3)
            {
                bake_quiet_ = pk < .0005f ? bake_quiet_ + n : 0;
                if(n == 0 || bake_w_ >= bake_tail_end_ || bake_quiet_ >= (size_t)(sr_ * .1f))
                {
                    temp_.length_frames = bake_w_ - bake_quiet_;
                    temp_meta_.start_trim = 0.f;
                    temp_meta_.end_trim = 0.f;
                    BakeFinish();
                    return;
                }
            }
            else if(bake_pos_ >= bake_end_)
            {
                if(bake_phase_ == 1) { bake_phase_ = 2; bake_pos_ = 0; bake_end_ = cap; continue; }
                if(!loop)
                {
                    bake_phase_ = 3;
                    bake_quiet_ = 0;
                    const size_t room = cap > bake_w_ ? cap - bake_w_ : 0;
                    const size_t tail = (size_t)(sr_ * 3.f);
                    bake_tail_end_ = bake_w_ + (room < tail ? room : tail);
                    continue;
                }
                if(++bake_lvl_ >= lvl_count_)
                {
                    PostLayerPlan();
                    loop_peaks_dirty_ = true;
                    BakeFinish();
                    return;
                }
                BakeStart();
                return;
            }
        }
    }
private:
    void BakeStart()
    {
        // The effects as set, from their start (no fade in).
        ClearFxTails();
        for(int p = 0; p < kFxPages; p++) fx_cur_[p] = fx_amount_[p];
        bake_w_ = 0;
        if(bake_kind_ == BakeKind::LOOP)
        {
            const size_t len = loop_.Length();
            const size_t wind = (size_t)(sr_ * 1.5f);
            bake_phase_ = 1;
            bake_pos_ = len > wind ? len - wind : 0;
            bake_end_ = len;
            bake_gain_ = loop_vol_target_;
        }
        else
        {
            const size_t len = temp_.Length();
            size_t a = (size_t)(temp_meta_.start_trim * (float)len);
            size_t b = len - (size_t)(temp_meta_.end_trim * (float)len);
            if(b <= a || b > len) { a = 0; b = len; }
            bake_phase_ = 2;
            bake_pos_ = a;
            bake_end_ = b;
            bake_gain_ = temp_meta_.volume;
        }
    }
    void BakeFinish()
    {
        for(int p = 0; p < kFxPages; p++) fx_amount_[p] = FxNeutral(p);
        ClearFxTails();
        if(bake_kind_ == BakeKind::TEMP) temp_.gen = temp_.gen + 1;
        bake_kind_ = BakeKind::NONE;
        bake_count_++;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        fx_hold_ = false;
    }
    volatile bool fx_on_loop_ = false; // the loop is picked: the effect is on it
    volatile bool fx_hold_ = false;    // a bake has the effect: the ISR plays dry
    BakeKind bake_kind_ = BakeKind::NONE;
    uint8_t bake_phase_ = 0;
    uint32_t bake_block_ = 0;
    int bake_lvl_ = 0;
    size_t bake_pos_ = 0, bake_end_ = 0, bake_w_ = 0, bake_quiet_ = 0, bake_tail_end_ = 0;
    float bake_gain_ = 1.f;
    uint32_t bake_count_ = 0;
    bool store_bake_checked_ = false;
private:
    // controls-37 (Dec 5, Steve: "agree with your fx suggestions
    // including stacking"): every effect set plays at once, as on a loop
    // layer, in the order lo-fi, filter, warble, echo, reverb. Each
    // glides to its own setting.
    __attribute__((noinline)) void ApplyFx(float* l, float* r, size_t size)
    {
        if(fx_bypassed_)
            return; // all FX off, amounts preserved
        bool any = false;
        for(int p = 0; p < kFxPages; p++)
        {
            daisysp::fonepole(fx_cur_[p], fx_amount_[p], .002f);
            const float off = FxNeutral(p);
            if(fabsf(fx_amount_[p] - off) > .001f || fabsf(fx_cur_[p] - off) > .001f)
                any = true;
        }
        if(!any)
        {
            // No effect. Once it has faded out, clear the echo and
            // reverb, so turning one back up later doesn't replay
            // what was in it back then.
            if(fx_active_)
                ClearFxTails(true);
            StepRevClear();
            return;
        }
        fx_active_ = true;
        // Lo-fi, filter and warble as a layer's (bits 1, 2, 4).
        LayerFxRt f;
        LayerFxParams(f, fx_cur_, fx_amount_, &filter_, &warble_);
        f.on &= 7;
        // Echo: a ping-pong delay. Delay time adjustable (hold-and-rotate
        // on knob 4, 0.1..1 s, default 0.375 s).
        const float e = fx_cur_[kFxEcho];
        const bool echo = e > .001f || fx_amount_[kFxEcho] > .001f;
        if(!echo && fx_echo_on_) StartDelClear(); // turned down: no replay
        fx_echo_on_ = echo;
        // Reverb: a big space, the wet share up to kKidReverbMix.
        const float rv = fx_cur_[kFxReverb];
        const bool rev = rv > .001f || fx_amount_[kFxReverb] > .001f;
        if(!rev && fx_rev_on_) StartRevClear();
        if(rev) FinishRevClear();
        else StepRevClear();
        fx_rev_on_ = rev;
        if(rev)
        {
            reverb_->SetAmount(rv * kKidReverbMix);
            reverb_->SetTime(kKidReverbTime);
        }
        // controls-80 (Steve Dec 17: "the echo is too weak"): louder
        // repeats (wet was e * .5), and the dial reaches further (.85).
        const float fb = e * .6f;
        const float wet = e * kKidEchoWet;
        const float xstep = 1.f / (kKidEchoXfadeSec * sr_);
        for(size_t i = 0; i < size; i++)
        {
            if(f.on) LayerFxSample(f, l[i], r[i]);
            if(echo)
            {
                const InterpolatedDelayLine::AudioSample d = TapRead(del_, chompi_tap_, xstep); // controls-81
                const float dl = s162f(d.l), dr = s162f(d.r);
                const float mono = (l[i] + r[i]) * .5f;
                const float din = mono + dr * fb;
                const InterpolatedDelayLine::AudioSample w = {
                    (int16_t)f2s16(daisysp::fclamp(din, -1.f, 1.f)),
                    (int16_t)f2s16(daisysp::fclamp(dl, -1.f, 1.f))};
                del_.Write(w);
                chompi_tap_.Wrote();
                l[i] = l[i] * (1.f - wet * .5f) + dl * wet;
                r[i] = r[i] * (1.f - wet * .5f) + dr * wet;
            }
            if(rev) reverb_->Process(&l[i], &r[i]);
        }
    }

    // Waveform slices over a sub-window of a RAM buffer (for a stored loop,
    // whose file is the trim window).
    static void ComputeWaveformWindow(const KidBuffer* buf, size_t start,
                                      size_t end, float* peaks)
    {
        for(size_t s = 0; s < kKidWaveSlices; s++)
            peaks[s] = 0.f;
        if(buf == nullptr || buf->mem == nullptr || end <= start)
            return;
        const size_t len = end - start;
        const size_t per = len / kKidWaveSlices;
        float max_peak = 0.f;
        for(size_t s = 0; s < kKidWaveSlices; s++)
        {
            const size_t base = start + s * per;
            const size_t e = (s == kKidWaveSlices - 1) ? end : base + per;
            float peak = 0.f;
            for(size_t i = base; i < e; i++)
            {
                const float l = fabsf((float)buf->mem[i * 2] * (1.f / 32768.f));
                const float r = fabsf((float)buf->mem[i * 2 + 1] * (1.f / 32768.f));
                if(l > peak) peak = l;
                if(r > peak) peak = r;
            }
            peaks[s] = peak;
            if(peak > max_peak) max_peak = peak;
        }
        if(max_peak > 0.f)
        {
            for(size_t s = 0; s < kKidWaveSlices; s++)
                peaks[s] /= max_peak;
        }
    }

    // ---- WAV file helpers (main loop only) ---------------------------------------
    static uint32_t ReadU32(const uint8_t* p)
    {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
             | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }
    static uint16_t ReadU16(const uint8_t* p)
    {
        return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    }
    static void WriteU32(uint8_t* p, uint32_t v)
    {
        p[0] = (uint8_t)(v & 0xff);
        p[1] = (uint8_t)((v >> 8) & 0xff);
        p[2] = (uint8_t)((v >> 16) & 0xff);
        p[3] = (uint8_t)((v >> 24) & 0xff);
    }
    static void WriteU16(uint8_t* p, uint16_t v)
    {
        p[0] = (uint8_t)(v & 0xff);
        p[1] = (uint8_t)((v >> 8) & 0xff);
    }

    // Walks RIFF chunks; finds fmt (must be PCM 16-bit stereo 48 kHz) and data.
    // Leaves the file positioned at the start of the data chunk.
    // Returns false if the file isn't a WAV we can play.
    bool ParseWavHeader(FIL* f, uint32_t* data_bytes, void* kmet = nullptr,
                        uint32_t kmet_size = 0, bool* got_kmet = nullptr)
    {
        if(got_kmet) *got_kmet = false;
        uint8_t hdr[12];
        UINT br = 0;
        if(f_read(f, hdr, 12, &br) != FR_OK || br < 12)
            return false;
        if(memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0)
            return false;

        bool have_fmt = false, have_data = false;
        while(!have_data)
        {
            uint8_t ch[8];
            if(f_read(f, ch, 8, &br) != FR_OK || br < 8)
                return false;
            const uint32_t size = ReadU32(ch + 4);
            if(memcmp(ch, "fmt ", 4) == 0)
            {
                uint8_t fmt[16];
                if(f_read(f, fmt, 16, &br) != FR_OK || br < 16)
                    return false;
                if(size > 16)
                    f_lseek(f, f_tell(f) + (size - 16));
                const uint16_t audio_fmt = ReadU16(fmt + 0);
                const uint16_t channels = ReadU16(fmt + 2);
                const uint32_t rate = ReadU32(fmt + 4);
                const uint16_t bits = ReadU16(fmt + 14);
                if(audio_fmt != 1 || channels != 2 || rate != 48000 || bits != 16)
                    return false;
                have_fmt = true;
            }
            else if(memcmp(ch, "data", 4) == 0)
            {
                *data_bytes = size;
                have_data = true;
            }
            else if(kmet != nullptr && size == kmet_size && memcmp(ch, "kmet", 4) == 0)
            {
                // controls-63: a dry take's knob 4 setting and trims.
                if(f_read(f, kmet, size, &br) != FR_OK || br < size)
                    return false;
                if(size & 1) f_lseek(f, f_tell(f) + 1);
                if(got_kmet) *got_kmet = true;
            }
            else
            {
                // Skip unknown chunk (chunks are word-aligned).
                const uint32_t skip = size + (size & 1);
                f_lseek(f, f_tell(f) + skip);
            }
        }
        return have_fmt && have_data;
    }

    // ---- controls-63: the dry take (see SetDryMem) ----
    struct __attribute__((packed)) KidDryChunk
    {
        float   dial;        // knob 4's dial when kept (.5 = dry)
        float   sound_start, sound_end, start_trim, end_trim;
        uint8_t has_pitch;
        uint8_t reserved[3];
        float   pitch_freq, pitch_cents, attack, decay;
        float   wave_peaks[kKidWaveSlices];
    };
    void DropDry(int slot)
    {
        if(dry_loading_ && dry_load_slot_ == slot) AbortDryLoad();
        char d[16];
        SlotFile(slot, "dry", d, sizeof(d));
        f_unlink(d);
    }
    void StashDry()
    {
        if(dry_.mem == nullptr || temp_.Empty() || TempLong()) return;
        const size_t n = temp_.Length() < dry_.capacity_frames ? temp_.Length() : dry_.capacity_frames;
        dry_read_ = false;
        dry_.Clear(); // controls-121: a new take here (its reading follows)
        std::copy(&temp_.mem[0], &temp_.mem[n * 2], &dry_.mem[0]);
        dry_.length_frames = n;
        if(n == temp_.Length()) CopyAnalysis(dry_, temp_);
        dry_meta_ = temp_meta_;
        for(int p = 0; p < kFxPages; p++) dry_amt_[p] = fx_amount_[p];
        dry_dial_ = chompi_fx_dial_;
        dry_stashed_ = true;
    }
    // After the wet copy went to the key: CHOMPI back on the dry take,
    // with the effect it had (the key plays the wet copy).
    void RestoreDryToTemp()
    {
        TempClear();
        const size_t n = dry_.Length();
        std::copy(&dry_.mem[0], &dry_.mem[n * 2], &temp_.mem[0]);
        temp_.length_frames = n;
        CopyAnalysis(temp_, dry_); // controls-121: not read again
        const float vol = temp_meta_.volume;
        temp_meta_ = dry_meta_;
        temp_meta_.volume = vol;
        temp_meta_.source = KidSlotSource::EMPTY;
        for(int p = 0; p < kFxPages; p++) fx_amount_[p] = dry_amt_[p];
        chompi_fx_dial_ = dry_dial_;
        dry_restore_dial_ = dry_dial_;
        dry_restore_count_++;
        dry_write_pending_ = true;
    }
    bool BeginDryWrite()
    {
        if(dry_.mem == nullptr || dry_.Empty()) return false;
        char tmp[16];
        SlotFile(store_slot_, "tmp", tmp, sizeof(tmp));
        SlotFile(store_slot_, "dry", store_final_name_, sizeof(store_final_name_));
        if(f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
            return false;
        KidDryChunk c;
        memset(&c, 0, sizeof(c));
        c.dial = dry_dial_;
        c.sound_start = dry_meta_.sound_start;
        c.sound_end = dry_meta_.sound_end;
        c.start_trim = dry_meta_.start_trim;
        c.end_trim = dry_meta_.end_trim;
        c.has_pitch = dry_meta_.has_pitch ? 1 : 0;
        c.reserved[0] = dry_meta_.chord ? 1 : 0; // controls-79
        c.pitch_freq = dry_meta_.pitch_freq;
        c.pitch_cents = dry_meta_.pitch_cents;
        c.attack = dry_meta_.attack;
        c.decay = dry_meta_.decay;
        for(size_t i = 0; i < kKidWaveSlices; i++) c.wave_peaks[i] = dry_meta_.wave_peaks[i];
        WriteWavHead(&store_file_, &c, (uint32_t)sizeof(c), (uint32_t)(dry_.Length() * 4));
        store_src_ = &dry_;
        store_src_offset_ = 0;
        store_total_frames_ = dry_.Length();
        store_frames_written_ = 0;
        dry_writing_ = true;
        return true;
    }
    void AbortDryLoad()
    {
        if(!dry_loading_) return;
        if(!dry_read_) f_close(&dry_file_); // (closed once loaded)
        dry_read_ = false;
        dry_loading_ = false;
    }
    void BeginDryLoad(int slot)
    {
        AbortDryLoad();
        if(dry_.mem == nullptr || dry_writing_ || dry_write_pending_ || TempLong()) return;
        char n[16];
        SlotFile(slot, "dry", n, sizeof(n));
        if(f_open(&dry_file_, n, FA_READ) != FR_OK) return;
        uint32_t bytes = 0;
        bool got = false;
        if(!ParseWavHeader(&dry_file_, &bytes, &dry_chunk_, (uint32_t)sizeof(dry_chunk_), &got) || !got)
        {
            f_close(&dry_file_);
            return;
        }
        dry_load_total_ = bytes / 4;
        if(dry_load_total_ > dry_.capacity_frames) dry_load_total_ = dry_.capacity_frames;
        dry_read_ = false;
        dry_.Clear(); // controls-121: whatever reading it had is for another take
        dry_load_done_ = 0;
        dry_load_slot_ = slot;
        dry_load_gen_ = temp_.gen;
        dry_loading_ = true;
    }
    // A chunk a main-loop pass; then CHOMPI swaps to the dry take and the
    // page puts knob 4 on its effect. Dropped if CHOMPI moved on (a new
    // take, another key) or knob 4 was turned meanwhile.
    void PollDryLoad()
    {
        if(dry_swap_wait_)
        {
            // controls-87: the swap waits until what still plays CHOMPI's
            // copy has moved onto the key's own sound (or faded).
            if(temp_.gen != dry_load_gen_ || GetTempOrigin() != dry_load_slot_ || recording_
               || IsBaking() || fabsf(chompi_fx_dial_ - .5f) > 1e-4f)
                dry_swap_wait_ = false;
            else if(RetempDone())
            {
                dry_swap_wait_ = false;
                SwapInDry(dry_load_done_);
            }
            return;
        }
        if(!dry_loading_) return;
        if(temp_.gen != dry_load_gen_ || GetTempOrigin() != dry_load_slot_ || recording_
           || IsBaking() || fabsf(chompi_fx_dial_ - .5f) > 1e-4f)
        {
            AbortDryLoad();
            return;
        }
        const size_t left = dry_load_total_ - dry_load_done_;
        const size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        if(want > 0)
        {
            UINT br = 0;
            if(f_read(&dry_file_, &dry_.mem[dry_load_done_ * 2], want * 4, &br) != FR_OK || br == 0)
            {
                AbortDryLoad();
                return;
            }
            dry_load_done_ += br / 4;
            if(dry_load_done_ < dry_load_total_) return;
        }
        if(!dry_read_)
        {
            f_close(&dry_file_);
            if(dry_load_done_ == 0) { dry_loading_ = false; return; }
            // controls-121 (Steve Jan 1, "Fix all four"): the dry take's
            // note reading is done before it swaps in (the key's wet copy,
            // read already, plays meanwhile), so CHOMPI never plays it on
            // tape while it's read, brighter and at another level.
            dry_.length_frames = dry_load_done_;
            dry_rmeta_ = KidSlotMeta();
            dry_rmeta_.source = KidSlotSource::MIC;
            dry_rmeta_.has_pitch = dry_chunk_.has_pitch != 0;
            dry_rmeta_.chord = dry_chunk_.reserved[0] == 1 ? 1 : 0;
            dry_rmeta_.pitch_freq = dry_chunk_.pitch_freq;
            dry_read_ = true;
        }
        if(DryReading()) return;
        dry_read_ = false;
        dry_loading_ = false;
        // controls-87: no StopAllVoices (it cut every pad): CHOMPI's notes
        // move onto the key's own sound, then the dry take swaps in.
        dry_swap_wait_ = true;
        PushRetemp(TempIsSlotAudio() ? temp_origin_ : -1);
    }
    void SwapInDry(size_t n)
    {
        temp_waiting_ = false;
        TempClear();
        std::copy(&dry_.mem[0], &dry_.mem[n * 2], &temp_.mem[0]);
        temp_.length_frames = n;
        const KidDryChunk& c = dry_chunk_;
        temp_meta_.sound_start = c.sound_start;
        temp_meta_.sound_end = c.sound_end;
        temp_meta_.start_trim = c.start_trim;
        temp_meta_.end_trim = c.end_trim;
        temp_meta_.has_pitch = c.has_pitch != 0;
        temp_meta_.chord = c.reserved[0] == 1 ? 1 : 0;
        temp_meta_.pitch_freq = c.pitch_freq;
        temp_meta_.pitch_cents = c.pitch_cents;
        temp_meta_.attack = c.attack;
        temp_meta_.decay = c.decay;
        for(size_t i = 0; i < kKidWaveSlices; i++) temp_meta_.wave_peaks[i] = c.wave_peaks[i];
        CopyAnalysis(temp_, dry_); // controls-121: read before the swap
        temp_waiting_ = true;
        dry_restore_dial_ = daisysp::fclamp(c.dial, 0.f, 1.f);
        // controls-87: edits kept for this key, in the dry take's terms.
        const int ds = dry_load_slot_;
        if(ds >= 0 && ds < (int)kKidNumSlots && pend_[ds].on)
        {
            const KidPendEdit& pe = pend_[ds];
            temp_meta_.start_trim = pe.st;
            temp_meta_.end_trim = pe.et;
            temp_meta_.attack = pe.atk;
            temp_meta_.decay = pe.dec;
            dry_restore_dial_ = pe.dial;
            temp_edited_ = true;
        }
        dry_restore_count_++;
    }
    // controls-72 kept an unsaved loop over a restart in loop.lay;
    // controls-77 turned that off and controls-83 removed the code (and
    // CHOMPI's chompi.wav, controls-66); BootDropUnsaved removes old
    // copies. Reopen still knows this name.
    static constexpr const char* kLoopKeepLay = "loop.lay";
    static constexpr int kLoopKeepSlot = (int)kKidNumSlots; // reopen's name for it
    // A WAV head (RIFF, fmt: stereo 16-bit 48 kHz), a "kmet" chunk, then
    // the data chunk's head. False if the card wouldn't take it.
    KID_SMALL bool WriteWavHead(FIL* f, const void* kmet, uint32_t kmet_size, uint32_t data_bytes)
    {
        uint8_t hdr[36];
        memcpy(hdr, "RIFF", 4);
        WriteU32(hdr + 4, 4 + 24 + 8 + kmet_size + 8 + data_bytes);
        memcpy(hdr + 8, "WAVE", 4);
        memcpy(hdr + 12, "fmt ", 4);
        WriteU32(hdr + 16, 16);
        WriteU16(hdr + 20, 1);
        WriteU16(hdr + 22, 2);
        WriteU32(hdr + 24, 48000);
        WriteU32(hdr + 28, 48000 * 4);
        WriteU16(hdr + 32, 4);
        WriteU16(hdr + 34, 16);
        UINT bw = 0;
        bool ok = f_write(f, hdr, 36, &bw) == FR_OK && bw == 36;
        uint8_t ch[8];
        memcpy(ch, "kmet", 4);
        WriteU32(ch + 4, kmet_size);
        ok = ok && f_write(f, ch, 8, &bw) == FR_OK && f_write(f, kmet, kmet_size, &bw) == FR_OK && bw == kmet_size;
        memcpy(ch, "data", 4);
        WriteU32(ch + 4, data_bytes);
        return ok && f_write(f, ch, 8, &bw) == FR_OK && bw == 8;
    }
    KidBuffer dry_;
    KidSlotMeta dry_meta_;
    float dry_amt_[kFxPages] = {0.f, 0.f, 0.f, 0.f, .5f};
    float dry_dial_ = .5f;
    float chompi_fx_dial_ = .5f;
    // ---- controls-92: the pads' own effect chains ----
    PadFx pfx_[kKidPadFxChains];
    bool pfx_ready_ = false;
    float pad_fx_amt_[kKidNumSlots][kFxPages];
    uint32_t slot_hit_[kKidNumSlots] = {0};
    uint32_t hit_seq_ = 0;
    volatile bool fx_live_ok_ = true;
    daisysp::Reverb* prev_ = nullptr; // the pads' shared reverb (a send)
    uint32_t pad_fx_resets_ = 0; // controls-93: chains that went wrong and started over
    size_t prev_clear_at_ = 0;  // controls-93: cleared a part a block
    bool prev_clearing_ = false;
    float prsend_l_[64], prsend_r_[64];
    bool prev_on_ = false;
    int32_t prev_tail_ = 0;
    // The audio interrupt's load (controls-92): share of each block used.
    volatile float load_avg_ = 0.f, load_peak_ = 0.f, load_boot_peak_ = 0.f;
    volatile float load_last_ = 0.f;
    volatile int load_peak_pads_ = 0, load_peak_layers_ = 0, load_boot_pads_ = 0, load_boot_layers_ = 0;
    volatile uint32_t load_blocks_ = 0, load_over_ = 0;
    volatile int load_peak_notes_ = 0, load_most_notes_ = 0; // controls-97
    volatile uint16_t trim_starts_[kKidNumSlots + 1] = {}, trim_ends_[kKidNumSlots + 1] = {}; // controls-97
    volatile uint32_t load_shed_ = 0;
    // controls-93: what each block did that costs (kIsr*), so the log can
    // say what its peak block was doing.
    volatile uint32_t isr_tag_ = 0, load_peak_tag_ = 0;
    size_t block_frames_ = 0;
    uint32_t cubic_reads_ = 0;            // controls-101: cubic reads this block (audio interrupt only)
    // controls-104: the smoothed copies (see MipRead)
    const KidBuffer* mip_buf_ = nullptr;
    volatile uint8_t mip_ok_ = 0;
    bool mip_job_ = false, mip_taps_ok_ = false, mip_off_ = false; // mip_off_: tests only
    uint32_t mip_gen_ = 0, mip_made_ = 0;
    mutable volatile uint32_t mip_reads_ = 0;
    size_t mip_len_ = 0, mip_n1_ = 0, mip_n2_ = 0, mip_w_ = 0;
    const int16_t* mip_src_ = nullptr;
    int16_t* mip_mem_ = nullptr;
    float mip_h_[kMipHalfTaps] = {};
    float mip_c_ = .5f;
    volatile float load_peak_cubic_ = 0.f; // and how many readers that was, in the peak block
    uint32_t cyc_[7] = {0, 0, 0, 0, 0, 0, 0}; // controls-94: where this block is (KID_CYC)
    float load_peak_part_[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    volatile bool main_busy_ = false; // the main loop is reading or copying a lot of audio
    double load_sum_ = 0.0;
    uint32_t load_log_ms_ = 0;
    bool load_log_started_ = false;
    float dry_restore_dial_ = .5f;
    uint32_t dry_restore_count_ = 0;
    bool dry_stashed_ = false, dry_write_pending_ = false, dry_writing_ = false, dry_loading_ = false;
    bool dry_read_ = false;   // controls-121: the loaded dry take is being read
    // controls-121: the live reading of a take (StreamStep).
    float* st_p_ = nullptr;   // each block's highs, opened early (kHissMaxBlocks)
    float* st_q_ = nullptr;   // each block's gate, settled up to st_nq_
    float* st_raw_ = nullptr; // each window's note (kTuneMaxWin)
    float* st_shp_ = nullptr; // the windows shaped so far (kTuneMaxWin)
    int16_t* st_ring_ = nullptr; // the last kKidStreamRing frames cleaned
    size_t st_fw_ = 0;          // windows settled in st_shp_
    bool st_mk_on_ = false, st_mk_lv_ = false;
    const uint32_t* st_mk_at_ = nullptr;
    int64_t st_mk_cur_ = 0, st_mk_lm_ = -1;
    uint32_t st_mk_n_ = 0;
    const float* mk_notes_ = nullptr; // MarkStep on the live reading
    const int16_t* mk_ring_ = nullptr;
    int64_t mk_lim_ = 0, mk_lo_ = 0;
    bool st_on_ = false, st_ok_ = false, st_mic_ = false;
    size_t st_f0_ = 0, st_f1_ = 0, st_hf_ = 0, st_pk_ = 0, st_nq_ = 0, st_nw_ = 0, st_len_ = 0;
    uint32_t st_hash_ = 0, st_gen_ = 0;
    HissState st_h0_, st_h1_;
    KidSlotMeta dry_rmeta_;   // its pitch, for the reading
    alignas(32) FIL dry_file_;
    KidDryChunk dry_chunk_;
    size_t dry_load_total_ = 0, dry_load_done_ = 0;
    int dry_load_slot_ = -1;
    uint32_t dry_load_gen_ = 0;

    void WriteWavHeader(FIL* f, size_t frames)
    {
        uint8_t hdr[44];
        const uint32_t data_bytes = (uint32_t)(frames * 4);
        memcpy(hdr, "RIFF", 4);
        WriteU32(hdr + 4, 36 + data_bytes);
        memcpy(hdr + 8, "WAVE", 4);
        memcpy(hdr + 12, "fmt ", 4);
        WriteU32(hdr + 16, 16);
        WriteU16(hdr + 20, 1); // PCM
        WriteU16(hdr + 22, 2); // stereo
        WriteU32(hdr + 24, 48000);
        WriteU32(hdr + 28, 48000 * 4); // byte rate
        WriteU16(hdr + 32, 4);         // block align
        WriteU16(hdr + 34, 16);        // bits per sample
        memcpy(hdr + 36, "data", 4);
        WriteU32(hdr + 40, data_bytes);
        UINT bw = 0;
        f_write(f, hdr, 44, &bw);
    }

    // ---- slot metadata file (kid_meta.dat) — packed, on-disk layout -----------
    // Version 1: source, sound boundaries, trims, waveform peaks (no pitch).
    // Version 2: the same fields, plus has_pitch / pitch_freq / pitch_cents
    // appended per slot (YIN). Version 3: plus volume per slot (knob 6
    // sample mode). Version 4: plus attack / decay per slot (knobs 2/3
    // envelope page). A v1/v2/v3 file loads fine — its slots get
    // has_pitch=false (v1), volume=1 (v1/v2), attack=0 and decay=75 ms
    // (v1/v2/v3). SaveSlotMeta always writes version 4.
    struct __attribute__((packed)) KidSlotMetaFileV1
    {
        uint8_t source;
        uint8_t has_sound;
        float sound_start;
        float sound_end;
        float start_trim;
        float end_trim;
        float wave_peaks[kKidWaveSlices];
    };
    struct __attribute__((packed)) KidSlotMetaFileV2
    {
        uint8_t source;
        uint8_t has_sound;
        float sound_start;
        float sound_end;
        float start_trim;
        float end_trim;
        float wave_peaks[kKidWaveSlices];
        uint8_t has_pitch;
        uint8_t reserved_pitch; // padding: keeps pitch_freq 4-byte aligned
        float pitch_freq;
        float pitch_cents;
    };
    struct __attribute__((packed)) KidSlotMetaFileV3
    {
        uint8_t source;
        uint8_t has_sound;
        float sound_start;
        float sound_end;
        float start_trim;
        float end_trim;
        float wave_peaks[kKidWaveSlices];
        uint8_t has_pitch;
        uint8_t reserved_pitch; // padding: keeps pitch_freq 4-byte aligned
        float pitch_freq;
        float pitch_cents;
        float volume; // per-slot playback volume (0..1)
    };
    struct __attribute__((packed)) KidSlotMetaFileV4
    {
        uint8_t source;
        uint8_t has_sound;
        float sound_start;
        float sound_end;
        float start_trim;
        float end_trim;
        float wave_peaks[kKidWaveSlices];
        uint8_t has_pitch;
        uint8_t reserved_pitch;
        float pitch_freq;
        float pitch_cents;
        float volume;
        float attack;
        float decay;
    };
    struct __attribute__((packed)) KidSlotMetaFile
    {
        uint8_t source;
        uint8_t has_sound;
        float sound_start;
        float sound_end;
        float start_trim;
        float end_trim;
        float wave_peaks[kKidWaveSlices];
        uint8_t has_pitch;
        uint8_t reserved_pitch; // padding: keeps pitch_freq 4-byte aligned
        float pitch_freq;
        float pitch_cents;
        float volume; // per-slot playback volume (0..1)
        float attack; // per-slot envelope: fade-in at the start, seconds
        float decay;  // per-slot envelope: fade-out at the end, seconds
        // v5: the slot's own speed and FX (KidSoundSettings)
        float speed_knob;
        uint8_t fx_page;
        uint8_t fx_bypass;
        uint8_t reserved_fx[2];
        float fx_amount[4];
    };
    struct __attribute__((packed)) KidMetaFile
    {
        char magic[4];
        uint8_t version;
        uint8_t reserved[3];
        KidSlotMetaFile slots[kKidNumSlots];
    };

    // ---- members ------------------------------------------------------------------
    float sr_ = 48000.f;

    KidBuffer slots_[kKidNumSlots];
    KidBuffer temp_;
    // controls-79: the note-by-note job
    KidBuffer* tune_buf_ = nullptr;
    KidSlotMeta* tune_meta_ = nullptr;
    uint32_t tune_job_gen_ = 0, tune_done_ = 0, chord_count_ = 0;
    uint32_t strum_count_ = 0; // controls-83
    float tune_job_f0_ = 0.f;
    size_t tune_w_ = 0, tune_nw_ = 0, tune_scan_ = 0;
    // controls-80: the pitch mark job, after a sung take's notes
    bool tune_mk_on_ = false, tune_mk_lv_ = false, tune_mk_sung_ = false;
    uint8_t tune_mk_ph_ = 0; // 0 marks, 1 lip smacks
    uint32_t tune_mk_i_ = 0, tune_mk_top_ = 0;
    int64_t tune_mk_cur_ = 0, tune_mk_lm_ = -1;
    uint32_t tune_mk_n_ = 0, sung_done_ = 0, mono_done_ = 0;
    bool melody_pend_ = false;      // controls-81: a pitchless take waits for its note read
    uint32_t melody_pend_gen_ = 0, melody_count_ = 0;
    float hann_[258] = {}; // controls-80: half a raised cosine, 0 to 1
    float tune_m_[kKidSlotFrames / kTuneWinFrames + 1] = {};
    int8_t tune_step_[kKidSlotFrames / kTuneWinFrames + 1] = {};
    int8_t tune_note_[kKidSlotFrames / kTuneWinFrames + 1] = {}; // controls-80
    KidBuffer preroll_; // CHOMPI pre-roll; swaps with temp_ (BeginPreroll)
    KidRecordSource preroll_source_ = KidRecordSource::MIC;
    volatile bool prerolling_ = false;
    KidBuffer synth_buf_; // controls-78: the tape synth (SDRAM)
    volatile bool hf_armed_ = false;
    bool hf_take_ = false; // controls-68
    volatile float rec_level_ = 0.f; // recording level, peak held ~150 ms
    uint32_t hf_quiet_frames_ = 0;
    static constexpr float  kHfThreshold = .08f;  // "loud": peak after mic gain
    static constexpr size_t kHfPreFrames = 1920;  // 40 ms kept before the sound
    static constexpr size_t kHfSlideFrames = 24000; // slide the pre-roll every 0.5 s
    static constexpr uint32_t kHfIgnoreFrames = 14400; // 0.3 s: the tap's own click
    static constexpr uint32_t kHfTimeoutFrames = 480000; // 10 s of quiet
    KidBuffer loop_;
    KidBuffer loop_store_view_; // the level being saved to a key
    int16_t* lvl_mem_[kKidLoopLevels] = {}; // level buffers, oldest first
    int lvl_count_ = 0; // levels kept: first loop + layers (0 = no loop)
    int lvl_on_ = 0;    // levels heard (0 = every layer off: silence)
    uint16_t lay_mask_ = 0;     // which kept layers are on
    int16_t* lay_overdub_ = nullptr; // the layer being (or last) recorded
    int16_t* loop_mix_mem_ = nullptr; // mixdown for a keep
    // The loop fade is the levels' age (controls-48, Steve Dec 13: "link
    // these?", then "Even loudness steps"): the newest level plays full,
    // each older one a step quieter. controls-76 (Steve Dec 16: "decay
    // should be scaled back and be more subtle"): -1 dB a step (was -3), so
    // with ten levels the oldest is -9 dB. The one place the curve lives:
    static float LoopAgeGain(int age) { return exp2f(-.16610f * (float)age); }
    // A layer recorded over more than one pass scales its own earlier
    // passes by this each pass, as it always did (the old fade's default).
    static constexpr float kLoopPassFade = .9f;
    // A layer's own volume rides on its age step, up to enough to bring
    // the oldest back to full (the result is capped at full).
    static constexpr float kLayerVolMax = 32.f;
    static constexpr float kLayerMixMax = 3.98107f; // controls-99: +12 dB as heard
    // Kept on the card as a byte: 1 + vol x100 up to 2 (as before
    // controls-48), then 202..255 in equal steps of loudness from 2 to 32.
    static uint8_t LayerVolCode(float v)
    {
        if(v <= 2.f) return (uint8_t)(1.5f + 100.f * v);
        return (uint8_t)std::min(255.f, 201.f + roundf(log2f(v * .5f) * 13.5f));
    }
    static float LayerVolFromCode(uint8_t c)
    {
        if(c == 0) return 1.f; // older files
        if(c <= 201) return (float)(c - 1) * .01f;
        return 2.f * exp2f((float)(c - 201) / 13.5f);
    }
    // What the ISR plays, swapped in from plan_ at the top of a block.
    // (One more than the levels: a level the FIFO dropped plays on at 0
    // until it has faded out, controls-48.)
    struct LayerPlan
    {
        int16_t* mem[kKidLoopBuffers] = {};
        float target[kKidLoopBuffers] = {};
        int count = 0;
        int16_t* overdub = nullptr;
        float fold = 1.f; // controls-99: loop volume folded into the layers
        const int16_t* fresh = nullptr; // controls-115: a reshaped level, in from 0
    };
    LayerPlan plan_;
    bool plan_ready_flag_ = false; // the ISR's flag (atomic exchange on post)
    float fold_new_ = 1.f; // controls-99: a fold for the next plan
    int16_t* isr_mem_[kKidLoopBuffers] = {};
    float isr_gain_[kKidLoopBuffers] = {};
    float isr_target_[kKidLoopBuffers] = {};
    int isr_count_ = 0;
    int16_t* volatile isr_overdub_mem_ = nullptr;
    // controls-53 (Steve Dec 14: "Go with auto + edit"): a layer is armed
    // by the yellow tap and starts on the first key, from the bar line
    // before it; it closes once a whole bar passes with no key, rounded
    // up to 1, 2, 4 (or 8) bars. ISR state, set up by StartOverdub.
    volatile double od_travel_ = 0.0; // frames covered since the first key
    volatile bool od_done_ = false;   // the layer has closed (ISR -> main)
    volatile bool od_armed_ = false;  // waiting for its first key
    volatile bool od_stop_req_ = false; // main -> ISR: close it now
    double od_off_ = 0.0;   // where the first key fell in its bar (frames)
    double od_t0_ = 0.0;    // the loop clock at the bar line it began on
    volatile double od_key_ = 0.0; // frames from that bar line to the last key
    double od_snd_ = 0.0;   // controls-100: ...to the last sound heard
    bool   od_held_ = false; // controls-100: a key held down this block
    double od_stop_at_ = -1.0; // a stop asked for: closes here, faded
    int    od_stop_bars_ = 0;
    size_t od_bf_ = 0;      // a bar of this loop, frames
    size_t od_lmax_ = 0;    // the longest a layer can be, frames
    int    od_maxbars_ = 1; // ...in bars
    // Each buffer's own length (frames from the loop's start), a power of
    // two bars: a shorter layer repeats under the longest, which is the
    // loop's length. 0 = the loop's whole length. The ISR reads it.
    volatile uint32_t blen_[kKidLoopLevels + 1] = {};
    uint32_t bhead_[kKidLoopLevels + 1] = {}; // where it began, inside its length
    // A layer just closed is still spread over the recording's whole
    // length: the ISR sums that many copies until the main loop folds it.
    volatile uint8_t bfold_[kKidLoopLevels + 1] = {};
    volatile uint8_t bmute_[kKidLoopLevels + 1] = {}; // dip it out for a length change
    uint32_t bexp_[kKidLoopLevels + 1] = {};  // filled out to this many frames (main loop)
    uint32_t bexpl_[kKidLoopLevels + 1] = {}; // ...from this length
    int    len_edit_b_ = -1; // a trim waiting for its layer to dip out
    uint32_t len_edit_to_ = 0;
    uint32_t tr_take_ = 0, tr_lo_ = 0, tr_hi_ = 0; // controls-78: the trim to apply
    // controls-78: a trimmed layer's whole take (0 = not trimmed) and the
    // part that plays, in frames of it.
    uint32_t ttake_[kKidLoopLevels + 1] = {};
    uint32_t tlo_[kKidLoopLevels + 1] = {};
    uint32_t thi_[kKidLoopLevels + 1] = {};
    // controls-81: knob 3's repeat (frames, 0 = dry) and where its chunk
    // starts in the window; tr_rep_/tr_off_ wait with the trim to apply.
    uint32_t brep_[kKidLoopLevels + 1] = {};
    uint32_t boff_[kKidLoopLevels + 1] = {};
    uint32_t tr_rep_ = 0, tr_off_ = 0;
    // controls-79: each buffer's pitch shift (semitones), as asked for and
    // as playing, and the grain table it plays from.
    int16_t* pdel_mem_ = nullptr;
    int8_t   pwant_[kKidLoopLevels + 1] = {};
    int8_t   pshift_[kKidLoopLevels + 1] = {};
    uint32_t ptake_[kKidLoopLevels + 1] = {};
    uint16_t pgrains_[kKidLoopLevels + 1] = {};
    float    phop_[kKidLoopLevels + 1] = {};
    float    prate_[kKidLoopLevels + 1] = {};
    uint32_t pwant_ms_ = 0;
    int      prend_b_ = -1, prend_k_ = 0, prend_K_ = 0;
    int8_t   prend_s_ = 0;
    bool     prend_done_ = false;
    size_t   prend_take_ = 0;
    float    prend_H_ = 0.f, prend_r_ = 1.f;
    int16_t  shift_a_[256];
    int16_t  shift_c_[kShiftScratch];
    volatile uint32_t want_w_ = 0; // main -> ISR: the loop's new length
    // controls-48: the oldest level, dropped, fading out (main loop only).
    int16_t* drop_mem_ = nullptr;
    int16_t* shp_fade_mem_ = nullptr;      // controls-115: a reshaped level's old buffer, fading
    const int16_t* shp_fresh_ = nullptr;   // and the new one, fading in
    uint32_t shp_fade_block_ = 0;
#ifndef __arm__
    bool test_no_fade_ = false;
#endif
    uint32_t drop_block_ = 0;
    // A buffer's effects back to none (a new layer starts dry).
    KID_SMALL void ResetBufFx(int b)
    {
        LayerFx& x = lfx_[b];
        for(int p = 0; p < kFxPages; p++) x.amt[p] = x.cur[p] = FxNeutral(p);
        x.page = 0;
        fx_gen_++;
        // controls-45: and plays with the loop, unbent.
        bend_rate_[b] = bend_want_[b] = 1.f;
        bend_off_[b] = 0.0;
        bend_snap_[b] = 0;
        bend_dip_[b] = 1.f;
        buf_peak_[b] = 0.f;
        // controls-53: and has no length of its own yet.
        blen_[b] = 0;
        ttake_[b] = tlo_[b] = thi_[b] = 0; // controls-78
        brep_[b] = boff_[b] = 0; // controls-81
        ClearBufShift(b); // controls-79
        bhead_[b] = 0;
        bfold_[b] = 0;
        bmute_[b] = 0;
        bexp_[b] = bexpl_[b] = 0;
    }
    KID_SMALL bool BufFxOn(int b) const
    {
        for(int p = 0; p < kFxPages; p++)
            if(fabsf(lfx_[b].amt[p] - FxNeutral(p)) > .001f) return true;
        return false;
    }
    KID_SMALL void ResetLoopLevels()
    {
        ShpClear();
        loop_pad_ = -1; // a new loop (or none): on no key yet
        loop_lslot_ = -1; // controls-89: nor in a loop slot
        for(int i = 0; i <= kKidLoopLevels; i++)
        {
            buf_vol_[i] = 1.f;
            ResetBufFx(i);
        }
        loop_beat_found_ = false;
        loop_cycles_ = 0;
        od_armed_ = false;
        od_stop_req_ = false;
        len_edit_b_ = -1;
        want_w_ = 0;
        lvl_count_ = 0;
        lvl_on_ = 0;
        lay_mask_ = 0;
        lay_overdub_ = nullptr;
        loop_.mem = lvl_mem_[0];
        PostLayerPlan();
    }
    KidStreamChannel streams_[kKidMaxStreams];
    KidSlotMeta slot_meta_[kKidNumSlots];
    KidSlotMeta temp_meta_;
    bool temp_vol_set_ = false; // knob 6 set the waiting sound's volume
    // Smart sustain: worked out in the main loop, read by the ISR. Two
    // copies per sound; the main loop fills the idle one, then flips.
    static constexpr size_t kKidSusMaxBlocks = kKidSlotFrames / kKidSusBlock + 1;
    KidSustain sus_cache_[kKidNumSlots + 1][2];
    volatile uint8_t sus_active_[kKidNumSlots + 1] = {};
    float sus_lvl_[kKidSusMaxBlocks];
    float sus_env_[kKidSusMaxBlocks];
    float sus_tmp_[kKidSusMaxBlocks];
    int sus_next_ = 0;

    KidVoice voices_[kKidMaxPoly];
    uint32_t voice_seq_ = 0; // KidVoice::seq counter
    KidSpscQueue<KidKeyRequest, 64> request_fifo; // main loop -> audio ISR

    daisysp::Reverb* reverb_ = nullptr;
    chompi::InterpolatedDelayLine del_;
    DjFilter filter_;
    chompi::Warble warble_;
    daisysp::DcBlock dcblock_mic_;
    KidHighPass mic_hp_; // controls-63: 80 Hz, mic only
    daisysp::DcBlock dcblock_line_l_;
    daisysp::DcBlock dcblock_line_r_;
    KidLookLim out_lim_{24000, .99999f}; // controls-68: the output's limiter (0.5 s hold, ~2 s back)
    KidLookLim rec_lim_{1200, .99993f};  // controls-54: the loop record tap's level (25 ms, 0.3 s)
    static constexpr float kRecTop = 1.2f;          // 0.96 of full scale once kept at 0.8

    // Knob / param state (main loop writes, ISR reads)
    float speed_ = 1.f; bool reverse_ = false;
    // Signed speeds the voices / loop actually use: glide toward the
    // knob (see Prepare). last_block_ = the audio block size, for the
    // glide time.
    float speed_glide_ = 1.f, loop_speed_glide_ = 1.f;
    volatile bool speed_snap_ = false; // controls-43: the next knob change jumps
    volatile bool speed_jump_ = false; // controls-94: the knob is on another sound: no glide
    size_t last_block_ = 24;
    float GlideCoef() const
    {
        return 1.f - expf(-(float)last_block_ / (.04f * sr_));
    }
    float tempo_bpm_ = kKidTempoDefBpm;
    float loop_tempo_bpm_ = kKidTempoDefBpm;
    int last_saved_slot_ = -1;      // controls-44: the key saved last, -1 none
    int loop_bars_ = 4;             // controls-98: the longest the first take can be, in bars
    volatile size_t rec_last_ = 0;  // controls-98: frame of the take's last key or sound
    volatile size_t key_last_ = 0;  // controls-99: frame of its last key down (or held)
    bool loop_bars_fixed_ = false;  // host tests: the first take fixed at loop_bars_
    uint32_t auto_close_count_ = 0; // first takes the bar count closed
    static constexpr float kAutoCloseLeadSec = .05f;
    int   fx_page_ = 0;
    float fx_amount_[kFxPages] = {0.f, 0.f, 0.f, 0.f, .5f};
    bool  fx_active_ = false; // an effect was audible (tails to clear)
    bool  fx_bypassed_ = false;
    float delay_time_ = kKidDelayDefSec; // echo delay time, seconds (main loop)
    float warble_depth_ = 1.f; // warble depth, 0..1 (main loop)
    float filter_res_ = 0.35f; // filter resonance, 0..0.9 (main loop)
    float loop_speed_ = 1.f; bool loop_reverse_ = false;
    // Tape wind-down / wind-up on loop pause/resume (ISR ramps, main loop
    // arms): the effective loop speed multiplier ramps 1 -> 0 on pause
    // (~0.5 s, pitch drops like tape slowing) and 0 -> 1 on resume.
    // loop_speed_target_ is 1 normally, 0 while winding down;
    // loop_pause_pending_ flips the state to PAUSED once the ramp
    // reaches 0 (done in the audio path, where the ramp runs).
    float loop_speed_eff_ = 1.f;
    float loop_speed_target_ = 1.f;
    bool  loop_pause_pending_ = false;
    bool  loop_quick_stop_ = false; // controls-40: a CHOMPI hold's fast stop
    // Loop scrub while paused (like TAPE): knob-5 turns accumulate in
    // loop_scrub_turns_; the audio path converts them to a target scrub
    // speed each block and slews loop_scrub_ toward it, so the playhead
    // follows the knob and the audio under it is heard. Resuming plays
    // from the scrubbed position.
    float loop_scrub_ = 0.f;
    float loop_scrub_turns_ = 0.f;
    float master_vol_ = kKidMasterBootGain, master_vol_target_ = kKidMasterBootGain;
    uint32_t dith_ = 22222u; // keep-awake floor's noise
    float sus_dph_ = 6.2831853f * kKidSusSwingHz / 48000.f; // controls-78
    float sus_dark_k_ = powf(kKidSusDarkFloor, 1.f / (kKidSusDarkSec * 48000.f)); // per frame
    float loop_vol_ = .8f, loop_vol_target_ = .8f;
    int   selected_slot_ = 0;
    volatile bool cut_voices_ = false; // main loop -> ISR: cut every note now
    volatile bool cut_ringing_ = false; // controls-51: main loop -> ISR: cut the tails of keys let go
    bool close_fold_ = false;          // controls-51: the first take ran past its end to fold the tail over the seam
    float play_vol_ = 1.f, play_vol_target_ = 1.f; // controls-51: what's played on the keys, not the loop
    bool  picked_ = false; // a sound was picked (CHOMPI + key) or stored
    KidSoundSettings cur_settings_;
    bool  per_key_mode_ = false;
    volatile int temp_pad_ = -1;
    bool  temp_waiting_ = false;
    int   temp_origin_ = -1; // key copied onto CHOMPI to edit (controls-24)
    // controls-87: per-key focus.
    static constexpr uint32_t kRetempTimeoutMs = 500; // controls-112: room for the soft fade
    KidPendEdit pend_[kKidNumSlots];
    volatile int tap_save_slot_ = -1; // controls-99: a tap save's settings, to the card
    volatile int focus_slot_ = -1;      // the pad the focus is moving to
    volatile bool dry_swap_wait_ = false;
    volatile uint32_t retemp_ack_ = 0;  // interrupt: RETEMPs done
    uint32_t retemp_sent_ = 0, retemp_ms_ = 0;
    uint32_t focus_count_ = 0;
    KidSoundSettings focus_settings_;
    float focus_dial_ = .5f;
    int16_t* temp_own_ = nullptr;      // controls-90: CHOMPI's own memory while it reads a key's
    int temp_alias_ = -1;              // controls-90: the key whose audio CHOMPI reads (no copy yet)
    uint32_t temp_copies_ = 0;         // controls-90: copies onto CHOMPI (host tests)
    int temp_copy_slot_ = -1;           // CHOMPI holds this key's own audio while
    uint32_t temp_copy_gen_ = 0, temp_copy_sgen_ = 0; // both gens are as copied
    bool  temp_edited_ = false; // controls-46: changed since brought or saved
    // controls-41: a key's old file, moved aside by a clear or overwrite.
    static constexpr const char* kOldFile = "kid_old.wav";

    // FX slew state (ISR only)
    float fx_cur_[kFxPages] = {0.f, 0.f, 0.f, 0.f, .5f}; // as played (glides)
    bool  fx_echo_on_ = false, fx_rev_on_ = false;

    // Recording (ISR writes temp_/loop_ lengths; main loop reads flags)
    bool recording_ = false;
    KidRecordSource record_source_ = KidRecordSource::MIC;
    float rec_env_ = 1.f, rec_env_target_ = 1.f;
    bool auto_trim_pending_ = false;
    // Pitch backfill for loaded slots (PollPitchBackfill).
    bool pitch_backfill_started_ = false, pitch_backfill_found_ = false;
    uint32_t pitch_backfill_mask_ = 0;

    // Looper (ISR reads/writes loop_ + loop_pos_; main loop sets state)
    KidLoopState loop_state_ = KidLoopState::EMPTY;
    double loop_pos_ = 0.0; // double: see KidVoice::pos
    size_t loop_start_frame_ = 0, loop_end_frame_ = 0;
    size_t loop_auto_end_ = 0; // auto trim's end (0 = the whole loop)
    int loop_start_beat_ = 0, loop_end_beat_ = 0;
    size_t click_frame_ = 0; // loop click: frames since beat 1
    static constexpr size_t kClickFrames = 480; // 10 ms tick
    uint32_t record_start_ms_ = 0; // first-note anchor for the metronome + snap grid
    bool close_pending_ = false;
    size_t close_target_frames_ = 0;
    // Auto loop (controls-23).
    static constexpr int kOnsetMax = 96;
    size_t onset_frames_[kOnsetMax] = {0};
    volatile int onset_count_ = 0;
    // Auto beat (controls-31).
    bool close_beat_found_ = false;          // the close found a real beat
    bool loop_beat_found_ = false;           // this loop's beat came from the keys
    volatile uint32_t isr_blocks_ = 0;       // audio blocks run (ISR counts)
    volatile uint32_t loop_close_block_ = 0; // the block the first take closed in
    uint32_t auto_beat_count_ = 0;           // takes straightened (for the flash)
    size_t beat_on_[kOnsetMax];              // the first take's presses, prepared
    int32_t beat_shift_[kOnsetMax];
    int beat_n_ = 0;                         // how many of beat_on_
    float beat_str_ = kAutoBeatStrength;     // controls-40: 0 = off
    int16_t* beat_orig_ = nullptr;           // the first take as played, while kept
    size_t lay_on_[kOnsetMax];               // controls-59: the new layer's presses
    uint8_t lay_pitched_[kOnsetMax];         // controls-60: 1 = its sound has a note
    uint8_t onset_pitched_[kOnsetMax];       // controls-60: the same, first take
    uint8_t onset_key_[kOnsetMax] = {};      // controls-115: its key
    uint8_t beat_keep_[kOnsetMax];           // controls-60: prepared presses left as played
    volatile int lay_on_n_ = 0;
    int16_t* align_mem_ = nullptr;           // SDRAM scratch for the in-place align
    uint32_t layer_align_count_ = 0;
    bool beat_apply_ = false;                // a strength change waits
    uint32_t beat_block_ = 0;
    volatile size_t close_len_ = 0; // >0: the ISR cuts the take to this
    size_t close_bf_ = 0;           // the beat the close chose
    int played_n_ = 0;              // controls-71: presses seen by the close
    bool four_uneven_ = false;      // controls-113: his first four hits were uneven
    size_t played_bf_ = 0;          // controls-71: his steady beat, 0 if none
    // controls-114: the live first take (PollLiveTake), and its loop
    float pt_t_[kOnsetMax];    // the hits planned from (s)
    float pt_P_ = 0.f, pt_b1_ = 0.f, pt_dg_ = 0.f; // its beat, beat 1, wait after beat 1 again (frames)
    uint32_t pt_L_ = 0;             // the loop's length (frames)
    int pt_hits_ = 0, pt_n_ = 0, pt_close_ = -1; // hits planned from, seen; beat 1 again (-1 none)
    bool pt_tap_ = false, pt_want_ = false, pt_sched_ = false;
    bool pt_ring_ = false; // controls-115: his last note still sounds at whole beats
    bool pt_held_ = false; // controls-115: his last key held the loop back
    volatile bool pt_full_ = false; // ISR: the take is full
    volatile uint32_t pt_w_ = 0;    // ISR: the take's clock (frames)
    volatile uint8_t aud_st_ = 0;   // the loop on trial: 0 off, 1 coming in, 2 in, 3 going out
    volatile bool aud_commit_ = false;
    volatile uint32_t aud_at_ = 0, aud_p0_ = 0, aud_pos_ = 0, aud_L_ = 1;
    float aud_g_ = 0.f;
    int16_t* volatile aud_mem_ = nullptr;
    volatile uint32_t rend_x_ = 0;  // drawn up to here
    uint32_t hon_[kOnsetMax];  // the hits it plays from (take frames)
    int hon_n_ = 0;
    // controls-122: each hit's sound (its key, | 0x80 on CHOMPI's sound,
    // chromatic), and its part in knob 3's groove (0 low, 1 backbeat, 2
    // busy, 3 none)
    uint8_t onset_snd_[kOnsetMax], lay_snd_[kOnsetMax], shp_snd_[kOnsetMax];
    uint8_t psnd_[kOnsetMax], pat_role_[kOnsetMax];
    int8_t pat_grv_ = -1; // the groove its fills follow (-1: as before)
    uint32_t st_at_[kPatMaxSteps + kOnsetMax]; // where each plays (loop frames), sorted
    uint8_t st_hit_[kPatMaxSteps + kOnsetMax]; // which hit
    int st_m_ = 0;
    // controls-119 (Steve Dec 31: "knob 3 is too sensitive, and knob2 isn't
    // sensitive enough"): knob 2 each side of the middle, the syncopation,
    // the swing: 10 slow clicks each (were 20); knob 3 two clicks a note
    // (was one). One number each.
    static constexpr float kSideSpan = .25f, kSwingSpan = .25f, kSyncSpan = .25f;
public:
    static constexpr int kDensClicks = 2;
private:
    float pat_k2_ = 0.f;         // knob 2's place: -1 as played, 0 tidied (the middle), 1 even (controls-116)
    bool pat_wl_ = true, pat_wr_ = true; // knob 2's left / right of the middle move something
    float pat_swing_ = 0.f;      // knob 2 past even: how much swing (controls-116)
    int16_t pat_swingable_ = 0;  // notes the swing can move, at even (0: knob 2 skips it)
    int16_t pat_syncable_ = 0;   // beat 3s that can come in early (0: knob 2 skips it)
    float pat_sync_ = 0.f;       // knob 2 past even: how much syncopation (controls-116)
    float pat_help_ = .5f;       // knob 2: how much help, 0 as played .. 1 even (controls-115)
    bool pat_at_start_ = true;   // knob 2 untouched: at tidied, wherever that falls
    int8_t pat_dens_ = 0;        // knob 3 (-15..15)
    int8_t pat_d3_sub_ = 0;      // knob 3: clicks toward its next note (controls-119)
    uint8_t pat_nq_[kPatMaxSteps / 16 + 1] = {}; // knob 3: each bar's empty beats (controls-119)
    uint8_t pat_gn_[kPatMaxSteps / 16 + 1];      // controls-123: each bar's fills the groove has
    int8_t pat_dlo_ = 0, pat_dhi_ = 0;   // knob 3's ends
    int8_t pat_empty_ = 0, pat_ring_ = 0, pat_s1_ = 0; // controls-117: bars with no hit, of them under a ringing note
    const int16_t* pat_rsrc_ = nullptr;   // controls-117: the take as played, to hear a note still ringing
    uint32_t pat_rn_ = 0;
    bool pat_rwrap_ = false;
    // controls-115: what knobs 2 and 3 shape: 0 nothing, 1 the first loop
    // (beat_orig_), 2 the newest layer (its take as played, its hits).
    uint8_t shp_ = 0;
    // controls-120 (Steve Dec 31: "now i'm wanting to edit beat on old
    // layer", "Add it, build 120"): each level's take as played, kept in a
    // free level buffer (by the level's buffer), and the level the knobs
    // are on now (its buffer; its turns are the pat_ values, the others'
    // wait in ShpSlots).
    int16_t* sorig_[kKidLoopBuffers] = {};
    int16_t* shp_mem_ = nullptr;
    uint32_t shp_on_[kOnsetMax];
    int shp_n_ = 0;
    float shp_P_ = 0.f;
    uint32_t pat_L_ = 0, pat_avail_ = 0, pat_block_ = 0;
    float pat_len_lvl_ = 0.f;
    bool pat_dirty_ = false, pat_lvl_want_ = false;
    volatile bool pat_apply_ = false;
    int16_t* pat_dst_ = nullptr;
    size_t loop_bf_ = 0;            // the loop's beat, in frames
    size_t loop_blank_from_ = 0;    // fade the loop out from here once closed
    float loop_wave_peaks_[kKidWaveSlices] = {0.f};
    bool  loop_peaks_dirty_ = false; // overdubbed since the peaks were computed
    volatile bool loop_trim_pending_ = false; // new loop: auto-trim its tail
    volatile size_t fold_w_ = 0; // controls-94: the seam fold still to do (StepFold)
    size_t fold_from_ = 0, fold_at_ = 0;

    // Auto-trim scratch (main loop only; max temp blocks = 7 s / 5 ms = 1400)
    float trim_peaks_[1400] = {0.f};
    float trim_sorted_[1400] = {0.f};

    // YIN scratch (main loop only; RunPitchDetect). The window is one
    // 2048-sample mono window; the CMND buffer holds the difference
    // function (tau_max + 1 entries), converted in place to CMND.
    float yin_win_[kYinWindow] = {0.f};
    float yin_cmnd_[kYinCmndSize] = {0.f};
    // The live note (controls-43; see PollLiveNote).
    int16_t* live_ring_ = nullptr;   // kKidLiveRingFrames, mono
    volatile uint32_t live_w_ = 0;   // frames written (the ISR's)
    uint32_t live_next_ = 0;         // main loop: next check
    uint32_t live_ok_at_ = 0;        // live_w_ at the last clear pitch
    int live_key_ = -1;              // the key for the note, or -1
    int take_note_key_ = -1;
    uint32_t take_note_seq_ = 0;

    // Slot loading state machine (main loop only)
    int    load_slot_ = 0;
    bool   load_open_ = false;
    size_t load_frames_read_ = 0;
    uint32_t load_data_bytes_ = 0;
    alignas(32) FIL load_file_; // padded: see KidStreamChannel::file
    KID_FIL_PAD(load_file_pad_);
    // kid_meta.dat's file object and write buffer: members so they sit in
    // DMA-reachable RAM (see SaveSlotMeta). 32-byte aligned for the SD
    // driver's cache maintenance.
    alignas(32) FIL meta_file_;
    KID_FIL_PAD(meta_file_pad_);
    KidMetaFile meta_buf_ __attribute__((aligned(32)));
    uint8_t     meta_check_[128] __attribute__((aligned(32)));
    alignas(32) FIL log_file_;
    KID_FIL_PAD(log_file_pad_);
    char        log_buf_[256] __attribute__((aligned(32)));
    static constexpr int kLogQueue = 8;
    char        log_q_[kLogQueue][96];
    volatile int log_q_head_ = 0;
    volatile int log_q_tail_ = 0;
    bool        load_logged_ = false;
    const char* volatile save_reason_ = "?";
    uint32_t    meta_fail_until_ = 0;
    uint32_t    meta_fail_count_ = 0;
    uint32_t    meta_retry_at_ = 0;
    int         meta_retries_ = 0;
    // Bitmask of which kid_XX.wav files exist on the card (bit i = slot
    // i), built by one directory scan in BeginSlotLoad. PollSlotLoad
    // skips the f_open entirely for missing files — no SD I/O at all for
    // empty slots. When the card is full of samples the files still get
    // opened (that's real work, loading audio), but an empty card finishes
    // in one scan instead of 25 failed opens.
    uint32_t load_exists_ = 0;

    // Store state machine (main loop only)
    bool      store_active_ = false;
    // Deferred store start (RequestKeep / RequestClear): set by the page,
    // performed by PollBeginStore() in the main loop. -1 = none.
    int       store_request_slot_ = -1;
    // Deferred metadata save (see SaveSlotMeta): set from any context,
    // performed by PollSaveMeta() in the main loop only.
    bool      save_meta_pending_ = false;
    StoreKind store_kind_ = StoreKind::NONE;
    StoreRequest store_request_kind_ = StoreRequest::KEEP;
    // Each loop buffer's own volume (controls-35), by buffer, so it moves
    // with the buffer when layers are dropped or merged.
    int16_t*  lvl_pool_ = nullptr;
    float     buf_vol_[kKidLoopLevels + 1];
    __attribute__((noinline)) int BufIdx(const int16_t* p) const
    {
        return (int)((p - lvl_pool_) / ((ptrdiff_t)kKidLoopFrames * 2));
    }
    float& BufVol(const int16_t* p) const { return const_cast<float&>(buf_vol_[BufIdx(p)]); }
    // ---- controls-36: each layer's own effects, played live (Dec 5,
    // Steve: "Do that"). By buffer, like its volume. amt = the knob's
    // setting for each page, cur = what plays (it glides to amt, as the
    // effect on CHOMPI does), page = the page knob 4 last showed for it.
    LayerFx  lfx_[kKidLoopLevels + 1];
    DjFilter lfilt_[kKidLoopLevels + 1];
    Warble*  lwarb_ = nullptr; // controls-78: in SDRAM (SetWarbMem)
    // What the ISR plays this block, per playing layer (and the mixdown's
    // one layer): bit 0 lo-fi, 1 filter, 2 warble, 3 echo send.
    LayerFxRt isr_fx_[kKidLoopBuffers];
    int isr_bi_[kKidLoopBuffers] = {}; // each playing layer's buffer (PrepLayerFx)
    // controls-45: each buffer's bend. want is set by the main loop; the
    // ISR plays rate (moving the offset as want changes, so a turned bend
    // never jumps), and on a snap dips the layer out, takes want with no
    // offset (locked to the loop again), and dips back in.
    float bend_rate_[kKidLoopLevels + 1] = {};
    volatile float bend_want_[kKidLoopLevels + 1] = {};
    double bend_off_[kKidLoopLevels + 1] = {};
    volatile uint8_t bend_snap_[kKidLoopLevels + 1] = {};
    float bend_dip_[kKidLoopLevels + 1] = {};
    volatile float buf_peak_[kKidLoopLevels + 1] = {}; // live level (int16 scale)
    volatile float slot_peak_[kKidNumSlots] = {}; // controls-78: each key's sound, 0..1
    int32_t loop_cycles_ = 0;
    int      fx_layer_ = -1;   // the layer the knob edits (-1 = the newest)
    uint32_t fx_gen_ = 0;      // the layers' effects were replaced
    // The loop's one echo: each layer sends into it as much as its echo is
    // turned up (a ping-pong delay, as on CHOMPI, without the reverb).
    InterpolatedDelayLine ldel_, mix_del_;
    EchoTap chompi_tap_, loop_tap_; // controls-81: each echo's time
    bool     ldel_ok_ = false;
    float    lsend_l_[64], lsend_r_[64];
    float    lrsend_l_[64], lrsend_r_[64]; // controls-37: the reverb sends
    daisysp::Reverb* lrev_ = nullptr;      // the loop's reverb
    float    lrev_target_ = 0.f;
    int32_t  lrev_tail_ = 0;
    bool     lrev_on_ = false;
    volatile int32_t jump_to_ = -1; // controls-81: the loop frame a knob 2 audition jumps to
    float    jump_g_ = 1.f;
    uint32_t hit_jumps_ = 0;
    static constexpr float kJumpStep = 1.f / 240.f; // 5 ms
    float    lfx_gate_ = 1.f; // controls-57: loop echo/reverb, 0 while paused
    size_t   lsend_n_ = 0;
    float    lbus_lvl_ = 0.f, lbus_target_ = 0.f;
    int32_t  lbus_tail_ = 0;
    bool     lbus_on_ = false;
    // A keep renders the effects into the mixdown, a chunk per main-loop
    // pass, one layer at a time (a layer's effects are its own).
    bool     mix_job_ = false, mix_done_ = false;
    bool     mix_wind_ = false;
    bool     mix_rclear_ = false;
    uint32_t mix_block_ = 0;
    int      mix_lvl_ = -1;
    size_t   mix_pos_ = 0, mix_left_ = 0;
    float    mix_g_[kKidLoopLevels];
    float    mix_fb_ = 0.f;
    LayerFxRt mix_rt_;
    DjFilter mix_filt_;
    Warble   mix_warb_;
    float& LvlVol(int i) const { return BufVol(lvl_mem_[i]); }
    int       loop_pad_ = -1;        // controls-35: the key the loop is on, as kept
    int       loop_lslot_ = -1;      // controls-89: the loop slot it came from or went to
    uint32_t  lslot_exists_ = 0;     // controls-89: loop slots with a saved loop
    bool      store_lslot_req_ = false; // controls-89: the request is a loop slot's
    bool      lay_only_ = false;     // controls-89: the store is a loop slot's layers
    bool      reopen_lslot_ = false; // controls-89: the reopen is a loop slot's
    bool      store_result_lslot_ = false;
    uint8_t   lc_phase_ = 0;         // controls-89: the loop going onto CHOMPI
    size_t    lc_s0_ = 0, lc_n_ = 0, lc_out_ = 0;
    int16_t*  lc_src_ = nullptr;
    volatile uint32_t lc_landed_ = 0;
    bool      loop_changed_ = false; // a layer or an effect since it was kept
    bool      store_keep_loop_ = false; // controls-34: the keep is the loop's
    int       store_slot_ = 0;
    const KidBuffer* store_src_ = nullptr;
    size_t    store_src_offset_ = 0;
    size_t    store_frames_written_ = 0;
    size_t    store_total_frames_ = 0;
    char      store_final_name_[16] = {0};
    alignas(32) FIL store_file_; // padded: see KidStreamChannel::file
    KID_FIL_PAD(store_file_pad_);
    uint8_t   store_tries_ = 0;      // controls-110: card tries this save
    bool      store_was_dark_ = false; // controls-110: the key was empty
    // controls-26: a kept loop also writes its layers (kid_NN.lay) once
    // kid_NN.wav is done. The levels are written straight from the loop's
    // buffers, so the looper is locked (LoopLocked) until the file is done.
    bool      lay_store_ = false;   // this store also writes the layers
    bool      lay_phase_ = false;   // writing kid_NN.lay now
    int       lay_count_ = 0;       // levels to write
    int       lay_idx_ = 0;         // the level being written
    size_t    lay_frames_ = 0;      // frames of that level written
    int16_t*  lay_src_[kKidLoopLevels] = {};
    KidLayerFileHeader lay_hdr_ __attribute__((aligned(32)));
    // controls-123: the takes as played after the levels (see KidHitTail)
    union { KidHitTail t; KidHitRec r; } hit_io_ __attribute__((aligned(32)));
    int       hit_n_ = 0, hit_k_ = -1;   // takes to write, the one being written (-1 its header)
    int32_t   hit_f_ = -1;               // its frames written (-1 its record)
    int8_t    hit_lv_[kKidLoopLevels] = {};
    const int16_t* hit_src_[kKidLoopLevels] = {};
    uint32_t  hit_off_[kKidLoopLevels] = {}, hit_fr_[kKidLoopLevels] = {};
    bool      reopen_tail_ = false;      // reading the takes back
    int       rh_n_ = 0, rh_k_ = -1, rh_lv_ = 0;
    int32_t   rh_f_ = -1;
    uint32_t  rh_fr_ = 0, rh_off_ = 0;
    int16_t*  rh_dst_ = nullptr;
    volatile int reopen_takes_ = 0;      // takes brought back (the tests read it)
    uint32_t  store_t0_ = 0, store_wav_ms_ = 0; // card timing, for kid_log.txt
    // controls-26: CHOMPI, then a kept loop's key, reads it back into the
    // looper (main loop, a chunk at a time). The looper is locked till done.
    volatile int reopen_request_slot_ = -1;
    bool      reopen_active_ = false;
    int       reopen_slot_ = -1;
    bool      reopen_flat_ = false; // no kid_NN.lay: the mix as one level
    int       reopen_idx_ = 0;
    size_t    reopen_frames_ = 0;
    uint32_t  reopen_t0_ = 0, reopen_start_at_ = 0;
    volatile uint32_t reopen_count_ = 0; // reopens landed (the page follows)
    KidLayerFileHeader reopen_hdr_ __attribute__((aligned(32)));
    alignas(32) FIL reopen_file_;
    KID_FIL_PAD(reopen_file_pad_);
    // controls-38: long takes and the song (see PollLong).
    int16_t*  lt_ring_ = nullptr;     // 4 s stereo ring (SDRAM)
    int16_t*  lt_scratch_ = nullptr;  // file job chunk (SDRAM)
    volatile uint8_t  lt_mode_ = 0;   // 0 none, 1 a hands-free take, 2 the song
    volatile bool     lt_spill_ = false; // the take is past 7 s: into the ring
    volatile bool     lt_end_ = false;   // it has ended: finish the file
    volatile uint32_t lt_w_ = 0;      // frames into the ring (ISR)
    volatile uint32_t lt_r_ = 0;      // frames out of it (main loop)
    uint32_t  lt_max_ = 0;            // the most the ring takes
    size_t    lt_base_ = 0;           // a take's frames in RAM before the ring
    size_t    lt_out_ = 0;            // frames written to the file
    bool      lt_open_ = false;
    uint32_t  lt_sync_out_ = 0;   // controls-63: frames on the card at the last sync
    uint32_t  lt_sync_r_ = 0;     // ...and the ring's read point then
    uint8_t   lt_retries_ = 0;
    bool      lt_broken_ = false; // a write failed; LtRecover runs next
    uint8_t   lt_err_code_ = 0;   // controls-75: the card's last error (FatFS code)
    const char* lt_err_step_ = "write"; // and the step it came from
    char      lt_log_[128] = {0}; // controls-63: the failure's log line, until written
    uint8_t   lt_log_tries_ = 0;
    uint32_t  lt_log_at_ = 0;
    uint32_t  lt_retry_at_ = 0;
    bool      rec_long_ok_ = false;   // the next take may spill (hands-free)
    uint8_t   lt_pk_[kKidLongPeaks] = {};
    uint8_t   job_pk_[kKidLongPeaks + 16] = {};
    alignas(32) FIL lt_file_;
    KID_FIL_PAD(lt_file_pad_);
    bool      temp_long_ = false;     // CHOMPI's sound is long (with temp_long_gen_)
    uint32_t  temp_long_gen_ = 0;
    char      temp_file_[16] = {0};   // where it is on the card
    float     temp_long_peak_ = 0.f;  // its loudest level, 0..1
    volatile uint32_t song_landed_ = 0;
    // A long sound kept from a file (copied, or with its effect baked in).
    bool      store_from_file_ = false;
    bool      store_fx_ = false;
    uint8_t   store_fx_phase_ = 0;    // 0 waiting for the ISR, 1 audio, 2 tail
    uint32_t  store_fx_block_ = 0;
    size_t    store_tail_end_ = 0, store_quiet_ = 0, store_out_ = 0;
};

} // namespace chompi
