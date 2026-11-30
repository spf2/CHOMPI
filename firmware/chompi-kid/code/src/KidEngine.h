/** @file KidEngine.h
 *  @brief KID firmware audio engine — minimal sampler + looper + recorder.
 *
 *  25 RAM slots (one per key, shared across chromatic and per-key modes):
 *   - Mic-sourced slots are RAM-loaded (~7 s each), loaded from
 *     kid_01..kid_25.wav at boot, written back to SD only on an explicit
 *     store. Empty slot = sine wave.
 *   - Loop-sourced slots are STREAMED from SD (TAPE-style): the file is
 *     read in 8192-frame chunks by the main loop into per-voice ring
 *     buffers, so a stored loop is not capped by the ~7 s RAM slot size.
 *     Which slots are loop-sourced (and their trim/boundaries/waveform)
 *     is persisted in kid_meta.bin, read at boot.
 *   - A slot holding a saved loop LOOPS when its key is pressed (press
 *     again to stop); a slot holding a mic recording plays ONCE and stops.
 *     Behaviour follows the sound, not the key.
 *   - A temp record buffer (hold CHOMPI): mic, line-in (jack detect), or
 *     the master output when a loop is playing (automatic resample).
 *     Immediately playable. Auto-trimmed (statistical, non-destructive)
 *     the moment recording stops. YIN pitch detection runs at the same
 *     moment (main loop, never the ISR): a confident pitch is stored in
 *     the temp/slot meta, corrects playback to concert pitch
 *     (2^(-cents/1200)), and drives the pitch guide; no confident pitch
 *     (drums, chords, noise) leaves the sample uncorrected and the guide
 *     neutral. Loop-sourced slots never get a pitch (polyphonic).
 *   - A one-button looper with snapshot undo (copy loop -> backup before
 *     each overdub; undo restores the backup). The loop starts at the
 *     FIRST key press (not the yellow tap) and always closes on a whole
 *     beat (always-extend snapping). Tempo 60-140 BPM, default 100.
 *   - FX knob (knob 4) with 4 pages: echo (delay+reverb), lo-fi, filter,
 *     warble. All default to OFF; each remembers its own amount and they
 *     stack. Long press bypasses all FX (amounts preserved).
 *     FX is applied to the master mix (live keys + loop) — what he hears
 *     is what the loop records.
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
 *  Volume cap: master gain is capped at kKidMasterGainCap (0.7) in firmware.
 *  With the headphone output gain of 0.2, the loudest possible headphone
 *  signal is 0.14 of full scale (~-17 dBFS) — comfortable, not painful,
 *  even with the volume knob all the way up. A limiter sits on the final
 *  output as a second safety net.
 *
 *  Trim convention: start_trim_/end_trim_ are fractions (0..0.9) of the
 *  FULL recording length — start_frame = start_trim * len,
 *  end_frame = (1 - end_trim) * len. (v1 used half-length fractions;
 *  changed so auto-trim can preset any detected boundary.)
 */
#pragma once
#include "daisy.h"
#include "daisysp.h"
#include "fatfs.h"
#include "reverb.h"
#include "InterpolatedDelayLine.h"
#include "DJFilter.h"
#include "limiter.h"
#include "Warble.h"
#include "KidYin.h"

namespace chompi
{

// ---- fixed config ---------------------------------------------------------
static constexpr float  kKidSampleRate    = 48000.f;
static constexpr size_t kKidNumSlots      = 25;
static constexpr size_t kKidSlotSec       = 7;  // seconds per RAM slot / temp
static constexpr size_t kKidSlotFrames    = 48000 * kKidSlotSec;
static constexpr size_t kKidLoopSec       = 12; // seconds per loop / snapshot
static constexpr size_t kKidLoopFrames    = 48000 * kKidLoopSec;
static constexpr size_t kKidMaxPoly       = 7;
static constexpr size_t kKidDelayFrames   = 48000; // 1 s stereo delay line
static constexpr size_t kKidFileChunkFrames = 16384; // 32 KB per file-I/O chunk
// Streaming: per-voice chunk buffers, 8192 stereo frames (~170 ms) each.
static constexpr size_t kKidStreamChunkFrames = 8192;
static constexpr size_t kKidMaxStreams    = kKidMaxPoly;
static constexpr size_t kKidWaveSlices    = 15; // timing-display slices (white keys)

// Volume cap (see header comment). Knob 6 maps 0..1 -> gain 0..kKidMasterGainCap.
static constexpr float kKidMasterGainCap = 0.7f;
static constexpr float kKidHpGain        = 0.2f; // headphone out gain
static constexpr float kKidLineGain      = 0.3f; // master/line out gain
static constexpr float kKidMicGain       = 3.0f; // mic preamp gain for recording
static constexpr float kKidMicMonitor    = 0.25f; // mic level in headphones while recording
static constexpr float kKidLineGainRec   = 1.0f; // line-in record gain
static constexpr float kKidLineMonitor   = 0.25f; // line-in level in headphones while recording

// Tempo (knob 1 while recording a loop).
static constexpr float kKidTempoMinBpm = 60.f;
static constexpr float kKidTempoMaxBpm = 140.f;
static constexpr float kKidTempoDefBpm = 100.f;

// ---- a bounded stereo int16 buffer in SDRAM --------------------------------
struct KidBuffer
{
    int16_t* mem = nullptr; // stereo interleaved, capacity_frames * 2 int16
    size_t   capacity_frames = 0;
    volatile size_t length_frames = 0; // valid frames; main loop writes, ISR reads

    void Init(int16_t* m, size_t cap)
    {
        mem = m;
        capacity_frames = cap;
        length_frames = 0;
    }
    inline bool   Empty() const { return length_frames == 0; }
    inline void   Clear() { length_frames = 0; }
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
// (-50..+50). No confident pitch -> has_pitch false, correction 1.0.
// wave_peaks: per-slice peak amplitude (0..1, normalised to the loudest
// slice) for the timing display; cached so a streamed slot needs no file
// read to draw its waveform. file_frames: frames in the slot's WAV file
// (loop-sourced slots only; 0 for RAM slots).
struct KidSlotMeta
{
    KidSlotSource source = KidSlotSource::EMPTY;
    bool  has_sound = false;
    float sound_start = 0.f;
    float sound_end = 1.f;
    float start_trim = 0.f;
    float end_trim = 0.f;
    bool  has_pitch = false;
    float pitch_freq = 0.f;
    float pitch_cents = 0.f;
    float wave_peaks[kKidWaveSlices] = {0.f};
    size_t file_frames = 0;
};

// ---- stream channel (loop-sourced slot playback) ---------------------------
// One per voice (at most kKidMaxPoly). The main loop (PollStreams) fills
// the two chunk buffers from the slot's WAV file; the ISR only reads them.
// A channel is FREE -> ACTIVE (claimed by the main loop when a note starts)
// -> CLOSING (marked by the ISR when its voice ends) -> FREE (the main
// loop closes the file). File I/O never happens in the ISR.
struct KidStreamChannel
{
    enum class State : uint8_t { FREE, ACTIVE, CLOSING };
    State  state = State::FREE;
    int    slot = -1;
    FIL    file;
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
    bool looping = false; // loop-sourced slot: loops; re-press stops it
    float pos = 0.f;        // read position, stereo frames (float for varispeed)
    float speed = 1.f;      // signed playback speed; negative = reverse
    float start_frame = 0.f, end_frame = 0.f;
    float sine_phase = 0.f, sine_freq = 440.f;
    float env = 0.f;        // amplitude envelope 0..1
    float env_target = 0.f; // 1 = sounding, 0 = releasing
};

struct KidKeyRequest
{
    enum class Type { START, STOP, STOP_ALL };
    Type type_ = Type::STOP_ALL;
    int  key_ = -1;
    int  midi_note_ = 60;
    int  stream_ch_ = -1; // stream channel claimed for this note (main loop)
    KidKeyRequest() {}
    KidKeyRequest(Type t, int k, int n, int s = -1)
        : type_(t), key_(k), midi_note_(n), stream_ch_(s) {}
};

enum class KidLoopState { EMPTY, ARMED, RECORDING, PLAYING, PAUSED, OVERDUBBING };
enum class KidRecordSource : uint8_t { MIC, LINE_IN, RESAMPLE };

class KidEngine
{
public:
    KidEngine() {}
    ~KidEngine() {}

    void Init(float samplerate,
              daisysp::Reverb* reverb,
              chompi::InterpolatedDelayLine::AudioSample* del_mem,
              int16_t* slot_mem, // kKidNumSlots * kKidSlotFrames * 2 int16
              int16_t* temp_mem,
              int16_t* loop_mem,
              int16_t* snap_mem,
              int16_t* stream_mem) // kKidMaxStreams * 2 * kKidStreamChunkFrames * 2
    {
        sr_ = samplerate;

        for(size_t s = 0; s < kKidNumSlots; s++)
            slots_[s].Init(&slot_mem[s * kKidSlotFrames * 2], kKidSlotFrames);
        temp_.Init(temp_mem, kKidSlotFrames);
        loop_.Init(loop_mem, kKidLoopFrames);
        snap_.Init(snap_mem, kKidLoopFrames);
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            streams_[c].buf[0] = &stream_mem[(c * 2 + 0) * kKidStreamChunkFrames * 2];
            streams_[c].buf[1] = &stream_mem[(c * 2 + 1) * kKidStreamChunkFrames * 2];
            streams_[c].chunk[0] = streams_[c].chunk[1] = -1;
            streams_[c].state = KidStreamChannel::State::FREE;
            streams_[c].slot = -1;
        }

        reverb_ = reverb;
        reverb_->Init(samplerate);
        reverb_->SetAmount(0.f);
        reverb_->SetInputGain(.3f);
        reverb_->SetLowpass(1.f);
        reverb_->SetTime(.6f);
        reverb_->SetDiffusion(.6f);

        del_.Init(del_mem, kKidDelayFrames);
        del_.SetDelay(18000.f); // ~0.375 s echo

        filter_.Init(samplerate);
        filter_.SetControl(.5f);
        filter_.SetRes(.35f);

        warble_.Init(samplerate);
        warble_.SetFreq(0.f);

        dcblock_mic_.Init(samplerate);
        dcblock_line_l_.Init(samplerate);
        dcblock_line_r_.Init(samplerate);

        lim_l_.Init();
        lim_r_.Init();

        // defaults (knobs at boot)
        speed_ = 1.f; reverse_ = false;
        fx_page_ = 0;
        fx_amount_[0] = fx_amount_[1] = fx_amount_[2] = fx_amount_[3] = 0.f;
        fx_amount_cur_ = 0.f;
        fx_bypassed_ = false;
        loop_speed_ = 1.f; loop_reverse_ = false;
        master_vol_ = .7f; master_vol_target_ = .7f;
        loop_vol_ = .8f; loop_vol_target_ = .8f;
        selected_slot_ = 0;
        per_key_mode_ = false;
        tempo_bpm_ = kKidTempoDefBpm;
        loop_tempo_bpm_ = kKidTempoDefBpm;
        temp_waiting_ = false;
        recording_ = false; record_source_ = KidRecordSource::MIC;
        loop_state_ = KidLoopState::EMPTY;
        loop_pos_ = 0.f;
        loop_start_frame_ = 0; loop_end_frame_ = 0;
        loop_start_beat_ = 0; loop_end_beat_ = 0;
        close_pending_ = false; close_target_frames_ = 0;
        rec_env_ = rec_env_target_ = 1.f;
        for(size_t s = 0; s < kKidNumSlots; s++)
            slot_meta_[s] = KidSlotMeta();
        temp_meta_ = KidSlotMeta();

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

    // ---- UI-facing setters (main loop; plain float writes, ISR-safe) --------
    // Knob 1: speed. v in 0..1. < 0.08 = reverse (0 -> -1x, 0.08 -> 0);
    // >= 0.08: 2^((v-0.5)*2), so 0.5 = 1x, 1 = 2x, 0.08 ~= 0.57x.
    void SetSpeedKnob(float v)
    {
        if(v < .08f)
        {
            reverse_ = true;
            speed_ = (v / .08f); // 0..1 (magnitude); 0 = fastest reverse
            speed_ = 1.f - speed_; // 1 at v=0 -> 0 at v=0.08
            if(speed_ < .05f) speed_ = .05f;
        }
        else
        {
            reverse_ = false;
            speed_ = powf(2.f, (v - .5f) * 2.f); // 0.57x .. 2x, 1x at centre
        }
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
        if(v < .08f)
        {
            loop_reverse_ = true;
            loop_speed_ = 1.f - (v / .08f);
            if(loop_speed_ < .05f) loop_speed_ = .05f;
        }
        else
        {
            loop_reverse_ = false;
            loop_speed_ = powf(2.f, (v - .5f) * 2.f);
        }
    }
    // ---- trim setters (per target; KidPage picks the target) ---------------
    // Fractions of the full recording length (0..0.9).
    inline void SetTempTrim(float start, float end)
    {
        temp_meta_.start_trim = daisysp::fclamp(start, 0.f, .9f);
        temp_meta_.end_trim = daisysp::fclamp(end, 0.f, .9f);
    }
    inline void SetSlotTrim(int slot, float start, float end)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        slot_meta_[slot].start_trim = daisysp::fclamp(start, 0.f, .9f);
        slot_meta_[slot].end_trim = daisysp::fclamp(end, 0.f, .9f);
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
    // Loop trim: fractions of the loop length, quantised to whole beats.
    // Refuses a window shorter than 1 beat.
    void SetLoopTrimStart(float frac)
    {
        const int total = LoopTotalBeats();
        if(total < 1) return;
        int sb = (int)lroundf(daisysp::fclamp(frac, 0.f, 1.f) * (float)total);
        if(sb < 0) sb = 0;
        if(sb > loop_end_beat_ - 1) sb = loop_end_beat_ - 1;
        loop_start_beat_ = sb;
        SyncLoopWindow();
    }
    void SetLoopTrimEnd(float frac)
    {
        const int total = LoopTotalBeats();
        if(total < 1) return;
        int eb = (int)lroundf((1.f - daisysp::fclamp(frac, 0.f, 1.f)) * (float)total);
        if(eb > total) eb = total;
        if(eb < loop_start_beat_ + 1) eb = loop_start_beat_ + 1;
        loop_end_beat_ = eb;
        SyncLoopWindow();
    }
    inline float GetLoopTrimStartFrac() const
    {
        const int total = LoopTotalBeats();
        return total > 0 ? (float)loop_start_beat_ / (float)total : 0.f;
    }
    inline float GetLoopTrimEndFrac() const
    {
        const int total = LoopTotalBeats();
        return total > 0 ? 1.f - (float)loop_end_beat_ / (float)total : 0.f;
    }
    inline int LoopTotalBeats() const
    {
        const size_t bf = BeatFrames(loop_tempo_bpm_);
        if(bf == 0 || loop_.Length() == 0) return 0;
        return (int)(loop_.Length() / bf);
    }
    inline size_t GetLoopWindowFrames() const
    {
        return loop_end_frame_ > loop_start_frame_
                   ? loop_end_frame_ - loop_start_frame_ : 0;
    }
    // ---- FX -----------------------------------------------------------------
    inline void SetFxPage(int p)      { fx_page_ = p % 4; ClearFxTails(); }
    inline int  GetFxPage() const    { return fx_page_; }
    inline void SetFxAmount(int page, float v)
    {
        fx_amount_[page % 4] = daisysp::fclamp(v, 0.f, 1.f);
    }
    inline float GetFxAmount(int page) const { return fx_amount_[page % 4]; }
    inline void SetFxBypass(bool b) { fx_bypassed_ = b; }
    inline bool GetFxBypass() const { return fx_bypassed_; }
    inline void SetMasterVol(float v) { master_vol_target_ = daisysp::fclamp(v, 0.f, 1.f) * kKidMasterGainCap; }
    inline void SetLoopVol(float v)   { loop_vol_target_ = daisysp::fclamp(v, 0.f, 1.f); }

    // ---- keyboard mode --------------------------------------------------------
    inline void SetPerKeyMode(bool per_key) { per_key_mode_ = per_key; }
    inline bool GetPerKeyMode() const { return per_key_mode_; }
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

    // Pitch correction for a sample: 2^(-cents/1200), so a flat/sharp
    // sample plays at concert pitch (the nearest semitone) at knob 1x.
    // No confident pitch -> 1.0 (no correction). The factor is part of
    // the sample's stored meta, not a live knob setting.
    static float PitchCorrectionFactor(const KidSlotMeta& m)
    {
        return m.has_pitch ? powf(2.f, -m.pitch_cents / 1200.f) : 1.f;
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
        if(temp_waiting_ && !temp_.Empty())
            meta = &temp_meta_;
        else
            meta = &slot_meta_[selected_slot_];
        if(meta == nullptr || midi == nullptr)
            return false;
        if(meta->source == KidSlotSource::EMPTY)
        {
            *midi = 60.f;
            return true;
        }
        if(!meta->has_pitch)
            return false;
        *midi = 69.f + 12.f * log2f(meta->pitch_freq / 440.f);
        return true;
    }

    // Select a slot for playback. Discards a waiting temp recording (per brief).
    void SelectSlot(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        selected_slot_ = slot;
        temp_waiting_ = false;
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
    }

    // ---- note input (via FIFO; KidPage pushes, Prepare() pops in the ISR) ---
    void QueueNoteOn(int key, int midi_note, int stream_ch = -1)
    {
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::START, key, midi_note, stream_ch));
    }
    void QueueNoteOff(int key)
    {
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::STOP, key, 0));
    }
    void StopAllVoices()
    {
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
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
        while(!request_fifo.IsEmpty())
        {
            KidKeyRequest req = request_fifo.PopFront();
            if(req.type_ == KidKeyRequest::Type::START)
                StartVoice(req.key_, req.midi_note_, req.stream_ch_);
            else if(req.type_ == KidKeyRequest::Type::STOP)
                StopVoice(req.key_);
            else
            {
                for(size_t i = 0; i < kKidMaxPoly; i++)
                    voices_[i].env_target = 0.f;
            }
        }
    }

    // ---- temp recording ------------------------------------------------------
    inline bool IsRecording() const { return recording_; }
    inline KidRecordSource GetRecordSource() const { return record_source_; }

    // source: MIC (in[0]), LINE_IN (in[2]/in[3] stereo), RESAMPLE (master).
    void StartTempRecord(KidRecordSource source)
    {
        temp_.Clear();
        temp_meta_ = KidSlotMeta(); // fresh temp: no boundaries, no trim
        record_source_ = source;
        rec_env_target_ = 0.f; // fade in, avoids a click at the start
        rec_env_ = 0.f;
        recording_ = true;
    }
    void StopTempRecord()
    {
        recording_ = false;
        temp_waiting_ = temp_.Length() > 0;
        rec_env_target_ = 1.f;
        if(temp_waiting_)
        {
            RunAutoTrim(); // statistical, non-destructive: presets the offsets
            RunPitchDetect(); // YIN, on the sound auto-trim just found
        }
    }
    // Main loop: run a deferred auto-trim (set when the temp buffer filled
    // mid-record in the ISR, where RunAutoTrim must never run).
    void PollAutoTrim()
    {
        if(auto_trim_pending_)
        {
            auto_trim_pending_ = false;
            if(temp_waiting_ && !temp_.Empty())
            {
                RunAutoTrim();
                RunPitchDetect();
            }
        }
    }

    // YIN pitch detection (runs the moment recording stops, on the waiting
    // temp, alongside auto-trim — main loop only, never the ISR). Uses the
    // sound boundaries auto-trim just found, so windows come from the loud
    // steady part of the note. The result lands in temp_meta_ and is
    // inherited by a slot on store; a loop-sourced slot never gets one
    // (loops are polyphonic — YIN is not run on them). No confident pitch
    // -> has_pitch false, correction 1.0, guide neutral.
    void RunPitchDetect()
    {
        const size_t len = temp_.Length();
        if(len == 0)
        {
            temp_meta_.has_pitch = false;
            temp_meta_.pitch_freq = 0.f;
            temp_meta_.pitch_cents = 0.f;
            return;
        }
        const KidYinResult r = KidYinDetect(temp_.mem, len, sr_,
                                            temp_meta_.sound_start,
                                            temp_meta_.sound_end,
                                            yin_win_, yin_cmnd_);
        temp_meta_.has_pitch = r.has_pitch;
        temp_meta_.pitch_freq = r.freq_hz;
        temp_meta_.pitch_cents = r.cents;
    }

    // Statistical auto-trim (runs the moment recording stops, on the waiting
    // temp). 5 ms blocks, block peaks, noise floor = 20th percentile,
    // threshold = 4x floor (capped at half the loudest block, floored at
    // 0.005), 5 ms pad each side. Dead air is NOT cut — the full recording
    // stays in the buffer; the START/END offsets are preset to the detected
    // sound boundaries, so turning knobs 2/3 back out recovers the dead air.
    // No sound detected -> offsets stay at the full recording.
    void RunAutoTrim()
    {
        const size_t len = temp_.Length();
        if(len == 0)
            return;
        // 5 ms blocks at 48 kHz = 240 frames.
        static constexpr size_t kTrimBlock = 240;
        const size_t nblocks = len / kTrimBlock;
        if(nblocks < 2)
            return;
        // Block peaks (max |L|,|R| per block), 0..1.
        for(size_t b = 0; b < nblocks; b++)
        {
            float peak = 0.f;
            const size_t base = b * kTrimBlock;
            for(size_t i = 0; i < kTrimBlock; i++)
            {
                const float l = fabsf((float)temp_.mem[(base + i) * 2] * (1.f / 32768.f));
                const float r = fabsf((float)temp_.mem[(base + i) * 2 + 1] * (1.f / 32768.f));
                if(l > peak) peak = l;
                if(r > peak) peak = r;
            }
            trim_peaks_[b] = peak;
        }
        // 20th percentile of block peaks = the noise floor. (Insertion sort
        // into a scratch copy; nblocks is small, ~1400 max.)
        float max_peak = 0.f;
        for(size_t b = 0; b < nblocks; b++)
        {
            trim_sorted_[b] = trim_peaks_[b];
            if(trim_peaks_[b] > max_peak) max_peak = trim_peaks_[b];
        }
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
        const float noise_floor = trim_sorted_[nblocks / 5]; // 20th percentile
        float threshold = noise_floor * 4.f;
        if(threshold > max_peak * .5f) threshold = max_peak * .5f;
        if(threshold < .005f) threshold = .005f;
        // First / last block at or above the threshold.
        size_t first = nblocks, last = 0;
        for(size_t b = 0; b < nblocks; b++)
        {
            if(trim_peaks_[b] >= threshold)
            {
                if(b < first) first = b;
                last = b;
            }
        }
        if(first >= nblocks)
        {
            // No sound detected: offsets stay at the full recording.
            temp_meta_.has_sound = false;
            temp_meta_.sound_start = 0.f;
            temp_meta_.sound_end = 1.f;
            temp_meta_.start_trim = 0.f;
            temp_meta_.end_trim = 0.f;
            ComputeWaveform(&temp_, temp_meta_.wave_peaks);
            return;
        }
        // 5 ms pad each side (one block).
        const size_t start_frame = (first > 0) ? (first - 1) * kTrimBlock : 0;
        size_t end_frame = (last + 2) * kTrimBlock;
        if(end_frame > len) end_frame = len;
        temp_meta_.has_sound = true;
        temp_meta_.sound_start = (float)start_frame / (float)len;
        temp_meta_.sound_end = (float)end_frame / (float)len;
        temp_meta_.start_trim = temp_meta_.sound_start;
        temp_meta_.end_trim = 1.f - temp_meta_.sound_end;
        ComputeWaveform(&temp_, temp_meta_.wave_peaks);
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

    // ---- looper ---------------------------------------------------------------
    inline KidLoopState GetLoopState() const { return loop_state_; }
    inline bool IsLoopEmpty() const    { return loop_state_ == KidLoopState::EMPTY; }
    inline bool IsLoopArmed() const    { return loop_state_ == KidLoopState::ARMED; }
    inline bool IsLoopPlaying() const  { return loop_state_ == KidLoopState::PLAYING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline bool IsLoopRecording() const{ return loop_state_ == KidLoopState::RECORDING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline bool IsLoopClosing() const  { return close_pending_; }
    inline uint32_t GetLoopRecordStartMs() const { return record_start_ms_; }
    // Playhead position inside the loop's trim window, 0..1.
    inline float GetLoopPosition() const
    {
        if(loop_end_frame_ <= loop_start_frame_) return 0.f;
        float p = (loop_pos_ - (float)loop_start_frame_)
                / (float)(loop_end_frame_ - loop_start_frame_);
        return daisysp::fclamp(p, 0.f, 1.f);
    }

    // Yellow tap with an empty loop: ARM the recorder. The loop itself
    // starts at the FIRST key press (beat 1); dead space before it is
    // discarded. The metronome blink starts at that first note, not here.
    void StartLoopRecord()
    {
        loop_.Clear();
        snap_.Clear();
        loop_pos_ = 0.f;
        loop_start_frame_ = 0;
        loop_end_frame_ = 0;
        loop_start_beat_ = 0;
        loop_end_beat_ = 0;
        close_pending_ = false;
        loop_state_ = KidLoopState::ARMED;
    }
    // Yellow tap while armed (no notes yet): no loop at all.
    void CancelLoopRecord()
    {
        if(loop_state_ != KidLoopState::ARMED) return;
        loop_state_ = KidLoopState::EMPTY;
        loop_.Clear();
        loop_pos_ = 0.f;
    }
    // First note while armed: the loop starts here (beat 1, metronome anchor).
    void BeginLoopRecord()
    {
        loop_state_ = KidLoopState::RECORDING;
        record_start_ms_ = daisy::System::GetNow();
    }
    // Yellow tap while recording: always extend — keep recording until the
    // next whole-beat boundary, then close there. The extension is real
    // audio, not silence; no audio is ever discarded.
    void RequestLoopClose()
    {
        if(loop_state_ != KidLoopState::RECORDING) return;
        const size_t bf = BeatFrames(tempo_bpm_);
        const size_t len = loop_.Length();
        if(bf == 0 || len == 0)
        {
            StopLoopRecord();
            return;
        }
        const size_t beats = (len + bf - 1) / bf; // ceil: next boundary
        close_target_frames_ = beats * bf;
        if(close_target_frames_ > loop_.capacity_frames)
            close_target_frames_ = loop_.capacity_frames;
        close_pending_ = true;
    }
    void StopLoopRecord()
    {
        if(loop_state_ != KidLoopState::RECORDING) return;
        loop_state_ = KidLoopState::PLAYING;
        loop_pos_ = 0.f;
        close_pending_ = false;
        loop_tempo_bpm_ = tempo_bpm_; // the loop keeps the tempo it closed at
        // Trim window = the whole loop; trims shrink it later, in beats.
        loop_start_frame_ = 0;
        loop_end_frame_ = loop_.Length();
        const size_t bf = BeatFrames(loop_tempo_bpm_);
        loop_start_beat_ = 0;
        loop_end_beat_ = (bf > 0) ? (int)(loop_.Length() / bf) : 0;
        if(loop_end_beat_ < 1) loop_end_beat_ = 1;
        ComputeWaveform(&loop_, loop_wave_peaks_);
    }
    // Snapshot the loop, then start overdubbing (recording on top of playback).
    void StartOverdub()
    {
        if(loop_.Empty()) return;
        std::copy(&loop_.mem[0], &loop_.mem[loop_.Length() * 2], &snap_.mem[0]);
        snap_.length_frames = loop_.Length();
        snap_win_start_ = loop_start_frame_;
        snap_win_end_ = loop_end_frame_;
        snap_start_beat_ = loop_start_beat_;
        snap_end_beat_ = loop_end_beat_;
        loop_state_ = KidLoopState::OVERDUBBING;
    }
    void StopOverdub()
    {
        if(loop_state_ == KidLoopState::OVERDUBBING)
            loop_state_ = KidLoopState::PLAYING;
    }
    void ToggleLoopPlay()
    {
        if(loop_.Empty()) return;
        if(loop_state_ == KidLoopState::ARMED)
            return; // no loop to play yet
        if(loop_state_ == KidLoopState::RECORDING)
        {
            RequestLoopClose(); // blue also closes a recording (snapped)
            return;
        }
        if(loop_state_ == KidLoopState::OVERDUBBING)
        {
            StopOverdub();
            return;
        }
        if(loop_state_ == KidLoopState::PLAYING)
            loop_state_ = KidLoopState::PAUSED;
        else if(loop_state_ == KidLoopState::PAUSED)
            loop_state_ = KidLoopState::PLAYING;
    }
    void LoopJumpToStart() { loop_pos_ = (float)loop_start_frame_; }
    // Undo: restore the pre-overdub snapshot. Playback pauses for the copy
    // (a few ms) and resumes if it was playing.
    void UndoOverdub()
    {
        if(snap_.Empty()) return;
        const bool was_playing = IsLoopPlaying();
        loop_state_ = KidLoopState::PAUSED;
        std::copy(&snap_.mem[0], &snap_.mem[snap_.Length() * 2], &loop_.mem[0]);
        loop_.length_frames = snap_.Length();
        loop_start_frame_ = snap_win_start_;
        loop_end_frame_ = snap_win_end_;
        loop_start_beat_ = snap_start_beat_;
        loop_end_beat_ = snap_end_beat_;
        snap_.Clear();
        if(loop_pos_ >= (float)loop_.Length())
            loop_pos_ = (float)loop_start_frame_;
        ComputeWaveform(&loop_, loop_wave_peaks_);
        if(was_playing)
            loop_state_ = KidLoopState::PLAYING;
    }
    void ClearLoop()
    {
        loop_state_ = KidLoopState::EMPTY;
        loop_.Clear();
        snap_.Clear();
        loop_pos_ = 0.f;
        loop_start_frame_ = 0;
        loop_end_frame_ = 0;
        loop_start_beat_ = 0;
        loop_end_beat_ = 0;
        close_pending_ = false;
    }
    // Recompute the window frames from the beat trims (after a trim change).
    void SyncLoopWindow()
    {
        const size_t bf = BeatFrames(loop_tempo_bpm_);
        loop_start_frame_ = (size_t)loop_start_beat_ * bf;
        loop_end_frame_ = (size_t)loop_end_beat_ * bf;
        if(loop_end_frame_ > loop_.Length()) loop_end_frame_ = loop_.Length();
        if(loop_start_frame_ > loop_end_frame_) loop_start_frame_ = loop_end_frame_;
        if(loop_pos_ < (float)loop_start_frame_ || loop_pos_ >= (float)loop_end_frame_)
            loop_pos_ = (float)loop_start_frame_;
    }

    // ---- streaming (loop-sourced slots) ---------------------------------------
    // Claim a channel for a loop-sourced slot (main loop only: opens the
    // file). Returns the channel index, or -1 if none is free / open fails.
    int ClaimStreamChannel(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return -1;
        for(size_t c = 0; c < kKidMaxStreams; c++)
        {
            if(streams_[c].state != KidStreamChannel::State::FREE)
                continue;
            KidStreamChannel& ch = streams_[c];
            char name[16];
            snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(slot + 1));
            if(f_open(&ch.file, name, FA_READ) != FR_OK)
                return -1;
            uint32_t data_bytes = 0;
            if(!ParseWavHeader(&ch.file, &data_bytes))
            {
                f_close(&ch.file);
                return -1;
            }
            ch.data_start = f_tell(&ch.file);
            ch.total_frames = data_bytes / 4;
            ch.slot = slot;
            ch.chunk[0] = ch.chunk[1] = -1;
            ch.state = KidStreamChannel::State::ACTIVE;
            return (int)c;
        }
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
    // streamed (loop slots, from kid_meta.bin). Call once at boot, then
    // PollSlotLoad() each main-loop iteration until it returns true.
    void BeginSlotLoad()
    {
        LoadSlotMeta(); // slots default to EMPTY if there is no meta file
        load_slot_ = 0;
        load_open_ = false;
        load_frames_read_ = 0;
    }
    // Returns true when all slots are loaded (or found missing).
    bool PollSlotLoad()
    {
        if(load_slot_ >= (int)kKidNumSlots)
            return true;

        KidBuffer& slot = slots_[load_slot_];
        KidSlotMeta& meta = slot_meta_[load_slot_];

        if(!load_open_)
        {
            char name[16];
            snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(load_slot_ + 1));
            if(f_open(&load_file_, name, FA_READ) != FR_OK)
            {
                // No file -> empty slot (sine). Move on.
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
            if(meta.source == KidSlotSource::LOOP)
            {
                // Streamed slot: register the file length, don't load audio.
                meta.file_frames = load_data_bytes_ / 4;
                slot.Clear();
                f_close(&load_file_);
                load_slot_++;
                return false;
            }
            // Mic slot (or a v1 card with no meta file): load into RAM.
            if(meta.source == KidSlotSource::EMPTY)
                meta.source = KidSlotSource::MIC; // backward compat: v1 slots
            meta.file_frames = 0;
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
            else
                ComputeWaveform(&slot, meta.wave_peaks);
            load_slot_++;
        }
        return false;
    }

    enum class StoreKind { NONE, TEMP, LOOP, CLEAR };
    // Decide what a hold-to-store would save, and start it.
    // Returns false if there is nothing to store (loop is recording — the
    // gesture is ignored rather than clearing the slot by accident).
    bool BeginStore(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots || store_active_)
            return false;

        store_slot_ = slot;
        if(temp_waiting_ && !temp_.Empty())
            store_kind_ = StoreKind::TEMP;
        else if(IsLoopPlaying() && !loop_.Empty())
            store_kind_ = StoreKind::LOOP;
        else if(IsLoopRecording() || IsLoopArmed())
            return false; // mid-record: do nothing, never clear by accident
        else
            store_kind_ = StoreKind::CLEAR;

        KidBuffer& dst = slots_[slot];
        KidSlotMeta& meta = slot_meta_[slot];

        if(store_kind_ == StoreKind::CLEAR)
        {
            // Stop any voice on this slot, empty it, delete its file.
            StopAllVoices();
            dst.Clear();
            meta = KidSlotMeta();
            char name[16];
            snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(slot + 1));
            f_unlink(name);
            if(selected_slot_ == slot)
                temp_waiting_ = false;
            SaveSlotMeta();
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            return true;
        }

        StopAllVoices();
        if(store_kind_ == StoreKind::TEMP)
        {
            // Mic recording: RAM-loaded. Copy to the slot, inherit the temp's
            // boundaries/trims/waveform.
            dst.Clear(); // ISR voices go silent while we copy
            const size_t frames = temp_.Length();
            std::copy(&temp_.mem[0], &temp_.mem[frames * 2], &dst.mem[0]);
            dst.length_frames = frames;
            meta = temp_meta_;
            meta.source = KidSlotSource::MIC;
            meta.file_frames = 0;
            temp_waiting_ = false; // stored now; the slot is the sound
            store_src_ = &temp_;
            store_src_offset_ = 0;
            store_total_frames_ = frames;
        }
        else // LOOP: streamed from SD. The stored file is the loop as heard
             // (its trim window); the slot keeps no RAM copy.
        {
            dst.Clear();
            meta = KidSlotMeta();
            meta.source = KidSlotSource::LOOP;
            meta.has_sound = true;
            meta.sound_start = 0.f;
            meta.sound_end = 1.f;
            meta.start_trim = 0.f;
            meta.end_trim = 0.f;
            meta.file_frames = loop_end_frame_ - loop_start_frame_;
            ComputeWaveformWindow(&loop_, loop_start_frame_, loop_end_frame_,
                                 meta.wave_peaks);
            store_src_ = &loop_;
            store_src_offset_ = loop_start_frame_;
            store_total_frames_ = loop_end_frame_ - loop_start_frame_;
        }

        // Write the WAV in the background (tmp file, then rename, so a power
        // cut mid-write can never corrupt the previous good file).
        char tmp[16], name[16];
        snprintf(tmp, sizeof(tmp), "kid_%02d.tmp", (int)(uint8_t)(slot + 1));
        snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(slot + 1));
        strcpy(store_final_name_, name);
        if(f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
        {
            // The RAM copy (TEMP) already done; the slot plays fine, it just
            // won't survive a power cycle. Nothing else to do.
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            return true;
        }
        WriteWavHeader(&store_file_, store_total_frames_);
        store_frames_written_ = 0;
        store_active_ = true;
        return true;
    }
    // Writes the next chunk of the pending store. Returns true when done
    // (or when no store is pending).
    bool PollStore()
    {
        if(!store_active_)
            return true;

        const size_t left = store_total_frames_ - store_frames_written_;
        size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        if(want > 0)
        {
            UINT bw = 0;
            f_write(&store_file_,
                    &store_src_->mem[(store_src_offset_ + store_frames_written_) * 2],
                    want * 4, &bw);
            store_frames_written_ += bw / 4;
        }

        if(store_frames_written_ >= store_total_frames_)
        {
            f_sync(&store_file_);
            f_close(&store_file_);
            // Atomic-ish publish: the tmp file becomes the slot file.
            f_unlink(store_final_name_);
            char tmp[16];
            snprintf(tmp, sizeof(tmp), "kid_%02d.tmp", (int)(uint8_t)(store_slot_ + 1));
            f_rename(tmp, store_final_name_);
            store_active_ = false;
            store_kind_ = StoreKind::NONE;
            SaveSlotMeta(); // the slot's source/boundaries are now on disk
            return true;
        }
        return false;
    }
    inline bool StorePending() const { return store_active_; }

    // ---- slot metadata file (kid_meta.bin) -----------------------------------
    // Per-slot source, sound boundaries, trims and waveform peaks. Written
    // on every store/clear; read once at boot. A missing/corrupt file means
    // "all slots empty" (v1 cards: existing WAVs load as mic slots).
    void SaveSlotMeta()
    {
        KidMetaFile mf;
        memcpy(mf.magic, "KIDM", 4);
        mf.version = 2;
        mf.reserved[0] = mf.reserved[1] = mf.reserved[2] = 0;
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
            d.reserved_pitch = 0;
            d.pitch_freq = m.pitch_freq;
            d.pitch_cents = m.pitch_cents;
        }
        FIL f;
        if(f_open(&f, "kid_meta.bin", FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
            return;
        UINT bw = 0;
        f_write(&f, &mf, sizeof(mf), &bw);
        f_sync(&f);
        f_close(&f);
    }
    bool LoadSlotMeta()
    {
        for(size_t s = 0; s < kKidNumSlots; s++)
            slot_meta_[s] = KidSlotMeta();
        FIL f;
        if(f_open(&f, "kid_meta.bin", FA_READ) != FR_OK)
            return false;
        // Header first (magic + version), so a v1 file (shorter slots)
        // is read with the v1 layout instead of failing the size check.
        uint8_t hdr[8];
        UINT br = 0;
        if(f_read(&f, hdr, 8, &br) != FR_OK || br != 8
           || memcmp(hdr, "KIDM", 4) != 0)
        {
            f_close(&f);
            return false;
        }
        const uint8_t version = hdr[4];
        if(version != 1 && version != 2)
        {
            f_close(&f);
            return false;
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
                    return false;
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
            }
            else // version 2: pitch fields appended
            {
                KidSlotMetaFile d;
                if(f_read(&f, &d, sizeof(d), &br) != FR_OK || br != sizeof(d))
                {
                    f_close(&f);
                    return false;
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
                m.pitch_freq = d.pitch_freq;
                m.pitch_cents = d.pitch_cents;
            }
        }
        f_close(&f);
        return true;
    }

    // ---- timing display helpers (main loop) -----------------------------------
    // Waveform slices for a display target: the loop (live), the temp, or a
    // slot (RAM peaks, or the cached peaks for a streamed slot).
    enum class DisplayTarget { NONE, LOOP, TEMP, SLOT };
    bool GetWaveformPeaks(DisplayTarget target, int slot, float* peaks)
    {
        for(size_t s = 0; s < kKidWaveSlices; s++)
            peaks[s] = 0.f;
        if(target == DisplayTarget::LOOP)
        {
            if(loop_.Empty()) return false;
            ComputeWaveform(&loop_, peaks);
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
        // Temp / slot: the position of a voice playing that source.
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            const KidVoice& v = voices_[i];
            if(!v.active || v.sine) continue;
            const bool match =
                (target == DisplayTarget::TEMP && v.is_temp)
                || (target == DisplayTarget::SLOT && !v.is_temp && v.slot == slot);
            if(!match) continue;
            if(v.end_frame <= v.start_frame) return -1.f;
            float p = (v.pos - v.start_frame) / (v.end_frame - v.start_frame);
            return daisysp::fclamp(p, 0.f, 1.f);
        }
        return -1.f;
    }

    // ---- the audio callback ---------------------------------------------------
    // Signal flow (per block):
    //   voices -> mix (dry) ; loop playback -> loopmix (dry, overdub writes
    //   old*0.9 + mix*0.8 at the same position) ; loop first-record writes mix
    //   master = mix + loopmix * loop_vol ; FX on master ; temp record takes
    //   the post-FX master (resample), the mic, or the line-in ; final gain
    //   (capped) + limiter -> headphone + line out.
    // The loop records the DRY mix (voices only), so the live FX knob stays
    // live on the loop instead of being baked in twice. The resample captures
    // the post-FX master — what he hears is what gets recorded.
    void Process(const float* const* in, float** out, size_t size)
    {
        // Working mix buffers (block size is 24; 64 is a safe margin).
        float mix_l[64], mix_r[64];
        float loop_l[64], loop_r[64];
        if(size > 64) size = 64;

        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] = 0.f;
            mix_r[i] = 0.f;
            loop_l[i] = 0.f;
            loop_r[i] = 0.f;
        }

        // --- voices (dry) ---
        for(size_t v = 0; v < kKidMaxPoly; v++)
        {
            KidVoice& voice = voices_[v];
            if(!voice.active && voice.env < .001f)
                continue;
            daisysp::fonepole(voice.env, voice.env_target, .005f); // ~5 ms fades
            if(voice.env < .001f && voice.env_target == 0.f)
            {
                if(voice.stream_ch >= 0)
                {
                    MarkStreamClosing(voice.stream_ch);
                    voice.stream_ch = -1;
                }
                voice.active = false;
                continue;
            }
            for(size_t i = 0; i < size; i++)
            {
                float s_l = 0.f, s_r = 0.f;
                RenderVoiceSample(voice, &s_l, &s_r);
                mix_l[i] += s_l * voice.env;
                mix_r[i] += s_r * voice.env;
            }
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

        // --- looper playback (dry) + overdub write ---
        // The overdub write uses the pre-loop mix, so the loop never feeds
        // back into itself. Read and write share one position advance.
        if(IsLoopPlaying() && !loop_.Empty())
        {
            const float spd = loop_reverse_ ? -loop_speed_ : loop_speed_;
            const bool overdub = (loop_state_ == KidLoopState::OVERDUBBING);
            for(size_t i = 0; i < size; i++)
            {
                float l = 0.f, r = 0.f;
                ReadLoopSample(spd, &l, &r);
                if(overdub)
                {
                    // Write back at the position just read (loop_pos_ was
                    // already advanced by ReadLoopSample, so step back one).
                    const size_t len = loop_.Length();
                    float wpos = loop_pos_ - spd;
                    while(wpos >= (float)loop_end_frame_) wpos -= (float)(loop_end_frame_ - loop_start_frame_);
                    while(wpos < (float)loop_start_frame_) wpos += (float)(loop_end_frame_ - loop_start_frame_);
                    const size_t p = (size_t)wpos;
                    if(p < len)
                    {
                        const int32_t ol = (int32_t)(loop_.mem[p * 2] * .9f)
                                         + (int32_t)(f2s16(daisysp::fclamp(mix_l[i], -1.f, 1.f)) * .8f);
                        const int32_t orr = (int32_t)(loop_.mem[p * 2 + 1] * .9f)
                                          + (int32_t)(f2s16(daisysp::fclamp(mix_r[i], -1.f, 1.f)) * .8f);
                        loop_.mem[p * 2] = (int16_t)daisysp::fclamp((float)ol, -32768.f, 32767.f);
                        loop_.mem[p * 2 + 1] = (int16_t)daisysp::fclamp((float)orr, -32768.f, 32767.f);
                    }
                }
                loop_l[i] = l * loop_vol_;
                loop_r[i] = r * loop_vol_;
            }
        }
        daisysp::fonepole(loop_vol_, loop_vol_target_, .001f);

        // --- looper first record: the dry mix (voices only) ---
        if(loop_state_ == KidLoopState::RECORDING)
        {
            for(size_t i = 0; i < size; i++)
            {
                if(loop_.Length() >= loop_.capacity_frames)
                {
                    // Full: snap to the last whole beat and close.
                    const size_t bf = BeatFrames(tempo_bpm_);
                    if(bf > 0)
                        loop_.length_frames = (loop_.Length() / bf) * bf;
                    StopLoopRecord();
                    break;
                }
                const size_t w = loop_.Length();
                loop_.mem[w * 2] = f2s16(daisysp::fclamp(mix_l[i], -1.f, 1.f));
                loop_.mem[w * 2 + 1] = f2s16(daisysp::fclamp(mix_r[i], -1.f, 1.f));
                loop_.length_frames = w + 1;
                // Always-extend close: keep recording until the next beat.
                if(close_pending_ && loop_.Length() >= close_target_frames_)
                {
                    StopLoopRecord();
                    break;
                }
            }
        }

        // --- master = dry mix + loop, then FX on the master ---
        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] += loop_l[i];
            mix_r[i] += loop_r[i];
        }
        ApplyFx(mix_l, mix_r, size);

        // --- temp recording: the post-FX master (resample), the mic, or line-in ---
        if(recording_)
        {
            daisysp::fonepole(rec_env_, rec_env_target_, .001f);
            for(size_t i = 0; i < size; i++)
            {
                if(temp_.Length() >= temp_.capacity_frames)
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
                if(record_source_ == KidRecordSource::RESAMPLE)
                {
                    l = f2s16(daisysp::fclamp(mix_l[i] * rec_env_, -1.f, 1.f));
                    r = f2s16(daisysp::fclamp(mix_r[i] * rec_env_, -1.f, 1.f));
                }
                else if(record_source_ == KidRecordSource::LINE_IN)
                {
                    const float li = dcblock_line_l_.Process(in[2][i] * kKidLineGainRec);
                    const float ri = dcblock_line_r_.Process(in[3][i] * kKidLineGainRec);
                    l = f2s16(daisysp::fclamp(li * rec_env_, -1.f, 1.f));
                    r = f2s16(daisysp::fclamp(ri * rec_env_, -1.f, 1.f));
                }
                else
                {
                    const float mic = dcblock_mic_.Process(in[0][i] * kKidMicGain);
                    const float m = daisysp::fclamp(mic * rec_env_, -1.f, 1.f);
                    l = f2s16(m);
                    r = f2s16(m);
                }
                const size_t w = temp_.Length();
                temp_.mem[w * 2] = l;
                temp_.mem[w * 2 + 1] = r;
                temp_.length_frames = w + 1;
            }
        }

        // --- final gain (capped) + limiter -> headphone + line out ---
        daisysp::fonepole(master_vol_, master_vol_target_, .001f);
        for(size_t i = 0; i < size; i++)
        {
            float l = mix_l[i] * master_vol_;
            float r = mix_r[i] * master_vol_;
            l = lim_l_.Process(l);
            r = lim_r_.Process(r);
            out[0][i] = l * kKidHpGain;
            out[1][i] = r * kKidHpGain;
            out[2][i] = l * kKidLineGain;
            out[3][i] = r * kKidLineGain;
        }

        // Input monitor into the headphones only, while recording from mic
        // or line-in. (Never into the mix/loop — the input is not in the
        // output path. Resample has nothing to monitor.)
        if(recording_ && record_source_ != KidRecordSource::RESAMPLE)
        {
            for(size_t i = 0; i < size; i++)
            {
                if(record_source_ == KidRecordSource::LINE_IN)
                {
                    const float li = dcblock_line_l_.Process(in[2][i] * kKidLineGainRec);
                    const float ri = dcblock_line_r_.Process(in[3][i] * kKidLineGainRec);
                    out[0][i] += li * kKidLineMonitor * master_vol_;
                    out[1][i] += ri * kKidLineMonitor * master_vol_;
                }
                else
                {
                    const float mic = dcblock_mic_.Process(in[0][i] * kKidMicGain);
                    out[0][i] += mic * kKidMicMonitor * master_vol_;
                    out[1][i] += mic * kKidMicMonitor * master_vol_;
                }
            }
        }
    }

private:
    // ---- voice rendering ------------------------------------------------------
    // Renders one sample of a voice. Stereo out (the sine is mono -> both).
    void RenderVoiceSample(KidVoice& voice, float* l, float* r)
    {
        if(voice.sine)
        {
            const float inc = TWOPI_F * voice.sine_freq * voice.speed / sr_;
            voice.sine_phase += inc;
            if(voice.sine_phase >= TWOPI_F) voice.sine_phase -= TWOPI_F;
            if(voice.sine_phase < 0.f) voice.sine_phase += TWOPI_F;
            *l = *r = sinf(voice.sine_phase) * .4f;
            return;
        }

        const bool streamed = voice.stream_ch >= 0;
        if(!streamed)
        {
            const KidBuffer* src = voice.src;
            if(src == nullptr || src->Empty())
            {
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

        // Advance within [start, end]: looping voices wrap; one-shot voices
        // stop at the end (env_target -> 0, the envelope fades them out).
        if(voice.speed >= 0.f)
        {
            if(voice.pos >= end)
            {
                if(voice.oneshot)
                {
                    voice.pos = end;
                    voice.env_target = 0.f;
                    *l = *r = 0.f;
                    return;
                }
                voice.pos = start + (voice.pos - end);
            }
            if(voice.pos < start)
                voice.pos = start;
        }
        else
        {
            if(voice.pos <= start)
            {
                if(voice.oneshot)
                {
                    voice.pos = start;
                    voice.env_target = 0.f;
                    *l = *r = 0.f;
                    return;
                }
                voice.pos = end - (start - voice.pos);
            }
            if(voice.pos > end)
                voice.pos = end;
        }

        const float fpos = daisysp::fclamp(voice.pos, 0.f, 1e9f);
        const size_t ipos = (size_t)fpos;
        // Interpolation partner: wrap to the window start for looping
        // voices (so the loop seam interpolates across the boundary);
        // clamp for one-shots.
        size_t inext;
        if(voice.oneshot)
        {
            inext = (ipos + 1 < (size_t)end) ? ipos + 1 : ipos;
        }
        else
        {
            inext = (ipos + 1 < (size_t)end) ? ipos + 1 : (size_t)start;
        }
        const float frac = fpos - (float)ipos;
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
            *l = ((float)src->mem[p0 * 2] * (1.f - frac)
                + (float)src->mem[p1 * 2] * frac) * (1.f / 32768.f);
            *r = ((float)src->mem[p0 * 2 + 1] * (1.f - frac)
                + (float)src->mem[p1 * 2 + 1] * frac) * (1.f / 32768.f);
        }
        voice.pos += voice.speed;
        // One-shot: reached the end while advancing -> release.
        if(voice.oneshot)
        {
            if((voice.speed >= 0.f && voice.pos >= end)
               || (voice.speed < 0.f && voice.pos <= start))
                voice.env_target = 0.f;
        }
    }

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
        }
        // Same key already playing (other sources)? Retrigger it.
        int free_idx = -1;
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            if(voices_[i].active && voices_[i].key == key)
            {
                free_idx = (int)i;
                break;
            }
        }
        if(free_idx < 0)
        {
            for(size_t i = 0; i < kKidMaxPoly; i++)
            {
                if(!voices_[i].active)
                {
                    free_idx = (int)i;
                    break;
                }
            }
        }
        if(free_idx < 0)
        {
            // Steal the quietest voice.
            free_idx = 0;
            for(size_t i = 1; i < kKidMaxPoly; i++)
            {
                if(voices_[i].env < voices_[free_idx].env)
                    free_idx = (int)i;
            }
        }

        // First note while the looper is armed: the loop starts here.
        if(loop_state_ == KidLoopState::ARMED)
            BeginLoopRecord();

        KidVoice& voice = voices_[free_idx];
        // A stolen voice may hold a stream channel: release it.
        if(voice.active && voice.stream_ch >= 0 && voice.stream_ch != stream_ch)
            MarkStreamClosing(voice.stream_ch);

        const float ratio = powf(2.f, (float)(midi_note - 60) / 12.f);
        const float knob_speed = reverse_ ? -speed_ : speed_; // signed knob speed

        voice.key = key;
        voice.stream_ch = -1;
        voice.slot = -1;
        voice.is_temp = false;
        voice.sine = false;
        voice.oneshot = false;
        voice.looping = false;

        // Resolve the source: the waiting temp overrides everything (both
        // modes — it's the sound just recorded, and it must be audible);
        // otherwise the key's slot (per-key) or the selected slot (chromatic).
        const KidBuffer* src = nullptr;
        const KidSlotMeta* meta = nullptr;
        bool use_temp = false;
        if(temp_waiting_ && !temp_.Empty())
        {
            use_temp = true;
            src = &temp_;
            meta = &temp_meta_;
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
            }
            else
            {
                src = nullptr; // empty slot -> sine
            }
        }

        voice.src = src;
        voice.is_temp = use_temp;
        // Sine only for a genuinely empty slot. A loop slot whose stream
        // failed to open is silent (it has a recording; a sine would lie
        // that the slot is empty).
        const bool stream_failed =
            (!use_temp && slot_meta_[voice.slot].source == KidSlotSource::LOOP
             && voice.stream_ch < 0);
        voice.sine = (src == nullptr && voice.stream_ch < 0 && !stream_failed);
        if(voice.sine)
        {
            // Sine pitch = the note, times the speed knob (chipmunk / deep).
            // Reverse is a no-op on a sine (it sounds identical).
            voice.sine_freq = 440.f * powf(2.f, (float)(midi_note - 69) / 12.f);
            voice.sine_phase = 0.f;
            voice.speed = knob_speed;
        }
        else
        {
            // Sample pitch = knob speed x semitone ratio (varispeed) x
            // pitch correction. Per-key mode plays at natural pitch
            // (ratio 1); chromatic transposes by the key. The correction
            // (from YIN, stored in the sample's meta) makes a flat/sharp
            // sample play at concert pitch at knob 1x; no pitch -> 1.0.
            // It applies in both modes — it is a property of the sample,
            // not the mode. The sign (reverse) survives: the factor is
            // always positive.
            const float play_ratio = per_key_mode_ ? 1.f : ratio;
            voice.speed = knob_speed * play_ratio
                        * PitchCorrectionFactor(*meta);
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
            else
            {
                const size_t len = src->Length();
                voice.start_frame = meta->start_trim * (float)len;
                voice.end_frame = (float)len - meta->end_trim * (float)len;
                if(voice.end_frame <= voice.start_frame)
                    voice.end_frame = (float)len;
                voice.pos = (voice.speed >= 0.f) ? voice.start_frame : voice.end_frame;
            }
        }
        voice.env = 0.f;
        voice.env_target = 1.f;
        voice.active = true;
    }

    void StopVoice(int key)
    {
        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            if(voices_[i].active && voices_[i].key == key)
                voices_[i].env_target = 0.f;
        }
    }

    // ---- looper helpers --------------------------------------------------------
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
            if(loop_pos_ >= end) loop_pos_ = start + (loop_pos_ - end);
            if(loop_pos_ < start) loop_pos_ = start;
        }
        else
        {
            if(loop_pos_ < start) loop_pos_ = end - (start - loop_pos_);
            if(loop_pos_ >= end) loop_pos_ = end - 1.f;
        }
        const float fpos = daisysp::fclamp(loop_pos_, 0.f, (float)(len - 1));
        const size_t ipos = (size_t)fpos;
        const size_t inext = (ipos + 1 < len) ? ipos + 1 : (size_t)start;
        const float frac = fpos - (float)ipos;
        *l = ((float)loop_.mem[ipos * 2] * (1.f - frac)
            + (float)loop_.mem[inext * 2] * frac) * (1.f / 32768.f);
        *r = ((float)loop_.mem[ipos * 2 + 1] * (1.f - frac)
            + (float)loop_.mem[inext * 2 + 1] * frac) * (1.f / 32768.f);
        loop_pos_ += spd;
    }

    // ---- FX ---------------------------------------------------------------------
    void ClearFxTails()
    {
        del_.FullClear();
        reverb_->Clear();
        warble_.Init(sr_);
        warble_.SetFreq(0.f);
        fx_amount_cur_ = 0.f;
        dly_amt_ = 0.f;
        reverb_amt_ = 0.f;
    }

    void ApplyFx(float* l, float* r, size_t size)
    {
        if(fx_bypassed_)
            return; // all FX off, amounts preserved
        const float amount = fx_amount_[fx_page_];
        if(amount <= .001f && fx_amount_cur_ <= .001f)
            return; // bypassed, nothing to do

        daisysp::fonepole(fx_amount_cur_, amount, .002f);

        if(fx_page_ == 0)
        {
            // Echo: delay + reverb. Delay time fixed ~0.375 s.
            daisysp::fonepole(dly_amt_, fx_amount_cur_, .002f);
            daisysp::fonepole(reverb_amt_, fx_amount_cur_, .002f);
            reverb_->SetAmount(reverb_amt_ * reverb_amt_ * .5f);
            reverb_->SetTime(.6f);
            for(size_t i = 0; i < size; i++)
            {
                const float fb = dly_amt_ * .6f;
                const InterpolatedDelayLine::AudioSample d = del_.Read();
                const float dl = s162f(d.l), dr = s162f(d.r);
                const float mono = (l[i] + r[i]) * .5f;
                const float din = mono + dr * fb;
                const InterpolatedDelayLine::AudioSample w = {
                    (int16_t)f2s16(daisysp::fclamp(din, -1.f, 1.f)),
                    (int16_t)f2s16(daisysp::fclamp(dl, -1.f, 1.f))};
                del_.Write(w);
                const float wet = dly_amt_ * .5f;
                l[i] = l[i] * (1.f - wet * .5f) + dl * wet;
                r[i] = r[i] * (1.f - wet * .5f) + dr * wet;
                reverb_->Process(&l[i], &r[i]);
            }
        }
        else if(fx_page_ == 1)
        {
            // Lo-fi: saturation + bit crush.
            const float drive = 1.f + fx_amount_cur_ * 12.f;
            const float bits = 16.f - fx_amount_cur_ * 10.f; // -> 6 bits at max
            const float q = powf(2.f, bits);
            const float comp = 1.f - fx_amount_cur_ * .3f;
            for(size_t i = 0; i < size; i++)
            {
                float sl = daisysp::SoftClip(l[i] * drive);
                float sr = daisysp::SoftClip(r[i] * drive);
                sl = roundf(sl * q) / q;
                sr = roundf(sr * q) / q;
                l[i] = sl * comp;
                r[i] = sr * comp;
            }
        }
        else if(fx_page_ == 2)
        {
            // Filter: DJ filter, 0 = dark low-pass, .5 = open, 1 = bright high-pass.
            filter_.SetControl(fx_amount_cur_);
            filter_.SetRes(.35f);
            for(size_t i = 0; i < size; i++)
                filter_.Process(l[i], r[i], &l[i], &r[i]);
        }
        else
        {
            // Warble: wobbly pitch / chorus (TAPE's menu-only effect,
            // promoted to a 4th magic page). Amount = how often + how deep.
            warble_.SetFreq(fx_amount_cur_);
            for(size_t i = 0; i < size; i++)
                warble_.Process(l[i], r[i], &l[i], &r[i]);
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
    bool ParseWavHeader(FIL* f, uint32_t* data_bytes)
    {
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
            else
            {
                // Skip unknown chunk (chunks are word-aligned).
                const uint32_t skip = size + (size & 1);
                f_lseek(f, f_tell(f) + skip);
            }
        }
        return have_fmt && have_data;
    }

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

    // ---- slot metadata file (kid_meta.bin) — packed, on-disk layout -----------
    // Version 1: source, sound boundaries, trims, waveform peaks (no pitch).
    // Version 2: the same fields, plus has_pitch / pitch_freq / pitch_cents
    // appended per slot (YIN). A v1 file loads fine — its slots get
    // has_pitch=false. SaveSlotMeta always writes version 2.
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
    KidBuffer loop_;
    KidBuffer snap_;
    KidStreamChannel streams_[kKidMaxStreams];
    KidSlotMeta slot_meta_[kKidNumSlots];
    KidSlotMeta temp_meta_;

    KidVoice voices_[kKidMaxPoly];
    daisy::FIFO<KidKeyRequest, 32> request_fifo;

    daisysp::Reverb* reverb_ = nullptr;
    chompi::InterpolatedDelayLine del_;
    DjFilter filter_;
    chompi::Warble warble_;
    daisysp::DcBlock dcblock_mic_;
    daisysp::DcBlock dcblock_line_l_;
    daisysp::DcBlock dcblock_line_r_;
    chompi::Limiter lim_l_, lim_r_;

    // Knob / param state (main loop writes, ISR reads)
    float speed_ = 1.f; bool reverse_ = false;
    float tempo_bpm_ = kKidTempoDefBpm;
    float loop_tempo_bpm_ = kKidTempoDefBpm;
    int   fx_page_ = 0;
    float fx_amount_[4] = {0.f, 0.f, 0.f, 0.f};
    bool  fx_bypassed_ = false;
    float loop_speed_ = 1.f; bool loop_reverse_ = false;
    float master_vol_ = .7f, master_vol_target_ = .7f;
    float loop_vol_ = .8f, loop_vol_target_ = .8f;
    int   selected_slot_ = 0;
    bool  per_key_mode_ = false;
    bool  temp_waiting_ = false;

    // FX slew state (ISR only)
    float fx_amount_cur_ = 0.f;
    float dly_amt_ = 0.f, reverb_amt_ = 0.f;

    // Recording (ISR writes temp_/loop_ lengths; main loop reads flags)
    bool recording_ = false;
    KidRecordSource record_source_ = KidRecordSource::MIC;
    float rec_env_ = 1.f, rec_env_target_ = 1.f;
    bool auto_trim_pending_ = false;

    // Looper (ISR reads/writes loop_ + loop_pos_; main loop sets state)
    KidLoopState loop_state_ = KidLoopState::EMPTY;
    float loop_pos_ = 0.f;
    size_t loop_start_frame_ = 0, loop_end_frame_ = 0;
    int loop_start_beat_ = 0, loop_end_beat_ = 0;
    size_t snap_win_start_ = 0, snap_win_end_ = 0;
    int snap_start_beat_ = 0, snap_end_beat_ = 0;
    uint32_t record_start_ms_ = 0; // first-note anchor for the metronome + snap grid
    bool close_pending_ = false;
    size_t close_target_frames_ = 0;
    float loop_wave_peaks_[kKidWaveSlices] = {0.f};

    // Auto-trim scratch (main loop only; max temp blocks = 7 s / 5 ms = 1400)
    float trim_peaks_[1400] = {0.f};
    float trim_sorted_[1400] = {0.f};

    // YIN scratch (main loop only; RunPitchDetect). The window is one
    // 2048-sample mono window; the CMND buffer holds the difference
    // function (tau_max + 1 entries), converted in place to CMND.
    float yin_win_[kYinWindow] = {0.f};
    float yin_cmnd_[kYinCmndSize] = {0.f};

    // Slot loading state machine (main loop only)
    int    load_slot_ = 0;
    bool   load_open_ = false;
    size_t load_frames_read_ = 0;
    uint32_t load_data_bytes_ = 0;
    FIL    load_file_;

    // Store state machine (main loop only)
    bool      store_active_ = false;
    StoreKind store_kind_ = StoreKind::NONE;
    int       store_slot_ = 0;
    const KidBuffer* store_src_ = nullptr;
    size_t    store_src_offset_ = 0;
    size_t    store_frames_written_ = 0;
    size_t    store_total_frames_ = 0;
    char      store_final_name_[16] = {0};
    FIL       store_file_;
};

} // namespace chompi
