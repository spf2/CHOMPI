/** @file KidEngine.h
 *  @brief KID firmware audio engine — minimal sampler + looper + recorder.
 *
 *  One sound at a time, played chromatically across the 25 keys:
 *   - 14 RAM slots (one per white key), loaded from kid_01..kid_14.wav at boot,
 *     written back to SD only on an explicit store. Empty slot = sine wave.
 *   - A temp record buffer (hold CHOMPI): mic, or the master output when a
 *     loop is playing (automatic resample). Immediately playable.
 *   - A one-button looper with snapshot undo (copy loop -> backup before each
 *     overdub; undo restores the backup).
 *   - FX knob (knob 4) with 3 pages: echo (delay+reverb), lo-fi, filter.
 *     FX is applied to the master mix (live keys + loop) — what he hears is
 *     what the loop records.
 *
 *  Threading: the audio ISR calls Prepare() then Process(). The main loop
 *  (KidPage / chompi_main) calls the setters and the file state machines
 *  (BeginSlotLoad/PollSlotLoad, BeginStore/PollStore). Voice start/stop goes
 *  through a request FIFO (main loop pushes, ISR pops) so the ISR never
 *  touches a voice while the main loop is editing it. Knob/param changes are
 *  plain float writes (single-word, atomic on Cortex-M7). Slot buffers are
 *  only written by the main loop; the ISR reads slot->length_frames
 *  (volatile) and goes silent if it is 0, so a store/load can never tear a
 *  voice — at worst one block of silence.
 *
 *  Volume cap: master gain is capped at kKidMasterGainCap (0.7) in firmware.
 *  With the headphone output gain of 0.2, the loudest possible headphone
 *  signal is 0.14 of full scale (~-17 dBFS) — comfortable, not painful,
 *  even with the volume knob all the way up. A limiter sits on the final
 *  output as a second safety net.
 */
#pragma once
#include "daisy.h"
#include "daisysp.h"
#include "fatfs.h"
#include "reverb.h"
#include "InterpolatedDelayLine.h"
#include "DJFilter.h"
#include "limiter.h"

namespace chompi
{

// ---- fixed config ---------------------------------------------------------
static constexpr float  kKidSampleRate    = 48000.f;
static constexpr size_t kKidNumSlots      = 14;
static constexpr size_t kKidMaxRecSec     = 12; // seconds per slot / temp / loop
static constexpr size_t kKidMaxFrames     = 48000 * kKidMaxRecSec; // stereo frames
static constexpr size_t kKidMaxPoly       = 7;
static constexpr size_t kKidDelayFrames   = 48000; // 1 s stereo delay line
static constexpr size_t kKidFileChunkFrames = 16384; // 32 KB per file-I/O chunk

// Volume cap (see header comment). Knob 6 maps 0..1 -> gain 0..kKidMasterGainCap.
static constexpr float kKidMasterGainCap = 0.7f;
static constexpr float kKidHpGain        = 0.2f; // headphone out gain
static constexpr float kKidLineGain      = 0.3f; // master/line out gain
static constexpr float kKidMicGain       = 3.0f; // mic preamp gain for recording
static constexpr float kKidMicMonitor    = 0.25f; // mic level in headphones while recording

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

// ---- one voice -------------------------------------------------------------
struct KidVoice
{
    bool active = false;
    int  key = -1; // SwId of the key playing this voice
    const KidBuffer* src = nullptr;
    bool sine = false;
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
    KidKeyRequest() {}
    KidKeyRequest(Type t, int k, int n) : type_(t), key_(k), midi_note_(n) {}
};

enum class KidLoopState { EMPTY, RECORDING, PLAYING, PAUSED, OVERDUBBING };

class KidEngine
{
public:
    KidEngine() {}
    ~KidEngine() {}

    void Init(float samplerate,
              daisysp::Reverb* reverb,
              chompi::InterpolatedDelayLine::AudioSample* del_mem,
              int16_t* slot_mem, // kKidNumSlots * kKidMaxFrames * 2 int16
              int16_t* temp_mem,
              int16_t* loop_mem,
              int16_t* snap_mem)
    {
        sr_ = samplerate;

        for(size_t s = 0; s < kKidNumSlots; s++)
            slots_[s].Init(&slot_mem[s * kKidMaxFrames * 2], kKidMaxFrames);
        temp_.Init(temp_mem, kKidMaxFrames);
        loop_.Init(loop_mem, kKidMaxFrames);
        snap_.Init(snap_mem, kKidMaxFrames);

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

        dcblock_mic_.Init(samplerate);

        lim_l_.Init();
        lim_r_.Init();

        // defaults (knobs at boot)
        speed_ = 1.f; reverse_ = false;
        start_trim_ = 0.f; end_trim_ = 0.f;
        fx_page_ = 0;
        fx_amount_[0] = fx_amount_[1] = fx_amount_[2] = 0.f;
        fx_amount_cur_ = 0.f;
        loop_speed_ = 1.f; loop_reverse_ = false;
        master_vol_ = .7f; master_vol_target_ = .7f;
        loop_vol_ = .8f; loop_vol_target_ = .8f;
        selected_slot_ = 0;
        temp_waiting_ = false;
        recording_ = false; record_from_output_ = false;
        loop_state_ = KidLoopState::EMPTY;
        loop_pos_ = 0.f;
        rec_env_ = rec_env_target_ = 1.f;

        for(size_t i = 0; i < kKidMaxPoly; i++)
        {
            voices_[i].active = false;
            voices_[i].key = -1;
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
    inline void SetStartTrim(float v) { start_trim_ = daisysp::fclamp(v, 0.f, .9f); }
    inline void SetEndTrim(float v)   { end_trim_ = daisysp::fclamp(v, 0.f, .9f); }
    inline void SetFxPage(int p)      { fx_page_ = p % 3; ClearFxTails(); }
    inline int  GetFxPage() const    { return fx_page_; }
    inline void SetFxAmount(int page, float v)
    {
        fx_amount_[page % 3] = daisysp::fclamp(v, 0.f, 1.f);
    }
    inline void SetMasterVol(float v) { master_vol_target_ = daisysp::fclamp(v, 0.f, 1.f) * kKidMasterGainCap; }
    inline void SetLoopVol(float v)   { loop_vol_target_ = daisysp::fclamp(v, 0.f, 1.f); }

    // ---- slots ---------------------------------------------------------------
    inline int  GetSelectedSlot() const { return selected_slot_; }
    inline bool SlotHasRecording(int s) const
    {
        return s >= 0 && s < (int)kKidNumSlots && !slots_[s].Empty();
    }
    inline bool TempWaiting() const { return temp_waiting_; }

    // Select a slot for playback. Discards a waiting temp recording (per brief).
    void SelectSlot(int slot)
    {
        if(slot < 0 || slot >= (int)kKidNumSlots) return;
        selected_slot_ = slot;
        temp_waiting_ = false;
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::STOP_ALL, -1, 0));
    }

    // The buffer the keys currently play: temp if one is waiting, else the
    // selected slot (nullptr = empty -> sine).
    const KidBuffer* GetCurrentSource() const
    {
        if(temp_waiting_ && !temp_.Empty())
            return &temp_;
        const KidBuffer& s = slots_[selected_slot_];
        return s.Empty() ? nullptr : &s;
    }

    // ---- note input (via FIFO; KidPage pushes, Prepare() pops in the ISR) ---
    void QueueNoteOn(int key, int midi_note)
    {
        request_fifo.PushBack(KidKeyRequest(KidKeyRequest::Type::START, key, midi_note));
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
                StartVoice(req.key_, req.midi_note_);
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
    inline bool RecordingFromOutput() const { return record_from_output_; }

    // from_output: true = record the master output (a loop is playing),
    // false = record the mic.
    void StartTempRecord(bool from_output)
    {
        temp_.Clear();
        record_from_output_ = from_output;
        rec_env_target_ = 0.f; // fade in, avoids a click at the start
        rec_env_ = 0.f;
        recording_ = true;
    }
    void StopTempRecord()
    {
        recording_ = false;
        temp_waiting_ = temp_.Length() > 0;
        rec_env_target_ = 1.f;
    }

    // ---- looper ---------------------------------------------------------------
    inline KidLoopState GetLoopState() const { return loop_state_; }
    inline bool IsLoopEmpty() const    { return loop_state_ == KidLoopState::EMPTY; }
    inline bool IsLoopPlaying() const  { return loop_state_ == KidLoopState::PLAYING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline bool IsLoopRecording() const{ return loop_state_ == KidLoopState::RECORDING || loop_state_ == KidLoopState::OVERDUBBING; }
    inline float GetLoopPosition() const
    {
        const size_t len = loop_.Length();
        if(len == 0) return 0.f;
        float p = loop_pos_ / (float)len;
        return daisysp::fclamp(p, 0.f, 1.f);
    }

    void StartLoopRecord()
    {
        loop_.Clear();
        loop_pos_ = 0.f;
        loop_state_ = KidLoopState::RECORDING;
    }
    void StopLoopRecord()
    {
        if(loop_state_ != KidLoopState::RECORDING) return;
        loop_state_ = KidLoopState::PLAYING;
        loop_pos_ = 0.f;
    }
    // Snapshot the loop, then start overdubbing (recording on top of playback).
    void StartOverdub()
    {
        if(loop_.Empty()) return;
        std::copy(&loop_.mem[0], &loop_.mem[loop_.Length() * 2], &snap_.mem[0]);
        snap_.length_frames = loop_.Length();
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
        if(loop_state_ == KidLoopState::RECORDING)
        {
            StopLoopRecord();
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
    void LoopJumpToStart() { loop_pos_ = 0.f; }
    // Undo: restore the pre-overdub snapshot. Playback pauses for the copy
    // (a few ms) and resumes if it was playing.
    void UndoOverdub()
    {
        if(snap_.Empty()) return;
        const bool was_playing = IsLoopPlaying();
        loop_state_ = KidLoopState::PAUSED;
        std::copy(&snap_.mem[0], &snap_.mem[snap_.Length() * 2], &loop_.mem[0]);
        loop_.length_frames = snap_.Length();
        snap_.Clear();
        if(loop_pos_ >= (float)loop_.Length())
            loop_pos_ = 0.f;
        if(was_playing)
            loop_state_ = KidLoopState::PLAYING;
    }
    void ClearLoop()
    {
        loop_state_ = KidLoopState::EMPTY;
        loop_.Clear();
        snap_.Clear();
        loop_pos_ = 0.f;
    }

    // ---- slot file I/O (main loop only; chunked so the UI stays alive) ------
    // Load kid_01..kid_14.wav into RAM. Call once at boot, then PollSlotLoad()
    // each main-loop iteration until it returns true.
    void BeginSlotLoad()
    {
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

        if(!load_open_)
        {
            char name[16];
            snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(load_slot_ + 1));
            if(f_open(&load_file_, name, FA_READ) != FR_OK)
            {
                // No file -> empty slot (sine). Move on.
                slot.Clear();
                load_slot_++;
                return false;
            }
            // Parse the WAV header (chunk-walking; tolerates extra chunks).
            if(!ParseWavHeader(&load_file_, &load_data_bytes_))
            {
                f_close(&load_file_);
                slot.Clear();
                load_slot_++;
                return false;
            }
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
        else if(IsLoopRecording())
            return false; // mid-record: do nothing, never clear by accident
        else
            store_kind_ = StoreKind::CLEAR;

        KidBuffer& dst = slots_[slot];

        if(store_kind_ == StoreKind::CLEAR)
        {
            // Stop any voice on this slot, empty it, delete its file.
            StopAllVoices();
            dst.Clear();
            char name[16];
            snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(slot + 1));
            f_unlink(name);
            if(selected_slot_ == slot)
                temp_waiting_ = false;
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            return true;
        }

        const KidBuffer* src = (store_kind_ == StoreKind::TEMP) ? &temp_ : &loop_;
        StopAllVoices();
        dst.Clear(); // ISR voices go silent while we copy
        const size_t frames = src->Length();
        std::copy(&src->mem[0], &src->mem[frames * 2], &dst.mem[0]);
        dst.length_frames = frames;
        if(store_kind_ == StoreKind::TEMP)
            temp_waiting_ = false; // stored now; the slot is the sound

        // Write the WAV in the background (tmp file, then rename, so a power
        // cut mid-write can never corrupt the previous good file).
        char tmp[16], name[16];
        snprintf(tmp, sizeof(tmp), "kid_%02d.tmp", (int)(uint8_t)(slot + 1));
        snprintf(name, sizeof(name), "kid_%02d.wav", (int)(uint8_t)(slot + 1));
        strcpy(store_final_name_, name);
        if(f_open(&store_file_, tmp, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
        {
            // RAM copy already done; the slot plays fine, it just won't
            // survive a power cycle. Nothing else to do.
            store_kind_ = StoreKind::NONE;
            store_active_ = false;
            return true;
        }
        WriteWavHeader(&store_file_, frames);
        store_frames_written_ = 0;
        store_total_frames_ = frames;
        store_active_ = true;
        return true;
    }
    // Writes the next chunk of the pending store. Returns true when done
    // (or when no store is pending).
    bool PollStore()
    {
        if(!store_active_)
            return true;

        KidBuffer& dst = slots_[store_slot_];
        const size_t left = store_total_frames_ - store_frames_written_;
        size_t want = left < kKidFileChunkFrames ? left : kKidFileChunkFrames;
        if(want > 0)
        {
            UINT bw = 0;
            f_write(&store_file_, &dst.mem[store_frames_written_ * 2],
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
            return true;
        }
        return false;
    }
    inline bool StorePending() const { return store_active_; }

    // ---- the audio callback ---------------------------------------------------
    // Signal flow (per block):
    //   voices -> mix (dry) ; loop playback -> loopmix (dry, overdub writes
    //   old*0.9 + mix*0.8 at the same position) ; loop first-record writes mix
    //   master = mix + loopmix * loop_vol ; FX on master ; temp record takes
    //   the post-FX master (resample) or the mic ; final gain (capped) +
    //   limiter -> headphone + line out.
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
                voice.active = false;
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
                    while(wpos >= (float)len) wpos -= (float)len;
                    while(wpos < 0.f) wpos += (float)len;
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
                    StopLoopRecord(); // full: stop and play what we have
                    break;
                }
                const size_t w = loop_.Length();
                loop_.mem[w * 2] = f2s16(daisysp::fclamp(mix_l[i], -1.f, 1.f));
                loop_.mem[w * 2 + 1] = f2s16(daisysp::fclamp(mix_r[i], -1.f, 1.f));
                loop_.length_frames = w + 1;
            }
        }

        // --- master = dry mix + loop, then FX on the master ---
        for(size_t i = 0; i < size; i++)
        {
            mix_l[i] += loop_l[i];
            mix_r[i] += loop_r[i];
        }
        ApplyFx(mix_l, mix_r, size);

        // --- temp recording: the post-FX master (resample), or the mic ---
        if(recording_)
        {
            daisysp::fonepole(rec_env_, rec_env_target_, .001f);
            for(size_t i = 0; i < size; i++)
            {
                if(temp_.Length() >= temp_.capacity_frames)
                {
                    recording_ = false;
                    temp_waiting_ = temp_.Length() > 0;
                    break;
                }
                int16_t l, r;
                if(record_from_output_)
                {
                    l = f2s16(daisysp::fclamp(mix_l[i] * rec_env_, -1.f, 1.f));
                    r = f2s16(daisysp::fclamp(mix_r[i] * rec_env_, -1.f, 1.f));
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

        // Mic monitor into the headphones only, while recording from mic.
        // (Never into the mix/loop — the mic is not in the output path.)
        if(recording_ && !record_from_output_)
        {
            for(size_t i = 0; i < size; i++)
            {
                const float mic = dcblock_mic_.Process(in[0][i] * kKidMicGain);
                out[0][i] += mic * kKidMicMonitor * master_vol_;
                out[1][i] += mic * kKidMicMonitor * master_vol_;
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

        const KidBuffer* src = voice.src;
        if(src == nullptr || src->Empty())
        {
            *l = *r = 0.f;
            return;
        }

        const size_t len = src->Length();
        const float start = voice.start_frame;
        const float end = voice.end_frame;
        if(end <= start || len == 0)
        {
            *l = *r = 0.f;
            return;
        }

        // Loop while the key is held (pos wraps inside [start, end]).
        if(voice.speed >= 0.f)
        {
            if(voice.pos >= end)
                voice.pos = start + (voice.pos - end);
            if(voice.pos < start)
                voice.pos = start;
        }
        else
        {
            if(voice.pos <= start)
                voice.pos = end - (start - voice.pos);
            if(voice.pos > end)
                voice.pos = end;
        }

        const float fpos = daisysp::fclamp(voice.pos, 0.f, (float)(len - 1));
        const size_t ipos = (size_t)fpos;
        const size_t inext = (ipos + 1 < len) ? ipos + 1 : ipos;
        const float frac = fpos - (float)ipos;
        *l = ((float)src->mem[ipos * 2] * (1.f - frac)
            + (float)src->mem[inext * 2] * frac) * (1.f / 32768.f);
        *r = ((float)src->mem[ipos * 2 + 1] * (1.f - frac)
            + (float)src->mem[inext * 2 + 1] * frac) * (1.f / 32768.f);
        voice.pos += voice.speed;
    }

    void StartVoice(int key, int midi_note)
    {
        // Same key already playing? Retrigger it.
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

        KidVoice& voice = voices_[free_idx];
        const KidBuffer* src = GetCurrentSource();
        const float ratio = powf(2.f, (float)(midi_note - 60) / 12.f);
        const float knob_speed = reverse_ ? -speed_ : speed_; // signed knob speed

        voice.key = key;
        voice.src = src;
        voice.sine = (src == nullptr);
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
            // Sample pitch = knob speed x semitone ratio (varispeed).
            voice.speed = knob_speed * ratio;
            const size_t len = src->Length();
            voice.start_frame = start_trim_ * (float)len * .5f;
            voice.end_frame = (float)len - end_trim_ * (float)len * .5f;
            if(voice.end_frame <= voice.start_frame)
                voice.end_frame = (float)len;
            voice.pos = (voice.speed >= 0.f) ? voice.start_frame : voice.end_frame;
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
        if(len == 0)
        {
            *l = *r = 0.f;
            return;
        }
        if(spd >= 0.f)
        {
            if(loop_pos_ >= (float)len) loop_pos_ -= (float)len;
            if(loop_pos_ < 0.f) loop_pos_ = 0.f;
        }
        else
        {
            if(loop_pos_ < 0.f) loop_pos_ += (float)len;
            if(loop_pos_ >= (float)len) loop_pos_ = (float)len - 1.f;
        }
        const float fpos = daisysp::fclamp(loop_pos_, 0.f, (float)(len - 1));
        const size_t ipos = (size_t)fpos;
        const size_t inext = (ipos + 1 < len) ? ipos + 1 : 0;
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
        fx_amount_cur_ = 0.f;
        dly_amt_ = 0.f;
        reverb_amt_ = 0.f;
    }

    void ApplyFx(float* l, float* r, size_t size)
    {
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
        else
        {
            // Filter: DJ filter, 0 = dark low-pass, .5 = open, 1 = bright high-pass.
            filter_.SetControl(fx_amount_cur_);
            filter_.SetRes(.35f);
            for(size_t i = 0; i < size; i++)
                filter_.Process(l[i], r[i], &l[i], &r[i]);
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

    // ---- members ------------------------------------------------------------------
    float sr_ = 48000.f;

    KidBuffer slots_[kKidNumSlots];
    KidBuffer temp_;
    KidBuffer loop_;
    KidBuffer snap_;

    KidVoice voices_[kKidMaxPoly];
    daisy::FIFO<KidKeyRequest, 32> request_fifo;

    daisysp::Reverb* reverb_ = nullptr;
    chompi::InterpolatedDelayLine del_;
    DjFilter filter_;
    daisysp::DcBlock dcblock_mic_;
    chompi::Limiter lim_l_, lim_r_;

    // Knob / param state (main loop writes, ISR reads)
    float speed_ = 1.f; bool reverse_ = false;
    float start_trim_ = 0.f, end_trim_ = 0.f;
    int   fx_page_ = 0;
    float fx_amount_[3] = {0.f, 0.f, 0.f};
    float loop_speed_ = 1.f; bool loop_reverse_ = false;
    float master_vol_ = .7f, master_vol_target_ = .7f;
    float loop_vol_ = .8f, loop_vol_target_ = .8f;
    int   selected_slot_ = 0;
    bool  temp_waiting_ = false;

    // FX slew state (ISR only)
    float fx_amount_cur_ = 0.f;
    float dly_amt_ = 0.f, reverb_amt_ = 0.f;

    // Recording (ISR writes temp_/loop_ lengths; main loop reads flags)
    bool recording_ = false;
    bool record_from_output_ = false;
    float rec_env_ = 1.f, rec_env_target_ = 1.f;

    // Looper (ISR reads/writes loop_ + loop_pos_; main loop sets state)
    KidLoopState loop_state_ = KidLoopState::EMPTY;
    float loop_pos_ = 0.f;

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
    size_t    store_frames_written_ = 0;
    size_t    store_total_frames_ = 0;
    char      store_final_name_[16] = {0};
    FIL       store_file_;
};

} // namespace chompi
