/** @file KidPage.h
 *  @brief The one and only UI page for the KID firmware.
 *
 *  No menu, no presets, no MIDI — just the gestures in the design brief:
 *    - Toggle switch flips the keyboard mode: chromatic (one slot played
 *      across the keys) vs per-key (each key plays its own slot). Both
 *      modes share the same 25 slots, one per key (black and white).
 *    - Tap CHOMPI, tap a key -> select that slot (chromatic) / arm a store.
 *    - Tap CHOMPI, hold a key ~1 s -> store (temp, else the playing loop
 *      as a mixed-down sample, else clear the slot back to sine).
 *    - Hold CHOMPI ~1 s -> record into the temp buffer. Source is
 *      automatic: a playing loop -> resample (master output); else
 *      line-in if a cable is plugged in (jack detect), else the mic.
 *      Release stops; the recording is auto-trimmed (statistical,
 *      non-destructive) the moment it stops.
 *    - Yellow loop key: tap to arm-record / close (always-extend snap) /
 *      overdub. The loop starts at the FIRST key press, not the yellow
 *      tap; closing with no notes = no loop. Hold ~2 s -> undo the last
 *      overdub (snapshot). Both play+loop held ~1 s -> clear.
 *    - Blue play key: tap to play/pause. Hold while paused -> jump to start.
 *    - Knob 1: speed/pitch normally; TEMPO while recording a loop
 *      (60-140 BPM, default 100). No push. The pitch guide lives on the
 *      piano keys (amber between notes, green on the note).
 *    - Knobs 2/3: trim — the loop (whole beats) when one is playing, the
 *      waiting temp (both modes), or the selected slot (chromatic only).
 *      The timing display (waveform + green playhead on the 15 white keys)
 *      follows the trim target.
 *    - Knob 4 FX: push cycles echo / lo-fi / filter / warble; each keeps
 *      its own amount, all stack, all default off. Long press (~1 s)
 *      bypasses all FX (amounts kept); the ring blinks while bypassed.
 *    - Knob 5 loop speed, knob 6 volume (push toggles master / loop).
 *
 *  Hold timing lives here (Draw runs at the canvas rate, ~60 Hz) because
 *  the audio engine must never block on a button. The engine does the
 *  sounding and the file I/O; this page only drives it and the LEDs.
 *
 *  Button events come from libDaisy's UiEventQueue (see ui.h):
 *  numberOfPresses == 1 is a physical PRESS, == 0 is a RELEASE.
 */
#pragma once

#include "daisy_seed.h"
#include "KidEngine.h"
#include "hardware.h"
#include "temp_led_stuff.h"

namespace chompi
{

    class KidPage : public daisy::UiPage
    {
    public:
        void Init(KidEngine* engine, Hardware* hw)
        {
            engine_ = engine;
            hw_ = hw;

            // Knob defaults (endless encoders — these are software positions).
            enc_values_[0] = .5f; // speed: centre = 1x
            enc_values_[1] = 0.f; // start trim: none
            enc_values_[2] = 0.f; // end trim: none
            enc_values_[3] = 0.f; // FX amount: dry at boot
            enc_values_[4] = .5f; // loop speed: centre = 1x
            enc_values_[5] = .7f; // volume

            tempo_pos_ = .5f; // 100 BPM (60 + .5 * 80)
            fx_page_ = 0;
            for(int p = 0; p < 4; p++)
                fx_amount_pos_[p] = 0.f;
            volume_is_loop_ = false;
            master_vol_ = .7f;
            loop_vol_ = .8f;

            // Slot -> SwId, and white-key number -> SwId (invert key_map).
            for(int i = 0; i < 25; i++)
                slot_swid_[i] = 0;
            for(int i = 0; i < 15; i++)
                white_swid_[i] = 0;
            for(int sw = 7; sw <= 31; sw++)
            {
                const int midi = key_map[sw];
                if(midi >= 48 && midi <= 72)
                    slot_swid_[midi - 48] = sw;
                if(white_key_num[sw] >= 1 && white_key_num[sw] <= 15)
                    white_swid_[white_key_num[sw] - 1] = sw;
            }

            // Toggle switch: read the initial position (true = chromatic,
            // the v1/default mode; false = per-key). The polarity is a
            // choice — the design doc doesn't specify it.
            last_toggle_state_ = hw_->GetToggleState();
            engine_->SetPerKeyMode(!last_toggle_state_);
            last_trim_target_ = TrimTarget::NONE;
            last_trim_slot_ = -1;
            prev_loop_state_ = KidLoopState::EMPTY;

            for(int k = 0; k < 6; k++)
                ApplyKnob(k);
            engine_->SetTempoBpm(60.f + tempo_pos_ * 80.f);
        }

        // ---- libDaisy UiPage ------------------------------------------------
        void Draw(const daisy::UiCanvasDescriptor& canvas) override
        {
            (void)canvas;
            now_ = daisy::System::GetNow();

            PollToggle();
            TickHolds();
            SyncTrimKnobs();
            UpdateDisplays();
            DrawLeds();
        }

        bool OnButton(uint16_t buttonID,
                      uint8_t  numberOfPresses,
                      bool     isRetriggering) override
        {
            (void)isRetriggering;
            const bool pressed = (numberOfPresses == 1); // physical press
            const bool released = (numberOfPresses == 0); // physical release
            const uint32_t now = daisy::System::GetNow();

            // ---- CHOMPI key (KEY_26) ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_26))
            {
                if(pressed)
                {
                    chompi_held_ = true;
                    chompi_press_time_ = now;
                }
                else if(released)
                {
                    chompi_held_ = false;
                    if(engine_->IsRecording())
                    {
                        // Release stops a temp recording.
                        engine_->StopTempRecord();
                    }
                    else if(now - chompi_press_time_ < kChompiHoldMs)
                    {
                        // A tap arms slot-select for the next key.
                        select_armed_until_ = now + kSelectWindowMs;
                    }
                    // A long hold that did not start a recording (e.g. the
                    // temp buffer filled first) is neither tap nor record.
                }
                return true;
            }

            // ---- piano keys (SwId 7..31) ----
            if(buttonID >= 7 && buttonID <= 31)
            {
                const uint8_t midi = key_map[buttonID];
                if(pressed)
                {
                    key_down_[buttonID] = true;
                    // Pressing a key hides the timing display (it lights
                    // the very keys you're playing on).
                    if(timing_on_)
                        StartTimingFade();
                    // A key press while select is armed starts a store-hold
                    // timer (release < 1 s = select, hold >= 1 s = store).
                    // The note still sounds while he holds it. Any key
                    // (white or black) is a slot now.
                    if(now < select_armed_until_)
                    {
                        store_pending_ = true;
                        store_key_ = (int)buttonID;
                        store_slot_ = (int)midi - 48;
                        store_key_time_ = now;
                        select_armed_until_ = 0; // consumed
                    }
                    // Claim a stream channel for a loop-sourced slot (main
                    // loop file I/O — the ISR must never open a file).
                    int stream_ch = -1;
                    if(!engine_->TempWaiting())
                    {
                        const int slot = engine_->GetSlotForKey(midi);
                        if(engine_->GetSlotSource(slot) == KidSlotSource::LOOP)
                            stream_ch = engine_->ClaimStreamChannel(slot);
                    }
                    engine_->QueueNoteOn((int)buttonID, midi, stream_ch);
                }
                else if(released)
                {
                    key_down_[buttonID] = false;
                    engine_->QueueNoteOff((int)buttonID);
                    if(store_pending_ && store_key_ == (int)buttonID)
                    {
                        if(now - store_key_time_ < kStoreHoldMs)
                        {
                            // A tap: select the slot (chromatic only — in
                            // per-key mode there is nothing to select).
                            if(!engine_->GetPerKeyMode())
                                engine_->SelectSlot(store_slot_);
                        }
                        // A hold >= 1 s already stored in TickHolds().
                        store_pending_ = false;
                        store_key_ = -1;
                    }
                }
                return true;
            }

            // ---- play key (KEY_27, blue) ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_27))
            {
                if(pressed)
                {
                    play_held_ = true;
                    play_press_time_ = now;
                }
                else if(released)
                {
                    play_held_ = false;
                    both_clear_fired_ = false;
                    if(suppress_play_)
                    {
                        suppress_play_ = false; // this release was the clear
                    }
                    else if(now - play_press_time_ >= kPlayHoldMs
                            && engine_->GetLoopState() == KidLoopState::PAUSED)
                    {
                        engine_->LoopJumpToStart(); // hold while paused
                    }
                    else
                    {
                        engine_->ToggleLoopPlay(); // tap: play / pause
                    }
                }
                return true;
            }

            // ---- loop key (KEY_28, yellow) ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_28))
            {
                if(pressed)
                {
                    loop_held_ = true;
                    loop_press_time_ = now;
                }
                else if(released)
                {
                    loop_held_ = false;
                    both_clear_fired_ = false;
                    if(suppress_loop_)
                    {
                        suppress_loop_ = false; // this release was the clear
                    }
                    else if(now - loop_press_time_ >= kUndoHoldMs)
                    {
                        engine_->UndoOverdub(); // hold ~2 s: peel last layer
                    }
                    else
                    {
                        ToggleLoopRecord(); // tap: arm / close / overdub
                    }
                }
                return true;
            }

            // ---- knob pushes ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_3_SW))
            {
                // Knob 4 (FX) push: short press cycles the FX page;
                // long press (~1 s) toggles the FX bypass (in TickHolds).
                if(pressed)
                {
                    fx_push_held_ = true;
                    fx_push_time_ = now;
                    fx_bypass_toggled_ = false;
                }
                else if(released)
                {
                    fx_push_held_ = false;
                    if(!fx_bypass_toggled_ && now - fx_push_time_ < kFxLongPressMs)
                    {
                        fx_page_ = (fx_page_ + 1) % 4;
                        engine_->SetFxPage(fx_page_);
                        // Each page remembers its own amount: the knob
                        // follows the new page.
                        enc_values_[3] = fx_amount_pos_[fx_page_];
                    }
                }
                return true;
            }
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_6_SW))
            {
                // Knob 6 (volume) push: master <-> loop volume.
                if(pressed)
                {
                    volume_is_loop_ = !volume_is_loop_;
                    ApplyKnob(5);
                }
                return true;
            }

            // Everything else is inert: the toggle switch (polled in Draw),
            // the other knob pushes (ENC_1/2/4/5_SW), the NC positions.
            return true;
        }

        bool OnEncoderTurned(uint16_t encoderID,
                             int16_t  turns,
                             uint16_t stepsPerRevolution) override
        {
            (void)stepsPerRevolution;
            if(encoderID > 5)
                return true;
            // ui.h already scales turns (1x for the two pitch knobs, 3x for
            // the rest); .01 per increment.
            if(encoderID == 0)
            {
                // Knob 1 is contextual: tempo while recording a loop,
                // speed/pitch otherwise. Tempo has its own position so the
                // speed doesn't jump when the context changes.
                if(engine_->IsLoopRecording() || engine_->IsLoopArmed())
                {
                    tempo_pos_ = daisysp::fclamp(tempo_pos_ + (float)turns * .01f, 0.f, 1.f);
                    ApplyKnob(0);
                }
                else
                {
                    enc_values_[0] = daisysp::fclamp(
                        enc_values_[0] + (float)turns * .01f, 0.f, 1.f);
                    ApplyKnob(0);
                    // Turning the speed knob shows the pitch guide on the
                    // keys (1 s hold after the last turn, then 0.4 s fade).
                    pitch_guide_until_ = daisy::System::GetNow() + kPitchGuideHoldMs;
                }
                return true;
            }
            if(encoderID == 1 || encoderID == 2)
            {
                // Trim knobs: only if there is a trim target. Turning one
                // recalls the timing display (exactly when you'd trim).
                int slot = -1;
                if(GetTrimTarget(&slot) == TrimTarget::NONE)
                    return true;
                enc_values_[encoderID] = daisysp::fclamp(
                    enc_values_[encoderID] + (float)turns * .01f, 0.f, 1.f);
                ApplyKnob((int)encoderID);
                RecallTimingDisplay();
                return true;
            }
            enc_values_[encoderID] = daisysp::fclamp(
                enc_values_[encoderID] + (float)turns * .01f, 0.f, 1.f);
            ApplyKnob((int)encoderID);
            return true;
        }

    private:
        void ApplyKnob(int k)
        {
            switch(k)
            {
                case 0:
                    // Knob 1 is contextual: tempo while a loop is being
                    // recorded (its own position), speed otherwise.
                    if(engine_->IsLoopRecording() || engine_->IsLoopArmed())
                        engine_->SetTempoBpm(60.f + tempo_pos_ * 80.f);
                    else
                        engine_->SetSpeedKnob(enc_values_[0]);
                    break;
                case 1:
                case 2:
                {
                    // Trim knobs: loop (whole beats) > temp > selected slot.
                    int slot = -1;
                    const TrimTarget target = GetTrimTarget(&slot);
                    if(target == TrimTarget::LOOP)
                    {
                        if(k == 1)
                            engine_->SetLoopTrimStart(enc_values_[1]);
                        else
                            engine_->SetLoopTrimEnd(enc_values_[2]);
                    }
                    else if(target == TrimTarget::TEMP)
                    {
                        engine_->SetTempTrim(enc_values_[1], enc_values_[2]);
                    }
                    else if(target == TrimTarget::SLOT)
                    {
                        engine_->SetSlotTrim(slot, enc_values_[1], enc_values_[2]);
                    }
                    // NONE: the knobs do nothing.
                    break;
                }
                case 3:
                    // FX amount for the current page (each page keeps its own).
                    fx_amount_pos_[fx_page_] = enc_values_[3];
                    engine_->SetFxAmount(fx_page_, enc_values_[3]);
                    break;
                case 4: engine_->SetLoopSpeedKnob(enc_values_[4]); break;
                case 5:
                    if(volume_is_loop_)
                    {
                        loop_vol_ = enc_values_[5];
                        engine_->SetLoopVol(loop_vol_);
                    }
                    else
                    {
                        master_vol_ = enc_values_[5];
                        engine_->SetMasterVol(master_vol_);
                    }
                    break;
                default: break;
            }
        }

        void ToggleLoopRecord()
        {
            switch(engine_->GetLoopState())
            {
                case KidLoopState::EMPTY: engine_->StartLoopRecord(); break;
                case KidLoopState::ARMED: engine_->CancelLoopRecord(); break;
                case KidLoopState::RECORDING: engine_->RequestLoopClose(); break;
                case KidLoopState::PLAYING: engine_->StartOverdub(); break;
                case KidLoopState::PAUSED: engine_->StartOverdub(); break;
                case KidLoopState::OVERDUBBING: engine_->RequestLoopClose(); break;
            }
        }

        // Poll the toggle switch (it is not a UiEventQueue button).
        void PollToggle()
        {
            const bool tog = hw_->GetToggleState();
            if(tog != last_toggle_state_)
            {
                last_toggle_state_ = tog;
                engine_->SetPerKeyMode(!tog);
                // The trim target may have changed (per-key has no
                // selected slot); SyncTrimKnobs picks it up.
            }
        }

        void TickHolds()
        {
            const uint32_t now = now_;

            // ---- CHOMPI hold (~1 s) -> start a temp recording ----
            if(chompi_held_ && !engine_->IsRecording() && !engine_->IsLoopRecording()
               && !engine_->IsLoopArmed() && now - chompi_press_time_ >= kChompiHoldMs)
            {
                // Source is automatic: a playing loop -> resample (master
                // output); else line-in if a cable is plugged in
                // (jack detect); else the mic. No mode, no selector.
                KidRecordSource src = KidRecordSource::MIC;
                if(engine_->IsLoopPlaying())
                    src = KidRecordSource::RESAMPLE;
                else if(hw_->jack_detect.Read())
                    src = KidRecordSource::LINE_IN;
                engine_->StartTempRecord(src);
                select_armed_until_ = 0; // not a tap anymore
            }

            // ---- key hold (~1 s) -> store temp / loop / clear ----
            if(store_pending_ && now - store_key_time_ >= kStoreHoldMs)
            {
                if(engine_->BeginStore(store_slot_))
                {
                    store_blink_key_ = store_key_;
                    store_blink_until_ = now + kStoreBlinkMs;
                }
                store_pending_ = false;
                store_key_ = -1;
            }

            // ---- play + loop held together (~1 s) -> clear the loop ----
            if(play_held_ && loop_held_ && !both_clear_fired_)
            {
                const uint32_t both_start = play_press_time_ > loop_press_time_
                                                ? play_press_time_
                                                : loop_press_time_;
                if(now - both_start >= kBothHoldMs)
                {
                    engine_->ClearLoop();
                    both_clear_fired_ = true;
                    suppress_play_ = true;
                    suppress_loop_ = true;
                }
            }

            // ---- knob 4 long press (~1 s) -> FX bypass ----
            if(fx_push_held_ && !fx_bypass_toggled_ && now - fx_push_time_ >= kFxLongPressMs)
            {
                engine_->SetFxBypass(!engine_->GetFxBypass());
                fx_bypass_toggled_ = true;
            }
        }

        // ---- trim targets ----
        enum class TrimTarget { NONE, LOOP, TEMP, SLOT };
        TrimTarget GetTrimTarget(int* slot_out) const
        {
            *slot_out = -1;
            // The loop, when it exists and has a stable length (playing,
            // paused, or overdubbing). Not while it is being recorded.
            if(!engine_->IsLoopEmpty()
               && engine_->GetLoopState() != KidLoopState::ARMED
               && engine_->GetLoopState() != KidLoopState::RECORDING)
                return TrimTarget::LOOP;
            // The waiting temp recording (BOTH modes).
            if(engine_->TempWaiting())
                return TrimTarget::TEMP;
            // The selected slot (chromatic only).
            if(!engine_->GetPerKeyMode())
            {
                *slot_out = engine_->GetSelectedSlot();
                return TrimTarget::SLOT;
            }
            // Per-key mode, no loop, no temp: the knobs do nothing.
            return TrimTarget::NONE;
        }

        // Keep the trim knobs on the current target's values when the
        // target changes (so the knob position matches what it trims).
        void SyncTrimKnobs()
        {
            int slot = -1;
            const TrimTarget target = GetTrimTarget(&slot);
            if(target != last_trim_target_ || slot != last_trim_slot_)
            {
                last_trim_target_ = target;
                last_trim_slot_ = slot;
                switch(target)
                {
                    case TrimTarget::LOOP:
                        enc_values_[1] = engine_->GetLoopTrimStartFrac();
                        enc_values_[2] = engine_->GetLoopTrimEndFrac();
                        break;
                    case TrimTarget::TEMP:
                        enc_values_[1] = engine_->GetTempTrimStart();
                        enc_values_[2] = engine_->GetTempTrimEnd();
                        break;
                    case TrimTarget::SLOT:
                        enc_values_[1] = engine_->GetSlotTrimStart(slot);
                        enc_values_[2] = engine_->GetSlotTrimEnd(slot);
                        break;
                    case TrimTarget::NONE: break; // leave the positions
                }
            }
            else if(target == TrimTarget::TEMP)
            {
                // A fresh temp recording (or its auto-trim) can move the
                // trims without changing the target.
                const float ts = engine_->GetTempTrimStart();
                const float te = engine_->GetTempTrimEnd();
                if(fabsf(ts - enc_values_[1]) > 0.005f
                   || fabsf(te - enc_values_[2]) > 0.005f)
                {
                    enc_values_[1] = ts;
                    enc_values_[2] = te;
                }
            }
        }

        // ---- timing display (waveform + playhead, white keys only) ----
        void ShowTimingDisplay(bool persistent)
        {
            int slot = -1;
            const TrimTarget target = GetTrimTarget(&slot);
            if(target == TrimTarget::NONE)
                return;
            timing_target_ = (target == TrimTarget::LOOP)
                                 ? KidEngine::DisplayTarget::LOOP
                                 : (target == TrimTarget::TEMP)
                                       ? KidEngine::DisplayTarget::TEMP
                                       : KidEngine::DisplayTarget::SLOT;
            timing_slot_ = slot;
            timing_on_ = true;
            timing_persistent_ = persistent;
            timing_on_time_ = now_;
            timing_fading_ = false;
            RefreshTimingPeaks();
        }

        void RefreshTimingPeaks()
        {
            engine_->GetWaveformPeaks(timing_target_, timing_slot_, timing_peaks_);
        }

        // Turning a trim knob recalls the display (exactly when you trim).
        void RecallTimingDisplay()
        {
            const KidLoopState ls = engine_->GetLoopState();
            if(ls == KidLoopState::PAUSED)
                ShowTimingDisplay(true); // persistent while paused
            else if(ls == KidLoopState::PLAYING || ls == KidLoopState::OVERDUBBING)
                ShowTimingDisplay(false); // one cycle, then fade
            else
                ShowTimingDisplay(true); // a static sample: persistent
        }

        void StartTimingFade()
        {
            if(timing_on_ && !timing_fading_)
            {
                timing_fading_ = true;
                timing_fade_start_ = now_;
            }
        }

        void HideTimingDisplay()
        {
            timing_on_ = false;
            timing_fading_ = false;
        }

        // Loop-state transitions drive the display; the auto-fade runs here.
        void UpdateDisplays()
        {
            const KidLoopState ls = engine_->GetLoopState();
            if(ls != prev_loop_state_)
            {
                if(prev_loop_state_ == KidLoopState::RECORDING && ls == KidLoopState::PLAYING)
                    ShowTimingDisplay(false); // loop closed: one cycle
                else if(prev_loop_state_ == KidLoopState::OVERDUBBING && ls == KidLoopState::PLAYING)
                    ShowTimingDisplay(false); // overdub closed: one cycle
                else if(prev_loop_state_ == KidLoopState::PLAYING && ls == KidLoopState::PAUSED)
                    ShowTimingDisplay(true); // paused: persistent
                else if(prev_loop_state_ == KidLoopState::PAUSED && ls == KidLoopState::PLAYING)
                    HideTimingDisplay(); // play resumes: clean keyboard
                else if(ls == KidLoopState::EMPTY)
                    HideTimingDisplay(); // loop cleared
                prev_loop_state_ = ls;
            }

            // Auto-fade: in cycle mode the display stays up for ONE full
            // loop cycle, then a 1 s hold and a 0.4 s fade (the pitch-guide
            // pattern). Persistent (paused) never fades on its own.
            timing_brightness_ = 0.f;
            if(timing_on_)
            {
                if(timing_fading_)
                {
                    const uint32_t el = now_ - timing_fade_start_;
                    if(el >= kDisplayFadeMs)
                    {
                        timing_on_ = false;
                        timing_fading_ = false;
                    }
                    else
                        timing_brightness_ = 1.f - (float)el / kDisplayFadeMs;
                }
                else if(!timing_persistent_ && engine_->IsLoopPlaying())
                {
                    const uint32_t cycle_ms = engine_->GetLoopWindowFrames() / 48;
                    if(now_ - timing_on_time_ >= cycle_ms + kPitchGuideHoldMs)
                        StartTimingFade();
                    else
                        timing_brightness_ = 1.f;
                }
                else
                {
                    timing_brightness_ = 1.f;
                }
            }
        }

        // ---- pitch guide (YIN) ----
        // Lights the key matching the TRUE pitch: the current sound's
        // detected pitch (YIN), shifted by knob 1. When the sample is
        // flat, the guide reflects it — the lit note accounts for the
        // flatness, so the key lights green only when the sounded pitch
        // is actually on a semitone. Between notes the two adjacent keys
        // light AMBER, the closer one brighter; on the note, just one
        // key, GREEN. No confident pitch -> neutral: nothing lights (do
        // not guess). An empty slot (sine) counts as middle C — the sine
        // is exactly in tune, so the knob-ratio form is exact there.
        void DrawPitchGuide()
        {
            const uint32_t now = now_;
            if(now >= pitch_guide_until_ + kPitchGuideFadeMs)
                return;
            float bright = 1.f;
            if(now >= pitch_guide_until_)
                bright = 1.f - (float)(now - pitch_guide_until_) / kPitchGuideFadeMs;

            // Base pitch of the current sound (detected pitch, or middle
            // C for a sine). No confident pitch -> neutral, show nothing.
            float base_midi = 60.f;
            if(!engine_->GetGuideBaseMidi(&base_midi))
                return;

            // The sounded pitch: the sample's true pitch, shifted by the
            // knob. Reverse doesn't change the pitch, so the sign is
            // irrelevant. No clamp to the keyboard range: the pitch class
            // (mod 12) is what lights, so any octave works.
            const float mag = engine_->GetSpeedMagnitude();
            const float f = base_midi + 12.f * log2f(mag);
            const float nearest = roundf(f);
            const float dist = fabsf(f - nearest);
            if(dist <= 0.25f)
            {
                // On the note: one pitch class, GREEN, all octaves.
                const int pc = ((int)nearest % 12 + 12) % 12;
                LightPitchClass(pc, 0.f, bright, 0.3f * bright);
            }
            else
            {
                const int lo = (int)floorf(f);
                const int hi = lo + 1;
                const int lo_pc = ((lo % 12) + 12) % 12;
                const int hi_pc = ((hi % 12) + 12) % 12;
                const float frac = f - (float)lo;
                const float lo_b = bright * (1.f - frac);
                const float hi_b = bright * frac;
                LightPitchClass(lo_pc, lo_b, lo_b * .65f, 0.f); // amber
                LightPitchClass(hi_pc, hi_b, hi_b * .65f, 0.f); // amber
            }
        }

        void LightPitchClass(int pc, float r, float g, float b)
        {
            for(int sw = 7; sw <= 31; sw++)
            {
                const int midi = key_map[sw];
                if(midi < 48 || midi > 72)
                    continue;
                const int this_pc = ((midi - 48) % 12 + 12) % 12;
                if(this_pc == pc)
                    SetSmtLedFloat(led_map[sw], r, g, b);
            }
        }

        // ---- LEDs ------------------------------------------------------------
        static void Lerp3(float t,
                          const float* a,
                          const float* b,
                          float* r,
                          float* g,
                          float* bl)
        {
            *r = a[0] + (b[0] - a[0]) * t;
            *g = a[1] + (b[1] - a[1]) * t;
            *bl = a[2] + (b[2] - a[2]) * t;
        }

        // Speed-knob colour: blue (slow) -> green (centre, 1x) -> red (fast);
        // far left (reverse) is purple. Knob 1's ring keeps this — no change.
        static void SpeedColor(float v, float* r, float* g, float* b)
        {
            static const float blue[3] = {0.f, .4f, 1.f};
            static const float green[3] = {0.f, 1.f, .3f};
            static const float red[3] = {1.f, .25f, 0.f};
            static const float purple[3] = {.7f, 0.f, 1.f};
            if(v < .08f)
            {
                *r = purple[0];
                *g = purple[1];
                *b = purple[2];
            }
            else if(v < .5f)
            {
                Lerp3((v - .08f) / .42f, blue, green, r, g, b);
            }
            else
            {
                Lerp3((v - .5f) / .5f, green, red, r, g, b);
            }
        }

        // FX-knob colour: the page sets the hue family, the amount the
        // brightness. Page 0 echo teal->blue, 1 lo-fi yellow->orange->red,
        // 2 filter purple->pink->white, 3 warble dark green->bright green.
        static void FxColor(int page, float amt, float* r, float* g, float* b)
        {
            static const float teal[3] = {0.f, 1.f, .8f};
            static const float blue[3] = {0.f, .4f, 1.f};
            static const float yellow[3] = {1.f, .9f, 0.f};
            static const float orange[3] = {1.f, .5f, 0.f};
            static const float red[3] = {1.f, .1f, 0.f};
            static const float purple[3] = {.7f, 0.f, 1.f};
            static const float pink[3] = {1.f, .4f, .8f};
            static const float white[3] = {1.f, 1.f, 1.f};
            static const float dark_green[3] = {0.f, .3f, .1f};
            static const float bright_green[3] = {0.f, 1.f, .3f};
            if(page == 0)
                Lerp3(amt, teal, blue, r, g, b);
            else if(page == 1)
            {
                if(amt < .5f)
                    Lerp3(amt * 2.f, yellow, orange, r, g, b);
                else
                    Lerp3((amt - .5f) * 2.f, orange, red, r, g, b);
            }
            else if(page == 2)
            {
                if(amt < .5f)
                    Lerp3(amt * 2.f, purple, pink, r, g, b);
                else
                    Lerp3((amt - .5f) * 2.f, pink, white, r, g, b);
            }
            else
            {
                Lerp3(amt, dark_green, bright_green, r, g, b);
            }
            // Amount also drives brightness: dry is dim, wet is bright.
            const float bright = .15f + .85f * amt;
            *r *= bright;
            *g *= bright;
            *b *= bright;
        }

        // Waveform + playhead on the 15 white keys. Drawn first so the
        // pressed-key / pitch-guide draws can override it on a key.
        void DrawTimingDisplay()
        {
            if(timing_brightness_ <= 0.f)
                return;
            float start_frac = 0.f, end_frac = 1.f;
            engine_->GetDisplayWindow(timing_target_, timing_slot_, &start_frac, &end_frac);
            const float playhead = engine_->GetDisplayPlayhead(timing_target_, timing_slot_);
            const int head_slice = (playhead >= 0.f) ? (int)(playhead * 15.f) : -1;
            for(int s = 0; s < 15; s++)
            {
                const int sw = white_swid_[s];
                if(sw == 0)
                    continue;
                if(s == head_slice)
                {
                    // Playhead: green, overriding the waveform.
                    SetSmtLedFloat(led_map[sw], 0.f, timing_brightness_,
                                   0.3f * timing_brightness_);
                    continue;
                }
                // Slice centre outside the trim window -> dark.
                const float centre = (float)(s + 0.5f) / 15.f;
                float b = 0.f;
                if(centre >= start_frac && centre <= end_frac)
                    b = timing_peaks_[s] * timing_brightness_;
                SetSmtLedFloat(led_map[sw], b, b, b);
            }
        }

        void DrawLeds()
        {
            // Clear everything, then set what is lit. (fill_led_data sends it.)
            for(int i = 0; i < 25; i++)
                SetSmtLedFloat(i, 0.f, 0.f, 0.f);
            for(int i = 0; i < 10; i++)
                SetPthLedFloat(i, 0.f, 0.f, 0.f);

            const bool blink = ((now_ / 250) % 2) == 0; // ~2 Hz blink phase

            // ---- piano keys (SMT LEDs) ----
            DrawTimingDisplay();

            // Slot "has a recording" indicators — ONLY while CHOMPI is armed.
            const bool armed = (now_ < select_armed_until_);
            if(armed)
            {
                for(int slot = 0; slot < 25; slot++)
                {
                    if(engine_->SlotHasRecording(slot))
                        SetSmtLedFloat(led_map[slot_swid_[slot]], 1.f, 1.f, 1.f);
                }
            }

            // Pressed keys: blue while armed, white otherwise.
            for(int sw = 7; sw <= 31; sw++)
            {
                if(!key_down_[sw])
                    continue;
                if(armed)
                    SetSmtLedFloat(led_map[sw], .3f, .5f, 1.f);
                else
                    SetSmtLedFloat(led_map[sw], 1.f, 1.f, 1.f);
            }

            // Store blink: the blinking blue moves from CHOMPI to the
            // destination key for max(2 s, the save operation).
            if(store_blink_key_ >= 0
               && (now_ < store_blink_until_ || engine_->StorePending()))
            {
                if(blink)
                    SetSmtLedFloat(led_map[store_blink_key_], 0.f, .4f, 1.f);
                else
                    SetSmtLedFloat(led_map[store_blink_key_], 0.f, 0.f, 0.f);
            }

            // Pitch guide (on top — it answers the knob).
            DrawPitchGuide();

            // ---- CHOMPI button LED (PTH 0) ----
            // Priority: recording (solid red) > armed (blinking blue) >
            // temp waiting (solid blue) > loop playing (solid green/teal) > off.
            if(engine_->IsRecording())
                SetPthLedFloat(kPthChompi, 1.f, 0.f, 0.f);
            else if(armed)
            {
                if(blink)
                    SetPthLedFloat(kPthChompi, 0.f, .4f, 1.f);
            }
            else if(engine_->TempWaiting())
                SetPthLedFloat(kPthChompi, 0.f, .4f, 1.f);
            else if(engine_->IsLoopPlaying())
                SetPthLedFloat(kPthChompi, 0.f, 1.f, .7f);

            // ---- play LED (PTH 7): teal while playing, dim when a loop exists ----
            if(engine_->IsLoopPlaying())
                SetPthLedFloat(kPthPlay, 0.f, 1.f, .8f);
            else if(!engine_->IsLoopEmpty())
                SetPthLedFloat(kPthPlay, 0.f, .2f, .15f);

            // ---- loop LED (PTH 8): the metronome lives here ----
            if(play_held_ && loop_held_ && !both_clear_fired_)
            {
                if(blink)
                    SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f); // clear coming: red blink
            }
            else if(engine_->GetLoopState() == KidLoopState::RECORDING)
            {
                // Metronome: pulse bright on the beat (first 15% of each
                // beat), dim between. Beat 1 is the first note. RECORDING
                // only — during overdub the beat anchor (the first note of
                // the original record) is stale, and the loop itself is
                // the timekeeper there.
                const float bpm = engine_->GetTempoBpm();
                const uint32_t beat_ms = (uint32_t)(60000.f / bpm);
                const uint32_t elapsed = now_ - engine_->GetLoopRecordStartMs();
                const float phase = beat_ms > 0
                                        ? (float)(elapsed % beat_ms) / (float)beat_ms
                                        : 0.f;
                const float b = (phase < 0.15f) ? 1.f : 0.35f;
                SetPthLedFloat(kPthLoop, b, 0.f, 0.f);
            }
            else if(engine_->IsLoopArmed())
            {
                // Armed: dim red, no blink — the metronome hasn't started.
                SetPthLedFloat(kPthLoop, 0.35f, 0.f, 0.f);
            }
            else if(loop_held_ && now_ - loop_press_time_ >= 1000)
            {
                if(blink)
                    SetPthLedFloat(kPthLoop, 1.f, 1.f, 0.f); // undo coming: yellow blink
            }
            else if(!engine_->IsLoopEmpty())
            {
                SetPthLedFloat(kPthLoop, .2f, 0.f, 0.f); // loop exists: dim red
            }

            // ---- knob LEDs (PTH 1..6, 9) ----
            float r = 0.f, g = 0.f, b = 0.f;

            // Knob 1 (speed): colour shows the speed (SpeedColor, unchanged).
            SpeedColor(enc_values_[0], &r, &g, &b);
            SetPthLedFloat(1, r, g, b);

            // Knobs 2/3 (trim): red past the detected sound boundary
            // (temp/slot only — never the loop window); yellow/orange
            // otherwise; dim grey when there is no trim target.
            {
                int slot = -1;
                const TrimTarget target = GetTrimTarget(&slot);
                // Detected sound boundaries of the trim target (temp/slot
                // only — the loop window never shows red-ring feedback).
                float sound_start = 0.f, sound_end = 1.f;
                bool has_sound = false;
                if(target == TrimTarget::TEMP)
                {
                    const KidSlotMeta& m = engine_->GetTempMeta();
                    has_sound = m.has_sound;
                    sound_start = m.sound_start;
                    sound_end = m.sound_end;
                }
                else if(target == TrimTarget::SLOT)
                {
                    const KidSlotMeta& m = engine_->GetSlotMeta(slot);
                    has_sound = m.has_sound;
                    sound_start = m.sound_start;
                    sound_end = m.sound_end;
                }
                const bool start_past = has_sound
                                        && (enc_values_[1] > sound_start + 0.001f);
                const bool end_past = has_sound
                                      && (enc_values_[2] > (1.f - sound_end) + 0.001f);
                if(target == TrimTarget::NONE)
                {
                    SetPthLedFloat(2, .15f, .15f, .15f);
                    SetPthLedFloat(3, .15f, .15f, .15f);
                }
                else
                {
                    if(start_past)
                        SetPthLedFloat(2, .96f, .25f, .18f); // red (#f43f2e)
                    else
                        SetPthLedFloat(2, .15f + .85f * enc_values_[1],
                                       .15f + .7f * enc_values_[1], 0.f);
                    if(end_past)
                        SetPthLedFloat(3, .96f, .25f, .18f); // red (#f43f2e)
                    else
                        SetPthLedFloat(3, .15f + .85f * enc_values_[2],
                                       .1f + .4f * enc_values_[2], 0.f);
                }
            }

            // Knob 4 (FX): page colour, amount = brightness. While bypassed
            // the ring blinks (1 s on/off) in the current effect's colour,
            // alternating with fully dark.
            if(engine_->GetFxBypass())
            {
                const bool on = ((now_ / 1000) % 2) == 0;
                if(on)
                {
                    FxColor(fx_page_, enc_values_[3], &r, &g, &b);
                    SetPthLedFloat(4, r, g, b);
                }
                else
                {
                    SetPthLedFloat(4, 0.f, 0.f, 0.f);
                }
            }
            else
            {
                FxColor(fx_page_, enc_values_[3], &r, &g, &b);
                SetPthLedFloat(4, r, g, b);
            }

            // Knob 5 (loop speed): same colour as knob 1; the two LEDs
            // alternate while the loop plays (it going round).
            SpeedColor(enc_values_[4], &r, &g, &b);
            if(engine_->IsLoopPlaying())
            {
                const bool left = ((now_ / 250) % 2) == 0;
                SetPthLedFloat(5, left ? r : 0.f, left ? g : 0.f, left ? b : 0.f);
                SetPthLedFloat(6, left ? 0.f : r, left ? 0.f : g, left ? 0.f : b);
            }
            else
            {
                SetPthLedFloat(5, r, g, b);
                SetPthLedFloat(6, r, g, b);
            }

            // Knob 6 (volume): white = master, green = loop volume. In loop
            // mode the LED pulses once per loop cycle.
            const float vol = enc_values_[5];
            if(volume_is_loop_)
            {
                float pulse = 1.f;
                if(engine_->IsLoopPlaying())
                {
                    const float pos = engine_->GetLoopPosition(); // 0..1
                    pulse = .6f + .4f * cosf(6.2831853f * pos);
                }
                const float br = (.15f + .85f * vol) * pulse;
                SetPthLedFloat(kPthVol, 0.f, br, br * .7f);
            }
            else
            {
                const float br = .15f + .85f * vol;
                SetPthLedFloat(kPthVol, br, br, br);
            }

            fill_led_data();
        }

        // ---- hold timings (all ms) ----
        static const uint32_t kChompiHoldMs = 1000;   // hold CHOMPI -> record
        static const uint32_t kStoreHoldMs = 1000;    // hold key -> store
        static const uint32_t kSelectWindowMs = 2000; // CHOMPI tap -> key window
        static const uint32_t kPlayHoldMs = 500;      // hold play (paused) -> start
        static const uint32_t kUndoHoldMs = 2000;     // hold loop -> undo overdub
        static const uint32_t kBothHoldMs = 1000;     // both held -> clear loop
        static const uint32_t kFxLongPressMs = 1000;  // hold knob 4 -> FX bypass
        static const uint32_t kStoreBlinkMs = 2000;   // store blink, min 2 s
        static const uint32_t kPitchGuideHoldMs = 1000; // guide hold after knob 1
        static const uint32_t kPitchGuideFadeMs = 400;  // guide fade-out
        static const uint32_t kDisplayFadeMs = 400;     // timing-display fade-out

        // ---- key tables (copied from WAVE's NormalPage — same hardware) ----
        // SwId -> MIDI note (0x30..0x48 = C3..C5 for the 25 keys).
        static const uint8_t key_map[40];
        // SwId -> per-key SMT LED index (white key N -> 25-N, black key M -> M-16).
        static const uint8_t led_map[40];
        // SwId -> white-key number 1..15 (0 = not a white key).
        static const int8_t white_key_num[40];

        // PTH (panel) LED indices: 0 CHOMPI, 1..4 knobs 1..4, 5+6 knob 5,
        // 7 play, 8 loop, 9 knob 6.
        static const int kPthChompi = 0;
        static const int kPthPlay = 7;
        static const int kPthLoop = 8;
        static const int kPthVol = 9;

        KidEngine* engine_ = nullptr;
        Hardware* hw_ = nullptr;

        float enc_values_[6] = {.5f, 0.f, 0.f, 0.f, .5f, .7f};
        float tempo_pos_ = .5f; // 0..1 -> 60..140 BPM (knob 1, recording)
        int fx_page_ = 0;
        float fx_amount_pos_[4] = {0.f, 0.f, 0.f, 0.f}; // per-page amounts
        bool volume_is_loop_ = false;
        float master_vol_ = .7f;
        float loop_vol_ = .8f;

        int slot_swid_[25] = {0}; // slot -> SwId (inverted from key_map)
        int white_swid_[15] = {0}; // white-key number (1..15) -> SwId

        bool last_toggle_state_ = true; // true = chromatic (v1 default)
        TrimTarget last_trim_target_ = TrimTarget::NONE;
        int last_trim_slot_ = -1;
        KidLoopState prev_loop_state_ = KidLoopState::EMPTY;

        uint32_t now_ = 0;

        // CHOMPI hold-to-record / tap-to-select.
        bool chompi_held_ = false;
        uint32_t chompi_press_time_ = 0;
        uint32_t select_armed_until_ = 0;

        // Tap-CHOMPI + hold-a-key to store.
        bool store_pending_ = false;
        int store_key_ = -1;  // SwId of the destination key
        int store_slot_ = -1; // slot (0..24) of the destination key
        uint32_t store_key_time_ = 0;
        int store_blink_key_ = -1; // SwId blinking blue while storing
        uint32_t store_blink_until_ = 0;

        // Play / loop holds.
        bool play_held_ = false;
        uint32_t play_press_time_ = 0;
        bool loop_held_ = false;
        uint32_t loop_press_time_ = 0;
        bool both_clear_fired_ = false;
        bool suppress_play_ = false; // this release already did the clear
        bool suppress_loop_ = false;

        // Knob 4 (FX) push: short = cycle page, long = bypass.
        bool fx_push_held_ = false;
        uint32_t fx_push_time_ = 0;
        bool fx_bypass_toggled_ = false;

        bool key_down_[40] = {false};

        // Pitch guide: show until 1 s after the last knob-1 turn.
        uint32_t pitch_guide_until_ = 0;

        // Timing display: waveform + green playhead on the 15 white keys.
        bool timing_on_ = false;
        bool timing_persistent_ = false; // true = stays up (paused / static)
        uint32_t timing_on_time_ = 0;
        bool timing_fading_ = false;
        uint32_t timing_fade_start_ = 0;
        KidEngine::DisplayTarget timing_target_ = KidEngine::DisplayTarget::LOOP;
        int timing_slot_ = -1;
        float timing_peaks_[15] = {0.f};
        float timing_brightness_ = 0.f;
    };

    // SwId -> MIDI note. (Same hardware as WAVE; copied from its NormalPage.)
    const uint8_t KidPage::key_map[40] = {
        0x01, // ENC_1_SW
        0x02, // ENC_2_SW
        0x03, // ENC_3_SW
        0x00, // ENC_4_SW
        0x04, // ENC_5_SW
        0x15, // KEY_26 (CHOMPI)
        0x00, // SW_TOG
        0x31, // KEY_16
        0x32, // KEY_2
        0x34, // KEY_3
        0x35, // KEY_4
        0x37, // KEY_5
        0x33, // KEY_17
        0x36, // KEY_18
        0x38, // KEY_19
        0x30, // KEY_1
        0x39, // KEY_6
        0x3b, // KEY_7
        0x3c, // KEY_8
        0x3e, // KEY_9
        0x40, // KEY_10
        0x3a, // KEY_20
        0x3d, // KEY_21
        0x3f, // KEY_22
        0x41, // KEY_11
        0x43, // KEY_12
        0x45, // KEY_13
        0x47, // KEY_14
        0x48, // KEY_15
        0x42, // KEY_23
        0x44, // KEY_24
        0x46, // KEY_25
        0x05, // ENC_6_SW
        0x17, // KEY_27 (play)
        0x18, // KEY_28 (loop)
        0x00, // NC_1
        0x00, // NC_2
        0x00, // NC_3
        0x00, // NC_4
        0x00, // NC_5
    };

    // SwId -> per-key SMT LED index.
    const uint8_t KidPage::led_map[40] = {
        2,  // ENC_1_SW
        3,  // ENC_2_SW
        4,  // ENC_3_SW
        1,  // ENC_4_SW
        0,  // ENC_5_SW
        0,  // KEY_26 (CHOMPI, PTH 0)
        0,  // SW_TOG
        0,  // KEY_16
        23, // KEY_2
        22, // KEY_3
        21, // KEY_4
        20, // KEY_5
        1,  // KEY_17
        2,  // KEY_18
        3,  // KEY_19
        24, // KEY_1
        19, // KEY_6
        18, // KEY_7
        17, // KEY_8
        16, // KEY_9
        15, // KEY_10
        4,  // KEY_20
        5,  // KEY_21
        6,  // KEY_22
        14, // KEY_11
        13, // KEY_12
        12, // KEY_13
        11, // KEY_14
        10, // KEY_15
        7,  // KEY_23
        8,  // KEY_24
        9,  // KEY_25
        9,  // ENC_6_SW
        7,  // KEY_27 (play, PTH 7)
        8,  // KEY_28 (loop, PTH 8)
        0,  // NC_1
        0,  // NC_2
        0,  // NC_3
        0,  // NC_4
        0,  // NC_5
    };

    // SwId -> white-key number 1..15 (0 = not a white key).
    const int8_t KidPage::white_key_num[40] = {
        0, // ENC_1_SW
        0, // ENC_2_SW
        0, // ENC_3_SW
        0, // ENC_4_SW
        0, // ENC_5_SW
        0, // KEY_26
        0, // SW_TOG
        0, // KEY_16 (black)
        2, // KEY_2
        3, // KEY_3
        4, // KEY_4
        5, // KEY_5
        0, // KEY_17 (black)
        0, // KEY_18 (black)
        0, // KEY_19 (black)
        1, // KEY_1
        6, // KEY_6
        7, // KEY_7
        8, // KEY_8
        9, // KEY_9
        10, // KEY_10
        0, // KEY_20 (black)
        0, // KEY_21 (black)
        0, // KEY_22 (black)
        11, // KEY_11
        12, // KEY_12
        13, // KEY_13
        14, // KEY_14
        15, // KEY_15
        0, // KEY_23 (black)
        0, // KEY_24 (black)
        0, // KEY_25 (black)
        0, // ENC_6_SW
        0, // KEY_27
        0, // KEY_28
        0, // NC_1
        0, // NC_2
        0, // NC_3
        0, // NC_4
        0, // NC_5
    };

} // namespace chompi
