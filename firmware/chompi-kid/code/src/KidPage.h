/** @file KidPage.h
 *  @brief The one and only UI page for the KID firmware.
 *
 *  No menu, no presets, no MIDI — just the gestures in the design brief:
 *    - Tap CHOMPI, tap a white key  -> select that slot for playback.
 *    - Tap CHOMPI, hold a white key ~1 s -> store (temp, else the playing
 *      loop as a mixed-down sample, else clear the slot back to sine).
 *    - Hold CHOMPI ~1 s -> record into the temp buffer (mic, or the master
 *      output when a loop is playing). Release stops.
 *    - Yellow loop key: tap to record / stop & play / overdub. Hold ~2 s ->
 *      undo the last overdub (snapshot). Both play+loop held ~1 s -> clear.
 *    - Blue play key: tap to play/pause. Hold while paused -> jump to start.
 *    - Knob 1 speed (far left = reverse), 2 start trim, 3 end trim,
 *      4 FX (push cycles echo / lo-fi / filter), 5 loop speed,
 *      6 volume (push toggles master / loop volume).
 *    - Toggle switch: inert in v1.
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

            fx_page_ = 0;
            volume_is_loop_ = false;
            master_vol_ = .7f;
            loop_vol_ = .8f;

            for(int k = 0; k < 6; k++)
                ApplyKnob(k);
        }

        // ---- libDaisy UiPage ------------------------------------------------
        void Draw(const daisy::UiCanvasDescriptor& canvas) override
        {
            (void)canvas;
            now_ = daisy::System::GetNow();

            TickHolds();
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
                        // A tap arms slot-select for the next white key.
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
                const int white_num = white_key_num[buttonID]; // 0 = black key
                if(pressed)
                {
                    key_down_[buttonID] = true;
                    // A white-key press while select is armed starts a
                    // store-hold timer (release < 1 s = select, hold >= 1 s
                    // = store). The note still sounds while he holds it.
                    if(white_num >= 1 && white_num <= 14
                       && now < select_armed_until_)
                    {
                        store_pending_ = true;
                        store_key_ = (int)buttonID;
                        store_key_time_ = now;
                        select_armed_until_ = 0; // consumed
                    }
                    engine_->QueueNoteOn((int)buttonID, midi);
                }
                else if(released)
                {
                    key_down_[buttonID] = false;
                    engine_->QueueNoteOff((int)buttonID);
                    if(store_pending_ && store_key_ == (int)buttonID)
                    {
                        if(now - store_key_time_ < kStoreHoldMs)
                            engine_->SelectSlot(white_num - 1); // a tap: select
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
                        ToggleLoopRecord(); // tap: record / stop / overdub
                    }
                }
                return true;
            }

            // ---- knob pushes ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_3_SW))
            {
                // Knob 4 (FX) push: cycle the FX page.
                if(pressed)
                {
                    fx_page_ = (fx_page_ + 1) % 3;
                    engine_->SetFxPage(fx_page_);
                    engine_->SetFxAmount(fx_page_, enc_values_[3]);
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

            // Everything else is inert in v1: the toggle switch, the other
            // knob pushes (ENC_1/2/4/5_SW), the NC positions.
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
            enc_values_[encoderID] = daisysp::fclamp(
                enc_values_[encoderID] + (float)turns * .01f, 0.f, 1.f);
            ApplyKnob((int)encoderID);
            return true;
        }

    private:
        // ---- hold timings (ms) ----
        static const uint32_t kChompiHoldMs = 1000; // hold CHOMPI -> record
        static const uint32_t kStoreHoldMs = 1000;  // hold white key -> store
        static const uint32_t kSelectWindowMs = 2000; // CHOMPI tap -> key window
        static const uint32_t kPlayHoldMs = 500;    // hold play (paused) -> start
        static const uint32_t kUndoHoldMs = 2000;   // hold loop -> undo overdub
        static const uint32_t kClearHoldMs = 1000;  // both held -> clear loop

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
        int fx_page_ = 0;
        bool volume_is_loop_ = false;
        float master_vol_ = .7f;
        float loop_vol_ = .8f;

        uint32_t now_ = 0;

        // CHOMPI hold-to-record / tap-to-select.
        bool chompi_held_ = false;
        uint32_t chompi_press_time_ = 0;
        uint32_t select_armed_until_ = 0;

        // Tap-CHOMPI + hold-white-key to store.
        bool store_pending_ = false;
        int store_key_ = -1;
        uint32_t store_key_time_ = 0;

        // Play / loop holds.
        bool play_held_ = false;
        uint32_t play_press_time_ = 0;
        bool loop_held_ = false;
        uint32_t loop_press_time_ = 0;
        bool both_clear_fired_ = false;
        bool suppress_play_ = false; // this release already did the clear
        bool suppress_loop_ = false;

        bool key_down_[40] = {false};

        void ApplyKnob(int k)
        {
            switch(k)
            {
            case 0: engine_->SetSpeedKnob(enc_values_[0]); break;
            case 1: engine_->SetStartTrim(enc_values_[1]); break;
            case 2: engine_->SetEndTrim(enc_values_[2]); break;
            case 3: engine_->SetFxAmount(fx_page_, enc_values_[3]); break;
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

        // Yellow-key tap: record -> stop & play -> overdub -> stop.
        void ToggleLoopRecord()
        {
            switch(engine_->GetLoopState())
            {
            case KidLoopState::EMPTY: engine_->StartLoopRecord(); break;
            case KidLoopState::RECORDING: engine_->StopLoopRecord(); break;
            case KidLoopState::PLAYING: engine_->StartOverdub(); break;
            case KidLoopState::OVERDUBBING: engine_->StopOverdub(); break;
            case KidLoopState::PAUSED: engine_->StartOverdub(); break; // resume + overdub
            default: break;
            }
        }

        // Runs every Draw (~60 Hz): fires the hold gestures.
        void TickHolds()
        {
            // Hold CHOMPI ~1 s -> start a temp recording. Mic, unless a loop
            // is playing, in which case the master output (resample).
            if(chompi_held_ && !engine_->IsRecording()
               && now_ - chompi_press_time_ >= kChompiHoldMs)
            {
                engine_->StartTempRecord(engine_->IsLoopPlaying());
            }

            // Hold a white key ~1 s after a CHOMPI tap -> store it.
            if(store_pending_ && now_ - store_key_time_ >= kStoreHoldMs)
            {
                const int slot = white_key_num[store_key_] - 1;
                engine_->BeginStore(slot); // false = mid-record: ignored
                store_pending_ = false;
                store_key_ = -1;
            }

            // Both play + loop held ~1 s -> clear the loop.
            if(play_held_ && loop_held_ && !both_clear_fired_)
            {
                const uint32_t first
                    = play_press_time_ < loop_press_time_ ? play_press_time_
                                                         : loop_press_time_;
                if(now_ - first >= kClearHoldMs)
                {
                    engine_->ClearLoop();
                    both_clear_fired_ = true;
                    suppress_play_ = true;
                    suppress_loop_ = true;
                }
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
        // far left (reverse) is purple.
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
        // 2 filter purple->pink->white.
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
            if(page == 0)
                Lerp3(amt, teal, blue, r, g, b);
            else if(page == 1)
            {
                if(amt < .5f)
                    Lerp3(amt * 2.f, yellow, orange, r, g, b);
                else
                    Lerp3((amt - .5f) * 2.f, orange, red, r, g, b);
            }
            else
            {
                if(amt < .5f)
                    Lerp3(amt * 2.f, purple, pink, r, g, b);
                else
                    Lerp3((amt - .5f) * 2.f, pink, white, r, g, b);
            }
            // Amount also drives brightness: dry is dim, wet is bright.
            const float bright = .15f + .85f * amt;
            *r *= bright;
            *g *= bright;
            *b *= bright;
        }

        void DrawLeds()
        {
            // Clear everything, then set what is lit. (fill_led_data sends it.)
            for(int i = 0; i < 25; i++)
                SetSmtLedFloat(i, 0.f, 0.f, 0.f);
            for(int i = 0; i < 10; i++)
                SetPthLedFloat(i, 0.f, 0.f, 0.f);

            const bool blink = ((now_ / 250) % 2) == 0; // ~2 Hz blink phase

            // ---- slot LEDs (white keys): white = has a recording, dark = empty.
            // The selected slot is green (recording) or dim white (empty sine).
            const int sel = engine_->GetSelectedSlot();
            for(int s = 0; s < 14; s++)
            {
                const int led = 24 - s; // white key s+1 -> SMT LED 24-s
                const bool has = engine_->SlotHasRecording(s);
                if(store_pending_ && white_key_num[store_key_] - 1 == s)
                {
                    // Blinking while the store hold runs.
                    if(blink)
                        SetSmtLedFloat(led, 1.f, 1.f, 0.f); // yellow blink
                    continue;
                }
                if(s == sel)
                {
                    if(has)
                        SetSmtLedFloat(led, 0.f, 1.f, .4f); // selected: green
                    else
                        SetSmtLedFloat(led, .25f, .25f, .25f); // selected, empty: dim
                }
                else if(has)
                {
                    SetSmtLedFloat(led, 1.f, 1.f, 1.f); // has a recording: white
                }
            }

            // ---- pressed keys light up (white keys white, black keys blue) ----
            for(int sw = 7; sw <= 31; sw++)
            {
                if(!key_down_[sw])
                    continue;
                const int led = led_map[sw];
                if(white_key_num[sw] > 0)
                    SetSmtLedFloat(led, 1.f, 1.f, 1.f);
                else
                    SetSmtLedFloat(led, .3f, .5f, 1.f);
            }

            // ---- CHOMPI LED (PTH 0) ----
            // recording mic = blinking red, recording output = blinking blue,
            // temp waiting = blinking amber, loop playing = solid green/teal.
            if(engine_->IsRecording())
            {
                if(blink)
                {
                    if(engine_->RecordingFromOutput())
                        SetPthLedFloat(kPthChompi, 0.f, .4f, 1.f); // blue
                    else
                        SetPthLedFloat(kPthChompi, 1.f, 0.f, 0.f); // red
                }
            }
            else if(chompi_held_)
            {
                if(blink)
                    SetPthLedFloat(kPthChompi, 1.f, 0.f, 0.f); // arming: red
            }
            else if(engine_->TempWaiting())
            {
                if(blink)
                    SetPthLedFloat(kPthChompi, 1.f, .6f, 0.f); // amber
            }
            else if(engine_->IsLoopPlaying())
            {
                SetPthLedFloat(kPthChompi, 0.f, 1.f, .7f); // solid green/teal
            }

            // ---- play LED (PTH 7): teal while playing, dim when a loop exists ----
            if(engine_->IsLoopPlaying())
                SetPthLedFloat(kPthPlay, 0.f, 1.f, .8f);
            else if(!engine_->IsLoopEmpty())
                SetPthLedFloat(kPthPlay, 0.f, .2f, .15f);

            // ---- loop LED (PTH 8) ----
            if(play_held_ && loop_held_ && !both_clear_fired_)
            {
                if(blink)
                    SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f); // clear coming: red blink
            }
            else if(loop_held_ && now_ - loop_press_time_ >= 1000)
            {
                if(blink)
                    SetPthLedFloat(kPthLoop, 1.f, 1.f, 0.f); // undo coming: yellow blink
            }
            else if(engine_->IsLoopRecording())
            {
                SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f); // recording: red
            }
            else if(!engine_->IsLoopEmpty())
            {
                SetPthLedFloat(kPthLoop, .2f, 0.f, 0.f); // loop exists: dim red
            }

            // ---- knob LEDs ----
            float r = 0.f, g = 0.f, b = 0.f;

            // Knob 1 (speed): colour shows the speed.
            SpeedColor(enc_values_[0], &r, &g, &b);
            SetPthLedFloat(1, r, g, b);

            // Knob 2 (start trim): yellow, brighter with more trim.
            SetPthLedFloat(2, .15f + .85f * enc_values_[1],
                           .15f + .7f * enc_values_[1], 0.f);

            // Knob 3 (end trim): orange/red, brighter with more trim.
            SetPthLedFloat(3, .15f + .85f * enc_values_[2],
                           .1f + .4f * enc_values_[2], 0.f);

            // Knob 4 (FX): page colour, amount = brightness.
            FxColor(fx_page_, enc_values_[3], &r, &g, &b);
            SetPthLedFloat(4, r, g, b);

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
        15, // KEY_15 (plays only — no slot)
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
