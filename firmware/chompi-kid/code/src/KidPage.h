/** @file KidPage.h
 *  @brief The one and only UI page for the KID firmware.
 *
 *  No menu, no presets, no MIDI. The controls (controls-12, Dec 4; the
 *  Claude Doc "CHOMPI kid controls, from scratch" is the spec):
 *    - Toggle switch: chromatic (one sound across the keys) or per-key
 *      (each key plays its own sound). Both modes share the 25 keys'
 *      sounds. Lit means full, dark means empty; in per-key mode an
 *      empty key is silent.
 *    - CHOMPI hold: record (walkie-talkie) while held, up to 7 s. The
 *      capture starts at the press (pre-roll), the hold turns it into
 *      the recording after ~1 s, and letting go stops it. The new sound
 *      waits (blue) and plays on the keys until it's kept or thrown away.
 *      Source is automatic: a playing loop -> resample; else line-in if
 *      a cable is plugged in; else the mic. While recording, CHOMPI's red
 *      follows the level (controls-33).
 *    - CHOMPI taps (controls-33): the verb is on CHOMPI, the noun is a
 *      key, for 3 s.
 *      One tap = bring here: the keys with a sound light, steady
 *      (they blinked until controls-41). Then:
 *        tap a lit key      -> its sound comes to CHOMPI (the blink runs
 *                              along the keys to CHOMPI); a loop key goes
 *                              back in the looper
 *        tap a dark key     -> empty CHOMPI (one sound: the theremin)
 *        tap a green key    -> its loop goes back in the looper (the
 *                              blink runs to yellow)
 *      Two taps = send out: CHOMPI blinks (blue a sound, white empty).
 *      Then:
 *        tap a dark key     -> CHOMPI's sound goes there (the blink runs
 *                              from CHOMPI into the key, which fills)
 *        hold a lit key 2 s -> CHOMPI's sound over it, or, CHOMPI empty,
 *                              clear it; the key drains (and fills) as it's
 *                              held, and runs back if let go early
 *        the last dark key  -> flashes red: it always stays free
 *      Three taps arm hands-free: CHOMPI blinks red, recording starts at
 *      the first loud sound and stops on a tap or at 7 s; 10 s of quiet
 *      disarms it.
 *    - Yellow tap: arm a loop (it starts at the first key; the first
 *      take closes itself at the bar count, and a tap while it records
 *      does nothing, controls-49), or start / stop a layer. Two quick yellow taps (controls-34) send the
 *      loop out as two CHOMPI taps send a sound: yellow blinks green, a
 *      dark key takes it, a lit key after a 2 s hold (never a clear).
 *      CHOMPI holds only sounds now; the loop lives on yellow.
 *    - The knobs edit what was just made or brought (controls-34): a
 *      sound recorded or brought to CHOMPI, or a loop or layer recorded
 *      (or a loop key brought back). The light lit full owns them (CHOMPI
 *      blue, yellow green); the other dims. A CHOMPI tap brings its sound
 *      back under them. Hold blue: the white keys from the left
 *      show the layers (first loop, then each layer), white while they
 *      play, amber at zero volume (controls-76: no mute gesture); tap one
 *      to pick it (green): knob 6 then sets that layer's own volume in
 *      1 dB clicks until blue is let go. A double tap deletes that layer.
 *      Hold blue + turn knob 6 with nothing picked: loop volume.
 *      Holding yellow does nothing (the hold gestures moved to blue,
 *      controls-41).
 *    - Piano keys: a tap plays the sound once; holding loops the whole
 *      trimmed sound until you let go.
 *    - Per-key (controls-35): a green pad is the loop that plays. A tap
 *      swaps it in at the next bar (it blinks till then; tap it again to
 *      call that off); a tap on the playing pad (bright green) stops it
 *      and starts it again. A loop that isn't on a key as it is (new, or
 *      changed since) is never swapped out: the pad plays its mix over
 *      it. Keys with a sound are dim blue, loops dim green.
 *    - Blue tap: play / pause (a tape wind-down / wind-up). A hold does
 *      nothing.
 *    - Every knob is speed sensitive: a fast spin moves up to 4x as far
 *      a click (not the big knob's 5ths and 4ths).
 *    - Knob 1: pitch. A turn bends it freely (a quarter note a click,
 *      no landing; left of the middle plays backwards), pushed or not,
 *      and one key shows the note: green on a note, amber between,
 *      flashing fast above the keyboard and slow below. In per-key mode
 *      only the picked pad lights, green or amber. Tempo while a loop is armed or
 *      recording. Autotune: on the chromatic keys a new pitched sound
 *      starts tuned, so each key plays its labeled note; holding knob 1
 *      ~1 s goes back there (1x for a sound with no pitch).
 *    - Knobs 2/3: start / end of the picked loop, the waiting sound, or
 *      the picked sound; press and turn for its fade (knob 2 fade in,
 *      knob 3 fade out; the rings turn cyan till you let go). A tap does
 *      nothing; the hold resets both the point and the fade. On the
 *      theremin: wobble and ring.
 *    - Knob 4: effect amount; tap for the next effect (echo, warble,
 *      reverb, lo-fi, filter: controls-37); every effect set plays at
 *      once, stacked; press and turn for its second setting. On the
 *      loop it edits one layer's own effects, played live and kept with
 *      the loop: the newest layer, or one long-pressed under held blue
 *      (controls-36); its 2 s hold resets just that layer's.
 *    - Big knob: loop speed; press and turn steps in 5ths and octaves
 *      while playing;
 *      scrub while paused, press and turn for the loop's fade-out.
 *    - Knob 6: volume; press and turn for the picked loop, the waiting
 *      sound, or the picked sound.
 *    - Tap any knob (press and let go, no turn): back to normal (knob 4
 *      dry; knob 6 puts the keys, the loop and each layer back where they
 *      would be untouched, tape fade kept, master left alone). No knob
 *      does anything on a hold (controls-76).
 *    - Boot: a face that shows the battery (mouth shape, eye colour); a key ends it.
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

// controls-82 (Steve Dec 18: "Drop it for now"): knobs 2 and 3 on a loop
// layer (start beat, repeat rate) are parked for a later level. 1 brings
// them back.
#ifndef KID_LAYER_TRIM
#define KID_LAYER_TRIM 0
#endif
// controls-88 (Steve Dec 18: "Drop loop saving"): a loop can't go to a key.
// Save and restore are for samples only; the loop save code (the loop as
// a sound on its key, its dry layers beside it) is parked for a later
// level, with the yellow+blue chord. 1 brings it back.
#ifndef KID_LOOP_SAVE
#define KID_LOOP_SAVE 0
#endif
namespace chompi
{
// The parked loop save's switch (the host tests turn it on to keep the
// parked code tested).
inline bool& KidLoopSaveOn() { static bool on = KID_LOOP_SAVE != 0; return on; }
}

#pragma GCC push_options
#pragma GCC optimize("Os")
namespace chompi
{

    class KidPage : public daisy::UiPage
    {
    public:
        // controls-98: the LED of the first white key, the loading bar's
        // first, for the boot's first frame (before the page is set up).
        static int FirstWhiteKeyLed()
        {
            for(int sw = 7; sw <= 31; sw++)
                if(white_key_num[sw] == 1)
                    return led_map[sw];
            return -1;
        }
        void Init(KidEngine* engine, Hardware* hw)
        {
            engine_ = engine;
            hw_ = hw;

            // Knob defaults (endless encoders — these are software positions).
            enc_values_[0] = .5f; // speed: centre = 1x
            enc_values_[1] = 0.f; // trim page: start point (0 = very start)
            enc_values_[2] = 1.f; // trim page: end point (1 = very end)
            enc_values_[3] = .5f; // FX dial: dry (the middle) at boot (controls-52)
            enc_values_[4] = .5f; // loop speed: centre = 1x
            enc_values_[5] = kMasterVolDef; // volume

            tempo_pos_ = .5f; // 100 BPM (60 + .5 * 80)
            fx_page_ = 0;
            for(int p = 0; p < kFxPages; p++)
                fx_amount_pos_[p] = KidEngine::FxNeutral(p);
            master_vol_ = kMasterVolDef;
            loop_vol_ = .8f;
            sample_vol_ = 1.f;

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

            // Toggle switch: read the initial position (true = per-key,
            // false = chromatic). The polarity was swapped Dec 3, 2026:
            // UP (chromatic — one sample played across the keys) is the
            // primary/musical mode; DOWN is per-key (each key its own
            // slot). Steve: the original assignment (UP = per-key) was a
            // UX mistake.
            last_toggle_state_ = hw_->GetToggleState();
            engine_->SetPerKeyMode(last_toggle_state_);
            last_trim_target_ = TrimTarget::NONE;
            last_trim_slot_ = -1;
            last_env_target_ = EnvTarget::NONE;
            last_env_slot_ = -1;
            trim_is_envelope_ = false;
            trim_dirty_ = false;
            trim_change_time_ = 0;
            env_dirty_ = false;
            env_change_time_ = 0;
            last_vol_target_ = VolTarget::MASTER;
            last_vol_slot_ = -1;
            sample_vol_dirty_ = false;
            sample_vol_change_time_ = 0;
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
            // A new sample recording just finished (CHOMPI released, or
            // the temp buffer filled): start it from a clean state.
            const bool rec = engine_->IsRecording();
            if(rec && !prev_temp_recording_)
                loop_picked_ = false; // a new sound: the knobs leave the loop
            if(prev_temp_recording_ && !rec && engine_->TempWaiting())
                ResetForNewSample();
            if(engine_->SongLandedCount() != song_seen_)
            {
                // controls-38: the song is on CHOMPI, under the knobs.
                song_seen_ = engine_->SongLandedCount();
                if(engine_->TempWaiting())
                {
                    ResetForNewSample();
                    FocusSample();
                }
            }
            // controls-89: the loop landed on CHOMPI as a sample: CHOMPI's
            // own window opens (blinking blue), so a key saves it.
            if(engine_->LoopCopiedCount() != lc_seen_)
            {
                lc_seen_ = engine_->LoopCopiedCount();
                lc_pending_ = false;
                if(engine_->TempWaiting())
                {
                    ResetForNewSample();
                    FocusSample();
                    send_loop_ = false;
                    pick_mode_ = PickMode::BRING;
                    chompi_taps_ = 0;
                    select_armed_until_ = now_ + kSelectWindowMs;
                    select_shown_at_ = now_;
                    HideTimingDisplay();
                }
            }
            else if(lc_pending_)
            {
                if(engine_->LoopCopyBusy())
                    select_armed_until_ = now_ + kSelectWindowMs; // the window waits for it
                else
                {
                    lc_pending_ = false; // it didn't get there
                    select_armed_until_ = 0;
                }
            }
            MaybeAutotune();
            // A loop peeled down to silence drops the pick too: the trim
            // and volume knobs would move a window nobody hears
            // (controls-19, Steve Dec 4: "trim shows a visual but doesn't
            // change the audio. thst should never happen"). They go back
            // to the waiting or picked sound.
            // controls-34: a loop just started (armed or recording) keeps
            // the knobs, so they're on it the moment it closes.
            if(loop_picked_ && (engine_->IsLoopEmpty() || engine_->IsLoopSilent()))
                loop_picked_ = false;
            prev_temp_recording_ = rec;
            // Knobs 2/3 sync to the active page's target (trim or
            // envelope) — only one sync runs, so the pages never fight
            // over the knob positions.
            if(trim_is_envelope_) SyncEnvKnobs(); else SyncTrimKnobs();
            SyncVolumeKnob();
            TrackSoundSettings();
            MaybeSaveTrim();
            MaybeSaveSampleVol();
            MaybeSaveEnv();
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
            // Ignore CHOMPI while the boot animation is still running.
            // A phantom press from shift-register junk at power-on (or the
            // press that skips the animation) must not arm the selector or
            // start a recording — a stuck recording shows a red CHOMPI LED
            // and captures noise/sine into the temp buffer, which is what
            // Steve saw on Dec 3 (red LED at startup, first recording was
            // noise over sine). Piano keys still end the animation and
            // play normally; CHOMPI just needs a press after the smile.
            //
            // Once the rainbow is over, though, a CHOMPI press is a real
            // press: it ends the smile (like a piano key does) so the next
            // tap works at once. The press itself, and its release, are
            // still swallowed, so it can't arm the selector or record.
            // (Dec 4: a CHOMPI tap during the 10 s smile used to do
            // nothing at all, so "tap CHOMPI, tap a key, turn a knob"
            // right after power-on changed no slot and saved nothing.)
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_26)
               && !boot_anim_done_)
            {
                if(pressed && boot_anim_started_
                   && now - boot_anim_start_ >= kBootAnimMs + kBootFadeOutMs)
                {
                    boot_anim_done_ = true;
                    boot_chompi_swallow_ = true;
                }
                return true;
            }
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_26)
               && boot_chompi_swallow_)
            {
                if(released)
                    boot_chompi_swallow_ = false;
                return true;
            }
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_26)
               && chompi_swallow_)
            {
                if(released)
                    chompi_swallow_ = false;
                return true;
            }
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_26))
            {
                // Armed for hands-free: a tap on CHOMPI just disarms.
                if(pressed && engine_->IsHandsFreeArmed())
                {
                    engine_->DisarmHandsFree();
                    chompi_swallow_ = true;
                    return true;
                }
                // controls-89 (Steve Dec 19: "copy an loop into a sample.
                // this can be done as blue+yellow chord, then chompi, then
                // key"): CHOMPI in the loops' window puts the loop, as heard,
                // on CHOMPI as a sample; it then blinks blue, ready for a key.
                if(pressed && now < select_armed_until_ && pick_mode_ == PickMode::LOOPS)
                {
                    chompi_swallow_ = true;
                    if(lc_pending_)
                        return true;
                    if(engine_->RequestLoopToChompi())
                    {
                        lc_pending_ = true;
                        lc_seen_ = engine_->LoopCopiedCount();
                        select_armed_until_ = now + kSelectWindowMs;
                    }
                    else
                        Nope(kPthChompi, true);
                    return true;
                }
                if(pressed)
                {
                    chompi_held_ = true;
                    chompi_hold_recorded_ = false;
                    chompi_press_time_ = now;
                    // controls-24: every CHOMPI hold records. Emptying
                    // CHOMPI is CHOMPI, then a tap on a dark key (Dec 4,
                    // Steve: "clearing buffer to get back to theramin
                    // collides with record"; tap-then-hold used to clear).
                    // Start capturing now: if this becomes a hold, the
                    // recording begins at the press, not 1 s later.
                    // controls-40: not over a playing loop (the hold
                    // stops it first and records the mic).
                    // controls-51 (Steve Dec 14, finding 28: "recording
                    // starts the moment you press CHOMPI" sgtm): over a
                    // playing loop too. The loop ducks out at once while
                    // CHOMPI is down, so the mic doesn't take it in.
                    // controls-57 (Steve Dec 14: "tapping chompi to pick a
                    // sound pauses loop but i want to keep playing"): the
                    // loop plays on through a tap. Only a press that can't
                    // be a quick tap (0.4 s) dips it, and only a hold (1 s)
                    // stops it; the take drops what the mic heard before
                    // the dip.
                    // controls-83 (Steve Dec 18: "the top of a sample recorded
                    // while a loop is playing is lost. wondering if we should
                    // lose that feature and only allow recording samples when
                    // loop is off or paused"; "drop recording"): over a
                    // playing loop CHOMPI records nothing; a hold blinks
                    // amber (TickHolds). Taps work as ever.
                    chompi_over_loop_ = LoopHeard();
                    if(!chompi_over_loop_ && !engine_->IsRecording() && !engine_->IsLoopRecording()
                       && !engine_->IsLoopArmed())
                        engine_->BeginPreroll(PickRecordSource());
                }
                else if(released)
                {
                    chompi_held_ = false;
                    if(engine_->IsRecording())
                    {
                        // Release stops a temp recording: the end of a
                        // hold (walkie-talkie), or the tap that stops a
                        // hands-free take.
                        engine_->StopTempRecord();
                    }
                    else if(now - chompi_press_time_ >= kShortTakeMs
                            && now - chompi_press_time_ < kChompiHoldMs
                            && engine_->KeepLoudPreroll(0))
                    {
                        // controls-40: a short press that caught a loud
                        // sound is a take, not a tap.
                        chompi_taps_ = 0;
                        select_armed_until_ = 0;
                        FocusSample();
                        return true;
                    }
                    else if(now - chompi_press_time_ < kChompiHoldMs)
                    {
                        // Taps (controls-33, Dec 5, Steve: "yea with 1,2,4,5"):
                        // the verb is on CHOMPI, the noun is the key. One tap
                        // = bring here (the keys with a sound blink; tap one
                        // and its sound comes to CHOMPI). Two = send out
                        // (CHOMPI blinks; a tap on a dark key saves there, a
                        // 2 s hold over a lit key writes over it, or clears
                        // it with CHOMPI empty). Three = hands-free (it was
                        // two in controls-32). Taps count when each comes
                        // within kDoubleTapMs of the last; each one switches
                        // the lights at once, so a quick tap, then a key,
                        // works.
                        if(chompi_taps_ > 0 && now - last_chompi_tap_time_ <= kDoubleTapMs)
                            chompi_taps_++;
                        else
                            chompi_taps_ = 1;
                        last_chompi_tap_time_ = now;
                        engine_->KnobsToSound(); // controls-115: the knobs back to the sound
                        // controls-41 (Dec 7, Steve: "yes", to: one tap,
                        // then a dark key saves, a lit key brings, a 2 s
                        // hold over a lit key writes over it; two taps
                        // clear CHOMPI back to the theremin): the second
                        // tap only closes the pick window, and the clear
                        // waits out the third tap's window (TickHolds), so
                        // three taps still arm hands-free with CHOMPI as
                        // it was.
                        if(chompi_taps_ == 2)
                        {
                            select_armed_until_ = 0;
                            HideTimingDisplay();
                        }
                        else if(chompi_taps_ == 1 && ChompiOffersLoop())
                        {
                            // controls-81 (Steve Dec 17: "instead of chompi
                            // then yellow to save loop, instead tapping
                            // chompi blinks blue if there's a sample to
                            // save, green if there's a loop to save, else
                            // white. if both ... it picks the most recently
                            // edited one", "Add to 81"): an unkept loop goes
                            // out from CHOMPI's own tap, CHOMPI blinking
                            // green; yellow is no longer part of saving.
                            // The tap still puts the knobs on CHOMPI's sound
                            // (controls-34); the blink says what a key saves.
                            FocusSample();
                            OpenLoopSend(now, false);
                            chompi_taps_ = 1; // a second tap still counts
                        }
                        else if(chompi_taps_ == 1)
                        {
                            // controls-34 (Steve: "yeah"): touching CHOMPI
                            // brings its sound back under the knobs.
                            FocusSample();
                            send_loop_ = false;
                            pick_mode_ = PickMode::BRING;
                            select_armed_until_ = now + kSelectWindowMs;
                            select_shown_at_ = now; // lit at once (controls-18)
                            // The wave on the white keys goes away, so the
                            // keys show only lit = full, dark = empty
                            // (Dec 4, Steve: "why black only??"). A trim
                            // knob turn brings it back.
                            HideTimingDisplay();
                        }
                        else
                        {
                            chompi_taps_ = 0;
                            select_armed_until_ = 0;
                            if(!engine_->IsLoopRecording() && !engine_->IsLoopArmed())
                            {
                                engine_->CancelPreroll();
                                // controls-83: no take over a playing loop,
                                // hands-free either (amber; pause it first).
                                if(LoopHeard())
                                {
                                    Nope(kPthChompi, true);
                                    return true;
                                }
                                engine_->ArmHandsFree(PickRecordSource());
                                loop_picked_ = false;
                                return true;
                            }
                        }
                    }
                    // A long hold that did not start a recording (e.g. the
                    // temp buffer filled first) is neither tap nor record.
                    // A tap's pre-roll is thrown away.
                    engine_->CancelPreroll();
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
                    // Hold blue + a white key (controls-23): that loop
                    // layer, the first loop on the leftmost key. Plays
                    // nothing.
                    if(loop_held_)
                    {
                        const int w = white_key_num[buttonID] - 1;
                        if(w >= 0 && w < engine_->GetLoopLayerCount())
                        {
                            // controls-76 (Steve Dec 16): a tap picks the
                            // layer, a double tap deletes it. No mute.
                            loop_peeled_ = true; // yellow's release: no tap
                            layer_key_ = (int)buttonID;
                            const bool twice = w == layer_key_idx_
                                               && now - layer_key_time_ < kDoubleTapMs;
                            layer_key_idx_ = w;
                            layer_key_time_ = twice ? 0 : now;
                            FocusLoop();
                            EndBend(); // controls-47: another pick snaps the bend
                            if(twice && engine_->RemoveLevel(w))
                                sel_layer_ = -1;
                            else
                                sel_layer_ = w;
                            SyncVolumeKnob();
                            return true;
                        }
                    }
                    // A key press after CHOMPI taps is a sound moving, not
                    // a note (it plays nothing: Dec 3, Steve). controls-33:
                    // after one tap it brings the key's sound to CHOMPI at
                    // once (a dark key empties CHOMPI); after two it sends
                    // CHOMPI's sound out: a dark key takes it at once, a lit
                    // key only after a 2 s hold (TickHolds), so a stray tap
                    // never wipes a sound. The release still queues a
                    // note-off, a no-op with no voice on this key.
                    if(now < select_armed_until_)
                    {
                        select_armed_until_ = 0; // consumed
                        chompi_taps_ = 0;
                        gesture_key_ = (int)buttonID;
                        if(timing_on_)
                            StartTimingFade();
                        const int slot = (int)midi - 48;
                        if(slot < 0 || slot >= 25)
                            return true;
                        store_lwin_ = false;
                        if(pick_mode_ == PickMode::LOOPS)
                        {
                            LoopWinKey(slot, (int)buttonID);
                            return true;
                        }
                        if(pick_mode_ == PickMode::BRING)
                        {
                            // controls-41: one CHOMPI tap, then the key
                            // says what. controls-111 (Steve Dec 30: "the
                            // depends on what chompi holds seems way too
                            // complicated"; "Build 111"): one rule for a lit
                            // key, whatever CHOMPI holds: a quick tap brings
                            // its sound (KeyTap, on the release), a 2 s hold
                            // puts CHOMPI's sound over it (CHOMPI empty: it's
                            // cleared). The drain starts only once it can't
                            // be a tap.
                            if(engine_->SlotHasRecording(slot))
                            {
                                store_pending_ = true;
                                store_bring_ = true;
                                store_key_ = (int)buttonID;
                                store_slot_ = slot;
                                store_key_time_ = now;
                                store_keep_ = CanKeep();
                                store_loop_ = false;
                                SendHoldColours(slot, send_old_, send_new_);
                                return true;
                            }
                            // controls-68 (Steve Dec 15: "long press or short
                            // press on dark key both save"): a dark key saves
                            // the moment it's pressed (controls-62 waited 1 s
                            // and a quick tap emptied CHOMPI to the theremin;
                            // two CHOMPI taps still do that).
                            KeepOnDarkKey(slot, (int)buttonID);
                            return true;
                        }
                        // controls-41: after CHOMPI, then yellow, it's the loop
                        // going out (over a lit key only, never a clear).
                        const bool can_send = SendCan();
                        // controls-83 (Steve Dec 18: "i think we lost the
                        // ability to delete a sample b/c of the loop
                        // overloading"; "Fixes"): in the loop's window only
                        // its own key takes the loop over its sound; any
                        // other lit key held 2 s is cleared, as with no loop.
                        const bool own_key = !send_loop_ || slot == engine_->GetLoopPad();
                        if(engine_->SlotHasRecording(slot) && !own_key)
                        {
                            store_pending_ = true;
                            store_bring_ = true;
                            store_key_ = (int)buttonID;
                            store_slot_ = slot;
                            store_key_time_ = now;
                            store_keep_ = false;
                            store_loop_ = false;
                            SendHoldColours(slot, send_old_, send_new_);
                            return true;
                        }
                        if(engine_->SlotHasRecording(slot))
                        {
                            if(send_loop_ && !can_send)
                            {
                                Nope((int)led_map[buttonID], false);
                                return true;
                            }
                            // Over a sound (or, CHOMPI empty, clearing it):
                            // the key drains, then fills, while held.
                            // controls-81: the loop's window opens from a
                            // single CHOMPI tap now, so a quick tap on a lit
                            // key still brings its sound, as after any
                            // CHOMPI tap; but never the loop's own key
                            // (Steve Dec 17: holding it "had effect of
                            // restoring loop and wiping my edits"): there
                            // only a 2 s hold, which keeps the edited loop
                            // over it.
                            store_pending_ = true;
                            store_bring_ = send_loop_ && slot != engine_->GetLoopPad();
                            store_key_ = (int)buttonID;
                            store_slot_ = slot;
                            store_key_time_ = now;
                            store_keep_ = can_send;
                            store_loop_ = send_loop_;
                            SendHoldColours(slot, send_old_, send_new_);
                            return true;
                        }
                        // controls-68: the loop, too, is kept on a dark
                        // key the moment it's pressed.
                        KeepOnDarkKey(slot, (int)buttonID);
                        return true;
                    }
                    // Pressing a key hides the timing display (it lights
                    // the very keys you're playing on) — unless the key
                    // plays the very sound the display is showing (the
                    // temp, or the selected slot in chromatic mode).
                    // Then the display stays for that one playthrough so
                    // the tape head is seen sweeping the trimmed window,
                    // and fades when it ends (Dec 3: before, every key
                    // press hid it, so the playhead of a sample was
                    // never actually seen).
                    if(timing_on_)
                    {
                        if(!timing_fading_ && KeyPlaysTimingTarget(midi))
                        {
                            timing_persistent_ = false;
                            timing_saw_playhead_ = false;
                            timing_last_playhead_ = 0.f;
                            timing_on_time_ = now;
                        }
                        else
                            StartTimingFade();
                    }
                    // Claim a stream channel for a loop-sourced slot (main
                    // loop file I/O — the ISR must never open a file).
                    // Per-key: a pad with a sound plays its own even while
                    // a new one waits.
                    // A long sound on a key (a long take, or a saved loop
                    // past 7 s) or on CHOMPI (controls-38) plays from the
                    // card. controls-83: a loop's key is a sound; a tap
                    // never touches the looper.
                    const int stream_ch = engine_->ClaimNoteStream(midi);
                    // controls-42: a long sound or loop on this key whose
                    // file won't open is a fault (slow red); an empty pad
                    // in per-key plays nothing (amber), unless the press
                    // starts a loop.
                    if(stream_ch < 0 && engine_->StreamOpenFailed())
                        Fault((int)led_map[buttonID], false);
                    else if(engine_->PadIsSilent(midi) && !engine_->IsLoopArmed()
                            && !engine_->IsLoopRecording())
                        Nope((int)led_map[buttonID], false);
                    engine_->QueueNoteOn((int)buttonID, midi, stream_ch);
                    // controls-87 (Steve Dec 18: "why don't we have edits in
                    // perkey operate on last played sample?", "Build it"):
                    // per-key, the knobs follow the last sample pad played.
                    // Its note starts on its own sound; once the move is done
                    // it's blue, on CHOMPI, with the knobs on its settings.
                    if(engine_->GetPerKeyMode() && !engine_->PadIsSilent(midi))
                        engine_->RequestFocus(engine_->GetSlotForKey(midi));
                }
                else if(released)
                {
                    key_down_[buttonID] = false;
                    if(layer_key_ == (int)buttonID)
                    {
                        layer_key_ = -1;
                        return true;
                    }
                    engine_->QueueNoteOff((int)buttonID);
                    if(gesture_key_ == (int)buttonID)
                        gesture_key_ = -1;
                    if(store_pending_ && store_key_ == (int)buttonID)
                    {
                        // Let go before 2 s: nothing moves, and the key runs
                        // back to how it was (controls-33). controls-41: let
                        // go before the drain starts, after one CHOMPI tap,
                        // and it was a tap: the key's sound comes here.
                        store_pending_ = false;
                        const bool lwin = store_lwin_;
                        store_lwin_ = false;
                        if(store_bring_ && now - store_key_time_ < kBringTapMs)
                        {
                            store_key_ = -1;
                            if(lwin)
                                LoopRestore(store_slot_, (int)buttonID);
                            else
                                KeyTap(store_slot_, (int)buttonID);
                        }
                        else
                            store_key_ = -1; // controls-51: the key snaps back

                    }
                }
                return true;
            }

            // ---- play key (KEY_27, blue) ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_27))
            {
                // controls-41 (Dec 8, Steve: "Move all to blue"): holding
                // blue is the loop's mixer, as holding yellow was: the
                // layer keys light, a layer key tap picks and a double
                // tap deletes (controls-76), and knobs turned while it's held set
                // the loop (big knob fade, knob 6 volume; knob 1 bars while
                // stopped, controls-44).
                // The tap acts on the release, so a hold never stops the
                // loop first.
                if(pressed)
                {
                    play_held_ = true;
                    play_press_time_ = now;
                    select_armed_until_ = 0; // a CHOMPI window just closes
                    chompi_taps_ = 0;
                    loop_held_ = true;
                    loop_press_time_ = now;
                    loop_turned_ = false;
                    loop_peeled_ = false;
                    peel_acc_ = 0;
                    bars_acc_ = 0;
                    bars_turned_ = false;
                    if(yellow_down_ && now - yellow_press_time_ <= kChordGapMs)
                        StartChord(now);
                }
                else if(released)
                {
                    play_held_ = false;
                    loop_held_ = false;
                    if(chord_)
                    {
                        loop_peeled_ = false;
                        loop_turned_ = false;
                        if(!yellow_down_) FinishChord(now);
                        return true;
                    }
                    const bool gesture = loop_peeled_ || loop_turned_ || bars_turned_;
                    loop_peeled_ = false;
                    loop_turned_ = false;
                    // A tap plays / pauses. A hold that turned a knob or
                    // touched a layer, or held long enough to show the
                    // layers, does nothing. A loop peeled to silence is no
                    // loop (controls-21).
                    const uint32_t tap_max = engine_->GetLoopLayerCount() > 0 ? kLayerShowMs : kTapMaxMs;
                    if(!gesture && now - play_press_time_ < tap_max)
                    {
                        // controls-42: no loop to play or stop (none, still
                        // armed, or every layer off): blue blinks amber.
                        if(engine_->IsLoopEmpty() || engine_->IsLoopSilent() || engine_->IsLoopArmed())
                            Nope(kPthPlay, true);
                        else
                            engine_->ToggleLoopPlay();
                    }
                }
                return true;
            }

            // ---- loop key (KEY_28, yellow) ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::KEY_28))
            {
                if(pressed)
                {
                    yellow_down_ = true;
                    if(play_held_ && now - play_press_time_ <= kChordGapMs)
                    {
                        yellow_press_time_ = now;
                        StartChord(now);
                        return true;
                    }
                    // CHOMPI, yellow, then yellow again: the send ends
                    // and this press does nothing else.
                    // controls-41 (Dec 8, Steve: "hold yellow for song
                    // record sgtm"): a yellow hold of 1 s records the song,
                    // so every press is timed.
                    yellow_press_time_ = now;
                    yellow_holding_ = true;
                    yellow_song_hold_ = false;
                    yellow_knob_ = false;
                    // controls-81 (Steve Dec 17: CHOMPI's tap now says
                    // what it will save; "Add to 81"): yellow is no longer
                    // part of saving. Pressed while CHOMPI blinks green for
                    // the loop, it only closes the window (so an old CHOMPI,
                    // yellow habit can't start a layer by surprise).
                    // controls-89: and so does the loops' window.
                    if(now < select_armed_until_ && (send_loop_ || pick_mode_ == PickMode::LOOPS))
                    {
                        select_armed_until_ = 0;
                        chompi_taps_ = 0;
                        loop_swallow_ = true;
                        yellow_holding_ = false;
                        return true;
                    }
                    // Any other window just closes and yellow is the
                    // loop's own key.
                    select_armed_until_ = 0;
                    chompi_taps_ = 0;
                    // controls-80 (Steve Dec 17: "it would be nice if it
                    // changed color on press instead of release"): yellow
                    // shows at once what the tap will do. The tap itself
                    // still acts on the release (a hold is the song, hold
                    // + knob 1 the beat strength).
                    yellow_preview_ = YellowTapPreview();
                }
                else if(released)
                {
                    yellow_down_ = false;
                    if(chord_)
                    {
                        yellow_holding_ = false;
                        yellow_knob_ = false;
                        loop_swallow_ = false;
                        if(!play_held_) FinishChord(now);
                        return true;
                    }
                    yellow_holding_ = false;
                    yellow_knob_ = false;
                    if(yellow_song_hold_)
                    {
                        // The hold started the song; letting go keeps it
                        // recording (a tap ends it).
                        yellow_song_hold_ = false;
                        loop_swallow_ = false;
                        return true;
                    }
                    if(loop_swallow_)
                    {
                        loop_swallow_ = false;
                        return true;
                    }
                    // controls-41 (Dec 8): the mixer moved to blue; yellow
                    // let go between 0.5 and 1 s does nothing (the red fill
                    // runs back), and 1 s records the song (TickHolds).
                    if(now - yellow_press_time_ < kLayerShowMs)
                    {
                        // A tap, on the release as ever: arm / layer
                        // (a first take closes itself, controls-49); two quick taps clear a stopped loop. A tap
                        // while the song records ends it.
                        if(engine_->IsSongRecording())
                            engine_->StopSong();
                        else if(engine_->LoopLocked() && !engine_->IsLoopReopening())
                        {
                            // controls-80 (Steve Dec 17: "if it is doing a
                            // save and paused on i/o, it should indicate
                            // this is happening"): the loop is busy (a layer
                            // just closing and being folded, a level fading
                            // out, the loop going to a key): yellow keeps
                            // its press colour while it waits, and the tap
                            // runs the moment the loop is free, up to 2 s;
                            // past that, the amber "can't".
                            if(!yellow_pending_)
                            {
                                yellow_pending_ = true;
                                yellow_pending_t0_ = now;
                            }
                        }
                        else
                            LoopTap(now);
                    }
                }
                return true;
            }

            // ---- knob pushes ----
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_3_SW))
            {
                // Knob 4 (FX) push: a tap steps to the next effect; a
                // ~2 s hold resets all FX, like the other knobs.
                // Hold-and-rotate (turn while held) adjusts the echo
                // delay time / filter resonance / warble depth instead —
                // it suppresses the step and the reset for that hold.
                // controls-51 (Steve Dec 14: "tap there would reset too"):
                // one dial of effects; a tap goes back to dry, with a
                // short flash. No pages, no press-and-turn.
                if(pressed)
                    KnobPress(3, now);
                else if(released)
                {
                    if(KnobRelease(3, now) && !engine_->IsBaking())
                    {
                        // controls-101: under held blue with no layer
                        // tapped, there is no effect to reset: amber.
                        if(loop_held_ && TrimLayer() < 0)
                        {
                            loop_peeled_ = true;
                            Nope(4, true);
                        }
                        else
                            TapReset(3, now);
                    }
                }
                return true;
            }
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_6_SW))
            {
                // Knob 6 (volume) is momentary press-and-turn (Steve
                // Dec 1, replacing the tap-to-toggle): turn without
                // pressing = master volume; turn while pressed = the
                // contextual second target (loop volume while a loop is
                // playing, sample volume for the selected slot when it
                // isn't). There is NO mode state anymore — release goes
                // back to master, so the knob can never get stuck in
                // the wrong mode. The knob syncs to the new target's
                // value on press and back to master on release, so it
                // never jumps the volume. A ~1 s hold without turning
                // resets ALL THREE volume targets (master .7, loop .8,
                // sample 1.0); a turn while held cancels the reset, as
                // for every knob.
                if(pressed)
                {
                    KnobPress(5, now);
                    SyncVolumeKnob();
                }
                else if(released)
                {
                    // controls-76 (Steve Dec 16: "only tap should reset"):
                    // a press with no turn is the tap; no hold reset.
                    if(KnobRelease(5, now))
                        TapReset(5, now);
                    SyncVolumeKnob();
                }
                return true;
            }

            // Knob 2 / knob 3 push (ENC_1_SW / ENC_2_SW — the pushes are
            // wired one position over from the knobs, same as TAPE's
            // attack/decay knobs). controls-39 (Dec 5, Steve: "Switch
            // it"): press and turn is the knob's second setting, like
            // knobs 1, 4, 5 and 6 — knob 2 the fade in, knob 3 the fade
            // out. A plain turn trims; a tap does nothing; a ~2 s hold
            // without a turn resets the knob. (A tap used to flip both
            // knobs to the fades for 5 s: a hidden mode with a timer.)
            // The fade view starts on the first pressed turn (the turn
            // handler) and ends when both knobs are let go.
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_1_SW)
               || buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_2_SW))
            {
                const int k = (buttonID
                               == static_cast<uint16_t>(Hardware::SwId::ENC_1_SW))
                                  ? 1 : 2;
                if(pressed)
                    KnobPress(k, now);
                else if(released)
                {
                    // controls-51 (Steve Dec 14: "that's probably ok.
                    // reseting trim is recoverable. we always want a
                    // flash"): a tap resets the knob, a short flash. Dead
                    // while blue is held, like the turn.
                    const bool ktap = KnobRelease(k, now);
                    // controls-115 (Steve Dec 31: "pressing them should
                    // blink if its reseting"): on the loop or layer they
                    // shape, a tap puts that knob back (2 tidied, 3 his
                    // hits), with the tap's flash; already there, nothing.
                    if(ktap && (LoopKnobs() || (loop_held_ && BlueShapes())))
                    {
                        if(loop_held_) loop_peeled_ = true;
                        if(engine_->ResetPattern(k + 1))
                        {
                            engine_->KnobsToLoop();
                            reset_flash_until_[k] = now + kTapFlashMs;
                            reset_flash_len_[k] = kTapFlashMs;
                            // controls-117: near white (syncopated) a white
                            // blink wouldn't show, so it starts dark
                            reset_dark_first_[k] = k == 1 && knob2_whitish_;
                        }
                    }
                    else if(ktap && TrimOnLoop())
                    {
                        if(loop_held_) loop_peeled_ = true; // controls-82: still a gesture under blue
#if KID_LAYER_TRIM
                        // controls-79: a tap under blue puts the layer's
                        // start (knob 2) or length (knob 3) back as played.
                        const int L = TrimLayer();
                        if(L >= 0 && engine_->GetLayerStartBar(L) >= 0)
                        {
                            loop_peeled_ = true;
                            const bool ok = k == 1 ? engine_->ResetLayerStart(L) : engine_->ResetLayerRepeat(L);
                            if(ok)
                            {
                                reset_flash_until_[k] = now + kTapFlashMs;
                                reset_flash_len_[k] = kTapFlashMs;
                            }
                        }
#endif
                    }
                    else if(ktap)
                    {
                        int slot = -1;
                        if(GetTrimTarget(&slot) != TrimTarget::NONE)
                            TapReset(k, now);
                    }
                    if(trim_is_envelope_ && !knob_hold_[1].held
                       && !knob_hold_[2].held)
                    {
                        trim_is_envelope_ = false; // back to trimming
                        SyncTrimKnobs(true);
                    }
                }
                return true;
            }

            // Knob 1 / knob 5 pushes (ENC_4_SW / ENC_5_SW): no tap
            // action — a ~2 s hold resets the knob, and hold-and-turn
            // is the knob's second setting.
            // NOTE: ENC_5_SW is a macro (= 4, the big purple knob's push
            // comes from the encoder itself, not the shift register),
            // so it is used bare here, not as Hardware::SwId::ENC_5_SW.
            if(buttonID == static_cast<uint16_t>(Hardware::SwId::ENC_4_SW)
               || buttonID == ENC_5_SW)
            {
                const int k = (buttonID
                               == static_cast<uint16_t>(Hardware::SwId::ENC_4_SW))
                                  ? 0 : 4;
                if(pressed)
                    KnobPress(k, now);
                else if(released)
                {
                    // controls-51 (Steve Dec 14: "it stays bent until you
                    // reset, then it's back on key"): a tap on knob 1
                    // puts CHOMPI's sound back in tune, a short flash.
                    // Steve Dec 14 ("agree about purple"): a tap on the
                    // purple knob is its 3 s hold, quicker: the loop's
                    // speed back to normal (or the picked layer's bend).
                    const bool tap = KnobRelease(k, now);
                    if(tap && k == 0 && loop_held_)
                    {
                        // controls-79: a tap on knob 1 under blue puts the
                        // layer's pitch back as recorded.
                        const int L = TrimLayer();
                        loop_peeled_ = true;
                        if(L < 0) Nope(kPthKnob1, true); // controls-101: no layer tapped
                        else if(engine_->SetLayerShift(L, 0))
                        {
                            reset_flash_until_[0] = now + kTapFlashMs;
                            reset_flash_len_[0] = kTapFlashMs;
                        }
                    }
                    if(tap && k == 0 && !loop_held_ && !KnobOneIsTempo()
                       && (engine_->TempWaiting() || SynthPicked())) // controls-95
                        TapReset(0, now);
                    if(tap && k == 4 && PurpleIsTempo())
                    {
                        tempo_pos_ = .5f; // controls-78: 100 BPM
                        engine_->SetTempoBpm(60.f + tempo_pos_ * 80.f);
                        reset_flash_until_[4] = now + kTapFlashMs;
                        reset_flash_len_[4] = kTapFlashMs;
                    }
                    else if(tap && k == 4 && !engine_->IsLoopEmpty())
                        TapReset(4, now);
                }
                return true;
            }

            // Everything else is inert: the toggle switch (polled in Draw),
            // the NC positions.
            return true;
        }

        bool OnEncoderTurned(uint16_t encoderID,
                             int16_t  turns,
                             uint16_t stepsPerRevolution) override
        {
            (void)stepsPerRevolution;
            if(encoderID > 5)
                return true;
            // controls-32: the effect is being baked in (a moment): hands off.
            if(encoderID == 3 && engine_->IsBaking())
                return true;
            // controls-80: knob 4 under blue changes a layer: the turn is
            // the gesture, so blue's release doesn't play or pause.
            if(encoderID == 3 && loop_held_)
            {
                loop_peeled_ = true;
                // controls-101 (Steve Dec 22): no layer tapped, no effect,
                // on the loop or on CHOMPI's sound: an amber blink.
                if(TrimLayer() < 0)
                {
                    if(!(nope_.led == 4 && nope_.pth)) Nope(4, true);
                    return true;
                }
            }
            // A turn while the knob is held means "adjusting", not
            // "resetting": it suppresses the ~2 s reset for this hold
            // (and, for knob 4, the page cycle and the bypass — the
            // hold-and-rotate gesture).
            if(knob_hold_[encoderID].held)
            {
                KnobHold& h = knob_hold_[encoderID];
                // controls-40 (Dec 7, study): a press that lands while the
                // knob is already turning (under ~0.3 s before the first
                // click) is a stray push, not press-and-turn: the turn
                // stays a plain turn for this hold.
                if(!h.turned
                   && daisy::System::GetNow() - h.time < kKnobPressLeadMs)
                {
                    h.plain = true;
                    if(encoderID == 5) SyncVolumeKnob();
                }
                h.turned = true;
            }
            // Speed sensitive (controls-15, Dec 4, Steve: "can the
            // knob(s) be speed sensitive?"): a fast spin moves up to 4x as
            // far per click. (controls-48: no stepped knob gesture is left.)
            {
                // controls-55 (Dec 14, Steve: "volume seems to drop to zero
                // sometimes ... i have to dial it back up"): not the volume
                // knob. Its clicks are already 3x, so a brisk twist (4x on
                // top) took it from where it boots to silent in 6 clicks.
                const int mult = encoderID == 5 ? 1
                                 : KnobAccel(encoderID, turns, daisy::System::GetNow());
                turns = (int16_t)(turns * mult);
                knob_mult_ = mult;
            }
            // ui.h already scales turns (1x for the two pitch knobs, 3x for
            // the rest); .01 per increment.
            // controls-46 (Steve: "Sounds right"): a turn on a sound
            // brought from a key is an unsaved edit, so CHOMPI breathes.
            // controls-95: on the sound being played even right after a
            // loop or layer was made (knob 4's rule since controls-94).
            if(!loop_held_ && !yellow_holding_ && !yellow_knob_
               && encoderID <= 3
               && !(encoderID == 0 && KnobOneIsTempo()))
                engine_->MarkTempEdited();
            if(encoderID == 0 && loop_held_)
            {
                // controls-79 (Steve Dec 16: "let's try it on the layers
                // under blue press and i'll see how i like it"): hold blue
                // + knob 1 moves the picked (or newest) layer's pitch a
                // semitone a click, its length kept; a tap puts it back.
                // (The next loop's bar count, here since controls-44, is
                // gone: a first loop is 2 bars, or closes on his beat.)
                bars_turned_ = true; // the turn was the gesture: no tap
                const int L = TrimLayer();
                if(L < 0)
                {
                    // controls-101: no layer tapped: nothing to shift.
                    if(!(nope_.led == kPthKnob1 && nope_.pth)) Nope(kPthKnob1, true);
                    return true;
                }
                const int s = engine_->GetLayerShift(L) + (turns > 0 ? 1 : -1);
                if(!engine_->SetLayerShift(L, s))
                    Nope(1, true); // an octave each way
                return true;
            }
            if(encoderID <= 2 && LoopKnobs())
            {
                // controls-114 (Steve Dec 30: "maybe the left trim knob
                // cycles though some patterns, and the right changes the
                // density"; "mostly if i make a mistake i want to fix it
                // with knobs"): on a first loop just made, until its first
                // layer, knob 1 steps through its likely lengths, knob 2
                // its patterns (as played to the left, his beat in the
                // middle, even and bounce to the right) and knob 3 how
                // many hits a bar. A click a step; amber at the ends.
                // controls-115 (Steve Dec 31): knob 2 one sweep, as the
                // trim knobs turn on a sound; knobs 2 and 3 stop at their
                // ends without amber ("we may be overdoing it with amber on
                // knobs").
                const int dir = turns > 0 ? 1 : -1;
                const bool ok = encoderID == 0 ? engine_->StepLoopLength(dir)
                                               : engine_->StepPattern(encoderID + 1, dir, (float)turns * kHelpPerTurn);
                if(!ok) Nope(encoderID + 1, true);
                return true;
            }
            if(encoderID == 0)
            {
                if(!KnobOneIsTempo())
                    knob1_show_until_ = daisy::System::GetNow() + 1000;
                // Knob 1 is contextual: tempo while recording a loop,
                // speed/pitch otherwise. Tempo has its own position so the
                // speed doesn't jump when the context changes.
                if(KnobOneIsTempo())
                {
                    tempo_pos_ = daisysp::fclamp(tempo_pos_ + (float)turns * .01f, 0.f, 1.f);
                    ApplyKnob(0);
                }
                else if(!engine_->TempWaiting() && !SynthPicked())
                {
                    // controls-95 (Steve Dec 20: "changing pitch of note
                    // sometimes doesn't work when making loops"): a loop
                    // just made no longer takes knob 1 off the sound; the
                    // loop's pitch is under held blue.
                    // controls-34: the loop's speed is the big knob, so
                    // with the loop under the knobs knob 1 rests.
                    // controls-24: knob 1 edits only what's on CHOMPI (or
                    // the theremin, which isn't a kept sound). Nothing on
                    // CHOMPI: nothing to turn.
                    // Per-key, nothing picked: each key plays at its own
                    // sound's speed, so there is nothing to turn. Pick a
                    // sound with CHOMPI + key first.
                    RestingTurn();
                }
                else
                {
                    // Any turn, pushed or not, bends the pitch freely
                    // (controls-14, Dec 4, Steve: "maybe speed always
                    // changes pitch, but it pre-autotunes. long press
                    // resets to auto tune"). No landing on notes; the
                    // guide shows the note on every turn. Left of the
                    // middle still plays backwards.
                    BendSpeedTurn(turns);
                    pitch_guide_until_ = daisy::System::GetNow() + kPitchGuideHoldMs;
                }
                return true;
            }
            if((encoderID == 1 || encoderID == 2) && loop_held_ && !engine_->IsLoopEmpty())
            {
                // controls-115 (Steve Dec 31, "Build 115"): under held blue,
                // knobs 2 and 3 shape the newest layer, nothing picked or it
                // picked, and the knobs stay on it; an older layer (its take
                // as played is gone) blinks amber.
                loop_peeled_ = true;
                const int dir = turns > 0 ? 1 : -1;
                if(BlueShapes() && engine_->StepPattern(encoderID + 1, dir, (float)turns * kHelpPerTurn))
                    engine_->KnobsToLoop();
                else
                    Nope(encoderID + 1, true);
                return true;
            }
            if((encoderID == 1 || encoderID == 2) && TrimOnLoop())
            {
                // controls-115: a loop brought back, or what's left after
                // the newest layer went, can't be shaped: amber.
                Nope(encoderID + 1, true);
                // controls-82 (Steve Dec 18: "Drop it for now"): layer trim
                // is parked. On a loop, knobs 2 and 3 do nothing and stay
                // dark; layers keep the auto beat from when they were played.
                // Under held blue the turn is still a gesture, so letting go
                // of blue doesn't pause the loop.
                if(loop_held_) loop_peeled_ = true;
#if KID_LAYER_TRIM
                // controls-79 (Steve Dec 16: "i think we mostly just want to
                // change what bar it starts on?", "knob3 could be length",
                // "Queue it for 79"): under held blue, knob 2 moves where the
                // newest (or picked) layer starts, a bar a step, round its
                // take; knob 3 its length, 1, 2 or 4 bars. The keys keep
                // showing the layers (controls-78's beat view is gone).
                // controls-81 (Steve Dec 17: "knob3 should how it repeats"):
                // knob 3 now steps how often the layer repeats, from dry
                // (right = more often: bars, half bar, beat).
                const int L = TrimLayer();
                // controls-81 (Steve Dec 17: "if not active, they should be
                // dark"): a knob that can't move this layer does nothing
                // (and its light is dark).
                if(L < 0 || !(encoderID == 1 ? engine_->CanMoveLayerStart(L) : engine_->CanStepLayerRepeat(L)))
                    return true;
                loop_peeled_ = true; // the turn was the gesture: no tap
                int& acc = trim_acc_[encoderID - 1];
                acc += turns;
                // controls-80: knob 2 a beat every 2 clicks, knob 3 a
                // length every 3.
                const int need = encoderID == 1 ? kBeatClicks : kBarsClicks;
                if(acc < need && acc > -need)
                    return true;
                const int step = acc > 0 ? 1 : -1;
                acc = 0;
                float share = 1.f;
                // controls-80 (Steve Dec 17: "turning knob 2 to the right
                // slides the hit to the left ... pls fix"): right moves the
                // layer's sound later (its start in the take earlier), as if
                // dragging the hit along the loop.
                const bool ok = encoderID == 1 ? engine_->MoveLayerStart(L, -step, &share)
                                               : engine_->StepLayerRepeat(L, step);
                // controls-80 (Steve Dec 17: "at least flash amber if
                // sample has moved off the loop"): the move left most of
                // the layer's sound outside what plays (a drum hit cut
                // out), so the same amber as a knob end: gone too far.
                if(!ok || share < kDropShare)
                    Nope(encoderID == 1 ? 2 : 3, true);
                else
                {
                    // controls-81 (Steve Dec 17: "if active, then turning
                    // knob should give some visual feedback"): each step a
                    // quick white blink, heard or not (a paused loop).
                    reset_flash_until_[encoderID] = daisy::System::GetNow() + kStepFlashMs;
                    reset_flash_len_[encoderID] = kStepFlashMs;
                    // controls-81 (Steve Dec 17: "i can't hear anything
                    // moving around"; "Add the jump to 81"): a quarter
                    // second after the last knob 2 step, the loop jumps to a
                    // beat before the hit, so it is heard landing at once.
                    if(encoderID == 1)
                    {
                        hit_jump_at_ = daisy::System::GetNow() + kHitJumpMs;
                        hit_jump_layer_ = L;
                    }
                }
#endif
                return true;
            }
            if(encoderID == 1 || encoderID == 2)
            {
                // Trim knobs: only if there is a trim target. Turning one
                // recalls the timing display (exactly when you'd trim).
                //
                // Trim page (Steve Dec 3: "the left should control the
                // start offset, and the right should control the end
                // offset"): knob 2 IS the start point and knob 3 IS the
                // end point, both as positions in the recording (0 = the
                // very start, 1 = the very end), and clockwise moves
                // either point RIGHT. Each knob moves only its own point;
                // it stops where it would meet the other one (they can
                // never cross), and because the knob position stops
                // there too, turning back responds on the first click
                // (no dead zone).
                //
                // controls-78: the tape synth on an empty key has no trims.
                if(SynthPicked())
                    return true;
                // Pressed, the turn sets this knob's fade (controls-39);
                // not pressed, it trims. Switch the view to match first.
                {
                    const bool fade = KnobShift(encoderID);
                    if(fade != trim_is_envelope_)
                    {
                        trim_is_envelope_ = fade;
                        if(fade) SyncEnvKnobs(true); else SyncTrimKnobs(true);
                    }
                }
                // Sync first: the target can change between Draws (a
                // fresh recording, a slot select), and a turn must never
                // apply the previous target's positions to the new one.
                if(trim_is_envelope_) SyncEnvKnobs(); else SyncTrimKnobs();
                int slot = -1;
                const TrimTarget target = GetTrimTarget(&slot);
                if(target == TrimTarget::NONE)
                {
                    RestingTurn();
                    return true;
                }
                if(trim_is_envelope_)
                {
                    // Envelope page: attack / decay, clockwise = longer.
                    enc_values_[encoderID] = daisysp::fclamp(
                        enc_values_[encoderID] + (float)turns * .01f, 0.f, 1.f);
                    ApplyKnob((int)encoderID);
                }
                else
                {
                    // Temp / slot / loop: fine steps, start < end always.
                    // (The loop used to move in whole beats; Steve Dec 3:
                    // "same fix for the tape loop".)
                    const float step = (float)turns * kTrimStep;
                    const float before = enc_values_[encoderID];
                    if(encoderID == 1)
                        enc_values_[1] = daisysp::fclamp(
                            enc_values_[1] + step, 0.f,
                            enc_values_[2] - kKidMinTrimWindow);
                    else
                        enc_values_[2] = daisysp::fclamp(
                            enc_values_[2] + step,
                            enc_values_[1] + kKidMinTrimWindow, 1.f);
                    ApplyKnob((int)encoderID);
                    // controls-84 (Steve Dec 18: "trim knobs blink amber at
                    // weird time. should be when hit limit."): a turn that
                    // can't move the point (the file's edge, or start
                    // meeting end) blinks amber; one blink at a time while
                    // he keeps turning into the limit.
                    if(enc_values_[encoderID] == before
                       && !(nope_.led == (int)encoderID + 1 && nope_.pth))
                        Nope((int)encoderID + 1, true);
                }
                RecallTimingDisplay();
                return true;
            }
            if(encoderID == 5 && loop_held_ && LayerPicked())
            {
                // controls-47 (Steve Dec 13: "Drop both"): hold blue, tap a
                // layer, turn black: that layer's volume. It
                // was press-and-turn on black.
                // controls-48: the layer's level as heard, 0 to full.
                // controls-99: up to +12 dB past full (a quiet take made louder)
                {
                    const float before = LayerVolPos(engine_->GetLayerMix(sel_layer_));
                    const float pos = LayerVolStep(before, turns * kLoopVolCoarse);
                    engine_->SetLayerMix(sel_layer_, LayerVolGain(pos)); // controls-76: dB steps (controls-96: 3 dB a click)
                    if(pos == before && turns != 0 && !(nope_.led == kPthVol && nope_.pth))
                        Nope(kPthVol, true); // at either end: amber, as the other knobs do
                }
                loop_turned_ = true;
                return true;
            }
            if(encoderID == 5 && loop_held_)
            {
                // Hold blue + turn knob 6: the loop's volume, any time
                // (controls-32, Dec 5, Steve: "press volume doesn't work
                // on the current loop"; press-and-turn reaches only what's
                // on CHOMPI). The turn is the gesture: no tap on release.
                if(!engine_->IsLoopEmpty())
                {
                    // controls-96 (Steve Dec 20: "volume should be coarser
                    // grained when editing loops"): 3 dB a click, not 1.
                    loop_vol_ = VolGain(VolStep(VolPos(loop_vol_), turns * kLoopVolCoarse)); // controls-76: dB steps
                    engine_->SetLoopVol(loop_vol_);
                }
                loop_turned_ = true;
                return true;
            }
            if(encoderID == 4 && PurpleIsTempo())
            {
                // controls-78: the first take's tempo, armed or recording.
                // controls-99: from where the last loop left it (his tempo).
                tempo_pos_ = daisysp::fclamp((engine_->GetTempoBpm() - 60.f) / 80.f, 0.f, 1.f);
                tempo_pos_ = daisysp::fclamp(tempo_pos_ + (float)turns * .01f, 0.f, 1.f);
                engine_->SetTempoBpm(60.f + tempo_pos_ * 80.f);
                loop_turned_ = true;
                return true;
            }
            if(encoderID == 4 && loop_held_ && LayerPicked())
            {
                // controls-45, under held blue since controls-47 (Steve
                // Dec 13: "Drop both"): hold blue, tap a layer, turn the
                // big knob: that layer's speed bends against the loop,
                // freely while turning, along the same curve as the loop's
                // speed (backwards past the slow end). Letting go of blue
                // (or picking another layer) snaps it to exactly 0.5x, 1x
                // or 2x ("only exact"), so it lines up with the loop again.
                if(!bending_)
                {
                    bending_ = true;
                    bend_layer_ = sel_layer_;
                    bend_pos_ = KidEngine::SignedSpeedToKnob(engine_->GetLayerBend(bend_layer_));
                    bend_start_ = KidEngine::SnapBend(engine_->GetLayerBend(bend_layer_));
                    stop_held_ = false; // controls-80: the loop's stop hold isn't the layer's
                }
                bend_pos_ = PurpleTurn(bend_pos_, turns); // controls-80: stops, short slow zone
                bool rev = false;
                const float m = KidEngine::KnobToSpeed(bend_pos_, &rev);
                engine_->SetLayerBend(bend_layer_, rev ? -m : m);
                loop_peeled_ = true;
                return true;
            }
            if(encoderID == 4 && loop_held_)
            {
                // Hold blue + turn the big knob, nothing picked: rests.
                // (It was the loop fade, controls-29; since controls-48 the
                // fade is the layers' age, Steve Dec 13: "Build it, drop
                // the knob". It peeled layers until controls-23.) The turn
                // still counts as the gesture, so blue's release does
                // nothing. controls-101 (Steve Dec 22, "Yes, amber
                // blink"): it blinks amber, a layer to bend not yet tapped.
                if(!(nope_.led == 5 && nope_.pth)) Nope(5, true);
                loop_peeled_ = true;
                return true;
            }
            if(encoderID == 4 && engine_->IsLoopPaused() && !engine_->IsLoopSilent())
            {
                // Scrub while paused (like TAPE): the playhead follows the
                // knob turns; the stored speed is untouched, so resuming
                // plays at the old speed from the scrubbed position.
                engine_->ScrubLoop((float)turns);
                return true;
            }
            if(encoderID == 5)
            {
                // Knob 6 (volume): the turn target is momentary — held
                // = loop/sample, released = master (GetVolTarget reads
                // the switch live). A stored slot's volume can be up
                // to 3x (auto-balance), so the sample target's knob
                // range is 0..3 while master and loop stay 0..1; the
                // position is the volume on the target's own scale, so
                // syncing to a boosted slot never jumps it.
                int slot = -1;
                const VolTarget target = GetVolTarget(&slot);
                const float maxv = (target == VolTarget::SAMPLE
                                    || target == VolTarget::TEMP) ? 3.f
                                   : 1.f;
                // controls-76 (Steve Dec 16: "Queue dB steps"): master and
                // the keys' level move in even 1 dB steps.
                enc_values_[5] = maxv > 1.f ? daisysp::fclamp(enc_values_[5] + (float)turns * .01f, 0.f, maxv)
                                            : VolStep(enc_values_[5], turns);
                ApplyKnob(5);
                return true;
            }
            if(encoderID == 4)
                enc_values_[4] = PurpleTurn(enc_values_[4], turns);
            else
                enc_values_[encoderID] = daisysp::fclamp(
                    enc_values_[encoderID] + (float)turns * (encoderID == 3 ? kFxDialStep : .01f), 0.f, 1.f);
            ApplyKnob((int)encoderID);
            return true;
        }

    private:
        // Knob acceleration (controls-15): how fast this knob is spinning,
        // from a running average of the time between its clicks. A
        // normal turn (28 ms or more a click) is 1x; only a real spin
        // gets more: 2x under 28 ms, 3x under 20 ms, 4x under 14 ms.
        // Turning the other way, or a pause, starts over at 1x, so
        // fine adjustment back and forth is never sped up.
        int KnobAccel(uint16_t id, int16_t turns, uint32_t now)
        {
            KnobSpin& k = knob_spin_[id];
            const int dir = turns > 0 ? 1 : -1;
            const uint32_t dt = now - k.last_ms;
            if(dir != k.dir || dt > kAccelResetMs)
                k.avg_ms = (float)kAccelResetMs;
            else
                k.avg_ms = .5f * k.avg_ms + .5f * (float)dt;
            k.dir = dir;
            k.last_ms = now;
            if(k.avg_ms < 14.f) return 4;
            if(k.avg_ms < 20.f) return 3;
            if(k.avg_ms < 28.f) return 2;
            return 1;
        }
        struct KnobSpin
        {
            uint32_t last_ms = 0;
            float avg_ms = 200.f;
            int dir = 0;
        };
        KnobSpin knob_spin_[6];
        uint32_t seen_dry_restore_ = 0; // controls-63
        int knob_mult_ = 1; // the last turn's speed-up (1..4), for knob 1's note grid
        static const uint32_t kAccelResetMs = 200;
        // controls-74 (Steve Dec 15: "how do i know if i'm at half
        // speed? is purple quantized?", then "yes"): purple stops at
        // exactly half, normal and double speed. A turn that crosses one
        // lands on it with a quick white flash on the two purple lights,
        // and the next click in the same turn stays there, so it's easy
        // to land on.
        // controls-80 (Steve Dec 17: "Bring it back for 80"), for the
        // whole loop and a picked layer's bend alike:
        //  - the same stops backwards: 0.5x, 1x and 2x in reverse (2x is
        //    the knob's end), with the same flash;
        //  - the slow zone between 0.5x forward and 0.5x reverse is
        //    kSlowClicks clicks each side (0.5x, 0.19x, 0.07x, 0.03x,
        //    0.01x, then reverse 0.03x, 0.07x, 0.19x, 0.5x), not ~40;
        //  - a quick spin (the knob's speed-up at kSlowJumpMult or more,
        //    clicks under ~28 ms apart) jumps straight across it, from
        //    0.5x to 0.5x the other way; a slow turn still crawls through.
        static constexpr int kSlowClicks = 4;
        static constexpr int kSlowJumpMult = 2;
        // Slow zone grid point i, 0..2*kSlowClicks: 0 = 0.5x reverse,
        // kSlowClicks = 0.01x forward, 2*kSlowClicks = 0.5x forward.
        static float SlowGrid(int i)
        {
            const float re = KidEngine::kSpeedRevEdge;
            if(i >= kSlowClicks)
                return re + (float)(i - kSlowClicks) * (KidEngine::kSpeedHalfEdge - re) / (float)kSlowClicks;
            return re - (float)(kSlowClicks - i) * (.35f * re) / (float)kSlowClicks;
        }
        static float PurpleStep(float v, int dir, bool fast)
        {
            const float lo = SlowGrid(0), hi = SlowGrid(2 * kSlowClicks);
            const bool inside = dir < 0 ? (v > lo + 1e-4f && v <= hi + 1e-4f)
                                        : (v < hi - 1e-4f && v >= lo - 1e-4f);
            if(!inside)
                return daisysp::fclamp(v + (float)dir * .01f, 0.f, 1.f);
            if(fast)
                return dir < 0 ? lo : hi;
            if(dir > 0)
            {
                for(int i = 0; i <= 2 * kSlowClicks; i++)
                    if(SlowGrid(i) > v + 1e-4f) return SlowGrid(i);
                return hi;
            }
            for(int i = 2 * kSlowClicks; i >= 0; i--)
                if(SlowGrid(i) < v - 1e-4f) return SlowGrid(i);
            return lo;
        }
        float PurpleTurn(float v, int16_t turns)
        {
            const float re = KidEngine::kSpeedRevEdge;
            const float kStops[6] = {0.f, re * .35f, re * .65f, KidEngine::kSpeedHalfEdge, .5f, 1.f};
            const int dir = turns > 0 ? 1 : -1;
            const bool fast = knob_mult_ >= kSlowJumpMult;
            const uint32_t now = daisy::System::GetNow();
            if(dir != stop_dir_) stop_held_ = false;
            stop_dir_ = dir;
            for(int i = 0; i < (turns > 0 ? turns : -turns); i++)
            {
                if(stop_held_) // just landed: this click stays on the stop
                {
                    stop_held_ = false;
                    continue;
                }
                const float n = PurpleStep(v, dir, fast);
                // The first stop the click crosses (or lands on) wins.
                float land = n;
                for(float st : kStops)
                    if(dir > 0 ? (st > v + 1e-4f && st <= n + 1e-4f && st < land + 1e-4f)
                               : (st < v - 1e-4f && st >= n - 1e-4f && st > land - 1e-4f))
                        land = st;
                bool hit = false;
                for(float st : kStops)
                    if(fabsf(land - st) < 1e-4f && fabsf(v - st) >= 1e-4f)
                    {
                        land = st;
                        hit = true;
                    }
                if(hit)
                {
                    stop_held_ = true;
                    reset_flash_until_[4] = now + kStopFlashMs;
                    reset_flash_len_[4] = kStopFlashMs;
                }
                v = land;
            }
            return v;
        }
        bool stop_held_ = false;
        int stop_dir_ = 0;
        static const uint32_t kStopFlashMs = 80;
        // Knob 1 turn. controls-51 (Steve Dec 14: "maybe knob bends and it
        // stays bent until you reset, then it's back on key", "whatever
        // sounds good is fine"): a free, smooth bend, a quarter semitone a
        // slow click (more on a fast spin, more below 0.5x), gliding in the
        // engine. No notes, no octaves, nothing to snap to. It stays where
        // it is left; a tap on knob 1 (or the 3 s hold) puts it back in
        // tune. Left of the middle still plays backwards.
        void BendSpeedTurn(int16_t turns)
        {
            bool rev = false;
            const float mag = KidEngine::KnobToSpeed(enc_values_[0], &rev);
            float p = KidEngine::TunePathFromSpeed(rev ? -mag : mag);
            if(enc_values_[0] == bend_knob_)
                p = tune_p_;
            const int dir = turns > 0 ? 1 : -1;
            const int n = turns > 0 ? turns : -turns;
            // controls-43 (Steve Dec 9): 4x for a take in memory, 2x for
            // one from the card. Reverse still stops at 2x.
            const float top_p = KidEngine::TunePathFromSpeed(engine_->KnobOneTopSpeed());
            const float p_before = p;
            for(int i = 0; i < n; i++)
                p = KidEngine::BendStep(p, dir, top_p);
            // controls-57 (Steve Dec 14: "i can't tune a reverse sound.
            // always flashing between two keys"): the quarter-note clicks
            // keep to the sound's in-tune grid on both sides. Crossing into
            // reverse used to land off it (the reverse side is measured
            // from another point), so no click there ever landed on a note.
            p = OnTuneGrid(p);
            if(p > top_p) p -= .25f; // the grid rounded past the top
            if(fabsf(p - p_before) < 1e-4f)
            {
                Nope(kPthKnob1, true); // controls-43: at either end
                return;
            }
            if(!settle_pending_) settle_from_p_ = p_before;
            settle_pending_ = true;
            settle_at_ = now_ + kSettleDelayMs;
            SetBendP(p);
        }
        void SetBendP(float p)
        {
            tune_p_ = p;
            enc_values_[0] = KidEngine::SignedSpeedToKnob(KidEngine::SpeedFromTunePath(p));
            ApplyKnob(0);
            bend_knob_ = enc_values_[0];
        }
        // controls-64 (Steve Dec 15: "it never really seems possible to tune
        // it perfectly", "give visual feedback when you actually tune to a
        // note. maybe green for a sec"): once knob 1 stops turning, a pitched
        // sound slides (the engine's ~40 ms glide) onto the nearest note and
        // knob 1 shows green for a second. If the nearest note is where the
        // turn started, it goes on to the next note the turn's way, so slow
        // single clicks step by notes. Below 0.5x and unpitched: as before.
        void TickSettle()
        {
            if(!settle_pending_ || (int32_t)(now_ - settle_at_) < 0) return;
            settle_pending_ = false;
            float base;
            const float sp = KidEngine::SpeedFromTunePath(tune_p_);
            if(enc_values_[0] != bend_knob_ || KnobOneIsTempo() || !engine_->GetGuideBaseMidi(&base)
               || fabsf(sp) < KidEngine::kBendFineFrom - .0001f)
                return;
            const bool rev = sp < 0.f;
            const float sg = rev ? -1.f : 1.f;
            const float a = sg * (tune_p_ + (rev ? KidEngine::kTuneRevGap : 0.f));
            const float at = KidEngine::TunePathFromSpeed(TunedSpeed());
            float g = at + roundf(a - at);
            const float a0 = sg * (settle_from_p_ + (rev ? KidEngine::kTuneRevGap : 0.f));
            const float d = (tune_p_ - settle_from_p_) * sg; // the turn's way, on this side
            if(settle_from_p_ * sg > 0.f && fabsf(g - a0) < .01f && fabsf(d) > .01f)
                g += d > 0.f ? 1.f : -1.f;
            const float top = rev ? KidEngine::kTuneTop
                                  : KidEngine::TunePathFromSpeed(engine_->KnobOneTopSpeed());
            while(g > top + .001f) g -= 1.f;
            if(KidEngine::SpeedFromTunePath(g) < KidEngine::kBendFineFrom - .0001f) g += 1.f;
            SetBendP(rev ? -g - KidEngine::kTuneRevGap : g);
            knob1_green_until_ = knob1_show_until_ = now_ + 1000;
        }
        // The in-tune speed (1x when the pitch isn't known).
        float TunedSpeed() const
        {
            float base = 0.f;
            return engine_->GetGuideBaseMidi(&base) ? KidEngine::TunedSpeedForBase(base) : 1.f;
        }
        // controls-57: a bend position moved onto the quarter-note grid
        // that holds the in-tune speed, forward or backwards, where the
        // clicks are quarter notes (from 0.5x up). Lower it's a growl.
        float OnTuneGrid(float p) const
        {
            const float sp = KidEngine::SpeedFromTunePath(p);
            if(fabsf(sp) < KidEngine::kBendFineFrom - .0001f) return p;
            const bool rev = sp < 0.f;
            const float a = rev ? -p - KidEngine::kTuneRevGap : p;
            const float at = KidEngine::TunePathFromSpeed(TunedSpeed());
            float g = at + .25f * roundf((a - at) * 4.f);
            g = daisysp::fclamp(g, 0.f, rev ? KidEngine::kTuneTop : KidEngine::kTuneTop4);
            return rev ? -g - KidEngine::kTuneRevGap : g;
        }
        // Knob 1's position for the keys' pitch, applied at once (no
        // landing on a note pending from an earlier turn).
        void SetKeysSpeedKnob(float v)
        {
            enc_values_[0] = v;
            engine_->SetSpeedKnob(v);
        }

        // Knob 1 is the tempo knob only while the first take of a loop is
        // armed or recording. While layering (overdub) the loop's length
        // is fixed, so knob 1 stays the keys' pitch (Dec 3, Steve: fix,
        // to match TAPE).
        // controls-78 (Steve Dec 16: "let's keep metronome and loop speed
        // on purple and those lights"): the tempo moved to the purple knob,
        // so knob 1 is only ever the pitch.
        bool KnobOneIsTempo() const { return false; }
        bool PurpleIsTempo() const
        {
            return engine_->GetLoopState() == KidLoopState::RECORDING
                || engine_->IsLoopArmed();
        }
        void ApplyKnob(int k)
        {
            switch(k)
            {
                case 0:
                    // Knob 1 is contextual: tempo while a loop is being
                    // recorded (its own position), speed otherwise.
                    engine_->SetSpeedKnob(enc_values_[0]);
                    break;
                case 1:
                case 2:
                {
                    if(trim_is_envelope_)
                    {
                        // Envelope page: knob 2 = attack, knob 3 = decay,
                        // for the temp or the selected slot. The loop has
                        // no envelope (it is a mix, not a voice), so the
                        // knobs do nothing while one is playing. The temp
                        // needs no save (its envelope rides along when it
                        // is stored); a slot saves, debounced.
                        int slot = -1;
                        const EnvTarget target = GetEnvTarget(&slot);
                        if(target == EnvTarget::TEMP)
                        {
                            if(k == 1)
                                engine_->SetTempAttack(
                                    KidEngine::AttackFromKnob(enc_values_[1]));
                            else
                                engine_->SetTempDecay(
                                    KidEngine::DecayFromKnob(enc_values_[2]));
                        }
                        else if(target == EnvTarget::SLOT)
                        {
                            if(k == 1)
                                engine_->SetSlotAttack(
                                    slot,
                                    KidEngine::AttackFromKnob(enc_values_[1]));
                            else
                                engine_->SetSlotDecay(
                                    slot,
                                    KidEngine::DecayFromKnob(enc_values_[2]));
                            env_dirty_ = true;
                            env_change_time_ = daisy::System::GetNow();
                        }
                        // NONE: the knobs do nothing.
                        break;
                    }
                    // Trim knobs: loop > temp > selected slot.
                    // Knob positions are the start and END POINTS (0..1)
                    // in PLAYING order: in reverse, knob 2 is where the
                    // sound starts playing (near the recording's end) and
                    // knob 3 where it stops (TrimKnobsToFile). The engine
                    // stores the end as the fraction cut from the end,
                    // hence 1 - end.
                    int slot = -1;
                    const TrimTarget target = GetTrimTarget(&slot);
                    float fs = 0.f, fe = 1.f;
                    TrimKnobsToFile(target, enc_values_[1], enc_values_[2], &fs, &fe);
                    if(target == TrimTarget::LOOP)
                    {
                        // Fine, like a sample. The engine may hold the
                        // window a bit longer (50 ms minimum), so read the
                        // points back: the knob never runs past them.
                        // The moving point is the file's end when knob 3
                        // turns forward, or knob 2 turns in reverse.
                        const bool rev = TrimReversed(target);
                        engine_->SetLoopWindow(fs, fe, rev ? (k == 1) : (k == 2));
                        TrimFileToKnobs(target, engine_->GetLoopTrimStartFrac(),
                                        1.f - engine_->GetLoopTrimEndFrac(),
                                        &enc_values_[1], &enc_values_[2]);
                    }
                    else if(target == TrimTarget::TEMP)
                    {
                        engine_->SetTempTrim(fs, 1.f - fe);
                    }
                    else if(target == TrimTarget::SLOT)
                    {
                        engine_->SetSlotTrim(slot, fs, 1.f - fe);
                        // A slot's trim persists (debounced, like the
                        // envelope and the sample volume).
                        trim_dirty_ = true;
                        trim_change_time_ = daisy::System::GetNow();
                    }
                    // NONE: the knobs do nothing.
                    break;
                }
                case 3:
                {
                    // controls-51 (Steve Dec 14: "keep turning through the
                    // effects, and we pick some preset ranges that will
                    // sound good"): one dial. Its position sets every
                    // effect at once (FxDialAmounts).
                    float a[kFxPages];
                    int seg = -1;
                    float frac = 0.f;
                    FxDialAmounts(enc_values_[3], a, &seg, &frac);
                    for(int p = 0; p < kFxPages; p++)
                    {
                        fx_amount_pos_[p] = a[p];
                        engine_->SetFxAmount(p, a[p]);
                    }
                    // controls-81 (Steve Dec 17: "fx knob should stretch the
                    // echo the more you turn"): the echo's time steps with
                    // its amount. controls-86 (Steve Dec 18: "some bright
                    // white states in the middle of the fx when turning
                    // right"): a step no longer blinks the knob white; the
                    // light is only the effect's colour and amount.
                    fx_page_ = seg < 0 ? 0 : FxDial(seg).page;
                    engine_->SetFxPage(fx_page_);
                    break;
                }
                case 4: engine_->SetLoopSpeedKnob(enc_values_[4]); break;
                case 5:
                    // Knob 6 (volume) is momentary: master when
                    // released, loop volume while a loop is playing,
                    // sample volume (selected slot) when it isn't and
                    // the knob is held. The target is read live, so a
                    // turn always lands on the target the knob is
                    // actually controlling right now.
                    {
                        int slot = -1;
                        const VolTarget target = GetVolTarget(&slot);
                        switch(target)
                        {
                            case VolTarget::MASTER:
                                master_vol_ = enc_values_[5];
                                engine_->SetMasterVol(VolGain(master_vol_));
                                break;
                            case VolTarget::TEMP:
                                engine_->SetTempVol(enc_values_[5]);
                                break;
                            case VolTarget::PLAY:
                                engine_->SetPlayVol(VolGain(enc_values_[5]));
                                break;
                            case VolTarget::SAMPLE:
                                sample_vol_ = enc_values_[5];
                                engine_->SetSlotVol(slot, sample_vol_);
                                sample_vol_dirty_ = true;
                                sample_vol_change_time_ =
                                    daisy::System::GetNow();
                                break;
                            case VolTarget::NONE:
                                break; // per-key mode, no sample target
                        }
                    }
                    break;
                default: break;
            }
        }

        // Reset one knob to its default (hold it ~2 s, then let go). The
        // defaults are the boot values: knob 1 speed 1x / tempo 100 BPM;
        // knob 2 start trim -> the auto-trim value, attack -> 0; knob 3
        // end trim -> the auto-trim value, decay -> 75 ms; knob 4 all FX
        // amounts -> 0 (and the bypass off, so the knob is ready to
        // use); knob 5 loop speed -> 1x; knob 6 the active volume target
        // -> its default (master .7, loop .8, sample 1.0). Per-slot
        // values persist via the debounced saves (trim / envelope /
        // volume). Reset-all needs no gesture — a power cycle already
        // resets everything (deterministic boot).
        // The big knob back to 1x, the loop's speed only (a new or
        // reopened loop keeps its layers' bends).
        void ResetLoopSpeed()
        {
            enc_values_[4] = .5f; // centre = 1x
            stop_held_ = false; // controls-74: the next click moves
            ApplyKnob(4);
        }
        // controls-51: a knob tap resets it, with a shorter flash than
        // the 3 s hold's.
        void TapReset(int k, uint32_t now)
        {
            ResetKnob(k);
            reset_flash_until_[k] = now + kTapFlashMs;
            reset_flash_len_[k] = kTapFlashMs;
        }
        void ResetKnob(int k)
        {
            if(!(loop_held_ && k <= 3) && k != 4 && k != 5 && !(k == 0 && KnobOneIsTempo())) // controls-95
                engine_->MarkTempEdited(); // controls-46
            switch(k)
            {
                case 0:
                    // Knob 1 is contextual: tempo while a loop is being
                    // recorded, speed otherwise.
                    if(KnobOneIsTempo())
                    {
                        tempo_pos_ = .5f; // 60 + .5*80 = 100 BPM
                        ApplyKnob(0);
                    }
                    else if(engine_->TempWaiting() || SynthPicked()) // controls-24: only CHOMPI's sound (controls-95: loop or not)
                    {
                        // controls-100 (Steve Dec 22: "seemed to require 2
                        // presses to fully restore speed?"): one tap puts it
                        // in tune and forwards. Backwards it took two (in
                        // tune backwards first, controls-57); in tune
                        // backwards is still a turn away, on knob 1's grid.
                        SetKeysSpeedKnob(TunedKeysKnob()); // in tune, else 1x
                    }
                    break;
                case 1:
                case 2:
                {
                    if(SynthPicked())
                        break; // controls-78: nothing to reset
                    // controls-39: the hold resets all this knob sets,
                    // like knob 4 and knob 6 do: its trim point and its
                    // fade (knob 2 fade in -> none, knob 3 fade out ->
                    // 75 ms). The knob ends on whichever view it was in.
                    const bool was_env = trim_is_envelope_;
                    trim_is_envelope_ = true;
                    SyncEnvKnobs(true);
                    do
                    {
                        // Envelope page: attack -> 0, decay -> 75 ms.
                        int slot = -1;
                        if(GetEnvTarget(&slot) == EnvTarget::NONE)
                            break;
                        if(k == 1)
                            enc_values_[1] = KidEngine::KnobFromAttack(0.f);
                        else
                            enc_values_[2] = KidEngine::KnobFromDecay(
                                kKidDecayDefSec);
                        ApplyKnob(k);
                    } while(false);
                    trim_is_envelope_ = false;
                    SyncTrimKnobs(true);
                    do
                    {
                        // Trim page: back to the auto-trim value (the
                        // detected sound boundaries; the full loop for a
                        // loop). The end trim is the fraction cut from
                        // the end, so its auto value is 1 - sound_end.
                        int slot = -1;
                        const TrimTarget target = GetTrimTarget(&slot);
                        if(target == TrimTarget::NONE)
                            break;
                        if(target == TrimTarget::LOOP)
                        {
                            // Back to where auto loop put it (the other
                            // point stays), exactly, then the knobs follow.
                            // Reversed, knob 2 holds the loop's end.
                            engine_->ResetLoopTrimPoint(TrimReversed(target) ? (k == 1) : (k == 2));
                            SyncTrimKnobs(true);
                            RecallTimingDisplay();
                            break;
                        }
                        const KidSlotMeta& m = (target == TrimTarget::TEMP)
                            ? engine_->GetTempMeta()
                            : engine_->GetSlotMeta(slot);
                        // Back to the detected sound boundary, but never
                        // past the other point (they never cross). The
                        // boundaries are in recording order; the knobs
                        // in playing order.
                        float auto1 = 0.f, auto2 = 1.f;
                        TrimFileToKnobs(target, m.sound_start, m.sound_end,
                                        &auto1, &auto2);
                        if(k == 1)
                            enc_values_[1] = daisysp::fclamp(
                                auto1, 0.f,
                                enc_values_[2] - kKidMinTrimWindow);
                        else
                            enc_values_[2] = daisysp::fclamp(
                                auto2,
                                enc_values_[1] + kKidMinTrimWindow, 1.f);
                        ApplyKnob(k);
                        // controls-51 (Steve Dec 14: the keys lighting up
                        // during a reset hold were confusing): the knob's
                        // own white fill answers it; the keys stay put.
                    } while(false);
                    if(was_env)
                    {
                        trim_is_envelope_ = true;
                        SyncEnvKnobs(true);
                    }
                    break;
                }
                case 3:
                {
                    // Reset ALL FX (Dec 3, Steve: "long press to reset
                    // all"): every page back to no effect (the filter's
                    // is the middle, open), the page back to echo, and
                    // the hold-and-rotate settings (delay time, filter
                    // resonance, warble depth) back to their defaults.
                    // controls-36: on the loop, only the layer knob 4
                    // edits goes back to none.
                    const bool layer = engine_->FxBuf() >= 0;
                    for(int p = 0; p < kFxPages; p++)
                    {
                        fx_amount_pos_[p] = KidEngine::FxNeutral(p);
                        engine_->SetFxAmount(p, fx_amount_pos_[p]);
                    }
                    fx_page_ = 0;
                    engine_->SetFxPage(fx_page_);
                    enc_values_[3] = .5f; // controls-52: the dial back to dry, the middle
                    if(layer) break;
                    engine_->ResetFxParams();
                    engine_->SetFxBypass(false);
                    break;
                }
                case 4:
                    // controls-45 (Steve Dec 10: "agree about fix for
                    // everything"): with a layer picked, just its bend
                    // goes; with none, the loop's speed and every bend.
                    if(loop_picked_ && sel_layer_ >= 0)
                    {
                        engine_->ResetLayerBend(sel_layer_);
                        break;
                    }
                    engine_->ResetAllBends();
                    ResetLoopSpeed();
                    break;
                case 5:
                {
                    // controls-76 (Steve Dec 16: "we want back to where he
                    // would have been if he hadn't played with volume
                    // knob"): a tap puts the keys and the loop back to
                    // their starting levels and every layer back to the
                    // level it was recorded at (its tape-fade step stays).
                    // Master stays where it was, so a tap never gets loud.
                    loop_vol_ = .8f;
                    engine_->SetLoopVol(loop_vol_);
                    engine_->SetPlayVol(1.f);
                    for(int i = 0; i < engine_->GetLoopLayerCount(); i++)
                        engine_->SetLayerVol(i, 1.f);
                    SyncVolumeKnob(true);
                    break;
                }
                default: break;
            }
        }

        // ---- yellow taps (controls-34) ----
        // One tap: arm or layer, as before, at once. Two quick taps
        // on a stopped loop (within kDoubleTapMs): clear it, like two
        // CHOMPI taps clear CHOMPI (controls-41, Dec 8). Stopped, the
        // first tap would throw the loop away for a fresh one, so it
        // waits out the double tap window. Playing, there is no double
        // tap (Dec 8, Steve: "Clear only when stopped"): two quick taps
        // start a layer and stop it, kept, and a layer never starts late.
        void LoopTap(uint32_t now)
        {
            if(yellow_taps_ == 1 && now - last_yellow_tap_ <= kDoubleTapMs)
            {
                // controls-52 (Steve Dec 14, A12: "double tap on yellow
                // after a bad take should delete it from buffer just like
                // with a bad sample", "just the new layer"): two quick
                // taps take the newest layer away, playing or stopped (the
                // layer the first tap began goes too). The last one left
                // empties the loop. A key it was saved on keeps its copy.
                // (It used to throw the whole loop away, only when
                // stopped; a whole new loop is still blue, then yellow.)
                const bool started = yellow_layer_started_;
                const bool stopped = yellow_deferred_; // only a stopped loop waits out the window
                yellow_taps_ = 0;
                yellow_deferred_ = false;
                yellow_layer_started_ = false;
                // controls-75 (Steve Dec 15: "i have to double tap
                // repeatedly"; "yes"): on a stopped loop two quick taps
                // clear the whole loop at once. Playing, still just the
                // newest layer.
                if(stopped)
                {
                    if(engine_->LoopLocked())
                    {
                        Nope(kPthLoop, true); // busy saving or loading
                        return;
                    }
                    engine_->EraseLoop();
                    FocusSample();
                    return;
                }
                if(started) engine_->RemoveNewestLevel(false);
                if(!engine_->RemoveNewestLevel())
                {
                    Nope(kPthLoop, true); // busy saving or loading
                    return;
                }
                if(engine_->IsLoopEmpty()) FocusSample();
                return;
            }
            yellow_taps_ = 0;
            yellow_deferred_ = false;
            yellow_layer_started_ = false;
            if(engine_->LoopLocked())
            {
                Nope(kPthLoop, true); // controls-42: busy saving or loading
                return;
            }
            const KidLoopState ls = engine_->GetLoopState();
            const bool heard = LoopCanGo();
            if(heard && engine_->IsLoopStopping())
            {
                yellow_deferred_ = true;
                yellow_taps_ = 1;
                last_yellow_tap_ = now;
                return;
            }
            const bool was_armed = engine_->IsLayerArmed(); // controls-53
            ToggleLoopRecord();
            if(heard && ls == KidLoopState::PLAYING && engine_->GetLoopState() == KidLoopState::PLAYING
               && !engine_->IsLayerArmed())
            {
                // controls-99: refused (ten levels): amber, and it doesn't
                // count toward a double tap (that would delete a layer).
                return;
            }
            if(heard && ls == KidLoopState::PLAYING)
            {
                // A second tap within 0.4 s takes this layer and the one
                // below it away (controls-52).
                last_yellow_tap_ = now;
                yellow_layer_started_ = engine_->GetLoopState() == KidLoopState::OVERDUBBING;
                yellow_taps_ = 1;
            }
            else if(ls == KidLoopState::OVERDUBBING && !was_armed)
            {
                // A layer stopped early: a second tap takes it away.
                // (controls-53: one only armed is gone already.)
                last_yellow_tap_ = now;
                yellow_taps_ = 1;
            }
        }
        // controls-41 (Dec 8): yellow held 1 s records the song,
        // everything the CHOMPI plays (it was three taps, controls-38).
        void SongHold()
        {
            // A layer recording is ended and kept, as a tap would, so the
            // next tap ends the song and nothing else.
            if(engine_->GetLoopState() == KidLoopState::OVERDUBBING)
                ToggleLoopRecord();
            yellow_taps_ = 0;
            yellow_deferred_ = false;
            yellow_layer_started_ = false;
            send_loop_ = false;
            select_armed_until_ = 0;
            if(engine_->IsLoopArmed())
                engine_->CancelLoopRecord();
            engine_->StartSong();
        }
        // controls-80: the light a yellow tap leads to, shown while it is
        // pressed: 1 red (it arms a loop or a layer), 2 the loop's green
        // (it ends a layer or a layer's arm), 3 dark (it cancels an armed
        // first loop), 0 none
        // (a first take recording, or the song: nothing to show ahead).
        int YellowTapPreview() const
        {
            if(engine_->IsSongRecording()) return 0;
            switch(engine_->GetLoopState())
            {
                case KidLoopState::EMPTY: return 1;
                case KidLoopState::ARMED: return 3;
                case KidLoopState::RECORDING: return 0;
                case KidLoopState::PLAYING:
                case KidLoopState::PAUSED: return 1;
                case KidLoopState::OVERDUBBING: return 2;
            }
            return 0;
        }
        int yellow_preview_ = 0;
        bool yellow_pending_ = false;
        uint32_t yellow_pending_t0_ = 0;
        static const uint32_t kYellowWaitMs = 2000;
        // A heard loop yellow could send to a key.
        bool LoopCanGo() const
        {
            return engine_->LoopSendable() && !engine_->LoopLocked();
        }
        // controls-81: a CHOMPI tap offers the loop (blinks green) when it
        // isn't kept as it is, and CHOMPI holds no unsaved sound, or both
        // are unsaved and the loop is what he worked on last (the knobs
        // were on it).
        bool ChompiOffersLoop() const
        {
            if(!KidLoopSaveOn()) return false; // controls-88: loop saving parked
            if(!LoopCanGo() || !engine_->LoopUnkept()) return false;
            // A layer still being played in keeps going (yellow ends it).
            if(engine_->GetLoopState() == KidLoopState::OVERDUBBING) return false;
            return !ChompiUnsaved() || loop_picked_;
        }
        // CHOMPI's window turns to the loop (CHOMPI tap, then yellow). A
        // layer being recorded ends and is kept first, as a tap would.
        void OpenLoopSend(uint32_t now, bool focus = true)
        {
            if(engine_->GetLoopState() == KidLoopState::OVERDUBBING)
                ToggleLoopRecord();
            yellow_taps_ = 0;
            yellow_deferred_ = false;
            yellow_layer_started_ = false;
            if(focus) FocusLoop();
            pick_mode_ = PickMode::SEND;
            send_loop_ = true;
            chompi_taps_ = 0;
            select_armed_until_ = now + kSelectWindowMs;
            select_shown_at_ = now;
            loop_send_t0_ = now;
            HideTimingDisplay();
        }

        // ---- controls-89: the yellow + blue chord, the loops' window ----
        // (Steve Dec 18: "wondering if we can enable loop saving simply by
        // adding the yellow/blue chord and copying behavior from sample
        // saving"; Dec 19: "yeah that's good".) The chord is to loops what
        // a CHOMPI tap is to samples: a dark key saves the loop there, a
        // lit key (a saved loop) puts it back in the looper on a tap, and
        // a 2 s hold saves over it (or clears it, with no loop to save).
        // Loops have their own slots: they show only in this window.
        void StartChord(uint32_t now)
        {
            chord_ = true;
            chord_t0_ = now;
            loop_held_ = false;       // not blue's mixer
            yellow_holding_ = false;  // not yellow's song hold
            yellow_song_hold_ = false;
            yellow_preview_ = 0;
            loop_swallow_ = false;
            select_armed_until_ = 0;
            chompi_taps_ = 0;
        }
        void FinishChord(uint32_t now)
        {
            chord_ = false;
            if(now - chord_t0_ > kChordMaxMs)
                return; // held: not a tap
            // Busy (a first take or its arm, the song, the loop going to or
            // coming from the card), or nothing to save and nothing saved:
            // amber, no window.
            bool any = false;
            for(int s = 0; s < 25; s++) any = any || engine_->LoopSlotHas(s);
            if(engine_->IsSongBusy() || engine_->IsSongRecording() || engine_->IsLoopArmed()
               || engine_->GetLoopState() == KidLoopState::RECORDING
               || engine_->LoopLocked() || engine_->StoreBusy()
               || (!any && !engine_->LoopSendable()))
            {
                Nope(kPthLoop, true);
                return;
            }
            if(engine_->GetLoopState() == KidLoopState::OVERDUBBING)
                ToggleLoopRecord(); // a layer being played in ends, kept
            yellow_taps_ = 0;
            yellow_deferred_ = false;
            yellow_layer_started_ = false;
            FocusLoop();
            pick_mode_ = PickMode::LOOPS;
            send_loop_ = false;
            lc_pending_ = false;
            select_armed_until_ = now + kSelectWindowMs;
            select_shown_at_ = now;
            loop_send_t0_ = now;
            HideTimingDisplay();
        }
        // A key pressed in the loops' window.
        void LoopWinKey(int slot, int key)
        {
            if(lc_pending_ || engine_->LoopCopyBusy())
            {
                Nope((int)led_map[key], false);
                return;
            }
            const bool can = LoopCanGo();
            if(!engine_->LoopSlotHas(slot))
            {
                // A dark key saves the loop there at once, as for a sample.
                if(!can)
                {
                    Nope((int)led_map[key], false);
                    return;
                }
                engine_->RequestKeepLoopSlot(slot);
                store_blink_key_ = key;
                store_blink_loop_ = true;
                store_blink_start_ = now_;
                return;
            }
            // A saved loop, with the looper's loop saved as it is: any
            // press just puts it back (looking can't write over one).
            if(can && !engine_->LoopUnkept())
            {
                LoopRestore(slot, key);
                return;
            }
            store_pending_ = true;
            store_bring_ = true;
            store_lwin_ = true;
            store_key_ = key;
            store_slot_ = slot;
            store_key_time_ = now_;
            store_keep_ = can;
            store_loop_ = true;
            const bool mine = slot == engine_->GetLoopSlot() && !engine_->IsLoopEmpty();
            send_old_[0] = mine ? kLoopR : kKeyDim;
            send_old_[1] = mine ? kLoopG : kKeyDim;
            send_old_[2] = mine ? kLoopB : kKeyDim;
        }
        // A saved loop back in the looper: its key and yellow blink green
        // until it's in (controls-26's reopen, from its loop slot).
        void LoopRestore(int slot, int key)
        {
            if(slot == engine_->GetLoopSlot() && LoopCanGo() && !engine_->LoopUnkept())
            {
                FocusLoop(); // already there, as saved
            }
            else if(!engine_->RequestLoopSlotReopen(slot))
            {
                Nope((int)led_map[key], false);
                return;
            }
            reopen_key_ = key;
            reopen_blink_start_ = now_;
            reopen_blink_until_ = now_ + kReopenBlinkMinMs;
        }
        // The loop's window lights: a key with a saved loop is white, the
        // one the looper's loop came from (or went to) green, the rest dark.
        void DrawLoopWindow()
        {
            const int ls = engine_->GetLoopSlot();
            const bool in = ls >= 0 && !engine_->IsLoopEmpty();
            for(int slot = 0; slot < 25; slot++)
            {
                if(slot_swid_[slot] == 0 || !engine_->LoopSlotHas(slot))
                    continue;
                if(in && slot == ls)
                    SetSmtLedFloat(led_map[slot_swid_[slot]], kLoopR, kLoopG, kLoopB);
                else
                    SetSmtLedFloat(led_map[slot_swid_[slot]], kKeyDim, kKeyDim, kKeyDim);
            }
        }

        void ToggleLoopRecord()
        {
            // controls-26: while the loop goes to or comes back from a key,
            // yellow waits (its layers are being written or read).
            // controls-42: and says so, amber.
            if(engine_->LoopLocked())
            {
                Nope(kPthLoop, true);
                return;
            }
            switch(engine_->GetLoopState())
            {
                // controls-34 (Steve: "yeah"): what yellow starts, the
                // knobs edit: a new loop, a layer, the loop just closed.
                case KidLoopState::EMPTY: engine_->StartLoopRecord(); FocusLoop(); break;
                case KidLoopState::ARMED: engine_->CancelLoopRecord(); break;
                // controls-114 (Steve Dec 30: "it should just feel much
                // more live and natural"): a tap ends the first take where
                // it was pressed, to his nearest beat; the loop comes in.
                case KidLoopState::RECORDING:
                    engine_->CloseTakeNow(daisy::System::GetNow() - yellow_press_time_);
                    break;
                case KidLoopState::PLAYING:
                case KidLoopState::PAUSED:
                    // Every layer turned off, or the loop stopped with blue
                    // (controls-30, Steve Dec 5: "i get confused about
                    // recording a new loop vs playing over loops"): yellow
                    // starts a new loop and the old one is gone. Only a
                    // playing loop takes a layer.
                    if(engine_->IsLoopSilent() || engine_->IsLoopStopping())
                        engine_->StartLoopRecord();
                    else if(engine_->StartOverdub()) // controls-45: muted layers stay, muted
                        loop_vol_ = engine_->GetLoopVolTarget(); // controls-99: folded in, back to full
                    else
                    {
                        // controls-99 (Steve Dec 21: "there should be a amber
                        // blink instead of silently failing to record"):
                        // ten levels, or the looper busy: amber.
                        Nope(kPthLoop, true);
                        return;
                    }
                    FocusLoop();
                    break;
                case KidLoopState::OVERDUBBING: engine_->StopOverdub(); FocusLoop(); break; // like TAPE: yellow turns layering off
            }
        }

        // Poll the toggle switch (it is not a UiEventQueue button).
        void PollToggle()
        {
            const bool tog = hw_->GetToggleState();
            // The engine's Init runs after the page's and resets the
            // mode to chromatic, so a CHOMPI switched on in per-key
            // stayed chromatic until the switch moved. Keep them in step.
            if(tog == last_toggle_state_ && engine_->GetPerKeyMode() != tog)
                engine_->SetPerKeyMode(tog);
            if(tog != last_toggle_state_)
            {
                last_toggle_state_ = tog;
                engine_->SetPerKeyMode(tog);
                // The knob targets may have changed; the Sync* calls
                // pick that up. Back in chromatic, the selected sound's
                // own speed and FX return (per-key FX are the whole
                // keyboard's, so they shouldn't stick to it).
                if(!tog && settings_booted_ && !engine_->TempWaiting())
                {
                    const int slot = engine_->GetPlaySlot();
                    if(slot >= 0)
                    {
                        ApplySoundSettings(engine_->GetSlotSettings(slot));
                        last_settings_ = CurrentSoundSettings();
                    }
                }
            }
        }

        // A loop peeled to silence (every layer off) acts as no loop at
        // all (controls-21, Steve Dec 4: "when it goes to zero ... we're
        // not in loop state anymore"). Its layers are still kept, so
        // hold blue + turn right brings them back, until the next
        // recording replaces them.
        bool LoopHeard() const { return engine_->IsLoopPlaying() && !engine_->IsLoopSilent(); }
        bool LoopKept() const { return !engine_->IsLoopEmpty() && !engine_->IsLoopSilent(); }

        // Record source is automatic, the same for a hold and for
        // hands-free: a playing loop -> resample (master output); else
        // line-in if a cable is plugged in (jack detect); else the mic.
        // No mode, no selector.
        KidRecordSource PickRecordSource()
        {
            if(LoopHeard()) // a loop peeled to silence isn't there (controls-21)
                return KidRecordSource::RESAMPLE;
            if(hw_->jack_detect.Read())
                return KidRecordSource::LINE_IN;
            return KidRecordSource::MIC;
        }

        void TickHolds()
        {
            const uint32_t now = now_;
            TickSettle();
            // controls-81: the knob 2 hit audition (see the turn handler).
            if(hit_jump_at_ != 0 && (int32_t)(now - hit_jump_at_) >= 0)
            {
                hit_jump_at_ = 0;
                if(loop_held_ && engine_->IsLoopPlaying())
                    engine_->CueLayerHit(hit_jump_layer_);
            }

            // ---- controls-41: yellow held records the song (controls-78: 3 s) ----
            if(yellow_holding_ && !yellow_song_hold_ && now - yellow_press_time_ >= kSongHoldMs)
            {
                yellow_song_hold_ = true;
                if(!engine_->IsSongBusy())
                    SongHold();
            }
            // The pick ends with a new layer, a new loop, or the knobs
            // going to something else.
            // controls-47 (Steve Dec 13: "Drop both"): and with blue let
            // go; the bend snaps then.
            if(sel_layer_ >= 0 && !loop_held_)
            {
                EndBend();
                sel_layer_ = -1;
                SyncVolumeKnob();
            }
            if(sel_layer_ >= 0
               && (!loop_picked_ || sel_layer_ >= engine_->GetLoopLayerCount()
                   || engine_->IsLoopRecording() || engine_->IsLoopEmpty()
                   || engine_->GetLoopState() == KidLoopState::ARMED))
            {
                sel_layer_ = -1;
                SyncVolumeKnob();
            }

            // ---- controls-80: a yellow tap waiting for a busy loop ----
            if(yellow_pending_)
            {
                if(!engine_->LoopLocked())
                {
                    yellow_pending_ = false;
                    LoopTap(now);
                }
                else if(now - yellow_pending_t0_ >= kYellowWaitMs)
                {
                    yellow_pending_ = false;
                    Nope(kPthLoop, true);
                }
            }
            // ---- a layer started by a yellow tap, no second tap came ----
            // (controls-45: the muted layers stay; they used to go here.)
            if(yellow_layer_started_ && now - last_yellow_tap_ > kDoubleTapMs)
            {
                yellow_layer_started_ = false;
                yellow_taps_ = 0;
            }
            // ---- a yellow tap on a stopped loop, no second tap came ----
            if(yellow_deferred_ && now - last_yellow_tap_ > kDoubleTapMs)
            {
                yellow_deferred_ = false;
                yellow_taps_ = 0;
                ToggleLoopRecord();
            }

            // ---- key watch (controls-16) ----
            // A key that is up must never leave a theremin (or a held,
            // looping recording) sounding. If its note-off was lost on
            // the way to the audio, send it again (Dec 4, Steve: the
            // theremin "got stuck once"). Harmless when nothing is stuck:
            // a released voice no longer counts.
            if(now - key_watch_ms_ >= kKeyWatchMs)
            {
                key_watch_ms_ = now;
                for(int sw = 7; sw <= 31; sw++)
                    if(!key_down_[sw] && engine_->KeyAwaitsRelease(sw))
                        engine_->QueueNoteOff(sw);
            }

            // ---- knob 1 pushed -> the pitch guide ----
            // Shown while knob 1 is down (and on every turn), then held
            // 1 s and faded, so the 1 s hold that puts a sound back in
            // tune shows it land. Not for the tempo.
            if(knob_hold_[0].held && !KnobOneIsTempo())
            {
                const uint32_t until = now + kPitchGuideHoldMs;
                if(pitch_guide_until_ < until)
                    pitch_guide_until_ = until;
            }

            // ---- hold a knob 2 s -> reset it ----
            // Every knob the same (Dec 4, Steve: "reset flashes should just
            // last a second, and happen the same for every knob"): at 2 s (controls-19; was 1 s)
            // held without a turn the knob resets, while still down, and
            // its light flashes white for 1 s. Notes already playing
            // follow at once (Steve: "the pitch should reset in real
            // time"). A turn after that works from the reset value, and
            // the release does nothing more.
            // controls-51 (Steve Dec 14: both trim lights stuck faint,
            // then blue): the fade view (press and turn) lasts only while
            // knob 2 or 3 is down; let go and they're trim knobs again.
            if(trim_is_envelope_ && !knob_hold_[1].held && !knob_hold_[2].held)
            {
                trim_is_envelope_ = false;
                SyncTrimKnobs(true);
            }
            // ---- CHOMPI hold (~1 s) -> start a temp recording ----
            // One recording per hold: when the 7 s buffer fills with
            // CHOMPI still held, the recording stops and is kept; it
            // used to start a new one at once, erasing it (Dec 3, Steve).
            // controls-51 (Steve Dec 14, finding 28: takes over a playing
            // loop lost their start; the loop stopped and red came on only
            // at 1 s): once the press can't be a tap (0.4 s), the loop
            // stops and the mic starts listening, so the take keeps what
            // came after that, as a hold with no loop keeps it from the press.
            // controls-57: over a loop it only dips (the loop keeps its
            // place, and comes back if this turns out to be a tap); the
            // hold at 1 s stops it.
            if(chompi_held_ && !chompi_hold_recorded_
               && !engine_->IsRecording() && !engine_->IsLoopRecording()
               && !engine_->IsLoopArmed() && now - chompi_press_time_ >= kChompiHoldMs)
            {
                // controls-83: over a playing loop a hold records nothing
                // and CHOMPI blinks amber (pause the loop with blue first).
                // Song record on yellow still captures the output.
                if(chompi_over_loop_ || LoopHeard())
                    Nope(kPthChompi, true);
                else
                {
                    engine_->StartTempRecord(PickRecordSource());
                    engine_->CutPressClick(); // controls-41: the press's own click
                }
                chompi_hold_recorded_ = true;
                select_armed_until_ = 0; // not a tap anymore
                chompi_taps_ = 0;
            }

            // CHOMPI taps in a row end with the tap window.
            if(chompi_taps_ > 0 && now - last_chompi_tap_time_ > kDoubleTapMs)
            {
                // controls-41: two taps, and no third: CHOMPI is emptied.
                if(chompi_taps_ == 2)
                    ClearChompi();
                chompi_taps_ = 0;
            }

            // ---- two CHOMPI taps, then hold a lit key 2 s ----
            // (controls-33) With a sound on CHOMPI it goes over the key's
            // sound; with CHOMPI empty the key is cleared. The key drains
            // (and fills) as it's held (ComposeLeds). The SD work runs in
            // the main loop (PollBeginStore).
            if(store_pending_ && store_lwin_ && now - store_key_time_ >= kClearHoldMs)
            {
                // controls-89: a loop slot held 2 s: the loop goes over it,
                // or, with no loop to save, it's cleared.
                if(store_keep_ && LoopCanGo())
                {
                    engine_->RequestKeepLoopSlot(store_slot_);
                    store_blink_key_ = store_key_;
                    store_blink_loop_ = true;
                    store_blink_start_ = now;
                }
                else if(!store_keep_ && engine_->LoopSlotHas(store_slot_))
                {
                    engine_->RequestClearLoopSlot(store_slot_);
                    clear_blink_key_ = store_key_;
                    clear_blink_start_ = now;
                }
                store_pending_ = false;
                store_lwin_ = false;
                store_key_ = -1;
            }
            if(store_pending_ && now - store_key_time_ >= kClearHoldMs)
            {
                if(store_keep_ && (store_loop_ ? LoopCanGo() : CanKeep()))
                {
                    engine_->RequestKeep(store_slot_, store_loop_);
                    store_blink_key_ = store_key_;
                    store_blink_loop_ = store_loop_;
                    store_blink_start_ = now;
                }
                else if(!store_keep_ && !store_loop_ && engine_->SlotHasRecording(store_slot_))
                {
                    engine_->RequestClear(store_slot_);
                    clear_blink_key_ = store_key_; // controls-61
                    clear_blink_start_ = now;
                }
                store_pending_ = false;
                store_key_ = -1;
            }

            // ---- per-key: where a waiting take plays (controls-28) ----
            // (Dec 5, Steve: "no let's just remove auto save in next pad
            // for now"): a new take waits on CHOMPI until it's kept
            // (CHOMPI, then a hold on any pad) or the next recording
            // replaces it. It plays on one pad only, the leftmost empty
            // one; other empty pads stay silent and dark. controls-32
            // (Steve: "Do that"): while it's unsaved, CHOMPI blinks blue in
            // both modes, and in per-key this pad blinks with it.
            engine_->SetTempPad(TakePad());
            // controls-87: the focus moved to the last pad played: the
            // knobs on its settings (and its unsaved edits, if it had some).
            if(engine_->FocusCount() != seen_focus_)
                ApplyFocus();

            // ---- the effect: on CHOMPI's sound, or the picked loop ----
            // (controls-32, Dec 5, Steve: "effects should apply to what's
            // in the chompi editor, not everything"). Picking something
            // else after the loop bakes the effect into the loop first.
            // controls-34: the knobs now move between CHOMPI's sound and
            // the loop with what he last made, so the effect is baked into
            // whichever it leaves (a layer being recorded keeps it until
            // the layer ends, as a bake would stop the layer).
            // controls-36 (Steve: "Do that"): the loop is never baked. Its
            // layers each keep their own effects, played live; knob 4 edits
            // the newest layer, or the one tapped while blue is held (controls-47:
            // only while blue stays held).
            // controls-80 (Steve Dec 17: "Add it to 80"): under held blue,
            // knob 4 is on the same layer as knobs 1 to 3 (the picked one,
            // else the newest); let go of blue and it's back where it was.
            // controls-94 (Steve Dec 20: "maybe it should only change the
            // current sound being played. if you want to edit fx on a loop,
            // you'd have to do it in by holding down blue"): only there. A
            // plain turn is always on the sound being played (CHOMPI's, the
            // pad last played, the theremin), never the loop, even when
            // the loop has knobs 1 to 3.
            const int blue_fx = loop_held_ ? TrimLayer() : -1;
            fx_loop_was_picked_ = false;
            engine_->SetFxOnLoop(blue_fx >= 0);
            engine_->SetFxLayer(blue_fx);
            if(engine_->BakeCount() != seen_bake_count_)
            {
                // Baked into the sound: the knob starts clean.
                seen_bake_count_ = engine_->BakeCount();
                seen_fx_key_ = ~engine_->FxKey();
                last_trim_target_ = TrimTarget::NONE; // a sound's trims opened up
                SyncTrimKnobs();
            }
            if(engine_->FxKey() != seen_fx_key_)
            {
                // Knob 4 moved to another layer (or CHOMPI): it shows that
                // one's page and amount.
                seen_fx_key_ = engine_->FxKey();
                fx_page_ = engine_->GetFxPage();
                for(int p = 0; p < kFxPages; p++) fx_amount_pos_[p] = engine_->GetFxAmount(p);
                enc_values_[3] = FxDialFromAmounts(fx_amount_pos_);
            }
            // controls-63: CHOMPI back on a dry take (after a save, or a
            // key's dry take read back): knob 4, and its light, on the
            // effect it was kept with.
            if(engine_->DryRestoreCount() != seen_dry_restore_)
            {
                seen_dry_restore_ = engine_->DryRestoreCount();
                if(engine_->FxBuf() < 0)
                {
                    enc_values_[3] = engine_->DryRestoreDial();
                    ApplyKnob(3);
                }
                last_trim_target_ = TrimTarget::NONE; // its own trims
                SyncTrimKnobs();
            }
            if(engine_->FxBuf() < 0 && !engine_->IsBaking())
                engine_->SetChompiFxDial(enc_values_[3]);
            // ---- a loop key landed back in the looper (controls-26) ----
            if(engine_->LoopReopenCount() != seen_reopen_count_)
            {
                sel_layer_ = -1; // another loop: no layer picked
                seen_reopen_count_ = engine_->LoopReopenCount();
                ResetLoopSpeed(); // loop speed 1x, as for a new loop
                loop_vol_ = engine_->GetLoopVolTarget();
                if(!engine_->ReopenWasKept()) // controls-72: back at power on, not picked
                    PickLoop(); // yellow lit: the knobs edit it
            }
        }

        // ---- clean state for a new recording (Steve Dec 3) ----
        // "for both sample and loop, when you make a new recording, we
        // want to reset state of speed, fx (off), etc." The new sound
        // plays back as recorded: normal speed, no effects, knobs 2/3 on
        // the trim page showing its (auto-trimmed) start and end.
        void ResetCommonForNewRecording(bool fx = true)
        {
            if(fx) ResetKnob(3); // all FX off
            ResetCommonPageState();
        }
        void ResetCommonPageState()
        {
            if(trim_is_envelope_)
                trim_is_envelope_ = false; // back to the trim page
            last_trim_target_ = TrimTarget::NONE; // re-sync knobs 2/3
            last_trim_slot_ = -1;
        }

        // ---- per-sound speed and FX (Dec 3, Steve) ----
        // Each slot remembers knob 1's speed and the FX (page, bypass,
        // amounts). The live settings are mirrored to the engine (a store
        // gives them to the slot it writes) and, while a stored slot is
        // the current sound (chromatic, nothing waiting), written onto
        // that slot as they change; the SD write is debounced.
        KidSoundSettings CurrentSoundSettings() const
        {
            KidSoundSettings st;
            st.speed_knob = enc_values_[0];
            st.fx_page = (uint8_t)fx_page_;
            st.fx_bypass = engine_->GetFxBypass() ? 1 : 0;
            for(int p = 0; p < 4; p++)
                st.fx_amount[p] = fx_amount_pos_[p];
            return st;
        }
        // Only the pitch and direction are a sound's own now: knob 4's
        // effects colour everything he plays (Dec 4 controls), so an
        // effect can't get stuck on a sound he's forgotten about.
        static bool SameSettings(const KidSoundSettings& a, const KidSoundSettings& b)
        {
            return a.speed_knob == b.speed_knob;
        }
        int CurrentSettingsSlot() const
        {
            if(engine_->TempWaiting() || engine_->IsRecording())
                return -1;
            return engine_->GetEditSlot(); // per-key: only a picked sound
        }
        // What a slot keeps of the live settings. Chromatic: speed and
        // FX. Per-key: only the speed, since the FX there are the whole
        // keyboard's (one effects chain), so a drum's own FX are kept.
        KidSoundSettings SettingsToKeep(int slot) const
        {
            const KidSoundSettings cur = CurrentSoundSettings();
            KidSoundSettings st = engine_->GetSlotSettings(slot);
            st.speed_knob = cur.speed_knob;
            return st;
        }
        // ---- CHOMPI, then a tap on a key (Dec 4 controls) ----
        // Empty key: keep the waiting sound (or the picked loop) there,
        // with its edits; with nothing to keep, pick the synth.
        // A key with a sound: pick it (a waiting sound is dropped). A tap
        // never overwrites a kept sound.
        // A sound to keep: one waiting, or the loop picked with CHOMPI.
        // controls-34: CHOMPI holds only sounds; the loop lives on yellow.
        bool CanKeep() const
        {
            return engine_->TempWaiting();
        }
        // What the open send window would send: the loop after two yellow
        // taps, CHOMPI's sound after two CHOMPI taps.
        bool SendCan() const
        {
            return send_loop_ ? LoopCanGo() : CanKeep();
        }
        // controls-87: CHOMPI now holds the key the focus moved to (a pad
        // played, or a bring): the knobs on its settings and edits.
        void ApplyFocus()
        {
            seen_focus_ = engine_->FocusCount();
            loop_picked_ = false;
            ApplySoundSettings(engine_->FocusSettings());
            const float d = engine_->FocusDial();
            if(fabsf(d - .5f) > 1e-4f && engine_->FxBuf() < 0)
            {
                enc_values_[3] = d;
                ApplyKnob(3);
            }
            ResetCommonPageState();
            // controls-92: knob 4 is this pad's now; the pad it left goes
            // on ringing through its own chain, with its own settings.
            engine_->SetFxLive(seen_focus_);
        }
        void KeyTap(int slot, int key)
        {
            if(slot < 0 || slot >= 25)
                return;
            // controls-24, CHOMPI is the workbench (Dec 5, Steve: "yeah
            // let's try this"): CHOMPI, then a tap on a key puts that key's
            // sound on CHOMPI, and the knobs edit only what's on CHOMPI.
            // controls-41: a dark key saves instead (and two CHOMPI taps
            // empty it), so only a lit key gets here.
            if(!engine_->SlotHasRecording(slot))
                return;
            // The key already on CHOMPI: controls-111 (one rule: a tap
            // brings the key's sound): an edit is dropped and the key's
            // saved sound comes back (an edit is saved with the 2 s hold;
            // controls-99's tap save is gone).
            if(engine_->GetTempOrigin() == slot)
            {
                loop_picked_ = false;
                if(!ChompiUnsaved())
                {
                    bring_flash_until_ = now_ + kBringFlashMs; bring_key_ = key; // controls-79, key controls-82
                    return;
                }
                engine_->DropEdit(slot);
            }
            loop_picked_ = false;
            if(engine_->LoadSlotToTemp(slot))
            {
                ApplyFocus(); // controls-87: with any edits it kept
                bring_flash_until_ = now_ + kBringFlashMs; bring_key_ = key; // controls-79, key controls-82
            }
            else
            {
                engine_->SelectSlot(slot);
                ApplySoundSettings(engine_->GetSlotSettings(slot));
                bring_flash_until_ = now_ + kBringFlashMs; bring_key_ = key; // controls-79, key controls-82
            }
            ResetCommonPageState();
            // controls-51 (Dec 14, Steve: the bring travel "should go"):
            // the sound just lands on CHOMPI, with no blink running along
            // the keys (it was controls-33's travel to CHOMPI).
        }

        // ---- controls-33: sounds you can watch move ----
        // Two CHOMPI taps, then a dark key: CHOMPI's sound goes there at
        // once. The blink runs from CHOMPI along the keys into it, the key
        // fills as CHOMPI dims (a pour), and then it blinks blue until the
        // card write is done, as before.
        // controls-68: a dark key pressed in the pick window keeps
        // CHOMPI's sound (or the loop) there at once. Nothing to keep, or
        // the last dark key (controls-25): amber.
        // controls-107 (Steve Dec 26, George tapping dark keys to get a
        // sound back saved a copy on each: "once you save something there's
        // no need to save it again unless you change it", then "fix 2"): a
        // dark key takes only a fresh take, once. A sound already on a key,
        // edited or not, blinks amber; an edit goes back over its own key
        // with the 2 s hold. The loop is unchanged.
        void KeepOnDarkKey(int slot, int key)
        {
            const bool can = (pick_mode_ != PickMode::BRING && send_loop_) ? LoopCanGo() : TakeUnsaved();
            if(!can || LastDarkKey(slot))
                Nope((int)led_map[key], false);
            else
                SendToDarkKey(slot, key);
        }
        void SendToDarkKey(int slot, int key)
        {
            const bool loop = send_loop_;
            engine_->RequestKeep(slot, loop);
            store_blink_key_ = key;
            store_blink_loop_ = loop;
            store_blink_start_ = now_;
        }
        // A lit key's colour after two CHOMPI taps, and what fills it.
        void SendHoldColours(int slot, float* oldc, float* newc) const
        {
            const bool active = slot == engine_->GetTempOrigin()
                || (engine_->GetTempOrigin() < 0 && !CanKeep() && !engine_->GetPerKeyMode()
                    && slot == engine_->GetSelectedSlot());
            if(active)
            {
                oldc[0] = kSampleR; oldc[1] = kSampleG; oldc[2] = kSampleB;
            }
            else
                KeyRestColour(slot, oldc);
            const bool loop = send_loop_;
            newc[0] = loop ? kLoopR : kSampleR;
            newc[1] = loop ? kLoopG : kSampleG;
            newc[2] = loop ? kLoopB : kSampleB;
        }
        // A 2 s hold over a lit key at p (0..1): its colour drains over the
        // 2 s, the countdown, whether it's written over or cleared
        // (controls-51, Steve Dec 14: "every light should make sense"; the
        // pour of the new colour, CHOMPI dimming and the run back on an
        // early release are gone). Returns CHOMPI's level.
        float DrawSendHold(int key, float p, const float* oldc)
        {
            if(p < 0.f)
                p = 0.f;
            if(p > 1.f)
                p = 1.f;
            const float k = 1.f - p;
            SetSmtLedFloat(led_map[key], oldc[0] * k, oldc[1] * k, oldc[2] * k);
            return 1.f;
        }

        // ---- what the knobs edit (controls-34, Steve: "yeah") ----
        // Whatever he just made or brought: a sound recorded or brought to
        // CHOMPI, or a loop or layer recorded on yellow (or a loop key
        // brought back to it). The one lit full owns the knobs (CHOMPI
        // blue, yellow green) and the other dims. Neither is thrown away,
        // and there's no mode: a CHOMPI tap brings its sound back.
        void FocusLoop()
        {
            if(loop_picked_ || engine_->IsLoopEmpty())
                return;
            loop_picked_ = true;
            ResetCommonPageState();
        }
        void FocusSample()
        {
            if(!loop_picked_)
                return;
            loop_picked_ = false;
            ResetCommonPageState();
        }
        // A loop key back in the looper: the knobs edit it.
        void PickLoop()
        {
            if(engine_->IsLoopEmpty() || engine_->IsLoopSilent())
                return;
            FocusLoop();
            ResetCommonPageState();
            // controls-100 (Steve Dec 22: "i restored aloop and the trim
            // visualization is on the keyboard for no reason. stays there
            // until i tap a key"): no trim display. A loop is never
            // trimmed, so it showed CHOMPI's sound (or the picked key's),
            // and waited for that sound to play to end. It shows only on a
            // trim knob's turn.
        }
        // The synth is what the knobs edit: nothing waiting, no loop
        // picked, and the picked key is empty.
        bool SynthPicked() const
        {
            if(engine_->TempWaiting() || engine_->IsRecording())
                return false;
            // Per-key: empty pads are silent, so there's no synth.
            if(engine_->GetPerKeyMode())
                return false;
            return !engine_->SlotHasRecording(engine_->GetSelectedSlot());
        }

        // Per-key: the pad a waiting take plays on (controls-28): the
        // leftmost empty pad.
        // controls-103 (Steve Dec 22: "can we auto-choose samples with notes
        // to show up on white keys, and samples w/o notes to show up on
        // black keys. (until we run out, i guess)", "i've gotten into the
        // habit of keeping drum-like stuff on black keys", then "pitched on
        // white keys"): a take with a note, the leftmost empty white key; a
        // drum hit or noise, the leftmost empty black key; that colour full,
        // the leftmost empty key of either. (Chromatic's save key is this
        // key too.)
        static bool BlackSlot(int s)
        {
            const int n = s % 12;
            return n == 1 || n == 3 || n == 6 || n == 8 || n == 10;
        }
        int PreviewPad() const
        {
            const bool want_black = !engine_->TempPitched();
            int any = -1;
            for(int s = 0; s < 25; s++)
                if(slot_swid_[s] != 0 && !engine_->SlotHasRecording(s))
                {
                    if(BlackSlot(s) == want_black)
                        return s;
                    if(any < 0)
                        any = s;
                }
            return any;
        }
        // A fresh take waiting on CHOMPI, not yet kept on a key
        // (controls-32: CHOMPI blinks blue while it is).
        bool TakeUnsaved() const
        {
            return engine_->TempWaiting() && engine_->GetTempOrigin() < 0
                   && !engine_->IsRecording();
        }
        // controls-46: CHOMPI holds something new, a take or an edit, so
        // it breathes and a 2 s hold over a lit key can write it there.
        // controls-47: a layer tapped under held blue (the pick lasts
        // while blue is held).
        bool LayerPicked() const
        {
            return loop_held_ && loop_picked_ && sel_layer_ >= 0
                   && sel_layer_ < engine_->GetLoopLayerCount();
        }
        // The bend's turn is over: it snaps to 0.5x, 1x or 2x.
        void EndBend()
        {
            if(!bending_) return;
            bending_ = false;
            // controls-51 (Steve Dec 14, finding 17: the layer bend went
            // back when blue was let go): a small turn snapped back to the
            // speed it started from, so it looked lost. A turn that moved
            // it now always lands on the next exact speed the way it was
            // turned (0.5x, 1x, 2x, forward or backwards).
            const float r = engine_->GetLayerBend(bend_layer_);
            float snap = KidEngine::SnapBend(r);
            if(snap == bend_start_ && fabsf(r - bend_start_) > .01f)
            {
                static const float kExact[6] = {-2.f, -1.f, -.5f, .5f, 1.f, 2.f};
                const float k0 = KidEngine::SignedSpeedToKnob(bend_start_);
                const bool up = KidEngine::SignedSpeedToKnob(r) > k0;
                float best = 1e9f;
                for(float v : kExact)
                {
                    const float d = up ? KidEngine::SignedSpeedToKnob(v) - k0
                                       : k0 - KidEngine::SignedSpeedToKnob(v);
                    if(d > 1e-4f && d < best)
                    {
                        best = d;
                        snap = v;
                    }
                }
            }
            engine_->SnapLayerBendTo(bend_layer_, snap);
        }
        bool ChompiUnsaved() const
        {
            return TakeUnsaved() || engine_->TempEdited();
        }
        // How far a 2 s hold over a lit key is (0 to 1). After one CHOMPI
        // tap (controls-41) it starts once the press can't be a tap.
        float StoreHoldP(uint32_t now) const
        {
            const uint32_t d = now - store_key_time_;
            if(!store_bring_)
                return (float)d / (float)kClearHoldMs;
            if(d < kBringTapMs)
                return 0.f;
            return (float)(d - kBringTapMs) / (float)(kClearHoldMs - kBringTapMs);
        }
        // controls-41: two CHOMPI taps empty it. A take not kept is gone
        // (no undo); with one sound across the keys, they
        // play the theremin again.
        void ClearChompi()
        {
            if(engine_->IsRecording())
                return;
            loop_picked_ = false;
            if(engine_->GetPerKeyMode())
                engine_->DiscardTemp();
            else
            {
                int e = 24;
                while(e > 0 && engine_->SlotHasRecording(e))
                    e--;
                engine_->SelectSlot(e); // an empty key: the theremin
            }
            SetKeysSpeedKnob(.5f);
            ResetSoundFxDry(); // controls-63: the theremin starts dry
            ResetCommonPageState();
            HideTimingDisplay();
        }
        // The send window's crisp, quick blink (starts lit).
        bool SendBlinkOn() const
        {
            return ((now_ - (send_loop_ ? loop_send_t0_ : chompi_press_time_)) / 250) % 2 == 0;
        }
        // What CHOMPI holds: blue a sound, white nothing.
        void ChompiColour(float* r, float* g, float* b) const
        {
            // controls-81 (Steve Dec 17: "tapping chompi blinks blue if
            // there's a sample to save ... else white"): blue only for a
            // sound not yet kept as it is.
            if(ChompiUnsaved())
            {
                *r = kSampleR; *g = kSampleG; *b = kSampleB;
            }
            else
            {
                *r = 1.f; *g = 1.f; *b = 1.f;
            }
        }
        // An unsaved take breathes: a slow, smooth blue (2 s a breath),
        // "something's waiting", apart from the crisp quick blink of the
        // pick window after a CHOMPI tap, "do something now" (controls-32,
        // Dec 5, Steve: "i think this works").
        float UnsavedBreath() const
        {
            const float ph = (float)(now_ % 2000) / 2000.f;
            return kBreathMin + (kBreathMax - kBreathMin) * (.5f - .5f * cosf(6.2831853f * ph));
        }
        // The preview pad while a fresh take waits in per-key mode, else -1.
        int TakePad() const
        {
            if(!engine_->GetPerKeyMode() || !TakeUnsaved())
                return -1;
            return PreviewPad();
        }
        // controls-102 (Steve Dec 22: "maybe we should borrow the temp key in
        // chromatic mode too", then "Light it"): chromatic, after one CHOMPI
        // tap with an unsaved take, the key a tap would save it on, which is
        // per-key's temp pad. Never the spare dark key, which can't take it.
        int ChromSaveKey() const
        {
            if(engine_->GetPerKeyMode() || !TakeUnsaved() || DarkKeyCount() < 2)
                return -1;
            return PreviewPad();
        }
        // It shows what CHOMPI shows, at level lv (breathing, or the pick
        // window's blink: 1 lit, 0 dark).
        void DrawTakePad(float lv)
        {
            const int tp = TakePad();
            if(tp < 0 || slot_swid_[tp] == 0)
                return;
            SetSmtLedFloat(led_map[slot_swid_[tp]], kSampleR * lv, kSampleG * lv, kSampleB * lv);
        }
        // controls-25: keys with no sound. A save never fills the last
        // one, so CHOMPI, then a dark key, always has a key to tap.
        int DarkKeyCount() const
        {
            int n = 0;
            for(int s = 0; s < 25; s++)
                if(slot_swid_[s] != 0 && !engine_->SlotHasRecording(s))
                    n++;
            return n;
        }
        bool LastDarkKey(int slot) const
        {
            return !engine_->SlotHasRecording(slot) && DarkKeyCount() <= 1;
        }

        // controls-63: CHOMPI's effects back to dry, knob 4 (and its light)
        // with them when it's on CHOMPI now; if it's on a loop layer it
        // reads CHOMPI's dry effects when it comes back (FxKey changes).
        void ResetSoundFxDry()
        {
            engine_->ResetSoundFx();
            if(engine_->FxBuf() >= 0)
                return;
            for(int p = 0; p < kFxPages; p++)
                fx_amount_pos_[p] = KidEngine::FxNeutral(p);
            fx_page_ = 0;
            enc_values_[3] = .5f; // the dial's dry middle
        }
        void ApplySoundSettings(const KidSoundSettings& st)
        {
            SetKeysSpeedKnob(st.speed_knob);
            ResetSoundFxDry();
            last_settings_ = CurrentSoundSettings();
            engine_->SetCurrentSettings(last_settings_);
        }
        // Before switching away: make sure the slot holds its latest.
        void RememberSettingsOnCurrentSlot()
        {
            const int slot = CurrentSettingsSlot();
            if(slot < 0)
                return;
            engine_->SetSlotSettings(slot, SettingsToKeep(slot));
            engine_->RequestSaveSlotMeta("switch");
            settings_dirty_ = false;
        }
        void TrackSoundSettings()
        {
            // Once the slots have loaded, the selected slot's own
            // settings apply (boot starts at 1x / FX off until then).
            if(!settings_booted_ && !engine_->IsLoadingSlots())
            {
                settings_booted_ = true;
                engine_->BootSelectEmpty(); // controls-55: boot on the theremin
                engine_->BootDropUnsaved(); // controls-77: no unsaved work kept
                const int slot = engine_->GetPlaySlot();
                if(slot >= 0)
                    ApplySoundSettings(engine_->GetSlotSettings(slot));
            }
            const KidSoundSettings cur = CurrentSoundSettings();
            if(!SameSettings(cur, last_settings_))
            {
                last_settings_ = cur;
                engine_->SetCurrentSettings(cur);
                const int slot = CurrentSettingsSlot();
                if(slot >= 0 && settings_booted_)
                {
                    engine_->SetSlotSettings(slot, SettingsToKeep(slot)); // RAM now
                    settings_dirty_ = true;             // SD, debounced
                    settings_change_time_ = now_;
                }
            }
            if(settings_dirty_ && now_ - settings_change_time_ >= 1000)
            {
                settings_dirty_ = false;
                engine_->RequestSaveSlotMeta("settings");
            }
        }
        // New sample (the temp): knob 1 speed back to 1x (forward). Knob
        // 1 is tempo while a loop is armed/recording, so only the speed
        // itself is reset then (its own position), never the tempo.
        void ResetForNewSample()
        {
            SetKeysSpeedKnob(.5f);
            autotune_pending_ = true;
            ResetCommonForNewRecording();
        }
        // Autotune (controls-12, Dec 4, Steve: "autotune the mapping to
        // chromatic keyboard"): a new pitched sound starts with knob 1 at
        // the speed that puts it on the keys' notes, so each key plays
        // its labeled note. Runs once the pitch is known (at once when
        // recording stops; a filled buffer waits for the main loop's
        // detection). Skipped if knob 1 was moved meanwhile. In per-key
        // mode too (controls-41): a pad divides the whole notes back out,
        // so it plays the nearest note to what he recorded, exactly, and
        // the sound is in tune if he flips to the chromatic keys.
        // No pitch (a drum, a loop, noise): knob 1 stays at 1x.
        void MaybeAutotune()
        {
            if(!autotune_pending_)
                return;
            if(!engine_->TempWaiting())
            {
                autotune_pending_ = false;
                return;
            }
            if(!engine_->TempPitchReady())
                return;
            autotune_pending_ = false;
            if(enc_values_[0] != .5f)
                return; // he already turned knob 1: leave it
            SetKeysSpeedKnob(TunedKeysKnob());
        }
        // Knob 1's home for the current sound: the autotuned speed for a
        // pitched sound (a per-key pad then plays its nearest note),
        // else the centre (1x).
        // controls-80: knob 1's soft pulse. 1 at home (steady); away from
        // it a raised cosine between .5 and 1, 1.5 Hz a semitone up rising
        // to 6 Hz an octave up and beyond, .75 Hz a semitone down falling
        // to .19 Hz an octave down and beyond. The phase runs on, so a turn changes
        // the rate without a jump.
        // controls-84 (Steve Dec 18: "speed knob needs to indicate
        // forward/reverse"): backwards, the same soft pulse goes all the way
        // down to dark (never steady); forwards it stays half to full, and
        // steady at home.
        // controls-86: how far knob 1 is from home, 0 there to 1 at the
        // end it's turned toward (only ever grows as it turns away; square
        // root, so a note or two away is already plain to see).
        // controls-99 (Steve Dec 21: "speed dial led seems stuck on white even
        // when it's changing the tone", then "Make the steps visible"): knob
        // 1's brightness counts notes away from home, one visible step a note:
        // dim in tune, full an octave away (or more). The steps are the panel
        // LED's own levels (0..23), each about a fifth brighter than the last,
        // so every step looks like the same change.
        static float Knob1Level(float semis)
        {
            static const int kKnob1Steps[13] = {3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 23};
            int n = (int)(fabsf(semis) + .5f);
            if(n > 12) n = 12;
            // controls-102: an octave or more away is full, never over
            // (23.3 / 23 wrapped the LED to dark on the device).
            return std::min(1.f, ((float)kKnob1Steps[n] + .3f) / 23.f);
        }
        // Notes between knob position v and home (by how fast it plays; a
        // backwards sound counts as the same speed forwards).
        static float Knob1Semis(float v, float home)
        {
            bool r = false;
            const float a = fabsf(KidEngine::KnobToSpeed(v, &r));
            const float b = fabsf(KidEngine::KnobToSpeed(home, &r));
            if(a <= 1e-6f || b <= 1e-6f) return 12.f;
            return fabsf(12.f * log2f(a / b));
        }
        float TunedKeysKnob() const
        {
            float base = 0.f;
            if(!engine_->GetGuideBaseMidi(&base))
                return .5f;
            return KidEngine::SignedSpeedToKnob(KidEngine::TunedSpeedForBase(base));
        }
        // New loop: loop speed (knob 5) back to 1x and loop volume back
        // to its default. (Knob 1 is the keys' pitch, not the loop's, so
        // it is left alone.)
        void ResetForNewLoop()
        {
            ResetLoopSpeed(); // loop speed 1x
            loop_vol_ = .8f;
            engine_->SetLoopVol(loop_vol_);
            // controls-94: knob 4 is the sound's, not the loop's (a new
            // loop starts dry anyway), so its effect stays as it was.
            ResetCommonForNewRecording(false);
        }

        // ---- trim targets ----
        enum class TrimTarget { NONE, LOOP, TEMP, SLOT };
        TrimTarget GetTrimTarget(int* slot_out) const
        {
            *slot_out = -1;
            // controls-51 (Dec 14, Steve: "agree" to trim only for sounds
            // on CHOMPI; the bar count sets a loop's length): the loop is
            // never trimmed, and while blue is held (the layer mixer) the
            // trim knobs are dead.
            // controls-95: a loop just made no longer takes them off the
            // sound (only held blue does), as knob 4 since controls-94.
            if(loop_held_ || LoopKnobs()) // controls-115: or the loop has them
                return TrimTarget::NONE;
            // The waiting temp recording (BOTH modes).
            if(engine_->TempWaiting())
                return TrimTarget::TEMP;
            // The selected slot (chromatic only) — but only if it holds
            // a recording. An empty slot has nothing to trim; returning
            // SLOT for it made ApplyKnob set trim_dirty_ at boot (for the
            // default selected slot 0), which scheduled a pointless
            // metadata save 1 s after every boot. (Dec 2, 2026.)
            if(engine_->GetEditSlot() >= 0)
            {
                *slot_out = engine_->GetEditSlot();
                return TrimTarget::SLOT;
            }
            // Per-key mode, no loop, no temp, or an empty selected slot:
            // the knobs do nothing.
            return TrimTarget::NONE;
        }

        // ---- trim knobs follow the playing direction (Dec 3, Steve: "the
        // offsets need to be adjusted when the sound plays backwards") ----
        // The engine keeps trims in recording order (start = early in the
        // recording). Knob 2 is where the sound STARTS PLAYING and knob 3
        // where it STOPS, so in reverse they hold the recording's end and
        // start, mirrored (and the keyboard display is mirrored to match,
        // so the playhead always runs left to right).
        bool TrimReversed(TrimTarget t) const
        {
            if(t == TrimTarget::LOOP)
                return engine_->GetLoopReverse();
            if(t == TrimTarget::TEMP || t == TrimTarget::SLOT)
                return engine_->GetReverse();
            return false;
        }
        // Recording-order points (fs, fe: start and end positions, 0..1)
        // -> knob positions (k1 start, k2 end, playing order). Its own
        // inverse.
        void TrimFileToKnobs(TrimTarget t, float fs, float fe, float* k1, float* k2) const
        {
            if(TrimReversed(t))
            {
                const float a = 1.f - fe, b = 1.f - fs;
                *k1 = a;
                *k2 = b;
            }
            else
            {
                *k1 = fs;
                *k2 = fe;
            }
        }
        void TrimKnobsToFile(TrimTarget t, float k1, float k2, float* fs, float* fe) const
        {
            TrimFileToKnobs(t, k1, k2, fs, fe);
        }
        // The target's points in recording order. False for NONE.
        bool ReadFileTrim(TrimTarget t, int slot, float* fs, float* fe) const
        {
            switch(t)
            {
                case TrimTarget::LOOP:
                    *fs = engine_->GetLoopTrimStartFrac();
                    *fe = 1.f - engine_->GetLoopTrimEndFrac();
                    return true;
                case TrimTarget::TEMP:
                    *fs = engine_->GetTempTrimStart();
                    *fe = 1.f - engine_->GetTempTrimEnd();
                    return true;
                case TrimTarget::SLOT:
                    *fs = engine_->GetSlotTrimStart(slot);
                    *fe = 1.f - engine_->GetSlotTrimEnd(slot);
                    return true;
                default:
                    return false;
            }
        }
        // Is the timing display's sound playing backwards? (Mirrored.)
        bool DisplayReversed() const
        {
            if(timing_target_ == KidEngine::DisplayTarget::LOOP)
                return engine_->GetLoopReverse();
            return engine_->GetReverse();
        }

        // Keep the trim knobs on the current target's values when the
        // target changes (so the knob position matches what it trims).
        // force = re-sync even if the target didn't change (page toggle).
        void SyncTrimKnobs(bool force = false)
        {
            int slot = -1;
            const TrimTarget target = GetTrimTarget(&slot);
            // Flipping into or out of reverse swaps which end each knob
            // holds, so it re-syncs too.
            const bool rev = TrimReversed(target);
            if(force || target != last_trim_target_ || slot != last_trim_slot_
               || rev != last_trim_reversed_)
            {
                last_trim_target_ = target;
                last_trim_slot_ = slot;
                last_trim_reversed_ = rev;
                float fs = 0.f, fe = 1.f;
                if(ReadFileTrim(target, slot, &fs, &fe))
                    TrimFileToKnobs(target, fs, fe, &enc_values_[1], &enc_values_[2]);
                // A crossed pair (saved by an older build) played the
                // whole recording from the start point: show that, with
                // the end at the very end, so the next turn starts clean.
                if((target == TrimTarget::TEMP || target == TrimTarget::SLOT)
                   && enc_values_[2] < enc_values_[1] + kKidMinTrimWindow)
                    enc_values_[2] = 1.f;
            }
            else if(target == TrimTarget::LOOP)
            {
                // The loop's auto-trim (main loop, right after the loop
                // closes) can move the end without changing the target.
                float ls = 0.f, le = 1.f;
                ReadFileTrim(target, slot, &ls, &le);
                TrimFileToKnobs(target, ls, le, &ls, &le);
                if(fabsf(ls - enc_values_[1]) > 0.005f
                   || fabsf(le - enc_values_[2]) > 0.005f)
                {
                    enc_values_[1] = ls;
                    enc_values_[2] = le;
                }
            }
            else if(target == TrimTarget::TEMP)
            {
                // A fresh temp recording (or its auto-trim) can move the
                // trims without changing the target.
                float ts = 0.f, te = 1.f;
                ReadFileTrim(target, slot, &ts, &te);
                TrimFileToKnobs(target, ts, te, &ts, &te);
                if(fabsf(ts - enc_values_[1]) > 0.005f
                   || fabsf(te - enc_values_[2]) > 0.005f)
                {
                    enc_values_[1] = ts;
                    enc_values_[2] = te;
                }
            }
        }

        // ---- envelope targets (knobs 2/3, second page) ----
        // Same priority as trim, but the loop has no envelope (it is a
        // mix, not a voice) — a playing loop makes the envelope page
        // inert, even while the trim page is trimming the loop.
        enum class EnvTarget { NONE, TEMP, SLOT };
        EnvTarget GetEnvTarget(int* slot_out) const
        {
            *slot_out = -1;
            // The loop has no fades: picked, the fade page is inert; and
            // nothing while blue is held (controls-51; controls-95: held
            // blue only, a loop just made leaves them on the sound).
            if(loop_held_)
                return EnvTarget::NONE;
            // The waiting temp recording (BOTH modes).
            if(engine_->TempWaiting())
                return EnvTarget::TEMP;
            // The selected slot (chromatic only) — but only if it holds
            // a recording; an empty slot has no envelope to shape.
            // (Dec 2, 2026 — same spurious-save guard as GetTrimTarget.)
            if(engine_->GetEditSlot() >= 0)
            {
                *slot_out = engine_->GetEditSlot();
                return EnvTarget::SLOT;
            }
            // Per-key mode, no temp, or an empty selected slot: the knobs
            // do nothing.
            return EnvTarget::NONE;
        }

        // Keep the envelope knobs on the current target's values when
        // the target changes (so the knob position matches the envelope
        // it shapes). force = re-sync even if the target didn't change
        // (page toggle).
        void SyncEnvKnobs(bool force = false)
        {
            int slot = -1;
            const EnvTarget target = GetEnvTarget(&slot);
            if(force || target != last_env_target_ || slot != last_env_slot_)
            {
                last_env_target_ = target;
                last_env_slot_ = slot;
                switch(target)
                {
                    case EnvTarget::TEMP:
                        enc_values_[1] =
                            KidEngine::KnobFromAttack(engine_->GetTempAttack());
                        enc_values_[2] =
                            KidEngine::KnobFromDecay(engine_->GetTempDecay());
                        break;
                    case EnvTarget::SLOT:
                        enc_values_[1] = KidEngine::KnobFromAttack(
                            engine_->GetSlotAttack(slot));
                        enc_values_[2] = KidEngine::KnobFromDecay(
                            engine_->GetSlotDecay(slot));
                        break;
                    case EnvTarget::NONE: break; // leave the positions
                }
            }
        }

        // Persist a changed slot trim, debounced: 1 s after the knob
        // stops moving, so a fast spin writes the meta file once. (The
        // temp needs no save — its trim rides along when it is stored,
        // and the store saves the meta file itself.)
        void MaybeSaveTrim()
        {
            if(trim_dirty_
               && now_ - trim_change_time_ >= 1000)
            {
                trim_dirty_ = false;
                // Deferred: the actual SD write happens in MainLoop
                // (PollSaveMeta) — never do FatFS I/O from Draw(), which
                // runs in the audio ISR. See KidEngine::RequestSaveSlotMeta.
                engine_->RequestSaveSlotMeta("trim");
            }
        }

        // Persist a changed slot envelope, debounced: 1 s after the knob
        // stops moving, so a fast spin writes the meta file once. (The
        // temp needs no save — its envelope rides along when it is
        // stored, and the store saves the meta file itself.)
        void MaybeSaveEnv()
        {
            if(env_dirty_
               && now_ - env_change_time_ >= 1000)
            {
                env_dirty_ = false;
                // Deferred (see MaybeSaveTrim): SD write in MainLoop only.
                engine_->RequestSaveSlotMeta("env");
            }
        }

        // ---- volume targets (knob 6) ----
        // The second target is momentary, not a mode (Steve Dec 1): it
        // follows whether knob 6's switch is held RIGHT NOW — loop
        // volume while a loop is playing, sample volume (selected slot,
        // chromatic only) when it isn't; released, the knob is always
        // master volume. There is no stored mode to get stuck in.
        // A sound waiting (CHOMPI blue): its own volume (Dec 4, Steve:
        // "that should apply to the current loop or sample").
        enum class VolTarget { MASTER, TEMP, SAMPLE, NONE, PLAY };
        VolTarget GetVolTarget(int* slot_out) const
        {
            *slot_out = -1;
            // controls-47 (Steve Dec 13: "Drop both"): the loop's volume
            // and a layer's are under held blue now; press-and-turn on
            // black is just master while the loop has the knobs.
            // controls-51 (Steve Dec 14: "press-and-turn on the volume
            // knob = live-playing volume only"): pressed, it sets how loud
            // the keys play over the loop; the loop stays as it is.
            // controls-78 (Steve Dec 16: "hold volume knob and turn is
            // really hard. it always flips accidentally back to master"):
            // no press-and-turn any more; the keys stay at their level.
            return VolTarget::MASTER;
        }

        // Keep the volume knob on the current target's value when the
        // target changes (so the knob position matches what it controls,
        // and pressing it never jumps the volume it lands on). The
        // force flag re-syncs even when the target didn't change —
        // ResetKnob uses it after resetting all three values.
        void SyncVolumeKnob(bool force = false)
        {
            int slot = -1;
            const VolTarget target = GetVolTarget(&slot);
            if(force || target != last_vol_target_ || slot != last_vol_slot_)
            {
                last_vol_target_ = target;
                last_vol_slot_ = slot;
                switch(target)
                {
                    case VolTarget::MASTER:
                        enc_values_[5] = master_vol_;
                        break;
                    case VolTarget::TEMP:
                        enc_values_[5] = engine_->GetTempVol();
                        break;
                    case VolTarget::PLAY:
                        enc_values_[5] = VolPos(engine_->GetPlayVol());
                        break;
                    case VolTarget::SAMPLE:
                        // A stored slot's volume can be up to 3x
                        // (auto-balance), so the knob position follows
                        // it past 1.0 — the turn clamp for the sample
                        // target is 0..3, so the volume never jumps
                        // when the knob syncs to a boosted slot.
                        enc_values_[5] = engine_->GetSlotVol(slot);
                        break;
                    case VolTarget::NONE: break; // leave the position
                }
            }
        }

        // Persist a changed sample volume, debounced: 1 s after the knob
        // stops moving, so a fast spin writes the meta file once.
        void MaybeSaveSampleVol()
        {
            if(sample_vol_dirty_
               && now_ - sample_vol_change_time_ >= 1000)
            {
                sample_vol_dirty_ = false;
                // Deferred (see MaybeSaveTrim): SD write in MainLoop only.
                engine_->RequestSaveSlotMeta("volume");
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
            // No waveform for the target (e.g. the selected slot is
            // empty and plays a sine) -> don't show a blank display.
            if(!RefreshTimingPeaks())
            {
                timing_on_ = false;
                return;
            }
            // Playthrough tracking for the cycle mode below: if the
            // target is already playing, the playthrough is under way.
            const float ph = engine_->GetDisplayPlayhead(timing_target_, timing_slot_);
            timing_saw_playhead_ = (ph >= 0.f);
            timing_last_playhead_ = (ph >= 0.f) ? ph : 0.f;
        }

        // The trim target's detected sound edges, in knob order (temp or
        // slot only; false for the loop, none, or no sound found).
        bool TrimSoundEdges(TrimTarget target, int slot, float* ss, float* se) const
        {
            bool has = false;
            float a = 0.f, b = 1.f;
            if(target == TrimTarget::TEMP)
            {
                const KidSlotMeta& m = engine_->GetTempMeta();
                has = m.has_sound; a = m.sound_start; b = m.sound_end;
            }
            else if(target == TrimTarget::SLOT)
            {
                const KidSlotMeta& m = engine_->GetSlotMeta(slot);
                has = m.has_sound; a = m.sound_start; b = m.sound_end;
            }
            TrimFileToKnobs(target, a, b, ss, se);
            return has;
        }
        static constexpr float kTrimBase = .5f; // controls-98: steady trim colour (kept as it was when 106 dropped the flashes)
        // controls-97: the trim knobs' yellow (as the brackets on the keys).
        static constexpr float kTrimYG = .7f;
        static const uint32_t kBarOffMs = 120; // controls-84: the bar line mark while recording a loop (controls-99: white) // controls-84: a third of the take = full

        // False when the target has no waveform to show.
        bool RefreshTimingPeaks()
        {
            return engine_->GetWaveformPeaks(timing_target_, timing_slot_, timing_peaks_);
        }

        // Turning a trim knob recalls the display (exactly when you trim).
        // The display comes back ONLY here — never on its own — so the
        // keyboard stays clean while performing.
        void RecallTimingDisplay()
        {
            const KidLoopState ls = engine_->GetLoopState();
            if(ls == KidLoopState::PAUSED)
                ShowTimingDisplay(true); // persistent while paused
            else if(ls == KidLoopState::PLAYING || ls == KidLoopState::OVERDUBBING)
                ShowTimingDisplay(false); // one cycle, then fade
            else
                // A sample (temp or slot): persistent while it isn't
                // playing, so you can look at the waveform and trim it;
                // one full playthrough, then fade, while it is playing.
                ShowTimingDisplay(!TrimTargetPlaying());
        }

        // Is the current trim target's sound playing right now?
        // (Loop = the loop playing; temp/slot = a voice on that source.)
        bool TrimTargetPlaying() const
        {
            int slot = -1;
            const TrimTarget target = GetTrimTarget(&slot);
            if(target == TrimTarget::NONE)
                return false;
            if(target == TrimTarget::LOOP)
                return engine_->IsLoopPlaying();
            const KidEngine::DisplayTarget dt =
                (target == TrimTarget::TEMP)
                    ? KidEngine::DisplayTarget::TEMP
                    : KidEngine::DisplayTarget::SLOT;
            return engine_->GetDisplayPlayhead(dt, slot) >= 0.f;
        }

        // Will this key play the sound the timing display shows?
        bool KeyPlaysTimingTarget(uint8_t midi) const
        {
            if(timing_target_ == KidEngine::DisplayTarget::TEMP)
                // The temp plays on any key, or in per-key on empty pads.
                return engine_->TempWaiting()
                       && (!engine_->GetPerKeyMode()
                           || !engine_->SlotHasRecording(engine_->GetSlotForKey((int)midi)));
            if(timing_target_ == KidEngine::DisplayTarget::SLOT)
                return (!engine_->TempWaiting()
                        || (engine_->GetPerKeyMode()
                            && engine_->SlotHasRecording(timing_slot_)))
                       && engine_->GetSlotForKey((int)midi) == timing_slot_;
            return false; // the loop: keys play over it, so hide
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
                // controls-51 (Steve Dec 14: pausing "lights up the
                // keyboard", and the keys after a layer "not sure we need
                // it anymore"): closing a loop or a layer, or pausing,
                // shows nothing on the keys.
                if(prev_loop_state_ == KidLoopState::RECORDING && ls == KidLoopState::PLAYING)
                    ResetForNewLoop(); // a new loop starts from a clean state
                else if(prev_loop_state_ == KidLoopState::PLAYING && ls == KidLoopState::PAUSED)
                {
                    HideTimingDisplay();
                    pad_paused_ = false;
                }
                else if(prev_loop_state_ == KidLoopState::PAUSED && ls == KidLoopState::PLAYING)
                    HideTimingDisplay(); // play resumes: clean keyboard
                else if(ls == KidLoopState::EMPTY)
                    HideTimingDisplay(); // loop cleared
                prev_loop_state_ = ls;
            }
            // Every layer peeled off: nothing of the loop is heard, so
            // its window never shows (controls-19, Steve Dec 4: trim
            // that shows but doesn't change the sound "should never
            // happen").
            if(timing_on_ && timing_target_ == KidEngine::DisplayTarget::LOOP
               && engine_->IsLoopSilent())
                HideTimingDisplay();

            // Auto-fade (Steve Dec 1, CONFIRMED): in cycle mode the
            // display stays up for ONE full cycle, then a 0.4 s fade —
            // one full loop cycle for loops, one full playthrough for a
            // sample. Not a fixed hold: the point is to see the playhead
            // sweep the whole waveform once. A loop cycle is timed from
            // when the display was shown; a sample playthrough ends
            // when its voice ends (one-shot) or wraps (looping slot).
            // Persistent (paused / static) never fades on its own, and
            // the display comes back only on a trim-dial turn.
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
                else if(!timing_persistent_
                        && timing_target_ == KidEngine::DisplayTarget::LOOP
                        && engine_->IsLoopPlaying())
                {
                    const uint32_t cycle_ms = engine_->GetLoopWindowFrames() / 48;
                    if(now_ - timing_on_time_ >= cycle_ms)
                        StartTimingFade();
                    else
                        timing_brightness_ = 1.f;
                }
                else if(!timing_persistent_
                        && timing_target_ != KidEngine::DisplayTarget::LOOP)
                {
                    // Sample playthrough: the voice's playhead ends the
                    // cycle — it goes away (one-shot) or jumps (a wrap
                    // of a looping slot). Any single-tick jump over
                    // half the sample must be a wrap: normal playback
                    // advances a few percent per tick at most, and a
                    // trim change re-shows the display (resetting the
                    // tracking) before the playhead can move.
                    const float ph = engine_->GetDisplayPlayhead(timing_target_, timing_slot_);
                    if(ph >= 0.f)
                    {
                        if(timing_saw_playhead_
                           && fabsf(ph - timing_last_playhead_) > 0.5f)
                            StartTimingFade(); // wrapped: one playthrough done
                        else
                        {
                            timing_saw_playhead_ = true;
                            timing_last_playhead_ = ph;
                            timing_brightness_ = 1.f;
                        }
                    }
                    else if(timing_saw_playhead_)
                    {
                        StartTimingFade(); // voice ended: one playthrough done
                    }
                    else
                    {
                        timing_brightness_ = 1.f; // not playing yet; wait
                    }
                }
                else if(engine_->GetPerKeyMode() && timing_persistent_
                        && now_ - timing_on_time_ >= kPerKeyTrimShowMs)
                {
                    // controls-84: per-key, the pads are dark while the trim
                    // display shows, so a still display fades 2 s after the
                    // last trim turn, and the pads come back.
                    StartTimingFade();
                    timing_brightness_ = 1.f;
                }
                else
                {
                    timing_brightness_ = 1.f;
                }
            }
        }
        static const uint32_t kPerKeyTrimShowMs = 2000;

        // ---- pitch guide (YIN) ----
        // controls-14 (Dec 4, Steve): on every knob 1 turn (and while it
        // is pushed) one key shows the note the sound plays: its detected
        // pitch (YIN) shifted by knob 1. Chromatic: the note at middle C,
        // so with the autotune that is the C key itself. Per-key: the note
        // the pad plays. A note above the keyboard (C3..C5) lights its key
        // an octave down (or as many as it takes), flashing fast; below,
        // up, flashing slow (LightNote). No confident pitch, or an empty
        // slot -> nothing lights (do not guess).
        // controls-43 (Dec 9, Steve: "leaning white. we had green/amber
        // when you could miss notes. now it seems (mostly?) irrelevant, so
        // going back to plain white seems right. colors should be salient.
        // not a xmas tree", then "all sgtm. let's do it"): one white key,
        // the nearest note, in both modes. No green on a note, no amber
        // between: amber means only "that didn't work".
        static constexpr int kGuideLowMidi = 48;  // C3, the lowest key
        static constexpr int kGuideHighMidi = 72; // C5, the highest key
        static const uint32_t kGuideFastFlashMs = 100; // on/off, above the keys
        static const uint32_t kGuideSlowFlashMs = 400; // on/off, below the keys
        void DrawPitchGuide(bool per_key)
        {
            const uint32_t now = now_;
            if(now >= pitch_guide_until_ + kPitchGuideFadeMs)
                return;
            // Per-key: only while knob 1 bends a pad's sound (the one on
            // CHOMPI, or the pad a waiting take plays on).
            if(per_key && engine_->GetTempOrigin() < 0 && TakePad() < 0)
                return;
            float bright = 1.f;
            if(now >= pitch_guide_until_)
                bright = 1.f - (float)(now - pitch_guide_until_) / kPitchGuideFadeMs;
            float base_midi = 60.f;
            if(!engine_->GetGuideBaseMidi(&base_midi))
                return;
            // Reverse doesn't change the pitch, so the sign is irrelevant.
            // A pad plays at its own pitch (no key ratio), shifted by knob 1
            // less the autotune's whole notes (controls-41: pads play the
            // nearest note).
            float f = base_midi + 12.f * log2f(engine_->GetSpeedMagnitude());
            if(per_key)
                f -= KidEngine::PadShiftForBase(base_midi);
            // controls-52 (Steve Dec 14: "show only white"; bright white
            // when the pitch is on a note; between notes dim, "ok to vary
            // dimmness so you can see which note it's closer too"): within
            // 5 cents one key full white; else the two neighbouring keys
            // dim, the closer one brighter.
            const float nf = roundf(f);
            if(fabsf(f - nf) < .05f)
                LightNote((int)nf, bright, bright, bright);
            else
            {
                const float lo = floorf(f);
                const float t = f - lo; // 0 at lo, 1 at lo + 1
                const float bl = bright * (kGuideDimLo + kGuideDimSpan * (1.f - t));
                const float bh = bright * (kGuideDimLo + kGuideDimSpan * t);
                LightNote((int)lo, bl, bl, bl);
                LightNote((int)lo + 1, bh, bh, bh);
            }
        }
        static constexpr float kGuideDimLo = .1f;   // between notes: the far key's floor
        static constexpr float kGuideDimSpan = .45f; // ...up to .55 on the near one
        // One note's key. The keys are C3 to C5; a note above shows on its
        // key the fewest octaves down that land on the keyboard (C#5 on
        // C#4), flashing fast; below, the fewest octaves up, flashing slow
        // (controls-43, Steve Dec 9: "Make it one octave", the same size
        // as a knob 1 octave click; controls-41 moved it two octaves).
        void LightNote(int midi, float r, float g, float b)
        {
            uint32_t flash_ms = 0;
            while(midi > kGuideHighMidi) { midi -= 12; flash_ms = kGuideFastFlashMs; }
            while(midi < kGuideLowMidi)  { midi += 12; flash_ms = kGuideSlowFlashMs; }
            if(flash_ms != 0 && (now_ / flash_ms) % 2 == 1)
                r = g = b = 0.f; // the off half of the flash
            for(int sw = 7; sw <= 31; sw++)
                if(key_map[sw] == midi)
                    SetSmtLedFloat(led_map[sw], r, g, b);
        }

        // controls-80 (Steve Dec 17: "thinking about sung autotune lighting
        // up keys as you sing", on playback; "Yes, add it to 80"): while a
        // sung take plays from a key, the key of the note heard now lights
        // white, its brightness following the voice; dark between notes.
        // A note off the keys shows on its key an octave or two in, steady.
        void DrawSungNote()
        {
            int midi = 0;
            float lv = 0.f;
            if(!engine_->SungNoteNow(&midi, &lv) || lv < .003f)
                return;
            while(midi > kGuideHighMidi) midi -= 12;
            while(midi < kGuideLowMidi) midi += 12;
            const float k = kLayerLvlFloor + (1.f - kLayerLvlFloor) * std::min(1.f, sqrtf(lv) * kLayerLvlGain);
            LightKeyMidi(midi, k, k, k);
        }

        // The live note (controls-43, Dec 9, Steve: "i want live capture
        // to indicate the note captured on the key", "only in chromatic
        // mode", "also flash after take ends"). While CHOMPI records, the
        // key for the note he sings lights red: the key that will play
        // the take at its own speed. No clear pitch: dark. When the take
        // ends and its pitch is read, the key for the note it snapped to
        // flashes blue twice. Per-key: nothing (the pads aren't notes).
        static const uint32_t kTakeNoteFlashMs = 150; // on, off, on, off
        void DrawLiveNote(bool per_key)
        {
            const uint32_t seq = engine_->TakeNoteSeq();
            if(seq != take_note_seen_)
            {
                take_note_seen_ = seq;
                take_flash_at_ = now_;
                take_flash_key_ = per_key ? -1 : engine_->TakeNoteKey();
            }
            if(per_key)
            {
                take_flash_key_ = -1;
                return;
            }
            const int live = engine_->LiveNoteKey();
            if(live >= 0)
                LightKeyMidi(live, 1.f, 0.f, 0.f);
            if(take_flash_key_ >= 0)
            {
                const uint32_t el = now_ - take_flash_at_;
                if(el >= 4 * kTakeNoteFlashMs)
                    take_flash_key_ = -1;
                else if((el / kTakeNoteFlashMs) % 2 == 0)
                    LightKeyMidi(take_flash_key_, 0.f, .4f, 1.f);
            }
        }
        void LightKeyMidi(int midi, float r, float g, float b)
        {
            for(int sw = 7; sw <= 31; sw++)
                if(key_map[sw] == midi)
                    SetSmtLedFloat(led_map[sw], r, g, b);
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
            static const float green[3] = {0.f, 1.f, 0.f};
            static const float red[3] = {1.f, 0.f, 0.f};
            static const float purple[3] = {.7f, 0.f, 1.f};
            if(v < KidEngine::kSpeedRevEdge)
            {
                *r = purple[0];
                *g = purple[1];
                *b = purple[2];
            }
            else
            {
                // controls-51 (Steve Dec 14: green must be green; no
                // in-between mixes): slower blue, 1x green, faster red.
                // A blend of green and red read as amber, the mistake
                // blink.
                const float* c = fabsf(v - .5f) < .004f ? green : (v < .5f ? blue : red);
                *r = c[0];
                *g = c[1];
                *b = c[2];
            }
        }

        // FX-knob colour: the page sets the hue family, the amount the
        // brightness. Echo teal->blue, warble dark green->bright green,
        // reverb lilac->white, lo-fi yellow->orange->red, filter
        // purple->pink->white (controls-37 page order).
        // controls-51 (Steve Dec 14: "whatever sounds good is fine. i think
        // we were being too analytical about it."): knob 4 is one dial.
        // Fully left is dry; turning right walks through five ranges, one
        // effect each, from a gentle start to as strong as still sounds
        // good: echo, warble, reverb, lo-fi (a crunch, not louder), then
        // a dark filter. About six slow clicks a range.
        // controls-52 (Steve Dec 14, A4/A16/A17: "dry spot in the
        // middle", "we need to do something with turning left too",
        // "drop crunch", "rotate till black and you're good"): dry is the
        // middle, wide enough to land on by turning (the light is off
        // there). Each range goes from gentle (near the middle) to as
        // strong as still sounds good. Lo-fi is no longer on the dial.
        // controls-58 (Steve Dec 15: "Build the pick"): the two effects that
        // get quieter as they go (warble, filter) sit next to dry, and the
        // two that get bigger (echo, reverb) at the ends, so a full turn
        // either way ends on the biggest sound, not the dullest. Right:
        // warble, then echo. Left: filter, then reverb. Where two meet they
        // blend over a few clicks (kFxBlend each side of the line): the
        // first stays at its strongest while the next comes in, then fades
        // out, so warble runs into echo (echoes that wobble) and the filter
        // opens into the reverb (a muffled sound into a big room).
        // controls-80 (Steve Dec 17: "yes make it deeper as you turn. same
        // on left. picture out-of-phase sine waves with a dead spot in the
        // middle"): each side is one stretch, x 0 at the dry edge to 1 at
        // the end (about 29 slow clicks). The inner effect (warble right,
        // filter left) is half a sine: it deepens to its strongest a third
        // of the way out (x .375, about 11 clicks past dry) and back to
        // nothing at x .75. The outer one (echo right, reverb left) comes
        // in as a quarter sine from the inner's peak and is at its
        // strongest at the end. Every effect's depth follows its curve (the
        // warble's wobble too, not only how often).
        struct FxDialSeg { int page; float lo, hi; float in, out; }; // hi: its strongest; in..out: where it's the one to hear (tests)
        // controls-96 (Steve Dec 20: "the trough in fx knob shoud be
        // smaller"): two clicks of dry each way (was four); the third
        // click brings the effect in.
        static constexpr float kFxDryHalf = .03f;
        static constexpr float kFxDialStep = .005f; // per turn unit (ui.h: 3 a click): half the other knobs' step
        static constexpr float kFxInnerEnd = .75f;  // the inner effect is gone here
        static constexpr float kFxOuterIn = .375f;  // the outer effect starts here (the inner's peak)
        static constexpr int kFxDialSegs = 4;
        static float FxDialV(bool right, float x) { const float d = kFxDryHalf + x * (.5f - kFxDryHalf); return right ? .5f + d : .5f - d; }
        // controls-91 (Steve Dec 20: "the first fx (filter) is hard to use
        // b/c the range on the knob is very short. give that some space.
        // it's not bad to turn that knob a lot"): on the left the filter
        // takes most of the turn. It closes slowly from dry to its
        // darkest at x .6 (about 17 slow clicks, was 11), on an S curve
        // so it doesn't jump off dry, and opens again into the reverb by
        // x .9. The reverb comes in from the filter's darkest.
        static constexpr float kFxLInnerEnd = .9f;
        static constexpr float kFxLOuterIn = .6f;
        static FxDialSeg FxDial(int i)
        {
            const float n = KidEngine::FxNeutral(kFxFilter);
            const FxDialSeg t[kFxDialSegs] = {
                {kFxWarble, 0.f, .85f, FxDialV(true, 0.f), FxDialV(true, kFxOuterIn)},
                {kFxEcho, 0.f, .85f, FxDialV(true, kFxInnerEnd), FxDialV(true, 1.f)}, // controls-80 ("the echo is too weak"): was .55
                {kFxFilter, n, .12f, FxDialV(false, 0.f), FxDialV(false, kFxLOuterIn)}, // the filter's open is .5; lower is darker
                {kFxReverb, 0.f, .8f, FxDialV(false, kFxLInnerEnd), FxDialV(false, 1.f)},
            };
            return t[i < 0 ? 0 : (i >= kFxDialSegs ? kFxDialSegs - 1 : i)];
        }
        // How deep each of a side's two effects is at x (0..1).
        static float FxInnerCurve(float x) { return x < kFxInnerEnd ? sinf(3.14159265f * x / kFxInnerEnd) : 0.f; }
        static float FxOuterCurve(float x) { return x > kFxOuterIn ? sinf(1.57079633f * (x - kFxOuterIn) / (1.f - kFxOuterIn)) : 0.f; }
        static float FxLInnerCurve(float x)
        {
            if(x < kFxLOuterIn) return .5f - .5f * cosf(3.14159265f * x / kFxLOuterIn);
            if(x < kFxLInnerEnd) return .5f + .5f * cosf(3.14159265f * (x - kFxLOuterIn) / (kFxLInnerEnd - kFxLOuterIn));
            return 0.f;
        }
        static float FxLOuterCurve(float x) { return x > kFxLOuterIn ? sinf(1.57079633f * (x - kFxLOuterIn) / (1.f - kFxLOuterIn)) : 0.f; }
        static void FxDialAmounts(float v, float* a, int* seg, float* frac)
        {
            for(int p = 0; p < kFxPages; p++) a[p] = KidEngine::FxNeutral(p);
            *seg = -1;
            *frac = 0.f;
            if(fabsf(v - .5f) <= kFxDryHalf) return;
            const bool right = v > .5f;
            float x = (fabsf(v - .5f) - kFxDryHalf) / (.5f - kFxDryHalf);
            x = x < 0.f ? 0.f : (x > 1.f ? 1.f : x);
            const int ii = right ? 0 : 2, io = ii + 1;
            const FxDialSeg di = FxDial(ii), dout = FxDial(io);
            const float ci = right ? FxInnerCurve(x) : FxLInnerCurve(x), co = right ? FxOuterCurve(x) : FxLOuterCurve(x);
            const float ni = KidEngine::FxNeutral(di.page), no = KidEngine::FxNeutral(dout.page);
            a[di.page] = ni + (di.hi - ni) * ci;
            a[dout.page] = no + (dout.hi - no) * co;
            if(ci >= co) { *seg = ii; *frac = ci; }
            else { *seg = io; *frac = co; }
        }
        // Where the dial sits for a sound's or a layer's saved effects: the
        // spot whose settings are nearest (dry if nothing on the dial is
        // near, as for older sounds with lo-fi or several effects stacked).
        static float FxDialFromAmounts(const float* a)
        {
            float best = .5f, bd = 1e9f;
            for(int k = 0; k <= 200; k++) // from dry outwards, so a tie stays nearer dry
            {
                const float v = .5f + (k % 2 ? 1.f : -1.f) * (float)((k + 1) / 2) * .005f;
                if(v < 0.f || v > 1.f) continue;
                float t[kFxPages];
                int sg;
                float fr;
                FxDialAmounts(v, t, &sg, &fr);
                float dd = 0.f;
                for(int p = 0; p < kFxPages; p++) dd += fabsf(t[p] - a[p]);
                if(dd < bd - 1e-6f) { bd = dd; best = v; }
            }
            // controls-80: then finer, round the best (the curves bend).
            const float c = best;
            for(int k = -25; k <= 25; k++)
            {
                const float v = c + (float)k * .0002f;
                if(v < 0.f || v > 1.f || k == 0) continue;
                float t[kFxPages];
                int sg;
                float fr;
                FxDialAmounts(v, t, &sg, &fr);
                float dd = 0.f;
                for(int p = 0; p < kFxPages; p++) dd += fabsf(t[p] - a[p]);
                if(dd < bd - 1e-7f) { bd = dd; best = v; }
            }
            return best;
        }
        static void FxColor(int page, float amt, float* r, float* g, float* b)
        {
            // controls-51 (Steve): one fixed colour per effect, the
            // amount only changes brightness. Echo blue, warble green,
            // reverb white, lo-fi orange, filter purple.
            static const float col[5][3] = {
                {0.f, 0.f, 1.f},  // echo
                {0.f, 1.f, 0.f},  // warble
                {1.f, 1.f, 1.f},  // reverb
                {1.f, .45f, 0.f}, // lo-fi
                {.7f, 0.f, 1.f},  // filter
            };
            const int i = page < 0 ? 0 : (page > 4 ? 4 : page);
            *r = col[i][0];
            *g = col[i][1];
            *b = col[i][2];
            // Amount also drives brightness: dry is dim, wet is bright.
            // The filter's dry is the middle, so its brightness is how
            // far the knob is from there.
            // controls-51: amt is how far into the dial's range (0..1).
            const float bright = .25f + .75f * amt;
            *r *= bright;
            *g *= bright;
            *b *= bright;
        }

        // Waveform + playhead on the 15 white keys. Drawn first so the
        // pressed-key / pitch-guide draws can override it on a key.
        // One display for loops and sounds: yellow brackets, green playhead
        // (controls-20). The playhead is INTERPOLATED,
        // not snapped to a key: 15 keys is coarse (~0.47 s per key for
        // a 7 s sample, ~160 ms per key for a 4-beat loop at 100 BPM),
        // so the playhead renders as a brightness gradient across the
        // two adjacent keys (weights sum to 1, so it glides smoothly
        // instead of jumping in big steps). The waveform itself stays
        // 15 steps — there are only 15 LEDs to show it on, so finer
        // waveform data has nowhere to go; the playhead is a position,
        // which a two-key gradient genuinely conveys.
        // Hold blue: one white key from the left per loop layer, the
        // first loop leftmost (Dec 4, Steve: "1, for 1 loop, 2 for 2 ...
        // green for loops"). Controls-23: tap one to turn it off or on;
        // on = bright green, off = dim green, so it can be found again.
        // controls-78: the layer the trim knobs act on under held blue,
        // the picked one or else the newest; -1 if none.
        // controls-80 (Steve Dec 17: "i have nothing on chompi and i'm
        // trying to edit the top loop. i feel like the trim knobs should
        // work and not just be dead", "green when it would operate on a
        // loop; blue when it would operate on a sample"): knobs 2/3 move a
        // layer's start and length (as under held blue) whenever there's no
        // sound on CHOMPI for them, or the loop has the knobs: the same
        // layer knob 4 is on, the picked one or the newest. Lights green.
        // controls-114: knobs 1 to 3 change the first loop just made.
        // controls-115 (Steve Dec 31: "the knobs should only about the loop
        // after recording one right?"; "Build 115"): knobs 1 to 3 are on the
        // last thing made. A loop or layer just made has them (green) until
        // a CHOMPI tap or a new recording; playing pads doesn't take them.
        bool LoopKnobs() const
        {
            return !loop_held_ && engine_->KnobsOnLoop() && TrimOnLoop();
        }
        bool TrimOnLoop() const
        {
            if(loop_held_) return true;
            if(engine_->IsLoopEmpty() || engine_->IsLoopSilent()) return false;
            if(engine_->IsRecording() || engine_->GetEditSlot() >= 0) return false;
            return engine_->KnobsOnLoop() || !engine_->TempWaiting();
        }
        // Under held blue: knobs 2 and 3 shape the newest layer (or the
        // first loop), picked or with nothing picked; an older one can't be.
        bool BlueShapes() const
        {
            if(!loop_held_ || engine_->IsLoopEmpty() || engine_->ShapeKind() == 0) return false;
            return !LayerPicked() || sel_layer_ == engine_->GetLoopLayerCount() - 1;
        }
        int TrimLayer() const
        {
            if(engine_->IsLoopEmpty()) return -1;
            if(LayerPicked()) return sel_layer_;
            // controls-101 (Steve Dec 22, "i guess 1", "Yes, amber
            // blink"): under held blue nothing is green until he taps a
            // layer. Until then the layer knobs blink amber and volume
            // sets the whole loop.
            if(loop_held_) return -1;
            return engine_->GetLoopLayerCount() - 1;
        }
        void DrawLoopLayers()
        {
            // controls-45 (Steve Dec 13: "yeah that works"): each layer's
            // key shows its sound live. The picked one is green, a playing
            // one white, both following how loud it is right now (never
            // darker than a floor, so a quiet moment doesn't read as
            // muted), and a muted one steady amber.
            const int n = engine_->GetLoopLayerCount();
            const int knob_layer = TrimLayer();
            for(int i = 0; i < n && i < 15; i++)
            {
                const int sw = white_swid_[i];
                if(sw == 0) continue;
                const float lv = engine_->GetLayerLevel(i);
                const float k = kLayerLvlFloor
                                + (1.f - kLayerLvlFloor) * std::min(1.f, sqrtf(lv) * kLayerLvlGain);
                // controls-56 (Steve Dec 14: "Amber wins"): a muted layer is
                // amber even when it's the picked one, so a tap that mutes
                // the picked layer shows.
                // controls-76 (Steve Dec 16): a layer turned all the way
                // down shows the same steady amber, with no play blink.
                // controls-84 (Steve Dec 18, "Go with these": white = there or live, brighter as a knob goes further; blue = the one sample in focus, CHOMPI and its key only; green = the loop; amber only a short blink for "can't" or "too far"; red = recording):
                // Steve Dec 18 ("revert muted layers so we can see those"):
                // steady amber again.
                if(!engine_->GetLoopLayerOn(i) || engine_->GetLayerVol(i) <= 0.f)
                    SetSmtLedFloat(led_map[sw], kNopeR * kLayerMutedDim, kNopeG * kLayerMutedDim,
                                   kNopeB * kLayerMutedDim);
                // controls-81 (Steve Dec 17: "right green"): green is the
                // layer the knobs act on, the picked one or else the newest,
                // so the key matches the knobs' green; the others white.
                else if(i == knob_layer)
                    SetSmtLedFloat(led_map[sw], kLoopR * k, kLoopG * k, kLoopB * k);
                else
                    SetSmtLedFloat(led_map[sw], k, k, k);
            }
        }
        void DrawTimingDisplay()
        {
            if(timing_brightness_ <= 0.f)
                return;
            float start_frac = 0.f, end_frac = 1.f;
            engine_->GetDisplayWindow(timing_target_, timing_slot_, &start_frac, &end_frac);
            float playhead = engine_->GetDisplayPlayhead(timing_target_, timing_slot_);
            // Reverse: mirror the whole picture, so the keys show the
            // sound in the order it plays — start point (knob 2) on the
            // left, playhead running left to right — matching the knobs.
            // The tape head shows only on a sound that takes longer than
            // 1 s to play (Dec 4, Steve: on a short one it races across
            // the keys and reads as flicker). Loops always show it.
            if(timing_target_ != KidEngine::DisplayTarget::LOOP
               && engine_->GetDisplayPlaySeconds(timing_target_, timing_slot_) < kTapeHeadMinSec)
                playhead = -1.f;
            const bool mirror = DisplayReversed();
            if(mirror)
            {
                const float a = 1.f - end_frac, b = 1.f - start_frac;
                start_frac = a;
                end_frac = b;
                if(playhead >= 0.f)
                    playhead = 1.f - playhead;
            }
            // Keys holding the window's start and end points (the
            // yellow brackets).
            int start_key = (int)(start_frac * 15.f);
            int end_key = (int)ceilf(end_frac * 15.f) - 1;
            if(start_key < 0) start_key = 0;
            if(start_key > 14) start_key = 14;
            if(end_key < start_key) end_key = start_key;
            if(end_key > 14) end_key = 14;
            // Continuous key index of the playhead. The playhead is 0..1
            // inside the trim window, and it runs only on the keys
            // BETWEEN the brackets (Steve Dec 3: "the tape head shouldn't
            // hit the brackets") — the brackets always stay yellow. Key s is lit fully at head_k == s and shares with
            // s + 1 in between, so the head glides from the first inner
            // key to the last. With no key between the brackets there is
            // nowhere to draw it, so it hides.
            float head_k = -1.f;
            const int inner_lo = start_key + 1, inner_hi = end_key - 1;
            if(playhead >= 0.f && inner_hi >= inner_lo)
            {
                const float ph = playhead < 0.f ? 0.f : (playhead > 1.f ? 1.f : playhead);
                head_k = (float)inner_lo + ph * (float)(inner_hi - inner_lo);
            }
            const int head0 = (head_k >= 0.f) ? (int)head_k : -1;
            const float head_frac = (head_k >= 0.f) ? (head_k - (float)head0) : 0.f;
            for(int s = 0; s < 15; s++)
            {
                const int sw = white_swid_[s];
                if(sw == 0)
                    continue;
                // Interpolated playhead: the two adjacent keys share
                // the playhead brightness by distance, overriding the
                // waveform on those keys.
                float head_w = 0.f;
                if(s == start_key || s == end_key)
                    head_w = 0.f; // never over a bracket
                else if(s == head0)
                    head_w = 1.f - head_frac;
                else if(s == head0 + 1)
                    head_w = head_frac;
                if(head_w > 0.f)
                {
                    // Blue on a sound, green on the loop (controls-21,
                    // Steve Dec 4: "samples blue, loops green").
                    const float hb = head_w * timing_brightness_;
                    if(timing_target_ == KidEngine::DisplayTarget::LOOP)
                        SetSmtLedFloat(led_map[sw], kLoopR * hb, kLoopG * hb, kLoopB * hb);
                    else
                        SetSmtLedFloat(led_map[sw], kSampleR * hb, kSampleG * hb, kSampleB * hb);
                    continue;
                }
                // Window edges: the keys holding the start and end points
                // glow in one colour for both (Dec 4, Steve: "both start
                // and end of brackets ... same color"), so the trim window
                // shows even where the recording is quiet. Yellow, like
                // knob 2's and knob 3's rings, for a sound and the loop
                // (controls-20, Steve: "keep yellow/amber limits").
                if(s == start_key || s == end_key)
                {
                    SetSmtLedFloat(led_map[sw], timing_brightness_,
                                   .7f * timing_brightness_, 0.f);
                    continue;
                }
                // Inside the window: the waveform (louder = brighter),
                // with a faint floor so the window's extent shows over
                // silence too. Outside the window: dark.
                float b = 0.f;
                if(s > start_key && s < end_key)
                {
                    const float pk = timing_peaks_[mirror ? 14 - s : s];
                    b = ((pk > kWaveFloor) ? pk : kWaveFloor) * timing_brightness_;
                }
                SetSmtLedFloat(led_map[sw], b, b, b);
            }
        }

        // ---- controls-42: two failure signals (Dec 8, Steve: "ok blinking
        // amber", "let's using blinking red for longer to indicate some
        // kind of 500-like error that's not the users mistake") ----
        // Amber double blink on what he pressed: that did nothing (an
        // empty pad, nothing to save, the last dark key, a 10th layer,
        // the loop busy). Quick red blink for kFaultMs on what's involved:
        // something broke that isn't his fault (the card). Solid red is
        // recording only.
        struct Signal
        {
            int led = -1;
            bool pth = false;
            uint32_t start = 0;
        };
        Signal nope_, fault_;
        static constexpr float kNopeR = 1.f, kNopeG = .45f, kNopeB = 0.f; // amber
        static const uint32_t kNopeBlinkMs = 90;   // on, off, on, off: 360 ms
        // controls-63 (Steve Dec 15: "faster flash and 5 times for error
        // would be clearer").
        // controls-114 (Steve Dec 30: "then red/off (fast and for a longish
        // time) means error"): 100 ms on, 100 off, for 3 s.
        static const uint32_t kFaultOnMs = 100;
        static const uint32_t kFaultPeriodMs = 200;
        void Nope(int led, bool pth)
        {
            nope_.led = led;
            nope_.pth = pth;
            nope_.start = daisy::System::GetNow();
        }
        void Fault(int led, bool pth)
        {
            fault_.led = led;
            fault_.pth = pth;
            fault_.start = daisy::System::GetNow();
        }
        // Whether a fault ending at `until` is in a red part of its blink.
        bool FaultOn(uint32_t until) const
        {
            const int32_t left = (int32_t)(until - now_);
            const uint32_t el = left >= (int32_t)KidEngine::kFaultMs ? 0 : KidEngine::kFaultMs - (uint32_t)left;
            return (el % kFaultPeriodMs) < kFaultOnMs;
        }
        void SetSignal(const Signal& g, float r, float gr, float b)
        {
            if(g.pth)
            {
                SetPthLedFloat(g.led, r, gr, b);
                if(g.led == 5) SetPthLedFloat(6, r, gr, b); // the purple knob has two
            }
            else
                SetSmtLedFloat(g.led, r, gr, b);
        }
        uint32_t SignalAge(const Signal& g) const
        {
            const int32_t d = (int32_t)(now_ - g.start);
            return d < 0 ? 0u : (uint32_t)d;
        }
        void DrawSignals()
        {
            bool song = false;
            uint32_t until = 0;
            if(engine_->LongFailedRecently(now_, &song, &until))
            {
                SetPthLedFloat(song ? kPthLoop : kPthChompi, FaultOn(until) ? 1.f : 0.f, 0.f, 0.f);
            }
            if(fault_.led >= 0)
            {
                const uint32_t el = SignalAge(fault_);
                if(el >= KidEngine::kFaultMs)
                    fault_.led = -1;
                else
                    SetSignal(fault_, (el % kFaultPeriodMs) < kFaultOnMs ? 1.f : 0.f, 0.f, 0.f);
            }
            if(nope_.led >= 0)
            {
                const uint32_t el = SignalAge(nope_);
                if(el >= 4 * kNopeBlinkMs)
                    nope_.led = -1;
                else
                {
                    const float k = (el / kNopeBlinkMs) % 2 == 0 ? 1.f : 0.f;
                    SetSignal(nope_, kNopeR * k, kNopeG * k, kNopeB * k);
                }
            }
        }

        // Compose the frame, then ALWAYS send it. The boot phases (slot-load
        // bar, rainbow, smile) return early out of
        // ComposeLeds. Before Dec 3 that early return also skipped
        // fill_led_data(), so no boot frame ever reached the LEDs and the
        // keys stayed dark through the whole boot (Steve Dec 3: the
        // rainbow and smile never show). Stock TAPE/WAVE pages likewise
        // call fill_led_data() at the end of every Draw.
        void DrawLeds()
        {
            ComposeLeds();
            DrawSignals();
            DrawBattWarning();
            fill_led_data();
        }

        void ComposeLeds()
        {
            // Clear everything, then set what is lit. (DrawLeds sends it.)
            for(int i = 0; i < 25; i++)
                SetSmtLedFloat(i, 0.f, 0.f, 0.f);
            for(int i = 0; i < 10; i++)
                SetPthLedFloat(i, 0.f, 0.f, 0.f);


            // ---- slot loading progress ----
            // At power-on the engine loads kid_01..kid_25.wav from the SD
            // card, which takes a few seconds — and until now nothing
            // moved on the LEDs during it, so a static purple frame just
            // sat there looking frozen. Show a progress bar instead: the
            // white keys light up left-to-right as slots load (25 slots
            // over 15 keys), with the next key pulsing so it's visibly
            // alive. Once loading finishes, the boot animation below
            // runs as before.
            if(engine_->IsLoadingSlots())
            {
                // Fractional progress (0.0..25.0): slots done plus the
                // fraction of the current slot already read, so a large
                // file in one slot still moves the bar instead of sitting
                // still while its chunks load.
                const float done = engine_->GetLoadProgressFrac();
                const float keys = done * 15.f / 25.f; // 0.0..15.0
                const int lit = (int)keys; // keys fully lit
                const float frac = keys - (float)lit; // partial next key
                for(int s = 0; s < 15; s++)
                {
                    const int sw = white_swid_[s];
                    if(sw == 0)
                        continue;
                    if(s < lit)
                        SetSmtLedFloat(led_map[sw], 0.2f, 0.4f, 1.f);
                    else if(s == lit)
                        SetSmtLedFloat(led_map[sw],
                                       0.2f * frac, 0.4f * frac, 1.f * frac);
                }
                return;
            }

            // (The battery shows in the smile's face: see FaceMouth.)

            // ---- boot animation: chaotic rainbow flashing,
            //      fading out, resolving into a white smiley face ----
            // Runs once at power-on: chaotic rainbow flashing ~2 s,
            // fade-out to dark ~0.8 s, smile hold 10 s, fade ~0.4 s.
            // Purely visual — input and audio keep working underneath,
            // and a key press ends it early (during the flashing, the
            // fade-out, or the smile) so the keys answer immediately.
            // White keys only for the flashing (Steve Dec 1), and the
            // rainbow is BACK — chaotic, not a sweep or a fade-in:
            // each key flashes on and off in its own rainbow colour
            // by position. The smile is the kid-specific part — the
            // device smiles at him when it turns on. Eyes are two
            // panel LEDs (PTH 2 and PTH 4, near knobs 2 and 4); the
            // mouth bends up to the black keys (D#3 and A#4 at the
            // ends, white keys E3..A4 in the middle). Unlit keys and
            // panel LEDs read as dark — DrawLeds clears all of them
            // at the top of every frame, so only lit ones show.
            // After it ends, the normal state takes over below.
            if(!boot_anim_done_)
            {
                if(!boot_anim_started_)
                {
                    boot_anim_start_ = now_;
                    boot_anim_started_ = true;
                    // Snapshot keys already down: a key held from before
                    // boot (or a phantom press) must not kill the
                    // animation on its first frame — only a NEW press
                    // after the animation starts ends it early.
                    boot_keys_down_mask_ = 0;
                    for(int sw = 7; sw <= 31; sw++)
                        if(key_down_[sw])
                            boot_keys_down_mask_ |= (1u << sw);
                    // Chaotic flashing: seed a small xorshift PRNG
                    // from the millisecond timer at boot (varies per
                    // boot — SD load time alone jitters it by tens of
                    // ms), then give each white key a random starting
                    // state (on or off) and a random first toggle
                    // time, so the first frame is already chaotic,
                    // not all-off or all-on. Visual only — not
                    // cryptography, just a different pattern each
                    // time the device turns on.
                    boot_rand_state_ = boot_anim_start_;
                    if(boot_rand_state_ == 0)
                        boot_rand_state_ = 0x9E3779B9u;
                    for(int w = 0; w < 15; w++)
                    {
                        boot_flash_on_[w] = (BootRand() & 1u) != 0;
                        boot_flash_next_[w] = BootRand()
                            % (kBootFlashMaxMs - kBootFlashMinMs + 1)
                            + kBootFlashMinMs;
                    }
                }
                // A key ends the animation only if it went down AFTER
                // the animation started — keys already down at start
                // (held from before boot, or a phantom press) are
                // ignored, so the rainbow/smile isn't killed on its
                // first frame by a key that was already held.
                // And during the rainbow itself (the first ~2.8 s),
                // key presses are ignored entirely: the rainbow is
                // short, and a phantom press must not kill it before
                // it ever shows. (Steve Dec 3: never sees the rainbow,
                // even with no keys touched — a phantom press was
                // likely killing it on the first frame after the
                // snapshot.) A key press ends only the smile.
                const uint32_t boot_el = now_ - boot_anim_start_;
                const bool in_rainbow =
                    (boot_el < kBootAnimMs + kBootFadeOutMs);
                bool any_key_down = false;
                if(!in_rainbow)
                {
                    for(int sw = 7; sw <= 31; sw++)
                    {
                        if(key_down_[sw]
                           && (boot_keys_down_mask_ & (1u << sw)) == 0)
                        {
                            any_key_down = true;
                            break;
                        }
                    }
                }
                if(any_key_down)
                {
                    boot_anim_done_ = true;
                }
                else if(in_rainbow)
                {
                    // Chaotic RAINBOW flashing, white keys only, then
                    // a fade-out to dark: every key blinks independently
                    // in its own rainbow colour by POSITION (red on the
                    // left through magenta on the right, same palette
                    // as WAVE's), hard on/off, no rhythm, no order. Each
                    // key holds a state and a next-toggle time; when
                    // the clock passes it, the key flips and draws a
                    // new random interval in [100, 400] ms. Draw runs
                    // at ~60 Hz, so the toggles land within a frame.
                    // Once the flashing phase ends, the same pattern
                    // keeps toggling but scales down to dark over
                    // kBootFadeOutMs, so the rainbow fades away before
                    // the smile appears. Panel LEDs stay dark here.
                    float fade = 1.f;
                    if(boot_el >= kBootAnimMs)
                        fade = 1.f - (float)(boot_el - kBootAnimMs)
                                   / (float)kBootFadeOutMs;
                    static const float rainbow_r[8] =
                        {1.f, 1.f, 1.f, 0.f, 0.f, .29f, .93f, 1.f};
                    static const float rainbow_g[8] =
                        {0.f, .57f, 1.f, 1.f, 0.f, 0.f, .51f, 0.f};
                    static const float rainbow_b[8] =
                        {0.f, 0.f, 0.f, 0.f, 1.f, .51f, .93f, 0.f};
                    for(int w = 0; w < 15; w++)
                    {
                        if(boot_el >= boot_flash_next_[w])
                        {
                            boot_flash_on_[w] = !boot_flash_on_[w];
                            boot_flash_next_[w] = boot_el + BootRand()
                                % (kBootFlashMaxMs - kBootFlashMinMs + 1)
                                + kBootFlashMinMs;
                        }
                        if(boot_flash_on_[w])
                        {
                            const float u = (float)w / 14.f * 7.f;
                            const int i0 = u >= 7.f ? 6 : (int)u;
                            const float frac = u - (float)i0;
                            const float r = (rainbow_r[i0]
                                          + (rainbow_r[i0 + 1] - rainbow_r[i0]) * frac) * fade;
                            const float g = (rainbow_g[i0]
                                          + (rainbow_g[i0 + 1] - rainbow_g[i0]) * frac) * fade;
                            const float b = (rainbow_b[i0]
                                          + (rainbow_b[i0 + 1] - rainbow_b[i0]) * frac) * fade;
                            SetSmtLedFloat(led_map[white_swid_[w]], r, g, b);
                        }
                    }
                    return; // panel LEDs stay dark until the smile
                }
                else if(boot_el < kBootAnimMs + kBootFadeOutMs + kBootSmileMs + kDisplayFadeMs)
                {
                    // Smile: white. Eyes are two PANEL LEDs (PTH 2 and
                    // PTH 4 — knob 2 and knob 4, flanking knob 3 at the
                    // centre of the knob row) at full brightness. Mouth
                    // bends up to the black keys: ends are D#3 and A#4
                    // (upper row), middle is white keys E3..A4 (white
                    // indices 2..12, lower row) — all full brightness,
                    // no arc; the 2D shape (ends lifted to the black
                    // row) is the curve. All other keys and panel LEDs
                    // dark. Fades out over the last 0.4 s.
                    const uint32_t smile_start = kBootAnimMs + kBootFadeOutMs;
                    float fade = 1.f;
                    if(boot_el >= smile_start + kBootSmileMs)
                        fade = 1.f - (float)(boot_el - smile_start - kBootSmileMs)
                                   / (float)kDisplayFadeMs;
                    // Battery face (Dec 4, Steve: "it should just be the
                    // smile ... smile with green eyes when full, frown
                    // with red eyes when empty"). The mouth's shape and
                    // the eyes' colour both show the level; the mouth is
                    // white. Charging: the eyes breathe. (The green
                    // "logging build" eyes are gone: the eyes are the
                    // battery now, and kid_log.txt names the build.)
                    float er, eg, eb;
                    FaceEyes(BootBattLevel(), &er, &eg, &eb);
                    if(hw_ != nullptr && hw_->IsCharging())
                    {
                        const uint32_t ph = (boot_el - smile_start) % kChargeBreathMs;
                        const float tri = ph < kChargeBreathMs / 2
                            ? (float)ph / (kChargeBreathMs / 2)
                            : (float)(kChargeBreathMs - ph) / (kChargeBreathMs / 2);
                        const float k = kChargeBreathMin + (1.f - kChargeBreathMin) * tri;
                        er *= k; eg *= k; eb *= k;
                    }
                    SetPthLedFloat(kBootEyePthL, er * fade, eg * fade, eb * fade);
                    SetPthLedFloat(kBootEyePthR, er * fade, eg * fade, eb * fade);
                    // controls-42: no card, or one that won't read. Every
                    // key blinks red, slowly (a fault), in place of the
                    // mouth: nothing will save. The eyes still show the
                    // battery.
                    if(!engine_->CardOk())
                    {
                        const float on = ((boot_el - smile_start) % kFaultPeriodMs) < kFaultOnMs ? fade : 0.f;
                        for(int i = 0; i < 25; i++)
                            SetSmtLedFloat(i, on, 0.f, 0.f);
                        return;
                    }
                    const uint32_t mouth = FaceMouth(BootBattLevel());
                    for(int sw = 7; sw <= 31; sw++)
                    {
                        const int k = (int)key_map[sw] - 48;
                        if(k >= 0 && k < 25 && (mouth & (1u << k)))
                            SetSmtLedFloat(led_map[sw], fade, fade, fade);
                    }
                    return;
                }
                boot_anim_done_ = true;
            }

            // ---- piano keys (SMT LEDs) ----
            // Slot "has a recording" indicators — ONLY while CHOMPI is armed.
            // While armed the wave isn't drawn: the keys show only which
            // hold a sound.
            // The pick lights wait out the CHOMPI tap window, so two or
            // two taps never flash them.
            // The pick lights show the moment CHOMPI goes down (Dec 4,
            // Steve: "keys with samples should light up instantly when you
            // hit the chompi key"), and stay after a tap. A hold that
            // turns into a recording takes them away at 1 s; two taps arm
            // hands-free and put them out.
            // controls-84 (Steve Dec 18: "5 is weird. first all of the keys
            // with samples light up, then after a second we get the burst
            // of amber flash. it should only do the amber flash."): over a
            // playing loop a hold records nothing, so the keys stay as they
            // are while CHOMPI is down; a tap lights them on release.
            const bool chompi_press_lights = chompi_held_ && !chompi_over_loop_
                && !engine_->IsRecording() && !engine_->IsHandsFreeArmed()
                && now_ - chompi_press_time_ < kChompiHoldMs;
            const bool armed = ((now_ < select_armed_until_) && now_ >= select_shown_at_)
                || chompi_press_lights;
            // controls-33: one tap brings a sound here, two send it out.
            // CHOMPI held shows what letting go would do.
            const bool sending = armed && !chompi_press_lights && pick_mode_ == PickMode::SEND;
            // controls-41: after one CHOMPI tap with a sound on it, CHOMPI
            // blinks crisp too (a dark key would take it).
            const bool picking = armed && !chompi_press_lights && pick_mode_ == PickMode::BRING
                && CanKeep();
            // Per-key: every pad with a sound is lit all the time, and a
            // pad without one stays dark (Dec 4, Steve: "in per-key mode,
            // all the keys with samples should be lit").
            const bool per_key = engine_->GetPerKeyMode();
            // Hold blue (+ turn the big knob): the white keys show the
            // loop's levels from the left, first loop then layers. Bright
            // = on, dim = turned off, dark = none.
            // controls-44: hold blue + knob 1 with the loop stopped, the
            // next loop's bars: that many keys from the left, green.
            // controls-52 (Steve Dec 14, A15: "pausing and hitting blue
            // still shows the obsolete loop editor", "if i rotate knob1 i
            // see the display i actually want"): with the loop stopped,
            // holding blue shows the bars straight away, not the layers.
            // controls-78 (Steve Dec 16: "held blue shows two different
            // displays on keyboard", "The simplest single display sounds
            // fine"): one display. The layers whenever there are any; the
            // bar count only while knob 1 turns, or with no loop yet.
            const bool blue_open = loop_peeled_ || now_ - loop_press_time_ >= kLayerShowMs;
            // controls-79 (Steve Dec 16: "we could try by ear and bring
            // it back if we want it"): one display under held blue, the
            // layers; no trim or bar count display.
            const bool show_layers = loop_held_ && engine_->GetLoopLayerCount() > 0 && blue_open;
            if(show_layers)
                DrawLoopLayers();
            // controls-84 (Steve Dec 18: "some glitchiness with trim editor.
            // i think it gets messed up in per key mode when trimming b/c the
            // keys are already lit. you should turn off lit sample keys in per
            // key mode while trimming."): while the trim display shows, the
            // pads stay dark (the black keys too), so only the waveform shows;
            // they come back once it has faded.
            const bool trim_shown = timing_brightness_ > 0.f;
            if(per_key && !armed && !show_layers && !trim_shown)
            {
                for(int slot = 0; slot < 25; slot++)
                {
                    if(slot_swid_[slot] == 0 || !engine_->SlotHasRecording(slot))
                        continue;
                    // controls-78 (Steve Dec 16: "we shoud indicte it's
                    // playing then"): a sound key lights white while its
                    // sound plays, following how loud it is, like the
                    // layer keys under blue; dim again when it ends.
                    const float lv = engine_->GetSlotLevel(slot);
                    if(lv > .003f && engine_->GetSlotSource(slot) == KidSlotSource::MIC)
                    {
                        const float k = kLayerLvlFloor
                                        + (1.f - kLayerLvlFloor) * std::min(1.f, sqrtf(lv) * kLayerLvlGain);
                        SetSmtLedFloat(led_map[slot_swid_[slot]], k, k, k);
                    }
                    else if(engine_->SlotPending(slot) && slot != engine_->GetTempOrigin())
                        SetKeyRest(slot, UnsavedBreath()); // controls-87: its edits aren't saved
                    else
                        SetKeyRest(slot, 1.f);
                }
                // (controls-83: no pad is green for the loop that plays; a
                // loop's key is a sound, and a tap on it plays that sound.)
                // The pad whose sound is on CHOMPI is blue, with CHOMPI
                // (controls-24: blue means on the workbench).
                // controls-83 (Steve Dec 18: "when i tap chompi and then a
                // sample key ... it just blinks but doesn't seem to do
                // anything. shouldn't it select that key for editing and turn
                // it blue?"; his "the sample under edit should be blue"): the
                // key whose sound is on CHOMPI stays blue as long as it's
                // there, as CHOMPI shows it: steady and dim while it's as
                // kept, breathing once it's changed. (This undoes controls-82's
                // "blue only in the save window" at rest.)
                DrawTakePad(UnsavedBreath()); // in step with CHOMPI
                {
                    const int eo = engine_->GetTempOrigin();
                    if(TakePad() < 0 && engine_->TempWaiting() && eo >= 0 && eo < 25
                       && slot_swid_[eo] != 0 && engine_->SlotHasRecording(eo))
                    {
                        // controls-84 (Steve Dec 18: "Per-key, the key under
                        // edit stays blue: it's dim, should be bright"): full
                        // blue while it's as kept, breathing once changed.
                        const float lv = ChompiUnsaved() ? UnsavedBreath() : 1.f;
                        SetSmtLedFloat(led_map[slot_swid_[eo]], kSampleR * lv, kSampleG * lv, kSampleB * lv);
                    }
                }
            }
            if(!armed && !show_layers)
                DrawTimingDisplay();
            if(armed)
            {
                // Keys with a sound: dim white. Lit always means a sound
                // lives there and dark means empty (Dec 4, Steve: "Lit
                // means full"), so a sound is sent to a dark key. The
                // active sound's key is blue, so you can find it to come
                // back to it (controls-20). Per-key: once picked.
                // controls-24: with a key's sound on CHOMPI, that key.
                // controls-41 (Dec 7, Steve: "we don't want keys blinking
                // for no reason like that"): they stay steady, at rest
                // brightness; only CHOMPI blinks to show the keys are open.
                const bool can_keep = CanKeep();
                const bool loops_win = pick_mode_ == PickMode::LOOPS && !chompi_press_lights;
                if(loops_win)
                    DrawLoopWindow();
                int active = -1;
                if(engine_->GetTempOrigin() >= 0 || (!can_keep && !engine_->GetPerKeyMode()))
                    active = engine_->GetTempOrigin() >= 0 ? engine_->GetTempOrigin()
                                                           : engine_->GetSelectedSlot();
                // controls-81 (Steve Dec 17: "if there's a loop and a sample
                // loaded then maybe we need to light up a blue and green key
                // where they came from?", "Save window only"): the loop's own
                // key is steady green while the window is open, beside the
                // blue key of CHOMPI's sound. A new loop has no key: nothing.
                const int lpk = engine_->GetLoopPad();
                const int loop_src = (lpk >= 0 && lpk < 25 && engine_->LoopSendable()
                                      && engine_->SlotHasRecording(lpk)) ? lpk : -1;
                const float lv = 1.f;
                // controls-100 (Steve Dec 22: "it's a little hard to spot
                // blue when editing a sample", "i think the throbbing blue
                // is just a little more visible, even if dimmer", "Match
                // per-key"): the blue key breathes with CHOMPI while its
                // sound has unsaved edits, steady when not, as in per-key;
                // and with a blue key showing, the other keys go faint, so
                // white on three dies doesn't outshine one blue die.
                const int chrom_save = (picking && !loops_win) ? ChromSaveKey() : -1;
                const bool blue_on = (active >= 0 && active < 25 && slot_swid_[active] != 0
                                      && engine_->SlotHasRecording(active))
                                     || (chrom_save >= 0 && slot_swid_[chrom_save] != 0);
                const float bl = ChompiUnsaved() ? UnsavedBreath() : 1.f;
                const float rest = blue_on ? kKeyFaint / kKeyDim : lv;
                for(int slot = 0; slot < 25 && !loops_win; slot++)
                {
                    if(slot_swid_[slot] == 0 || !engine_->SlotHasRecording(slot))
                        continue;
                    if(slot == active)
                        SetSmtLedFloat(led_map[slot_swid_[slot]], kSampleR * bl, kSampleG * bl, kSampleB * bl);
                    else if(slot == loop_src)
                        SetSmtLedFloat(led_map[slot_swid_[slot]], kLoopR * lv, kLoopG * lv, kLoopB * lv);
                    else
                        SetKeyRest(slot, rest);
                }
                // controls-50 (Dec 14, Steve: "i was expecting only keys
                // with recordings to be lit"): empty keys stay dark in the
                // pick window. The faint save glow (controls-41) read the
                // same as a lit key on the device.
                // The take's pad: steady while the keys are open (no key
                // blinks then), in step with CHOMPI's blink when sending.
                if(loops_win)
                    ; // controls-89: only loops show
                else if(picking)
                    DrawTakePad(1.f);
                else if(sending && !send_loop_)
                    DrawTakePad(SendBlinkOn() ? 1.f : 0.f);
                else
                    DrawTakePad(UnsavedBreath());
                // controls-102: chromatic's save key breathes blue, as the
                // take is unsaved, while the window is open.
                if(chrom_save >= 0 && slot_swid_[chrom_save] != 0)
                {
                    const float cb = UnsavedBreath();
                    SetSmtLedFloat(led_map[slot_swid_[chrom_save]], kSampleR * cb, kSampleG * cb, kSampleB * cb);
                }
            }
            // Pressed keys: blue while armed, white otherwise.
            // Per-key: a pad without a sound never lights, even pressed
            // (Dec 4, Steve: "should not flash when tapped").
            for(int sw = 7; sw <= 31; sw++)
            {
                const int ks = (int)key_map[sw] - 48;
                if(per_key && ks >= 0 && ks < 25 && !engine_->SlotHasRecording(ks)
                   && ks != TakePad())
                    continue;
                // A key pressed after a CHOMPI tap isn't a note: its
                // lights are the keep / clear blinks, and a cleared key
                // stays dark while still held.
                if(!key_down_[sw] || sw == gesture_key_)
                    continue;
                // controls-45: a layer key held under blue keeps showing
                // its layer, so the long press's mute is seen at once.
                if(sw == layer_key_)
                    continue;
                if(armed)
                    SetSmtLedFloat(led_map[sw], kPressR, kPressG, kPressB);
                else
                    SetSmtLedFloat(led_map[sw], 1.f, 1.f, 1.f);
            }

            // Two CHOMPI taps, then holding a lit key (controls-33): it
            // drains (and fills with CHOMPI's sound) as it's held; let go
            // early and it runs back. The spare dark key flashes red: no.
            float hold_chompi = -1.f; // CHOMPI's level from a hold, else -1
            if(store_pending_ && store_key_ >= 0)
            {
                // controls-41 (Steve: "Add both"): a lit key pressed after
                // one CHOMPI tap brightens at once, to full, until the
                // press is too long to be a tap (then it drains).
                if(store_bring_ && now_ - store_key_time_ < kBringTapMs)
                {
                    const float m = fmaxf(send_old_[0], fmaxf(send_old_[1], send_old_[2]));
                    const float k = m > 0.f ? 1.f / m : 0.f;
                    SetSmtLedFloat(led_map[store_key_], send_old_[0] * k, send_old_[1] * k, send_old_[2] * k);
                }
                else
                    hold_chompi = DrawSendHold(store_key_, StoreHoldP(now_), send_old_);
            }
            // controls-51 (Steve Dec 14, findings 3 and 22: "it used to
            // be simple and nice"; clearing "should be just the key
            // draining"): while a key is held, only the key changes.
            // CHOMPI and yellow stay as they are.
            (void)hold_chompi;
            // Keeping a sound: CHOMPI blinked, a key was touched, and now
            // the key blinks blue (green for a loop), at least 1 s and
            // until the card write is done, then rests like any key with a
            // sound. A failed write turns it red instead (below).
            bool store_failed = false;
            const float kc[3] = {store_blink_loop_ ? kLoopR : kSampleR, store_blink_loop_ ? kLoopG : kSampleG,
                                 store_blink_loop_ ? kLoopB : kSampleB};
            // controls-64 (Steve Dec 15: "it should blink once i've held
            // the key long enough for save to register, not after i
            // release"): the blinks start the moment the save registers,
            // key held or not (controls-62 waited for the lift).
            if(store_blink_key_ >= 0)
            {
                const uint32_t el = now_ - store_blink_start_;
                if(engine_->StorePending() || el < kSavedBlinkMinMs)
                {
                    const float k = (el / kSavedBlinkMs) % 2 == 0 ? 1.f : 0.f;
                    SetSmtLedFloat(led_map[store_blink_key_], kc[0] * k, kc[1] * k, kc[2] * k);
                }
                else
                    store_blink_key_ = -1;
            }

            // controls-61 (Steve Dec 15: "the drain to delete a piano key
            // works, but we need a blnk to confirm the operation succeeded
            // at the end"): once drained, the cleared key blinks white once
            // (as a knob's tap flash), held until the card is done, then
            // goes dark. A failed clear turns red (below).
            if(clear_blink_key_ >= 0)
            {
                const uint32_t el = now_ - clear_blink_start_;
                if(el < kClearBlinkMs || engine_->StoreBusy())
                    SetSmtLedFloat(led_map[clear_blink_key_], 1.f, 1.f, 1.f);
                else
                    clear_blink_key_ = -1;
            }

            // Reopening a loop key (controls-26): the key and yellow
            // (controls-34) blink green until its layers are back in the
            // looper.
            const bool reopening = reopen_key_ >= 0 && (int32_t)(now_ - reopen_blink_start_) >= 0
                && (now_ < reopen_blink_until_ || engine_->IsLoopReopening());
            const bool reopen_wait = reopen_key_ >= 0 && (int32_t)(now_ - reopen_blink_start_) < 0;
            const bool reopen_blink_on = ((now_ - reopen_blink_start_) / 250) % 2 == 0;
            if(reopening)
                SetSmtLedFloat(led_map[reopen_key_], reopen_blink_on ? kLoopR : 0.f,
                               reopen_blink_on ? kLoopG : 0.f, reopen_blink_on ? kLoopB : 0.f);
            else if(!reopen_wait)
                reopen_key_ = -1;
            // controls-82 (Steve Dec 18: "we should do same with samples (but
            // blue and chompi)"): a sound brought back to CHOMPI: its key
            // blinks blue for a second, in step with CHOMPI's blue blink.
            if(bring_key_ >= 0 && now_ < bring_flash_until_)
            {
                const float on = ((bring_flash_until_ - now_) / 250) % 2 == 1 ? 1.f : 0.f;
                SetSmtLedFloat(led_map[bring_key_], kSampleR * on, kSampleG * on, kSampleB * on);
            }
            else
                bring_key_ = -1;

            // Store result: only failure shows. On success the blue blink
            // just ends (it runs for max(2 s, the store), so it completes
            // its last flash cleanly) — a green flash on top of it was
            // redundant noise. On failure the destination key flashes red
            // for 3 s, so a failed save is visible (the sample still plays
            // from RAM, but it won't survive a power cycle).
            {
                int res_slot = -1;
                uint32_t res_until = 0;
                const auto res = engine_->GetStoreResult(&res_slot, &res_until);
                if(res == KidEngine::StoreResult::FAIL
                   && res_slot >= 0 && res_slot < 25 && now_ < res_until)
                {
                    // controls-42: a fault blinks red, slowly.
                    const float on = FaultOn(res_until) ? 1.f : 0.f;
                    SetSmtLedFloat(led_map[slot_swid_[res_slot]], on, 0.f, 0.f);
                }
            }

            // controls-80: a sung take's note, on its key as it plays
            // (chromatic; not over the pick window or the layers).
            if(!per_key && !armed && !show_layers)
                DrawSungNote();
            // Pitch guide (on top — it answers the knob). Both modes: the
            // note's key in white over the keys' own lights (controls-43).
            DrawPitchGuide(per_key);
            DrawLiveNote(per_key); // controls-43: the sung note, then the take's

            // ---- CHOMPI button LED (PTH 0) ----
            // Priority: recording (solid red) > save failed (solid red,
            // like the key) > saving (blinking blue, in step with the
            // destination key) > armed (blinking blue) > temp waiting
            // (slow blue breathing while unsaved, controls-32; solid blue once
            // kept) > loop picked (green) > off.
            // A failed settings save (kid_meta.dat) also shows solid red
            // for 3 s: otherwise it would be invisible until the next boot.
            uint32_t meta_until = 0;
            if(engine_->MetaSaveFailedRecently(now_, &meta_until))
                store_failed = true;
            // Recording: solid red, blinking fast in the last second
            // before the 7 s buffer is full. When it fills, the red goes
            // off and CHOMPI turns blue (a sound is waiting), the same as
            // letting go (Dec 3, Steve: "maybe red light goes off").
            if(engine_->IsRecording())
            {
                // controls-68 (Steve Dec 15: "chompi is less red"): steady
                // full red the whole take (controls-33 had it follow the
                // mic, so a quiet sound looked half off).
                // controls-114: the last second flickers red and white (red
                // and off is a fault now).
                if(engine_->TempSecondsLeft() > 1.f || ((now_ / 100) % 2) == 0)
                    SetPthLedFloat(kPthChompi, 1.f, 0.f, 0.f);
                else
                    SetPthLedFloat(kPthChompi, 1.f, 1.f, 1.f);
            }
            else if(engine_->IsHandsFreeArmed())
            {
                // Hands-free, armed: red and white by turns until the first
                // sound (controls-114, Steve Dec 30: "maybe arming should
                // blink red/white instead of red/off").
                const float w = ((now_ / 250) % 2) == 0 ? 0.f : 1.f;
                SetPthLedFloat(kPthChompi, 1.f, w, w);
            }
            else if(chompi_held_ && engine_->IsPrerolling()
                    && now_ - chompi_press_time_ >= kChompiHoldMs - kChompiRedMs)
            {
                // Held, already capturing (the pre-roll, so a recording
                // keeps its start): no red before 0.6 s, then a 0.4 s fade
                // to full red at 1 s, when the hold counts as a recording
                // (controls-32, Dec 5, Steve: tapping CHOMPI to save "turns
                // indicator red for a second", then "the transition to red
                // should take 0.4s", "fade starts at 0.6s"; it was a dim
                // red at once, full at 1 s). Before that: the pick lights.
                float f = (float)(now_ - chompi_press_time_ - (kChompiHoldMs - kChompiRedMs))
                          / (float)kChompiRedMs;
                if(f > 1.f)
                    f = 1.f;
                SetPthLedFloat(kPthChompi, f, 0.f, 0.f);
            }
            else if(store_failed) // controls-42: the settings save, a fault
                SetPthLedFloat(kPthChompi, FaultOn(meta_until) ? 1.f : 0.f, 0.f, 0.f);
            // controls-91 (Steve Dec 20: "the chompi key isn't involved here.
            // but both the leds above blue and yellow should flash"): in the
            // loops' window CHOMPI shows what it always does; yellow and
            // blue blink (below). Pressed, CHOMPI blinks blue (the BRING
            // window, controls-89).
            else if((sending && !send_loop_) || picking
                    || (armed && !chompi_press_lights && pick_mode_ == PickMode::BRING))
            {
                // controls-81 (Steve Dec 17: "... else white"): every CHOMPI
                // tap blinks, white when there's nothing to save.
                // A sound can go out: CHOMPI blinks, crisp and quick, in
                // the colour of what it holds; white when empty (then a
                // 2 s hold clears a key).
                if(SendBlinkOn())
                {
                    float cr, cg, cb;
                    ChompiColour(&cr, &cg, &cb);
                    SetPthLedFloat(kPthChompi, cr, cg, cb);
                }
            }
            else if(sending && send_loop_)
            {
                // controls-79 (Steve Dec 16: "chompi should blink green not
                // yellow key then"): CHOMPI puts things on keys, sounds and
                // loops, so it blinks for every save window: blue for a
                // sound, green for a loop.
                if(SendBlinkOn())
                    SetPthLedFloat(kPthChompi, kLoopR, kLoopG, kLoopB);
            }
            else if(now_ < bring_flash_until_)
            {
                // controls-79 (Steve Dec 16: "when restoring, chompi should
                // flash blue for a sample"): a sound brought from a key
                // blinks CHOMPI blue for a second.
                if(((bring_flash_until_ - now_) / 250) % 2 == 1)
                    SetPthLedFloat(kPthChompi, kSampleR, kSampleG, kSampleB);
            }
            else if(engine_->TempWaiting()
                    || (engine_->GetPerKeyMode() && engine_->GetEditSlot() >= 0))
            {
                // controls-32: breathing blue while a fresh take is unsaved,
                // in both modes; solid once kept. Per-key edit (controls-23,
                // Steve: "the key and chompi led turn blue"): a pad is
                // picked and the knobs edit it. controls-34: dim while the
                // knobs are on the loop (yellow lit instead); CHOMPI never
                // shows the loop now.
                // controls-52 (Steve Dec 14: CHOMPI blue "seems irrelevant
                // while a loop plays"): off while the loop is heard, unless
                // its sound is unsaved (then it still breathes).
                // controls-82 (Steve Dec 18: "probably that was a mistake.
                // we want chompi lit (but dimmer) if there's a sound there
                // you can start editing."): a saved sound on CHOMPI is a
                // steady dim blue, loop or no loop; it breathes while
                // unsaved (10% to full, controls-80); empty is dark.
                const float lv = ChompiUnsaved() ? UnsavedBreath() : kChompiSaved;
                SetPthLedFloat(kPthChompi, kSampleR * lv, kSampleG * lv, kSampleB * lv);
            }

            // controls-91: the loops' window (the yellow+blue chord): yellow
            // and blue blink together, crisp, green (white with no loop to
            // keep: a tap can only bring one back or clear).
            const bool loops_win = armed && !chompi_press_lights && pick_mode_ == PickMode::LOOPS;
            float lwr = 0.f, lwg = 0.f, lwb = 0.f;
            if(loops_win && ((now_ - loop_send_t0_) / 250) % 2 == 0)
            {
                if(lc_pending_ || LoopCanGo()) { lwr = kLoopR; lwg = kLoopG; lwb = kLoopB; }
                else lwr = lwg = lwb = 1.f;
            }
            // ---- play LED (PTH 7): teal while playing, dim when a loop exists ----
            // A loop peeled to silence shows as no loop (controls-21).
            // controls-82 (Steve Dec 18, light audit: "dark too"): blue is
            // dark, and green only while held on a loop (yellow already
            // shows there's one).
            if(loops_win)
                SetPthLedFloat(kPthPlay, lwr, lwg, lwb);
            else if(loop_held_ && loop_turned_)
            {
                // Hold blue + turn knob 6 (controls-32, on blue since
                // controls-41): green as bright as the loop's volume.
                const float lv = kLoopVolMin + (1.f - kLoopVolMin) * loop_vol_;
                SetPthLedFloat(kPthPlay, lv * kLoopR, lv * kLoopG, lv * kLoopB);
            }
            else if(loop_held_ && !engine_->IsLoopEmpty() && !engine_->IsLoopSilent())
                SetPthLedFloat(kPthPlay, kLoopR, kLoopG, kLoopB);

            // ---- loop LED (PTH 8) ----
            // controls-31: a quick bright green flash when auto beat has
            // just put a take's hits on the beat.
            // controls-99 (Steve Dec 21: "the thing i'm watching then is the
            // red light. it should mark each measure (bar?) with a quick
            // white flash, and a double flash at the end"): a take (the
            // first loop or a layer) that closes and plays on flashes
            // white twice, 80 ms each, 80 ms apart.
            {
                const KidLoopState tls = engine_->GetLoopState();
                const bool rec = tls == KidLoopState::RECORDING
                                 || (tls == KidLoopState::OVERDUBBING && !engine_->IsLayerArmed());
                if(take_rec_was_ && !rec && engine_->IsLoopPlaying())
                    take_close_at_ = now_ ? now_ : 1u;
                take_rec_was_ = rec;
            }
            const uint32_t tca = take_close_at_ ? now_ - take_close_at_ : 0xffffffffu;
            const bool close_white = tca < kTakeEndMs && (tca < kTakeEndMs / 3 || tca >= 2 * kTakeEndMs / 3);
            if(loops_win)
                SetPthLedFloat(kPthLoop, lwr, lwg, lwb);
            else if(close_white && !engine_->IsSongRecording())
                SetPthLedFloat(kPthLoop, 1.f, 1.f, 1.f);
            else if(yellow_preview_ != 0
               && (yellow_pending_
                   || (yellow_holding_ && !yellow_song_hold_ && now_ - yellow_press_time_ < kLayerShowMs)))
            {
                // controls-80: pressed, what the tap will do; held steady
                // while the tap waits for a busy loop (Steve Dec 17: "ok do
                // that", no blink: "got it, coming").
                if(yellow_preview_ == 1) SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f);
                else if(yellow_preview_ == 2) SetPthLedFloat(kPthLoop, kLoopR, kLoopG, kLoopB);
                else SetPthLedFloat(kPthLoop, 0.f, 0.f, 0.f);
            }
            else if(yellow_holding_ && !yellow_song_hold_ && !engine_->IsSongBusy()
               && now_ - yellow_press_time_ >= kLayerShowMs)
            {
                // controls-41: yellow held past a tap: red fills in toward
                // the song starting at 1 s (as CHOMPI's red before a take).
                const float f = (float)(now_ - yellow_press_time_ - kLayerShowMs)
                                / (float)(kSongHoldMs - kLayerShowMs);
                SetPthLedFloat(kPthLoop, f > 1.f ? 1.f : f, 0.f, 0.f);
            }
            else if(engine_->IsSongRecording())
            {
                // controls-100 (Steve Dec 22, "#1 sgtm"): the song is
                // recording: a slow red breathe, 3 s round, no white, so
                // a white flash on yellow only ever means a bar line
                // (a loop take is solid red).
                const float ph = (float)(now_ % kSongBreathMs) / (float)kSongBreathMs;
                SetPthLedFloat(kPthLoop, kSongBreathMin + (1.f - kSongBreathMin) * (.5f - .5f * cosf(6.2831853f * ph)), 0.f, 0.f);
            }
            else if(engine_->GetLoopState() == KidLoopState::RECORDING)
            {
                // Solid red while recording. The metronome pulse lives
                // on knob 1's LED now (see the knob 1 section below) —
                // knob 1 is the tempo knob while recording, so the beat
                // blinks next to the knob that sets it.
                // controls-84 (Steve Dec 18: "i should be able to stare at
                // the red light and play until it does something to indicte
                // i'm at the end of the measure"): it goes dark for a moment
                // at each bar line after the first, at the take's beat.
                const uint32_t beat_ms = engine_->GetRecordBeatMs();
                const uint32_t from = engine_->GetLoopRecordStartMs();
                const uint32_t el = now_ >= from ? now_ - from : 0u;
                const uint32_t bar_ms = 4u * beat_ms;
                const bool bar_line = bar_ms > 0 && el >= bar_ms && el % bar_ms < kBarOffMs;
                // controls-99: a quick white flash at each bar line (was dark).
                if(bar_line) SetPthLedFloat(kPthLoop, 1.f, 1.f, 1.f);
                else SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f);
            }
            else if(engine_->IsLoopArmed() || engine_->IsLayerArmed())
            {
                // Armed: red blink (300 ms, like TAPE), so a tap on yellow
                // visibly did something before the first key starts it.
                // controls-53: a layer too, until its first key.
                // controls-114: red and white by turns (red and off is a fault).
                const float w = ((now_ / 300) % 2) == 0 ? 0.f : 1.f;
                SetPthLedFloat(kPthLoop, 1.f, w, w);
            }
            else if(engine_->GetLoopState() == KidLoopState::OVERDUBBING)
            {
                // Layering: solid red, because what he plays is being
                // kept (controls-30: red always means recording).
                // controls-51: no fade across the cycle (it read as a
                // blink, Steve Dec 14). controls-53: armed, it blinks
                // (above); from the first key it is solid until the layer
                // closes itself a bar after the last key.
                // controls-84: dark for a moment at each of the loop's bar
                // lines, as on the first take.
                float bph = 0.f;
                bool bar_line = false;
                if(engine_->GetLoopBarPhase(&bph))
                {
                    const uint32_t beat_ms = engine_->GetLoopBeatMs();
                    bar_line = beat_ms > 0 && bph * 4.f * (float)beat_ms < (float)kBarOffMs;
                }
                // controls-99: white at each bar line, as on the first take.
                if(bar_line) SetPthLedFloat(kPthLoop, 1.f, 1.f, 1.f);
                else SetPthLedFloat(kPthLoop, 1.f, 0.f, 0.f);
            }
            else if(reopening)
            {
                if(reopen_blink_on)
                    SetPthLedFloat(kPthLoop, kLoopR, kLoopG, kLoopB);
            }
            else if(LoopKept())
            {
                // Loop exists: dim green.
                // controls-34: lit full while the knobs edit the loop (as
                // CHOMPI is while they edit its sound), dim otherwise.
                // controls-41 (Dec 8, Steve: "add it ... something that
                // gives immediate awareness"): a loop not kept on a key as
                // it is breathes, like an unkept take on CHOMPI; the beat
                // pulse rides on top. Kept: steady.
                // controls-82 (Steve Dec 18, light audit: "change 2"): one
                // steady green, whoever has the knobs.
                // controls-88: with loop saving parked there is nothing to save,
                // so no breathing: steady green.
                const float base = kFocusedLoop * (engine_->LoopUnkept() ? UnsavedBreath() : 1.f);
                // controls-52: no beat pulse here (it read as green
                // throbbing for no reason); knob 1 ticks the beat.
                const float dim = base;
                SetPthLedFloat(kPthLoop, dim * kLoopR, dim * kLoopG, dim * kLoopB);
            }

            // ---- knob LEDs (PTH 1..6, 9) ----
            float r = 0.f, g = 0.f, b = 0.f;

            // Knob 1: SpeedColor normally (blue slow / green 1x / red
            // fast / purple reverse). While RECORDING a loop, knob 1 is
            // the tempo knob, so SpeedColor does not apply — instead the
            // metronome pulses here: bright red for the first 15% of
            // each beat, dim red between. Beat 1 is the first note.
            // RECORDING only — during overdub the beat anchor (the
            // first note of the original record) is stale and the loop
            // itself is the timekeeper, so PTH 1 shows SpeedColor
            // then, as usual. Same timing, tempo source and anchor as
            // the metronome had on the loop LED — only the LED moved.
            // controls-52 (Steve Dec 14: "speed led should be metronome in
            // loop mode"; "it should start blinking as soon as you set up
            // loop trigger ... like when you count a beat before playing
            // with others"): from the yellow tap (count-in) through
            // recording, playing and layering, knob 1 ticks the beat in
            // white. Red is only the button recording. A turn of knob 1
            // shows its speed colour for a second.
            if(engine_->IsLoopArmed())
            {
                if(!metro_armed_)
                {
                    metro_armed_ = true;
                    metro_arm_ms_ = now_;
                }
            }
            else
                metro_armed_ = false;
            // The first take's count-in and recording beat (controls-78:
            // shown on the purple knob's lights, below).
            float metro_ph = -1.f;
            metro_first_ = false;
            {
                const KidLoopState ls = engine_->GetLoopState();
                if(ls == KidLoopState::ARMED || ls == KidLoopState::RECORDING)
                {
                    // controls-71: once he keeps a steady beat, it follows his.
                    const uint32_t beat_ms = engine_->GetRecordBeatMs();
                    const uint32_t from = ls == KidLoopState::ARMED ? metro_arm_ms_
                                                                    : engine_->GetLoopRecordStartMs();
                    if(beat_ms > 0)
                    {
                        const uint32_t bi = (now_ - from) / beat_ms;
                        metro_ph = (float)((now_ - from) % beat_ms) / (float)beat_ms;
                        metro_first_ = ls == KidLoopState::RECORDING
                                       && bi % 4u == 0; // controls-98: every bar line (the take sets its own length)
                    }
                }
            }
            // controls-78: the beat moved to the purple knob's lights;
            // knob 1's light is only the pitch.
            // controls-80 (Steve Dec 17: "it's inconsisten with our plan to
            // make blue always sample and green always loop"; "rate of
            // blinking maybe??"; "soft pulse. we can preserve this binary
            // on/off blink for those intermediate do something states";
            // "Add it to 80"): the colour says what knob 1 moves, blue
            // CHOMPI's sound, green a layer under held blue. Steady at its
            // home pitch (the in-tune note, or 1x); away from it a soft
            // pulse, half to full, faster the higher, slower the lower.
            // controls-86 (Steve Dec 18: "don't do that anywhere. the
            // brightness/dimness should map to something, not just go up/down
            // so it looks like something is changing"; "purple is ok"): no
            // pulse. Steady, as bright as how far it is from home (the
            // floor at home, full at the end it's turned to); white on
            // CHOMPI's sound, green on a layer, purple when it plays
            // backwards from how it was recorded.
            {
                float semis = 0.f;
                bool lit = true, layer = false, rev = false;
                if(LoopKnobs())
                {
                    layer = true; // controls-114: the loop's length, green
                    lit = engine_->CanStepLoopLength();
                    semis = -1.f;
                }
                else if(loop_held_)
                {
                    const int L = TrimLayer();
                    layer = true;
                    if(L < 0) lit = false;
                    else semis = fabsf((float)engine_->GetLayerShift(L));
                }
                else if(engine_->IsRecording() || engine_->IsHandsFreeArmed())
                    semis = 0.f; // CHOMPI recording: at rest
                else if(!engine_->TempWaiting() && !SynthPicked())
                    lit = false; // knob 1 has nothing to turn (controls-95: loop or not)
                else
                {
                    const float v = enc_values_[0];
                    const float home = TunedKeysKnob();
                    bool r0 = false, rh = false;
                    KidEngine::KnobToSpeed(v, &r0);
                    KidEngine::KnobToSpeed(home, &rh);
                    rev = r0 != rh; // backwards from how it was recorded
                    semis = Knob1Semis(v, home);
                }
                if(!lit)
                    SetPthLedFloat(1, 0.f, 0.f, 0.f); // controls-81: nothing to turn: dark
                else
                {
                    const float l = semis < 0.f ? kRingFloor + (1.f - kRingFloor) * engine_->GetLoopLengthLevel()
                                                : Knob1Level(semis); // controls-99
                    if(rev)
                        SetPthLedFloat(1, kRevR * l, kRevG * l, kRevB * l);
                    else if(layer)
                        SetPthLedFloat(1, kLoopR * l, kLoopG * l, kLoopB * l);
                    else
                        SetPthLedFloat(1, l, l, l);
                }
            }

            // Knobs 2/3: blue on CHOMPI's sound (amber past the detected
            // sound boundary), brightness = how much is trimmed; pressed,
            // blue with brightness = attack/decay; green on a layer.
            if(LoopKnobs() || loop_held_)
            {
                // controls-115: green, as bright as how far right: knob 2
                // as played, tidied, even; knob 3 fewer to more hits. Dark
                // when they can't shape it (a loop brought back, a layer
                // gone, an older layer picked).
                const bool on = loop_held_ ? BlueShapes() : engine_->ShapeKind() != 0;
                // controls-116: knob 2 the same at its middle (tidied) on every take
                const float g2 = on ? kRingFloor + (1.f - kRingFloor) * .5f * (engine_->GetKnob2() + 1.f) : 0.f;
                const float g3 = on ? kRingFloor + (1.f - kRingFloor) * engine_->GetDensityLevel() : 0.f;
                // controls-116 (Steve Dec 31, "colors should change too"),
                // controls-117 (Steve: "so now whitefor syncopated"): past
                // even the green turns white as the syncopation comes in,
                // then purple as the swing goes on top ("purple for swing";
                // the white to purple fade keeps full blue, so it never
                // passes orange or red). Brightness still says how far:
                // full from even on. (Where tidied is already even, the
                // middle is even: it comes up to full with the feel, so the
                // far right looks the same.)
                const float sy = on ? engine_->GetSync() : 0.f, sg = on ? engine_->GetSwing() : 0.f;
                const float gg = g2 + (1.f - g2) * .5f * (sy + sg);
                float c2[3];
                for(int i = 0; i < 3; i++)
                {
                    const float lo = i == 0 ? kLoopR : (i == 1 ? kLoopG : kLoopB);
                    const float sync_c = i == 0 ? kSyncR : (i == 1 ? kSyncG : kSyncB);
                    const float swing_c = i == 0 ? kSwingR : (i == 1 ? kSwingG : kSwingB);
                    const float base = lo + (sync_c - lo) * sy;
                    c2[i] = (base + (swing_c - base) * sg) * gg;
                }
                // (a tap's white blink starts dark when the light is near white)
                const float mx = fmaxf(c2[0], fmaxf(c2[1], c2[2]));
                knob2_whitish_ = mx > 0.f && fminf(c2[0], fminf(c2[1], c2[2])) > .5f * mx;
                SetPthLedFloat(2, c2[0], c2[1], c2[2]);
                SetPthLedFloat(3, kLoopR * g3, kLoopG * g3, kLoopB * g3);
            }
            else if(TrimOnLoop())
            {
                // controls-78 (Steve Dec 16: "the lights over them should be
                // blue when editing a sample and green when editing a
                // loop"): under blue they trim a layer, so green.
                // controls-81 (Steve Dec 17: "if not active, they should be
                // dark"): each lit only when it can move the layer.
#if KID_LAYER_TRIM
                const int L = TrimLayer();
                const float g2 = L >= 0 && engine_->CanMoveLayerStart(L) ? 1.f : 0.f;
                const float g3 = L >= 0 && engine_->CanStepLayerRepeat(L) ? 1.f : 0.f;
#else
                const float g2 = 0.f, g3 = 0.f; // controls-82: layer trim parked
#endif
                SetPthLedFloat(2, kLoopR * g2, kLoopG * g2, kLoopB * g2);
                SetPthLedFloat(3, kLoopR * g3, kLoopG * g3, kLoopB * g3);
            }
            else if(SynthPicked())
            {
                // controls-78: the tape synth has nothing on knobs 2/3.
                SetPthLedFloat(2, 0.f, 0.f, 0.f);
                SetPthLedFloat(3, 0.f, 0.f, 0.f);
            }
            else if(trim_is_envelope_)
            {
                int slot = -1;
                const EnvTarget target = GetEnvTarget(&slot);
                if(target == EnvTarget::NONE)
                {
                    // controls-81: nothing to act on: dark.
                    SetPthLedFloat(2, 0.f, 0.f, 0.f);
                    SetPthLedFloat(3, 0.f, 0.f, 0.f);
                }
                else
                {
                    // controls-82 (Steve Dec 18: "the trim knobs should be
                    // lit too if they're active"): live knobs never sit
                    // near dark; brighter as the fade grows.
                    const float a = kLiveFloor + (1.f - kLiveFloor) * enc_values_[1];
                    const float d = kLiveFloor + (1.f - kLiveFloor) * enc_values_[2];
                    // controls-80 (Steve Dec 17: "Do that"): the fades act
                    // on CHOMPI's sound, so blue like its trims, not cyan.
                    // controls-84 (the colour rule): white.
                    SetPthLedFloat(2, a, a, a); // attack
                    SetPthLedFloat(3, d, d, d); // decay
                }
            }
            else
            // Trim page: red past the detected sound boundary (temp/slot
            // only — never the loop window); yellow/orange otherwise;
            // dim grey when there is no trim target.
            {
                int slot = -1;
                const TrimTarget target = GetTrimTarget(&slot);
                // controls-84 (Steve Dec 18, "Go with these": white = there or live, brighter as a knob goes further; blue = the one sample in focus, CHOMPI and its key only; green = the loop; amber only a short blink for "can't" or "too far"; red = recording): white, as
                // bright as how far each point is from where the sound's
                // own edge put it (so an untouched sound sits at the floor);
                // going into the sound blinks amber once, on the turn.
                float ss = 0.f, se = 1.f;
                const bool has_sound = TrimSoundEdges(target, slot, &ss, &se);
                if(target == TrimTarget::NONE)
                {
                    // controls-81: nothing to act on: dark.
                    SetPthLedFloat(2, 0.f, 0.f, 0.f);
                    SetPthLedFloat(3, 0.f, 0.f, 0.f);
                }
                else
                {
                    const float h2 = has_sound ? ss : 0.f, h3 = has_sound ? se : 1.f;
                    // controls-86 (Steve Dec 18: "instead of fading in/out
                    // with trim level, they seem fade out, then back in
                    // again, while still turning same way"): brightness is
                    // how much of the sound is cut, so it only grows as the
                    // trim grows; in the silence before the sound (nothing
                    // cut yet) it stays at the floor.
                    // controls-97 (Steve Dec 21: "dimmer yellow with more
                    // trim"): yellow, the trim brackets' colour on the keys,
                    // full with the sound untouched and dimmer the more is
                    // cut on that side: how much sound is left there.
                    // controls-98 (Steve Dec 21: "they should be whiter when
                    // more of the note plays, yellower as it closes down",
                    // and the two "aren't balanced"): colour, not
                    // brightness. Each knob is white with none of the sound
                    // cut on its side and full yellow once it has cut half
                    // of it (where the two would meet). Both measure on the
                    // sound's own length, start to end of what's heard (97
                    // measured on the whole file, a third of it = fully
                    // dim, so a sound with silence after it left knob 3
                    // still until it reached the sound): the same cut gives
                    // the same colour either side; trimming silence keeps it
                    // white.
                    const float half = .5f * std::max(1e-3f, h3 - h2);
                    const float t2 = std::min(1.f, std::max(0.f, enc_values_[1] - h2) / half);
                    const float t3 = std::min(1.f, std::max(0.f, h3 - enc_values_[2]) / half);
                    // controls-106 (Steve Dec 23: "the white blinks on the
                    // trim knobs are interesting, but can also be
                    // confusing. we should drop those."): no white flash as
                    // the sound starts or ends (controls-97's "white
                    // waveform"); each knob keeps its steady trim colour.
                    SetPthLedFloat(2, kTrimBase, kTrimBase * (1.f - (1.f - kTrimYG) * t2), kTrimBase * (1.f - t2));
                    SetPthLedFloat(3, kTrimBase, kTrimBase * (1.f - (1.f - kTrimYG) * t3), kTrimBase * (1.f - t3));
                }
            }

            // Knob 4 (FX): the dial's effect colour, how far into it =
            // brightness (controls-51).
            // controls-82 (Steve Dec 18: "lit = live"): at dry it shows
            // what a turn would act on, steady: blue for CHOMPI's sound (or
            // the theremin), green for a loop layer. Dark only when a turn
            // does nothing (nothing on CHOMPI, no theremin, no loop picked).
            // controls-84: dark at dry too; lit only with an effect on.
            {
                float a[kFxPages];
                int seg = -1;
                float frac = 0.f;
                FxDialAmounts(enc_values_[3], a, &seg, &frac);
                const bool on_loop = engine_->FxBuf() >= 0;
                // controls-101: under held blue, dark until a layer is tapped.
                const bool live = !(loop_held_ && TrimLayer() < 0)
                                  && (on_loop || engine_->TempWaiting() || SynthPicked());
                if(!live) { r = g = b = 0.f; }
                else if(seg < 0)
                {
                    // Steve Dec 18: "it shouldn't have blue in the trough in
                    // thd middle with no fx - that should be dark."
                    r = g = b = 0.f;
                }
                else
                {
                    // Steve Dec 18: "knob 4 should vary color for fx again";
                    // "fx knob should always gradually fade in colors, and
                    // colors should map to an effect." Each effect's colour
                    // at its own depth, added: fades in from dark at dry,
                    // and where two effects overlap their colours cross-fade
                    // (no jump at the hand-over).
                    const bool right = enc_values_[3] > .5f;
                    float x = (fabsf(enc_values_[3] - .5f) - kFxDryHalf) / (.5f - kFxDryHalf);
                    x = x < 0.f ? 0.f : (x > 1.f ? 1.f : x);
                    const int ii = right ? 0 : 2;
                    float ri, gi, bi, ro, go, bo;
                    FxColor(FxDial(ii).page, 1.f, &ri, &gi, &bi);
                    FxColor(FxDial(ii + 1).page, 1.f, &ro, &go, &bo);
                    const float ci = right ? FxInnerCurve(x) : FxLInnerCurve(x), co = right ? FxOuterCurve(x) : FxLOuterCurve(x);
                    r = std::min(1.f, ci * ri + co * ro);
                    g = std::min(1.f, ci * gi + co * go);
                    b = std::min(1.f, ci * bi + co * bo);
                    (void)frac;
                }
            }
            SetPthLedFloat(4, r, g, b);

            // Knob 5 (loop speed): the two LEDs are a playhead (controls-42,
            // Steve Dec 8: "Put it in PR 10"). Both plain loop green, no
            // speed colour. While the loop plays, the light crossfades from
            // the left LED to the right one as the loop runs from its start
            // to its end, then snaps back: it follows the loop's own
            // position, so it glides faster at a faster speed, and in
            // reverse it runs right to left. Stopped or silent: both dark
            // (controls-63).
            // controls-78 (Steve Dec 16: "can we improve cross fade /
            // metronome over loop?", "light moving from one side to the other
            // is nice for direction"): the metronome. Each beat the light
            // sweeps across, left to right forward, right to left backwards,
            // then fades; on the loop's first beat both flash together.
            // From the yellow tap through recording and playing; dark when
            // stopped. With a layer picked under blue, that layer's beat.
            {
                float ph = -1.f;
                bool first = false, rev = false;
                if(metro_ph >= 0.f)
                {
                    ph = metro_ph;
                    first = metro_first_;
                }
                else if(LoopHeard()
                        && !engine_->GetPurpleBeat(LayerPicked() ? sel_layer_ : -1, &ph, &first, &rev))
                    ph = -1.f;
                float lt = 0.f, rt = 0.f;
                if(ph >= 0.f && first)
                    lt = rt = ph < .15f ? 1.f : 0.f;
                else if(ph >= 0.f)
                {
                    const float kSweep = .2f, kFade = .25f;
                    float at = 0.f, lv = 0.f; // where (0 left, 1 right), how bright
                    if(ph < kSweep)
                    {
                        const float t = ph / kSweep;
                        at = t * t * (3.f - 2.f * t);
                        lv = 1.f;
                    }
                    else if(ph < kSweep + kFade)
                    {
                        at = 1.f;
                        lv = 1.f - (ph - kSweep) / kFade;
                    }
                    if(rev) at = 1.f - at;
                    lt = (1.f - at) * lv;
                    rt = at * lv;
                }
                SetPthLedFloat(5, lt, lt, lt);
                SetPthLedFloat(6, rt, rt, rt);
            }

            // Knob 6 (volume): white = master, green = loop volume,
            // blue = sample volume (selected slot). The target is
            // momentary — it follows whether the knob is held right
            // now, so the LED shows what the knob is controlling at
            // this moment, and release goes back to white (master).
            // In loop mode the LED pulses once per loop cycle. Colours
            // match the device's semantic colours: green = loop
            // (CHOMPI LED), blue = sample (CHOMPI LED = temp waiting).
            // A stored slot's volume can be up to 3x (auto-balance),
            // so the brightness is clamped — the LED reads full for
            // anything at or above 1x, it can't show above that.
            int vol_slot = -1;
            const VolTarget vol_target = GetVolTarget(&vol_slot);
            const float vol = daisysp::fclamp(enc_values_[5], 0.f, 1.f);
            if(loop_held_ && vol_target == VolTarget::MASTER && !engine_->IsLoopEmpty())
            {
                // controls-74 (Steve Dec 15: "when you hold it down it
                // should change colors so you know what it's changing the
                // volume of - green for loop, blue for sample"): under held
                // blue the knob sets the loop's volume (or the picked
                // layer's), so its light is green at that volume.
                // controls-99: a picked layer's light spans its whole range,
                // full at +12 dB.
                const float lv = LayerPicked() ? LayerVolPos(engine_->GetLayerMix(sel_layer_)) / kLayerPosMax : VolPos(loop_vol_);
                const float br = kRingFloor + (1.f - kRingFloor) * lv;
                SetPthLedFloat(kPthVol, kLoopR * br, kLoopG * br, kLoopB * br);
            }
            else if(vol_target == VolTarget::SAMPLE || vol_target == VolTarget::TEMP
               || vol_target == VolTarget::PLAY)
            {
                const float br = kRingFloor + (1.f - kRingFloor) * vol;
                SetPthLedFloat(kPthVol, br, br, br); // controls-84: white
            }
            else
            {
                // controls-82 (Steve Dec 18: "volume should be white and vary
                // brightness based on how strong volume is"; this undoes
                // the light audit's "make it dark"): master volume is white
                // at all times, as bright as it is loud, still clearly lit
                // at the quietest step; dark only at zero.
                const float mv = daisysp::fclamp(master_vol_, 0.f, 1.f);
                const float br = mv <= 0.f ? 0.f : kVolFloor + (1.f - kVolFloor) * mv;
                SetPthLedFloat(kPthVol, br, br, br); // white = master
            }

            // controls-76: no knob resets on a hold now, so no reset fill.

            // controls-82 (Steve Dec 18, light audit: "Drop 7"): a turn of
            // a knob with nothing to turn shows nothing (controls-40 pulsed
            // CHOMPI or yellow white).

            // Knob reset ready (controls-16, Dec 4, Steve: "there's no
            // visual feedback for holding down speed knob for 1s"): once a
            // knob has been held 1 s without a turn, its light blinks
            // white fast until it's let go, and letting go resets it (the
            // light then shows the reset value; knob 1's note guide lands
            // on the tuned note). A turn while held cancels it, as before.
            for(int k = 0; k < 6; k++)
            {
                if(now_ >= reset_flash_until_[k])
                    continue;
                // A flash set from a press handler can start a moment after
                // this frame's now_: count it from 0 then, not from a
                // wrapped-round number (whose blink phase was a coin toss).
                const uint32_t left = reset_flash_until_[k] - now_;
                const uint32_t el = left >= reset_flash_len_[k] ? 0u : reset_flash_len_[k] - left;
                // Steve Dec 18 ("fix knob reset flash"): bright first, then
                // dark, by turns (no dark dip to start).
                float w = (el / kResetBlinkMs + (reset_dark_first_[k] ? 1u : 0u)) % 2 == 0 ? 1.f : 0.f;
                if(k == 4)
                {
                    SetPthLedFloat(5, w, w, w);
                    SetPthLedFloat(6, w, w, w);
                }
                else
                    SetPthLedFloat(k == 5 ? kPthVol : k + 1, w, w, w);
            }
        }

        void DrawBattWarning()
        {
            // ---- empty battery: the frown ----
            // Drawn over every frame, boot included (DrawLeds calls it
            // after ComposeLeds). Below 3 V unplugged,
            // LowBatteryLockoutCheck() starts the warning, and after 15 s
            // the device switches off (shipping mode). Until then the keys
            // show the empty face: a white frown with red eyes that blink
            // (Dec 4, Steve: "frown with red eyes when empty"). It used to
            // flash every panel light amber.
            if(hw_ != nullptr && hw_->IsBattWarningActive())
            {
                for(int i = 0; i < 25; i++)
                    SetSmtLedFloat(i, 0.f, 0.f, 0.f);
                for(int i = 0; i < 10; i++)
                    SetPthLedFloat(i, 0.f, 0.f, 0.f);
                const uint32_t mouth = FaceMouth(0);
                for(int sw = 7; sw <= 31; sw++)
                {
                    const int k = (int)key_map[sw] - 48;
                    if(k >= 0 && k < 25 && (mouth & (1u << k)))
                        SetSmtLedFloat(led_map[sw], 1.f, 1.f, 1.f);
                }
                if(((now_ / 400) % 2) == 0)
                {
                    SetPthLedFloat(kBootEyePthL, 1.f, 0.f, 0.f);
                    SetPthLedFloat(kBootEyePthR, 1.f, 0.f, 0.f);
                }
            }
        }

        // ---- hold timings (all ms) ----
        static const uint32_t kChompiHoldMs = 1000;   // hold CHOMPI -> record
        static const uint32_t kChompiRedMs = 400;     // a CHOMPI hold fades to red over the last 0.4 s before it records (controls-32)
        static const uint32_t kDoubleTapMs = 400;     // CHOMPI taps in a row: one brings, two send, three arm hands-free (controls-33)
        static const uint32_t kClearHoldMs = 2000;    // 2 s holds: CHOMPI then a key with a sound (clear, or keep over it)
        bool     metro_armed_ = false;     // controls-52: count-in from the yellow tap
        uint32_t metro_arm_ms_ = 0;
        uint32_t knob1_green_until_ = 0;   // controls-64: landed on a note
        bool     settle_pending_ = false;
        uint32_t settle_at_ = 0;
        float    settle_from_p_ = 0.f;
        static const uint32_t kSettleDelayMs = 400;
        uint32_t knob1_show_until_ = 0;    // speed colour for a second after a turn
        static constexpr float kBeatPulse = .25f;     // yellow's beat pulse: this much of each beat
        static const uint32_t kTapMaxMs = 1000;       // yellow / blue: a tap is shorter; a hold alone does nothing
        static const uint32_t kLayerShowMs = 500;     // yellow and blue: shorter is a tap; from here blue's layer keys light, yellow's red fill starts, and the release does nothing
        static const uint32_t kSelectWindowMs = 3000; // CHOMPI tap -> key window (Steve Dec 5: 3 s, was 5 s)
        static constexpr float kFilterFloor = .01f;   // filter page knob minimum
        static constexpr float kTapeHeadMinSec = 1.f; // tape head only on sounds longer than this
        static const uint32_t kKnobResetMs = 3000;    // hold a knob 3 s -> reset it (controls-39, Steve: "ok resets are 3s"; was 2 s)
        static const uint32_t kShortTakeMs = 400; // a CHOMPI press this long that caught a loud sound is a take (controls-40)
        static const uint32_t kKnobPressLeadMs = 300; // press-and-turn: the press must come this long before the first click (controls-40)
        // One colour for loops and one for sounds, everywhere (controls-19,
        // Dec 4, Steve: "we should use green for loops and blue for samples
        // consistently").
        static constexpr float kLoopR = 0.f, kLoopG = 1.f, kLoopB = 0.f;       // pure green (controls-51: no blue mixed in)
        static constexpr float kSyncR = 1.f, kSyncG = 1.f, kSyncB = 1.f;       // controls-117: knob 2 syncopated, white (Steve)
        static constexpr float kSwingR = .7f, kSwingG = 0.f, kSwingB = 1.f;    // controls-117: knob 2 swing on top, purple (Steve: "purple for swing")
        static constexpr float kSampleR = 0.f, kSampleG = .1f, kSampleB = 1.f; // blue (controls-21: was .4 green, read teal on the device)
        // ---- Brightness levels: every dim or partial light, in one place
        // (controls-41, Dec 7, Steve: "Yes, tidy it"), to tune on the
        // device. 1.0 is full; each is a fraction of its colour. ----
        // Keys
        static constexpr float kKeyFaint = .1f;      // controls-100: the other keys while one is blue in the pick window
        static constexpr float kKeyDim = .3f;        // a key with a sound at rest: dim blue (sound) or dim green (loop) (controls-35)
        static constexpr float kPressR = .3f, kPressG = .5f, kPressB = 1.f; // a key held down while the keys are picking (light blue)
        static constexpr float kLayerLvlFloor = .15f; // hold blue: a playing layer's key at silence (controls-45)
        static constexpr float kLayerLvlGain = 1.6f;  // hold blue: level to brightness (square root, then this)
        static constexpr float kLayerMutedDim = .6f;  // hold blue: a muted layer's steady amber
        static constexpr float kWaveFloor = .06f;    // the waveform on the white keys: quietest part inside the trim window
        // CHOMPI, yellow, blue
        static constexpr float kBreathMin = .1f;     // an unsaved take breathing (CHOMPI and its pad): dimmest point
        static constexpr float kBreathMax = 1.f;     // ...and brightest point (2 s a breath)
        static constexpr float kVolFloor = .25f;     // controls-82: the master volume's white at its quietest step
        static constexpr float kRevR = .7f, kRevG = 0.f, kRevB = 1.f; // controls-86: knob 1 backwards (Steve: "purple is ok")
        static constexpr float kLiveFloor = .4f;     // controls-82: a live knob at rest (trims untrimmed, knob 4 dry): clearly lit
        static constexpr float kChompiSaved = .4f;   // controls-82: CHOMPI's steady blue with a saved sound on it
        static constexpr float kUnfocusedDim = .25f; // CHOMPI's blue while the loop has the knobs (controls-34)
        static constexpr float kFocusedLoop = .7f;   // yellow's green while the loop has the knobs, before the beat pulse
        static constexpr float kUnfocusedLoop = .2f; // yellow's green while the loop plays but CHOMPI has the knobs
        static constexpr uint32_t kTakeEndMs = 240; // controls-99: a take's close, white, gap, white
        bool take_rec_was_ = false;     // controls-99: a take was recording at the last draw
        uint32_t take_close_at_ = 0;    // controls-99: when the last take closed (0: never)
        static constexpr uint32_t kSongBreathMs = 3000; // yellow recording the song: one slow red breath
        static constexpr float kSongBreathMin = .15f;    // its dimmest point (never dark: it's recording)
        static constexpr float kPlayDim = .2f;       // blue: a loop is there but stopped (green, this dim)
        static constexpr float kLoopVolMin = .05f;   // blue while setting loop volume (hold blue + knob 6): green at volume 0
        // Knob rings
        // controls-115 (Steve Dec 31: "we should use more of the range of
        // 2"): knob 2's sweep on a loop takes the volume knob's travel,
        // 40 clicks slow (ui.h's 3 a click), about 10 spun fast.
        static constexpr float kHelpPerTurn = 1.f / 120.f;
        static constexpr float kRingFloor = .15f;    // a knob ring with nothing to show, or at the bottom of its range (trim, synth, decay, effect amount, volume, beat off)
        static constexpr float kBeatRingMin = .05f;  // knob 1 showing auto beat strength: green at 1%
        // Boot
        static constexpr float kChargeBreathMin = .25f; // boot face eyes breathing while charging: dimmest point
        bool pad_paused_ = false; // controls-35: the loop was stopped from its pad
        static constexpr uint32_t kCrispBlinkMs = 250;
        void KeyRestColour(int slot, float* c) const
        {
            // controls-51 (Steve Dec 14: "once we pick a color like blue
            // for samples, we want to use it only for salience. spamming it
            // all over the keyboard dilutes the meaning."): a key that just
            // has something, sound or loop, is dim white. Blue and green
            // are for the one key that matters right now.
            (void)slot;
            c[0] = kKeyDim;
            c[1] = kKeyDim;
            c[2] = kKeyDim;
        }
        void SetKeyRest(int slot, float lv)
        {
            float c[3];
            KeyRestColour(slot, c);
            SetSmtLedFloat(led_map[slot_swid_[slot]], c[0] * lv, c[1] * lv, c[2] * lv);
        }
        static const uint32_t kResetBlinkMs = 80;     // reset: the knob's light blinks white...
        static const uint32_t kResetFillDelayMs = 500; // reset fill starts after 0.5 s (controls-39)
        static const uint32_t kResetFlashMs = 1000;   // ...for 1 s, every knob alike
        static const uint32_t kStepFlashMs = 80;      // controls-81: a step's white blink
        static const uint32_t kTapFlashMs = 300;      // controls-51: a tap reset's flash
        uint32_t reset_flash_until_[6] = {0, 0, 0, 0, 0, 0};
        bool reset_dark_first_[6] = {};  // controls-117: the blink starts dark (knob 2 near white)
        bool knob2_whitish_ = false;      // controls-117: knob 2's light is near white now
        uint32_t reset_flash_len_[6] = {1000, 1000, 1000, 1000, 1000, 1000};
        uint32_t beat_show_until_ = 0; // controls-40: knob 1 shows the beat strength
        uint32_t rest_pulse_until_ = 0; // controls-40: a resting knob was turned
        static const uint32_t kRestPulseMs = 300;
        void RestingTurn() {} // controls-82: no light for a dead turn
        static const uint32_t kBeatShowMs = 1500;
        // Sample trim step per turn unit (ui.h sends 3 units per detent,
        // so ~1.2% of the recording per click — a 7 s recording moves
        // ~85 ms a click). Was .01 (3% a click, ~210 ms): too coarse to
        // place a start point. TAPE uses .003 (.9% a click).
        static constexpr float kTrimStep = .004f;
        static const uint32_t kPitchGuideHoldMs = 1000; // guide hold after knob 1
        static const uint32_t kPitchGuideFadeMs = 400;  // guide fade-out
        static const uint32_t kDisplayFadeMs = 400;     // timing-display fade-out
        // Rainbow dropped (Steve Dec 3: "we can also drop the rainbow. just
        // go to smile when it is ready"): both rainbow phases are 0 ms, so
        // once the slots are loaded the boot
        // goes straight to the smile. The rainbow code is left in place.
        static const uint32_t kBootAnimMs = 0;          // was 2000: chaotic flashing
        static const uint32_t kBootFlashMinMs = 100;    // per-key toggle interval, min
        static const uint32_t kBootFlashMaxMs = 400;    // per-key toggle interval, max
        static const uint32_t kBootFadeOutMs = 0;       // was 800: rainbow fade-out
        static const uint32_t kBootSmileMs = 10000;     // smile hold: 10 s (Steve Dec 1)
        // Smile eyes: panel LEDs PTH 2 (knob 2) and PTH 4 (knob 4),
        // flanking knob 3 at the centre of the knob row (Steve Dec 1).
        static const int kBootEyePthL = 2;
        static const int kBootEyePthR = 4;
        static const uint32_t kChargeBreathMs = 2000; // charging: eyes breathe

    public:
        // Battery face. Levels: 2+ plenty (charger chip says FULL, or
        // above 3.3 V), 1 low (below 3.3 V: charge soon), 0 empty (below
        // 3 V: the low-battery warning, the device switches off in 15 s).
        // The chip can't tell more steps apart than these. Mouth = bit
        // (note - C3) per lit key; white keys sit on the lower row and
        // black keys on the upper, so ends lifted to the black keys make
        // a smile and a lifted middle makes a frown.
        //   plenty: smile (D#3, E3..A4, A#4), green eyes
        //   low:    straight mouth (E3..A4), amber eyes
        //   empty:  frown (E3, F#3..G#4 black keys, A4), red eyes
        static uint32_t FaceMouth(int level)
        {
            static const uint8_t smile[] = {51, 52, 53, 55, 57, 59, 60, 62, 64, 65, 67, 69, 70};
            static const uint8_t flat[] = {52, 53, 55, 57, 59, 60, 62, 64, 65, 67, 69};
            static const uint8_t frown[] = {52, 54, 56, 58, 61, 63, 66, 68, 69};
            const uint8_t* n = flat;
            int c = (int)sizeof(flat);
            if(level >= 2) { n = smile; c = (int)sizeof(smile); }
            else if(level <= 0) { n = frown; c = (int)sizeof(frown); }
            uint32_t m = 0;
            for(int i = 0; i < c; i++)
                m |= 1u << (n[i] - 48);
            return m;
        }
        static void FaceEyes(int level, float* r, float* g, float* b)
        {
            *b = 0.f;
            if(level >= 2)      { *r = 0.f; *g = 1.f; }   // green
            else if(level == 1) { *r = 1.f; *g = .45f; }  // amber
            else                { *r = 1.f; *g = 0.f; }   // red
        }
    private:
        int BootBattLevel()
        {
            if(hw_ == nullptr)
                return 1; // no hardware: MEDIUM
            const auto lvl = hw_->GetBatteryLevel();
            if(hw_->IsBattWarningActive())
                return 0;
            return (lvl == Hardware::BatteryLevel::FULL
                    || lvl == Hardware::BatteryLevel::HIGH) ? 2
                 : (lvl == Hardware::BatteryLevel::LOW) ? 0 : 1;
        }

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
        static const int kPthKnob1 = 1;
        static const int kPthPlay = 7;
        static const int kPthLoop = 8;
        static const int kPthVol = 9;

        KidEngine* engine_ = nullptr;
        Hardware* hw_ = nullptr;

        float enc_values_[6] = {.5f, 0.f, 0.f, 0.f, .5f, .7f};
        bool metro_first_ = false; // controls-78: the take's first beat
        float tempo_pos_ = .5f; // 0..1 -> 60..140 BPM (knob 1, recording)
        int fx_page_ = 0;
        float fx_amount_pos_[kFxPages] = {0.f, 0.f, 0.f, 0.f, .5f}; // per-page amounts
        float master_vol_ = kMasterVolDef;
        float loop_vol_ = .8f;
        float sample_vol_ = 1.f;

        int slot_swid_[25] = {0}; // slot -> SwId (inverted from key_map)
        int white_swid_[15] = {0}; // white-key number (1..15) -> SwId

        bool last_toggle_state_ = true; // true = chromatic (v1 default)
        TrimTarget last_trim_target_ = TrimTarget::NONE;
        int last_trim_slot_ = -1;
        // Knobs 2/3 page: false = trim (start/end), true = envelope
        // (attack/decay). Both knobs switch together on either push.
        bool trim_is_envelope_ = false;
        EnvTarget last_env_target_ = EnvTarget::NONE;
        int last_env_slot_ = -1;
        // Per-slot trim persistence: the meta file is written 1 s after
        // the knob stops moving, so a fast spin writes once. (Trim turns
        // used not to persist at all — only env/vol did. The knob reset
        // needs the trim to stick, so trim gets the same treatment.)
        bool trim_dirty_ = false;
        KidSoundSettings last_settings_;
        bool settings_dirty_ = false;
        uint32_t settings_change_time_ = 0;
        bool settings_booted_ = false;
        uint32_t trim_change_time_ = 0;
        // Per-slot envelope persistence: the meta file is written 1 s
        // after the knob stops moving, so a fast spin writes once.
        bool env_dirty_ = false;
        uint32_t env_change_time_ = 0;
        VolTarget last_vol_target_ = VolTarget::MASTER;
        int last_vol_slot_ = -1;
        // Per-slot volume persistence: the meta file is written 1 s after
        // the knob stops moving, so a fast spin writes once, not per detent.
        bool sample_vol_dirty_ = false;
        uint32_t sample_vol_change_time_ = 0;
        KidLoopState prev_loop_state_ = KidLoopState::EMPTY;
        bool prev_temp_recording_ = false; // for the new-sample reset
        bool yellow_holding_ = false;     // yellow is down (controls-41: a 1 s hold records the song)
        bool yellow_song_hold_ = false;   // ...and the hold has started the song
        bool yellow_knob_ = false;        // controls-44: knob 1 turned in this yellow hold (beat)
        bool bars_turned_ = false;        // controls-44: knob 1 turned in this blue hold
        int bars_acc_ = 0;                // controls-44: knob 1 clicks toward the next bar count
        int trim_acc_[2] = {0, 0};        // controls-78: knob 2/3 clicks toward a beat
        static const uint32_t kTrimShowMs = 1500;
        static const int kBarsClicks = 3;
        static const int kBeatClicks = 1; // controls-81 (Steve Dec 17: "Add the jump to 81"): a beat a click (80: 2)
        static const uint32_t kHitJumpMs = 250; // controls-81: after the last knob 2 step, hear the hit land
        uint32_t hit_jump_at_ = 0;        // controls-81: when to jump the loop to the moved hit (0: none)
        int hit_jump_layer_ = -1;
        static constexpr float kDropShare = .2f; // under 20% of its sound plays
        // controls-44: no loop, or one paused (not armed, recording or playing).
        bool LoopStopped() const { return engine_->IsLoopEmpty() || engine_->IsLoopPaused(); }
        static const uint32_t kSongHoldMs = 3000; // controls-78 (Steve Dec 16: "should be more deliberate gesture. maybe 3s?")
        uint32_t song_seen_ = 0;          // songs landed on CHOMPI, seen

        uint32_t now_ = 0;

        // CHOMPI: hold to record, taps to pick a key or arm hands-free.
        bool chompi_held_ = false;
        bool chompi_hold_recorded_ = false; // this hold already recorded
        bool last_trim_reversed_ = false;
        uint32_t chompi_press_time_ = 0;
        uint32_t select_armed_until_ = 0;
        uint32_t select_shown_at_ = 0; // the pick lights wait out the tap window
        int chompi_taps_ = 0;          // CHOMPI taps in a row
        int gesture_key_ = -1;         // key pressed after a CHOMPI tap, until let go
        uint32_t last_chompi_tap_time_ = 0;

        // Tap-CHOMPI + hold-a-key to store.
        bool store_pending_ = false;
        uint32_t seen_focus_ = 0;    // controls-87
        int store_key_ = -1;  // SwId of the destination key
        int store_slot_ = -1; // slot (0..24) of the destination key
        uint32_t store_key_time_ = 0;
        static const uint32_t kSavedBlinkMs = 250;     // controls-51: a kept key blinks (as CHOMPI does in the pick window)
        static const uint32_t kSavedBlinkMinMs = 2000; // controls-52 (Steve: too short): four blinks; controls-78: longer while the save runs
        int store_blink_key_ = -1; // SwId blinking blue while storing
        int clear_blink_key_ = -1; // controls-61: SwId blinking white once, cleared
        uint32_t clear_blink_start_ = 0;
        static const uint32_t kClearBlinkMs = 300; // as a knob tap's flash
        int reopen_key_ = -1;      // SwId blinking green while a loop key reopens (controls-26)
        uint32_t reopen_blink_start_ = 0, reopen_blink_until_ = 0;
        uint32_t bring_flash_until_ = 0;  // controls-79: CHOMPI blinks blue on a sound brought back
        static constexpr uint32_t kBringFlashMs = 1000;
        int bring_key_ = -1;              // controls-82: the key a sound came back from blinks blue with CHOMPI
        // controls-82 (Steve Dec 18: "restored loop should blink green for a
        // moment"): a reopened loop's key blinks for a second, like a sound's.
        static constexpr uint32_t kReopenBlinkMinMs = kBringFlashMs;
        uint32_t seen_reopen_count_ = 0;
        // controls-33 (Dec 5, Steve: "yea with 1,2,4,5"): the verb is on
        // CHOMPI (one tap = bring here, two = send out), the noun is the key.
        enum class PickMode
        {
            BRING,
            SEND,
            LOOPS // controls-89: the yellow + blue chord's window
        };
        PickMode pick_mode_ = PickMode::BRING;
        bool store_keep_ = false;      // this send hold writes over (else it clears)
        bool store_bring_ = false;     // after one CHOMPI tap: a quick tap brings (controls-41)
        static const uint32_t kBringTapMs = 500; // a lit key let go sooner is a tap (bring)
        float send_old_[3] = {0.f, 0.f, 0.f}, send_new_[3] = {0.f, 0.f, 0.f};
        bool loop_swallow_ = false;    // yellow pressed while sending: nothing
        // controls-89: the yellow + blue chord (both pressed within
        // kChordGapMs, let go within kChordMaxMs) opens the loops' window.
        bool yellow_down_ = false;     // yellow is physically down
        bool chord_ = false;           // yellow and blue pressed together
        uint32_t chord_t0_ = 0;
        static const uint32_t kChordGapMs = 250;
        static const uint32_t kChordMaxMs = 1000;
        bool store_lwin_ = false;      // the held key is a loop slot's
        bool lc_pending_ = false;      // the loop is going onto CHOMPI
        uint32_t lc_seen_ = 0;
        uint32_t store_blink_start_ = 0; // blink phase starts on (blue)

        // Play / loop holds.
        bool play_held_ = false;
        uint32_t play_press_time_ = 0;
        bool loop_held_ = false;
        int layer_key_ = -1; // a layer key pressed under blue (its release is swallowed)
        int layer_key_idx_ = 0;
        uint32_t layer_key_time_ = 0;
        bool chompi_over_loop_ = false; // controls-57: CHOMPI pressed while the loop played
        // controls-45: a layer's bend being turned (press-and-turn on the
        // big knob), its layer, and where it is on the speed curve.
        bool bending_ = false;
        int bend_layer_ = -1;
        float bend_start_ = 1.f; // controls-51: the exact speed a bend started from
        float bend_pos_ = .5f;
        int sel_layer_ = -1; // controls-35: the layer knob 6 sets (long press)
        uint32_t loop_press_time_ = 0; // blue's press (controls-41: the loop's mixer hold)
        uint32_t yellow_press_time_ = 0;
        // Hold blue + turn knob 6: the loop volume (controls-32).
        // loop_turned_ is set by the turn; it suppresses blue's tap for
        // that hold (turning = adjusting, not holding), like a knob's
        // `turned` flag suppresses its reset.
        bool loop_turned_ = false;
        bool fx_loop_was_picked_ = false; // controls-32: the bake on unpick
        uint32_t seen_fx_key_ = 0;        // controls-36: knob 4's layer
        uint32_t seen_bake_count_ = 0;
        int peel_acc_ = 0;            // detents toward the next layer step (controls-21)
        bool loop_peeled_ = false; // hold blue + turn the big knob: layers
        // controls-34: yellow taps (two send the loop out, like CHOMPI's).
        int yellow_taps_ = 0;
        uint32_t last_yellow_tap_ = 0;
        bool yellow_deferred_ = false;       // a stopped loop's first tap waits
        bool yellow_layer_started_ = false;  // the first tap started a layer
        bool send_loop_ = false;             // the send window is yellow's
        uint32_t loop_send_t0_ = 0;          // when it opened (its blink)
        bool store_loop_ = false;            // the hold is sending the loop
        bool store_blink_loop_ = false;      // the key being written gets the loop
        bool loop_picked_ = false;      // the knobs edit the loop
        bool chompi_swallow_ = false;   // this CHOMPI press only disarmed

        // Per-knob push-and-hold (for the ~1 s reset). One entry
        // per knob (encoder ID 0..5).
        // `turned` means the knob was turned while held: turning is
        // adjusting, not resetting, so it suppresses the reset (and, for
        // knob 4, the page cycle and the bypass — the hold-and-rotate
        // gesture).
        struct KnobHold
        {
            bool held = false;
            uint32_t time = 0;
            bool turned = false;
            bool fired = false; // reset already done while still held
            bool plain = false; // pressed mid-turn: not press-and-turn
        };
        // Held for press-and-turn: down, and not a stray push that landed
        // while the knob was already turning (controls-40).
        // controls-76 (Steve Dec 16: "Queue dB steps"): the volume knob's
        // position, 0..1, over 40 dB in even steps: a click (3 of ui.h's
        // increments) is 1 dB; the bottom is silence.
        static constexpr float kVolStep = 1.f / 120.f; // one increment, 1/3 dB
        static constexpr int kLoopVolCoarse = 3; // controls-96: under held blue, 3 dB a click (ui.h: 3 increments a click)
        static constexpr float kMasterVolDef = 1.f - 18.f * kVolStep; // 6 clicks (6 dB) under the top
        static float VolGain(float pos)
        {
            return pos < kVolStep * .5f ? 0.f : powf(10.f, 2.f * (std::min(pos, 1.f) - 1.f));
        }
        static float VolPos(float g)
        {
            if(g <= 0.f) return 0.f;
            return daisysp::fclamp(roundf((1.f + .5f * log10f(g)) / kVolStep) * kVolStep, kVolStep, 1.f);
        }
        static float VolStep(float pos, int turns)
        {
            return daisysp::fclamp(roundf(pos / kVolStep + (float)turns) * kVolStep, 0.f, 1.f);
        }
        // controls-99: a picked layer's volume goes past full, to +12 dB
        // (1.3 on this scale: 40 dB per 1.0).
        static constexpr float kLayerPosMax = 1.3f;
        static float LayerVolGain(float pos)
        {
            return pos < kVolStep * .5f ? 0.f : powf(10.f, 2.f * (std::min(pos, kLayerPosMax) - 1.f));
        }
        static float LayerVolPos(float g)
        {
            if(g <= 0.f) return 0.f;
            return daisysp::fclamp(roundf((1.f + .5f * log10f(g)) / kVolStep) * kVolStep, kVolStep, kLayerPosMax);
        }
        static float LayerVolStep(float pos, int turns)
        {
            return daisysp::fclamp(roundf(pos / kVolStep + (float)turns) * kVolStep, 0.f, kLayerPosMax);
        }
        bool KnobShift(int k) const
        {
            return knob_hold_[k].held && !knob_hold_[k].plain;
        }
        // A knob push: start timing the hold.
        void KnobPress(int k, uint32_t now)
        {
            knob_hold_[k].held = true;
            knob_hold_[k].time = now;
            knob_hold_[k].turned = false;
            knob_hold_[k].fired = false;
            knob_hold_[k].plain = false;
        }
        // A knob push let go. The 1 s reset already fired while held
        // (TickHolds, controls-18). True for a tap: shorter, no turn.
        bool KnobRelease(int k, uint32_t now)
        {
            KnobHold& h = knob_hold_[k];
            h.held = false;
            if(h.turned || h.fired)
                return false;
            return true; // controls-52: a press of any length, with no turn
        }
        KnobHold knob_hold_[6];
        bool     autotune_pending_ = false; // new sound: tune knob 1 once its pitch is known
        // Knob 1 bend: the knob value the last turn left, and its
        // tuning-path position (if the knob changed some other way since,
        // the next turn starts from the knob).
        float    bend_knob_ = -1.f;
        float    tune_p_ = 0.f;

        bool key_down_[40] = {false};
        uint32_t key_watch_ms_ = 0;
        static const uint32_t kKeyWatchMs = 50; // key watch: 20 checks a second

        // Pitch guide: show until 1 s after the last knob-1 turn.
        uint32_t pitch_guide_until_ = 0;
        // The take's note flash (controls-43; see DrawLiveNote).
        uint32_t take_note_seen_ = 0;
        uint32_t take_flash_at_ = 0;
        int take_flash_key_ = -1;


        // Boot animation: one-shot chaotic rainbow flashing across
        // the white keys, resolving into a white smile.
        bool boot_anim_started_ = false;
        bool boot_anim_done_ = false;
        uint32_t boot_anim_start_ = 0;
        // Keys already down when the boot animation starts (bitmask
        // over sw 7..31). A key held from before boot — or a phantom
        // press from shift-register junk — must NOT kill the animation
        // on its first frame; only a NEW press after the animation
        // starts ends it early. (Steve Dec 3: never sees the rainbow
        // or smile — likely a key down at animation start.)
        uint32_t boot_keys_down_mask_ = 0;
        bool boot_chompi_swallow_ = false; // CHOMPI press that ended the smile
        bool boot_flash_on_[15] = {false}; // per-white-key flash state
        uint32_t boot_flash_next_[15] = {0}; // next toggle time (ms since boot start)
        uint32_t boot_rand_state_ = 0;       // xorshift state, seeded at boot

        // Tiny xorshift32 PRNG for the boot flash pattern — visual
        // only, not cryptography. State must be nonzero (seeded from
        // the boot millisecond timer, guarded at the call site).
        uint32_t BootRand()
        {
            uint32_t x = boot_rand_state_;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            boot_rand_state_ = x;
            return x;
        }

        // Timing display: waveform + playhead on the 15 white keys.
        // Green playhead for loops, blue for samples; the playhead is
        // interpolated across two adjacent keys (see DrawTimingDisplay).
        bool timing_on_ = false;
        bool timing_persistent_ = false; // true = stays up (paused / static)
        uint32_t timing_on_time_ = 0;
        bool timing_fading_ = false;
        uint32_t timing_fade_start_ = 0;
        KidEngine::DisplayTarget timing_target_ = KidEngine::DisplayTarget::LOOP;
        int timing_slot_ = -1;
        float timing_peaks_[15] = {0.f};
        float timing_brightness_ = 0.f;
        // Cycle-mode playthrough tracking (samples): the target voice
        // has been seen playing, and its playhead last tick (a jump
        // over half the sample in one tick is a wrap = one playthrough).
        bool timing_saw_playhead_ = false;
        float timing_last_playhead_ = 0.f;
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
#pragma GCC pop_options
