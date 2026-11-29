# CHOMPI — Kid Firmware Design Brief ("KID" firmware)

**For:** George, age 4 — musically inclined, inexperienced, impatient.
**Hardware:** CHOMPI sampler (Chase Bliss / CHOMPI Club), Daisy Seed (STM32H750).
**Source:** `CHOMPI-Club/CHOMPI` (MIT), cloned to `~/workspace/chompi`.
**Status:** Research + design only. No code written yet.
**Date:** 2026-11-27

---

## 1. Hardware map (verified from `code/src/hardware.h`, `NormalPage.h`, `ui.h`)

The physical device, as the firmware sees it:

| Control | Count / detail | Notes |
|---|---|---|
| Piano keys | 25 note keys + 3 function keys = 28 Cherry MX keys | Two rows: bottom row = "white" keys (C D E F G A B…), top row = "black" keys (C# D# F# G# A#…). Chromatic, MIDI notes 48–72 (C3–C5, two octaves). No velocity — a key is on or off. |
| Function keys | 3 (KEY_26, KEY_27, KEY_28) | KEY_26 = CHOMPI key (record / shift). KEY_27 = play. KEY_28 = loop. Bottom-right of the keybed. |
| Encoders (knobs) | 6 endless encoders, each with a push switch | ENC_1–4 read via a 4021 shift-register chain; ENC_5, ENC_6 direct GPIO. ENC_5 push is "weird" (not on the shift register — noted in `hardware.h`). Each knob has an RGB LED ring (PTH LEDs). |
| Toggle switch | 1 (SW_TOG) | Two-position slide switch. In stock TAPE it gates knobs and selects record-vs-menu for the CHOMPI key. |
| LEDs | 25 per-key SMT RGB LEDs + 10 PTH RGB LEDs | Per-key LEDs light the key pressed; PTH LEDs are the knob rings + play/loop indicators. Screenless — LEDs are the only feedback. |
| Mic | Built-in, + aux in (3.5 mm stereo) | Jack-detect auto-switches input source (mic vs line-in) in TAPE. |
| Audio out | Headphone + master (3.5 mm stereo each) | Two stereo pairs, two SAI peripherals. 48 kHz, 16-bit stereo. |
| MIDI | TRS Type A in/out + USB-C MIDI | Class-compliant USB MIDI. |
| Storage | microSD slot | Firmware binary + samples + JSON settings live here. |
| Battery | LiPo, ~3–4 h, MP2722 charger IC | Firmware handles low-battery warning + shipping-mode shutdown. |
| Processor | Daisy Seed, STM32H750, 64 MB SDRAM | Samples stream from SD; looper + record buffer live in SDRAM. Firmware runs from SRAM (bootloader-loaded). |

**Boot-time hidden controls** (keep in mind, do not expose to a kid): holding KEY_26+KEY_27+KEY_28 at boot = shipping mode (powers the unit off for storage); holding ENC_6_SW at boot = hardware test mode.

---

## 2. What stock TAPE does (why it's too complicated for a 4-year-old)

TAPE v2.0 is a 7-voice sampler + varispeed tape looper, and every control does 2–3 different things depending on hidden state:

**Knobs — 3 pages each, click the knob to change page** (`knob_num_pages = {2,2,2,3,1,2}`):

| Knob | Page 0 | Page 1 | Page 2 |
|---|---|---|---|
| 0 | playback speed (varispeed) | gain | — |
| 1 | sample start point | envelope attack | — |
| 2 | sample end point | envelope decay | — |
| 3 ("magic") | reverb/delay | lo-fi / saturate | filter cutoff |
| 4 (transport) | looper speed / scrub | — | — |
| 5 | volume | pan | — |

**Toggle switch** gates knobs 0–3 (they go dark when it's off) and changes what the CHOMPI key does.

**CHOMPI key (KEY_26):** toggle down = hold to record (release stops, unless record-latch is on — then press again stops); toggle up = opens the shift **menu**. The menu (a whole second page, `MenuPage.h`, ~1,100 lines) holds: mode banks (JAMMI/CUBBI), input select (mic / aux / resample), FX pre/post looper, **erase**, copy, save, pitch quantize, and more.

**Modes:** JAMMI (one sample played chromatically), CUBBI (24 different samples, one per key), CHOMPI (the record sketchpad), MIDI (internal engine off, external synth via MIDI). Plus the looper with arm / record / play / scrub / reverse / dub-gain states.

**Presets:** 14 slots × 5 banks × 2 modes, saved to `presets.json` on the card — the firmware rewrites this file continuously in the background. `options.json` holds 7 global settings. Boot scans every preset/bank/mode before the rainbow animation finishes.

**The complexity, in one line:** a 4-year-old has to hold a hidden mode, a hidden knob page, and a hidden toggle position in their head to predict what any control will do — and the only feedback is LED colors. There is an **erase** function one menu key away, and getting "lost" is fixed only by power-cycling.

---

## 3. What the kid firmware KEEPS

One mode. Every control does exactly one thing, always, from any state.

| Control | Does this, and nothing else |
|---|---|
| Piano keys (25) | Play the current sound, chromatically (like a piano). Press = sound now, release = sound stops. Always in tune (quantized pitch). |
| CHOMPI key (KEY_26) | **Quick press (tap) = slot select.** Tap CHOMPI, then tap a key to pick that slot for playback (25 slots, one per key — black and white). In select mode, lit keys show which slots already have a recording. A tap NEVER stores anything — George can always switch to a different sound without recording first. **Selecting a different slot discards the temp recording** (if one is waiting) — if he wants to keep it, he stores it first. **To store: tap CHOMPI, then HOLD a key for ~1 second (its LED blinks as a warning).** What gets stored depends on what's current: **a temp recording if one is waiting** (the CHOMPI key blinks amber to show it) — otherwise **the loop, if one is playing** (stored as a single mixed-down sample, like TAPE's copy-to-slot) — otherwise **nothing, which clears the slot** back to the sine wave. The hold is the deliberate part, and it's on the slot key itself, so there's no mode to flip back from. **Long press (hold) CHOMPI = record** into a temporary buffer. **Recording only starts after holding for ~1 second, with the CHOMPI key LED blinking red the whole time as a warning.** Release = stop. The new sound is immediately playable on the keys. (Steve Nov 27–28.) |
| Knob 1 — SPEED | Playback speed / pitch of the current sound. Right = fast and high (chipmunk), center = normal, left = slow and low (silly deep voice), all the way left = reverse — the sound plays backwards. (Steve Nov 28: add reverse.) **Metronome node (Steve Nov 28): push knob 1 to toggle the metronome; when the metronome is on, turning knob 1 sets the tempo instead of playback speed.** The tempo drives the beat-blink light and the loop-snapping grid (see §10). You'd use it when making a loop; when refining a sample you'd have it in speed mode. |
| Knob 2 — START | Sample start point: trims the beginning of the recording. Turn to cut the dead air before the sound starts. (Steve Nov 27: it's hard to hit record at exactly the right moment, so trim is the fix.) |
| Knob 3 — END | Sample end point: trims the end of the recording. Turn to cut trailing noise after the sound ends. |
| Knob 4 — FX | Like TAPE's "magic" knob: **push to cycle through a few effects**, LED ring color shows which one is active. Effects: echo (delay + reverb), lo-fi (bit crush), filter. Turn the knob to set the amount of the active effect. This is the ONE knob that keeps TAPE's page-cycling — the rest stay one-job-per-knob. (Steve Nov 27.) |
| Knob 5 — LOOP SPEED | **The big purple knob.** Loop playback speed (varispeed, like TAPE's transport knob when playing). Center = normal speed, left = slow down (down to reverse), right = fast. This is the musicality knob — slow the loop down, add another sample on top, speed it back up. (Steve Nov 27.) Scrub/cue (moving the playhead while stopped) is NOT kept — too fiddly. |
| Knob 6 — VOLUME | **The big black knob, far right.** Master volume. **Click (push) to switch modes:** one click toggles between master volume and loop volume, so George can balance the loop against the live keys. The LED ring color shows which one the knob is controlling (e.g. white = master, teal = loop). **In loop volume mode, the LED fades in time with the loop** — pulsing with the loop's playback so he can see the connection between the knob and the loop. Click again to switch back to master volume. (Steve Nov 28.) |
| Play key (KEY_27, blue) | **Play/pause the loop.** Tap to play, tap again to pause. If paused mid-loop, hold to jump back to the start. (Steve Nov 28: do what TAPE does.) |
| Loop key (KEY_28, yellow) | **Record/overdub the loop.** Tap once = start recording a loop, tap again = stop recording and play it back, tap again while playing = overdub a new layer on top. **Hold (~2 sec) = undo: peels off the last overdub**, leaving earlier layers intact. The key LED blinks while holding to show an undo is about to happen. (Steve Nov 28: undo should peel off the last layer.) **Mechanism (corrected Nov 28):** TAPE mixes each overdub destructively into a single loop buffer, so layers can't be un-mixed. Undo needs a **snapshot**: before each overdub starts, the firmware copies the loop buffer to a backup; undo restores the backup. Single level only (a second overdub replaces the snapshot). Memory cost is one extra loop-length buffer — fine for kid-length loops (~2 MB for a 10-sec stereo loop). |
| Both buttons together, held | **Clear the loop.** Hold both down for a beat and the loop is erased, fresh start. Deliberate by design — hard to hit by accident. (TAPE's clear gesture.) |
| LEDs | Slots with a recording show up white (the key LED is white). Empty slots are dark. Holding a key down turns its LED to flashing red once recording/storing starts, and it keeps flashing until done. Loop playing = soft green/teal. **The LED over the CHOMPI button shows what a hold-to-store would save: blinking amber = a temp recording is waiting, solid green/teal = a loop is playing, off = nothing waiting (a hold would clear the slot).** It also shows the record source: **solid blue = resample armed** (the next hold-CHOMPI records the device's own output instead of the mic), and **blinking blue while recording** = capturing the output. The states are sequential (armed → recording → waiting), so they don't overlap. Nothing else to decode. |
| Battery | Keep the existing low-battery warning + safe shutdown (already in `hardware.h`). A dead battery mid-play is the only acceptable "surprise." |

**Preloaded sounds:** none that matter. The device is about George's own recordings, not the factory samples — Steve: "never mind the factory sounds." Boot with a **sine wave** as the default playable sound when no recording exists yet (like TAPE does, per Steve) — a clean tone on the keys, so the device is never silent. As soon as George records something, that recording replaces the sine wave as the playable sound. The factory TAPE banks can stay on the card unread, or be removed entirely.

---

## 4. What it DROPS

- **Modes.** No JAMMI / CUBBI / MIDI switching. One mode, forever.
- **The shift menu entirely.** No `MenuPage`. The CHOMPI key never opens a menu.
- **Knob pages.** No click-to-change-page. Each knob has one job.
- **Presets.** No `presets.json`, no banks, no background file writing. Knob positions are live only; boot always starts from the same defaults. (Slots are a separate thing — see section 3: 25 RAM slots, one per key.)
- **MIDI in/out, CC, clock.** Removed outright (frees code space and removes a whole confusion surface).
- **Sequencer / pattern stuff** (WAVE's 32-step sequencer). Not in v1.
- **Sample editing:** no attack/decay envelopes, no filter, no lo-fi, no pan. (Start/end trim is KEPT — see section 3 — because it's hard to hit record at exactly the right moment.)
- **`options.json`.** Settings are baked in at compile time. No settings file to corrupt.
- **Erase / copy / save.** Gone as menu functions. The firmware writes to the SD card ONLY to save slot WAV files on an explicit store (and delete a slot's WAV when clearing it). It never deletes factory samples, never writes presets or settings, and never writes anything except its own `kid_*.wav` slot files.
- **FileCopier, preset scanning at boot.** Boot goes straight to the rainbow animation and then the default sound.
- **Toggle switch.** Flips the keyboard mode — chromatic vs per-key (see §10). NOT a store mode (Steve Nov 27: a latching switch can't be a store mode — nothing gets a 4-year-old to flip it back. The store gesture is a hold on the slot key itself.) The toggle works here because it's a persistent play mode and the switch's physical position IS the feedback — both positions are valid places to play, so you can't get lost in it.

---

## 5. The safety rule (the one that matters most)

> **Power-on always lands in the same working state, and there is no way to get stuck, erase anything, or enter a menu by accident.**

Concretely:
1. **Deterministic boot.** Every power-on: the 25 slot WAV files load from the SD card into RAM (empty slots play the sine wave), knobs at defaults, no loop playing, nothing recording, volume at a safe level. No state carries over from last time except the saved slot recordings. (Slots are short — ~7 seconds each in the 25-slot layout — because 25 slots plus a temp buffer plus the looper share the 64 MB SDRAM; TAPE uses nearly all of it for just two buffers.)
2. **No destructive action is reachable.** No erase, no copy, no save, no menu, no mode switch. The SD card is read-only from the firmware's point of view.
3. **No hidden state.** Every control's effect is visible and immediate. There is nothing to memorize: if you can see the knob, you know what it does.
4. **Record is safe.** Hold-to-record, release-to-stop. If power is cut mid-record, nothing is lost that matters — the next boot is a fresh mic-ready state.
5. **Volume capped.** Master gain is limited in firmware so headphones can't get painfully loud even with the volume knob all the way up. (Exact cap: open question for Steve.)
6. **Keep the existing battery protections** (low-battery amber warning + shutdown) — they're already in `hardware.h` and they protect the hardware.

**Layering (added Nov 27, Steve):** the looper records the master output, so George layers by playing the keys while the loop is recording. Multiple recordings stack as layers. Layers already in the loop stay even after he records over the current slot. **Slots (decided Nov 27, Steve; unified Nov 28, Steve):** 25 RAM slots, one per key (black and white). Tap CHOMPI then tap a key to select a slot; hold CHOMPI to record into the temp buffer. **Storing a loop (decided Nov 28, Steve):** like TAPE, a loop can be stored into a slot as a sample — hold a key while a loop is playing and the loop (mixed down to one sound) is stored into that slot, using the same hold-to-store gesture as samples. Priority on hold: temp recording first, then the loop, then clear.

---

## 6. Which base to build on — WAVE vs stripped TAPE

**Recommendation: build on WAVE's skeleton, with a fresh minimal sampler engine.**

| | WAVE (`firmware/chompi-wave`) | TAPE (`firmware/chompi-tape`) |
|---|---|---|
| Size/complexity | Smallest and simplest of the three. README: "the smallest and the simplest, and it has the most room left in the code space — which also makes it a good candidate to use if you'd like to build your own custom firmware." | At capacity: **only 376 bytes of SRAM free**. Any addition requires removing something first. `NormalPage.h` 1,081 lines, `MenuPage.h` 1,142 lines, plus `DSPEngine.h`, `Sampler.h`, `LooperEngine.h`, `FileCopier.h`. |
| Sound engine | 8-voice wavetable synth (`subtractiveEngine.h` + `WavetableManager.h`) — does **not** sample. | 7-voice streaming sampler + varispeed looper — the sound we want, but deeply entangled with modes, presets, MIDI, and the menu. |
| Shared skeleton | Same `hardware.h` (nearly identical), same `ui.h` page plumbing, same main-loop / audio-callback / SD-callback architecture, same SD streaming (`FileStreamingManager`). | Same skeleton, but the engine and UI are much bigger. |

**The plan:** start from WAVE's tree (clean main loop, UI plumbing, hardware init, SD streaming, boot/test/no-SD pages) and replace its wavetable engine with a **new minimal sampler**: stream one WAV from the SD card, 7-voice polyphony, varispeed playback, record-into-SDRAM via the mic, one-button looper. The sampler is the one substantial thing to write fresh — but small, because it drops everything in section 4. TAPE's `Sampler.h` / `RamBuffer.h` / `FileStreamingManager` are the reference for how the hardware does it, not code to transplant wholesale.

**Fallback:** strip TAPE down (delete MenuPage, MIDI, presets, CUBBI, FileCopier, sequencer bits). Faster to a first sound, but the result carries TAPE's SRAM ceiling and its entangled engine — every later change fights the 376-byte margin. Only worth it if the fresh sampler proves harder than expected.

**Build facts:** toolchain is GNU Arm Embedded **10.3-2021.10** (newer compilers break SD comms and overflow SRAM). Build with `make` in `code/src/`; output is `CHOMPI.bin`, loaded onto the unit by putting it on the microSD card — no debugger needed to flash. Shipped units run bootloader v6.2. **Toolchain is now installed on this VM (Nov 28, 2026): `~/workspace/toolchains/gcc-arm-none-eabi-10.3-2021.10/bin/` — put it first on PATH before `make`. Verified: WAVE builds clean (CHOMPI.bin 200,100 bytes) and TAPE builds clean (CHOMPI.bin 240,592 bytes, SDRAM 95.03%) with GCC 10.3.1 on this VM. The build no longer needs Steve's Mac.** Why the old version: libDaisy was developed against GCC 10.3; newer GCC changes codegen/optimisation in ways that intermittently break SD-card communication on the Daisy Seed, and the SD card is load-bearing (samples, recordings, presets, and the firmware itself loads from it). The pin is deliberate, not neglect — don't "fix" it by upgrading. TEMPO is the exception: it needs Arm GNU Toolchain 13.3.rel1 (not installed here). **Linux case-sensitivity fix (Nov 28):** TAPE's `Sampler.h` and `DSPEngine.h` included `"Limiter.h"` but the file is `limiter.h` (lowercase) — builds on macOS by accident (case-insensitive FS), fails on Linux. Fixed both includes to `"limiter.h"` (2-line change, no behaviour change).

**Daisy Seed:** the Electrosmith ARM dev board that IS the Chompi's brain — STM32H750 (Cortex-M7, 480 MHz), audio codec, 64 MB SDRAM, QSPI flash, microSD slot, USB. The Chompi hardware is built around a Daisy Seed; the firmware runs on it. libDaisy is Electrosmith's hardware library for it (vendored in `code/libs/libDaisy`).

**Newer-GCC SD issue — likely root cause found + fix applied (Nov 28, Steve asked "can you fix it?"):** the SD path uses DMA, and the transfer-completion flags `ReadStatus`/`WriteStatus` in `code/libs/libDaisy/src/util/sd_diskio.c` were plain `uint32_t` — NOT `volatile` — even though they're set by the DMA completion callbacks (interrupt context) and polled in a busy-wait loop. The commented-out line above them shows they were originally declared `volatile` and someone removed it. Without `volatile`, newer GCC at -O2/-O3 may hoist the flag load out of the polling loop and never see the DMA completion, so SD reads/writes time out or hang — matching the reported "intermittent SD breakage" on newer compilers. **Fix — full upstream sync (Nov 28, per Steve: "apply the upstream patch"):** upstream libDaisy master already had the volatile fix, so the vendored copies were synced to upstream: volatile `ReadStatus`/`WriteStatus` plus upstream's volatile `SdErrorFlag` (set by `BSP_SD_ErrorCallback`, checked in the SD_read/SD_write wait loops so errors report promptly instead of only via timeout), the error-callback chain in `bsp_sd_diskio.c` (`HAL_SD_ErrorCallback` → `BSP_SD_ErrorCallback`, weak default) and the declaration in `bsp_sd_diskio.h`. Applied to all three vendored copies (WAVE, TAPE, TEMPO) — 9 files. **Deliberately NOT synced:** upstream `SD_TIMEOUT` is 500 ms; the vendored copy uses 30 s — kept the longer timeout so slow cards / large multi-sector transfers don't spuriously time out. After syncing, `bsp_sd_diskio.c` matches upstream exactly and `sd_diskio.c` differs only by the timeout + an explanatory NOTE comment. **Patches:** branch `chompi-linux-and-sd-fixes`, patch files in `~/workspace/chompi/patches/` (0001 = TAPE Limiter.h case fix, 0002 = this upstream SD sync). **Verified:** libDaisy + WAVE build clean under BOTH GCC 10.3.1 (CHOMPI.bin 200,140 bytes) and GCC 13.3.1 (CHOMPI.bin 200,160 bytes); TAPE builds clean under 10.3 (240,592 bytes). **Caveat — read this:** the volatile fix is the most likely root cause and it compiles under both toolchains, but runtime verification needs a Daisy Seed + SD card, which I don't have here. The SD failure is intermittent and hardware-dependent, so I cannot prove the fix resolves it. **The kid firmware should still be built with GCC 10.3 for the Christmas deadline** — the 13.3 build is a compile check only, not a proven-good runtime. **Rebuild note:** the src Makefile links the PREBUILT `libdaisy.a` in `code/libs/libDaisy/build/` (tracked in git) and does not rebuild it. After any libDaisy source change (like this one), run `make` in `code/libs/libDaisy` (and `code/libs/DaisySP` if touched) before building the firmware, or the fix won't be in the binary.

---

## 7. Open questions for Steve

1. **Preload sounds:** factory sounds are out (Steve Nov 27 — "never mind the factory sounds"). The device is about George's own recordings. No curated sample set needed.
2. **Keyboard model:** one sound played chromatically like a piano (recommended — the model George knows), or one different sound per key like a drum pad (CUBBI-style)? Could also be: chromatic by default, since that's the musical one.
3. **Looper:** keep the one-button looper in v1, or drop it entirely and ship record + play only? (Simpler = more robust. The looper is the most complex remaining piece.)
4. **What does knob 6 do?** DECIDED Nov 27 (Steve): volume — the big black knob on the far right, same position as TAPE's gain/volume. And knob 5 (the big purple knob) is loop speed, same position as TAPE's transport knob. Start/end trim moved to knobs 3 and 4.
5. **Recorded sound persistence:** DECIDED Nov 28 (Steve): persist to SD with the same flow. When George stores a sound into a slot (hold a key), the firmware writes it to a WAV file on the SD card (`kid_01.wav` … `kid_25.wav`, one per slot) and keeps it in RAM. On boot, the firmware loads the slot WAV files back into RAM, so recordings survive power-off. The user-facing flow doesn't change at all — record → temp buffer → hold a key to store; the SD write happens invisibly as part of the store. Clearing a slot (store with an empty temp buffer) deletes that slot's WAV file. The firmware still never touches the factory samples and never writes presets or settings — it only writes its own slot files, only on an explicit store.
6. **Record input:** mic only, or also aux-in if a cable is plugged in? (Stock TAPE auto-switches on jack-detect. Mic-only is simpler and matches a 4-year-old's use.)
7. **Volume cap:** what maximum level for headphones? (Pick a number; it gets baked in.)
8. **Toggle switch:** inert in v1. (Steve Nov 27: a latching switch can't be a store mode — nothing gets a 4-year-old to flip it back. The store gesture is a hold on the slot key itself.)
9. **Name:** the firmware needs a name for the build (it lives on the SD card as `CHOMPI.bin` either way; the name is just for us).
10. **Christmas logistics:** is the plan to flash this before wrapping, with stock TAPE as a fallback on the card if the kid build has issues?
11. **FX routing (open, Steve Nov 28 — "i don't know"):** does the FX knob (knob 4, magic) affect the live keys, the loop, or both? The toggle switch is the natural place to choose, since it's free. Options: (a) down = FX on live keys, up = FX on loop; (b) down = FX on everything (master — what he hears is what the loop gets), up = FX on loop only (add echo to an already-recorded loop). Deferred — can be decided during the build or after George tries it.
12. **Resample (decided Nov 28, Steve):** recording the device's own output into a slot. **Mechanism confirmed from TAPE source (Nov 28):** the tap is straightforward — in the audio callback, after the looper and FX have been applied to the master output buffer, copy that buffer into the record input instead of the mic, scaled by a gain envelope (fonepole, ~1ms) that fades in/out to avoid clicks. The mic is excluded from the resample path. **Source selection: automatic** — hold CHOMPI records what's playing: if a loop is playing, the source is the master output (all loop layers mixed, plus live keys, plus FX); if nothing is playing, it's the mic. No toggle, no volume knob, no menu. The CHOMPI LED shows the source while recording: blinking blue = output, blinking red = mic. The only tradeoff: he can't record his live voice *over* a playing loop, since the mic isn't in the output path.

---

## 8. File map (where things live, for the build turn)

```
firmware/chompi-wave/code/src/
  chompi_main.cpp     entry: audio callback, SD callback, main loop, boot sequence
  hardware.h          encoders (6), keys (28), toggle, LEDs, battery, MIDI, SD
  ui.h                page plumbing (NormalPage / MenuPage / Boot / Test / NoSD / Rainbow)
  NormalPage.h        play mode: knob + key handling, LED feedback
  MenuPage.h          shift layer — DELETE for kid firmware
  subtractiveEngine.h WAVE sound engine — REPLACE with minimal sampler
  WavetableManager.h  wavetable loader — DELETE (sampler loads WAVs instead)
  FileStreamingManager.*  SD request queue — KEEP (how samples stream)
  Sequencer.h         32-step sequencer — DELETE
  MidiManager.h       MIDI — DELETE
  PresetManager.h / OptionsManager.h  JSON settings — DELETE
  encoder.h/.cpp, temp_led_stuff.h, ui_utils.h, reverb.h, fx_engine.h,
  limiter.h, InterpolatedDelayLine.h, DJFilter.h, BasicMMF.h — KEEP as needed
firmware/chompi-tape/code/src/
  Sampler.h, RamBuffer.h, DSPEngine.h, LooperEngine.h — REFERENCE for the sampler
  NormalPage.h, MenuPage.h — REFERENCE for what to remove
firmware/card-profiles/tape-2.0/  factory samples (jammi_*/cubbi_*, 48 kHz 16-bit stereo)
```

---

## 9. Build notes (v1, built Nov 28, 2026)

Built on branch `chompi-kid` (from `chompi-linux-and-sd-fixes`, so it inherits the libDaisy SD volatile/SdErrorFlag fix). WAVE skeleton copied to `firmware/chompi-kid`; the wavetable engine replaced with a minimal sampler (`KidEngine.h`, 14 slots + temp + loop + snapshot in SDRAM) and a single UI page (`KidPage.h`); `ui.h` and `chompi_main.cpp` slimmed to match. TAPE sources were reference only — nothing transplanted.

**Build:** GCC 10.3-2021.10, `make` in `firmware/chompi-kid/code/src/`, zero errors, zero warnings. Output `CHOMPI.bin` = **126,920 bytes**. Memory: SDRAM 39,360,000 B / 64 MB (**58.65%**, vs TAPE's 95%); SRAM 29,672 B / 280 KB (**10.35%** — ~250 KB free, vs TAPE's 376 bytes); SRAM_EXEC 126,920 B / 232 KB (53.42%); DTCMRAM 65,588 B / 128 KB (50.04%). Each slot/temp/loop/snapshot is 12 s stereo @ 48 kHz (~39 MB total for the 17 buffers + delay line).

**Decisions for the brief's open questions (defaults, per the build brief):**
- Keyboard: chromatic (one sound played chromatically across the 25 keys).
- Looper: kept (one-button, snapshot undo, both-held clear).
- Record input: mic when nothing is playing; master output (resample) when a loop is playing. No aux-in in v1.
- FX routing (Q11): FX knob affects the master output (live keys + loop — what he hears is what gets recorded). The loop itself records the *dry* mix, so the live FX knob stays live on the loop instead of being baked in twice.
- Toggle switch: inert in v1 (post-v1: flips chromatic vs per-key, see §10).
- Firmware name: "KID" (binary is still `CHOMPI.bin`).
- **Volume cap: master gain capped at 0.7 (`kKidMasterGainCap`)** — knob 6 maps 0..1 → gain 0..0.7, then the headphone gain (0.2) and a limiter. Full volume is ~0.14 full-scale on the headphones (~-17 dBFS), comfortable, not painful.

**Deviations / notes:**
- `FileStreamingManager` was deleted, not kept — the kid firmware loads slot WAVs once at boot (chunked, in the main loop) and never streams from SD during play, so the streaming queue is unnecessary.
- `fx_engine.h` and `BasicMMF.h` were kept (not deleted): `reverb.h` includes the former, `DJFilter.h` includes the latter.
- No hardware test page in v1: holding ENC_6_SW at boot does nothing (WAVE opens a test page). The shipping-mode combo (CHOMPI + play + loop held at boot) is kept. Battery lockout (3 V) is kept.
- Slot-LED detail not in the brief: slots with recordings show white, empty ones dark. There is NO selected-slot indicator (Steve Nov 28: dropped — you find out which sound is loaded by playing). Pressed keys light up (white keys white, black keys blue).
- The `sprintf` filename calls in the engine use `snprintf` with a `(uint8_t)`-bounded slot number (silences a `-Wformat-truncation` false positive; names are max 11 bytes in a 16-byte buffer).

**Caveat:** no Daisy Seed hardware here, so runtime is unproven — same caveat as the toolchain fix. The binary builds clean and the memory fits, but the gestures, LEDs, and audio have not run on a real Chompi. Flash it and try it before wrapping; keep stock TAPE on the card as the fallback.

---

## 10. Toggle modes + timing (Steve, Nov 28 — post-v1 design, NOT yet built)

**Toggle switch flips the keyboard mode** (Steve Nov 28). This is NOT a sequencer — both modes are live playing (press a key, a sound plays now); the toggle only changes *which* sound a key plays.

**One slot space, shared across both modes (Steve Nov 28).** Both black and white keys are slots in BOTH modes — 25 slots total, one per key — and they are the same space, so a recording made in one mode is available in the other. Record a drum on a black key in per-key mode, flip to chromatic, tap CHOMPI + that black key, and now all 25 keys play that drum chromatically. Slot files are `kid_01.wav` … `kid_25.wav`. (v1 was built with 14 slots, white keys only; v2 moves to 25 shared slots, with each slot shortened to ~7 s so SDRAM stays ~56% — see the memory note in the per-key bullet.)

- **One way: chromatic** (v1 as built). One active slot, played across all 25 keys at different pitches. Tap CHOMPI + any key (white or black) selects that slot.
- **Other way: per-key.** Each key plays its own slot's recording at its natural pitch — no transposition. **Black keys are more slots and behave exactly like white keys** (Steve Nov 28): 25 slots total, one per key, so the whole keybed is live. **As a practice we'd put percussion in the black keys, but that's not enforced in software** — the firmware doesn't force black keys to be drums; it's just how you'd use them. This is the drum-kit mode, and how you finger-drum a beat straight into the looper. **LED:** white for keys with recordings, dark for empty — the same as chromatic mode (Steve Nov 28: no separate per-key color needed). The toggle's physical position shows which mode you're in, and the sound you hear when you press a key confirms it, so the keybed doesn't need to distinguish the modes. **Empty slots in per-key mode (Steve Nov 28):** an empty slot plays a sine wave pitched to the key pressed — so a fresh device is a playable sine piano in both modes, not the same tone on every key. Once a slot has a recording, that key plays the recording at its natural pitch (no transposition). Recording/storing gestures are unchanged — storing always targets a specific slot, so only *playback* changes. Switching the toggle mid-loop doesn't disturb the loop; it only changes what the keys play next. **Memory note:** 25 slots at the current 12 s each would push SDRAM to ~96% (25 slots + temp + loop + snapshot = 28 × 2.3 MB ≈ 64.7 MB of 64 MB) — too tight. The sensible implementation shortens all slots to ~7 s (28 × 1.34 MB ≈ 37.8 MB, ~56%), still plenty for kid sounds and drum hits. Slot files become `kid_01.wav` … `kid_25.wav`.

**Sequencer: NOT in the kid firmware.** Steve asked whether a sequencer mode would be more useful — decision: no, for George. A sequencer (program steps on a grid, device plays them back on its own) is the right tool for exact timing, but it's abstract and screenless-unfriendly (pattern invisible except via LEDs, tempo + step + sound assignment to hold in your head), and the toggle only has two positions, already filled by chromatic + per-key. The looper already covers "repeat it"; the sequencer's unique value (exact timing) matters less for a 4-year-old than immediacy. WAVE has a 32-step sequencer, but it stays dropped for KID.

**Timing features (to make loops sound right without a sequencer):**

- **Beat-blink light (visual metronome).** While recording a loop, one LED pulses steadily on the beat. No sound, so the mic can't pick it up, and no extra control. You play along with the light and tap yellow to close the loop on a blink.
- **Loop-length snapping.** When you tap yellow to close the loop, the firmware rounds the loop's length to the nearest whole beat at the tempo, so the loop always repeats cleanly (downbeat lands in the same place every cycle). **Mechanism (honest):** the beat is NOT detected from the audio — it's a fixed length from the tempo (e.g. 100 BPM = 0.6 s = 28,800 samples @ 48 kHz), and the grid starts when you tap yellow to begin the loop. The firmware defines the beat; your tap anchors it. **Blind clipping:** in the simple form, snapping cuts at the nearest beat boundary without listening — if a sound is ringing at the cut point it gets chopped. Mitigations: snap to nearest (cut ≤ half a beat), crossfade the loop seam (hides the click), only snap when the tap is close to a boundary. **Status: OPEN — Steve Nov 28: "not sure yet. might need to play with it to know."** Do not build snapping until he tries the looper.
- **Snapping works in both modes** — it lives in the looper, not the keyboard. It only cares about the loop's length when you close it, so chromatic melody and per-key drums snap the same way.

**Metronome control (Steve Nov 28 — agreed): a node off the SPEED dial, knob 1.** Push knob 1 to toggle the metronome; when the metronome is on, turning knob 1 left/right sets the tempo instead of playback speed. (Correction Nov 28: the speed dial is knob 1, the leftmost small knob with the speedometer icon — NOT knob 5, the big purple loop-speed knob.) The tempo it sets drives both the beat-blink light and the snapping grid, so the beat you see is the same grid the loop snaps to. The tradeoff: while the metronome is on, knob 1 is tempo, not playback speed — but the two uses map to two different activities and don't overlap in practice: **you'd use the metronome when making a loop; when refining a sample you'd have it in speed mode.** The blinking beat light makes the state visible (light pulsing = knob is tempo; not pulsing = knob is speed), so it's not hidden. This fits the existing push pattern (knob 4 push cycles FX, knob 6 push toggles master/loop volume).

**Loop trim on knobs 2/3 (Steve Nov 28 — direction set, details open).** In v2, knobs 2 and 3 trim the LOOP when a loop is playing, and trim the SAMPLE when no loop is playing (Steve Nov 28 — context-dependent, sample trim is kept). Knob 2 trims the start (left edge), knob 3 trims the end (right edge) — same meaning in both cases (trim left / trim right), retargeted by context. The loop trim is mode-independent, so the knobs have a target in both chromatic and per-key mode whenever a loop exists. Purpose: beat alignment. When you close a loop with the yellow button, the start/end are set by when you tapped; if a tap was slightly off the beat, trimming the edges nudges the loop's boundaries onto the beat without re-recording. This is loop-boundary alignment, not per-hit quantization — it gets a loop that stays in time, but it does not move individual hits inside the loop, so it is a step toward a sequencer feel, not a sequencer. Interaction with loop-length snapping (still open, below) is unresolved: snapping would already align the loop length to the beat grid, so manual trim would be a finer correction on top. **Open:** interaction with loop-length snapping (still open, below): snapping would already align the loop length to the beat grid, so manual trim would be a finer correction on top. Also open: the trim range/limits (how far the edges can move). Sample-trim target in per-key mode when no loop is playing: DECIDED Nov 28 (Steve) — the knobs do nothing (no selected slot there, and no trim target, so no action).
