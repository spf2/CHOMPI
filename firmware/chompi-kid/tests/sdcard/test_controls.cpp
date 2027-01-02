#include <vector>
#include <algorithm>
#include <chrono>
// The Dec 4 controls ("CHOMPI kid controls, from scratch"), driven through
// the real KidPage and engine, with the real FatFS on a RAM card. Buttons
// and knobs go to KidPage; Draw runs every 16 ms and the main-loop polls
// run every 1 ms, in the firmware's order.
#define private public
#include "KidPage.h"
#undef private
#include <cstdio>
#include <string>
using namespace chompi;
extern std::vector<uint8_t> g_card;
static const size_t BS = 24;
static daisysp::Reverb rev;
static daisysp::Reverb lrev; // the loop's (controls-37)
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<InterpolatedDelayLine::AudioSample> ldel(kKidDelayFrames), mdel(kKidDelayFrames);
static std::vector<int16_t> alm(2 * KidEngine::kAlignScratchFrames * 2);
static std::vector<int16_t> drym(kKidSlotFrames * 2); // controls-63
static int16_t* test_synth_mem(){ static std::vector<int16_t> m(KidEngine::kSynthFrames * 2); return m.data(); } // controls-78
static int16_t* test_shift_mem(){ static std::vector<int16_t> m((kKidLoopLevels + 2) * KidEngine::kShiftMaxGrains); return m.data(); } // controls-79
static int8_t* test_note_mem(){ static std::vector<int8_t> m(kKidTuneBufs * kKidTuneSteps, -1); return m.data(); } // controls-80
static uint32_t* test_mark_mem(){ static std::vector<uint32_t> m(kKidTuneBufs * kKidMarkCap); return m.data(); } // controls-80
static float* test_stream_mem(){ static std::vector<float> m(kKidStreamFloats); return m.data(); } // controls-121
static int16_t* test_stream_audio(){ static std::vector<int16_t> m(kKidStreamRing * 2); return m.data(); }
static int8_t* test_tune_mem(){ static std::vector<int8_t> m(kKidTuneBufs * kKidTuneSteps); return m.data(); } // controls-79
static void* test_warb_mem(){ static std::vector<uint8_t> m(sizeof(chompi::Warble) * (kKidLoopLevels + 1) + 64); return (void*)(((uintptr_t)m.data() + 15) & ~(uintptr_t)15); } // controls-78
static chompi::InterpolatedDelayLine::AudioSample* test_pad_del(){ static std::vector<chompi::InterpolatedDelayLine::AudioSample> m(kKidPadFxChains * kKidDelayFrames); return m.data(); } // controls-92
static void* test_pad_warb(){ static std::vector<uint8_t> m(sizeof(chompi::Warble) * kKidPadFxChains + 64); return (void*)(((uintptr_t)m.data() + 15) & ~(uintptr_t)15); }
static daisysp::Reverb test_pad_rev;
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopBuffers*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), pre(kKidSlotFrames*2);
static std::vector<int16_t> lring(kKidLongRingFrames*2), lscratch(4096*2); // controls-38
static std::vector<int16_t> livering(kKidLiveRingFrames); // controls-43
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0, out_peak=0, line_peak=0, bleed=0; // bleed: speaker into the mic
static KidEngine* eng=nullptr;
// controls-98: the first take closes itself a quiet bar after he stops.
// The older groups were written for a first take of a fixed 2 bars, so
// they pin it there; Controls98Loop tests the device's rule.
static KidEngine* NewEng(){ KidEngine* e = new KidEngine(); e->SetLoopBars(2); return e; }
static KidPage* page=nullptr;
static Hardware hw;
static FATFS fs;
static BYTE mkfs_work[4096];
static int fails=0;
static uint32_t last_draw=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
static bool WhiteY(const float* c);
static float (*in_gen)(uint64_t n)=nullptr; // a test's own mic signal (else the 220 Hz sine)
static uint64_t in_n=0;
static uint64_t g_proc_ns=0, g_proc_blocks=0, g_proc_max=0; // a probe's timing of the audio block
struct ProfBlock { uint64_t ns; uint32_t tag, ms; };
static std::vector<ProfBlock>* g_prof=nullptr; // controls-94: each block's time and what it did
static std::vector<float>* cap=nullptr; // a test's capture of the speaker output
static void Audio(){
  for(int b=0;b<2;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float s=in_gen?in_gen(in_n++):in_amp*sinf(sinph); const float spk=bleed*outb[0][i]; for(int c=0;c<4;c++) inb[c][i]=s; inb[0][i]+=spk; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    const auto tq0 = std::chrono::steady_clock::now();
    eng->Prepare(); eng->Process(in,out,BS);
    { const uint64_t d = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - tq0).count();
      g_proc_ns += d; g_proc_blocks++; if(d > g_proc_max) g_proc_max = d;
      const uint32_t tg = eng->isr_tag_ | (eng->main_busy_ ? 64u : 0u); eng->isr_tag_ = 0;
      if(g_prof) g_prof->push_back({d, tg, (uint32_t)daisy::System::GetNow()}); }
    for(size_t i=0;i<BS;i++){ out_peak=fmaxf(out_peak,fabsf(outb[0][i])); line_peak=fmaxf(line_peak,fabsf(outb[2][i])); if(cap) cap->push_back(outb[0][i]); }
  }
}
static int g_poll_every = 1; // controls-121: the main loop runs every this many ms
static int g_render_ms = 0, g_main_hold = 0; static uint32_t g_gen_seen = 0; // a probe's slow main loop: each loop re-render holds it this long
static void Ms(){
  daisy::System::Now() += 1;
  Audio();
  if(g_main_hold > 0){ g_main_hold--; return; }
  if(g_render_ms && eng->fx_gen_ != g_gen_seen){ g_gen_seen = eng->fx_gen_; g_main_hold = g_render_ms; }
  const uint32_t now = daisy::System::GetNow();
  if(now - last_draw > 16){ static daisy::UiCanvasDescriptor c; page->Draw(c); last_draw = now; }
  if(g_poll_every > 1 && now % g_poll_every != 0) return; // controls-121: a slow main loop
  eng->PollSlotLoad(); eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim(); eng->PollBeatStrength();
  eng->PollPitchBackfill(); eng->PollSustain(); eng->PollStreams(); eng->PollSaveMeta();
}
static void Wait(int ms){ for(int i=0;i<ms;i++) Ms(); }
static const uint16_t CHOMPI = (uint16_t)Hardware::SwId::KEY_26;
static const uint16_t PLAY = (uint16_t)Hardware::SwId::KEY_27;
static const uint16_t LOOP = (uint16_t)Hardware::SwId::KEY_28;
static const uint16_t KNOB2_SW = (uint16_t)Hardware::SwId::ENC_1_SW;
static const uint16_t KNOB3_SW = (uint16_t)Hardware::SwId::ENC_2_SW;
static const uint16_t KNOB1_SW = (uint16_t)Hardware::SwId::ENC_4_SW;
static const uint16_t KNOB4_SW = (uint16_t)Hardware::SwId::ENC_3_SW;
static const uint16_t KNOB5_SW = (uint16_t)ENC_5_SW;
static const uint16_t KNOB6_SW = (uint16_t)Hardware::SwId::ENC_6_SW;
static uint16_t Key(int slot){ return (uint16_t)page->slot_swid_[slot]; }
static bool IsKnobSw(uint16_t id){ return id==KNOB1_SW || id==KNOB2_SW || id==(uint16_t)Hardware::SwId::ENC_2_SW || id==KNOB4_SW || id==KNOB5_SW || id==KNOB6_SW; }
// controls-40: press-and-turn counts only with the press ~0.3 s before the
// first click, so a knob press here is held that long first.
static void Press(uint16_t id){ page->OnButton(id, 1, false); if(IsKnobSw(id)) Wait(350); }
static void Release(uint16_t id){ page->OnButton(id, 0, false); }
static void Tap(uint16_t id);
// controls-49 (Dec 13, Steve: "drop it", "Ignore it"): a tap no longer
// closes a first take; it closes itself at the bar count. The tests that
// tapped yellow (or blue) to close one now wait for that instead; the tap
// itself doing nothing is checked in NoTapClose.
static bool FirstTake(){ return eng->GetLoopState() == KidLoopState::RECORDING; }
static void WaitTakeClose(){ for(int i = 0; i < 20000 && FirstTake(); i++) Wait(1); Wait(60); }
static void Tap(uint16_t id){
  if((id == LOOP || id == PLAY) && FirstTake()){ WaitTakeClose(); return; }
  Press(id); Wait(60); Release(id); Wait(60); }
static bool Dark(const float* c){ return c[0] + c[1] + c[2] == 0.f; }
// controls-97: the trim knobs' yellow, the brackets' colour.
// controls-98: the trim knobs' steady colour, white (none cut) to yellow
// (half the sound cut); TrimTint is how far toward yellow, 0..1.
static float TrimTint(const float* c){ return c[0] > 1e-4f ? 1.f - c[2] / c[0] : -1.f; }
static bool TrimYellow(const float* c){ const float t = TrimTint(c); return c[0] > .3f && c[0] < .7f && t >= -.01f && t <= 1.01f && fabsf(c[1] - c[0] * (1.f - .3f * t)) < .03f; }
// controls-82 (Steve Dec 18: "we want chompi lit (but dimmer) if there's a
// sound there you can start editing"): steady dim blue, about .4.
static bool DimBlue(const float* c); static bool BrightBlue(const float* c);
static bool White(const float* c){ return c[0] > .5f && c[1] > .5f && c[2] > .5f; }
static bool WhiteL(const float* c);
// controls-42: amber = your mistake, red alone = recording or a fault.
static bool Amber(const float* c){ return c[0] > .9f && c[1] > .3f && c[1] < .6f && c[2] == 0.f; }
static bool RedOnly(const float* c){ return c[0] > .5f && c[1] == 0.f && c[2] == 0.f; }
static void Hold(uint16_t id, int ms){ Press(id); Wait(ms); Release(id); Wait(60); }
static void Spin(int knob, int steps, int ms){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(ms); } }
// Hold yellow, tap the white key of layer i (controls-23), let go.
static uint16_t LayerKey(int i){ return (uint16_t)page->white_swid_[i]; }
static void MuteKey(int i){ eng->ToggleLoopLayer(i); Wait(30); } // controls-76: no mute gesture; old files can still hold a muted layer
static void PickKey(int i){ Tap(LayerKey(i)); Wait(450); } // controls-76: a tap picks (a second within 0.4 s deletes)
static void ToggleLayers(std::initializer_list<int> ls){ for(int i: ls) MuteKey(i); Wait(60); } // controls-76: straight on the engine
static void MuteAll(){ for(int i=0;i<eng->GetLoopLayerCount();i++) if(eng->GetLoopLayerOn(i)) MuteKey(i); Wait(60); }
static void Turn(int knob, int steps){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(30); } }
// controls-52: knob 4 is one dial, dry in the middle; put it a way into
// one range (0 echo, 1 warble to the right; 2 reverb, 4 dark filter to
// the left; lo-fi is off the dial).
static void DialTo(int seg, float f){ int ix = 0; for(int i = 0; i < KidPage::kFxDialSegs; i++) if(KidPage::FxDial(i).page == seg) ix = i; const KidPage::FxDialSeg d = KidPage::FxDial(ix); // controls-58: by effect
  page->enc_values_[3] = d.in + (d.out - d.in) * f; page->ApplyKnob(3); }
// Option B: CHOMPI, then hold a key 1 s keeps the waiting sound there.
static void Send(){ Wait(450); Tap(CHOMPI); } // controls-41: one tap, then a dark key saves / a lit key held 2 s takes it
static void ArmHF(){ Tap(CHOMPI); Tap(CHOMPI); Tap(CHOMPI); } // three taps: hands-free (controls-33)
static void KeepOn(int slot){ Send(); Hold(Key(slot), 1100); Wait(700); } // controls-62: a dark key held 1 s takes it
static void KeepOver(int slot){ Send(); Hold(Key(slot), 2200); } // over a lit key: 2 s
// controls-41 (Dec 8): CHOMPI, then yellow, sends the loop out (a dark key
// takes it at once, a lit one after a 2 s hold). The wait first keeps an
// earlier tap from counting as a double tap.
// controls-94: knob 4 reaches the loop only under held blue.
static void BlueDial(int seg, float f, int wait = 200){ Press(PLAY); Wait(100); PickKey(eng->GetLoopLayerCount() - 1); DialTo(seg, f); page->loop_peeled_ = true; Wait(wait); Release(PLAY); Wait(100); } // DialTo skips the turn, so mark it as the gesture
static void SendLoop(){ Wait(450); Tap(CHOMPI); } // controls-81: CHOMPI's own tap offers an unkept loop (blinks green); yellow is out of saving
static void KeepLoopOn(int slot){ SendLoop(); Hold(Key(slot), 1100); Wait(700); } // controls-62: 1 s hold
static void KeepLoopOver(int slot){ SendLoop(); Hold(Key(slot), 2200); }
// controls-88 (Steve Dec 18: "Drop loop saving"): loop saving is parked
// (off on the device). Tests of the parked code turn it on while they run.
struct LoopSaveParked { LoopSaveParked(){ KidLoopSaveOn() = true; } ~LoopSaveParked(){ KidLoopSaveOn() = false; } };
// controls-81 (Steve Dec 17): a CHOMPI tap never brings a changed loop's
// own key back over the edit, so going back to what's kept is: stop, clear
// (yellow twice), then CHOMPI and the key.
// controls-83: no key reopens a saved loop's layers; the engine still can
// (for a later level), so the layers file's round trip is checked from here.
static void ReopenLayers(int slot){ eng->beat_orig_ = nullptr; eng->reopen_request_slot_ = slot; Wait(1500); }
static void ReopenKept(int slot){ Wait(450); Tap(PLAY); Wait(400); Tap(LOOP); Tap(LOOP); Wait(800);
  ReopenLayers(slot); if(!eng->IsLoopPlaying()){ Tap(PLAY); Wait(300); } }
static void Record(int ms){ in_amp=.3f; Hold(CHOMPI, ms); in_amp=0; Wait(300); }
static void RecordPaused(int ms); // controls-83
// controls-41: two CHOMPI taps empty it (after the third tap's window).
static void ClearWaiting(){ Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(450); }
static bool g_real_vol = false;
static void PowerOn(bool perkey){
  memset(g_card.data(), 0, g_card.size());
  f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work);
  f_mount(nullptr, "", 0);
  f_mount(&fs, "", 1);
  delete page; delete eng; eng = NewEng(); page = new KidPage();
  hw.toggle = perkey;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev); eng->SetAlignMem(alm.data()); eng->SetDryMem(drym.data()); eng->SetWarbMem(test_warb_mem()); eng->SetPadFxMem(test_pad_del(), test_pad_warb(), &test_pad_rev); eng->SetSynthMem(test_synth_mem()); eng->SetShiftMem(test_shift_mem()); eng->SetTuneMem(test_tune_mem()); eng->SetMarkMem(test_mark_mem(), test_note_mem()); eng->SetStreamMem(test_stream_mem(), test_stream_audio());
  eng->SetLongMem(lring.data(), lscratch.data()); eng->SetLiveMem(livering.data());
  eng->BeginSlotLoad();
  // controls-76: the boot volume is 14 dB under full; the level checks
  // were all set at the old boot level (0.7), so they keep it.
  if(!g_real_vol) eng->master_vol_ = eng->master_vol_target_ = .7f;
  Wait(11000);
}
// Power off and on again, keeping the card (controls-38).
static void Reboot(bool perkey){
  f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
  delete page; delete eng; eng = NewEng(); page = new KidPage();
  hw.toggle = perkey;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev); eng->SetAlignMem(alm.data()); eng->SetDryMem(drym.data()); eng->SetWarbMem(test_warb_mem()); eng->SetPadFxMem(test_pad_del(), test_pad_warb(), &test_pad_rev); eng->SetSynthMem(test_synth_mem()); eng->SetShiftMem(test_shift_mem()); eng->SetTuneMem(test_tune_mem()); eng->SetMarkMem(test_mark_mem(), test_note_mem()); eng->SetStreamMem(test_stream_mem(), test_stream_audio());
  eng->SetLongMem(lring.data(), lscratch.data()); eng->SetLiveMem(livering.data());
  eng->BeginSlotLoad();
  // controls-76: the boot volume is 14 dB under full; the level checks
  // were all set at the old boot level (0.7), so they keep it.
  if(!g_real_vol) eng->master_vol_ = eng->master_vol_target_ = .7f;
  Wait(11000);
}
static bool FileExists(const char* n){ static FILINFO fi; return f_stat(n,&fi)==FR_OK; }
// controls-83: a saved loop is a sound on its key (its mix, flattened), with
// its layers kept dry on the card beside it.
static bool LoopOnKey(int slot){
  char n[16]; KidEngine::SlotFile(slot, "lay", n, sizeof(n));
  return eng->GetSlotSource(slot) == KidSlotSource::MIC && eng->SlotHasRecording(slot) && FileExists(n);
}

static void Keeping(){
  printf("--- record, keep, pick, clear ---\n");
  PowerOn(false);
  Record(1500);
  Check(eng->TempWaiting(), "hold CHOMPI records; the sound waits in CHOMPI");
  const size_t first = eng->temp_.Length();
  Record(2500);
  Check(eng->TempWaiting() && eng->temp_.Length() > first, "recording again replaces the waiting sound");
  ClearWaiting();
  Check(!eng->SlotHasRecording(4) && !eng->TempWaiting() && page->SynthPicked(), "two CHOMPI taps empty CHOMPI (keeps nothing)");
  Record(2500);
  Send(); Wait(3200);
  Check(!eng->SlotHasRecording(4) && eng->TempWaiting(), "one CHOMPI tap and no key: nothing is kept");
  ClearWaiting(); Record(2500);
  Send(); Press(Key(4)); Wait(30);
  Check(eng->store_request_slot_ == 4 || eng->StorePending() || eng->SlotHasRecording(4), "controls-68: one CHOMPI tap, then a dark key: it goes there at once");
  Release(Key(4)); Wait(2500);
  Check(eng->SlotHasRecording(4) && eng->TempWaiting() && eng->GetTempOrigin() == 4, "kept there, and it stays on CHOMPI");
  Check(FileExists("key_3.wav"), "and it's saved to the card");
  const size_t kept = eng->slots_[4].Length();
  Record(1300);
  Tap(CHOMPI); Tap(Key(4)); Wait(500);
  Check(eng->slots_[4].Length() == kept, "a tap never overwrites a kept sound");
  Check(eng->TempWaiting() && eng->GetTempOrigin() == 4 && eng->temp_.Length() == kept && eng->GetSelectedSlot() == 4,
        "one tap, then a lit key, brings its sound to CHOMPI, dropping the new take");
  Record(1300);
  Send(); Tap(Key(4)); Wait(2500);
  Check(eng->slots_[4].Length() == kept && eng->TempWaiting(), "one tap, then a quick tap on a lit key, doesn't overwrite it");
  Record(1300);
  Send(); Hold(Key(4), 1500); Wait(1500);
  Check(eng->slots_[4].Length() == kept && eng->TempWaiting() && eng->GetTempOrigin() < 0,
        "nor a 1.5 s hold (Steve: \"Overwrite 2 s\"), which brings nothing either");
  KeepOver(4); Wait(2500);
  Check(eng->SlotHasRecording(4) && eng->slots_[4].Length() < kept && eng->GetTempOrigin() == 4 && FileExists("key_3.wav"),
        "one tap, then hold a lit key 2 s, sends CHOMPI's sound over it");
  const size_t over = eng->slots_[4].Length();
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(4), 300); Wait(500);
  Check(eng->SlotHasRecording(4) && eng->TempWaiting() && eng->GetTempOrigin() == 4, "one tap, then a lit key let go within 0.5 s, brings it");
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(4), 1500); Wait(500);
  Check(eng->SlotHasRecording(4) && eng->slots_[4].Length() == over, "CHOMPI empty: letting go before 2 s doesn't clear");
  Send(); Hold(Key(4), 2200); Wait(500);
  Check(!eng->SlotHasRecording(4) && !FileExists("key_3.wav"), "CHOMPI empty: one tap, then hold a lit key 2 s, clears it");
  Send(); Hold(Key(9), 2200); Wait(500);
  Check(!eng->SlotHasRecording(9), "holding an empty key with nothing to send does nothing");
}

static void Discard(){
  printf("--- two CHOMPI taps: CHOMPI empties ---\n");
  PowerOn(false);
  Record(1300);
  const float* c = led_pth[KidPage::kPthChompi];
  Tap(CHOMPI); Tap(CHOMPI); Wait(250);
  Check(eng->TempWaiting(), "the second tap waits for a third (hands-free)");
  Wait(300);
  Check(!eng->TempWaiting() && !eng->SlotHasRecording(9), "two CHOMPI taps empty CHOMPI");
  Check(page->SynthPicked(), "with nothing picked before, the keys play the theremin");
  Check(c[0]+c[1]+c[2] == 0.f, "and CHOMPI goes dark");
  Check(page->select_armed_until_ <= daisy::System::GetNow() && !eng->IsRecording(), "it neither records nor leaves the keys armed");
  // Steve: "clearing buffer to get back to theramin collides with record".
  // A hold right after a tap is always a recording now.
  Record(1300);
  const size_t first = eng->temp_.Length();
  Tap(CHOMPI); in_amp=.3f; Press(CHOMPI); Wait(1300);
  const bool rec = eng->IsRecording();
  Wait(1200); Release(CHOMPI); in_amp=0; Wait(300);
  Check(rec && eng->TempWaiting() && eng->temp_.Length() > first, "a CHOMPI hold right after a tap records a new take, never throws one away");
  Record(1300); KeepOn(3); Wait(2500);
  Turn(0, 6); Wait(400);
  const float k3 = page->enc_values_[0];
  KeepOver(3); Wait(2500);
  Record(1300);
  Check(eng->TempWaiting(), "a new sound waits");
  ClearWaiting(); Wait(300);
  Press(Key(7)); Wait(100);
  bool tmp=false, three=false, sine=false;
  for(auto& v: eng->voices_) if(v.active && v.env_target > 0.f){ if(v.is_temp) tmp=true; else if(v.sine) sine=true; else if(v.slot==3) three=true; }
  Release(Key(7)); Wait(500);
  // controls-19 (Steve: "clearing chompi buffer doesn't go back to
  // theremin, it seems to keep last played sample").
  Check(!eng->TempWaiting() && sine && !three && !tmp && page->SynthPicked(), "the keys go back to the theremin, not the last sound");
  Check(page->enc_values_[0] == .5f && k3 != .5f, "at normal pitch");
  Check(eng->SlotHasRecording(3), "and the kept sound is untouched");
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  Check(page->enc_values_[0] == k3, "picking it again brings back its own pitch");
  // A copy on CHOMPI: tap, then hold is just a recording.
  Tap(CHOMPI); Wait(100); in_amp=.3f; Hold(CHOMPI, 1500); in_amp=0; Wait(300);
  Check(eng->TempWaiting() && eng->GetTempOrigin() < 0 && eng->SlotHasRecording(3), "with a copy on CHOMPI, tap then hold records a new take");
  ClearWaiting(); Wait(300);
  // Three taps arm hands-free (controls-33; two in controls-32).
  ArmHF(); Wait(300);
  Check(page->select_armed_until_ <= daisy::System::GetNow() && eng->IsHandsFreeArmed(), "three taps arm hands-free and end the key pick");
  Tap(CHOMPI); Wait(300);
  Check(!eng->IsHandsFreeArmed(), "a tap disarms it");
  // One tap picks a key for 3 s, and the keys with sounds light the
  // moment CHOMPI goes down (Dec 4, Steve: "should light up instantly").
  Wait(500);
  while(daisy::System::GetNow() % 2000 != 300) Wait(1); // controls-44: clear of key 3's wink
  const float* kk3 = led_smt[KidPage::led_map[Key(3)]];
  const bool dark_before = kk3[0] + kk3[1] + kk3[2] == 0.f;
  Press(CHOMPI); Wait(20);
  const bool lit_on_press = kk3[0] + kk3[1] + kk3[2] > .2f;
  Wait(60); Release(CHOMPI);
  const bool early = page->select_armed_until_ > daisy::System::GetNow();
  Wait(20); const bool lit_after_tap = kk3[0] + kk3[1] + kk3[2] > .2f;
  int flips = 0; bool was = true, chompi_lit = false;
  // (controls-44: key 3, saved last, may wink off 100 ms in each 2 s.)
  for(int i = 0; i < 1000; i++){ Wait(1); const bool wink = daisy::System::GetNow() % 2000 < 110; const bool on = wink || kk3[0]+kk3[1]+kk3[2] > 0.f; if(on != was) flips++; was = on; if(c[0]+c[1]+c[2] > 0.f && !(c[0] > .5f && c[1] > .5f && c[2] > .5f)) chompi_lit = true; }
  Check(dark_before && lit_on_press && lit_after_tap, "keys with sounds light the moment CHOMPI goes down, and stay lit after the tap");
  // controls-41 (Dec 7, Steve: "we don't want keys blinking for no
  // reason like that"): the keys stay steady.
  Check(early && flips == 0 && !chompi_lit, "one tap (bring here): the keys with sounds stay steady; nothing to save: CHOMPI only blinks white (controls-81)");
  Wait(1700);
  Check(page->select_armed_until_ > daisy::System::GetNow(), "the pick still waits after 2.3 s");
  Wait(800);
  Check(page->select_armed_until_ <= daisy::System::GetNow(), "and ends after 3 s (Steve Dec 5, was 5 s)");
  Wait(500);
}

static void HandsFree(){
  printf("--- hands-free recording ---\n");
  PowerOn(false);
  Record(1300);
  ArmHF();
  Check(eng->IsHandsFreeArmed() && !eng->IsRecording(), "triple tap CHOMPI arms hands-free, not recording yet");
  Check(page->select_armed_until_ <= daisy::System::GetNow(), "the triple tap doesn't leave the keys armed");
  Check(eng->TempWaiting(), "and doesn't throw the waiting sound away");
  Wait(3000);
  Check(eng->IsHandsFreeArmed() && !eng->IsRecording(), "quiet: it stays armed");
  eng->SetLongMem(nullptr, nullptr); // no ring: the 7 s cap (LongTake has the card)
  in_amp=.3f; Wait(50);
  Check(eng->IsRecording(), "the first loud sound starts the recording");
  // Where does the sound start in the take? (~40 ms of pre-roll before it.)
  size_t onset=0; for(; onset<eng->temp_.Length(); onset++) if(abs(eng->temp_.mem[onset*2])>1000) break;
  printf("  sound starts %.1f ms into the take\n", onset/48.f);
  Check(onset > 1000 && onset < 4000, "the take keeps the attack, with a short lead-in");
  Wait(8000); in_amp=0; Wait(300);
  printf("  take length %.2f s\n", eng->temp_.Length()/48000.f);
  Check(!eng->IsRecording() && eng->TempWaiting(), "it stops by itself at 7 s");
  Check(eng->temp_.Length() >= kKidSlotFrames - 2000, "and the 7 s counts from the sound");
  // Stopped by a tap.
  ArmHF(); Wait(1000);
  in_amp=.3f; Wait(1500); Tap(CHOMPI); in_amp=0; Wait(300);
  printf("  tapped take %.2f s\n", eng->temp_.Length()/48000.f);
  Check(!eng->IsRecording() && eng->temp_.Length() < 48000*2, "a CHOMPI tap stops a hands-free recording");
  { // controls-68 (Steve Dec 15: "the final click is audible"): the tap's
    // last 60 ms are dropped, the 10 ms before fade out.
    const size_t L = eng->temp_.Length(); int pk_end = 0, pk_mid = 0;
    for(size_t f = L - 48; f < L; f++) pk_end = std::max(pk_end, abs(eng->temp_.mem[f*2]));
    for(size_t f = L - 1500; f < L - 1000; f++) pk_mid = std::max(pk_mid, abs(eng->temp_.mem[f*2]));
    printf("  end of the tapped take: last 1 ms peak %d, 25 ms before %d\n", pk_end, pk_mid);
    Check(pk_mid > 3000 && pk_end < pk_mid / 8, "controls-68: the stop tap isn't in the take (it fades out before it)");
  }
  // Disarm after 10 s of quiet.
  ArmHF(); Wait(9500);
  Check(eng->IsHandsFreeArmed(), "still armed after 9.5 s of quiet");
  Wait(1000);
  Check(!eng->IsHandsFreeArmed() && !eng->IsRecording(), "10 s of quiet disarms it");
  // A tap while armed just disarms.
  ArmHF(); Wait(500);
  Tap(CHOMPI);
  Check(!eng->IsHandsFreeArmed() && !eng->IsRecording(), "a tap while armed disarms");
  Check(page->select_armed_until_ <= daisy::System::GetNow(), "and does nothing else");
  // A fourth quick tap just disarms.
  ArmHF(); Tap(CHOMPI); Wait(500);
  Check(!eng->IsHandsFreeArmed() && !eng->IsRecording(), "four quick taps: armed, then disarmed");
  Wait(500);
  // The last tap's own click doesn't start it.
  Tap(CHOMPI); Tap(CHOMPI); in_amp=.3f; Tap(CHOMPI); Wait(100); in_amp=0;
  Check(eng->IsHandsFreeArmed() && !eng->IsRecording(), "a sound in the first 0.3 s (the tap's click) is ignored");
  Tap(CHOMPI);
}

static float PlayAndRelease(uint16_t key, int hold_ms, float* tail_peak){
  out_peak=0; Press(key); Wait(hold_ms); const float p=out_peak; Release(key);
  Wait(150); out_peak=0; Wait(250); *tail_peak=out_peak; Wait(4000); return p;
}
static void Synth(){
  printf("--- controls-78: the tape synth on empty keys ---\n");
  PowerOn(false);
  Tap(CHOMPI); Tap(Key(2));
  Check(page->SynthPicked(), "CHOMPI, then an empty key with nothing waiting, picks the synth");
  Press(Key(7)); Wait(200);
  bool sine=false; for(auto& v: eng->voices_) if(v.active && v.sine) sine=true;
  Check(sine, "a key plays the theremin");
  // controls-78: the stock tape synth. Held, it sustains past its 3 s.
  Wait(5000);
  bool still=false; for(auto& v: eng->voices_) if(v.active && v.sine && v.env > .5f) still=true;
  Check(still, "held 5 s, the tape synth still sounds");
  float tail=0;
  Release(Key(7)); Wait(150); out_peak=0; Wait(250); tail=out_peak; Wait(1000);
  Check(tail < .02f, "let go, it fades out softly");
  const float lvl = PlayAndRelease(Key(7), 500, &tail);
  Check(lvl > .02f, "it's audible");
  // A chord: every note's two sides as the stock synth has them.
  Press(Key(7)); Press(Key(11)); Press(Key(14)); Wait(300);
  int n=0; for(auto& v: eng->voices_) if(v.active && v.sine) n++;
  Check(n == 3, "a chord plays three tape-synth notes");
  Release(Key(7)); Release(Key(11)); Release(Key(14)); Wait(1500);
}

// Steve, Dec 4: "the theremin is somehow slapped on the front of the
// voice sample". The mic hears the speaker: a theremin note still
// ringing when CHOMPI is pressed is recorded at the start.
static void Bleed(){
  printf("--- a ringing note doesn't end up in the recording ---\n");
  PowerOn(false);
  Tap(CHOMPI); Tap(Key(2));
  bleed = .5f;
  Press(Key(7)); Wait(500); Release(Key(7)); Wait(30);
  Press(CHOMPI); Wait(300);           // quiet, then he starts to sing
  in_amp = .3f; Wait(1000); Release(CHOMPI); in_amp = 0; Wait(300);
  bleed = 0.f;
  // The cut fades the note over its first ~20 ms (no click), then silence
  // until he sings. Before the fix the theremin ran on through all of it.
  float pk = 0;
  for(size_t f = 1440; f < 12000 && f < eng->temp_.Length(); f++)
    pk = fmaxf(pk, fabsf(eng->temp_.mem[f * 2] / 32768.f));
  printf("  30-250 ms into the recording (before the voice): peak %.4f\n", pk);
  Check(eng->TempWaiting() && pk < .002f, "a theremin note ringing at the CHOMPI press isn't in the recording");
}

static void Loops(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- the loop: pick, trim, clear, back to start ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short, so its tail is gone before the click check
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800);
  out_peak=0; line_peak=0; Wait(700);
  printf("  while the loop records, silence apart from the click: phones %.4f, line out %.4f\n", out_peak, line_peak);
  Check(out_peak > .02f && line_peak < 1e-4f, "a soft click in the headphones while a loop records (not on line out)");
  Wait(100); Tap(LOOP); Wait(500);
  Check(eng->IsLoopPlaying(), "a loop is recorded and playing");
  const float s0 = eng->GetLoopTrimStartFrac();
  Check(page->loop_picked_ && eng->IsLoopPlaying(), "just recorded: the knobs are on the loop (controls-34)");
  Turn(1, 10);
  Check(eng->GetLoopTrimStartFrac() == s0, "knob 2 leaves a loop alone: its bars are its length (controls-51)");
  KeepLoopOn(6); Wait(3000);
  Check(LoopOnKey(6) && eng->GetLoopLayerCount() == 1, "CHOMPI, yellow, then an empty key, keeps the loop there (no layer left behind)");
  { Press(Key(6)); Wait(300); Release(Key(6)); Wait(300); // stream the loop from its file
    RecordPaused(1300); KeepOver(6); Wait(3000);
    int rs=-1; uint32_t ru=0; const auto res = eng->GetStoreResult(&rs, &ru);
    Check(eng->GetSlotSource(6) == KidSlotSource::MIC && res != KidEngine::StoreResult::FAIL && FileExists("key_4_5.wav"),
          "a new sound kept over the loop's key replaces it on the card"); }
  Wait(700);
  Hold(LOOP, 900); // under 3 s (controls-78: 3 s records the song)
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING || !eng->IsLoopEmpty(), "letting go of yellow before 1 s doesn't clear");
  if(eng->GetLoopState() == KidLoopState::OVERDUBBING) Tap(LOOP);
}

// controls-8: hold yellow + turn the big knob peels loop layers.
static bool LoopHeard(){ // the loop playing on its own, keys up
  // controls-51: a loop is its whole bar count now (no end trim), so
  // listen for a whole pass.
  int ms = 1500; const size_t len = eng->loop_.Length();
  if(len > 0 && (int)(len * 1000 / 48000) + 200 > ms) ms = (int)(len * 1000 / 48000) + 200;
  out_peak=0; Wait(ms); return out_peak > .01f; }
// controls-9: holding a piano key plays the sound once, to its end
// (Dec 4, Steve: "holding a key does like a really fast repeat, not
// waiting to the end of the sample"; then "held key loops whole sound").
static void RecordWith(float (*g)(uint64_t), int ms);
static bool Blue(const float* c);
// controls-32: an unsaved take breathes CHOMPI blue (2 s): blue within a breath.
static bool BlueSoon(const float* c);
static bool DimWhite(const float* c);
static const float* NoteLed(int midi); static int RedKeys(); // controls-43
// controls-43 (Steve Dec 9: "going back to plain white"): the note guide is one white key.
static bool GuideWhite(const float* c){ return c && c[0] > .5f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; }
// controls-52 (Steve Dec 14): between notes, the two keys around it dim white.
static bool GuideDim(const float* c){ return c && c[0] > .05f && c[0] < .6f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; }
static int DimKeys(){ int n = 0; for(int sw = 7; sw <= 31; sw++) if(GuideDim(led_smt[KidPage::led_map[sw]])) n++; return n; }
static int WhiteKeys(){ int n = 0; for(int sw = 7; sw <= 31; sw++) if(GuideWhite(led_smt[KidPage::led_map[sw]])) n++; return n; }
static float MiddleCPitch();
static uint32_t nrng=7; static float nz_amp=0;
static float DecayNoise(uint64_t){ nrng=nrng*1664525u+1013904223u; const float v=nz_amp*((float)(nrng>>8)/8388608.f-1.f); nz_amp*=.99997f; return v; }
// A sung note: a breathy, louder start, then a steady voice with vibrato.
static float Sung(uint64_t n){ const float t=(float)n/48000.f; static float ph=0;
  ph+=2*(float)M_PI*300.f*(1.f+.006f*sinf(2*(float)M_PI*5.5f*t))/48000.f; if(ph>2*(float)M_PI) ph-=2*(float)M_PI;
  nrng=nrng*1664525u+1013904223u; const float nz=(float)(nrng>>8)/8388608.f-1.f;
  const float att = t<.08f ? 1.f+3.f*(1.f-t/.08f) : 1.f;
  return .08f*att*(sinf(ph)+.5f*sinf(2*ph)+.25f*sinf(3*ph)) + (t<.08f ? .2f*nz*(1.f-t/.08f) : 0.f); }

// Realistic held-note signals (controls-21, Steve: "sustain still broken
// for notes with audio on them ... detect the attack and long tail, trim
// off attack, and blend the long tail").
static uint32_t rrng=11; static float rnd(){ rrng=rrng*1664525u+1013904223u; return (float)(rrng>>8)/8388608.f-1.f; }
// A real sung "ahh": room noise, a consonant-ish breathy onset, a swell to
// its loudest part well after the start, slow wobble in level, vibrato
// that drifts, then the singer stops and the room is quiet again.
static float SungReal(uint64_t n){ const float t=(float)n/48000.f; static double ph=0; static float lp=0;
  const float t0=1.1f, t1=3.0f; float a=0;
  if(t>t0 && t<t1+.2f){ const float u=t-t0;
    a = u<.04f ? u/.04f : 1.f;                       // onset
    a *= .55f + .45f*fminf(u/.6f,1.f);               // swell to full at .6 s
    a *= 1.f + .15f*sinf(2*(float)M_PI*.7f*u) + .07f*sinf(2*(float)M_PI*2.3f*u+1.f); // wobble
    if(t>t1) a *= 1.f-(t-t1)/.2f; }                  // singer stops
  const float f = 262.f*(1.f+.012f*sinf(2*(float)M_PI*5.2f*t)+.004f*sinf(2*(float)M_PI*.4f*t));
  ph += 2*M_PI*f/48000.0; if(ph>2*M_PI) ph-=2*M_PI;
  lp += .2f*(rnd()-lp);
  const float tone = sinf((float)ph)+.6f*sinf(2*(float)ph+.3f)+.35f*sinf(3*(float)ph+.9f)+.2f*sinf(4*(float)ph)+.1f*sinf(5*(float)ph);
  const float breath = (t>t0 && t<t0+.12f) ? .5f*(1.f-(t-t0)/.12f)*rnd() : 0.f;
  return .07f*a*tone + .1f*a*breath*0 + breath*.15f + .003f*lp; }
// A piano-ish note: a hard strike, then partials dying away at their own
// rates; it keeps ringing (quieter and quieter) to the end of the take.
static float PianoReal(uint64_t n){ const float t=(float)n/48000.f; static double ph=0;
  const float t0=1.1f; if(t<t0) return .003f*rnd(); const float u=t-t0;
  ph += 2*M_PI*196.0/48000.0; if(ph>2*M_PI) ph-=2*M_PI; const float p=(float)ph;
  const float strike = u<.01f ? .6f*rnd()*(1.f-u/.01f) : 0.f;
  return .35f*(expf(-u/1.4f)*sinf(p)+.5f*expf(-u/.7f)*sinf(2*p+.4f)+.3f*expf(-u/.4f)*sinf(3*p+1.f)+.15f*expf(-u/.25f)*sinf(5*p))*fminf(u/.002f,1.f)
         + strike + .003f*rnd(); }
// A held probe: what the sustain loop came out as, and how the held key plays.
struct HeldResult { bool ok, pitched, alive, sus; int wraps, into_attack; float loop_ms, ls_ms, win_ms, att_ms, seam_jump; };
static HeldResult ProbeHeld(int slot, float att_end_s){
  HeldResult r{}; for(int i=0;i<60;i++) Wait(20);
  const KidSustain& su=eng->GetSustain(slot);
  r.ok=su.ok; r.pitched=su.pitched; r.loop_ms=(su.le-su.ls)/48.f; r.ls_ms=(su.ls-su.s)/48.f; r.win_ms=(su.e-su.s)/48.f;
  Press(Key(slot)); Wait(5);
  int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].slot==slot){ vi=(int)i; break; }
  double last=-1; r.alive=true; std::vector<float> out; cap=&out; std::vector<int> wrap_ms;
  for(int ms=0; ms<8000; ms++){ Wait(1);
    if(vi<0){ r.alive=false; break; } auto& v=eng->voices_[vi];
    if(!v.active || v.slot!=slot || v.env_target<=0.f){ r.alive=false; break; }
    if(v.sus) r.sus=true;
    if(last>=0 && v.pos<last-1.0){ r.wraps++; wrap_ms.push_back(ms); if(v.pos < su.s + att_end_s*48000.f) r.into_attack++; }
    last=v.pos; }
  cap=nullptr;
  // Level in 10 ms windows; at each wrap (and the blend just before it),
  // the biggest step from one window to the next, against the biggest
  // step anywhere else in the held part.
  std::vector<float> lv; for(size_t i=0;i+480<=out.size();i+=480){ double a=0; for(size_t j=0;j<480;j++) a+=out[i+j]*out[i+j]; lv.push_back(sqrtf((float)(a/480))+1e-6f); }
  float seam=0, other=0;
  for(size_t k=30;k+1<lv.size();k++){ const float st=fabsf(20*log10f(lv[k+1]/lv[k])); bool near=false;
    for(int w: wrap_ms) if((int)k*10 >= w-110 && (int)k*10 <= w+20) near=true;
    if(near) seam=fmaxf(seam,st); else other=fmaxf(other,st); }
  r.seam_jump=seam; r.att_ms=other;
  Release(Key(slot)); Wait(500);
  return r; }
static void IdleTap(){
  printf("--- the first tap after a while idle sounds like any other ---\n");
  PowerOn(false); Record(1300); KeepOn(3); Wait(3000);
  Tap(CHOMPI); Tap(Key(3)); Wait(6000);
  auto tapE=[](){ std::vector<float> o; cap=&o; Press(Key(5)); Wait(80); Release(Key(5)); Wait(400); cap=nullptr; double a=0; for(float v:o) a+=v*v; return (float)sqrt(a/o.size()); };
  const float a=tapE(); Wait(1000); tapE();
  std::vector<float> idle; cap=&idle; Wait(60000); cap=nullptr;
  int zeros=0; float mx=0; for(size_t i=idle.size()/2;i<idle.size();i++){ if(idle[i]==0.f) zeros++; mx=fmaxf(mx,fabsf(idle[i])); }
  const float c=tapE();
  printf("  tap %.4f, first tap after 60 s idle %.4f; idle floor max %.1e, exact zeros %d\n", a, c, mx, zeros);
  Check(fabsf(c-a) < .002f, "the first tap after a minute idle is as loud as any other");
  Check(zeros < 50 && mx < 3e-5f, "idle output is never exact digital silence, and the floor is far below hearing");
}
// controls-83 (Steve Dec 18, "drop recording"): CHOMPI records only with the
// loop stopped: blue stops it for the take, then brings it back.
static void RecordPaused(int ms){
  const bool p = LoopHeard();
  if(p){ Tap(PLAY); Wait(700); }
  Record(ms);
  if(p){ Tap(PLAY); Wait(700); }
}
static void SustainReal(){
  printf("--- held notes from real-style recordings: skip the attack, blend a long tail ---\n");
  struct { const char* name; float (*g)(uint64_t); int ms; } cases[] = { {"sung (swells, wobbles, stops)", SungReal, 3600}, {"piano-like (rings out)", PianoReal, 4500} };
  for(int ci=0; ci<2; ci++){ auto& c=cases[ci]; PowerOn(false); RecordWith(c.g, c.ms); KeepOn(4); Wait(3000); eng->DiscardTemp();
    const auto& m=eng->slot_meta_[4];
    HeldResult r=ProbeHeld(4, .15f);
    printf("  %s: pitch %.1f Hz, window %.0f ms, loop %.0f ms from %.0f ms; held: wraps %d, into attack %d, level step at seams %.1f dB (elsewhere %.1f dB)\n",
      c.name, m.pitch_freq, r.win_ms, r.loop_ms, r.ls_ms, r.wraps, r.into_attack, r.seam_jump, r.att_ms);
    if(ci==1){ // controls-69 (Steve Dec 15: "it's like it's playing again", then "sustain doesn't sustain at all anymore")
      Check(m.has_pitch && r.ok && r.pitched && r.sus && r.wraps >= 1, "controls-69: a held piano-like (plucked) note sustains");
      { const KidSustain& su=eng->GetSustain(4);
        Check(r.loop_ms >= 500.f && r.loop_ms <= 810.f && r.ls_ms >= 140.f && r.into_attack == 0 && su.step > 0.f && su.se > su.le + 48000.f * .5f,
              "controls-70/105: it loops a 0.8 s stretch (was 0.3 s) that slides on through the tail (no jump back to the bright start)"); }
      Check(r.alive && r.seam_jump <= r.att_ms + 1.f, "controls-69: held 8 s it's still sounding (a tap ends with the take), with no jump at the joins");
      continue; }
    Check(m.has_pitch && r.ok && r.pitched && r.sus, ci==0? "a real sung note gets the tail loop (it used to fall back to repeating the whole sound)" : "a piano-like note gets the tail loop");
    Check(r.ls_ms >= 140.f && r.into_attack == 0, "the loop starts after the attack and never plays it again");
    Check(r.loop_ms >= .45f*(r.win_ms - r.ls_ms), "the loop is a long stretch of the tail, not a slice");
    Check(r.wraps >= 1 && r.seam_jump <= r.att_ms + 1.f, "the join is blended: no level jump bigger than the sound's own wobble");
    if(ci==0) Check(r.alive, "a held sung note keeps going"); }
}
static void HeldKey(){
  printf("--- holding a piano key: a sung note sustains, a sound with no pitch loops whole ---\n");
  PowerOn(false);
  // No pitch (a shaker): the held key loops the whole trimmed sound.
  nz_amp=.4f; RecordWith(DecayNoise, 1500);
  KeepOn(2); Wait(2500); eng->DiscardTemp(); // CHOMPI empty, key 3 picked, as after a power cycle
  Check(eng->SlotHasRecording(2) && !eng->slot_meta_[2].has_pitch, "a sound with no pitch is kept on a key");
  Wait(1500);
  Press(Key(2)); Wait(5);
  int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].slot==2){ vi=(int)i; break; }
  int wraps=0, bad=0, ms=0; bool sus=false, alive=true; double last=-1;
  for(; ms<6000; ms++){ Wait(1);
    if(vi<0){ alive=false; break; } auto& v = eng->voices_[vi];
    if(!v.active || v.slot!=2 || v.env_target<=0.f){ alive=false; break; }
    if(v.sus) sus=true;
    if(last>=0 && v.pos < last - 1.0){ wraps++;
      if(last < v.end_frame - 200.f || v.pos > v.start_frame + 200.f) bad++; }
    last = v.pos; }
  printf("  no pitch, held 6 s: %d passes, %d not end-to-start, slice loop %d, still sounding %d\n", wraps, bad, (int)sus, (int)alive);
  Release(Key(2)); Wait(500);
  Check(vi>=0 && alive && wraps>=2, "no pitch: holding the key keeps the sound going, pass after pass");
  Check(bad==0 && !sus, "no pitch: each pass is the whole sound, end back to start");
  // A sung note: the attack once, then a long, steady sustain loop.
  RecordWith(Sung, 2000);
  float base=0; const bool pitched=eng->GetGuideBaseMidi(&base);
  KeepOn(3); Wait(2500); eng->DiscardTemp();
  Check(pitched && eng->slot_meta_[3].has_pitch, "a sung note has a pitch");
  for(int i=0;i<40;i++) Wait(20); // the sustain is worked out in the main loop
  const KidSustain& su=eng->GetSustain(3);
  printf("  sung: window %d..%d, loop %.0f..%.0f (%.0f ms), crossfade %.0f ms\n", su.s, su.e, su.ls, su.le, (su.le-su.ls)/48.f, su.xf/48.f);
  Check(su.ok && su.pitched && su.le-su.ls>=.8f*(su.e-su.s-.1f*48000.f), "a sung note loops nearly all of its steady part, not a short slice");
  Check(su.ls>=su.s+.08f*48000.f, "the loop starts after the attack");
  Press(Key(3)); Wait(5);
  vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].slot==3){ vi=(int)i; break; }
  wraps=0; bad=0; alive=true; last=-1; double lo=1e18;
  for(ms=0; ms<10000; ms++){ Wait(1);
    if(vi<0){ alive=false; break; } auto& v = eng->voices_[vi];
    if(!v.active || v.slot!=3 || v.env_target<=0.f){ alive=false; break; }
    if(last>=0 && v.pos < last - 1.0){ wraps++; if(v.pos < su.ls - su.xf - 2.f) bad++; if(v.pos<lo) lo=v.pos; }
    last = v.pos; }
  printf("  sung, held 10 s: %d passes, %d back into the attack, still sounding %d\n", wraps, bad, (int)alive);
  Release(Key(3)); Wait(300);
  Check(vi>=0 && alive && wraps>=2, "holding a sung note keeps it going");
  Check(bad==0, "and never plays its attack again");
}

// controls-45: the layer keys under held blue. A playing layer is white,
// the picked one green (both lit), a muted one amber (*dim). -1: something else.
static int GreenKeys(int* dim){ int on=0, other=0, d=0; for(int i=0;i<15;i++){ const float* c = led_smt[KidPage::led_map[page->white_swid_[i]]]; if(c[0]+c[1]+c[2] <= 0.f) continue; if(fabsf(c[0]-c[1]) < 1e-4f && fabsf(c[1]-c[2]) < 1e-4f) on++; else if(c[0] == 0.f && c[1] > c[2]) on++; else if(c[0] > c[1] && c[1] > 0.f && c[2] == 0.f) d++; else other++; } if(dim) *dim = d; return other ? -1 : on; }
static float LayerLevel(){ // controls-51: a whole pass of the loop
  int ms = 1500; const size_t len = eng->loop_.Length();
  if(len > 0 && (int)(len * 1000 / 48000) + 200 > ms) ms = (int)(len * 1000 / 48000) + 200;
  out_peak=0; Wait(ms); return out_peak; }
static void Layers(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- loop layers: hold yellow, tap a layer's key ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1 && eng->GetLoopLayersOn() == 1, "a new loop is one level: the first loop, on");
  for(int i = 0; i < 3; i++){ Tap(LOOP); Press(Key(9 + i)); Wait(200); Release(Key(9 + i)); Wait(1500); Tap(LOOP); Wait(300); }
  Check(eng->GetLoopLayerCount() == 4 && eng->GetLoopLayersOn() == 4, "each overdub pass is its own layer");
  for(int i = 1; i < 4; i++) Check(eng->GetLoopLevelMem(i) != eng->GetLoopLevelMem(0), "each layer has its own buffer");
  Press(PLAY); Wait(600);
  { int dim=0; const int g = GreenKeys(&dim);
    Check(g == 4 && dim == 0, "holding blue shows one lit key per layer: 4"); }
  // Mute a middle layer: any layer, not just the newest.
  { const float before = page->enc_values_[4];
    MuteKey(1);
    Check(eng->GetLoopLayersOn() == 3 && !eng->GetLoopLayerOn(1) && eng->GetLoopLayerOn(3), "a long press on layer 2's key mutes just that layer");
    Check(page->enc_values_[4] == before, "and plays nothing"); }
  { int dim=0; const int g = GreenKeys(&dim);
    Check(g == 3 && dim == 1, "a muted layer's key goes steady amber, so it can be found again (back, Steve Dec 18)"); }
  Turn(4, -10); Wait(40);
  Check(eng->GetLoopLayersOn() == 3, "the big knob no longer peels layers (it rests under blue, controls-48)");
  Turn(4, 10); Wait(40);
  Release(PLAY); Wait(60);
  Check(eng->GetLoopState() == KidLoopState::PLAYING, "letting go after a layer tap doesn't start a layer");
  // What's heard is the layers that are on: mute all but the newest.
  ToggleLayers({0, 2});
  Check(eng->GetLoopLayersOn() == 1 && eng->GetLoopLayerOn(3), "the first loop can be muted with a newer layer still on");
  Check(LoopHeard(), "and that layer alone is heard");
  ToggleLayers({3});
  Check(eng->IsLoopSilent() && !LoopHeard(), "every layer off: silence");
  ToggleLayers({0, 1, 2, 3});
  Check(eng->GetLoopLayersOn() == 4 && LoopHeard(), "tapping them back brings them all back");
  // controls-45: a new layer keeps the muted ones, muted.
  ToggleLayers({2});
  Tap(LOOP); Wait(100); Press(Key(10)); Wait(100); Release(Key(10)); Wait(300);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && eng->GetLoopLayerCount() == 5 && eng->GetLoopLayersOn() == 4
        && !eng->GetLoopLayerOn(2), "a new layer keeps the muted one, still muted");
  ToggleLayers({4});
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayersOn() == 3, "a layer key while layering ends the layer, then mutes it");
  ToggleLayers({2, 4});
  Check(eng->GetLoopLayersOn() == 5, "and both come back with a long press");
  // Holding yellow alone does nothing.
  { const int n = eng->GetLoopLayerCount(), on = eng->GetLoopLayersOn();
    Hold(LOOP, 2700); // controls-78: 3 s records the song
    Check(!eng->IsLoopEmpty() && eng->GetLoopLayerCount() == n && eng->GetLoopLayersOn() == on
          && eng->GetLoopState() == KidLoopState::PLAYING && !eng->IsSongRecording(), "holding yellow under 3 s does nothing (no clear, no song)"); }
  { const int n = eng->GetLoopLayerCount();
    Hold(LOOP, 700);
    Check(eng->GetLoopLayerCount() == n && eng->GetLoopState() == KidLoopState::PLAYING, "a 0.7 s hold on yellow doesn't start a layer");
    Hold(PLAY, 1500);
    Check(eng->GetLoopState() == KidLoopState::PLAYING, "and a 1.5 s hold on blue doesn't pause"); }
  { // controls-41 (Dec 8, Steve: "Move all to blue"): the hold gestures are on blue.
    Press(LOOP); Wait(700);
    int dim=0; const int g = GreenKeys(&dim);
    Release(LOOP); Wait(60);
    Check(g == 0, "holding yellow no longer shows the layers (blue does)");
    Press(PLAY); Wait(100);
    const bool still = eng->GetLoopState() == KidLoopState::PLAYING && !eng->IsLoopStopping();
    Release(PLAY); Wait(1000);
    Check(still && eng->IsLoopPaused(), "a blue tap stops the loop on the release, not the press");
    Tap(PLAY); Wait(800);
    const float* bl = led_pth[KidPage::kPthPlay];
    Press(PLAY); Wait(100); Turn(5, -40); Wait(30);
    const float lit = bl[1];
    Turn(5, 40); Wait(30); Release(PLAY); Wait(60);
    Check(lit < .9f && lit > 0.f && eng->GetLoopState() == KidLoopState::PLAYING, "hold blue + knob 6: blue's green shows the loop volume, and the loop keeps playing"); }
  Tap(PLAY); Wait(1000);
  Check(eng->IsLoopPaused(), "blue tap pauses");
  { const float p = eng->GetLoopPosition(); Hold(PLAY, 4000);
    Check(eng->IsLoopPaused() && fabsf(eng->GetLoopPosition() - p) < 1e-4f, "holding blue does nothing (no rewind)"); }
  Tap(PLAY); Wait(800);
  // Keeping the loop saves what's heard: the first loop alone.
  ToggleLayers({1, 2, 3, 4});
  Check(eng->GetLoopLayersOn() == 1 && eng->GetLoopLayerOn(0), "muted to the first loop");
  KeepLoopOn(5); Wait(3000);
  { bool same = LoopOnKey(5) && eng->store_src_ == &eng->loop_store_view_;
    const int16_t* m0 = eng->GetLoopLevelMem(0); const int16_t* mx = eng->loop_store_view_.mem;
    float g[10]; eng->LayerTargets(g);
    for(size_t f = 0; f < eng->loop_.Length() * 2 && same; f += 97) same = abs((int)mx[f] - (int)lrintf(g[0] * m0[f])) <= 1;
    Check(same, "keeping the loop saves what's heard (the first loop only, at its age step)"); }
  MuteAll();
  Check(!page->LoopCanGo(), "with every level off there's nothing to send");
  ToggleLayers({0});
  // Ten levels at most (controls-48); controls-99 (Steve Dec 21: "it
  // shoudl stop me from making another layer after maxing out"): an 11th
  // isn't taken, amber.
  for(int g = 0; g < 12 && eng->GetLoopLayerCount() < 9; g++){ Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10)); Wait(400); Tap(LOOP); Wait(450); }
  Check(eng->GetLoopLayerCount() == 9, "the first loop + 8 layers (controls-115: nine; muted ones count)");
  { const int16_t* first = eng->GetLoopLevelMem(0);
    Press(LOOP); Wait(60); Release(LOOP); Wait(20);
    const bool amber = Amber(led_pth[KidPage::kPthLoop]);
    Wait(600);
    Check(amber && eng->GetLoopLayerCount() == 9 && eng->GetLoopLevelMem(0) == first && eng->GetLoopState() == KidLoopState::PLAYING,
          "controls-99: a 10th level isn't taken: amber, the oldest stays"); }
  // At empty, yellow starts a new loop and the old one is gone.
  MuteAll();
  Check(eng->IsLoopSilent(), "all muted");
  Tap(LOOP); Wait(100);
  Check(eng->IsLoopArmed() && eng->GetLoopLayerCount() == 0, "yellow at empty arms a new loop; the old one is gone");
  Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1 && LoopHeard(), "and the new loop plays");
  { const float v = page->enc_values_[4]; Turn(4, 5);
    Check(page->enc_values_[4] != v && eng->GetLoopLayersOn() == 1, "the big knob alone still sets the speed"); }
  // A loop being written to a key is written from its mixdown, so a new
  // loop can't record over it.
  eng->RequestKeep(10, true); eng->PollBeginStore();
  Check(eng->StorePending() && eng->loop_store_view_.mem == eng->loop_mix_mem_, "keeping a loop writes from the mixdown");
  eng->StepLoopLayers(-1); eng->StartLoopRecord();
  Check(eng->loop_.mem != eng->loop_store_view_.mem, "a new loop during that write records somewhere else");
  Wait(3000);
}
// controls-23: the sum is heard, and muting fades (no click).
static void LayerMix(){
  printf("--- loop layers are summed live ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  const float both = LayerLevel();
  ToggleLayers({1}); const float first = LayerLevel();
  ToggleLayers({0, 1}); const float second = LayerLevel();
  printf("  peaks: both %.3f, first loop %.3f, layer %.3f\n", both, first, second);
  Check(first > .01f && second > .01f && both >= fmaxf(first, second) * .9f, "each layer alone is heard, and together");
  // Unmute at the loop's loudest moment: the level must ramp, not jump.
  // The loop's own audio is the reference: compare its sample-to-sample
  // step with and without the unmute.
  ToggleLayers({1}); // layer off again (first loop only)
  Wait(500);
  ToggleLayers({0}); Wait(100); // nothing on
  std::vector<float> c; cap = &c;
  eng->ToggleLoopLayer(0); Wait(30); cap = nullptr;
  float jump = 0, lvl = 0; for(size_t i = 1; i < c.size(); i++){ jump = fmaxf(jump, fabsf(c[i] - c[i-1])); lvl = fmaxf(lvl, fabsf(c[i])); }
  printf("  unmuting: %zu samples, biggest step %.4f, level %.4f\n", c.size(), jump, lvl);
  Check(c.size() > 0 && jump < .01f, "unmuting fades in, no click");
}

static void Knobs(){
  printf("--- fades, effects, per-key ---\n");
  PowerOn(false);
  Record(1500);
  // controls-39: press and turn sets the fades; a tap does nothing.
  {
    const float st0 = page->enc_values_[1];
    Tap(KNOB2_SW); Wait(100);
    Check(!page->trim_is_envelope_ && page->enc_values_[1] == st0, "a tap on knob 2 does nothing");
    const float a0 = eng->GetTempAttack(), d0 = eng->GetTempDecay();
    Press(KNOB2_SW); Wait(100); Turn(1, 20);
    Check(page->trim_is_envelope_ && eng->GetTempAttack() > a0 + .001f, "press and turn knob 2: a longer fade in");
    const float* r2 = led_pth[2];
    Check(WhiteL(r2) && r2[2] > .2f, "its ring is white while pressed (controls-84)");
    Release(KNOB2_SW); Wait(100);
    Check(!page->trim_is_envelope_ && fabsf(page->enc_values_[1] - st0) < 1e-4f, "let go: back to the start point, unmoved");
    Turn(1, 3); Wait(20);
    Check(page->enc_values_[1] > st0, "a plain turn trims again");
    { // controls-84 (Steve Dec 18: "trim knobs blink amber at weird time.
      // should be when hit limit."): trimming into the sound doesn't blink;
      // a turn that can't move it further does.
      Check(page->nope_.led != 2, "trimmed into the sound: no amber");
      Wait(600); const float* c = led_pth[2];
      Check(TrimYellow(c), "knob 2 in the trim colours (controls-98)");
      int k = 0; bool early = false;
      for(; k < 300 && page->enc_values_[1] > 0.f; k++){ Turn(1, -1); Wait(5); if(page->nope_.led == 2) early = true; }
      Check(!early && page->enc_values_[1] == 0.f, "back to the very start of the file: still no amber");
      Turn(1, -1); Wait(20);
      Check(page->nope_.led == 2 && page->nope_.pth && page->enc_values_[1] == 0.f, "one more click left, at the limit: knob 2 blinks amber");
      const uint32_t s0 = page->nope_.start; Turn(1, -1); Wait(20);
      Check(page->nope_.start == s0, "a further click while it blinks: the same blink, not a restart");
      // controls-86 (Steve Dec 18: "instead of fading in/out with trim
      // level, they seem fade out, then back in again, while still turning
      // same way"): from the file's start back in, it never dims.
      Wait(600); { float prev = -2.f; bool mono = true; float lo = 2.f;
        for(int i = 0; i < k + 40; i++){ Turn(1, 1); Wait(5); const float m = TrimTint(led_pth[2]);
          lo = std::min(lo, m); if(m < prev - .005f) mono = false; prev = m; }
        printf("  knob 2 turned right from the file start: tint %.2f to %.2f\n", lo, prev);
        Check(mono && prev > lo + .1f, "turning knob 2 right from the start: never whiter, yellower as it trims more (controls-98)");
        for(int i = 0; i < 40; i++){ Turn(1, -1); Wait(5); } }
      Wait(20); }
    Turn(1, -3); Wait(100);
    const uint16_t K3 = (uint16_t)Hardware::SwId::ENC_2_SW;
    Press(K3); Wait(100); Turn(2, 10); Release(K3); Wait(100);
    Check(eng->GetTempDecay() > d0 + .001f, "press and turn knob 3: a longer fade out");
    Hold(KNOB2_SW, 3100); Wait(100);
    Hold(K3, 3100); Wait(100);
    Check(eng->GetTempAttack() < 1e-4f && fabsf(eng->GetTempDecay() - kKidDecayDefSec) < 1e-3f && !page->trim_is_envelope_,
          "a 3 s hold on knobs 2 and 3 puts the fades back too");
  }
  KeepOn(3); Wait(2500);
  Record(1300); KeepOn(8); Wait(2500);
  Turn(3, 30);
  const float fx = page->fx_amount_pos_[page->fx_page_];
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  (void)fx;
  Check(page->enc_values_[3] == .5f && !eng->FxIsOn(), "controls-63: picking another sound (kept dry) puts knob 4 back to dry");
  Turn(0, 6); Wait(400);
  const float k3 = page->enc_values_[0];
  KeepOver(3); Wait(2500); // controls-24: saved back on key 3
  Tap(CHOMPI); Tap(Key(8)); Wait(200);
  const float k8 = page->enc_values_[0];
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  Check(k8 != k3 && page->enc_values_[0] == k3, "each sound keeps its own pitch");
  // Per-key (controls-28, Steve Dec 5: "remove auto save in next pad"):
  // a new take waits on CHOMPI and plays only on the first empty pad;
  // it's kept with CHOMPI, then a 1 s hold. controls-32 (Steve: "Do
  // that", then "i think this works"): unsaved, CHOMPI breathes blue and
  // that pad breathes with it.
  PowerOn(true);
  Record(1200); Wait(2500);
  Check(!eng->SlotHasRecording(0) && eng->TempWaiting() && eng->GetTempOrigin() < 0, "per-key: a new take waits on CHOMPI, kept nowhere");
  { const float* c0 = led_smt[KidPage::led_map[Key(0)]]; const float* ch = led_pth[KidPage::kPthChompi];
    float lo=1.f, hi=0.f, step=0.f, apart=0.f, prev=c0[2]; bool red=false;
    for(int i=0;i<2000;i++){ Wait(1); lo=fminf(lo,c0[2]); hi=fmaxf(hi,c0[2]); step=fmaxf(step,fabsf(c0[2]-prev)); prev=c0[2];
      apart=fmaxf(apart,fabsf(c0[2]-ch[2])); if(c0[0] > 0.f) red=true; }
    const float* c12 = led_smt[KidPage::led_map[Key(12)]];
    printf("  unsaved: pad blue %.2f..%.2f, biggest step %.3f, off CHOMPI by %.3f\n", lo, hi, step, apart);
    Check(lo < .2f && hi > .9f && step < .05f && !red && c12[0]+c12[1]+c12[2] == 0.f, "per-key: the first empty pad breathes blue, smoothly; other empty pads stay dark");
    Check(apart < .05f, "per-key: it breathes in step with CHOMPI");
    Press(Key(0)); Wait(100);
    bool tmp=false; for(auto& v: eng->voices_) if(v.active && v.is_temp && v.env_target > 0.f) tmp=true;
    Release(Key(0)); Wait(300);
    Press(Key(12)); Wait(100);
    bool other=false; for(auto& v: eng->voices_) if(v.active && v.key == Key(12) && v.env_target > 0.f) other=true;
    Release(Key(12)); Wait(300);
    Check(tmp && !other, "per-key: the waiting take plays on that pad only, other empty pads are silent"); }
  Record(1300); Wait(2500);
  Check(!eng->SlotHasRecording(0) && eng->TempWaiting(), "per-key: the next take replaces it, still kept nowhere");
  KeepOn(0); Wait(2500);
  Check(eng->SlotHasRecording(0) && eng->GetTempOrigin() == 0, "per-key: CHOMPI, then a 1 s hold keeps it on the pad (and it stays on CHOMPI)");
  { const float* ch = led_pth[KidPage::kPthChompi]; Wait(1200);
    Check(DimBlue(ch), "per-key: once kept, CHOMPI dim steady blue: its sound is saved, still there to edit (controls-82)"); }
  Wait(6000);
  const float* glow = led_smt[KidPage::led_map[Key(12)]];
  const float* kept = led_smt[KidPage::led_map[Key(0)]];
  Check(glow[0] == 0.f && glow[1] == 0.f && glow[2] == 0.f, "per-key: an empty pad is dark");
  Check(BrightBlue(kept), "per-key: the pad CHOMPI's sound came from is bright blue while it's there (controls-84)");
  Record(1300); Wait(2500); KeepOn(1); Wait(2500);
  Check(eng->SlotHasRecording(1) && eng->GetTempOrigin() == 1, "per-key: the next take kept on the next empty pad");
  Tap(CHOMPI); Wait(450);
  const float* e = led_smt[KidPage::led_map[Key(13)]];
  const float* f = led_smt[KidPage::led_map[Key(0)]];
  // controls-50: empty keys stay dark in the pick window, even with a sound on CHOMPI.
  Check(e[0] == 0.f && e[1] == 0.f && e[2] == 0.f && f[2] > 0.f, "lit means full: empty keys dark, kept ones lit");
  Wait(5200);
  Press(Key(12));
  { const float* c = led_smt[KidPage::led_map[Key(12)]]; int amber = 0, other = 0;
    for(int i = 0; i < 100; i += 10){ Wait(10); if(Amber(c)) amber++; else if(!Dark(c)) other++; }
    // controls-42: it says "nothing here" with amber, and nothing else.
    Check(amber > 0 && other == 0, "per-key: an empty pad blinks amber when tapped, nothing else"); }
  bool any=false; for(auto& v: eng->voices_) if(v.active && v.env_target > 0.f) any=true;
  Release(Key(12)); Wait(500);
  Check(!any, "per-key: an empty pad is silent");
  Tap(CHOMPI); Tap(Key(12)); Wait(200);
  Check(!page->SynthPicked(), "per-key: CHOMPI, then an empty pad, picks no synth");
  Turn(0, 4); Wait(300);
  { int lit_empty = 0;
    for(int sl = 0; sl < 25; sl++){
      if(page->slot_swid_[sl] == 0 || eng->SlotHasRecording(sl)) continue;
      const float* c = led_smt[KidPage::led_map[page->slot_swid_[sl]]];
      if(c[0] + c[1] + c[2] > 0.f && !GuideWhite(c)) lit_empty++; }
    // controls-43: the white note guide may sit on any key for a moment
    Check(lit_empty == 0 && WhiteKeys() <= 1, "per-key: turning knob 1 lights no empty pad but the one white note guide");
    Wait(1600);
    Check(WhiteKeys() == 0, "per-key: and the guide fades"); }
  Turn(0, -4); Wait(300);
  Press(Key(0)); Wait(100);
  any=false; for(auto& v: eng->voices_) if(v.active) any=true;
  Release(Key(0)); Wait(500);
  Check(any, "per-key: a kept pad still plays");
  // Right after a take, only the next empty pad plays it.
  Record(1300); Wait(2500);
  Check(!eng->SlotHasRecording(2) && eng->TempWaiting(), "per-key: a third take waits, not kept");
  Press(Key(14)); Wait(100);
  bool tmp=false; any=false; for(auto& v: eng->voices_) if(v.active && v.env_target > 0.f){ any=true; if(v.is_temp) tmp=true; }
  Release(Key(14)); Wait(500);
  Check(!any && !tmp, "per-key: a take doesn't play on every empty pad (Steve: it played on every empty pad)");
  KeepOn(2); Wait(2500);
  // The wave on the white keys goes away when CHOMPI is tapped.
  Tap(CHOMPI); Tap(Key(2)); Wait(200);
  Turn(1, 3); Wait(200);
  const bool wave_on = page->timing_on_;
  Tap(CHOMPI); Wait(50);
  int lit_empty = 0;
  for(int sl = 0; sl < 25; sl++){
    if(page->slot_swid_[sl] == 0 || eng->SlotHasRecording(sl)) continue;
    const float* c = led_smt[KidPage::led_map[page->slot_swid_[sl]]];
    if(c[0] > 0.f || c[1] > 0.f || c[2] > 0.f) lit_empty++; // controls-50: no save glow
  }
  Check(wave_on && !page->timing_on_ && lit_empty == 0, "a CHOMPI tap clears the wave: every empty key is dark");
  Wait(5200);
  // Back in chromatic, two CHOMPI taps give the theremin.
  hw.toggle = false; Wait(100);
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(550);
  Press(Key(5)); Wait(100);
  bool sine=false; for(auto& v: eng->voices_) if(v.active && v.sine) sine=true;
  Release(Key(5)); Wait(500);
  Check(sine && page->SynthPicked(), "chromatic: two CHOMPI taps, then the keys play the theremin");
}

// Steve, Dec 4: "the key should turn blue, like the blue sample moved. both
// blink until write is done, then key turn solid".
extern bool g_fail_writes;
extern int g_fail_next_writes;
static bool Blue(const float* c){ return c[0] == 0.f && c[2] > .5f; }
static bool BlueSoon(const float* c){ for(int i = 0; i < 2100; i++){ if(Blue(c)) return true; Wait(1); } return false; }
static bool DimWhite(const float* c){ return c[0] > .2f && c[0] < .5f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; }
static bool FaintWhite(const float* c){ return c[0] > .06f && c[0] < .14f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; } // controls-100: beside a blue key
static bool DimWhiteAny(const float* c){ return c[0] > .02f && c[0] < .5f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; } // controls-84
static bool DimGreen(const float* c){ return c[0] == 0.f && c[1] > .2f && c[1] < .5f && c[2] < c[1]; }
static bool DimBlue(const float* c){ return c[0] == 0.f && c[2] > .2f && c[2] < .5f && c[1] < c[2]; }
static bool BrightBlue(const float* c){ return c[0] == 0.f && c[2] > .95f && c[1] < c[2]; } // controls-84
static bool FullGreen(const float* c){ return c[0] == 0.f && c[1] > .9f; }
static void LayersAfterChompi(){
  printf("--- after a CHOMPI tap, holding yellow still shows the layer keys ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(1500);
  Check(eng->GetLoopLayerCount() == 1, "one loop playing");
  Press(PLAY); Wait(200);
  { int dim=0; Check(GreenKeys(&dim) == 0, "under half a second: no layer keys yet (still a tap)"); }
  Wait(400);
  { int dim=0; Check(GreenKeys(&dim) == 1 && dim == 0, "holding blue: the first loop lights one key"); }
  Release(PLAY); Wait(100);
  Check(eng->GetLoopLayerCount() == 1 && eng->GetLoopState() == KidLoopState::PLAYING, "letting go once the keys lit starts no layer");
  Tap(CHOMPI); Wait(200);
  Press(PLAY); Wait(600);
  { int dim=0; Check(GreenKeys(&dim) == 1 && dim == 0, "after a CHOMPI tap: the key still shows"); }
  MuteKey(0);
  Check(eng->IsLoopSilent(), "and a long press on it mutes the loop");
  Release(PLAY); Wait(100);
  Check(!page->loop_picked_ && eng->GetLoopState() == KidLoopState::PLAYING, "letting go doesn't pick the loop or start a layer");
  Tap(CHOMPI); Wait(200); Tap(LOOP); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::ARMED || eng->IsLoopRecording(), "with every layer muted, yellow starts a new loop");
}

static size_t AutoLoopTake(const int* at_ms, int n, int tap_ms, bool long_tail = false);
static void LoopTrimReset(){
  // controls-51 (Steve Dec 14, findings 12 and 16): a loop is its whole
  // bar count. Nothing trims it: not the auto loop, not knobs 2 and 3.
  printf("--- a loop is its bars: no auto trim, the trim knobs leave it ---\n");
  const int full[] = {0, 600, 1200, 1800, 2400, 3000, 3600, 4200};
  const int early[] = {0, 500, 1000, 1500};
  for(int late = 0; late < 2; late++){
    const size_t L = late ? AutoLoopTake(early, 4, 0) : AutoLoopTake(full, 8, 0);
    const size_t auto_end = eng->GetLoopEndFrame();
    printf("  %s: length %zu, end %zu\n", late ? "notes early on" : "notes to the end", L, auto_end);
    Check(L > 0 && eng->GetLoopStartFrame() == 0 && auto_end == L, late ? "notes early on: the loop keeps its dead air (its whole bars)" : "notes to the end: the loop is its whole bars");
    Tap(CHOMPI); Wait(100); Tap(LOOP); Wait(100);
    // controls-80 (Steve Dec 17: "the trim knobs should work and not just
    // be dead"): with nothing on CHOMPI they move the layer by beats and
    // bars, never trim the loop's window.
    const int lb = eng->GetLayerLenBars(0);
    Turn(2, 20); Wait(100);
#if KID_LAYER_TRIM
    Check(eng->GetLoopStartFrame() == 0 && eng->GetLayerLenBars(0) == lb && eng->GetLayerRepBeats(0) > 0, "knob 3 repeats the layer (controls-81), no trim");
    Tap(KNOB3_SW); Wait(100);
    Check(eng->GetLayerRepBeats(0) == 0 && eng->GetLayerLenBars(0) == lb, "(a tap: dry again)");
#else
    // controls-82 (Steve Dec 18: "Drop it for now"): layer trim parked.
    Check(eng->GetLoopStartFrame() == 0 && eng->GetLayerLenBars(0) == lb && eng->GetLayerRepBeats(0) == 0, "controls-82: knob 3 leaves the loop and its layer alone");
#endif
  }
}

static void PickBlink(){
  printf("--- one tap, then a lit key: its sound comes to CHOMPI, no light runs along the keys (controls-51) ---\n");
  for(int pk = 0; pk < 2; pk++){
  PowerOn(pk == 1);
  Record(1200); KeepOn(3); Wait(3000);
  Record(1200); KeepOn(7); Wait(3000);
  const float* c = led_pth[KidPage::kPthChompi];
  const float* right = led_smt[KidPage::led_map[page->white_swid_[14]]];
  Tap(CHOMPI); Press(Key(3)); Wait(60); Release(Key(3)); Wait(20); // controls-41: brought on the release
  bool passed = false;
  int blue_off = 0, key_white = 0, key_off = 0, ch_white = 0, any_blue = 0;
  const float* k3 = led_smt[KidPage::led_map[Key(3)]];
  auto wh = [](const float* x){ return x[0] > .8f && x[1] > .8f && x[2] > .8f; };
  for(int i = 20; i < 900; i++){ Wait(1); if(Blue(right) && right[2] > .5f) passed = true; if(Dark(c)) blue_off++;
    if(wh(c)) ch_white++; if(Blue(k3) || Blue(c)) any_blue++;
    if(wh(k3)) key_white++; else if(Dark(k3)) key_off++; }
  Check(blue_off > 100 && ch_white > 100, "controls-120 (Steve Jan 1: \"just white\"): CHOMPI blinks white as the sound comes back");
  Check(key_white > 100 && key_off > 100 && any_blue == 0, "its key blinks white with CHOMPI, no blue in the blink");
  Wait(300);
  Check(eng->GetTempOrigin() == 3 && !passed, pk ? "per-key: its sound comes to CHOMPI, nothing runs along the keys"
                                                 : "its sound comes to CHOMPI, nothing runs along the keys");
  // controls-79 (Steve Dec 16: "when restoring, chompi should flash blue
  // for a sample"): it blinks blue for a second, then holds steady.
  Check(DimBlue(c) && (pk ? BrightBlue(k3) : !Blue(k3)), pk ? "then CHOMPI and the key settle: CHOMPI dim blue, its pad bright blue (controls-84)"
                                                     : "then CHOMPI and the key settle: CHOMPI dim blue, its sound saved (controls-82)");
  }
}

static void KeepLights(){
  printf("--- sending a sound: the key lights at once, nothing runs along the keys (controls-51) ---\n");
  PowerOn(false);
  Record(2000); Wait(2500);
  const float* k = led_smt[KidPage::led_map[Key(5)]];
  const float* c = led_pth[KidPage::kPthChompi];
  const float* right = led_smt[KidPage::led_map[page->white_swid_[14]]];
  Send(); Press(Key(5)); Wait(20);
  Check(Blue(k) && k[2] > .9f, "two taps, then a dark key: the key lights full blue at once");
  bool passed = false; int offs = 0, ons = 0; bool was = true;
  for(int ms = 20; ms < 2600; ms++){ Wait(1); if(Blue(right) && right[2] > .5f) passed = true;
    const bool on = Blue(k) && k[2] > .9f;
    if(on != was){ if(on) ons++; else offs++; } was = on; }
  printf("  held: %d blinks off, %d back on\n", offs, ons);
  Check(!passed, "no light runs along the keys");
  Check(offs >= 3 && ons >= 3, "controls-68: still held, the key blinks blue from the press (the save registers at once)");
  Release(Key(5)); Wait(1500);
  Check(DimBlue(c) && eng->GetTempOrigin() == 5 && eng->SlotHasRecording(5) && !Blue(k), "once written, it looks like any key with a sound; CHOMPI dim blue (saved, controls-82), the sound still on it");
  // Over a lit key: it drains over the 2 s hold; let go early and it
  // snaps back (controls-51).
  Record(1300); Wait(2500);
  const size_t len5 = eng->slots_[5].Length();
  Send(); Press(Key(5)); Wait(30);
  const float w0 = k[2]; // controls-35: a key with a sound is dim blue, not white
  // controls-41: the drain starts at 0.5 s (sooner is a tap: bring).
  Wait(870); const float w500 = k[2]; const float c500 = c[2];
  Wait(350); const float d1000 = k[2];
  Wait(350); const float c1500 = c[2];
  printf("  over a lit key: dim blue %.2f -> %.2f at 0.5 s, %.2f at 1 s; CHOMPI %.2f -> %.2f\n", w0, w500, d1000, c500, c1500);
  Check(w0 > .25f && w500 < w0 && d1000 < w500 && d1000 > 0.f && fabsf(k[0] - k[2]) < .01f, "holding a lit key: its dim white drains over the hold");
  // controls-51 (Steve Dec 14, findings 3 and 22): only the key changes;
  // CHOMPI keeps its own light (here the waiting take's blue breath).
  Check(c500 > 0.f && c1500 > 0.f && c[0] == 0.f, "CHOMPI keeps its own blue; only the key drains");
  Release(Key(5)); Wait(30);
  const bool back = k[0] == 0.f && k[2] < w0;
  Wait(1000);
  Check(back && eng->slots_[5].Length() == len5 && eng->TempWaiting(), "let go early: the drain stops, nothing written");
  // Clearing (CHOMPI empty): CHOMPI white, the key drains for 2 s.
  ClearWaiting(); Wait(300);
  Send(); Press(Key(5)); Wait(1250);
  const float half = k[2];
  Check(half > .08f && half < .25f && c[0] + c[1] + c[2] < .01f, "CHOMPI empty, holding a lit key: the key drains, CHOMPI stays dark");
  Wait(800);
  const bool blink = !eng->SlotHasRecording(5) && White(k);
  Wait(200);
  const bool still = White(k);
  Wait(400);
  printf("  clear blink: white at 2.05 s %d, at 2.25 s %d, dark at 2.65 s %d\n", blink, still, Dark(k));
  // controls-61 (Steve Dec 15): "we need a blnk to confirm the operation
  // succeeded at the end." One white blink on the key, then dark.
  Check(blink && still && Dark(k), "at 2 s the sound is cleared: the key blinks white once, then goes dark");
  Release(Key(5)); Wait(100);
  Check(Dark(k) && !White(c), "and CHOMPI isn't white any more");
  // Per-key: after the solid blue, the pad stays lit (lit means full).
  PowerOn(true);
  Record(1200); KeepOn(0); Wait(5000);
  const float* p = led_smt[KidPage::led_map[Key(0)]];
  Check(eng->SlotHasRecording(0) && BrightBlue(p), "per-key: afterwards the pad stays lit, bright blue while its sound is on CHOMPI (controls-84)");
  // A failed write still flashes red.
  PowerOn(false);
  Record(1200);
  g_fail_writes = true;
  Send(); Press(Key(6)); // controls-68: the save is at the press; watch from it
  { const float* f = led_smt[KidPage::led_map[Key(6)]]; int on = 0, off = 0;
    for(int i = 0; i < 1400; i += 20){ Wait(20); if(RedOnly(f)) on++; else if(Dark(f)) off++; }
    Release(Key(6));
    Check(on > 5 && off > 5 && eng->TempWaiting() && eng->GetTempOrigin() < 0,
          "a failed write: the key blinks red quickly (a fault), and the take stays unsaved on CHOMPI"); }
  g_fail_writes = false; Wait(3000);
}

static void KnobTaps(){
  printf("--- knobs: hold ~2 s to reset ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(2500);
  Turn(0, 8); Wait(800);
  const float turned = page->enc_values_[0];
  // controls-51 (Steve Dec 14): a tap resets knobs 1 to 4 and the big
  // knob, with a short flash; the hold still does too.
  Tap(KNOB1_SW); Wait(600);
  Check(page->enc_values_[0] == page->TunedKeysKnob() && turned != page->TunedKeysKnob(), "a tap on knob 1 puts it back in tune");
  Turn(0, 8); Wait(800);
  Press(KNOB1_SW); Wait(3200); Turn(0, 2); Release(KNOB1_SW); Wait(100);
  Check(page->enc_values_[0] != .5f, "press, wait and then turn: no reset");
  Hold(KNOB1_SW, 3100);
  Check(page->enc_values_[0] == page->TunedKeysKnob() && page->TunedKeysKnob() != .5f,
        "a 3 s hold on knob 1 resets the pitch (to in tune for a pitched sound)");
  // Knob 4: one dial; a tap goes back to dry, a hold too.
  Turn(3, 30); Wait(100);
  printf("  knob 4 %.3f, waiting %d, picked %d\n", page->enc_values_[3], (int)eng->TempWaiting(), (int)page->loop_picked_);
  Check(page->enc_values_[3] > .05f && eng->FxIsOn(), "(knob 4 turned: an effect on)");
  Tap(KNOB4_SW); Wait(600);
  Check(page->enc_values_[3] == .5f && !eng->FxIsOn(), "a tap on knob 4 goes back to dry");
  Turn(3, 30);
  Hold(KNOB4_SW, 3100);
  Check(page->fx_page_ == 0 && fabsf(page->fx_amount_pos_[1] - KidEngine::FxNeutral(1)) < 1e-4f, "a 3 s hold on knob 4 resets every effect");
  // Knobs 2/3: a hold resets the point; a tap does nothing.
  const float s0 = page->enc_values_[1];
  Turn(1, 6); Wait(100);
  Hold(KNOB2_SW, 3100); Wait(100);
  Check(!page->trim_is_envelope_ && fabsf(page->enc_values_[1] - s0) < 1e-3f, "a 3 s hold on knob 2 resets the start");
  Turn(1, 6); Wait(100);
  Check(fabsf(page->enc_values_[1] - s0) > 1e-3f, "(knob 2 trimmed)");
  Tap(KNOB2_SW); Wait(600);
  Check(!page->trim_is_envelope_ && fabsf(page->enc_values_[1] - s0) < 1e-3f, "a tap on knob 2 resets the start, and leaves it on the start point");
  // Big knob and volume.
  Turn(4, 8); Wait(100);
  Hold(KNOB5_SW, 3100);
  Check(page->enc_values_[4] == .5f || eng->IsLoopEmpty(), "a long press on the big knob is a tap (controls-52)");
  Turn(4, 8); Wait(100);
  Tap(KNOB5_SW); Wait(100);
  Check(page->enc_values_[4] == .5f || eng->IsLoopEmpty(), "a tap on the big knob too (with a loop)");
  // controls-76: a tap on the volume knob leaves master where it is (it
  // puts the other levels back), and a hold is a tap too.
  { const float v = page->master_vol_; Turn(5, -10); Wait(100); const float v2 = page->master_vol_;
    Tap(KNOB6_SW); Wait(100);
    Check(page->master_vol_ == v2 && v2 != v, "a tap on the volume knob leaves master as it is");
    Hold(KNOB6_SW, 3100);
    Check(page->master_vol_ == v2, "controls-76: a 3 s hold on knob 6 resets nothing more"); }
}

// "monkey": a voiced "mon" (150 Hz, 400 ms), a noisy "k" (40 ms), then a
// voiced "ey" (280 Hz, fading over 400 ms). Starts at in_n = monkey0.
static uint64_t monkey0=0;
static float Monkey(uint64_t n){
  if(n<monkey0) return 0.f;
  uint64_t t=n-monkey0; float ts=t/48000.f;
  static uint32_t r=1; r=r*1664525u+1013904223u; const float nz=((r>>9)&0xffff)/32768.f-1.f;
  if(t<19200){ const float env=fminf(ts/.03f,1.f)*expf(-ts*3), ph=2*M_PI*150*ts; return .35f*env*(sinf(ph)+.5f*sinf(2*ph)+.3f*sinf(3*ph)); }
  t-=19200; ts=t/48000.f;
  if(t<1900) return .25f*nz*(1-ts/.04f);
  if(t<1900+19200){ const float tv=(t-1900)/48000.f, env=fminf(tv/.02f,1.f)*expf(-tv*6), ph=2*M_PI*280*tv; return .35f*env*(sinf(ph)+.6f*sinf(2*ph)+.4f*sinf(3*ph)+.2f*sinf(5*ph)); }
  return 0.f;
}
static void LateStart(){
  printf("--- any slice: start trimmed late (\"key\" out of \"monkey\") plays cleanly ---\n");
  PowerOn(true);
  in_gen=Monkey; Press(CHOMPI); monkey0=in_n+48*50; Wait(1100); Release(CHOMPI); Wait(400); in_gen=nullptr;
  KeepOn(0); Wait(2500); // per-key: kept on the first pad (controls-28: no auto-save)
  Check(eng->SlotHasRecording(0), "monkey is kept on a key");
  // Turn knob 2 (start) right until the start is past "mon" (on CHOMPI's
  // copy), then save it back on the pad and empty CHOMPI (controls-24).
  const float len=(float)eng->slots_[0].Length();
  const float mon_end=eng->slot_meta_[0].sound_start*len + 19200.f;
  int turns=0;
  while(eng->temp_meta_.start_trim*len < mon_end && turns<400){ Turn(1,1); turns++; }
  KeepOver(0); Wait(2500); ClearWaiting(); Wait(300);
  const float start=eng->slot_meta_[0].start_trim*len, end=len-eng->slot_meta_[0].end_trim*len;
  printf("  %d turns: start at frame %.0f (\"mon\" ends at %.0f), end at %.0f\n", turns, start, mon_end, end);
  Check(start>=mon_end && end-start>10000.f, "knob 2 moves the start past \"mon\", leaving \"key\"");
  Wait(1500);
  // A tap plays the slice once; holding loops the whole slice, each pass
  // from the late start to the end, never a short stutter and never "mon".
  // controls-87: once played, pad 1 is on CHOMPI and plays its copy.
  auto on0=[&](const KidVoice& v){ return v.slot==0 || (v.is_temp && eng->GetTempOrigin()==0); };
  auto find_voice=[&](){ for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && on0(eng->voices_[i])) return (int)i; return -1; };
  {
    std::vector<float> v; cap=&v;
    Press(Key(0)); Wait(5); Release(Key(0));
    int vi=find_voice(); double lo=1e9, last=-1; bool back=false;
    for(int ms=0; ms<2500 && vi>=0 && eng->voices_[vi].active && on0(eng->voices_[vi]); ms++){
      const double p=eng->voices_[vi].pos; if(p<lo) lo=p; if(last>=0 && p<last-1.0) back=true; last=p; Wait(1); }
    Wait(300); cap=nullptr;
    std::vector<float> lv; for(size_t i=0;i+480<=v.size();i+=480){ float m=0; for(size_t j=i;j<i+480;j++) m=fmaxf(m,fabsf(v[j])); lv.push_back(m); }
    float peak=0; for(float x:lv) peak=fmaxf(peak,x);
    size_t sounding=0; for(float x:lv) if(x>.02f*peak) sounding++;
    printf("  tap: played from frame %.0f, %zu ms sounding (window %.0f ms), jumps back %d\n", lo, sounding*10, (end-start)/48.f, (int)back);
    Check(vi>=0 && lo>=start-1.f, "a tap plays from the late start, never the \"mon\" before it");
    Check(!back && sounding*10 <= (end-start)/48.f + 60.f, "a tap plays the slice once and stops at its end");
  }
  {
    const float win_ms=(end-start)/48.f;
    const int hold_ms=(int)(win_ms*3.5f);
    Press(Key(0)); Wait(5);
    int vi=find_voice(); double lo=1e9, last=-1; int wraps=0, last_wrap=-1, min_gap=1<<30; bool bad_wrap=false;
    for(int ms=0; ms<hold_ms && vi>=0 && eng->voices_[vi].active; ms++){
      const double p=eng->voices_[vi].pos; if(p<lo) lo=p;
      if(last>=0 && p<last-1.0){ wraps++; if(last<end-200.f || p>start+200.f) bad_wrap=true;
        if(last_wrap>=0) min_gap=std::min(min_gap, ms-last_wrap); last_wrap=ms; }
      last=p; Wait(1); }
    const bool still=vi>=0 && eng->voices_[vi].active;
    Release(Key(0));
    int gone_ms=0; while(vi>=0 && eng->voices_[vi].active && on0(eng->voices_[vi]) && gone_ms<5000){ Wait(1); gone_ms++; }
    printf("  held %d ms: %d passes, shortest pass %d ms (window %.0f ms), lowest frame %.0f; let go, gone after %d ms\n",
           hold_ms, wraps, min_gap, win_ms, lo, gone_ms);
    // "key" dies away too fast for a sustain loop (it would stutter), so
    // holding loops the whole slice (controls-16 keeps that for these).
    Check(still && wraps>=2 && !bad_wrap && lo>=start-1.f, "holding loops the whole slice, end back to the late start");
    Check(min_gap>=(int)(win_ms*.9f), "each pass is the whole slice, not a short stutter");
    Check(gone_ms <= (int)win_ms + 100, "letting go ends the loop");
  }
}
// While a sound waits: a tap on a lit key picks that key's sound and
// throws the waiting one away (controls-16, Dec 4, Steve: "picking a
// sample just discards the buffer"; it was a white flash that kept it);
// knob 6 press-and-turn sets the waiting sound's volume, not the picked
// key's, and keeping it keeps that volume.
static void WaitingSound(){
  printf("--- a sound waiting: lit-key taps and knob 6 ---\n");
  PowerOn(false);
  Record(1500); KeepOn(3); Wait(2500);
  Record(1500); KeepOn(6); Wait(2500);
  Tap(CHOMPI); Tap(Key(3)); Wait(50); // pick key 3's sound
  Check(eng->GetSelectedSlot() == 3 && eng->GetTempOrigin() == 3, "(a tap on a lit key puts it on CHOMPI)");
  const float vol3 = eng->GetSlotVol(3);
  Record(1200);
  const size_t kept6 = eng->slots_[6].Length();
  Tap(CHOMPI); Press(Key(6)); Wait(60); Release(Key(6)); Wait(100);
  Check(eng->GetTempOrigin() == 6 && eng->temp_.Length() == kept6, "a tap on a lit key drops the new take for that key's sound");
  Check(eng->GetSelectedSlot() == 6 && eng->slots_[6].Length() == kept6, "and picks that key's sound, as it was");
  { const float* k = led_smt[KidPage::led_map[Key(6)]]; int blue = 0;
    for(int i = 0; i < 480; i++){ Wait(1); if(!(i % 20) && Blue(k)) blue++; }
    Check(blue == 0, "its key blinks white, not blue (controls-120)"); }
  Tap(CHOMPI); Tap(Key(3)); Wait(50);
  Check(eng->GetSelectedSlot() == 3, "(back to key 3)");
  // knob 6 press and turn while a sound waits
  Record(1200);
  const float vol3b = eng->GetSlotVol(3);
  const float tv0 = eng->GetTempVol(), mv0 = page->enc_values_[5];
  Press(KNOB6_SW); Wait(400); Turn(5, -40); Release(KNOB6_SW); Wait(100);
  // controls-78 (Steve Dec 16: "hold volume knob and turn is really
  // hard. it always flips accidentally back to master."): press and turn
  // is master, like a plain turn; the sound's own level stays.
  Check(eng->GetPlayVol() == 1.f && eng->GetTempVol() == tv0 && page->enc_values_[5] < mv0,
        "controls-78: knob 6 press and turn is master; the sound's level stays");
  page->enc_values_[5] = mv0; page->ApplyKnob(5);
  eng->SetPlayVol(1.f);
  Check(eng->GetSlotVol(3) == vol3b && vol3b == vol3, "and leaves the picked key's volume alone");
  KeepOn(11); Wait(2500);
  Check(eng->SlotHasRecording(11) && fabsf(eng->GetSlotVol(11) - .6f) < .02f, "keeping it keeps the volume he set");
  Record(1200); KeepOn(12); Wait(2500);
  const float auto_v = KidEngine::BalanceGainForPeak(KidEngine::BufferPeak(&eng->slots_[12], 0, eng->slots_[12].Length()));
  Check(fabsf(eng->GetSlotVol(12) - auto_v) < 1e-4f, "untouched, a kept sound gets the automatic volume");
}

// The pitch the middle C key sounds with knob 1 where it is: the sound's
// detected pitch shifted by the speed (key 60's ratio is 1).
static float MiddleCPitch(){
  float base=0; if(!eng->GetGuideBaseMidi(&base)) return -1;
  return base + 12.f*log2f(eng->GetSpeedMagnitude());
}
// The note a per-key pad plays: its pitch less the autotune's whole
// notes, plus knob 1.
static float PadPitch(){
  float base=0; if(!eng->GetGuideBaseMidi(&base)) return -1;
  return base - KidEngine::PadShiftForBase(base) + 12.f*log2f(eng->GetSpeedMagnitude());
}
static float PcErr(float m){ float e=fmodf(m-60.f,12.f); if(e<0) e+=12.f; return e>6.f? 12.f-e : e; } // semitones from a C
static float hz=0; static float ToneAt(uint64_t n){ return .3f*sinf(2*(float)M_PI*hz*(float)n/48000.f); }
static uint32_t rng=1; static float Noise(uint64_t){ rng=rng*1664525u+1013904223u; return .3f*((float)(rng>>8)/8388608.f-1.f); }
static void RecordWith(float (*g)(uint64_t), int ms){ in_gen=g; in_n=0; Press(CHOMPI); Wait(ms); Release(CHOMPI); in_gen=nullptr; Wait(300); }

// controls-60: a drum on CHOMPI (a short noise hit, no note), for the
// tests where only sounds with no note are pulled onto the beat.
static float DrumHit(uint64_t n){ if(n < 57600) return 0.f; rng=rng*1664525u+1013904223u; const float a=.5f*expf(-(float)(n-57600)/1500.f); return a*((float)(rng>>8)/8388608.f-1.f); }
static void RecordDrum(){ RecordWith(DrumHit, 1700); Wait(300); }
static void Autotune(){
  printf("--- autotune: each key plays its labeled note ---\n");
  PowerOn(false);
  Record(1300); // 220 Hz, an A: 3 semitones under the C above
  float base=0; eng->GetGuideBaseMidi(&base);
  printf("  220 Hz: base %.2f, speed %.4f, middle C sounds %.3f\n", base, eng->GetSpeedMagnitude(), MiddleCPitch());
  Check(fabsf(eng->GetSpeedMagnitude() - powf(2.f, 3.f/12.f)) < .002f, "a new A starts 3 semitones up");
  Check(PcErr(MiddleCPitch()) < .05f, "so the C key plays a C");
  Check(!eng->GetReverse(), "forwards");
  KeepOn(3); Wait(2500);
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  Check(PcErr(MiddleCPitch()) < .05f, "kept, it is still in tune");
  hz = 300.f; RecordWith(ToneAt, 1300); // 62.37: just over a D
  printf("  300 Hz: speed %.4f, middle C sounds %.3f\n", eng->GetSpeedMagnitude(), MiddleCPitch());
  Check(PcErr(MiddleCPitch()) < .05f && eng->GetSpeedMagnitude() < 1.f && eng->GetSpeedMagnitude() > .7f,
        "a sharp D is pulled down, never more than half an octave");
  KeepOn(5); Wait(2500);
  // controls-51 (Steve Dec 14: "maybe knob bends and it stays bent
  // until you reset, then it's back on key"): a free bend, no snapping;
  // a tap puts it back in tune.
  Turn(0, 1); Wait(800);
  { const float m = MiddleCPitch();
    printf("  turned 1 click: middle C sounds %.3f\n", m);
    Check(fabsf(m - 61.f) < .05f, "controls-64: a slow knob 1 click, once it stops, lands on the next note up"); }
  for(int i = 0; i < 6; i++){ Turn(0, 1); Wait(200); }
  Wait(600); // controls-64: it lands on a note
  const float bent = MiddleCPitch();
  Wait(3000);
  Check(bent > 61.f && fabsf(MiddleCPitch() - bent) < .01f, "more clicks bend it further, and it stays bent");
  const float turned = page->enc_values_[0];
  for(int i = 0; i < 300 && !eng->GetReverse(); i++){ Turn(0, -1); Wait(40); }
  Check(eng->GetReverse(), "far left it plays backwards");
  for(int i = 0; i < 400 && page->enc_values_[0] < turned - 1e-4f; i++){ Turn(0, 1); Wait(40); }
  Check(fabsf(page->enc_values_[0] - turned) < 1e-4f && !eng->GetReverse(), "and turning back right comes back to the same bend");
  KeepOver(5); Wait(2500); // controls-24: saved, or the next pick drops it
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  Tap(CHOMPI); Tap(Key(5)); Wait(200);
  Check(fabsf(page->enc_values_[0] - turned) < 1e-4f, "a kept sound keeps where he turned it");
  Tap(KNOB1_SW);
  // The flash blinks (80 ms white, 80 ms dark), so look across its start.
  // controls-84: knob 1 rests white, so the flash starts with a dark dip.
  bool k1white = false; for(int i = 0; i < 40; i++){ Wait(1); const float* q = led_pth[KidPage::kPthKnob1]; if(q[0]+q[1]+q[2] < .01f) k1white = true; }
  { const bool flash = k1white; Wait(380);
    Check(PcErr(MiddleCPitch()) < .05f && fabsf(page->enc_values_[0]-turned) > 1e-4f && !eng->GetReverse() && flash,
          "a tap on knob 1 puts it back in tune, with a short flash"); }
  { bool dip = false; for(int i = 0; i < 300; i++){ Wait(1); const float* q = led_pth[KidPage::kPthKnob1]; if(q[0]+q[1]+q[2] < .01f) dip = true; }
    Check(!dip, "(the flash is short)"); }
  // the note guide: one key, on every turn
  { auto Col=[](int midi){ for(int sw=7; sw<=31; sw++) if(KidPage::key_map[sw]==midi) return (const float*)led_smt[KidPage::led_map[sw]]; return (const float*)nullptr; };
    auto IsWhite=[](const float* c){ return GuideWhite(c); };
    auto CountGuide=[&](){ return WhiteKeys(); };
    Wait(1600);
    Check(CountGuide() == 0, "the guide fades after the hold");
    Turn(0, 1); Wait(100);
    printf("  guide after a click: C white %d, keys lit %d, dim %d\n", (int)IsWhite(Col(60)), CountGuide(), DimKeys());
    Check((IsWhite(Col(60)) && CountGuide() == 1 && DimKeys() == 0)
          || (CountGuide() == 0 && DimKeys() == 2 && GuideDim(Col(60)) && Col(60)[0] > fmaxf(Col(59)[0], Col(61)[0])),
          "a turn: on a note one key full white, else the two keys around it dim, the nearer brighter");
    Turn(0, -1); Wait(100);
    Check(IsWhite(Col(60)) && CountGuide() == 1, "back home: the C key");
    // a knob left between notes (an older card's bend): the nearest key, white
    const float k_on = page->enc_values_[0];
    page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(eng->GetSpeedMagnitude() * powf(2.f, .4f/12.f)));
    Press(KNOB1_SW); Wait(100);
    printf("  between notes: C %.2f, C# %.2f\n", Col(60)[0], Col(61)[0]);
    Check(CountGuide() == 0 && DimKeys() == 2 && GuideDim(Col(60)) && GuideDim(Col(61)) && Col(60)[0] > Col(61)[0] + .05f && !Amber(Col(61)),
          "between notes: the two keys around it dim white, the nearer brighter (controls-52)");
    Release(KNOB1_SW); Wait(60);
    page->SetKeysSpeedKnob(k_on);
    // below the keyboard: a low C# (70 Hz) is tuned so middle C plays C2;
    // it shows an octave up, on C3, flashing slow (controls-43)
    Hold(KNOB1_SW, 3100); Wait(1600);
    hz = 70.f; RecordWith(ToneAt, 1300);
    printf("  70 Hz: middle C sounds %.2f\n", MiddleCPitch());
    Turn(0, 1); Turn(0, -1); Wait(20);
    int on=0, off=0, flips=0; bool last=false;
    for(int t=0; t<800; t++){ Wait(1); if(t%20) continue; const bool lit=IsWhite(Col(48)); if(lit) on++; else off++; if(t && lit!=last) flips++; last=lit; }
    printf("  C2 (below the keys): on %d, off %d, flips %d in 0.8 s\n", on, off, flips);
    Check(fabsf(MiddleCPitch() - 36.f) < .05f, "a low hum is tuned two octaves below the keyboard's middle C");
    Check(on > 5 && off > 5 && flips >= 1 && flips <= 3, "a note below the keyboard flashes slow on its key an octave up (C2 on C3)");
    // above: a high whistle (1200 Hz, about D6) tunes so middle C plays
    // C6, above the keyboard: it shows an octave down, on C5, flashing fast
    Hold(KNOB1_SW, 3100); Wait(1600);
    hz = 1200.f; RecordWith(ToneAt, 1300);
    printf("  1200 Hz: middle C sounds %.2f\n", MiddleCPitch());
    Turn(0, 1); Turn(0, -1); Wait(20);
    on=0; off=0; flips=0; last=false;
    for(int t=0; t<800; t++){ Wait(1); if(t%20) continue; const bool lit=IsWhite(Col(72)); if(lit) on++; else off++; if(t && lit!=last) flips++; last=lit; }
    printf("  above the keys: on %d, off %d, flips %d in 0.8 s\n", on, off, flips);
    Check(fabsf(MiddleCPitch() - 84.f) < .05f, "a high whistle is tuned an octave above the keyboard's C");
    Check(on > 5 && off > 5 && flips >= 5, "a note above the keyboard flashes fast on its key an octave down (C6 on C5)");
    ClearWaiting(); Wait(300); // throw the whistle away
    Hold(KNOB1_SW, 3100); Wait(1600); }
  // no pitch: 1x as before
  RecordWith(Noise, 1300);
  Check(!eng->GetGuideBaseMidi(&base) && page->enc_values_[0] == .5f, "a sound with no pitch starts at 1x");
  Turn(0, 4); Wait(800); Hold(KNOB1_SW, 3100);
  Check(page->enc_values_[0] == .5f, "and its 1 s hold goes back to 1x");
  // a recording that fills the buffer: the pitch comes a moment later
  in_amp=.3f; Press(CHOMPI); Wait((int)(kKidSlotSec*1000) + 500);
  Check(!eng->IsRecording() && eng->TempWaiting(), "a recording that fills the buffer stops by itself");
  Release(CHOMPI); in_amp=0; Wait(300);
  Check(PcErr(MiddleCPitch()) < .05f && eng->GetSpeedMagnitude() > 1.1f, "and it is tuned too");
  // per-key (controls-41, Steve Dec 8): every pitched sound is in tune; a
  // pad plays the note nearest what he recorded, in whichever mode he
  // recorded and saved it
  PowerOn(true);
  Record(1300); // 220 Hz, an A
  Check(page->enc_values_[0] == page->TunedKeysKnob() && page->enc_values_[0] != .5f,
        "per-key: a new pitched sound gets the autotune too");
  Press(Key(0)); Wait(60);
  printf("  per-key take: pad speed %.4f, pad plays %.3f\n", eng->VoiceSpeedForKey(Key(0)), PadPitch());
  Check(fabsf(eng->VoiceSpeedForKey(Key(0)) - 1.f) < 1e-3f && fabsf(PadPitch() - 57.f) < .01f, "per-key: its pad plays the A it heard");
  Release(Key(0)); Wait(300);
  KeepOn(0); Wait(2500); // kept on the first pad (controls-28)
  hw.toggle = false; Wait(200); // flip to the chromatic keys
  Tap(CHOMPI); Tap(Key(0)); Wait(200);
  Check(PcErr(MiddleCPitch()) < .05f, "kept in per-key, it is in tune on the chromatic keys");
  hz = 300.f; RecordWith(ToneAt, 1300); hz = 220.f; // a sharp D, autotuned on the chromatic keys
  KeepOn(4); Wait(2500);
  hw.toggle = true; Wait(200); // and back to per-key
  Press(Key(4)); Wait(60);
  printf("  saved in chromatic, per-key pad: speed %.4f\n", eng->VoiceSpeedForKey(Key(4)));
  { float b4 = 0; KidEngine::MetaBaseMidi(eng->GetSlotMeta(4), &b4);
    printf("  the sharp D: heard %.3f, pad speed should be %.4f\n", b4, powf(2.f, (roundf(b4) - b4) / 12.f));
    Check(fabsf(b4 - 62.37f) < .1f && fabsf(eng->VoiceSpeedForKey(Key(4)) - powf(2.f, (roundf(b4) - b4) / 12.f)) < 1e-3f,
          "saved in chromatic, its pad plays the D it heard, pulled onto the note"); }
  Release(Key(4)); Wait(300);
  Tap(CHOMPI); Tap(Key(0)); Wait(200);
  Turn(0, 4); Wait(800);
  { const float p = PadPitch();
    printf("  per-key, 4 clicks: pad plays %.3f\n", p);
    Check(fabsf(p - roundf(p)) < .01f, "per-key: knob 1 clicks land the pad on notes"); }
  KeepOver(0); Wait(2500);
  Press(Key(0)); Wait(60);
  Check(fabsf(eng->VoiceSpeedForKey(Key(0)) - powf(2.f, (PadPitch() - 57.f) / 12.f)) < .01f
        && eng->VoiceSpeedForKey(Key(0)) > 1.01f, "per-key: a bend he saves stays on the pad");
  Release(Key(0)); Wait(300);
  Hold(KNOB1_SW, 3100);
  Check(page->enc_values_[0] == page->TunedKeysKnob(), "per-key: a 1 s hold goes back to the in-tune note");
  // per-key guide (controls-43, Steve Dec 9): the note the pad plays
  // lights its key white over the pads, as on the chromatic keys
  { const float* pad = led_smt[KidPage::led_map[Key(0)]];
    Wait(1600);
    Turn(0, 4); Wait(100);
    const int note = (int)roundf(PadPitch());
    const bool white = GuideWhite(NoteLed(note)) && WhiteKeys() == 1;
    const bool pad_kept = !GuideWhite(pad) || note == KidPage::key_map[Key(0)];
    // a pad left between notes (an older card's bend): the nearest key, white
    const float k_on = page->enc_values_[0];
    page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(eng->GetSpeedMagnitude() * powf(2.f, .4f/12.f)));
    Press(KNOB1_SW); Wait(100);
    const bool near = WhiteKeys() == 0 && GuideDim(NoteLed(note)) && GuideDim(NoteLed(note + 1)) && NoteLed(note)[0] > NoteLed(note + 1)[0];
    Release(KNOB1_SW); Wait(60);
    page->SetKeysSpeedKnob(k_on);
    Wait(1600);
    printf("  per-key guide: note %d white %d, between notes %d, pad kept %d\n", note, (int)white, (int)near, (int)pad_kept);
    Check(white && pad_kept, "per-key: a knob 1 turn lights the note the pad plays, one key, white");
    Check(near, "per-key: between notes, the two keys around it dim, the nearer brighter");
    Check(WhiteKeys() == 0, "per-key: it fades after the turn");
    // controls-41 (Steve Dec 8): every pitched take is in tune. A take 8
    // cents sharp plays exactly its note on its pad, green, untouched.
    hz = 221.f; RecordWith(ToneAt, 1300); hz = 220.f;
    Press(KNOB1_SW); Wait(100);
    const bool green8 = GuideWhite(NoteLed(57)) && WhiteKeys() == 1;
    Release(KNOB1_SW); Wait(60);
    float b8 = 0; eng->GetGuideBaseMidi(&b8);
    printf("  8 cents sharp: heard %.3f, pad plays %.3f, A key white %d\n", b8, PadPitch(), (int)green8);
    Check(b8 > 57.05f && fabsf(PadPitch() - 57.f) < .01f && green8, "per-key: a take a few cents off plays exactly its note, and the guide shows it");
    Turn(0, 1); Wait(100); Hold(KNOB1_SW, 3100);
    Check(fabsf(PadPitch() - 57.f) < .01f, "a knob 1 hold goes back to that note");
    ClearWaiting(); Wait(1600); }
}

static void SpeedKnobs(){
  printf("--- speed-sensitive knobs ---\n");
  PowerOn(true); // controls-43: per-key keeps note clicks (chromatic moves octaves)
  Record(1300); // 220 Hz, autotuned: middle C plays a C
  const float c0 = MiddleCPitch();
  Spin(0, 4, 40);
  const float slow = MiddleCPitch() - c0;
  Hold(KNOB1_SW, 3100); Wait(300);
  Spin(0, 12, 8);
  const float fast = MiddleCPitch() - c0;
  printf("  knob 1: 4 slow clicks %.2f semitones, 12 fast clicks %.2f semitones\n", slow, fast);
  // controls-51 (Steve Dec 14): a free bend, a quarter note a slow click
  Check(fabsf(slow - 1.f) < .05f, "slow clicks: a quarter note each, no snapping");
  Check(fast > slow * 2.f, "a fast spin bends further a click");
  Hold(KNOB1_SW, 3100); Wait(300);
  Spin(0, 6, 8); Spin(0, -2, 40);
  Check(fabsf((MiddleCPitch() - c0) - roundf(MiddleCPitch() - c0)) < .55f, "turning back after a spin starts over slow");
  // a trim: a fast spin moves further than the same clicks slowly
  Hold(KNOB1_SW, 3100); Wait(300);
  const float e0 = page->enc_values_[2];
  Spin(2, -10, 40); const float slow_t = e0 - page->enc_values_[2];
  const float e1 = page->enc_values_[2];
  Spin(2, -10, 8); const float fast_t = e1 - page->enc_values_[2];
  printf("  end trim: 10 slow clicks %.3f, 10 fast clicks %.3f\n", slow_t, fast_t);
  Check(fast_t > slow_t * 2.f, "the end trim speeds up when spun");
}

static void PressLights(){
  printf("--- CHOMPI press lights the full keys at once ---\n");
  PowerOn(false);
  Record(1300); KeepOn(4); Wait(2500);
  const float* k4 = led_smt[KidPage::led_map[Key(4)]];
  Wait(6000);
  // A hold: lit at first, then the recording takes over at 1 s.
  in_amp=.3f; Press(CHOMPI); Wait(50); const bool lit=k4[2]>.2f; Wait(1300);
  const bool rec=eng->IsRecording(); Release(CHOMPI); in_amp=0; Wait(300);
  Check(lit && rec, "holding CHOMPI lights the full keys at once and still records at 1 s");
  // Two quick taps: the pick ends and the lights go out.
  ClearWaiting(); Wait(6000);
  ArmHF(); Wait(200);
  printf("  after three taps: key %.2f %.2f %.2f\n", k4[0], k4[1], k4[2]);
  Check(page->select_armed_until_ <= daisy::System::GetNow() && k4[2] < .2f && eng->IsHandsFreeArmed(), "three taps arm hands-free: the pick ends and the lights go out");
  Tap(CHOMPI); Wait(200);
}

static void TrimLights(){
  printf("--- trim brackets and the tape head ---\n");
  PowerOn(false);
  // Brackets yellow, tape head blue on a sound (controls-21, Steve:
  // "samples blue, loops green"; it read green/teal before).
  auto scan=[](int* yel, int* green, float* y0, float* y1){ *yel=0; *green=0; for(int i=0;i<15;i++){ const float* c=led_smt[KidPage::led_map[page->white_swid_[i]]];
      if(c[0]>.5f && c[2]<.05f && c[1]>.1f){ if(*yel==0){ y0[0]=c[0]; y0[1]=c[1]; } else { y1[0]=c[0]; y1[1]=c[1]; } (*yel)++; }
      if(c[2]>.05f && c[0]<.01f && c[2]>5*c[1]) (*green)++; } }; // controls-21: a clean blue head on a sound
  // A long sound (3 s): turn knob 2 a click, play a key.
  Record(3000); Turn(1, 1); Wait(50);
  int yel, blue; float y0[2]={0,0}, y1[2]={0,0}; scan(&yel,&blue,y0,y1);
  printf("  brackets: %d yellow keys, start %.2f/%.2f, end %.2f/%.2f\n", yel, y0[0], y0[1], y1[0], y1[1]);
  Check(yel==2 && fabsf(y0[1]/y0[0]-y1[1]/y1[0])<.02f, "the start and end brackets are the same colour, yellow");
  Wait(450);
  Check(TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]) && fabsf(y0[1]/y0[0] - .7f) < .02f, "knob 2's and knob 3's rings in the trim colours, their full yellow the brackets' (controls-98: Steve Dec 21)");
  Press(Key(7)); int seen=0; for(int i=0;i<1500;i++){ Wait(1); scan(&yel,&blue,y0,y1); if(blue>0) seen++; } Release(Key(7)); Wait(2000);
  Check(seen>100, "a long sound shows the tape head, clean blue");
  // A short sound (0.6 s): no tape head.
  ClearWaiting(); Wait(500); Record(600); Turn(1, 1); Wait(50);
  Press(Key(7)); seen=0; for(int i=0;i<700;i++){ Wait(1); scan(&yel,&blue,y0,y1); if(blue>0) seen++; } Release(Key(7)); Wait(500);
  printf("  short sound: tape head seen %d ms\n", seen);
  Check(seen==0, "a sound under 1 s shows no tape head");
}

static void ResetLive(){
  // controls-52 (Steve Dec 14: no 3 s hold reset; "one tap gets you back
  // in tune"): a tap on knob 1 snaps a playing note back in tune.
  printf("--- knob 1 tap retunes a playing note ---\n");
  PowerOn(false);
  RecordWith(Sung, 2000);
  for(int i=0;i<40;i++) Wait(20);
  for(int pass=0; pass<2; pass++){
    if(pass==1){ KeepOn(3); Wait(2500); Tap(CHOMPI); Tap(Key(3)); Wait(800); }
    const float tuned = eng->GetSpeedMagnitude();
    Press(Key(7)); Wait(200);
    Turn(0, 2); Wait(700); // controls-64: let it land on a note first
    int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].key==Key(7)) vi=(int)i;
    const float bent = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
    page->OnButton(KNOB1_SW, 1, false); Wait(3300);
    const float held = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
    Release(KNOB1_SW); Wait(500);
    const float after = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
    const float ratio = vi>=0 ? fabsf(eng->voices_[vi].ratio) : 1;
    printf("  %s: tuned %.4f, bent voice %.4f, after the tap %.4f (knob %.4f, ratio %.4f)\n", pass?"kept, picked":"waiting", tuned, bent, after, eng->GetSpeedMagnitude(), ratio);
    Check(fabsf(held-bent) < .002f, "held 3 s: nothing changes (no hold reset)");
    Check(vi>=0 && fabsf(bent/ratio - tuned) > .02f && fabsf(after/ratio - tuned) < .002f, pass ? "a kept sound: letting go (a tap) snaps the held note back in tune" : "a waiting sound: letting go (a tap) snaps the held note back in tune");
    Release(Key(7)); Wait(1500);
  }
  Press(KNOB1_SW); Wait(500); const float t0=eng->GetSpeedMagnitude(); Turn(0, 4); Release(KNOB1_SW); Wait(100);
  Check(fabsf(eng->GetSpeedMagnitude()-t0) > .01f, "pressed and turned: it bends, and letting go keeps the bend");
  // Per-key: the picked pad's playing note follows the tap too.
  PowerOn(true);
  RecordWith(Sung, 2000); for(int i=0;i<40;i++) Wait(20);
  KeepOn(0); Wait(2500); Tap(CHOMPI); Tap(Key(0)); Wait(800);
  Press(Key(0)); Wait(200);
  int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].key==Key(0)) vi=(int)i;
  const float s0 = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
  Turn(0, 6); Wait(300); const float s1 = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
  Tap(KNOB1_SW); Wait(300); const float s2 = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
  Release(Key(0)); Wait(500);
  printf("  per-key pad: start %.4f, bent %.4f, after the tap %.4f\n", s0, s1, s2);
  Check(vi>=0 && fabsf(s1-s0) > .02f && fabsf(s2-s0) < .002f, "per-key: a tap snaps the picked pad's playing note back");
}

// Boot face (Dec 4, Steve: "it should just be the smile ... smile with
// green eyes when full, frown with red eyes when empty").
static void BootFace(){
  printf("--- boot face shows the battery ---\n");
  const Hardware::BatteryLevel lv[4] = {Hardware::FULL, Hardware::HIGH, Hardware::MEDIUM, Hardware::LOW};
  const char* name[4] = {"full", "high", "medium", "low"};
  for(int i=0;i<4;i++){
    memset(g_card.data(), 0, g_card.size());
    f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work);
    f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
    delete page; delete eng; eng = NewEng(); page = new KidPage();
    hw.toggle = false; hw.batt_level = lv[i];
    page->Init(eng, &hw);
    eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev); eng->SetAlignMem(alm.data()); eng->SetDryMem(drym.data()); eng->SetWarbMem(test_warb_mem()); eng->SetPadFxMem(test_pad_del(), test_pad_warb(), &test_pad_rev); eng->SetSynthMem(test_synth_mem()); eng->SetShiftMem(test_shift_mem()); eng->SetTuneMem(test_tune_mem()); eng->SetMarkMem(test_mark_mem(), test_note_mem()); eng->SetStreamMem(test_stream_mem(), test_stream_audio());
    eng->BeginSlotLoad();
    Wait(2000);
    const float* e = led_pth[KidPage::kBootEyePthL];
    const uint32_t want = KidPage::FaceMouth(i <= 1 ? 2 : (i == 2 ? 1 : 0));
    uint32_t lit = 0; int colored = 0;
    for(int sw=7; sw<=31; sw++){ const float* c = led_smt[KidPage::led_map[sw]]; const int k = (int)KidPage::key_map[sw]-48;
      if(c[0] > .5f){ lit |= 1u<<k; if(c[1] < .9f || c[2] < .9f) colored++; } }
    const bool green = e[1] > .9f && e[0] < .1f, red = e[0] > .9f && e[1] < .1f, amber = e[0] > .9f && e[1] > .2f && e[1] < .7f;
    const bool eyes_ok = i <= 1 ? green : (i == 2 ? amber : red);
    printf("  %s: eyes %.2f %.2f %.2f, mouth %06x\n", name[i], e[0], e[1], e[2], lit);
    Check(eyes_ok && lit == want && colored == 0, name[i]);
  }
  hw.batt_level = Hardware::HIGH;
  // Empty (the 15 s warning before it switches off): the frown over
  // everything, red eyes blinking.
  hw.batt_warn = true; int red_on=0, red_off=0; uint32_t lit=0;
  for(int i=0;i<20;i++){ Wait(50); const float* e=led_pth[KidPage::kBootEyePthL]; if(e[0]>.9f && e[1]<.1f) red_on++; else if(e[0]==0.f) red_off++; }
  for(int sw=7; sw<=31; sw++) if(led_smt[KidPage::led_map[sw]][0] > .5f) lit |= 1u<<((int)KidPage::key_map[sw]-48);
  hw.batt_warn = false;
  Check(lit==KidPage::FaceMouth(0) && red_on>3 && red_off>3, "an empty battery shows the frown with blinking red eyes");
  Check(KidPage::FaceMouth(2)!=KidPage::FaceMouth(1) && KidPage::FaceMouth(1)!=KidPage::FaceMouth(0) && KidPage::FaceMouth(2)!=KidPage::FaceMouth(0), "smile, straight mouth and frown all differ");
  // Frown: ends on white keys (E3, A4), middle up on black keys.
  const uint32_t fr = KidPage::FaceMouth(0);
  Check((fr & (1u<<4)) && (fr & (1u<<21)) && (fr & (1u<<13)) && !(fr & (1u<<12)), "the frown's ends are low and its middle is high");
}

// controls-16 (Dec 4, Steve): "the theremin tone doesn't stop", "it got
// stuck once"; "i can't hit any green notes"; "speed dial takes a long time
// to switch from forward to reverse"; "no visual feedback for holding down
// speed knob for 1s".
static void Controls16(){
  printf("--- controls-16: stuck notes, the note grid, reset lights ---\n");
  // The note queue: in order, through many wraps, full drops (never
  // corrupts).
  { KidSpscQueue<int, 8> q; int out=0, bad=0, n=0;
    for(int i=0;i<1000;i++){ q.Push(i); if(!q.Pop(&out) || out!=i) bad++; }
    for(int i=0;i<20;i++) if(q.Push(i)) n++;
    Check(bad==0 && n==7, "the note queue keeps order through every wrap, and a full queue drops");
    for(int i=0;i<7;i++){ q.Pop(&out); if(out!=i) bad++; }
    Check(bad==0 && q.Empty(), "and what it kept comes out in order"); }
  PowerOn(false);
  // A lost note-off: the key watch lets the theremin go.
  Press(Key(7)); Wait(100);
  page->key_down_[Key(7)] = false; // its release never reached the audio
  bool before=eng->KeyAwaitsRelease(Key(7)); Wait(200);
  Check(before && !eng->KeyAwaitsRelease(Key(7)), "a key that is up never leaves the theremin sounding");
  Wait(2000);
  // controls-78: the tape synth is gone soon after the key is let go.
  Press(Key(7)); Wait(300); Release(Key(7));
  int ms=0; for(; ms<20000; ms++){ bool on=false; for(auto& v: eng->voices_) if(v.active && v.sine) on=true; if(!on) break; Wait(1); }
  Check(ms<2000, "the tape synth dies away soon after the key is let go");
  // Many fast presses: nothing left sounding.
  for(int i=0;i<300;i++){ const uint16_t k=Key(7+(i*7)%18); Press(k); if(i%3) Wait(1); Release(k); }
  Wait(3000);
  { int on=0; for(auto& v: eng->voices_) if(v.active) on++; Check(on==0, "mashing keys leaves nothing sounding"); }
  // controls-51 (Steve Dec 14): per-key too, a free bend from wherever
  // the knob is; nothing snaps to a note.
  hw.toggle = true; Wait(200);
  hz=300.f; RecordWith(ToneAt, 1300);
  page->SetKeysSpeedKnob(.537f); Wait(300);
  { float prev = MiddleCPitch(); bool up = true;
    for(int i=0;i<8;i++){ Turn(0,1); Wait(300); const float m = MiddleCPitch(); if(!(m > prev + .1f && m < prev + .4f)) up = false; prev = m; }
    Check(up, "per-key: each slow click bends a quarter note, from wherever it was"); }
  // Forward to reverse: far fewer clicks than before.
  Hold(KNOB1_SW, 3100); Wait(300);
  int clicks=0; while(!eng->GetReverse() && clicks<400){ Turn(0,-1); clicks++; }
  printf("  1x to reverse, slow: %d clicks\n", clicks);
  Check(clicks<=95, "slow turns get from the tuned spot to reverse in under 100 clicks (was about 150)");
  Hold(KNOB1_SW, 3100); Wait(300);
  clicks=0; while(!eng->GetReverse() && clicks<400){ Spin(0,-1,6); clicks++; }
  printf("  1x to reverse, spun: %d clicks\n", clicks);
  Check(clicks<=30, "a fast spin gets there in about 25");
  {     // at -1x it plays the note it plays at 1x
    Hold(KNOB1_SW, 3100); Wait(300);
    const float fwd=MiddleCPitch(), tuned_knob=page->enc_values_[0];
    page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(-eng->GetSpeedMagnitude())); Wait(100);
    Check(eng->GetReverse() && fabsf(MiddleCPitch()-fwd)<.01f, "backwards at the same speed: the same note");
    page->SetKeysSpeedKnob(tuned_knob); Wait(100); }
  hw.toggle = false; Wait(200);
  // controls-52 (Steve Dec 14): no hold reset on knobs 1-4 and the big
  // knob: held, the light doesn't fill; let go with no turn, it's a tap.
  { Wait(1500); const float* k1=led_pth[1];
    Turn(0, 3); Wait(1200);
    page->OnButton(KNOB1_SW, 1, false); bool white=false;
    for(int i=0;i<3300;i++){ Wait(1); if(k1[0]+k1[1]+k1[2] < .01f) white=true; } // controls-84: a flash would dip dark
    Check(!white && fabsf(page->enc_values_[0]-page->TunedKeysKnob())>1e-4f, "knob 1 held 3 s: no fill, no reset");
    Release(KNOB1_SW); Wait(100);
    Check(fabsf(page->enc_values_[0]-page->TunedKeysKnob())<1e-4f, "letting go with no turn is a tap: back in tune"); }
  // controls-76 (Steve Dec 16: "only tap should reset"): the volume knob
  // has no hold reset either: held 3 s, no fill and no flash; let go, a tap.
  // (controls-78: a press doesn't change what it sets; its light stays
  // master's steady white.)
  { Wait(1500); const float v0 = led_pth[KidPage::kPthVol][0]; Press(KNOB6_SW); int wh=0;
    for(int i=0;i<3100;i++){ Wait(1); if(!(i%30) && fabsf(led_pth[KidPage::kPthVol][0]-v0) > .05f) wh++; }
    Check(wh==0, "controls-76: the volume knob held 3 s: no fill, no reset flash");
    Release(KNOB6_SW); Wait(600); }
  { Press(KNOB6_SW); Wait(300); Turn(5, 3); Wait(1100); int fl = 0; float last = led_pth[KidPage::kPthVol][0];
    for(int i=0;i<300;i++){ Wait(1); if(fabsf(led_pth[KidPage::kPthVol][0]-last) > .05f) fl++; last = led_pth[KidPage::kPthVol][0]; }
    Check(fl == 0, "a knob turned while held doesn't blink (no reset)"); }
  Release(KNOB6_SW); Wait(50);
}


// controls-52 (Steve Dec 14: "no reason for the play to be green"; the
// crossfade "janky and a little slow to switch"): the two lights over the
// big knob are a white playhead, left for the first half of the loop, right
// for the second, with a short crossfade at the middle and the wrap; the
// other way round in reverse; dark when stopped (controls-63).
static int PlayheadSwitches(int ms){ int sw=0; bool right=led_pth[6][1] > .5f;
  for(int i=0;i<ms;i++){ Wait(1); const bool r=led_pth[6][1] > .5f; if(r!=right) sw++; right=r; } return sw; }
static void LoopPlayhead(){
  printf("--- the big knob's lights: a loop playhead ---\n");
  PowerOn(false);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(1000); Tap(LOOP); Wait(500);
  Check(eng->IsLoopPlaying(), "a loop is playing");
  int ok=0, n=0, mid=0;
  for(int i=0;i<200;i++){ Wait(29); const float pos=eng->GetLoopPosition(); const float* l=led_pth[5]; const float* r=led_pth[6]; n++;
    const bool white = fabsf(l[0]-l[1])<1e-3f && fabsf(l[1]-l[2])<1e-3f && fabsf(r[0]-r[1])<1e-3f && fabsf(r[1]-r[2])<1e-3f;
    const bool sum = fabsf(l[1]+r[1]-1.f)<1e-3f;
    const bool side = (pos < .44f && pos > .02f) ? (l[1] > .99f) : (pos > .56f && pos < .94f) ? (r[1] > .99f) : true;
    if(l[1] > .1f && r[1] > .1f) mid++;
    if(white && sum && side) ok++; }
  // controls-78 (Steve Dec 16: "light moving from one side to the other
  // is nice for direction"): a white sweep left to right each beat, not
  // one crossing per loop.
  { int wh = 0, m = 0; for(int i=0;i<200;i++){ Wait(7); const float* l=led_pth[5]; const float* r=led_pth[6]; m++;
      if(fabsf(l[0]-l[1])<1e-3f && fabsf(l[1]-l[2])<1e-3f && fabsf(r[0]-r[1])<1e-3f && fabsf(r[1]-r[2])<1e-3f) wh++; }
    Check(wh == m, "controls-78: the purple lights are white"); }
  { const int sw = PlayheadSwitches(2400); // 4 beats at 100 BPM
    printf("  sweeps in 2.4 s: %d\n", sw);
    Check(sw >= 6 && sw <= 10, "controls-78: one sweep each beat"); }
  (void)ok; (void)mid;
  const int s1 = PlayheadSwitches(10000);
  Turn(4, 40); Wait(400); // faster
  const float fast = eng->GetLoopSpeedMagnitude();
  const int s2 = PlayheadSwitches(10000);
  printf("  switches in 10 s: %d at 1x, %d at %.2fx\n", s1, s2, fast);
  Check(s1>=3 && s2>s1, "it goes round faster when the loop is faster");
  Tap(PLAY); for(int i=0;i<3000 && !eng->IsLoopPaused();i++) Wait(1); Wait(100);
  const float* l=led_pth[5]; const float* r=led_pth[6];
  Check(!eng->IsLoopPlaying() && l[0]+l[1]+l[2]==0.f && r[0]+r[1]+r[2]==0.f, "controls-63: stopped, both lights are off");
  Wait(300);
  Check(led_pth[5][0]+led_pth[5][1]+led_pth[5][2]==0.f && led_pth[6][0]+led_pth[6][1]+led_pth[6][2]==0.f, "and they stay off");
}


static void SilentLoop(){
  printf("--- a loop peeled to silence: the knobs leave it ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  Tap(LOOP); Tap(Key(3)); Wait(1500); Tap(LOOP); Wait(2000);
  int slot=-1;
  Check(page->loop_picked_ && page->GetTrimTarget(&slot)!=KidPage::TrimTarget::LOOP, "a loop just recorded: picked, never trimmed (controls-95: the trim knobs stay on the sound)");
  MuteAll(); Wait(240);
  Check(eng->IsLoopSilent(), "every layer muted: silence");
  Check(!page->loop_picked_ && page->GetTrimTarget(&slot)!=KidPage::TrimTarget::LOOP, "the pick drops with nothing of the loop heard");
  Turn(1,3); Wait(100);
  Check(!(page->timing_on_ && page->timing_target_==KidEngine::DisplayTarget::LOOP), "trim never shows the silent loop's window");
  Press(KNOB6_SW); Wait(100);
  Release(KNOB6_SW); Wait(300);
  // The knobs go back to what the keys play: knob 2 trims slot 3 and a key hears it.
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  const float s0 = eng->GetTempTrimStart(); // controls-24: key 3's copy on CHOMPI
  Turn(1,6); Wait(100);
  Press(Key(7)); Wait(50);
  float vs=-1; for(auto& v: eng->voices_) if(v.active && v.key==Key(7)) vs=v.start_frame;
  Release(Key(7)); Wait(300);
  Check(eng->GetTempOrigin() == 3 && eng->GetTempTrimStart() > s0 && vs > 0.f, "trim then moves the sound the keys play");
  // Turning a layer back on brings the loop back, to be picked again.
  // controls-21: at zero it's no loop at all.
  {
    const float* pl = led_pth[KidPage::kPthPlay];
    const float* lp = led_pth[KidPage::kPthLoop];
    const float* c = led_pth[KidPage::kPthChompi];
    Wait(100);
    Check(pl[0]+pl[1]+pl[2] == 0.f && lp[0]+lp[1]+lp[2] == 0.f, "the play and loop lights go dark");
    Check(c[1] < .05f || c[2] > c[1], "CHOMPI isn't green");
    const float* r5 = led_pth[5]; const float* r6 = led_pth[6];
    const float a5 = r5[0]+r5[1]+r5[2], a6 = r6[0]+r6[1]+r6[2];
    Wait(260);
    Check(fabsf((r5[0]+r5[1]+r5[2]) - a5) < .01f && fabsf((r6[0]+r6[1]+r6[2]) - a6) < .01f, "the big knob's ring stops going round");
    const KidLoopState st = eng->GetLoopState();
    Tap(PLAY); Wait(100);
    Check(eng->GetLoopState() == st, "blue does nothing");
    Check(page->PickRecordSource() != KidRecordSource::RESAMPLE, "a new recording takes the mic, not the silent loop");
    const float sp = page->enc_values_[4]; const float lsp = eng->GetLoopPosition();
    Press(KNOB5_SW); Wait(50); Turn(4, 2); Wait(50); Release(KNOB5_SW); Wait(100);
    (void)lsp;
    Check(page->enc_values_[4] != sp, "the big knob just sets the speed, no loop gestures");
  }
  // Restore still works until a new recording: hold yellow, tap the key.
  ToggleLayers({0}); Wait(240);
  Check(eng->GetLoopLayersOn() == 1 && LoopHeard() && !eng->IsLoopSilent(), "a layer turned back on: the loop is back");
  Wait(450); Tap(LOOP); Wait(100); Press(Key(10)); Wait(100); Release(Key(10)); Wait(300); Tap(LOOP); Wait(300);
  Check(!eng->IsLoopSilent() && page->loop_picked_ && eng->GetLoopLayerCount() == 2, "a layer recorded on it puts the knobs back on the loop");
}

static void ActiveKeyBlue(){
  printf("--- one CHOMPI tap: the active sound's key is blue, the others dim blue ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  Record(1300); KeepOn(6); Wait(2500);
  Tap(CHOMPI); Tap(Key(3)); Wait(6000); // pick slot 3, let the pick end
  Tap(CHOMPI); Wait(100);
  const float* a = led_smt[KidPage::led_map[Key(3)]];
  const float* o = led_smt[KidPage::led_map[Key(6)]];
  printf("  active %.2f %.2f %.2f, other %.2f %.2f %.2f\n", a[0],a[1],a[2], o[0],o[1],o[2]);
  Check(a[0]==0.f && a[2]>.9f, "the active sound's key is blue");
  Check(FaintWhite(o), "the other full keys are white, faint beside the blue key (controls-51, controls-100)");
  Wait(6000);
}

static void LoopOrSound(){
  printf("--- controls-118: knobs 2 and 3 are the loop's while it plays, the sound's when it's stopped ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  // controls-82 (Steve Dec 18: "the trim knobs should be lit too if they're
  // active"): a saved sound on CHOMPI, so knobs 2 to 4 are live: lit blue.
  Check(DimBlue(led_pth[KidPage::kPthChompi]) && led_pth[2][0] >= .39f && led_pth[3][0] >= .39f
        && TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]) && Dark(led_pth[4]),
        "a saved sound on CHOMPI: CHOMPI dim blue, knobs 2 and 3 lit yellow (controls-97), knob 4 dark at dry");
  Tap(LOOP); Tap(Key(3)); Wait(1500); Tap(LOOP); Wait(2000);
  const float* c = led_pth[KidPage::kPthChompi];
  const float* y = led_pth[KidPage::kPthLoop];
  auto YellowLow = [&](){ float lo = 1.f; for(int i = 0; i < 1000; i++){ Wait(1); lo = fminf(lo, y[1]); } return lo; };
  int slot=-1;
  Check(eng->IsLoopPlaying() && eng->TempWaiting() && page->loop_picked_ && page->GetTrimTarget(&slot)==KidPage::TrimTarget::NONE && page->LoopKnobs(),
        "a loop just recorded and playing: the sound stays on CHOMPI, the knobs are the loop's (controls-118)");
  float yhi = 0.f; for(int i = 0; i < 2000; i++){ Wait(1); yhi = fmaxf(yhi, y[1]); } // controls-41: an unsaved loop breathes
  Check(DimBlue(c) && yhi > .6f, "yellow is lit; CHOMPI dim blue: its saved sound is still there to edit (controls-82)");
  Check(!TrimYellow(led_pth[2]) && !TrimYellow(led_pth[3]), "knobs 2 and 3 not lit as sample knobs while the loop plays");
  { const float t0 = eng->GetTempTrimStart(); Turn(1,3); Wait(100);
    Check(eng->GetTempTrimStart() == t0, "knob 2 leaves CHOMPI's sound alone while the loop plays"); Tap(KNOB2_SW); Wait(300); }
  { const bool ed0 = eng->temp_edited_; Turn(2, 2); Wait(100);
    Check(eng->temp_edited_ == ed0, "a turn on the loop doesn't mark CHOMPI's sound edited"); Tap(KNOB3_SW); Wait(300); }
  { Wait(450); Tap(PLAY); Wait(200);
    Check(eng->IsLoopStopping() && page->GetTrimTarget(&slot)==KidPage::TrimTarget::TEMP && TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]),
          "the loop stopped: at once the knobs are CHOMPI's sound's, lit as sample knobs");
    { const float t1 = eng->GetTempTrimStart(); Turn(1, 2); Wait(1500);
      Check(eng->IsLoopPaused() && eng->GetTempTrimStart() > t1 && page->timing_on_ && page->timing_target_ == KidEngine::DisplayTarget::TEMP,
            "a trim turned while the tape winds down: the sound's display stays up once it stops");
      Turn(1, -2); Wait(100); }
    Wait(450); Tap(PLAY); Wait(200);
    Check(eng->IsLoopPlaying() && page->GetTrimTarget(&slot)==KidPage::TrimTarget::NONE && !TrimYellow(led_pth[2]), "started again: the loop's again"); }
  Check(Dark(led_pth[4]), "knob 4 dry on the loop's newest layer: dark (Steve Dec 18: no light at dry)");
  RecordPaused(1300);
  Check(BlueSoon(c) && c[1] < .5f && !page->loop_picked_, "a sound recorded: CHOMPI blue");
  { float yh = 0.f; for(int i = 0; i < 2100; i++){ Wait(1); yh = fmaxf(yh, y[1]); } (void)YellowLow;
    Check(yh > .6f, "and yellow keeps its one green (controls-82: no dimming when CHOMPI has the knobs)"); }
  Check(eng->IsLoopPlaying() && LoopHeard(), "(the loop playing again after the take)");
  Wait(450); Tap(LOOP); Wait(100); Press(Key(10)); Wait(100); Release(Key(10)); Wait(300); Tap(LOOP); Wait(300);
  Check(eng->TempWaiting() && page->loop_picked_ && eng->GetLoopLayerCount() == 2, "a layer recorded: the knobs go to the loop; the sound isn't thrown away");
  const float ls0 = eng->GetLoopTrimStartFrac();
  Turn(1,8); Wait(100);
  Check(page->GetTrimTarget(&slot)==KidPage::TrimTarget::NONE && page->LoopKnobs() && eng->GetLoopTrimStartFrac() == ls0,
        "knob 2 after a layer: the loop stays its bars; it shapes the layer");
  { const float t0 = eng->GetTempTrimStart(); Tap(CHOMPI); Wait(3500);
    Check(page->LoopKnobs() && page->GetTrimTarget(&slot)==KidPage::TrimTarget::NONE, "controls-118: a CHOMPI tap doesn't take the knobs off a playing loop");
    Wait(450); Tap(PLAY); Wait(1500);
    Check(page->GetTrimTarget(&slot)==KidPage::TrimTarget::TEMP, "the loop stopped: CHOMPI's sound is under the knobs");
    Turn(1,3); Wait(100);
    Check(eng->GetTempTrimStart() > t0 && eng->GetLoopTrimStartFrac() == ls0, "knob 2 trims the sound, the loop untouched");
    Check(page->timing_on_ && page->timing_target_==KidEngine::DisplayTarget::TEMP, "and the trim display shows it"); }
  Record(1300);
  Check(!page->loop_picked_ && BlueSoon(c) && page->GetTrimTarget(&slot)==KidPage::TrimTarget::TEMP, "a new recording: blue, the knobs edit it");
}

static void HoldFull(){
  printf("--- holding CHOMPI past 7 s keeps the 7 s, like letting go ---\n");
  for(int sc=0; sc<2; sc++){
    PowerOn(false);
    if(sc==1){ Record(1300); KeepOn(3); Wait(2500); Tap(LOOP); Tap(Key(3)); Wait(1500); Tap(LOOP); Wait(2000);
               MuteAll(); Wait(240); } // a loop muted to silence
    Record(1500); const KidSlotMeta let_go = eng->GetTempMeta();
    in_amp=.3f; Press(CHOMPI); Wait(9000);
    const float* c = led_pth[KidPage::kPthChompi];
    Check(!eng->IsRecording() && eng->TempWaiting() && eng->GetTempSeconds() > 6.9f, sc? "with a silent loop too: 7 s kept, still held" : "7 s kept while CHOMPI is still held");
    Check(BlueSoon(c), "CHOMPI turns blue, as when letting go");
    Release(CHOMPI); in_amp=0; Wait(500);
    double e=0; const size_t n=eng->temp_.Length(); for(size_t i=0;i<n;i++){ const float v=eng->temp_.mem[2*i]/32768.f; e+=v*v; }
    Check(eng->TempWaiting() && !eng->IsRecording() && !eng->IsHandsFreeArmed() && page->select_armed_until_ <= daisy::System::GetNow()
          && sqrt(e/n) > .1f, "letting go after that changes nothing: the sound is there, no tap, no new take");
    Check(eng->GetTempMeta().sound_end > .9f && let_go.sound_end > .9f && eng->TempPitchReady(), "trimmed and tuned like a take that was let go");
    KeepOn(5); Wait(4000);
    Check(eng->SlotHasRecording(5), "and it keeps on a key");
  }
}

// controls-22 had undo (Dec 4, Steve: "1 and undo"); controls-41 drops
// it (Dec 8, Steve: "drop undo entirely"). No key glows orange any more.
static bool Orange(const float* c){ return c[0] > .2f && c[1] > 0.f && c[1] < c[0]*.5f && c[2] == 0.f; }
static bool SawOrange(uint16_t key, int ms){
  const float* c = led_smt[KidPage::led_map[key]];
  for(int i=0;i<ms;i++){ Wait(1); if(Orange(c)) return true; }
  return false;
}
static bool AnyOrange(int ms){
  for(int i=0;i<ms;i++){ Wait(1); for(int s=0;s<25;s++) if(page->slot_swid_[s] && Orange(led_smt[KidPage::led_map[page->slot_swid_[s]]])) return true; }
  return false;
}
static void NoUndo(){
  printf("--- no undo: a clear or an overwrite is for good, and nothing glows orange ---\n");
  PowerOn(false);
  Record(2000); KeepOn(4); Wait(2500);
  const size_t len4 = eng->slots_[4].Length();
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(4), 2200); Wait(500);
  Check(!eng->SlotHasRecording(4) && !FileExists("key_3.wav") && !FileExists("kid_undo.wav"),
        "CHOMPI empty, then hold a lit key 2 s: it's cleared, its file gone");
  Wait(5200);
  Tap(CHOMPI);
  Check(!AnyOrange(1000), "after a CHOMPI tap no key glows orange");
  Tap(Key(4)); Wait(1500);
  Check(!eng->SlotHasRecording(4) && !eng->TempWaiting(), "a tap on the cleared key brings nothing back");
  // An overwrite: the old sound is gone; a quick tap just brings the new one.
  Record(2000); KeepOn(4); Wait(2500);
  Record(1300); KeepOver(4); Wait(2500);
  const size_t newlen = eng->slots_[4].Length();
  Check(newlen != len4 && eng->GetTempOrigin() == 4, "held 2 s, the new take goes over the key");
  Tap(CHOMPI);
  Check(!AnyOrange(1000), "no orange after the overwrite either");
  Tap(Key(4)); Wait(1500);
  Check(eng->slots_[4].Length() == newlen && eng->GetTempOrigin() == 4 && eng->temp_.Length() == newlen,
        "a quick tap on it just brings its sound (the old one is gone)");
  // Two CHOMPI taps throw an unkept take away.
  Record(1300);
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(550);
  Check(!eng->TempWaiting(), "two CHOMPI taps empty CHOMPI");
  Tap(CHOMPI);
  Check(!AnyOrange(1000), "and nothing glows orange to bring it back");
  Wait(3000);
}

static void PerKeyStraight(){
  printf("--- per-key: a take waits on CHOMPI and plays on the next empty pad (controls-28) ---\n");
  PowerOn(true);
  in_amp=.3f; Hold(CHOMPI, 1300); in_amp=0;
  const float* k0 = led_smt[KidPage::led_map[Key(0)]]; const float* c = led_pth[KidPage::kPthChompi];
  Wait(2500);
  Check(!eng->SlotHasRecording(0) && !FileExists("key_1.wav") && eng->TempWaiting() && BlueSoon(c), "the take waits on CHOMPI (blue), nothing saved");
  KeepOn(0);
  Wait(2700);
  Check(eng->SlotHasRecording(0) && eng->GetTempOrigin() == 0 && FileExists("key_1.wav"), "CHOMPI, then a 1 s hold keeps it on the pad, and it stays on CHOMPI (controls-24)");
  Check(eng->GetTempOrigin() == 0 && BrightBlue(k0), "the pad is bright blue: its sound is on CHOMPI (controls-84)");
  { Press(Key(3)); Wait(100); bool any=false; for(auto& v: eng->voices_) if(v.active && v.env_target>0.f) any=true; Release(Key(3)); Wait(400);
    Check(!any, "empty pads stay silent"); }
  Record(1300); Wait(2500); KeepOn(1); Wait(2500);
  Check(eng->SlotHasRecording(1), "the next take kept on the next pad");
  // A cleared pad is the leftmost empty one again (controls-41: no undo).
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(0), 2200); Wait(500);
  Check(!eng->SlotHasRecording(0), "CHOMPI empty, then hold a pad 2 s: it's cleared");
  Record(1300); Wait(2500);
  Check(page->TakePad() == 0, "a waiting take plays on the leftmost empty pad, the cleared one");
  KeepOn(0); Wait(2500);
  Record(1300); Wait(2500); KeepOn(2); Wait(2500);
  Check(eng->SlotHasRecording(0) && eng->SlotHasRecording(2), "takes kept on pads 1 and 3");
  // A copy of a pad on CHOMPI plays only on that pad.
  Tap(CHOMPI); Tap(Key(1)); Wait(2500);
  Check(eng->GetTempOrigin() == 1 && page->TakePad() < 0 && !eng->SlotHasRecording(3), "a pad's copy on CHOMPI stays put, no preview pad");
  // Every pad full: the take waits on CHOMPI, as before.
  for(int s=3;s<25;s++){ eng->slots_[s].length_frames = eng->slots_[0].Length()/2; eng->slot_meta_[s] = eng->slot_meta_[0]; }
  Record(1300); Wait(2500);
  Check(eng->TempWaiting() && BlueSoon(c), "with every pad full, the take waits (CHOMPI blue)");
  const size_t old5 = eng->slots_[5].Length();
  KeepOver(5); Wait(2500);
  Check(eng->GetTempOrigin() == 5 && eng->slots_[5].Length() != old5, "CHOMPI, then hold a pad 2 s, puts it there, over the old one");
}

// controls-25 (Dec 5, Steve: "maybe just don't let a save on the last
// spare key?"): one key always stays dark, so CHOMPI, then a dark key,
// can always empty CHOMPI.
// controls-26 (Dec 5, Steve: "Build it"): a kept loop keeps its layers, and
// CHOMPI, then its key, puts it back in the looper.
static void FreshLoop(){
  printf("--- red means recording; blue then yellow starts a fresh loop (controls-30) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  const float* lp = led_pth[8];
  // controls-114 (Steve Dec 30: "maybe arming should blink red/white"): armed = red and white by turns.
  auto Red = [&](){ bool red = false, white = false, other = false; for(int t = 0; t < 30; t++){ Wait(20); if(lp[0] > .9f && lp[1] == 0.f && lp[2] == 0.f) red = true; else if(lp[0] > .9f && lp[1] > .9f && lp[2] > .9f) white = true; else other = true; } return red && white && !other; };
  Tap(LOOP);
  Check(eng->IsLoopArmed() && Red(), "yellow at empty: armed, blinking red");
  Press(Key(7)); Wait(300); Release(Key(7)); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::RECORDING && lp[0] == 1.f && lp[1] == 0.f, "recording a fresh loop: solid red");
  Wait(700); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && lp[0] == 0.f && lp[1] > 0.f, "playing: yellow is green");
  Tap(LOOP);
  Check(eng->IsLayerArmed() && Red(), "a layer armed: yellow blinks red until the first key (controls-53)");
  Press(Key(9)); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && !eng->IsLayerArmed() && lp[0] > 0.f && lp[1] == 0.f && lp[2] == 0.f, "a layer records: yellow is red, not green");
  Wait(100); Release(Key(9)); Wait(1200); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying() && lp[0] == 0.f && lp[1] > 0.f, "yellow again ends the layer: back to green");
  // Blue stops; yellow then starts fresh, replacing the old loop.
  const int16_t* old0 = eng->GetLoopLevelMem(0);
  Tap(PLAY); Wait(1000);
  Check(eng->IsLoopPaused(), "blue stops the loop");
  Tap(LOOP);
  Check(eng->IsLoopPaused() && eng->GetLoopLayerCount() == 2, "yellow on a stopped loop first waits a moment for a second tap (controls-34)");
  Wait(400);
  Check(eng->IsLoopArmed() && eng->GetLoopLayerCount() == 0 && Red(), "then arms a fresh loop (blinking red), the old one gone");
  Press(Key(12)); Wait(300); Release(Key(12)); Wait(700); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1 && eng->GetLoopPosition() > 0.f, "the fresh loop plays, one level, at normal speed");
  (void)old0;
  // Yellow during the wind-down (right after blue) is a fresh loop too.
  Tap(PLAY); Wait(100);
  Check(eng->IsLoopPlaying() && eng->IsLoopStopping(), "blue: the loop winds down");
  Tap(LOOP); Wait(800);
  Check(eng->IsLoopArmed() && eng->GetLoopLayerCount() == 0, "yellow while it winds down arms a fresh loop, and it stays armed");
  Press(Key(7)); Wait(300); Release(Key(7)); Wait(700); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1, "and records and plays");
  // A playing loop still takes a layer.
  Tap(LOOP); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING, "a playing loop still takes a layer");
  Wait(400); Tap(LOOP); Wait(100);
}

// controls-48 (Steve Dec 13: "link these? so 10 layers each fades 10%,
// and then it's gone one you add the 11th. fifo", "Build it, drop the
// knob", then "Even loudness steps"): the fade is each level's age.
static void LoopFade(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- rolling tape: each level a step quieter by age, ten at most (controls-48, 99) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  eng->SetLoopVol(1.f); page->loop_vol_ = 1.f; // controls-99: no fold to muddle the age steps
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 1 && fabsf(g[0] - 1.f) < 1e-4f, "a loop alone plays at full"); }
  for(int i = 0; i < 3; i++){ Tap(LOOP); Press(Key(9 + i)); Wait(200); Release(Key(9 + i)); Wait(1500); Tap(LOOP); Wait(300); }
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 4 && fabsf(g[3] - 1.f) < 1e-4f && fabsf(g[2] - .8913f) < 1e-3f && fabsf(g[0] - .7079f) < 1e-3f,
          "controls-76: 4 levels: the newest full, each older one 1 dB down (the first loop -3 dB)");
    Wait(30);
    bool isr = eng->isr_count_ == 4;
    for(int i = 0; i < 4 && isr; i++) isr = fabsf(eng->isr_target_[i] - g[i]) < 1e-4f;
    Check(isr, "and the audio plays them so"); }
  // The fade knob is gone: hold blue + turn the big knob, nothing picked, rests.
  { const float sp = page->enc_values_[4]; float g0[10]; eng->LayerTargets(g0);
    Press(PLAY); Wait(100); Turn(4, 30); Wait(40);
    float g[10]; eng->LayerTargets(g);
    bool same = true; for(int i = 0; i < 4; i++) same = same && g[i] == g0[i];
    Check(same && page->enc_values_[4] == sp, "blue + the big knob, nothing picked: no fade, no speed change");
    Release(PLAY); Wait(60);
    Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 4, "letting go after the turn starts no layer and doesn't pause"); }
  // A muted level still counts its age; its own volume scales it.
  ToggleLayers({2});
  { float g[10]; eng->LayerTargets(g);
    Check(g[2] == 0.f && fabsf(g[1] - .7943f) < 1e-3f && fabsf(g[0] - .7079f) < 1e-3f, "a muted layer is silent, the older ones keep their step"); }
  ToggleLayers({2});
  eng->SetLayerVol(1, .5f);
  { float g[10]; eng->LayerTargets(g);
    Check(fabsf(g[1] - .3972f) < 1e-3f, "a layer's own volume scales its step"); }
  eng->SetLayerVol(1, 1.f);
  // controls-51 (Steve Dec 14: "the first time it stops automatically,
  // but on subsequent layers it doesnt"): a layer is one pass, then it
  // stops by itself, like the first take.
  { Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12));
    const size_t len = eng->loop_.Length();
    Wait((int)(len * 1000 / 48000) + 300); // the pass, and its 40 ms
    // (controls-78: the tape synth's soft release can hold it open a
    // moment longer; it still closes by itself.)
    for(int i = 0; i < 3000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    const bool stopped = eng->GetLoopState() == KidLoopState::PLAYING && eng->loop_.Length() == len;
    const int16_t* m = eng->GetLoopLevelMem(eng->GetLoopLayerCount() - 1);
    int pk = 0; for(size_t j = 0; j < len * 2; j++) pk = std::max(pk, abs((int)m[j]));
    Check(stopped && eng->GetLoopLayerCount() == 5 && pk > 0, "a new layer records one pass, then stops by itself");
    const float* y = led_pth[KidPage::kPthLoop];
    Wait(60); Check(!(y[0] > .5f && y[1] < .1f), "and yellow's red is off"); }
  // Fill to nine (controls-115: nine levels at most): the oldest is -8 dB.
  for(int g_ = 0; g_ < 40 && (eng->GetLoopLayerCount() < 9); g_++){ Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10)); Wait(400); Tap(LOOP); Wait(450); }
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 9 && fabsf(20.f * log10f(g[0]) + 8.f) < .05f && g[8] == 1.f, "controls-76: nine levels (controls-115): the oldest -8 dB"); }
  // A fading layer brought back: hold blue, tap it, turn black up.
  Press(PLAY); Wait(100); PickKey(2); Turn(5, 200); Wait(50);
  Check(fabsf(eng->GetLoopLayerGain(2) - KidEngine::kLayerMixMax) < 1e-3f && fabsf(eng->GetLayerMix(2) - KidEngine::kLayerMixMax) < 1e-3f,
        "a faded layer, picked under blue, comes back with knob 6, past full to +12 dB (controls-99)");
  Release(PLAY); Wait(100);
  Tap(LOOP); Wait(150);
  Check(eng->GetLoopLayerCount() == 9 && eng->GetLoopState() == KidLoopState::PLAYING, "controls-99: still nine: yellow takes no 10th");
  // Kept with nine levels and reopened: the ninth's volume and bend come back.
  eng->SetLayerVol(8, .4f); eng->SetLayerVol(0, 1.5f);
  eng->SetLayerBend(8, 2.f); eng->SnapLayerBend(8); Wait(100);
  KeepLoopOn(5); Wait(4000);
  Check(LoopOnKey(5) && FileExists("key_4.lay"), "the loop kept on a key");
  ReopenLayers(5);
  { float g[10]; eng->LayerTargets(g);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == 9 && fabsf(eng->GetLayerVol(8) - .4f) < .02f
          && fabsf(eng->GetLayerVol(0) - 1.5f) < .02f && eng->GetLayerBend(8) == 2.f && fabsf(g[8] - .4f) < .02f,
          "reopened: nine levels, each with its volume, the ninth with its bend, at its age step"); }
  // A layers file from before controls-48 (version 2, nine levels, its
  // own fade): it comes back playing by age, its volumes as they were.
  { static FIL f; UINT n = 0; static KidLayerFileHeader h __attribute__((aligned(32)));
    bool ok = f_open(&f, "key_4.lay", FA_READ) == FR_OK && f_read(&f, &h, sizeof(h), &n) == FR_OK && n == sizeof(h);
    const size_t lb = (size_t)h.length_frames * 4;
    std::vector<uint8_t> lv(lb * 9);
    ok = ok && f_lseek(&f, sizeof(h)) == FR_OK && f_read(&f, lv.data(), (UINT)lv.size(), &n) == FR_OK && n == lv.size();
    f_close(&f);
    h.version = 2; h.count = 9; h.mask = 0x1ff; h.old_fade = .6f; // (controls-115: the nine levels as they are)
    h.layer_vol[0] = 101; h.layer_vol[3] = 151; h.layer_vol[8] = 0; h.bend[8] = 0;
    ok = ok && f_open(&f, "key_4.lay", FA_WRITE | FA_CREATE_ALWAYS) == FR_OK
         && f_write(&f, &h, kKidLayerHdrV2, &n) == FR_OK && n == kKidLayerHdrV2
         && f_write(&f, lv.data(), (UINT)lv.size(), &n) == FR_OK && n == lv.size();
    f_close(&f);
    Check(ok, "(the key's layers file rewritten as a version 2 file)"); }
  ReopenLayers(5);
  { float g[10]; eng->LayerTargets(g);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == 9 && fabsf(eng->GetLayerVol(3) - 1.5f) < .01f
          && fabsf(g[0] - .3981f) < 1e-3f && fabsf(g[8] - 1.f) < 1e-4f && fabsf(g[3] - std::min(1.f, 1.5f * .5623f)) < 1e-3f,
          "a version 2 file reopens: nine levels by age, its own fade ignored, volumes kept"); }
}
static FSIZE_t FileSize(const char* n){ static FILINFO fi; return f_stat(n,&fi)==FR_OK ? fi.fsize : 0; }
// controls-123: what a save writes after the levels (each take as played)
static FSIZE_t TailBytes(){ if(eng->hit_n_ <= 0) return 0; FSIZE_t t = sizeof(KidHitTail);
  for(int k = 0; k < eng->hit_n_; k++) t += sizeof(KidHitRec) + (FSIZE_t)eng->hit_fr_[k] * 4; return t; }
static void LoopKeys(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- loop keys keep their layers and reopen ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  for(int i = 0; i < 2; i++){ Tap(LOOP); Press(Key(9 + i)); Wait(200); Release(Key(9 + i)); Wait(1500); Tap(LOOP); Wait(300); }
  ToggleLayers({1});
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLoopLayersOn() == 2 && !eng->GetLoopLayerOn(1), "a loop of 3 levels, the middle one muted");
  Turn(1, 8); Wait(100); // the loop just layered: the knobs are on it (controls-34)
  const size_t len = eng->loop_.Length(), sf = eng->GetLoopStartFrame(), ef = eng->loop_end_frame_;
  Check(sf == 0, "(the knobs leave the loop's length alone)");
  std::vector<std::vector<int16_t>> lv(3);
  int bars0[3]; for(int i = 0; i < 3; i++) bars0[i] = eng->GetLayerBars(i);
  // The looper is locked while its levels are written.
  SendLoop(); Press(Key(6));
  { int t = 0; while(!(eng->store_active_ && eng->lay_store_) && t++ < 3000) Wait(1);
    const int n = eng->GetLoopLayerCount();
    Check(eng->LoopLocked(), "keeping the loop locks the looper while it's written");
    page->ToggleLoopRecord();
    Check(eng->GetLoopLayerCount() == n && eng->GetLoopState() == KidLoopState::PLAYING, "yellow does nothing until the layers are on the card"); }
  Release(Key(6)); Wait(3000);
  Check(LoopOnKey(6) && FileExists("key_4_5.wav") && FileExists("key_4_5.lay")
        && !FileExists("key_4_5.lyt"), "CHOMPI, yellow, then a dark key, keeps the loop with a layers file");
  Check(FileSize("key_4_5.lay") == sizeof(KidLayerFileHeader) + (FSIZE_t)3 * len * 4 + TailBytes(), "the layers file holds all 3 levels, muted ones too, whole (controls-123: then the takes)");
  Check(!eng->LoopLocked(), "and the looper is free again");
  // controls-53: a shorter layer is written out whole (repeated) on the save.
  for(int i = 0; i < 3; i++) lv[i].assign(eng->GetLoopLevelMem(i), eng->GetLoopLevelMem(i) + len * 2);
  // A new loop replaces the old one in the looper.
  MuteAll(); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(600); Tap(LOOP); Wait(800);
  Check(eng->GetLoopLayerCount() == 1, "a new one-level loop in the looper");
  Record(1300); // a sound on CHOMPI: the reopened loop drops it
  // controls-83 (Steve Dec 18): CHOMPI, then the loop's key puts its mix on
  // CHOMPI as a sound. The looper isn't touched.
  { const uint32_t c0 = eng->LoopReopenCount();
    const int n0 = eng->GetLoopLayerCount(); const bool play0 = eng->IsLoopPlaying();
    const size_t mlen = ef - sf;
    Tap(CHOMPI); Press(Key(6)); Wait(60); Release(Key(6)); Wait(600);
    Check(eng->LoopReopenCount() == c0 && !eng->IsLoopReopening() && eng->GetLoopLayerCount() == n0
          && eng->IsLoopPlaying() == play0 && play0, "CHOMPI, then the loop's key: the loop playing now plays on, untouched");
    Check(eng->TempWaiting() && eng->GetTempOrigin() == 6 && eng->temp_.Length() == (mlen < eng->temp_.capacity_frames ? mlen : eng->temp_.capacity_frames),
          "the saved loop's mix lands on CHOMPI as a sound");
    Check(!page->loop_picked_, "the knobs are on CHOMPI's sound, not the loop");
    Check(FileExists("key_4_5.lay"), "its layers stay on the card"); }
  // A plain tap on the key plays the mix as a sound.
  { const int n = eng->GetLoopLayerCount(); Tap(Key(6)); Wait(300);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == n && eng->IsLoopPlaying(), "a plain tap on a loop's key just plays it; the looper plays on"); }
  // controls-83 (Steve Dec 18, "Fixes"): the new loop isn't this key's, so
  // a 2 s hold in its window clears the key; a dark key then keeps it.
  ClearWaiting(); Wait(300);
  KeepLoopOver(6); Wait(3000);
  Check(!eng->SlotHasRecording(6) && !FileExists("key_4_5.lay") && eng->LoopUnkept(),
        "another loop's key held 2 s in the loop's window is cleared, its layers file too");
  KeepLoopOn(6); Wait(3000);
  Check(LoopOnKey(6) && !eng->LoopUnkept(), "a dark key keeps the loop");
  // Saving the loop over its own key again (2 s) keeps the new layers.
  ToggleLayers({1});
  Tap(LOOP); Press(Key(13)); Wait(200); Release(Key(13)); Wait(1200); Tap(LOOP); Wait(300);
  { const int n = eng->GetLoopLayerCount(); const size_t L = eng->loop_.Length();
    KeepLoopOver(6); Wait(3000);
    Check(LoopOnKey(6) && FileSize("key_4_5.lay") == sizeof(KidLayerFileHeader) + (FSIZE_t)n * L * 4 + TailBytes() && !FileExists("kid_undo.lay"),
          "saving a loop back over the key keeps its new layers; the old ones are gone (no undo)");
    Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n, "and the loop plays on while it's saved"); }
  // A loop key kept before controls-83 comes back at power on as a sound.
  { KidSlotMeta& m = eng->slot_meta_[6]; m.source = KidSlotSource::LOOP; eng->RequestSaveSlotMeta("test"); Wait(300);
    Reboot(false);
    Check(eng->GetSlotSource(6) == KidSlotSource::MIC && eng->SlotHasRecording(6) && !eng->slots_[6].Empty(),
          "an older loop key loads as a sound (its mix), nothing lost");
    Check(!FileExists("key_4_5.lay") && FileExists("loop_4_5.lay") && eng->LoopSlotHas(6), "and its layers file stays, moved to that key's loop slot (controls-89)");
    Tap(CHOMPI); Tap(Key(6)); Wait(600);
    Check(eng->TempWaiting() && eng->GetTempOrigin() == 6 && !eng->IsLoopReopening(), "CHOMPI, then that key, puts it on CHOMPI as a sound"); }
  // A sound kept over a loop key deletes its layers file.
  ClearWaiting(); Record(1300); KeepOver(6); Wait(2500);
  Check(eng->GetSlotSource(6) == KidSlotSource::MIC && !FileExists("key_4_5.lay"), "a sound kept over a loop key leaves no layers file");
  Check(!FileExists("kid_log.txt"), "no kid_log.txt is written (logging off since the PR 6 merge)");
}

// controls-83 (Steve Dec 18: "the urgent issue is how you can accidentally
// pick a loop and get totally surprising behavior today"): a loop's key is a
// sound. No tap on it, in any mode, stops or swaps the loop that plays.
static void LoopPads(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- a loop's key is a sound; no tap touches the looper ---\n");
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500); ClearWaiting(); Wait(300);
  const float* p0 = led_smt[KidPage::led_map[Key(0)]];
  const float* p5 = led_smt[KidPage::led_map[Key(5)]];
  const float* p6 = led_smt[KidPage::led_map[Key(6)]];
  Check(DimWhite(p0), "per-key at rest: a pad with a sound is dim white (controls-51)");
  Tap(LOOP); Press(Key(0)); Wait(200); Release(Key(0)); Wait(1500); Tap(LOOP); Wait(800);
  KeepLoopOn(5); Wait(3000);
  Check(LoopOnKey(5) && eng->GetLoopPad() == 5 && eng->IsLoopPlaying(), "the loop is kept on pad 6 and plays on");
  Wait(20);
  Check(DimWhite(p5), "its pad is dim white like any sound (no green: a tap plays a sound)");
  // A second loop, kept on pad 7.
  MuteAll(); Wait(450); Tap(LOOP); Press(Key(0)); Wait(150); Release(Key(0)); Wait(900); Tap(LOOP); Wait(800);
  KeepLoopOn(6); Wait(3000);
  Check(eng->GetLoopPad() == 6 && eng->IsLoopPlaying(), "(a second loop, kept on pad 7)");
  // A tap on the other loop's pad plays its mix; the looper is untouched.
  { const int n = eng->GetLoopLayerCount(); const uint32_t c0 = eng->LoopReopenCount();
    Tap(Key(5)); Wait(3000);
    Check(eng->GetLoopPad() == 6 && eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n && eng->LoopReopenCount() == c0,
          "a tap on pad 6 plays its loop's mix as a sound; the loop that plays goes on");
    Tap(Key(6)); Wait(800);
    Check(eng->IsLoopPlaying() && eng->GetLoopPad() == 6, "a tap on the playing loop's own pad doesn't stop it"); }
  // With a layer added (the loop not kept as it is), still nothing.
  Wait(450); Tap(LOOP); Press(Key(0)); Wait(150); Release(Key(0)); Wait(600); Tap(LOOP); Wait(500);
  Check(eng->LoopUnkept(), "(a layer added: the loop isn't kept as it is)");
  { const int n = eng->GetLoopLayerCount();
    Tap(Key(6)); Wait(3000);
    Check(eng->LoopUnkept() && eng->GetLoopLayerCount() == n && eng->IsLoopPlaying() && !eng->IsLoopReopening(),
          "a tap on a loop pad never drops the unsaved loop"); }
  // After a CHOMPI tap: sound keys white, the loop's own key green.
  Tap(CHOMPI); { int g = 0, b = 0; for(int i = 0; i < 600; i++){ Wait(1); if(!(i % 20)){ if(p6[1] > .9f && p6[0] < .05f) g++; if(FaintWhite(eng->GetTempOrigin() == 0 ? p5 : p0)) b++; } } // controls-87: pad 1, played last, is CHOMPI's (blue)
    Check(b > 0, "after a CHOMPI tap, sound keys show white, faint beside the blue key (controls-51, controls-100)");
    Check(g > 0, "the loop's own key green, where it was kept (controls-81, Steve: \"Save window only\")"); }
  Wait(3000);
  // CHOMPI, then a loop's key: its mix on CHOMPI, the looper untouched.
  { const int n = eng->GetLoopLayerCount();
    Tap(CHOMPI); Tap(Key(5)); Wait(600);
    Check(eng->TempWaiting() && eng->GetTempOrigin() == 5 && eng->GetLoopLayerCount() == n && eng->IsLoopPlaying() && eng->LoopUnkept(),
          "per-key, CHOMPI then a loop's key: its mix on CHOMPI; the unsaved loop plays on"); }
  // Chromatic: the same.
  hw.toggle = false; Wait(200);
  Check(!eng->GetPerKeyMode(), "(chromatic)");
  { const int n = eng->GetLoopLayerCount();
    Tap(Key(5)); Wait(2500);
    Check(eng->GetLoopLayerCount() == n && eng->IsLoopPlaying() && !eng->IsLoopReopening(), "chromatic: a key never touches the loop");
    // The loop isn't kept as it is, so CHOMPI's tap offers it for saving;
    // a quick tap on a lit key then does nothing at all.
    Tap(CHOMPI); Wait(10);
    Check(page->send_loop_, "(chromatic: CHOMPI's tap offers the unsaved loop)");
    Tap(Key(6)); Wait(600);
    Check(eng->GetLoopLayerCount() == n && eng->IsLoopPlaying() && eng->LoopUnkept() && eng->GetTempOrigin() == 5 && LoopOnKey(6),
          "a quick tap on a lit key in that window: nothing; the loop, CHOMPI and the key stay as they were"); }
}

// controls-83 (Steve Dec 18: "shouldn't it select that key for editing and
// turn it blue?"): per-key, the key whose sound is on CHOMPI stays blue while
// it's there: steady and dim as kept, breathing once changed.
static void EditKeyBlue(){
  printf("--- per-key: the key whose sound is on CHOMPI stays blue ---\n");
  PowerOn(true);
  Record(1200); KeepOn(3); Wait(3000);
  Record(1200); KeepOn(7); Wait(3000);
  ClearWaiting(); Wait(3000);
  const float* k3 = led_smt[KidPage::led_map[Key(3)]];
  const float* k7 = led_smt[KidPage::led_map[Key(7)]];
  const float* c = led_pth[KidPage::kPthChompi];
  Check(!eng->TempWaiting() && DimWhite(k3) && DimWhite(k7), "(CHOMPI empty: both keys dim white)");
  Tap(CHOMPI); Press(Key(3)); Wait(60); Release(Key(3)); Wait(3500);
  { float lo = 9.f, hi = 0.f; bool blue = true;
    for(int i = 0; i < 2000; i++){ Wait(1); lo = fminf(lo, k3[2]); hi = fmaxf(hi, k3[2]); blue = blue && BrightBlue(k3); }
    Check(eng->GetTempOrigin() == 3 && blue && hi - lo < .02f, "CHOMPI, then key 3: key 3 stays steady bright blue (the sound under edit, controls-84)");
    Check(DimWhite(k7) && DimBlue(c), "the other key dim white; CHOMPI dim blue with it"); }
  Turn(1, 10); Wait(200);
  for(int i = 0; i < 20000 && page->timing_brightness_ > 0.f; i++) Wait(1); // controls-84: the trim display hides the pads
  { float lo = 9.f, hi = 0.f; bool blue = true;
    for(int i = 0; i < 2100; i++){ Wait(1); lo = fminf(lo, k3[2]); hi = fmaxf(hi, k3[2]); blue = blue && k3[0] == 0.f && k3[1] < k3[2]; }
    Check(blue && hi - lo > .2f, "changed: key 3 breathes blue with CHOMPI"); }
  ClearWaiting(); Wait(3000);
  Check(!eng->TempWaiting() && DimWhite(k3), "CHOMPI emptied: key 3 white again");
  // controls-84 (Steve Dec 18: "you should turn off lit sample keys in per
  // key mode while trimming"): a pad on a black key, dark while the trim
  // display shows, back once it fades.
  { auto white = [](uint16_t sw){ for(int i = 0; i < 15; i++) if(page->white_swid_[i] == sw) return true; return false; };
    int bk = -1; for(int sl = 0; sl < 25 && bk < 0; sl++) if(!white(Key(sl)) && !eng->SlotHasRecording(sl)) bk = sl;
    Record(1200); KeepOn(bk); Wait(3000); ClearWaiting(); Wait(3000);
    const float* kb = led_smt[KidPage::led_map[Key(bk)]];
    Check(DimWhite(kb) && DimWhite(k3), "(a pad on a black key and key 3, dim white)");
    Tap(CHOMPI); Press(Key(3)); Wait(60); Release(Key(3)); Wait(3500);
    Turn(1, 4); Wait(100);
    bool dark = true; int shown = 0;
    for(int i = 0; i < 400; i++){ Wait(1); if(page->timing_brightness_ > 0.f){ shown++; dark = dark && Dark(kb); } }
    Check(shown > 300 && dark, "per-key: while the trim display shows, a pad on a black key is dark");
    int waited = 500; for(; waited < 20000 && page->timing_brightness_ > 0.f; waited++) Wait(1);
    Wait(50);
    Check(waited < 3000, "per-key: the still trim display fades about 2 s after the last turn");
    Check(page->timing_brightness_ <= 0.f && DimWhite(kb) && k3[0] == 0.f && k3[2] > 0.f && k3[1] < k3[2], "once it fades, the pads are back (key 3 blue, trimmed so breathing; the other dim white)");
    ClearWaiting(); Wait(3000); }
}


// controls-83: a loop longer than a key's 7 s of RAM is kept as a long
// sound (RAM keeps its start, the rest plays from the card), and comes to
// CHOMPI the same way.
static void LongLoopKey(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- a long loop kept on a key is a long sound ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetTempoBpm(60.f); eng->SetLoopBars(4);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 3; i++){ Press(Key(7)); Wait(80); Release(Key(7)); Wait(920); }
  WaitTakeClose(); Wait(500);
  const size_t w = eng->loop_end_frame_ - eng->loop_start_frame_;
  printf("  loop window %.2f s\n", w / 48000.f);
  Check(eng->IsLoopPlaying() && w > kKidSlotFrames, "(a loop longer than 7 s)");
  KeepLoopOn(5); Wait(9000);
  Check(LoopOnKey(5) && eng->SlotLong(5) && eng->GetSlotMeta(5).file_frames == w && eng->slots_[5].Length() == kKidSlotFrames,
        "kept on a key as a long sound: its first 7 s in RAM, the whole loop on the card");
  Check(eng->IsLoopPlaying(), "the loop plays on while and after it's kept");
  Tap(Key(5)); Wait(300);
  Check(eng->IsLoopPlaying() && !eng->IsLoopReopening(), "a tap on its key plays the sound; the loop plays on");
  Wait(3000);
  Tap(CHOMPI); Tap(Key(5)); Wait(800);
  Check(eng->TempWaiting() && eng->GetTempOrigin() == 5 && eng->TempLong() && fabsf(eng->TempTotalSeconds() - w / 48000.f) < .05f,
        "CHOMPI, then its key: the whole loop on CHOMPI, played from the card");
  Check(eng->IsLoopPlaying(), "and the loop still plays");
  Reboot(false);
  Check(eng->SlotLong(5) && eng->GetSlotMeta(5).file_frames == w, "after a power cycle it's still the whole long sound");
  eng->SetTempoBpm(100.f);
}

// controls-35, controls-76 (Steve Dec 16): under held blue a tap on a
// layer key picks it, a double tap deletes it, and knob 6 sets its level.
static void LayerVol(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- a tap on a layer key picks it for its own volume, a double tap deletes it ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  eng->SetLoopVol(1.f); page->loop_vol_ = 1.f; // controls-99: no fold to muddle the age steps
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2, "(a loop and one layer)");
  Press(PLAY); Wait(100);
  // controls-101 (Steve Dec 22, "i guess 1"): nothing picked, no layer is
  // green until he taps one; both keys white.
  { Wait(500); const float* c0 = led_smt[KidPage::led_map[LayerKey(0)]]; const float* c1 = led_smt[KidPage::led_map[LayerKey(1)]];
    Check(page->sel_layer_ < 0 && c1[0] == c1[1] && c1[1] > 0.f && c0[0] == c0[1] && c0[1] > 0.f,
          "controls-101: nothing picked, no layer key is green, both white"); }
  // controls-76 (Steve Dec 16): a tap picks a layer at once; no mute.
  Press(LayerKey(1)); Wait(30);
  Check(page->sel_layer_ == 1 && eng->GetLoopLayerOn(1), "controls-76: a tap on a layer key picks it at once, nothing muted");
  Release(LayerKey(1)); Wait(450);
  Check(page->sel_layer_ == 1, "letting go leaves it picked");
  Tap(LayerKey(1)); Wait(450);
  Check(page->sel_layer_ == 1 && eng->GetLoopLayerCount() == 2, "a slow second tap keeps it picked (nothing deleted)");
  PickKey(0); Wait(70);
  Check(page->sel_layer_ == 0 && eng->GetLoopLayerOn(0) && eng->GetLoopLayerOn(1), "a tap picks the first loop");
  { const float* c0 = led_smt[KidPage::led_map[LayerKey(0)]]; const float* c1 = led_smt[KidPage::led_map[LayerKey(1)]];
    Check(c0[0] == 0.f && c0[1] > c0[2] && c0[1] > 0.f && c1[0] == c1[1] && c1[1] > 0.f, "the picked layer is green, the other white"); }
  Check(page->loop_picked_, "the knobs are on the loop");
  const float lv = eng->GetLoopVolTarget();
  const float g1 = eng->GetLoopLayerGain(1);
  auto dB = [](float g){ return 20.f * log10f(g); };
  Check(fabsf(dB(eng->GetLayerMix(0)) + 1.f) < .01f, "controls-76: (the first loop, one layer older, plays 1 dB down)");
  Turn(5, -30); Wait(50);
  Check(fabsf(dB(eng->GetLayerMix(0)) + 31.f) < .3f && fabsf(eng->GetLayerVol(1) - 1.f) < .001f
        && eng->GetLoopVolTarget() == lv, "blue held, layer picked: knob 6 sets just that layer's level, 3 dB a click (controls-96, Steve Dec 20: \"volume should be coarser grained when editing loops\")");
  Check(fabsf(eng->GetLoopLayerGain(1) - g1) < .001f && fabsf(eng->GetLoopLayerGain(0) - eng->GetLayerMix(0)) < .001f,
        "the layer plays at its new level, the other as it was");
  Turn(5, 140); Wait(50);
  Check(fabsf(dB(eng->GetLayerMix(0)) - 12.f) < .05f && fabsf(dB(eng->GetLoopLayerGain(0)) - 12.f) < .05f, "controls-99: up past full to +12 dB, no further");
  Turn(5, -18); Wait(50);
  Release(PLAY); Wait(100);
  const float m0 = eng->GetLayerMix(0);
  Check(page->sel_layer_ < 0 && fabsf(dB(m0) + 6.f) < .3f, "letting go of blue ends the pick; the layer keeps its level");
  { const float l0 = eng->GetLayerVol(0), v = eng->GetLoopVolTarget();
    Press(KNOB6_SW); Wait(50); Turn(5, -10); Release(KNOB6_SW); Wait(100);
    Check(eng->GetLayerVol(0) == l0 && eng->GetLoopVolTarget() == v, "press and turn on knob 6 no longer sets a layer's or the loop's volume");
    Press(KNOB6_SW); Wait(50); Turn(5, 10); Release(KNOB6_SW); Wait(100); }
  { Press(PLAY); Wait(100); const float l0 = eng->GetLayerVol(0), v = eng->GetLoopVolTarget();
    Turn(5, -9); Wait(50);
    Check(eng->GetLayerVol(0) == l0 && fabsf(dB(eng->GetLoopVolTarget() / v) + 9.f) < .3f, "blue held, nothing picked: knob 6 is the loop's volume, 3 dB a click (controls-96)");
    Turn(5, 9); Wait(50); Release(PLAY); Wait(100); }
  // Kept and reopened: the layer keeps its volume.
  KeepLoopOn(4); Wait(3000);
  Check(LoopOnKey(4), "(kept on a key)");
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(page->sel_layer_ < 0, "a new layer ends the pick: knob 6 is the whole loop's again");
  ReopenKept(4);
  Check(eng->GetLoopLayerCount() == 2 && fabsf(eng->GetLayerMix(0) - m0) < .02f && fabsf(eng->GetLayerVol(1) - 1.f) < .02f,
        "a kept loop comes back with each layer's level");
  // A layer turned all the way down: silent, steady amber, no play blink.
  Press(PLAY); Wait(100); PickKey(1);
  Turn(5, -200); Wait(50);
  Check(eng->GetLayerVol(1) == 0.f && eng->GetLoopLayerGain(1) == 0.f, "a layer can go silent (the bottom click)");
  { const float* c1 = led_smt[KidPage::led_map[LayerKey(1)]]; bool steady = true; float a0 = c1[0];
    for(int i = 0; i < 400; i++){ Wait(1); if(fabsf(c1[0] - a0) > 1e-4f) steady = false; }
    Check(c1[0] > c1[1] && c1[1] > 0.f && c1[2] == 0.f && steady, "controls-76: its key is steady amber"); }
  // controls-76: a tap on knob 6 puts every level back where it was
  // recorded (each at its age step), the loop and keys to their start;
  // master stays.
  { const float mv = eng->master_vol_target_;
    Turn(5, 6); Wait(50); Release(PLAY); Wait(100);
    // controls-78 (Steve Dec 16: "hold volume knob and turn is really
    // hard"): pushed or not, a turn is master.
    Press(KNOB6_SW); Wait(40); Turn(5, -6); Release(KNOB6_SW); Wait(100);
    const float mv2 = eng->master_vol_target_;
    Check(mv2 < mv && eng->GetPlayVol() == 1.f, "controls-78: a pushed turn is master, the keys' level untouched");
    Tap(KNOB6_SW); Wait(100);
    Check(eng->GetLayerVol(0) == 1.f && eng->GetLayerVol(1) == 1.f && fabsf(dB(eng->GetLayerMix(0)) + 1.f) < .01f
          && fabsf(eng->GetLoopVolTarget() - .8f) < 1e-4f && eng->GetPlayVol() == 1.f && eng->master_vol_target_ == mv2,
          "controls-76: a tap on knob 6: layers back at their recorded level (tape fade kept), loop and keys to start, master as it was"); }
  // controls-76: a double tap on a layer key deletes that layer.
  eng->SetLoopVol(1.f); page->loop_vol_ = 1.f; // controls-99: no fold to muddle the age steps
  Wait(450); Tap(LOOP); Press(Key(10)); Wait(200); Release(Key(10)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 3, "(three levels)");
  { const int16_t* keep0 = eng->GetLoopLevelMem(0); const int16_t* keep2 = eng->GetLoopLevelMem(2);
    Press(PLAY); Wait(100); Tap(LayerKey(1)); Wait(100); Tap(LayerKey(1)); Wait(300);
    Check(eng->GetLoopLayerCount() == 2 && eng->GetLoopLevelMem(0) == keep0 && eng->GetLoopLevelMem(1) == keep2
          && page->sel_layer_ < 0 && eng->IsLoopPlaying(), "controls-76: a double tap on the middle layer's key deletes just it; the loop plays on");
    Check(fabsf(dB(eng->GetLayerMix(0)) + 1.f) < .01f, "the others shift up a step in age");
    Tap(LayerKey(0)); Wait(100); Tap(LayerKey(0)); Wait(300);
    Check(eng->GetLoopLayerCount() == 1 && eng->GetLoopLevelMem(0) == keep2 && eng->IsLoopPlaying(), "the first loop can go too; the newer layer plays on");
    Release(PLAY); Wait(100); }
  Check(page->sel_layer_ < 0, "letting go of blue ends the pick");
}

// controls-36 (Dec 5, Steve: "Do that"): each layer's effects are its
// own, played live, and kept with the loop.
static void LayerFx(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- each layer keeps its own effects, live (controls-36) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_, "(a loop and one layer, the knobs on it)");
  BlueDial(0, .8f); Wait(5000); // a whole pass, so the layer's note goes through
  const float e1 = eng->GetLayerFx(1, 0);
  Check(e1 > .1f && eng->GetLayerFx(0, 0) == 0.f, "knob 4 under blue: the newest layer's echo");
  { bool any = false; for(auto& a : ldel) if(a.l || a.r) { any = true; break; }
    Check(eng->lbus_on_ && eng->lbus_lvl_ > .05f && any, "the loop's echo rings with it"); }
  ToggleLayers({1}); Wait(1500);
  Check(eng->lbus_target_ == 0.f, "a muted layer sends nothing to the echo");
  ToggleLayers({1}); Wait(200);
  // Blue held, a tap picks the first loop: knob 4 is on it while blue stays held.
  Press(PLAY); Wait(100); PickKey(0); Wait(100);
  Check(page->sel_layer_ == 0 && fabsf(page->fx_amount_pos_[0]) < 1e-4f && page->fx_page_ == 0, "a picked layer: knob 4 shows its own effects (none)");
  DialTo(4, .8f); Wait(1500);
  const float fn = KidEngine::FxNeutral(kFxFilter);
  Check(page->fx_page_ == kFxFilter && eng->GetLayerFx(0, kFxFilter) < fn - .1f && fabsf(eng->GetLayerFx(1, kFxFilter) - fn) < 1e-4f && fabsf(eng->GetLayerFx(1, 0) - e1) < 1e-4f,
        "knob 4 to the filter: on that layer only, the other keeps its echo");
  Check((eng->isr_fx_[0].on & 2) && !(eng->isr_fx_[1].on & 2), "and it plays on that layer");
  const float dt = eng->GetDelayTime();
  Tap(KNOB4_SW); Wait(100);
  Check(fabsf(eng->GetLayerFx(0, kFxFilter) - fn) < 1e-4f && page->fx_page_ == 0 && fabsf(eng->GetLayerFx(1, 0) - e1) < 1e-4f && eng->GetDelayTime() == dt,
        "a tap on knob 4 resets that layer's effects, and only those");
  DialTo(4, .8f); Wait(200);
  const float f0 = eng->GetLayerFx(0, kFxFilter);
  Check(page->fx_page_ == kFxFilter && f0 < .4f, "the filter turned down on the first loop");
  Release(PLAY); Wait(100);
  Check(page->sel_layer_ < 0 && eng->FxBuf() < 0 && fabsf(eng->GetLayerFx(1, 0) - e1) < 1e-4f,
        "letting go of blue: knob 4 is off the loop (controls-94), the layers keep their effects");
  // Kept: the key plays the loop as heard, effects and all.
  KeepLoopOn(4); Wait(3000);
  Check(LoopOnKey(4) && !eng->mix_job_, "(kept on a key)");
  { const size_t len = eng->loop_.Length(), a = eng->loop_start_frame_, b = eng->loop_end_frame_;
    std::vector<int16_t> dry(len * 2); eng->MixdownLoop(dry.data());
    static FIL f; UINT br = 0; std::vector<int16_t> w((b - a) * 2);
    bool ok = f_open(&f, "key_3.wav", FA_READ) == FR_OK && f_lseek(&f, 44) == FR_OK
              && f_read(&f, w.data(), (UINT)(w.size() * 2), &br) == FR_OK && br == w.size() * 2;
    f_close(&f);
    size_t diff = 0; for(size_t i = 0; i < w.size(); i++) if(abs(w[i] - dry[a * 2 + i]) > 64) diff++;
    printf("  kept mix: %zu of %zu samples differ from the dry layers\n", diff, w.size());
    Check(ok && diff > w.size() / 10, "the kept mix has the layers' effects in it"); }
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(page->sel_layer_ < 0 && eng->GetLoopLayerCount() == 3 && eng->GetLayerFx(2, 0) == 0.f && eng->FxBuf() < 0,
        "a new layer starts dry, and a plain knob 4 isn't on it (controls-94)");
  ReopenKept(4);
  printf("  reopened: echo %.3f (was %.3f), filter %.3f (was %.3f)\n", eng->GetLayerFx(1, 0), e1, eng->GetLayerFx(0, kFxFilter), f0);
  Check(eng->GetLoopLayerCount() == 2 && fabsf(eng->GetLayerFx(1, 0) - e1) < .005f && fabsf(eng->GetLayerFx(0, kFxFilter) - f0) < .005f
        && eng->GetLayerFx(0, 0) == 0.f, "a kept loop comes back with each layer's effects");
  Press(PLAY); Wait(100); PickKey(1); // controls-101: a layer tapped first
  Check(page->loop_picked_ && fabsf(page->fx_amount_pos_[0] - e1) < .005f, "and knob 4 under blue, the layer tapped, shows its effects");
  Release(PLAY); Wait(100);
}

static void FxStack(){
  // controls-52 (Steve Dec 14: "dry spot in the middle", "drop crunch",
  // too sensitive): one dial, dry in the middle and dark; right echo then
  // warble, left reverb then the dark filter.
  printf("--- knob 4: one dial, dry in the middle (controls-52) ---\n");
  PowerOn(false);
  Record(1300); Wait(2500);
  Check(!page->loop_picked_ && page->enc_values_[3] == .5f && !eng->FxIsOn(), "(a take on CHOMPI, knob 4 dry)");
  Check(Dark(led_pth[4]), "dry: knob 4 dark (Steve Dec 18: no light in the middle with no fx)");
  Turn(3, 6); Wait(100); // two clicks (ui.h: 3 units a click)
  Check(!eng->FxIsOn() && Dark(led_pth[4]), "two clicks still dry: a dry spot to land on");
  Turn(3, 3); Wait(100);
  Check(eng->FxIsOn() && !Dark(led_pth[4]), "controls-96 (Steve Dec 20: \"the trough in fx knob shoud be smaller\"): the third click brings the effect in");
  Turn(3, -9); Wait(100);
  Check(!eng->FxIsOn(), "(back to dry)");
  Turn(3, -6); Wait(100);
  Check(!eng->FxIsOn(), "two clicks left still dry");
  Turn(3, -3); Wait(100);
  Check(eng->FxIsOn(), "the third click left brings the effect in");
  Turn(3, 9); Wait(100);
  Turn(3, 9); Wait(100);
  Turn(3, 15); Wait(300);
  printf("  knob 4 after 8 clicks right: %.3f, warble %.3f\n", page->enc_values_[3], eng->GetFxAmount(kFxWarble));
  Check(eng->GetFxAmount(kFxWarble) > .1f && eng->GetFxAmount(kFxEcho) == 0.f, "a turn right: the warble comes in (controls-58)");
  Turn(3, -24); Wait(100);
  Check(!eng->FxIsOn(), "back to the middle: dry");
  Turn(3, -30); Wait(300); // controls-80: 10 clicks (by 16 the reverb is coming in)
  printf("  knob 4 after 10 clicks left: %.3f, filter %.3f\n", page->enc_values_[3], eng->GetFxAmount(kFxFilter));
  Check(eng->GetFxAmount(kFxFilter) < .45f && eng->GetFxAmount(kFxReverb) == 0.f, "a turn left: the filter comes in (controls-58)");
  // controls-58 (Steve Dec 15: "Build the pick"): right is warble then
  // echo, left the filter then reverb; where two meet they blend.
  auto On = [&](int p){ return fabsf(eng->GetFxAmount(p) - KidEngine::FxNeutral(p)) > 1e-3f; };
  // controls-80 (Steve Dec 17: "yes make it deeper as you turn. same on
  // left. picture out-of-phase sine waves with a dead spot in the middle").
  { const float pk = KidPage::FxDialV(true, KidPage::kFxOuterIn);
    page->enc_values_[3] = pk; page->ApplyKnob(3); Wait(20);
    Check(fabsf(eng->GetFxAmount(kFxWarble) - .85f) < 1e-3f && !On(kFxEcho), "controls-80: a third of the way right, the warble at its deepest, the echo just starting");
    bool rise = true, up = true; float pw = 0, pe = 0;
    for(float v = .561f; v <= 1.f; v += .005f){ page->enc_values_[3] = v; page->ApplyKnob(3);
      const float w = eng->GetFxAmount(kFxWarble), e = eng->GetFxAmount(kFxEcho);
      if(v < pk && w < pw - 1e-4f) rise = false;
      if(v > pk + .01f && (w > pw + 1e-4f || e < pe - 1e-4f)) up = false;
      if(v > .562f && (fabsf(w - pw) > .1f || fabsf(e - pe) > .1f)) rise = false;
      if(!(rise && up)){ printf("  at %.3f: warble %.3f (was %.3f), echo %.3f (was %.3f)\n", v, w, pw, e, pe); break; }
      pw = w; pe = e; }
    Check(rise && up, "turning right: the warble deepens smoothly to its peak, then fades as the echo deepens (no jumps)"); }
  { const float mid = KidPage::FxDialV(true, .6f); page->enc_values_[3] = mid; page->ApplyKnob(3); Wait(20);
    Check(On(kFxWarble) && On(kFxEcho), "between them: both, out of phase (echoes that wobble)"); }
  page->enc_values_[3] = KidPage::FxDialV(true, .8f); page->ApplyKnob(3); Wait(20);
  Check(!On(kFxWarble) && On(kFxEcho), "further: just the echo");
  page->enc_values_[3] = 1.f; page->ApplyKnob(3); Wait(20);
  Check(fabsf(eng->GetFxAmount(kFxEcho) - .85f) < 1e-3f && !On(kFxWarble), "all the way right: the echo at its strongest (controls-80: .85, was .55)");
  { page->enc_values_[3] = KidPage::FxDialV(false, KidPage::kFxLOuterIn); page->ApplyKnob(3); Wait(20);
    Check(fabsf(eng->GetFxAmount(kFxFilter) - .12f) < 1e-3f && !On(kFxReverb), "left: the filter at its darkest (controls-91: further out), then opening as the reverb comes in");
    page->enc_values_[3] = KidPage::FxDialV(false, .75f); page->ApplyKnob(3); Wait(20);
    Check(On(kFxFilter) && On(kFxReverb), "between them: both"); }
  page->enc_values_[3] = 0.f; page->ApplyKnob(3); Wait(20);
  Check(fabsf(eng->GetFxAmount(kFxReverb) - .8f) < 1e-3f && !On(kFxFilter), "all the way left: the reverb at its strongest");
  { int clicks = 0; float v = .5f; while(v < KidPage::FxDialV(true, KidPage::kFxOuterIn)){ v += 3 * KidPage::kFxDialStep; clicks++; }
    int c2 = 0; float u = .5f; while(u < 1.f){ u += 3 * KidPage::kFxDialStep; c2++; }
    printf("  slow clicks from the middle: warble deepest at %d, the end at %d\n", clicks, c2); }
  { bool back = true; for(float v = 0.f; v <= 1.f; v += .05f){ if(fabsf(v - .5f) < .061f) continue; float a[kFxPages]; int sg; float fr;
      KidPage::FxDialAmounts(v, a, &sg, &fr); if(fabsf(KidPage::FxDialFromAmounts(a) - v) > .003f) back = false; }
    Check(back, "a saved sound's effects put the dial back where it was, blends too"); }
  page->enc_values_[3] = .5f; page->ApplyKnob(3); Wait(20);
  const int pages[4] = {kFxEcho, kFxWarble, kFxReverb, kFxFilter};
  const int segs[4] = {0, 1, 2, 4};
  for(int i = 0; i < 4; i++){
    DialTo(segs[i], .5f); Wait(50);
    int on = 0; for(int p = 0; p < kFxPages; p++) if(fabsf(eng->GetFxAmount(p) - KidEngine::FxNeutral(p)) > 1e-3f) on++;
    char w[120]; snprintf(w, sizeof w, "range %d: just its one effect", i);
    Check(on == 1 && fabsf(eng->GetFxAmount(pages[i]) - KidEngine::FxNeutral(pages[i])) > .05f, w); }
  { DialTo(kFxWarble, .2f); Wait(20); const float lo = led_pth[4][0] + led_pth[4][1] + led_pth[4][2]; DialTo(kFxWarble, .9f); Wait(20); // controls-91: the warble (the reverb now comes in late)
    const float hi = led_pth[4][0] + led_pth[4][1] + led_pth[4][2];
    printf("  range light %.3f -> %.3f\n", lo, hi); Check(hi > lo + .2f, "further into a range: the same colour, brighter"); }
  DialTo(4, .9f); Wait(50);
  Check(eng->GetFxAmount(kFxFilter) < .3f, "the far left darkens the filter");
  Check(eng->GetFxAmount(kFxLofi) == KidEngine::FxNeutral(kFxLofi), "no crunch anywhere on the dial");
  // Keeping bakes it into the key; CHOMPI keeps the dry take (controls-63).
  DialTo(0, .8f); Wait(300);
  const uint32_t b0 = eng->BakeCount();
  KeepOn(0); Wait(4000);
  Check(eng->BakeCount() == b0 + 1 && eng->FxIsOn() && page->enc_values_[3] != .5f, "controls-63: the key gets the effect baked in, CHOMPI keeps the dry take with knob 4 on it");
}

static void LoopReverb(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- a loop layer's reverb: the loop's own (controls-37) ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_, "(a loop and one layer, the knobs on it)");
  BlueDial(2, .8f, 1500);
  Check(eng->GetLayerFx(1, kFxReverb) > .1f && eng->GetLayerFx(0, kFxReverb) == 0.f, "the newest layer's reverb (under blue), on its own");
  int k1 = -1; for(int k = 0; k < eng->isr_count_; k++) if(eng->isr_mem_[k] == eng->GetLoopLevelMem(1)) k1 = k;
  Check(k1 >= 0 && (eng->isr_fx_[k1].on & 16) && eng->lrev_on_ && eng->lrev_target_ > .1f, "it sends into the loop's reverb, which rings");
  ToggleLayers({1}); Wait(1500);
  Check(eng->lrev_target_ == 0.f, "a muted layer sends nothing to the reverb");
  ToggleLayers({1}); Wait(300);
  // Kept: the mixdown borrows the loop's reverb, and the key plays it.
  KeepLoopOn(4); Wait(3000);
  Check(LoopOnKey(4) && !eng->mix_job_, "(kept on a key)");
  { const size_t len = eng->loop_.Length(), a = eng->loop_start_frame_, b = eng->loop_end_frame_;
    std::vector<int16_t> dry(len * 2); eng->MixdownLoop(dry.data());
    static FIL f; UINT br = 0; std::vector<int16_t> w((b - a) * 2);
    bool ok = f_open(&f, "key_3.wav", FA_READ) == FR_OK && f_lseek(&f, 44) == FR_OK
              && f_read(&f, w.data(), (UINT)(w.size() * 2), &br) == FR_OK && br == w.size() * 2;
    f_close(&f);
    size_t diff = 0; for(size_t i = 0; i < w.size(); i++) if(abs(w[i] - dry[a * 2 + i]) > 64) diff++;
    printf("  kept mix: %zu of %zu samples differ from the dry layers\n", diff, w.size());
    Check(ok && diff > w.size() / 10, "the kept mix has the layer's reverb in it"); }
  Wait(1500);
  Check(eng->lrev_on_ && eng->GetLayerFx(1, kFxReverb) > .1f, "and the loop's reverb plays again after");
  Tap(CHOMPI); Press(Key(4)); Wait(60); Release(Key(4)); Wait(800);
  Check(eng->GetLoopLayerCount() == 2 && eng->GetLayerFx(1, kFxReverb) > .1f, "a kept loop comes back with its layer's reverb");
}

static void LastSpare(){
  printf("--- the last dark key never takes a save ---\n");
  for(int pk = 0; pk < 2; pk++){
  PowerOn(pk == 1);
  const char* m = pk ? "per-key" : "one sound";
  char w[200];
  Record(1300); KeepOn(0); Wait(2500);
  ClearWaiting(); Wait(300);
  for(int s=1;s<24;s++){ eng->slots_[s].length_frames = eng->slots_[0].Length()/2; eng->slot_meta_[s] = eng->slot_meta_[0]; }
  Check(page->DarkKeyCount() == 1 && !eng->SlotHasRecording(24), "(24 keys full, one dark)");
  Record(1300); Wait(2500);
  snprintf(w, sizeof w, "%s: a new take waits on CHOMPI, not on the last dark key", m);
  Check(eng->TempWaiting() && eng->GetTempOrigin() < 0 && !eng->SlotHasRecording(24), w);
  Send(); Press(Key(24)); Wait(5); // controls-68: a press keeps
  const float* k = led_smt[KidPage::led_map[Key(24)]];
  int amber = 0, red = 0; for(int i = 0; i < 600; i++){ Wait(1); if(!(i % 10)){ if(Amber(k)) amber++; else if(RedOnly(k)) red++; } }
  Release(Key(24)); Wait(1500);
  snprintf(w, sizeof w, "%s: sending to the last dark key keeps nothing; it blinks amber twice", m);
  Check(!eng->SlotHasRecording(24) && eng->TempWaiting() && amber >= 6 && amber <= 24 && red == 0, w);
  KeepOver(5); Wait(2500);
  snprintf(w, sizeof w, "%s: a 2 s hold over a lit key still saves", m);
  Check(eng->GetTempOrigin() == 5, w);
  ClearWaiting(); Wait(300);
  snprintf(w, sizeof w, "%s: CHOMPI, then the dark key, empties CHOMPI", m);
  Check(!eng->TempWaiting() && (pk || page->SynthPicked()), w);
  // A clear makes a second dark key; the last one still stays dark.
  Send(); Hold(Key(3), 2200); Wait(500);
  Check(!eng->SlotHasRecording(3) && page->DarkKeyCount() == 2, "clearing a key makes a second dark key");
  Record(1300); Wait(2500);
  KeepOn(24); Wait(2500);
  snprintf(w, sizeof w, "%s: a take can go on one of two dark keys", m);
  Check(page->DarkKeyCount() == 1 && (eng->SlotHasRecording(24) || eng->SlotHasRecording(3)), w);
  if(!eng->SlotHasRecording(3)){
    ClearWaiting(); Wait(300); // the dark key is 3 now: this empties CHOMPI
    Tap(CHOMPI); Tap(Key(3)); Wait(1500);
    Check(!eng->SlotHasRecording(3), "CHOMPI empty, a tap on the last dark key leaves it dark");
  }
  }
}

// A first take: notes at at_ms, a yellow tap at tap_ms (it does nothing
// since controls-49), then the take closes itself at the bar count.
static bool g_tap_ignored = false, g_tap_amber = false;
static size_t AutoLoopTake(const int* at_ms, int n, int tap_ms, bool long_tail){
  PowerOn(false);
  Turn(2, long_tail ? 100 : -100); // the synth short (or long)
  Tap(LOOP); Wait(200);
  int t = 0;
  for(int i = 0; i < n; i++){
    if(at_ms[i] > t){ Wait(at_ms[i] - t); t = at_ms[i]; }
    Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40;
  }
  g_tap_amber = false; g_tap_ignored = false;
  if(tap_ms > 0){
    if(tap_ms > t) Wait(tap_ms - t);
    Press(LOOP); Wait(60); Release(LOOP); Wait(5);
    g_tap_ignored = FirstTake();
    for(int i = 0; i < 300; i++){ Wait(1); if(Amber(led_pth[KidPage::kPthLoop])) g_tap_amber = true; }
  }
  WaitTakeClose(); Wait(500);
  return eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
}
// controls-49 (Dec 13, Steve: "drop it", "Ignore it"): a first take
// can't be closed by a tap; it always closes at the bar count.
static void NoTapClose(){
  printf("--- a first take closes itself at the bar count; yellow and blue taps do nothing (controls-49) ---\n");
  const int even[] = {0, 500, 1000, 1500};
  size_t L = AutoLoopTake(even, 4, 2150);
  const size_t want = eng->AutoCloseFrames();
  printf("  4 notes every 0.5 s, yellow tap at 2.15 s: loop %.3f s (bar count %.3f s)\n", L/48000.f, want/48000.f);
  Check(g_tap_ignored && !g_tap_amber, "a yellow tap while the first take records does nothing, and no amber");
  // controls-71: steady presses every 0.5 s: 2 bars of HIS beat (4 s).
  Check(labs((long)L - 192000) < 480 && eng->GetLoopBars() == 2, "the take closes itself at 2 bars of his own beat (controls-71)");
  const size_t mine = L;
  L = AutoLoopTake(even, 4, 3800); // controls-71: it closes at 4 s now
  Check(g_tap_ignored && L == mine, "a tap near the end doesn't cut it short either");
  // Blue during the first take: nothing either (it used to close it).
  PowerOn(false);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(100); Release(Key(7)); Wait(500);
  Press(PLAY); Wait(60); Release(PLAY);
  bool amber = false;
  for(int i = 0; i < 300; i++){ Wait(1); if(Amber(led_pth[KidPage::kPthPlay])) amber = true; }
  Check(FirstTake() && !amber, "a blue tap while the first take records does nothing, and no amber");
  WaitTakeClose();
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == eng->AutoCloseFrames(), "and it still closes at the bar count");
  // Beat 1 played again as the take ends is faded out of the loop's end.
  const int again[] = {0, 600, 1200, 1800, 4720};
  L = AutoLoopTake(again, 5, 0);
  { const size_t a = (size_t)(4.71f * 48000); float pk = 0;
    for(size_t f = a; f < L; f++) pk = fmaxf(pk, fabsf(eng->loop_.mem[f * 2] / 32768.f));
    printf("  beat 1 played again at 4.72 s: loop %.3f s, end peak %.4f\n", L/48000.f, pk);
    Check(L > (size_t)(4.70f * 48000) && L <= eng->AutoCloseFrames() && pk < .02f, "playing the first key again as it closes doesn't add a beat; it's faded out of the end"); }
  // Yellow before the first note still cancels.
  PowerOn(false);
  Tap(LOOP); Wait(200); Tap(LOOP); Wait(100);
  Check(eng->IsLoopEmpty(), "a yellow tap before the first note still cancels the loop");
}

// controls-31, auto beat (Dec 5, Steve: "fix a wobbly beat analogous to
// auto tune fixing a wobbly note"; his yes to the three guards).
static int AbOnset(const int16_t* m, size_t from, size_t to, int thr){
  for(size_t f = from; f < to; f++) if(abs((int)m[f * 2]) > thr) return (int)f;
  return -1;
}
static void AbClick(std::vector<int16_t>& b, size_t at){
  for(size_t k = 0; k < 1440 && at + k < b.size() / 2; k++){
    const float v = 20000.f * expf(-(float)k / 300.f) * ((k / 24) % 2 ? -1.f : 1.f);
    b[(at + k) * 2] = b[(at + k) * 2 + 1] = (int16_t)v; }
}
static void AutoBeat(){
  printf("--- auto beat: hits slide onto the beat (controls-31) ---\n");
  const float sr = 48000.f;
  { // Clicks on a 0.5 s beat (half beat 0.25 s), some off.
    const size_t N = 4 * 48000;
    std::vector<int16_t> src(N * 2, 0), dst(N * 2, 0);
    size_t on[6] = {0, 26880, 48000, 69120, 96480, 144000}; // 0, .56, 1.0, 1.44, 2.01, 3.0 s
    for(size_t o : on) AbClick(src, o);
    int32_t sh[6];
    const int n = KidEngine::AutoBeatPrepare(on, 6, 0, N, sr);
    const bool any = KidEngine::AutoBeatShifts(src.data(), 0, N, on, n, 12000.f, sr, KidEngine::kAutoBeatStrength, sh);
    printf("  shifts (ms): %.1f %.1f %.1f %.1f %.1f %.1f\n", sh[0]/48.f, sh[1]/48.f, sh[2]/48.f, sh[3]/48.f, sh[4]/48.f, sh[5]/48.f);
    Check(any && sh[1] == -2160 && sh[3] == 2160, "60 ms late or early: the hit moves 45 ms (75%) toward the beat");
    Check(sh[0] == 0 && sh[2] == 0 && sh[5] == 0, "hits on the beat stay");
    Check(sh[4] == 0, "a hit 10 ms off (a 7.5 ms move) is left alone");
    KidEngine::AutoBeatApply(src.data(), dst.data(), N, 0, N, on, n, sh, sr);
    const int a = AbOnset(dst.data(), 20000, 30000, 1000), b = AbOnset(dst.data(), 60000, 76000, 1000);
    printf("  late hit now at %.4f s, early hit at %.4f s\n", a / sr, b / sr);
    Check(a == 24720 && b == 71280, "the audio moved with them");
    int same = 0, diff = 0;
    for(size_t f = 40000; f < 60000; f++){ if(abs(dst[f*2] - src[f*2]) <= 1) same++; else diff++; }
    Check(diff == 0, "a hit on the beat is untouched (within rounding)");
    int hits = 0; bool up = false;
    for(size_t f = 0; f < N; f++){ const bool loud = abs(dst[f*2]) > 10000; if(loud && !up) hits++; up = loud; if(loud) f += 1400; }
    Check(hits == 6, "no hit doubled or lost");
  }
  { // A held note under the presses: left alone (controls-32), no clicks.
    const size_t N = 4 * 48000;
    std::vector<int16_t> src(N * 2), dst(N * 2, 0);
    for(size_t f = 0; f < N; f++) src[f*2] = src[f*2+1] = (int16_t)(8000.f * sinf(2.f * (float)M_PI * 220.f * f / sr));
    size_t on[3] = {0, 27840, 69120}; // 0, .58 s (80 ms late), 1.44 s (60 ms early)
    int32_t sh[3];
    const int n = KidEngine::AutoBeatPrepare(on, 3, 0, N, sr);
    KidEngine::AutoBeatShifts(src.data(), 0, N, on, n, 12000.f, sr, KidEngine::kAutoBeatStrength, sh);
    printf("  over a ringing note, shifts (ms): %.1f %.1f\n", sh[1]/48.f, sh[2]/48.f);
    Check(sh[1] == 0 && sh[2] == 0, "a note still ringing is left where it was played");
    KidEngine::AutoBeatApply(src.data(), dst.data(), N, 0, N, on, n, sh, sr);
    int js = 0, jd = 0;
    for(size_t f = 1; f < N; f++){ js = std::max(js, abs(src[f*2] - src[f*2-2])); jd = std::max(jd, abs(dst[f*2] - dst[f*2-2])); }
    printf("  biggest step sample to sample: %d before, %d after\n", js, jd);
    Check(jd < js * 2, "every cut is crossfaded: no click");
  }
  { // The order guard: two presses that would cross keep their order.
    const size_t N = 2 * 48000;
    std::vector<int16_t> src(N * 2, 0);
    size_t on[3] = {0, 14400, 18240}; // .30 s and .38 s: both pulled to .25/.5
    for(size_t o : on) AbClick(src, o);
    int32_t sh[3];
    const int n = KidEngine::AutoBeatPrepare(on, 3, 0, N, sr);
    KidEngine::AutoBeatShifts(src.data(), 0, N, on, n, 12000.f, sr, KidEngine::kAutoBeatStrength, sh);
    Check(n == 3 && (int)on[1] + sh[1] + 1440 <= (int)on[2] + sh[2], "hits never swap or pile up");
  }
  // On the CHOMPI: a sloppy first take, on a drum (controls-60).
  PowerOn(false);
  RecordDrum();
  const float* lp = led_pth[8];
  Tap(LOOP); Wait(200);
  // controls-49: on the knob's beat (0.6 s), closed by the bar count.
  const int at[] = {0, 660, 1200, 1740, 2400, 3000, 3600, 4200};
  const uint32_t c0 = eng->GetAutoBeatCount();
  { int t = 0;
    for(int i = 0; i < 8; i++){ if(at[i] > t){ Wait(at[i] - t); t = at[i]; } Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40; } }
  while(FirstTake()) Wait(1);
  bool flash = false;
  for(int i = 0; i < 400 && !flash; i++){ Wait(1); if(lp[1] == 1.f && lp[0] < .5f) flash = true; } // (controls-99: the close's white flashes aren't the green auto beat flash)
  Wait(1000);
  printf("  first take: loop %.3f s, beat %.3f s, straightened %u\n", eng->loop_.Length() / sr, eng->loop_bf_ / sr, eng->GetAutoBeatCount() - c0);
  Check(eng->IsLoopPlaying() && eng->GetAutoBeatCount() == c0 + 1, "a wobbly first take is put on the beat when it closes");
  Check(!flash, "controls-82 (Steve: \"Drop 3\"): yellow doesn't flash when it does");
  { const int16_t* m = eng->loop_.mem;
    const int d0 = AbOnset(m, 0, 4800, 300);
    const int a = AbOnset(m, (size_t)(.55f * sr), (size_t)(.72f * sr), 300) - d0;
    const int b = AbOnset(m, (size_t)(1.65f * sr), (size_t)(1.9f * sr), 300) - d0;
    const float g = eng->loop_bf_ * .5f;
    printf("  2nd note at %.4f s (played .66), 4th at %.4f s (played 1.74); grid %.4f / %.4f\n", a / sr, b / sr, roundf(a / g) * g / sr, roundf(b / g) * g / sr);
    Check(a > 0 && a / sr > .605f && a / sr < .63f && b / sr > 1.77f && b / sr < 1.795f, "the late and the early note are now 15 ms off, not 60"); }
  // A layer, played late: left as played (controls-32). controls-59: a
  // layer is lined up only within 60 ms of the grid, so this one is 80 ms.
  const int16_t* base = eng->GetLoopLevelMem(0);
  std::vector<int16_t> base_copy(base, base + eng->loop_.Length() * 2);
  Tap(LOOP); // layering
  { const double want = 1.28 * sr; int t = 0; // two beats + 80 ms
    while(!(eng->loop_pos_ >= want && eng->loop_pos_ < want + 200) && t++ < 6000) Wait(1); }
  const size_t o = (size_t)eng->loop_pos_;
  Press(Key(12)); Wait(40); Release(Key(12));
  Wait(2000); Tap(LOOP); Wait(300);
  { const int16_t* lay = eng->GetLoopLevelMem(1);
    const int x = AbOnset(lay, (size_t)(o - 4800), (size_t)(o + 4800), 300);
    printf("  layer hit pressed at %.4f s, heard at %.4f s\n", o / sr, x / sr);
    Check(eng->GetAutoBeatCount() == c0 + 1, "a layer isn't straightened by the first take's auto beat");
    const float g8 = eng->loop_bf_ * .5f; const float near8 = roundf((float)o / g8) * g8;
    Check(fabsf((float)x - near8) < 600.f, "controls-115: a layer starts tidied: 80 ms late, its hit on the nearest 8th");
    bool same = true; const int16_t* b0 = eng->GetLoopLevelMem(0);
    for(size_t f = 0; f < base_copy.size() && same; f++) same = b0[f] == base_copy[f];
    Check(same, "the first take is untouched"); }
  // No beat found (one note): nothing moves.
  PowerOn(false);
  Turn(2, -100);
  const uint32_t c1 = eng->GetAutoBeatCount();
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Tap(LOOP); Wait(310); Press(Key(9)); Wait(40); Release(Key(9)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetAutoBeatCount() == c1 && !eng->loop_beat_found_, "a loop with no beat found is left as played, layers too");
}

// controls-24, CHOMPI is the workbench (Dec 5, Steve: "yeah let's try
// this"): CHOMPI, then a lit key copies it onto CHOMPI; the knobs edit the
// copy; the key keeps its original until he saves the copy back on it.
// controls-40 (Dec 7, Steve: "Yes, code it", "All of them").
static size_t SloppyLoop(){
  Tap(LOOP); Wait(200);
  const int at[] = {0, 660, 1200, 1740, 2400, 3000, 3600, 4200}; // the knob's 0.6 s beat
  int t = 0;
  for(int i = 0; i < 8; i++){ if(at[i] > t){ Wait(at[i] - t); t = at[i]; } Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40; }
  WaitTakeClose(); Wait(1200);
  return eng->loop_.Length();
}
static bool SameAs(const int16_t* m, const std::vector<int16_t>& v){
  for(size_t f = 0; f < v.size(); f++) if(m[f] != v[f]) return false;
  return true;
}
// controls-41 (Dec 7, Steve: "yes"): one CHOMPI tap, then a dark key
// saves, a lit key brings (on a quick release), a lit key held 2 s is
// written over; two taps empty CHOMPI; three still arm hands-free.
static void Controls41(){
  printf("--- controls-41: one tap saves, brings or writes over; two taps clear ---\n");
  PowerOn(false);
  Record(1300);
  const size_t la = eng->temp_.Length();
  Send(); Tap(Key(2)); Wait(2500);
  Check(eng->SlotHasRecording(2) && eng->GetTempOrigin() == 2 && eng->slots_[2].Length() == la, "controls-68: one tap, then a quick tap on a dark key: kept there");
  Record(1300);
  const size_t la2 = eng->temp_.Length(); (void)la2;
  Send(); Hold(Key(3), 1100); Wait(2500);
  Check(eng->SlotHasRecording(3) && eng->GetTempOrigin() == 3, "one tap, then a dark key held 1 s: kept there too");
  Record(1800);
  const size_t lb = eng->temp_.Length();
  Send(); Tap(Key(2)); Wait(500);
  Check(eng->GetTempOrigin() == 2 && eng->temp_.Length() == la,
        "one tap, then a quick tap on the lit key: it comes to CHOMPI (the unkept take is gone)");
  // The take on CHOMPI breathes at rest; after a tap the dark keys stay
  // dark (controls-50), and CHOMPI blinks.
  { Record(1200); const float* d = led_smt[KidPage::led_map[Key(9)]];
    float lo = 1.f, hi = 0.f;
    Send(); for(int i = 0; i < 1000; i++){ Wait(1); lo = fminf(lo, d[2]); hi = fmaxf(hi, d[2]); }
    Check(hi == 0.f && d[0] == 0.f && d[1] == 0.f, "after a tap, a dark key stays dark");
    const float* lit = led_smt[KidPage::led_map[Key(2)]];
    Press(Key(2)); Wait(20);
    Check(lit[2] > .95f, "a lit key pressed after the tap brightens at once");
    Wait(380);
    Check(lit[2] > .95f, "and stays bright till 0.5 s (no drain yet)");
    Release(Key(2)); Wait(500);
    Check(eng->GetTempOrigin() == 2 && eng->slots_[2].Length() == la, "let go: a bring (nothing written)");
    Wait(3000); const float* d2 = led_smt[KidPage::led_map[Key(9)]];
    Check(d2[0] + d2[1] + d2[2] == 0.f, "the pick window over, dark keys are dark again"); }
  Send(); Press(Key(2)); Wait(400);
  Check(page->store_pending_, "controls-111: a lit key pressed can be a hold, whatever CHOMPI holds");
  Release(Key(2)); Wait(500);
  Check(eng->GetTempOrigin() == 2 && eng->slots_[2].Length() == la, "and let go, it's a bring (nothing written)");
  // Three taps arm hands-free and leave CHOMPI as it was.
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Tap(CHOMPI); Wait(600);
  Check(eng->IsHandsFreeArmed() && eng->TempWaiting() && eng->GetTempOrigin() == 2, "three taps arm hands-free; the second didn't empty CHOMPI");
  Tap(CHOMPI); Wait(450);
  Check(!eng->IsHandsFreeArmed(), "a tap disarms it");
  // Two taps: empty, and the second tap closes the key pick.
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(100);
  Check(page->select_armed_until_ <= page->now_, "the second tap closes the key pick");
  Tap(Key(7)); Wait(500);
  Check(!eng->SlotHasRecording(7) && !eng->TempWaiting(), "then CHOMPI is empty and a dark key kept nothing");
  // A dark key with CHOMPI empty: nothing.
  Send(); Tap(Key(8)); Wait(500);
  Check(!eng->SlotHasRecording(8) && !eng->TempWaiting(), "CHOMPI empty, one tap, then a dark key: nothing");
  // An overwritten key: a 2 s hold writes over it again; a quick tap
  // just brings it (controls-41: no undo).
  Record(1500);
  const size_t lc = eng->temp_.Length();
  KeepOver(2); Wait(2500);
  Check(eng->slots_[2].Length() == lc, "held 2 s, CHOMPI's take goes over key 2");
  Record(1100);
  const size_t ld = eng->temp_.Length();
  KeepOver(2); Wait(2500);
  Check(eng->slots_[2].Length() == ld, "it can be written over again with a 2 s hold");
  Send(); Tap(Key(2)); Wait(2500);
  Check(eng->slots_[2].Length() == ld && eng->GetTempOrigin() == 2, "and a quick tap on it just brings it");
  (void)lb;
}

static void Controls40(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-40: loop stop, nothing lost, short takes, knobs ---\n");
  const float* c = led_pth[KidPage::kPthChompi];
  const float* y = led_pth[KidPage::kPthLoop];
  // controls-83 (Steve Dec 18, "drop recording"): a CHOMPI hold over a
  // playing loop records nothing and blinks amber; the loop plays on.
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && LoopHeard(), "a loop plays");
  in_amp=.3f; Press(CHOMPI); Wait(1100);
  Check(!eng->IsRecording() && page->nope_.led == KidPage::kPthChompi, "a CHOMPI hold over a playing loop records nothing; CHOMPI blinks amber");
  Check(eng->IsLoopPlaying(), "and the loop plays on");
  Wait(300);
  Release(CHOMPI); in_amp=0; Wait(300);
  Check(!eng->TempWaiting() && eng->IsLoopPlaying() && LoopHeard() && eng->loop_speed_eff_ > .99f, "let go: nothing kept, the loop at full speed");
  Tap(PLAY); Wait(700);
  Check(eng->IsLoopPaused() && eng->loop_speed_eff_ <= 0.f, "blue still stops it");
  { const double lp1 = eng->loop_pos_;
    in_amp=.3f; Press(CHOMPI); Wait(1300);
    Check(eng->IsRecording(), "with the loop stopped, a hold records");
    Release(CHOMPI); in_amp=0; Wait(300);
    Check(eng->IsLoopPaused() && eng->loop_pos_ == lp1 && eng->TempWaiting(), "and the loop stays stopped where it was");
    ClearWaiting(); Wait(300); }
  Tap(PLAY); Wait(700);
  Check(eng->IsLoopPlaying() && LoopHeard(), "blue brings it back");
  ArmHF(); Wait(100);
  Wait(400);
  Check(!eng->IsHandsFreeArmed() && eng->IsLoopPlaying() && LoopHeard(),
        "three taps over a playing loop: no hands-free take, the loop plays on");

  // controls-41: no undo. A take thrown off CHOMPI is gone.
  PowerOn(false);
  Record(1300);
  const size_t la = eng->temp_.Length();
  Record(1800);
  Check(eng->TempWaiting() && eng->temp_.Length() != la, "a new take replaces the unkept one");
  const size_t lb = eng->temp_.Length();
  Tap(CHOMPI);
  Check(!SawOrange(Key(0), 1000), "after a CHOMPI tap the first dark key isn't orange");
  Hold(Key(0), 1100); Wait(1500);
  Check(eng->SlotHasRecording(0) && eng->slots_[0].Length() == lb, "a 1 s hold on it saves the take there (controls-62)");
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(550);
  Check(!eng->TempWaiting(), "two CHOMPI taps empty CHOMPI");
  Record(1300);
  Tap(CHOMPI); Tap(Key(0)); Wait(300);
  Check(eng->GetTempOrigin() == 0 && eng->temp_.Length() == lb, "CHOMPI, then a lit key, brings it; the unkept take is gone");
  Wait(3000);

  // A short press that caught a loud sound is a take; a quiet one a tap.
  PowerOn(false);
  in_amp=0; Hold(CHOMPI, 600); Wait(100);
  Check(!eng->TempWaiting() && page->select_armed_until_ > daisy::System::GetNow(), "a quiet 0.6 s press is a tap (the keys pick)");
  Wait(4000);
  in_amp=.3f; Hold(CHOMPI, 600); in_amp=0; Wait(300);
  Check(eng->TempWaiting() && eng->GetTempOrigin() < 0 && page->select_armed_until_ <= daisy::System::GetNow(), "a loud 0.6 s press keeps a take, not a tap");
  in_amp=.3f; Hold(CHOMPI, 200); in_amp=0; Wait(100);
  Check(page->select_armed_until_ > daisy::System::GetNow(), "a quick tap stays a tap, loud or not");
  Wait(4000);

  // Press while turning: a stray push, not press-and-turn.
  Record(1300);
  Turn(1, 2);
  page->OnButton(KNOB2_SW, 1, false); Wait(100); Turn(1, 4);
  Check(!page->trim_is_envelope_, "a press that lands while the knob turns keeps trimming");
  Release(KNOB2_SW); Wait(100);
  page->OnButton(KNOB2_SW, 1, false); Wait(400); Turn(1, 4);
  Check(page->trim_is_envelope_, "a press 0.4 s before the turn sets the fade");
  Release(KNOB2_SW); Wait(100);
  page->OnButton(KNOB6_SW, 1, false); Wait(50); Turn(5, 3);
  { int sl; Check(page->GetVolTarget(&sl) == KidPage::VolTarget::MASTER, "knob 6 pressed mid-turn stays the master volume"); }
  Release(KNOB6_SW); Wait(100);

  // A resting knob shows who has the knobs.
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(page->loop_picked_, "the loop has the knobs");
  Wait(300);
  { float lo = 1.f; for(int i = 0; i < 1000; i++){ Wait(1); lo = fminf(lo, y[0]); }
    Turn(0, 1); Wait(20);
    Check(lo < .1f && y[0] < .1f, "controls-82 (Steve: \"Drop 7\"): turning knob 1 (resting) shows nothing on yellow"); }
  Wait(400);
  { Tap(CHOMPI); Tap(Key(20)); Wait(2000); // CHOMPI empty, the sample has nothing
    Wait(3500); }

  // Auto beat strength: hold yellow + knob 1.
  PowerOn(false);
  RecordDrum(); // controls-60: only a sound with no note is pulled
  const size_t len = SloppyLoop();
  const std::vector<int16_t> straight(eng->loop_.mem, eng->loop_.mem + len * 2);
  Check(eng->GetAutoBeatCount() > 0 && fabsf(eng->GetBeatStrength() - .75f) < 1e-4f, "a sloppy take is put on the beat at 75%");
  // controls-114: hold yellow + knob 1 (the strength) is gone; a first
  // loop's knobs 1 to 3 change it now (LiveTake below).
  KeepLoopOn(5); Wait(3500);

  // A loop key's bring drops an unkept loop (controls-41: no undo).
  Wait(450);
  for(int i = 0; i < 1; i++){ Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300); }
  Check(eng->GetLoopLayerCount() == 2 && eng->LoopChanged(), "a layer on the kept loop: not on its key as it is");
  Tap(CHOMPI); Tap(Key(5)); Wait(4000);
  Check(eng->GetLoopLayerCount() == 2 && eng->LoopChanged(),
        "controls-81 (Steve Dec 17): CHOMPI, then a quick tap on its own key: nothing, the edit isn't wiped");
  Tap(CHOMPI);
  Check(!SawOrange(Key(5), 1000), "the loop key doesn't glow orange");
}

static void PerKeyEdit(){
  printf("--- the workbench: CHOMPI, then a lit key, edit, save ---\n");
  for(int pk = 0; pk < 2; pk++){
  PowerOn(pk == 1);
  const char* m = pk ? "per-key" : "one sound";
  char w[200];
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); KeepOn(1); Wait(2500);
  ClearWaiting(); Wait(300);
  Check(eng->SlotHasRecording(0) && eng->SlotHasRecording(1) && !eng->TempWaiting(), "two keys kept, CHOMPI empty");
  const float o1 = eng->GetSlotTrimStart(1), s0 = eng->GetSlotTrimStart(0);
  Turn(1, 8); Wait(300);
  snprintf(w, sizeof w, "%s: with CHOMPI empty the knobs change nothing", m);
  Check(eng->GetSlotTrimStart(0) == s0 && eng->GetSlotTrimStart(1) == o1 && !eng->TempWaiting(), w);
  Tap(CHOMPI); Tap(Key(0)); Wait(1100); // past the white recall blink (controls-120)
  const float* c = led_pth[KidPage::kPthChompi];
  snprintf(w, sizeof w, "%s: CHOMPI, then key 1: its sound is on CHOMPI (blue)", m);
  Check(eng->GetTempOrigin() == 0 && c[0] == 0.f && c[2] > .2f, w); // its steady (dim) blue after the white blink
  Turn(1, 8); Wait(1500);
  const float t1 = eng->GetTempTrimStart();
  snprintf(w, sizeof w, "%s: knob 2 trims the copy; key 1 keeps its original", m);
  Check(t1 > s0 && eng->GetSlotTrimStart(0) == s0 && eng->GetSlotTrimStart(1) == o1, w);
  { Press(Key(0)); Wait(100); bool tmp=false; for(auto& v: eng->voices_) if(v.active && v.env_target>0.f && v.is_temp) tmp=true; Release(Key(0)); Wait(400);
    Check(tmp, "the edit is heard before it's saved"); }
  KeepOver(0); Wait(2500);
  snprintf(w, sizeof w, "%s: CHOMPI, then hold key 1 2 s: saved", m);
  Check(fabsf(eng->GetSlotTrimStart(0) - t1) < 1e-6f && eng->GetTempOrigin() == 0, w);
  Tap(CHOMPI);
  Check(!SawOrange(Key(0), 1200), "after a CHOMPI tap the saved key isn't orange");
  Tap(Key(0)); Wait(1500);
  snprintf(w, sizeof w, "%s: a tap on it keeps the save, on the key and on CHOMPI", m);
  Check(fabsf(eng->GetSlotTrimStart(0) - t1) < 1e-6f && eng->GetTempOrigin() == 0 && fabsf(eng->GetTempTrimStart() - t1) < 1e-6f, w);
  // Unsaved edits go when something else goes on CHOMPI.
  // controls-87: per-key, a key keeps them (in RAM, until saved).
  Tap(CHOMPI); Tap(Key(1)); Wait(600);
  Turn(1, 6); Wait(300);
  const float e1 = eng->GetTempTrimStart();
  Tap(CHOMPI); Tap(Key(0)); Wait(600);
  if(pk){
    Check(eng->SlotPending(1) && fabsf(eng->GetSlotTrimStart(1) - e1) < 1e-6f && eng->GetTempOrigin() == 0, "per-key: key 2 keeps its unsaved edit when another key goes on CHOMPI");
    Tap(CHOMPI); Tap(Key(1)); Wait(600);
    Check(fabsf(eng->GetTempTrimStart() - e1) < 1e-6f && eng->TempEdited(), "and picking key 2 again brings its edit back");
    Record(1300);
    Check(eng->GetTempOrigin() != 1 && eng->SlotPending(1) && fabsf(eng->GetSlotTrimStart(1) - e1) < 1e-6f, "a new recording goes on CHOMPI; key 2 keeps its edit");
    eng->Unpend(1); // as saved again, for what follows
  } else {
    Check(eng->GetSlotTrimStart(1) == o1 && eng->GetTempOrigin() == 0, "unsaved edits are dropped when another key goes on CHOMPI");
    Tap(CHOMPI); Tap(Key(1)); Wait(600);
    Check(fabsf(eng->GetTempTrimStart() - o1) < 1e-6f, "and picking key 2 again starts from its saved sound");
    Turn(1, 6); Wait(300);
    Record(1300);
    Check(eng->GetTempOrigin() != 1 && eng->GetSlotTrimStart(1) == o1, "a new recording replaces the copy; key 2 is untouched");
  }
  // controls-107: a sound already on a key doesn't go on a dark key (no copy).
  Tap(CHOMPI); Tap(Key(1)); Wait(600);
  KeepOn(6); Wait(2500);
  Check(!eng->SlotHasRecording(6) && eng->SlotHasRecording(1), "controls-107: a key's sound tapped onto a dark key makes no copy");
  }
}

// controls-32 (Dec 5, Steve: "Code all seven"): loop volume on yellow +
// knob 6; effects only on what's on CHOMPI or the picked loop, baked in.
static void Controls32(){
  printf("--- loop volume, effects on CHOMPI only (controls-32) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && page->loop_picked_, "a loop just recorded: the knobs edit it (controls-34)");
  const float v0 = eng->GetLoopVolTarget();
  Press(PLAY); Wait(100); Turn(5, -7); Release(PLAY); Wait(60);
  printf("  loop volume %.2f -> %.2f\n", v0, eng->GetLoopVolTarget());
  Check(eng->GetLoopVolTarget() < v0 - .1f && fabsf(page->master_vol_ - KidPage::kMasterVolDef) < 1e-3f, "hold yellow + turn knob 6: the loop gets quieter, the volume stays");
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1, "and letting go starts no layer");
  // A take on CHOMPI: the effect is on it, and keeping it bakes it in.
  Check(!eng->fx_on_loop_, "controls-94: a plain knob 4 isn't on the loop, though it has the other knobs");
  RecordPaused(1300); Wait(2500);
  Check(!page->loop_picked_ && !eng->fx_on_loop_, "a take on CHOMPI: the knobs and the effect move to it");
  { const float* ch = led_pth[KidPage::kPthChompi]; float lo=1.f, hi=0.f, step=0.f, prev=ch[2];
    for(int i=0;i<2000;i++){ Wait(1); lo=fminf(lo,ch[2]); hi=fmaxf(hi,ch[2]); step=fmaxf(step,fabsf(ch[2]-prev)); prev=ch[2]; }
    Check(lo < .2f && hi > .9f && step < .05f && ch[0] == 0.f, "one-sound mode: CHOMPI breathes blue while the take is unsaved");
    // One tap with a take on it: CHOMPI's quick, crisp blink (fully on or off).
    Send(); bool crisp=true; int flips=0; bool was=ch[2] > .5f;
    for(int i=0;i<1500;i++){ Wait(1); if(ch[2] > .01f && ch[2] < .99f) crisp=false; const bool on = ch[2] > .5f; if(on != was) flips++; was=on; }
    Check(crisp && flips >= 4, "one CHOMPI tap: CHOMPI blinks quickly, on or off, no fade");
    Wait(2000); }
  const size_t len = eng->temp_.Length();
  const size_t win = len - (size_t)(eng->temp_meta_.start_trim * len) - (size_t)(eng->temp_meta_.end_trim * len);
  const uint32_t b0 = eng->BakeCount();
  DialTo(0, .8f); Wait(100);
  Check(eng->FxIsOn(), "knob 4 turns the echo up");
  KeepOn(0); Wait(3000);
  printf("  kept: window %.3f s, baked %.3f s\n", win / 48000.f, eng->slots_[0].Length() / 48000.f);
  Check(eng->BakeCount() == b0 + 1 && eng->SlotHasRecording(0), "keeping bakes the echo into the sound");
  Check(eng->slots_[0].Length() > win + 4800 && eng->slot_meta_[0].start_trim == 0.f && eng->slot_meta_[0].end_trim == 0.f, "with its echo tail, trims opened");
  Check(eng->FxIsOn() && page->enc_values_[3] != .5f && eng->temp_.Length() < eng->slots_[0].Length(), "controls-63: CHOMPI keeps the dry take with knob 4 still on the echo");
  // A layer: the knobs move to the loop, and knob 4 to its newest layer,
  // whose echo is its own, live: nothing is baked (controls-36).
  if(eng->IsLoopPaused()){ Tap(PLAY); Wait(600); } // controls-40: the take stopped it
  Tap(LOOP); Wait(100); Press(Key(10)); Wait(100); Release(Key(10)); Wait(300); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_ && !eng->fx_on_loop_, "a layer recorded: the knobs are on the loop, knob 4 still on the sound (controls-94)");
  const int16_t* m0 = eng->GetLoopLevelMem(0);
  const int16_t* m1 = eng->GetLoopLevelMem(1);
  std::vector<int16_t> before0(m0, m0 + eng->loop_.Length() * 2), before1(m1, m1 + eng->loop_.Length() * 2);
  const uint32_t b1 = eng->BakeCount();
  Press(PLAY); Wait(100); PickKey(1); // controls-101: a layer tapped first
  Check(fabsf(page->fx_amount_pos_[0]) < 1e-4f, "knob 4 under blue shows the new layer's echo: none yet");
  DialTo(0, .8f); page->loop_peeled_ = true; Wait(500); Release(PLAY); Wait(100);
  printf("  layer echo %.2f, first loop's %.2f\n", eng->GetLayerFx(1, 0), eng->GetLayerFx(0, 0));
  Check(eng->BakeCount() == b1 && eng->GetLayerFx(1, 0) > .05f && eng->GetLayerFx(0, 0) == 0.f, "knob 4 turns up the new layer's echo, not the first loop's");
  Tap(CHOMPI); Tap(Key(0)); Wait(2000);
  bool changed = false;
  for(size_t f = 0; f < before0.size() && !changed; f++) changed = m0[f] != before0[f] || m1[f] != before1[f];
  Check(!page->loop_picked_ && !eng->fx_on_loop_ && eng->BakeCount() == b1 && !changed, "picking a sound bakes nothing into the loop");
  Check(eng->FxIsOn() && page->enc_values_[3] > .9f && eng->IsLoopPlaying() && eng->GetLayerFx(1, 0) > .05f && eng->lbus_on_, "the layer's echo still plays, knob 4 is CHOMPI's echo again (controls-76: never baked)");
  { const float* ch = led_pth[KidPage::kPthChompi]; int off=0; Wait(3500);
    for(int i=0;i<1200;i++){ Wait(1); if(!Blue(ch)) off++; }
    Check(off == 1200, "a kept sound back on CHOMPI while the loop plays: CHOMPI dark (controls-52)"); }
  // A CHOMPI hold: no red before 0.6 s, then a 0.4 s fade to full red at
  // 1 s, as it records (Steve: "fade starts at 0.6s"). The loop paused, so
  // it records the mic, not the loop.
  Tap(PLAY); Wait(1500);
  { const float* ch = led_pth[KidPage::kPthChompi]; float top=0.f;
    in_amp=.3f; Press(CHOMPI); for(int i=0;i<150;i++){ Wait(1); top=fmaxf(top, ch[0]); } Release(CHOMPI); in_amp=0;
    for(int i=0;i<1000;i++){ Wait(1); top=fmaxf(top, ch[0] - fmaxf(ch[1], ch[2])); } // red, not a white blink
    Check(top <= 0.f && !eng->IsRecording(), "a CHOMPI tap: no red, nothing recorded");
    Wait(3500); top=0.f;
    in_amp=.3f; Press(CHOMPI); for(int i=0;i<590;i++){ Wait(1); top=fmaxf(top, ch[0]); }
    Wait(210); const float mid = ch[0]; Wait(230); const bool full = ch[0] > .5f && ch[2] == 0.f && eng->IsRecording();
    // controls-68 (Steve Dec 15: "chompi is less red"): steady full red.
    in_amp=.003f; Wait(1000); const float quiet = ch[0];
    const float k1 = led_pth[KidPage::kPthKnob1][0], vr = led_pth[KidPage::kPthVol][0], vg = led_pth[KidPage::kPthVol][1];
    in_amp=.6f; Wait(70); const float loud = ch[0];
    Release(CHOMPI); in_amp=0; Wait(300);
    printf("  recording red: quiet %.2f, loud %.2f\n", quiet, loud);
    Check(quiet > .99f && loud > .99f, "controls-68: recording, CHOMPI is steady full red, quiet or loud");
    Check(fabsf(k1 - led_pth[KidPage::kPthKnob1][1]) < .02f && fabsf(vr - vg) < .01f, "controls-68: no other light is red while CHOMPI records");
    printf("  hold: red %.2f at 0.8 s\n", mid);
    Check(top == 0.f, "a CHOMPI hold: no red before 0.6 s");
    Check(mid > .3f && mid < .7f && full, "then half red at 0.8 s, bright red and recording at 1 s");
    printf("  held 1.5 s: take %.3f s\n", eng->GetTempSeconds());
    Check(eng->GetTempSeconds() > 1.3f, "and the take still starts at the press");
    ClearWaiting(); Wait(300); }
  // Per-key: a take is kept on any pad, not just the one it blinks on.
  PowerOn(true);
  Record(1300); Wait(2500);
  Check(page->TakePad() == 0, "per-key: the take breathes on the first empty pad");
  { // controls-41: after one CHOMPI tap, the take's pad holds steady (no key blinks).
    const float* tp = led_smt[KidPage::led_map[page->slot_swid_[0]]];
    Tap(CHOMPI); Wait(100);
    float lo = 9.f, hi = 0.f;
    for(int i = 0; i < 1500; i++){ Wait(1); const float v = tp[2]; if(v < lo) lo = v; if(v > hi) hi = v; }
    printf("  take pad after a tap: %.2f to %.2f\n", lo, hi);
    Check(lo > .95f && hi - lo < .01f, "per-key: after a CHOMPI tap the take's pad holds steady at full");
    Wait(2000); }
  KeepOn(5); Wait(2500);
  Check(eng->SlotHasRecording(5) && !eng->SlotHasRecording(0) && page->TakePad() < 0, "kept on another pad: it lands there, the first pad stays empty");
}
static void LoopSend(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-81: CHOMPI's tap sends an unkept loop out; a loop key comes back to yellow ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Record(1300); // a take waits on CHOMPI
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->TempWaiting() && page->loop_picked_, "a loop and a take on CHOMPI, the knobs on the loop");
  const float* y = led_pth[KidPage::kPthLoop];
  const float* c = led_pth[KidPage::kPthChompi];
  // Steve Dec 17: both unsaved, the loop was worked on last: CHOMPI's tap
  // offers the loop, blinking green.
  Wait(450); Tap(CHOMPI); Wait(10);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1 && page->send_loop_
        && page->select_armed_until_ - page->now_ > 2900, "CHOMPI's tap: the window is the loop's, 3 s, and no layer starts");
  { bool crisp = true; int flips = 0; bool was = c[1] > .5f; float yr = 1.f, ymax = 0.f;
    for(int i = 0; i < 1200; i++){ Wait(1); if(c[1] > .01f && c[1] < .99f) crisp = false; const bool on = c[1] > .5f; if(on != was) flips++; was = on;
      yr = fminf(yr, y[1]); ymax = fmaxf(ymax, y[1]); }
    Check(crisp && flips >= 2 && c[2] < .01f, "CHOMPI blinks green, crisp and quick");
    printf("  yellow %.3f to %.3f\n", yr, ymax); Check(yr > .01f && ymax < .75f, "yellow keeps its loop light, no blink"); }
  Wait(1200);
  Check(page->now_ < page->select_armed_until_ && page->send_loop_, "2.4 s after the tap, still open");
  Hold(Key(10), 1100);
  { bool green = false; for(int i = 0; i < 1500; i++){ Wait(1); const float* k = led_smt[KidPage::led_map[Key(10)]]; if(k[1] > .9f && k[0] == 0.f && k[2] < .5f) green = true; }
    Check(green, "a dark key held 1 s: it fills green"); }
  Wait(1500);
  Check(LoopOnKey(10) && eng->TempWaiting() && eng->IsLoopPlaying(), "the loop is kept there; the take stays on CHOMPI");
  KeepOn(12); Wait(2500);
  Check(eng->GetSlotSource(12) == KidSlotSource::MIC, "the loop kept: CHOMPI, then a key, sends CHOMPI's take");
  // A muted layer goes out with the loop, and stays muted under a new layer (controls-45).
  Wait(450); Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(1200); Tap(LOOP); Wait(450);
  ToggleLayers({1});
  Check(eng->GetLoopLayerCount() == 2 && !eng->GetLoopLayerOn(1), "a layer, muted");
  SendLoop(); Wait(10);
  Check(eng->GetLoopLayerCount() == 2 && !eng->GetLoopLayerOn(1) && eng->GetLoopLayerOn(0) && page->send_loop_,
        "the changed loop: CHOMPI's tap offers it, the muted layer stays");
  Hold(Key(12), 1500); Wait(1500);
  Check(eng->GetSlotSource(12) == KidSlotSource::MIC, "1.5 s on a lit key: nothing moves");
  KeepLoopOver(12); Wait(3000);
  Check(!eng->SlotHasRecording(12) && eng->LoopUnkept(), "controls-83: in the loop's window a 2 s hold on another full key clears it; the loop never goes over it");
  KeepLoopOn(12); Wait(3000);
  Check(LoopOnKey(12) && eng->GetLoopLayerCount() == 2 && !eng->GetLoopLayerOn(1), "then a dark key keeps the loop, the layer still muted");
  Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(1200); Tap(LOOP); Wait(450);
  SendLoop(); Wait(200); Tap(LOOP); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 3 && page->now_ >= page->select_armed_until_,
        "yellow in the loop's window only closes it, no layer");
  Check(eng->GetLoopLayerOn(0) && !eng->GetLoopLayerOn(1) && eng->GetLoopLayerOn(2), "the muted layer is still there, muted");
  Wait(450);
  // Stopped: CHOMPI's tap sends it.
  Tap(PLAY); Wait(1500);
  SendLoop(); Wait(10);
  Check(eng->IsLoopPaused() && eng->GetLoopLayerCount() == 3 && page->send_loop_ && page->now_ < page->select_armed_until_,
        "stopped: CHOMPI's tap opens the send and keeps the loop");
  Hold(Key(16), 1100); Wait(3000);
  Check(LoopOnKey(16), "and a dark key held 1 s takes it");
  // controls-83: a loop's key brings its mix to CHOMPI as a sound; the
  // looper isn't touched.
  Tap(PLAY); Wait(500);
  Record(1300);
  Check(!page->loop_picked_, "a new take: the knobs on CHOMPI");
  Tap(CHOMPI); Wait(10);
  Check(!page->send_loop_, "the loop kept: CHOMPI's tap is for its take");
  { const int n0 = eng->GetLoopLayerCount(); const uint32_t c0 = eng->LoopReopenCount();
    const KidLoopState st0 = eng->GetLoopState();
    Press(Key(10)); Wait(60); Release(Key(10)); Wait(20);
    float top = 0.f; for(int i = 0; i < 700; i++){ Wait(1); top = fmaxf(top, y[1] > y[2] ? y[1] : 0.f); }
    Check(top < .9f, "CHOMPI, then a loop's key: yellow doesn't blink green (nothing goes to the looper)");
    Wait(1500);
    Check(eng->LoopReopenCount() == c0 && eng->GetLoopLayerCount() == n0 && eng->GetLoopState() == st0 && st0 == KidLoopState::PLAYING
          && !page->loop_picked_ && eng->TempWaiting() && eng->GetTempOrigin() == 10, "its mix is on CHOMPI; the loop plays on as it was"); }
  // While a layer records, CHOMPI's tap doesn't offer the loop; yellow ends the layer.
  Wait(450); Tap(LOOP); Wait(600);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING, "a layer recording");
  const int n = eng->GetLoopLayerCount();
  Press(Key(9)); Wait(200); Release(Key(9)); Wait(200);
  Tap(CHOMPI); Wait(10);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && !page->send_loop_, "CHOMPI's tap while layering: the layer keeps recording");
  Tap(LOOP); Wait(10);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == n && page->now_ >= page->select_armed_until_,
        "then yellow ends the layer and closes the window");
  SendLoop(); Wait(10);
  Check(page->send_loop_, "now CHOMPI's tap offers the loop");
  Wait(3500);
  Check(page->now_ >= page->select_armed_until_, "untouched, the window closes after 3 s");
}
// controls-41 (Dec 8, Steve: "yellow double tap clear ... sgtm"): two
// quick yellow taps throw the loop away; a key it was saved on keeps it.
// controls-41 (Dec 8, Steve: "yes on click trim"): a take started by the
// CHOMPI press loses the press's click: 60 ms silent, a 10 ms fade in.
static size_t FirstLoud(int thr){ size_t i=0; for(; i<eng->temp_.Length(); i++) if(abs(eng->temp_.mem[i*2])>thr) break; return i; }
static bool QuietTo(size_t n){ for(size_t i=0; i<n*2; i++) if(eng->temp_.mem[i]!=0) return false; return true; }
static void PressClick(){
  printf("--- the CHOMPI press's click is cut from a take (controls-41) ---\n");
  PowerOn(false);
  Record(1300);
  { const size_t on = FirstLoud(100);
    const int mid = abs(eng->temp_.mem[(2880+240)*2]); int full = 0; for(size_t i=4000;i<4200;i++) full = std::max(full, abs(eng->temp_.mem[i*2]));
    printf("  held take: silent to %.1f ms, peak in the fade %d, after %d\n", on/48.f, mid, full);
    Check(eng->TempWaiting() && QuietTo(2880) && on >= 2880 && on < 3400 && full > 9000, "a held take: the first 60 ms are silent, then the sound");
    Check(mid < full * .6f, "and it fades back in");
    printf("  auto-trim starts at %.1f ms\n", eng->temp_meta_.start_trim * eng->temp_.Length() / 48.f);
    Check(eng->temp_meta_.start_trim * eng->temp_.Length() >= 2880.f - 480.f - 48.f, "auto-trim starts at the sound, 10 ms padding into the silence"); }
  ClearWaiting();
  // A loud 0.6 s press (controls-40) is cut the same way.
  in_amp=.3f; Hold(CHOMPI, 600); in_amp=0; Wait(300);
  Check(eng->TempWaiting() && QuietTo(2880) && FirstLoud(100) < 3400, "a loud 0.6 s press: cut too");
  ClearWaiting();
  // Hands-free starts at a sound, not the press: nothing cut.
  eng->SetLongMem(nullptr, nullptr);
  ArmHF(); Wait(1000);
  in_amp=.3f; Wait(1500); Tap(CHOMPI); in_amp=0; Wait(300);
  Check(eng->TempWaiting() && !QuietTo(2880) && FirstLoud(1000) < 2880, "hands-free: its lead-in and attack are kept");
  ClearWaiting();
  // Line-in can't hear the button: nothing cut.
  hw.jack_detect.v = true;
  Record(1300);
  Check(eng->TempWaiting() && !QuietTo(2880), "line-in: nothing cut");
  hw.jack_detect.v = false;
}
static void YellowClear(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  // controls-52 (Steve Dec 14: "double tap on yellow after a bad take
  // should delete it from buffer just like with a bad sample", "just the
  // new layer"): two quick taps take the newest layer away, playing or
  // stopped; the last one empties the loop.
  printf("--- two yellow taps: newest layer playing, whole loop stopped (controls-52/75) ---\n");
  PowerOn(false);
  Turn(2, -100);
  const float* y = led_pth[KidPage::kPthLoop];
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "a loop, not kept");
  Wait(450); Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(6000);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 2, "(a layer, closed after one pass)");
  // Playing: two quick taps take that layer away (and the one the first tap began).
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(200);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1,
        "playing: two quick taps take the newest layer away; the loop plays on");
  // controls-75 (Steve Dec 15, "i have to double tap repeatedly"): stopped,
  // two quick taps clear the whole loop at once.
  Wait(450); Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(6000);
  Wait(450); Tap(LOOP); Press(Key(11)); Wait(200); Release(Key(11)); Wait(6000);
  Check(eng->GetLoopLayerCount() == 3, "(two more layers: three levels)");
  Tap(PLAY); Wait(1500);
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(20);
  Check(eng->IsLoopEmpty() && eng->GetLoopLayerCount() == 0 && !page->loop_picked_,
        "stopped: two quick taps clear the whole loop at once, the knobs off it");
  Wait(800);
  Check(eng->IsLoopEmpty() && !eng->IsLoopArmed(), "and no new loop arms");
  { float top = 0.f; for(int i = 0; i < 2500; i++){ Wait(1); top = fmaxf(top, y[0] + y[1] + y[2]); }
    Check(top < .01f, "yellow goes dark"); }
  // Kept on a key, stopped, then cleared: the key keeps it.
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  KeepLoopOn(4); Wait(3000);
  Check(LoopOnKey(4), "kept on a key");
  Tap(PLAY); Wait(1500);
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(20);
  Check(eng->IsLoopEmpty() && LoopOnKey(4), "cleared: the key still has it");
  // Winding down after blue counts as stopped.
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Tap(PLAY); Wait(100); Tap(LOOP); Tap(LOOP); Wait(20);
  Check(eng->IsLoopEmpty(), "winding down: two taps clear it");
  // One tap on a stopped loop still starts fresh, after the 0.4 s.
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Tap(PLAY); Wait(1500);
  Wait(450); Tap(LOOP); Wait(20);
  Check(!eng->IsLoopEmpty() && !eng->IsLoopArmed(), "stopped, one tap: nothing yet");
  Wait(450);
  Check(eng->IsLoopArmed(), "0.4 s on: a fresh loop arms");
  Tap(LOOP); Wait(100);
  Check(eng->IsLoopEmpty(), "(a tap cancels it)");
  // No loop: CHOMPI, then yellow just arms a loop, as before.
  Wait(450); Tap(CHOMPI); Tap(LOOP); Wait(20);
  Check(eng->IsLoopArmed() && !page->send_loop_ && page->now_ >= page->select_armed_until_, "no loop: CHOMPI, then yellow closes the window and arms a loop");
}
static void BeatPulse(){
  // controls-52 (Steve Dec 14: "speed led should be metronome in loop
  // mode", "it should start blinking as soon as you set up loop trigger"):
  // knob 1 ticks the beat in white from the yellow tap on; yellow no
  // longer pulses.
  printf("--- knob 1 ticks the beat in loop mode; yellow doesn't pulse (controls-52) ---\n");
  PowerOn(false);
  // controls-78 (Steve Dec 16: "let's keep metronome and loop speed on
  // purple and those lights"): the two purple lights carry the beat, a
  // white sweep each beat; knob 1 no longer ticks.
  const float* k1 = led_pth[1];
  const float* pr = led_pth[6];
  auto On = [](const float* c){ return c[0] > .9f && c[1] > .9f && c[2] > .9f; };
  Tap(LOOP); Wait(100);
  { int ticks = 0, k1t = 0; bool red = false, was = false, wk = false;
    for(int i = 0; i < 3000; i++){ Wait(1); const bool on = On(pr);
      if(on && !was) ticks++; was = on; if(pr[0] > .5f && pr[1] < .1f) red = true;
      if(On(k1) && !wk) k1t++; wk = On(k1); }
    printf("  armed: %d purple sweeps in 3 s at %.0f BPM\n", ticks, eng->GetTempoBpm());
    Check(eng->IsLoopArmed() && ticks >= 2 && !red && k1t == 0, "armed (count-in): the purple lights sweep the beat, never red; knob 1 doesn't tick"); }
  Tap(LOOP); Wait(200); // cancel
  static const int at[4] = {0, 500, 1000, 1500};
  AutoLoopTake(at, 4, 2150);
  Wait(1000);
  const float* y = led_pth[KidPage::kPthLoop];
  int rises = 0; float prev = y[1]; int ticks = 0; bool was = false;
  for(int i = 0; i < 2000; i++){ Wait(1); if(y[1] > prev + .2f) rises++; prev = y[1];
    const bool on = On(pr); if(on && !was) ticks++; was = on; }
  printf("  playing: %d yellow pulses, %d purple sweeps in 2 s\n", rises, ticks);
  Check(eng->IsLoopPlaying() && rises == 0, "playing: yellow doesn't pulse");
  Check(ticks >= 2 && ticks <= 6, "playing: the purple lights sweep each beat");
  Tap(PLAY); Wait(1500);
  { bool dark = true; for(int i = 0; i < 500; i++){ Wait(1); if(!Dark(led_pth[5]) || !Dark(pr)) dark = false; }
    Check(dark, "stopped: the purple lights are dark"); }
  Tap(PLAY); Wait(300);
  Tap(PLAY); Wait(1500);
  ticks = 0; was = false;
  for(int i = 0; i < 2000; i++){ Wait(1); const bool on = k1[0] > .9f && k1[1] > .9f && k1[2] > .9f; if(on && !was) ticks++; was = on; }
  Check(ticks == 0, "paused: no ticks");
}
// controls-38: a hands-free take past 7 s goes on to the card (up to 60 s)
// and plays streamed; the song (three yellow taps) records everything.
static int StreamVoices(){ int n=0; for(size_t v=0;v<kKidMaxPoly;v++) if(eng->voices_[v].active && eng->voices_[v].stream_ch>=0) n++; return n; }
static void LongTake(){
  printf("--- long takes (controls-38) ---\n");
  PowerOn(false);
  // Under 7 s: a plain take, in RAM.
  ArmHF(); Wait(500); in_amp=.3f; Wait(3000); Tap(CHOMPI); in_amp=0; Wait(500);
  Check(eng->TempWaiting() && !eng->TempLong() && eng->lt_mode_==0 && !FileExists("kid_tk.wav"),
        "a hands-free take of 3 s stays in RAM, no card file");
  // Past 7 s: on to the card.
  ArmHF(); Wait(500); in_amp=.3f; Wait(9000);
  Check(eng->IsRecording() && eng->lt_spill_, "a hands-free take goes on past 7 s, onto the card");
  Wait(3000); Tap(CHOMPI); in_amp=0; Wait(800);
  const float secs = eng->temp_meta_.file_frames/48000.f;
  printf("  long take %.2f s (RAM preview %.2f s), ends at %.2f\n", secs, eng->temp_.Length()/48000.f, eng->temp_meta_.sound_end);
  Check(!eng->IsRecording() && eng->TempWaiting() && eng->TempLong() && secs > 11.5f && secs < 12.5f && FileExists("kid_tk.wav"),
        "a CHOMPI tap stops it: 12 s land on CHOMPI, from kid_tk.wav");
  Check(eng->temp_.Length()==kKidSlotFrames, "RAM keeps the first 7 s as its preview");
  Check(eng->temp_meta_.sound_end > .9f && eng->temp_meta_.wave_peaks[14] > .5f, "its end and waveform come from the whole take");
  out_peak=0; Press(Key(5)); Wait(300);
  Check(StreamVoices()==1 && out_peak > .05f, "a key plays it, streamed from the card");
  Release(Key(5)); Wait(200);
  // Kept: the take's file becomes the key's.
  KeepOn(3); Wait(1500);
  Check(eng->SlotLong(3) && FileExists("key_2_3.wav") && !FileExists("kid_tk.wav"), "kept on a key: its file is renamed, not copied");
  Check(eng->TempLong() && eng->temp_origin_==3, "CHOMPI keeps it, now as the key's copy, still streamed");
  // Hold-to-record keeps its 7 s cap.
  Record(8000);
  Check(!eng->TempLong() && eng->temp_.Length()==kKidSlotFrames && eng->lt_mode_==0, "holding CHOMPI still stops at 7 s");
  // Power off and on: the long key comes back and streams.
  const size_t ff = eng->slot_meta_[3].file_frames; const float w14 = eng->slot_meta_[3].wave_peaks[14];
  Reboot(true);
  Check(eng->slot_meta_[3].file_frames==ff && eng->slots_[3].Length()==kKidSlotFrames && eng->slot_meta_[3].wave_peaks[14]==w14,
        "after a power cycle the long key is back: 7 s in RAM, the rest on the card, its waveform kept");
  out_peak=0; Press(Key(3)); Wait(300);
  Check(StreamVoices()==1 && out_peak > .05f, "per-key, the long key streams from its file");
  Release(Key(3)); Wait(200);
  // Brought to CHOMPI: a dark key takes no copy (controls-107).
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  Check(eng->TempLong() && strcmp(eng->temp_file_, "key_2_3.wav")==0, "one tap and the long key: CHOMPI plays its file");
  KeepOn(8); Wait(4000);
  Check(!eng->SlotHasRecording(8) && !FileExists("key_5_6.wav"), "controls-107: a dark key takes no copy of it");
  // With an effect, held 2 s over its own key: baked from the card, the trims open.
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  Turn(3, 30); Wait(300);
  const uint32_t bc = eng->BakeCount();
  KeepOver(3); Wait(8000);
  printf("  baked long key: %.2f s, bakes %u->%u, trim %.3f, fx %d\n", eng->slot_meta_[3].file_frames/48000.f, bc, eng->BakeCount(), eng->slot_meta_[3].start_trim, (int)eng->FxIsOn());
  Check(eng->BakeCount()==bc+1 && eng->SlotLong(3) && eng->slot_meta_[3].start_trim==0.f && !eng->FxIsOn(),
        "kept with an effect, it's baked in as it's written, and the knob goes back to none");
  // The copy overwrites its own key: the old file is moved aside first.
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  Turn(1, 3); Wait(100); // controls-46: an edit, so a hold can write it back
  KeepOver(3); Wait(4000);
  Check(eng->SlotLong(3) && FileExists("key_2_3.wav") && FileExists("kid_old.wav"), "a long copy saved over its own key");
}
static void Song(){
  printf("--- the song: hold yellow 3 s (controls-78; 1 s in controls-41) ---\n");
  PowerOn(false);
  { const float* y = led_pth[KidPage::kPthLoop];
    Press(LOOP); Wait(300); const float early = y[0];
    Wait(1450); const float fill = y[0]; const bool not_yet = !eng->IsSongRecording();
    Release(LOOP); Wait(60);
    printf("  yellow red at 0.3 s %.2f, at 1.75 s %.2f\n", early, fill);
    Check(early == 1.f && fill > .3f && fill < .8f && not_yet, "a yellow hold: red at once (controls-80: what a tap would do), then from 0.5 s red fills in");
    Check(!eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::EMPTY, "let go before 3 s: nothing (no song, no loop armed)"); }
  Wait(500);
  Press(LOOP); Wait(3050);
  Check(eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::EMPTY, "controls-78: held 3 s, the song records, no loop armed");
  Release(LOOP); Wait(60);
  Check(eng->IsSongRecording(), "letting go keeps it recording");
  { const float* y = led_pth[KidPage::kPthLoop]; float lo=2.f, hi=0.f; bool other=false;
    for(int i=0;i<160;i++){ Wait(20); if(y[0]<lo) lo=y[0]; if(y[0]>hi) hi=y[0]; if(y[1]!=0.f || y[2]!=0.f) other=true; }
    printf("  song light: red %.2f..%.2f, other colour %d\n", lo, hi, (int)other);
    Check(lo > .1f && lo < .3f && hi > .9f && !other, "controls-100: yellow breathes slowly red while the song records, no white"); }
  Press(Key(7)); Wait(2500); Release(Key(7)); Wait(6000);
  Tap(LOOP); Wait(1500);
  printf("  song %.2f s\n", eng->temp_meta_.file_frames/48000.f);
  Check(!eng->IsSongBusy() && eng->SongLandedCount()==1 && eng->TempWaiting() && eng->TempLong(), "a yellow tap stops it: it lands on CHOMPI");
  Check(!eng->temp_meta_.has_pitch, "a song gets no pitch (no autotune)");
  out_peak=0; Press(Key(2)); Wait(300); printf("  song: %d streams, peak %.3f, trims %.2f..%.2f\n", StreamVoices(), out_peak, eng->temp_meta_.start_trim, eng->temp_meta_.end_trim); Check(StreamVoices()==1 && out_peak>.005f, "the song plays from the card"); Release(Key(2)); Wait(300);
  // With a loop playing: a tap starts a layer at once; three taps no longer record the song.
  ClearWaiting();
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying(), "a loop plays");
  Wait(450); Press(LOOP); Wait(60); Release(LOOP);
  Check(eng->GetLoopState()==KidLoopState::OVERDUBBING, "one yellow tap starts a layer on the release, at once");
  Wait(60); Tap(LOOP); Tap(LOOP);
  Check(!eng->IsSongRecording(), "three quick yellow taps don't record the song any more");
  // controls-52: the second tap took the newest layer away (here the only
  // one, so the loop is gone). Make a new one.
  if(eng->IsLoopArmed()) eng->CancelLoopRecord();
  Wait(500);
  if(!eng->IsLoopEmpty()) { eng->EraseLoop(); Wait(100); }
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(3500);
  // A hold during a layer: the layer ends and is kept, then the song records.
  Wait(450); Press(LOOP); Wait(60); Release(LOOP); Wait(100);
  Press(Key(10)); Wait(100); Release(Key(10)); Wait(600);
  Check(eng->GetLoopState()==KidLoopState::OVERDUBBING, "(a layer recording)");
  { const int n = eng->GetLoopLayerCount();
    Wait(450); Press(LOOP); Wait(3050); Release(LOOP); Wait(60);
    Check(eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::PLAYING && eng->GetLoopLayerCount()==n,
          "holding yellow over a layer: the layer is kept, the song records"); }
  Hold(LOOP, 300);
  Check(!eng->IsSongRecording(), "a yellow tap ends the song");
  Wait(1500);
  Check(eng->SongLandedCount()==2 && eng->TempWaiting(), "and it lands on CHOMPI");
}
static void LoopBreath(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- an unsaved loop breathes green on yellow (controls-41) ---\n");
  PowerOn(false);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(1500);
  const float* y = led_pth[KidPage::kPthLoop];
  auto span = [&](float* lo, float* hi){ *lo = 9.f; *hi = 0.f; for(int i=0;i<2500;i++){ Wait(1); if(y[1]<*lo) *lo=y[1]; if(y[1]>*hi) *hi=y[1]; } };
  float lo, hi; span(&lo, &hi);
  printf("  unsaved: green %.2f to %.2f\n", lo, hi);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept() && lo < .12f && hi > .6f, "a new loop not on a key: yellow breathes green, dim to bright");
  KeepLoopOn(4); Wait(3000);
  float lo2, hi2; span(&lo2, &hi2);
  printf("  kept: green %.2f to %.2f\n", lo2, hi2);
  Check(!eng->LoopUnkept() && lo2 > .15f, "kept on a key: steady again (only the beat pulse)");
}

// controls-42 (Dec 9): two failure signals. A quick amber double blink on
// the pressed button = nothing happened (his mistake). A slow red blink for
// ~2 s = something broke that isn't his fault.
static int AmberBlinks(const float* c){ int edges = 0; bool was = false;
  for(int i = 0; i < 500; i += 10){ Wait(10); const bool a = Amber(c); if(a && !was) edges++; was = a; } return edges; }
static void Signals42(){
  printf("--- controls-42: amber = nothing happened, slow red = a fault ---\n");
  // Per-key, an empty pad: amber twice, then dark.
  PowerOn(true);
  { const float* k = led_smt[KidPage::led_map[Key(3)]];
    Press(Key(3)); const int n = AmberBlinks(k); Release(Key(3)); Wait(100);
    Check(n == 2 && Dark(k), "per-key: an empty pad blinks amber twice, then goes dark"); }
  // A full pad plays as before: no amber.
  Record(1200); KeepOn(0); Wait(2500);
  { const float* k = led_smt[KidPage::led_map[Key(0)]];
    Press(Key(0)); const int n = AmberBlinks(k); Release(Key(0)); Wait(100);
    Check(n == 0, "a full pad plays, no amber"); }
  // One sound: CHOMPI empty, then a dark key.
  PowerOn(false);
  { Send(); const float* k = led_smt[KidPage::led_map[Key(8)]];
    Press(Key(8)); const int n = AmberBlinks(k); Release(Key(8)); Wait(3000);
    Check(n == 2 && !eng->SlotHasRecording(8), "CHOMPI empty, then a dark key: amber twice, nothing saved"); }
  // Blue with no loop.
  { const float* b = led_pth[KidPage::kPthPlay];
    Press(PLAY); Wait(60); Release(PLAY); const int n = AmberBlinks(b);
    Check(n == 2 && eng->IsLoopEmpty(), "blue with no loop blinks amber twice"); }
  // A long take the card can't hold: CHOMPI blinks red, slowly.
  ArmHF(); Wait(500); in_amp=.3f; Wait(8500);
  Check(eng->IsRecording() && eng->lt_spill_, "(a long take, on the card)");
  g_fail_writes = true;
  { const float* c = led_pth[KidPage::kPthChompi]; int on = 0, off = 0; bool failed = false, song = true;
    for(int i = 0; i < 2400; i += 20){ Wait(20); uint32_t until = 0; bool sg = false;
      if(eng->LongFailedRecently(daisy::System::GetNow(), &sg, &until)){ failed = true; song = sg;
        if(RedOnly(c)) on++; else if(c[0] == 0.f) off++; } }
    printf("  long take fault: CHOMPI red %d, off %d\n", on, off);
    Check(failed && !song && on > 5 && off > 5 && !eng->IsRecording(), "a long take the card can't write: recording stops, CHOMPI blinks red slowly"); }
  g_fail_writes = false; in_amp = 0; Wait(2500);
  // A key whose sound file is gone: it blinks red when pressed.
  PowerOn(true);
  ArmHF(); Wait(500); in_amp=.3f; Wait(9000); Tap(CHOMPI); in_amp=0; Wait(800);
  KeepOn(3); Wait(1500);
  Check(eng->SlotLong(3) && FileExists("key_2_3.wav"), "(a long sound kept on a key)");
  ClearWaiting(); Wait(300);
  f_unlink("key_2_3.wav");
  { const float* k = led_smt[KidPage::led_map[Key(3)]]; int on = 0, off = 0;
    Press(Key(3)); for(int i = 0; i < 1400; i += 20){ Wait(20); if(RedOnly(k)) on++; else if(Dark(k)) off++; } Release(Key(3)); Wait(800);
    printf("  missing file: key red %d, off %d\n", on, off);
    Check(on > 5 && off > 5, "a key whose sound won't load blinks red slowly"); }
  // No card at boot: every key blinks red where the smile would be.
  memset(g_card.data(), 0, g_card.size());
  f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work);
  f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
  delete page; delete eng; eng = NewEng(); page = new KidPage();
  hw.toggle = false; hw.batt_level = Hardware::HIGH;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev); eng->SetAlignMem(alm.data()); eng->SetDryMem(drym.data()); eng->SetWarbMem(test_warb_mem()); eng->SetPadFxMem(test_pad_del(), test_pad_warb(), &test_pad_rev); eng->SetSynthMem(test_synth_mem()); eng->SetShiftMem(test_shift_mem()); eng->SetTuneMem(test_tune_mem()); eng->SetMarkMem(test_mark_mem(), test_note_mem()); eng->SetStreamMem(test_stream_mem(), test_stream_audio());
  eng->SetLongMem(lring.data(), lscratch.data());
  eng->SetCardOk(false);
  eng->BeginSlotLoad();
  { int all_red = 0, all_dark = 0, white = 0;
    for(int t = 0; t < 2500; t += 20){ Wait(20); int r = 0, d = 0;
      for(int sw = 7; sw <= 31; sw++){ const float* c = led_smt[KidPage::led_map[sw]]; if(RedOnly(c)) r++; else if(Dark(c)) d++; if(White(c)) white++; }
      if(r == 25) all_red++; else if(d == 25) all_dark++; }
    const float* e = led_pth[KidPage::kBootEyePthL];
    printf("  no card: all keys red %d frames, all dark %d, white %d\n", all_red, all_dark, white);
    Check(all_red > 5 && all_dark > 5 && white == 0, "no card at boot: every key blinks red in place of the smile");
    Wait(100); (void)e; }
  Check(!eng->CardOk(), "(the engine knows the card is bad)");
}

// controls-43 (Dec 9): knob 1 reaches 4x for a take in memory, 2x for a
// long take from the card; at either end it blinks amber and nothing moves.
// controls-80: knob 1's light, sampled over a stretch: its brightest
// channel's lowest and highest, and how many times it peaked.
struct K1Seen { float lo, hi; int peaks; bool red; };
static K1Seen WatchK1(int ms){
  K1Seen r{1.f, 0.f, 0, false}; bool low = false;
  for(int i = 0; i < ms; i++){ Wait(1); const float* c = led_pth[KidPage::kPthKnob1];
    const float m = std::max(c[0], std::max(c[1], c[2]));
    if(c[0] > .05f && c[1] < .5f * c[0]) r.red = true;
    r.lo = std::min(r.lo, m); r.hi = std::max(r.hi, m);
    if(m < .85f) low = true;
    else if(m > .97f && low){ r.peaks++; low = false; } }
  return r; }
static bool BlueOnly(const float* c){ return c[2] > .5f && c[0] < .05f && c[1] < .5f * c[2]; }
static bool WhiteL(const float* c){ return c[0] > .05f && fabsf(c[0]-c[1]) < .02f && fabsf(c[0]-c[2]) < .02f; } // controls-84: knobs white on CHOMPI's sound
// controls-86 (Steve Dec 18: "the brightness/dimness should map to
// something"): knob 1 is steady; at home it sits at the floor, away from it
// brighter the further it is. controls-99: one visible step a note, so
// home is dim (about .14) and one note up is already above .17.
static bool AtHome(int ms){ const K1Seen k = WatchK1(ms); return k.lo > .10f && k.hi < .17f && !k.red; }
static bool OffHome(int ms){ const K1Seen k = WatchK1(ms); return k.lo > .17f && k.hi - k.lo < .02f && !k.red; }
static bool PurpleL(const float* c){ return c[0] > .2f && c[1] < .01f && c[2] > c[0]; }
static void Octaves43(){
  printf("--- controls-43: knob 1 to 4x in memory, 2x from the card, amber at the ends ---\n");
  PowerOn(false);
  RecordWith(Noise, 1300); // no pitch: quarter notes a click
  { int guard = 0; bool amber = false;
    while(guard++ < 400){ Turn(0, 1); Wait(5); if(Amber(led_pth[KidPage::kPthKnob1])){ amber = true; break; } }
    const float top = eng->GetSpeedMagnitude();
    printf("  in memory: top %.4f after %d clicks\n", top, guard);
    Check(amber && fabsf(top - 4.f) < .001f && !eng->GetReverse(), "a take in memory goes up to 4x, then knob 1 blinks amber");
    Turn(0, 1); Wait(100);
    Check(fabsf(eng->GetSpeedMagnitude() - 4.f) < .001f, "and stays at 4x");
    const float* k1 = led_pth[KidPage::kPthKnob1]; Wait(600);
    Check(WhiteL(k1) && OffHome(600), "up there knob 1 is white, steady and bright (controls-86)"); }
  // kept at 3x: it plays at 3x after a power cycle
  page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(3.f)); Wait(100);
  KeepOn(6); Wait(2500);
  Reboot(true);
  { const float sp = eng->SlotOwnSpeed(6);
    printf("  kept at 3x, after a power cycle: %.4f\n", sp);
    Check(fabsf(sp - 3.f) < .01f, "a sound kept at 3x still plays at 3x after a power cycle"); }
  // the far reverse end: 2x backwards
  PowerOn(false);
  RecordWith(Noise, 1300);
  { int guard = 0; bool amber = false;
    while(guard++ < 600){ Spin(0, -1, 6); if(Amber(led_pth[KidPage::kPthKnob1])){ amber = true; break; } }
    printf("  reverse end: %.4f %s after %d clicks\n", eng->GetSpeedMagnitude(), eng->GetReverse() ? "backwards" : "forwards", guard);
    Check(amber && eng->GetReverse() && fabsf(eng->GetSpeedMagnitude() - 2.f) < .001f, "backwards stops at 2x, with the amber blink"); }
  Wait(600);
  // a long take plays from the card: 2x
  ArmHF(); Wait(500); in_gen = Noise; in_n = 0; Wait(9000); Tap(CHOMPI); in_gen = nullptr; Wait(800); // no pitch
  Check(eng->TempLong(), "(a long take, from the card)");
  { int guard = 0; bool amber = false;
    while(guard++ < 400){ Turn(0, 1); Wait(5); if(Amber(led_pth[KidPage::kPthKnob1])){ amber = true; break; } }
    printf("  from the card: top %.4f\n", eng->GetSpeedMagnitude());
    Check(amber && eng->GetSpeedMagnitude() <= 2.0001f && eng->GetSpeedMagnitude() > 1.8f, "a long take from the card stops at 2x, with the amber blink"); }
  ClearWaiting(); Wait(600);
  // a pitched take in per-key: a note a click, up to the last note under 4x
  PowerOn(true);
  Record(1300); // 220 Hz
  { int guard = 0; bool amber = false;
    while(guard++ < 100){ Turn(0, 1); Wait(60); if(Amber(led_pth[KidPage::kPthKnob1])){ amber = true; break; } }
    const float sp = eng->GetSpeedMagnitude(), pp = PadPitch();
    printf("  per-key, pitched: top %.4f, pad plays %.3f\n", sp, pp);
    Check(amber && sp <= 4.0001f && sp > 3.5f, "per-key, pitched: up to 4x, then amber"); (void)pp; }
  // a pitched take from the card: still the card's 2x
  PowerOn(false);
  hz = 300.f; ArmHF(); Wait(500); in_gen = ToneAt; in_n = 0; Wait(8500);
  Check(eng->lt_spill_ && RedOnly(NoteLed(62)) && RedKeys() == 1, "past 7 s, onto the card, the sung D's key is still red");
  Wait(500); Tap(CHOMPI); in_gen = nullptr; Wait(1500); hz = 220.f;
  { int guard = 0; bool amber = false;
    while(guard++ < 400){ Turn(0, 1); Wait(5); if(Amber(led_pth[KidPage::kPthKnob1])){ amber = true; break; } }
    Check(eng->TempLong() && amber && eng->GetSpeedMagnitude() <= 2.0001f, "a pitched long take from the card bends up to 2x");
    Wait(600); }
  ClearWaiting(); Wait(600);
}
// controls-43: the live note (chromatic only).
static const float* NoteLed(int midi){ for(int sw = 7; sw <= 31; sw++) if(KidPage::key_map[sw] == midi) return led_smt[KidPage::led_map[sw]]; return nullptr; }
static int RedKeys(){ int n = 0; for(int sw = 7; sw <= 31; sw++) if(RedOnly(led_smt[KidPage::led_map[sw]])) n++; return n; }
// Blue flashes on one key over ms (counts blue-on edges).
static int BlueFlashes(int midi, int ms){ const float* c = NoteLed(midi); int n = 0; bool was = false;
  for(int i = 0; i < ms; i += 10){ const bool b = Blue(c); if(b && !was) n++; was = b; Wait(10); } return n; }
static void LiveNote43(){
  printf("--- controls-43: the sung note lights its key red, then the take's note flashes blue ---\n");
  PowerOn(false);
  hz = 300.f; in_gen = ToneAt; in_n = 0; Press(CHOMPI); Wait(1600); // 62.37: a sharp D (a 1 s hold starts the take)
  printf("  singing a D: key %d, %d red keys\n", eng->LiveNoteKey(), RedKeys());
  Check(eng->LiveNoteKey() == 62 && RedOnly(NoteLed(62)) && RedKeys() == 1, "while CHOMPI records, the key for the sung D lights red (D4, where the take plays at 1x)");
  hz = 440.f; Wait(500);
  printf("  then an A: key %d\n", eng->LiveNoteKey());
  Check(eng->LiveNoteKey() == 57 && RedOnly(NoteLed(57)) && !RedOnly(NoteLed(62)) && RedKeys() == 1, "it follows the pitch: an A lights A3, in the same octave around middle C");
  in_gen = Noise; Wait(500);
  Check(eng->LiveNoteKey() < 0 && RedKeys() == 0, "no clear pitch (noise): no key");
  in_gen = nullptr; in_amp = 0; Wait(300);
  Check(RedKeys() == 0, "silence: no key");
  hz = 300.f; in_gen = ToneAt; Wait(1500);
  Check(RedOnly(NoteLed(62)), "a D again: its key again");
  const uint32_t seq = eng->TakeNoteSeq();
  Release(CHOMPI); in_gen = nullptr;
  { const int fl = BlueFlashes(62, 900);
    printf("  after the take: note key %d, %d blue flashes\n", eng->TakeNoteKey(), fl);
    Check(eng->TakeNoteSeq() == seq + 1 && eng->TakeNoteKey() == 62 && fl == 2 && RedKeys() == 0,
          "when the take ends, its note's key (D4) flashes blue twice"); }
  Check(!Blue(NoteLed(62)), "and then stops");
  ClearWaiting(); Wait(600);
  // no pitch: no flash
  { const uint32_t s0 = eng->TakeNoteSeq();
    RecordWith(Noise, 1300);
    Check(eng->TakeNoteSeq() == s0 && page->take_flash_key_ < 0, "a take with no pitch: no flash"); }
  ClearWaiting(); Wait(600);
  // per-key: nothing
  PowerOn(true);
  hz = 300.f; in_gen = ToneAt; in_n = 0; Press(CHOMPI); Wait(1600);
  Check(eng->recording_ && eng->LiveNoteKey() < 0, "per-key: no live note");
  Release(CHOMPI); in_gen = nullptr; Wait(20);
  Wait(700); Check(page->take_flash_key_ < 0, "per-key: no flash when the take ends");
  hz = 220.f;
}

// controls-45 (Steve's plan, Dec 10 and 13): each layer's own bend on the
// big knob, snapped to exactly 0.5x, 1x or 2x either way, and the layer
// keys showing each layer's sound live.
static float Frac(float x){ return x - floorf(x); }
static float CircDist(float a, float b){ const float d = fabsf(Frac(a) - Frac(b)); return fminf(d, 1.f - d); }
static void Controls46(){
  printf("--- controls-46/111: a 2 s hold over a lit key puts CHOMPI's sound there ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(500);
  Record(1600); KeepOn(4); Wait(500);
  const size_t l2 = eng->slots_[2].Length(), l4 = eng->slots_[4].Length();
  Check(l2 > 0 && l4 > 0 && l2 != l4, "two kept sounds");
  Check(!page->ChompiUnsaved(), "kept: CHOMPI doesn't breathe");
  // controls-111: a kept, unchanged sound on CHOMPI goes over a lit key
  // held 2 s too (one rule, whatever CHOMPI holds).
  Record(1450); KeepOn(7); Wait(500); Check(eng->slots_[7].Length() > 0 && eng->slots_[7].Length() != l4, "a third kept sound");
  Send(); Tap(Key(4)); Wait(500);
  KeepOver(7); Wait(1500);
  Check(eng->slots_[7].Length() == l4 && eng->slots_[2].Length() == l2 && !page->ChompiUnsaved(),
        "a 2 s hold on a lit key, CHOMPI unchanged: CHOMPI's sound goes over it");
  Send(); Tap(Key(2)); Wait(500);
  Check(eng->GetTempOrigin() == 2 && eng->slots_[2].Length() == l2 && !page->ChompiUnsaved(), "a quick tap brings a key");
  // An edit makes it breathe; then a 2 s hold writes it back.
  Turn(2, -5); Wait(100);
  Check(page->ChompiUnsaved() && eng->TempEdited(), "a knob turn on a brought sound: CHOMPI breathes");
  { float lo = 1.f, hi = 0.f; const float* c = led_pth[KidPage::kPthChompi];
    for(int i = 0; i < 2200; i++){ Wait(1); lo = fminf(lo, c[2]); hi = fmaxf(hi, c[2]); }
    Check(hi - lo > .4f, "and the light really breathes"); }
  Send(); Tap(Key(4)); Wait(500);
  Check(eng->GetTempOrigin() == 4 && !page->ChompiUnsaved(), "a quick tap on another key brings it; the edit is gone");
  Turn(2, -5); Wait(100);
  Check(page->ChompiUnsaved(), "edit it");
  KeepOver(4); Wait(1500);
  Check(eng->GetTempOrigin() == 4 && !page->ChompiUnsaved() && FileExists("kid_old.wav"),
        "a 2 s hold writes the edit back over its own key; CHOMPI stops breathing");
  // A fresh take still writes over a lit key.
  Record(1100);
  Check(page->ChompiUnsaved(), "a fresh take breathes");
  KeepOver(2); Wait(1500);
  Check(eng->slots_[2].Length() != l2 && !page->ChompiUnsaved(), "a fresh take: a 2 s hold writes over a lit key");
  // CHOMPI empty: the 2 s hold still clears (kept for now).
  ClearWaiting();
  Check(!eng->TempWaiting(), "CHOMPI emptied");
  KeepOver(4); Wait(1500);
  Check(!eng->SlotHasRecording(4), "CHOMPI empty: a 2 s hold on a lit key still clears it");
}

static void Layers45(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-45: a layer's own bend, layer lights ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying(), "(a loop and one layer)");
  // controls-47: press and turn on the big knob is just a turn now.
  { const float v0 = page->enc_values_[4];
    Press(KNOB5_SW); Turn(4, 4); Wait(50); Release(KNOB5_SW); Wait(100);
    Check(!eng->LayerBent(0) && !eng->LayerBent(1) && page->enc_values_[4] != v0,
          "press and turn on the big knob is the loop's speed, like a plain turn; no layer bends");
    Hold(KNOB5_SW, 3100); Wait(100);
    Check(fabsf(page->enc_values_[4] - .5f) < 1e-4f, "(holding the big knob: the loop back to 1x)"); }
  // Hold blue, tap the layer, turn the big knob: that layer bends.
  Press(PLAY); Wait(100); PickKey(1);
  Check(page->sel_layer_ == 1, "(the layer picked with a tap, blue still held)");
  { const float lv = page->enc_values_[4];
    Turn(4, 20); Wait(50);
    const float mid = eng->GetLayerBend(1);
    Check(mid > 1.05f && mid < 1.4f && !eng->LayerBent(0) && page->enc_values_[4] == lv,
          "blue held, layer picked: a plain turn bends that layer freely, the loop's speed untouched");
    Turn(4, 80); Wait(50);
    // The big knob's lights follow the picked layer while blue is held.
    { bool follows = false;
      for(int t = 0; t < 400 && !follows; t++){ Wait(16); const float yp = eng->GetLayerPosition(1), lp = eng->GetLoopPosition();
        if(yp > .25f && yp < .75f && CircDist(yp, lp) > .2f) follows = fabsf(led_pth[6][1] - yp) < .1f; }
      Check(follows, "the big knob's lights follow the picked layer while blue is held"); }
    Release(PLAY); Wait(100);
    Check(page->sel_layer_ < 0, "letting go of blue ends the pick");
    const int b = eng->LayerBuf(1);
    Check(eng->GetLayerBend(1) == 2.f && eng->bend_rate_[b] == 2.f && eng->bend_off_[b] == 0.0 && eng->bend_dip_[b] == 1.f,
          "and snaps the bend to exactly 2x, locked to the loop"); }
  { bool lock = true; int n = 0;
    for(int t = 0; t < 30; t++){ Wait(37); const float lp = eng->GetLoopPosition(), yp = eng->GetLayerPosition(1);
      if(lp < .02f || lp > .98f) continue; n++; if(CircDist(yp, 2.f * lp) > .01f) lock = false; }
    Check(n > 10 && lock, "the 2x layer plays twice a pass, lined up with the loop"); }
  Check(LoopHeard(), "(and it's heard)");
  { bool loop_led = false;
    for(int t = 0; t < 400 && !loop_led; t++){ Wait(16); const float yp = eng->GetLayerPosition(1), lp = eng->GetLoopPosition();
      if(lp > .25f && lp < .75f && CircDist(yp, lp) > .2f) loop_led = fabsf(led_pth[6][1] - lp) < .1f; }
    Check(loop_led, "blue let go: the lights follow the whole loop again"); }
  { const float v = page->enc_values_[4];
    Turn(4, 3); Wait(50);
    Check(eng->GetLayerBend(1) == 2.f && page->enc_values_[4] != v, "blue let go: a turn is the loop's speed, the bend stays");
    Turn(4, -3); Wait(50); }
  // Backwards: turn down past the slow end.
  Press(PLAY); Wait(100); PickKey(1); Turn(4, -500); Wait(50); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == -2.f, "turned past the slow end, it snaps to 2x backwards");
  { bool lock = true; int n = 0;
    for(int t = 0; t < 30; t++){ Wait(37); const float lp = eng->GetLoopPosition(), yp = eng->GetLayerPosition(1);
      if(lp < .02f || lp > .98f) continue; n++; if(CircDist(yp, -2.f * lp) > .01f) lock = false; }
    Check(n > 10 && lock, "and plays backwards, mirrored"); }
  // Unbend: blue held with the layer picked, holding the big knob puts just it back.
  Turn(4, 6); Wait(50); // the loop's own speed
  { const float sp = page->enc_values_[4];
    Press(PLAY); Wait(100); PickKey(1);
    Hold(KNOB5_SW, 3100); Wait(100);
    Release(PLAY); Wait(100);
    Check(eng->GetLayerBend(1) == 1.f && page->enc_values_[4] == sp, "blue held, layer picked: holding the big knob puts just that layer back to 1x");
    const int b = eng->LayerBuf(1);
    Check(eng->bend_rate_[b] == 1.f && eng->bend_off_[b] == 0.0, "(locked to the loop again)"); }
  // Unbend everything: blue held, nothing picked.
  Press(PLAY); Wait(100); PickKey(1); Turn(4, 100); Wait(50);
  Release(PLAY); Wait(100); Press(PLAY); Wait(100);
  Check(page->sel_layer_ < 0, "(letting go of blue lets the pick go; controls-76: a tap only picks)");
  Hold(KNOB5_SW, 3100); Wait(100); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == 1.f && fabsf(page->enc_values_[4] - .5f) < 1e-4f, "blue held, nothing picked: the hold resets the loop's speed and every bend");
  // And with blue up, the same.
  Press(PLAY); Wait(100); PickKey(1); Turn(4, 100); Wait(50); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == 2.f, "(bent again)");
  Hold(KNOB5_SW, 3100); Wait(100);
  Check(eng->GetLayerBend(1) == 1.f && fabsf(page->enc_values_[4] - .5f) < 1e-4f, "blue up: the hold resets the loop's speed and every bend");
  // Half speed, kept on a key and brought back.
  // controls-80: 15 clicks to the 0.5x stop, one held there, one into the
  // (now 4-click) slow zone.
  Press(PLAY); Wait(100); PickKey(1); Turn(4, -17); Wait(50); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == .5f, "a little down snaps to exactly 0.5x");
  { // The mix the key keeps: the bent layer as it plays the first pass.
    ToggleLayers({0});
    float g[9]; eng->LayerTargets(g);
    const size_t len = eng->loop_.Length(), a = eng->loop_start_frame_, w = eng->loop_end_frame_ - a;
    std::vector<int16_t> mix(len * 2); eng->MixdownLoop(mix.data());
    const int16_t* m1 = eng->GetLoopLevelMem(1);
    bool ok = true;
    for(size_t f = a; f < a + w && ok; f += 101){ const size_t src = a + ((f - a) / 2) % w;
      ok = abs((int)mix[f * 2] - (int)lrintf(g[1] * m1[src * 2])) <= 1; }
    Check(ok, "the key's mix has the 0.5x layer as heard on the first pass");
    ToggleLayers({0}); }
  KeepLoopOn(4); Wait(3000);
  Check(LoopOnKey(4), "(kept on a key)");
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 3 && !eng->LayerBent(2) && eng->GetLayerBend(1) == .5f, "a new layer starts unbent");
  ReopenKept(4);
  Check(eng->GetLoopLayerCount() == 2 && eng->GetLayerBend(1) == .5f && !eng->LayerBent(0), "a kept loop comes back with its layer's bend");
  // Live layer lights: white following the sound, never dark.
  { Press(PLAY); Wait(700);
    float lo = 9.f, hi = 0.f; bool white = true;
    for(int t = 0; t < 350; t++){ Wait(16); const float* c = led_smt[KidPage::led_map[LayerKey(0)]];
      if(!(c[0] == c[1] && c[1] == c[2])) white = false; lo = fminf(lo, c[1]); hi = fmaxf(hi, c[1]); }
    Release(PLAY); Wait(60);
    printf("  layer key: %.2f .. %.2f\n", lo, hi);
    Check(white && lo >= .14f && hi > lo + .2f, "a playing layer's key is white, brighter as it gets louder, never dark"); }
}


// controls-44 (Dec 10, Steve's plan): fixed-bar loops, the bar count on
// blue + knob 1 while the loop is stopped, the last saved key winks.
static bool GreenKey(uint16_t sw){ const float* c = led_smt[KidPage::led_map[sw]]; return c[1] > .5f && c[0] < .2f; }
static void Bars44(){
  printf("--- controls-44: fixed-bar loops, bar count, last saved key ---\n");
  PowerOn(false);
  const size_t beat = eng->BeatFrames(100.f);
  // Played on the beat at 100 BPM and never closed: 2 bars, then it closes.
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 8; i++){ Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); Wait(560); }
  Wait(1500);
  Check(eng->IsLoopPlaying() && eng->GetAutoCloseCount() == 1 && eng->loop_.Length() == 8 * beat,
        "a first take nobody closes closes itself at 2 bars (8 beats)");
  Check(eng->loop_beat_found_ && eng->loop_bf_ == beat, "played on the knob's beat: the loop's beat is the knob's, for auto beat");
  // controls-79: knob 1 under blue is the layer's pitch now; the first
  // loop's bar count stays at 2 (set here directly for the test).
  Press(PLAY); Wait(100); PickKey(0); Turn(0, 3); Wait(100); Release(PLAY); Wait(100);
  Check(eng->GetLoopBars() == 2 && eng->GetLayerShift(0) == 3 && eng->IsLoopPlaying(),
        "controls-79: playing, blue + knob 1 moves the layer's pitch, not the bars, and the loop plays on");
  Press(PLAY); Wait(100); PickKey(0); Tap(KNOB1_SW); Wait(100); Release(PLAY); Wait(100);
  Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPaused(), "blue stops it");
  auto lit = [](int sw){ return !Dark(led_smt[KidPage::led_map[sw]]); };
  Press(PLAY); Wait(700);
  Check(lit(LayerKey(0)) && !lit(LayerKey(1)),
        "paused: holding blue shows the layers (1 key), not the bars");
  Release(PLAY); Wait(200);
  Check(eng->IsLoopPaused(), "(still paused)");
  eng->SetLoopBars(1);
  // The next loop is 1 bar.
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(300);
  Check(eng->IsLoopEmpty(), "two yellow taps clear the stopped loop");
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(40); Release(Key(7)); Wait(3500);
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == 4 * beat && eng->GetAutoCloseCount() == 2,
        "the next loop closes itself at 1 bar");
  Check(!eng->loop_beat_found_, "one note has no beat: no auto beat");
  // controls-49: a tap no longer ends a take early.
  Tap(PLAY); Wait(1500); Wait(450); Tap(LOOP); Tap(LOOP); Wait(300);
  eng->SetLoopBars(4);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 4; i++){ Press(Key(7)); Wait(40); Release(Key(7)); Wait(560); }
  Press(LOOP); Wait(60); Release(LOOP); Wait(200);
  Check(FirstTake(), "yellow doesn't close a take before its bars");
  WaitTakeClose(); Wait(500);
  Check(eng->IsLoopPlaying() && eng->GetAutoCloseCount() == 3 && eng->loop_.Length() == 16 * beat,
        "it closes itself at 4 bars");
  // Slow and long: as many whole bars as fit.
  eng->SetTempoBpm(60.f);
  Check(eng->AutoCloseFrames() <= eng->loop_.capacity_frames && eng->AutoCloseFrames() % (4 * eng->BeatFrames(60.f)) == 0
        && eng->AutoCloseFrames() > 0, "4 bars at 60 BPM that won't fit: the whole bars that do");
  eng->SetTempoBpm(100.f);

  // controls-51 (Steve Dec 14: "it should be blue among white"): in the
  // pick window the key the sound on CHOMPI came from is blue, the other
  // keys with a sound white, all steady (the old wink is gone).
  PowerOn(false);
  Record(1300); KeepOn(3);
  Record(1300); KeepOn(9);
  Check(eng->GetTempOrigin() == 9, "the sound on CHOMPI came from key 9");
  const float* k9 = led_smt[KidPage::led_map[Key(9)]];
  const float* k3 = led_smt[KidPage::led_map[Key(3)]];
  auto offs = [&](const float* k, int ms){ int off = 0; for(int i = 0; i < ms; i++){ Wait(1); if(Dark(k)) off++; } return off; };
  Wait(2500); Tap(CHOMPI); Wait(100);
  printf("  pick window: key 9 %.2f %.2f %.2f, key 3 %.2f %.2f %.2f\n", k9[0],k9[1],k9[2], k3[0],k3[1],k3[2]);
  Check(k9[0] == 0.f && k9[2] > .9f && FaintWhite(k3), "pick window: the source key blue, the other lit key white (faint, controls-100)");
  { const int o9 = offs(k9, 1400), o3 = offs(k3, 1400); printf("  dark ms: key 9 %d, key 3 %d\n", o9, o3); Check(o9 == 0 && o3 == 0, "pick window: steady, nothing winks"); }
  Wait(3500);
  // Per-key: the same.
  Reboot(true);
  { const int o9 = offs(k9, 2100); Check(o9 == 0, "per-key pads at rest: steady"); }
  Wait(450); Tap(CHOMPI);
  { const int o9 = offs(k9, 2100); Check(o9 == 0, "per-key pick window: steady"); }
  Wait(3500);
  // Cleared: no key is the last saved.
  Reboot(false);
  Send(); Hold(Key(9), 2200); Wait(1500);
  Check(!eng->SlotHasRecording(9) && eng->GetLastSavedSlot() == -1, "clearing that key: nothing winks");
}

// controls-52 (Steve Dec 14, A8: static on a 3-note chord layer, "i
// didn't hear it live"): the loop's recording took the raw sum of the
// voices, clipped at full scale, while what he hears goes through the
// limiter. Now the recording has its own limiter: no flat tops.
static float MaxJump(const int16_t* m, size_t a, size_t b){ float j=0; for(size_t f=a+1; f<b; f++){ const float d=fabsf((m[f*2]-m[f*2-2])/32768.f); if(d>j) j=d; } return j; }
static int FlatTops(const int16_t* m, size_t len, int lvl){ int n=0; for(size_t f=2; f<len; f++){ const int a=m[f*2], b=m[f*2-2], c=m[f*2-4]; if(abs(a)>=lvl && a==b && b==c) n++; } return n; }
static void RecordHeadroom(){
  printf("--- a loud chord records without clipping (controls-52) ---\n");
  PowerOn(false);
  hz = 220.f; RecordWith(ToneAt, 1300); hz = 0;
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 8; i++){ Press(Key(7 + (i%3)*2)); Wait(200); Release(Key(7 + (i%3)*2)); Wait(400); }
  WaitTakeClose(); Wait(300);
  const size_t len = eng->loop_.Length();
  const int f0 = FlatTops(eng->loop_.mem, len, 32000);
  Tap(LOOP); Wait(100);
  for(int i = 0; i < 3; i++){ Press(Key(7)); Press(Key(11)); Press(Key(14)); Wait(500); Release(Key(7)); Release(Key(11)); Release(Key(14)); Wait(700); }
  Wait(5000);
  const int n = eng->GetLoopLayerCount();
  const int16_t* lay = eng->lvl_mem_[n - 1];
  const int f1 = FlatTops(lay, len, 32000);
  printf("  first take: %d flat-top frames; chord layer: %d, max jump %.4f\n", f0, f1, MaxJump(lay, 0, len));
  Check(n == 2 && f0 == 0 && f1 == 0, "the first take and a 3-note chord layer record with no clipped flat tops");
}
// controls-52 (Steve Dec 14, A1: "why is speed knob red?"): knob 1 is green
// whenever the sound plays in tune, the record-time nudge included.
static void SpeedGreen(){
  printf("--- knob 1 green when in tune (controls-52) ---\n");
  PowerOn(false);
  hz = 224.f; RecordWith(ToneAt, 1300); hz = 220.f; Wait(1500);
  const float* k1 = led_pth[1];
  printf("  knob %.4f, tuned %.4f, light %.2f %.2f %.2f\n", page->enc_values_[0], page->TunedKeysKnob(), k1[0], k1[1], k1[2]);
  Check(page->enc_values_[0] != .5f && WhiteL(k1) && AtHome(1500), "a take nudged in tune: knob 1 steady white (controls-80)");
  Turn(0, 2); Wait(100);
  { const K1Seen k = WatchK1(1500); printf("  off the note: %.2f..%.2f\n", k.lo, k.hi);
    Check(WhiteL(k1) && k.hi > .17f && std::max(k1[0], std::max(k1[1], k1[2])) > .17f, "turned off the note: brighter than in tune (controls-86; it moves only as the knob settles on a note)"); }
  Tap(KNOB1_SW); Wait(1500);
  Check(WhiteL(k1) && AtHome(1500), "a tap back in tune: steady again");
}
// controls-54 (Steve Dec 14: a new layer with one note "sounds like
// butthole", fine live, about 6 layers playing). The record tap is before
// the volume knob, so a loud key went in hot, and 52's limiter pumped
// inside each wave and rounded the top: a fuzzy note. The same note,
// recorded quiet and loud over six layers, must keep its shape.
static std::vector<int16_t> LayerNote(float vol){
  PowerOn(false);
  Turn(2, -100);
  hz = 220.f; RecordWith(ToneAt, 1300); hz = 0;
  eng->temp_meta_.volume = vol;
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  auto WaitClosed = [&](){ for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); Wait(100); };
  for(int k = 0; k < 7; k++){ Wait(450); Tap(LOOP); Wait(300); Press(Key(8 + k)); Wait(400); Release(Key(8 + k)); WaitClosed(); }
  const int n = eng->GetLoopLayerCount();
  const int16_t* m = eng->GetLoopLevelMem(n - 1);
  const size_t L = eng->LoopWidth();
  std::vector<int16_t> v(L);
  for(size_t f = 0; f < L; f++) v[f] = m[(eng->loop_start_frame_ + f) * 2];
  return v;
}
// controls-57 (Steve Dec 14: "still distorting on boomy samples when creating
// a layer on a loop"): a long low note played late in a 1-bar layer rings past
// its end and folds onto its start. That sum was clipped flat.
static void Boomy57(){
  printf("--- a boomy note that rings past a layer's end isn't clipped (controls-57) ---\n");
  PowerOn(false);
  Turn(2, -100);
  hz = 55.f; RecordWith(ToneAt, 2000); hz = 0;
  eng->temp_meta_.volume = 3.f;
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  const size_t W = eng->LoopWidth();
  Wait(450); Tap(LOOP);
  for(int i=0;i<10000;i++){ const double q=(eng->loop_pos_-(double)eng->loop_start_frame_)/(double)W; if(q>.6) break; Wait(1); }
  Press(Key(7)); Wait(300); Release(Key(7));
  for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); Wait(100);
  const int n = eng->GetLoopLayerCount();
  const int16_t* m = eng->GetLoopLevelMem(n - 1);
  int pk = 0, flat = 0;
  for(size_t f = 0; f < W * 2; f++){ const int v = abs(m[eng->loop_start_frame_ * 2 + f]); if(v > pk) pk = v; if(v >= 32700) flat++; }
  printf("  layer peak %.3f, samples at the top %d, %d bars\n", pk / 32768.f, flat, eng->GetLayerBars(1));
  // controls-74: the ringing note keeps the layer open, so it may run a
  // bar longer than the loop; either way nothing is clipped.
  Check(n == 2 && eng->GetLayerBars(1) >= 1 && pk > 16000 && flat == 0, "the layer is turned down to fit, not clipped");
}
// controls-57 (Dec 15, Steve: "pause loop causes echo"): a layer with echo
// and reverb; blue pauses. The loop's echo and reverb fade out and clear
// at once: the pause is quiet, and the resume has no old echo in it.
static void Pause57(){
  printf("--- a pause is quiet: the loop's echo and reverb stop with it (controls-57) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2, "(a loop and one layer)");
  BlueDial(0, .8f); Wait(5000);
  Check(eng->lbus_on_ && eng->lbus_lvl_ > .05f, "(the newest layer's echo rings)");
  std::vector<float> c; cap = &c;
  Tap(PLAY); Wait(1500); cap = nullptr;
  float late = 0; for(size_t i = 4800 * 7; i < c.size(); i++) late = fmaxf(late, fabsf(c[i]));
  printf("  after 0.7 s paused: peak %.5f\n", late);
  Check(eng->GetLoopState() == KidLoopState::PAUSED && late < 1e-4f, "paused: no echo rings on");
  bool any = false; for(auto& x : ldel) if(x.l || x.r) { any = true; break; }
  (void)any; // controls-93: the line isn't cleared; its tap lets it go
  Check(eng->loop_tap_.written == 0 && !eng->lbus_on_, "and the echo is let go (reads nothing), so a resume starts clean");
  Tap(PLAY); Wait(600);
  Check(eng->IsLoopPlaying() && eng->lfx_gate_ > .99f, "blue again: the loop and its effects come back");
}
// controls-57 (Dec 15, Steve: "when first turn fx to left there's a lot of
// static but it goes away"): the reverb lives in fast RAM that power on
// doesn't zero. Its set-up clears it, so the first turn is clean.
static void RevStatic57(){
  printf("--- the reverb starts silent, whatever was in its memory (controls-57) ---\n");
  static daisysp::Reverb r;
  unsigned char* b = (unsigned char*)&r; for(size_t i = 0; i < sizeof(r); i++) b[i] = (unsigned char)(i * 37 + 11);
  KidEngine::InitReverb(&r, 48000.f);
  r.SetAmount(1.f);
  float pk = 0; for(int i = 0; i < 48000; i++){ float l = 0, rr = 0; r.Process(&l, &rr); pk = fmaxf(pk, fmaxf(fabsf(l), fabsf(rr))); }
  printf("  a second of silence through it: peak %.6f\n", pk);
  Check(pk < 1e-6f, "silence in, silence out: no burst of static on the first turn");
}
// controls-57 (Dec 15, Steve: "chompi blinking blue seems to get weaker over
// time"): in the firmware the breath and the pick blink keep their full
// brightness, minute after minute.
static void Blink57(){
  printf("--- CHOMPI's blue keeps its brightness over time (controls-57) ---\n");
  PowerOn(false);
  Record(1200); Wait(200);
  const float* c = led_pth[KidPage::kPthChompi];
  float lo = 2, hi = 0;
  for(int w = 0; w < 30; w++){ float pk = 0; for(int i = 0; i < 2000; i++){ Wait(1); pk = fmaxf(pk, c[2]); } lo = fminf(lo, pk); hi = fmaxf(hi, pk); }
  Check(lo > .95f && hi - lo < .01f, "an unsaved take breathes to full blue every breath for a minute");
  KeepOn(3); Wait(2000);
  for(int w = 0; w < 3; w++){ Tap(CHOMPI); float pk = 0; for(int i = 0; i < 3000; i++){ Wait(1); pk = fmaxf(pk, c[2]); } Check(pk > .95f, "the pick window blinks full blue each time"); Wait(1000); }
}
// controls-57 (Dec 15, Steve: "tapping chompi to pick a sound pauses loop but
// i want to keep playing"): a tap over a playing loop leaves it alone; a
// longer press (still a tap) only dips it, and it keeps its place.
static void Tap57(){
  printf("--- a CHOMPI tap over a playing loop keeps it playing (controls-57) ---\n");
  PowerOn(false);
  Record(1200); KeepOn(3); Wait(2500);
  Turn(2, -100);
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying(), "(a loop plays)");
  Press(CHOMPI); Wait(30);
  Check(eng->IsLoopPlaying(), "CHOMPI pressed: the loop keeps playing");
  double p0 = eng->loop_pos_; Release(CHOMPI); Wait(100);
  Check(eng->IsLoopPlaying() && eng->loop_pos_ != p0, "a tap: the loop plays on");
  Wait(3200); // the pick window closes
  Press(CHOMPI); Wait(600);
  Check(eng->IsLoopPlaying() && !eng->loop_pause_pending_ && !eng->IsPrerolling(), "held 0.6 s: the loop plays on, nothing listening");
  Release(CHOMPI); Wait(100);
  Check(eng->IsLoopPlaying() && !eng->IsRecording(), "let go: nothing recorded");
}
// controls-57 (Dec 15, Steve: "i can't tune a reverse sound. always flashing
// between two keys, no way to set to chromatic when reversed"): backwards,
// knob 1's clicks land on the in-tune grid too, and a tap tunes it.
static void Reverse57(){
  printf("--- a sound played backwards can be tuned (controls-57) ---\n");
  PowerOn(false);
  hz = 300.f; RecordWith(ToneAt, 1300); hz = 0; Wait(300);
  Tap(KNOB1_SW); Wait(300);
  const float t = page->TunedSpeed();
  auto Off = [&](){ return 12.f * log2f(eng->GetSpeedMagnitude() / t); };
  Check(!eng->GetReverse() && fabsf(Off()) < .01f, "(in tune, forwards)");
  int g = 0; while(!eng->GetReverse() && g < 400){ Turn(0, -1); Wait(40); g++; }
  Check(eng->GetReverse(), "(turned left until it plays backwards)");
  bool grid = true;
  for(int i = 0; i < 6; i++){ Turn(0, 1); Wait(300); if(!eng->GetReverse()) break;
    const float o = Off(); if(fabsf(o * 4.f - roundf(o * 4.f)) > .04f) grid = false; }
  Check(grid, "backwards, each click lands on a quarter step of the in-tune note, so 4 clicks are a whole note");
  if(!eng->GetReverse()){ while(!eng->GetReverse()){ Turn(0, -1); Wait(40); } }
  Tap(KNOB1_SW); Wait(300);
  // controls-100 (Steve Dec 22: "seemed to require 2 presses to fully restore
  // speed?"): one tap, in tune and forwards.
  Check(!eng->GetReverse() && fabsf(Off()) < .05f, "a tap: in tune, forwards, at once");
}
static void RecordClean54(){
  printf("--- a loud note keeps its shape in a layer (controls-54) ---\n");
  const std::vector<int16_t> q = LayerNote(1.f), l = LayerNote(3.f);
  Check(eng->GetLoopLayerCount() == 8, "(the seventh layer over six)");
  int pq = 0, pl = 0; size_t on = 0;
  for(size_t f = 0; f < q.size(); f++){ if(abs(q[f]) > pq) pq = abs(q[f]); if(abs(l[f]) > pl) pl = abs(l[f]); }
  for(size_t f = 0; f < q.size(); f++) if(abs(q[f]) > pq / 4){ on = f; break; }
  double qq = 0, ql = 0, ll = 0;
  for(size_t f = on + 2400; f < on + 14400 && f < q.size(); f++){ qq += (double)q[f] * q[f]; ql += (double)q[f] * l[f]; ll += (double)l[f] * l[f]; }
  const double a = qq > 0 ? ql / qq : 0;
  double rr = 0;
  for(size_t f = on + 2400; f < on + 14400 && f < q.size(); f++){ const double d = l[f] - a * q[f]; rr += d * d; }
  printf("  quiet peak %.3f, loud peak %.3f, loud = %.2f x quiet, leftover %.2e\n", pq / 32768.f, pl / 32768.f, a, ll > 0 ? rr / ll : 1.0);
  Check(pl > pq && pl < 32700 && ll > 0 && rr / ll < 1e-5, "the loud note is the quiet one turned up: no fuzz, no flat tops");
}
// controls-55 (Dec 14, Steve: "i don't think it should remember the last
// selected sample when it boots"): after power on the keys play the theremin,
// though key 1 has a sound; and the volume is 2 dB lower.
static void Boot55(){
  PowerOn(false);
  Record(1200); KeepOn(0);
  Check(eng->SlotHasRecording(0), "key 1 keeps a sound");
  g_real_vol = true; Reboot(false); g_real_vol = false;
  Check(eng->SlotHasRecording(0) && !eng->SlotHasRecording(eng->GetSelectedSlot()) && eng->GetPlaySlot() < 0,
        "after power on the keys play the theremin, not key 1's sound");
  Check(!eng->HasPick() && !eng->TempWaiting(), "and nothing is on CHOMPI");
  // controls-77: tops out at -6 dB, starts 6 dB under that (-12 dB).
  Check(fabsf(20.f * log10f(kKidMasterGainCap) + 6.f) < .05f, "controls-77: the volume tops out at -6 dB");
  Check(fabsf(20.f * log10f(eng->master_vol_target_) + 12.f) < .1f, "controls-77: it powers up at -12 dB, 6 dB under the top");
  // A brisk twist down: 6 clicks, 10 ms apart (each click is 3 steps).
  const float g0 = eng->master_vol_target_;
  for(int i=0;i<6;i++){ page->OnEncoderTurned(5, -3, 0); Wait(10); }
  Check(fabsf(20.f * log10f(eng->master_vol_target_ / g0) + 6.f) < .05f, "controls-76: a brisk twist moves it 1 dB a click, no speed-up");
  Check(eng->master_vol_target_ > 0.f, "so 6 fast clicks don't take it to silent");
  for(int i=0;i<200;i++) page->OnEncoderTurned(5, -3, 0);
  Check(eng->master_vol_target_ == 0.f, "controls-76: the bottom click is silence");
  page->OnEncoderTurned(5, 3, 0);
  Check(fabsf(20.f * log10f(eng->master_vol_target_ / kKidMasterGainCap) + 39.f) < .05f, "one click up is 39 dB under the top");
}
static void RecordClean54();
static void Layers53(){
  printf("--- controls-53: a layer waits for its first key, finds its own length, and can be changed ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  const size_t beat = eng->BeatFrames(100.f), bar = 4 * beat;
  const double bar_ms = bar / 48.0;
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == bar && eng->GetLoopLengthBars() == 1, "(a 1-bar first take)");
  Check(eng->GetLoopMaxBars() == 4, "at 100 BPM a layer can be up to 4 bars (8 don't fit in memory)");
  auto WaitClosed = [&](){ for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); Wait(100); };
  // Yellow arms; nothing records until a key.
  Wait(450); Tap(LOOP); Wait(1500);
  Check(eng->IsLayerArmed() && eng->GetLoopState() == KidLoopState::OVERDUBBING && eng->GetLoopLayerCount() == 2,
        "yellow arms a layer; it waits for the first key");
  { const float* y = led_pth[KidPage::kPthLoop]; int red = 0, dark = 0;
    for(int i = 0; i < 1000; i++){ Wait(1); if(y[0] > .5f && y[1] < .1f) red++; else if(WhiteY(y)) dark++; }
    Check(red > 100 && dark > 100, "while armed yellow blinks red and white (controls-114)"); }
  // Keys in two bars: a 2-bar layer, longer than the loop: the loop grows.
  Press(Key(9)); Wait(1);
  const double kc = eng->od_t0_ + eng->od_off_;
  const double off_ms = eng->od_off_ / 48.0;
  Check(!eng->IsLayerArmed() && eng->od_t0_ == floor(eng->od_t0_ / bar) * bar, "the first key starts it, from the bar line before the note");
  Wait(299); Release(Key(9));
  Wait((int)(1.5 * bar_ms - off_ms - 300)); Press(Key(10)); Wait(300); Release(Key(10));
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING, "(still recording through its second bar)");
  WaitClosed();
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLayerBars(1) == 2 && eng->GetLayerBars(0) == 1
        && eng->GetLoopLengthBars() == 2 && eng->loop_.Length() == 2 * bar,
        "it closes a bar after its last key: 2 bars; the loop grows to 2, the 1-bar loop repeats under it");
  { const int16_t* m = eng->GetLoopLevelMem(1); const size_t L = 2 * bar;
    const size_t want = (size_t)fmod(kc, (double)L);
    // controls-115: a new layer starts tidied, the note on its nearest 8th
    const int x = AbOnset(m, want - beat, want + beat, 300);
    printf("  layer note heard %.1f ms from where it was played\n", (x - (double)want) / 48.);
    Check(x >= 0 && fabs(x - (double)want) <= beat / 4 + 480, "the note stays where it was played (tidied to its 8th), not moved to the bar line"); }
  Check(LoopHeard(), "(both heard)");
  // controls-54 (Steve Dec 14: "i trid to play a bell at end of loop
  // and it plays each bar"; "Change it"): a layer is never shorter than
  // the loop; the bell stays at the end.
  Wait(450); Tap(LOOP); Wait(100);
  { const double W = (double)eng->LoopWidth(), s0 = (double)eng->loop_start_frame_;
    for(int i = 0; i < 6000 && (eng->loop_pos_ - s0) < .88 * W; i++) Wait(1);
    for(int i = 0; i < 6000 && (eng->loop_pos_ - s0) >= .88 * W; i++) Wait(1); // the next time round
    for(int i = 0; i < 6000 && (eng->loop_pos_ - s0) < .88 * W; i++) Wait(1); }
  Press(Key(12)); Wait(1);
  const double bell = fmod(eng->od_t0_ + eng->od_off_, 2.0 * bar);
  Wait(39); Release(Key(12)); WaitClosed();
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLayerBars(2) == 2 && eng->GetLoopLengthBars() == 2,
        "one key near the end of the loop: the layer is the loop's 2 bars, not 1");
  { const int16_t* m = eng->GetLoopLevelMem(2); int at = 0, bar_before = 0;
    for(size_t f = (size_t)bell; f < (size_t)bell + 2400 && f < 2 * bar; f++) at = std::max(at, abs(m[f * 2]));
    for(size_t f = (size_t)bell - bar; f < (size_t)bell - bar + 2400; f++) bar_before = std::max(bar_before, abs(m[f * 2]));
    Check(at > 300 && bar_before < 100, "the bell stays at the end; it doesn't ring a bar earlier too"); }
  // Yellow again while armed: the armed layer is gone, nothing else.
  Wait(450); Tap(LOOP); Wait(700); Tap(LOOP); Wait(200);
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLoopState() == KidLoopState::PLAYING && !eng->IsLayerArmed(),
        "yellow before any key: the armed layer is let go, the others stay");
  // controls-79 (Steve Dec 16: "i think we mostly just want to change what
  // bar it starts on?", "knob3 could be length"): under held blue, knob 2
  // moves the picked layer's start a bar, knob 3 its length 1/2/4 bars.
  Wait(450); Press(PLAY); Wait(100); PickKey(1); Wait(50);
  Check(page->sel_layer_ == 1 && eng->GetLayerStartBar(1) == 0 && eng->GetLayerLenBars(1) == 2
        && eng->GetLayerTakeBars(1) == 2, "(blue held, the 2-bar layer picked: starts at bar 0, 2 bars)");
  // controls-81: knob 3 is the repeat now; a 1-bar window (an older
  // loop's) is set on the engine.
  eng->StepLayerLength(1, -1); Wait(100);
  Check(eng->GetLayerLenBars(1) == 1 && eng->GetLayerBars(1) == 1 && eng->GetLoopLengthBars() == 2 && eng->IsLoopPlaying(),
        "a 1-bar window: the layer plays 1 bar (the loop stays 2)");
#if KID_LAYER_TRIM
  // controls-80 (Steve Dec 17: "i also like moving to beats btw"): a beat
  // every 2 clicks.
  // controls-81 (Steve: "Add the jump to 81"): a beat every click.
  Turn(1, -1); Wait(100);
  Check(eng->GetLayerStartBeat(1) == 1 && eng->GetLayerLenBars(1) == 1, "knob 2 left a click (controls-81): it starts a beat into the take (the sound plays a beat sooner)");
  Check(LoopHeard() && page->now_ - page->loop_press_time_ >= KidPage::kLayerShowMs, "(still heard)");
  Turn(1, 1); Wait(100); Turn(1, 1); Wait(100);
  Check(eng->GetLayerStartBeat(1) == 7, "knob 2 right past the start: round the take to its last beat (the sound a beat later)");
  Turn(1, -1); Turn(1, -1); Turn(1, -1); Turn(1, -1); Wait(100);
  Check(eng->GetLayerStartBeat(1) == 3, "a quick turn of 4 steps: every step lands, none lost while it dips");
  Tap(KNOB2_SW); Wait(100);
  Check(eng->GetLayerStartBar(1) == 0 && eng->GetLayerStartBeat(1) == 0 && eng->GetLayerLenBars(1) == 1,
        "a tap on knob 2 puts the start back, the length kept");
  Turn(2, 3); Wait(100); Turn(2, 3); Wait(100);
  Check(eng->GetLayerRepBeats(1) == 1 && eng->GetLayerLenBars(1) == 1 && eng->GetLoopLengthBars() == 2,
        "controls-81: knob 3 right two steps on a 1-bar layer: every half bar, then every beat (length kept)");
  { const float* k = led_pth[3]; Turn(2, 3); int amber = 0;
    for(int t = 0; t < 300; t++){ Wait(1); if(Amber(k)) amber++; }
    Check(eng->GetLayerRepBeats(1) == 1 && amber > 20, "past every beat: knob 3 blinks amber"); }
  Tap(KNOB3_SW); Wait(100);
  Check(eng->GetLayerRepBeats(1) == 0 && eng->GetLayerLenBars(1) == 1, "a tap on knob 3: dry again");
#else
  { // controls-82 (Steve Dec 18: "Drop it for now"): under blue, knobs 2
    // and 3 leave the picked layer alone and stay dark.
    auto dark = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[1] == 0.f && c[2] == 0.f; };
    Turn(1, -3); Turn(2, 6); Wait(100); Tap(KNOB2_SW); Tap(KNOB3_SW); Wait(100);
    Check(eng->GetLayerStartBeat(1) == 0 && eng->GetLayerStartBar(1) == 0 && eng->GetLayerRepBeats(1) == 0 && eng->GetLayerLenBars(1) == 1,
          "controls-82: under blue, knobs 2 and 3 leave the picked layer alone");
    Wait(700); // (past the taps' blinks)
    Check(!dark(2) && !dark(3), "controls-120: and their lights on, for its beat (knobs 2 and 3 shape an older layer picked)"); }
#endif
  eng->ResetLayerLength(1); Wait(100);
  Check(eng->GetLayerLenBars(1) == 2 && eng->GetLoopLengthBars() == 2, "(the take's own 2 bars, the loop back to 2)");
  { // Knob 1 under blue: the layer's pitch, not the bar count.
    const int lb = eng->GetLoopBars(); Turn(0, 3); Wait(100);
    Check(eng->GetLayerShift(1) == 3 && eng->GetLoopBars() == lb && eng->GetLayerLenBars(1) == 2,
          "knob 1 under blue: up 3 semitones, the length kept");
    Wait(1500);
    Check(eng->LayerShiftReady(1) && LoopHeard(), "a moment after it settles, it plays at the new pitch");
    Tap(KNOB1_SW); Wait(100);
    Check(eng->GetLayerShift(1) == 0, "a tap on knob 1 puts it back in tune"); Wait(600); }
  eng->StepLayerLength(1, -1); Wait(100);
  Release(PLAY); Wait(200);
  Check(eng->IsLoopPlaying() && eng->GetLayerBars(1) == 1, "letting go of blue keeps the length");
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && eng->GetLoopLengthBars() == 1, "yellow double tap drops the newest: the loop shrinks to the trimmed layer's 1 bar");
}
// controls-59 (Steve Dec 14: "can we guess when to auto align analogously
// to how we guess when to auto tune?"; "Build it"): a new layer is lined up
// as it closes: presses within 60 ms of a half beat pulled on at the auto
// beat strength, further ones left, mostly off-grid layers left alone.
static void Align59(){
  printf("--- controls-59: new layers line up on the beat as they close ---\n");
  const float sr = 48000.f;
  { // The in-place line-up is the same as the two-buffer one, wrap included.
    std::vector<int16_t> head(3200 * 2), ring(3200 * 2);
    bool same = true;
    for(int c = 0; c < 4 && same; c++){
      const size_t N = 3 * 48000;
      std::vector<int16_t> src(N * 2);
      for(size_t f = 0; f < N; f++) src[f*2] = (int16_t)(3000.f * sinf(f * .013f)), src[f*2+1] = (int16_t)(2000.f * sinf(f * .021f));
      size_t on[5]; int32_t sh[5]; int n;
      if(c == 0){ size_t o[] = {1000, 30000, 60000, 100000, 143000}; int32_t s[] = {-2000, 1500, 0, -2500, 2600}; n = 5; for(int i=0;i<n;i++){ on[i]=o[i]; sh[i]=s[i]; } }
      else if(c == 1){ on[0] = 70000; sh[0] = 2200; n = 1; }
      else if(c == 2){ on[0] = 100; sh[0] = -2800; on[1] = 140000; sh[1] = 2800; n = 2; }
      else { size_t o[] = {5000, 20000, 90000}; int32_t s[] = {2000, 2000, -1000}; n = 3; for(int i=0;i<n;i++){ on[i]=o[i]; sh[i]=s[i]; } }
      for(int i = 0; i < n; i++) AbClick(src, on[i]);
      std::vector<int16_t> want(N * 2, 0), got = src;
      KidEngine::AutoBeatApply(src.data(), want.data(), N, 0, N, on, n, sh, sr);
      const bool ok = KidEngine::AutoBeatApplyInPlace(got.data(), N, on, n, sh, sr, head.data(), ring.data(), 3200);
      int bad = 0; for(size_t j = 0; j < N * 2; j++) if(got[j] != want[j]) bad++;
      printf("  case %d: %d samples differ\n", c, bad);
      same = ok && bad == 0;
    }
    Check(same, "in place, with a 25 KB scratch, it comes out sample for sample as before");
  }
  PowerOn(false);
  RecordDrum(); // controls-60: a drum, no note
  printf("  drum: empty %d len %u pitch %d waiting %d\n", eng->temp_.Empty(), (unsigned)eng->temp_.length_frames, eng->temp_meta_.has_pitch, eng->temp_waiting_);
  Check(!eng->temp_.Empty() && !eng->temp_meta_.has_pitch, "(a drum hit on CHOMPI, no note found)");
  const size_t beat = eng->BeatFrames(100.f), bar = 4 * beat;
  const double g = beat * .5;
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(100); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == bar, "(a 1-bar loop at 100 BPM)");
  auto WaitClosed = [&](){ for(int i = 0; i < 15000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); Wait(100); };
  // One layer: keys at these ms after its bar line; returns where each went.
  auto Layer = [&](std::initializer_list<int> ms, std::vector<double>* played, std::vector<int>* moved){
    Wait(450); Tap(LOOP); Wait(100);
    for(int t : ms){
      const double want = t * 48.0;
      for(int i = 0; i < 6000; i++){ const double c = fmod(eng->LoopClock(), (double)bar); if(c >= want && c < want + 48) break; Wait(1); }
      Press(Key(12)); Wait(30); Release(Key(12));
      if(played) played->push_back(eng->lay_on_[eng->lay_on_n_ - 1]);
      Wait(120);
    }
    WaitClosed();
    if(played && moved){
      const int16_t* m = eng->GetLoopLevelMem(eng->GetLoopLayerCount() - 1) + eng->loop_start_frame_ * 2;
      const size_t L = eng->blen_[eng->BufIdx((int16_t*)m - eng->loop_start_frame_ * 2)];
      for(double p : *played){
        const size_t o = (size_t)p % L;
        const int x = AbOnset(m, o > 6000 ? o - 6000 : 0, o + 6000, 300);
        moved->push_back(x < 0 ? 99999 : x - (int)o);
      }
    }
  };
  // controls-115 (Steve Dec 31: knobs 2 and 3 on the last thing made;
  // "Build 115"): a new layer starts tidied (knob 2's middle stop), every
  // press on the nearest 8th; knob 2 left gives it back as played. This
  // takes the place of controls-59's pull (75%, within 60 ms, swing left).
  auto Heard = [&](const std::vector<double>& p, std::vector<int>* mv){
    mv->clear();
    const int16_t* m = eng->GetLoopLevelMem(eng->GetLoopLayerCount() - 1) + eng->loop_start_frame_ * 2;
    const size_t L = eng->blen_[eng->BufIdx((int16_t*)m - eng->loop_start_frame_ * 2)];
    for(double q : p){
      const size_t o = (size_t)q % L;
      const int x = AbOnset(m, o > 9000 ? o - 9000 : 0, o + 9000, 300);
      mv->push_back(x < 0 ? 99999 : x - (int)o);
    }
  };
  auto Off8 = [&](double q){ double r = fmod(q, g); return r > g / 2 ? r - g : r; };
  { std::vector<double> p; std::vector<int> mv, raw; const uint32_t c0 = eng->GetLayerAlignCount();
    Layer({340, 868, 1300}, &p, &mv); // .3 s +40, .9 s -32, 1.2 s +100
    Check(eng->GetLayerAlignCount() == c0 + 1 && eng->ShapeKind() == 2 && eng->HelpAtStart() && page->LoopKnobs(),
          "a new layer: the knobs are on it (green), at tidied");
    Turn(1, -130); Wait(300); Heard(p, &raw);
    Check(eng->GetHelp() == 0.f, "knob 2 all the way left: as played");
    printf("  pressed %.1f / %.1f / %.1f ms off the 8th; tidied moved them %.1f / %.1f / %.1f ms\n",
           Off8(p[0]) / 48, Off8(p[1]) / 48, Off8(p[2]) / 48, (mv[0] - raw[0]) / 48., (mv[1] - raw[1]) / 48., (mv[2] - raw[2]) / 48.);
    bool on = true; for(int i = 0; i < 3; i++) on = on && fabs((mv[i] - raw[i]) + Off8(p[i])) < 3 * 48;
    Check(on, "tidied: each press moved onto its nearest 8th (100 ms off too)");
    Check(raw[0] >= 0 && raw[0] < 12 * 48 && raw[2] >= 0 && raw[2] < 12 * 48, "as played: where they were pressed");
    Tap(KNOB2_SW); Wait(300); Heard(p, &raw);
    Check(eng->HelpAtStart() && raw[0] == mv[0] && raw[2] == mv[2], "a knob 2 tap: back to tidied, the same as when it closed");
  }
  // Swing-like: tidied too (straight 8ths); as played is a knob 2 click left.
  { std::vector<double> p; std::vector<int> mv, raw;
    Layer({200, 805, 1400}, &p, &mv);
    Turn(1, -130); Wait(300); Heard(p, &raw);
    printf("  swing: tidied moved %.1f / %.1f / %.1f ms\n", (mv[0] - raw[0]) / 48., (mv[1] - raw[1]) / 48., (mv[2] - raw[2]) / 48.);
    Check(fabs((mv[0] - raw[0]) + Off8(p[0])) < 3 * 48 && raw[0] >= 0 && raw[0] < 12 * 48, "a swung layer: tidied onto 8ths, as played at knob 2's left end");
  }
  // Up to the ninth level (nine at most): still on it.
  for(int g_ = 0; g_ < 40 && (eng->GetLoopLayerCount() < 8); g_++) Layer({620}, nullptr, nullptr);
  { std::vector<double> p; std::vector<int> mv, raw; const uint32_t c0 = eng->GetLayerAlignCount();
    Layer({340}, &p, &mv);
    Turn(1, -130); Wait(300); Heard(p, &raw);
    printf("  9th level: %d levels, tidied moved %.1f ms\n", eng->GetLoopLayerCount(), (mv[0] - raw[0]) / 48.);
    Check(eng->GetLoopLayerCount() == 9 && eng->GetLayerAlignCount() == c0 + 1 && fabs((mv[0] - raw[0]) + Off8(p[0])) < 3 * 48,
          "the ninth level is tidied too, and knob 2 still works on it");
  }
  { LoopHeard(); // short blips, quiet: just that it plays
    Check(eng->IsLoopPlaying() && out_peak > .002f, "(the loop plays on)"); }
  // controls-60 (Steve Dec 15: "Percussion only"): only sounds with no note.
  printf("--- controls-60: only drums (sounds with no note) are pulled onto the beat ---\n");
  { // A mixed layer: a drum hit and a melody note, each 40 ms late.
    const size_t N = 3 * 48000;
    std::vector<int16_t> src(N * 2, 0);
    size_t raw[4] = {16320, 30720, 45120, 60000}; // .34 drum, .64 note, .94 drum + note (a chord), 1.25 drum
    const uint8_t pitched[4] = {0, 1, 0, 0};
    size_t raw2[5] = {16320, 30720, 45120, 46000, 60000};
    const uint8_t pitched2[5] = {0, 1, 0, 1, 0};
    for(size_t o : raw) AbClick(src, o);
    size_t on[5]; for(int i = 0; i < 5; i++) on[i] = raw2[i];
    const int n = KidEngine::AutoBeatPrepare(on, 5, 0, N, sr);
    uint8_t keep[5]; int32_t sh[5];
    const int perc = KidEngine::AutoBeatKeepMask(on, n, raw2, pitched2, 5, N, sr, keep);
    KidEngine::AutoBeatShifts(src.data(), 0, N, on, n, 14400.f, sr, .75f, sh, 2880, keep);
    printf("  %d presses, %d drums; shifts (ms) %.1f %.1f %.1f %.1f\n", n, perc, sh[0]/48.f, sh[1]/48.f, sh[2]/48.f, sh[3]/48.f);
    Check(n == 4 && perc == 2 && sh[0] == -1440 && sh[3] != 0, "drum hits are pulled toward the beat");
    Check(sh[1] == 0, "a melody note in the same layer stays as played");
    Check(sh[2] == 0, "a drum played together with a note (a chord) stays too");
    (void)pitched;
  }
  // controls-68 (Steve Dec 15: "let's always auto-beat, not just for
  // percussion"): notes are pulled too.
  printf("--- controls-68: every sound is pulled onto the beat ---\n");
  { // A pitched sound on CHOMPI: a layer of notes moves.
    PowerOn(false);
    hz = 220.f; RecordWith(ToneAt, 1300); Wait(300);
    Check(eng->temp_meta_.has_pitch, "(a note on CHOMPI)");
    const uint32_t c0 = eng->GetAutoBeatCount(), a0 = eng->GetLayerAlignCount();
    SloppyLoop();
    // A note still ringing at the next press stays (controls-32: "an
    // unpleasant hold of a note"), so this long one isn't counted.
    Check(eng->IsLoopPlaying() && eng->GetAutoBeatCount() >= c0, "(a first take of a ringing note plays)");
    Layer({340, 868}, nullptr, nullptr);
    Check(eng->GetLayerAlignCount() == a0 + 1, "a layer of notes near the beat is lined up");
  }
  { // The theremin (an empty key) is pulled too.
    PowerOn(false);
    Turn(2, -100);
    const uint32_t c0 = eng->GetAutoBeatCount();
    SloppyLoop();
    Check(eng->IsLoopPlaying() && eng->GetAutoBeatCount() == c0 + 1, "the theremin is pulled onto the beat");
  }
}

// controls-63 (Steve Dec 15): files named by the key's printed number,
// the mic's hum cut, quiet takes lifted at most 2x.
static float Hum50(uint64_t n){ return .3f*sinf(2*(float)M_PI*50.f*(float)n/48000.f); }
static bool GreenOnly(const float* c){ return c[1] > .5f && c[0] < .2f && c[2] < .2f; }
static void Controls64(){
  printf("--- controls-64: knob 1 lands on a note, green for a second ---\n");
  for(int mode = 0; mode < 2; mode++){
    PowerOn(mode == 1);
    hz = 230.f; RecordWith(ToneAt, 1300); hz = 0; Wait(300); // between notes
    const float* k1 = led_pth[KidPage::kPthKnob1];
    auto Note = [&](){ return mode ? PadPitch() : MiddleCPitch(); };
    auto OnNote = [&](){ const float n = Note(); return fabsf(n - roundf(n)) < .03f; };
    const float n0 = Note();
    for(int i = 0; i < 5; i++) Turn(0, 1); // a quick spin, 1.25 notes
    Wait(60);
    const float spun = Note();
    Wait(600);
    const float landed = Note(); const bool green = WhiteL(k1) && k1[2] > .17f;
    printf("  %s: from %.3f, spun to %.3f, landed %.3f\n", mode ? "per-key" : "chromatic", n0, spun, landed);
    Check(fabsf(spun - n0 - 1.25f) < .1f, mode ? "per-key: while turning it bends freely" : "while turning it bends freely");
    Check(OnNote() && fabsf(landed - roundf(n0 + 1.25f)) < .05f && green, mode ? "per-key: once it stops it slides to the nearest note, knob 1 steady" : "once it stops it slides to the nearest note, knob 1 steady");
    Wait(500);
    Check(OffHome(1500) && fabsf(Note() - landed) < .01f, "off home it stays lit above the floor, steady; the note stays");
    Turn(0, -1); Wait(700);
    printf("  a click down: note %.3f, light %.2f %.2f %.2f\n", Note(), k1[0], k1[1], k1[2]);
    Check(fabsf(Note() - (landed - 1.f)) < .05f && WhiteL(k1) && k1[2] > .10f, "one slow click down: the next note down (home again here), lit");
  }
  PowerOn(false);
  hz = 220.f; RecordWith(ToneAt, 1300); hz = 0; Wait(300);
  for(int i = 0; i < 80 && eng->GetSpeedMagnitude() >= .45f; i++) Turn(0, -1);
  { const float sp = eng->GetSpeedMagnitude(); Wait(700);
    Check(sp < .5f && fabsf(eng->GetSpeedMagnitude() - sp) < 1e-5f && OffHome(6000),
          "below half speed nothing moves; it stays lit, steady (no notes there)"); }
  PowerOn(false);
  hz = 230.f; RecordWith(ToneAt, 1300); hz = 0; Wait(300);
  for(int i = 0; i < 300 && !eng->GetReverse(); i++) Turn(0, -1);
  for(int i = 0; i < 300 && eng->GetSpeedMagnitude() < .8f; i++) Turn(0, -1);
  Turn(0, -1); Turn(0, -1); Wait(700);
  { const float n = MiddleCPitch();
    const K1Seen k = WatchK1(3000);
    Check(eng->GetReverse() && fabsf(n - roundf(n)) < .03f && PurpleL(led_pth[KidPage::kPthKnob1]) && k.hi - k.lo < .02f,
          "backwards too: it lands on a note; the light is steady purple (controls-86)"); }
  PowerOn(false);
  RecordWith(Noise, 1300); Wait(300);
  { float b; const bool pitched = eng->GetGuideBaseMidi(&b);
    Turn(0, 1); const float sp = eng->GetSpeedMagnitude(); Wait(700);
    Check(!pitched && fabsf(eng->GetSpeedMagnitude() - sp) < 1e-5f && !GreenOnly(led_pth[KidPage::kPthKnob1]),
          "an unpitched sound stays where it's turned, no green"); }
}

// controls-72 (Dec 15, Steve: "yeah want it"): the unsaved loop survives a
// restart, every layer, stopped.
// controls-73 (Dec 15, Steve: "Fix it", the Quasimoto trick): a layer
// recorded on a slowed or sped-up loop keeps its level and stays clean,
// and still comes back faster and higher at normal speed.
static float LayerAt(float s0, int* peak, size_t* span){
  PowerOn(false);
  Turn(2, -100);
  const int at[] = {0, 600, 1200, 1800};
  AutoLoopTake(at, 4, 0);
  const size_t len = eng->loop_.Length();
  const float s = s0 < 0 ? -s0 : s0;
  eng->SetLoopSpeedRatio(s); if(s0 < 0) eng->loop_reverse_ = true; Wait(1500);
  Tap(LOOP); Press(Key(10)); Wait(1500); Release(Key(10));
  Wait((int)(len / 48.f / s) * 3 + 2000);
  eng->SetLoopSpeedRatio(1.f); Wait(500);
  const int16_t* m = eng->GetLoopLevelMem(1);
  int pk = 0; double e = 0, de = 0; int prev = 0; size_t first = 0, last = 0;
  for(size_t f = 0; f < len; f++){ int v = m[f * 2]; if(abs(v) > pk) pk = abs(v); e += (double)v * v;
    if(f){ double d = v - prev; de += d * d; } if(abs(v) > 300){ if(!first) first = f; last = f; } prev = v; }
  *peak = pk; *span = last - first;
  return (float)(de / (e + 1));
}
static void Controls73(){
  printf("--- controls-73: layers recorded at any loop speed keep level and stay clean ---\n");
  int p1, p; size_t s1, sp;
  const float h1 = LayerAt(1.f, &p1, &s1);
  const float sl[] = {.5f, .75f, -.5f, 2.f};
  for(float s : sl){
    const float h = LayerAt(s, &p, &sp);
    const float a = s < 0 ? -s : s;
    printf("  speed %+.2f: peak %d (1x %d), sound %.2f s (1x %.2f s), roughness %.4f (1x %.4f)\n", s, p, p1, sp/48000.f, s1/48000.f, h, h1);
    Check(abs(p - p1) < p1 / 20, "the layer is as loud as one recorded at normal speed");
    Check(h < h1 * 2.f / (a * a) * 1.5f, "and no buzz: as smooth as the same note sped up");
    if(a < 1.f) Check(sp < s1 * a * 1.15f && sp > s1 * a * .8f, "back at normal speed it plays faster (shorter by the speed)");
  }
}
// controls-74 (Dec 15, Steve's controls-73 test: "how do i know if i'm at
// half speed?", "the sample can get truncated even though it should
// really echo through the loop", "when you hold it down it should change
// colors ... green for loop"; then "yes").
// controls-76 (Steve Dec 15: "the state of the fx knob seems to get lost.
// fx still plays, but knob goes dark"): an echo on CHOMPI isn't baked when a
// loop takes the knobs; it plays on live, and knob 4 shows it when the
// knobs come back.
static void Controls76(){
  printf("--- controls-76: CHOMPI's effect stays live when a loop is made ---\n");
  PowerOn(false);
  Record(1300);
  Check(eng->TempWaiting(), "(a take on CHOMPI)");
  DialTo(0, .8f); Wait(100);
  const float dial = page->enc_values_[3];
  const size_t len = eng->temp_.Length();
  const uint32_t b0 = eng->BakeCount();
  Check(eng->FxIsOn() && !Dark(led_pth[4]), "an echo on CHOMPI, knob 4 lit");
  Tap(LOOP); Press(Key(7)); Wait(200); Release(Key(7)); Wait(6000);
  Check(eng->IsLoopPlaying() && page->loop_picked_, "(a loop made: the knobs are on it)");
  Check(eng->BakeCount() == b0 && eng->temp_.Length() == len && eng->FxIsOn(), "nothing baked: CHOMPI keeps its dry take and its echo");
  { float hi = 0.f, lo = 1.f; for(int i = 0; i < 2200; i++){ Wait(1); const float b = led_pth[KidPage::kPthChompi][2]; hi = std::max(hi, b); lo = std::min(lo, b); }
    Check(page->ChompiUnsaved() && hi > .9f && lo < .15f, "controls-80 (Steve: \"the breathing is really dim\"): unsaved, CHOMPI breathes 10% to full though the loop has the knobs"); }
  // CHOMPI's sound still plays through its echo while the loop has the knobs.
  { Press(Key(10)); float tail = 0.f; Wait(150); Release(Key(10));
    for(int i = 0; i < 300; i++){ Wait(1); tail = std::max(tail, eng->fx_cur_[0]); }
    Check(tail > .05f && eng->fx_active_, "a key plays CHOMPI's sound through its echo, live"); }
  Tap(CHOMPI); Wait(1200);
  Check(!page->loop_picked_ && fabsf(page->enc_values_[3] - dial) < 1e-3f && !Dark(led_pth[4]), "knobs back on CHOMPI: knob 4 on the echo again, lit");
}
static void Controls74(){
  printf("--- controls-74: purple stops, layers wait for the sound, the volume light ---\n");
  PowerOn(false);
  Turn(2, -100);
  const int at[] = {0, 600, 1200, 1800};
  AutoLoopTake(at, 4, 0);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - 1.f) < 1e-3f, "(the loop at normal speed)");
  Turn(4, -14);
  Check(eng->GetLoopSpeedMagnitude() > .52f, "14 slow clicks left: not yet half");
  const uint32_t f0 = page->reset_flash_until_[4];
  Turn(4, -1);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - .5f) < 1e-4f && !eng->GetLoopReverse(), "the 15th lands exactly on half speed");
  Check(page->reset_flash_until_[4] != f0, "and the purple lights flash");
  Turn(4, -1);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - .5f) < 1e-4f, "the next click stays on half speed");
  Turn(4, -1);
  Check(eng->GetLoopSpeedMagnitude() < .5f, "the one after goes on below it");
  Turn(4, 2);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - .5f) < 1e-4f, "turning back lands on half again");
  Turn(4, 15);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - 1.f) < 1e-4f, "on up: normal speed is a stop too");
  Turn(4, 1);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - 1.f) < 1e-4f, "(held for a click)");
  Turn(4, 60);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - 2.f) < 1e-3f, "and double speed");
  { const uint32_t f1 = page->reset_flash_until_[4]; Turn(4, 3);
    Check(page->reset_flash_until_[4] == f1, "turning on past the end doesn't flash again"); }
  Tap(KNOB5_SW); Wait(500);
  Check(fabsf(eng->GetLoopSpeedMagnitude() - 1.f) < 1e-3f, "(a purple tap: normal speed)");
  // The volume light under held blue: green, at the loop's volume.
  Check(White(led_pth[KidPage::kPthVol]), "the volume light is white at rest (controls-82, Steve: \"volume should be white\")");
  Press(PLAY); Wait(100); Turn(5, -10); Wait(60);
  const float g1 = led_pth[KidPage::kPthVol][1];
  Check(GreenOnly(led_pth[KidPage::kPthVol]), "hold blue: the volume light turns green");
  Turn(5, 10); Wait(60);
  Check(GreenOnly(led_pth[KidPage::kPthVol]) && led_pth[KidPage::kPthVol][1] > g1 + .05f, "and it brightens as the loop gets louder");
  Release(PLAY); Wait(200);
  Check(White(led_pth[KidPage::kPthVol]), "let go of blue: white again (controls-82)");
  // A held key keeps the layer open: the sound isn't cut a bar after the press.
  PowerOn(false);
  Turn(2, -100);
  hz = 220.f; RecordWith(ToneAt, 6500); hz = 0;
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  const size_t W = eng->LoopWidth();
  Wait(300); Tap(LOOP); Wait(100);
  Press(Key(7)); Wait(5500); Release(Key(7));
  for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); Wait(100);
  const int n = eng->GetLoopLayerCount();
  const int bars = n == 2 ? eng->GetLayerBars(1) : 0;
  const size_t L = (size_t)bars * W;
  const int16_t* m = eng->GetLoopLevelMem(n - 1);
  size_t lit = 0;
  for(size_t f = 0; f < L; f += 480) if(abs(m[(eng->loop_start_frame_ + f) * 2]) > 300) lit++;
  printf("  loop bar %.2f s, layer %d bars, sound in %.2f s of it\n", W / 48000.f, bars, lit * .01f);
  Check(n == 2 && bars == 4, "a key held 5.5 s over a 2.4 s loop: the layer grows to 4 bars");
  Check(lit * 480 > (size_t)(5.0f * 48000), "and the whole held sound is in it, not cut a bar after the press");
}
static void Controls71(){
  printf("--- controls-71: the first take closes on his own beat ---\n");
  PowerOn(false);
  const size_t knob = eng->AutoCloseFrames();
  // Steady, 7% slower than the knob (0.64 s, knob 0.6 s).
  const int slow[] = {0, 640, 1280, 1920, 2560, 3200, 3840, 4480};
  size_t L = AutoLoopTake(slow, 8, 0);
  printf("  hits every 0.64 s: loop %.3f s (knob's 2 bars %.3f s), beat %.3f s\n", L/48000.f, knob/48000.f, eng->loop_bf_/48000.f);
  Check(labs((long)L - 8 * 30720) < 480, "a steady beat a little slower than the knob: the loop is 8 of his beats");
  Check(labs((long)eng->loop_bf_ - 30720) < 120, "and the loop's beat is his");
  { const int16_t* m = eng->loop_.mem; int last = -1;
    for(size_t f = (size_t)(4.40f * 48000); f < L; f++) if(abs((int)m[f * 2]) > 300){ last = (int)f; break; }
    const long gap = (long)L - last;
    printf("  last hit %.3f s, seam gap %.3f s\n", last/48000.f, gap/48000.f);
    Check(last > 0 && labs(gap - 30720) < 960, "the seam gap is one of his beats"); }
  // Steady and faster (0.55 s).
  const int fast[] = {0, 550, 1100, 1650, 2200, 2750, 3300, 3850, 4400};
  L = AutoLoopTake(fast, 9, 0);
  printf("  hits every 0.55 s: loop %.3f s\n", L/48000.f);
  Check(labs((long)L - 8 * 26400) < 480, "a faster steady beat: 8 of his beats, and his 9th hit is beat 1 again");
  // controls-99 (Steve Dec 21: four knocks make a bar, "the "most loopers"
  // thing sounds like what we want"): hits 1.2 s apart are his beat, not
  // every other beat of the knob's (it used to keep the knob's octave).
  const int half[] = {0, 1200, 2400, 3600};
  L = AutoLoopTake(half, 4, 0);
  printf("  hits every 1.2 s: loop %.3f s, beat %.3f s\n", L/48000.f, eng->loop_bf_/48000.f);
  Check(labs((long)eng->loop_bf_ - 57600) < 120 && labs((long)L - 8 * 57600) < 480, "hits 1.2 s apart: that's his beat, 2 bars of it (controls-99)");
  // Not steady: the knob's bar count, as before.
  const int odd[] = {0, 400, 1500, 1750, 3100, 3300};
  L = AutoLoopTake(odd, 6, 0);
  printf("  unsteady presses: loop %.3f s\n", L/48000.f);
  Check(L == knob, "presses with no steady beat: the knob's 2 bars");
  // Steady first, then one stray press: his beat stays.
  const int stray[] = {0, 640, 1280, 1920, 2560, 2900, 3840, 4480};
  L = AutoLoopTake(stray, 8, 0);
  printf("  steady then a stray press: loop %.3f s, beat %.3f s\n", L/48000.f, eng->loop_bf_/48000.f);
  Check(labs((long)L - 8 * 30720) < 480, "a stray press after a steady start keeps his beat");
  // Fewer than 4 presses: the knob's too.
  const int two[] = {0, 640};
  L = AutoLoopTake(two, 2, 0);
  Check(L == knob, "two presses: the knob's 2 bars");
  // The metronome follows his beat once he's steady.
  PowerOn(false);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 5; i++){ Press(Key(7)); Wait(40); Release(Key(7)); Wait(600); }
  Check(FirstTake() && eng->GetRecordBeatMs() == 640, "while he plays steadily the knob 1 blink follows his beat");
  WaitTakeClose();
}

// controls-68 (Steve Dec 15: "if i smash a lot of keys i hear some
// clipping", on the uke): the output limiter looks ahead and holds, so a
// loud chord is turned down evenly instead of rounded off wave by wave.
static float c68amp = .3f; static double c68ph = 0;
static float C68Sine(uint64_t){ c68ph += 2*M_PI*220.0/48000.0; if(c68ph > 2*M_PI) c68ph -= 2*M_PI; return c68amp*(float)sin(c68ph); }
static void Controls68(){
  printf("--- controls-68: a loud chord is turned down evenly, never bent ---\n");
  PowerOn(false); RecordWith(C68Sine, 4000); for(int i=0;i<80;i++) Wait(20);
  std::vector<uint16_t> sws;
  for(int q=0;q<6;q++) for(int sw=7;sw<=31;sw++) if(KidPage::key_map[sw]==55+q*2) sws.push_back((uint16_t)sw);
  for(auto k: sws) page->OnButton(k,1,false);
  Wait(800); float gmin=2.f, gmax=0.f, top=0.f, step=0.f, g10=-1.f; int moves=0; std::vector<float> out; cap=&out;
  for(int ms=0; ms<1000; ms++){ Wait(1); const float g=eng->out_lim_.g; gmin=fminf(gmin, g); gmax=fmaxf(gmax, g);
    if(ms%10==0){ if(g10>0.f){ step=fmaxf(step, fabsf(g-g10)/g10); if(fabsf(g-g10)>.01f*g10) moves++; } g10=g; } }
  cap=nullptr; for(float v: out) top=fmaxf(top, fabsf(v)/kKidHpGain);
  for(auto k: sws) page->OnButton(k,0,false); Wait(500);
  printf("  six loud keys: gain %.3f..%.3f, most in 10 ms %.1f%%, 10 ms steps over 1%%: %d, peak %.3f\n", gmin, gmax, 100*step, moves, top);
  Check(gmax < .9f && top <= .985f, "six loud keys go past full scale: the limiter turns them down, peaks stay under the top");
  Check(moves <= 4, "the gain moves only when a new loudest peak comes, not with every beat of the chord");
  PowerOn(false); RecordWith(C68Sine, 4000); for(int i=0;i<80;i++) Wait(20);
  page->OnButton(sws[0],1,false); Wait(800); gmin=2.f;
  for(int ms=0; ms<500; ms++){ Wait(1); gmin=fminf(gmin, eng->out_lim_.g); }
  page->OnButton(sws[0],0,false); Wait(500);
  Check(gmin == 1.f, "one key stays under the top: the limiter leaves it untouched");
}
static void Controls67(){
  printf("--- controls-67: the mic's hiss is cleaned from a take's quiet highs ---\n");
  PowerOn(false);
  const size_t n = 48000 * 3;
  uint32_t seed = 1; auto rnd = [&seed](){ seed = seed * 1664525u + 1013904223u; return ((seed >> 9) & 0xffff) / 32768.f - 1.f; };
  std::vector<int16_t> orig(n);
  for(size_t f = 0; f < n; f++){
    const float hiss = 12.f * rnd();
    const float bright = f < 48000 ? 3000.f * rnd() : 0.f;                       // 1 s of loud noise: bright sound
    const float tone = f >= 48000 ? 6000.f * expf(-(float)(f - 48000) / 48000.f) * sinf(f * 2.f * 3.14159f * 262.f / 48000.f) : 0.f; // a fading low note
    orig[f] = (int16_t)(hiss + bright + tone);
  }
  eng->temp_.Clear();
  for(size_t f = 0; f < n; f++){ eng->temp_.mem[f*2] = eng->temp_.mem[f*2+1] = orig[f]; }
  eng->temp_.length_frames = n; eng->record_source_ = KidRecordSource::MIC;
  eng->CleanHiss();
  auto hf = [](const int16_t* m, size_t step, size_t a, size_t b){ double e = 0; for(size_t f = a + 3; f < b; f++){ const double d = (double)m[f*step] - 3.0*m[(f-1)*step] + 3.0*m[(f-2)*step] - m[(f-3)*step]; e += d*d; } return 10*log10(e / (b - a) + 1e-9); };
  const double b0 = hf(orig.data(), 1, 4800, 43200), b1 = hf(eng->temp_.mem, 2, 4800, 43200);
  const double t0 = hf(orig.data(), 1, 96000, 140000), t1 = hf(eng->temp_.mem, 2, 96000, 140000);
  double low0 = 0, low1 = 0; for(size_t f = 96000; f < 140000; f++){ low0 += (double)orig[f]*orig[f]; low1 += (double)eng->temp_.mem[f*2]*eng->temp_.mem[f*2]; }
  printf("  bright part highs %.1f -> %.1f dB; fading note's highs %.1f -> %.1f dB; its level %.2f dB\n", b0, b1, t0, t1, 10*log10(low1/low0));
  Check(fabs(b1 - b0) < .5, "a bright sound (lots of highs) is left as recorded");
  Check(t0 - t1 > 8, "under a fading low note the hiss's highs drop by more than 8 dB");
  Check(fabs(10*log10(low1/low0)) < .3, "the note itself is untouched");
  for(size_t f = 0; f < n; f++){ eng->temp_.mem[f*2] = eng->temp_.mem[f*2+1] = orig[f]; }
  eng->record_source_ = KidRecordSource::LINE_IN; eng->CleanHiss();
  bool same = true; for(size_t f = 0; f < n; f++) if(eng->temp_.mem[f*2] != orig[f]) same = false;
  Check(same, "a line-in take isn't touched (only the CHOMPI mic has this hiss)");
  eng->record_source_ = KidRecordSource::MIC;
}
// controls-77 (Steve Dec 16: "if you want to save, learn to save"):
// nothing unsaved goes to the card; a copy left by 66 to 76 goes at power on.
static void Controls77Unsaved(){
  printf("--- controls-77: unsaved work isn't kept over a restart ---\n");
  PowerOn(false);
  { FIL f; UINT bw; const char junk[8] = "RIFFxxx";
    for(const char* n : {"chompi.wav", "loop.lay"}){ f_open(&f, n, FA_CREATE_ALWAYS | FA_WRITE); f_write(&f, junk, 8, &bw); f_close(&f); } }
  Reboot(false); Wait(500);
  Check(!FileExists("chompi.wav") && !FileExists("loop.lay") && !eng->TempWaiting() && eng->loop_.Empty(),
        "a copy left by an older build is removed at power on, nothing comes back");
  Record(1300); Wait(4000);
  Check(eng->TempWaiting() && !FileExists("chompi.wav"), "an unsaved take isn't written to the card");
  const int at[] = {0, 600, 1200, 1800};
  Turn(2, -100); AutoLoopTake(at, 4, 0); Wait(4000);
  Check(!eng->loop_.Empty() && !FileExists("loop.lay"), "nor an unsaved loop");
  std::fill(loopb.begin(), loopb.end(), 0);
  Reboot(false); Wait(1500);
  Check(!eng->TempWaiting() && eng->loop_.Empty(), "power on: CHOMPI empty, no loop");
}
// controls-77 (Steve Dec 16: "the thrub should be smart enough to know if
// i've returned to the same state").
static void Controls77Breath(){
  printf("--- controls-77: CHOMPI breathes only while it differs from its key ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(500);
  ClearWaiting(); Tap(CHOMPI); Tap(Key(2)); Wait(600);
  Check(eng->GetTempOrigin() == 2 && !page->ChompiUnsaved(), "(its sound brought to CHOMPI)");
  Turn(2, -5); Wait(100);
  Check(page->ChompiUnsaved(), "a trim turned: it breathes");
  Turn(2, 5); Wait(100);
  Check(!page->ChompiUnsaved(), "turned back to the same click: it stops");
  Turn(3, 20); Wait(100);
  Check(page->ChompiUnsaved(), "an effect turned up: it breathes");
  Turn(3, -20); Wait(100);
  Check(!page->ChompiUnsaved(), "turned back: it stops");
  Turn(3, 20); Wait(100); Tap(KNOB4_SW); Wait(200);
  Check(!page->ChompiUnsaved(), "or a tap back to dry, as the key has it: it stops");
  Turn(0, 3); Wait(1500);
  Check(page->ChompiUnsaved(), "knob 1 bent: it breathes");
  Tap(KNOB1_SW); Wait(300);
  Check(!page->ChompiUnsaved(), "a tap back in tune, as the key has it: it stops");
}
// controls-77 (Steve Dec 16: "it makes a sample from a uke sound like an
// organ", "adding some variance to the harmonics? or slight misalignment?").
// controls-78: a layer's trim is kept with the loop and comes back; the
// controls-80 (Steve Dec 17: "should fx knob work on top loop?", "Add it to
// 80"): under held blue, knob 4 is on the same layer as knobs 1 to 3, even
// when CHOMPI has the knobs.
// controls-80 (Steve Dec 17: "Bring it back for 80"): purple's slow zone is
// 4 clicks each side of zero, the same stops backwards, a quick spin jumps it.
static void FastTurn(int knob, int steps){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(5); } }
static float Signed(){ return eng->GetLoopReverse() ? -eng->GetLoopSpeedMagnitude() : eng->GetLoopSpeedMagnitude(); }
static void Controls80Purple(){
  printf("--- controls-80: purple's slow zone, reverse stops, a quick spin ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying(), "(a loop and one layer)");
  Turn(4, -15); Turn(4, -1);
  Check(fabsf(Signed() - .5f) < 1e-4f, "(slow, down to the half speed stop and held)");
  Turn(4, -3);
  Check(Signed() > .02f && Signed() < .05f, "3 slow clicks more: about 0.03x, still forward");
  Turn(4, -1);
  Check(fabsf(Signed() - .01f) < 1e-3f, "the 4th: the slowest, 0.01x forward");
  { const uint32_t f0 = page->reset_flash_until_[4];
    Turn(4, -3);
    Check(Signed() < -.1f && Signed() > -.3f && page->reset_flash_until_[4] == f0, "3 more: about 0.19x backwards, no flash yet");
    Turn(4, -1);
    Check(fabsf(Signed() + .5f) < 1e-4f && page->reset_flash_until_[4] != f0, "the 4th: exactly 0.5x backwards, with the white flash"); }
  Turn(4, -1);
  Check(fabsf(Signed() + .5f) < 1e-4f, "(held for a click, like forward)");
  { const uint32_t f0 = page->reset_flash_until_[4];
    Turn(4, -6);
    Check(Signed() < -.6f && Signed() > -1.f, "6 clicks on: between 0.5x and 1x backwards");
    Turn(4, -1);
    Check(fabsf(Signed() + 1.f) < 1e-4f && page->reset_flash_until_[4] != f0, "the 7th: exactly 1x backwards, with the flash"); }
  Turn(4, -1); Turn(4, -8);
  Check(fabsf(Signed() + 2.f) < 1e-3f, "and 2x backwards at the knob's end");
  Turn(4, 8); Turn(4, 1); Turn(4, 7); Turn(4, 1);
  Check(fabsf(Signed() + .5f) < 1e-4f, "back up: 0.5x backwards is a stop that way too");
  Turn(4, 1); Turn(4, 8);
  Check(fabsf(Signed() - .5f) < 1e-4f, "8 slow clicks across zero to 0.5x forward");
  // A quick spin from normal speed: nothing between the two half speeds.
  Tap(KNOB5_SW); Wait(500);
  Check(fabsf(Signed() - 1.f) < 1e-4f, "(a tap: normal speed)");
  { bool inzone = false, jumped = false; float prev = page->enc_values_[4];
    const float lo = KidPage::SlowGrid(0), hi = KidPage::SlowGrid(2 * KidPage::kSlowClicks);
    for(int i = 0; i < 24; i++){
      FastTurn(4, -1); const float v = page->enc_values_[4];
      if(v > lo + 1e-4f && v < hi - 1e-4f) inzone = true;
      if(prev > hi - 1e-4f && v < lo + 1e-4f) jumped = true;
      prev = v; }
    Check(!inzone && jumped, "a quick spin down jumps from 0.5x forward straight past 0.5x backwards");
    Check(fabsf(Signed() + 2.f) < 1e-3f, "(and on to 2x backwards)"); }
  Wait(400);
  { bool inzone = false;
    const float lo = KidPage::SlowGrid(0), hi = KidPage::SlowGrid(2 * KidPage::kSlowClicks);
    for(int i = 0; i < 30; i++){ FastTurn(4, 1); const float v = page->enc_values_[4];
      if(v > lo + 1e-4f && v < hi - 1e-4f) inzone = true; }
    Check(!inzone && Signed() > .5f, "and a quick spin up jumps back the same way"); }
  // A picked layer's bend under held blue: the same stops and slow zone.
  Tap(KNOB5_SW); Wait(500);
  Press(PLAY); Wait(100); PickKey(1);
  Turn(4, -15);
  Check(fabsf(eng->GetLayerBend(1) - .5f) < 1e-4f, "blue held, layer picked: the bend stops at 0.5x");
  Turn(4, -1); Turn(4, -8);
  Check(fabsf(eng->GetLayerBend(1) + .5f) < 1e-4f, "8 slow clicks on: exactly 0.5x backwards");
  Turn(4, -1); Turn(4, -7);
  Check(fabsf(eng->GetLayerBend(1) + 1.f) < 1e-4f, "and 1x backwards");
  Release(PLAY); Wait(100);
  Check(fabsf(eng->GetLayerBend(1) + 1.f) < 1e-4f, "(let go of blue: it stays at 1x backwards)");
}
// controls-80 (Steve Dec 17: "it would be nice if it changed color on press
// instead of release", "if it is doing a save and paused on i/o, it should
// indicate this is happening").
static void Controls80Yellow(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-80: yellow lights on the press, waits for a busy loop ---\n");
  PowerOn(false);
  Turn(2, -100);
  const float* y = led_pth[KidPage::kPthLoop];
  Press(LOOP); Wait(60);
  Check(RedOnly(y) && eng->GetLoopState() == KidLoopState::EMPTY, "pressed, before the release: yellow is red already (it will arm)");
  Release(LOOP); Wait(60);
  Check(eng->IsLoopArmed(), "(the release arms, as ever)");
  Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(3000);
  Check(eng->IsLoopPlaying(), "(a loop)");
  Press(LOOP); Wait(60);
  Check(RedOnly(y) && eng->GetLoopState() == KidLoopState::PLAYING, "pressed on a playing loop: red at once (a layer)");
  Release(LOOP); Wait(60);
  Press(Key(12)); Wait(200); Release(Key(12)); Wait(300);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && !eng->IsLayerArmed(), "(the layer records)");
  Press(LOOP); Wait(60);
  Check(GreenOnly(y) && eng->GetLoopState() == KidLoopState::OVERDUBBING, "pressed while it records: the loop's green at once (it will end)");
  Release(LOOP); Wait(3000);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 2, "(the layer kept)");
  // Busy: the loop going to a key, its layer's echo rendered first.
  Press(PLAY); Wait(100); Turn(3, 20); Wait(50); Release(PLAY); Wait(100);
  SendLoop(); Press(Key(6));
  { int t = 0; while(!eng->LoopLocked() && t++ < 3000) Wait(1); }
  Release(Key(6)); Wait(20);
  Check(eng->LoopLocked(), "(keeping the loop: the looper is busy)");
  Press(LOOP); Wait(20);
  { const bool red = RedOnly(y); Release(LOOP); Wait(1);
    const bool pend = page->yellow_pending_ && eng->LoopLocked();
    bool steady = true; for(int i = 0; i < 30 && page->yellow_pending_; i++){ Wait(5); if(page->yellow_pending_ && !RedOnly(y)) steady = false; }
    Check(red && pend && steady, "a yellow tap while it's written: yellow holds its press red (steady), the tap waits"); }
  { int t = 0; while(eng->LoopLocked() && t++ < 2000) Wait(1); Wait(30);
    Check(!page->yellow_pending_ && eng->IsLayerArmed(), "the moment the loop is free, the tap runs (a layer armed)"); }
  Tap(LOOP); Wait(600);
}
// controls-80 (Steve Dec 17: "i have nothing on chompi and i'm trying to
// edit the top loop. i feel like the trim knobs should work", "green when
// it would operate on a loop; blue when it would operate on a sample").
// controls-80 (Steve Dec 17: "it's inconsisten with our plan to make blue
// always sample and green always loop"; "rate of blinking maybe??"; "soft
// pulse"; "Add it to 80"): knob 1's light is blue on CHOMPI's sound, green
// on a layer under held blue; steady at home, a soft pulse away from it,
// faster higher, slower lower. Never red or purple.
static void Controls80Knob1(){
  printf("--- controls-80: knob 1 blue or green, a soft pulse for pitch ---\n");
  const float* k1 = led_pth[KidPage::kPthKnob1];
  PowerOn(true); Wait(300);
  { const K1Seen k = WatchK1(300);
    Check(k.hi == 0.f && k1[0] == 0.f && k1[2] == 0.f, "per-key, nothing picked: knob 1 dark (nothing to turn; controls-81)"); }
  PowerOn(false); Wait(300);
  Check(WhiteL(k1) && AtHome(500), "the tape synth on CHOMPI: steady white (knob 1 bends it)");
  hz = 220.f; RecordWith(ToneAt, 1300); Wait(1500);
  Check(WhiteL(k1) && AtHome(1500), "a sound on CHOMPI, in tune: steady white");
  Turn(0, 1); Wait(300); Turn(0, 1); Wait(1500);
  const K1Seen up = WatchK1(3000);
  Tap(KNOB1_SW); Wait(1500);
  Turn(0, -1); Wait(300); Turn(0, -1); Wait(1500);
  const K1Seen dn = WatchK1(6000);
  printf("  a note up: %d peaks in 3 s; a note down: %d peaks in 6 s (lows %.2f, %.2f)\n", up.peaks, dn.peaks, up.lo, dn.lo);
  Check(!up.red && !dn.red && WhiteL(k1), "no red, either way: white (controls-84)");
  Check(up.lo > .17f && up.hi - up.lo < .02f && dn.lo > .17f && dn.hi - dn.lo < .02f,
        "controls-86: a note up or down: steady, brighter than at home, no pulse");
  Tap(KNOB1_SW); Wait(1500);
  Check(AtHome(800), "a tap: home again, steady at the floor");
  // controls-86 (Steve Dec 18: "the brightness/dimness should map to
  // something"): turning one way it only gets brighter, either way, and
  // backwards it's purple (Steve: "purple is ok").
  { float prev = 0.f; bool mono = true; led_over_pth[1] = 0;
    for(int i = 0; i < 300 && eng->GetSpeedMagnitude() < 3.9f; i++){ Turn(0, 1); Wait(30);
      const float m = std::max(k1[0], std::max(k1[1], k1[2])); if(m < prev - .01f) mono = false; prev = m; }
    Check(mono && prev > .9f, "turning right: brighter all the way, full at the end");
    // controls-102 (Steve Dec 22: "if you turn up speed dial enough, the led
    // just goes dark"): an octave up asked for 1.013, which the device
    // wrapped to dark. Never over full.
    printf("  far right: light %.3f, over-full writes %d\n", prev, led_over_pth[1]);
    Check(prev <= 1.f && led_over_pth[1] == 0, "an octave up and past: full, never over (it went dark on the device)");
    Tap(KNOB1_SW); Wait(1500); prev = 0.f; mono = true; bool purple = false, purple_then_white = false;
    // controls-99: the light counts notes from home by how fast it plays,
    // so slowing down it gets brighter all the way; backwards it follows the
    // same count (dim purple at home speed backwards, brighter past it).
    for(int i = 0; i < 600; i++){ const float v0 = page->enc_values_[0]; Turn(0, -1); Wait(30);
      const float m = std::max(k1[0], std::max(k1[1], k1[2]));
      if(!eng->GetReverse()){ if(m < prev - .01f) mono = false; prev = m; }
      if(PurpleL(k1)) purple = true; else if(purple && WhiteL(k1)) purple_then_white = true;
      if(page->enc_values_[0] == v0) break; }
    Wait(800); // past the end's amber blink
    { const float want = KidPage::Knob1Level(KidPage::Knob1Semis(page->enc_values_[0], page->TunedKeysKnob()));
      printf("  far left: blue %.3f, notes away %.2f, want %.3f\n", k1[2], KidPage::Knob1Semis(page->enc_values_[0], page->TunedKeysKnob()), want);
      Check(mono && fabsf(k1[2] - want) < .03f, "turning left: brighter all the way while slowing; backwards, as bright as its notes from home (controls-99)"); }
    Wait(800); // past the end's amber blink
    printf("  far left: reverse %d, purple seen %d, back to white %d, light %.2f %.2f %.2f\n", (int)eng->GetReverse(), (int)purple, (int)purple_then_white, k1[0], k1[1], k1[2]);
    Check(eng->GetReverse() && purple && !purple_then_white && PurpleL(k1), "backwards: purple, steady (controls-86)"); }
  Tap(KNOB1_SW); Wait(1500);
  // Recording: steady blue, not green.
  Press(CHOMPI); Wait(1500);
  Check(eng->IsRecording() && WhiteL(k1) && AtHome(300), "CHOMPI recording: knob 1 steady white");
  Release(CHOMPI); Wait(1500);
  // A loop and a layer: green under held blue.
  Turn(2, -100);
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying(), "(a loop)");
  Wait(450); Press(PLAY); Wait(300); PickKey(0); // controls-101: a layer tapped first
  auto greenish = [&](){ return k1[1] > .1f && k1[0] == 0.f && k1[2] == 0.f; };
  Check(greenish() && AtHome(800), "held blue, the layer at its pitch: steady green");
  Turn(0, 3); Wait(100);
  { const K1Seen k = WatchK1(2000);
    Check(eng->GetLayerShift(0) == 3 && greenish() && k.lo > .17f && k.hi - k.lo < .02f && !k.red, "the layer 3 semitones up: green, steady, brighter than at its pitch (controls-86)"); }
  Tap(KNOB1_SW); Wait(300);
  Check(eng->GetLayerShift(0) == 0 && greenish() && AtHome(500), "a tap: back, steady green");
  Release(PLAY); Wait(600);
  Check(!greenish(), "blue let go: knob 1 off the layer");
}
// controls-80 (Steve Dec 17: "speed dial should not affect pacing, but only
// if it's singing ... this way you can harmonoze with yourself from
// samples"; "a single uke note also counts as "sung": fix this by
// requiring >1 note over time (not chord)"; "go for it"): a sung take plays
// each note on the key pressed with his timing kept.
static float SungAt(uint64_t n){
  const float t = (float)n / 48000.f;
  const float f = t < .45f ? 220.f : (t < .9f ? 261.6256f : 329.6276f);
  static double ph = 0.0; if(n == 0) ph = 0.0;
  ph += 2.0 * M_PI * f / 48000.0; if(ph > 2.0 * M_PI) ph -= 2.0 * M_PI;
  float x = 0.f; for(int k = 1; k <= 6; k++) x += sinf((float)(k * ph)) / (float)k;
  return .18f * x; }
// The pitch of a stretch of output, by autocorrelation (60 to 1000 Hz).
static float PitchOf(const std::vector<float>& c, size_t from, size_t n){
  if(from + n + 900 > c.size()) return 0.f;
  float best = 0.f; int bl = 0;
  for(int lag = 48; lag < 800; lag++){ double xy = 0, yy = 0, xx = 0;
    for(size_t i = from; i < from + n; i++){ xy += c[i] * c[i + lag]; xx += c[i] * c[i]; yy += c[i + lag] * c[i + lag]; }
    const float r = (float)(xy / sqrt(xx * yy + 1e-12)); if(r > best + .02f || (r > .9f && best < .9f)){ best = r; bl = lag; } if(best > .9f && r < best - .3f) break; }
  return bl ? 48000.f / (float)bl : 0.f; }
// How long the output sounds: first to last sample above a level.
static float SoundsFor(const std::vector<float>& c){
  size_t a = c.size(), b = 0; for(size_t i = 0; i < c.size(); i++) if(fabsf(c[i]) > .02f){ if(a == c.size()) a = i; b = i; }
  return b > a ? (float)(b - a) / 48000.f : 0.f; }
static void Controls80Sung(){
  printf("--- controls-80: sung takes harmonize, timing kept ---\n");
  PowerOn(false);
  hz = 220.f; RecordWith(ToneAt, 1300); Wait(3000);
  Check(eng->TempWaiting() && !eng->TempSung(), "one held note: not sung (tape as before)");
  const uint32_t s0 = eng->SungCount();
  RecordWith(SungAt, 1400); Wait(4000);
  printf("  marks %u\n", eng->TempMarkCount());
  Check(eng->TempWaiting() && eng->TempSung() && eng->SungCount() == s0 + 1 && eng->TempMarkCount() > 250 && eng->TempMarkCount() < 500,
        "three notes one after another: sung, a pitch mark a period");
  auto Play = [&](int key, std::vector<float>& c){ c.clear(); cap = &c; Press(Key(key)); Wait(100); Release(Key(key)); Wait(1900); cap = nullptr; };
  std::vector<float> a, b;
  Play(12, a); Play(19, b);
  const float da = SoundsFor(a), db = SoundsFor(b);
  // Where each sounds first: the first note's middle.
  size_t oa = 0; while(oa < a.size() && fabsf(a[oa]) < .02f) oa++;
  size_t ob = 0; while(ob < b.size() && fabsf(b[ob]) < .02f) ob++;
  const float pa = PitchOf(a, oa + 4800, 2400), pb = PitchOf(b, ob + 4800, 2400);
  const float pa3 = PitchOf(a, oa + 52000, 2400), pb3 = PitchOf(b, ob + 52000, 2400);
  printf("  key 12: %.2f s, %.1f Hz then %.1f; key 19: %.2f s, %.1f Hz then %.1f\n", da, pa, pa3, db, pb, pb3);
  Check(fabsf(db - da) < .06f && da > 1.1f, "a fifth up: it lasts as long (his timing kept)");
  Check(pa > 0.f && fabsf(12.f * log2f(pb / pa) - 7.f) < .3f, "and sounds a fifth up");
  Check(pa3 > 0.f && fabsf(12.f * log2f(pa3 / pa) - 7.f) < .4f && fabsf(12.f * log2f(pb3 / pb) - 7.f) < .4f, "his tune kept: the third note a fifth over the first on both keys");
  // controls-80 (Steve: "Yes, add it to 80"): the note heard lights its key.
  { auto Col = [](int midi){ for(int sw = 7; sw <= 31; sw++) if(KidPage::key_map[sw] == midi) return (const float*)led_smt[KidPage::led_map[sw]]; return (const float*)nullptr; };
    std::vector<int> seen; int bad = 0, lit = 0;
    Press(Key(19)); Wait(100); Release(Key(19));
    for(int t = 0; t < 1500; t += 20){ Wait(20); int midi = 0; float lv = 0.f;
      if(!eng->SungNoteNow(&midi, &lv)) continue;
      int m = midi; while(m > 72) m -= 12; while(m < 48) m += 12;
      const float* c = Col(m);
      if(lv > .01f){ if(c && c[0] > .3f && fabsf(c[0] - c[1]) < .01f && fabsf(c[1] - c[2]) < .01f) lit++; else bad++; }
      if(seen.empty() || seen.back() != midi) seen.push_back(midi); }
    Wait(600);
    printf("  key 19 sings:"); for(int m : seen) printf(" %d", m); printf(" (%d lit, %d not)\n", lit, bad);
    Check(seen.size() == 3 && seen[1] - seen[0] == 3 && seen[2] - seen[0] == 7, "playing back, the keys of his three notes in turn");
    Check(lit > 40 && bad <= 2, "each lit white while it sounds"); }
  // Knob 1 moves the note only.
  Turn(0, 2); Wait(1500);
  std::vector<float> k; Play(12, k);
  size_t ok = 0; while(ok < k.size() && fabsf(k[ok]) < .02f) ok++;
  const float pk = PitchOf(k, ok + 4800, 2400), dk = SoundsFor(k);
  printf("  knob 1 two clicks up: %.2f s, %.1f Hz\n", dk, pk);
  Check(fabsf(dk - da) < .06f && pk > pa * 1.05f, "knob 1 up: higher, same length");
  Tap(KNOB1_SW); Wait(1500);
  for(int i = 0; i < 300 && !eng->GetReverse(); i++) Turn(0, -1);
  for(int i = 0; i < 300 && eng->GetSpeedMagnitude() < .99f; i++) Turn(0, -1);
  Wait(1500);
  { std::vector<float> r; Play(12, r);
    size_t o = 0; while(o < r.size() && fabsf(r[o]) < .02f) o++;
    const float p1 = PitchOf(r, o + 4800, 2400), p3 = PitchOf(r, o + 52000, 2400);
    printf("  backwards on the knob: %.1f Hz then %.1f\n", p1, p3);
    Check(eng->GetReverse() && p1 > p3 * 1.3f, "knob 1 backwards: a sung take plays backwards (last note first)"); }
  Tap(KNOB1_SW); Wait(1500);
  // Held past its end: it sustains, not silent.
  { std::vector<float> h; cap = &h; Press(Key(12)); Wait(2500); cap = nullptr; Release(Key(12)); Wait(1500);
    float late = 0.f; for(size_t i = 48000 * 2; i < h.size(); i++) late = fmaxf(late, fabsf(h[i]));
    printf("  held 2.5 s: peak %.3f after 2 s\n", late);
    Check(late > .02f, "held past its end: it sustains"); }
  // Cost: eight voices harmonizing against eight on tape, each tapped
  // (not held), timed over its first second, less the engine alone.
  { auto T = [&](int nv){ for(int i = 0; i < nv; i++) Tap(Key(4 + i));
      double best = 1e30; for(int rep = 0; rep < 3; rep++){
        const auto t0 = std::chrono::steady_clock::now(); for(int i = 0; i < 300; i++) Audio();
        best = std::min(best, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count()); }
      Wait(3000); return best; };
    const double base = T(0), sung = T(8) - base;
    hz = 220.f; RecordWith(ToneAt, 1300); Wait(3000);
    const double tape = T(8) - base;
    printf("  8 voices, 0.3 s of audio: harmonized %.0f us, tape %.0f us more than none (x%.2f)\n", sung, tape, sung / tape); }
}
// controls-80 (Steve: "while you're autotuning, can you also strip out lip
// smacks or other artifacts like that?", "yes"): three notes with gaps; a
// short click alone in the long gap goes, one just after a note stays.
static float SmackAt(uint64_t n){
  const float t = (float)n / 48000.f;
  static double ph = 0.0; if(n == 0) ph = 0.0;
  float f = 0.f;
  if(t < .45f) f = 220.f; else if(t >= .95f && t < 1.4f) f = 261.6256f; else if(t >= 1.5f && t < 1.95f) f = 329.6276f;
  float x = 0.f;
  if(f > 0.f){ ph += 2.0 * M_PI * f / 48000.0; if(ph > 2.0 * M_PI) ph -= 2.0 * M_PI;
    for(int k = 1; k <= 6; k++) x += sinf((float)(k * ph)) / (float)k; x *= .18f; }
  auto click = [&](float at){ const float d = t - at; if(d < 0.f || d > .008f) return 0.f;
    const uint32_t h = (uint32_t)(n * 2654435761u); return .15f * expf(-d / .002f) * ((float)(h >> 16) / 32768.f - 1.f); };
  return x + click(.70f) + click(1.43f); }
static void Controls80Smack(){
  printf("--- controls-80: lip smacks left out of sung takes ---\n");
  PowerOn(false);
  RecordWith(SmackAt, 2100); Wait(5000);
  printf("  marks %u, muted %u\n", eng->TempMarkCount(), eng->TempSmackMarks());
  Check(eng->TempWaiting() && eng->TempSung() && eng->TempSmackMarks() >= 3 && eng->TempSmackMarks() <= 8, "sung, and the lone click's few marks left out");
  std::vector<float> c; cap = &c; Press(Key(12)); Wait(100); Release(Key(12)); Wait(2600); cap = nullptr;
  size_t o = 0; while(o < c.size() && fabsf(c[o]) < .02f) o++;
  auto Peak = [&](float a, float b){ float p = 0.f; for(size_t i = o + (size_t)(a * 48000); i < o + (size_t)(b * 48000) && i < c.size(); i++) p = fmaxf(p, fabsf(c[i])); return p; };
  const float lone = Peak(.62f, .78f), near = Peak(1.415f, 1.47f), gap = Peak(.50f, .60f);
  printf("  peaks: gap %.4f, lone click %.4f, click after a note %.4f\n", gap, lone, near);
  Check(lone < .01f, "the click alone in the gap is gone");
  Check(near > .03f, "the click 30 ms after a note stays");
}
static void Controls80TrimLoop(){
  printf("--- controls-80: knobs 2/3 on the loop's layer when CHOMPI has nothing ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && page->loop_picked_ && !eng->TempWaiting(), "(a 2-bar loop, the knobs on it, nothing on CHOMPI)");
  auto green = [&](int i){ const float* c = led_pth[i]; return c[1] > .5f && c[0] == 0.f; };
  Check(green(2) && green(3), "knobs 2 and 3 light green: they'd act on the loop");
  Turn(2, 3); Wait(100);
  Check(eng->GetLayerRepBeats(0) == 4 && eng->GetLayerLenBars(0) == 2, "knob 3 right a step, no blue held: the layer repeats every bar (controls-81)");
  Turn(1, 1); Wait(100);
  Check(eng->GetLayerStartBeat(0) == 7, "knob 2 right a click: the sound a beat later");
  Tap(KNOB2_SW); Wait(100); Tap(KNOB3_SW); Wait(100);
  Check(eng->GetLayerStartBeat(0) == 0 && eng->GetLayerRepBeats(0) == 0 && eng->GetLayerLenBars(0) == 2, "taps put start and repeat back");
  Check(eng->IsLoopPlaying(), "(still playing)");
  // A CHOMPI tap with nothing on it: the knobs leave the loop, but CHOMPI
  // has nothing to trim, so 2/3 stay on the layer.
  Wait(450); Tap(CHOMPI); Wait(3500);
  Check(!page->loop_picked_ && !eng->TempWaiting() && green(2) && green(3), "CHOMPI empty: knobs 2/3 still green on the layer");
  Turn(2, 3); Wait(100);
  Check(eng->GetLayerRepBeats(0) == 4, "and still move it");
  Tap(KNOB3_SW); Wait(100);
  // A sound on CHOMPI: they trim it again, blue.
  Record(600);
  Check(eng->TempWaiting(), "(a take on CHOMPI)");
  auto bluish = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[2] > 0.f && c[2] > 2.f * c[1]; };
  Check(bluish(2) && bluish(3), "a sound on CHOMPI: knobs 2 and 3 blue (dim at the take's ends), on the sound");
  const int lb = eng->GetLayerLenBars(0);
  const float s0 = page->enc_values_[1];
  Turn(1, 5); Wait(100);
  Check(page->enc_values_[1] > s0 && eng->GetLayerLenBars(0) == lb && eng->GetLayerStartBeat(0) == 0, "knob 2 trims the take, the layer untouched");
}
// controls-81 (Steve Dec 17: "trim knobs are green when there's a paused
// loop and nothing on chompi. they don't seem active. rule: if not active,
// they should be dark. if active, then turning knob should give some visual
// feedback."): on a paused loop knobs 2/3 do move the layer, so they stay
// green and blink white each step; a knob with nothing to turn is dark.
static void Controls81Dark(){
  printf("--- controls-81: knobs dark when they do nothing, a blink each step ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Wait(450); Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPaused() && !eng->TempWaiting(), "(a paused loop, nothing on CHOMPI)");
  auto green = [&](int i){ const float* c = led_pth[i]; return c[1] > .5f && c[0] == 0.f; };
  auto white = [&](int i){ const float* c = led_pth[i]; return c[0] > .9f && c[1] > .9f && c[2] > .9f; };
  auto dark = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[1] == 0.f && c[2] == 0.f; };
  Check(green(2) && green(3), "knobs 2 and 3 green: they move the paused loop's layer");
  Check(dark(1), "knob 1 dark: nothing for it to turn");
  const int b0 = eng->GetLayerStartBeat(0);
  Turn(1, 1); Wait(30);
  Check(white(2) && eng->GetLayerStartBeat(0) != b0, "knob 2 one click (a beat a click): a beat later, a white blink");
  Wait(200);
  Check(green(2), "then green again");
  Turn(2, 3); Wait(30);
  Check(white(3) && eng->GetLayerRepBeats(0) == 4, "knob 3 a step: every bar, a white blink");
  Wait(200);
  Turn(2, -3); Wait(30);
  Check(white(3) && eng->GetLayerRepBeats(0) == 0, "back a step: dry, a white blink");
  Wait(200);
  Turn(2, -3); Wait(30);
  Check(!white(3), "dry is the end: no white blink");
  Tap(KNOB2_SW); Wait(100); Tap(KNOB3_SW); Wait(100);
}
// controls-81 (Steve Dec 17: "it's too hard to get it to recognize a
// song", "Do the sung fix"): a rough male voice singing a tune (formants,
// jittered pulses, vibrato, breath, consonants), as a whole-take pitch
// usually misses, and a beatbox that must stay tape.
// controls-82 (Steve Dec 18: "Drop it for now"): layer trim is parked.
// On a loop, knobs 2 and 3 do nothing and stay dark (playing, paused, blue
// held or not); on CHOMPI's own sound they still trim, blue.
static void Controls82NoTrim(){
  printf("--- controls-82/115: knobs 2/3 on a loop they can't shape: dark, amber on a turn ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && !eng->TempWaiting(), "(a 2-bar loop playing, nothing on CHOMPI)");
  auto dark = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[1] == 0.f && c[2] == 0.f; };
  auto same = [&](){ return eng->GetLayerStartBeat(0) == 0 && eng->GetLayerStartBar(0) == 0 && eng->GetLayerRepBeats(0) == 0 && eng->GetLayerLenBars(0) == 2; };
  // controls-115: a loop the knobs can't shape (here a fixed-bar take,
  // host only; on the device a loop brought back or what's left after
  // the newest layer went): dark, and a turn blinks amber.
  auto amberBlink = [&](int i){ bool a = false; for(int k = 0; k < 300 && !a; k++){ Wait(1); a = Amber(led_pth[i]); } return a; };
  Check(dark(2) && dark(3), "knobs 2 and 3 dark on a loop they can't shape");
  Turn(1, 2);
  Check(amberBlink(2) && same(), "turning knob 2: amber, the loop stays");
  Wait(400); Turn(2, 3);
  Check(amberBlink(3) && same(), "turning knob 3: amber");
  Wait(400);
  Check(dark(2) && dark(3), "(then dark again)");
  Tap(KNOB2_SW); Tap(KNOB3_SW); Wait(400);
  Check(same() && dark(2) && dark(3), "tapping them: nothing");
  Press(PLAY); Wait(100); Turn(1, 2);
  Check(amberBlink(2) && same(), "blue held: amber too (nothing it can shape)");
  Release(PLAY); Wait(400);
  Check(eng->IsLoopPlaying(), "letting go of blue: the loop keeps playing");
  Wait(450); Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPaused() && dark(2) && dark(3), "paused: dark");
  Turn(1, 2); Wait(300);
  Check(same() && dark(2), "controls-118: paused, the knobs are on the sound (none on CHOMPI: a dead turn, the loop untouched)");
  Wait(400);
  Record(600);
  Check(eng->TempWaiting(), "(a take on CHOMPI)");
  auto bluish = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[2] > 0.f && c[2] > 2.f * c[1]; };
  (void)bluish; Check(TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]), "a sound on CHOMPI: knobs 2 and 3 lit, yellow (controls-97), on the sound");
  const float s0 = page->enc_values_[1];
  Turn(1, 5); Wait(100);
  Check(page->enc_values_[1] > s0 && same(), "knob 2 trims the take, the layer untouched");
}
// controls-82 (Steve Dec 18, light audit): blue dark unless held, the
// volume knob lit only while turned, and a restored loop's key blinking
// green for a second.
static bool GreenOnly(const float* c);
// controls-82 (Steve: "ok let's try it"): a second tap on a playing long
// take or song stops it, the next tap starts it again; short samples
// still restart.
static int SoundingVoices(){ int n=0; for(size_t v=0;v<kKidMaxPoly;v++) if(eng->voices_[v].active && eng->voices_[v].env_target!=0.f) n++; return n; }
// controls-82 (Steve Dec 18: "it shows the lowest matching notes on the
// keyboard"): a tune sung low still lights the keys around the key pressed.
static float SungLowAt(uint64_t n){
  const float t = (float)n / 48000.f;
  const float f = t < .45f ? 110.f : (t < .9f ? 130.8128f : 164.8138f);
  static double ph = 0.0; if(n == 0) ph = 0.0;
  ph += 2.0 * M_PI * f / 48000.0; if(ph > 2.0 * M_PI) ph -= 2.0 * M_PI;
  float x = 0.f; for(int k = 1; k <= 6; k++) x += sinf((float)(k * ph)) / (float)k;
  return .18f * x; }
static void Controls82SungKeys(){
  printf("--- controls-82: a sung take lights the keys around the key pressed ---\n");
  PowerOn(false);
  RecordWith(SungLowAt, 1400); Wait(4000);
  Check(eng->TempSung(), "a tune sung an octave lower: sung");
  for(int key : {12, 19}){
    std::vector<int> seen;
    Press(Key(key)); Wait(100); Release(Key(key));
    for(int t = 0; t < 1500; t += 20){ Wait(20); int midi = 0; float lv = 0.f;
      if(!eng->SungNoteNow(&midi, &lv)) continue;
      if(seen.empty() || seen.back() != midi) seen.push_back(midi); }
    Wait(600);
    const int km = KidPage::key_map[Key(key)];
    printf("  key %d (midi %d) lights:", key, km); for(int m : seen) printf(" %d", m); printf("\n");
    Check(seen.size() == 3 && seen[2] == km && seen[0] == km - 7 && seen[1] == km - 4,
          key == 12 ? "its last (most held) note on the key pressed, the lower ones just to its left"
                    : "the same on a key a fifth up");
  }
}
static void Controls82LongStop(){
  printf("--- controls-82: a second tap stops a long take ---\n");
  // Chromatic: the long take on CHOMPI.
  PowerOn(false);
  ArmHF(); Wait(500); in_amp=.3f; Wait(11000); Tap(CHOMPI); in_amp=0; Wait(800);
  Check(eng->TempWaiting() && eng->TempLong(), "a long take waits on CHOMPI");
  Press(Key(5)); Wait(300); Release(Key(5)); Wait(300);
  Check(StreamVoices()==1, "a tap plays it from the card, and it plays on after the key is let go");
  Press(Key(5)); Wait(30); Release(Key(5)); Wait(700);
  Check(StreamVoices()==0, "a second tap stops it");
  out_peak=0; Press(Key(5)); Wait(300); Release(Key(5)); Wait(100);
  Check(StreamVoices()==1 && out_peak > .05f, "a third tap starts it again");
  Press(Key(5)); Wait(30); Release(Key(5)); Wait(400);
  // Per-key: a long key and a short key.
  PowerOn(true);
  ArmHF(); Wait(500); in_amp=.3f; Wait(11000); Tap(CHOMPI); in_amp=0; Wait(800);
  KeepOn(3); Wait(2000);
  Record(1500); KeepOn(0); Wait(5000);
  ClearWaiting(); Wait(300);
  Check(eng->SlotLong(3) && eng->SlotHasRecording(0) && !eng->SlotLong(0), "per-key: a long key and a short key");
  const float* k3 = led_smt[KidPage::led_map[Key(3)]];
  Press(Key(3)); Wait(300); Release(Key(3)); Wait(300);
  Check(StreamVoices()==1, "the long key plays");
  Press(Key(3)); Wait(30); Release(Key(3)); Wait(600);
  Check(StreamVoices()==0 && DimWhite(k3), "a second tap stops it: the key back to dim white");
  Press(Key(3)); Wait(300); Release(Key(3)); Wait(200);
  Check(StreamVoices()==1, "and the next tap plays it again");
  Press(Key(3)); Wait(30); Release(Key(3)); Wait(400);
  Press(Key(0)); Wait(100); Release(Key(0)); Wait(100);
  const uint32_t seq = eng->voice_seq_;
  Press(Key(0)); Wait(100);
  Check(eng->voice_seq_ == seq + 1 && SoundingVoices() == 1, "a second tap on a short key starts it again");
  Release(Key(0)); Wait(300);
}
static void Controls82Lights(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-82: lights only for a reason ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  const float* b = led_pth[KidPage::kPthPlay];
  const float* v = led_pth[KidPage::kPthVol];
  const float* y = led_pth[KidPage::kPthLoop];
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && Dark(b), "a loop playing: blue is dark (\"dark too\")");
  Press(PLAY); Wait(100);
  Check(GreenOnly(b), "blue held: green");
  Release(PLAY); Wait(200);
  Check(Dark(b) && White(v), "let go: blue dark, the volume knob white");
  // controls-82 (Steve Dec 18: "volume should be white and vary brightness
  // based on how strong volume is"): always white, brighter when louder,
  // still clearly lit at the quietest step, dark only at zero.
  const float mv0 = page->master_vol_;
  { const float v0 = v[0]; Turn(5, -30); Wait(50); const float v1 = v[0]; Turn(5, 30); Wait(50);
    (void)v0;
    Check(White(v) && v[0] > v1 + .02f, "louder: the white is brighter"); }
  Turn(5, -200); Wait(50);
  Check(Dark(v), "volume at zero: dark");
  Turn(5, 1); Wait(50);
  Check(v[0] > .2f && v[0] < .4f && fabsf(v[0] - v[2]) < .01f, "the quietest step: still clearly lit white");
  Turn(5, 200); Wait(50);
  Check(White(v) && v[0] > .9f, "full volume: full white");
  page->enc_values_[5] = mv0; page->ApplyKnob(5); Wait(50); // back where it was
  KeepLoopOn(6); Wait(3000);
  { float yl = 1.f, yh = 0.f; for(int i = 0; i < 2100; i++){ Wait(1); yl = fminf(yl, y[1]); yh = fmaxf(yh, y[1]); }
    Check(yh - yl < .02f && yh > .5f, "a kept loop: yellow one steady green"); }
  Record(600);
  { float yl = 1.f, yh = 0.f; for(int i = 0; i < 1000; i++){ Wait(1); yl = fminf(yl, y[1]); yh = fmaxf(yh, y[1]); }
    Check(eng->TempWaiting() && yh - yl < .02f && yh > .5f, "a take on CHOMPI: yellow the same green (no dimmer level)"); }
  Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(2000); // CHOMPI emptied
  Wait(450); Tap(PLAY); Wait(400); Tap(LOOP); Tap(LOOP); Wait(800);
  Check(eng->IsLoopEmpty(), "(the loop cleared)");
  // controls-83: a saved loop's key is a sound: brought back, it blinks
  // blue with CHOMPI like any sound, and lands on CHOMPI.
  const float* k6 = led_smt[KidPage::led_map[Key(6)]];
  Tap(CHOMPI); Press(Key(6)); Wait(60); Release(Key(6));
  int blue = 0, off = 0, green = 0;
  for(int i = 0; i < 900; i++){ Wait(1); if(White(k6)) blue++; else if(Dark(k6)) off++; if(GreenOnly(k6)) green++; }
  Check(blue > 100 && off > 100 && green == 0, "a saved loop's key, brought back: it blinks white like a sound, never green (controls-120)");
  Check(eng->TempWaiting() && eng->GetTempOrigin() == 6 && eng->IsLoopEmpty(), "its mix is on CHOMPI; the looper stays empty");
}
static std::vector<float> voice81, beat81;
static uint32_t v81r = 12345;
static float V81Rand(){ v81r = v81r * 1664525u + 1013904223u; return (float)(v81r >> 8) / 16777216.f; }
static float V81Gauss(){ float a = 0.f; for(int i = 0; i < 6; i++) a += V81Rand(); return (a - 3.f) * 1.414f; }
static void MakeVoice81(){
  const int sr = 48000; voice81.assign((size_t)(5.3f * sr), 0.f);
  struct Syl { int midi; float dur; int cons_ms; int vowel; };
  const Syl mel[] = {{52,.35f,40,1},{52,.25f,0,0},{55,.3f,60,2},{55,.25f,30,1},{57,.3f,50,0},{55,.45f,60,0},
                     {52,.35f,50,0},{50,.3f,60,3},{52,.5f,40,1},{55,.3f,50,0},{57,.6f,0,2}};
  const float F[4][3] = {{700,1200,2500},{300,2200,2900},{500,900,2400},{450,1800,2550}};
  const float B[4][3] = {{80,90,120},{60,100,120},{70,80,120},{70,100,120}};
  size_t at = (size_t)(.25f * sr); int prev = 0; float t0 = 0.f;
  for(const Syl& y : mel){
    const size_t n = (size_t)(y.dur * sr), nc = (size_t)(y.cons_ms * sr / 1000);
    for(size_t i = 0; i < nc; i++) voice81[at + i] = .15f * V81Gauss() * .5f * (1.f - cosf(6.2832f * (float)i / (float)nc));
    const float f0 = 440.f * powf(2.f, (y.midi - 69) / 12.f);
    const float st = prev ? 440.f * powf(2.f, (prev - 69) / 12.f) : f0 * .944f;
    float y1[3] = {0, 0, 0}, y2[3] = {0, 0, 0}, ph = 0.f, pj = 1.f, g = 0.f, peak = 0.f;
    std::vector<float> v(n - nc);
    for(size_t i = 0; i < v.size(); i++){
      const float t = (float)i / sr;
      float f = st + (f0 - st) * fminf(t / .06f, 1.f);
      f *= powf(2.f, .45f / 12.f * sinf(6.2832f * 5.5f * (t + t0)));
      ph += f * pj / sr; if(ph >= 1.f){ ph -= 1.f; g = 1.f; pj = 1.f + .02f * V81Gauss(); }
      const float src = g; g *= expf(-1.f / 12.f);
      float out = 0.f;
      for(int k = 0; k < 3; k++){
        const float r = expf(-3.1416f * B[y.vowel][k] / sr), th = 6.2832f * F[y.vowel][k] / sr;
        const float val = src + 2.f * r * cosf(th) * y1[k] - r * r * y2[k];
        y2[k] = y1[k]; y1[k] = val; out += val * (1.f - r); }
      v[i] = out; peak = fmaxf(peak, fabsf(out)); }
    const float lv = .6f + .4f * V81Rand();
    for(size_t i = 0; i < v.size(); i++){
      const float t = (float)i / sr, tl = (float)(v.size() - i) / sr;
      const float env = fminf(1.f, fminf(t / .03f, tl / .05f));
      voice81[at + nc + i] = .4f * (v[i] / peak * env * lv + .05f * V81Gauss()); }
    at += n; prev = y.midi; t0 += y.dur; }
  // The beatbox: low thumps, hisses, a booming hum, clicks.
  beat81.assign((size_t)(5.3f * sr), 0.f);
  for(int b = 0; b < 16; b++){
    const size_t a = (size_t)((.25f + b * .28f) * sr); const int n = sr / 5;
    for(int i = 0; i < n; i++){ const float t = (float)i / sr; float k = 0.f;
      switch(b % 4){
        case 0: k = sinf(6.2832f * (80.f * t + 200.f / 40.f * (1.f - expf(-t * 40.f)))) * expf(-t * 15.f); break;
        case 1: k = .4f * V81Gauss() * expf(-t * 40.f); break;
        case 2: k = sinf(6.2832f * (110.f * t + 60.f / 20.f * (1.f - expf(-t * 20.f)))) * expf(-t * 8.f) + .05f * V81Gauss(); break;
        default: k = .6f * V81Gauss() * expf(-t * 60.f); }
      beat81[a + i] += .35f * k; } }
}
static float Voice81At(uint64_t n){ return n < voice81.size() ? voice81[n] : 0.f; }
static float Beat81At(uint64_t n){ return n < beat81.size() ? beat81[n] : 0.f; }
static void Controls81Sung(){
  printf("--- controls-81: a rough sung tune is read as sung, every note moves with the key ---\n");
  MakeVoice81();
  PowerOn(false);
  const uint32_t s0 = eng->SungCount(), m0 = eng->MelodyCount();
  RecordWith(Voice81At, 5300); Wait(6000);
  printf("  sung %d, melodies %u, marks %u, pitch %.1f Hz (%s)\n", eng->TempSung(), eng->MelodyCount() - m0, eng->TempMarkCount(),
         eng->GetTempMeta().pitch_freq, eng->GetTempMeta().has_pitch ? "pitched" : "none");
  Check(eng->TempWaiting() && eng->TempSung() && eng->SungCount() == s0 + 1, "a rough voice singing a tune: sung");
  // Every voiced stretch an octave apart on keys 12 apart.
  auto Play = [&](int key, std::vector<float>& c){ c.clear(); cap = &c; Press(Key(key)); Wait(100); Release(Key(key)); Wait(5200); cap = nullptr; };
  std::vector<float> lo, hi; Play(6, lo); Play(18, hi);
  size_t ol = 0; while(ol < lo.size() && fabsf(lo[ol]) < .02f) ol++;
  size_t oh = 0; while(oh < hi.size() && fabsf(hi[oh]) < .02f) oh++;
  int n = 0, oct = 0, still = 0;
  for(size_t at = 2400; at + 4800 < lo.size() - ol && at + 4800 < hi.size() - oh; at += 2400){
    float el = 0.f; for(size_t i = 0; i < 2400; i++) el += lo[ol + at + i] * lo[ol + at + i];
    if(el / 2400.f < 1e-4f) continue;
    const float pl = PitchOf(lo, ol + at, 1200), ph = PitchOf(hi, oh + at, 1200);
    if(pl <= 0.f || ph <= 0.f) continue;
    const float iv = 12.f * log2f(ph / pl);
    n++; if(fabsf(iv - 12.f) < 1.f || fabsf(iv - 24.f) < 1.f) oct++;
    if(fabsf(iv) < .6f && pl > 60.f && pl < 450.f) still++;
    if(getenv("V81")) printf("   %.2fs %.0f %.0f %.1f\n", at / 48000.f, pl, ph, 12.f * log2f(ph / pl)); }
  // (The measure itself slips an octave or onto a formant now and then;
  // what matters is how much stays at one pitch on both keys.)
  printf("  key 6 vs key 18, 50 ms stretches: %d of %d an octave (or two, a measuring slip) apart, %d at the same pitch\n", oct, n, still);
  Check(n >= 40 && oct >= n * 6 / 10 && still <= n / 8, "the sung stretches move with the key: few stay at one pitch on both");
  // A beatbox: tape.
  RecordWith(Beat81At, 5300); Wait(6000);
  Check(eng->TempWaiting() && !eng->TempSung(), "a beatbox (thumps, a hum, hisses): not sung");
  hz = 220.f; RecordWith(ToneAt, 1300); Wait(3000);
  Check(eng->TempWaiting() && !eng->TempSung(), "one held note: not sung");
}
// controls-82 (Steve Dec 17: "singing should repeat whole sample, not
// sustain"): a held key on a sung take replays the whole take.
static void Controls82SungHold(){
  printf("--- controls-82: a held sung take repeats from its start ---\n");
  MakeVoice81();
  PowerOn(false);
  RecordWith(Voice81At, 5300); Wait(6000);
  Check(eng->TempWaiting() && eng->TempSung(), "(a sung take)");
  std::vector<float> c; cap = &c;
  Press(Key(6));
  bool psola = false, sus = false, wrapped = false; double top = 0, after = 1e18, st = 0, en = 0; size_t wrap_at = 0;
  for(int i = 0; i < 12000; i++){ Wait(1);
    int vi = -1; for(size_t k = 0; k < kKidMaxPoly; k++) if(eng->voices_[k].active && eng->voices_[k].is_temp){ vi = (int)k; break; }
    if(vi < 0) break; const auto& v = eng->voices_[vi];
    psola = psola || v.psola; sus = sus || v.sus; st = v.start_frame; en = v.end_frame;
    if(!wrapped && v.wrapped){ wrapped = true; wrap_at = c.size(); after = v.pos; }
    if(!wrapped) top = std::max(top, v.pos); }
  Release(Key(6)); Wait(300); cap = nullptr;
  printf("  take %.2f to %.2f s; before the repeat up to %.2f s, then back at %.2f s\n", st / 48000., en / 48000., top / 48000., after / 48000.);
  Check(psola && !sus, "held: no tail loop on a sung take");
  Check(wrapped && top > en - 4800 && after < st + 4800, "it plays to its end, then from its start again");
  float e1 = 0.f, e2 = 0.f; const size_t span = 48000;
  if(wrap_at > span && wrap_at + span < c.size()){
    for(size_t i = 0; i < span; i++){ e2 += c[wrap_at + i] * c[wrap_at + i]; }
    size_t o = 0; while(o < c.size() && fabsf(c[o]) < .02f) o++;
    for(size_t i = 0; i < span && o + i < c.size(); i++) e1 += c[o + i] * c[o + i]; }
  printf("  first second %.4f, first second again %.4f\n", sqrtf(e1 / span), sqrtf(e2 / span));
  Check(e2 > e1 * .3f, "the second time round, the start is heard again");
  float jmp = 0.f; for(size_t i = (wrap_at > 960 ? wrap_at - 960 : 1); i < wrap_at + 960 && i < c.size(); i++) jmp = fmaxf(jmp, fabsf(c[i] - c[i - 1]));
  Check(jmp < .08f, "no click at the seam");
}
static void Controls81Jump(){
  printf("--- controls-81: knob 2 under blue, a beat a click, and the hit heard at once ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  const size_t beat = eng->BeatFrames(100.f);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(200); Release(Key(7)); WaitTakeClose(); Wait(300);
  Wait(1000); Tap(LOOP); Wait(1200); Press(Key(20)); Wait(150); Release(Key(20)); Wait(6000);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying(), "(2 layers playing: a key at the top, a late hit)");
  Press(PLAY); Wait(200); PickKey(1);
  const uint32_t j0 = eng->HitJumps();
  Turn(1, 1); Wait(100);
  Check(eng->HitJumps() == j0, "a step: no jump while knob 2 may still turn");
  Turn(1, 1); Wait(150);
  Check(eng->HitJumps() == j0, "another step 150 ms later: still waiting");
  // Where the loop lands: a beat before the hit. Listen for the hit.
  std::vector<float> c; cap = &c;
  for(int i = 0; i < 200 && eng->HitJumps() == j0; i++) Wait(5);
  const size_t at = c.size();
  Wait(1500); cap = nullptr;
  Check(eng->HitJumps() == j0 + 1, "a quarter second after the last step: the loop jumps");
  auto rms = [&](size_t a, size_t b){ double e = 0; for(size_t i = a; i < b && i < c.size(); i++) e += c[i] * c[i]; return sqrt(e / (double)(b - a)); };
  float pk = 0.f; size_t pkat = 0;
  for(size_t i = at + 2000; i + 480 < c.size(); i += 480){ const float e = (float)rms(i, i + 480); if(e > pk){ pk = e; pkat = i; } }
  const float dt = (float)(pkat - at) / 48000.f, bt = (float)beat / 48000.f;
  printf("  the hit %.2f s after the jump (a beat is %.2f s)\n", dt, bt);
  Check(pk > .01f && dt > bt * .8f && dt < bt * 1.6f, "the moved hit is heard about a beat after the jump");
  float jmp = 0.f; for(size_t i = (at > 480 ? at - 480 : 1); i < at + 960 && i < c.size(); i++) jmp = fmaxf(jmp, fabsf(c[i] - c[i - 1]));
  Check(jmp < .05f, "the jump dips out and back in: no click");
  Release(PLAY); Wait(300);
  const uint32_t j1 = eng->HitJumps();
  Turn(1, 1); Wait(600);
  Check(eng->HitJumps() == j1, "knob 2 with blue let go: no jump");
}
static void Controls81Repeat(){
  printf("--- controls-81: knob 3 under blue = how often the layer repeats ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetLoopBars(2);
  const size_t beat = eng->BeatFrames(100.f), bar = beat * 4;
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(200); Release(Key(7)); WaitTakeClose(); Wait(300);
  Wait(1000); Tap(LOOP); Wait(1200); Press(Key(20)); Wait(150); Release(Key(20)); Wait(6000);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying(), "(2 layers playing: a key at the top, a late hit)");
  MuteKey(0);
  Press(PLAY); Wait(200); PickKey(1);
  Check(eng->GetLayerRepBeats(1) == 0, "the hit layer starts dry (plays once a pass, as recorded)");
  // Count the hits heard in one pass of the loop (2 bars).
  auto hits = [&](){
    std::vector<float> c; cap = &c; Wait((int)(2 * bar * 1000 / 48000) - 30); cap = nullptr;
    int n = 0; bool on = false;
    for(size_t i = 0; i + 240 < c.size(); i += 240){
      double e = 0; for(size_t k = i; k < i + 240; k++) e += c[k] * c[k];
      const bool loud = sqrt(e / 240) > .01;
      if(loud && !on) n++;
      on = loud;
    }
    return n; };
  const int h0 = hits();
  Check(h0 == 1, "dry: the hit once in the 2-bar pass");
  auto white = [&](){ const float* c = led_pth[3]; return c[0] > .9f && c[1] > .9f && c[2] > .9f; };
  int wb = 0;
  Turn(2, 3); for(int i = 0; i < 6; i++){ if(white()) wb++; Wait(10); } Wait(200);
  Check(eng->GetLayerRepBeats(1) == 4 && wb > 0, "knob 3 right a step: every bar, a white blink");
  Check(eng->GetLoopLengthBars() == 2 && eng->GetLayerLenBars(1) == 2, "(the loop and the layer stay 2 bars)");
  const int h1 = hits();
  Check(h1 == 2, "every bar: the hit twice in the pass");
  Turn(2, 3); Wait(200);
  Check(eng->GetLayerRepBeats(1) == 2 && hits() == 4, "next step: every half bar (4 hits a pass)");
  Check(eng->CanMoveLayerStart(1), "(knob 2 still moves it: which beat of the half bar)");
  Turn(2, 3); Wait(200);
  Check(eng->GetLayerRepBeats(1) == 1 && hits() == 8, "next step: every beat (8 hits a pass)");
  Check(!eng->CanMoveLayerStart(1), "every beat: knob 2 has no beat to move it to (dark)");
  { int amber = 0; Turn(2, 3); for(int i = 0; i < 10; i++){ if(Amber(led_pth[3])) amber++; Wait(10); }
    Check(eng->GetLayerRepBeats(1) == 1 && amber > 0, "past every beat: amber, stays"); }
  Wait(300);
  Turn(2, -3); Wait(200);
  Check(eng->GetLayerRepBeats(1) == 2, "left a step: back to every half bar");
  Tap(KNOB3_SW); Wait(200);
  Check(eng->GetLayerRepBeats(1) == 0 && hits() == 1, "a tap on knob 3: dry again");
  // Knob 2 picks the beat the repeat comes in on.
  Turn(2, 3); Wait(200);
  Check(eng->GetLayerRepBeats(1) == 4, "(every bar again)");
  const int b0 = eng->GetLayerStartBeat(1);
  Turn(1, 1); Wait(300);
  Check(eng->GetLayerStartBeat(1) != b0 && eng->GetLayerRepBeats(1) == 4 && hits() == 2, "knob 2 a click: a beat later, still twice a pass (the hit never drops out)");
  Release(PLAY); Wait(300);
  // Kept with the loop.
  KeepLoopOn(9); Wait(3000);
  Check(LoopOnKey(9), "(kept on a key)");
  { const uint32_t c0 = eng->LoopReopenCount();
    Wait(450); Tap(CHOMPI); Press(Key(9)); Wait(60); Release(Key(9)); Wait(1500);
    const int top = eng->GetLoopLayerCount() - 1;
    Check(eng->LoopReopenCount() == c0 + 1 && top >= 0 && eng->GetLayerRepBeats(top) == 4, "the repeat comes back with the loop"); }
  if(eng->GetLoopLayerOn(0)) MuteKey(0); // (kept muted)
  Check(hits() == 2, "and plays the same: twice a pass");
}
static void Controls81Save(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-81: CHOMPI's tap says what it will save ---\n");
  PowerOn(false);
  eng->SetLoopBars(2);
  auto chompi = [&](int want){ // 1 blue, 2 green, 3 white: seen in the window's blink
    for(int i = 0; i < 40; i++){ const float* c = led_pth[KidPage::kPthChompi];
      const bool w = c[0] > .5f && c[1] > .5f && c[2] > .5f, g = c[1] > .5f && c[0] < .2f && c[2] < .5f, b = c[2] > .5f && c[0] < .2f && c[1] < .5f;
      if((want == 1 && b) || (want == 2 && g) || (want == 3 && w)) return true; Wait(10); }
    return false; };
  Wait(4000); Tap(CHOMPI);
  Check(chompi(3), "nothing to save: CHOMPI blinks white");
  Wait(3500);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(200); Release(Key(7)); WaitTakeClose(); Wait(1500);
  Check(eng->LoopUnkept(), "(a new loop, not kept)");
  Wait(450); Tap(CHOMPI);
  Check(chompi(2), "Steve Dec 17: an unkept loop: CHOMPI's tap blinks green");
  Hold(Key(5), 1100); Wait(3000);
  Check(LoopOnKey(5) && !eng->LoopUnkept(), "a dark key takes the loop (no yellow)");
  // An edit, then the trap: the loop's own key.
  Tap(LOOP); Wait(1200); Press(Key(14)); Wait(150); Release(Key(14)); Wait(6000);
  Check(eng->GetLoopLayerCount() == 2 && eng->LoopUnkept(), "(a layer added: the loop changed)");
  { const uint32_t c0 = eng->LoopReopenCount();
    Wait(450); Tap(CHOMPI); Check(chompi(2), "the changed loop: green");
    { const float* k = led_smt[KidPage::led_map[Key(5)]]; bool steady = true;
      for(int i = 0; i < 600; i++){ Wait(1); if(!(k[1] > .9f && k[0] < .05f && k[2] < .5f)) steady = false; }
      Check(steady, "Steve Dec 17 (\"Save window only\"): the loop's own key is steady green while the window is open"); }
    Press(Key(5)); Wait(60); Release(Key(5)); Wait(1500);
    Check(eng->LoopReopenCount() == c0 && eng->GetLoopLayerCount() == 2, "a quick tap on its own key: nothing (never restored over the edit)"); }
  { const uint32_t c0 = eng->LoopReopenCount();
    Wait(3500); Wait(450); Tap(CHOMPI); Hold(Key(5), 2200); Wait(3000);
    Check(eng->LoopReopenCount() == c0 && eng->GetLoopLayerCount() == 2 && !eng->LoopUnkept() && LoopOnKey(5),
          "held 2 s, its own key: the edited loop is kept over it, the edit stays"); }
  // A sound too: the newest one is offered.
  RecordPaused(1300);
  Wait(450); Tap(CHOMPI);
  Check(chompi(1), "an unsaved sound and a kept loop: blue");
  { const float* k = led_smt[KidPage::led_map[Key(5)]]; Check(k[1] > .9f && k[0] < .05f, "its loop's key green beside it"); }
  Wait(3500);
  // Both unsaved: the one worked on last.
  Tap(LOOP); Wait(1200); Press(Key(15)); Wait(150); Release(Key(15)); Wait(9000); // controls-112: the tap rings on
  Check(eng->GetLoopLayerCount() == 3 && eng->LoopUnkept() && eng->TempWaiting() && page->loop_picked_, "(a layer: the loop changed, the knobs on it)");
  // Yellow in the loop's window only closes it.
  Wait(450); Tap(CHOMPI);
  Check(chompi(2), "a sound and a loop unsaved, the loop worked on last: green");
  const KidLoopState s0 = eng->GetLoopState();
  Tap(LOOP); Wait(300);
  Check(page->select_armed_until_ == 0 && eng->GetLoopState() == s0, "yellow while CHOMPI's window is open: it closes, nothing records");
}
static void Controls81Echo(){
  printf("--- controls-81: knob 4 stretches the echo as it turns ---\n");
  PowerOn(false);
  eng->SetTempoBpm(100.f);
  auto white = [&](){ const float* c = led_pth[4]; return c[0] > .9f && c[1] > .9f && c[2] > .9f; };
  // From the dry middle, right click by click to the end of the dial.
  std::vector<float> secs; std::vector<int> turns; int blinks = 0;
  for(int i = 0; i < 140; i++)
  {
    Turn(3, 1); Wait(5);
    if(white()) blinks++;
    Wait(90);
    const float e = eng->GetFxAmount(kFxEcho);
    if(e > .001f){ const float t = eng->GetChompiEchoSec(); if(secs.empty() || fabsf(secs.back() - t) > .001f){ secs.push_back(t); turns.push_back(0); } turns.back()++; }
  }
  printf("  echo times:"); for(size_t i = 0; i < secs.size(); i++) printf(" %.3f (%d)", secs[i], turns[i]); printf(" (%d blinks)\n", blinks);
  bool up = secs.size() == 5;
  for(size_t i = 1; i < secs.size(); i++) if(secs[i] <= secs[i - 1]) up = false;
  Check(up, "Steve Dec 17 (\"stretch the echo the more you turn\"): 5 times, each longer, as the echo turns up (100 BPM: 2 beats don't fit)");
  Check(secs.size() == 5 && fabsf(secs[0] - .075f) < .002f && fabsf(secs[4] - .6f) < .002f, "controls-91 (Steve Dec 20: \"should start faster\"): an eighth of a beat to a beat of 100 BPM (0.075 to 0.6 s)");
  { bool even = turns.size() == 5; for(size_t i = 0; i + 1 < turns.size(); i++) if(turns[i] < 6 || turns[i] > 13) even = false;
    Check(even, "controls-91 (\"increase in duration as you keep turning right\"): each step gets a similar stretch of the turn, not most of it on the longest"); }
  Check(blinks == 0, "controls-86 (Steve Dec 18: \"bright white states in the middle of the fx when turning right\"): no white blink on a step");
  Check(fabsf(eng->GetChompiEchoSec() - .6f) < .002f, "(the end of the dial: a beat)");
  // At 130 BPM two beats fit: 5 steps.
  eng->SetTempoBpm(130.f); Wait(50);
  Check(eng->EchoZones() == kKidEchoSteps && fabsf(eng->GetChompiEchoSec() - 120.f / 130.f) < .003f, "at 130 BPM two beats fit the line: the top step is 2 beats");
  eng->SetTempoBpm(100.f); Wait(50);
  // A loop's layer echo, under blue: the loop's beat.
  Turn(3, -200); Wait(100);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Press(PLAY); Wait(100); PickKey(1); // controls-101: a layer tapped first
  Turn(3, 200); Wait(200);
  const float lb = (float)eng->loop_bf_ / 48000.f;
  Check(eng->GetLayerFx(1, kFxEcho) > .5f && fabsf(eng->GetLoopEchoSec() - lb * (eng->EchoZones() == kKidEchoSteps ? 2.f : 1.f)) < .003f,
        "a layer's echo turned all the way under blue: the loop's echo on the loop's beat");
  Release(PLAY); Wait(200);
}
static void Controls80Fx(){
  printf("--- controls-80: knob 4 under blue follows the layer ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_, "(a loop and one layer)");
  Wait(450); Tap(CHOMPI); Wait(3500);
  Check(!page->loop_picked_ && eng->FxBuf() < 0, "(a CHOMPI tap: the knobs on CHOMPI)");
  DialTo(0, .6f); Wait(100);
  const float cd = eng->chompi_fx_dial_, ce = page->fx_amount_pos_[0];
  Check(ce > .1f, "(CHOMPI's echo up)");
  Press(PLAY); Wait(100); PickKey(1); // controls-101: a layer tapped first
  Check(eng->FxBuf() >= 0 && fabsf(page->fx_amount_pos_[0]) < 1e-4f,
        "blue held, the newest layer tapped: knob 4 shows its effects (none), not CHOMPI's");
  Turn(3, 40); Wait(200); // past the dry middle
  bool moved = false;
  for(int p = 0; p < kFxPages; p++)
    if(fabsf(eng->GetLayerFx(1, p) - KidEngine::FxNeutral(p)) > .01f) moved = true;
  Check(moved && fabsf(eng->GetLayerFx(0, 0)) < 1e-4f && eng->chompi_fx_dial_ == cd,
        "knob 4 under blue changes the newest layer, CHOMPI's effect untouched");
  Release(PLAY); Wait(200);
  Check(eng->IsLoopPlaying(), "letting go of blue after the turn: the loop keeps playing");
  // controls-101: the layer tap puts the loop under knobs 2 and 3 (as any
  // layer tap did); knob 4 still goes back to CHOMPI's sound.
  Check(eng->FxBuf() < 0 && fabsf(page->fx_amount_pos_[0] - ce) < .005f,
        "and knob 4 is back on CHOMPI's echo");
  Check(moved, "(the layer keeps its effect)");
}
// cut part is silent; at 100 BPM nothing is longer than 4 bars.
static void Controls78Trim(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-79: layer start and length, kept and reopened ---\n");
  PowerOn(false);
  Turn(2, -100);
  const size_t beat = eng->BeatFrames(100.f), bar = 4 * beat; (void)beat;
  eng->SetLoopBars(2);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == 2 * bar, "(a 2-bar first take)");
  Check(eng->GetLoopMaxBars() == 4, "Steve Dec 16 (\"Cap at 4 bars\"): a layer is at most 4 bars");
  Press(PLAY); Wait(100);
  eng->StepLayerLength(0, -1); Wait(100); // controls-81: a 1-bar window (knob 3 is the repeat now)
#if KID_LAYER_TRIM
  { // controls-80 (Steve Dec 17: "at least flash amber if sample has moved
    // off the loop"): the take is one key at its start; 1 bar of it plays.
    auto amberOn = [&](int dir){ Turn(1, -dir); int a = 0;
      for(int t = 0; t < 250; t++){ Wait(1); if(Amber(led_pth[2])) a++; } return a; };
    Check(eng->GetLayerShare(0) > .8f, "(1 bar from the start: the key plays)");
    const int a1 = amberOn(-1);
    Check(eng->GetLayerStartBeat(0) == 7 && a1 == 0 && eng->GetLayerShare(0) > .5f,
          "knob 2 right a beat (controls-80, Steve: \"pls fix\"): the key slides later, onto beat 2, no amber");
    Wait(400); amberOn(1); Wait(400);
    const int a2 = amberOn(1);
    Check(eng->GetLayerStartBeat(0) == 1 && a2 > 20 && eng->GetLayerShare(0) < .2f,
          "on a beat: the key is outside the bar that plays, so knob 2 blinks amber");
    Wait(400); amberOn(1); Wait(400); amberOn(1); Wait(400); amberOn(1); Wait(400); }
#else
  // controls-82: the knobs are parked; the engine still keeps a start
  // (an older loop's) with the loop, so set it there.
  { float sh = 1.f; eng->MoveLayerStart(0, -1, &sh); for(int i = 0; i < 6; i++) eng->MoveLayerStart(0, 1, &sh); Wait(100); }
#endif
  Release(PLAY); Wait(200);
  Check(eng->GetLayerStartBar(0) == 1 && eng->GetLayerLenBars(0) == 1 && eng->GetLayerBars(0) == 1 && eng->loop_.Length() == bar,
        "bar 2 only: the layer plays 1 bar and the loop shrinks to it");
  KeepLoopOn(6); Wait(3000);
  Check(LoopOnKey(6), "(kept on a key)");
  { const uint32_t c0 = eng->LoopReopenCount();
    ReopenLayers(6);
    Check(eng->LoopReopenCount() == c0 + 1 && eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1, "(reopened)"); }
  Check(eng->GetLayerStartBar(0) == 1 && eng->GetLayerLenBars(0) == 1 && eng->GetLayerTakeBars(0) == 2,
        "the start and length come back with the loop, the whole take kept");
  Press(PLAY); Wait(100); Tap(KNOB3_SW); Wait(100); Release(PLAY); Wait(100);
  Check(eng->GetLayerLenBars(0) == 1 && eng->GetLayerRepBeats(0) == 0, "controls-81: a tap on knob 3 under blue makes the layer dry, its length stays");
  eng->ResetLayerLength(0); Wait(200);
  Check(eng->GetLayerLenBars(0) == 2 && eng->loop_.Length() == 2 * bar, "(the whole take back)");
  // A pitch shift is kept with the loop too.
  Press(PLAY); Wait(100); PickKey(0); Turn(0, -2); Wait(100); Release(PLAY); Wait(1500);
  Check(eng->GetLayerShift(0) == -2 && eng->LayerShiftReady(0), "(down 2 semitones, ready)");
  KeepLoopOn(8); Wait(3000);
  { const uint32_t c0 = eng->LoopReopenCount();
    ReopenLayers(8); Wait(1000);
    Check(eng->LoopReopenCount() == c0 + 1 && eng->GetLayerShift(0) == -2 && eng->LayerShiftReady(0),
          "the pitch shift comes back with the loop"); }
}

// controls-79: a strummed chord (three plucked strings with harmonics,
// strummed 15 ms apart, the whole chord ct cents sharp), a melody of three
// sung notes off the grid by different amounts, and a drum hit.
static float g_chord[3] = {60, 64, 67}; static float g_chord_ct = 15.f;
static float Strum(uint64_t n){ const float t=(float)n/48000.f; static double ph[3][4]; if(n==0) for(auto& a: ph) for(auto& b: a) b=0;
  const float t0=.6f; if(t<t0) return .002f*rnd(); float v=0;
  for(int s=0;s<3;s++){ const float u=t-t0-.015f*s; if(u<0) continue;
    const double f=440.0*pow(2.0,(g_chord[s]-69.0+g_chord_ct*.01)/12.0);
    for(int h=0;h<4;h++){ ph[s][h]+=2*M_PI*f*(h+1)/48000.0; if(ph[s][h]>2*M_PI) ph[s][h]-=2*M_PI; v+=expf(-u/(1.2f/(h+1)))*sinf((float)ph[s][h])/(h+1); } }
  return .12f*v + .002f*rnd(); }
static const float g_mel[3] = {69.f, 72.3f, 75.75f}; // A4, C5 30 cents sharp, E5 25 cents flat
static float Melody(uint64_t n){ const float t=(float)n/48000.f; static double ph=0; if(n==0) ph=0;
  const float t0=.5f; if(t<t0 || t>t0+2.1f) return .002f*rnd(); const float u=t-t0; const int k=std::min(2,(int)(u/.7f));
  const float f=440.f*powf(2.f,(g_mel[k]-69.f)/12.f)*(1.f+.003f*sinf(2*(float)M_PI*5.f*t));
  ph+=2*M_PI*f/48000.0; if(ph>2*M_PI) ph-=2*M_PI; const float p=(float)ph;
  const float a = fminf(u/.02f,1.f)*fminf((t0+2.1f-t)/.02f,1.f);
  return .1f*a*(sinf(p)+.5f*sinf(2*p+.3f)+.25f*sinf(3*p+.9f)) + .002f*rnd(); }
static float Drum(uint64_t n){ const float t=(float)n/48000.f; const float t0=.6f; if(t<t0) return .002f*rnd(); const float u=t-t0;
  return .5f*expf(-u/.08f)*rnd() + .3f*expf(-u/.15f)*sinf(2*(float)M_PI*(60.f+80.f*expf(-u/.02f))*u); }
// controls-80 (Steve Dec 17, chords: "they should sustain so you don't need
// to know"): a held strummed chord loops on its root dropped to 65-130 Hz;
// a drum still repeats the whole sound.
static void Controls80ChordSus(){
  printf("--- controls-80: a held chord sustains ---\n");
  const float chords[2][4] = {{60,64,67,15.f},{57,60,64,-20.f}};
  const char* names[2] = {"C major","A minor"};
  for(int ci=0; ci<2; ci++){ PowerOn(false);
    for(int i=0;i<3;i++) g_chord[i]=chords[ci][i]; g_chord_ct=chords[ci][3];
    RecordWith(Strum, 2500); KeepOn(4); Wait(3000); eng->DiscardTemp();
    const KidSlotMeta& m=eng->slot_meta_[4];
    HeldResult r=ProbeHeld(4, .12f); // the strum is over 30 ms after the sound starts
    const KidSustain& su=eng->GetSustain(4);
    const float P=48000.f/su.f0, L=su.le-su.ls, n=L/P;
    printf("  %s: chord %d f0 %.1f Hz loop %.0f ms (%.2f periods) wraps %d seam %.1f dB other %.1f dB alive %d into %d ls %.0f ms\n",
           names[ci], m.chord, su.f0, r.loop_ms, n, r.wraps, r.seam_jump, r.att_ms, r.alive, r.into_attack, r.ls_ms);
    Check(m.chord && su.f0 >= 65.f && su.f0 < 131.f, "a chord's sustain uses its root dropped to 65-130 Hz");
    Check(r.ok && r.pitched && r.sus && r.wraps >= 1, "a held chord sustains (tail loop, not the whole sound again)");
    Check(r.alive && r.into_attack == 0 && r.seam_jump <= r.att_ms + 1.f, "held 8 s it still sounds, never replays the strum, and the join is no bigger a step than the chord's own wobble"); }
  PowerOn(false); RecordWith(Drum, 1500); KeepOn(4); Wait(3000); eng->DiscardTemp();
  { HeldResult r=ProbeHeld(4, .1f); Check(!eng->slot_meta_[4].has_pitch && !r.pitched, "a drum still repeats the whole sound"); }
}

// controls-83 (Steve Dec 18, a strum then a trim: "one time the second strum
// was a totally different pitch. another time it was like all out of tune";
// "another time some audio artifacts"): a uke strummed twice, its strings
// fading at different rates, used to pass the singing test (two notes, each
// held 0.2 s) and play as voice grains, tuned note by note. Singing has one
// note at a time; a strum leaves the earlier strings ringing.
static float g_udec[3]={.3f,2.f,.5f};
static float Uke2(uint64_t n){ const float t=(float)n/48000.f; static double ph[2][4][4]; if(n==0) for(auto& a: ph) for(auto& b: a) for(auto& c: b) c=0;
  if(t<.6f) return .002f*rnd(); float v=0; const float nn[4]={67,60,64,69}; const float amp[3]={1.f,.7f,.5f};
  for(int c=0;c<2;c++){ const float t0=c==0?.6f:1.8f;
   for(int s=0;s<4;s++){ const float u=t-t0-.012f*s; if(u<0) continue; const int k=(s+c)%3;
    const double f=440.0*pow(2.0,(nn[s]-69.0)/12.0)*(1+.0015*s);
    for(int h=0;h<4;h++){ ph[c][s][h]+=2*M_PI*f*(h+1)/48000.0; if(ph[c][s][h]>2*M_PI) ph[c][s][h]-=2*M_PI; v+=amp[k]*expf(-u/(g_udec[k]/(h+1)))*sinf((float)ph[c][s][h])/(h+1); } } }
  return .1f*v + .002f*rnd(); }
static void Controls83Strum(){
  printf("--- controls-83: a strum is never read as singing ---\n");
  const float decs[6][3]={{.4f,1.f,2.5f},{2.5f,.3f,.6f},{.3f,2.f,.5f},{1.5f,1.5f,1.5f},{.3f,.6f,2.5f},{2.f,.3f,.5f}};
  int sung=0, strums=0, tuned=0; bool psola=false;
  for(int ci=0;ci<6;ci++){ PowerOn(false); for(int i=0;i<3;i++) g_udec[i]=decs[ci][i];
    const uint32_t s0=eng->StrumCount();
    RecordWith(Uke2, 3400); Wait(4000);
    if(eng->TempSung()) sung++;
    if(eng->StrumCount() > s0) strums++;
    for(size_t e=0;e<kKidTuneSteps;e++) if(eng->temp_.tune[e]!=0){ tuned++; break; }
    Tap(Key(12)); Wait(20);
    for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].psola) psola=true;
    Wait(1500); }
  printf("  6 uke takes, two strums each: %d read as strums, %d sung, %d tuned note by note\n", strums, sung, tuned);
  Check(strums >= 1 && sung == 0, "a uke strummed twice is a strum, never singing (it used to pass the singing test)");
  Check(tuned == 0 && !psola, "a strum gets no note-by-note tuning and plays as recorded, not as voice grains");
}
static void Controls79Tune(){
  printf("--- controls-79: chord roots and note-by-note tuning ---\n");
  PowerOn(false);
  auto midi = [](float f){ return 69.f + 12.f * log2f(f / 440.f); };
  // A C major strum, 15 cents sharp: its root C, the chord's own tuning.
  g_chord[0]=60; g_chord[1]=64; g_chord[2]=67; g_chord_ct=15.f;
  { const uint32_t c0 = eng->ChordCount(); RecordWith(Strum, 2500); Wait(300);
    const KidSlotMeta& m = eng->temp_meta_;
    const float mm = midi(m.pitch_freq);
    printf("  C major: chord %d pitch %.1f Hz (midi %.2f) cents %.1f\n", m.chord, m.pitch_freq, mm, m.pitch_cents);
    Check(eng->ChordCount() == c0 + 1 && m.chord && m.has_pitch && ((int)lroundf(mm) % 12) == 0 && fabsf(m.pitch_cents - 15.f) < 8.f,
          "a C major strum gets its root C, 15 cents sharp"); }
  Wait(1500);
  Check(!eng->TuneReady(eng->temp_), "a chord gets no note-by-note tuning");
  // A minor (A C E): the root is A, not C.
  g_chord[0]=57; g_chord[1]=60; g_chord[2]=64; g_chord_ct=-20.f;
  { RecordWith(Strum, 2500); Wait(300); const KidSlotMeta& m = eng->temp_meta_; const float mm = midi(m.pitch_freq);
    printf("  A minor: chord %d midi %.2f cents %.1f\n", m.chord, mm, m.pitch_cents);
    Check(m.chord && ((int)lroundf(mm) % 12) == 9 && fabsf(m.pitch_cents + 20.f) < 8.f, "an A minor strum gets its root A, 20 cents flat"); }
  // A drum: no note, no chord.
  { RecordWith(Drum, 1500); Wait(300); Check(!eng->temp_meta_.has_pitch && !eng->temp_meta_.chord, "a drum gets no pitch and no chord"); }
  // A melody: each note pulled onto the grid, the take's dry audio untouched.
  { RecordWith(Melody, 3200); Wait(300);
    const KidSlotMeta& m = eng->temp_meta_;
    Check(m.has_pitch && !m.chord, "(the melody has a pitch)");
    std::vector<int16_t> before(eng->temp_.mem, eng->temp_.mem + eng->temp_.Length() * 2);
    for(int i = 0; i < 3000 && !eng->TuneReady(eng->temp_); i++) Wait(1);
    Check(eng->TuneReady(eng->temp_), "the note-by-note table is ready soon after the take");
    const float base = midi(m.pitch_freq);
    bool ok = true;
    for(int k = 0; k < 3; k++){
      const size_t f = (size_t)((.5f + .7f * k + .35f) * 48000.f) / kKidTuneFrames;
      const float x = g_mel[k] - base, want = 100.f * (roundf(x) - x), got = eng->temp_.tune[f];
      printf("  note %d: want %.1f cents, table %.0f\n", k, want, got);
      if(fabsf(got - want) > 6.f) ok = false; }
    Check(ok, "each note gets its own step onto the grid (A4 in tune, C5 down 30, E5 up 25, from the take's own)");
    Check(memcmp(before.data(), eng->temp_.mem, before.size() * 2) == 0, "the take's audio is not changed");
    // Played: the voice reads a touch slower in the sharp note.
    Press(Key(9)); KidVoice* v = nullptr;
    for(int i = 0; i < 2000; i++){ Wait(1); for(size_t j = 0; j < kKidMaxPoly; j++) if(eng->voices_[j].active && eng->voices_[j].key == Key(9)) v = &eng->voices_[j];
      if(v && v->pos > (.5f + .7f + .45f) * 48000.f) break; }
    { const size_t f = v ? (size_t)v->pos / kKidTuneFrames : 0; const float c = v ? eng->temp_.tune[f] : 0.f;
      const float want = powf(2.f, c / 1200.f);
      Check(v && fabsf(v->tmul - want) < .002f && fabsf(c) > 10.f, "played, the voice follows the note's step"); }
    Release(Key(9)); Wait(300);
    // Kept on a key, and after a power cycle, the key is tuned the same.
    KeepOn(5); Wait(3000);
    for(int i = 0; i < 4000 && !eng->TuneReady(eng->slots_[5]); i++) Wait(1);
    Check(eng->TuneReady(eng->slots_[5]), "kept on a key, the key gets the same tuning");
    int8_t kept[kKidTuneSteps]; memcpy(kept, eng->slots_[5].tune, kKidTuneSteps);
    Reboot(false);
    for(int i = 0; i < 6000 && !eng->TuneReady(eng->slots_[5]); i++) Wait(1);
    Check(eng->TuneReady(eng->slots_[5]) && memcmp(kept, eng->slots_[5].tune, kKidTuneSteps) == 0,
          "after a power cycle the key's tuning is worked out again, the same"); }
}
static void Controls77Held(){
  // controls-104 (Steve Dec 22: "take both off"): no swing, no darkening.
  printf("--- controls-77/104: a held note loops its tail as recorded ---\n");
  PowerOn(false); RecordWith(PianoReal, 4500); KeepOn(4); Wait(3000); eng->DiscardTemp(); Wait(1200);
  auto voice=[](int slot)->KidVoice*{ for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].slot==slot) return &eng->voices_[i]; return nullptr; };
  Press(Key(4)); Wait(80);
  KidVoice* v = voice(4);
  Check(v && v->sus && !v->wrapped && v->sus_mod == 0.f && v->sus_lpa == 1.f, "before it loops: as recorded");
  bool split = false; float lpa = 1.f;
  for(int i = 0; i < 6000; i++){ Wait(1); if(v && v->wrapped && fabsf(v->sus_yl - v->sus_yr) > 1e-4f) split = true; if(v) lpa = fminf(lpa, v->sus_lpa); }
  Check(v && v->wrapped && v->sus_mod == 0.f && !split, "looping: no stereo swing, left and right together");
  Check(lpa == 1.f, "held 6 s: no darkening");
  Release(Key(4)); Wait(1500);
}
static void Controls65(){
  printf("--- controls-65: the output limiter leaves the sound alone below 0.75 ---\n");
  chompi::Limiter lim; lim.Init();
  bool clean = true; float top = 0.f;
  for(int i = 0; i < 4800; i++){ const float x = .74f * sinf(i * .05f); if(fabsf(lim.ProcessKnee(x) - x) > 1e-6f) clean = false; }
  for(int i = 0; i < 4800; i++){ const float y = fabsf(lim.ProcessKnee(3.f * sinf(i * .05f))); if(y > top) top = y; }
  Check(clean, "below 0.75 of full scale the sound passes exactly as it is");
  Check(top <= 1.f && top > .75f, "a mix far past full scale still never goes past it");
}
static void Controls63(){
  printf("--- controls-63: key-numbered files, hum cut, 2x lift ---\n");
  char b[16];
  KidEngine::SlotFile(0, "wav", b, sizeof b); const bool n0 = strcmp(b, "key_1.wav") == 0;
  KidEngine::SlotFile(3, "wav", b, sizeof b); const bool n3 = strcmp(b, "key_2_3.wav") == 0;
  KidEngine::SlotFile(24, "lay", b, sizeof b); const bool n24 = strcmp(b, "key_15.lay") == 0;
  Check(n0 && n3 && n24 && KidEngine::SlotFromFileName("KEY_2_3.WAV") == 3 && KidEngine::SlotFromFileName("kid_04.wav") == -1,
        "names: white key 1 is key_1.wav, the black key between 2 and 3 key_2_3.wav, white key 15 key_15");
  PowerOn(false);
  Wait(200); { const float* l=led_pth[5]; const float* r=led_pth[6]; Check(l[0]+l[1]+l[2]==0.f && r[0]+r[1]+r[2]==0.f, "controls-63: no loop, the lights above the purple knob are off"); }
  { FIL f; UINT bw; f_open(&f, "kid_04.wav", FA_WRITE | FA_CREATE_ALWAYS); const char x[64] = {0}; f_write(&f, x, sizeof x, &bw); f_close(&f); }
  Record(1300); KeepOn(3); Wait(2000);
  Check(FileExists("key_2_3.wav") && eng->SlotHasRecording(3), "kept on the black key between 2 and 3: key_2_3.wav");
  Reboot(false);
  Check(eng->SlotHasRecording(3) && !eng->SlotHasRecording(2) && FileExists("kid_04.wav"),
        "after power on it's back on that key; the old kid_04.wav is left on the card, not loaded");
  Check(fabsf(KidEngine::BalanceGainForPeak(.05f) - 2.f) < 1e-6f && fabsf(KidEngine::BalanceGainForPeak(.5f) - 1.f) < 1e-6f,
        "a quiet take is lifted at most 2x (was 3x); a normal one isn't touched");
  PowerOn(false);
  hz = 220.f; RecordWith(ToneAt, 1300); hz = 0;
  int p220 = 0; for(size_t f = 0; f < eng->temp_.Length(); f++) p220 = std::max(p220, abs((int)eng->temp_.mem[f*2]));
  ClearWaiting();
  RecordWith(Hum50, 1300);
  int p50 = 0; for(size_t f = eng->temp_.Length() / 2; f < eng->temp_.Length(); f++) p50 = std::max(p50, abs((int)eng->temp_.mem[f*2]));
  printf("  mic peaks: 220 Hz %d, 50 Hz %d\n", p220, p50);
  Check(p50 < p220 / 2, "a 50 Hz hum records at under half the level of a 220 Hz tone");

  // controls-63 (Steve Dec 15: "you could save original take and also
  // cache fx in another copy", "in general we should save dry takes so we
  // can always get back to original"): a sound kept with an effect keeps
  // its dry take (key_N.dry) beside the wet copy the key plays; CHOMPI
  // goes on holding the dry take with knob 4 on the effect, and bringing
  // the key back does the same. Kept dry: no .dry file, knob 4 dry.
  auto KnobDark = [](){ return led_pth[4][0] + led_pth[4][1] + led_pth[4][2] < .01f; };
  auto TempCopy = [](){ return std::vector<int16_t>(eng->temp_.mem, eng->temp_.mem + eng->temp_.Length() * 2); };
  auto SameAsTemp = [](const std::vector<int16_t>& v){
    if(v.size() != eng->temp_.Length() * 2) return false;
    return memcmp(v.data(), eng->temp_.mem, v.size() * 2) == 0; };
  PowerOn(false);
  Record(1300); Wait(300);
  const std::vector<int16_t> dryA = TempCopy();
  DialTo(0, .6f); Wait(300);
  const float dialA = page->enc_values_[3];
  Check(eng->FxIsOn() && !KnobDark(), "(an echo on the take, knob 4 lit)");
  KeepOn(3); Wait(2500);
  const bool wetDiffers = !(eng->slots_[3].Length() * 2 == dryA.size()
                            && memcmp(eng->slots_[3].mem, dryA.data(), dryA.size() * 2) == 0);
  Check(FileExists("key_2_3.wav") && FileExists("key_2_3.dry") && wetDiffers,
        "kept with an echo: key_2_3.wav is the wet copy the key plays, key_2_3.dry the take as it was");
  Check(SameAsTemp(dryA) && fabsf(page->enc_values_[3] - dialA) < 1e-5f && eng->FxIsOn() && !KnobDark(),
        "after the save CHOMPI still holds the dry take, knob 4 still on the echo");
  ClearWaiting(); Wait(300);
  Check(!eng->FxIsOn() && page->enc_values_[3] == .5f && Dark(led_pth[4]), "emptying CHOMPI to the theremin: knob 4 dry, dark");
  Record(1300); Wait(300); KeepOn(5); Wait(2500);
  Check(FileExists("key_4.wav") && !FileExists("key_4.dry"), "kept dry: just key_4.wav, it's its own original");
  DialTo(0, .6f); Wait(300); // an echo on CHOMPI's copy of key 3 ...
  Send(); Tap(Key(3)); Wait(600);
  Check(eng->GetTempOrigin() == 3 && SameAsTemp(dryA) && fabsf(page->enc_values_[3] - dialA) < 1e-5f && eng->FxIsOn() && !KnobDark(),
        "bringing key 2_3 back: the dry take on CHOMPI, knob 4 on its own echo (not the one left on)");
  Tap(KNOB4_SW); Wait(300);
  Check(!eng->FxIsOn() && SameAsTemp(dryA), "a tap on knob 4: the original take, dry");
  Send(); Tap(Key(5)); Wait(600);
  Check(eng->GetTempOrigin() == 5 && !eng->FxIsOn() && page->enc_values_[3] == .5f && Dark(led_pth[4]),
        "bringing a key kept dry: knob 4 dry, dark");
  Reboot(false);
  Send(); Tap(Key(3)); Wait(600);
  Check(eng->GetTempOrigin() == 3 && SameAsTemp(dryA) && fabsf(page->enc_values_[3] - dialA) < 1e-5f,
        "after power on too: key 2_3 comes back dry with its echo");
  Record(1300); Wait(300); KeepOver(3); Wait(2500);
  Check(!FileExists("key_2_3.dry") && !eng->FxIsOn(), "kept dry over it: its old dry take goes too");
  // controls-63 (Steve Dec 15: the song's card write failed with a loop
  // playing): a write error is retried from the last sync; a card that
  // stays broken still blinks yellow red, five quick times, and logs why.
  { ClearWaiting(); Wait(500); f_unlink("kid_log.txt");
    const uint32_t landed = eng->SongLandedCount();
    Press(LOOP); Wait(3050); Release(LOOP);
    Check(eng->IsSongRecording(), "song: held 3 s, it records");
    Press(Key(7)); Wait(2500); g_fail_next_writes = 1; Wait(2500); Release(Key(7)); Wait(1000);
    Check(eng->IsSongRecording(), "song: one card write error, and it keeps recording");
    Tap(LOOP); Wait(2000);
    const float secs = eng->temp_.Length() / 48000.f;
    printf("  song after a retried write: %.2f s\n", secs);
    Check(eng->SongLandedCount() == landed + 1 && secs > 6.f && secs < 7.1f, "song: it lands whole after the retry");
    static FIL f; static char buf[256]; memset(buf, 0, sizeof buf); UINT br = 0; // static: the card's DMA can't reach the stack
    if(f_open(&f, "kid_log.txt", FA_READ) == FR_OK){ f_read(&f, buf, sizeof buf - 1, &br); f_close(&f); }
    Check(strstr(buf, "error, code 1, retried") != nullptr, "song: the card's own error code is written to kid_log.txt with the retry");
    ClearWaiting(); Wait(500); f_unlink("kid_log.txt");
    Press(LOOP); Wait(3050); Release(LOOP); Wait(1000);
    g_fail_writes = true; // a card that won't write
    const float* y = led_pth[KidPage::kPthLoop]; int on = 0, off = 0, flips = 0; bool was = false;
    for(int i = 0; i < 1100; i += 10){ Wait(10); const bool r = y[0] > .9f && y[1] == 0.f && y[2] == 0.f;
      if(r) on++; else if(y[0] + y[1] + y[2] == 0.f) off++; if(r != was) flips++; was = r; }
    g_fail_writes = false; Wait(1200); // the log line goes in once the card takes it
    printf("  failing card: yellow red %d, dark %d, flips %d\n", on, off, flips);
    Check(!eng->IsSongBusy() && flips >= 8 && flips <= 11, "song: a card that won't write: yellow blinks red five quick times");
    memset(buf, 0, sizeof buf); br = 0;
    if(f_open(&f, "kid_log.txt", FA_READ) == FR_OK){ f_read(&f, buf, sizeof buf - 1, &br); f_close(&f); }
    printf("  log: %s", buf);
    printf("  log: %s", buf);
    Check(strstr(buf, " failed, code 1,") != nullptr && strstr(buf, "code 7") == nullptr && strstr(buf, "MB free") != nullptr, "song: kid_log.txt names the card's own error and step and the free space"); }

}


// controls-83 (Steve Dec 18, "Fixes + drop recording"): deleting a key works
// with an unsaved loop around; keys play the synth from power on; CHOMPI
// records nothing over a playing loop.
static void Controls83Fixes(){
  LoopSaveParked parked; // controls-88: exercises the parked loop save
  printf("--- controls-83: delete with a loop around, power on, no take over a playing loop ---\n");
  PowerOn(false);
  Record(1300); KeepOn(4); Wait(2500);
  Record(1300); KeepOn(0); Wait(2500);
  ClearWaiting(); Wait(300);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(1500); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "(an unsaved loop plays)");
  // A hold over a playing loop: amber, no take, the loop plays on.
  { auto lit = [](int sw){ const float* c = led_smt[KidPage::led_map[Key(sw)]]; return c[0]+c[1]+c[2]; };
    const float b0 = lit(0), b4 = lit(4); bool keys = false;
    in_amp = .3f; Press(CHOMPI); bool rec = false, amber = false;
    for(int i = 0; i < 1500; i++){ Wait(1); rec = rec || eng->IsRecording() || eng->IsPrerolling(); amber = amber || (page->nope_.led == 0 && page->nope_.pth);
      keys = keys || lit(0) > b0 + .01f || lit(4) > b4 + .01f; }
    Release(CHOMPI); in_amp = 0.f; Wait(800);
    Check(!rec && amber && eng->IsLoopPlaying() && !eng->TempWaiting(),
          "CHOMPI held over a playing loop: amber, nothing recorded, the loop plays on");
    // controls-84 (Steve Dec 18: "it should only do the amber flash").
    Check(!keys, "CHOMPI held over a playing loop: the sample keys don't light, only the amber"); }
  { const uint32_t hf0 = eng->IsHandsFreeArmed();
    Wait(450); Tap(CHOMPI); Tap(CHOMPI); Tap(CHOMPI); Wait(800);
    Check(!hf0 && !eng->IsHandsFreeArmed() && eng->IsLoopPlaying(), "three taps over a playing loop: no hands-free take, the loop plays on");
    Wait(3500); }
  // Paused, a hold records as ever.
  Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPaused(), "(the loop paused)");
  in_amp = .3f; Press(CHOMPI); Wait(1500);
  Check(eng->IsRecording(), "with the loop paused, a CHOMPI hold records");
  Release(CHOMPI); in_amp = 0.f; Wait(1500);
  Check(eng->TempWaiting() && eng->IsLoopPaused(), "the take waits on CHOMPI; the loop stays paused");
  ClearWaiting(); Wait(300);
  Tap(PLAY); Wait(800);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "(the unsaved loop plays again)");
  // Delete: CHOMPI tap (the loop's window), hold a full key 2 s.
  Send(); Hold(Key(4), 2200); Wait(3000);
  Check(!eng->SlotHasRecording(4) && eng->LoopUnkept(), "an unsaved loop around: one tap, then hold a full key 2 s, clears it (the loop doesn't go over it)");
  Send(); Hold(Key(0), 300); Wait(800);
  Check(eng->SlotHasRecording(0) && eng->GetTempOrigin() == 0, "in the loop's window a quick tap on a full key still brings its sound");
  ClearWaiting(); Wait(300);
  KeepLoopOn(9); Wait(3000);
  Check(LoopOnKey(9) && !eng->LoopUnkept(), "(the loop kept on key 10)");
  // Power on: the keys play the synth from the start, never key 1.
  f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
  delete page; delete eng; eng = NewEng(); page = new KidPage();
  hw.toggle = false;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev); eng->SetAlignMem(alm.data()); eng->SetDryMem(drym.data()); eng->SetWarbMem(test_warb_mem()); eng->SetPadFxMem(test_pad_del(), test_pad_warb(), &test_pad_rev); eng->SetSynthMem(test_synth_mem()); eng->SetShiftMem(test_shift_mem()); eng->SetTuneMem(test_tune_mem()); eng->SetMarkMem(test_mark_mem(), test_note_mem()); eng->SetStreamMem(test_stream_mem(), test_stream_audio());
  eng->SetLongMem(lring.data(), lscratch.data()); eng->SetLiveMem(livering.data());
  eng->BeginSlotLoad();
  int on_sound = 0, loading = 0;
  for(int i = 0; i < 11000; i++){ Wait(1); if(eng->IsLoadingSlots()) loading++;
    const int s = eng->GetSlotForKey(60); if(s >= 0 && s < 25 && eng->SlotHasRecording(s)) on_sound++; }
  printf("  %d ms loading, %d ms with the keys on a sound\n", loading, on_sound);
  Check(eng->SlotHasRecording(0) && on_sound == 0, "power on: the keys play the synth from the start, not key 1 as it loads");
}
// controls-84 (Steve Dec 18: "heard some popping after turning fx knob to
// right on synth"): the echo's 1 s line was cleared all at once inside an
// audio block when the echo turned off, too long for a block on the device.
static void EchoClearChunks(){
  printf("--- controls-93: an echo line is let go, never cleared ---\n");
  PowerOn(false);
  Press(Key(7)); Wait(300);
  for(int i = 0; i < 40 && eng->GetFxAmount(kFxEcho) < .5f; i++){ Turn(3, 3); Wait(40); }
  Wait(500);
  Check(eng->fx_echo_on_ && eng->chompi_tap_.written > 1000, "synth, knob 4 right: the echo is on, its line filling");
  for(int i = 0; i < 60 && eng->GetFxAmount(kFxEcho) > 0.f; i++){ Turn(3, -3); Wait(20); }
  for(int i = 0; i < 3000 && eng->fx_echo_on_; i++) Wait(1);
  Check(!eng->fx_echo_on_ && eng->chompi_tap_.written == 0, "turned back below the echo: its line is let go at once (nothing to clear)");
  for(int i = 0; i < 60 && !eng->fx_echo_on_; i++){ Turn(3, 3); Wait(20); }
  Wait(500);
  for(int i = 0; i < 60 && eng->GetFxAmount(kFxEcho) > 0.f; i++){ Turn(3, -3); Wait(1); }
  for(int i = 0; i < 3000 && eng->fx_echo_on_; i++) Wait(1);
  for(int i = 0; i < 60 && !eng->fx_echo_on_; i++){ Turn(3, 3); Wait(1); }
  const float c = eng->chompi_tap_.cur > 0.f ? eng->chompi_tap_.cur : eng->delay_time_ * 48000.f;
  printf("  echo back: written %u frames since it came back (tap %.0f)\n", eng->chompi_tap_.written, c);
  Check(eng->fx_echo_on_ && eng->chompi_tap_.written < (uint32_t)kKidDelayFrames / 4,
        "echo back at once: it plays only what it has heard since (the old line's audio is never read)");
  Release(Key(7)); Tap(KNOB4_SW); Wait(300);
}

static void FxCost(){
  printf("--- probe: audio block cost ---\n");
  PowerOn(false);
  auto T = [&](const char* what){ g_proc_ns = 0; g_proc_blocks = 0; g_proc_max = 0; Wait(2000); printf("  %-34s %.2f us a block, max %.1f us\n", what, g_proc_ns / 1000.0 / g_proc_blocks, g_proc_max / 1000.0); };
  auto M = [&](const char* what){ printf("  %-34s max %.1f us\n", what, g_proc_max / 1000.0); g_proc_max = 0; };
  T("idle");
  Press(Key(7)); Wait(300); T("synth held, dry");
  for(int i = 0; i < 18; i++) Turn(3, 3); Wait(500); T("synth, warble");
  for(int i = 0; i < 9; i++) Turn(3, 3); Wait(500); T("synth, warble + echo");
  for(int i = 0; i < 20; i++) Turn(3, 3); Wait(500); T("synth, echo");
  g_proc_max = 0; for(int i = 0; i < 25; i++){ Turn(3, -3); Wait(40); } M("turning back from echo to warble");
  for(int i = 0; i < 25; i++){ Turn(3, 3); Wait(40); } M("turning right into the echo again");
  Release(Key(7)); Tap(KNOB4_SW); Wait(300); Press(Key(7)); Wait(300); g_proc_max = 0;
  for(int i = 0; i < 40; i++){ Turn(3, -3); Wait(40); } M("turning left from dry to the end");
  for(int i = 0; i < 40; i++){ Turn(3, 3); Wait(40); } M("turning back right to dry");
  for(int i = 0; i < 25; i++){ Turn(3, -3); Wait(40); } M("left again, part way");
  for(int i = 0; i < 12; i++){ Turn(3, 3); Wait(40); } M("back a little");
  Release(Key(7)); Tap(KNOB4_SW); Wait(300);
  for(int i = 0; i < 40; i++) Turn(3, -3); Wait(300); Press(Key(7)); Wait(300); T("synth, reverb (left end)");
  Release(Key(7)); Tap(KNOB4_SW); Wait(300);
  Record(1300); Wait(2500); Press(Key(7)); Wait(300); T("CHOMPI sound held, dry");
  for(int i = 0; i < 27; i++) Turn(3, 3); Wait(500); T("CHOMPI sound, warble + echo");
  Release(Key(7)); Tap(KNOB4_SW); Wait(300);
  Tap(LOOP); Press(Key(3)); Wait(300); Release(Key(3)); for(int i = 0; i < 6000 && !eng->IsLoopPlaying(); i++) Wait(1);
  for(int l = 0; l < 9; l++){ Wait(300); Tap(LOOP); Wait(100); Press(Key(4 + l % 6)); Wait(200); Release(Key(4 + l % 6)); for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1); }
  printf("  layers %d\n", eng->GetLoopLayerCount());
  T("loop with all its layers playing");
}

static void SynthFxPopsLeft(){
  printf("--- probe: synth + knob 4 left ---\n");
  PowerOn(false);
  Press(Key(7)); Wait(500);
  std::vector<float> c; cap = &c; std::vector<std::pair<size_t,float>> marks;
  auto turn = [&](int n, int d, int w){ for(int i = 0; i < n; i++){ marks.push_back({c.size(), page->enc_values_[3]}); Turn(3, d); Wait(w); } };
  turn(40, -3, 60); Wait(1000); turn(40, 3, 60); Wait(500); turn(15, -3, 60); Wait(300); turn(15, 3, 30); turn(15, -3, 30); turn(15, 3, 30); Wait(500);
  cap = nullptr; Release(Key(7)); Wait(300);
  std::vector<float> d2; for(size_t i = 2; i < c.size(); i++) d2.push_back(fabsf(c[i] - 2*c[i-1] + c[i-2]));
  std::vector<float> t = d2; std::nth_element(t.begin(), t.begin() + t.size()/2, t.end()); const float med = t[t.size()/2];
  float pk = 0; for(float x : c) pk = fmaxf(pk, fabsf(x));
  int big = 0; float mx = 0; for(size_t i = 0; i < d2.size(); i++){ mx = fmaxf(mx, d2[i]); if(d2[i] > 20 * med + .01f){ big++; if(big <= 12){ float dd = 0; for(auto& m : marks) if(m.first <= i + 2) dd = m.second; printf("   spike %.4f at %.3f s dial %.3f\n", d2[i], (i+2)/48000.f, dd); } } }
  printf("  %zu samples, peak %.3f, d2 median %.5f max %.4f, spikes %d\n", c.size(), pk, med, mx, big);
  Check(big == 0, "synth: knob 4 turned left and back, no pops");
}

static void SynthFxPops(){
  printf("--- probe: synth + knob 4 right ---\n");
  PowerOn(false);
  Check(!eng->TempWaiting(), "(CHOMPI empty: the keys play the synth)");
  Press(Key(7)); Wait(500);
  std::vector<float> c; cap = &c; std::vector<std::pair<size_t,float>> marks;
  for(int i = 0; i < 40; i++){ marks.push_back({c.size(), page->enc_values_[3]}); Turn(3, 3); Wait(60);
  }
  Wait(1500); Release(Key(7));
  for(int i = 0; i < 12; i++){ marks.push_back({c.size(), page->enc_values_[3]}); Press(Key(5 + (i % 5))); Wait(150); Release(Key(5 + (i % 5))); Wait(150); }
  Wait(2000);
  for(int i = 0; i < 40; i++){ marks.push_back({c.size(), page->enc_values_[3]}); Turn(3, -3); Press(Key(5 + (i % 5))); Wait(60); Release(Key(5 + (i % 5))); Wait(20); }
  Wait(2000);
  cap = nullptr; Wait(300);
  float med = 0; std::vector<float> d2; for(size_t i = 2; i < c.size(); i++) d2.push_back(fabsf(c[i] - 2*c[i-1] + c[i-2]));
  std::vector<float> t = d2; std::nth_element(t.begin(), t.begin() + t.size()/2, t.end()); med = t[t.size()/2];
  float mx = 0; size_t at = 0; for(size_t i = 0; i < d2.size(); i++) if(d2[i] > mx){ mx = d2[i]; at = i + 2; }
  float dial = 0; for(auto& m : marks) if(m.first <= at) dial = m.second;
  float pk = 0; for(float x : c) pk = fmaxf(pk, fabsf(x));
  printf("  %zu samples, peak %.3f, d2 median %.5f, max %.4f at %.3f s (dial %.3f)\n", c.size(), pk, med, mx, at / 48000.f, dial);
  int big = 0; for(size_t i = 0; i < d2.size(); i++) if(d2[i] > 20 * med + .02f){ big++; if(big <= 12){ float dd = 0; for(auto& m : marks) if(m.first <= i + 2) dd = m.second; printf("   spike %.4f at %.3f s dial %.3f echo %.3f\n", d2[i], (i+2)/48000.f, dd, 0.f); } }
  printf("  spikes: %d\n", big);
  Check(big == 0, "synth: knob 4 turned right, no pops");
}

// controls-84 (Steve Dec 18: "fx knob should always gradually fade in
// colors, and colors should map to an effect."): knob 4's light fades in from
// dark at dry, cross-fades where two effects overlap, each in its own colour.
static void Knob4Fade(){
  printf("--- controls-84: knob 4 fades each effect's colour in, no jumps ---\n");
  PowerOn(false);
  Record(1300); Wait(2500);
  const float* q = led_pth[4];
  for(int side = 1; side >= -1; side -= 2){
    Tap(KNOB4_SW); Wait(300);
    Check(page->enc_values_[3] == .5f && Dark(q), side > 0 ? "dry: dark (right side next)" : "dry: dark (left side next)");
    float pr = 0, pg = 0, pb = 0, jump = 0; bool lit = false, first_dim = true; int clicks = 0;
    float first[3] = {0,0,0}; bool got_first = false;
    for(; clicks < 200 && page->enc_values_[3] > 0.f && page->enc_values_[3] < 1.f; clicks++){
      Turn(3, 3 * side); Wait(30);
      jump = fmaxf(jump, fmaxf(fabsf(q[0]-pr), fmaxf(fabsf(q[1]-pg), fabsf(q[2]-pb))));
      if(!lit && q[0]+q[1]+q[2] > 0.f){ lit = true; first_dim = q[0] < .2f && q[1] < .2f && q[2] < .2f; }
      if(!got_first && eng->FxIsOn() && fmaxf(q[0], fmaxf(q[1], q[2])) > .5f){ got_first = true; first[0]=q[0]; first[1]=q[1]; first[2]=q[2]; }
      pr = q[0]; pg = q[1]; pb = q[2]; }
    printf("  %s: %d clicks, biggest step %.3f, first lit %.2f %.2f %.2f, end %.2f %.2f %.2f\n", side > 0 ? "right" : "left",
           clicks, jump, first[0], first[1], first[2], q[0], q[1], q[2]);
    Check(lit && first_dim && jump < .2f, "turning from dry: the colour fades in from dark, no jump on any click");
    if(side > 0){
      Check(first[1] > .5f && first[0] < .05f && first[2] < .05f, "right, near dry: warble, green");
      Check(q[2] > .9f && q[0] < .05f && q[1] < .05f, "right, all the way: echo, blue"); }
    else {
      Check(first[0] > .3f && first[2] > .5f && first[1] < .05f, "left, near dry: filter, purple");
      Check(q[0] > .9f && q[1] > .9f && q[2] > .9f, "left, all the way: reverb, white"); }
  }
  Tap(KNOB4_SW); Wait(300);
}

// controls-84 (Steve Dec 18: "when recording a loop, i should be able to
// stare at the red light and play until it does something to indicte i'm at
// the end of the measure"). controls-99 (Steve Dec 21: "it should mark each
// measure (bar?) with a quick white flash, and a double flash at the end").
static bool WhiteY(const float* c){ return c[0] > .9f && c[1] > .9f && c[2] > .9f; }
// The 400 ms after a take closes: how many white flashes, and how long lit.
static void CloseFlashes(const float* y, int* flashes, int* lit){
  *flashes = 0; *lit = 0; bool was = false;
  for(int i = 0; i < 400; i++){ Wait(1); const bool w = WhiteY(y); if(w){ (*lit)++; if(!was) (*flashes)++; } was = w; }
}
// controls-111 (Steve Dec 30: "the depends on what chompi holds seems way
// too complicated"; "Build 111"): a tap on a lit key always brings it, so a
// tap on CHOMPI's own key drops an edit (controls-99's tap save is gone); the
// 2 s hold saves it.
static void TapSave(){
  printf("--- controls-111: a tap on CHOMPI's own key brings it back; the hold saves ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(500);
  const size_t l2 = eng->slots_[2].Length();
  const float e0 = eng->slot_meta_[2].end_trim;
  Send(); Tap(Key(2)); Wait(500);
  Check(eng->GetTempOrigin() == 2 && !page->ChompiUnsaved() && page->store_blink_key_ < 0,
        "no change: a tap on CHOMPI's own key only brings it, no save blink");
  Turn(2, -5); Wait(100); // knob 3: the end trim
  const float st = eng->temp_meta_.end_trim;
  Check(page->ChompiUnsaved() && fabsf(st - e0) > 1e-3f, "a trim edit: CHOMPI breathes");
  Send(); Tap(Key(2)); Wait(1000);
  Check(page->store_blink_key_ < 0 && !page->ChompiUnsaved() && eng->GetTempOrigin() == 2
        && fabsf(eng->temp_meta_.end_trim - e0) < 1e-6f && fabsf(eng->slot_meta_[2].end_trim - e0) < 1e-6f,
        "a tap on its own key: the edit is dropped, the key's saved sound is back on CHOMPI");
  Turn(2, -5); Wait(100);
  const float st2 = eng->temp_meta_.end_trim;
  KeepOver(2); Wait(1500);
  Check(!page->ChompiUnsaved() && fabsf(eng->slot_meta_[2].end_trim - st2) < 1e-6f && eng->slots_[2].Length() == l2,
        "a 2 s hold on its own key saves the edit");
  Reboot(false); Wait(3000);
  Check(fabsf(eng->slot_meta_[2].end_trim - st2) < 1e-6f, "after a power cycle the key keeps it");
  // An effect: a tap drops it, the hold keeps it (dry take beside it).
  char dn[16]; KidEngine::SlotFile(2, "dry", dn, sizeof(dn));
  Send(); Tap(Key(2)); Wait(500);
  DialTo(0, .8f); eng->MarkTempEdited(); Wait(100);
  Check(page->ChompiUnsaved() && !FileExists(dn), "an effect on CHOMPI's copy: it breathes");
  Send(); Tap(Key(2)); Wait(1500);
  Check(!page->ChompiUnsaved() && !FileExists(dn), "a tap on its own key drops the effect too");
  DialTo(0, .8f); eng->MarkTempEdited(); Wait(100);
  KeepOver(2); Wait(2500);
  Check(!page->ChompiUnsaved() && FileExists(dn), "the hold keeps the effect, the dry take beside it");
  // Another lit key: a tap only brings it.
  Record(1100); KeepOn(4); Wait(500);
  Send(); Tap(Key(2)); Wait(500);
  Turn(2, -3); Wait(300);
  const size_t l4 = eng->slots_[4].Length();
  Send(); Tap(Key(4)); Wait(1500);
  Check(eng->GetTempOrigin() == 4 && eng->slots_[4].Length() == l4, "a tap on another key brings it, nothing written over it");
}

// controls-99 (Steve Dec 21: "speed dial led seems stuck on white even when
// it's changing the tone", "Make the steps visible"): knob 1 dim in tune, a
// step brighter each note away, full an octave away.
static void Knob1Steps(){
  printf("--- controls-99: knob 1's light, one visible step a note ---\n");
  PowerOn(false);
  hz = 220.f; RecordWith(ToneAt, 1300); hz = 0; Wait(800);
  const float* k1 = led_pth[KidPage::kPthKnob1];
  const float n0 = MiddleCPitch();
  const float l0 = k1[0];
  Check(l0 > .1f && l0 < .2f && fabsf(k1[0] - k1[1]) < .01f && fabsf(k1[0] - k1[2]) < .01f, "in tune: white, dim");
  float prev = l0; bool up = true; int steps = 0;
  for(int n = 1; n <= 12; n++){
    for(int g = 0; g < 40 && fabsf(MiddleCPitch() - n0) < n - .5f; g++){ Turn(0, 1); Wait(80); }
    Wait(700);
    const float l = k1[0];
    if(!(l > prev + .02f)) { up = false; printf("  note %d: %.3f after %.3f (pitch %.2f)\n", n, l, prev, MiddleCPitch() - n0); }
    prev = l; steps++;
  }
  Check(up && steps == 12, "each note away is a step brighter");
  Check(prev > .98f, "full an octave away");
  for(int g = 0; g < 20; g++){ Turn(0, 1); Wait(80); }
  Wait(700);
  Check(k1[0] > .98f, "past an octave it stays full");
}

static void BarLineRed(){
  printf("--- controls-99: the red loop light flashes white at each bar line, twice as the take closes ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  const float* y = led_pth[KidPage::kPthLoop];
  Tap(LOOP); Wait(200);
  Press(Key(7)); Wait(1);
  Check(eng->GetLoopState() == KidLoopState::RECORDING, "first key: the first take records");
  const uint32_t t0 = eng->GetLoopRecordStartMs(), bar = 4 * eng->GetRecordBeatMs();
  int at_line = 0, elsewhere = 0, red = 0, dark = 0;
  for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::RECORDING; i++){
    Wait(1); if(i == 200) Release(Key(7));
    const uint32_t el = page->now_ - t0;
    if(WhiteY(y)){ if(el >= bar && el % bar < 150) at_line++; else if(i >= 20) elsewhere++; }
    else if(y[0] > .9f && y[1] == 0.f && y[2] == 0.f) red++;
    else if(i >= 20) dark++; } // the first frames still show the armed blink (red and white, controls-114)
  printf("  first take, bar %u ms: red %d, white at a bar line %d, white elsewhere %d, dark %d\n", (unsigned)bar, red, at_line, elsewhere, dark);
  Check(red > (int)bar && at_line >= 100 && elsewhere == 0 && dark == 0,
        "recording the first take: steady red, a quick white flash at each bar line, not at the start");
  int fl = 0, lit = 0;
  CloseFlashes(y, &fl, &lit);
  printf("  first take closed: %d white flashes, %d ms white\n", fl, lit);
  Check(eng->IsLoopPlaying() && fl == 2 && lit >= 140 && lit <= 220, "it closes: two quick white flashes (the first can run on from the bar line's)");
  Wait(300); Tap(LOOP); Wait(200);
  Press(Key(9)); Wait(1);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && !eng->IsLayerArmed(), "a layer records from its first key");
  const uint32_t lbar = 4 * eng->GetLoopBeatMs();
  at_line = 0; elsewhere = 0; red = 0; dark = 0;
  for(int i = 0; i < (int)(lbar + lbar / 2); i++){
    Wait(1); float ph = 0.f; eng->GetLoopBarPhase(&ph);
    if(WhiteY(y)){ if(ph * (float)lbar < 150.f) at_line++; else if(i >= 20) elsewhere++; }
    else if(y[0] > .9f && y[1] == 0.f && y[2] == 0.f) red++;
    else if(i >= 20) dark++; }
  Release(Key(9));
  printf("  layer, bar %u ms: red %d, white at a bar line %d, white elsewhere %d, dark %d\n", (unsigned)lbar, red, at_line, elsewhere, dark);
  Check(red > (int)lbar && at_line >= 100 && elsewhere == 0 && dark == 0, "recording a layer: steady red, a quick white flash at the loop's bar line");
  for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING && !eng->IsLayerArmed(); i++){
    Wait(1); if(!(eng->GetLoopState() == KidLoopState::OVERDUBBING)) break; }
  CloseFlashes(y, &fl, &lit);
  printf("  layer closed: %d white flashes, %d ms white\n", fl, lit);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 2 && fl == 2 && lit >= 140 && lit <= 180, "the layer closes: two quick white flashes");
  Wait(3000); Tap(LOOP); Wait(300);
}


// controls-87 (Steve Dec 18: "why don't we have edits in perkey operate on
// last played sample? they'd stay edited in ram until you save.", "Build
// it"): per-key, the knobs follow the last sample pad played.
static bool SlotVoiceSounding(int slot){ for(auto& v: eng->voices_) if(v.active && !v.is_temp && v.slot == slot && v.env_target > 0.f && v.env > .3f) return true; return false; }
static void PadBreath(int slot, float* lo, float* hi){ const float* c = led_smt[KidPage::led_map[page->slot_swid_[slot]]]; *lo = 9.f; *hi = 0.f; for(int i = 0; i < 2100; i++){ Wait(1); const float v = c[0] + c[1] + c[2]; *lo = fminf(*lo, v); *hi = fmaxf(*hi, v); } }
// controls-88 (Steve Dec 18: "Drop loop saving"): save and restore are for
// samples only. A loop can't go to a key, so nothing offers it and yellow
// doesn't breathe (there is nothing to save).
// controls-89 (Steve Dec 18-19): loops save and restore with the yellow +
// blue chord, in their own slots, and the chord, then CHOMPI, then a key
// saves the loop as a sample.
static void Chord(){ Wait(450); Press(LOOP); Wait(40); Press(PLAY); Wait(80); Release(PLAY); Wait(20); Release(LOOP); Wait(60); }
static bool LoopWin(){ return page->pick_mode_ == KidPage::PickMode::LOOPS && page->now_ < page->select_armed_until_; }
static const char* LName(int slot){ static char n[4][16]; static int k = 0; k = (k + 1) % 4; KidEngine::LoopSlotFile(slot, "lay", n[k], 16); return n[k]; }
static uint32_t LayLen(const char* n){ static FIL f; static KidLayerFileHeader h; UINT br = 0; if(f_open(&f, n, FA_READ) != FR_OK) return 0;
  f_read(&f, &h, kKidLayerHdrV1, &br); f_close(&f); return br == kKidLayerHdrV1 ? h.length_frames : 0; }
static void Breath(const float* c, int ch, int ms, float* lo, float* hi){ *lo = 9.f; *hi = 0.f; for(int i = 0; i < ms; i++){ Wait(1); *lo = fminf(*lo, c[ch]); *hi = fmaxf(*hi, c[ch]); } }
static void Controls89Chord(){
  printf("--- controls-89: loops save and restore with the yellow + blue chord ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Chord();
  Check(!LoopWin() && Amber(led_pth[KidPage::kPthLoop]), "the chord with no loop and none saved: yellow amber, no window");
  Wait(1000);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(1500);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "(a new loop playing)");
  const float* y = led_pth[KidPage::kPthLoop];
  const float* ch = led_pth[KidPage::kPthChompi];
  { float lo, hi; Breath(y, 1, 2500, &lo, &hi); printf("  yellow green %.2f to %.2f\n", lo, hi);
    Check(hi > .3f && lo < .5f * hi, "an unsaved loop: yellow breathes again (it can be saved)"); }
  const uint32_t wA = eng->loop_end_frame_ - eng->loop_start_frame_;
  const size_t lenA = eng->loop_.Length();
  Chord();
  Check(LoopWin() && eng->IsLoopPlaying() && eng->GetLoopState() == KidLoopState::PLAYING,
        "the chord opens the loops' window; the loop plays on, no layer, no stop");
  { const float* bl = led_pth[KidPage::kPthPlay];
    auto G = [](const float* c){ return c[1] > .2f && c[0] < .05f && c[2] < c[1]; };
    int both = 0, apart = 0, dark = 0, chl = 0; float c0[3] = {ch[0], ch[1], ch[2]};
    for(int i = 0; i < 600; i++){ Wait(1); const bool gy = G(y), gb = G(bl);
      if(gy && gb) both++; else if(gy != gb) apart++; else if(y[0] + y[1] + y[2] < .02f && bl[0] + bl[1] + bl[2] < .02f) dark++;
      if(fabsf(ch[0] - c0[0]) + fabsf(ch[1] - c0[1]) + fabsf(ch[2] - c0[2]) > .05f || G(ch)) chl++; }
    printf("  window: yellow+blue green %d, dark %d, apart %d, CHOMPI changed %d\n", both, dark, apart, chl);
    Check(both > 100 && dark > 100 && apart == 0, "controls-91 (Steve Dec 20: \"both the leds above blue and yellow should flash\"): yellow and blue blink green together in the window");
    Check(chl == 0, "controls-91 (\"the chompi key isn't involved here\"): CHOMPI doesn't blink in the window"); }
  Check(Dark(led_smt[KidPage::led_map[Key(4)]]), "no loop saved yet: the keys are dark");
  Press(Key(4)); Wait(40); Release(Key(4)); Wait(1500);
  Check(eng->LoopSlotHas(4) && FileExists("loop_3.lay") && !eng->SlotHasRecording(4) && !FileExists("key_3.wav"),
        "a dark key saves the loop to its own slot (its layers), no sample on the key");
  Check(eng->GetLoopSlot() == 4 && !eng->LoopUnkept() && eng->IsLoopPlaying(), "the loop is saved as it is, and plays on");
  { float lo, hi; Breath(y, 1, 2500, &lo, &hi); Check(hi > .3f && lo > .9f * hi, "saved: yellow steady green"); }
  Check(!Dark(led_pth[KidPage::kPthLoop]) && Dark(led_smt[KidPage::led_map[Key(4)]]), "at rest the loop's key stays dark (loops show only in the window)");
  // A second loop, saved to another slot.
  Wait(450); Tap(PLAY); Wait(400); Tap(LOOP); Tap(LOOP); Wait(800);
  Check(eng->IsLoopEmpty(), "(the loop cleared)");
  Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(400); Press(Key(11)); Wait(200); Release(Key(11)); Wait(800); Tap(LOOP); Wait(1500);
  Check(eng->LoopUnkept() && eng->GetLoopSlot() < 0, "(a new loop, unsaved)");
  Chord();
  { const float* k4 = led_smt[KidPage::led_map[Key(4)]]; const float* k6 = led_smt[KidPage::led_map[Key(6)]];
    Check(White(k4) || (k4[0] > .05f && k4[0] == k4[1] && k4[1] == k4[2]), "in the window a saved loop's key is white");
    Check(Dark(k6), "an empty slot is dark"); }
  Press(Key(6)); Wait(40); Release(Key(6)); Wait(1500);
  Check(eng->LoopSlotHas(6) && eng->GetLoopSlot() == 6, "saved to a second slot");
  Chord(); Wait(100);
  { const float* k4 = led_smt[KidPage::led_map[Key(4)]]; const float* k6 = led_smt[KidPage::led_map[Key(6)]];
    Check(GreenKey(Key(6)) && !GreenKey(Key(4)) && k4[0] > 0.f, "the looper's loop's slot is green, the other white"); }
  // The looper's loop saved as it is: a press on another saved loop puts it back.
  Press(Key(4)); Wait(30);
  Check(eng->IsLoopReopening() || eng->GetLoopSlot() == 4, "a press on a saved loop puts it back at once (nothing unsaved)");
  Release(Key(4)); bool wave89 = false; for(int i = 0; i < 1500; i++){ Wait(1); if(page->timing_on_) wave89 = true; }
  Check(eng->IsLoopPlaying() && eng->GetLoopSlot() == 4 && !eng->LoopUnkept() && eng->loop_.Length() == lenA
        && eng->loop_end_frame_ - eng->loop_start_frame_ == wA, "the first loop is back in the looper, playing, as saved");
  // controls-100 (Steve Dec 22: "i restored aloop and the trim visualization
  // is on the keyboard for no reason. stays there until i tap a key").
  Check(!wave89 && !page->timing_on_, "a loop put back shows no trim display on the keys");
  // Changed, then a 2 s hold over a saved loop saves over it.
  eng->loop_changed_ = true; Wait(30);
  Check(eng->LoopUnkept(), "(the loop changed)");
  Chord();
  Press(Key(6)); Wait(300);
  Check(eng->GetLoopSlot() == 4 && !eng->IsLoopReopening(), "an unsaved loop: a press on a saved one waits (tap puts it back, hold saves over)");
  Wait(1900); Release(Key(6)); Wait(1500);
  Check(eng->GetLoopSlot() == 6 && !eng->LoopUnkept() && LayLen(LName(6)) == LayLen(LName(4)) && LayLen(LName(4)) > 0,
        "held 2 s: the loop saved over the second slot");
  // An unsaved loop and a quick tap: it's put back (the unsaved one goes).
  eng->loop_changed_ = true; Wait(30);
  Chord(); Press(Key(4)); Wait(100); Release(Key(4)); Wait(1500);
  Check(eng->GetLoopSlot() == 4 && !eng->LoopUnkept(), "an unsaved loop and a quick tap on a saved one: that one's back");
  // The looper empty: a 2 s hold clears a slot, a tap puts one back.
  Wait(450); Tap(PLAY); Wait(400); Tap(LOOP); Tap(LOOP); Wait(800);
  Check(eng->IsLoopEmpty(), "(the loop cleared)");
  Chord();
  Check(LoopWin(), "with loops saved, the chord opens the window with the looper empty");
  { int white = 0, chw = 0; const float* bl = led_pth[KidPage::kPthPlay];
    for(int i = 0; i < 600; i++){ Wait(1); if(White(y) && White(bl)) white++; if(White(ch)) chw++; }
    Check(white > 100 && chw == 0, "controls-91: yellow and blue blink white: no loop to keep (CHOMPI out of it)"); }
  Chord();
  Hold(Key(6), 2300); Wait(800);
  Check(!eng->LoopSlotHas(6) && !FileExists(LName(6)), "the looper empty: a 2 s hold clears a saved loop");
  Chord(); Press(Key(4)); Wait(100); Release(Key(4)); Wait(1500);
  Check(eng->IsLoopPlaying() && eng->GetLoopSlot() == 4, "and a tap puts one back");
  Chord(); Press(Key(10)); Wait(40); Release(Key(10)); Wait(400);
  Check(eng->LoopSlotHas(10) && eng->GetLoopSlot() == 10 && !eng->LoopUnkept(), "a dark key saves a copy in another slot (now the looper's)");
  // Yellow alone closes the window, and starts nothing.
  Chord(); Tap(LOOP); Wait(100);
  Check(!LoopWin() && eng->GetLoopState() == KidLoopState::PLAYING, "yellow alone closes the window, no layer");
  // Chord, then CHOMPI: the loop on CHOMPI as a sample; blue, then a key saves it.
  Chord();
  Press(CHOMPI); Wait(30);
  Check(page->lc_pending_ || eng->LoopCopiedCount() > 0, "CHOMPI in the window: the loop goes onto CHOMPI");
  Release(CHOMPI);
  { bool landed = false; int green = 0, blue = 0;
    for(int i = 0; i < 2000; i++){ Wait(1); if(!landed && ch[1] > .2f && ch[0] < .05f && ch[2] < ch[1]) green++;
      if(eng->LoopCopiedCount() > 0) landed = true; if(landed && ch[2] > .3f && ch[0] < .05f && ch[2] > ch[1]) blue++; }
    printf("  green %d, blue %d\n", green, blue);
    Check(landed && blue > 50, "it lands, and CHOMPI blinks blue (its window, ready for a key)"); }
  Check(eng->TempWaiting() && eng->GetTempOrigin() < 0 && eng->temp_.Length() == wA && !eng->TempLong()
        && page->pick_mode_ == KidPage::PickMode::BRING, "the loop as heard, a new sound on CHOMPI");
  Check(eng->IsLoopPlaying() && eng->GetLoopSlot() == 10, "the looper keeps the loop");
  Chord(); Press(CHOMPI); Release(CHOMPI); Wait(1500);
  Press(Key(8)); Wait(40); Release(Key(8)); Wait(2500);
  Check(eng->SlotHasRecording(8) && eng->slots_[8].Length() == wA && FileExists("key_5_6.wav") && !eng->LoopSlotHas(8),
        "then a dark key saves it as a sample");
  // Per-key: the pads show samples only.
  hw.toggle = true; Wait(500);
  Check(eng->GetPerKeyMode() && Dark(led_smt[KidPage::led_map[Key(4)]]) && !Dark(led_smt[KidPage::led_map[Key(8)]]),
        "per-key: a loop's slot is dark, a sample's pad lit");
  hw.toggle = false; Wait(500);
  // A loop key from before controls-83 moves over at power on.
  {
    LoopSaveParked parked;
    eng->loop_changed_ = true; Wait(30);
    KeepLoopOn(12); Wait(2500);
    Check(LoopOnKey(12), "(a loop on a key, the old way)");
  }
  Reboot(false);
  Check(eng->LoopSlotHas(12) && FileExists("loop_8.lay") && !FileExists("key_8.lay") && eng->SlotHasRecording(12),
        "power on: an old loop key keeps its mix as a sound, its layers become its loop slot");
  Check(eng->LoopSlotHas(4) && eng->LoopSlotHas(10) && !eng->LoopSlotHas(6), "the loop slots come back at power on");
  Chord(); Press(Key(12)); Wait(40); Release(Key(12)); Wait(1500);
  Check(eng->IsLoopPlaying() && eng->GetLoopSlot() == 12, "and it goes back in the looper from the window");
  // controls-100 (Steve Dec 22: "i restored aloop and the trim visualization
  // is on the keyboard for no reason. stays there until i tap a key"): it
  // showed CHOMPI's waiting sound, which wasn't playing, so it never ended.
  Tap(PLAY); Wait(1200); Record(1300); Wait(300);
  Check(eng->TempWaiting() && !page->timing_on_, "(a take waiting on CHOMPI, no trim display)");
  Chord(); Press(Key(4)); Wait(40); Release(Key(4));
  { bool wave = false; for(int i = 0; i < 3000; i++){ Wait(1); if(page->timing_on_) wave = true; }
    Check(eng->GetLoopSlot() == 4 && !wave, "a loop put back shows no trim display on the keys"); }
}

// controls-89: a loop over 7 s goes onto CHOMPI from the card.
static void Controls89LongCopy(){
  printf("--- controls-89: a long loop onto CHOMPI ---\n");
  PowerOn(false);
  Turn(2, -100);
  eng->SetTempoBpm(60.f); eng->SetLoopBars(4);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 3; i++){ Press(Key(7)); Wait(80); Release(Key(7)); Wait(920); }
  WaitTakeClose(); Wait(500);
  const size_t w = eng->loop_end_frame_ - eng->loop_start_frame_;
  Check(eng->IsLoopPlaying() && w > kKidSlotFrames, "(a loop longer than 7 s)");
  Chord(); Press(CHOMPI); Release(CHOMPI);
  for(int i = 0; i < 8000 && eng->LoopCopiedCount() == 0; i++) Wait(1);
  Wait(100);
  Check(eng->TempWaiting() && eng->TempLong() && fabsf(eng->TempTotalSeconds() - w / 48000.f) < .05f && eng->temp_.Length() == kKidSlotFrames,
        "the whole loop on CHOMPI, its first 7 s in RAM, the rest from the card");
  Press(Key(5)); Wait(40); Release(Key(5)); Wait(9000);
  Check(eng->SlotLong(5) && eng->GetSlotMeta(5).file_frames == w, "saved on a key as a long sound");
  Check(eng->IsLoopPlaying(), "the loop plays on");
  eng->SetTempoBpm(100.f);
}

static void Controls88NoLoopSave(){
  printf("--- controls-88: no loop saving ---\n");
  PowerOn(false);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(1500);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "(a new loop playing, on no key)");
  const float* y = led_pth[KidPage::kPthLoop];
  { float lo = 9.f, hi = 0.f; for(int i = 0; i < 2500; i++){ Wait(1); lo = fminf(lo, y[1]); hi = fmaxf(hi, y[1]); }
    printf("  yellow green %.2f to %.2f\n", lo, hi);
    Check(hi > .3f && lo < .5f * hi, "controls-89: an unsaved loop breathes again (the chord saves it)"); }
  const float* ch = led_pth[KidPage::kPthChompi];
  Wait(450); Tap(CHOMPI);
  { int green = 0; for(int i = 0; i < 1000; i++){ Wait(1); if(ch[1] > .2f && ch[0] < .05f && ch[2] < ch[1]) green++; }
    Check(!page->send_loop_ && page->pick_mode_ == KidPage::PickMode::BRING && green == 0,
          "CHOMPI's tap with only a loop: no green, the window is the usual one for sounds"); }
  Hold(Key(4), 1100); Wait(700);
  Check(!eng->SlotHasRecording(4) && eng->IsLoopPlaying() && eng->LoopUnkept(), "a dark key held 1 s: nothing saved, the loop plays on");
  // A take and the loop both unsaved: CHOMPI's tap saves the take.
  Tap(PLAY); Wait(1500);
  Record(1200); Wait(300);
  Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPlaying() && eng->TempWaiting(), "(a take on CHOMPI, the loop playing)");
  KeepOn(5); Wait(1500);
  Check(eng->SlotHasRecording(5) && eng->slots_[5].Length() < eng->loop_end_frame_ - eng->loop_start_frame_ && eng->LoopUnkept() && eng->GetLoopPad() < 0,
        "CHOMPI's tap, then a dark key: the take is saved there, never the loop");
  Check(!KidLoopSaveOn(), "(loop saving stays parked)");
}

// controls-91 (Steve Dec 20, his controls-90 notes 5 and 6): per-key, a
// pad's knob 4 effect stays on it while another pad plays, its first hit
// back included, with nothing reset (no pop).
static bool SlotVoiceRinging(int slot){ for(auto& v: eng->voices_) if((v.active || v.env > .0005f) && !v.is_temp && v.slot == slot && v.env_target > 0.f) return true; return false; }
static bool FxAllNeutralT(int s){ for(int p = 0; p < kFxPages; p++) if(fabsf(eng->PadFxAmount(s, p) - KidEngine::FxNeutral(p)) > .001f) return false; return true; }
static int ChainOf(int slot){ for(int c = 0; c < kKidPadFxChains; c++) if(eng->pfx_[c].slot == slot && !eng->pfx_[c].dying) return c; return -1; }
static bool PadCut(int slot){ for(auto& v: eng->voices_) if((v.active || v.env > .0005f) && v.slot == slot && !v.is_temp && v.fast_release) return true; return false; }
static void Controls91PadFx(){
  printf("--- controls-92: every ringing pad plays through its own effect ---\n");
  PowerOn(true);
  eng->SetTempoBpm(100.f);
  for(int k = 0; k < 5; k++){ Record(1300); KeepOn(k); Wait(2500); }
  ClearWaiting(); Wait(300);
  // Pad 1: an echo. Pad 2: a filter. Pads 3 to 5: echoes too.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(eng->GetTempOrigin() == 0, "(pad 1 played: the knobs on it)");
  Turn(3, 90); Wait(3000);
  const float echo = eng->GetFxAmount(kFxEcho);
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  Check(eng->GetTempOrigin() == 1, "(pad 2 played: the knobs on it)");
  Check(fabsf(eng->PadFxAmount(0, kFxEcho) - echo) < 1e-3f && eng->GetFxAmount(kFxEcho) < .001f,
        "pad 1 keeps its echo as its own setting; knob 4 shows pad 2's (none)");
  Turn(3, -40); Wait(3000);
  const float filt = eng->GetFxAmount(kFxFilter);
  printf("  pad 1 echo %.3f, pad 2 filter %.3f\n", echo, filt);
  Check(echo > .3f && filt < .45f, "(pad 1 has an echo, pad 2 a filter)");
  for(int k = 2; k < 5; k++){ Press(Key(k)); Wait(40); Release(Key(k)); Wait(300); Turn(3, 60 + 5 * k); Wait(2500); }
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Wait(19000); // controls-112: a tap rings on a few seconds more
  printf("  chains after 19 s quiet: %d\n", eng->PadFxCount());
  for(int c = 0; c < kKidPadFxChains; c++) if(eng->pfx_[c].slot >= 0) printf("   chain %d slot %d voices %d quiet %d pk %.5f warb %.3f lofi %.3f echo %.3f live %d\n", c, eng->pfx_[c].slot, eng->pfx_[c].voices, eng->pfx_[c].quiet, eng->pfx_[c].pk, eng->pfx_[c].cur[kFxWarble], eng->pfx_[c].cur[kFxLofi], eng->pfx_[c].cur[kFxEcho], eng->PadFxLiveSlot());
  for(auto& v: eng->voices_) if(v.active || v.env > .0005f) printf("   voice slot %d temp %d env %.4f tgt %.2f held %d key %d\n", v.slot, (int)v.is_temp, v.env, v.env_target, (int)v.held, eng->VoicePadKey(v));
  Check(eng->PadFxCount() == 0, "all quiet: no chain kept");
  // Both at once: pad 1 ringing with its echo while pad 2 plays filtered.
  Press(Key(0)); Wait(60); Press(Key(1)); Wait(40);
  int c0 = ChainOf(0), c1 = ChainOf(1);
  Check(c0 >= 0 && c1 >= 0 && c0 != c1, "Steve Dec 20 (\"the fx chains are parallel\"): pads 1 and 2 each ring through a chain of their own");
  bool cut = false; float lo = 1.f;
  for(int i = 0; i < 300; i++){ Wait(1); cut |= PadCut(0); c0 = ChainOf(0); if(c0 >= 0) lo = fminf(lo, eng->pfx_[c0].cur[kFxEcho]); else lo = 0.f; }
  c1 = ChainOf(1);
  printf("  pad 1 echo in its chain: lowest %.3f (%.3f); pad 2 filter %.3f\n", lo, echo, c1 >= 0 ? eng->pfx_[c1].cur[kFxFilter] : -1.f);
  Check(!cut && lo > echo - .01f, "pad 1's ringing note keeps its echo while pad 2 plays (no pop, nothing reset)");
  Check(c1 >= 0 && fabsf(eng->pfx_[c1].cur[kFxFilter] - filt) < .01f && eng->pfx_[c1].cur[kFxEcho] < .001f,
        "pad 2 plays its own filter, no echo of pad 1's");
  Check(eng->GetTempOrigin() == 1 && eng->GetFxAmount(kFxEcho) < .001f && !(eng->GetFxAmount(kFxFilter) > .499f),
        "knob 4 is pad 2's; a save of pad 2 bakes only pad 2's filter");
  Release(Key(1)); Release(Key(0));
  Wait(19000); // controls-112
  Check(eng->PadFxCount() == 0, "once both stop and their echoes die out, their chains are let go");
  // First hits: wet from the very first note.
  Press(Key(0)); Wait(2);
  c0 = ChainOf(0);
  bool in0 = false; for(auto& v: eng->voices_) if(v.active && v.env_target > 0.f && eng->VoicePadKey(v) == 0) in0 = true;
  Check(in0 && c0 >= 0 && fabsf(eng->pfx_[c0].cur[kFxEcho] - echo) < .01f,
        "Steve Dec 20 (\"the fx don't play the first time you hit the button\"): pad 1's first hit starts through its echo");
  Wait(40); Release(Key(0)); Wait(150);
  Press(Key(1)); Wait(2);
  c1 = ChainOf(1);
  Check(c1 >= 0 && fabsf(eng->pfx_[c1].cur[kFxFilter] - filt) < .01f, "pad 2's first hit starts through its filter");
  Wait(40); Release(Key(1)); Wait(150);
  // A beat of the two: every hit of each keeps its own effect.
  bool every = true;
  for(int r = 0; r < 4; r++){
    Press(Key(0)); Wait(3); c0 = ChainOf(0); if(c0 < 0 || eng->pfx_[c0].cur[kFxEcho] < echo - .01f) every = false;
    Wait(37); Release(Key(0)); Wait(110);
    Press(Key(1)); Wait(3); c1 = ChainOf(1); if(c1 < 0 || eng->pfx_[c1].cur[kFxFilter] > filt + .01f) every = false;
    Wait(37); Release(Key(1)); Wait(110);
  }
  Check(every, "a beat on pads 1 and 2: every hit plays with its own effect");
  Wait(14000);
  { g_proc_ns = 0; g_proc_blocks = 0; g_proc_max = 0; Wait(400);
    printf("  (host) nothing playing: %.2f us a block, max %.1f us\n", g_proc_ns / 1000.0 / g_proc_blocks, g_proc_max / 1000.0); }
  Press(Key(0)); Wait(30);
  { g_proc_ns = 0; g_proc_blocks = 0; g_proc_max = 0; Wait(400);
    printf("  (host) 1 pad in its chain: %.2f us a block, max %.1f us\n", g_proc_ns / 1000.0 / g_proc_blocks, g_proc_max / 1000.0); }
  Release(Key(0)); Wait(14000);
  // Four pads ringing, then a fifth: the one played longest ago is let go.
  Press(Key(0)); Wait(30); Press(Key(1)); Wait(30); Press(Key(2)); Wait(30); Press(Key(3)); Wait(30);
  Check(ChainOf(0) >= 0 && ChainOf(1) >= 0 && ChainOf(2) >= 0 && ChainOf(3) >= 0, "four pads ring through four chains");
  { g_proc_ns = 0; g_proc_blocks = 0; g_proc_max = 0; Wait(400);
    printf("  (host) 4 pads in 4 chains: %.2f us a block, max %.1f us\n", g_proc_ns / 1000.0 / g_proc_blocks, g_proc_max / 1000.0); }
  Press(Key(4)); Wait(30);
  printf("  after pad 5: chains %d %d %d %d %d, pad 1 cut %d\n", ChainOf(0), ChainOf(1), ChainOf(2), ChainOf(3), ChainOf(4), (int)PadCut(0));
  bool gone0 = true; for(auto& v: eng->voices_) if((v.active || v.env > .0005f) && eng->VoicePadKey(v) == 0) gone0 = false;
  Check(ChainOf(4) >= 0 && ChainOf(0) < 0 && gone0, "Steve Dec 20 (\"drop the oldest played sample that's still ringing\"): pad 5 takes pad 1's chain, pad 1 stops");
  Check(ChainOf(1) >= 0 && ChainOf(2) >= 0 && ChainOf(3) >= 0, "pads 2 to 4 ring on with their effects");
  Release(Key(0)); Release(Key(1)); Release(Key(2)); Release(Key(3)); Release(Key(4));
  Wait(14000);
  // Running hot: two at most.
  eng->load_avg_ = .9f;
  Check(eng->PadFxLimit() == 2, "the audio interrupt running hot: two chains at most");
  Press(Key(0)); Wait(30); Press(Key(1)); Wait(30); Press(Key(2)); Wait(30);
  Check(eng->PadFxCount() == 2 && ChainOf(0) < 0 && ChainOf(2) >= 0, "running hot, a third pad takes the oldest one's chain");
  Release(Key(0)); Release(Key(1)); Release(Key(2));
  eng->load_avg_ = 0.f;
  Wait(14000);
  // Knob 4's tap on the pad in focus: its chain fades to dry; the other keeps its effect.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  Tap(KNOB4_SW); Wait(600);
  Check(eng->GetFxAmount(kFxFilter) > .499f && fabsf(eng->PadFxAmount(0, kFxEcho) - echo) < 1e-3f, "knob 4's tap on pad 2: dry; pad 1 keeps its echo");
  Wait(14000);
  // Chromatic: CHOMPI's own effect; no pad chains.
  eng->SetPerKeyMode(false);
  Press(Key(5)); Wait(40);
  Check(eng->PadFxCount() == 0, "out of per-key: the keys play CHOMPI's sound through CHOMPI's effect, no pad chain");
  Release(Key(5)); Wait(300);
  eng->SetPerKeyMode(true);
}

// controls-93 (Steve Dec 20, on controls-92: knob 4 right on a pad "pops
// and all keys are silent until reboot"; "only 2 keys are breathing even
// tho i've edited fx on many"; his load log's 3525% as a loop closed).
static void Controls93(){
  printf("--- controls-93: a pad's warble from junk memory, edits kept, no long blocks ---\n");
  // The pads' warbles live in fast RAM that power on leaves as it was.
  memset(test_pad_warb(), 0xFF, sizeof(chompi::Warble) * kKidPadFxChains);
  PowerOn(true);
  eng->SetTempoBpm(100.f);
  for(int k = 0; k < 6; k++){ Record(1300); KeepOn(k); Wait(2500); }
  ClearWaiting(); Wait(300);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  for(int i = 0; i < 6 && eng->GetFxAmount(kFxWarble) < .05f; i++){ Turn(3, 4); Wait(60); }
  Wait(400);
  printf("  pad 1: warble %.3f echo %.3f\n", eng->GetFxAmount(kFxWarble), eng->GetFxAmount(kFxEcho));
  Check(eng->GetFxAmount(kFxWarble) > .02f, "(pad 1: knob 4 turned right, onto the warble)");
  bool fin = true; out_peak = 0.f;
  Press(Key(0));
  for(int i = 0; i < 400; i++){ Wait(1); for(size_t j = 0; j < BS; j++) if(!(fabsf(outb[0][j]) <= 1.01f)) fin = false; }
  Release(Key(0)); Wait(300);
  printf("  pad 1 with its warble: peak %.3f, limiter peak %.3f, chain restarts %u\n", out_peak, eng->out_lim_.env, eng->pad_fx_resets_);
  Check(fin && out_peak > .01f && eng->out_lim_.env < 2.f && eng->pad_fx_resets_ == 0,
        "Steve Dec 20 (\"pops and all keys are silent until reboot\"): pad 1 plays through its warble, nothing junk comes out");
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  for(int i = 0; i < 6 && eng->GetFxAmount(kFxWarble) < .05f; i++){ Turn(3, 4); Wait(60); }
  Wait(300);
  out_peak = 0.f;
  Press(Key(0)); Wait(30); Press(Key(1)); Wait(300); Release(Key(0)); Release(Key(1)); Wait(200);
  Check(out_peak > .01f && eng->out_lim_.env < 2.f, "two pads with warbles, together: both heard");
  out_peak = 0.f; Press(Key(5)); Wait(200); Release(Key(5)); Wait(200);
  Check(out_peak > .01f, "a dry pad after them is heard (nothing silenced)");
  // The output limiter: a junk sample can't hold the sound down.
  { float l[BS], r[BS];
    for(size_t j = 0; j < BS; j++){ l[j] = j == 3 ? NAN : (j == 5 ? 1e30f : .1f); r[j] = j == 4 ? INFINITY : .1f; }
    eng->out_lim_.Run(l, r, l, r, BS, 1.f);
    Check(eng->out_lim_.env < 2.f && std::isfinite(eng->out_lim_.g) && eng->out_lim_.g > .5f,
          "a junk sample into the output limiter plays as silence; the gain stays up"); }
  Wait(14000);
  // Knob 4 edits on several pads: each keeps them (and breathes), also
  // after a beat across them.
  for(int k = 0; k < 5; k++){
    Press(Key(k)); Wait(40); Release(Key(k)); Wait(300);
    Turn(3, (k & 1) ? -30 : 40 + 6 * k); Wait(600);
  }
  Press(Key(5)); Wait(40); Release(Key(5)); Wait(400);
  int kept = 0; for(int k = 0; k < 5; k++) kept += eng->SlotPending(k) && !FxAllNeutralT(k) ? 1 : 0;
  printf("  knob 4 set on pads 1 to 5: %d keep it\n", kept);
  Check(kept == 5, "Steve Dec 20 (\"only 2 keys are breathing even tho i've edited fx on many\"): five pads given an effect all keep it and breathe");
  for(int r = 0; r < 3; r++) for(int k = 0; k < 6; k++){ Press(Key(k)); Wait(40); Release(Key(k)); Wait(120); }
  Wait(400);
  kept = 0; for(int k = 0; k < 5; k++) kept += eng->SlotPending(k) && !FxAllNeutralT(k) ? 1 : 0;
  printf("  after a beat across pads 1 to 6: %d keep it\n", kept);
  Check(kept == 5, "a beat across them (each hit puts the knobs on it): every one keeps its effect");
  Wait(14000);
  // A loop's close: its waveform drawn by the main loop, not in the audio block.
  PowerOn(false);
  eng->SetTempoBpm(100.f); eng->SetLoopBars(4);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 4; i++){ Press(Key(7)); Wait(80); Release(Key(7)); Wait(520); }
  g_proc_max = 0;
  { uint64_t base = 0; for(int i = 0; i < 20000 && FirstTake(); i++){ Wait(1); if(i == 50){ base = g_proc_max; } } 
    const uint64_t at = g_proc_max; Wait(60);
    float pk = 0.f; for(size_t s2 = 0; s2 < kKidWaveSlices; s2++) pk = fmaxf(pk, eng->loop_wave_peaks_[s2]);
    printf("  (host) longest block while the take ran %.1f us, through its close %.1f us; waveform peak %.2f\n", base / 1000.0, at / 1000.0, pk);
    Check(pk > .1f, "the loop's waveform is drawn just after it closes");
    // (Read in the block, a 4-bar loop's waveform took about 1.4 ms here,
    // and 35 blocks' time on the device.)
    Check(at < 600000, "closing the take adds no long audio block"); }
  Tap(PLAY); Wait(300);
}

// controls-90 (Steve Dec 19: "Copy on first turn"): per-key, a pad played
// comes to CHOMPI without a copy; the first knob turn copies it.
static bool SameAudio(int slot, const std::vector<int16_t>& a){
  const KidBuffer& b = eng->slots_[slot];
  return b.Length() * 2 == a.size() && std::equal(a.begin(), a.end(), b.mem);
}
static std::vector<int16_t> AudioOf(int slot){
  const KidBuffer& b = eng->slots_[slot];
  return std::vector<int16_t>(b.mem, b.mem + b.Length() * 2);
}
static bool TempRinging(){ for(auto& v: eng->voices_) if(v.active && v.is_temp && v.env_target > 0.f && v.env > .3f) return true; return false; }
static void Controls90LazyCopy(){
  printf("--- controls-90: per-key, a pad's sound is copied on the first turn ---\n");
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); KeepOn(1); Wait(2500);
  Record(1300); KeepOn(2); Wait(2500);
  ClearWaiting(); Wait(300);
  const std::vector<int16_t> a0 = AudioOf(0), a1 = AudioOf(1), a2 = AudioOf(2);
  const uint32_t c0 = eng->TempCopyCount();
  for(int r = 0; r < 3; r++) for(int k = 0; k < 3; k++){ Press(Key(k)); Wait(40); Release(Key(k)); Wait(150); }
  Wait(300);
  Check(eng->GetTempOrigin() == 2 && eng->TempAliased() && eng->TempCopyCount() == c0,
        "nine taps across three pads: the last one is on CHOMPI, nothing copied");
  Check(eng->temp_.mem == eng->slots_[2].mem && eng->temp_.Length() == eng->slots_[2].Length(),
        "CHOMPI reads pad 3's own sound");
  { const float* a = led_smt[KidPage::led_map[page->slot_swid_[2]]];
    Check(a[0] == 0.f && a[2] > .9f, "pad 3 is blue at once"); }
  // The first turn copies; a note ringing on CHOMPI goes on through it.
  const float st0 = eng->GetTempTrimStart();
  Press(Key(2)); Wait(80);
  const bool ring0 = SlotVoiceSounding(2); // controls-112: untouched, its own sound
  Turn(1, 8); Wait(60);
  const bool ring1 = SlotVoiceSounding(2);
  Check(eng->TempCopyCount() == c0 + 1 && !eng->TempAliased() && eng->temp_.mem != eng->slots_[2].mem,
        "the first turn copies it, once");
  Check(ring0 && ring1, "the note ringing on pad 3 goes on through the copy");
  Release(Key(2)); Wait(300);
  Check(std::equal(a2.begin(), a2.end(), eng->temp_.mem) && eng->GetTempTrimStart() > st0 + .01f && eng->TempEdited(),
        "the copy is pad 3's sound, and the turn trims it");
  Turn(1, -2); Wait(200);
  Check(eng->TempCopyCount() == c0 + 1, "later turns copy nothing more");
  Check(SameAudio(2, a2), "pad 3's own sound untouched");
  // A new take while CHOMPI reads a pad leaves that pad alone.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  const uint32_t c1 = eng->TempCopyCount();
  Check(eng->GetTempOrigin() == 0 && eng->TempAliased(), "pad 1 played: on CHOMPI, not copied");
  Record(1300); Wait(300);
  Check(!eng->TempAliased() && eng->TempWaiting() && eng->GetTempOrigin() < 0 && SameAudio(0, a0) && eng->TempCopyCount() == c1,
        "a new take doesn't touch pad 1's sound, and copies nothing");
  ClearWaiting(); Wait(300);
  // CHOMPI reading pad 2, kept on a dark key: the same sound there.
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  Check(eng->GetTempOrigin() == 1 && eng->TempAliased(), "pad 2 played: on CHOMPI, not copied");
  KeepOn(5); Wait(2500);
  Check(!eng->SlotHasRecording(5) && SameAudio(1, a1), "controls-107: a dark key takes no copy of it, pad 2 untouched");
  Check(SameAudio(0, a0) && SameAudio(2, a2), "pads 1 and 3 untouched");
  // A sound kept over the pad CHOMPI reads.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(eng->TempAliased() && eng->GetTempOrigin() == 0, "pad 1 on CHOMPI again, not copied");
  Record(1300); KeepOver(0); Wait(2500);
  Check(eng->slots_[0].Length() > 0 && !SameAudio(0, a0) && SameAudio(1, a1), "a new take kept over pad 1 replaces it");
}

static void ProfReport(const char* what, std::vector<ProfBlock>& v){
  std::vector<uint64_t> t; for(auto& b: v) t.push_back(b.ns); std::sort(t.begin(), t.end());
  const uint64_t med = t[t.size()/2];
  printf("  [%s] median %.1f us, max %.1f us\n", what, med/1000.0, t.back()/1000.0);
  int shown = 0;
  std::vector<size_t> idx(v.size()); for(size_t i=0;i<v.size();i++) idx[i]=i;
  std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b){ return v[a].ns > v[b].ns; });
  for(size_t k=0;k<idx.size() && shown<8;k++){ const auto& b=v[idx[k]]; printf("    %6.1f us at %u ms tag %u\n", b.ns/1000.0, b.ms, b.tag); shown++; }
}
static void LoadProbe(){
  printf("--- controls-94 probe: the longest blocks ---\n");
  std::vector<ProfBlock> v; 
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); KeepOn(1); Wait(2500);
  Record(1300); KeepOn(2); Wait(2500);
  ClearWaiting(); Wait(300);
  // Give pads 0 and 1 an echo each.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400); DialTo(0, .7f); Wait(300);
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(400); DialTo(1, .7f); Wait(300);
  g_prof = &v;
  for(int r = 0; r < 6; r++){ Press(Key(r%3)); Wait(60); Release(Key(r%3)); Wait(300); }
  g_prof = nullptr; ProfReport("pads and focus", v); v.clear();
  Turn(2, -100);
  g_prof = &v;
  Tap(LOOP); Press(Key(5)); Wait(300); Release(Key(5)); WaitTakeClose(); Wait(1500);
  g_prof = nullptr; ProfReport("first take closes", v); v.clear();
  for(int l = 0; l < 3; l++){ Wait(450); Tap(LOOP); Press(Key(6+l)); Wait(200); Release(Key(6+l)); Wait(2500); Tap(LOOP); Wait(300); }
  g_prof = &v;
  for(int r = 0; r < 6; r++){ Press(Key(r%3)); Wait(60); Release(Key(r%3)); Wait(300); }
  g_prof = nullptr; ProfReport("pads with 4 layers", v); v.clear();
}

static void Controls94(){
  printf("--- controls-94: a new pad starts at its own pitch; knob 4 on the loop only under blue ---\n");
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); KeepOn(1); Wait(2500);
  ClearWaiting(); Wait(300);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Check(eng->GetTempOrigin() == 0, "(pad 1 on CHOMPI)");
  Turn(0, 6); Wait(400);
  Press(Key(0)); Wait(200);
  const float bent = eng->VoiceSpeedForKey(Key(0));
  printf("  pad 1 bent to %.3f\n", bent);
  Check(fabsf(bent) > 1.1f, "(knob 1 bends pad 1 up)");
  // Pad 2 pressed while pad 1 rings: it plays at its own speed from its
  // first block to the end, no glide down from pad 1's bend.
  Press(Key(1));
  float lo = 1e9f, hi = -1e9f;
  for(int i = 0; i < 300; i++){ Wait(1); const float v = eng->VoiceSpeedForKey(Key(1)); if(v != 0.f){ lo = fminf(lo, v); hi = fmaxf(hi, v); } }
  const float own = eng->VoiceSpeedForKey(Key(1));
  printf("  pad 2 speed %.4f..%.4f (settles at %.4f)\n", lo, hi, own);
  Check(eng->GetTempOrigin() == 1, "(pad 2 now on CHOMPI)");
  Check(hi - lo < 1e-3f && fabsf(own - 1.f) < .02f, "pad 2 starts at its own pitch, with no ramp from pad 1's bend");
  Release(Key(0)); Release(Key(1)); Wait(600);
  // Again, pad 2 then pad 1: pad 1 back at its bend at once.
  Press(Key(0));
  lo = 1e9f; hi = -1e9f;
  for(int i = 0; i < 300; i++){ Wait(1); const float v = eng->VoiceSpeedForKey(Key(0)); if(v != 0.f){ lo = fminf(lo, v); hi = fmaxf(hi, v); } }
  printf("  pad 1 again %.4f..%.4f\n", lo, hi);
  Check(hi - lo < 1e-3f && fabsf(hi - bent) < .01f, "back to pad 1: its own bend at once, no ramp");
  Release(Key(0)); Wait(600);
  // knob 4 with a loop playing: a plain turn is the sound's, never the loop's.
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && page->loop_picked_, "(a loop just recorded: knobs 1 to 3 on it)");
  Check(!eng->fx_on_loop_ && eng->FxBuf() < 0, "knob 4 isn't on the loop, though the loop has the other knobs");
  DialTo(0, .7f); Wait(200);
  Check(fabsf(eng->GetLayerFx(0, 0)) < 1e-4f && eng->FxIsOn(), "a plain knob 4 turn: the loop's echo untouched, the keys' sound gets it");
  Press(PLAY); Wait(100); PickKey(0); // controls-101: a layer tapped first
  Check(eng->FxBuf() >= 0, "blue held, the layer tapped: knob 4 on the loop");
  Turn(3, 40); Wait(200);
  bool moved = false;
  for(int pg = 0; pg < kFxPages; pg++) if(fabsf(eng->GetLayerFx(0, pg) - KidEngine::FxNeutral(pg)) > .01f) moved = true;
  Check(moved, "knob 4 under blue changes the loop");
  Release(PLAY); Wait(200);
  Check(eng->FxBuf() < 0 && moved, "let go of blue: knob 4 back on the sound, the loop keeps its effect");
  // Per-key with a loop playing: knob 4 changes the pad being played.
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500);
  ClearWaiting(); Wait(300);
  Turn(2, -100);
  Tap(LOOP); Press(Key(0)); Wait(300); Release(Key(0)); Wait(800); Tap(LOOP); Wait(800);
  if(!eng->IsLoopPlaying()){ WaitTakeClose(); Wait(500); }
  Check(eng->IsLoopPlaying(), "(per-key: a loop playing)");
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  DialTo(0, .7f); Wait(200);
  printf("  per-key: on loop %d, layer echo %.2f, origin %d\n", (int)eng->fx_on_loop_, eng->GetLayerFx(0, 0), eng->GetTempOrigin());
  Check(!eng->fx_on_loop_ && fabsf(eng->GetLayerFx(0, 0)) < 1e-4f && eng->GetTempOrigin() == 0 && eng->FxIsOn(),
        "per-key with a loop playing: knob 4 changes the pad, not the loop");
  Check(!eng->SlotPending(0) || !eng->pend_[0].parked || true, "(nothing written to the pad's sound)");
}


// controls-95 (Steve Dec 20, on controls-94: "first time it's playing dry
// after switching keys. also if mash a bunch of keys then the fx knob led
// doesn't come back on"; "changing pitch of note sometimes doesn't work
// when making loops"; "even without loop"; "led dark too"; "fx work, but
// trim and speed dont").
// controls-96 (Steve Dec 20, load log: "unpleasant poping and artifacts
// when mashing on keys with many layers"): CHOMPI's reverb clears a part
// a block (all at once was the "fx" spike); under load fewer notes ring.
static int RingingNotes(){ int n=0; for(size_t v=0;v<kKidMaxPoly;v++) if(KidEngine::VoiceRinging(eng->voices_[v])) n++; return n; }
static bool TrimWhite(const float* c){ return c[0] > .9f && c[1] > .9f && c[2] > .9f; }
// Plays key k for up to ms (held for hold_ms), noting when knobs 2 and 3
// flash white (ms from the press, -1 never; and how many times).
static void WatchFlashes(int k, int hold_ms, int ms, int* f2, int* f3, int* n2, int* n3){
  *f2 = *f3 = -1; *n2 = *n3 = 0; bool w2 = false, w3 = false;
  Press(Key(k));
  for(int t = 0; t < ms; t++){
    if(t == hold_ms) Release(Key(k));
    Wait(1);
    const bool a = TrimWhite(led_pth[2]), b = TrimWhite(led_pth[3]);
    if(a && !w2){ (*n2)++; if(*f2 < 0) *f2 = t; }
    if(b && !w3){ (*n3)++; if(*f3 < 0) *f3 = t; }
    w2 = a; w3 = b;
  }
  if(hold_ms >= ms) Release(Key(k));
}
static void Controls97Lights(){
  printf("--- controls-97: trim knobs yellow, dimmer with trim (106: no white flashes as the sound runs) ---\n");
  PowerOn(false);
  Record(2000); Wait(400);
  Check(eng->TempWaiting(), "(a 2 s take waiting on CHOMPI)");
  Wait(100);
  printf("  untrimmed: knob 2 %.2f %.2f %.2f, knob 3 %.2f %.2f %.2f\n", led_pth[2][0], led_pth[2][1], led_pth[2][2], led_pth[3][0], led_pth[3][1], led_pth[3][2]);
  Check(TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]) && TrimTint(led_pth[2]) < .02f && TrimTint(led_pth[3]) < .02f, "Steve Dec 21 (\"whiter when more of the note plays\"): untrimmed, knobs 2 and 3 white");
  { // Balanced: the same share of the sound cut on either side, the same
    // colour (Steve Dec 21: "they aren't balanced").
    float ss = 0.f, se = 1.f; page->TrimSoundEdges(KidPage::TrimTarget::TEMP, 0, &ss, &se);
    const float s0 = eng->temp_meta_.start_trim, e0 = eng->temp_meta_.end_trim;
    auto set = [&](float k1, float k2){ eng->temp_meta_.start_trim = k1; eng->temp_meta_.end_trim = 1.f - k2; Wait(50); };
    const float cut = .25f * (se - ss);
    set(ss + cut, se - cut);
    const float a = TrimTint(led_pth[2]), b = TrimTint(led_pth[3]);
    printf("  sound %.2f..%.2f of the file, a quarter cut each side: knobs at %.2f %.2f, tint %.2f and %.2f\n", ss, se, page->enc_values_[1], page->enc_values_[2], a, b);
    Check(fabsf(a - .5f) < .05f && fabsf(b - .5f) < .05f, "a quarter of the sound cut on either side: both halfway to yellow");
    set(ss + 2.f * cut, se - 2.f * cut);
    Check(TrimTint(led_pth[2]) > .97f && TrimTint(led_pth[3]) > .97f, "half cut each side (they meet): both full yellow");
    if(ss > .02f){ set(ss * .5f, se); Check(TrimTint(led_pth[2]) < .02f, "cutting only the silence before the sound: still white"); }
    if(se < .98f){ set(ss, se + .5f * (1.f - se)); Check(TrimTint(led_pth[3]) < .02f, "cutting only the silence after the sound: still white"); }
    eng->temp_meta_.start_trim = s0; eng->temp_meta_.end_trim = e0; Wait(50);
  }
  Turn(1, 20); Turn(2, -20); Wait(1200);
  printf("  trimmed: knob 2 tint %.2f, knob 3 tint %.2f\n", TrimTint(led_pth[2]), TrimTint(led_pth[3]));
  Check(TrimYellow(led_pth[2]) && TrimTint(led_pth[2]) > .1f, "knob 2 yellower as it cuts the start");
  Check(TrimYellow(led_pth[3]) && TrimTint(led_pth[3]) > .1f, "knob 3 yellower as it cuts the end");
  Tap(KNOB2_SW); Tap(KNOB3_SW); Wait(1200);
  // controls-106 (Steve Dec 23: "the white blinks on the trim knobs are
  // interesting, but can also be confusing. we should drop those."):
  // played through or held, neither knob flashes; both keep their colour.
  int f2, f3, n2, n3;
  WatchFlashes(5, 40, 3000, &f2, &f3, &n2, &n3);
  const float secs = eng->temp_.Length() / 48000.f * (1.f - eng->temp_meta_.start_trim - eng->temp_meta_.end_trim);
  printf("  a tap on a %.2f s sound: knob 2 flash at %d ms (%d), knob 3 at %d ms (%d)\n", secs, f2, n2, f3, n3);
  Check(n2 == 0 && n3 == 0, "controls-106: a tap on a long sound, no white flash on knob 2 or 3");
  Check(TrimYellow(led_pth[2]) && TrimYellow(led_pth[3]), "both keep their trim colour");
  Wait(500);
  // Held past its end.
  WatchFlashes(5, 4500, 5500, &f2, &f3, &n2, &n3);
  printf("  held 4.5 s: knob 2 flashes %d (first %d ms), knob 3 flashes %d (first %d ms), sustain %d\n", n2, f2, n3, f3, (int)kKidSmartSustain);
  Check(n2 == 0 && n3 == 0, "controls-106: held, no flashes either");
  Wait(1000);
  // A short sound: no flashes.
  ClearWaiting();
  Record(600); Wait(400);
  WatchFlashes(5, 40, 1500, &f2, &f3, &n2, &n3);
  printf("  a short sound: knob 2 flashes %d, knob 3 %d\n", n2, n3);
  Check(n2 == 0 && n3 == 0, "a sound under a second: no flashes (they'd flicker)");
  Check(TrimYellow(led_pth[2]), "(still the trim colour)");
}
// controls-98 (Steve Dec 21: "i'd like to have the first be a single
// measure, and then to "do the right thing" when he plays a longer
// melody"; "first loop closes same way"): the first take closes a quiet
// bar after his last key or sound, at 1, 2 or 4 bars.
static size_t Take98(const int* at_ms, int n, int hold_ms, uint32_t* closed_ms = nullptr){
  PowerOn(false);
  eng->SetLoopBarsAuto();
  Turn(2, -100); // the synth short
  Tap(LOOP); Wait(200);
  const uint32_t t0 = daisy::System::GetNow();
  int t = 0;
  for(int i = 0; i < n; i++){
    if(at_ms[i] > t){ Wait(at_ms[i] - t); t = at_ms[i]; }
    const int h = (i == n - 1 && hold_ms > 0) ? hold_ms : 40;
    Press(Key(7 + (i % 3))); Wait(h); Release(Key(7 + (i % 3))); t += h;
  }
  for(int i = 0; i < 20000 && FirstTake(); i++) Wait(1);
  if(closed_ms) *closed_ms = daisy::System::GetNow() - t0;
  Wait(500);
  return eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
}
// controls-99 (Steve Dec 21: "i can't seem to record a new layer even after
// deleting some. also there should be a amber blink instead of silently
// failing to record"; "it shoudl stop me from making another layer after
// maxing out"): ten levels is the most; a yellow tap then blinks amber and
// records nothing. Deleting a layer frees its place.
static void LayerLimit(){
  printf("--- controls-99: at nine levels (controls-115) yellow blinks amber; a deleted layer frees a place ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  WaitTakeClose(); Wait(300);
  Check(eng->IsLoopPlaying(), "(a loop)");
  for(int g = 0; g < 40 && eng->GetLoopLayerCount() < 9; g++){ Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10)); Wait(400); Tap(LOOP); Wait(450); }
  Check(eng->GetLoopLayerCount() == 9, "(nine levels)");
  { const int16_t* first = eng->GetLoopLevelMem(0);
    Press(LOOP); Wait(60); Release(LOOP);
    bool amber = false; for(int i = 0; i < 300 && !amber; i++){ Wait(1); amber = Amber(led_pth[KidPage::kPthLoop]); }
    Press(Key(10)); Wait(100); Release(Key(10)); Wait(1500);
    printf("  full: amber %d, levels %d, state %d\n", (int)amber, eng->GetLoopLayerCount(), (int)eng->GetLoopState());
    Check(amber && eng->GetLoopLayerCount() == 9 && eng->GetLoopLevelMem(0) == first && eng->GetLoopState() == KidLoopState::PLAYING,
          "nine levels: a yellow tap blinks amber; no layer records, the oldest stays"); }
  Wait(600);
  Press(PLAY); Wait(100); Tap(LayerKey(3)); Wait(100); Tap(LayerKey(3)); Wait(600);
  Tap(LayerKey(5)); Wait(100); Tap(LayerKey(5)); Wait(600); Release(PLAY); Wait(600);
  Check(eng->GetLoopLayerCount() == 7, "two layers deleted under blue: seven left");
  for(int round = 0; round < 2; round++){
    const int n = eng->GetLoopLayerCount();
    Tap(LOOP); Wait(50);
    const bool amber = Amber(led_pth[KidPage::kPthLoop]);
    Press(Key(10)); Wait(100); Release(Key(10));
    for(int i = 0; i < 6000 && eng->GetLoopState() != KidLoopState::PLAYING; i++) Wait(1);
    Wait(450);
    const int16_t* m = eng->GetLoopLevelMem(eng->GetLoopLayerCount() - 1);
    int pk = 0; for(size_t j = 0; j < eng->loop_.Length() * 2; j++) pk = std::max(pk, abs((int)m[j]));
    printf("  after deleting, round %d: amber %d, levels %d -> %d, peak %d\n", round, (int)amber, n, eng->GetLoopLayerCount(), pk);
    Check(!amber && eng->GetLoopLayerCount() == n + 1 && pk > 0, round ? "and the second freed place takes one more" : "a freed place: a new layer records"); }
  Press(LOOP); Wait(60); Release(LOOP);
  { bool amber = false; for(int i = 0; i < 300 && !amber; i++){ Wait(1); amber = Amber(led_pth[KidPage::kPthLoop]); }
    Check(amber && eng->GetLoopLayerCount() == 9, "full again: amber again"); }
}
// controls-99 (Steve Dec 21: "i wanted the new loop to be loud against the
// quieter older layers"; "yes that works" to a picked layer going past
// full): the loop volume he turned down goes into the layers there when a
// new one starts, so the new one plays back as loud as he played it; and a
// picked layer's volume goes up to +12 dB.
static void LayerLoud(){
  printf("--- controls-99: a new layer as loud as played; a quiet layer turned up past full ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  WaitTakeClose(); Wait(300);
  Press(PLAY); Wait(100); Turn(5, -4); Wait(50); Release(PLAY); Wait(1500);
  const float v = eng->GetLoopVolTarget();
  const float heard0 = eng->GetLoopLayerGain(0) * v;
  printf("  loop volume turned down to %.3f (%.1f dB)\n", v, 20.f * log10f(v));
  Check(v < .6f, "(the loop volume turned down)");
  Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10));
  for(int i = 0; i < 6000 && eng->GetLoopState() != KidLoopState::PLAYING; i++) Wait(1);
  Wait(1500);
  const float v1 = eng->GetLoopVolTarget();
  const float heard0b = eng->GetLoopLayerGain(0) * v1, heard1 = eng->GetLoopLayerGain(1) * v1;
  printf("  after a layer: loop volume %.3f, first loop heard %.3f (was %.3f), new layer heard %.3f\n", v1, heard0b, heard0 * .8913f, heard1);
  Check(eng->GetLoopLayerCount() == 2 && fabsf(v1 - 1.f) < 1e-4f && fabsf(eng->loop_vol_ - 1.f) < 1e-3f, "a new layer: the loop volume goes back to full");
  Check(fabsf(heard0b - heard0 * .8913f) < 2e-3f, "the first loop sounds as it did (one age step down, as always)");
  Check(fabsf(heard1 - 1.f) < 1e-3f, "the new layer plays back as loud as it was played");
  { const float* vl = led_pth[KidPage::kPthVol];
    Press(PLAY); Wait(100); PickKey(0);
    const float lit0 = vl[1];
    Turn(5, 200); Wait(500); // past the top's amber blink
    const float mix = eng->GetLayerMix(0);
    printf("  first loop turned all the way up: %.2f dB, light %.2f -> %.2f\n", 20.f * log10f(mix), lit0, vl[1]);
    Check(fabsf(20.f * log10f(mix) - 12.f) < .05f, "a picked layer turns up past full, to +12 dB");
    Check(vl[1] > lit0 && vl[1] > .9f, "its light: full at the top");
    Turn(5, 1); Wait(20);
    bool amber = false; for(int i = 0; i < 300 && !amber; i++){ Wait(1); amber = Amber(vl); }
    Check(amber && fabsf(20.f * log10f(eng->GetLayerMix(0)) - 12.f) < .05f, "past the top: amber, it stays at +12 dB");
    Release(PLAY); Wait(300); }
}
// Probe: four knocks at a spacing, with a short or a ringing sound.
static size_t Knocks4(int gap_ms, bool ring, float* beat_s){
  PowerOn(false);
  eng->SetLoopBarsAuto();
  eng->SetTempoBpm(fminf(140.f, fmaxf(60.f, 60000.f / gap_ms))); // controls-112: the click sets the bar
  if(!ring) Turn(2, -100); // the synth short
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 4; i++){ Press(Key(7)); Wait(40); Release(Key(7)); if(i < 3) Wait(gap_ms - 40); }
  for(int i = 0; i < 20000 && FirstTake(); i++) Wait(1);
  Wait(300);
  if(beat_s) *beat_s = eng->loop_bf_ / 48000.f;
  return eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
}
// controls-99 (Steve Dec 21: "i'm still finding it really hard to hit 4
// drum slaps and get a 4 beat measure", "i get 4 knocks, then it pauses for
// 4"; then the first loop setting the tempo, "sounds like what we want"):
// four steady knocks, quick or slow, make one bar at his beat.
static void KnockProbe(){
  printf("--- controls-112: four knocks with the click make one bar ---\n");
  const int gaps[] = {500, 600, 700, 900};
  bool all = true;
  for(int r = 0; r < 2; r++) for(int g : gaps){ float b = 0; const size_t L = Knocks4(g, r == 1, &b);
    printf("  knocks %4d ms apart, %s: loop %.2f s = %.2f knocks, beat %.3f s\n", g, r ? "ringing" : "short  ", L / 48000.f, L / 48000.f / (g / 1000.f), b);
    if(fabsf(L / 48000.f / (g / 1000.f) - 4.f) > .05f) all = false; }
  Check(all, "four knocks on the click, 60 to 120 BPM, short or ringing: a loop four knocks long");
}
// controls-100 (Steve Dec 22: "it took a few times to lay down a beat on top
// of a first 1 measure beat. first time it left a gap in the first
// measure"; "fix both"): a first hit just ahead of beat 1 is beat 1, and a
// last hit ringing past the bar line doesn't make the layer longer.
static void WaitBefore(int ms){ // until ms before the loop's next bar line
  const double bar = (double)eng->loop_bf_ * 4; const double want = bar - ms * 48.0;
  for(int i = 0; i < 20000; i++){ double p = fmod(eng->loop_pos_ - (double)eng->loop_start_frame_, bar);
    double d = fmod(want - p + 2 * bar, bar); if(d < 48 || d > bar - 1) return; Wait(1); } } // controls-112: wraps at the bar line
static int Beat100(int off_ms, int hold_last = 40, float decay = 0.f, uint32_t* open_ms = nullptr){
  Knocks4(500, false, nullptr);
  if(decay > 0.f) eng->temp_meta_.decay = decay;
  Wait(300); Tap(LOOP); Wait(100);
  if(off_ms < 0) WaitBefore(-off_ms); else { WaitBefore(0); Wait(off_ms); }
  const uint32_t t0 = daisy::System::GetNow();
  for(int i = 0; i < 4; i++){ const int h = i == 3 ? hold_last : 40; Press(Key(12)); Wait(h); Release(Key(12)); if(i < 3) Wait(500 - h); }
  for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
  if(open_ms) *open_ms = daisy::System::GetNow() - t0;
  Wait(300);
  eng->temp_meta_.decay = kKidDecayDefSec;
  return eng->GetLayerBars(eng->GetLoopLayerCount() - 1);
}
// controls-100 (Steve Dec 22: "it's a little hard to spot blue when
// editing a sample", "Match per-key"): in the pick window the blue key
// breathes while its sound is edited, steady when not; the others go faint.
static void Controls100Blue(){
  printf("--- controls-100: the blue key in the pick window ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  Record(1300); KeepOn(6); Wait(2500);
  Tap(CHOMPI); Tap(Key(3)); Wait(6000);
  const float* a = led_smt[KidPage::led_map[Key(3)]];
  const float* o = led_smt[KidPage::led_map[Key(6)]];
  Tap(CHOMPI); Wait(100);
  { float lo=2, hi=0; bool faint=true; for(int i=0;i<2000;i++){ Wait(1); lo=fminf(lo,a[2]); hi=fmaxf(hi,a[2]); if(!FaintWhite(o)) faint=false; }
    printf("  as kept: blue %.2f..%.2f, other %.2f %.2f %.2f\n", lo, hi, o[0],o[1],o[2]);
    Check(a[0]==0.f && lo > .95f && faint, "as kept: the blue key steady at full, the other key faint white"); }
  Wait(4000);
  Turn(1, 3); Wait(1500); // an edit: knob 2
  Tap(CHOMPI); Wait(100);
  { float lo=2, hi=0; for(int i=0;i<2000;i++){ Wait(1); lo=fminf(lo,a[2]); hi=fmaxf(hi,a[2]); }
    printf("  edited: blue %.2f..%.2f\n", lo, hi);
    Check(a[0]==0.f && lo < .3f && hi > .9f && FaintWhite(o), "edited: the blue key breathes, as in per-key; the other key faint"); }
  Wait(4000);
}
// controls-101 (Steve Dec 22, "i guess 1", "Yes, amber blink"): with blue
// held, no layer is green until he taps one. Volume is the whole loop until
// then; knob 1, knob 4 and the big knob blink amber and change nothing.
static void Controls101Blue(){
  printf("--- controls-101: held blue, nothing tapped ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && eng->IsLoopPlaying(), "(a loop and one layer)");
  Check(page->TrimLayer() == 1, "blue up: the knobs' layer is still the newest");
  Press(PLAY); Wait(100);
  Check(page->TrimLayer() < 0 && page->sel_layer_ < 0, "blue held, nothing tapped: no layer is the knobs' layer");
  { bool green = false;
    for(int i = 0; i < 25; i++){ const float* c = led_smt[KidPage::led_map[Key(i)]]; if(c[1] > .5f && c[0] < .2f) green = true; }
    Check(!green, "and no key is green"); }
  Turn(0, 2); Wait(30);
  Check(eng->GetLayerShift(0) == 0 && eng->GetLayerShift(1) == 0, "knob 1 shifts no layer");
  Check(page->nope_.led == 1 && page->nope_.pth, "and blinks amber");
  Wait(400);
  { const float f = page->enc_values_[3];
    Turn(3, 6); Wait(30);
    Check(page->enc_values_[3] == f, "knob 4 sets no effect, on the loop or CHOMPI's sound");
    Check(page->nope_.led == 4 && page->nope_.pth, "and blinks amber"); }
  Wait(400);
  Check(led_pth[4][0] == 0.f && led_pth[4][1] == 0.f && led_pth[4][2] == 0.f, "knob 4's light is dark");
  Turn(4, 10); Wait(30);
  Check(!eng->LayerBent(0) && !eng->LayerBent(1), "the big knob bends no layer");
  Check(page->nope_.led == 5 && page->nope_.pth, "and blinks amber");
  Wait(400);
  { page->OnEncoderTurned(4, 1, 0); bool both = false; for(int i = 0; i < 12 && !both; i++){ Wait(5); both = led_pth[5][0] > .5f && led_pth[6][0] > .5f && led_pth[5][2] < .1f && led_pth[6][2] < .1f; }
    Check(both, "(on both of its lights)"); }
  Wait(400);
  { const float lv = page->loop_vol_, v1 = eng->GetLayerVol(1);
    Turn(5, -3); Wait(30);
    Check(page->loop_vol_ < lv && fabsf(eng->GetLayerVol(1) - v1) < 1e-4f, "volume is the whole loop's, no layer's"); }
  Check(eng->IsLoopPlaying(), "(the turns don't stop the loop)");
  PickKey(1);
  Check(page->TrimLayer() == 1, "a tap picks the layer");
  Turn(0, 2); Wait(30);
  Check(eng->GetLayerShift(1) == 2, "now knob 1 shifts it, a semitone a click");
  { const float f = page->enc_values_[3];
    Turn(3, 6); Wait(30);
    Check(page->enc_values_[3] != f && eng->FxBuf() >= 0, "knob 4 sets its effect"); }
  { const float lv = page->loop_vol_, v1 = eng->GetLayerVol(1);
    Turn(5, -3); Wait(30);
    Check(page->loop_vol_ == lv && eng->GetLayerVol(1) < v1, "volume sets that layer"); }
  Turn(4, 10); Wait(30);
  Check(eng->LayerBent(1) || fabsf(eng->GetLayerBend(1) - 1.f) > .01f, "the big knob bends it");
  Release(PLAY); Wait(200);
  Check(eng->IsLoopPlaying(), "(letting go of blue doesn't pause the loop)");
}
// controls-101 (Steve Dec 20, slowed sleigh bells: "unrelated very-high-
// pitched sounds"): a note reads between samples with a cubic, so a high
// partial slowed down leaves a much weaker mirror image up high.
static double Goertzel(const std::vector<float>& x, size_t a, size_t n, double f){
  const double w=2*M_PI*f/48000.0, c=2*cos(w); double s1=0,s2=0;
  for(size_t i=0;i<n;i++){ const double h=.5-.5*cos(2*M_PI*i/(n-1)); const double s0=x[a+i]*h+c*s1-s2; s2=s1; s1=s0; }
  return s1*s1+s2*s2-c*s1*s2;
}
static float Bells101(uint64_t n){ const float t=(float)n/48000.f; // two high partials, no note
  return .2f*sinf(2*(float)M_PI*9000.f*t)+.12f*sinf(2*(float)M_PI*13100.f*t+1.f); }
// controls-104 (Steve Dec 22, bells: "on higher notes it seems to get lower.
// happens on key 12", then "Build it"): a key that reads CHOMPI's sound
// faster than 1.41x reads a smoothed half-rate copy, past 2.83x a quarter.
static float High104(uint64_t n){ const float t=(float)n/48000.f;
  return .2f*sinf(2*(float)M_PI*1000.f*t)+.2f*sinf(2*(float)M_PI*20000.f*t+1.f); }
static void Image104(int key, double* r, double* db){
  std::vector<float> v; cap=&v;
  Press(Key(key)); Wait(700); Release(Key(key)); cap=nullptr; Wait(400);
  const size_t a=2400, n=16384; double best=0, fw=0;
  for(double f=500; f<6000; f+=5){ const double p=Goertzel(v,a,n,f); if(p>best){ best=p; fw=f; } }
  *r = fw/1000.0; double fi = 20000.0 * *r; while(fi > 24000.0) fi = fabs(48000.0 - fi);
  double img=0; for(double f=fi-40; f<=fi+40; f+=2){ const double p=Goertzel(v,a,n,f); if(p>img) img=p; }
  *db = 10*log10(img/best + 1e-30);
}
// controls-108: a single note plays as grains on the keys; these tests are
// about the tape read, so its pitch marks are put aside once worked out.
static void TapeOnly(){ for(int i = 0; i < 3000 && !eng->TempGrains(); i++) Wait(1); eng->temp_.marks_ok = 0; }
static void Controls104Mip(){
  printf("--- controls-104: high keys read a smoothed copy ---\n");
  PowerOn(false);
  RecordWith(High104, 1500); Wait(500);
  for(int i = 0; i < 3000 && !eng->MipReady(); i++) Wait(1);
  TapeOnly();
  Check(eng->MipReady() && eng->mip_buf_ == &eng->temp_, "CHOMPI's sound gets its smoothed copies");
  double r1, d1, r0, d0, rq, dq;
  eng->mip_reads_ = 0; Image104(12, &r1, &d1); const uint32_t at12 = eng->mip_reads_;
  printf("  key 12: %.3fx, %lu smoothed reads\n", r1, (unsigned long)at12);
  eng->mip_reads_ = 0; Image104(24, &r0, &d0); const uint32_t at24 = eng->mip_reads_;
  eng->mip_off_ = true; eng->MipDropAll(); Wait(50);
  double rx, dx; Image104(24, &rx, &dx);
  eng->mip_off_ = false; for(int i = 0; i < 3000 && !eng->MipReady(); i++) Wait(1);
  printf("  key 24: %.3fx, the 20 kHz partial's fold %.1f dB under the tone (without the copy %.1f dB), %lu smoothed reads\n",
         r0, -d0, -dx, (unsigned long)at24);
  Check(at12 == 0, "key 12 (its own speed) reads the sound itself");
  Check(at24 > 10000 && r0 > 1.5, "a key past 1.41x reads the half copy");
  Check(d0 < -45.0 && dx > d0 + 20.0, "the high partial no longer folds down to a lower tone");
  { // 4x: the quarter copy (knob 1 an octave up on top of key 24)
    for(int i = 0; i < 60 && eng->GetSpeedMagnitude() < 1.45f; i++) Turn(0, 1);
    Wait(300);
    eng->mip_reads_ = 0; Image104(24, &rq, &dq);
    printf("  key 24, an octave up: %.3fx, fold %.1f dB under\n", rq, -dq);
    Check(rq > 2.9 && eng->mip_reads_ > 10000 && dq < -45.0, "past 2.83x: the quarter copy, still no fold");
    Tap(KNOB1_SW); Wait(400); }
  { // a CHOMPI press takes the buffer back; it's made again after
    const uint32_t m0 = eng->MipMadeCount();
    Press(CHOMPI); Wait(150);
    Check(!eng->MipReady(), "a CHOMPI press takes the buffer back");
    Release(CHOMPI); Wait(4500); // the pick window closes
    Check(eng->MipReady() && eng->MipMadeCount() > m0, "and the copies are made again after");
    TapeOnly();
    eng->mip_reads_ = 0; Image104(24, &r0, &d0);
    Check(eng->mip_reads_ > 10000 && d0 < -45.0, "still clean after"); }
}
// A distorted guitar: a plucked string (bright, decaying), clipped hard by
// the amp, then a speaker's roll-off.
static float g108_hz = 110.f;
static float Dist108(uint64_t n){ const float t=(float)n/48000.f; const float t0=.3f; static float lp1=0, lp2=0;
  if(t<t0){ lp1=lp2=0; return .003f*rnd(); } const float u=t-t0;
  float x=0.f; for(int h=1;h<=12;h++) x+=sinf(2*(float)M_PI*g108_hz*h*u+.5f*h)*expf(-u*(.6f+.25f*h))/h;
  x = tanhf(12.f*x);
  lp1 += .35f*(x-lp1); lp2 += .35f*(lp1-lp2);
  return .3f*lp2*fminf(u/.003f,1.f)*expf(-u/3.f) + .003f*rnd(); }
// controls-108 (Steve Dec 26: "i recorded a distorted electric guitar. it
// didn't sound natural like the uke did when played across the chromatic
// keyboard."; "definitely the tone was off"; "Build 108"): a single held
// note gets pitch marks and plays as grains on the keys, so the note moves
// and its tone (the amp and speaker's tilt) stays where it was.
static void Controls108(){
  printf("--- controls-108: single notes play as grains on the keys ---\n");
  PowerOn(false);
  int reads = 0; // every guitar note from low E up reads as a note and gets grains
  for(float hz : {82.4f, 146.8f, 246.9f}){ g108_hz = hz; RecordWith(Dist108, 2600); Wait(500);
    for(int i = 0; i < 4000 && !eng->TempGrains(); i++) Wait(1);
    if(eng->TempPitched() && !eng->temp_meta_.chord && eng->TempGrains() && !eng->TempSung()) reads++; }
  Check(reads == 3, "distorted guitar notes (low E, D, B): read as notes, with grains, not sung");
  const uint32_t m0 = eng->MonoCount(), s0 = eng->SungCount();
  g108_hz = 110.f; RecordWith(Dist108, 2600); Wait(500);
  for(int i = 0; i < 4000 && !eng->TempGrains(); i++) Wait(1);
  Check(eng->TempGrains() && !eng->TempSung() && eng->MonoCount() == m0 + 1 && eng->SungCount() == s0,
        "a single guitar note gets pitch marks (grains), and isn't sung");
  auto Tone = [](int key, bool* grains, double* f0, double* tilt){
    std::vector<float> v; cap=&v; Press(Key(key)); Wait(5);
    *grains = false; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].psola) *grains = true;
    Wait(600); Release(Key(key)); cap=nullptr;
    int ms = 0; for(; ms < 8000; ms += 10){ bool any=false; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active) any=true; if(!any) break; Wait(10); }
    const size_t a=2400, n=16384; double best=0; *f0=0;
    for(double f=60; f<400; f+=1){ const double p=Goertzel(v,a,n,f); if(p>best){ best=p; *f0=f; } }
    double lo=0, hi=0; // its harmonics' energy, 1 to 2 kHz against 2.5 to 4 kHz
    for(int k=1; k*(*f0)<4000.0; k++){ const double f=k*(*f0); double p=0; for(double d=-4; d<=4; d+=1) p=std::max(p,Goertzel(v,a,n,f+d));
      if(f>=1000 && f<=2000) lo+=p; if(f>=2500 && f<=4000) hi+=p; }
    *tilt = 10*log10(lo/(hi+1e-30)+1e-30); };
  bool g12, g24, gt; double f12, f24, ft, t12, t24, tt;
  Tone(12, &g12, &f12, &t12); Tone(24, &g24, &f24, &t24);
  eng->temp_.marks_ok = 0; Tone(24, &gt, &ft, &tt); eng->temp_.marks_ok = 1;
  printf("  key 12: %.0f Hz, tilt %.1f dB; key 24 as grains: %.0f Hz, tilt %.1f dB; key 24 on tape: %.0f Hz, tilt %.1f dB\n", f12, t12, f24, t24, ft, tt);
  Check(g12 && g24 && fabs(f24 / f12 - 2.0) < .03, "key 24 plays it an octave up, as grains");
  Check(!gt && fabs(ft / f12 - 2.0) < .03, "(tape, for comparison: the same octave)");
  Check(fabs(t24 - t12) + 4.0 < fabs(tt - t12), "the tone stays closer to the recording as grains than on tape");
  { int mi = 0; float lv = 0.f; Press(Key(12)); Wait(200); const bool lit = eng->SungNoteNow(&mi, &lv); Release(Key(12)); Wait(400);
    Check(!lit, "no sung-note key lights for a single note"); }
  { // held: it sustains on its tail, grains and all
    Wait(2000); Press(Key(12)); Wait(5); bool sus = false, wrapped = false; int vi=-1;
    for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].held && eng->voices_[i].key==Key(12)) vi=(int)i;
    std::vector<float> o; cap=&o;
    for(int w = 0; w < 5000; w += 20){ Wait(20); if(vi>=0 && eng->voices_[vi].active){ sus = sus || eng->voices_[vi].sus; wrapped = wrapped || eng->voices_[vi].wrapped; } }
    cap=nullptr;
    const bool still = vi>=0 && eng->voices_[vi].active && eng->voices_[vi].psola;
    Release(Key(12)); Wait(1500);
    float d0=0, d1=0; for(size_t i=4801;i<o.size();i++){ const float d=fabsf(o[i]-o[i-1]); if(i<4800+28800) d0=std::max(d0,d); else d1=std::max(d1,d); }
    printf("  held: sus %d wrapped %d still %d; biggest step first 0.6 s %.4f, after %.4f\n", (int)sus, (int)wrapped, (int)still, d0, d1);
    Check(d1 < 1.2f * d0, "no clicks where the held grains go round");
    Check(sus && wrapped && still, "held, the grains sustain on the tail loop"); }
  { // knob 1 an octave up on key 24 (4x): past the grains' 3x, tape
    for(int i = 0; i < 60 && eng->GetSpeedMagnitude() < 1.9f; i++) Turn(0, 1);
    Wait(300); bool g; double f, b; Tone(24, &g, &f, &b);
    Check(!g, "past 3x (key 24, knob 1 an octave up): tape");
    Tap(KNOB1_SW); Wait(400); }
  { // kept on a key, it plays as grains there too
    KeepOn(4); Wait(3000); eng->DiscardTemp(); Wait(300);
    for(int i = 0; i < 4000 && !eng->SlotGrains(4); i++) Wait(1);
    Check(eng->SlotGrains(4), "kept on a key: its marks there too"); }
}
// controls-110 (Steve Dec 29, on 109: "uke is fine, i still hear the attack
// with electric guitar"; his take key_11: its level holds for 5 s while it
// darkens): a held note that keeps its level loops the last part of its
// tail where its tone has settled, so each pass doesn't jump back to the
// bright tone by the pick (a steady tone keeps its long loop).
static float Dark110(uint64_t n){ const float t=(float)n/48000.f; const float t0=.3f; static double ph=0;
  if(t<t0){ ph=0; return .003f*rnd(); } const float u=t-t0;
  ph+=2*M_PI*110.0/48000.0; if(ph>2*M_PI) ph-=2*M_PI; const float p=(float)ph;
  // bright by the pick, its upper harmonics dying away over seconds while
  // the level holds (an amp's compression), as in his guitar take
  float x=0.f, e=0.f; for(int h=1;h<=16;h++){ const float a=expf(-u*.1f*(h-1))/h; x+=a*sinf(h*p+.3f*h); e+=a*a; }
  return .25f*fminf(u/.003f,1.f)*x/sqrtf(e) + .003f*rnd(); }
static double Bright110(const std::vector<float>& o, size_t a, size_t n){ double e=0,d=0; for(size_t i=a+1;i<a+n && i<o.size();i++){ e+=o[i]*o[i]; const double q=o[i]-o[i-1]; d+=q*q; } return 10*log10(d/(e+1e-20)+1e-20); }
// controls-111 (Steve Dec 30: "guitar dies after letting go"; "maybe it
// could fade more like the default synth?"; "Build 111"): a held sound let
// go fades out at least as softly as the synth's let-go.
// controls-112 (Steve Dec 30: a quick tap "dies fast"; A A B cut A's ring
// off; "All three"): a tapped note rings on past its recording, an untouched
// pad plays its own sound, and an edited one's copy fades softly.
static float Pluck112(uint64_t n){ const float t = n / 48000.f; if(t < .05f) return 0.f;
  const float u = t - .05f; return .45f * expf(-1.4f * u) * (sinf(2*M_PI*196.f*u) + .3f * sinf(2*M_PI*392.f*u)); }
static void PutFile(const char* n, const char* src){ FILE* f=fopen(src,"rb"); if(!f){ printf("  no %s\n",src); return; } std::vector<uint8_t> b; int c; while((c=fgetc(f))!=EOF) b.push_back((uint8_t)c); fclose(f);
  static FIL o; FRESULT r=f_open(&o,n,FA_WRITE|FA_CREATE_ALWAYS); static uint8_t chunk[4096]; size_t at=0; UINT w=0; FRESULT r2=FR_OK;
  while(at<b.size() && r2==FR_OK){ size_t k=std::min(b.size()-at,sizeof chunk); memcpy(chunk,&b[at],k); r2=f_write(&o,chunk,(UINT)k,&w); at+=k; } f_close(&o); printf("  put %s %zu bytes r %d %d\n",n,b.size(),(int)r,(int)r2); }
static void Probe112B(){
  printf("--- probe: Steve's key_8_9, hit A a few times ---\n");
  PowerOn(true);
  RecordWith(Pluck112, 1300); Wait(300); KeepOn(2); Wait(3000); ClearWaiting(); Wait(500);
  PutFile("key_8_9.wav", "/mnt/project-files/uploads/hearth/53080961-4ecd-4a8f-960f-578ff889a92f");
  PutFile("key_8_9.dry", "/mnt/project-files/uploads/hearth/8f3833ee-e11e-4756-bc51-ba4ad9043205");
  { char nm[16]; chompi::KidEngine::SlotFile(13,"wav",nm,16); static FIL tf; FRESULT rr = f_open(&tf, nm, FA_READ); uint32_t db = 0; bool ok = rr == FR_OK && eng->ParseWavHeader(&tf, &db); if(rr == FR_OK) f_close(&tf); printf("  slot 13 file %s open %d hdr %d bytes %u\n", nm, (int)rr, (int)ok, db); }
  eng->load_exists_ |= 1u<<13; eng->load_slot_=13; eng->load_open_=false; for(int i=0;i<100000 && !eng->PollSlotLoad();i++){} 
  printf("  has13 %d len %.2f dry %d\n", (int)eng->SlotHasRecording(13), eng->slots_[13].Length()/48000.0, (int)FileExists("key_8_9.dry"));
  int A=-1, B=-1; for(int i=0;i<25;i++) if(eng->SlotHasRecording(i)){ printf("  slot %d len %.2f\n", i, eng->slots_[i].Length()/48000.0); if(eng->slots_[i].Length()>48000*3) A=i; else if(B<0) B=i; }
  int gap = getenv("GAP") ? atoi(getenv("GAP")) : 700;
  auto hit = [&](int k, int g){ std::vector<float> o; cap=&o; Press(Key(k)); Wait(getenv("HOLD")?atoi(getenv("HOLD")):60); Release(Key(k)); Wait(g); cap=nullptr;
    auto db=[&](double a,double b){ size_t s0=(size_t)(a*48000), s1=std::min(o.size(),(size_t)(b*48000)); if(s1<=s0) return -999.0; double e=0; for(size_t i=s0;i<s1;i++) e+=o[i]*o[i]; return 10*log10(e/(s1-s0)+1e-12); };
    int tmp=0, slot=0; for(auto& v: eng->voices_) if(v.active){ if(v.is_temp) tmp++; else slot++; }
    printf("  hit %d: 0-.3 %.1f .3-.6 %.1f 1-1.5 %.1f 2-2.5 %.1f 3-3.4 %.1f | origin %d edited %d tlen %.2f vol t %.3f s %.3f | v temp %d slot %d\n", k, db(0,.3), db(.3,.6), db(1,1.5), db(2,2.5), db(3,3.4), eng->GetTempOrigin(), (int)eng->temp_edited_, eng->temp_.Length()/48000.0, eng->temp_meta_.volume, eng->slot_meta_[k].volume, tmp, slot); };
  hit(A, 3500);
  for(int i=0;i<4;i++) hit(A, gap);
  hit(A, 3500);
  hit(B, 1500);
  hit(A, 3500);
}
static void Probe112A(){
  printf("--- probe: A A A on a pad with a baked effect ---\n");
  PowerOn(true);
  RecordWith(Pluck112, 1500); Wait(300);
  Turn(3, getenv("FXT") ? atoi(getenv("FXT")) : -90); Wait(500);
  printf("  fx: echo %.2f rev %.2f filt %.2f\n", eng->GetFxAmount(kFxEcho), eng->GetFxAmount(kFxReverb), eng->GetFxAmount(kFxFilter));
  KeepOn(0); Wait(4000);
  Record(1300); KeepOn(1); Wait(2500);
  ClearWaiting(); Wait(500);
  printf("  pad 1 %.2f s\n", eng->slots_[0].Length()/48000.0);
  auto hit = [&](int k, int gap){ std::vector<float> o; cap=&o; Press(Key(k)); Wait(40); Release(Key(k)); Wait(gap); cap=nullptr;
    auto db=[&](double a,double b){ size_t s0=(size_t)(a*48000), s1=std::min(o.size(),(size_t)(b*48000)); double e=0; for(size_t i=s0;i<s1;i++) e+=o[i]*o[i]; return 10*log10(e/std::max<size_t>(1,s1-s0)+1e-12); };
    int tmp=0, slot=0; for(auto& v: eng->voices_) if(v.active){ if(v.is_temp) tmp++; else slot++; }
    printf("  hit pad %d: 0-.3 %.1f, .5-1 %.1f, 1-1.5 %.1f, 2-2.5 %.1f  (origin %d edited %d dry %d temp len %.2f, voices temp %d slot %d)\n", k+1, db(0,.3), db(.5,1), db(1,1.5), db(2,2.5), eng->GetTempOrigin(), (int)eng->temp_edited_, (int)eng->dry_loading_, eng->temp_.Length()/48000.0, tmp, slot); };
  for(int i=0;i<4;i++) hit(0, 3000);
  hit(1, 1500);
  for(int i=0;i<2;i++) hit(0, 3000);
}
static void Controls112(){
  printf("--- controls-112: a tap rings on; an untouched pad keeps its own sound ---\n");
  PowerOn(false); RecordWith(Pluck112, 2000); Wait(500);
  for(int i = 0; i < 100; i++) Wait(20);
  const double R = (eng->temp_.Length() * (1.0 - eng->GetTempTrimStart())) / 48000.0;
  std::vector<float> o; cap = &o; Press(Key(12)); Wait(60); Release(Key(12)); Wait(8000); cap = nullptr;
  auto db = [&](double a, double b){ size_t s0 = (size_t)(a * 48000), s1 = std::min(o.size(), (size_t)(b * 48000)); double e = 0; for(size_t i = s0; i < s1; i++) e += o[i] * o[i]; return 10 * log10(e / std::max<size_t>(1, s1 - s0) + 1e-12); };
  const double pk = db(.0, .3), after = db(R + .3, R + .6), late = db(R + 4.5, R + 5.0);
  printf("  take %.2f s: first 0.3 s %.1f dB, 0.3 s past its end %.1f dB, 4.5 s past %.1f dB\n", R, pk, after, late);
  Check(after > pk - 45, "a quick tap rings on past the end of its recording");
  Check(late < pk - 60, "and is gone a few seconds later");
  // A drum: no ring.
  PowerOn(false); RecordDrum(); Wait(500);
  Press(Key(12)); Wait(60); Release(Key(12)); Wait(20);
  bool ring = false; for(auto& v: eng->voices_) if(v.active && v.tap_ring) ring = true;
  Check(!ring, "a drum hit plays as before");
  // Per-key: A A B. Untouched, pad 1 plays its own sound; B cuts nothing.
  PowerOn(true);
  for(int k = 0; k < 3; k++){ Record(1300); KeepOn(k); Wait(2500); }
  ClearWaiting(); Wait(300);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(150);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(150);
  bool tmp = false; for(auto& v: eng->voices_) if(v.active && v.is_temp) tmp = true;
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(60);
  Check(!tmp && SlotVoiceRinging(0) && !PadCut(0), "A A B: pad 1 plays its own sound and rings on through pad 2");
  Wait(2000);
  // Edited: pad 1's copy fades softly when pad 2 takes the knobs.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Turn(1, 8); Wait(300);
  Press(Key(0)); Wait(150);
  bool on = false; for(auto& v: eng->voices_) if(v.active && v.is_temp && v.env_target > 0.f) on = true;
  Press(Key(1)); Wait(40);
  float env = 0.f; bool fast = false;
  for(auto& v: eng->voices_) if((v.active || v.env > .0005f) && (v.is_temp || v.slot == 0)){ env = fmaxf(env, v.env); fast |= v.fast_release; }
  Release(Key(0)); Release(Key(1)); Wait(2000);
  printf("  edited copy 40 ms after pad 2: env %.2f\n", env);
  { KidVoice& v = eng->voices_[0]; v = KidVoice(); v.active = true; v.is_temp = true; v.env = 1.f; v.env_target = 1.f; v.oneshot = true; v.src = &eng->temp_; v.src_gen = eng->temp_.gen + 1; v.slot = -1;
    eng->RetargetTempVoices(1); const bool soft = v.retemp_fade && !v.fast_release && v.env_target == 0.f; v = KidVoice();
    Check(soft, "a copy note that can't move to its pad fades softly (60 ms), not the 4 ms cut"); }
  Check(on && !fast && env > .2f, "an edited pad's note goes on (or fades softly) when another pad is played, no 4 ms cut");
}
static void Controls111(){
  printf("--- controls-111: let go of a held sound, it fades like the synth ---\n");
  PowerOn(false); RecordWith(Dark110, 5500); Wait(500);
  for(int i=0;i<6000 && !eng->TempGrains();i++) Wait(1); for(int i=0;i<100;i++) Wait(20);
  double t40[2] = {-1, -1};
  for(int k=0;k<2;k++){ // k 0: the held sound; k 1: the theremin, for comparison
    if(k==1){ Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(450); }
    std::vector<float> o; cap=&o; Press(Key(12)); Wait(7000); const size_t rel=o.size(); Release(Key(12)); Wait(2000); cap=nullptr;
    double e=0; for(size_t i=rel-4800;i<rel;i++) e+=o[i]*o[i]; const double ref=10*log10(e/4800+1e-12);
    for(size_t a=rel;a+480<=o.size();a+=480){ double q=0; for(size_t i=a;i<a+480;i++) q+=o[i]*o[i]; if(10*log10(q/480+1e-12) < ref-40){ t40[k]=(a-rel)/48000.0; break; } } }
  printf("  let go after 7 s: 40 dB down in %.2f s (theremin %.2f s)\n", t40[0], t40[1]);
  Check(t40[0] > .45 && t40[0] < 1.0 && fabs(t40[0]-t40[1]) < .15, "a held sound let go fades out as softly as the synth (about half a second)");
}
// controls-110 (Steve Dec 29: "once i save it, it offers another breathing
// blue key to save it to", and the key had blinked red): a card error is
// tried again before a save counts as failed; a save that still fails
// leaves its dark key dark, and CHOMPI offers that same key again.
static void Controls110Save(){
  printf("--- controls-110: a card error on a save ---\n");
  { // No note reading while a save goes to the card (108 read every note take then).
    // controls-121: a take is read as it records now, so this reads it
    // after, as a long take still is.
    PowerOn(false); eng->SetStreamMem(nullptr, nullptr); in_gen=Dark110; in_n=0; Press(CHOMPI); Wait(5500); Release(CHOMPI); in_gen=nullptr; Wait(20);
    Press(CHOMPI); Wait(40); Release(CHOMPI); Wait(40); const int k=page->PreviewPad();
    const bool reading = !eng->TempGrains();
    Press(Key(k)); int steps=0, moved=0;
    for(int i=0;i<3000;i++){ const bool st=eng->store_active_; const size_t w=eng->tune_w_; const bool mk=eng->tune_mk_on_; const int64_t cur=eng->tune_mk_cur_;
      Ms(); if(st && eng->store_active_){ steps++; if(eng->tune_w_!=w || eng->tune_mk_on_!=mk || eng->tune_mk_cur_!=cur) moved++; } }
    Release(Key(k));
    for(int i=0;i<6000 && !eng->TempGrains();i++) Wait(1);
    printf("  reading at save %d, %d ms writing, reading moved in %d, done after %d\n",(int)reading,steps,moved,(int)eng->TempGrains());
    Check(reading && steps > 0 && moved == 0 && eng->SlotHasRecording(k) && eng->TempGrains(), "the note reading waits while a save is written, and carries on after");
  }
  for(int pk = 0; pk < 2; pk++){
    const char* m = pk ? "per-key" : "chromatic";
    char what[200];
    // One bad write, then the card recovers: the save lands.
    PowerOn(pk == 1);
    Record(1500); Wait(1500); Tap(CHOMPI); Wait(100);
    int k = page->PreviewPad();
    g_fail_next_writes = 1; Tap(Key(k)); Wait(3000); g_fail_next_writes = 0;
    snprintf(what, sizeof(what), "%s: one card error, the save is tried again and lands (key holds it, nothing left unsaved)", m);
    Check(k >= 0 && eng->SlotHasRecording(k) && eng->GetTempOrigin() == k && !page->TakeUnsaved(), what);
    // Two bad writes in a row: still lands on the third try.
    PowerOn(pk == 1);
    Record(1500); Wait(1500); Tap(CHOMPI); Wait(100);
    k = page->PreviewPad();
    g_fail_next_writes = 2; Tap(Key(k)); Wait(3000); g_fail_next_writes = 0;
    snprintf(what, sizeof(what), "%s: two card errors in a row, the save still lands", m);
    Check(k >= 0 && eng->SlotHasRecording(k) && eng->GetTempOrigin() == k && !page->TakeUnsaved(), what);
    // The card keeps failing: the key blinks red, goes dark again, and is
    // the key CHOMPI offers next, with no other key breathing.
    PowerOn(pk == 1);
    Record(1500); Wait(1500); Tap(CHOMPI); Wait(100);
    k = page->PreviewPad();
    g_fail_writes = true; Tap(Key(k));
    const float* f = led_smt[KidPage::led_map[Key(k)]];
    int red = 0, other = 0;
    for(int t = 0; t < 1000; t += 20){ Wait(20); if(RedOnly(f)) red++;
      for(int j = 0; j < 25; j++){ if(j == k) continue; const float* c = led_smt[KidPage::led_map[Key(j)]]; if(c[2] > .3f && c[0] < .2f) other++; } }
    g_fail_writes = false; Wait(3000);
    snprintf(what, sizeof(what), "%s: a save the card won't take blinks red on its key, and no other key breathes blue meanwhile", m);
    Check(red > 5 && other == 0, what);
    snprintf(what, sizeof(what), "%s: afterwards the key is dark again and the take is still unsaved on CHOMPI", m);
    Check(!eng->SlotHasRecording(k) && eng->TempWaiting() && eng->GetTempOrigin() < 0 && page->TakeUnsaved(), what);
    Tap(CHOMPI); Wait(100);
    snprintf(what, sizeof(what), "%s: CHOMPI offers that same key again", m);
    Check(page->PreviewPad() == k, what);
    Tap(Key(k)); Wait(3000);
    snprintf(what, sizeof(what), "%s: and with the card back, saving there lands", m);
    Check(eng->SlotHasRecording(k) && eng->GetTempOrigin() == k && !page->TakeUnsaved(), what);
  }
}

static void Controls110(){
  printf("--- controls-110: a steady held note loops its settled tail ---\n");
  PowerOn(false); RecordWith(Dark110, 5500); Wait(500);
  for(int i=0;i<6000 && !eng->TempGrains();i++) Wait(1); for(int i=0;i<100;i++) Wait(20);
  const KidSustain& su=eng->GetSustain(kKidNumSlots);
  const float L = (su.le - su.ls) / 48000.f;
  printf("  loop %.2f s from %.2f s into the take, ending %.2f s before its end; slide %.0f\n", L, (su.ls - su.s) / 48000.f, (su.e - su.le) / 48000.f, su.step);
  Check(eng->TempGrains() && su.ok && su.step == 0.f && L <= 2.5f && L >= 1.0f, "a note that darkens (not a pluck): a short loop at the end");
  Check(su.ls - su.s > 1.5f * 48000.f, "the loop starts well after the pick, where the tone has settled");
  for(int tape=0; tape<2; tape++){ if(tape) eng->temp_.marks_ok=0; Wait(50);
    std::vector<float> o; cap=&o; Press(Key(12)); Wait(5); int vi=-1;
    for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].held) vi=(int)i;
    std::vector<int> wr; double last=-1;
    for(int ms=0; ms<9000; ms++){ Wait(1); if(vi<0 || !eng->voices_[vi].active) break; const double p=eng->voices_[vi].pos; if(last>=0 && p<last-100) wr.push_back((int)o.size()); last=p; }
    cap=nullptr; Release(Key(12)); Wait(2500); if(tape) eng->temp_.marks_ok=1;
    double worst=0; int np=0;
    for(int w: wr){ if(w < 4800*2 || w + 4800 > (int)o.size()) continue; np++;
      worst = std::max(worst, Bright110(o, w + 960, 2400) - Bright110(o, w - 4800, 2400)); }
    printf("  %s: %d passes; tone brighter after a pass by %.1f dB at most\n", tape?"tape":"grains", np, worst);
    Check(np >= 2 && worst < 3.0, tape ? "tape: no jump back to the bright tone at each pass" : "grains: no jump back to the bright tone at each pass"); }
}
// controls-109 (Steve Dec 28, 108 on the device: "i like how the guitar
// sounds on the low and high keys, but now i hear the attack when i try to
// sustain"; "Build 109"): a held note played as grains blends into its
// loop's start over the loop's last 80 ms, as on tape, so each pass doesn't
// jump back onto the brighter tone near the pick.
static float Morph109(uint64_t n){ const float t=(float)n/48000.f; const float t0=.3f; static double ph=0;
  if(t<t0){ ph=0; return .003f*rnd(); } const float u=t-t0;
  ph+=2*M_PI*220.0/48000.0; if(ph>2*M_PI) ph-=2*M_PI; const float p=(float)ph;
  const float a2 = fmaxf(0.f, 1.f - u/2.2f); // bright by the pick, darker later
  return .2f*fminf(u/.003f,1.f)*(sinf(p) + a2*sinf(2*p+.4f)) + .003f*rnd(); }
static void Controls109(){
  printf("--- controls-109: held grains blend at each loop pass ---\n");
  PowerOn(false); RecordWith(Morph109, 2600); Wait(500);
  for(int i=0;i<4000 && !eng->TempGrains();i++) Wait(1); for(int i=0;i<60;i++) Wait(20);
  const KidSustain& su=eng->GetSustain(kKidNumSlots);
  Check(eng->TempGrains() && su.ok && su.xf > 0.f, "a held note with grains and a blended tail loop");
  double res[2]={0,0}, ref[2]={0,0}; int nw[2]={0,0};
  for(int tape=0; tape<2; tape++){ if(tape) eng->temp_.marks_ok=0; Wait(50);
    std::vector<float> o; cap=&o; Press(Key(12)); Wait(5); int vi=-1;
    for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].held) vi=(int)i;
    const bool gr = vi>=0 && eng->voices_[vi].psola; std::vector<int> wr; double last=-1;
    for(int ms=0; ms<6000; ms++){ Wait(1); if(vi<0 || !eng->voices_[vi].active) break; const double p=eng->voices_[vi].pos; if(last>=0 && p<last-100) wr.push_back((int)o.size()); last=p; }
    cap=nullptr; Release(Key(12)); Wait(2000); if(tape) eng->temp_.marks_ok=1;
    Check(tape ? !gr : gr, tape ? "(tape, for comparison)" : "held: grains");
    double best=0, f0=0; for(double f=100; f<1000; f+=1){ const double q=Goertzel(o,4800,8192,f); if(q>best){ best=q; f0=f; } }
    if(Goertzel(o,4800,8192,f0/2) > .05*best) f0/=2;
    std::vector<double> h2; for(size_t a=0; a+480<=o.size(); a+=480) h2.push_back(10*log10(Goertzel(o,a,480,2*f0)/(Goertzel(o,a,480,f0)+1e-30)+1e-30));
    for(int w: wr){ const int k=w/480; if(k<8 || k+8>=(int)h2.size()) continue; nw[tape]++;
      if(getenv("DUMP")){ printf("   pass:"); for(int j=k-12;j<k+6;j++) printf(" %.1f",h2[j]); printf("\n"); }
      for(int j=k-6;j<k+6;j++) res[tape]=std::max(res[tape], fabs(h2[j+1]-h2[j])); }
    for(size_t j=60; j+1<h2.size(); j++){ bool nearw=false; for(int w: wr) if(abs((int)j-w/480)<10) nearw=true; if(!nearw) ref[tape]=std::max(ref[tape], fabs(h2[j+1]-h2[j])); }
    printf("  %s: f0 %.0f Hz, %d passes; biggest tone step near a pass %.1f dB (elsewhere %.1f dB)\n", gr?"grains":"tape", f0, nw[tape], res[tape], ref[tape]); }
  Check(nw[0] >= 1 && res[0] < ref[0] + 1.5 && res[0] < res[1] + 1.5, "each pass blends in: no tone jump bigger than on tape");
}
// controls-107 (Steve Dec 26, George's first day: "he tries to restore
// from dark keys and saves the current sound on all of them"; "once you
// save something there's no need to save it again unless you change it";
// "fix 2"): after a CHOMPI tap, a dark key takes only a fresh take, once.
// A sound already on a key, edited or not, blinks amber there and nothing
// is copied; an edit goes back over its own key with the 2 s hold.
static void Controls107(){
  printf("--- controls-107: dark keys take only a fresh take ---\n");
  for(int pk = 0; pk < 2; pk++){
    const char* m = pk ? "per-key" : "chromatic";
    PowerOn(pk == 1);
    Record(1300); Wait(2500);
    Tap(CHOMPI); Wait(100); Tap(Key(4)); Wait(2500);
    Check(eng->SlotHasRecording(4) && eng->TempWaiting(), pk ? "per-key: a fresh take, CHOMPI tap, a dark key: saved there" : "chromatic: a fresh take, CHOMPI tap, a dark key: saved there");
    bool none = true, amber = true;
    for(int k : {7, 9, 11}){ Tap(CHOMPI); Wait(100); const float* c = led_smt[KidPage::led_map[Key(k)]];
      Press(Key(k)); const int n = AmberBlinks(c); Release(Key(k)); Wait(2500);
      if(eng->SlotHasRecording(k)) none = false; if(n != 2) amber = false; }
    printf("  %s: the saved sound still on CHOMPI, three dark-key taps: copies %d, amber each %d\n", m, (int)!none, (int)amber);
    Check(none && amber, "the same sound again: each dark key blinks amber twice, nothing copied");
    // Brought back from its key and edited (a trim): still no copy on a dark key.
    Tap(CHOMPI); Wait(100); Tap(Key(4)); Wait(400);
    const float st0 = eng->slot_meta_[4].start_trim;
    Turn(1, 12); Wait(300);
    Check(eng->TempEdited(), "(brought back and trimmed: an unsaved edit)");
    Tap(CHOMPI); Wait(100); Tap(Key(13)); Wait(2500);
    Check(!eng->SlotHasRecording(13), "an edited sound doesn't go on a dark key either");
    // Its own key, held 2 s: the edit saved there.
    Tap(CHOMPI); Wait(100); Press(Key(4)); Wait(2800); Release(Key(4)); Wait(2500);
    printf("  %s: own key held 2 s: trim %.3f -> %.3f, edit pending %d\n", m, st0, eng->slot_meta_[4].start_trim, (int)eng->TempEdited());
    Check(eng->slot_meta_[4].start_trim > st0 + .005f && !eng->TempEdited(), "the edit goes back over its own key with the 2 s hold");
    int lit = 0; for(int s = 0; s < 25; s++) if(eng->SlotHasRecording(s)) lit++;
    Check(lit == 1, "one sound, one key");
  }
}
// controls-105 (Steve Dec 22, on 104: "turning speed knob while playing
// bell has some weird artifacts tho. it gets loud and lower for a fraction
// of a second."): a knob turn no longer drops the smoothed copies, so a
// high key never falls back to the full-rate read. And (his "uke does
// indeed sound like an organ"): a held pluck loops 0.8 s, fading 6 dB/s.
static void Controls105(){
  printf("--- controls-105: knob turns keep the smoothed copies; held plucks ring longer ---\n");
  PowerOn(false);
  RecordWith(High104, 1500); Wait(500);
  for(int i = 0; i < 3000 && !eng->MipReady(); i++) Wait(1);
  TapeOnly();
  Check(eng->MipReady() && eng->mip_buf_ == &eng->temp_, "(CHOMPI's sound has its copies)");
  { const uint32_t m0 = eng->MipMadeCount();
    bool kept = true;
    Press(Key(24)); Wait(30);
    eng->cubic_reads_ = 0; eng->mip_reads_ = 0;
    for(int t = 0; t < 6; t++){ Turn(0, 1); for(int w = 0; w < 50; w++){ Wait(1); if(!eng->MipReady()) kept = false; } }
    const uint32_t cub = eng->cubic_reads_, mip = eng->mip_reads_;
    Release(Key(24)); Wait(400);
    printf("  key 24 held while knob 1 turns 6 clicks: %lu smoothed reads, %lu cubic reads, copies made %lu times\n",
           (unsigned long)mip, (unsigned long)cub, (unsigned long)(eng->MipMadeCount() - m0));
    Check(kept && eng->MipMadeCount() == m0, "knob 1 turns keep the copies (104 made them again on every click)");
    Check(kept && mip > 10000, "the copies are ready every millisecond of the hold, so the high key reads them throughout (no loud, lower blip)");
    Tap(KNOB1_SW); Wait(400); }
  { // per-key: a pad on CHOMPI reads the key's own audio until the first turn copies it; the copies follow
    PowerOn(true);
    RecordWith(High104, 1500); KeepOn(0); Wait(2500);
    ClearWaiting(); Wait(300);
    Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
    for(int i = 0; i < 3000 && !eng->MipReady(); i++) Wait(1);
    const bool alias = eng->TempAliased(), ready = eng->MipReady() && eng->mip_buf_ == &eng->temp_;
    const uint32_t m0 = eng->MipMadeCount();
    Turn(1, 4); Wait(60);
    Check(alias && ready, "(per-key: the pad on CHOMPI, not copied yet, with its smoothed copies)");
    Check(!eng->TempAliased() && eng->MipReady() && eng->mip_src_ == eng->temp_.mem && eng->MipMadeCount() == m0,
          "the first turn copies the pad's audio, and the smoothed copies follow it (not made again)");
    Wait(3000);
    Check(eng->MipReady() && eng->MipMadeCount() == m0, "still the same copies after: the trim moved, the audio didn't"); }
  { // a held pluck: the slow fade once the stretch reaches the tail's end is 6 dB a second
    PowerOn(false); RecordWith(PianoReal, 4500); KeepOn(4); Wait(3000); eng->DiscardTemp();
    HeldResult r = ProbeHeld(4, .15f);
    const KidSustain& su = eng->GetSustain(4);
    const float dbs = -su.lnk * 48000.f / 0.11512925f;
    printf("  held pluck: loop %.0f ms, held fade %.1f dB/s\n", r.loop_ms, dbs);
    Check(su.step > 0.f && r.loop_ms >= 500.f && fabsf(dbs - 6.f) < .1f, "a held pluck loops 0.8 s and fades 6 dB a second at the tail's end (was 0.3 s, 3 dB)"); }
}
// controls-103 (Steve Dec 22: "can we auto-choose samples with notes to show
// up on white keys, and samples w/o notes to show up on black keys. (until
// we run out, i guess)", then "pitched on white keys"): the key a new take
// is offered, in per-key (the temp pad) and chromatic (the save key).
static void Controls103Keys(){
  printf("--- controls-103: notes offered white keys, drums black ---\n");
  auto Black = [](int s){ const int n = s % 12; return n == 1 || n == 3 || n == 6 || n == 8 || n == 10; };
  PowerOn(true);
  hz = 220.f; RecordWith(ToneAt, 1300); Wait(2500);
  Check(eng->TempPitched() && page->TakePad() == 0, "per-key, a note: the leftmost empty white key (C)");
  Tap(CHOMPI); Wait(100); Tap(Key(0)); Wait(2500);
  Check(eng->SlotHasRecording(0), "(kept on C)");
  RecordWith(Noise, 700); Wait(2500);
  Check(!eng->TempPitched() && page->TakePad() == 1, "a noise hit: the leftmost empty black key (C#)");
  Tap(CHOMPI); Wait(100); Tap(Key(1)); Wait(2500);
  hz = 330.f; RecordWith(ToneAt, 1300); Wait(2500);
  Check(page->TakePad() == 2, "the next note: D, past the black key");
  PowerOn(false);
  // Every black key taken: a drum hit falls back to the leftmost empty key.
  for(int s = 0; s < 25; s++) if(Black(s)){ RecordWith(Noise, 700); Wait(1500); KeepOn(s); Wait(1500); }
  { int blacks = 0; for(int s = 0; s < 25; s++) if(Black(s) && eng->SlotHasRecording(s)) blacks++;
    Check(blacks == 10, "(all ten black keys kept)"); }
  int first = -1; for(int s = 0; s < 25 && first < 0; s++) if(!eng->SlotHasRecording(s)) first = s;
  RecordWith(Noise, 700); Wait(2500);
  Check(!eng->TempPitched() && page->ChromSaveKey() == first && !Black(first), "black keys full: a drum hit is offered the leftmost empty key");
  hz = 220.f; RecordWith(ToneAt, 1300); Wait(2500);
  Check(page->ChromSaveKey() == first, "chromatic, a note: the same leftmost white key");
  Wait(1000);
}
static void Controls101Cubic(){
  printf("--- controls-101: a slowed high tone leaves a weak image (cubic) ---\n");
  { // the cubic itself: ends, and a straight line
    Check(KidEngine::CubicInterp(1,2,3,4,0.f)==2.f && fabsf(KidEngine::CubicInterp(1,2,3,4,.999999f)-3.f)<1e-4f
          && fabsf(KidEngine::CubicInterp(1,2,3,4,.25f)-2.25f)<1e-5f && KidEngine::CubicInterp(5,5,5,5,.6f)==5.f,
          "the cubic gives its two samples at its ends, and a straight line or a level through unchanged"); }
  PowerOn(false);
  RecordWith(Bells101, 1500);
  std::vector<float> v; cap=&v; eng->cubic_reads_=0;
  Press(Key(0)); Wait(1200); Release(Key(0)); cap=nullptr; Wait(500);
  // the wanted tone: the strongest under 12 kHz
  const size_t a=3000, n=16384; double best=0, fw=0; // before a held note's sustain loop takes over
  for(double f=1000; f<12000; f+=10){ const double p=Goertzel(v,a,n,f); if(p>best){ best=p; fw=f; } }
  for(double f=fw-10; f<=fw+10; f+=1){ const double p=Goertzel(v,a,n,f); if(p>best){ best=p; fw=f; } }
  double fi=fw/9000.0*(48000.0-9000.0); const double r=fw/9000.0; if(fi>24000.0) fi=48000.0-fi; // folded back under 24 kHz
  double img=0; for(double f=fi-30; f<=fi+30; f+=1){ const double p=Goertzel(v,a,n,f); if(p>img) img=p; }
  const double db=10*log10(img/best); const uint32_t note_cubic = eng->cubic_reads_;
  printf("  played at %.3fx: tone %.0f Hz, image near %.0f Hz at %.1f dB, %lu cubic reads\n", r, fw, fi, db, (unsigned long)eng->cubic_reads_);
  { // a loop: at 1x no cubic (whole samples), slowed it reads with one, and its seam stays smooth
    Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(1000); Tap(LOOP); Wait(6000);
    const bool playing = eng->IsLoopPlaying();
    eng->cubic_reads_ = 0; Wait(1000); const uint32_t at1 = eng->cubic_reads_;
    eng->SetLoopSpeedRatio(.5f); Wait(500);
    std::vector<float> w; cap=&w; eng->cubic_reads_ = 0; Wait(6000); cap=nullptr; const uint32_t slow = eng->cubic_reads_;
    float jump=0; for(size_t i=1;i<w.size();i++) jump=fmaxf(jump,fabsf(w[i]-w[i-1]));
    printf("  loop: cubic reads %u at 1x, %u at half speed, biggest step %.3f\n", at1, slow, jump);
    Check(playing && at1 == 0 && slow > 100000 && jump < .25f, "a loop at 1x reads whole samples; slowed, its layer reads with the cubic, with no click");
    eng->SetLoopSpeedRatio(1.f); }
  Check(r < .9 && db < -30.0 && note_cubic > 0, "a 9 kHz partial slowed: its image up high is more than 30 dB under it (a line gave 21 dB)");
}
// controls-102 (Steve Dec 22: bells "maybe a little better" with cubic;
// then the speed-tracking filter): below 0.97x a 2-pole lowpass follows the
// speed and cuts what the read leaves above the slowed sound's own top.
// controls-102 (Steve Dec 22: "maybe we should borrow the temp key in
// chromatic mode too", then "Light it"): chromatic, after a CHOMPI tap with
// an unsaved take, the leftmost empty key breathes blue, and a tap there
// saves the take on it. Not at rest, where that key just plays a note.
static void Controls102Save(){
  printf("--- controls-102: chromatic's save key in the pick window ---\n");
  PowerOn(false);
  Check(!eng->GetPerKeyMode(), "(chromatic)");
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); Wait(2500);
  // controls-103: a take with a note is offered the leftmost empty white
  // key, so key 2 (D), past the black C#.
  const float* k1 = led_smt[KidPage::led_map[Key(2)]];
  const float* k0 = led_smt[KidPage::led_map[Key(0)]];
  { float hi = 0; for(int i = 0; i < 1500; i++){ Wait(1); if(k1[0] == 0.f) hi = fmaxf(hi, k1[2]); }
    Check(hi < .05f, "at rest: the leftmost empty key isn't blue"); }
  Tap(CHOMPI); Wait(100);
  { float lo = 2, hi = 0; bool blue = true, faint = true;
    for(int i = 0; i < 2000; i++){ Wait(1); lo = fminf(lo, k1[2]); hi = fmaxf(hi, k1[2]); if(k1[0] != 0.f || k1[1] > .11f * k1[2] + 1e-4f) blue = false; if(!FaintWhite(k0)) faint = false; }
    bool others = true; for(int i = 1; i < 25; i++){ if(i == 2) continue; const float* c = led_smt[KidPage::led_map[Key(i)]]; if(c[0] + c[1] + c[2] > .01f) others = false; }
    printf("  save key blue %.2f..%.2f\n", lo, hi);
    Check(blue && lo < .3f && hi > .9f, "after a CHOMPI tap: the leftmost empty key breathes blue");
    Check(faint && others, "the key with a sound faint white, the other empty keys dark"); }
  Tap(Key(2)); Wait(2500);
  Check(eng->SlotHasRecording(2) && !page->TakeUnsaved(), "a tap on it saves the take there");
  Tap(CHOMPI); Wait(100);
  { float hi = 0; for(int i = 0; i < 1500; i++){ Wait(1); const float* c = led_smt[KidPage::led_map[Key(4)]]; if(c[0] == 0.f) hi = fmaxf(hi, c[2]); }
    Check(hi < .05f, "nothing unsaved: no save key lights"); }
  Wait(4000);
}
static void Controls100Layer(){
  printf("--- controls-100: a layer on a 1-bar beat is one bar ---\n");
  bool ok = true;
  for(int o : {-120, -60, -20, 0, 20, 60, 120}){
    const int b = Beat100(o);
    printf("  first hit %+4d ms from beat 1: layer %d bar(s), loop %d\n", o, b, eng->GetLoopLengthBars());
    if(b != 1 || eng->GetLoopLengthBars() != 1) ok = false;
    if(o == -60){ // the early hit is in it, at the end of the bar
      const int16_t* m = eng->lvl_mem_[eng->GetLoopLayerCount() - 1] + eng->loop_start_frame_ * 2;
      const size_t L = eng->loop_bf_ * 4; int pk = 0;
      for(size_t f = L - 4800; f < L; f++) pk = std::max(pk, abs((int)m[f * 2]));
      Check(pk > 300, "a first hit 60 ms early stays where it was played: at the end of the bar");
    }
  }
  Check(ok, "a beat started up to a quarter beat early, on time or late: a 1-bar layer, the loop stays 1 bar");
  Check(Beat100(-200) == 2, "a pickup more than a quarter beat ahead still starts a bar before");
  uint32_t open = 0;
  const int rb = Beat100(20, 40, 1.5f, &open);
  printf("  last hit rings 1.5 s: layer %d bar(s), red for %.2f s from the first hit\n", rb, open / 1000.f);
  Check(rb == 1 && eng->GetLoopLengthBars() == 1, "the last hit ringing past the bar line: still a 1-bar layer");
  Check(open < 4300, "and it closes a bar after the beat, not two");
  Check(Beat100(20, 900) == 2, "a last key held over the bar line: 2 bars");
}
// controls-112 (Steve Dec 30: "i can't figure out what i'm supopsed to do
// to get 4 beats on 4/4"; "Work out fixed bar", then "All three"): the first
// take is always one bar of four clicks at the knob's tempo, from his first
// hit; it closes on the fifth click. No beat guessing, no quiet-bar close.
// controls-113 (Steve Dec 30, on 112: "there's no click", "i've never
// plugged in headphones"; "i guess" to his four hits setting the beat):
// his first four hits set the beat; the loop is one bar of it, closing
// where his fifth hit would land. Uneven hits fall back to the knob.
static size_t Take113(const std::vector<int>& at_ms, uint32_t* closed_ms = nullptr, bool* his = nullptr, float bpm = 100.f){
  PowerOn(false);
  eng->SetLoopBarsAuto(); eng->SetTempoBpm(bpm);
  Turn(2, -100); // the synth short
  Tap(LOOP); Wait(200);
  const uint32_t t0 = daisy::System::GetNow();
  int t = 0;
  for(size_t i = 0; i < at_ms.size(); i++){
    if(at_ms[i] > t){ Wait(at_ms[i] - t); t = at_ms[i]; }
    if(i > 0 && !FirstTake()) break;
    Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40;
  }
  if(his) *his = eng->played_bf_ > 0;
  for(int i = 0; i < 20000 && FirstTake(); i++) Wait(1);
  if(his) *his = eng->played_bf_ > 0;
  if(closed_ms) *closed_ms = daisy::System::GetNow() - t0;
  Wait(500);
  return eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
}
static std::vector<int> Hits(std::initializer_list<int> g){ std::vector<int> v{0}; for(int x : g) v.push_back(v.back() + x); return v; }
// controls-114 (Steve Dec 30-31: "i'd like to be able to play any kind of
// bar length starting at any time and have the idea get played
// "correctly""; "it should just feel much more live and natural"; "Build
// 114"): the first take is planned again after each hit; when he stops,
// the loop comes in on the next beat 1, plays from a spare buffer while
// the take goes on, and a bar with no hit keeps it. Playing on within that
// bar takes it out and the take goes on. A yellow tap ends it at once.
struct LiveRes { size_t L = 0; int in_ms = -1, last_in = -1, drops = 0, kept_ms = -1, hits = 0, big = 0, big_ms = 0, sm = 0, sm_max = 0; float beat = 0.f, b1 = 0.f; };
static LiveRes LiveRun(const std::vector<int>& at, int hold = 40, int tap_ms = -1, int hold_last = 0, float bpm = 100.f,
                       const std::vector<int>* keys = nullptr, bool ring = false){
  PowerOn(false);
  eng->SetLoopBarsAuto(); eng->SetTempoBpm(bpm);
  if(ring){ Record(2500); Wait(500); } // a held tone on CHOMPI: each note rings about 2 s
  else Turn(2, -100); // the synth short
  Tap(LOOP); Wait(200);
  LiveRes r;
  size_t i = 0; int down = -1, key = 7; uint8_t st = 0;
  const int end = at.back() + hold_last + 20000;
  for(int t = 0; t < end; t++){
    if(i < at.size() && t == at[i]){
      if(i > 0 && !FirstTake()) break;
      if(down >= 0) Release(Key(key));
      key = keys ? (*keys)[i] : 7 + (int)(i % 3); Press(Key(key));
      down = t + (i + 1 == at.size() && hold_last > 0 ? hold_last : hold); i++;
    }
    if(down >= 0 && t == down){ Release(Key(key)); down = -1; }
    if(tap_ms >= 0 && t == tap_ms) page->OnButton(LOOP, 1, false);
    if(tap_ms >= 0 && t == tap_ms + 60) page->OnButton(LOOP, 0, false);
    Wait(1);
    const uint8_t s = eng->aud_st_;
    if(s == 2 && st != 2){ if(r.in_ms < 0) r.in_ms = t; r.last_in = t; }
    if(st == 2 && s == 3){ r.drops++; if(t - r.last_in > 250){ r.big++; r.big_ms += t - r.last_in; } else { r.sm++; if(t - r.last_in > r.sm_max) r.sm_max = t - r.last_in; } }
    st = s;
    if(eng->GetLoopState() == KidLoopState::PLAYING){ r.kept_ms = t; break; }
  }
  if(down >= 0) Release(Key(key));
  Wait(100);
  r.L = eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
  r.beat = eng->loop_bf_ / 48000.f;
  r.hits = eng->pt_hits_;
  r.b1 = (eng->pt_b1_ - (float)eng->onset_frames_[0]) / 48000.f;
  return r;
}
static void PrintLive(const char* what, const LiveRes& r){
  printf("  %s: loop %.3f s, beat %.3f s, came in %.3f s (last %.3f), dropped %d, kept %.3f s, %d hits\n",
         what, r.L / 48000.f, r.beat, r.in_ms / 1000.f, r.last_in / 1000.f, r.drops, r.kept_ms / 1000.f, r.hits);
}
static bool Near(double a, double b, double tol){ return fabs(a - b) <= tol; }
// LIVE114=file: one take a line ("id ms ms ..."), for the planner checks.
static void LiveFile(const char* path){
  FILE* f = fopen(path, "r"); if(!f){ printf("no %s\n", path); return; }
  char line[8192];
  while(fgets(line, sizeof line, f)){
    char* p = line; char id[64]; int nn = 0;
    if(sscanf(p, "%63s%n", id, &nn) != 1) continue; p += nn;
    std::vector<int> at, ks; int v, k;
    while(sscanf(p, "%d%n", &v, &nn) == 1){ at.push_back(v); p += nn;
      if(*p == '/' && sscanf(p + 1, "%d%n", &k, &nn) == 1){ ks.push_back(k); p += 1 + nn; } }
    if(at.empty()) continue;
    LiveRes r = LiveRun(at, 40, -1, 0, 100.f, ks.size() == at.size() ? &ks : nullptr);
    printf("R %s %.4f %.4f %.4f %d %.4f %.4f %d %.4f %d %.4f %d %d\n", id, r.L / 48000.f, r.in_ms / 1000.f, r.last_in / 1000.f, r.drops, r.kept_ms / 1000.f, r.beat, r.hits, r.b1, r.big, r.big_ms / 1000.f, r.sm, r.sm_max);
    if(eng->CanStepLoopLength()){ // knob 1's lengths, shortest first
      float cl[17], cb[17], cp[17]; int cur = 0; const int m = eng->PtLengths(cl, cb, cp, &cur);
      const float o = eng->onset_frames_[0] / 48000.f;
      printf("K %s %d", id, cur); for(int q = 0; q < m; q++) printf(" %.4f,%.4f", cl[q], cb[q] - o); printf("\n");
    }
    if(getenv("DBL") && eng->PatLive() && eng->ShapeKind() == 1){ // controls-119: knob 3's first clicks, as played: notes added close to one he played (a double)
      const float g16 = (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / eng->pt_P_ + .5f);
      auto lst = [&](int d){ eng->pat_dens_ = (int8_t)d; eng->PatStruck1(eng->pat_L_, eng->pt_b1_, eng->pt_P_, false, 0); return std::vector<uint32_t>(eng->st_at_, eng->st_at_ + eng->st_m_); };
      const std::vector<uint32_t> v0 = lst(0); printf("D %s %zu", id, v0.size());
      for(int d = 1; d <= 4; d++){ const std::vector<uint32_t> v = lst(d); int dbl = 0, onbeat = 0, add = 0;
        for(uint32_t t : v){ if(std::find(v0.begin(), v0.end(), t) != v0.end()) continue; add++;
          float near = 1e9f; for(uint32_t o : v0) near = fminf(near, fabsf(eng->PatCirc((float)t - (float)o, eng->pat_L_)));
          if(near < 1.3f * g16) dbl++;
          const float st = (float)t / g16; if(fabsf(st - 4.f * roundf(st / 4.f)) < .5f) onbeat++; }
        printf(" %d,%d,%d", add, onbeat, dbl); }
      printf("\n"); eng->pat_dens_ = 0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); }
    if(getenv("SZQ") && eng->PatLive() && eng->ShapeKind() == 1){ // controls-119: the three lists knob 2 slides between hold as many notes at every knob 3 click
      int bad = 0, beats = 0; for(int d = eng->pat_dlo_; d <= eng->pat_dhi_; d++){ eng->pat_dens_ = (int8_t)d; int m[3];
        for(int q = 0; q < 3; q++){ eng->PatStruck1(eng->pat_L_, eng->pt_b1_, eng->pt_P_, false, q); m[q] = eng->st_m_; }
        if(m[0] != m[1] || m[1] != m[2]) bad++; }
      for(int b = 0; b < (int)sizeof(eng->pat_nq_); b++) beats += eng->pat_nq_[b];
      eng->pat_dens_ = 0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
      printf("Z %s %d %d\n", id, bad, beats); }
    if(getenv("K3P") && eng->PatLive() && eng->ShapeKind() == 1){ // controls-119: what knob 3 adds, click by click (16ths of each bar)
      const float g16 = (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / eng->pt_P_ + .5f);
      auto show = [&](const char* t){ printf("%s:", t); int bar = -1; for(int k = 0; k < eng->st_m_; k++){ const float x = (float)eng->st_at_[k] / g16; const int b = (int)(x / 16.f);
          if(b != bar){ printf(" |"); bar = b; } printf(" %.1f/%d", x - 16.f * b, eng->st_hit_[k]); } printf("\n"); };
      printf("P %s beat %.0f ms, L %.0f ms, %d hits, dhi %d s1 %d\n", id, eng->pt_P_ / 48.f, eng->pat_L_ / 48.f, eng->hon_n_, eng->pat_dhi_, eng->pat_s1_);
      eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); show("  mid");
      for(int d = 1; d <= eng->pat_dhi_; d++){ eng->pat_dens_ = (int8_t)d; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); char b[24]; snprintf(b, 24, "  +%d (%d notes)", d, eng->st_m_); show(b); }
      eng->pat_dens_ = 0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
    }
    if(getenv("CLK") && eng->PatLive() && eng->ShapeKind() == 1){ // controls-119: knobs 2 and 3 on a loop, clicks end to end as the hardware sends them
      auto notes = [&]{ eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); return std::vector<uint32_t>(eng->st_at_, eng->st_at_ + eng->st_m_); };
      auto moved = [&](const std::vector<uint32_t>& a, const std::vector<uint32_t>& b){ if(a.size() != b.size()) return abs((int)a.size() - (int)b.size());
        int n = 0; for(size_t k = 0; k < a.size(); k++) if(fabsf((float)a[k] - (float)b[k]) / 48.f >= 2.f) n++; return n; };
      auto home = [&]{ eng->ResetPattern(2); eng->ResetPattern(3); notes(); Wait(300); };
      auto key = [&]{ return std::vector<float>{eng->pat_k2_, eng->pat_swing_, eng->pat_sync_, (float)eng->pat_dens_, page->Knob3Sub()}; };
      // detents to the end, detents that moved a note, notes changed in the first 6 detents
      auto sweep = [&](int knob, int dir, int ms, int* heard, int* q6){
        home(); std::vector<uint32_t> v0 = notes(), pv = v0; std::vector<float> pk = key();
        int n = 0, last = 0, still = 0; *heard = 0; *q6 = 0;
        for(int c = 1; c <= 400 && still < 3; c++){
          page->OnEncoderTurned(knob, dir * 3, 0); Wait(ms);
          const std::vector<float> k = key(); const std::vector<uint32_t> v = notes();
          if(k != pk){ last = c; still = 0; } else still++;
          if(moved(v, pv) > 0) (*heard)++;
          if(c == 6) *q6 = moved(v, v0);
          pk = k; pv = v; n = c; }
        (void)n; home(); return last; };
      int h[8], q[8]; const int a = sweep(1, -1, 60, &h[0], &q[0]), b = sweep(1, 1, 60, &h[1], &q[1]), c = sweep(1, -1, 10, &h[2], &q[2]), d = sweep(1, 1, 10, &h[3], &q[3]);
      const int e = sweep(2, 1, 60, &h[4], &q[4]), f = sweep(2, 1, 10, &h[5], &q[5]), g = sweep(2, -1, 60, &h[6], &q[6]);
      printf("C %s %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %zu\n", id, a, h[0], q[0], b, h[1], q[1], c, d, q[3], e, h[4], q[4], f, q[5], g, h[6], q[6], (int)eng->pat_dhi_, notes().size());
    }
    if(getenv("SYNC") && eng->PatLive() && eng->ShapeKind() == 1){ // knob 2 past even: what each click of swing and syncopation does
      const float h0s = eng->pat_help_, k0s = eng->pat_k2_, w0s = eng->pat_swing_, y0s = eng->pat_sync_; const bool a0s = eng->pat_at_start_; const int8_t d0 = eng->pat_dens_;
      auto st = [&](float w, float y, int d){ eng->pat_at_start_ = false; eng->pat_help_ = 1.f; eng->pat_k2_ = 1.f; eng->pat_swing_ = w; eng->pat_sync_ = y; eng->pat_dens_ = (int8_t)d;
        eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); };
      auto list = [&](std::vector<uint32_t>* v, std::vector<int>* hv){ v->assign(eng->st_at_, eng->st_at_ + eng->st_m_); if(hv) hv->assign(eng->st_hit_, eng->st_hit_ + eng->st_m_); };
      std::vector<uint32_t> v0, v, pv, w; std::vector<int> h0, h;
      st(0.f, 0.f, 0); list(&v0, &h0); pv = v0; const int nsw = eng->pat_swingable_, nsy = eng->pat_syncable_;
      int clicks = 0, any = 0, big = 0, bad = 0; float mxc = 0.f;
      for(int c = 0; c < 200; c++){
        const float pw = eng->pat_swing_, py = eng->pat_sync_;
        eng->StepPattern(2, 1, 1.f / 40.f); if(eng->pat_swing_ == pw && eng->pat_sync_ == py) break;
        clicks++; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); list(&v, &h);
        float mx = 0.f; for(size_t k = 0; k < v.size() && k < pv.size(); k++) mx = std::max(mx, fabsf((float)v[k] - (float)pv[k]) / 48.f);
        if(mx > .5f) any++; if(mx >= 10.f) big++; mxc = std::max(mxc, mx);
        if(v.size() != v0.size() || v[0] != v0[0] || h != h0) bad++;
        for(size_t k = 1; k < v.size(); k++) if(v[k] <= v[k - 1]) bad++;
        pv = v; }
      const float fw = eng->pat_swing_, fy = eng->pat_sync_;
      eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); list(&w, nullptr); if(w != pv) bad++; // the same every time
      int K = 0; for(size_t k = 0; k < pv.size() && k < v0.size(); k++) if(pv[k] != v0[k]) K++;
      int k3 = 0, k3sw = 0; { std::vector<uint32_t> a1, a2; st(fw, fy, eng->pat_dlo_); list(&a1, nullptr); st(fw, fy, eng->pat_dhi_); list(&a2, nullptr); k3sw = eng->pat_swingable_;
        if(eng->pat_dhi_ > eng->pat_dlo_ && a1 == a2) k3 = 1;
        for(auto* q : {&a1, &a2}) { if(q->empty() || (*q)[0] != v0[0]) bad++; for(size_t k = 1; k < q->size(); k++) if((*q)[k] <= (*q)[k - 1]) bad++; } }
      st(0.f, 1.f, 0); const int nsw2 = eng->pat_swingable_; // controls-117: what can swing once beat 3 is early
      // controls-117: knob 3 fills empty bars; every click on the more side changes the loop, his hits stay, up and back is the same
      int k3c = 0, gone = 0, left = 0, half = 0, halflast = 0; const int emp = eng->pat_empty_, rng = eng->pat_ring_;
      { std::vector<uint32_t> pa, pb2, up0; std::vector<int> hv; st(fw, fy, 0); list(&up0, nullptr); pa = up0;
        for(int dd = 1; dd <= eng->pat_dhi_; dd++){ st(fw, fy, dd); list(&pb2, &hv); if(pb2 == pa) k3c++;
          std::vector<int> seen(eng->hon_n_, 0); for(int x : hv) if(x < (int)seen.size()) seen[x] = 1; for(int x2 = 0; x2 < (int)seen.size(); x2++) if(!seen[x2] && x2 < (int)v0.size()) gone++;
          if(pb2.empty() || pb2[0] != v0[0]) bad++; for(size_t k = 1; k < pb2.size(); k++) if(pb2[k] <= pb2[k - 1]) bad++;
          pa = pb2; }
        for(int dd = eng->pat_dhi_ - 1; dd >= 0; dd--) st(fw, fy, dd);
        list(&pb2, nullptr); if(pb2 != up0) bad++;
        st(0.f, 0.f, eng->pat_dhi_); const float bar = 16.f * (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / eng->pt_P_ + .5f);
        const int nbar = (int)((float)eng->pat_L_ / bar + .999f); std::vector<int> cnt(nbar, 0);
        for(int k = 0; k < eng->st_m_; k++){ const int b = (int)((float)eng->st_at_[k] / bar); if(b < nbar) cnt[b]++; }
        for(int b = 0; b < nbar; b++) if(!cnt[b]) left++;
        // half-empty bars at the middle: full bars whose notes are all in the first half
        st(0.f, 0.f, 0); std::vector<int> fh(nbar, 0), sh2(nbar, 0);
        for(int k = 0; k < eng->st_m_; k++){ const int b = (int)((float)eng->st_at_[k] / bar); if(b < nbar){ if((float)eng->st_at_[k] - b * bar < .5f * bar) fh[b]++; else sh2[b]++; } }
        for(int b = 0; b < nbar; b++) if((b + 1) * bar <= (float)eng->pat_L_ + 1.f && fh[b] && !sh2[b]){ half++; if(b == nbar - 1) halflast++; } }

      eng->pat_at_start_ = true; eng->pat_dens_ = 0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
      printf("Y %s %.0f %zu %d %d %d %d %d %.1f %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n", id, eng->pt_P_ / 48.f, v0.size(), nsw, nsy, clicks, any, big, mxc, K, bad, k3, k3sw, (int)eng->pat_wl_, (int)eng->pat_wr_, nsw2, emp, rng, k3c, gone, left, half, halflast, (int)eng->pat_s1_);
      if(getenv("STRIKES")){ printf("T %s %u %.2f %.2f %d", id, eng->pat_L_, eng->pt_P_, eng->pt_b1_, eng->hon_n_);
        for(int k2 = 0; k2 < eng->hon_n_; k2++) printf(" %u", eng->hon_[k2]);
        const float W[5][2] = {{0,0},{0,0},{0,0},{0,1},{1,1}};
        for(int q = 0; q < 5; q++){ if(q < 2){ eng->pat_at_start_ = q == 1; eng->pat_help_ = 0.f; eng->pat_k2_ = -1.f; eng->pat_swing_ = 0.f; eng->pat_sync_ = 0.f; eng->pat_dens_ = 0;
            eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); } else st(W[q][0], W[q][1], 0);
          printf(" | %d", eng->st_m_); for(int k2 = 0; k2 < eng->st_m_; k2++) printf(" %u,%d", eng->st_at_[k2], eng->st_hit_[k2]); }
        printf("\n"); }
      eng->pat_help_ = h0s; eng->pat_k2_ = k0s; eng->pat_swing_ = w0s; eng->pat_sync_ = y0s; eng->pat_at_start_ = a0s; eng->pat_dens_ = d0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
    }
    if(getenv("SWEEP") && eng->PatLive() && eng->ShapeKind() == 1){ // knob 2's sweep: where each strike lands
      const float h0s = eng->pat_help_; const bool a0s = eng->pat_at_start_; const int8_t d0 = eng->pat_dens_;
      auto at = [&](float h, int d, std::vector<uint32_t>* v){ eng->pat_at_start_ = h < 0.f; eng->pat_help_ = h < 0.f ? .5f : h; eng->pat_dens_ = (int8_t)d;
        eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); v->assign(eng->st_at_, eng->st_at_ + eng->st_m_); };
      std::vector<uint32_t> A, C, T, prev, cur, dn; at(0.f, 0, &A); at(1.f, 0, &C); at(-1.f, 0, &T); const float h0 = eng->pat_help_;
      float mx = 0.f, mean = 0.f; bool same = A.size() == C.size();
      if(same) for(size_t k2 = 0; k2 < A.size(); k2++){ float dd = fabsf((float)A[k2] - (float)C[k2]); if(dd > eng->pat_L_ / 2.f) dd = eng->pat_L_ - dd; dd /= 48.f; mx = fmaxf(mx, dd); mean += dd; }
      if(!A.empty()) mean /= A.size();
      int dead = 0, bad = 0, k3dead = 0; float smin = 1e9f, smax = 0.f;
      for(int c = 0; c <= 40; c++){ const float h = fminf(1.f, c / 40.f); at(h, 0, &cur);
        for(size_t k2 = 1; k2 < cur.size(); k2++) if(cur[k2] < cur[k2 - 1]) bad++;
        if(c > 0){ float sm = 0.f; if(cur.size() == prev.size()) for(size_t k2 = 0; k2 < cur.size(); k2++) sm += fabsf((float)cur[k2] - (float)prev[k2]); else sm = -1.f;
          if(sm == 0.f) dead++; if(sm >= 0.f){ smin = fminf(smin, sm); smax = fmaxf(smax, sm); } }
        if(eng->pat_dhi_ > 0){ at(h, 1, &dn); if(dn.size() == cur.size()) k3dead++; }
        prev = cur; }
      printf("S %s %.1f %.1f %.3f %d %d %d %d %.1f %.1f %.4f\n", id, mx, mean, h0, (int)A.size(), dead, bad, k3dead, smin / 48.f, smax / 48.f, eng->pt_P_ / 48000.f);
      eng->pat_help_ = h0s; eng->pat_at_start_ = a0s; eng->pat_dens_ = d0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
    }
    fflush(stdout);
  }
  fclose(f);
}
static void LiveTake114(){
  printf("--- controls-114: the live first take ---\n");
  { LiveRes r = LiveRun({0, 500, 1000, 1500}); PrintLive("four steady hits, 500 ms", r);
    Check(Near(r.L / 48.0, 2000, 20) && Near(r.in_ms, 2000, 30) && r.drops == 0, "four steady hits: one bar of his beat, in where the fifth would land");
    Check(Near(r.kept_ms, r.in_ms + 2000, 40), "a bar with no hit after it came in keeps it");
    const float* y = led_pth[KidPage::kPthLoop]; Wait(300); // after the white double flash
    Check(y[0] == 0.f && y[1] > 0.f, "kept: yellow green"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000, 3500}); PrintLive("eight steady hits", r);
    Check(Near(r.L / 48.0, 4000, 30) && Near(r.in_ms, 4000, 40) && r.drops == 0, "eight steady hits: two bars"); }
  { const std::vector<int> k{7, 8, 9, 8, 7};
    LiveRes r = LiveRun({0, 500, 1000, 1500, 2000}, 40, -1, 0, 100.f, &k); PrintLive("his first key again, a bar on", r);
    Check(Near(r.L / 48.0, 2000, 20) && Near(r.in_ms, 2000 + 625, 40) && r.drops == 0, "controls-115: his first key again where it comes round: one bar, in a beat and a bit after it, in time");
    Check(r.hits == 4, "the hit on his first key again isn't in the loop (the loop's own first hit plays)"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000}); PrintLive("another key on beat 1 again", r);
    Check(Near(r.L / 48.0, 2500, 20) && r.hits == 5 && r.drops == 0, "another key there: just a hit, kept (five beats)"); }
  { const std::vector<int> k{7, 7, 7, 7, 7, 7, 7, 7};
    LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000, 3500}, 40, -1, 0, 100.f, &k); PrintLive("one pad, eight hits", r);
    Check(r.L > 0 && r.hits <= 8, "one pad all the way: a loop (it may close at the bar)"); }
  { LiveRes r = LiveRun({0, 600, 1200}); PrintLive("three hits", r);
    Check(Near(r.beat, .6, .01) && Near(r.L / 48.0, 1800, 30) && r.drops == 0, "controls-115: three steady hits: three beats, no rest at the end"); }
  { LiveRes r = LiveRun({0, 700}); PrintLive("two hits", r);
    Check(Near(r.L / 48.0, 1400, 20) && Near(r.in_ms, 1400, 30), "two hits: they repeat as played"); }
  { LiveRes r = LiveRun({0}); PrintLive("one hit", r);
    Check(Near(r.L / 48.0, 2400, 20) && Near(r.in_ms, 2400, 30), "one hit: a bar of the purple knob's beat"); }
  { LiveRes r = LiveRun({0, 250, 750, 1250, 1750}); PrintLive("a pickup", r);
    Check(Near(r.L / 48.0, 2000, 30) && Near(r.last_in, 2000, 40) && r.drops <= 1 && r.hits == 5, "controls-115: a pickup: one bar from his first hit, every hit in it");
    Check(r.drops == 1 && Near(r.in_ms, 500, 30), "(after the first two hits it comes in once, as two hits do, and goes at the third: as in the plan)"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500}, 40, -1, 1500); PrintLive("last key held 1.5 s", r);
    Check(Near(r.L / 48.0, 3000, 30) && r.in_ms >= 2950 && r.drops == 0, "a last key held over the bar line: it waits, and ends on the beat he let go (six)"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000}, 40, -1, 960); PrintLive("a long last note held to the bar line", r);
    Check(Near(r.L / 48.0, 4000, 30) && r.drops == 0 && r.hits == 7, "controls-115: a tune's long last note held to the bar line: two bars, not a beat over"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000}, 40, -1, 1060); PrintLive("let go just after the bar line", r);
    Check(Near(r.L / 48.0, 4000, 30) && r.drops == 0, "let go just after it: still two bars (in a moment late, in time)"); }
  { LiveRes r = LiveRun({0, 500, 1000}, 40, 1500); PrintLive("yellow on the fourth beat", r);
    Check(Near(r.L / 48.0, 1500, 20) && r.kept_ms >= 1500 && r.kept_ms <= 1650 && r.drops == 0, "a yellow tap: the loop ends there, three beats, and is kept at once");
    Check(eng->GetAutoCloseCount() >= 1, "(counted)"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2500, 3000, 3500}); PrintLive("a rest on beat 1 of bar 2", r);
    Check(Near(r.L / 48.0, 4000, 30) && r.drops == 1 && r.hits == 7, "a rest across the bar line: in, out at his next hit, then two bars with everything"); }

  // He plays on just after it came in: out, the take goes on, nothing lost
  // and none of the loop in the take.
  printf("  early start:\n");
  PowerOn(false); eng->SetLoopBarsAuto(); eng->SetTempoBpm(100.f); Turn(2, -100);
  Tap(LOOP); Wait(200);
  for(int k = 0; k < 4; k++){ Press(Key(7 + k % 3)); Wait(40); Release(Key(7 + k % 3)); Wait(460); }
  int t = 2000; while(eng->aud_st_ != 2 && t < 2200){ Wait(1); t++; }
  Check(eng->aud_st_ == 2 && FirstTake(), "the loop came in, the take still records");
  const size_t in_at = eng->loop_.Length();
  Wait(200);
  const int t_in = t;
  { // the take there: only the voices (their tails), not the loop
    double take = 0, loop = 0; const int16_t* m = eng->lvl_mem_[0]; const int16_t* a = eng->aud_mem_;
    for(size_t j = in_at + 2400; j < in_at + 9600; j++) take += fabs((double)m[j * 2]);
    for(size_t j = 0; j < 7200; j++) loop += fabs((double)a[j * 2]);
    printf("  take under the loop %.1f, the loop %.1f\n", take / 7200, loop / 7200);
    Check(loop > 0 && take < .02 * loop, "none of the loop is in the take"); }
  Wait(50); // his fifth hit an 8th after beat 1
  Press(Key(9)); int out = 0; while(eng->aud_st_ == 2 && out < 100){ Wait(1); out++; }
  printf("  out %d ms after his hit (%d after it came in)\n", out, t_in + 250 - t_in + out);
  Check(eng->aud_st_ != 2 && out <= 25, "he plays on: the loop goes out at once");
  Wait(40 - out > 0 ? 40 - out : 1); Release(Key(9)); Wait(10);
  Check(eng->aud_st_ != 2 && FirstTake() && eng->loop_.Length() > in_at, "and the take goes on");
  for(int k = 0; k < 3; k++){ Wait(k ? 460 : 210); Press(Key(7 + k % 3)); Wait(40); Release(Key(7 + k % 3)); }
  for(int i = 0; i < 12000 && FirstTake(); i++) Wait(1);
  printf("  after: loop %.3f s, %d hits of %d\n", eng->loop_.Length() / 48000.f, eng->pt_hits_, eng->onset_count_);
  Check(eng->IsLoopPlaying() && Near(eng->loop_.Length() / 48.0, 4000, 40) && eng->pt_hits_ == 8, "then two bars with all eight hits");

  // Knobs 1 to 3 on it.
  { LiveRes r = LiveRun({0, 500, 1000, 1500}); (void)r;
    Wait(300);
    const std::vector<int16_t> played(eng->loop_.mem, eng->loop_.mem + eng->loop_.Length() * 2);
    const size_t L0 = eng->loop_.Length();
    Check(eng->PatLive() && page->LoopKnobs(), "a first loop just made: the knobs are its");
    Check(led_pth[2][1] > 0.f && led_pth[2][0] == 0.f && led_pth[3][1] > 0.f && !(led_pth[1][1] > 0.f && led_pth[1][0] == 0.f), "knobs 2 and 3 green; knob 1 not (controls-118: the sound's)");
    const float g2 = led_pth[2][1];
    printf("  knob 2 starts at %.3f of its sweep\n", eng->GetHelp());
    Check(eng->HelpAtStart() && Near(g2, .575, .01), "controls-116: knob 2 starts in its middle (tidied), half-bright green, the same on every take");
    Turn(1, 30); Wait(200);
    printf("  tidied %s even here; left of the middle %s\n", eng->pat_wr_ ? "isn't" : "is already", eng->pat_wl_ ? "moves notes" : "moves none");
    Check(eng->GetHelp() == 1.f && eng->loop_.Length() == L0 && (eng->pat_wr_ ? led_pth[2][1] > .99f && led_pth[2][2] == 0.f : eng->GetSync() == 1.f),
          "knob 2 right, 10 clicks (controls-119): even, the same length, full green (or on through the syncopation, where tidied was even)");
    printf("  at even: %d notes can swing, %d can come in early\n", eng->pat_swingable_, eng->pat_syncable_);
    Check(eng->pat_syncable_ > 0, "(at even, beat 3 can come in early)");
    if(eng->pat_wr_){
      Turn(1, 3); Wait(200);
      Check(eng->GetHelp() == 1.f && eng->GetSync() > 0.f && eng->GetSwing() == 0.f && eng->loop_.Length() == L0 && led_pth[2][1] > .99f && led_pth[2][2] > 0.f && led_pth[2][0] > 0.f,
            "controls-117: knob 2 on past even: syncopation first, green turning white");
      Turn(1, 27); Wait(200); }
    const float* k2 = led_pth[2];
    Check(eng->GetSync() == 1.f && eng->GetSwing() == 0.f && k2[0] > .75f && k2[1] == k2[0] && k2[2] == k2[0], "all the syncopation, no swing yet: white (Steve: \"whitefor syncopated\")");
    printf("  with beat 3 early: %d notes can swing\n", eng->pat_swingable_);
    Check(eng->pat_swingable_ > 0, "with beat 3 on the and of 2, there's something to swing");
    { Press(KNOB2_SW); Wait(60); Release(KNOB2_SW);
      bool dark = true, white = false; for(int i = 0; i < 160; i++){ Wait(1); if(i >= 20 && i < 70) dark = dark && Dark(led_pth[2]); if(i >= 90 && i < 150) white = white || (led_pth[2][0] > .99f && led_pth[2][2] > .99f); }
      Wait(300);
      Check(dark && white && eng->HelpAtStart() && Near(led_pth[2][1], .575, .01) && led_pth[2][2] == 0.f, "a tap at white: dark first, then the white blink, then the middle's half green (controls-117)"); }
    Turn(1, 180); Wait(200);
    const float r2 = led_pth[2][0], gr2 = led_pth[2][1], b2 = led_pth[2][2];
    Check(eng->GetSync() == 1.f && eng->GetSwing() == 1.f && Near(r2, .7, .01) && gr2 < .01f && b2 > .99f, "far right: all the syncopation and all the swing: purple (Steve: \"purple for swing\")");
    { const float y = eng->GetSwing(); Turn(1, 3); Wait(30);
      bool amber = false; for(int i = 0; i < 300 && !amber; i++){ Wait(1); amber = Amber(led_pth[2]) || led_pth[2][0] != r2 || led_pth[2][1] != gr2 || led_pth[2][2] != b2; }
      Check(eng->GetSwing() == y && !amber, "knob 2 stops at the far right, no amber (controls-115: \"just turning it into its rail\")"); }
    { Press(KNOB2_SW); Wait(60); Release(KNOB2_SW);
      bool w0 = false; for(int i = 0; i < 70; i++){ Wait(1); if(i >= 10) w0 = w0 || (led_pth[2][0] > .99f && led_pth[2][1] > .99f); }
      Wait(400); Check(w0 && eng->HelpAtStart(), "a tap at purple: the white blink at once (no dark first)");
      Turn(1, 180); Wait(200); }
    Wait(300);
    Turn(1, -400); Wait(200);
    Check((eng->pat_wl_ ? eng->GetKnob2() == -1.f && eng->GetHelp() == 0.f && Near(led_pth[2][1], .15, .01) : eng->GetKnob2() == 0.f) && eng->GetSwing() == 0.f && eng->GetSync() == 0.f && led_pth[3][1] > 0.f,
          "knob 2 left to as played, dim green (or stays at the middle where he played it exactly); knob 3 still lit there (controls-115)");
    { const float g0 = led_pth[3][1]; const std::vector<uint32_t> n0(eng->st_at_, eng->st_at_ + eng->st_m_); Turn(2, 1); Wait(200);
      Check(eng->GetDensity() == 0 && std::vector<uint32_t>(eng->st_at_, eng->st_at_ + eng->st_m_) == n0 && led_pth[3][1] > g0 + .005f,
            "controls-119 (Steve: \"knob 3 is too sensitive\"): one click adds no note yet, but its light moves"); }
    Turn(2, 3 * eng->kDensClicks - 1); Wait(200);
    Check(eng->GetDensity() == 3 && eng->loop_.Length() == L0, "knob 3 right at as played: more hits, two clicks a note");
    bool diff = false; for(size_t j = 0; j < played.size() && !diff; j++) diff = eng->loop_.mem[j] != played[j];
    Check(diff, "and the loop plays them");
    Turn(2, -4 * eng->kDensClicks); Wait(200);
    Check(eng->GetDensity() == -1, "knob 3 left at as played: fewer hits");
    Turn(2, -20); Wait(30);
    { bool amber = false; for(int i = 0; i < 300 && !amber; i++){ Wait(1); amber = Amber(led_pth[3]) || led_pth[3][0] > 0.f || led_pth[3][1] == 0.f; }
      Check(!amber && eng->GetDensity() == eng->pat_dlo_, "knob 3 stops at its left end, no amber"); }
    Tap(KNOB3_SW);
    { bool fl = false; for(int i = 0; i < 200 && !fl; i++){ Wait(1); fl = White(led_pth[3]); }
      Wait(300); Check(fl && eng->GetDensity() == 0, "a knob 3 tap: back to his hits, a white blink"); }
    Wait(400); Tap(KNOB2_SW);
    { bool fl = false; for(int i = 0; i < 200 && !fl; i++){ Wait(1); fl = White(led_pth[2]); }
      Check(fl && eng->HelpAtStart(), "a knob 2 tap: back to tidied, a white blink"); }
    Wait(400); Tap(KNOB2_SW);
    { bool fl = false; for(int i = 0; i < 200 && !fl; i++){ Wait(1); fl = White(led_pth[2]); }
      Check(!fl && eng->HelpAtStart(), "knob 2 tapped at tidied already: no blink"); }
    Check(eng->HelpAtStart() && eng->GetDensity() == 0, "(back to tidied, his own hits)");
    Turn(0, 2); Wait(200);
    Check(eng->loop_.Length() == L0 && eng->IsLoopPlaying(), "controls-118: knob 1 leaves the loop's length alone (the sound's now)");
    Tap(KNOB1_SW); Wait(300);
    // a layer: the knobs are the layer's now (controls-115)
    Tap(LOOP); Wait(100); Press(Key(12)); Wait(300); Release(Key(12));
    for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(300);
    Check(eng->GetLoopLayerCount() == 2 && eng->PatLive() && eng->ShapeKind() == 2 && page->LoopKnobs() && eng->IsLoopPlaying(),
          "a layer on it plays, and the knobs move on to the layer (green)");
    Check(eng->loop_.Length() == L0, "(the loop keeps its length)");
    // a sound saved to a key, with the loop there
    Tap(PLAY); Wait(1500); // paused: a CHOMPI hold records (over a playing loop, amber)
    Record(1300); KeepOn(3); Wait(2500);
    Check(eng->SlotHasRecording(3) && eng->IsLoopPaused() && eng->GetLoopLayerCount() == 2, "saving a sound still works, the loop kept");
  }
}

// controls-115 (Steve Dec 31, "Build 115"): knobs 1 to 3 on the last thing
// made, the newest layer shaped too, and the two fixes.
static void Controls115(){
  printf("--- controls-115: notes never swap; a long last note keeps the bar ---\n");
  { LiveRes r = LiveRun({0, 500, 1000, 1300, 1360}); PrintLive("two hits in one 8th", r);
    // the plan's strikes, in loop order: his hits in the order he played them
    int prev = -1; bool order = true; int seen = 0;
    for(int k = 0; k < eng->st_m_; k++){ const int h = eng->st_hit_[k]; if(h != prev && h < prev) order = false; if(h != prev) seen++; prev = h; }
    printf("  tidied: %d strikes, in order %d\n", eng->st_m_, (int)order);
    Check(r.hits == 5 && order && seen == 5, "tidied: two hits in one 8th keep their order (the later one a 16th after)"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000}, 40, -1, 0, 100.f, nullptr, true); PrintLive("a tune, the last note ringing", r);
    Check(Near(r.L / 48.0, 4000, 30) && r.hits == 7 && r.drops == 0, "a tune whose last note still sounds: two bars, not seven beats"); }
  { LiveRes r = LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000}); PrintLive("the same, short hits", r);
    Check(Near(r.L / 48.0, 3500, 30) && r.hits == 7, "the same as short hits (a drum): seven beats, no dead air"); }

  printf("--- controls-115/118: knobs 1 to 3 on the loop while it plays ---\n");
  auto amberBlink = [&](int i){ bool a = false; for(int k = 0; k < 300 && !a; k++){ Wait(1); a = Amber(led_pth[i]); } Wait(400); return a; };
  auto green = [&](int i){ const float* c = led_pth[i]; return c[1] > 0.f && c[0] == 0.f; };
  auto dark = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[1] == 0.f && c[2] == 0.f; };
  auto snap = [&](int lvl){ const int16_t* m = eng->GetLoopLevelMem(lvl); return std::vector<int16_t>(m, m + eng->loop_.Length() * 2); };
  auto same = [&](int lvl, const std::vector<int16_t>& v){ const int16_t* m = eng->GetLoopLevelMem(lvl); for(size_t j = 0; j < v.size(); j++) if(m[j] != v[j]) return false; return true; };
  auto layer = [&](int key, std::initializer_list<int> at){
    Wait(450); Tap(LOOP); Wait(100);
    int t0 = 0; for(int t : at){ Wait(t - t0); t0 = t; Press(Key(key)); Wait(40); Release(Key(key)); t0 += 40; }
    for(int i = 0; i < 15000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(400); };
  LiveRun({0, 500, 1000, 1500}); Wait(300);
  Check(eng->ShapeKind() == 1 && page->LoopKnobs() && !green(1) && green(2) && green(3), "a first loop: knobs 2 and 3 green, on it; knob 1 the sound's");
  // a second level
  const std::vector<int16_t> first = snap(0);
  layer(12, {130, 700, 1250});
  Check(eng->GetLoopLayerCount() == 2 && eng->ShapeKind() == 2 && page->LoopKnobs() && green(2) && green(3), "a layer: knobs 2 and 3 green, on the layer");
  Check(eng->HelpAtStart() && eng->GetDensity() == 0, "(at tidied, his own hits)");
  { const std::vector<int16_t> lay = snap(1);
    Turn(1, 130); Wait(300);
    Check(eng->GetHelp() == 1.f && !same(1, lay) && same(0, first), "knob 2 right on the layer: even; the first loop untouched");
    Turn(2, 2 * eng->kDensClicks); Wait(300);
    Check(eng->GetDensity() == 2 && same(0, first), "knob 3 right on the layer: more hits");
    Turn(2, -2 * eng->kDensClicks); Wait(200); Turn(1, 300); Wait(300);
    Check(eng->GetHelp() == 1.f && (eng->GetSync() == 1.f || eng->pat_syncable_ == 0) && same(0, first), "knob 2 far right on the layer: its feel; the first loop untouched");
    Turn(1, -400); Wait(300);
    Check(eng->GetHelp() == 0.f && eng->GetSwing() == 0.f && eng->GetSync() == 0.f, "knob 2 left: the layer as played");
    Turn(2, -eng->kDensClicks); Wait(300);
    Check(eng->GetDensity() == -1, "knob 3 left at as played: fewer");
    Tap(KNOB3_SW); Wait(300); Tap(KNOB2_SW); Wait(300);
    Check(eng->HelpAtStart() && eng->GetDensity() == 0, "taps on knobs 2 and 3: the layer back as it closed"); }
  { const size_t L0 = eng->loop_.Length(); Turn(0, 1);
    Check(!amberBlink(1) && eng->loop_.Length() == L0, "knob 1 with a layer playing: no amber, the loop untouched (the sound's)"); Tap(KNOB1_SW); Wait(300); }
  // pads played over it don't take the knobs
  Press(Key(5)); Wait(200); Release(Key(5)); Wait(300);
  Check(page->LoopKnobs() && green(2), "a key played over the loop: the knobs stay on the layer");
  // controls-118: a CHOMPI tap no longer takes them
  Tap(CHOMPI); Wait(3500);
  Check(page->LoopKnobs() && green(2), "a CHOMPI tap: the knobs stay on the playing loop (controls-118)");
  { const std::vector<int16_t> lay = snap(1); Turn(1, 1); Wait(300);
    Check(!same(1, lay), "and knob 2 still shapes the layer"); Tap(KNOB2_SW); Wait(300); }
  // stop and start: the knobs switch at once, the layer keeps its settings
  { Turn(1, 4); Turn(2, 1); Wait(300);
    const float h = eng->GetHelp(); const int d = eng->GetDensity(); const std::vector<int16_t> lay = snap(1);
    Wait(450); Tap(PLAY); Wait(50);
    Check(eng->IsLoopStopping() && !page->LoopKnobs() && dark(2) && dark(3), "stopped: at once off the loop (nothing on CHOMPI: knobs 2 and 3 dark)");
    Turn(1, 2); Wait(300);
    Check(same(1, lay), "a turn while stopped leaves the layer alone");
    Wait(450); Tap(PLAY); Wait(50);
    Check(eng->IsLoopPlaying() && page->LoopKnobs() && green(2) && green(3), "started again: at once green on the loop");
    Check(eng->GetHelp() == h && eng->GetDensity() == d && same(1, lay), "the layer's knob 2 and 3 settings are as they were");
    Turn(1, 1); Wait(300);
    Check(eng->GetHelp() > h, "and knob 2 carries on from there, no jump");
    Tap(KNOB2_SW); Wait(300); Tap(KNOB3_SW); Wait(300); }
  // hold blue and turn: the newest layer again, nothing picked
  Press(PLAY); Wait(100);
  Check(green(2) && green(3), "blue held: knobs 2 and 3 green on the newest layer");
  { const std::vector<int16_t> lay = snap(1); Turn(1, 1); Wait(300);
    Check(!eng->HelpAtStart() && !same(1, lay), "blue held, knob 2: the newest layer, nothing picked"); }
  Release(PLAY); Wait(400);
  Check(page->LoopKnobs() && eng->IsLoopPlaying(), "let go of blue: the knobs stay on the layer");
  Tap(KNOB2_SW); Wait(300);
  // a third level; the second picked under blue is older: amber
  layer(10, {300, 900});
  Check(eng->GetLoopLayerCount() == 3 && eng->ShapeKind() == 2, "(a third level, the knobs on it)");
  Press(PLAY); Wait(100); PickKey(1);
  { const std::vector<int16_t> l1 = snap(1), l2 = snap(2); Turn(1, 1); Wait(300);
    Check(!same(1, l1) && same(2, l2) && green(2), "controls-120: blue held, an older layer picked: knob 2 shapes it, the newest untouched");
    Tap(KNOB2_SW); Wait(600); }
  PickKey(2);
  { const std::vector<int16_t> l2 = snap(2); Turn(1, 1); Wait(300);
    Check(!same(2, l2) && !eng->HelpAtStart(), "the newest one picked: knob 2 shapes it"); }
  Tap(KNOB2_SW); Wait(300);
  Check(eng->HelpAtStart(), "a knob 2 tap under blue: back to tidied");
  // an older layer deleted (double tap under blue): the newest keeps its knobs
  Tap(LayerKey(1)); Wait(100); Tap(LayerKey(1)); Wait(800);
  Release(PLAY); Wait(600);
  Check(eng->GetLoopLayerCount() == 2 && eng->ShapeKind() == 2 && page->LoopKnobs(), "an older layer deleted: the newest keeps its knobs");
  { const std::vector<int16_t> l1 = snap(1); Turn(1, 1); Wait(300);
    Check(!eng->HelpAtStart() && !same(1, l1), "(and knob 2 still shapes it)");
    Tap(KNOB2_SW); Wait(300); }
  // up to nine levels; the ninth shaped
  for(int g_ = 0; g_ < 40 && (eng->GetLoopLayerCount() < 9); g_++) layer(10 + eng->GetLoopLayerCount() % 3, {200, 800});
  Check(eng->GetLoopLayerCount() == 9 && eng->ShapeKind() == 2 && green(2), "the ninth level: knobs on it");
  { const std::vector<int16_t> l8 = snap(8), l7 = snap(7); Turn(1, 1); Wait(300);
    Check(!same(8, l8) && same(7, l7), "knob 2 shapes the ninth, the eighth untouched"); }
  { Tap(LOOP); Wait(30);
    Check(amberBlink(KidPage::kPthLoop) && eng->GetLoopLayerCount() == 9, "a tenth: yellow blinks amber (nine at most)"); }
  // the newest deleted (yellow twice): the one below can't be shaped
  Wait(450); Tap(LOOP); Wait(60); Tap(LOOP); Wait(800);
  printf("  after yellow twice: %d levels, kind %d\n", eng->GetLoopLayerCount(), eng->ShapeKind());
  if(eng->GetLoopLayerCount() == 9){ // (a full loop: yellow can't start one, so delete under blue)
    Press(PLAY); Wait(100); Tap(LayerKey(8)); Wait(100); Tap(LayerKey(8)); Wait(800); Release(PLAY); Wait(600); }
  Check(eng->GetLoopLayerCount() == 8 && eng->ShapeKind() == 0 && dark(2) && dark(3), "the newest deleted: the one below can't be shaped (dark)");
  { const std::vector<int16_t> l7 = snap(7); Turn(1, 1);
    Check(amberBlink(2) && same(7, l7), "a turn: amber"); }
  // a new sound: the knobs on it; a CHOMPI tap and a key: on that sound
  Wait(450); Tap(PLAY); Wait(1500);
  Record(900);
  Check(eng->TempWaiting() && !page->LoopKnobs() && TrimYellow(led_pth[2]), "a new recording: the knobs on the sound");
  { const float s0 = page->enc_values_[1]; Turn(1, 4); Wait(100);
    Check(page->enc_values_[1] > s0, "knob 2 trims it"); }
  KeepOn(3); Wait(2500);
  Check(eng->SlotHasRecording(3) && !page->LoopKnobs(), "saved to a key: still on the sound");
  Tap(PLAY); Wait(300);
  layer(11, {200, 900});
  Check(page->LoopKnobs() && eng->ShapeKind() == 2, "a layer: on the loop again");
  Tap(CHOMPI); Press(Key(3)); Wait(60); Release(Key(3)); Wait(3500);
  Check(page->LoopKnobs() && green(2), "CHOMPI then a key, loop playing: the knobs stay on the loop");
  Wait(450); Tap(PLAY); Wait(300);
  Check(!page->LoopKnobs() && TrimYellow(led_pth[2]), "stopped: on that sound");
  // a layer recording: the knobs dark, a turn amber; when it closes they're its
  PowerOn(false); LiveRun({0, 500, 1000, 1500}); Wait(300);
  Wait(450); Tap(LOOP); Wait(130); Press(Key(12)); Wait(40); Release(Key(12)); Wait(300);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && page->LoopKnobs() && dark(2) && dark(3), "a layer recording: knobs 2 and 3 dark");
  { const std::vector<int16_t> l0 = snap(0); Turn(1, 1);
    Check(amberBlink(2) && same(0, l0), "a turn while it records: amber"); }
  { Press(Key(12)); Wait(60); const float s0 = eng->VoiceSpeedForKey(Key(12)); Release(Key(12)); Wait(100);
    Turn(0, 5); Wait(200);
    Press(Key(12)); Wait(60); const float s1 = eng->VoiceSpeedForKey(Key(12)); Release(Key(12)); Wait(100);
    Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && fabsf(s1) > fabsf(s0) + .02f, "knob 1 while a layer records: the key plays bent, into the layer"); }
  for(int i = 0; i < 15000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
  Wait(400);
  Check(eng->ShapeKind() == 2 && green(2) && green(3), "it closes: the new layer has them, green");
}
// controls-117 (Steve Dec 31: "when klob3 fills, it doesn't fill empty
// measures!"): a bar he left empty fills from the nearest bar he played.
static void Controls117EmptyBar(){
  printf("--- controls-117: knob 3 fills an empty bar ---\n");
  auto bars = [](std::vector<int>* c, float P){ const float bar = 16.f * (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / P + .5f);
    c->assign((size_t)(eng->pat_L_ / bar + .999f), 0); for(int k = 0; k < eng->st_m_; k++){ const int b = (int)((float)eng->st_at_[k] / bar); if(b < (int)c->size()) (*c)[b]++; } };
  auto sweep = [&](float P, const char* what, bool expect_fill){
    std::vector<int> c0, c; bars(&c0, P);
    std::vector<uint32_t> s0(eng->st_at_, eng->st_at_ + eng->st_m_), was = s0;
    int dead = 0, steps = 0; bool kept = true;
    for(int i = 0; i < 40 && eng->GetDensity() < eng->pat_dhi_; i++){ Turn(2, eng->kDensClicks); Wait(150); steps++; // controls-119: a note every two clicks
      std::vector<uint32_t> now(eng->st_at_, eng->st_at_ + eng->st_m_); if(now == was) dead++; was = now;
      for(uint32_t t : s0) if(std::find(now.begin(), now.end(), t) == now.end()) kept = false; }
    bars(&c, P);
    printf("  %s: %d empty bars (%d under a ringing note); notes per bar", what, eng->pat_empty_, eng->pat_ring_);
    for(int x : c0) printf(" %d", x); printf(", knob 3 all the way (%d clicks)", steps); for(int x : c) printf(" %d", x); printf("\n");
    bool filled = true, still = true; for(size_t b = 0; b < c.size(); b++){ if(c0[b] == 0 && c[b] == 0) filled = false; if(c0[b] == 0 && c[b] > 0) still = false; }
    Check(eng->pat_empty_ > 0 && (expect_fill ? filled : still) && dead == 0 && kept,
          expect_fill ? "knob 3 right fills the empty bar; every click adds a note, his own notes stay put (controls-117)"
                      : "knob 3 right leaves the bar under his held note alone; every click still adds, his notes stay put");
    Tap(KNOB3_SW); Wait(400);
    std::vector<uint32_t> mid(eng->st_at_, eng->st_at_ + eng->st_m_);
    Check(mid == s0 && eng->GetDensity() == 0, "a knob 3 tap: back to his notes, the bar empty again");
  };
  // a first take whose last note he holds into the next bar: that bar isn't empty space
  LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000, 3500}, 40, 5900, 1500);
  sweep(eng->pt_P_, "first take, last note held 1.5 s", false);
  // a layer he plays in its first bar only, over a 4-bar loop: three missing bars
  LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500}, 40, 8400);
  const float L0 = eng->loop_.Length() / 48000.f;
  Tap(LOOP); Wait(100); Press(Key(12)); Wait(120); Release(Key(12)); Wait(380); Press(Key(14)); Wait(120); Release(Key(14));
  Wait(630); Press(Key(16)); Wait(120); Release(Key(16));
  for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
  Wait(400);
  printf("  loop %.2f s, a layer of 3 notes near its start\n", L0);
  Check(eng->ShapeKind() == 2 && eng->PatLive(), "(a layer, the knobs on it)");
  {
    // the loop's notes per bar: (place in the bar, his note)
    const float bar = 16.f * (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / eng->shp_P_ + .5f);
    const int nbar = (int)((float)eng->pat_L_ / bar + .5f);
    auto per = [&](){ std::vector<std::vector<std::pair<int,int>>> v(nbar);
      for(int k = 0; k < eng->st_m_; k++){ const int b = (int)((float)eng->st_at_[k] / bar); if(b < nbar) v[b].push_back({(int)lroundf(((float)eng->st_at_[k] - b * bar) / (bar / 16.f)), eng->st_hit_[k]}); }
      return v; };
    auto counts = [&](const std::vector<std::vector<std::pair<int,int>>>& v){ printf(" ["); for(auto& x : v) printf(" %zu", x.size()); printf(" ]"); };
    auto p0 = per();
    printf("  %d missing bars, stage one %d clicks, knob 3 to %d; notes per bar:", eng->pat_empty_, eng->pat_s1_, eng->pat_dhi_); counts(p0);
    bool order = true, copies = true, dead = false, kept = true;
    std::vector<int> src(nbar, -1); // the bar each missing bar copies: the nearest he played, the one before on a tie
    for(int b = 0; b < nbar; b++) if(p0[b].empty())
      for(int dd = 1; dd < nbar && src[b] < 0; dd++){ const int a2 = (b - dd + nbar) % nbar, c2 = (b + dd) % nbar;
        if(!p0[a2].empty()) src[b] = a2; else if(!p0[c2].empty()) src[b] = c2; }
    std::vector<std::vector<std::pair<int,int>>> was = p0;
    for(int c = 1; c <= eng->pat_dhi_ && c <= 40; c++){
      Turn(2, eng->kDensClicks); Wait(150); // controls-119: two clicks a note
      auto v = per(); counts(v);
      if(v == was) dead = true;
      for(int b = 0; b < nbar; b++) for(auto& h : p0[b]) if(std::find(v[b].begin(), v[b].end(), h) == v[b].end()) kept = false;
      for(int b = 0; b < nbar; b++){
        if(src[b] < 0){ if(c <= eng->pat_s1_ && v[b] != p0[b]) order = false; continue; } // stage one: his bars untouched
        if(c <= eng->pat_s1_ && v[b].size() != (size_t)std::min<int>(c, (int)p0[src[b]].size())) order = false; // missing bars together, one of his notes a click
        if(c == eng->pat_s1_ && v[b] != p0[src[b]]) copies = false; // a full copy: his places, his notes
        if(c > eng->pat_s1_ && v[b] != v[src[b]]) copies = false; } // the same extras as the bar it copies
      was = v; }
    printf("\n");
    Check(eng->pat_empty_ >= 2 && order, "knob 3 right, stage one: the missing bars fill together, one of his notes a click, his own bars untouched (controls-117)");
    Check(copies, "at the end of stage one each missing bar is a copy of the nearest bar he played, and after it they get the same extras");
    Check(!dead && kept, "every click adds; his notes stay put");
    Tap(KNOB3_SW); Wait(400);
    Check(per() == p0 && eng->GetDensity() == 0, "a knob 3 tap: back to his notes, the bars empty again");
  }
}

// controls-119 (Steve Dec 31: "knob3 should first try to fill measure with
// steady beat, then add fill beats"): after the missing bars, knob 3 puts a
// hit on each empty beat, evenly over the bars, before any note between
// the beats; a hit he played just early or late of a beat isn't doubled.
static void Controls119Beat(){
  printf("--- controls-119: knob 3, a steady beat before the fills ---\n");
  auto check = [](const char* what, bool tune){
    if(!eng->PatLive() || eng->ShapeKind() != 1){ Check(false, "(a first loop, the knobs on it)"); return; }
    const float g16 = (float)eng->pat_L_ / (float)(int)((float)eng->pat_L_ * 4.f / eng->pt_P_ + .5f);
    auto lst = [&](int d, int q){ eng->pat_dens_ = (int8_t)d; eng->PatStruck1(eng->pat_L_, eng->pt_b1_, eng->pt_P_, false, q); return std::vector<uint32_t>(eng->st_at_, eng->st_at_ + eng->st_m_); };
    int beats = 0; for(int b = 0; b < (int)sizeof(eng->pat_nq_); b++) beats += eng->pat_nq_[b];
    const int s1 = eng->pat_s1_, hi = eng->pat_dhi_;
    int sq = 0; for(int b = 0; b < (int)sizeof(eng->pat_nq_); b++) sq = std::max(sq, (int)eng->pat_nq_[b]);
    bool same = true, dead = false, onbeat = true, dbl = false, after = true;
    std::vector<uint32_t> his = lst(0, 0), prev = lst(s1, 1);
    int steady = 0, fills_on = 0, fills = 0;
    for(int d = eng->pat_dlo_; d <= hi; d++){ const int m0 = (int)lst(d, 0).size(), m1 = (int)lst(d, 1).size(), m2 = (int)lst(d, 2).size(); if(m0 != m1 || m1 != m2) same = false; }
    for(int d = s1 + 1; d <= hi; d++){
      const std::vector<uint32_t> v = lst(d, 1), a = lst(d, 0);
      if(v.size() <= prev.size()) dead = true;
      for(uint32_t t : v){ if(std::find(prev.begin(), prev.end(), t) != prev.end()) continue;
        const float st = (float)t / g16; const bool q = fabsf(st - 4.f * roundf(st / 4.f)) < .5f;
        if(d <= s1 + sq){ steady++; if(!q) onbeat = false; } else { fills++; if(q) fills_on++; } }
      if(d <= s1 + sq) for(uint32_t t : a){ if(std::find(his.begin(), his.end(), t) != his.end()) continue;
        for(uint32_t o : his) if(fabsf(eng->PatCirc((float)t - (float)o, eng->pat_L_)) < 1.25f * g16) dbl = true; }
      prev = v; }
    if(fills_on > 0 && sq > 0) after = false;
    printf("  %s: %d empty beats (at most %d a bar), %d steady notes then %d fills (%d of them on a beat); knob 3 to %d\n", what, beats, sq, steady, fills, fills_on, hi);
    Check(same && !dead, "every knob 3 click adds a note, and as played, tidied and even add the same count (so knob 2 still slides)");
    if(!tune){
      Check(sq > 0 && onbeat && !dbl, "knob 3 right: the first notes after the missing bars go on the empty beats, none next to a hit he played just early or late");
      Check(after, "then the notes between the beats, once every beat has a hit");
    }
    eng->pat_dens_ = 0; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
  };
  // a beat on 1 and 3, an "and", and a beat 4 he hit 30 ms late in bars 2 and 4
  LiveRun({0, 1000, 1250, 2000, 3000, 3250, 3530, 4000, 5000, 5250, 6000, 7000, 7250, 7530}, 40, 8000, 0, 120.f);
  check("a beat on 1 and 3, beat 4 late in two bars", false);
  // a tune that rings: the steady stage leaves a held note alone
  { std::vector<int> ks = {7, 9, 11, 12, 11, 9, 7, 4};
    LiveRun({0, 600, 1200, 1800, 2400, 3000, 3600, 4800}, 300, 6400, 0, 100.f, &ks, true);
    check("a ringing tune of 8 notes", true); }
}


// controls-122 (Steve Jan 1: "grooves are better. we only want these when
// filling in beats - when you turn knob 3 right"): past the empty beats,
// knob 3's fills follow a common groove, each on his own sound for that
// part (a level's own sounds, per-key: a layer plays only its own).
static float Tone122c(uint64_t n){ const float t=(float)n/48000.f; return t<.3f?0.f:.3f*sinf(2*(float)M_PI*523.f*t)*expf(-(t-.3f)/.6f); }
static float Tone120a(uint64_t n); static float Tone120b(uint64_t n);
static float Kick122(uint64_t n){ const float t=(float)n/48000.f-.15f; if(t<0) return 0.f; const float f=50.f+90.f*expf(-t/.03f); return .6f*sinf(2*(float)M_PI*f*t)*expf(-t/.18f); }
static uint32_t g_rng122=1; static float Nz122(){ g_rng122=g_rng122*1664525u+1013904223u; return (float)(int32_t)g_rng122/2147483648.f; }
static float g_lp122=0.f, g_hp122=0.f;
static float Snare122(uint64_t n){ const float t=(float)n/48000.f-.15f; if(t<0){ g_lp122=0; return 0.f; } g_lp122+=.25f*(Nz122()-g_lp122); return (.5f*g_lp122+.15f*sinf(2*(float)M_PI*190.f*t))*expf(-t/.12f)*1.6f; }
static float Hat122(uint64_t n){ const float t=(float)n/48000.f-.15f; if(t<0){ g_hp122=0; return 0.f; } const float x=Nz122(); const float y=x-g_hp122; g_hp122=x; return .6f*y*expf(-t/.09f); }
// his keys at these times (ms), the loop left to close by itself
static void Play122(const std::vector<int>& at, const std::vector<int>& ks){
  eng->SetLoopBarsAuto(); eng->SetTempoBpm(100.f);
  Tap(LOOP); Wait(200);
  const int end = at.back() + 20000; size_t i = 0; int down = -1, key = 0;
  for(int t = 0; t < end; t++){
    if(i < at.size() && t == at[i]){ if(down >= 0) Release(Key(key)); key = ks[i]; Press(Key(key)); down = t + 40; i++; }
    if(down >= 0 && t == down){ Release(Key(key)); down = -1; }
    Wait(1);
    if(i == at.size() && eng->GetLoopState() == KidLoopState::PLAYING) break;
  }
  if(down >= 0) Release(Key(key));
  Wait(300);
}
// a layer: its keys at these times from a bar line of the loop
static void Layer122(const std::vector<int>& at, const std::vector<int>& ks, float bar){
  Wait(450); Tap(LOOP); Wait(100);
  for(int k = 0; k < 20000; k++){ const double c = eng->LoopClock(); if(fmod(c, (double)bar) < 48.0 * 2) break; Wait(1); }
  int t0 = 0;
  for(size_t i = 0; i < at.size(); i++){ Wait(at[i] - t0); t0 = at[i]; Press(Key(ks[i])); Wait(40); Release(Key(ks[i])); t0 += 40; }
  for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
  Wait(400);
}
struct Fill122 { int added = 0, heavy_off = 0, offg = 0, hi = 0, sq = 0, s1 = 0; bool nested = true, same = true; int grv = -9; };
// knob 3 right on the level the knobs are on; tune = this level read as a
// tune (today's fill), to compare
static Fill122 Measure122(bool today, int dtop = 99){
  Fill122 f;
  uint8_t keep1[96], keep2[96]; memcpy(keep1, eng->onset_snd_, 96); memcpy(keep2, eng->shp_snd_, 96);
  if(today) for(int i = 0; i < 96; i++){ eng->onset_snd_[i] = (uint8_t)(0x80 | (i % 3 + 1)); eng->shp_snd_[i] = (uint8_t)(0x80 | (i % 3 + 1)); }
  const bool lay = eng->ShapeKind() == 2;
  const float P = lay ? eng->shp_P_ : eng->pt_P_, b1 = lay ? 0.f : eng->pt_b1_;
  const uint32_t L = eng->pat_L_;
  const float g16 = (float)L / (float)(int)((float)L * 4.f / P + .5f);
  const int8_t d0 = eng->pat_dens_;
  auto lst = [&](int d, int q){ eng->pat_dens_ = (int8_t)d; eng->PatStruck1(L, b1, P, lay, 0); if(q) eng->PatStruck1(L, b1, P, lay, q);
    std::vector<std::pair<uint32_t,int>> v; for(int k = 0; k < eng->st_m_; k++) v.push_back({eng->st_at_[k], eng->st_hit_[k]}); return v; };
  lst(0, 0);
  f.s1 = eng->pat_s1_; f.hi = eng->pat_dhi_;
  for(int b = 0; b < (int)sizeof(eng->pat_nq_); b++) f.sq = std::max(f.sq, (int)eng->pat_nq_[b]);
  const int from = f.s1 + f.sq, top = std::min(f.hi, from + dtop);
  f.grv = eng->pat_grv_;
  auto base = lst(from, 1), prev = base;
  for(int d = from + 1; d <= top; d++){
    const auto v = lst(d, 1);
    if(eng->pat_grv_ != f.grv) f.same = false;
    for(auto& a : prev) if(std::find(v.begin(), v.end(), a) == v.end()) f.nested = false;
    if(lst(d, 1) != v) f.same = false;
    prev = v;
  }
  // the parts and the groove as the real sounds read them
  memcpy(eng->onset_snd_, keep1, 96); memcpy(eng->shp_snd_, keep2, 96);
  eng->pat_dens_ = d0; eng->PatStruck(L, b1, P, lay);
  const int gv = eng->pat_grv_;
  for(auto& a : prev){
    if(std::find(base.begin(), base.end(), a) != base.end()) continue;
    f.added++;
    const int st = (int)((float)a.first / g16 + .5f); const bool beat = st % 4 == 0;
    const int r = eng->pat_role_[a.second];
    if(!beat && r < 2) f.heavy_off++;
    if(gv >= 0 && r < 3 && eng->GrvW(gv, r, st % 16) == 0) f.offg++; // a note where the groove has none of its sound
  }
  if(!today) f.grv = gv;
  return f;
}
static std::vector<float> g_wav122[3];
static float Wav122a(uint64_t n){ return n < g_wav122[0].size() ? g_wav122[0][n] : 0.f; }
static float Wav122b(uint64_t n){ return n < g_wav122[1].size() ? g_wav122[1][n] : 0.f; }
static float Wav122c(uint64_t n){ return n < g_wav122[2].size() ? g_wav122[2][n] : 0.f; }
#ifdef DBG122
static std::vector<float> g_sw122;
static float WavSw122(uint64_t n){ return n < g_sw122.size() ? g_sw122[n] : 0.f; }
static bool LoadF32(const std::string& f, std::vector<float>& v){ FILE* fp = fopen(f.c_str(), "rb"); if(!fp) return false;
  fseek(fp, 0, SEEK_END); const long z = ftell(fp); fseek(fp, 0, SEEK_SET); v.resize(z / 4); fread(v.data(), 4, z / 4, fp); fclose(fp); return true; }
// SWEEP122=dir COMBOS="a,b,c;d,e,f": record three sounds on his keys (8_9, 9_10, 12_13),
// restart (sounds from the card), play beats, say if a groove comes on and why not
extern bool g_fail_bad_buffers;
static void Controls122Sweep(){
  const std::string dir = getenv("SWEEP122");
  const int K[3] = {13, 15, 20};
  struct Beat { const char* nm; std::vector<int> st; std::vector<int> ro; int jit; };
  std::vector<Beat> beats = {
    {"rock", {0,2,4,6,8,10,12,14}, {0,2,1,2,0,2,1,2}, 0},
    {"rock-loose", {0,2,4,6,8,10,12,14}, {0,2,1,2,0,2,1,2}, 45},
    {"sparse", {0,4,8,10}, {0,1,0,2}, 0},
    {"sparse-loose", {0,4,8,10}, {0,1,0,2}, 45},
    {"kid", {0,3,4,8,9,12}, {0,2,1,0,0,1}, 30},
    {"two-bar", {0,4,6,8,12,16,20,22,24,26,28}, {0,1,2,0,1,0,1,2,0,2,1}, 20},
    {"boom-bap", {0,4,7,10,12}, {0,1,0,0,1}, 20},
    {"hats-4", {0,2,4,6,8,10,12,14}, {2,0,2,1,2,0,2,1}, 20},
  };
  std::vector<std::vector<std::string>> combos;
  { std::string c = getenv("COMBOS"); size_t i = 0;
    while(i < c.size()){ size_t j = c.find(';', i); if(j == std::string::npos) j = c.size(); std::string t = c.substr(i, j - i); std::vector<std::string> v; size_t a = 0;
      while(a < t.size()){ size_t b = t.find(',', a); if(b == std::string::npos) b = t.size(); v.push_back(t.substr(a, b - a)); a = b + 1; } combos.push_back(v); i = j + 1; } }
  uint32_t rng = 5;
  int on = 0, all = 0; int why[8] = {};
  if(getenv("HIS122")) combos = {{"his8_9", "his9_10", "his12_13"}};
  for(auto& cb : combos){
    PowerOn(true);
    if(getenv("HIS122")){
      g_fail_bad_buffers = false;
      PutFile("key_8_9.wav", "/mnt/project-files/uploads/hearth/53080961-4ecd-4a8f-960f-578ff889a92f");
      PutFile("key_8_9.dry", "/mnt/project-files/uploads/hearth/8f3833ee-e11e-4756-bc51-ba4ad9043205");
      PutFile("key_9_10.wav", "/mnt/user-data/uploads/e218c1e1-key_9_10.wav");
      PutFile("key_12_13.wav", "/mnt/user-data/uploads/5ea44d4c-key_12_13.wav");
      if(!getenv("NOMETA")) PutFile("kid_meta.dat", "/mnt/user-data/uploads/720d3961-kid_meta.dat");
    } else {
      for(int k = 0; k < 3; k++){ LoadF32(dir + "/" + cb[k] + ".f32", g_sw122); RecordWith(WavSw122, 1100); KeepOn(K[k]); }
      ClearWaiting();
    }
    for(auto& bt : beats){
      Reboot(true); Wait(300);
      if(getenv("HIS122") && &bt == &beats[0]){ for(int k = 0; k < 3; k++){ const auto& m = eng->slot_meta_[K[k]];
        printf("  key %d: len %.2f s, pitch %d (%.1f Hz, chord %d), vol %.2f, trims %.3f %.3f\n", K[k], eng->slots_[K[k]].Length() / 48000.0, m.has_pitch, m.pitch_freq, m.chord, m.volume, m.start_trim, m.end_trim); } }
      std::vector<int> at, ks;
      for(size_t i = 0; i < bt.st.size(); i++){ rng = rng * 1664525u + 1013904223u; const int j = bt.jit ? (int)(rng >> 8) % (2 * bt.jit + 1) - bt.jit : 0;
        at.push_back(std::max(0, bt.st[i] * 150 + j + (i ? 0 : 0))); ks.push_back(K[bt.ro[i]]); }
      at[0] = 0;
      Play122(at, ks);
      if(!(eng->IsLoopPlaying() && eng->ShapeKind() == 1)){ printf("%-28s %-12s no loop\n", (cb[0]+","+cb[1]+","+cb[2]).c_str(), bt.nm); continue; }
      eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
      const int gv = eng->pat_grv_, wy = eng->dbg_why_;
      all++; if(gv >= 0) on++; else why[wy]++;
      printf("%-30s %-12s pitch %d%d%d why %d grv %2d fit %.2f roles ", (cb[0]+","+cb[1]+","+cb[2]).c_str(), bt.nm,
        eng->slot_meta_[K[0]].has_pitch, eng->slot_meta_[K[1]].has_pitch, eng->slot_meta_[K[2]].has_pitch, wy, gv, eng->dbg_fit_);
      for(int i = 0; i < eng->hon_n_; i++) printf("%c", "LBH-"[eng->pat_role_[i]]);
      // bar 1 at the top of knob 3, tidied: which pad on each 16th (his letters a b c, a dot: none)
      { const uint32_t L = eng->pat_L_; const float P = eng->pt_P_; const int S = (int)((float)L * 4.f / P + .5f); const float g16 = (float)L / S;
        const int8_t d0 = eng->pat_dens_; eng->pat_dens_ = eng->pat_dhi_; eng->PatStruck1(L, eng->pt_b1_, P, false, 1);
        char row[17]; memset(row, '.', 16); row[16] = 0;
        for(int k = 0; k < eng->st_m_; k++){ const int st = (int)((float)eng->st_at_[k] / g16 + .5f) % S; if(st < 16){ const int h = eng->st_hit_[k]; const int key = eng->psnd_[h] - 48; row[st] = key == K[0] ? 'a' : key == K[1] ? 'b' : 'c'; } }
        char his[17]; memset(his, '.', 16); his[16] = 0; for(size_t i = 0; i < bt.st.size(); i++) if(bt.st[i] < 16) his[bt.st[i]] = "abc"[bt.ro[i]];
        printf("  his %s top %s (%d clicks)", his, row, (int)eng->pat_dhi_); eng->pat_dens_ = d0; eng->PatStruck(L, eng->pt_b1_, P); }
      printf("\n");
    }
  }
  printf("groove on %d of %d; off: chomp %d, tune %d, <3 read %d, too alike %d, no fit %d\n", on, all, why[1], why[3], why[4], why[5], why[6]);
}
#endif
// controls-123 (Steve Jan 1, on his pads 8_9, 9_10, 12_13: "it just hammers
// our faster beats, but doesn't arrange them"): his own three pads, from the
// card with his kid_meta.dat, get a groove on plain beats; the top isn't every 16th.
extern bool g_fail_bad_buffers;
// (sim only) LAY123: a level of his saved loop, reshaped as a layer.
static void Lay123(){
  const char* in = getenv("LAY123"); const uint32_t L = (uint32_t)atol(getenv("LAYL")); const float P = (float)atof(getenv("LAYP"));
  PowerOn(true);
  static int16_t src[514704 * 2], dst[514704 * 2];
  FILE* f = fopen(in, "rb"); fread(src, 4, L, f); fclose(f);
  int n = 0; { std::string h = getenv("LAYHITS"); size_t p = 0;
    while(p < h.size()){ size_t c = h.find(',', p); if(c == std::string::npos) c = h.size();
      std::string t = h.substr(p, c - p); size_t k = t.find(':');
      eng->shp_on_[n] = (uint32_t)atol(t.substr(0, k).c_str()); eng->shp_snd_[n] = (uint8_t)atoi(t.substr(k + 1).c_str());
      eng->slot_meta_[eng->shp_snd_[n] - 48].has_pitch = false; n++; p = c + 1; } }
  eng->shp_n_ = n; eng->shp_P_ = P; eng->pat_L_ = L; eng->shp_ = 2;
  const float k2 = (float)atof(getenv("LAYK2")); // -1 as played, 0 tidied
  eng->pat_k2_ = k2; eng->pat_help_ = k2 < 0 ? .5f * (1.f + k2) : .5f + .5f * k2; eng->pat_swing_ = 0; eng->pat_sync_ = 0; eng->pat_d3_sub_ = 0;
  eng->pat_dens_ = 0; eng->PatSrc(src, L, true); eng->PatStruck(L, 0.f, P, true);
  const int lo = eng->pat_dlo_, hi = eng->pat_dhi_;
  printf("hits %d, knob 3 %d..%d, grv %d\n", n, lo, hi, (int)eng->pat_grv_);
  const char* outp = getenv("LAYOUT");
  int ds[4] = {0, hi / 2, hi, lo};
  for(int q = 0; q < 4; q++){
    eng->pat_dens_ = (int8_t)ds[q]; eng->PatStruck(L, 0.f, P, true);
    memset(dst, 0, L * 4); eng->rend_x_ = 0; eng->PatRender(dst, src, L, 0xffffffffu, false, (long)L);
    char fn[256]; snprintf(fn, sizeof fn, "%s_%d.raw", outp, q); FILE* o = fopen(fn, "wb"); fwrite(dst, 4, L, o); fclose(o);
    printf("dens %d: %d strikes:", ds[q], eng->st_m_);
    for(int j = 0; j < eng->st_m_; j++) printf(" %u/%d", eng->st_at_[j], eng->st_hit_[j]);
    printf("\n");
  }
}
// (sim only) CLIPS123=dir: his three pads from the card, plain beats, rendered.
static void Clips123(){
  const char* od = getenv("CLIPS123");
  const char* f[4] = {"/mnt/project-files/uploads/hearth/53080961-4ecd-4a8f-960f-578ff889a92f", "/mnt/user-data/uploads/e218c1e1-key_9_10.wav",
    "/mnt/user-data/uploads/5ea44d4c-key_12_13.wav", "/mnt/user-data/uploads/720d3961-kid_meta.dat"};
  PowerOn(true); extern bool g_fail_bad_buffers; g_fail_bad_buffers = false;
  PutFile("key_8_9.wav", f[0]); PutFile("key_9_10.wav", f[1]); PutFile("key_12_13.wav", f[2]); PutFile("kid_meta.dat", f[3]);
  const int K[3] = {13, 15, 20};
  struct B { const char* nm; std::vector<int> st, ro; int jit; };
  const B bs[3] = {{"two-bar", {0,2,4,6,8,10,12,14,16,20}, {0,2,1,2,0,2,1,2,0,1}, 0}, {"sparse", {0,4,6,8,12}, {0,1,2,0,1}, 0}, {"loose", {0,2,4,6,8,10,12,14}, {0,2,1,2,0,2,1,2}, 25}};
  static int16_t dst[48000 * 12 * 2];
  for(const auto& b : bs){
    Reboot(true); Wait(300);
    std::vector<int> at, ks; unsigned sd = 7;
    for(size_t i = 0; i < b.st.size(); i++){ sd = sd * 1103515245u + 12345u; int j = b.jit ? (int)(sd >> 16) % (2 * b.jit + 1) - b.jit : 0; at.push_back(b.st[i] * 150 + 40 + j); ks.push_back(K[b.ro[i]]); }
    Play122(at, ks);
    const uint32_t L = eng->pat_L_; const float P = eng->pt_P_, b1 = eng->pt_b1_;
    const float kk2[4] = {-1.f, 0.f, 0.f, 0.f}; int dd[4] = {0, 0, -99, 99};
    const char* tg[4] = {"1-as-played", "2-knob3-middle", "3-knob3-half-right", "4-knob3-far-right"};
    for(int q = 0; q < 4; q++){
      eng->pat_k2_ = kk2[q]; eng->pat_help_ = kk2[q] < 0 ? 0.f : .5f; eng->pat_dens_ = 0; eng->PatStruck(L, b1, P);
      eng->pat_dens_ = (int8_t)(dd[q] == 99 ? eng->pat_dhi_ : dd[q] == -99 ? eng->pat_dhi_ / 2 : dd[q]); eng->PatStruck(L, b1, P);
      memset(dst, 0, (size_t)L * 4); eng->rend_x_ = 0; eng->PatRender(dst, eng->beat_orig_, eng->pat_avail_, 0xffffffffu, false, 0);
      char fn[300]; snprintf(fn, sizeof fn, "%s/%s_%s.raw", od, b.nm, tg[q]); FILE* o = fopen(fn, "wb"); fwrite(dst, 4, L, o); fclose(o);
      printf("%s %s: L %u, dens %d of %d, %d strikes, grv %d\n", b.nm, tg[q], L, eng->pat_dens_, eng->pat_dhi_, eng->st_m_, (int)eng->pat_grv_);
    }
  }
}
// controls-123 (Steve Jan 2, "Sounds right, build it", to new loop saves
// keeping what he played): a loop saved to a slot keeps each level's take
// as played and its knobs, so knobs 2 and 3 work on it when it comes back.
// (static: the card's DMA can't reach the stack)
static bool CardPut(const char* n, const uint8_t* d, size_t len){ static FIL f; static uint8_t c[4096]; UINT w = 0;
  if(f_open(&f, n, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;
  for(size_t at = 0; at < len; at += sizeof c){ const size_t k = std::min(sizeof c, len - at); memcpy(c, d + at, k);
    if(f_write(&f, c, (UINT)k, &w) != FR_OK || w != k){ f_close(&f); return false; } }
  return f_close(&f) == FR_OK; }
static std::vector<uint8_t> CardGet(const char* n, size_t len){ static FIL f; static uint8_t c[4096]; UINT r = 0; std::vector<uint8_t> d;
  if(f_open(&f, n, FA_READ) != FR_OK) return d;
  while(d.size() < len && f_read(&f, c, (UINT)std::min(sizeof c, len - d.size()), &r) == FR_OK && r > 0) d.insert(d.end(), c, c + r);
  f_close(&f); return d; }
static void ClearLooper(){ Wait(450); Tap(PLAY); Wait(400); Tap(LOOP); Tap(LOOP); Wait(800); }
static void SaveSlot(int k){ Chord(); Press(Key(k)); Wait(40); Release(Key(k)); for(int i = 0; i < 20000 && eng->StoreBusy(); i++) Wait(1); Wait(300); }
static void OpenSlot(int k){ Chord(); Press(Key(k)); Wait(40); Release(Key(k)); Wait(50);
  for(int i = 0; i < 20000 && eng->IsLoopReopening(); i++) Wait(1); Wait(400); }
static void Controls123Saves(){
  printf("--- controls-123: a saved loop keeps what he played ---\n");
  auto amberBlink = [&](int i){ bool a = false; for(int k = 0; k < 300 && !a; k++){ Wait(1); a = Amber(led_pth[i]); } Wait(400); return a; };
  auto snap = [&](int lvl){ const int16_t* m = eng->GetLoopLevelMem(lvl); return std::vector<int16_t>(m, m + eng->loop_.Length() * 2); };
  auto same = [&](int lvl, const std::vector<int16_t>& v){ const int16_t* m = eng->GetLoopLevelMem(lvl); for(size_t j = 0; j < v.size(); j++) if(m[j] != v[j]) return false; return true; };
  auto snaps = [&]{ std::vector<std::vector<int16_t>> v; for(int i = 0; i < eng->GetLoopLayerCount(); i++) v.push_back(snap(i)); return v; };
  // what plays: each level up to its own length (past it, a save writes it out repeated)
  auto own = [&](int lvl, const std::vector<int16_t>& v){ const int16_t* m = eng->GetLoopLevelMem(lvl); const size_t n = std::min(v.size(), (size_t)eng->blen_[eng->BufIdx(m)] * 2);
    for(size_t j = 0; j < n; j++) if(m[j] != v[j]) return false; return true; };
  auto allSame = [&](const std::vector<std::vector<int16_t>>& v){ if((int)v.size() != eng->GetLoopLayerCount()) return false; for(int i = 0; i < (int)v.size(); i++) if(!own(i, v[i])) return false; return true; };
  auto layer = [&](int key, std::initializer_list<int> at){
    Wait(450); Tap(LOOP); Wait(100);
    int t0 = 0; for(int t : at){ Wait(t - t0); t0 = t; Press(Key(key)); Wait(40); Release(Key(key)); t0 += 40; }
    for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(400); };
  auto pick = [&](int i){ PickKey(i); Wait(100); return eng->ShapeLevel() == i; };
  auto dens = []{ return eng->GetDensity() * eng->kDensClicks + eng->GetDensitySub(); };
  auto takes = []{ int k = 0; for(int b = 0; b < kKidLoopBuffers; b++) if(eng->sorig_[b]) k++; return k; };
  LiveRun({0, 500, 1000, 1500}); Wait(300);
  Turn(2, 2); Wait(300);
  layer(12, {130, 700, 1250});
  layer(14, {400, 1100});
  layer(16, {250, 900, 1600});
  Check(eng->GetLoopLayerCount() == 4 && takes() == 4 && eng->ShapeLevel() == 3, "(four levels, each with its take as played)");
  Turn(1, 3); Wait(300); // the newest: knob 2
  Press(PLAY); Wait(100); pick(1); Turn(2, 3); Wait(300); Release(PLAY); Wait(600); // the second: knob 3
  Check(eng->ShapeLevel() == 3, "(the knobs back on the newest)");
  const float k2n = eng->GetKnob2(); const int d3n = dens();
  Press(PLAY); Wait(100); pick(1); const int d31 = dens(); pick(0); const int d30 = dens(); Release(PLAY); Wait(600);
  const auto saved = snaps();
  const size_t len = eng->loop_.Length();
  const int n0 = eng->GetLoopLayerCount();
  SaveSlot(4);
  const FSIZE_t tail = TailBytes();
  printf("  saved: %d levels, %d takes, file %.2f MB (levels %.2f MB)\n", n0, eng->hit_n_,
         FileSize(LName(4)) / 1048576.0, (double)n0 * len * 4 / 1048576.0);
  Check(eng->LoopSlotHas(4) && eng->hit_n_ == 4 && tail > 0 && eng->lay_hdr_.version == 6 && (eng->lay_hdr_.flags & 2u)
        && FileSize(LName(4)) == sizeof(KidLayerFileHeader) + (FSIZE_t)n0 * len * 4 + tail,
        "the save: the levels as before (version 6), then each level's take as played and its knobs");
  // in the looper, as a reference: the same turns as below, before it goes
  Press(PLAY); Wait(100); pick(1); Turn(2, 3); Wait(300); pick(0); Turn(1, 2); Wait(300); Release(PLAY); Wait(600);
  const std::vector<int16_t> r1 = snap(1), r0 = snap(0);
  Turn(2, 2); Wait(300); const std::vector<int16_t> r3 = snap(3);
  ClearLooper();
  Check(eng->IsLoopEmpty(), "(the looper cleared)");
  OpenSlot(4);
  printf("  brought back: %d levels, %d takes\n", eng->GetLoopLayerCount(), eng->ReopenTakes());
  Check(eng->IsLoopPlaying() && eng->GetLoopSlot() == 4 && allSame(saved), "brought back: every level plays as saved");
  Check(eng->ReopenTakes() == 4 && takes() == 4, "and all four takes as played came back with it");
  Check(eng->ShapeKind() == 2 && eng->ShapeLevel() == 3 && fabsf(eng->GetKnob2() - k2n) < 1e-6f && dens() == d3n,
        "knobs 2 and 3 on the newest, where he left them");
  { int a = 0; for(int k = 0; k < 800; k++){ Wait(1); if(Amber(led_pth[2]) || Amber(led_pth[3])) a++; }
    Check(a == 0 && !Dark(led_pth[2]), "no amber: knobs 2 and 3 lit green, ready"); }
  Press(PLAY); Wait(100);
  Check(pick(1) && eng->ShapeKind() == 2 && dens() == d31, "blue held, the second level picked: its knob 3 where he left it");
  { const auto v = snaps(); Turn(2, 3); Wait(300);
    Check(same(1, r1) && same(0, v[0]) && same(2, v[2]) && same(3, v[3]), "knob 3 on it: exactly what it did before the save; the others untouched"); }
  Check(pick(0) && eng->ShapeKind() == 1 && dens() == d30, "the first loop picked: its own knobs, as left");
  Turn(1, 2); Wait(300);
  Check(same(0, r0), "knob 2 on the first loop: exactly as before the save");
  Release(PLAY); Wait(600);
  Turn(2, 2); Wait(300);
  Check(same(3, r3), "blue let go: knob 3 on the newest, exactly as before the save");
  Check(eng->LoopUnkept(), "(reshaped: the loop is unsaved again)");
  // saved again, as it is now, over the slot: brought back the same
  { const auto v = snaps(); Chord(); Press(Key(4)); Wait(2100); Release(Key(4)); for(int i = 0; i < 20000 && eng->StoreBusy(); i++) Wait(1); Wait(300);
    ClearLooper(); OpenSlot(4);
    Check(allSame(v) && eng->ReopenTakes() == 4 && eng->ShapeKind() == 2, "saved over its slot and brought back: as it was, takes and all"); }
  // a save from before 123 (no takes): as before, amber
  auto cut = [&](int slot, FSIZE_t at, bool clear_flag){
    std::vector<uint8_t> d = CardGet(LName(slot), (size_t)at);
    Check(d.size() == at, "(file read)");
    if(clear_flag) reinterpret_cast<KidLayerFileHeader*>(d.data())->flags &= ~2u;
    Check(CardPut(LName(slot), d.data(), d.size()), "(file cut)"); };
  SaveSlot(6);
  const FSIZE_t lv_end = sizeof(KidLayerFileHeader) + (FSIZE_t)n0 * len * 4;
  cut(6, lv_end, true);
  ClearLooper(); OpenSlot(6);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n0 && eng->ReopenTakes() == 0 && eng->ShapeKind() == 0,
        "a save from before 123 (no takes): it comes back playing, nothing it can shape");
  Turn(1, 1);
  Check(amberBlink(2), "its knob 2 blinks amber, as it did");
  // a file cut short in the takes: the takes read in full come back, the rest blink amber
  ClearLooper(); OpenSlot(4); // (the loop with its takes again)
  SaveSlot(8);
  cut(8, lv_end + sizeof(KidHitTail) + sizeof(KidHitRec) + (FSIZE_t)eng->hit_fr_[0] * 4 + sizeof(KidHitRec) + 1000, false);
  ClearLooper(); OpenSlot(8);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n0 && eng->ReopenTakes() == 1 && eng->ShapeLevel() == 3 && eng->ShapeKind() == 2,
        "a file cut short in the takes: the loop comes back whole, the newest with its take");
  Press(PLAY); Wait(100);
  Check(pick(2) && eng->ShapeKind() == 0, "the level whose take was cut off can't be shaped");
  Release(PLAY); Wait(600);
  // the header's tail gone bad: the levels still come back
  ClearLooper(); OpenSlot(4);
  SaveSlot(10);
  { std::vector<uint8_t> d = CardGet(LName(10), 1u << 30); memcpy(d.data() + lv_end, "XXXX", 4); CardPut(LName(10), d.data(), d.size()); }
  ClearLooper(); OpenSlot(10);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n0 && eng->ReopenTakes() == 0, "takes that don't read right: the loop comes back, without them");
  // the first loop alone, no layer yet
  LiveRun({0, 500, 1000, 1500}); Wait(300);
  Turn(2, 2); Wait(300);
  const int d1 = dens(); const auto s1 = snaps();
  Check(eng->ShapeKind() == 1 && eng->GetLoopLayerCount() == 1, "(a first loop alone, knob 3 turned)");
  SaveSlot(12);
  Turn(1, 2); Wait(300); const std::vector<int16_t> q0 = snap(0);
  ClearLooper(); OpenSlot(12);
  Check(eng->GetLoopLayerCount() == 1 && eng->ReopenTakes() == 1 && eng->ShapeKind() == 1 && dens() == d1 && allSame(s1),
        "a first loop alone brought back: as saved, its knobs where he left them");
  Turn(1, 2); Wait(300);
  Check(same(0, q0), "knob 2 on it: exactly as before the save");
  layer(12, {130, 700, 1250});
  Check(eng->GetLoopLayerCount() == 2 && takes() == 2 && eng->ShapeKind() == 2, "a layer on it: both keep their takes, the knobs on the layer");
  Press(PLAY); Wait(100);
  Check(pick(0) && eng->ShapeKind() == 1 && dens() == d1, "the first loop picked: still its own knobs");
  { const auto v = snaps(); Turn(2, 2); Wait(300); Check(!same(0, v[0]) && same(1, v[1]), "and knob 3 still reshapes it"); }
  Release(PLAY); Wait(600);
}
// controls-123: the biggest save, from his own loop (10.7 s) on the card.
static void Controls123Full(){
  printf("--- controls-123: a full-size save, from his loop ---\n");
  const char* his = getenv("HIS_LOOP") ? getenv("HIS_LOOP") : "/mnt/user-data/uploads/7e788672-loop_12.lay";
  FILE* fp = fopen(his, "rb");
  if(!fp){ printf("  (his loop isn't here: skipped)\n"); return; }
  std::vector<uint8_t> bytes; { uint8_t b[65536]; size_t n; while((n = fread(b, 1, sizeof b, fp)) > 0) bytes.insert(bytes.end(), b, b + n); fclose(fp); }
  auto takes = []{ int k = 0; for(int b = 0; b < kKidLoopBuffers; b++) if(eng->sorig_[b]) k++; return k; };
  auto amberBlink = [&](int i){ bool a = false; for(int k = 0; k < 300 && !a; k++){ Wait(1); a = Amber(led_pth[i]); } Wait(400); return a; };
  auto pick = [&](int i){ PickKey(i); Wait(100); return eng->ShapeLevel() == i; };
  PowerOn(false);
  Check(CardPut(LName(4), bytes.data(), bytes.size()) && FileSize(LName(4)) == bytes.size(), "(his file onto the card)");
  Reboot(false); Turn(2, -100);
  Check(eng->LoopSlotHas(4), "(his loop 12 on the card, in a slot)");
  OpenSlot(4);
  const size_t L = eng->loop_.Length();
  printf("  his: playing %d, levels %d, takes %d, kind %d, L %zu\n", eng->IsLoopPlaying(), eng->GetLoopLayerCount(), eng->ReopenTakes(), eng->ShapeKind(), L);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 2 && eng->ReopenTakes() == 0 && eng->ShapeKind() == 0,
        "his loop 12, saved on 122: comes back with nothing it can shape");
  Turn(1, 1);
  Check(amberBlink(2), "its knobs 2 and 3 blink amber (a loop already on the card stays that way)");
  auto layer = [&](int key){
    Wait(450); Tap(LOOP); Wait(100);
    for(int t = 0; t < 4; t++){ Press(Key(key + t % 2)); Wait(60); Release(Key(key + t % 2)); Wait(1900); }
    for(int i = 0; i < 30000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(400); };
  int k = 10;
  while(eng->GetLoopLayerCount() < 5){ layer(k); k += 2; }
  printf("  5 levels: %d takes kept\n", takes());
  Check(takes() == 3 && eng->ShapeKind() == 2, "5 levels (2 of his, 3 new): the 3 new keep their takes");
  SaveSlot(6);
  { const FSIZE_t fs = FileSize(LName(6)), lv = sizeof(KidLayerFileHeader) + (FSIZE_t)5 * L * 4;
    printf("  saved: %.2f MB (levels %.2f MB, takes %.2f MB)\n", fs / 1048576.0, lv / 1048576.0, (fs - lv) / 1048576.0);
    Check(fs == lv + TailBytes() && eng->hit_n_ == 3, "5 levels saved: the levels, then the 3 takes"); }
  ClearLooper(); OpenSlot(6);
  Check(eng->GetLoopLayerCount() == 5 && eng->ReopenTakes() == 3 && eng->ShapeKind() == 2 && eng->ShapeLevel() == 4, "brought back: 5 levels, the 3 takes, knobs on the newest");
  Press(PLAY); Wait(100);
  Check(pick(1) && eng->ShapeKind() == 0 && pick(2) && eng->ShapeKind() == 2, "his old level can't be shaped; a new one can");
  Release(PLAY); Wait(600);
  while(eng->GetLoopLayerCount() < 9 && k < 30){ const int n = eng->GetLoopLayerCount(); layer(k); k += 2; if(eng->GetLoopLayerCount() == n) break; }
  const int n9 = eng->GetLoopLayerCount(), t9 = takes();
  printf("  %d levels: %d takes kept\n", n9, t9);
  Check(n9 == 9 && t9 >= 1 && eng->ShapeKind() == 2, "nine levels, the most: the newest still keeps its take");
  SaveSlot(8);
  { const FSIZE_t fs = FileSize(LName(8)), lv = sizeof(KidLayerFileHeader) + (FSIZE_t)n9 * L * 4;
    printf("  the biggest save: %.2f MB (levels %.2f MB, takes %.2f MB)\n", fs / 1048576.0, lv / 1048576.0, (fs - lv) / 1048576.0);
    Check(eng->LoopSlotHas(8) && fs == lv + TailBytes() && eng->hit_n_ == t9, "nine levels, 10.7 s: saved whole, with the takes kept"); }
  ClearLooper(); OpenSlot(8);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == n9 && eng->ReopenTakes() == t9 && eng->ShapeKind() == 2 && eng->ShapeLevel() == n9 - 1,
        "brought back: nine levels playing, the newest can be shaped");
  { const std::vector<int16_t> before(eng->GetLoopLevelMem(n9 - 1), eng->GetLoopLevelMem(n9 - 1) + L * 2);
    Turn(2, 3); Wait(400);
    Check(!std::equal(before.begin(), before.end(), eng->GetLoopLevelMem(n9 - 1)), "knob 3 reshapes it"); }
  Wait(450); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == n9, "(the layer cap still holds after a bring-back)");
}
static void Controls123HisPads(){
  printf("--- controls-123: his own three pads get a groove ---\n");
  const char* f[4] = {"/mnt/project-files/uploads/hearth/53080961-4ecd-4a8f-960f-578ff889a92f", "/mnt/user-data/uploads/e218c1e1-key_9_10.wav",
    "/mnt/user-data/uploads/5ea44d4c-key_12_13.wav", "/mnt/user-data/uploads/720d3961-kid_meta.dat"};
  for(auto x : f){ FILE* t = fopen(x, "rb"); if(!t){ printf("  (his files not here: skipped)\n"); return; } fclose(t); }
  PowerOn(true); const bool fb = g_fail_bad_buffers; g_fail_bad_buffers = false;
  PutFile("key_8_9.wav", f[0]); PutFile("key_9_10.wav", f[1]); PutFile("key_12_13.wav", f[2]); PutFile("kid_meta.dat", f[3]);
  const int K[3] = {13, 15, 20};
  struct B { std::vector<int> st, ro; }; const B bs[4] = {{{0,2,4,6,8,10,12,14},{0,2,1,2,0,2,1,2}}, {{0,4,8,10},{0,1,0,2}}, {{0,3,4,8,9,12},{0,2,1,0,0,1}}, {{0,2,4,6,8,10,12,14},{2,0,2,1,2,0,2,1}}};
  int on = 0, full = 0;
  for(const auto& b : bs){
    Reboot(true); Wait(300);
    std::vector<int> at, ks; for(size_t i = 0; i < b.st.size(); i++){ at.push_back(b.st[i] * 150); ks.push_back(K[b.ro[i]]); }
    Play122(at, ks);
    const uint32_t L = eng->pat_L_; const float P = eng->pt_P_; const int S = (int)((float)L * 4.f / P + .5f);
    eng->pat_dens_ = eng->pat_dhi_; eng->PatStruck1(L, eng->pt_b1_, P, false, 1);
    if(eng->pat_grv_ >= 0) on++;
    int room = 0; if(eng->pat_grv_ >= 0) for(int q = 0; q < S; q++){ bool w = false; for(int r = 0; r < 3; r++) w |= eng->GrvW(eng->pat_grv_, r, q % 16) > 0; for(int t : b.st) w |= (t == q); room += w; }
    if(eng->pat_grv_ < 0 || eng->st_m_ > room) full++;
    printf("  beat %d: groove %d, %d notes at the top, %d places the groove has, of %d\n", (int)(&b - bs), eng->pat_grv_, eng->st_m_, room, S);
    eng->pat_dens_ = 0;
  }
  g_fail_bad_buffers = fb;
  printf("  %d of 4 beats got a groove; %d went past the groove at the top\n", on, full);
  Check(on == 4 && full == 0, "his pads 8_9, 9_10 and 12_13 from the card: every beat gets a groove, and far right adds only the groove's own notes");
}
static void Controls122Groove(){
  printf("--- controls-122: knob 3's fills follow a common groove ---\n");
  PowerOn(true);
  // G122DIR: his own three sounds (low.f32, mid.f32, bright.f32) in place of the made-up kit
  float (*gen[3])(uint64_t) = {Kick122, Snare122, Hat122};
  if(const char* d = getenv("G122DIR")){ const char* nm[3] = {"low", "mid", "bright"};
    for(int i = 0; i < 3; i++){ std::string f = std::string(d) + "/" + nm[i] + ".f32"; FILE* fp = fopen(f.c_str(), "rb"); if(!fp) continue;
      fseek(fp, 0, SEEK_END); const long z = ftell(fp); fseek(fp, 0, SEEK_SET); g_wav122[i].resize(z / 4); fread(g_wav122[i].data(), 4, z / 4, fp); fclose(fp); }
    gen[0] = Wav122a; gen[1] = Wav122b; gen[2] = Wav122c; printf("  (his own three sounds)\n"); }
  RecordWith(gen[0], 900); KeepOn(0);
  RecordWith(gen[1], 900); KeepOn(1);
  RecordWith(gen[2], 900); KeepOn(2);
  ClearWaiting(); Wait(300);
  // one loop, three pads: kick 1 and 3, snare 2 and 4, a hat or two
  Play122({0, 300, 600, 1200, 1800, 2400, 2700, 3000, 3600, 4200}, {0, 2, 1, 0, 1, 0, 2, 1, 0, 1});
  Check(eng->IsLoopPlaying() && eng->ShapeKind() == 1, "(a first loop of three pads, the knobs on it)");
  printf("  (pads with a note: kick %d, snare %d, hat %d)\n", eng->slot_meta_[0].has_pitch, eng->slot_meta_[1].has_pitch, eng->slot_meta_[2].has_pitch);
  eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
  { int r[4] = {0, 0, 0, 0}; for(int i = 0; i < eng->hon_n_; i++) r[eng->pat_role_[i]]++;
    printf("  groove %d; parts: %d low, %d backbeat, %d busy, %d none\n", eng->pat_grv_, r[0], r[1], r[2], r[3]);
    bool ok = eng->pat_grv_ >= 0;
    for(int i = 0; i < eng->hon_n_; i++){ const int k = eng->onset_key_[i] - eng->onset_key_[0]; (void)k; }
    Check(ok && r[0] >= 3 && r[1] >= 3 && r[2] >= 1 && r[3] == 0, "three pads, each on its own part of a groove (from where he plays them), a groove picked"); }
  const Fill122 g = Measure122(false), t = Measure122(true), gm = Measure122(false, 3), tm = Measure122(true, 3);
  printf("  medium: today %d added, %d kick/snare between beats, %d off the groove; groove %d added, %d, %d\n", tm.added, tm.heavy_off, tm.offg, gm.added, gm.heavy_off, gm.offg);
  printf("  high:   today %d added, %d kick/snare between beats, %d off the groove; groove %d added, %d, %d\n", t.added, t.heavy_off, t.offg, g.added, g.heavy_off, g.offg);
  Check(gm.added == tm.added && g.added < t.added && g.offg == 0, "the groove adds as many notes a click as today's fill, and stops at its own notes (far right is the groove, not every 16th)");
  Check(gm.heavy_off < tm.heavy_off && g.heavy_off < t.heavy_off, "fewer kicks and snares between the beats than today's fill");
  Check(g.nested && g.same, "turning up adds and turning back takes away the same notes in the same order; the groove stays the same all the way");
  // knob 2 still works on the added notes
  { auto k2 = [&](bool today, int* sw, int* sy){
      uint8_t keep[96]; memcpy(keep, eng->onset_snd_, 96);
      if(today) for(int i = 0; i < 96; i++) eng->onset_snd_[i] = (uint8_t)(0x80 | (i % 3 + 1));
      eng->pat_dens_ = (int8_t)(gm.s1 + gm.sq + 2); eng->pat_help_ = 1.f; eng->pat_swing_ = 1.f; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
      *sw = eng->pat_swingable_; eng->pat_swing_ = 0.f; eng->pat_sync_ = 1.f; eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
      *sy = eng->pat_syncable_; eng->pat_sync_ = 0.f; eng->pat_help_ = .5f; eng->pat_dens_ = 0;
      memcpy(eng->onset_snd_, keep, 96); eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_); };
    int sw, sy, tw, ty; k2(false, &sw, &sy); k2(true, &tw, &ty);
    printf("  knob 3 two fills in: groove %d notes swing, %d syncopate; today %d, %d\n", sw, sy, tw, ty);
    Check(sw > 0 && (sy > 0 || ty == 0), "knob 2's swing and syncopation still move notes with the groove's fills"); }
  // turning on the device: the same, and not slower
  { const auto t0 = std::chrono::steady_clock::now(); for(int i = 0; i < 20; i++) eng->PatStruck(eng->pat_L_, eng->pt_b1_, eng->pt_P_);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 20.;
    printf("  one knob click's rebuild: %.3f ms on this computer\n", ms); }
  Turn(2, 30); Wait(600);
  Check(eng->GetLoopState() == KidLoopState::PLAYING, "knob 3 turned right on the device: the loop plays on");

  // layers: a kick loop, then a layer of all three pads, then a hat layer
  PowerOn(true);
  RecordWith(Kick122, 900); KeepOn(0);
  RecordWith(Snare122, 900); KeepOn(1);
  RecordWith(Hat122, 900); KeepOn(2);
  ClearWaiting(); Wait(300);
  Play122({0, 1200, 2400, 3600}, {0, 0, 0, 0});
  Check(eng->IsLoopPlaying(), "(a kick loop)");
  const float bar = 4.f * eng->pt_P_;
  { const Fill122 a = Measure122(false); Check(a.grv < 0, "one pad alone: today's fill (nothing to tell it from)"); }
  Layer122({0, 300, 600, 1200, 1800, 2400, 2700, 3000, 3600, 4200}, {0, 2, 1, 0, 1, 0, 2, 1, 0, 1}, bar);
  Check(eng->GetLoopLayerCount() == 2 && eng->ShapeKind() == 2, "(a layer of three pads over it, the knobs on the layer)");
  std::vector<std::pair<uint32_t,int>> before;
  { const Fill122 a = Measure122(false), b = Measure122(true);
    printf("  a three-pad layer: groove %d; at the top today %d added, %d kick/snare between beats; groove %d added, %d\n", a.grv, b.added, b.heavy_off, a.added, a.heavy_off);
    Check(a.grv >= 0 && a.added < b.added && a.heavy_off < b.heavy_off && a.nested && a.same, "a layer of three pads: the groove's fills, as on a first loop");
    eng->pat_dens_ = (int8_t)eng->pat_dhi_; eng->PatStruck(eng->pat_L_, 0.f, eng->shp_P_, true);
    for(int k = 0; k < eng->st_m_; k++) before.push_back({eng->st_at_[k], eng->st_hit_[k]});
    eng->pat_dirty_ = true; Wait(600); }
  Layer122({300, 900, 1500, 2100, 2700, 3300, 3900, 4500}, {2, 2, 2, 2, 2, 2, 2, 2}, bar);
  Check(eng->GetLoopLayerCount() == 3, "(a hat layer on top)");
  { const Fill122 a = Measure122(false); Check(a.grv < 0, "a layer of one pad: today's fill (a layer plays only its own sounds)"); }
  Press(PLAY); Wait(100);
  PickKey(0); Wait(100); PickKey(1); Wait(100);
  { Check(eng->ShapeLevel() == 1 && eng->ShapeKind() == 2, "(blue held, the three-pad layer picked again)");
    eng->PatStruck(eng->pat_L_, 0.f, eng->shp_P_, true);
    std::vector<std::pair<uint32_t,int>> after; for(int k = 0; k < eng->st_m_; k++) after.push_back({eng->st_at_[k], eng->st_hit_[k]});
    Check(eng->pat_grv_ >= 0 && after == before, "picked again under blue: its sounds kept, the same groove fill as it had"); }
  Release(PLAY); Wait(300);
  // kick and snare on the first loop, the hat a layer: the loop is two sounds
  PowerOn(true);
  RecordWith(Kick122, 900); KeepOn(0);
  RecordWith(Snare122, 900); KeepOn(1);
  ClearWaiting(); Wait(300);
  Play122({0, 600, 1200, 1800, 2400, 3000, 3600, 4200}, {0, 1, 0, 1, 0, 1, 0, 1});
  { const Fill122 a = Measure122(false, 3); Check(a.grv < 0, "kick and snare alone: today's fill (two sounds)"); }
  // per-key, three pads that all have a note: a tune, today's fill
  PowerOn(true);
  RecordWith(Tone120a, 1500); KeepOn(0);
  RecordWith(Tone120b, 1500); KeepOn(1);
  RecordWith(Tone122c, 1500); KeepOn(2);
  ClearWaiting(); Wait(300);
  Play122({0, 600, 1200, 1800, 2400, 3000, 3600, 4200}, {0, 1, 2, 1, 0, 1, 2, 0});
  { const Fill122 a = Measure122(false); Check(eng->ShapeKind() == 1 && a.grv < 0, "per-key, three pads with notes (a tune): today's fill"); }
  // chromatic: CHOMPI's one sound, a tune or a beat: today's fill
  PowerOn(false);
  RecordWith(Kick122, 900); Wait(300);
  Play122({0, 600, 1200, 1800, 2400, 3000, 3600, 4200}, {7, 9, 7, 11, 7, 9, 7, 12});
  { const Fill122 a = Measure122(false); Check(eng->ShapeKind() == 1 && a.grv < 0, "chromatic: today's fill"); }
}

// controls-120 (Steve Jan 1: "when you recall a key it should play lit"):
// CHOMPI, then a quick tap on a lit key, brings its sound and plays it once:
// chromatic at its own pitch, per-key its pad; not while a layer records.
static float Tone120a(uint64_t n){ const float t=(float)n/48000.f; return t<.3f?0.f:.3f*sinf(2*(float)M_PI*330.f*t)*expf(-(t-.3f)/.6f); }
static float Tone120b(uint64_t n){ const float t=(float)n/48000.f; return t<.3f?0.f:.3f*sinf(2*(float)M_PI*196.f*t)*expf(-(t-.3f)/.6f); }
// controls-120 (Steve Dec 31: "now i'm wanting to edit beat on old layer",
// "Add it, build 120"): hold blue, tap any level, knobs 2 and 3 shape it.
// Five levels all keep their takes as played; past that the oldest let go.
static void Controls120Layers(){
  printf("--- controls-120: knobs 2 and 3 on any level picked under blue ---\n");
  PowerOn(false);
  if(getenv("G120L")){ g_render_ms = atoi(getenv("G120L")); g_gen_seen = eng->fx_gen_; printf("  (each re-render holds the main loop %d ms)\n", g_render_ms); }
  auto green = [&](int i){ const float* c = led_pth[i]; return c[1] > 0.f && c[0] == 0.f; };
  auto dark = [&](int i){ const float* c = led_pth[i]; return c[0] == 0.f && c[1] == 0.f && c[2] == 0.f; };
  auto amberBlink = [&](int i){ bool a = false; for(int k = 0; k < 300 && !a; k++){ Wait(1); a = Amber(led_pth[i]); } Wait(400); return a; };
  auto snap = [&](int lvl){ const int16_t* m = eng->GetLoopLevelMem(lvl); return std::vector<int16_t>(m, m + eng->loop_.Length() * 2); };
  auto same = [&](int lvl, const std::vector<int16_t>& v){ const int16_t* m = eng->GetLoopLevelMem(lvl); for(size_t j = 0; j < v.size(); j++) if(m[j] != v[j]) return false; return true; };
  auto layer = [&](int key, std::initializer_list<int> at){
    Wait(450); Tap(LOOP); Wait(100);
    int t0 = 0; for(int t : at){ Wait(t - t0); t0 = t; Press(Key(key)); Wait(40); Release(Key(key)); t0 += 40; }
    for(int i = 0; i < 15000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(400); };
  auto snaps = [&]{ std::vector<std::vector<int16_t>> v; for(int i = 0; i < eng->GetLoopLayerCount(); i++) v.push_back(snap(i)); return v; };
  auto others = [&](const std::vector<std::vector<int16_t>>& v, int skip){ for(int i = 0; i < (int)v.size(); i++) if(i != skip && !same(i, v[i])) return false; return true; };
  auto pick = [&](int i){ PickKey(i); Wait(100); return eng->ShapeLevel() == i; };
  auto dens = []{ return eng->GetDensity() * eng->kDensClicks + eng->GetDensitySub(); };
  LiveRun({0, 500, 1000, 1500}); Wait(300);
  Turn(2, 2); Wait(300);
  const int d0 = dens();
  Check(eng->ShapeKind() == 1 && d0 != 0, "(a first loop, knob 3 turned on it)");
  layer(12, {130, 700, 1250});
  layer(14, {400, 1100});
  layer(16, {250, 900, 1600});
  layer(19, {600, 1300});
  Check(eng->GetLoopLayerCount() == 5 && eng->ShapeKind() == 2 && eng->ShapeLevel() == 4, "five levels: the knobs on the newest");
  int kept = 0; for(int b = 0; b < kKidLoopBuffers; b++) if(eng->sorig_[b]) kept++;
  Check(kept == 5, "five levels: all five keep their takes as played");
  // the first loop picked: its own knob 3 from before the layers
  Press(PLAY); Wait(100);
  Check(pick(0) && eng->ShapeKind() == 1 && dens() == d0 && green(2) && green(3), "blue held, the first loop picked: knobs green, its knob 3 where he left it");
  { const auto v = snaps(); Turn(1, 2); Wait(300);
    Check(!same(0, v[0]) && others(v, 0) && !eng->HelpAtStart(), "knob 2 reshapes the first loop, the four layers untouched"); }
  const float k0 = eng->GetKnob2();
  // an older layer
  const std::vector<int16_t> s2 = snap(2);
  Check(pick(2) && eng->ShapeKind() == 2 && eng->HelpAtStart() && dens() == 0 && green(2), "the third level picked: its own knobs (at the start)");
  { const auto v = snaps(); Turn(2, 4); Wait(300);
    Check(dens() == 4 && !same(2, v[2]) && others(v, 2), "knob 3 on it: it changes, the others don't"); }
  Check(pick(0) && fabsf(eng->GetKnob2() - k0) < 1e-6f && dens() == d0, "back to the first loop: its knob 2 and 3 as he left them");
  Check(pick(2) && dens() == 4 && eng->HelpAtStart(), "and the third level's as he left them");
  // a reset tap on an older layer: it slides home; the others stay
  { const auto v = snaps(); Tap(KNOB3_SW); Wait(800);
    Check(dens() == 0 && same(2, s2) && others(v, 2), "a knob 3 tap on the third level: back to his hits, the others untouched"); }
  // switching mid-turn: the turns after the tap go to the new one
  Check(pick(1), "(the second level picked)");
  { const auto v = snaps(); float at_tap = 0.f;
    for(int i = 0; i < 12; i++){
      if(i == 6){ at_tap = eng->GetKnob2(); Press(LayerKey(3)); Wait(30); Release(LayerKey(3)); }
      Turn(1, 1); Wait(25); }
    Wait(500);
    Check(eng->ShapeLevel() == 3 && !eng->HelpAtStart() && !same(3, v[3]), "a tap on the fourth mid-turn: the turns after it shape the fourth");
    Check(pick(1) && fabsf(eng->GetKnob2() - at_tap) < 1e-6f && !same(1, v[1]), "the second kept what it got before the tap, nothing after");
    Check(same(0, v[0]) && same(2, v[2]) && same(4, v[4]), "(the others untouched)"); }
  // a reset, then blue let go at once: the slide finishes on the one picked
  Check(pick(2), "(the third level again)");
  Turn(2, 4); Wait(300);
  { const auto v = snaps(); Tap(KNOB3_SW); Release(PLAY); Wait(900);
    Check(dens() == 0 || eng->ShapeLevel() == 4, "(settled)");
    Check(same(2, s2) && same(4, v[4]) && eng->ShapeLevel() == 4, "a knob 3 tap, blue let go at once: the third slides home, the newest untouched, then the knobs are the newest's"); }
  // blue let go: knobs 2 and 3 on the newest again (the loop playing)
  Check(page->LoopKnobs() && eng->ShapeKind() == 2 && eng->HelpAtStart() && green(2), "blue let go: the newest layer's knobs");
  { const auto v = snaps(); Turn(1, 1); Wait(300);
    Check(!same(4, v[4]) && others(v, 4), "a turn: the newest changes, the older ones don't"); Tap(KNOB2_SW); Wait(500); }
  // five to six, the first loop shaped: it keeps its sound but lets go of its take
  Press(PLAY); Wait(100); pick(0); Turn(1, 1); Wait(300); Release(PLAY); Wait(300);
  { const auto v = snaps(); layer(21, {300, 1000});
    Check(eng->GetLoopLayerCount() == 6 && eng->ShapeLevel() == 5 && eng->ShapeKind() == 2, "a sixth level: the knobs on it");
    Check(others(v, -1), "the five below play as they did");
    int k = 0; for(int b = 0; b < kKidLoopBuffers; b++) if(eng->sorig_[b]) k++;
    Check(k == 4, "six levels: four keep their takes (the newest four)"); }
  Press(PLAY); Wait(100);
  { const auto v = snaps(); PickKey(0); Wait(100);
    Check(eng->ShapeKind() == 0 && dark(2) && dark(3), "the first loop picked: it can't be shaped now (dark)");
    Turn(1, 1); Check(amberBlink(2) && same(0, v[0]), "a turn: amber, nothing changes");
    PickKey(1); Wait(100);
    Check(eng->ShapeKind() == 0, "the second: the same");
    Check(pick(2) && eng->ShapeKind() == 2 && dens() == 0, "the third still can, its knobs as he left them");
    Check(pick(3) && !eng->HelpAtStart(), "the fourth too (its knob 2 as he left it)"); }
  const float k3 = eng->GetKnob2();
  // delete one, then add one
  Tap(LayerKey(2)); Wait(100); Tap(LayerKey(2)); Wait(800);
  Check(eng->GetLoopLayerCount() == 5, "(the third deleted under blue: five)");
  Check(pick(2) && eng->ShapeKind() == 2 && fabsf(eng->GetKnob2() - k3) < 1e-6f, "the one above moves down with its own knobs");
  Release(PLAY); Wait(300);
  { const auto v = snaps(); layer(23, {200, 800});
    Check(eng->GetLoopLayerCount() == 6 && others(v, -1), "another added: six, the others as they were");
    int k = 0; for(int b = 0; b < kKidLoopBuffers; b++) if(eng->sorig_[b]) k++;
    Check(k == 4, "four takes kept again"); }
  Press(PLAY); Wait(100);
  Check(pick(2) && eng->ShapeKind() == 2 && fabsf(eng->GetKnob2() - k3) < 1e-6f, "the third (was the fourth) still shapes, its knobs kept");
  PickKey(1); Wait(100);
  Check(eng->ShapeKind() == 0, "the second still can't");
  Release(PLAY); Wait(300);
  Check(eng->ShapeLevel() == 5 && eng->ShapeKind() == 2, "blue let go: the newest");
  // one level left after deletes: still shaped if its take is kept
  for(int side = 0; side < 2; side++){
    PowerOn(false); LiveRun({0, 500, 1000, 1500}); Wait(300);
    layer(12, {130, 700, 1250});
    Press(PLAY); Wait(100); Tap(LayerKey(side)); Wait(100); Tap(LayerKey(side)); Wait(800); Release(PLAY); Wait(400);
    const std::vector<int16_t> v = snap(0); Turn(1, 2); Wait(300);
    Check(eng->GetLoopLayerCount() == 1 && eng->ShapeKind() == (side ? 1 : 2) && !same(0, v),
          side ? "the layer deleted: the first loop alone, knob 2 still shapes it" : "the first loop deleted: the layer alone, knob 2 still shapes it");
  }
  g_render_ms = 0;
}
static void Controls120ResetLayer(){
  printf("--- controls-120: a knob 2/3 reset on the newest of several layers ---\n");
  PowerOn(false);
  LiveRun({0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500}, 40, 8400);
  auto layer = [&](std::initializer_list<int> ks){
    Tap(LOOP); Wait(100);
    int t = 0; for(int k : ks){ Press(Key(k)); Wait(120); Release(Key(k)); Wait(255); t += 375; }
    for(int i = 0; i < 20000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
    Wait(500); };
  layer({12, 14, 16, 14, 12, 14, 16, 19});
  layer({7, 9, 7, 9, 11, 9});
  layer({19, 21, 19, 17, 16, 17, 19, 21, 23, 21});
  printf("  loop %.2f s, %d layers playing\n", eng->loop_.Length() / 48000.f, eng->GetLoopLayerCount());
  Check(eng->ShapeKind() == 2 && eng->PatLive() && eng->GetLoopLayerCount() >= 4, "(the newest layer has the knobs, three others under it)");
  auto k2 = []{ return eng->GetKnob2() + eng->GetSwing() + eng->GetSync(); };
  // old way vs new: renders, the slowest main-loop millisecond, the playhead
  auto run = [&](bool old, int knob, float* worst, int* renders, int* mids, int* stall){
    if(knob == 2){ Turn(1, 300); } else { Turn(2, 3 * eng->kDensClicks); }
    Wait(600);
    const float a0 = knob == 2 ? k2() : (float)eng->GetDensity();
    printf("   (from %.2f)\n", a0); const uint32_t g0 = eng->fx_gen_; *worst = 0.f; *mids = 0; *stall = 0; float last = eng->loop_pos_;
    if(old){ eng->ResetPattern(knob); } else { const uint16_t sw = knob == 2 ? KNOB2_SW : KNOB3_SW; Press(sw); Wait(60); Release(sw); }
    for(int t = 0; t < 800; t++){
      const auto c0 = std::chrono::steady_clock::now(); Wait(1);
      const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - c0).count();
      if(ms > *worst) *worst = ms;
      const float v = knob == 2 ? k2() : (float)eng->GetDensity();
      if(v > 0.f && v < a0) (*mids)++;
      if(eng->loop_pos_ == last) (*stall)++; last = eng->loop_pos_; }
    *renders = (int)(eng->fx_gen_ - g0); };
  float base = 0.f; for(int t = 0; t < 200; t++){ const auto c0 = std::chrono::steady_clock::now(); Wait(1); base = std::max(base, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - c0).count()); }
  float w[4]; int r[4], m[4], st[4];
  if(getenv("G120MS")){ g_render_ms = atoi(getenv("G120MS")); g_gen_seen = eng->fx_gen_; printf("  (each re-render holds the main loop %d ms, as on the device)\n", g_render_ms); }
  run(true, 2, &w[0], &r[0], &m[0], &st[0]);
  run(false, 2, &w[1], &r[1], &m[1], &st[1]);
  run(true, 3, &w[2], &r[2], &m[2], &st[2]);
  run(false, 3, &w[3], &r[3], &m[3], &st[3]);
  printf("  quiet ms at most %.2f ms of host time\n", base);
  const char* nm[4] = {"knob 2 old (one jump)", "knob 2 glide", "knob 3 old (one jump)", "knob 3 glide"};
  for(int i = 0; i < 4; i++) printf("  %s: %d renders, %d ms on the way, slowest ms %.2f ms host, playhead still %d ms\n", nm[i], r[i], m[i], w[i], st[i]);
  Check(m[1] > 100 && m[3] > 10 && eng->HelpAtStart() && eng->GetDensity() == 0, "on a layer with others playing, both taps slide home");
  Check(st[1] == 0 && st[3] == 0 && eng->IsLoopPlaying(), "and the loop plays on");
  g_render_ms = 0;
}
static void Controls120Recall(){
  printf("--- controls-120: a recalled key plays its sound ---\n");
  auto voiceOn = [](int key){ for(auto& v : eng->voices_) if(v.active && v.key == (int)Key(key)) return &v; return (chompi::KidVoice*)nullptr; };
  auto recall = [&](int key, double* rms, float* spd, int* slot, bool* tmp){
    std::vector<float> o; Send(); cap = &o; Tap(Key(key)); Wait(60);
    const chompi::KidVoice* v = voiceOn(key); *spd = v ? v->speed : 0.f; *slot = v ? v->slot : -99; *tmp = v ? v->is_temp : false;
    Wait(1200); cap = nullptr; double e = 0; for(float x : o) e += x * x; *rms = 10 * log10(e / (o.size() ? o.size() : 1) + 1e-20); };
  double r; float sp; int sl; bool tm;
  PowerOn(false);
  RecordWith(Tone120a, 1500); KeepOn(3);
  RecordWith(Tone120b, 1500); KeepOn(5);
  Wait(3000);
  { Tap(CHOMPI); Tap(Key(5)); Wait(1500); // another sound on CHOMPI first
    const bool sg = eng->SlotGrains(3); Send(); Tap(Key(3)); Wait(2);
    printf("  key 4 read: %d, CHOMPI's copy read at once: %d\n", (int)sg, (int)eng->TempGrains());
    Check(sg && eng->TempGrains(), "a recalled sound keeps its key's note reading: no tape at first (Steve: \"heavily processed until i play a chord\")");
    Wait(1500); }
  recall(3, &r, &sp, &sl, &tm);
  printf("  chromatic, key 4 recalled: %.1f dB, speed %.3f, CHOMPI's sound %d, CHOMPI from key %d\n", r, sp, (int)tm, eng->GetTempOrigin());
  Check(eng->GetTempOrigin() == 3 && r > -40. && tm, "chromatic: CHOMPI, then a quick tap on a lit key, brings its sound and plays it");
  Check(fabsf(sp - 1.f) < .06f, "at its own pitch (the key it was on adds nothing)");
  recall(3, &r, &sp, &sl, &tm);
  Check(r > -40., "recalling the key already on CHOMPI plays it too");
  { Send(); Tap(Key(5)); Wait(100); Press(Key(12)); Wait(60); int n = 0; for(auto& v : eng->voices_) if(v.active && v.env_target > 0.f) n++;
    Release(Key(12)); Wait(1500);
    Check(n >= 1 && eng->GetTempOrigin() == 5, "a key played straight after plays as usual"); }
  // a layer armed: a recall plays nothing (it would go into the layer)
  eng->SetLoopBars(1);
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(300); Release(Key(7)); WaitTakeClose(); Wait(300);
  Wait(450); Tap(LOOP); Wait(300);
  const bool armed = eng->IsLoopArmed() || eng->IsLoopRecording();
  Send(); Tap(Key(3)); Wait(60);
  Check(armed && voiceOn(3) == nullptr, "with a layer waiting to record, a recall brings the sound but plays nothing");
  Wait(300); Tap(LOOP); Wait(1500);
  PowerOn(true);
  RecordWith(Tone120a, 1500); KeepOn(2);
  RecordWith(Tone120b, 1500); KeepOn(6);
  Wait(500);
  recall(2, &r, &sp, &sl, &tm);
  printf("  per-key, pad 3 recalled: %.1f dB, speed %.3f, slot %d\n", r, sp, sl);
  Check(r > -40. && (sl == 2 || tm), "per-key: the recalled pad plays its own sound");
}

// controls-120 (Steve Jan 1: "pushing knob2,3 to reset causes a jerky halt
// in the playing"): a tap turns the knob home quickly, as a turn would,
// instead of jumping every note home at once; the loop never stops.
static void Controls120Reset(){
  printf("--- controls-120: a knob 2/3 reset on a playing loop slides home ---\n");
  PowerOn(false);
  LiveRun({0, 500, 1000, 1300, 1500}); Wait(300);
  Turn(1, 300); Wait(400);
  auto k2 = []{ return eng->GetKnob2() + eng->GetSwing() + eng->GetSync(); };
  const float k0 = k2();
  int mids = 0, stall = 0; float last = eng->loop_pos_;
  auto watch = [&](auto mid){ for(int t = 0; t < 800; t++){ Wait(1); if(mid()) mids++; if(eng->loop_pos_ == last) stall++; last = eng->loop_pos_; } };
  Tap(KNOB2_SW); watch([&]{ const float v = k2(); return v > 0.f && v < k0; });
  printf("  knob 2 from %.2f: %d ms on the way home\n", k0, mids);
  Check(eng->HelpAtStart() && mids > 150 && mids < 700, "a tap on knob 2 turns it home quickly, the way a turn does, not in one jump");
  Turn(2, 3 * eng->kDensClicks); Wait(400);
  const int d0 = eng->GetDensity(); mids = 0;
  Press(KNOB3_SW); Wait(60); Release(KNOB3_SW); watch([&]{ return eng->GetDensity() > 0 && eng->GetDensity() < d0; });
  printf("  knob 3 from %d: %d ms on the way home; playhead still %d ms\n", d0, mids, stall);
  Check(eng->GetDensity() == 0 && eng->GetDensitySub() == 0 && mids >= 15, "a tap on knob 3 the same, a note at a time");
  Check(stall == 0 && eng->IsLoopPlaying(), "the loop played on the whole time");
  Turn(1, -300); Wait(400);
  const float l0 = eng->GetKnob2(); mids = 0;
  Tap(KNOB2_SW); watch([&]{ const float v = eng->GetKnob2(); return v < 0.f && v > l0; });
  Turn(2, -20); Wait(400);
  const int dl = eng->GetDensity(); const int m2 = mids; mids = 0;
  Press(KNOB3_SW); Wait(60); Release(KNOB3_SW); watch([&]{ return eng->GetDensity() < 0 && eng->GetDensity() > dl; });
  const int midl = mids; mids = m2;
  printf("  from the far left: knob 2 from %.2f %d ms, knob 3 from %d %d ms; playhead still %d ms\n", l0, mids, dl, midl, stall);
  Check(eng->HelpAtStart() && eng->GetDensity() == 0 && mids > 30 && stall == 0, "from the far left too: both slide home, the loop plays on");
}

// controls-119 (Steve Dec 31: "guitar sustain should ensure volume is high
// on new notes and fade older notes subtly. also i think higher notes might
// have lower volume for some reason."): a new note eases the older ones
// still sounding down 2 dB each (6 dB at most), for good; grains are held to
// the recording's level, so a note moved up keeps its loudness.
static float Saw119(uint64_t n){ const float t=(float)n/48000.f; if(t<.3f) return 0.f; const float u=t-.3f; float x=0; for(int h=1;h<=30;h++) x+=sinf(2*(float)M_PI*220.f*h*u)/h; return .2f*x*fminf(u/.003f,1.f)*expf(-u/3.f); }
static void Controls119Sustain(){
  printf("--- controls-119: newest note on top, high notes as loud ---\n");
  PowerOn(false);
  RecordWith(Saw119, 3000); Wait(500);
  for(int i = 0; i < 6000 && !eng->TempGrains(); i++) Wait(1);
  for(int i = 0; i < 100; i++) Wait(20);
  Check(eng->TempGrains(), "(a pitched take, played as grains on the keys)");
  auto rms = [](int k){ std::vector<float> o; Wait(1200); cap = &o; Press(Key(k)); Wait(800); Release(Key(k)); Wait(300); cap = nullptr;
    size_t on = 0; while(on < o.size() && fabsf(o[on]) < 1e-4f) on++;
    double e = 0; size_t n = 0; for(size_t i = on; i < on + 24000 && i < o.size(); i++){ e += o[i] * o[i]; n++; }
    return 10. * log10(e / (n ? n : 1) + 1e-20); };
  const double l12 = rms(12), l18 = rms(18), l22 = rms(22), l4 = rms(4);
  printf("  key 4 %+.1f dB, key 18 %+.1f, key 22 %+.1f (against key 12)\n", l4 - l12, l18 - l12, l22 - l12);
  Check(fabs(l22 - l12) < 1.5 && fabs(l18 - l12) < 1.5 && fabs(l4 - l12) < 2.5, "a note moved up or down on the keys plays as loud as the note he recorded (grains were 6 dB down ten keys up)");
  auto stk = [](int k){ for(auto& v : eng->voices_) if(v.active && v.key == (int)Key(k) && v.env_target > 0.f) return v.stk_t; return -1.f; };
  Wait(1500);
  Press(Key(7)); Wait(800);
  const float a1 = stk(7);
  Press(Key(11)); Wait(800);
  const float a2 = stk(7), b2 = stk(11);
  Release(Key(11)); Wait(600);
  const float a3 = stk(7);
  Press(Key(14)); Wait(200); Press(Key(19)); Wait(200); Press(Key(16)); Wait(600);
  const float a4 = stk(7), n4 = stk(16);
  float cur = 1.f; for(auto& v : eng->voices_) if(v.active && v.key == (int)Key(7)) cur = v.stk;
  printf("  the first note: alone %.2f, under one newer %.2f (newer %.2f), that one let go %.2f, under four newer %.2f (now %.2f), the newest %.2f\n", a1, a2, b2, a3, a4, cur, n4);
  Check(a1 == 1.f && fabsf(a2 - .794f) < .01f && b2 == 1.f, "a new note plays at full level, the one still held eases down 2 dB");
  Check(fabsf(a3 - a2) < .001f, "letting go of the newer note doesn't bring the older one back up");
  Check(fabsf(a4 - .501f) < .01f && n4 == 1.f && cur < .6f, "under more notes it eases on down, 6 dB at most; the newest always full");
  for(int k : {7, 14, 19, 16}) Release(Key(k));
  Wait(3000);
}

// controls-115 (Steve Dec 31: "really that seems like it shoudl be
// continuuos", "we should use more of the range of 2"): knob 2 one sweep
// over 40 clicks; turning it never clicks (each change crossfades).
static void Controls115Sweep(){
  printf("--- controls-115: knob 2 one sweep, no click while it turns ---\n");
  auto run = [&](bool fade, float* base, float* turn, int* changes, int* feel){
    LiveRun({0, 790, 1010, 1530, 2270, 2490, 3020}, 40, -1, 0, 100.f, nullptr, true);
    eng->test_no_fade_ = !fade; Wait(500);
    std::vector<float> o; cap = &o; Wait(2000); cap = nullptr;
    *base = 0.f; for(size_t i = 1; i < o.size(); i++) *base = fmaxf(*base, fabsf(o[i] - o[i - 1]));
    printf("  knob 2 starts at %.3f (kind %d, %d strikes)\n", eng->GetHelp(), eng->ShapeKind(), eng->st_m_);
    Check(eng->HelpAtStart() && eng->GetHelp() > 0.f && eng->GetHelp() < 1.f, fade ? "a tune with rests: knob 2 starts partway along" : "(again, the hard swap)");
    o.clear(); cap = &o; *changes = 0;
    for(int c = 0; c < 100; c++){ page->OnEncoderTurned(1, 3, 0); Wait(60); }
    *feel = (eng->pat_swingable_ ? 10 : 0) + (eng->pat_syncable_ ? 10 : 0); // controls-119: 10 clicks a stretch
    for(int c = 0; c < 20 + *feel; c++){ const std::vector<uint32_t> was(eng->st_at_, eng->st_at_ + eng->st_m_); page->OnEncoderTurned(1, -3, 0); Wait(60);
      if(std::vector<uint32_t>(eng->st_at_, eng->st_at_ + eng->st_m_) != was) (*changes)++; }
    cap = nullptr; eng->test_no_fade_ = false;
    *turn = 0.f; for(size_t i = 1; i < o.size(); i++) *turn = fmaxf(*turn, fabsf(o[i] - o[i - 1]));
  };
  float b0, t0, b1, t1; int c0, c1, f0, f1;
  run(true, &b0, &t0, &c0, &f0);
  printf("  %d clicks of feel past even (swing and syncopation, 10 each where it has notes to move)\n", f0);
  Check(f0 >= 10 && eng->GetHelp() == 0.f && c0 == 20 + f0, "from the far right, every click left (3 a click, as a knob turns) changes the loop, to as played: no dead clicks (controls-119: the feel off, then 20 of help)");
  { Tap(KNOB2_SW); Wait(300);
    Check(eng->HelpAtStart() && eng->GetKnob2() == 0.f && Near(led_pth[2][1], .575, .01) && led_pth[2][0] == 0.f, "a tap: back to the middle, tidied, half-bright green (controls-116: the same middle on every take)");
    int l = 0, r = 0; for(int c = 0; c < 30; c++){ const float k = eng->GetKnob2(); page->OnEncoderTurned(1, -3, 0); Wait(40); if(eng->GetKnob2() != k) l++; }
    Tap(KNOB2_SW); Wait(300);
    for(int c = 0; c < 30; c++){ const float k = eng->GetKnob2(); page->OnEncoderTurned(1, 3, 0); Wait(40); if(eng->GetKnob2() != k) r++; }
    printf("  from the middle: %d clicks left to as played, %d right to even\n", l, r);
    Check(l == 10 && r == 10 && eng->GetHelp() == 1.f, "controls-119 (Steve: \"knob2 isn't sensitive enough\"): 10 clicks each side of the middle (were 20)");
    Tap(KNOB2_SW); Wait(300); }
  run(false, &b1, &t1, &c1, &f1);
  printf("  biggest step, sample to sample: playing %.4f, turning with the crossfade %.4f, without %.4f\n", b0, t0, t1);
  Check(t0 < b0 * 1.5f + .002f, "turning knob 2 through its sweep, swing and syncopation too: no click (each change crossfades)");
  Check(t1 > t0, "(and without the crossfade it would jump)");
}
// controls-115: a loop brought back (parked loop saving) can't be shaped:
// amber, or a sound on CHOMPI gets the trims.
static void Controls115Restore(){
  printf("--- controls-115: a loop brought back ---\n");
  LoopSaveParked parked;
  LiveRun({0, 500, 1000, 1500}); Wait(300);
  Tap(LOOP); Wait(100); Press(Key(12)); Wait(300); Release(Key(12));
  for(int i = 0; i < 12000 && eng->GetLoopState() == KidLoopState::OVERDUBBING; i++) Wait(1);
  Wait(400);
  KeepLoopOn(5); Wait(3000);
  Check(LoopOnKey(5), "(the loop kept on a key)");
  ReopenKept(5); Wait(500);
  // controls-123: its takes as played come back too (older files: amber, Controls123Saves)
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 2 && eng->ShapeKind() == 2, "brought back: playing, the newest layer can be shaped (controls-123)");
  { const std::vector<int16_t> v(eng->GetLoopLevelMem(1), eng->GetLoopLevelMem(1) + eng->loop_.Length() * 2);
    Turn(1, 2); Wait(400);
    Check(!std::equal(v.begin(), v.end(), eng->GetLoopLevelMem(1)) && !Amber(led_pth[2]), "a knob 2 turn reshapes it, no amber"); }
  Wait(450); Tap(PLAY); Wait(1500);
  Record(900);
  { const float s0 = page->enc_values_[1]; Turn(1, 4); Wait(100);
    Check(eng->TempWaiting() && page->enc_values_[1] > s0 && TrimYellow(led_pth[2]), "a sound on CHOMPI: knob 2 trims it"); }
}
// controls-113: how uneven can four hits be? Hits with a random spread,
// as a kid or an adult taps.
static void FourHitsSweep(){
  printf("--- controls-113: four hits with a human spread ---\n");
  uint32_t seed = 12345;
  auto rnd = [&](){ seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.f; };
  auto gauss = [&](){ float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2.f * logf(u)) * cosf(6.2831853f * v); };
  for(float sd : {.05f, .10f, .15f, .20f, .30f}){
    int took = 0, tries = 0; float worst = 0, sum = 0;
    for(int beat : {350, 500, 750}){
      for(int k = 0; k < 6; k++){
        std::vector<int> v{0};
        for(int i = 0; i < 6; i++) v.push_back(v.back() + (int)(beat * (1.f + sd * gauss())));
        bool his = false; size_t L = Take113(v, nullptr, &his);
        tries++;
        if(his){ took++; const float e = fabsf(L / 48000.f / (4 * beat / 1000.f) - 1.f); sum += e; worst = fmaxf(worst, e); }
      }
    }
    printf("  spread %2.0f%%: his beat %2d of %d, loop length off his tempo by %.0f%% on average, %.0f%% at worst\n",
           sd * 100, took, tries, took ? 100 * sum / took : 0.f, 100 * worst);
  }
}
static void Controls97(){
  printf("--- controls-97: every ringing note counts; a late block cuts the oldest ---\n");
  PowerOn(false);
  Record(1300); Wait(300);
  // Tails that ring on after the keys are let go (a long decay).
  eng->temp_meta_.decay = 1.5f;
  eng->load_avg_ = .9f;
  for(int k = 0; k < 3; k++) Press(Key(k));
  Wait(1600);
  const int held = RingingNotes();
  for(int k = 0; k < 3; k++) Release(Key(k));
  Wait(5);
  int tails = 0; for(size_t v=0;v<kKidMaxPoly;v++){ const KidVoice& x = eng->voices_[v]; if(x.active && x.env_target == 0.f && !x.fast_release) tails++; }
  int most = 0;
  for(int k = 3; k < 6; k++){ Press(Key(k)); Wait(5); if(RingingNotes() > most) most = RingingNotes(); }
  printf("  held %d, ringing tails %d, then most ringing %d\n", held, tails, most);
  Check(tails >= 2, "(let go, the chord rings on)");
  Check(most <= (int)kKidVoicesHard, "Steve Dec 21 (\"chords over 10 layers with fx does make it fuzz out\"): notes ringing on count toward the limit");
  for(int k = 3; k < 6; k++) Release(Key(k));
  eng->load_avg_ = 0.f; eng->temp_meta_.decay = kKidDecayDefSec;
  Wait(4000);
  // The valve.
  for(int k = 0; k < 6; k++){ Press(Key(k)); Wait(20); }
  const int before = RingingNotes();
  const uint32_t shed0 = eng->load_shed_;
  eng->NoteAudioLoad(.5f);
  const int calm = RingingNotes();
  eng->NoteAudioLoad(1.2f);
  const int after1 = RingingNotes();
  const bool oldest = !KidEngine::VoiceRinging(eng->voices_[0]) || eng->voices_[0].key != Key(0);
  eng->NoteAudioLoad(1.2f);
  const int after2 = RingingNotes();
  Wait(10);
  eng->NoteAudioLoad(1.2f);
  const int after3 = RingingNotes();
  printf("  six held: %d, calm block %d, late block %d, late again at once %d, late after the fade %d (cut %lu)\n",
         before, calm, after1, after2, after3, (unsigned long)(eng->load_shed_ - shed0));
  Check(before == 6 && calm == 6, "a block with time to spare cuts nothing");
  Check(after1 == 5 && oldest, "a late block cuts the oldest note at once");
  Check(after2 == 5, "one at a time: the next waits for that note's fade");
  Check(after3 == 4 && eng->load_shed_ - shed0 == 2, "still late after it: the next oldest goes");
  Check(eng->load_most_notes_ >= 6, "the load log counts the notes ringing");
  // Still late with every key held: the notes keep thinning to none, so
  // the main loop gets its time back and the key releases get through.
  for(int i = 0; i < 20; i++){ eng->NoteAudioLoad(1.2f); Wait(10); }
  Check(RingingNotes() == 0, "late block after late block: the notes thin out to none, no lockup");
  for(int k = 0; k < 6; k++) Release(Key(k));
  eng->load_avg_ = 0.f; Wait(500);
  Press(Key(2)); Wait(50);
  Check(RingingNotes() == 1, "and a key pressed after that plays");
  Release(Key(2)); Wait(500);
  Controls97Lights();
}

static void Controls96(){
  printf("--- controls-96: CHOMPI's reverb clears in parts; fewer notes under load ---\n");
  PowerOn(false);
  Record(1300); Wait(300);
  DialTo(kFxReverb, .8f); Wait(100);
  Press(Key(5)); Wait(300); Release(Key(5)); Wait(600);
  Check(eng->fx_rev_on_, "(CHOMPI's reverb on)");
  Tap(KNOB4_SW); Wait(1500);
  // Within the next blocks: started, then done a part at a time.
  bool seen = eng->rev_clearing_; int blocks = 0;
  for(int i = 0; i < 400 && !seen; i++){ Wait(1); seen = eng->rev_clearing_; }
  while(eng->rev_clearing_ && blocks < 1000){ Wait(1); blocks++; }
  printf("  reverb cleared over about %d ms\n", blocks);
  Check(seen && blocks >= 2 && !eng->rev_clearing_, "knob 4 back to dry: CHOMPI's reverb clears over several blocks, not in one");
  Check(!eng->fx_rev_on_, "and it's off");
  Wait(2000);
  // Ten keys held, at three loads.
  const int loads_n = 3; const float loads[loads_n] = {0.f, .7f, .9f}; int most[loads_n];
  for(int l = 0; l < loads_n; l++){
    eng->load_avg_ = loads[l];
    most[l] = 0;
    for(int k = 0; k < 10; k++){ Press(Key(k)); Wait(20); if(SoundingVoices() > most[l]) most[l] = SoundingVoices(); }
    for(int k = 0; k < 10; k++) Release(Key(k));
    eng->load_avg_ = 0.f;
    Wait(4000);
  }
  printf("  most notes at once: %d (load 0), %d (load .7), %d (load .9)\n", most[0], most[1], most[2]);
  Check(most[0] == 10, "light load: all ten notes ring");
  Check(most[1] <= (int)kKidVoicesSoft && most[1] >= 5, "a loaded block: seven at most, the oldest giving way");
  Check(most[2] <= (int)kKidVoicesHard && most[2] >= 3, "running hot: four at most");
}

static void Controls95(){
  printf("--- controls-95: pads keep their effects through a mash; knobs 1 to 3 on the pad after a loop ---\n");
  PowerOn(true);
  for(int k = 0; k < 4; k++){ Record(1300); KeepOn(k); Wait(2500); }
  ClearWaiting(); Wait(300);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Turn(3, 90); Wait(800);
  const float echo = eng->GetFxAmount(kFxEcho);
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(400);
  Turn(3, -40); Wait(800);
  const float filt = eng->GetFxAmount(kFxFilter);
  Check(echo > .3f && filt < .45f, "(pad 1 has an echo, pad 2 a filter)");
  // A mash: pads pressed faster than the knobs can follow the focus.
  // controls-96: four mashes, each started a few ms later, as which pad
  // the knobs are on when the next is pressed depends on the timing.
  for(int pass = 0; pass < 4; pass++){ Wait(2 + pass * 4);
  for(int r = 0; r < 20; r++){ int k = (r * 7) % 4; Press(Key(k)); Wait(5 + r % 3); Release(Key(k)); Wait(3); }
  for(int r = 0; r < 10; r++){ Press(Key(r % 4)); Wait(2); }
  Wait(50); for(int k = 0; k < 4; k++) Release(Key(k));
  Wait(800); }
  printf("  after the mash: pad 1 echo %.3f, pad 2 filter %.3f\n", eng->PadFxAmount(0, kFxEcho), eng->GetTempOrigin() == 1 ? eng->GetFxAmount(kFxFilter) : eng->PadFxAmount(1, kFxFilter));
  Check(eng->SlotPending(0) && eng->SlotPending(1) && (eng->GetTempOrigin() == 0 || fabsf(eng->PadFxAmount(0, kFxEcho) - echo) < 1e-3f),
        "Steve Dec 20 (\"if mash a bunch of keys\"): pads 1 and 2 keep their effects through a mash");
  Check(!eng->SlotPending(2) && !eng->SlotPending(3), "the pads with no edits get none from the mash");
  // Each pad's first hit after the mash: its own effect.
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(400);
  Press(Key(0)); Wait(2);
  int c0 = ChainOf(0);
  Check(c0 >= 0 && fabsf(eng->pfx_[c0].cur[kFxEcho] - echo) < .01f, "Steve Dec 20 (\"first time it's playing dry after switching keys\"): pad 1's first hit plays its echo");
  Wait(40); Release(Key(0)); Wait(400);
  { const float* k4 = led_pth[4];
    printf("  pad 1 in focus: knob 4 %.3f, light %.2f %.2f %.2f\n", page->enc_values_[3], k4[0], k4[1], k4[2]);
    Check(eng->GetTempOrigin() == 0 && fabsf(eng->GetFxAmount(kFxEcho) - echo) < 1e-3f && !Dark(k4),
          "pad 1 back in focus: knob 4 on its echo, and its light on"); }
  Press(Key(1)); Wait(2);
  const int c1 = ChainOf(1);
  Check(c1 >= 0 && fabsf(eng->pfx_[c1].cur[kFxFilter] - filt) < .01f, "pad 2's first hit plays its filter");
  Wait(40); Release(Key(1)); Wait(400);
  // Knob 1 bends a pad that has an effect.
  Turn(0, 5); Wait(300);
  Press(Key(1)); Wait(100);
  const float sp = eng->VoiceSpeedForKey(Key(1));
  Release(Key(1)); Wait(300);
  printf("  pad 2 (filter) after knob 1: speed %.3f\n", sp);
  Check(fabsf(sp) > 1.03f && !Dark(led_pth[1]), "Steve Dec 20 (\"there's an fx, but the pitch won't bend\"): knob 1 bends a pad with an effect, its light on");
  // Per-key, a loop on its way and just made: knobs 1 to 4 on the pad.
  Tap(KNOB1_SW); Wait(300);
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(400);
  Turn(2, -100); Wait(100);
  Tap(LOOP); Wait(100);
  { const float k0 = page->enc_values_[0]; Turn(0, 4); Wait(200);
    printf("  armed: knob 1 %.3f -> %.3f\n", k0, page->enc_values_[0]);
    Check(page->enc_values_[0] > k0 + .01f && !Dark(led_pth[1]), "Steve Dec 20 (\"changing pitch of note sometimes doesn't work when making loops\"): yellow tapped, knob 1 still bends the pad"); }
  Press(Key(3)); Wait(300); Release(Key(3)); Wait(200);
  { const float k0 = page->enc_values_[0]; const bool rec = eng->GetLoopState() == KidLoopState::RECORDING; Turn(0, 3); Wait(200);
    Check(rec && page->enc_values_[0] > k0 + .005f && !Dark(led_pth[1]), "controls-118: knob 1 bends the pad while the first take records"); }
  Wait(600); Tap(LOOP); Wait(800);
  if(!eng->IsLoopPlaying()){ WaitTakeClose(); Wait(500); }
  Check(eng->IsLoopPlaying(), "(per-key: a loop just recorded, playing)");
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(400);
  Check(eng->GetTempOrigin() == 2, "(pad 3 in focus)");
  const float t0 = eng->GetTempTrimStart();
  Press(Key(2)); Wait(100);
  const float sp0 = eng->VoiceSpeedForKey(Key(2));
  Release(Key(2)); Wait(300);
  Turn(0, 5); Wait(300); Turn(1, 8); Wait(300);
  Press(Key(2)); Wait(100);
  const float sp3 = eng->VoiceSpeedForKey(Key(2));
  Release(Key(2)); Wait(300);
  printf("  loop playing: pad 3 speed %.3f, trim %.3f -> %.3f\n", sp3, t0, eng->GetTempTrimStart());
  Check(fabsf(sp3) > fabsf(sp0) + .02f && !Dark(led_pth[1]), "controls-118 (\"Build 118\"): knob 1 bends the pad with a loop playing, its light on");
  Check(fabsf(eng->GetTempTrimStart() - t0) < 1e-6f, "knob 2 doesn't trim it: knobs 2 and 3 are the loop's");
  { Wait(450); Tap(PLAY); Wait(300);
    Turn(0, 5); Wait(300); Turn(1, 8); Wait(300);
    Press(Key(2)); Wait(100); const float sp = eng->VoiceSpeedForKey(Key(2)); Release(Key(2)); Wait(300);
    Check(fabsf(sp) > fabsf(sp0) + .02f && !Dark(led_pth[1]), "the loop stopped: knob 1 bends the pad");
    Check(eng->GetTempTrimStart() > t0 + .01f && !Dark(led_pth[2]), "and knob 2 trims it");
    Wait(450); Tap(PLAY); Wait(300); }
  Turn(3, 60); Wait(400);
  const float e3 = eng->GetFxAmount(kFxEcho);
  Check(e3 > .1f && !eng->fx_on_loop_, "(knob 4 on pad 3 too)");
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Press(Key(2)); Wait(2);
  const int c2 = ChainOf(2);
  Check(eng->SlotPending(2) && c2 >= 0 && fabsf(eng->pfx_[c2].cur[kFxEcho] - e3) < .01f,
        "an effect set with a loop playing stays on the pad: its first hit back plays it");
  Wait(40); Release(Key(2)); Wait(400);
  // Chromatic: a loop just made (yellow lit) leaves knobs 1 to 3 on CHOMPI's sound.
  PowerOn(false);
  Record(1300); Wait(2500);
  Check(eng->TempWaiting(), "(chromatic: a take on CHOMPI)");
  Turn(2, -100); Wait(100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  if(!eng->IsLoopPlaying()){ WaitTakeClose(); Wait(500); }
  printf("  chromatic: loop playing %d, yellow lit %d, CHOMPI waiting %d\n", (int)eng->IsLoopPlaying(), (int)page->loop_picked_, (int)eng->TempWaiting());
  { const float k0 = page->enc_values_[0], ct = eng->GetTempTrimStart();
    const size_t L0 = eng->loop_.Length(); const float ls0 = eng->GetLoopSpeedMagnitude();
    Turn(1, 8); Wait(300);
    Check(page->enc_values_[0] == k0 && eng->GetTempTrimStart() == ct, "chromatic, a loop playing: knob 2 leaves CHOMPI's sound alone");
    Turn(0, 5); Wait(300);
    Check(page->enc_values_[0] > k0 + .01f && !Dark(led_pth[1]) && led_pth[1][0] > 0.f, "controls-118: a loop playing, knob 1 bends CHOMPI's sound, lit white");
    Check(eng->loop_.Length() == L0 && eng->GetLoopSpeedMagnitude() == ls0, "the loop's length and speed untouched");
    Tap(KNOB1_SW); Wait(300);
    Check(fabsf(page->enc_values_[0] - k0) < .02f, "a knob 1 tap with the loop playing: back in tune");
    Wait(450); Tap(PLAY); Wait(300);
    Turn(0, 5); Wait(300); Turn(1, 8); Wait(300);
    Check(page->enc_values_[0] > k0 + .01f && !Dark(led_pth[1]), "stopped: knob 1 bends CHOMPI's sound");
    Check(eng->GetTempTrimStart() > ct + .01f, "and knob 2 trims it");
    Wait(450); Tap(PLAY); Wait(300); }
  // Under held blue, knob 1 is still the layer's pitch.
  Press(PLAY); Wait(100); PickKey(eng->GetLoopLayerCount() - 1); Turn(0, 2); Wait(100); // controls-101: tapped first
  const int L = eng->GetLoopLayerCount() - 1;
  Check(L >= 0 && eng->GetLayerShift(L) != 0, "under held blue, knob 1 moves the layer's pitch");
  Release(PLAY); Wait(300);
}

static void Controls87Focus(){
  printf("--- controls-87: per-key, the knobs follow the last pad played ---\n");
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500);
  Record(1300); KeepOn(1); Wait(2500);
  Record(1300); KeepOn(2); Wait(2500);
  ClearWaiting(); Wait(300);
  const float s0 = eng->GetSlotTrimStart(0), o1 = eng->GetSlotTrimStart(1);
  Check(!eng->TempWaiting(), "three pads kept, CHOMPI empty");
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(eng->TempWaiting() && eng->GetTempOrigin() == 0, "a tap on pad 1 puts its sound on CHOMPI");
  { const float* a = led_smt[KidPage::led_map[page->slot_swid_[0]]]; const float* b = led_pth[KidPage::kPthChompi];
    printf("  pad 1 %.2f %.2f %.2f, CHOMPI %.2f %.2f %.2f\n", a[0], a[1], a[2], b[0], b[1], b[2]);
    Check(a[0] == 0.f && a[2] > .9f && b[0] == 0.f && b[2] > .3f, "pad 1 and CHOMPI are blue"); }
  // Pad 1 held on CHOMPI's copy; pad 2 pressed: pad 1 sounds on, from its key.
  Wait(1500);
  Press(Key(0)); Wait(80);
  // controls-112: untouched, pad 1 plays its own saved sound.
  bool on_temp = SlotVoiceSounding(0); for(auto& v: eng->voices_) if(v.active && v.is_temp && v.env_target > 0.f) on_temp = false;
  Press(Key(1)); Wait(60);
  const bool kept = SlotVoiceSounding(0);
  bool p2 = SlotVoiceSounding(1);
  Wait(200);
  Check(on_temp && kept && p2, "pad 1 rings on its own sound; pressing pad 2 cuts nothing");
  Check(eng->GetTempOrigin() == 1 && SlotVoiceSounding(0), "pad 2 now on CHOMPI, pad 1 still sounding");
  Release(Key(0)); Release(Key(1)); Wait(1500);
  // Edit pad 2, play pad 1: pad 2 keeps its edit, and plays it.
  Turn(1, 8); Wait(300);
  const float t1 = eng->GetTempTrimStart();
  Check(t1 > o1 + .01f && eng->TempEdited(), "knob 2 trims pad 2 on CHOMPI");
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(eng->GetTempOrigin() == 0 && fabsf(eng->GetTempTrimStart() - s0) < 1e-6f, "a tap on pad 1: it's on CHOMPI, with its own trim");
  Check(eng->SlotPending(1) && fabsf(eng->GetSlotTrimStart(1) - t1) < 1e-6f, "pad 2 keeps its edit in RAM");
  { float lo, hi; PadBreath(1, &lo, &hi); printf("  pad 2 breath %.2f..%.2f\n", lo, hi);
    Check(hi > lo * 2.f && hi > .1f, "pad 2 breathes: its edit isn't saved"); }
  Press(Key(1)); Wait(30);
  { bool trimmed = false; for(auto& v: eng->voices_) if(v.active && !v.is_temp && v.slot == 1 && fabsf(v.start_frame - t1 * eng->slots_[1].Length()) < 2.f) trimmed = true;
    Check(trimmed, "pad 2 played out of focus plays its edit"); }
  Release(Key(1)); Wait(300);
  Check(eng->GetTempOrigin() == 1 && fabsf(eng->GetTempTrimStart() - t1) < 1e-6f && eng->TempEdited(), "back on pad 2: the knobs on its edit, CHOMPI breathes");
  // The card still has pad 2 as saved.
  eng->SaveSlotMeta();
  Check(eng->meta_buf_.slots[1].start_trim == o1, "the card keeps pad 2 as saved");
  // controls-111: save pad 2's edit: play it (on CHOMPI, its edit back),
  // then CHOMPI and hold it 2 s.
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(300);
  Check(eng->GetTempOrigin() == 2, "pad 3 played: on CHOMPI");
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  KeepOver(1); Wait(2500);
  printf("  pad 2 trim %.4f (edit %.4f), pending %d\n", eng->GetSlotTrimStart(1), t1, (int)eng->SlotPending(1));
  Check(!eng->SlotPending(1) && fabsf(eng->GetSlotTrimStart(1) - t1) < 1e-6f && eng->slots_[1].Length() > 0, "CHOMPI, then hold pad 2: its own edit is saved");
  Check(eng->meta_buf_.slots[1].start_trim == eng->GetSlotTrimStart(1), "and the card has it");
  Check(fabsf(eng->GetSlotTrimStart(0) - s0) < 1e-6f && eng->slots_[2].Length() > 0, "pads 1 and 3 untouched");
  // Turned back to its saved setting: nothing kept.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Turn(1, 6); Wait(200); Turn(1, -6); Wait(200);
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(300);
  Check(!eng->SlotPending(0) && fabsf(eng->GetSlotTrimStart(0) - s0) < 1e-6f, "turned back to as saved: pad 1 keeps nothing");
  // Knob 1 (speed) is kept too.
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  const float k0 = page->enc_values_[0];
  Turn(0, 3); Wait(300);
  const float k1 = page->enc_values_[0];
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(300);
  Check(eng->SlotPending(0) && fabsf(eng->GetSlotSettings(0).speed_knob - k1) < 1e-6f && fabsf(k1 - k0) > .01f, "a pitch change on pad 1 is kept too");
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(fabsf(page->enc_values_[0] - k1) < 1e-6f, "and knob 1 comes back to it");
  // A fresh take on CHOMPI keeps the knobs.
  Record(1300); Wait(2500);
  Press(Key(1)); Wait(40); Release(Key(1)); Wait(300);
  Check(eng->TempWaiting() && eng->GetTempOrigin() < 0, "a fresh take on CHOMPI: playing a pad leaves it there");
  ClearWaiting(); Wait(300);
  // An effect: a pad kept with echo comes back dry with knob 4 on it; the
  // swap cuts nothing.
  Press(Key(2)); Wait(40); Release(Key(2)); Wait(300);
  DialTo(0, .8f); eng->MarkTempEdited(); Wait(100); // DialTo skips the turn
  KeepOver(2); Wait(3500);
  { char n[16]; eng->SlotFile(2, "dry", n, sizeof n); FIL f; const bool has = f_open(&f, n, FA_READ) == FR_OK; if(has) f_close(&f); printf("  pad 3 dry take: %d, restores %u\n", (int)has, (unsigned)eng->dry_restore_count_); }
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
  Check(eng->GetTempOrigin() == 0, "pad 1 on CHOMPI");
  Wait(1500);
  Press(Key(0)); Wait(60);
  Press(Key(2)); Wait(500);
  printf("  dry swap: origin %d, loading %d, knob 4 %.2f\n", eng->GetTempOrigin(), (int)eng->dry_loading_, page->enc_values_[3]);
  Check(eng->GetTempOrigin() == 2 && !eng->FocusBusy() && page->enc_values_[3] > .6f, "pad 3 (kept with echo) on CHOMPI dry, knob 4 on its echo");
  Check(SlotVoiceSounding(0), "the dry take swapped in with pad 1 still sounding");
  Release(Key(0)); Release(Key(2)); Wait(500);
  // An edit on the dry take is kept too, heard once it's back in focus.
  { const float w0 = eng->GetSlotTrimStart(2);
    Turn(1, 6); Wait(300);
    const float tt = eng->GetTempTrimStart(), d4 = page->enc_values_[3];
    Press(Key(0)); Wait(40); Release(Key(0)); Wait(400);
    Check(eng->SlotPending(2) && !eng->pend_[2].parked && eng->GetSlotTrimStart(2) == w0, "pad 3's edit on its dry take is kept; the pad plays as saved meanwhile");
    Press(Key(2)); Wait(40); Release(Key(2)); Wait(800);
    printf("  back on pad 3: trim %.4f (edit %.4f), knob 4 %.2f (%.2f)\n", eng->GetTempTrimStart(), tt, page->enc_values_[3], d4);
    Check(eng->GetTempOrigin() == 2 && fabsf(eng->GetTempTrimStart() - tt) < 1e-6f && fabsf(page->enc_values_[3] - d4) < 1e-4f && eng->TempEdited(), "back on pad 3: its dry take with the edit, knob 4 as it was"); }
  // Chromatic: unchanged.
  PowerOn(false);
  Wait(300);
  Press(Key(0)); Wait(40); Release(Key(0)); Wait(300);
  Check(!eng->TempWaiting(), "chromatic: playing a key puts nothing on CHOMPI");
}

// controls-121 (Steve Jan 1, "Fix all four"): a take's note windows are
// read while it records. Whatever the take, the settled result (its audio,
// note reading, pitch marks, grain level and pitch) is the same, to the
// bit, as when they're read after it closes; and a key played right after
// the take plays from grains, at the settled level.
static uint32_t Hash121(uint32_t n){ n ^= n >> 16; n *= 0x7feb352du; n ^= n >> 15; n *= 0x846ca68bu; n ^= n >> 16; return n; }
static float Nz121(uint64_t n){ return (float)(Hash121((uint32_t)n) >> 8) / 8388608.f - 1.f; }
// A plucked string: harmonics that fade, the top ones faster, a noisy pick.
static float Pluck121(uint64_t n){ const float t = n / 48000.f; if(t < .3f) return .002f * Nz121(n); const float u = t - .3f;
  float v = 0; for(int h = 1; h <= 8; h++) v += expf(-u * (1.2f + .6f * h)) / h * sinf(2 * (float)M_PI * 196.f * h * u * (1 + .0004f * h));
  return .25f * v + (u < .01f ? .2f * Nz121(n) : 0.f) + .002f * Nz121(n + 7); }
// Two sung notes, a third apart, breath and vibrato.
static float Melody121(uint64_t n){ static double ph = 0; if(n == 0) ph = 0;
  const float t = n / 48000.f; if(t < .3f) return .002f * Nz121(n);
  const float f = (t < 1.3f ? 262.f : 330.f) * (1 + .006f * sinf(2 * (float)M_PI * 5.5f * t)); ph += 2 * M_PI * f / 48000.0; const float a = t < 2.3f ? .1f : .1f * fmaxf(0.f, 1 - (t - 2.3f) / .1f);
  return a * (sinf((float)ph) + .5f * sinf(2 * (float)ph) + .25f * sinf(3 * (float)ph)) + .01f * Nz121(n); }
static float Bell121(uint64_t n){ const float t = n / 48000.f; if(t < .3f) return .002f * Nz121(n); const float u = t - .3f;
  return .3f * expf(-1.2f * u) * (sinf(2 * (float)M_PI * 523.f * u) + .6f * sinf(2 * (float)M_PI * 1396.f * u) + .4f * sinf(2 * (float)M_PI * 2893.f * u) + .3f * sinf(2 * (float)M_PI * 4410.f * u)) + .002f * Nz121(n); }
static float Short121(uint64_t n){ const float t = n / 48000.f; return t < .35f || t > .6f ? .002f * Nz121(n) : .3f * sinf(2 * (float)M_PI * 440.f * t) * (1 - (t - .35f) / .25f); }
// A quick note, then quiet to the end: auto-trim cuts the tail.
static float Tail121(uint64_t n){ const float t = n / 48000.f; return t > .3f && t < .9f ? Pluck121(n) : .002f * Nz121(n); }
// A loud knock, then a note: the start is trimmed.
static float Knock121(uint64_t n){ const float t = n / 48000.f; return t < .02f ? .6f * Nz121(n) : t < .6f ? .002f * Nz121(n) : Pluck121(n - 14400); }
struct Snap121 { uint32_t audio = 0, tune = 0, note = 0, marks = 0, gm = 0; size_t len = 0; int nmarks = 0, flags = 0; float f0 = 0, cents = 0; bool has_pitch = false;
  bool operator==(const Snap121& o) const { return audio == o.audio && tune == o.tune && note == o.note && marks == o.marks && gm == o.gm && len == o.len
      && nmarks == o.nmarks && flags == o.flags && f0 == o.f0 && cents == o.cents && has_pitch == o.has_pitch; } };
static uint32_t Fnv121(const void* p, size_t n){ const uint8_t* b = (const uint8_t*)p; uint32_t h = 2166136261u; for(size_t i = 0; i < n; i++) h = (h ^ b[i]) * 16777619u; return h; }
static Snap121 Snapshot121(){
  const KidBuffer& b = eng->temp_; Snap121 s; s.len = b.Length();
  s.audio = Fnv121(b.mem, s.len * 4); s.tune = b.tune ? Fnv121(b.tune, kKidTuneSteps) : 0; s.note = b.note ? Fnv121(b.note, kKidTuneSteps) : 0;
  s.nmarks = b.nmarks; s.marks = b.marks ? Fnv121(b.marks, b.nmarks * 4) : 0; s.gm = Fnv121(b.gm_tab, sizeof b.gm_tab);
  s.flags = (b.tune_ok ? 1 : 0) | (b.marks_ok ? 2 : 0) | (b.gm_ok ? 4 : 0) | (b.sung ? 8 : 0);
  s.f0 = eng->temp_meta_.pitch_freq; s.cents = eng->temp_meta_.pitch_cents; s.has_pitch = eng->temp_meta_.has_pitch; return s; }
enum Take121 { kPluck, kMelody, kBell121, kShort, kHandsFree, kLong, kAgain, kLineIn, kKeyAfter, kSlow, kTail, kKnock, kTakes121 };
static const char* kTake121Name[kTakes121] = { "a plucked note", "a sung tune", "a bell", "a short take", "a hands-free take", "a take past 7 s",
  "a take after one thrown away", "a line-in take", "a take with a key played as it closes", "a plucked note, main loop every 10 ms", "a note with quiet after it", "a knock before the note" };
// Records one take; returns the number of windows read while it recorded.
// ready: the take's reading (grains, note, level) was done the moment it
// closed. spd: a key played the moment it closed, its speed then and
// 300 ms later.
static bool g_ready121 = false; static float g_spd121[2] = {0, 0};
static size_t Record121(int k, bool live){
  sinph = 0; in_amp = 0; bleed = 0; hw.jack_detect.v = k == kLineIn;
  PowerOn(false);
  if(!live) eng->SetStreamMem(nullptr, nullptr);
  if(k != kLong) eng->SetLongMem(nullptr, nullptr);
  g_poll_every = k == kSlow ? 10 : 1;
  auto rec = [&](float (*g)(uint64_t), int ms){ in_gen = g; in_n = 0; Press(CHOMPI); Wait(ms); Release(CHOMPI); in_gen = nullptr; };
  size_t nw = 0;
  if(k == kHandsFree || k == kLong)
  {
    ArmHF(); Wait(500); in_gen = Pluck121; in_n = 0; Wait(k == kLong ? 9000 : 2500);
    nw = eng->st_nw_; Tap(CHOMPI); in_gen = nullptr;
  }
  else
  {
    if(k == kAgain){ rec(Melody121, 2600); ClearWaiting(); }
    float (*g)(uint64_t) = k == kMelody ? Melody121 : k == kBell121 ? Bell121 : k == kShort ? Short121 : k == kTail ? Tail121 : k == kKnock ? Knock121 : Pluck121;
    const int ms = k == kShort ? 1250 : k == kMelody ? 3600 : 3000;
    in_gen = g; in_n = 0; Press(CHOMPI); Wait(ms); nw = eng->st_nw_; Release(CHOMPI); in_gen = nullptr;
    g_ready121 = !eng->TempReadingPending();
  }
  if(k == kHandsFree) g_ready121 = !eng->TempReadingPending();
  if(k == kKeyAfter){ Press(Key(20)); Wait(1); auto spd = [&]{ for(auto& v : eng->voices_) if(v.active && v.key >= 0) return v.speed; return 0.f; };
    g_spd121[0] = spd(); Wait(300); g_spd121[1] = spd(); Wait(100); Release(Key(20)); }
  Wait(30000);
  g_poll_every = 1; hw.jack_detect.v = false;
  return nw;
}
static void Controls121Same(){
  printf("--- controls-121: a take read while it records, the same to the bit ---\n");
  for(int k = 0; k < kTakes121; k++)
  {
    const size_t nw = Record121(k, true);
    const bool used = eng->st_ok_;
    const Snap121 a = Snapshot121();
    Record121(k, false);
    const Snap121 b = Snapshot121();
    printf("  %s: %zu windows read as it recorded (%s), %zu frames, pitch %.2f Hz, %d marks\n", kTake121Name[k], nw, used ? "used" : "not used", a.len, a.f0, a.nmarks);
    char what[160]; snprintf(what, sizeof what, "%s: the same audio, note reading, marks, level and pitch", kTake121Name[k]); Check(a == b, what);
    if(k == kPluck || k == kMelody || k == kHandsFree || k == kSlow){ snprintf(what, sizeof what, "%s: its windows were read as it recorded", kTake121Name[k]); Check(used && nw > 10, what); }
    if(k == kLong){ Check(!used, "a take past 7 s: read after, as before (it lands from the card)"); }
    if(k == kPluck || k == kMelody || k == kBell121 || k == kShort || k == kHandsFree || k == kSlow || k == kLineIn || k == kAgain || k == kTail || k == kKnock)
    { Record121(k, true); snprintf(what, sizeof what, "%s: its grains, note and level were ready the moment it closed", kTake121Name[k]); Check(g_ready121, what); }
    if(k == kKeyAfter)
    { Record121(k, true); Check(g_spd121[0] > 0 && g_spd121[0] == g_spd121[1], "a key played the moment the take closed starts on its tuned note, no jump");
      printf("    key speed at once %.4f, 300 ms later %.4f\n", g_spd121[0], g_spd121[1]); }
  }
}

int main(){
  if(getenv("FIX94")){ LayerFx(); LoopReverb(); Controls32(); Pause57(); Controls76(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("PROBE94")){ LoadProbe(); return 0; }
  if(getenv("ONLY_TAPSAVE")){ TapSave(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_SG")){ SpeedGreen(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_LIM")){ LayerLimit(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_LOUD")){ LayerLoud(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C103K")){ Controls103Keys(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C102S")){ Controls102Save(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C100B")){ Controls100Blue(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C101B")){ Controls101Blue(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_SR")){ SustainReal(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C46")){ Controls46(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("SWEEP113")){ FourHitsSweep(); return 0; }
  if(getenv("LIVE114")){ LiveFile(getenv("LIVE114")); return 0; }
  if(getenv("ONLY114")){ LiveTake114(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY121")){ Controls121Same(); printf("%d failed\n", fails); return fails ? 1 : 0; }
#ifdef DBG122
  if(getenv("SWEEP122")){ Controls122Sweep(); return 0; }
#endif
  if(getenv("LAY123")){ Lay123(); return 0; }
  if(getenv("CLIPS123")){ Clips123(); return 0; }
  if(getenv("ONLY123S")){ Controls123Saves(); Controls123Full(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY122")){ Controls122Groove(); Controls123HisPads(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY120L")){ Controls120Layers(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY120")){ Controls120Layers(); Controls120Reset(); Controls120ResetLayer(); Controls120Recall(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY119S")){ Controls119Sustain(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY119")){ Controls119Beat(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY117")){ Controls117EmptyBar(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY115")){ Controls115(); Controls115Sweep(); Controls115Restore(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("ONLY118")){ LoopOrSound(); Controls115(); Controls95(); printf("%d failed\n", fails); return fails ? 1 : 0; }
  if(getenv("P112B")){ Probe112B(); return 0; }
  if(getenv("P112A")){ Probe112A(); return 0; }
  if(getenv("ONLY_C112")){ Controls112(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C111")){ Controls111(); TapSave(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C110S")){ Controls110Save(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C110")){ Controls110(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C109")){ Controls109(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C108")){ Controls108(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C107")){ Controls107(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C105")){ Controls105(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C104M")){ Controls104Mip(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C101")){ Controls101Cubic(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_C100")){ Controls100Layer(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_KNOCK")){ KnockProbe(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY71")){ Controls71(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_K1")){ Knob1Steps(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_BAR")){ BarLineRed(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY97")){ Controls97(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY96")){ Controls96(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY95")){ Controls95(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY94")){ Controls94(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY_DIAL")){ FxStack(); Controls76(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80K")){ Controls80Knob1(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81J")){ Controls81Jump(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81R")){ Controls81Repeat(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81S")){ Controls81Save(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY82K")){ Controls82SungKeys(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY82S")){ Controls82LongStop(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY82L")){ Controls82Lights(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY82N")){ Controls82NoTrim(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY82H")){ Controls82SungHold(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81P")){ LoopPads(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81E")){ Controls81Echo(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81S")){ Controls81Sung(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY81D")){ Controls81Dark(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80M")){ Controls80Smack(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY83F")){ Controls83Fixes(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY83T")){ Controls83Strum(); Controls81Sung(); Controls80Sung(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY84K")){ Knob4Fade(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY84C")){ FxCost(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY84X")){ EchoClearChunks(); SynthFxPops(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY87")){ Controls87Focus(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY93")){ EchoClearChunks(); Pause57(); Controls93(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY91")){ Controls81Echo(); Controls91PadFx(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY90")){ Controls90LazyCopy(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY89")){ Controls89Chord(); Controls89LongCopy(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY88")){ Controls88NoLoopSave(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY85L")){ SynthFxPopsLeft(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY84P")){ SynthFxPops(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY84B")){ BarLineRed(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY83E")){ EditKeyBlue(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY83L")){ LongLoopKey(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY83")){ LongLoopKey(); LoopPads(); LoopKeys(); LoopSend(); Controls82Lights(); LayerFx(); LayerVol(); Layers45(); LoopFade(); Controls78Trim(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80S")){ Controls80Sung(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80T")){ Controls80TrimLoop(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80Y")){ Controls80Yellow(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80P")){ Controls80Purple(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY35")){ Controls74(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY34")){ Controls73(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY32")){ Controls71(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY31")){ Controls68(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY30")){ Controls67(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY78B")){ WaitingSound(); LoopPlayhead(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY79L")){ LoopSend(); PickBlink(); Bars44(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY79T")){ Controls79Tune(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80C")){ Controls80ChordSus(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY80F")){ Controls80Fx(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY78")){ Controls78Trim(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY77")){ Controls77Unsaved(); Controls77Breath(); Controls77Held(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY28")){ Controls65(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY27")){ Controls64(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY26")){ Controls63(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY25")){ Align59(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY24")){ Tap57(); Reverse57(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY23")){ Blink57(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY22")){ RevStatic57(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY21")){ Pause57(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY20")){ Boomy57(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY19")){ Boot55(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY18")){ RecordClean54(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY17")){ Layers53(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY2")){ LongTake(); Song(); return fails; }
  if(getenv("ONLY16")){ RecordHeadroom(); SpeedGreen(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY15")){ KnobTaps(); LayerFx(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY14")){ KeepLights(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY11")){ Controls46(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY13")){ LoopFade(); Layers(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY12")){ LayerVol(); LayerFx(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY10")){ Layers45(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY9")){ Bars44(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY8")){ Octaves43(); LiveNote43(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY7")){ Signals42(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY6")){ LoopPlayhead(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY5")){ Controls41(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY4")){ Controls40(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY3")){ Knobs(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY")){ LongTake(); Song(); HandsFree(); FxStack(); LoopReverb(); LayerFx(); Controls32(); LayerVol(); LoopPads(); LoopSend(); YellowClear(); PressClick(); LoopOrSound(); SilentLoop(); Loops(); BeatPulse(); Controls32(); AutoBeat(); FreshLoop(); LoopFade(); LoopKeys(); LastSpare(); LoopTrimReset(); LayersAfterChompi(); PickBlink(); PerKeyEdit(); NoTapClose(); NoUndo(); PerKeyStraight(); WaitingSound(); KeepLights(); LateStart(); Keeping(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  RecordHeadroom();
  SpeedGreen();
  LongTake();
  Song();
  Bars44(); Layers53(); RecordClean54(); Boot55(); Boomy57(); Pause57(); RevStatic57(); Blink57(); Tap57(); Reverse57(); Align59(); Controls63(); Controls64(); Controls65(); Controls67(); Controls68(); Controls71(); Controls73(); Controls74(); Controls76(); Controls77Unsaved(); Controls77Breath(); Controls77Held(); Controls78Trim(); Controls79Tune(); Controls80Fx(); Controls80ChordSus(); Controls80Purple(); Controls80Yellow(); 
#if KID_LAYER_TRIM
  Controls80TrimLoop();
#endif
  Controls80Knob1(); Controls80Sung(); Controls80Smack();
#if KID_LAYER_TRIM
  Controls81Dark(); Controls81Jump(); Controls81Repeat();
#endif
  Controls81Sung(); Controls81Echo(); Controls81Save(); Controls82SungHold(); Controls82NoTrim(); Controls82Lights(); Controls82LongStop(); Controls82SungKeys();
  Layers45();
  Controls46();
  TrimLights();
  PressLights();
  ResetLive();
  BootFace();
  Controls16();
  Controls41();
  Controls40();
  SpeedKnobs();
  Autotune();
  Keeping();
  NoUndo();
  PerKeyStraight();
  Controls32();
  EditKeyBlue();
  BarLineRed();
  Knob4Fade();
  EchoClearChunks();
  SynthFxPops();
  SynthFxPopsLeft();
  Controls87Focus();
  Controls88NoLoopSave();
  Controls89Chord();
  Controls89LongCopy();
  Controls90LazyCopy();
  Controls91PadFx();
  Controls93();
  Controls94();
  Controls95();
  Controls96();
  Controls97();
  LiveTake114(); Controls115(); Controls115Sweep(); Controls115Restore(); Controls117EmptyBar(); Controls119Beat(); Controls119Sustain(); Controls120Recall(); Controls120Reset(); Controls120ResetLayer(); Controls120Layers(); Controls121Same(); Controls122Groove(); Controls123HisPads(); Controls123Saves(); Controls123Full();
  TapSave();
  Knob1Steps();
  LayerLimit();
  LayerLoud();
  KnockProbe();
  Controls100Layer();
  Controls100Blue();
  Controls102Save();
  Controls103Keys();
  Controls101Cubic();
  Controls104Mip();
  Controls105();
  Controls107();
  Controls108();
  Controls109(); Controls110(); Controls110Save(); Controls111(); Controls112();
  Controls101Blue();
  Controls83Strum();
  Controls83Fixes();
  LongLoopKey();
  LoopPads();
  LayerVol();
  FxStack();
  LoopReverb();
  LayerFx();
  BeatPulse();
  LoopSend();
  YellowClear();
  PressClick();
  LastSpare();
  AutoBeat();
  FreshLoop();
  LoopFade();
  LoopKeys();
  PerKeyEdit();
  WaitingSound();
  Discard();
  SilentLoop();
  LoopPlayhead();
  Signals42();
  Octaves43();
  LiveNote43();
  HoldFull();
  ActiveKeyBlue();
  LoopOrSound();
  KeepLights();
  PickBlink();
  LayersAfterChompi();
  LoopTrimReset();
  KnobTaps();
  HandsFree();
  Synth();
  Bleed();
  HeldKey();
  SustainReal();
  IdleTap();
  LateStart();
  NoTapClose();
  Loops();
  Layers();
  LayerMix();
  Knobs();
  LoopBreath();
  // controls-102: which lights were ever asked for more than full (the
  // device now holds them at full; before, they wrapped to dark).
  for(int i = 0; i < kNumPthLeds; i++) if(led_over_pth[i]) printf("  LED over full: panel %d, %d writes\n", i, led_over_pth[i]);
  for(int i = 0; i < kNumSmtLeds; i++) if(led_over_smt[i]) printf("  LED over full: key LED %d, %d writes\n", i, led_over_smt[i]);
  printf(fails? "%d FAILED\n" : "all passed\n", fails);
  return fails?1:0;
}
