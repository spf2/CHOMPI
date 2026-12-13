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
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopBuffers*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), pre(kKidSlotFrames*2);
static std::vector<int16_t> lring(kKidLongRingFrames*2), lscratch(4096*2); // controls-38
static std::vector<int16_t> livering(kKidLiveRingFrames); // controls-43
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0, out_peak=0, line_peak=0, bleed=0; // bleed: speaker into the mic
static KidEngine* eng=nullptr;
static KidPage* page=nullptr;
static Hardware hw;
static FATFS fs;
static BYTE mkfs_work[4096];
static int fails=0;
static uint32_t last_draw=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
static float (*in_gen)(uint64_t n)=nullptr; // a test's own mic signal (else the 220 Hz sine)
static uint64_t in_n=0;
static std::vector<float>* cap=nullptr; // a test's capture of the speaker output
static void Audio(){
  for(int b=0;b<2;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float s=in_gen?in_gen(in_n++):in_amp*sinf(sinph); const float spk=bleed*outb[0][i]; for(int c=0;c<4;c++) inb[c][i]=s; inb[0][i]+=spk; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng->Prepare(); eng->Process(in,out,BS);
    for(size_t i=0;i<BS;i++){ out_peak=fmaxf(out_peak,fabsf(outb[0][i])); line_peak=fmaxf(line_peak,fabsf(outb[2][i])); if(cap) cap->push_back(outb[0][i]); }
  }
}
static void Ms(){
  daisy::System::Now() += 1;
  Audio();
  const uint32_t now = daisy::System::GetNow();
  if(now - last_draw > 16){ static daisy::UiCanvasDescriptor c; page->Draw(c); last_draw = now; }
  eng->PollSlotLoad(); eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim(); eng->PollBeatStrength();
  eng->PollPitchBackfill(); eng->PollSustain(); eng->PollStreams(); eng->PollSaveMeta();
}
static void Wait(int ms){ for(int i=0;i<ms;i++) Ms(); }
static const uint16_t CHOMPI = (uint16_t)Hardware::SwId::KEY_26;
static const uint16_t PLAY = (uint16_t)Hardware::SwId::KEY_27;
static const uint16_t LOOP = (uint16_t)Hardware::SwId::KEY_28;
static const uint16_t KNOB2_SW = (uint16_t)Hardware::SwId::ENC_1_SW;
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
static void Tap(uint16_t id){ Press(id); Wait(60); Release(id); Wait(60); }
static bool Dark(const float* c){ return c[0] + c[1] + c[2] == 0.f; }
static bool White(const float* c){ return c[0] > .5f && c[1] > .5f && c[2] > .5f; }
// controls-42: amber = your mistake, red alone = recording or a fault.
static bool Amber(const float* c){ return c[0] > .9f && c[1] > .3f && c[1] < .6f && c[2] == 0.f; }
static bool RedOnly(const float* c){ return c[0] > .5f && c[1] == 0.f && c[2] == 0.f; }
static void Hold(uint16_t id, int ms){ Press(id); Wait(ms); Release(id); Wait(60); }
static void Spin(int knob, int steps, int ms){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(ms); } }
// Hold yellow, tap the white key of layer i (controls-23), let go.
static uint16_t LayerKey(int i){ return (uint16_t)page->white_swid_[i]; }
static void MuteKey(int i){ Press(LayerKey(i)); Wait(700); Release(LayerKey(i)); Wait(30); } // controls-45: a long press mutes
static void ToggleLayers(std::initializer_list<int> ls){ Press(PLAY); Wait(100); for(int i: ls) MuteKey(i); Release(PLAY); Wait(60); }
static void MuteAll(){ Press(PLAY); Wait(100); for(int i=0;i<eng->GetLoopLayerCount();i++) if(eng->GetLoopLayerOn(i)) MuteKey(i); Release(PLAY); Wait(60); }
static void Turn(int knob, int steps){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(30); } }
// Option B: CHOMPI, then hold a key 1 s keeps the waiting sound there.
static void Send(){ Wait(450); Tap(CHOMPI); } // controls-41: one tap, then a dark key saves / a lit key held 2 s takes it
static void ArmHF(){ Tap(CHOMPI); Tap(CHOMPI); Tap(CHOMPI); } // three taps: hands-free (controls-33)
static void KeepOn(int slot){ Send(); Tap(Key(slot)); Wait(700); } // a dark key takes it at once
static void KeepOver(int slot){ Send(); Hold(Key(slot), 2200); } // over a lit key: 2 s
// controls-41 (Dec 8): CHOMPI, then yellow, sends the loop out (a dark key
// takes it at once, a lit one after a 2 s hold). The wait first keeps an
// earlier tap from counting as a double tap.
static void SendLoop(){ Wait(450); Tap(CHOMPI); Tap(LOOP); }
static void KeepLoopOn(int slot){ SendLoop(); Tap(Key(slot)); Wait(700); }
static void KeepLoopOver(int slot){ SendLoop(); Hold(Key(slot), 2200); }
static void Record(int ms){ in_amp=.3f; Hold(CHOMPI, ms); in_amp=0; Wait(300); }
// controls-41: two CHOMPI taps empty it (after the third tap's window).
static void ClearWaiting(){ Wait(450); Tap(CHOMPI); Tap(CHOMPI); Wait(450); }
static void PowerOn(bool perkey){
  memset(g_card.data(), 0, g_card.size());
  f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work);
  f_mount(nullptr, "", 0);
  f_mount(&fs, "", 1);
  delete page; delete eng; eng = new KidEngine(); page = new KidPage();
  hw.toggle = perkey;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev);
  eng->SetLongMem(lring.data(), lscratch.data()); eng->SetLiveMem(livering.data());
  eng->BeginSlotLoad();
  Wait(11000);
}
// Power off and on again, keeping the card (controls-38).
static void Reboot(bool perkey){
  f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
  delete page; delete eng; eng = new KidEngine(); page = new KidPage();
  hw.toggle = perkey;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev);
  eng->SetLongMem(lring.data(), lscratch.data()); eng->SetLiveMem(livering.data());
  eng->BeginSlotLoad();
  Wait(11000);
}
static bool FileExists(const char* n){ static FILINFO fi; return f_stat(n,&fi)==FR_OK; }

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
  Check(eng->store_request_slot_ == 4 || eng->StorePending() || eng->SlotHasRecording(4), "one CHOMPI tap, then a dark key: it goes there at once, on the press");
  Release(Key(4)); Wait(2500);
  Check(eng->SlotHasRecording(4) && eng->TempWaiting() && eng->GetTempOrigin() == 4, "kept there, and it stays on CHOMPI");
  Check(FileExists("kid_05.wav"), "and it's saved to the card");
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
  Check(eng->SlotHasRecording(4) && eng->slots_[4].Length() < kept && eng->GetTempOrigin() == 4 && FileExists("kid_05.wav"),
        "one tap, then hold a lit key 2 s, sends CHOMPI's sound over it");
  const size_t over = eng->slots_[4].Length();
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(4), 300); Wait(500);
  Check(eng->SlotHasRecording(4) && eng->TempWaiting() && eng->GetTempOrigin() == 4, "one tap, then a lit key let go within 0.5 s, brings it");
  ClearWaiting(); Wait(300);
  Send(); Hold(Key(4), 1500); Wait(500);
  Check(eng->SlotHasRecording(4) && eng->slots_[4].Length() == over, "CHOMPI empty: letting go before 2 s doesn't clear");
  Send(); Hold(Key(4), 2200); Wait(500);
  Check(!eng->SlotHasRecording(4) && !FileExists("kid_05.wav"), "CHOMPI empty: one tap, then hold a lit key 2 s, clears it");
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
  for(int i = 0; i < 1000; i++){ Wait(1); const bool wink = daisy::System::GetNow() % 2000 < 110; const bool on = wink || kk3[0]+kk3[1]+kk3[2] > 0.f; if(on != was) flips++; was = on; if(c[0]+c[1]+c[2] > 0.f) chompi_lit = true; }
  Check(dark_before && lit_on_press && lit_after_tap, "keys with sounds light the moment CHOMPI goes down, and stay lit after the tap");
  // controls-41 (Dec 7, Steve: "we don't want keys blinking for no
  // reason like that"): the keys stay steady.
  Check(early && flips == 0 && !chompi_lit, "one tap (bring here): the keys with sounds stay steady; empty CHOMPI stays dark");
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
  printf("--- the theremin on empty keys ---\n");
  PowerOn(false);
  Tap(CHOMPI); Tap(Key(2));
  Check(page->SynthPicked(), "CHOMPI, then an empty key with nothing waiting, picks the synth");
  Press(Key(7)); Wait(200);
  bool sine=false; for(auto& v: eng->voices_) if(v.active && v.sine) sine=true;
  Check(sine, "a key plays the theremin");
  Release(Key(7)); Wait(4000);
  const float w0=eng->GetSynthWobble(), r0=eng->GetSynthRing();
  Turn(1, 20); Turn(2, -30);
  Check(eng->GetSynthWobble() > w0 && eng->GetSynthRing() < r0, "knob 2 sets the wobble, knob 3 short or ringing");
  float tail_short=0, tail_long=0;
  const float lvl = PlayAndRelease(Key(7), 500, &tail_short);
  Turn(2, 80);
  PlayAndRelease(Key(7), 500, &tail_long);
  printf("  level %.3f, 150-400 ms after release: short %.4f, ringing %.4f\n", lvl, tail_short, tail_long);
  Check(lvl > .02f, "it's audible");
  Check(tail_long > tail_short * 3.f, "ringing rings on after the key is let go");
  // Glide: the next note starts from the last one.
  Press(Key(7)); Wait(100); Release(Key(7)); Wait(50);
  Press(Key(14)); Wait(2);
  float glide=1; for(auto& v: eng->voices_) if(v.active && v.sine && v.key==Key(14)) glide=v.glide;
  printf("  second note starts at %.3fx its pitch\n", glide);
  Check(fabsf(glide-1.f) > .01f, "a new note glides in from the last one");
  Release(Key(14)); Wait(3000);
  Hold(KNOB2_SW, 3100);
  Check(fabsf(eng->GetSynthWobble()-KidEngine::kSynthWobbleDef) < 1e-4f, "a 3 s hold on knob 2 resets the wobble");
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
  Check(eng->GetLoopTrimStartFrac() > s0, "knob 2 trims the loop");
  KeepLoopOn(6); Wait(3000);
  Check(eng->GetSlotSource(6) == KidSlotSource::LOOP && eng->GetLoopLayerCount() == 1, "CHOMPI, yellow, then an empty key, keeps the loop there (no layer left behind)");
  { Press(Key(6)); Wait(300); Release(Key(6)); Wait(300); // stream the loop from its file
    Record(1300); KeepOver(6); Wait(3000);
    int rs=-1; uint32_t ru=0; const auto res = eng->GetStoreResult(&rs, &ru);
    Check(eng->GetSlotSource(6) == KidSlotSource::MIC && res != KidEngine::StoreResult::FAIL && FileExists("kid_07.wav"),
          "a new sound kept over the loop's key replaces it on the card"); }
  Wait(700);
  Hold(LOOP, 900); // under 1 s (controls-41: 1 s records the song)
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING || !eng->IsLoopEmpty(), "letting go of yellow before 1 s doesn't clear");
  if(eng->GetLoopState() == KidLoopState::OVERDUBBING) Tap(LOOP);
}

// controls-8: hold yellow + turn the big knob peels loop layers.
static bool LoopHeard(){ // the loop playing on its own, keys up
  out_peak=0; Wait(1500); return out_peak > .01f; }
// controls-9: holding a piano key plays the sound once, to its end
// (Dec 4, Steve: "holding a key does like a really fast repeat, not
// waiting to the end of the sample"; then "held key loops whole sound").
static void RecordWith(float (*g)(uint64_t), int ms);
static bool Blue(const float* c);
// controls-32: an unsaved take breathes CHOMPI blue (2 s): blue within a breath.
static bool BlueSoon(const float* c);
static const float* NoteLed(int midi); static int RedKeys(); // controls-43
// controls-43 (Steve Dec 9: "going back to plain white"): the note guide is one white key.
static bool GuideWhite(const float* c){ return c && c[0] > .2f && fabsf(c[0]-c[1]) < .01f && fabsf(c[0]-c[2]) < .01f; }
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
static void SustainReal(){
  printf("--- held notes from real-style recordings: skip the attack, blend a long tail ---\n");
  struct { const char* name; float (*g)(uint64_t); int ms; } cases[] = { {"sung (swells, wobbles, stops)", SungReal, 3600}, {"piano-like (rings out)", PianoReal, 4500} };
  for(int ci=0; ci<2; ci++){ auto& c=cases[ci]; PowerOn(false); RecordWith(c.g, c.ms); KeepOn(4); Wait(3000); eng->DiscardTemp();
    const auto& m=eng->slot_meta_[4];
    HeldResult r=ProbeHeld(4, .15f);
    printf("  %s: pitch %.1f Hz, window %.0f ms, loop %.0f ms from %.0f ms; held: wraps %d, into attack %d, level step at seams %.1f dB (elsewhere %.1f dB)\n",
      c.name, m.pitch_freq, r.win_ms, r.loop_ms, r.ls_ms, r.wraps, r.into_attack, r.seam_jump, r.att_ms);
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
static float LayerLevel(){ out_peak=0; Wait(1500); return out_peak; }
static void Layers(){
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
    Check(g == 3 && dim == 1, "a muted layer's key goes steady amber, so it can be found again"); }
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
  Tap(LOOP); Wait(500);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && eng->GetLoopLayerCount() == 5 && eng->GetLoopLayersOn() == 4
        && !eng->GetLoopLayerOn(2), "a new layer keeps the muted one, still muted");
  ToggleLayers({4});
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayersOn() == 3, "a layer key while layering ends the layer, then mutes it");
  ToggleLayers({2, 4});
  Check(eng->GetLoopLayersOn() == 5, "and both come back with a long press");
  // Holding yellow alone does nothing.
  { const int n = eng->GetLoopLayerCount(), on = eng->GetLoopLayersOn();
    Hold(LOOP, 900); // controls-41: 1 s records the song
    Check(!eng->IsLoopEmpty() && eng->GetLoopLayerCount() == n && eng->GetLoopLayersOn() == on
          && eng->GetLoopState() == KidLoopState::PLAYING && !eng->IsSongRecording(), "holding yellow under 1 s does nothing (no clear, no song)"); }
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
  { bool same = eng->GetSlotSource(5) == KidSlotSource::LOOP && eng->store_src_ == &eng->loop_store_view_;
    const int16_t* m0 = eng->GetLoopLevelMem(0); const int16_t* mx = eng->loop_store_view_.mem;
    float g[10]; eng->LayerTargets(g);
    for(size_t f = 0; f < eng->loop_.Length() * 2 && same; f += 97) same = abs((int)mx[f] - (int)lrintf(g[0] * m0[f])) <= 1;
    Check(same, "keeping the loop saves what's heard (the first loop only, at its age step)"); }
  MuteAll();
  Check(!page->LoopCanGo(), "with every level off there's nothing to send");
  ToggleLayers({0});
  // Ten levels at most (controls-48): an 11th pushes the oldest out.
  while(eng->GetLoopLayerCount() < 10){ Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10)); Wait(400); Tap(LOOP); Wait(450); }
  Check(eng->GetLoopLayerCount() == 10, "the first loop + 9 layers (muted ones count)");
  { const int16_t* second = eng->GetLoopLevelMem(1);
    Press(LOOP); Wait(60); Release(LOOP); Wait(20);
    const bool amber = Amber(led_pth[KidPage::kPthLoop]);
    Wait(600);
    Check(!amber && eng->GetLoopLayerCount() == 10 && eng->GetLoopLevelMem(0) == second && eng->GetLoopState() == KidLoopState::OVERDUBBING,
          "an 11th layer records; the oldest level drops out, no amber");
    Tap(LOOP); Wait(450); }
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
    Check(r2[0] < .05f && r2[1] > .2f && r2[2] > .2f, "its ring is cyan while pressed");
    Release(KNOB2_SW); Wait(100);
    Check(!page->trim_is_envelope_ && fabsf(page->enc_values_[1] - st0) < 1e-4f, "let go: back to the start point, unmoved");
    Turn(1, 3); Wait(100);
    Check(page->enc_values_[1] > st0, "a plain turn trims again");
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
  Check(fabsf(page->fx_amount_pos_[page->fx_page_] - fx) < 1e-4f, "effects stay put when picking another sound");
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
  { const float* ch = led_pth[KidPage::kPthChompi]; int off=0;
    for(int i=0;i<1200;i++){ Wait(1); if(!Blue(ch)) off++; }
    Check(off == 0, "per-key: once kept, CHOMPI stops blinking (solid blue)"); }
  Wait(6000);
  const float* glow = led_smt[KidPage::led_map[Key(12)]];
  const float* kept = led_smt[KidPage::led_map[Key(0)]];
  Check(glow[0] == 0.f && glow[1] == 0.f && glow[2] == 0.f, "per-key: an empty pad is dark");
  Check(kept[2] > 0.f && kept[0] == 0.f, "per-key: a pad with a sound is lit blue, without tapping CHOMPI");
  Record(1300); Wait(2500); KeepOn(1); Wait(2500);
  Check(eng->SlotHasRecording(1) && eng->GetTempOrigin() == 1, "per-key: the next take kept on the next empty pad");
  Tap(CHOMPI); Wait(450);
  const float* e = led_smt[KidPage::led_map[Key(13)]];
  const float* f = led_smt[KidPage::led_map[Key(0)]];
  // controls-41: with a sound on CHOMPI, empty keys glow faintly (save here).
  Check(e[0] == 0.f && e[2] <= .121f && f[2] > e[2] * 2.f, "lit means full: empty keys dark or a faint save glow, kept ones lit");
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
    if(c[0] > 0.f || c[2] > .121f) lit_empty++; // controls-41: a faint blue save glow is allowed
  }
  Check(wave_on && !page->timing_on_ && lit_empty == 0, "a CHOMPI tap clears the wave: every empty key is dark or a faint save glow");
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
static bool Blue(const float* c){ return c[0] == 0.f && c[2] > .5f; }
static bool BlueSoon(const float* c){ for(int i = 0; i < 2100; i++){ if(Blue(c)) return true; Wait(1); } return false; }
static bool DimGreen(const float* c){ return c[0] == 0.f && c[1] > .2f && c[1] < .5f && c[2] < c[1]; }
static bool DimBlue(const float* c){ return c[0] == 0.f && c[2] > .2f && c[2] < .5f && c[1] < c[2]; }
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
  printf("--- holding knob 2 or 3 on the loop goes back to the auto loop's points ---\n");
  const uint16_t KNOB3_SW = (uint16_t)Hardware::SwId::ENC_2_SW;
  const int even[] = {0, 500, 1000, 1500};
  for(int late = 0; late < 2; late++){
    const size_t L = AutoLoopTake(even, 4, late ? 3700 : 2150);
    const size_t auto_end = eng->GetLoopEndFrame();
    printf("  %s: length %zu, auto end %zu\n", late ? "late tap" : "on time", L, auto_end);
    Check(L > 0 && eng->GetLoopStartFrame() == 0 && (late ? auto_end < L : auto_end == L), late ? "a late tap: auto trim cuts the dead air" : "on time: the auto loop is the whole loop");
    Tap(CHOMPI); Wait(100); Tap(LOOP); Wait(100);
    Turn(1, 20); Turn(2, -20); Wait(100);
    Check(eng->GetLoopStartFrame() > 0 && eng->GetLoopEndFrame() < auto_end, "trimmed with knobs 2 and 3");
    const size_t trimmed_start = eng->GetLoopStartFrame();
    Hold(KNOB3_SW, 3300); Wait(100);
    Check(eng->GetLoopEndFrame() == auto_end && eng->GetLoopStartFrame() == trimmed_start, "holding knob 3: the end goes back to the auto loop's end exactly, the start stays");
    Hold(KNOB2_SW, 3300); Wait(100);
    Check(eng->GetLoopStartFrame() == 0 && eng->GetLoopEndFrame() == auto_end, "holding knob 2: the start goes back to the top");
  }
}

static void PickBlink(){
  printf("--- one tap, then a lit key: the blink travels from the key to CHOMPI ---\n");
  for(int pk = 0; pk < 2; pk++){
  PowerOn(pk == 1);
  Record(1200); KeepOn(3); Wait(3000);
  Record(1200); KeepOn(7); Wait(3000);
  const float* k = led_smt[KidPage::led_map[Key(3)]];
  const float* c = led_pth[KidPage::kPthChompi];
  const float* right = led_smt[KidPage::led_map[page->white_swid_[14]]];
  Tap(CHOMPI); Press(Key(3)); Wait(60); Release(Key(3)); Wait(20); // controls-41: brought on the release
  const bool start = Blue(k) && Dark(c);
  bool passed = false; int arrived = -1;
  for(int i = 20; i < 900; i++){ Wait(1); if(Blue(right)) passed = true; if(arrived < 0 && Blue(c)) arrived = i; }
  printf("  %s: CHOMPI lit at %d ms\n", pk ? "per-key" : "one sound", arrived);
  Check(start && eng->GetTempOrigin() == 3, pk ? "per-key: the pad lights blue, CHOMPI dark, and its sound comes to CHOMPI"
                                                : "the key lights blue, CHOMPI dark, and its sound comes to CHOMPI");
  Check(passed && arrived > 200 && arrived < 700, pk ? "per-key: the blink runs along the keys, then CHOMPI lights"
                                                     : "the blink runs along the keys, then CHOMPI lights");
  Wait(1000);
  Check(Blue(c), "CHOMPI stays blue, holding the sound");
  }
}

static void KeepLights(){
  printf("--- sending a sound: it travels to the key and pours in, then blinks until written ---\n");
  PowerOn(false);
  Record(2000); Wait(2500);
  const float* k = led_smt[KidPage::led_map[Key(5)]];
  const float* c = led_pth[KidPage::kPthChompi];
  const float* right = led_smt[KidPage::led_map[page->white_swid_[14]]];
  Send(); Press(Key(5)); Wait(20);
  Check(Blue(c) && c[2] > .99f && Dark(k), "two taps, then a dark key: CHOMPI flashes as the sound leaves; the key is still dark");
  bool passed = false; float first = -1.f, cmin = 1.f; int ms = 20;
  for(; ms < 1000; ms++){ Wait(1); if(Blue(right)) passed = true; if(first < 0.f && k[2] > 0.f) first = k[2]; if(c[2] < cmin) cmin = c[2]; if(k[2] > .99f) break; }
  printf("  pour: first %.2f, full at %d ms, CHOMPI down to %.2f\n", first, ms, cmin);
  Check(passed, "the blink runs along the white keys from CHOMPI's end");
  Check(first > 0.f && first < .5f && ms < 1000 && cmin < .4f, "then the key fills up with blue as CHOMPI dims (a pour)");
  Release(Key(5));
  while(ms < 9000){ Wait(1); ms++; if(!eng->StorePending() && page->store_solid_until_ != 0) break; }
  Wait(40);
  Check(Blue(k) && Blue(c) && eng->GetTempOrigin() == 5, "once written, the key is solid blue; CHOMPI blue, the sound still on it");
  bool solid = true; for(int i = 0; i < 1300; i++){ Wait(1); if(!(i % 17) && !Blue(k)) solid = false; }
  Check(solid, "the key stays solid, not blinking");
  Wait(400);
  Check(!Blue(k) && eng->SlotHasRecording(5), "then it looks like any key with a sound");
  // Over a lit key: it drains, then fills, as it's held; let go early and
  // it runs back (Steve: 1 and 2).
  Record(1300); Wait(2500);
  const size_t len5 = eng->slots_[5].Length();
  Send(); Press(Key(5)); Wait(30);
  const float w0 = k[2]; // controls-35: a key with a sound is dim blue, not white
  // controls-41: the drain starts at 0.5 s (sooner is a tap: bring).
  Wait(870); const float w500 = k[2]; const float c500 = c[2];
  Wait(350); const float d1000 = k[0] + k[1] + k[2];
  Wait(350); const bool b1500 = k[0] == 0.f && k[2] > .3f && k[2] < .7f; const float c1500 = c[2];
  printf("  over a lit key: dim blue %.2f -> %.2f at 0.5 s, %.2f at 1 s; CHOMPI %.2f -> %.2f\n", w0, w500, d1000, c500, c1500);
  printf("  at 1.5 s key %.2f %.2f %.2f\n", k[0], k[1], k[2]);
  Check(w0 > .25f && w500 > .05f && w500 < w0 * .7f && d1000 < .05f, "holding a lit key: its dim blue drains away over a second");
  Check(b1500 && c500 > .99f && c1500 < .7f, "then it fills with CHOMPI's blue as CHOMPI dims");
  Release(Key(5)); Wait(30);
  const bool back = k[0] == 0.f && k[2] > .2f;
  Wait(470); const bool on_way = k[0] == 0.f && k[2] > .05f; // dim blue since controls-35
  Wait(1000);
  Check(back && on_way && eng->slots_[5].Length() == len5 && eng->TempWaiting(), "let go early: it runs back, blue and then dim blue, nothing written");
  // Clearing (CHOMPI empty): CHOMPI white, the key drains for 2 s.
  ClearWaiting(); Wait(300);
  Send(); Press(Key(5)); Wait(1250);
  const float half = k[2];
  Check(half > .08f && half < .25f && White(c), "CHOMPI empty, holding a lit key: CHOMPI white, the key drains");
  Wait(1050);
  Check(!eng->SlotHasRecording(5) && Dark(k), "at 2 s the sound is cleared and the key is dark");
  Release(Key(5)); Wait(100);
  Check(Dark(k) && !White(c), "and CHOMPI isn't white any more");
  // Per-key: after the solid blue, the pad stays lit (lit means full).
  PowerOn(true);
  Record(1200); KeepOn(0); Wait(5000);
  const float* p = led_smt[KidPage::led_map[Key(0)]];
  Check(eng->SlotHasRecording(0) && p[2] > .9f && p[0] == 0.f, "per-key: afterwards the pad stays lit, blue as the picked sound");
  // A failed write still flashes red.
  PowerOn(false);
  Record(1200);
  g_fail_writes = true;
  KeepOn(6); Wait(300);
  { const float* f = led_smt[KidPage::led_map[Key(6)]]; int on = 0, off = 0;
    for(int i = 0; i < 1400; i += 20){ Wait(20); if(RedOnly(f)) on++; else if(Dark(f)) off++; }
    Check(on > 5 && off > 5 && eng->TempWaiting() && eng->GetTempOrigin() < 0,
          "a failed write: the key blinks red slowly (a fault), and the take stays unsaved on CHOMPI"); }
  g_fail_writes = false; Wait(3000);
}

static void KnobTaps(){
  printf("--- knobs: hold ~2 s to reset ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(2500);
  Turn(0, 8); Wait(800);
  const float turned = page->enc_values_[0];
  Tap(KNOB1_SW); Wait(600);
  Check(page->enc_values_[0] == turned, "a tap on knob 1 does nothing");
  Tap(KNOB1_SW); Tap(KNOB1_SW); Wait(600);
  Check(page->enc_values_[0] == turned, "a double tap does nothing either");
  Press(KNOB1_SW); Wait(3200); Turn(0, 2); Release(KNOB1_SW); Wait(100);
  Check(page->enc_values_[0] != .5f, "press, wait and then turn: no reset");
  Hold(KNOB1_SW, 3100);
  Check(page->enc_values_[0] == page->TunedKeysKnob() && page->TunedKeysKnob() != .5f,
        "a 3 s hold on knob 1 resets the pitch (to in tune for a pitched sound)");
  // Knob 4: a tap steps the effect; a hold resets them all, without stepping.
  const int p0 = page->fx_page_;
  Tap(KNOB4_SW); Wait(600);
  Check(page->fx_page_ == (p0 + 1) % kFxPages, "a tap on knob 4 steps to the next effect");
  Turn(3, 10);
  Hold(KNOB4_SW, 3100);
  Check(page->fx_page_ == 0 && fabsf(page->fx_amount_pos_[1] - KidEngine::FxNeutral(1)) < 1e-4f, "a 3 s hold on knob 4 resets every effect");
  // Knobs 2/3: a hold resets the point; a tap does nothing.
  const float s0 = page->enc_values_[1];
  Turn(1, 6); Wait(100);
  Hold(KNOB2_SW, 3100); Wait(100);
  Check(!page->trim_is_envelope_ && fabsf(page->enc_values_[1] - s0) < 1e-3f, "a 3 s hold on knob 2 resets the start");
  Tap(KNOB2_SW); Wait(600);
  Check(!page->trim_is_envelope_, "a tap leaves knob 2 on the start point");
  // Big knob and volume.
  Turn(4, 8); Wait(100);
  Hold(KNOB5_SW, 3100);
  Check(page->enc_values_[4] == .5f, "a 3 s hold on the big knob resets the loop speed");
  Turn(5, -10); Wait(100);
  Hold(KNOB6_SW, 3100);
  Check(fabsf(page->master_vol_ - .7f) < 1e-3f, "a 3 s hold on knob 6 resets the volume");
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
  auto find_voice=[&](){ for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].slot==0) return (int)i; return -1; };
  {
    std::vector<float> v; cap=&v;
    Press(Key(0)); Wait(5); Release(Key(0));
    int vi=find_voice(); double lo=1e9, last=-1; bool back=false;
    for(int ms=0; ms<2500 && vi>=0 && eng->voices_[vi].active && eng->voices_[vi].slot==0; ms++){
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
    int gone_ms=0; while(vi>=0 && eng->voices_[vi].active && eng->voices_[vi].slot==0 && gone_ms<5000){ Wait(1); gone_ms++; }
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
  { const float* k = led_smt[KidPage::led_map[Key(6)]]; int white = 0;
    for(int i = 0; i < 480; i++){ Wait(1); if(!(i % 20) && White(k)) white++; }
    Check(white == 0, "no white flash any more"); }
  Tap(CHOMPI); Tap(Key(3)); Wait(50);
  Check(eng->GetSelectedSlot() == 3, "(back to key 3)");
  // knob 6 press and turn while a sound waits
  Record(1200);
  const float vol3b = eng->GetSlotVol(3);
  Press(KNOB6_SW); Wait(50); Turn(5, -40); Release(KNOB6_SW); Wait(100);
  printf("  waiting sound's volume %.2f, key 3's volume %.2f (was %.2f)\n", eng->GetTempVol(), eng->GetSlotVol(3), vol3b);
  Check(fabsf(eng->GetTempVol() - .6f) < .02f, "knob 6 press and turn sets the waiting sound's volume");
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
  // controls-43 (Steve Dec 9): on the chromatic keys a click moves a
  // pitched sound a whole octave, one up and one down, so every key keeps
  // its note; the key's own speed is remembered
  Turn(0, 1); Wait(800);
  const float turned = page->enc_values_[0];
  { const float m = MiddleCPitch();
    printf("  turned 1 click: middle C sounds %.3f\n", m);
    Check(fabsf(m - 72.f) < .01f, "a knob 1 click moves it exactly an octave up: the C key still plays a C"); }
  Turn(0, 1); Wait(20);
  { const bool amber = Amber(led_pth[KidPage::kPthKnob1]); Wait(800);
    Check(fabsf(MiddleCPitch() - 72.f) < .01f && amber, "a second click up does nothing, and knob 1 blinks amber (an octave up at most)"); }
  Turn(0, -2); Wait(800);
  Check(fabsf(MiddleCPitch() - 48.f) < .01f, "two clicks down: an octave below home");
  // controls-43 (Steve Dec 9: "oh i want backwards on chromatic"): left
  // of an octave down, the octaves mirror backwards
  Turn(0, -1); Wait(800);
  Check(fabsf(MiddleCPitch() - 48.f) < .01f && eng->GetReverse(), "a third click down turns it backwards, still an octave below home");
  Turn(0, -1); Wait(800);
  Check(fabsf(MiddleCPitch() - 60.f) < .01f && eng->GetReverse(), "then backwards at home: the C key plays a C, backwards");
  Turn(0, -1); Wait(800);
  Check(fabsf(MiddleCPitch() - 72.f) < .01f && eng->GetReverse(), "then backwards an octave up (a D's home is under 1x, so it fits under 2x)");
  Turn(0, -1); Wait(20);
  { const bool amber = Amber(led_pth[KidPage::kPthKnob1]); Wait(800);
    Check(fabsf(MiddleCPitch() - 72.f) < .01f && eng->GetReverse() && amber, "and no further: amber at the backwards end"); }
  Turn(0, 2); Wait(800);
  Check(fabsf(MiddleCPitch() - 48.f) < .01f && eng->GetReverse(), "back right: backwards an octave down");
  Turn(0, 1); Wait(800);
  Check(fabsf(MiddleCPitch() - 48.f) < .01f && !eng->GetReverse(), "then forwards an octave down");
  Turn(0, 2); Wait(300); // back up to the octave above
  KeepOver(5); Wait(2500); // controls-24: saved, or the next pick drops it
  Tap(CHOMPI); Tap(Key(3)); Wait(200);
  Tap(CHOMPI); Tap(Key(5)); Wait(200);
  Check(fabsf(page->enc_values_[0] - turned) < 1e-4f, "a kept sound keeps where he turned it");
  Hold(KNOB1_SW, 3100);
  Check(PcErr(MiddleCPitch()) < .05f && fabsf(page->enc_values_[0]-turned) > 1e-4f && !eng->GetReverse(), "a 1 s hold puts it back in tune, forwards");
  // the note guide: one key, on every turn
  { auto Col=[](int midi){ for(int sw=7; sw<=31; sw++) if(KidPage::key_map[sw]==midi) return (const float*)led_smt[KidPage::led_map[sw]]; return (const float*)nullptr; };
    auto IsWhite=[](const float* c){ return GuideWhite(c); };
    auto CountGuide=[&](){ return WhiteKeys(); };
    Wait(1600);
    Check(CountGuide() == 0, "the guide fades after the hold");
    Turn(0, 1); Wait(100);
    printf("  guide after an octave up: C5 white %d, keys lit %d\n", (int)IsWhite(Col(72)), CountGuide());
    Check(IsWhite(Col(72)) && CountGuide() == 1, "a turn lights the one key it plays at middle C: an octave up, the top C, white");
    Turn(0, -1); Wait(100);
    Check(IsWhite(Col(60)) && CountGuide() == 1, "back home: the C key");
    // a knob left between notes (an older card's bend): the nearest key, white
    const float k_on = page->enc_values_[0];
    page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(eng->GetSpeedMagnitude() * powf(2.f, .4f/12.f)));
    Press(KNOB1_SW); Wait(100);
    Check(IsWhite(Col(60)) && CountGuide() == 1 && !Amber(Col(61)), "between notes, only the nearest key lights, white (no amber)");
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
    const bool near = GuideWhite(NoteLed(note)) && WhiteKeys() == 1;
    Release(KNOB1_SW); Wait(60);
    page->SetKeysSpeedKnob(k_on);
    Wait(1600);
    printf("  per-key guide: note %d white %d, between notes %d, pad kept %d\n", note, (int)white, (int)near, (int)pad_kept);
    Check(white && pad_kept, "per-key: a knob 1 turn lights the note the pad plays, one key, white");
    Check(near, "per-key: between notes, the nearest key, white");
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
  Check(fabsf(slow - 4.f) < .05f, "slow clicks: a note each on a pitched sound");
  Check(fast > 6.f && fast <= 24.05f, "a fast spin moves up to two notes a click");
  Check(fabsf(fast - roundf(fast)) < .02f, "and stays on notes");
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
  Check(fabsf(led_pth[2][1]/led_pth[2][0] - led_pth[3][1]/led_pth[3][0]) < .05f || led_pth[3][0]<.2f, "knob 2's and knob 3's rings match too");
  Press(Key(7)); int seen=0; for(int i=0;i<1500;i++){ Wait(1); scan(&yel,&blue,y0,y1); if(blue>0) seen++; } Release(Key(7)); Wait(2000);
  Check(seen>100, "a long sound shows the tape head, clean blue");
  // A short sound (0.6 s): no tape head.
  ClearWaiting(); Wait(500); Record(600); Turn(1, 1); Wait(50);
  Press(Key(7)); seen=0; for(int i=0;i<700;i++){ Wait(1); scan(&yel,&blue,y0,y1); if(blue>0) seen++; } Release(Key(7)); Wait(500);
  printf("  short sound: tape head seen %d ms\n", seen);
  Check(seen==0, "a sound under 1 s shows no tape head");
}

static void ResetLive(){
  printf("--- knob 1 reset retunes a playing note ---\n");
  PowerOn(false);
  RecordWith(Sung, 2000);
  for(int i=0;i<40;i++) Wait(20);
  for(int pass=0; pass<2; pass++){
    if(pass==1){ KeepOn(3); Wait(2500); Tap(CHOMPI); Tap(Key(3)); Wait(800); }
    const float tuned = eng->GetSpeedMagnitude();
    Press(Key(7)); Wait(200);
    Turn(0, 2); Wait(300);
    int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].key==Key(7)) vi=(int)i;
    const float bent = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
    page->OnButton(KNOB1_SW, 1, false); Wait(2900);
    const float early = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
    Wait(500); // past 3 s, knob still down (an octave's glide)
    const float after = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
    Release(KNOB1_SW); Wait(150);
    const float released = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
    Check(fabsf(early-bent) < .002f, "before 3 s nothing changes");
    Check(fabsf(released-after) < .002f, "letting go after the reset changes nothing more");
    const float ratio = vi>=0 ? fabsf(eng->voices_[vi].ratio) : 1;
    printf("  %s: tuned %.4f, bent voice %.4f, after reset voice %.4f (knob %.4f, ratio %.4f)\n", pass?"kept, picked":"waiting", tuned, bent, after, eng->GetSpeedMagnitude(), ratio);
    Check(vi>=0 && fabsf(bent/ratio - tuned) > .02f && fabsf(after/ratio - tuned) < .002f, pass ? "a kept sound: the held note snaps back in tune at 3 s, knob still down" : "a waiting sound: the held note snaps back in tune at 3 s, knob still down");
    Release(Key(7)); Wait(1500);
  }
  // Held 1 s, then turned: the turn bends from the tuned spot, and the
  // release doesn't reset it again.
  Press(KNOB1_SW); Wait(3200); const float t0=eng->GetSpeedMagnitude(); Turn(0, 4); Release(KNOB1_SW); Wait(100);
  Check(fabsf(eng->GetSpeedMagnitude()-t0) > .01f, "a turn after the reset bends, and letting go keeps the bend");
  // Per-key: the picked pad's playing note follows the reset too.
  PowerOn(true);
  RecordWith(Sung, 2000); for(int i=0;i<40;i++) Wait(20);
  KeepOn(0); Wait(2500); Tap(CHOMPI); Tap(Key(0)); Wait(800); // kept on the first pad (controls-28), and on CHOMPI
  Press(Key(0)); Wait(200);
  int vi=-1; for(size_t i=0;i<kKidMaxPoly;i++) if(eng->voices_[i].active && eng->voices_[i].key==Key(0)) vi=(int)i;
  const float s0 = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
  Turn(0, 6); Wait(300); const float s1 = vi>=0 ? fabsf(eng->voices_[vi].speed) : -1;
  Press(KNOB1_SW); Wait(3200); const float s2 = vi>=0 && eng->voices_[vi].active ? fabsf(eng->voices_[vi].speed) : -1;
  Release(KNOB1_SW); Release(Key(0)); Wait(500);
  printf("  per-key pad: start %.4f, bent %.4f, after reset %.4f\n", s0, s1, s2);
  Check(vi>=0 && fabsf(s1-s0) > .02f && fabsf(s2-s0) < .002f, "per-key: the picked pad's playing note snaps back at 1 s");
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
    delete page; delete eng; eng = new KidEngine(); page = new KidPage();
    hw.toggle = false; hw.batt_level = lv[i];
    page->Init(eng, &hw);
    eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev);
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
  // Ringing all the way: gone in a few seconds, not 20.
  eng->SetSynthRing(1.f);
  Press(Key(7)); Wait(300); Release(Key(7));
  int ms=0; for(; ms<20000; ms++){ bool on=false; for(auto& v: eng->voices_) if(v.active && v.sine) on=true; if(!on) break; Wait(1); }
  printf("  ringing theremin gone %d ms after the key is let go\n", ms);
  Check(ms>1000 && ms<5000, "a ringing theremin dies away in under 5 s");
  eng->SetSynthRing(KidEngine::kSynthRingDef);
  // Many fast presses: nothing left sounding.
  for(int i=0;i<300;i++){ const uint16_t k=Key(7+(i*7)%18); Press(k); if(i%3) Wait(1); Release(k); }
  Wait(3000);
  { int on=0; for(auto& v: eng->voices_) if(v.active) on++; Check(on==0, "mashing keys leaves nothing sounding"); }
  // The note grid: from a knob that is off the grid, every slow click on a
  // pitched sound lands exactly on a note (controls-41: semitone clicks),
  // and a fast spin lands on notes.
  // controls-43: per-key, where knob 1 still moves a note a click.
  hw.toggle = true; Wait(200);
  hz=300.f; RecordWith(ToneAt, 1300);
  page->SetKeysSpeedKnob(.537f); Wait(300);
  auto OnNote=[](){ const float m=MiddleCPitch(); return fabsf(m-roundf(m))<.01f; };
  int on=0; for(int i=0;i<8;i++){ Turn(0,1); Wait(300); if(OnNote()) on++; }
  printf("  off the grid, 8 slow clicks: %d on a note (middle C %.3f)\n", on, MiddleCPitch());
  Check(on==8, "slow clicks: every one is exactly on a note");
  { Turn(0,-1); Wait(20); // back onto the note it just passed
    Check(OnNote() && WhiteKeys() == 1, "and the guide lights its one key, white"); }
  Spin(0, 1, 300); Wait(300); // a quarter off a note
  Spin(0, -6, 8); Wait(300);
  printf("  after a fast spin down: middle C %.3f\n", MiddleCPitch());
  Check(OnNote(), "a fast spin lands on a note");
  Spin(0, 6, 8); Wait(300);
  printf("  and back up: middle C %.3f\n", MiddleCPitch());
  Check(OnNote(), "up too");
  // Forward to reverse: far fewer clicks than before.
  Hold(KNOB1_SW, 3100); Wait(300);
  int clicks=0; while(!eng->GetReverse() && clicks<400){ Turn(0,-1); clicks++; }
  printf("  1x to reverse, slow: %d clicks\n", clicks);
  Check(clicks<=95, "slow turns get from the tuned spot to reverse in under 100 clicks (was about 150)");
  Hold(KNOB1_SW, 3100); Wait(300);
  clicks=0; while(!eng->GetReverse() && clicks<400){ Spin(0,-1,6); clicks++; }
  printf("  1x to reverse, spun: %d clicks\n", clicks);
  Check(clicks<=30, "a fast spin gets there in about 25");
  // controls-41 (Steve Dec 8): reverse is a mirror. Past the growl around
  // the middle, a reversed pitched sound steps the same notes by speed.
  { int guard=0; while(eng->GetSpeedMagnitude() < .26f && guard<200){ Turn(0,-1); guard++; }
    Turn(0,-1); Wait(300);
    int on=0; float first=MiddleCPitch();
    for(int i=0;i<6;i++){ Turn(0,-1); Wait(100); if(OnNote()) on++; }
    printf("  reversed, past 0.25x: started at %.3f, 6 clicks on a note %d, now %.3f (speed %.3f)\n", first, on, MiddleCPitch(), eng->GetSpeedMagnitude());
    Check(eng->GetReverse() && OnNote() && on==6, "reversed, every click lands on a note");
    const float m=MiddleCPitch(); Turn(0,1); Wait(100);
    Check(fabsf(MiddleCPitch() - (m - 1.f)) < .01f, "turning back toward the middle slows it a note a click");
    // at -1x it plays the note it plays at 1x
    Hold(KNOB1_SW, 3100); Wait(300);
    const float fwd=MiddleCPitch(), tuned_knob=page->enc_values_[0];
    page->SetKeysSpeedKnob(KidEngine::SignedSpeedToKnob(-eng->GetSpeedMagnitude())); Wait(100);
    Check(eng->GetReverse() && fabsf(MiddleCPitch()-fwd)<.01f, "backwards at the same speed: the same note");
    page->SetKeysSpeedKnob(tuned_knob); Wait(100); }
  hw.toggle = false; Wait(200);
  // controls-39: the reset fills in white from 0.5 s; a turn or a release
  // stops it, with nothing reset.
  { auto lo=[](){ const float* c=led_pth[1]; return fminf(c[0], fminf(c[1], c[2])); };
    Wait(1500); const float base=lo();
    page->OnButton(KNOB1_SW, 1, false); Wait(300); const float m0=lo(); Wait(1700); const float m1=lo();
    const float sp=page->enc_values_[0];
    Turn(0, 1); Wait(60); const float m2=lo(); Release(KNOB1_SW); Wait(60);
    Turn(0, -1); Wait(300);
    Press(KNOB1_SW); Wait(2000); Release(KNOB1_SW); Wait(60); const float m3=lo();
    printf("  reset fill: base %.2f, 0.3 s %.2f, 2 s %.2f, turned %.2f, let go %.2f\n", base, m0, m1, m2, m3);
    Check(fabsf(m0-base)<.05f, "no fill for the first half second");
    Check(m1>base+.3f, "then the light fills toward white");
    Check(fabsf(m2-base)<.1f && fabsf(m3-base)<.1f, "a turn or letting go stops the fill");
    Check(fabsf(page->enc_values_[0]-sp)<.05f, "and nothing was reset"); }
  // Reset (controls-18; 3 s since controls-39): knob 1 resets while
  // still down, and its light flashes white for 1 s, then stops even if
  // still held.
  Press(KNOB1_SW); Wait(400);
  const float* k1=led_pth[1]; int white=0, dark=0;
  Check(!White(k1), "held under half a second: no light yet");
  Wait(2100);
  Wait(600);
  Check(!eng->GetReverse() && PcErr(MiddleCPitch())<.05f, "at 3 s, still held: it resets, back in tune");
  for(int i=0;i<800;i++){ Wait(1); if(!(i%40)){ if(White(k1)) white++; else if(Dark(k1)) dark++; } }
  printf("  knob 1 reset flash: white %d, dark %d of 20 looks\n", white, dark);
  Check(white>=4 && dark>=4, "the reset flashes knob 1's light white");
  Wait(600); bool w2=false; for(int i=0;i<200;i++){ Wait(1); if(White(k1)) w2=true; }
  Check(!w2, "the flash lasts about a second, even with the knob still down");
  Release(KNOB1_SW); Wait(50);
  // Every knob the same: held 1.2 s, its light flashes white, then stops.
  { const uint16_t sws[6]={KNOB1_SW, KNOB2_SW, (uint16_t)Hardware::SwId::ENC_2_SW, KNOB4_SW, KNOB5_SW, KNOB6_SW};
    const int pth[6]={1,2,3,4,5,KidPage::kPthVol}; int ok=0;
    for(int k=0;k<6;k++){ Wait(1500); const int page0=page->fx_page_; Press(sws[k]); Wait(3100);
      int wh=0, dk=0; for(int i=0;i<600;i++){ Wait(1); if(!(i%30)){ if(White(led_pth[pth[k]])) wh++; else if(Dark(led_pth[pth[k]])) dk++; } }
      Release(sws[k]); Wait(600);
      // Over: the light holds steady (the volume knob's own colour is white).
      float l0[3]; memcpy(l0, led_pth[pth[k]], sizeof l0); bool after=false;
      for(int i=0;i<300;i++){ Wait(1); const float* c=led_pth[pth[k]]; if(fabsf(c[0]-l0[0])+fabsf(c[1]-l0[1])+fabsf(c[2]-l0[2])>.3f) after=true; }
      printf("  knob %d: %d white, %d dark looks, flash over %d, fx page kept %d\n", k+1, wh, dk, (int)!after, (int)(page->fx_page_==page0));
      if(wh>=3 && dk>=3 && !after && page->fx_page_==page0) ok++; }
    Check(ok==6, "every knob flashes the same way for about 1 s on its reset, and the long press does nothing else"); }
  Press(KNOB6_SW); Wait(300); Turn(5, 3); Wait(900);
  Check(!White(led_pth[KidPage::kPthVol]), "a knob turned while held doesn't blink (no reset)");
  Release(KNOB6_SW); Wait(50);
}


// controls-42 (Steve Dec 8, "Put it in PR 10"): the two lights over the big
// knob are a playhead: plain green, crossfading left to right as the loop
// runs, snapping back at the loop's end; right to left in reverse; steady
// green when stopped.
static int PlayheadSnaps(int ms, bool rev){ int snaps=0; float prev=led_pth[6][1];
  for(int i=0;i<ms;i++){ Wait(1); const float v=led_pth[6][1]; if(rev ? v-prev > .5f : prev-v > .5f) snaps++; prev=v; } return snaps; }
static void LoopPlayhead(){
  printf("--- the big knob's lights: a loop playhead ---\n");
  PowerOn(false);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(1000); Tap(LOOP); Wait(500);
  Check(eng->IsLoopPlaying(), "a loop is playing");
  int ok=0, n=0;
  for(int i=0;i<20;i++){ Wait(37); const float pos=eng->GetLoopPosition(); const float* l=led_pth[5]; const float* r=led_pth[6]; n++;
    if(l[0]==0.f && r[0]==0.f && fabsf(l[1]-(1.f-pos))<.06f && fabsf(r[1]-pos)<.06f && fabsf(l[1]+r[1]-1.f)<.06f) ok++; }
  printf("  playing: %d of %d looks match the loop's position\n", ok, n);
  Check(ok==n, "plain green, the light sits where the loop is: left at its start, right at its end");
  int up=0, down=0; float prev=led_pth[6][1];
  for(int i=0;i<30;i++){ Wait(20); const float v=led_pth[6][1]; if(v>prev+1e-3f) up++; else if(v<prev-.5f) {} else if(v<prev-1e-3f) down++; prev=v; }
  Check(up>20 && down==0, "forwards it glides left to right");
  const int s1 = PlayheadSnaps(4000, false);
  Turn(4, 8); Wait(400); // faster
  const float fast = eng->GetLoopSpeedMagnitude();
  const int s2 = PlayheadSnaps(4000, false);
  printf("  snaps back in 4 s: %d at 1x, %d at %.2fx\n", s1, s2, fast);
  Check(s1>=2 && s2>s1, "it goes round faster when the loop is faster");
  int c=0; while(!eng->GetLoopReverse() && c<300){ Turn(4,-1); c++; }
  c=0; while(eng->GetLoopSpeedMagnitude()<.9f && c<300){ Turn(4,-1); c++; } Wait(400);
  up=0; down=0; prev=led_pth[6][1];
  for(int i=0;i<30;i++){ Wait(20); const float v=led_pth[6][1]; if(v<prev-1e-3f && v>prev-.5f) down++; else if(v>prev+1e-3f && v<prev+.5f) up++; prev=v; }
  const int s3 = PlayheadSnaps(4000, true);
  printf("  reversed: %d steps left, %d right, %d snaps back to the right\n", down, up, s3);
  Check(eng->GetLoopReverse() && down>20 && up==0 && s3>=1, "in reverse it glides right to left and snaps back to the right");
  Tap(PLAY); for(int i=0;i<3000 && !eng->IsLoopPaused();i++) Wait(1); Wait(100);
  const float* l=led_pth[5]; const float* r=led_pth[6];
  Check(!eng->IsLoopPlaying() && l[0]==0.f && l[1]>.9f && fabsf(l[1]-r[1])<1e-3f && fabsf(l[2]-r[2])<1e-3f, "stopped: both lights steady green");
  const float a=l[1]; Wait(300);
  Check(fabsf(led_pth[5][1]-a)<1e-3f && fabsf(led_pth[6][1]-a)<1e-3f, "and they stay put");
}


static void SilentLoop(){
  printf("--- a loop peeled to silence: the knobs leave it ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  Tap(LOOP); Tap(Key(3)); Wait(1500); Tap(LOOP); Wait(2000);
  int slot=-1;
  Check(page->loop_picked_ && page->GetTrimTarget(&slot)==KidPage::TrimTarget::LOOP, "a loop just recorded: the trim knobs edit it");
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
  Check(eng->GetLoopLayersOn() == 1 && LoopHeard() && led_pth[KidPage::kPthPlay][1] > .5f, "a layer turned back on: the loop is back, lights and all");
  Wait(450); Tap(LOOP); Wait(500); Tap(LOOP); Wait(300);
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
  Check(DimBlue(o), "the other full keys are dim blue (controls-35; dim white before)");
  Wait(6000);
}

static void LoopOrSound(){
  printf("--- the knobs follow what you just made: CHOMPI's sound or the loop (controls-34) ---\n");
  PowerOn(false);
  Record(1300); KeepOn(3); Wait(2500);
  Tap(LOOP); Tap(Key(3)); Wait(1500); Tap(LOOP); Wait(2000);
  const float* c = led_pth[KidPage::kPthChompi];
  const float* y = led_pth[KidPage::kPthLoop];
  auto YellowLow = [&](){ float lo = 1.f; for(int i = 0; i < 1000; i++){ Wait(1); lo = fminf(lo, y[1]); } return lo; };
  int slot=-1;
  Check(eng->IsLoopPlaying() && eng->TempWaiting() && page->loop_picked_ && page->GetTrimTarget(&slot)==KidPage::TrimTarget::LOOP,
        "a loop just recorded: the knobs edit it, the sound stays on CHOMPI");
  float yhi = 0.f; for(int i = 0; i < 2000; i++){ Wait(1); yhi = fmaxf(yhi, y[1]); } // controls-41: an unsaved loop breathes
  Check(c[2] > 0.f && c[2] < .3f && c[1] < .1f && yhi > .6f, "yellow is lit, CHOMPI's blue dims (never green)");
  Record(1300);
  Check(BlueSoon(c) && c[1] < .5f && !page->loop_picked_ && page->GetTrimTarget(&slot)==KidPage::TrimTarget::TEMP, "a sound recorded: CHOMPI blue, the knobs edit it");
  Check(YellowLow() < .25f, "and yellow dims");
  Turn(1,3); Wait(100);
  Check(page->timing_on_ && page->timing_target_==KidEngine::DisplayTarget::TEMP, "and the trim display shows it");
  // controls-46: the take stopped the loop, and letting go brought it back.
  Check(eng->IsLoopPlaying() && LoopHeard(), "a CHOMPI hold over the loop: it plays again after the take");
  Wait(450); Tap(LOOP); Wait(500); Tap(LOOP); Wait(300);
  Check(eng->TempWaiting() && page->loop_picked_ && eng->GetLoopLayerCount() == 2, "a layer recorded: the knobs go to the loop; the sound isn't thrown away");
  const float ls0 = eng->GetLoopTrimStartFrac();
  Turn(1,8); Wait(100);
  Check(page->GetTrimTarget(&slot)==KidPage::TrimTarget::LOOP && eng->GetLoopTrimStartFrac() > ls0
        && page->timing_on_ && page->timing_target_==KidEngine::DisplayTarget::LOOP, "trim moves the loop that plays, and shows the loop");
  { const float t0 = eng->GetTempTrimStart(); Tap(CHOMPI); Wait(3500);
    Check(!page->loop_picked_ && page->GetTrimTarget(&slot)==KidPage::TrimTarget::TEMP && eng->GetTempTrimStart() == t0,
          "a CHOMPI tap and no key: its sound is back under the knobs");
    Turn(1,3); Wait(100);
    Check(eng->GetTempTrimStart() > t0 && fabsf(eng->GetLoopTrimStartFrac() - ls0) > 1e-4f, "knob 2 trims the sound, the loop keeps its trim"); }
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
  Check(!eng->SlotHasRecording(4) && !FileExists("kid_05.wav") && !FileExists("kid_undo.wav"),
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
  Check(!eng->SlotHasRecording(0) && !FileExists("kid_01.wav") && eng->TempWaiting() && BlueSoon(c), "the take waits on CHOMPI (blue), nothing saved");
  KeepOn(0);
  bool blink=false; for(int i=0;i<1200;i++){ Wait(1); if(Blue(k0)) blink=true; }
  Wait(1500);
  Check(eng->SlotHasRecording(0) && eng->GetTempOrigin() == 0 && FileExists("kid_01.wav") && blink, "CHOMPI, then a 1 s hold keeps it on the pad, and it stays on CHOMPI (controls-24)");
  Check(eng->GetTempOrigin() == 0 && Blue(k0), "the pad is lit blue, the sound on CHOMPI");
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
  auto Red = [&](){ bool red = false, green = false; for(int t = 0; t < 30; t++){ Wait(20); if(lp[0] > 0.f) red = true; if(lp[1] > 0.f) green = true; } return red && !green; };
  Tap(LOOP);
  Check(eng->IsLoopArmed() && Red(), "yellow at empty: armed, blinking red");
  Press(Key(7)); Wait(300); Release(Key(7)); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::RECORDING && lp[0] == 1.f && lp[1] == 0.f, "recording a fresh loop: solid red");
  Wait(700); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && lp[0] == 0.f && lp[1] > 0.f, "playing: yellow is green");
  Tap(LOOP); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING && lp[0] > 0.f && lp[1] == 0.f && lp[2] == 0.f, "a layer records: yellow is red, not green");
  Press(Key(9)); Wait(200); Release(Key(9)); Wait(1200); Tap(LOOP); Wait(300);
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
  printf("--- rolling tape: each level a step quieter by age, FIFO at 10 (controls-48) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 1 && fabsf(g[0] - 1.f) < 1e-4f, "a loop alone plays at full"); }
  for(int i = 0; i < 3; i++){ Tap(LOOP); Press(Key(9 + i)); Wait(200); Release(Key(9 + i)); Wait(1500); Tap(LOOP); Wait(300); }
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 4 && fabsf(g[3] - 1.f) < 1e-4f && fabsf(g[2] - .7071f) < 1e-3f && fabsf(g[0] - .3536f) < 1e-3f,
          "4 levels: the newest full, each older one 3 dB down (the first loop -9 dB)");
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
    Check(g[2] == 0.f && fabsf(g[1] - .5f) < 1e-3f && fabsf(g[0] - .3536f) < 1e-3f, "a muted layer is silent, the older ones keep their step"); }
  ToggleLayers({2});
  eng->SetLayerVol(1, .5f);
  { float g[10]; eng->LayerTargets(g);
    Check(fabsf(g[1] - .25f) < 1e-3f, "a layer's own volume scales its step"); }
  eng->SetLayerVol(1, 1.f);
  // An overdub pass fades the layer's own earlier pass (by 0.9, as before).
  { Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12));
    const size_t len = eng->loop_.Length();
    Wait((int)(len * 1000 / 48000) + 200); // one more pass with nothing played
    Tap(LOOP); Wait(100);
    const int16_t* m = eng->GetLoopLevelMem(eng->GetLoopLayerCount() - 1);
    int pk = 0; for(size_t j = 0; j < len * 2; j++) pk = std::max(pk, abs((int)m[j]));
    Check(eng->GetLoopLayerCount() == 5 && pk > 0, "a new layer recorded over two passes"); }
  // Fill to ten, the oldest muted: it's -27 dB, and an 11th pushes it out.
  while(eng->GetLoopLayerCount() < 10){ Tap(LOOP); Press(Key(10)); Wait(100); Release(Key(10)); Wait(400); Tap(LOOP); Wait(450); }
  { float g[10]; eng->LayerTargets(g);
    Check(eng->GetLoopLayerCount() == 10 && fabsf(20.f * log10f(g[0]) + 27.f) < .2f && g[9] == 1.f, "ten levels: the oldest about -27 dB"); }
  // A fading layer brought back: hold blue, tap it, turn black up.
  Press(PLAY); Wait(100); Tap(LayerKey(2)); Turn(5, 200); Wait(50);
  Check(fabsf(eng->GetLoopLayerGain(2) - 1.f) < 1e-3f && fabsf(eng->GetLayerMix(2) - 1.f) < 1e-3f,
        "a faded layer, picked under blue, comes back to full with knob 6 (and no further)");
  Release(PLAY); Wait(100);
  ToggleLayers({1});
  { const int on = eng->GetLoopLayersOn();
    int16_t* first = (int16_t*)eng->GetLoopLevelMem(0); const int16_t* second = eng->GetLoopLevelMem(1);
    const int16_t* mix = eng->loop_mix_mem_;
    Press(LOOP); Wait(60); Release(LOOP); Wait(2);
    Check(eng->GetLoopLayerCount() == 10 && eng->GetLoopLevelMem(0) == second && eng->GetLoopLevelMem(9) == mix
          && eng->loop_mix_mem_ == first && eng->GetLoopLayersOn() == on && !eng->GetLoopLayerOn(0),
          "an 11th: the oldest drops, the muted one is now oldest (still muted), the new layer takes the spare buffer");
    bool fading = false; for(int k = 0; k < eng->isr_count_; k++) if(eng->isr_mem_[k] == first) fading = eng->isr_target_[k] == 0.f;
    Check(fading && eng->LoopLocked(), "the dropped level glides out (no click), and nothing writes its buffer meanwhile");
    Wait(100);
    bool gone = true; for(int k = 0; k < eng->isr_count_; k++) if(eng->isr_mem_[k] == first) gone = false;
    Check(gone && !eng->LoopLocked() && eng->isr_count_ == 10, "then it's let go");
    Check(fabsf(eng->GetLayerMix(1) - .7071f) < 2e-3f, "the brought-back layer still ages: one step older, 3 dB down from full");
    Wait(1200); Tap(LOOP); Wait(300); }
  // The 11th (muted oldest) drops too, mute and all.
  { Tap(LOOP); Wait(150);
    Check(eng->GetLoopLayerCount() == 10 && eng->GetLoopLayerOn(0) && eng->GetLoopLayersOn() == 10, "a muted oldest level drops in its turn");
    Wait(1200); Tap(LOOP); Wait(300); }
  // Kept with ten levels and reopened: the tenth's volume and bend come back.
  eng->SetLayerVol(9, .4f); eng->SetLayerVol(0, 1.5f);
  eng->SetLayerBend(9, 2.f); eng->SnapLayerBend(9); Wait(100);
  KeepLoopOn(5); Wait(4000);
  Check(eng->GetSlotSource(5) == KidSlotSource::LOOP && FileExists("kid_06.lay"), "the loop kept on a key");
  Tap(CHOMPI); Press(Key(5)); Wait(60); Release(Key(5)); Wait(1500);
  { float g[10]; eng->LayerTargets(g);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == 10 && fabsf(eng->GetLayerVol(9) - .4f) < .02f
          && fabsf(eng->GetLayerVol(0) - 1.5f) < .02f && eng->GetLayerBend(9) == 2.f && fabsf(g[9] - .4f) < .02f,
          "reopened: ten levels, each with its volume, the tenth with its bend, at its age step"); }
  // A layers file from before controls-48 (version 2, nine levels, its
  // own fade): it comes back playing by age, its volumes as they were.
  { static FIL f; UINT n = 0; static KidLayerFileHeader h __attribute__((aligned(32)));
    bool ok = f_open(&f, "kid_06.lay", FA_READ) == FR_OK && f_read(&f, &h, sizeof(h), &n) == FR_OK && n == sizeof(h);
    const size_t lb = (size_t)h.length_frames * 4;
    std::vector<uint8_t> lv(lb * 9);
    ok = ok && f_lseek(&f, sizeof(h) + lb) == FR_OK && f_read(&f, lv.data(), (UINT)lv.size(), &n) == FR_OK && n == lv.size();
    f_close(&f);
    h.version = 2; h.count = 9; h.mask = 0x1ff; h.old_fade = .6f;
    for(int i = 0; i < 8; i++){ h.layer_vol[i] = h.layer_vol[i + 1]; h.bend[i] = h.bend[i + 1]; }
    h.layer_vol[3] = 151; h.layer_vol[8] = 0; h.bend[8] = 0;
    ok = ok && f_open(&f, "kid_06.lay", FA_WRITE | FA_CREATE_ALWAYS) == FR_OK
         && f_write(&f, &h, kKidLayerHdrV2, &n) == FR_OK && n == kKidLayerHdrV2
         && f_write(&f, lv.data(), (UINT)lv.size(), &n) == FR_OK && n == lv.size();
    f_close(&f);
    Check(ok, "(the key's layers file rewritten as a version 2 file)"); }
  Tap(CHOMPI); Press(Key(5)); Wait(60); Release(Key(5)); Wait(1500);
  { float g[10]; eng->LayerTargets(g);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == 9 && fabsf(eng->GetLayerVol(3) - 1.5f) < .01f
          && fabsf(g[0] - .0625f) < 1e-3f && fabsf(g[8] - 1.f) < 1e-4f && fabsf(g[3] - std::min(1.f, 1.5f * .17678f)) < 1e-3f,
          "a version 2 file reopens: nine levels by age, its own fade ignored, volumes kept"); }
}
static FSIZE_t FileSize(const char* n){ static FILINFO fi; return f_stat(n,&fi)==FR_OK ? fi.fsize : 0; }
static void LoopKeys(){
  printf("--- loop keys keep their layers and reopen ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  for(int i = 0; i < 2; i++){ Tap(LOOP); Press(Key(9 + i)); Wait(200); Release(Key(9 + i)); Wait(1500); Tap(LOOP); Wait(300); }
  ToggleLayers({1});
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLoopLayersOn() == 2 && !eng->GetLoopLayerOn(1), "a loop of 3 levels, the middle one muted");
  Turn(1, 8); Wait(100); // the loop just layered: the knobs are on it (controls-34)
  const size_t len = eng->loop_.Length(), sf = eng->GetLoopStartFrame(), ef = eng->loop_end_frame_;
  Check(sf > 0, "the loop picked and its start trimmed");
  std::vector<std::vector<int16_t>> lv(3);
  for(int i = 0; i < 3; i++) lv[i].assign(eng->GetLoopLevelMem(i), eng->GetLoopLevelMem(i) + len * 2);
  // The looper is locked while its levels are written.
  SendLoop(); Press(Key(6));
  { int t = 0; while(!(eng->store_active_ && eng->lay_store_) && t++ < 3000) Wait(1);
    const int n = eng->GetLoopLayerCount();
    Check(eng->LoopLocked(), "keeping the loop locks the looper while it's written");
    page->ToggleLoopRecord();
    Check(eng->GetLoopLayerCount() == n && eng->GetLoopState() == KidLoopState::PLAYING, "yellow does nothing until the layers are on the card"); }
  Release(Key(6)); Wait(3000);
  Check(eng->GetSlotSource(6) == KidSlotSource::LOOP && FileExists("kid_07.wav") && FileExists("kid_07.lay")
        && !FileExists("kid_07.lyt"), "CHOMPI, yellow, then a dark key, keeps the loop with a layers file");
  Check(FileSize("kid_07.lay") == sizeof(KidLayerFileHeader) + (FSIZE_t)3 * len * 4, "the layers file holds all 3 levels, muted ones too, whole");
  Check(!eng->LoopLocked(), "and the looper is free again");
  // A new loop replaces the old one in the looper.
  MuteAll(); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(600); Tap(LOOP); Wait(800);
  Check(eng->GetLoopLayerCount() == 1, "a new one-level loop in the looper");
  Record(1300); // a sound on CHOMPI: the reopened loop drops it
  // Reopen.
  { const uint32_t c0 = eng->LoopReopenCount();
    Tap(CHOMPI); Press(Key(6)); Wait(60); Release(Key(6)); Wait(2);
    Check(eng->IsLoopReopening() && page->reopen_key_ == (int)Key(6), "CHOMPI, then the loop key, starts reading it back (the blink travels to yellow)");
    Wait(300);
    Check(eng->LoopReopenCount() == c0 + 1, "and it lands in the looper"); }
  Check(!eng->IsLoopReopening() && eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 3
        && eng->GetLoopLayersOn() == 2 && !eng->GetLoopLayerOn(1), "the loop is back with its 3 levels, the middle one still muted");
  { bool same = eng->loop_.Length() == len;
    for(int i = 0; i < 3 && same; i++){ const int16_t* m = eng->GetLoopLevelMem(i);
      for(size_t f = 0; f < len * 2 && same; f += 31) same = m[f] == lv[i][f]; }
    Check(same, "every level comes back exactly as kept"); }
  Check(eng->GetLoopStartFrame() == sf && eng->loop_end_frame_ == ef, "with its trim");
  Check(page->loop_picked_ && eng->TempWaiting(), "the knobs are on the loop; the sound on CHOMPI stays (controls-34)");
  ToggleLayers({1});
  Check(eng->GetLoopLayersOn() == 3, "a muted layer can be brought back");
  Tap(LOOP); Press(Key(13)); Wait(200); Release(Key(13)); Wait(1200); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 4, "and a new layer goes on top");
  // Save back over the key (2 s).
  KeepLoopOver(6); Wait(3000);
  Check(FileSize("kid_07.lay") == sizeof(KidLayerFileHeader) + (FSIZE_t)4 * len * 4 && !FileExists("kid_undo.lay"), "saving it back keeps 4 levels; the old ones are gone (no undo)");
  // A plain tap on the key plays the mix (it doesn't reopen).
  { const int n = eng->GetLoopLayerCount(); Tap(Key(6)); Wait(300);
    Check(!eng->IsLoopReopening() && eng->GetLoopLayerCount() == n, "a plain tap on a loop key just plays it"); }
  // A loop key from before controls-26 (no layers file) reopens as one level.
  f_unlink("kid_07.lay");
  const size_t mix = eng->GetSlotMeta(6).file_frames;
  Tap(CHOMPI); Tap(Key(5)); Wait(100); // pick something else first
  Tap(CHOMPI); Tap(Key(6)); Wait(800);
  Check(eng->IsLoopPlaying() && eng->GetLoopLayerCount() == 1 && eng->loop_.Length() == mix,
        "an old loop key (no layers file) reopens as its mix, one level");
  // A sound kept over a loop key deletes its layers file.
  ClearWaiting(); Record(1300); KeepOver(6); Wait(2500);
  Check(eng->GetSlotSource(6) == KidSlotSource::MIC && !FileExists("kid_07.lay"), "a sound kept over a loop key leaves no layers file");
  Check(!FileExists("kid_log.txt"), "no kid_log.txt is written (logging off since the PR 6 merge)");
}

// controls-35 (Dec 5, Steve: "ok"): per-key, a green pad is the loop that
// plays, at the next bar; a second tap stops it. Keys are dim blue (a
// sound) or dim green (a loop), not white.
static void LoopPads(){
  printf("--- per-key: a green pad is the loop that plays ---\n");
  PowerOn(true);
  Record(1300); KeepOn(0); Wait(2500); ClearWaiting(); Wait(300);
  const float* p0 = led_smt[KidPage::led_map[Key(0)]];
  const float* p5 = led_smt[KidPage::led_map[Key(5)]];
  const float* p6 = led_smt[KidPage::led_map[Key(6)]];
  Check(DimBlue(p0), "per-key at rest: a pad with a sound is dim blue");
  Tap(LOOP); Press(Key(0)); Wait(200); Release(Key(0)); Wait(1500); Tap(LOOP); Wait(800);
  KeepLoopOn(5); Wait(3000);
  Check(eng->GetSlotSource(5) == KidSlotSource::LOOP && eng->GetLoopPad() == 5, "the kept loop is pad 6's");
  Wait(20);
  Check(FullGreen(p5), "its pad is bright green while it plays");
  // A new loop, not on a pad yet: a green pad never swaps it out.
  MuteAll(); Wait(450); Tap(LOOP); Press(Key(0)); Wait(150); Release(Key(0)); Wait(900); Tap(LOOP); Wait(800);
  const int n = eng->GetLoopLayerCount();
  Tap(Key(5)); Wait(1500);
  Check(eng->GetLoopSwitchSlot() < 0 && !eng->IsLoopReopening() && eng->GetLoopPad() < 0
        && eng->GetLoopLayerCount() == n, "a new loop isn't swapped out: the green pad plays its mix over it");
  KeepLoopOn(6); Wait(3000);
  Check(eng->GetLoopPad() == 6, "kept on pad 7, it's that pad's loop");
  Wait(20);
  Check(DimGreen(p5) && FullGreen(p6), "the other loop pad is dim green, the playing one bright");
  // Swap at the next bar.
  { const int32_t bar = eng->LoopBar();
    Tap(Key(5)); Wait(5);
    Check(eng->GetLoopSwitchSlot() == 5 && eng->IsLoopPlaying() && eng->GetLoopPad() == 6, "a tap on pad 6: it waits, the loop plays on");
    int on = 0, off = 0, t = 0; bool same_bar = true;
    while(eng->GetLoopSwitchSlot() == 5 && t++ < 5000){ Wait(1); if(!(t % 50)){ if(FullGreen(p5)) on++; else if(p5[1] == 0.f) off++; } if(eng->GetLoopSwitchSlot() == 5 && eng->LoopBar() != bar) same_bar = false; }
    Check(on > 0 && off > 0, "the waiting pad blinks green");
    Check(same_bar && t > 20, "the swap waits for the next bar"); }
  Wait(800);
  Check(eng->GetLoopPad() == 5 && eng->IsLoopPlaying() && page->loop_picked_, "then pad 6's loop plays (and the knobs are on it)");
  Wait(20);
  Check(FullGreen(p5) && DimGreen(p6), "pad 6 bright, pad 7 dim");
  // The same pad again: stop, and again: play.
  Tap(Key(5)); Wait(800);
  Check(eng->GetLoopPad() == 5 && !eng->IsLoopPlaying(), "a tap on the playing pad stops it");
  Check(DimGreen(p5), "and its pad goes dim");
  Tap(Key(5)); Wait(100);
  Check(eng->IsLoopPlaying() && eng->GetLoopPad() == 5, "another tap plays it again");
  // A tap on the waiting pad calls the swap off.
  Tap(Key(6)); Tap(Key(6)); Wait(3000);
  Check(eng->GetLoopSwitchSlot() < 0 && eng->GetLoopPad() == 5, "a second tap on the waiting pad calls the swap off");
  // A layer: the loop isn't the pad's any more, so it isn't swapped out.
  Wait(450); Tap(LOOP); Wait(450); Tap(Key(6)); Wait(50);
  Check(eng->GetLoopSwitchSlot() < 0, "while a layer records, a green pad just plays its mix");
  Press(Key(0)); Wait(150); Release(Key(0)); Wait(600); Tap(LOOP); Wait(500);
  Tap(Key(6)); Wait(2500);
  Check(eng->GetLoopSwitchSlot() < 0 && eng->GetLoopPad() == 5 && !eng->IsLoopReopening(), "with a layer added it isn't swapped out either");
  Tap(Key(5)); Wait(800);
  Check(!eng->IsLoopPlaying(), "its own pad still stops it");
  // After a CHOMPI tap: dim blue and dim green, not white.
  Tap(CHOMPI); { int g = 0, b = 0; for(int i = 0; i < 600; i++){ Wait(1); if(!(i % 20)){ if(DimGreen(p6)) g++; if(DimBlue(p0)) b++; } }
    Check(g > 0 && b > 0, "after a CHOMPI tap, loop keys show dim green and sound keys dim blue"); }
  Wait(3000);
  // Chromatic: a green key plays the loop's mix, as before.
  hw.toggle = false; Wait(200);
  Check(!eng->GetPerKeyMode(), "(chromatic)");
  Tap(Key(6)); Wait(2500);
  Check(eng->GetLoopSwitchSlot() < 0 && eng->GetLoopPad() == 5 && !eng->IsLoopReopening(), "chromatic: a loop key doesn't swap the loop");
  Tap(CHOMPI); { int g = 0; for(int i = 0; i < 600; i++){ Wait(1); if(!(i % 20) && DimGreen(p6)) g++; }
    Check(g > 0, "chromatic, after a CHOMPI tap: the loop key dim green too"); }
}

// controls-35 (Dec 5, Steve: "long press selects"): under yellow a quick
// tap on a layer key mutes it, a long press picks it, and knob 6 pressed
// then sets that layer's own volume.
static void LayerVol(){
  printf("--- a long press on a layer key picks it for its own volume ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2, "(a loop and one layer)");
  Press(PLAY); Wait(100);
  // controls-45 (Steve Dec 10: "switch short and long wrt mute and
  // select"): a quick tap picks, a long press mutes.
  Press(LayerKey(1)); Wait(30);
  Check(page->sel_layer_ < 0 && eng->GetLoopLayerOn(1), "a quick tap waits for its release");
  Release(LayerKey(1)); Wait(20);
  Check(page->sel_layer_ == 1 && eng->GetLoopLayerOn(1), "then picks the layer and mutes nothing");
  Tap(LayerKey(1)); Wait(20);
  Check(page->sel_layer_ < 0, "tapping the picked layer again lets it go");
  Press(LayerKey(1)); Wait(700);
  Check(!eng->GetLoopLayerOn(1) && page->sel_layer_ < 0, "a long press mutes it and picks nothing");
  Wait(100);
  { const float* c1 = led_smt[KidPage::led_map[LayerKey(1)]];
    Check(c1[0] > c1[1] && c1[1] > 0.f && c1[2] == 0.f, "the muted layer's key is amber"); }
  Release(LayerKey(1)); Wait(20);
  Check(!eng->GetLoopLayerOn(1), "letting go leaves it muted");
  Press(LayerKey(1)); Wait(700); Release(LayerKey(1)); Wait(20);
  Check(eng->GetLoopLayerOn(1), "another long press brings it back");
  Tap(LayerKey(0)); Wait(100);
  Check(page->sel_layer_ == 0 && eng->GetLoopLayerOn(0) && eng->GetLoopLayerOn(1), "a tap picks the first loop");
  { const float* c0 = led_smt[KidPage::led_map[LayerKey(0)]]; const float* c1 = led_smt[KidPage::led_map[LayerKey(1)]];
    Check(c0[0] == 0.f && c0[1] > c0[2] && c0[1] > 0.f && c1[0] == c1[1] && c1[1] > 0.f, "the picked layer is green, the other white"); }
  Check(page->loop_picked_, "the knobs are on the loop");
  const float lv = eng->GetLoopVolTarget();
  const float g1 = eng->GetLoopLayerGain(1);
  // controls-47 ("Drop both"): blue held, a plain turn of knob 6.
  // controls-48: knob 6 sets the layer's level as heard, 0 to full.
  Check(fabsf(eng->GetLayerMix(0) - .7071f) < .001f, "(the first loop, one layer older, plays 3 dB down)");
  Turn(5, -40); Wait(50);
  Check(fabsf(eng->GetLayerMix(0) - .307f) < .02f && fabsf(eng->GetLayerVol(1) - 1.f) < .001f
        && eng->GetLoopVolTarget() == lv, "blue held, layer picked: knob 6 sets just that layer's level");
  Check(fabsf(eng->GetLoopLayerGain(1) - g1) < .001f && fabsf(eng->GetLoopLayerGain(0) - eng->GetLayerMix(0)) < .001f,
        "the layer plays at its new level, the other as it was");
  Turn(5, 140); Wait(50);
  Check(fabsf(eng->GetLayerMix(0) - 1.f) < .001f && fabsf(eng->GetLoopLayerGain(0) - 1.f) < .001f, "up to full, never past it");
  Turn(5, -30); Wait(50);
  Release(PLAY); Wait(100);
  Check(page->sel_layer_ < 0 && fabsf(eng->GetLayerMix(0) - .7f) < .02f, "letting go of blue ends the pick; the layer keeps its level");
  { const float l0 = eng->GetLayerVol(0), v = eng->GetLoopVolTarget();
    Press(KNOB6_SW); Wait(50); Turn(5, -10); Release(KNOB6_SW); Wait(100);
    Check(eng->GetLayerVol(0) == l0 && eng->GetLoopVolTarget() == v, "press and turn on knob 6 no longer sets a layer's or the loop's volume");
    Turn(5, 10); Wait(50); }
  { Press(PLAY); Wait(100); const float l0 = eng->GetLayerVol(0), v = eng->GetLoopVolTarget();
    Turn(5, -10); Wait(50);
    Check(eng->GetLayerVol(0) == l0 && eng->GetLoopVolTarget() < v - .05f, "blue held, nothing picked: knob 6 is the loop's volume");
    Turn(5, 10); Wait(50); Release(PLAY); Wait(100); }
  // Kept and reopened: the layer keeps its volume.
  KeepLoopOn(4); Wait(3000);
  Check(eng->GetSlotSource(4) == KidSlotSource::LOOP, "(kept on a key)");
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(page->sel_layer_ < 0, "a new layer ends the pick: knob 6 is the whole loop's again");
  Tap(CHOMPI); Press(Key(4)); Wait(60); Release(Key(4)); Wait(800);
  Check(eng->GetLoopLayerCount() == 2 && fabsf(eng->GetLayerMix(0) - .7f) < .02f && fabsf(eng->GetLayerVol(1) - 1.f) < .02f,
        "a kept loop comes back with each layer's level");
  // A layer can go silent, and holding knob 6 puts it back.
  Press(PLAY); Wait(100); Tap(LayerKey(1));
  Turn(5, -100); Wait(50);
  Check(eng->GetLayerVol(1) < .005f && eng->GetLoopLayerGain(1) < .005f, "a layer can go silent");
  Press(KNOB6_SW); Wait(3300); Release(KNOB6_SW); Wait(100);
  Check(page->sel_layer_ == 1 && fabsf(eng->GetLayerVol(1) - 1.f) < .001f, "holding knob 6 puts the picked layer back to 1");
  Release(PLAY); Wait(100);
  Check(page->sel_layer_ < 0, "letting go of blue ends the pick");
}

// controls-36 (Dec 5, Steve: "Do that"): each layer's effects are its
// own, played live, and kept with the loop.
static void LayerFx(){
  printf("--- each layer keeps its own effects, live (controls-36) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_, "(a loop and one layer, the knobs on it)");
  Turn(3, 40); Wait(1500);
  const float e1 = eng->GetLayerFx(1, 0);
  Check(e1 > .1f && eng->GetLayerFx(0, 0) == 0.f, "knob 4: the newest layer's echo");
  { bool any = false; for(auto& a : ldel) if(a.l || a.r) { any = true; break; }
    Check(eng->lbus_on_ && eng->lbus_lvl_ > .05f && any, "the loop's echo rings with it"); }
  ToggleLayers({1}); Wait(1500);
  Check(eng->lbus_target_ == 0.f, "a muted layer sends nothing to the echo");
  ToggleLayers({1}); Wait(200);
  // Blue held, a tap picks the first loop: knob 4 is on it while blue stays held.
  Press(PLAY); Wait(100); Tap(LayerKey(0)); Wait(100);
  Check(page->sel_layer_ == 0 && fabsf(page->fx_amount_pos_[0]) < 1e-4f && page->fx_page_ == 0, "a picked layer: knob 4 shows its own effects (none)");
  for(int t = 0; t < kFxLofi; t++){ Tap(KNOB4_SW); Wait(50); }
  Wait(50);
  Turn(3, 40); Wait(1500);
  Check(page->fx_page_ == kFxLofi && eng->GetLayerFx(0, kFxLofi) > .1f && eng->GetLayerFx(1, kFxLofi) == 0.f && fabsf(eng->GetLayerFx(1, 0) - e1) < 1e-4f,
        "a tap on knob 4 and a turn: lo-fi on that layer only, the other keeps its echo");
  Check((eng->isr_fx_[0].on & 1) && !(eng->isr_fx_[1].on & 1), "and it plays on that layer");
  const float dt = eng->GetDelayTime();
  Press(KNOB4_SW); Wait(3300); Release(KNOB4_SW); Wait(100);
  Check(eng->GetLayerFx(0, kFxLofi) == 0.f && page->fx_page_ == 0 && fabsf(eng->GetLayerFx(1, 0) - e1) < 1e-4f && eng->GetDelayTime() == dt,
        "holding knob 4 resets that layer's effects, and only those");
  for(int t = 0; t < kFxFilter; t++){ Tap(KNOB4_SW); Wait(50); }
  Wait(50);
  Turn(3, -20); Wait(200);
  const float f0 = eng->GetLayerFx(0, kFxFilter);
  Check(page->fx_page_ == kFxFilter && f0 < .4f, "the filter turned down on the first loop");
  Release(PLAY); Wait(100);
  Check(page->sel_layer_ < 0 && page->fx_page_ == 0 && fabsf(page->fx_amount_pos_[0] - e1) < .005f,
        "letting go of blue: knob 4 is back on the newest layer");
  // Kept: the key plays the loop as heard, effects and all.
  KeepLoopOn(4); Wait(3000);
  Check(eng->GetSlotSource(4) == KidSlotSource::LOOP && !eng->mix_job_, "(kept on a key)");
  { const size_t len = eng->loop_.Length(), a = eng->loop_start_frame_, b = eng->loop_end_frame_;
    std::vector<int16_t> dry(len * 2); eng->MixdownLoop(dry.data());
    static FIL f; UINT br = 0; std::vector<int16_t> w((b - a) * 2);
    bool ok = f_open(&f, "kid_05.wav", FA_READ) == FR_OK && f_lseek(&f, 44) == FR_OK
              && f_read(&f, w.data(), (UINT)(w.size() * 2), &br) == FR_OK && br == w.size() * 2;
    f_close(&f);
    size_t diff = 0; for(size_t i = 0; i < w.size(); i++) if(abs(w[i] - dry[a * 2 + i]) > 64) diff++;
    printf("  kept mix: %zu of %zu samples differ from the dry layers\n", diff, w.size());
    Check(ok && diff > w.size() / 10, "the kept mix has the layers' effects in it"); }
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(page->sel_layer_ < 0 && eng->GetLoopLayerCount() == 3 && page->fx_page_ == 0 && fabsf(page->fx_amount_pos_[0]) < 1e-4f,
        "a new layer starts dry, and knob 4 is on it");
  Tap(CHOMPI); Press(Key(4)); Wait(60); Release(Key(4)); Wait(800);
  printf("  reopened: echo %.3f (was %.3f), filter %.3f (was %.3f)\n", eng->GetLayerFx(1, 0), e1, eng->GetLayerFx(0, kFxFilter), f0);
  Check(eng->GetLoopLayerCount() == 2 && fabsf(eng->GetLayerFx(1, 0) - e1) < .005f && fabsf(eng->GetLayerFx(0, kFxFilter) - f0) < .005f
        && eng->GetLayerFx(0, 0) == 0.f, "a kept loop comes back with each layer's effects");
  Check(page->loop_picked_ && fabsf(page->fx_amount_pos_[0] - e1) < .005f, "and knob 4 shows its newest layer's");
}

static void FxStack(){
  printf("--- knob 4: echo, warble, reverb, lo-fi, filter; CHOMPI stacks them (controls-37) ---\n");
  PowerOn(false);
  Record(1300); Wait(2500);
  Check(!page->loop_picked_ && page->fx_page_ == kFxEcho, "(a take on CHOMPI, knob 4 on the echo)");
  Turn(3, 30); Wait(300);
  Check(eng->GetFxAmount(kFxEcho) > .1f && eng->fx_echo_on_, "the echo is up");
  Tap(KNOB4_SW); Wait(100);
  Check(page->fx_page_ == kFxWarble && eng->fx_echo_on_ && eng->GetFxAmount(kFxEcho) > .1f, "a tap: the warble page, and the echo keeps playing");
  Turn(3, 30); Wait(300);
  Tap(KNOB4_SW); Wait(100);
  Check(page->fx_page_ == kFxReverb && fabsf(page->fx_amount_pos_[kFxReverb]) < 1e-4f, "a second tap: the reverb page, its own amount (none)");
  Turn(3, 40); in_amp = .3f; Press(Key(0)); Wait(400); Release(Key(0)); in_amp = 0; Wait(600);
  printf("  CHOMPI as played: echo %.2f warble %.2f reverb %.2f\n", eng->fx_cur_[kFxEcho], eng->fx_cur_[kFxWarble], eng->fx_cur_[kFxReverb]);
  Check(eng->fx_cur_[kFxEcho] > .1f && eng->fx_cur_[kFxWarble] > .1f && eng->fx_cur_[kFxReverb] > .1f && eng->fx_rev_on_,
        "all three play at once on CHOMPI's sound");
  { // The reverb is its own: the echo's line and the reverb both hold sound.
    bool any = false; for(auto& a : del) if(a.l || a.r) { any = true; break; }
    Check(any, "the echo rings with the reverb"); }
  Tap(KNOB4_SW); Wait(50); Tap(KNOB4_SW); Wait(100);
  Check(page->fx_page_ == kFxFilter, "two more taps: the filter (lo-fi skipped past)");
  Tap(KNOB4_SW); Wait(100);
  Check(page->fx_page_ == kFxEcho && fabsf(page->fx_amount_pos_[kFxEcho] - eng->GetFxAmount(kFxEcho)) < 1e-4f, "and round to the echo, as it was");
  // Hold-and-rotate on the reverb page does nothing (the echo's time stays).
  Tap(KNOB4_SW); Wait(50); Tap(KNOB4_SW); Wait(100);
  { const float dt = eng->GetDelayTime(), res = eng->GetFilterRes(), wd = eng->GetWarbleDepth();
    Press(KNOB4_SW); Wait(100); Turn(3, 10); Wait(100); Release(KNOB4_SW); Wait(100);
    Check(eng->GetDelayTime() == dt && eng->GetFilterRes() == res && eng->GetWarbleDepth() == wd, "the reverb page has no hold-and-turn setting"); }
  // Keeping bakes them all, then knob 4 is back to none on every page.
  const uint32_t b0 = eng->BakeCount();
  KeepOn(0); Wait(4000);
  bool none = true; for(int p = 0; p < kFxPages; p++) if(fabsf(eng->GetFxAmount(p) - KidEngine::FxNeutral(p)) > 1e-4f) none = false;
  Check(eng->BakeCount() == b0 + 1 && none && !eng->FxIsOn(), "keeping bakes every effect into the sound, then all are none");
}

static void LoopReverb(){
  printf("--- a loop layer's reverb: the loop's own (controls-37) ---\n");
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Wait(450); Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_, "(a loop and one layer, the knobs on it)");
  for(int t = 0; t < kFxReverb; t++){ Tap(KNOB4_SW); Wait(50); }
  Turn(3, 40); Wait(1500);
  Check(page->fx_page_ == kFxReverb && eng->GetLayerFx(1, kFxReverb) > .1f && eng->GetLayerFx(0, kFxReverb) == 0.f, "the newest layer's reverb, on its own");
  int k1 = -1; for(int k = 0; k < eng->isr_count_; k++) if(eng->isr_mem_[k] == eng->GetLoopLevelMem(1)) k1 = k;
  Check(k1 >= 0 && (eng->isr_fx_[k1].on & 16) && eng->lrev_on_ && eng->lrev_target_ > .1f, "it sends into the loop's reverb, which rings");
  ToggleLayers({1}); Wait(1500);
  Check(eng->lrev_target_ == 0.f, "a muted layer sends nothing to the reverb");
  ToggleLayers({1}); Wait(300);
  // Kept: the mixdown borrows the loop's reverb, and the key plays it.
  KeepLoopOn(4); Wait(3000);
  Check(eng->GetSlotSource(4) == KidSlotSource::LOOP && !eng->mix_job_, "(kept on a key)");
  { const size_t len = eng->loop_.Length(), a = eng->loop_start_frame_, b = eng->loop_end_frame_;
    std::vector<int16_t> dry(len * 2); eng->MixdownLoop(dry.data());
    static FIL f; UINT br = 0; std::vector<int16_t> w((b - a) * 2);
    bool ok = f_open(&f, "kid_05.wav", FA_READ) == FR_OK && f_lseek(&f, 44) == FR_OK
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
  Send(); Press(Key(24));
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

// controls-23: auto loop. The loop length comes from the beat in the key
// presses, rounded to whole beats, whatever the tempo knob says.
static size_t AutoLoopTake(const int* at_ms, int n, int tap_ms, bool long_tail){
  PowerOn(false);
  Turn(2, long_tail ? 100 : -100); // the synth short (or long)
  Tap(LOOP); Wait(200);
  int t = 0;
  for(int i = 0; i < n; i++){
    if(at_ms[i] > t){ Wait(at_ms[i] - t); t = at_ms[i]; }
    Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40;
  }
  if(tap_ms > t) Wait(tap_ms - t);
  Press(LOOP); Wait(60); Release(LOOP); Wait(3000);
  return eng->IsLoopPlaying() ? eng->loop_.Length() : 0;
}
static void AutoLoop(){
  printf("--- auto loop: the loop fits the beat played ---\n");
  const int even[] = {0, 500, 1000, 1500};
  size_t L = AutoLoopTake(even, 4, 2150);
  printf("  4 notes every 0.5 s, tap at 2.15 s: loop %.3f s, beat %.3f s\n", L/48000.f, eng->loop_bf_/48000.f);
  Check(fabsf(L/48000.f - 2.f) < .03f, "a late tap: the loop is cut back to 4 beats (2 s), not the knob's 100 BPM");
  L = AutoLoopTake(even, 4, 1830);
  printf("  tap early at 1.83 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 2.f) < .03f, "an early tap: the loop records on to 4 beats");
  const int sloppy[] = {0, 470, 1040, 1480, 2030, 2460, 3050, 3480};
  L = AutoLoopTake(sloppy, 8, 4120);
  printf("  8 sloppy notes, tap at 4.12 s: loop %.3f s, beat %.3f s\n", L/48000.f, eng->loop_bf_/48000.f);
  Check(fabsf(L/48000.f - 4.f) < .06f, "sloppy playing still finds the beat: 8 beats");
  const int fast[] = {0, 300, 600, 900, 1200, 1500, 1800, 2100};
  L = AutoLoopTake(fast, 8, 2480);
  printf("  8 notes every 0.3 s (200 BPM), tap at 2.48 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 2.4f) < .03f, "a fast beat, off the knob's range, works too");
  const int again[] = {0, 600, 1200, 1800, 2380};
  L = AutoLoopTake(again, 5, 2440);
  printf("  4 beats of 0.6 s, beat 1 played again at 2.38 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 2.4f) < .03f, "playing the first key again as you close doesn't add a beat");
  { const size_t a = (size_t)(2.36f * 48000), b = L; float pk = 0;
    for(size_t f = a; f < b; f++) pk = fmaxf(pk, fabsf(eng->loop_.mem[f * 2] / 32768.f));
    printf("  loop end after the re-played note: peak %.4f\n", pk);
    Check(pk < .02f, "and the re-played note is faded out of the loop's end"); }
  const int one[] = {0};
  L = AutoLoopTake(one, 1, 1300);
  printf("  one note, yellow let go at 1.36 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 1.36f) < .02f, "one note: the loop is where the tap was");
  // Same take twice with a long synth tail: closed early (recorded on to
  // the beat, nothing to wrap) and closed late (cut back, tail wrapped).
  // The starts differ by exactly the wrapped tail.
  const int ring[] = {0, 500, 1000, 1500};
  std::vector<int16_t> early;
  L = AutoLoopTake(ring, 4, 1830, true);
  early.assign(eng->loop_.mem, eng->loop_.mem + 9600 * 2);
  L = AutoLoopTake(ring, 4, 2150, true);
  // controls-32: only the first 40 ms wraps, fading out (a note still
  // ringing used to hang over beat 1 on every pass).
  float diff = 0, err = 0, after = 0;
  const size_t w = 1920;
  for(size_t f = 0; f < 4800; f++){
    const float d = (eng->loop_.mem[f*2] - early[f*2]) / 32768.f, t = eng->loop_.mem[(L+f)*2] / 32768.f;
    if(f < w){ diff = fmaxf(diff, fabsf(d)); err = fmaxf(err, fabsf(d - t * (float)(w - f) / (float)(w + 1))); }
    else after = fmaxf(after, fabsf(d)); }
  printf("  cut back with a ringing tail: loop %.3f s, start changed by %.4f, off the faded tail by %.4f, after 40 ms %.4f\n", L/48000.f, diff, err, after);
  Check(fabsf(L/48000.f - 2.f) < .03f && diff > .001f && err < .002f, "a note ringing past the end fades out over the start");
  Check(after < .0005f, "and nothing of it is left after 40 ms");
  // controls-32: whole bars.
  Check(KidEngine::BarBeats(1.2f) == 1 && KidEngine::BarBeats(2.4f) == 2 && KidEngine::BarBeats(3.2f) == 4 && KidEngine::BarBeats(5.5f) == 4
        && KidEngine::BarBeats(6.1f) == 8 && KidEngine::BarBeats(7.f) == 8 && KidEngine::BarBeats(11.f) == 12, "loop lengths round to 1, 2, 4 beats or whole bars");
  const int seven[] = {0, 500, 1000, 1500, 2000, 2500, 3000};
  L = AutoLoopTake(seven, 7, 3500);
  printf("  7 notes every 0.5 s, tap at 3.5 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 4.f) < .03f, "7 beats played: the loop records on to 8 (two bars)");
  const int five[] = {0, 500, 1000, 1500, 2000};
  L = AutoLoopTake(five, 5, 2500);
  printf("  5 notes every 0.5 s, tap at 2.5 s: loop %.3f s\n", L/48000.f);
  Check(fabsf(L/48000.f - 2.f) < .03f, "5 beats played: the loop is cut back to one bar");
  const float e0 = eng->GetLoopTrimEndFrac(); // just recorded: the knobs on it
  Turn(2, -10);
  printf("  knob 3: picked %d, end %.3f -> %.3f\n", (int)page->loop_picked_, e0, eng->GetLoopTrimEndFrac());
  Check(page->loop_picked_ && eng->GetLoopTrimEndFrac() > e0, "knob 3 still trims the auto loop");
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
  // On the CHOMPI: a sloppy first take.
  PowerOn(false);
  Turn(2, -100); // the synth short
  const float* lp = led_pth[8];
  Tap(LOOP); Wait(200);
  const int at[] = {0, 560, 1000, 1440, 2000, 2500, 3000, 3500};
  { int t = 0;
    for(int i = 0; i < 8; i++){ if(at[i] > t){ Wait(at[i] - t); t = at[i]; } Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40; }
    Wait(3950 - t); }
  const uint32_t c0 = eng->GetAutoBeatCount();
  Press(LOOP); Wait(60); Release(LOOP);
  bool flash = false;
  for(int i = 0; i < 400 && !flash; i++){ Wait(1); if(lp[1] == 1.f) flash = true; }
  Wait(1000);
  printf("  first take: loop %.3f s, beat %.3f s, straightened %u\n", eng->loop_.Length() / sr, eng->loop_bf_ / sr, eng->GetAutoBeatCount() - c0);
  Check(eng->IsLoopPlaying() && eng->GetAutoBeatCount() == c0 + 1, "a wobbly first take is put on the beat when it closes");
  Check(flash, "yellow flashes bright green when it does");
  { const int16_t* m = eng->loop_.mem;
    const int d0 = AbOnset(m, 0, 4800, 300);
    const int a = AbOnset(m, (size_t)(.45f * sr), (size_t)(.6f * sr), 300) - d0;
    const int b = AbOnset(m, (size_t)(1.3f * sr), (size_t)(1.6f * sr), 300) - d0;
    const float g = eng->loop_bf_ * .5f;
    printf("  2nd note at %.4f s (played .56), 4th at %.4f s (played 1.44); grid %.4f / %.4f\n", a / sr, b / sr, roundf(a / g) * g / sr, roundf(b / g) * g / sr);
    Check(a > 0 && a / sr > .505f && a / sr < .53f && b / sr > 1.47f && b / sr < 1.495f, "the late and the early note are now 15 ms off, not 60"); }
  // A layer, played late: left as played (controls-32, first take only).
  const int16_t* base = eng->GetLoopLevelMem(0);
  std::vector<int16_t> base_copy(base, base + eng->loop_.Length() * 2);
  Tap(LOOP); // layering
  { const double want = 1.06 * sr; int t = 0; // half a beat + 60 ms
    while(!(eng->loop_pos_ >= want && eng->loop_pos_ < want + 200) && t++ < 6000) Wait(1); }
  const size_t o = (size_t)eng->loop_pos_;
  Press(Key(12)); Wait(40); Release(Key(12));
  Wait(2000); Tap(LOOP); Wait(300);
  { const int16_t* lay = eng->GetLoopLevelMem(1);
    const int x = AbOnset(lay, (size_t)(o - 4800), (size_t)(o + 4800), 300);
    printf("  layer hit pressed at %.4f s, heard at %.4f s\n", o / sr, x / sr);
    Check(eng->GetAutoBeatCount() == c0 + 1, "a layer isn't straightened");
    Check(x >= (int)o && x - (int)o < 600, "its hit stays where it was played");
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
  const int at[] = {0, 560, 1000, 1440, 2000, 2500, 3000, 3500};
  int t = 0;
  for(int i = 0; i < 8; i++){ if(at[i] > t){ Wait(at[i] - t); t = at[i]; } Press(Key(7 + (i % 3))); Wait(40); Release(Key(7 + (i % 3))); t += 40; }
  Wait(3950 - t);
  Press(LOOP); Wait(60); Release(LOOP); Wait(1200);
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
  Check(eng->SlotHasRecording(2) && eng->GetTempOrigin() == 2, "one tap, then a dark key: kept there");
  Record(1800);
  const size_t lb = eng->temp_.Length();
  Send(); Tap(Key(2)); Wait(500);
  Check(eng->GetTempOrigin() == 2 && eng->temp_.Length() == la,
        "one tap, then a quick tap on the lit key: it comes to CHOMPI (the unkept take is gone)");
  // The take on CHOMPI breathes at rest; after a tap the dark keys glow
  // faintly and steadily (save here), and CHOMPI blinks.
  { Record(1200); const float* d = led_smt[KidPage::led_map[Key(9)]];
    float lo = 1.f, hi = 0.f;
    Send(); for(int i = 0; i < 1000; i++){ Wait(1); lo = fminf(lo, d[2]); hi = fmaxf(hi, d[2]); }
    Check(lo > .08f && hi < .16f && hi - lo < .01f && d[0] == 0.f, "after a tap, a dark key glows a faint steady blue");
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
  Check(!page->store_pending_, "controls-46: CHOMPI holds a kept, unchanged sound: a lit key press just brings");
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
  printf("--- controls-40: loop stop, nothing lost, short takes, knobs ---\n");
  const float* c = led_pth[KidPage::kPthChompi];
  const float* y = led_pth[KidPage::kPthLoop];
  // A CHOMPI hold over a playing loop stops it and records the mic.
  PowerOn(false);
  Turn(2, -100);
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && LoopHeard(), "a loop plays");
  in_amp=.3f; Press(CHOMPI); Wait(1100);
  Check(eng->IsRecording() && eng->record_source_ == KidRecordSource::MIC, "a CHOMPI hold over the loop records the mic, not the loop");
  Check(eng->IsLoopPaused(), "and the loop has stopped");
  Wait(300);
  { const double lp0 = eng->loop_pos_;
    Release(CHOMPI); in_amp=0; Wait(5);
    const double st = (double)eng->loop_start_frame_;
    Check(eng->TempWaiting() && eng->IsLoopPlaying() && eng->loop_pos_ - st < 48000. * .02 && lp0 - st > 48000. * .05,
          "controls-46: letting go keeps the take and the loop comes back, from the top"); }
  Wait(300);
  Check(eng->IsLoopPlaying() && LoopHeard() && eng->loop_speed_eff_ > .99f && !eng->loop_quick_stop_, "it plays on at full speed");
  Tap(PLAY); Wait(700);
  Check(eng->IsLoopPaused() && eng->loop_speed_eff_ <= 0.f, "blue still stops it");
  { const double lp1 = eng->loop_pos_;
    Press(CHOMPI); Wait(1300); Release(CHOMPI); Wait(300);
    Check(eng->IsLoopPaused() && eng->loop_pos_ == lp1, "a hold over a stopped loop leaves it stopped where it was"); }
  Tap(PLAY); Wait(700);
  Check(eng->IsLoopPlaying() && LoopHeard(), "blue brings it back");
  ArmHF(); Wait(100);
  Check(eng->IsHandsFreeArmed() && eng->preroll_source_ == KidRecordSource::RESAMPLE, "hands-free over a loop still resamples it (no mic)");
  Tap(CHOMPI); Wait(100);

  // controls-41: no undo. A take thrown off CHOMPI is gone.
  PowerOn(false);
  Record(1300);
  const size_t la = eng->temp_.Length();
  Record(1800);
  Check(eng->TempWaiting() && eng->temp_.Length() != la, "a new take replaces the unkept one");
  const size_t lb = eng->temp_.Length();
  Tap(CHOMPI);
  Check(!SawOrange(Key(0), 1000), "after a CHOMPI tap the first dark key isn't orange");
  Tap(Key(0)); Wait(1500);
  Check(eng->SlotHasRecording(0) && eng->slots_[0].Length() == lb, "a tap on it saves the take there");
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
    Check(lo < .1f && y[0] > .5f && y[2] > .5f, "turning knob 1 (resting) flashes yellow white"); }
  Wait(400);
  { Tap(CHOMPI); Tap(Key(20)); Wait(2000); // CHOMPI empty, the sample has nothing
    Wait(3500); }

  // Auto beat strength: hold yellow + knob 1.
  PowerOn(false);
  Turn(2, -100);
  const size_t len = SloppyLoop();
  const std::vector<int16_t> straight(eng->loop_.mem, eng->loop_.mem + len * 2);
  Check(eng->GetAutoBeatCount() > 0 && fabsf(eng->GetBeatStrength() - .75f) < 1e-4f, "a sloppy take is put on the beat at 75%");
  // controls-44: on yellow (it was blue + knob 1 until controls-43).
  Press(LOOP); Wait(100); Turn(0, -100); Wait(100);
  Check(eng->GetBeatStrength() == 0.f && !eng->IsSongBusy(), "hold yellow + knob 1 down: auto beat off, and the long hold starts no song");
  Wait(200);
  Check(!SameAs(eng->loop_.mem, straight), "the take plays as it was played");
  Turn(0, 75); Wait(200); Release(LOOP); Wait(200);
  Check(fabsf(eng->GetBeatStrength() - .75f) < .011f && SameAs(eng->loop_.mem, straight) && eng->IsLoopPlaying()
        && eng->GetLoopLayerCount() == 1 && !eng->IsLoopRecording(),
        "back up to 75%: straightened again; letting go of yellow didn't tap it");
  Press(LOOP); Wait(100); Turn(0, -100); Wait(100); Release(LOOP); Wait(300);
  KeepLoopOn(5); Wait(3500);
  { static FIL f; static KidLayerFileHeader h __attribute__((aligned(32))); UINT br = 0;
    const FRESULT fo = f_open(&f, "kid_06.lay", FA_READ); FRESULT fr = FR_OK; if(fo == FR_OK){ fr = f_read(&f, &h, sizeof h, &br); f_close(&f); }
    const bool ok = fo == FR_OK && fr == FR_OK && br == sizeof h;
    Check(ok && h.beat_str == 1, "the strength is kept with the loop (off)"); }

  // A loop key's bring drops an unkept loop (controls-41: no undo).
  Wait(450);
  for(int i = 0; i < 1; i++){ Tap(LOOP); Press(Key(12)); Wait(200); Release(Key(12)); Wait(1500); Tap(LOOP); Wait(300); }
  Check(eng->GetLoopLayerCount() == 2 && eng->LoopChanged(), "a layer on the kept loop: not on its key as it is");
  Tap(CHOMPI); Tap(Key(5)); Wait(4000);
  Check(!FileExists("kid_undo.lay") && eng->GetLoopLayerCount() == 1 && eng->GetLoopPad() == 5 && !eng->LoopChanged(),
        "CHOMPI, then its key: the key's loop comes back; the unkept layer is gone");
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
  Tap(CHOMPI); Tap(Key(0)); Wait(600);
  const float* c = led_pth[KidPage::kPthChompi];
  snprintf(w, sizeof w, "%s: CHOMPI, then key 1: its sound is on CHOMPI (blue)", m);
  Check(eng->GetTempOrigin() == 0 && Blue(c), w);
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
  Tap(CHOMPI); Tap(Key(1)); Wait(600);
  Turn(1, 6); Wait(300);
  Tap(CHOMPI); Tap(Key(0)); Wait(600);
  Check(eng->GetSlotTrimStart(1) == o1 && eng->GetTempOrigin() == 0, "unsaved edits are dropped when another key goes on CHOMPI");
  Tap(CHOMPI); Tap(Key(1)); Wait(600);
  Check(fabsf(eng->GetTempTrimStart() - o1) < 1e-6f, "and picking key 2 again starts from its saved sound");
  Turn(1, 6); Wait(300);
  Record(1300);
  Check(eng->GetTempOrigin() != 1 && eng->GetSlotTrimStart(1) == o1, "a new recording replaces the copy; key 2 is untouched");
  // Saving a copy on a dark key duplicates it.
  Tap(CHOMPI); Tap(Key(1)); Wait(600);
  KeepOn(6); Wait(2500);
  Check(eng->SlotHasRecording(6) && eng->slots_[6].Length() == eng->slots_[1].Length() && eng->SlotHasRecording(1), "a copy kept on a dark key makes a second key with that sound");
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
  Press(PLAY); Wait(100); Turn(5, -20); Release(PLAY); Wait(60);
  printf("  loop volume %.2f -> %.2f\n", v0, eng->GetLoopVolTarget());
  Check(eng->GetLoopVolTarget() < v0 - .1f && fabsf(page->master_vol_ - .7f) < 1e-3f, "hold yellow + turn knob 6: the loop gets quieter, the volume stays");
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1, "and letting go starts no layer");
  // A take on CHOMPI: the effect is on it, and keeping it bakes it in.
  Check(eng->fx_on_loop_, "and the effect is on it");
  Record(1300); Wait(2500);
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
  Turn(3, 30); Wait(100);
  Check(eng->FxIsOn(), "knob 4 turns the echo up");
  KeepOn(0); Wait(3000);
  printf("  kept: window %.3f s, baked %.3f s\n", win / 48000.f, eng->slots_[0].Length() / 48000.f);
  Check(eng->BakeCount() == b0 + 1 && eng->SlotHasRecording(0), "keeping bakes the echo into the sound");
  Check(eng->slots_[0].Length() > win + 4800 && eng->slot_meta_[0].start_trim == 0.f && eng->slot_meta_[0].end_trim == 0.f, "with its echo tail, trims opened");
  Check(!eng->FxIsOn() && fabsf(page->fx_amount_pos_[page->fx_page_] - KidEngine::FxNeutral(page->fx_page_)) < 1e-4f, "and knob 4 goes back to none, so it isn't heard twice");
  // A layer: the knobs move to the loop, and knob 4 to its newest layer,
  // whose echo is its own, live: nothing is baked (controls-36).
  if(eng->IsLoopPaused()){ Tap(PLAY); Wait(600); } // controls-40: the take stopped it
  Tap(LOOP); Wait(500); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 2 && page->loop_picked_ && eng->fx_on_loop_, "a layer recorded: the knobs and the effect are on the loop");
  const int16_t* m0 = eng->GetLoopLevelMem(0);
  const int16_t* m1 = eng->GetLoopLevelMem(1);
  std::vector<int16_t> before0(m0, m0 + eng->loop_.Length() * 2), before1(m1, m1 + eng->loop_.Length() * 2);
  const uint32_t b1 = eng->BakeCount();
  Check(fabsf(page->fx_amount_pos_[0]) < 1e-4f, "knob 4 shows the new layer's echo: none yet");
  Turn(3, 30); Wait(500);
  printf("  layer echo %.2f, first loop's %.2f\n", eng->GetLayerFx(1, 0), eng->GetLayerFx(0, 0));
  Check(eng->BakeCount() == b1 && eng->GetLayerFx(1, 0) > .05f && eng->GetLayerFx(0, 0) == 0.f, "knob 4 turns up the new layer's echo, not the first loop's");
  Tap(CHOMPI); Tap(Key(0)); Wait(2000);
  bool changed = false;
  for(size_t f = 0; f < before0.size() && !changed; f++) changed = m0[f] != before0[f] || m1[f] != before1[f];
  Check(!page->loop_picked_ && !eng->fx_on_loop_ && eng->BakeCount() == b1 && !changed, "picking a sound bakes nothing into the loop");
  Check(!eng->FxIsOn() && eng->IsLoopPlaying() && eng->GetLayerFx(1, 0) > .05f && eng->lbus_on_, "the layer's echo still plays, knob 4 is CHOMPI's (none)");
  { const float* ch = led_pth[KidPage::kPthChompi]; int off=0; Wait(3500);
    for(int i=0;i<1200;i++){ Wait(1); if(!Blue(ch)) off++; }
    Check(off == 0, "a kept sound back on CHOMPI: solid blue, no blink"); }
  // A CHOMPI hold: no red before 0.6 s, then a 0.4 s fade to full red at
  // 1 s, as it records (Steve: "fade starts at 0.6s"). The loop paused, so
  // it records the mic, not the loop.
  Tap(PLAY); Wait(1500);
  { const float* ch = led_pth[KidPage::kPthChompi]; float top=0.f;
    in_amp=.3f; Press(CHOMPI); for(int i=0;i<150;i++){ Wait(1); top=fmaxf(top, ch[0]); } Release(CHOMPI); in_amp=0;
    for(int i=0;i<1000;i++){ Wait(1); top=fmaxf(top, ch[0]); }
    Check(top == 0.f && !eng->IsRecording(), "a CHOMPI tap: no red, nothing recorded");
    Wait(3500); top=0.f;
    in_amp=.3f; Press(CHOMPI); for(int i=0;i<590;i++){ Wait(1); top=fmaxf(top, ch[0]); }
    Wait(210); const float mid = ch[0]; Wait(230); const bool full = ch[0] > .5f && ch[2] == 0.f && eng->IsRecording();
    // controls-33 (Steve: 4): while recording, the red follows the mic.
    in_amp=.003f; Wait(1000); const float quiet = ch[0];
    in_amp=.6f; Wait(70); const float loud = ch[0];
    Release(CHOMPI); in_amp=0; Wait(300);
    printf("  recording red: quiet %.2f, loud %.2f\n", quiet, loud);
    Check(quiet < .3f && quiet > .1f && loud > .9f, "recording: CHOMPI's red follows the mic, a dim glow when quiet");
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
  printf("--- CHOMPI, then yellow, sends the loop out; a loop key comes back to yellow (controls-41) ---\n");
  PowerOn(false);
  Turn(2, -100); // the synth short
  Record(1300); // a take waits on CHOMPI
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->TempWaiting() && page->loop_picked_, "a loop and a take on CHOMPI, the knobs on the loop");
  const float* y = led_pth[KidPage::kPthLoop];
  const float* c = led_pth[KidPage::kPthChompi];
  // CHOMPI opens the window; yellow 2 s later turns it to the loop and
  // starts it over: 3 s from the yellow tap.
  Wait(450); Tap(CHOMPI); Wait(2000);
  Check(!page->send_loop_ && page->now_ < page->select_armed_until_, "CHOMPI tapped: its window is open, for its take");
  Press(LOOP); Wait(60); Release(LOOP); Wait(10);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1 && page->send_loop_
        && page->select_armed_until_ - page->now_ > 2900, "then yellow: the window is the loop's, 3 s from the tap, and no layer starts");
  { bool crisp = true; int flips = 0; bool was = y[1] > .5f; float cb = 0.f, cg = 0.f;
    for(int i = 0; i < 1200; i++){ Wait(1); if(y[1] > .01f && y[1] < .99f) crisp = false; const bool on = y[1] > .5f; if(on != was) flips++; was = on;
      cb = fmaxf(cb, c[2]); cg = fmaxf(cg, c[1]); }
    Check(crisp && flips >= 4, "yellow blinks green, crisp and quick");
    Check(cb > 0.f && cb < .3f && cg < .1f, "CHOMPI stays dim blue (its take isn't the one going)"); }
  Wait(1200);
  Check(page->now_ < page->select_armed_until_ && page->send_loop_, "2.5 s after yellow, still open");
  Press(Key(10)); Wait(20);
  Check(y[1] > .9f, "a dark key: the blink leaves yellow");
  Wait(40); Release(Key(10));
  { bool green = false; for(int i = 0; i < 1500; i++){ Wait(1); const float* k = led_smt[KidPage::led_map[Key(10)]]; if(k[1] > .9f && k[0] == 0.f && k[2] < .5f) green = true; }
    Check(green, "and the key fills green"); }
  Wait(1500);
  Check(eng->GetSlotSource(10) == KidSlotSource::LOOP && eng->TempWaiting() && eng->IsLoopPlaying(), "the loop is kept there; the take stays on CHOMPI");
  KeepOn(12); Wait(2500);
  Check(eng->GetSlotSource(12) == KidSlotSource::MIC, "CHOMPI, then a key, still sends CHOMPI's take, not the loop");
  SendLoop(); Hold(Key(12), 1500); Wait(1500);
  Check(eng->GetSlotSource(12) == KidSlotSource::MIC, "CHOMPI, yellow, then 1.5 s on a lit key: nothing moves");
  KeepLoopOver(12); Wait(3000);
  Check(eng->GetSlotSource(12) == KidSlotSource::LOOP, "a 2 s hold writes the loop over it");
  SendLoop(); Wait(200); Tap(LOOP); Wait(100);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == 1 && page->now_ >= page->select_armed_until_,
        "yellow again closes the send, no layer");
  // A muted layer goes out with the loop, and stays muted under a new layer (controls-45).
  Wait(450); Tap(LOOP); Press(Key(9)); Wait(200); Release(Key(9)); Wait(1200); Tap(LOOP); Wait(450);
  ToggleLayers({1});
  Check(eng->GetLoopLayerCount() == 2 && !eng->GetLoopLayerOn(1), "a layer, muted");
  SendLoop(); Wait(10);
  Check(eng->GetLoopLayerCount() == 2 && !eng->GetLoopLayerOn(1) && eng->GetLoopLayerOn(0) && page->send_loop_,
        "CHOMPI, yellow: the muted layer stays");
  Wait(3500);
  Tap(LOOP); Wait(100);
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLoopState() == KidLoopState::OVERDUBBING, "one tap: a layer starts over it at once");
  Wait(400);
  Check(eng->GetLoopLayerCount() == 3 && eng->GetLoopLayerOn(0) && !eng->GetLoopLayerOn(1) && eng->GetLoopLayerOn(2), "a moment later the muted layer is still there, muted");
  Tap(LOOP); Wait(450);
  // Stopped: CHOMPI, yellow sends it.
  Tap(PLAY); Wait(1500);
  SendLoop(); Wait(10);
  Check(eng->IsLoopPaused() && eng->GetLoopLayerCount() == 3 && page->send_loop_ && page->now_ < page->select_armed_until_,
        "stopped: CHOMPI, yellow opens the send and keeps the loop");
  Tap(Key(16)); Wait(3000);
  Check(eng->GetSlotSource(16) == KidSlotSource::LOOP, "and a dark key takes it");
  // A loop key comes back to yellow.
  Tap(PLAY); Wait(500);
  Record(1300);
  Check(!page->loop_picked_, "a new take: the knobs on CHOMPI");
  Tap(CHOMPI); Press(Key(10)); Wait(60); Release(Key(10)); Wait(20);
  Check(y[0] + y[1] + y[2] < .05f, "CHOMPI, then a loop key: yellow waits for the blink");
  { float top = 0.f, cg = 0.f; for(int i = 0; i < 700; i++){ Wait(1); top = fmaxf(top, y[1]); cg = fmaxf(cg, c[1]); }
    Check(top > .9f && cg < .1f, "the blink travels to yellow, not CHOMPI"); }
  Wait(1500);
  Check(!eng->IsLoopReopening() && page->loop_picked_ && eng->TempWaiting(), "back in the looper with the knobs on it; the take stays on CHOMPI");
  // Layering when yellow comes after CHOMPI: the layer ends and is kept,
  // and the window turns to the loop.
  Wait(450); Tap(LOOP); Wait(600);
  Check(eng->GetLoopState() == KidLoopState::OVERDUBBING, "a layer recording");
  const int n = eng->GetLoopLayerCount();
  Press(Key(9)); Wait(200); Release(Key(9)); Wait(200);
  Tap(CHOMPI); Tap(LOOP); Wait(10);
  Check(eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == n && page->send_loop_,
        "CHOMPI, yellow while layering: the layer is kept and the send opens");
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
  printf("--- two yellow taps clear a stopped loop (controls-41) ---\n");
  PowerOn(false);
  Turn(2, -100);
  const float* y = led_pth[KidPage::kPthLoop];
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  Check(eng->IsLoopPlaying() && eng->LoopUnkept(), "a loop, not kept");
  // Playing: two quick taps start a layer and stop it (Steve: "Clear only when stopped").
  { const int n = eng->GetLoopLayerCount();
    Wait(450); Tap(LOOP); Press(Key(9)); Wait(40); Release(Key(9)); Tap(LOOP); Wait(20);
    Check(!eng->IsLoopEmpty() && eng->GetLoopState() == KidLoopState::PLAYING && eng->GetLoopLayerCount() == n + 1,
          "playing: two quick taps start a layer and stop it, kept; the loop stays"); }
  // Stopped: the first tap waits, the second clears.
  Tap(PLAY); Wait(1500);
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(20);
  Check(eng->IsLoopEmpty() && eng->GetLoopLayerCount() == 0 && !page->loop_picked_, "stopped: two quick taps clear it, the knobs off it");
  Wait(800);
  Check(eng->IsLoopEmpty() && !eng->IsLoopArmed(), "and no new loop arms");
  { float top = 0.f; for(int i = 0; i < 2500; i++){ Wait(1); top = fmaxf(top, y[0] + y[1] + y[2]); }
    Check(top < .01f, "yellow goes dark"); }
  // Kept on a key, stopped, then cleared: the key keeps it.
  Tap(LOOP); Press(Key(7)); Wait(300); Release(Key(7)); Wait(800); Tap(LOOP); Wait(800);
  KeepLoopOn(4); Wait(3000);
  Check(eng->GetSlotSource(4) == KidSlotSource::LOOP, "kept on a key");
  Tap(PLAY); Wait(1500);
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(20);
  Check(eng->IsLoopEmpty() && eng->GetSlotSource(4) == KidSlotSource::LOOP, "cleared: the key still has it");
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
  printf("--- yellow pulses on each beat of the playing loop (controls-33) ---\n");
  static const int at[4] = {0, 500, 1000, 1500};
  AutoLoopTake(at, 4, 2150);
  Wait(1000);
  const float* y = led_pth[KidPage::kPthLoop];
  float lo = 1.f, hi = 0.f; int rises = 0; float prev = y[1];
  for(int i = 0; i < 2000; i++){ Wait(1); lo = fminf(lo, y[1]); hi = fmaxf(hi, y[1]); if(y[1] > prev + .2f) rises++; prev = y[1]; }
  printf("  just recorded: yellow green %.2f..%.2f, %d pulses in 2 s\n", lo, hi, rises);
  // controls-41: not on a key yet, so yellow breathes under the pulses.
  Check(eng->IsLoopPlaying() && page->loop_picked_ && lo < .12f && hi > .95f && rises >= 3 && rises <= 5,
        "just recorded, the knobs on it: yellow lit, breathing (unsaved), a pulse on each beat (controls-34)");
  Tap(CHOMPI); Wait(3500); // the knobs back on CHOMPI's side; the window closes
  lo = 1.f; hi = 0.f; rises = 0; prev = y[1];
  for(int i = 0; i < 2000; i++){ Wait(1); lo = fminf(lo, y[1]); hi = fmaxf(hi, y[1]); if(y[1] > prev + .3f) rises++; prev = y[1]; }
  printf("  after a CHOMPI tap: yellow green %.2f..%.2f, %d pulses in 2 s\n", lo, hi, rises);
  Check(eng->IsLoopPlaying() && !page->loop_picked_ && lo < .25f && hi > .8f && rises >= 3 && rises <= 5,
        "a CHOMPI tap: yellow dim, still a pulse on each beat (0.5 s)");
  Tap(PLAY); Wait(1500);
  rises = 0; prev = y[1]; for(int i = 0; i < 2000; i++){ Wait(1); if(y[1] > prev + .2f) rises++; prev = y[1]; }
  Check(rises == 0, "paused: no pulse (only the slow unsaved breath)");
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
  Check(eng->SlotLong(3) && FileExists("kid_04.wav") && !FileExists("kid_tk.wav"), "kept on a key: its file is renamed, not copied");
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
  // Brought to CHOMPI and sent to another key: copied from the card.
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  Check(eng->TempLong() && strcmp(eng->temp_file_, "kid_04.wav")==0, "one tap and the long key: CHOMPI plays its file");
  KeepOn(8); Wait(4000);
  Check(eng->SlotLong(8) && FileExists("kid_09.wav") && eng->slot_meta_[8].file_frames==ff, "sent to another key, it's copied on the card");
  // With an effect: baked from the card, the trims open.
  Tap(CHOMPI); Tap(Key(8)); Wait(300);
  Turn(3, 30); Wait(300);
  const uint32_t bc = eng->BakeCount();
  KeepOn(10); Wait(8000);
  printf("  baked long key: %.2f s, bakes %u->%u, trim %.3f, fx %d\n", eng->slot_meta_[10].file_frames/48000.f, bc, eng->BakeCount(), eng->slot_meta_[10].start_trim, (int)eng->FxIsOn());
  Check(eng->BakeCount()==bc+1 && eng->SlotLong(10) && eng->slot_meta_[10].start_trim==0.f && !eng->FxIsOn(),
        "kept with an effect, it's baked in as it's written, and the knob goes back to none");
  // The copy overwrites its own key: the old file is moved aside first.
  Tap(CHOMPI); Tap(Key(3)); Wait(300);
  Turn(1, 3); Wait(100); // controls-46: an edit, so a hold can write it back
  KeepOver(3); Wait(4000);
  Check(eng->SlotLong(3) && FileExists("kid_04.wav") && FileExists("kid_old.wav"), "a long copy saved over its own key");
}
static void Song(){
  printf("--- the song: hold yellow 1 s (controls-41; three taps in controls-38) ---\n");
  PowerOn(false);
  { const float* y = led_pth[KidPage::kPthLoop];
    Press(LOOP); Wait(300); const float early = y[0];
    Wait(450); const float fill = y[0]; const bool not_yet = !eng->IsSongRecording();
    Release(LOOP); Wait(60);
    printf("  yellow red at 0.3 s %.2f, at 0.75 s %.2f\n", early, fill);
    Check(early == 0.f && fill > .3f && fill < .8f && not_yet, "a yellow hold: no red before 0.5 s, then red fills in");
    Check(!eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::EMPTY, "let go before 1 s: nothing (no song, no loop armed)"); }
  Wait(500);
  Press(LOOP); Wait(1050);
  Check(eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::EMPTY, "held 1 s: the song records, no loop armed");
  Release(LOOP); Wait(60);
  Check(eng->IsSongRecording(), "letting go keeps it recording");
  { const float* y = led_pth[KidPage::kPthLoop]; bool red=false, white=false;
    for(int i=0;i<60;i++){ Wait(20); if(y[0]>.9f && y[1]==0.f) red=true; if(y[0]>.5f && y[1]>.5f && y[2]>.5f) white=true; }
    Check(red && white, "yellow goes red and white by turns while the song records"); }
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
  Check(!eng->IsSongRecording() && !eng->IsLoopEmpty(), "three quick yellow taps don't record the song any more (nor clear a playing loop)");
  Tap(LOOP); Wait(3500);
  // A hold during a layer: the layer ends and is kept, then the song records.
  Wait(450); Press(LOOP); Wait(60); Release(LOOP); Wait(800);
  Check(eng->GetLoopState()==KidLoopState::OVERDUBBING, "(a layer recording)");
  { const int n = eng->GetLoopLayerCount();
    Wait(450); Press(LOOP); Wait(1050); Release(LOOP); Wait(60);
    Check(eng->IsSongRecording() && eng->GetLoopState()==KidLoopState::PLAYING && eng->GetLoopLayerCount()==n,
          "holding yellow over a layer: the layer is kept, the song records"); }
  Hold(LOOP, 300);
  Check(!eng->IsSongRecording(), "a yellow tap ends the song");
  Wait(1500);
  Check(eng->SongLandedCount()==2 && eng->TempWaiting(), "and it lands on CHOMPI");
}
static void LoopBreath(){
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
  Check(eng->SlotLong(3) && FileExists("kid_04.wav"), "(a long sound kept on a key)");
  ClearWaiting(); Wait(300);
  f_unlink("kid_04.wav");
  { const float* k = led_smt[KidPage::led_map[Key(3)]]; int on = 0, off = 0;
    Press(Key(3)); for(int i = 0; i < 1400; i += 20){ Wait(20); if(RedOnly(k)) on++; else if(Dark(k)) off++; } Release(Key(3)); Wait(800);
    printf("  missing file: key red %d, off %d\n", on, off);
    Check(on > 5 && off > 5, "a key whose sound won't load blinks red slowly"); }
  // No card at boot: every key blinks red where the smile would be.
  memset(g_card.data(), 0, g_card.size());
  f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work);
  f_mount(nullptr, "", 0); f_mount(&fs, "", 1);
  delete page; delete eng; eng = new KidEngine(); page = new KidPage();
  hw.toggle = false; hw.batt_level = Hardware::HIGH;
  page->Init(eng, &hw);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data()); eng->SetLoopEchoMem(ldel.data(), mdel.data(), &lrev);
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
    Check(k1[0] > .9f && k1[1] < .3f && k1[2] < .05f, "knob 1's light is red up there"); }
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
    Check(amber && sp <= 4.0001f && sp > 4.f * powf(2.f, -1.f/12.f) && fabsf(pp - roundf(pp)) < .01f,
          "per-key: a note a click up to the last note under 4x, still on a note, then amber"); }
  // chromatic, pitched, from the card: an octave up only if it fits in 2x
  PowerOn(false);
  hz = 300.f; ArmHF(); Wait(500); in_gen = ToneAt; in_n = 0; Wait(8500);
  Check(eng->lt_spill_ && RedOnly(NoteLed(62)) && RedKeys() == 1, "past 7 s, onto the card, the sung D's key is still red");
  Wait(500); Tap(CHOMPI); in_gen = nullptr; Wait(1500); hz = 220.f;
  { float base = 0; const bool pitched = eng->GetGuideBaseMidi(&base);
    const float home = eng->GetSpeedMagnitude();
    Turn(0, 1); Wait(20); const bool amber = Amber(led_pth[KidPage::kPthKnob1]); Wait(300);
    printf("  long D from the card: pitched %d, home %.4f, after a click up %.4f\n", (int)pitched, home, eng->GetSpeedMagnitude());
    Check(eng->TempLong() && pitched && home < 1.f && fabsf(eng->GetSpeedMagnitude() - 2.f * home) < .002f && !amber,
          "a long D (home under 1x) still goes up an octave from the card");
    Turn(0, 1); Wait(20);
    Check(Amber(led_pth[KidPage::kPthKnob1]), "and no further");
    // backwards mirrors it: a home under 1x has all six places
    Wait(600); Turn(0, -2); Wait(400);
    Check(fabsf(eng->GetSpeedMagnitude() - home / 2.f) < .002f && !eng->GetReverse(), "two clicks down: an octave below home");
    Turn(0, -1); Wait(400);
    Check(fabsf(eng->GetSpeedMagnitude() - home / 2.f) < .002f && eng->GetReverse(), "then backwards, an octave below");
    Turn(0, -1); Wait(400);
    Check(fabsf(eng->GetSpeedMagnitude() - home) < .002f && eng->GetReverse(), "backwards at home");
    Turn(0, -1); Wait(20); const bool amb2 = Amber(led_pth[KidPage::kPthKnob1]); Wait(400);
    printf("  long D backwards up an octave: %.4f\n", eng->GetSpeedMagnitude());
    Check(fabsf(eng->GetSpeedMagnitude() - 2.f * home) < .002f && eng->GetReverse() && !amb2, "backwards an octave up, from the card too");
    Turn(0, -1); Wait(20);
    Check(Amber(led_pth[KidPage::kPthKnob1]), "and no further: amber at the backwards end");
    Wait(600); }
  ClearWaiting(); Wait(600);
}
// controls-43: the live note (chromatic only).
static const float* NoteLed(int midi){ for(int sw = 7; sw <= 31; sw++) if(KidPage::key_map[sw] == midi) return led_smt[KidPage::led_map[sw]]; return nullptr; }
static int RedKeys(){ int n = 0; for(int sw = 7; sw <= 31; sw++) if(RedOnly(led_smt[KidPage::led_map[sw]])) n++; return n; }
// Blue flashes on one key over ms (counts blue-on edges).
static int BlueFlashes(int midi, int ms){ const float* c = NoteLed(midi); int n = 0; bool was = false;
  for(int i = 0; i < ms; i += 10){ const bool b = Blue(c); if(b && !was) n++; was = b; Wait(10); } return n; }
// controls-43 (Steve Dec 9: "we just want to swap quickly (avoiding any
// artifacts) not glide"): octave clicks on chromatic keys jump, with a
// 10 ms crossfade; per-key semitone clicks still slide.
static float MaxJump(const std::vector<float>& v, size_t a, size_t b){ float m = 0; for(size_t i = a + 1; i < b && i < v.size(); i++) m = fmaxf(m, fabsf(v[i] - v[i-1])); return m; }
static void OctaveSnap43(){
  printf("--- controls-43: octave clicks jump (a 10 ms crossfade), no slide ---\n");
  PowerOn(false);
  Record(1300); // 220 Hz
  int c4 = -1; for(int sw = 7; sw <= 31; sw++) if(KidPage::key_map[sw] == 60) c4 = sw;
  std::vector<float> out; cap = &out;
  Press((uint16_t)c4); Wait(400);
  const float home = eng->GetSpeedMagnitude();
  size_t t0 = out.size();
  Turn(0, 1); Wait(1);
  printf("  1 ms after an octave click: knob speed %.4f (target %.4f)\n", eng->speed_glide_, 2.f * home);
  Check(fabsf(eng->speed_glide_ - 2.f * home) < 1e-4f, "an octave click jumps to the new speed at once (no slide through the notes)");
  Wait(100);
  const float before = MaxJump(out, t0 - 9600, t0), during = MaxJump(out, t0, t0 + 1440), after = MaxJump(out, t0 + 2400, out.size());
  printf("  largest sample step: before %.4f, at the jump %.4f, after %.4f\n", before, during, after);
  Check(during <= after * 1.1f + 1e-4f, "no click: the crossfade's steps are no bigger than the new pitch's own");
  // the backwards flip, down from an octave below
  Turn(0, -2); Wait(300);
  Check(!eng->GetReverse() && fabsf(eng->GetSpeedMagnitude() - home / 2.f) < .001f, "(an octave below home)");
  t0 = out.size();
  Turn(0, -1); Wait(1);
  Check(eng->speed_glide_ < 0.f && fabsf(eng->speed_glide_ + home / 2.f) < 1e-4f, "the backwards flip jumps too: no stop and wind back");
  Wait(100);
  { const float d = MaxJump(out, t0, t0 + 1440), a = MaxJump(out, t0 + 2400, out.size()), b = MaxJump(out, t0 - 9600, t0);
    printf("  backwards flip: largest step before %.4f, at the flip %.4f, after %.4f\n", b, d, a);
    Check(d <= fmaxf(a, b) * 1.1f + 1e-4f, "and no click at the flip"); }
  Release((uint16_t)c4); Wait(300); cap = nullptr;
  // an A (home over 1x): backwards stops at home, under 2x
  Turn(0, -1); Wait(300);
  Check(eng->GetReverse() && fabsf(eng->GetSpeedMagnitude() - home) < .001f, "an A: backwards at home");
  Turn(0, -1); Wait(20);
  Check(Amber(led_pth[KidPage::kPthKnob1]) && fabsf(eng->GetSpeedMagnitude() - home) < .001f, "and no octave up backwards (it would pass 2x): amber");
  Wait(600);
  ClearWaiting(); Wait(600);
  // per-key semitones still slide
  PowerOn(true);
  Record(1300);
  Turn(0, 1); Wait(1);
  Check(fabsf(eng->speed_glide_ - eng->GetSpeedMagnitude()) > 1e-3f, "per-key: a semitone click still slides (about 40 ms)");
  Wait(300);
}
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
  printf("--- controls-46: holds over a lit key only write something new ---\n");
  PowerOn(false);
  Record(1300); KeepOn(2); Wait(500);
  Record(1600); KeepOn(4); Wait(500);
  const size_t l2 = eng->slots_[2].Length(), l4 = eng->slots_[4].Length();
  Check(l2 > 0 && l4 > 0 && l2 != l4, "two kept sounds");
  Check(!page->ChompiUnsaved(), "kept: CHOMPI doesn't breathe");
  // A kept, unchanged sound on CHOMPI: a long press on a lit key brings.
  KeepOver(2); Wait(500);
  Check(eng->slots_[2].Length() == l2 && eng->GetTempOrigin() == 2 && !page->ChompiUnsaved(),
        "a 2 s hold on a lit key, CHOMPI unchanged: it just brings, nothing written");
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
  Press(PLAY); Wait(100); Tap(LayerKey(1));
  Check(page->sel_layer_ == 1, "(the layer picked with a tap, blue still held)");
  { const float lv = page->enc_values_[4];
    Turn(4, 20); Wait(50);
    const float mid = eng->GetLayerBend(1);
    Check(mid > 1.05f && mid < 1.4f && !eng->LayerBent(0) && page->enc_values_[4] == lv,
          "blue held, layer picked: a plain turn bends that layer freely, the loop's speed untouched");
    Turn(4, 80); Wait(50);
    // The big knob's lights follow the picked layer while blue is held.
    { bool follows = false;
      for(int t = 0; t < 40 && !follows; t++){ Wait(16); const float yp = eng->GetLayerPosition(1), lp = eng->GetLoopPosition();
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
    for(int t = 0; t < 40 && !loop_led; t++){ Wait(16); const float yp = eng->GetLayerPosition(1), lp = eng->GetLoopPosition();
      if(lp > .25f && lp < .75f && CircDist(yp, lp) > .2f) loop_led = fabsf(led_pth[6][1] - lp) < .1f; }
    Check(loop_led, "blue let go: the lights follow the whole loop again"); }
  { const float v = page->enc_values_[4];
    Turn(4, 3); Wait(50);
    Check(eng->GetLayerBend(1) == 2.f && page->enc_values_[4] != v, "blue let go: a turn is the loop's speed, the bend stays");
    Turn(4, -3); Wait(50); }
  // Backwards: turn down past the slow end.
  Press(PLAY); Wait(100); Tap(LayerKey(1)); Turn(4, -500); Wait(50); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == -2.f, "turned past the slow end, it snaps to 2x backwards");
  { bool lock = true; int n = 0;
    for(int t = 0; t < 30; t++){ Wait(37); const float lp = eng->GetLoopPosition(), yp = eng->GetLayerPosition(1);
      if(lp < .02f || lp > .98f) continue; n++; if(CircDist(yp, -2.f * lp) > .01f) lock = false; }
    Check(n > 10 && lock, "and plays backwards, mirrored"); }
  // Unbend: blue held with the layer picked, holding the big knob puts just it back.
  Turn(4, 6); Wait(50); // the loop's own speed
  { const float sp = page->enc_values_[4];
    Press(PLAY); Wait(100); Tap(LayerKey(1));
    Hold(KNOB5_SW, 3100); Wait(100);
    Release(PLAY); Wait(100);
    Check(eng->GetLayerBend(1) == 1.f && page->enc_values_[4] == sp, "blue held, layer picked: holding the big knob puts just that layer back to 1x");
    const int b = eng->LayerBuf(1);
    Check(eng->bend_rate_[b] == 1.f && eng->bend_off_[b] == 0.0, "(locked to the loop again)"); }
  // Unbend everything: blue held, nothing picked.
  Press(PLAY); Wait(100); Tap(LayerKey(1)); Turn(4, 100); Wait(50);
  Tap(LayerKey(1));
  Check(page->sel_layer_ < 0, "(a tap on the picked layer lets it go)");
  Hold(KNOB5_SW, 3100); Wait(100); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == 1.f && fabsf(page->enc_values_[4] - .5f) < 1e-4f, "blue held, nothing picked: the hold resets the loop's speed and every bend");
  // And with blue up, the same.
  Press(PLAY); Wait(100); Tap(LayerKey(1)); Turn(4, 100); Wait(50); Release(PLAY); Wait(100);
  Check(eng->GetLayerBend(1) == 2.f, "(bent again)");
  Hold(KNOB5_SW, 3100); Wait(100);
  Check(eng->GetLayerBend(1) == 1.f && fabsf(page->enc_values_[4] - .5f) < 1e-4f, "blue up: the hold resets the loop's speed and every bend");
  // Half speed, kept on a key and brought back.
  Press(PLAY); Wait(100); Tap(LayerKey(1)); Turn(4, -30); Wait(50); Release(PLAY); Wait(100);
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
  Check(eng->GetSlotSource(4) == KidSlotSource::LOOP, "(kept on a key)");
  Wait(450); Tap(LOOP); Press(Key(14)); Wait(200); Release(Key(14)); Wait(1200); Tap(LOOP); Wait(300);
  Check(eng->GetLoopLayerCount() == 3 && !eng->LayerBent(2) && eng->GetLayerBend(1) == .5f, "a new layer starts unbent");
  Tap(CHOMPI); Press(Key(4)); Wait(60); Release(Key(4)); Wait(800);
  Check(eng->GetLoopLayerCount() == 2 && eng->GetLayerBend(1) == .5f && !eng->LayerBent(0), "a kept loop comes back with its layer's bend");
  // Live layer lights: white following the sound, never dark.
  { Press(PLAY); Wait(700);
    float lo = 9.f, hi = 0.f; bool white = true;
    for(int t = 0; t < 120; t++){ Wait(16); const float* c = led_smt[KidPage::led_map[LayerKey(0)]];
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
  // Playing: blue + knob 1 does nothing, and blue's release doesn't stop the loop.
  Press(PLAY); Wait(100); Turn(0, 6); Wait(100);
  const bool shown_playing = GreenKey(LayerKey(0)) && GreenKey(LayerKey(1)) && GreenKey(LayerKey(2));
  Release(PLAY); Wait(100);
  Check(eng->GetLoopBars() == 2 && eng->IsLoopPlaying() && !shown_playing, "playing: blue + knob 1 leaves the bars, and the loop plays on");
  // Stopped: blue + knob 1 sets 1, 2 or 4; that many keys from the left are green.
  Tap(PLAY); Wait(1500);
  Check(eng->IsLoopPaused(), "blue stops it");
  Press(PLAY); Wait(100); Turn(0, -3); Wait(50);
  const bool one = eng->GetLoopBars() == 1 && GreenKey(LayerKey(0)) && !GreenKey(LayerKey(1));
  Turn(0, 3); Turn(0, 3); Wait(50);
  const bool four = eng->GetLoopBars() == 4 && GreenKey(LayerKey(3)) && !GreenKey(LayerKey(4));
  Turn(0, 30); Wait(50);
  const bool top = eng->GetLoopBars() == 4;
  Turn(0, -6); Wait(50);
  Release(PLAY); Wait(200);
  Check(one && four && top, "stopped: blue + knob 1 down to 1 bar (1 key green), up to 4 (4 keys), no further");
  Check(eng->GetLoopBars() == 1 && eng->IsLoopPaused(), "back to 1; letting go of blue doesn't start the loop");
  // The next loop is 1 bar.
  Wait(450); Tap(LOOP); Tap(LOOP); Wait(300);
  Check(eng->IsLoopEmpty(), "two yellow taps clear the stopped loop");
  Tap(LOOP); Wait(200); Press(Key(7)); Wait(40); Release(Key(7)); Wait(3500);
  Check(eng->IsLoopPlaying() && eng->loop_.Length() == 4 * beat && eng->GetAutoCloseCount() == 2,
        "the next loop closes itself at 1 bar");
  Check(!eng->loop_beat_found_, "one note has no beat: no auto beat");
  // The close tap still ends a take early.
  Tap(PLAY); Wait(1500); Wait(450); Tap(LOOP); Tap(LOOP); Wait(300);
  eng->SetLoopBars(4);
  Tap(LOOP); Wait(200);
  for(int i = 0; i < 4; i++){ Press(Key(7)); Wait(40); Release(Key(7)); Wait(560); }
  Tap(LOOP); Wait(2000);
  Check(eng->IsLoopPlaying() && eng->GetAutoCloseCount() == 2 && eng->loop_.Length() < 16 * beat,
        "yellow still closes a take before its bars");
  // Slow and long: as many whole bars as fit.
  eng->SetTempoBpm(60.f);
  Check(eng->AutoCloseFrames() <= eng->loop_.capacity_frames && eng->AutoCloseFrames() % (4 * eng->BeatFrames(60.f)) == 0
        && eng->AutoCloseFrames() > 0, "4 bars at 60 BPM that won't fit: the whole bars that do");
  eng->SetTempoBpm(100.f);

  // The last saved key winks off in the pick window (Steve: "Pick window only").
  PowerOn(false);
  Record(1300); KeepOn(3);
  Record(1300); KeepOn(9);
  Check(eng->GetLastSavedSlot() == 9, "the key saved last is remembered");
  const float* k9 = led_smt[KidPage::led_map[Key(9)]];
  const float* k3 = led_smt[KidPage::led_map[Key(3)]];
  auto offs = [&](const float* k, int ms){ int off = 0; for(int i = 0; i < ms; i++){ Wait(1); if(Dark(k)) off++; } return off; };
  ClearWaiting();
  Wait(450); Tap(CHOMPI);
  const int pick9 = offs(k9, 2100);
  Check(pick9 >= 80 && pick9 <= 130, "pick window: the last saved key blinks off about 100 ms in 2 s");
  Wait(1500);
  Tap(CHOMPI); { const int o3 = offs(k3, 2100); Check(o3 == 0, "pick window: the other keys stay steady"); }
  Wait(3500);
  Reboot(false);
  Check(eng->GetLastSavedSlot() == 9, "remembered over a power off");
  // Per-key at rest: the pads stay steady (only the pick window winks).
  Reboot(true);
  { const int o9 = offs(led_smt[KidPage::led_map[Key(9)]], 2100); Check(o9 == 0, "per-key pads at rest: no wink"); }
  Wait(450); Tap(CHOMPI);
  { const int o9 = offs(led_smt[KidPage::led_map[Key(9)]], 2100); Check(o9 >= 80 && o9 <= 130, "per-key pick window: it winks"); }
  Wait(3500);
  // Cleared: no key is the last saved.
  Reboot(false);
  Send(); Hold(Key(9), 2200); Wait(1500);
  Check(!eng->SlotHasRecording(9) && eng->GetLastSavedSlot() == -1, "clearing that key: nothing winks");
}
int main(){
  if(getenv("ONLY2")){ LongTake(); Song(); return fails; }
  if(getenv("ONLY11")){ Controls46(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY13")){ LoopFade(); Layers(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY12")){ LayerVol(); LayerFx(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY10")){ Layers45(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY9")){ Bars44(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY8")){ Octaves43(); OctaveSnap43(); LiveNote43(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY7")){ Signals42(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY6")){ LoopPlayhead(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY5")){ Controls41(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY4")){ Controls40(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY3")){ Knobs(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  if(getenv("ONLY")){ LongTake(); Song(); HandsFree(); FxStack(); LoopReverb(); LayerFx(); Controls32(); LayerVol(); LoopPads(); LoopSend(); YellowClear(); PressClick(); LoopOrSound(); SilentLoop(); Loops(); BeatPulse(); Controls32(); AutoBeat(); FreshLoop(); LoopFade(); LoopKeys(); LastSpare(); LoopTrimReset(); LayersAfterChompi(); PickBlink(); PerKeyEdit(); AutoLoop(); NoUndo(); PerKeyStraight(); WaitingSound(); KeepLights(); LateStart(); Keeping(); printf(fails? "%d FAILED\n" : "all passed\n", fails); return fails?1:0; }
  LongTake();
  Song();
  Bars44();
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
  OctaveSnap43();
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
  AutoLoop();
  Loops();
  Layers();
  LayerMix();
  Knobs();
  LoopBreath();
  printf(fails? "%d FAILED\n" : "all passed\n", fails);
  return fails?1:0;
}
