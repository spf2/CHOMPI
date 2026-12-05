// Steve's steps on the real page, real FatFS and the firmware's main-loop
// order (Dec 4, Steve: "i'd guess your async flush never gets scheduled").
// Nothing calls a save directly: buttons and knobs go to KidPage, Draw runs
// every 16 ms from the main loop as ui.Process does, and the card is
// checked after a power cycle.
#define private public
#include "KidPage.h"
#undef private
#include <cstdio>
#include <string>
using namespace chompi;
extern std::vector<uint8_t> g_card;
extern int g_stack_xfers, g_unaligned_xfers;
static const size_t BS = 24;
static daisysp::Reverb rev;
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopBuffers*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), pre(kKidSlotFrames*2), undo(kKidSlotFrames*2);
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0;
static KidEngine* eng=nullptr;
static KidPage* page=nullptr;
static Hardware hw;
static FATFS fs;
static BYTE mkfs_work[4096];
static int fails=0;
static uint32_t last_draw=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
static void Audio(){
  for(int b=0;b<2;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float s=in_amp*sinf(sinph); for(int c=0;c<4;c++) inb[c][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng->Prepare(); eng->Process(in,out,BS);
  }
}
// One millisecond: audio, then the firmware's MainLoop body in its order.
static void Ms(){
  daisy::System::Now() += 1;
  Audio();
  const uint32_t now = daisy::System::GetNow();
  if(now - last_draw > 16){ static daisy::UiCanvasDescriptor c; page->Draw(c); last_draw = now; }
  eng->PollSlotLoad(); eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim();
  eng->PollPitchBackfill(); eng->PollSustain(); eng->PollStreams(); eng->PollSaveMeta();
}
static void Wait(int ms){ for(int i=0;i<ms;i++) Ms(); }
static uint16_t Sw(Hardware::SwId id){ return (uint16_t)id; }
static uint16_t KeyForSlot(int slot){ return (uint16_t)page->slot_swid_[slot]; }
static void Press(uint16_t id){ page->OnButton(id, 1, false); }
static void Release(uint16_t id){ page->OnButton(id, 0, false); }
static void Tap(uint16_t id){ Press(id); Wait(60); Release(id); Wait(60); }
static void PowerOn(bool perkey, int wait_ms = 11000){
  f_mount(nullptr, "", 0);
  Check(f_mount(&fs, "", 1) == FR_OK, "card mounts");
  delete page; delete eng; eng = new KidEngine(); page = new KidPage();
  hw.toggle = perkey;
  std::fill(slots.begin(),slots.end(),0); std::fill(tmp.begin(),tmp.end(),0);
  page->Init(eng, &hw); // chompi_main: ui.Init before engine.Init
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data(),undo.data());
  eng->BeginSlotLoad();     // first MainLoop pass after booting
  Wait(wait_ms);            // slot loading and (by default) the 10 s boot smile
}
static long FileSize(const char* n){ static FILINFO fi; return f_stat(n,&fi)==FR_OK ? (long)fi.fsize : -1; }
static std::string ReadText(const char* n){
  static FIL f; std::string s; if(f_open(&f,n,FA_READ)!=FR_OK) return s;
  static char b[512]; UINT br=0; while(f_read(&f,b,sizeof b,&br)==FR_OK && br>0) s.append(b,br); f_close(&f); return s;
}
static bool now_select_off(){ return daisy::System::GetNow() >= page->select_armed_until_; }
static void Turn(int knob, int steps){ for(int i=0;i<abs(steps);i++){ page->OnEncoderTurned(knob, steps>0?1:-1, 0); Wait(30); } }
static void Scenario(bool perkey){
  const char* mode = perkey ? "per-key" : "chromatic";
  printf("--- %s mode ---\n", mode);
  memset(g_card.data(), 0, g_card.size());
  Check(f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work) == FR_OK, "format a FAT32 card");
  f_mount(&fs, "", 1);
  { static FIL f; f_open(&f, "kid_meta.dat", FA_CREATE_ALWAYS|FA_WRITE); f_close(&f); } // Steve's 0-byte file
  PowerOn(perkey);
  // Per-key (controls-22): a new take goes straight onto the first empty
  // pad (and, controls-24, stays on CHOMPI as that pad's copy).
  const int slot = perkey ? 0 : 5;
  // Record (hold CHOMPI), then keep it on key 6: tap CHOMPI, hold the key.
  in_amp=.3f; Press(Sw(Hardware::SwId::KEY_26)); Wait(1800); Release(Sw(Hardware::SwId::KEY_26)); in_amp=0; Wait(300);
  if(!perkey){
    Tap(Sw(Hardware::SwId::KEY_26));
    Press(KeyForSlot(slot)); Wait(1300); Release(KeyForSlot(slot));
  }
  Wait(2500);
  printf("  after store: kid_06.wav %ld bytes, kid_meta.dat %ld bytes\n", FileSize("kid_06.wav"), FileSize("kid_meta.dat"));
  Check(eng->SlotHasRecording(slot), "the recording is kept on key 6");
  // Steve's steps: power on, tap CHOMPI then the key (copies it onto
  // CHOMPI), change speed and trim, save it back (tap CHOMPI, hold the
  // key 2 s), wait 2 s, power off.
  PowerOn(perkey);
  Check(eng->SlotHasRecording(slot), "key 6 still has its sound after a power cycle");
  const KidSlotMeta before = eng->GetSlotMeta(slot);
  Tap(Sw(Hardware::SwId::KEY_26)); Tap(KeyForSlot(slot)); Wait(200);
  Check(eng->TempWaiting() && eng->GetTempOrigin() == slot, "CHOMPI then the key copies its sound onto CHOMPI");
  Turn(0, 8);   // knob 1: speed
  Turn(1, 6);   // knob 2: start trim
  Wait(300);
  Check(fabsf(eng->GetSlotMeta(slot).start_trim - before.start_trim) < 1e-6f, "the key keeps its original until saved");
  Tap(Sw(Hardware::SwId::KEY_26));
  Press(KeyForSlot(slot)); Wait(2300); Release(KeyForSlot(slot));
  Wait(2000);
  const KidSlotMeta changed = eng->GetSlotMeta(slot);
  printf("  before: speed %.3f start %.3f   changed: speed %.3f start %.3f\n",
         before.settings.speed_knob, before.start_trim, changed.settings.speed_knob, changed.start_trim);
  Check(changed.settings.speed_knob != before.settings.speed_knob, "knob 1 changed the sound's speed");
  Check(changed.start_trim != before.start_trim, "knob 2 changed the sound's start");
  const std::string log = ReadText("kid_log.txt");
  const size_t boot2 = log.rfind("--- boot");
  const std::string since = log.substr(boot2);
  printf("  kid_log.txt since this boot:\n%s", since.c_str());
  Check(since.find(": ok,") != std::string::npos, "a settings save ran and logged ok within 2 s");
  PowerOn(perkey);
  const KidSlotMeta after = eng->GetSlotMeta(slot);
  printf("  after power cycle: speed %.3f start %.3f, kid_meta.dat %ld bytes\n", after.settings.speed_knob, after.start_trim, FileSize("kid_meta.dat"));
  Check(fabsf(after.settings.speed_knob - changed.settings.speed_knob) < 1e-4f, "the speed survives the power cycle");
  Check(fabsf(after.start_trim - changed.start_trim) < 1e-4f, "the start trim survives the power cycle");
  Check(FileSize("kid_meta.dat") > 0, "kid_meta.dat is not 0 bytes");
}
// Right after power-on, during the smile: the first CHOMPI tap ends the
// smile (and does nothing else); then tap CHOMPI, tap the key, turn a knob.
static void EarlyChompi(){
  printf("--- CHOMPI during the boot smile ---\n");
  const int slot = 0; // recorded by Scenario(true): per-key puts it on the first pad (controls-22)
  PowerOn(true, 4000);
  Check(!page->boot_anim_done_, "the smile is still showing 4 s after power-on");
  Tap(Sw(Hardware::SwId::KEY_26));
  Check(page->boot_anim_done_, "a CHOMPI tap ends the smile");
  Check(!eng->IsRecording() && now_select_off(), "that tap neither records nor arms the selector");
  const KidSlotMeta before = eng->GetSlotMeta(slot);
  Tap(Sw(Hardware::SwId::KEY_26)); Tap(KeyForSlot(slot)); Wait(200);
  Turn(0, -5); Wait(200);
  Tap(Sw(Hardware::SwId::KEY_26));
  Press(KeyForSlot(slot)); Wait(2300); Release(KeyForSlot(slot));
  Wait(2000);
  PowerOn(true);
  Check(fabsf(eng->GetSlotMeta(slot).settings.speed_knob - before.settings.speed_knob) > 1e-3f,
        "a speed change made right after the smile is saved");
}
int main(){
  Scenario(false);
  Scenario(true);
  EarlyChompi();
  printf("  transfers: %d from the stack, %d unaligned\n", g_stack_xfers, g_unaligned_xfers);
  Check(g_stack_xfers==0 && g_unaligned_xfers==0, "no SD transfer the Daisy's DMA can't do");
  printf(fails? "%d FAILED\n" : "all passed\n", fails);
  return fails?1:0;
}
