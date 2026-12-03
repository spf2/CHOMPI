// Metadata round trip (Dec 3, Steve: "i don't think the metadata is
// saving"): record, store, edit every per-slot setting, save, then a
// fresh engine on the same (in-memory) card loads it all back.
#include "KidEngine.h"
#include <cstdio>
#include <vector>
using namespace chompi;
static const size_t BS = 24;
static daisysp::Reverb rev;
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopFrames*2), snap(kKidLoopFrames*2), base(kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), tone(kKidDefaultToneFrames*2);
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0;
static KidEngine* eng=nullptr;
static void Run(size_t blocks){
  for(size_t b=0;b<blocks;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float s=in_amp*sinf(sinph); for(int c=0;c<4;c++) inb[c][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng->Prepare(); eng->Process(in,out,BS);
  }
}
static void MainLoopPass(){ eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim(); eng->PollPitchBackfill(); eng->PollSaveMeta(); }
static void Boot(){
  delete eng; eng=new KidEngine();
  std::fill(slots.begin(),slots.end(),0); std::fill(tmp.begin(),tmp.end(),0);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),snap.data(),base.data(),strm.data(),tone.data());
  eng->BeginSlotLoad(); while(!eng->PollSlotLoad()){}
  for(int i=0;i<20;i++){ MainLoopPass(); Run(4); }
}
static int fails=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
static bool Near(float a,float b){ return fabsf(a-b)<1e-4f; }
int main(){
  Boot();
  Run(200);
  // record a 220 Hz note and store it in slot 5
  in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(3000); eng->StopTempRecord(); in_amp=0;
  eng->PollAutoTrim(); Run(10);
  eng->RequestBeginStore(5); for(int i=0;i<200 && (i<2 || eng->StorePending());i++){ MainLoopPass(); Run(2); }
  Check(memfs().count("kid_06.wav") && memfs().count("kid_meta.bin"), "storing writes the WAV and kid_meta.bin");
  eng->SelectSlot(5); Run(4);
  // edit everything a slot keeps
  eng->SetSlotTrim(5, .1f, .2f);
  eng->SetSlotVol(5, .55f);
  eng->SetSlotAttack(5, .3f);
  eng->SetSlotDecay(5, .9f);
  KidSoundSettings st; st.speed_knob=.62f; st.fx_page=2; st.fx_bypass=1; st.fx_amount[0]=.1f; st.fx_amount[2]=.7f;
  eng->SetSlotSettings(5, st);
  const KidSlotMeta before = eng->GetSlotMeta(5);
  eng->RequestSaveSlotMeta(); MainLoopPass();
  printf("  before: trim %.2f/%.2f vol %.2f env %.2f/%.2f speed %.2f fx %d/%d pitch %d %.1f Hz\n",
    before.start_trim, before.end_trim, before.volume, before.attack, before.decay,
    before.settings.speed_knob, before.settings.fx_page, before.settings.fx_bypass, before.has_pitch, before.pitch_freq);
  // power cycle
  Boot();
  const KidSlotMeta a = eng->GetSlotMeta(5);
  printf("  after:  trim %.2f/%.2f vol %.2f env %.2f/%.2f speed %.2f fx %d/%d pitch %d %.1f Hz\n",
    a.start_trim, a.end_trim, a.volume, a.attack, a.decay,
    a.settings.speed_knob, a.settings.fx_page, a.settings.fx_bypass, a.has_pitch, a.pitch_freq);
  Check(eng->SlotHasRecording(5), "the slot is back after a power cycle");
  Check(Near(a.start_trim,before.start_trim) && Near(a.end_trim,before.end_trim), "trims survive");
  Check(Near(a.volume,before.volume), "volume survives");
  Check(Near(a.attack,before.attack) && Near(a.decay,before.decay), "envelope survives");
  Check(Near(a.settings.speed_knob,.62f) && a.settings.fx_page==2 && a.settings.fx_bypass==1
        && Near(a.settings.fx_amount[0],.1f) && Near(a.settings.fx_amount[2],.7f), "speed and FX survive");
  Check(a.has_pitch && Near(a.pitch_freq,before.pitch_freq), "detected pitch survives");
  printf("  SD transfers through stack memory: %d\n", dma_unsafe());
  Check(dma_unsafe()==0, "no SD file or transfer buffer on the stack (the card's DMA can't reach it on the Daisy)");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
