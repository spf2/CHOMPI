// Host test for the KID engine's sample trim (Dec 3): the start and end
// points never cross, a playing voice follows a trim change live, and the
// display playhead follows the newest voice. Prints PASS/FAIL lines.
#include <cstdio>
#include <vector>
#include <cmath>
#include "KidEngine.h"
using namespace chompi;
static const size_t BS = 24;
static KidEngine eng;
static daisysp::Reverb rev;
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopFrames*2), snap(kKidLoopFrames*2), base(kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), tone(kKidDefaultToneFrames*2);
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0;
static void Run(size_t blocks){
  for(size_t b=0;b<blocks;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; float s=in_amp*sinf(sinph); for(int c=0;c<4;c++) inb[c][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng.Prepare(); eng.Process(in,out,BS);
  }
}
static int fails=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
int main(){
  eng.Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),snap.data(),base.data(),strm.data(),tone.data());
  Run(200);
  in_amp=0.3f; eng.StartTempRecord(KidRecordSource::MIC); Run(4000); eng.StopTempRecord(); in_amp=0; // 2 s
  eng.PollAutoTrim(); Run(10);
  // 1. crossing is refused: start 0.7 + end 0.7 would cross
  eng.SetTempTrim(0.7f, 0.7f);
  float s=eng.GetTempTrimStart(), e=eng.GetTempTrimEnd();
  printf("  crossed request -> start %.3f end-cut %.3f (window %.3f)\n", s, e, 1.f-s-e);
  Check(s + e <= 1.f - kKidMinTrimWindow + 1e-5f, "start and end never cross");
  // 2. no 0.9 cap: start can go to 0.95 when the end is at the very end
  eng.SetTempTrim(0.95f, 0.f);
  Check(fabsf(eng.GetTempTrimStart()-0.95f) < 1e-5f, "start reaches 0.95 (no 0.9 cap)");
  // 3. a playing voice follows the trim live
  eng.SetTempTrim(0.f, 0.f);
  eng.QueueNoteOn(1,60); Run(100); // 50 ms in
  float ph0 = eng.GetDisplayPlayhead(KidEngine::DisplayTarget::TEMP,-1);
  eng.SetTempTrim(0.5f, 0.f); Run(2);
  float ph1 = eng.GetDisplayPlayhead(KidEngine::DisplayTarget::TEMP,-1);
  printf("  playhead before %.3f, after moving the start to 0.5: %.3f\n", ph0, ph1);
  Check(ph0 >= 0.f && ph1 >= 0.f && ph1 < 0.1f, "playing voice jumps into the new window");
  // 4. the newest voice drives the playhead
  Run(400);
  eng.QueueNoteOn(2,60); Run(4);
  float ph2 = eng.GetDisplayPlayhead(KidEngine::DisplayTarget::TEMP,-1);
  printf("  playhead right after a second key: %.3f\n", ph2);
  Check(ph2 >= 0.f && ph2 < 0.05f, "playhead follows the newest voice");
  // 5. loop trim is fine (not whole beats) and never crosses
  Run(4000);
  eng.StartLoopRecord(); eng.QueueNoteOn(3,60); Run(4000); eng.RequestLoopClose(); Run(4000);
  eng.QueueNoteOff(3); Run(10);
  Check(eng.IsLoopPlaying(), "loop recorded and playing");
  eng.SetLoopWindow(0.013f, 1.f, false);
  printf("  loop start asked 0.013 -> %.4f\n", eng.GetLoopTrimStartFrac());
  Check(fabsf(eng.GetLoopTrimStartFrac()-0.013f) < 0.001f, "loop start moves in fine steps");
  eng.SetLoopWindow(0.013f, 0.005f, true);
  float ls=eng.GetLoopTrimStartFrac(), le=1.f-eng.GetLoopTrimEndFrac();
  printf("  loop end pushed below start -> start %.4f end %.4f\n", ls, le);
  Check(le > ls && eng.GetLoopWindowFrames() >= kKidMinLoopWindowFrames, "loop end stops at the start (no crossing)");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
