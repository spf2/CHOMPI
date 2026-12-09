// Host click test for the KID engine. Measures the largest sample-to-sample
// jump in the headphone output (a click shows up as a big jump).
#include <cstdio>
#include <vector>
#include <cmath>
#include "KidEngine.h"
using namespace chompi;
static const size_t BS = 24;
static KidEngine eng;
static daisysp::Reverb rev;
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopBuffers*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2);
static float inb[4][BS], outb[4][BS];
static float sinph=0; static float in_amp=0;
static std::vector<float> rec;
static void Run(size_t blocks){
  for(size_t b=0;b<blocks;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; float s=in_amp*sinf(sinph); inb[0][i]=s; inb[1][i]=s; inb[2][i]=s; inb[3][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng.Prepare(); eng.Process(in,out,BS);
    for(size_t i=0;i<BS;i++) rec.push_back(outb[0][i]);
  }
}
static float MaxJump(size_t from, size_t to){ float m=0; for(size_t i=std::max<size_t>(from,1);i<to && i<rec.size();i++) m=std::max(m,fabsf(rec[i]-rec[i-1])); return m; }
static float Peak(size_t from,size_t to){ float m=0; for(size_t i=from;i<to&&i<rec.size();i++) m=std::max(m,fabsf(rec[i])); return m; }
int main(){
  eng.Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data());
  Run(200);
  // 1. single note onset
  size_t t0=rec.size(); eng.QueueNoteOn(1,72); Run(400); // 200 ms
  printf("onset: max jump %.5f (peak %.4f)\n", MaxJump(t0,t0+2000), Peak(t0,t0+9600));
  // 2. retrigger the same key every 60 ms
  float worst=0; for(int k=0;k<10;k++){ size_t t=rec.size(); eng.QueueNoteOn(1,72); Run(120); worst=std::max(worst,MaxJump(t,t+480)); }
  printf("retrigger: max jump %.5f, level after last retrigger %.4f\n", worst, Peak(rec.size()-2400,rec.size()));
  // 2a. a second key must not turn the first one down (Dec 3: the old
  // 1/sqrt(N) mix-bus gain ducked every held key when another went down).
  // Two different pitches beat against each other, so over 400 ms the sum
  // peaks near the sum of the two levels: ~2x one key, not ~1.41x.
  // Measured 400 to 800 ms after each key goes down, once the theremin's
  // swell (80 to 200 ms since controls-35) has finished; it read at 50 to
  // 200 ms before, inside the swell (Steve Dec 9: "Fix the test").
  { eng.QueueNoteOff(1); Run(4000);
    size_t ta=rec.size(); eng.QueueNoteOn(3,60); Run(1600); const float one=Peak(ta+19200,rec.size());
    size_t tb=rec.size(); eng.QueueNoteOn(4,61); Run(1600); const float two=Peak(tb+19200,rec.size());
    printf("second key: one key peak %.4f, two keys peak %.4f (ratio %.2f, %s)\n", one, two, two/one,
           two/one > 1.7f ? "PASS no ducking" : "FAIL first key was turned down");
    eng.QueueNoteOff(3); eng.QueueNoteOff(4); Run(4000); eng.QueueNoteOn(1,72); Run(400); }
  // 2b. mash 14 different keys 5 ms apart (more than the 12 voices)
  { size_t t=rec.size(); for(int k=0;k<14;k++){ eng.QueueNoteOn(10+k,60+k); Run(10);} Run(400);
    const float pk=Peak(t,rec.size());
    printf("mash 14 keys: max jump %.5f, peak %.4f (%s)\n", MaxJump(t,rec.size()), pk,
           pk <= kKidHpGain*1.0f ? "PASS limiter keeps it under the cap" : "FAIL over the headphone cap"); }
  for(int k=0;k<14;k++) eng.QueueNoteOff(10+k); Run(4000);
  eng.QueueNoteOff(1); Run(4000);
  // 3. record 1 s of a steady 220 Hz mic tone, look at the recording's level
  in_amp=0.2f; eng.StartTempRecord(KidRecordSource::MIC); Run(2000); eng.StopTempRecord(); in_amp=0;
  const int16_t* m=tmp.data(); auto lvl=[&](size_t f0,size_t f1){ int mx=0; for(size_t f=f0;f<f1;f++) mx=std::max(mx,abs((int)m[f*2])); return mx/32768.f; };
  printf("recording level: 0-20ms %.3f, 50-70ms %.3f, 200-220ms %.3f, 900-920ms %.3f\n", lvl(0,960), lvl(2400,3360), lvl(9600,10560), lvl(43200,44160));
  // 4. play the temp one-shot to its end
  Run(400); size_t t4=rec.size(); eng.QueueNoteOn(2,60); Run(2400);
  printf("one-shot (temp) through to its end: max jump %.5f (peak %.4f)\n", MaxJump(t4+200,rec.size()), Peak(t4,rec.size()));
  // jump at the very end region (last sound)
  size_t last=t4; for(size_t i=t4;i<rec.size();i++) if(fabsf(rec[i])>1e-4f) last=i;
  printf("  end of sound at %.1f ms, jump near end %.5f, level just before end %.5f\n", (last-t4)/48.f, MaxJump(last-48,last+48), Peak(last-480,last-240));
  return 0;
}
