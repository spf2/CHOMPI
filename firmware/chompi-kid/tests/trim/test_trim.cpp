// Host test for the KID engine's sample trim (Dec 3): the start and end
// points never cross, a playing voice follows a trim change live, and the
// display playhead follows the newest voice. Prints PASS/FAIL lines.
#include <cstdio>
#include <algorithm>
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
static std::vector<float> cap;
static float (*amp_fn)(size_t)=nullptr; static size_t amp_t=0;
static void Run(size_t blocks){
  for(size_t b=0;b<blocks;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float a = amp_fn ? amp_fn(amp_t++) : in_amp; float s=a*sinf(sinph); for(int c=0;c<4;c++) inb[c][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng.Prepare(); eng.Process(in,out,BS);
    for(size_t i=0;i<BS;i++) cap.push_back(outb[0][i]);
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
  // 6. sample auto-trim: 300 ms hiss, a note that decays over ~1 s, hiss,
  //    a 10 ms click at 2.4 s (the CHOMPI release), hiss to 2.6 s.
  { eng.ClearLoop();
    auto f=[](size_t t)->float{ const float sec=t/48000.f; float a=0.0015f; // hiss
      if(sec>=0.3f && sec<1.8f) a+=0.15f*expf(-(sec-0.3f)*3.f); // note + tail
      if(sec>=2.4f && sec<2.41f) a+=0.1f; // click
      return a; };
    amp_fn=f; amp_t=0; eng.StartTempRecord(KidRecordSource::MIC); Run(2600*2); eng.StopTempRecord(); amp_fn=nullptr;
    eng.PollAutoTrim(); Run(5);
    const KidSlotMeta& m=eng.GetTempMeta(); const float L=2.6f;
    float st=m.sound_start*L, en=m.sound_end*L;
    printf("  sample auto-trim: sound %.3f s .. %.3f s (note 0.30 s, tail fades ~1.5 s, click 2.40 s)\n", st, en);
    Check(m.has_sound && st>0.2f && st<0.31f, "start lands just before the note");
    Check(en>1.0f && en<2.3f, "end keeps the decay tail but skips the release click");
  }
  // 7. a recording that is sound all the way through is left whole
  { in_amp=0.1f; eng.StartTempRecord(KidRecordSource::MIC); Run(2000); eng.StopTempRecord(); in_amp=0; eng.PollAutoTrim();
    const KidSlotMeta& m=eng.GetTempMeta();
    printf("  steady tone: sound %.3f .. %.3f\n", m.sound_start, m.sound_end);
    Check(m.sound_start < 0.02f && m.sound_end > 0.98f, "steady sound is not trimmed"); }
  // 8. loop auto-trim: a short note, then ~3 s of silence before the tap
  { eng.ClearLoop(); eng.SelectSlot(0); Run(100);
    eng.StartLoopRecord(); eng.QueueNoteOn(5,60); Run(40); eng.QueueNoteOff(5); Run(8000); // ~4 s
    eng.RequestLoopClose(); Run(4000); eng.PollAutoTrim(); Run(5);
    const float len_s = eng.GetLoopWindowFrames()/48000.f;
    const size_t bf = eng.BeatFrames(eng.GetLoopTempoBpm());
    printf("  loop auto-trim: window %.2f s (beat %.2f s), start %.3f\n", len_s, bf/48000.f, eng.GetLoopTrimStartFrac());
    Check(eng.GetLoopTrimEndFrac() > 0.1f, "trailing silence trimmed from the new loop");
    Check(eng.GetLoopWindowFrames() % bf == 0, "trimmed loop is a whole number of beats"); }
  // 9. storing with nothing waiting keeps an edited slot (Dec 3)
  {
    eng.ClearLoop(); Run(100);
    in_amp=0.3f; eng.StartTempRecord(KidRecordSource::MIC); Run(2000); eng.StopTempRecord(); in_amp=0;
    eng.PollAutoTrim(); Run(10);
    KidSoundSettings st; st.speed_knob=0.8f; st.fx_page=2; st.fx_amount[2]=0.6f;
    eng.SetCurrentSettings(st);
    eng.BeginStore(3); while(!eng.PollStore()){} Run(10);
    Check(eng.SlotHasRecording(3), "temp stored into slot 3");
    Check(eng.GetSelectedSlot()==3, "after storing, the stored slot is selected");
    Check(fabsf(eng.GetSlotSettings(3).speed_knob-0.8f)<1e-4f && eng.GetSlotSettings(3).fx_page==2,
          "the stored slot keeps the speed and FX it was stored with");
    eng.SelectSlot(3); Run(10);
    eng.SetSlotTrim(3, 0.2f, 0.1f);
    eng.BeginStore(3); while(!eng.PollStore()){} Run(10);
    Check(eng.SlotHasRecording(3) && fabsf(eng.GetSlotTrimStart(3)-0.2f)<1e-4f,
          "saving an edited slot over itself keeps it (no clear)");
    KidSoundSettings st2; st2.speed_knob=0.3f; eng.SetCurrentSettings(st2);
    eng.BeginStore(5); while(!eng.PollStore()){} Run(10);
    Check(eng.SlotHasRecording(5) && fabsf(eng.GetSlotTrimStart(5)-0.2f)<1e-4f,
          "storing onto another slot copies the edited sound");
    Check(eng.GetSelectedSlot()==5 && fabsf(eng.GetSlotSettings(5).speed_knob-0.3f)<1e-4f,
          "the copy is selected and carries the current speed");
    eng.SelectSlot(7); Run(10);
    eng.BeginStore(5); while(!eng.PollStore()){} Run(10);
    Check(!eng.SlotHasRecording(5), "with an empty slot selected, the hold still clears");
  }
  // 10. the slow end of the speed knob (Dec 3: "the knob gets quantized")
  {
    // (a) knob clicks as the page makes them: no big pitch jumps per click
    float v=.5f, worst=0; bool r0=false; float sp0=KidEngine::KnobToSpeed(v,&r0);
    while(v>0.f){
      v=fmaxf(0.f, v-KidEngine::SpeedKnobStep(v,-1));
      bool r=false; const float sp=KidEngine::KnobToSpeed(v,&r);
      if(r==r0 && sp0<.5f+1e-4f && sp<.5f+1e-4f) worst=fmaxf(worst, fabsf(12.f*log2f(sp/sp0)));
      sp0=sp; r0=r;
    }
    printf("  slow zone: largest jump per click %.2f semitones\n", worst);
    Check(worst < 2.5f, "slow speeds move in small steps (under 2.5 semitones a click)");
    // (b) at 0.01x, deep into a long recording, playback still moves
    eng.ClearLoop(); Run(100);
    in_amp=0.3f; eng.StartTempRecord(KidRecordSource::MIC); Run(13800); eng.StopTempRecord(); in_amp=0; // ~6.9 s
    eng.PollAutoTrim(); Run(10);
    eng.SetTempTrim(0.9f, 0.f);
    eng.SetSpeedKnob(KidEngine::kSpeedRevEdge + 1e-4f); Run(400); // glide settles
    eng.QueueNoteOn(1,60); Run(200);
    cap.clear(); Run(2000); // 1 s
    float lo=1, hi=-1; for(float x: cap){ lo=fminf(lo,x); hi=fmaxf(hi,x); }
    printf("  0.01x at 6.2 s into the recording: output range %.4f .. %.4f\n", lo, hi);
    Check(hi-lo > .02f, "very slow playback keeps moving deep into a long sample");
    eng.QueueNoteOff(1); Run(2000); eng.SetSpeedKnob(.5f); Run(400);
  }
  // 11. the tuner end to end (Dec 3: "it just never seemed to work"):
  // a note recorded through the mic path gets a pitch the guide can read,
  // and a slot that has none (recorded before pitch detection, or given
  // up on) gets one from the check after the slots load.
  {
    eng.BeginSlotLoad(); while(!eng.PollSlotLoad()){} // as at boot (card stub: empty)
    eng.ClearLoop(); Run(100);
    in_amp=0.3f; eng.StartTempRecord(KidRecordSource::MIC); Run(2000); eng.StopTempRecord(); in_amp=0;
    eng.PollAutoTrim(); Run(10);
    float m=0; const bool temp_ok = eng.GetGuideBaseMidi(&m);
    printf("  recorded 220 Hz: guide reads MIDI %.2f (A3 = 57)\n", m);
    Check(temp_ok && fabsf(m-57.f)<.1f, "a recorded note gets a pitch the guide reads");
    eng.BeginStore(12); while(!eng.PollStore()){} Run(10);
    eng.SelectSlot(12); Run(10);
    Check(eng.GetGuideBaseMidi(&m) && fabsf(m-57.f)<.1f, "the stored slot keeps the pitch");
    eng.QueuePitchCheck(12);
    Check(!eng.GetGuideBaseMidi(&m), "(a slot with no pitch: the guide has nothing)");
    eng.PollPitchBackfill();
    Check(eng.GetGuideBaseMidi(&m) && fabsf(m-57.f)<.1f, "a slot with no pitch gets one after loading");
  }
  // 12. knob 1 slides while turning and lands on the closest note when it
  // stops (Steve Dec 3: "while tuning, it should slide between notes but
  // land on closest one"; "tuning is too coarse. can't find some notes").
  // The same steps as KidPage::SnapSpeedTurn / MaybeSettleSnap, for a
  // sound whose pitch is 57.3 (a bit sharp of A3).
  {
    const float base=57.3f;
    float knob=.5f, landed=-1.f, last_turn_knob=-1.f, tp=0.f;
    auto turn=[&](int dir){
      bool rev=false; const float mag=KidEngine::KnobToSpeed(knob,&rev);
      float p=KidEngine::TunePathFromSpeed(rev?-mag:mag);
      if(knob==last_turn_knob) p=tp;
      else if(knob==landed) p = dir>0 ? fmaxf(p,tp) : fminf(p,tp);
      p=KidEngine::TuneStep(p,dir); tp=p;
      knob=KidEngine::SignedSpeedToKnob(KidEngine::SpeedFromTunePath(p)); last_turn_knob=knob;
    };
    auto land=[&](){
      bool rev=false; const float mag=KidEngine::KnobToSpeed(knob,&rev);
      const float sn=KidEngine::SnapSpeedToNote(rev?-mag:mag, base);
      knob=KidEngine::SignedSpeedToKnob(sn); landed=knob;
    };
    auto sp=[&](){ bool r=false; float m=KidEngine::KnobToSpeed(knob,&r); return r?-m:m; };
    auto note=[&](){ return base+12.f*log2f(fabsf(sp())); };
    // a quick turn: every click is at most a semitone, and it slides
    // through in-between pitches
    knob=.5f; float max_click=0; int off_note=0; float prev=sp();
    for(int pass=0;pass<2;pass++) for(int i=0;i<400;i++){
      turn(pass==0?-1:+1); const float now=sp();
      if((now<0)==(prev<0)) max_click=fmaxf(max_click, fabsf(12.f*log2f(fabsf(now)/fabsf(prev))));
      const float x=note(); if(fabsf(x-roundf(x))>.05f) off_note++;
      prev=now;
    }
    printf("  quick turn: largest click %.2f semitones\n", max_click);
    Check(max_click<=1.01f, "every click moves the pitch a semitone or less, anywhere on the knob");
    Check(off_note>100, "while turning, the pitch slides through in-between pitches");
    land(); { const float x=note(); Check(fabsf(x-roundf(x))<.01f, "when the knob stops, it lands on a note of the sound"); }
    // the slowest turner: it lands after every click. It must still walk
    // the whole knob, reach every note on the way (no gaps), always land
    // on a note, and never go backwards.
    knob=.5f; landed=-1.f; last_turn_knob=-1.f;
    bool all_on=true, ok_dir=true; std::vector<int> fwd_notes, rev_notes; float pv=sp();
    auto path=[](float v){ return KidEngine::TunePathFromSpeed(v); };
    for(int pass=0;pass<2;pass++){
      const int dir = pass==0 ? -1 : +1;
      for(int i=0;i<(pass==0?300:600);i++){
        turn(dir); land();
        const float x=note(); if(fabsf(x-roundf(x))>.01f) all_on=false;
        const float v=sp(); if((path(v)-path(pv))*dir < -1e-3f) ok_dir=false; pv=v;
        (v<0?rev_notes:fwd_notes).push_back((int)roundf(x));
      }
    }
    auto no_gaps=[](std::vector<int> v){ std::sort(v.begin(),v.end()); v.erase(std::unique(v.begin(),v.end()),v.end());
      for(size_t i=1;i<v.size();i++) if(v[i]-v[i-1]!=1) return false; return v.size()>40; };
    Check(all_on, "every landing is on a note (within 1 cent), reverse included");
    Check(ok_dir, "a slow turn, landing after every click, never goes backwards");
    Check(no_gaps(fwd_notes) && no_gaps(rev_notes), "a slow turn reaches every note, forward and reverse");
    Check(fabsf(KidEngine::SnapSpeedToNote(1.02f, 0.f)-1.f)<1e-4f, "no pitch: lands on semitones from 1x");
    // clicks from 1x to 2x, and from 2x down to the reverse edge
    int n=0; float q=KidEngine::TunePathFromSpeed(1.f); while(KidEngine::SpeedFromTunePath(q)<1.999f){ q=KidEngine::TuneStep(q,1); n++; }
    int m=0; while(KidEngine::SpeedFromTunePath(q)>0.f){ q=KidEngine::TuneStep(q,-1); m++; }
    printf("  clicks: 1x to 2x %d, 2x down to reverse %d\n", n, m);
  }
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
