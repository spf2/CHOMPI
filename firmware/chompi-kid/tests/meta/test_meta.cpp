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
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopBuffers*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), pre(kKidSlotFrames*2);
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
static void MainLoopPass(){ eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim(); eng->PollPitchBackfill(); eng->PollSustain(); eng->PollSaveMeta(); }
static void Boot(){
  delete eng; eng=new KidEngine();
  std::fill(slots.begin(),slots.end(),0); std::fill(tmp.begin(),tmp.end(),0);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),pre.data());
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
  eng->RequestKeep(5); for(int i=0;i<200 && (i<2 || eng->StorePending());i++){ MainLoopPass(); Run(2); }
  Check(memfs().count("kid_06.wav") && memfs().count("kid_meta.dat"), "storing writes the WAV and kid_meta.dat");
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
  // a failed save: the card refuses writes. The good file stays, the
  // failure shows, a line goes to kid_log.txt, and a retry saves it.
  {
    const std::vector<uint8_t> good = memfs()["kid_meta.dat"];
    KidSoundSettings st2 = eng->GetSlotSettings(5); st2.speed_knob=.3f; eng->SetSlotSettings(5, st2);
    fail_writes()=true; daisy::System::Now()=10000;
    eng->RequestSaveSlotMeta(); eng->PollSaveMeta();
    Check(memfs()["kid_meta.dat"]==good, "a failed save leaves the old kid_meta.dat as it was");
    Check(eng->MetaSaveFailedRecently(daisy::System::Now()), "a failed save shows (CHOMPI red)");
    fail_writes()=false;
    daisy::System::Now()=12100; eng->PollSaveMeta();
    Check(!eng->MetaSaveFailedRecently(daisy::System::Now()), "the retry 2 s later saves it");
    Boot();
    Check(Near(eng->GetSlotMeta(5).settings.speed_knob,.3f), "the retried save survives a power cycle");
  }
  // a cut between removing the old file and renaming the new: the checked
  // tmp file is used
  {
    memfs()["kid_meta.tmp"]=memfs()["kid_meta.dat"]; memfs().erase("kid_meta.dat");
    Boot();
    Check(Near(eng->GetSlotMeta(5).settings.speed_knob,.3f), "an interrupted publish still loads (from kid_meta.tmp)");
  }
  // The old name: a card with kid_meta.bin (it blocked firmware updates,
  // since the bootloader flashes the first .bin) still loads, and the
  // next save writes kid_meta.dat and removes kid_meta.bin.
  {
    memfs()["kid_meta.bin"]=memfs().count("kid_meta.tmp")? memfs()["kid_meta.tmp"] : memfs()["kid_meta.dat"];
    memfs().erase("kid_meta.tmp"); memfs().erase("kid_meta.dat");
    Boot();
    Check(Near(eng->GetSlotMeta(5).settings.speed_knob,.3f), "an old kid_meta.bin still loads");
    eng->RequestSaveSlotMeta("test"); eng->PollSaveMeta();
    Check(memfs().count("kid_meta.dat") && !memfs().count("kid_meta.bin"), "the next save writes kid_meta.dat and removes kid_meta.bin");
    bool any_bin=false; for(auto& kv: memfs()) if(kv.first.size()>4 && kv.first.substr(kv.first.size()-4)==".bin") any_bin=true;
    Check(!any_bin, "the firmware leaves no .bin file on the card");
  }
  // controls-41 (version 6): an older card's pitched sound left at plain
  // 1x gets the autotune, so its per-key pad plays its nearest note;
  // a bent one is pulled onto its nearest note.
  {
    KidSoundSettings st = eng->GetSlotSettings(5); st.speed_knob=.5f; eng->SetSlotSettings(5, st);
    eng->RequestSaveSlotMeta("test"); eng->PollSaveMeta();
    Check(memfs()["kid_meta.dat"][4]==6, "kid_meta.dat is written as version 6");
    Boot();
    Check(eng->GetSlotMeta(5).settings.speed_knob==.5f, "a version 6 file loads as written");
    memfs()["kid_meta.dat"][4]=5;
    Boot();
    const float tuned=KidEngine::SignedSpeedToKnob(KidEngine::MetaTunedSpeed(eng->GetSlotMeta(5)));
    printf("  v5 slot at 1x: now %.4f (tuned %.4f)\n", eng->GetSlotMeta(5).settings.speed_knob, tuned);
    Check(eng->GetSlotMeta(5).has_pitch && tuned!=.5f && Near(eng->GetSlotMeta(5).settings.speed_knob,tuned),
          "an older file's pitched sound at 1x gets the autotune");
    st = eng->GetSlotSettings(5); st.speed_knob=.3f; eng->SetSlotSettings(5, st);
    eng->RequestSaveSlotMeta("test"); eng->PollSaveMeta();
    memfs()["kid_meta.dat"][4]=5;
    Boot();
    { bool rev=false; const float mag=KidEngine::KnobToSpeed(eng->GetSlotMeta(5).settings.speed_knob,&rev);
      const float semis=12.f*log2f(mag/KidEngine::MetaTunedSpeed(eng->GetSlotMeta(5)));
      printf("  v5 slot bent to .3: now %.4f, %.3f notes from in tune\n", eng->GetSlotMeta(5).settings.speed_knob, semis);
      Check(fabsf(semis-roundf(semis))<.01f && fabsf(eng->GetSlotMeta(5).settings.speed_knob-.3f)<.05f,
            "an older file's bent sound is pulled onto its nearest note"); }
  }
  // Per-key mode: CHOMPI + key picks a sound to edit (Steve, option 1)
  {
    Boot(); Run(20);
    in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(3000); eng->StopTempRecord(); in_amp=0;
    eng->PollAutoTrim(); Run(10);
    eng->RequestKeep(6); for(int i=0;i<200 && (i<2 || eng->StorePending());i++){ MainLoopPass(); Run(2); }
    Boot(); Run(20);
    KidSoundSettings a=eng->GetSlotSettings(5); a.speed_knob=.62f; eng->SetSlotSettings(5,a);
    KidSoundSettings b=eng->GetSlotSettings(6); b.speed_knob=.5f; eng->SetSlotSettings(6,b);
    eng->SetPerKeyMode(true); eng->SetSpeedKnob(.3f); Run(1000); // past the 40 ms glide
    Check(eng->GetEditSlot()<0, "per-key: nothing to edit before a sound is picked");
    eng->QueueNoteOn(10,48+5); eng->QueueNoteOn(11,48+6); Run(4);
    const float own5=eng->SlotOwnSpeed(5);
    printf("  per-key, nothing picked: key 5 %.3f (own %.3f), key 6 %.3f\n", eng->VoiceSpeedForKey(10), own5, eng->VoiceSpeedForKey(11));
    // controls-41: a pad divides its autotune back out (its recorded pitch)
    const float t5=KidEngine::MetaTune(eng->GetSlotMeta(5)), t6=KidEngine::MetaTune(eng->GetSlotMeta(6));
    Check(Near(eng->VoiceSpeedForKey(10),own5/t5) && Near(eng->VoiceSpeedForKey(11),1.f/t6), "per-key: each key plays at its own sound's speed, not knob 1");
    eng->QueueNoteOff(10); eng->QueueNoteOff(11); Run(400);
    eng->LoadSlotToTemp(5); Run(40); // controls-24: CHOMPI + key copies it onto CHOMPI
    Check(eng->GetTempOrigin()==5 && eng->GetEditSlot()<0, "per-key: CHOMPI + key puts that sound on CHOMPI for the knobs");
    eng->QueueNoteOn(10,48+5); eng->QueueNoteOn(11,48+6); Run(40);
    bool rev=false; const float live=KidEngine::KnobToSpeed(.3f,&rev)*(rev?-1.f:1.f);
    printf("  per-key, 5 picked: key 5 %.5f (knob %.5f, engine %.5f), key 6 %.3f\n", eng->VoiceSpeedForKey(10), live, eng->GetSpeedMagnitude(), eng->VoiceSpeedForKey(11));
    Check(fabsf(eng->VoiceSpeedForKey(10)-live/t5)<1e-3f && Near(eng->VoiceSpeedForKey(11),1.f/t6), "per-key: knob 1 changes only the picked sound");
    eng->QueueNoteOff(10); eng->QueueNoteOff(11); Run(400);
    eng->SetPerKeyMode(false);
  }
  // Loop: yellow while paused plays and layers (Dec 3 fix, like TAPE)
  {
    Boot(); Run(20);
    eng->StartLoopRecord(); eng->QueueNoteOn(20,60); Run(1000); eng->QueueNoteOff(20);
    for(int i=0;i<20000 && eng->GetLoopState()!=KidLoopState::PLAYING;i++){ MainLoopPass(); Run(1); } // controls-49: it closes itself at the bar count
    eng->ToggleLoopPlay(); Run(1500); // wind down to a pause
    Check(eng->IsLoopPaused(), "loop: blue pauses");
    eng->StartOverdub(); const float p0=eng->GetLoopPosition(); Run(200); const float p1=eng->GetLoopPosition();
    printf("  overdub from pause: position %.3f -> %.3f\n", p0, p1);
    Check(eng->GetLoopState()==KidLoopState::OVERDUBBING && fabsf(p1-p0)>.01f, "loop: layering from a pause plays the loop (it used to sit on one spot)");
    eng->StopOverdub();
    Check(eng->GetLoopState()==KidLoopState::PLAYING, "loop: layering stops and the loop keeps playing");
    eng->ClearLoop(); Run(10);
  }
  // FX: no ghost echo when the echo comes back up after being off
  {
    Boot(); Run(20);
    eng->SetFxPage(0); eng->SetFxAmount(0,.9f); Run(200);
    eng->QueueNoteOn(21,60); Run(400); eng->QueueNoteOff(21);
    eng->SetFxAmount(0,0.f); Run(8000); // fades out, then idle
    eng->SetFxAmount(0,.9f);
    float peak=0; for(int b=0;b<2000;b++){ Run(1); for(size_t i=0;i<BS;i++) peak=fmaxf(peak,fabsf(outb[0][i])); }
    printf("  echo turned back up with nothing playing: peak %.5f\n", peak);
    Check(peak<1e-3f, "FX: turning the echo back up doesn't replay an old echo");
    Check(KidEngine::FxNeutral(kFxFilter)==.5f && eng->GetFxAmount(kFxFilter)==.5f, "FX: the filter starts open (its off is the middle)");
    auto note_peak=[&](int key){ float pk=0; eng->QueueNoteOn(key,60); for(int b=0;b<400;b++){ Run(1); for(size_t i=0;i<BS;i++) pk=fmaxf(pk,fabsf(outb[0][i])); } eng->QueueNoteOff(key); Run(2000); return pk; };
    eng->SetFxAmount(0,0.f); Run(8000);
    const float dpk0=note_peak(24);
    eng->SetFxPage(2); const float fpk=note_peak(22);
    eng->SetFxPage(0); const float dpk=note_peak(23);
    printf("  no FX before %.4f\n", dpk0);
    printf("  a note through the open filter page %.4f, with no FX %.4f\n", fpk, dpk);
    Check(fabsf(fpk-dpk)<.02f*dpk+1e-4f, "FX: the filter page at its start sounds the same as no FX");
  }
  // Held keys loop the whole sound while held (controls-10, Dec 4, Steve:
  // "held key loops whole sound"); a tap plays it once.
  {
    Boot(); Run(20);
    in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(3000); eng->StopTempRecord(); in_amp=0;
    eng->PollAutoTrim(); Run(10);
    auto peak_over=[&](int blocks){ float pk=0; for(int b=0;b<blocks;b++){ Run(1); for(size_t i=0;i<BS;i++) pk=fmaxf(pk,fabsf(outb[0][i])); } return pk; };
    eng->QueueNoteOn(30,60); Run(40); eng->QueueNoteOff(30);
    Run(3600); const float tap_after=peak_over(400);
    eng->QueueNoteOn(31,60); float jump=0, prev=0; for(int b=0;b<5600;b++){ Run(1); for(size_t i=0;i<BS;i++){ jump=fmaxf(jump,fabsf(outb[0][i]-prev)); prev=outb[0][i]; } } const float held_late=peak_over(400);
    eng->QueueNoteOff(31); Run(3600); const float released=peak_over(400);
    printf("  tap, 2 s later %.5f; held 3 s (sound is 1.5 s) %.4f; let go, 2 s later %.5f\n", tap_after, held_late, released);
    Check(tap_after<1e-3f, "held keys: a quick tap still plays the sound once and stops");
    if(kKidHeldKeysLoop){
      Check(held_late>.02f, "held keys: holding past the end keeps it looping");
      Check(released<1e-3f, "held keys: letting go fades the loop out");
    } else
      Check(held_late<1e-3f && released<1e-3f, "held keys: holding past the end, the sound has ended (it plays once)");
    printf("  held key: biggest step between samples %.5f\n", jump);
    Check(jump<.01f, "held keys: no click while it plays");
  }
  // Smart sustain (Dec 3, Steve picked the "smart tail loop"): a held
  // pluck plays its attack once, then rings on, fading at its own rate.
  // Off Dec 4 (a 0.1 s slice was a stutter on a voice); back on for
  // pitched sounds in controls-16, looping up to 1 s.
  if(kKidSmartSustain){
    Boot(); Run(20);
    eng->StartTempRecord(KidRecordSource::MIC);
    for(int b=0;b<3000;b++){ in_amp=.5f*expf(-(float)(b*BS)/48000.f/2.f); Run(1); } // pluck, 2 s decay
    eng->StopTempRecord(); in_amp=0;
    eng->PollAutoTrim(); Run(10);
    for(int i=0;i<60;i++){ MainLoopPass(); Run(1); }
    const KidSustain& su=eng->GetSustain((int)kKidNumSlots);
    const float P=48000.f/220.f, cycles=(su.le-su.ls)/P;
    printf("  pluck: loop %.0f..%.0f (%.2f cycles of 220 Hz, %.0f ms), crossfade %.1f ms, fade %.1f dB/s, window %d..%d\n",
           su.ls, su.le, cycles, (su.le-su.ls)/48.f, su.xf/48.f, su.lnk*48000.f*8.6858896f, su.s, su.e);
    Check(su.ok && su.pitched && fabsf(cycles-roundf(cycles))<.05f, "sustain: a pitched pluck loops whole cycles of its tail");
    Check(su.ls>su.s+.02f*48000.f && su.lnk<0.f, "sustain: the loop starts after the attack and fades at the sound's own rate");
    eng->QueueNoteOn(40,60);
    std::vector<float> bp; float jump=0, prev=0;
    for(int b=0;b<8000;b++){ Run(1); float m=0; for(size_t i=0;i<BS;i++){ m=fmaxf(m,fabsf(outb[0][i])); jump=fmaxf(jump,fabsf(outb[0][i]-prev)); prev=outb[0][i]; } bp.push_back(m); }
    auto lvl=[&](int a,int z){ float m=0; for(int i=a;i<z;i++) m=fmaxf(m,bp[i]); return m; };
    // The sound is 1.5 s long: a plain loop would pluck again there, back
    // at the first 100 ms's level.
    const float at_start=lvl(0,200), at1s=lvl(1960,2040), later=lvl(3200,8000), at4s=lvl(7800,8000);
    printf("  held pluck: first 100 ms %.4f, at 1 s %.4f, loudest after 1.6 s %.4f, at 4 s %.4f, biggest step %.5f\n", at_start, at1s, later, at4s, jump);
    Check(later<=at1s, "sustain: holding a pluck past its end never plucks it again");
    Check(at4s>.005f && at4s<at1s, "sustain: it keeps ringing for 4 s, slowly fading");
    Check(jump<.01f, "sustain: no click where the tail loops");
    eng->QueueNoteOff(40); Run(3000);
    float rel=0; for(int b=0;b<400;b++){ Run(1); for(size_t i=0;i<BS;i++) rel=fmaxf(rel,fabsf(outb[0][i])); }
    Check(rel<1e-3f, "sustain: letting go fades it out");
    // No pitch (a drum, a shaker, a word): no tail loop, the held key
    // loops the whole sound (controls-16)
    std::vector<int16_t> nm(48000*2); uint32_t rs=12345;
    for(int i=0;i<48000;i++){ rs=rs*1664525u+1013904223u; const float n=((rs>>9)/8388608.f-1.f); const float g=8000.f*expf(-(float)i/48000.f/.4f); nm[i*2]=nm[i*2+1]=(int16_t)(n*g); }
    KidBuffer nb; nb.Init(nm.data(),48000); nb.length_frames=48000;
    KidSustain nk; nk.gen=nb.gen; nk.len=48000; nk.s=0; nk.e=48000; nk.f0=0.f; KidSustain no;
    eng->ComputeSustain(nb,nk,&no);
    printf("  noise: loop %.0f..%.0f, crossfade %.1f ms, fade %.1f dB/s\n", no.ls, no.le, no.xf/48.f, no.lnk*48000.f*8.6858896f);
    Check(!no.ok, "sustain: a sound with no pitch has no tail loop (the held key loops it whole)");
  }
  // CHOMPI pre-roll (Dec 3, Steve: recording "feels a little janky bc key
  // doesn't respond for 1s"): a hold records from the press, and a tap
  // leaves the waiting sound alone
  {
    Boot(); Run(20);
    in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(400); eng->StopTempRecord(); in_amp=0;
    const float before=eng->GetTempSeconds();
    // a tap: pre-roll for 200 ms, then thrown away
    in_amp=.2f; eng->BeginPreroll(KidRecordSource::MIC); Run(400); eng->CancelPreroll(); in_amp=0; Run(10);
    Check(eng->TempWaiting() && !eng->IsRecording() && eng->GetTempSeconds()==before, "pre-roll: a CHOMPI tap leaves the waiting sound alone");
    // a hold: 1 s of pre-roll, then the recording starts and keeps it
    in_amp=.3f; eng->BeginPreroll(KidRecordSource::MIC); Run(2000); // 1 s
    eng->StartTempRecord(KidRecordSource::MIC); Run(1000); eng->StopTempRecord(); in_amp=0;
    const float secs=(eng->GetTempSeconds());
    printf("  held CHOMPI 1 s then recorded 0.5 s more: the sound is %.2f s\n", secs);
    Check(secs>1.45f && secs<1.55f, "pre-roll: a hold records from the press, not from 1 s later");
  }
  // kid_log.txt is off in the shipped firmware (PR 6 merge): nothing is written.
  {
    MainLoopPass(); Run(4); MainLoopPass();
    eng->RequestSaveSlotMeta("test"); MainLoopPass();
    Check(memfs().find("kid_log.txt")==memfs().end() || memfs()["kid_log.txt"].empty(), "no kid_log.txt is written (logging off)");
  }
  printf("  SD transfers through stack memory: %d\n", dma_unsafe());
  Check(dma_unsafe()==0, "no SD file or transfer buffer on the stack (the card's DMA can't reach it on the Daisy)");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
