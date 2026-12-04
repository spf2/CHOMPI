// Settings save on a real FatFS volume (Dec 4, Steve: kid_meta.dat is 0
// bytes on the card; "test the code first"). Same ff.c as the firmware,
// over a RAM card that fails any transfer the Daisy's SD DMA can't do.
// Starts from Steve's card: a 0-byte kid_meta.dat left by older firmware.
#include "KidEngine.h"
#include <cstdio>
#include <vector>
#include <string>
using namespace chompi;
extern std::vector<uint8_t> g_card;
extern int g_stack_xfers, g_unaligned_xfers, g_writes;
static const size_t BS = 24;
static daisysp::Reverb rev;
static std::vector<InterpolatedDelayLine::AudioSample> del(kKidDelayFrames);
static std::vector<int16_t> slots(kKidNumSlots*kKidSlotFrames*2), tmp(kKidSlotFrames*2), loopb(kKidLoopLevels*kKidLoopFrames*2), strm(kKidMaxStreams*2*kKidStreamChunkFrames*2), tone(kKidDefaultToneFrames*2), pre(kKidSlotFrames*2);
static float inb[4][BS], outb[4][BS];
static float sinph=0, in_amp=0;
static KidEngine* eng=nullptr;
static FATFS fs;            // static, like the firmware's (AXI SRAM, DMA-safe)
static BYTE mkfs_work[4096];
static int fails=0;
static void Check(bool ok,const char* what){ printf("%s %s\n", ok?"PASS":"FAIL", what); if(!ok) fails++; }
static void Run(size_t blocks){
  for(size_t b=0;b<blocks;b++){
    for(size_t i=0;i<BS;i++){ sinph+=2*M_PI*220/48000.f; if(sinph>2*M_PI) sinph-=2*M_PI; float s=in_amp*sinf(sinph); for(int c=0;c<4;c++) inb[c][i]=s; }
    const float* in[4]={inb[0],inb[1],inb[2],inb[3]}; float* out[4]={outb[0],outb[1],outb[2],outb[3]};
    eng->Prepare(); eng->Process(in,out,BS);
    daisy::System::Now() += 1; // ~ a block of audio every ms is close enough here
  }
}
// The firmware's main loop, in its order (chompi_main.cpp MainLoop).
static void MainLoopPass(){ eng->PollSlotLoad(); eng->PollBeginStore(); eng->PollStore(); eng->PollAutoTrim(); eng->PollPitchBackfill(); eng->PollSustain(); eng->PollStreams(); eng->PollSaveMeta(); }
static void Mount(){ Check(f_mount(&fs, "", 1) == FR_OK, "card mounts"); }
static void Boot(){
  f_mount(nullptr, "", 0); Mount(); // power cycle: FatFS state is gone too
  delete eng; eng=new KidEngine();
  std::fill(slots.begin(),slots.end(),0); std::fill(tmp.begin(),tmp.end(),0);
  eng->Init(48000.f,&rev,del.data(),slots.data(),tmp.data(),loopb.data(),strm.data(),tone.data(),pre.data());
  eng->BeginSlotLoad();
  for(int i=0;i<2000 && eng->IsLoadingSlots();i++){ MainLoopPass(); Run(1); }
  for(int i=0;i<20;i++){ MainLoopPass(); Run(4); }
}
static long FileSize(const char* n){ static FILINFO fi; return f_stat(n, &fi)==FR_OK ? (long)fi.fsize : -1; }
static std::string ReadText(const char* n){
  static FIL f; std::string s; if(f_open(&f,n,FA_READ)!=FR_OK) return s;
  static char b[512]; UINT br=0; while(f_read(&f,b,sizeof b,&br)==FR_OK && br>0) s.append(b,br); f_close(&f); return s;
}
int main(){
  Check(f_mkfs("", FM_FAT32, 0, mkfs_work, sizeof mkfs_work) == FR_OK, "format a FAT32 card");
  Mount();
  { static FIL f; f_open(&f, "kid_meta.dat", FA_CREATE_ALWAYS|FA_WRITE); f_close(&f); }
  Check(FileSize("kid_meta.dat")==0, "start like Steve's card: kid_meta.dat is 0 bytes");
  Boot();
  Check(!eng->IsLoadingSlots(), "boot finishes loading the slots");
  std::string log = ReadText("kid_log.txt");
  Check(log.find("--- boot") != std::string::npos, "boot writes a line to kid_log.txt");
  printf("  kid_log.txt after boot:\n%s", log.c_str());
  // record and store a sound on slot 5 (key 6)
  Run(200);
  in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(1500); eng->StopTempRecord(); in_amp=0;
  for(int i=0;i<5;i++){ MainLoopPass(); Run(2); }
  eng->RequestBeginStore(5); for(int i=0;i<400 && (i<2 || eng->StorePending());i++){ MainLoopPass(); Run(2); }
  printf("  kid_06.wav %ld bytes, kid_meta.dat %ld bytes\n", FileSize("kid_06.wav"), FileSize("kid_meta.dat"));
  Check(FileSize("kid_06.wav") > 44, "the store writes the WAV");
  Check(FileSize("kid_meta.dat") > 0, "the store writes kid_meta.dat (not 0 bytes)");
  // change settings the way the page does (RAM now, save requested)
  eng->SelectSlot(5); Run(4);
  eng->SetSlotTrim(5, .1f, .2f);
  KidSoundSettings st = eng->GetSlotSettings(5); st.speed_knob=.62f; eng->SetSlotSettings(5, st);
  eng->RequestSaveSlotMeta("settings");
  for(int i=0;i<10;i++){ MainLoopPass(); Run(2); }
  log = ReadText("kid_log.txt");
  Check(log.find("save (settings): ok") != std::string::npos, "the settings save runs from the main loop and logs ok");
  Boot();
  const KidSlotMeta a = eng->GetSlotMeta(5);
  printf("  after power cycle: trim %.2f/%.2f speed %.2f\n", a.start_trim, a.end_trim, a.settings.speed_knob);
  Check(eng->SlotHasRecording(5) && fabsf(a.start_trim-.1f)<1e-4f && fabsf(a.end_trim-.2f)<1e-4f && fabsf(a.settings.speed_knob-.62f)<1e-4f,
        "trim and speed survive a power cycle");
  printf("  transfers: %d writes, %d from the stack, %d unaligned\n", g_writes, g_stack_xfers, g_unaligned_xfers);
  Check(g_stack_xfers==0 && g_unaligned_xfers==0, "no SD transfer the Daisy's DMA can't do");
  // A new recording while a kept sound is still being written (Dec 4
  // review): the file must hold the sound that was kept, not the new one.
  {
    in_amp=.3f; eng->StartTempRecord(KidRecordSource::MIC); Run(1500); eng->StopTempRecord(); in_amp=0;
    for(int i=0;i<5;i++){ MainLoopPass(); Run(2); }
    eng->RequestKeep(7); MainLoopPass(); Run(2);
    Check(eng->StorePending(), "a 1.5 s sound takes more than one pass to write");
    eng->BeginPreroll(KidRecordSource::MIC); Run(50); eng->StartTempRecord(KidRecordSource::MIC); Run(100);
    for(int i=0;i<400 && eng->StorePending();i++){ MainLoopPass(); Run(2); }
    eng->StopTempRecord(); for(int i=0;i<5;i++){ MainLoopPass(); Run(2); }
    const size_t n = 30000; // frames well past the first chunk
    std::vector<int16_t> kept(slots.begin()+7*kKidSlotFrames*2, slots.begin()+7*kKidSlotFrames*2+n*2);
    Boot();
    bool same = eng->SlotHasRecording(7);
    for(size_t i=0;i<n*2 && same;i++) same = slots[7*kKidSlotFrames*2+i]==kept[i];
    Check(same, "after a power cycle the key has the sound that was kept, not the next recording");
  }
  printf("  kid_log.txt at the end:\n%s", ReadText("kid_log.txt").c_str());
  printf(fails? "%d FAILED\n" : "all passed\n", fails);
  return fails?1:0;
}
