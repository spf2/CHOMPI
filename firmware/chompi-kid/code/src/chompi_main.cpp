/** @file chompi_main.cpp
 *  @brief Firmware entry point for the KID firmware.
 *
 *  CHOMPI (Daisy Seed / STM32H7) has two places code runs:
 *   1. AudioCallback() — the audio ISR, once per block (24 samples @ 48 kHz).
 *      Runs the engine (voices, looper, FX, recording). Never blocks.
 *   2. MainLoop() — lowest priority. UI polling, slot file I/O (chunked so
 *      it never blocks audio), battery lockout.
 *
 *  No MIDI, no sequencer, no presets, no menu. Slot WAVs (kid_01..kid_25)
 *  load at boot (mic-sourced slots into RAM, loop-sourced slots streamed
 *  from the card); stores write on demand. The toggle switch flips the
 *  keyboard mode: chromatic vs per-key (each key plays its own slot).
 *  Battery protections are kept: LowBatteryLockoutCheck runs at boot and
 *  every 20 ms, and the BATT_LOW threshold is set to 3 V.
 */
#include "hardware.h"
#include "temp_led_stuff.h"
#include "ui.h"
#include "KidEngine.h"
#include "daisysp.h"
#include "fatfs.h"
#include "diskio.h"

using namespace daisy;
using namespace chompi;

#define DSY_DTCMRAM_BSS __attribute__((section(".dtcmram_bss")))

Hardware hw;
UserInterface ui;
KidEngine engine;

SdmmcHandler sdmmc;
FatFSInterface fsi;

daisysp::Reverb DSY_DTCMRAM_BSS reverb;
chompi::InterpolatedDelayLine::AudioSample DSY_SDRAM_BSS del_mem[kKidDelayFrames];

// Slot / temp / loop / snapshot / stream audio, all in SDRAM (64 MB total):
//   25 slots x 7 s + temp (7 s) + loop (12 s) + snapshot (12 s)
//   + 7 stream channels x 2 chunks x 8192 frames x stereo = ~40 MB.
int16_t DSY_SDRAM_BSS slot_mem[kKidNumSlots * kKidSlotFrames * 2];
int16_t DSY_SDRAM_BSS temp_mem[kKidSlotFrames * 2];
int16_t DSY_SDRAM_BSS loop_mem[kKidLoopFrames * 2];
int16_t DSY_SDRAM_BSS snap_mem[kKidLoopFrames * 2];
int16_t DSY_SDRAM_BSS base_mem[kKidLoopFrames * 2];
int16_t DSY_SDRAM_BSS stream_mem[kKidMaxStreams * 2 * kKidStreamChunkFrames * 2];
int16_t DSY_SDRAM_BSS default_tone_mem[kKidDefaultToneFrames * 2];
int16_t DSY_SDRAM_BSS preroll_mem[kKidSlotFrames * 2]; // CHOMPI pre-roll (swaps with temp)

volatile bool booting = true;
uint32_t uit, now;

void AudioCallback(AudioHandle::InputBuffer in, AudioHandle::OutputBuffer out, size_t size)
{
    if(booting)
    {
        // Silence while booting. Read the controls (this flushes the
        // shift registers, which can hold junk at power-on) but do NOT
        // generate UI events: junk in the shift registers would be read
        // as spurious button presses, queueing a phantom note-on (a sine
        // that plays at boot with no key pressed) and ending the boot
        // animation early (any key down skips it). The main loop drives
        // the UI once booting clears.
        hw.ProcessAllControls();

        for(size_t i = 0; i < size; i++)
            out[0][i] = out[1][i] = out[2][i] = out[3][i] = 0.f;
        return;
    }

    hw.ProcessAllControls();
    ui.GenerateEvents();
    engine.Prepare(); // pops the note FIFO (main-loop -> audio thread)
    engine.Process(in, out, size);
}

/** Clears the Daisy Seed's 64 MB external SDRAM bank at boot. It is not
 *  zero-initialized by the startup code the way internal-RAM statics are,
 *  so without this the slot buffers could play back stale/garbage data. */
void ZeroSDRAM()
{
    uint32_t* beg = (uint32_t*)0xc0000000;
    uint32_t* end = beg + (1024 * 1024 * 64) / sizeof(uint32_t);
    std::fill(beg, end, 0);
}

void MainLoop(void* data)
{
    (void)data;
    if(booting)
    {
        hw.LowBatteryLockoutCheck();
        booting = false;
        engine.BeginSlotLoad(); // start loading kid_01..kid_25.wav
    }

    now = daisy::System::GetNow();

    if(now - uit > 1)
    {
        ui.DoEvents();
        uit = now;
    }

    // Chunked slot file I/O — one chunk per main-loop pass, so the UI and
    // audio never stall on the SD card.
    engine.PollSlotLoad();
    // Deferred store start (requested from Draw via RequestBeginStore).
    // Runs here, in the main loop only — never do FatFS I/O in the audio
    // ISR (see KidEngine::RequestBeginStore).
    engine.PollBeginStore();
    engine.PollStore();
    engine.PollAutoTrim();
    engine.PollPitchBackfill(); // pitch for loaded slots that have none
    engine.PollSustain();       // held keys: the tail loop for each sound
    engine.PollStreams();
    // Deferred metadata save (requested from Draw via RequestSaveSlotMeta).
    // Runs here, in the main loop only — never do FatFS I/O in the audio
    // ISR (see KidEngine::RequestSaveSlotMeta).
    engine.PollSaveMeta();

#if !NO_BATT
    static uint32_t batt = 0;
    if(now - batt > 20)
    {
        hw.LowBatteryLockoutCheck();
        batt = now;
    }
#endif

    System::DelayUs(10);
}

int main(void)
{
    hw.Init();

    hw.MpWrite(0x0c, 0B01010001); // set BATT_LOW to 3 V, turn on
    hw.MpReadAll();

    for(size_t i = 0; i < 10; i++)
    {
        hw.LowBatteryLockoutCheck();
        System::Delay(10);
    }

    /** SDMMC Init */
    System::Delay(100);
    SdmmcHandler::Config sd_cfg;
    sd_cfg.speed = SdmmcHandler::Speed::FAST;
    sd_cfg.width = SdmmcHandler::BusWidth::BITS_4;
    sdmmc.Init(sd_cfg);
    System::Delay(100);
    fsi.Init(FatFSInterface::Config::MEDIA_SD);
    System::Delay(100);
    f_mount(&fsi.GetSDFileSystem(), fsi.GetSDPath(), 1);

    // Real battery reading for the boot smile's teeth (see BootBattCheck).
    hw.BootBattCheck();

    LedSetup();
    ui.Init(&engine, &hw);

    hw.StartAudio(AudioCallback);

    ZeroSDRAM();

    engine.Init(hw.seed.AudioSampleRate(),
                &reverb,
                &del_mem[0],
                &slot_mem[0],
                &temp_mem[0],
                &loop_mem[0],
                &snap_mem[0],
                &base_mem[0],
                &stream_mem[0],
                &default_tone_mem[0],
                &preroll_mem[0]);

    now = daisy::System::GetNow();
    uit = now;

    // Get any junk out of the shift registers (~0.5 s), and sample the
    // boot-time button combo: CHOMPI + play + loop held together at boot
    // enters shipping mode (the unit powers down for storage/shipping).
    uint32_t sleep_state = 0;
    for(int i = 0; i < 5000; i++)
    {
        hw.ProcessAllControls();
        sleep_state += hw.button_sr.State(int(Hardware::SwId::KEY_26))
                    && hw.button_sr.State(int(Hardware::SwId::KEY_27))
                    && hw.button_sr.State(int(Hardware::SwId::KEY_28));
        System::DelayUs(100);
    }

    if(sleep_state > 4000)
        hw.MpWrite(0x08, 0B10111111); // SHIPPING MODE

    hw.usb_sw.Write(false); // give USB control
    daisy::System::Delay(1);
    hw.MpWrite(0x0a, 0B00100100); // AutoDPDM
    daisy::System::Delay(1);
    hw.usb_sw.Write(true); // take USB control

    while(1)
    {
        MainLoop(nullptr);
    }
}
