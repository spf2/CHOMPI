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
#include "util/bsp_sd_diskio.h" // controls-98: the card check at boot

using namespace daisy;
using namespace chompi;

#define DSY_DTCMRAM_BSS __attribute__((section(".dtcmram_bss")))

Hardware hw;
UserInterface ui;
KidEngine engine;

SdmmcHandler sdmmc;
extern SD_HandleTypeDef hsd1; // libDaisy's SD handle (per/sdmmc.cpp)
FatFSInterface fsi;

daisysp::Reverb DSY_DTCMRAM_BSS reverb;
daisysp::Reverb loop_reverb; // controls-37: the loop's own reverb (SRAM)
chompi::InterpolatedDelayLine::AudioSample DSY_SDRAM_BSS del_mem[kKidDelayFrames];
// controls-36: the loop's own echo, and the one a keep renders with.
chompi::InterpolatedDelayLine::AudioSample DSY_SDRAM_BSS loop_del_mem[kKidDelayFrames];
chompi::InterpolatedDelayLine::AudioSample DSY_SDRAM_BSS mix_del_mem[kKidDelayFrames];

// Slot / temp / loop / snapshot / stream audio, all in SDRAM (64 MB total):
//   25 slots x 7 s + temp and pre-roll (7 s each) + 9 loop levels
//   + the stream channels' chunk buffers.
int16_t DSY_SDRAM_BSS slot_mem[kKidNumSlots * kKidSlotFrames * 2];
int16_t DSY_SDRAM_BSS temp_mem[kKidSlotFrames * 2];
int16_t DSY_SDRAM_BSS loop_mem[kKidLoopBuffers * kKidLoopFrames * 2]; // first loop + 8 layers + the mixdown
int16_t DSY_SDRAM_BSS stream_mem[kKidMaxStreams * 2 * kKidStreamChunkFrames * 2];
int16_t DSY_SDRAM_BSS preroll_mem[kKidSlotFrames * 2]; // CHOMPI pre-roll (swaps with temp)
int16_t DSY_SDRAM_BSS synth_mem[KidEngine::kSynthFrames * 2]; // controls-78: the tape synth
int16_t DSY_SDRAM_BSS shift_mem[(kKidLoopLevels + 2) * KidEngine::kShiftMaxGrains]; // controls-79: layer pitch grain tables
int8_t DSY_SDRAM_BSS tune_mem[kKidTuneBufs * kKidTuneSteps]; // controls-79: note-by-note tuning
uint32_t DSY_SDRAM_BSS mark_mem[kKidTuneBufs * kKidMarkCap]; // controls-80: sung takes' pitch marks
float DSY_SDRAM_BSS tstream_mem[kKidStreamFloats]; // controls-121: a take read as it records
int8_t DSY_SDRAM_BSS note_mem[kKidTuneBufs * kKidTuneSteps]; // controls-80: their notes, for the keys' lights
int16_t DSY_SDRAM_BSS dry_mem[kKidSlotFrames * 2]; // controls-63: a sound's dry take, kept or read back
// controls-38: long takes and the song pass through a 4 s ring on their
// way to the card; a long sound kept from the card goes through a chunk.
alignas(32) int16_t DSY_SDRAM_BSS long_ring_mem[kKidLongRingFrames * 2];
alignas(32) int16_t DSY_SDRAM_BSS long_scratch_mem[4096 * 2];
// controls-59: scratch for lining a new layer up in place (head + ring).
// controls-78: per-layer warble delay lines (built by engine.SetWarbMem).
alignas(16) uint8_t DSY_SDRAM_BSS warb_mem[sizeof(chompi::Warble) * (kKidLoopLevels + 1)];
int16_t DSY_SDRAM_BSS align_mem[2 * KidEngine::kAlignScratchFrames * 2];
// controls-92: the pads' own effect chains: an echo line each (SDRAM), and
// their warbles and shared reverb in D2 RAM (not cleared at power on; the
// engine clears them).
chompi::InterpolatedDelayLine::AudioSample DSY_SDRAM_BSS pad_del_mem[kKidPadFxChains * kKidDelayFrames];
#define DSY_D2_BSS __attribute__((section(".d2_bss")))
alignas(16) uint8_t DSY_D2_BSS pad_warb_mem[sizeof(chompi::Warble) * kKidPadFxChains];
daisysp::Reverb DSY_D2_BSS pad_reverb;
int16_t DSY_D2_BSS tstream_ring[kKidStreamRing * 2]; // controls-121: its cleaned audio, the last 8 windows
// controls-43: the live note's ring (8 KB, read every 100 ms while recording).
int16_t DSY_DTCMRAM_BSS live_ring_mem[kKidLiveRingFrames];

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

    const uint32_t t0 = DWT->CYCCNT;
    hw.ProcessAllControls();
    ui.GenerateEvents();
    engine.Prepare(); // pops the note FIFO (main-loop -> audio thread)
    engine.Process(in, out, size);
    // controls-92: the share of this block's time the callback used.
    const uint32_t dt = DWT->CYCCNT - t0;
    const float block_cycles = (float)size * ((float)SystemCoreClock / 48000.f);
    engine.NoteAudioLoad(block_cycles > 0.f ? (float)dt / block_cycles : 0.f, dt);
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

__attribute__((optimize("Os"))) void MainLoop(void* data)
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
    // Deferred store start (requested by the page: RequestKeep /
    // RequestClear). FatFS I/O stays out of the audio ISR.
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

// controls-29 (Steve Dec 5): the kid firmware has no MIDI and uses no
// serial port, but libDaisy's System::Init calls dsy_uart_global_init,
// which drags in its UART driver and the HAL UART code (~9.9 KB of the
// 232 KB code space). This empty stand-in keeps that code out of the
// link. Bring the real one back (delete this) if a UART is ever used.
extern "C" void dsy_uart_global_init() {}

// controls-98: see the mount in main(). True when the card answered a
// one-block read within the limit, or failed fast with an error.
static bool CardAnswers(uint32_t limit_ms)
{
    alignas(32) static uint32_t blk[128];
    const uint32_t t0 = System::GetNow();
    if(BSP_SD_Init() == MSD_OK
       && BSP_SD_ReadBlocks(blk, 0, 1, limit_ms) == MSD_OK)
    {
        while(System::GetNow() - t0 < limit_ms)
            if(BSP_SD_GetCardState() == SD_TRANSFER_OK)
                return true;
        return false;
    }
    return System::GetNow() - t0 < limit_ms; // a quick error: not silent
}

static bool MountCard()
{
    static const uint32_t kCardLimitMs = 2000;
    bool answers = CardAnswers(kCardLimitMs);
    if(!answers)
    {
        HAL_SD_DeInit(&hsd1);
        System::Delay(100);
        answers = CardAnswers(kCardLimitMs);
    }
    if(!answers)
        return false;
    return f_mount(&fsi.GetSDFileSystem(), fsi.GetSDPath(), 1) == FR_OK;
}

__attribute__((optimize("Os"))) int main(void)
{
    hw.Init();

    // controls-98 (Steve Dec 21: froze "when it's cycling through bootup
    // colors", mostly the first start after a flash): those colours are
    // the start-up program's (the bootloader), and its last one stays on
    // the LEDs after it hands over until something draws. Take the LEDs
    // over first thing: all dark but a dim first key of the loading bar,
    // so a start that stops from here on shows ours, not the bootloader's
    // colours.
    LedSetup();
    {
        const int k = chompi::KidPage::FirstWhiteKeyLed();
        if(k >= 0)
            SetSmtLedFloat(k, .2f * .3f, .4f * .3f, .3f);
        fill_led_data();
    }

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
    // controls-75 (Steve Dec 15: every song write failed, 0 B on the card):
    // libDaisy leaves the SD card's hardware flow control off, so when the
    // card's DMA can't fetch from SDRAM fast enough (a loop and effects
    // playing) the write fails with a FIFO underrun. With it on, the card
    // clock pauses until the data is there. Read when the card mounts
    // (HAL_SD_ConfigWideBusOperation), so it is set before f_mount.
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    System::Delay(100);
    fsi.Init(FatFSInterface::Config::MEDIA_SD);
    System::Delay(100);
    // controls-42: a card that won't mount (missing or unreadable) shows
    // at boot in place of the smile (KidPage), not only at the first save.
    // controls-98: after a flash the bootloader restarts twice without
    // cutting the card's power, and a card left mid-transfer can go
    // silent; each FatFS read then waits 30 s (libDaisy's SD_TIMEOUT).
    // Ask the card for one block first, with a 2 s limit; if it times
    // out, start its bus again and ask once more; still silent, start
    // without the card (the card-error keys) instead of hanging. A card
    // that answers with an error, fast, still gets its mount.
    const bool card_ok = MountCard();

    // Real battery reading for the boot smile's teeth (see BootBattCheck).
    hw.BootBattCheck();

    ui.Init(&engine, &hw);

    // controls-92: the cycle counter, to measure the audio callback.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    hw.StartAudio(AudioCallback);

    ZeroSDRAM();

    engine.Init(hw.seed.AudioSampleRate(),
                &reverb,
                &del_mem[0],
                &slot_mem[0],
                &temp_mem[0],
                &loop_mem[0],
                &stream_mem[0],
                &preroll_mem[0]);
    engine.SetLoopEchoMem(&loop_del_mem[0], &mix_del_mem[0], &loop_reverb);
    engine.SetLongMem(&long_ring_mem[0], &long_scratch_mem[0]);
    engine.SetAlignMem(&align_mem[0]);
    engine.SetDryMem(&dry_mem[0]);
    engine.SetWarbMem(&warb_mem[0]);
    engine.SetPadFxMem(&pad_del_mem[0], &pad_warb_mem[0], &pad_reverb); // controls-92
    engine.SetSynthMem(&synth_mem[0]);
    engine.SetShiftMem(&shift_mem[0]); // controls-79
    engine.SetTuneMem(&tune_mem[0]);   // controls-79
    engine.SetMarkMem(&mark_mem[0], &note_mem[0]); // controls-80
    engine.SetStreamMem(&tstream_mem[0], &tstream_ring[0]); // controls-121
    engine.SetLiveMem(&live_ring_mem[0]);
    engine.SetCardOk(card_ok);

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

// Code space (Jan 1): the math library's and libgcc's objects carry
// exception unwind tables that pull in the unwinder; nothing here throws
// (-fno-exceptions), so these stand in for it.
extern "C" void __aeabi_unwind_cpp_pr0(void) {}
extern "C" void __aeabi_unwind_cpp_pr1(void) {}
extern "C" void __aeabi_unwind_cpp_pr2(void) {}

// Code space (Jan 1): the app never runs USB (the card is its only storage,
// FatFS is linked MEDIA_SD only, and the bootloader has its own USB), so
// these keep libDaisy's USB host and device stacks out of the build. The USB
// peripheral is never set up, so its interrupt never fires.
#include "ff_gen_drv.h"
extern "C" {
HCD_HandleTypeDef hhcd_USB_OTG_HS;
PCD_HandleTypeDef hpcd_USB_OTG_HS;
void HAL_HCD_IRQHandler(HCD_HandleTypeDef*) {}
void HAL_PCD_IRQHandler(PCD_HandleTypeDef*) {}
Diskio_drvTypeDef USBH_Driver = {};
}
