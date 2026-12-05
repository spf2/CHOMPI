/** @file hardware.h
 *  @brief Hardware abstraction layer for the CHOMPI synth.
 */
#pragma once
#include "daisy_seed.h"
#include "encoder.h"
#include "temp_led_stuff.h"

#define ENC_5_SW 4 // this one weird switch isn't on the SR

#define NO_BATT false

using namespace daisy;

namespace chompi
{

    /** @brief Hardware support class for the CHOMPI hardware */
    class Hardware
    {
    public:
        /* Indices for encoder access based on hardware reference name */
        enum class EncoderId : int
        {
            SW1,
            SW2,
            SW3,
            SW4,
            SW5,
            SW6,
            ENC_LAST,
        };

        /** A B reference for encoder 4021 */
        enum class EncoderSrId : int
        {
            ENC_1_A,
            ENC_1_B,
            ENC_2_A,
            ENC_2_B,
            ENC_3_A,
            ENC_3_B,
            ENC_4_A,
            ENC_4_B,
        };

        /** Switch reference for the 4021 chain
         */
        enum class SwId
        {
            /** SR 1 (start of chain) (U5) */
            ENC_1_SW, /**< U5 1 */
            ENC_2_SW, /**< U5 2 */
            ENC_3_SW, /**< U5 3 */
            ENC_4_SW, /**< U5 4 */
            NC_6,     /**< U5 5 */
            KEY_26,   /**< U5 6 */
            SW_TOG,   /**< U5 7 */
            KEY_16,   /**< U5 8 */
            /** SR 2 (start of chain) (U7) */
            KEY_2,  /**< U7 1 */
            KEY_3,  /**< U7 2 */
            KEY_4,  /**< U7 3 */
            KEY_5,  /**< U7 4 */
            KEY_17, /**< U7 5 */
            KEY_18, /**< U7 6 */
            KEY_19, /**< U7 7 */
            KEY_1,  /**< U7 8 */
            /** SR 3 (start of chain) (U8) */
            KEY_6,  /**< U8 1 */
            KEY_7,  /**< U8 2 */
            KEY_8,  /**< U8 3 */
            KEY_9,  /**< U8 4 */
            KEY_10, /**< U8 5 */
            KEY_20, /**< U8 6 */
            KEY_21, /**< U8 7 */
            KEY_22, /**< U8 8 */
            /** SR 4 (start of chain) (U9) */
            KEY_11, /**< U9 1 */
            KEY_12, /**< U9 2 */
            KEY_13, /**< U9 3 */
            KEY_14, /**< U9 4 */
            KEY_15, /**< U9 5 */
            KEY_23, /**< U9 6 */
            KEY_24, /**< U9 7 */
            KEY_25, /**< U9 8 */
            /** SR 5 (start of chain) (U10) */
            ENC_6_SW, /**< U10 1 */
            KEY_27,   /**< U10 2 */
            KEY_28,   /**< U10 3 */
            NC_1,     /**< U10 4 */
            NC_2,     /**< U10 5 */
            NC_3,     /**< U10 6 */
            NC_4,     /**< U10 7 */
            NC_5,     /**< U10 8 */
            SR_LAST,
        };

        /** Initialize the hardware */
        Hardware() {}
        void Init()
        {
            /** Daisy Seed Initialization */
            seed.Init(true);

            /** secondary audio */
            /** Configure the SAI2 peripheral for the secondary codec.
             *  CHOMPI has two stereo output pairs (headphone + master, see the
             *  channel breakdown comment above AudioCallback in chompi_main.cpp) driven
             *  off two SAI peripherals in sync: the Seed's own built-in SAI1 codec
             *  plus this second external one on SAI2. */
            SaiHandle::Config external_sai_cfg;
            external_sai_cfg.periph = SaiHandle::Config::Peripheral::SAI_2;
            external_sai_cfg.sr = SaiHandle::Config::SampleRate::SAI_48KHZ;
            external_sai_cfg.bit_depth = SaiHandle::Config::BitDepth::SAI_24BIT;
            external_sai_cfg.a_sync = SaiHandle::Config::Sync::SLAVE;
            external_sai_cfg.b_sync = SaiHandle::Config::Sync::MASTER;
            external_sai_cfg.a_dir = SaiHandle::Config::Direction::TRANSMIT;
            external_sai_cfg.b_dir = SaiHandle::Config::Direction::RECEIVE;
            external_sai_cfg.pin_config.fs = seed::D27;
            external_sai_cfg.pin_config.mclk = seed::D24;
            external_sai_cfg.pin_config.sck = seed::D28;
            external_sai_cfg.pin_config.sb = seed::D25;
            external_sai_cfg.pin_config.sa = seed::D26;

            /** Initialize the SAI new handle */
            external_sai_handle.Init(external_sai_cfg);

            AudioHandle::Config audio_cfg;
            audio_cfg.blocksize = 24;
            audio_cfg.samplerate = SaiHandle::Config::SampleRate::SAI_48KHZ;
            audio_cfg.postgain = 1.0f; /*< TODO: we may want to fine tune this */

            seed.audio_handle.Init(audio_cfg, seed.AudioSaiHandle(), external_sai_handle);

            /** MP2722 Power Comms */
            I2CHandle::Config i2c_conf;
            i2c_conf.mode = I2CHandle::Config::Mode::I2C_MASTER;
            i2c_conf.periph = I2CHandle::Config::Peripheral::I2C_1;
            i2c_conf.speed = I2CHandle::Config::Speed::I2C_100KHZ;
            i2c_conf.address = 0x3F;
            i2c_conf.pin_config.scl = seed::D11;
            i2c_conf.pin_config.sda = seed::D12;

            i2c.Init(i2c_conf);

            // 2722 Interrupt, USB Switch Control, input jack detection
            mpc_int.Init(seed::D31, GPIO::Mode::INPUT, GPIO::Pull::NOPULL);     // move this to be an actual interrupt?
            usb_sw.Init(seed::D32, GPIO::Mode::OUTPUT, GPIO::Pull::NOPULL);     // pulldown in hw
            jack_detect.Init(seed::D21, GPIO::Mode::INPUT, GPIO::Pull::NOPULL); // pullup in hw

            /** Encoders */
            enc[(int)EncoderId::SW1].Init(Pin(), Pin(), Pin());
            enc[(int)EncoderId::SW2].Init(Pin(), Pin(), Pin());
            enc[(int)EncoderId::SW3].Init(Pin(), Pin(), Pin());
            enc[(int)EncoderId::SW4].Init(Pin(), Pin(), Pin());
            enc[(int)EncoderId::SW5].Init(seed::D0, seed::D20, seed::D10);
            enc[(int)EncoderId::SW6].Init(seed::D15, seed::D17, Pin());

            /** Switches 5x CD4021 in series
             *  See SwId for mapping. A 4021 is a parallel-in/serial-out shift register.
             *  Each chip has 8 button states in parallel then all 5
             *  chained chips shift their 40 bits out on one data line
             *  clocked by clk so 40 buttons cost 3 GPIO pins instead of 40.
             *  libDaisy has a class for this.
             */
            ShiftRegister4021<5, 1>::Config button_sr_cfg;
            button_sr_cfg.clk = seed::D8;
            button_sr_cfg.latch = seed::D7;
            button_sr_cfg.data[0] = seed::D9;
            button_sr_cfg.dbc_size = 7;
            button_sr.Init(button_sr_cfg);

            ShiftRegister4021<1, 1>::Config encoder_sr_cfg;
            encoder_sr_cfg.clk = seed::D22;
            encoder_sr_cfg.latch = seed::D23;
            encoder_sr_cfg.data[0] = seed::D19;
            encoder_sr_cfg.dbc_size = 50; // we're not actually using this
            encoder_sr.Init(encoder_sr_cfg);

            /** Digital LEDs */
            /** TODO: cleanup stuff in temp_led_stuff.h and add here */

            /** MIDI */

            for (size_t i = 0; i < 6; i++)
                enc_trackers[i] = 0;
        }

        enum BatteryLevel {
            FULL, // on the charger, and hit the full state
            HIGH, // > 3V3, not fully charged
            MEDIUM, // < 3V3
            LOW, // unused for now
            LAST,
        };

        BatteryLevel batt_level = MEDIUM;

        inline BatteryLevel GetBatteryLevel() { return batt_level; }

        /** Debounce registers for noisy MP2722. It tends to fluctuate a bit on the
         *  thresholds between battery levels */
        uint8_t batt_low_bounce = 0;
        uint8_t vin_gd_bounce = 0xff;

        // Low-battery warning state (non-blocking). When the battery is
        // low and the device is unplugged, MainLoop must NOT block for
        // 15 s — the old while loop froze the UI and the slot-load bar at
        // boot (Steve Dec 3: ~10 s stall at 3 lit keys on an empty card).
        // Instead we track the warning start time; DrawLeds flashes the
        // PTH LEDs amber while the warning is active, and after 15 s of
        // continuous low battery the device powers down (shipping mode)
        // exactly as before. 0 = no warning active.
        uint32_t batt_warn_start_ = 0;
        inline bool IsBattWarningActive() const { return batt_warn_start_ != 0; }

        uint8_t legacy_cable_bounce = 0;
        uint8_t iindpm_stat_bounce = 0;

        void BMCPerformCheck()
        {
            MpReadAll();
        }

        /* Ported from TEMPO hardware.h: non-blocking battery check. Reads the battery IC without
        blocking so MIDI and UI don't lag.

        The MP2722 has no fuel gauge: the only level reading is the
        BATT_LOW comparator, so the check briefly raises its threshold to
        3.3 V and sees which side the battery is on (MEDIUM below, HIGH
        above), then puts it back to 3 V for the lockout.

        Dec 3, 2026 (Steve: the boot bars showed amber even after a long
        charge): the reading was never actually taken at boot — the first
        check was gated 30 s out, so the boot bars always showed the
        MEDIUM default. And the result was read from whatever status read
        landed last, which by then was usually taken back at 3 V. Now
        BootBattCheck() takes a real reading before the UI starts, and
        the periodic check captures the status read that happens while
        the 3.3 V threshold is set. The I2C writes wait for an in-flight
        status read (read_ready) so they don't collide with the DMA. */
        uint8_t batt_check_state = 0;
        volatile uint8_t medium_capture_ = 0; // 1 = armed, 2 = captured
        volatile bool medium_low_stat_ = false;
        void BMCMediumBattCheck()
        {
            #if NO_BATT
                return;
            #endif
            if(batt_level == BatteryLevel::FULL)
            {
                // A full battery skips the check; leave the threshold at
                // 3 V if a check was cut short by the charger finishing.
                if(batt_check_state != 0 && read_ready)
                {
                    MpWrite(0x0c, 0B01010001); // BATT_LOW back to 3V
                    medium_capture_ = 0;
                    batt_check_state = 0;
                }
                return;
            }
            if(!read_ready)
                return; // a status read is in flight on the I2C bus

            uint32_t now = System::GetNow();
            if (batt_check_state == 0 && now - batt_level_checkt > 30000) { // Check every 30s
                MpWrite(0x0c, 0B01011101); // set BATT_LOW to 3V3
                batt_level_checkt = now;
                batt_check_state = 1;
            }
            else if (batt_check_state == 1 && now - batt_level_checkt > 30) {
                // Threshold has settled: the next status read (MainLoop
                // reads every 20 ms) is captured in the callback.
                medium_low_stat_ = false;
                medium_capture_ = 1;
                batt_level_checkt = now;
                batt_check_state = 2;
            }
            else if (batt_check_state == 2
                     && (medium_capture_ == 2 || now - batt_level_checkt > 200)) {
                MpWrite(0x0c, 0B01010001); // set BATT_LOW to 3V
                if(medium_capture_ == 2)
                    batt_level = medium_low_stat_ ? BatteryLevel::MEDIUM
                                                  : BatteryLevel::HIGH;
                medium_capture_ = 0;
                batt_level_checkt = now;
                batt_check_state = 0;
            }
        }

        /** Blocking battery reading at boot (before the UI and audio start),
         *  so the boot smile's teeth show a real level, not the default. */
        void BootBattCheck()
        {
            #if NO_BATT
                return;
            #endif
            uint32_t t0 = System::GetNow();
            while(!read_ready && System::GetNow() - t0 < 50) {}
            MpWrite(0x0c, 0B01011101); // BATT_LOW to 3V3
            System::Delay(30);
            medium_low_stat_ = false;
            medium_capture_ = 1;
            MpReadAll();
            t0 = System::GetNow();
            while(medium_capture_ != 2 && System::GetNow() - t0 < 50) {}
            t0 = System::GetNow();
            while(!read_ready && System::GetNow() - t0 < 50) {}
            MpWrite(0x0c, 0B01010001); // back to 3V
            if(medium_capture_ == 2 && batt_level != BatteryLevel::FULL)
                batt_level = medium_low_stat_ ? BatteryLevel::MEDIUM
                                              : BatteryLevel::HIGH;
            medium_capture_ = 0;
            batt_check_state = 0;
            batt_level_checkt = System::GetNow();
        }

        /** Plugged in and the charger is charging (not idle, not done). */
        inline bool IsCharging() const { return charging_; }
        volatile bool charging_ = false;

        /** in case ofbatt_level_checkt legacy cable sleep, shut off leds first */
        void LedsOff()
        {
            for(size_t i = 0; i < kNumPthLeds; i++)
            {
                SetPthLed(i, 0, 0, 0);
            }

            for(size_t i = 0; i < kNumSmtLeds; i++)
            {
                SetSmtLed(i, 0, 0, 0);
            }

            // ========   send the data   =========
            fill_led_data();
        }

        uint32_t batt_level_checkt = 0;
        uint32_t batt_fullt;
        /** Called periodically from MainLoop() (see chompi_main.cpp) to protect the
         *  battery from running on too low battery. */
        void LowBatteryLockoutCheck()
        {
            #if NO_BATT
                return;
            #endif 

            // Medium-level check first, while the previous status read
            // (20 ms ago) is finished and the bus is free; then start a
            // new status read.
            BMCMediumBattCheck();
            BMCPerformCheck();

            if(batt_low_bounce == 0xff && vin_gd_bounce == 0x00) // unplugged and low battery
            {
                // 15 s amber warning before shutdown — NON-BLOCKING.
                // (Was a blocking while loop: it froze MainLoop, so the
                // UI and the slot-load bar sat still for ~10 s at boot
                // when the battery was marginal. Now we just record the
                // warning start; DrawLeds flashes the PTH LEDs amber
                // while IsBattWarningActive(), and MainLoop keeps
                // running. After 15 s of continuous low battery the
                // device powers down, exactly as before.)
                const uint32_t now = System::GetNow();
                if(batt_warn_start_ == 0)
                    batt_warn_start_ = now;
                if(now - batt_warn_start_ >= 15000)
                {
                    MpWrite(0x08, 0B10111111); // SHIPPING MODE
                }
                return;
            }
            // Battery OK or plugged in: cancel any warning in progress.
            batt_warn_start_ = 0;
            
            // plugged into low current source with low batt
            while(batt_low_bounce == 0xff && (legacy_cable_bounce == 0xff || iindpm_stat_bounce == 0xff))
            {
                LedsOff();
                System::Delay(100);
                HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON , PWR_STOPENTRY_WFI);
            }

            // (The 30 s medium-level check runs at the top, before the read.)
        }

        void MpWrite(uint8_t reg, uint8_t data)
        {
            #if NO_BATT
                return;
            #endif

            uint16_t address = 0x3F;

            uint8_t tx_buff[] = {reg, data};
            i2c.TransmitBlocking(address, tx_buff, 2, 200);
        }

        void MpReadAll()
        {
            #if NO_BATT
                return;
            #endif 

            uint16_t address = 0x3F;

            uint8_t tx_buff[] = {0x11};
            i2c.TransmitBlocking(address, tx_buff, 1, 200);

            read_ready = false;
            size_t buff_size = 0x06;
            i2c.ReceiveDma(address | 0B10000000, mp_buff_, buff_size, batteryCallback, this);
        }

        // DMA-complete callback for the MP2722 status
        static void batteryCallback(void *context, daisy::I2CHandle::Result result)
        {
            Hardware *self = static_cast<Hardware*>(context);
            if(result != daisy::I2CHandle::Result::OK)
            {
                self->read_ready = true; // bus free again; retry next poll
                return;
            }

            uint8_t *buff = self->mp_buff_;

            const bool iindpm_stat = buff[0] & 1;
            const bool vin_gd = (buff[1] >> 6) & 1;
            const bool legacy_cable = (buff[1] >> 4) & 1;
            const bool batt_low_stat = (buff[5] >> 4) & 1;

            self->batt_low_bounce = (self->batt_low_bounce << 1) | batt_low_stat;
            self->vin_gd_bounce   = (self->vin_gd_bounce << 1) | vin_gd;
            self->legacy_cable_bounce = (self->legacy_cable_bounce << 1) | legacy_cable;
            self->iindpm_stat_bounce  = (self->iindpm_stat_bounce << 1) | iindpm_stat;

            const uint8_t chg_stat = (buff[2] >> 5) & 0B111;
            // 0 = not charging, 0b101 = charge done, else charging.
            self->charging_ = vin_gd && chg_stat != 0 && chg_stat != 0B101;
            if(self->medium_capture_ == 1)
            {
                self->medium_low_stat_ = batt_low_stat;
                self->medium_capture_ = 2;
            }
            if(chg_stat == 0B101)
            {
                self->batt_fullt = System::GetNow();
                self->batt_level = Hardware::BatteryLevel::FULL;
            }
            else if((System::GetNow() - self->batt_fullt < 0x124f80)
                    && self->batt_level == Hardware::BatteryLevel::FULL)
            {
                // do nothing
            }
            else if(self->batt_level == Hardware::BatteryLevel::FULL)
            {
                self->batt_level = Hardware::BatteryLevel::HIGH;
            }
            self->read_ready = true;
        }

        uint8_t mp_buff_[6];
        bool read_ready = false;

        bool GetToggleState()
        {
            return tog_state < 100;
        }

        uint32_t tog_state = 0;
    
        void ProcessAllControls() __attribute__((optimize("-O0")))
        {
            button_sr.Update();
            encoder_sr.Update();

            if(!button_sr.State(static_cast<int>(Hardware::SwId::SW_TOG)))
                tog_state++;
            else if(tog_state != 0)
                tog_state--;

            tog_state = tog_state > 200 ? 200 : tog_state;

            for (size_t i = 0; i < 4; i++)
            {
                const bool a_state = encoder_sr.RawState(i * 2);
                const bool b_state = encoder_sr.RawState(i * 2 + 1);
                enc[i].Debounce(a_state, b_state);
            }

            enc[4].Debounce();
            enc[5].Debounce();

            for (int i = 0; i < 6; i++)
            {
                enc_trackers[i] += enc[i].Increment();
                if (enc[i].RisingEdge())
                    enc_trackers[i] = 0;
            }
        }

        void StartAudio(AudioHandle::AudioCallback cb)
        {
            seed.StartAudio(cb);
        }

        /** This starts up a callback that is on the lowest priority interrupt level
            *  This provides an area for non-background tasks that should interrupt low
            *  level activity like diskio.
            *  Adapted from Electrosmith reference source for the SD card interrupt 
            *
            *  @param cb callback to take place at target frequency
            *  @param target_freq freq in hz that the callback should take place.
            *  @param data any data to send through callback; this defaults to nullptr
            */
        void StartLowPriorityCallback(TimerHandle::PeriodElapsedCallback cb,
                                    uint32_t target_freq,
                                    void    *data = nullptr)
        {
            TimerHandle::Config timcfg;
            timcfg.periph        = TimerHandle::Config::Peripheral::TIM_4; // originally 5, we use that for leds though
            timcfg.dir           = TimerHandle::Config::CounterDir::UP;
            auto tim_base_freq   = System::GetPClk2Freq();
            auto tim_target_freq = target_freq;
            auto tim_period      = tim_base_freq / tim_target_freq;
            timcfg.period        = tim_period;
            timcfg.enable_irq    = true;
            tim4_handle.Init(timcfg);
            tim4_handle.SetCallback(cb, data);
            /** Start Audio */
            tim4_handle.Start();
        }

        // This stuff lives here because its visible to both the UI and midi manager without
        // creating a circular dependency. Ideally it would go somewhere else
        void queueMidiNote(uint8_t channel, uint8_t note, uint8_t velocity, MidiMessageType type){
            MidiEvent event;
            event.type = type;
            event.channel = channel;
            event.data[0] = note;
            midi_out_queue.PushBack(event);
        }

        void setMidiCCOut(bool enable) {
            midi_cc_out = enable;
        }

        void queueMidiTransport(bool start)
        {
            MidiEvent event;
            event.type = MidiMessageType::SystemRealTime;
            event.srt_type = start ? SystemRealTimeType::Start : SystemRealTimeType::Stop;
            midi_out_queue.PushBack(event);
        }

        void SendCC(uint8_t channel, uint8_t control_number, uint8_t value)
        {
            if (!midi_cc_out) {
                return;
            }
            MidiEvent event;
            event.type = MidiMessageType::ControlChange;
            event.channel = channel;
            event.data[0] = control_number;
            event.data[1] = value;
            midi_out_queue.PushBack(event);
        }

        /** Prints all controls via the Daisy's micro USB */
        void PrintAllControls()
        {
            seed.PrintLine("-----------------------------");
            seed.PrintLine("Encoder States:");
            for (int i = 0; i < 6; i++)
            {
                seed.PrintLine("enc:\t%d\tval:\t%d", i, enc_trackers[i]);
            }
            seed.PrintLine("Jack Detection: %s", jack_detect.Read() ? "Plugged In" : "Unplugged");
        }

        DaisySeed seed;

        int enc_trackers[6];

        ChompiEncoder enc[6];
        ShiftRegister4021<5, 1> button_sr;
        ShiftRegister4021<1, 1> encoder_sr;
        SaiHandle external_sai_handle;
        I2CHandle i2c; // comms w/ MP2722
        GPIO usb_sw, mpc_int, jack_detect;
        TimerHandle tim4_handle;
        FIFO<MidiEvent, 64> midi_out_queue;
        bool midi_cc_out = true;
    private:
    };

} // namespace chompi