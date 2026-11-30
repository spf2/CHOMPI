/** @file ui.h
 *  @brief UI for the KID firmware: one page (KidPage), one LED canvas.
 *
 *  This is WAVE's ui.h stripped down — no menu page, no test page, no boot
 *  page, no presets, no sequencer, no MIDI. The toggle switch is inert in
 *  v1, so there is no toggle handling at all.
 *
 *  Button events: numberOfPresses == 1 is a physical PRESS, == 0 is a
 *  RELEASE (see libDaisy UI::ProcessEvent — AddButtonPressed carries the
 *  successive-press count, AddButtonReleased forwards 0).
 */
#pragma once

#include "hardware.h"
#include "ui_utils.h"
#include "KidPage.h"
#include "KidEngine.h"

namespace chompi
{

    // Remaps physical encoder wiring order to logical knob order
    // (same hardware quirk as WAVE: the leftmost small knob is wired to
    // physical encoder 3).
    static const uint8_t encoder_map[6] = {1, 2, 3, 0, 4, 5};

    enum CanvasIds
    {
        canvasLedDisplay = 0,
        NUM_CANVASES
    };

    class UserInterface
    {
    public:
        void Init(KidEngine* engine, Hardware* hw)
        {
            hw_ = hw;
            engine_ = engine;

            daisy::UI::SpecialControlIds specialControlIds; // none
            daisy::UiCanvasDescriptor ledDisplayDescriptor;
            ledDisplayDescriptor.id_ = canvasLedDisplay;
            ledDisplayDescriptor.handle_ = nullptr;
            ledDisplayDescriptor.updateRateMs_ = 16; // ~60 Hz Draw
            ledDisplayDescriptor.clearFunction_ = ClearLeds;
            ledDisplayDescriptor.flushFunction_ = FlushLeds;

            ui.Init(event_queue,
                    specialControlIds,
                    {ledDisplayDescriptor},
                    canvasLedDisplay);

            kid_page_.Init(engine_, hw_);
            ui.OpenPage(kid_page_);
        }

        // Translates raw debounced hardware state into daisy::UiEventQueue
        // events for the active page.
        void GenerateEvents()
        {
            for(int i = 0; i < static_cast<int>(Hardware::SwId::SR_LAST); i++)
            {
                if(i == ENC_5_SW)
                    continue; // the big purple knob's switch isn't on the SR
                else if(hw_->button_sr.FallingEdge(i))
                {
                    event_queue.AddButtonReleased(i);
                }
                else if(hw_->button_sr.RisingEdge(i))
                {
                    event_queue.AddButtonPressed(i, 1);
                }
            }

            // ENC_5_SW (big purple knob push) comes from the encoder itself.
            if(hw_->enc[4].FallingEdge())
                event_queue.AddButtonReleased(ENC_5_SW);
            else if(hw_->enc[4].RisingEdge())
                event_queue.AddButtonPressed(ENC_5_SW, 1);

            // encoder_map remaps physical encoder wiring order to logical
            // knob order. Knobs 0 and 4 get finer resolution (1x per detent)
            // while the rest move 3x faster per detent, since those are the
            // two pitch knobs.
            for(int i = 0; i < static_cast<int>(Hardware::EncoderId::ENC_LAST); i++)
            {
                int inc = hw_->enc[i].Increment();
                if(inc == 1 || inc == -1)
                {
                    uint8_t enc = encoder_map[i];

                    if(enc == 0 || enc == 4) // pitch knobs are finer
                        event_queue.AddEncoderTurned(enc, inc, 0);
                    else
                        event_queue.AddEncoderTurned(enc, inc * 3, 0);
                }
            }
        }

        void DoEvents() { ui.Process(); }

        KidPage kid_page_;
        daisy::UiEventQueue event_queue;

    private:
        daisy::UI ui;
        Hardware* hw_;
        KidEngine* engine_;
    };

} // namespace chompi
