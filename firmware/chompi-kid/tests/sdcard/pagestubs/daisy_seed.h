#pragma once
// Just enough of libDaisy for KidPage on a host (the page test).
#include "daisy.h"
#ifndef DMA_BUFFER_MEM_SECTION
#define DMA_BUFFER_MEM_SECTION
#endif
namespace daisy {
struct UiCanvasDescriptor {};
class UiPage {
  public:
    virtual ~UiPage() {}
    virtual void Draw(const UiCanvasDescriptor&) {}
    virtual bool OnButton(uint16_t, uint8_t, bool) { return false; }
    virtual bool OnEncoderTurned(uint16_t, int16_t, uint16_t) { return false; }
};
}
