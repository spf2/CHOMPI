#pragma once
// Host stand-in for temp_led_stuff.h: LED colours go into arrays the test can read.
#include "daisy_seed.h"
namespace chompi {
const int kPorchSize = 6;
const int kNumPthLeds = 10 + 2 * kPorchSize;
const int kNumSmtLeds = 25 + 2 * kPorchSize;
inline float led_pth[kNumPthLeds][3];
inline float led_smt[kNumSmtLeds][3];
inline void LedSetup() {}
inline void fill_led_data() {}
// controls-102: levels the device would get out of 0..1 (it holds them
// there now; before, over 1 wrapped to dark), counted per LED.
inline int led_over_pth[kNumPthLeds], led_over_smt[kNumSmtLeds];
inline bool LedOut(float r, float g, float b) { return r > 1.0001f || g > 1.0001f || b > 1.0001f || r < 0.f || g < 0.f || b < 0.f; }
inline void SetPthLedFloat(int i, float r, float g, float b) { if(i>=0&&i<kNumPthLeds){ if(LedOut(r,g,b)) led_over_pth[i]++; led_pth[i][0]=r; led_pth[i][1]=g; led_pth[i][2]=b; } }
inline void SetSmtLedFloat(int i, float r, float g, float b) { if(i>=0&&i<kNumSmtLeds){ if(LedOut(r,g,b)) led_over_smt[i]++; led_smt[i][0]=r; led_smt[i][1]=g; led_smt[i][2]=b; } }
inline float GetPthLedFloat(int i, int c) { return (i>=0&&i<kNumPthLeds) ? led_pth[i][c] : 0.f; }
inline void SetPthLed(int i, uint8_t r, uint8_t g, uint8_t b) { SetPthLedFloat(i, r/255.f, g/255.f, b/255.f); }
inline void SetSmtLed(int i, uint8_t r, uint8_t g, uint8_t b) { SetSmtLedFloat(i, r/255.f, g/255.f, b/255.f); }
inline float color_xfade(float s, float e, float t) { return (1.f - t) * s + t * e; }
inline float color_triple_xfade(float s, float m, float e, float t) { return t < .5f ? color_xfade(s, m, t * 2.f) : color_xfade(m, e, (t - .5f) * 2.f); }
inline float color_quad_xfade(float s, float m1, float m2, float e, float t) { return t < .33f ? color_xfade(s, m1, t * 3.f) : t < .66f ? color_xfade(m1, m2, (t - .33f) * 3.f) : color_xfade(m2, e, (t - .66f) * 3.f); }
}
