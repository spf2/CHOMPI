#pragma once
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <cstring>
#include <algorithm>
namespace daisy {
struct System { static uint32_t& Now(){ static uint32_t n=0; return n;} static uint32_t GetNow(){ return Now(); } static void Delay(uint32_t){} static void DelayUs(uint32_t){} };
template<typename T, size_t N> class FIFO { T b[N]; size_t h=0,t=0,c=0; public:
  bool PushBack(const T& v){ if(c==N) return false; b[t]=v; t=(t+1)%N; c++; return true;}
  T PopFront(){ T v=b[h]; h=(h+1)%N; c--; return v;} bool IsEmpty() const {return c==0;} };
}
inline int16_t f2s16(float x){ x = x <= -1.f ? -1.f : x >= 1.f ? 1.f : x; return (int16_t)(x * 32767.f); }
inline float s162f(int16_t x){ return (float)x * (1.f/32767.f); }
