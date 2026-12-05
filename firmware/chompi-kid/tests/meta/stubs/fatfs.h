#pragma once
// In-memory FatFS stand-in for the metadata round-trip test: files live
// in a map, so a save followed by a fresh engine's load reads back
// exactly what was written (a "power cycle").
#include <cstdint>
#include <cstring>
#include <string>
#include <map>
#include <vector>
#include <cctype>
typedef unsigned int UINT; typedef uint32_t FSIZE_t;
typedef enum { FR_OK=0, FR_NO_FILE=4 } FRESULT;
struct FIL { std::string name; size_t pos=0; bool open=false; };
struct DIR { size_t idx=0; };
struct FILINFO { char fname[13]; uint8_t fattrib; uint32_t fsize; };
#define FA_READ 1
#define FA_WRITE 2
#define FA_CREATE_ALWAYS 8
#define FA_OPEN_ALWAYS 0x10
#define f_size(fp) ((FSIZE_t)memfs()[(fp)->name].size())
#define AM_DIR 0x10
// On the Daisy the stack is in DTCM, which the SD card's DMA cannot reach:
// a FIL (its sector buffer) or a whole-sector transfer buffer on the stack
// silently fails on the device. Flag any such use (stack = near a local).
inline int& dma_unsafe(){ static int n=0; return n; }
inline bool on_stack(const void* p){ char here; long d=(long)((const char*)p-&here); return d>-(8l<<20) && d<(8l<<20); }
inline std::map<std::string, std::vector<uint8_t>>& memfs(){ static std::map<std::string, std::vector<uint8_t>> m; return m; }
inline std::string fs_key(const char* n){ std::string s(n); if(!s.empty()&&s[0]=='/') s=s.substr(1); for(auto& c: s) c=(char)tolower(c); return s; }
inline FRESULT f_open(FIL* f, const char* n, int mode){
  if(on_stack(f)) dma_unsafe()++;
  std::string k=fs_key(n); auto& m=memfs();
  if(mode & FA_CREATE_ALWAYS) m[k].clear(); else if(mode & FA_OPEN_ALWAYS) m[k]; else if(!m.count(k)) return FR_NO_FILE;
  f->name=k; f->pos=0; f->open=true; return FR_OK; }
inline FRESULT f_close(FIL* f){ f->open=false; return FR_OK; }
inline FRESULT f_read(FIL* f, void* b, UINT n, UINT* br){
  if(n>=512 && on_stack(b)) dma_unsafe()++;
  auto& v=memfs()[f->name]; size_t avail = f->pos < v.size() ? v.size()-f->pos : 0; size_t k = n < avail ? n : avail;
  if(k) memcpy(b, &v[f->pos], k); f->pos+=k; *br=(UINT)k; return FR_OK; }
inline bool& fail_writes(){ static bool b=false; return b; }
inline FRESULT f_write(FIL* f, const void* b, UINT n, UINT* bw){
  if(fail_writes()){ *bw=0; return (FRESULT)1; } // FR_DISK_ERR
  if(n>=512 && on_stack(b)) dma_unsafe()++;
  auto& v=memfs()[f->name]; if(v.size()<f->pos+n) v.resize(f->pos+n); memcpy(&v[f->pos], b, n); f->pos+=n; *bw=n; return FR_OK; }
inline FRESULT f_lseek(FIL* f, FSIZE_t p){ f->pos=p; return FR_OK; }
inline FSIZE_t f_tell(FIL* f){ return (FSIZE_t)f->pos; }
inline FRESULT f_sync(FIL*){ return FR_OK; }
inline FRESULT f_unlink(const char* n){ memfs().erase(fs_key(n)); return FR_OK; }
inline FRESULT f_rename(const char* a, const char* b){ auto& m=memfs(); auto k=fs_key(a); if(!m.count(k)) return FR_NO_FILE; m[fs_key(b)]=m[k]; m.erase(k); return FR_OK; }
inline FRESULT f_opendir(DIR* d, const char*){ d->idx=0; return FR_OK; }
inline FRESULT f_closedir(DIR*){ return FR_OK; }
inline FRESULT f_readdir(DIR* d, FILINFO* fi){
  auto& m=memfs(); if(d->idx>=m.size()){ fi->fname[0]=0; return FR_OK; }
  auto it=m.begin(); std::advance(it, d->idx++); std::string up=it->first; for(auto& c: up) c=(char)toupper(c);
  strncpy(fi->fname, up.c_str(), 12); fi->fname[12]=0; fi->fattrib=0; fi->fsize=(uint32_t)it->second.size(); return FR_OK; }
