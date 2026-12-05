#pragma once
#include <cstdint>
typedef unsigned int UINT; typedef uint32_t FSIZE_t;
typedef enum { FR_OK=0, FR_NO_FILE=4 } FRESULT;
struct FIL { int x; }; struct DIR { int x; }; struct FILINFO { char fname[13]; uint8_t fattrib; uint32_t fsize; };
#define FA_READ 1
#define FA_WRITE 2
#define FA_CREATE_ALWAYS 8
#define FA_OPEN_ALWAYS 0x10
#define f_size(fp) ((FSIZE_t)0)
#define AM_DIR 0x10
inline FRESULT f_open(FIL*, const char*, int){ return FR_NO_FILE; }
inline FRESULT f_close(FIL*){ return FR_OK; }
inline FRESULT f_read(FIL*, void*, UINT, UINT* br){ *br=0; return FR_NO_FILE; }
inline FRESULT f_write(FIL*, const void*, UINT, UINT* bw){ *bw=0; return FR_NO_FILE; }
inline FRESULT f_lseek(FIL*, FSIZE_t){ return FR_NO_FILE; }
inline FSIZE_t f_tell(FIL*){ return 0; }
inline FRESULT f_sync(FIL*){ return FR_OK; }
inline FRESULT f_unlink(const char*){ return FR_OK; }
inline FRESULT f_rename(const char*, const char*){ return FR_OK; }
inline FRESULT f_opendir(DIR*, const char*){ return FR_NO_FILE; }
inline FRESULT f_closedir(DIR*){ return FR_OK; }
inline FRESULT f_readdir(DIR*, FILINFO* f){ f->fname[0]=0; return FR_OK; }
