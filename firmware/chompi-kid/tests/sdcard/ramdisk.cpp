// A RAM "SD card" for the real FatFS. It acts like the Daisy's SD driver in
// the ways that can lose data: a transfer whose buffer sits on the stack
// (DTCM on the Daisy, which the SD card's DMA can't reach) or isn't 4-byte
// aligned (the SDMMC DMA needs word alignment) fails, as it would there.
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <vector>
extern "C" {
#include "ff.h"
#include "diskio.h"
}
std::vector<uint8_t> g_card(128u << 20);
int g_stack_xfers = 0, g_unaligned_xfers = 0, g_writes = 0, g_reads = 0;
bool g_fail_bad_buffers = true;
bool g_fail_writes = false; // a card that stops taking writes
int g_fail_next_writes = 0; // controls-63: the next N writes fail, then it recovers
static bool OnStack(const void* p)
{
    char here;
    long d = (long)((const char*)p - &here);
    return d > -(8l << 20) && d < (8l << 20);
}
static bool BadBuffer(const void* p)
{
    bool bad = false;
    if(OnStack(p)) { g_stack_xfers++; bad = true; }
    if(((uintptr_t)p & 3) != 0) { g_unaligned_xfers++; bad = true; }
    return bad && g_fail_bad_buffers;
}
extern "C" {
DSTATUS disk_initialize(BYTE) { return 0; }
DSTATUS disk_status(BYTE) { return 0; }
DRESULT disk_read(BYTE, BYTE* buff, DWORD sector, UINT count)
{
    g_reads++;
    if(BadBuffer(buff)) return RES_ERROR;
    if((size_t)(sector + count) * 512 > g_card.size()) return RES_PARERR;
    memcpy(buff, &g_card[(size_t)sector * 512], count * 512);
    return RES_OK;
}
DRESULT disk_write(BYTE, const BYTE* buff, DWORD sector, UINT count)
{
    g_writes++;
    if(g_fail_writes) return RES_ERROR;
    if(g_fail_next_writes > 0) { g_fail_next_writes--; return RES_ERROR; }
    if(BadBuffer(buff)) return RES_ERROR;
    if((size_t)(sector + count) * 512 > g_card.size()) return RES_PARERR;
    memcpy(&g_card[(size_t)sector * 512], buff, count * 512);
    return RES_OK;
}
DRESULT disk_ioctl(BYTE, BYTE cmd, void* buff)
{
    switch(cmd)
    {
        case CTRL_SYNC: return RES_OK;
        case GET_SECTOR_COUNT: *(DWORD*)buff = (DWORD)(g_card.size() / 512); return RES_OK;
        case GET_SECTOR_SIZE: *(WORD*)buff = 512; return RES_OK;
        case GET_BLOCK_SIZE: *(DWORD*)buff = 1; return RES_OK;
    }
    return RES_PARERR;
}
DWORD get_fattime(void) { return ((DWORD)(2026 - 1980) << 25) | (12u << 21) | (4u << 16); }
}
