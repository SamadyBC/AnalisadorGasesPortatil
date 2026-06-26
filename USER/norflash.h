#ifndef __NOR_FLASH_H__
#define __NOR_FLASH_H_
#include "sys.h"
#include <string.h>

// Macro definitions
#define NOR_FLASH_ADDR          0x0008  // System variable address
#define NOR_FLASH_WRITE         0xA5    // Perform write operation
#define NOR_FLASH_READ          0x5A    // Perform read operation

#define CACHE_ADDR              0xFF00  // 0XFF00-0XFFFF is used as buffer area,
                                        // it has about 256 words, 512 bytes,
                                        // note that this area should not be used during GUI development

// Function declarations
void norflash_write(u32 addr,u8* buff,u16 len);
void norflash_read(u32 addr,u8* buff,u16 len);
#endif