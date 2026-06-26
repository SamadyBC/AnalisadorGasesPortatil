#include "norflash.h"

u8 norflash_cmd[8]; // Removed xdata to save in RAM memory. This way, it stopped breaking the I2C.

// Write data to the internal nor flash of T5L
// addr: nor flash address, must be even, range: 0x000000-0x027FFE, each address corresponds to 2 bytes, total capacity of 320KB
// buff: buffer to be written, length must be at least greater than len*2
// len: number of words to be written, must be even, and the maximum write length also has limitations, related to the value of CACHE_ADDR
void norflash_write(u32 addr,u8* buff,u16 len)
{
    // 1. First, write the data from buff to the available variable area of DGUSII (CACHE_ADDR) for caching
    write_dgusii_vp(CACHE_ADDR,buff,len);
    
    // 2. Then, write the content of CACHE_ADDR to nor flash
    norflash_cmd[0] = NOR_FLASH_WRITE; // Write operation
    norflash_cmd[1] = (addr>>16)&0xff; // Nor flash address
    norflash_cmd[2] = (addr>>8)&0xff;
    norflash_cmd[3] = addr&0xff;
    norflash_cmd[4] = (CACHE_ADDR>>8)&0xff; // DGUSII data address
    norflash_cmd[5] = CACHE_ADDR&0xff;
    norflash_cmd[6] = (len>>8)&0xff; // Length of data to be written
    norflash_cmd[7] = len&0xff;
    write_dgusii_vp(NOR_FLASH_ADDR,norflash_cmd,4);
    
    // 3. Wait for the operation to complete
    while(1)
    {
        read_dgusii_vp(NOR_FLASH_ADDR,norflash_cmd,2); // Only need to read the first 2 words of variable 0x0008, then check if D7 is 0
        if(norflash_cmd[0]==0)
            break;
        delayms(1); // This delay must be added, it can prevent inexplicable errors
    }
}

// Read data from the internal nor flash of T5L
// addr: nor flash address, must be even, range: 0x000000-0x027FFE, each address corresponds to 2 bytes, total capacity of 320KB
// buff: buffer for reading, length must be at least greater than len*2
// len: number of words to be read, must be even, and the maximum read length also has limitations, related to the value of CACHE_ADDR
void norflash_read(u32 addr,u8* buff,u16 len)
{
    // 1. Read the content of nor flash to CACHE_ADDR
    norflash_cmd[0] = NOR_FLASH_READ; // Read operation
    norflash_cmd[1] = (addr>>16)&0xff; // Nor flash address
    norflash_cmd[2] = (addr>>8)&0xff;
    norflash_cmd[3] = addr&0xff;
    norflash_cmd[4] = (CACHE_ADDR>>8)&0xff; // DGUSII data address
    norflash_cmd[5] = CACHE_ADDR&0xff;
    norflash_cmd[6] = (len>>8)&0xff; // Length of data to be read
    norflash_cmd[7] = len&0xff;
    write_dgusii_vp(NOR_FLASH_ADDR,norflash_cmd,4);
    
    // 2. Wait for the operation to complete
    while(1)
    {
        read_dgusii_vp(NOR_FLASH_ADDR,norflash_cmd,2); // Only need to read the first 4 bytes of variable 0x0008, then check if D7 is 0
        if(norflash_cmd[0]==0)
            break;
        delayms(1); // This delay must be added, it can prevent inexplicable errors
    }
    
    // 3. Then, read the data from CACHE_ADDR to buff
    read_dgusii_vp(CACHE_ADDR,buff,len);
}