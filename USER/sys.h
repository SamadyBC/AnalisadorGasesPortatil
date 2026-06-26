#ifndef __SYS_H__
#define __SYS_H__

//==============================================================================
//---------------------------------Includes-------------------------------------
//==============================================================================

#include <T5LOS8051.H>


//==============================================================================
//---------------------------------Defines--------------------------------------
//==============================================================================

#define FOSC     206438400UL

//==============================================================================
//---------------------------------Typedef--------------------------------------
//==============================================================================

typedef unsigned char   u8;
typedef unsigned short  u16;
typedef unsigned long   u32;
typedef signed char     s8;
typedef signed short    s16;
typedef signed long     s32;
typedef enum { false = 0, true = 1 } bool;


//==============================================================================
//--------------------------------FUNCTIONS-------------------------------------
//==============================================================================

void wait_ok(unsigned int addr);

void T5L_Flash(unsigned char mod, unsigned int addr, long addr_flash, unsigned int len);

void read_dgusii_vp(unsigned int addr, unsigned char *buf, unsigned int len);

void write_dgusii_vp(unsigned int addr, unsigned char *buf, unsigned int len);

void wdt_on(void);

void wdt_off(void);

void wdt_rst(void);

void init_cpu(void);

void SDA_IN(void);

void SDA_OUT(void);

void delayus(unsigned char t);

void delayms(unsigned short t);

void i2cstart(void);

void i2cstop(void);

void mack(void);

void mnak(void);

void cack(void);

void i2cbw(unsigned char dat);

unsigned char i2cbr(void);

void init_rtc(void);

void rdtime(void);

#endif