#ifndef __UART_H__
#define __UART_H__
#include "sys.h"
#include "GPIO.h"

#define SERIAL_SIZE 0x08 	// Number of bytes to be stored in the struct
#define SERIAL_COUNT 0xff	// Maximum number of values that can be stored in the buffer
#define UART2 0
#define UART3 1
#define UART4 2
#define UART5 3
#define UARTBUFNUM 4			// Number of UARTs available in the hardware

typedef struct databuff 	// Circular buffer that stores bytes to be sent and received via UART serial communication.
{
	u8 tx_buf[SERIAL_SIZE]; // Array that stores bytes to be transmitted.
	u8 rx_buf[SERIAL_SIZE];	// Array that stores bytes to be received.
	u16 tx_head; 						// Index, position of the byte to be stored, for the bytes to be transmitted.
	u16 tx_tail;						// Index, position of the byte to be sent, for the bytes to be transmitted.
 	u16 rx_head; 						// Index, position of the byte to be stored, for the bytes to be received.
	u16 rx_tail;            // Index, position of the byte to be sent, for the bytes to be received.
	u8 tx_flag;							// Transmission flag, indicates that a byte is being transmitted.
} DATABUFF;


extern xdata DATABUFF Uart_Struct[];

void Uart_Send_Data(u8 str,u16 len,const u8 *buf);
void UartInit(u8 UartPort, u32 bdt);
void Reset_Buffer_Uart(u8 UartPort);
#endif
