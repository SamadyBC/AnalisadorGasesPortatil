#include "uart.h"
xdata DATABUFF Uart_Struct[4];

void Reset_Buffer_Uart(u8 UartPort)
{
	
		Uart_Struct[UartPort].tx_head = 0;
		Uart_Struct[UartPort].tx_tail = 0;
		Uart_Struct[UartPort].tx_flag = 0;
		Uart_Struct[UartPort].rx_head = 0;
		Uart_Struct[UartPort].rx_tail = 0;

		return;
}

// #define UART2485
#ifdef UART2485
	sbit TR2 = P0^0;
#endif

void UART2_Init(u32 bdt)	   //8N1 115200
{
	u16 tmp;	
	tmp=1024-FOSC/64/bdt;	 	
	MUX_SEL|=0X40;
	SetPinOut(0,4);
	SetPinIn(0,5);
	P0 |= 0x30;
	ADCON=0x80;
	SCON0=0x50;
	SREL0H = (u8)(tmp>>8);
	SREL0L = (u8)tmp;
	IEN0|=0x10;
	ES0=1;
#ifdef UART2485
	SetPinOut(0,0);
	TR2 = 0;
#endif
//	Uart_Struct[UART2].tx_head = 0;
//	Uart_Struct[UART2].tx_tail = 0;
//	Uart_Struct[UART2].tx_flag = 0;
//	Uart_Struct[UART2].rx_head = 0;
//	Uart_Struct[UART2].rx_tail = 0;
//	EA=1;
}

// #define UART3485
#ifdef UART3485
	sbit TR3 = P0^0;
#endif
void UART3_Init(u32 bdt)		//8N1 115200
{
	u16 tmp;	
	tmp=1024-FOSC/32/bdt;
	
	MUX_SEL|=0X20;
	
	SetPinOut(0,6);
  SetPinIn(0,7);
	P0 |= 0xC0;
	
	SCON1 = 0X90;
	SREL1H =(u8)(tmp>>8);
	SREL1L =(u8)tmp;
	IEN2 |= 1;
#ifdef UART3485
	SetPinOut(0,0);
	TR3 = 0;
#endif
//	Uart_Struct[UART3].tx_head = 0;
//	Uart_Struct[UART3].tx_tail = 0;
//	Uart_Struct[UART3].tx_flag = 0;
//	Uart_Struct[UART3].rx_head = 0;
//	Uart_Struct[UART3].rx_tail = 0;
}

// #define UART4485
#ifdef UART4485
	sbit TR4 = P0^0;
#endif
void UART4_Init(u32 bdt)	   //8N1 115200
{
	u16 tmp;
	SCON2T = 0X80;
	SCON2R = 0X80;
	tmp=FOSC/8/bdt;
	BODE2_DIV_H = (u8)(tmp>>8);
	BODE2_DIV_L = (u8)tmp;
	
	IEN1 |= 0X0C;
#ifdef UART4485
	SetPinOut(0,0);
	TR4 = 0;
#endif
	Reset_Buffer_Uart(UART4);
}

// #define UART5485
#ifdef UART5485
	sbit TR5 = P0^0;
#endif
void UART5_Init(u32 bdt)
{
	u16 tmp;
	SCON3T = 0X80;
	SCON3R = 0X80;
		
	tmp=FOSC/8/bdt;
	BODE3_DIV_H = (u8)(tmp>>8);
	BODE3_DIV_L = (u8)tmp;;
	IEN1 |= 0X30;
#ifdef UART5485
	SetPinOut(0,0);
	TR5 = 0;
#endif
//	Uart_Struct[UART5].tx_head = 0;
//	Uart_Struct[UART5].tx_tail = 0;
//	Uart_Struct[UART5].tx_flag = 0;
//	Uart_Struct[UART5].rx_head = 0;
//	Uart_Struct[UART5].rx_tail = 0;
}

void UartInit(u8 UartPort, u32 bdt)
{
	switch(UartPort)
	{
		case UART2:UART2_Init(bdt);break;
		case UART3:UART3_Init(bdt);break;
		case UART4:UART4_Init(bdt);break;
		case UART5:UART5_Init(bdt);break;
		default:break;
	}
}

/*****************************************************************************
 Nome da funcao  : void Uart_Send_Data(u8 str,u8 len,const u8 *buf)
 Descricao       : Envio de dados pela porta serial 2-5
 Parametro de entrada  : Selecao da porta serial 0-3 correspondente as portas 2-5, comprimento da mensagem (len), 
                         buffer de dados (buf)
 Parametro de saida    : 
*****************************************************************************/
/**
 * @brief Sends data through the specified UART interface.
 * 
 * This function handles the process of sending data through a specified UART interface.
 * It stores the data into the corresponding UART buffer and ensures that transmission starts 
 * if no data is currently being sent. It uses a circular buffer mechanism to manage data transmission.
 *
 * @param str The UART interface number (0 for UART2, 1 for UART3, 2 for UART4, 3 for UART5).
 * @param len The length of the data to be sent.
 * @param buf Pointer to the buffer containing the data to be transmitted. The data is treated as `const` 
 *            since the function does not modify the data in the buffer.
 * 
 * @return void
 */
void Uart_Send_Data(u8 str, u16 len, const u8 *buf)
{
    u16 i;
    u8 var_auxiliar;   // Temporary variable to hold the byte to be transmitted.

    EA = 0;  // Disable interrupts to avoid concurrency issues while updating the buffer.

    // Loop through each byte of the data to be sent, storing it into the UART transmit buffer.
    for (i = 0; i < len; i++)
    {
        Uart_Struct[str].tx_buf[Uart_Struct[str].tx_head] = *buf++;   // Store byte in the transmit buffer.
        Uart_Struct[str].tx_head++;  // Increment the buffer head pointer.
        Uart_Struct[str].tx_head &= SERIAL_COUNT;  // Wrap the buffer head if necessary (circular buffer).
    }

    // Check which UART interface (str) is being used and handle the transmission accordingly.
    switch (str)
    {
        case UART2:
            if (Uart_Struct[UART2].tx_flag == 0)  // Check if transmission is not ongoing.
            {
                #ifdef UART2485
                    TR2 = 1;  // Enable transmission if necessary for this UART.
                #endif
                Uart_Struct[UART2].tx_flag = 1;  // Mark transmission as in progress.
                SBUF0 = Uart_Struct[UART2].tx_buf[Uart_Struct[UART2].tx_tail];  // Load the first byte into the UART's buffer.
                Uart_Struct[UART2].tx_tail++;  // Move the buffer tail pointer.
                Uart_Struct[UART2].tx_tail &= SERIAL_COUNT;  // Wrap the tail pointer if necessary.
            }
            break;

        case UART3:
            if (Uart_Struct[UART3].tx_flag == 0)  // Check if transmission is not ongoing.
            {
                #ifdef UART3485
                    TR3 = 1;  // Enable transmission for this UART.
                #endif
                Uart_Struct[UART3].tx_flag = 1;  // Mark transmission as in progress.
                SBUF1 = Uart_Struct[UART3].tx_buf[Uart_Struct[UART3].tx_tail];  // Load the first byte into the UART's buffer.
                Uart_Struct[UART3].tx_tail++;  // Move the buffer tail pointer.
                Uart_Struct[UART3].tx_tail &= SERIAL_COUNT;  // Wrap the tail pointer if necessary.
            }
            break;

        case UART4:
            if (Uart_Struct[UART4].tx_flag == 0)  // Check if transmission is not ongoing.
            {
                #ifdef UART4485
                    TR4 = 1;  // Enable transmission for this UART.
                #endif
                EA = 1;  // Re-enable interrupts before transmission to allow interrupt handling.
                Uart_Struct[UART4].tx_flag = 1;  // Mark transmission as in progress.
                var_auxiliar = Uart_Struct[UART4].tx_buf[Uart_Struct[UART4].tx_tail];  // Load the first byte to be transmitted into a temporary variable.
                Uart_Struct[UART4].tx_tail++;  // Move the buffer tail pointer.
                Uart_Struct[UART4].tx_tail &= SERIAL_COUNT;  // Wrap the tail pointer if necessary (circular buffer).
                SBUF2_TX = var_auxiliar;  // Load the byte into the UART's transmit buffer (SBUF2_TX).
            }
            break;

        case UART5:
            if (Uart_Struct[UART5].tx_flag == 0)  // Check if transmission is not ongoing.
            {
                #ifdef UART5485
                    TR5 = 1;  // Enable transmission for this UART.
                #endif
                Uart_Struct[UART5].tx_flag = 1;  // Mark transmission as in progress.
                SBUF3_TX = Uart_Struct[UART5].tx_buf[Uart_Struct[UART5].tx_tail];  // Load the first byte into the UART's buffer.
                Uart_Struct[UART5].tx_tail++;  // Move the buffer tail pointer.
                Uart_Struct[UART5].tx_tail &= SERIAL_COUNT;  // Wrap the tail pointer if necessary.
            }
            break;

        default:
            break;
    }

    EA = 1;  // Re-enable interrupts after transmission setup.
}


void uart2_Isr() interrupt 4
{
	EA = 0;
	if(RI0)
	{
		RI0 = 0;
		Uart_Struct[UART2].rx_buf[Uart_Struct[UART2].rx_head] = SBUF0;
		Uart_Struct[UART2].rx_head++;
		Uart_Struct[UART2].rx_head &= SERIAL_COUNT;
	}
	if(TI0)
	{
		TI0 = 0;
		if(Uart_Struct[UART2].tx_head != Uart_Struct[UART2].tx_tail)
		{
			SBUF0 = Uart_Struct[UART2].tx_buf[Uart_Struct[UART2].tx_tail];
			Uart_Struct[UART2].tx_tail++;
			Uart_Struct[UART2].tx_tail &= SERIAL_COUNT;
		}
		else
		{
			Uart_Struct[UART2].tx_flag = 0;
		#ifdef UART2485
			TR2 = 0;
		#endif
		}
	}
	EA = 1;
}

/**
 * @brief UART4 Transmission Interrupt Service Routine (ISR).
 * 
 * This function handles the UART4 transmission interrupt. It is triggered whenever
 * UART4 finishes sending a byte. It checks if there are more bytes to send from the buffer, 
 * and if so, it loads the next byte into the UART transmission register (`SBUF2_TX`).
 * If no more bytes are left in the buffer, it marks the transmission as complete by clearing the 
 * transmission flag (`tx_flag`).
 * 
 * @param None
 * @return void
 */
void uart4t_Isr() interrupt 10
{
    u8 var_auxiliar; 	// Temporary variable to store the byte to be sent.
    EA = 0; 				    // Disable global interrupts to prevent concurrency issues.

    SCON2T &= 0XFE;		// Clear the transmission interrupt flag (TI) for UART4.

    // Check if there are more bytes to transmit in the buffer.
    if (Uart_Struct[UART4].tx_head != Uart_Struct[UART4].tx_tail)
    {
        // Store the next byte from the transmit buffer in the temporary variable.
        var_auxiliar = Uart_Struct[UART4].tx_buf[Uart_Struct[UART4].tx_tail];

        // Increment the buffer tail to point to the next byte.
        Uart_Struct[UART4].tx_tail++;

        // Apply the circular buffer wrap-around (if the tail exceeds buffer size, reset it).
        Uart_Struct[UART4].tx_tail &= SERIAL_COUNT;

        // Load the next byte into the UART's transmit buffer (SBUF2_TX) to be sent.
        SBUF2_TX = var_auxiliar;
    }
    else
    {
        // If no more data to send, clear the transmission flag (indicating transmission complete).
        Uart_Struct[UART4].tx_flag = 0;

        #ifdef UART4485
            TR4 = 0;  // Disable the UART4 transmission if using UART485 mode.
        #endif
    }

    EA = 1;  // Re-enable global interrupts after the transmission process.
}


/**
 * @brief UART4 Reception Interrupt Service Routine (ISR).
 * 
 * This function handles the UART4 reception interrupt. It is triggered whenever UART4
 * finishes receiving a byte of data. The function stores the received byte into the UART4
 * reception buffer (`rx_buf`) and updates the reception head index (`rx_head`), which keeps track
 * of where the next byte will be stored in the buffer.
 * 
 * @param None
 * @return void
 */
void uart4r_Isr() interrupt 11
{	
    u16 var_auxiliar; 																	// Temporary variable to store the current head index of the receive buffer.

    // SCON2R is the UART4 receive control register, and the flag is cleared here.
    SCON2R &= 0XFE;																			// Clear the receive interrupt flag (RI) for UART4.
    
    // Store the current reception head index in the temporary variable.
		// The reception index is stored in this variable so we can update the buffer structure without losing it. Additionally, this prevents the interrupt from being called before
		// we update the structure. In other words, the interrupt is only triggered when we assign the value of SBUF2_RX to the buffer at the index saved by var_auxiliar.
    var_auxiliar = Uart_Struct[UART4].rx_head;					// Save the current `rx_head` index from the UART4 structure into `var_auxiliar`.
		
    // Increment the `rx_head` index to point to the next available position in the receive buffer.
    Uart_Struct[UART4].rx_head++;                        // Update the `rx_head` index to the next position.

    // Apply circular buffer wrap-around to ensure that the buffer index does not exceed the buffer size.
    Uart_Struct[UART4].rx_head &= SERIAL_COUNT;          // Use bitwise AND to wrap around the buffer size if necessary.
    
    // Store the received byte from UART4 (SBUF2_RX) into the buffer at the position indicated by `var_auxiliar`.
    Uart_Struct[UART4].rx_buf[var_auxiliar] = SBUF2_RX;  // Place the received byte into the receive buffer.
}


void uart5t_Isr() interrupt 12
{
	EA = 0;
	SCON3T &= 0XFE;
	if(Uart_Struct[UART5].tx_head != Uart_Struct[UART5].tx_tail)
	{
		SBUF3_TX = Uart_Struct[UART5].tx_buf[Uart_Struct[UART5].tx_tail];	
		Uart_Struct[UART5].tx_tail++;
		Uart_Struct[UART5].tx_tail &= SERIAL_COUNT;
	}
	else
	{
		Uart_Struct[UART5].tx_flag = 0;
	#ifdef UART5485
		TR5 = 0;
	#endif
	}
	EA = 1;
}

void uart5r_Isr() interrupt 13
{
	EA = 0;
	SCON3R &= 0XFE;
	Uart_Struct[UART5].rx_buf[Uart_Struct[UART5].rx_head] = SBUF3_RX;
	Uart_Struct[UART5].rx_head++;
	Uart_Struct[UART5].rx_head &= SERIAL_COUNT;	
	EA = 1;
}

void uart3_Isr() interrupt 16
{
	EA = 0;
	if((SCON1 & 0X01))
	{
		SCON1 = 0X90;
		SCON1 &= 0XFE;
		Uart_Struct[UART3].rx_buf[Uart_Struct[UART3].rx_head] = SBUF1;
		Uart_Struct[UART3].rx_head++;
		Uart_Struct[UART3].rx_head &= SERIAL_COUNT; 
	}
	if((SCON1 & 0X02))
	{
		SCON1 = 0X90;
		SCON1 &= 0XFD;
		if(Uart_Struct[UART3].tx_head != Uart_Struct[UART3].tx_tail)
		{
			SBUF1 = Uart_Struct[UART3].tx_buf[Uart_Struct[UART3].tx_tail];	
			Uart_Struct[UART3].tx_tail++;
			Uart_Struct[UART3].tx_tail &= SERIAL_COUNT;
		}
		else
		{
			Uart_Struct[UART3].tx_flag = 0;
		#ifdef UART3485
			TR3 = 0;
		#endif
		}
	}
	EA = 1;
}