#ifndef __T5LOS8051_H__
#define __T5LOS8051_H__


sfr	P0		=	0x80;		/********Porta P0*******/
sfr	SP		=	0x81;		/********Ponteiro de pilha*******/
sfr DPL		=	0x82;		/********Ponteiro de dados DPTR*******/
sfr DPH		=	0x83;		/********Ponteiro de dados DPTR*******/
sfr PCON	=	0x87;		/********.7 Configuração da taxa de transmissão do UART2*******/
sfr TCON	=	0x88;		/********Registrador de controle T0 e T1*******/

sbit	TF1 =	TCON^7;		/********Gatilho de interrupção do T1*******/
sbit	TR1	=	TCON^6;		
sbit	TF0	=	TCON^5;		/********Gatilho de interrupção do T0*******/
sbit	TR0	=	TCON^4;
sbit	IE1	=	TCON^3;		/********Interrupção externa 1*******/
sbit	IT1	=	TCON^2;		/********Modo de gatilho da interrupção externa 1 - 0: disparo em nível baixo, 1: disparo na borda de descida*******/
sbit	IE0	=	TCON^1;		/********Interrupção externa 0*******/
sbit	IT0	=	TCON^0;		/********Modo de gatilho da interrupção externa 0 - 0: disparo em nível baixo, 1: disparo na borda de descida*******/

sfr	TMOD	=	0x89;		/********Seleção de modo do T0 e T1, igual ao 8051*******/
sfr	TH0 	=	0x8C;		
sfr TL0 	=	0x8A;
sfr TH1 	=	0x8D;
sfr TL1 	=	0x8B;

sfr CKCON	=	0x8E;		/********Operação da CPU*******/
sfr	P1		=	0x90;
sfr	DPC		=	0x93;		/********Modo de mudança do DPTR após a instrução MOVX - 0: não muda, 1: +1, 2: -1*******/
sfr PAGESEL	=	0x94;		/********Deve ser 0x01*******/
sfr	D_PAGESEL	=	0x95;	/********Deve ser 0x02*******/

sfr SCON0	=	0x98;		/********Interface de controle do UART2, igual ao 8051*******/
sbit	TI0	=	SCON0^1;
sbit	RI0	=	SCON0^0;
sfr	SBUF0	=	0x99;		/********Interface de transmissão e recepção de dados do UART2*******/
sfr	SREL0H	=	0xBA;		/********Configuração da taxa de transmissão, quando ADCON for 0x80*******/
sfr	SREL0L	=	0xAA;

sfr	SCON1	=	0x9B;		/********Interface de controle do UART3*******/
sfr	SBUF1	=	0x9C;
sfr	SREL1H	=	0xBB;
sfr	SREL1L	=	0x9D;

sfr	IEN2	=	0x9A;		/********Controlador de habilitação de interrupção SFR .7~.1 devem ser 0 .0 Bit de habilitação de interrupção do UART3*******/
sfr	P2		=	0xA0;
sfr	IEN0	=	0xA8;		/********Controlador de habilitação de interrupção 0*******/
sbit	EA	=	IEN0^7;		/********Bit de controle geral de interrupção*******/
sbit	ET2	=	IEN0^5;		/********Bit de controle de interrupção do temporizador 2*******/
sbit	ES0	=	IEN0^4;		/********UART2*******/
sbit	ET1	=	IEN0^3;		/********T1*******/
sbit	EX1	=	IEN0^2;		/********Interrupção externa 1*******/
sbit	ET0	=	IEN0^1;		/********T0*******/
sbit	EX0	=	IEN0^0;		/********Interrupção externa 0*******/

sfr	IP0		=	0xA9;				/********Controlador de prioridade de interrupção 0*******/
sfr	P3		=	0xB0;
sfr	IEN1	=	0xB8;				/********Controlador de habilitação de interrupção******/
sbit	ES3R	=	IEN1^5;			/*****Bit de controle de habilitação de interrupção de recepção do UART5****/
sbit	ES3T	=	IEN1^4;			/*****Bit de controle de habilitação de interrupção de recepção do UART5****/
sbit	ES2R	=	IEN1^3;			/*****Bit de controle de habilitação de interrupção de recepção do UART4****/
sbit	ES2T	=	IEN1^2;			/*****Bit de controle de habilitação de interrupção de recepção do UART4****/
sbit	ECAN	=	IEN1^1;			/********Bit de controle de habilitação de interrupção CAN******/

sfr	IP1		=	0xB9;				/********Controlador de prioridade de interrupção 0*******/
sfr	IRCON2	=	0xBF;
sfr	IRCON 	=	0xC0;
sbit	TF2	=	IRCON^6;			/********Indicador de gatilho de interrupção T2*******/
sfr	T2CON	=	0xC8;				/********Registrador de controle T2********/
sbit	TR2	=	T2CON^0;			/***********Habilitação do T2***********/
sfr	TRL2H	=	0xCB;
sfr	TRL2L	=	0xCA;
sfr	TH2 	=	0xCD;
sfr	TL2 	=	0xCC;

sfr	PSW		=	0xD0;
sbit	CY	=	PSW^7;
sbit	AC	=	PSW^6;
sbit	F0	=	PSW^5;
sbit	RS1	=	PSW^4;
sbit	RS0	=	PSW^3;
sbit	OV	=	PSW^2;
sbit	F1	=	PSW^1;
sbit	P	=	PSW^0;
sfr	ADCON	=	0xD8;
sfr	ACC		=	0xE0;
sfr	B 		=	0xF0;

/******Definições de expansão de hardware*********/
/******Acesso à memória de variáveis DGUS*********/
sfr	RAMMODE	=	0xF8;				/******Registrador de controle da interface de acesso à memória de variáveis DGUS*********/
sbit	APP_REQ	=	RAMMODE^7;
sbit	APP_EN	=	RAMMODE^6;
sbit	APP_RW	=	RAMMODE^5;
sbit	APP_ACK	=	RAMMODE^4;
sfr ADR_H	=	0xF1;
sfr ADR_M	=	0xF2;
sfr ADR_L	=	0xF3;
sfr ADR_INC	=	0xF4;
sfr DATA3	=	0xFA;
sfr DATA2	=	0xFB;
sfr DATA1	=	0xFC;
sfr DATA0	=	0xFD;


//UART4
sfr	SCON2T	=	0x96;					/******Controle de transmissão do UART4********/
sfr	SCON2R	=	0x97;					/******Controle de recepção do UART4*********/
sfr	BODE2_DIV_H	=	0xD9;				/******Configuração da taxa de transmissão********/
sfr	BODE2_DIV_L	=	0xE7;
sfr	SBUF2_TX	=	0x9E;				/******Interface de transmissão de dados do UART4********/
sfr	SBUF2_RX	=	0x9F;				/******Interface de recepção de dados do UART4*********/

//UART5
sfr	SCON3T	=	0xA7;					
sfr	SCON3R	=	0xAB;
sfr	BODE3_DIV_H	=	0xAE;
sfr	BODE3_DIV_L	=	0xAF;
sfr	SBUF3_TX	=	0xAC;
sfr	SBUF3_RX	=	0xAD;

//Comunicação CAN
sfr	CAN_CR	=	0x8F;
sfr	CAN_IR	=	0x91;
sfr	CAN_ET	=	0xE8;

//GPIO
sfr	P0MDOUT	=	0xB7;
sfr	P1MDOUT	=	0xBC;
sfr	P2MDOUT	=	0xBD;
sfr	P3MDOUT	=	0xBE;
sfr	MUX_SEL	=	0xC9;
sfr	PORTDRV	=	0xF9;				/******Força do driver de saída*********/

//MAC & DIV
sfr	MAC_MODE	=	0xE5;
sfr	DIV_MODE	=	0xE6;

//Interface de expansão de SFR
sfr	EXADR	=	0xFE;
sfr	EXDATA	=	0xFF;

#endif
