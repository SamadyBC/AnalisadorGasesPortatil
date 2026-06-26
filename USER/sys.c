#include <sys.h>

// Verifica se DATA3 do endereço especificado foi zerado e sai se for o caso
void wait_ok(unsigned int addr) {
    ADR_H = 0x00;
    ADR_M = (unsigned char)(addr >> 8);
    ADR_L = (unsigned char)(addr);
    ADR_INC = 0x00;
    do {
        for(addr = 0; addr < 1000; addr++) {  // Libera espaço de variável por um tempo
            DATA2 = DATA1;
        }
        RAMMODE = 0xAF;
        while(APP_ACK == 0);
        APP_EN = 1;
        while(APP_EN == 1);
        RAMMODE = 0x00;
    } while(DATA3 != 0);
}

// Lê e escreve na Flash de 256KW do T5L
// mod = 0x5A para leitura, mod = 0xA5 para escrita
// addr = endereço da variável DGUS (deve ser par); addr_flash = endereço de leitura da flash (deve ser par); len = comprimento dos dados (deve ser par)
void T5L_Flash(unsigned char mod, unsigned int addr, long addr_flash, unsigned int len) {
    ADR_H = 0x00;
    ADR_M = 0x00;
    ADR_L = 0x04;
    ADR_INC = 0x01;
    RAMMODE = 0x8F;  // Inicia a leitura da Flash
    while(APP_ACK == 0);
    DATA3 = mod;
    DATA2 = (unsigned char)(addr_flash >> 16);
    DATA1 = (unsigned char)(addr_flash >> 8);
    DATA0 = (unsigned char)(addr_flash & 0xFE);
    APP_EN = 1;
    while(APP_EN == 1);
    DATA3 = (unsigned char)(addr >> 8);
    DATA2 = (unsigned char)(addr & 0xFE);
    DATA1 = (unsigned char)(len >> 8);
    DATA0 = (unsigned char)(len & 0xFE);
    APP_EN = 1;
    while(APP_EN == 1);
    RAMMODE = 0x00;
    wait_ok(0x0004);  // Aguarda a leitura dos dados
}

// Lê dados da variável DGUS
// addr = endereço da variável DGUS; *buf = ponteiro para onde os dados serão lidos; len = comprimento dos dados
void read_dgusii_vp(unsigned int addr, unsigned char *buf, unsigned int len) {
    unsigned char i = (unsigned char)(addr & 0x01);
    addr = addr / 2;
    ADR_H = 0x00;
    ADR_M = (unsigned char)(addr >> 8);
    ADR_L = (unsigned char)(addr);
    ADR_INC = 0x01;
    RAMMODE = 0xAF;
    while(APP_ACK == 0);
    while(len > 0) {
        APP_EN = 1;
        while(APP_EN == 1);
        if((i == 0) && (len > 0)) {  
            *buf++ = DATA3;
            *buf++ = DATA2;
            i = 1;
            len--;
        }
        if((i == 1) && (len > 0)) {
            *buf++ = DATA1;
            *buf++ = DATA0;
            i = 0;
            len--;
        }
    }
    RAMMODE = 0x00;
}

// Escreve dados na variável DGUS
// addr = endereço da variável DGUS; *buf = ponteiro para os dados a serem escritos; len = comprimento dos dados
void write_dgusii_vp(unsigned int addr, unsigned char *buf, unsigned int len) {
    unsigned char i = (unsigned char)(addr & 0x01);
    addr = addr / 2;
    ADR_H = 0x00;
    ADR_M = (unsigned char)(addr >> 8);
    ADR_L = (unsigned char)(addr);
    ADR_INC = 0x01;
    RAMMODE = 0x8F;
    while(APP_ACK == 0);
    if(i && len > 0) {
        RAMMODE = 0x83;
        DATA1 = *buf++;
        DATA0 = *buf++;
        APP_EN = 1;
        while(APP_EN == 1);
        len--;
    }
    RAMMODE = 0x8F;
    while(len >= 2) {
        DATA3 = *buf++;
        DATA2 = *buf++;
        DATA1 = *buf++;
        DATA0 = *buf++;
        APP_EN = 1;
        while(APP_EN == 1);
        len -= 2;
    }
    if(len) {
        RAMMODE = 0x8C;
        DATA3 = *buf++;
        DATA2 = *buf++;
        APP_EN = 1;
        while(APP_EN == 1);
    }
    RAMMODE = 0x00;
}

// Configura e ativa o Watchdog Timer (WDT)
void wdt_on() {
    MUX_SEL = MUX_SEL & 0xFD;  	// Desliga o WDT antes de configurar o tempo de overflow
    ADR_H = 0xFF;
    ADR_M = 0x00;
    ADR_L = 0x1B;
    RAMMODE = 0x8F;							// Configura a interface de controle da memoria RAM para escrita de dados.
    DATA3 =  0x0C; 							// Para que o tempo de overflow seja de 1s o valor deve ser 206.4384MHz, 0x0C4E0000. Uma vez que, a cada pulso de clock, eh executado uma instrucao.
    DATA2 =  0x4E; 							// Para que o tempo de overflow seja de 2s, deve-se configurar para 412.876MHz, 0x189C0000. 
    DATA1 =  0x00; 							// Ou seja, o tempo de overflow do WDT eh proporcional a frequencia principal da CPU. 
    DATA0 =  0x00; 
    APP_EN = 1;
    while(APP_EN == 1);
    RAMMODE = 0x00;
    MUX_SEL = MUX_SEL | 0x02;  	// Ativa o WDT
}

// Desativa o Watchdog Timer (WDT)
void wdt_off() {
    MUX_SEL = MUX_SEL & 0xFD;
}

// Alimenta o Watchdog Timer (WDT)
void wdt_rst() {
    MUX_SEL = MUX_SEL | 0x01;
}

// Inicializa a CPU T5L OS
void init_cpu() {
    CKCON = 0x00;
    T2CON = 0x70;
    DPC = 0x00;
    PAGESEL = 0x01;
    D_PAGESEL = 0x02; // RAM de dados 08000-0FFFF
    MUX_SEL = 0x60;  	// Exponha UART2 e UART3, desative WDT
    RAMMODE = 0x00;  	// Não ocupa memória variável DGUS
    PORTDRV = 0x01;  	// Intensidade de IO de +/-8mA
    IEN0 = 0x80;  		// Ativada a interrupcao geral para poder utilizar a interrupcao da UART4
    IEN1 = 0x00;
    IEN2 = 0x00;
    IP0 = 0x00;  			// Prioridade de interrupção padrão
    IP1 = 0x00;
    P0 = 0x00;  			// Configuração de IO, saída desligada (depende de P0MDOUT)
    P1 = 0x00;
    P2 = 0x00;
    P3 = 0x00;
    P0MDOUT = 0x50;  // P0 0101 0000
    P1MDOUT = 0x00;  // P1 0000 0000
    P2MDOUT = 0x00;  // P2 0000 0000
    P3MDOUT = 0x00;  // P3 0000 0000
    ADCON = 0x80;  // Configuração UART2 8N1 115200
    SCON0 = 0x50;
    SREL0H = 0x03;  // Baud rate = FCLK / 64 * (1024 - SREL)
    SREL0L = 0xE4;
    SCON1 = 0x90;  // Configuração UART3 8N1 115200
    SREL1H = 0x03;  // Baud rate = FCLK / 32 * (1024 - SREL1)
    SREL1L = 0xC8;
    SCON2T = 0x80;  // Configuração UART4 8N1 115200
    SCON2R = 0x80;
    BODE2_DIV_H = 0x00;  // Baud rate = FCLK / 8 * DIV
    BODE2_DIV_L = 0xE0;
    SCON3T = 0x80;  // Configuração UART5 8N1 115200
    SCON3R = 0x80;
    BODE3_DIV_H = 0x00;  // Baud rate = FCLK / 8 * DIV
    BODE3_DIV_L = 0xE0;
    TMOD = 0x11;  // T0 16-bit Timer
    TH0 = 0x00;
    TL0 = 0x00;
    TR0 = 0;
    TCON = 0x05;  // EX0 EX1 são interrupções de borda de descida
    TH1 = 0x00;  // T1 16-bit Timer
    TL1 = 0x00;
    TR1 = 0;
    T2CON = 0x71;  // T2 16-bit Autoload mode
    TH2 = 0x00;
    TL2 = 0x00;
    TRL2H = 0xFF;  // Timer de 10us
    TRL2L = 0x54;
}

// Funções de interface com o RTC RX8130, SDA com pull-up de 10K a 3.3V
// Execute init_rtc() uma vez na inicialização, e depois rdtime() a cada 0.5 segundos para ler o tempo e atualizar o DGUS

sbit SDA = P3^3;
sbit SCL = P3^2;

void SDA_IN() {
    P3MDOUT = P3MDOUT & 0xF7;
}

void SDA_OUT() {
    P3MDOUT = P3MDOUT | 0x0C;
}

// Delay em microssegundos
void delayus(unsigned char t) {
    char i;
    while(t) {
        for(i = 0; i < 6; i++) { i = i; }
        t--;
    }
}

// Delay em milisegundos
void delayms(unsigned short t){
    unsigned int i;  // Use um tipo maior para suportar o número maior de iterações
    while(t) {
        for(i = 0; i < 2285; i++) { i = i; }  // Loop ajustado para aproximadamente 1 ms de delay
        t--;
    }
}

void i2cstart() {
    SDA_OUT();
    SDA = 1;
    SCL = 1;
    delayus(15);
    SDA = 0;
    delayus(15);
    SCL = 0;
    delayus(15);

}

void i2cstop() {
    SDA_OUT();
    SDA = 0;
    SCL = 1;
    delayus(15);
    SDA = 1;
    delayus(15);
    SDA_IN();
}

void mack() {
    SDA_OUT();
    SDA = 0;
    delayus(5);
    SCL = 1;
    delayus(5);
    SCL = 0;
    delayus(5);
}

void mnak() {
    SDA_OUT();
    SDA = 1;
    delayus(5);
    SCL = 1;
    delayus(5);
    SCL = 0;
    delayus(5);
}

void cack() {
    
		unsigned char i;

    SDA_IN(); //Continuar processo de depuracao a partir desse ponto
    SDA = 1;
    delayus(5);
    SCL = 1;
    delayus(5);

    for(i = 0; i < 50; i++) {
        if(!SDA) {
            break;
        }
        delayus(5);
    }

    SCL = 0;
    delayus(5);
    SDA_OUT();

    return;
}

// Escreve 1 byte via I2C
void i2cbw(unsigned char dat) {
		
    char i;
	
    SDA_OUT();
		
		for(i = 0; i < 8; i++) {
        if(dat & 0x80) SDA = 1;
        else SDA = 0;
        dat = (dat << 1);
        delayus(5);
        SCL = 1;
        delayus(5);
        SCL = 0;
        delayus(5);
    }
		
		cack();
		
		return;
}

// Lê 1 byte via I2C
unsigned char i2cbr() {
    char i;
    unsigned char dat = 0;
    SDA_IN();
    for(i = 0; i < 8; i++) {
        delayus(5);
        SCL = 1;
        delayus(5);
        dat = (dat << 1);
        if(SDA) dat = dat | 0x01;
        else dat = dat & 0xFE;
        SCL = 0;
        delayus(5);
    }
    return dat;
}

// Verifica se o RX8130 caiu, se sim, inicializa o RX8130 e configura o tempo para 2017.01.01 00:00:00
void init_rtc() {
    unsigned char i;
    // Verifica se ocorreu uma queda de energia
    i2cstart();
    i2cbw(0x64);
    i2cbw(0x1D);
    i2cstop();
    i2cstart();
    i2cbw(0x65);
    i = i2cbr();
    mack();
    i2cbr();
    mnak();
    i2cstop();
    if((i & 0x02) == 0x02) {
        // Reconfigura o tempo
        i2cstart();  // 30=00
        i2cbw(0x64);
        i2cbw(0x30);
        i2cbw(0x00);
        i2cstop();
        i2cstart();  // 1C-1F=48 00 40 10
        i2cbw(0x64);
        i2cbw(0x1C);
        i2cbw(0x48);
        i2cbw(0x00);
        i2cbw(0x40);
        i2cbw(0x10);
        i2cstop();
        i2cstart();  // 10-16=RTC settings in BCD format
        i2cbw(0x64);
        i2cbw(0x10);
        i2cbw(0x00);  // segundos
        i2cbw(0x00);  // minutos
        i2cbw(0x00);  // horas
        i2cbw(0x01);  // semana
        i2cbw(0x01);  // dia
        i2cbw(0x01);  // mês
        i2cbw(0x17);  // ano
        i2cstop();
        i2cstart();  // 1E-1F 00 10
        i2cbw(0x64);
        i2cbw(0x1E);
        i2cbw(0x00);
        i2cbw(0x10);
        i2cstop();
    }
}

// Lê o tempo do RTC e escreve no espaço de variáveis do DGUS
// Deve ser chamado a cada 0.5 segundos no programa principal
void rdtime() {
    unsigned char rtcdata[8];
    unsigned char i, n, m;
    i2cstart();
    i2cbw(0x64);
    i2cbw(0x10);
    i2cstop();
    i2cstart();
    i2cbw(0x65);
    for(i = 6; i > 0; i--) {
        rtcdata[i] = i2cbr();
        mack();
    }
    rtcdata[0] = i2cbr();
    mnak();
    i2cstop();
    for(i = 0; i < 3; i++) {  // Converte ano/mês/dia para HEX
        n = rtcdata[i] / 16;
        m = rtcdata[i] % 16;
        rtcdata[i] = n * 10 + m;
    }
    for(i = 4; i < 7; i++) {  // Converte hora/minuto/segundo para HEX
        n = rtcdata[i] / 16;
        m = rtcdata[i] % 16;
        rtcdata[i] = n * 10 + m;
    }
    // Trata o formato dos dados da semana
    n = 0;
    m = rtcdata[3];
    for(i = 0; i < 7; i++) {
        if(m & 0x01) break;
        n++;
        m = (m >> 1);
    }
    rtcdata[3] = n;
    rtcdata[7] = 0x00;
    write_dgusii_vp(0x0010, rtcdata, 0x04);  // Escreve no espaço de variáveis do DGUS
}



