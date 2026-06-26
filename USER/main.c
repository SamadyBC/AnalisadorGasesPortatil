/**
 * @file main.c
 * @author Samady Biasoli Correa
 * @brief Gas Sensor Control and Calibration System
 *
 * This file contains the implementation of a gas sensor control and calibration system,
 * primarily focused on CO2 and O2 measurements. The system interfaces with ADS1115 ADC
 * for O2 sensing and uses UART communication for CO2 sensor readings. Key features include:
 *
 * - System and GPIO initialization
 * - CO2 sensor reading and averaging
 * - O2 sensor reading using ADS1115 ADC
 * - Calibration routines for CO2 sensor (Fresh Air and Nitrogen)
 * - Specific gas calibration for both CO2 and O2
 * - I2C communication protocols for ADS1115
 * - UART communication for CO2 sensor
 * - Utility functions for system operations (e.g., beep, countdown)
 *
 * The program is designed to work with a DWIN display system, utilizing DGUS II
 * for data visualization and user interface interactions. It provides comprehensive
 * gas sensing capabilities with calibration options for accurate measurements in
 * various environments.
 */


//==============================================================================
//---------------------------------Includes-------------------------------------
//==============================================================================

#include "sys.h"
#include "GPIO.h"
#include "uart.h"
#include "norflash.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

//==============================================================================
//---------------------------------Defines--------------------------------------
//==============================================================================

#define DELAY_TIME 1000
#define BAUD_RATE 9600
#define FRESH_AIR_O2_PERCENT 20.90
#define PRESSAO_NIVEL_MAR 1013.2
#define O2_READINGS_NUMBER 5 
#define CO2_READINGS_NUMBER 5
#define READINGS_NUMBER 5
#define BME_READINGS_NUMBER 5

// Definições do ADS1115
#define ADS1115_ADDRESS 0x48  // I2C address of ADS1115
#define ADS1115_REG_CONVERSION 0x00  // Address of conversion register
#define ADS1115_REG_CONFIG     0x01  // Address of configuration register
#define CONFIG_OS_SINGLE       0x8000  // Start Conversion - 0x8000
#define CONFIG_MUX_AIN0        0x4000  // Read AIN0 relative to GND
#define CONFIG_PGA_0_256V      0x0E00  // Input range ±0.256V
#define CONFIG_MODE_SINGLE     0x0000  //  Continuous conversion mode = 0x0000 - Single conversion mode = 0x1000
#define CONFIG_DR_128SPS       0x0080  // Data rate 128 samples per second
#define CONFIG_COMP_QUE_DISABLE 0x0003  // Disable comparator
#define ADC_TO_VOLTAGE_FACTOR (0.256 / 32767.0) // para single shot = 32767.0 para leitura continua = 65535.0
#define ADC_TO_O2_FACTOR 0.0167 // Esse valor pode estar errado
#define VOLTAGE_TO_O2_FACTOR 1900

// Enderecos da memoria flash onde sao armazenados os valores das variveis de offset e fator de conversao
#define NOR_ADDRESS_O2_OFFSET 0x00000A
#define NOR_ADDRESS_CO2_OFFSET 0x00000E
#define NOR_ADDRESS_O2_CF 0x000012
#define NOR_ADDRESS_CO2_CF 0x000016

// Definições do BME280
#define BME280_ADDRESS 0x77  // Endereço I2C padrão do BME280
#define BME280_REGISTER_CHIPID 0xD0
#define BME280_REGISTER_RESET 0xE0
#define BME280_REGISTER_CONTROL 0xF4
#define BME280_REGISTER_CONFIG 0xF5
#define BME280_REGISTER_PRESSUREDATA 0xF7
#define BME280_REGISTER_TEMPDATA 0xFA
#define BME280_REGISTER_HUMIDDATA 0xFD

// Definicoes do K33
#define K33_ADDRESS 0x68
#define READRAMCMD_2BYTES 0X22
#define CO2VALUE_MEMORYADDRESS 0x0008 // Ou remover os 2 zeros iniciais para fazer envio.
// Define o endereço do comando de calibração (para K33-ICB)
#define CALIBRATION_RAM_ADDRESS 0x0032
// Define o comando de calibração de "ar fresco" (Background)
#define CALIBRATION_CMD_MSB 0x7C
#define CALIBRATION_CMD_LSB 0x06
// Define o endereço de memória que armazena o próprio endereço I2C do sensor
#define I2C_ADDRESS_IN_RAM 0x0020
// Define o comando "Read RAM" (0x2) para ler "1 byte" (0x1)
#define READRAMCMD_1BYTE 0x21

//==============================================================================
//--------------------------------Variables-------------------------------------
//==============================================================================

sbit GPIO_PIN = P1^0;
sbit GPIO_PIN1 = P1^1;
sbit GPIO_PIN2 = P1^2;
u16 input_num;
u32 baud_rate = 9600;

extern xdata DATABUFF Uart_Struct[];
float Read_CO2; 											// Global variable that storages the value of the CO2 readings
float Read_O2;												// Global variable that storages the value of the O2 readings
float Calibrated_O2 = 1;									// Global variable that storages the value of the Calibrated O2
float PressureCompensated_O2;					// Global variable that storages the value of the Pressure Compensated O2
s32 Read_Temperature;									// Global variable that storages the value of the Temperature readings
u32 Read_Pressure;										// Global variable that storages the value of the Pressure readings
float Read_PressureFloat;
float Read_TemperatureFloat;
float CO2_Conversion_Factor = 1; 			// Global variable that storages the value of the CO2 conversion factor readings
float O2_Conversion_Factor = 1;				// Global variable that storages the value of the O2 conversion factor readings
float CO2_Offset  = 0;								// Global variable that storages the value of the CO2 offset value is given in percent
float O2_Offset  = 0;									// Global variable that storages the value of the O2 offset value is given in percent
bool First_O2Average = true;							 // Control variable that stores the value of the reading logic.
float O2_ValuesArray[O2_READINGS_NUMBER];
int O2_CurrentIndex;
bool First_CO2Average = true;
float CO2_ValuesArray[CO2_READINGS_NUMBER];
int CO2_CurrentIndex;
int First_PressureAverage = true;
float Pressure_ValuesArray[BME_READINGS_NUMBER];
int Pressure_CurrentIndex;
//Standard Deviation and Average
float co2_average = 0.0f;
float co2_standard_deviation = 0.0f;


//Variaveis de Calibracao de Temperatura
u16 dig_T1;
s16 dig_T2;
s16 dig_T3;
//Variaveis de Calibracao de Pressao
u16 dig_P1;
s16 dig_P2;
s16 dig_P3;
s16 dig_P4;
s16 dig_P5;
s16 dig_P6;
s16 dig_P7;
s16 dig_P8;
s16 dig_P9;
//Variavel de Calibracao
s32 t_fine;

//==============================================================================
//--------------------------------PROTOTYPE-------------------------------------
//==============================================================================

void GpioInit();
void SystemInit();
float ReadCO2_SensorUart();
float ReadO2_Sensor();
void FreshAir_O2Calibration();
void FreshAirUart_CO2Calibration();
void ZeroUart_CO2Calibration();
void Nitrogen_O2Calibration();
void SpecificGas_CO2Calibration(u16 CO2_Parameter);
void SpecificGas_O2Calibration(u16 O2_Parameter);
float Calculate_Average(int num_readings, int sensor_specification);
float Calculate_StandardDeviation(float ValuesArray[READINGS_NUMBER], float average);
float Calibrate_O2Reading(float o2_reading);
float Calculate_CurrentPressureFactor(); //Calcula a diferenca de pressao
float PressureCompensate_O2Reading(float o2_reading);
void Show_O2Value();
void Show_CO2Value();

// ADS1115 related functions
void WriteADS1115Config(u16 config);
u16 ReadADS1115Conversion();
void ConfigureADS1115();


void Set_O2Offset(float offset);
void Get_O2Offset();
void Set_CO2Offset(float offset);
void Get_CO2Offset();
void Set_O2ConversionFactor(float cf);
void Get_O2ConversionFactor();
void Set_CO2ConversionFactor(float cf);
void Get_CO2ConversionFactor();

//Funcoes Relativas ao BME280
void Bmei2c_write(u8 reg_addr, u8 dt);
u8 Bmei2c_read(u8 reg_addr);
s32 Bme280_read_temperature();
u32 Bme280_read_pressure();
void Bme280_init();
void ReadBME_Sensor();

//==============================================================================
//---------------------------------- INIT---------------------------------------
//==============================================================================

/**
 * Call a function that defines the PORT and the PIN as output.
 *
 * @param none
 * @return void
 */

 void GpioInit(){
	
	SetPinOut(GPIO_PORT_1,GPIO_PIN);
	SetPinOut(GPIO_PORT_1,GPIO_PIN1);
	SetPinOut(GPIO_PORT_1,GPIO_PIN2);
}
 
/**
 * Call the inicpu function from DWIN's C51 LIBRARY. It basically
 * sets the configuration registers.
 * Call the initGPIO function.
 *
 * @param none
 * @return void
 */


void SystemInit()
{
	init_cpu();									// System initialization
	GpioInit();									// GPIO pin initialization
	UartInit(UART4, BAUD_RATE); // UART4 initialization
	ConfigureADS1115();
}

//==============================================================================
//--------------------------------FUNCTIONS-------------------------------------
//==============================================================================


float ReadCO2_SensorUart(){
		// Comando Modbus RTU para ler o registrador IR4 (CO2) no endereço "Any Sensor" (0xFE)
    // Estrutura: [Endereço][Função][Reg Hi][Reg Lo][Quant Hi][Quant Lo][CRC Lo][CRC Hi]
    //0xFE, 0x04, 0x00, 0x00, 0x00, 0x01, 0x25, 0xC5}; - check status
		u8 Cmd[8] = {0xFE, 0x04, 0x00, 0x03, 0x00, 0x01, 0xD5, 0xC5}; // [cite: 1191, 1299]

    u16 High, Low, CO2_Raw;
    float CO2_PPM;     
		u16 addr_byte;
		u16 cmd_status;
		u16 cod_excessao;
    u8* Ptr = Cmd;

    // 1. Limpa o buffer da UART para evitar resíduos de comunicações anteriores
    Reset_Buffer_Uart(UART4);
    
    // 2. Envia o comando de 8 bytes (Modbus RTU usa CRC de 16 bits) 
    Uart_Send_Data(UART4, 8, Ptr);

    // 3. Aguarda o tempo de processamento do sensor (Max 180ms por especificação) 
    // 250ms é um valor seguro para garantir que todos os 7 bytes da resposta chegaram
    delayms(500); 

    // 4. Processa a resposta (Resposta Modbus para Função 04 com 1 registrador tem 7 bytes) [cite: 1193]
    // Estrutura da Resposta: [ID][Func][ByteCount][DataHigh][DataLow][CRCLo][CRCHi]

		addr_byte = Uart_Struct[UART4].rx_buf[0];
		cmd_status = Uart_Struct[UART4].rx_buf[1];
		cod_excessao = Uart_Struct[UART4].rx_buf[2];
		
    // Verifica se o byte de função na resposta é 0x04 (sucesso) [cite: 1193]
    if (Uart_Struct[UART4].rx_buf[1] == 0x04) {
        
        High = Uart_Struct[UART4].rx_buf[3]; // 4º byte da resposta (MSB) [cite: 1193]
        Low  = Uart_Struct[UART4].rx_buf[4]; // 5º byte da resposta (LSB) [cite: 1193]

        // Calcula o valor bruto combinando os bytes
        CO2_Raw = (High << 8) | Low; 

        // 5. Ajuste de escala conforme o modelo K33 (Alguns modelos dividem por 10 no envio) 
        // Se o sensor enviar 40, o valor real é 400 PPM.
        CO2_PPM = (float)CO2_Raw * 10.0f; 
			
				if(CO2_PPM > 10000){
					CO2_PPM = 0;
				}

				//write_dgusii_vp(0x3450, (u8*)&debug, 1);
				//write_dgusii_vp(0x2950, (u8*)&addr_byte, 1);
        //write_dgusii_vp(0x2850, (u8*)&cmd_status, 1);
				//write_dgusii_vp(0x2750, (u8*)&cod_excessao, 1);
				//write_dgusii_vp(0x3350, (u8*)&High, 1);
				//write_dgusii_vp(0x3250, (u8*)&Low, 1);
				//write_dgusii_vp(0x2650, (u8*)&CO2_Raw, 1);
				//write_dgusii_vp(0x2550, (u8*)&CO2_PPM, 2); 

        return CO2_PPM; 
    } else {
        // Caso ocorra erro ou exceção Modbus [cite: 1016, 1197]
				//write_dgusii_vp(0x3450, (u8*)&debug, 1);
				//write_dgusii_vp(0x2950, (u8*)&addr_byte, 1);
				//write_dgusii_vp(0x2850, (u8*)&cmd_status, 1);
				//write_dgusii_vp(0x2750, (u8*)&cod_excessao, 1);
        return -1.0f; 
    }
}

void FreshAirUart_CO2Calibration(){
    // Command to prepare the sensor for calibration
    u8 cmd1[8] = {0xFE, 0x06, 0x00, 0x00, 0x00, 0x00, 0x9D, 0xC5}; // Decimal: 254 - 6 - 0 - 0 - 0 - 0 - 157 - 197
    // Command to initiate the calibration process
    u8 cmd2[8] = {0xFE, 0x06, 0x00, 0x01, 0x7C, 0x06, 0x6C, 0xC7}; // Decimal: 254 - 6 - 0 - 1 - 124 - 6 - 108 - 199
    // Command to verify if the calibration was successful
    u8 cmd3[8] = {0xFE, 0x03, 0x00, 0x00, 0x00, 0x01, 0x90, 0x05}; // Decimal: 254 - 3 - 0 - 0 - 0 - 1 - 144 - 5
		//
		u8 reply3[8] = {0xFE, 0x03, 0x02, 0x00, 0x20, 0xAD, 0x88};
    u8* ptr;
    int i;
		u16 debug_var;

    // Iterate through the commands for calibration steps
    for (i = 0; i < 3; i++) {  
        // Clear the UART buffer before sending each command
        Reset_Buffer_Uart(UART4);

        // Switch case to send the appropriate command at each step
        switch (i) {
            case 0: // First step: send cmd1 to prepare the sensor for calibration
                ptr = cmd1;
                Uart_Send_Data(UART4, 8, ptr);
                delayms(500);  // Wait for 500ms after the first command
                break;
            case 1: // Second step: send cmd2 to initiate calibration
                ptr = cmd2;
                Uart_Send_Data(UART4, 8, ptr);
								delayms(500);  // Wait for 500ms after the second command
                break;
            case 2: // Third step: send cmd3 to verify calibration success
                ptr = cmd3;
                Uart_Send_Data(UART4, 8, ptr);
								delayms(500);  // Wait for 500ms after the third command
                break;
            default:
                break;
        }
		}

    debug_var = Uart_Struct[UART4].rx_buf[4]; // Byte baixo da resposta (LSB do HR1) [cite: 1365]
		CO2_Conversion_Factor = 1;
		Set_CO2ConversionFactor(CO2_Conversion_Factor);
		Get_CO2ConversionFactor();
		First_CO2Average = true;
    // Se o valor for 0x20, 32 em decimal, o bit 5 está ativo (Sucesso) [cite: 1366]
    write_dgusii_vp(0x2850, (u8*)&debug_var, 1);
		return;
}

void ZeroUart_CO2Calibration(){
// Command to prepare the sensor for calibration
    u8 cmd1[8] = {0xFE, 0x06, 0x00, 0x00, 0x00, 0x00, 0x9D, 0xC5}; // Decimal: 254 - 6 - 0 - 0 - 0 - 0 - 157 - 197
    // Command to initiate the calibration process
    u8 cmd2[8] = {0xFE, 0x06, 0x00, 0x01, 0x7C, 0x07, 0xAD, 0x07}; // Decimal: 254 - 6 - 0 - 1 - 124 - 6 - 108 - 199
    // Command to verify if the calibration was successful
    u8 cmd3[8] = {0xFE, 0x03, 0x00, 0x00, 0x00, 0x01, 0x90, 0x05}; // Decimal: 254 - 3 - 0 - 0 - 0 - 1 - 144 - 5
		//
		u8 reply3[8] = {0xFE, 0x03, 0x02, 0x00, 0x20, 0xAD, 0x88};
    u8* ptr;
    int i;
		u16 debug_var;

    // Iterate through the commands for calibration steps
    for (i = 0; i < 3; i++) {  
        // Clear the UART buffer before sending each command
        Reset_Buffer_Uart(UART4);

        // Switch case to send the appropriate command at each step
        switch (i) {
            case 0: // First step: send cmd1 to prepare the sensor for calibration
                ptr = cmd1;
                Uart_Send_Data(UART4, 8, ptr);
                delayms(500);  // Wait for 500ms after the first command
                break;
            case 1: // Second step: send cmd2 to initiate calibration
                ptr = cmd2;
                Uart_Send_Data(UART4, 8, ptr);
								delayms(500);  // Wait for 500ms after the second command
                break;
            case 2: // Third step: send cmd3 to verify calibration success
                ptr = cmd3;
                Uart_Send_Data(UART4, 8, ptr);
								delayms(500);  // Wait for 500ms after the third command
                break;
            default:
                break;
        }
			}

		debug_var = Uart_Struct[UART4].rx_buf[4]; 
		CO2_Conversion_Factor = 1;
		Set_CO2ConversionFactor(CO2_Conversion_Factor);
		Get_CO2ConversionFactor();
		First_CO2Average = true;
    // Para nitrogênio, o sucesso é indicado pelo bit 6 (valor 0x40, 64 em decimal) ou bit 5 dependendo do mapa de memória [cite: 1366]
    write_dgusii_vp(0x2950, (u8*)&debug_var, 1);
		return;
}
 

/**
 * @brief Writes configuration data to the ADS1115 ADC.
 * 
 * This function initiates I2C communication with the ADS1115, 
 * selects the configuration register, and writes a 16-bit 
 * configuration value to it.
 * 
 * @param config The 16-bit configuration value to be written to the ADS1115.
 * @return void
 */
 
void WriteADS1115Config(u16 config) {
	
    // Start I2C communication with ADS1115
    i2cstart();

    // Send ADS1115 address (write mode)
    i2cbw(ADS1115_ADDRESS << 1);
		
    // Point to the configuration register
    i2cbw(ADS1115_REG_CONFIG);
		
    // Send the configuration value (16 bits, split into 2 bytes)
    i2cbw((u8)(config >> 8));  // Send MSB
		
    i2cbw((u8)(config & 0xFF)); // Send LSB

    // End I2C communication
    i2cstop();
	
		return;
}

/**
 * @brief Reads the conversion result from the ADS1115 ADC.
 * 
 * This function initiates I2C communication with the ADS1115, 
 * points to the conversion register, and reads the 16-bit 
 * conversion result.
 * 
 * @param None
 * @return u16 The 16-bit conversion result from the ADS1115.
 */

u16 ReadADS1115Conversion() {
    u16 result;
	
    // Start I2C communication with ADS1115
    i2cstart();

    // Send ADS1115 address (write mode)
    i2cbw(ADS1115_ADDRESS << 1);
		
    // Point to the conversion register
    i2cbw(ADS1115_REG_CONVERSION);
		
    // End communication for writing
    i2cstop();

    // Restart I2C communication for reading
    i2cstart();

    // Send ADS1115 address (read mode)
    i2cbw((ADS1115_ADDRESS << 1) | 1);
		
    // Read two bytes of data (MSB and LSB)
    result = (i2cbr() << 8);  // Read MSB and shift
    if ((result >> 8) >= 0 && (result >> 8) <= 255) {
        mack();
    }

    result |= i2cbr();         // Read LSB and combine
    if ((result & 0xFF) >= 0 && (result & 0xFF) <= 255) {
        mnak();
    }

    // End I2C communication
    i2cstop();

    return result;
}

/**
 * @brief Configures the ADS1115 ADC with specific settings.
 * 
 * This function sets up the ADS1115 with the following configuration:
 * - Single-shot conversion mode
 * - Input multiplexer set to AIN0
 * - Programmable gain amplifier set to ±4.096V range
 * - Single conversion mode
 * - Data rate set to 128 samples per second
 * - Comparator disabled
 * 
 * @param None
 * @return void
 */

void ConfigureADS1115() {
	
    u16 config = CONFIG_OS_SINGLE | CONFIG_MUX_AIN0 | CONFIG_PGA_0_256V | CONFIG_MODE_SINGLE | CONFIG_DR_128SPS | CONFIG_COMP_QUE_DISABLE;

    WriteADS1115Config(config);
	
		return;
}

/**
 * @brief Reads and converts the oxygen sensor value from the ADS1115 ADC.
 * 
 * This function configures the ADS1115, reads the raw ADC value,
 * converts it to a voltage, and then to an oxygen concentration value.
 * It also writes the raw ADC value to a specific DGUS II VP address.
 * 
 * @param None
 * @return float The converted oxygen concentration value.
 */

float ReadO2_Sensor(){
    
		float O2;
		float Voltage;
    float O2_Converted;
	
    //ConfigureADS1115();
	
    O2 = (float)ReadADS1115Conversion();
	
		Voltage = O2 * ADC_TO_VOLTAGE_FACTOR; // Resultado dado em V
    
    O2_Converted = Voltage * VOLTAGE_TO_O2_FACTOR; // Conversao de Volts para Oxigenio em porcentagem
		
		//write_dgusii_vp(0x2250,(u8*)&Voltage, 2);
		//write_dgusii_vp(0x2150,(u8*)&O2_Converted, 2);
    
    return O2_Converted;
}

float Calibrate_O2Reading(float o2_reading){
	
	float Calibrated_O2Reading;
	
	Calibrated_O2Reading = (o2_reading - O2_Offset) * O2_Conversion_Factor;
	
	return Calibrated_O2Reading;
}

void FreshAir_O2Calibration(){

    float delta_raw = 0.0f;
		float average = 0.0f;
		float pressure_factor;
	
		First_O2Average = true;
	
		pressure_factor = Calculate_CurrentPressureFactor();
	
		average = Calculate_Average(O2_READINGS_NUMBER, 1);
		
		delta_raw = average - O2_Offset;
	
		if (delta_raw != 0) {
        O2_Conversion_Factor = FRESH_AIR_O2_PERCENT / (delta_raw * pressure_factor);
    }
		//Melhor retirar daqui e encapsular essa funcao em uma outra
		Set_O2ConversionFactor(O2_Conversion_Factor);
		
		//Debug - System Out
		Get_O2ConversionFactor();
		
		return;
}

void Nitrogen_O2Calibration(){
	
		float average = 0.0f;
		float current_O2Offset;
	
		First_O2Average = true;
	
		average = Calculate_Average(O2_READINGS_NUMBER, 1);
		
		current_O2Offset = O2_Offset;
		
		if(current_O2Offset * 2 > average){
			O2_Offset = average;
		//Melhor retirar daqui e encapsular essa funcao em uma outra
			Set_O2Offset(O2_Offset);
		}
		
		O2_Conversion_Factor = 1;
		Set_O2ConversionFactor(O2_Conversion_Factor);
		
		//Debug - System Out
		Get_O2Offset();
		Get_O2ConversionFactor();
		
		return;
}

float Calculate_CurrentPressureFactor(){
		
	//float Raw_PressureReading;
	float FloatConverted_PressureReading;
	float Pressure_Difference;
	float Pressure_Factor;
		
	FloatConverted_PressureReading = Calculate_Average(BME_READINGS_NUMBER, 3);
	
	Pressure_Difference = (FloatConverted_PressureReading - PRESSAO_NIVEL_MAR) / PRESSAO_NIVEL_MAR;
	
	Pressure_Factor = (1.0f - Pressure_Difference);
	
	//write_dgusii_vp(0x2550,(u8*)&FloatConverted_PressureReading, 2);
	write_dgusii_vp(0x4250,(u8*)&Pressure_Difference, 2);
	write_dgusii_vp(0x4150,(u8*)&Pressure_Factor, 2);

	return Pressure_Factor;
}

float PressureCompensate_O2Reading(float o2_reading){
	
	float Pressure_Factor;
	float PressureCompensated_O2;
		
	Pressure_Factor = Calculate_CurrentPressureFactor();

	PressureCompensated_O2 = o2_reading * Pressure_Factor;
	
  return PressureCompensated_O2;
}

void Show_O2Value(){
	
	float Raw_O2Reading;
	float Calibrated_O2Reading;
	float PressureCompensated_O2Reading;
	
	//O valor mostrado no front-end sera o valor da media com desvio padrao
	//Com os parametros de calibracao aplicados
	//Com a compensacao de pressao aplicada.

	Raw_O2Reading = Calculate_Average(O2_READINGS_NUMBER, 1);
	Calibrated_O2Reading = Calibrate_O2Reading(Raw_O2Reading);
	//write_dgusii_vp(0x3150,(u8*)&Calibrated_O2Reading, 2);
	PressureCompensated_O2Reading = PressureCompensate_O2Reading(Calibrated_O2Reading);
	write_dgusii_vp(0x2150,(u8*)&PressureCompensated_O2Reading, 2);
	//Write in ram memmory position
	return;
}

void Show_CO2Value(){

	float Raw_CO2Reading;
	float Calibrated_CO2Reading;
	float CO2_Percent;
	
	Raw_CO2Reading = Calculate_Average(CO2_READINGS_NUMBER, 2);
	
	if(CO2_Conversion_Factor != 1){
		Calibrated_CO2Reading = Raw_CO2Reading * CO2_Conversion_Factor;
		CO2_Percent = Calibrated_CO2Reading;
	} else {
		Calibrated_CO2Reading = Raw_CO2Reading;
		CO2_Percent = Calibrated_CO2Reading / 10000.0f;
	}
	
	write_dgusii_vp(0x3150, (u8*)&CO2_Percent, 2);
	return;
}


void SpecificGas_O2Calibration(u16 O2_Parameter){
	
		float target_O2;
		float pressure_factor;
		float delta_raw_O2 = 0.0f;
		float average_O2 = 0.0f;
	
		pressure_factor = Calculate_CurrentPressureFactor();
	
		target_O2 = (float)O2_Parameter / 100.0f; // The division by 100 is used because the display is a regular int deslocated 2 units to the right.
	
		First_O2Average = true;
	
		average_O2 = Calculate_Average(O2_READINGS_NUMBER, 1);
		
		delta_raw_O2 = average_O2 - O2_Offset;
		
		if (delta_raw_O2 > 0.1f) {
				
				O2_Conversion_Factor = target_O2 / (delta_raw_O2 * pressure_factor);
				Set_O2ConversionFactor(O2_Conversion_Factor);
    }
		
		
		//Debug: escreve na tela o valor atualizado
		Get_O2ConversionFactor();
		
    return;
}

void SpecificGas_CO2Calibration(u16 CO2_Parameter){
	

		float target_CO2;
		float average_CO2 = 0.0f;
	
		target_CO2 = (float)CO2_Parameter / 100.0f;

		First_CO2Average = true;
	
		average_CO2 = Calculate_Average(CO2_READINGS_NUMBER, 2);

    CO2_Conversion_Factor = (target_CO2 / average_CO2);
		Set_CO2ConversionFactor(CO2_Conversion_Factor);

	//Debug: escreve na tela o valor atualizado
		Get_CO2ConversionFactor();
		
    return;
}

float Calculate_StandardDeviation(float ValuesArray[READINGS_NUMBER], float average){

	int i;
	int num_readings = READINGS_NUMBER;
	float diff = 0.0f;
	float deviation = 0.0f;
	float standard_deviation = 0.0f;
	
	for (i = 0; i < num_readings; i++) {
			diff = ValuesArray[i] - average;
			deviation += diff * diff;
	}
	
	standard_deviation = sqrt(deviation/(num_readings - 1));
	
	return standard_deviation;
	
}

float Calculate_Average(int num_readings, int sensor_specification) {
    
	int i;
	float sum = 0.0f;
	float average = 0.0f;
	//float diff = 0.0f;
	//float deviation = 0.0f;
	float standard_deviation = 0.0f;
	float temp_reading;
	float abs_dist;

	if (num_readings < 1) {
		num_readings = 1;
	}
	
	// sensor_specification = 1 - O2 / sensor_specification = 2 - CO2 / sensor_specification = 3 - Pressure
	if(sensor_specification == 1){

		if(First_O2Average){
	
			for (i = 0; i < num_readings; i++) {
					O2_ValuesArray[i] = ReadO2_Sensor();
					sum += O2_ValuesArray[i];
					delayms(10);
			} 
			
			average = sum / num_readings;
			
			standard_deviation = Calculate_StandardDeviation(O2_ValuesArray, average);
			
			write_dgusii_vp(0x4450,(u8*)&average, 2);
			//write_dgusii_vp(0x4350,(u8*)&standard_deviation, 2);
			
			First_O2Average = false;
			O2_CurrentIndex = 0;
			
			return average;
		}
		
		O2_ValuesArray[O2_CurrentIndex] = ReadO2_Sensor();
    
		O2_CurrentIndex = (O2_CurrentIndex + 1) % num_readings;
		
		for (i = 0; i < num_readings; i++) {
			sum += O2_ValuesArray[i];
		}
		
		average = sum / num_readings;
		
		standard_deviation = Calculate_StandardDeviation(O2_ValuesArray, average);
				
		write_dgusii_vp(0x4450,(u8*)&average, 2);
		//write_dgusii_vp(0x4350,(u8*)&standard_deviation, 2);
		
		return average;

	} else if (sensor_specification == 2){
		
		if(First_CO2Average){
	
			for (i = 0; i < num_readings; i++) {
					CO2_ValuesArray[i] = ReadCO2_SensorUart();
					sum += CO2_ValuesArray[i];
					delayms(10);
			}
			
			//average = sum / num_readings;
			co2_average = sum / num_readings;
			
			//standard_deviation = Calculate_StandardDeviation(CO2_ValuesArray, average);
			co2_standard_deviation = Calculate_StandardDeviation(CO2_ValuesArray, average);
			
			write_dgusii_vp(0x4350,(u8*)&co2_average, 2);
			//write_dgusii_vp(0x4450,(u8*)&standard_deviation, 2);
			
			First_CO2Average = false;
			CO2_CurrentIndex = 0;
			return co2_average;
		}
		
		temp_reading = ReadCO2_SensorUart();
		
		if(temp_reading != 0){
			
			abs_dist = abs(temp_reading - co2_average);
			
			if(co2_standard_deviation == 0 || abs_dist <= (2 * co2_standard_deviation)){
				CO2_ValuesArray[CO2_CurrentIndex] = temp_reading;
			} else{
				CO2_ValuesArray[CO2_CurrentIndex] = co2_average;
			}
		}
    
		CO2_CurrentIndex = (CO2_CurrentIndex + 1) % num_readings;
		
		for (i = 0; i < num_readings; i++) {
			sum += CO2_ValuesArray[i];
		}
		
		//average = sum / num_readings;
		co2_average = sum / num_readings;
		
		//standard_deviation = Calculate_StandardDeviation(CO2_ValuesArray, average);
		co2_standard_deviation = Calculate_StandardDeviation(CO2_ValuesArray, average);
		
		write_dgusii_vp(0x4350,(u8*)&co2_average, 2);
		//write_dgusii_vp(0x4450,(u8*)&standard_deviation, 2);

		return co2_average;
		
	} else {
		//s32 T;
    u32 P;
		
		Bme280_init();
		
		if(First_PressureAverage){
		
			for (i = 0; i < num_readings; i++) {
					P = Bme280_read_pressure();
					Read_PressureFloat = (float)P / 100.0f;
					Pressure_ValuesArray[i] = Read_PressureFloat;
					sum += Pressure_ValuesArray[i];
					delayms(10);
			}

			average = sum / num_readings;
			
			standard_deviation = Calculate_StandardDeviation(Pressure_ValuesArray, average);
			
			//write_dgusii_vp(0x4550,(u8*)&average, 2);
			//write_dgusii_vp(0x4350,(u8*)&standard_deviation, 2);
			
			First_PressureAverage = false;
			Pressure_CurrentIndex = 0;
			return average;
		}
		
		P = Bme280_read_pressure();
		Read_PressureFloat = (float)P / 100.0f;
		
		Pressure_ValuesArray[Pressure_CurrentIndex] = Read_PressureFloat;
    
		Pressure_CurrentIndex = (Pressure_CurrentIndex + 1) % num_readings;
		
		for (i = 0; i < num_readings; i++) {
			sum += Pressure_ValuesArray[i];
		}
		
		average = sum / num_readings;
		
		standard_deviation = Calculate_StandardDeviation(Pressure_ValuesArray, average);
		
		//write_dgusii_vp(0x4550,(u8*)&average, 2);
		//write_dgusii_vp(0x4350,(u8*)&standard_deviation, 2);

		return average;	
	}
}

/**
 * @brief Set the O2 sensor offset value in NOR flash memory
 *
 * This function writes the provided O2 offset value to a specific address
 * in NOR flash memory for persistent storage.
 *
 * @param offset The O2 sensor offset value to be stored
 * @return void
 */

void Set_O2Offset(float offset){	

	norflash_write(NOR_ADDRESS_O2_OFFSET, (u8*)&offset, 2); 

	return;
}

/**
 * @brief Retrieve the O2 sensor offset value from NOR flash memory
 *
 * This function reads the O2 offset value from a specific address
 * in NOR flash memory and stores it in the global O2_Offset variable.
 *
 * @param none
 * @return void
 */

void Get_O2Offset(){	
	
	norflash_read(NOR_ADDRESS_O2_OFFSET, (u8*)&O2_Offset, 2);
	
	write_dgusii_vp(0x5950,(u8*)&O2_Offset, 2);
	
	return;
}

/**
 * @brief Set the CO2 sensor offset value in NOR flash memory
 *
 * This function writes the provided CO2 offset value to a specific address
 * in NOR flash memory for persistent storage.
 *
 * @param offset The CO2 sensor offset value to be stored
 * @return void
 */

void Set_CO2Offset(float offset){	

	norflash_write(NOR_ADDRESS_CO2_OFFSET, (u8*)&offset, 2); 

	return;
}

/**
 * @brief Retrieve the CO2 sensor offset value from NOR flash memory
 *
 * This function reads the CO2 offset value from a specific address
 * in NOR flash memory and stores it in the global CO2_Offset variable.
 *
 * @param none
 * @return void
 */

void Get_CO2Offset(){	
	
	norflash_read(NOR_ADDRESS_CO2_OFFSET, (u8*)&CO2_Offset, 2);
	
	write_dgusii_vp(0x5750,(u8*)&CO2_Offset, 2);
	
	return;
}

/**
 * @brief Set the O2 sensor conversion factor in NOR flash memory
 *
 * This function writes the provided O2 conversion factor to a specific address
 * in NOR flash memory for persistent storage.
 *
 * @param cf The O2 sensor conversion factor to be stored
 * @return void
 */

void Set_O2ConversionFactor(float cf){	

	norflash_write(NOR_ADDRESS_O2_CF, (u8*)&cf, 2); 

	return;
}

/**
 * @brief Retrieve the O2 sensor conversion factor from NOR flash memory
 *
 * This function reads the O2 conversion factor from a specific address
 * in NOR flash memory and stores it in the global O2_Conversion_Factor variable.
 *
 * @param none
 * @return void
 */

void Get_O2ConversionFactor(){	
	
	norflash_read(NOR_ADDRESS_O2_CF, (u8*)&O2_Conversion_Factor, 2);
	
	write_dgusii_vp(0x5850,(u8*)&O2_Conversion_Factor, 2);
	
	return;
}

/**
 * @brief Set the CO2 sensor conversion factor in NOR flash memory
 *
 * This function writes the provided CO2 conversion factor to a specific address
 * in NOR flash memory for persistent storage.
 *
 * @param cf The CO2 sensor conversion factor to be stored
 * @return void
 */

void Set_CO2ConversionFactor(float cf){	

	norflash_write(NOR_ADDRESS_CO2_CF, (u8*)&cf, 2); 

	return;
}

/**
 * @brief Retrieve the CO2 sensor conversion factor from NOR flash memory
 *
 * This function reads the CO2 conversion factor from a specific address
 * in NOR flash memory and stores it in the global CO2_Conversion_Factor variable.
 *
 * @param none
 * @return void
 */

void Get_CO2ConversionFactor(){	
	
	norflash_read(NOR_ADDRESS_CO2_CF, (u8*)&CO2_Conversion_Factor, 2);
	
	write_dgusii_vp(0x5650,(u8*)&CO2_Conversion_Factor, 2);
	
	return;
}

/**
 * @brief Write data to a specific register of the BME280 sensor via I2C
 *
 * This function initiates an I2C communication, sends the register address
 * and the data to be written, then stops the communication.
 *
 * @param reg_addr The address of the register to write to
 * @param dt The data to be written to the register
 * @return void
 */

void Bmei2c_write(u8 reg_addr, u8 dt) {

		i2cstart();
	
    i2cbw(BME280_ADDRESS << 1);  // Endereço do dispositivo + bit de escrita
	
    i2cbw(reg_addr);
	
    i2cbw(dt);
	
    i2cstop();
	
		return;
}

/**
 * @brief Read data from a specific register of the BME280 sensor via I2C
 *
 * This function initiates an I2C communication, sends the register address,
 * restarts the communication in read mode, reads the data, then stops the communication.
 *
 * @param reg_addr The address of the register to read from
 * @return u8 The data read from the specified register
 */

u8 Bmei2c_read(u8 reg_addr) {
    
		u8 dt;
	
    i2cstart();
	
    i2cbw(BME280_ADDRESS << 1);  // Endereço do dispositivo + bit de escrita
	
    i2cbw(reg_addr);
	
		i2cstop(); 
	
    i2cstart();
	
    i2cbw((BME280_ADDRESS << 1) | 0x01);  // Endereço do dispositivo + bit de leitura
	
    dt = i2cbr();
	
    mnak();  // NACK para finalizar a leitura
	
    i2cstop();
	
    return dt;
}

/**
 * @brief Initialize the BME280 sensor
 *
 * This function verifies the chip ID, configures the sensor settings,
 * and reads the calibration data for temperature and pressure measurements.
 *
 * @param none
 * @return void
 */

void Bme280_init() {

	u8 chip_id;
	
  // Resetar o sensor
  //Bmei2c_write(BME280_REGISTER_RESET, 0xB6);

  // Verificar ID do chip
  chip_id = Bmei2c_read(BME280_REGISTER_CHIPID);	
    
	if (chip_id != 0x60) {
		return;
  }
		
  // Configurar o sensor
	Bmei2c_write(BME280_REGISTER_CONFIG, 0x10);   // Coeficiente do filtro: 2 
	Bmei2c_write(BME280_REGISTER_CONTROL, 0x25);  // Oversampling temp e pressure: x1 - Modo operacao: forcado
   

	dig_T1 = (Bmei2c_read(0x89) << 8) | Bmei2c_read(0x88);
	dig_T2 = (Bmei2c_read(0x8B) << 8) | Bmei2c_read(0x8A);
	dig_T3 = (Bmei2c_read(0x8D) << 8) | Bmei2c_read(0x8C);		
	dig_P1 = (Bmei2c_read(0x8F) << 8) | Bmei2c_read(0x8E);
	dig_P2 = (Bmei2c_read(0x91) << 8) | Bmei2c_read(0x90);
	dig_P3 = (Bmei2c_read(0x93) << 8) | Bmei2c_read(0x92);
	dig_P4 = (Bmei2c_read(0x95) << 8) | Bmei2c_read(0x94);
	dig_P5 = (Bmei2c_read(0x97) << 8) | Bmei2c_read(0x96);
	dig_P6 = (Bmei2c_read(0x99) << 8) | Bmei2c_read(0x98);
	dig_P7 = (Bmei2c_read(0x9B) << 8) | Bmei2c_read(0x9A);
	dig_P8 = (Bmei2c_read(0x9D) << 8) | Bmei2c_read(0x9C);
	dig_P9 = (Bmei2c_read(0x9F) << 8) | Bmei2c_read(0x9E);
	
	return;
}

/**
 * @brief Read and calculate the temperature from the BME280 sensor
 *
 * This function reads the raw temperature data, applies calibration,
 * and calculates the temperature in celsius * 100 (integer format).
 *
 * @param none
 * @return s32 Temperature in celsius
 */

s32 Bme280_read_temperature() {   
	
		s32 var1, var2, T, adc_T;
	
		u8 msb = Bmei2c_read(BME280_REGISTER_TEMPDATA);
		u8 lsb = Bmei2c_read(BME280_REGISTER_TEMPDATA + 1);
		u8 xlsb = Bmei2c_read(BME280_REGISTER_TEMPDATA + 2);
		
		adc_T = ((u32)msb << 12) | ((u32)lsb << 4) | ((u32)xlsb >> 4); 
    
		var1 = ((((adc_T >> 3) - ((s32)dig_T1 << 1))) * ((s32)dig_T2)) >> 11;
    
		var2 = (((((adc_T >> 4) - ((s32)dig_T1)) * ((adc_T >> 4) - ((s32)dig_T1))) >> 12) * ((s32)dig_T3)) >> 14;
	
		t_fine = var1 + var2;
	
		T = ((t_fine * 5 + 128) >> 8);
		
		return T;
}

/**
 * @brief Read and calculate the pressure from the BME280 sensor
 *
 * This function reads the raw pressure data, applies calibration,
 * and calculates the pressure in Pa (pascal).
 *
 * @param none
 * @return u32 Pressure in Pa
 */

u32 Bme280_read_pressure(void) { 

    s32 var1, var2, adc_P; 
    u32 p; 

    u8 msb = Bmei2c_read(BME280_REGISTER_PRESSUREDATA);
    u8 lsb = Bmei2c_read(BME280_REGISTER_PRESSUREDATA + 1);
    u8 xlsb = Bmei2c_read(BME280_REGISTER_PRESSUREDATA + 2);

    // Combinar os bytes para formar o valor de 20 bits
    adc_P = ((s32)msb << 12) | ((s32)lsb << 4) | ((s32)xlsb >> 4);  
	
    var1 = (((s32)t_fine)>>1) - (s32)64000; 
    var2 = (((var1>>2) * (var1>>2)) >> 11 ) * ((s32)dig_P6); 
    var2 = var2 + ((var1*((s32)dig_P5))<<1); 
    var2 = (var2>>2)+(((s32)dig_P4)<<16); 
    var1 = ((((s32)dig_P3 * (((var1>>2) * (var1>>2)) >> 13 )) >> 3) + ((((s32)dig_P2) * var1)>>1))>>18; 
    var1 = ((((32768+var1))*((s32)dig_P1))>>15); 
	
    if (var1 == 0) 
    { 
        return 0; // avoid exception caused by division by zero 
    } 
		
    p = (((u32)(((s32)1048576)-adc_P)-(var2>>12)))*3125; 
		
    if (p < 0x80000000)  
    { 
        p = (p << 1) / ((u32)var1); 
    }  
    else  
    { 
        p = (p / (u32)var1) * 2; 
    } 
		
    var1 = (((s32)dig_P9) * ((s32)(((p>>3) * (p>>3))>>13)))>>12; 
    var2 = (((s32)(p>>2)) * ((s32)dig_P8))>>13;
		
    p = (u32)((s32)p + ((var1 + var2 + (s32)dig_P7) >> 4)); 
		
    return p; 
}

/**
 * @brief Read temperature and pressure from BME280 sensor and update display
 *
 * This function performs the following operations:
 * 1. Initializes and configures the BME280 sensor
 * 2. Reads raw temperature and pressure values
 * 3. Converts raw values to floating-point representations (in °C and hPa)
 * 4. Updates the DGUS II display with the converted values
 *
 * Note: The raw values are assumed to be in centesimal units (100 times the actual value)
 *
 * @return void
 */

void ReadBME_Sensor() {
    s32 T;
    u32 P;
    
    // Initializing and configuring the sensor
		// Melhor fazer isso uma unica vez na inicializacao?
    Bme280_init();
    
    T = Bme280_read_temperature();
    
    P = Bme280_read_pressure();
    
    Read_TemperatureFloat = (float)T / 100.0f;
    Read_PressureFloat = (float)P / 100.0f;
    
    write_dgusii_vp(0x2450, (u8*)&Read_TemperatureFloat, 2);
    write_dgusii_vp(0x2350, (u8*)&Read_PressureFloat, 2);
    
    return;
}

//==============================================================================
//-----------------------------------MAIN---------------------------------------
//==============================================================================
void main(void)
{   
	
	SystemInit();
	input_num = 0;
	//wdt_on(); 																			// Turn on the WDT
	GPIO_PIN = GPIO_OUT_HIGH;													// Used to be the ADS1115's VCC.
	Get_O2Offset();
	Get_CO2Offset();
	Get_O2ConversionFactor();
	Get_CO2ConversionFactor();
	while(1)
	{
		
		/*wdt_rst();	*/
		read_dgusii_vp(0x3000,(u8*)&input_num, 1);
		if( input_num ==  1){
			while(input_num == 1){
				Show_O2Value();
				Show_CO2Value();
				read_dgusii_vp(0x3000,(u8*)&input_num, 1);
				delayms(2000);
			}
			//input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num ==  2){
			FreshAirUart_CO2Calibration();
			FreshAir_O2Calibration(); 
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if(input_num == 3){
			ZeroUart_CO2Calibration();
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 4){
			u16 CO2_Parameter;
			float debug_CO2;
			read_dgusii_vp(0x2000, (u8*)&CO2_Parameter, 1);
			debug_CO2 = (float)CO2_Parameter/100;
			write_dgusii_vp(0x5750,(u8*)&debug_CO2, 2);
			SpecificGas_CO2Calibration(CO2_Parameter);
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 5){
			FreshAir_O2Calibration();
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 6){
			Nitrogen_O2Calibration();
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 7) {
			u16 O2_Parameter;
			float debug_O2;
			read_dgusii_vp(0x1000, (u8*)&O2_Parameter, 1);
			debug_O2 = (float)O2_Parameter/100;
			write_dgusii_vp(0x5750,(u8*)&debug_O2, 2);
			SpecificGas_O2Calibration(O2_Parameter);
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 8) {
			Read_CO2 = Calculate_Average(CO2_READINGS_NUMBER, 2);
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 9) {
			Read_O2 = Calculate_Average(O2_READINGS_NUMBER, 1);
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		} else if (input_num == 10){
			ReadBME_Sensor();
			input_num = 0x00;
			write_dgusii_vp(0x3000,(u8*)&input_num, 1);
		}
		
		delayms(5000);
	}
}


//==============================================================================
//---------------------------------END FILE-------------------------------------
//==============================================================================
