#include "stm32f10x.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_adc.h"
#include "stm32f10x_usart.h"
#include <stdio.h>

// Global variables for sensor readings
uint16_t adc_raw_temp = 0;
uint16_t adc_raw_humi = 0;

float temperature_c = 0.0f;
float humidity_pct = 0.0f;

// Basic delay function
void Delay_ms(uint32_t ms) {
    uint32_t i;
    for (i = 0; i < ms * 7200; i++) {
        __NOP();
    }
}

// 1. Retarget fputc to send printf output via USART1
int fputc(int ch, FILE *f) {
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint8_t)ch);
    return ch;
}

// 2. Configure USART1 (Baudrate: 115200, 8N1)
void USART1_Init_Config(uint32_t baudrate) {
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    // Enable GPIOA and USART1 peripheral clocks
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    // PA9 - USART1_TX (Alternate Function Push-Pull)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA10 - USART1_RX (Input Floating)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // Configure USART parameters
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

// 3. Configure ADC1 for channels PA0 and PA1
void ADC1_Init_Config(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); // 72MHz / 6 = 12MHz max clock for ADC

    // Configure PA0 and PA1 as Analog Input
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // Configure ADC1 peripheral parameters
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    // Perform ADC self-calibration
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

// 4. Read single ADC channel
uint16_t ADC_ReadChannel(uint8_t channel) {
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

// Read ADC value with 16-sample average filter to reduce noise
uint16_t ADC_ReadFiltered(uint8_t channel) {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) {
        sum += ADC_ReadChannel(channel);
        Delay_ms(1);
    }
    return (uint16_t)(sum / 16);
}

int main(void) {
    // Initialize peripherals
    USART1_Init_Config(115200);
    ADC1_Init_Config();

    printf("\r\n========================================\r\n");
    printf("  STM32F103 - TEMPERATURE & HUMIDITY    \r\n");
    printf("========================================\r\n");

    while (1) {
        // Read raw ADC values (PA0: Temperature, PA1: Humidity)
        adc_raw_temp = ADC_ReadFiltered(ADC_Channel_0);
        adc_raw_humi = ADC_ReadFiltered(ADC_Channel_1);

        // Convert raw ADC values to physical units
        temperature_c = ((float)adc_raw_temp * 3300.0f) / (4095.0f * 10.0f);
        humidity_pct = ((float)adc_raw_humi / 4095.0f) * 100.0f;

        // Print formatted readings via UART
        printf("[DATA] Temperature: %.2f C | Humidity: %.2f %%\r\n", temperature_c, humidity_pct);

        Delay_ms(1000); // Transmission period: 1 second
    }
}
