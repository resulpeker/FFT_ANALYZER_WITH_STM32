#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_adc.h"
#include "stm32f10x_usart.h"
#include <stdio.h>
#include <math.h>

#define SURE 256
#define PI 3.14159265358979323846
#define ORNEKLEME_FREKANSI 1000

uint16_t adcValue[SURE];
uint8_t i = 0;

// fonksiyon prototipleri
void gpioConfig();
void adcConfig();
void usartConfig();
void timConfig();
void delay(uint32_t time);
void usartTransmit(const char *data);
uint16_t read_adc();


typedef struct {
    double real;
    double imag;
} Complex;
Complex complexarray[SURE];
void cooley_tukey_fft(Complex *x, int N);
void cooley_tukey_ifft(Complex *x, int N);
void low_pass_filter(Complex *x, int N, double filtre_frekansi);


void gpioConfig() {
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    // PA0 MIKROFON ICIN GIRIS
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA9 USART1 HATTININ TX KANALI
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA10 USART1 HATTININ RX KANALI
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}


void adcConfig() {
    ADC_InitTypeDef ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_Init(ADC1, &ADC_InitStructure);
    ADC_Cmd(ADC1, ENABLE);

    // adc kalibrasyonu
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

uint16_t read_adc() {
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

void usartConfig() {
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

void usartTransmit(const char *data) {
    while (*data) {
        USART_SendData(USART1, *data++);
        while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
    }
}

void timConfig() {
    TIM_TimeBaseInitTypeDef TIM_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_InitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_InitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_InitStructure.TIM_Period = 5999;
    TIM_InitStructure.TIM_Prescaler = 3999;
    TIM_InitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_InitStructure);
    TIM_Cmd(TIM2, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
}

void TIM2_IRQHandler() {
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        if (i < SURE) {
            adcValue[i] = read_adc();
            char message[30];
            sprintf(message, "adcValue[%d] = %d\n", i, adcValue[i]);
            usartTransmit(message);
            i++;
        }
        else {
            for (int r = 0; r < SURE; r++) {
                complexarray[r].real = (double)adcValue[r];
                complexarray[r].imag = 0.0;
            }
            cooley_tukey_fft(complexarray, SURE);

            for (int p = 0; p < SURE; p++) {
                char message[200];
                snprintf(message, sizeof(message), "fft real[%d] = %d ,fft img[%d]=%d\n", p, (int)complexarray[p].real,p,complexarray[p].imag);
                usartTransmit(message);
            }


            low_pass_filter(complexarray, SURE, 50.0);  // 50 Hz üzeri frekanslarý filtrele
            cooley_tukey_ifft(complexarray, SURE);  // Ana sinyali yeniden oluþtur

            for (int p = 0; p < SURE; p++) {
                char message[200];
                snprintf(message, sizeof(message), "Ana Sinyal: real[%d] = %d\n", p, (int)complexarray[p].real);
                usartTransmit(message);
            }
            i = 0;
        }
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

void cooley_tukey_fft(Complex *x, int N) {
    int n, m, i, j, k;
    int len, half_len;
    double theta;
    Complex temp, omega, even, odd;

    // Bit reversal
    j = 0;
    for (i = 1; i < N - 1; i++) {
        for (k = N >> 1; k > (j ^= k); k >>= 1);
        if (i < j) {
            temp = x[i];
            x[i] = x[j];
            x[j] = temp;
        }
    }

    // Cooley-Tukey FFT
    for (len = 2; len <= N; len <<= 1) {
        theta = -2 * PI / len;
        omega.real = cos(theta);
        omega.imag = sin(theta);
        half_len = len >> 1;
        for (i = 0; i < N; i += len) {
            temp.real = 1.0;
            temp.imag = 0.0;
            for (j = 0; j < half_len; j++) {
                even = x[i + j];
                odd = x[i + j + half_len];
                x[i + j].real = even.real + temp.real * odd.real - temp.imag * odd.imag;
                x[i + j].imag = even.imag + temp.real * odd.imag + temp.imag * odd.real;
                x[i + j + half_len].real = even.real - (temp.real * odd.real - temp.imag * odd.imag);
                x[i + j + half_len].imag = even.imag - (temp.real * odd.imag + temp.imag * odd.real);
                temp.real = temp.real * omega.real - temp.imag * omega.imag;
                temp.imag = temp.real * omega.imag + temp.imag * omega.real;
            }
        }
    }
}

void cooley_tukey_ifft(Complex *x, int N) {
    for (int i = 0; i < N; i++) {
        x[i].imag = -x[i].imag;
    }


    cooley_tukey_fft(x, N);


    for (int i = 0; i < N; i++) {
        x[i].imag = -x[i].imag;
        x[i].real /= N;
        x[i].imag /= N;
    }
}

void low_pass_filter(Complex *x, int N, double filtre_frekansi) {
    double df = ORNEKLEME_FREKANSI / (double)N;
    for (int i = 0; i < N; i++) {
        if (i * df > filtre_frekansi) {
            x[i].real = 0.0;
            x[i].imag = 0.0;
        }
    }
}

int main() {
    gpioConfig();
    adcConfig();
    usartConfig();
    timConfig();

    while (1) {
        // ana döngü boþ
    }
}
