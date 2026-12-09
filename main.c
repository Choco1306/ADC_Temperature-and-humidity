#include "stm32f10x.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_adc.h"
#include "stm32f10x_usart.h"
#include <stdio.h>
#include <math.h>

// ================= CẤU HÌNH THÔNG SỐ PHẦN CỨNG =================
#define VREF_MV                 3300.0f  // Điện áp tham chiếu VDDA/VREF+ (mV)
#define R_REF_KOHM              10.0f    // Điện trở mẫu R_ref trong cầu phân áp (kOhm) mặc định là 33.0f , 103 là 10.0f

// Cấu hình chiều mắc cầu phân áp tại chân PA1:
// 1: 3.3V --- [R_ref] --- PA1 --- [HR202] --- GND
// 0: 3.3V --- [HR202] --- PA1 --- [R_ref] --- GND
#define HR202_CONNECTED_TO_GND  1

#define HR202_RH_ROWS           15
#define HR202_TEMP_COLS         13

// Bảng tra trở kháng HR202 (đơn vị: kOhm) từ Datasheet (20% - 90% RH, 0°C - 60°C)
static const float hr202_rh_axis[HR202_RH_ROWS] = {
    20.0f, 25.0f, 30.0f, 35.0f, 40.0f,
    45.0f, 50.0f, 55.0f, 60.0f, 65.0f,
    70.0f, 75.0f, 80.0f, 85.0f, 90.0f
};

static const float hr202_r_table[HR202_RH_ROWS][HR202_TEMP_COLS] = {
    //   0C       5C       10C      15C      20C      25C      30C      35C      40C      45C      50C      55C      60C
    {30000.0f, 21000.0f, 14500.0f, 10000.0f, 6700.0f, 5000.0f, 3900.0f, 3000.0f, 2400.0f, 1750.0f, 1450.0f, 1150.0f, 970.0f}, // 20%RH
    {14500.0f, 10000.0f,  7000.0f,  5000.0f, 3400.0f, 2600.0f, 1900.0f, 1500.0f, 1100.0f,  880.0f,  700.0f,  560.0f, 450.0f}, // 25%RH
    { 6400.0f,  4600.0f,  3200.0f,  2300.0f, 1750.0f, 1300.0f,  970.0f,  740.0f,  570.0f,  420.0f,  340.0f,  270.0f, 215.0f}, // 30%RH
    { 2900.0f,  2100.0f,  1500.0f,  1100.0f,  850.0f,  630.0f,  460.0f,  380.0f,  280.0f,  210.0f,  170.0f,  130.0f, 105.0f}, // 35%RH
    { 1400.0f,  1000.0f,   750.0f,   540.0f,  420.0f,  310.0f,  235.0f,  190.0f,  140.0f,  110.0f,   88.0f,   70.0f,  57.0f}, // 40%RH
    {  700.0f,   500.0f,   380.0f,   280.0f,  210.0f,  160.0f,  125.0f,  100.0f,   78.0f,   64.0f,   50.0f,   41.0f,  34.0f}, // 45%RH
    {  370.0f,   260.0f,   200.0f,   150.0f,  115.0f,   87.0f,   69.0f,   56.0f,   45.0f,   38.0f,   31.0f,   25.0f,  21.0f}, // 50%RH
    {  190.0f,   140.0f,   110.0f,    84.0f,   64.0f,   49.0f,   39.0f,   33.0f,   27.0f,   24.0f,   19.5f,   17.0f,  14.0f}, // 55%RH
    {  105.0f,    80.0f,    62.0f,    50.0f,   39.0f,   31.0f,   25.0f,   20.0f,   17.5f,   15.0f,   13.0f,   11.0f,   9.4f}, // 60%RH
    {   62.0f,    48.0f,    37.0f,    30.0f,   24.0f,   19.5f,   16.0f,   13.0f,   11.5f,   10.0f,    8.6f,    7.6f,   6.8f}, // 65%RH
    {   38.0f,    30.0f,    24.0f,    19.0f,   15.5f,   13.0f,   10.5f,    9.0f,    8.0f,    7.0f,    6.0f,    5.4f,   4.8f}, // 70%RH
    {   23.0f,    18.0f,    15.0f,    12.0f,   10.0f,    8.4f,    7.2f,    6.2f,    5.6f,    4.9f,    4.2f,    3.8f,   3.4f}, // 75%RH
    {   15.5f,    12.0f,    10.0f,     8.0f,    7.0f,    5.7f,    5.0f,    4.3f,    3.9f,    3.4f,    3.0f,    2.7f,   2.5f}, // 80%RH
    {   10.5f,     8.2f,     6.8f,     5.5f,    4.8f,    4.0f,    3.5f,    3.1f,    2.8f,    2.4f,    2.1f,    1.9f,   1.8f}, // 85%RH
    {    7.1f,     5.3f,     4.7f,     4.0f,    3.3f,    2.8f,    2.5f,    2.2f,    2.0f,    1.8f,    1.55f,   1.4f,   1.3f}  // 90%RH
};

// Các biến toàn cục lưu giá trị đọc từ cảm biến
uint16_t adc_raw_temp = 0;
uint16_t adc_raw_humi = 0;

float temperature_c = 0.0f;
float humidity_pct = 0.0f;

// Hàm tạo độ trễ cơ bản
void Delay_ms(uint32_t ms) {
    uint32_t i;
    for (i = 0; i < ms * 7200; i++) {
        __NOP();
    }
}

// 1. Chuyển hướng hàm fputc để gửi dữ liệu printf qua USART1
int fputc(int ch, FILE *f) {
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, (uint8_t)ch);
    return ch;
}

// 2. Cấu hình USART1 (Tốc độ baud: 115200, định dạng 8N1)
void USART1_Init_Config(uint32_t baudrate) {
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    // Bật xung clock cho GPIOA và ngoại vi USART1
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    // PA9 - USART1_TX (Ngõ ra Push-Pull chức năng thay thế)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA10 - USART1_RX (Ngõ vào thả nổi)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // Cấu hình các thông số giao tiếp USART
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

// 3. Cấu hình ADC1 để đọc tín hiệu từ hai kênh PA0 và PA1
void ADC1_Init_Config(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); // 72MHz / 6 = 12MHz (<= 14MHz tối đa của datasheet)

    // Cấu hình PA0 và PA1 ở chế độ đầu vào tương tự (Analog Input)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // Cấu hình các thông số hoạt động cho ADC1
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    // Thực hiện quá trình hiệu chuẩn ADC
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

// 4. Hàm đọc giá trị ADC từ một kênh xác định
uint16_t ADC_ReadChannel(uint8_t channel) {
    // Dùng 239.5 chu kỳ lấy mẫu để tụ nội CADC nạp đầy khi trở kháng nguồn cao
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

// Đọc giá trị ADC với bộ lọc trung bình 16 mẫu để giảm nhiễu
uint16_t ADC_ReadFiltered(uint8_t channel) {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++) {
        sum += ADC_ReadChannel(channel);
        Delay_ms(1);
    }
    return (uint16_t)(sum / 16);
}

// 5. Quy đổi giá trị ADC độ ẩm HR202 sang %RH (nội suy Logarit 2D có bù nhiệt độ)
float HR202_CalculateHumidity(uint16_t adc_raw, float temp_c) {
    // Chặn biên an toàn tránh chia cho 0
    if (adc_raw <= 5) {
        return (HR202_CONNECTED_TO_GND) ? 90.0f : 20.0f;
    }
    if (adc_raw >= 4090) {
        return (HR202_CONNECTED_TO_GND) ? 20.0f : 90.0f;
    }

    // Bước 1: ADC 12-bit -> Điện áp tại chân PA1 (mV)
    float v_adc = ((float)adc_raw / 4095.0f) * VREF_MV;

    // Bước 2: Điện áp -> Trở kháng cảm biến R_H (kOhm)
#if HR202_CONNECTED_TO_GND
    float r_rh = R_REF_KOHM * (v_adc / (VREF_MV - v_adc));
#else
    float r_rh = R_REF_KOHM * ((VREF_MV - v_adc) / v_adc);
#endif

    // Bước 3: Giới hạn nhiệt độ trong dải bảng tra (0°C - 60°C)
    if (temp_c < 0.0f)  temp_c = 0.0f;
    if (temp_c > 60.0f) temp_c = 60.0f;

    int t_idx = (int)(temp_c / 5.0f);
    if (t_idx >= HR202_TEMP_COLS - 1) {
        t_idx = HR202_TEMP_COLS - 2;
    }
    float t_ratio = (temp_c - (float)(t_idx * 5)) / 5.0f;

    // Nội suy cột log10(R) tại đúng nhiệt độ temp_c
    float log_r_col[HR202_RH_ROWS];
    for (int i = 0; i < HR202_RH_ROWS; i++) {
        float log_r_t1 = log10f(hr202_r_table[i][t_idx]);
        float log_r_t2 = log10f(hr202_r_table[i][t_idx + 1]);
        log_r_col[i] = log_r_t1 + t_ratio * (log_r_t2 - log_r_t1);
    }

    // Bước 4: Nội suy %RH trên thang Logarit
    float log_r = log10f(r_rh);
    if (log_r >= log_r_col[0]) return 20.0f;
    if (log_r <= log_r_col[HR202_RH_ROWS - 1]) return 90.0f;

    for (int i = 0; i < HR202_RH_ROWS - 1; i++) {
        if (log_r <= log_r_col[i] && log_r >= log_r_col[i + 1]) {
            float rh_ratio = (log_r - log_r_col[i]) / (log_r_col[i + 1] - log_r_col[i]);
            return hr202_rh_axis[i] + rh_ratio * (hr202_rh_axis[i + 1] - hr202_rh_axis[i]);
        }
    }
    return 0.0f;
}

int main(void) {
    // Khởi tạo các ngoại vi cần sử dụng
    USART1_Init_Config(115200);
    ADC1_Init_Config();

    printf("  STM32F103 - TEMPERATURE & HUMIDITY    \r\n");
    while (1) {
        // Đọc giá trị ADC thô (PA0: Nhiệt độ, PA1: Độ ẩm)
        adc_raw_temp = ADC_ReadFiltered(ADC_Channel_0);
        adc_raw_humi = ADC_ReadFiltered(ADC_Channel_1);

        // Chuyển đổi giá trị ADC thô sang các đơn vị vật lý
        temperature_c = ((float)adc_raw_temp * VREF_MV) / (4095.0f * 10.0f);
        humidity_pct = HR202_CalculateHumidity(adc_raw_humi, temperature_c);

        // In các giá trị đo được lên UART theo định dạng đã thiết lập
        printf("[DATA] Temperature: %.2f C | Humidity: %.2f %%\r\n", temperature_c, humidity_pct);
        Delay_ms(1000); // Chu kỳ gửi dữ liệu: 1 giây
    }
}
