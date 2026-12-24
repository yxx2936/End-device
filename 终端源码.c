#include "stm32f10x.h"
#include <string.h>
#include <stdio.h>

// ===================== 巴法云配置区（节点一） =====================
// 主题名 esp01s004 必须和巴法云控制台里节点一的设备名一致
#define WIFI_NAME        "xiaoding"
#define WIFI_PWD         "123456789"
#define MQTT_BROKER      "bemfa.com"
#define MQTT_PORT        9501
#define BEMFA_UID        "9bee7962dfba4486a834f0a68b41c7bc"
#define BEMFA_DEVICE     "esp01s004"
#define MQTT_PUB_TOPIC   BEMFA_DEVICE
// =================================================================

// ========== 上下限阈值（可被 App 下发的 set 指令动态修改） ==========
float g_temp_high = 35.0f;
float g_temp_low  = 5.0f;
float g_humi_high = 70.0f;
float g_humi_low  = 20.0f;
uint16_t g_gas_th   = 2500;
uint16_t g_smoke_th = 2000;   // 烟雾阈值（可被 App 下发的 smokeTh 修改）
uint16_t g_pm25_th  = 2000;

uint16_t adc_gas, adc_pm25;
float temp = 25.0f, humi = 50.0f;   // 初值给正常值，避免上电第一秒误报低温
uint8_t flag_fire   = 0;
uint8_t flag_gas    = 0;
uint8_t flag_smoke  = 0;
uint8_t flag_pm25   = 0;
uint8_t flag_temp   = 0;
uint8_t flag_humi   = 0;
uint32_t tick       = 0;
uint8_t mqtt_connected = 0;
char esp_last_reply[80];

// ---- 串口2 中断接收环形缓冲（接收 ESP01S 的 +MQTTSUBRECV 下行消息） ----
#define RX_BUF_SIZE 512
volatile char     g_rx_ring[RX_BUF_SIZE];
volatile uint16_t g_rx_head = 0;   // 写指针（中断里）
volatile uint16_t g_rx_tail = 0;   // 读指针（主循环里）

void delay_us(uint32_t us)
{
    uint32_t i;
    for(i = 0; i < us * 8; i++);
}

void delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for(i = 0; i < ms; i++)
        for(j = 0; j < 7200; j++);
}

// 串口1 调试输出
void USART1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

void USART1_SendString(const char *str)
{
    while(*str)
    {
        USART_SendData(USART1, *str++);
        while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    }
}

// 串口2 → ESP01S
void USART2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);
    USART_Cmd(USART2, ENABLE);

    // 使能串口2 接收中断（RXNE），用于收 ESP01S 的 +MQTTSUBRECV
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    // 初始禁用 RXNE 中断，初始化阶段用阻塞轮询；订阅完成后再开启
    USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
}

void USART2_SendString(const char *str)
{
    while(*str)
    {
        USART_SendData(USART2, *str++);
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    }
}

// 串口2 接收中断：把 ESP01S 发来的字节存入环形缓冲
void USART2_IRQHandler(void)
{
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        char c = (char)USART_ReceiveData(USART2);
        uint16_t next = (uint16_t)((g_rx_head + 1) % RX_BUF_SIZE);
        if(next != g_rx_tail)   // 未满才存，满则丢弃
        {
            g_rx_ring[g_rx_head] = c;
            g_rx_head = next;
        }
    }
}

// 等待 ESP01S 返回关键字：返回0=收到，1=超时；收到内容存到 esp_last_reply
uint8_t USART2_WaitFor(const char *key, uint32_t timeout_ms)
{
    char buf[64];
    uint8_t idx = 0;
    uint32_t n;
    memset(buf, 0, sizeof(buf));
    for(n = 0; n < timeout_ms * 100; n++)
    {
        if(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET)
        {
            char c = (char)USART_ReceiveData(USART2);
            if(idx >= sizeof(buf) - 1)
            {
                memmove(buf, buf + 32, 32);
                idx = 32;
            }
            buf[idx++] = c;
            buf[idx] = 0;
            if(strstr(buf, key) != NULL)
            {
                strcpy(esp_last_reply, buf);
                return 0;
            }
        }
        delay_us(10);
    }
    strcpy(esp_last_reply, buf);
    return 1;
}

// 清掉串口2 RX 残留字节
void USART2_Flush(uint32_t ms)
{
    uint32_t n;
    for(n = 0; n < ms * 100; n++)
    {
        if(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) != RESET)
            USART_ReceiveData(USART2);
        delay_us(10);
    }
}

// ADC
void ADC_Init_Scan(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef ADC_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &ADC_InitStructure);
    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));
}

uint16_t Get_ADC_Value(uint8_t ch)
{
    ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while(ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

// IO：LED、蜂鸣、火焰输入
void GPIO_SYS_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    // PA4 火焰D0 上拉输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    // PA6蓝 PA7黄 PA8蜂鸣（低电平响）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    // PB0绿 PB1红
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    // 初始：蜂鸣关闭（低电平触发 → 默认高电平），灯全灭
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    GPIO_ResetBits(GPIOA, GPIO_Pin_6 | GPIO_Pin_7);
    GPIO_ResetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
}

// DHT11
uint8_t DHT11_ReadData(uint8_t *th, uint8_t *tl, uint8_t *hh, uint8_t *hl)
{
    uint8_t buf[5] = {0};
    uint8_t i, j;
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOA, GPIO_Pin_0);
    delay_ms(18);
    GPIO_SetBits(GPIOA, GPIO_Pin_0);
    delay_us(40);
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0)
    {
        while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0);
        while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 1);
        for(i = 0; i < 5; i++)
        {
            uint8_t dat = 0;
            for(j = 0; j < 8; j++)
            {
                while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0);
                delay_us(30);
                if(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 1)
                {
                    dat |= (1 << (7 - j));
                    while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 1);
                }
            }
            buf[i] = dat;
        }
        if(buf[0] + buf[1] + buf[2] + buf[3] == buf[4])
        {
            *hh = buf[0];
            *hl = buf[1];
            *th = buf[2];
            *tl = buf[3];
            return 0;
        }
    }
    return 1;
}

// ============ 下行指令解析（App → <主题>/set → 设备） ============
// 从 "k1=v1;k2=v2;..." 里取 key 对应的整数值
static int kv_get_int(const char *s, const char *key, int def)
{
    const char *p = strstr(s, key);
    if(p == NULL) return def;
    p += strlen(key);
    if(*p != '=') return def;
    p++;
    if(*p < '0' || *p > '9') return def;
    int v = 0;
    while(*p >= '0' && *p <= '9')
    {
        v = v * 10 + (*p - '0');
        p++;
    }
    return v;
}

// 下行消息格式：set=th;tempMin=50;tempMax=350;humiMin=200;humiMax=700;gasTh=2500;pm25Th=2000;smokeTh=2000
// 温度/湿度为 ×10 整数，气体/PM2.5/烟雾为 ADC 原始整数
static void ParseSetCommand(const char *payload)
{
    if(strstr(payload, "set=th") == NULL) return;
    int tmin = kv_get_int(payload, "tempMin", -1);
    int tmax = kv_get_int(payload, "tempMax", -1);
    int hmin = kv_get_int(payload, "humiMin", -1);
    int hmax = kv_get_int(payload, "humiMax", -1);
    int gth  = kv_get_int(payload, "gasTh", -1);
    int pth  = kv_get_int(payload, "pm25Th", -1);
    int sth  = kv_get_int(payload, "smokeTh", -1);
    if(tmin >= 0) g_temp_low  = tmin / 10.0f;
    if(tmax >= 0) g_temp_high = tmax / 10.0f;
    if(hmin >= 0) g_humi_low  = hmin / 10.0f;
    if(hmax >= 0) g_humi_high = hmax / 10.0f;
    if(gth  >= 0) g_gas_th  = (uint16_t)gth;
    if(pth  >= 0) g_pm25_th = (uint16_t)pth;
    if(sth  >= 0) g_smoke_th = (uint16_t)sth;
    USART1_SendString("set ok: ");
    USART1_SendString(payload);
    USART1_SendString("\r\n");
}

static char g_rx_line[256];
static uint16_t g_rx_len = 0;

static void ProcessRxLine(const char *line)
{
    // ESP01S AT 固件收到 MQTT 消息输出：+MQTTSUBRECV:0,"topic",len,payload
    if(strstr(line, "+MQTTSUBRECV") != NULL)
    {
        const char *p = strrchr(line, ',');
        if(p != NULL && p[1] != 0)
        {
            ParseSetCommand(p + 1);
        }
    }
}

// 主循环里非阻塞处理环形缓冲，逐行解析
void USART2_Process(void)
{
    while(g_rx_tail != g_rx_head)
    {
        char c = g_rx_ring[g_rx_tail];
        g_rx_tail = (uint16_t)((g_rx_tail + 1) % RX_BUF_SIZE);
        if(c == '\n' || c == '\r')
        {
            if(g_rx_len > 0)
            {
                g_rx_line[g_rx_len] = 0;
                ProcessRxLine(g_rx_line);
                g_rx_len = 0;
            }
        }
        else if(g_rx_len < sizeof(g_rx_line) - 1)
        {
            g_rx_line[g_rx_len++] = c;
        }
    }
}

// ESP01S 连接巴法云 MQTT
void ESP01S_MQTT_Init(void)
{
    static char cmd[192];
    uint8_t r, i;
    mqtt_connected = 0;

    // 初始化阶段禁用接收中断、清空环形缓冲，改用阻塞轮询
    USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
    g_rx_head = 0;
    g_rx_tail = 0;
    g_rx_len = 0;

    USART1_SendString("ESP Bemfa start\r\n");

    USART2_SendString("AT+RST\r\n");
    r = USART2_WaitFor("ready", 8000);
    if(r)
    {
        USART1_SendString("[1] no ready, reply: ");
        USART1_SendString(esp_last_reply);
        USART1_SendString("\r\n");
    }
    else
    {
        USART1_SendString("[1] ready\r\n");
    }
    USART2_Flush(50);

    USART2_SendString("AT\r\n");
    r = USART2_WaitFor("OK", 2000);
    USART1_SendString(r ? "[2] AT no response\r\n" : "[2] AT ok\r\n");
    if(r) return;
    USART2_Flush(30);

    USART2_SendString("ATE0\r\n");
    USART2_WaitFor("OK", 2000);
    USART2_Flush(30);

    r = USART2_WaitFor("WIFI GOT IP", 15000);
    USART2_Flush(50);
    if(r)
    {
        USART2_SendString("AT+CWJAP?\r\n");
        r = USART2_WaitFor("+CWJAP", 2000);
        USART2_Flush(50);
        if(r)
        {
            USART1_SendString("[3] try CWJAP\r\n");
            sprintf(cmd, "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_NAME, WIFI_PWD);
            USART2_SendString(cmd);
            r = USART2_WaitFor("OK", 30000);
            USART2_Flush(50);
            if(r)
            {
                USART1_SendString("[3] CWJAP fail, reply: ");
                USART1_SendString(esp_last_reply);
                USART1_SendString("\r\n");
                return;
            }
        }
    }
    USART1_SendString("[3] wifi ok\r\n");
    delay_ms(300);

    // WiFi 连好后再关一次回显并确认（这时模块空闲，ATE0 不会被 busy 吞掉）
    USART2_Flush(30);
    USART2_SendString("ATE0\r\n");
    r = USART2_WaitFor("OK", 2000);
    USART1_SendString(r ? "[3] ATE0 fail\r\n" : "[3] echo off\r\n");
    USART2_Flush(30);

    USART2_SendString("AT+MQTTCLEAN=0\r\n");
    USART2_WaitFor("OK", 2000);
    USART2_Flush(30);

    for(i = 0; i < 3; i++)
    {
        sprintf(cmd, "AT+MQTTUSERCFG=0,1,\"%s\",\"\",\"\",0,0,\"\"\r\n", BEMFA_UID);
        USART1_SendString("send: ");
        USART1_SendString(cmd);
        USART2_SendString(cmd);
        if(USART2_WaitFor("OK", 5000) == 0)
        {
            USART2_Flush(30);
            break;
        }
        USART1_SendString("[4] USERCFG retry\r\n");
        USART2_Flush(50);
        delay_ms(500);
    }
    if(i >= 3)
    {
        USART1_SendString("[4] USERCFG fail, reply: ");
        USART1_SendString(esp_last_reply);
        USART1_SendString("\r\n");
        return;
    }
    USART1_SendString("[4] USERCFG ok\r\n");

    for(i = 0; i < 2; i++)
    {
        sprintf(cmd, "AT+MQTTCONN=0,\"%s\",%d,1\r\n", MQTT_BROKER, MQTT_PORT);
        USART1_SendString("send: ");
        USART1_SendString(cmd);
        USART2_SendString(cmd);
        if(USART2_WaitFor("+MQTTCONNECTED", 8000) == 0)
        {
            USART2_Flush(50);
            break;
        }
        USART1_SendString("[5] MQTTCONN retry\r\n");
        USART2_Flush(50);
        delay_ms(500);
    }
    if(i >= 2)
    {
        USART1_SendString("[5] MQTTCONN fail, reply: ");
        USART1_SendString(esp_last_reply);
        USART1_SendString("\r\n");
        return;
    }
    mqtt_connected = 1;
    USART1_SendString("Bemfa MQTT connected\r\n");

    // 订阅自己的主题，用于接收 App 下发的 set 指令（发布到 <主题>/set 会推送给订阅者）
    sprintf(cmd, "AT+MQTTSUB=0,\"%s\",0\r\n", BEMFA_DEVICE);
    USART2_SendString(cmd);
    r = USART2_WaitFor("OK", 3000);
    USART1_SendString(r ? "MQTT subscribe fail\r\n" : "MQTT subscribe ok\r\n");
    USART2_Flush(50);

    // 开启接收中断，之后由 USART2_Process 处理下行消息
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
}

// MQTT 发布数据：QoS0，发完就走，不等 OK
void MQTT_PublishData(void)
{
    static char payload[224];
    static char at_cmd[300];
    int t10, h10;
    if(!mqtt_connected) return;

    t10 = (int)(temp * 10.0f + 0.5f);
    h10 = (int)(humi * 10.0f + 0.5f);
    sprintf(payload,
        "t=%d.%d;h=%d.%d;gas=%d;pm25=%d;fire=%d;gasA=%d;smokeA=%d;pm25A=%d;tempA=%d;humiA=%d",
        t10 / 10, t10 % 10, h10 / 10, h10 % 10,
        adc_gas, adc_pm25, flag_fire, flag_gas, flag_smoke,
        flag_pm25, flag_temp, flag_humi);

    sprintf(at_cmd, "AT+MQTTPUB=0,\"%s\",\"%s\",0,0\r\n", MQTT_PUB_TOPIC, payload);
    USART2_SendString(at_cmd);
    USART2_Flush(200);
    USART1_SendString(payload);
    USART1_SendString("\r\n");
}

int main(void)
{
    uint8_t th, tl, hh, hl;
    uint32_t time_collect = 0;
    uint32_t time_pub = 0;
    uint32_t time_retry = 0;
    uint8_t level_danger, level_warn, level_notice, any_alarm;

    USART1_Init();
    USART2_Init();
    ADC_Init_Scan();
    GPIO_SYS_Init();
    ESP01S_MQTT_Init();

    while(1)
    {
        delay_ms(1);
        tick++;
        time_collect++;
        time_pub++;
        time_retry++;

        USART2_Process();   // 处理 App 下发的阈值指令

        // 1s 采集
        if(time_collect >= 1000)
        {
            time_collect = 0;
            if(DHT11_ReadData(&th, &tl, &hh, &hl) == 0)
            {
                temp = th;
                humi = hh;
            }
            adc_gas   = Get_ADC_Value(ADC_Channel_1);
            adc_pm25  = Get_ADC_Value(ADC_Channel_5);
            flag_fire  = !GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4);
            // ========== 上下限判断（阈值已可被下行指令修改） ==========
            flag_gas   = (adc_gas > g_gas_th)   ? 1 : 0;
            flag_smoke = (adc_gas > g_smoke_th) ? 1 : 0;
            flag_pm25  = (adc_pm25 > g_pm25_th) ? 1 : 0;
            flag_temp  = (temp > g_temp_high) || (temp < g_temp_low);
            flag_humi  = (humi > g_humi_high) || (humi < g_humi_low);
        }

        // 3s 上报一次
        if(time_pub >= 3000)
        {
            time_pub = 0;
            MQTT_PublishData();
        }

        // 断连重连
        if(!mqtt_connected && time_retry >= 10000)
        {
            time_retry = 0;
            ESP01S_MQTT_Init();
        }

        // -------- 分级灯 + 最高优先级蜂鸣 --------
        level_danger  = flag_fire || flag_gas;
        level_warn    = flag_smoke || flag_pm25;
        level_notice  = flag_temp || flag_humi;
        any_alarm     = level_danger || level_warn || level_notice;

        // 灯：等级独立，多个等级同时亮
        GPIO_ResetBits(GPIOB, GPIO_Pin_0);
        if(level_danger)
            GPIO_SetBits(GPIOB, GPIO_Pin_1);
        else
            GPIO_ResetBits(GPIOB, GPIO_Pin_1);
        if(level_warn)
            GPIO_SetBits(GPIOA, GPIO_Pin_6);
        else
            GPIO_ResetBits(GPIOA, GPIO_Pin_6);
        if(level_notice)
            GPIO_SetBits(GPIOA, GPIO_Pin_7);
        else
            GPIO_ResetBits(GPIOA, GPIO_Pin_7);

        if(!any_alarm)
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_0);
            GPIO_SetBits(GPIOA, GPIO_Pin_8);   // 无报警，蜂鸣关闭（低电平触发→高电平）
        }
        else
        {
            // 蜂鸣按最高等级优先（低电平响）
            if(level_danger)
            {
                // 危险：长鸣
                GPIO_ResetBits(GPIOA, GPIO_Pin_8);
            }
            else if(level_warn)
            {
                // 警告：快滴 200ms 周期
                if((tick % 200) < 100)
                    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
                else
                    GPIO_SetBits(GPIOA, GPIO_Pin_8);
            }
            else if(level_notice)
            {
                // 提示：慢滴 800ms 周期
                if((tick % 800) < 400)
                    GPIO_ResetBits(GPIOA, GPIO_Pin_8);
                else
                    GPIO_SetBits(GPIOA, GPIO_Pin_8);
            }
        }
    }
}
