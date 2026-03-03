#include "infrared.hpp"
#include "usart.h"
#include "cmsis_os2.h"

static uint8_t   s_uart1_dma_rx_3bytes[3] = { 0, 0, 0 };
Infrared<256, 5> infrared(&huart1, 0xA1, 5);

static bool SendInfraredFrame(
        Infrared<256, 5>& infrared, uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4)
{
    const uint8_t payload[5] = { b0, b1, b2, b3, b4 };
    return infrared.sendPacket(payload);
}

extern "C" void Init(void* argument)
{
    (void) argument;

    uint64_t txCounter = 0;
    HAL_UART_Receive_DMA(&huart1, s_uart1_dma_rx_3bytes, 3);
    while (1)
    {
        (void) SendInfraredFrame(infrared,
                                 static_cast<uint8_t>(txCounter >> 32),
                                 static_cast<uint8_t>(txCounter >> 24),
                                 static_cast<uint8_t>(txCounter >> 16),
                                 static_cast<uint8_t>(txCounter >> 8),
                                 static_cast<uint8_t>(txCounter));
        ++txCounter;
        osDelay(500);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        infrared.onUartReceive(s_uart1_dma_rx_3bytes);

        HAL_UART_Receive_DMA(&huart1, s_uart1_dma_rx_3bytes, 3);
    }
}
/*
using T                                 = Infrared<256, 3>;
T*             s_infrared               = nullptr;
static uint8_t s_uart1_dma_rx_3bytes[3] = { 0, 0, 0 };

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart1)
    {
        if (s_infrared != nullptr)
        {
            s_infrared->onUartReceive(s_uart1_dma_rx_3bytes);
        }
        HAL_UART_Receive_DMA(&huart1, s_uart1_dma_rx_3bytes, 3);
    }
}

extern "C" void Init(void* argument)
{
    (void) argument;

    s_infrared = new T(&huart1, 0xA1, 3);

    HAL_UART_Receive_DMA(&huart1, s_uart1_dma_rx_3bytes, 3);

    while (1)
    {
        // 仅接收模式：DMA回调中已将数据喂给infrared
        // 可在这里读取最近有效payload并做业务处理
        // const uint8_t* rx = infrared.lastValidData();
        // const size_t   n  = infrared.lastValidDataLen();
        osDelay(100);
    }
}
*/