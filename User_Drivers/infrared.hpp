#pragma once

#include <cstddef>
#include <cstdint>
#include <algorithm>

#include "CRC16.hpp"
#include "RingBuffer.hpp"
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

using MyCRC16 = crc::CRC16<0x8005, 0x0000, true, true, 0x0000>;

template <size_t Size, size_t FramePayloadLen> class Infrared
{
public:
    Infrared(UART_HandleTypeDef* huart, uint8_t address, int max_retry = 3);
    ~Infrared();

    Infrared(const Infrared&)            = delete;
    Infrared& operator=(const Infrared&) = delete;

    // 获取最近一次有效payload指针与长度（不包含type/seq）

    const uint8_t* lastValidData() const
    {
        return lastValidData_;
    }
    size_t lastValidDataLen() const
    {
        return lastValidDataLen_;
    }

    // 入队payload（内部会封装type+seq+crc）
    bool sendPacket(const uint8_t* data);

    // 发送ACK帧（高优先级入队，由发送线程优先发送）
    void sendAck(uint8_t seq);

    // 在串口接收中断回调里调用：每次输入3字节，只入接收环形缓冲区
    void onUartReceive(const uint8_t bytes[3]);

private:
    static void UartSendTaskWrapper(void* argument);
    static void UartDecodeTaskWrapper(void* argument);

    void uartSendTask();
    void uartDecodeTask();
    void transmitRawPacket(const uint8_t* packet, size_t packet_len);
    bool trySendOneAck();

private:
    static constexpr uint8_t kFrameTypeData   = 0x01;
    static constexpr uint8_t kFrameTypeAck    = 0x02;
    static constexpr size_t  kMaxPayloadBytes = 0xFD; // 最大发送/接收payload

private:
    uint8_t lastValidData_
            [FramePayloadLen] = {}; // 最近一次有效payload（构造时按frame_payload_len_分配）
    size_t lastValidDataLen_  = 0;

    uint8_t txDataBuf_[FramePayloadLen]       = {}; // 发送任务临时payload缓冲
    uint8_t txBodyBuf_[FramePayloadLen + 2]   = {}; // 发送任务临时body缓冲(type+seq+payload)
    uint8_t txPacketBuf_[FramePayloadLen + 7] = {}; // 发送任务临时整包缓冲(AABB+len+body+crc)
    uint8_t rxBodyBuf_[FramePayloadLen + 2]   = {}; // 解码任务临时body缓冲(type+seq+payload)

    libs::RingBuffer<uint8_t, Size> tx_buffer_;  // 发送环形缓冲区
    libs::RingBuffer<uint8_t, Size> ack_buffer_; // ACK高优先级队列（仅存seq）
    libs::RingBuffer<uint8_t, Size> rx_buffer_;  // 接收环形缓冲区

    UART_HandleTypeDef* huart_     = nullptr; // 串口句柄
    uint8_t             address_   = 0;       // 红外模块发送地址
    int                 max_retry_ = 3;       // 自动重发次数（每次间隔500ms等待反馈）

    osThreadId_t     txTaskId_    = nullptr; // 发送线程ID
    osThreadId_t     rxTaskId_    = nullptr; // 接收解码线程ID
    osEventFlagsId_t rxEventFlag_ = nullptr; // bit0: 收到ACK反馈

    volatile int     num_TxMessage_     = 0;
    volatile int     num_AckMessage_    = 0;
    volatile uint8_t nextTxSeq_         = 0;
    volatile uint8_t lastAckSeq_        = 0xFF;
    size_t           frame_payload_len_ = 0;
    bool             init_ok_           = false;
};

// ================= 实现 =================

template <size_t Size, size_t FramePayloadLen>
Infrared<Size, FramePayloadLen>::Infrared(UART_HandleTypeDef* huart,
                                          uint8_t             address,
                                          int                 max_retry) :
    huart_(huart), address_(address), max_retry_(max_retry)
{
    frame_payload_len_ = (FramePayloadLen > kMaxPayloadBytes) ? kMaxPayloadBytes : FramePayloadLen;
    if (frame_payload_len_ == 0)
    {
        return;
    }

    rxEventFlag_ = osEventFlagsNew(nullptr);
    if (rxEventFlag_ == nullptr)
    {
        return;
    }

    osThreadAttr_t attr{};
    attr.stack_size = 1024;
    attr.priority   = osPriorityNormal;
    attr.name       = "InfraredUartSend";
    txTaskId_       = osThreadNew(UartSendTaskWrapper, this, &attr);
    if (txTaskId_ == nullptr)
    {
        return;
    }

    attr.name = "InfraredUartDecode";
    rxTaskId_ = osThreadNew(UartDecodeTaskWrapper, this, &attr);
    if (rxTaskId_ == nullptr)
    {
        return;
    }

    init_ok_ = true;
}

template <size_t Size, size_t FramePayloadLen> Infrared<Size, FramePayloadLen>::~Infrared() {}

template <size_t Size, size_t FramePayloadLen>
bool Infrared<Size, FramePayloadLen>::sendPacket(const uint8_t* data)
{
    if (!init_ok_)
        return false;

    if (data == nullptr || frame_payload_len_ == 0)
        return false;

    // AABB + len + data
    const size_t need       = 2 + 1 + frame_payload_len_;
    const size_t free_space = Size - tx_buffer_.size(); // 简化估算
    if (free_space < need)
        return false;

    bool ok = true;
    ok &= tx_buffer_.push(0xAA);
    ok &= tx_buffer_.push(0xBB);
    ok &= tx_buffer_.push(static_cast<uint8_t>(frame_payload_len_));
    for (size_t i = 0; i < frame_payload_len_; ++i)
    {
        ok &= tx_buffer_.push(data[i]);
    }

    if (ok)
    {
        ++num_TxMessage_;
    }
    return ok;
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::sendAck(uint8_t seq)
{
    if (!init_ok_)
    {
        return;
    }

    if (ack_buffer_.push(seq))
    {
        ++num_AckMessage_;
    }
}

template <size_t Size, size_t FramePayloadLen> bool Infrared<Size, FramePayloadLen>::trySendOneAck()
{
    if (num_AckMessage_ <= 0)
    {
        return false;
    }

    uint8_t ack_seq = 0;
    if (!ack_buffer_.pop(ack_seq))
    {
        return false;
    }

    if (num_AckMessage_ > 0)
    {
        --num_AckMessage_;
    }

    uint8_t body[2];
    body[0] = kFrameTypeAck;
    body[1] = ack_seq;

    const uint16_t crc16 = MyCRC16::calc(body, sizeof(body));

    uint8_t packet[2 + 1 + sizeof(body) + 2];
    packet[0] = 0xAA;
    packet[1] = 0xBB;
    // 协议约定：len表示纯payload长度，不包含type/seq/CRC等。ACK无payload，所以len=0。
    packet[2] = 0;
    packet[3] = body[0];
    packet[4] = body[1];
    packet[5] = static_cast<uint8_t>((crc16 >> 8) & 0xFF);
    packet[6] = static_cast<uint8_t>(crc16 & 0xFF);

    transmitRawPacket(packet, sizeof(packet));
    return true;
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::transmitRawPacket(const uint8_t* packet, size_t packet_len)
{
    size_t sent = 0;
    while (sent < packet_len)
    {
        uint8_t frame[5] = { address_, 0xF1, 0, 0, 0 };
        for (int i = 0; i < 3; ++i)
        {
            if (sent + static_cast<size_t>(i) < packet_len)
            {
                frame[2 + i] = packet[sent + i];
            }
        }
        HAL_UART_Transmit(huart_, frame, 5, 10);
        sent += 3;
        osDelay(500);
    }
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::onUartReceive(const uint8_t bytes[3])
{
    (void) rx_buffer_.push(bytes[0]);
    (void) rx_buffer_.push(bytes[1]);
    (void) rx_buffer_.push(bytes[2]);
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::UartSendTaskWrapper(void* argument)
{
    if (argument != nullptr)
    {
        static_cast<Infrared<Size, FramePayloadLen>*>(argument)->uartSendTask();
    }
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::UartDecodeTaskWrapper(void* argument)
{
    if (argument != nullptr)
    {
        static_cast<Infrared<Size, FramePayloadLen>*>(argument)->uartDecodeTask();
    }
}

template <size_t Size, size_t FramePayloadLen> void Infrared<Size, FramePayloadLen>::uartSendTask()
{
    while (1)
    {
        if (!init_ok_)
        {
            osDelay(50);
            continue;
        }

        // ACK高优先级：优先于普通消息发送
        while (trySendOneAck())
        {
        }

        if (num_TxMessage_ <= 0)
        {
            osDelay(2);
            continue;
        }

        // 取一包：AABB + len + data（发送队列中保证AABB结构）
        uint8_t header0 = 0, header1 = 0, len = 0;
        if (!tx_buffer_.pop(header0) || !tx_buffer_.pop(header1) || !tx_buffer_.pop(len))
        {
            osDelay(1);
            continue;
        }
        (void) header0; // 避免编译器告警
        (void) header1;

        if (len != frame_payload_len_)
        {
            // payload 长度不符，丢弃
            for (uint8_t i = 0; i < len; ++i)
            {
                uint8_t drop = 0;
                (void) tx_buffer_.pop(drop);
            }
            osDelay(1);
            continue;
        }

        for (uint8_t i = 0; i < len; ++i)
        {
            uint8_t d = 0;
            (void) tx_buffer_.pop(d);
            txDataBuf_[i] = d;
        }

        txBodyBuf_[0]     = kFrameTypeData;
        const uint8_t seq = nextTxSeq_++;
        txBodyBuf_[1]     = seq;
        for (uint8_t i = 0; i < len; ++i)
        {
            txBodyBuf_[2 + i] = txDataBuf_[i];
        }

        const size_t body_size = static_cast<size_t>(len) + 2; // type + seq + payload

        // 拼完整包：AABB + len + (type+seq+data) + CRC16
        const uint16_t crc16 = MyCRC16::calc(txBodyBuf_, body_size);

        txPacketBuf_[0] = 0xAA;
        txPacketBuf_[1] = 0xBB;
        // 协议约定：len表示纯payload长度
        txPacketBuf_[2] = static_cast<uint8_t>(len);
        for (size_t i = 0; i < body_size; ++i)
        {
            txPacketBuf_[3 + i] = txBodyBuf_[i];
        }
        txPacketBuf_[3 + body_size]     = static_cast<uint8_t>((crc16 >> 8) & 0xFF);
        txPacketBuf_[3 + body_size + 1] = static_cast<uint8_t>(crc16 & 0xFF);
        const size_t full_packet_size   = 3 + body_size + 2;

        // 自动重发：2000ms内没收到匹配seq的ACK则重发
        int retry = 0;
        for (; retry < max_retry_; ++retry)
        {
            (void) osEventFlagsClear(rxEventFlag_, 0x01);

            transmitRawPacket(txPacketBuf_, full_packet_size);

            bool     ack_ok      = false;
            uint32_t waited_time = 0;
            while (waited_time < 2000U)
            {
                while (trySendOneAck())
                {
                }

                const uint32_t flags = osEventFlagsWait(rxEventFlag_, 0x01, osFlagsWaitAny, 10);
                if ((flags & 0x01U) != 0U && lastAckSeq_ == seq)
                {
                    ack_ok = true;
                    break;
                }
                waited_time += 10U;
            }

            if (ack_ok)
            {
                break;
            }
        }

        --num_TxMessage_;
    }
}

template <size_t Size, size_t FramePayloadLen>
void Infrared<Size, FramePayloadLen>::uartDecodeTask()
{
    auto waitForBytesBlocking = [&](size_t need)
    {
        while (rx_buffer_.size() < need)
        {
            osDelay(5);
        }
    };

    while (1)
    {
        if (!init_ok_)
        {
            osDelay(50);
            continue;
        }

        // 自动对齐到帧头：循环查找AABB（保留尾部0xAA，不丢跨批次帧头）
        bool found_header = false;
        bool has_aa       = false;
        while (!found_header)
        {
            waitForBytesBlocking(1);

            uint8_t curr = 0;
            (void) rx_buffer_.pop(curr);

            if (!has_aa)
            {
                has_aa = (curr == 0xAA);
            }
            else
            {
                if (curr == 0xBB)
                {
                    found_header = true;
                }
                else
                {
                    has_aa = (curr == 0xAA);
                }
            }
        }

        // 读取len
        waitForBytesBlocking(1);

        uint8_t len = 0;
        (void) rx_buffer_.pop(len);

        // 协议约定：len表示纯payload长度；帧格式：AABB + len + type + seq + payload(len) + crc16
        if (len > kMaxPayloadBytes)
        {
            continue;
        }

        // 找到 AABB + len 后，等待本帧剩余字节全部到齐再读取：type + seq + payload(len) + crc16
        const size_t remain_need = static_cast<size_t>(len) + 4;
        waitForBytesBlocking(remain_need);

        uint8_t frame_type_head = 0;
        (void) rx_buffer_.pop(frame_type_head);

        // 读取seq
        uint8_t seq = 0;
        (void) rx_buffer_.pop(seq);

        rxBodyBuf_[0] = frame_type_head;
        rxBodyBuf_[1] = seq;

        // 读取payload
        for (size_t i = 0; i < static_cast<size_t>(len); ++i)
        {
            uint8_t b = 0;
            (void) rx_buffer_.pop(b);
            rxBodyBuf_[2 + i] = b;
        }

        uint8_t crc_h = 0;
        uint8_t crc_l = 0;
        (void) rx_buffer_.pop(crc_h);
        (void) rx_buffer_.pop(crc_l);

        // len是纯payload长度：ACK期望len=0，DATA期望len=frame_payload_len_
        if ((frame_type_head == kFrameTypeAck && len != 0U) ||
            (frame_type_head == kFrameTypeData && len != frame_payload_len_) ||
            (frame_type_head != kFrameTypeAck && frame_type_head != kFrameTypeData))
        {
            continue;
        }

        const uint16_t recv_crc = static_cast<uint16_t>((crc_h << 8) | crc_l);
        const size_t   body_len = static_cast<size_t>(len) + 2; // type + seq + payload
        const uint16_t calc_crc = MyCRC16::calc(rxBodyBuf_, body_len);
        if (recv_crc != calc_crc)
        {
            // CRC失败：当前AABB后的这帧已丢弃，下一轮继续自动找下一个AABB
            continue;
        }

        const uint8_t frame_type = rxBodyBuf_[0];

        if (frame_type == kFrameTypeAck)
        {
            // 收到ACK
            lastAckSeq_ = seq;
            if (rxEventFlag_ != nullptr)
            {
                osEventFlagsSet(rxEventFlag_, 0x01);
            }
            continue;
        }

        if (frame_type == kFrameTypeData)
        {
            // 收到数据帧
            for (size_t i = 0; i < frame_payload_len_; ++i)
            {
                lastValidData_[i] = rxBodyBuf_[2 + i];
            }
            lastValidDataLen_ = frame_payload_len_;
            sendAck(seq);
        }
    }
}