#include <isotp/send.h>
#include <bitfield/bitfield.h>
#include <string.h>

#define PCI_NIBBLE_INDEX 0
#define PAYLOAD_LENGTH_NIBBLE_INDEX 1
#define PAYLOAD_BYTE_INDEX 1

void isotp_complete_send(IsoTpShims *shims, IsoTpMessage *message,
                         bool status, IsoTpMessageSentHandler callback)
{
    if (callback != NULL)
    {
        callback(message, status);
    }
}

IsoTpSendHandle isotp_send_single_frame(IsoTpShims *shims, IsoTpMessage *message,
                                        IsoTpMessageSentHandler callback)
{
    IsoTpSendHandle handle = {
        success : false,
        completed : true
    };

    uint8_t can_data[CAN_MESSAGE_BYTE_SIZE] = {0};
    if (!set_nibble(PCI_NIBBLE_INDEX, PCI_SINGLE, can_data, sizeof(can_data)))
    {
        shims->log("Unable to set PCI in CAN data");
        return handle;
    }

    if (!set_nibble(PAYLOAD_LENGTH_NIBBLE_INDEX, message->size, can_data,
                    sizeof(can_data)))
    {
        shims->log("Unable to set payload length in CAN data");
        return handle;
    }

    if (message->size > 0)
    {
        memcpy(&can_data[1], message->payload, message->size);
    }

    shims->send_can_message(message->arbitration_id, can_data,
                            shims->frame_padding ? 8 : 1 + message->size);
    handle.success = true;
    isotp_complete_send(shims, message, true, callback);
    return handle;
}

static bool send_first_frame(IsoTpShims *shims, IsoTpSendHandle *handle)
{
    uint8_t can_data[CAN_MESSAGE_BYTE_SIZE] = {0};

    // 设置PCI类型为首帧
    if (!set_nibble(PCI_NIBBLE_INDEX, PCI_FIRST_FRAME, can_data, sizeof(can_data)))
    {
        shims->log("Unable to set PCI for first frame");
        return false;
    }

    // 设置消息总长度(12位)
    can_data[0] |= (handle->message_size >> 8) & 0x0F;
    can_data[1] = handle->message_size & 0xFF;

    // 复制首帧中的数据(最多6字节) - 使用安全的逐字节复制
    uint8_t data_bytes = handle->message_size > 6 ? 6 : handle->message_size;

    // 安全地逐字节复制数据
    for (uint8_t i = 0; i < data_bytes; i++)
    {
        can_data[2 + i] = handle->message_buffer[i];
    }
    handle->bytes_sent = data_bytes;

    // 发送CAN消息
    return shims->send_can_message(handle->sending_arbitration_id, can_data,
                                   shims->frame_padding ? 8 : 2 + data_bytes);
}

static bool send_consecutive_frame(IsoTpShims *shims, IsoTpSendHandle *handle)
{
    uint8_t can_data[CAN_MESSAGE_BYTE_SIZE] = {0};

    // 设置PCI类型为连续帧，并设置序列号
    if (!set_nibble(PCI_NIBBLE_INDEX, PCI_CONSECUTIVE_FRAME, can_data, sizeof(can_data)))
    {
        shims->log("Unable to set PCI for consecutive frame");
        return false;
    }

    can_data[0] |= handle->sequence_number & 0x0F;

    // 复制数据(最多7字节) - 使用安全的逐字节复制
    uint16_t data_bytes = handle->message_size - handle->bytes_sent;
    data_bytes = data_bytes > 7 ? 7 : data_bytes;

    // 安全地逐字节复制数据
    for (uint8_t i = 0; i < data_bytes; i++)
    {
        can_data[1 + i] = handle->message_buffer[handle->bytes_sent + i];
    }
    handle->bytes_sent += data_bytes;

    // 更新序列号(0-15循环)
    handle->sequence_number = (handle->sequence_number + 1) & 0x0F;

    // 发送CAN消息
    return shims->send_can_message(handle->sending_arbitration_id, can_data,
                                   shims->frame_padding ? 8 : 1 + data_bytes);
}

static bool send_next_consecutive_frames(IsoTpShims *shims, IsoTpSendHandle *handle)
{
    uint8_t frames_to_send = handle->block_size;

    // 如果块大小为0，表示可以无限制发送
    if (frames_to_send == 0)
    {
        frames_to_send = 0xFF; // 使用一个较大的值
    }

    // 发送连续帧
    for (uint8_t i = 0; i < frames_to_send; i++)
    {
        // 检查是否已发送完所有数据
        if (handle->bytes_sent >= handle->message_size)
        {
            handle->completed = true;
            handle->success = true;

            // 调用回调函数
            if (handle->message_sent_callback != NULL)
            {
                // 需要构造一个消息对象传递给回调
                IsoTpMessage message = {
                    .arbitration_id = handle->sending_arbitration_id,
                    .size = handle->message_size,
                    .completed = true,
                    .multi_frame = true};
                // 注意：这里不能直接使用message_buffer，因为可能已经被释放
                // 如果需要，可以在调用回调前复制数据
                handle->message_sent_callback(&message, true);
            }
            return true;
        }

        // 发送一帧数据
        if (!send_consecutive_frame(shims, handle))
        {
            handle->success = false;
            handle->completed = true;
            // message_buffer是固定长度缓冲区，无需释放
            return false;
        }

        // 如果设置了分离时间，需要等待
        if (handle->separation_time > 0)
        {
            // 使用定时器等待指定时间
            // 这里可能需要修改API，支持定时发送
        }
    }
    // 如果发送了指定数量的帧后还有数据，需要等待下一个流控制帧
    if (handle->bytes_sent < handle->message_size)
    {
        handle->waiting_for_flow_control = true;
    }

    return false;
}

IsoTpSendHandle isotp_send_multi_frame(IsoTpShims *shims, IsoTpMessage *message,
                                       IsoTpMessageSentHandler callback)
{
    IsoTpSendHandle handle = {
        .completed = false,
        .success = true,
        .sending_arbitration_id = message->arbitration_id,
        // 注意：这里需要根据实际情况设置接收仲裁ID，而不是简单加0x8
        .receiving_arbitration_id = message->arbitration_id,
        .message_sent_callback = callback,
        .waiting_for_flow_control = true,
        .sequence_number = 1,
        .block_size = 0,
        .separation_time = 0,
        .flow_status = PCI_FLOW_STATUS_CONTINUE};

    // 1. 检查消息大小是否超过最大限制（使用固定长度缓冲区）
    if (message->size == 0)
    {
        if (shims->log != NULL)
        {
            shims->log("警告: message->size为0，无需进行memcpy操作");
        }
        handle.message_size = 0;
    }
    else if (message->size > MAX_ISO_TP_MESSAGE_SIZE)
    {
        if (shims->log != NULL)
        {
            shims->log("错误: message->size=%d 超过最大限制MAX_ISO_TP_MESSAGE_SIZE", message->size);
        }
        handle.success = false;
        handle.completed = true;
        return handle;
    }
    else if (message->payload == NULL)
    {
        if (shims->log != NULL)
        {
            shims->log("错误: message->payload为NULL，无法进行memcpy操作");
        }
        handle.success = false;
        handle.completed = true;
        return handle;
    }
    else
    {
        // 安全地复制数据到固定长度缓冲区
        for (size_t i = 0; i < message->size; i++)
        {
            handle.message_buffer[i] = message->payload[i];
        }
    }

    // 最后设置message_size，确保在所有检查都通过后
    handle.message_size = message->size;

    // 2. 发送首帧(First Frame)
    if (!send_first_frame(shims, &handle))
    {
        handle.success = false;
        handle.completed = true;
        return handle;
    }

    return handle;
}

IsoTpSendHandle isotp_send(IsoTpShims *shims, const uint32_t arbitration_id,
                           const uint8_t payload[], uint16_t size,
                           IsoTpMessageSentHandler callback)
{
    IsoTpMessage message = {
        arbitration_id : arbitration_id,
        size : size
    };

    memcpy(message.payload, payload, size);
    if (size < 8)
    {
        return isotp_send_single_frame(shims, &message, callback);
    }
    else
    {
        return isotp_send_multi_frame(shims, &message, callback);
    }
}
static void flow_control_timeout_handler(IsoTpSendHandle *handle)
{
    if (handle->waiting_for_flow_control)
    {
        handle->success = false;
        handle->completed = true;
        // message_buffer是固定长度缓冲区，无需释放

        // 调用回调通知失败
        if (handle->message_sent_callback != NULL)
        {
            IsoTpMessage message = {
                .arbitration_id = handle->sending_arbitration_id,
                .size = 0,
                .completed = true,
                .multi_frame = true};
            handle->message_sent_callback(&message, false);
        }
    }
}

bool isotp_continue_send(IsoTpShims *shims, IsoTpSendHandle *handle,
                         const uint32_t arbitration_id, const uint8_t data[],
                         const uint8_t size)
{
    // 检查是否是预期的接收仲裁ID
    if (handle->receiving_arbitration_id != arbitration_id)
    {
        if (shims->log != NULL)
        {
            shims->log("Arb ID 0x%x doesn't match expected rx ID 0x%x",
                       arbitration_id, handle->receiving_arbitration_id);
        }
        return false;
    }

    // 检查是否是流控制帧
    IsoTpProtocolControlInformation pci = (IsoTpProtocolControlInformation)
        get_nibble(data, size, 0);

    if (pci == PCI_FLOW_CONTROL_FRAME)
    {
        // 解析流控制帧
        handle->flow_status = (IsoTpFlowStatus)get_nibble(data, size, 1);
        handle->block_size = data[1];
        handle->separation_time = data[2];

        // 根据流控制状态处理
        switch (handle->flow_status)
        {
        case PCI_FLOW_STATUS_CONTINUE:
            handle->waiting_for_flow_control = false;
            // 开始发送连续帧
            return send_next_consecutive_frames(shims, handle);
        case PCI_FLOW_STATUS_WAIT:
            // 等待后再尝试发送
            // 可以使用set_timer设置一个定时器
            return false;
        case PCI_FLOW_STATUS_OVERFLOW:
            // 接收方缓冲区溢出，发送失败
            handle->success = false;
            handle->completed = true;
            // message_buffer是固定长度缓冲区，无需释放
            return true;
        default:
            // 未识别的流控制状态
            if (shims->log != NULL)
            {
                shims->log("Unknown flow control status: %d", handle->flow_status);
            }
            handle->success = false;
            handle->completed = true;
            return true;
        }
    }

    // 收到的不是流控制帧
    if (shims->log != NULL)
    {
        shims->log("Received frame is not a flow control frame, PCI: %d", pci);
    }
    handle->success = false;
    handle->completed = true;
    return true;
}
