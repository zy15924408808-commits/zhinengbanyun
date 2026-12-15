#include "x42s_proto.h"
#include <string.h>

uint8_t X42S_BuildEnable(uint8_t address, bool enable, uint8_t out[6])
{
    if(out == NULL || address == 0U)
    {
        return 0U;
    }
    out[0] = address;
    out[1] = X42S_FUNC_ENABLE;
    out[2] = 0xABU;
    out[3] = enable ? 1U : 0U;
    out[4] = 0x00U;
    out[5] = X42S_CHECKSUM;
    return 6U;
}

uint8_t X42S_BuildSpeed(uint8_t address, uint8_t direction, uint16_t speed_rpm, uint8_t acceleration, uint8_t out[8])
{
    if(out == NULL || address == 0U || direction > 1U || speed_rpm > 3000U)
    {
        return 0U;
    }
    out[0] = address;
    out[1] = X42S_FUNC_SPEED;
    out[2] = direction;
    out[3] = (uint8_t)(speed_rpm >> 8);
    out[4] = (uint8_t)(speed_rpm & 0xFFU);
    out[5] = acceleration;
    out[6] = 0x00U;
    out[7] = X42S_CHECKSUM;
    return 8U;
}

uint8_t X42S_BuildReadPosition(uint8_t address, uint8_t out[3])
{
    if(out == NULL || address == 0U)
    {
        return 0U;
    }
    out[0] = address;
    out[1] = X42S_FUNC_READ_POS;
    out[2] = X42S_CHECKSUM;
    return 3U;
}

/**
 * @brief 初始化四电机应答收集器
 * @param set      待初始化的应答收集器
 * @param address  四台电机的通信地址
 * @param function 本批命令等待的应答功能码
 * @return true 初始化成功，false 参数或电机地址无效
 * @note 初始化失败时，保持收集器原有内容不变
 */
bool X42S_AckSet_Init(X42S_AckSet_t *set, const uint8_t address[4], uint8_t function)
{
    uint8_t i;
    uint8_t j;

    if(set == NULL || address == NULL)
    {
        return false;
    }

    /* 先检查全部地址，避免初始化失败时部分数据已被修改 */
    for(i = 0U; i < 4U; i++)
    {
        /* 单台电机不使用广播地址 */
        if(address[i] == 0U)
        {
            return false;
        }
        /* 仅与后续地址比较，避免自身比较和重复比较 */
        for(j = (uint8_t)(i + 1U); j < 4U; j++)
        {
            if(address[i] == address[j])
            {
                return false;
            }
        }
    }

    /* 复制电机地址，使收集器不依赖外部数组 */
    for(i = 0U; i < 4U; i++)
    {
        set->address[i] = address[i];
    }

    /* 设置目标功能码，清空新一批命令的应答记录 */
    set->function = function;
    set->ok_mask = 0U;
    set->err_mask = 0U;

    return true;
}
/**
 * @brief 处理单条电机应答，更新应答收集器的状态
 * @param set       应答收集器
 * @param response  当前收到的完整电机应答
 * @note 忽略地址或功能码不匹配的应答，每台电机仅记录首次应答
 */
void X42S_AckSet_Feed(X42S_AckSet_t *set, const X42S_Response_t *response)
{
    uint8_t i;
    uint8_t bit;

    /* 检查指针有效性及应答功能码 */
    if(set == NULL || response == NULL || response->function != set->function)
    {
        return;
    }

    /* 根据通信地址查找对应的电机下标 */
    for(i = 0U; i < 4U; i++)
    {
        if(response->address != set->address[i])
        {
            continue;
        }

        /* 根据电机下标生成对应的位掩码 */
        bit = (uint8_t)(1U << i);

        /* 忽略重复应答，避免同一台电机出现成功与失败状态冲突 */
        if(((set->ok_mask | set->err_mask) & bit) != 0U)
        {
            return;
        }

        /* 根据应答状态更新成功或失败记录 */
        if(response->status == X42S_STATUS_OK)
        {
            set->ok_mask |= bit;
        }
        else
        {
            set->err_mask |= bit;
        }
        /* 电机地址唯一，匹配成功后无需继续查找 */
        return;
    }
}

/* 判断四台电机是否均已应答，不区分应答成功或失败 */
bool X42S_AckSet_Complete(const X42S_AckSet_t *set)
{
    return (set != NULL) && (((set->ok_mask | set->err_mask) & 0x0FU) == 0x0FU);
}

/* 判断四台电机是否均已返回成功应答 */
bool X42S_AckSet_AllOk(const X42S_AckSet_t *set)
{
    return (set != NULL) && ((set->ok_mask & 0x0FU) == 0x0FU);
}


void X42S_ParserInit(X42S_Parser_t *parser)
{
    if(parser == NULL)
    {
        return;
    }
    parser->used = 0U;
}

/* 根据功能码判断这一帧应答应有的总长度；功能码不认识返回 0 */
static uint8_t X42S_ExpectedLength(uint8_t function)
{
    switch (function)
    {
    case X42S_FUNC_ENABLE:
    case X42S_FUNC_SPEED:
        return 4U;
    case X42S_FUNC_READ_POS:
        return 8U;
    default:
        return 0U;
    }
}

/* 丢弃缓冲区最早的一个字节，其余数据整体前移，用于重新对齐帧边界 */
static void X42S_Resync(X42S_Parser_t *parser)
{
    memmove(&parser->buffer[0], &parser->buffer[1], (size_t)(parser->used - 1U));
    parser->used--;
}

bool X42S_ParseByte(X42S_Parser_t *parser, uint8_t byte, X42S_Response_t *response)
{
    uint8_t expected_len;
    uint32_t magnitude;

    if(parser == NULL || response == NULL)
    {
        return false;
    }
    /* 理论上不会发生：防止极端情况下越界写 */
    if(parser->used >= X42S_FRAME_MAX)
    {
        X42S_Resync(parser);
    }

    parser->buffer[parser->used] = byte;
    parser->used++;

    /* 至少要收到地址和功能码，才知道这一帧该有多长 */
    if(parser->used < 2U)
    {
        return false;
    }

    expected_len = X42S_ExpectedLength(parser->buffer[1]);

    /* 第2个字节不是认识的功能码：说明帧没对齐，丢第1个字节重新尝试 */
    if(expected_len == 0U)
    {
        X42S_Resync(parser);
        return false;
    }

    /* 还没收够这一帧的长度，继续等 */
    if(parser->used < expected_len)
    {
        return false;
    }

    /* 地址是广播地址，或者效验码不对：丢第1个字节重新对齐 */
    if(parser->buffer[0] == 0U || parser->buffer[expected_len - 1U] != X42S_CHECKSUM)
    {
        X42S_Resync(parser);
        return false;
    }

    /* 到这里，这一帧是完整且校验通过的 */
    response->address  = parser->buffer[0];
    response->function = parser->buffer[1];

    if(expected_len == 4U)
    {
        /* F3/F6应答：第3字节是状态 */
        response->status   = parser->buffer[2];
        response->position = 0;
    }
    else
    {
        /*0x36 读位置应答：第3字节是符号，第4~7字节是32位幅值，高位在前 */
        magnitude = ((uint32_t)parser->buffer[3] << 24)
                  | ((uint32_t)parser->buffer[4] << 16)
                  | ((uint32_t)parser->buffer[5] << 8)
                  |  (uint32_t)parser->buffer[6];

        response->status   = X42S_STATUS_OK;
        response->position = (parser->buffer[2] != 0U) ? -(int32_t)magnitude : (int32_t)magnitude;
    }

    parser->used = 0U;
    return true;
}
