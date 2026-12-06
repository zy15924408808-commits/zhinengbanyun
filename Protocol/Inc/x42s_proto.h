#ifndef X42S_PROTO_H
#define X42S_PROTO_H

#include <stdbool.h>
#include <stdint.h>

/* Emm 固件功能码 */
#define X42S_FUNC_ENABLE        0xF3U
#define X42S_FUNC_SPEED         0xF6U
#define X42S_FUNC_READ_POS      0x36U
#define X42S_CHECKSUM           0x6BU

#define X42S_STATUS_OK          0x02U
#define X42S_POS_COUNTS_PER_REV 65536L  /* Emm 固件：65536 = 一圈 */
#define X42S_FRAME_MAX          8U      /* 当前支持的最长应答 */

/* 电机应答 */
typedef struct
{
    uint8_t address;
    uint8_t function;
    uint8_t status;     /* F3/F6 有效：0x02 表示成功 */
    int32_t position;   /* 0x36 有效：带符号的累计位置 */
} X42S_Response_t;

/* 逐字解析器，保存未收齐的数据 */
typedef struct 
{
    uint8_t buffer[X42S_FRAME_MAX];
    uint8_t used;   /* 有效字节数量 */
} X42S_Parser_t;

/* 组帧：成功返回帧长度，参数错误返回 0 */
uint8_t X42S_BuildEnable(uint8_t address, bool enable, uint8_t out[6]);
uint8_t X42S_BuildSpeed(uint8_t address, uint8_t direction, uint16_t speed_rpm, uint8_t acceleration, uint8_t out[8]);
uint8_t X42S_BuildReadPosition(uint8_t address, uint8_t out[3]);

/* 应答收集器：一批命令分别发送给四台电机以后，收集这四台各自的应答
 * 为什么需要它：原来的写法是“发一台、等一台的应答”，应答必须按顺序到；
 * 改成连续发送四条再一起收以后，应答到达的顺序就不一定和发送顺序一致，需要按电机地址对号入座
*/
typedef struct
{
    uint8_t address[4];     /* 四台电机的地址 */
    uint8_t function;       /* 在等哪个功能码的应答 */
    uint8_t ok_mask;        /* 已经收到的成功应答的电机：bit0~bit3对应address[0]~address[3] */
    uint8_t err_mask;       /* 已经收到失败应答的电机 */
} X42S_AckSet_t;

/* 初始化：地址为 0 或者四个地址有重复时返回 false，此时 set 保持原样 */
bool X42S_AckSet_Init(X42S_AckSet_t *set, const uint8_t address[4], uint8_t function);

/* 喂入一个应答：功能码或者地址不匹配的忽略；每台电机只认第一个应答，后面重复的忽略
 * 状态为 X42S_STATUS_OK 记为成功，其他状态（例如 0xE2 参数错误）记为失败
 */
void X42S_AckSet_Feed(X42S_AckSet_t *set, const X42S_Response_t *response);

/* 四台都已经应答（不管成功还是失败） */
bool X42S_AckSet_Complete(const X42S_AckSet_t *set);

/* 四台都已经应答而且全部成功 */
bool X42S_AckSet_AllOk(const X42S_AckSet_t *set);

/* 解析：输入一个字节，收到完整应答时返回 true */
void X42S_ParserInit(X42S_Parser_t *parser);
bool X42S_ParseByte(X42S_Parser_t *parser, uint8_t byte, X42S_Response_t *response);


#endif /* X42S_PROTO_H */
