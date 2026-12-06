#include "unit_test.h"
#include "x42s_proto.h"

/* 将字节逐个喂给解析器，返回处理最后一个字节时是否解析出完整应答 */
static bool feed(X42S_Parser_t *p, const uint8_t *bytes, int n, X42S_Response_t *r)
{
    bool hit = false;
    int i;

    for(i = 0; i < n; i++)
    {
        hit = X42S_ParseByte(p, bytes[i], r);
    }
    return hit;
}

static void test_build_frames(void)
{
    uint8_t out[8];

    CHECK(X42S_BuildEnable(1, true, out) == 6);
    CHECK(out[0] == 1 && out[1] == 0xF3 && out[2] == 0xAB && out[3] == 1 && out[5] == 0x6B);

    CHECK(X42S_BuildSpeed(2, 1, 1500, 10, out) == 8);
    CHECK(out[2] == 1 && out[3] == 0x05 && out[4] == 0xDC && out[5] == 10 && out[7] == 0x6B);

    CHECK(X42S_BuildReadPosition(4, out) == 3);
    CHECK(out[0] == 4 && out[1] == 0x36 && out[2] == 0x6B);
}

static void test_build_rejects_bad_args(void)
{
    uint8_t out[8];

    CHECK(X42S_BuildEnable(0, true, out) == 0);          /* 广播地址 */
    CHECK(X42S_BuildSpeed(2, 2, 100, 0, out) == 0);      /* 方向非法 */
    CHECK(X42S_BuildSpeed(2, 0, 3001, 0, out) == 0);     /* 速度超过允许范围 */
    CHECK(X42S_BuildReadPosition(0, out) == 0);
}

static void test_parse_ack(void)
{
    X42S_Parser_t p;
    X42S_Response_t r;
    const uint8_t ack[4] = {2, 0xF6, 0x02, 0x6B};

    X42S_ParserInit(&p);
    CHECK(feed(&p, ack, 4, &r));
    CHECK(r.address == 2 && r.function == 0xF6 && r.status == 0x02);
}

static void test_parse_position_sign(void)
{
    X42S_Parser_t p;
    X42S_Response_t r;
    const uint8_t pos[8] = {4, 0x36, 0x00, 0x00, 0x01, 0x00, 0x00, 0x6B};
    const uint8_t neg[8] = {4, 0x36, 0x01, 0x00, 0x03, 0x0C, 0xD7, 0x6B};  /* -199895 */

    X42S_ParserInit(&p);
    CHECK(feed(&p, pos, 8, &r));
    CHECK(r.position == 65536);

    CHECK(feed(&p, neg, 8, &r));
    CHECK(r.position == -199895);
}

static void test_parse_resync_after_noise(void)
{
    X42S_Parser_t p;
    X42S_Response_t r;
    const uint8_t noisy[6] = {0x11, 0x22, 3, 0xF3, 0x02, 0x6B};

    X42S_ParserInit(&p);
    CHECK(feed(&p, noisy, 6, &r));
    CHECK(r.address == 3 && r.function == 0xF3);
}

static void test_parse_rejects_bad_checksum(void)
{
    X42S_Parser_t p;
    X42S_Response_t r;
    const uint8_t bad[4] = {2, 0xF6, 0x02, 0x00};

    X42S_ParserInit(&p);
    CHECK(!feed(&p, bad, 4, &r));
}

static X42S_Response_t ack(uint8_t addr, uint8_t func, uint8_t status)
{
    X42S_Response_t r;

    r.address = addr;
    r.function = func;
    r.status = status;
    r.position = 0;
    return r;
}

static void test_ackset_in_order(void)
{
    static const uint8_t addr[4] = {1, 2, 3, 4};
    X42S_AckSet_t s;
    X42S_Response_t r;
    uint8_t i;

    CHECK(X42S_AckSet_Init(&s, addr, X42S_FUNC_SPEED));
    CHECK(!X42S_AckSet_Complete(&s));
    CHECK(!X42S_AckSet_AllOk(&s));

    for(i = 1U; i <= 4U; i++)
    {
        CHECK(!X42S_AckSet_Complete(&s));       /* 四台电机的应答未收齐之前，不能判定为完成 */
        r = ack(i, X42S_FUNC_SPEED, X42S_STATUS_OK);
        X42S_AckSet_Feed(&s, &r);
    }
    CHECK(X42S_AckSet_Complete(&s));
    CHECK(X42S_AckSet_AllOk(&s));
}

static void test_ackset_out_of_order(void)
{
    static const uint8_t addr[4] = {1, 2, 3, 4};
    static const uint8_t order[4] = {3, 1, 4, 2};
    X42S_AckSet_t s;
    X42S_Response_t r;
    uint8_t i;

    CHECK(X42S_AckSet_Init(&s, addr, X42S_FUNC_SPEED));
    for(i = 0U; i < 4U; i++)
    {
        r = ack(order[i], X42S_FUNC_SPEED, X42S_STATUS_OK);
        X42S_AckSet_Feed(&s, &r);
    }
    CHECK(X42S_AckSet_AllOk(&s));
}

static void test_ackset_ignores_unrelated(void)
{
    static const uint8_t addr[4] = {1, 2, 3, 4};
    X42S_AckSet_t s;
    X42S_Response_t r;

    CHECK(X42S_AckSet_Init(&s, addr, X42S_FUNC_SPEED));

    r = ack(1, X42S_FUNC_ENABLE, X42S_STATUS_OK);       /* 功能码不匹配：使能应答不能作为速度命令的应答 */
    X42S_AckSet_Feed(&s, &r);
    r = ack(9, X42S_FUNC_SPEED, X42S_STATUS_OK);        /* 忽略不属于这四台电机的应答 */
    X42S_AckSet_Feed(&s, &r);
    X42S_AckSet_Feed(&s, NULL);
    X42S_AckSet_Feed(NULL, &r);

    CHECK(s.ok_mask == 0U && s.err_mask == 0U);
}

static void test_ackset_error_status(void)
{
    static const uint8_t addr[4] = {1, 2, 3, 4};
    X42S_AckSet_t s;
    X42S_Response_t r;
    uint8_t i;

    CHECK(X42S_AckSet_Init(&s, addr, X42S_FUNC_SPEED));
    for(i = 1U; i <= 4U; i++)
    {
        r = ack(i, X42S_FUNC_SPEED, (i == 3U) ? 0xE2U : X42S_STATUS_OK);
        X42S_AckSet_Feed(&s, &r);
    }

    CHECK(X42S_AckSet_Complete(&s));        /* 四台电机都已应答，不论成功还是失败 */
    CHECK(!X42S_AckSet_AllOk(&s));          /* 其中一台返回错误，因此不能判定为全部成功 */
    CHECK(s.err_mask == 0x04U);             /* 第三台电机对应 bit2 */
    CHECK(s.ok_mask == 0x0BU);
}

static void test_ackset_first_ack_wins(void)
{
    static const uint8_t addr[4] = {1, 2, 3, 4};
    X42S_AckSet_t s;
    X42S_Response_t r;

    CHECK(X42S_AckSet_Init(&s, addr, X42S_FUNC_SPEED));

    r = ack(1, X42S_FUNC_SPEED, X42S_STATUS_OK);
    X42S_AckSet_Feed(&s, &r);
    r = ack(1, X42S_FUNC_SPEED, 0xE2U);                 /* 以第一次应答为准，后续错误应答不能覆盖已有结果 */
    X42S_AckSet_Feed(&s, &r);
    CHECK(s.ok_mask == 0x01U && s.err_mask == 0U);

    /* 同一台电机重复应答，不能算作多台电机已经应答 */
    r = ack(1, X42S_FUNC_SPEED, X42S_STATUS_OK);
    X42S_AckSet_Feed(&s, &r);
    X42S_AckSet_Feed(&s, &r);
    CHECK(!X42S_AckSet_Complete(&s));
}

static void test_ackset_init_validation(void)
{
    static const uint8_t good[4] = {1, 2, 3, 4};
    static const uint8_t zero[4] = {1, 2, 0, 4};
    static const uint8_t dup[4] = {1, 2, 3, 1};
    X42S_AckSet_t s;

    s.ok_mask = 0x55U;                       /* 初始化失败时，应答收集器必须保持原样 */
    CHECK(!X42S_AckSet_Init(&s, zero, X42S_FUNC_SPEED));
    CHECK(!X42S_AckSet_Init(&s, dup, X42S_FUNC_SPEED));
    CHECK(!X42S_AckSet_Init(&s, NULL, X42S_FUNC_SPEED));
    CHECK(!X42S_AckSet_Init(NULL, good, X42S_FUNC_SPEED));
    CHECK(s.ok_mask == 0x55U);

    CHECK(X42S_AckSet_Init(&s, good, X42S_FUNC_SPEED));
    CHECK(s.ok_mask == 0U && s.err_mask == 0U && s.function == X42S_FUNC_SPEED);
    CHECK(!X42S_AckSet_Complete(NULL));
    CHECK(!X42S_AckSet_AllOk(NULL));
}

void run_x42s_proto_tests(void)
{
    RUN_TEST(test_build_frames);
    RUN_TEST(test_build_rejects_bad_args);
    RUN_TEST(test_parse_ack);
    RUN_TEST(test_parse_position_sign);
    RUN_TEST(test_parse_resync_after_noise);
    RUN_TEST(test_parse_rejects_bad_checksum);
    RUN_TEST(test_ackset_in_order);
    RUN_TEST(test_ackset_out_of_order);
    RUN_TEST(test_ackset_ignores_unrelated);
    RUN_TEST(test_ackset_error_status);
    RUN_TEST(test_ackset_first_ack_wins);
    RUN_TEST(test_ackset_init_validation);
}
