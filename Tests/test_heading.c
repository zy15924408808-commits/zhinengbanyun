#include "unit_test.h"
#include "heading.h"
#include <math.h>
#include <stdint.h>

#define DEG(x) ((float)(x) * 0.0174532925f)

/* 测试用参数：每度 1 rpm，上限 5 rpm，死区 1°，误差超过 15° 放弃 */
static const Heading_Config_t cfg = {57.29578f, 5, 0.01745329f, 0.2617994f};

/* 调用一次并返回结果：方便把“返回值和输出”一起检查 */
static bool calc(float target_deg, float current_deg, int16_t *out)
{
    return Heading_Calc(&cfg, DEG(target_deg), DEG(current_deg), out);
}

static void test_zero_error_gives_zero(void)
{
    int16_t t = 99;

    CHECK(calc(0.0f, 0.0f, &t));
    CHECK(t == 0);
}

static void test_sign_convention(void)
{
    int16_t t = 0;

    /* 车向右（顺时针）偏了 3°：当前航向 -3°，需要左转，输出为正 */
    CHECK(calc(0.0f, -3.0f, &t));
    CHECK(t == 3);

    /* 车向左（逆时针）偏了 3°：当前航向 +3°，需要右转，输出为负 */
    CHECK(calc(0.0f, 3.0f, &t));
    CHECK(t == -3);
}

static void test_rounding_creates_small_deadband(void)
{
    int16_t t = 99;

    /* 死区之外才有输出：1.4° 四舍五入成 1，1.6° 成 2 */
    CHECK(calc(0.0f, -1.4f, &t) && t == 1);
    CHECK(calc(0.0f,  1.4f, &t) && t == -1);
    CHECK(calc(0.0f, -1.6f, &t) && t == 2);
    CHECK(calc(0.0f,  1.6f, &t) && t == -2);
}

static void test_output_is_clamped(void)
{
    int16_t t = 0;

    CHECK(calc(0.0f, -10.0f, &t) && t == 5);
    CHECK(calc(0.0f,  10.0f, &t) && t == -5);
    CHECK(calc(0.0f, -14.0f, &t) && t == 5);
}

static void test_shortest_way_around(void)
{
    int16_t t = 0;

    /* 目标 179°，当前 -179°：只差 2°（要顺时针转），不是 358° */
    CHECK(calc(179.0f, -179.0f, &t) && t == -2);
    /* 反过来：目标 -179°，当前 179°：要逆时针转 2° */
    CHECK(calc(-179.0f, 179.0f, &t) && t == 2);
}

static void test_nonzero_target(void)
{
    int16_t t = 0;

    CHECK(calc(90.0f, 88.0f, &t) && t == 2);
    CHECK(calc(90.0f, 92.0f, &t) && t == -2);
}

static void test_symmetry_and_monotonic(void)
{
    int d;
    int16_t pos;
    int16_t neg;
    int16_t prev = -100;

    for(d = 0; d <= 14; d++)
    {
        CHECK(calc(0.0f, (float)d, &pos));
        CHECK(calc(0.0f, (float)(-d), &neg));
        CHECK(pos == -neg);
    }

    /* 当前航向从 +14° 一路降到 -14°（误差从 -14° 升到 +14°），输出不应该下降 */
    for(d = 14; d >= -14; d--)
    {
        CHECK(calc(0.0f, (float)d, &pos));
        CHECK(pos >= prev);
        prev = pos;
    }
}

static void test_abort_on_large_error(void)
{
    int16_t t = 99;

    CHECK(!calc(0.0f, -16.0f, &t));
    CHECK(t == 0);                       /* 失败时输出一定被清零 */

    t = 99;
    CHECK(!calc(0.0f, 16.0f, &t));
    CHECK(t == 0);

    t = 99;
    CHECK(!calc(179.0f, -179.0f + 0.0f + 20.0f, &t));   /* 跨 180° 后误差 200° 折成 160°，同样超限 */
    CHECK(t == 0);

    CHECK(calc(0.0f, -14.0f, &t));       /* 紧挨着阈值内侧仍然正常 */
}

static void test_rejects_bad_parameters(void)
{
    int16_t t = 99;
    Heading_Config_t bad;
    const float nan_v = NAN;
    const float inf_v = INFINITY;

    CHECK(!Heading_Calc(&cfg, 0.0f, 0.0f, NULL));
    CHECK(!Heading_Calc(NULL, 0.0f, 0.0f, &t));
    CHECK(t == 0);

    bad = cfg; bad.kp_rpm_per_rad = 0.0f;       t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.kp_rpm_per_rad = -1.0f;      t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.kp_rpm_per_rad = inf_v;      t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.kp_rpm_per_rad = nan_v;      t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.max_turn_rpm = 0;            t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.max_turn_rpm = -3;           t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.abort_rad = 0.0f;            t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.abort_rad = nan_v;           t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);

    t = 99; CHECK(!Heading_Calc(&cfg, nan_v, 0.0f, &t) && t == 0);
    t = 99; CHECK(!Heading_Calc(&cfg, 0.0f, nan_v, &t) && t == 0);
    t = 99; CHECK(!Heading_Calc(&cfg, inf_v, 0.0f, &t) && t == 0);
    t = 99; CHECK(!Heading_Calc(&cfg, 0.0f, -inf_v, &t) && t == 0);
    t = 99; CHECK(!Heading_Calc(&cfg, 1.0e30f, 0.0f, &t) && t == 0);     /* 巨大的有限值也要快速拒绝，不能在回绕循环里卡死 */
}

static void test_deadband(void)
{
    int16_t t = 99;
    float d;

    /* 死区 1°：里面全是 0，而且返回 true（不是故障） */
    for(d = 0.0f; d < 0.99f; d += 0.11f)
    {
        t = 99; CHECK(calc(0.0f, -d, &t) && t == 0);
        t = 99; CHECK(calc(0.0f,  d, &t) && t == 0);
    }

    /* 回归：模拟里车头在 0.48°~0.50° 之间来回，以前每 200 ms 在 0 和 ±1 之间切一次，现在一直是 0 */
    t = 99; CHECK(calc(0.0f, 0.48f, &t) && t == 0);
    t = 99; CHECK(calc(0.0f, 0.50f, &t) && t == 0);
    t = 99; CHECK(calc(0.0f, 0.52f, &t) && t == 0);

    /* 刚出死区就有输出 */
    t = 0; CHECK(calc(0.0f, -1.01f, &t) && t == 1);
    t = 0; CHECK(calc(0.0f,  1.01f, &t) && t == -1);
}

static void test_deadband_wraps_at_180(void)
{
    int16_t t = 99;

    /* 目标 179.5°、当前 -179.8°：真实误差只有 0.7°，在死区内；没有回绕的话会被看成 359° */
    CHECK(calc(179.5f, -179.8f, &t) && t == 0);
}

static void test_bad_deadband_config(void)
{
    int16_t t = 99;
    Heading_Config_t bad;

    bad = cfg; bad.deadband_rad = -0.01f;   t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.deadband_rad = NAN;      t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);
    bad = cfg; bad.deadband_rad = bad.abort_rad;        t = 99; CHECK(!Heading_Calc(&bad, 0.0f, 0.0f, &t) && t == 0);   /* 死区不能大于等于放弃阈值 */
    bad = cfg; bad.deadband_rad = 0.0f;     t = 99; CHECK(Heading_Calc(&bad, 0.0f, DEG(-0.6f), &t) && t == 1);        /* 0 表示没有死区 */
    (void)t;
}

void run_heading_tests(void)
{
    RUN_TEST(test_zero_error_gives_zero);
    RUN_TEST(test_sign_convention);
    RUN_TEST(test_rounding_creates_small_deadband);
    RUN_TEST(test_output_is_clamped);
    RUN_TEST(test_shortest_way_around);
    RUN_TEST(test_nonzero_target);
    RUN_TEST(test_symmetry_and_monotonic);
    RUN_TEST(test_abort_on_large_error);
    RUN_TEST(test_rejects_bad_parameters);
    RUN_TEST(test_deadband);
    RUN_TEST(test_deadband_wraps_at_180);
    RUN_TEST(test_bad_deadband_config);
}