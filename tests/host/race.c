/* Deterministic sensor replay. The production motion/track/mission code runs at
 * 1 ms with real PWM commands, synthetic line events, odometry and yaw. */
#include "mission.h"
#include "mission_config.h"
#include "encoder.h"
#include "motor.h"
#include "mpu6050.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>

enum scenario { NORMAL, BAD_INIT, OFFLINE, STALL, NO_MARK, STUCK_TURN,
                NO_REJOIN, NO_EXIT, WRONG_ARC, LOST, MOVING_FINISH, NO_CROSS, LEFT_DEAD, RIGHT_REVERSED };
static enum scenario scenario;
static uint32_t tick, last_good;
static int sensors, led_value, left, right;
static float yaw, rate, speed, total;

uint32_t HAL_GetTick(void) { return tick; }
int HAL_GPIO_ReadPin(int port, int pin) { assert(port == GPIOD); return !!(pin & sensors); }
void HAL_GPIO_WritePin(int port, int pin, int value)
{
    assert(port == GPIOA && pin == GPIO_PIN_12);
    led_value = value;
}

void Mission_UartSend(const char *str, int n, size_t size)
{
    (void)n; (void)size;
    if (getenv("TRACE")) fputs(str, stderr);
}
void LeftMotor(int16_t pwm) { left = pwm; }
void RightMotor(int16_t pwm) { right = pwm; }
void LeftMotor_Back(int16_t pwm) { left = -pwm; }
void RightMotor_Back(int16_t pwm) { right = -pwm; }
void Motor_Stop(void) { left = right = 0; }

void Encoder_Init(void) { total = speed = 0; }
void Encoder_Update(void) {}
float Encoder_GetDistanceCm(void) { return total; }
float Encoder_GetLeftSpeedCms(void) { return scenario == LEFT_DEAD ? 0 : speed; }
float Encoder_GetRightSpeedCms(void) { return scenario == RIGHT_REVERSED ? -speed : speed; }

HAL_StatusTypeDef MPU6050_Init(void) { return HAL_OK; }
HAL_StatusTypeDef MPU6050_CalibrateGyroZ(uint16_t n, uint16_t ms)
{
    assert(n && ms);
    return scenario == BAD_INIT ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef MPU6050_Update(void)
{
    if (scenario == OFFLINE && Mission_GetState() == MISSION_T1_TO_MARK1) return HAL_ERROR;
    last_good = tick;
    return HAL_OK;
}
uint8_t MPU6050_IsOnline(uint32_t ms) { return tick - last_good <= ms; }
void MPU6050_ResetYaw(float value) { yaw = value; }
float MPU6050_GetYaw(void) { return yaw; }
void MPU6050_GetData(MPU6050_Data_t *out) { out->gz_dps = rate; }
float MPU6050_AngleDiff(float target, float current)
{
    float delta = target - current;
    while (delta >= 180) delta -= 360;
    while (delta < -180) delta += 360;
    return delta;
}

static void check_heading(float expected)
{
    assert(fabsf(MPU6050_AngleDiff(expected, yaw)) <= 5.1f);
}

static int bar(float d, float center)
{
    return d >= center && d < center + 0.85f;
}

/* Geometry oracle is independent of firmware route tables. */
static void run(enum scenario which, Mission_Fault_t expected)
{
    scenario = which;
    tick = UINT32_MAX - 1600U;
    yaw = rate = speed = 0;
    Mission_Init();
    uint8_t a,b,c;
    Mission_GetDigits(&a,&b,&c);
    assert(a*100 + b*10 + c == CHAOX_ROUTE);
    assert(Mission_GetExitNode() == 15-c);
    int upper = a == 2 ? 1 : -1;
    int pent = b == 4 ? 1 : -1;
    int ring = c % 2 ? -1 : 1;
    int side = MISSION_RETURN_SIDE == 2 ? 1 : -1;
    float diag = -ring * (c < 8 ? 45 : 135);
    float start = 0, y0 = 0;
    int edges = 0, marks = 0, diagonal = 0, returns = 0;
    Mission_State_t previous = MISSION_FAULT;
    uint32_t since = tick;
    for (int i=0; i<180000; ++i)
    {
        Mission_State_t st = Mission_GetState();
        if (st == MISSION_FAULT || st == MISSION_FINISH) break;
        if (st != previous)
        {
            if (previous == MISSION_T1_RECOG_D1 || previous == MISSION_T2_RECOG_D2 ||
                previous == MISSION_T3_RECOG_D3)
            {
                assert(tick - since >= MISSION_NO_VISION_PAUSE_MS);
                marks++;
            }
            if (previous == MISSION_T3_RING_ARC)
                assert(fabsf(total-start-(c<8 ? 39.3f : 117.8f)) < 1);
            if (previous == MISSION_T5_RETURN_ARC)
                assert(fabsf(total-start-(c<8 ? 117.8f : 39.3f)) < 1);
            if (previous == MISSION_T4_CROSS_O_DASHED)
                assert(total-start > 89 && total-start < 92);
            previous = st;
            since = tick;
            start = total;
            y0 = yaw;
            switch (st)
            {
            case MISSION_T1_CROSS_GAP: check_heading(45*upper); break;
            case MISSION_T2_BRANCH_OUT: check_heading(90*pent); break;
            case MISSION_T2_PENT_EDGE:
                check_heading(pent * (36 + 72*edges));
                edges++;
                break;
            case MISSION_T2_BRANCH_BACK: check_heading(-90*pent); break;
            case MISSION_T3_RING_ARC: check_heading(90*ring); break;
            case MISSION_T4_CROSS_O_DASHED: check_heading(diag); diagonal++; break;
            case MISSION_T5_RETURN_ARC: check_heading(diag - ring * 90); returns++; break;
            case MISSION_T5_MAIN_TO_CROSS: check_heading(180); break;
            case MISSION_RETURN_R30: check_heading(90*side); break;
            case MISSION_T5_CROSS_GAP_BACK: check_heading(-135*side); break;
            case MISSION_T5_TO_START: check_heading(180); break;
            default: break;
            }
        }
        float d = total - start;
        int cross = 0, blank = 0, turning = 0;
        float cms = 17;
        switch (st)
        {
        case MISSION_INIT_CALIB: case MISSION_T1_RECOG_D1: case MISSION_T2_RECOG_D2:
        case MISSION_T3_RECOG_D3: case MISSION_STOPPING:
            assert(left == 0 && right == 0);
            cms = 0;
            break;
        case MISSION_T1_TO_MARK1:
            cross = bar(d,8) || (which != NO_MARK && bar(d,45));
            blank = which == LOST;
            break;
        case MISSION_T1_TO_GAP_END: blank = d >= 15; break;
        case MISSION_T1_CROSS_GAP: case MISSION_T5_CROSS_GAP_BACK:
            blank = (d < 35.5f && !bar(d,10)) || which == NO_REJOIN; cms = 14; break;
        case MISSION_T1_ARC_TO_MAIN:
            if (d>40) yaw = -upper * (d-40)*90/47.12f;
            cross = bar(d,77.6f); cms = 12; break;
        case MISSION_T2_TO_MARK2: cross = bar(d,33.7f); break;
        case MISSION_T2_TO_CROSS: cross = bar(d,35); break;
        case MISSION_T2_BRANCH_OUT: case MISSION_T2_BRANCH_BACK: cross = bar(d,15.5f); break;
        case MISSION_T2_PENT_EDGE: blank = d >= 30.5f; break;
        case MISSION_T3_TO_MARK3: cross = bar(d,60.5f); break;
        case MISSION_T3_TO_RING_ENTRY: cross = bar(d,20); break;
        case MISSION_T3_RING_ARC: case MISSION_T5_RETURN_ARC:
            yaw = y0 - ring*d*1.145916f*(which==WRONG_ARC ? -1 : 1);
            cross = bar(d,30); cms = 11.5f; break;
        case MISSION_T4_CROSS_O_DASHED:
            cross = bar(d,40.5f) || (which != NO_EXIT && bar(d,90.5f));
            blank = ((int)d % 10) < 5;
            cms = 10.5f;
            assert(left >= 0 && right >= 0);
            break;
        case MISSION_T5_MAIN_TO_CROSS:
            cross = bar(d,10.5f) || (which != NO_CROSS && bar(d,80.5f)); break;
        case MISSION_T5_PASS_CROSS: cross = d < 0.8f; break;
        case MISSION_T5_TO_RETURN_GAP: cross = bar(d,19) || bar(d,62.2f); break;
        case MISSION_RETURN_R30: yaw = y0 + side*d*90/47.12f; cms = 12; break;
        case MISSION_RETURN_STRAIGHT: blank = d >= 30.5f; break;
        case MISSION_T5_TO_START: cross = bar(d,5.5f); blank = d >= 50.5f; break;
        case MISSION_T1_GAP_ALIGN: case MISSION_T1_GAP_REJOIN_ADVANCE:
        case MISSION_T2_CROSS_ALIGN: case MISSION_T2_BACK_ALIGN:
        case MISSION_ALIGN_NODE: cms = 14; break;
        default: turning = 1; cms = 0; break;
        }
        sensors = cross ? 31 : blank ? 0 : GPIO_PIN_1;
        rate = 0;
        if (turning && which != STUCK_TURN)
        {
            rate = right > left ? 115 : left > right ? -115 : 0;
            yaw += rate/1000;
        }
        speed = (left + right > 0 && which != STALL) ? cms : 0;
        if (which == MOVING_FINISH && st == MISSION_STOPPING) speed = 3;
        total += speed / 1000;
        tick++;
        Mission_Step();
        Mission_Step(); /* same millisecond must not count twice */
    }
    if (Mission_GetFault() != expected)
        fprintf(stderr,"scenario=%d state=%d failed_at=%d err=%d dist=%.1f yaw=%.1f\n",
                which,Mission_GetState(),Mission_GetFaultState(),Mission_GetFault(),total,yaw);
    assert(Mission_GetFault() == expected);
    assert(Mission_GetState() == (expected ? MISSION_FAULT : MISSION_FINISH));
    assert(left == 0 && right == 0);
    if (!expected)
    {
        assert(marks == 3 && edges == 5 && diagonal == 1 && returns == 1);
        assert(led_value == 1);
        tick += MISSION_LED_FINISH_PERIOD_MS;
        Mission_Step();
        assert(led_value == 0);
    }
    tick += 5000;
    Mission_Step();
    assert(Mission_GetState() == (expected ? MISSION_FAULT : MISSION_FINISH));
    assert(!left && !right);
}

int main(void)
{
    run(NORMAL, MISSION_OK);
    run(BAD_INIT, MISSION_ERR_IMU);
    run(OFFLINE, MISSION_ERR_IMU);
    run(STALL, MISSION_ERR_STALL);
    run(LEFT_DEAD, MISSION_ERR_STALL);
    run(RIGHT_REVERSED, MISSION_ERR_STALL);
    run(NO_MARK, MISSION_ERR_NODE);
    run(STUCK_TURN, MISSION_ERR_TURN);
    run(NO_REJOIN, MISSION_ERR_LINE);
    run(NO_EXIT, MISSION_ERR_NODE);
    run(WRONG_ARC, MISSION_ERR_NODE);
    run(LOST, MISSION_ERR_LINE);
    run(MOVING_FINISH, MISSION_ERR_TIMEOUT);
    run(NO_CROSS, MISSION_ERR_NODE);
    printf("PASS route=%d return=%u\n", CHAOX_ROUTE, (unsigned)MISSION_RETURN_SIDE);
    return 0;
}
