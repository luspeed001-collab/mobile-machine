/* Remote control of the whole vehicle on CAN1: four 2LD2-CAN steering axes
 * (nodes 1..4) and two ZLAC8015D wheel drives (nodes 5 and 6).
 * The steering sequence (NMT start, host heartbeat consumer, PP relative moves
 * with 4F -> 5F) and the wheel sequence (06, velocity mode, synchronous
 * targets, 07, 0F) are the ones that ran on the vehicle in the separate
 * steering and wheel firmwares.
 * Host supervision is not a safety function; keep the physical stop reachable.
 */
#include "bsp_CAN.h"
#include "rc_vehicle.h"
#include "car_model.h"
#include "steer_calibration.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* Immutable vehicle steering envelope relative to the saved straight-ahead
 * zero.  Configuration may request a smaller working range, never a larger
 * one.  With the actual 50:1 gearbox, 125000 drive units are 90 degrees at
 * the wheel. */
#define STEER_SOFT_LIMIT_UNITS 125000

FDCAN_HandleTypeDef hFDCan;
volatile ProbeStatus g_probe;
volatile RcInput g_rc;
/* Steering gearbox is 50:1 and its output drives the steering shaft 1:1:
 * 10000 units = one motor turn, so 1388.889 units = one degree at the wheel.
 * Default: +/-90 degrees, 360 degrees/s profile speed and 540 degrees/s2
 * profile acceleration at the wheel.
 * The stick turns and the angle stays when the stick is released.
 * All four nodes are inverted: with the drives' positive direction the wheels
 * turned left for a right stick on the vehicle. All four were seen to reach
 * their end sensors while moving in the drive's positive direction.
 * Centre finding is on for all four; the run towards the sensor stays at 10
 * degrees/s, because the sensor was read only every 32 ms on the vehicle, and
 * gives up after 240 degrees. The offsets run from the point
 * where the sensor releases (read at rest) to straight ahead and are the
 * operator's figures, confirmed on the vehicle: 135, 45, 135 and 45 degrees
 * for nodes 1..4. No axis may go further than 168 degrees from its sensor:
 * at 175 degrees the left rear wheel motor fouled the chassis, and the
 * operator found it just clear at 171.1 degrees.
 * Turning on the spot steers the wheels 45 degrees into an X first and then
 * runs them at no more than 300 rpm.
 * The wheel drives are commanded at most 300 rpm: the operator states that the
 * supplier confirms the motor speed and the vehicle is approved to spin at
 * that wheel speed; 298 rpm was read back with the wheels off the ground.
 * The wheels speed up by 50 rpm/s.  A released drive stick or stop request
 * brakes at 600 rpm/s, giving a controlled half-second stop from 300 rpm
 * without using the drive's near-instant emergency quick stop.
 * Steering is car-like (car_model.h): the steering stick sets the curvature of
 * the path instead of one angle for all four wheels, and while a wheel steers
 * its wheel drive rolls it round the steering axis. */
volatile SteerConfig g_steer_cfg = {STEER_SOFT_LIMIT_UNITS, 750000U, 0x0FU, 0x0FU, 1U, 0x0FU,
                                    0x0FU, 13889U, 333333, {187500, 62500, 187500, 62500},
                                    1U, 300, 233333, 62500, 300, 1875000U, 150, 600, 1U, 1000};
volatile SteerStatus g_steer;
volatile SwdJog3Mailbox g_swd_jog3;
volatile AbsOriginMailbox g_abs_origin;
volatile SteerAxis g_axis[STEER_AXES];
volatile HubStatus g_hub;

#define FIRMWARE_VERSION 55U

typedef struct {
    uint32_t active, commit, node, step, wait_until, selected_only;
} AbsOriginControl;
static AbsOriginControl abs_origin;
#define UNITS_PER_DEGREE 1388.889f /* at the wheel, with the actual 50:1 gearbox */
#define CAR_STEP_UNITS 417         /* 0.3 degrees: a stick that trembles does not start moves */
#define CRAB_ANGLE_STEP_UNITS 2778 /* 2 degrees: reject diagonal stick-angle jitter */
#define CRAB_SIDE_SNAP 450         /* outer 10% of lateral travel may snap to pure sideways */
#define CRAB_CROSSTALK_MAX 150     /* measured CH3 cross-coupling was at most about 114 */
#define CRAB_TARGET_STABLE_MS 60U  /* reject transient angles while crossing the stick gate */
/* Wheel speed that goes with steering: the wheel stands CAR_WHEEL_OFFSET_M
 * beside its steering axis, so one degree/s of steering is
 * offset / radius / 6 = 0.0961 rpm; per steering unit/s that is 0.0346
 * thousandths of an rpm. */
#define STEER_ROLL_NUM 692
#define STEER_ROLL_DEN 10000
#define HOME_RETREAT_UNITS 1389    /* 1 degree per move away from the sensor */
#define HOME_BACKOFF_UNITS 55556   /* 40 degrees: furthest retreat waiting for the sensor to clear */
#define HOME_NEAR_UNITS 694        /* 0.5 degrees per move back towards the sensor */
#define HOME_CREEP_UNITS 139       /* 0.1 degrees per step off the sensor */
#define HOME_SLACK_UNITS 6944      /* 5 degrees: furthest stepping off the sensor */
#define HOME_UNREAD_UNITS 1042     /* 0.75 degrees: furthest run towards the sensor without reading it */
#define HOME_START_MS 120U         /* from rest even the fastest allowed run covers less than that in this time */
#define HOST_CONSUMER 0x007F01F4UL /* host node 127, 500 ms */
#define ENABLE_JUMP_COUNTS 728     /* 2 degrees at the motor */
#define RANGE_SLACK_COUNTS 4551    /* 0.25 degrees at the wheel allowed beyond the range */
#define END_MARGIN_UNITS 4167      /* 3 degrees at the wheel, kept clear of an end sensor: on the
                                    * ground one was met with only half a degree */
#define REACH_COUNTS 182           /* 0.5 degrees at the motor */
/* 0.1 degrees at the wheel: on the ground the right front axis did not come
 * within REACH_COUNTS of a target for over three seconds and the firmware
 * locked (version 17). In service, standing this close counts as arrived. */
#define RUN_REACH_COUNTS 1820
#define SETTLED_SPEED 400U         /* +/-166 units/s was read from a holding axis */
#define SPEED_LIMIT 750000U        /* units/s: 540 degrees/s at the wheel */
#define ACCEL_LIMIT 1875000U       /* units/s2: 1350 degrees/s2 at the wheel */
#define X_TOLERANCE_UNITS 417      /* 0.3 degrees: how exactly a wheel must stand in the X or straight */
#define STEER_DEADBAND 130         /* the steering stick was seen resting 60 to 105 off centre */
#define STEER_LEFT_TRAVEL 460      /* measured CH1: centre 1500, full left about 1040 */
#define STEER_RIGHT_TRAVEL 350     /* measured CH1: centre 1500, full right about 1850 */
#define HUB_STICK_DEADBAND 70      /* CH6 was seen resting about 54 off centre on the vehicle */
#define HUB_CYCLE_MS 40U
#define HUB_REPLY_MS 20U
#define HUB_STILL 20               /* 2 rpm */
#define HUB_COMMAND_MAX_RPM 300
#define HUB_MAX_RPM 400

enum { G_WAIT_SAFE, G_WAIT_ARM, G_PREP, G_HOME, G_RUN, G_STOP, G_LOCK };
enum { E_RC = 1, E_CONFIG, E_CAN, E_TIMEOUT, E_SDO, E_NO_AXIS, E_PREP_TIMEOUT,
       E_DRIVE_FAULT, E_NOT_ENABLED, E_LIMIT, E_ENVELOPE, E_SPEED, E_HANDSHAKE,
       E_MOVE_TIMEOUT, E_FOLLOWING, E_REBOOT, E_STOP, E_ENABLE, E_HOME, E_HUB };
enum { H_NONE, H_BACKOFF, H_SEEK, H_HALT, H_NEAR, H_CREEP, H_RETURN };
enum { Q_STATUS, Q_POSITION, Q_VELOCITY, Q_INPUTS };
enum { HUB_OFF, HUB_WAIT, HUB_PREP, HUB_ENABLE, HUB_RUN, HUB_STOP, HUB_OUT, HUB_LOCK };
enum { HE_TIMEOUT = 1, HE_SDO, HE_VALUE, HE_SPEED, HE_STOP, HE_STEER };
enum { SP_OFF, SP_ALIGN, SP_SPIN, SP_STOP, SP_RETURN };
enum { AX_OFF, AX_PREP, AX_RUN, AX_STOP, AX_EXCLUDED };
enum { X_TIMEOUT = 1, X_SDO, X_MODE, X_CONSUMER, X_ENABLED, X_NMT, X_FAULT,
       X_LIMIT, X_PARAMETER, X_READBACK, X_ORIGIN, X_END };
enum { P_MODE, P_CONSUMER, P_STATUS0, P_FAULT0, P_DISABLE, P_DISABLED,
       P_NODE0, P_NMT, P_NODE, P_STATUS1, P_FAULT1, P_RESET80, P_RESET0,
       P_STATUS2, P_FAULT2, P_INPUTS, P_CHECK, P_SET, P_ANCHOR, P_CW6, P_ST21,
       P_CW7, P_ST23, P_CW4F, P_ST27, P_MODE_DISPLAY, P_INPUTS2, P_BASE };
enum { T_QUICK, T_SETTLE, T_OFF, T_OFF_CHECK, T_CONSUMER, T_CONSUMER_CHECK };
enum { M_IDLE, M_TARGET, M_START, M_ACK, M_CLEAR, M_MOVING };
enum { LC_READ_BEFORE, LC_RESET80, LC_RESET0, LC_READ_AFTER, LC_REMOVE_CONSUMER };

typedef struct { uint32_t id, length, remote; uint8_t data[8]; } Frame;
typedef struct { uint16_t index; uint8_t sub, width; uint32_t value; } Item;
typedef struct {
    uint32_t last_tx, step_at, query_at, item, readback;
    uint32_t enabled_sent, consumer_set, seen, nmt_valid;
    uint32_t move, move_at, move_timeout, monitor, settled, position_ms;
    uint32_t origin_valid, end_known, assume_end, near;
    uint32_t home, homed, speed, quick, envelope, sampled, asked, input_ms, input_limit;
    int32_t origin, anchor, delta, goal, expected, end_dir, end_units, last_dir, start_units;
    int32_t home_goal, home_from, home_top, far_units;
} AxisCtl;
typedef struct { uint16_t index; uint8_t sub, width, write; uint32_t value, mask, expected; } HubOp;

static void begin_stop(uint32_t now);
static void lock_clear_reply(uint32_t a, uint32_t ok, uint32_t value, uint32_t now);
static int lock_clear_next(uint32_t now, Frame *f);
static int32_t stick(uint16_t input);
static int32_t hub_stick(uint16_t input);

/* Electronic gear must match the bench axis: 131072 counts and 10000 units per turn.
 * 2008 (Pr0.08) must stay 0 so that 6092 defines the unit. Width 0 accepts any size. */
static const Item checks[] = {
    {0x2008, 0, 0, 0}, {0x608F, 1, 4, 131072}, {0x608F, 2, 4, 1},
    {0x6091, 1, 4, 1}, {0x6091, 2, 4, 1}, {0x6092, 1, 4, 10000},
    {0x6092, 2, 4, 1}, {0x100C, 0, 2, 0}, {0x100D, 0, 1, 0}
};
#define N_CHECKS (sizeof(checks) / sizeof(checks[0]))
#define N_SETTINGS 9U

static const SteerAxis zero_axis = {0};
static AxisCtl ctl[STEER_AXES];
static struct {
    uint32_t active, axis, sent_at, write, width, stale, diag;
    uint16_t index;
    uint8_t sub;
} sdo;
static uint8_t rc_frame[32];
static uint32_t rc_pos, rc_last_byte;
static uint32_t safe_since, safe_started, prep_at, stop_at, last_hb, demand_at, run_accept_at;
static uint32_t stop_queue, rr, busy, busy_since, diag_at, diag_axis, diag_step;
static uint32_t home_at, home_limit, home_stale, spin_dirty, spin_at, permit_seen, rc_age;
static struct {
    uint32_t primed, request, active, node, step;
} lock_clear;
static struct {
    uint32_t node, risk, phase, watch, cycle_at, stop_at, moving, mask, expected, idle, idle_at, ramp_at;
    uint32_t recover;
    uint32_t seen[HUB_NODES], target[HUB_NODES], retry[HUB_NODES], quiet[HUB_NODES];
    uint32_t speed_ms[HUB_NODES][2];
    uint16_t drive, turn;
} hub;
static int32_t range_counts, step_min, demand_milli, push_dir;
static int32_t hub_left_milli, hub_right_milli; /* commanded wheel speeds, thousandths of an rpm */
static int32_t crab_speed; /* signed right-stick vector magnitude, -500..500 */
static int32_t crab_candidate;
static uint32_t crab_candidate_at;
/* Car model, per steering node: the angle wanted in drive units, the share of
 * the speed in thousandths, and the speed that goes with steering in
 * thousandths of an rpm (wheel forwards positive). */
static int32_t car_units[STEER_AXES], car_share[STEER_AXES], car_roll[STEER_AXES];
static float car_left, car_right; /* tightest curvature each way that the steering limits allow */
static uint32_t car_at;
static struct {
    int32_t request, target_units;
    uint32_t active, stop, last_command, remote;
} jog3;

#define JOG_STEP_UNITS 1389       /* one degree at the wheel */
#define JOG_SPEED_UNITS 6944U     /* five wheel degrees/s */
#define JOG_TIMEOUT_MS 10000U
#define JOG_REMOTE_RANGE_UNITS STEER_SOFT_LIMIT_UNITS /* maintenance is also bounded to +/-90 degrees */

static void check(HAL_StatusTypeDef result, uint32_t step)
{
    if (result != HAL_OK) {
        g_probe.init_error = step;
        while (1) {}
    }
}

void MX_CAN_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    FDCAN_FilterTypeDef filter = {0};
    PLL1_ClocksTypeDef pll1 = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOI_CLK_ENABLE();
    __HAL_RCC_FDCAN_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_Init(GPIOI, &gpio);
    if (__HAL_RCC_GET_FDCAN_SOURCE() != RCC_FDCANCLKSOURCE_PLL ||
        (RCC->CR & RCC_CR_PLL1RDY) == 0 ||
        (RCC->PLLCFGR & RCC_PLLCFGR_DIVQ1EN) == 0) {
        g_probe.init_error = 7;
        while (1) {}
    }
    HAL_RCCEx_GetPLL1ClockFreq(&pll1);
    g_probe.can_clock_hz = pll1.PLL1_Q_Frequency;
    if (g_probe.can_clock_hz != 40000000U) {
        g_probe.init_error = 2;
        while (1) {}
    }
    hFDCan.Instance = FDCAN1;
    hFDCan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hFDCan.Init.Mode = FDCAN_MODE_NORMAL;
    /* The steering drives send their own heartbeats, so a frame can lose
     * arbitration or be disturbed; the controller repeats the same frame and
     * Probe_Poll cancels it after 20 ms. */
    hFDCan.Init.AutoRetransmission = ENABLE;
    hFDCan.Init.NominalPrescaler = 4;
    hFDCan.Init.NominalSyncJumpWidth = 1;
    hFDCan.Init.NominalTimeSeg1 = 15;
    hFDCan.Init.NominalTimeSeg2 = 4;
    hFDCan.Init.DataPrescaler = 1;
    hFDCan.Init.DataSyncJumpWidth = 1;
    hFDCan.Init.DataTimeSeg1 = 1;
    hFDCan.Init.DataTimeSeg2 = 1;
    hFDCan.Init.StdFiltersNbr = 2;
    hFDCan.Init.RxFifo0ElmtsNbr = 8;
    hFDCan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    hFDCan.Init.TxFifoQueueElmtsNbr = 1;
    hFDCan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    hFDCan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
    check(HAL_FDCAN_Init(&hFDCan), 3);
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterIndex = 0;
    filter.FilterID1 = 0x581;
    filter.FilterID2 = 0x586;
    check(HAL_FDCAN_ConfigFilter(&hFDCan, &filter), 4);
    filter.FilterIndex = 1;
    filter.FilterID1 = 0x701;
    filter.FilterID2 = 0x704;
    check(HAL_FDCAN_ConfigFilter(&hFDCan, &filter), 4);
    check(HAL_FDCAN_ConfigGlobalFilter(&hFDCan, FDCAN_REJECT,
          FDCAN_REJECT, ENABLE, ENABLE), 5);
    check(HAL_FDCAN_Start(&hFDCan), 6);
    g_probe.bitrate = 500000;
}

void RC_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    UART_HandleTypeDef uart = {0};
    memset(&abs_origin, 0, sizeof(abs_origin));
    memset((void *)&g_abs_origin, 0, sizeof(g_abs_origin));
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);
    uart.Instance = USART2;
    uart.Init.BaudRate = 115200;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_RX;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    uart.Init.Prescaler = UART_PRESCALER_DIV1;
    check(HAL_UART_Init(&uart), 8);
    USART2->CR1 |= USART_CR1_RXNEIE;
    USART2->CR3 |= USART_CR3_EIE;
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

uint32_t RC_CalibrationCapture(int32_t zero[STEER_AXES])
{
    uint32_t a, now = HAL_GetTick();
    if (g_steer.state != G_WAIT_ARM || g_rc.permit >= 1800U) return 1U;
    for (a = 0; a < STEER_AXES; ++a) {
        if (g_axis[a].phase != AX_OFF || !ctl[a].seen) return 3U;
        /* The idle diagnostic round-robin also reads status, faults and inputs
         * for six nodes; one steering position is refreshed about every 1.2 s. */
        if (now - ctl[a].position_ms > 2000U) return 2U;
    }
    for (a = 0; a < STEER_AXES; ++a) zero[a] = g_axis[a].position;
    return 0U;
}

uint32_t RC_Jog3(int32_t step)
{
    uint32_t now = HAL_GetTick();
    if (step == 0) {
        if (jog3.remote && !jog3.active) {
            jog3.remote = 0U;
            return 0U;
        }
        if (!jog3.active) return 1U;
        jog3.stop = 1U;
        return 0U;
    }
    if (step != -1 && step != 1) return 2U;
    if (!g_rc.frames || now - g_rc.last_frame_ms >= 100U || g_rc.permit > 1200U ||
        stick(g_rc.steer) != 0 || hub_stick(g_rc.drive) != 0 || hub_stick(g_rc.turn) != 0)
        return 3U;
    if (!jog3.active) {
        if (g_steer.state != G_WAIT_ARM) return 4U;
        jog3.request = step;
        jog3.last_command = now;
        return 0U;
    }
    if (g_steer.state != G_RUN || g_axis[2].phase != AX_RUN || ctl[2].move != M_IDLE)
        return 5U;
    if ((step > 0 && jog3.target_units > STEER_SOFT_LIMIT_UNITS - JOG_STEP_UNITS) ||
        (step < 0 && jog3.target_units < -STEER_SOFT_LIMIT_UNITS + JOG_STEP_UNITS)) return 6U;
    jog3.target_units += step * JOG_STEP_UNITS;
    jog3.last_command = now;
    return 0U;
}

uint32_t RC_Jog3Active(void) { return jog3.active; }

uint32_t RC_Jog3RemoteEnable(void)
{
    uint32_t now = HAL_GetTick();
    if (!g_rc.frames || now - g_rc.last_frame_ms >= 100U || g_rc.permit > 1200U ||
        stick(g_rc.steer) != 0 || hub_stick(g_rc.drive) != 0 || hub_stick(g_rc.turn) != 0)
        return 3U;
    if (g_steer.state != G_WAIT_ARM || jog3.active) return 4U;
    jog3.remote = 1U;
    jog3.stop = 0U;
    jog3.target_units = 0;
    return 0U;
}

#define SWD_JOG3_KEY 0x4A334D42U

void RC_SwdJog3Poll(void)
{
    uint32_t sequence = g_swd_jog3.request_sequence;
    int32_t command;
    uint32_t result;

    if (sequence == g_swd_jog3.ack_sequence) return;
    command = g_swd_jog3.command;
    if (g_swd_jog3.key != (SWD_JOG3_KEY ^ sequence ^ (uint32_t)command) ||
        (command != -1 && command != 0 && command != 1 && command != 2 && command != 3))
        result = 0xE1U;
    else if (command == 2) {
        int32_t zero[STEER_AXES];
        result = RC_CalibrationCapture(zero);
        if (result == 0U && SteerCalibration_Save(zero) != HAL_OK) result = 0xE2U;
    } else if (command == 3)
        result = RC_Jog3RemoteEnable();
    else
        result = RC_Jog3(command);

    g_swd_jog3.result = result;
    g_swd_jog3.position = g_axis[2].position;
    g_swd_jog3.active = RC_Jog3Active();
    g_swd_jog3.state = g_steer.state;
    /* Acknowledge last so the debugger never observes an old result as new. */
    __DMB();
    g_swd_jog3.ack_sequence = sequence;
}

#define ABS_ORIGIN_KEY 0x4142534FU /* "ABSO" */

void RC_AbsOriginPoll(void)
{
    uint32_t sequence = g_abs_origin.request_sequence;
    uint32_t command;
    if (sequence == g_abs_origin.ack_sequence) return;
    command = g_abs_origin.command;
    if (g_abs_origin.key != (ABS_ORIGIN_KEY ^ sequence ^ command) ||
        (command < 1U || command > 6U))
        g_abs_origin.result = 0xE1U;
    else if (abs_origin.active)
        g_abs_origin.result = 0xE2U;
    else if (g_steer.state != G_WAIT_ARM || !g_rc.frames ||
             HAL_GetTick() - g_rc.last_frame_ms >= 100U || g_rc.permit > 1200U ||
             stick(g_rc.steer) != 0 || hub_stick(g_rc.drive) != 0 || hub_stick(g_rc.turn) != 0)
        g_abs_origin.result = 0xE3U;
    else {
        memset((void *)g_abs_origin.mode, 0,
               sizeof(g_abs_origin) - offsetof(AbsOriginMailbox, mode));
        abs_origin.active = 1U;
        abs_origin.commit = command != 1U;
        abs_origin.selected_only = command >= 3U;
        abs_origin.node = command >= 3U ? command - 3U : 0U;
        abs_origin.step = 0U;
        abs_origin.wait_until = 0U;
        g_abs_origin.result = 0U;
        g_abs_origin.active = 1U;
        g_abs_origin.node = abs_origin.node + 1U;
        g_abs_origin.step = 0U;
    }
    __DMB();
    g_abs_origin.ack_sequence = sequence;
}

void RC_FeedByte(uint8_t byte, uint32_t now)
{
    uint16_t sum = 0xFFFFU, got, steer, drive, turn, permit;
    uint32_t i;
    if (now - rc_last_byte > 3U) rc_pos = 0;
    rc_last_byte = now;
    if (rc_pos == 0U && byte != 0x20U) return;
    if (rc_pos == 1U && byte != 0x40U) {
        rc_pos = byte == 0x20U ? 1U : 0U;
        return;
    }
    rc_frame[rc_pos++] = byte;
    if (rc_pos != 32U) return;
    rc_pos = 0;
    for (i = 0; i < 30U; i++) sum = (uint16_t)(sum - rc_frame[i]);
    got = (uint16_t)(rc_frame[30] | ((uint16_t)rc_frame[31] << 8));
    steer = (uint16_t)(rc_frame[2] | ((uint16_t)rc_frame[3] << 8));
    drive = (uint16_t)(rc_frame[6] | ((uint16_t)rc_frame[7] << 8));
    turn = (uint16_t)(rc_frame[8] | ((uint16_t)rc_frame[9] << 8));
    permit = (uint16_t)(rc_frame[10] | ((uint16_t)rc_frame[11] << 8));
    if (sum != got || steer < 900U || steer > 2100U || drive < 900U || drive > 2100U ||
        turn < 900U || turn > 2100U || permit < 900U || permit > 2100U) {
        g_rc.invalid_frames++;
        g_rc.valid = 0;
        return;
    }
    g_rc.steer = steer;
    g_rc.drive = drive;
    g_rc.turn = turn;
    g_rc.permit = permit;
    g_rc.knob = (uint16_t)(rc_frame[12] | ((uint16_t)rc_frame[13] << 8));
    g_rc.last_frame_ms = now;
    g_rc.frames++;
    g_rc.valid = 1;
}

void USART2_IRQHandler(void)
{
    uint32_t isr = USART2->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        g_rc.uart_errors++;
        g_rc.valid = 0;
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
        rc_pos = 0;
        if (isr & USART_ISR_RXNE) (void)USART2->RDR;
        return;
    }
    if (isr & USART_ISR_RXNE) RC_FeedByte((uint8_t)USART2->RDR, HAL_GetTick());
}

/* Steering stick: nothing inside the dead band, then from zero at its edge up
 * to the full 500 at the end of the travel. */
static int32_t stick(uint16_t input)
{
    int32_t value = (int32_t)input - 1500;
    if (value > -STEER_DEADBAND && value < STEER_DEADBAND) return 0;
    /* The installed transmitter is asymmetric (about 1040 left and 1850
     * right). Normalize each half independently so both physical endpoints
     * command the same steering angle and crab speed. */
    if (value > 0) {
        if (value >= STEER_RIGHT_TRAVEL) return 500;
        return (value - STEER_DEADBAND) * 500 / (STEER_RIGHT_TRAVEL - STEER_DEADBAND);
    }
    if (value <= -STEER_LEFT_TRAVEL) return -500;
    return (value + STEER_DEADBAND) * 500 / (STEER_LEFT_TRAVEL - STEER_DEADBAND);
}

static uint32_t magnitude(int32_t value)
{
    return value < 0 ? 0U - (uint32_t)value : (uint32_t)value;
}

static int32_t to_counts(int32_t units)
{
    return (int32_t)(((long long)units * 8192) / 625);
}

static int32_t to_units(int32_t counts)
{
    long long scaled = (long long)counts * 625;
    return (int32_t)((scaled + (scaled < 0 ? -4096 : 4096)) / 8192);
}

static int32_t distance(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a - (uint32_t)b);
}

/* Any enabled axis gets one best-effort quick stop; the host heartbeat stops so
 * that the steering drives' own 500 ms consumer acts as the independent backup.
 * Enabled wheel drives get a quick stop and a zero target each. */
static void lock(uint32_t error, uint32_t node, uint32_t now)
{
    uint32_t a;
    if (g_steer.state == G_LOCK) return;
    jog3.stop = 1U;
    g_steer.lock_state = g_steer.state;
    g_steer.lock_rc_age = rc_age;
    g_steer.error = error;
    g_steer.error_node = node;
    g_steer.lock_ms = now;
    stop_queue = 0;
    for (a = 0; a < STEER_AXES; a++) {
        if (ctl[a].enabled_sent) stop_queue |= 1U << a;
        car_roll[a] = 0;
        /* Kept for the debugger: the live values go on being refreshed. */
        g_axis[a].lock_position = g_axis[a].position;
        g_axis[a].lock_expected = ctl[a].expected;
        g_axis[a].lock_velocity = g_axis[a].velocity;
        g_axis[a].lock_statusword = g_axis[a].statusword;
        g_axis[a].lock_fault = g_axis[a].fault_code;
    }
    if (hub.risk) stop_queue |= 0xF0U;
    if (g_hub.state != HUB_OFF && g_hub.state != HUB_OUT) g_hub.state = HUB_LOCK;
    hub_left_milli = 0;
    hub_right_milli = 0;
    g_hub.left_rpm = 0;
    g_hub.right_rpm = 0;
    g_steer.heartbeat_on = 0;
    g_steer.demand_units = 0;
    sdo.active = 0;
    lock_clear.primed = 0;
    lock_clear.request = 0;
    lock_clear.active = 0;
    lock_clear.node = 0;
    lock_clear.step = 0;
    /* The read-out starts with the wheel drives, to see that they took the stop. */
    diag_at = now;
    diag_axis = STEER_AXES;
    diag_step = 0;
    g_steer.state = G_LOCK;
}

static void exclude(uint32_t a, uint32_t reason)
{
    g_axis[a].error = reason;
    /* Part-way through finding its centre an axis cannot simply be left out. */
    if (ctl[a].home != H_NONE) { lock(E_HOME, a + 1U, g_probe.loop_ms); return; }
    g_axis[a].phase = AX_EXCLUDED;
    g_steer.excluded_mask |= 1U << a;
}

static uint32_t needs_home(uint32_t a)
{
    if (SteerCalibration_IsValid()) return 0U;
    return ((g_steer.active.home_mask >> a) & 1U) && !ctl[a].homed;
}

/* Before our enable command an axis problem only removes that axis. */
static void axis_fail(uint32_t a, uint32_t reason, uint32_t error, uint32_t now)
{
    if (ctl[a].enabled_sent || g_axis[a].phase == AX_RUN || g_axis[a].phase == AX_STOP)
        lock(error, a + 1U, now);
    else exclude(a, reason);
}

static void go(uint32_t a, uint32_t step, uint32_t now)
{
    g_axis[a].step = step;
    ctl[a].step_at = now;
}

static void request(Frame *f, uint32_t a, uint16_t index, uint8_t sub,
                    uint32_t write, uint32_t width, uint32_t value, uint32_t now)
{
    uint32_t i;
    f->id = 0x601U + a;
    f->length = 8;
    f->remote = 0;
    for (i = 0; i < 8U; i++) f->data[i] = 0;
    f->data[0] = write ? (uint8_t)(0x23U | ((4U - width) << 2)) : 0x40U;
    f->data[1] = (uint8_t)index;
    f->data[2] = (uint8_t)(index >> 8);
    f->data[3] = sub;
    if (write) for (i = 0; i < 4U; i++) f->data[4U + i] = (uint8_t)(value >> (8U * i));
    sdo.active = 1;
    sdo.axis = a;
    sdo.sent_at = now;
    sdo.write = write;
    sdo.width = width;
    sdo.stale = 0;
    sdo.diag = 0;
    sdo.index = index;
    sdo.sub = sub;
}

static void abs_finish(uint32_t result)
{
    abs_origin.active = 0U;
    g_abs_origin.result = result;
    g_abs_origin.active = 0U;
    g_abs_origin.node = abs_origin.node + 1U;
    g_abs_origin.step = abs_origin.step;
}

static void abs_reply(uint32_t a, uint32_t ok, uint32_t value, uint32_t now)
{
    if (!abs_origin.active || a != abs_origin.node || !ok) {
        abs_finish(0x20U + a);
        return;
    }
    if (abs_origin.step == 0U) g_abs_origin.status[a] = value;
    else if (abs_origin.step == 1U) g_abs_origin.fault[a] = value;
    else if (abs_origin.step == 2U) g_abs_origin.mode[a] = value;
    else if (abs_origin.step == 3U) g_abs_origin.position[a] = (int32_t)value;
    else if (abs_origin.step == 4U) g_abs_origin.velocity[a] = (int32_t)value;
    else if (abs_origin.step == 10U || abs_origin.step == 13U) {
        abs_origin.wait_until = now + 3200U;
        abs_origin.step = abs_origin.step == 10U ? 11U : 14U;
        return;
    } else if (abs_origin.step == 12U) {
        g_abs_origin.mode[a] = value;
        if (value != 1U) { abs_finish(0x50U + a); return; }
        abs_origin.step = 20U;
        return;
    } else if (abs_origin.step == 20U) {
        if (value != 1U) { abs_finish(0x54U + a); return; }
        abs_origin.step = 21U;
        return;
    } else if (abs_origin.step == 21U) {
        abs_origin.wait_until = now + 3200U;
        abs_origin.step = 22U;
        return;
    }
    else if (abs_origin.step == 15U) g_abs_origin.final_mode[a] = value;
    else if (abs_origin.step == 16U) g_abs_origin.final_fault[a] = value;
    else if (abs_origin.step == 17U) g_abs_origin.final_position[a] = (int32_t)value;
    else if (abs_origin.step == 18U) g_abs_origin.final_velocity[a] = (int32_t)value;
    ++abs_origin.step;
}

static int abs_next(uint32_t now, Frame *f)
{
    uint32_t a = abs_origin.node, i;
    int32_t velocity;
    if (!abs_origin.active || sdo.active) return 0;
    if (g_steer.state != G_WAIT_ARM || !g_rc.frames || now - g_rc.last_frame_ms >= 100U ||
        g_rc.permit > 1200U || stick(g_rc.steer) != 0 ||
        hub_stick(g_rc.drive) != 0 || hub_stick(g_rc.turn) != 0) {
        abs_finish(0xE3U); return 0;
    }
    if ((abs_origin.step == 11U || abs_origin.step == 14U || abs_origin.step == 22U) &&
        (int32_t)(now - abs_origin.wait_until) < 0) return 0;
    if (abs_origin.step == 11U) abs_origin.step = 12U;
    if (abs_origin.step == 22U) abs_origin.step = 13U;
    if (abs_origin.step == 14U) abs_origin.step = 15U;
    if (abs_origin.step == 5U) {
        if (abs_origin.selected_only) {
            velocity = g_abs_origin.velocity[a];
            if ((g_abs_origin.status[a] & 0x6FU) == 0x27U ||
                (g_abs_origin.mode[a] > 2U) || velocity < -400 || velocity > 400) {
                abs_finish(0x40U + a); return 0;
            }
            abs_origin.step = g_abs_origin.mode[a] == 0U ? 10U : 13U;
        }
        else if (++abs_origin.node < STEER_AXES) { abs_origin.step = 0U; a = abs_origin.node; }
        else {
            if (!abs_origin.commit) { abs_finish(0U); return 0; }
            for (i = 0; i < STEER_AXES; ++i) {
                velocity = g_abs_origin.velocity[i];
                if ((g_abs_origin.status[i] & 0x6FU) == 0x27U ||
                    (g_abs_origin.mode[i] > 2U) || velocity < -400 || velocity > 400) {
                    abs_origin.node = i; abs_finish(0x40U + i); return 0;
                }
            }
            abs_origin.node = 0U;
            abs_origin.step = g_abs_origin.mode[0] == 0U ? 10U : 13U;
            a = 0U;
        }
    }
    if (abs_origin.step == 19U) {
        velocity = g_abs_origin.final_velocity[a];
        if ((g_abs_origin.final_mode[a] != 1U && g_abs_origin.final_mode[a] != 2U) ||
            g_abs_origin.final_fault[a] != 0U || velocity < -400 || velocity > 400) {
            abs_finish(0x60U + a); return 0;
        }
        if (abs_origin.selected_only) { abs_finish(0U); return 0; }
        if (++abs_origin.node >= STEER_AXES) { abs_finish(0U); return 0; }
        a = abs_origin.node;
        abs_origin.step = g_abs_origin.mode[a] == 0U ? 10U : 13U;
    }
    switch (abs_origin.step) {
    case 0: request(f,a,0x6041,0,0,2,0,now); break;
    case 1: request(f,a,0x603F,0,0,2,0,now); break;
    case 2: request(f,a,0x2015,0,0,4,0,now); break;
    case 3: request(f,a,0x6063,0,0,4,0,now); break;
    case 4: request(f,a,0x606C,0,0,4,0,now); break;
    case 10: request(f,a,0x2015,0,1,4,1,now); break;
    case 12: request(f,a,0x2015,0,0,4,0,now); break;
    case 20: request(f,a,0x1010,4,0,4,0,now); break;
    case 21: request(f,a,0x1010,4,1,4,0x65766173U,now); break;
    case 13: request(f,a,0x2015,0,1,4,9,now); break;
    case 15: request(f,a,0x2015,0,0,4,0,now); break;
    case 16: request(f,a,0x603F,0,0,2,0,now); break;
    case 17: request(f,a,0x6063,0,0,4,0,now); break;
    case 18: request(f,a,0x606C,0,0,4,0,now); break;
    default: abs_finish(0xEFU); return 0;
    }
    sdo.diag = 3U;
    g_abs_origin.node = a + 1U;
    g_abs_origin.step = abs_origin.step;
    return 1;
}

/* 0.2 s to the profile speed, but no harder than the chosen acceleration. */
static uint32_t profile_accel(uint32_t speed)
{
    return speed * 5U > g_steer.active.accel_units ? g_steer.active.accel_units : speed * 5U;
}

/* The quick stop: 0.2 s from the profile speed, but no harder than two and a
 * half times the chosen acceleration. Never gentler than the profile's own
 * deceleration, so a quick stop always ends short of the move's target. */
static uint32_t stop_decel(uint32_t speed)
{
    uint32_t firm = g_steer.active.accel_units / 2U * 5U;
    return speed * 5U > firm ? firm : speed * 5U;
}

/* RAM only, each value read back. Nothing is saved (1010 is never written). */
static Item setting(uint32_t a, uint32_t k)
{
    static const Item fixed[N_SETTINGS] = {
        {0x6060, 0, 1, 1}, {0x6081, 0, 4, 0}, {0x6083, 0, 4, 0},
        {0x6084, 0, 4, 0}, {0x6085, 0, 4, 0}, {0x605A, 0, 2, 6},
        {0x605D, 0, 2, 1}, {0x605E, 0, 2, 2}, {0x1016, 1, 4, HOST_CONSUMER}
    };
    Item item = fixed[k];
    if (k == 1U) item.value = ctl[a].speed;
    else if (k == 2U || k == 3U) item.value = profile_accel(ctl[a].speed);
    else if (k == 4U) item.value = ctl[a].quick;
    return item;
}

static void evidence(uint32_t a, uint32_t value, uint32_t expected)
{
    g_axis[a].fail_index = sdo.index;
    g_axis[a].fail_sub = sdo.sub;
    g_axis[a].fail_value = value;
    g_axis[a].fail_expected = expected;
}

static int query_node(uint32_t a, uint32_t now, Frame *f)
{
    if (now - ctl[a].step_at > 3000U) { axis_fail(a, X_NMT, E_ENABLE, now); return 0; }
    if (now - ctl[a].query_at < 100U) return 0;
    ctl[a].query_at = now;
    f->id = 0x701U + a;
    f->length = 0;
    f->remote = 1;
    return 1;
}

static int read_status(uint32_t a, uint32_t now, Frame *f, uint32_t limit,
                       uint32_t reason, uint32_t error)
{
    if (now - ctl[a].step_at > limit) { axis_fail(a, reason, error, now); return 0; }
    request(f, a, 0x6041, 0, 0, 2, 0, now);
    return 1;
}

/* Range, sensor side and far side: no command goes beyond any of them. */
static int32_t limited(uint32_t a, int32_t want)
{
    const AxisCtl *c = &ctl[a];
    int32_t range = g_steer.active.range_units;
    if (range > STEER_SOFT_LIMIT_UNITS) range = STEER_SOFT_LIMIT_UNITS;
    if (want > range) want = range;
    if (want < -range) want = -range;
    /* Never towards the mechanical end whose sensor this axis has reached,
     * nor further from that sensor than the allowed span: the other
     * mechanical end lies just beyond it. */
    if (c->end_known) {
        if (c->end_dir > 0 ? want > c->end_units : want < c->end_units) want = c->end_units;
        if (c->end_dir > 0 ? want < c->far_units : want > c->far_units) want = c->far_units;
    }
    return want;
}

/* Turning on the spot, every wheel rolls along the circle round the middle of
 * the vehicle.  The installed modules require the opposite diagonal from the
 * original drawing: nodes 1 and 3 negative, nodes 2 and 4 positive in the
 * normalized wheel-angle readout. */
static int32_t spin_target(uint32_t a)
{
    int32_t left = (a & 1U) ? -g_steer.active.spin_units : g_steer.active.spin_units;
    return ((g_steer.active.invert_mask >> a) & 1U) ? -left : left;
}

/* All four axes stand in the X (spin != 0), or every running axis stands
 * straight ahead (spin == 0): commanded there, at rest, and a position read
 * within the last 300 ms agrees. */
static uint32_t steer_at(uint32_t spin, uint32_t now)
{
    uint32_t a;
    int32_t target;
    for (a = 0; a < STEER_AXES; a++) {
        if (g_axis[a].phase != AX_RUN) {
            if (spin) return 0;
            continue;
        }
        target = spin ? spin_target(a) : 0;
        if (ctl[a].move != M_IDLE || g_axis[a].command_units != target ||
            now - ctl[a].position_ms > 300U ||
            magnitude(to_units(distance(g_axis[a].position, g_axis[a].base)) - target) > X_TOLERANCE_UNITS)
            return 0;
    }
    return 1;
}

/* The steering demand that all running axes can follow together, so that the
 * wheels keep one angle: where the first of them meets a limit, all stop. */
static void demand_limits(int32_t *low, int32_t *high)
{
    uint32_t a;
    int32_t lo, hi, start;
    *low = -2 * g_steer.active.range_units;
    *high = 2 * g_steer.active.range_units;
    for (a = 0; a < STEER_AXES; a++) {
        if (g_axis[a].phase != AX_RUN) continue;
        start = g_steer.active.hold ? ctl[a].start_units : 0;
        lo = limited(a, -1000000) - start;
        hi = limited(a, 1000000) - start;
        if ((g_steer.active.invert_mask >> a) & 1U) {
            start = lo;
            lo = -hi;
            hi = -start;
        }
        if (lo > *low) *low = lo;
        if (hi < *high) *high = hi;
    }
    /* Axes that cannot agree, for instance one armed beyond its limit: meet in between. */
    if (*low > *high) *low = *high = (*low + *high) / 2;
}

static int axis_next(uint32_t a, uint32_t now, Frame *f)
{
    volatile SteerAxis *x = &g_axis[a];
    AxisCtl *c = &ctl[a];
    Item item;
    int32_t want, diff;
    uint32_t least;
    if (x->phase == AX_PREP) {
        switch (x->step) {
        case P_MODE: request(f, a, 0x2001, 0, 0, 0, 0, now); return 1;
        case P_CONSUMER: request(f, a, 0x1016, 1, 0, 4, 0, now); return 1;
        case P_STATUS0: case P_STATUS1: request(f, a, 0x6041, 0, 0, 2, 0, now); return 1;
        case P_FAULT0: case P_FAULT1: case P_FAULT2:
            request(f, a, 0x603F, 0, 0, 2, 0, now); return 1;
        case P_DISABLE: case P_RESET0: request(f, a, 0x6040, 0, 1, 2, 0, now); return 1;
        case P_DISABLED: return read_status(a, now, f, 1000U, X_ENABLED, E_ENABLE);
        case P_NODE0:
            if (c->nmt_valid) {
                /* A node that is not operational restarted since we last used it. */
                if (x->nmt_state != 5U) { c->origin_valid = 0; c->end_known = 0; c->homed = 0; }
                go(a, P_NMT, now);
                return 0;
            }
            return query_node(a, now, f);
        case P_NMT:
            f->id = 0; f->length = 2; f->remote = 0;
            f->data[0] = 1; f->data[1] = (uint8_t)(a + 1U);
            c->nmt_valid = 0; c->query_at = now;
            go(a, P_NODE, now);
            return 1;
        case P_NODE:
            if (c->nmt_valid) {
                if (x->nmt_state == 5U) { go(a, P_STATUS1, now); return 0; }
                c->nmt_valid = 0;
            }
            return query_node(a, now, f);
        case P_RESET80:
            /* The host heartbeat must already run, or 8130 returns at once. */
            if (now - prep_at < 300U) return 0;
            x->reset_attempts = 1;
            request(f, a, 0x6040, 0, 1, 2, 0x80, now); return 1;
        case P_STATUS2: return read_status(a, now, f, 1000U, X_FAULT, E_ENABLE);
        case P_INPUTS: case P_INPUTS2: request(f, a, 0x60FD, 0, 0, 4, 0, now); return 1;
        case P_CHECK:
            request(f, a, checks[c->item].index, checks[c->item].sub, 0,
                    checks[c->item].width, 0, now);
            return 1;
        case P_SET:
            item = setting(a, c->item);
            /* Ours to remove from the moment the write leaves, even if its reply is lost. */
            if (!c->readback && c->item == N_SETTINGS - 1U) c->consumer_set = 1;
            request(f, a, item.index, item.sub, !c->readback, item.width, item.value, now);
            return 1;
        case P_ANCHOR: case P_BASE: request(f, a, 0x6063, 0, 0, 4, 0, now); return 1;
        case P_CW6:
            c->enabled_sent = 1;
            request(f, a, 0x6040, 0, 1, 2, 6, now); return 1;
        case P_CW7: request(f, a, 0x6040, 0, 1, 2, 7, now); return 1;
        case P_CW4F: request(f, a, 0x6040, 0, 1, 2, 0x4F, now); return 1;
        case P_ST21: case P_ST23: case P_ST27:
            return read_status(a, now, f, 1000U, X_ENABLED, E_ENABLE);
        case P_MODE_DISPLAY:
            if (now - c->step_at > 1000U) { lock(E_ENABLE, a + 1U, now); return 0; }
            request(f, a, 0x6061, 0, 0, 1, 0, now); return 1;
        default: lock(E_ENABLE, a + 1U, now); return 0;
        }
    }
    if (x->phase == AX_RUN) {
        switch (c->move) {
        case M_TARGET: request(f, a, 0x607A, 0, 1, 4, (uint32_t)c->delta, now); return 1;
        case M_START:
            /* The drive moves as soon as it has this; the sensor must be read soon after. */
            c->input_ms = now;
            c->input_limit = HOME_START_MS;
            request(f, a, 0x6040, 0, 1, 2, 0x5F, now); return 1;
        case M_ACK:
            if (now - c->step_at > 500U) { lock(E_HANDSHAKE, a + 1U, now); return 0; }
            request(f, a, 0x6041, 0, 0, 2, 0, now); return 1;
        case M_CLEAR: request(f, a, 0x6040, 0, 1, 2, 0x4F, now); return 1;
        case M_MOVING:
            if (now - c->move_at > c->move_timeout) { lock(E_MOVE_TIMEOUT, a + 1U, now); return 0; }
            break;
        default:
            if (now - c->position_ms > 150U) break;
            if (g_steer.state == G_HOME) {
                /* Every move of the search starts from rest, after the sensor has
                 * been read there; home_step has chosen where it goes. */
                if (c->home == H_NONE || c->home == H_HALT || !c->sampled) break;
                want = c->home == H_RETURN ? 0 : c->home_goal;
                least = 1U;
            } else if (g_steer.state == G_RUN) {
                if (g_steer.spin == SP_RETURN) want = 0;
                else if (g_steer.spin != SP_OFF) want = spin_target(a);
                else if (g_steer.active.car) want = car_units[a];
                else {
                    want = ((g_steer.active.invert_mask >> a) & 1U) ? -g_steer.demand_units
                                                                     : g_steer.demand_units;
                    /* Hold mode: every axis turns by the same amount from where it was armed. */
                    if (g_steer.active.hold) want += c->start_units;
                }
                want = limited(a, want);
                least = g_steer.spin != SP_OFF ? 1U : g_steer.active.car ? CAR_STEP_UNITS : (uint32_t)step_min;
            } else break;
            if (magnitude(want - x->command_units) >= least) {
                /* Start from the measured position so holding errors cannot add up. */
                diff = want - to_units(distance(x->position, x->base));
                c->goal = want;
                c->delta = diff;
                if (diff) c->last_dir = diff > 0 ? 1 : -1;
                c->sampled = 0;
                c->move = M_TARGET;
                request(f, a, 0x607A, 0, 1, 4, (uint32_t)diff, now);
                return 1;
            }
            break;
        }
        /* On the run towards the sensor every second request reads it. */
        if (c->home == H_SEEK && c->move != M_IDLE)
            c->asked = (c->monitor & 1U) ? Q_INPUTS : (c->monitor >> 1) % 3U;
        else c->asked = c->monitor & 3U;
        switch (c->asked) {
        case Q_STATUS: request(f, a, 0x6041, 0, 0, 2, 0, now); break;
        case Q_POSITION: request(f, a, 0x6063, 0, 0, 4, 0, now); break;
        case Q_VELOCITY: request(f, a, 0x606C, 0, 0, 4, 0, now); break;
        default: request(f, a, 0x60FD, 0, 0, 4, 0, now); break;
        }
        return 1;
    }
    if (x->phase == AX_STOP) {
        switch (x->step) {
        case T_QUICK:
            if (!c->enabled_sent) { go(a, T_CONSUMER, now); return 0; }
            request(f, a, 0x6040, 0, 1, 2, 0x0B, now); return 1;
        case T_SETTLE:
            /* The time the quick stop itself can take from the profile speed, and 1.5 s more. */
            if (now - c->step_at > 1500U + c->speed * 1000U / c->quick) { lock(E_STOP, a + 1U, now); return 0; }
            request(f, a, 0x606C, 0, 0, 4, 0, now); return 1;
        case T_OFF: request(f, a, 0x6040, 0, 1, 2, 0, now); return 1;
        case T_OFF_CHECK:
            if (now - c->step_at > 1000U) { lock(E_STOP, a + 1U, now); return 0; }
            request(f, a, 0x6041, 0, 0, 2, 0, now); return 1;
        case T_CONSUMER:
            if (!c->consumer_set) { x->phase = AX_OFF; return 0; }
            request(f, a, 0x1016, 1, 1, 4, 0, now); return 1;
        default: request(f, a, 0x1016, 1, 0, 4, 0, now); return 1;
        }
    }
    return 0;
}

/* The sensor came on during the run towards it: stop this axis on its own.
 * It is then enabled again like any arming and brought back to the edge. */
static void home_edge(uint32_t a, uint32_t now)
{
    /* A request of this axis still in flight belongs to the move being cut short. */
    if (sdo.active && sdo.axis == a) sdo.stale = 1;
    ctl[a].home = H_HALT;
    g_axis[a].home_state = H_HALT;
    ctl[a].move = M_IDLE;
    g_axis[a].phase = AX_STOP;
    go(a, T_QUICK, now);
}

/* Standing still where the sensor has just gone off: straight ahead lies this
 * node's offset back from here, and the axis never comes this far again. */
static void home_found(uint32_t a)
{
    volatile SteerAxis *x = &g_axis[a];
    AxisCtl *c = &ctl[a];
    int32_t offset = g_steer.active.home_offset_units[a];
    c->origin = (int32_t)((uint32_t)x->position - (uint32_t)to_counts(offset));
    c->origin_valid = 1;
    c->end_dir = 1;
    c->end_units = offset - END_MARGIN_UNITS;
    c->far_units = offset - g_steer.active.home_span_units;
    c->end_known = 1;
    c->envelope = (uint32_t)to_counts(offset + HOME_SLACK_UNITS) + ENABLE_JUMP_COUNTS;
    x->home_off_position = x->position;
    x->base = c->origin;
    x->command_units = to_units(distance(x->position, c->origin));
    x->end_known = 1;
    x->end_dir = 1;
    x->end_units = c->end_units;
    x->far_units = c->far_units;
    c->home = H_RETURN;
}

static void monitor_reply(uint32_t a, uint32_t v, uint32_t now)
{
    volatile SteerAxis *x = &g_axis[a];
    AxisCtl *c = &ctl[a];
    uint32_t gap;
    switch (c->asked) {
    case Q_STATUS:
        x->statusword = v;
        if (v & 8U) lock(E_DRIVE_FAULT, a + 1U, now);
        else if ((v & 0x6FU) != 0x27U) lock(E_NOT_ENABLED, a + 1U, now);
        else if (v & 0x2000U) lock(E_FOLLOWING, a + 1U, now);
        break;
    case Q_POSITION:
        x->position = (int32_t)v;
        c->position_ms = now;
        /* Independent feedback-side guard. Commands are clamped above, but a
         * following error, stale drive target or external force must not carry
         * a wheel past the immutable +/-90 degree envelope. */
        if (c->origin_valid &&
            magnitude(distance(x->position, x->base)) >
                (uint32_t)to_counts(STEER_SOFT_LIMIT_UNITS) + RANGE_SLACK_COUNTS)
            lock(E_LIMIT, a + 1U, now);
        else if (magnitude(distance(x->position, x->base)) > c->envelope)
            lock(E_ENVELOPE, a + 1U, now);
        break;
    case Q_VELOCITY:
        x->velocity = (int32_t)v;
        if (magnitude(x->velocity) > c->speed * 5U / 4U + SETTLED_SPEED) lock(E_SPEED, a + 1U, now);
        else if (c->move == M_MOVING) {
            gap = magnitude(distance(x->position, c->expected));
            if (now - c->position_ms > 150U || magnitude(x->velocity) > SETTLED_SPEED ||
                gap > (g_steer.state == G_RUN ? RUN_REACH_COUNTS : REACH_COUNTS)) c->near = 0;
            /* Arrived: the drive says so and the position agrees closely, or, in
             * service, the axis stands near the target for three readings running. */
            else if (((x->statusword & 0x400U) && gap <= REACH_COUNTS) ||
                     (g_steer.state == G_RUN && ++c->near >= 3U)) {
                /* The sensor has to be read again now that the axis stands. */
                c->move = M_IDLE;
                c->sampled = 0;
                c->near = 0;
            }
        }
        break;
    default:
        x->inputs = v;
        if (c->home == H_SEEK && c->move >= M_START && now - c->input_ms > x->home_gap_ms)
            x->home_gap_ms = now - c->input_ms;
        c->input_ms = now;
        c->input_limit = home_stale;
        if (c->move == M_IDLE) c->sampled = 1;
        if (v & 3U) lock(E_LIMIT, a + 1U, now);
        else if (((v >> 2) & 1U) != x->home_active) {
            /* Sampled, so the edge lies within one monitor cycle of this position. */
            x->home_active = (v >> 2) & 1U;
            ++x->home_edges;
            if (!x->home_active) x->home_off_position = x->position;
            else if (c->home != H_NONE) {
                x->home_on_position = x->position;
                /* Running towards it: stop at once. Standing, home_step decides;
                 * a short move of the slow approach simply runs out. */
                if (c->home == H_SEEK && c->move != M_IDLE && g_steer.state == G_HOME)
                    home_edge(a, now);
            } else {
                /* The sensor sits just before a mechanical end: stop every axis
                 * and never command this one further that way again. */
                x->home_on_position = x->position;
                c->end_dir = c->last_dir;
                c->end_units = to_units(distance(x->position, x->base)) - c->last_dir * END_MARGIN_UNITS;
                c->far_units = to_units(distance(x->position, x->base)) -
                               c->last_dir * g_steer.active.home_span_units;
                c->end_known = c->last_dir != 0;
                x->end_known = c->end_known;
                x->end_dir = c->end_dir;
                x->end_units = c->end_units;
                x->far_units = c->far_units;
                g_steer.end_node = a + 1U;
                ++g_steer.end_stops;
                if (g_steer.state == G_RUN || g_steer.state == G_PREP ||
                    g_steer.state == G_HOME) begin_stop(now);
            }
        }
        break;
    }
    ++c->monitor;
}

static void axis_reply(uint32_t a, uint32_t v, uint32_t now)
{
    volatile SteerAxis *x = &g_axis[a];
    AxisCtl *c = &ctl[a];
    Item item;
    x->last_ms = now;
    if (x->phase == AX_RUN) {
        switch (c->move) {
        case M_TARGET: c->move = M_START; break;
        case M_START:
            /* The drive now owns this bounded move; count it once, never resend. */
            x->command_units = c->goal;
            c->expected = (int32_t)((uint32_t)x->base + (uint32_t)to_counts(c->goal));
            ++x->moves;
            c->move = M_ACK;
            c->step_at = now;
            break;
        case M_ACK:
            x->statusword = v;
            if (v & 8U) lock(E_DRIVE_FAULT, a + 1U, now);
            else if ((v & 0x6FU) != 0x27U) lock(E_NOT_ENABLED, a + 1U, now);
            else if (v & 0x1000U) c->move = M_CLEAR;
            break;
        case M_CLEAR:
            c->move = M_MOVING;
            c->move_at = now;
            c->near = 0;
            /* Twice the longest a profile can take: distance / speed + speed / acceleration. */
            c->move_timeout = 3000U + magnitude(c->delta) * 2000U / c->speed +
                              c->speed * 2000U / profile_accel(c->speed);
            if (c->home == H_SEEK) c->monitor |= 1U;
            break;
        default: monitor_reply(a, v, now); break;
        }
        return;
    }
    if (x->phase == AX_STOP) {
        switch (x->step) {
        case T_QUICK: c->settled = 0; go(a, T_SETTLE, now); break;
        case T_SETTLE:
            x->velocity = (int32_t)v;
            if (magnitude(x->velocity) > SETTLED_SPEED) c->settled = 0;
            else if (++c->settled >= 2U) go(a, T_OFF, now);
            break;
        case T_OFF: go(a, T_OFF_CHECK, now); break;
        case T_OFF_CHECK:
            x->statusword = v;
            if (!(v & 4U)) {
                c->enabled_sent = 0;
                if (c->home == H_HALT && g_steer.state == G_HOME) {
                    /* Stopped on its sensor: enable again at the working speed. */
                    c->speed = g_steer.active.speed_units;
                    c->quick = stop_decel(c->speed);
                    c->item = 0;
                    c->readback = 0;
                    x->phase = AX_PREP;
                    go(a, P_SET, now);
                } else go(a, T_CONSUMER, now);
            }
            break;
        case T_CONSUMER: go(a, T_CONSUMER_CHECK, now); break;
        default:
            if (v) lock(E_STOP, a + 1U, now);
            else { c->consumer_set = 0; x->phase = AX_OFF; }
            break;
        }
        return;
    }
    if (x->phase != AX_PREP) return;
    switch (x->step) {
    case P_MODE:
        if (v != 8U) { evidence(a, v, 8); exclude(a, X_MODE); }
        else go(a, P_CONSUMER, now);
        break;
    case P_CONSUMER:
        /* Never overwrite another master's heartbeat monitoring. */
        if (v != 0U && v != HOST_CONSUMER) { evidence(a, v, 0); exclude(a, X_CONSUMER); }
        else { c->consumer_set = v != 0U; go(a, P_STATUS0, now); }
        break;
    case P_STATUS0: x->startup_statusword = v; x->statusword = v; go(a, P_FAULT0, now); break;
    case P_FAULT0: x->startup_fault = v; x->fault_code = v; go(a, P_DISABLE, now); break;
    case P_DISABLE: go(a, P_DISABLED, now); break;
    case P_DISABLED:
        x->statusword = v;
        if (!(v & 4U)) {
            c->nmt_valid = 0;
            c->query_at = now - 100U;
            go(a, P_NODE0, now);
        }
        break;
    case P_STATUS1: x->statusword = v; go(a, P_FAULT1, now); break;
    case P_FAULT1:
        x->fault_code = v;
        go(a, ((x->statusword & 8U) || v) ? P_RESET80 : P_INPUTS, now);
        break;
    case P_RESET80: go(a, P_RESET0, now); break;
    case P_RESET0: go(a, P_STATUS2, now); break;
    case P_STATUS2:
        x->statusword = v;
        if (!(v & 8U)) go(a, P_FAULT2, now);
        break;
    case P_FAULT2:
        x->fault_code = v;
        if (v) { evidence(a, v, 0); exclude(a, X_FAULT); }
        else go(a, P_INPUTS, now);
        break;
    case P_INPUTS:
        x->inputs = v;
        if (v & 3U) { evidence(a, v, 0); exclude(a, X_LIMIT); }
        /* On the end sensor: only go on if the clear side of this node is known. */
        else if ((v & 4U) && !needs_home(a) && !c->end_known &&
                 !((g_steer.active.end_positive_mask >> a) & 1U)) { evidence(a, v, 0); exclude(a, X_END); }
        else {
            c->assume_end = (v & 4U) && !needs_home(a) && !c->end_known;
            c->item = 0;
            go(a, P_CHECK, now);
        }
        break;
    case P_CHECK:
        if (v != checks[c->item].value) {
            evidence(a, v, checks[c->item].value);
            exclude(a, X_PARAMETER);
        } else if (++c->item == N_CHECKS) {
            c->item = 0;
            c->readback = 0;
            /* An axis that will run towards its sensor gets the search speed
             * and a quick stop four times as firm, to stop soon after the edge. */
            if (needs_home(a) && !(x->inputs & 4U)) {
                c->speed = g_steer.active.home_speed_units;
                c->quick = c->speed * 20U;
            } else {
                c->speed = g_steer.active.speed_units;
                c->quick = stop_decel(c->speed);
            }
            go(a, P_SET, now);
        }
        break;
    case P_SET:
        item = setting(a, c->item);
        if (!c->readback) c->readback = 1;
        else if (v != item.value) {
            evidence(a, v, item.value);
            exclude(a, X_READBACK);
        } else {
            c->readback = 0;
            if (++c->item == N_SETTINGS) go(a, P_ANCHOR, now);
        }
        break;
    case P_ANCHOR:
        c->anchor = (int32_t)v;
        x->position = (int32_t)v;
        if (SteerCalibration_IsValid() && !jog3.active) {
            c->origin = SteerCalibration_Zero(a);
            c->origin_valid = 1U;
            c->homed = 1U;
            x->homed = 1U;
            c->home = H_NONE;
            c->end_known = 0U;
            c->envelope = (uint32_t)to_counts(g_steer.active.range_units) +
                          RANGE_SLACK_COUNTS + ENABLE_JUMP_COUNTS;
        }
        /* The stick centre stays where the first arming or the sensor put it. */
        if (c->origin_valid && !needs_home(a) &&
            magnitude(distance(c->anchor, c->origin)) > c->envelope) {
            evidence(a, v, (uint32_t)c->origin);
            exclude(a, X_ORIGIN);
        } else go(a, P_CW6, now);
        break;
    case P_CW6: go(a, P_ST21, now); break;
    case P_CW7: go(a, P_ST23, now); break;
    case P_CW4F: go(a, P_ST27, now); break;
    case P_ST21: case P_ST23: case P_ST27:
        x->statusword = v;
        if (v & 8U) lock(E_DRIVE_FAULT, a + 1U, now);
        else if ((v & 0x6FU) == (x->step == P_ST21 ? 0x21U : x->step == P_ST23 ? 0x23U : 0x27U))
            go(a, x->step + 1U, now);
        break;
    case P_MODE_DISPLAY:
        if (v == 1U) go(a, P_INPUTS2, now);
        break;
    case P_INPUTS2:
        x->inputs = v;
        x->home_active = (v >> 2) & 1U;
        if (v & 3U) lock(E_LIMIT, a + 1U, now);
        else go(a, P_BASE, now);
        break;
    case P_BASE:
        x->position = (int32_t)v;
        c->position_ms = now;
        if (magnitude(distance(x->position, c->anchor)) > ENABLE_JUMP_COUNTS) {
            lock(E_ENVELOPE, a + 1U, now);
            break;
        }
        if (c->home == H_HALT) {
            /* Enabled again where the run stopped; that must still be on the sensor. */
            x->home_halt_position = x->position;
            if (!x->home_active) { lock(E_HOME, a + 1U, now); break; }
            c->home = H_BACKOFF;
        } else if (needs_home(a)) {
            /* Until the sensor is found, measure from where the axis stands. */
            c->origin = x->position;
            c->origin_valid = 0;
            c->end_known = 0;
            x->end_known = 0;
            x->end_dir = 0;
            x->end_units = 0;
            c->home = x->home_active ? H_BACKOFF : H_SEEK;
            c->envelope = (uint32_t)to_counts(g_steer.active.home_travel_units + HOME_BACKOFF_UNITS +
                                              HOME_SLACK_UNITS) + ENABLE_JUMP_COUNTS;
        } else if (!c->origin_valid) { c->origin = x->position; c->origin_valid = 1; }
        x->home_state = c->home;
        x->base = c->origin;
        x->command_units = to_units(distance(x->position, c->origin));
        c->home_goal = x->command_units;
        c->home_from = x->command_units;
        c->home_top = x->command_units;
        c->sampled = 0;
        if (c->assume_end) {
            /* Found sitting on its sensor: the positive side is the mechanical end. */
            c->end_dir = 1;
            c->end_units = x->command_units - END_MARGIN_UNITS;
            c->far_units = x->command_units - g_steer.active.home_span_units;
            c->end_known = 1;
            x->end_known = 1;
            x->end_dir = 1;
            x->end_units = c->end_units;
            x->far_units = c->far_units;
        }
        c->expected = x->position;
        c->move = M_IDLE;
        c->monitor = 0;
        x->phase = AX_RUN;
        x->step = 0;
        g_steer.ready_mask |= 1U << a;
        break;
    default: lock(E_ENABLE, a + 1U, now); break;
    }
}

/* Wheel drives. A value read back must satisfy (value & mask) == expected; the
 * two halves of a value are the drive's two channels. */
static const HubOp hub_checks[] = {
    {0x6041, 0, 4, 0, 0, 0, 0},
    {0x603F, 0, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x606C, 1, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x606C, 2, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x60FF, 1, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x60FF, 2, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x6071, 1, 2, 0, 0, 0xFFFFFFFF, 0},
    {0x6071, 2, 2, 0, 0, 0xFFFFFFFF, 0},
    {0x6061, 0, 1, 0, 0, 0, 0},
    {0x6040, 0, 2, 1, 6, 0, 0},
    {0x6041, 0, 4, 0, 0, 0x80AF80AF, 0x00210021},
    {0x6060, 0, 1, 1, 3, 0, 0},
    {0x6061, 0, 1, 0, 0, 0xFFFFFFFF, 3},
    {0x6041, 0, 4, 0, 0, 0x80AF80AF, 0x00210021},
    {0x200F, 0, 2, 1, 1, 0, 0},
    {0x200F, 0, 2, 0, 0, 0xFFFFFFFF, 1},
    {0x2026, 5, 2, 0, 0, 0xFFFFFFFF, 1},
    {0x2000, 0, 2, 1, 500, 0, 0},
    {0x2000, 0, 2, 0, 0, 0xFFFFFFFF, 500}
};
static const HubOp hub_enable[] = {
    {0x6040, 0, 2, 1, 7, 0, 0},
    {0x6041, 0, 4, 0, 0, 0x80AF80AF, 0x00230023},
    {0x6040, 0, 2, 1, 15, 0, 0},
    {0x6041, 0, 4, 0, 0, 0x80AF80AF, 0x00270027}
};
static const HubOp hub_watch[] = {
    {0x6041, 0, 4, 0, 0, 0x80AF80AF, 0x00270027},
    {0x603F, 0, 4, 0, 0, 0xFFFFFFFF, 0},
    {0x606C, 1, 4, 0, 0, 0, 0},
    {0x606C, 2, 4, 0, 0, 0, 0}
};
#define N_HUB_CHECKS (sizeof(hub_checks) / sizeof(hub_checks[0]))
#define N_HUB_ENABLE (sizeof(hub_enable) / sizeof(hub_enable[0]))

/* Before the first switch-on command a problem only leaves the wheels out;
 * after it everything stops. */
static void hub_fail(uint32_t error, uint32_t n, uint32_t now)
{
    g_hub.error = error;
    g_hub.error_node = 5U + n;
    if (hub.risk) lock(E_HUB, 5U + n, now);
    else g_hub.state = HUB_OUT;
}

static void hub_request(Frame *f, uint32_t n, const HubOp *op, uint32_t now)
{
    hub.node = n;
    hub.mask = op->mask;
    hub.expected = op->expected;
    request(f, STEER_AXES + n, op->index, op->sub, op->write, op->width, op->value, now);
}

static int32_t hub_stick(uint16_t input)
{
    int32_t value = (int32_t)input - 1500;
    if (value > -(int32_t)HUB_STICK_DEADBAND && value < (int32_t)HUB_STICK_DEADBAND) return 0;
    if (value > 500) return 500;
    if (value < -500) return -500;
    return value;
}

/* Towards the target at the chosen rates, in thousandths of an rpm: hub_accel
 * while a wheel speeds up, hub_decel while it slows down, also when the stick
 * is released. A reversal slows to a stop first. */
static int32_t hub_ramp(int32_t current, int32_t target, uint32_t ms)
{
    int32_t step;
    if (current == target) return current;
    if (target != 0 && (current == 0 || ((current > 0) == (target > 0) &&
                                         magnitude(target) > magnitude(current))))
        step = g_steer.active.hub_accel * (int32_t)ms;
    else {
        step = g_steer.active.hub_decel * (int32_t)ms;
        if (target != 0 && (current > 0) != (target > 0)) target = 0;
    }
    if (current < target) return current + step > target ? target : current + step;
    return current - step < target ? target : current - step;
}

/* The commanded speeds as the two drives take them. Node 5: low half right
 * front, high half left front. Node 6: low half left rear, high half right
 * rear. The right-hand motors are mirror-mounted: a positive speed rolls those
 * wheels backwards.  Each wheel uses the kinematic speed share calculated
 * from its own distance to the instantaneous turning centre. */
static void hub_targets(void)
{
    int32_t wheel[STEER_AXES], milli, top = g_steer.active.hub_rpm;
    uint32_t a;
    for (a = 0; a < STEER_AXES; a++) {
        milli = a < 2U ? hub_right_milli : hub_left_milli;
        wheel[a] = (int32_t)((long long)milli * car_share[a] / 1000000LL);
        if (wheel[a] > top) wheel[a] = top;
        if (wheel[a] < -top) wheel[a] = -top;
        g_hub.wheel_rpm[a] = wheel[a];
    }
    g_hub.left_rpm = hub_left_milli / 1000;
    g_hub.right_rpm = hub_right_milli / 1000;
    hub.target[0] = (uint16_t)(int16_t)(-wheel[0]) | ((uint32_t)(uint16_t)(int16_t)wheel[3] << 16);
    hub.target[1] = (uint16_t)(int16_t)wheel[2] | ((uint32_t)(uint16_t)(int16_t)(-wheel[1]) << 16);
}

/* One step of the ramp; a late cycle counts as 100 ms at most. */
static uint32_t hub_elapsed(uint32_t now)
{
    uint32_t ms = now - hub.ramp_at;
    hub.ramp_at = now;
    return ms > 100U ? 100U : ms;
}

/* All four wheels read as standing, and commanded to stand for long enough that
 * every reading is newer than that. */
static uint32_t wheels_at_rest(uint32_t now)
{
    uint32_t n, k;
    if (!hub.idle || now - hub.idle_at < 800U) return 0;
    for (n = 0; n < HUB_NODES; n++)
        for (k = 0; k < 2U; k++)
            /* Each reading taken at least 300 ms after the zero command and not
             * more than a second ago. */
            if (hub.speed_ms[n][k] - hub.idle_at < 300U || hub.speed_ms[n][k] - hub.idle_at > 0x7FFFFFFFU ||
                now - hub.speed_ms[n][k] > 1000U || magnitude(g_hub.speed[n][k]) > HUB_STILL) return 0;
    return 1;
}

static void hub_mix(uint32_t now)
{
    int32_t forward = hub_stick(hub.drive), turn = hub_stick(hub.turn);
    int32_t left, right, scale, top = g_steer.active.hub_rpm;
    uint32_t ms = hub_elapsed(now);
    /* Nothing moves until both sticks were centred once with the wheels enabled. */
    if (!g_hub.released) {
        if (forward == 0 && turn == 0) g_hub.released = 1;
        forward = 0;
        turn = 0;
    }
    /* With steering in service the two sticks never mix: driving uses the drive
     * stick alone, and the wheels turn against each other only while they stand
     * in the X. Without steering axes the old differential mix remains. */
    if (g_steer.active.axis_mask) {
        if (g_steer.spin == SP_SPIN) {
            forward = 0;
            top = g_steer.active.spin_rpm;
        } else {
            turn = 0;
            if (g_steer.spin != SP_OFF) forward = 0;
            else if (g_steer.active.car) forward = crab_speed;
        }
    }
    left = forward + turn;
    right = forward - turn;
    scale = (int32_t)(magnitude(left) > magnitude(right) ? magnitude(left) : magnitude(right));
    if (scale < 500) scale = 500;
    hub_left_milli = hub_ramp(hub_left_milli, left * top / scale * 1000, ms);
    hub_right_milli = hub_ramp(hub_right_milli, right * top / scale * 1000, ms);
    hub_targets();
    if (hub_left_milli || hub_right_milli) hub.idle = 0;
    else if (!hub.idle) {
        hub.idle = 1;
        hub.idle_at = now;
    }
}

static int hub_next(uint32_t now, Frame *f)
{
    HubOp op = {0x60FF, 3, 4, 1, 0, 0, 0};
    uint32_t ms;
    switch (g_hub.state) {
    case HUB_PREP:
        op = hub_checks[g_hub.step];
        /* 1407 is CiA-402 quick-stop active.  Only after all preceding
         * read-only zero checks passed, leave quick stop with 0F and then
         * revisit this same step to send the normal 06 shutdown. */
        if (g_hub.step == 9U && ((hub.recover >> hub.node) & 1U)) op.value = 15U;
        hub_request(f, hub.node, &op, now);
        return 1;
    case HUB_ENABLE:
        hub.risk = 1;
        hub_request(f, hub.node, &hub_enable[g_hub.step], now);
        return 1;
    case HUB_RUN:
        if (hub.phase == 0U) {
            if (now - hub.cycle_at < HUB_CYCLE_MS) return 0;
            hub.cycle_at = now;
            hub_mix(now);
            hub.phase = 1;
        }
        if (hub.phase <= 2U) {
            op.value = hub.target[hub.phase - 1U];
            hub_request(f, hub.phase - 1U, &op, now);
        } else hub_request(f, hub.watch / 4U, &hub_watch[hub.watch % 4U], now);
        return 1;
    case HUB_STOP:
        /* Slow the wheels down to a zero target at the same rate as a released
         * stick, wait until they stand, then 06 and check each drive. */
        if (g_hub.step < 2U) {
            if (g_hub.step == 0U) {
                if (now - hub.cycle_at < HUB_CYCLE_MS) return 0;
                hub.cycle_at = now;
                ms = hub_elapsed(now);
                hub_left_milli = hub_ramp(hub_left_milli, 0, ms);
                hub_right_milli = hub_ramp(hub_right_milli, 0, ms);
                hub_targets();
            }
            op.value = hub.target[g_hub.step];
            hub_request(f, g_hub.step, &op, now);
        } else if (g_hub.step == 2U) {
            op.index = 0x606C;
            op.sub = (uint8_t)(1U + (hub.watch & 1U));
            op.write = 0;
            hub_request(f, hub.watch / 2U, &op, now);
        } else if (g_hub.step < 5U) {
            op.index = 0x6040;
            op.sub = 0;
            op.width = 2;
            op.value = 6;
            hub_request(f, g_hub.step - 3U, &op, now);
        } else {
            if (now - hub.stop_at > 500U) { hub_fail(HE_STOP, g_hub.step - 5U, now); return 0; }
            op.index = 0x6041;
            op.sub = 0;
            op.write = 0;
            hub_request(f, g_hub.step - 5U, &op, now);
        }
        return 1;
    default: return 0;
    }
}

static void hub_reply(uint32_t n, uint32_t v, uint32_t now)
{
    const HubOp *op;
    switch (g_hub.state) {
    case HUB_PREP:
        op = &hub_checks[g_hub.step];
        /* As powered up, after an earlier 06, or still enabled after an
         * interrupted run.  The latter is accepted only provisionally: the
         * following read-only checks require zero fault, speed, target and
         * torque before step 9 sends 06 and step 10 verifies shutdown. */
        if (g_hub.step == 0U && (v & 0xD0AFD0AFU) != 0x10001000U &&
            (v & 0xD0AFD0AFU) != 0x10211021U &&
            (v & 0xD0AFD0AFU) != 0x10071007U) hub_fail(HE_VALUE, n, now);
        else if (g_hub.step == 8U && v != 3U && v != 4U) hub_fail(HE_VALUE, n, now);
        else if (!op->write && (v & op->mask) != op->expected) hub_fail(HE_VALUE, n, now);
        else if (g_hub.step == 0U) {
            if ((v & 0xD0AFD0AFU) == 0x10071007U) hub.recover |= 1U << n;
            else hub.recover &= ~(1U << n);
            if (n == 0U) hub.node = 1;
            else { hub.node = 0; ++g_hub.step; }
        }
        else if (g_hub.step == 9U && ((hub.recover >> n) & 1U)) {
            hub.recover &= ~(1U << n);
        }
        else if (n == 0U) hub.node = 1;
        else {
            hub.node = 0;
            if (++g_hub.step == N_HUB_CHECKS) { g_hub.step = 0; g_hub.state = HUB_ENABLE; }
        }
        break;
    case HUB_ENABLE:
        op = &hub_enable[g_hub.step];
        if (!op->write && (v & op->mask) != op->expected) hub_fail(HE_VALUE, n, now);
        else if (n == 0U) hub.node = 1;
        else {
            hub.node = 0;
            if (++g_hub.step == N_HUB_ENABLE) {
                g_hub.step = 0;
                hub.phase = 0;
                hub.watch = 0;
                hub.cycle_at = now - HUB_CYCLE_MS;
                hub.ramp_at = now;
                hub_left_milli = 0;
                hub_right_milli = 0;
                g_hub.state = HUB_RUN;
            }
        }
        break;
    case HUB_RUN:
        if (hub.phase <= 2U) { ++hub.phase; break; }
        if ((v & hub.mask) != hub.expected) hub_fail(HE_VALUE, n, now);
        /* 606C is in 0.1 rpm; fault if sampled feedback exceeds the motor limit. */
        else if ((hub.watch % 4U) >= 2U &&
                 (magnitude((int32_t)v) > (uint32_t)(g_steer.active.hub_rpm * 12) ||
                  magnitude((int32_t)v) > HUB_MAX_RPM * 10U)) hub_fail(HE_SPEED, n, now);
        else {
            hub.watch = (hub.watch + 1U) % 8U;
            hub.phase = 0;
            ++g_hub.cycles;
        }
        break;
    case HUB_STOP:
        if (g_hub.step < 2U) {
            if (++g_hub.step == 2U) {
                /* Another step of the ramp, or the zero target is out: from now
                 * the wheels have 2.5 s to stand. */
                if (hub_left_milli || hub_right_milli) g_hub.step = 0;
                else { hub.watch = 0; hub.moving = 0; hub.stop_at = now; }
            }
        } else if (g_hub.step == 2U) {
            if (magnitude((int32_t)v) > HUB_STILL) hub.moving = 1;
            if (++hub.watch == 4U) {
                /* Release the wheels only once all four stand; wheels that still turn
                 * after 2.5 s get the quick stop instead. */
                if (!hub.moving) g_hub.step = 3;
                else if (now - hub.stop_at > 2500U) { hub_fail(HE_STOP, n, now); break; }
                hub.watch = 0;
                hub.moving = 0;
            }
        } else if (g_hub.step < 5U) {
            if (++g_hub.step == 5U) hub.stop_at = now;
        } else if ((v & 0x80AF80AFU) == 0x00210021U && ++g_hub.step == 7U) {
            hub.risk = 0;
            g_hub.step = 0;
            g_hub.state = HUB_OFF;
        }
        break;
    default: break;
    }
}

static void hub_answer(uint32_t n, uint8_t command, uint32_t ok, uint32_t v, uint32_t now)
{
    if (ok) {
        hub.seen[n] = 1;
        if (!sdo.write) {
            if (sdo.index == 0x6041U) g_hub.status[n] = v;
            else if (sdo.index == 0x603FU) g_hub.fault[n] = v;
            else if (sdo.index == 0x606CU && (sdo.sub == 1U || sdo.sub == 2U)) {
                g_hub.speed[n][sdo.sub - 1U] = (int32_t)v;
                hub.speed_ms[n][sdo.sub - 1U] = now;
            }
            g_hub.seen_ms[n] = now;
        }
    }
    if (sdo.diag == 2U) {
        lock_clear_reply(STEER_AXES + n, ok, v, now);
        return;
    }
    if (sdo.diag) {
        /* Locked, yet a channel still reads as enabled: stop that drive again,
         * twice at most, then leave it alone so that its own 500 ms
         * loss-of-communication protection can act. */
        if (ok && sdo.index == 0x6041U && hub.risk &&
            ((v & 0x6FU) == 0x27U || ((v >> 16) & 0x6FU) == 0x27U)) {
            if (hub.retry[n] < 2U) {
                ++hub.retry[n];
                stop_queue |= 0x50U << n;
                /* Look at the same drive again straight afterwards. */
                diag_axis = STEER_AXES + n;
                diag_step = 0;
            } else hub.quiet[n] = 1;
        }
        return;
    }
    if (sdo.stale) return;
    g_hub.last_reply = v;
    if (!ok) {
        g_hub.abort_code = command == 0x80U ? v : 0U;
        hub_fail(HE_SDO, n, now);
        return;
    }
    hub_reply(n, v, now);
}

static void sdo_reply(uint32_t a, uint8_t command, uint32_t v, uint32_t now)
{
    uint32_t width, ok = 1;
    if (sdo.write) ok = command == 0x60U;
    else if (command == 0x43U || command == 0x47U || command == 0x4BU || command == 0x4FU) {
        width = 4U - (((uint32_t)command >> 2) & 3U);
        if (sdo.width && sdo.width != width) ok = 0;
        else if (width < 4U) v &= (1UL << (width * 8U)) - 1U;
    } else ok = 0;
    if (a >= STEER_AXES) {
        hub_answer(a - STEER_AXES, command, ok, v, now);
        return;
    }
    if (sdo.diag == 2U) {
        lock_clear_reply(a, ok, v, now);
        return;
    }
    if (sdo.diag == 3U) {
        abs_reply(a, ok, v, now);
        return;
    }
    if (sdo.diag) {
        if (!ok) return;
        if (sdo.index == 0x6041U) g_axis[a].statusword = v;
        else if (sdo.index == 0x603FU) g_axis[a].fault_code = v;
        else if (sdo.index == 0x6063U) {
            g_axis[a].position = (int32_t)v;
            ctl[a].position_ms = now;
        }
        else g_axis[a].inputs = v;
        g_axis[a].last_ms = now;
        return;
    }
    if (sdo.stale) return;
    if (!ok) {
        g_axis[a].abort_code = command == 0x80U ? v : 0U;
        evidence(a, v, 0);
        axis_fail(a, X_SDO, E_SDO, now);
        return;
    }
    axis_reply(a, v, now);
}

static void node_state(uint32_t a, uint8_t value, uint32_t now)
{
    uint32_t n = value & 0x7FU;
    if (value == 0U) {
        /* Boot-up: the drive restarted, so its position reference is gone. */
        ctl[a].origin_valid = 0;
        ctl[a].end_known = 0;
        ctl[a].homed = 0;
        if ((g_steer.state == G_PREP || g_steer.state == G_HOME || g_steer.state == G_RUN ||
             g_steer.state == G_STOP) &&
            g_axis[a].phase != AX_OFF && g_axis[a].phase != AX_EXCLUDED)
            axis_fail(a, X_NMT, E_REBOOT, now);
        return;
    }
    if (n != 4U && n != 5U && n != 127U) return;
    g_axis[a].nmt_state = n;
    ctl[a].nmt_valid = 1;
}

static void receive(uint32_t now)
{
    while (HAL_FDCAN_GetRxFifoFillLevel(&hFDCan, FDCAN_RX_FIFO0)) {
        FDCAN_RxHeaderTypeDef h = {0};
        uint8_t d[8] = {0};
        uint32_t a, v;
        if (HAL_FDCAN_GetRxMessage(&hFDCan, FDCAN_RX_FIFO0, &h, d) != HAL_OK) {
            if (g_steer.state == G_PREP || g_steer.state == G_HOME || g_steer.state == G_RUN ||
                g_steer.state == G_STOP) lock(E_CAN, 0, now);
            return;
        }
        ++g_probe.rx_frames;
        if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN) continue;
        if (h.Identifier >= 0x701U && h.Identifier <= 0x704U) {
            if (h.DataLength == FDCAN_DLC_BYTES_1) node_state(h.Identifier - 0x701U, d[0], now);
            continue;
        }
        if (h.Identifier < 0x581U || h.Identifier > 0x586U ||
            h.DataLength != FDCAN_DLC_BYTES_8) continue;
        a = h.Identifier - 0x581U;
        if (!sdo.active || sdo.axis != a || d[1] != (uint8_t)sdo.index ||
            d[2] != (uint8_t)(sdo.index >> 8) || d[3] != sdo.sub) {
            ++g_steer.unexpected;
            continue;
        }
        sdo.active = 0;
        if (a < STEER_AXES) ctl[a].seen = 1;
        v = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) |
            ((uint32_t)d[7] << 24);
        sdo_reply(a, d[0], v, now);
    }
}

static void send(const Frame *f, uint32_t now)
{
    FDCAN_TxHeaderTypeDef h = {0};
    uint8_t d[8];
    uint32_t i;
    for (i = 0; i < 8U; i++) d[i] = f->data[i];
    h.Identifier = f->id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = f->remote ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    h.DataLength = f->length == 8U ? FDCAN_DLC_BYTES_8 :
                   f->length == 2U ? FDCAN_DLC_BYTES_2 :
                   f->length == 1U ? FDCAN_DLC_BYTES_1 : FDCAN_DLC_BYTES_0;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hFDCan, &h, d) != HAL_OK) {
        ++g_probe.tx_failed;
        lock(E_CAN, 0, now);
    } else ++g_probe.tx_queued;
}

static void arm(uint32_t now)
{
    uint32_t a, bad;
    AxisCtl *c;
    g_steer.active.range_units = g_steer_cfg.range_units;
    g_steer.active.speed_units = g_steer_cfg.speed_units;
    g_steer.active.axis_mask = g_steer_cfg.axis_mask;
    g_steer.active.invert_mask = g_steer_cfg.invert_mask;
    g_steer.active.hold = g_steer_cfg.hold;
    g_steer.active.end_positive_mask = g_steer_cfg.end_positive_mask;
    g_steer.active.home_mask = g_steer_cfg.home_mask;
    /* Absolute encoders replaced the origin sensors.  Normal operation never
     * enters the legacy sensor-search state. */
    g_steer.active.home_mask = 0U;
    g_steer.active.home_speed_units = g_steer_cfg.home_speed_units;
    g_steer.active.home_travel_units = g_steer_cfg.home_travel_units;
    for (a = 0; a < STEER_AXES; a++)
        g_steer.active.home_offset_units[a] = g_steer_cfg.home_offset_units[a];
    g_steer.active.hub_on = g_steer_cfg.hub_on;
    g_steer.active.hub_rpm = g_steer_cfg.hub_rpm;
    g_steer.active.home_span_units = g_steer_cfg.home_span_units;
    g_steer.active.spin_units = g_steer_cfg.spin_units;
    g_steer.active.spin_rpm = g_steer_cfg.spin_rpm;
    g_steer.active.accel_units = g_steer_cfg.accel_units;
    g_steer.active.hub_accel = g_steer_cfg.hub_accel;
    g_steer.active.hub_decel = g_steer_cfg.hub_decel;
    g_steer.active.car = g_steer_cfg.car;
    g_steer.active.steer_ff = g_steer_cfg.steer_ff;
    if (jog3.active) {
        g_steer.active.range_units = jog3.remote ? JOG_REMOTE_RANGE_UNITS : STEER_SOFT_LIMIT_UNITS;
        g_steer.active.speed_units = JOG_SPEED_UNITS;
        g_steer.active.axis_mask = 1U << 2;
        g_steer.active.invert_mask = 0;
        g_steer.active.hold = 0;
        g_steer.active.home_mask = 0;
        g_steer.active.hub_on = 0;
        g_steer.active.spin_units = 0;
        g_steer.active.accel_units = 13889U;
        g_steer.active.car = 0;
    }
    g_steer.error = 0;
    g_steer.error_node = 0;
    bad = g_steer.active.range_units < 20 ||
          g_steer.active.range_units > (jog3.remote ? JOG_REMOTE_RANGE_UNITS : STEER_SOFT_LIMIT_UNITS) ||
          g_steer.active.speed_units < 50U || g_steer.active.speed_units > SPEED_LIMIT ||
          (g_steer.active.axis_mask & ~0x0FU) ||
          (g_steer.active.invert_mask & ~0x0FU) || g_steer.active.hold > 1U ||
          (g_steer.active.end_positive_mask & ~0x0FU) || (g_steer.active.home_mask & ~0x0FU) ||
          g_steer.active.hub_on > 1U || g_steer.active.hub_rpm < 1 || g_steer.active.hub_rpm > HUB_COMMAND_MAX_RPM ||
          (!g_steer.active.axis_mask && !g_steer.active.hub_on) ||
          g_steer.active.home_span_units < 1389 || g_steer.active.home_span_units > 500000 ||
          g_steer.active.spin_units < 0 || g_steer.active.spin_units > STEER_SOFT_LIMIT_UNITS ||
          g_steer.active.spin_rpm < 1 || g_steer.active.spin_rpm > HUB_COMMAND_MAX_RPM ||
          /* 10 to 1350 degrees/s2 at the wheel; the wheels 10 to 600 rpm/s, and a
           * stop from the top speed has to fit into the time a stop may take. */
          g_steer.active.accel_units < 13889U || g_steer.active.accel_units > ACCEL_LIMIT ||
          g_steer.active.hub_accel < 10 || g_steer.active.hub_accel > 600 ||
          g_steer.active.hub_decel < 50 || g_steer.active.hub_decel > 600 ||
          g_steer.active.car > 1U || g_steer.active.steer_ff < -2000 || g_steer.active.steer_ff > 2000;
    if (g_steer.active.home_mask) {
        /* One degree to a full turn at the wheel. */
        if (g_steer.active.home_speed_units < 50U || g_steer.active.home_speed_units > 25000U ||
            g_steer.active.home_travel_units < 1389 || g_steer.active.home_travel_units > 500000)
            bad = 1;
        for (a = 0; a < STEER_AXES; a++)
            if (((g_steer.active.home_mask >> a) & 1U) &&
                (g_steer.active.home_offset_units[a] < 1389 ||
                 g_steer.active.home_offset_units[a] > 500000 ||
                 /* The centre has to lie inside the allowed span. */
                 g_steer.active.home_offset_units[a] >= g_steer.active.home_span_units)) bad = 1;
    }
    if (bad) {
        lock(E_CONFIG, 0, now);
        return;
    }
    range_counts = to_counts(g_steer.active.range_units);
    /* The car model places four wheels; with fewer axes in use each keeps the one common angle. */
    if (g_steer.active.axis_mask != 0x0FU) g_steer.active.car = 0;
    /* Hold mode can use fine steps: a centred stick freezes the demand. */
    step_min = g_steer.active.hold ? 278 : g_steer.active.range_units / 50;
    if (step_min > g_steer.active.range_units / 4) step_min = g_steer.active.range_units / 4;
    if (step_min < 20) step_min = 20;
    if (jog3.active) step_min = jog3.remote ? JOG_STEP_UNITS : 1;
    /* At full search speed the sensor may go unread for this long, no more. */
    home_stale = HOME_UNREAD_UNITS * 1000U / g_steer.active.home_speed_units;
    if (home_stale > 140U) home_stale = 140U;
    if (home_stale < 30U) home_stale = 30U;
    /* Twice the longest possible search and return, plus a minute. */
    home_limit = 60000U + ((uint32_t)(g_steer.active.home_travel_units + HOME_BACKOFF_UNITS) /
                           g_steer.active.home_speed_units +
                           1000000U / g_steer.active.speed_units) * 2000U;
    for (a = 0; a < STEER_AXES; a++) {
        c = &ctl[a];
        /* Every maintenance session is relative to where node 3 stands now.
         * Never reuse the previous session's origin or a saved vehicle zero. */
        if (jog3.active && a == 2U) {
            c->origin_valid = 0U;
            c->homed = 0U;
            c->end_known = 0U;
            c->end_dir = 0;
            c->end_units = 0;
            c->far_units = 0;
        }
        g_axis[a] = zero_axis;
        g_axis[a].end_known = c->end_known;
        g_axis[a].end_dir = c->end_dir;
        g_axis[a].end_units = c->end_units;
        g_axis[a].far_units = c->far_units;
        g_axis[a].homed = c->homed;
        c->item = 0; c->readback = 0; c->enabled_sent = 0; c->consumer_set = 0; c->assume_end = 0;
        c->nmt_valid = 0; c->move = M_IDLE; c->monitor = 0; c->settled = 0;
        c->home = H_NONE;
        c->sampled = 0;
        c->asked = Q_STATUS;
        c->input_ms = now;
        c->input_limit = HOME_START_MS;
        c->speed = g_steer.active.speed_units;
        c->quick = stop_decel(c->speed);
        c->envelope = (uint32_t)range_counts + RANGE_SLACK_COUNTS;
        c->last_tx = now - 10U;
        car_units[a] = 0;
        car_share[a] = 1000;
        car_roll[a] = 0;
        if ((g_steer.active.axis_mask >> a) & 1U) {
            g_axis[a].phase = AX_PREP;
            go(a, P_MODE, now);
        }
    }
    sdo.active = 0;
    g_hub.state = HUB_OFF;
    g_hub.error = 0;
    g_hub.error_node = 0;
    g_hub.step = 0;
    g_hub.abort_code = 0;
    g_hub.released = 0;
    g_hub.left_rpm = 0;
    g_hub.right_rpm = 0;
    hub_left_milli = 0;
    hub_right_milli = 0;
    hub.node = 0;
    hub.risk = 0;
    hub.phase = 0;
    hub.watch = 0;
    hub.idle = 0;
    g_steer.spin = SP_OFF;
    g_steer.ready_mask = 0;
    g_steer.excluded_mask = 0;
    g_steer.demand_units = 0;
    g_steer.heartbeat_on = 1;
    last_hb = now - 100U;
    prep_at = now;
    ++g_steer.arm_count;
    g_steer.state = G_PREP;
}

/* Operator stop: quick stop, disable, remove our heartbeat consumer, then wait
 * for a fresh stop -> permit edge. The stick centre is kept for the next arming.
 * The wheel drives get a zero target and, once the wheels stand, 06. */
static void begin_stop(uint32_t now)
{
    uint32_t a;
    g_steer.stop_state = g_steer.state;
    g_steer.stop_permit = permit_seen;
    g_steer.state = G_STOP;
    g_steer.demand_units = 0;
    stop_at = now;
    if (sdo.active) sdo.stale = 1;
    for (a = 0; a < STEER_AXES; a++) {
        /* The steering stops: nothing more to roll with it. Each wheel keeps its
         * share of the speed while the wheels slow down. */
        car_roll[a] = 0;
        if (ctl[a].enabled_sent) { g_axis[a].phase = AX_STOP; go(a, T_QUICK, now); }
        else if (ctl[a].consumer_set) { g_axis[a].phase = AX_STOP; go(a, T_CONSUMER, now); }
        else if (g_axis[a].phase != AX_EXCLUDED) g_axis[a].phase = AX_OFF;
    }
    if (hub.risk) {
        /* Enabled wheels are slowed down by the stop sequence itself. */
        if (g_hub.state != HUB_STOP) {
            g_hub.state = HUB_STOP;
            g_hub.step = 0;
            hub.stop_at = now;
        }
    } else {
        hub_left_milli = 0;
        hub_right_milli = 0;
        g_hub.left_rpm = 0;
        g_hub.right_rpm = 0;
        if (g_hub.state != HUB_OUT) g_hub.state = HUB_OFF;
    }
}

static void lock_clear_fail(void)
{
    g_steer.heartbeat_on = 0;
    lock_clear.active = 0;
    lock_clear.request = 0;
    lock_clear.step = 0;
}

static void lock_clear_done(uint32_t now)
{
    uint32_t a;
    g_steer.error = 0;
    g_steer.error_node = 0;
    g_hub.error = 0;
    g_hub.error_node = 0;
    g_hub.state = HUB_OFF;
    g_hub.step = 0;
    g_hub.abort_code = 0;
    g_hub.left_rpm = 0;
    g_hub.right_rpm = 0;
    hub_left_milli = 0;
    hub_right_milli = 0;
    hub.risk = 0;
    hub.phase = 0;
    hub.watch = 0;
    hub.idle = 0;
    stop_queue = 0;
    sdo.active = 0;
    sdo.diag = 0;
    lock_clear.active = 0;
    lock_clear.request = 0;
    lock_clear.step = 0;
    for (a = 0; a < STEER_AXES; a++) if (g_axis[a].phase != AX_EXCLUDED) g_axis[a].phase = AX_OFF;
    g_steer.heartbeat_on = 0;
    jog3.active = 0;
    jog3.stop = 0;
    jog3.request = 0;
    jog3.remote = 0;
    safe_started = 0;
    safe_since = now;
    g_steer.state = G_WAIT_SAFE;
}

static void lock_clear_request(Frame *f, uint32_t node, uint16_t index, uint8_t sub,
                               uint32_t write, uint32_t width, uint32_t value, uint32_t now)
{
    request(f, node, index, sub, write, width, value, now);
    sdo.diag = 2U;
}

static int lock_clear_next(uint32_t now, Frame *f)
{
    uint32_t n = lock_clear.node;
    if (n >= STEER_AXES + HUB_NODES) {
        lock_clear_done(now);
        return 0;
    }
    if (lock_clear.step == LC_READ_BEFORE) {
        lock_clear_request(f, n, 0x603F, 0, 0, n < STEER_AXES ? 2U : 4U, 0, now);
        return 1;
    }
    if (lock_clear.step == LC_RESET80) {
        lock_clear_request(f, n, 0x6040, 0, 1, 2, 0x80, now);
        return 1;
    }
    if (lock_clear.step == LC_RESET0 && n < STEER_AXES) {
        lock_clear_request(f, n, 0x6040, 0, 1, 2, 0, now);
        return 1;
    }
    if (lock_clear.step == LC_REMOVE_CONSUMER && n < STEER_AXES) {
        /* The recovery heartbeat is temporary. Remove its consumer before
         * stopping it, otherwise the drive raises 8130 again 500 ms later. */
        lock_clear_request(f, n, 0x1016, 1, 1, 4, 0, now);
        return 1;
    }
    lock_clear_request(f, n, 0x603F, 0, 0, n < STEER_AXES ? 2U : 4U, 0, now);
    return 1;
}

static void lock_clear_reply(uint32_t a, uint32_t ok, uint32_t value, uint32_t now)
{
    if (!lock_clear.active || a != lock_clear.node || !ok) {
        lock_clear_fail();
        return;
    }
    if (lock_clear.step == LC_READ_AFTER && value != 0U) {
        lock_clear_fail();
        return;
    }
    if (lock_clear.step == LC_RESET80) lock_clear.step = (a < STEER_AXES) ? LC_RESET0 : LC_READ_AFTER;
    else if (lock_clear.step == LC_READ_AFTER && a < STEER_AXES) {
        lock_clear.step = LC_REMOVE_CONSUMER;
    } else if (lock_clear.step == LC_READ_AFTER || lock_clear.step == LC_REMOVE_CONSUMER) {
        if (a < STEER_AXES) ctl[a].consumer_set = 0;
        lock_clear.step = LC_READ_BEFORE;
        ++lock_clear.node;
        if (lock_clear.node >= STEER_AXES + HUB_NODES) lock_clear_done(now);
    } else ++lock_clear.step;
}

static uint32_t busy_phase(uint32_t phase)
{
    uint32_t a;
    for (a = 0; a < STEER_AXES; a++) if (g_axis[a].phase == phase) return 1;
    return 0;
}

/* Car model: how tight a curve each way the steering limits of the axes in
 * service allow. Angles here are at the wheel, left positive. */
static void car_limits(void)
{
    float low[STEER_AXES], high[STEER_AXES];
    uint32_t a;
    int32_t lo, hi;
    for (a = 0; a < STEER_AXES; a++) {
        if (g_axis[a].phase != AX_RUN) {
            low[a] = -90.0f;
            high[a] = 90.0f;
            continue;
        }
        lo = limited(a, -1000000);
        hi = limited(a, 1000000);
        /* An inverted node's positive direction is to the left. */
        if ((g_steer.active.invert_mask >> a) & 1U) {
            low[a] = (float)lo / UNITS_PER_DEGREE;
            high[a] = (float)hi / UNITS_PER_DEGREE;
        } else {
            low[a] = (float)-hi / UNITS_PER_DEGREE;
            high[a] = (float)-lo / UNITS_PER_DEGREE;
        }
    }
    car_left = car_curvature_limit(low, high, 1);
    car_right = car_curvature_limit(low, high, 0);
}

/* Crab translation, once a millisecond while running.  The right stick is a
 * two-dimensional velocity vector: CH1 is lateral and CH3 is longitudinal.
 * All four modules remain parallel and all four wheels run at one speed. */
static void car_poll(uint32_t now, int32_t lateral)
{
    float angle;
    uint32_t a, batch_ready = 1U, candidate_stable;
    int32_t forward, magnitude_stick, units, target, direction = 1;
    if (now == car_at) return;
    car_at = now;
    if (g_steer.spin != SP_OFF) {
        for (a = 0; a < STEER_AXES; a++) car_share[a] = 1000;
        crab_speed = 0;
        return;
    }
    forward = hub_stick(hub.drive);
    /* The transmitter's gimbal couples CH3 into a full-left CH1 movement
     * (observed CH3 1585..1614). Treat that small orthogonal component as
     * mechanical cross-talk only near a lateral endpoint, so a requested
     * sideways move reaches exactly 90 degrees. Deliberate diagonals remain. */
    if (magnitude(lateral) >= CRAB_SIDE_SNAP &&
        magnitude(forward) <= CRAB_CROSSTALK_MAX) forward = 0;
    if (lateral == 0 && forward == 0) {
        /* Releasing the right stick stops translation but keeps the last
         * common wheel direction.  This avoids an unnecessary return to
         * straight between consecutive crab movements. */
        for (a = 0; a < STEER_AXES; a++) {
            car_share[a] = 1000;
            car_roll[a] = 0;
        }
        crab_speed = 0;
        return;
    } else {
        angle = atan2f((float)lateral, (float)forward) * 57.29577951f;
        magnitude_stick = (int32_t)sqrtf((float)(lateral * lateral + forward * forward));
        if (magnitude_stick > 500) magnitude_stick = 500;
        /* Select the equivalent direction inside the immutable +/-90 degree
         * envelope and reverse wheel rotation for the rear half-plane. */
        if (angle > 90.0f) { angle -= 180.0f; direction = -1; }
        else if (angle <= -90.0f) {
            /* -90 and +90 describe the same wheel axis. Canonicalize the
             * boundary to +90 and reverse the hubs, so switching directly
             * between full left and full right does not steer through 180
             * degrees. The same angle/reversal rule already handles every
             * other pair of opposite translation vectors. */
            angle += 180.0f;
            direction = -1;
        }
    }
    units = (int32_t)(angle * UNITS_PER_DEGREE + (angle < 0.0f ? -0.5f : 0.5f));
    /* A fast reversal passes through arbitrary intermediate ADC ratios. Do not
     * turn those brief samples into steering moves: accept a new wheel-axis
     * angle only after it stays inside the two-degree jitter band briefly.
     * Hub direction remains immediate for the shortest opposite-vector move. */
    if (magnitude(units - crab_candidate) >= CRAB_ANGLE_STEP_UNITS) {
        crab_candidate = units;
        crab_candidate_at = now;
    }
    candidate_stable = now - crab_candidate_at >= CRAB_TARGET_STABLE_MS;
    /* A single SDO transaction is in flight at a time. Freeze the common
     * crab-angle snapshot until every axis has completed the previous batch;
     * otherwise the axes can sample different joystick angles while their
     * target-position writes are being sent in turn. */
    for (a = 0; a < STEER_AXES; a++)
        if (g_axis[a].phase == AX_RUN && ctl[a].move != M_IDLE) batch_ready = 0U;
    for (a = 0; a < STEER_AXES; a++) {
        target = ((g_steer.active.invert_mask >> a) & 1U) ? crab_candidate : -crab_candidate;
        /* A diagonal stick's two ADC channels do not move in perfect lockstep.
         * Hold the last common angle through small ratio changes, but always
         * accept exact straight ahead when the stick is released. */
        if (batch_ready && candidate_stable &&
            (magnitude_stick == 0 || magnitude(target - car_units[a]) >= CRAB_ANGLE_STEP_UNITS))
            car_units[a] = target;
        car_share[a] = 1000;
        car_roll[a] = 0;
    }
    crab_speed = magnitude_stick * direction;
    g_steer.demand_units = units;
}

/* The stick takes over only when every axis is where it should start from. */
static void start_run(uint32_t now)
{
    uint32_t a;
    /* A fresh normal permit always starts straight.  Do not let curvature or
     * per-wheel targets sampled during a previous run or during preparation
     * become the first relative-position commands after the drives enable. */
    if (!jog3.active) {
        g_steer.demand_units = 0;
        for (a = 0; a < STEER_AXES; a++) {
            car_units[a] = 0;
            car_share[a] = 1000;
            car_roll[a] = 0;
        }
        crab_candidate = 0;
        crab_candidate_at = now;
        crab_speed = 0;
        /* Keep straight through a short, centred settling window after all
         * drives enable.  A control deflection in this window cancels the
         * permit cycle instead of becoming the first relative move. */
        run_accept_at = now + 500U;
    } else run_accept_at = now;
    /* Hold mode starts from where each axis already is. */
    for (a = 0; a < STEER_AXES; a++) ctl[a].start_units = g_axis[a].command_units;
    if (g_steer.active.car) car_limits();
    demand_milli = 0;
    demand_at = now;
    push_dir = 0;
    /* Stopped while the wheels stood in the X: straight ahead first. */
    g_steer.spin = (spin_dirty & g_steer.ready_mask) ? SP_RETURN : SP_OFF;
    /* The wheels are only driven with every chosen steering axis in service, and
     * not while a wheel that is out of service may still stand in the X. */
    if (g_steer.active.hub_on) {
        if (g_steer.ready_mask == g_steer.active.axis_mask && !(spin_dirty & ~g_steer.ready_mask))
            g_hub.state = HUB_WAIT;
        else {
            g_hub.error = HE_STEER;
            g_hub.state = HUB_OUT;
        }
    }
    g_steer.state = G_RUN;
    if (jog3.active) jog3.last_command = now;
}

/* Centre finding, one axis: a single run towards the sensor, a quick stop on
 * it, then at working speed: away in one-degree moves until it is off, back in
 * half-degree moves until it is on, off again in small steps to the point
 * where it releases, and from there to the centre. Each of the short moves is
 * chosen here, with the axis standing and the sensor read there. */
static void home_step(uint32_t a, uint32_t now)
{
    volatile SteerAxis *x = &g_axis[a];
    AxisCtl *c = &ctl[a];
    /* Nothing to steer while the axis stops on its sensor and is enabled again. */
    if (x->phase != AX_RUN) return;
    if (c->home == H_SEEK && c->move >= M_START) {
        /* Under way towards the mechanical end, from the moment the start command
         * left: the sensor has to be read all the time. */
        if (now - c->input_ms > c->input_limit) lock(E_HOME, a + 1U, now);
        return;
    }
    if (c->move != M_IDLE || !c->sampled) return;
    switch (c->home) {
    case H_SEEK:
        if (x->home_active) {
            /* Already on it, for instance since waiting for the other axes. */
            c->home = H_BACKOFF;
            c->home_top = x->command_units;
            c->home_from = x->command_units;
            c->home_goal = x->command_units;
        } else if (x->command_units >= g_steer.active.home_travel_units) lock(E_HOME, a + 1U, now);
        else c->home_goal = g_steer.active.home_travel_units;
        break;
    case H_BACKOFF:
        if (!x->home_active) {
            c->home = H_NEAR;
            c->home_goal = x->command_units;
        } else if (c->home_from - x->command_units >= HOME_BACKOFF_UNITS) lock(E_HOME, a + 1U, now);
        else c->home_goal = x->command_units - HOME_RETREAT_UNITS;
        break;
    case H_NEAR:
        if (x->home_active) {
            c->home = H_CREEP;
            c->home_from = x->command_units;
            c->home_goal = x->command_units;
        /* It was on where the retreat began, so it must come on again by there. */
        } else if (x->command_units >= c->home_top + 2 * HOME_RETREAT_UNITS) lock(E_HOME, a + 1U, now);
        else c->home_goal = x->command_units + HOME_NEAR_UNITS;
        break;
    case H_CREEP:
        if (!x->home_active) home_found(a);
        else if (c->home_from - x->command_units >= HOME_SLACK_UNITS) lock(E_HOME, a + 1U, now);
        else c->home_goal = x->command_units - HOME_CREEP_UNITS;
        break;
    case H_RETURN:
        if (x->command_units == 0) {
            c->home = H_NONE;
            c->homed = 1;
            x->homed = 1;
            c->envelope = (uint32_t)range_counts + RANGE_SLACK_COUNTS;
        }
        break;
    default: break;
    }
    x->home_state = c->home;
}

/* Turning on the spot. The left stick alone, from rest: steer into the X, only
 * then let the wheels run against each other; when the stick is released stop
 * the wheels, only then steer back to straight ahead. Meanwhile the steering
 * stick and the drive stick do nothing. */
static void spin_poll(uint32_t now)
{
    uint32_t a;
    int32_t turn = hub_stick(hub.turn), drive = hub_stick(hub.drive);
    switch (g_steer.spin) {
    case SP_OFF:
        if (turn != 0 && drive == 0 && stick(g_rc.steer) == 0 &&
            g_steer.active.spin_units && g_steer.ready_mask == 0x0FU &&
            g_hub.state == HUB_RUN && g_hub.released && wheels_at_rest(now)) {
            spin_dirty = 0x0FU;
            g_steer.spin = SP_ALIGN;
        }
        break;
    case SP_ALIGN:
        if (turn == 0) g_steer.spin = SP_RETURN;
        else if (g_hub.state == HUB_RUN && steer_at(1, now)) g_steer.spin = SP_SPIN;
        break;
    case SP_SPIN:
        if (turn == 0) {
            spin_at = now;
            g_steer.spin = SP_STOP;
        /* A wheel no longer stands in the X: the wheels stop until it does. */
        } else if (!steer_at(1, now)) g_steer.spin = SP_ALIGN;
        break;
    case SP_STOP:
        if (turn != 0 && steer_at(1, now)) g_steer.spin = SP_SPIN;
        else if (wheels_at_rest(now)) g_steer.spin = SP_RETURN;
        /* Three seconds from the zero command; wheels that do not come to rest
         * get the quick stop, as at a switch stop. */
        else if (!hub.idle) spin_at = now;
        else if (now - spin_at > 3000U) hub_fail(HE_STOP, 0, now);
        break;
    default:
        /* Straight ahead must be reachable; if a limit says otherwise the
         * centre cannot be trusted. */
        for (a = 0; a < STEER_AXES; a++)
            if (g_axis[a].phase == AX_RUN && limited(a, 0) != 0) {
                lock(E_HOME, a + 1U, now);
                return;
            }
        if (!steer_at(0, now)) break;
        /* The steering stick takes over again from straight ahead. */
        for (a = 0; a < STEER_AXES; a++) ctl[a].start_units = g_axis[a].command_units;
        demand_milli = 0;
        demand_at = now;
        push_dir = 0;
        g_steer.demand_units = 0;
        spin_dirty &= ~g_steer.ready_mask;
        g_steer.spin = SP_OFF;
        break;
    }
}

void Probe_Poll(void)
{
    static const uint16_t diag_ids[4] = {0x6041, 0x603F, 0x6063, 0x60FD};
    /* When locked: wheel-drive quick stops first, steering next, zero targets last. */
    static const uint8_t stop_order[8] = {4, 5, 0, 1, 2, 3, 6, 7};
    uint32_t now, primask, last, frames, permit, steer, drive, turn, link, centred, a, i, found = 0;
    int32_t low, high;
    FDCAN_ProtocolStatusTypeDef ps = {0};
    Frame f = {0};
    int32_t s, target, furthest = 0;
    primask = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    last = g_rc.last_frame_ms;
    frames = g_rc.frames;
    permit = g_rc.permit;
    steer = g_rc.steer;
    drive = g_rc.drive;
    turn = g_rc.turn;
    if (!primask) __enable_irq();
    /* A single corrupt frame is tolerated; 100 ms without a good one is not. */
    link = frames && now - last < 100U;
    permit_seen = permit;
    rc_age = frames ? now - last : 0xFFFFFFFFU;
    g_probe.loop_ms = now;
    g_steer.version = FIRMWARE_VERSION;
    receive(now);
    if (HAL_FDCAN_GetProtocolStatus(&hFDCan, &ps) != HAL_OK) ps.BusOff = 1;
    g_probe.bus_off = ps.BusOff;
    if (ps.BusOff && (g_steer.state == G_PREP || g_steer.state == G_HOME ||
                      g_steer.state == G_RUN || g_steer.state == G_STOP)) lock(E_CAN, 0, now);
    s = stick((uint16_t)steer);
    hub.drive = (uint16_t)drive;
    hub.turn = (uint16_t)turn;
    centred = s == 0 && hub_stick(hub.drive) == 0 && hub_stick(hub.turn) == 0;
    switch (g_steer.state) {
    case G_WAIT_SAFE:
        if (link && permit <= 1200U && centred) {
            if (!safe_started) { safe_started = 1; safe_since = now; }
            if (now - safe_since >= 500U) g_steer.state = G_WAIT_ARM;
        } else safe_started = 0;
        break;
    case G_WAIT_ARM:
        if (!link || (permit > 1200U && permit < 1800U) || !centred) {
            safe_started = 0;
            g_steer.state = G_WAIT_SAFE;
        } else if (jog3.remote && permit >= 1800U) {
            jog3.active = 1U;
            jog3.stop = 0U;
            jog3.target_units = 0;
            jog3.last_command = now;
            arm(now);
        } else if (jog3.request) {
            jog3.active = 1U;
            jog3.stop = 0U;
            jog3.target_units = jog3.request * JOG_STEP_UNITS;
            jog3.request = 0;
            arm(now);
        } else if (permit >= 1800U) {
            /* A vehicle without saved absolute zeros must remain inert.  The
             * removed sensor-origin workflow is retained only for isolated
             * logic tests and cannot be entered by the application. */
            if (SteerCalibration_IsValid()) arm(now);
        }
        break;
    case G_PREP:
        if (!link) lock(E_RC, 0, now);
        else if (jog3.active ? (jog3.remote ? (permit < 1800U || !centred || jog3.stop)
                                           : (permit > 1200U || !centred || jog3.stop))
                             : (permit < 1800U || !centred))
            begin_stop(now);
        else if (now - prep_at > 20000U) lock(E_PREP_TIMEOUT, 0, now);
        else if (!sdo.active && !busy_phase(AX_PREP)) {
            if (g_steer.ready_mask || !g_steer.active.axis_mask) {
                for (a = 0; a < STEER_AXES; a++) if (ctl[a].home != H_NONE) found = 1;
                if (found) {
                    home_at = now;
                    g_steer.state = G_HOME;
                } else start_run(now);
            } else lock(E_NO_AXIS, 0, now);
        }
        break;
    case G_HOME:
        /* The stick is ignored until every axis has found its centre. */
        if (!link) lock(E_RC, 0, now);
        else if (permit < 1800U) begin_stop(now);
        else if (now - home_at > home_limit) lock(E_HOME, 0, now);
        else {
            for (a = 0; a < STEER_AXES && g_steer.state == G_HOME; a++) {
                if (ctl[a].home == H_NONE) continue;
                home_step(a, now);
                if (ctl[a].home != H_NONE) found = 1;
            }
            if (!found && g_steer.state == G_HOME) start_run(now);
        }
        break;
    case G_RUN:
        if (!link) lock(E_RC, 0, now);
        else if (jog3.active && (jog3.remote
                 ? (permit < 1800U || hub_stick(hub.drive) != 0 || hub_stick(hub.turn) != 0 || jog3.stop)
                 : (permit > 1200U || !centred || jog3.stop ||
                    now - jog3.last_command > JOG_TIMEOUT_MS))) begin_stop(now);
        else if (!jog3.active && (permit < 1800U || (now < run_accept_at && !centred))) begin_stop(now);
        else if (jog3.active) {
            if (jog3.remote) {
                i = now - demand_at;
                demand_at = now;
                if (i > 20U) i = 20U;
                jog3.target_units += s * (int32_t)JOG_SPEED_UNITS / 500 * (int32_t)i / 1000;
                if (jog3.target_units > JOG_REMOTE_RANGE_UNITS)
                    jog3.target_units = JOG_REMOTE_RANGE_UNITS;
                if (jog3.target_units < -JOG_REMOTE_RANGE_UNITS)
                    jog3.target_units = -JOG_REMOTE_RANGE_UNITS;
            }
            g_steer.demand_units = jog3.target_units;
        }
        else if (now < run_accept_at) {
            g_steer.demand_units = 0;
            demand_milli = 0;
            demand_at = now;
        }
        /* The installed receiver's steering channel follows the vehicle
         * convention directly.  Maintenance jog and spin use separate inputs. */
        else if (g_steer.active.car) car_poll(now, s);
        else if (g_steer.spin != SP_OFF) demand_at = now;
        else if (g_steer.active.hold) {
            /* The stick sets a turning rate below the profile speed so that the
             * bounded moves keep up; a centred stick leaves the demand alone. */
            i = now - demand_at;
            demand_at = now;
            if (i > 20U) i = 20U;
            if (s == 0 && push_dir) {
                /* Released: stop at the end of the move already under way instead of
                 * catching up with the demand, taking the axis that is furthest along. */
                for (a = 0; a < STEER_AXES; a++) {
                    if (g_axis[a].phase != AX_RUN) continue;
                    target = (ctl[a].move == M_TARGET || ctl[a].move == M_START ? ctl[a].goal
                              : g_axis[a].command_units) - ctl[a].start_units;
                    if ((g_steer.active.invert_mask >> a) & 1U) target = -target;
                    if (!found || (push_dir > 0 ? target > furthest : target < furthest)) furthest = target;
                    found = 1;
                }
                if (found) demand_milli = furthest * 1000;
            }
            push_dir = s > 0 ? 1 : s < 0 ? -1 : 0;
            demand_milli += s * (int32_t)(g_steer.active.speed_units * 3U / 5U) / 500 * (int32_t)i;
            /* No further than all axes can go together. */
            demand_limits(&low, &high);
            if (demand_milli > high * 1000) demand_milli = high * 1000;
            if (demand_milli < low * 1000) demand_milli = low * 1000;
            g_steer.demand_units = demand_milli / 1000;
        } else {
            demand_limits(&low, &high);
            target = s * g_steer.active.range_units / 500;
            g_steer.demand_units = target > high ? high : target < low ? low : target;
        }
        /* The wheel drives are prepared once the steering runs and the drive sticks rest. */
        if (g_steer.state == G_RUN && g_hub.state == HUB_WAIT &&
            hub_stick(hub.drive) == 0 && hub_stick(hub.turn) == 0) {
            g_hub.step = 0;
            hub.node = 0;
            hub.recover = 0;
            g_hub.state = HUB_PREP;
        }
        if (g_steer.state == G_RUN) spin_poll(now);
        break;
    case G_STOP:
        if (!link) lock(E_RC, 0, now);
        /* The wheels may take five seconds to slow down and 2.5 s more to stand. */
        else if (now - stop_at > 12000U) lock(E_STOP, 0, now);
        else if (!sdo.active && !busy_phase(AX_STOP) && g_hub.state != HUB_STOP) {
            g_steer.heartbeat_on = 0;
            safe_started = 0;
            ++g_steer.stop_count;
            jog3.active = 0;
            jog3.stop = 0;
            jog3.request = 0;
            jog3.remote = 0;
            g_steer.state = G_WAIT_SAFE;
        }
        break;
    case G_LOCK:
        if (!lock_clear.active) {
            if (link && permit <= 1200U && centred) lock_clear.primed = 1;
            else if (!link || !centred || (permit > 1200U && permit < 1800U)) lock_clear.primed = 0;
            if (lock_clear.primed && link && centred && permit >= 1800U) {
                lock_clear.request = 1;
                lock_clear.primed = 0;
            }
        }
        break;
    default: break;
    }
    /* Before permission, only poll the four steering drives read-only.  This
     * discovers their absolute positions for zero calibration without NMT,
     * controlword, mode, target or heartbeat-consumer writes.  A transmitter
     * that boots with permit already high remains completely silent in
     * G_WAIT_SAFE; the operator must first establish the normal stop state. */
    if (g_steer.state == G_WAIT_SAFE) return;
    if (g_steer.state == G_WAIT_ARM) {
        if (!HAL_FDCAN_GetTxFifoFreeLevel(&hFDCan)) return;
        if (sdo.active) {
            if (now - sdo.sent_at > 150U) {
                sdo.active = 0;
                ++g_steer.sdo_timeouts;
                if (sdo.diag == 3U) abs_finish(0x30U + abs_origin.node);
            }
            return;
        }
        if (abs_origin.active) {
            if (abs_next(now, &f)) send(&f, now);
            return;
        }
        if (now - diag_at < 50U) return;
        a = diag_axis % STEER_AXES;
        request(&f, a, diag_ids[diag_step & 3U], 0, 0,
                (diag_step & 3U) < 2U ? 2U : 4U, 0, now);
        sdo.diag = 1;
        diag_at = now;
        if ((++diag_step & 3U) == 0U) diag_axis = (a + 1U) % STEER_AXES;
        else diag_axis = a;
        send(&f, now);
        return;
    }
    if (!HAL_FDCAN_GetTxFifoFreeLevel(&hFDCan)) {
        if (!busy) { busy = 1; busy_since = now; }
        else if (now - busy_since > 20U) {
            HAL_FDCAN_AbortTxRequest(&hFDCan, FDCAN_TX_BUFFER0);
            busy = 0;
            lock(E_CAN, 0, now);
        }
        return;
    }
    busy = 0;
    if (g_steer.state == G_LOCK) {
        if (lock_clear.request && !lock_clear.active && !stop_queue && !sdo.active) {
            lock_clear.request = 0;
            lock_clear.active = 1;
            lock_clear.node = 0;
            lock_clear.step = LC_READ_BEFORE;
            g_steer.heartbeat_on = 1;
            last_hb = now - 100U;
        }
        if (stop_queue) {
            for (i = 0; !((stop_queue >> stop_order[i]) & 1U); i++) {}
            a = stop_order[i];
            stop_queue &= ~(1U << a);
            if (a < STEER_AXES) request(&f, a, 0x6040, 0, 1, 2, 0x0B, now);
            else if (a < STEER_AXES + HUB_NODES) request(&f, a, 0x6040, 0, 1, 2, 2, now);
            else request(&f, a - HUB_NODES, 0x60FF, 3, 1, 4, 0, now);
            sdo.active = 0;
            send(&f, now);
            return;
        }
        if (g_steer.heartbeat_on && now - last_hb >= 100U) {
            last_hb = now;
            f.id = 0x77F; f.length = 1; f.remote = 0; f.data[0] = 5;
            send(&f, now);
            return;
        }
        /* Read-only refresh of the drives that answered, for the debugger. */
        if (sdo.active) {
            if (now - sdo.sent_at > 150U) {
                sdo.active = 0;
                ++g_steer.sdo_timeouts;
                if (lock_clear.active) lock_clear_fail();
                else if (sdo.axis >= STEER_AXES) {
                    /* A wheel drive that does not answer is not asked again. */
                    hub.quiet[sdo.axis - STEER_AXES] = 1;
                }
            }
            return;
        }
        if (lock_clear.active) {
            if (lock_clear_next(now, &f)) send(&f, now);
            return;
        }
        if (now - diag_at < 50U) return;
        for (i = 0; i < STEER_AXES + HUB_NODES; i++) {
            a = (diag_axis + i) % (STEER_AXES + HUB_NODES);
            if (a < STEER_AXES ? !ctl[a].seen
                               : !hub.seen[a - STEER_AXES] || hub.quiet[a - STEER_AXES]) continue;
            if (a < STEER_AXES)
                request(&f, a, diag_ids[diag_step & 3U], 0, 0,
                        (diag_step & 3U) < 2U ? 2U : 4U, 0, now);
            else
                request(&f, a, hub_watch[diag_step & 3U].index, hub_watch[diag_step & 3U].sub,
                        0, 4, 0, now);
            sdo.diag = 1;
            diag_at = now;
            if ((++diag_step & 3U) == 0U) diag_axis = a + 1U; else diag_axis = a;
            send(&f, now);
            return;
        }
        return;
    }
    if (g_steer.heartbeat_on && now - last_hb >= 100U) {
        last_hb = now;
        f.id = 0x77F; f.length = 1; f.remote = 0; f.data[0] = 5;
        send(&f, now);
        return;
    }
    if (sdo.active) {
        if (now - sdo.sent_at > (sdo.axis < STEER_AXES ? 150U : HUB_REPLY_MS)) {
            a = sdo.axis;
            sdo.active = 0;
            ++g_steer.sdo_timeouts;
            if (a >= STEER_AXES) {
                if (!sdo.stale) hub_fail(HE_TIMEOUT, a - STEER_AXES, now);
                else if (hub.risk) lock(E_HUB, a + 1U, now);
            } else if (!sdo.stale) {
                g_axis[a].fail_index = sdo.index;
                g_axis[a].fail_sub = sdo.sub;
                axis_fail(a, X_TIMEOUT, E_TIMEOUT, now);
            } else if (ctl[a].enabled_sent || ctl[a].consumer_set) lock(E_TIMEOUT, a + 1U, now);
        }
        return;
    }
    /* One request in flight at a time, the four axes and the wheel drives in turn. */
    for (i = 0; i <= STEER_AXES; i++) {
        a = (rr + i) % (STEER_AXES + 1U);
        if (a == STEER_AXES) {
            if (hub_next(now, &f)) {
                rr = 0;
                send(&f, now);
                return;
            }
        } else if (g_axis[a].phase != AX_OFF && g_axis[a].phase != AX_EXCLUDED &&
                   now - ctl[a].last_tx >= 10U && axis_next(a, now, &f)) {
            ctl[a].last_tx = now;
            rr = a + 1U;
            send(&f, now);
            return;
        }
        if (g_steer.state == G_LOCK) return;
    }
}
