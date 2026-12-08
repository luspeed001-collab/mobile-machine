#ifndef RC_VEHICLE_H
#define RC_VEHICLE_H
#include "stm32h7xx_hal.h"

#define STEER_AXES 4U
#define HUB_NODES 2U

typedef struct {
    uint32_t frames, last_frame_ms, invalid_frames, uart_errors;
    uint16_t steer, drive, permit, knob; /* CH1, CH3, CH5, CH6 */
    uint16_t turn, spare;                /* CH4 */
    uint32_t valid;
} RcInput;

/* Written by the debugger only while the firmware waits for the permit switch. */
typedef struct {
    int32_t range_units;   /* full-stick travel each way; 10000 units = one motor turn */
    uint32_t speed_units;  /* profile speed at the motor, units per second */
    uint32_t axis_mask;    /* bit 0 = node 1 ... bit 3 = node 4 */
    uint32_t invert_mask;  /* same bit order; reverses that node's direction */
    uint32_t hold;         /* 1: stick turns the wheels and they stay; 0: stick position is the angle */
    uint32_t end_positive_mask; /* nodes whose end sensor is known to lie on the drive's positive side */
    /* Centre finding: on the first arming these nodes travel in the drive's
     * positive direction to their end sensor, then back by their own offset. */
    uint32_t home_mask;
    uint32_t home_speed_units;  /* profile speed of the run towards the sensor */
    int32_t home_travel_units;  /* furthest search before giving up */
    int32_t home_offset_units[STEER_AXES]; /* sensor edge to straight ahead */
    uint32_t hub_on;            /* 1: the wheel drives (nodes 5 and 6) are used */
    int32_t hub_rpm;            /* wheel speed at full stick, rpm */
    /* Furthest an axis may go from its end sensor: beyond it the left rear
     * wheel motor fouls the chassis (found on the vehicle at 175 degrees). */
    int32_t home_span_units;
    /* Turning on the spot: every wheel is first steered this far into an X
     * (right front and left rear negative, the other two positive);
     * 0 switches it off. Then the wheel speed at full stick while turning. */
    int32_t spin_units;
    int32_t spin_rpm;
    uint32_t accel_units;  /* steering profile acceleration and deceleration at the motor, units/s2 */
    int32_t hub_accel;     /* wheels speeding up, rpm per second */
    int32_t hub_decel;     /* wheels slowing down, also at a switch stop, rpm per second */
    /* 1: car-like steering (car_model.h): the steering stick sets the curvature
     * of the path, front and rear wheels steer opposite ways, every wheel gets
     * its own angle and share of the speed. 0: all four wheels at one angle. */
    uint32_t car;
    /* With car = 1: how much of the wheel speed that goes with steering (the
     * wheel stands 59.4 mm beside its steering axis and has to roll round it)
     * is added to the wheel targets, in thousandths; negative reverses it. */
    int32_t steer_ff;
} SteerConfig;

typedef struct {
    uint32_t state, error, error_node, version;
    uint32_t ready_mask, excluded_mask, heartbeat_on;
    /* With car = 1: the curvature asked for, in thousandths of 1/m, left positive. */
    int32_t demand_units;
    SteerConfig active;    /* configuration latched when the permit switch armed */
    uint32_t arm_count, stop_count, sdo_timeouts, unexpected, lock_ms;
    uint32_t end_node, end_stops; /* last axis stopped by its end sensor, and how often */
    /* Turning on the spot: 1 steering into the X, 2 turning, 3 wheels stopping,
     * 4 steering back to straight ahead. */
    uint32_t spin;
    /* Evidence: the state an operator stop or a lock interrupted, the permit
     * reading at that stop, and at a lock the age of the last good RC frame. */
    uint32_t stop_state, stop_permit, lock_state, lock_rc_age;
} SteerStatus;

typedef struct {
    uint32_t phase, step, error;
    uint32_t statusword, fault_code, inputs, nmt_state;
    int32_t position, velocity, base, command_units;
    uint32_t last_ms, moves;
    uint32_t startup_statusword, startup_fault, reset_attempts;
    uint32_t fail_index, fail_sub, fail_value, fail_expected, abort_code;
    /* End sensor (60FD bit 2) as seen by the monitor; positions in encoder counts. */
    uint32_t home_active, home_edges;
    int32_t home_on_position, home_off_position;
    /* Learned when the sensor was reached: travel direction and the furthest
     * command (units from the centre) still allowed on that side. */
    uint32_t end_known;
    int32_t end_dir, end_units;
    /* Centre finding: 1 leaving the sensor, 2 running towards it, 3 stopped on it
     * and being re-enabled, 4 approaching it again in short moves, 5 stepping off
     * it, 6 returning to the centre; homed once the centre is set. */
    uint32_t home_state, homed;
    /* Evidence from the run towards the sensor: the longest interval between two
     * sensor readings, and where the axis stood after its quick stop. */
    uint32_t home_gap_ms;
    int32_t home_halt_position;
    /* With end_known: the furthest command allowed on the side away from the sensor. */
    int32_t far_units;
    /* As the axis stood when the firmware locked (position and the target of
     * its last move in encoder counts); the values above go on being refreshed. */
    int32_t lock_position, lock_expected, lock_velocity;
    uint32_t lock_statusword, lock_fault;
} SteerAxis;

/* Wheel drives: index 0 is node 5 (front), 1 is node 6 (rear). Speeds are the
 * drives' own 606C values in 0.1 rpm, sub-index 1 then 2. */
typedef struct {
    uint32_t state, error, error_node, step;
    uint32_t abort_code, last_reply, released, cycles;
    int32_t left_rpm, right_rpm;
    uint32_t status[HUB_NODES], fault[HUB_NODES];
    int32_t speed[HUB_NODES][2];
    uint32_t seen_ms[HUB_NODES];
    /* The four targets as sent, wheel forwards positive, in steering node
     * order: right front, right rear, left rear, left front. */
    int32_t wheel_rpm[STEER_AXES];
} HubStatus;

/* Debugger-written maintenance mailbox.  The request sequence is the commit
 * word; key must match the sequence and command so a partial/stale SWD write
 * can never start motion. */
typedef struct {
    int32_t command;          /* -1/+1: one-degree jog, 0: stop, 2: capture/save all zeros */
    uint32_t key;
    uint32_t request_sequence;
    uint32_t ack_sequence;
    uint32_t result;
    int32_t position;
    uint32_t active;
    uint32_t state;
} SwdJog3Mailbox;

/* SWD-only, non-motion service for the four steering drives' absolute encoder
 * parameter (Pr0.15 / CANopen 2015h). command 1 probes; command 2 probes and,
 * only after every safety check passes, establishes each drive's multiturm
 * origin. */
typedef struct {
    uint32_t command, key, request_sequence, ack_sequence;
    uint32_t result, active, node, step;
    uint32_t mode[STEER_AXES], fault[STEER_AXES], status[STEER_AXES];
    int32_t position[STEER_AXES], velocity[STEER_AXES];
    uint32_t final_mode[STEER_AXES], final_fault[STEER_AXES];
    int32_t final_position[STEER_AXES], final_velocity[STEER_AXES];
} AbsOriginMailbox;

extern volatile RcInput g_rc;
extern volatile SteerConfig g_steer_cfg;
extern volatile SteerStatus g_steer;
extern volatile SteerAxis g_axis[STEER_AXES];
extern volatile HubStatus g_hub;
extern volatile SwdJog3Mailbox g_swd_jog3;
extern volatile AbsOriginMailbox g_abs_origin;
void RC_Init(void);
void RC_FeedByte(uint8_t byte, uint32_t now);
/* Returns 0 on success, 1 unless the vehicle is safely disarmed, 2 if one or
 * more absolute-position samples are stale, and 3 if an axis is unavailable. */
uint32_t RC_CalibrationCapture(int32_t zero[STEER_AXES]);
/* Maintenance motion for the left-rear steering drive (CAN node 3) only.
 * step is -1 or +1 for one wheel degree, 0 requests an immediate controlled
 * stop. Returns 0 when accepted. */
uint32_t RC_Jog3(int32_t step);
uint32_t RC_Jog3Active(void);
uint32_t RC_Jog3RemoteEnable(void);
void RC_SwdJog3Poll(void);
void RC_AbsOriginPoll(void);
#endif
