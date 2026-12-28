#pragma once
#include <stdint.h>

// All physical motion settings live here, NOT in Python.
namespace Cfg {

constexpr char SSID[] = "ESP32-CAM-MB";
constexpr char PASSWORD[] = "";
constexpr uint16_t PORT = 4210;

// M1 LEFT; M2 RIGHT.
constexpr int PWM_R=27, DIR_R=33, PWM_L=25, DIR_L=26;
constexpr int ENC_L_A=34, ENC_L_B=35, ENC_R_A=18, ENC_R_B=19;
constexpr int TRIG=23, ECHO=32, OE=21;

// Preserve the existing motor lead order.
constexpr int FWD_R=1, FWD_L=0;

// Initial bench calibration.
constexpr bool CALIBRATION_VERIFIED=true;
constexpr float WHEEL_DIAMETER_M=0.08255f;
constexpr float TRACK_WIDTH_M=0.508f;
constexpr float COUNTS_PER_REV_L=2800.0f;
constexpr float COUNTS_PER_REV_R=2800.0f;

// Counts include all four quadrature edges.
constexpr int ENCODER_SIGN_L=1;
constexpr int ENCODER_SIGN_R=-1;

// Initial feedforward and PI settings.
constexpr float FF_STATIC_L=35, FF_STATIC_R=35;
constexpr float FF_PER_MPS_L=180, FF_PER_MPS_R=180;
constexpr float KP_L=85, KP_R=85, KI_L=35, KI_R=35;

constexpr int MAX_PWM=255;
constexpr float PWM_CHANGE_PER_S=180;

// Approximately 2 mph maximum speed reference.
constexpr float MAX_SPEED_MPS=0.894f;
constexpr bool COMMISSIONING_LIMIT=false;
constexpr float COMMISSIONING_SPEED_MPS=0.45f;

// Steering and acceleration.
constexpr float MAX_TURN_RAD_S=1.6f, STEER_GAIN=1.8f;
constexpr int STEER_SIGN=1;
constexpr float TURN_RATE_CHANGE=2.4f;
constexpr float ACCEL_MPS2=0.45f, DECEL_MPS2=0.8f;

// Close-distance stop and restart.
constexpr float STOP_M=0.50f, RESTART_M=0.55f;

// Maximum speed request begins at 1.60 m.
// This is NOT an upper following-distance cutoff.
constexpr float FULL_SPEED_DISTANCE_M=1.60f;
constexpr float CATCHUP_EXIT_M=1.50f;

// Desired minimum above the restart distance: 0.7 mph.
// The clearance limiter may request less near the person.
constexpr float MIN_FOLLOW_MPS=0.312928f;

static_assert(
    CATCHUP_EXIT_M>RESTART_M &&
    CATCHUP_EXIT_M<FULL_SPEED_DISTANCE_M,
    "Invalid catch-up thresholds"
);

// Desired straight-line speed profile:
// 55 cm: 0.7 mph
// 75 cm: 1.0 mph
// 100 cm: 1.2 mph
// 125 cm: 1.5 mph
// 160 cm: approximately 2.0 mph
constexpr unsigned FOLLOW_POINT_COUNT=5;

constexpr float FOLLOW_DISTANCE_M[FOLLOW_POINT_COUNT]={
    RESTART_M,
    0.75f,
    1.00f,
    1.25f,
    FULL_SPEED_DISTANCE_M
};

constexpr float FOLLOW_SPEED_MPS[FOLLOW_POINT_COUNT]={
    MIN_FOLLOW_MPS,
    0.447040f,
    0.536448f,
    0.670560f,
    MAX_SPEED_MPS
};

// Small offsets use rolling arcs.
// Large offsets may use a stopped inside wheel.
constexpr float TURN_ENTER=0.40f, TURN_EXIT=0.20f;
constexpr float CENTER_DEADBAND=0.05f, CENTER_RELEASE=0.08f;
constexpr float STEER_FILTER_S=0.05f;
constexpr float ARC_MAX_DIFF_FRACTION=0.45f;
constexpr float CENTER_YAW_DECEL=3.5f;

constexpr float TURN_FORWARD_CAP_MPS=0.12f;
constexpr float TURN_WHEEL_CAP_MPS=0.40f;
constexpr float BLIND_TURN_WHEEL_CAP_MPS=0.18f;

constexpr float STARTUP_SECONDS=1.2f;
constexpr float TURN_STARTUP_SECONDS=0.45f;
constexpr uint32_t TRACKING_BRAKE_MS=150;

// Ultrasonic filtering and recovery.
constexpr unsigned RANGE_SAMPLES=3;
constexpr uint32_t RANGE_CONFIRM_MS=120;
constexpr uint32_t SENSOR_GRACE_MS=250;
constexpr float SENSOR_GRACE_SPEED_MPS=0.10f;
constexpr float REACQUIRE_SPEED_MPS=0.12f;

constexpr float RANGE_JUMP_M=0.45f, RANGE_RATE_MPS=2.0f;
constexpr float RANGE_CANDIDATE_SPREAD_M=0.25f;

// Legacy settings retained for reference.
// STABILITY-1 does not predict steering.
constexpr float PREDICT_ALPHA=0.65f, PREDICT_BETA=0.08f;
constexpr float PREDICT_MAX_RATE=1.5f, PREDICT_MAX_LEAD=0.12f;
constexpr float PREDICT_BASE_S=0.08f, PREDICT_MAX_S=0.20f;

// Motion smoothing.
constexpr float LINEAR_JERK=1.5f, YAW_JERK=6.0f;

// Turn limits.
constexpr uint32_t BLIND_TURN_MS=700, MAX_TURN_MS=15000;
constexpr uint32_t TURN_NO_PROGRESS_MS=3000;
constexpr float TURN_PROGRESS_RAD=0.12f, TURN_MIN_YAW_RATE=0.08f;

// Initial braking assumptions; not measured braking performance.
constexpr float REACTION_S=0.40f, BRAKE_MPS2=0.60f;

// Timing and communication.
constexpr uint32_t CONTROL_MS=20, SENSE_MS=60;
constexpr uint32_t RANGE_MAX_AGE_MS=180;
constexpr uint32_t COMMAND_TIMEOUT_MS=500, NONCE_TTL_MS=450;
constexpr uint32_t MAX_FRAME_AGE_MS=350;

// Motor and encoder fault detection.
constexpr uint32_t STALL_MS=900, WRONG_DIRECTION_MS=300;
constexpr float STALL_TARGET_MPS=0.08f;
constexpr float STALL_MEASURED_MPS=0.015f;
constexpr int STALL_PWM=65;
constexpr float MAX_PLAUSIBLE_MPS=2.0f;

// Encoder-triggered breakaway assist.
constexpr bool BOOST_ENABLED=true;
constexpr int BOOST_PWM=130;
constexpr uint32_t BOOST_DETECT_MS=120, BOOST_DURATION_MS=180;
constexpr uint32_t BOOST_RISE_MS=40, BOOST_REARM_MS=1000;

constexpr float BOOST_MIN_TARGET_MPS=0.06f;
constexpr float BOOST_MAX_TARGET_MPS=0.45f;
constexpr float BOOST_STILL_MPS=0.02f, BOOST_MOVING_MPS=0.06f;
constexpr float BOOST_CLEARANCE_M=0.80f;

constexpr int BOOST_MIN_PWM=35;
constexpr int BOOST_CEILING_PWM=170, BOOST_EXTRA_PWM=25;

// Visual pivot recovery.
// The entire both-wheel nudge, including fade, is <=180 ms.
constexpr uint32_t NUDGE_WATCH_MS=700, NUDGE_PULSE_MS=180;
constexpr uint32_t NUDGE_RISE_MS=40, NUDGE_FALL_MS=60;
constexpr uint32_t NUDGE_ASSESS_MS=1200, NUDGE_COOLDOWN_MS=2000;
constexpr uint32_t NUDGE_BUDGET_MS=8000, NUDGE_SIDE_CONFIRM_MS=160;
constexpr unsigned NUDGE_MAX_ATTEMPTS=2;

constexpr float NUDGE_MIN_ERROR=0.35f, NUDGE_PROGRESS=0.06f;
constexpr float NUDGE_MAX_SPREAD=0.16f;

static_assert(
    CENTER_RELEASE>CENTER_DEADBAND && TURN_ENTER>TURN_EXIT,
    "Invalid steering hysteresis"
);

static_assert(
    NUDGE_RISE_MS+NUDGE_FALL_MS<NUDGE_PULSE_MS,
    "Invalid nudge envelope"
);

static_assert(
    BOOST_PWM>0 && BOOST_PWM<=MAX_PWM,
    "Invalid boost PWM"
);

static_assert(
    BOOST_CEILING_PWM>=BOOST_PWM && BOOST_CEILING_PWM<=MAX_PWM,
    "Invalid boost ceiling"
);

static_assert(
    BOOST_RISE_MS>0 && BOOST_RISE_MS<=BOOST_DURATION_MS,
    "Invalid boost rise"
);

static_assert(
    BOOST_DETECT_MS+BOOST_DURATION_MS<STALL_MS,
    "Boost must finish before stall timeout"
);

// Lifted-wheel diagnostics.
constexpr int TEST_PWM=100;
constexpr uint32_t TEST_MS=2000;

}
