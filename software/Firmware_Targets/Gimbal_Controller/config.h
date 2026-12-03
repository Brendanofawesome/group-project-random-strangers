
#pragma once

// Debug Flags
constexpr bool DEBUG = true;
//#define doAutoTune //at startup, begin PID tuning loop

// Build selection. Only the selected controller and its dependencies compile.
#define GIMBAL_AXIS_PITCH 1
#define GIMBAL_AXIS_YAW 2

#define GIMBAL_PITCH_BLDC 1
#define GIMBAL_PITCH_STEPPER 2

// Enter the current selection into this define.
#define GIMBAL_AXIS GIMBAL_AXIS_PITCH
#define GIMBAL_PITCH_MODE GIMBAL_PITCH_STEPPER


#ifndef GIMBAL_AXIS
#define GIMBAL_AXIS GIMBAL_AXIS_PITCH
#endif
#ifndef GIMBAL_PITCH_MODE
#define GIMBAL_PITCH_MODE GIMBAL_PITCH_BLDC
#endif

#if GIMBAL_AXIS != GIMBAL_AXIS_PITCH && GIMBAL_AXIS != GIMBAL_AXIS_YAW
#error "Select GIMBAL_AXIS_PITCH or GIMBAL_AXIS_YAW."
#endif
#if GIMBAL_PITCH_MODE != GIMBAL_PITCH_BLDC && GIMBAL_PITCH_MODE != GIMBAL_PITCH_STEPPER
#error "Select GIMBAL_PITCH_BLDC or GIMBAL_PITCH_STEPPER."
#endif

// Keep the axis and mode constants used by the existing project modules.
enum class Axis { Pitch, Yaw };
constexpr Axis TARGET = GIMBAL_AXIS == GIMBAL_AXIS_PITCH ? Axis::Pitch : Axis::Yaw;
constexpr bool IS_PITCH = TARGET == Axis::Pitch;
constexpr bool IS_YAW = TARGET == Axis::Yaw;

enum class PitchMode { BLDC, Stepper };
constexpr PitchMode PITCH_MODE = GIMBAL_PITCH_MODE == GIMBAL_PITCH_BLDC
    ? PitchMode::BLDC : PitchMode::Stepper;
constexpr bool PITCH_IS_BLDC = PITCH_MODE == PitchMode::BLDC && IS_PITCH;
constexpr bool PITCH_IS_STEPPER = PITCH_MODE == PitchMode::Stepper && IS_PITCH;



// Static Zero Angle Offsets
#define YAW_STATIC_OFFSET -0.4308f
static constexpr int YAW_HOME_SWITCH_PIN = 0;
static constexpr bool YAW_SWITCH_ACTIVE = 0;

#define PITCH_STATIC_OFFSET 0.5f

// Set both travel limits in radians relative to PITCH_STATIC_OFFSET, with
// clearance from the physical stops. The span must be less than one turn.
// Equal limits leave pitch disabled until measured limits are entered.
constexpr float pitch_min_angle = -0.78539816339f;
constexpr float pitch_max_angle = 0.78539816339f;
// New targets are kept this far inside the travel limits.
constexpr float pitch_end_stop_margin = 0.02f;

// Pitch BLDC uses these settings to skip the startup alignment sweep.
#define pitch_zero_electrical_angle 5.7273416519f
#define pitch_sensor_direction Direction::CCW

// Pitch stepper driver. STEP is rising-edge and DIR high is forward.
constexpr int pitch_step_pin = 8;
constexpr int pitch_dir_pin = 9;
constexpr unsigned int pitch_step_pulse_us = 3;
constexpr unsigned int pitch_stepper_dir_setup_us = 5;
constexpr float pitch_stepper_steps_per_revolution = 2000.0f;
constexpr int pitch_stepper_encoder_sign = 1;
constexpr int pitch_stepper_dir_sign = 1;
constexpr float pitch_stepper_max_pulse_rate = 1000.0f; // steps/s
constexpr float pitch_stepper_max_velocity = 1.0f; // rad/s
constexpr float pitch_stepper_output_ramp = 4.0f; // rad/s^2
constexpr float pitch_stepper_position_deadband = 0.002f; // radians
constexpr float pitch_stepper_pid_p = 3.0f;
constexpr float pitch_stepper_pid_i = 0.0f;
constexpr float pitch_stepper_pid_d = 0.0f;

// Motor Control Settings
//#define useTrapezoidalPlanner
constexpr float yaw_motion_acceleration = 10.0f; // rad/s^2
constexpr float yaw_motion_deceleration = 10.0f; // rad/s^2

constexpr float pitch_motion_acceleration = 10.0f; // rad/s^2
constexpr float pitch_motion_deceleration = 10.0f; // rad/s^2


// I2C communication settings
#define YAW_I2C_ADDRESS 0x54
#define PITCH_I2C_ADDRESS 0x55

// I2C pins 
#define SDA_PIN 6
#define SCL_PIN 5

// I2C communication frequency
#define I2C_FREQUENCY 400000

// SimpleFOCmini Pins
#define PWM_A_PIN 10 
#define PWM_B_PIN 20 
#define PWM_C_PIN 21
#define ENABLE_PIN 7

// SPI Hall Sensor Configuration (PITCH)
#define HALL_SENSOR_CS_PIN 4
#define HALL_SENSOR_CLK_PIN 0
#define HALL_SENSOR_MISO_PIN 1
#define HALL_SENSOR_MOSI_PIN 3

//Analog Hall Sensor Configuration (YAW)
#define SENSOR_A_PIN 3
#define SENSOR_B_PIN 4
#define SENSOR_C_PIN 1


// Tuning parameters for the Yaw motor
constexpr float yaw_voltage_limit = 24.0f;
constexpr float yaw_velocity_limit = 40.0f;
constexpr float yaw_P_angle_P = 4.0f;
constexpr float yaw_P_angle_I = 0.0f;
constexpr float yaw_P_angle_D = 0.2f;
constexpr float yaw_PID_velocity_P = 16.0f;
constexpr float yaw_PID_velocity_I = 220.0f;
constexpr float yaw_PID_velocity_D = 0.0f;
constexpr float yaw_LPF_angle = 0.015f; //yaw motor has a noisy sensor
constexpr float yaw_LPF_velocity = 0.02f;
constexpr float yaw_P_angle_output_ramp = 20.0f;

// Tuning parameters for the Pitch BLDC motor
constexpr float pitch_voltage_limit = 6.5f;
constexpr float pitch_velocity_limit = 60.0f;
constexpr float pitch_P_angle_P = 20.0f;
constexpr float pitch_P_angle_I = 5.0f;
constexpr float pitch_P_angle_D = 0.075f;
constexpr float pitch_PID_velocity_P = 1.0f;
constexpr float pitch_PID_velocity_I = 75.0f;
constexpr float pitch_PID_velocity_D = 0.0f;
constexpr float pitch_LPF_angle = 0.01f; 
constexpr float pitch_LPF_velocity = 0.01f;
constexpr float pitch_P_angle_output_ramp = 0.0f;



// I2C register addresses
enum I2C_ADDRESS_MAP {

    // Read-only: 1 while the axis is ready
    // Data type: uint8_t (1 byte)
    READY = 0x00,

    // Read/write: target angle relative to axis zero, in radians
    // Data type: float (4 bytes)
    TARGET_ANGLE = 0x01,

    // Read-only: current measured angle in radians
    // Data type: float (4 bytes)
    CURRENT_ANGLE = 0x05
};
