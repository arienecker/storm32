#include "mot0.h"

#include "as5600.h"
#include "main.h"
#include "simplefoc_storm32_pins.h"

#include "BLDCMotor.h"
#include "common/foc_utils.h"
#include "drivers/BLDCDriver3PWM.h"

extern "C" I2C_HandleTypeDef hi2c1;

#define MOT0_PWM_FREQUENCY_HZ 20000L
#define MOT0_POWER_SUPPLY_V 12.0f
#define MOT0_VOLTAGE_LIMIT_V 1.0f
#define MOT0_SENSOR_ALIGN_V 1.0f
#define MOT0_ARM_HOLD_MS 2000U
#define MOT0_SENSOR_STALE_MS 50U
#define MOT0_SENSOR_IDLE_POLL_MS 20U
#define MOT0_SENSOR_RETRY_MS 1000U
#define MOT0_CAL_HOLD_MS 700U
#define MOT0_CAL_SWEEP_MS 4000U
#define MOT0_CAL_ELECTRICAL_REVS 2.0f
#define MOT0_DEFAULT_POLE_PAIRS 14
#define MOT0_MAX_POLE_PAIRS 60
#define MOT0_MIN_CAL_MOVE_RAD 0.05f
#define MOT0_MAX_CAL_ESTIMATE_MISMATCH 0.35f

typedef enum
{
  MOT0_STATE_DISABLED = 0,
  MOT0_STATE_ARMING,
  MOT0_STATE_SENSOR_FAIL,
  MOT0_STATE_CAL_ALIGN,
  MOT0_STATE_CAL_SWEEP_FWD,
  MOT0_STATE_CAL_SWEEP_BACK,
  MOT0_STATE_CAL_ZERO,
  MOT0_STATE_CAL_FOC_INIT,
  MOT0_STATE_RUNNING,
  MOT0_STATE_CAL_FAIL,
  MOT0_STATE_INIT_FAIL
} Mot0State;

static BLDCDriver3PWM mot0_driver(SIMPLEFOC_PIN_MOT0_A,
                                  SIMPLEFOC_PIN_MOT0_B,
                                  SIMPLEFOC_PIN_MOT0_C);
static BLDCMotor mot0_motor(MOT0_DEFAULT_POLE_PAIRS);
static Storm32AS5600 mot0_sensor(&hi2c1);

static uint8_t mot0_init_ok;
static uint8_t mot0_sensor_ok;
static uint8_t mot0_running;
static uint8_t mot0_calibrated;
static uint8_t mot0_pole_pairs = MOT0_DEFAULT_POLE_PAIRS;
static Mot0State mot0_state = MOT0_STATE_DISABLED;

static uint32_t mot0_button_since_ms;
static uint32_t mot0_state_started_ms;
static uint32_t mot0_last_sensor_poll_ms;
static uint32_t mot0_last_sensor_retry_ms;
static float mot0_target_angle_rad;
static float mot0_cal_start_angle_rad;
static float mot0_cal_forward_angle_rad;
static float mot0_cal_end_angle_rad;
static float mot0_pole_pair_estimate;
static float mot0_zero_electric_angle;
static int8_t mot0_sensor_direction;

static uint8_t Mot0_ButtonPressed()
{
  return (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

static int32_t Mot0_RadToMillirad(float value)
{
  return (int32_t)((value >= 0.0f) ? ((value * 1000.0f) + 0.5f)
                                  : ((value * 1000.0f) - 0.5f));
}

static uint8_t Mot0_UpdateSensor(uint32_t now_ms, uint32_t min_period_ms)
{
  if (mot0_sensor_ok == 0U)
  {
    return 0U;
  }

  if ((min_period_ms == 0U) || ((now_ms - mot0_last_sensor_poll_ms) >= min_period_ms))
  {
    mot0_sensor.update();
    mot0_last_sensor_poll_ms = now_ms;
  }

  return mot0_sensor.isFresh(MOT0_SENSOR_STALE_MS);
}

static void Mot0_TrySensorInit(uint32_t now_ms)
{
  if (mot0_sensor_ok != 0U)
  {
    return;
  }

  if ((now_ms - mot0_last_sensor_retry_ms) < MOT0_SENSOR_RETRY_MS)
  {
    return;
  }

  mot0_last_sensor_retry_ms = now_ms;
  mot0_sensor_ok = mot0_sensor.begin();
}

static void Mot0_SetZero()
{
  mot0_driver.setPwm(0.0f, 0.0f, 0.0f);
}

static void Mot0_ConfigureMotor()
{
  mot0_motor.linkDriver(&mot0_driver);
  mot0_motor.linkSensor(&mot0_sensor);

  mot0_motor.torque_controller = TorqueControlType::voltage;
  mot0_motor.controller = MotionControlType::angle;
  mot0_motor.foc_modulation = FOCModulationType::SinePWM;
  mot0_motor.voltage_limit = MOT0_VOLTAGE_LIMIT_V;
  mot0_motor.current_limit = MOT0_VOLTAGE_LIMIT_V;
  mot0_motor.velocity_limit = 3.0f;
  mot0_motor.voltage_sensor_align = MOT0_SENSOR_ALIGN_V;
  mot0_motor.P_angle.P = 3.0f;
  mot0_motor.P_angle.limit = mot0_motor.velocity_limit;
  mot0_motor.PID_velocity.P = 0.08f;
  mot0_motor.PID_velocity.I = 0.40f;
  mot0_motor.PID_velocity.D = 0.0f;
  mot0_motor.PID_velocity.output_ramp = 20.0f;
  mot0_motor.PID_velocity.limit = MOT0_VOLTAGE_LIMIT_V;
  mot0_motor.LPF_velocity.Tf = 0.02f;
  mot0_motor.motion_downsample = 0U;
}

static void Mot0_FailCalibration()
{
  mot0_motor.disable();
  Mot0_SetZero();
  mot0_running = 0U;
  mot0_calibrated = 0U;
  mot0_state = MOT0_STATE_CAL_FAIL;
}

static void Mot0_StartCalibration(uint32_t now_ms)
{
  mot0_motor.enable();
  mot0_running = 0U;
  mot0_state = MOT0_STATE_CAL_ALIGN;
  mot0_state_started_ms = now_ms;
  mot0_pole_pair_estimate = 0.0f;
  mot0_sensor_direction = 0;
  mot0_zero_electric_angle = 0.0f;
  mot0_motor.setPhaseVoltage(MOT0_SENSOR_ALIGN_V, 0.0f, _3PI_2);
}

static void Mot0_FinishPolePairCalibration()
{
  float forward_delta = mot0_cal_forward_angle_rad - mot0_cal_start_angle_rad;
  float reverse_delta = mot0_cal_forward_angle_rad - mot0_cal_end_angle_rad;
  float abs_forward_delta = fabsf(forward_delta);
  float abs_reverse_delta = fabsf(reverse_delta);

  if ((abs_forward_delta < MOT0_MIN_CAL_MOVE_RAD)
      || (abs_reverse_delta < MOT0_MIN_CAL_MOVE_RAD))
  {
    Mot0_FailCalibration();
    return;
  }

  float electrical_delta = MOT0_CAL_ELECTRICAL_REVS * _2PI;
  float estimate_forward = electrical_delta / abs_forward_delta;
  float estimate_reverse = electrical_delta / abs_reverse_delta;
  float average_estimate = 0.5f * (estimate_forward + estimate_reverse);
  float mismatch = fabsf(estimate_forward - estimate_reverse) / average_estimate;

  if ((average_estimate < 1.0f)
      || (average_estimate > (float)MOT0_MAX_POLE_PAIRS)
      || (mismatch > MOT0_MAX_CAL_ESTIMATE_MISMATCH))
  {
    Mot0_FailCalibration();
    return;
  }

  uint8_t rounded_pole_pairs = (uint8_t)(average_estimate + 0.5f);
  if ((rounded_pole_pairs == 0U) || (rounded_pole_pairs > MOT0_MAX_POLE_PAIRS))
  {
    Mot0_FailCalibration();
    return;
  }

  mot0_pole_pairs = rounded_pole_pairs;
  mot0_pole_pair_estimate = average_estimate;
  mot0_sensor_direction = (forward_delta >= 0.0f) ? (int8_t)CW
                                                  : (int8_t)CCW;
  mot0_motor.pole_pairs = mot0_pole_pairs;
  mot0_motor.sensor_direction = (Direction)mot0_sensor_direction;
}

static void Mot0_CalibrationTask(uint32_t now_ms)
{
  if (Mot0_UpdateSensor(now_ms, 0U) == 0U)
  {
    mot0_motor.disable();
    Mot0_SetZero();
    mot0_state = MOT0_STATE_SENSOR_FAIL;
    return;
  }

  if ((mot0_state < MOT0_STATE_CAL_ALIGN) || (mot0_state > MOT0_STATE_CAL_FOC_INIT))
  {
    Mot0_StartCalibration(now_ms);
    return;
  }

  uint32_t elapsed_ms = now_ms - mot0_state_started_ms;

  switch (mot0_state)
  {
    case MOT0_STATE_CAL_ALIGN:
      mot0_motor.setPhaseVoltage(MOT0_SENSOR_ALIGN_V, 0.0f, _3PI_2);
      if (elapsed_ms >= MOT0_CAL_HOLD_MS)
      {
        mot0_sensor.update();
        mot0_cal_start_angle_rad = mot0_sensor.getAngle();
        mot0_state = MOT0_STATE_CAL_SWEEP_FWD;
        mot0_state_started_ms = now_ms;
      }
      break;

    case MOT0_STATE_CAL_SWEEP_FWD:
    {
      float progress = (elapsed_ms >= MOT0_CAL_SWEEP_MS)
                           ? 1.0f
                           : ((float)elapsed_ms / (float)MOT0_CAL_SWEEP_MS);
      float electrical_angle = _3PI_2 + ((MOT0_CAL_ELECTRICAL_REVS * _2PI) * progress);
      mot0_motor.setPhaseVoltage(MOT0_SENSOR_ALIGN_V, 0.0f, electrical_angle);
      if (progress >= 1.0f)
      {
        mot0_sensor.update();
        mot0_cal_forward_angle_rad = mot0_sensor.getAngle();
        mot0_state = MOT0_STATE_CAL_SWEEP_BACK;
        mot0_state_started_ms = now_ms;
      }
      break;
    }

    case MOT0_STATE_CAL_SWEEP_BACK:
    {
      float progress = (elapsed_ms >= MOT0_CAL_SWEEP_MS)
                           ? 1.0f
                           : ((float)elapsed_ms / (float)MOT0_CAL_SWEEP_MS);
      float electrical_angle = _3PI_2
                             + ((MOT0_CAL_ELECTRICAL_REVS * _2PI) * (1.0f - progress));
      mot0_motor.setPhaseVoltage(MOT0_SENSOR_ALIGN_V, 0.0f, electrical_angle);
      if (progress >= 1.0f)
      {
        mot0_sensor.update();
        mot0_cal_end_angle_rad = mot0_sensor.getAngle();
        Mot0_FinishPolePairCalibration();
        if (mot0_state != MOT0_STATE_CAL_FAIL)
        {
          mot0_state = MOT0_STATE_CAL_ZERO;
          mot0_state_started_ms = now_ms;
        }
      }
      break;
    }

    case MOT0_STATE_CAL_ZERO:
      mot0_motor.setPhaseVoltage(MOT0_SENSOR_ALIGN_V, 0.0f, _3PI_2);
      if (elapsed_ms >= MOT0_CAL_HOLD_MS)
      {
        mot0_sensor.update();
        mot0_zero_electric_angle = _normalizeAngle((float)mot0_sensor_direction
                                                   * (float)mot0_pole_pairs
                                                   * mot0_sensor.getMechanicalAngle());
        mot0_motor.zero_electric_angle = mot0_zero_electric_angle;
        mot0_motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
        mot0_state = MOT0_STATE_CAL_FOC_INIT;
        mot0_state_started_ms = now_ms;
      }
      break;

    case MOT0_STATE_CAL_FOC_INIT:
      if (mot0_motor.initFOC() == 0)
      {
        Mot0_FailCalibration();
        return;
      }
      mot0_calibrated = 1U;
      mot0_sensor.update();
      mot0_target_angle_rad = mot0_sensor.getAngle();
      mot0_motor.enable();
      mot0_running = 1U;
      mot0_state = MOT0_STATE_RUNNING;
      break;

    case MOT0_STATE_DISABLED:
    case MOT0_STATE_ARMING:
    case MOT0_STATE_SENSOR_FAIL:
    case MOT0_STATE_RUNNING:
    case MOT0_STATE_CAL_FAIL:
    case MOT0_STATE_INIT_FAIL:
    default:
      break;
  }
}

uint8_t Mot0_Init(void)
{
  mot0_driver.pwm_frequency = MOT0_PWM_FREQUENCY_HZ;
  mot0_driver.voltage_power_supply = MOT0_POWER_SUPPLY_V;
  mot0_driver.voltage_limit = MOT0_VOLTAGE_LIMIT_V;

  uint8_t driver_ok = (uint8_t)(mot0_driver.init() != 0);
  mot0_sensor_ok = mot0_sensor.begin();
  Mot0_ConfigureMotor();

  uint8_t motor_ok = 0U;
  if (driver_ok != 0U)
  {
    motor_ok = (uint8_t)(mot0_motor.init() != 0);
  }

  mot0_init_ok = (uint8_t)((driver_ok != 0U) && (motor_ok != 0U));
  if (mot0_init_ok != 0U)
  {
    Mot0_Disable();
  }
  else
  {
    mot0_state = MOT0_STATE_INIT_FAIL;
  }

  return mot0_init_ok;
}

void Mot0_Disable(void)
{
  if (mot0_init_ok != 0U)
  {
    mot0_motor.disable();
    Mot0_SetZero();
  }

  mot0_running = 0U;
  mot0_button_since_ms = 0U;
  mot0_state_started_ms = 0U;
  mot0_target_angle_rad = 0.0f;
  mot0_state = (mot0_init_ok != 0U) ? MOT0_STATE_DISABLED : MOT0_STATE_INIT_FAIL;
}

void Mot0_Task(void)
{
  uint32_t now_ms = HAL_GetTick();

  if (mot0_init_ok == 0U)
  {
    mot0_state = MOT0_STATE_INIT_FAIL;
    return;
  }

  Mot0_TrySensorInit(now_ms);

  if (Mot0_ButtonPressed() == 0U)
  {
    if ((mot0_state != MOT0_STATE_DISABLED) || (mot0_running != 0U))
    {
      Mot0_Disable();
    }
    (void)Mot0_UpdateSensor(now_ms, MOT0_SENSOR_IDLE_POLL_MS);
    return;
  }

  if (mot0_sensor_ok == 0U)
  {
    mot0_motor.disable();
    Mot0_SetZero();
    mot0_running = 0U;
    mot0_state = MOT0_STATE_SENSOR_FAIL;
    return;
  }

  if (Mot0_UpdateSensor(now_ms, 0U) == 0U)
  {
    mot0_motor.disable();
    Mot0_SetZero();
    mot0_running = 0U;
    mot0_state = MOT0_STATE_SENSOR_FAIL;
    return;
  }

  if (mot0_button_since_ms == 0U)
  {
    mot0_button_since_ms = now_ms;
  }

  if ((now_ms - mot0_button_since_ms) < MOT0_ARM_HOLD_MS)
  {
    mot0_state = MOT0_STATE_ARMING;
    Mot0_SetZero();
    return;
  }

  if (mot0_calibrated == 0U)
  {
    Mot0_CalibrationTask(now_ms);
    return;
  }

  if (mot0_running == 0U)
  {
    mot0_sensor.update();
    mot0_target_angle_rad = mot0_sensor.getAngle();
    mot0_motor.enable();
    mot0_running = 1U;
  }

  mot0_motor.loopFOC();
  mot0_motor.move(mot0_target_angle_rad);
  mot0_state = MOT0_STATE_RUNNING;
}

uint8_t Mot0_IsRunning(void)
{
  return mot0_running;
}

uint8_t Mot0_InitOk(void)
{
  return mot0_init_ok;
}

const char *Mot0_StateText(void)
{
  switch (mot0_state)
  {
    case MOT0_STATE_ARMING:
      return "arming";
    case MOT0_STATE_SENSOR_FAIL:
      return "sensor_fail";
    case MOT0_STATE_CAL_ALIGN:
      return "cal_align";
    case MOT0_STATE_CAL_SWEEP_FWD:
      return "cal_pp_fwd";
    case MOT0_STATE_CAL_SWEEP_BACK:
      return "cal_pp_back";
    case MOT0_STATE_CAL_ZERO:
      return "cal_zero";
    case MOT0_STATE_CAL_FOC_INIT:
      return "cal_foc";
    case MOT0_STATE_RUNNING:
      return "running";
    case MOT0_STATE_CAL_FAIL:
      return "cal_fail";
    case MOT0_STATE_INIT_FAIL:
      return "init_fail";
    case MOT0_STATE_DISABLED:
    default:
      return "off";
  }
}

uint32_t Mot0_PwmFrequencyHz(void)
{
  return MOT0_PWM_FREQUENCY_HZ;
}

uint16_t Mot0_VoltageLimitMillivolts(void)
{
  return (uint16_t)(MOT0_VOLTAGE_LIMIT_V * 1000.0f);
}

uint8_t Mot0_As5600Present(void)
{
  return (uint8_t)((mot0_sensor_ok != 0U) && (mot0_sensor.isPresent() != 0U));
}

uint8_t Mot0_As5600Status(void)
{
  return mot0_sensor.status();
}

uint16_t Mot0_As5600Raw(void)
{
  return mot0_sensor.rawAngle();
}

int32_t Mot0_AngleMillirad(void)
{
  return Mot0_RadToMillirad(mot0_sensor.getAngle());
}

int32_t Mot0_VelocityMilliradPerSec(void)
{
  return Mot0_RadToMillirad(mot0_sensor.getVelocity());
}

uint8_t Mot0_PolePairs(void)
{
  return mot0_pole_pairs;
}

uint32_t Mot0_PolePairEstimateMilli(void)
{
  return (uint32_t)((mot0_pole_pair_estimate * 1000.0f) + 0.5f);
}

int32_t Mot0_ZeroElectricMillirad(void)
{
  return Mot0_RadToMillirad(mot0_zero_electric_angle);
}

int8_t Mot0_SensorDirection(void)
{
  return mot0_sensor_direction;
}
