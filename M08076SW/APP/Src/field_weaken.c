/******************************************************************************
 * @file    field_weaken.c
 * @brief   有感转速环电压闭环弱磁
 * @note    参考 MAYA80_310V_WeakField_Reference.c 的电压观测 / Id 给定 /
 *          滑回进入 / dq 电压硬限幅。72kW 功率限制预留未实现。
 ******************************************************************************/
#include "field_weaken.h"
#include "HPMC_Settings.h"
#include <math.h>

/* 自动弱磁上电默认开关：0=关（CAN Idref 手动给定），1=开（有感转速环闭环）
 * 正式值见 HPMC_Settings.h 的 FIELD_WEAKEN_ENABLE，此处仅兜底防止未定义 */
#ifndef FIELD_WEAKEN_ENABLE
#define FIELD_WEAKEN_ENABLE    0
#endif

#ifdef _FLASH
#pragma CODE_SECTION(FW_UpdateCurrentReference, "ramfuncs");
#pragma CODE_SECTION(FW_LimitVoltageVector, "ramfuncs");
#pragma CODE_SECTION(FW_ObserveVoltageMagnitude, "ramfuncs");
#pragma CODE_SECTION(FW_Reset, "ramfuncs");
#pragma CODE_SECTION(FW_BackCalculateIntegrator, "ramfuncs");
#endif

#define FW_SMALL_F          (1.0e-6f)

volatile uint16_t M1_fw_enable = 0u;

FW_Params M1_fw_params;
FW_State M1_fw_state;
FW_Output M1_fw_out;
FW_VoltageLimitOutput M1_fw_vlim;

float M1_fw_Vs_pu = 0.0f;
float M1_fw_Vs_raw_pu = 0.0f;
float M1_fw_Vs_entry_pu = 0.0f;
float M1_fw_Id_ref_pu = 0.0f;
volatile uint16_t M1_fw_active_latch = 0u;
volatile uint32_t M1_fw_flags = FW_FLAG_DISABLED | FW_FLAG_BYPASS;

static float FW_Max(float a, float b)
{
    return (a > b) ? a : b;
}

static float FW_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }
    if (value < minimum)
    {
        return minimum;
    }
    return value;
}

static uint16_t FW_IsFinite(float value)
{
    return (uint16_t)((value == value) && (value <= 1.0e30f) && (value >= -1.0e30f));
}

static float FW_Slew(float current, float target, float rate_per_s, float period_s)
{
    float maximum_step;
    float delta;

    maximum_step = rate_per_s * period_s;
    delta = FW_Clamp(target - current, -maximum_step, maximum_step);
    return current + delta;
}

#ifdef _FLASH
#pragma CODE_SECTION(FW_LpfStep, "ramfuncs");
#endif
static float FW_LpfStep(float current, float target, float tau, float period)
{
    float alpha;

    if ((tau <= 0.0f) || (period <= 0.0f))
    {
        return target;
    }
    alpha = period / (period + tau);
    return current + ((target - current) * alpha);
}

float FW_ObserveVoltageMagnitude(float vd_pu, float vq_pu)
{
    float vs_raw;
    float period;

    vs_raw = sqrtf((vd_pu * vd_pu) + (vq_pu * vq_pu));
    if (FW_IsFinite(vs_raw) == 0u)
    {
        vs_raw = 0.0f;
    }
    M1_fw_Vs_raw_pu = vs_raw;

    period = M1_fw_params.control_period_s;
    if ((M1_fw_state.vs_filter_init == 0u) || (period <= 0.0f))
    {
        M1_fw_state.vs_filtered_pu = vs_raw;
        M1_fw_state.vs_entry_pu = vs_raw;
        M1_fw_state.vs_filter_init = 1u;
    }
    else
    {
        M1_fw_state.vs_filtered_pu = FW_LpfStep(
            M1_fw_state.vs_filtered_pu,
            vs_raw,
            M1_fw_params.vs_filter_time_constant_s,
            period);
        M1_fw_state.vs_entry_pu = FW_LpfStep(
            M1_fw_state.vs_entry_pu,
            vs_raw,
            M1_fw_params.vs_entry_tau_up_s,
            period);
    }

    M1_fw_out.voltage_magnitude_pu = M1_fw_state.vs_filtered_pu;
    M1_fw_Vs_pu = M1_fw_state.vs_filtered_pu;
    M1_fw_Vs_entry_pu = M1_fw_state.vs_entry_pu;
    return M1_fw_state.vs_filtered_pu;
}

static void FW_PublishObserve(void)
{
    M1_fw_Vs_pu = M1_fw_out.voltage_magnitude_pu;
    M1_fw_Id_ref_pu = M1_fw_out.id_reference_pu;
    M1_fw_active_latch = M1_fw_state.active_latch;
    M1_fw_flags = M1_fw_out.flags;
}

static void FW_ClearOutput(uint32_t flags)
{
    M1_fw_out.id_reference_pu = 0.0f;
    M1_fw_out.iq_reference_pu = 0.0f;
    M1_fw_out.iq_limit_current_circle_pu = 0.0f;
    M1_fw_out.speed_pi_saturation_error_pu = 0.0f;
    M1_fw_out.flags = flags;
}

void FW_Reset(void)
{
    M1_fw_state.id_reference_pu = 0.0f;
    M1_fw_state.id_voltage_trim_a_peak = 0.0f;
    M1_fw_state.active_latch = 0u;
    M1_fw_state.voltage_entry_count = 0u;
    M1_fw_state.flags = FW_FLAG_BYPASS;

    FW_ClearOutput(FW_FLAG_BYPASS);
    M1_fw_out.voltage_magnitude_pu = M1_fw_Vs_pu;
    M1_fw_Id_ref_pu = 0.0f;
    M1_fw_active_latch = 0u;
    M1_fw_flags = FW_FLAG_BYPASS;

    M1_fw_vlim.vd_applied_pu = 0.0f;
    M1_fw_vlim.vq_applied_pu = 0.0f;
    M1_fw_vlim.magnitude_before_limit_pu = 0.0f;
    M1_fw_vlim.scale = 1.0f;
    M1_fw_vlim.vd_saturation_error_pu = 0.0f;
    M1_fw_vlim.vq_saturation_error_pu = 0.0f;
    M1_fw_vlim.flags = FW_FLAG_BYPASS;
}

void FW_Init(void)
{
    M1_fw_enable = (uint16_t)FIELD_WEAKEN_ENABLE;

    /* 与 HPMC_Settings.h 中 ISR_FREQUENCY=20、BASE_CURRENT=700 对齐 */
    M1_fw_params.control_period_s = 50.0e-6f;
    M1_fw_params.base_current_a_peak = 700.0f;
    M1_fw_params.current_limit_pu = 1.0f;

    M1_fw_params.voltage_target_pu = 0.91f;
    M1_fw_params.voltage_entry_pu = 0.95f;
    M1_fw_params.voltage_entry_hold_s = 0.050f;
    M1_fw_params.voltage_exit_pu = 0.89f;
    M1_fw_params.voltage_hard_limit_pu = 1.0f;

    M1_fw_params.fw_min_speed_rpm = 1900.0f;
    M1_fw_params.minimum_valid_vdc_v = 290.0f;
    M1_fw_params.vs_filter_time_constant_s = 0.005f;
    M1_fw_params.vs_entry_tau_up_s = 0.20f;
    M1_fw_params.vs_entry_tau_down_s = 0.005f;

    M1_fw_params.id_min_pu = -0.16f;
    M1_fw_params.id_slew_a_per_s = 1000.0f;
    M1_fw_params.id_exit_slew_a_per_s = 200.0f;
    M1_fw_params.id_exit_near0_a = 5.0f;
    M1_fw_params.voltage_trim_ki_a_per_pu_s = 2000.0f;
    M1_fw_params.voltage_trim_limit_a_peak = 112.0f;

    M1_fw_params.speed_aw_gain_per_s = 0.0f;
    M1_fw_params.current_aw_gain_per_s = 0.0f;

    M1_fw_params.model_feedforward_enable = 0u;
    M1_fw_params.power_limit_enable = 0u;

    FW_Reset();
    M1_fw_out.flags = FW_FLAG_DISABLED | FW_FLAG_BYPASS;
    M1_fw_state.flags = M1_fw_out.flags;
    M1_fw_flags = M1_fw_out.flags;
}

void FW_UpdateCurrentReference(float iq_request_pu,
                               float speed_rpm,
                               float vdc_v,
                               float vd_previous_pu,
                               float vq_previous_pu)
{
    float voltage_magnitude_pu;
    float voltage_error_pu;
    float entry_hold_s;
    float id_target_pu;
    float id_min_pu;
    float id_slew_a_per_s;
    float id_exit_slew_a_per_s;
    float id_slew_pu_per_s;
    float id_ref_a;
    float id_exit_near0_a;
    float current_circle_remaining;
    float iq_circle_limit_pu;
    float iq_final_pu;
    uint32_t flags = 0UL;

    voltage_magnitude_pu = FW_ObserveVoltageMagnitude(vd_previous_pu,
                                                      vq_previous_pu);

    if ((FW_IsFinite(iq_request_pu) == 0u) ||
        (FW_IsFinite(speed_rpm) == 0u) ||
        (FW_IsFinite(vdc_v) == 0u) ||
        (FW_IsFinite(vd_previous_pu) == 0u) ||
        (FW_IsFinite(vq_previous_pu) == 0u) ||
        (vdc_v < M1_fw_params.minimum_valid_vdc_v))
    {
        FW_Reset();
        M1_fw_out.voltage_magnitude_pu = M1_fw_state.vs_filtered_pu;
        M1_fw_Vs_pu = M1_fw_state.vs_filtered_pu;
        M1_fw_Vs_entry_pu = M1_fw_state.vs_entry_pu;
        M1_fw_out.iq_reference_pu = (iq_request_pu > 0.0f) ? iq_request_pu : 0.0f;
        M1_fw_out.flags = FW_FLAG_BAD_INPUT;
        M1_fw_state.flags = FW_FLAG_BAD_INPUT;
        M1_fw_flags = FW_FLAG_BAD_INPUT;
        return;
    }

    if ((speed_rpm < 0.0f) || (iq_request_pu < 0.0f))
    {
        FW_Reset();
        M1_fw_out.voltage_magnitude_pu = M1_fw_state.vs_filtered_pu;
        M1_fw_Vs_pu = M1_fw_state.vs_filtered_pu;
        M1_fw_Vs_entry_pu = M1_fw_state.vs_entry_pu;
        M1_fw_out.flags = FW_FLAG_REGEN_UNSUPPORTED | FW_FLAG_BAD_INPUT;
        M1_fw_state.flags = M1_fw_out.flags;
        M1_fw_flags = M1_fw_out.flags;
        return;
    }

    id_min_pu = M1_fw_params.id_min_pu;
    if (id_min_pu > 0.0f)
    {
        id_min_pu = 0.0f;
    }

    id_exit_near0_a = M1_fw_params.id_exit_near0_a;
    if (id_exit_near0_a < 0.0f)
    {
        id_exit_near0_a = 0.0f;
    }

    id_exit_slew_a_per_s = M1_fw_params.id_exit_slew_a_per_s;
    if (id_exit_slew_a_per_s <= 0.0f)
    {
        id_exit_slew_a_per_s = M1_fw_params.id_slew_a_per_s;
    }

    id_ref_a = M1_fw_state.id_reference_pu * M1_fw_params.base_current_a_peak;

    if (speed_rpm < M1_fw_params.fw_min_speed_rpm)
    {
        M1_fw_state.active_latch = 0u;
        M1_fw_state.voltage_entry_count = 0u;
    }
    else if (M1_fw_state.vs_entry_pu >= M1_fw_params.voltage_entry_pu)
    {
        if (M1_fw_state.voltage_entry_count < 65535u)
        {
            M1_fw_state.voltage_entry_count++;
        }
        entry_hold_s = M1_fw_params.voltage_entry_hold_s;
        if ((entry_hold_s <= 0.0f) ||
            (M1_fw_params.control_period_s <= 0.0f) ||
            (((float)M1_fw_state.voltage_entry_count *
              M1_fw_params.control_period_s) >= entry_hold_s))
        {
            M1_fw_state.active_latch = 1u;
        }
    }
    else
    {
        M1_fw_state.voltage_entry_count = 0u;
        if ((voltage_magnitude_pu <= M1_fw_params.voltage_exit_pu) &&
            (id_ref_a >= -id_exit_near0_a))
        {
            M1_fw_state.active_latch = 0u;
        }
    }

    if (M1_fw_state.active_latch != 0u)
    {
        if (voltage_magnitude_pu <= M1_fw_params.voltage_exit_pu)
        {
            id_target_pu = 0.0f;
            M1_fw_state.id_voltage_trim_a_peak = FW_Slew(
                M1_fw_state.id_voltage_trim_a_peak,
                0.0f,
                id_exit_slew_a_per_s,
                M1_fw_params.control_period_s);
        }
        else
        {
            voltage_error_pu = voltage_magnitude_pu - M1_fw_params.voltage_target_pu;
            M1_fw_state.id_voltage_trim_a_peak -=
                M1_fw_params.voltage_trim_ki_a_per_pu_s * voltage_error_pu *
                M1_fw_params.control_period_s;
            M1_fw_state.id_voltage_trim_a_peak = FW_Clamp(
                M1_fw_state.id_voltage_trim_a_peak,
                -M1_fw_params.voltage_trim_limit_a_peak,
                0.0f);

            id_target_pu = M1_fw_state.id_voltage_trim_a_peak /
                           M1_fw_params.base_current_a_peak;
        }
        flags |= FW_FLAG_ACTIVE;
    }
    else
    {
        id_target_pu = 0.0f;
        M1_fw_state.id_voltage_trim_a_peak = FW_Slew(
            M1_fw_state.id_voltage_trim_a_peak,
            0.0f,
            id_exit_slew_a_per_s,
            M1_fw_params.control_period_s);
        flags |= FW_FLAG_BYPASS;
    }

    id_target_pu = FW_Clamp(id_target_pu, id_min_pu, 0.0f);
    if (id_target_pu <= id_min_pu)
    {
        flags |= FW_FLAG_ID_LIMITED;
    }

    if (id_target_pu > M1_fw_state.id_reference_pu)
    {
        id_slew_a_per_s = id_exit_slew_a_per_s;
    }
    else
    {
        id_slew_a_per_s = M1_fw_params.id_slew_a_per_s;
    }
    if (id_slew_a_per_s < 0.0f)
    {
        id_slew_a_per_s = 0.0f;
    }
    id_slew_pu_per_s = id_slew_a_per_s / M1_fw_params.base_current_a_peak;

    M1_fw_state.id_reference_pu = FW_Slew(
        M1_fw_state.id_reference_pu,
        id_target_pu,
        id_slew_pu_per_s,
        M1_fw_params.control_period_s);
    M1_fw_state.id_reference_pu = FW_Clamp(
        M1_fw_state.id_reference_pu, id_min_pu, 0.0f);

    current_circle_remaining =
        (M1_fw_params.current_limit_pu * M1_fw_params.current_limit_pu) -
        (M1_fw_state.id_reference_pu * M1_fw_state.id_reference_pu);
    current_circle_remaining = FW_Max(current_circle_remaining, 0.0f);
    iq_circle_limit_pu = sqrtf(current_circle_remaining);

    iq_final_pu = FW_Clamp(iq_request_pu, 0.0f, iq_circle_limit_pu);
    if (iq_request_pu > iq_circle_limit_pu)
    {
        flags |= FW_FLAG_CURRENT_LIMITED;
    }

    M1_fw_out.id_reference_pu = M1_fw_state.id_reference_pu;
    M1_fw_out.iq_reference_pu = iq_final_pu;
    M1_fw_out.iq_limit_current_circle_pu = iq_circle_limit_pu;
    M1_fw_out.speed_pi_saturation_error_pu = iq_final_pu - iq_request_pu;
    M1_fw_out.flags = flags;
    M1_fw_state.flags = flags;

    FW_PublishObserve();
}

void FW_LimitVoltageVector(float vd_unsaturated_pu, float vq_unsaturated_pu)
{
    float magnitude;
    float scale = 1.0f;

    M1_fw_vlim.flags = FW_FLAG_BYPASS;
    M1_fw_vlim.vd_applied_pu = vd_unsaturated_pu;
    M1_fw_vlim.vq_applied_pu = vq_unsaturated_pu;
    M1_fw_vlim.scale = 1.0f;
    M1_fw_vlim.vd_saturation_error_pu = 0.0f;
    M1_fw_vlim.vq_saturation_error_pu = 0.0f;

    if ((FW_IsFinite(vd_unsaturated_pu) == 0u) ||
        (FW_IsFinite(vq_unsaturated_pu) == 0u))
    {
        M1_fw_vlim.vd_applied_pu = 0.0f;
        M1_fw_vlim.vq_applied_pu = 0.0f;
        M1_fw_vlim.magnitude_before_limit_pu = 0.0f;
        M1_fw_vlim.flags = FW_FLAG_BAD_INPUT;
        return;
    }

    magnitude = sqrtf((vd_unsaturated_pu * vd_unsaturated_pu) +
                      (vq_unsaturated_pu * vq_unsaturated_pu));
    M1_fw_vlim.magnitude_before_limit_pu = magnitude;

    if ((magnitude > M1_fw_params.voltage_hard_limit_pu) &&
        (magnitude > FW_SMALL_F))
    {
        scale = M1_fw_params.voltage_hard_limit_pu / magnitude;
        M1_fw_vlim.flags = FW_FLAG_VOLTAGE_SATURATED;
        M1_fw_out.flags |= FW_FLAG_VOLTAGE_SATURATED;
        M1_fw_flags = M1_fw_out.flags;
    }

    M1_fw_vlim.vd_applied_pu = vd_unsaturated_pu * scale;
    M1_fw_vlim.vq_applied_pu = vq_unsaturated_pu * scale;
    M1_fw_vlim.scale = scale;
    M1_fw_vlim.vd_saturation_error_pu = M1_fw_vlim.vd_applied_pu - vd_unsaturated_pu;
    M1_fw_vlim.vq_saturation_error_pu = M1_fw_vlim.vq_applied_pu - vq_unsaturated_pu;
}

float FW_BackCalculateIntegrator(float integrator,
                                 float saturation_error,
                                 float gain_per_s,
                                 float period_s,
                                 float integrator_minimum,
                                 float integrator_maximum)
{
    float corrected;

    corrected = integrator + (gain_per_s * saturation_error * period_s);
    return FW_Clamp(corrected, integrator_minimum, integrator_maximum);
}
