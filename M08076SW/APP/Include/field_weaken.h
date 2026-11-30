/******************************************************************************
 * @file    field_weaken.h
 * @brief   有感转速环电压闭环弱磁
 *
 * 默认 M1_fw_enable 为 0：不接管 Id，走 CAN Idref 手动给定。
 * 置 1 且 MODE_SPEED：Id 由电压环给定，Iq 受电流圆限制，
 * 电流 PI 之后对 dq 电压做矢量硬限幅。
 *
 * 模型前馈 Id、72kW / Idc 功率限制预留未实现。
 ******************************************************************************/
#ifndef FIELD_WEAKEN_H_
#define FIELD_WEAKEN_H_

#include <stdint.h>

#define FW_FLAG_DISABLED            (1UL << 0)
#define FW_FLAG_BYPASS              (1UL << 1)
#define FW_FLAG_ACTIVE              (1UL << 2)
#define FW_FLAG_CURRENT_LIMITED     (1UL << 3)
#define FW_FLAG_POWER_LIMITED       (1UL << 4)  /* 预留 */
#define FW_FLAG_VOLTAGE_IQ_LIMITED  (1UL << 5)  /* 预留 */
#define FW_FLAG_ID_LIMITED          (1UL << 6)
#define FW_FLAG_VOLTAGE_SATURATED   (1UL << 7)
#define FW_FLAG_BAD_PARAMETER       (1UL << 8)
#define FW_FLAG_BAD_INPUT           (1UL << 9)
#define FW_FLAG_REGEN_UNSUPPORTED   (1UL << 10)

typedef struct
{
    float control_period_s;
    float base_current_a_peak;
    float current_limit_pu;

    float voltage_target_pu;
    float voltage_entry_pu;
    float voltage_entry_hold_s;
    float voltage_exit_pu;
    float voltage_hard_limit_pu;

    float fw_min_speed_rpm;
    float minimum_valid_vdc_v;
    float vs_filter_time_constant_s;
    float vs_entry_tau_up_s;
    float vs_entry_tau_down_s;

    float id_min_pu;
    float id_slew_a_per_s;
    float id_exit_slew_a_per_s;
    float id_exit_near0_a;
    float voltage_trim_ki_a_per_pu_s;
    float voltage_trim_limit_a_peak;

    /* 反饱和增益，0 表示不改速环/电流环 Ui */
    float speed_aw_gain_per_s;
    float current_aw_gain_per_s;

    /* 预留，当前为 0，ISR 不走 */
    uint16_t model_feedforward_enable;
    uint16_t power_limit_enable;
} FW_Params;

typedef struct
{
    float id_reference_pu;
    float id_voltage_trim_a_peak;
    float vs_filtered_pu;
    float vs_entry_pu;
    uint16_t active_latch;
    uint16_t vs_filter_init;
    uint16_t voltage_entry_count;
    uint32_t flags;
} FW_State;

typedef struct
{
    float id_reference_pu;
    float iq_reference_pu;
    float voltage_magnitude_pu;
    float iq_limit_current_circle_pu;
    float speed_pi_saturation_error_pu;
    uint32_t flags;
} FW_Output;

typedef struct
{
    float vd_applied_pu;
    float vq_applied_pu;
    float magnitude_before_limit_pu;
    float scale;
    float vd_saturation_error_pu;
    float vq_saturation_error_pu;
    uint32_t flags;
} FW_VoltageLimitOutput;

/* CCS 开关：0=手动 CAN Idref；1=有感转速环闭环弱磁。Init 清 0 */
extern volatile uint16_t M1_fw_enable;

extern FW_Params M1_fw_params;
extern FW_State M1_fw_state;
extern FW_Output M1_fw_out;
extern FW_VoltageLimitOutput M1_fw_vlim;

/* CCS: M1_fw_Vs_pu = light LPF (trim/exit), M1_fw_Vs_entry_pu = entry envelope */
extern float M1_fw_Vs_pu;
extern float M1_fw_Vs_raw_pu;
extern float M1_fw_Vs_entry_pu;
extern float M1_fw_Id_ref_pu;
extern volatile uint16_t M1_fw_active_latch;
extern volatile uint32_t M1_fw_flags;

void FW_Init(void);
void FW_Reset(void);
float FW_ObserveVoltageMagnitude(float vd_pu, float vq_pu);
void FW_UpdateCurrentReference(float iq_request_pu,
                               float speed_rpm,
                               float vdc_v,
                               float vd_previous_pu,
                               float vq_previous_pu);
void FW_LimitVoltageVector(float vd_unsaturated_pu, float vq_unsaturated_pu);
float FW_BackCalculateIntegrator(float integrator,
                                 float saturation_error,
                                 float gain_per_s,
                                 float period_s,
                                 float integrator_minimum,
                                 float integrator_maximum);

#endif /* FIELD_WEAKEN_H_ */
