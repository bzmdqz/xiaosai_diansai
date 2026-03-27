#include "pid.h"
#include <string.h>
#include <math.h>
// Ensure symbol visible to C parser in this translation unit
extern float DWT_GetDeltaT(uint32_t *cnt_last);

#define PID_MAX_VALID_DT_S 0.20f

 // Local helpers
 enum { NOW = 0, LAST = 1, LLAST = 2 };

 static void CheckPointer(float *get, PIDInstance *pid)
{
    pid->get_data = get;
}

static void trapezoid_integral(PIDInstance *pid)
{
    pid->Iterm = ((pid->err[NOW] + pid->err[LAST]) * 0.5f) * pid->dt;
}

static void changing_integration(PIDInstance *pid)
{
    float cur_err = fabsf(pid->err[NOW]);
    if (cur_err > pid->config.Integral_Max)
    {
        pid->Iterm = 0.0f;
    }
    else if (cur_err > pid->config.Integral_Min)
    {
        float denom = (pid->config.Integral_Max - pid->config.Integral_Min);
        if (denom != 0.0f)
            pid->Iterm *= (pid->config.Integral_Max - cur_err) / denom;
    }
}

static void f_integral_limit(PIDInstance *pid)
{
    pid->iout = abs_clip(pid->iout, pid->config.IntegralLimit);
}

static void differential_forward(PIDInstance *pid)
{
    pid->dout = pid->config.Kd * (pid->get[LAST] - pid->get[NOW]) / pid->dt;
}

static void derivative_filter(PIDInstance *pid)
{
    float alpha = pid->dt / (pid->dt + pid->config.D_LPF);
    float dalpha = pid->config.D_LPF / (pid->dt + pid->config.D_LPF);
    pid->dout = pid->dout * alpha + pid->last_dout * dalpha;
}

static void output_filter(PIDInstance *pid)
{
    float alpha = pid->dt / (pid->dt + pid->config.Output_LPF);
    float dalpha = pid->config.Output_LPF / (pid->dt + pid->config.Output_LPF);
    pid->pos_out = pid->pos_out * alpha + pid->last_pos_out * dalpha;
}

static void apply_improvements(PIDInstance *pid)
{
    uint8_t mask = pid->config.Improve;
    if (mask & PID_IMPROVE_TRAPEZOID_INTEGRAL) trapezoid_integral(pid);
    if (mask & PID_IMPROVE_CHANGING_INTEGRATION) changing_integration(pid);
    if (mask & PID_IMPROVE_DIFFERENTIAL_FORWARD) differential_forward(pid);
    if (mask & PID_IMPROVE_DERIVATIVE_FILTER) derivative_filter(pid);
    if (mask & PID_IMPROVE_INTEGRAL_LIMIT) f_integral_limit(pid);
}


void PID_InitObject(PID_Object *obj)
{
    if (!obj) return;
    memset(obj, 0, sizeof(*obj));
}

void PID_SetConfig_Single(PID_Object *obj, PID_Init_Config_s *config, float *get)
{
    if (!obj) return;
    obj->pid_num = 1;
    memset(&obj->pidinstance[0], 0, sizeof(PIDInstance));
    obj->pidinstance[0].config = *config;
    CheckPointer(get, &obj->pidinstance[0]);
}

void PID_SetConfig_SingleFollow(PID_Object *obj, float *get)
{
    if (!obj) return;
    CheckPointer(get, &obj->pidinstance[0]);
}

void PID_SetConfig_Dual(PID_Object *obj, PID_Init_Config_s *configpos, PID_Init_Config_s *configv, float *getpos, float *getv)
{
    if (!obj) return;
    obj->pid_num = 2;
    memset(&obj->pidinstance[0], 0, sizeof(PIDInstance));
    obj->pidinstance[0].config = *configv;
    CheckPointer(getv, &obj->pidinstance[0]);

    memset(&obj->pidinstance[1], 0, sizeof(PIDInstance));
    obj->pidinstance[1].config = *configpos;
    CheckPointer(getpos, &obj->pidinstance[1]);
}

void PID_ClearAll(PID_Object *obj)
{
    if (!obj) return;
    memset(obj->pidinstance, 0, sizeof(obj->pidinstance));
}

void PID_ClearI(PID_Object *obj)
{
    if (!obj) return;
    for (int i=0;i<2;i++) obj->pidinstance[i].iout = 0.0f;
}

static float pid_calc(PIDInstance *pid, float now_get, float now_set)
{
    pid->dt = DWT_GetDeltaT(&pid->dwt_count);
    if (pid->dt > PID_MAX_VALID_DT_S) return 0.0f;

    pid->get[NOW] = now_get;
    pid->set[NOW] = now_set;
    pid->err[NOW] = now_set - now_get;

    pid->derr = pid->err[NOW] - pid->err[LAST];

    if ((pid->config.max_err > 0.0f && fabsf(pid->err[NOW]) > pid->config.max_err) ||
        (pid->config.deadband > 0.0f && fabsf(pid->err[NOW]) < pid->config.deadband))
    {
        return 0.0f;
    }

    if (pid->config.pid_mode == PID_MODE_POSITION)
    {
        pid->pout = pid->config.Kp * pid->err[NOW];
        pid->Iterm = pid->config.Ki * pid->err[NOW] * pid->dt;
        pid->dout = pid->config.Kd * (pid->err[NOW] - pid->err[LAST]) / pid->dt;

        apply_improvements(pid);

        pid->iout += pid->Iterm;
        pid->pos_out = pid->pout + pid->iout + pid->dout;

        if (pid->config.Improve & PID_IMPROVE_OUTPUT_FILTER) output_filter(pid);

        pid->pos_out = abs_clip(pid->pos_out, pid->config.MaxOutput);
    }
    else // DELTA
    {
        pid->pout = pid->config.Kp * (pid->err[NOW] - pid->err[LAST]);
        pid->iout = pid->config.Ki * pid->err[NOW];
        pid->dout = pid->config.Kd * (pid->err[NOW] - 2.0f * pid->err[LAST] + pid->err[LLAST]);

        pid->iout = abs_clip(pid->iout, pid->config.IntegralLimit);
        pid->delta_u = pid->pout + pid->iout + pid->dout;
        pid->delta_out = pid->last_delta_out + pid->delta_u;

        pid->delta_out = abs_clip(pid->delta_out, pid->config.MaxOutput);
        pid->last_delta_out = pid->delta_out;
    }

    pid->last_pos_out = pid->pos_out;
    pid->last_dout = pid->dout;
    pid->last_iterm = pid->Iterm;

    pid->err[LLAST] = pid->err[LAST];
    pid->err[LAST] = pid->err[NOW];
    pid->get[LLAST] = pid->get[LAST];
    pid->get[LAST] = pid->get[NOW];
    pid->set[LLAST] = pid->set[LAST];
    pid->set[LAST] = pid->set[NOW];

    // NaN checks
    if (isnan(pid->iout)) pid->iout = 0.0f;
    if (isnan(pid->pout)) pid->pout = 0.0f;
    if (isnan(pid->dout)) pid->dout = 0.0f;

    return (pid->config.pid_mode == PID_MODE_POSITION) ? pid->pos_out : pid->delta_out;
}

float PID_Handle(PID_Object *obj, float target)
{
    if (!obj) return 0.0f;
    if (obj->pid_num == 1)
    {
        return pid_calc(&obj->pidinstance[0], *obj->pidinstance[0].get_data, target);
    }
    else if (obj->pid_num == 2)
    {
        float output_pos = pid_calc(&obj->pidinstance[1], *obj->pidinstance[1].get_data, target);
        return pid_calc(&obj->pidinstance[0], *obj->pidinstance[0].get_data, output_pos);
    }
    return 0.0f;
}
