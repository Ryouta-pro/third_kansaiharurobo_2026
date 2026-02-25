#include "mbed.h"

bool pid_mode = false;
float p_gain[4] = {0.0};
float i_gain[4] = {0.0};
float d_gain[4] = {0.0};

void pid_set(float pid_gain[4][3], int _dt, bool _pid_mode)
{
    for (int i = 0; i < 4; i++)
    {
        p_gain[i] = pid_gain[i][0];
        i_gain[i] = pid_gain[i][1];
        d_gain[i] = pid_gain[i][2];
    }
    pid_mode = _pid_mode;
}
int pwm_output[4] = {0};
void pid_omuni(int16_t (&pwm_value)[4], int16_t encoder_value[4], float want_value[4])
{
    static float i_control = 0;
    static int16_t before_encoder[4] = {0};
    static int before_error[4] = {0};
    static int before_p_control[4] = {0};
    for (int i = 0; i < 4; i++)
    {
        int error = (int)(want_value[i] * 2048 - ((encoder_value[i] - before_encoder[i]) * 1000 / 20));
        int p_control = error - before_error[i];
        int d_control = p_control - before_p_control[i];

        int du = p_gain[i] * p_control + i_gain[i] * error * 20 / 1000 - d_gain[i] * d_control;
        pwm_output[i] += du;
        pwm_value[i] = std::min(std::max(pwm_output[i], -10000), 10000);

        before_p_control[i] = p_control;
        before_error[i] = error;
        before_encoder[i] = encoder_value[i];
    }
}

void pid_yaguratati(float (&hiritu_value), float jikoiti, float want_value)
{

    static float i_control = 0;
    static float before_error = 0;
    static float before_p_control = 0;
    static float pwm_output = 0;

    float error = want_value - jikoiti;
    float p_control = error - before_error;
    float d_control = p_control - before_p_control;
    // printf("自己位置: %f\n", p_control);

    float du = 0.5 * p_control + 0 * error * 100 / 1000 - 0 * d_control;
    pwm_output += du;
    hiritu_value = std::min(std::max(pwm_output, -5.0f), 5.0f);

    before_p_control = p_control;
    before_error = error;
}