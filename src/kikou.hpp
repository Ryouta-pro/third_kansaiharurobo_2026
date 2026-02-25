#include "mbed.h"

// PWM計算関数
void pwm_calculation(int16_t(&pwm_value), bool button1, bool button2, int value)
{
    pwm_value = (button1 - button2) * value;
}

void sensor_processing(int16_t(&pwm_value), bool limit, bool up_down)
{
    if (limit && ((pwm_value > 0) == up_down))
    {
        pwm_value = 0;
    }
}