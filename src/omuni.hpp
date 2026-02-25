#include "mbed.h"

void omuni(float (&mokuhyou)[4], float lx, float ly, float rx, bool muki, float sokudo[4])
{
    float power = hypot(lx, ly);
    float angle = atan2(ly, -lx);
    // float num2 = rx;
    for (int i = 0; i < 4; i++)
    {
        mokuhyou[i] = (sin((M_PI / 180 * (90 * i + 45)) + angle) * power * 4 ) * (muki * -2 + 1) + rx * -5;

        // printf("mokuhyou[%d]:%f\n", i, mokuhyou[i]);
    }
}

void gyaku_undou(float (&jibunnoiti)[3], int16_t undou_encoder[4], int haba, int taiya)
{
    static float issyuu = 0.1811 * sqrt(2) / 2048;
    static float susumu = taiya * M_PI / 2048 / 1000;
    // printf("自己位置: %f,%f\n", issyuu, susumu);
    jibunnoiti[0] = (undou_encoder[0] + undou_encoder[1] + undou_encoder[2] + undou_encoder[3]) / 4.0;
    static int16_t temp[4] = {0};
    for (int i = 0; i < 4; i++)
    {
        temp[i] = (undou_encoder[i] - jibunnoiti[0]);
    }
    jibunnoiti[0] *= issyuu;
    jibunnoiti[1] = (-temp[0] + temp[1] + temp[2] - temp[3]) / 4 * susumu;
    jibunnoiti[2] = -(-temp[0] - temp[1] + temp[2] + temp[3]) / 4 * susumu;
}