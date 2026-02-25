#include "mbed.h"

CAN can1(PB_12, PB_13, 1e6);
CANMessage msg;
void read_limit(bool (&is_sw_push)[5])
{
    if (can1.read(msg); msg.id == 9) // msg.idはちいさいほう
    {
        uint8_t sw = msg.data[5]; // スイッチの値の内容
        for (int i = 0; i < 5; i++)
        {
            is_sw_push[i] = (sw >> i) & 0x01;
            // シフトで判別する位を最下位ビットへ移動し、1と論理積を行うことで各位の値を判別する。
        }
    }
}
