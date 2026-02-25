#include <iostream>
#include "omuni.hpp"
#include "pid.hpp"
// #include "sencer_read.hpp"
#include "kikou.hpp"
#include "controler.hpp"
#include "FIRSTPENGUIN.hpp"
#include <cmath>

CAN can(PB_12, PB_13, 1e6);
CANMessage msg;
float pwm_ratio[4] = {0, 0, 0, 0};
bool senkai = 0;
bool saikyoudokusoumo_do = 0;
bool muki = 0;
bool reset = 0;
int dt1 = 100;
Ticker tick;
int16_t pwm[4] = {0};
int16_t pid_value[4] = {0};
int16_t before_penguin[4] = {0};
int16_t encoder_value[4] = {0, 0, 0, 0};
int16_t encoder_initial[4] = {0};
// int moter_move[4] = {420, 970, 710, 950};
int moter_inclination[4] = {1775, 1775, 1775, 1775};
int omuni_tire = 100;
float omuni_hiritu = 0;
int omuni_haba = 695 - 71.41 * 2;
float jikoiti[3] = {0, 0, 0}; // 回転,x,y
bool limit[5] = {0};
int dt = 20;
static bool force_pwm_active = false;
static Timer force_pwm_timer;
float sokudohi[4] = {1, 1, 1, 1};
float yagura_mokuhyou = -2.0;
bool fast_check = 1;
constexpr uint32_t can_id = 35;      // FPのCAN通信のIDを設定
constexpr uint32_t can_id1 = 30;     // FPのCAN通信のIDを設定
FirstPenguin penguin(can_id, can);   // FPの設定
FirstPenguin penguin1(can_id1, can); // FPの設定
float pid_gain[4][3] = {
    {0.2, 0., 0.1},
    {0.1, 0., 0.1},
    {0.1, 0., 0.1},
    {0.1, 0., 0.1}};
float pid_gain1[4][3] = {
    {4, 0, 0},
    {4, 0, 0},
    {4, 0, 0},
    {4, 0, 0}};
bool hobo_ticker(int ms, int timer_num)
{
    static Timer timer[2];
    static bool started[2] = {false};
    if (!started[timer_num])
    {
        timer[timer_num].start();
        started[timer_num] = true;
    }
    if (timer[timer_num].read_ms() >= ms)
    {
        timer[timer_num].reset();
        return true;
    }
    return false;
}

void read_encoder(int16_t (&encoder)[4])
{
    can.read(msg);
    penguin.read(msg);
    if (fast_check)
    {
        encoder_initial[0] = penguin.receive[0].enc;
        encoder_initial[1] = penguin.receive[1].enc;
        encoder_initial[2] = penguin.receive[2].enc;
        encoder_initial[3] = penguin.receive[3].enc;
    }
    else
    {
        encoder[0] = penguin.receive[0].enc - encoder_initial[0];
        encoder[1] = penguin.receive[1].enc - encoder_initial[1];
        encoder[2] = penguin.receive[2].enc - encoder_initial[2];
        encoder[3] = penguin.receive[3].enc - encoder_initial[3];
    }
}

void read_limit(bool (&is_sw_push)[5])
{
    if (can.read(msg); msg.id == 9) // msg.idはちいさいほう
    {
        uint8_t sw = msg.data[5]; // スイッチの値の内容
        for (int i = 0; i < 5; i++)
        {
            is_sw_push[i] = (sw >> i) & 0x01;
            // シフトで判別する位を最下位ビットへ移動し、1と論理積を行うことで各位の値を判別する。
        }
    }
}

void omuni_syori()
{
    omuni(pwm_ratio, stick_value["lx"], stick_value["ly"], stick_value["rx"], muki, sokudohi);
    pid_set(pid_gain, dt, false);
    pid_omuni(pid_value, encoder_value, pwm_ratio);
}

void senkai_syori()
{
    omuni(pwm_ratio, 0, 0, 0, muki, sokudohi);
    pid_set(pid_gain, dt, false);
    pid_omuni(pid_value, encoder_value, pwm_ratio);
}

void yagura_syori()
{
    omuni(pwm_ratio, -omuni_hiritu, 0, 0, muki, sokudohi);
    pid_set(pid_gain, dt, false);
    pid_omuni(pid_value, encoder_value, pwm_ratio);
}

int main()
{
    while (1)
    {
        // float power = hypot(stick_value["lx"], stick_value["ly"]);
        // float angle = atan2(stick_value["ly"], stick_value["lx"]);
        // for (int i = 0; i < 4; i++)
        // {
        //     pwm_ratio[i] = sin((M_PI / 180 * (90 * i + 45)) + angle) * power * 5000;
        // }
        // pwm_ratio[0] = 1;
        if (controller["L3"])
        {
            if (reset)
            {
                muki ^= true;
                reset = 0;
            }
        }
        else
        {
            reset = 1;
        }
        // if (controller["ci"] || controller["sq"])
        // {
        //     senkai = 1;
        // }
        if (controller["OP"])
        {
            // saikyoudokusoumo_do = 1;
            fast_check = 0;
            pwm_output[0] = 0;
            pwm_output[1] = 0;
            pwm_output[2] = 0;
            pwm_output[3] = 0;
        }
        if (controller["SH"])
        {
            saikyoudokusoumo_do = 1;
            // fast_check = 0;
        }

        read_encoder(encoder_value);
        read_limit(limit);
        read_controller();

        // tick.attach(&omuni_syori, 20ms);
        if (hobo_ticker(dt, 1))
        {
            if (saikyoudokusoumo_do)
            {
                // pid_set(pid_gain, dt, true);
                pid_yaguratati(omuni_hiritu, jikoiti[2], yagura_mokuhyou);
            }
            else if (senkai)
            {
                pid_set(pid_gain1, dt, true);
                pid_omuni(pid_value, encoder_value, pwm_ratio);
            }
            else
            {
                for (int i = 0; i < 4; i++)
                {
                    sokudohi[i] = 1; // 速度を計算
                }
            }
        }

        if (hobo_ticker(dt, 0))
        {
            gyaku_undou(jikoiti, encoder_value, omuni_haba, omuni_tire);
            if (saikyoudokusoumo_do)
            {
                yagura_syori();
                if (limit[3])
                {
                    saikyoudokusoumo_do = 0;
                }
            }
            else if (senkai)
            {
                senkai_syori();
            }
            else
            {
                omuni_syori();
            }
            for (int i = 0; i < 4; i++)
            {
                penguin.pwm[i] = pwm_ratio[i] * moter_inclination[i] + pid_value[i];
                penguin.pwm[i] = std::min(std::max((int)penguin.pwm[i], -15000), 15000);
            }

            pwm_calculation(pwm[0], controller["L1"], controller["R1"], 17500);           // アームの展開
            pwm_calculation(pwm[1], controller["u"], controller["d"], 15000);             // 今なう昇降
            pwm_calculation(pwm[2], controller["l"], controller["r"], 15000);             // 今なう回転
            pwm_calculation(pwm[3], controller["R2"], controller["L2"], 8000);            // アームの開閉
            pwm_calculation(penguin1.pwm[0], controller["cr"], controller["tri"], 15000); // アーム昇降

            sensor_processing(pwm[0], limit[1], 1);
            sensor_processing(pwm[0], !limit[0], 0);
            sensor_processing(penguin1.pwm[0], limit[2], 1);
            sensor_processing(penguin1.pwm[0], limit[3], 0);
            if (controller["PS"])
            {
                // PS 押下で 3 秒間 pwm[3] を強制する（非ブロッキング）
                if (!force_pwm_active)
                {
                    force_pwm_active = true;
                    force_pwm_timer.reset();
                    force_pwm_timer.start();
                }
            }
            if (force_pwm_active)
            {
                pwm[3] = -2000;
                if (force_pwm_timer.read_ms() >= 250)
                {
                    force_pwm_timer.stop();
                    force_pwm_active = false;
                    pwm[3] = 0;
                    // 必要ならここで pwm[3] を元の値に戻す（例: pwm[3] = 0;）
                }
            }
        }
        static int dbg_cnt = 0;
        if (++dbg_cnt % 50 == 0)
        {
            // dbg_cnt++;
            // printf("a\n");
            // printf("%d\n",dbg_cnt);
            // char fukasei[4] = {'\0', '\0', '\0', '\0'};
            // if (before_error[0] > 0)
            // {
            //     printf("正\n");
            // }
            // else if (before_error[0] < 0)
            // {
            //     printf("負\n");
            // }
            // else
            // {
            //     printf("零\n");
            // }

            // printf("stick_value: lx:%f, ly:%f, rx:%f, ry:%f\n",
            //     stick_value["lx"], stick_value["ly"], stick_value["rx"], stick_value["ry"]);
            printf("sencer%d,%d,%d,%d,%d\n", limit[0], limit[1], limit[2], limit[3], limit[4]);
            // printf("hi: %f\n", omuni_hiritu);
            // printf("自己位置: %f,%f,%f\n", jikoiti[0], jikoiti[1], jikoiti[2]);
            // printf("PWM: %d,%d,%d,%d\n", before_error[0], before_error[1], before_error[2], before_error[3]);
            // printf("enc: %d,%d,%d,%d\n", encoder_initial[0], encoder_initial[1], encoder_initial[2], encoder_initial[3]);
            // printf("%d\n",encoder_value[0]-encoder_value[2]);
            // printf("enc: %d,%d,%d,%d\n", encoder_value[0], encoder_value[1], encoder_value[2], encoder_value[3]);
            // printf("PWM: %d,%d,%d,%d,%d\n", pwm[0], pwm[1], pwm[2], pwm[3],penguin1.pwm[0]);
            // printf("PWM: %d,%d,%d,%d\n", penguin.pwm[0], penguin.pwm[1], penguin.pwm[2], penguin.pwm[3]);
        }

        penguin.send();
        penguin1.send();

        CANMessage msg(2, (const uint8_t *)pwm, 8);
        can.write(msg);
    }
}
