/*!
    \file  user_app.c
    \brief 用户应用代码 - 多模式控制系统
*/

#include <stdio.h>
#include "delay.h"
#include "e1.h"
#include "e2.h"
#include "e3.h"
#include "s1.h"
#include "s2.h"
#include "s5.h"
#include "s6.h"
#include "FreeRTOS.h"
#include "task.h"

// 定义模式状态
enum mode_t {
    INIT,
    NFC_CHECK,
    MODE_SELECTION,
    MODE1,
    MODE2,
    MODE3,
    MODE4,
    MODE5,
    DETECT_FRONT,
    DETECT_LEFT,
    DETECT_RIGHT,
    DETECT_BACK
};

static enum mode_t mode = INIT;
static float ll = 1500;  // 与终点距离先设置为1500
static char buf[10] = {0};
static unsigned int distance = 0;
static unsigned char position = 50;
static unsigned char speed = 50;  // 使用static避免与i2c_test.c中的speed冲突
static char key = 0;
static char display_mode = 'P';  // position, speed
static unsigned char patrol_position = 50;
static char patrol_direction = 1;

/* MODE3 六轴体感控制校准量
 * 原程序直接用 acc_x/acc_y 的绝对阈值判断，很多实验箱实际读数
 * 在水平状态下并不刚好为0，导致前后左右倾斜时不容易触发。
 * 这里进入 MODE3 后先记录一次基准值，后续用“当前值-基准值”判断倾斜。
 */
static unsigned char mode3_calibrated = 0;
static float mode3_base_x = 0.0f;
static float mode3_base_y = 0.0f;
static float mode3_base_z = 0.0f;

s2_imu_t imu_value;
s2_ths_t ths_value;
unsigned int illuminance = 0;  // 光照强度

// 前向声明
void update_display(char* message);
void update_display_distance(unsigned int distance);
static float local_abs_float(float value);
static unsigned char mode3_imu_value_valid(s2_imu_t value);
void mode2_patrol_warning(void);
void adjust_speed_and_position_based_on_distance(unsigned int distance);  // 模式一，避障模式
void mode3_direction_control(char key);
void mode4_environment_monitoring(char key);
void mode5_distance_tracking(void);

/*!
    \brief      用户应用任务
    \param[in]  pvParameters: 任务参数（未使用）
    \param[out] none
    \retval     none
*/
void user_app_task(void *pvParameters)
{
    // 初始化设备
    e1_tube_info = e1_tube_init();
    e1_led_info = e1_led_init();  // LED灯初始化
    e2_fan_info = e2_fan_init();
    e3_curtain_info = e3_curtain_init();
    s1_key_info = s1_key_init();
    s2_imu_info = s2_imu_init();  // S2六轴传感器初始化
    s2_ths_info = s2_ths_init();  // S2温湿度传感器初始化
    s2_illuminance_info = s2_illuminance_init();  // S2光照强度传感器初始化
    s5_nfc_info = s5_nfc_init();  // NFC初始化
    s6_ultrasonic_info = s6_ultrasonic_init();
    
    update_display("HELO");
    e3_curtain_position_set(e3_curtain_info, position);
    e2_fan_speed_set(e2_fan_info, speed);
    
    while (1)  // 主循环，模式选择
    {
        key = s1_key_value_get(s1_key_info);  // 识别S1按键，进入不同模式
        ll -= (float)speed / 40.0f;  // 距离跟随speed而减小
        
        if (key == '#') {
            mode = MODE_SELECTION;
            update_display("MODE");
            delay_ms(500);
            continue;
        }
        
        if (mode == INIT) {
            update_display("HELO");
            mode = MODE_SELECTION;
        } else if (mode == MODE_SELECTION) {
            if (key == '1') {
                mode = MODE1;
                update_display("01");
                delay_ms(1000);
            } else if (key == '2') {
                mode = MODE2;
                update_display("02");
                delay_ms(1000);
            } else if (key == '3') {
                mode = MODE3;
                display_mode = 'P';  // MODE3默认显示方向/位置
                mode3_calibrated = 0; // 每次重新进入MODE3都重新校准六轴基准
                update_display("03");
                delay_ms(1000);
            } else if (key == '4') {
                mode = MODE4;
                display_mode = 'A';  // MODE4默认进入温度显示，避免进入后无明显现象
                update_display("04");
                delay_ms(1000);
            } else if (key == '5') {
                mode = MODE5;
                update_display("05");
                delay_ms(1000);
            }
        } else if (mode == MODE1) {  // 避障下的四个方向选择
            if (key == '2') {
                mode = DETECT_FRONT;
                update_display("F");
                delay_ms(2000);
            } else if (key == '4') {
                mode = DETECT_LEFT;
                update_display("L");
                delay_ms(2000);
            } else if (key == '6') {
                mode = DETECT_RIGHT;
                update_display("R");
                delay_ms(2000);
            } else if (key == '8') {
                mode = DETECT_BACK;
                update_display("B");
                delay_ms(2000);
            }
        } else if (mode == MODE2) {
            mode2_patrol_warning();
        } else if (mode == MODE3) {
            mode3_direction_control(key);
        } else if (mode == MODE4) {
            mode4_environment_monitoring(key);
        } else if (mode == MODE5) {
            mode5_distance_tracking();
        } else if (mode == DETECT_FRONT || mode == DETECT_LEFT || 
                   mode == DETECT_RIGHT || mode == DETECT_BACK) {
            distance = s6_ultrasonic_distance_get(s6_ultrasonic_info);
            update_display_distance(distance);
            adjust_speed_and_position_based_on_distance(distance);
        }
        
        delay_ms(50);
    }
}

void update_display(char* message)
{
    if (e1_tube_info != NULL) {
        e1_tube_str_set(e1_tube_info, message);
    }
}

void update_display_distance(unsigned int distance)
{
    snprintf(buf, sizeof(buf), "%4d", distance);
    if (e1_tube_info != NULL) {
        e1_tube_str_set(e1_tube_info, buf);
    }
}

void adjust_speed_and_position_based_on_distance(unsigned int distance)  // 避障
{
    if (distance < 450) {
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 0, 0);  // 红灯快速闪烁
            delay_ms(50);
            e1_led_rgb_set(e1_led_info, 0, 0, 0);
            delay_ms(50);
        }
        
        if (mode == DETECT_FRONT) {
            speed = 0;  // 减速
            e2_fan_speed_set(e2_fan_info, speed);
        } else if (mode == DETECT_BACK) {
            speed = 100;  // 加速
            e2_fan_speed_set(e2_fan_info, speed);
        } else if (mode == DETECT_LEFT) {
            position = 0;  // 向右转
            e3_curtain_position_set(e3_curtain_info, position);
        } else if (mode == DETECT_RIGHT) {
            position = 100;  // 向左转
            e3_curtain_position_set(e3_curtain_info, position);
        }
    } else if (distance < 700) {
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 100, 0);  // 黄灯闪烁
            delay_ms(50);
            e1_led_rgb_set(e1_led_info, 0, 0, 0);
            delay_ms(50);
        }
        
        // 恢复到默认状态
        speed = 50;
        position = 50;
        e2_fan_speed_set(e2_fan_info, speed);
        e3_curtain_position_set(e3_curtain_info, position);
    } else {
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 0, 100, 0);  // 绿灯常亮
        }
        
        // 恢复到默认状态
        speed = 50;
        position = 50;
        e2_fan_speed_set(e2_fan_info, speed);
        e3_curtain_position_set(e3_curtain_info, position);
    }
}

void mode2_patrol_warning(void)  // 巡逻警戒
{
    unsigned int show_distance = 0;
    static unsigned char danger_position = 15;
    
    /*
     * MODE2 巡逻警戒显示规则：
     * 21xx = 安全巡逻，xx为距离厘米数
     * 22xx = 警戒状态，xx为距离厘米数
     * 23xx = 危险状态，xx为距离厘米数
     */
    distance = s6_ultrasonic_distance_get(s6_ultrasonic_info);
    show_distance = distance / 10;
    if (show_distance > 99) {
        show_distance = 99;
    }
    
    if (key == '*') {
        speed = 0;
        position = 50;
        e2_fan_speed_set(e2_fan_info, speed);
        e3_curtain_position_set(e3_curtain_info, position);
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 0, 0);
        }
        update_display("9999");
        delay_ms(500);
        return;
    }
    
    if (distance >= 600) {
        // 安全巡逻：目标较远，正常前进，绿灯，E3大范围扫描
        speed = 70;
        patrol_position += patrol_direction * 5;
        if (patrol_position >= 80) {
            patrol_position = 80;
            patrol_direction = -1;
        } else if (patrol_position <= 20) {
            patrol_position = 20;
            patrol_direction = 1;
        }
        position = patrol_position;
        snprintf(buf, sizeof(buf), "%04d", 2100 + show_distance);
        update_display(buf);
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 0, 100, 0);
        }
    } else if (distance >= 300) {
        // 警戒状态：目标接近，降低速度，黄灯，E3小范围扫描
        speed = 35;
        patrol_position += patrol_direction * 3;
        if (patrol_position >= 65) {
            patrol_position = 65;
            patrol_direction = -1;
        } else if (patrol_position <= 35) {
            patrol_position = 35;
            patrol_direction = 1;
        }
        position = patrol_position;
        snprintf(buf, sizeof(buf), "%04d", 2200 + show_distance);
        update_display(buf);
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 80, 0);
        }
    } else {
        // 危险状态：目标过近，停止前进，红灯，E3切换避让方向
        speed = 0;
        if (danger_position == 15) {
            danger_position = 85;
        } else {
            danger_position = 15;
        }
        position = danger_position;
        snprintf(buf, sizeof(buf), "%04d", 2300 + show_distance);
        update_display(buf);
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 0, 0);
        }
    }
    
    e2_fan_speed_set(e2_fan_info, speed);
    e3_curtain_position_set(e3_curtain_info, position);
    delay_ms(100);
}

static float local_abs_float(float value)
{
    if (value < 0.0f) {
        return -value;
    }
    return value;
}

static unsigned char mode3_imu_value_valid(s2_imu_t value)
{
    /*
     * 正常情况下，六轴任意一个加速度轴不会长期全部为0。
     * 如果 acc_x/acc_y/acc_z 以及 gyro 全部接近0，基本可以判断为六轴未初始化成功
     * 或者没有读到有效数据。此时进入故障提示，避免看起来“完全没反应”。
     */
    if (local_abs_float(value.acc_x) < 0.02f &&
        local_abs_float(value.acc_y) < 0.02f &&
        local_abs_float(value.acc_z) < 0.02f &&
        local_abs_float(value.gyro_x) < 0.5f &&
        local_abs_float(value.gyro_y) < 0.5f &&
        local_abs_float(value.gyro_z) < 0.5f) {
        return 0;
    }
    return 1;
}

void mode3_direction_control(char key)  // 体感控制模式：六轴倾斜控制方向和速度
{
    float dx = 0.0f;
    float dy = 0.0f;
    float threshold = 0.18f;     // 倾斜触发阈值，适合ICM20608的g值读数
    char action = 0;             // L/R/F/B：左/右/前/后；0：水平

    /*
     * 按键兜底：如果现场六轴芯片没有读到数据，仍然可以用SW4/SW6/SW2/SW8
     * 验证MODE3的灯光、风扇、E3执行机构逻辑。正常演示优先使用六轴倾斜。
     */
    if (key == '4') {
        action = 'L';            // SW4：模拟左倾
    } else if (key == '6') {
        action = 'R';            // SW6：模拟右倾
    } else if (key == '2') {
        action = 'F';            // SW2：模拟前倾/前进
    } else if (key == '8') {
        action = 'B';            // SW8：模拟后倾/停止
    } else if (key == '5') {
        mode3_calibrated = 0;    // SW5：重新校准当前水平姿态
    }

    /* 如果初始化失败，运行中再尝试初始化一次，解决上电瞬间I2C未稳定的问题。 */
    if (s2_imu_info == NULL || !s2_imu_info->initialized) {
        s2_imu_info = s2_imu_init();
        delay_ms(20);
    }

    imu_value = s2_imu_value_get(s2_imu_info);

    if (mode3_imu_value_valid(imu_value)) {
        if (!mode3_calibrated) {
            mode3_base_x = imu_value.acc_x;
            mode3_base_y = imu_value.acc_y;
            mode3_base_z = imu_value.acc_z;
            mode3_calibrated = 1;

            /* 校准完成提示：3050 表示MODE3已取当前姿态为中位。 */
            update_display("3050");
            if (e1_led_info != NULL) {
                e1_led_rgb_set(e1_led_info, 20, 20, 20);
            }
            position = 50;
            speed = 40;
            e3_curtain_position_set(e3_curtain_info, position);
            e2_fan_speed_set(e2_fan_info, speed);
            delay_ms(200);
            return;
        }

        dx = imu_value.acc_x - mode3_base_x;
        dy = imu_value.acc_y - mode3_base_y;

        /*
         * 先判断左右，再判断前后。若你们实际模块方向相反，只需要交换L/R或F/B即可。
         * 同时加入gyro兜底：快速转动模块时，即使加速度变化不明显，也能触发显示。
         */
        if (action == 0) {
            if (local_abs_float(dy) > threshold) {
                action = (dy > 0.0f) ? 'L' : 'R';
            } else if (local_abs_float(dx) > threshold) {
                action = (dx > 0.0f) ? 'F' : 'B';
            } else if (local_abs_float(imu_value.gyro_z) > 15.0f) {
                action = (imu_value.gyro_z > 0.0f) ? 'R' : 'L';
            } else if (local_abs_float(imu_value.gyro_y) > 15.0f) {
                action = (imu_value.gyro_y > 0.0f) ? 'F' : 'B';
            }
        }
    } else {
        /* 六轴读数无效：显示3999并红灯闪烁，提示检查S2六轴部分；按键兜底仍可用。 */
        if (action == 0) {
            update_display("3999");
            if (e1_led_info != NULL) {
                e1_led_rgb_set(e1_led_info, 100, 0, 0);
                delay_ms(80);
                e1_led_rgb_set(e1_led_info, 0, 0, 0);
            }
            delay_ms(120);
            return;
        }
    }

    if (action == 'L') {
        /* 左倾：蓝灯，E3向左侧位置 */
        position = 25;
        speed = 40;
        update_display("3100");
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 0, 0, 100);
        }
    } else if (action == 'R') {
        /* 右倾：红灯，E3向右侧位置 */
        position = 75;
        speed = 40;
        update_display("3200");
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 0, 0);
        }
    } else if (action == 'F') {
        /* 前倾：绿灯，风扇加速 */
        position = 50;
        speed = 85;
        update_display("3300");
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 0, 100, 0);
        }
    } else if (action == 'B') {
        /* 后倾：黄灯，风扇停止/减速 */
        position = 50;
        speed = 0;
        update_display("3400");
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100, 80, 0);
        }
    } else {
        /* 水平：弱白灯，中位，低速待机 */
        position = 50;
        speed = 40;
        update_display("3000");
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 20, 20, 20);
        }
    }

    e3_curtain_position_set(e3_curtain_info, position);
    e2_fan_speed_set(e2_fan_info, speed);
    delay_ms(100);
}

void mode4_environment_monitoring(char key)
{
    int temp = 0;
    int humi = 0;
    int light_percent = 0;

    if (key == '1') {
        display_mode = 'A';     // 温度
    } else if (key == '2') {
        display_mode = 'B';     // 湿度
    } else if (key == '3') {
        display_mode = 'C';     // 光照
    }

    if (display_mode == 'A') {
        ths_value = s2_ths_value_get(s2_ths_info);
        temp = (int)(ths_value.temp + 0.5f);
        if (temp < 0) temp = 0;
        if (temp > 99) temp = 99;

        /* 41xx：温度，xx为摄氏度整数。例：4128 表示28℃。 */
        snprintf(buf, sizeof(buf), "%04d", 4100 + temp);
        if (e1_tube_info != NULL) {
            e1_tube_str_set(e1_tube_info, buf);
        }
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 30, 70, 50);  // 温度：青绿色
        }
    } else if (display_mode == 'B') {
        ths_value = s2_ths_value_get(s2_ths_info);
        humi = (int)(ths_value.humi + 0.5f);
        if (humi < 0) humi = 0;
        if (humi > 99) humi = 99;

        /* 42xx：湿度，xx为相对湿度整数。例：4265 表示65%。 */
        snprintf(buf, sizeof(buf), "%04d", 4200 + humi);
        if (e1_tube_info != NULL) {
            e1_tube_str_set(e1_tube_info, buf);
        }
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 20, 20, 70);  // 湿度：蓝色
        }
    } else if (display_mode == 'C') {
        illuminance = s2_illuminance_value_get(s2_illuminance_info);
        light_percent = (int)((illuminance * 100) / 1000);
        if (light_percent < 0) light_percent = 0;
        if (light_percent > 99) light_percent = 99;

        /* 43xx：光照百分比，xx为0-99。 */
        snprintf(buf, sizeof(buf), "%04d", 4300 + light_percent);
        if (e1_tube_info != NULL) {
            e1_tube_str_set(e1_tube_info, buf);
        }
        if (e1_led_info != NULL) {
            e1_led_rgb_set(e1_led_info, 100 - light_percent, 0, 100 - light_percent);
        }
    }

    delay_ms(100);
}

void mode5_distance_tracking(void)  // 距离检测模式
{
    if (ll <= 0) {
        update_display("DONE");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));  // 终止大循环，但保持任务运行
        }
    }
    snprintf(buf, sizeof(buf), "D:%3.0f", ll);
    if (e1_tube_info != NULL) {
        e1_tube_str_set(e1_tube_info, buf);
    }
    delay_ms(500);
}

