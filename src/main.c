#include "dofbot_i2c.h"

void main(void)
{
    
    init_i2c();
#if 0
    uint16_t angle = 0;
    bool direction = true;

    while (1) {
        servo_set_position(SERVO1_CTRL_ADDR, 0x02, angle);
        servo_set_position(SERVO2_CTRL_ADDR, 0x03, 180 - angle);
        if (direction) {
            angle += 10;
            if (angle >= 180) {
                direction = false;
            }
        } else {
            angle -= 10;
            if (angle <= 180) {
                direction = true;
            }
        }

        k_msleep(500);
    }

    uint16_t angel;
    bool ret;
    ret = servo_read_angle(0, &angel);
    if (ret == 0) {
        printk("Servo 1 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
    ret = servo_read_angle(1, &angel);
    if (ret == 0) {
        printk("Servo 2 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
    ret = servo_read_angle(2, &angel);
    if (ret == 0) {
        printk("Servo 3 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
    ret = servo_read_angle(3, &angel);
    if (ret == 0) {
        printk("Servo 4 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
    ret = servo_read_angle(4, &angel);
    if (ret == 0) {
        printk("Servo 1 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
    ret = servo_read_angle(5, &angel);
    if (ret == 0) {
        printk("Servo 1 position: %d\n", angel);
    } else {
        printk("Read servo failed: %d\n", ret);
    }
#endif
}


