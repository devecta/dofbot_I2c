#ifndef DOFBOT_I2C_H
#define DOFBOT_I2C_H

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <math.h>

/* Servo control addresses */
#define SERVO1_CTRL_ADDR  0x11
#define SERVO2_CTRL_ADDR  0x12
#define SERVO3_CTRL_ADDR  0x13
#define SERVO4_CTRL_ADDR  0x14
#define SERVO5_CTRL_ADDR  0x15
#define SERVO6_CTRL_ADDR  0x16

/* Servo read addresses */
#define SERVO1_READ_ADDR  0x31
#define SERVO2_READ_ADDR  0x32
#define SERVO3_READ_ADDR  0x33
#define SERVO4_READ_ADDR  0x34
#define SERVO5_READ_ADDR  0x35
#define SERVO6_READ_ADDR  0x36

/* Default movement time (500ms) */
#define DEFAULT_MOVE_TIME 500

/* Position range */
#define MIN_POSITION 96
#define MAX_POSITION 4000

/* Angle range (adjust these if your servo has different range) */
#define MIN_ANGLE 0.0f    // 0 degrees
#define MAX_ANGLE 180.0f  // 180 degrees

/* Conversion factors */
#define POSITION_TO_ANGLE_FACTOR ((MAX_ANGLE - MIN_ANGLE) / (MAX_POSITION - MIN_POSITION))
#define ANGLE_TO_POSITION_FACTOR ((MAX_POSITION - MIN_POSITION) / (MAX_ANGLE - MIN_ANGLE))

void init_i2c(void);
int servo_set_position(uint8_t reg, uint8_t id, uint16_t duty);
float position_to_angle(uint16_t position);
uint16_t angle_to_position(float angle);
int servo_set_angle(uint8_t servo_addr, float angle, uint8_t id);
int servo_read_position(uint8_t servo_addr, uint16_t *position);
int servo_read_angle(uint8_t servo_addr, uint16_t *angle);

#endif
