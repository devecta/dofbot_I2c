#include "dofbot_i2c.h"

/* I2C device */
const struct device *i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c2));

void init_i2c(void)
{
    if (!device_is_ready(i2c_dev)) {
        printk("I2C device not ready\n");
        return;
    }
    
    // Set I2C configuration if needed
    // i2c_configure(i2c_dev, I2C_SPEED_SET(I2C_SPEED_STANDARD) | I2C_MODE_MASTER);
    
    printk("I2C device initialized\n");
}

/**
 * @brief Convert servo position to angle in degrees
 * 
 * @param position Servo position (96-4000)
 * @return float Angle in degrees (0-180)
 */
float position_to_angle(uint16_t position)
{
    if (position < MIN_POSITION) position = MIN_POSITION;
    if (position > MAX_POSITION) position = MAX_POSITION;
    
    return MIN_ANGLE + (position - MIN_POSITION) * POSITION_TO_ANGLE_FACTOR;
}

/**
 * @brief Convert angle in degrees to servo position
 * 
 * @param angle Angle in degrees (0-180)
 * @return uint16_t Servo position (96-4000)
 */
uint16_t angle_to_position(float angle)
{
    if (angle < MIN_ANGLE) angle = MIN_ANGLE;
    if (angle > MAX_ANGLE) angle = MAX_ANGLE;
    
    return MIN_POSITION + (uint16_t)roundf((angle - MIN_ANGLE) * ANGLE_TO_POSITION_FACTOR);
}

/**
 * @brief Set servo position by angle
 * 
 * @param servo_addr Servo control address (0x11-0x16)
 * @param angle Target angle in degrees (0-180)
 * @param move_time Movement time in milliseconds (0 for fastest)
 * @return int 0 on success, negative error code on failure
 */
int servo_set_angle(uint8_t servo_addr, float angle, uint8_t id)
{
    uint16_t position = angle_to_position(angle);
    return servo_set_position(servo_addr, id, position);
}

/**
 * @brief Set servo position
 * 
 * @param servo_addr Servo control address (0x11-0x16)
 * @param position Target position (96-4000)
 * @param move_time Movement time in milliseconds (0 for fastest)
 * @return int 0 on success, negative error code on failure
 */
int servo_set_position(uint8_t reg, uint8_t id, uint16_t duty)
{
    uint8_t high_byte = (duty >> 8) & 0xFF;
    uint8_t low_byte  = duty & 0xFF;

    uint8_t tx_buf[4] = {reg, high_byte, id, low_byte};
    return i2c_write(i2c_dev, tx_buf, sizeof(tx_buf), 0x15);
}

/**
 * @brief Read servo position from a bus servo.
 *
 * @param servo_id Servo number (1-6)
 * @param position Pointer to store the read position (96-4000)
 * @return 0 on success, negative error code on failure
 */
int servo_read_position(uint8_t servo_id, uint16_t *position)
{
    if (servo_id < 1 || servo_id > 6 || !position) {
        return -EINVAL;
    }

    const uint8_t device_addr = 0x15;   // Confirm this is your servo controller's I2C address
    uint8_t read_reg = 0x31 + (servo_id - 1); // Register for this servo's position read
    uint8_t trigger = 0x01;
    uint8_t read_buf[2];
    int ret;

    // Step 1: Write trigger byte (0x01) to the register (register write)
    uint8_t write_buf[2] = {read_reg, trigger};
    ret = i2c_write(i2c_dev, write_buf, 2, device_addr);
    if (ret < 0) {
        printk("Failed to write trigger: %d\n", ret);
        return ret;
    }

    // Step 2: Delay 5ms to allow servo to prepare position data
    k_msleep(5);

    // Step 3: Read 2 bytes from the register using i2c_write_read
    // This sends the register address, then reads 2 bytes in one transaction
    ret = i2c_write_read(i2c_dev, device_addr, &read_reg, 1, read_buf, 2);
    if (ret < 0) {
        printk("Failed to read position: %d\n", ret);
        return ret;
    }

    *position = (read_buf[0] << 8) | read_buf[1];
    return 0;
}

/**
 * @brief Read servo angle
 * 
 * @param servo_addr Servo read address (0x31-0x36)
 * @param angle Pointer to store the read angle in degrees
 * @return int 0 on success, negative error code on failure
 */
int servo_read_angle(uint8_t servo_addr, uint16_t *angle)
{
    uint16_t position;
    int ret = servo_read_position(servo_addr, &position);
    if (ret == 0) {
        *angle = position_to_angle(position);
    }
    return ret;
}

