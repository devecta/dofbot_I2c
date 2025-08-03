
#include <zephyr/net/lwm2m.h>
#include "dofbot_i2c.h"

int main(void)
{
    /* Initialize hardware */
    init_i2c();
}
#ifdef TESTING_SERVO
{   uint16_t angle = 0;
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

}

#define NUM_SERVOS 6
#define SERVO_OBJ_ID 1024
#define MAX_ANGLE 180.0f
#define POSITION_THRESHOLD 1.0f
#define UPDATE_INTERVAL_MS  500

#define SERVO_POSITION_MIN 96
#define SERVO_POSITION_MAX 4000

struct servo_state {
    float angle;                // Target angle (degrees)
    float last_reported_pos;   // Last position for observation push
    bool observed;             // If observed by a client
};
static struct servo_state servo_states[NUM_SERVOS];

static struct k_work_delayable servo_update_work;
static const uint8_t servo_ctrl_addr[NUM_SERVOS] = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16};
static const uint8_t servo_read_addr[NUM_SERVOS] = {0x31, 0x32, 0x33, 0x34, 0x35, 0x36};


// --- LwM2M Callbacks ---

static int angle_write_cb(uint16_t obj_inst_id, uint16_t res_id,
                        uint16_t res_inst_id, uint8_t *data, uint16_t data_len,
                        bool last_block, size_t total_size)
{
    float angle;
    memcpy(&angle, data, MIN(sizeof(angle), data_len));
    if (angle < 0.0f || angle > MAX_ANGLE)
        return -EINVAL;

    servo_states[obj_inst_id].angle = angle;

    uint16_t pos = angle_to_position(angle);
    servo_set_position(servo_ctrl_addr[obj_inst_id], obj_inst_id, pos);
    return 0;
}

static int move_exec_cb(uint16_t obj_inst_id, uint8_t *args,
                        uint16_t args_len)
{
    float angle = servo_states[obj_inst_id].angle;
    uint16_t pos = angle_to_position(angle);
    servo_set_position(servo_ctrl_addr[obj_inst_id], obj_inst_id, pos);
    return 0;
}

static int position_read_cb(uint16_t obj_inst_id, uint16_t res_id,
                        uint16_t res_inst_id, uint8_t *data,
                        uint16_t data_len, bool last_block, size_t total_size)
{
    float angle = 0;
    if (servo_read_angle(servo_read_addr[obj_inst_id], &angle) == 0) {
        memcpy(data, &angle, sizeof(float));
        return sizeof(float);
    } else {
        memset(data, 0, sizeof(float));
        return sizeof(float);
    }
}

static void update_servo_positions(struct k_work *work)
{
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (servo_states[i].observed) {
            float angle;
            if (servo_read_angle(servo_read_addr[i], &angle) == 0 &&
                fabsf(angle - servo_states[i].last_reported_pos) >= POSITION_THRESHOLD) {
                //lwm2m_engine_set_float(LWM2M_OBJ(SERVO_OBJ_ID, i, 2), angle);
                servo_states[i].last_reported_pos = angle;
            }
        }
    }
    k_work_schedule(&servo_update_work, K_MSEC(UPDATE_INTERVAL_MS));
}

static int observe_cb(uint16_t obj_inst_id, uint16_t res_id,
                      uint16_t res_inst_id, bool observe, void *user_data)
{
    if (obj_inst_id >= NUM_SERVOS) return -EINVAL;
    servo_states[obj_inst_id].observed = observe;
    return 0;
}

// --- Init Helper ---
static void servo_lwm2m_object_init(void)
{
    //for (int i = 0; i < NUM_SERVOS; i++) {
        
        
        /*// Resource 0: Target Angle [RW]
        lwm2m_set_float(LWM2M_OBJ(SERVO_OBJ_ID, i, 0), MAX_ANGLE / 2);
        lwm2m_engine_register_post_write_callback(LWM2M_OBJ(SERVO_OBJ_ID, i, 0), angle_write_cb);

        // Resource 1: Move Command [Exec]
        lwm2m_engine_register_exec_callback(LWM2M_OBJ(SERVO_OBJ_ID, i, 1), move_exec_cb);

        // Resource 2: Position Feedback [RO, Observable]
        lwm2m_engine_register_read_callback(LWM2M_OBJ(SERVO_OBJ_ID, i, 2), position_read_cb);
        //lwm2m_engine_register_observe_callback(LWM2M_OBJ(SERVO_OBJ_ID, i, 2), observe_cb);

        // Optional: Resource 3: Servo index (RO)
        lwm2m_set_s32(&LWM2M_OBJ(SERVO_OBJ_ID, i, 3), i);*/

        // State
        //servo_states[i].angle = MAX_ANGLE / 2;
        //servo_states[i].observed = false;
        //servo_states[i].last_reported_pos = MAX_ANGLE / 2;
    //}
}


void main(void)
{
    init_i2c();

    servo_lwm2m_object_init();

    k_work_init_delayable(&servo_update_work, update_servo_positions);
    k_work_schedule(&servo_update_work, K_MSEC(UPDATE_INTERVAL_MS));

    while (1) {
        k_sleep(K_SECONDS(1));
    }
}
#endif
