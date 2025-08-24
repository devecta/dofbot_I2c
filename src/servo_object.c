#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <lwm2m_object.h>
#include <lwm2m_engine.h>
#include <lwm2m_resource_ids.h>
#include "dofbot_i2c.h"

LOG_MODULE_REGISTER(ipso_servo, LOG_LEVEL_INF);

#define IPSO_OBJECT_SERVO_ID        3200
#define OUTPUT_DIGITAL_STATE_ID     5500  // BOOL state/direction
#define OUTPUT_SERVO_ANGLE_ID       5503  // uint8 servo angle (0-180)
#define MAX_INSTANCE_COUNT           6

#define SERVO_VERSION_MAJOR          1
#define SERVO_VERSION_MINOR          0
#define SENSOR_NAME                  "Servo"

#define STACK_SIZE 1024
#define THREAD_PRIORITY 7

static struct k_thread my_thread_data;
static bool servo_state[MAX_INSTANCE_COUNT];
static uint8_t servo_angle[MAX_INSTANCE_COUNT];
static uint16_t angle = 0u;
static uint8_t objectIndex = 0u;

static const uint8_t servo_ctrl_addr[MAX_INSTANCE_COUNT] = {SERVO1_CTRL_ADDR, SERVO2_CTRL_ADDR, SERVO3_CTRL_ADDR, SERVO4_CTRL_ADDR, SERVO5_CTRL_ADDR, SERVO6_CTRL_ADDR};
static const uint8_t servo_read_addr[MAX_INSTANCE_COUNT] = {SERVO1_READ_ADDR, SERVO2_READ_ADDR, SERVO3_READ_ADDR, SERVO4_READ_ADDR, SERVO5_READ_ADDR, SERVO6_READ_ADDR};

static struct lwm2m_engine_obj servo_obj;
static struct lwm2m_engine_obj_field fields[] = {
    OBJ_FIELD(OUTPUT_DIGITAL_STATE_ID, RW, BOOL),
    OBJ_FIELD(OUTPUT_SERVO_ANGLE_ID, RW, U8),
};

static struct lwm2m_engine_obj_inst inst[MAX_INSTANCE_COUNT];
static struct lwm2m_engine_res res[MAX_INSTANCE_COUNT][2];
static struct lwm2m_engine_res_inst res_inst[MAX_INSTANCE_COUNT][2];

static int servo_angle_write_cb(uint16_t obj_inst_id, uint16_t res_id,
                                uint16_t res_inst_id, uint8_t *data,
                                uint16_t data_len, bool last_block, size_t total_size)
{
    memcpy(&angle, data, MIN(sizeof(angle), data_len));
    objectIndex = obj_inst_id;
    return 0;
}

static void *servo_state_read_cb(uint16_t obj_inst_id, uint16_t res_id,
                                 uint16_t res_inst_id, size_t *data_len)
{
    *data_len = sizeof(servo_state[obj_inst_id]);
    return &servo_state[obj_inst_id];
}

static void *servo_angle_read_cb(uint16_t obj_inst_id, uint16_t res_id,
                                 uint16_t res_inst_id, size_t *data_len)
{
    float angle = 0;
    if (servo_read_angle(obj_inst_id + 1, &angle) == 0) {
        //memcpy(data, &angle, sizeof(float));
        return sizeof(float);
    } else {
        //memset(data, 0, sizeof(float));
        return sizeof(float);
    }
}

static struct lwm2m_engine_obj_inst *servo_create(uint16_t obj_inst_id)
{
    int index, i = 0, j = 0;

    for (index = 0; index < MAX_INSTANCE_COUNT; index++) {
        if (!inst[index].obj) break;
    }
    if (index >= MAX_INSTANCE_COUNT) {
        LOG_ERR("No more room to create instance %u", obj_inst_id);
        return NULL;
    }

    servo_state[index] = false;
    servo_angle[index] = 0;

    (void)memset(res[index], 0, sizeof(res[index]));
    init_res_instance(res_inst[index], 2);

    /* State resource */
    INIT_OBJ_RES(OUTPUT_DIGITAL_STATE_ID, res[index], i,
                 res_inst[index], j, 1,
                 false, true,
                 &servo_state[index],
                 sizeof(servo_state[index]),
                 servo_state_read_cb, NULL,
                 NULL, NULL, NULL);

    /* Angle resource */
    INIT_OBJ_RES(OUTPUT_SERVO_ANGLE_ID, res[index], i,
                 res_inst[index], j, 1,
                 false, true,
                 &servo_angle[index],
                 sizeof(servo_angle[index]),
                 servo_angle_read_cb, NULL,
                 servo_angle_write_cb, NULL, NULL);

    inst[index].obj = &servo_obj;
    inst[index].resources = res[index];
    inst[index].resource_count = i;
    inst[index].obj_inst_id = obj_inst_id;

    LOG_INF("Created Servo instance %u", obj_inst_id);
    return &inst[index];
}

static int ipso_servo_init(void)
{
    servo_obj.obj_id = IPSO_OBJECT_SERVO_ID;
    servo_obj.version_major = SERVO_VERSION_MAJOR;
    servo_obj.version_minor = SERVO_VERSION_MINOR;
    servo_obj.is_core = false;
    servo_obj.fields = fields;
    servo_obj.field_count = ARRAY_SIZE(fields);
    servo_obj.max_instance_count = MAX_INSTANCE_COUNT;
    servo_obj.create_cb = servo_create;
    lwm2m_register_obj(&servo_obj);

    for (int i = 0; i < MAX_INSTANCE_COUNT; i++) {
        lwm2m_create_object_inst(&LWM2M_OBJ(IPSO_OBJECT_SERVO_ID, i));
    }

    return 0;
}



    /* The thread entry function */
void my_thread_fn(void *a, void *b, void *c)
{
    while (1) {
        if (angle < 0 || angle > 180)
        {
            return -EINVAL;
        }
        else
        {
            servo_set_position(servo_ctrl_addr[objectIndex], objectIndex + 0x1, angle);
        }
        k_sleep(K_SECONDS(1));
    }

}
K_THREAD_DEFINE(my_tid, STACK_SIZE, my_thread_fn, NULL, NULL, NULL, THREAD_PRIORITY, 0, 0);
SYS_INIT(ipso_servo_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
