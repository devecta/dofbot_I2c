/*
 * LwM2M Servo Motor Controller (6 servos)
 * Based on IPSO Actuation Object (3201)
*/

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <lwm2m_object.h>
#include <lwm2m_engine.h>
#include <lwm2m_resource_ids.h>
#include <zephyr/logging/log.h>
 
LOG_MODULE_REGISTER(app_servo, CONFIG_APP_LOG_LEVEL);
 
/* IPSO Actuation Object */
#define IPSO_OBJECT_SERVO_ID 3201
#define MAX_INSTANCE_COUNT 6  // For 6 servo motors
 
/* Servo object resources */
#define SERVO_POSITION_RID     5550  // 0-180 degrees (or 0-100%)
#define SERVO_SPEED_RID        5551  // Movement speed (0-100%)
#define SERVO_APPLICATION_TYPE_RID 5750
#define SERVO_STATUS_RID       5850  // Feedback status
 
#define SERVO_VERSION_MAJOR 1
#define SERVO_VERSION_MINOR 0
#define NUMBER_OF_OBJECT_FIELDS 4
 
#define APP_TYPE_STR_MAX_SIZE 25
static char app_type[MAX_INSTANCE_COUNT][APP_TYPE_STR_MAX_SIZE];
 
/* Servo state variables */
static uint8_t servo_position[MAX_INSTANCE_COUNT];  // 0-180 degrees
static uint8_t servo_speed[MAX_INSTANCE_COUNT];     // 0-100%
static uint8_t servo_status[MAX_INSTANCE_COUNT];    // Error codes
 
static struct lwm2m_engine_obj servo;
static struct lwm2m_engine_obj_field fields[] = {
    OBJ_FIELD_DATA(SERVO_POSITION_RID, RW, U8),
    OBJ_FIELD_DATA(SERVO_SPEED_RID, RW_OPT, U8),
    OBJ_FIELD_DATA(SERVO_APPLICATION_TYPE_RID, RW_OPT, STRING),
    OBJ_FIELD_DATA(SERVO_STATUS_RID, R, U8)
};
 
static struct lwm2m_engine_obj_inst inst[MAX_INSTANCE_COUNT];
static struct lwm2m_engine_res res[MAX_INSTANCE_COUNT][NUMBER_OF_OBJECT_FIELDS];
static struct lwm2m_engine_res_inst res_inst[MAX_INSTANCE_COUNT][NUMBER_OF_OBJECT_FIELDS];
  
/* Servo control callback */
static int servo_control_cb(uint16_t obj_inst_id, uint16_t res_id,
                           uint16_t res_inst_id, uint8_t *data,
                           uint16_t data_len, bool last_block,
                           size_t total_size)
{
    int instance = obj_inst_id;
     
    if (instance >= MAX_INSTANCE_COUNT) {
        LOG_ERR("Invalid servo instance %d", instance);
        return -EINVAL;
    }
 
    switch (res_id) {
    case SERVO_POSITION_RID:
        servo_position[instance] = *(uint8_t *)data;
        LOG_INF("Servo %d position set to %d degrees", instance, servo_position[instance]);
        // Add your servo control function here:
        // servo_set_position(instance, servo_position[instance]);
        break;
         
    case SERVO_SPEED_RID:
        servo_speed[instance] = *(uint8_t *)data;
        LOG_INF("Servo %d speed set to %d%%", instance, servo_speed[instance]);
        break;
         
    case SERVO_APPLICATION_TYPE_RID:
        strncpy(app_type[instance], (char *)data, APP_TYPE_STR_MAX_SIZE);
        LOG_INF("Servo %d application type set to %s", instance, app_type[instance]);
        break;
         
    default:
        LOG_ERR("Unknown resource ID %d", res_id);
        return -EINVAL;
    }
     
    return 0;
}
 
static struct lwm2m_engine_obj_inst *servo_create(uint16_t obj_inst_id)
{
    int index, i = 0, j = 0;
 
    /* Check for existing instance */
    for (index = 0; index < MAX_INSTANCE_COUNT; index++) {
        if (inst[index].obj && inst[index].obj_inst_id == obj_inst_id) {
            LOG_ERR("Servo instance %u already exists", obj_inst_id);
            return NULL;
        }
    }
 
    /* Find free instance slot */
    for (index = 0; index < MAX_INSTANCE_COUNT; index++) {
        if (!inst[index].obj) {
            break;
        }
    }
 
    if (index >= MAX_INSTANCE_COUNT) {
        LOG_ERR("Cannot create servo instance - no more room");
        return NULL;
    }
 
    /* Initialize default values */
    servo_position[index] = 90;  // Default to center position
    servo_speed[index] = 50;     // Default speed 50%
    servo_status[index] = 0;     // 0 = OK
    app_type[index][0] = '\0';   // Empty application type
 
    /* Initialize resources */
    INIT_OBJ_RES_DATA(SERVO_POSITION_RID, res[index], i, res_inst[index], j,
                      &servo_position[index], sizeof(uint8_t));
    INIT_OBJ_RES_DATA(SERVO_SPEED_RID, res[index], i, res_inst[index], j,
                      &servo_speed[index], sizeof(uint8_t));
    INIT_OBJ_RES_DATA_LEN(SERVO_APPLICATION_TYPE_RID, res[index], i, res_inst[index], j,
                          app_type[index], APP_TYPE_STR_MAX_SIZE, 0);
    INIT_OBJ_RES_DATA(SERVO_STATUS_RID, res[index], i, res_inst[index], j,
                      &servo_status[index], sizeof(uint8_t));
 
    /* Register callbacks */
    lwm2m_register_post_write_callback(&LWM2M_OBJ(IPSO_OBJECT_SERVO_ID, index, SERVO_POSITION_RID),
                                      servo_control_cb);
    lwm2m_register_post_write_callback(&LWM2M_OBJ(IPSO_OBJECT_SERVO_ID, index, SERVO_SPEED_RID),
                                      servo_control_cb);
    lwm2m_register_post_write_callback(&LWM2M_OBJ(IPSO_OBJECT_SERVO_ID, index, SERVO_APPLICATION_TYPE_RID),
                                      servo_control_cb);
 
    inst[index].resources = res[index];
    inst[index].resource_count = i;
    inst[index].obj_inst_id = obj_inst_id;
    inst[index].obj = &servo;
     
    LOG_INF("Created servo instance %d", obj_inst_id);
    return &inst[index];
}
 
static int ipso_servo_init(void)
{
    servo.obj_id = IPSO_OBJECT_SERVO_ID;
    servo.version_major = SERVO_VERSION_MAJOR;
    servo.version_minor = SERVO_VERSION_MINOR;
    servo.is_core = false;
    servo.fields = fields;
    servo.field_count = ARRAY_SIZE(fields);
    servo.max_instance_count = MAX_INSTANCE_COUNT;
    servo.create_cb = servo_create;
     
    lwm2m_register_obj(&servo);
 
    /* Create all 6 servo instances */
    for (int i = 0; i < MAX_INSTANCE_COUNT; i++) {
        lwm2m_create_object_inst(&LWM2M_OBJ(IPSO_OBJECT_SERVO_ID, i));
    }
     
    return 0;
}
 
SYS_INIT(ipso_servo_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
