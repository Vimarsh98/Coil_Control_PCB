#include "hw_config.h"
#include <string.h>

const group_config_t GROUP_CONFIG[GROUP_COUNT] = {
    [GROUP_A] = {
        .name = "A", .pca9685_addr = 0x40, .ads7828_addr = 0x48,
        .oe_gpio = PIN_GROUP_A_OE, .i2c_seg_en_gpio = PIN_GROUP_A_I2C_SEG_EN,
        .coil_start = 1, .coil_end = 8,
    },
    [GROUP_B] = {
        .name = "B", .pca9685_addr = 0x41, .ads7828_addr = 0x49,
        .oe_gpio = PIN_GROUP_B_OE, .i2c_seg_en_gpio = PIN_GROUP_B_I2C_SEG_EN,
        .coil_start = 9, .coil_end = 16,
    },
    [GROUP_C] = {
        .name = "C", .pca9685_addr = 0x42, .ads7828_addr = 0x4A,
        .oe_gpio = PIN_GROUP_C_OE, .i2c_seg_en_gpio = PIN_GROUP_C_I2C_SEG_EN,
        .coil_start = 17, .coil_end = 21,
    },
};

// Generated directly from the schematic's coil numbering -- coil id N sits
// at local_index (N - group.coil_start) within its group. Written out
// explicitly (rather than built at runtime) so every row is grep-able
// against "Coil_N" in the schematic.
const coil_config_t COIL_CONFIG[COIL_COUNT] = {
    { 1,  GROUP_A, 0 }, { 2,  GROUP_A, 1 }, { 3,  GROUP_A, 2 }, { 4,  GROUP_A, 3 },
    { 5,  GROUP_A, 4 }, { 6,  GROUP_A, 5 }, { 7,  GROUP_A, 6 }, { 8,  GROUP_A, 7 },
    { 9,  GROUP_B, 0 }, { 10, GROUP_B, 1 }, { 11, GROUP_B, 2 }, { 12, GROUP_B, 3 },
    { 13, GROUP_B, 4 }, { 14, GROUP_B, 5 }, { 15, GROUP_B, 6 }, { 16, GROUP_B, 7 },
    { 17, GROUP_C, 0 }, { 18, GROUP_C, 1 }, { 19, GROUP_C, 2 }, { 20, GROUP_C, 3 },
    { 21, GROUP_C, 4 },
};

const coil_config_t *hw_coil_config(uint8_t coil_id)
{
    if (coil_id < 1 || coil_id > COIL_COUNT) {
        return NULL;
    }
    return &COIL_CONFIG[coil_id - 1];
}

const group_config_t *hw_group_for_coil(uint8_t coil_id)
{
    const coil_config_t *c = hw_coil_config(coil_id);
    return c ? &GROUP_CONFIG[c->group] : NULL;
}
