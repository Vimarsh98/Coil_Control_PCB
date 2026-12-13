#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// U1 ("coil driver" ESP32) hardware map -- Coil_Control_uC / Coil_Control.
//
// FROZEN (confirmed against the schematic, safe to build PCB/BOM against):
//   - PCA9685 (PWM driver) addresses and coil-to-channel wiring
//   - ADS7828 (BTS7960-native current ADC) addresses and channel wiring
//   - Rail-sense INA228 addresses (3.3V / 5V)
//
// NOT YET POSSIBLE TO FREEZE AS-DRAWN (see README.md "I2C address map" section
// for the full writeup) -- ALL 21 per-coil INA228s are wired to one shared,
// unbuffered "SCL"/"SDA" net in Coil_interface.kicad_sch. INA228's A1/A0
// address pins only support 4 states each (GND/V+/SDA/SCL) = 16 unique
// addresses max, but there are 21 coils. That is a hard collision, not a
// reading error -- it doesn't depend on exactly how the jumpers are strapped.
//
// This firmware is written assuming the fix is: split that bus into 3
// buffered segments aligned with the existing PCA9685 grouping (8/8/5 coils),
// each gated by its own enable line, so per-coil INA228 addresses only need
// to be unique *within* their own group (max 8 needed, well under the 16
// limit) and can be reused across groups since only one segment is ever
// electrically live at a time -- exactly like I2C_BUFF_EN0..3 already do for
// the other four bus segments (rail-sense / coil-current / ADS7828 / PCA9685).
// Group A's segment enable reuses the existing I2C_BUFF_EN0 line; Groups B
// and C need ONE NEW NTS0102 buffer stage + ONE NEW GPIO each -- see the two
// GPIO placeholders marked "NEW" below. Until that PCB change exists, only
// Group A's coils (1-8) can be on the bus at once for bring-up/bench testing.
// ---------------------------------------------------------------------------

#define COIL_COUNT   21
#define GROUP_COUNT  3

typedef enum {
    GROUP_A = 0,   // U2 (PCA9685) / U3 (ADS7828) -- coils 1-8
    GROUP_B = 1,   // U7 (PCA9685) / U4 (ADS7828) -- coils 9-16
    GROUP_C = 2,   // U8 (PCA9685) / U5 (ADS7828) -- coils 17-21
} coil_group_t;

typedef struct {
    const char *name;
    uint8_t  pca9685_addr;     // FROZEN -- 7-bit addr on SCL3/SDA3 (schematic-labelled)
    uint8_t  ads7828_addr;     // FROZEN -- 7-bit addr on SCL2/SDA2 (schematic-labelled)
    uint8_t  oe_gpio;          // U1 GPIO -> this group's PCA9685 OE pin (PWM_ENx), active-low
    uint8_t  i2c_seg_en_gpio;  // U1 GPIO -> this group's coil-current-sense bus segment enable
    uint8_t  coil_start;       // first coil id in this group (1-based, inclusive)
    uint8_t  coil_end;         // last coil id in this group (1-based, inclusive)
} group_config_t;

typedef struct {
    uint8_t      id;            // 1..21, matches PCB silkscreen "Coil_N"
    coil_group_t group;
    uint8_t      local_index;   // 0-based position within the group (drives channel/address derivation)
} coil_config_t;

extern const group_config_t GROUP_CONFIG[GROUP_COUNT];
extern const coil_config_t  COIL_CONFIG[COIL_COUNT];

const group_config_t *hw_group_for_coil(uint8_t coil_id);
const coil_config_t  *hw_coil_config(uint8_t coil_id);   // NULL if coil_id out of range

// Derived from local_index -- see Coil_interface.kicad_sch / PWM_Driver.kicad_sch:
// PCA9685 channel pair: LED(2p) = RPWM, LED(2p+1) = LPWM.
static inline uint8_t hw_pca9685_rpwm_channel(uint8_t local_index) { return (uint8_t)(2 * local_index); }
static inline uint8_t hw_pca9685_lpwm_channel(uint8_t local_index) { return (uint8_t)(2 * local_index + 1); }

// Derived per-coil INA228 address WITHIN its group's segment (0x40 + local_index).
// Reused across groups A/B/C since only one segment is ever live at a time.
static inline uint8_t hw_ina228_coil_addr(uint8_t local_index) { return (uint8_t)(0x40 + local_index); }

// ADS7828 channel = local_index directly (CH0..CH7, matches schematic order).
static inline uint8_t hw_ads7828_channel(uint8_t local_index) { return local_index; }

// ---------------------------------------------------------------------------
// Rail-sense INA228s -- FROZEN. Only 2 devices on SCL1/SDA1, nowhere near
// the 16-address ceiling, no segmentation needed.
// ---------------------------------------------------------------------------
#define RAIL_SENSE_3V3_ADDR   0x40   // U2 in LDO_3.3V.kicad_sch
#define RAIL_SENSE_5V_ADDR    0x44   // U44 in DCDC_+5V.kicad_sch

// ---------------------------------------------------------------------------
// U1 GPIO pin map.
//
// PLACEHOLDERS -- same convention as onewire_project/main/onewire_ds18b20.h:
// every value below must be confirmed against the real Coil_Control_uC
// schematic/board before flashing. Two are marked NEW because they don't
// exist on the current PCB rev at all (see the address-map note above).
// ---------------------------------------------------------------------------
#define PIN_I2C_SCL_MASTER       26   // placeholder -- U1's single master SCL (feeds all 4x NTS0102 buffer "A" sides)
#define PIN_I2C_SDA_MASTER       22   // placeholder -- U1's single master SDA

#define PIN_GROUP_A_OE           18   // placeholder -- net "PWM_EN1" -> U2 OE (coils 1-8)
#define PIN_GROUP_B_OE           19   // placeholder -- net "PWM_EN2" -> U7 OE (coils 9-16)
#define PIN_GROUP_C_OE           21   // placeholder -- net "PWM_EN3" -> U8 OE (coils 17-21)

#define PIN_RAIL_BUS_EN          27   // placeholder -- net "I2C_BUFF_EN1" (gates SCL1/SDA1, rail-sense INA228s)
#define PIN_ADC_BUS_EN           23   // placeholder -- net "I2C_BUFF_EN2" (gates SCL2/SDA2, ADS7828 bank)
#define PIN_PWM_BUS_EN           25   // placeholder -- net "I2C_BUFF_EN3" (gates SCL3/SDA3, PCA9685 bank)

// NOTE: these three do NOT reuse I2C_BUFF_EN0 (GPIO2) -- that collided with
// STATUS_LED_GPIO (status_led.h), which is also GPIO2 on this module (the
// ESP32-DEVKIT-V1's onboard LED, a fixed hardware pin, not a placeholder).
// With both mapped to GPIO2, the segment-select logic (running every control
// tick) and the LED blink task fought over the same pin -- the LED could
// never latch OFF because segment selection kept forcing GPIO2 high whenever
// Group A's coil-current bus was selected. All three are now genuinely free
// GPIOs, so all three need the PCB change (2nd/3rd buffer stage + these
// enable lines), not just B and C.
#define PIN_GROUP_A_I2C_SEG_EN   32   // NEW -- PCB TODO: add 1st coil-current buffer stage + this enable line
#define PIN_GROUP_B_I2C_SEG_EN    4   // NEW -- PCB TODO: add 2nd coil-current buffer stage + this enable line
#define PIN_GROUP_C_I2C_SEG_EN    5   // NEW -- PCB TODO: add 3rd coil-current buffer stage + this enable line

#define PIN_EXT_CLK_A            13   // placeholder -- net "EXT_CLK_PWM1" (optional PCA9685 external clock, group A)
#define PIN_EXT_CLK_B            14   // placeholder -- net "EXT_CLK_PWM2" (group B)
#define PIN_EXT_CLK_C            15   // placeholder -- net "EXT_CLK_PWM3" (group C)

#ifdef __cplusplus
}
#endif
