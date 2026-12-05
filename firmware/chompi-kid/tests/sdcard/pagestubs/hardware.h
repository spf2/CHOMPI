#pragma once
// Host stand-in for hardware.h: the real enums, no GPIO.
#include "daisy_seed.h"
#define ENC_5_SW 4 // as in hardware.h: this switch is not on the SR
namespace chompi {
struct FakeGpio { bool v = false; bool Read() { return v; } };
class Hardware {
  public:
        enum class EncoderId : int
        {
            SW1,
            SW2,
            SW3,
            SW4,
            SW5,
            SW6,
            ENC_LAST,
        };

        /** A B reference for encoder 4021 */
        enum class EncoderSrId : int
        {
            ENC_1_A,
            ENC_1_B,
            ENC_2_A,
            ENC_2_B,
            ENC_3_A,
            ENC_3_B,
            ENC_4_A,
            ENC_4_B,
        };

        /** Switch reference for the 4021 chain
         */
        enum class SwId
        {
            /** SR 1 (start of chain) (U5) */
            ENC_1_SW, /**< U5 1 */
            ENC_2_SW, /**< U5 2 */
            ENC_3_SW, /**< U5 3 */
            ENC_4_SW, /**< U5 4 */
            NC_6,     /**< U5 5 */
            KEY_26,   /**< U5 6 */
            SW_TOG,   /**< U5 7 */
            KEY_16,   /**< U5 8 */
            /** SR 2 (start of chain) (U7) */
            KEY_2,  /**< U7 1 */
            KEY_3,  /**< U7 2 */
            KEY_4,  /**< U7 3 */
            KEY_5,  /**< U7 4 */
            KEY_17, /**< U7 5 */
            KEY_18, /**< U7 6 */
            KEY_19, /**< U7 7 */
            KEY_1,  /**< U7 8 */
            /** SR 3 (start of chain) (U8) */
            KEY_6,  /**< U8 1 */
            KEY_7,  /**< U8 2 */
            KEY_8,  /**< U8 3 */
            KEY_9,  /**< U8 4 */
            KEY_10, /**< U8 5 */
            KEY_20, /**< U8 6 */
            KEY_21, /**< U8 7 */
            KEY_22, /**< U8 8 */
            /** SR 4 (start of chain) (U9) */
            KEY_11, /**< U9 1 */
            KEY_12, /**< U9 2 */
            KEY_13, /**< U9 3 */
            KEY_14, /**< U9 4 */
            KEY_15, /**< U9 5 */
            KEY_23, /**< U9 6 */
            KEY_24, /**< U9 7 */
            KEY_25, /**< U9 8 */
            /** SR 5 (start of chain) (U10) */
            ENC_6_SW, /**< U10 1 */
            KEY_27,   /**< U10 2 */
            KEY_28,   /**< U10 3 */
            NC_1,     /**< U10 4 */
            NC_2,     /**< U10 5 */
            NC_3,     /**< U10 6 */
            NC_4,     /**< U10 7 */
            NC_5,     /**< U10 8 */
            SR_LAST,
        };
        enum BatteryLevel {
            FULL, // on the charger, and hit the full state
            HIGH, // > 3V3, not fully charged
            MEDIUM, // < 3V3
            LOW, // unused for now
            LAST,
        };
        BatteryLevel batt_level = HIGH;
        BatteryLevel GetBatteryLevel() { return batt_level; }
        bool batt_warn = false;
        bool IsBattWarningActive() const { return batt_warn; }
        bool IsCharging() const { return false; }
        bool toggle = false;
        bool GetToggleState() { return toggle; }
        FakeGpio jack_detect;
};
}
