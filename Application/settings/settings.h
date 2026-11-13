/**
  ******************************************************************************
  * @file    settings.h
  * @brief   Persistent settings of the 8AOV module: network + module
  *          parameters (TZ section 9.2). Stored as an A/B journal record in
  *          Flash sectors 10/11 (nvstore); calibration is a separate record
  *          (calib.h).
  ******************************************************************************
  */
#ifndef APPLICATION_SETTINGS_H
#define APPLICATION_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* nvstore record type: 'S' + format version. A layout change needs a new
 * version (old records are then ignored -> defaults + PARAM_CRC_ERROR). */
#define SETTINGS_NVS_TYPE       0x5301u

#define SETTINGS_AO_CHANNELS    8u

#define SETTINGS_DEF_LED_MODE       2u    /* STATE_MACHINE */
#define SETTINGS_DEF_SLAVE_ID       1u
#define SETTINGS_DEF_TCP_PORT       502u

/* Network mode stored in settings.use_dhcp (field name kept for parity with
 * the sibling modules): 0 = STATIC, 1 = DHCP, 2 = LINK-LOCAL (169.254/16). */
#define NET_MODE_STATIC            0u
#define NET_MODE_DHCP              1u
#define NET_MODE_LINKLOCAL         2u
#define SETTINGS_DEF_USE_DHCP       NET_MODE_LINKLOCAL

#define SETTINGS_DEF_IP0            192u
#define SETTINGS_DEF_IP1            168u
#define SETTINGS_DEF_IP2            1u
#define SETTINGS_DEF_IP3            10u
#define SETTINGS_DEF_MASK0          255u
#define SETTINGS_DEF_MASK1          255u
#define SETTINGS_DEF_MASK2          255u
#define SETTINGS_DEF_MASK3          0u
#define SETTINGS_DEF_GW0            192u
#define SETTINGS_DEF_GW1            168u
#define SETTINGS_DEF_GW2            1u
#define SETTINGS_DEF_GW3            1u

/* Module parameters (TZ 9.2): default, min, max. */
#define PAR_CH_MASK_DEF         0x00FFu
#define PAR_DIAG_MASK_DEF       0x00FFu
#define PAR_THR_MV_DEF          300u
#define PAR_THR_MV_MIN          50u
#define PAR_THR_MV_MAX          5000u
#define PAR_DEBOUNCE_DEF        50u
#define PAR_DEBOUNCE_MIN        5u
#define PAR_DEBOUNCE_MAX        5000u
#define PAR_BLANK_DEF           20u
#define PAR_BLANK_MAX           2000u
#define PAR_OVL_ACTION_DEF      1u        /* 0 hold, 1 0 V + retry */
#define PAR_RETRY_S_DEF         5u
#define PAR_RETRY_S_MIN         1u
#define PAR_RETRY_S_MAX         600u
#define PAR_TIMEOUT_DEF         1000u     /* ms, 0 = off */
#define PAR_TIMEOUT_MIN         100u
#define PAR_TIMEOUT_MAX         60000u
#define PAR_LOSS_MODE_DEF       1u        /* 0 hold, 1 substitute */
#define PAR_START_MODE_DEF      0u        /* 0 = 0 V, 1 = substitute */
#define PAR_RANGE_DEF           0u        /* 0 = 0..10 V (only one so far) */

typedef enum {
    LED_MODE_ALW_OFF       = 0,
    LED_MODE_ALW_ON        = 1,
    LED_MODE_STATE_MACHINE = 2,
} led_mode_t;

typedef struct {
    uint16_t ch_mask;           /* channel enable mask                     */
    uint16_t diag_mask;         /* diagnostics enable mask                 */
    uint16_t thr_mv;
    uint16_t debounce_ms;
    uint16_t blank_ms;
    uint16_t ovl_action;
    uint16_t retry_s;
    uint16_t timeout_ms;
    uint16_t loss_mode;
    uint16_t start_mode;
    uint16_t range;
    uint16_t reserved;
    int16_t  subst[SETTINGS_AO_CHANNELS];   /* substitute values, S7     */
} aov_params_t;

/** Layout is frozen for SETTINGS_NVS_TYPE; naturally aligned, word sized. */
typedef struct {
    uint16_t led_mode;
    uint16_t modbus_tcp_port;
    uint8_t  modbus_slave_id;
    uint8_t  use_dhcp;              /* net mode: 0=static,1=DHCP,2=link-local */
    uint8_t  reserved0[2];
    uint8_t  ip[4];
    uint8_t  netmask[4];
    uint8_t  gateway[4];
    char     name[16];              /* device name, NUL-padded (discovery)    */
    aov_params_t par;
} settings_t;

#define SETTINGS_NAME_LEN   16u

/** Load from Flash (idempotent: a second call keeps the RAM copy). Returns
 *  true if a valid record was found. */
bool settings_init(void);
/** True if the record was damaged and defaults were applied (PARAM_CRC_ERROR). */
bool settings_param_error(void);

void settings_reset_to_defaults(void);
/** Module parameters only (HR151 = 0x5A5A); the network stays. */
void settings_params_defaults(aov_params_t* p);

bool settings_save(void);
uint16_t settings_save_count(void);
uint16_t settings_save_result(void);

settings_t* settings_get(void);

/** Range check of every module parameter (Modbus exception 03 otherwise). */
bool settings_param_valid(uint16_t index, uint16_t value);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_SETTINGS_H */
