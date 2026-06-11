#pragma once

#include <stdint.h>

#include "uwbmac/fira_helper.h"
#include "fira_default_params.h"

/*
 * UCI FiRa autostart configuration.
 *
 * This file is intentionally simple: update these defines to change the
 * boot-time autonomous session without touching task_uci.c.
 *
 * Current active settings match the existing hardcoded behavior:
 * - controller / initiator
 * - one-to-many
 * - short address 0
 * - controlees 1,2,3,4
 * - block 30 ms
 * - round 12 slots
 *
 * Additional knobs are exposed below using native enum/integer values.
 * Leave values at their defaults unless you explicitly want to change them.
 */

#define UCI_AUTOSTART_ENABLED 1

#define UCI_AUTOSTART_SESSION_ID      42U
#define UCI_AUTOSTART_CONTROLLER_ADDR 0U

#define UCI_AUTOSTART_CONTROLEE_LIST {1U, 2U, 3U, 4U, 5U}

#define UCI_AUTOSTART_CHANNEL_NUMBER      FIRA_DEFAULT_CHANNEL_NUMBER
#define UCI_AUTOSTART_PREAMBLE_CODE_INDEX FIRA_DEFAULT_PREAMBLE_CODE_INDEX
#define UCI_AUTOSTART_SLOT_DURATION_RSTU  FIRA_DEFAULT_SLOT_DURATION_RSTU
#define UCI_AUTOSTART_BLOCK_DURATION_MS   30U
#define UCI_AUTOSTART_ROUND_DURATION_SLOTS 14U

#define UCI_AUTOSTART_RANGING_ROUND_USAGE FIRA_DEFAULT_RANGING_ROUND_USAGE
#define UCI_AUTOSTART_MULTI_NODE_MODE     FIRA_MULTI_NODE_MODE_ONE_TO_MANY
#define UCI_AUTOSTART_ROUND_HOPPING       FIRA_DEFAULT_ROUND_HOPPING

#define UCI_AUTOSTART_RFRAME_CONFIG FIRA_DEFAULT_RFRAME_CONFIG
#define UCI_AUTOSTART_SFD_ID        FIRA_DEFAULT_SFD_ID
#define UCI_AUTOSTART_PHR_DATA_RATE FIRA_PHR_DATA_RATE_850K
#define UCI_AUTOSTART_PRF_MODE      FIRA_PRF_MODE_BPRF

#define UCI_AUTOSTART_SCHEDULE_MODE FIRA_SCHEDULE_MODE_TIME_SCHEDULED

#define UCI_AUTOSTART_ENABLE_DIAGNOSTICS false
#define UCI_AUTOSTART_REPORT_RSSI        false

/*
 * Native bitfield helpers are used here to keep the config declarative.
 * Current defaults match the previous implementation.
 */
#define UCI_AUTOSTART_RESULT_REPORT_CONFIG  fira_helper_bool_to_result_report_config(true, false, false, false)
#define UCI_AUTOSTART_RANGING_ROUND_CONTROL fira_helper_bool_to_ranging_round_control(true, false)

#define UCI_AUTOSTART_VUPPER64_INIT {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U}

/*
 * Optional future overrides you may want to enable later:
 *
 * #define UCI_AUTOSTART_CHANNEL_NUMBER      5U
 * #define UCI_AUTOSTART_PREAMBLE_CODE_INDEX 9U
 * #define UCI_AUTOSTART_SLOT_DURATION_RSTU  2400U
 * #define UCI_AUTOSTART_BLOCK_DURATION_MS   200U
 * #define UCI_AUTOSTART_ROUND_DURATION_SLOTS 25U
 * #define UCI_AUTOSTART_RANGING_ROUND_USAGE FIRA_RANGING_ROUND_USAGE_SSTWR_DEFERRED
 * #define UCI_AUTOSTART_MULTI_NODE_MODE     FIRA_MULTI_NODE_MODE_UNICAST
 * #define UCI_AUTOSTART_ROUND_HOPPING       true
 * #define UCI_AUTOSTART_RFRAME_CONFIG       FIRA_RFRAME_CONFIG_SP1
 * #define UCI_AUTOSTART_SFD_ID              FIRA_SFD_ID_0
 * #define UCI_AUTOSTART_PHR_DATA_RATE       FIRA_PHR_DATA_RATE_6M81
 *
 * Not exposed yet on purpose:
 * - full PRFSET-style derived presets beyond direct enum fields
 * - dynamic parsing/validation
 * - persistence or host-side reconfiguration
 */
