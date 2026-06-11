/**
 * @file      task_uci.c
 *
 * @brief     uci example task
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include "task_uci.h"

#include <stdbool.h>
#include <string.h>

#include "controlTask.h"
#include "uci_backend/default_coordinator.h"
#include "uci_backend/uci_backend_mac.h"
#include "uci_backend/uci_backend_mac_calibrations.h"
#include "uci_backend/uci_backend_pctt.h"
#include "uci_backend/uci_backend_cfg_mgr.h"
#include "uci_parser.h"
#include "uci_transport.h"
#include "uwbmac_helper.h"
#include "rtls_version.h"
#include "qmsg_queue.h"
#include "task_signal.h"
#include "int_priority.h"
#include "HAL_error.h"
#include "qlog.h"
#include "qmutex.h"
#include "uwb_utils.h"
#include "uwbmac/fira_helper.h"
#include "uci_autostart_config.h"

#define UCI_TASK_STACK_SIZE_BYTES (6 * 1024)
#define UCI_RX_BUF_SIZE           1024

#define UCI_QUEUE_ITEM_SIZE       sizeof(struct uci_mail_data)
#define UCI_QUEUE_MAX_ITEM        5
#define UCI_QUEUE_SIZE            (UCI_QUEUE_ITEM_SIZE * UCI_QUEUE_MAX_ITEM)

static task_signal_t uciTask;
static struct qmsg_queue *uci_msg_queue = NULL;

extern const app_definition_t helpers_uci_node[];

static void uci_reset_cb(uint8_t reason, void *user_data);
static void uci_task_process_incoming(struct cc_buff *buf);
static void uci_autostart_fira_stop(void);

struct uci_mail_data
{
    uint32_t message_type;
    struct cc_buff *buf;
};

static char uci_queue_buffer[UCI_QUEUE_SIZE];

static const struct uci_transport_ops uci_usb_ops = {
    .attach = uci_tp_attach,
    .detach = uci_tp_detach,
    .packet_send_ready = uci_tp_usb_packet_send_ready,
};

static struct uci_tp tr = {
    .tr = {.ops = NULL},
    .uci = NULL,
    .uci_if = UCI_NONE,
};

static struct uci_blk *simple_alloc(struct uci_allocator *uci, size_t size_hint, uint8_t __attribute__((unused)) flags_hint)
{
    struct uci_blk *ret;

    ret = (struct uci_blk *)qmalloc(sizeof(*ret) + size_hint);
    if (ret)
    {
        ret->data = (uint8_t *)&ret[1];
        ret->size = UCI_MAX_PACKET_SIZE;
        ret->len = 0;
    }

    return ret;
}

static void simple_free(struct uci_allocator *uci, struct uci_blk *b)
{
    qfree(b);
}

static const struct uci_allocator_ops simple_allocator_ops = {
    .alloc = simple_alloc,
    .free = simple_free,
};

static const struct uci_allocator simple_allocator = {
    .ops = &simple_allocator_ops};

static struct
{
    struct uwbmac_context *uwbmac_ctx;
    struct uci uci_server;
    struct uci_backend_core_context core_ctx;
    struct default_coordinator coord;
    struct uci_backend_fira_context fira_ctx;
#ifdef UCI_MAC_BACKEND
    struct uci_backend_mac_context mac_ctx;
#endif
#ifdef UCI_FTM_BACKEND
    struct uci_backend_pctt_context pctt_ctx;
#endif
    struct uci_backend_manager sess_man;
#ifdef UCI_MAC_CALIB_BACKEND
    struct uci_backend_mac_calibrations_context mac_cal_ctx;
#endif
} ctx;

static struct
{
    uint32_t session_handle;
    bool session_initialized;
    bool session_registered;
    bool session_started;
} autostart_fira_ctx;
static const uint16_t uci_autostart_controlees[] = UCI_AUTOSTART_CONTROLEE_LIST;
static const uint8_t uci_autostart_vupper64[FIRA_VUPPER64_SIZE] = UCI_AUTOSTART_VUPPER64_INIT;

static void uci_autostart_fira_configure(struct session_parameters *session, struct controlees_parameters *controlees)
{
    memset(session, 0, sizeof(*session));
    memset(controlees, 0, sizeof(*controlees));

    session->device_type = QUWBS_FBS_DEVICE_TYPE_CONTROLLER;
    session->device_role = QUWBS_FBS_DEVICE_ROLE_INITIATOR;
    session->ranging_round_usage = UCI_AUTOSTART_RANGING_ROUND_USAGE;
    session->multi_node_mode = UCI_AUTOSTART_MULTI_NODE_MODE;
    session->short_addr = UCI_AUTOSTART_CONTROLLER_ADDR;
    session->slot_duration_rstu = UCI_AUTOSTART_SLOT_DURATION_RSTU;
    session->round_duration_slots = UCI_AUTOSTART_ROUND_DURATION_SLOTS;
    session->block_duration_ms = UCI_AUTOSTART_BLOCK_DURATION_MS;
    session->round_hopping = UCI_AUTOSTART_ROUND_HOPPING;
    session->ranging_round_control = UCI_AUTOSTART_RANGING_ROUND_CONTROL;
    session->schedule_mode = UCI_AUTOSTART_SCHEDULE_MODE;
    session->channel_number = UCI_AUTOSTART_CHANNEL_NUMBER;
    session->preamble_code_index = UCI_AUTOSTART_PREAMBLE_CODE_INDEX;
    session->rframe_config = UCI_AUTOSTART_RFRAME_CONFIG;
    session->sfd_id = UCI_AUTOSTART_SFD_ID;
    session->phr_data_rate = UCI_AUTOSTART_PHR_DATA_RATE;
    session->prf_mode = UCI_AUTOSTART_PRF_MODE;
    session->result_report_config = UCI_AUTOSTART_RESULT_REPORT_CONFIG;
    session->report_rssi = UCI_AUTOSTART_REPORT_RSSI;
    session->enable_diagnostics = UCI_AUTOSTART_ENABLE_DIAGNOSTICS;

    for (int i = 0; i < FIRA_VUPPER64_SIZE; i++)
    {
        session->vupper64[i] = uci_autostart_vupper64[i];
    }

    controlees->n_controlees = (int)(sizeof(uci_autostart_controlees) / sizeof(uci_autostart_controlees[0]));
    for (int i = 0; i < controlees->n_controlees; i++)
    {
        controlees->controlees[i].address = uci_autostart_controlees[i];
    }
}

static enum qerr uci_autostart_fira_prepare_measurement_sequence(struct uwbmac_context *uwbmac_ctx, struct session_parameters *session)
{
    struct uwbmac_device_info device_info;

    if (uwbmac_get_device_info(uwbmac_ctx, &device_info) != QERR_SUCCESS)
    {
        return QERR_EFAULT;
    }

    switch (uwb_device_is_aoa(device_info.dev_id))
    {
        case AOA_SUPPORTED:
            session->meas_seq.n_steps = 1;
            session->meas_seq.steps[0].type = FIRA_MEASUREMENT_TYPE_AOA_AZIMUTH;
            session->meas_seq.steps[0].n_measurements = 1;
            session->meas_seq.steps[0].rx_ant_set_nonranging = 0xff;
            session->meas_seq.steps[0].rx_ant_sets_ranging[0] = 0xff;
            session->meas_seq.steps[0].rx_ant_sets_ranging[1] = 0xff;
            session->meas_seq.steps[0].tx_ant_set_nonranging = 0xff;
            session->meas_seq.steps[0].tx_ant_set_ranging = 0xff;
            session->result_report_config |= fira_helper_bool_to_result_report_config(false, true, false, true);
            return QERR_SUCCESS;
        case AOA_NOT_SUPPORTED:
            session->meas_seq.n_steps = 1;
            session->meas_seq.steps[0].type = FIRA_MEASUREMENT_TYPE_RANGE;
            session->meas_seq.steps[0].n_measurements = 1;
            session->meas_seq.steps[0].rx_ant_set_nonranging = 0xff;
            session->meas_seq.steps[0].rx_ant_sets_ranging[0] = 0xff;
            session->meas_seq.steps[0].rx_ant_sets_ranging[1] = 0xff;
            session->meas_seq.steps[0].tx_ant_set_nonranging = 0xff;
            session->meas_seq.steps[0].tx_ant_set_ranging = 0xff;
            session->result_report_config &= ~fira_helper_bool_to_result_report_config(false, true, true, true);
            return QERR_SUCCESS;
        default:
            QLOGE("Autostart FiRa unsupported device id 0x%08x", device_info.dev_id);
            return QERR_ENOTSUP;
    }
}

static enum qerr uci_autostart_fira_set_session_parameters(struct fira_context *fira_ctx, uint32_t session_handle, struct session_parameters *session)
{
    enum qerr err = QERR_SUCCESS;

#define SET_AND_RETURN_IF_FAILED(param)                                                    \
    do                                                                                     \
    {                                                                                      \
        err = fira_helper_set_session_##param(fira_ctx, session_handle, session->param);   \
        if (err != QERR_SUCCESS)                                                           \
            return err;                                                                    \
    } while (0)

    SET_AND_RETURN_IF_FAILED(channel_number);
    SET_AND_RETURN_IF_FAILED(preamble_code_index);
    SET_AND_RETURN_IF_FAILED(sfd_id);
    SET_AND_RETURN_IF_FAILED(phr_data_rate);
    SET_AND_RETURN_IF_FAILED(prf_mode);
    SET_AND_RETURN_IF_FAILED(device_type);
    SET_AND_RETURN_IF_FAILED(device_role);
    SET_AND_RETURN_IF_FAILED(multi_node_mode);
    SET_AND_RETURN_IF_FAILED(rframe_config);
    SET_AND_RETURN_IF_FAILED(slot_duration_rstu);
    SET_AND_RETURN_IF_FAILED(block_duration_ms);
    SET_AND_RETURN_IF_FAILED(round_duration_slots);
    SET_AND_RETURN_IF_FAILED(ranging_round_usage);
    SET_AND_RETURN_IF_FAILED(round_hopping);
    SET_AND_RETURN_IF_FAILED(block_stride_length);
    SET_AND_RETURN_IF_FAILED(schedule_mode);
    SET_AND_RETURN_IF_FAILED(vupper64);
    SET_AND_RETURN_IF_FAILED(result_report_config);
    SET_AND_RETURN_IF_FAILED(ranging_round_control);
    SET_AND_RETURN_IF_FAILED(enable_diagnostics);
    SET_AND_RETURN_IF_FAILED(report_rssi);

#undef SET_AND_RETURN_IF_FAILED

    err = fira_helper_set_session_short_address(fira_ctx, session_handle, session->short_addr);
    if (err != QERR_SUCCESS)
    {
        return err;
    }

    err = fira_helper_set_session_destination_short_addresses(fira_ctx, session_handle, session->n_destination_short_address, session->destination_short_address);
    if (err != QERR_SUCCESS)
    {
        return err;
    }

    err = fira_helper_set_session_measurement_sequence(fira_ctx, session_handle, &session->meas_seq);
    if (err != QERR_SUCCESS)
    {
        return err;
    }

    return fira_helper_set_session_diags_frame_reports_fields(fira_ctx, session_handle, FIRA_RANGING_DIAGNOSTICS_FRAME_REPORT_SEGMENT_METRICS | FIRA_RANGING_DIAGNOSTICS_FRAME_REPORT_CFO);
}

static int uci_autostart_fira_start(void)
{
    struct session_parameters session;
    struct controlees_parameters controlees;
    struct fbs_session_init_rsp rsp;
    struct uci_session *uci_session;
    enum qerr err;
    enum uci_status_code status;

    memset(&autostart_fira_ctx, 0, sizeof(autostart_fira_ctx));
    uci_autostart_fira_configure(&session, &controlees);

    err = uci_autostart_fira_prepare_measurement_sequence(ctx.uwbmac_ctx, &session);
    if (err != QERR_SUCCESS)
    {
        QLOGE("Autostart FiRa measurement sequence setup failed, err %d", err);
        goto error;
    }

    /*
     * The UCI FiRa backend already owns fira_helper_open() and scheduler setup.
     * Autostart must use that context instead of opening a second FiRa region.
     */
    err = fira_helper_init_session(&ctx.fira_ctx.fira_context, UCI_AUTOSTART_SESSION_ID, QUWBS_FBS_SESSION_TYPE_RANGING_NO_IN_BAND_DATA, &rsp);
    if (err != QERR_SUCCESS)
    {
        QLOGE("Autostart FiRa session init failed, err %d", err);
        goto error;
    }
    autostart_fira_ctx.session_handle = rsp.session_handle;
    autostart_fira_ctx.session_initialized = true;

    uci_session = qmalloc(sizeof(*uci_session));
    if (uci_session == NULL)
    {
        QLOGE("Autostart FiRa UCI session allocation failed");
        err = QERR_ENOMEM;
        goto error;
    }
    memset(uci_session, 0, sizeof(*uci_session));

    status = uci_session_add(&ctx.sess_man, autostart_fira_ctx.session_handle, QUWBS_FBS_SESSION_TYPE_RANGING_NO_IN_BAND_DATA, &ctx.fira_ctx.session_ops, uci_session_destructor, uci_session);
    if (status != UCI_STATUS_OK)
    {
        QLOGE("Autostart FiRa UCI session registration failed, status %u", status);
        qfree(uci_session);
        err = QERR_EFAULT;
        goto error;
    }
    autostart_fira_ctx.session_registered = true;

    err = uci_autostart_fira_set_session_parameters(&ctx.fira_ctx.fira_context, autostart_fira_ctx.session_handle, &session);
    if (err != QERR_SUCCESS)
    {
        QLOGE("Autostart FiRa session parameter setup failed, err %d", err);
        goto error;
    }

    for (int i = 0; i < controlees.n_controlees; i++)
    {
        err = fira_helper_add_controlee(&ctx.fira_ctx.fira_context, autostart_fira_ctx.session_handle, &controlees.controlees[i]);
        if (err != QERR_SUCCESS)
        {
            QLOGE("Autostart FiRa add controlee failed at index %d, err %d", i, err);
            goto error;
        }
    }

    if (!uwbmac_is_started(ctx.uwbmac_ctx))
    {
        err = uwbmac_start(ctx.uwbmac_ctx);
        if (err != QERR_SUCCESS)
        {
            QLOGE("Autostart FiRa MAC start failed, err %d", err);
            goto error;
        }
    }

    err = fira_helper_start_session(&ctx.fira_ctx.fira_context, autostart_fira_ctx.session_handle);
    if (err != QERR_SUCCESS)
    {
        QLOGE("Autostart FiRa session start failed, err %d", err);
        goto error;
    }

    autostart_fira_ctx.session_started = true;
    QLOGI("Autostart FiRa controller session started");
    return 0;

error:
    uci_autostart_fira_stop();
    return err;
}

static void uci_autostart_fira_stop(void)
{
    enum qerr err;

    if (autostart_fira_ctx.session_started)
    {
        if (uwbmac_is_started(ctx.uwbmac_ctx))
        {
            err = uwbmac_stop(ctx.uwbmac_ctx);
            if (err != QERR_SUCCESS)
            {
                QLOGW("Autostart FiRa MAC stop failed, err %d", err);
            }
        }

        err = fira_helper_stop_session(&ctx.fira_ctx.fira_context, autostart_fira_ctx.session_handle);
        if (err != QERR_SUCCESS)
        {
            QLOGW("Autostart FiRa session stop failed, err %d", err);
        }
        autostart_fira_ctx.session_started = false;
    }

    if (autostart_fira_ctx.session_registered)
    {
        err = uci_session_remove(&ctx.sess_man, autostart_fira_ctx.session_handle, &ctx.fira_ctx.session_ops);
        if (err != QERR_SUCCESS)
        {
            QLOGW("Autostart FiRa UCI session remove failed, err %d", err);
        }
        autostart_fira_ctx.session_registered = false;
    }

    if (autostart_fira_ctx.session_initialized)
    {
        err = fira_helper_deinit_session(&ctx.fira_ctx.fira_context, autostart_fira_ctx.session_handle);
        if (err != QERR_SUCCESS)
        {
            QLOGW("Autostart FiRa session deinit failed, err %d", err);
        }
        autostart_fira_ctx.session_initialized = false;
    }

    autostart_fira_ctx.session_handle = 0U;
}

struct uci_backend_core_ops uci_backend_fira_ops = {
    .device_reset = uci_reset_cb,
    .get_caps_info = NULL,
    .ops_list_next = NULL,
    .user_data = NULL

};

#define SOC_INFO_LEN (32)
struct __attribute__((__aligned__(4), __packed__)) vendor_data_struct
{
    uint8_t qmf_version_major;
    uint8_t qmf_version_minor;
    uint8_t qmf_version_patch;
    uint8_t qmf_version_pre_release;
    uint64_t qmf_version_extra;
    uint8_t oem_version_major;
    uint8_t oem_version_minor;
    uint8_t oem_version_revision;
    uint8_t soc_info[SOC_INFO_LEN];
    uint32_t dev_id;
};

static struct vendor_data_struct vendor_data = {0};

void uci_interface_select_uart0(void)
{
    tr.uci_if = UCI_UART0;
    tr.tr.ops = &uci_usb_ops;
}

void uci_reset_cb(uint8_t reason, void *user_data)
{
    bool status = uci_sw_reset();
    uci_backend_core_reset_done(&ctx.core_ctx, status);
}

int qm_erase_certificates(void)
{
    return 0;
}

static void qm33_soc_info(uint8_t soc_info[], uint64_t lot_id, uint32_t part_id)
{
    soc_info[0] = (lot_id >> 56) & 0xFF;
    soc_info[1] = (lot_id >> 48) & 0xFF;
    soc_info[2] = (lot_id >> 40) & 0xFF;
    soc_info[3] = (lot_id >> 32) & 0xFF;
    soc_info[4] = (lot_id >> 24) & 0xFF;
    soc_info[5] = (lot_id >> 16) & 0xFF;
    soc_info[6] = (lot_id >> 8) & 0xFF;
    soc_info[7] = lot_id & 0xFF;

    soc_info[8] = (part_id >> 24) & 0xFF;
    soc_info[9] = (part_id >> 16) & 0xFF;
    soc_info[10] = (part_id >> 8) & 0xFF;
    soc_info[11] = part_id & 0xFF;
}

void uci_task_on_entry(void)
{
    int err;

    /* Initialize queue */
    if (!uci_msg_queue)
        uci_msg_queue = qmsg_queue_init(uci_queue_buffer, UCI_QUEUE_ITEM_SIZE, UCI_QUEUE_MAX_ITEM);
    assert(uci_msg_queue);

    uciTask.Exit = 0;

    /* Initialize UWB driver for FiRa by default. */
    uwbmac_helper_init_fira();
    err = uci_open_backends();
    if (err != 0)
    {
        QLOGE("Failed to open UCI backends, err %d", err);
    }
}

/**
 * @brief this starts the UCI functionality.
 * @note Previous tasks which can call shared resources must be killed.
 * This task needs the RAM size of at least uci_t.
 */
void uci_task(void *argument)
{
    uci_task_on_entry();

    /* Reset default interface. */
    tr.uci_if = UCI_NONE;

    while (uciTask.Exit == 0)
    {
        struct uci_mail_data msg;

        if (qmsg_queue_get(uci_msg_queue, &msg, QOSAL_WAIT_FOREVER) == QERR_SUCCESS)
        {
            switch (msg.message_type)
            {
                case UCI_DATA_IN:
                    uci_task_process_incoming(msg.buf);
                    break;

                case UCI_DATA_OUT:
                    break;

                default:
                    break;
            }
        }
    }

    uciTask.Exit = 2;
    while (uciTask.Exit == 2)
    {
        qtime_msleep(1);
    };
}

void uci_task_process_incoming(struct cc_buff *buf)
{
    uci_tp_read(&tr, buf);
}

/**
 * @brief Kill all tasks and timers related to uci if any
 */
void uci_terminate(void)
{
    terminate_task(&uciTask);
    uci_uninit(&ctx.uci_server);
    uci_process_terminate();
    uci_close_backends();
    uwbmac_helper_deinit();
}

/**
 * @brief stop function implements the stop functionality if any suitable for current process.
 */
void uci_process_terminate(void)
{
    tr.uci_if = UCI_NONE;
}

/** @brief this is a service function which starts the uci test functionality. */
void uci_helper(void const *arg)
{
    /* Reset default interface. */
    tr.uci_if = UCI_NONE;

    /* Create UCI task */
    size_t task_size = UCI_TASK_STACK_SIZE_BYTES;
    uciTask.task_stack = qmalloc(task_size);

    uciTask.thread = qthread_create((qthread_func)uci_task, (void *)arg, "UCI", uciTask.task_stack, task_size, PRIO_UciTask);
    if (!uciTask.thread)
    {
        error_handler(1, _ERR_Create_Task_Bad);
    }
}

void uci_notify_data_in(usb_data_e res, void *data)
{
    struct cc_buff *buf = (struct cc_buff *)data;
    struct uci_mail_data msg = {.message_type = UCI_DATA_IN, .buf = buf};

    uci_interface_select();
    qmsg_queue_put(uci_msg_queue, &msg);
}

void uci_interface_select()
{
    if (tr.uci_if == UCI_NONE)
    {
        uci_interface_select_uart0();
        uci_transport_attach(&ctx.uci_server, &tr.tr);
    }
}

bool uci_sw_reset()
{
    bool status = true;

    uci_close_backends();
    if (uci_open_backends())
    {
        /* Error. */
        status = false;
    }
    return status;
}

int uci_open_backends()
{
    int err;
    struct uwbmac_device_info device_info;

    /* Initialize MAC. */
    err = uwbmac_init(&ctx.uwbmac_ctx);
    if (err)
    {
        QLOGE("Failed to init uwbmac, err: %d", err);
        return err;
    }
    /* Initialize UCI server */
    err = uci_init(&ctx.uci_server, (struct uci_allocator *)&simple_allocator, false);
    if (err)
    {
        QLOGE("Failed to init uci server, err %d", err);
        return err;
    }

    /* Send device ready notification on uart0. */
    uci_interface_select_uart0();
    uci_transport_attach(&ctx.uci_server, &tr.tr);
    uci_reset_device_state(&ctx.uci_server);

    /* Initialize coordinator and session manager. */
    default_coordinator_init(&ctx.coord, ctx.uwbmac_ctx);

    uci_backend_core_init(&ctx.core_ctx, &ctx.uci_server, ctx.uwbmac_ctx);

    /* Initialize fira/CCC backend. */
    uci_backend_manager_init(&ctx.sess_man, &ctx.uci_server, ctx.uwbmac_ctx);

#ifdef UCI_FIRA_BACKEND
    /* Initialize FiRa backend. */
    err = uci_backend_fira_init(&ctx.fira_ctx, &ctx.core_ctx, &ctx.uci_server, ctx.uwbmac_ctx, &ctx.coord.base, &ctx.sess_man);
    if (err)
    {
        QLOGE("Failed to initialize fira backend, err %d", err);
        return err;
    }

    err = uwbmac_get_device_info(ctx.uwbmac_ctx, &device_info);
    if (err)
    {
        QLOGE("Failed to get the device info, err %d", err);
        return err;
    }

    const aoa_supported_t is_aoa = uwb_device_is_aoa(device_info.dev_id);
    if (is_aoa == AOA_SUPPORTED)
    {
        ctx.fira_ctx.antennas->aoa_capability = 1;
    }
    else if (is_aoa == AOA_NOT_SUPPORTED)
    {
        ctx.fira_ctx.antennas->aoa_capability = 0;
    }
    else
    {
        QLOGE("Device ID is not recognized.");
        return QERR_ENOTSUP;
    }
#endif

#ifdef UCI_FTM_BACKEND
    /* Initialize FTM backend. */
    err = uci_backend_pctt_init(&ctx.pctt_ctx, &ctx.uci_server, ctx.uwbmac_ctx, &ctx.coord.base, &ctx.sess_man);
    if (err)
    {
        QLOGE("Failed to initialize pctt backend, err %d", err);
        return err;
    }
#endif

#ifdef UCI_CONF_MANAGER
    uci_backend_cfg_mgr_register(&ctx.uci_server, ctx.uwbmac_ctx);
#endif

#ifdef UCI_MAC_BACKEND
    err = uci_backend_mac_init(&ctx.mac_ctx, &ctx.uci_server, ctx.uwbmac_ctx, NULL, NULL);
    if (err)
    {
        QLOGE("Failed to initialize mac backend, err %d", err);
        return err;
    }
#endif

#ifdef UCI_MAC_CALIB_BACKEND
    err = uci_backend_mac_calibrations_init(&ctx.mac_cal_ctx, &ctx.uci_server, ctx.uwbmac_ctx);
    if (err)
    {
        QLOGE("Failed to initialize mac calibrations backend, err %d", err);
        return err;
    }
#endif
    uci_backend_core_register_ops(&ctx.core_ctx, &uci_backend_fira_ops, NULL);

    /* Set vendor specific data */
    vendor_data.qmf_version_major = VER_MAJOR;
    vendor_data.qmf_version_minor = VER_MINOR;
    vendor_data.qmf_version_patch = VER_PATCH;
    qm33_soc_info(vendor_data.soc_info, device_info.lot_id, device_info.part_id);
    vendor_data.dev_id = device_info.dev_id;
    uci_backend_core_set_vendor_data(&ctx.core_ctx, (const uint8_t *)&vendor_data, sizeof(vendor_data));

#if UCI_AUTOSTART_ENABLED
    err = uci_autostart_fira_start();
    if (err != 0)
    {
        QLOGE("Autostart FiRa setup failed, err %d", err);
        return err;
    }
#endif

    return 0;
}

void uci_close_backends()
{
    uci_autostart_fira_stop();

#ifdef UCI_FIRA_BACKEND
    uci_backend_fira_release(&ctx.fira_ctx);
#endif

#ifdef UCI_FTM_BACKEND
    uci_backend_pctt_release(&ctx.pctt_ctx);
#endif

#ifdef UCI_CONF_MANAGER
    uci_backend_cfg_mgr_unregister();
#endif

#ifdef UCI_MAC_BACKEND
    uci_backend_mac_release(&ctx.mac_ctx);
#endif

    uci_backend_manager_release(&ctx.sess_man);

    uci_backend_core_release(&ctx.core_ctx);

    /* We are stopping everything, we will send the device state NTF manually. */
    uwbmac_register_device_state_callback(ctx.uwbmac_ctx, NULL, NULL);
    default_coordinator_init(&ctx.coord, ctx.uwbmac_ctx);
    uci_uninit(&ctx.uci_server);

    uwbmac_exit(ctx.uwbmac_ctx);
}

const app_definition_t helpers_uci_node[] __attribute__((section(".known_apps"))) = {
    {"UCI", mAPP, uci_helper, uci_terminate, uci_on_rx, uci_notify_data_in, NULL}};
