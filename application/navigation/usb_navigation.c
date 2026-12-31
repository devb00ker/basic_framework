#include "usb_navigation.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "navigation_adapter.h"
#include "gimbal.h"
#include "chassis_math.h"

#define SOF                         0xA5u
#define MAX_DATA_LENGTH             56u
#define MAX_FRAME_LENGTH            64u
#define RX_RING_SIZE               512u

#define MSG_HEARTBEAT            0x0101u
#define MSG_NAV_CMD              0x0201u
#define MSG_CHASSIS_FEEDBACK     0x8001u
#define MSG_DYNAMIC_GIMBAL_FEEDBACK 0x8003u
#define MSG_PERCEPTION_FEEDBACK  0x8004u
#define MSG_RECOVERY_FEEDBACK    0x8006u
#define MSG_ACK                  0x8101u

#define HEARTBEAT_PAYLOAD_LENGTH    10u
#define NAV_PAYLOAD_LENGTH          22u

#define ACK_OK                       0u
#define ACK_INVALID                  2u
#define ACK_REASON_NONE              0u
#define ACK_REASON_NOT_AUTHORIZED    1u
#define ACK_REASON_HEARTBEAT_TIMEOUT 2u
#define ACK_REASON_COMMAND_TIMEOUT   3u
#define ACK_REASON_INVALID_VALUE     4u

#define HEARTBEAT_TIMEOUT_MS       200u
#define FEEDBACK_PERIOD_MS          10u
#define DYNAMIC_GIMBAL_FEEDBACK_PERIOD_MS 10u
#define ACK_PERIOD_MS              100u
#define PERCEPTION_PERIOD_MS        50u

extern USBD_HandleTypeDef hUsbDeviceFS;

typedef struct
{
    uint32_t rx_bytes;
    uint32_t valid_frames;
    uint32_t valid_heartbeats;
    uint32_t valid_nav_frames;
    uint32_t header_crc_errors;
    uint32_t frame_crc_errors;
    uint32_t length_errors;
    uint32_t field_errors;
    uint32_t ring_overflows;
    uint32_t tx_frames;
    uint32_t tx_busy;
} UsbNavigationStats;

static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static uint8_t *cdc_rx_buffer;

static UsbNavigationStats stats;
static uint8_t parse_buffer[MAX_FRAME_LENGTH];
static uint16_t parse_length;

static uint32_t last_heartbeat_ms;
static uint32_t last_feedback_ms;
static uint32_t last_gimbal_feedback_ms;
static uint32_t last_ack_ms;
static uint16_t feedback_seq;
static uint16_t gimbal_feedback_seq;
static uint16_t ack_seq;
static uint16_t latest_nav_seq;
static uint8_t heartbeat_seen;
static uint8_t nav_ack_pending;
static uint8_t nav_ack_status;
static uint8_t nav_ack_reason;
static uint8_t fresh_nav_required;
static volatile uint16_t tx_in_flight_msg_id;
static uint64_t last_robot_loop_start_us;
static uint8_t feedback_tx_buffer[MAX_FRAME_LENGTH];
static uint8_t gimbal_feedback_tx_buffer[MAX_FRAME_LENGTH];
static uint8_t ack_tx_buffer[MAX_FRAME_LENGTH];
static uint8_t perception_tx_buffer[MAX_FRAME_LENGTH];
static uint32_t last_perception_ms;
static uint16_t perception_seq;
static volatile uint8_t disconnect_pending;
static uint8_t usb_was_configured;
static NavigationRecoveryState recovery;
static uint8_t nav_seen;
static uint32_t last_recovery_ms;
static uint16_t recovery_seq;
static uint8_t recovery_tx_buffer[MAX_FRAME_LENGTH];
static void ClearTarget(uint8_t reason, uint32_t now);

volatile UsbNavigationState g_usb_navigation;

static void UsbTxCompleteCallback(uint16_t length)
{
    (void)length;
    ++g_usb_navigation.tx_complete_count;
    if (tx_in_flight_msg_id == MSG_CHASSIS_FEEDBACK)
        ++g_usb_navigation.feedback_tx_complete_count;
    else if (tx_in_flight_msg_id == MSG_DYNAMIC_GIMBAL_FEEDBACK)
        ++g_usb_navigation.gimbal_feedback_tx_complete_count;
    else if (tx_in_flight_msg_id == MSG_ACK)
        ++g_usb_navigation.ack_tx_complete_count;
    else if (tx_in_flight_msg_id == MSG_PERCEPTION_FEEDBACK)
        ++g_usb_navigation.perception_tx_complete_count;
    else if (tx_in_flight_msg_id == MSG_RECOVERY_FEEDBACK)
        ++g_usb_navigation.recovery_tx_complete_count;
    else
        ++g_usb_navigation.tx_complete_unmatched_count;
    tx_in_flight_msg_id = 0u;
}

static uint16_t ReadU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static float ReadFloat32(const uint8_t *data)
{
    uint32_t bits = ReadU32(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void WriteFloat32(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    WriteU32(data, bits);
}

static uint8_t Crc8(const uint8_t *data, uint16_t length)
{
    uint8_t crc = 0x00u;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < length; ++i)
    {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; ++bit)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x31u) : (uint8_t)(crc << 1);
    }
    return crc;
}

static uint16_t Crc16Modbus(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < length; ++i)
    {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; ++bit)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static void UsbRxCallback(uint16_t length)
{
    uint16_t i;

    stats.rx_bytes += length;
    for (i = 0u; i < length; ++i)
    {
        uint16_t next = (uint16_t)((rx_head + 1u) % RX_RING_SIZE);
        if (next == rx_tail)
        {
            ++stats.ring_overflows;
            g_usb_navigation.ring_overflow_count = stats.ring_overflows;
            break;
        }
        rx_ring[rx_head] = cdc_rx_buffer[i];
        rx_head = next;
    }
}

static uint8_t RingPop(uint8_t *value)
{
    if (rx_tail == rx_head)
        return 0u;

    *value = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) % RX_RING_SIZE);
    return 1u;
}

static uint8_t JetsonOnline(uint32_t now)
{
    return heartbeat_seen && (uint32_t)(now - last_heartbeat_ms) <= HEARTBEAT_TIMEOUT_MS;
}

static void HandleHeartbeat(const uint8_t *payload, uint16_t payload_length,
                            uint16_t flags, uint32_t now)
{
    uint8_t requested_control;
    uint8_t jetson_state;

    if (payload_length != HEARTBEAT_PAYLOAD_LENGTH)
    {
        ++stats.field_errors;
        g_usb_navigation.invalid_field_count = stats.field_errors;
        return;
    }

    requested_control = payload[6];
    jetson_state = payload[7];
    if (requested_control > 3u || jetson_state > 3u || ReadU16(payload + 8u) != 0u ||
        (flags & (uint16_t)~0x0007u) != 0u || (flags & 0x0001u) == 0u)
    {
        ++stats.field_errors;
        g_usb_navigation.invalid_field_count = stats.field_errors;
        return;
    }

    g_usb_navigation.heartbeat_seq = ReadU16(payload);
    g_usb_navigation.heartbeat_flags = flags;
    g_usb_navigation.requested_control = requested_control;
    g_usb_navigation.jetson_state = jetson_state;
    g_usb_navigation.last_heartbeat_rx_ms = now;
    (void)ReadU32(payload + 2u);
    last_heartbeat_ms = now;
    heartbeat_seen = 1u;
    ++stats.valid_heartbeats;
    g_usb_navigation.valid_heartbeat_count = stats.valid_heartbeats;
    const uint8_t requested=requested_control==1u || requested_control==3u;
    NavigationRecoveryHeartbeat(&recovery,requested);
    if (!requested) {
        ClearTarget(USB_NAV_STOP_NOT_REQUESTED,now);
        fresh_nav_required=1u;
    }
}

static void HandleNavCommand(const uint8_t *payload, uint16_t payload_length,
                             uint16_t flags, uint32_t now)
{
    float vx;
    float vy;
    float wz;
    uint8_t nav_mode;
    uint16_t timeout_ms;
    uint8_t valid = 1u;

    if (payload_length != NAV_PAYLOAD_LENGTH)
    {
        ++stats.field_errors;
        g_usb_navigation.invalid_field_count = stats.field_errors;
        return;
    }

    latest_nav_seq = ReadU16(payload);
    vx = ReadFloat32(payload + 6u);
    vy = ReadFloat32(payload + 10u);
    wz = ReadFloat32(payload + 14u);
    nav_mode = payload[18];
    timeout_ms = ReadU16(payload + 20u);

    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz) ||
        hypotf(vx, vy) > CHASSIS_NAV_MAX_SPEED_MPS ||
        fabsf(wz) > CHASSIS_NAV_MAX_YAW_RATE_RADPS ||
        nav_mode > 1u || payload[19] != 0u || timeout_ms < 50u || timeout_ms > 500u ||
        (flags & (uint16_t)~0x0003u) != 0u ||
        (nav_mode == 0u && (flags != 0u || vx != 0.0f || vy != 0.0f || wz != 0.0f)) ||
        (nav_mode == 1u && flags != 0x0003u))
    {
        valid = 0u;
        ++stats.field_errors;
        g_usb_navigation.invalid_field_count = stats.field_errors;
    }

    nav_ack_status = valid ? ACK_OK : ACK_INVALID;
    nav_ack_reason = valid ? ACK_REASON_NONE : ACK_REASON_INVALID_VALUE;
    nav_ack_pending = 1u;
    if (valid)
    {
        ++stats.valid_nav_frames;
        nav_seen=1u;
        g_usb_navigation.nav_seq = latest_nav_seq;
        g_usb_navigation.nav_flags = flags;
        g_usb_navigation.nav_mode = nav_mode;
        g_usb_navigation.nav_timeout_ms = timeout_ms;
        g_usb_navigation.last_nav_rx_ms = now;
        g_usb_navigation.rx_vx_mps = vx;
        g_usb_navigation.rx_vy_mps = vy;
        g_usb_navigation.rx_wz_radps = wz;
        g_usb_navigation.valid_nav_count = stats.valid_nav_frames;
        const uint8_t requested=g_usb_navigation.requested_control==1u ||
                                g_usb_navigation.requested_control==3u;
        const uint8_t result=NavigationRecoveryCommand(&recovery,nav_mode==0u,
            vx==0.0f && vy==0.0f && wz==0.0f);
        if (nav_mode==0u || result!=2u || !JetsonOnline(now) || !requested) {
            fresh_nav_required=1u;
            ClearTarget(USB_NAV_STOP_NOT_AUTHORIZED,now);
        } else fresh_nav_required=0u;
    }

    (void)ReadU32(payload + 2u);
}

static void DispatchFrame(const uint8_t *frame, uint16_t frame_length, uint32_t now)
{
    uint16_t msg_id = ReadU16(frame + 4u);
    uint16_t flags = ReadU16(frame + 6u);
    uint16_t payload_length = (uint16_t)(frame_length - 10u);
    const uint8_t *payload = frame + 8u;

    ++stats.valid_frames;
    if (msg_id == MSG_HEARTBEAT)
        HandleHeartbeat(payload, payload_length, flags, now);
    else if (msg_id == MSG_NAV_CMD)
        HandleNavCommand(payload, payload_length, flags, now);
}

static void ParseByte(uint8_t byte, uint32_t now)
{
    uint16_t data_length;
    uint16_t frame_length;
    uint16_t expected_crc;

    if (parse_length == 0u)
    {
        if (byte == SOF)
            parse_buffer[parse_length++] = byte;
        return;
    }

    if (parse_length >= MAX_FRAME_LENGTH)
    {
        parse_length = 0u;
        ++stats.length_errors;
        g_usb_navigation.length_error_count = stats.length_errors;
        if (byte == SOF)
            parse_buffer[parse_length++] = byte;
        return;
    }

    parse_buffer[parse_length++] = byte;
    if (parse_length < 4u)
        return;

    data_length = ReadU16(parse_buffer + 1u);
    if (data_length < 2u || data_length > MAX_DATA_LENGTH)
    {
        parse_length = 0u;
        ++stats.length_errors;
        g_usb_navigation.length_error_count = stats.length_errors;
        return;
    }

    if (parse_length == 4u && Crc8(parse_buffer, 3u) != parse_buffer[3])
    {
        parse_length = 0u;
        ++stats.header_crc_errors;
        g_usb_navigation.crc8_error_count = stats.header_crc_errors;
        return;
    }

    frame_length = (uint16_t)(data_length + 8u);
    if (parse_length < frame_length)
        return;

    expected_crc = ReadU16(parse_buffer + frame_length - 2u);
    if (Crc16Modbus(parse_buffer, (uint16_t)(frame_length - 2u)) == expected_crc)
        DispatchFrame(parse_buffer, frame_length, now);
    else
    {
        ++stats.frame_crc_errors;
        g_usb_navigation.crc16_error_count = stats.frame_crc_errors;
    }

    parse_length = 0u;
}

static uint8_t UsbTxReady(void)
{
    USBD_CDC_HandleTypeDef *cdc;

    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL)
        return 0u;
    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return cdc->TxState == 0u;
}

static uint16_t BuildFrame(uint16_t msg_id, uint16_t flags,
                           const uint8_t *payload, uint16_t payload_length,
                           uint8_t *frame)
{
    uint16_t data_length = (uint16_t)(2u + payload_length);
    uint16_t frame_length = (uint16_t)(payload_length + 10u);
    uint16_t crc;

    frame[0] = SOF;
    WriteU16(frame + 1u, data_length);
    frame[3] = Crc8(frame, 3u);
    WriteU16(frame + 4u, msg_id);
    WriteU16(frame + 6u, flags);
    memcpy(frame + 8u, payload, payload_length);
    crc = Crc16Modbus(frame, (uint16_t)(frame_length - 2u));
    WriteU16(frame + frame_length - 2u, crc);
    return frame_length;
}

static uint8_t TryTransmit(uint16_t msg_id, uint16_t flags,
                           const uint8_t *payload, uint16_t payload_length)
{
    uint8_t *tx_buffer = msg_id == MSG_CHASSIS_FEEDBACK ? feedback_tx_buffer :
        (msg_id == MSG_DYNAMIC_GIMBAL_FEEDBACK ?
            gimbal_feedback_tx_buffer :
            (msg_id == MSG_PERCEPTION_FEEDBACK ? perception_tx_buffer :
             (msg_id == MSG_RECOVERY_FEEDBACK ? recovery_tx_buffer : ack_tx_buffer)));
    uint16_t frame_length;

    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == NULL)
    {
        ++g_usb_navigation.tx_not_configured_count;
        return 0u;
    }
    if (!UsbTxReady())
    {
        ++stats.tx_busy;
        if (msg_id == MSG_CHASSIS_FEEDBACK)
            ++g_usb_navigation.feedback_tx_busy_count;
        else if (msg_id == MSG_DYNAMIC_GIMBAL_FEEDBACK)
            ++g_usb_navigation.gimbal_feedback_tx_busy_count;
        else if (msg_id == MSG_ACK)
            ++g_usb_navigation.ack_tx_busy_count;
        else if (msg_id == MSG_PERCEPTION_FEEDBACK)
            ++g_usb_navigation.perception_tx_busy_count;
        else if (msg_id == MSG_RECOVERY_FEEDBACK)
            ++g_usb_navigation.recovery_tx_busy_count;
        return 0u;
    }

    frame_length = BuildFrame(msg_id, flags, payload, payload_length, tx_buffer);
    tx_in_flight_msg_id = msg_id;
    if (CDC_Transmit_FS(tx_buffer, frame_length) != USBD_OK)
    {
        tx_in_flight_msg_id = 0u;
        ++stats.tx_busy;
        if (msg_id == MSG_CHASSIS_FEEDBACK)
            ++g_usb_navigation.feedback_tx_busy_count;
        else if (msg_id == MSG_DYNAMIC_GIMBAL_FEEDBACK)
            ++g_usb_navigation.gimbal_feedback_tx_busy_count;
        else if (msg_id == MSG_ACK)
            ++g_usb_navigation.ack_tx_busy_count;
        else if (msg_id == MSG_PERCEPTION_FEEDBACK)
            ++g_usb_navigation.perception_tx_busy_count;
        else if (msg_id == MSG_RECOVERY_FEEDBACK)
            ++g_usb_navigation.recovery_tx_busy_count;
        return 0u;
    }
    /* The CDC class retains tx_buffer until the IN transfer-complete callback.
     * It is rebuilt only after TxState returns to idle. */
    ++stats.tx_frames;
    if (msg_id == MSG_CHASSIS_FEEDBACK)
        ++g_usb_navigation.feedback_tx_success_count;
    else if (msg_id == MSG_DYNAMIC_GIMBAL_FEEDBACK)
        ++g_usb_navigation.gimbal_feedback_tx_success_count;
    else if (msg_id == MSG_ACK)
        ++g_usb_navigation.ack_tx_success_count;
    else if (msg_id == MSG_PERCEPTION_FEEDBACK)
        ++g_usb_navigation.perception_tx_success_count;
    else if (msg_id == MSG_RECOVERY_FEEDBACK)
        ++g_usb_navigation.recovery_tx_success_count;
    return 1u;
}

static void LatchStopSnapshot(uint8_t reason, uint32_t now)
{
    g_usb_navigation.latched_stop_reason = reason;
    g_usb_navigation.latched_stop_tick_ms = now;
    g_usb_navigation.latched_authorization_fault_bits = g_usb_navigation.authorization_fault_bits;
    g_usb_navigation.latched_gimbal_diagnostic_bits = g_usb_navigation.gimbal_diagnostic_bits;
    g_usb_navigation.latched_big_yaw_feedback_age_ms = g_usb_navigation.big_yaw_feedback_age_ms;
    g_usb_navigation.latched_small_yaw_feedback_age_ms = g_usb_navigation.small_yaw_feedback_age_ms;
    g_usb_navigation.latched_pitch_feedback_age_ms = g_usb_navigation.pitch_feedback_age_ms;
    g_usb_navigation.latched_big_yaw_violation_ms = g_usb_navigation.big_yaw_violation_ms;
    g_usb_navigation.latched_big_yaw_error_cdeg = g_usb_navigation.big_yaw_error_cdeg;
    g_usb_navigation.latched_small_yaw_error_cdeg = g_usb_navigation.small_yaw_error_cdeg;
    g_usb_navigation.latched_pitch_error_cdeg = g_usb_navigation.pitch_error_cdeg;
    g_usb_navigation.latched_big_yaw_ecd = g_usb_navigation.big_yaw_ecd;
    g_usb_navigation.latched_small_yaw_ecd = g_usb_navigation.small_yaw_ecd;
    g_usb_navigation.latched_pitch_ecd = g_usb_navigation.pitch_ecd;
    g_usb_navigation.latched_physical_mode_switch = g_usb_navigation.physical_mode_switch;
    g_usb_navigation.latched_physical_pause = g_usb_navigation.physical_pause;
    g_usb_navigation.latched_gimbal_hold_fault = g_usb_navigation.gimbal_hold_fault_latched;
}

static void ClearTarget(uint8_t reason, uint32_t now)
{
    if (g_usb_navigation.target_active)
    {
        LatchStopSnapshot(reason, now);
        g_usb_navigation.target_stopped_ms = now;
        ++g_usb_navigation.target_stop_count;
        nav_ack_pending = 1u;
    }

    g_usb_navigation.target_vx_mps = 0.0f;
    g_usb_navigation.target_vy_mps = 0.0f;
    g_usb_navigation.target_wz_radps = 0.0f;
    g_usb_navigation.target_active = 0u;
    g_usb_navigation.control_source = 0u;
    g_usb_navigation.chassis_mode = 0u;
    g_usb_navigation.stop_reason = reason;
}

static void UpdateNavigationGate(uint32_t now)
{
    uint8_t was_active = g_usb_navigation.target_active;
    uint8_t nav_requested;
    uint8_t nav_flags_valid;

    g_usb_navigation.heartbeat_age_ms = heartbeat_seen ?
        (uint32_t)(now - g_usb_navigation.last_heartbeat_rx_ms) : UINT32_MAX;
    g_usb_navigation.heartbeat_fresh = heartbeat_seen &&
        g_usb_navigation.heartbeat_age_ms <= HEARTBEAT_TIMEOUT_MS;

    g_usb_navigation.nav_age_ms = nav_seen ?
        (uint32_t)(now - g_usb_navigation.last_nav_rx_ms) : UINT32_MAX;
    g_usb_navigation.nav_fresh = nav_seen &&
        g_usb_navigation.nav_timeout_ms >= 50u &&
        g_usb_navigation.nav_age_ms <= g_usb_navigation.nav_timeout_ms;

    nav_requested = (g_usb_navigation.requested_control == 1u ||
                     g_usb_navigation.requested_control == 3u);
    nav_flags_valid = (g_usb_navigation.nav_flags & 0x0003u) == 0x0003u;

    g_usb_navigation.navigation_authorized = NavigationAdapterIsAuthorized() &&
        recovery.match_session && recovery.stable_confirmed && !recovery.pause_active;

    if (g_usb_navigation.nav_mode == 0u || !nav_flags_valid)
    {
        fresh_nav_required = 1u;
        ClearTarget(USB_NAV_STOP_FRAME, now);
    }
    else if (!g_usb_navigation.heartbeat_fresh)
    {
        fresh_nav_required = 1u;
        ClearTarget(USB_NAV_STOP_HEARTBEAT_TIMEOUT, now);
    }
    else if (!g_usb_navigation.nav_fresh)
    {
        fresh_nav_required = 1u;
        ClearTarget(USB_NAV_STOP_COMMAND_TIMEOUT, now);
    }
    else if (!nav_requested)
    {
        fresh_nav_required = 1u;
        ClearTarget(USB_NAV_STOP_NOT_REQUESTED, now);
    }
    else if (!g_usb_navigation.navigation_authorized)
    {
        fresh_nav_required = 1u;
        ClearTarget(USB_NAV_STOP_NOT_AUTHORIZED, now);
    }
    else if (fresh_nav_required || recovery.recovery_state!=NAV_RECOVERY_NORMAL)
        ClearTarget(USB_NAV_STOP_FRAME, now);
    else
    {
        float vx = g_usb_navigation.rx_vx_mps;
        float vy = g_usb_navigation.rx_vy_mps;
        ChassisNavigationTranslation(&vx, &vy);
        g_usb_navigation.target_vx_mps = vx;
        g_usb_navigation.target_vy_mps = vy;
        g_usb_navigation.target_wz_radps = g_usb_navigation.rx_wz_radps;
        g_usb_navigation.target_active = 1u;
        g_usb_navigation.control_source = 3u;
        g_usb_navigation.chassis_mode = 3u;
        g_usb_navigation.stop_reason = USB_NAV_STOP_ACTIVE;

        if (!was_active)
        {
            g_usb_navigation.target_started_ms = now;
            ++g_usb_navigation.target_active_count;
            nav_ack_pending = 1u;
        }
    }
}

static uint32_t BuildAckDetail(void)
{
    uint32_t detail = 0u;

    if (g_usb_navigation.heartbeat_fresh) detail |= 1u << 0;
    if (g_usb_navigation.nav_fresh) detail |= 1u << 1;
    if (g_usb_navigation.navigation_authorized) detail |= 1u << 2;
    if (g_usb_navigation.requested_control == 1u ||
        g_usb_navigation.requested_control == 3u) detail |= 1u << 3;
    if (g_usb_navigation.nav_mode == 1u) detail |= 1u << 4;
    if ((g_usb_navigation.nav_flags & 0x0003u) == 0x0003u) detail |= 1u << 5;
    if (g_usb_navigation.target_active) detail |= 1u << 6;
    if (g_usb_navigation.feedback_enabled) detail |= 1u << 7;
    detail |= ((uint32_t)g_usb_navigation.stop_reason & 0xFFu) << 8;
    detail |= (stats.valid_nav_frames & 0xFFFFu) << 16;
    return detail;
}

static uint8_t SendChassisFeedback(uint32_t now)
{
    uint8_t payload[26] = {0};
    float body_vx;
    float body_vy;
    float body_wz;
    uint32_t fault_mask;
    uint8_t wheel_feedback_valid = NavigationAdapterGetChassisFeedback(
        &body_vx, &body_vy, &body_wz, &fault_mask);
    uint8_t executing = g_usb_navigation.target_active && wheel_feedback_valid;

    /* No new 0x8001 fault bit is assigned unilaterally. Gimbal hold health is
     * included in authorization flag bit1. A dedicated bit remains a protocol
     * freeze item for both Jetson and C-board. */

    WriteU16(payload, feedback_seq);
    WriteU32(payload + 2u, now);
    WriteFloat32(payload + 6u, body_vx);
    WriteFloat32(payload + 10u, body_vy);
    WriteFloat32(payload + 14u, body_wz);
    if (executing)
    {
        payload[18] = g_usb_navigation.control_source;
        payload[19] = g_usb_navigation.chassis_mode;
    }
    else if (NavigationAdapterIsRemoteMode())
    {
        payload[18] = 1u;
        payload[19] = NavigationAdapterIsRemoteSpinActive() ? 2u : 1u;
    }
    payload[20] = NavigationAdapterIsRemoteOnline();
    payload[21] = JetsonOnline(now);
    WriteU32(payload + 22u, fault_mask);

    uint16_t flags = 0u;
    if (wheel_feedback_valid)
        flags |= 1u << 0;
    if (g_usb_navigation.navigation_authorized && g_usb_navigation.heartbeat_fresh &&
        wheel_feedback_valid)
        flags |= 1u << 1;
    if (executing)
        flags |= 1u << 2;
    g_usb_navigation.feedback_last_flags = flags;
    if (TryTransmit(MSG_CHASSIS_FEEDBACK, flags, payload, sizeof(payload)))
    {
        ++feedback_seq;
        return 1u;
    }
    return 0u;
}

static uint8_t SendDynamicGimbalFeedback(uint32_t now)
{
    uint8_t payload[30] = {0};
    NavigationDynamicYawFeedback feedback;

    NavigationAdapterGetDynamicYawFeedback(&feedback);
    WriteU16(payload, gimbal_feedback_seq);
    WriteU32(payload + 2u, now);
    WriteU32(payload + 6u, feedback.sample_time_ms);
    WriteU16(payload + 10u, feedback.big_yaw_ecd);
    WriteFloat32(payload + 12u, feedback.big_yaw_relative_deg);
    WriteFloat32(payload + 16u, feedback.big_yaw_rate_degps);
    WriteU16(payload + 20u, feedback.small_yaw_ecd);
    WriteU16(payload + 22u, feedback.pitch_ecd);
    WriteU16(payload + 24u, feedback.valid_bits);
    WriteU16(payload + 26u, feedback.state_epoch);
    WriteU16(payload + 28u, 1u);

    if (TryTransmit(MSG_DYNAMIC_GIMBAL_FEEDBACK, 0u, payload, sizeof(payload)))
    {
        ++gimbal_feedback_seq;
        return 1u;
    }
    return 0u;
}

static void SendLatestNavAck(uint32_t now)
{
    uint8_t payload[16] = {0};

    WriteU16(payload, ack_seq++);
    WriteU32(payload + 2u, now);
    WriteU16(payload + 6u, MSG_NAV_CMD);
    WriteU16(payload + 8u, latest_nav_seq);
    if (g_usb_navigation.nav_mode == 1u && !g_usb_navigation.target_active)
    {
        payload[10] = ACK_INVALID;
        if (!g_usb_navigation.navigation_authorized)
            payload[11] = ACK_REASON_NOT_AUTHORIZED;
        else if (!g_usb_navigation.heartbeat_fresh)
            payload[11] = ACK_REASON_HEARTBEAT_TIMEOUT;
        else if (!g_usb_navigation.nav_fresh)
            payload[11] = ACK_REASON_COMMAND_TIMEOUT;
        else
            payload[11] = nav_ack_reason;
    }
    else
    {
        payload[10] = nav_ack_status;
        payload[11] = nav_ack_reason;
    }
    WriteU32(payload + 12u, BuildAckDetail());

    if (TryTransmit(MSG_ACK, 0u, payload, sizeof(payload)))
        nav_ack_pending = 0u;
}

void USBNavigation_NotifyDisconnect(void)
{
    /* CDC deinit may run in an interrupt. Consume this event in the robot task. */
    disconnect_pending = 1u;
}

uint8_t USBNavigationLinkBlocked(void)
{
    return disconnect_pending ||
        (usb_was_configured && (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
                              hUsbDeviceFS.pClassData==NULL)) ||
        g_usb_navigation.link_rearm_required ||
        (heartbeat_seen && !JetsonOnline(HAL_GetTick()));
}

uint8_t USBNavigationScanHoldRequested(void) { return recovery.explicit_stop; }

static void UpdateLinkWatchdog(uint32_t now)
{
    const uint8_t configured = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
                              hUsbDeviceFS.pClassData != NULL;
    if (configured) usb_was_configured = 1u;
    if (disconnect_pending || (usb_was_configured && !configured) ||
        (heartbeat_seen && !JetsonOnline(now)))
    {
        if (!g_usb_navigation.link_rearm_required) ++g_usb_navigation.link_loss_count;
        g_usb_navigation.link_rearm_required = 1u;
        heartbeat_seen = 0u;
        nav_seen = 0u;
        NavigationRecoveryInvalidate(&recovery);
        fresh_nav_required = 1u;
        g_usb_navigation.nav_mode = 0u;
        g_usb_navigation.nav_flags = 0u;
        ClearTarget(USB_NAV_STOP_NOT_AUTHORIZED, now);
        parse_length = 0u;
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        rx_tail = rx_head; /* A disconnected generation cannot leave cached commands. */
        disconnect_pending = 0u;
        __set_PRIMASK(irq);
    }
    if (configured && JetsonOnline(now)) g_usb_navigation.link_rearm_required=0u;
}

static void ObserveRecovery(uint32_t now)
{
    const uint8_t was_session=recovery.match_session;
    const uint8_t was_stable=recovery.stable_confirmed;
    uint32_t faults=NavigationAdapterRecoveryFaults();
    if (hUsbDeviceFS.dev_state!=USBD_STATE_CONFIGURED || !hUsbDeviceFS.pClassData ||
        disconnect_pending) faults|=NAV_FAULT_USB;
    if (!JetsonOnline(now)) faults|=NAV_FAULT_HEARTBEAT;
    if (!nav_seen || (uint32_t)(now-g_usb_navigation.last_nav_rx_ms)>g_usb_navigation.nav_timeout_ms)
        faults|=NAV_FAULT_COMMAND;
    NavigationRecoveryStep(&recovery,now,g_usb_navigation.physical_rc_online,
        g_usb_navigation.physical_mode_switch,g_usb_navigation.physical_pause,faults);
    if (was_session && !recovery.match_session) g_usb_navigation.session_exit_event=1u;
    if (!recovery.stable_confirmed || was_session!=recovery.match_session ||
        (was_stable && !recovery.stable_confirmed)) {
        fresh_nav_required=1u;
        ClearTarget(faults&NAV_FAULT_COMMAND ? USB_NAV_STOP_COMMAND_TIMEOUT :
            faults&NAV_FAULT_HEARTBEAT ? USB_NAV_STOP_HEARTBEAT_TIMEOUT : USB_NAV_STOP_NOT_AUTHORIZED,now);
        g_usb_navigation.rx_vx_mps=g_usb_navigation.rx_vy_mps=g_usb_navigation.rx_wz_radps=0.0f;
    }
    g_usb_navigation.match_session=recovery.match_session;
    g_usb_navigation.recovery_state=recovery.recovery_state;
    g_usb_navigation.recovery_fault_mask=recovery.fault_mask;
}

static uint8_t SendRecoveryFeedback(uint32_t now)
{
    uint8_t payload[20];
    NavigationRecoveryPack(&recovery,recovery_seq,now,payload);
    if (!TryTransmit(MSG_RECOVERY_FEEDBACK,0u,payload,sizeof(payload))) return 0u;
    ++recovery_seq;
    return 1u;
}

static uint8_t SendPerceptionFeedback(uint32_t now)
{
    uint8_t payload[22];
    GimbalScanState state;
    GimbalGetScanState(&state);
    GimbalScanPackFeedback(&state, perception_seq, now, payload);
    if (!TryTransmit(MSG_PERCEPTION_FEEDBACK, 0u, payload, sizeof(payload))) return 0u;
    ++perception_seq;
    return 1u;
}

void USBNavigation_Init(void)
{
    memset(&stats, 0, sizeof(stats));
    rx_head = 0u;
    rx_tail = 0u;
    parse_length = 0u;
    heartbeat_seen = 0u;
    fresh_nav_required = 1u;
    nav_ack_pending = 0u;
    last_feedback_ms = 0u;
    last_gimbal_feedback_ms = 0u;
    last_ack_ms = 0u;
    tx_in_flight_msg_id = 0u;
    last_robot_loop_start_us = 0u;
    memset((void *)&g_usb_navigation, 0, sizeof(g_usb_navigation));
    g_usb_navigation.firmware_build_id = 0x20261231u;
    feedback_seq = 0u;
    gimbal_feedback_seq = 0u;
    ack_seq = 0u;
    g_usb_navigation.diagnostic_revision = 33u;
    recovery=(NavigationRecoveryState){.nav_switch=2u};
    nav_seen=0u;
    recovery_seq=0u;
    last_recovery_ms=0u;
    disconnect_pending = usb_was_configured = 0u;
    last_perception_ms = 0u;
    perception_seq = 0u;
    g_usb_navigation.navigation_authorized = 0u;
    g_usb_navigation.feedback_enabled = 1u;
    g_usb_navigation.stop_reason = USB_NAV_STOP_STARTUP;
    g_usb_navigation.latched_stop_reason = USB_NAV_STOP_STARTUP;
    cdc_rx_buffer = CDCInitRxbufferNcallback(UsbTxCompleteCallback, UsbRxCallback);
}

void USBNavigation_Task(void)
{
    uint8_t byte;
    uint32_t now = HAL_GetTick();

    ++g_usb_navigation.usb_task_call_count;
    g_usb_navigation.session_exit_event=0u;
    UpdateLinkWatchdog(now);
    ObserveRecovery(now); /* Faults revoke old execution before parsing a new generation. */

    while (RingPop(&byte))
        ParseByte(byte, now);

    UpdateLinkWatchdog(now);
    ObserveRecovery(now);
    UpdateNavigationGate(now);

    /* The mandatory 100 Hz feedback has priority. If CDC is busy, keep the
     * deadline outstanding and retry on the next ~5 ms robot-task pass. */
    if (g_usb_navigation.feedback_enabled &&
        (uint32_t)(now - last_feedback_ms) >= FEEDBACK_PERIOD_MS)
    {
        const uint32_t attempt_gap = g_usb_navigation.feedback_last_attempt_ms ?
            (uint32_t)(now - g_usb_navigation.feedback_last_attempt_ms) : 0u;
        ++g_usb_navigation.feedback_task_call_count;
        g_usb_navigation.feedback_last_attempt_ms = now;
        if (attempt_gap > g_usb_navigation.feedback_max_attempt_gap_ms)
            g_usb_navigation.feedback_max_attempt_gap_ms = attempt_gap;
        if (SendChassisFeedback(now))
        {
            const uint32_t success_gap = g_usb_navigation.feedback_last_success_ms ?
                (uint32_t)(now - g_usb_navigation.feedback_last_success_ms) : 0u;
            g_usb_navigation.feedback_last_success_ms = now;
            if (success_gap > g_usb_navigation.feedback_max_success_gap_ms)
                g_usb_navigation.feedback_max_success_gap_ms = success_gap;
            last_feedback_ms = now;
        }
    }
    /* ACK must not starve when both 100 Hz telemetry deadlines consume the
     * normal 5 ms task slots. It may pre-empt one dynamic-gimbal retry, while
     * the mandatory chassis feedback remains the highest priority. */
    else if (nav_ack_pending && (uint32_t)(now - last_ack_ms) >= ACK_PERIOD_MS)
    {
        SendLatestNavAck(now);
        if (!nav_ack_pending)
            last_ack_ms = now;
    }
    else if (g_usb_navigation.feedback_enabled &&
             (uint32_t)(now-last_recovery_ms)>=PERCEPTION_PERIOD_MS)
    {
        if (SendRecoveryFeedback(now)) last_recovery_ms=now;
    }
    else if (g_usb_navigation.feedback_enabled &&
             (uint32_t)(now - last_perception_ms) >= PERCEPTION_PERIOD_MS)
    {
        if (SendPerceptionFeedback(now)) last_perception_ms = now;
    }
    else if (g_usb_navigation.feedback_enabled &&
             (uint32_t)(now - last_gimbal_feedback_ms) >=
                 DYNAMIC_GIMBAL_FEEDBACK_PERIOD_MS)
    {
        const uint32_t attempt_gap = g_usb_navigation.gimbal_feedback_last_attempt_ms ?
            (uint32_t)(now - g_usb_navigation.gimbal_feedback_last_attempt_ms) : 0u;
        ++g_usb_navigation.gimbal_feedback_task_call_count;
        g_usb_navigation.gimbal_feedback_last_attempt_ms = now;
        if (attempt_gap > g_usb_navigation.gimbal_feedback_max_attempt_gap_ms)
            g_usb_navigation.gimbal_feedback_max_attempt_gap_ms = attempt_gap;
        if (SendDynamicGimbalFeedback(now))
        {
            const uint32_t success_gap = g_usb_navigation.gimbal_feedback_last_success_ms ?
                (uint32_t)(now - g_usb_navigation.gimbal_feedback_last_success_ms) : 0u;
            g_usb_navigation.gimbal_feedback_last_success_ms = now;
            if (success_gap > g_usb_navigation.gimbal_feedback_max_success_gap_ms)
                g_usb_navigation.gimbal_feedback_max_success_gap_ms = success_gap;
            last_gimbal_feedback_ms = now;
        }
    }
}

void USBNavigation_RecordRobotLoop(uint64_t start_us, uint64_t finish_us)
{
    uint64_t elapsed = finish_us - start_us;
    uint64_t start_gap = last_robot_loop_start_us ?
        start_us - last_robot_loop_start_us : 0u;
    last_robot_loop_start_us = start_us;
    if (elapsed > UINT32_MAX) elapsed = UINT32_MAX;
    if (start_gap > UINT32_MAX) start_gap = UINT32_MAX;
    ++g_usb_navigation.robot_loop_call_count;
    g_usb_navigation.robot_loop_last_us = (uint32_t)elapsed;
    if ((uint32_t)elapsed > g_usb_navigation.robot_loop_max_us)
        g_usb_navigation.robot_loop_max_us = (uint32_t)elapsed;
    if ((uint32_t)start_gap > g_usb_navigation.robot_loop_max_start_gap_us)
        g_usb_navigation.robot_loop_max_start_gap_us = (uint32_t)start_gap;
}

