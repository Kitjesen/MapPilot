#!/usr/bin/env bash
# Run the optional native camera SHM runtime.
#
# The Orbbec native capture binary writes local binary records. The camera DDS
# publisher wraps that capture process and publishes color/depth/info topics.
# Product launch settings are supplied by session.env.

set -euo pipefail

if [ -f /opt/lingtu/config/thunder-runtime-env.sh ]; then
    # shellcheck disable=SC1091
    source /opt/lingtu/config/thunder-runtime-env.sh
fi

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_CAMERA_DDS_BIN:=${LINGTU_REPO}/bin/lingtu_camera_dds}"
: "${LINGTU_ORBBEC_CAPTURE_BIN:=${LINGTU_REPO}/bin/orbbec_capture}"
: "${LINGTU_REALSENSE_CAPTURE_BIN:=${LINGTU_REPO}/bin/realsense_capture}"
: "${LINGTU_REALSENSE_SERIAL_NUMBER:=}"
: "${LINGTU_CAMERA_DRIVER:=}"
if [ -z "${LINGTU_CAMERA_DRIVER}" ]; then
    echo "ERROR: LINGTU_CAMERA_DRIVER is unset; launch lt-camera.service via ProductControl (session.env)" >&2
    exit 2
fi
case "${LINGTU_CAMERA_DRIVER}" in
    orbbec_native) capture_bin="${LINGTU_ORBBEC_CAPTURE_BIN}" ;;
    realsense_native) capture_bin="${LINGTU_REALSENSE_CAPTURE_BIN}" ;;
    *) echo "Unsupported camera driver: ${LINGTU_CAMERA_DRIVER}" >&2; exit 2 ;;
esac
: "${LINGTU_DDS_DOMAIN_ID:=0}"
: "${LINGTU_ORBBEC_SERIAL_NUMBER:=}"
: "${LINGTU_ORBBEC_UID:=}"
: "${LINGTU_CAMERA_CAPTURE_MAX_FRAMES:=}"
: "${LINGTU_CAMERA_OUTPUT_FORMAT:=native}"
: "${LINGTU_CAMERA_ROTATE:=0}"
: "${LINGTU_CAMERA_UPRIGHT:=0}"

if [ ! -x "${LINGTU_CAMERA_DDS_BIN}" ]; then
    echo "ERROR: native camera DDS publisher is missing or not executable: ${LINGTU_CAMERA_DDS_BIN}" >&2
    echo "Build it with: bash scripts/build/build_camera_dds.sh" >&2
    exit 2
fi

if [ ! -x "${capture_bin}" ]; then
    echo "ERROR: ${LINGTU_CAMERA_DRIVER} capture binary is missing: ${capture_bin}" >&2
    if [ "${LINGTU_CAMERA_DRIVER}" = realsense_native ]; then
        echo "Build it with: bash scripts/build/build_realsense_native.sh" >&2
    else
        echo "Build it with: bash scripts/build/build_orbbec_native.sh" >&2
    fi
    exit 2
fi

mkdir -p "$(dirname "${LINGTU_CAMERA_STATUS_FILE}")"

# Wait for the USB camera instead of exiting: a missing/unplugged camera made
# systemd restart this unit every ~13 s (850 restarts in 3 h on THUNDER-DEV-003)
# while the status file only said "capture ended". Keep the status precise.
case "${LINGTU_CAMERA_DRIVER}" in
    orbbec_native) usb_vendor=2bc5 ;;
    realsense_native) usb_vendor=8086 ;;
esac
: "${LINGTU_USB_SYSFS_DIR:=/sys/bus/usb/devices}"
camera_present() {
    grep -qsx "${usb_vendor}" "${LINGTU_USB_SYSFS_DIR}"/*/idVendor
}
monotonic_seconds() {
    local up _rest
    if [ -r /proc/uptime ] && read -r up _rest < /proc/uptime; then
        printf '%s\n' "${up%%.*}"
        return
    fi
    printf '%s\n' "${SECONDS}"
}
if ! camera_present; then
    last_log=""
    while ! camera_present; do
        now="$(monotonic_seconds)"
        printf '{"schema":"lingtu.camera_dds_status.v1","status":"error","color_frames":0,"depth_frames":0,"info_frames":0,"last_ts":0,"data_plane":"posix_shm","image_dds_enabled":false,"color_shm_sequence":0,"depth_shm_sequence":0,"info_shm_sequence":0,"last_error":"camera device not detected"}\n' \
            > "${LINGTU_CAMERA_STATUS_FILE}.tmp" && mv -f "${LINGTU_CAMERA_STATUS_FILE}.tmp" "${LINGTU_CAMERA_STATUS_FILE}"
        if [ -z "${last_log}" ] || [ $((now - last_log)) -ge 60 ]; then
            echo "lt-camera: ${LINGTU_CAMERA_DRIVER} USB device (vendor ${usb_vendor}) not detected; waiting" >&2
            last_log=${now}
        fi
        sleep 5
    done
    echo "lt-camera: ${LINGTU_CAMERA_DRIVER} USB device detected" >&2
fi

capture_args=(
    --color-width "${LINGTU_CAMERA_COLOR_WIDTH}"
    --color-height "${LINGTU_CAMERA_COLOR_HEIGHT}"
    --color-fps "${LINGTU_CAMERA_COLOR_FPS}"
    --depth-width "${LINGTU_CAMERA_DEPTH_WIDTH}"
    --depth-height "${LINGTU_CAMERA_DEPTH_HEIGHT}"
    --depth-fps "${LINGTU_CAMERA_DEPTH_FPS}"
    --timeout-ms "${LINGTU_CAMERA_CAPTURE_TIMEOUT_MS}"
    --startup-frame-timeout-ms "${LINGTU_CAMERA_STARTUP_FRAME_TIMEOUT_MS}"
)

if [ "${LINGTU_CAMERA_DRIVER}" = realsense_native ]; then
    if [ -n "${LINGTU_REALSENSE_SERIAL_NUMBER}" ]; then
        capture_args+=(--serial-number "${LINGTU_REALSENSE_SERIAL_NUMBER}")
    fi
else
capture_args+=(--connect-timeout-ms "${LINGTU_ORBBEC_CONNECT_TIMEOUT_MS}")
if [ -n "${LINGTU_ORBBEC_SERIAL_NUMBER}" ]; then
    capture_args+=(--serial-number "${LINGTU_ORBBEC_SERIAL_NUMBER}")
fi
if [ -n "${LINGTU_ORBBEC_UID}" ]; then
    capture_args+=(--uid "${LINGTU_ORBBEC_UID}")
fi
capture_args+=(--product-id "${LINGTU_ORBBEC_PRODUCT_ID}")
if [ -n "${LINGTU_ORBBEC_DEVICE_INDEX}" ]; then
    capture_args+=(--device-index "${LINGTU_ORBBEC_DEVICE_INDEX}")
fi
capture_args+=(--sdk-config "${LINGTU_ORBBEC_SDK_CONFIG}")
case "${LINGTU_ORBBEC_ENABLE_FRAME_SYNC}" in
    1|true|TRUE|yes|YES|on|ON)
        capture_args+=(--enable-frame-sync)
        ;;
    *) capture_args+=(--no-frame-sync) ;;
esac
fi
if [ -n "${LINGTU_CAMERA_CAPTURE_MAX_FRAMES}" ]; then
    capture_args+=(--max-frames "${LINGTU_CAMERA_CAPTURE_MAX_FRAMES}")
fi

runtime_args=(
    --domain-id "${LINGTU_DDS_DOMAIN_ID}"
    --capture-bin "${capture_bin}"
    --frame-id "${LINGTU_CAMERA_FRAME_ID}"
    --color-shm "${LINGTU_CAMERA_COLOR_SHM}"
    --depth-shm "${LINGTU_CAMERA_DEPTH_SHM}"
    --info-shm "${LINGTU_CAMERA_INFO_SHM}"
    --shm-slot-count "${LINGTU_CAMERA_SHM_SLOT_COUNT}"
    --shm-slot-capacity-bytes "${LINGTU_CAMERA_SHM_SLOT_CAPACITY_BYTES}"
    --status-file "${LINGTU_CAMERA_STATUS_FILE}"
    --capture-stale-timeout-ms "${LINGTU_CAMERA_CAPTURE_STALE_TIMEOUT_MS}"
    --output-format "${LINGTU_CAMERA_OUTPUT_FORMAT}"
    --rotate "${LINGTU_CAMERA_ROTATE}"
)
case "${LINGTU_CAMERA_UPRIGHT}" in
    1|true|TRUE|yes|YES|on|ON)
        runtime_args+=(--upright)
        ;;
esac
# Native defaults come from the message catalogue; preserve explicit overrides.
for stream in color depth info; do
    key="LINGTU_CAMERA_${stream^^}_TOPIC"
    if [ -n "${!key:-}" ]; then
        runtime_args+=("--${stream}-topic" "${!key}")
    fi
done
case "${LINGTU_CAMERA_PUBLISH_IMAGE_DDS}" in
    1|true|TRUE|yes|YES|on|ON)
        runtime_args+=(--publish-image-dds)
        ;;
    *) runtime_args+=(--no-publish-image-dds) ;;
esac

exec "${LINGTU_CAMERA_DDS_BIN}" \
    "${runtime_args[@]}" \
    -- "${capture_args[@]}"
