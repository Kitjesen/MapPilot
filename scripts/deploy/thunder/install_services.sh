#!/usr/bin/env bash
# Canonical real service installer entrypoint.
#
# Supported modes come only from the real service catalog.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
MODE="${1:-field-cpp}"
source "${SCRIPT_DIR}/../python-runtime.sh"
PYTHON_BIN="$(resolve_lingtu_python)"
export LINGTU_PYTHON="${PYTHON_BIN}"
CURRENT_RELEASE="${LINGTU_CURRENT_LINK:-/opt/lingtu/current}"

require_dual_release_layout() {
    if [ ! -e "${CURRENT_RELEASE}" ] && [ ! -L "${CURRENT_RELEASE}" ]; then
        echo "Refusing to install canonical systemd units: ${CURRENT_RELEASE} is missing." >&2
        echo "Install and activate a dual-layout release before switching systemd to canonical paths." >&2
        return 2
    fi

    local relative
    for relative in \
        bin/navd \
        lib/liblingtu_nav_client.so \
        etc/lingtu \
        share/lingtu \
        build/nav_endpoint/navd \
        build/nav_endpoint/liblingtu_nav_client.so; do
        if [ ! -e "${CURRENT_RELEASE}/${relative}" ]; then
            echo "Refusing to install canonical systemd units: ${CURRENT_RELEASE}/${relative} is missing." >&2
            echo "Install and activate a dual-layout release before switching systemd to canonical paths." >&2
            return 2
        fi
    done
}

require_persistent_stack_binaries() {
    local relative
    for relative in \
        bin/navd \
        bin/slamd \
        bin/mapd \
        bin/lingtu-mapctl \
        bin/lingtu_explore_dds \
        bin/lingtu_traversability_dds \
        lib/liblingtu_nav_client.so; do
        if [ ! -e "${CURRENT_RELEASE}/${relative}" ]; then
            echo "Refusing to install persistent stack systemd units: ${CURRENT_RELEASE}/${relative} is missing." >&2
            echo "Build and stage the full native release before running install_services.sh field-cpp." >&2
            return 2
        fi
    done
}

prepare_shared_runtime_environment() {
    local config_dir="${LINGTU_CONFIG_DIR:-/opt/lingtu/config}"
    local tmpfiles_dir="${LINGTU_TMPFILES_DIR:-/etc/tmpfiles.d}"
    if ! getent passwd lingtu >/dev/null 2>&1; then
        sudo useradd --system --home-dir /var/lib/lingtu --create-home \
            --shell /usr/sbin/nologin lingtu
    fi
    sudo install -d -o lingtu -g lingtu -m 0755 /var/lib/lingtu
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/maps
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/logs
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/task_journal
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/inspection
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/inspection_evidence
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/models
    sudo install -d -o lingtu -g lingtu -m 0750 /var/lib/lingtu/trt_cache
    sudo chown lingtu:lingtu /var/lib/lingtu
    sudo chown -R lingtu:lingtu \
        /var/lib/lingtu/maps \
        /var/lib/lingtu/logs \
        /var/lib/lingtu/task_journal \
        /var/lib/lingtu/inspection \
        /var/lib/lingtu/inspection_evidence \
        /var/lib/lingtu/models \
        /var/lib/lingtu/trt_cache

    sudo mkdir -p "${config_dir}"
    install_lingtu_python_env "${config_dir}/python.env" "${PYTHON_BIN}"
    sudo cp "${SCRIPT_DIR}/runtime-env.sh" "${config_dir}/thunder-runtime-env.sh"
    sudo chmod 0644 "${config_dir}/thunder-runtime-env.sh"
    sudo mkdir -p "${tmpfiles_dir}"
    sudo cp "${SCRIPT_DIR}/lingtu-runtime.conf" "${tmpfiles_dir}/lingtu.conf"
    sudo chmod 0644 "${tmpfiles_dir}/lingtu.conf"
    sudo systemd-tmpfiles --create "${tmpfiles_dir}/lingtu.conf"

    provision_host_defaults
}

run_priv() {
    if [ "${LINGTU_SKIP_SUDO:-0}" != "1" ] && [ "$(id -u)" -ne 0 ]; then
        sudo "$@"
    else
        "$@"
    fi
}

provision_host_defaults() {
    local etc_dir="${LINGTU_ETC_DIR:-/etc/lingtu}"
    local nm_dnsmasq_dir="${LINGTU_NM_DNSMASQ_DIR:-/etc/NetworkManager/dnsmasq-shared.d}"
    local video_env="${etc_dir}/video.env"

    run_priv mkdir -p "${etc_dir}"
    if getent group lingtu >/dev/null 2>&1; then
        run_priv chgrp lingtu "${etc_dir}" || true
    fi
    run_priv chmod 0755 "${etc_dir}"

    # Create default video.env only when absent so legacy boot scripts do not stop lt-video.service
    # while preserving any per-robot encoder tuning.
    if [ ! -f "${video_env}" ]; then
        printf '# Enable pure-Rust WebRTC camera preview (x264 / HW encoder + str0m WHEP) on boot.\nLINGTU_VIDEO_ENCODER=auto\n' \
            | run_priv tee "${video_env}" >/dev/null
        if getent group lingtu >/dev/null 2>&1; then
            run_priv chgrp lingtu "${video_env}" || true
        fi
        run_priv chmod 0644 "${video_env}"
    fi

    # Keep robot Wi-Fi hotspot from hijacking client phones' default route/DNS.
    if [ -f "${SCRIPT_DIR}/doso-no-gateway.conf" ] \
        && { [ -n "${LINGTU_NM_DNSMASQ_DIR:-}" ] || [ -d /etc/NetworkManager ]; }; then
        run_priv mkdir -p "${nm_dnsmasq_dir}"
        run_priv cp "${SCRIPT_DIR}/doso-no-gateway.conf" "${nm_dnsmasq_dir}/doso-no-gateway.conf"
        run_priv chmod 0644 "${nm_dnsmasq_dir}/doso-no-gateway.conf"
    fi
}

install_stack_target() {
    local systemd_dir="${LINGTU_SYSTEMD_DIR:-/etc/systemd/system}"
    sudo cp "${SCRIPT_DIR}/lt-stack.target" "${systemd_dir}/lt-stack.target"
    sudo chmod 0644 "${systemd_dir}/lt-stack.target"
    sudo cp "${SCRIPT_DIR}/lt-safe-lockout.service" "${systemd_dir}/lt-safe-lockout.service"
    sudo chmod 0644 "${systemd_dir}/lt-safe-lockout.service"
}

catalog_services_for_mode() {
    local mode="$1"
    PYTHONPATH="${REPO_ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}" \
        "${PYTHON_BIN}" -m lingtu.real.service_catalog install-services "${mode}"
}

catalog_install_modes() {
    PYTHONPATH="${REPO_ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}" \
        "${PYTHON_BIN}" -m lingtu.real.service_catalog install-modes
}

usage() {
    echo "Usage: $0 [<catalog-mode>]" >&2
    echo "Catalog modes:" >&2
    catalog_install_modes >&2 || true
}

run_catalog_services() {
    local service_text="$1"
    local include_stack_target="${2:-0}"
    local services=()
    mapfile -t services <<< "${service_text}"
    if [ "${#services[@]}" -eq 0 ]; then
        echo "real service install plan is empty." >&2
        exit 2
    fi

    # Resolve all unit files and retired units in one Python call so batch installation
    # performs one shared prep pass, one daemon-reload, and one disable call.
    local systemd_dir="${LINGTU_SYSTEMD_DIR:-/etc/systemd/system}"
    prepare_shared_runtime_environment

    mapfile -t resolved_rows < <(
        PYTHONPATH="${REPO_ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}" \
            "${PYTHON_BIN}" - "${services[@]}" <<'PY'
import sys
from lingtu.real.service_catalog import service_install_unit, service_spec

for name in sys.argv[1:]:
    unit = service_install_unit(name)
    spec = service_spec(name)
    if not unit or spec is None:
        raise SystemExit(f"Unknown real catalog service: {name}")
    retired = ",".join(spec.retired_units)
    print(f"{name}\t{unit}\t{retired}")
PY
    )

    local installed_units=()
    local retired_units=()
    local row svc unit retired_csv
    for row in "${resolved_rows[@]}"; do
        IFS=$'\t' read -r svc unit retired_csv <<< "${row}"
        installed_units+=("${unit}")
        if [ -n "${retired_csv}" ]; then
            IFS=',' read -ra _ret <<< "${retired_csv}"
            retired_units+=("${_ret[@]}")
        fi
        if [ "${svc}" = "driver" ]; then
            LINGTU_BATCH_SERVICE_INSTALL=1 LINGTU_SERVICE_UNIT="${unit}" \
                bash "${SCRIPT_DIR}/install_driver_service.sh"
        else
            sudo cp "${SCRIPT_DIR}/${unit}" "${systemd_dir}/${unit}"
            sudo chmod 0644 "${systemd_dir}/${unit}"
            echo "Installed Thunder ${svc} service: ${systemd_dir}/${unit}"
        fi
    done

    if [ "${include_stack_target}" = "1" ]; then
        install_stack_target
        installed_units+=("lt-stack.target")
        if [ -f "${SCRIPT_DIR}/lt-agent.service" ]; then
            sudo cp "${SCRIPT_DIR}/lt-agent.service" "${systemd_dir}/lt-agent.service"
            sudo chmod 0644 "${systemd_dir}/lt-agent.service"
            installed_units+=("lt-agent.service")
            echo "Installed Thunder lt-agent service: ${systemd_dir}/lt-agent.service"
        fi
    fi

    if [ -f "${SCRIPT_DIR}/configure_platform_overrides.py" ]; then
        sudo env LINGTU_CPU_AFFINITY="${LINGTU_CPU_AFFINITY:-auto}" \
            "${PYTHON_BIN}" "${SCRIPT_DIR}/configure_platform_overrides.py" \
            --systemd-dir "${systemd_dir}" \
            --voice-env "${LINGTU_VOICE_ENV_FILE:-/etc/lingtu/voice.env}" \
            --pin-rt-irqs \
            "${installed_units[@]}"
    fi

    sudo systemctl daemon-reload

    local active_retired=()
    if [ "${#retired_units[@]}" -gt 0 ]; then
        mapfile -t existing_retired < <(
            systemctl list-unit-files "${retired_units[@]}" --no-legend 2>/dev/null \
                | awk '{print $1}'
        )
        for unit in "${existing_retired[@]}"; do
            [ -n "${unit}" ] && active_retired+=("${unit}")
        done
    fi
    if [ "${#active_retired[@]}" -gt 0 ]; then
        sudo systemctl disable --now "${active_retired[@]}"
        echo "Disabled retired LingTu services: ${active_retired[*]}"
    fi

    if [ "${#installed_units[@]}" -gt 0 ]; then
        sudo systemctl disable "${installed_units[@]}"
    fi
}

main() {
    local service_text
    if service_text="$(catalog_services_for_mode "${MODE}")"; then
        require_dual_release_layout
        local include_stack_target=0
        if [ "${MODE}" = "field-cpp" ]; then
            require_persistent_stack_binaries
            include_stack_target=1
        fi
        run_catalog_services "${service_text}" "${include_stack_target}"
        return
    fi

    echo "Unknown real service install mode: ${MODE}" >&2
    usage
    return 2
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
