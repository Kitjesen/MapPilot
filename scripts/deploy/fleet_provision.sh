#!/usr/bin/env bash
# Batch-audit and idempotently provision a fleet of LingTu Thunder robots over SSH.
#
# Never touches doso-brainstem.service, never sends motion commands, and never embeds
# secrets in git. Credentials (NTRIP / Amap) are optionally supplied at runtime from
# local operator files (--ntrip-env / --amap-json).
#
# Examples:
#   # 1. Read-only fleet health & config audit across multiple robots
#   bash scripts/deploy/fleet_provision.sh --hosts 192.168.0.46,192.168.0.47
#
#   # 2. Batch-provision host defaults + udev + userdata fsck pass=2 + credentials
#   bash scripts/deploy/fleet_provision.sh --hosts-file fleet.txt --apply \
#     --install-deps --install-udev --fix-userdata-fsck \
#     --ntrip-env ~/.config/lingtu/ntrip.env \
#     --amap-json ~/.config/lingtu/amap.json

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
THUNDER_DIR="${SCRIPT_DIR}/thunder"

HOSTS_CSV=""
HOSTS_FILE=""
SSH_USER="${LINGTU_FLEET_SSH_USER:-root}"
SSH_IDENTITY="${LINGTU_FLEET_SSH_KEY:-}"
SSH_CONNECT_TIMEOUT="${LINGTU_FLEET_SSH_TIMEOUT:-5}"
APPLY=0
INSTALL_DEPS=0
INSTALL_UDEV=0
FIX_USERDATA_FSCK=0
NTRIP_ENV_FILE=""
AMAP_JSON_FILE=""

usage() {
    cat <<'EOF'
Usage: fleet_provision.sh (--hosts IP1,IP2 | --hosts-file FILE) [OPTIONS]

Modes:
  (default)              Read-only audit table across all target robots
  --apply                Idempotently apply host defaults (video.env, hotspot no-gateway,
                         ensure lt-video running when lt-camera is active)

Optional --apply actions:
  --install-deps         Install libx264-dev via apt-get if missing on target
  --install-udev         Install canonical 99-doso-hardware.rules and reload udev
  --fix-userdata-fsck    Set PARTLABEL=userdata fsck pass 0 -> 2 in /etc/fstab (with backup)
  --ntrip-env FILE       Merge NTRIP key=value lines into /etc/lingtu/stack.env (0640) and restart lt-gnss
  --amap-json FILE       Install /etc/lingtu/amap.json (0600 lingtu:lingtu) and verify /api/v1/geography/verify

SSH options:
  --user USER            Default SSH user when host entry omits user@ (default: root)
  --identity FILE        Optional SSH private key path (or set LINGTU_FLEET_SSH_KEY)
  --timeout SEC          SSH connect timeout seconds (default: 5)
  -h, --help             Show this help
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --hosts)
            HOSTS_CSV="${2:?missing value for --hosts}"
            shift 2
            ;;
        --hosts-file)
            HOSTS_FILE="${2:?missing value for --hosts-file}"
            shift 2
            ;;
        --user)
            SSH_USER="${2:?missing value for --user}"
            shift 2
            ;;
        --identity)
            SSH_IDENTITY="${2:?missing value for --identity}"
            shift 2
            ;;
        --timeout)
            SSH_CONNECT_TIMEOUT="${2:?missing value for --timeout}"
            shift 2
            ;;
        --check)
            APPLY=0
            shift
            ;;
        --apply)
            APPLY=1
            shift
            ;;
        --install-deps)
            INSTALL_DEPS=1
            shift
            ;;
        --install-udev)
            INSTALL_UDEV=1
            shift
            ;;
        --fix-userdata-fsck)
            FIX_USERDATA_FSCK=1
            shift
            ;;
        --ntrip-env)
            NTRIP_ENV_FILE="${2:?missing value for --ntrip-env}"
            shift 2
            ;;
        --amap-json)
            AMAP_JSON_FILE="${2:?missing value for --amap-json}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: unknown argument: $1" >&2
            usage >&2
            exit 64
            ;;
    esac
done

HOSTS=()
if [ -n "${HOSTS_CSV}" ]; then
    IFS=',' read -ra _raw_hosts <<< "${HOSTS_CSV}"
    for h in "${_raw_hosts[@]}"; do
        h="$(printf '%s' "${h}" | tr -d '[:space:]')"
        [ -n "${h}" ] && HOSTS+=("${h}")
    done
fi
if [ -n "${HOSTS_FILE}" ]; then
    if [ ! -r "${HOSTS_FILE}" ]; then
        echo "ERROR: hosts file not readable: ${HOSTS_FILE}" >&2
        exit 66
    fi
    while IFS= read -r line || [ -n "${line}" ]; do
        line="${line%%#*}"
        line="$(printf '%s' "${line}" | tr -d '[:space:]')"
        [ -n "${line}" ] && HOSTS+=("${line}")
    done < "${HOSTS_FILE}"
fi

if [ "${#HOSTS[@]}" -eq 0 ]; then
    echo "ERROR: provide at least one target via --hosts or --hosts-file." >&2
    usage >&2
    exit 64
fi

if [ -n "${NTRIP_ENV_FILE}" ] && [ ! -r "${NTRIP_ENV_FILE}" ]; then
    echo "ERROR: --ntrip-env file not readable: ${NTRIP_ENV_FILE}" >&2
    exit 66
fi
if [ -n "${AMAP_JSON_FILE}" ] && [ ! -r "${AMAP_JSON_FILE}" ]; then
    echo "ERROR: --amap-json file not readable: ${AMAP_JSON_FILE}" >&2
    exit 66
fi

ssh_target() {
    local entry="$1"
    if [[ "${entry}" == *@* ]]; then
        printf '%s' "${entry}"
    else
        printf '%s@%s' "${SSH_USER}" "${entry}"
    fi
}

ssh_run() {
    local target="$1"
    shift
    local -a opts=(
        -o BatchMode=yes
        -o "ConnectTimeout=${SSH_CONNECT_TIMEOUT}"
        -o StrictHostKeyChecking=accept-new
    )
    if [ -n "${SSH_IDENTITY}" ]; then
        opts+=(-i "${SSH_IDENTITY}")
    fi
    ssh "${opts[@]}" "${target}" "$@"
}

audit_one() {
    local entry="$1"
    local target
    target="$(ssh_target "${entry}")"
    local out
    if ! out="$(ssh_run "${target}" 'bash -s' <<'REMOTE'
set -u
s_act() { systemctl is-active "$1" 2>/dev/null || echo inactive; }
vid_env=$([ -f /etc/lingtu/video.env ] && echo ok || echo MISSING)
no_gw=$([ -f /etc/NetworkManager/dnsmasq-shared.d/doso-no-gateway.conf ] && echo ok || echo MISSING)
amap=$([ -f /etc/lingtu/amap.json ] && echo ok || echo MISSING)
ntrip=$(grep -q '^LINGTU_NTRIP_HOST=.\+' /etc/lingtu/stack.env 2>/dev/null && echo ok || echo MISSING)
x264=$(pkg-config --exists x264 2>/dev/null && echo ok || echo MISSING)
fsck_pass=$(awk '$1=="PARTLABEL=userdata"{print $6}' /etc/fstab 2>/dev/null | head -n1)
[ -z "${fsck_pass}" ] && fsck_pass="-"
lidar_if=$(grep -m1 '^LINGTU_LIVOX_NET_IFACE=' /run/lingtu/session.env 2>/dev/null | cut -d= -f2 | tr -d '"' || true)
lidar_link="n/a"
if [ -n "${lidar_if}" ] && [ -r "/sys/class/net/${lidar_if}/carrier" ]; then
    c=$(cat "/sys/class/net/${lidar_if}/carrier" 2>/dev/null || echo 0)
    lidar_link=$([ "${c}" = "1" ] && echo UP || echo NO_CARRIER)
fi
gnss_state=$(sed -n 's/.*"last_error":"\([^"]*\)".*/\1/p' /dev/shm/lingtu/gnss_status.json 2>/dev/null | head -n1)
[ -z "${gnss_state}" ] && gnss_state="ready"
[ ! -f /dev/shm/lingtu/gnss_status.json ] && gnss_state="missing"
failed=$(systemctl list-units --failed --no-legend --no-pager 2>/dev/null | wc -l | tr -d ' ')
printf '%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s\n' \
  "$(hostname)" \
  "$(s_act lt-nav.service)/$(s_act lt-host.service)/$(s_act lt-gnss.service)/$(s_act lt-video.service)" \
  "${vid_env}" "${no_gw}" "${x264}" "${amap}" "${ntrip}" "${lidar_link}" "${gnss_state}" "${fsck_pass}" "${failed}" \
  "$(s_act doso-brainstem.service)" "$(s_act lt-camera.service)" "$(s_act lt-lidar.service)"
REMOTE
    )"; then
        printf '%-18s UNREACHABLE\n' "${entry}"
        return 1
    fi
    IFS='|' read -r hname svcs vid_env no_gw x264 amap ntrip lidar_link gnss_state fsck_pass failed brainstem cam lidar <<< "${out}"
    printf '%-16s %-10s nav/host/gnss/vid=%-31s video.env=%-7s no-gw=%-7s x264=%-7s amap=%-7s ntrip=%-7s lidar=%-10s gnss=%-7s fsck=%s failed=%s\n' \
        "${entry}" "${hname}" "${svcs}" "${vid_env}" "${no_gw}" "${x264}" "${amap}" "${ntrip}" "${lidar_link}" "${gnss_state}" "${fsck_pass}" "${failed}"
}

provision_one() {
    local entry="$1"
    local target
    target="$(ssh_target "${entry}")"
    echo "=== Provisioning ${entry} (${target}) ==="

    # 1. Core idempotent host defaults: video.env + hotspot no-gateway + optional deps/fsck.
    ssh_run "${target}" \
        "INSTALL_DEPS=${INSTALL_DEPS} FIX_USERDATA_FSCK=${FIX_USERDATA_FSCK} bash -s" <<'REMOTE'
set -euo pipefail

mkdir -p /etc/lingtu
if getent group lingtu >/dev/null 2>&1; then
    chgrp lingtu /etc/lingtu || true
fi
chmod 0755 /etc/lingtu

if [ ! -f /etc/lingtu/video.env ]; then
    cat > /etc/lingtu/video.env <<'EOF'
# Enable pure-Rust WebRTC camera preview (x264 / HW encoder + str0m WHEP) on boot.
LINGTU_VIDEO_ENCODER=auto
EOF
    getent group lingtu >/dev/null 2>&1 && chgrp lingtu /etc/lingtu/video.env || true
    chmod 0644 /etc/lingtu/video.env
    echo "  + created /etc/lingtu/video.env"
else
    echo "  = kept existing /etc/lingtu/video.env"
fi

if [ -d /etc/NetworkManager ]; then
    mkdir -p /etc/NetworkManager/dnsmasq-shared.d
    cat > /etc/NetworkManager/dnsmasq-shared.d/doso-no-gateway.conf <<'EOF'
# Do not advertise the robot hotspot as default internet gateway/DNS so phones
# keep cellular or Wi-Fi internet while connected to the robot hotspot.
dhcp-option=3
dhcp-option=6
EOF
    chmod 0644 /etc/NetworkManager/dnsmasq-shared.d/doso-no-gateway.conf
    echo "  + synced /etc/NetworkManager/dnsmasq-shared.d/doso-no-gateway.conf"
fi

if [ "${INSTALL_DEPS}" = "1" ]; then
    if pkg-config --exists x264 2>/dev/null; then
        echo "  = libx264-dev already installed"
    else
        echo "  + installing libx264-dev..."
        DEBIAN_FRONTEND=noninteractive apt-get update -qq
        DEBIAN_FRONTEND=noninteractive apt-get install -y -qq libx264-dev
    fi
fi

if [ "${FIX_USERDATA_FSCK}" = "1" ] && grep -q '^PARTLABEL=userdata[[:space:]]' /etc/fstab; then
    cur_pass=$(awk '$1=="PARTLABEL=userdata"{print $6}' /etc/fstab | head -n1)
    if [ "${cur_pass}" = "0" ]; then
        [ -f /etc/fstab.bak.lingtu ] || cp -p /etc/fstab /etc/fstab.bak.lingtu
        awk '$1=="PARTLABEL=userdata" && $6=="0" {$6="2"} {print}' /etc/fstab > /etc/fstab.lingtu.tmp
        mv /etc/fstab.lingtu.tmp /etc/fstab
        echo "  + updated /etc/fstab PARTLABEL=userdata fsck pass 0 -> 2 (backup: /etc/fstab.bak.lingtu)"
    else
        echo "  = /etc/fstab PARTLABEL=userdata fsck pass already ${cur_pass}"
    fi
fi

# Start lt-video if camera is running and video is stopped (never touch doso-brainstem).
if systemctl is-active --quiet lt-camera.service 2>/dev/null \
    && ! systemctl is-active --quiet lt-video.service 2>/dev/null; then
    systemctl start lt-video.service && echo "  + started lt-video.service"
fi
REMOTE

    # 2. Optional canonical udev rules.
    if [ "${INSTALL_UDEV}" = "1" ]; then
        ssh_run "${target}" 'tr -d "\r" > /etc/udev/rules.d/99-doso-hardware.rules && chmod 0644 /etc/udev/rules.d/99-doso-hardware.rules && udevadm control --reload-rules && udevadm trigger --subsystem-match=tty --subsystem-match=usb' \
            < "${THUNDER_DIR}/99-doso-hardware.rules"
        echo "  + installed /etc/udev/rules.d/99-doso-hardware.rules"
    fi

    # 3. Optional NTRIP credentials merge into /etc/lingtu/stack.env (preserves existing keys).
    # Credentials travel strictly over SSH stdin; only the non-secret merge snippet is base64-passed.
    if [ -n "${NTRIP_ENV_FILE}" ]; then
        local merge_py_b64
        merge_py_b64="$(base64 <<'PY' | tr -d '\r\n'
import pathlib, sys
dst = pathlib.Path("/etc/lingtu/stack.env")
lines = dst.read_text(encoding="utf-8").splitlines() if dst.exists() else []
updates = {}
for raw in sys.stdin.read().splitlines():
    s = raw.strip()
    if not s or s.startswith("#") or "=" not in s:
        continue
    k, v = s.split("=", 1)
    updates[k.strip()] = v.strip()
out, seen = [], set()
for line in lines:
    st = line.strip()
    if st and not st.startswith("#") and "=" in st:
        k = st.split("=", 1)[0].strip()
        if k in updates:
            out.append(f"{k}={updates[k]}")
            seen.add(k)
            continue
    out.append(line)
for k, v in updates.items():
    if k not in seen:
        out.append(f"{k}={v}")
dst.write_text("\n".join(out) + "\n", encoding="utf-8")
PY
)"
        ssh_run "${target}" "set -euo pipefail; mkdir -p /etc/lingtu; touch /etc/lingtu/stack.env; cp -f /etc/lingtu/stack.env /etc/lingtu/stack.env.bak.fleet; python3 -c 'import base64; exec(base64.b64decode(\"${merge_py_b64}\"))'; chgrp lingtu /etc/lingtu/stack.env 2>/dev/null || true; chmod 0640 /etc/lingtu/stack.env; if systemctl list-unit-files lt-gnss.service >/dev/null 2>&1; then systemctl restart lt-gnss.service; fi" \
            < "${NTRIP_ENV_FILE}"
        echo "  + merged NTRIP env into /etc/lingtu/stack.env (0640) & restarted lt-gnss.service"
    fi

    # 4. Optional Amap key JSON install + live verify.
    if [ -n "${AMAP_JSON_FILE}" ]; then
        ssh_run "${target}" 'set -euo pipefail; mkdir -p /etc/lingtu; tr -d "\r" > /etc/lingtu/amap.json; chown lingtu:lingtu /etc/lingtu/amap.json 2>/dev/null || true; chmod 0600 /etc/lingtu/amap.json; if curl -sf http://127.0.0.1:5050/api/v1/geography/location >/dev/null 2>&1; then echo -n "  + amap verify: "; curl -sS -X POST http://127.0.0.1:5050/api/v1/geography/verify -H "Content-Type: application/json" -d "{}"; echo; fi' \
            < "${AMAP_JSON_FILE}"
    fi
}

failures=0
for entry in "${HOSTS[@]}"; do
    if [ "${APPLY}" = "1" ]; then
        if ! provision_one "${entry}"; then
            failures=$((failures + 1))
            continue
        fi
    fi
    if ! audit_one "${entry}"; then
        failures=$((failures + 1))
    fi
done

if [ "${failures}" -gt 0 ]; then
    echo "Fleet run completed with ${failures} failed host(s)." >&2
    exit 1
fi
echo "Fleet run completed cleanly (${#HOSTS[@]} host(s))."
