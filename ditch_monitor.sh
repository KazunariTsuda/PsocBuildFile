#!/bin/bash
#
# 側溝モニタを systemd に登録して動かし、停止時に CSV を Harvest Files へ送る。
#
#   sudo ./ditch_monitor.sh install
#   sudo ./ditch_monitor.sh uninstall
#
# can0 が UP になるまで待ってから、同じディレクトリの ditch_monitor.py を動かす。
# 電源断では停止処理が走らないため、次回起動で未送信の CSV を送る。
# 停止できたときも、その回の CSV を送る。
# 送信先は gaas-1.0/{environment}/tmp/{robot_id}/{filename}.gz
#
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
MONITOR="${SCRIPT_DIR}/ditch_monitor.py"
LOG_DIR="${DITCH_LOG_DIR:-${SCRIPT_DIR}/log}"
CHANNEL="${DITCH_CAN_CHANNEL:-can0}"
BITRATE="${DITCH_CAN_BITRATE:-500000}"
PYTHON="${DITCH_PYTHON:-python3}"
UNIT_NAME="gaas-ditch-monitor.service"
UNIT_PATH="${DITCH_UNIT_PATH:-/etc/systemd/system/${UNIT_NAME}}"
ENV_FILE="${DITCH_ENV_FILE:-/opt/gaas-robot/.env}"
HARVEST_BASE_URL="http://harvest-files.soracom.io"
HARVEST_PATH_PREFIX="gaas-1.0"
HARVEST_BUCKET="tmp"
BEAM_TOKEN_ENDPOINT="http://beam.soracom.io:18080/api/soracom/v1/token"
UPLOAD_TIMEOUT_SECONDS=180

child=0
stop_requested=0
ENVIRONMENT=""
ROBOT_ID=""

log() {
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] $1" >&2
}

error() {
    log "ERROR: $1"
}

usage() {
    echo "Usage: $0 install|uninstall|run" >&2
}

get_sim_tag() {
    local key=$1
    curl -sf "http://metadata.soracom.io/v1/subscriber.tags.${key}" 2>/dev/null || true
}

get_userdata_value() {
    local key=$1
    local userdata
    userdata=$(curl -sf "http://metadata.soracom.io/v1/userdata" 2>/dev/null) || true
    echo "${userdata}" | sed -n "s/.*\"${key}\"[[:space:]]*:[[:space:]]*\"\\([^\"]*\\)\".*/\\1/p"
}

get_flag() {
    local key=$1
    local value
    value=$(get_sim_tag "${key}")
    if [ -n "${value}" ]; then
        echo "${value}"
        return
    fi
    get_userdata_value "${key}"
}

get_env_value() {
    local key=$1
    [ -f "${ENV_FILE}" ] || return 0
    sed -n "s/^${key}=//p" "${ENV_FILE}" | tail -1
}

get_jwt_claim() {
    local token=$1
    local claim=$2
    local payload pad
    payload=$(echo "${token}" | cut -d. -f2 | tr '_-' '/+')
    pad=$(((4 - ${#payload} % 4) % 4))
    while [ "${pad}" -gt 0 ]; do payload="${payload}="; pad=$((pad - 1)); done
    echo "${payload}" | base64 -d 2>/dev/null \
        | sed -n "s/.*\"${claim}\"[[:space:]]*:[[:space:]]*\"\\([^\"]*\\)\".*/\\1/p"
}

resolve_environment() {
    ENVIRONMENT=$(get_flag "environment")
    if [ -z "${ENVIRONMENT}" ]; then
        ENVIRONMENT=$(get_env_value "ENVIRONMENT")
    fi
    if [ -z "${ENVIRONMENT}" ]; then
        error "Could not determine environment"
        return 1
    fi
}

resolve_identity() {
    local token imsi
    ROBOT_ID=""
    token=$(curl -sf -X POST "${BEAM_TOKEN_ENDPOINT}" 2>/dev/null \
        | sed -n 's/.*"token"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p') || true
    if [ -n "${token}" ]; then
        ROBOT_ID=$(get_jwt_claim "${token}" "sub")
    fi
    if [ -n "${ROBOT_ID}" ]; then
        return 0
    fi
    imsi=$(curl -sf "http://metadata.soracom.io/v1/subscriber.imsi" 2>/dev/null) || true
    if [ -z "${imsi}" ]; then
        error "Failed to resolve robot identity"
        return 1
    fi
    ROBOT_ID="imsi-${imsi}"
    log "Warning: using fallback robot id ${ROBOT_ID}"
}

upload_file() {
    local file_path=$1
    local filename remote_path tmp_gz http_code

    filename="$(basename "${file_path}").gz"
    remote_path="${HARVEST_PATH_PREFIX}/${ENVIRONMENT}/${HARVEST_BUCKET}/${ROBOT_ID}/${filename}"
    tmp_gz=$(mktemp /tmp/ditch-log-upload.XXXXXX)
    gzip -c "${file_path}" > "${tmp_gz}"
    log "Uploading: ${file_path} -> /${remote_path}"

    http_code=$(curl -s -o /dev/null -w "%{http_code}" -X PUT \
        --max-time "${UPLOAD_TIMEOUT_SECONDS}" \
        -H "Content-Type: application/gzip" \
        --data-binary @"${tmp_gz}" \
        "${HARVEST_BASE_URL}/${remote_path}") || http_code="000"
    rm -f "${tmp_gz}"

    if [ "${http_code}" -ge 200 ] && [ "${http_code}" -lt 300 ]; then
        log "  OK (${http_code})"
        log "download: ./download_robot_logs.sh /${remote_path}"
        return 0
    fi
    error "  FAILED (${http_code})"
    return 1
}

csv_since() {
    local since=$1
    local newest="" newest_mtime=0 f mtime
    shopt -s nullglob
    for f in "${LOG_DIR}"/*.csv; do
        mtime=$(stat -c %Y "${f}" 2>/dev/null || stat -f %m "${f}")
        if [ "${mtime}" -ge "${since}" ] && [ "${mtime}" -ge "${newest_mtime}" ]; then
            newest=${f}
            newest_mtime=${mtime}
        fi
    done
    printf '%s\n' "${newest}"
}

list_pending_csvs() {
    local f
    shopt -s nullglob
    for f in "${LOG_DIR}"/*.csv; do
        if [ -s "${f}" ] && [ ! -f "${f}.uploaded" ]; then
            printf '%s\n' "${f}"
        fi
    done
}

mark_uploaded() {
    : > "${1}.uploaded"
}

upload_csv() {
    local csv=$1
    if [ ! -s "${csv}" ]; then
        return 0
    fi
    if ! resolve_environment || ! resolve_identity; then
        error "CSV kept at ${csv}"
        return 1
    fi
    if upload_file "${csv}"; then
        mark_uploaded "${csv}"
        return 0
    fi
    error "CSV kept at ${csv}"
    return 1
}

upload_pending_csvs() {
    local csv
    while IFS= read -r csv; do
        [ -n "${csv}" ] || continue
        upload_csv "${csv}" || true
    done < <(list_pending_csvs)
}

upload_stopped_csv() {
    local since=$1
    local csv
    csv=$(csv_since "${since}")
    if [ -z "${csv}" ] || [ ! -s "${csv}" ]; then
        log "No ditch csv to upload"
        return 0
    fi
    upload_csv "${csv}" || true
}

can_is_up() {
    ip link show "${CHANNEL}" 2>/dev/null | grep -q "state UP"
}

wait_for_can() {
    local announced=0
    while [ "${stop_requested}" -eq 0 ]; do
        if can_is_up; then
            return 0
        fi
        if [ "${announced}" -eq 0 ]; then
            log "Waiting until ${CHANNEL} is UP"
            announced=1
        fi
        sleep 2
    done
    return 1
}

on_stop() {
    stop_requested=1
    if [ "${child}" -ne 0 ]; then
        kill -TERM "${child}" 2>/dev/null || true
        wait "${child}" 2>/dev/null || true
        child=0
    fi
}

run_monitor() {
    local started status
    mkdir -p "${LOG_DIR}"
    export PYTHONUNBUFFERED=1
    trap on_stop TERM INT
    upload_pending_csvs || true
    if ! wait_for_can; then
        exit 0
    fi
    started=$(date +%s)
    log "Starting ${MONITOR}"
    "${PYTHON}" "${MONITOR}" --channel "${CHANNEL}" --bitrate "${BITRATE}" --out "${LOG_DIR}" --quiet &
    child=$!
    set +e
    wait "${child}"
    status=$?
    set -e
    child=0
    upload_stopped_csv "${started}" || true
    if [ "${stop_requested}" -eq 1 ]; then
        exit 0
    fi
    exit "${status}"
}

install_unit() {
    if ! touch "${UNIT_PATH}" 2>/dev/null; then
        error "Cannot write ${UNIT_PATH}"
        exit 1
    fi
    cat > "${UNIT_PATH}" <<EOF
[Unit]
Description=Ditch monitor
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
WorkingDirectory=${SCRIPT_DIR}
ExecStart=/bin/bash ${SCRIPT_DIR}/ditch_monitor.sh run
# 停止処理が CSV を送れるよう、送信上限より長く待つ
TimeoutStopSec=210
Restart=on-failure
RestartSec=5
StandardOutput=journal
StandardError=journal
SyslogIdentifier=ditch-monitor

[Install]
WantedBy=multi-user.target
EOF
    systemctl daemon-reload
    systemctl enable --now "${UNIT_NAME}"
    log "Installed and started ${UNIT_NAME}"
}

uninstall_unit() {
    systemctl disable --now "${UNIT_NAME}" 2>/dev/null || true
    rm -f "${UNIT_PATH}"
    systemctl daemon-reload
    log "Removed ${UNIT_NAME}"
}

main() {
    case "${1:-}" in
        install) install_unit ;;
        uninstall) uninstall_unit ;;
        run) run_monitor ;;
        *)
            usage
            exit 1
            ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
