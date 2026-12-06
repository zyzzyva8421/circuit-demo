#!/usr/bin/env bash
# run_regression_tiered.sh - Tiered layout regression test runner
#
# Tests netlists at multiple scale tiers to catch regressions that only
# appear at scale (e.g. O(n²) algorithms, stack overflow, memory).
#
# Usage:
#   ./run_regression_tiered.sh tiny|small|medium|large|xlarge|all [compare_baseline]
#   Examples:
#     ./run_regression_tiered.sh small         # test small only
#     ./run_regression_tiered.sh all baseline    # capture baselines for all tiers
#     ./run_regression_tiered.sh all compare     # compare against baselines
#
# Baselines are stored in:
#   regression_baseline/{tier}/  e.g. regression_baseline/small/

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

BUILD_DIR="${BUILD_DIR:-./build}"
BASELINE_DIR="${BASELINE_DIR:-./regression/baseline}"
TIMEOUT_SEC="${TIMEOUT_SEC:-60}"
MODE="${2:-compare}"
CONFIG_FILE="${REGRESSION_TIERED_CONFIG:-./regression/regression_tiered.conf}"
REPORT_DIR="${REGRESSION_REPORT_DIR:-./regression/reports}"
TREND_CSV="${REGRESSION_TREND_CSV:-${REPORT_DIR}/trend_history.csv}"
LATEST_REPORT_MD="${REGRESSION_LATEST_REPORT_MD:-${REPORT_DIR}/latest_tiered_report.md}"
RUN_ID="${REGRESSION_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
RUN_TS="$(date -Is)"

OPENROAD_NETLIST_ROOT="${OPENROAD_NETLIST_ROOT:-/home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45}"
LOCAL_NETLIST_DIR="${ROOT_DIR}/testdata/netlists"

# TIER DEFINITIONS
declare -A TIER_NETLISTS

# Tiny: < 100 lines (circuit-demo built-in, very fast)
TIER_NETLISTS[tiny]="${LOCAL_NETLIST_DIR}/test_circuit.v ${LOCAL_NETLIST_DIR}/ge2.v ${LOCAL_NETLIST_DIR}/eqne.v ${LOCAL_NETLIST_DIR}/timescale.v"

# Small: 100 - 5000 lines
TIER_NETLISTS[small]="${LOCAL_NETLIST_DIR}/complex.v ${LOCAL_NETLIST_DIR}/deep_hierarchy.v ${LOCAL_NETLIST_DIR}/onehot16.v ${LOCAL_NETLIST_DIR}/aes_cipher_top.v"

# Medium: 5K - 100K lines (OpenROAD designs)
TIER_NETLISTS[medium]="\
${OPENROAD_NETLIST_ROOT}/gcd/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/dynamic_node/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/aes/base/1_2_yosys.v"

# Large: 100K - 1M lines
TIER_NETLISTS[large]="\
${OPENROAD_NETLIST_ROOT}/tinyRocket/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/bp_be/base/1_2_yosys.v"

# XLarge: > 1M lines (stress test)
TIER_NETLISTS[xlarge]="\
${OPENROAD_NETLIST_ROOT}/jpeg/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/swerv_wrapper/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/ariane136/base/1_2_yosys.v \
${OPENROAD_NETLIST_ROOT}/bp_quad/base/1_2_yosys.v"

# Colors
RED='\033[0;31m'; GRN='\033[0;32m'; YEL='\033[1;33m'; BLU='\033[0;34m'; NC='\033[0m'

RUN_ROWS_TMP="$(mktemp)"
cleanup_tmp() { rm -f "${RUN_ROWS_TMP}"; }
trap cleanup_tmp EXIT

load_config() {
    if [[ -f "${CONFIG_FILE}" ]]; then
        # shellcheck disable=SC1090
        source "${CONFIG_FILE}"
        echo "Loaded config: ${CONFIG_FILE}"
    fi
}

tier_timeout_sec() {
    local tier="$1"
    case "${tier}" in
        tiny)   echo "${TIER_TIMEOUT_TINY:-30}" ;;
        small)  echo "${TIER_TIMEOUT_SMALL:-60}" ;;
        medium) echo "${TIER_TIMEOUT_MEDIUM:-120}" ;;
        large)  echo "${TIER_TIMEOUT_LARGE:-240}" ;;
        xlarge) echo "${TIER_TIMEOUT_XLARGE:-300}" ;;
        *)      echo "${TIMEOUT_SEC}" ;;
    esac
}

tier_threshold_pct() {
    local tier="$1"
    case "${tier}" in
        tiny)   echo "${TIER_THRESHOLD_PCT_TINY:-5}" ;;
        small)  echo "${TIER_THRESHOLD_PCT_SMALL:-5}" ;;
        medium) echo "${TIER_THRESHOLD_PCT_MEDIUM:-7}" ;;
        large)  echo "${TIER_THRESHOLD_PCT_LARGE:-10}" ;;
        xlarge) echo "${TIER_THRESHOLD_PCT_XLARGE:-12}" ;;
        *)      echo "${REGRESSION_SOFT_THRESHOLD_PCT:-5}" ;;
    esac
}

tier_lenient() {
    local tier="$1"
    case "${tier}" in
        tiny)   echo "${TIER_LENIENT_TINY:-0}" ;;
        small)  echo "${TIER_LENIENT_SMALL:-0}" ;;
        medium) echo "${TIER_LENIENT_MEDIUM:-1}" ;;
        large)  echo "${TIER_LENIENT_LARGE:-1}" ;;
        xlarge) echo "${TIER_LENIENT_XLARGE:-1}" ;;
        *)      echo "0" ;;
    esac
}

append_row() {
    local tier="$1" netlist="$2" status="$3" rc="$4" duration_ms="$5" regress_count="$6" hard_fail_count="$7" threshold_pct="$8" timeout_s="$9"
    printf "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n" \
        "${RUN_ID}" "${RUN_TS}" "${tier}" "${netlist}" "${status}" "${rc}" "${duration_ms}" "${regress_count}" "${hard_fail_count}" "${threshold_pct}" "${timeout_s}" \
        >> "${RUN_ROWS_TMP}"
}

init_trend_csv() {
    mkdir -p "${REPORT_DIR}"
    if [[ ! -f "${TREND_CSV}" ]]; then
        echo "run_id,timestamp,tier,netlist,status,exit_code,duration_ms,regress_count,hard_fail_count,threshold_pct,timeout_sec" > "${TREND_CSV}"
    fi
}

publish_reports() {
    cat "${RUN_ROWS_TMP}" >> "${TREND_CSV}"

    local run_report_md="${REPORT_DIR}/tiered_report_${RUN_ID}.md"
    local prev_run_id
    prev_run_id="$(awk -F, -v runid="${RUN_ID}" 'NR>1 && $1!=runid {last=$1} END{print last}' "${TREND_CSV}")"

    {
        echo "# Tiered Regression Report"
        echo ""
        echo "- run_id: ${RUN_ID}"
        echo "- timestamp: ${RUN_TS}"
        echo "- mode: ${MODE}"
        echo "- config: ${CONFIG_FILE}"
        echo "- previous_run_id: ${prev_run_id:-N/A}"
        echo ""
        echo "## Current Run by Tier"
        echo ""
        echo "| tier | total | ok | fail | timeout | skip | avg_duration_ms | regress_markers | hard_fail_markers |"
        echo "|---|---:|---:|---:|---:|---:|---:|---:|---:|"
        awk -F, -v runid="${RUN_ID}" '
            $1==runid {
                t=$3; total[t]++;
                if($5=="OK") ok[t]++;
                if($5=="FAIL") fail[t]++;
                if($5=="TIMEOUT") tout[t]++;
                if($5=="SKIP") skip[t]++;
                dur[t]+=$7;
                reg[t]+=$8;
                hfail[t]+=$9;
            }
            END {
                for (t in total) {
                    avg=(total[t]>0)?dur[t]/total[t]:0;
                    printf("| %s | %d | %d | %d | %d | %d | %.1f | %d | %d |\n", t, total[t], ok[t], fail[t], tout[t], skip[t], avg, reg[t], hfail[t]);
                }
            }
        ' "${TREND_CSV}" | sort

        echo ""
        echo "## Current Run Details"
        echo ""
        echo "| tier | netlist | status | rc | duration_ms | threshold_pct | timeout_sec | regress | hard_fail |"
        echo "|---|---|---|---:|---:|---:|---:|---:|---:|"
        awk -F, -v runid="${RUN_ID}" '$1==runid {printf("| %s | %s | %s | %s | %s | %s | %s | %s | %s |\n", $3,$4,$5,$6,$7,$10,$11,$8,$9)}' "${TREND_CSV}"

        if [[ -n "${prev_run_id}" ]]; then
            echo ""
            echo "## Tier Trend vs Previous Run"
            echo ""
            echo "| tier | pass_rate_now | pass_rate_prev | delta_pp | avg_ms_now | avg_ms_prev | delta_ms |"
            echo "|---|---:|---:|---:|---:|---:|---:|"
            awk -F, -v now="${RUN_ID}" -v prev="${prev_run_id}" '
                ($1==now || $1==prev) {
                    k=$3"|"$1;
                    total[k]++;
                    if($5=="OK") ok[k]++;
                    dur[k]+=$7;
                    tiers[$3]=1;
                }
                END {
                    for (t in tiers) {
                        kn=t"|"now; kp=t"|"prev;
                        pn=(total[kn]>0)?(100.0*ok[kn]/total[kn]):0;
                        pp=(total[kp]>0)?(100.0*ok[kp]/total[kp]):0;
                        an=(total[kn]>0)?(dur[kn]/total[kn]):0;
                        ap=(total[kp]>0)?(dur[kp]/total[kp]):0;
                        printf("| %s | %.1f%% | %.1f%% | %+0.1f | %.1f | %.1f | %+0.1f |\n", t, pn, pp, pn-pp, an, ap, an-ap);
                    }
                }
            ' "${TREND_CSV}" | sort
        fi
    } > "${run_report_md}"

    cp "${run_report_md}" "${LATEST_REPORT_MD}"
    echo "Trend CSV: ${TREND_CSV}"
    echo "Run report: ${run_report_md}"
    echo "Latest report: ${LATEST_REPORT_MD}"
}

usage() {
    echo "Usage: $0 <tiny|small|medium|large|xlarge|all> [baseline|compare]"
    echo ""
    echo "Tiers:"
    echo "  tiny     - < 100 lines    (circuit-demo built-ins, ~seconds)"
    echo "  small    - 100-5K lines   (circuit-demo + small OpenROAD designs)"
    echo "  medium   - 5K-100K lines  (OpenROAD: gcd, aes, dynamic_node)"
    echo "  large    - 100K-1M lines  (OpenROAD: tinyRocket, bp_be, jpeg)"
    echo "  xlarge   - > 1M lines     (OpenROAD: swerv_wrapper, ariane136, bp_quad)"
    echo "  all      - all tiers"
    echo ""
    echo "Modes:"
    echo "  baseline - capture new snapshots"
    echo "  compare  - compare against existing baselines (default)"
    echo ""
    echo "Config:"
    echo "  ${CONFIG_FILE} (optional, sourced as shell variables)"
    echo "  Supports per-tier timeout/threshold vars (see regression_tiered.conf)"
    exit 1
}

run_one() {
    local tier="$1"
    local netlist="$2"
    local stem
    stem="$(snapshot_stem "${netlist}")"
    local snap="${BASELINE_DIR}/${tier}/${stem}.snap"
    local timeout_s
    timeout_s="$(tier_timeout_sec "${tier}")"
    local threshold_pct
    threshold_pct="$(tier_threshold_pct "${tier}")"
    if [[ ! -f "${netlist}" ]]; then
        echo -e "  ${YEL}[SKIP]${NC} ${netlist} (not found)"
        append_row "${tier}" "${netlist}" "SKIP" "0" "0" "0" "0" "${threshold_pct}" "${timeout_s}"
        return 0
    fi

    local extra_args=""
    if [[ "${MODE}" == "baseline" ]]; then
        mkdir -p "${BASELINE_DIR}/${tier}"
        extra_args="--snapshot ${snap}"
    elif [[ -f "${snap}" ]]; then
        extra_args="--compare ${snap}"
    fi
    local bin="${BUILD_DIR}/test_regression"

    echo -e "  Testing: ${netlist#$LOCAL_NETLIST_DIR/} (timeout=${timeout_s}s, threshold=${threshold_pct}%)"
    local rc=0
    local status="OK"
    local start_ms end_ms duration_ms out regress_count hard_fail_count
    start_ms="$(date +%s%3N)"

    out=$(REGRESSION_SOFT_THRESHOLD_PCT="${threshold_pct}" timeout "${timeout_s}" "${bin}" "${netlist}" ${extra_args} 2>&1) || rc=$?
    end_ms="$(date +%s%3N)"
    duration_ms=$((end_ms - start_ms))
    echo "${out}"

    regress_count=$(printf "%s\n" "${out}" | grep -c "\[REGRESS\]" || true)
    hard_fail_count=$(printf "%s\n" "${out}" | grep -c "\[FAIL\]" || true)

    if [[ ${rc} -eq 124 ]]; then
        status="TIMEOUT"
        echo -e "    ${RED}[TIMEOUT]${NC} exceeded ${timeout_s}s"
        append_row "${tier}" "${netlist}" "${status}" "${rc}" "${duration_ms}" "${regress_count}" "${hard_fail_count}" "${threshold_pct}" "${timeout_s}"
        return 1
    elif [[ ${rc} -ne 0 ]]; then
        status="FAIL"
        echo -e "    ${RED}[FAIL]${NC} exit code ${rc}"
        append_row "${tier}" "${netlist}" "${status}" "${rc}" "${duration_ms}" "${regress_count}" "${hard_fail_count}" "${threshold_pct}" "${timeout_s}"
        return 1
    else
        status="OK"
        echo -e "    ${GRN}[OK]${NC}"
        append_row "${tier}" "${netlist}" "${status}" "${rc}" "${duration_ms}" "${regress_count}" "${hard_fail_count}" "${threshold_pct}" "${timeout_s}"
        return 0
    fi
}

snapshot_stem() {
    local netlist="$1"
    local base
    base="$(basename "${netlist}" .v)"
    local hash
    hash="$(printf '%s' "${netlist}" | sha1sum 2>/dev/null | awk '{print substr($1,1,10)}')"
    if [[ -z "${hash}" ]]; then
        hash="$(printf '%s' "${netlist}" | cksum | awk '{print $1}')"
    fi
    echo "${base}_${hash}"
}

# ---------- Main ----------

if [[ $# -lt 1 ]]; then
    usage
fi

TIER="${1,,}"
if [[ "${TIER}" == "all" ]]; then
    TIERS=(tiny small medium large xlarge)
else
    if [[ -z "${TIER_NETLISTS[$TIER]:-}" ]]; then
        echo "Unknown tier: $TIER"
        usage
    fi
    TIERS=("$TIER")
fi

if [[ "${MODE}" != "baseline" && "${MODE}" != "compare" ]]; then
    usage
fi

load_config
init_trend_csv

echo ""
echo "=========================================================="
echo "  Tiered Regression Tests"
echo "  Mode: ${MODE}"
echo "  Tiers: ${TIERS[*]}"
echo "  BUILD_DIR: ${BUILD_DIR}"
echo "  BASELINE_DIR: ${BASELINE_DIR}"
echo "  CONFIG_FILE: ${CONFIG_FILE}"
echo "  RUN_ID: ${RUN_ID}"
echo "=========================================================="

TOTAL_PASS=0 TOTAL_FAIL=0 TOTAL_SKIP=0

for t in "${TIERS[@]}"; do
    echo -e "\n${BLU}=== Tier: ${t^^}${NC} ==="
    netlists="${TIER_NETLISTS[$t]}"
    tier_pass=0 tier_fail=0 tier_skip=0

    for nl in ${netlists}; do
        if run_one "${t}" "${nl}"; then
            ((tier_pass++)) || true
        else
            ((tier_fail++)) || true
        fi
    done

    echo -e "  ${t}: ${GRN}${tier_pass} ok${NC}, ${RED}${tier_fail} fail${NC}, ${YEL}${tier_skip} skip${NC}"
    ((TOTAL_PASS += tier_pass)) || true
    ((TOTAL_FAIL += tier_fail)) || true
    ((TOTAL_SKIP += tier_skip)) || true
done

echo ""
echo "=========================================================="
echo -e "  TOTAL: ${GRN}${TOTAL_PASS} ok${NC}   ${RED}${TOTAL_FAIL} fail${NC}   ${YEL}${TOTAL_SKIP} skip${NC}"
echo "=========================================================="

publish_reports

if [[ ${TOTAL_FAIL} -gt 0 ]]; then
    exit 1
fi
exit 0
