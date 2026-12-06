#!/bin/bash
# Quality + Performance Benchmark
# Usage:
#   ./benchmark_quality.sh [--record] [--compare] [--netlist file.v]
#
# --record   : save baseline metrics to benchmark_baseline/
# --compare  : compare current metrics against baseline
# (default)  : run benchmarks and print results

set -euo pipefail
cd "$(dirname "$0")/.."
ROOT_DIR="$PWD"

BUILD_DIR="./build"
BASELINE_DIR="./benchmarks/baseline"
mkdir -p "$BASELINE_DIR"

# Netlists: (label, path)
NETLISTS=(
    "test_circuit:${ROOT_DIR}/testdata/netlists/test_circuit.v"
    "complex:${ROOT_DIR}/testdata/netlists/complex.v"
    "deep_hierarchy:${ROOT_DIR}/testdata/netlists/deep_hierarchy.v"
    "1_2_yosys:${ROOT_DIR}/testdata/netlists/1_2_yosys.v"
)

# Optional large netlists (only if accessible)
if [ -f "/home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/aes/base/1_2_yosys.v" ]; then
    NETLISTS+=("openroad_aes:/home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/aes/base/1_2_yosys.v")
fi
if [ -f "/home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/bp_fe/base/1_2_yosys.v" ]; then
    NETLISTS+=("bp_fe:/home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/bp_fe/base/1_2_yosys.v")
fi

MODE="${1:-run}"  # run, record, compare

# Build first
echo "=== Building ==="
if [ -f "$BUILD_DIR/Makefile" ]; then
    make -C "$BUILD_DIR" -j8 test_metrics 2>/dev/null || true
fi

# Metrics extraction: run test_metrics and parse key values
run_metrics() {
    local netlist="$1"
    local label="$2"
    local runs="${3:-1}"  # number of runs to average over

    local runtime=() crossings=() length=() waypoints=() hv_ratio=() congestion=()
    local nodes="?" edges="?"

    local tmpfile
    tmpfile=$(mktemp /tmp/bench_XXXXX.out)

    for ((i=0; i<runs; i++)); do
        timeout 600 "$BUILD_DIR/test_metrics" "$netlist" > "$tmpfile" 2>&1 || true
        if [ ! -s "$tmpfile" ]; then
            echo "  TIMEOUT or FAIL on run $i" >&2
            continue
        fi

        # Extract values from temp file
        local rt=$(grep "Layout Runtime" "$tmpfile" | grep -oP '\d+' | head -1)
        local cr=$(grep "Edge-Edge Crossings" "$tmpfile" | grep -oP '\d+' | head -1)
        local le=$(grep "Total Edge Length" "$tmpfile" | grep -oP '[\d.]+' | head -1)
        local wp=$(grep "Avg Waypoints" "$tmpfile" | grep -oP '[\d.]+' | head -1)
        local hv=$(grep "H/V segment ratio" "$tmpfile" | grep -oP '[\d.]+% H' | grep -oP '[\d.]+')
        local co=$(grep "Congestion.*max" "$tmpfile" | grep -oP 'max=\K\d+')
        nodes=$(grep "Nodes:" "$tmpfile" | grep -oP '\d+' | head -1)
        edges=$(grep "Edges:" "$tmpfile" | grep -oP '\d+' | head -1)

        [ -n "$rt" ] && runtime+=("$rt") || true
        [ -n "$cr" ] && crossings+=("$cr") || true
        [ -n "$le" ] && length+=("$le") || true
        [ -n "$wp" ] && waypoints+=("$wp") || true
        [ -n "$hv" ] && hv_ratio+=("$hv") || true
        [ -n "$co" ] && congestion+=("$co") || true
    done

    # Average
    if [ ${#runtime[@]} -gt 0 ]; then
        local avg_rt=0 avg_cr=0 avg_le=0 avg_wp=0 avg_hv=0 avg_co=0
        for v in "${runtime[@]}"; do avg_rt=$((avg_rt + v)); done
        for v in "${crossings[@]}"; do avg_cr=$((avg_cr + v)); done
        for v in "${length[@]}"; do avg_le=$(python3 -c "print($avg_le+$v)"); done
        for v in "${waypoints[@]}"; do avg_wp=$(python3 -c "print($avg_wp+$v)"); done
        for v in "${hv_ratio[@]}"; do avg_hv=$(python3 -c "print($avg_hv+$v)"); done
        for v in "${congestion[@]}"; do avg_co=$((avg_co + v)); done
        local n=${#runtime[@]}
        avg_rt=$((avg_rt / n))
        avg_cr=$((avg_cr / n))
        avg_le=$(python3 -c "print('%.1f' % ($avg_le/$n))")
        avg_wp=$(python3 -c "print('%.2f' % ($avg_wp/$n))")
        avg_hv=$(python3 -c "print('%.1f' % ($avg_hv/$n))")
        avg_co=$((avg_co / n))

        echo "runtime_ms=$avg_rt crossings=${avg_cr:-N/A} length=$avg_le waypoints=$avg_wp hv_pct=$avg_hv congestion=$avg_co nodes=$nodes edges=$edges"
    else
        echo "ERROR: no successful runs"
    fi
    rm -f "$tmpfile"
}

record_baseline() {
    local label="$1" metrics="$2"
    local file="$BASELINE_DIR/${label}.baseline"
    echo "$metrics" > "$file"
    echo "  saved: $file"
}

compare_baseline() {
    local label="$1" metrics="$2"
    local file="$BASELINE_DIR/${label}.baseline"
    if [ ! -f "$file" ]; then
        echo "  NO BASELINE for $label"
        return 0
    fi
    local baseline=$(cat "$file")

    local pass=0 fail=0
    # Compare each field
    for field in runtime_ms crossings length waypoints hv_pct congestion; do
        local cur=$(echo "$metrics" | grep -oP "${field}=\K[^\s]+" || echo "?")
        local ref=$(echo "$baseline" | grep -oP "${field}=\K[^\s]+" || echo "?")
        if [ "$cur" = "?" ] || [ "$ref" = "?" ]; then continue; fi

        # Numeric comparison with tolerance
        local pct_diff=0
        if [ "$field" = "runtime_ms" ]; then
            # Runtime: allow 20% variation
            pct_diff=$(python3 -c "
c=$cur; r=$ref
if r==0: print(0)
else: print(abs((c-r)/r*100))
" 2>/dev/null || echo "0")
            if python3 -c "exit(0 if $pct_diff > 20 else 1)" 2>/dev/null; then
                echo "  [FAIL] $label $field: cur=$cur ref=$ref (${pct_diff}%)" >&2
                fail=$((fail+1))
            fi
        elif [ "$field" = "crossings" ]; then
            # Crossings: allow 5 absolute diff or 20% relative
            pct_diff=$(python3 -c "
c=$cur; r=$ref
if r==0: print(abs(c-r))
else: print(abs((c-r)/r*100))
")
            if python3 -c "exit(0 if abs($cur-$ref) <= 5 or ($ref>0 and abs(($cur-$ref)/$ref*100) < 20) else 1)" 2>/dev/null; then
                :
            else
                echo "  [FAIL] $label $field: cur=$cur ref=$ref (diff=${pct_diff})" >&2
                fail=$((fail+1))
            fi
        else
            # Other metrics: allow 15% variation
            pct_diff=$(python3 -c "
c=$cur; r=$ref
if r==0: print(0)
else: print(abs((c-r)/r*100))
" 2>/dev/null || echo "0")
            if python3 -c "exit(0 if $pct_diff > 15 else 1)" 2>/dev/null; then
                echo "  [FAIL] $label $field: cur=$cur ref=$ref (${pct_diff}%)" >&2
                fail=$((fail+1))
            fi
        fi
    done

    if [ $fail -eq 0 ]; then echo "  [PASS] $label"; else echo "  [FAIL] $label ($fail failures)"; fi
    return $fail
}

echo ""
echo "=== ELK Quality + Performance Benchmark ==="
echo "Mode: $MODE"
echo ""

# Run 3 iterations for statistical significance
RUNS=3
if [ "${MODE}" = "compare" ]; then RUNS=1; fi  # compare mode: faster, single run

for entry in "${NETLISTS[@]}"; do
    label="${entry%%:*}"
    path="${entry#*:}"

    if [ ! -f "$path" ]; then
        echo "  SKIP $label (file not found: $path)"
        continue
    fi

    echo "--- $label ($(wc -l < "$path") lines) ---"

    # For large netlists, reduce iterations to avoid timeout
    local_runs=$RUNS
    if [ "$label" = "bp_fe" ]; then local_runs=1; fi

    result=$(run_metrics "$path" "$label" $local_runs)
    echo "  $result"

    case "$MODE" in
        record)
            record_baseline "$label" "$result"
            ;;
        compare)
            compare_baseline "$label" "$result" || true
            ;;
    esac
done

echo ""
echo "=== Done ==="
