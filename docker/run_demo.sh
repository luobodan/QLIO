#!/bin/bash
# Headless QLIO demo on MCD ntu_day_02 (Livox Mid70 + VN100): play the bags into QLIO, then ATE against the ground truth.
#
# RUNS is a list of <setting>:<rQrs on|off>:
#   published  parameters of launch/mapping_mid70_MCD_ntu.launch, as released
#   fixed      the same with float_or_fixed:=false (fixed-range point quantizer, as in the other launch files)
#   unquant    the same with use_r:=false (no quantization, the 96 bits per measurement of Table II)
# Every run is compared with the same limit (ATE_MAX). The exit code covers only the "unquant" runs; STRICT=1 covers all.
set -u
source /catkin_ws/devel/setup.bash
HERE="$(cd "$(dirname "$0")" && pwd)"
BAGS="${QLIO_BAGS:-/data/ntu_day_02_mid70.bag /data/ntu_day_02_vn100.bag}"
GT="${QLIO_GT:-/data/pose_inW.csv}"
CONFIG="${QLIO_CONFIG:-$(rospack find fast_lio)/config/mcdviral_atv_livox.yaml}"
RATE="${RATE:-1.0}"
RUNS="${RUNS:-published:on fixed:on unquant:on unquant:off}"
ATE_MAX="${ATE_MAX:-0.48}"
STRICT="${STRICT:-0}"
OUT="${QLIO_OUT:-$(mktemp -d)}"
EXTRA_ARGS="${QLIO_ARGS:-}"
export ROS_MASTER_URI="http://localhost:${ROS_PORT:-11311}"

for b in $BAGS "$GT"; do
  [ -r "$b" ] || { echo "[demo] missing file $b (see docker/fetch_mcd_d02.sh)"; echo "[demo] RESULT: FAIL (no data)"; exit 1; }
done

echo "[demo] bags: $BAGS"
echo "[demo] config: $CONFIG  rate: ${RATE}x  runs: $RUNS  out: $OUT"
summary=()
status=0
for run in $RUNS; do
  setting="${run%%:*}"; mode="${run##*:}"
  case "$setting" in
    published) args="" ;;
    fixed)     args="float_or_fixed:=false" ;;
    unquant)   args="use_r:=false" ;;
    *) echo "[demo] unknown setting in RUNS: $run"; exit 2 ;;
  esac
  case "$mode" in on) res=true ;; off) res=false ;; *) echo "[demo] unknown mode in RUNS: $run"; exit 2 ;; esac
  label="${setting}_rqrs_${mode}"
  d="$OUT/$label"; mkdir -p "$d"
  # The node appends to these files.
  rm -f "$d"/fastlio_tum.txt "$d"/res_nums.txt "$d"/beside_after.txt
  echo "[demo] === $setting ${args:+($args)}, rQrs $mode ==="
  start=$(date +%s)
  # shellcheck disable=SC2086
  roslaunch -p "${ROS_PORT:-11311}" "$HERE/qlio_headless.launch" config:="$CONFIG" bags:="$BAGS" \
      rate:="$RATE" save_dir:="$d" use_resample:="$res" $args $EXTRA_ARGS > "$d/qlio.log" 2>&1
  echo "[demo] finished in $(( $(date +%s) - start )) s"
  if python3 -I "$HERE/ate.py" --gt "$GT" --est "$d/fastlio_tum.txt" --label "$label" --max "$ATE_MAX" \
      --res-nums "$d/res_nums.txt" | tee "$d/ate.txt"; [ "${PIPESTATUS[0]}" -eq 0 ]; then
    verdict="met"
  else
    verdict="NOT MET"
  fi
  ate="$(sed -n 's/.*ATE RMSE \([0-9.]*\) m, mean.*/\1/p' "$d/ate.txt")"
  if [ "$setting" = unquant ] || [ "$STRICT" = 1 ]; then
    counts="counts for the exit code"
    [ "$verdict" = met ] || status=1
  else
    counts="information"
  fi
  summary+=("$(printf '%-10s rQrs %-3s  ATE %10s m  (limit %s m)  %-7s  %s' "$setting" "$mode" "${ate:--}" "$ATE_MAX" "$verdict" "$counts")")
done

echo "[demo] === summary (paper, Table I, D02: Mid-rQrs 0.24 m, Mid 0.31 m) ==="
for s in "${summary[@]}"; do echo "[demo] $s"; done
if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
