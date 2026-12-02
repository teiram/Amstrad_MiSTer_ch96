#!/bin/sh
# PSRAM init / calibration-retry scenarios for ram_bridge (see FINDINGS.md §34, §35).
#   cold      both chips in SPI mode (power-up)
#   reload    both chips left in QPI mode by a previous core
#   mixed     chip 1 QPI, chip 2 SPI
#   miss1     cold, chip 1 ignores the first Enter-QPI -> 1 retry
#   miss2     cold, chip 2 ignores the first two Enter-QPI -> 2 retries
#   clear     cold, boot zero-fill of the RAM range (PSRAM_CLEAR build)
#   clear     boot zero-fill of the RAM range (PSRAM_CLEAR build)
# Each scenario must end "TB PASS".
cd "$(dirname "$0")/.."
run() {
    name=$1; shift
    if DEFS="$*" NAME=$name sh sim/tb_ram_bridge.sh > sim/vvp/$name.log 2>&1 && grep -q "TB PASS" sim/vvp/$name.log; then
        echo "PASS $name: $(grep '^start:' sim/vvp/$name.log)"
    else
        echo "FAIL $name"; grep -E "ERROR|FAIL|start:" sim/vvp/$name.log | head -8
        return 1
    fi
}
mkdir -p sim/vvp
fails=0
run cold                                                || fails=$((fails+1))
run reload -DC1_START_QPI=1 -DC2_START_QPI=1            || fails=$((fails+1))
run mixed  -DC1_START_QPI=1                             || fails=$((fails+1))
run miss1  -DC1_MISS_35=1                               || fails=$((fails+1))
run miss2  -DC2_MISS_35=2                               || fails=$((fails+1))
run clear  -DTB_CLR=1                                   || fails=$((fails+1))
[ $fails -eq 0 ] && echo "ALL SCENARIOS PASS" || { echo "$fails scenario(s) failed"; exit 1; }
