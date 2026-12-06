#!/bin/bash
# tests/run.sh <build dir> <cases file> [<directory of other plugins> ...] - the stages of this plugin
# over recordings, with decap-run of tvh-decap (DECAP_RUN names it, else the one installed with
# tvh-decap). A line of the cases file:
#   eti <capture>                          the ETI frames of the DAB block (iq2eti) as before
#   ref-air <capture> <its arguments> -- <input> <stage> [<address>] ...
#                                          the output of a chain, byte for byte as before
#   plays <capture> <bytes> -- <input> <stage> [<address>] ...
#                                          the chain gives a TS of that size or more, its
#                                          continuity counters without a gap
#   locked <capture> <stage> -- <input> <stage> [<address>] ...
#                                          at the end of the chain that stage says it follows
#                                          a signal, with a signal to noise ratio
#   found <capture> <stage> <address> <input>   the probe must find the stage at an address that
#                                          begins like this (- for the single stream)
#   count <capture> <stage> <n> <input>    exactly n finds of the stage
#   absent <capture> <stage> <input>       none
# <input> says what the capture is, with the options of decap-run (--iq=<rate>:<Hz>, --via-ts).
# "As before": ref-air, built with a libdvbdab that had these receivers (make DVBDAB_REF=<prefix>).
# Captures and the addresses in them stay outside the project.
B=$1; CASES=$2; shift 2
RUN=${DECAP_RUN:-$(pkg-config --variable=prefix tvh-decap)/bin/decap-run}
P="--plugins $B"; for d in "$@"; do P="$P --plugins $d"; done
T=$(mktemp -d); rc=0; n=0
# the options at the start of a chain: into $in, the rest stays in $chain
input_of() { in=; while [ "${chain#--}" != "$chain" ]; do in="$in ${chain%% *}"; chain=${chain#* }; done; }
# continuity errors of a TS file
cc_errors() { python3 - "$1" <<'PY'
import sys
d = open(sys.argv[1], "rb").read(); cc = {}; err = 0
for i in range(0, len(d) - 187, 188):
    if d[i] != 0x47: err += 1; continue
    pid = ((d[i+1] & 0x1f) << 8) | d[i+2]
    if pid == 0x1fff or not d[i+3] & 0x10: continue
    c = d[i+3] & 15
    if pid in cc and c != (cc[pid] + 1) & 15: err += 1
    cc[pid] = c
print(err)
PY
}
while read -r ref cap rest; do
  case "$ref" in ''|'#'*) continue;; esac
  n=$((n + 1)); name=$(basename "$cap")
  case "$ref" in
  eti)
    $B/iq2eti "$cap" $T/new.eti > /dev/null 2>&1 || rc=1
    $B/ref-air "$cap" eti > $T/ref.eti || rc=1
    if cmp -s $T/new.eti $T/ref.eti && [ -s $T/new.eti ]; then echo "same  $name: $(($(stat -c %s $T/new.eti) / 6144)) ETI frames"
    else echo "DIFF  $name: ETI of the plugin $(stat -c %s $T/new.eti) bytes, before $(stat -c %s $T/ref.eti)"; rc=1; fi;;
  absent)
    set -- $rest; stage=$1; shift
    if $RUN $P "$@" --probe "$cap" 2>/dev/null | grep -q "^ *$stage "; then echo "FOUND $name: a find of $stage, there should be none"; rc=1
    else echo "none  $name: no find of $stage"; fi;;
  count)
    set -- $rest; stage=$1; want=$2; shift 2
    k=$($RUN $P "$@" --probe "$cap" 2>/dev/null | grep -c "^ *$stage ")
    if [ "$k" = "$want" ]; then echo "count $name: $k of $stage"
    else echo "COUNT $name: $k finds of $stage, there should be $want"; rc=1; fi;;
  found)
    set -- $rest; stage=$1; at=$2; shift 2; [ "$at" = - ] && at="(single stream)"
    if $RUN $P "$@" --probe "$cap" 2>/dev/null | grep -qF -- "$stage $at"; then echo "found $name: $stage $at"
    else echo "MISSING $name: no find of $stage $at"; rc=1; fi;;
  locked)
    stage=${rest%% -- *}; chain=${rest#* -- }; input_of
    line=$($RUN $P $in "$cap" $chain 2>&1 >/dev/null | grep "^signal $stage: ")
    case "$line" in *": locked, SNR "*) echo "lock  $name:$in $chain: ${line#signal }";;
    *) echo "NOLOCK $name:$in $chain: ${line:-nothing told}"; rc=1;; esac;;
  plays)
    want=${rest%% -- *}; chain=${rest#* -- }; input_of
    $RUN $P $in "$cap" $chain > $T/new.ts 2>/dev/null || rc=1
    size=$(stat -c %s $T/new.ts); err=$(cc_errors $T/new.ts)
    if [ "$size" -ge "$want" ] && [ "$err" = 0 ]; then echo "plays $name:$in $chain ($size bytes)"
    else echo "BAD   $name:$in $chain: $size bytes (at least $want), $err continuity errors"; rc=1; fi;;
  *)
    args=${rest%% -- *}; chain=${rest#* -- }; input_of
    $RUN $P $in "$cap" $chain > $T/new.ts 2>/dev/null || rc=1
    $B/$ref "$cap" $args > $T/ref.ts 2>/dev/null || rc=1
    if cmp -s $T/new.ts $T/ref.ts && [ -s $T/new.ts ]; then echo "same  $name:$in $chain ($(stat -c %s $T/new.ts) bytes)"
    else echo "DIFF  $name:$in $chain: stages $(stat -c %s $T/new.ts), before $(stat -c %s $T/ref.ts)"; rc=1; fi;;
  esac
done < "$CASES"
rm -rf $T; echo "$n cases, $([ $rc = 0 ] && echo all as expected || echo DIFFERENCES)"; exit $rc
