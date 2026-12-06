#!/bin/bash
# Make a settings variant of the repo's OpenVINS config for replay tests.
# usage: make_variant.sh <out_folder> [key=value ...]
#   e.g. make_variant.sh cfg_base verbosity=DEBUG
#        make_variant.sh cfg_C    verbosity=DEBUG fast_threshold=10
# Copies config/{estimator_config,kalibr_imucam_chain,kalibr_imu_chain}.yaml and replaces each
# "key: ..." line in estimator_config.yaml (the key must already exist there).
set -e
OUT=$1; shift
CONF=$(cd "$(dirname "$0")/../../config" && pwd)
mkdir -p "$OUT"; cp "$CONF"/estimator_config.yaml "$CONF"/kalibr_imucam_chain.yaml "$CONF"/kalibr_imu_chain.yaml "$OUT"/
for kv in "$@"; do k=${kv%%=*}; v=${kv#*=}
  grep -q "^$k:" "$OUT/estimator_config.yaml" || { echo "no '$k:' line in estimator_config.yaml" >&2; exit 1; }
  sed -i "s|^$k:.*|$k: $v|" "$OUT/estimator_config.yaml"; echo "$OUT: $k = $v"
done
