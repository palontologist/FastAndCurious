#!/bin/bash
# Build the JSAE submission from the organizers' sample tar (proven to
# build+run on the platform 2026-12-17, PASS 1/6) with ONLY our
# multi_purpose_mpc_ros package ported in and obstacle avoidance
# defaulted on. Everything else (launch chain, other packages,
# trajectory generator) stays byte-identical to the sample.
#
# Usage: ./build_sample_based_submission.sh [sample_tar] [output_tar]
set -euo pipefail

SAMPLE_TAR="${1:-aichallenge_submitsample.tar.gz}"
OUT_TAR="${2:-aichallenge_submit.tar.gz}"
SRC_PKG="test_integration/aichallenge_submit/multi_purpose_mpc_ros"

rm -rf /tmp/hybrid_build && mkdir -p /tmp/hybrid_build
tar -xzf "$SAMPLE_TAR" -C /tmp/hybrid_build

# Port our MPC package (controller gate features + configs) over the sample's.
rm -rf /tmp/hybrid_build/aichallenge_submit/multi_purpose_mpc_ros
cp -a "$SRC_PKG" /tmp/hybrid_build/aichallenge_submit/multi_purpose_mpc_ros
find /tmp/hybrid_build -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
find /tmp/hybrid_build -name '*.pyc' -delete 2>/dev/null || true

# Single deliberate deviation from the sample launch chain:
# obstacle avoidance ON by default for gate scenarios.
sed -i 's|<arg name="use_obstacle_avoidance" default="false"/>|<arg name="use_obstacle_avoidance" default="true"/>|' \
  /tmp/hybrid_build/aichallenge_submit/aichallenge_submit_launch/launch/control/mpc.launch.xml

tar -czf "$OUT_TAR" -C /tmp/hybrid_build aichallenge_submit
cp "$OUT_TAR" submission_gate6.tar.gz
sha256sum "$OUT_TAR"
echo "Built $OUT_TAR from $SAMPLE_TAR + $SRC_PKG"
