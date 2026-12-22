#!/usr/bin/env bash
# Compile and run the GTSAM JavaCPP examples and full-API stress suite.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
CLASSES="$HERE/classes"
M2="$HOME/.m2/repository"
V="4.2.0-1.5.14"
CP="$M2/org/bytedeco/gtsam/$V/gtsam-$V.jar:$M2/org/bytedeco/gtsam/$V/gtsam-$V-linux-x86_64.jar:$M2/org/bytedeco/javacpp/1.5.14/javacpp-1.5.14.jar:$M2/org/bytedeco/javacpp/1.5.14/javacpp-1.5.14-linux-x86_64.jar"

mkdir -p "$CLASSES"
javac -cp "$CP" -d "$CLASSES" "$HERE"/java/*.java

echo "==> GtsamPoseGraphSlamDemo"
java -cp "$CP:$CLASSES" GtsamPoseGraphSlamDemo

echo
echo "==> GtsamStressTest"
java -cp "$CP:$CLASSES" GtsamStressTest
