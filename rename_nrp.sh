#!/usr/bin/env bash
# Ganti placeholder eas_NRP -> eas_<NRP kamu>. Jalankan SEKALI dari dalam folder package.
#   ./rename_nrp.sh 5022221234
set -e
NRP="$1"
[ -z "$NRP" ] && { echo "Pakai: ./rename_nrp.sh <NRP>"; exit 1; }
grep -rl "eas_NRP" --exclude=rename_nrp.sh . | xargs sed -i "s/eas_NRP/eas_${NRP}/g"
cd .. && mv eas_NRP "eas_${NRP}"
echo "Selesai. Package sekarang: eas_${NRP} (cd ../eas_${NRP})"
