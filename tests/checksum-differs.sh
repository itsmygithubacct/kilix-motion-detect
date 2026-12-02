#!/bin/sh
# Run a deliberately perturbed workload and require that its trailing
# checksum= line differs from the committed baseline.
#
# A checksum that a known decision change leaves untouched cannot guard the
# measured tables, so this is the positive control for tests/checksum.sh.

set -eu

expected_file=$1
shift

output=$("$@")
checksum=${output##*checksum=}
read -r expected < "$expected_file"
if [ -z "$checksum" ] || [ "$checksum" = "$expected" ]; then
    printf 'perturbed checksum %s still matches %s\n' \
        "$checksum" "$expected_file" >&2
    exit 1
fi
printf 'perturbed checksum %s differs from %s\n' "$checksum" "$expected_file"
