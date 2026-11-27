#!/bin/sh
set -eu
thermal=$1
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

reject() {
    if "$@" > "$tmp/log" 2>&1; then
        echo "Unexpected success: $*" >&2
        exit 1
    fi
}

printf '\000\001\011' > "$tmp/cells"
printf '\000\000\001' > "$tmp/expected"
printf '17 17.5 22\n' > "$tmp/temperatures"
for solver in naive generic factored; do
    "$thermal" --rooms 3 --solver "$solver" --observe-digits "$tmp/cells" "$tmp/heaters" > "$tmp/log"
    cmp "$tmp/heaters" "$tmp/expected"
    grep -qx 'decision=apply_command' "$tmp/log"
    for mode in fast baseline; do
        set -- --rooms 3 --solver "$solver" --observe
        if [ "$mode" = baseline ]; then set -- "$@" --baseline-text-io; fi
        "$thermal" "$@" < "$tmp/temperatures" > "$tmp/log"
        grep -qx 'heaters=0 0 0.3' "$tmp/log"
        printf '16 17 22\n' | "$thermal" "$@" > "$tmp/log"
        grep -qx 'decision=outside_physical_domain' "$tmp/log"
        printf '16 17 invalid\n' | reject "$thermal" "$@"
    done
done

"$thermal" --solver naive --rooms 3 > "$tmp/log"
grep -qx 'state_command_pairs=27000' "$tmp/log"
grep -qx 'winning_states=1000' "$tmp/log"
grep -qx 'winning_percent=100' "$tmp/log"
for phase in abstraction_peak_rss_kib synthesis_peak_rss_kib peak_rss_kib; do
    grep -Eq "^$phase=([0-9]+|unavailable)$" "$tmp/log"
done
reject "$thermal" --solver naive --rooms 2
reject "$thermal" --solver naive --rooms 3 --threads 2
reject "$thermal" --solver naive --rooms 3 --full-grid-pre

"$thermal" --rooms 3 --solver generic --simd-enclosure < /dev/null > "$tmp/log"
grep -qx 'simd_enclosure=on' "$tmp/log"
grep -qx 'winning_states=1000' "$tmp/log"
reject "$thermal" --rooms 3 --solver factored --simd-enclosure

for stencil in table threshold simd; do
    "$thermal" --rooms 3 --solver factored --stencil "$stencil" --observe < "$tmp/temperatures" > "$tmp/log"
    grep -qx "stencil=$stencil" "$tmp/log"
    grep -qx 'heaters=0 0 0.3' "$tmp/log"
    "$thermal" --rooms 3 --solver factored --stencil "$stencil" --observe --baseline-text-io \
        < "$tmp/temperatures" > "$tmp/log"
    grep -qx 'heaters=0 0 0.3' "$tmp/log"
done

# Repeat a three-room pattern with a known command across multiple input windows.
rooms=3
while [ "$rooms" -lt 131072 ]; do
    for file in cells expected; do
        cat "$tmp/$file" "$tmp/$file" > "$tmp/doubled"
        mv "$tmp/doubled" "$tmp/$file"
    done
    rooms=$((rooms * 2))
done
for stencil in table threshold simd; do
    set -- --solver factored --stencil "$stencil" --observe-digits "$tmp/cells" "$tmp/heaters"
    "$thermal" "$@" --rooms "$rooms" > "$tmp/log"
    cmp "$tmp/heaters" "$tmp/expected"
done
reject "$thermal" "$@" --rooms "$((rooms + 1))"
cmp "$tmp/heaters" "$tmp/expected"
reject "$thermal" "$@" --rooms "$((rooms - 1))"
cmp "$tmp/heaters" "$tmp/expected"
printf '\377' >> "$tmp/cells"
reject "$thermal" "$@" --rooms "$((rooms + 1))"
cmp "$tmp/heaters" "$tmp/expected"

printf '\000\001\011' > "$tmp/cells"
ln "$tmp/cells" "$tmp/alias"
reject "$thermal" --rooms 3 --solver factored --observe-digits "$tmp/cells" "$tmp/alias"
reject "$thermal" --rooms 3 --solver factored --observe --observe-digits "$tmp/cells" "$tmp/heaters"
reject "$thermal" --rooms 3 --solver factored --baseline-text-io
reject "$thermal" --rooms 3 --solver factored --stencil invalid --observe
reject "$thermal" --rooms 3 --solver generic --stencil simd --observe
set -- --rooms 3 --solver common-heater
"$thermal" "$@" --observe < "$tmp/temperatures" > "$tmp/log"
grep -qx 'broadcast_digit=1' "$tmp/log"
grep -qx 'repeat=3' "$tmp/log"
printf '16 17 22\n' | "$thermal" "$@" --observe > "$tmp/log"
grep -qx 'decision=outside_physical_domain' "$tmp/log"
printf '16 17 invalid\n' | reject "$thermal" "$@" --observe
"$thermal" "$@" --observe-cells "$tmp/cells" > "$tmp/log"
grep -qx 'broadcast_digit=1' "$tmp/log"
printf '\001\001\001' > "$tmp/common"
"$thermal" "$@" --observe-digits "$tmp/cells" "$tmp/heaters" > "$tmp/log"
cmp "$tmp/common" "$tmp/heaters"
printf '\377' >> "$tmp/cells"
reject "$thermal" "$@" --observe-cells "$tmp/cells"
reject "$thermal" --rooms 4 --solver common-heater --observe-digits "$tmp/cells" "$tmp/heaters"
cmp "$tmp/common" "$tmp/heaters"
"$thermal" --rooms 1000000000 --solver common-heater > "$tmp/log"
grep -qx 'winning_states=10\^1000000000' "$tmp/log"
"$thermal" --rooms 3 --solver generic --full-grid-pre --observe < "$tmp/temperatures" > "$tmp/log"
grep -qx 'full_grid_pre=on' "$tmp/log"
grep -qx 'winning_states=1000' "$tmp/log"
grep -qx 'heaters=0 0 0.3' "$tmp/log"
reject "$thermal" --rooms 3 --solver factored --full-grid-pre
reject "$thermal" --rooms 3 --solver common-heater --full-grid-pre
echo 'Thermal observation CLI checks passed'
