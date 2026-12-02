#!/bin/sh
set -eu

: "${KMD_STREAM:?set KMD_STREAM to the built stream command}"

fail()
{
    printf 'stream test failed: %s\n' "$1" >&2
    exit 1
}

if "$KMD_STREAM" 2>/dev/null; then
    fail "missing arguments were accepted"
fi
if "$KMD_STREAM" nope 1 2>/dev/null; then
    fail "malformed width was accepted"
fi
if "$KMD_STREAM" 2 1 0 2 2>/dev/null; then
    fail "non-Boolean contrast was accepted"
fi
if "$KMD_STREAM" 2 1 0 1 1 30 10 extra 2>/dev/null; then
    fail "extra argument was accepted"
fi

summary=$(printf '\000\000' | "$KMD_STREAM" 2 1 2>&1 >/dev/null) ||
    fail "one complete frame was rejected"
case "$summary" in
    *"frames=1"*) ;;
    *) fail "complete-frame summary is wrong" ;;
esac

if output=$(printf '\000' | "$KMD_STREAM" 2 1 2>&1); then
    fail "partial frame was silently accepted"
fi
case "$output" in
    *"truncated input frame"*) ;;
    *) fail "partial-frame diagnostic is missing" ;;
esac

printf 'ok stream argument and frame validation\n'

# frames COUNT OCTAL_BYTE SIZE: COUNT uniform frames of SIZE bytes.
frames()
{
    i=0
    while [ "$i" -lt "$1" ]; do
        head -c "$3" /dev/zero | tr '\000' "$2"
        i=$((i + 1))
    done
}

# One lighting change is one scene change however long the model takes to
# follow it; two changes are two.
summary=$( { frames 10 '\000' 400; frames 30 '\377' 400; } |
    "$KMD_STREAM" 20 20 0 2>&1 >/dev/null) ||
    fail "lighting-transition stream was rejected"
case "$summary" in
    *" scene_changes=1 "*) ;;
    *) fail "one transition was not counted once: $summary" ;;
esac
summary=$( { frames 10 '\000' 400; frames 30 '\377' 400;
             frames 30 '\000' 400; } |
    "$KMD_STREAM" 20 20 0 2>&1 >/dev/null) ||
    fail "two-transition stream was rejected"
case "$summary" in
    *" scene_changes=2 "*) ;;
    *) fail "two transitions were not counted twice: $summary" ;;
esac

# With no frame past calibration nothing was measured, which is not 0%.
summary=$(: | "$KMD_STREAM" 20 20 0 2>&1 >/dev/null) ||
    fail "empty stream was rejected"
case "$summary" in
    *"motion_rate=n/a"*) ;;
    *) fail "empty stream reported a motion rate: $summary" ;;
esac
summary=$(frames 1 '\377' 400 | "$KMD_STREAM" 20 20 0 2>&1 >/dev/null) ||
    fail "calibration-only stream was rejected"
case "$summary" in
    *"calibrating=1 "*"motion_rate=n/a"*) ;;
    *) fail "calibration-only stream reported a motion rate: $summary" ;;
esac
summary=$(frames 20 '\000' 400 | "$KMD_STREAM" 20 20 0 2>&1 >/dev/null) ||
    fail "quiet stream was rejected"
case "$summary" in
    *"motion_rate=0.0%"*) ;;
    *) fail "quiet measured stream lost its motion rate: $summary" ;;
esac

# A frame with more boxes than the output holds says how many it listed.
# One hundred 3x3 patches, eight pixels apart, on an 80x80 frame.
patches()
{
    row=
    blank=
    i=0
    while [ "$i" -lt 10 ]; do
        row="$row\\377\\377\\377\\000\\000\\000\\000\\000"
        blank="$blank\\000\\000\\000\\000\\000\\000\\000\\000"
        i=$((i + 1))
    done
    i=0
    while [ "$i" -lt 10 ]; do
        printf "$row$row$row$blank$blank$blank$blank$blank"
        i=$((i + 1))
    done
}
output=$( { frames 5 '\000' 6400; patches; } |
    "$KMD_STREAM" 80 80 0 0 1 200 1 2>/dev/null) ||
    fail "many-box stream was rejected"
case "$output" in
    "frame 6 boxes 100 listed 64 fraction "*) ;;
    *) fail "over-capacity frame did not state its listed boxes: $output" ;;
esac
groups=$(printf '%s\n' "$output" | tr -cd '[' | wc -c)
[ "$groups" -eq 64 ] || fail "over-capacity frame listed $groups boxes"

printf 'ok stream summary counts transitions, eligibility and boxes\n'

# --mask FILE installs a one-byte-per-pixel mask before the first frame.
work=$(mktemp -d "${TMPDIR:-/tmp}/kmd-stream-test.XXXXXX")
trap 'rm -rf "$work"' EXIT
# 20x20: the left ten columns of every row are ignored.
half_row='\000\000\000\000\000\000\000\000\000\000\001\001\001\001\001\001\001\001\001\001'
i=0
while [ "$i" -lt 20 ]; do
    printf "$half_row"
    i=$((i + 1))
done > "$work/mask"
left_row='\377\377\377\377\377\377\377\377\377\377\000\000\000\000\000\000\000\000\000\000'
right_row='\000\000\000\000\000\000\000\000\000\000\377\377\377\377\377\377\377\377\377\377'
rows()
{
    i=0
    while [ "$i" -lt 20 ]; do
        printf "$1"
        i=$((i + 1))
    done
}

output=$( { frames 5 '\000' 400; rows "$left_row"; } |
    "$KMD_STREAM" --mask "$work/mask" 20 20 0 2>/dev/null) ||
    fail "masked stream was rejected"
[ -z "$output" ] || fail "motion under the mask was reported: $output"
output=$( { frames 5 '\000' 400; rows "$right_row"; } |
    "$KMD_STREAM" --mask "$work/mask" 20 20 0 2>/dev/null) ||
    fail "masked stream was rejected"
case "$output" in
    "frame 6 boxes 1 "*) ;;
    *) fail "motion outside the mask was not reported: $output" ;;
esac
# Control: without the mask the left half is seen.
output=$( { frames 5 '\000' 400; rows "$left_row"; } |
    "$KMD_STREAM" 20 20 0 2>/dev/null) ||
    fail "unmasked stream was rejected"
case "$output" in
    "frame 6 boxes 1 "*) ;;
    *) fail "unmasked control saw no motion: $output" ;;
esac

head -c 399 "$work/mask" > "$work/short"
cat "$work/mask" "$work/mask" > "$work/long"
for bad in short long missing; do
    if output=$(: | "$KMD_STREAM" --mask "$work/$bad" 20 20 0 2>&1); then
        fail "$bad mask file was accepted"
    fi
    case "$output" in
        *"mask"*) ;;
        *) fail "$bad mask file diagnostic is missing: $output" ;;
    esac
done
if "$KMD_STREAM" --mask 2>/dev/null; then
    fail "--mask without a file was accepted"
fi

printf 'ok stream mask file\n'
