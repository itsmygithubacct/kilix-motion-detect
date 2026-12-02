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
