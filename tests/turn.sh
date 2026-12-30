#!/bin/zsh
# Runs a test or a render when it is its turn: at most two at once in all chats, and a measurement alone.
#
#   tests/turn.sh python3 tests/run_tests.py menu     takes one of the two places
#   tests/turn.sh --alone simulator/build/...         takes both: for speed, smoothness, sharpness
# Older scripts wait until ps shows no Python that runs a test. Were this a Python script, they and it could wait for each other for ever.
set -u
LOCKS=${SO101_TURNS:-/tmp}
if [[ "${1:-}" == --alone ]]; then alone=1; shift; else alone=0; fi
if (( ! $# )) || [[ "$1" == -* ]]; then sed -n '2,5p' "$0"; exit 2; fi
[[ -z "${SO101_HAS_TURN:-}" ]] || { echo "turn.sh: this already runs in a turn. A second one inside it could wait for ever." >&2; exit 2; }

lockFirstComeFirstServed() { python3 -c "import fcntl; fcntl.flock($1, fcntl.LOCK_EX)" }

exec 7>>$LOCKS/locked-in-one-at-a-time.lock 8>>$LOCKS/locked-in-second-place.lock || exit
exec 9>>$LOCKS/locked-in-door.lock || exit
echo "turn.sh: waiting for a turn" >&2
# Another order can deadlock: who waits for the door (9) may hold at most the first place (7), and who is through it needs only the second (8), or either.
if (( alone )); then
  lockFirstComeFirstServed 7 && lockFirstComeFirstServed 9 && lockFirstComeFirstServed 8 || exit
else
  lockFirstComeFirstServed 9 || exit
  until lockf -s -t 0 8 || lockf -s -t 0 7; do sleep 0.2; done
fi
exec 9>&-
echo "turn.sh: started" >&2
(( alone )) && export SO101_HAS_TURN=alone || export SO101_HAS_TURN=shared
exec perl -e '$SIG{INT} = "DEFAULT"; exec { $ARGV[0] } @ARGV; die "turn.sh: cannot run $ARGV[0]: $!\n"' -- "$@"
