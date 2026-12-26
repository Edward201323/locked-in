#!/bin/zsh
# Runs a test or a render when it is its turn: at most two at once in all chats, and a measurement alone.
#
#   tests/turn.sh python3 tests/run_tests.py menu     takes one of the two places
#   tests/turn.sh --alone simulator/build/...         takes both: for speed, smoothness, sharpness
#
# A place is a lock on a file. The command takes over this script's process and keeps the lock until it ends, however it ends.
# What it leaves running in the background may keep it longer.
# The first place is the lock that older scripts take with lockf, so they count as one of the two and stay out while something runs alone.
# Those scripts also wait until ps shows no Python that runs a test. This is no Python script, so that they don't wait for one that waits for them.
set -u
FOLDER=${SO101_TURNS:-/tmp} # test_turn.py has its own
if [[ "${1:-}" == --alone ]]; then alone=1; shift; else alone=0; fi
if (( ! $# )) || [[ "$1" == -* ]]; then sed -n '2,5p' "$0"; exit 2; fi
[[ -z "${SO101_HAS_TURN:-}" ]] || { echo "turn.sh: this already runs in a turn. A second one inside it could wait for ever." >&2; exit 2; }

inLine() { python3 -c "import fcntl; fcntl.flock($1, fcntl.LOCK_EX)" } # first come, first served, which lockf on an open file is not

exec 7>>$FOLDER/locked-in-one-at-a-time.lock 8>>$FOLDER/locked-in-second-place.lock || exit
exec 9>>$FOLDER/locked-in-door.lock || exit # one at a time waits here for a place, so what wants both is not passed by for ever
echo "turn.sh: waiting for a turn" >&2
# No deadlock: who waits for the door holds at most the first place, and who is through it needs only the second, or either.
if (( alone )); then
  inLine 7 && inLine 9 && inLine 8 || exit
else
  inLine 9 || exit
  until lockf -s -t 0 8 || lockf -s -t 0 7; do sleep 0.2; done
fi
exec 9>&-
echo "turn.sh: started" >&2
(( alone )) && export SO101_HAS_TURN=alone || export SO101_HAS_TURN=shared # run_tests.py goes by it
# What a script starts with & ignores Ctrl-C, and so would the command. Several tests end their programs that way.
exec perl -e '$SIG{INT} = "DEFAULT"; exec { $ARGV[0] } @ARGV; die "turn.sh: cannot run $ARGV[0]: $!\n"' -- "$@"
