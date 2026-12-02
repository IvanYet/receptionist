#!/usr/bin/env bash
# Interactive visual end-to-end test; publish at your pace (NOT used in task logic).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
call() {
  printf '\n%s\n' "Sending: $*"
  ./scripts/publish_face.sh "$@"
  read -r -p 'Check mini screen; press Enter for next step...' _ || true
}
call event start:receptionist
call expr normal
call expr smile
call event complete:receptionist
call event start:help_me_carry
call event complete:help_me_carry
call event start:restaurant
call expr normal
call expr smile
call event complete:restaurant
printf 'Test sequence finished. Face should be sleeping.\n'
