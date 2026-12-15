#!/bin/bash
set -e

# ./ota.sh -n | -m <hostname-regex> | --name <hostnames> | --ip <host> | --via serial [more etc/ota.py args]: build,
# then etc/ota.py (default --via mqtt); an unscoped run would update every device found
case " $* " in
  *" -n "* | *" --dry-run "* | *" -m "* | *" --match "* | *" --match="* | *" --name "* | *" --name="* | \
  *" --ip "* | *" --ip="* | *" --via serial "* | *" --via=serial "*) ;;
  *) echo "usage: $0 -n | -m <hostname-regex> | --name <hostnames> | --ip <host> | --via serial [etc/ota.py args] (refusing an unscoped OTA)" >&2; exit 2 ;;
esac

# etc/ota.py serves the image itself (this host or the relay) when it pushes
trap "trap - SIGTERM && kill -- -$$" SIGINT SIGTERM EXIT
# ^https://stackoverflow.com/questions/360201/how-do-i-kill-background-processes-jobs-when-my-shell-script-exits

if ! which idf.py ; then
  . ./idf-export.sh esp32s3
fi

py=python3
[ -x .venv/bin/python3 ] && py=.venv/bin/python3

idf.py build
"$py" etc/ota.py "$@"

exit 0
