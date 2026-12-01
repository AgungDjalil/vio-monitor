#!/usr/bin/env bash
# Start the relay if it is not running (called from crontab @reboot and every minute).
cd "$(dirname "$0")"
exec 9>.lock
flock -n 9 || exit 0
exec .venv/bin/python relay.py >> relay.log 2>&1
