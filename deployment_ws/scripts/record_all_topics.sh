#!/usr/bin/env bash
# Compatibility entry. All recording defaults live in record.sh.
exec "$(dirname "$0")/record.sh" all "$@"
