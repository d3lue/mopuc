#!/bin/zsh
# Record a mopuc take. Close SlimeVR Server first. See record.py for options.
exec "${0:A:h}/.venv/bin/python" "${0:A:h}/record.py" "$@"
