#!/bin/zsh
# Live MoPuc monitor with a record button. Close SlimeVR Server first. See monitor.py.
cd "${0:A:h}" && exec .venv/bin/python monitor.py "$@"
