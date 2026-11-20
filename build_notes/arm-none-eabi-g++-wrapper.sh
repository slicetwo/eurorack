#!/bin/sh
exec /usr/bin/arm-none-eabi-g++ -std=gnu++11 "$@" -Wno-error
