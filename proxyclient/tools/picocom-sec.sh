#!/bin/sh
#
# Secondary UART device name exposed when Graviton boots is /dev/graviton-sec on
# Linux host and /dev/cu.usbmodemP_03 on macOS host
#
DEFAULT_SECDEV=/dev/graviton-sec
PLATFORM_NAME=$(uname)

case "${PLATFORM_NAME}" in
Darwin)
    SECDEV=/dev/cu.usbmodemP_03 ;;
*)
    SECDEV="$DEFAULT_SECDEV" ;;
esac

if [ "$GRAVITON_DEVICE" ] ; then
    SECDEV="$GRAVITON_DEVICE"
    echo "warning: overriding device name from GRAVITON_DEVICE environment variable ($DECDEV)!"
fi

# The secondary UART device shows up when Graviton boots on the tethered machine
echo "Waiting for UART device file '$SECDEV' to appear (Ctrl+C to abort)..."

while true; do
    while [ ! -e $SECDEV ] ; do sleep 1 ; done
    picocom --omap crlf --imap lfcrlf -b 500000 $SECDEV
    sleep 1
done
