#!/bin/sh
set -eu

state_dir=/contact-coupling
state_file="$state_dir/state.bin"
mkdir -p "$state_dir"
if [ ! -f "$state_file" ]; then
    : > "$state_file"
fi
truncate -s 4096 "$state_file"
chmod 0666 "$state_file"

# The container host process is 64-bit qemu-i386 while URControl is the 32-bit
# guest. QEMU_SET_ENV applies the preload only to the guest loader and avoids a
# harmless but confusing ELFCLASS32 warning from the host loader.
export QEMU_SET_ENV=LD_PRELOAD=/ursim/liburcontrol_contact_hook.so
exec /ursim/URControl.stock-5.25.2 "$@"
