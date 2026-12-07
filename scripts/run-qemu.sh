#!/usr/bin/env bash
# Boots the QNX 8.0 image built by mkqnximage in QEMU (KVM), with user-mode networking so no
# root or bridge setup is needed. From the host:
#   UDP localhost:47100 -> supervisor in the guest     (the guest reaches the host as 10.0.2.2)
#   ssh -p 2222 root@localhost                          (key from mkqnximage --ssh-ident)
# Serial console goes to $VM/console.log; the VM runs in the background.
#
#   scripts/run-qemu.sh [vm-dir]     (default ~/qnx-vm, created with mkqnximage --type=qemu)
set -euo pipefail
VM=${1:-$HOME/qnx-vm}
cd "$VM"
kvm=(-cpu max)
[ -w /dev/kvm ] && kvm=(-enable-kvm -cpu host)

qemu-system-x86_64 "${kvm[@]}" -smp 2 -m 1G \
    -kernel output/ifs.bin \
    -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
    -netdev user,id=net0,hostfwd=udp::47100-:47100,hostfwd=tcp::2222-:22 \
    -device virtio-net-pci,netdev=net0 \
    -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
    -display none -serial file:"$VM/console.log" \
    -pidfile "$VM/qemu.pid" -daemonize
echo "QNX VM started (pid $(cat "$VM/qemu.pid")); console: $VM/console.log; ssh -p 2222 root@localhost"
