#!/bin/bash
set -e

export SDL_VIDEODRIVER=wayland

# for virtio audio
systemctl --user --now enable pipewire wireplumber

losetup -P /dev/loop0 /mnt/95.wic

DIR=`mktemp -d`
mount /dev/loop0p2 ${DIR}
sed -i '/^use-g2d=true$/d' ${DIR}/etc/xdg/weston/weston.ini
umount /dev/loop0p2
losetup -d /dev/loop0

ip addr flush dev eth0
# Create bridge
brctl addbr xenbr0
echo 0 > /sys/class/net/xenbr0/bridge/default_pvid
brctl addif xenbr0 eth0
# Set bridge and physical interface up
ip link set dev xenbr0 up
ip link set dev eth0 up
ip address add 192.168.1.130/24 dev xenbr0 #The IP should be same as your local network.

# create User Domain
xl create /etc/xen/imx95.conf

#xl console DomU
