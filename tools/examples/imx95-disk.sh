#!/bin/bash
set -e

DEV=/dev/mmcblk0
LOG_PREFIX="[MMC-PART]"

echo "$LOG_PREFIX Target device: $DEV"

if [ ! -b "$DEV" ]; then
    echo "$LOG_PREFIX ERROR: $DEV not found"
    exit 1
fi

echo "$LOG_PREFIX Current partition table:"
fdisk -l "$DEV"

DISK_SECTORS=$(cat /sys/class/block/$(basename $DEV)/size)

LAST_END=$(fdisk -l "$DEV" | \
    awk '/^\/dev\/mmcblk/ {end=$3} END {print end}')

if [ -z "$LAST_END" ]; then
    echo "$LOG_PREFIX ERROR: Cannot find existing partitions"
    exit 1
fi

NEXT_START=$((LAST_END + 1))

echo "$LOG_PREFIX Disk sectors : $DISK_SECTORS"
echo "$LOG_PREFIX Last end     : $LAST_END"
echo "$LOG_PREFIX Next start  : $NEXT_START"

if [ "$NEXT_START" -ge "$DISK_SECTORS" ]; then
    echo "$LOG_PREFIX No free space available"
    exit 0
fi


LAST_PART_NUM=$(
    lsblk -ln -o NAME,TYPE "$DEV" \
    | awk '$2=="part"{print $1}' \
    | tail -n1 \
    | sed -E 's/.*p([0-9]+)$/\1/'
)

echo "==============================="
echo $LAST_PART_NUM

LAST_PART_NUM=$((LAST_PART_NUM + 1))

NEW_PART="${DEV}p${LAST_PART_NUM}"

echo "$LOG_PREFIX Creating new partition $NEW_PART..."

fdisk "$DEV" <<EOF
n
p
$LAST_PART_NUM
$NEXT_START

w
EOF

echo "$LOG_PREFIX Reloading partition table..."
partprobe "$DEV" || true
#blockdev --rereadpt "$DEV" || true

echo "$LOG_PREFIX New partition table:"
lsblk "$DEV"

echo "$LOG_PREFIX Done."
echo "Format to EXT4"
mkfs.ext4 ${NEW_PART}

echo "Mount to /mnt"
mount ${NEW_PART} /mnt
