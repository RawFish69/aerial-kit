#!/bin/sh
# Instructions executed per entry point, for Cortex-M0+ and Cortex-M4 builds.
# Needs arm-none-eabi-gcc and qemu-arm (CROSS and QEMU override them).
set -eu
cd "$(dirname "$0")/.."
CROSS=${CROSS:-arm-none-eabi-}
QEMU=${QEMU:-$(command -v qemu-arm || command -v qemu-arm-static)}

for target in "cortex-m0plus cortex-m0 AK_ESC_PORT_TARGET_G071" \
              "cortex-m4 cortex-m4 AK_ESC_PORT_TARGET_G431"; do
    set -- $target
    cpu=$1
    model=$2
    def=$3
    out=build/insn/$cpu
    mkdir -p "$out"
    "${CROSS}gcc" -std=c11 -Os -mthumb -mcpu="$cpu" -D"$def" -ffreestanding \
        -fno-builtin -nostdlib -static -Iinclude \
        -Wall -Wextra -Werror -Wpedantic -Wshadow -Wundef -Wconversion \
        -Wsign-conversion -Wdouble-promotion -Wstrict-prototypes \
        -Wmissing-prototypes -Wcast-qual -Wformat=2 \
        tools/insn_count.c src/ak_esc.c src/ak_esc_cfg.c src/ak_esc_diag.c \
        src/ak_esc_dshot.c src/ak_esc_mailbox.c src/ak_esc_port.c \
        src/ak_esc_stm32.c \
        -lgcc -o "$out/insn_count.elf"
    "$QEMU" -cpu "$model" -one-insn-per-tb -d exec,nochain -D "$out/trace.log" \
        "$out/insn_count.elf" >"$out/names.txt"
    echo "== $cpu ($def)"
    awk '
        FNR == NR {
            if ($0 !~ /^sizeof/) name[++names] = $0
            else size = (size ? size "\n" : "") $0
            next
        }
        /^Trace/ {
            if ($NF == "mark") {
                if (!in_mark) {
                    marks++
                    if (marks % 2 == 0) count[marks / 2] = n
                    n = 0
                }
                in_mark = 1
            } else {
                in_mark = 0
                n++
            }
        }
        END {
            for (i = 2; i <= names; i++)
                printf "%-28s %5d\n", name[i], count[i] - count[1]
            print size
        }' "$out/names.txt" "$out/trace.log"
done
