#!/bin/sh
# Initialise le Frame Reader (alt_vip_vfr_vga) a 0xFF200100 -- 1024x768, 32 bits/pixel
B=0xFF200100
devmem 0xffd0501c 32 0x0          # ponts HPS<->FPGA hors reset
devmem 0xffc25080 32 0x3fff       # ports f2sdram
devmem $((B+0x00)) 32 0           # Go = 0
devmem $((B+0x0C)) 32 0           # frame select
devmem $((B+0x10)) 32 0x3F000000  # adresse du framebuffer
devmem $((B+0x14)) 32 196608      # WORDS : 196608 si bus Avalon 128 bits, 786432 si 32 bits
devmem $((B+0x18)) 32 786432      # samples = 1024*768 (plans en parallele)
devmem $((B+0x1C)) 32 0
devmem $((B+0x20)) 32 1024
devmem $((B+0x24)) 32 768
devmem $((B+0x28)) 32 3           # progressif
devmem $((B+0x00)) 32 1           # Go
for o in 00 04 08 0C 10 14 18 1C 20 24 28; do
  echo -n "$o: "; devmem $((B+0x$o)) 32
done
