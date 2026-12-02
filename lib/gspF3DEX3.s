#include "macros.inc"

.section .text
.balign 16
glabel gspF3DEX3TextStart
    .incbin "lib/PR/f3dex3/F3DEX3_BrW_NOC.code"
.balign 16
glabel gspF3DEX3TextEnd

.section .data
.balign 16
glabel gspF3DEX3DataStart
    .incbin "lib/PR/f3dex3/F3DEX3_BrW_NOC.data"
.balign 16
glabel gspF3DEX3DataEnd
