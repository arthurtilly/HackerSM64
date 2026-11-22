#include "seq_macros.inc"

.section .rodata
.align 0

sequence_start:
    seq_setvol 100
    seq_settempo 120
    seq_initchannels 1
    seq_startchannel 0, .stereo
.wait:
    seq_delay 20000
    seq_jump .wait

.stereo:
    chan_largenoteson
    chan_setinstr 0
    chan_setpanmix 0
    chan_setnotepriority 15
    chan_setlayer 0, .left
    chan_setlayer 1, .right
.channel_wait:
    chan_delay 20000
    chan_jump .channel_wait

.left:
    layer_setpan 0
    layer_jump .sustain
.right:
    layer_setinstr 1
#if defined(VERSION_JP) || defined(VERSION_US)
    layer_setpan 128
#else
    layer_setpan 127
#endif
.sustain:
    layer_somethingon   // Legato ties keep each sample cursor running.
.hold:
    layer_note1 39, 96, 127
    layer_jump .hold
