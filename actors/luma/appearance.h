#ifndef LUMA_APPEARANCE_H
#define LUMA_APPEARANCE_H

#include "types.h"

struct GraphNode;
Gfx *geo_luma_appearance(s32 callContext, struct GraphNode *node, void *context);
Gfx *geo_luma_surface(s32 callContext, struct GraphNode *node, void *context);

/* Use these values in the object's 32-bit behavior parameter. */
#define LUMA_YELLOW 0x00000000u
#define LUMA_BLUE   0x01000000u
#define LUMA_GREEN  0x02000000u
#define LUMA_RED    0x03000000u
#define LUMA_PURPLE 0x04000000u
#define LUMA_PINK   0x05000000u
// The spawn loader reserves 0xFF in byte three for collected objects.
#define LUMA_RGB_FLAG 0x00008000u
#define LUMA_CUSTOM_RGB(r, g, b) (LUMA_RGB_FLAG | (((u32)(r) & 255u) << 24) | (((u32)(g) & 255u) << 16) | ((u32)(b) & 255u))

#endif
