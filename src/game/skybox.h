#ifndef SKYBOX_H
#define SKYBOX_H

#include <PR/ultratypes.h>
#include <PR/gbi.h>

Gfx *create_skybox_facing_camera(s8 background, const Vec3f pos, const Vec3f focus, const Vec3f up);

#endif // SKYBOX_H
