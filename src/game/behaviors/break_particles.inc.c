// break_particles.inc.c

void spawn_triangle_break_particles(s16 numTris, s16 triModel, f32 triSize, s16 triAnimState) {
    struct Object *triangle;
    s32 i;

    for (i = 0; i < numTris; i++) {
        triangle = spawn_object(o, triModel, bhvBreakBoxTriangle);
        triangle->oAnimState = triAnimState;
        obj_add_up(triangle, &triangle->oPosVec, 100.0f);
        triangle->oMoveAngleYaw = random_u16();
        triangle->oForwardVel = 30.0f;
        if (triModel == MODEL_YELLOW_COIN) {
            triangle->oFlags |= OBJ_FLAG_IGNORE_LIGHT_ZONES;
            vec3_zero(&triangle->oFaceAngleVec);
        } else {
            triangle->oFaceAngleYaw = triangle->oMoveAngleYaw;
            triangle->oFaceAnglePitch = random_u16();
            if (triModel == MODEL_DIRT_ANIMATION || triModel == MODEL_SL_CRACKED_ICE_CHUNK) {
                triangle->oAngleVelPitch = 0xF00;
                triangle->oAngleVelYaw = 0x500;
            } else {
                triangle->oAngleVelPitch = 0x80 * (s32)(random_float() + 50.0f);
            }
        }
        triangle->oVelY = random_f32_around_zero(50.0f);

        obj_scale(triangle, triSize);
    }
}
