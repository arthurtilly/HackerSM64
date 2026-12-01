// Yaw and pitch offsets for a hit in front of Mario.
static const Vec2s sHitParticleFan[] = {
    { -0x3000, 0 }, { 0x3000, 0 }, { -0x2199, 0x2199 },
    { 0x2199, 0x2199 }, { -0x2199, -0x2199 }, { 0x2199, -0x2199 },
};

void spawn_mario_hit_particles(u32 flags) {
    s32 pound = flags & PARTICLE_HORIZONTAL_STAR;
    s32 punch = !(flags & (PARTICLE_VERTICAL_STAR | PARTICLE_HORIZONTAL_STAR));
    Vec3f origin;
    if (pound) {
        obj_offset_up(o, origin, &o->oPosVec, -20.0f);
    } else {
        obj_offset_forward(o, origin, &o->oPosVec, o->oMoveAngleYaw, punch ? 100.0f : 110.0f, punch ? 60.0f : 30.0f);
    }
    for (s32 i = 0; i < ARRAY_COUNT(sHitParticleFan); i++) {
        struct Object *p = spawn_object_if_available(o, punch ? MODEL_DIRT_ANIMATION : MODEL_CARTOON_STAR, bhvHitParticle);
        if (!p) break;
        vec3_copy(&p->oPosVec, origin);
        p->oAnimState = punch ? 5 : 4;
        if (pound) {
            p->oMoveAngleYaw = i * 0x10000 / ARRAY_COUNT(sHitParticleFan);
            p->oForwardVel = 25.0f;
            p->oVelY = 14.0f;
        } else {
            p->oMoveAngleYaw = o->oMoveAngleYaw + 0x8000 + sHitParticleFan[i][0];
            p->oForwardVel = 25.0f * coss(sHitParticleFan[i][1]);
            p->oVelY = 25.0f * sins(sHitParticleFan[i][1]);
        }
    }
}

void bhv_hit_particle_loop(void) {
    s32 punch = o->oAnimState == 5;
    if (o->oTimer >= (punch ? 7 : 10)) {
        obj_mark_for_deletion(o);
        return;
    }
    cur_obj_move_using_fvel_and_gravity();
    cur_obj_scale(punch ? 1.28f - 0.2f * o->oTimer : 0.28f - 0.015f * o->oTimer);
}
