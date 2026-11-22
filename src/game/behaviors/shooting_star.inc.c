enum ShootingStarAction { SHOOTING_STAR_APPEAR, SHOOTING_STAR_FALL, SHOOTING_STAR_WAIT };

void bhv_shooting_star_init(void) {
    // The Wii placement marks the target. Its rotated +Y points back to the launch site.
    Mat4 rotation;
    Vec3s angles;
    vec3i_to_vec3s(angles, &o->oMoveAngleVec);
    mtxf_rotate_xyz_and_translate(rotation, gVec3fZero, angles);
    vec3_scale_dest(&o->oHomeVec, rotation[1], 2000.f);
    vec3_add(&o->oHomeVec, &o->oPosVec);
    vec3_scale_dest(&o->oVelVec, rotation[1], -50.f); // Two 25-unit Wii ticks per frame.
    o->oShootingStarAvailable = BPARAM4 - BPARAM3;
}

void bhv_shooting_star_loop(void) {
    if (o->oAction == SHOOTING_STAR_WAIT) {
        if (BPARAM3 >= BPARAM4) obj_mark_for_deletion(o);
        else if (o->oTimer >= (s32) BPARAM1 * 30) o->oAction = SHOOTING_STAR_APPEAR;
        return;
    }

    o->oFaceAngleYaw += DEGREES(20);
    o->oAnimState = (o->oAnimState + 1) % 90;
    if (o->oAction == SHOOTING_STAR_APPEAR) {
        if (o->oTimer == 0) {
            vec3_copy(&o->oPosVec, &o->oHomeVec);
            cur_obj_unhide();
            star_bit_flash();
        }
        cur_obj_scale(MIN(1.f, o->oTimer * 0.1f));
        if (o->oTimer >= 10) o->oAction = SHOOTING_STAR_FALL;
        return;
    }

    struct SweepHit hit;
    if (o->oTimer == 0) cur_obj_play_sound_2(SOUND_STAR_BIT_FLY);
    if (move_galaxy_item(0.f, 100.f, &hit)) {
        s32 count = MIN((s32) BPARAM2, o->oShootingStarAvailable);
        if (count) scatter_star_bits(o, &o->oPosVec, count, 15.f, TRUE);
        else cur_obj_play_sound_2(SOUND_STAR_BIT_BREAK);
        try_to_spawn_object(0, 1.f, o, MODEL_NONE, bhvSparkleSpawn);
        cur_obj_hide();
        o->oAction = SHOOTING_STAR_WAIT;
    } else if (o->oTimer >= 180) {
        o->oAction = SHOOTING_STAR_APPEAR;
    }
}

Gfx *geo_draw_shooting_star(s32 callContext, struct GraphNode *node, UNUSED void *context) {
    if (callContext != GEO_CONTEXT_RENDER) return NULL;
    struct Object *star = gCurGraphNodeObjectNode;
    if (((struct GraphNodeGenerated *) node)->parameter == 0) {
        // ShootingStar.bpk color keys at 30 Hz, interpolated on the existing Star Bit material.
        static const u8 frames[] = { 0, 12, 24, 36, 51, 75, 90 };
        static const u8 colors[] = { 4, 3, 2, 1, 0, 5, 4 };
        s32 frame = star->oAnimState;
        s32 i = 0;
        while (frame >= frames[i + 1]) i++;
        f32 t = (f32)(frame - frames[i]) / (frames[i + 1] - frames[i]);
        const struct StarBitSprite *sprites = segmented_to_virtual(star_bit_sprites);
        ColorRGB base, bias;
        for (s32 c = 0; c < 3; c++) {
            f32 start = sprites[colors[i]].color[c];
            s32 color = start + t * (sprites[colors[i + 1]].color[c] - start);
            s32 lift = CLAMP(color - 128, 0, 63);
            base[c] = MIN(color + lift, 255);
            bias[c] = 2 * lift;
        }
        Gfx *draw = alloc_display_list(2 * sizeof(*draw));
        if (draw) {
            gDPSetPrimColor(draw, 0, 0, base[0], base[1], base[2], 255);
            gSPBranchList(draw + 1, star_bit_quad);
            s32 texture = (u16) star->oFaceAngleYaw >> 14;
            geo_append_material((Gfx *) VIRTUAL_TO_PHYSICAL(draw), LAYER_OCCLUDE_SILHOUETTE_ALPHA,
                                segmented_to_virtual(&star_bit_materials[texture]), COLORRGB1_TO_RGBA32(bias));
        }
        return NULL;
    }

    SET_GRAPH_NODE_LAYER(node->flags, LAYER_TRANSPARENT);
    Gfx *list = alloc_display_list(4 * sizeof(Gfx));
    if (!list) return NULL;
    Gfx *dl = list;
    gSPDisplayList(dl++, shooting_star_halo);
    if (star->oAction == SHOOTING_STAR_FALL && star->oTimer > 0) {
        // ShootingStarBlur00 lives for 30 Wii ticks. Straight flight needs only its two ends.
        Vec3f tail, side;
        linear_mtxf_mul_vec3f(gCameraTransform, tail, &star->oVelVec);
        vec3_scale(tail, -MIN(star->oTimer, 15));
        vec3_cross(side, tail, star->header.gfx.cameraToObject);
        f32 width = vec3_mag(side);
        Vtx *v = alloc_display_list(4 * sizeof(Vtx));
        if (v && width > NEAR_ZERO) {
            vec3_scale(side, 1.f / width);
            for (s32 i = 0; i < 4; i++) {
                s32 tip = i >= 2;
                f32 offset = (i & 1 ? 1.f : -1.f) * (tip ? 16.f : 78.f);
                Vec3f p;
                vec3_scale_dest(p, side, offset);
                if (tip) vec3_add(p, tail);
                make_vertex(v, i, p[0], p[1], p[2] - 5.f, i & 1 ? 2032 : -16, 1008,
                            255, 255, tip ? 160 : 240, tip ? 0 : 200);
            }
            gSPVertex(dl++, VIRTUAL_TO_PHYSICAL(v), 4, 0);
            gSP2Triangles(dl++, 0, 1, 2, 0, 2, 1, 3, 0);
        }
    }
    gSPBranchList(dl, shooting_star_glow_end);
    return list;
}
