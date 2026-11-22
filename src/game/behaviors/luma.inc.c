// Trampled's root XZ and Y scales, sampled at 30 Hz in percent.
static const u8 sLumaTrampledScale[][2] = {
    {108,  52}, {107,  49}, {106,  64}, {104,  78}, {102,  90},
    {100, 101}, { 98, 109}, { 97, 114}, { 96, 116}, { 96, 115},
    { 97, 111}, { 98, 105}, {100,  95}, {101,  88}, {101,  90},
    {101,  94}, {101,  99}, {101, 101}, {100, 101}, {100, 101},
    { 99,  99}, { 99,  97}, { 99,  96}, { 99,  97}, { 99,  99},
};

s32 luma_mario_overlap(struct Object *luma, const Vec3f marioCenter) {
    struct MarioState *m = gMarioState;
    Vec3f delta;
    luma->oInteractType = INTERACT_TEXT;
    vec3_diff(delta, marioCenter, &luma->oPosVec);
    if (vec3_sumsq(delta) >= sqr(m->marioObj->hitboxRadius + luma->hitboxRadius)) return FALSE;
    if ((m->action & ACT_GROUP_MASK) != ACT_GROUP_AIRBORNE || m->vel[1] >= 0.f) return TRUE;

    // Galaxy's 60-unit sensor follows the Body joint as the Luma hovers.
    Vec3f body;
    Mat4 transform;
    geo_retreive_animation_translation(&luma->header.gfx, body);
    body[1] += 188.0f;
    vec3_scale(body, 1.0f / 8.0f);
    obj_build_transform(luma, transform);
    linear_mtxf_mul_vec3_and_translate(transform, body, body);
    if (mario_sphere_attacks(m, m->pos, body, 60.f, 0.f, NULL) & INT_HIT_FROM_ABOVE) {
        luma->oInteractType = INTERACT_SPRING;
    }
    return TRUE;
}

void bhv_luma_update(void) {
    if (o->oAction == 1) {
        if (cur_obj_check_if_at_animation_end()) {
            struct Object *star = o->oLumaSlingStar;
            spawn_mist_particles();
            star->oAction = SLING_STAR_REVEAL;
            set_object_respawn_info_bits(star, 1);
            obj_mark_for_deletion(o);
        }
        return;
    }
    if (o->oDistanceToMario < 1000.0f) {
        o->oFaceAngleYaw = approach_angle(o->oFaceAngleYaw, o->oAngleToMario, 0x800);
    }
    if (o->oInteractStatus & INT_STATUS_WAS_ATTACKED) {
        cur_obj_init_animation_and_anim_frame(LUMA_ANIM_TRAMPLED, -1);
        o->oInteractStatus = INT_STATUS_NONE;
    }
    if (o->oSoundStateID == LUMA_ANIM_TRAMPLED) {
        s32 frame = o->header.gfx.animInfo.animFrame + 1;
        if (frame < (s32)ARRAY_COUNT(sLumaTrampledScale) && !(o->oInteractStatus & INT_STATUS_INTERACTED)) {
            const u8 *scale = sLumaTrampledScale[frame];
            obj_scale_xyz(o, scale[0] * 0.02f, scale[1] * 0.02f, scale[0] * 0.02f);
            return;
        }
        cur_obj_scale(2.0f);
        cur_obj_init_animation_with_sound(LUMA_ANIM_WAIT);
    }
    if (o->oInteractStatus & INT_STATUS_INTERACTED) {
        s32 dialog = o->oBehParams2ndByte;
        if ((o->oBehParams & LUMA_RGB_FLAG) || dialog == 0 || dialog >= DIALOG_COUNT) {
            dialog = DIALOG_LUMA_FRIENDS;
        }
        cur_obj_init_animation(LUMA_ANIM_TALK);
        if (cur_obj_update_dialog(MARIO_DIALOG_LOOK_UP, DIALOG_FLAG_TEXT_DEFAULT, dialog, 0)) {
            if (o->oLumaSlingStar != NULL) {
                cur_obj_init_animation(LUMA_ANIM_METAMORPHOSIS);
                cur_obj_become_intangible();
                o->oInteractStatus = INT_STATUS_NONE;
                o->oAction = 1;
                return;
            }
            if (!(o->oBehParams & LUMA_RGB_FLAG) && BPARAM4 != 0) {
                o->oBehParams2ndByte = BPARAM4;
            }
            cur_obj_init_animation(LUMA_ANIM_WAIT);
            o->oInteractStatus = INT_STATUS_NONE;
        }
    }
}

static const u32 sLumaPalette[] = {
    0xFFFF00u, 0x0094FFu, 0x3FEB17u, 0xB10023u, 0xC751FEu, 0xFF6A98u,
};

Gfx *geo_luma_surface(s32 callContext, struct GraphNode *node, void *context) {
    static Gfx *const surfaces[] = {
        luma_Body_mesh_layer_1,
        luma_Arm_L_mesh_layer_1,
        luma_Arm_R_mesh_layer_1,
        luma_Crown_mesh_layer_1,
        luma_Foot_L_mesh_layer_1,
        luma_Foot_R_mesh_layer_1_with_revert,
    };
    // Restore the body axis after each child so its sibling's skinned vertices use the body transform.
    static Light *bodyUp;
    s32 part = ((struct GraphNodeGenerated *) node)->parameter;
    if (callContext != GEO_CONTEXT_RENDER || (u32) part >= ARRAY_COUNT(surfaces)) return NULL;

    struct { Gfx dl[4]; Light up; } *packet = alloc_display_list(sizeof(*packet));
    if (part == 0) bodyUp = packet ? &packet->up : NULL;
    if (packet == NULL) return NULL;
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OPAQUE);

    // Recover local Y under nonuniform scale, including vertices staged on a parent joint.
    Mat4 *matrix = context;
    Vec3f up;
    vec3_cross(up, (*matrix)[2], (*matrix)[0]);
    vec3_normalize(up);
    f32 scale = vec3_dot(up, (*matrix)[1]) < 0.0f ? -127.0f : 127.0f;
    packet->up = (Light) { 0 };
    for (s32 i = 0; i < 3; i++) packet->up.l.dir[i] = round_float(up[i] * scale);
    Gfx *dl = packet->dl;
    gSPLookAtY(dl++, VIRTUAL_TO_PHYSICAL(&packet->up));
    gSPDisplayList(dl++, surfaces[part]);
    if (part && bodyUp) gSPLookAtY(dl++, VIRTUAL_TO_PHYSICAL(bodyUp));
    gSPEndDisplayList(dl);
    return packet->dl;
}

Gfx *geo_luma_appearance(s32 callContext, struct GraphNode *node, UNUSED void *context) {
    if (callContext != GEO_CONTEXT_RENDER) return NULL;
    SET_GRAPH_NODE_LAYER(node->flags, LAYER_OPAQUE);
    if (((struct GraphNodeGenerated *) node)->parameter == 1) {
        Gfx *list = alloc_display_list(5 * sizeof(*list));
        if (list == NULL) return NULL;
        Gfx *dl = list;
        gDPPipeSync(dl++);
        gDPSetPrimColor(dl++, 0, 0, 255, 255, 255, 255);
#ifdef F3DEX_GBI_2
        gSPLookAt(dl++, VIRTUAL_TO_PHYSICAL(gCurLookAt));
#else
        static const LookAt stockLookAt = gdSPDefLookAt(0, 127, 0, 127, 0, 0);
        gSPLookAt(dl++, VIRTUAL_TO_PHYSICAL(&stockLookAt));
#endif
        gSPEndDisplayList(dl);
        return list;
    }

    struct { Gfx dl[4]; Light eye; } *packet = alloc_display_list(sizeof(*packet));
    if (packet == NULL) return NULL;
    struct Object *obj = gCurGraphNodeHeldObject ? gCurGraphNodeHeldObject->objNode : gCurGraphNodeObjectNode;
    u32 params = obj ? obj->oBehParams : LUMA_YELLOW;
    u32 choice = GET_BPARAM1(params);
    u32 color = sLumaPalette[choice < ARRAY_COUNT(sLumaPalette) ? choice : 0];
    if (params & LUMA_RGB_FLAG) {
        color = ((params >> 8) & 0xFFFF00) | GET_BPARAM4(params);
    }

    // This renderer keeps the camera in the projection matrix. Look-at axes are in world space.
    packet->eye = (Light) { 0 };
    for (s32 i = 0; i < 3; i++) packet->eye.l.dir[i] = round_float(gCameraTransform[i][2] * 127.0f);
    gDPPipeSync(&packet->dl[0]);
    gDPSetPrimColor(&packet->dl[1], 0, 0, color >> 16, color >> 8, color, 255);
    gSPLookAtX(&packet->dl[2], VIRTUAL_TO_PHYSICAL(&packet->eye));
    gSPEndDisplayList(&packet->dl[3]);
    return packet->dl;
}
