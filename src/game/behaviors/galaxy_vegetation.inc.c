// Root rotation from the shared Galaxy Shake.bck, frames 3..39, in SM64 Z-X-Y angles.
static const Vec3s sPlantShake[] = {
    { 1155, -1523, -241 }, { 1474, -1012,   501 }, { 1184,  -222, 1106 },
    {  607,   562, 1361 }, {  -36,  1160,  1198 }, { -571,  1418,  775 },
    { -926,  1280,  215 }, { -1066,  892,  -360 }, { -995,   339, -820 },
    { -784,  -272, -1026 }, { -445,  -795,  -954 }, {  -11, -1058, -713 },
    {  437, -1006, -366 }, {  794,  -739,    27 }, {  966,  -339,  405 },
    {  900,    98,  701 }, {  660,   488,   849 }, {  341,   770,  810 },
    {   27,   899,  629 }, { -221,   852,   369 }, { -350,   677,   88 },
    { -355,   423, -152 }, { -288,   144,  -288 }, { -175,   -99, -304 },
    {  -41,  -239, -244 }, {   77,  -281,  -140 }, {  143,  -278,  -23 },
    {  132,  -244,   77 }, {   70,  -191,   128 }, {   -3,  -129,  125 },
    {  -47,   -66,   94 }, {  -55,   -15,    49 }, {  -50,    16,    5 },
    {  -36,    23,  -24 }, {  -20,    16,   -25 }, {   -6,     6,  -10 },
    {    0,     0,    0 },
};

// HintShake.bck, sampled every two Wii frames for the 30 Hz update.
static const Vec3s sPlantHintShake[] = {
    {   -6,    0,    0 }, { -125,  -134,  -76 }, { -276, -328, -168 },
    { -421, -538, -262 }, { -519,  -721, -345 }, { -522, -834, -404 },
    { -394, -811, -427 }, { -166,  -528, -280 }, {   83,  -87,   43 },
    {  277,  367,  367 }, {  387,   671,  513 }, {  368,  669,  434 },
    {  111,  370,  234 }, { -280,   -78,  -35 }, { -654, -539, -317 },
    { -842, -897, -558 }, { -736, -1050, -703 }, { -402, -911, -643 },
    {   46, -536, -149 }, {  427,   -17,  450 }, {  631,  477,  741 },
    {  619,  770,  678 }, {  423,   765,  518 }, {  129,  544,  297 },
    { -180,  212,   53 }, { -408,  -152, -178 }, { -457, -479, -359 },
    { -328, -699, -450 }, {  -91,  -731, -394 }, {  167, -549, -210 },
    {  340, -233,   22 }, {  343,   113,  222 }, {  210,  384,  306 },
    {   22,  491,  251 }, { -159,   423,  120 }, { -278,  269,  -35 },
    { -282,   86, -166 }, { -196,   -71, -221 }, {  -63, -140, -185 },
    {   73, -118, -100 }, {  163,   -62,    2 }, {  172,    6,   87 },
    {  142,   62,  123 }, {   97,    85,  104 }, {   48,   63,   61 },
    {   10,   22,   19 }, {   -6,     0,    0 },
};

enum PlantAction { PLANT_HINT = -1, PLANT_WAIT, PLANT_SHAKE_WEAK, PLANT_SHAKE_MIDDLE, PLANT_SHAKE_STRONG };
enum PlantRespawnFlags { PLANT_EMPTY = 1, PLANT_STOCKED = 2 };

static void init_plant_group(struct Object *first, struct ObjectNode *list) {
    // Zone objects spawn in reverse placement order. Prepend to recover Galaxy's hint order.
    struct Object *head = first;
    s32 members = 0;
    s32 items = first->oBehParams2ndByte;
    for (struct ObjectNode *node = &first->header; node != list; node = node->next) {
        struct Object *plant = (struct Object *) node;
        if (GET_BPARAM12(plant->oBehParams) != GET_BPARAM12(first->oBehParams)
            || plant->header.gfx.areaIndex != first->header.gfx.areaIndex) continue;
        plant->oPlantNext = head;
        head = plant;
        members++;
    }
    first->oPlantNext = head;

    // Galaxy places the center plant first. Include each member's full shaking model.
    struct Object *plant = head;
    do {
        struct GraphNodeCullingRadius *model = (struct GraphNodeCullingRadius *) plant->header.gfx.sharedChild;
        f32 distance;
        vec3_get_dist(&head->oPosVec, &plant->oPosVec, &distance);
        head->oPlantGroupRadius = MAX(head->oPlantGroupRadius, distance + model->cullingRadius);
        plant = plant->oPlantNext;
    } while (plant != head);
    if (!items) return;

    // Sample without replacement, retaining the assignment and spent items on area revisits.
    do {
        u8 state = GET_BPARAM3(plant->oBehParams);
        if (state == 0) {
            state = random_u16() % members < items ? PLANT_STOCKED : PLANT_EMPTY;
            set_object_respawn_info_bits(plant, state);
            if (state == PLANT_STOCKED) items--;
        }
        if (state == PLANT_STOCKED) plant->oPlantItemModel = GET_BPARAM4(plant->oBehParams);
        members--;
        plant = plant->oPlantNext;
    } while (plant != head);

    first->oPlantHintCursor = head;
    first->oPlantHintTimer = (3 + random_u16() % 7) * 5;
}

Gfx *geo_cull_plant_groups(s32 context, UNUSED struct GraphNode *node, UNUSED void *matrix) {
    if (ACTOR_OCCLUSION_CULLING && context == GEO_CONTEXT_RENDER) {
        struct ObjectNode *list = &gObjectLists[OBJ_LIST_VEGETATION];
        for (struct ObjectNode *it = list->next; it != list; it = it->next) {
            struct Object *center = (struct Object *) it;
            if (!center->oPlantGroupRadius || it->gfx.areaIndex != gCurGraphNodeRoot->areaIndex) continue;
            s32 hidden = geo_sphere_is_occluded(&center->oPosVec, center->oPlantGroupRadius);
            if (hidden == !!(it->gfx.node.flags & GRAPH_RENDER_INVISIBLE)) continue;
            struct Object *plant = center;
            do {
                COND_BIT(hidden, plant->header.gfx.node.flags, GRAPH_RENDER_INVISIBLE);
                plant = plant->oPlantNext;
            } while (plant != center);
        }
    }
    return NULL;
}

static void emit_plant_hint_sparkles(struct Object *plant) {
    for (s32 i = 0; i < 6; i++) {
        struct Object *sparkle = try_to_spawn_object(0, 1.f, plant, MODEL_SPARKLES_ANIMATION, bhvPlantHintSparkle);
        if (!sparkle) break;

        // CoinGet01 emits from a spherical shell around the root, with an outward and an upward kick.
        s16 pitch = (s16) random_u16() / 2;
        s16 yaw = random_u16();
        Vec3f radial;
        vec3_set_dist_and_angle(gVec3fZero, radial, 1.f, pitch, yaw);
        f32 radius = 37.5f + 12.5f * random_float();
        obj_offset_local(plant, &sparkle->oPosVec, &plant->oPosVec, radial[0] * radius,
                         radial[1] * radius, radial[2] * radius);

        f32 moment = 1.f - 0.15f * random_float();
        for (s32 axis = 0; axis < 3; axis++) {
            (&sparkle->oVelVec)[axis] = 4.2f * radial[axis] + random_f32_around_zero(1.f);
        }
        sparkle->oVelY += 22.f;
        f32 speed = moment * (1.f + random_f32_around_zero(0.7f));
        vec3_scale(&sparkle->oVelVec, speed);
        sparkle->oGravity = -1.1f * moment;
        sparkle->oHintSparkleLife = (s32) (40.f - 20.f * random_float());
        sparkle->oHintSparkleScale = (100.f / 64.f) * (0.5f + random_float());
        sparkle->oFaceAngleRoll = 0x6000;
        sparkle->oAngleVelRoll = 491 * random_sign();
        sparkle->header.gfx.transformFlags |= GRAPH_OBJ_BILLBOARD_ROLL;
    }
}

void bhv_plant_hint_sparkle_loop(void) {
    s32 age = 2 * o->oTimer;
    f32 life = o->oHintSparkleLife;
    if (age + 1 >= life) {
        obj_mark_for_deletion(o);
        return;
    }
    // Apply Galaxy's gravity ramp and air resistance at 60 Hz in the plant's gravity frame.
    for (s32 tick = 0; tick < 2; tick++) {
        f32 gravity = MIN((age + tick) / (0.1084f * life), 1.f);
        o->oVelY += o->oGravity * gravity;
        vec3_scale(&o->oVelVec, 0.995f);
        obj_offset_local(o->parentObj, &o->oPosVec, &o->oPosVec, o->oVelX, o->oVelY, o->oVelZ);
    }
    o->oFaceAngleRoll += 2 * o->oAngleVelRoll;
    f32 t = (age + 1) / life;
    f32 shrink = MAX(0.f, (t - 0.3391f) / (1.f - 0.3391f));
    cur_obj_scale(o->oHintSparkleScale * (1.f - 0.9f * shrink));
}

static void hint_plant_group(struct Object *first) {
    struct Object *plant = first->oPlantHintCursor;
    do {
        if (plant->oPlantItemModel && plant->oAction == PLANT_WAIT) {
            plant->oAction = PLANT_HINT;
            plant->oTimer = 0;
            emit_plant_hint_sparkles(plant);
            first->oPlantHintCursor = plant->oPlantNext;
            break;
        }
        plant = plant->oPlantNext;
    } while (plant != first->oPlantHintCursor);
    first->oPlantHintTimer = 150;
}

s32 update_galaxy_vegetation(struct ObjectNode *list) {
    static Vec3f sRustlePos;
    struct Object *soundPlant = NULL;
    Vec3f center;
    f32 radius = 0.f;
    s32 count = 0;
    if (list->next == list) return 0;

    if (gMarioObject && !(gMarioState->action & ACT_FLAG_INTANGIBLE)) {
        Vec3f travel;
        vec3_diff(travel, gMarioState->pos, gMarioState->prevPos);
        f32 vertical = vec3_dot(travel, gMarioObject->gravityDir);
        // PlantGroup discards motion along gravity. The Wii threshold is 2 squared at 60 Hz.
        if (vec3_sumsq(travel) - sqr(vertical) >= 8.f) {
            obj_sphere_center(gMarioObject, gMarioState->pos, gMarioObject->hitboxOffset, center);
            radius = gMarioObject->hitboxRadius + 50.f;
        }
    }

    for (struct ObjectNode *node = list->next; node != list; node = node->next) {
        struct Object *plant = (struct Object *) node;
        count++;
        // Run ordinary spawn setup once. Roots keep their position and their sampled gravity frame.
        if (plant->curBhvCommand == plant->behavior) {
            gCurrentObject = plant;
            cur_obj_update();
            if (GET_BPARAM1(plant->oBehParams) && !plant->oPlantNext) init_plant_group(plant, list);
        }

        if (plant->oPlantHintTimer && --plant->oPlantHintTimer == 0) hint_plant_group(plant);
        if (radius && absf(center[1] - plant->oPosY) < radius) {
            Vec3f delta;
            vec3_diff(delta, center, &plant->oPosVec);
            if (vec3_sumsq(delta) < sqr(radius)) {
                soundPlant = plant;
                if (plant->oAction <= PLANT_WAIT || plant->oTimer >= 10) {
                    // Weak, middle and strong shakes advance 1, 2 and 3 source frames per game tick.
                    plant->oAction = CLAMP(plant->oAction + 1, PLANT_SHAKE_WEAK, PLANT_SHAKE_STRONG);
                    plant->oTimer = 0;
                    if (plant->oPlantItemModel) {
                        s32 dropped = plant->oPlantItemModel == MODEL_STAR_BIT
                                    ? obj_spawn_star_bits(plant, 1) : obj_spawn_galaxy_coin(plant, 0.f);
                        if (dropped) {
                            plant->oPlantItemModel = 0;
                            set_object_respawn_info_bits(plant, PLANT_EMPTY);
                        }
                    }
                }
            }
        }
        if (plant->oAction == PLANT_HINT) {
            vec3_sum(node->gfx.angle, &plant->oFaceAngleVec, sPlantHintShake[plant->oTimer]);
            if (++plant->oTimer == ARRAY_COUNT(sPlantHintShake)) {
                plant->oAction = PLANT_WAIT;
                vec3_copy(node->gfx.angle, &plant->oFaceAngleVec);
            }
        } else if (plant->oAction) {
            s32 frame = plant->oTimer++ * plant->oAction;
            if (frame >= (s32) ARRAY_COUNT(sPlantShake) - 1) {
                frame = ARRAY_COUNT(sPlantShake) - 1;
                plant->oAction = 0;
            }
            vec3_sum(node->gfx.angle, &plant->oFaceAngleVec, sPlantShake[frame]);
        } else {
            continue;
        }
        COND_BIT(plant->oAction != PLANT_WAIT, node->gfx.transformFlags, GRAPH_OBJ_DYNAMIC_POSE);
    }
    if (soundPlant) {
        // The mixer identifies a continuous sound by its position pointer.
        vec3_copy(sRustlePos, soundPlant->header.gfx.cameraToObject);
        play_sound(SOUND_OBJ_GALAXY_LEAVES_SWING, sRustlePos);
    }
    return count;
}
