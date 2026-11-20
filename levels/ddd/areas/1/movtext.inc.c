static Movtex ddd_entry_water[] = {
    MOV_TEX_INIT_LOAD(    2),
    MOV_TEX_ROT_SPEED(   20), // entry pool
    MOV_TEX_ROT_SCALE(   20),
    MOV_TEX_4_BOX_TRIS(-7167, -4095),
    MOV_TEX_4_BOX_TRIS(-7167,  4096),
    MOV_TEX_4_BOX_TRIS( 1024,  4096),
    MOV_TEX_4_BOX_TRIS( 1024, -4095),
    MOV_TEX_ROT(     ROTATE_CLOCKWISE),
    MOV_TEX_ALPHA(    0xA0),
    MOV_TEX_DEFINE(  TEXTURE_WATER),
    MOV_TEX_END(),
    MOV_TEX_ROT_SPEED(    0), // connecting tunnel
    MOV_TEX_ROT_SCALE(    5),
    MOV_TEX_4_BOX_TRIS( 2048,  -768),
    MOV_TEX_4_BOX_TRIS( 2048,   768),
    MOV_TEX_4_BOX_TRIS( 6144,   768),
    MOV_TEX_4_BOX_TRIS( 6144,  -768),
    MOV_TEX_ROT(     ROTATE_CLOCKWISE),
    MOV_TEX_ALPHA(    0xA0),
    MOV_TEX_DEFINE(  TEXTURE_WATER),
    MOV_TEX_END(),
};

static Movtex ddd_dock_water[] = {
    MOV_TEX_INIT_LOAD(    1),
    MOV_TEX_ROT_SPEED(   20),
    MOV_TEX_ROT_SCALE(   20),
    MOV_TEX_4_BOX_TRIS( 8192, -5119),
    MOV_TEX_4_BOX_TRIS( 8192,  7168),
    MOV_TEX_4_BOX_TRIS(16384,  7168),
    MOV_TEX_4_BOX_TRIS(16384, -5119),
    MOV_TEX_ROT(     ROTATE_CLOCKWISE),
    MOV_TEX_ALPHA(    0xA0),
    MOV_TEX_DEFINE(  TEXTURE_WATER),
    MOV_TEX_END(),
};

const struct MovtexQuadCollection ddd_movtex_water[] = {
    {0, ddd_entry_water},
    {1, ddd_dock_water},
    {-1, NULL},
};
