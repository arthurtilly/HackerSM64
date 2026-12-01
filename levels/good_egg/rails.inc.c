// EggStarGalaxy rail 18, sampled at eighths of the flight and aimed at the garden landing pad.
static const Vec3s flyInPoints[] = {
    { -1777, -1889, 27114 },
    { -1672,  -493, 24179 },
    { -1647,   619, 21128 },
    { -1695,  1465, 17995 },
    { -1722,  1854, 14768 },
    { -1654,  1803, 11515 },
    { -1535,  1514,  8342 },
    { -1381,  1065,  5200 },
    { -1198,   488,  2158 },
};

// Layer A ScenarioStarter, CameraSetId 2.
static const struct RailCameraShot flyInShots[] = {
    { .type = CAM_TYPE_POINT_FIX, .eye = { -1612, 1642, 16158 }, .focus = { -1725, 1695, 18687 } },
    { .type = CAM_TYPE_OBJ_PARALLEL, .startFrame = 80, .eye = { 11, -826, -208 } },
    { .type = CAM_TYPE_EYEPOS_FIX, .startFrame = 160, .blendFrames = 30, .eye = { -1376, 1569, 5493 } },
};

const struct GalaxyFlyIn good_egg_fly_in = {
    .points = flyInPoints, .pointCount = ARRAY_COUNT(flyInPoints),
    .shots = flyInShots, .shotCount = ARRAY_COUNT(flyInShots),
    .loopFrame = 30, .endFrame = 140, .fallFrame = 165, .duration = 175,
};
