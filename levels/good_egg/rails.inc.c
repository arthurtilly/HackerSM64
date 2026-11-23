// EggStarGalaxy, CommonPath_ID 18 (point table 11), transformed into garden coordinates.
enum { GARDEN_RAIL_FLY_IN = 18 };

static const struct ZoneRailPoint flyInPoints[] = {
    { .pos = { -1777.42603f, -1889.10742f, 27114.4082f } },
    {
        .pos = { -1702.04187f, 1517.4707f, 17755.7773f },
        .incoming = { 160.503952f, -1197.25879f, 5547.76074f },
        .outgoing = { -160.499084f, 1197.25879f, -5547.75586f },
    },
    { .pos = { -1203.11975f, 493.066406f, 1972.54382f } },
};

static const struct ZoneRail rails[] = {
    ZONE_RAIL(GARDEN_RAIL_FLY_IN, flyInPoints),
};
