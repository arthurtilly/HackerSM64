#ifndef GALAXY_VEGETATION_GEO_H
#define GALAXY_VEGETATION_GEO_H

extern const GeoLayout galaxy_cut_bush_geo[];
extern const GeoLayout galaxy_flower_geo[];
extern const GeoLayout galaxy_flower_blue_geo[];
Gfx *geo_cull_plant_groups(s32 context, struct GraphNode *node, void *matrix);

extern Gfx galaxy_vegetation_begin[];
extern Gfx galaxy_vegetation_end[];

extern Gfx galaxy_cut_bush_dl[];
extern Gfx galaxy_flower_dl[];
extern Gfx galaxy_flower_blue_dl[];

#endif
