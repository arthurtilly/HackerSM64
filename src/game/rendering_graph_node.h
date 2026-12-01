#ifndef RENDERING_GRAPH_NODE_H
#define RENDERING_GRAPH_NODE_H

#include <PR/ultratypes.h>

#include "engine/graph_node.h"

extern struct GraphNodeRoot        *gCurGraphNodeRoot;
extern struct GraphNodeMasterList  *gCurGraphNodeMasterList;
extern struct GraphNodePerspective *gCurGraphNodeCamFrustum;
extern struct GraphNodeCamera      *gCurGraphNodeCamera;
extern struct GraphNodeObject      *gCurGraphNodeObject;
extern struct GraphNodeHeldObject  *gCurGraphNodeHeldObject;
extern const Color *gCurActorLight;
// The CPU reads the material descriptor. The RSP reads its lists and the submitted geometry.
void geo_append_material(const Gfx *displayList, s32 layer, const struct GeoMaterial *material, RGBA32 envColor);
void geo_reset_occlusion(void);
s32 geo_sphere_is_occluded(const Vec3f center, f32 radius);
extern LookAt *gCurLookAt;
#define gCurGraphNodeObjectNode ((struct Object *)gCurGraphNodeObject)
extern u16 gAreaUpdateCounter;
extern Vec3f globalLightDirection;
extern Mat4 gSkyboxTransform; // Sky mesh to area coordinates, including camera parallax.

// Plane used to reflect Mario, Lakitu, and their shadows in the castle mirror.
#define CASTLE_MIRROR_X 4331.53f

struct LayerRenderMode {
    u32 cycle1, cycle2;
};
extern const struct LayerRenderMode gLayerRenderModes[LAYER_COUNT][2];

void geo_process_node_and_siblings(struct GraphNode *firstNode);
f32 get_dist_from_camera(const Vec3f pos);
void geo_process_root(struct GraphNodeRoot *node, Vp *b, Vp *c, s32 clearColor);

#endif // RENDERING_GRAPH_NODE_H
