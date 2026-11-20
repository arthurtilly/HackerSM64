// moat_drainer.inc.c

void bhv_invisible_objects_under_bridge_init(void) {
#ifdef UNLOCK_ALL
    if (TRUE) {
#else
    if (save_file_get_flags() & SAVE_FLAG_MOAT_DRAINED) {
#endif
        gEnvironmentRegions->boxes[0].height = -800;
        gEnvironmentRegions->boxes[1].height = -800;
    }
}
