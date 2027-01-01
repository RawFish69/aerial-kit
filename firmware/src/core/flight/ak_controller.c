#include "ak_controller.h"

/* The names `ctrl_active` selects, in the order ak_ctrl_id_t numbers them. */
static const char *const names[AK_CTRL_FAMILIES] = {
    "pid",
    "lqr",
    "mpc",
    "rl",
};

const char *ak_ctrl_name(uint32_t id)
{
    return id < (uint32_t)AK_CTRL_FAMILIES ? names[id] : "unknown";
}

int ak_ctrl_built(uint32_t id)
{
    /* The PID is the only family this build carries. */
    return id == (uint32_t)AK_CTRL_PID;
}
