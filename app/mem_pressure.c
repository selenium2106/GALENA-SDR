#include "mem_pressure.h"
#include <stddef.h>

typedef struct { const char *name; int priority; mem_shrink_fn shrink; bool used; } slot_t;
static slot_t s_slots[MEM_PRESSURE_MAX];

void mem_pressure_register(const char *name, int priority, mem_shrink_fn shrink)
{
    for (int i = 0; i < MEM_PRESSURE_MAX; ++i)
        if (s_slots[i].used && s_slots[i].shrink == shrink) { s_slots[i].name = name; s_slots[i].priority = priority; return; }
    for (int i = 0; i < MEM_PRESSURE_MAX; ++i)
        if (!s_slots[i].used) { s_slots[i] = (slot_t){ name, priority, shrink, true }; return; }
}

bool mem_pressure_reclaim(void)
{
    bool tried[MEM_PRESSURE_MAX] = { 0 };
    for (;;) {
        int best = -1;
        for (int i = 0; i < MEM_PRESSURE_MAX; ++i)
            if (s_slots[i].used && !tried[i] && (best < 0 || s_slots[i].priority < s_slots[best].priority)) best = i;
        if (best < 0) return false;
        tried[best] = true;
        if (s_slots[best].shrink()) return true;
    }
}
