/* mem_pressure.h — ask an optional, already-running feature to give back the heap it
 * is holding, when something else needs more than is currently free.
 *
 * This firmware has no MMU and no process model: everything shares one heap, so there
 * is no general way to "evict an app" the way Android can. What we do have is a
 * handful of features that are optional next to whatever the radio is doing right now
 * (today: the neural NR model, ap_hn_t, 47 KB) and that can be told to step aside.
 * Decoders themselves don't need this: start_decoder() already stops every other
 * decoder before the next one starts, so they never compete with each other for heap —
 * only with something orthogonal to the decoder, like NR.
 *
 * Nothing here allocates or frees memory itself. Each registered shrinker owns that:
 * it frees its own block (and tells the user, if that matters to it) when asked, and
 * reports whether it actually had something to give. */
#ifndef MEM_PRESSURE_H
#define MEM_PRESSURE_H
#include <stdbool.h>

/* true: freed something, worth retrying the allocation that failed.
 * false: nothing left to give (already off, or not safe to free right now). */
typedef bool (*mem_shrink_fn)(void);

#define MEM_PRESSURE_MAX 4

/* priority: lower goes first. Safe to call again for the same shrink function (e.g.
 * from more than one boot path); a second call just updates its priority. Silently
 * ignored if the registry is full -- sized for this firmware's own known shrinkers. */
void mem_pressure_register(const char *name, int priority, mem_shrink_fn shrink);

/* Tries each registered shrinker once, lowest priority first, stopping as soon as one
 * frees something. Returns true then (the caller should retry its allocation and call
 * this again if it still fails, to move on to the next one), or false once none of
 * them had anything left to give. */
bool mem_pressure_reclaim(void);
#endif
