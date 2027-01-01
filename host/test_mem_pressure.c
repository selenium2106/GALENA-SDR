/* mem_pressure: registration, priority order, "nothing left to give" exhaustion.
 * Checks deltas per reclaim() call (reset the counters before each one) rather than
 * cumulative totals across the whole sequence -- easier to get right and to read. */
#include <stdio.h>
#include <string.h>
#include "mem_pressure.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); ++fails; } } while (0)

static bool s_a_has = true, s_b_has = true, s_c_has = true;
static int s_a_calls, s_b_calls, s_c_calls;
static bool shrink_a(void) { ++s_a_calls; if (!s_a_has) return false; s_a_has = false; return true; }
static bool shrink_b(void) { ++s_b_calls; if (!s_b_has) return false; s_b_has = false; return true; }
static bool shrink_c(void) { ++s_c_calls; if (!s_c_has) return false; s_c_has = false; return true; }
static void reset_calls(void) { s_a_calls = s_b_calls = s_c_calls = 0; }

int main(void)
{
    CHECK(!mem_pressure_reclaim(), "nothing registered yet: reclaim must return false");

    /* priority: lower goes first. Register out of order to make sure sorting, not
     * registration order, decides it. */
    mem_pressure_register("b", 5, shrink_b);
    mem_pressure_register("a", 0, shrink_a);
    mem_pressure_register("c", 10, shrink_c);

    reset_calls();
    CHECK(mem_pressure_reclaim(), "first reclaim should free something");
    CHECK(s_a_calls == 1 && s_b_calls == 0 && s_c_calls == 0, "lowest priority (a) tried first, others untouched (%d,%d,%d)", s_a_calls, s_b_calls, s_c_calls);
    CHECK(!s_a_has && s_b_has && s_c_has, "only a gave up its memory");

    reset_calls();
    CHECK(mem_pressure_reclaim(), "second reclaim: a has nothing left, should fall through to b");
    CHECK(s_a_calls == 1 && s_b_calls == 1 && s_c_calls == 0, "a asked again first (had nothing), then b freed (%d,%d,%d)", s_a_calls, s_b_calls, s_c_calls);
    CHECK(!s_b_has && s_c_has, "b gave up its memory, c untouched");

    reset_calls();
    CHECK(mem_pressure_reclaim(), "third reclaim: a and b are both empty now, falls through to c");
    CHECK(s_a_calls == 1 && s_b_calls == 1 && s_c_calls == 1, "a and b asked again first (had nothing), then c freed (%d,%d,%d)", s_a_calls, s_b_calls, s_c_calls);
    CHECK(!s_c_has, "c gave up its memory");

    reset_calls();
    CHECK(!mem_pressure_reclaim(), "fourth reclaim: nobody has anything left");
    CHECK(s_a_calls == 1 && s_b_calls == 1 && s_c_calls == 1, "every registered shrinker was asked once before giving up (%d,%d,%d)", s_a_calls, s_b_calls, s_c_calls);

    /* re-registering the same function updates its priority instead of adding a slot */
    s_a_has = true;
    mem_pressure_register("a (now last)", 99, shrink_a);
    reset_calls();
    CHECK(mem_pressure_reclaim(), "a has memory again after re-registering");
    CHECK(s_b_calls == 1 && s_c_calls == 1 && s_a_calls == 1, "b and c (still empty) tried before a, which moved to the back (%d,%d,%d)", s_a_calls, s_b_calls, s_c_calls);
    CHECK(!s_a_has, "a gave up its memory, last in line this time");

    printf(fails ? "mem_pressure: FAILED\n" : "mem_pressure: OK\n");
    return fails;
}
