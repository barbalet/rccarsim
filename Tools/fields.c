#include "RCPhysics.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    RCSim *g = rc_create();
    int failures = 0;
    puts("Three laps • ten cars • each factory build in grid position 1");
    puts("The time is the last finisher. Recoveries are for the selected car.");
    for (int k = 0; k < RC_TRACKS; k++) {
        for (int id = 0; id < RC_CARS; id++) {
            rc_start(g, rc_factory(id), k, 3);
            int bad = 0;
            float peak[3] = {0};
            int when[3] = {0};
            for (int t = 0; t < RC_HZ * 180; t++) {
                rc_tick(g, (RCInput){0});
                RCEvent e = rc_event(g);
                for (int i = 0; i < e.count; i++) {
                    RCState s = rc_state(g, i);
                    if (!isfinite(s.speed) || s.speed > 26 || !isfinite(s.gap) || fabsf(s.gap) > 2)
                        bad++;
                }
                for (int a = 0; a < e.count; a++)
                    for (int b = a + 1; b < e.count; b++)
                        if (rc_overlap(g, a, b) > 0) {
                            if (!bad)
                                fprintf(stderr, "model %d track %d tick %d remaining overlap %d x %d\n", id,
                                        k, t + 1, a, b);
                            bad++;
                        }
                for (int j = 0; j < rc_loose_count(g); j++) {
                    RCLoose p = rc_loose(g, j);
                    if (!isfinite(p.position.x + p.position.y + p.position.z + p.velocity.x + p.velocity.y +
                                  p.velocity.z + p.omega.x + p.omega.y + p.omega.z) ||
                        p.mass <= 0)
                        bad++;
                    for (int n = 0; n < rc_loose_hits(g); n++) {
                        RCLooseHit hit = rc_loose_hit(g, n);
                        if (hit.id != p.id || hit.driver == p.owner)
                            continue;
                        RCVec v = hit.impulseOnCar;
                        float impulse = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
                        if (impulse > peak[p.kind]) {
                            peak[p.kind] = impulse;
                            when[p.kind] = t + 1;
                        }
                    }
                }
                if (e.phase == 2)
                    break;
            }
            RCEvent e = rc_event(g);
            int valid = e.phase == 2 && !bad;
            for (int i = 0; i < e.count; i++)
                if (rc_state(g, i).lap != 3 || !rc_state(g, i).done)
                    valid = 0;
            failures += !valid;
            printf("model %2d track %d   secondary N s at tick   wheel %8.5f %6d   shard %8.5f %6d   panel "
                   "%8.5f %6d   ",
                   id, k, peak[0], when[0], peak[1], when[1], peak[2], when[2]);
            printf("%s  %-12s  %6.2f s  %2d recoveries  %d anomalous samples  %s\n", rc_course(g).country,
                   rc_car(g, 0).name, e.clock, rc_state(g, 0).recoveries, bad, valid ? "PASS" : "FAIL");
            fflush(stdout);
        }
    }
    rc_free(g);
    return failures;
}
