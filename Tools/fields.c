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
            for (int t = 0; t < RC_HZ * 180; t++) {
                rc_tick(g, (RCInput){0});
                RCEvent e = rc_event(g);
                for (int i = 0; i < e.count; i++) {
                    RCState s = rc_state(g, i);
                    if (!isfinite(s.speed) || s.speed > 26 || !isfinite(s.gap) || fabsf(s.gap) > 2) bad++;
                }
                if (e.phase == 2) break;
            }
            RCEvent e = rc_event(g);
            int valid = e.phase == 2 && !bad;
            for (int i = 0; i < e.count; i++)
                if (rc_state(g,i).lap != 3 || !rc_state(g,i).done) valid = 0;
            failures += !valid;
            printf("%s  %-12s  %6.2f s  %2d recoveries  %d anomalous samples  %s\n",
                   rc_course(g).country,rc_car(g,0).name,e.clock,rc_state(g,0).recoveries,bad,valid?"PASS":"FAIL");
        }
    }
    rc_free(g);
    return failures;
}
