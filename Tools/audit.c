#include "RCPhysics.h"
#include <math.h>
#include <stdio.h>
int main(void) {
    RCSim *g = rc_create();
    int failures = 0;
    for (int k = 0; k < 3; k++) {
        rc_start(g, rc_factory(0), k, 3);
        float worst = 0;
        int overlaps = 0, wheels = 0, frame = 0;
        long pairs = 0;
        for (int n = 0; n < 180 * 600; n++) {
            rc_tick(g, (RCInput){0});
            if (rc_event(g).phase == 2)
                break;
            for (int i = 0; i < 10; i++)
                if (!rc_state(g, i).done && rc_state(g, i).service == 0)
                    for (int j = i + 1; j < 10; j++)
                        if (!rc_state(g, j).done && rc_state(g, j).service == 0) {
                            float q = rc_overlap(g, i, j);
                            pairs++;
                            if (q > 0)
                                overlaps++;
                            if (q > worst) {
                                worst = q;
                                frame = n;
                            }
                        }
        }
        for (int n = 0; n < rc_incident_count(g); n++) {
            RCIncident h = rc_incident(g, n);
            wheels += (h.kind == 0 && h.partA < 4 && h.partB < 4);
        }
        if (overlaps || rc_event(g).phase != 2 || !wheels)
            failures++;
        printf("%s  %ld active pair checks, %d remaining overlaps, maximum %.6f mm, %d wheel-to-wheel "
               "events\n",
               rc_course(g).name, pairs, overlaps, worst * 1000, wheels);
        if (worst > 0)
            printf("Worst overlap on tick %d\n", frame);
    }
    rc_free(g);
    return failures;
}
