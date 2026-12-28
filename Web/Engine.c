#include "RCPhysics.h"
#include <stddef.h>
#include <string.h>
// A narrow, version-independent ABI. No C struct layout is assumed by JS.
static RCSim *sim;
static RCCar builds[RC_CARS];
static float buffer[540];
static int ids[RC_DRIVERS];
#define EX(name) __attribute__((export_name(name)))
EX("init") void init(void) {
    if (!sim)
        sim = rc_create();
    for (int i = 0; i < RC_CARS; i++)
        builds[i] = rc_factory(i);
}
EX("start") void start(int car, int course, int mode) {
    rc_start(sim, builds[car], course, mode);
    for (int i = 0; i < rc_event(sim).count; i++) {
        for (int n = 0; n < RC_CARS; n++)
            if (!strcmp(builds[n].name, rc_car(sim, i).name))
                ids[i] = n;
    }
}
EX("tune") float tune(int id, int key, int change) {
    if (key < 0) {
        builds[id] = rc_factory(id);
        return 0;
    }
    if (change)
        rc_set(&builds[id], key, rc_get(builds[id], key) + rc_setting(key).step * change);
    return rc_get(builds[id], key);
}
EX("next") void next(void) { rc_next(sim); }
EX("recover") void recover(void) { rc_recover(sim, 0); }
EX("step") void step(int n, float steer, float power, float brake, int assist) {
    while (n-- > 0) {
        RCInput in = {steer, power, brake};
        RCState s = rc_state(sim, 0);
        in.steer /= 1 + .016f * s.speed * s.speed;
        if (power < 0 &&
            s.velocity.x * s.basis.f.x + s.velocity.y * s.basis.f.y + s.velocity.z * s.basis.f.z > .3f) {
            in.brake = 1;
            in.power = 0;
        }
        if (assist) {
            RCInput ai = rc_pilot(sim, 0);
            if (!steer)
                in.steer = ai.steer;
            if (power > 0) {
                if (in.power > ai.power)
                    in.power = ai.power;
                if (in.brake < ai.brake)
                    in.brake = ai.brake;
            }
        }
        rc_tick(sim, in);
    }
}
static void put(float *a, RCVec v) {
    a[0] = v.x;
    a[1] = v.y;
    a[2] = v.z;
}
EX("snapshot") float *snapshot(void) {
    RCEvent e = rc_event(sim);
    float event[] = {e.phase, e.clock, e.countdown,  e.count,    e.target, e.leg,
                     e.legs,  e.limit, e.collisions, e.barriers, e.winner};
    memcpy(buffer, event, sizeof(event));
    for (int i = 0; i < e.count; i++) {
        float *a = buffer + 12 + 52 * i;
        RCState s = rc_state(sim, i);
        RCCar c = rc_car(sim, i);
        float first[] = {ids[i],        c.paint,  s.rank,          s.lap,      s.speed,
                         s.best,        s.finish, s.recoveries,    s.impact,   s.gap,
                         s.distance,    s.done,   s.volts,         s.motorRPM, s.input.power,
                         s.input.brake, s.triple, rc_score(sim, i)};
        memcpy(a, first, sizeof(first));
        put(a + 18, s.position);
        put(a + 21, s.basis.f);
        put(a + 24, s.basis.u);
        put(a + 27, s.basis.r);
        for (int j = 0; j < 4; j++) {
            RCWheel w = rc_wheel(sim, i, j);
            float *q = a + 30 + j * 5;
            q[0] = w.spin;
            q[1] = w.angle;
            q[2] = w.camber;
            q[3] = w.travel;
            q[4] = w.normal;
        }
        a[50] = s.airTime;
        a[51] = s.offset;
    }
    return buffer;
}
EX("road") float *road(float distance) {
    RCRoad a = rc_road(sim, distance);
    put(buffer, a.center);
    put(buffer + 3, a.forward);
    put(buffer + 6, a.normal);
    put(buffer + 9, a.right);
    buffer[12] = a.bank;
    return buffer;
}
EX("incidentCount") int count(void) { return rc_incident_count(sim); }
EX("incident") float *incident(int n) {
    RCIncident a = rc_incident(sim, n);
    buffer[0] = a.time + 3;
    buffer[1] = a.kind;
    buffer[2] = a.first;
    buffer[3] = a.second;
    buffer[4] = a.speed;
    buffer[5] = a.partA;
    buffer[6] = a.partB;
    buffer[7] = a.impulse;
    put(buffer + 8, a.point);
    return buffer;
}
EX("spec") float *spec(int index) {
    RCCar c = builds[index];
    float a[] = {c.mass,        c.cg,     c.base,   c.front, c.axle,      c.radius,
                 c.frontRadius, c.height, c.length, c.width, rc_ratio(c), rc_kv(c.motor)};
    memcpy(buffer, a, sizeof(a));
    return buffer;
}
EX("audit") float audit(int ticks) {
    float worst = 0;
    for (int n = 0; n < ticks; n++) {
        rc_tick(sim, (RCInput){0});
        if (rc_event(sim).phase == 2)
            break;
        for (int i = 0; i < RC_DRIVERS; i++)
            if (!rc_state(sim, i).done)
                for (int j = i + 1; j < RC_DRIVERS; j++)
                    if (!rc_state(sim, j).done) {
                        float q = rc_overlap(sim, i, j);
                        if (q > worst)
                            worst = q;
                    }
    }
    return worst;
}
