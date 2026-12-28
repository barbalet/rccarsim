#include "RCPhysics.h"
#include <stddef.h>
#include <math.h>
#include <string.h>
// A narrow, version-independent ABI. No C struct layout is assumed by JS.
static RCSim *sim;
static RCCar builds[RC_CARS];
enum { STRIDE = 59 };
enum { DAMAGE = 12 + RC_DRIVERS * STRIDE, DEBRIS = DAMAGE + 2 * RC_DRIVERS };
static float buffer[DEBRIS + 16 * RC_LOOSE_MAX];
static int32_t archive[RC_SAVE_WORDS];
static int ids[RC_DRIVERS];
#define EX(name) __attribute__((export_name(name)))
EX("init") void init(void) {
    if (!sim)
        sim = rc_create();
    for (int i = 0; i < RC_CARS; i++)
        builds[i] = rc_factory(i);
}
EX("credits") int credits(void) { return rc_credits(sim); }
EX("revision") int revision(void) { return rc_revision(sim); }
EX("torn") int torn(int model) { return rc_torn(sim, model); }
EX("needed") int needed(int model) { return rc_needed(sim, model); }
EX("recordLength") int recordLength(void) { return RC_SAVE_WORDS; }
EX("save") int32_t *save(void) {
    rc_save(sim, archive);
    return archive;
}
EX("load") int load(void) { return rc_load(sim, archive); }
EX("stock") float *stock(int car, int corner, int part) {
    RCPart p = rc_part(sim, car, corner, part);
    float a[] = {p.fitted, p.broken, p.nylon, p.alloy, p.price, p.upgrade};
    memcpy(buffer, a, sizeof(a));
    return buffer;
}
EX("trade") int trade(int car, int corner, int part, int metal, int spare) {
    return rc_trade(sim, car, corner, part, metal, spare);
}
EX("start") int start(int car, int course, int mode, int owned) {
    if (owned) {
        if (!rc_start_owned(sim, car, builds[car], course, mode))
            return 0;
    } else
        rc_start(sim, rc_owned(sim, car, builds[car]), course, mode);
    for (int i = 0; i < rc_event(sim).count; i++) {
        for (int n = 0; n < RC_CARS; n++)
            if (!strcmp(builds[n].name, rc_car(sim, i).name))
                ids[i] = n;
    }
    return 1;
}
EX("tune") float tune(int id, int key, int change) {
    if (key < 0) {
        builds[id] = rc_factory(id);
        return 0;
    }
    if (key >= 22)
        return 0;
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
// Replay candidates include both release loads and impulses to other
// cars. Return the strongest one per step, separately from the race log.
EX("breakEvent") float *breakEvent(void) {
    float best = 0;
    int driver = -1, serial = 0;
    for (int j = 0; j < rc_loose_count(sim); j++) {
        RCLoose p = rc_loose(sim, j);
        if (p.age == 0 && p.releaseImpulse > best) {
            best = p.releaseImpulse;
            driver = p.owner;
            serial = -p.id;
        }
        for (int i = 0; i < rc_loose_hits(sim); i++) {
            RCLooseHit h = rc_loose_hit(sim, i);
            if (h.id != p.id || h.driver == p.owner)
                continue;
            RCVec v = h.impulseOnCar;
            float force = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
            if (force > best) {
                best = force;
                driver = h.driver;
                serial = p.id;
            }
        }
    }
    if (driver < 0)
        return NULL;
    buffer[0] = driver;
    buffer[1] = best;
    buffer[2] = serial;
    return buffer;
}
EX("snapshot") float *snapshot(void) {
    RCEvent e = rc_event(sim);
    float event[] = {e.phase, e.clock, e.countdown,  e.count,    e.target, e.leg,
                     e.legs,  e.limit, e.collisions, e.barriers, e.winner, rc_loose_count(sim)};
    memcpy(buffer, event, sizeof(event));
    for (int i = 0; i < e.count; i++) {
        float *a = buffer + 12 + STRIDE * i;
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
            a[52 + j] = w.damage.failed;
        }
        a[50] = s.airTime;
        a[51] = s.offset;
        a[56] = c.fittings;
        buffer[DAMAGE + 2 * i] = s.lost;
        buffer[DAMAGE + 2 * i + 1] = s.torn;
        a[57] = s.service;
        a[58] = s.repairs;
    }
    for (int i = 0; i < rc_loose_count(sim); i++) {
        RCLoose p = rc_loose(sim, i);
        float *q = buffer + DEBRIS + 16 * i;
        q[0] = p.owner;
        q[1] = p.kind;
        q[2] = p.corner;
        q[3] = p.part;
        put(q + 4, p.position);
        put(q + 7, p.basis.f);
        put(q + 10, p.basis.u);
        put(q + 13, p.basis.r);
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
