#include "Internal.h"
#include <stdlib.h>

RCSim *rc_create(void) {
    RCSim *g = calloc(1, sizeof(RCSim));
    if (g) {
        g->owner = -1;
        g->credits = 180;
    }
    return g;
}
void rc_free(RCSim *g) {
    if (g)
        free(g->log);
    free(g);
}
void appendIncident(RCSim *g, RCIncident event) {
    if (g->incidentCount == g->logCapacity) {
        int capacity = g->logCapacity ? 2 * g->logCapacity : 512;
        RCIncident *log = realloc(g->log, sizeof(*log) * capacity);
        if (!log)
            return;
        g->log = log;
        g->logCapacity = capacity;
    }
    g->log[g->incidentCount++] = event;
}
RCState rc_state(const RCSim *g, int i) { return g->drivers[i].state; }
RCWheel rc_wheel(const RCSim *g, int i, int j) { return g->drivers[i].w[j]; }
RCCar rc_car(const RCSim *g, int i) { return g->drivers[i].car; }
RCEvent rc_event(const RCSim *g) { return g->event; }
int rc_score(const RCSim *g, int i) { return g->drivers[i].points; }

RCVec rc_step_normal(const RCSim *g, int index) { return g->impactAxis[index]; }
int rc_step_impulse_count(const RCSim *g) { return g->impulseCount; }
RCIncident rc_step_impulse(const RCSim *g, int index) {
    RCIncident result = g->impulses[index];
    result.impulse = len(result.impulseOnSecond);
    return result;
}
int rc_incident_count(const RCSim *g) { return g->incidentCount; }
RCIncident rc_incident(const RCSim *g, int index) { return g->log[index]; }
static void logEvent(RCSim *g, int kind, int i, int j, float speed) {
    appendIncident(g,
                   (RCIncident){g->event.clock, g->drivers[i].s, speed, kind, i, j, -1, -1, 0, {0}, {0}});
}
void rc_place(RCSim *g, int i, float distance, float offset, float lift, float speed) {
    Driver *d = &g->drivers[i];
    RCState *s = &d->state;
    RCCar c = d->car;
    RCRoad a = rc_road(g, distance);
    s->basis = (RCBasis){a.forward, a.normal, a.right};
    s->position = madd(madd(a.center, a.right, offset), a.normal, c.cg + lift);
    s->velocity = mul(a.forward, speed);
    s->speed = speed;
    s->omega = vec(0, 0, 0);
    s->steer = 0;
    memset(d->q, 0, sizeof(d->q));
    d->onCourse = 0;
    memset(d->strikes, 0, sizeof(d->strikes));
    memset(d->skin, 0, sizeof(d->skin));
    d->fractureWork = 0;
    d->stuck = 0;
    d->s = s->distance = a.s;
    s->gap = c.cg + lift;
    s->offset = offset;
    for (int j = 0; j < 4; j++) {
        float r = j < 2 ? c.frontRadius : c.radius;
        d->omega[j] = speed / r;
        V base = vec(c.base * ((j < 2 ? 1 : 0) - c.front), r - c.cg, (j % 2 ? 1 : -1) * c.axle * .5f);
        // A marshal may right a car but cannot repair broken parts.
        RCDamage damage = d->w[j].damage;
        d->w[j] = (RCWheel){.damage = damage,
                            .angle = damage.toe,
                            .camber = damage.lean,
                            .hub = add(s->position, world(s->basis, base)),
                            .rpm = d->omega[j] * 9.549297f};
    }
    rebuild(d);
}
static int rejoin(RCSim *g, int i) {
    Driver *d = &g->drivers[i];
    // Find a clear marshal position. Never grant collision immunity or
    // add distance when a car rejoins traffic.
    // A stopped car cannot support itself on the wall. Roll progress back
    // to the approach so it has room to accelerate before banking.
    float runup = 0;
    if (fabsf(rc_road(g, d->s).bank) > .20f) {
        while (runup < g->track.length && fabsf(rc_road(g, d->s - runup).bank) > .02f)
            runup += .25f;
        runup += 5;
    }
    for (int attempt = 0; attempt < 30; attempt++) {
        float back = runup + .7f * (attempt / 3), offset = ((attempt + 1) % 3 - 1) * .59f;
        RCRoad road = rc_road(g, d->s - back);
        V p = madd(road.center, road.right, offset);
        int clear = 1;
        for (int k = 0; k < g->event.count; k++) {
            Driver *other = g->drivers + k;
            if (k == i || !active(other))
                continue;
            V delta = sub(p, other->state.position), v = other->state.velocity;
            // A clear point now can be in the path of a very fast car.
            // Test closest approach over the first quarter second as well.
            float t = clamp(dot(delta, v) / fmaxf(.001f, dot(v, v)), 0, .25f);
            if (len(delta) < .63f || len(madd(delta, v, -t)) < .47f)
                clear = 0;
        }
        // Never put a car down on a released part. Include the full
        // car diagonal and the part's own maximum projected span.
        for (int k = 0; clear && k < g->looseCount; k++) {
            RCLoose q = g->loose[k].body;
            if (len(sub(p, q.position)) < .60f * d->car.length + len(q.half))
                clear = 0;
        }
        if (clear) {
            d->progress -= back;
            rc_place(g, i, d->s - back, offset, .02f, 0);
            return 1;
        }
    }
    return 0;
}
void rc_recover(RCSim *g, int i) {
    Driver *d = &g->drivers[i];
    if (!active(d))
        return;
    float speed = d->state.speed;
    if (rejoin(g, i)) {
        d->state.recoveries++;
        logEvent(g, 2, i, -1, speed);
    }
}

// A damaged car runs briefly on its remaining links. A marshal then
// takes it off the course. Time continues while the corner is replaced.
static void service(RCSim *g, int i) {
    Driver *d = &g->drivers[i];
    RCState *s = &d->state;
    if (s->service > 0) {
        s->time = g->event.clock - d->lastGate;
        if (i == 0 && g->owner >= 0 && rc_needed(g, g->owner))
            return;
        s->service -= STEP;
        if (s->service > 0)
            return;
        if (!rejoin(g, i)) {
            s->service = STEP;
            return;
        }
        if (i == 0 && g->owner >= 0)
            d->car = rc_owned(g, g->owner, d->car);
        s->repairs++;
        d->car.mass = d->initialMass;
        d->debit = vec(0, 0, 0);
        s->lost = s->torn = 0;
        s->service = d->damagedTime = 0;
        for (int k = 0; k < 4; k++) {
            RCWheel *w = &d->w[k];
            if (!w->damage.failed)
                continue;
            w->damage = (RCDamage){0};
            w->angle = w->camber = d->flex[k] = d->skew[k] = 0;
        }
        rebuild(d);
        return;
    }
    int corners = s->torn != 0;
    for (int k = 0; k < 4; k++)
        corners += d->w[k].damage.failed != 0;
    if (!corners)
        return;
    d->damagedTime += STEP;
    if (d->damagedTime >= 1.8f) {
        s->service = 6 + 1.5f * corners;
        if (i == 0 && g->owner >= 0)
            useSpares(g);
        s->velocity = s->omega = vec(0, 0, 0);
        s->speed = s->impact = 0;
        s->contacts = 0;
        for (int k = 0; k < 4; k++)
            d->w[k].normal = 0;
    }
}
static void grid(RCSim *g) {
    RCEvent *e = &g->event;
    e->clock = 0;
    e->phase = e->count == 1 ? 1 : 0;
    e->countdown = e->count == 1 ? 0 : 3;
    g->impulseCount = g->incidentCount = 0;
    g->looseSerial = g->looseCount = g->looseHitCount = 0;
    e->wheelHits = e->collisions = e->barriers = 0;
    memset(g->lastTouch, 0, sizeof(g->lastTouch));
    e->winner = -1;
    g->tick = 0;
    memset(g->cooldown, 0, sizeof(g->cooldown));
    for (int i = 0; i < e->count; i++) {
        Driver *d = &g->drivers[i];
        int points = d->points;
        RCCar car = d->car;
        if (d->initialMass > 0)
            car.mass = d->initialMass;
        *d = (Driver){.car = car,
                      .initialMass = car.mass,
                      .points = points,
                      .state = {.charge = 1, .volts = 8.4f, .temperature = 22, .rank = i + 1}};
        float start = 3 - (i / 2) * .81f - (i % 2) * .33f;
        float lane = e->count == 1 ? 0 : (i % 2 ? .31f : -.31f);
        if (e->count > RC_DRIVERS) {
            start = 3 - (i / 5) * .85f;
            lane = (i % 5 - 2) * .48f;
        }
        rc_place(g, i, start, lane, 0, 0);
        d->progress = start - 3;
    }
}
void rc_start(RCSim *g, RCCar car, int region, int mode) {
    g->owner = -1;
    make_track(g, region);
    RCEvent e = {.mode = mode, .count = RC_DRIVERS, .legs = 1, .target = 3, .leg = 1};
    if (mode == 0) {
        e.count = 1;
        e.target = 0;
    }
    if (mode == 2) {
        if (region == 0) {
            e.limit = 360;
            e.target = 0;
        }
        if (region == 1)
            e.legs = 3;
        if (region == 2) {
            e.count = 1;
            e.limit = 300;
            e.target = 0;
        }
    }
    g->event = e;
    const int entries[3][9] = {
        {1, 6, 5, 7, 3, 11, 2, 4, 8}, {2, 4, 1, 11, 5, 8, 6, 7, 10}, {8, 9, 10, 4, 11, 1, 2, 7, 5}};
    const int colors[] = {0xff4d34, 0x37cdff, 0xffb51b, 0xe972fb, 0xecf1ff,
                          0x28f398, 0x746bff, 0xff77a2, 0x08a5b4, 0xd5fb40};
    int next = 0;
    for (int i = 0; i < e.count; i++) {
        RCCar c = i ? rc_factory(entries[region][i - 1]) : car;
        if (i) {
            if (c.name == car.name)
                c = rc_factory(region == 0 ? 10 : region == 1 ? 9 : 3);
            while (colors[next] == car.paint)
                next++;
            c.paint = colors[next++];
            if (region != 0 && c.tire == 1)
                c.tire = 0;
        }
        g->drivers[i] = (Driver){.car = c};
    }
    grid(g);
}
void rc_start_hundred(RCSim *g) {
    g->owner = -1;
    make_track(g, 0);
    g->event = (RCEvent){.mode = 3, .count = RC_MAX_DRIVERS, .legs = 1, .target = 3, .leg = 1};
    for (int i = 0; i < g->event.count; i++)
        g->drivers[i] = (Driver){.car = rc_factory(i % RC_CARS)};
    grid(g);
}
void rc_next(RCSim *g) {
    if (g->event.phase == 2 && g->event.leg < g->event.legs) {
        if (g->owner >= 0) {
            if (rc_needed(g, g->owner))
                return;
            g->drivers[0].car = rc_owned(g, g->owner, g->drivers[0].car);
        }
        g->event.leg++;
        grid(g);
    }
}
RCInput rc_pilot(const RCSim *g, int i) {
    const Driver *d = &g->drivers[i];
    RCState s = d->state;
    RCCar c = d->car;
    RCRoad a = rc_road(g, d->s);
    float v = fmaxf(0, dot(s.velocity, a.forward)), lane = ((i % 3) - 1) * .19f;
    if (g->region == 1 && d->s > 12 && d->s < 34)
        lane = 0;
    float mu = grip(c, g->track.dirt);
    int dense = g->event.count > RC_DRIVERS;
    if (dense)
        lane = (i % 5 - 2) * .45f;
    float speed = 10.7f - .31f * (dense ? (i / 5 + i % 5) % 10 : i);
    float accel = mu * G * (c.drive == 2 ? .65f : .5f);
    for (int n = 0; n < 23; n++) {
        float ds = n * .46f;
        RCRoad ahead = rc_road(g, d->s + ds);
        if (fabsf(ahead.curve) > .01f) {
            float turn = sqrtf(accel / fabsf(ahead.curve));
            if (g->region == 1 && d->s + ds < 33)
                turn = 7.25f;
            speed = fminf(speed, sqrtf(sq(turn) + 2 * ds * (c.drive == 2 ? 5.7f : 3.65f)));
        }
        if (ahead.jump > .046f)
            speed = fminf(speed, sqrtf(31 + ds * 7));
    }
    for (int j = 0; j < g->event.count; j++)
        if (j != i && active(&g->drivers[j])) {
            V delta = sub(g->drivers[j].state.position, s.position);
            float forward = dot(a.forward, delta), side = dot(a.right, delta);
            if (forward > 0 && forward < 1.45f && fabsf(side) < .4f) {
                if (dense) {
                    if (fabsf(side) < .34f && forward < 1.1f)
                        speed = fminf(speed, g->drivers[j].state.speed + 2 * (forward - .58f));
                    continue;
                }
                lane = clamp(s.offset + (side > 0 ? -.43f : .43f), -.63f, .63f);
                if (forward < .74f)
                    speed = fminf(speed, g->drivers[j].state.speed + .12f);
            }
        }
    float look = .44f + .135f * v;
    RCRoad target = rc_road(g, d->s + look);
    V delta = sub(madd(target.center, target.right, lane), s.position);
    float angle = atan2f(dot(s.basis.r, delta), dot(s.basis.f, delta));
    float steer = atanf(2 * c.base * sinf(angle) / look) + .25f * angle;
    steer += .06f * dot(s.omega, s.basis.u);
    float control = clamp(.52f * (speed - v) + v * .045f, -1, 1);
    return (RCInput){clamp(steer / (RAD * c.maxSteer), -1, 1), fmaxf(0, control), fmaxf(0, -control)};
}

static void order(RCSim *g) {
    RCEvent *e = &g->event;
    for (int i = 0; i < e->count; i++) {
        Driver *d = &g->drivers[i];
        d->state.rank = 1;
        for (int j = 0; j < e->count; j++)
            if (i != j) {
                Driver *b = &g->drivers[j];
                if (e->limit > 0 && b->state.lap != d->state.lap) {
                    d->state.rank += b->state.lap > d->state.lap;
                    continue;
                }
                if (b->state.done != d->state.done) {
                    d->state.rank += b->state.done;
                    continue;
                }
                float x = d->state.done ? -d->state.finish : d->progress,
                      y = b->state.done ? -b->state.finish : b->progress;
                if (y > x || (x == y && j < i))
                    d->state.rank++;
            }
    }
}
void rc_tick(RCSim *g, RCInput input) {
    g->looseHitCount = g->impulseCount = 0;
    RCEvent *e = &g->event;
    if (e->phase == 2)
        return;
    if (e->phase == 0) {
        e->countdown = 3 - (++g->tick) * STEP;
        if (g->tick >= 3 * RC_HZ) {
            e->phase = 1;
            g->tick = 0;
        }
        return;
    }
    e->clock = (++g->tick) * STEP;
    float length = g->track.length;
    int finished = 0;
    for (int i = 0; i < e->count; i++)
        if (!g->drivers[i].state.done)
            service(g, i);
    RCInput inputs[RC_MAX_DRIVERS] = {input};
    for (int i = e->mode == 3 ? 0 : 1; i < e->count; i++)
        if (active(&g->drivers[i]))
            inputs[i] = rc_pilot(g, i);
    float previous[RC_MAX_DRIVERS];
    for (int i = 0; i < e->count; i++) {
        Driver *d = &g->drivers[i];
        previous[i] = d->s;
        if (!active(d))
            continue;
        d->state.impact = fmaxf(0, d->state.impact - STEP);
        physics(g, d, inputs[i]);
    }
    advanceGrid(g);
    int priorCount = g->looseCount;
    for (int i = 0; i < e->count; i++) {
        Driver *d = &g->drivers[i];
        RCState *s = &d->state;
        if (s->done) {
            finished++;
            continue;
        }
        if (s->service > 0)
            continue;
        releaseParts(g, i);
        if (i == 0 && g->owner >= 0)
            noteFailures(g);
        float old = previous[i];
        if (d->touchingRail && g->cooldown[i][i] <= e->clock) {
            g->cooldown[i][i] = e->clock + .55f;
            e->barriers++;
            logEvent(g, 1, i, -1, s->speed);
        }
        float delta = d->s - old;
        if (delta > length * .5f)
            delta -= length;
        if (delta < -length * .5f)
            delta += length;
        d->progress += delta;
        s->time = e->clock - d->lastGate;
        if (d->progress >= (s->lap + 1) * length) {
            s->lap++;
            if (i == 0 && g->owner >= 0 && g->credits < 999975) {
                g->credits += 25;
                g->revision++;
            }
            s->last = s->time;
            s->time = 0;
            d->lastGate = e->clock;
            if (!s->best || s->last < s->best)
                s->best = s->last;
            float triple = s->last + d->prev1 + d->prev2;
            if (s->lap >= 3 && (!s->triple || triple < s->triple))
                s->triple = triple;
            d->prev2 = d->prev1;
            d->prev1 = s->last;
            if ((e->target && s->lap >= e->target) || (e->limit && e->clock >= e->limit)) {
                s->done = 1;
                s->finish = e->clock;
                finished++;
                if (e->winner < 0)
                    e->winner = i;
            }
        }
        int autoDrive = i > 0 || e->mode == 3;
        int overturned = dot(s->basis.u, rc_road(g, d->s).normal) < .22f;
        if ((autoDrive && (delta < .36f * STEP || overturned)) ||
            (!autoDrive && inputs[i].power > .1f && (overturned || (d->touchingRail && s->speed < .2f))))
            d->stuck += STEP;
        else
            d->stuck = 0;
        if (d->stuck > 1.05f || fabsf(s->gap) > 2.6f || fabsf(s->offset) > g->track.width * .88f)
            rc_recover(g, i);
    }
    if (g->looseCount > priorCount) {
        // Fracture can expose the upright, shift a damper or change the
        // torn edge after the drift solver has already separated the cars.
        // Resolve the new contact graph before advancing to the next tick.
        resolveGrid(g);
        looseContacts(g);
    }
    order(g);
    if (finished == e->count) {
        e->phase = 2;
        for (int i = 0; i < e->count; i++) {
            g->drivers[i].points += 1 + e->count - g->drivers[i].state.rank;
            if (g->drivers[i].state.rank == 1)
                e->winner = i;
        }
    }
}
