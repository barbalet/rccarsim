#include "Internal.h"

int rc_loose_count(const RCSim *g) { return g->looseCount; }
RCLoose rc_loose(const RCSim *g, int n) { return g->loose[n].body; }
int rc_loose_hits(const RCSim *g) { return g->looseHitCount; }
RCLooseHit rc_loose_hit(const RCSim *g, int n) { return g->looseHits[n]; }

RCVec rc_panel_center(RCCar c, int end) {
    V a = rc_shell(c, end ? 0 : 7), b = rc_shell(c, end ? 1 : 6);
    return vec(.5f * (a.x + b.x), c.ride - c.cg + .5f * fmaxf(a.z, b.z), 0);
}
RCVec rc_panel_half(RCCar c, int end) {
    V a = rc_shell(c, end ? 0 : 7), b = rc_shell(c, end ? 1 : 6);
    return vec(.5f * fabsf(a.x - b.x) + .005f, .5f * fmaxf(a.z, b.z) + .001f, fmaxf(a.y, b.y) + .002f);
}
RCVec rc_shard_half(int part) {
    if (part == RC_ARM)
        return vec(.013f, .004f, .009f);
    if (part == RC_LINK)
        return vec(.0027f, .0027f, .011f);
    return vec(.006f, .005f, .005f);
}

static V invI(const Loose *p, V L) {
    V a = local(p->body.basis, L), i = p->inertia;
    return world(p->body.basis, vec(a.x / i.x, a.y / i.y, a.z / i.z));
}
static V rotate(V a, V n, float angle) {
    return add(mul(a, cosf(angle)),
               add(mul(cross(n, a), sinf(angle)), mul(n, dot(n, a) * (1 - cosf(angle)))));
}

// A separation is an internal exchange. Remove material from the same
// reference point, then account for both its spin and orbital momentum.
static void separate(Driver *d, Loose *p, V localCenter, V direction, V twist) {
    RCLoose *b = &p->body;
    RCState *s = &d->state;
    V com = center(d), P = mul(s->velocity, d->car.mass), L = momentum(d);
    V r = sub(b->position, com);
    V u = s->basis.u;
    V relative = cross(s->omega, r);
    if (b->kind == RC_TIRE) {
        int k = b->corner;
        relative = madd(relative, u, d->q[k] - dot(relative, u));
        d->state.lost |= 1 << k;
        b->omega = madd(s->omega, b->basis.r, -d->omega[k] - dot(s->omega, b->basis.r));
        d->w[k].normal = d->w[k].longitudinal = d->w[k].lateral = 0;
    } else
        b->omega = s->omega;
    V h = b->half;
    if (b->kind == RC_TIRE) {
        float t = (3 * sq(h.x) + 4 * sq(h.z)) / 12;
        p->inertia = mul(vec(t, t, .72f * sq(h.x)), b->mass);
    } else
        p->inertia = mul(vec(sq(h.y) + sq(h.z), sq(h.x) + sq(h.z), sq(h.x) + sq(h.y)), b->mass / 3);
    // Limit separation speed and tumbling to a share of the impact work.
    float available = fminf(d->fractureWork, b->mass * 18);
    float speed = sqrtf(fmaxf(0, available / b->mass));
    b->velocity = madd(add(s->velocity, relative), unit(direction), speed);
    b->omega = madd(b->omega, unit(twist), fminf(90, .55f * speed / len(h)));
    d->fractureWork -= available;
    p->angular = world(b->basis, had(p->inertia, local(b->basis, b->omega)));
    V outgoing = mul(b->velocity, b->mass);
    V retained = sub(P, outgoing);
    d->debit = madd(d->debit, localCenter, b->mass);
    d->car.mass -= b->mass;
    s->velocity = mul(retained, 1 / d->car.mass);
    rebuild(d);
    float correction = 0;
    for (int i = 0; i <= BODY; i++)
        correction += d->q[i] * d->mass[i] / d->car.mass;
    for (int i = 0; i <= BODY; i++)
        d->q[i] -= correction;
    setMomentum(d, add(sub(sub(L, cross(r, outgoing)), p->angular), cross(sub(com, center(d)), retained)));
    s->speed = len(s->velocity);
}
static Loose *spawn(RCSim *g, int id, int kind, int corner, int bit, float mass, V half, V x,
                    float strength) {
    if (g->looseCount == RC_LOOSE_MAX)
        return NULL;
    Driver *d = g->drivers + id;
    Loose *p = g->loose + g->looseCount++;
    *p = (Loose){.body = {.id = ++g->looseSerial,
                          .owner = id,
                          .kind = kind,
                          .corner = corner,
                          .part = bit,
                          .mass = mass,
                          .distance = d->s,
                          .basis = d->state.basis,
                          .half = half,
                          .releaseImpulse = strength,
                          .position = add(d->state.position, world(d->state.basis, x))}};
    return p;
}

void releaseParts(RCSim *g, int id) {
    Driver *d = g->drivers + id;
    RCCar c = d->car;
    RCBasis b = d->state.basis;
    int before[4];
    Strike load[4];
    memcpy(load, d->strikes, sizeof(load));
    for (int i = 0; i < 4; i++)
        before[i] = d->w[i].damage.failed;
    settleDamage(d);
    for (int i = 0; i < 4; i++) {
        RCWheel *w = &d->w[i];
        int failed = w->damage.failed;
        int split = (failed & ~before[i]) & ~rc_material(c, i);
        float side = i & 1 ? 1 : -1;
        float r = i < 2 ? c.frontRadius : c.radius, t = i < 2 ? c.frontTread : c.tread;
        V j = load[i].wheel;
        float magnitude = len(j);
        V hub = vec(c.base * ((i < 2 ? 1 : 0) - c.front), r - c.cg, side * c.axle * .5f);
        V outward = mul(b.r, side), strike = world(b, j);
        // Combined lateral pull and fore-aft shear at a failed upright.
        // A bent alloy arm still supports a higher retention load.
        float pull = hypotf(j.x, 1.7f * j.z);
        float capacity = (rc_material(c, i) & RC_ARM ? 8.1f : 6.45f) * sqrtf(r / .042f);
        if (!missing(d, i) && (failed & (RC_ARM | RC_PIVOT)) && pull > capacity) {
            float mass = .021f + 32 * r * t;
            Loose *p = spawn(g, id, RC_TIRE, i, 0, mass, vec(r, r, t * .5f), hub, magnitude);
            if (p) {
                V axis = d->axle[i], f = unit(cross(b.u, axis));
                f = rotate(f, axis, -w->spin);
                p->body.position = w->hub;
                p->body.basis = (RCBasis){f, cross(axis, f), axis};
                separate(d, p, hub, add(madd(outward, unit(strike), .68f), mul(b.u, .37f)),
                         cross(axis, strike));
                d->skin[i / 2] = madd(d->skin[i / 2], j, .46f);
            }
        }
        for (int bit = 1; bit <= RC_PIVOT; bit *= 2)
            if (split & bit) {
                V root = vec(hub.x, c.ride - c.cg + .007f, c.axle * .112f * side);
                V x = lerp(root, add(hub, vec(0, w->travel - .011f, -side * .015f)), .47f);
                if (bit == RC_LINK)
                    x = lerp(add(root, vec(-.018f, .018f, 0)),
                             add(hub, vec(-.013f, w->travel, -side * .011f)), .69f);
                if (bit == RC_EYE)
                    x = add(hub, vec(0, w->travel - .009f, -side * c.axle * .12f));
                if (bit == RC_PIVOT)
                    x = add(root, vec(.019f, 0, -side * .006f));
                Loose *p =
                    spawn(g, id, RC_SHARD, i, bit, bit == RC_ARM ? .0017f : .0006f, rc_shard_half(bit), x,
                          fmaxf(magnitude, fabsf(load[i].stop) + load[i].mount));
                if (p)
                    separate(d, p, x,
                             add(add(mul(b.f, i < 2 ? 1 : -1), mul(outward, .8f)),
                                 madd(mul(b.u, .85f), unit(strike), .62f)),
                             add(outward, b.f));
            }
    }
    for (int end = 0; end < 2; end++) {
        V force = d->skin[end];
        d->skin[end] = vec(0, 0, 0);
        if ((d->state.torn & (1 << end)) || len(force) < 2.15f)
            continue;
        V x = rc_panel_center(c, end), h = rc_panel_half(c, end);
        V dir = mul(b.f, end ? -1 : 1);
        Loose *p = spawn(g, id, RC_PANEL, end, 0, .005f + .44f * h.y * h.z, h, x, len(force));
        if (p) {
            d->state.torn |= 1 << end;
            d->state.impact = .38f;
            separate(d, p, x, add(madd(dir, b.u, 1.24f), mul(world(b, unit(force)), .4f)), cross(dir, b.u));
        }
    }
    d->fractureWork = 0;
}

static Shape shape(const Loose *p) {
    RCLoose b = p->body;
    V h = b.half;
    int tire = b.kind == RC_TIRE;
    if (tire) {
        h.x *= 1.004f;
        h.z *= 1.23f;
    }
    return (Shape){b.position, {b.basis.f, b.basis.u, b.basis.r}, h, len(h), tire ? 0 : 4};
}
float rc_loose_overlap(const RCSim *g, int index, int driver) {
    const Loose *p = g->loose + index;
    const Driver *d = g->drivers + driver;
    Hit hit;
    if (driver == p->body.owner || !active(d))
        return 0;
    return hitCar(d, shape(p), &hit) ? hit.depth : 0;
}
static V velocity(const Loose *a, V p) {
    return add(a->body.velocity, cross(a->body.omega, sub(p, a->body.position)));
}
static float inverse(const Loose *a, V p, V n) {
    V axis = cross(sub(p, a->body.position), n);
    return 1 / a->body.mass + dot(axis, invI(a, axis));
}
static void kick(Loose *a, V p, V j) {
    a->body.velocity = madd(a->body.velocity, j, 1 / a->body.mass);
    a->angular = add(a->angular, cross(sub(p, a->body.position), j));
    a->body.omega = invI(a, a->angular);
}

// The normal points from the loose part to the other object. Each impulse
// acts at a common world point. The car side uses its full suspension row.
static void collide(RCSim *g, Loose *a, Loose *b, Driver *d, Hit h, float restitution, float friction) {
    int link = h.j < 4 ? h.j : BODY;
    V total = {0};
    float limit = 0, closing = 0;
    for (int k = 0; k < 2; k++) {
        V rel = velocity(a, h.p);
        if (b)
            rel = sub(rel, velocity(b, h.p));
        if (d) {
            V v = vec(speedAt(d, jacobian(d, link, h.p, vec(1, 0, 0))),
                      speedAt(d, jacobian(d, link, h.p, vec(0, 1, 0))),
                      speedAt(d, jacobian(d, link, h.p, vec(0, 0, 1))));
            rel = sub(rel, v);
        }
        V n = k ? unit(madd(rel, h.n, -dot(rel, h.n))) : h.n;
        float speed = dot(rel, n);
        if (speed <= 1e-6f)
            break;
        float inv = inverse(a, h.p, n);
        Jacobian row = {0};
        if (b)
            inv += inverse(b, h.p, n);
        if (d) {
            row = jacobian(d, link, h.p, n);
            inv += row.inverse;
        }
        float impulse = speed / inv;
        if (!k) {
            closing = speed;
            if (speed > .35f)
                impulse *= 1 + restitution;
            limit = impulse * friction;
        } else
            impulse = fminf(impulse, limit);
        V j = mul(n, impulse);
        total = add(total, j);
        kick(a, h.p, mul(j, -1));
        if (b)
            kick(b, h.p, j);
        if (d)
            push(d, row, impulse);
    }
    if (d && closing > 0) {
        transmit(d, h.j, h.p, total);
        d->state.speed = len(d->state.velocity);
        if (len(total) > .012f)
            d->state.impact = .38f;
        int car = (int)(d - g->drivers);
        int i = 0;
        while (i < g->looseHitCount && (g->looseHits[i].id != a->body.id || g->looseHits[i].driver != car))
            i++;
        if (i < RC_LOOSE_MAX * 2) {
            if (i == g->looseHitCount)
                g->looseHits[g->looseHitCount++] = (RCLooseHit){h.p, {0}, closing, a->body.id, car, h.j};
            RCLooseHit *hit = &g->looseHits[i];
            hit->impulseOnCar = add(hit->impulseOnCar, total);
            hit->speed = fmaxf(hit->speed, closing);
        }
    }
}

static void plane(RCSim *g, Loose *p, V normal, float distance, float bounce, float mu) {
    Shape a = shape(p);
    if (p->body.kind == RC_TIRE)
        a.half.z = p->body.half.z * 1.035f;
    float depth = support(a, normal) - distance;
    if (depth <= 0)
        return;
    V n = mul(normal, -1);
    Hit h = {n, witness(a, n, a.center), depth, 0, 0};
    collide(g, p, NULL, NULL, h, bounce, mu);
    p->body.position = madd(p->body.position, normal, depth + .000003f);
}

// Where translation alone cannot clear two simultaneous contacts,
// use the same rotational effective mass as the impact. Reorient the
// body at fixed angular momentum without adding a second bounce.
static void projectPart(Loose *a, Hit hit, int pass) {
    RCLoose *b = &a->body;
    float depth = hit.depth + .00001f;
    if (pass < 2) {
        b->position = madd(b->position, hit.n, -depth);
        return;
    }
    V correction = mul(hit.n, -depth / inverse(a, hit.p, hit.n));
    V turn = invI(a, cross(sub(hit.p, b->position), correction));
    b->position = madd(b->position, correction, 1 / b->mass);
    float angle = fminf(.17f, len(turn));
    if (angle > 1e-7f) {
        V f = unit(rotate(b->basis.f, unit(turn), angle));
        V r = unit(cross(f, rotate(b->basis.u, unit(turn), angle)));
        b->basis = (RCBasis){f, cross(r, f), r};
        b->omega = invI(a, a->angular);
    }
}
void looseContacts(RCSim *g) {
    for (int pass = 0; pass < 64; pass++) {
        int collided = 0, movedCar = 0;
        for (int i = 0; i < g->looseCount; i++) {
            Loose *p = g->loose + i;
            RCLoose *b = &p->body;
            Patch t = project(g, b->position, b->distance);
            b->distance = t.s;
            int wheel = b->kind == RC_TIRE;
            plane(g, p, t.up, t.gap, wheel ? .37f : .22f, wheel ? .84f : .52f);
            plane(g, p, mul(t.r, -sign(t.d)), g->track.width * .5f - fabsf(t.d), .28f, .31f);
            for (int j = 0; j < i; j++) {
                Loose *q = g->loose + j;
                Hit h;
                if (!overlap(shape(p), shape(q), &h))
                    continue;
                collide(g, p, q, NULL, h, .27f, .45f);
                float f = q->body.mass / (q->body.mass + b->mass);
                b->position = madd(b->position, h.n, -(h.depth + .00001f) * f);
                q->body.position = madd(q->body.position, h.n, (h.depth + .00001f) * (1 - f));
                collided = 1;
            }
            for (int j = 0; j < g->event.count; j++) {
                Driver *d = g->drivers + j;
                if (!active(d))
                    continue;
                Hit h;
                int contact = hitCar(d, shape(p), &h);
                // Parts start inside the donor's own compound. A piece
                // can strike its donor again once it has cleared it.
                if (j == b->owner && !p->cleared) {
                    if (!contact)
                        p->cleared = 1;
                    continue;
                }
                if (!contact)
                    continue;
                collide(g, p, NULL, d, h, wheel ? .38f : .19f, wheel ? .72f : .36f);
                // A small hard part pinned to the ground cannot keep
                // moving down. Transfer residual separation to the car
                // after first letting the part slide or turn clear.
                int pinned = pass >= 6 && dot(h.n, t.up) > .6f && t.gap - support(shape(p), t.up) < .0002f;
                // A wide panel can also wedge between approaching cars.
                // If the free part has exhausted its correction passes,
                // let the chassis yield along the separating normal. This
                // changes position only. The impulse was solved above.
                if (pinned || pass >= 32) {
                    movedCar = 1;
                    V axis = pinned ? t.up : h.n;
                    V correction = mul(axis, (h.depth + .00001f) / dot(h.n, axis));
                    d->state.position = add(d->state.position, correction);
                    for (int k = 0; k < 4; k++)
                        d->w[k].hub = add(d->w[k].hub, correction);
                } else
                    projectPart(p, h, pass);
                collided = 1;
            }
        }
        // A chassis resting on debris can rise into a neighbouring
        // car. Re-solve that contact before accepting the new poses.
        if (movedCar)
            resolveGrid(g);
        if (!collided)
            break;
    }
}
int looseSlices(const RCSim *g) {
    float maxRate = 0;
    for (int i = 0; i < g->looseCount; i++) {
        const RCLoose *p = &g->loose[i].body;
        float speed = len(p->velocity) + len(p->omega) * len(p->half);
        for (int j = 0; j < g->event.count; j++) {
            const Driver *d = g->drivers + j;
            if (!active(d))
                continue;
            V r = sub(d->state.position, p->position);
            if (dot(r, r) < .45f)
                maxRate = fmaxf(maxRate, speed + len(d->state.velocity) + .3f * len(d->state.omega));
        }
    }
    return (int)clamp(ceilf(maxRate * STEP / .005f), 1, 12);
}

void stepLoose(RCSim *g, float dt) {
    for (int i = 0; i < g->looseCount;) {
        Loose *p = &g->loose[i];
        RCLoose *b = &p->body;
        b->age += dt;
        // Marshal collection. The serial number survives pool compaction.
        if (b->age > (b->kind == RC_TIRE ? 9 : 5)) {
            g->loose[i] = g->loose[--g->looseCount];
            continue;
        }
        V h = b->half;
        V v = local(b->basis, b->velocity);
        float drag = 2.1f * (fabsf(v.x) * h.y * h.z + fabsf(v.y) * h.z * h.x + fabsf(v.z) * h.x * h.y);
        b->velocity = mul(b->velocity, b->mass / (b->mass + dt * drag));
        b->velocity.y -= G * dt;
        b->position = madd(b->position, b->velocity, dt);
        // Midpoint integration of body axes with world angular momentum.
        p->angular = mul(p->angular, 1 / (1 + dt * (b->kind == RC_TIRE ? .24f : 1.1f)));
        V w = invI(p, p->angular);
        if (len(w) > 1e-6f) {
            RCBasis old = b->basis;
            float angle = len(w) * dt;
            V axis = unit(w);
            b->basis = (RCBasis){rotate(old.f, axis, angle * .5f), rotate(old.u, axis, angle * .5f),
                                 rotate(old.r, axis, angle * .5f)};
            w = invI(p, p->angular);
            axis = unit(w);
            angle = len(w) * dt;
            V f = unit(rotate(old.f, axis, angle));
            V r = unit(cross(f, rotate(old.u, axis, angle)));
            b->basis = (RCBasis){f, cross(r, f), r};
        }
        b->omega = invI(p, p->angular);
        i++;
    }
    looseContacts(g);
}
