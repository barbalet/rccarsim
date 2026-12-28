#include "Internal.h"
#include <stdlib.h>

// A compound collider per vehicle. Wheels are finite cylinders with the
// current steering, camber, spin, and suspension displacement. Body parts
// have separate bounds to leave the spaces between exposed tires empty.
enum {
    WHEELS = 4,
    PANEL = 4,
    FLOOR = 11,
    NOSE = 12,
    TAIL = 13,
    WING = 14,
    FRONT = 15,
    REAR = 16,
    BOSS = 17,
    NUT = 21,
    RIM = 25,
    PARTS = 29
};
typedef struct {
    V center, axis[3], half;
    float bound;
    int index;
} Shape;
typedef struct {
    V n, p;
    float depth;
    int i, j;
} Hit;
static int tire(Shape a) { return a.index < 4; }
static V along(V v, V axis) { return mul(axis, dot(v, axis)); }
static V radial(V v, V axis) { return sub(v, along(v, axis)); }
static Shape box(const Driver *d, V p, V half, int i) {
    RCBasis b = d->state.basis;
    return (Shape){add(d->state.position, world(b, p)), {b.f, b.u, b.r}, half, len(half), i};
}
static void shapes(const Driver *d, Shape *out) {
    const RCState *s = &d->state;
    RCCar c = d->car;
    for (int i = 0; i < 4; i++) {
        RCWheel w = d->w[i];
        float r = i < 2 ? c.frontRadius : c.radius, half = .5f * (i < 2 ? c.frontTread : c.tread);
        V p =
            vec(c.base * ((i < 2 ? 1 : 0) - c.front), r - c.cg + w.travel, (i % 2 ? 1 : -1) * .5f * c.axle);
        // The nut projects further than the sidewall only near the axle.
        // Use concentric finite cylinders, all linked to the same sliding hub.
        V axle = world(s->basis, vec(-sinf(w.angle) * cosf(w.camber), -sinf(w.camber),
                                     cosf(w.angle) * cosf(w.camber)));
        const int slot[4] = {0, BOSS, NUT, RIM};
        float radii[4] = {r * 1.003f, r * .25f, .0046f, r * rc_bead_ratio(c)};
        const float spans[4] = {1.035f, 1.14f, 1.23f, 1.08f};
        for (int k = 0; k < 4; k++) {
            float radius = radii[k], z = half * spans[k];
            Shape wheel = box(d, p, vec(radius, radius, z), i);
            wheel.axis[2] = axle;
            wheel.bound = hypotf(radius, z);
            out[slot[k] + i] = wheel;
        }
    }
    float mid = c.base * (.5f - c.front), low = c.ride - c.cg;
    // Each hard shell interval encloses both end profiles, including
    // their roof, shoulder and rocker panel. No gaps between intervals.
    RCVec prev = rc_shell(c, 0);
    for (int j = 0; j < 7; j++) {
        V p = rc_shell(c, j + 1);
        float height = fmaxf(prev.z, p.z);
        float width = fmaxf(rc_shell_beam(c, prev.x, prev.y, 0), rc_shell_beam(c, p.x, p.y, 0));
        out[PANEL + j] = box(d, vec((prev.x + p.x) * .5f, low + height * .5f, 0),
                             vec((p.x - prev.x) * .5f + .0004f, height * .5f, width + .002f), PANEL + j);
        prev = p;
    }
    out[FLOOR] = box(d, vec(mid, low + .006f, 0), vec(.5f * c.base + .018f, .009f, c.axle * .29f), FLOOR);
    for (int k = 0; k < 2; k++) {
        float over = c.shape < 4 ? .5f * c.base + .029f : .48f * c.length;
        out[NOSE + k] = box(d, vec(mid + (k ? -over : over), low + .013f, 0),
                            vec(.011f, .011f, c.axle * (c.shape < 3 ? .25f : .42f)), NOSE + k);
        float z = k ? c.radius : c.frontRadius;
        float y = z - c.cg + d->w[k * 2].travel;
        out[FRONT + k] =
            box(d, vec(mid + (k ? -.5f : .5f) * c.base, y, 0), vec(.024f, .015f, c.axle * .49f), FRONT + k);
    }
    if (c.shape >= 3) {
        // Same lip as the rendered front bumper. The truck extends
        // well beyond the axle width at both outer corners.
        V lip = rc_front_lip(c);
        out[NOSE] = box(d, vec(lip.x, lip.y, 0), vec(.007f, .004f, lip.z), NOSE);
    }
    if (c.shape < 4 || c.shape >= 6) {
        out[WING] = box(d, vec(mid - c.length * .445f, c.height - c.cg - .012f, 0),
                        vec(.036f, .021f, fminf(.091f, c.width * .44f) + .0017f), WING);
    } else {
        out[WING] = out[FLOOR];
        out[WING].bound = -1;
    }
}
static float support(Shape a, V n) {
    if (tire(a)) {
        float s = dot(a.axis[2], n);
        return a.half.z * fabsf(s) + a.half.x * sqrtf(fmaxf(0, 1 - s * s));
    }
    return a.half.x * fabsf(dot(a.axis[0], n)) + a.half.y * fabsf(dot(a.axis[1], n)) +
           a.half.z * fabsf(dot(a.axis[2], n));
}
// Closest point in a solid. Used to find additional separating axes.
static V closest(Shape a, V other) {
    V d = sub(other, a.center);
    if (tire(a)) {
        V ax = a.axis[2], v = radial(d, ax);
        return madd(madd(a.center, ax, clamp(dot(d, ax), -a.half.z, a.half.z)), v,
                    fminf(1, a.half.x / fmaxf(1e-6f, len(v))));
    }
    V h = a.half;
    V x = mul(a.axis[0], clamp(dot(d, a.axis[0]), -h.x, h.x));
    x = madd(x, a.axis[1], clamp(dot(d, a.axis[1]), -h.y, h.y));
    return add(a.center, madd(x, a.axis[2], clamp(dot(d, a.axis[2]), -h.z, h.z)));
}
// Nearest point on the *support feature* in direction n. Clamping
// against the entire solid can put a strike at the centre of a face
// when the only part actually in contact is its rotating outer edge.
static V witness(Shape a, V n, V reference) {
    V delta = sub(reference, a.center), result = a.center;
    const float tol = .0001f;
    if (tire(a)) {
        V ax = a.axis[2];
        float s = dot(n, ax);
        V r = radial(n, ax), toward = radial(delta, ax);
        float z = fabsf(s) > tol ? sign(s) * a.half.z : clamp(dot(delta, ax), -a.half.z, a.half.z);
        if (len(r) > tol)
            toward = mul(unit(r), a.half.x);
        else
            toward = mul(toward, fminf(1, a.half.x / fmaxf(.000001f, len(toward))));
        return add(madd(a.center, ax, z), toward);
    }
    float extent[3] = {a.half.x, a.half.y, a.half.z};
    for (int k = 0; k < 3; k++) {
        V ax = a.axis[k];
        float s = dot(n, ax), h = extent[k];
        result = madd(result, ax, fabsf(s) > tol ? sign(s) * h : clamp(dot(delta, ax), -h, h));
    }
    return result;
}
static int axis(Shape a, Shape b, V d, V n, Hit *h) {
    float l = dot(n, n);
    if (l < 1e-9f)
        return 1;
    n = mul(n, 1 / sqrtf(l));
    float center = dot(d, n);
    float gap = support(a, n) + support(b, n) - fabsf(center);
    if (gap <= 0)
        return 0;
    if (gap < h->depth) {
        h->depth = gap;
        h->n = center < 0 ? mul(n, -1) : n;
    }
    return 1;
}
static int wheelCorners(Shape wheel, Shape box, Shape a, Shape b, V d, Hit *h) {
    // The distance from a box corner to the tread can pass through
    // zero, so its radial axis must not depend on the remaining gap.
    V ax = wheel.axis[2], delta = sub(box.center, wheel.center);
    for (int j = 0; j < 8; j++) {
        V p = madd(delta, box.axis[0], (j & 1 ? 1 : -1) * box.half.x);
        p = madd(p, box.axis[1], (j & 2 ? 1 : -1) * box.half.y);
        p = madd(p, box.axis[2], (j & 4 ? 1 : -1) * box.half.z);
        if (!axis(a, b, d, radial(p, ax), h))
            return 0;
    }
    return 1;
}
static int overlap(Shape a, Shape b, Hit *hit) {
    if (a.bound < 0 || b.bound < 0)
        return 0;
    V d = sub(b.center, a.center);
    if (dot(d, d) > sq(a.bound + b.bound))
        return 0;
    Hit h = {.depth = 100, .i = a.index, .j = b.index};
    int first = tire(a) ? 2 : 0, second = tire(b) ? 2 : 0;
    for (int i = first; i < 3; i++)
        if (!axis(a, b, d, a.axis[i], &h))
            return 0;
    for (int i = second; i < 3; i++)
        if (!axis(a, b, d, b.axis[i], &h))
            return 0;
    for (int i = first; i < 3; i++)
        for (int j = second; j < 3; j++)
            if (!axis(a, b, d, cross(a.axis[i], b.axis[j]), &h))
                return 0;
    if (tire(a) && !axis(a, b, d, radial(d, a.axis[2]), &h))
        return 0;
    if (tire(b) && !axis(a, b, d, radial(d, b.axis[2]), &h))
        return 0;
    if (tire(a) && !tire(b) && !wheelCorners(a, b, a, b, d, &h))
        return 0;
    if (tire(b) && !tire(a) && !wheelCorners(b, a, a, b, d, &h))
        return 0;
    V pa = closest(a, b.center), pb = closest(b, a.center);
    if (tire(a) || tire(b)) {
        // Additional bevel/edge axes for skewed tires and box corners.
        for (int i = 0; i < 3; i++) {
            V x = closest(a, pb), y = closest(b, pa);
            if (!axis(a, b, d, sub(pb, x), &h) || !axis(a, b, d, sub(y, pa), &h))
                return 0;
            pa = x;
            pb = y;
        }
    }
    V mid = lerp(pa, pb, .5f);
    for (int k = 0; k < 3; k++) {
        pa = witness(a, h.n, mid);
        pb = witness(b, mul(h.n, -1), pa);
        pa = witness(a, h.n, pb);
        mid = lerp(pa, pb, .5f);
    }
    h.p = madd(mid, h.n, support(a, h.n) - h.depth * .5f - dot(h.n, sub(mid, a.center)));
    *hit = h;
    return 1;
}
static int contacts(const Driver *a, const Driver *b, Shape *first, Shape *second, Hit *hits) {
    V delta = sub(b->state.position, a->state.position);
    if (dot(delta, delta) > .81f)
        return 0;
    shapes(a, first);
    shapes(b, second);
    int count = 0;
    for (int x = 0; x < PARTS; x++)
        for (int y = 0; y < PARTS; y++) {
            if (overlap(first[x], second[y], &hits[count]))
                count++;
        }
    return count;
}
float rc_overlap(const RCSim *g, int i, int j) {
    Shape a[PARTS], b[PARTS];
    Hit hits[PARTS * PARTS];
    int count = contacts(&g->drivers[i], &g->drivers[j], a, b, hits);
    float worst = 0;
    for (int k = 0; k < count; k++)
        worst = fmaxf(worst, hits[k].depth);
    return worst;
}
// Collect a contact graph before changing *any* velocity. Normal targets
// are computed once from the incident velocities. Each iteration may undo
// part of an earlier impulse as other contacts in the island take load.
typedef struct {
    Jacobian a, b;
    float inverse, lambda;
} Row;
typedef struct {
    Row row[3];
    Hit hit;
    float closing, target, mu;
    int i, j, kind;
} Constraint;
typedef struct {
    int active;
    Support supports[4];
} Suspension;
static float relative(const Driver *a, const Driver *b, const Row *r) {
    return speedAt(b, r->b) - speedAt(a, r->a);
}
static void change(Driver *a, Driver *b, Row *r, float next) {
    float step = next - r->lambda;
    if (step != 0) {
        push(a, r->a, -step);
        push(b, r->b, step);
        r->lambda = next;
    }
}
static void prepare(RCSim *g, int i, int j, Hit h, Constraint *c) {
    Driver *a = &g->drivers[i], *b = &g->drivers[j];
    c->hit = h;
    c->i = i;
    c->j = j;
    V t = unit(cross(h.n, fabsf(h.n.y) < .7f ? vec(0, 1, 0) : vec(1, 0, 0)));
    V directions[3] = {h.n, t, cross(h.n, t)};
    for (int k = 0; k < 3; k++) {
        Row *r = &c->row[k];
        r->a = jacobian(a, h.i < 4 ? h.i : BODY, h.p, directions[k]);
        r->b = jacobian(b, h.j < 4 ? h.j : BODY, h.p, directions[k]);
        r->inverse = r->a.inverse + r->b.inverse;
        r->lambda = 0;
    }
    c->kind = (h.i < 4) + (h.j < 4);
    c->closing = fmaxf(0, -relative(a, b, c->row));
    float bounce = c->kind == 2 ? .44f : c->kind ? .30f : .19f;
    c->target = c->closing < .25f ? 0 : bounce * c->closing;
    c->mu = c->kind == 2 ? 1.04f : c->kind ? .68f : .32f;
}
static void solve(RCSim *g, Constraint *c) {
    Driver *a = &g->drivers[c->i], *b = &g->drivers[c->j];
    Row *n = c->row, *u = n + 1, *v = n + 2;
    change(a, b, n, fmaxf(0, n->lambda + (c->target - relative(a, b, n)) / n->inverse));
    // Project the accumulated two-component tangential impulse onto the
    // Coulomb disk. Using the same step in both directions preserves the
    // direction of dynamic friction with anisotropic effective mass.
    float step = 1 / (u->inverse + v->inverse);
    float x = u->lambda - relative(a, b, u) * step;
    float y = v->lambda - relative(a, b, v) * step;
    float scale = fminf(1, c->mu * n->lambda / fmaxf(1e-10f, hypotf(x, y)));
    change(a, b, u, x * scale);
    change(a, b, v, y * scale);
}
static void supports(RCSim *g, int id, Suspension *s) {
    if (s->active)
        return;
    Driver *d = &g->drivers[id];
    s->active = 1;
    for (int i = 0; i < 4; i++) {
        Support *r = &s->supports[i];
        r->stop = slider(d, i);
        if (d->onCourse) {
            float radius = i < 2 ? d->car.frontRadius : d->car.radius;
            V hub = d->w[i].hub;
            Patch t = project(g, hub, d->s + dot(d->state.basis.f, d->offset[i]));
            if (t.gap < radius + .00025f)
                r->ground = jacobian(d, i, madd(hub, t.up, -radius), t.up);
        }
    }
}
static void record(RCSim *g, Constraint *set, int count) {
    for (int k = 0; k < count;) {
        int i = set[k].i, j = set[k].j;
        // Distinct wheel pairs can be struck simultaneously. Only coalesce
        // repeated features of the same two moving links.
        int index[25] = {0};
        float strength[25] = {0};
        while (k < count && set[k].i == i && set[k].j == j) {
            Constraint *c = set + k;
            int type = c->row[0].a.link * 5 + c->row[0].b.link;
            float magnitude = sqrtf(sq(c->row[0].lambda) + sq(c->row[1].lambda) + sq(c->row[2].lambda));
            // Include every solved feature and substep, even for continuing
            // contacts where the race log suppresses a new incident.
            if (magnitude > 0) {
                int n = 0;
                while (n < g->impulseCount && (g->impulses[n].first != i || g->impulses[n].second != j))
                    n++;
                if (n == g->impulseCount) {
                    g->impulses[n] = (RCIncident){
                        .time = g->event.clock, .distance = g->drivers[i].s, .first = i, .second = j};
                    g->impulseCount++;
                }
                RCIncident *pair = g->impulses + n;
                for (int r = 0; r < 3; r++)
                    pair->impulseOnSecond = madd(pair->impulseOnSecond, c->row[r].b.n, c->row[r].lambda);
                if (magnitude > pair->impulse) {
                    pair->impulse = magnitude;
                    g->impactAxis[n] = c->hit.n;
                    pair->partA = c->hit.i;
                    pair->partB = c->hit.j;
                    pair->point = c->hit.p;
                    pair->speed = c->closing;
                }
            }
            if (magnitude > fmaxf(.00001f, strength[type])) {
                index[type] = k;
                strength[type] = magnitude;
            }
            k++;
        }
        for (int type = 0; type < 25; type++)
            if (strength[type] > 0) {
                float *last = &g->lastTouch[i][j][type];
                int fresh = !*last || g->event.clock - *last > .055f;
                *last = g->event.clock;
                if (!fresh)
                    continue;
                Constraint *c = &set[index[type]];
                g->event.collisions++;
                g->event.wheelHits += c->kind != 0;
                g->drivers[i].state.impact = g->drivers[j].state.impact = .38f;
                V impulse = {0};
                for (int r = 0; r < 3; r++)
                    impulse = madd(impulse, c->row[r].b.n, c->row[r].lambda);
                if (g->incidentCount < 512)
                    g->log[g->incidentCount++] =
                        (RCIncident){g->event.clock, g->drivers[i].s, c->closing,     0,        i,      j,
                                     c->hit.i,       c->hit.j,        strength[type], c->hit.p, impulse};
            }
    }
}

// Positional projection has no restitution or friction and cannot log
// strikes. In particular a separating overlap receives no extra kick.
static int gather(RCSim *g, Constraint **rows, int *size, int *capacity, Suspension *sus, int pass) {
    Shape first[PARTS], second[PARTS];
    Hit hits[PARTS * PARTS];
    V offset[RC_DRIVERS] = {0};
    int any = 0;
    for (int i = 0; i < g->event.count; i++)
        for (int j = i + 1; j < g->event.count; j++) {
            Driver *a = &g->drivers[i], *b = &g->drivers[j];
            if (a->state.done || b->state.done)
                continue;
            int count = contacts(a, b, first, second, hits);
            if (!count)
                continue;
            int start = *size;
            Hit deepest = hits[0];
            any = 1;
            if (rows) {
                rebuild(a);
                rebuild(b);
                supports(g, i, sus + i);
                supports(g, j, sus + j);
            }
            for (int k = 0; k < count; k++) {
                Hit h = hits[k];
                if (h.depth > deepest.depth)
                    deepest = h;
                if (!rows)
                    continue;
                // Nested hub cylinders generate redundant constraints. Retain
                // the outer support of coincident, parallel contact features.
                int slot = start;
                for (; slot < *size; slot++) {
                    Hit other = (*rows)[slot].hit;
                    if (h.i == other.i && h.j == other.j && dot(h.n, other.n) > .9999f &&
                        len(sub(h.p, other.p)) < .006f)
                        break;
                }
                if (slot < *size && (*rows)[slot].hit.depth >= h.depth)
                    continue;
                if (slot == *size) {
                    if (*size == *capacity) {
                        *capacity = *capacity ? *capacity * 2 : 16;
                        Constraint *buffer = realloc(*rows, *capacity * sizeof(Constraint));
                        if (!buffer)
                            abort();
                        *rows = buffer;
                    }
                    (*size)++;
                }
                prepare(g, i, j, h, *rows + slot);
            }
            float f = a->car.mass / (a->car.mass + b->car.mass);
            V v = mul(deepest.n, deepest.depth + .000006f);
            if (pass >= 6) {
                // A deeply embedded part may be trapped between opposing normals.
                // Find the distance that clears the entire set of intersecting
                // features along the line joining the vehicle origins.
                V n = unit(sub(b->state.position, a->state.position));
                if (len(n) < .5f)
                    n = deepest.n;
                float shift = 0;
                for (int k = 0; k < count; k++) {
                    Shape x = first[hits[k].i], y = second[hits[k].j];
                    shift = fmaxf(shift, support(x, n) + support(y, n) - dot(sub(y.center, x.center), n));
                }
                v = mul(n, shift + .000006f);
            }
            offset[i] = madd(offset[i], v, f - 1);
            offset[j] = madd(offset[j], v, f);
        }
    if (any)
        for (int i = 0; i < g->event.count; i++) {
            Driver *d = &g->drivers[i];
            d->state.position = add(d->state.position, offset[i]);
            for (int j = 0; j < 4; j++)
                d->w[j].hub = add(d->w[j].hub, offset[i]);
        }
    return any;
}
void resolveGrid(RCSim *g) {
    Suspension sus[RC_DRIVERS] = {0};
    int size = 0, capacity = 0;
    Constraint *set = NULL;
    if (!gather(g, &set, &size, &capacity, sus, 0))
        return;
    for (int round = 0; round < 64; round++) {
        for (int j = 0; j < size; j++)
            solve(g, set + ((round & 1) ? size - j - 1 : j));
        for (int i = 0; i < g->event.count; i++)
            if (sus[i].active) {
                Driver *d = &g->drivers[i];
                for (int k = 0; k < 4; k++)
                    solveSupport(d, k, &sus[i].supports[k]);
            }
    }
    record(g, set, size);
    free(set);
    for (int pass = 0; pass < 96; pass++)
        if (!gather(g, NULL, &size, NULL, NULL, pass))
            break;
    for (int i = 0; i < g->event.count; i++)
        if (sus[i].active) {
            Driver *d = &g->drivers[i];
            d->state.speed = len(d->state.velocity);
            for (int k = 0; k < 4; k++) {
                RCWheel *w = &d->w[k];
                w->rpm = d->omega[k] * 9.549297f;
                w->normal += sus[i].supports[k].normal / STEP;
            }
        }
}

static int intersecting(RCSim *g) {
    for (int i = 0; i < g->event.count; i++)
        for (int j = i + 1; j < g->event.count; j++)
            if (!g->drivers[i].state.done && !g->drivers[j].state.done && rc_overlap(g, i, j) > 0)
                return 1;
    return 0;
}
static void moveGrid(RCSim *g, const Driver *start, float dt) {
    for (int i = 0; i < g->event.count; i++) {
        if (start)
            g->drivers[i] = start[i];
        if (!g->drivers[i].state.done)
            drift(&g->drivers[i], dt);
    }
}
// Road and powertrain impulses are integrated once per tick. Subdivide
// fast relative motion, then bracket the first detected impact in the
// free drift. Never reapply motor torque or gravity during the search.
void advanceGrid(RCSim *g) {
    float motion[RC_DRIVERS] = {0}, speed = 0;
    for (int i = 0; i < g->event.count; i++) {
        Driver *a = &g->drivers[i];
        if (a->state.done)
            continue;
        for (int k = 0; k < 4; k++)
            motion[i] = fmaxf(motion[i], fabsf(a->q[k]));
        motion[i] += .31f * len(a->state.omega);
        for (int j = 0; j < i; j++) {
            Driver *b = &g->drivers[j];
            V r = sub(a->state.position, b->state.position);
            if (!b->state.done && dot(r, r) < .64f)
                speed =
                    fmaxf(speed, len(sub(a->state.velocity, b->state.velocity)) + motion[i] + motion[j]);
        }
    }
    int slices = (int)clamp(ceilf(speed * STEP / .008f), 1, 10);
    Driver start[RC_DRIVERS];
    for (int slice = 0; slice < slices; slice++) {
        float remaining = STEP / slices;
        for (int impact = 0; remaining > 1e-8f; impact++) {
            memcpy(start, g->drivers, sizeof(Driver) * g->event.count);
            moveGrid(g, NULL, remaining);
            if (!intersecting(g))
                break;
            float lo = 0, hi = remaining;
            if (impact < 3 && remaining * speed > .0001f) {
                for (int k = 0; k < 9; k++) {
                    float mid = .5f * (lo + hi);
                    moveGrid(g, start, mid);
                    if (intersecting(g))
                        hi = mid;
                    else
                        lo = mid;
                }
                moveGrid(g, start, hi);
            }
            resolveGrid(g);
            remaining -= hi;
        }
    }
}
