// Exercise contact in isolation. No gravity, ground, AI, motor or recovery.
#include "Internal.h"
#include <stdio.h>
#include <stdlib.h>

static int failures;
static void check(const char *name, float value, float maxValue) {
    int good = isfinite(value) && fabsf(value) <= maxValue;
    failures += !good;
    printf("%-4s  %-47s %11.6f   limit %g\n", good ? "PASS" : "FAIL", name, value, maxValue);
}
static void pair(RCSim *g, int n) {
    rc_start(g, rc_factory(0), 1, 1);
    g->event.count = n;
    g->event.clock = 1;
    for (int i = 0; i < n; i++) {
        g->drivers[i].car = rc_factory(0);
        rc_place(g, i, 4, 0, 1, 0);
        g->drivers[i].state.position = vec(0, 0, 0);
    }
}
static void reverse(Driver *d) {
    RCBasis *b = &d->state.basis;
    b->r = mul(b->r, -1);
    b->f = mul(b->f, -1);
}
static void symmetricCrash(RCSim *g, float closing) {
    pair(g, 2);
    Driver *a = &g->drivers[0], *b = &g->drivers[1];
    reverse(b);
    float x = a->car.base * (1 - a->car.front) + a->car.radius - .001f;
    a->state.position.x = -x;
    b->state.position.x = x;
    a->state.velocity.x = closing / 2;
    b->state.velocity.x = -closing / 2;
    resolveGrid(g);
    check("head-on centered impact |yaw| rad/s", a->state.omega.y, .01f);
    check("head-on centered impact |roll| rad/s", a->state.omega.x, .01f);
    check("head-on left/right wheel rpm difference", a->w[0].rpm - a->w[1].rpm, .1f);
    check("head-on both wheel pairs recorded", g->incidentCount - 2, 0);
#ifdef RC_SLIDERS
    check("two simultaneous wheel pairs yield one step sum", rc_step_impulse_count(g) - 1, 0);
    RCIncident step = rc_step_impulse(g, 0);
    V expected = add(g->log[0].impulseOnSecond, g->log[1].impulseOnSecond);
    check("step impulse includes both wheel pairs (N s)", len(sub(expected, step.impulseOnSecond)),
          .00001f);
    check("step normal points from first car to second", rc_step_normal(g, 0).x - 1, .0001f);
#endif
    check("head-on remaining overlap (m)", rc_overlap(g, 0, 1), .00001f);
}
static void separating(RCSim *g) {
    pair(g, 2);
    Driver *a = &g->drivers[0], *b = &g->drivers[1];
    reverse(b);
    b->state.position.x = 2 * (a->car.base * (1 - a->car.front) + a->car.radius) - .001f;
    b->state.velocity.x = 1;
    resolveGrid(g);
    check("separating overlap reported as an impact", g->event.collisions, 0);
}
static void squeeze(RCSim *g, int swap) {
    pair(g, 3);
    Driver *m = &g->drivers[1];
    // Parallel side strike, equal speeds from either side. Keep front
    // and rear tire edges level to give a full four-point contact.
    for (int i = 0; i < 3; i++) {
        Driver *d = &g->drivers[i];
        d->car.frontTread = d->car.tread;
        float side = (swap ? -1 : 1) * (i - 1);
        d->state.position.z = side * (d->car.axle + d->car.tread - .001f);
        d->state.velocity.z = -side * 3;
    }
    resolveGrid(g);
    check("three cars |middle lateral velocity| m/s", m->state.velocity.z, .005f);
    check("three cars |middle yaw| rad/s", m->state.omega.y, .05f);
}
static void wheelDrop(RCSim *g) {
    pair(g, 2);
    Driver *a = &g->drivers[0], *b = &g->drivers[1];
    // Drop one side of the car onto the corresponding front and rear tires.
    a->state.position = vec(0, 2 * a->car.radius - .001f, -a->car.axle);
    a->state.velocity.y = -1;
    resolveGrid(g);
    float delta = a->state.velocity.y + 1;
    check("vertical tire strike, whole-car delta-v (m/s)", delta, .10f);
    check("vertical tire strike |momentum| error", a->car.mass * delta + b->car.mass * b->state.velocity.y,
          .0001f);
}
static void width(RCSim *g) {
    pair(g, 2);
    Driver *a = &g->drivers[0], *b = &g->drivers[1];
    // Tire shoulders miss by 6 mm. Offset the axles longitudinally
    // so that the much smaller axle nuts also miss one another.
    b->state.position = vec(.053f, 0, a->car.axle + a->car.tread + .006f);
    check("separated sidewalls false overlap (m)", rc_overlap(g, 0, 1), .00001f);
}
static void chain(RCSim *g) {
    pair(g, 3);
    Driver *d = g->drivers;
    float spacing = d->car.axle + 1.23f * d->car.tread;
    for (int i = 0; i < 3; i++) {
        d[i].car.frontTread = d[i].car.tread;
        d[i].car.cg = d[i].car.radius; // eliminate the roll lever arm
        d[i].state.position.z = i * spacing;
    }
    d[0].state.position.z += .00002f;
    d[0].state.velocity.z = 3;
    resolveGrid(g);
    // At the second contact there is no initial relative velocity.
    // v2=v3, v2-v1=.44*3 and v1+v2+v3=3.
    check("touching chain, last car speed error (m/s)", d[2].state.velocity.z - 1.44f, .005f);
    check("touching chain, last two cars speed mismatch", d[2].state.velocity.z - d[1].state.velocity.z,
          .005f);
}
static void oneHub(RCSim *g, int stops) {
    pair(g, 2);
    Driver *a = &g->drivers[0], *b = &g->drivers[1];
    RCCar c = a->car;
    // A's right rear is directly above B's left front. At full bump
    // the stop has to carry the load which a free slider would absorb.
    a->w[3].travel = stops ? c.ride : 0;
    b->w[0].travel = stops ? -c.droop : 0;
    a->state.position =
        vec(c.base, 2 * c.radius * 1.003f - .00001f - a->w[3].travel + b->w[0].travel, -c.axle);
    a->state.velocity.y = -1;
    resolveGrid(g);
    float impulse = c.mass * (a->state.velocity.y + 1);
    float ma = .029f + 32 * c.radius * c.tread, mb = .029f + 32 * c.frontRadius * c.frontTread;
    float freeJ = 1.44f / (1 / ma + 1 / mb);
    check("isolated contact selects RR and FL only",
          g->incidentCount != 1 || g->log[0].partA != 3 || g->log[0].partB != 0, 0);
    if (!stops) {
        check("free slider, reduced-mass impulse error (N s)", impulse - freeJ, .0001f);
        check("free slider, immediate body rotation (rad/s)", len(a->state.omega), .001f);
#ifdef RC_SLIDERS
        check("signed recorded impulse on lower car", g->log[0].impulseOnSecond.y + freeJ, .0001f);
        check("free slider, body vertical speed change", a->state.velocity.y + 1 + a->q[BODY], .00001f);
        check("free slider, struck hub speed change error", a->state.velocity.y + 1 + a->q[3] - freeJ / ma,
              .0001f);
        check("free slider, unstruck hub speed change", a->state.velocity.y + 1 + a->q[2], .00001f);
#endif
    } else {
        check("bump and droop stops fail to transmit load", impulse < 2 * freeJ, 0);
        check("loaded stop fails to rotate chassis", len(a->state.omega) < .5f, 0);
#ifdef RC_SLIDERS
        check("upper stop compression speed", compression(a, 3, slider(a, 3)), .001f);
        check("lower stop compression speed", compression(b, 0, slider(b, 0)), .001f);
#endif
    }
}

#ifdef RC_SLIDERS
// Independent audit. Sum the five masses' world velocities, their orbital
// momenta, sprung box inertia and the four spinning wheels directly.
// Do not ask the solver for its angular momentum, energy or Jacobians.
typedef struct {
    V p, l;
    float energy;
} Balance;
static Balance totals(const RCSim *g) {
    Balance total = {0};
    for (int car = 0; car < g->event.count; car++) {
        const Driver *d = g->drivers + car;
        RCCar c = d->car;
        RCState s = d->state;
        RCBasis b = s.basis;
        V omega = local(b, s.omega);
        float l = sq(1.1f * c.base), w = sq(.83f * c.axle), h = sq(.68f * c.height);
        V inertia = mul(vec(w + h, l + w, l + h), d->mass[BODY] / 12);
        V L = world(b, had(omega, inertia));
        total.l = add(total.l, L);
        total.energy += dot(L, s.omega) * .5f;
        for (int k = 0; k <= BODY; k++) {
            V relative = cross(s.omega, d->offset[k]);
            V v = add(s.velocity, madd(relative, b.u, d->q[k] - dot(relative, b.u)));
            V p = mul(v, d->mass[k]);
            V x = madd(add(s.position, d->offset[k]), b.u, d->cy);
            x = madd(x, world(b, d->debit), -1 / c.mass);
            total.p = add(total.p, p);
            total.l = add(total.l, cross(x, p));
            total.energy += .5f * dot(v, p);
            if (k != BODY) {
                float J = wheelInertia(c, k);
                if (missing(d, k)) {
                    float r = k < 2 ? c.frontRadius : c.radius, t = k < 2 ? c.frontTread : c.tread;
                    J = fmaxf(1e-7f, J - .72f * sq(r) * (.021f + 32 * r * t));
                }
                total.l = madd(total.l, d->axle[k], -J * d->omega[k]);
                total.energy += .5f * J * sq(d->omega[k]);
            }
        }
    }
    for (int k = 0; k < g->looseCount; k++) {
        const Loose *a = g->loose + k;
        RCLoose q = a->body;
        V p = mul(q.velocity, q.mass);
        V L = world(q.basis, had(a->inertia, local(q.basis, q.omega)));
        total.p = add(total.p, p);
        total.l = add(total.l, add(cross(q.position, p), L));
        total.energy += .5f * (dot(p, q.velocity) + dot(L, q.omega));
    }
    return total;
}
static void shellCrash(RCSim *g) {
    pair(g, 2);
    Driver *a = g->drivers, *b = a + 1;
    a->car = b->car = rc_factory(7);
    reverse(b);
    a->state.position.x = -.32f;
    b->state.position.x = .32f;
    a->state.velocity.x = 12;
    b->state.velocity.x = -12;
    rebuild(a);
    rebuild(b);
    Balance initial = totals(g);
    for (int k = 0; k < 15 && !g->incidentCount; k++)
        advanceGrid(g);
    Balance result = totals(g);
    check("centered truck bumpers failed to collide",
          g->incidentCount != 1 || g->log[0].partA != 12 || g->log[0].partB != 12, 0);
    check("bumper strike yaw (rad/s)", a->state.omega.y, .001f);
    check("bumper strike roll (rad/s)", a->state.omega.x, .001f);
    check("bumper strike linear momentum error", len(sub(initial.p, result.p)), .0001f);
    check("bumper strike angular momentum error", len(sub(initial.l, result.l)), .0001f);
    check("bumper strike kinetic energy gain", fmaxf(0, result.energy - initial.energy), 0);
    check("bumper strike remaining overlap (m)", rc_overlap(g, 0, 1), 0);
}
static void shockTransfer(RCSim *g) {
    pair(g, 1);
    Driver *a = g->drivers;
    rebuild(a);
    push(a, jacobian(a, 1, a->w[1].hub, a->state.basis.u), .31f);
    Balance before = totals(g);
    Slider strut = slider(a, 1);
    float v = compression(a, 1, strut);
    // Transfer half of the speed mismatch through the right front strut.
    // The torque, work and momentum can be calculated independently.
    float j = .5f * v / strut.inverse;
    shock(a, 1, strut, j);
    Balance after = totals(g);
    check("internal shock linear momentum error", len(sub(before.p, after.p)), .00001f);
    check("internal shock angular momentum error", len(sub(before.l, after.l)), .00001f);
    check("internal shock work error (J)", after.energy - before.energy + .75f * v * j, .00001f);
    check("FR compression failed to raise right side", a->state.omega.x >= 0, 0);
    check("FR compression failed to raise nose", a->state.omega.z <= 0, 0);
    drift(a, STEP);
    after = totals(g);
    check("drift angular momentum error", len(sub(before.l, after.l)), .00001f);
}
static float spinTest(RCSim *g, float spin) {
    pair(g, 2);
    Driver *a = g->drivers, *b = a + 1;
    RCCar c = a->car;
    b->state.position = vec(c.base + 2 * c.radius * 1.003f - .000005f, 0, c.axle);
    a->state.velocity.x = 3;
    a->omega[1] = b->omega[2] = spin;
    rebuild(a);
    rebuild(b);
    resolveGrid(g);
    float av = a->state.velocity.y + a->q[1], bv = b->state.velocity.y + b->q[2];
    check("opposing tire momentum along slider (kg m/s)", av * a->mass[1] + bv * b->mass[2], .00001f);
    return av;
}
static void tread(RCSim *g) {
    float stationary = spinTest(g, 0), forward = spinTest(g, 130), reverse = spinTest(g, -130);
    check("stationary tread artificial lift (m/s)", stationary, .0001f);
    check("spinning tires fail to lift following hub", forward < .1f, 0);
    check("reversing both spins fails to reverse lift", forward + reverse, .0001f);
}

static void damageLoads(RCSim *g) {
    pair(g, 2);
    Driver *a = g->drivers, *b = a + 1;
    b->car.metal = RC_EYE;
    a->strikes[2].stop = b->strikes[2].stop = 1.8f;
    settleDamage(a);
    settleDamage(b);
    check("nylon shock eye splits at the overloaded corner", a->w[2].damage.failed - RC_EYE, 0);
    check("split eye removes spring and damping", cornerSupport(a, 2), 0);
    check("opposite shock still carries its spring", cornerSupport(a, 3) - 1, 0);
    check("aluminum eye survives same load", b->w[2].damage.failed, 0);
    check("aluminum eye still carries most of its spring", cornerSupport(b, 2) < .8f, 0);
    pair(g, 2);
    // Sustained light loads must not fracture parts. A second substantial
    // strike at this same corner should consume more of its remaining life.
    for (int n = 0; n < 300; n++) {
        a->strikes[0].wheel.x = .12f;
        settleDamage(a);
    }
    check("no fatigue below endurance floor", a->w[0].damage.arm, 0);
    a->strikes[0].wheel.x = 2.7f;
    settleDamage(a);
    check("one subcritical strike leaves residual wear", a->w[0].damage.arm <= 0 || a->w[0].damage.failed,
          0);
    float wear = a->w[0].damage.arm;
    settleDamage(a);
    check("no impulse is charged twice", a->w[0].damage.arm - wear, 0);
    a->strikes[0].wheel.x = 2.7f;
    settleDamage(a);
    check("repeated overload breaks the same arm", a->w[0].damage.failed - RC_ARM, 0);
    check("other arms remain intact", a->w[1].damage.arm + a->w[2].damage.arm + a->w[3].damage.arm, 0);
}
// Place a real breakaway body on a glancing course into a stationary
// car, above the ground. Check both sides independently of the event log.
static void secondary(RCSim *g, int kind) {
    pair(g, 2);
    rc_place(g, 0, 6, 0, 1, 0);
    rc_place(g, 1, 4, 0, 1, 0);
    Driver *d = g->drivers + 1;
    g->drivers[0].strikes[1].wheel = vec(-8, 0, 0);
    releaseParts(g, 0);
    int found = 0;
    for (int k = 0; k < g->looseCount; k++) {
        if (g->loose[k].body.kind == kind) {
            g->loose[0] = g->loose[k];
            found = 1;
            break;
        }
    }
    check("created requested breakaway body", !found, 0);
    if (!found)
        return;
    g->looseCount = 1;
    Loose *q = g->loose;
    RCLoose *p = &q->body;
    p->distance = 4;
    RCBasis b = d->state.basis;
    p->basis = b;
    p->position = madd(d->w[1].hub, b.f, d->car.frontRadius * 1.003f + p->half.x - .0001f);
    V velocity = world(b, vec(-7, .65f, .3f));
    p->velocity = velocity;
    Balance start = totals(g);
    looseContacts(g);
    Balance end = totals(g);
    V received = mul(d->state.velocity, d->car.mass);
    V sent = mul(sub(velocity, p->velocity), p->mass);
    check("loose part creates an actual strike", len(received) < .0001f, 0);
    check("loose part impulse imbalance (N s)", len(sub(sent, received)), .00001f);
    check("loose part kinetic energy gain (J)", fmaxf(0, end.energy - start.energy), .00001f);
    check("loose part strike counted once", rc_loose_hits(g) - 1, 0);
    if (rc_loose_hits(g)) {
        RCLooseHit hit = rc_loose_hit(g, 0);
        check("loose strike identifies part and receiver", hit.driver != 1 || hit.id != p->id, 0);
        check("recorded impulse matches receiver", len(sub(hit.impulseOnCar, received)), .00001f);
    }
}
// Trap a short-course nose panel between two rigid truck bumpers,
// clear of the ground.
// Translation of the loose piece alone cannot satisfy both constraints.
static void panelSqueeze(RCSim *g) {
    pair(g, 3);
    RCCar truck = rc_factory(6);
    for (int i = 0; i < 3; i++)
        g->drivers[i].car = truck;
    rc_place(g, 0, 8, 0, 1, 0);
    g->drivers[0].skin[0] = vec(3, 0, 0);
    releaseParts(g, 0);
    check("nose released for squeeze", rc_loose_count(g) != 1, 0);
    if (rc_loose_count(g) != 1)
        return;
    Loose *panel = g->loose;
    V lip = rc_front_lip(truck);
    float gap = lip.x + .007f + panel->body.half.x - .002f;
    rc_place(g, 1, 4 - gap, 0, 1, 0);
    rc_place(g, 2, 4 + gap, 0, 1, 0);
    reverse(g->drivers + 2);
    rebuild(g->drivers + 2);
    panel->body.position = add(rc_road(g, 4).center, vec(0, 1 + truck.cg + lip.y, 0));
    panel->body.distance = 4;
    panel->body.velocity = panel->body.omega = panel->angular = vec(0, 0, 0);
    check("panel initially wedged on both sides",
          rc_loose_overlap(g, 0, 1) <= 0 || rc_loose_overlap(g, 0, 2) <= 0, 0);
    looseContacts(g);
    check("panel clears both cars (m)", fmaxf(rc_loose_overlap(g, 0, 1), rc_loose_overlap(g, 0, 2)), 0);
    check("panel correction causes no kick",
          len(g->drivers[1].state.velocity) + len(g->drivers[2].state.velocity) + len(panel->body.velocity),
          .00001f);
}
static void sweep(RCSim *g) {
    float maxP = 0, maxL = 0, gain = 0, worst = 0;
    int hits = 0, miss = 0, releases[3] = {0};
    float separationP = 0, separationL = 0;
    for (int n = 0; n < 1200; n++) {
        pair(g, 2);
        Driver *a = g->drivers, *b = a + 1;
        b->car = rc_factory(n % 12);
        float sign = n >= 600 ? 1 : -1;
        float offset = (n / 12 % 5) * .046f;
        float vx = (n / 60 % 10 + 1) * 2;
        a->state.velocity = vec(vx, .2f * sign, -.7f * sign);
        b->state.velocity = vec(-.75f * vx, 0, 0);
        a->state.position.z = sign * offset;
        for (int i = 0; i < 4; i++) {
            a->omega[i] = vx / (i < 2 ? a->car.frontRadius : a->car.radius);
            b->omega[i] = -.75f * vx / (i < 2 ? b->car.frontRadius : b->car.radius);
        }
        b->state.position.x = .54f;
        rebuild(a);
        rebuild(b);
        Balance initial = totals(g);
        for (int t = 0; t < 65 && !g->incidentCount; t++)
            advanceGrid(g);
        if (!g->incidentCount) {
            miss++;
            continue;
        }
        hits++;
        Balance connected = totals(g);
        releaseParts(g, 0);
        releaseParts(g, 1);
        for (int k = 0; k < g->looseCount; k++)
            releases[g->loose[k].body.kind]++;
        Balance result = totals(g);
        separationP = fmaxf(separationP, len(sub(result.p, connected.p)));
        separationL = fmaxf(separationL, len(sub(result.l, connected.l)));
        if (!isfinite(result.energy)) {
            failures++;
            continue;
        }
        maxP = fmaxf(maxP, len(sub(result.p, initial.p)));
        maxL = fmaxf(maxL, len(sub(result.l, initial.l)));
        gain = fmaxf(gain, result.energy - initial.energy);
        worst = fmaxf(worst, rc_overlap(g, 0, 1));
    }
    printf("Offset, speed and vehicle sweep: %d impacts, %d misses\n", hits, miss);
    printf("Loose bodies: %d wheels, %d fragments, %d panels\n", releases[0], releases[1], releases[2]);
    check("sweep missing strikes", miss, 0);
    check("sweep excites every failure type", !releases[0] || !releases[1] || !releases[2], 0);
    check("separation linear momentum error (kg m/s)", separationP, .00005f);
    check("separation angular momentum error (kg m2/s)", separationL, .00005f);
    check("sweep max linear momentum error (kg m/s)", maxP, .0003f);
    check("sweep max angular momentum error (kg m2/s)", maxL, .001f);
    check("sweep max kinetic energy gain (J)", gain, .0001f);
    check("sweep max overlap (m)", worst, 0);
}
#endif
int main(void) {
    RCSim *g = rc_create();
    symmetricCrash(g, 8);
    separating(g);
    squeeze(g, 0);
    squeeze(g, 1);
    wheelDrop(g);
    width(g);
    chain(g);
    oneHub(g, 0);
    oneHub(g, 1);
#ifdef RC_SLIDERS
    shellCrash(g);
    shockTransfer(g);
    tread(g);
    damageLoads(g);
    for (int kind = 0; kind < 3; kind++)
        secondary(g, kind);
    panelSqueeze(g);
    sweep(g);
#endif
    rc_free(g);
    printf("%d failed checks\n", failures);
    return failures ? 1 : 0;
}
