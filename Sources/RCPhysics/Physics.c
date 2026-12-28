#include "Internal.h"

float grip(RCCar c, int dirt) {
    static const float mu[2][5] = {{1.73, 1.22, 1.31, 1.55, .98}, {.83, 1.16, .99, .65, 1.06}};
    return mu[dirt][c.tire];
}
static float fraction(RCCar c, int i) {
    float front = c.drive == 2 ? c.split : c.drive == 0 ? 1 : 0;
    return .5f * (i < 2 ? front : 1 - front);
}
static float radius(RCCar c, int i) { return i < 2 ? c.frontRadius : c.radius; }
float wheelInertia(RCCar c, int i) {
    // Rotating tire + rim plus a share of reflected rotor and gear inertia.
    float r = radius(c, i), w = i < 2 ? c.frontTread : c.tread;
    return .72f * sq(r) * (.021f + 32 * r * w) + fraction(c, i) * .0000025f * sq(rc_ratio(c));
}
static int uncoupled(const Driver *d, int i) {
    // A split arm or pivot can pull the shaft out of the drive cup.
    return missing(d, i) || (d->w[i].damage.failed & ~rc_material(d->car, i) & (RC_ARM | RC_PIVOT));
}
static void powertrain(Driver *d, RCInput in, float *torque) {
    RCCar c = d->car;
    RCState *b = &d->state;
    float ratio = rc_ratio(c), kv = rc_kv(c.motor), speed = 0;
    for (int i = 0; i < 4; i++)
        if (!uncoupled(d, i))
            speed += fraction(c, i) * d->omega[i];
    b->motorRPM = speed * ratio * 9.549297f;
    float emf = b->motorRPM / kv, kt = 9.549297f / kv;
    float resistance = ((float[]){.095, .073, .046, .034, .028, .023})[c.motor];
    float ocv = 6.45f + 1.32f * b->charge + .63f * powf(b->charge, 12);
    float pack = .016f * 5200 / c.capacity;
    float limit =
        (c.motor == 0 ? 31 : 65) * clamp((124 - b->temperature) / 32, 0, 1) * clamp(b->charge * 30, 0, 1);
    float duty = fabsf(in.power), direction = sign(in.power);
    float amps = clamp((ocv * duty - direction * emf) / (resistance + pack * sq(duty)), 0, limit);
    float output = direction * fminf(amps * kt * ratio * .885f, c.clutch);
    amps = fminf(amps, c.clutch / (kt * ratio * .885f));
    b->current = amps * duty + .28f;
    b->volts = ocv - b->current * pack;
    b->charge = fmaxf(0, b->charge - STEP * b->current / (3.6f * c.capacity));
    b->temperature +=
        STEP * (amps * amps * resistance - (b->temperature - 22) * (.56f + .07f * b->speed)) / 44;
    for (int i = 0; i < 4; i++) {
        float part = uncoupled(d, i) ? 0 : fraction(c, i), w = d->omega[i];
        float brake = part * c.brake * in.brake * (c.mass * c.radius * 13);
        torque[i] = part * output - sign(w) * fminf(fabsf(w) * wheelInertia(c, i) / STEP, brake);
    }
    // Equal and opposite coupling torques cannot add energy or exchange more
    // momentum than required to match speeds in a single time step.
    for (int i = 0; i < 4; i += 2) {
        if (!fraction(c, i) || uncoupled(d, i) || uncoupled(d, i + 1))
            continue;
        float dw = d->omega[i] - d->omega[i + 1], t = dw * wheelInertia(c, i) * .5f / STEP;
        if (c.diff == 0)
            t = 0;
        if (c.diff == 1)
            t = sign(dw) * fminf(fabsf(t), .024f * tanhf(fabsf(dw) * .1f));
        if (c.diff == 2)
            t = clamp(.00145f * dw, -fabsf(t), fabsf(t));
        torque[i] -= t;
        torque[i + 1] += t;
    }
    if (c.drive == 2 && !uncoupled(d, 0) && !uncoupled(d, 1) && !uncoupled(d, 2) && !uncoupled(d, 3)) {
        float delta = (d->omega[0] + d->omega[1] - d->omega[2] - d->omega[3]) * .5f;
        float transfer = clamp(.0017f * delta, -.087f, .087f);
        torque[0] -= transfer;
        torque[1] -= transfer;
        torque[2] += transfer;
        torque[3] += transfer;
    }
}
static void drive(Driver *d, int i, float impulse) {
    d->omega[i] += impulse / d->spinI[i];
    d->state.omega = add(d->state.omega, angularImpulse(d, mul(d->axle[i], impulse)));
}
static void scrape(Driver *d, int link, V p, V n, float depth, float mu) {
    if (depth <= 0)
        return;
    Jacobian j = jacobian(d, link, p, n);
    float jn = (fminf(.6f, .19f * depth / STEP) - speedAt(d, j)) / j.inverse;
    if (jn <= 0)
        return;
    d->fractureWork += .06f * jn * fmaxf(0, -speedAt(d, j));
    push(d, j, jn);
    V t = unit(cross(n, fabsf(n.y) < .7f ? vec(0, 1, 0) : vec(1, 0, 0)));
    Jacobian a = jacobian(d, link, p, t), b = jacobian(d, link, p, cross(n, t));
    float x = -speedAt(d, a) / a.inverse, y = -speedAt(d, b) / b.inverse;
    float scale = fminf(1, mu * jn / fmaxf(.00001f, hypotf(x, y)));
    push(d, a, x * scale);
    push(d, b, y * scale);
    transmit(d, link, p, add(mul(n, jn), add(mul(a.n, x * scale), mul(b.n, y * scale))));
}

static void tireForce(Driver *d, int i, Patch t, int dirt) {
    RCCar c = d->car;
    RCWheel *w = &d->w[i];
    float r = radius(c, i);
    V p = madd(w->hub, t.up, -r);
    V f = unit(cross(t.up, d->axle[i])), right = cross(f, t.up);
    Jacobian x = jacobian(d, i, p, f), y = jacobian(d, i, p, right);
    float vx = speedAt(d, jacobian(d, i, w->hub, f)), vy = speedAt(d, y);
    float denom = fmaxf(1.15f, fabsf(vx)), slip = -speedAt(d, x);
    w->slip = slip / denom;
    w->slipAngle = atan2f(vy, denom);
    float weight = c.mass * G * .5f * (i < 2 ? c.front : 1 - c.front);
    float tilt = asinf(clamp(dot(d->state.basis.u, right), -1, 1)) + w->camber;
    float mu = grip(c, dirt) *
               clamp(1 - .068f * logf(fmaxf(.25f, w->normal / weight)) - .9f * tilt * tilt, .64f, 1.1f);
    float peak = mu * w->normal;
    if (w->damage.failed & (RC_ARM | RC_PIVOT))
        peak *= uncoupled(d, i) ? .38f : .80f;
    float kx = peak * (dirt ? 7 : 11) / denom, ky = peak * (dirt ? 7.8f : 10.8f);
    float fx = kx * slip / (1 + STEP * kx * x.inverse);
    float fy = ky * (-w->slipAngle + .07f * tilt) / (1 + STEP * ky * y.inverse / denom);
    float demand = hypotf(fx, fy) / fmaxf(.001f, peak);
    float scale = demand > .0001f ? tanhf(demand) / demand : 1;
    scale *= 1 - (dirt ? .16f : .11f) * clamp((demand - 2) * .16f, 0, 1);
    w->longitudinal = fx * scale;
    w->lateral = fy * scale;
    push(d, x, STEP * w->longitudinal);
    push(d, y, STEP * w->lateral);
    float rolling = (dirt ? .031f : .016f) * w->normal * r * clamp(d->omega[i] * .18f, -1, 1);
    drive(d, i, -rolling * STEP);
}
void physics(RCSim *g, Driver *d, RCInput in) {
    RCState *s = &d->state;
    RCCar c = d->car;
    RCBasis b = s->basis;
    s->input = in;
    Patch road = project(g, s->position, d->s);
    d->s = s->distance = road.s;
    s->offset = road.d;
    s->gap = road.gap;
    d->onCourse = 1;
    float step = c.rate * STEP * RAD;
    s->steer += clamp(in.steer * c.maxSteer * RAD - s->steer, -step, step);
    V L = momentum(d);
    for (int i = 0; i < 4; i++) {
        float side = i & 1 ? 1 : -1;
        RCWheel *w = &d->w[i];
        w->camber = side * (c.camber * RAD - .36f * w->travel);
        float previousAngle = w->angle;
        w->angle =
            i < 2 ? atan2f(sinf(s->steer), cosf(s->steer) - side * .5f * c.axle / c.base * sinf(s->steer))
                  : -side * c.toe * RAD;
        if (w->damage.failed & RC_LINK)
            w->angle *= rc_material(c, i) & RC_LINK ? .78f : .16f;
        w->angle += w->damage.toe;
        if (w->damage.failed & RC_LINK)
            w->angle = previousAngle + clamp(w->angle - previousAngle, -.028f, .028f);
        w->camber += w->damage.lean;
    }
    rebuild(d);
    setMomentum(d, L);
    s->velocity.y -= G * STEP;
    float air = .6125f * s->speed;
    if (s->speed > 1e-6f)
        push(d, jacobian(d, BODY, madd(s->position, b.u, .012f), unit(s->velocity)),
             -air * (c.drag + .38f * c.wing) * s->speed * STEP);
    push(d, jacobian(d, BODY, madd(s->position, b.f, -c.base * .52f), b.u),
         -air * c.wing * fabsf(dot(b.f, s->velocity)) * STEP);
    float torque[4];
    powertrain(d, in, torque);
    Support rows[4] = {0};
    Patch patch[4];
    d->touchingRail = s->contacts = 0;
    for (int i = 0; i < 4; i++) {
        RCWheel *w = &d->w[i];
        drive(d, i, STEP * (torque[i] - .000009f * d->omega[i]));
        float r = radius(c, i);
        Patch t = patch[i] = project(g, w->hub, road.s + dot(road.f, d->offset[i]));
        float side = i & 1 ? 1 : -1;
        V corner =
            add(s->position, world(b, vec(c.base * ((i < 2 ? 1 : 0) - c.front),
                                          dot(b.u, t.up) > 0 ? c.ride - c.cg : c.height * .81f - c.cg,
                                          side * c.axle * .36f)));
        scrape(d, BODY, corner, t.up, -dot(sub(corner, t.pos), t.up), .45f);
        if (missing(d, i)) {
            // A bare spindle has no tire contact, motor torque or grip.
            rows[i].stop = slider(d, i);
            w->longitudinal = w->lateral = w->slip = w->slipAngle = 0;
            continue;
        }
        float edge = dot(sub(w->hub, t.pos), t.r) + t.d;
        float depth = fabsf(edge) + (i < 2 ? c.frontTread : c.tread) * .5f - g->track.width * .5f;
        if (depth > 0) {
            d->touchingRail = 1;
            scrape(d, i, w->hub, mul(t.r, -sign(edge)), depth, .23f);
        }
        rows[i].stop = slider(d, i);
        rows[i].ground = jacobian(d, i, madd(w->hub, t.up, -r), t.up);
        rows[i].target = fminf(.7f, (r - t.gap) / STEP * (t.gap < r ? .25f : 1));
        w->longitudinal = w->lateral = w->slip = w->slipAngle = 0;
    }
    // Implicit spring-damper impulses on the four sliders. Include the
    // sprung portion of the corner weight, leaving wheel weight to gravity.
    float force[4], damping[4], applied[4] = {0};
    for (int i = 0; i < 4; i++) {
        float travel = d->w[i].travel, rate = compression(d, i, rows[i].stop);
        float preload = (c.mass * .5f * (i < 2 ? c.front : 1 - c.front) - d->mass[i]) * G;
        float k = i < 2 ? c.springF : c.springR;
        float support = cornerSupport(d, i);
        float bar = c.bar * fminf(support, cornerSupport(d, i ^ 1));
        force[i] = support * (preload + k * travel) + bar * (travel - d->w[i ^ 1].travel) +
                   4700 * fmaxf(0, travel - .82f * c.ride);
        damping[i] =
            support *
            ((i < 2 ? c.damperF : c.damperR) * (rate < 0 ? 1.08f : 1 + .19f * fminf(rate, 3)) + k * STEP);
    }
    for (int round = 0; round < 8; round++) {
        for (int j = 0; j < 4; j++) {
            int i = round & 1 ? 3 - j : j;
            Slider a = rows[i].stop;
            float delta = (STEP * (force[i] + damping[i] * compression(d, i, a)) - applied[i]) /
                          (1 + STEP * damping[i] * a.inverse);
            shock(d, i, a, delta);
            applied[i] += delta;
            solveSupport(d, i, &rows[i]);
        }
    }
    for (int i = 0; i < 4; i++) {
        RCWheel *w = &d->w[i];
        w->normal = rows[i].normal / STEP;
        d->strikes[i].stop += rows[i].stop.lambda;
        if (w->normal > 0) {
            s->contacts++;
            tireForce(d, i, patch[i], g->track.dirt);
        }
    }
    s->airTime = s->contacts ? 0 : s->airTime + STEP;
    s->maxAir = fmaxf(s->maxAir, s->airTime);
}
