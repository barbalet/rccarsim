#include "Internal.h"

// Reduced coordinates: three COM velocities, three body rates, four
// independent suspension speeds and four wheel spins. A hub is constrained
// transversely by its arms, but is free to move along body-up until a stop.
// q[BODY] is redundant: sum(m_i q_i) = 0. Offsets are world vectors from COM.
V center(const Driver *d) {
    V p = madd(d->state.position, d->state.basis.u, d->cy);
    return add(p, world(d->state.basis, referenceOffset(d)));
}

void rebuild(Driver *d) {
    RCCar c = d->car;
    RCBasis b = d->state.basis;
    float sprung = c.mass;
    V first = d->debit;
    d->cy = 0;
    for (int i = 0; i < 4; i++) {
        RCWheel *w = &d->w[i];
        float r = i < 2 ? c.frontRadius : c.radius, width = i < 2 ? c.frontTread : c.tread;
        float m = d->mass[i] = missing(d, i) ? .008f : .029f + 32 * r * width;
        sprung -= m;
        d->spinI[i] = wheelInertia(c, i);
        if (missing(d, i))
            d->spinI[i] = fmaxf(1e-7f, d->spinI[i] - .72f * sq(r) * (.021f + 32 * r * width));
        d->axle[i] = world(
            b, vec(-sinf(w->angle) * cosf(w->camber), -sinf(w->camber), cosf(w->angle) * cosf(w->camber)));
        V x = vec(c.base * ((i < 2 ? 1 : 0) - c.front), r - c.cg, (i & 1 ? .5f : -.5f) * c.axle);
        first = madd(first, x, m);
        d->cy += m * w->travel / c.mass;
        x.y += w->travel;
        d->offset[i] = x;
        w->hub = add(d->state.position, world(b, x));
    }
    d->mass[BODY] = sprung;
    d->offset[BODY] = mul(first, -1 / sprung);
    // The translational inertia along each slider is represented by q,
    // so only the other two components of orbital inertia enter this block.
    float l = sq(1.1f * c.base), w = sq(.83f * c.axle), h = sq(.68f * c.height);
    d->diagonal = mul(vec(w + h, l + w, l + h), sprung / 12);
    d->xy = d->yz = 0;
    for (int i = 0; i <= BODY; i++) {
        V x = sub(d->offset[i], referenceOffset(d));
        x.y -= d->cy;
        float m = d->mass[i];
        d->diagonal = madd(d->diagonal, vec(sq(x.y), sq(x.x) + sq(x.z), sq(x.y)), m);
        d->xy -= m * x.x * x.y;
        d->yz -= m * x.y * x.z;
        d->offset[i] = world(b, x);
    }
}

// Invert the symmetric 3x3 angular block in the chassis basis.
V angularImpulse(const Driver *d, V torque) {
    RCBasis b = d->state.basis;
    V t = local(b, torque), I = d->diagonal;
    float x = d->xy / I.x, z = d->yz / I.z;
    float y = (t.y - x * t.x - z * t.z) / (I.y - x * d->xy - z * d->yz);
    return world(b, vec(t.x / I.x - x * y, y, t.z / I.z - z * y));
}
static V relativeMomentum(const Driver *d) {
    V l = {0};
    for (int i = 0; i <= BODY; i++) {
        l = madd(l, cross(d->offset[i], d->state.basis.u), d->mass[i] * d->q[i]);
        if (i < BODY)
            l = madd(l, d->axle[i], -d->omega[i] * d->spinI[i]);
    }
    return l;
}
V momentum(const Driver *d) {
    RCBasis b = d->state.basis;
    V v = local(b, d->state.omega), t = had(d->diagonal, v);
    t.x += d->xy * v.y;
    t.y += d->xy * v.x + d->yz * v.z;
    t.z += d->yz * v.y;
    return add(world(b, t), relativeMomentum(d));
}
void setMomentum(Driver *d, V L) { d->state.omega = angularImpulse(d, sub(L, relativeMomentum(d))); }

// The same row measures point velocity, computes effective mass, and
// distributes the point impulse. The free spin axis takes its own torque.
Jacobian jacobian(const Driver *d, int link, V p, V n) {
    V u = d->state.basis.u;
    float nz = dot(n, u);
    V r = sub(p, center(d));
    V rot = sub(cross(r, n), mul(cross(d->offset[link], u), nz));
    float spin = 0, inv = 1 / d->car.mass;
    inv += sq(nz) * (1 / d->mass[link] - inv);
    if (link != BODY) {
        V axis = d->axle[link];
        spin = dot(cross(sub(r, d->offset[link]), axis), n);
        rot = madd(rot, axis, spin);
        inv += sq(spin) / d->spinI[link];
    }
    V delta = angularImpulse(d, rot);
    return (Jacobian){n, rot, delta, nz, spin, inv + dot(delta, rot), link};
}
float speedAt(const Driver *d, Jacobian j) {
    return dot(d->state.velocity, j.n) + dot(d->state.omega, j.rot) + j.vertical * d->q[j.link] +
           (j.link == BODY ? 0 : j.spin * d->omega[j.link]);
}
void push(Driver *d, Jacobian j, float impulse) {
    float dv = impulse / d->car.mass;
    d->state.velocity = madd(d->state.velocity, j.n, dv);
    d->state.omega = madd(d->state.omega, j.response, impulse);
    for (int k = 0; k <= BODY; k++)
        d->q[k] -= j.vertical * dv;
    d->q[j.link] += impulse * j.vertical / d->mass[j.link];
    if (j.link != BODY)
        d->omega[j.link] += j.spin * impulse / d->spinI[j.link];
}
Slider slider(const Driver *d, int i) {
    V arm = cross(sub(d->offset[i], d->offset[BODY]), d->state.basis.u);
    V response = angularImpulse(d, arm);
    return (Slider){arm,
                    response,
                    1 / d->mass[i] + 1 / d->mass[BODY] + dot(arm, response),
                    (-d->car.droop - d->w[i].travel) / STEP,
                    (d->car.ride - d->w[i].travel) / STEP,
                    0};
}
float compression(const Driver *d, int i, Slider s) {
    return d->q[i] - d->q[BODY] - dot(d->state.omega, s.arm);
}
// Upward on the sprung body at the suspension pickup, downward on the hub.
void shock(Driver *d, int i, Slider s, float impulse) {
    d->q[i] -= impulse / d->mass[i];
    d->q[BODY] += impulse / d->mass[BODY];
    d->state.omega = madd(d->state.omega, s.response, impulse);
}
void solveSupport(Driver *d, int i, Support *row) {
    Slider *s = &row->stop;
    float freeRate = compression(d, i, *s) + s->inverse * s->lambda;
    float next = (freeRate - clamp(freeRate, s->lower, s->upper)) / s->inverse;
    if (next != s->lambda)
        shock(d, i, *s, next - s->lambda);
    s->lambda = next;
    if (row->ground.inverse > 0) {
        float newNormal =
            fmaxf(0, row->normal + (row->target - speedAt(d, row->ground)) / row->ground.inverse);
        if (newNormal != row->normal)
            push(d, row->ground, newNormal - row->normal);
        row->normal = newNormal;
    }
}

void drift(Driver *d, float dt) {
    RCState *s = &d->state;
    V L = momentum(d), C = madd(center(d), s->velocity, dt);
    V h = mul(s->omega, dt), f = s->basis.f, u = s->basis.u;
    f = unit(add(f, cross(h, madd(f, cross(h, f), .5f))));
    V r = unit(cross(f, add(u, cross(h, madd(u, cross(h, u), .5f)))));
    RCBasis next = {f, cross(r, f), r};
    float sum = 0, cy = 0;
    for (int i = 0; i < 4; i++) {
        RCWheel *w = &d->w[i];
        float rate = compression(d, i, slider(d, i));
        w->travel = clamp(w->travel + dt * rate, -d->car.droop, d->car.ride);
        cy += d->mass[i] * w->travel / d->car.mass;
        w->spin = remainderf(w->spin + dt * (d->omega[i] + dot(s->omega, d->axle[i])), 2 * M_PI);
        w->rpm = d->omega[i] * 9.549297f;
        // Transport inertial hub velocities into the new slider direction.
        V v = cross(s->omega, d->offset[i]);
        d->q[i] = dot(next.u, madd(v, u, d->q[i] - dot(u, v)));
        sum += d->mass[i] * d->q[i];
    }
    d->q[BODY] = -sum / d->mass[BODY];
    s->basis = next;
    s->position = sub(madd(C, next.u, -cy), world(next, referenceOffset(d)));
    rebuild(d);
    setMomentum(d, L);
    s->speed = len(s->velocity);
}
