#include "Internal.h"

int rc_material(RCCar c, int i) { return c.metal | ((c.fittings >> (4 * i)) & 15); }
int rc_credits(const RCSim *g) { return g->credits; }
int rc_revision(const RCSim *g) { return g->revision; }
static int valid(int car, int corner, int p) {
    return car >= 0 && car < RC_CARS && corner >= 0 && corner < 4 && p >= 0 && p < 6;
}
static int slot(int corner, int p) { return p < 4 ? corner * 4 + p : p == 4 ? 16 + corner : 20; }
int rc_torn(const RCSim *g, int car) { return valid(car, 0, 0) ? g->shop[car].torn : 0; }
int rc_needed(const RCSim *g, int car) { return valid(car, 0, 0) ? g->shop[car].broken : 0; }

RCPart rc_part(const RCSim *g, int car, int corner, int p) {
    if (!valid(car, corner, p))
        return (RCPart){0};
    static const int prices[] = {8, 5, 4, 7, 14, 24, 24, 16, 12, 22};
    const Inventory *s = g->shop + car;
    int bit = 1 << slot(corner, p);
    return (RCPart){!!(s->fitted & bit),         !!(s->broken & bit), s->stock[p],
                    p < 4 ? s->stock[6 + p] : 0, prices[p],           p < 4 ? prices[p + 6] : 0};
}

// Install from inventory first. Never spend credits automatically. Usable
// take-offs go back in the box, while an actual failed part is discarded.
int rc_trade(RCSim *g, int car, int corner, int p, int metal, int spare) {
    if (!valid(car, corner, p) || metal < 0 || metal > 1 || (metal && p >= 4))
        return 0;
    Inventory *s = g->shop + car;
    RCPart item = rc_part(g, car, corner, p);
    if (g->owner >= 0 && (g->owner != car ||
                          (g->drivers[0].state.service <= 0 && !g->drivers[0].state.done) || !item.broken))
        return 0;
    if (!spare && !item.broken && item.fitted == metal)
        return 0;
    int k = p + metal * 6, price = metal ? item.upgrade : item.price;
    if (spare && s->stock[k] >= 999)
        return 0;
    if (!spare && s->stock[k])
        s->stock[k]--;
    else {
        // Essential plastic repairs can go on account to avoid a lockout.
        if (g->credits < price && (metal || spare || !item.broken))
            return 0;
        g->credits -= price;
        if (spare)
            s->stock[k]++;
    }
    if (!spare) {
        int bit = 1 << slot(corner, p);
        if (!item.broken)
            s->stock[p + item.fitted * 6]++;
        s->broken &= ~bit;
        if (p == 5)
            s->torn = 0;
        s->fitted = metal ? s->fitted | bit : s->fitted & ~bit;
    }
    g->revision++;
    return 1;
}
RCCar rc_owned(const RCSim *g, int car, RCCar c) {
    c.metal = 0;
    c.fittings = valid(car, 0, 0) ? g->shop[car].fitted : 0;
    return c;
}
int rc_start_owned(RCSim *g, int car, RCCar c, int course, int mode) {
    if (!valid(car, 0, 0) || (mode != 3 && rc_needed(g, car)))
        return 0;
    rc_start(g, rc_owned(g, car, c), course, mode);
    if (mode != 3)
        g->owner = car;
    return 1;
}
void noteFailures(RCSim *g) {
    Inventory *s = g->shop + g->owner;
    const Driver *d = g->drivers;
    int bits = d->state.lost << 16 | (d->state.torn != 0) << 20;
    for (int i = 0; i < 4; i++)
        bits |= d->w[i].damage.failed << (4 * i);
    if ((bits & ~s->broken) || (d->state.torn & ~s->torn)) {
        s->torn |= d->state.torn;
        s->broken |= bits;
        g->revision++;
    }
}
void useSpares(RCSim *g) {
    for (int j = 0; j < 4; j++)
        for (int k = 0; k < 6; k++) {
            RCPart item = rc_part(g, g->owner, j, k);
            if (item.broken && (item.fitted ? item.alloy : item.nylon))
                rc_trade(g, g->owner, j, k, item.fitted, 0);
        }
}
// Integer records shared by Swift and WebAssembly. Validate the entire
// record before replacing any live state.
void rc_save(const RCSim *g, int32_t *v) {
    *v++ = 1;
    *v++ = g->credits;
    for (int i = 0; i < RC_CARS; i++) {
        *v++ = g->shop[i].broken | (g->shop[i].torn << 21);
        *v++ = g->shop[i].fitted;
        for (int j = 0; j < 10; j++)
            *v++ = g->shop[i].stock[j];
    }
}
int rc_load(RCSim *g, const int32_t *v) {
    if (!v || v[0] != 1 || v[1] < -1000000 || v[1] > 1000000 || g->owner >= 0)
        return 0;
    int credits = v[1];
    v += 2;
    Inventory items[RC_CARS];
    for (int i = 0; i < RC_CARS; i++) {
        Inventory *s = items + i;
        s->broken = *v & 0x1fffff;
        s->torn = *v++ >> 21;
        if ((s->torn & ~3) || !!(s->broken & (1 << 20)) != !!s->torn)
            return 0;
        s->fitted = *v++;
        if ((s->broken & ~0x1fffff) || (s->fitted & ~0xffff))
            return 0;
        for (int j = 0; j < 10; j++) {
            s->stock[j] = *v++;
            if (s->stock[j] < 0 || s->stock[j] > 1000)
                return 0;
        }
    }
    g->credits = credits;
    memcpy(g->shop, items, sizeof(items));
    g->revision++;
    return 1;
}
