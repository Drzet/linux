/* SPDX-License-Identifier: GPL-2.0-only */
/* Oneli only. Signed mA into each battery, mV, tenths of a degree C.
 * Policy derived from Motorola e9dd9c32 and board 90fa7be1 (see CREDITS).
 * Shared verbatim by the ARM64 driver and the offline boundary tests.
 */
#ifndef ONELI_POLICY_H
#define ONELI_POLICY_H

enum bridge { ISOLATE, RESISTIVE, BOTH };
enum trip { CLEAR, OVP, OCCP, OCP };
struct reading {
	int main_mv, main_ma, main_dc;
	int flip_mv, flip_ma, flip_dc, flags, soc, full_mah;
	int cooling, surface_cooling_state, die_dc, charge_state;
	int online, usb_max_ma, usb_mv, vbus, ready, done;
};

struct demand {
	enum bridge path;
	int ma, input_ma, target_mv;
};

struct protection {
	enum trip reason;
	const char *denied;
	unsigned long long until_ms;
	int full;
	int reference_mah, previous_ma;
	unsigned long long used_ma_ms, sample_ms, clear_ms;
	enum bridge path;
	unsigned long long changed_ms;
	int initialized, was_powered, no_low, no_high, ocp_count, in_ocp, locked;
	unsigned int usb_stops;
	unsigned long long retry_usb_ms, deficit_until_ms;
	int budget_ma;
};

static inline int ocv_gap(const struct reading *s)
{
	/* #58: 291 mA raised the flip terminal by up to 191 mV.
	 * Use the low end of the measured range for wall charging,
	 * including the ramp. Keep the original bridge calculation.
	 */
	int mohms = s->online && s->vbus && s->flip_ma > 0 ? 500 : 40;

	return (s->flip_mv - s->flip_ma * mohms / 1000) -
	       (s->main_mv - s->main_ma * 60 / 1000);
}

static inline int paired_limit(int gap)
{
	if (gap <= 60)
		return 1200;
	if (gap <= 90)
		return 900;
	if (gap <= 120)
		return 600;
	return gap <= 150 ? 300 : 0;
}

/* Preserve the stock recovery window. Never force a connection on a
 * protection event. Both controlled paths stay off throughout protection.
 */
static inline int protected_now(struct protection *p, const struct reading *s,
				unsigned long long ms)
{
	enum trip t = CLEAR;

	if (s->flip_mv >= 4600)
		t = OVP;
	else if (s->flip_ma >= 1500)
		t = OCCP;
	else if (s->flip_ma <= -1500)
		t = OCP;

	if (t != CLEAR) {
		/* Count distinct excursions, not samples during a single trip. */
		if (t == OCP && !p->in_ocp && ++p->ocp_count >= 2)
			p->locked = 1;
		p->reason = t;
		p->until_ms = ms + 60000;
	} else if (ms >= p->until_ms ||
		   (p->reason == OCP ? s->online : !s->online)) {
		p->reason = CLEAR;
	}
	p->in_ocp = t == OCP;
	return p->locked || p->reason != CLEAR;
}

/* First revision restricts operation to the interior of the normal
 * temperature bands. At a step boundary use the lower FCC early. Never
 * choose the more aggressive of the two 45 C rows. Hardware rounds down.
 */
static inline int zone_limit(int dc, int mv)
{
	if (dc < 0 || dc >= 450)
		return 0;
	if (dc < 100)
		return mv >= 4200 ? 204 : 340;
	if (dc < 150)
		return mv >= 4430 ? 476 : 679;
	if (mv >= 4300)
		return 679;
	if (mv >= 4250)
		return 883;
	return 1214;
}

/* Plausibility only. 4453 mV observed while the main pack took 2052 mA.
 * Match the existing overvoltage sanity boundary, never a charge target.
 */
#define MAIN_MAX_MV 4600

static inline int sane(const struct reading *s)
{
	return s->main_mv >= 3000 && s->main_mv <= MAIN_MAX_MV &&
	       s->main_ma >= -10000 && s->main_ma <= 10000 &&
	       s->flip_mv >= 3000 && s->flip_mv <= 4480 &&
	       s->flip_ma >= -1499 && s->flip_ma <= 1214 &&
	       s->main_dc >= 0 && s->main_dc < 450 &&
	       s->flip_dc >= 0 && s->flip_dc < 450 &&
	       s->soc > 0 && s->soc <= 100 &&
	       (s->flags & 0xc03a) == 0x08;
}

/* USB current_now is not a meter on this board. Bound the charger input
 * to half the lower advertised limit. Never grow a running grant.
 */
static inline int input_budget(const struct protection *p, int limit)
{
	int grant = limit / 2;

	if (p->budget_ma && grant > p->budget_ma)
		grant = p->budget_ma;
	if (grant > 1200)
		grant = 1200;
	return grant / 100 * 100;
}

static inline void move_to(struct protection *p, enum bridge next,
			   unsigned long long ms)
{
	if (!p->initialized || p->path != next) {
		p->initialized = 1;
		p->path = next;
		p->changed_ms = ms;
	}
}

/* Off -> resistive -> both. Demand 15 seconds in each lower state.
 * Safety exits override dwell. Do not reclose a collapsed high path.
 * All voltage guards are in mV. These are review limits, not ratings.
 */
static inline enum bridge discharge(struct protection *p, const struct reading *s,
				    int gap, unsigned long long ms)
{
	int dv = s->flip_mv - s->main_mv;
	int settled = p->initialized && ms - p->changed_ms >= 15000;

	if (s->main_ma > 0 || (s->flags & 4) || dv < 4 || dv > 800 ||
	    gap < 0 || s->flip_ma <= -1200) {
		if (p->path != ISOLATE)
			p->no_low = 1;
		if (p->path == BOTH)
			p->no_high = 1;
		return ISOLATE;
	}
	if (p->path == ISOLATE)
		return !p->no_low && settled && dv >= 20 && gap >= 10 ? RESISTIVE : ISOLATE;
	if (p->path == BOTH) {
		if (dv <= 45 && gap <= 45)
			return BOTH;
		p->no_high = 1;
		return RESISTIVE;
	}
	if (!p->no_high && settled && dv >= 12 && dv <= 30 &&
	    gap >= 5 && gap <= 30 && s->flip_ma >= -300)
		return BOTH;
	return RESISTIVE;
}

/* Direct guard as well as the OF governor. Units are tenths of C. */
static inline int heat_state(int dc)
{
	return (dc >= 360) + (dc >= 390) + (dc >= 420) + (dc >= 450);
}

/* Called only for a complete sample that ends an actually applied charge.
 * A decision/probe, a pending grant or an inhibit retry cannot spend a stop.
 */
static inline void usb_charge_stopped(struct protection *p, unsigned long long ms)
{
	if (p->usb_stops < 4)
		p->usb_stops++;
	p->retry_usb_ms = ms + 180000;
}

static inline void usb_unplugged(struct protection *p)
{
	p->usb_stops = 0;
	p->retry_usb_ms = 0;
}

static inline struct demand deny(struct protection *p, const char *why)
{
	p->denied = why;
	return (struct demand){ 0 };
}

static inline struct demand request_pack(struct protection *p, const struct reading *s,
				   unsigned long long ms)
{
	struct demand d = { 0 };
	static const int thermal_ma[] = { 1200, 900, 600, 300, 0 };
	int gap, cap, spare, state;

	p->denied = NULL;
	if (protected_now(p, s, ms))
		return deny(p, "protection");
	if (!sane(s))
		return deny(p, s->main_mv > MAIN_MAX_MV ? "main-too-high" : "pack-range");
	if (s->cooling < 0 || s->cooling >= 4)
		return deny(p, "cooling");
	gap = ocv_gap(s);
	if (s->online != s->vbus)
		return deny(p, "vbus-mismatch");
	if (gap > 800)
		return deny(p, "pack-gap");
	if (!s->online) {
		p->denied = "offline";
		d.path = discharge(p, s, gap, ms);
		return d;
	}

	/* Do not join packs on external power, even with a weak source. */
	/* A fourth loss of budget requires a confirmed unplug. */
	if (p->usb_stops > 3 || ms < p->retry_usb_ms)
		return deny(p, "usb-backoff");
	if (p->full)
		return deny(p, "full");
	if (!s->ready)
		return deny(p, "charger-not-ready");
	if (s->usb_max_ma < 400 || s->usb_max_ma > 5000)
		return deny(p, "usb-limit");
	if (s->usb_mv < 4500 || s->usb_mv > 12000)
		return deny(p, "usb-voltage");

	/* Negative main current reduces input immediately. A continuous
	 * deficit ends the charge. Never spend the grace while isolated.
	 */
	spare = input_budget(p, s->usb_max_ma);
	if (s->main_ma < 0) {
		if (!p->budget_ma)
			return deny(p, "initial-deficit");
		if (!p->deficit_until_ms)
			p->deficit_until_ms = ms + 30000;
		if (ms >= p->deficit_until_ms)
			return deny(p, "deficit-30s");
		spare = 200;
	} else {
		p->deficit_until_ms = 0;
	}
	cap = zone_limit(s->flip_dc, s->flip_mv);
	state = heat_state(s->flip_dc > s->main_dc ? s->flip_dc : s->main_dc);
	if (s->cooling > state)
		state = s->cooling;
	/* Separate, charging-only surface cap. Never relax other limits. */
	if (s->surface_cooling_state < 0 || s->surface_cooling_state > 3)
		return deny(p, "surface-cooling");
	if (s->surface_cooling_state > state)
		state = s->surface_cooling_state;
	if (cap > thermal_ma[state])
		cap = thermal_ma[state];
	if (cap > paired_limit(gap))
		cap = paired_limit(gap);
	if (cap > spare)
		cap = spare;
	if (!cap)
		return deny(p, "paired-gap");
	d.ma = cap / 60 * 60;
	d.input_ma = spare;
	/* 50 mV early step-down. Round each float target down to a
	 * representable value, including the exceptional 4352 mV code.
	 */
	d.target_mv = 4480;
	if (s->flip_dc < 100 && s->flip_mv < 4200)
		d.target_mv = 4248;
	if (s->flip_dc >= 150 && s->flip_mv < 4300)
		d.target_mv = s->flip_mv < 4250 ? 4296 : 4344;
	return d;
}

static inline struct demand decide(struct protection *p, const struct reading *s,
				   unsigned long long ms)
{
	struct demand d;

	if (p->was_powered && !s->online && !s->vbus)
		p->changed_ms = ms;
	p->was_powered = s->online || s->vbus;
	d = request_pack(p, s, ms);

	if (!s->online && !s->vbus) {
		usb_unplugged(p);
	} else if (s->online && s->vbus) {
		p->no_low = 0;
		p->no_high = 0;
	}
	if (!d.ma)
		p->deficit_until_ms = 0;
	if (p->path == BOTH && !s->online && d.path != BOTH)
		p->no_high = 1;
	p->budget_ma = d.input_ma;
	move_to(p, d.path, ms);
	return d;
}

/* Use of the pack without external power. Stock limits, corrected gap: up to
 * 400 mV both paths, up to 800 mV the resistors only. The entry of 20 mV is
 * above reading error. Once connected the terminals are nearly tied, so the
 * gap says little. The measured flip current decides instead.
 */
#define USE_MIN_MV 20
#define USE_DIRECT_MV 400
#define USE_MAX_MV 800
#define USE_MAX_MA 1200
#define USE_REST_MS 5000
#define USE_RESISTOR_MS 10000

struct use {
	enum bridge path;
	unsigned long long since;
	int reversed;
};

/* NULL: apply *next. "evened-out" is the normal end, all others are faults. */
static inline const char *use_pack(struct use *u, const struct reading *s,
				   int direct, unsigned long long ms,
				   enum bridge *next)
{
	int dv = s->flip_mv - s->main_mv, gap = ocv_gap(s);

	*next = ISOLATE;
	if (s->online || s->vbus || s->charge_state)
		return "power-returned";
	if (!sane(s) || (s->flags & 4))
		return "pack-range";
	if (s->cooling < 0 || s->cooling >= 4)
		return "cooling";
	if (s->flip_ma <= -USE_MAX_MA || s->flip_ma >= 300)
		return "use-current";
	if (dv > USE_MAX_MV || gap > USE_MAX_MV)
		return "use-gap";
	if (u->path == ISOLATE) {
		if (dv < USE_MIN_MV || gap < USE_MIN_MV)
			u->since = ms;
		else if (ms - u->since >= USE_REST_MS)
			*next = RESISTIVE;
		return NULL;
	}
	/* The resistors conduct both ways. The flip pack must not be charged
	 * by the main pack for longer than reading error can explain.
	 */
	u->reversed = s->flip_ma > 10 ? u->reversed + 1 : 0;
	if (u->reversed >= 3)
		return "evened-out";
	*next = u->path;
	if (u->path == RESISTIVE && direct && ms - u->since >= USE_RESISTOR_MS &&
	    dv >= 0 && dv <= USE_DIRECT_MV && gap <= USE_DIRECT_MV)
		*next = BOTH;
	if (u->path == BOTH && dv > USE_DIRECT_MV)
		return "use-gap";
	return NULL;
}

static inline void use_moved(struct use *u, enum bridge path, unsigned long long ms)
{
	if (u->path == path)
		return;
	u->path = path;
	u->since = ms;
	u->reversed = 0;
}

/* Charge in two stages: 300 mA for three minutes, then small steps. The flip
 * pack rose by 180 mV at 291 mA, about 0.6 ohm, so each step also widens the
 * gap to the main pack. Beyond 150 mV stock allows no charge current. That is
 * a pause until the main pack catches up, not a fault.
 */
#define STAGE_ONE_MA 300
#define STAGE_ONE_MS 180000
#define STAGE_STEP_MA 60
#define STAGE_STEP_MS 10000
#define STAGE_GAP_MV 60
#define STAGE_FLIP_MV 4400
#define PAUSE_MS 30000

struct stage {
	unsigned long long started, stepped, paused;
	int ma, held;
};

static inline void stage_start(struct stage *g, unsigned long long ms)
{
	*g = (struct stage){ .started = ms, .stepped = ms, .ma = STAGE_ONE_MA };
}

/* d is the full policy, not yet capped. Returns the ceiling now in force. */
static inline int stage_ceiling(struct stage *g, const struct reading *s,
				const struct demand *d, unsigned long long ms)
{
	/* A falling policy limit is final for this charge. No flapping. */
	if (d->ma && d->ma < g->ma) {
		g->ma = d->ma;
		g->held = 1;
	}
	if (!g->held && ms - g->started >= STAGE_ONE_MS &&
	    ms - g->stepped >= STAGE_STEP_MS && g->ma + STAGE_STEP_MA <= d->ma &&
	    ocv_gap(s) <= STAGE_GAP_MV && s->flip_mv <= STAGE_FLIP_MV) {
		g->ma += STAGE_STEP_MA;
		g->stepped = ms;
	}
	return g->ma;
}

/* The charger takes input limits in steps of 100 mA. */
static inline void cap_stage(struct demand *d, int limit)
{
	int input = (limit + 99) / 100 * 100;

	if (d->ma > limit)
		d->ma = limit;
	if (d->input_ma > input)
		d->input_ma = input;
}

static inline void stage_pause(struct stage *g, unsigned long long ms)
{
	/* Then stage one again, from its beginning. */
	g->paused = ms;
	g->started = ms;
	if (g->ma > STAGE_ONE_MA)
		g->ma = STAGE_ONE_MA;
}

/* Resume only with margin. The voltage falls by the same 0.6 ohm at a stop. */
static inline int stage_waiting(const struct stage *g, const struct reading *s,
				unsigned long long ms)
{
	return g->paused && (ms - g->paused < PAUSE_MS || paired_limit(ocv_gap(s)) < 600);
}

/* This revision admits just the reviewed trial profile. */
static inline int trial_limit_ma(int cells, unsigned int ua)
{
	return cells == 1 && ua == 300000 ? 300 : 0;
}

static inline void cap_trial(struct demand *d, int limit)
{
	if (d->ma > limit)
		d->ma = limit;
	if (d->input_ma > limit)
		d->input_ma = limit;
}

/* Stop first. A fresh pass must re-qualify from isolation. */
static inline void interrupted(struct protection *p, unsigned long long ms)
{
	if (p->path == BOTH)
		p->no_high = 1;
	p->sample_ms = 0;
	p->clear_ms = 0;
	p->budget_ma = 0;
	p->deficit_until_ms = 0;
	move_to(p, ISOLATE, ms);
	p->changed_ms = ms;
}

static inline unsigned int retry_delay(unsigned int count)
{
	return count >= 5 ? 30000 : 1000U << count;
}
#endif
