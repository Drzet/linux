/* SPDX-License-Identifier: GPL-2.0-only */
/* Normal boot only. Reuse the merged trial's policy and stage functions. */
enum operation { IDLE, WALL, USE_PACK };
struct automatic {
	struct protection policy;
	struct stage stage;
	struct use use;
	enum operation mode, pending;
	unsigned long long since, lower_until, retry, rest_until;
	int previous, higher, input_cap, ceiling, seen;
};

static inline void reset_cycle(struct automatic *a, unsigned long long ms)
{
	struct protection p = a->policy;
	unsigned long long retry = a->retry, rest = a->rest_until;

	interrupted(&p, ms);
	*a = (struct automatic){.policy = p, .retry = retry, .rest_until = rest};
}

/* An off decision returns no grant, even if the caller logged an error. */
static inline const char *auto_demand(struct automatic *a, const struct reading *s,
				      struct demand *out, unsigned long long ms)
{
	enum operation wanted = s->online ? WALL : USE_PACK;
	struct demand d = {0};
	const char *why;
	int bound = a->previous;

	*out = (struct demand){0};
	if (protected_now(&a->policy, s, ms))
		return "protection";
	if (!sane(s) || s->cooling < 0 || s->cooling >= 4)
		return "pack-range";
	if (s->online != s->vbus)
		return "input-disagreement";
	if (a->mode && a->mode != wanted)
		return "source-change";
	/* Remember full even when it was first observed at rest. */
	if (s->done || s->soc == 100 || (s->flags & 512) || s->flip_mv >= 4480)
		a->policy.full = 1;
	else if (s->flip_mv < 4280)
		a->policy.full = 0;
	if (a->mode == IDLE) {
		struct protection probe = a->policy;

		if (!s->online) {
			a->policy.usb_stops = 0;
			a->policy.retry_usb_ms = 0;
			a->retry = 0;
		}
		if (s->charge_state || s->flip_ma < -30 || s->flip_ma > 30 ||
		    (wanted == WALL ? (!decide(&probe, s, ms).ma || ms < a->retry ||
		     (a->retry && paired_limit(ocv_gap(s)) < 600)) :
		     (ms < a->rest_until || ocv_gap(s) < USE_MIN_MV || ocv_gap(s) > USE_MAX_MV ||
		      s->flip_mv - s->main_mv < USE_MIN_MV ||
		      s->flip_mv - s->main_mv > USE_MAX_MV || (s->flags & 4)))) {
			a->pending = IDLE;
			return NULL;
		}
		if (a->pending != wanted) {
			a->pending = wanted;
			a->since = ms;
			interrupted(&a->policy, ms);
		}
		if (ms - a->since < 15000)
			return NULL;
		a->mode = wanted;
		a->use.since = a->since;
		a->retry = 0;
		stage_start(&a->stage, ms);
	}
	if (wanted == WALL) {
		if (ms < a->lower_until && a->higher > bound)
			bound = a->higher;
		bound = bound < 270 ? 330 : bound + 60;
		if (s->flip_ma < -30 || s->flip_ma > bound)
			return "flip-current";
		d = decide(&a->policy, s, ms);
		if (!d.ma || d.path) {
			why = a->policy.denied ? a->policy.denied : "no-grant";
			if (!strcmp(why, "paired-gap"))
				a->retry = ms + PAUSE_MS;
			return why;
		}
		if (s->charge_state && s->flip_ma > 30)
			a->seen = 1;
		if (ms - a->stage.started >= STAGE_ONE_MS && !a->seen)
			return "no-charge";
		a->ceiling = stage_ceiling(&a->stage, s, &d, ms);
		cap_stage(&d, a->ceiling);
		if (d.ma < a->previous) {
			if (ms >= a->lower_until || a->previous > a->higher)
				a->higher = a->previous;
			a->lower_until = ms + 3000;
		}
		a->previous = d.ma;
		a->input_cap = d.input_ma;
	} else {
		why = use_pack(&a->use, s, 1, ms, &d.path);
		if (why && !strcmp(why, "evened-out"))
			a->rest_until = ms + 60000;
		if (why || !d.path)
			return why ? why : "use-ended";
	}
	*out = d;
	return NULL;
}
