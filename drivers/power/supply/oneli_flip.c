// SPDX-License-Identifier: GPL-2.0-only
/* Motorola Oneli flip pack. Offline normal kernel candidate. */
#include <linux/thermal.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include "oneli_control.h"

#define SAMPLE_MS 1000
#define EXPIRE_MS 3000

#include "oneli_watchcat.inc"
#include "oneli_auto.h"

/* Motorola cape-oneli-common-overlay.dtsi, flip pack only. */
#define FLIP_DESIGN_MAH 712

struct flip {
	int remaining_mah, full_mah;
	struct automatic cycle;
	struct notifier_block pm;
	bool authorized, ready;
	const char *reason;
	struct i2c_client *sgm, *bq;
	struct gpio_desc *gpio[LINE_COUNT];
	struct control ctl;
	struct reading last;
	struct mutex lock; /* serializes outputs, state and teardown */
	struct delayed_work poll, expiry;
	struct notifier_block nb;
	struct power_supply *psy;
	s64 last_ms, sample_start;
	bool stopped, suspended, latched, fresh, detected;
	int fault_history, live_fault, cooling;
	unsigned int surface_cooling_state;
	bool retry_stop, first_fault_read, main_again;
	s64 hot_until;
	int hot_flip, hot_main;
	unsigned int failures, generation;
	s64 retry_at, slow_after, healthy_since;
	int interval_ms;
	int last_error;
};

static s64 now_ms(void)
{
	return ktime_to_ms(ktime_get_boottime());
}

static s64 watch_age(void)
{
	return oneli_watchcat_age_ms();
}

static bool using_pack(struct flip *f)
{
	return f->cycle.mode == USE_PACK;
}

/* Leave the same two seconds of slack after the next scheduled read. */
static int expiry_ms(struct flip *f)
{
	return f->interval_ms > SAMPLE_MS ? f->interval_ms + 2000 : EXPIRE_MS;
}

static bool permitted(struct flip *f)
{
	s64 age = watch_age();

	return f->authorized && !f->suspended && !f->stopped && !f->latched &&
	       !f->retry_stop &&
	       (using_pack(f) ? !watching : (watching && age >= 0 && age < 2500)) &&
	       now_ms() - f->sample_start < SAMPLE_MS;
}

static int set_line(struct control *ctl, enum line id, int value)
{
	struct flip *f = container_of(ctl, struct flip, ctl);

	if (value && (!permitted(f) || (id == CE ? f->cycle.mode != WALL :
		    !using_pack(f))))
		return -EPERM;
	if (value && id != CE) {
		int bus = i2c_smbus_read_byte_data(f->sgm, STATUS2);

		if (bus < 0 || (bus & 0x84) || !permitted(f) ||
		    now_ms() - f->sample_start >= SAMPLE_MS)
			return -EAGAIN;
	}
	if (gpiod_set_value_cansleep(f->gpio[id], value))
		return -EIO;
	return gpiod_get_value_cansleep(f->gpio[id]) == value ? 0 : -EIO;
}

static int read_chip(struct control *ctl, int reg)
{
	struct flip *f = container_of(ctl, struct flip, ctl);
	int ret = i2c_smbus_read_byte_data(f->sgm, reg);

	return ret < 0 ? -EIO : ret;
}

static int write_chip(struct control *ctl, int reg, int value)
{
	struct flip *f = container_of(ctl, struct flip, ctl);

	if (reg == ENABLE && ((value & 0x20) || ((value & 0x10) && (f->cycle.mode != WALL || !permitted(f)))))
		return -EPERM;
	if (reg == INPUT && (f->cycle.mode != WALL || !permitted(f) ||
	    ((value & 31) + 1) * 100 > f->cycle.input_cap))
		return -EPERM;
	if (reg == FCC && (value & 63) && (f->cycle.mode != WALL || !permitted(f) ||
	    (value & 63) * 60 > f->cycle.ceiling || (value & 63) > 20))
		return -EPERM;
	return i2c_smbus_write_byte_data(f->sgm, reg, value) < 0 ? -EIO : 0;
}

static int get_value(struct power_supply *src, enum power_supply_property prop,
		     int *out)
{
	union power_supply_propval v;
	int ret = power_supply_get_property(src, prop, &v);

	if (!ret)
		*out = v.intval;
	return ret;
}

/* Get and put references per pass. A vanished or restarting ADSP must
 * not turn a failed read into a plausible zero or a previous good value.
 */
static int read_main(struct reading *s)
{
	struct power_supply *bat, *usb;
	int ret, present, online, limit;

	bat = power_supply_get_by_name("qcom-battmgr-bat");
	if (!bat)
		return -ENODEV;
	ret = get_value(bat, POWER_SUPPLY_PROP_PRESENT, &present);
	if (!ret && present != 1)
		ret = -ENODATA;
	if (!ret)
		ret = get_value(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &s->main_mv);
	if (!ret)
		ret = get_value(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &s->main_ma);
	if (!ret)
		ret = get_value(bat, POWER_SUPPLY_PROP_TEMP, &s->main_dc);
	power_supply_put(bat);
	s->main_mv /= 1000;
	s->main_ma /= 1000;
	if (ret)
		return ret;

	usb = power_supply_get_by_name("qcom-battmgr-usb");
	if (!usb)
		return -ENODEV;
	ret = get_value(usb, POWER_SUPPLY_PROP_ONLINE, &online);
	if (!ret && online != 0 && online != 1)
		ret = -ENODATA;
	if (!ret && online) {
		ret = get_value(usb, POWER_SUPPLY_PROP_CURRENT_MAX, &s->usb_max_ma);
		if (!ret)
			ret = get_value(usb, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					&limit);
		if (!ret)
			s->usb_max_ma = min(s->usb_max_ma, limit);
		if (!ret)
			ret = get_value(usb, POWER_SUPPLY_PROP_VOLTAGE_NOW, &s->usb_mv);
	}
	if (!ret)
		ret = get_value(usb, POWER_SUPPLY_PROP_ONLINE, &s->online);
	power_supply_put(usb);
	s->usb_max_ma /= 1000;
	s->usb_mv /= 1000;
	if (ret)
		return ret;
	return online == s->online ? 0 : -EAGAIN;
}

static int read_gauge(struct flip *f, struct reading *s)
{
	int mv, ma, dc, soc, flags, die;

	mv = i2c_smbus_read_word_data(f->bq, 0x04);
	ma = i2c_smbus_read_word_data(f->bq, 0x10);
	dc = i2c_smbus_read_word_data(f->bq, 0x02);
	die = i2c_smbus_read_word_data(f->bq, 0x1e);
	soc = i2c_smbus_read_word_data(f->bq, 0x1c);
	flags = i2c_smbus_read_word_data(f->bq, 0x06);
	if (mv < 0 || ma < 0 || dc < 0 || die < 0 || soc < 0 || flags < 0)
		return -EIO;
	s->flip_mv = mv;
	s->flip_ma = (s16)ma;
	s->flip_dc = dc - 2731;
	s->die_dc = die - 2731;
	s->soc = soc;
	s->flags = flags;
	return 0;
}

static int read_charger(struct flip *f, struct reading *s)
{
	int history, live, status, bus, detect, misc, enable;
	bool first = f->first_fault_read;

	/* REG09 CHRG_FAULT=01 alone is an input event. Do not mask a
	 * battery, timer or thermal fault in either of the two reads.
	 */
	history = read_chip(&f->ctl, FAULT);
	live = read_chip(&f->ctl, FAULT);
	detect = read_chip(&f->ctl, DETECT);
	if (history >= 0) {
		f->first_fault_read = false;
		f->fault_history |= history;
	}
	if (live >= 0)
		f->live_fault = live;
	if ((live > 0 && live != 0x10) || (history > 0 && !first && history != 0x10))
		return -EUCLEAN;
	if (history < 0 || live < 0 || detect < 0 || history || live)
		return -EAGAIN;
	status = read_chip(&f->ctl, STATUS1);
	bus = read_chip(&f->ctl, STATUS2);
	misc = read_chip(&f->ctl, MISC);
	enable = read_chip(&f->ctl, ENABLE);
	if (status < 0 || bus < 0 || misc < 0 || enable < 0)
		return -EAGAIN;
	if ((misc & BIT(5)) || (enable & BIT(5)))
		return -EUCLEAN;
	if ((bus & BIT(2)) || (status & BIT(1)) || (status >> 5) == 7 || (misc & BIT(7)))
		return -EAGAIN;
	s->vbus = !!(bus & BIT(7));
	s->charge_state = (status >> 3) & 3;
	if (!s->vbus)
		f->detected = false;
	else if (detect & BIT(7))
		f->detected = true;
	s->ready = (status & BIT(2)) && f->detected;
	s->done = (status & 0x18) == 0x18;
	return 0;
}

/* These two reasons come only from the completed policy sample.
 * Applied CE/FCC is the evidence of a charge to interrupt, not WALL
 * mode, pending qualification, or a stale charger status.
 */
static bool weak_charge_stop(struct flip *f, const struct reading *s,
			     const char *why)
{
	return f->ctl.valid && f->ctl.applied.ma > 0 && s->online && s->vbus &&
	       (!strcmp(why, "deficit-30s") ||
		(!strcmp(why, "usb-voltage") && s->usb_mv < 4500));
}

static int stop_outputs(struct flip *f, const char *why, int err,
			const struct reading *s, s64 age)
{
	bool weak_stop = weak_charge_stop(f, s, why);
	int ret;

	if (weak_stop)
		usb_charge_stopped(&f->cycle.policy, now_ms());
	f->reason = why;
	reset_cycle(&f->cycle, now_ms());
	ret = inhibit(&f->ctl);
	if (!ret)
		ret = confirm(&f->ctl, (struct demand){0});
	if (!ret && watching) {
		/* Allow the charge-state indication to settle after inhibit. */
		int i;

		for (i = 0; i < 6; i++) {
			ret = expect_bits(&f->ctl, STATUS1, 0x18, 0);
			if (!ret)
				break;
			msleep(50);
		}
	}
	if (!ret && watching)
		ret = core_stop(&wdd);
	if (!ret) {
		f->ctl.applied = (struct demand){0};
		f->ctl.valid = 1;
	}
	if (weak_stop) {
		dev_info(&f->sgm->dev,
			 "flip-stop reason=%s err=%d inhibit=%d wait=180s stops=%u watch_ms=%lld main=%d/%d/%d flip=%d/%d/%d\n",
			 why, err, ret, f->cycle.policy.usb_stops, age,
			 s->main_mv, s->main_ma, s->main_dc,
			 s->flip_mv, s->flip_ma, s->flip_dc);
		if (f->cycle.policy.usb_stops == 4)
			dev_info(&f->sgm->dev, "flip-usb waiting for unplug\n");
	} else {
		dev_info_ratelimited(&f->sgm->dev,
			"flip-stop reason=%s err=%d inhibit=%d watch_ms=%lld main=%d/%d/%d flip=%d/%d/%d\n",
			why, err, ret, age, s->main_mv, s->main_ma, s->main_dc,
			s->flip_mv, s->flip_ma, s->flip_dc);
	}
	f->fresh = false;
	f->generation++;
	f->detected = false;
	f->retry_stop = ret != 0;
	if (ret) {
		f->latched = true;
		dev_err_ratelimited(&f->sgm->dev, "inhibit failed, outputs unknown\n");
		if (!f->stopped && !f->suspended)
			mod_delayed_work(system_unbound_wq, &f->expiry, msecs_to_jiffies(1000));
	}
	return ret;
}

static bool running(struct flip *f)
{
	return !f->stopped && !f->suspended;
}

/* Only called under lock. Notifications may not bypass the backoff.
 * Even after an actuator latch we keep watching temperatures and current.
 */
static void defer_sample(struct flip *f, int err, const char *why,
			 const struct reading *s, s64 age)
{
	unsigned int delay = retry_delay(f->failures);

	if (f->failures < 65535)
		f->failures++;
	f->healthy_since = 0;
	f->last_error = err;
	stop_outputs(f, why, err, s, age);
	f->retry_at = now_ms() + delay;
	power_supply_changed(f->psy);
	dev_warn_ratelimited(&f->sgm->dev,
			     "stop %d, consecutive %u, latch %d, next sample %u ms\n",
			     err, f->failures, f->latched, delay);
	mod_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(delay));
}

static void expire(struct work_struct *work)
{
	struct flip *f = container_of(to_delayed_work(work), struct flip, expiry);

	mutex_lock(&f->lock);
	if (running(f) && f->retry_stop) {
		stop_outputs(f, "inhibit-retry", -EIO, &f->last, watch_age());
	} else if (running(f) && f->fresh) {
		s64 remaining = f->last_ms + expiry_ms(f) - now_ms();

		if (remaining > 0)
			mod_delayed_work(system_unbound_wq, &f->expiry,
					 msecs_to_jiffies(remaining));
		else
			defer_sample(f, -ETIMEDOUT, "sample-expired", &f->last, watch_age());
	}
	mutex_unlock(&f->lock);
}

static void poll_pack(struct work_struct *work)
{
	struct flip *f = container_of(to_delayed_work(work), struct flip, poll);
	struct reading s = { 0 };
	struct demand d = { 0 };
	unsigned int generation;
	int remaining = 0, full = 0, held = -1;
	s64 start, wait;
	const char *why = "read-main";
	int ret;

	mutex_lock(&f->lock);
	if (!running(f))
		goto out;
	wait = f->retry_at - now_ms();
	if (wait > 0 || f->retry_stop) {
		mod_delayed_work(system_unbound_wq, &f->poll,
				 msecs_to_jiffies(wait > 0 ? wait : SAMPLE_MS));
		goto out;
	}
	generation = f->generation;
	start = now_ms();
	mutex_unlock(&f->lock);

	/* Expiry may inhibit the outputs during a blocked GLINK request.
	 * Never apply the old sample after such an interruption.
	 */
	ret = read_main(&s);
	if (!ret) {
		why = "read-gauge";
		ret = read_gauge(f, &s);
	}
	/* BQ27426 RM and FCC are for display only. Keep I2C outside the
	 * output lock and inside the existing sample deadline. Never let
	 * a property read trigger a transfer or reuse a failed pair.
	 */
	if (!ret) {
		remaining = i2c_smbus_read_word_data(f->bq, 0x0c);
		full = i2c_smbus_read_word_data(f->bq, 0x0e);
		/* Right after a full charge the gauge counts a little past full */
		if (full > 0 && remaining > full && remaining <= full + full / 20)
			remaining = full;
		if (remaining < 0 || full <= 0 || remaining > full ||
		    full > 2 * FLIP_DESIGN_MAH) {
			remaining = 0;
			full = 0;
		}
	}
	mutex_lock(&f->lock);
	if (!running(f))
		goto out;
	if (generation != f->generation) {
		mod_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(SAMPLE_MS));
		goto out;
	}
	if (!ret) {
		/* Preserve a recent heat warning even when the policy rejects
		 * this reading. Never use it to control the charger.
		 */
		f->hot_flip = s.flip_dc;
		f->hot_main = s.main_dc;
		f->hot_until = s.flip_dc >= 400 || s.main_dc >= 400 ?
			       start + 30000 : 0;
		why = "read-charger";
		ret = read_charger(f, &s);
	}
	/* One transient GLINK miss at a cable edge. The old sample keeps
	 * its original deadline and can never grant a new output.
	 */
	if (ret == -EAGAIN && !strcmp(why, "read-main") && !f->main_again &&
	    now_ms() - start < SAMPLE_MS &&
	    (!f->fresh || now_ms() - f->last_ms < expiry_ms(f))) {
		bool fresh = f->fresh;

		f->main_again = true;
		if (!stop_outputs(f, "cable-changing", 0, &s, watch_age()))
			f->fresh = fresh;
		f->retry_at = now_ms() + SAMPLE_MS;
		mod_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(SAMPLE_MS));
		goto out;
	}
	if (!ret)
		f->main_again = false;
	if (ret == -EUCLEAN)
		f->latched = true;
	if (ret || now_ms() - start >= SAMPLE_MS ||
	    (f->fresh && now_ms() - f->last_ms >= expiry_ms(f))) {
		if (!ret)
			why = now_ms() - start >= SAMPLE_MS ? "slow-read" : "sample-expired";
		defer_sample(f, ret ?: -ETIMEDOUT, why, &s, watch_age());
		goto out;
	}
	f->sample_start = start;
	/* Both source readings succeeded in this same fresh sample, even
	 * when disabled or latched. Neither an error nor disagreement clears
	 * a cable session. Leave the full and actuator latches untouched.
	 */
	if (!s.online && !s.vbus) {
		usb_unplugged(&f->cycle.policy);
		f->surface_cooling_state = 0;
	}
	s.cooling = f->cooling;
	s.surface_cooling_state = f->surface_cooling_state;
	if (!f->ctl.applied.ma && (s.charge_state == 1 || s.charge_state == 2)) {
		f->latched = true;
		defer_sample(f, -EIO, "unexpected-charge", &s, watch_age());
		goto out;
	}
	if (f->authorized && !f->latched) {
		held = f->cycle.policy.full;
		s.full_mah = full;
		why = auto_demand(&f->cycle, &s, &d, now_ms());
		if (why) {
			if (f->cycle.policy.locked || (!strcmp(why, "flip-current") && s.flip_ma > 0) ||
			    !strcmp(why, "protection"))
				f->latched = true;
			/* A complete sample with asynchronous cable indicators.
			 * Isolate and restart qualification, but publish the data.
			 */
			if (!strcmp(why, "input-disagreement")) {
				ret = stop_outputs(f, why, 0, &s, watch_age());
				f->retry_at = now_ms() + SAMPLE_MS;
				if (!ret)
					goto publish;
				mod_delayed_work(system_unbound_wq, &f->poll,
						 msecs_to_jiffies(SAMPLE_MS));
				goto out;
			}
			if (!strcmp(why, "source-change") || !strcmp(why, "evened-out") ||
			    !strcmp(why, "full") || !strcmp(why, "paired-gap") ||
			    !strcmp(why, "deficit-30s") || weak_charge_stop(f, &s, why)) {
				stop_outputs(f, why, 0, &s, watch_age());
				mod_delayed_work(system_unbound_wq, &f->poll,
						 msecs_to_jiffies(SAMPLE_MS));
			} else {
				defer_sample(f, -ECANCELED, why, &s, watch_age());
			}
			goto out;
		}
	}
	if (f->cycle.mode == WALL && d.ma && !watching) {
		/* No connected path or CE may wait for the guarded join. */
		ret = inhibit(&f->ctl);
		if (!ret)
			ret = confirm(&f->ctl, (struct demand){0});
		if (!ret)
			ret = expect_bits(&f->ctl, STATUS1, 0x18, 0);
		if (ret || now_ms() - f->sample_start >= SAMPLE_MS) {
			defer_sample(f, ret ?: -ETIMEDOUT, "watch-pre-inhibit",
				     &s, watch_age());
			goto out;
		}
		f->ctl.applied = (struct demand){0};
		f->ctl.valid = 1;
		/* Join may sleep; take a fresh sample before any enable. */
		ret = core_start(&wdd);
		if (ret) {
			defer_sample(f, ret, "watch-start", &s, watch_age());
			goto out;
		}
		f->fresh = false;
		/* Joining applied no charger settings. */
		f->cycle.previous = 0;
		f->cycle.policy.budget_ma = 0;
		f->cycle.policy.deficit_until_ms = 0;
		stage_start(&f->cycle.stage, now_ms());
		mod_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(500));
		goto out;
	}
	if (((d.path || d.ma) && !permitted(f)) || (watching && !d.ma)) {
		defer_sample(f, -EAGAIN, "permission-ended", &s, watch_age());
		goto out;
	}
	ret = apply_demand(&f->ctl, d);
	/* Keep transaction failures distinct from a successful but late poll.
	 * Cable status and an isolated input limit change can refuse softly.
	 */
	if (ret && ret != -EAGAIN && !(ret == -EPERM && !permitted(f)))
		f->latched = true;
	if (!ret && now_ms() - start >= SAMPLE_MS)
		ret = -ETIMEDOUT;
	if (!ret && watching)
		ret = core_ping(&wdd);
	if (ret) {
		defer_sample(f, ret, "apply-or-watch", &s, watch_age());
		goto out;
	}
	if (d.ma || d.path)
		f->reason = NULL;
publish:
	/* Android uses 100 s on battery. Bound our reversal detection more
	 * tightly. Events, a change of path or load, or any reversal restore
	 * one-second polling. Compare before use_moved changes the path.
	 */
	if (!f->fresh || s.online || s.vbus ||
	    (f->authorized && (d.path != BOTH || f->cycle.use.path != BOTH)) ||
	    s.flip_ma > 0 || s.flip_ma - f->last.flip_ma > 50 ||
	    f->last.flip_ma - s.flip_ma > 50 || s.flip_dc >= 390 || s.main_dc >= 390)
		f->slow_after = now_ms() + 10000;
	f->interval_ms = now_ms() >= f->slow_after ? 10000 : SAMPLE_MS;
	if (using_pack(f))
		use_moved(&f->cycle.use, d.path, now_ms());
	if (watching)
		dev_info_ratelimited(&f->sgm->dev,
			"flip-normal path=%d set=%d main=%d/%d/%d flip=%d/%d/%d\n",
			d.path, d.ma, s.main_mv, s.main_ma, s.main_dc,
			s.flip_mv, s.flip_ma, s.flip_dc);
	if (!f->fresh || full != f->full_mah || s.soc != f->last.soc ||
	    s.charge_state != f->last.charge_state ||
	    (s.flip_ma < 0) != (f->last.flip_ma < 0))
		power_supply_changed(f->psy);
	f->remaining_mah = remaining;
	f->full_mah = full;
	f->last = s;
	f->fresh = true;
	if (!f->healthy_since)
		f->healthy_since = now_ms();
	if (now_ms() - f->healthy_since >= 300000)
		f->failures = 0;
	f->last_error = 0;
	f->last_ms = now_ms();
	mod_delayed_work(system_unbound_wq, &f->expiry, msecs_to_jiffies(expiry_ms(f)));
	queue_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(f->interval_ms));
out:
	/* Report after any required inhibit. */
	if (!held && f->cycle.policy.full)
		dev_info(&f->sgm->dev,
			 "flip-full done=%d soc100=%d fc=%d voltage=%d mv=%d soc=%d full_mah=%d\n",
			 s.done, s.soc == 100, !!(s.flags & 512), s.flip_mv >= 4480,
			 s.flip_mv, s.soc, full);
	if (held > 0 && !f->cycle.policy.full)
		dev_info(&f->sgm->dev, "flip-rearm used_ma_ms=%llu full_mah=%d soc=%d\n",
			 f->cycle.policy.used_ma_ms, f->cycle.policy.reference_mah, s.soc);
	mutex_unlock(&f->lock);
}

static void refresh(struct flip *f)
{
	mutex_lock(&f->lock);
	f->slow_after = now_ms() + 10000;
	if (running(f))
		mod_delayed_work(system_unbound_wq, &f->poll,
				 msecs_to_jiffies(max_t(s64, 0, f->retry_at - now_ms())));
	mutex_unlock(&f->lock);
}

static int max_cooling(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = 4;
	return 0;
}

static int get_cooling(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct flip *f = cdev->devdata;

	*state = READ_ONCE(f->cooling);
	return 0;
}

static int set_cooling(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct flip *f = cdev->devdata;

	if (state > 4)
		return -EINVAL;
	mutex_lock(&f->lock);
	WRITE_ONCE(f->cooling, state);
	mutex_unlock(&f->lock);
	refresh(f);
	return 0;
}

static const struct thermal_cooling_device_ops cooling_ops = {
	.get_max_state = max_cooling,
	.get_cur_state = get_cooling,
	.set_cur_state = set_cooling,
};

static int supply_event(struct notifier_block *nb, unsigned long evt, void *ptr)
{
	struct flip *f = container_of(nb, struct flip, nb);
	struct power_supply *psy = ptr;

	if (evt == PSY_EVENT_PROP_CHANGED &&
	    (!strcmp(psy->desc->name, "qcom-battmgr-usb") ||
	     !strcmp(psy->desc->name, "qcom-battmgr-bat")))
		refresh(f);
	return NOTIFY_OK;
}

static irqreturn_t chip_irq(int irq, void *data)
{
	struct flip *f = data;

	mutex_lock(&f->lock);
	if (running(f) && using_pack(f) && expect_bits(&f->ctl, STATUS2, 0x84, 0))
		stop_outputs(f, "power-returned", -EIO, &f->last, watch_age());
	mutex_unlock(&f->lock);
	refresh(f);
	return IRQ_HANDLED;
}

/* No I2C in either consumer. The governor and monitor see one sample. */
static int pack_temp(struct thermal_zone_device *tz, int *temp)
{
	struct flip *f = thermal_zone_device_priv(tz);
	int ret = -EAGAIN;

	mutex_lock(&f->lock);
	if (f->fresh && now_ms() - f->last_ms < expiry_ms(f) &&
	    f->last.main_dc >= -400 && f->last.main_dc <= 1000 &&
	    f->last.flip_dc >= -400 && f->last.flip_dc <= 1000) {
		*temp = max(f->last.main_dc, f->last.flip_dc) * 100;
		ret = 0;
	}
	mutex_unlock(&f->lock);
	return ret;
}

static const struct thermal_zone_device_ops zone_ops = {
	.get_temp = pack_temp,
};

static ssize_t monitor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct flip *f = power_supply_get_drvdata(psy);
	struct reading *s = &f->last;
	ssize_t n;

	mutex_lock(&f->lock);
	if ((!f->fresh || now_ms() - f->last_ms >= expiry_ms(f)) &&
	    now_ms() < f->hot_until)
		n = sysfs_emit(buf, "error %d %u %d %d %d %d %d\n", f->last_error,
			       f->failures, f->latched, f->fault_history, f->live_fault,
			       f->hot_flip, f->hot_main);
	else if (!f->fresh || now_ms() - f->last_ms >= expiry_ms(f))
		n = sysfs_emit(buf, "error %d %u %d %d %d\n", f->last_error,
			       f->failures, f->latched, f->fault_history, f->live_fault);
	else
		n = sysfs_emit(buf, "v1 %d %d %d %d %d %d %d %d %d %d %d %d\n",
			       s->flip_dc, s->die_dc, s->flip_ma, s->flip_mv, s->soc,
			       s->charge_state, s->main_dc, s->main_ma, s->flags,
			       f->latched, f->fault_history, f->live_fault);
	mutex_unlock(&f->lock);
	return n;
}
/* Observe configuration under the driver lock. Do not consume REG09. */
static ssize_t registers_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct flip *f = power_supply_get_drvdata(psy);
	static const int regs[] = { ENABLE, FCC, STATUS1, PART, TIMERS, FLOAT_V, TRIM };
	int val[ARRAY_SIZE(regs)];
	unsigned int i;

	mutex_lock(&f->lock);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		val[i] = read_chip(&f->ctl, regs[i]);
		if (val[i] < 0) {
			mutex_unlock(&f->lock);
			return val[i];
		}
	}
	mutex_unlock(&f->lock);
	return sysfs_emit(buf, "%d %d %d %d %d %d %d\n", val[0], val[1], val[2],
			  val[3], val[4], val[5], val[6]);
}
/* A single boot-scoped switch. Writing zero invalidates any in-flight poll. */
static int set_enabled(struct flip *f, bool on)
{
	int ret = 0;

	mutex_lock(&f->lock);
	if (!on) {
		f->authorized = false;
		if (running(f))
			ret = stop_outputs(f, "disabled", 0, &f->last, watch_age());
		else if (f->retry_stop || watching)
			ret = -EIO;
	} else if (!f->ready || !running(f) || f->latched || f->retry_stop) {
		ret = -EBUSY;
	} else if (!f->authorized) {
		f->generation++;
		f->authorized = true;
		f->reason = NULL;
		reset_cycle(&f->cycle, now_ms());
		mod_delayed_work(system_unbound_wq, &f->poll, 0);
	}
	mutex_unlock(&f->lock);
	return ret;
}

static ssize_t enabled_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct flip *f = power_supply_get_drvdata(dev_get_drvdata(dev));
	ssize_t ret;

	mutex_lock(&f->lock);
	ret = sysfs_emit(buf, "%d\n", f->authorized);
	mutex_unlock(&f->lock);
	return ret;
}

static ssize_t enabled_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct flip *f = power_supply_get_drvdata(dev_get_drvdata(dev));
	int ret;

	if (!sysfs_streq(buf, "0") && !sysfs_streq(buf, "1"))
		return -EINVAL;
	ret = set_enabled(f, sysfs_streq(buf, "1"));
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_RW(enabled);

/* A separate cap from the OF thermal governor. Userspace supplies only
 * its table index; it cannot grant charge or write the charger directly.
 */
static ssize_t surface_cooling_state_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct flip *f = power_supply_get_drvdata(dev_get_drvdata(dev));
	ssize_t ret;

	mutex_lock(&f->lock);
	ret = sysfs_emit(buf, "%u\n", f->surface_cooling_state);
	mutex_unlock(&f->lock);
	return ret;
}

static ssize_t surface_cooling_state_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct flip *f = power_supply_get_drvdata(dev_get_drvdata(dev));
	unsigned int state;
	int ret = kstrtouint(buf, 10, &state);

	if (ret)
		return ret;
	if (state > 3)
		return -EINVAL;
	mutex_lock(&f->lock);
	if (f->surface_cooling_state != state) {
		f->surface_cooling_state = state;
		if (running(f))
			mod_delayed_work(system_unbound_wq, &f->poll,
					 msecs_to_jiffies(max_t(s64, 0, f->retry_at - now_ms())));
	}
	mutex_unlock(&f->lock);
	return count;
}
static DEVICE_ATTR_RW(surface_cooling_state);

static const char *pack_state(struct flip *f)
{
	if (f->retry_stop)
		return "off-unconfirmed";
	if (f->latched)
		return "fault";
	if (!f->authorized)
		return "disabled";
	if (f->suspended)
		return "suspended";
	if (!f->fresh || now_ms() - f->last_ms >= expiry_ms(f))
		return "unavailable";
	if (!sane(&f->last))
		return "out-of-range";
	if (f->ctl.applied.path == BOTH)
		return "direct";
	if (f->ctl.applied.path == RESISTIVE)
		return "resistor";
	if (f->ctl.applied.ma)
		return "charge-enabled";
	if (f->cycle.policy.full)
		return "full";
	if (f->cycle.pending)
		return "qualifying";
	if (f->cycle.retry || now_ms() < f->cycle.rest_until ||
	    f->cycle.policy.usb_stops > 3 || now_ms() < f->cycle.policy.retry_usb_ms)
		return "paused";
	return "idle";
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct flip *f = power_supply_get_drvdata(dev_get_drvdata(dev));
	ssize_t ret;

	mutex_lock(&f->lock);
	ret = sysfs_emit(buf, "%s enabled=%d fcc_ma=%d input_ma=%d watch=%d interval_ms=%d last_stop=%s\n",
			 pack_state(f), f->authorized, f->ctl.valid ? f->ctl.applied.ma : -1,
			 f->ctl.valid ? f->ctl.applied.input_ma : -1, watching,
			 f->interval_ms, f->reason ?: "none");
	mutex_unlock(&f->lock);
	return ret;
}
static DEVICE_ATTR_RO(state);

static DEVICE_ATTR_RO(registers);
static DEVICE_ATTR_RO(monitor);

static struct attribute *flip_attrs[] = {
	&dev_attr_enabled.attr,
	&dev_attr_surface_cooling_state.attr,
	&dev_attr_state.attr,
	&dev_attr_monitor.attr,
	&dev_attr_registers.attr,
	NULL,
};
ATTRIBUTE_GROUPS(flip);

static const enum power_supply_property properties[] = {
	POWER_SUPPLY_PROP_SCOPE, POWER_SUPPLY_PROP_STATUS, POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW, POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP, POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_NOW, POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

static int flip_property(struct power_supply *psy, enum power_supply_property prop,
			 union power_supply_propval *val)
{
	struct flip *f = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&f->lock);
	if (prop == POWER_SUPPLY_PROP_SCOPE) {
		val->intval = POWER_SUPPLY_SCOPE_DEVICE;
	} else if (prop == POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN) {
		val->intval = FLIP_DESIGN_MAH * 1000;
	} else if (prop == POWER_SUPPLY_PROP_HEALTH) {
		val->intval = f->latched ? POWER_SUPPLY_HEALTH_UNSPEC_FAILURE :
			      POWER_SUPPLY_HEALTH_UNKNOWN;
	} else if (!f->fresh || !sane(&f->last) ||
		   now_ms() - f->last_ms >= expiry_ms(f)) {
		ret = -ENODATA;
	} else {
		switch (prop) {
		case POWER_SUPPLY_PROP_STATUS:
			if (f->latched || f->retry_stop)
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			else if (f->ctl.applied.path && f->last.flip_ma < 0)
				val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			else if (f->cycle.policy.full)
				val->intval = POWER_SUPPLY_STATUS_FULL;
			else if (f->ctl.applied.ma && f->last.charge_state && f->last.flip_ma > 0)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_NOW:
			val->intval = f->last.flip_mv * 1000;
			break;
		case POWER_SUPPLY_PROP_CURRENT_NOW:
			val->intval = f->last.flip_ma * 1000;
			break;
		case POWER_SUPPLY_PROP_CHARGE_NOW:
		case POWER_SUPPLY_PROP_CHARGE_FULL:
			if (!f->full_mah)
				ret = -ENODATA;
			else if (prop == POWER_SUPPLY_PROP_CHARGE_NOW)
				val->intval = f->remaining_mah * 1000;
			else
				val->intval = f->full_mah * 1000;
			break;
		case POWER_SUPPLY_PROP_CAPACITY:
			val->intval = f->last.soc;
			break;
		case POWER_SUPPLY_PROP_TEMP:
			val->intval = f->last.flip_dc;
			break;
		default:
			ret = -EINVAL;
		}
	}
	mutex_unlock(&f->lock);
	return ret;
}

static const struct power_supply_desc supply = {
	.name = "oneli-flip",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = properties,
	.num_properties = ARRAY_SIZE(properties),
	.get_property = flip_property,
};

static int quiesce(struct flip *f, bool permanent)
{
	int ret;

	mutex_lock(&f->lock);
	f->stopped |= permanent;
	if (permanent)
		f->authorized = false;
	f->suspended = true;
	ret = stop_outputs(f, permanent ? "shutdown" : "suspend", 0, &f->last, watch_age());
	if (ret)
		ret = stop_outputs(f, permanent ? "shutdown" : "suspend", 0, &f->last, watch_age());
	if (ret && !permanent) {
		f->suspended = false;
		mod_delayed_work(system_unbound_wq, &f->expiry, 0);
		mutex_unlock(&f->lock);
		mod_delayed_work(system_unbound_wq, &f->poll, msecs_to_jiffies(SAMPLE_MS));
		return ret;
	}
	mutex_unlock(&f->lock);
	cancel_delayed_work_sync(&f->poll);
	cancel_delayed_work_sync(&f->expiry);
	return ret;
}

static void shutdown_flip(struct i2c_client *client)
{
	quiesce(i2c_get_clientdata(client), true);
}

static void remove_flip(struct i2c_client *client)
{
	struct flip *f = i2c_get_clientdata(client);

	unregister_pm_notifier(&f->pm);
	shutdown_flip(client);
	power_supply_unreg_notifier(&f->nb);
}

static int resume_flip(struct device *dev)
{
	struct flip *f = dev_get_drvdata(dev);

	mutex_lock(&f->lock);
	f->suspended = false;
	if (f->retry_stop)
		stop_outputs(f, "resume-retry", -EIO, &f->last, watch_age());
	mutex_unlock(&f->lock);
	refresh(f);
	return 0;
}

/* Before the freezer and CPU hotplug shutdown, while I2C still works. */
static int sleep_event(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct flip *f = container_of(nb, struct flip, pm);

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		return quiesce(f, false) ? NOTIFY_BAD : NOTIFY_OK;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		resume_flip(&f->sgm->dev);
	}
	return NOTIFY_DONE;
}

static int probe_flip(struct i2c_client *client)
{
	static const char * const names[] = { "charge-enable", "low-load", "high-load" };
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { };
	struct thermal_cooling_device *cdev;
	struct thermal_zone_device *tz;
	struct flip *f;
	u32 ua;
	int i, ret;

	if (!of_machine_is_compatible("motorola,oneli") || client->addr != 0x6b ||
	    !of_device_is_compatible(dev->of_node, "motorola,oneli-flip") || client->irq <= 0)
		return -ENODEV;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA |
				     I2C_FUNC_SMBUS_READ_WORD_DATA))
		return -EOPNOTSUPP;
	ret = claim_watch(dev);
	if (ret)
		return ret;
	f = devm_kzalloc(dev, sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->sgm = client;
	f->ctl.pin = set_line;
	f->ctl.read = read_chip;
	f->ctl.write = write_chip;
	mutex_init(&f->lock);
	INIT_DELAYED_WORK(&f->poll, poll_pack);
	INIT_DELAYED_WORK(&f->expiry, expire);
	i2c_set_clientdata(client, f);
	if (expect_bits(&f->ctl, PART, 0x78, 0x68))
		return -ENODEV;
	f->bq = devm_i2c_new_dummy_device(dev, client->adapter, 0x55);
	if (IS_ERR(f->bq))
		return PTR_ERR(f->bq);
	for (i = 0; i < LINE_COUNT; i++) {
		f->gpio[i] = devm_gpiod_get(dev, names[i], GPIOD_ASIS);
		if (IS_ERR(f->gpio[i]))
			return dev_err_probe(dev, PTR_ERR(f->gpio[i]), "missing GPIO\n");
		if (!!gpiod_is_active_low(f->gpio[i]) != (i == CE))
			return -EINVAL;
		ret = gpiod_direction_output(f->gpio[i], 0);
		if (ret)
			return ret;
	}
	ret = inhibit(&f->ctl);
	if (ret)
		return dev_err_probe(dev, ret, "initial inhibit failed\n");
	f->suspended = true;
	f->first_fault_read = true;
	if (of_property_read_bool(dev->of_node, "motorola,paired-power") ||
	    of_property_count_u32_elems(dev->of_node, "constant-charge-current-max-microamp") != 1 ||
	    of_property_read_u32(dev->of_node, "constant-charge-current-max-microamp", &ua) ||
	    trial_limit_ma(1, ua) != 300)
		return -EINVAL;
	cfg.attr_grp = flip_groups;
	cfg.drv_data = f;
	f->psy = devm_power_supply_register(dev, &supply, &cfg);
	if (IS_ERR(f->psy))
		return PTR_ERR(f->psy);
	cdev = devm_thermal_of_cooling_device_register(dev, 0, "oneli-flip",
						       f, &cooling_ops);
	if (IS_ERR(cdev))
		return PTR_ERR(cdev);
	tz = devm_thermal_of_zone_register(dev, 0, f, &zone_ops);
	if (IS_ERR(tz))
		return PTR_ERR(tz);
	ret = devm_request_threaded_irq(dev, client->irq, NULL, chip_irq,
					IRQF_ONESHOT, dev_name(dev), f);
	if (ret)
		return ret;
	f->nb.notifier_call = supply_event;
	ret = power_supply_reg_notifier(&f->nb);
	if (ret)
		return ret;
	f->pm.notifier_call = sleep_event;
	f->pm.priority = 1; /* Inhibit and leave before system watchdog suspend. */
	ret = register_pm_notifier(&f->pm);
	if (ret) {
		power_supply_unreg_notifier(&f->nb);
		return ret;
	}
	mutex_lock(&f->lock);
	f->ready = true;
	mutex_unlock(&f->lock);
	return resume_flip(dev);
}

static const struct of_device_id flip_ids[] = {
	{ .compatible = "motorola,oneli-flip" },
	{ }
};
MODULE_DEVICE_TABLE(of, flip_ids);

static struct i2c_driver oneli_flip_driver = {
	.driver = {
		.name = "oneli-flip",
		.of_match_table = flip_ids,
		.suppress_bind_attrs = true,
	},
	.probe = probe_flip,
	.remove = remove_flip,
	.shutdown = shutdown_flip,
};
static int __init normal_init(void)
{
	int ret = core_init();

	if (ret)
		return ret;
	ret = i2c_add_driver(&oneli_flip_driver);
	if (ret)
		core_exit();
	return ret;
}
module_init(normal_init);

static void __exit normal_exit(void)
{
	i2c_del_driver(&oneli_flip_driver);
	core_exit();
}
module_exit(normal_exit);

MODULE_DESCRIPTION("Motorola Oneli paired flip battery controller");
MODULE_LICENSE("GPL");
