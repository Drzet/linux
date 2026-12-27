/* SPDX-License-Identifier: GPL-2.0-only */
/* SGM41516D Rev A.2 pp. 38-47. All GPIO values are logical. */
#ifndef ONELI_CONTROL_H
#define ONELI_CONTROL_H
#include "oneli_policy.h"

enum line { CE, LOW_LOAD, HIGH_LOAD, LINE_COUNT };
struct control {
	int (*pin)(struct control *c, enum line id, int val);
	int (*read)(struct control *c, int reg);
	int (*write)(struct control *c, int reg, int val);
	struct demand applied;
	int valid;
};

enum sgm_reg {
	INPUT = 0, ENABLE = 1, FCC = 2, PRETERM = 3, FLOAT_V = 4,
	TIMERS = 5, MISC = 7, STATUS1 = 8, FAULT = 9, STATUS2 = 10,
	PART = 11, TEMP_CTRL = 13, DETECT = 14, TRIM = 15
};

static inline int expect_bits(struct control *c, int reg, int mask, int val)
{
	int got = c->read(c, reg);

	if (got < 0)
		return got;
	if ((got & mask) == val)
		return 0;
	/* Source detection can change IINDPM, never excuse a HiZ change. */
	if (reg == INPUT && !((got ^ val) & mask & ~0x1f))
		return -EAGAIN;
	if (reg == STATUS1 || reg == STATUS2)
		return -EAGAIN;
	return -EIO;
}

static inline int program_bits(struct control *c, int reg, int mask, int val)
{
	int old = c->read(c, reg);
	int ret;

	if (old < 0)
		return old;
	if ((old & mask) != val) {
		ret = c->write(c, reg, (old & ~mask) | val);
		if (ret < 0)
			return -EIO;
	}
	return expect_bits(c, reg, mask, val);
}

/* Keep trying independent barriers even when the first one fails. */
static inline int inhibit(struct control *c)
{
	int ret;

	c->valid = 0;
	ret = c->pin(c, CE, 0);
	ret |= c->pin(c, HIGH_LOAD, 0);
	ret |= c->pin(c, LOW_LOAD, 0);
	ret |= program_bits(c, ENABLE, 0x10, 0);
	ret |= program_bits(c, FCC, 0x3f, 0);
	return ret ? -EIO : 0;
}

static inline int limits(struct control *c, struct demand d, int set)
{
	int (*op)(struct control *ctl, int reg, int mask, int val);
	int reg, trim, ret;

	switch (d.target_mv) {
	case 4248:
		reg = 12;
		trim = 1;
		break;
	case 4296:
		reg = 14;
		trim = 2;
		break;
	case 4344:
		reg = 15;
		trim = 2;
		break;
	case 4480:
		reg = 20;
		trim = 3;
		break;
	default:
		return -EINVAL;
	}
	op = set ? program_bits : expect_bits;
	/* Disable watchdog (expiry enables default charging), keep
	 * termination and safety timer enabled. Never raise CE permission
	 * until both parts of the voltage encoding are verified.
	 */
	ret = op(c, TIMERS, 0xba, 0x88);
	if (!ret)
		ret = op(c, TEMP_CTRL, 1, 1);
	if (!ret)
		ret = op(c, TRIM, 0xd0, trim << 6);
	if (!ret)
		ret = op(c, FLOAT_V, 0xff, (reg << 3) | 1);
	if (!ret)
		ret = op(c, PRETERM, 0xff, 0x21); /* 180/120 mA */
	/* Verify FCC before allowing an input-only mismatch to retry.
	 * Preserve the programming order with CE inhibited.
	 */
	if (!ret && !set)
		ret = expect_bits(c, FCC, 0x3f, d.ma / 60);
	if (!ret)
		ret = op(c, INPUT, 0x9f, d.input_ma / 100 - 1);
	if (!ret && set)
		ret = program_bits(c, FCC, 0x3f, d.ma / 60);
	return ret;
}

static inline int confirm(struct control *c, struct demand d)
{
	int ret;

	ret = expect_bits(c, ENABLE, 0x30, d.ma ? 0x10 : 0);
	if (ret)
		return ret;
	if (!d.ma)
		return expect_bits(c, FCC, 0x3f, 0);
	return limits(c, d, 0);
}

/* Check the old profile before changing it. A surprise reset is a fault,
 * not permission to start a fresh charge cycle. No writes on steady state.
 */
static inline int apply_demand(struct control *c, struct demand d)
{
	int ret = -EINVAL;

	if (d.path < ISOLATE || d.path > BOTH ||
	    (d.ma && (d.path != ISOLATE || d.ma < 180 || d.ma > 1200 ||
		      d.ma % 60 || d.input_ma < 200 || d.input_ma > 1200 ||
		      d.input_ma % 100)) || (!d.ma && d.input_ma))
		goto fail;
	/* On a stop request drop permission before any bus read. */
	if (c->valid && !d.ma && !d.path && (c->applied.ma || c->applied.path)) {
		ret = inhibit(c);
		if (ret)
			goto fail;
		goto complete;
	}
	if (c->valid) {
		ret = confirm(c, c->applied);
		if (ret)
			goto fail;
		if (d.path == c->applied.path && d.ma == c->applied.ma &&
		    d.input_ma == c->applied.input_ma &&
		    d.target_mv == c->applied.target_mv)
			return 0;
	}
	ret = inhibit(c);
	if (ret)
		goto fail;
	if (d.ma) {
		ret = limits(c, d, 1);
		if (!ret)
			ret = program_bits(c, ENABLE, 0x30, 0x10);
		if (!ret)
			ret = confirm(c, d);
		if (!ret)
			ret = expect_bits(c, STATUS1, 6, 4);
		if (!ret)
			ret = expect_bits(c, STATUS2, 0x84, 0x80);
		if (!ret)
			ret = confirm(c, d);
		if (!ret)
			ret = c->pin(c, CE, 1);
	} else if (d.path != ISOLATE) {
		ret = expect_bits(c, STATUS2, 0x80, 0);
		if (!ret)
			ret = c->pin(c, LOW_LOAD, 1);
		if (!ret && d.path == BOTH)
			ret = c->pin(c, HIGH_LOAD, 1);
	}
	if (ret)
		goto fail;
complete:
	c->applied = d;
	c->valid = 1;
	return 0;
fail:
	if (inhibit(c))
		return -EIO;
	return ret;
}
#endif
