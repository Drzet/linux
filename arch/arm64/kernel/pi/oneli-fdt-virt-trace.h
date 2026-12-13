/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Test-only record in the final 64 bytes of the permanent output section.
 * The transaction capacity excludes this record. No seed values are stored.
 */
struct oneli_virt_trace {
	u64 original, selected, early_chosen, feature;
	u64 source_retired, rejected_unchanged, seed_consumed, source_bytes;
};
