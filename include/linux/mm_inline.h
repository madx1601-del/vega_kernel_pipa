/* SPDX-License-Identifier: GPL-2.0 */
#ifndef LINUX_MM_INLINE_H
#define LINUX_MM_INLINE_H

#include <linux/huge_mm.h>
#include <linux/swap.h>
#include <linux/jump_label.h>

/**
 * page_is_file_cache - should the page be on a file LRU or anon LRU?
 * @page: the page to test
 *
 * Returns 1 if @page is page cache page backed by a regular filesystem,
 * or 0 if @page is anonymous, tmpfs or otherwise ram or swap backed.
 * Used by functions that manipulate the LRU lists, to sort a page
 * onto the right LRU list.
 *
 * We would like to get this info without a page flag, but the state
 * needs to survive until the page is last deleted from the LRU, which
 * could be as far down as __page_cache_release.
 */
static inline int page_is_file_cache(struct page *page)
{
	return !PageSwapBacked(page);
}

static __always_inline void __update_lru_size(struct lruvec *lruvec,
				enum lru_list lru, enum zone_type zid,
				int nr_pages)
{
	struct pglist_data *pgdat = lruvec_pgdat(lruvec);

	lockdep_assert_held(&lruvec->lru_lock);
	WARN_ON_ONCE(nr_pages != (int)nr_pages);

	__mod_node_page_state(pgdat, NR_LRU_BASE + lru, nr_pages);
	__mod_zone_page_state(&pgdat->node_zones[zid],
				NR_ZONE_LRU_BASE + lru, nr_pages);
}

#ifdef CONFIG_LRU_GEN

extern bool lru_gen_enabled_flag;
extern unsigned long lru_gen_caps;

struct lru_gen_diag_pcpu {
	unsigned long evicted[ANON_AND_FILE];
	unsigned long refaulted[ANON_AND_FILE];
	unsigned long restored[ANON_AND_FILE];
	unsigned long scanned[ANON_AND_FILE];
	unsigned long isolated[ANON_AND_FILE];
	unsigned long protected_cnt[ANON_AND_FILE];
	unsigned long pick_anon_lag;
	unsigned long pick_ctrl[ANON_AND_FILE];
	unsigned long age_node_calls;
	unsigned long age_node_walks;
	unsigned long age_node_memcgs;
	unsigned long inc_max_seq_cnt;
	unsigned long walk_calls;
	unsigned long walk_mms;
	unsigned long walk_young;
	unsigned long look_around_young;
	unsigned long file_retry_inc;
	unsigned long fallback_to_anon;
	unsigned long fb_low_prio;
	unsigned long fb_min_gen;
	unsigned long file_skip_nonempty;
	unsigned long file_clamped_anon;
	unsigned long putback_next[ANON_AND_FILE];
	unsigned long putback_active[ANON_AND_FILE];
};

DECLARE_PER_CPU(struct lru_gen_diag_pcpu, lru_gen_diag);

static inline bool lru_gen_enabled(void)
{
	return likely(READ_ONCE(lru_gen_enabled_flag));
}

static inline bool lru_gen_mm_walk_enabled(void)
{
	return !!(READ_ONCE(lru_gen_caps) & BIT(LRU_GEN_MM_WALK));
}

static inline bool lru_gen_in_fault(void)
{
	return current->in_lru_fault;
}

static inline int lru_gen_from_seq(unsigned long seq)
{
	return seq % MAX_NR_GENS;
}

static inline int lru_hist_from_seq(unsigned long seq)
{
	return seq % NR_HIST_GENS;
}

static inline int lru_tier_from_refs(int refs, bool workingset)
{
	VM_WARN_ON_ONCE(refs > BIT(LRU_REFS_WIDTH));
	/* see LRU_REFS_FLAGS in mmzone.h */
	return workingset ? MAX_NR_TIERS - 1 : order_base_2(refs);
}

static inline int page_lru_refs(struct page *page)
{
	unsigned long flags = READ_ONCE(page->flags);

	if (!(flags & BIT(PG_referenced)))
		return 0;
	return ((flags & LRU_REFS_MASK) >> LRU_REFS_PGOFF) + 1;
}

static inline int page_lru_gen(struct page *page)
{
	unsigned long flags = READ_ONCE(page->flags);

	return (int)((flags & LRU_GEN_MASK) >> LRU_GEN_PGOFF) - 1;
}

static inline bool lru_gen_is_active(struct lruvec *lruvec, int gen)
{
	unsigned long max_seq = lruvec->lrugen.max_seq;

	VM_WARN_ON_ONCE(gen >= MAX_NR_GENS);
	return gen == lru_gen_from_seq(max_seq) ||
	       gen == lru_gen_from_seq(max_seq - 1);
}

static inline void lru_gen_update_size(struct lruvec *lruvec, struct page *page,
				       int old_gen, int new_gen)
{
	int type = page_is_file_cache(page);
	int zone = page_zonenum(page);
	int delta = hpage_nr_pages(page);
	enum lru_list lru = type * LRU_INACTIVE_FILE;
	struct lru_gen_struct *lrugen = &lruvec->lrugen;

	VM_WARN_ON_ONCE(old_gen != -1 && old_gen >= MAX_NR_GENS);
	VM_WARN_ON_ONCE(new_gen != -1 && new_gen >= MAX_NR_GENS);
	VM_WARN_ON_ONCE(old_gen == -1 && new_gen == -1);

	if (old_gen >= 0)
		WRITE_ONCE(lrugen->nr_pages[old_gen][type][zone],
			   lrugen->nr_pages[old_gen][type][zone] - delta);
	if (new_gen >= 0)
		WRITE_ONCE(lrugen->nr_pages[new_gen][type][zone],
			   lrugen->nr_pages[new_gen][type][zone] + delta);

	/* addition */
	if (old_gen < 0) {
		if (lru_gen_is_active(lruvec, new_gen))
			lru += LRU_ACTIVE;
		__update_lru_size(lruvec, lru, zone, delta);
#ifdef CONFIG_MEMCG
		mem_cgroup_update_lru_size(lruvec, lru, zone, delta);
#endif
		return;
	}

	/* deletion */
	if (new_gen < 0) {
		if (lru_gen_is_active(lruvec, old_gen))
			lru += LRU_ACTIVE;
		__update_lru_size(lruvec, lru, zone, -delta);
#ifdef CONFIG_MEMCG
		mem_cgroup_update_lru_size(lruvec, lru, zone, -delta);
#endif
		return;
	}

	/* promotion */
	if (!lru_gen_is_active(lruvec, old_gen) &&
	    lru_gen_is_active(lruvec, new_gen)) {
		__update_lru_size(lruvec, lru, zone, -delta);
		__update_lru_size(lruvec, lru + LRU_ACTIVE, zone, delta);
#ifdef CONFIG_MEMCG
		mem_cgroup_update_lru_size(lruvec, lru, zone, -delta);
		mem_cgroup_update_lru_size(lruvec, lru + LRU_ACTIVE, zone, delta);
#endif
	}
}

static inline unsigned long lru_gen_page_seq(struct lruvec *lruvec,
					     struct page *page,
					     bool reclaiming)
{
	int gen;
	int type = page_is_file_cache(page);
	struct lru_gen_struct *lrugen = &lruvec->lrugen;
	unsigned long max_seq = READ_ONCE(lrugen->max_seq);
	unsigned long min_seq = READ_ONCE(lrugen->min_seq[type]);

	/*
	 * Distribute pages across MAX_NR_GENS using PG_active, PG_workingset,
	 * and PG_referenced (upstream v6.14 lru_gen_folio_seq semantics).
	 */
	if (PageActive(page))
		gen = MIN_NR_GENS - PageWorkingset(page);
	else if (reclaiming)
		gen = MAX_NR_GENS;
	else if ((type == LRU_GEN_ANON && !PageSwapCache(page)) ||
		 (PageReclaim(page) && (PageDirty(page) || PageWriteback(page))))
		gen = MIN_NR_GENS;
	else
		gen = MAX_NR_GENS - PageWorkingset(page);

	if (max_seq + 1 <= gen)
		return min_seq;
	return max(max_seq - gen + 1, min_seq);
}

static inline bool lru_gen_add_page(struct lruvec *lruvec, struct page *page,
				    bool reclaiming)
{
	unsigned long seq;
	unsigned long flags;
	int gen = page_lru_gen(page);
	int type = page_is_file_cache(page);
	int zone = page_zonenum(page);
	struct lru_gen_struct *lrugen = &lruvec->lrugen;

	if (!lru_gen_enabled())
		return false;

	VM_WARN_ON_ONCE_PAGE(gen != -1, page);

	if (PageUnevictable(page))
		return false;

	seq = lru_gen_page_seq(lruvec, page, reclaiming);
	gen = lru_gen_from_seq(seq);
	flags = (gen + 1UL) << LRU_GEN_PGOFF;
	set_mask_bits(&page->flags, LRU_GEN_MASK | BIT(PG_active), flags);

	lru_gen_update_size(lruvec, page, -1, gen);
	if (reclaiming)
		list_add_tail(&page->lru, &lrugen->lists[gen][type][zone]);
	else
		list_add(&page->lru, &lrugen->lists[gen][type][zone]);

	return true;
}

static inline bool lru_gen_del_page(struct lruvec *lruvec, struct page *page,
				    bool reclaiming)
{
	unsigned long flags;
	int gen = page_lru_gen(page);

	if (gen < 0)
		return false;

	flags = !reclaiming && lru_gen_is_active(lruvec, gen) ? BIT(PG_active) : 0;
	flags = set_mask_bits(&page->flags, LRU_GEN_MASK, flags);
	gen = (int)((flags & LRU_GEN_MASK) >> LRU_GEN_PGOFF) - 1;

	lru_gen_update_size(lruvec, page, gen, -1);
	list_del(&page->lru);

	return true;
}

#else /* !CONFIG_LRU_GEN */

static inline bool lru_gen_enabled(void)
{
	return false;
}

static inline bool lru_gen_mm_walk_enabled(void)
{
	return false;
}

static inline bool lru_gen_in_fault(void)
{
	return false;
}

static inline bool lru_gen_add_page(struct lruvec *lruvec, struct page *page,
				    bool reclaiming)
{
	return false;
}

static inline bool lru_gen_del_page(struct lruvec *lruvec, struct page *page,
				    bool reclaiming)
{
	return false;
}

#endif /* CONFIG_LRU_GEN */

static __always_inline void update_lru_size(struct lruvec *lruvec,
				enum lru_list lru, enum zone_type zid,
				int nr_pages)
{
	__update_lru_size(lruvec, lru, zid, nr_pages);
#ifdef CONFIG_MEMCG
	mem_cgroup_update_lru_size(lruvec, lru, zid, nr_pages);
#endif
}

static __always_inline void add_page_to_lru_list(struct page *page,
				struct lruvec *lruvec, enum lru_list lru)
{
	if (lru_gen_add_page(lruvec, page, false))
		return;
	update_lru_size(lruvec, lru, page_zonenum(page), hpage_nr_pages(page));
	list_add(&page->lru, &lruvec->lists[lru]);
}

static __always_inline void add_page_to_lru_list_tail(struct page *page,
				struct lruvec *lruvec, enum lru_list lru)
{
	if (lru_gen_add_page(lruvec, page, true))
		return;
	update_lru_size(lruvec, lru, page_zonenum(page), hpage_nr_pages(page));
	list_add_tail(&page->lru, &lruvec->lists[lru]);
}

static __always_inline void del_page_from_lru_list(struct page *page,
				struct lruvec *lruvec, enum lru_list lru)
{
	if (lru_gen_del_page(lruvec, page, false))
		return;
	list_del(&page->lru);
	update_lru_size(lruvec, lru, page_zonenum(page), -hpage_nr_pages(page));
}

/**
 * page_lru_base_type - which LRU list type should a page be on?
 * @page: the page to test
 *
 * Used for LRU list index arithmetic.
 *
 * Returns the base LRU type - file or anon - @page should be on.
 */
static inline enum lru_list page_lru_base_type(struct page *page)
{
	if (page_is_file_cache(page))
		return LRU_INACTIVE_FILE;
	return LRU_INACTIVE_ANON;
}

/**
 * page_off_lru - which LRU list was page on? clearing its lru flags.
 * @page: the page to test
 *
 * Returns the LRU list a page was on, as an index into the array of LRU
 * lists; and clears its Unevictable or Active flags, ready for freeing.
 */
static __always_inline enum lru_list page_off_lru(struct page *page)
{
	enum lru_list lru;

	if (PageUnevictable(page)) {
		__ClearPageUnevictable(page);
		lru = LRU_UNEVICTABLE;
	} else {
		lru = page_lru_base_type(page);
		if (PageActive(page)) {
			__ClearPageActive(page);
			lru += LRU_ACTIVE;
		}
	}
#ifdef CONFIG_LRU_GEN
	if (READ_ONCE(page->flags) & LRU_REFS_MASK)
		set_mask_bits(&page->flags, LRU_REFS_MASK, 0);
#endif
	return lru;
}

/**
 * page_lru - which LRU list should a page be on?
 * @page: the page to test
 *
 * Returns the LRU list a page should be on, as an index
 * into the array of LRU lists.
 */
static __always_inline enum lru_list page_lru(struct page *page)
{
	enum lru_list lru;

	if (PageUnevictable(page))
		lru = LRU_UNEVICTABLE;
	else {
		lru = page_lru_base_type(page);
		if (PageActive(page))
			lru += LRU_ACTIVE;
	}
	return lru;
}

#define lru_to_page(head) (list_entry((head)->prev, struct page, lru))

#endif
