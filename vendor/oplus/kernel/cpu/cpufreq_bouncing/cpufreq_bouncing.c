/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Copyright (C) 2019-2021 Oplus. All rights reserved.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/topology.h>
#include <linux/pm_opp.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/sched/sysctl.h>
#include <linux/sched/walt.h>
#include <linux/version.h>
#include <linux/freezer.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/ktime.h>
#include <linux/wait.h>
#include <linux/cpufreq_bouncing.h>

#define NSEC_TO_MSEC(val) (val / NSEC_PER_MSEC)
#define MSEC_TO_NSEC(val) (val * NSEC_PER_MSEC)
#define MSEC_TO_USEC(val) (val * USEC_PER_MSEC)
#define NR_FREQ 32
#define NR_CLUS_MAX 3
#define NR_CORE_MAX 8

/* cluster based */
struct cpufreq_bouncing {
	int first_cpu;

	/* statistics */
	atomic64_t last_ts;
	atomic64_t last_freq_update_ts;
	u64 acc;

	/* restriction */
	int limit_freq;
	int limit_level;
	u64 limit_thres;

	/* freqs */
	int freq_sorting;
	int freq_levels;
	unsigned int freqs[NR_FREQ]; /* quick mapping */

	/* trace info */
	long long freqs_resident[NR_FREQ]; /* for record how long freqs stay */

	/* config */
	bool enable;
	int cur_level;

	/* config: ceil */
	int max_level;
	int down_speed;
	s64 down_limit_ns;
	unsigned int max_freq;

	/* config: floor */
	int min_level;
	int up_speed;
	s64 up_limit_ns;
	unsigned int min_freq;

	/*
	 * check current limitation
	 * if limitation higher than target, not count
	 */

	/* control freq boundary */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 4, 0)
	struct freq_qos_request qos_req;
	struct work_struct qos_work;
#endif
	bool ctl_inited;
} cb_stuff[NR_CLUS_MAX] = {
	/* silver */
	{
		.first_cpu     = -1,
		.enable        = false,
		.freqs_resident[0 ... NR_FREQ - 1] = -1,
		.freqs[0 ... NR_FREQ - 1] = UINT_MAX,
	},
	/* gold */
	{
		.first_cpu     = -1,
		.enable        = false,
		.down_limit_ns = 50 * NSEC_PER_MSEC,
		.up_limit_ns   = 50 * NSEC_PER_MSEC,
		.limit_thres   = 30 * NSEC_PER_MSEC,
		.limit_freq    = 0,
		.limit_level   = 0,
		.down_speed    = 0,
		.up_speed      = 0,
		.freqs_resident[0 ... NR_FREQ - 1] = -1,
		.freqs[0 ... NR_FREQ - 1] = UINT_MAX,
	},
	/* gold prime */
	{
		.first_cpu     = -1,
		.enable        = false,
		.down_limit_ns = 50 * NSEC_PER_MSEC,
		.up_limit_ns   = 50 * NSEC_PER_MSEC,
		.limit_thres   = 30 * NSEC_PER_MSEC,
		.limit_freq    = 0,
		.limit_level   = 0,
		.down_speed    = 0,
		.up_speed      = 0,
		.freqs_resident[0 ... NR_FREQ - 1] = -1,
		.freqs[0 ... NR_FREQ - 1] = UINT_MAX,
	}
};

/* main thread */
static struct task_struct *cb_task;
static DEFINE_RAW_SPINLOCK(cb_lock);
static DEFINE_MUTEX(cb_ctl_lock);
static DECLARE_WAIT_QUEUE_HEAD(cb_wait);
static bool cb_reconfiguring;
static bool self_activate;
static bool enable = true;

/* All live cluster state is serialized by cb_lock. */
static void cb_reset_state(struct cpufreq_bouncing *cb, u64 now)
{
	atomic64_set(&cb->last_ts, now);
	atomic64_set(&cb->last_freq_update_ts, now);
	cb->acc = 0;
	cb->cur_level = cb->max_level;
}

/* sleep range */
static unsigned long sleep_range_ms[2] = {20, 30};
module_param_array(sleep_range_ms, ulong, NULL, 0664);

/* core boost */
static u64 last_core_boost_ts;
static bool last_core_boost;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 4, 0)
static bool freq_qos_check = true;

static struct workqueue_struct *cb_qos_wq;
#endif

static unsigned int core_boost_lat_ns = MSEC_TO_NSEC(50);
module_param_named(core_boost_lat_ns, core_boost_lat_ns, uint, 0664);

static bool core_ctl_check;
module_param_named(core_ctl_check, core_ctl_check, bool, 0664);

static void cb_reset_qos(int cpu)
{
	struct cpufreq_bouncing *cb = &cb_stuff[cpu];

	if (!cb->ctl_inited)
		return;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 4, 0)
	/* Drain old work before releasing this module's own QoS request. */
	cancel_work_sync(&cb->qos_work);
	if (freq_qos_update_request(&cb->qos_req, FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
		pr_warn("cluster %d reset qos req failed.\n", cpu);
#endif
}

/* Parameter changes run in process context, never under cb_lock. */
static void cb_reconfigure(bool *parameter, bool value)
{
	unsigned long flags;
	int i;

	mutex_lock(&cb_ctl_lock);
	raw_spin_lock_irqsave(&cb_lock, flags);
	if (*parameter == value) {
		raw_spin_unlock_irqrestore(&cb_lock, flags);
		mutex_unlock(&cb_ctl_lock);
		return;
	}
	cb_reconfiguring = true;
	WRITE_ONCE(*parameter, value);
	for (i = 0; i < NR_CLUS_MAX; i++) {
		cb_reset_state(&cb_stuff[i], 0);
	}
	last_core_boost = false;
	last_core_boost_ts = 0;
	raw_spin_unlock_irqrestore(&cb_lock, flags);

	for (i = 0; i < NR_CLUS_MAX; i++)
		cb_reset_qos(i);

	raw_spin_lock_irqsave(&cb_lock, flags);
	cb_reconfiguring = false;
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	wake_up(&cb_wait);
	mutex_unlock(&cb_ctl_lock);
}

static int self_activate_show(char *buf, const struct kernel_param *kp)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(self_activate));
}

static int self_activate_store(const char *buf, const struct kernel_param *kp)
{
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	cb_reconfigure(&self_activate, val);
	return 0;
}

static const struct kernel_param_ops self_activate_ops = {
	.get = self_activate_show,
	.set = self_activate_store,
};
module_param_cb(self_activate, &self_activate_ops, NULL, 0664);

static int enable_show(char *buf, const struct kernel_param *kp)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", READ_ONCE(enable));
}

static int enable_store(const char *buf, const struct kernel_param *kp)
{
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	cb_reconfigure(&enable, val);
	return 0;
}

static const struct kernel_param_ops enable_ops = {
	.get = enable_show,
	.set = enable_store,
};
module_param_cb(enable, &enable_ops, NULL, 0664);

static int freq_qos_check_show(char *buf, const struct kernel_param *kp)
{
	return scnprintf(buf, PAGE_SIZE, "%s\n",
			 READ_ONCE(freq_qos_check) ? "Y" : "N");
}

static int freq_qos_check_store(const char *buf, const struct kernel_param *kp)
{
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	cb_reconfigure(&freq_qos_check, val);
	return 0;
}

static const struct kernel_param_ops freq_qos_check_ops = {
	.get = freq_qos_check_show,
	.set = freq_qos_check_store,
};
module_param_cb(freq_qos_check, &freq_qos_check_ops, NULL, 0664);

static bool debug;
module_param_named(debug, debug, bool, 0664);

static unsigned int decay = 80;
module_param_named(decay, decay, uint, 0664);

static DEFINE_PER_CPU(struct cpufreq_bouncing*, cbs);

static int cb_switch;

static inline struct cpufreq_bouncing *cb_get(int cpu)
{
	if (cpu < 0 || cpu >= NR_CORE_MAX)
		return NULL;

	if (!cb_reconfiguring && cb_switch == NR_CLUS_MAX) {
		struct cpufreq_bouncing *cb = per_cpu(cbs, cpu);

		if (unlikely(!cb))
			return NULL;

		if (unlikely(!cb->ctl_inited))
			return NULL;

		if (!enable || !cb->enable)
			return NULL;

		return cb;
	}

	return NULL;
}

/* module parameters */
static int cb_config_store(const char *buf, const struct kernel_param *kp)
{
	/*
	 * for limit_thres, down/up limit will use ms as unit
	 * format:
	 * echo "2,0,5,3000,3,2000,3,2000" > config
	 */
	struct pack {
		int clus;
		int enable;

		int limit_level;
		u64 limit_thres_ms;

		int down_speed;
		s64 down_limit_ms;

		int up_speed;
		s64 up_limit_ms;
	} v;
	struct cpufreq_bouncing *cb;
	unsigned long flags;

	if (debug)
		pr_info("%s\n", buf);

	if (sscanf(buf, "%d,%d,%d,%llu,%d,%lld,%d,%lld\n",
		&v.clus,
		&v.enable,
		&v.limit_level,
		&v.limit_thres_ms,
		&v.down_speed,
		&v.down_limit_ms,
		&v.up_speed,
		&v.up_limit_ms) != 8)
		goto out;

	if (v.clus < 0 || v.clus >= NR_CLUS_MAX ||
	    (v.enable != 0 && v.enable != 1))
		goto out;

	mutex_lock(&cb_ctl_lock);
	cb = &cb_stuff[v.clus];
	if (!cb->ctl_inited || v.limit_level < 0 ||
	    v.limit_level > cb->max_level)
		goto out_unlock;

	if (v.down_speed < 0 || v.down_speed > cb->freq_levels ||
	    v.up_speed < 0 || v.up_speed > cb->freq_levels ||
	    (v.enable && (!v.down_speed || !v.up_speed || !v.limit_thres_ms)))
		goto out_unlock;

	if (v.down_limit_ms < 0 || v.up_limit_ms < 0 ||
	    v.down_limit_ms > S64_MAX / NSEC_PER_MSEC ||
	    v.up_limit_ms > S64_MAX / NSEC_PER_MSEC ||
	    v.limit_thres_ms > S64_MAX / NSEC_PER_MSEC)
		goto out_unlock;

	/* Disable first, drain pending cap work, then publish new state. */
	raw_spin_lock_irqsave(&cb_lock, flags);
	cb->enable = false;
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	cb_reset_qos(v.clus);
	raw_spin_lock_irqsave(&cb_lock, flags);
	cb_reset_state(cb, 0);
	cb->limit_level = v.limit_level;
	cb->limit_freq = cb->freqs[cb->limit_level];
	cb->limit_thres = MSEC_TO_NSEC(v.limit_thres_ms);
	cb->down_speed = v.down_speed;
	cb->down_limit_ns = MSEC_TO_NSEC(v.down_limit_ms);
	cb->up_speed = v.up_speed;
	cb->up_limit_ns = MSEC_TO_NSEC(v.up_limit_ms);
	cb->enable = v.enable;
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	mutex_unlock(&cb_ctl_lock);

	return 0;
out_unlock:
	mutex_unlock(&cb_ctl_lock);
out:
	pr_warn("config: invalid:%s\n", buf);
	return -EINVAL;
}

static int cb_config_show(char *buf, const struct kernel_param *kp)
{
	struct cpufreq_bouncing *cb;
	int i, j, cnt = 0;
	unsigned long flags;

	raw_spin_lock_irqsave(&cb_lock, flags);
	for (i = 0; i < NR_CLUS_MAX; ++i) {
		cb = &cb_stuff[i];
		if (!cb->ctl_inited)
			continue;
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "=====\n");
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "clus %d (switch %d) first_cpu %d ctl %d\n", i, cb_switch, cb->first_cpu, cb->ctl_inited);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "last_ts: %llu\n", atomic64_read(&cb->last_ts));
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "last_freq_update_ts: %llu\n", atomic64_read(&cb->last_freq_update_ts));
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "acc: %llu\n", cb->acc);

		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "limit_freq: %d\n", cb->limit_freq);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "limit_level: %d\n", cb->limit_level);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "limit_thres: %llu ms\n", NSEC_TO_MSEC(cb->limit_thres));

		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "enable: %d\n", cb->enable);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "cur_level: %d\n", cb->cur_level);

		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "max_freq: %u %d\n", cb->max_freq, cb->max_level);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "down_speed: %d\n", cb->down_speed);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "down_limit_lat: %lld ms\n", NSEC_TO_MSEC(cb->down_limit_ns));

		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "min_freq: %u %d\n", cb->min_freq, cb->min_level);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "up_speed: %d\n", cb->up_speed);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "up_limit_lat: %lld ms\n", NSEC_TO_MSEC(cb->up_limit_ns));

		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "freq_sorting: %d\n", cb->freq_sorting);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "freq_levels: %d\n", cb->freq_levels);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "freq idx:");
		for (j = 0; j < cb->freq_levels; ++j)
			cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\t%u", j);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\n");
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "freq clk:");
		for (j = 0; j < cb->freq_levels; ++j)
			cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\t%u", cb->freqs[j]);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\n");
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "last_core_boost: %d\n", last_core_boost);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "last_core_boost_ts: %llu\n", last_core_boost_ts);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\n");
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "freq resident:");
		for (j = 0; j < cb->freq_levels; ++j)
			cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\t%lld", cb->freqs_resident[j]);
		cnt += scnprintf(buf + cnt, PAGE_SIZE - cnt, "\n");
	}

	raw_spin_unlock_irqrestore(&cb_lock, flags);
	return cnt;
}

static struct kernel_param_ops cb_config_ops = {
	.set = cb_config_store,
	.get = cb_config_show,
};
module_param_cb(config, &cb_config_ops, NULL, 0664);

/* for info collection */
static int cb_trace_show(char *buf, const struct kernel_param *kp)
{
	struct cpufreq_bouncing *cb;
	int ret = 0;
	int i, j;
	unsigned long flags;

	raw_spin_lock_irqsave(&cb_lock, flags);
	for (i = 0; i < NR_CLUS_MAX; ++i) {
		long long total = 0;
		long long freq_avg = 0;
		long long freq_max = 0;
		long long freq_min = UINT_MAX;
		long long freqs_resident[NR_FREQ] = {0};

		cb = &cb_stuff[i];
		if (!cb->ctl_inited)
			continue;

		for (j = cb->limit_level; j < cb->freq_levels; ++j) {
			if (cb->freqs[j] == UINT_MAX)
				break;

			if (cb->freqs_resident[j] > 0) {
				total += NSEC_TO_MSEC(cb->freqs_resident[j]);
				freqs_resident[j] = NSEC_TO_MSEC(cb->freqs_resident[j]);
				cb->freqs_resident[j] = 0;
			}
		}

		for (j = cb->limit_level; j < cb->freq_levels; ++j) {
			if (cb->freqs[j] == UINT_MAX)
				break;

			if (freqs_resident[j]) {
				freq_avg += cb->freqs[j] * freqs_resident[j] / total;
				freq_max = max_t(long long, freq_max, cb->freqs[j]);
				freq_min = min_t(long long, freq_min, cb->freqs[j]);
				cb->freqs_resident[j] = 0;
			}
		}

		/* output, format: clus_id, status, min, max, avg */
		ret += snprintf(buf + ret, PAGE_SIZE - ret, "%d,%d,%lld,%lld,%lld,",
			i, cb->enable, freq_min, freq_max, freq_avg);
	}
	ret += scnprintf(buf + ret, PAGE_SIZE - ret, "\n");
	raw_spin_unlock_irqrestore(&cb_lock, flags);

	return ret;
}

static struct kernel_param_ops cb_trace_ops = {
	.get = cb_trace_show,
};
module_param_cb(trace, &cb_trace_ops, NULL, 0444);

static inline bool clus_isolated(struct cpufreq_policy *pol)
{
	cpumask_t active;

	cpumask_and(&active, pol->related_cpus, cpu_active_mask);
	return !cpumask_weight(&active);
}

unsigned int cb_cap(struct cpufreq_policy *pol, unsigned int freq)
{
	struct cpufreq_bouncing *cb;
	unsigned long flags;
	unsigned int capped = freq;

	if (!pol || !pol->fast_switch_enabled)
		return freq;

	raw_spin_lock_irqsave(&cb_lock, flags);
	if (!freq_qos_check) {
		cb = cb_get(cpumask_first(pol->related_cpus));
		if (cb)
			capped = min(freq, cb->freqs[cb->cur_level]);
	}
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	return capped;
}

/* Called from scheduler context. Never issue a sleeping QoS update here. */
static int cb_target(struct cpufreq_bouncing *cb)
{
	if (!cb_reconfiguring && enable && cb->enable && freq_qos_check &&
	    cb->ctl_inited && cb->cur_level < cb->max_level)
		return cb->freqs[cb->cur_level];
	return FREQ_QOS_MAX_DEFAULT_VALUE;
}

static void cb_queue_cap(struct cpufreq_bouncing *cb)
{
	if (!cb_reconfiguring && cb_qos_wq && freq_qos_check &&
	    READ_ONCE(cb->qos_req.pnode.prio) != cb_target(cb))
		queue_work(cb_qos_wq, &cb->qos_work);
}

void cb_reset(int cpu, u64 time)
{
	struct cpufreq_bouncing *cb;
	struct cpufreq_policy *pol;
	unsigned long flags;

	if (cpu < 0 || cpu >= nr_cpu_ids)
		return;
	pol = cpufreq_cpu_get_raw(cpu);
	if (!pol || !clus_isolated(pol))
		return;

	raw_spin_lock_irqsave(&cb_lock, flags);
	cb = cb_get(cpu);
	if (cb) {
		cb_reset_state(cb, ktime_get_boottime_ns());
		cb_queue_cap(cb);
	}
	raw_spin_unlock_irqrestore(&cb_lock, flags);
}

static void cb_update_state(struct cpufreq_policy *pol, bool polling)
{
	struct cpufreq_bouncing *cb;
	u64 now, last, last_update, delta, update_delta;
	unsigned long flags;
	int prev_level;
	bool release;

	if (!pol)
		return;

	raw_spin_lock_irqsave(&cb_lock, flags);
	/* Exactly one producer: polling mode OR a WALT window callback. */
	if (polling != self_activate)
		goto out;
	cb = cb_get(cpumask_first(pol->related_cpus));
	if (!cb)
		goto out;

	/* Sample one suspend-aware clock while holding the state lock. */
	now = ktime_get_boottime_ns();
	last = atomic64_read(&cb->last_ts);
	last_update = atomic64_read(&cb->last_freq_update_ts);
	release = !READ_ONCE(pol->fast_switch_enabled) ||
		  READ_ONCE(pol->min) >= cb->limit_freq ||
		  READ_ONCE(pol->max) < cb->limit_freq || clus_isolated(pol);

	/* Do not charge an idle/suspend gap as sustained high-frequency work. */
	if (release || !last || now < last || now < last_update ||
	    now - last > max_t(u64, 100 * NSEC_PER_MSEC,
			      2 * cb->limit_thres)) {
		cb_reset_state(cb, now);
		cb_queue_cap(cb);
		goto out;
	}

	delta = now - last;
	update_delta = now - last_update;
	if (READ_ONCE(pol->cur) >= cb->limit_freq) {
		/* Bound the carry-over while retaining decay hysteresis. */
		cb->acc += min(delta, 2 * cb->limit_thres - cb->acc);
	} else {
		cb->acc = mult_frac(cb->acc, min(READ_ONCE(decay), 100U), 100U);
	}

	prev_level = cb->cur_level;
	if (cb->acc >= cb->limit_thres) {
		if (update_delta >= cb->down_limit_ns)
			cb->cur_level = max(prev_level - cb->down_speed, cb->limit_level);
	} else if (update_delta >= cb->up_limit_ns) {
		cb->cur_level = min(prev_level + cb->up_speed, cb->max_level);
	}

	if (cb->cur_level != prev_level) {
		atomic64_set(&cb->last_freq_update_ts, now);
		cb->freqs_resident[prev_level] += update_delta;
	}
	cb_queue_cap(cb);
	atomic64_set(&cb->last_ts, now);
out:
	raw_spin_unlock_irqrestore(&cb_lock, flags);
}

/* Preserve the existing 5.15 vendor-facing symbol signature. */
void cb_update(struct cpufreq_policy *pol, u64 time)
{
	cb_update_state(pol, false);
}
EXPORT_SYMBOL(cb_update);

static int cb_parse_cpufreq(struct cpufreq_policy *pol,
			    struct cpufreq_bouncing *cb)
{
	struct cpufreq_frequency_table *pos;
	unsigned int freqs[NR_FREQ];
	int count = 0, i, j;
	unsigned long flags;

	if (!pol->freq_table)
		return -EINVAL;
	cpufreq_for_each_valid_entry(pos, pol->freq_table) {
		/* Keep dense ascending levels regardless of holes/order in the LUT. */
		for (i = 0; i < count && freqs[i] < pos->frequency; i++)
			;
		if (i < count && freqs[i] == pos->frequency)
			continue;
		if (count == NR_FREQ)
			return -E2BIG;
		for (j = count; j > i; j--)
			freqs[j] = freqs[j - 1];
		freqs[i] = pos->frequency;
		count++;
	}
	if (!count)
		return -EINVAL;

	raw_spin_lock_irqsave(&cb_lock, flags);
	cb->first_cpu = cpumask_first(pol->related_cpus);
	cb->freq_sorting = pol->freq_table_sorted;
	for (i = 0; i < NR_FREQ; i++)
		cb->freqs[i] = i < count ? freqs[i] : UINT_MAX;
	cb->freq_levels = count;
	cb->min_level = 0;
	cb->min_freq = freqs[0];
	cb->max_level = count - 1;
	cb->max_freq = freqs[count - 1];
	cb_reset_state(cb, 0);
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	return 0;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 4, 0)
static void cb_do_boundary_change_work(struct work_struct *qos_work)
{
	struct cpufreq_bouncing *cb =
		container_of(qos_work, struct cpufreq_bouncing, qos_work);
	unsigned long flags;
	int target;

	raw_spin_lock_irqsave(&cb_lock, flags);
	target = cb_target(cb);
	raw_spin_unlock_irqrestore(&cb_lock, flags);

	/* At the highest level release our vote; never replace another QoS vote. */
	if (freq_qos_update_request(&cb->qos_req, target) < 0)
		pr_err_ratelimited("failed to update freq constraint for cpu %d\n",
				   cb->first_cpu);
	else {
		/* A new state may have arrived while the notifier was running. */
		raw_spin_lock_irqsave(&cb_lock, flags);
		if (target != cb_target(cb))
			cb_queue_cap(cb);
		raw_spin_unlock_irqrestore(&cb_lock, flags);
	}
}
#endif

static int cb_main(void *arg)
{
	int i;

	while (!kthread_should_stop()) {
		unsigned long lo, hi;

		wait_event_interruptible(cb_wait, kthread_should_stop() ||
			(READ_ONCE(enable) && READ_ONCE(self_activate) &&
			 READ_ONCE(cb_switch) == NR_CLUS_MAX));
		if (kthread_should_stop())
			break;
		if (!READ_ONCE(enable) || !READ_ONCE(self_activate) ||
		    READ_ONCE(cb_switch) != NR_CLUS_MAX)
			continue;

		for (i = 0; i < NR_CLUS_MAX; ++i) {
			struct cpufreq_bouncing *cb = &cb_stuff[i];
			struct cpufreq_policy *pol;

			if (!READ_ONCE(cb->ctl_inited))
				continue;
			pol = cpufreq_cpu_get(READ_ONCE(cb->first_cpu));
			if (pol) {
				cb_update_state(pol, true);
				cpufreq_cpu_put(pol);
			}
		}
		lo = clamp_t(unsigned long, READ_ONCE(sleep_range_ms[0]), 1, 1000);
		hi = clamp_t(unsigned long, READ_ONCE(sleep_range_ms[1]), lo, 1000);
		usleep_range(MSEC_TO_USEC(lo), MSEC_TO_USEC(hi));
	}

	return 0;
}

void cb_stuff_init(struct cpufreq_policy *policy)
{
	struct cpufreq_bouncing *cb;
	unsigned long flags;
	int i, first_cpu, cb_idx, ret;

	first_cpu = cpumask_first(policy->related_cpus);
	if (first_cpu >= nr_cpu_ids)
		return;
	cb_idx = topology_physical_package_id(first_cpu);
	if (cb_idx < 0 || cb_idx >= NR_CLUS_MAX)
		return;

	mutex_lock(&cb_ctl_lock);
	cb = &cb_stuff[cb_idx];
	if (cb->ctl_inited)
		goto out;

	ret = cb_parse_cpufreq(policy, cb);
	if (ret)
		goto fail;

	INIT_WORK(&cb->qos_work, cb_do_boundary_change_work);
	ret = freq_qos_add_request(&policy->constraints, &cb->qos_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	if (ret < 0)
		goto fail;

	/* Publish all related CPUs, including those offline at initialization. */
	raw_spin_lock_irqsave(&cb_lock, flags);
	for_each_cpu(i, policy->related_cpus)
		per_cpu(cbs, i) = cb;
	WRITE_ONCE(cb->ctl_inited, true);
	WRITE_ONCE(cb_switch, cb_switch + 1);
	raw_spin_unlock_irqrestore(&cb_lock, flags);
	wake_up(&cb_wait);
	goto out;
fail:
	pr_warn("cluster %d bouncing unavailable: %d\n", cb_idx, ret);
out:
	mutex_unlock(&cb_ctl_lock);
}
EXPORT_SYMBOL(cb_stuff_init);

static int __init cb_init(void)
{
	cb_qos_wq = alloc_workqueue("cb_qos_wq", WQ_HIGHPRI, 0);
	if (!cb_qos_wq)
		return -ENOMEM;
	cb_task = kthread_run(cb_main, NULL, "cb_task");
	if (IS_ERR(cb_task)) {
		int ret = PTR_ERR(cb_task);

		cb_task = NULL;
		destroy_workqueue(cb_qos_wq);
		cb_qos_wq = NULL;
		return ret;
	}
	return 0;
}

static void __exit cb_exit(void)
{
	int i;

	cb_reconfigure(&enable, false);
	if (cb_task)
		kthread_stop(cb_task);
	for (i = 0; i < NR_CLUS_MAX; ++i) {
		if (cb_stuff[i].ctl_inited) {
			cancel_work_sync(&cb_stuff[i].qos_work);
			freq_qos_remove_request(&cb_stuff[i].qos_req);
		}
	}
	destroy_workqueue(cb_qos_wq);
}
module_init(cb_init);
module_exit(cb_exit);
MODULE_DESCRIPTION("OPLUS CPUFREQ BOUNCING Driver");
MODULE_LICENSE("GPL v2");
