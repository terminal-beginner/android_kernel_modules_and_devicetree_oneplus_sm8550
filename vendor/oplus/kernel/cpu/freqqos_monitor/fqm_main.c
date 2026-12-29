// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2023 Oplus. All rights reserved.
 */

#define pr_fmt(fmt) "fqm_monitor: " fmt

#include <linux/module.h>
#include <linux/pm_qos.h>
#include <linux/cpumask.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include <linux/tracepoint.h>
#include <linux/cpufreq.h>
#include <linux/rwlock.h>
#include <linux/spinlock.h>
#include <trace/hooks/power.h>

#include "fqm_sysfs.h"

#define FQM_PERIOD (180)

int default_fqm_threshold;
int max_cluster_num;
int threshold[5];

struct freq_request_monitor {
	struct list_head node;
	const struct freq_qos_request *req;
	const struct freq_constraints *qos;
	int type;
	int value;
	int pid;
	unsigned long updated;
	bool reported;
};

static DEFINE_RWLOCK(moni_rwlock);
static LIST_HEAD(monitors);
static struct delayed_work monitor_work;

static bool valid_cluster_id(unsigned int cluster_id)
{
	return cluster_id < max_cluster_num;
}

void fqm_set_threshold(int value, unsigned int cluster_id)
{
	unsigned long flags;

	if (!valid_cluster_id(cluster_id))
		return;

	write_lock_irqsave(&moni_rwlock, flags);
	threshold[cluster_id] = value;
	write_unlock_irqrestore(&moni_rwlock, flags);
}

int fqm_get_threshold(unsigned int cluster_id)
{
	int thres;
	unsigned long flags;

	if (!valid_cluster_id(cluster_id))
		return 0;

	read_lock_irqsave(&moni_rwlock, flags);
	thres = threshold[cluster_id];
	read_unlock_irqrestore(&moni_rwlock, flags);

	return thres;
}

/*
 * QoS hooks are synchronous and may run in atomic context.  Keep only
 * snapshots here; the worker must never dereference an owner's request
 * or update its vote.  A single deferrable worker avoids per-request
 * delayed-work lifetime races and diagnostic-only idle wakeups.
 */
static void fqm_delayed_work_handler(struct work_struct *work)
{
	struct cpufreq_policy *policies[ARRAY_SIZE(threshold)] = { NULL };
	struct freq_request_monitor *moni;
	unsigned long flags, now, next = 0;
	int cpu, cluster, i;

	if (!READ_ONCE(g_fqm_monitor_enable))
		return;

	/* Resolve CPU policies in sleepable context, with references held. */
	for_each_possible_cpu(cpu) {
		cluster = topology_physical_package_id(cpu);
		if (!valid_cluster_id(cluster) || policies[cluster])
			continue;
		policies[cluster] = cpufreq_cpu_get(cpu);
	}

	write_lock_irqsave(&moni_rwlock, flags);
	now = jiffies;
	list_for_each_entry(moni, &monitors, node) {
		unsigned long expires = moni->updated + FQM_PERIOD * HZ;

		if (moni->reported)
			continue;
		if (time_before(now, expires)) {
			unsigned long delay = expires - now;

			if (!next || delay < next)
				next = delay;
			continue;
		}

		moni->reported = true;
		for (i = 0; i < max_cluster_num; i++) {
			if (!policies[i] || &policies[i]->constraints != moni->qos)
				continue;
			if ((moni->type == FREQ_QOS_MIN &&
			     moni->value > threshold[i]) ||
			    READ_ONCE(g_fqm_debug_enable))
				pr_info_ratelimited("long QoS request: cluster=%d type=%d value=%d pid=%d\n",
						    i, moni->type, moni->value, moni->pid);
			break;
		}
	}
	if (next && READ_ONCE(g_fqm_monitor_enable))
		schedule_delayed_work(&monitor_work, next);
	write_unlock_irqrestore(&moni_rwlock, flags);

	for (i = 0; i < max_cluster_num; i++)
		if (policies[i])
			cpufreq_cpu_put(policies[i]);
}

static void monitor_req_update(struct freq_qos_request *req, int value)
{
	struct freq_request_monitor *moni;
	unsigned long flags;

	if (!req || !req->qos || !READ_ONCE(g_fqm_monitor_enable))
		return;
	if (req->type != FREQ_QOS_MIN && req->type != FREQ_QOS_MAX)
		return;
	if (value == PM_QOS_DEFAULT_VALUE)
		value = req->type == FREQ_QOS_MIN ?
			FREQ_QOS_MIN_DEFAULT_VALUE : FREQ_QOS_MAX_DEFAULT_VALUE;

	write_lock_irqsave(&moni_rwlock, flags);
	list_for_each_entry(moni, &monitors, node) {
		if (moni->req == req) {
			if (moni->value == value) {
				if (!moni->reported)
					schedule_delayed_work(&monitor_work, FQM_PERIOD * HZ);
				goto out;
			}
			goto update;
		}
	}

	moni = kzalloc(sizeof(*moni), GFP_ATOMIC);
	if (!moni)
		goto out;
	moni->req = req;
	list_add_tail(&moni->node, &monitors);

update:
	moni->qos = req->qos;
	moni->type = req->type;
	moni->value = value;
	moni->pid = current->pid;
	moni->updated = jiffies;
	moni->reported = (value == (req->type == FREQ_QOS_MIN ?
			 FREQ_QOS_MIN_DEFAULT_VALUE : FREQ_QOS_MAX_DEFAULT_VALUE));
	if (!moni->reported)
		schedule_delayed_work(&monitor_work, FQM_PERIOD * HZ);
	if (READ_ONCE(g_fqm_debug_enable))
		pr_info_ratelimited("QoS update: type=%d value=%d pid=%d\n",
				    moni->type, value, moni->pid);
out:
	write_unlock_irqrestore(&moni_rwlock, flags);
}

static void freq_qos_add_request_handler(void *unused, struct freq_constraints *qos,
				struct freq_qos_request *req, enum freq_qos_req_type type,
				int value, int ret)
{
	if (ret >= 0)
		monitor_req_update(req, value);
}

static void freq_qos_remove_request_handler(void *unused, struct freq_qos_request *req)
{
	struct freq_request_monitor *moni, *tmp;
	unsigned long flags;

	/* Removal is required even if the monitor was disabled. */
	write_lock_irqsave(&moni_rwlock, flags);
	list_for_each_entry_safe(moni, tmp, &monitors, node) {
		if (moni->req == req) {
			list_del(&moni->node);
			kfree(moni);
			break;
		}
	}
	write_unlock_irqrestore(&moni_rwlock, flags);
}

static void freq_qos_update_request_handler(void *unused, struct freq_qos_request *req,
					   int new_value)
{
	/* The core calls this hook before applying the new request value. */
	monitor_req_update(req, new_value);
}

static void fqm_cluster_init(void)
{
	int cpu, idx, i;

	for_each_possible_cpu(cpu) {
		idx = topology_physical_package_id(cpu);
		if (idx >= 0 && idx < ARRAY_SIZE(threshold))
			max_cluster_num = max(max_cluster_num, idx + 1);
	}
	for (i = 0; i < max_cluster_num; i++)
		threshold[i] = default_fqm_threshold;
}

static int register_fqm_vendor_hooks(void)
{
	int ret;

	ret = register_trace_android_vh_freq_qos_remove_request(freq_qos_remove_request_handler, NULL);
	if (ret)
		return ret;
	ret = register_trace_android_vh_freq_qos_add_request(freq_qos_add_request_handler, NULL);
	if (ret)
		goto remove;
	ret = register_trace_android_vh_freq_qos_update_request(freq_qos_update_request_handler, NULL);
	if (!ret)
		return 0;
	unregister_trace_android_vh_freq_qos_add_request(freq_qos_add_request_handler, NULL);
remove:
	unregister_trace_android_vh_freq_qos_remove_request(freq_qos_remove_request_handler, NULL);
	tracepoint_synchronize_unregister();
	return ret;
}

static int __init oplus_freqqos_monitor_init(void)
{
	int ret;

	INIT_DEFERRABLE_WORK(&monitor_work, fqm_delayed_work_handler);
	default_fqm_threshold = 4000000;
	fqm_cluster_init();

	ret = register_fqm_vendor_hooks();
	if (ret)
		return ret;
	ret = freqqos_monitor_proc_init();
	if (ret) {
		unregister_trace_android_vh_freq_qos_update_request(freq_qos_update_request_handler, NULL);
		unregister_trace_android_vh_freq_qos_add_request(freq_qos_add_request_handler, NULL);
		unregister_trace_android_vh_freq_qos_remove_request(freq_qos_remove_request_handler, NULL);
		tracepoint_synchronize_unregister();
		return ret;
	}
	WRITE_ONCE(g_fqm_monitor_enable, 1);
	pr_info("oplus_freqqos_monitor init (diagnostic only)\n");

	return 0;
}

static void __exit oplus_freqqos_monitor_exit(void)
{
	struct freq_request_monitor *moni, *tmp;

	freqqos_monitor_proc_exit();
	WRITE_ONCE(g_fqm_monitor_enable, 0);
	unregister_trace_android_vh_freq_qos_update_request(freq_qos_update_request_handler, NULL);
	unregister_trace_android_vh_freq_qos_add_request(freq_qos_add_request_handler, NULL);
	unregister_trace_android_vh_freq_qos_remove_request(freq_qos_remove_request_handler, NULL);
	tracepoint_synchronize_unregister();
	cancel_delayed_work_sync(&monitor_work);
	list_for_each_entry_safe(moni, tmp, &monitors, node) {
		list_del(&moni->node);
		kfree(moni);
	}
}

module_init(oplus_freqqos_monitor_init);
module_exit(oplus_freqqos_monitor_exit);
MODULE_DESCRIPTION("OPLUS FREQQOS_MONITOR");
MODULE_LICENSE("GPL v2");
