/*   SPDX-License-Identifier: BSD-3-Clause
 *   Copyright (c) 2026 wuxi pantuo tech Inc. All rights reserved.
 *   PowerAID智能 RAID 存储管理系统 V1.0
 *   Author: jjh
 *
 *   RAID 层 FSM handler（38 个事件，对应 poweraid_raid_common_sm.h 中
 *   enum poweraid_raid_common_raid_event 全部真实事件）
 *
 *   阶段 1：全部为 stub，仅 SPDK_DEBUGLOG 打印 + 立即返回。
 *   后续阶段逐个填充实际逻辑（参考 XISRC rdx_stt[STATE][EVENT] 二维分派）。
 *
 *   详见 raid5f-enhanced-design.md 第 3.10.6 节
 */

#include "spdk/stdinc.h"
#include "spdk/log.h"

#include "poweraid_raid_common.h"
#include "poweraid_raid_common_gf8.h"

SPDK_LOG_REGISTER_COMPONENT(raid5f_sm_raid);

/*
 * 统一 stub 模板：打印 raid 指针与当前状态位图，便于阶段 2 起逐个替换。
 * 注意 event 参数被显式 (void) 处理，避免 -Wunused-parameter 告警。
 */
#define DEFINE_RAID_HANDLER(name)                                        \
void                                                                     \
poweraid_raid_common_sm_raid_##name(struct poweraid_raid_common_raid *raid,        \
			       enum poweraid_raid_common_raid_event event)        \
{                                                                        \
	SPDK_DEBUGLOG(raid5f_sm_raid, "%s: raid=%p state=0x%" PRIx64     \
		       " event=%u\n", #name, raid,                         \
		       raid ? raid->state : 0ULL, (uint32_t)event);        \
	(void)event;                                                    \
}

/* ===== 生命周期 stub（6 个；create_dsc/open_bdevs/online/offline 见下方实现）===== */
DEFINE_RAID_HANDLER(create_dev)
DEFINE_RAID_HANDLER(destroy_dev)
DEFINE_RAID_HANDLER(create_old_dev)
DEFINE_RAID_HANDLER(create_old_dsc)
DEFINE_RAID_HANDLER(destroy_complete)
DEFINE_RAID_HANDLER(finish)

/* ===== 元数据（5 个）===== */
DEFINE_RAID_HANDLER(check_md)
DEFINE_RAID_HANDLER(apply_params)
DEFINE_RAID_HANDLER(save_config)
DEFINE_RAID_HANDLER(update_config)
DEFINE_RAID_HANDLER(update_config2)

/* ===== 盘管理（7 个）===== */
DEFINE_RAID_HANDLER(disk_open)
DEFINE_RAID_HANDLER(disk_verify)
DEFINE_RAID_HANDLER(disk_add)
DEFINE_RAID_HANDLER(disk_add_new)
DEFINE_RAID_HANDLER(disk_add_cancel)
DEFINE_RAID_HANDLER(disk_remove)
DEFINE_RAID_HANDLER(disk_online)

/* ===== 后台服务（7 个）===== */
DEFINE_RAID_HANDLER(start_init)
DEFINE_RAID_HANDLER(start_recon)
DEFINE_RAID_HANDLER(start_scrub)
DEFINE_RAID_HANDLER(start_restripe)
DEFINE_RAID_HANDLER(wait_services_stop)
DEFINE_RAID_HANDLER(wait_io_end)
DEFINE_RAID_HANDLER(wait_flush_md)

/* ===== 配置（6 个）===== */
DEFINE_RAID_HANDLER(write_lock)
DEFINE_RAID_HANDLER(add_raid)
DEFINE_RAID_HANDLER(remove_raid)
DEFINE_RAID_HANDLER(remove_raid_config)
DEFINE_RAID_HANDLER(mgmt_callback)
DEFINE_RAID_HANDLER(mgmt_get_callback)

/* ===== 注册（3 个）===== */
DEFINE_RAID_HANDLER(register_bdev)
DEFINE_RAID_HANDLER(iodev_unregister)
DEFINE_RAID_HANDLER(unregister_bdev)

#undef DEFINE_RAID_HANDLER

/* ===== 阶段 1.3 关键 handler 实现（RAID 层 4 个）=====
 * 借鉴 XISRC rdx_stt[STATE][EVENT] 二维分派 + raid5f_start/stop 框架协作。
 * 状态转换 + 调用 sb_ctx API；异步操作通过回调触发下一个 event。
 */

/* CREATE_DSC：建立 sb 生命周期上下文。
 * 方向 B（issue #11）：公共 sb（256B 头 + N*64B 成员表）唯一由框架持有；
 * poweraid 只在重装配分支建立组合镜像（[公共段][256B ext]）。
 *   - raid_bdev->sb != NULL：框架已从盘上回放（create_from_sb，含保留的 ext），
 *     调用 sb_priv_adopt 接管 ext；
 *   - 否则为新卷：ext 在框架首次委托写时惰性组合（见 sb_hook_write）。
 */
void
poweraid_raid_common_sm_raid_create_dsc(struct poweraid_raid_common_raid *raid,
				   enum poweraid_raid_common_raid_event event)
{
	SPDK_DEBUGLOG(raid5f_sm_raid, "create_dsc: raid=%p state=0x%" PRIx64
		      " event=%u\n", raid, raid ? raid->state : 0ULL, (uint32_t)event);
	(void)event;

	if (raid == NULL) {
		SPDK_ERRLOG("create_dsc: NULL raid\n");
		return;
	}

	if (raid->raid_bdev != NULL && raid->raid_bdev->sb != NULL) {
		int rc = poweraid_raid_common_sb_priv_adopt(raid);

		if (rc != 0) {
			SPDK_ERRLOG("create_dsc: sb_priv_adopt failed rc=%d (raid=%p)\n",
				    rc, raid);
			return;
		}
	} else {
		/* 新卷：标记配置待持久化；ext 在框架 configure 写 sb 时惰性建立。 */
		poweraid_raid_state_set(&raid->state, POWERAID_RAID_ST_CONFIG_DIRTY);
	}

	/* 触发下一事件：打开所有 base bdev */
	poweraid_raid_common_sm_process(POWERAID_FSM_LAYER_RAID, raid,
				   POWERAID_RAID_EV_OPEN_BDEVS);
}

/* OPEN_BDEVS：对每个 base_bdev 触发 BDEV FSM EV_OPEN。
 * 每个 bdev 在 SET_ONLINE 后回报；最后一盘 SET_ONLINE 时检测全部 online，
 * 触发 RAID EV_ONLINE。
 * 参考：XISRC xnr_open_bdevs 遍历 + raid5f RAID_FOR_EACH_BASE_BDEV（L1068）。
 */
void
poweraid_raid_common_sm_raid_open_bdevs(struct poweraid_raid_common_raid *raid,
				   enum poweraid_raid_common_raid_event event)
{
	uint8_t i;

	SPDK_DEBUGLOG(raid5f_sm_raid, "open_bdevs: raid=%p num_base_bdevs=%u"
		      " event=%u\n", raid, raid ? raid->num_base_bdevs : 0,
		      (uint32_t)event);
	(void)event;

	if (raid == NULL || raid->base_bdevs == NULL) {
		SPDK_ERRLOG("open_bdevs: NULL raid or base_bdevs\n");
		return;
	}

	for (i = 0; i < raid->num_base_bdevs; i++) {
		if (raid->base_bdevs[i] == NULL) {
			SPDK_ERRLOG("open_bdevs: base_bdev[%u] NULL\n", i);
			continue;
		}
		poweraid_raid_common_sm_process(POWERAID_FSM_LAYER_BDEV,
					   raid->base_bdevs[i],
					   POWERAID_BDEV_EV_OPEN);
	}
}

/* ===== parity fixup：对 data==old/data==new 的未提交 stripe，用当前数据重算
 * 并重写 parity（写+flush）。INCONSISTENT 仅告警（阶段 2 不做数据重构）。
 * RAID5: 重算 P；RAID6: 重算 P + Q。===== */
struct parity_fixup {
	struct poweraid_raid_common_raid		*raid;
	struct poweraid_raid_common_recovery_result	*results;
	uint32_t				num;
	uint32_t				idx;
	uint32_t				chunk;
	uint32_t				data_chunks;
	uint8_t					num_parity;
	void					*pbuf;
	void					*qbuf;   /* RAID6 Q 缓冲 */
	size_t					strip_bytes;
	/* Q 写状态（RAID6）：write_remaining 跟踪 P+Q 写和 flush 完成 */
	uint32_t				write_remaining;
};

static void parity_fixup_next(struct parity_fixup *op);
static void parity_fixup_read_cb(int status, const void *buf, size_t len, void *cb_arg);
static void parity_fixup_write_or_next(struct parity_fixup *op);
static void parity_fixup_write_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);
static void parity_fixup_flush_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);

/* v1→v2 升级遍历上下文：parity_fixup 完成后、数据面开门前，串行遍历所有
 * base_bdevs 对 ppl_ctx 调 poweraid_raid_common_ppl_upgrade_v2。
 * 幂等性：upgrade API 对 v2 盘直接 cb(0) 跳过；仅 v1 盘执行清零+写 super。
 * 修复脏 v1 掉电恢复 bug：脏 v1 盘若不升级，v33 写入用 v2 几何写 v1 super 盘，
 * 下次启动 replay 用 block_size 步进误读 v2 record，导致数据损坏。
 * RESTORING 在 upgrade 期间保持 set（数据面门控 ONLINE && !RESTORING）。*/
struct parity_fixup_upgrade {
	struct poweraid_raid_common_raid	*raid;
	uint8_t					idx;     /* 下一个待升级的 base_bdev 索引 */
	int					status;  /* 第一个失败的错误码（0=全部成功）*/
};

static void parity_fixup_upgrade_next(struct parity_fixup_upgrade *up);
static void parity_fixup_upgrade_cb(int status, void *cb_arg);

static void
parity_fixup_finish(struct parity_fixup *op)
{
	struct poweraid_raid_common_raid *raid = op->raid;
	struct parity_fixup_upgrade *up;

	SPDK_NOTICELOG("online: parity fixup done, %u uncommitted stripes processed\n",
		       op->num);
	poweraid_raid_common_recovery_free_result(op->results);
	free(op);

	/* recovery + fixup 全部落盘后，对 v1 盘执行 upgrade v2（数据面开门前）。
	 * PPL 为阵列级单日志（recovery 只扫首个有 ppl_ctx 的盘），但 VALIDATE_MD
	 * 给每个 bdev 都分配了 ppl_ctx；upgrade API 幂等，v2 盘直接 cb(0) 跳过，
	 * v1 盘（仅 recovery 扫描盘，ppl_super_load_cb 从盘上加载了 v1 super）
	 * 执行清零 record 区 + 写 v2 super。*/
	up = calloc(1, sizeof(*up));
	if (up == NULL) {
		/* 无法分配 upgrade 上下文：不清 RESTORING，数据面保持关闭（安全降级）*/
		SPDK_ERRLOG("online: upgrade ctx alloc failed, RESTORING retained\n");
		return;
	}
	up->raid = raid;
	up->idx = 0;
	up->status = 0;
	parity_fixup_upgrade_next(up);
}

static void
parity_fixup_upgrade_cb(int status, void *cb_arg)
{
	struct parity_fixup_upgrade *up = cb_arg;

	if (status != 0 && up->status == 0) {
		up->status = status;
		/* 记录首个失败但不中断遍历：让所有 v1 盘都有机会尝试升级，
		 * 便于一次性暴露全部失败盘。*/
	}
	up->idx++;
	parity_fixup_upgrade_next(up);
}

static void
parity_fixup_upgrade_next(struct parity_fixup_upgrade *up)
{
	struct poweraid_raid_common_raid *raid = up->raid;
	struct poweraid_raid_common_bdev *bdev;

	while (up->idx < raid->num_base_bdevs) {
		bdev = raid->base_bdevs[up->idx];
		if (bdev != NULL && bdev->ppl_ctx != NULL) {
			poweraid_raid_common_ppl_upgrade_v2(
				(struct poweraid_raid_common_ppl_ctx *)bdev->ppl_ctx,
				parity_fixup_upgrade_cb, up);
			return;  /* 等 cb */
		}
		up->idx++;
	}

	/* 全部遍历完成：成功才清 RESTORING 开门；失败保持关闭。
	 * 失败时盘上仍 v1，开门会被 v33 v2 几何写入腐化，必须人工介入。*/
	if (up->status != 0) {
		SPDK_ERRLOG("online: parity fixup done but v1→v2 upgrade failed (%d), "
			    "data plane stays closed (RESTORING retained)\n", up->status);
		/* 不清 RESTORING */
	} else {
		poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_RESTORING);
	}
	free(up);
}

/* stop 与 fixup 并发时安全终止（通道可能已销毁，不能再提交 bdev IO）*/
static void
parity_fixup_abort(struct parity_fixup *op, const char *why)
{
	struct poweraid_raid_common_raid *raid = op->raid;

	SPDK_WARNLOG("online: parity fixup aborted (%s) at %u/%u\n",
		     why, op->idx, op->num);
	if (op->pbuf != NULL) {
		spdk_dma_free(op->pbuf);
	}
	if (op->qbuf != NULL) {
		spdk_dma_free(op->qbuf);
	}
	poweraid_raid_common_recovery_free_result(op->results);
	free(op);
	poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_RESTORING);
}

static void
parity_fixup_write_or_next(struct parity_fixup *op)
{
	struct poweraid_raid_common_bdev *bdev;
	struct spdk_bdev_desc *desc;
	struct spdk_io_channel *ch;
	uint64_t stripe = op->results[op->idx].stripe_id;
	uint8_t p_idx, q_idx;
	uint64_t offset;
	int rc;

	if (poweraid_raid_state_test(&op->raid->state, POWERAID_RAID_ST_OFFLINE)) {
		parity_fixup_abort(op, "stop before parity write");
		return;
	}

	poweraid_raid_common_get_parity_idx(op->raid, stripe, &p_idx, &q_idx);

	/* 写 P */
	bdev = op->raid->base_bdevs[p_idx];
	desc = (struct spdk_bdev_desc *)bdev->desc;
	ch = (struct spdk_io_channel *)bdev->ch;
	offset = op->raid->data_offset_blocks + stripe * op->raid->strip_size;

	op->write_remaining = op->num_parity;  /* RAID5=1, RAID6=2 */

	rc = spdk_bdev_write_blocks(desc, ch, op->pbuf, offset,
				    op->raid->strip_size,
				    parity_fixup_write_cb, op);
	if (rc != 0) {
		SPDK_ERRLOG("fixup: P write rc=%d stripe=%"PRIu64"\n", rc, stripe);
		op->write_remaining--;
	}

	/* RAID6: 写 Q */
	if (op->num_parity >= 2 && op->write_remaining > 0) {
		bdev = op->raid->base_bdevs[q_idx];
		desc = (struct spdk_bdev_desc *)bdev->desc;
		ch = (struct spdk_io_channel *)bdev->ch;
		rc = spdk_bdev_write_blocks(desc, ch, op->qbuf, offset,
					    op->raid->strip_size,
					    parity_fixup_write_cb, op);
		if (rc != 0) {
			SPDK_ERRLOG("fixup: Q write rc=%d stripe=%"PRIu64"\n", rc, stripe);
			if (--op->write_remaining == 0) {
				/* P 也失败了，直接进下一个 */
				spdk_dma_free(op->pbuf);
				op->pbuf = NULL;
				if (op->qbuf) { spdk_dma_free(op->qbuf); op->qbuf = NULL; }
				op->idx++;
				parity_fixup_next(op);
			}
		}
	}

	if (op->write_remaining == 0) {
		/* 所有写都同步失败，进下一个 */
		spdk_dma_free(op->pbuf);
		op->pbuf = NULL;
		if (op->qbuf) { spdk_dma_free(op->qbuf); op->qbuf = NULL; }
		op->idx++;
		parity_fixup_next(op);
	}
}

static void
parity_fixup_read_cb(int status, const void *buf, size_t len, void *cb_arg)
{
	struct parity_fixup *op = cb_arg;
	uint8_t *dst = op->pbuf;
	const uint8_t *src = buf;
	size_t i;

	if (poweraid_raid_state_test(&op->raid->state, POWERAID_RAID_ST_OFFLINE)) {
		parity_fixup_abort(op, "stop during fixup reads");
		return;
	}
	if (status != 0 || buf == NULL || len != op->strip_bytes) {
		SPDK_ERRLOG("fixup: read chunk %u failed (%d) stripe=%"PRIu64"\n",
			    op->chunk, status, op->results[op->idx].stripe_id);
		spdk_dma_free(op->pbuf);
		op->pbuf = NULL;
		if (op->qbuf) { spdk_dma_free(op->qbuf); op->qbuf = NULL; }
		op->idx++;
		parity_fixup_next(op);
		return;
	}

	/* P: XOR 累加 */
	for (i = 0; i < len; i++) {
		dst[i] ^= src[i];
	}

	/* Q: GF8 累加 qbuf[j] ^= α^chunk × src[j]（标量实现，fixup 非热路径）*/
	if (op->num_parity >= 2) {
		uint8_t *q = op->qbuf;
		uint8_t coeff = poweraid_raid_common_gf8_exp[op->chunk];  /* α^chunk */
		for (i = 0; i < len; i++) {
			q[i] ^= poweraid_raid_common_gf8_mul_scalar(coeff, src[i]);
		}
	}

	op->chunk++;
	if (op->chunk < op->data_chunks) {
		op->raid->ops.read_strip(op->raid,
			op->results[op->idx].stripe_id, op->chunk,
			op->raid->strip_size, parity_fixup_read_cb, op);
		return;
	}
	parity_fixup_write_or_next(op);
}

static void
parity_fixup_write_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct parity_fixup *op = cb_arg;
	struct poweraid_raid_common_bdev *bdev;
	uint64_t stripe = op->results[op->idx].stripe_id;
	uint8_t p_idx, q_idx;
	uint64_t offset;
	int rc;

	if (bdev_io != NULL) {
		spdk_bdev_free_io(bdev_io);
	}
	if (poweraid_raid_state_test(&op->raid->state, POWERAID_RAID_ST_OFFLINE)) {
		parity_fixup_abort(op, "stop after parity write");
		return;
	}
	if (!success) {
		SPDK_ERRLOG("fixup: parity write failed stripe=%"PRIu64"\n", stripe);
	}

	if (--op->write_remaining > 0) {
		/* 等待另一个 parity 写完成（RAID6）*/
		return;
	}

	/* 所有 parity 写完成，发起 flush */
	poweraid_raid_common_get_parity_idx(op->raid, stripe, &p_idx, &q_idx);
	op->write_remaining = op->num_parity;

	/* flush P */
	bdev = op->raid->base_bdevs[p_idx];
	offset = op->raid->data_offset_blocks + stripe * op->raid->strip_size;
	rc = spdk_bdev_flush_blocks((struct spdk_bdev_desc *)bdev->desc,
				    (struct spdk_io_channel *)bdev->ch,
				    offset, op->raid->strip_size,
				    parity_fixup_flush_cb, op);
	if (rc != 0) {
		parity_fixup_flush_cb(NULL, true, op);
	}

	/* RAID6: flush Q */
	if (op->num_parity >= 2 && op->write_remaining > 0) {
		bdev = op->raid->base_bdevs[q_idx];
		rc = spdk_bdev_flush_blocks((struct spdk_bdev_desc *)bdev->desc,
					    (struct spdk_io_channel *)bdev->ch,
					    offset, op->raid->strip_size,
					    parity_fixup_flush_cb, op);
		if (rc != 0) {
			parity_fixup_flush_cb(NULL, true, op);
		}
	}
}

static void
parity_fixup_flush_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct parity_fixup *op = cb_arg;

	if (bdev_io != NULL) {
		spdk_bdev_free_io(bdev_io);
	}
	if (poweraid_raid_state_test(&op->raid->state, POWERAID_RAID_ST_OFFLINE)) {
		parity_fixup_abort(op, "stop after fixup flush");
		return;
	}
	if (!success) {
		SPDK_ERRLOG("fixup: flush failed stripe=%"PRIu64"\n",
			    op->results[op->idx].stripe_id);
	}
	if (--op->write_remaining > 0) {
		return;
	}
	spdk_dma_free(op->pbuf);
	op->pbuf = NULL;
	if (op->qbuf) {
		spdk_dma_free(op->qbuf);
		op->qbuf = NULL;
	}
	op->idx++;
	parity_fixup_next(op);
}

static void
parity_fixup_next(struct parity_fixup *op)
{
	if (poweraid_raid_state_test(&op->raid->state, POWERAID_RAID_ST_OFFLINE)) {
		parity_fixup_abort(op, "stop");
		return;
	}
	while (op->idx < op->num) {
		enum poweraid_raid_common_recovery_action act = op->results[op->idx].action;
		if (act != POWERAID_RECOVERY_ACT_NONE &&
		    act != POWERAID_RECOVERY_ACT_REWRITE_PARITY) {
			op->idx++;  /* INCONSISTENT：不处理 */
			continue;
		}
		op->chunk = 0;
		op->pbuf = spdk_dma_malloc(op->strip_bytes, 0x1000, NULL);
		if (op->pbuf == NULL) {
			SPDK_ERRLOG("fixup: alloc pbuf failed\n");
			op->idx++;
			continue;
		}
		memset(op->pbuf, 0, op->strip_bytes);
		if (op->num_parity >= 2) {
			op->qbuf = spdk_dma_malloc(op->strip_bytes, 0x1000, NULL);
			if (op->qbuf == NULL) {
				SPDK_ERRLOG("fixup: alloc qbuf failed\n");
				spdk_dma_free(op->pbuf);
				op->pbuf = NULL;
				op->idx++;
				continue;
			}
			memset(op->qbuf, 0, op->strip_bytes);
		}
		op->raid->ops.read_strip(op->raid,
			op->results[op->idx].stripe_id, 0,
			op->raid->strip_size, parity_fixup_read_cb, op);
		return;
	}
	parity_fixup_finish(op);
}

/* recovery_run 完成回调（阶段 2）：
 *   - 打印三分支判定结果；
 *   - 对 NONE / REWRITE_PARITY 的 stripe 异步重算重写 parity（flush 落盘）；
 *   - INCONSISTENT 仅告警（部分写，阶段 2 无法重构数据，留 scrub/阶段 3+）。*/
static void
poweraid_raid_common_online_recovery_done(int status,
		const struct poweraid_raid_common_recovery_result *results,
		uint32_t num_results, void *cb_arg)
{
	struct poweraid_raid_common_raid *raid = cb_arg;
	struct parity_fixup *op;
	uint32_t i;

	if (status != 0) {
		SPDK_ERRLOG("online: recovery failed (%d) raid=%p\n", status, raid);
		poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_RESTORING);
		return;
	}
	if (num_results == 0) {
		SPDK_NOTICELOG("poweraid_raid_common_ppl: replay clean (no uncommitted) raid=%p\n", raid);
		poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_RESTORING);
		return;
	}
	SPDK_NOTICELOG("poweraid_raid_common_ppl: replay found %u uncommitted records raid=%p\n",
		       num_results, raid);
	for (i = 0; i < num_results; i++) {
		const char *act = "NONE";
		switch (results[i].action) {
		case POWERAID_RECOVERY_ACT_REWRITE_PARITY: act = "REWRITE_PARITY"; break;
		case POWERAID_RECOVERY_ACT_INCONSISTENT:  act = "INCONSISTENT"; break;
		default: break;
		}
		SPDK_NOTICELOG("recovery: rec seq=%" PRIu64 " stripe=%" PRIu64 " → %s\n",
			       results[i].seq, results[i].stripe_id, act);
	}

	op = calloc(1, sizeof(*op));
	if (op == NULL) {
		poweraid_raid_common_recovery_free_result((struct poweraid_raid_common_recovery_result *)results);
		return;
	}
	op->raid = raid;
	op->results = (struct poweraid_raid_common_recovery_result *)results;
	op->num = num_results;
	op->num_parity = raid->num_parity;
	op->data_chunks = raid->num_base_bdevs - raid->num_parity;
	op->strip_bytes = (size_t)raid->strip_size * raid->block_size;
	parity_fixup_next(op);
}

/* 实际置 ONLINE 并触发 recovery（新卷初始化完成 / 既有卷直接进入）。
 * skip_recovery=true：新卷刚 ppl_init（PPL region 已清零 + super 已写），
 * 无 uncommitted record，跳过 recovery 避免无谓扫描 8191 个 slot。
 * 既有卷必须 recovery（可能有掉电遗留的 uncommitted record）。*/
static void
raid_enter_online(struct poweraid_raid_common_raid *raid, bool skip_recovery)
{
	uint8_t i;

	poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_OFFLINE);

	if (!skip_recovery) {
		/* 恢复（含 parity fixup）完成前数据面必须保持关闭：先置 RESTORING 再置 ONLINE，
		 * submit 门控要求 ONLINE && !RESTORING，RESTORING 在 recovery 回调/fixup
		 * 结束时才清除。*/
		for (i = 0; i < raid->num_base_bdevs; i++) {
			if (raid->base_bdevs[i] != NULL && raid->base_bdevs[i]->ppl_ctx != NULL) {
				poweraid_raid_state_set(&raid->state, POWERAID_RAID_ST_RESTORING);
				break;
			}
		}
	}
	poweraid_raid_state_set(&raid->state, POWERAID_RAID_ST_ONLINE);

	if (!skip_recovery) {
		/* 触发 PPL 恢复：扫描首个带 ppl_ctx 的盘 */
		for (i = 0; i < raid->num_base_bdevs; i++) {
			if (raid->base_bdevs[i] != NULL && raid->base_bdevs[i]->ppl_ctx != NULL) {
				SPDK_NOTICELOG("online: kick recovery on bdev[%u] ppl_ctx=%p\n",
					       i, raid->base_bdevs[i]->ppl_ctx);
				poweraid_raid_common_recovery_run(raid->base_bdevs[i]->ppl_ctx, raid,
						     raid->ops.read_strip,
						     poweraid_raid_common_online_recovery_done, raid);
				break;
			}
		}
	}
}

/* 新卷 PPL 初始化：逐盘 alloc ppl_ctx + ppl_init（写 PPL super + flush）。*/
struct fresh_ppl_op {
	struct poweraid_raid_common_raid	*raid;
	uint8_t				idx;
	int				status;
	uint64_t			region_offset;
	uint64_t			region_size;
};

static void fresh_ppl_init_cb(int status, void *cb_arg);

static void
fresh_ppl_step(struct fresh_ppl_op *op)
{
	struct poweraid_raid_common_bdev *bdev;
	struct poweraid_raid_common_ppl_ctx *ppl_ctx;

	while (op->idx < op->raid->num_base_bdevs) {
		bdev = op->raid->base_bdevs[op->idx];
		if (bdev == NULL || bdev->desc == NULL || bdev->ch == NULL) {
			SPDK_ERRLOG("fresh_init: bdev[%u] not ready\n", op->idx);
			op->status = -EINVAL;
			op->idx++;
			continue;
		}
		ppl_ctx = poweraid_raid_common_ppl_alloc(bdev->desc,
					(struct spdk_io_channel *)bdev->ch,
					op->raid->block_size,
					op->region_offset, op->region_size);
		if (ppl_ctx == NULL) {
			SPDK_ERRLOG("fresh_init: ppl_alloc failed bdev[%u]\n", op->idx);
			op->status = -ENOMEM;
			op->idx++;
			continue;
		}
		bdev->ppl_ctx = ppl_ctx;
		poweraid_raid_common_ppl_init(ppl_ctx, fresh_ppl_init_cb, op);
		return;  /* 等回调 */
	}

	if (op->status != 0) {
		SPDK_ERRLOG("fresh_init: PPL init failed (%d)\n", op->status);
	}
	SPDK_NOTICELOG("fresh_init: all %u PPL regions initialized\n",
		       op->raid->num_base_bdevs);
	raid_enter_online(op->raid, true);  /* 新卷：PPL 已清零+init，跳过 recovery */
	free(op);
}

static void
fresh_ppl_init_cb(int status, void *cb_arg)
{
	struct fresh_ppl_op *op = cb_arg;

	if (status != 0) {
		SPDK_ERRLOG("fresh_init: ppl_init bdev[%u] failed (%d)\n",
			    op->idx, status);
		op->status = status;
	}
	op->idx++;
	fresh_ppl_step(op);
}

/* 框架委托 sb 写盘完成回调（一次性，由 sb_hook_write 的 trampoline 派发）：
 * 新卷公共段 + ext 已随框架唯一写者落盘，开始逐盘 PPL 初始化。*/
static void
fresh_persist_done(int status, void *cb_arg)
{
	struct poweraid_raid_common_raid *raid = cb_arg;
	struct fresh_ppl_op *op;

	if (status != 0) {
		SPDK_ERRLOG("fresh_init: sb persist failed (%d) raid=%s\n",
			    status, raid->name);
		/* 仍继续上线（无 PPL 保护降级），避免卷悬挂 */
	}
	op = calloc(1, sizeof(*op));
	if (op == NULL) {
		raid_enter_online(raid, true);  /* 新卷：内存不足降级上线，跳过 recovery */
		return;
	}
	op->raid = raid;
	if (poweraid_raid_common_sb_get_ppl_region(raid, &op->region_offset,
					      &op->region_size) != 0) {
		/* 非 F_PPL 卷（raid1f/F_MWL）无 PPL 区为正常情况：
		 * Task 3 起在此分支接入 MWL 区 fresh 初始化，当前直接上线。*/
		SPDK_DEBUGLOG(raid5f_sm_raid,
			      "fresh_init: no PPL region (level=%u raid=%s), skip\n",
			      raid->level, raid->name);
		free(op);
		raid_enter_online(raid, true);  /* 新卷：无 PPL 区，跳过 recovery */
		return;
	}
	fresh_ppl_step(op);
}

/* ONLINE：所有 base bdev 就绪后的汇聚点。
 * 方向 B（issue #11）：框架是唯一 sb 写者——其 configure 流程在 start()
 * 返回后委托 sb_hook_write 落盘。
 * - 新卷：注册一次性持久化回调，等框架写盘完成回调再逐盘 ppl_init；
 * - 既有卷（VALIDATE_MD 已按 ext 分配 ppl_ctx）：直接置 ONLINE → recovery。
 */
void
poweraid_raid_common_sm_raid_online(struct poweraid_raid_common_raid *raid,
			       enum poweraid_raid_common_raid_event event)
{
	uint8_t i;
	bool all_fresh;

	SPDK_DEBUGLOG(raid5f_sm_raid, "online: raid=%p old_state=0x%" PRIx64
		      " event=%u\n", raid, raid ? raid->state : 0ULL,
		      (uint32_t)event);
	(void)event;

	if (raid == NULL) {
		return;
	}

	all_fresh = true;
	for (i = 0; i < raid->num_base_bdevs; i++) {
		if (raid->base_bdevs[i] != NULL &&
		    raid->base_bdevs[i]->md_present) {
			all_fresh = false;
			break;
		}
	}

	if (all_fresh) {
		if (raid->raid_bdev != NULL && raid->raid_bdev->superblock_enabled) {
			SPDK_NOTICELOG("online: fresh volume, awaiting framework sb persist raid=%s\n",
				       raid->name);
			/* 框架 configure 的委托写在 start() 返回后发起；此处注册的回调由
			 * sb_hook_write 完成路径派发一次。 */
			raid->sb_persist_done_cb = fresh_persist_done;
			raid->sb_persist_done_arg = raid;
			return;  /* raid_enter_online 由持久化回调触发 */
		}

		/* superblock=false：框架 configure 对 sb 关闭的卷直接 cont、永不走
		 * 委托写（bdev_raid_configure），上面的持久化回调不会派发——照旧
		 * 等待将永不上线（回归：fio 停在 Starting 无 IO 下发）。
		 * 非持久卷按 create 语义不落盘 sb（重启不重装配），本地建 ctx 取
		 * PPL/MWL region 布局后直接 fresh init 上线。 */
		SPDK_NOTICELOG("online: fresh volume, superblock disabled, direct init raid=%s\n",
			       raid->name);
		if (poweraid_raid_common_sb_priv_ensure_fresh(raid) != 0) {
			SPDK_ERRLOG("online: fresh sb ctx alloc failed raid=%s, "
				    "online without PPL/MWL init\n", raid->name);
		}
		fresh_persist_done(0, raid);
		return;
	}

	raid_enter_online(raid, false);  /* 既有卷：需要 recovery 处理掉电遗留 */
}

/* OFFLINE：清 RAID_ST_ONLINE，置 OFFLINE。卷停止接受 IO。
 * 后续由 EV_DESTROY_COMPLETE 走销毁路径。
 * 参考：XISRC xnr_offline 清位 + raid5f_stop 返回 false 异步（L1119）。
 */
void
poweraid_raid_common_sm_raid_offline(struct poweraid_raid_common_raid *raid,
				enum poweraid_raid_common_raid_event event)
{
	SPDK_DEBUGLOG(raid5f_sm_raid, "offline: raid=%p old_state=0x%" PRIx64
		      " event=%u\n", raid, raid ? raid->state : 0ULL,
		      (uint32_t)event);
	(void)event;

	if (raid == NULL) {
		return;
	}

	poweraid_raid_state_clear(&raid->state, POWERAID_RAID_ST_ONLINE);
	poweraid_raid_state_set(&raid->state, POWERAID_RAID_ST_OFFLINE);
}

/* ===== 全局 RAID FSM 分派表（dispatch.c 引用）=====
 * 索引 = enum poweraid_raid_common_raid_event，值 = handler 函数指针。
 * 槽位与 enum 顺序严格对齐（designated initializer 已保证）。
 */
poweraid_raid_common_raid_handler_t
poweraid_raid_common_raid_fsm[POWERAID_RAID_EV_COUNT_REAL] = {
	[POWERAID_RAID_EV_CREATE_DEV]         = poweraid_raid_common_sm_raid_create_dev,
	[POWERAID_RAID_EV_DESTROY_DEV]        = poweraid_raid_common_sm_raid_destroy_dev,
	[POWERAID_RAID_EV_CREATE_OLD_DEV]     = poweraid_raid_common_sm_raid_create_old_dev,
	[POWERAID_RAID_EV_OPEN_BDEVS]         = poweraid_raid_common_sm_raid_open_bdevs,
	[POWERAID_RAID_EV_CREATE_DSC]         = poweraid_raid_common_sm_raid_create_dsc,
	[POWERAID_RAID_EV_CREATE_OLD_DSC]     = poweraid_raid_common_sm_raid_create_old_dsc,
	[POWERAID_RAID_EV_ONLINE]             = poweraid_raid_common_sm_raid_online,
	[POWERAID_RAID_EV_OFFLINE]             = poweraid_raid_common_sm_raid_offline,
	[POWERAID_RAID_EV_DESTROY_COMPLETE]    = poweraid_raid_common_sm_raid_destroy_complete,
	[POWERAID_RAID_EV_FINISH]             = poweraid_raid_common_sm_raid_finish,
	[POWERAID_RAID_EV_CHECK_MD]           = poweraid_raid_common_sm_raid_check_md,
	[POWERAID_RAID_EV_APPLY_PARAMS]       = poweraid_raid_common_sm_raid_apply_params,
	[POWERAID_RAID_EV_SAVE_CONFIG]        = poweraid_raid_common_sm_raid_save_config,
	[POWERAID_RAID_EV_UPDATE_CONFIG]      = poweraid_raid_common_sm_raid_update_config,
	[POWERAID_RAID_EV_UPDATE_CONFIG2]     = poweraid_raid_common_sm_raid_update_config2,
	[POWERAID_RAID_EV_DISK_OPEN]          = poweraid_raid_common_sm_raid_disk_open,
	[POWERAID_RAID_EV_DISK_VERIFY]        = poweraid_raid_common_sm_raid_disk_verify,
	[POWERAID_RAID_EV_DISK_ADD]           = poweraid_raid_common_sm_raid_disk_add,
	[POWERAID_RAID_EV_DISK_ADD_NEW]       = poweraid_raid_common_sm_raid_disk_add_new,
	[POWERAID_RAID_EV_DISK_ADD_CANCEL]    = poweraid_raid_common_sm_raid_disk_add_cancel,
	[POWERAID_RAID_EV_DISK_REMOVE]        = poweraid_raid_common_sm_raid_disk_remove,
	[POWERAID_RAID_EV_DISK_ONLINE]        = poweraid_raid_common_sm_raid_disk_online,
	[POWERAID_RAID_EV_START_INIT]         = poweraid_raid_common_sm_raid_start_init,
	[POWERAID_RAID_EV_START_RECON]        = poweraid_raid_common_sm_raid_start_recon,
	[POWERAID_RAID_EV_START_SCRUB]        = poweraid_raid_common_sm_raid_start_scrub,
	[POWERAID_RAID_EV_START_RESTRIPE]     = poweraid_raid_common_sm_raid_start_restripe,
	[POWERAID_RAID_EV_WAIT_SERVICES_STOP] = poweraid_raid_common_sm_raid_wait_services_stop,
	[POWERAID_RAID_EV_WAIT_IO_END]        = poweraid_raid_common_sm_raid_wait_io_end,
	[POWERAID_RAID_EV_WAIT_FLUSH_MD]      = poweraid_raid_common_sm_raid_wait_flush_md,
	[POWERAID_RAID_EV_WRITE_LOCK]         = poweraid_raid_common_sm_raid_write_lock,
	[POWERAID_RAID_EV_ADD_RAID]           = poweraid_raid_common_sm_raid_add_raid,
	[POWERAID_RAID_EV_REMOVE_RAID]        = poweraid_raid_common_sm_raid_remove_raid,
	[POWERAID_RAID_EV_REMOVE_RAID_CONFIG] = poweraid_raid_common_sm_raid_remove_raid_config,
	[POWERAID_RAID_EV_MGMT_CALLBACK]      = poweraid_raid_common_sm_raid_mgmt_callback,
	[POWERAID_RAID_EV_MGMT_GET_CALLBACK]  = poweraid_raid_common_sm_raid_mgmt_get_callback,
	[POWERAID_RAID_EV_REGISTER_BDEV]      = poweraid_raid_common_sm_raid_register_bdev,
	[POWERAID_RAID_EV_IODEV_UNREGISTER]   = poweraid_raid_common_sm_raid_iodev_unregister,
	[POWERAID_RAID_EV_UNREGISTER_BDEV]    = poweraid_raid_common_sm_raid_unregister_bdev,
};

SPDK_STATIC_ASSERT(SPDK_COUNTOF(poweraid_raid_common_raid_fsm) ==
		   POWERAID_RAID_EV_COUNT_REAL,
		   "raid fsm table size mismatch with enum");

/* ===== 缓冲池实现（data_buf / parity_buf 预分配）=====
 *
 * 优化点：原 full-stripe 写路径每 IO 调用 spdk_dma_malloc/free 分配
 * data_buf（整 stripe）和 parity_buf（单 strip），频繁分配释放导致：
 *   1. DMA allocator 锁竞争（spdk_dma_malloc 内部有 mpool 锁）
 *   2. 缓存行/TLB 抖动
 *   3. 延迟不稳定
 *
 * 方案：per-channel 预分配 MAX_STRIPES 个 data_buf 和 parity_buf，
 *       池空时 fallback 到 spdk_dma_malloc，池满时 put 直接 free。
 *       与 stripe_request 池深度对齐，正常负载下零 malloc。
 *       per-channel 单线程访问，无需锁。
 */

int
poweraid_raid_common_buf_pool_init(struct poweraid_raid_common_io_channel *ch,
				   struct poweraid_raid_common_raid *raid)
{
	uint32_t data_chunks = raid->num_base_bdevs - raid->num_parity;
	uint32_t strip_bytes = raid->strip_size * raid->block_size;
	struct poweraid_raid_common_buf *entry;
	int i;

	ch->data_buf_size = strip_bytes * data_chunks;
	ch->parity_buf_size = strip_bytes;
	ch->q_buf_size = strip_bytes;
	ch->n_data_bufs = 0;
	ch->n_parity_bufs = 0;
	ch->n_q_bufs = 0;

	TAILQ_INIT(&ch->free_data_bufs);
	TAILQ_INIT(&ch->free_parity_bufs);
	TAILQ_INIT(&ch->free_q_bufs);

	for (i = 0; i < POWERAID_RAID_COMMON_MAX_STRIPES; i++) {
		entry = calloc(1, sizeof(*entry));
		if (entry == NULL) {
			goto err;
		}
		entry->buf = spdk_dma_malloc(ch->data_buf_size, 0, NULL);
		if (entry->buf == NULL) {
			free(entry);
			goto err;
		}
		TAILQ_INSERT_HEAD(&ch->free_data_bufs, entry, link);
		ch->n_data_bufs++;
	}

	for (i = 0; i < POWERAID_RAID_COMMON_MAX_STRIPES; i++) {
		entry = calloc(1, sizeof(*entry));
		if (entry == NULL) {
			goto err;
		}
		entry->buf = spdk_dma_malloc(ch->parity_buf_size, 0, NULL);
		if (entry->buf == NULL) {
			free(entry);
			goto err;
		}
		TAILQ_INSERT_HEAD(&ch->free_parity_bufs, entry, link);
		ch->n_parity_bufs++;
	}

	/* RAID6：预分配 Q 缓冲池 */
	if (raid->num_parity >= 2) {
		for (i = 0; i < POWERAID_RAID_COMMON_MAX_STRIPES; i++) {
			entry = calloc(1, sizeof(*entry));
			if (entry == NULL) {
				goto err;
			}
			entry->buf = spdk_dma_malloc(ch->q_buf_size, 0, NULL);
			if (entry->buf == NULL) {
				free(entry);
				goto err;
			}
			TAILQ_INSERT_HEAD(&ch->free_q_bufs, entry, link);
			ch->n_q_bufs++;
		}
	}

	SPDK_DEBUGLOG(raid5f_sm_raid, "buf_pool_init: data_buf=%"PRIu32
		      "B x%d parity_buf=%"PRIu32"B x%d q_buf=%"PRIu32"B x%d\n",
		      ch->data_buf_size, ch->n_data_bufs,
		      ch->parity_buf_size, ch->n_parity_bufs,
		      ch->q_buf_size, ch->n_q_bufs);
	return 0;

err:
	poweraid_raid_common_buf_pool_destroy(ch);
	return -ENOMEM;
}

void
poweraid_raid_common_buf_pool_destroy(struct poweraid_raid_common_io_channel *ch)
{
	struct poweraid_raid_common_buf *entry;

	while ((entry = TAILQ_FIRST(&ch->free_data_bufs))) {
		TAILQ_REMOVE(&ch->free_data_bufs, entry, link);
		spdk_dma_free(entry->buf);
		free(entry);
	}
	ch->n_data_bufs = 0;

	while ((entry = TAILQ_FIRST(&ch->free_parity_bufs))) {
		TAILQ_REMOVE(&ch->free_parity_bufs, entry, link);
		spdk_dma_free(entry->buf);
		free(entry);
	}
	ch->n_parity_bufs = 0;

	while ((entry = TAILQ_FIRST(&ch->free_q_bufs))) {
		TAILQ_REMOVE(&ch->free_q_bufs, entry, link);
		spdk_dma_free(entry->buf);
		free(entry);
	}
	ch->n_q_bufs = 0;
}

void *
poweraid_raid_common_get_data_buf(struct poweraid_raid_common_io_channel *ch)
{
	struct poweraid_raid_common_buf *entry;
	void *buf;

	entry = TAILQ_FIRST(&ch->free_data_bufs);
	if (entry != NULL) {
		TAILQ_REMOVE(&ch->free_data_bufs, entry, link);
		ch->n_data_bufs--;
		buf = entry->buf;
		free(entry);
		return buf;
	}
	/* 池空：fallback malloc（burst 场景）*/
	buf = spdk_dma_malloc(ch->data_buf_size, 0, NULL);
	return buf;
}

void *
poweraid_raid_common_get_parity_buf(struct poweraid_raid_common_io_channel *ch)
{
	struct poweraid_raid_common_buf *entry;
	void *buf;

	entry = TAILQ_FIRST(&ch->free_parity_bufs);
	if (entry != NULL) {
		TAILQ_REMOVE(&ch->free_parity_bufs, entry, link);
		ch->n_parity_bufs--;
		buf = entry->buf;
		free(entry);
		return buf;
	}
	buf = spdk_dma_malloc(ch->parity_buf_size, 0, NULL);
	return buf;
}

void
poweraid_raid_common_put_data_buf(struct poweraid_raid_common_io_channel *ch, void *buf)
{
	struct poweraid_raid_common_buf *entry;

	if (buf == NULL) {
		return;
	}
	if (ch->n_data_bufs < POWERAID_RAID_COMMON_MAX_STRIPES) {
		entry = calloc(1, sizeof(*entry));
		if (entry != NULL) {
			entry->buf = buf;
			TAILQ_INSERT_HEAD(&ch->free_data_bufs, entry, link);
			ch->n_data_bufs++;
			return;
		}
	}
	spdk_dma_free(buf);
}

void
poweraid_raid_common_put_parity_buf(struct poweraid_raid_common_io_channel *ch, void *buf)
{
	struct poweraid_raid_common_buf *entry;

	if (buf == NULL) {
		return;
	}
	if (ch->n_parity_bufs < POWERAID_RAID_COMMON_MAX_STRIPES) {
		entry = calloc(1, sizeof(*entry));
		if (entry != NULL) {
			entry->buf = buf;
			TAILQ_INSERT_HEAD(&ch->free_parity_bufs, entry, link);
			ch->n_parity_bufs++;
			return;
		}
	}
	spdk_dma_free(buf);
}

void *
poweraid_raid_common_get_q_buf(struct poweraid_raid_common_io_channel *ch)
{
	struct poweraid_raid_common_buf *entry;
	void *buf;

	entry = TAILQ_FIRST(&ch->free_q_bufs);
	if (entry != NULL) {
		TAILQ_REMOVE(&ch->free_q_bufs, entry, link);
		ch->n_q_bufs--;
		buf = entry->buf;
		free(entry);
		return buf;
	}
	buf = spdk_dma_malloc(ch->q_buf_size, 0, NULL);
	return buf;
}

void
poweraid_raid_common_put_q_buf(struct poweraid_raid_common_io_channel *ch, void *buf)
{
	struct poweraid_raid_common_buf *entry;

	if (buf == NULL) {
		return;
	}
	if (ch->n_q_bufs < POWERAID_RAID_COMMON_MAX_STRIPES) {
		entry = calloc(1, sizeof(*entry));
		if (entry != NULL) {
			entry->buf = buf;
			TAILQ_INSERT_HEAD(&ch->free_q_bufs, entry, link);
			ch->n_q_bufs++;
			return;
		}
	}
	spdk_dma_free(buf);
}

/* ===== 布局 helper（left-symmetric）===== */

void
poweraid_raid_common_get_parity_idx(struct poweraid_raid_common_raid *raid,
				    uint64_t stripe_index,
				    uint8_t *p_idx, uint8_t *q_idx)
{
	uint8_t n = raid->num_base_bdevs;
	uint64_t s = stripe_index % n;

	/* P: left-symmetric，stripe 0 在 n-1，每 stripe 左移 */
	*p_idx = (uint8_t)(n - 1 - s);

	if (raid->num_parity >= 2) {
		/* Q: 在 P 左侧（即 n-2-s），处理回卷 */
		*q_idx = (uint8_t)((n - 2 - s + n) % n);
	} else {
		*q_idx = n;  /* 无效值（RAID5 无 Q）*/
	}
}

uint8_t
poweraid_raid_common_data_to_phys(uint8_t data_idx, uint8_t p_idx,
				   uint8_t q_idx, uint8_t num_base_bdevs)
{
	uint8_t phys = 0;
	uint8_t seen = 0;

	for (phys = 0; phys < num_base_bdevs; phys++) {
		if (phys != p_idx && phys != q_idx) {
			if (seen == data_idx) {
				return phys;
			}
			seen++;
		}
	}
	return num_base_bdevs;  /* 不应到达 */
}

uint8_t
poweraid_raid_common_phys_to_data(uint8_t phys, uint8_t p_idx, uint8_t q_idx)
{
	uint8_t count = 0;
	uint8_t i;

	for (i = 0; i < phys; i++) {
		if (i != p_idx && i != q_idx) {
			count++;
		}
	}
	return count;
}
