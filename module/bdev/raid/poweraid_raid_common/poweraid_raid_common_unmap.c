/*   SPDX-License-Identifier: BSD-3-Clause
 *   Copyright (c) 2026 wuxi pantuo tech Inc. All rights reserved.
 *   PowerAID智能 RAID 存储管理系统 V1.0
 *   Author: jjh
 *
 *   UNMAP（discard → 写零）公共层实现，5f/6f 共用。
 *   设计说明见 poweraid_raid_common_unmap.h 文件头。
 */

#include "spdk/stdinc.h"
#include "spdk/log.h"
#include "spdk/thread.h"

#include "../bdev_raid.h"
#include "poweraid_raid_common_unmap.h"
#include "poweraid_raid_common_rmw.h"
#include "poweraid_raid_common_rebuild.h"

SPDK_LOG_REGISTER_COMPONENT(poweraid_raid_unmap)

/* 一次 UNMAP IO 的上下文：按 stripe 串行推进 */
struct unmap_op {
	struct raid_bdev_io *raid_io;
	struct poweraid_raid_common_raid *raid;
	/* 当前 stripe 实际使用的 raid channel（重建窗口内为 shadow channel）*/
	struct raid_bdev_io_channel *eff_ch;

	uint32_t data_chunks;
	uint32_t strip_blocks;	/* 每 strip 的块数 */
	uint32_t strip_bytes;
	uint64_t stripe_blocks;	/* 每 stripe 数据块数 = strip_blocks * data_chunks */

	uint64_t first_stripe;
	uint64_t last_stripe;
	uint64_t stripe;	/* 当前处理 stripe */

	uint64_t begin_block;	/* 原始 UNMAP 区间 [begin, end) */
	uint64_t end_block;

	void *zero_buf;		/* 全零 strip，整 chunk 覆盖时复用 */
	void **read_bufs;	/* [data_chunks] 部分覆盖 strip 的旧数据缓冲 */
	void **chunk_bufs;	/* [data_chunks] 传给 RMW 的新数据指针 */

	uint32_t *sub_off_bytes;	/* [data_chunks] 部分覆盖区间在 strip 内偏移 */
	uint32_t *sub_len_bytes;	/* [data_chunks] 部分覆盖区间长度 */

	uint64_t covered;	/* 当前 stripe 被覆盖的 data chunk 位图 */
	uint64_t phase2_bitmap;	/* 非 0：整 stripe 拆分后待提交的第二个 RMW */
	uint32_t read_pending;
	int status;		/* 当前 stripe 负 errno（0 = 正常）*/
};

static void unmap_next_stripe(struct unmap_op *op);
static void unmap_rmw_done(int status, void *cb_arg);

static void
unmap_stripe_bufs_free(struct unmap_op *op)
{
	uint32_t i;

	for (i = 0; i < op->data_chunks; i++) {
		if (op->read_bufs[i] != NULL) {
			spdk_dma_free(op->read_bufs[i]);
			op->read_bufs[i] = NULL;
		}
	}
}

static void
unmap_op_free(struct unmap_op *op)
{
	unmap_stripe_bufs_free(op);

	free(op->read_bufs);
	free(op->chunk_bufs);
	free(op->sub_off_bytes);
	free(op->sub_len_bytes);
	if (op->zero_buf != NULL) {
		spdk_dma_free(op->zero_buf);
	}
	free(op);
}

static void
unmap_complete(struct unmap_op *op, enum spdk_bdev_io_status status)
{
	struct raid_bdev_io *raid_io = op->raid_io;

	unmap_op_free(op);
	raid_bdev_io_complete(raid_io, status);
}

static enum spdk_bdev_io_status
unmap_errno_to_status(int rc)
{
	return rc == -ENOMEM ? SPDK_BDEV_IO_STATUS_NOMEM : SPDK_BDEV_IO_STATUS_FAILED;
}

/* 用 zero_buf / 读回的旧 strip 填充 RMW 需要的 chunk 缓冲指针 */
static void
unmap_fill_chunk_bufs(struct unmap_op *op, uint64_t bitmap)
{
	uint64_t bits = bitmap;

	while (bits) {
		uint32_t c = (uint32_t)__builtin_ctzll(bits);

		bits &= bits - 1;
		op->chunk_bufs[c] = op->read_bufs[c] != NULL ?
				    op->read_bufs[c] : op->zero_buf;
	}
}

/* 提交当前 stripe 的 RMW（整 stripe 覆盖时拆成两次）*/
static void
unmap_submit_rmw(struct unmap_op *op)
{
	uint32_t num_modified = (uint32_t)__builtin_popcountll(op->covered);
	int rc;

	unmap_fill_chunk_bufs(op, op->covered);

	if (num_modified < op->data_chunks) {
		rc = poweraid_raid_common_rmw_submit_merged(op->eff_ch, op->raid,
				op->stripe, op->covered, op->chunk_bufs,
				unmap_rmw_done, op);
	} else {
		/* 整 stripe 覆盖：RMW 不接受 num_modified == data_chunks，
		 * 拆成「除最高 chunk」+「最高 chunk」两次 RMW。
		 * 第二次在第一次完成后提交，读到的 parity 已是第一次更新后的值。*/
		uint64_t high_bit = 1ULL << (63 - (uint32_t)__builtin_clzll(op->covered));
		uint64_t first = op->covered & ~high_bit;

		op->phase2_bitmap = high_bit;
		rc = poweraid_raid_common_rmw_submit_merged(op->eff_ch, op->raid,
				op->stripe, first, op->chunk_bufs,
				unmap_rmw_done, op);
	}

	if (rc != 0) {
		SPDK_ERRLOG("unmap: rmw submit failed rc=%d stripe=%"PRIu64"\n",
			    rc, op->stripe);
		unmap_complete(op, unmap_errno_to_status(rc));
	}
}

static void
unmap_rmw_done(int status, void *cb_arg)
{
	struct unmap_op *op = cb_arg;
	int rc;

	if (status != 0) {
		SPDK_ERRLOG("unmap: rmw failed (%d) stripe=%"PRIu64"\n",
			    status, op->stripe);
		unmap_complete(op, SPDK_BDEV_IO_STATUS_FAILED);
		return;
	}

	/* 整 stripe 覆盖的第二次 RMW */
	if (op->phase2_bitmap != 0) {
		uint64_t bitmap = op->phase2_bitmap;

		op->phase2_bitmap = 0;
		rc = poweraid_raid_common_rmw_submit_merged(op->eff_ch, op->raid,
				op->stripe, bitmap, op->chunk_bufs,
				unmap_rmw_done, op);
		if (rc != 0) {
			SPDK_ERRLOG("unmap: phase2 rmw submit failed rc=%d\n", rc);
			unmap_complete(op, unmap_errno_to_status(rc));
		}
		return;
	}

	unmap_stripe_bufs_free(op);
	op->stripe++;
	unmap_next_stripe(op);
}

static void
unmap_read_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct unmap_op *op = cb_arg;
	uint64_t bits;
	uint32_t c;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		SPDK_ERRLOG("unmap: read old strip failed (remaining=%u)\n",
			    op->read_pending - 1);
		op->status = -EIO;
	}

	if (--op->read_pending != 0) {
		return;
	}

	if (op->status != 0) {
		unmap_complete(op, unmap_errno_to_status(op->status));
		return;
	}

	/* 读回旧 strip 后，把被 discard 的子区间置零 */
	bits = op->covered;
	while (bits) {
		c = (uint32_t)__builtin_ctzll(bits);
		bits &= bits - 1;
		if (op->read_bufs[c] != NULL) {
			memset((char *)op->read_bufs[c] + op->sub_off_bytes[c], 0,
			       op->sub_len_bytes[c]);
		}
	}

	unmap_submit_rmw(op);
}

/* 提交当前 stripe：先在无在途 IO 的情况下完成全部校验/分配，再发读 */
static void
unmap_start_stripe(struct unmap_op *op)
{
	struct raid_bdev *raid_bdev = op->raid->raid_bdev;
	uint64_t stripe_base, s_begin, s_end;
	uint32_t c_first, c_last, c;
	uint8_t p_idx, q_idx;
	enum poweraid_raid_common_gate gate;
	struct spdk_bdev_ext_io_opts io_opts = {0};
	int rc;

	stripe_base = op->stripe * op->stripe_blocks;

	/* 当前 stripe 内被 discard 的数据区 [s_begin, s_end)（相对 stripe 起始）*/
	s_begin = op->stripe == op->first_stripe ? op->begin_block - stripe_base : 0;
	s_end = op->stripe == op->last_stripe ?
		op->end_block - stripe_base : op->stripe_blocks;

	/* 重建窗口门控：未越过窗口不能写，整 IO 交回 bdev 层重试 */
	gate = poweraid_raid_common_rebuild_gate_classify(op->raid,
			op->raid_io->raid_ch, op->stripe, &op->eff_ch);
	if (gate == POWERAID_RAID_COMMON_GATE_WAIT) {
		SPDK_DEBUGLOG(poweraid_raid_unmap,
			      "unmap gated by rebuild window stripe=%"PRIu64"\n",
			      op->stripe);
		unmap_complete(op, SPDK_BDEV_IO_STATUS_NOMEM);
		return;
	}

	c_first = (uint32_t)(s_begin / op->strip_blocks);
	c_last = (uint32_t)((s_end - 1) / op->strip_blocks);
	op->covered = 0;
	op->read_pending = 0;
	op->phase2_bitmap = 0;
	op->status = 0;
	poweraid_raid_common_get_parity_idx(op->raid, op->stripe, &p_idx, &q_idx);

	/* Pass 1：计算覆盖位图与部分覆盖区间 */
	for (c = c_first; c <= c_last; c++) {
		uint64_t chunk_base = (uint64_t)c * op->strip_blocks;
		uint64_t lo = s_begin > chunk_base ? s_begin - chunk_base : 0;
		uint64_t hi = s_end < chunk_base + op->strip_blocks ?
			      s_end - chunk_base : op->strip_blocks;

		op->covered |= 1ULL << c;
		if (lo == 0 && hi == op->strip_blocks) {
			/* 整 chunk 覆盖：直接用全零 strip，无需读旧数据 */
			op->sub_len_bytes[c] = 0;
			continue;
		}
		op->sub_off_bytes[c] = (uint32_t)(lo * op->raid->block_size);
		op->sub_len_bytes[c] = (uint32_t)((hi - lo) * op->raid->block_size);
	}

	/* Pass 2：为部分覆盖 chunk 分配缓冲（此阶段无在途 IO，可安全失败）*/
	for (c = c_first; c <= c_last; c++) {
		if (op->sub_len_bytes[c] == 0) {
			continue;
		}
		if (op->read_bufs[c] == NULL) {
			op->read_bufs[c] = spdk_dma_malloc(op->strip_bytes,
							   0x1000, NULL);
			if (op->read_bufs[c] == NULL) {
				SPDK_ERRLOG("unmap: alloc strip buf failed\n");
				unmap_complete(op, SPDK_BDEV_IO_STATUS_NOMEM);
				return;
			}
		}
	}

	/* Pass 3：提交旧数据读 */
	io_opts.size = sizeof(io_opts);
	for (c = c_first; c <= c_last; c++) {
		uint8_t phys;
		struct raid_base_bdev_info *base_info;
		struct spdk_io_channel *base_ch;
		struct iovec iov;

		if (op->sub_len_bytes[c] == 0) {
			continue;
		}

		phys = poweraid_raid_common_data_to_phys((uint8_t)c, p_idx, q_idx,
							raid_bdev->num_base_bdevs);
		base_info = &raid_bdev->base_bdev_info[phys];
		base_ch = raid_bdev_channel_get_base_channel(op->eff_ch, phys);
		if (base_ch == NULL || base_info->desc == NULL) {
			SPDK_ERRLOG("unmap: no channel for data chunk %u (phys %u)\n",
				    c, phys);
			op->status = -ENODEV;
			break;
		}

		iov.iov_base = op->read_bufs[c];
		iov.iov_len = op->strip_bytes;
		op->read_pending++;
		rc = raid_bdev_readv_blocks_ext(base_info, base_ch, &iov, 1,
						stripe_base, op->strip_blocks,
						unmap_read_cb, op, &io_opts);
		if (rc != 0) {
			SPDK_ERRLOG("unmap: read data chunk %u failed rc=%d\n", c, rc);
			op->status = rc;
			op->read_pending--;
			break;
		}
	}

	if (op->status != 0) {
		if (op->read_pending == 0) {
			/* 无在途读，可立即安全完成（NOMEM 由 bdev 层重试）*/
			unmap_complete(op, unmap_errno_to_status(op->status));
		}
		/* 否则等最后一个在途读回调收尾 */
		return;
	}

	if (op->read_pending == 0) {
		unmap_submit_rmw(op);
	}
}

static void
unmap_next_stripe(struct unmap_op *op)
{
	if (op->stripe > op->last_stripe) {
		unmap_complete(op, SPDK_BDEV_IO_STATUS_SUCCESS);
		return;
	}
	unmap_start_stripe(op);
}

int
poweraid_raid_common_unmap_submit(struct raid_bdev_io *raid_io)
{
	struct raid_bdev *raid_bdev = raid_io->raid_bdev;
	struct poweraid_raid_common_raid *raid = raid_bdev->module_private;
	struct unmap_op *op;
	uint64_t stripe_blocks;
	uint32_t data_chunks;
	uint32_t i;

	/* 卷未 ONLINE（含恢复期 RESTORING）时交回 bdev 层排队重试 */
	if (!poweraid_raid_state_test(&raid->state, POWERAID_RAID_ST_ONLINE) ||
	    poweraid_raid_state_test(&raid->state, POWERAID_RAID_ST_RESTORING)) {
		SPDK_WARNLOG("poweraid raid: UNMAP before online, retry later\n");
		raid_bdev_io_complete(raid_io, SPDK_BDEV_IO_STATUS_NOMEM);
		return 0;
	}

	if (raid_io->num_blocks == 0) {
		raid_bdev_io_complete(raid_io, SPDK_BDEV_IO_STATUS_SUCCESS);
		return 0;
	}

	data_chunks = raid->num_base_bdevs - raid->num_parity;
	if (data_chunks < 2) {
		/* data_chunks == 1 时不存在「部分 stripe」RMW 路径，
		 * zero-fill 无法复用 RMW，直接拒绝（RAID5/6 正常配置不会命中）。*/
		SPDK_ERRLOG("unmap: unsupported geometry data_chunks=%u\n", data_chunks);
		raid_bdev_io_complete(raid_io, SPDK_BDEV_IO_STATUS_FAILED);
		return 0;
	}

	stripe_blocks = (uint64_t)raid->strip_size * data_chunks;
	op = calloc(1, sizeof(*op));
	if (op == NULL) {
		raid_bdev_io_complete(raid_io, SPDK_BDEV_IO_STATUS_NOMEM);
		return 0;
	}

	op->raid_io = raid_io;
	op->raid = raid;
	op->data_chunks = data_chunks;
	op->strip_blocks = raid->strip_size;
	op->strip_bytes = raid->strip_size * raid->block_size;
	op->stripe_blocks = stripe_blocks;
	op->begin_block = raid_io->offset_blocks;
	op->end_block = raid_io->offset_blocks + raid_io->num_blocks;
	op->first_stripe = op->begin_block / stripe_blocks;
	op->last_stripe = (op->end_block - 1) / stripe_blocks;
	op->stripe = op->first_stripe;

	op->read_bufs = calloc(data_chunks, sizeof(void *));
	op->chunk_bufs = calloc(data_chunks, sizeof(void *));
	op->sub_off_bytes = calloc(data_chunks, sizeof(uint32_t));
	op->sub_len_bytes = calloc(data_chunks, sizeof(uint32_t));
	op->zero_buf = spdk_dma_zmalloc(op->strip_bytes, 0x1000, NULL);
	if (op->read_bufs == NULL || op->chunk_bufs == NULL ||
	    op->sub_off_bytes == NULL || op->sub_len_bytes == NULL ||
	    op->zero_buf == NULL) {
		SPDK_ERRLOG("unmap: alloc op buffers failed\n");
		unmap_complete(op, SPDK_BDEV_IO_STATUS_NOMEM);
		return 0;
	}

	/* chunk_bufs 预填全零 strip：整 chunk 覆盖的 chunk 直接用 */
	for (i = 0; i < data_chunks; i++) {
		op->chunk_bufs[i] = op->zero_buf;
	}

	SPDK_DEBUGLOG(poweraid_raid_unmap,
		      "unmap submit: off=%"PRIu64" nblocks=%"PRIu64
		      " stripes=[%"PRIu64",%"PRIu64"] data_chunks=%u\n",
		      op->begin_block, raid_io->num_blocks, op->first_stripe,
		      op->last_stripe, data_chunks);

	unmap_next_stripe(op);
	return 0;
}
