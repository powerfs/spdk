/*   SPDX-License-Identifier: BSD-3-Clause
 *   Copyright (c) 2026 wuxi pantuo tech Inc. All rights reserved.
 *   PowerAID智能 RAID 存储管理系统 V1.0
 *   Author: jjh
 *
 *   PPL（Partial Parity Log）实现。
 *
 *   详见 poweraid_raid_common_ppl.h 与 raid5f-enhanced-design.md 第 3.1 / 3.7 节。
 *
 *   v2 紧凑打包策略（super.version=2，本实现默认）：
 *     - 线性日志，满则 backpressure（issue #14）：append 请求入队等待 commit 释放 record_idx。
 *     - record 区从 block 1 起按 64B 步进紧凑排列，容量 = (region_size - block_size) / 64。
 *     - append 批量化：组内 K 条 record 在共享 batch_buf 内拼装，
 *       1 次 write_blocks（block 对齐范围） + 1 次 flush_blocks（等价 FUA），
 *       无 per-entry write，从根本上消除 v1 的 UAF。
 *     - FUA = spdk_bdev_write_blocks + spdk_bdev_flush_blocks（bdev 无关）。
 *     - super 与 record 共享同一 PPL 区：block 0 = super，block 1..N 内 64B 紧凑排列 records。
 *     - record_idx / seq 在 gc_append 入口同步预占（slot_lock 保护，并发安全）。
 *     - 回卷：组内 record 范围跨越 max_records 时，拆 head/tail 两段 write + 1 次 region 级 flush。
 *     - v1 兼容：replay 扫描器仍可读 v1 盘（block_size 步进），干净盘自动升级到 v2。
 */

#include "spdk/stdinc.h"
#include "spdk/bdev_module.h"
#include "spdk/crc32.h"
#include "spdk/env.h"
#include "spdk/log.h"
#include "spdk/util.h"

#include "../bdev_raid.h"
#include "poweraid_raid_common_ppl.h"

SPDK_LOG_REGISTER_COMPONENT(raid5f_ppl);

/* ===== 内部上下文 ===== */

struct poweraid_raid_common_ppl_ctx {
	void				*bdev_desc;     /* struct spdk_bdev_desc* */
	struct spdk_io_channel		*ch;
	uint32_t			block_size;
	uint64_t			region_offset;  /* 字节，PPL 区在盘上的起始 */
	uint64_t			region_size;     /* 字节 */
	uint32_t			block_shift;     /* log2(block_size) */
	uint32_t			max_slots;       /* region 内 block 槽位数（含 super slot 0）。
							 * v2 后仅供 v1 replay 扫描上界使用（block_size 步进）。*/
	uint32_t			records_per_block;  /* v2：block_size / REC_SIZE，每 block 容纳 record 数*/
	uint32_t			max_records;        /* v2：record 区容量 = (region_size-block_size)/REC_SIZE */

	/* 内存 super 镜像（append/commit 时更新并写盘；load_replay 时从盘加载）*/
	struct poweraid_raid_common_ppl_super	super;

	/* v2 写指针：下一条 record 写入的 record_idx（0-based from block 1；0..max_records-1）。
	 * 同步预占：在 append 入口即递增（每 entry +1），避免并发 append 拿到相同位置。
	 * 满 max_records 且无 in-flight 时回卷到 0。*/
	uint32_t			tail_record_idx;

	/* in-flight（已 append 待 commit）记录链表，保证 commit 顺序 */
	TAILQ_HEAD(, poweraid_raid_common_ppl_inflight)	inflight;

	/* backpressure 等待队列：PPL 满时挂起 append 请求，commit 释放 slot 后唤醒。
	 * 解决 issue #14：高并发写时 PPL 满（-ENOSPC）降级无 PPL 保护的问题。*/
	TAILQ_HEAD(, poweraid_raid_common_ppl_waiter)	waiters;

	/* slot_lock：保护 tail_record_idx/next_seq/super 修改、inflight/waiters 链表操作。
	 * 修复多线程并发 append/commit 的 race（阶段 C1 顺带修复）。*/
	pthread_spinlock_t		slot_lock;
};

/* backpressure 等待者：PPL 满时暂存 append 参数，commit 唤醒后重发 append */
struct poweraid_raid_common_ppl_waiter {
	struct spdk_io_channel		*ch;
	uint64_t			stripe_id;
	uint64_t			chunk_bitmap;
	uint64_t			old_data_hash;
	uint64_t			new_data_hash;
	poweraid_raid_common_ppl_append_cb	cb;
	void				*cb_arg;
	TAILQ_ENTRY(poweraid_raid_common_ppl_waiter)	link;
};

/* ===== append 异步操作 ===== */
enum ppl_append_state {
	PPL_APPEND_WRITE = 0,
	PPL_APPEND_FLUSH,
	PPL_APPEND_DONE,
};

struct ppl_append_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	struct spdk_io_channel		*ch;   /* 调用方线程的 bdev channel（数据面）*/
	struct poweraid_raid_common_ppl_record rec;
	uint8_t				state;
	int				status;
	uint64_t			seq;
	uint32_t			slot;            /* 写入的 slot 下标 */
	uint64_t			slot_byte_off;    /* slot 在盘上的字节偏移 */
	void				*buf;             /* block_size DMA scratch */
	poweraid_raid_common_ppl_append_cb	cb;
	void				*cb_arg;
	struct spdk_bdev_io_wait_entry	wait_entry;
};

/* ===== commit 异步操作 ===== */
enum ppl_commit_state {
	PPL_COMMIT_WRITE = 0,
	PPL_COMMIT_FLUSH,
	PPL_COMMIT_DONE,
};

struct ppl_commit_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	struct spdk_io_channel		*ch;   /* 调用方线程的 bdev channel（数据面）*/
	uint8_t				state;
	int				status;
	uint64_t			commit_seq;
	void				*buf;             /* block_size DMA scratch（写 super）*/
	poweraid_raid_common_ppl_commit_cb	cb;
	void				*cb_arg;
	struct spdk_bdev_io_wait_entry	wait_entry;
};

/* ===== init 异步操作 ===== */
enum ppl_init_state {
	PPL_INIT_ZEROES = 0,  /* 清零整个 PPL region，防止旧 record 残留（阶段 C1 根因修复）*/
	PPL_INIT_WRITE,
	PPL_INIT_FLUSH,
	PPL_INIT_DONE,
};

struct ppl_init_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	uint8_t				state;
	int				status;
	void				*buf;             /* block_size DMA scratch（写 super）*/
	poweraid_raid_common_ppl_init_cb	cb;
	void				*cb_arg;
	struct spdk_bdev_io_wait_entry	wait_entry;
};

/* ===== load_replay 异步操作 ===== */
struct ppl_replay_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	poweraid_raid_common_ppl_replay_cb	cb;
	void				*cb_arg;
	void				*buf;             /* 当前 chunk 读缓冲 */
	uint32_t			buf_blocks;       /* buf 容纳的 block 数 */
	uint32_t			cur_slot;         /* 下一个待读 slot（block 索引，1..max_slots-1）*/
	uint32_t			end_slot;         /* 扫描终止 slot（max_slots）*/
	uint8_t				scan_version;     /* 1=v1 stride=block_size；2=v2 stride=64 */
	uint32_t			scan_stride;       /* 扫描步进字节（v1=block_size, v2=REC_SIZE）*/
	struct poweraid_raid_common_ppl_record *result;
	uint32_t			result_cap;
	uint32_t			result_cnt;
	int				status;
	struct spdk_bdev_io_wait_entry	wait_entry;
};

/* super 读专用 op（load_replay 第一阶段）*/
struct ppl_super_load_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	poweraid_raid_common_ppl_replay_cb	cb;
	void				*cb_arg;
	void				*buf;             /* block_size，读 super */
	struct spdk_bdev_io_wait_entry	wait_entry;
};

/* ===== 内部辅助 ===== */

static inline uint64_t
slot_to_byte_offset(struct poweraid_raid_common_ppl_ctx *ctx, uint32_t slot)
{
	return ctx->region_offset + (uint64_t)slot * ctx->block_size;
}

/* v2：record_idx → 字节偏移（record 区从 block 1 起按 64B 步进）。
 * 返回相对 region_offset 的偏移：block_size + idx*REC_SIZE。
 * v1 replay 扫描与 super 写盘仍用 slot_to_byte_offset。*/
static inline uint64_t
record_idx_to_byte_offset(struct poweraid_raid_common_ppl_ctx *ctx, uint32_t idx)
{
	return ctx->block_size + (uint64_t)idx * POWERAID_RAID_COMMON_PPL_REC_SIZE;
}

static inline uint64_t
byte_to_block_offset(struct poweraid_raid_common_ppl_ctx *ctx, uint64_t byte_off)
{
	return byte_off >> ctx->block_shift;
}

/* crc 覆盖 record 除 crc32c 字段外全部字节（两段：crc32c 前一段 + crc32c 后一段）*/
static uint32_t
ppl_rec_calc_crc(const struct poweraid_raid_common_ppl_record *rec)
{
	uint32_t crc;
	crc = spdk_crc32c_update(rec,
				 offsetof(struct poweraid_raid_common_ppl_record, crc32c), 0);
	crc = spdk_crc32c_update((const uint8_t *)rec +
				 offsetof(struct poweraid_raid_common_ppl_record, crc32c) +
				 sizeof(uint32_t),
				 sizeof(*rec) -
				 offsetof(struct poweraid_raid_common_ppl_record, crc32c) -
				 sizeof(uint32_t),
				 crc);
	return crc;
}

static inline void
ppl_rec_set_crc(struct poweraid_raid_common_ppl_record *rec)
{
	rec->crc32c = 0;
	rec->crc32c = ppl_rec_calc_crc(rec);
}

static inline bool
ppl_rec_check(const struct poweraid_raid_common_ppl_record *rec)
{
	if (rec->magic != POWERAID_RAID_COMMON_PPL_REC_MAGIC) {
		return false;
	}
	return ppl_rec_calc_crc(rec) == rec->crc32c;
}

static uint32_t
ppl_super_calc_crc(const struct poweraid_raid_common_ppl_super *s)
{
	uint32_t crc;
	crc = spdk_crc32c_update(s,
				 offsetof(struct poweraid_raid_common_ppl_super, crc32c), 0);
	crc = spdk_crc32c_update((const uint8_t *)s +
				offsetof(struct poweraid_raid_common_ppl_super, crc32c) +
				sizeof(uint32_t),
				sizeof(*s) -
				offsetof(struct poweraid_raid_common_ppl_super, crc32c) -
				sizeof(uint32_t),
				crc);
	return crc;
}

static inline void
ppl_super_set_crc(struct poweraid_raid_common_ppl_super *s)
{
	s->crc32c = 0;
	s->crc32c = ppl_super_calc_crc(s);
}

static inline bool
ppl_super_check(const struct poweraid_raid_common_ppl_super *s)
{
	if (s->magic != POWERAID_RAID_COMMON_PPL_SUPER_MAGIC) {
		return false;
	}
	return ppl_super_calc_crc(s) == s->crc32c;
}

static inline int
block_shift_of(uint32_t block_size)
{
	switch (block_size) {
	case 512:   return 9;
	case 1024:  return 10;
	case 2048:  return 11;
	case 4096:  return 12;
	case 8192:  return 13;
	default:    return -1;
	}
}

/* ===== 公共 API：alloc / free ===== */

struct poweraid_raid_common_ppl_ctx *
poweraid_raid_common_ppl_alloc(void *bdev_desc, struct spdk_io_channel *ch,
			  uint32_t block_size,
			  uint64_t region_offset, uint64_t region_size)
{
	struct poweraid_raid_common_ppl_ctx *ctx;
	int shift;

	if (bdev_desc == NULL || ch == NULL || block_size == 0 ||
	    region_size < (uint64_t)block_size * 2 || region_offset == 0) {
		SPDK_ERRLOG("ppl_alloc: invalid args (bs=%u rs=%"PRIu64" off=%"PRIu64")\n",
			    block_size, region_size, region_offset);
		return NULL;
	}
	shift = block_shift_of(block_size);
	if (shift < 0) {
		SPDK_ERRLOG("ppl_alloc: unsupported block_size %u\n", block_size);
		return NULL;
	}

	ctx = calloc(1, sizeof(*ctx));
	if (!ctx) {
		SPDK_ERRLOG("ppl_alloc: calloc ctx failed\n");
		return NULL;
	}
	ctx->bdev_desc = bdev_desc;
	ctx->ch = ch;
	ctx->block_size = block_size;
	ctx->block_shift = (uint32_t)shift;
	ctx->region_offset = region_offset;
	ctx->region_size = region_size;
	ctx->max_slots = region_size / block_size;  /* v1 replay 扫描上界 */
	/* v2 几何：record 紧凑打包，64B 步进。
	 * 要求 block_size >= REC_SIZE 且 block_size % REC_SIZE == 0（512/1024/.../4096 均满足）。*/
	SPDK_STATIC_ASSERT(POWERAID_RAID_COMMON_PPL_REC_SIZE <= 512, "rec too large");
	ctx->records_per_block = block_size / POWERAID_RAID_COMMON_PPL_REC_SIZE;
	ctx->max_records = (uint32_t)((region_size - block_size) / POWERAID_RAID_COMMON_PPL_REC_SIZE);
	ctx->tail_record_idx = 0;  /* v2 写指针（record 区从 block 1 起的下标）*/
	TAILQ_INIT(&ctx->inflight);
	TAILQ_INIT(&ctx->waiters);
	pthread_spin_init(&ctx->slot_lock, PTHREAD_PROCESS_PRIVATE);

	/* 内存 super 初始（写盘由 ppl_init 触发；加载由 ppl_load_replay 触发）*/
	memset(&ctx->super, 0, sizeof(ctx->super));
	ctx->super.magic = POWERAID_RAID_COMMON_PPL_SUPER_MAGIC;
	ctx->super.version = POWERAID_RAID_COMMON_PPL_SUPER_VERSION_2;  /* v2：紧凑打包 */
	ctx->super.head_seq = 1;
	ctx->super.tail_seq = 1;
	ctx->super.commit_seq = 0;
	ctx->super.next_seq = 1;
	ctx->super.num_records = 0;

	return ctx;
}

void
poweraid_raid_common_ppl_free(struct poweraid_raid_common_ppl_ctx *ctx)
{
	struct poweraid_raid_common_ppl_inflight *inf;
	struct poweraid_raid_common_ppl_waiter *w;

	if (ctx == NULL) {
		return;
	}
	while ((inf = TAILQ_FIRST(&ctx->inflight)) != NULL) {
		TAILQ_REMOVE(&ctx->inflight, inf, link);
		free(inf);
	}
	/* 唤醒所有等待者并报错（ctx 即将销毁，不能再 append）*/
	while ((w = TAILQ_FIRST(&ctx->waiters)) != NULL) {
		TAILQ_REMOVE(&ctx->waiters, w, link);
		w->cb(-ECANCELED, 0, w->cb_arg);
		free(w);
	}
	pthread_spin_destroy(&ctx->slot_lock);
	free(ctx);
}

/* ===== 通用 wait helper：资源可用时重新进入对应 loop 重试提交 ===== */
static void
ppl_arm_wait(struct spdk_bdev_io_wait_entry *w, void *bdev_desc,
	     struct spdk_io_channel *ch, spdk_bdev_io_wait_cb retry_fn, void *op)
{
	w->bdev = spdk_bdev_desc_get_bdev(bdev_desc);
	w->cb_fn = retry_fn;
	w->cb_arg = op;
	spdk_bdev_queue_io_wait(bdev_desc, ch, w);
}

/* ===== init：格式化 PPL 区（清零 region + 写 super + FUA）===== */

static void ppl_init_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);
static void ppl_init_loop(struct ppl_init_op *op);

/* 清零 record 区域完成回调。
 * 根因修复（阶段 C1）：ppl_init 之前只写 super（slot 0），不清零 record 区域，
 * 旧磁盘残留的 record 会被 recovery 误读为 uncommitted，执行 REWRITE_PARITY 破坏全新卷 parity。
 * 清零整个 PPL region 后再写 super，确保旧数据被彻底清除。*/
static void
ppl_init_zeroes_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_init_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		SPDK_ERRLOG("ppl_init: write_zeroes PPL region failed\n");
		op->status = -EIO;
		op->state = PPL_INIT_DONE;
		ppl_init_loop(op);
		return;
	}
	op->state++;
	ppl_init_loop(op);
}

static void
ppl_init_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_init_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->status = -EIO;
		op->state = PPL_INIT_DONE;
		ppl_init_loop(op);
		return;
	}
	op->state++;
	ppl_init_loop(op);
}

static void
ppl_init_loop(struct ppl_init_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	int rc;

	while (op->state < PPL_INIT_DONE) {
		switch (op->state) {
		case PPL_INIT_ZEROES:
			/* 清零整个 PPL region（slot 0..max_slots-1），防止旧磁盘 record 残留。
			 * 旧 record 的 magic+crc 仍然有效，recovery 会误读为 uncommitted record，
			 * 对全新卷执行 REWRITE_PARITY 破坏 parity。必须先清零再写 super。*/
			rc = spdk_bdev_write_zeroes_blocks(ctx->bdev_desc, ctx->ch,
							   byte_to_block_offset(ctx, ctx->region_offset),
							   ctx->max_slots, ppl_init_zeroes_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_init_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_INIT_DONE;
				continue;
			}
			return;  /* 等 cb */

		case PPL_INIT_WRITE:
			memcpy(op->buf, &ctx->super, sizeof(ctx->super));
			rc = spdk_bdev_write_blocks(ctx->bdev_desc, ctx->ch, op->buf,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_init_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_init_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_INIT_DONE;
				continue;
			}
			return;  /* 等 cb */

		case PPL_INIT_FLUSH:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, ctx->ch,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_init_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_init_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_INIT_DONE;
				continue;
			}
			return;  /* 等 cb */

		default:
			op->status = -EINVAL;
			op->state = PPL_INIT_DONE;
			break;
		}
	}

	/* DONE */
	if (op->status == 0) {
		SPDK_NOTICELOG("poweraid_raid_common_ppl: init ok (super @ slot 0)\n");
	}
	op->cb(op->status, op->cb_arg);
	spdk_free(op->buf);
	free(op);
}

void
poweraid_raid_common_ppl_init(struct poweraid_raid_common_ppl_ctx *ctx,
			 poweraid_raid_common_ppl_init_cb cb, void *cb_arg)
{
	struct ppl_init_op *op;

	if (ctx == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, cb_arg); }
		return;
	}

	op = calloc(1, sizeof(*op));
	if (!op) {
		cb(-ENOMEM, cb_arg);
		return;
	}
	op->ctx = ctx;
	op->cb = cb;
	op->cb_arg = cb_arg;
	op->status = 0;
	op->state = PPL_INIT_ZEROES;

	op->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (!op->buf) {
		free(op);
		cb(-ENOMEM, cb_arg);
		return;
	}
	memset(op->buf, 0, ctx->block_size);

	ppl_super_set_crc(&ctx->super);
	ppl_init_loop(op);
}

/* ===== append：写 record + FUA ===== */

static void ppl_append_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);
static void ppl_append_loop(struct ppl_append_op *op);

static void
ppl_append_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_append_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->status = -EIO;
		op->state = PPL_APPEND_DONE;
		ppl_append_loop(op);
		return;
	}
	op->state++;
	ppl_append_loop(op);
}

static void
ppl_append_loop(struct ppl_append_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	int rc;

	while (op->state < PPL_APPEND_DONE) {
		switch (op->state) {
		case PPL_APPEND_WRITE:
			rc = spdk_bdev_write_blocks(ctx->bdev_desc, op->ch, op->buf,
						    byte_to_block_offset(ctx, op->slot_byte_off),
						    1, ppl_append_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, op->ch,
					     (spdk_bdev_io_wait_cb)ppl_append_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_APPEND_DONE;
				continue;
			}
			return;  /* 等 cb */

		case PPL_APPEND_FLUSH:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, op->ch,
						    byte_to_block_offset(ctx, op->slot_byte_off),
						    1, ppl_append_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, op->ch,
					     (spdk_bdev_io_wait_cb)ppl_append_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_APPEND_DONE;
				continue;
			}
			return;  /* 等 cb */

		default:
			op->status = -EINVAL;
			op->state = PPL_APPEND_DONE;
			break;
		}
	}

	/* DONE */
	if (op->status == 0) {
		struct poweraid_raid_common_ppl_inflight *inf;
		/* tail_slot / next_seq 已在 append_record 入口同步预占，此处仅插 inflight */
		inf = calloc(1, sizeof(*inf));
		if (inf) {
			inf->seq = op->seq;
			inf->stripe_id = op->rec.stripe_id;
			pthread_spin_lock(&ctx->slot_lock);
			TAILQ_INSERT_TAIL(&ctx->inflight, inf, link);
			pthread_spin_unlock(&ctx->slot_lock);
		}
		op->cb(0, op->seq, op->cb_arg);
	} else {
		/* 写失败：slot/seq 已预占，留洞（replay 时 magic+crc 过滤），不影响正确性 */
		op->cb(op->status, 0, op->cb_arg);
	}
	spdk_free(op->buf);
	free(op);
}

void
poweraid_raid_common_ppl_append_record(struct poweraid_raid_common_ppl_ctx *ctx,
				  struct spdk_io_channel *ch,
				  uint64_t stripe_id, uint64_t chunk_bitmap,
				  uint64_t old_data_hash, uint64_t new_data_hash,
				  poweraid_raid_common_ppl_append_cb cb, void *cb_arg)
{
	struct ppl_append_op *op;
	struct poweraid_raid_common_ppl_waiter *w;
	uint64_t seq;
	uint32_t record_idx;

	if (ctx == NULL || ch == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, 0, cb_arg); }
		return;
	}

	/* v2 安全保留路径：仅在 gc_append 收到 -ENODEV 后由调用方回退调用（或旧调用方）。
	 * 为保持与 v2 紧凑打包盘上格式兼容，单条 record 占用一个完整 block：
	 * 将 record_idx 向上取整到 records_per_block 的倍数（block 对齐），按 records_per_block 推进。
	 * 该路径在 v2 gc 启用时不会触发（gc_append 不再 fallback 到此处）。*/
	pthread_spin_lock(&ctx->slot_lock);
	uint32_t rpb = ctx->records_per_block;
	uint32_t idx = ctx->tail_record_idx;
	if (rpb > 1 && (idx % rpb) != 0) {
		idx += rpb - (idx % rpb);  /* 向上取整到 block 对齐 */
	}
	if (idx >= ctx->max_records) {
		/* 环形回收：所有已 append 的 record 均已 commit（inflight 空）后，
		 * tail_record_idx 回卷到 0。seq 仍由 super.next_seq 单调分配，与位置解耦；
		 * 盘上未及覆盖的陈旧 record 在 replay 时按 seq <= commit_seq 过滤。*/
		if (!TAILQ_EMPTY(&ctx->inflight)) {
			/* backpressure：PPL 满且有 in-flight 未 commit。
			 * 不再降级写无 PPL 保护（issue #14），而是挂起请求，
			 * 等 commit 释放 slot 后由 ppl_wake_waiters 唤醒重发。*/
			w = calloc(1, sizeof(*w));
			if (!w) {
				pthread_spin_unlock(&ctx->slot_lock);
				cb(-ENOMEM, 0, cb_arg);
				return;
			}
			w->ch = ch;
			w->stripe_id = stripe_id;
			w->chunk_bitmap = chunk_bitmap;
			w->old_data_hash = old_data_hash;
			w->new_data_hash = new_data_hash;
			w->cb = cb;
			w->cb_arg = cb_arg;
			TAILQ_INSERT_TAIL(&ctx->waiters, w, link);
			pthread_spin_unlock(&ctx->slot_lock);
			SPDK_NOTICELOG("ppl_append: log full, backpressure queueing "
				       "(ctx=%p tail=%u max=%u) waiters++\n",
				       ctx, ctx->tail_record_idx, ctx->max_records);
			return;
		}
		SPDK_NOTICELOG("poweraid_raid_common_ppl: ring recycle (next_seq=%"PRIu64")\n",
			       ctx->super.next_seq);
		idx = 0;
		ctx->tail_record_idx = 0;
	}

	/* 同步预占 record_idx + seq：避免并发 append 在异步写完成前拿到相同位置。
	 * 此处递增后即使写失败也只留洞，不影响正确性（replay magic+crc 过滤）。*/
	seq = ctx->super.next_seq;
	record_idx = idx;
	ctx->tail_record_idx = idx + rpb;  /* 跳过整 block（v2 安全路径：1 record / block）*/
	ctx->super.next_seq = seq + 1;
	ctx->super.tail_seq = seq + 1;
	ctx->super.num_records++;
	pthread_spin_unlock(&ctx->slot_lock);

	op = calloc(1, sizeof(*op));
	if (!op) {
		cb(-ENOMEM, 0, cb_arg);
		return;
	}
	op->ctx = ctx;
	op->ch = ch;
	op->cb = cb;
	op->cb_arg = cb_arg;
	op->seq = seq;
	op->slot = record_idx;  /* 复用字段存 record_idx */
	/* op->slot_byte_off 存绝对字节偏移（region_offset + record_byte_off），
	 * block 对齐，供 byte_to_block_offset 直接得到盘上 block 号。*/
	op->slot_byte_off = ctx->region_offset + record_idx_to_byte_offset(ctx, record_idx);
	op->state = PPL_APPEND_WRITE;
	op->status = 0;

	memset(&op->rec, 0, sizeof(op->rec));
	op->rec.magic = POWERAID_RAID_COMMON_PPL_REC_MAGIC;
	op->rec.flags = POWERAID_RAID_COMMON_PPL_REC_F_VALID;
	op->rec.seq = seq;
	op->rec.stripe_id = stripe_id;
	op->rec.chunk_bitmap = chunk_bitmap;
	op->rec.old_data_hash = old_data_hash;
	op->rec.new_data_hash = new_data_hash;
	op->rec.ts = (uint64_t)time(NULL);
	ppl_rec_set_crc(&op->rec);

	op->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (!op->buf) {
		free(op);
		cb(-ENOMEM, 0, cb_arg);
		return;
	}
	memset(op->buf, 0, ctx->block_size);
	memcpy(op->buf, &op->rec, sizeof(op->rec));

	ppl_append_loop(op);
}

/* ===== commit：更新 super.commit_seq + FUA ===== */

static void ppl_commit_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);
static void ppl_commit_loop(struct ppl_commit_op *op);

/*
 * backpressure 唤醒：commit 释放 in-flight record_idx 后，检查等待队列。
 * 若有空闲位（tail_record_idx < max_records）或可回卷（inflight 空 → tail_record_idx=0），
 * 逐个唤醒等待者重发 append。append_record 同步预占 record_idx，确保不会过度唤醒。
 */
static void
ppl_wake_waiters(struct poweraid_raid_common_ppl_ctx *ctx)
{
	struct poweraid_raid_common_ppl_waiter *w;

	while (1) {
		pthread_spin_lock(&ctx->slot_lock);
		w = TAILQ_FIRST(&ctx->waiters);
		if (w == NULL) {
			pthread_spin_unlock(&ctx->slot_lock);
			break;
		}
		if (ctx->tail_record_idx >= ctx->max_records) {
			if (TAILQ_EMPTY(&ctx->inflight)) {
				SPDK_NOTICELOG("ppl_wake: ring recycle (next_seq=%"PRIu64")\n",
					       ctx->super.next_seq);
				ctx->tail_record_idx = 0;
			} else {
				pthread_spin_unlock(&ctx->slot_lock);
				break;  /* 仍然满，等待下次 commit */
			}
		}
		TAILQ_REMOVE(&ctx->waiters, w, link);
		pthread_spin_unlock(&ctx->slot_lock);

		SPDK_DEBUGLOG(raid5f_ppl, "ppl_wake: re-issue append stripe=%"PRIu64
			      " bitmap=0x%"PRIx64"\n", w->stripe_id, w->chunk_bitmap);
		/* 重发 append：同步预占 record_idx（内部加 slot_lock），若再次满则重新入队 */
		poweraid_raid_common_ppl_append_record(ctx, w->ch,
						       w->stripe_id, w->chunk_bitmap,
						       w->old_data_hash, w->new_data_hash,
						       w->cb, w->cb_arg);
		free(w);
	}
}

static void
ppl_commit_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_commit_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->status = -EIO;
		op->state = PPL_COMMIT_DONE;
	}
	op->state++;
	ppl_commit_loop(op);
}

static void
ppl_commit_loop(struct ppl_commit_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	int rc;

	while (op->state < PPL_COMMIT_DONE) {
		switch (op->state) {
		case PPL_COMMIT_WRITE:
			memcpy(op->buf, &ctx->super, sizeof(ctx->super));
			rc = spdk_bdev_write_blocks(ctx->bdev_desc, op->ch, op->buf,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_commit_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, op->ch,
					     (spdk_bdev_io_wait_cb)ppl_commit_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_COMMIT_DONE;
				continue;
			}
			return;

		case PPL_COMMIT_FLUSH:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, op->ch,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_commit_io_cb, op);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, op->ch,
					     (spdk_bdev_io_wait_cb)ppl_commit_loop, op);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = PPL_COMMIT_DONE;
				continue;
			}
			return;

		default:
			op->status = -EINVAL;
			op->state = PPL_COMMIT_DONE;
			break;
		}
	}

	/* DONE */
	if (op->status == 0) {
		struct poweraid_raid_common_ppl_inflight *inf, *tmp;
		uint32_t removed = 0;
		pthread_spin_lock(&ctx->slot_lock);
		TAILQ_FOREACH_SAFE(inf, &ctx->inflight, link, tmp) {
			if (inf->seq <= op->commit_seq) {
				TAILQ_REMOVE(&ctx->inflight, inf, link);
				free(inf);
				removed++;
			}
		}
		/* 更新 num_records / head_seq 以反映已 commit 的回收量 */
		if (removed > 0) {
			ctx->super.num_records = (ctx->super.num_records > removed)
				? (ctx->super.num_records - removed) : 0;
			ctx->super.head_seq = op->commit_seq + 1;
		}
		pthread_spin_unlock(&ctx->slot_lock);
		/* backpressure 唤醒：释放 slot 后通知等待者 */
		ppl_wake_waiters(ctx);
	}
	op->cb(op->status, op->cb_arg);
	spdk_free(op->buf);
	free(op);
}

void
poweraid_raid_common_ppl_commit(struct poweraid_raid_common_ppl_ctx *ctx,
			  struct spdk_io_channel *ch, uint64_t seq,
			  poweraid_raid_common_ppl_commit_cb cb, void *cb_arg)
{
	struct ppl_commit_op *op;

	if (ctx == NULL || ch == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, cb_arg); }
		return;
	}
	if (seq < ctx->super.commit_seq) {
		SPDK_WARNLOG("ppl_commit: seq=%"PRIu64" < commit_seq=%"PRIu64" (skip)\n",
			     seq, ctx->super.commit_seq);
		cb(0, cb_arg);
		return;
	}

	pthread_spin_lock(&ctx->slot_lock);
	ctx->super.commit_seq = seq;
	ppl_super_set_crc(&ctx->super);
	pthread_spin_unlock(&ctx->slot_lock);

	op = calloc(1, sizeof(*op));
	if (!op) {
		cb(-ENOMEM, cb_arg);
		return;
	}
	op->ctx = ctx;
	op->ch = ch;
	op->cb = cb;
	op->cb_arg = cb_arg;
	op->commit_seq = seq;
	op->state = PPL_COMMIT_WRITE;
	op->status = 0;

	op->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (!op->buf) {
		free(op);
		cb(-ENOMEM, cb_arg);
		return;
	}
	memset(op->buf, 0, ctx->block_size);

	ppl_commit_loop(op);
}

/* ===== load_replay：先读 super，再分 chunk 扫 records ===== */

static void ppl_replay_read_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg);
static void ppl_replay_loop(struct ppl_replay_op *op);
static void ppl_replay_upgrade_v2(struct ppl_replay_op *op);

static int
ppl_replay_insert(struct ppl_replay_op *op, const struct poweraid_raid_common_ppl_record *rec)
{
	struct poweraid_raid_common_ppl_record *arr;
	uint32_t i, j;

	if (op->result_cnt >= op->result_cap) {
		uint32_t new_cap = op->result_cap ? op->result_cap * 2 : 64;
		arr = realloc(op->result, new_cap * sizeof(*arr));
		if (!arr) {
			return -ENOMEM;
		}
		op->result = arr;
		op->result_cap = new_cap;
	}

	for (i = 0; i < op->result_cnt; i++) {
		if (op->result[i].seq > rec->seq) {
			break;
		}
	}
	for (j = op->result_cnt; j > i; j--) {
		op->result[j] = op->result[j - 1];
	}
	op->result[i] = *rec;
	op->result_cnt++;
	return 0;
}

static void
ppl_replay_scan_chunk(struct ppl_replay_op *op, uint32_t slots_in_buf)
{
	uint8_t *p = op->buf;
	uint8_t *end = (uint8_t *)op->buf + (uint64_t)slots_in_buf * op->ctx->block_size;
	uint32_t stride = op->scan_stride;

	/* v1：stride=block_size，每 block 首条 record 视为有效（v1 1-record-per-block）。
	 * v2：stride=REC_SIZE(64)，紧凑扫描 block 内每 64B 一条 record。*/
	while (p + sizeof(struct poweraid_raid_common_ppl_record) <= end) {
		const struct poweraid_raid_common_ppl_record *rec =
			(const struct poweraid_raid_common_ppl_record *)p;
		if (rec->magic == POWERAID_RAID_COMMON_PPL_REC_MAGIC &&
		    ppl_rec_check(rec)) {
			if (rec->seq > op->ctx->super.commit_seq) {
				if (ppl_replay_insert(op, rec) != 0) {
					op->status = -ENOMEM;
					return;
				}
			}
		}
		p += stride;
	}
}

static void
ppl_replay_read_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_replay_op *op = cb_arg;
	uint32_t remaining, slots_in_buf;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->status = -EIO;
		op->cur_slot = op->end_slot;
		ppl_replay_loop(op);
		return;
	}

	remaining = op->end_slot - op->cur_slot;
	slots_in_buf = (remaining < op->buf_blocks) ? remaining : op->buf_blocks;
	ppl_replay_scan_chunk(op, slots_in_buf);
	op->cur_slot += slots_in_buf;

	ppl_replay_loop(op);
}

static void
ppl_replay_loop(struct ppl_replay_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	uint32_t remaining, slots_this;
	uint64_t byte_off;
	int rc;

	if (op->status != 0 || op->cur_slot >= op->end_slot) {
		if (op->status == 0 && op->result_cnt > 0) {
			SPDK_NOTICELOG("poweraid_raid_common_ppl: replay found %u uncommitted records\n",
				       op->result_cnt);
			op->cb(0, op->result, op->result_cnt, op->cb_arg);
			spdk_free(op->buf);
			free(op);
		} else if (op->status == 0) {
			/* clean replay。若盘上为 v1（block-per-record），自动升级到 v2 紧凑打包。
			 * v1 干净盘 = 无未 commit record，可安全清零 record 区 + 写 v2 super。
			 * v1 脏盘（有未 commit record）：保持 v1，由上层应用 record 后下次干净启动升级。*/
			if (op->scan_version == POWERAID_RAID_COMMON_PPL_SUPER_VERSION_1) {
				SPDK_NOTICELOG("poweraid_raid_common_ppl: clean v1 → upgrade v2\n");
				ppl_replay_upgrade_v2(op);
				return;
			}
			SPDK_NOTICELOG("poweraid_raid_common_ppl: replay clean (no uncommitted)\n");
			op->cb(0, NULL, 0, op->cb_arg);
			spdk_free(op->buf);
			free(op);
		} else {
			SPDK_ERRLOG("poweraid_raid_common_ppl: replay failed (%d)\n", op->status);
			free(op->result);
			op->cb(op->status, NULL, 0, op->cb_arg);
			spdk_free(op->buf);
			free(op);
		}
		return;
	}

	remaining = op->end_slot - op->cur_slot;
	slots_this = (remaining < op->buf_blocks) ? remaining : op->buf_blocks;
	byte_off = slot_to_byte_offset(ctx, op->cur_slot);

	rc = spdk_bdev_read_blocks(ctx->bdev_desc, ctx->ch, op->buf,
				   byte_to_block_offset(ctx, byte_off),
				   slots_this, ppl_replay_read_cb, op);
	if (rc == -ENOMEM) {
		ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, ctx->ch,
			     (spdk_bdev_io_wait_cb)ppl_replay_loop, op);
		return;
	} else if (rc != 0) {
		op->status = rc;
		op->cur_slot = op->end_slot;
		ppl_replay_loop(op);
		return;
	}
	/* 等 cb */
}

/* v1→v2 升级：replay 扫描完成、结果干净（无未 commit record）且盘上为 v1 时调用。
 * 流程：清零 record 区（block 1..max_slots-1）+ flush → 写 v2 super + flush → cb(status)。
 * 复用 ppl_upgrade_op 的 ctx/cb/cb_arg；额外申请 block_size DMA 缓冲用于 super 写。
 * 由公共 API poweraid_raid_common_ppl_upgrade_v2 统一入口；cb 类型为 upgrade_cb
 * （status, cb_arg），调用方根据 status 决定是否放行数据面。*/
struct ppl_upgrade_op {
	struct poweraid_raid_common_ppl_ctx	*ctx;
	poweraid_raid_common_ppl_upgrade_cb	cb;
	void				*cb_arg;
	void				*buf;   /* block_size，写 super 用 */
	uint8_t				state;  /* 0=zeroes, 1=flush1, 2=super_write, 3=flush2, 4=done */
	int				status;
	struct spdk_bdev_io_wait_entry	wait_entry;
};

enum {
	PPL_UPGRADE_ZEROES = 0,
	PPL_UPGRADE_FLUSH1,
	PPL_UPGRADE_SUPER_WRITE,
	PPL_UPGRADE_FLUSH2,
	PPL_UPGRADE_DONE,
};

static void ppl_upgrade_loop(struct ppl_upgrade_op *uop);

static void
ppl_upgrade_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_upgrade_op *uop = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		uop->status = -EIO;
		uop->state = PPL_UPGRADE_DONE;
	} else {
		uop->state++;
	}
	/* 推进状态机：成功 → 下一阶段；失败 → 跳到 DONE，由 loop 终结 */
	ppl_upgrade_loop(uop);
}

static void
ppl_upgrade_loop(struct ppl_upgrade_op *uop)
{
	struct poweraid_raid_common_ppl_ctx *ctx = uop->ctx;
	int rc;

	while (uop->state < PPL_UPGRADE_DONE) {
		switch (uop->state) {
		case PPL_UPGRADE_ZEROES:
			/* 清零 record 区（block 1..max_slots-1），消除旧 v1 record。*/
			rc = spdk_bdev_write_zeroes_blocks(ctx->bdev_desc, ctx->ch,
							   byte_to_block_offset(ctx, ctx->region_offset) + 1,
							   ctx->max_slots - 1,
							   ppl_upgrade_io_cb, uop);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&uop->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_upgrade_loop, uop);
				return;
			} else if (rc != 0) {
				uop->status = rc;
				uop->state = PPL_UPGRADE_DONE;
				continue;
			}
			return;  /* 等 cb */

		case PPL_UPGRADE_FLUSH1:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, ctx->ch,
						    byte_to_block_offset(ctx, ctx->region_offset) + 1,
						    ctx->max_slots - 1,
						    ppl_upgrade_io_cb, uop);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&uop->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_upgrade_loop, uop);
				return;
			} else if (rc != 0) {
				uop->status = rc;
				uop->state = PPL_UPGRADE_DONE;
				continue;
			}
			return;

		case PPL_UPGRADE_SUPER_WRITE:
			/* 升级 super.version=2，重新计算 crc，写 block 0。*/
			ctx->super.version = POWERAID_RAID_COMMON_PPL_SUPER_VERSION_2;
			/* 清空 seq 计数到 fresh 状态：升级意味着日志已干净，
			 * 重置 head/tail/commit/next/num_records 到初始值。*/
			ctx->super.head_seq = 1;
			ctx->super.tail_seq = 1;
			ctx->super.commit_seq = 0;
			ctx->super.next_seq = 1;
			ctx->super.num_records = 0;
			ppl_super_set_crc(&ctx->super);
			memcpy(uop->buf, &ctx->super, sizeof(ctx->super));
			rc = spdk_bdev_write_blocks(ctx->bdev_desc, ctx->ch, uop->buf,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_upgrade_io_cb, uop);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&uop->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_upgrade_loop, uop);
				return;
			} else if (rc != 0) {
				uop->status = rc;
				uop->state = PPL_UPGRADE_DONE;
				continue;
			}
			return;

		case PPL_UPGRADE_FLUSH2:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, ctx->ch,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_upgrade_io_cb, uop);
			if (rc == -ENOMEM) {
				ppl_arm_wait(&uop->wait_entry, ctx->bdev_desc, ctx->ch,
					     (spdk_bdev_io_wait_cb)ppl_upgrade_loop, uop);
				return;
			} else if (rc != 0) {
				uop->status = rc;
				uop->state = PPL_UPGRADE_DONE;
				continue;
			}
			return;

		default:
			uop->status = -EINVAL;
			uop->state = PPL_UPGRADE_DONE;
			break;
		}
	}

	/* DONE：传递真实 status 给调用方，由调用方决定后续（开门/不开门）。
	 * 失败时回退内存 super.version，保持与盘上 v1 一致，下次启动重试升级。*/
	if (uop->status != 0) {
		SPDK_ERRLOG("ppl_upgrade: v1→v2 failed (%d)\n", uop->status);
		ctx->super.version = POWERAID_RAID_COMMON_PPL_SUPER_VERSION_1;
	} else {
		SPDK_NOTICELOG("ppl_upgrade: v1→v2 ok\n");
	}
	uop->cb(uop->status, uop->cb_arg);
	spdk_free(uop->buf);
	free(uop);
}

/* 公共 API：v1→v2 原地升级。幂等（version!=1 直接 cb(0)）。
 * 详见 ppl.h 头注释。分配 ppl_upgrade_op + block_size DMA buf，启动 ppl_upgrade_loop。*/
void
poweraid_raid_common_ppl_upgrade_v2(struct poweraid_raid_common_ppl_ctx *ctx,
		    poweraid_raid_common_ppl_upgrade_cb cb, void *cb_arg)
{
	struct ppl_upgrade_op *uop;

	if (ctx == NULL || cb == NULL) {
		if (cb != NULL) {
			cb(-EINVAL, cb_arg);
		}
		return;
	}

	/* 幂等：已是 v2（含 fresh 内存默认值）直接成功回调，不执行盘上操作。
	 * 脏 v1 recovery 路径遍历所有 base_bdevs 逐个 upgrade 时，未被 recovery
	 * 扫描的盘 ppl_ctx->super 仍为 ppl_alloc 的内存默认 v2，此处直接 cb(0) 跳过。*/
	if (ctx->super.version != POWERAID_RAID_COMMON_PPL_SUPER_VERSION_1) {
		cb(0, cb_arg);
		return;
	}

	uop = calloc(1, sizeof(*uop));
	if (uop == NULL) {
		SPDK_ERRLOG("ppl_upgrade: op alloc failed\n");
		cb(-ENOMEM, cb_arg);
		return;
	}
	uop->ctx = ctx;
	uop->cb = cb;
	uop->cb_arg = cb_arg;
	uop->state = PPL_UPGRADE_ZEROES;
	uop->status = 0;

	uop->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (uop->buf == NULL) {
		SPDK_ERRLOG("ppl_upgrade: buf alloc failed\n");
		free(uop);
		cb(-ENOMEM, cb_arg);
		return;
	}
	memset(uop->buf, 0, ctx->block_size);

	ppl_upgrade_loop(uop);
}

/* clean v1 replay 路径专用 wrapper：调公共 upgrade API，无论成败都以空 replay
 * 结果回调（不阻塞 recovery；失败时盘上仍 v1，下次启动重试升级）。
 * 设计权衡：clean v1 升级失败概率极低（write_zeroes+flush），且 replay 层无法
 * 回退到"脏盘处理"；保持原有"失败仍开门"语义以与历史行为一致。脏 v1 路径的
 * 失败由 parity_fixup_finish 单独处理（不清 RESTORING，数据面不开门）。*/
struct ppl_replay_upgrade_wrapper {
	poweraid_raid_common_ppl_replay_cb	cb;
	void					*cb_arg;
};

static void
ppl_replay_upgrade_wrapper_cb(int status, void *arg)
{
	struct ppl_replay_upgrade_wrapper *w = arg;

	(void)status;  /* clean v1 路径：成败均以空结果回调 */
	w->cb(0, NULL, 0, w->cb_arg);
	free(w);
}

static void
ppl_replay_upgrade_v2(struct ppl_replay_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	struct ppl_replay_upgrade_wrapper *w;

	w = calloc(1, sizeof(*w));
	if (w == NULL) {
		SPDK_ERRLOG("ppl_replay: upgrade wrapper alloc failed\n");
		op->cb(0, NULL, 0, op->cb_arg);
		spdk_free(op->buf);
		free(op);
		return;
	}
	w->cb = op->cb;
	w->cb_arg = op->cb_arg;

	/* 释放 replay_op（cb/cb_arg 已转交 wrapper）*/
	spdk_free(op->buf);
	free(op);

	poweraid_raid_common_ppl_upgrade_v2(ctx, ppl_replay_upgrade_wrapper_cb, w);
}

static void
ppl_super_load_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct ppl_super_load_op *sop = cb_arg;
	struct poweraid_raid_common_ppl_ctx *ctx = sop->ctx;
	const struct poweraid_raid_common_ppl_super *s;
	struct ppl_replay_op *op;
	uint32_t chunk_blocks;
	uint64_t byte_off;
	int rc;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		SPDK_ERRLOG("ppl_replay: read super failed\n");
		sop->cb(-EIO, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}

	s = (const struct poweraid_raid_common_ppl_super *)sop->buf;
	if (s->magic != POWERAID_RAID_COMMON_PPL_SUPER_MAGIC || !ppl_super_check(s)) {
		SPDK_NOTICELOG("ppl_replay: no valid super (fresh disk?) → clean\n");
		sop->cb(0, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}

	memcpy(&ctx->super, s, sizeof(ctx->super));
	SPDK_NOTICELOG("ppl_replay: super loaded version=%u commit_seq=%"PRIu64" next_seq=%"PRIu64
		       " tail_seq=%"PRIu64" num_records=%u\n",
		       ctx->super.version, ctx->super.commit_seq, ctx->super.next_seq,
		       ctx->super.tail_seq, ctx->super.num_records);

	/* 版本分发：v1 = block_size 步进扫描（旧盘兼容）；v2 = 64B 步进紧凑扫描。
	 * cur_slot/end_slot 在两版下均为 block 索引（1..max_slots-1），仅 scan_stride 不同。*/
	if (ctx->super.version != POWERAID_RAID_COMMON_PPL_SUPER_VERSION_1 &&
	    ctx->super.version != POWERAID_RAID_COMMON_PPL_SUPER_VERSION_2) {
		SPDK_ERRLOG("ppl_replay: unknown super version %u\n", ctx->super.version);
		sop->cb(-EINVAL, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}

	op = calloc(1, sizeof(*op));
	if (!op) {
		sop->cb(-ENOMEM, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}
	op->ctx = ctx;
	op->cb = sop->cb;
	op->cb_arg = sop->cb_arg;
	op->status = 0;
	op->cur_slot = 1;
	/* 线性日志全扫至 max_slots，靠 magic+crc 过滤空槽。
	 * tail_record_idx 在内存中未持久化（仅 super 里隐含 next_seq）；
	 * 全扫 + magic 过滤即可正确识别有效 record。*/
	op->end_slot = ctx->max_slots;
	op->scan_version = (uint8_t)ctx->super.version;
	op->scan_stride = (ctx->super.version == POWERAID_RAID_COMMON_PPL_SUPER_VERSION_1)
			  ? ctx->block_size : POWERAID_RAID_COMMON_PPL_REC_SIZE;

	chunk_blocks = (uint32_t)((1ULL << 20) / ctx->block_size);
	if (chunk_blocks == 0) {
		chunk_blocks = 1;
	}
	op->buf_blocks = chunk_blocks;
	op->buf = spdk_dma_malloc((uint64_t)chunk_blocks * ctx->block_size, 0x1000, NULL);
	if (!op->buf) {
		free(op);
		sop->cb(-ENOMEM, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}

	byte_off = slot_to_byte_offset(ctx, op->cur_slot);
	rc = spdk_bdev_read_blocks(ctx->bdev_desc, ctx->ch, op->buf,
				   byte_to_block_offset(ctx, byte_off),
				   chunk_blocks, ppl_replay_read_cb, op);
	if (rc == -ENOMEM) {
		ppl_arm_wait(&op->wait_entry, ctx->bdev_desc, ctx->ch,
			     (spdk_bdev_io_wait_cb)ppl_replay_loop, op);
		/* sop 仍持有 cb 兜底，但 IO 已挂载到 op 的 wait；释放 sop 的 buf 并保留 sop
		 * 直到 replay 完成（cb 由 ppl_replay_loop 调用）。为避免泄漏，把 sop 的
		 * buf 释放并将 cb 转交给 op（op 已拷贝 sop->cb/cb_arg），可安全释放 sop。*/
		spdk_free(sop->buf);
		free(sop);
		return;
	} else if (rc != 0) {
		spdk_free(op->buf);
		free(op);
		sop->cb(rc, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
		return;
	}
	/* 提交成功，释放 super 读 op（replay op 已接管 cb/cb_arg/buf）*/
	spdk_free(sop->buf);
	free(sop);
	/* 等 record chunk 读 cb */
}

static void ppl_super_load_submit(void *arg);

static void
ppl_super_load_submit(void *arg)
{
	struct ppl_super_load_op *sop = arg;
	struct poweraid_raid_common_ppl_ctx *ctx = sop->ctx;
	int rc;

	rc = spdk_bdev_read_blocks(ctx->bdev_desc, ctx->ch, sop->buf,
				   byte_to_block_offset(ctx, ctx->region_offset),
				   1, ppl_super_load_cb, sop);
	if (rc == -ENOMEM) {
		ppl_arm_wait(&sop->wait_entry, ctx->bdev_desc, ctx->ch,
			     (spdk_bdev_io_wait_cb)ppl_super_load_submit, sop);
	} else if (rc != 0) {
		sop->cb(rc, NULL, 0, sop->cb_arg);
		spdk_free(sop->buf);
		free(sop);
	}
}

void
poweraid_raid_common_ppl_load_replay(struct poweraid_raid_common_ppl_ctx *ctx,
				poweraid_raid_common_ppl_replay_cb cb, void *cb_arg)
{
	struct ppl_super_load_op *sop;

	if (ctx == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, NULL, 0, cb_arg); }
		return;
	}

	sop = calloc(1, sizeof(*sop));
	if (!sop) {
		cb(-ENOMEM, NULL, 0, cb_arg);
		return;
	}
	sop->ctx = ctx;
	sop->cb = cb;
	sop->cb_arg = cb_arg;

	sop->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (!sop->buf) {
		free(sop);
		cb(-ENOMEM, NULL, 0, cb_arg);
		return;
	}
	memset(sop->buf, 0, ctx->block_size);

	ppl_super_load_submit(sop);
}

void
poweraid_raid_common_ppl_free_replay_result(struct poweraid_raid_common_ppl_record *records)
{
	free(records);
}

uint64_t
poweraid_raid_common_ppl_data_hash(const void *buf, size_t len)
{
	uint32_t lo, hi;
	/* 两段 crc32c，不同 seed，拼成 64-bit hash */
	lo = spdk_crc32c_update(buf, len, 0);
	hi = spdk_crc32c_update(buf, len, ~0u);
	return ((uint64_t)hi << 32) | (uint64_t)lo;
}

void
poweraid_raid_common_ppl_hash_init(struct poweraid_raid_common_ppl_hash_ctx *c)
{
	c->lo = 0;
	c->hi = ~0u;
}

void
poweraid_raid_common_ppl_hash_update(struct poweraid_raid_common_ppl_hash_ctx *c,
				const void *buf, size_t len)
{
	c->lo = spdk_crc32c_update(buf, len, c->lo);
	c->hi = spdk_crc32c_update(buf, len, c->hi);
}

uint64_t
poweraid_raid_common_ppl_hash_final(struct poweraid_raid_common_ppl_hash_ctx *c)
{
	return ((uint64_t)c->hi << 32) | (uint64_t)c->lo;
}

/* ===== Group Commit 实现（阶段 C1）=====
 *
 * 三处屏障批合并，per-thread gc_ctx 无锁 + 共享 ppl_ctx slot_lock。
 * 详见 poweraid_raid_common_ppl.h 注释。
 */

/* 命名 TAILQ head 类型：TAILQ_LAST 需要具名 head type，匿名 TAILQ_HEAD 不行。
 * gc_append_flush_op / gc_data_flush_op / gc_commit_op 中的 group 字段布局一致，
 * 均为 TAILQ_HEAD(, poweraid_raid_common_ppl_gc_entry)，可安全强转。*/
TAILQ_HEAD(gc_entry_list, poweraid_raid_common_ppl_gc_entry);

/* 前向声明 */
static int ppl_gc_poller(void *arg);
static void ppl_gc_append_flush_retry(void *arg);
static void ppl_gc_data_flush_check_trigger(struct poweraid_raid_common_ppl_gc *gc);
static void ppl_gc_commit_check_trigger(struct poweraid_raid_common_ppl_gc *gc,
					struct poweraid_raid_common_ppl_ctx *ctx);
static void ppl_gc_append_check_trigger(struct poweraid_raid_common_ppl_gc *gc, bool force);
static void ppl_gc_append_resume_waiting(struct poweraid_raid_common_ppl_gc *gc);

/* 前向声明结构体，避免原型参数列表中的隐式作用域导致类型不匹配 */
struct gc_append_flush_op;
static void ppl_gc_append_batch_step(struct gc_append_flush_op *op);

/* ===== append group ===== */

/* v2：批量写 + flush op。无 per-entry write，从根本消除 v1 的 UAF。
 * 状态机：write1 → (write2 if wrap) → flush → flush_cb 终结。
 * batch_buf / batch_buf2 在 flush_cb 释放。*/
struct gc_append_flush_op {
	struct poweraid_raid_common_ppl_gc		*gc;
	struct spdk_io_channel				*ch;
	TAILQ_HEAD(, poweraid_raid_common_ppl_gc_entry)	group;
	uint32_t					count;
	uint64_t					flush_off;
	uint64_t					flush_len;
	void						*batch_buf;   /* write1 DMA 缓冲（无 wrap 时为唯一缓冲）*/
	void						*batch_buf2;  /* write2 DMA 缓冲（仅 wrap 时非 NULL）*/
	uint64_t					write_off;     /* write1 绝对字节偏移（block 对齐）*/
	uint32_t					write_blocks;  /* write1 block 数 */
	uint64_t					write2_off;    /* write2 绝对字节偏移（仅 wrap）*/
	uint32_t					write2_blocks; /* write2 block 数（0=无 wrap）*/
	uint8_t						write_state;   /* 0=write1, 1=write2(if wrap), 2=flush, 3=done */
	bool						write_failed;  /* 任一 write 失败标记 */
	struct spdk_bdev_io_wait_entry			wait_entry;
};

static void
ppl_gc_append_batch_write_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct gc_append_flush_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->write_failed = true;
		SPDK_ERRLOG("gc_append: batch write failed (state=%u)\n", op->write_state);
	}
	op->write_state++;
	ppl_gc_append_batch_step(op);
}

static void
ppl_gc_append_flush_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct gc_append_flush_op *op = cb_arg;
	struct poweraid_raid_common_ppl_gc *gc = op->gc;
	struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;
	struct poweraid_raid_common_ppl_inflight *inf;

	/* 提交即失败的路径（ENOMEM 重试耗尽/EINVAL）会以 bdev_io==NULL 直接调本回调 */
	if (bdev_io != NULL) {
		spdk_bdev_free_io(bdev_io);
	}

	if (!success) {
		SPDK_ERRLOG("gc_append: range flush failed (count=%u)\n", op->count);
	}
	if (op->write_failed) {
		SPDK_ERRLOG("gc_append: batch write failed (count=%u)\n", op->count);
		/* 将批量写失败传播到每个 entry，由下方 per-entry 判定统一 fail */
		TAILQ_FOREACH(entry, &op->group, link) {
			entry->append_write_failed = true;
		}
	}

	/* v2：释放批量写缓冲（不再有 per-entry append_buf）*/
	spdk_free(op->batch_buf);
	spdk_free(op->batch_buf2);
	op->batch_buf = NULL;
	op->batch_buf2 = NULL;

	TAILQ_FOREACH_SAFE(entry, &op->group, link, tmp) {
		if (success && !entry->append_write_failed) {
			/* 成功：插入 inflight（slot_lock 保护），回调，entry 保留供后续 data_flush/commit */
			inf = calloc(1, sizeof(*inf));
			if (inf) {
				inf->seq = entry->seq;
				inf->stripe_id = entry->stripe_id;
				pthread_spin_lock(&gc->ppl_ctx->slot_lock);
				TAILQ_INSERT_TAIL(&gc->ppl_ctx->inflight, inf, link);
				pthread_spin_unlock(&gc->ppl_ctx->slot_lock);
			}
			entry->append_cb(0, entry->seq, entry->append_cb_arg);
			/* entry 不释放：贯穿后续 data_flush / commit 阶段 */
		} else {
			/* 失败：回调后释放 entry（调用方收到 error 后设 gc_entry=NULL，不再使用）*/
			entry->append_cb(-EIO, 0, entry->append_cb_arg);
			free(entry);
		}
	}

	gc->append_inflight = false;

	/* 链式：flush 完成后若 pending 非空，立即触发下一 group */
	if (!TAILQ_EMPTY(&gc->append_pending)) {
		ppl_gc_append_check_trigger(gc, false);
	}

	free(op);
}

/* idle 快路径判断：仅 1 pending 且无 inflight 且无 commit 活动 */
static bool
ppl_gc_append_idle_fastpath(const struct poweraid_raid_common_ppl_gc *gc)
{
	return gc->append_pending_count == 1 &&
	       !gc->append_inflight &&
	       gc->commit_pending_count == 0 &&
	       !gc->commit_inflight;
}

/* ENOMEM 重试：op 仍持有 group entries + batch_buf，重新发 range flush。
 * batch_buf 已写盘（write 完成），retry 仅需重发 flush。*/
static void
ppl_gc_append_flush_retry(void *arg)
{
	struct gc_append_flush_op *op = arg;
	struct poweraid_raid_common_ppl_gc *gc = op->gc;
	struct poweraid_raid_common_ppl_ctx *ctx = gc->ppl_ctx;
	int rc;

	rc = spdk_bdev_flush_blocks(ctx->bdev_desc, op->ch,
				    byte_to_block_offset(ctx, op->flush_off),
				    op->flush_len >> ctx->block_shift,
				    ppl_gc_append_flush_cb, op);
	if (rc == -ENOMEM) {
		/* 仍资源不足：重新 arm wait */
		op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
		op->wait_entry.cb_fn = ppl_gc_append_flush_retry;
		op->wait_entry.cb_arg = op;
		spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
	} else if (rc != 0) {
		SPDK_ERRLOG("gc_append: flush retry failed rc=%d\n", rc);
		ppl_gc_append_flush_cb(NULL, false, op);
	}
}

/* v2 状态机：依次发 write1 / write2(若 wrap) / flush，cb 链式推进。
 * write ENOMEM → arm wait，重入本函数重发当前 write_state。*/
static void
ppl_gc_append_batch_step(struct gc_append_flush_op *op)
{
	struct poweraid_raid_common_ppl_gc *gc = op->gc;
	struct poweraid_raid_common_ppl_ctx *ctx = gc->ppl_ctx;
	int rc;

	switch (op->write_state) {
	case 0:  /* WRITE1 */
		rc = spdk_bdev_write_blocks(ctx->bdev_desc, op->ch, op->batch_buf,
					    byte_to_block_offset(ctx, op->write_off),
					    op->write_blocks, ppl_gc_append_batch_write_cb, op);
		if (rc == -ENOMEM) {
			op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
			op->wait_entry.cb_fn = (spdk_bdev_io_wait_cb)ppl_gc_append_batch_step;
			op->wait_entry.cb_arg = op;
			spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
			return;
		} else if (rc != 0) {
			SPDK_ERRLOG("gc_append: write1 failed rc=%d\n", rc);
			op->write_failed = true;
			op->write_state = 2;  /* 跳到 flush 阶段 */
			ppl_gc_append_batch_step(op);
			return;
		}
		return;  /* 等 cb */

	case 1:  /* WRITE2（仅 wrap）*/
		if (op->write2_blocks == 0 || op->write_failed) {
			/* 无 wrap 或 write1 已失败：跳过 write2，进入 flush */
			op->write_state = 2;
			ppl_gc_append_batch_step(op);
			return;
		}
		rc = spdk_bdev_write_blocks(ctx->bdev_desc, op->ch, op->batch_buf2,
					    byte_to_block_offset(ctx, op->write2_off),
					    op->write2_blocks, ppl_gc_append_batch_write_cb, op);
		if (rc == -ENOMEM) {
			op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
			op->wait_entry.cb_fn = (spdk_bdev_io_wait_cb)ppl_gc_append_batch_step;
			op->wait_entry.cb_arg = op;
			spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
			return;
		} else if (rc != 0) {
			SPDK_ERRLOG("gc_append: write2 failed rc=%d\n", rc);
			op->write_failed = true;
			op->write_state = 2;
			ppl_gc_append_batch_step(op);
			return;
		}
		return;

	case 2:  /* FLUSH */
		op->write_state = 3;
		rc = spdk_bdev_flush_blocks(ctx->bdev_desc, op->ch,
					    byte_to_block_offset(ctx, op->flush_off),
					    op->flush_len >> ctx->block_shift,
					    ppl_gc_append_flush_cb, op);
		if (rc == -ENOMEM) {
			/* 资源不足：arm wait，retry 回调直接重发 flush（op 仍持有 entries+batch_buf）*/
			op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
			op->wait_entry.cb_fn = ppl_gc_append_flush_retry;
			op->wait_entry.cb_arg = op;
			spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
			return;
		} else if (rc != 0) {
			SPDK_ERRLOG("gc_append: flush failed rc=%d\n", rc);
			ppl_gc_append_flush_cb(NULL, false, op);
			return;
		}
		return;

	default:
		/* 不应到达：状态机已由 cb 推进到 3 后由 flush_cb 终结 */
		assert(false);
		return;
	}
}

/* 检查 append 触发条件，满足则发批量 write + flush */
static void
ppl_gc_append_check_trigger(struct poweraid_raid_common_ppl_gc *gc, bool force)
{
	struct poweraid_raid_common_ppl_ctx *ctx = gc->ppl_ctx;
	struct gc_append_flush_op *op;
	struct poweraid_raid_common_ppl_gc_entry *first, *last, *entry;
	uint32_t count, first_idx, last_idx;
	bool wrapped;

	if (gc->append_inflight || gc->append_pending_count == 0) {
		return;
	}

	/* v2：移除 unsubmitted/inflight 写门控（无 per-entry write）。*/

	/* 触发条件：K 达到 / idle 快路径 / poller T_append 超时强制（force）。*/
	bool trigger = force ||
		       (gc->append_pending_count >= POWERAID_RAID_COMMON_PPL_GC_K) ||
		       ppl_gc_append_idle_fastpath(gc);
	if (!trigger) {
		return;
	}

	/* 收集当前 pending 全部 entry 到 flush op */
	op = calloc(1, sizeof(*op));
	if (!op) {
		SPDK_ERRLOG("gc_append: flush op alloc failed, retry next poll\n");
		return;
	}
	op->gc = gc;
	op->ch = TAILQ_FIRST(&gc->append_pending)->ch;
	TAILQ_INIT(&op->group);
	TAILQ_SWAP(&gc->append_pending, &op->group, poweraid_raid_common_ppl_gc_entry, link);
	/* TAILQ_SWAP 不清空源 head，手动清 */
	TAILQ_INIT(&gc->append_pending);
	op->count = gc->append_pending_count;
	gc->append_pending_count = 0;
	gc->append_inflight = true;
	op->write_failed = false;
	op->write_state = 0;
	op->batch_buf = NULL;
	op->batch_buf2 = NULL;
	op->write2_blocks = 0;

	/* 计算 batch write 范围。entry 按入队顺序排列，record_idx 单调递增。
	 * 若组内范围跨越 max_records（first_idx + count > max_records），回卷：
	 * 拆 head [first_idx, max_records) + tail [0, last_idx+1) 两段 write，
	 * 一次 region 级 flush。*/
	first = TAILQ_FIRST(&op->group);
	last = TAILQ_LAST(&op->group, gc_entry_list);
	first_idx = first->record_idx;
	last_idx = last->record_idx;
	count = op->count;
	wrapped = ((uint64_t)first_idx + count) > ctx->max_records;

	if (!wrapped) {
		/* 连续范围 [first_idx, first_idx+count) */
		uint64_t first_byte = ctx->block_size +
				      (uint64_t)first_idx * POWERAID_RAID_COMMON_PPL_REC_SIZE;
		uint64_t last_byte = first_byte +
				     (uint64_t)count * POWERAID_RAID_COMMON_PPL_REC_SIZE;
		/* round DOWN first_byte 到 block 边界，round UP last_byte 到 block 边界 */
		uint64_t rounded_off = first_byte & ~((uint64_t)ctx->block_size - 1);
		uint64_t rounded_end = (last_byte + ctx->block_size - 1) &
				       ~((uint64_t)ctx->block_size - 1);
		uint32_t write_blocks = (uint32_t)((rounded_end - rounded_off) / ctx->block_size);

		op->batch_buf = spdk_dma_malloc((uint64_t)write_blocks * ctx->block_size, 0x1000, NULL);
		if (!op->batch_buf) {
			SPDK_ERRLOG("gc_append: batch_buf alloc failed\n");
			goto fail_group;
		}
		memset(op->batch_buf, 0, (uint64_t)write_blocks * ctx->block_size);

		/* 填充每条 record 到 batch_buf 的正确偏移 */
		TAILQ_FOREACH(entry, &op->group, link) {
			struct poweraid_raid_common_ppl_record rec;
			uint64_t rec_off_rel = ctx->block_size +
					       (uint64_t)entry->record_idx * POWERAID_RAID_COMMON_PPL_REC_SIZE;
			uint64_t buf_off = rec_off_rel - rounded_off;
			memset(&rec, 0, sizeof(rec));
			rec.magic = POWERAID_RAID_COMMON_PPL_REC_MAGIC;
			rec.flags = POWERAID_RAID_COMMON_PPL_REC_F_VALID;
			rec.seq = entry->seq;
			rec.stripe_id = entry->stripe_id;
			rec.chunk_bitmap = entry->chunk_bitmap;
			rec.old_data_hash = entry->old_data_hash;
			rec.new_data_hash = entry->new_data_hash;
			rec.ts = (uint64_t)time(NULL);
			ppl_rec_set_crc(&rec);
			memcpy((uint8_t *)op->batch_buf + buf_off, &rec, sizeof(rec));
		}

		op->write_off = ctx->region_offset + rounded_off;
		op->write_blocks = write_blocks;
		op->write2_off = 0;
		op->write2_blocks = 0;
		/* flush 范围 = write 范围 */
		op->flush_off = op->write_off;
		op->flush_len = (uint64_t)write_blocks * ctx->block_size;
	} else {
		/* 回卷：head [first_idx, max_records) + tail [0, last_idx+1) */
		uint64_t head_first_byte = ctx->block_size +
					   (uint64_t)first_idx * POWERAID_RAID_COMMON_PPL_REC_SIZE;
		uint64_t head_last_byte = ctx->block_size +
					  (uint64_t)ctx->max_records * POWERAID_RAID_COMMON_PPL_REC_SIZE;  /* == region_size */
		uint64_t head_off = head_first_byte & ~((uint64_t)ctx->block_size - 1);
		uint64_t head_end = (head_last_byte + ctx->block_size - 1) &
				    ~((uint64_t)ctx->block_size - 1);
		uint32_t head_blocks = (uint32_t)((head_end - head_off) / ctx->block_size);

		uint64_t tail_first_byte = ctx->block_size;  /* record_idx=0 → block 1 起 */
		uint64_t tail_last_byte = ctx->block_size +
					  (uint64_t)(last_idx + 1) * POWERAID_RAID_COMMON_PPL_REC_SIZE;
		uint64_t tail_off = tail_first_byte & ~((uint64_t)ctx->block_size - 1);
		uint64_t tail_end = (tail_last_byte + ctx->block_size - 1) &
				    ~((uint64_t)ctx->block_size - 1);
		uint32_t tail_blocks = (uint32_t)((tail_end - tail_off) / ctx->block_size);
		uint32_t head_count = ctx->max_records - first_idx;
		uint32_t i = 0;

		op->batch_buf = spdk_dma_malloc((uint64_t)head_blocks * ctx->block_size, 0x1000, NULL);
		op->batch_buf2 = spdk_dma_malloc((uint64_t)tail_blocks * ctx->block_size, 0x1000, NULL);
		if (!op->batch_buf || !op->batch_buf2) {
			SPDK_ERRLOG("gc_append: batch_buf alloc failed (wrap)\n");
			goto fail_group;
		}
		memset(op->batch_buf, 0, (uint64_t)head_blocks * ctx->block_size);
		memset(op->batch_buf2, 0, (uint64_t)tail_blocks * ctx->block_size);

		/* 填充 record：i<head_count 入 head 缓冲，i>=head_count 入 tail 缓冲 */
		TAILQ_FOREACH(entry, &op->group, link) {
			struct poweraid_raid_common_ppl_record rec;
			uint64_t rec_off_rel = ctx->block_size +
					       (uint64_t)entry->record_idx * POWERAID_RAID_COMMON_PPL_REC_SIZE;
			uint64_t buf_off;
			uint8_t *dst;
			memset(&rec, 0, sizeof(rec));
			rec.magic = POWERAID_RAID_COMMON_PPL_REC_MAGIC;
			rec.flags = POWERAID_RAID_COMMON_PPL_REC_F_VALID;
			rec.seq = entry->seq;
			rec.stripe_id = entry->stripe_id;
			rec.chunk_bitmap = entry->chunk_bitmap;
			rec.old_data_hash = entry->old_data_hash;
			rec.new_data_hash = entry->new_data_hash;
			rec.ts = (uint64_t)time(NULL);
			ppl_rec_set_crc(&rec);
			if (i < head_count) {
				buf_off = rec_off_rel - head_off;
				dst = (uint8_t *)op->batch_buf + buf_off;
			} else {
				buf_off = rec_off_rel - tail_off;
				dst = (uint8_t *)op->batch_buf2 + buf_off;
			}
			memcpy(dst, &rec, sizeof(rec));
			i++;
		}

		op->write_off = ctx->region_offset + head_off;
		op->write_blocks = head_blocks;
		op->write2_off = ctx->region_offset + tail_off;
		op->write2_blocks = tail_blocks;
		/* 回卷：刷整个 PPL region（与刷两段语义等价，NVMe FLUSH 不带范围）*/
		op->flush_off = ctx->region_offset;
		op->flush_len = ctx->region_size;
	}

	SPDK_DEBUGLOG(raid5f_ppl, "gc_append batch: count=%u first_idx=%u last_idx=%u wrapped=%d"
		      " write_off=%lu write_blocks=%u write2_off=%lu write2_blocks=%u"
		      " flush_off=%lu flush_len=%lu\n",
		      op->count, first_idx, last_idx, wrapped,
		      (unsigned long)op->write_off, op->write_blocks,
		      (unsigned long)op->write2_off, op->write2_blocks,
		      (unsigned long)op->flush_off, (unsigned long)op->flush_len);

	ppl_gc_append_batch_step(op);
	return;

fail_group:
	/* DMA 分配失败：fail 全组并清 inflight，等待下一 poll 重试剩余 pending */
	gc->append_inflight = false;
	spdk_free(op->batch_buf);
	spdk_free(op->batch_buf2);
	TAILQ_FOREACH_SAFE(entry, &op->group, link, first) {
		entry->append_cb(-ENOMEM, 0, entry->append_cb_arg);
		free(entry);
	}
	free(op);
}

/* 为 waiting_for_slot 的 entry 预留 record_idx（不发 write，由组触发批量写）*/
static void
ppl_gc_append_resume_waiting(struct poweraid_raid_common_ppl_gc *gc)
{
	struct poweraid_raid_common_ppl_ctx *ctx = gc->ppl_ctx;
	struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;
	uint64_t seq;
	uint32_t record_idx;

	TAILQ_FOREACH_SAFE(entry, &gc->append_pending, link, tmp) {
		if (!entry->waiting_for_slot) {
			continue;
		}

		pthread_spin_lock(&ctx->slot_lock);
		if (ctx->tail_record_idx >= ctx->max_records) {
			if (!TAILQ_EMPTY(&ctx->inflight)) {
				pthread_spin_unlock(&ctx->slot_lock);
				continue;  /* 仍然满 */
			}
			ctx->tail_record_idx = 0;
		}
		seq = ctx->super.next_seq;
		record_idx = ctx->tail_record_idx;
		ctx->tail_record_idx += 1;
		ctx->super.next_seq = seq + 1;
		ctx->super.tail_seq = seq + 1;
		ctx->super.num_records++;
		pthread_spin_unlock(&ctx->slot_lock);

		entry->seq = seq;
		entry->record_idx = record_idx;
		entry->record_byte_off = record_idx_to_byte_offset(ctx, record_idx);
		entry->waiting_for_slot = false;
		/* v2：record 不在此处单独写盘，由组触发批量写入 batch_buf */
	}

	/* 可能本批 waiting entry 已全部预留，尝试触发 append flush */
	ppl_gc_append_check_trigger(gc, false);
}

void
poweraid_raid_common_ppl_gc_append(
	struct poweraid_raid_common_ppl_ctx *ctx,
	struct poweraid_raid_common_ppl_gc *gc,
	struct spdk_io_channel *ch,
	uint64_t stripe_id, uint64_t chunk_bitmap,
	uint64_t old_data_hash, uint64_t new_data_hash,
	struct poweraid_raid_common_ppl_gc_entry **entry_out,
	poweraid_raid_common_ppl_append_cb cb, void *cb_arg)
{
	struct poweraid_raid_common_ppl_gc_entry *entry;
	uint64_t seq;
	uint32_t record_idx;

	if (ctx == NULL || gc == NULL || ch == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, 0, cb_arg); }
		return;
	}

	/* v2：gc 未初始化（poller 为 NULL）→ 不再 fallback 到逐条 append_record。
	 * v2 盘上格式要求批量写盘（每 64B 一条 record，与 v1 block-per-record 不兼容），
	 * 单条 fallback 会破坏盘上格式。直接返回 -ENODEV，调用方据此设 ppl_seq=0
	 * 并 fail 该 IO（不写数据，安全）。*/
	if (gc->poller == NULL) {
		SPDK_ERRLOG("gc_append: poller not initialized (gc=%p) - v2 requires gc\n", gc);
		*entry_out = NULL;
		cb(-ENODEV, 0, cb_arg);
		return;
	}

	entry = calloc(1, sizeof(*entry));
	if (!entry) {
		cb(-ENOMEM, 0, cb_arg);
		return;
	}
	entry->stripe_id = stripe_id;
	entry->chunk_bitmap = chunk_bitmap;
	entry->old_data_hash = old_data_hash;
	entry->new_data_hash = new_data_hash;
	entry->ch = ch;
	entry->gc = gc;
	entry->append_cb = cb;
	entry->append_cb_arg = cb_arg;
	entry->append_enqueue_ticks = spdk_get_ticks();
	*entry_out = entry;

	/* 尝试预留 record_idx/seq */
	pthread_spin_lock(&ctx->slot_lock);
	if (ctx->tail_record_idx >= ctx->max_records) {
		if (!TAILQ_EMPTY(&ctx->inflight)) {
			/* PPL 满：entry 挂入 append_pending，标记 waiting_for_slot，
			 * poller 在 commit 释放 slot 后重试 */
			entry->waiting_for_slot = true;
		} else {
			ctx->tail_record_idx = 0;  /* ring recycle */
		}
	}
	if (!entry->waiting_for_slot) {
		seq = ctx->super.next_seq;
		record_idx = ctx->tail_record_idx;
		ctx->tail_record_idx += 1;  /* v2：每 entry 推进 1 个 record_idx */
		ctx->super.next_seq = seq + 1;
		ctx->super.tail_seq = seq + 1;
		ctx->super.num_records++;
		entry->seq = seq;
		entry->record_idx = record_idx;
		entry->record_byte_off = record_idx_to_byte_offset(ctx, record_idx);
	}
	pthread_spin_unlock(&ctx->slot_lock);

	/* 入队 append_pending */
	TAILQ_INSERT_TAIL(&gc->append_pending, entry, link);
	gc->append_pending_count++;
	if (gc->append_pending_count == 1) {
		gc->append_oldest_ticks = entry->append_enqueue_ticks;
	}

	/* v2：record 不在入队时单独写盘，由组触发批量写入 batch_buf。
	 * 移除 per-entry write_blocks / append_buf / ppl_rec_set_crc。*/

	/* 检查触发条件 */
	ppl_gc_append_check_trigger(gc, false);
}

/* ===== data flush group ===== */

struct gc_data_flush_op {
	struct poweraid_raid_common_ppl_gc		*gc;
	TAILQ_HEAD(, poweraid_raid_common_ppl_gc_entry)	group;
	uint32_t					count;
	uint32_t					remaining;  /* 未完成 per-disk flush 数 */
	bool						failed;
	/* per-disk range 聚合（从 gc->data_flush_ranges 拷贝，避免 inflight 期间被新 enqueue 污染）*/
	struct {
		uint64_t				min_off;
		uint64_t				max_off;
		bool					active;
	} ranges[POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS];
};

static void
ppl_gc_data_flush_done(struct gc_data_flush_op *op)
{
	struct poweraid_raid_common_ppl_gc *gc = op->gc;
	struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;
	int status = op->failed ? -EIO : 0;

	SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush_done: count=%u failed=%d status=%d\n",
		      op->count, op->failed, status);

	TAILQ_FOREACH_SAFE(entry, &op->group, link, tmp) {
		entry->data_flush_cb(status, entry->data_flush_cb_arg);
		/* entry 不释放：贯穿 commit 阶段 */
	}

	gc->data_flush_inflight = false;
	/* 注：gc->data_flush_ranges 已在 trigger 时拷贝到 op 并重置，此处不再清 */

	/* 链式 */
	if (!TAILQ_EMPTY(&gc->data_flush_pending)) {
		ppl_gc_data_flush_check_trigger(gc);
	}

	free(op);
}

static void
ppl_gc_data_flush_per_disk_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct gc_data_flush_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush per_disk_cb: success=%d remaining=%u\n",
		      success, op->remaining - 1);
	if (!success) {
		op->failed = true;
		SPDK_ERRLOG("gc_data_flush: per-disk flush failed (remaining=%u)\n",
			    op->remaining - 1);
	}

	if (--op->remaining == 0) {
		ppl_gc_data_flush_done(op);
	}
}

static void
ppl_gc_data_flush_check_trigger(struct poweraid_raid_common_ppl_gc *gc)
{
	struct gc_data_flush_op *op;
	struct raid_bdev *raid_bdev = gc->raid_bdev;
	struct raid_bdev_io_channel *raid_ch = gc->raid_ch;
	uint32_t i, num_disks;
	int rc;

	if (gc->data_flush_inflight || gc->data_flush_pending_count == 0) {
		return;
	}

	/* raid_bdev / raid_ch 未设置（理论不应到达，首次 IO 即填充）→ fail 全组 */
	if (raid_bdev == NULL || raid_ch == NULL) {
		SPDK_ERRLOG("gc_data_flush: raid_bdev or raid_ch is NULL\n");
		/* fail 所有 pending entry */
		{
			struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;
			TAILQ_FOREACH_SAFE(entry, &gc->data_flush_pending, link, tmp) {
				TAILQ_REMOVE(&gc->data_flush_pending, entry, link);
				entry->data_flush_cb(-ENODEV, entry->data_flush_cb_arg);
			}
			gc->data_flush_pending_count = 0;
			memset(gc->data_flush_ranges, 0, sizeof(gc->data_flush_ranges));
		}
		return;
	}

	bool trigger = (gc->data_flush_pending_count >= POWERAID_RAID_COMMON_PPL_GC_K) ||
		       (gc->data_flush_pending_count == 1 &&
			!gc->data_flush_inflight &&
			gc->append_pending_count == 0 &&
			!gc->append_inflight &&
			gc->commit_pending_count == 0 &&
			!gc->commit_inflight);

	SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush trigger: pending=%u inflight=%d append_pend=%u append_inf=%d commit_pend=%u commit_inf=%d trigger=%d\n",
		      gc->data_flush_pending_count, gc->data_flush_inflight,
		      gc->append_pending_count, gc->append_inflight,
		      gc->commit_pending_count, gc->commit_inflight, trigger);
	/* T_data 超时强制触发：避免低并发下 batch 不满而 stall */
	if (!trigger && gc->data_flush_oldest_ticks != 0) {
		uint64_t t_data = (POWERAID_RAID_COMMON_PPL_GC_T_DATA_US *
				   spdk_get_ticks_hz()) / 1000000ULL;
		if ((spdk_get_ticks() - gc->data_flush_oldest_ticks) >= t_data) {
			trigger = true;
		}
	}
	if (!trigger) {
		return;
	}

	/* 收集 group */
	op = calloc(1, sizeof(*op));
	if (!op) {
		SPDK_ERRLOG("gc_data_flush: op alloc failed\n");
		return;
	}
	op->gc = gc;
	TAILQ_INIT(&op->group);
	TAILQ_SWAP(&gc->data_flush_pending, &op->group, poweraid_raid_common_ppl_gc_entry, link);
	TAILQ_INIT(&gc->data_flush_pending);
	op->count = gc->data_flush_pending_count;
	gc->data_flush_pending_count = 0;
	gc->data_flush_oldest_ticks = 0;
	gc->data_flush_inflight = true;
	op->failed = false;

	/* 拷贝 per-disk range 聚合到 op，并立即重置 gc->data_flush_ranges。
	 * 这样 inflight 期间新 enqueue 的 entry 的 range 不会被丢失（下一 group 独立聚合）。*/
	memcpy(op->ranges, gc->data_flush_ranges, sizeof(op->ranges));
	memset(gc->data_flush_ranges, 0, sizeof(gc->data_flush_ranges));

	/* 统计有多少个活跃盘需要 flush */
	num_disks = 0;
	for (i = 0; i < POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS; i++) {
		if (op->ranges[i].active) {
			num_disks++;
		}
	}
	op->remaining = num_disks;

	SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush: group formed count=%u num_disks=%u\n",
		      op->count, num_disks);

	if (num_disks == 0) {
		/* 无盘需 flush（理论不应发生），直接完成 */
		ppl_gc_data_flush_done(op);
		return;
	}

	/* 每盘发一次 range flush：通过 raid_bdev->base_bdev_info[phys] 获取 desc，
	 * 通过 raid_bdev_channel_get_base_channel(raid_ch, phys) 获取 base channel。
	 * offset/length 为 stripe 相对偏移（blocks），raid_bdev_flush_blocks 内部加 data_offset。*/
	for (i = 0; i < POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS; i++) {
		struct raid_base_bdev_info *base_info;
		struct spdk_io_channel *base_ch;
		uint64_t off, len;

		if (!op->ranges[i].active) {
			continue;
		}
		base_info = &raid_bdev->base_bdev_info[i];
		base_ch = raid_bdev_channel_get_base_channel(raid_ch, i);
		off = op->ranges[i].min_off;
		len = op->ranges[i].max_off - off;

		if (base_ch == NULL || base_info->desc == NULL) {
			SPDK_ERRLOG("gc_data_flush: disk %u unavailable\n", i);
			op->failed = true;
			if (--op->remaining == 0) {
				ppl_gc_data_flush_done(op);
			}
			continue;
		}

		rc = raid_bdev_flush_blocks(base_info, base_ch, off, len,
					    ppl_gc_data_flush_per_disk_cb, op);
		SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush: disk %u flush off=%lu len=%lu rc=%d remaining=%u\n",
			      i, (unsigned long)off, (unsigned long)len, rc, op->remaining);
		if (rc != 0) {
			SPDK_ERRLOG("gc_data_flush: disk %u flush rc=%d\n", i, rc);
			op->failed = true;
			if (--op->remaining == 0) {
				ppl_gc_data_flush_done(op);
			}
		}
	}
}

void
poweraid_raid_common_ppl_gc_data_flush_enqueue(
	struct poweraid_raid_common_ppl_gc *gc,
	struct poweraid_raid_common_ppl_gc_entry *entry,
	const struct poweraid_raid_common_ppl_data_range *ranges,
	uint32_t num_ranges,
	poweraid_raid_common_ppl_data_flush_cb cb, void *cb_arg)
{
	uint32_t i;

	SPDK_DEBUGLOG(raid5f_ppl, "gc_data_flush_enqueue: gc=%p entry=%p num_ranges=%u pending=%u inflight=%d\n",
		      gc, entry, num_ranges, gc ? gc->data_flush_pending_count : 0,
		      gc ? gc->data_flush_inflight : -1);

	if (gc == NULL || entry == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, cb_arg); }
		return;
	}

	/* 复制 ranges 到 entry */
	entry->num_ranges = num_ranges;
	for (i = 0; i < num_ranges && i < POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS; i++) {
		entry->ranges[i] = ranges[i];
	}
	entry->data_flush_cb = cb;
	entry->data_flush_cb_arg = cb_arg;
	entry->data_flush_enqueue_ticks = spdk_get_ticks();

	/* 入队 */
	TAILQ_INSERT_TAIL(&gc->data_flush_pending, entry, link);
	gc->data_flush_pending_count++;
	if (gc->data_flush_pending_count == 1) {
		gc->data_flush_oldest_ticks = entry->data_flush_enqueue_ticks;
	}

	/* 按盘聚合 min/max offset */
	for (i = 0; i < num_ranges && i < POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS; i++) {
		uint8_t phys = ranges[i].phys;
		uint64_t off = ranges[i].offset;
		uint64_t end = off + ranges[i].length;
		if (phys >= POWERAID_RAID_COMMON_PPL_GC_MAX_BDEVS) {
			continue;
		}
		if (!gc->data_flush_ranges[phys].active) {
			gc->data_flush_ranges[phys].active = true;
			gc->data_flush_ranges[phys].min_off = off;
			gc->data_flush_ranges[phys].max_off = end;
		} else {
			if (off < gc->data_flush_ranges[phys].min_off) {
				gc->data_flush_ranges[phys].min_off = off;
			}
			if (end > gc->data_flush_ranges[phys].max_off) {
				gc->data_flush_ranges[phys].max_off = end;
			}
		}
	}

	ppl_gc_data_flush_check_trigger(gc);
}

/* ===== commit group ===== */

struct gc_commit_op {
	struct poweraid_raid_common_ppl_gc		*gc;
	struct poweraid_raid_common_ppl_ctx		*ctx;
	struct spdk_io_channel				*ch;
	TAILQ_HEAD(, poweraid_raid_common_ppl_gc_entry)	group;
	uint32_t					count;
	uint64_t					commit_seq;
	uint8_t						state;  /* 0=write, 1=flush, 2=done */
	int						status;
	void						*buf;
	struct spdk_bdev_io_wait_entry			wait_entry;
};

enum {
	GC_COMMIT_WRITE = 0,
	GC_COMMIT_FLUSH,
	GC_COMMIT_DONE,
};

static void
ppl_gc_commit_loop(struct gc_commit_op *op);

static void
ppl_gc_commit_io_cb(struct spdk_bdev_io *bdev_io, bool success, void *cb_arg)
{
	struct gc_commit_op *op = cb_arg;

	spdk_bdev_free_io(bdev_io);
	if (!success) {
		op->status = -EIO;
		op->state = GC_COMMIT_DONE;
	} else {
		op->state++;
	}
	ppl_gc_commit_loop(op);
}

static void
ppl_gc_commit_loop(struct gc_commit_op *op)
{
	struct poweraid_raid_common_ppl_ctx *ctx = op->ctx;
	int rc;

	while (op->state < GC_COMMIT_DONE) {
		switch (op->state) {
		case GC_COMMIT_WRITE:
			memcpy(op->buf, &ctx->super, sizeof(ctx->super));
			SPDK_DEBUGLOG(raid5f_ppl, "gc_commit WRITE: commit_seq=%"PRIu64" next_seq=%"PRIu64
				      " tail_seq=%"PRIu64" num_records=%u count=%u\n",
				      ctx->super.commit_seq, ctx->super.next_seq,
				      ctx->super.tail_seq, ctx->super.num_records, op->count);
			rc = spdk_bdev_write_blocks(ctx->bdev_desc, op->ch, op->buf,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_gc_commit_io_cb, op);
			if (rc == -ENOMEM) {
				op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
				op->wait_entry.cb_fn = (spdk_bdev_io_wait_cb)ppl_gc_commit_loop;
				op->wait_entry.cb_arg = op;
				spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = GC_COMMIT_DONE;
				continue;
			}
			return;

		case GC_COMMIT_FLUSH:
			rc = spdk_bdev_flush_blocks(ctx->bdev_desc, op->ch,
						    byte_to_block_offset(ctx, ctx->region_offset),
						    1, ppl_gc_commit_io_cb, op);
			if (rc == -ENOMEM) {
				op->wait_entry.bdev = spdk_bdev_desc_get_bdev(ctx->bdev_desc);
				op->wait_entry.cb_fn = (spdk_bdev_io_wait_cb)ppl_gc_commit_loop;
				op->wait_entry.cb_arg = op;
				spdk_bdev_queue_io_wait(ctx->bdev_desc, op->ch, &op->wait_entry);
				return;
			} else if (rc != 0) {
				op->status = rc;
				op->state = GC_COMMIT_DONE;
				continue;
			}
			return;

		default:
			op->status = -EINVAL;
			op->state = GC_COMMIT_DONE;
			break;
		}
	}

	/* DONE */
	if (op->status == 0) {
		struct poweraid_raid_common_ppl_inflight *inf, *tmp;
		uint32_t removed = 0;
		pthread_spin_lock(&ctx->slot_lock);
		TAILQ_FOREACH_SAFE(inf, &ctx->inflight, link, tmp) {
			if (inf->seq <= op->commit_seq) {
				TAILQ_REMOVE(&ctx->inflight, inf, link);
				free(inf);
				removed++;
			}
		}
		if (removed > 0) {
			ctx->super.num_records = (ctx->super.num_records > removed)
				? (ctx->super.num_records - removed) : 0;
			ctx->super.head_seq = op->commit_seq + 1;
		}
		pthread_spin_unlock(&ctx->slot_lock);
		ppl_wake_waiters(ctx);
	}

	/* 回调全组 */
	{
		struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;
		int status = op->status;
		TAILQ_FOREACH_SAFE(entry, &op->group, link, tmp) {
			entry->commit_cb(status, entry->commit_cb_arg);
			free(entry);
		}
	}

	op->gc->commit_inflight = false;

	/* 链式 */
	if (!TAILQ_EMPTY(&op->gc->commit_pending)) {
		ppl_gc_commit_check_trigger(op->gc, op->ctx);
	}

	spdk_free(op->buf);
	free(op);
}

static void
ppl_gc_commit_check_trigger(struct poweraid_raid_common_ppl_gc *gc,
			    struct poweraid_raid_common_ppl_ctx *ctx)
{
	struct gc_commit_op *op;
	struct poweraid_raid_common_ppl_gc_entry *entry, *first;
	uint64_t max_seq = 0;

	if (gc->commit_inflight || gc->commit_pending_count == 0) {
		return;
	}

	bool trigger = (gc->commit_pending_count >= POWERAID_RAID_COMMON_PPL_GC_K) ||
	       (gc->commit_pending_count == 1 &&
			!gc->commit_inflight &&
			gc->append_pending_count == 0 &&
			!gc->append_inflight &&
			gc->data_flush_pending_count == 0 &&
			!gc->data_flush_inflight);

	/* T_commit 超时强制触发：避免低并发下 batch 不满而 stall */
	if (!trigger && gc->commit_oldest_ticks != 0) {
		uint64_t t_commit = (POWERAID_RAID_COMMON_PPL_GC_T_COMMIT_US *
				     spdk_get_ticks_hz()) / 1000000ULL;
		if ((spdk_get_ticks() - gc->commit_oldest_ticks) >= t_commit) {
			trigger = true;
		}
	}
	if (!trigger) {
		return;
	}

	op = calloc(1, sizeof(*op));
	if (!op) {
		SPDK_ERRLOG("gc_commit: op alloc failed\n");
		return;
	}
	op->gc = gc;
	op->ctx = ctx;
	op->ch = TAILQ_FIRST(&gc->commit_pending)->ch;
	TAILQ_INIT(&op->group);
	TAILQ_SWAP(&gc->commit_pending, &op->group, poweraid_raid_common_ppl_gc_entry, link);
	TAILQ_INIT(&gc->commit_pending);
	op->count = gc->commit_pending_count;
	gc->commit_pending_count = 0;
	gc->commit_oldest_ticks = 0;
	gc->commit_inflight = true;
	op->state = GC_COMMIT_WRITE;
	op->status = 0;

	/* commit_seq = max(seq in group) */
	TAILQ_FOREACH(entry, &op->group, link) {
		if (entry->seq > max_seq) {
			max_seq = entry->seq;
		}
	}
	op->commit_seq = max_seq;

	/* 更新 super.commit_seq（slot_lock 保护）*/
	pthread_spin_lock(&ctx->slot_lock);
	ctx->super.commit_seq = max_seq;
	ppl_super_set_crc(&ctx->super);
	pthread_spin_unlock(&ctx->slot_lock);

	op->buf = spdk_dma_malloc(ctx->block_size, 0x1000, NULL);
	if (!op->buf) {
		SPDK_ERRLOG("gc_commit: buf alloc failed\n");
		/* fail 全组 */
		TAILQ_FOREACH_SAFE(entry, &op->group, link, first) {
			entry->commit_cb(-ENOMEM, entry->commit_cb_arg);
			free(entry);
		}
		gc->commit_inflight = false;
		free(op);
		return;
	}
	memset(op->buf, 0, ctx->block_size);

	ppl_gc_commit_loop(op);
}

void
poweraid_raid_common_ppl_gc_commit(
	struct poweraid_raid_common_ppl_ctx *ctx,
	struct poweraid_raid_common_ppl_gc *gc,
	struct spdk_io_channel *ch,
	struct poweraid_raid_common_ppl_gc_entry *entry,
	poweraid_raid_common_ppl_commit_cb cb, void *cb_arg)
{
	if (ctx == NULL || gc == NULL || entry == NULL || cb == NULL) {
		if (cb) { cb(-EINVAL, cb_arg); }
		return;
	}

	SPDK_DEBUGLOG(raid5f_ppl, "gc_commit: entry=%p seq=%"PRIu64" commit_pending=%u commit_inflight=%d\n",
		      entry, entry->seq, gc->commit_pending_count, gc->commit_inflight);

	entry->ch = ch;
	entry->commit_cb = cb;
	entry->commit_cb_arg = cb_arg;

	TAILQ_INSERT_TAIL(&gc->commit_pending, entry, link);
	gc->commit_pending_count++;
	if (gc->commit_pending_count == 1) {
		gc->commit_oldest_ticks = spdk_get_ticks();
	}

	ppl_gc_commit_check_trigger(gc, ctx);
}

/* ===== poller ===== */

static int
ppl_gc_poller(void *arg)
{
	struct poweraid_raid_common_ppl_gc *gc = arg;
	uint64_t now = spdk_get_ticks();
	uint64_t hz = spdk_get_ticks_hz();
	uint64_t t_append = (POWERAID_RAID_COMMON_PPL_GC_T_APPEND_US * hz) / 1000000ULL;

	/* append T_append 超时 */
	if (!gc->append_inflight && gc->append_pending_count > 0) {
		/* 先尝试恢复 waiting_for_slot 的 entry */
		ppl_gc_append_resume_waiting(gc);
		/* T_append 超时必须以 force 透传：否则组内停留 1..K-1 个 entry 且
		 * 上层无新 IO 补满 K 时（如 fio qd 恰好停在 K-1），flush 永不
		 * 发出，append 回调不返回，形成自死锁。*/
		if ((now - gc->append_oldest_ticks) >= t_append) {
			ppl_gc_append_check_trigger(gc, true);
		} else {
			ppl_gc_append_check_trigger(gc, false);
		}
	}

	/* data flush / commit 超时由各自 trigger 内部检查 T_data / T_commit，
	 * poller 只需在有 pending 且无 inflight 时调用 trigger。*/
	if (!gc->data_flush_inflight && gc->data_flush_pending_count > 0) {
		ppl_gc_data_flush_check_trigger(gc);
	}

	if (!gc->commit_inflight && gc->commit_pending_count > 0) {
		ppl_gc_commit_check_trigger(gc, gc->ppl_ctx);
	}

	return 0;
}

/* ===== init / destroy ===== */

int
poweraid_raid_common_ppl_gc_init(struct poweraid_raid_common_ppl_gc *gc,
			      struct poweraid_raid_common_ppl_ctx *ppl_ctx,
			      void *raid_bdev, void *raid_ch)
{
	if (gc == NULL || ppl_ctx == NULL) {
		return -EINVAL;
	}

	memset(gc, 0, sizeof(*gc));
	gc->ppl_ctx = ppl_ctx;
	gc->raid_bdev = raid_bdev;
	gc->raid_ch = raid_ch;
	TAILQ_INIT(&gc->append_pending);
	TAILQ_INIT(&gc->data_flush_pending);
	TAILQ_INIT(&gc->commit_pending);
	gc->append_pending_count = 0;
	gc->append_inflight = false;
	gc->data_flush_pending_count = 0;
	gc->data_flush_inflight = false;
	gc->commit_pending_count = 0;
	gc->commit_inflight = false;

	gc->poller = SPDK_POLLER_REGISTER(ppl_gc_poller, gc,
					  POWERAID_RAID_COMMON_PPL_GC_POLLER_US);
	if (gc->poller == NULL) {
		SPDK_ERRLOG("gc_init: poller register failed\n");
		return -ENOMEM;
	}

	SPDK_DEBUGLOG(raid5f_ppl, "gc_init: gc=%p ppl_ctx=%p raid_bdev=%p raid_ch=%p\n",
		      gc, ppl_ctx, raid_bdev, raid_ch);
	return 0;
}

void
poweraid_raid_common_ppl_gc_destroy(struct poweraid_raid_common_ppl_gc *gc)
{
	struct poweraid_raid_common_ppl_gc_entry *entry, *tmp;

	if (gc == NULL) {
		return;
	}

	if (gc->poller) {
		spdk_poller_unregister(&gc->poller);
	}

	/* fail 所有 pending entry（v2：append_buf 字段已删除，无需释放）*/
	TAILQ_FOREACH_SAFE(entry, &gc->append_pending, link, tmp) {
		TAILQ_REMOVE(&gc->append_pending, entry, link);
		entry->append_cb(-ECANCELED, 0, entry->append_cb_arg);
		free(entry);
	}
	gc->append_pending_count = 0;

	TAILQ_FOREACH_SAFE(entry, &gc->data_flush_pending, link, tmp) {
		TAILQ_REMOVE(&gc->data_flush_pending, entry, link);
		entry->data_flush_cb(-ECANCELED, entry->data_flush_cb_arg);
		free(entry);
	}
	gc->data_flush_pending_count = 0;

	TAILQ_FOREACH_SAFE(entry, &gc->commit_pending, link, tmp) {
		TAILQ_REMOVE(&gc->commit_pending, entry, link);
		entry->commit_cb(-ECANCELED, entry->commit_cb_arg);
		free(entry);
	}
	gc->commit_pending_count = 0;

	SPDK_DEBUGLOG(raid5f_ppl, "gc_destroy: gc=%p\n", gc);
}
