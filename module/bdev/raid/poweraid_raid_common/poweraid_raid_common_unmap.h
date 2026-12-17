/*   SPDX-License-Identifier: BSD-3-Clause
 *   Copyright (c) 2026 wuxi pantuo tech Inc. All rights reserved.
 *   PowerAID智能 RAID 存储管理系统 V1.0
 *   Author: jjh
 *
 *   UNMAP（discard）公共层实现
 *
 *   RAID5F/6F 不能把 UNMAP 透传给成员盘：条带内某 chunk 被 discard 后
 *   读回内容未定义，会破坏 parity、重建与 RCW 的数据来源。因此模块把
 *   UNMAP 翻译成「写零」：对被 discard 的数据区做整 strip 置零写，
 *   parity 由 RMW 路径同步更新，PPL 保护不变。
 *
 *   语义等价：discard 后读回全零（与 NVMe unmap 的零语义一致）。
 *   这是 lvol/lvstore 安全复用已释放 cluster 的前提：
 *   blobstore 在释放 cluster 时依赖 UNMAP 擦除旧数据
 *   （spdk/lib/blob/blobstore.c: "if the cluster is reclaimed in the
 *   future, it won't leak old data"），no-op 会造成旧数据泄漏。
 *
 *   实现策略（阶段 P1）：
 *     - 按 stripe 逐个处理，每 stripe 调 poweraid_raid_common_rmw_submit_merged
 *       （复用成熟 RMW/RCW + PPL 协议，旧数据 hash 由 RMW 自己读盘获得）。
 *     - 整 stripe 全覆盖时 RMW 要求 num_modified < data_chunks，
 *       故拆成两次 RMW（最后一次 chunk 单独提交），保证 parity 正确。
 *     - 部分 strip 覆盖：先读旧 strip，置零重叠区间后再交给 RMW。
 *     - 重建窗口门控：stripe 未越过窗口时整 IO 以 NOMEM 完成，
 *       由 bdev 层排队重试（与写路径一致）。
 *
 *   阶段 P4 将引入持久 zero-map，把这些零写优化为纯元数据操作。
 */

#ifndef POWERAID_RAID_COMMON_UNMAP_H
#define POWERAID_RAID_COMMON_UNMAP_H

#include "spdk/stdinc.h"

struct raid_bdev_io;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 提交一个 UNMAP IO（异步完成）。
 *
 * 调用前由 submit_null_payload_request 分发；本函数自行校验卷状态与几何。
 * 返回 0 表示已接受（成功/失败均通过 raid_bdev_io_complete 异步通知）。
 */
int poweraid_raid_common_unmap_submit(struct raid_bdev_io *raid_io);

#ifdef __cplusplus
}
#endif

#endif /* POWERAID_RAID_COMMON_UNMAP_H */
