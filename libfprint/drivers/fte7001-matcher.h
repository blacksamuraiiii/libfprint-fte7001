/* fte7001-matcher.h — FTE7001 形态 B 关键点匹配器（FpDevice 形态）
 *
 * 参数照抄 tools/kp-matcher-prototype.py v3（2026-10-07 实测定稿），
 * 2026-10-15 起按裁行几何重标：匹配器只读 88×88 帧的第 7–87 行
 * （前 616 B 是 SPI 回显带，不是图像），阈值 7.0 → 5.0。
 * 现行标定（32 张真指探针 / 7 张异指）：离线真指 22/32、异指最大
 * 4.24、模拟质量闸门后真指 30/32；实机重录模板后 8/8 通过。
 * 边际仅 0.76，很薄 —— 动参数前先跑标定，勿凭感觉调。
 *
 * 本单元纯 C99 + libm，无 GLib 依赖，可脱离 libfprint 单独编译测试。
 */
#ifndef FTE7001_MATCHER_H
#define FTE7001_MATCHER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- 图像几何（裁行版；匹配参数仍为原型定稿，勿调） ----
 * 88×88 原始缓冲的行 0–6（616 B）是 SPI 回显/同步图案，不是指纹图像
 * （归档 15-质量闸门标定-20261013 §9.6 读窗口实验 + §10.2 在线模拟 定谳）。
 * 匹配器只吃行 7–87 = 88×81 = 7128 B。原始帧缓冲与 wire 模板格式仍是
 * 7744 B/帧 —— 裁行只发生在 matcher 内部，旧模板无需重录。 */
#define FT9338_IMG_STRIDE 88        /* 原始帧行距（= 原始边长） */
#define FT9338_IMG_CROP_ROWS 7      /* 回显带行数 */
#define FT9338_IMG_W 88            /* 匹配器可见列数 */
#define FT9338_IMG_H 81            /* 匹配器可见行数 = 88 − 7 */
#define FT9338_IMG_CROP_OFF (FT9338_IMG_CROP_ROWS * FT9338_IMG_STRIDE)  /* 616 */
#define FT9338_IMG_CROP_SIZE (FT9338_IMG_W * FT9338_IMG_H)              /* 7128 */
#define FT9338_IMG_SIZE (FT9338_IMG_STRIDE * FT9338_IMG_STRIDE)         /* 7744 */
#define FT9338_IMG_DIM FT9338_IMG_STRIDE    /* 旧名保留：原始缓冲边长，勿用于循环上界 */
#define FT9338_M_PATCH 16                       /* patch 16×16（2× 脊距 8px） */
#define FT9338_M_SIGMA_COUNT 4                  /* 高斯层数 */
#define FT9338_M_DESC_DIM 128                   /* 4×4 cells × 8 bins */
#define FT9338_M_LOWE_RATIO 0.9                 /* v3 放宽（0.8 杀真匹配） */
#define FT9338_M_RANSAC_ITERS 200               /* 相似变换迭代 */
#define FT9338_M_RANSAC_TOL 2.5                 /* 内点容差 px */
#define FT9338_M_MIN_FEATS 6                    /* 低于此特征数直接 0 分 */
/* 裁行版重标（2026-10-13 §10.2，1092 对全实算）：裁行后离线异指上界 4.24
 * （真指静态中位 8.55）；阈值 5.0 → 静态真指 22/32、异指 0/7；在线模拟
 * （含模板更新）真指 30/32、异指 0/7。⚠ 与异指上界只差 0.76，边际薄
 * （异指样本仅 7 张、单人单指）——观察期按实测数据复核，勿再拍脑袋调。 */
#define FT9338_MATCH_THRESHOLD 5.0
/* 质量闸门（附篇三 C.4 必配件）：d02 废片实测 cov=0.46/mtc=10.0 被正确拒绝 */
#define FT9338_Q_MIN_COVERAGE 0.70              /* 3×3 对比度>4 像素占比 */
#define FT9338_Q_MIN_MEAN_TC 15.0                /* 平均局部对比度 */

/* ---- 数据类型 ---- */

/* 一帧已取反的交付格式原图（88×88 = 7744 B，1 B/px，含前 7 行回显带；
 * 调用方管理生命周期。matcher 内部按 FT9338_IMG_CROP_OFF 裁到 88×81）。 */
typedef struct {
  uint8_t pixels[FT9338_IMG_SIZE];
} Fte7001Frame;

/* 关键点（原型 detect_keypoints 输出：(x, y, dog 值, 层号)） */
typedef struct {
  int x, y;
  float v;
  int layer;
} Fte7001Keypoint;

/* 描述子容器（描述子在 verify worker 逐帧现算，不缓存不序列化） */
typedef struct {
  Fte7001Keypoint *kps;        /* n_feats 个 */
  float (*descs)[FT9338_M_DESC_DIM];
  int n_feats;
} Fte7001FeatureSet;

/* ---- API ---- */

/* 质量闸门：coverage/mean_tc 出参可 NULL。返回 true=可入匹配器 */
bool fte7001_quality_check (const Fte7001Frame *frame,
                            float *coverage, float *mean_tc);

/* 特征提取（DoG 金字塔 σ=(2.0,2.8,4.0,5.7) + 16×16 主方向对齐描述子）。
 * 失败（特征数为 0 或内存不足）返回 n_feats==0 的空集，由调用方按
 * FT9338_M_MIN_FEATS 判 0 分。 */
Fte7001FeatureSet fte7001_feature_extract (const Fte7001Frame *frame);

/* 释放（对返回的 FeatureSet 必须 free，或传给本函数） */
void fte7001_feature_set_free (Fte7001FeatureSet *fs);

/* 归一化打分：probe 对单帧模板的相似 RANSAC 内点 / min(nA,nB) × 100。
 * 任何一侧特征数 < 6 直接 0.0。内部随机流固定（MT19937 seed 42，
 * 复现 Python random.Random(42)），同图同分。 */
float fte7001_match_score (const Fte7001FeatureSet *a,
                           const Fte7001FeatureSet *b);

/* 双向打分：返回 max(score(a,b), score(b,a))。
 *
 * fte7001_match_score() 不是对称的：Lowe 比率检验与 RANSAC 采样都以 a 的
 * 特征为基准方向，交换参数后分数可差数分（实测 ~1-5 分）。驱动按
 * (模板, 探针) 顺序调用，2026-12 用 228 张真指探针 + 7 张异指复核：
 * 单向 82.5% 探针通过 / 按按压 86.6%；双向取最大 86.4% / 90.4%，
 * 异指最高分不升（仍 4.3），无阈值改动。代价是匹配耗时翻倍
 * （单帧 ~2 ms → ~4 ms）。分方向打分接口保留，供原型同图同分契约使用。 */
float fte7001_match_score_symmetric (const Fte7001FeatureSet *a,
                                     const Fte7001FeatureSet *b);

#endif /* FTE7001_MATCHER_H */
