/*
 * VP9 compatible video decoder
 *
 * Copyright (C) 2013 Ronald S. Bultje <rsbultje gmail com>
 * Copyright (C) 2013 Clément Bœsch <u pkh me>
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include "progressframe.h"
#include "vp89_rac.h"
#include "vp9data.h"
#include "vp9dec.h"
#include "vpx_rac.h"
#include "vp9shared.h" // videoparser
#include "libavutil/frame.h" // videoparser
#include <math.h> // videoparser

// videoparser
#define SQR(_x_) ((_x_) * (_x_))

// videoparser: Legacy mode replicates the motion statistics of the legacy parser
// (bitstream_mode3_videoparser, VideoStatVP9.c).
#ifndef VP_MV_POC_NORMALIZATION
#define VP_MV_POC_NORMALIZATION 0
#endif

#if !VP_MV_POC_NORMALIZATION
/**
 * Add one motion vector to the frame statistics (standard mode).
 *
 * Motion vectors are in 1/8 pel units. All inter modes count; the difference
 * statistics only use coded motion vector differences (NEWMV).
 */
static void mv_statistics_vp9(SharedFrameInfo *sf, const VP9mv *mv,
                              int mvd_x, int mvd_y, int is_newmv)
{
    double mv_x = fabs((double)mv[0].x);
    double mv_y = fabs((double)mv[0].y);
    double mv_length_xy = sqrt(SQR(mv_x) + SQR(mv_y));
    double mvd_len = 0.0;

    if (is_newmv)
        mvd_len = sqrt(SQR((double)mvd_x) + SQR((double)mvd_y));

    sf->mb_mv_count++;
    sf->mv_length += mv_length_xy;
    sf->mv_sum_sqr += SQR(mv_length_xy);
    sf->mv_x_length += mv_x;
    sf->mv_y_length += mv_y;
    sf->mv_x_sum_sqr += SQR(mv_x);
    sf->mv_y_sum_sqr += SQR(mv_y);
    sf->mv_length_diff += mvd_len;
    sf->mv_diff_sum_sqr += SQR(mvd_len);
}
#else
/**
 * Add the motion vector of one sub-block to the frame statistics, as in
 * ProcessMV() of the legacy parser.
 *
 * Replicated legacy behavior:
 * - MV and MVD of the first reference, divided by 8 * dist
 * - lengths multiplied by 4
 * - outlier rejection against 20x the running average, with integer truncation
 * - sums only for NEWMV, weighted by count (squares by count * count)
 * - sums include skipped blocks, but mb_mv_count does not
 *
 * @param idx   sub-block index
 * @param count weight of the sub-block (area in 4x4 units, or 1 below 8x8)
 * @param dist  distance to the reference frame in frame durations
 */
static void vp_legacy_process_mv(SharedFrameInfo *sf, const VP9Block *b,
                                 int idx, int count, double dist)
{
    int av_mot = 1, av_dif = 1;
    double mv_x  = abs(b->mv[idx][0].x) / (8 * dist);
    double mv_y  = abs(b->mv[idx][0].y) / (8 * dist);
    double mvd_x = abs(b->vp_mvd[idx].x) / (8 * dist);
    double mvd_y = abs(b->vp_mvd[idx].y) / (8 * dist);
    double mv_len = 0.0, mvd_len = 0.0;

    if (mv_x || mv_y) {
        mv_len  = 4.0 * sqrt(mv_x * mv_x + mv_y * mv_y);
        mvd_len = 4.0 * sqrt(mvd_x * mvd_x + mvd_y * mvd_y);
    }

    // The legacy averages are integers, and abs() truncates its argument to int
    if (sf->mv_coded_count) {
        av_mot = sf->mv_length / sf->mv_coded_count;
        av_dif = sf->mv_length_diff / sf->mv_coded_count;
    }

    if (!(((int)mv_x + (int)mv_y > 20 * av_mot) ||
          ((int)mvd_x + (int)mvd_y > 20 * av_dif)) &&
        b->mode[idx] == NEWMV) {
        int scount = count * count;

        sf->mv_coded_count  += b->vp_coded_mv[idx] * count;
        sf->mv_length       += mv_len * count;
        sf->mv_x_length     += mv_x * count;
        sf->mv_y_length     += mv_y * count;
        sf->mv_sum_sqr      += SQR(mv_len) * scount;
        sf->mv_x_sum_sqr    += SQR(mv_x) * scount;
        sf->mv_y_sum_sqr    += SQR(mv_y) * scount;
        sf->mv_diff_sum_sqr += SQR(mvd_len) * scount;
        sf->mv_length_diff  += mvd_len * count;
    }

    if (!b->skip)
        sf->mb_mv_count += count;
}

/**
 * Distance from the current frame to the reference of the current block, in
 * frame durations, as in BlockMVStatsVP9() of the legacy parser.
 *
 * Replicated legacy behavior:
 * - b->ref[0] (LAST/GOLDEN/ALTREF) is used directly as the index into the
 *   reference slots, without the mapping through refidx[]
 * - timestamps are those of the packets (see vp_legacy_pts in vp9.c), and the
 *   division is done in float
 */
static double vp_legacy_frame_distance(const VP9Context *s, const VP9Block *b,
                                       const SharedFrameInfo *sf)
{
    const AVFrame *ref = s->s.refs[b->ref[0]].f;
    const AVFrameSideData *sd;
    int64_t ref_pts = AV_NOPTS_VALUE;
    float duration = s->s.frames[CUR_FRAME].tf.f->duration;
    float dist;

    if (duration == 0)
        return 1.0;
    if (ref && (sd = av_frame_get_side_data(ref, AV_FRAME_DATA_VIDEOPARSER_INFO)))
        ref_pts = ((const SharedFrameInfo *)sd->data)->pts;
    // The legacy parser subtracts with wraparound
    dist = (float)(int64_t)((uint64_t)sf->pts - (uint64_t)ref_pts) / duration;
    return FFMAX(1.0f, dist);
}

void ff_vp9_vp_legacy_block_mv_stats(VP9TileData *td)
{
    const VP9Context *s = td->s;
    const VP9Block *b = td->b;
    SharedFrameInfo *sf;
    int count = td->vp_blk_cnt4x4;
    double dist;

    td->vp_blk_cnt4x4 = 0;
    if (s->s.h.keyframe || s->s.h.intraonly || b->intra)
        return;

    sf = videoparser_get_shared_frame_info(s->s.frames[CUR_FRAME].tf.f);
    if (!sf)
        return;
    dist = vp_legacy_frame_distance(s, b, sf);

    if (b->bs > BS_8x8) {
        vp_legacy_process_mv(sf, b, 0, 1, dist);
        if (b->bs != BS_8x4)
            vp_legacy_process_mv(sf, b, 1, 1, dist);
        if (b->bs != BS_4x8) {
            vp_legacy_process_mv(sf, b, 2, 1, dist);
            if (b->bs != BS_8x4)
                vp_legacy_process_mv(sf, b, 3, 1, dist);
        }
    } else {
        vp_legacy_process_mv(sf, b, 0, count, dist);
    }
}
#endif

static av_always_inline void clamp_mv(VP9mv *dst, const VP9mv *src,
                                      VP9TileData *td)
{
    dst->x = av_clip(src->x, td->min_mv.x, td->max_mv.x);
    dst->y = av_clip(src->y, td->min_mv.y, td->max_mv.y);
}

static void find_ref_mvs(VP9TileData *td,
                         VP9mv *pmv, int ref, int z, int idx, int sb)
{
    static const int8_t mv_ref_blk_off[N_BS_SIZES][8][2] = {
        [BS_64x64] = { {  3, -1 }, { -1,  3 }, {  4, -1 }, { -1,  4 },
                       { -1, -1 }, {  0, -1 }, { -1,  0 }, {  6, -1 } },
        [BS_64x32] = { {  0, -1 }, { -1,  0 }, {  4, -1 }, { -1,  2 },
                       { -1, -1 }, {  0, -3 }, { -3,  0 }, {  2, -1 } },
        [BS_32x64] = { { -1,  0 }, {  0, -1 }, { -1,  4 }, {  2, -1 },
                       { -1, -1 }, { -3,  0 }, {  0, -3 }, { -1,  2 } },
        [BS_32x32] = { {  1, -1 }, { -1,  1 }, {  2, -1 }, { -1,  2 },
                       { -1, -1 }, {  0, -3 }, { -3,  0 }, { -3, -3 } },
        [BS_32x16] = { {  0, -1 }, { -1,  0 }, {  2, -1 }, { -1, -1 },
                       { -1,  1 }, {  0, -3 }, { -3,  0 }, { -3, -3 } },
        [BS_16x32] = { { -1,  0 }, {  0, -1 }, { -1,  2 }, { -1, -1 },
                       {  1, -1 }, { -3,  0 }, {  0, -3 }, { -3, -3 } },
        [BS_16x16] = { {  0, -1 }, { -1,  0 }, {  1, -1 }, { -1,  1 },
                       { -1, -1 }, {  0, -3 }, { -3,  0 }, { -3, -3 } },
        [BS_16x8]  = { {  0, -1 }, { -1,  0 }, {  1, -1 }, { -1, -1 },
                       {  0, -2 }, { -2,  0 }, { -2, -1 }, { -1, -2 } },
        [BS_8x16]  = { { -1,  0 }, {  0, -1 }, { -1,  1 }, { -1, -1 },
                       { -2,  0 }, {  0, -2 }, { -1, -2 }, { -2, -1 } },
        [BS_8x8]   = { {  0, -1 }, { -1,  0 }, { -1, -1 }, {  0, -2 },
                       { -2,  0 }, { -1, -2 }, { -2, -1 }, { -2, -2 } },
        [BS_8x4]   = { {  0, -1 }, { -1,  0 }, { -1, -1 }, {  0, -2 },
                       { -2,  0 }, { -1, -2 }, { -2, -1 }, { -2, -2 } },
        [BS_4x8]   = { {  0, -1 }, { -1,  0 }, { -1, -1 }, {  0, -2 },
                       { -2,  0 }, { -1, -2 }, { -2, -1 }, { -2, -2 } },
        [BS_4x4]   = { {  0, -1 }, { -1,  0 }, { -1, -1 }, {  0, -2 },
                       { -2,  0 }, { -1, -2 }, { -2, -1 }, { -2, -2 } },
    };
    const VP9Context *s = td->s;
    VP9Block *b = td->b;
    int row = td->row, col = td->col, row7 = td->row7;
    const int8_t (*p)[2] = mv_ref_blk_off[b->bs];
#define INVALID_MV 0x80008000U
    uint32_t mem = INVALID_MV, mem_sub8x8 = INVALID_MV;
    int i;

#define RETURN_DIRECT_MV(mv)                    \
    do {                                        \
        uint32_t m = AV_RN32A(&mv);             \
        if (!idx) {                             \
            AV_WN32A(pmv, m);                   \
            return;                             \
        } else if (mem == INVALID_MV) {         \
            mem = m;                            \
        } else if (m != mem) {                  \
            AV_WN32A(pmv, m);                   \
            return;                             \
        }                                       \
    } while (0)

    if (sb >= 0) {
        if (sb == 2 || sb == 1) {
            RETURN_DIRECT_MV(b->mv[0][z]);
        } else if (sb == 3) {
            RETURN_DIRECT_MV(b->mv[2][z]);
            RETURN_DIRECT_MV(b->mv[1][z]);
            RETURN_DIRECT_MV(b->mv[0][z]);
        }

#define RETURN_MV(mv)                                                  \
    do {                                                               \
        if (sb > 0) {                                                  \
            VP9mv tmp;                                                 \
            uint32_t m;                                                \
            av_assert2(idx == 1);                                      \
            av_assert2(mem != INVALID_MV);                             \
            if (mem_sub8x8 == INVALID_MV) {                            \
                clamp_mv(&tmp, &mv, td);                               \
                m = AV_RN32A(&tmp);                                    \
                if (m != mem) {                                        \
                    AV_WN32A(pmv, m);                                  \
                    return;                                            \
                }                                                      \
                mem_sub8x8 = AV_RN32A(&mv);                            \
            } else if (mem_sub8x8 != AV_RN32A(&mv)) {                  \
                clamp_mv(&tmp, &mv, td);                               \
                m = AV_RN32A(&tmp);                                    \
                if (m != mem) {                                        \
                    AV_WN32A(pmv, m);                                  \
                } else {                                               \
                    /* BUG I'm pretty sure this isn't the intention */ \
                    AV_WN32A(pmv, 0);                                  \
                }                                                      \
                return;                                                \
            }                                                          \
        } else {                                                       \
            uint32_t m = AV_RN32A(&mv);                                \
            if (!idx) {                                                \
                clamp_mv(pmv, &mv, td);                                \
                return;                                                \
            } else if (mem == INVALID_MV) {                            \
                mem = m;                                               \
            } else if (m != mem) {                                     \
                clamp_mv(pmv, &mv, td);                                \
                return;                                                \
            }                                                          \
        }                                                              \
    } while (0)

        if (row > 0) {
            VP9mvrefPair *mv = &s->s.frames[CUR_FRAME].mv[(row - 1) * s->sb_cols * 8 + col];
            if (mv->ref[0] == ref)
                RETURN_MV(s->above_mv_ctx[2 * col + (sb & 1)][0]);
            else if (mv->ref[1] == ref)
                RETURN_MV(s->above_mv_ctx[2 * col + (sb & 1)][1]);
        }
        if (col > td->tile_col_start) {
            VP9mvrefPair *mv = &s->s.frames[CUR_FRAME].mv[row * s->sb_cols * 8 + col - 1];
            if (mv->ref[0] == ref)
                RETURN_MV(td->left_mv_ctx[2 * row7 + (sb >> 1)][0]);
            else if (mv->ref[1] == ref)
                RETURN_MV(td->left_mv_ctx[2 * row7 + (sb >> 1)][1]);
        }
        i = 2;
    } else {
        i = 0;
    }

    // previously coded MVs in this neighborhood, using same reference frame
    for (; i < 8; i++) {
        int c = p[i][0] + col, r = p[i][1] + row;

        if (c >= td->tile_col_start && c < s->cols &&
            r >= 0 && r < s->rows) {
            VP9mvrefPair *mv = &s->s.frames[CUR_FRAME].mv[r * s->sb_cols * 8 + c];

            if (mv->ref[0] == ref)
                RETURN_MV(mv->mv[0]);
            else if (mv->ref[1] == ref)
                RETURN_MV(mv->mv[1]);
        }
    }

    // MV at this position in previous frame, using same reference frame
    if (s->s.h.use_last_frame_mvs) {
        VP9mvrefPair *mv = &s->s.frames[REF_FRAME_MVPAIR].mv[row * s->sb_cols * 8 + col];

        if (!s->s.frames[REF_FRAME_MVPAIR].uses_2pass)
            ff_progress_frame_await(&s->s.frames[REF_FRAME_MVPAIR].tf, row >> 3);
        if (mv->ref[0] == ref)
            RETURN_MV(mv->mv[0]);
        else if (mv->ref[1] == ref)
            RETURN_MV(mv->mv[1]);
    }

#define RETURN_SCALE_MV(mv, scale)              \
    do {                                        \
        if (scale) {                            \
            VP9mv mv_temp = { -mv.x, -mv.y };   \
            RETURN_MV(mv_temp);                 \
        } else {                                \
            RETURN_MV(mv);                      \
        }                                       \
    } while (0)

    // previously coded MVs in this neighborhood, using different reference frame
    for (i = 0; i < 8; i++) {
        int c = p[i][0] + col, r = p[i][1] + row;

        if (c >= td->tile_col_start && c < s->cols && r >= 0 && r < s->rows) {
            VP9mvrefPair *mv = &s->s.frames[CUR_FRAME].mv[r * s->sb_cols * 8 + c];

            if (mv->ref[0] != ref && mv->ref[0] >= 0)
                RETURN_SCALE_MV(mv->mv[0],
                                s->s.h.signbias[mv->ref[0]] != s->s.h.signbias[ref]);
            if (mv->ref[1] != ref && mv->ref[1] >= 0 &&
                // BUG - libvpx has this condition regardless of whether
                // we used the first ref MV and pre-scaling
                AV_RN32A(&mv->mv[0]) != AV_RN32A(&mv->mv[1])) {
                RETURN_SCALE_MV(mv->mv[1], s->s.h.signbias[mv->ref[1]] != s->s.h.signbias[ref]);
            }
        }
    }

    // MV at this position in previous frame, using different reference frame
    if (s->s.h.use_last_frame_mvs) {
        VP9mvrefPair *mv = &s->s.frames[REF_FRAME_MVPAIR].mv[row * s->sb_cols * 8 + col];

        // no need to await_progress, because we already did that above
        if (mv->ref[0] != ref && mv->ref[0] >= 0)
            RETURN_SCALE_MV(mv->mv[0], s->s.h.signbias[mv->ref[0]] != s->s.h.signbias[ref]);
        if (mv->ref[1] != ref && mv->ref[1] >= 0 &&
            // BUG - libvpx has this condition regardless of whether
            // we used the first ref MV and pre-scaling
            AV_RN32A(&mv->mv[0]) != AV_RN32A(&mv->mv[1])) {
            RETURN_SCALE_MV(mv->mv[1], s->s.h.signbias[mv->ref[1]] != s->s.h.signbias[ref]);
        }
    }

    AV_ZERO32(pmv);
    clamp_mv(pmv, pmv, td);
#undef INVALID_MV
#undef RETURN_MV
#undef RETURN_SCALE_MV
}

static av_always_inline int read_mv_component(VP9TileData *td, int idx, int hp)
{
    const VP9Context *s = td->s;
    int bit, sign = vpx_rac_get_prob(td->c, s->prob.p.mv_comp[idx].sign);
    int n, c = vp89_rac_get_tree(td->c, ff_vp9_mv_class_tree,
                                 s->prob.p.mv_comp[idx].classes);

    td->counts.mv_comp[idx].sign[sign]++;
    td->counts.mv_comp[idx].classes[c]++;
    if (c) {
        int m;

        for (n = 0, m = 0; m < c; m++) {
            bit = vpx_rac_get_prob(td->c, s->prob.p.mv_comp[idx].bits[m]);
            n |= bit << m;
            td->counts.mv_comp[idx].bits[m][bit]++;
        }
        n <<= 3;
        bit = vp89_rac_get_tree(td->c, ff_vp9_mv_fp_tree,
                                s->prob.p.mv_comp[idx].fp);
        n  |= bit << 1;
        td->counts.mv_comp[idx].fp[bit]++;
        if (hp) {
            bit = vpx_rac_get_prob(td->c, s->prob.p.mv_comp[idx].hp);
            td->counts.mv_comp[idx].hp[bit]++;
            n |= bit;
        } else {
            n |= 1;
            // bug in libvpx - we count for bw entropy purposes even if the
            // bit wasn't coded
            td->counts.mv_comp[idx].hp[1]++;
        }
        n += 8 << c;
    } else {
        n = vpx_rac_get_prob(td->c, s->prob.p.mv_comp[idx].class0);
        td->counts.mv_comp[idx].class0[n]++;
        bit = vp89_rac_get_tree(td->c, ff_vp9_mv_fp_tree,
                                s->prob.p.mv_comp[idx].class0_fp[n]);
        td->counts.mv_comp[idx].class0_fp[n][bit]++;
        n = (n << 3) | (bit << 1);
        if (hp) {
            bit = vpx_rac_get_prob(td->c, s->prob.p.mv_comp[idx].class0_hp);
            td->counts.mv_comp[idx].class0_hp[bit]++;
            n |= bit;
        } else {
            n |= 1;
            // bug in libvpx - we count for bw entropy purposes even if the
            // bit wasn't coded
            td->counts.mv_comp[idx].class0_hp[1]++;
        }
    }

    return sign ? -(n + 1) : (n + 1);
}

void ff_vp9_fill_mv(VP9TileData *td, VP9mv *mv, int mode, int sb)
{
    const VP9Context *s = td->s;
    VP9Block *b = td->b;
    // videoparser
    SharedFrameInfo *sf = videoparser_get_shared_frame_info(s->s.frames[CUR_FRAME].tf.f);
    int mvd_x = 0, mvd_y = 0;  // videoparser: coded MVD (sum over both references)
    int coded_mv_cnt = 0;      // videoparser: number of non-zero MV joints
#if VP_MV_POC_NORMALIZATION
    int vp_idx = sb < 0 ? 0 : sb;

    // videoparser: legacy mode only uses the MVD of the first reference
    AV_ZERO32(&b->vp_mvd[vp_idx]);
#endif

    if (mode == ZEROMV) {
        AV_ZERO32(&mv[0]);
        AV_ZERO32(&mv[1]);
    } else {
        int hp;
        int mvd_comp;  // videoparser: temporary for MVD component

        // FIXME cache this value and reuse for other subblocks
        find_ref_mvs(td, &mv[0], b->ref[0], 0, mode == NEARMV,
                     mode == NEWMV ? -1 : sb);
        // FIXME maybe move this code into find_ref_mvs()
        if ((mode == NEWMV || sb == -1) &&
            !(hp = s->s.h.highprecisionmvs &&
              abs(mv[0].x) < 64 && abs(mv[0].y) < 64)) {
            if (mv[0].y & 1) {
                if (mv[0].y < 0)
                    mv[0].y++;
                else
                    mv[0].y--;
            }
            if (mv[0].x & 1) {
                if (mv[0].x < 0)
                    mv[0].x++;
                else
                    mv[0].x--;
            }
        }
        if (mode == NEWMV) {
            enum MVJoint j;
            td->c->bit_count = 0; // videoparser: reset before MV decoding
            j = vp89_rac_get_tree(td->c, ff_vp9_mv_joint_tree,
                                               s->prob.p.mv_joint);

            td->counts.mv_joint[j]++;
            // videoparser: count non-zero MV joints
            if (j != MV_JOINT_ZERO) {
                coded_mv_cnt++;
            }
            if (j >= MV_JOINT_V) {
                mvd_comp = read_mv_component(td, 0, hp);
                mv[0].y += mvd_comp;
                mvd_y += mvd_comp;  // videoparser: accumulate MVD
            }
            if (j & 1) {
                mvd_comp = read_mv_component(td, 1, hp);
                mv[0].x += mvd_comp;
                mvd_x += mvd_comp;  // videoparser: accumulate MVD
            }
            // videoparser: accumulate motion bits
            sf->motion_bit_count += td->c->bit_count;
#if VP_MV_POC_NORMALIZATION
            b->vp_mvd[vp_idx].x = mvd_x;
            b->vp_mvd[vp_idx].y = mvd_y;
#else
            sf->mv_coded_count++;
#endif
        }

        if (b->comp) {
            // FIXME cache this value and reuse for other subblocks
            find_ref_mvs(td, &mv[1], b->ref[1], 1, mode == NEARMV,
                         mode == NEWMV ? -1 : sb);
            if ((mode == NEWMV || sb == -1) &&
                !(hp = s->s.h.highprecisionmvs &&
                  abs(mv[1].x) < 64 && abs(mv[1].y) < 64)) {
                if (mv[1].y & 1) {
                    if (mv[1].y < 0)
                        mv[1].y++;
                    else
                        mv[1].y--;
                }
                if (mv[1].x & 1) {
                    if (mv[1].x < 0)
                        mv[1].x++;
                    else
                        mv[1].x--;
                }
            }
            if (mode == NEWMV) {
                enum MVJoint j;
                td->c->bit_count = 0; // videoparser: reset before MV decoding
                j = vp89_rac_get_tree(td->c, ff_vp9_mv_joint_tree,
                                                   s->prob.p.mv_joint);

                td->counts.mv_joint[j]++;
                // videoparser: count non-zero MV joints
                if (j != MV_JOINT_ZERO) {
                    coded_mv_cnt++;
                }
                if (j >= MV_JOINT_V) {
                    mvd_comp = read_mv_component(td, 0, hp);
                    mv[1].y += mvd_comp;
                    mvd_y += mvd_comp;  // videoparser: accumulate MVD
                }
                if (j & 1) {
                    mvd_comp = read_mv_component(td, 1, hp);
                    mv[1].x += mvd_comp;
                    mvd_x += mvd_comp;  // videoparser: accumulate MVD
                }
                // videoparser: accumulate motion bits
                sf->motion_bit_count += td->c->bit_count;
#if !VP_MV_POC_NORMALIZATION
                sf->mv_coded_count++;
#endif
            }
        }

#if !VP_MV_POC_NORMALIZATION
        // videoparser: accumulate MV statistics for inter blocks
        mv_statistics_vp9(sf, mv, mvd_x, mvd_y, mode == NEWMV);
#endif

        // videoparser: mark the block as having a coded motion vector difference
        if (coded_mv_cnt)
            b->vp_mvd_coded = 1;
    }
#if VP_MV_POC_NORMALIZATION
    // videoparser: added to the statistics in ff_vp9_vp_legacy_block_mv_stats()
    b->vp_coded_mv[vp_idx] = coded_mv_cnt;
#endif
}
