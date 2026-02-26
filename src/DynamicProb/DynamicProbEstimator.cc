#include "DynamicProb/DynamicProbEstimator.h"
#include "DynamicProb/LKFlowUtil.h"
#include "Frame.h"
#include "MapPoint.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <cmath>
#include <algorithm>
#include <cstdlib>
#include <string>
#include <chrono>

namespace ORB_SLAM3 {

static inline float SampleBilinearFloat(const cv::Mat &m, float x, float y, float defval = 0.5f)
{
    if (m.empty() || m.type() != CV_32FC1)
        return defval;
    const int rows = m.rows;
    const int cols = m.cols;
    if (x < 0.f || y < 0.f || x > cols - 1.f || y > rows - 1.f)
        return defval;
    const int x0 = static_cast<int>(x);
    const int y0 = static_cast<int>(y);
    const int x1 = std::min(x0 + 1, cols - 1);
    const int y1 = std::min(y0 + 1, rows - 1);
    const float dx = x - static_cast<float>(x0);
    const float dy = y - static_cast<float>(y0);

    const float *r0 = m.ptr<float>(y0);
    const float *r1 = m.ptr<float>(y1);
    const float p00 = r0[x0];
    const float p10 = r0[x1];
    const float p01 = r1[x0];
    const float p11 = r1[x1];
    const float p0 = p00 * (1.0f - dx) + p10 * dx;
    const float p1 = p01 * (1.0f - dx) + p11 * dx;
    return p0 * (1.0f - dy) + p1 * dy;
}

DynamicProbEstimator::DynamicProbEstimator(const DynamicProbParams &params)
    : params_(params)
{
}

void DynamicProbEstimator::UpdateParams(const DynamicProbParams &params)
{
    params_ = params;
}

float DynamicProbEstimator::Sigmoid(float x) const
{
    return 1.0f / (1.0f + std::exp(-x));
}

float DynamicProbEstimator::ClampProb(float p) const
{
    if (p < params_.eps) return params_.eps;
    if (p > 1.0f - params_.eps) return 1.0f - params_.eps;
    return p;
}

float DynamicProbEstimator::Logit(float p) const
{
    const float pc = ClampProb(p);
    return std::log(pc / (1.0f - pc));
}

float DynamicProbEstimator::ClassPriorById(int class_id) const
{
    if (class_id >= 0 && class_id < static_cast<int>(params_.class_priors_by_id.size()))
    {
        return params_.class_priors_by_id[class_id];
    }
    return params_.p_bg;
}

void DynamicProbEstimator::ComputeSemanticMaps(const cv::Mat &instance_id_mask,
                                               const std::vector<int> &class_ids,
                                               const std::vector<std::string> &class_names,
                                               const std::vector<float> &scores,
                                               cv::Mat &sem_prob_map,
                                               std::vector<float> &inst_sem_prior,
                                               bool &sem_available)
{
    sem_available = false;
    if (instance_id_mask.empty() || instance_id_mask.type() != CV_32SC1 || class_ids.empty())
    {
        sem_prob_map = cv::Mat();
        inst_sem_prior.clear();
        return;
    }

    const int rows = instance_id_mask.rows;
    const int cols = instance_id_mask.cols;

    inst_sem_prior.assign(class_ids.size() + 1, params_.p_bg);
    std::vector<float> inst_score(class_ids.size() + 1, 1.0f);
    for (size_t i = 0; i < class_ids.size(); ++i)
    {
        const int inst_id = static_cast<int>(i) + 1;
        const int cid = class_ids[i];
        float pcls = params_.p_bg;
        if (cid >= 0)
            pcls = ClassPriorById(cid);
        if ((pcls <= params_.p_bg) && i < class_names.size())
        {
            const auto it = params_.class_priors_by_name.find(class_names[i]);
            if (it != params_.class_priors_by_name.end())
                pcls = it->second;
        }
        inst_sem_prior[inst_id] = pcls;
        if (i < scores.size())
            inst_score[inst_id] = std::max(0.0f, std::min(1.0f, scores[i]));
    }

    cv::Mat dyn_mask(rows, cols, CV_8UC1, cv::Scalar(0));
    const int *id_ptr = instance_id_mask.ptr<int>(0);
    uchar *m_ptr = dyn_mask.ptr<uchar>(0);
    const int total = rows * cols;
    for (int i = 0; i < total; ++i)
    {
        const int id = id_ptr[i];
        if (id > 0 && id < static_cast<int>(inst_sem_prior.size()) && inst_sem_prior[id] > params_.p_bg)
            m_ptr[i] = 255;
    }

    if (cv::countNonZero(dyn_mask) == 0)
    {
        sem_prob_map = cv::Mat(rows, cols, CV_32FC1, cv::Scalar(params_.p_bg));
        sem_available = false;
        return;
    }

    sem_available = true;

    cv::Mat edge;
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(dyn_mask, edge, cv::MORPH_GRADIENT, kernel);
    cv::Mat inv_edge;
    cv::bitwise_not(edge, inv_edge);

    cv::Mat dist;
    cv::distanceTransform(inv_edge, dist, cv::DIST_L2, 3);

    sem_prob_map = cv::Mat(rows, cols, CV_32FC1, cv::Scalar(params_.p_bg));

    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range) {
        for (int y = range.start; y < range.end; ++y)
        {
            const int *id_row = instance_id_mask.ptr<int>(y);
            const float *dist_row = dist.ptr<float>(y);
            float *p_row = sem_prob_map.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
            {
                const int id = id_row[x];
                if (id > 0 && id < static_cast<int>(inst_sem_prior.size()))
                {
                    const float pcls = inst_sem_prior[id];
                    if (pcls > params_.p_bg)
                    {
                        const float p_mask = Sigmoid(params_.a_bd * dist_row[x]);
                        float p_sem = params_.p_bg + p_mask * (pcls - params_.p_bg);
                        const float s = std::pow(inst_score[id], params_.alpha_score);
                        p_sem = ClampProb(params_.p_bg + s * (p_sem - params_.p_bg));
                        p_row[x] = p_sem;
                    }
                }
            }
        }
    });
}

void DynamicProbEstimator::ComputeResidualMap(const cv::Mat &residual,
                                              const cv::Mat &valid_mask,
                                              float out_thr,
                                              cv::Mat &res_prob_map,
                                              bool &res_available)
{
    res_available = false;
    if (residual.empty() || residual.type() != CV_32FC1)
    {
        res_prob_map = cv::Mat();
        return;
    }

    const int rows = residual.rows;
    const int cols = residual.cols;
    res_prob_map = cv::Mat(rows, cols, CV_32FC1, cv::Scalar(0.5f));

    const float thr = (out_thr > 0.0f) ? out_thr : params_.tau_r;
    const float sr = std::max(params_.sr_min, params_.sr_ratio * thr);

    res_available = true;

    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range) {
        for (int y = range.start; y < range.end; ++y)
        {
            const float *r_row = residual.ptr<float>(y);
            float *p_row = res_prob_map.ptr<float>(y);
            const uchar *v_row = valid_mask.empty() ? nullptr : valid_mask.ptr<uchar>(y);
            for (int x = 0; x < cols; ++x)
            {
                if (v_row && v_row[x] == 0)
                {
                    p_row[x] = 0.5f;
                    continue;
                }
                const float r = r_row[x];
                const float p = Sigmoid((r - thr) / sr);
                p_row[x] = ClampProb(p);
            }
        }
    });
}

bool DynamicProbEstimator::ComputeEpipolar(const cv::Mat &prev_gray,
                                           const cv::Mat &cur_gray,
                                           const std::vector<cv::KeyPoint> &kps,
                                           std::vector<float> &p_epi,
                                           std::vector<float> &d_epi,
                                           int &f_inliers)
{
    p_epi.assign(kps.size(), 0.5f);
    d_epi.assign(kps.size(), 0.0f);
    f_inliers = 0;

    if (prev_gray.empty() || cur_gray.empty())
        return false;

    std::vector<cv::Point2f> pts_cur;
    pts_cur.reserve(kps.size());
    for (const auto &kp : kps)
        pts_cur.push_back(kp.pt);

    std::vector<cv::Point2f> pts_prev;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(cur_gray, prev_gray, pts_cur, pts_prev, status, err, cv::Size(21,21), 3);

    std::vector<cv::Point2f> F_prev;
    std::vector<cv::Point2f> F_cur;
    std::vector<int> idx_map;

    F_prev.reserve(pts_cur.size());
    F_cur.reserve(pts_cur.size());
    idx_map.reserve(pts_cur.size());

    for (size_t i = 0; i < pts_cur.size(); ++i)
    {
        if (!status[i]) continue;
        F_prev.push_back(pts_prev[i]);
        F_cur.push_back(pts_cur[i]);
        idx_map.push_back(static_cast<int>(i));
    }

    if (F_prev.size() < static_cast<size_t>(params_.f_inlier_min))
        return false;

    // subsample if too many
    if (F_prev.size() > static_cast<size_t>(params_.f_max_samples))
    {
        const size_t step = F_prev.size() / params_.f_max_samples + 1;
        std::vector<cv::Point2f> F_prev_sub, F_cur_sub;
        std::vector<int> idx_sub;
        for (size_t i = 0; i < F_prev.size(); i += step)
        {
            F_prev_sub.push_back(F_prev[i]);
            F_cur_sub.push_back(F_cur[i]);
            idx_sub.push_back(idx_map[i]);
        }
        F_prev.swap(F_prev_sub);
        F_cur.swap(F_cur_sub);
        idx_map.swap(idx_sub);
    }

    cv::Mat inlier_mask;
    cv::Mat F = cv::findFundamentalMat(F_prev, F_cur, cv::FM_RANSAC, 1.0, 0.99, inlier_mask);
    if (F.empty())
        return false;

    f_inliers = 0;
    for (int i = 0; i < inlier_mask.rows; ++i)
        if (inlier_mask.at<uchar>(i))
            f_inliers++;

    if (f_inliers < params_.f_inlier_min)
        return false;

    // compute per-feature epipolar distance and probability
    cv::Mat Fd;
    F.convertTo(Fd, CV_64F);

    for (size_t i = 0; i < idx_map.size(); ++i)
    {
        const int idx = idx_map[i];
        const cv::Point2f &u_prev = F_prev[i];
        const cv::Point2f &u_cur = F_cur[i];

        const double x = u_prev.x;
        const double y = u_prev.y;
        const double xp = u_cur.x;
        const double yp = u_cur.y;

        const double l0 = Fd.at<double>(0,0)*x + Fd.at<double>(0,1)*y + Fd.at<double>(0,2);
        const double l1 = Fd.at<double>(1,0)*x + Fd.at<double>(1,1)*y + Fd.at<double>(1,2);
        const double l2 = Fd.at<double>(2,0)*x + Fd.at<double>(2,1)*y + Fd.at<double>(2,2);

        const double num = std::abs(xp*l0 + yp*l1 + l2);
        const double den = std::sqrt(l0*l0 + l1*l1) + 1e-9;
        const double d = num / den;

        const float p = 1.0f - std::exp(-static_cast<float>(d*d) / (2.0f * params_.sigma_epi * params_.sigma_epi));
        p_epi[idx] = ClampProb(p);
        d_epi[idx] = static_cast<float>(d);
    }

    return true;
}

void DynamicProbEstimator::ComputeForFrame(Frame &frame,
                                           const DynamicProbInputs &in,
                                           cv::Mat *out_prob_map,
                                           DynamicProbStats *stats,
                                           cv::Mat *out_sem_prob_map)
{
    const int N = frame.N;
    if (N <= 0)
        return;

    // initialize vectors
    frame.mvDynProb.assign(N, 0.5f);
    frame.mvStaticWeight.assign(N, 0.5f);
    frame.mvbDynOutlier.assign(N, false);

    cv::Mat sem_map, res_map;
    std::vector<float> inst_sem_prior;
    bool sem_available = false;
    bool res_available = false;

    // Use cached sem_prob_map if provided (non-stride frames), skip expensive recomputation
    if (!in.cached_sem_prob_map.empty())
    {
        sem_map = in.cached_sem_prob_map;
        sem_available = true;
    }
    else
    {
        ComputeSemanticMaps(in.instance_id_mask, in.class_ids, in.class_names, in.scores, sem_map, inst_sem_prior, sem_available);
    }
    ComputeResidualMap(in.residual, in.valid_mask, in.out_thr, res_map, res_available);

    std::vector<float> p_epi;
    std::vector<float> d_epi;
    int f_inliers = 0;
    double epi_ms = 0.0;
    bool epi_available = false;
    {
        const auto t0 = std::chrono::steady_clock::now();
        bool epi_available_local = ComputeEpipolar(in.prev_gray, in.cur_gray, frame.mvKeysUn, p_epi, d_epi, f_inliers);
        const auto t1 = std::chrono::steady_clock::now();
        epi_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(t1 - t0).count();
        if (!epi_available_local)
        {
            p_epi.assign(frame.mvKeysUn.size(), 0.5f);
            d_epi.assign(frame.mvKeysUn.size(), 0.0f);
        }
        epi_available = epi_available_local;
    }

    // Build propagated prior map — three-branch warp
    cv::Mat prior_map;
    enum WarpMode { WARP_FFN, WARP_LK, WARP_CLONE } warp_mode = WARP_CLONE;
    int lk_tracked = 0, lk_inliers = 0;

    if (!in.prob_prev.empty())
    {
        if (!in.flow_prev_to_cur.empty())
        {
            // Branch A: full-res FFN warp
            WarpProbability(in.prob_prev, in.flow_prev_to_cur, prior_map, true);
            DecayProbability(prior_map, params_.warp_decay);
            warp_mode = WARP_FFN;
        }
        else if (!in.is_stride_frame && !in.prev_gray.empty() && !in.cur_gray.empty())
        {
            // Branch B: intermediate frame — LK sparse→dense at low-res
            LKFlowResult lk = ComputeLKDenseFlowLR(in.prev_gray, in.cur_gray, 320, 240, 1200);
            lk_tracked = lk.num_tracked;
            lk_inliers = lk.num_inliers;
            if (lk.ok)
            {
                // Downsample prob_prev to low-res
                cv::Mat prob_lr;
                cv::resize(in.prob_prev, prob_lr, cv::Size(320, 240), 0, 0, cv::INTER_LINEAR);
                // Warp at low-res
                cv::Mat warped_lr;
                WarpProbability(prob_lr, lk.flow_lr, warped_lr, true);
                DecayProbability(warped_lr, params_.warp_decay);
                // Upsample back to full-res
                cv::resize(warped_lr, prior_map, in.prob_prev.size(), 0, 0, cv::INTER_LINEAR);
                warp_mode = WARP_LK;
            }
            else
            {
                // LK failed — fallback to clone
                prior_map = in.prob_prev.clone();
                DecayProbability(prior_map, params_.warp_decay);
                warp_mode = WARP_CLONE;
            }
        }
        else
        {
            // Branch C: fallback clone + decay
            prior_map = in.prob_prev.clone();
            DecayProbability(prior_map, params_.warp_decay);
            warp_mode = WARP_CLONE;
        }

        if (!in.cur_gray.empty() && prior_map.size() != in.cur_gray.size())
            cv::resize(prior_map, prior_map, in.cur_gray.size(), 0, 0, cv::INTER_LINEAR);
    }

    int N_sem = 0, N_res = 0, N_epi = 0;

    // Precompute residual threshold
    float thr = (in.out_thr > 0.0f) ? in.out_thr : params_.tau_r;

    // Per-feature gather and counts
    const uchar *valid_ptr0 = (!in.valid_mask.empty() && in.valid_mask.type() == CV_8UC1) ? in.valid_mask.ptr<uchar>(0) : nullptr;
    const int valid_cols = (!in.valid_mask.empty() ? in.valid_mask.cols : 0);
    const int valid_rows = (!in.valid_mask.empty() ? in.valid_mask.rows : 0);

    for (int i = 0; i < N; ++i)
    {
        const cv::Point2f &pt = frame.mvKeysUn[i].pt;
        const int x = static_cast<int>(pt.x);
        const int y = static_cast<int>(pt.y);

        float p_sem = params_.p_bg;
        float p_res = 0.5f;
        float p_ep = 0.5f;

        if (sem_available && !sem_map.empty())
        {
            if (x >= 0 && y >= 0 && x < sem_map.cols && y < sem_map.rows)
            {
                p_sem = sem_map.ptr<float>(y)[x];
                if (p_sem > 0.5f) N_sem++;
            }
        }

        if (res_available && !res_map.empty())
        {
            if (x >= 0 && y >= 0 && x < res_map.cols && y < res_map.rows)
            {
                p_res = res_map.ptr<float>(y)[x];
                if (!in.residual.empty())
                {
                    bool is_valid = true;
                    if (valid_ptr0 && x < valid_cols && y < valid_rows)
                        is_valid = (in.valid_mask.ptr<uchar>(y)[x] != 0);
                    if (is_valid)
                    {
                        const float r = in.residual.ptr<float>(y)[x];
                        if (r > thr) N_res++;
                    }
                }
            }
        }

        if (epi_available)
        {
            p_ep = p_epi[i];
            if (d_epi[i] > params_.tau_epi) N_epi++;
        }
    }

    float w_sem = 0.0f, w_res = 0.0f, w_epi = 0.0f;
    const float lw = params_.lambda_w;

    const int sem_ok = sem_available ? 1 : 0;
    const int res_ok = res_available ? 1 : 0;
    const int epi_ok = epi_available ? 1 : 0;

    if (sem_ok + res_ok + epi_ok == 0)
    {
        w_sem = 0.0f; w_res = 0.0f; w_epi = 0.0f;
    }
    else
    {
        float denom = 0.0f;
        if (sem_ok) denom += (N_sem + lw);
        if (res_ok) denom += (N_res + lw);
        if (epi_ok) denom += (N_epi + lw);

        if (sem_ok) w_sem = (N_sem + lw) / denom;
        if (res_ok) w_res = (N_res + lw) / denom;
        if (epi_ok) w_epi = (N_epi + lw) / denom;

        // Cap w_res and redistribute excess to other channels
        if (res_ok && w_res > params_.w_res_max)
        {
            const float excess = w_res - params_.w_res_max;
            w_res = params_.w_res_max;
            const float other_sum = w_sem + w_epi;
            if (other_sum > 0.0f)
            {
                w_sem += excess * (w_sem / other_sum);
                w_epi += excess * (w_epi / other_sum);
            }
        }
    }

    const int like_available = sem_ok + res_ok + epi_ok;
    const float effective_rho = (like_available > 0) ? params_.rho : 1.0f;

    float mean_dyn = 0.0f;
    int dropped = 0;

    for (int i = 0; i < N; ++i)
    {
        const cv::Point2f &pt = frame.mvKeysUn[i].pt;
        const int x = static_cast<int>(pt.x);
        const int y = static_cast<int>(pt.y);

        float p_sem = params_.p_bg;
        float p_res = 0.5f;
        float p_ep = 0.5f;

        if (sem_available && !sem_map.empty() && x >= 0 && y >= 0 && x < sem_map.cols && y < sem_map.rows)
            p_sem = sem_map.ptr<float>(y)[x];

        if (res_available && !res_map.empty() && x >= 0 && y >= 0 && x < res_map.cols && y < res_map.rows)
            p_res = res_map.ptr<float>(y)[x];

        if (epi_available)
            p_ep = p_epi[i];

        float p_prior = 0.5f;
        if (!prior_map.empty())
            p_prior = SampleBilinearFloat(prior_map, pt.x, pt.y, 0.5f);

        const float L_prior = effective_rho * Logit(p_prior);
        const float L_like = w_sem * Logit(p_sem) + w_res * Logit(p_res) + w_epi * Logit(p_ep);
        const float L_post = L_prior + L_like;
        const float p_post = ClampProb(Sigmoid(L_post));

        frame.mvDynProb[i] = p_post;
        frame.mvStaticWeight[i] = (p_post < params_.w_soft_th) ? 1.0f : (1.0f - p_post);
        frame.mvbDynOutlier[i] = (p_post > params_.tau_drop);
        if (frame.mvbDynOutlier[i]) dropped++;

        mean_dyn += p_post;

        MapPoint* pMP = frame.mvpMapPoints.size() > static_cast<size_t>(i) ? frame.mvpMapPoints[i] : nullptr;
        if (pMP && !pMP->isBad())
        {
            const char* env = std::getenv("YDM_DYN_UPDATE_MP");
            if (env && std::string(env) == "1")
                pMP->UpdateDynamicProbFromObs(p_post, params_.rho, params_.eta, params_.Lmin, params_.Lmax);
        }
    }

    mean_dyn /= std::max(1, N);

    if (out_prob_map)
    {
        if (!prior_map.empty())
        {
            if (!sem_map.empty() || !res_map.empty())
            {
                const int rows = prior_map.rows;
                const int cols = prior_map.cols;
                cv::Mat prob(rows, cols, CV_32FC1, cv::Scalar(0.5f));
                cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range){
                    for (int y = range.start; y < range.end; ++y)
                    {
                        const float *prior_row = prior_map.ptr<float>(y);
                        const float *sem_row = sem_map.empty() ? nullptr : sem_map.ptr<float>(y);
                        const float *res_row = res_map.empty() ? nullptr : res_map.ptr<float>(y);
                        float *out = prob.ptr<float>(y);
                        for (int x = 0; x < cols; ++x)
                        {
                            const float p_prior = prior_row[x];
                            const float ps = sem_row ? sem_row[x] : params_.p_bg;
                            const float pr = res_row ? res_row[x] : 0.5f;
                            const float L_prior = effective_rho * Logit(p_prior);
                            const float L_like = w_sem * Logit(ps) + w_res * Logit(pr);
                            const float L_post = L_prior + L_like;
                            out[x] = ClampProb(Sigmoid(L_post));
                        }
                    }
                });
                *out_prob_map = prob;
            }
            else
            {
                *out_prob_map = prior_map;
            }
        }
        else if (!sem_map.empty() || !res_map.empty())
        {
            const int rows = (!sem_map.empty() ? sem_map.rows : res_map.rows);
            const int cols = (!sem_map.empty() ? sem_map.cols : res_map.cols);
            cv::Mat prob(rows, cols, CV_32FC1, cv::Scalar(0.5f));
            cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range){
                for (int y = range.start; y < range.end; ++y)
                {
                    float *p_row = prob.ptr<float>(y);
                    const float *sem_row = sem_map.empty() ? nullptr : sem_map.ptr<float>(y);
                    const float *res_row = res_map.empty() ? nullptr : res_map.ptr<float>(y);
                    for (int x = 0; x < cols; ++x)
                    {
                        float ps = sem_row ? sem_row[x] : params_.p_bg;
                        float pr = res_row ? res_row[x] : 0.5f;
                        float l_obs = w_sem * Logit(ps) + w_res * Logit(pr);
                        float p = Sigmoid(l_obs);
                        p_row[x] = ClampProb(p);
                    }
                }
            });
            *out_prob_map = prob;
        }
        else
        {
            if (!in.cur_gray.empty())
                *out_prob_map = cv::Mat(in.cur_gray.size(), CV_32FC1, cv::Scalar(0.5f));
            else
                *out_prob_map = cv::Mat();
        }
    }

    // Output computed sem_prob_map for caching by caller
    if (out_sem_prob_map)
        *out_sem_prob_map = sem_map;

    if (stats)
    {
        stats->mean_p_dyn = mean_dyn;
        stats->dropped = dropped;
        stats->n_sem = N_sem;
        stats->n_res = N_res;
        stats->n_epi = N_epi;
        stats->w_sem = w_sem;
        stats->w_res = w_res;
        stats->w_epi = w_epi;
        stats->f_inliers = f_inliers;
        stats->epi_ms = epi_ms;
        stats->lk_num_tracked = lk_tracked;
        stats->lk_num_inliers = lk_inliers;

        // Compute average epipolar distance across features
        if (epi_available && !d_epi.empty())
        {
            float sum_d = 0.0f;
            for (size_t i = 0; i < d_epi.size(); ++i)
                sum_d += d_epi[i];
            stats->avg_epi_dist = sum_d / static_cast<float>(d_epi.size());
        }
        else
        {
            stats->avg_epi_dist = 0.0f;
        }
    }
}

void DynamicProbEstimator::WarpProbability(const cv::Mat &prob_prev,
                                           const cv::Mat &flow_prev_to_cur,
                                           cv::Mat &prob_warp,
                                           bool flow_is_prev_to_cur)
{
    if (prob_prev.empty() || flow_prev_to_cur.empty())
    {
        prob_warp = cv::Mat();
        return;
    }

    const int rows = prob_prev.rows;
    const int cols = prob_prev.cols;
    prob_warp = cv::Mat(rows, cols, CV_32FC1, cv::Scalar(0.5f));

    if (flow_is_prev_to_cur)
    {
        cv::Mat acc(rows, cols, CV_32FC1, cv::Scalar(0.0f));
        cv::Mat wsum(rows, cols, CV_32FC1, cv::Scalar(0.0f));

        for (int y = 0; y < rows; ++y)
        {
            const cv::Vec2f *frow = flow_prev_to_cur.ptr<cv::Vec2f>(y);
            const float *prow = prob_prev.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
            {
                const float fx = frow[x][0];
                const float fy = frow[x][1];
                const float cx = static_cast<float>(x) + fx;
                const float cy = static_cast<float>(y) + fy;
                if (cx < 0.f || cy < 0.f || cx > cols - 1.f || cy > rows - 1.f)
                    continue;

                const int x0 = static_cast<int>(cx);
                const int y0 = static_cast<int>(cy);
                const int x1 = std::min(x0 + 1, cols - 1);
                const int y1 = std::min(y0 + 1, rows - 1);
                const float dx = cx - x0;
                const float dy = cy - y0;

                const float w00 = (1.0f - dx) * (1.0f - dy);
                const float w10 = dx * (1.0f - dy);
                const float w01 = (1.0f - dx) * dy;
                const float w11 = dx * dy;

                const float p = prow[x];
                acc.ptr<float>(y0)[x0] += p * w00;
                acc.ptr<float>(y0)[x1] += p * w10;
                acc.ptr<float>(y1)[x0] += p * w01;
                acc.ptr<float>(y1)[x1] += p * w11;
                wsum.ptr<float>(y0)[x0] += w00;
                wsum.ptr<float>(y0)[x1] += w10;
                wsum.ptr<float>(y1)[x0] += w01;
                wsum.ptr<float>(y1)[x1] += w11;
            }
        }

        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range){
            for (int y = range.start; y < range.end; ++y)
            {
                float *out = prob_warp.ptr<float>(y);
                const float *a = acc.ptr<float>(y);
                const float *w = wsum.ptr<float>(y);
                for (int x = 0; x < cols; ++x)
                {
                    if (w[x] > 1e-6f)
                        out[x] = a[x] / w[x];
                }
            }
        });
    }
    else
    {
        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range &range){
            for (int y = range.start; y < range.end; ++y)
            {
                const cv::Vec2f *frow = flow_prev_to_cur.ptr<cv::Vec2f>(y);
                float *out = prob_warp.ptr<float>(y);
                for (int x = 0; x < cols; ++x)
                {
                    const float fx = frow[x][0];
                    const float fy = frow[x][1];
                    const float px = static_cast<float>(x) - fx;
                    const float py = static_cast<float>(y) - fy;
                    if (px < 0.f || py < 0.f || px > cols - 1.f || py > rows - 1.f)
                    {
                        out[x] = 0.5f;
                        continue;
                    }
                    const int x0 = static_cast<int>(px);
                    const int y0 = static_cast<int>(py);
                    const int x1 = std::min(x0 + 1, cols - 1);
                    const int y1 = std::min(y0 + 1, rows - 1);
                    const float dx = px - x0;
                    const float dy = py - y0;

                    const float p00 = prob_prev.ptr<float>(y0)[x0];
                    const float p10 = prob_prev.ptr<float>(y0)[x1];
                    const float p01 = prob_prev.ptr<float>(y1)[x0];
                    const float p11 = prob_prev.ptr<float>(y1)[x1];

                    const float p0 = p00 * (1.0f - dx) + p10 * dx;
                    const float p1 = p01 * (1.0f - dx) + p11 * dx;
                    out[x] = p0 * (1.0f - dy) + p1 * dy;
                }
            }
        });
    }
}

void DynamicProbEstimator::DecayProbability(cv::Mat &prob, float gamma)
{
    if (prob.empty()) return;
    const float p0 = 0.5f;
    cv::parallel_for_(cv::Range(0, prob.rows), [&](const cv::Range &range){
        for (int y = range.start; y < range.end; ++y)
        {
            float *row = prob.ptr<float>(y);
            for (int x = 0; x < prob.cols; ++x)
            {
                const float p = p0 + gamma * (row[x] - p0);
                row[x] = std::max(0.0f, std::min(1.0f, p));
            }
        }
    });
}

} // namespace ORB_SLAM3
