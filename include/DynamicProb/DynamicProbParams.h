#ifndef DYNAMIC_PROB_PARAMS_H
#define DYNAMIC_PROB_PARAMS_H

#include <unordered_map>
#include <string>
#include <vector>

namespace ORB_SLAM3 {

struct DynamicProbParams {
    // General
    bool enabled = true;
    float eps = 1e-3f;

    // Semantic (YOLO)
    float p_bg = 0.05f;           // background prior
    float a_bd = 0.15f;           // boundary distance slope
    float alpha_score = 1.0f;     // score exponent
    bool use_per_instance_dist = false; // optional per-instance distance transform (default false = merged)

    // Residual (flow)
    float tau_r = 1.0f;           // fallback threshold if outThr not available
    float sr_min = 0.25f;
    float sr_ratio = 0.25f;       // s_r = max(sr_min, sr_ratio * outThr)

    // Epipolar
    float sigma_epi = 1.0f;
    float tau_epi = 0.75f;
    int f_inlier_min = 50;
    int f_max_samples = 500;
    int f_every_n = 3;            // recompute F every N frames

    // Weights
    float lambda_w = 5.0f;
    float w_res_max = 1.0f;          // cap on residual weight (1.0 = no cap)

    // Hard gate
    float tau_drop = 0.7f;
    float w_min = 1e-3f;          // minimum static weight for optimization
    float w_soft_th = 0.0f;       // soft weight threshold: p_dyn < w_soft_th → weight=1.0 (no penalty)

    // MapPoint log-odds update
    float rho = 0.99f;
    float eta = 1.0f;
    float Lmin = -6.0f;
    float Lmax = 6.0f;

    // Prior propagation
    float warp_decay = 0.98f;

    // Class prior table
    // If YAML not provided, defaults will be used.
    std::unordered_map<std::string, float> class_priors_by_name;
    std::vector<float> class_priors_by_id; // optional, size = num classes
};

} // namespace ORB_SLAM3

#endif // DYNAMIC_PROB_PARAMS_H
