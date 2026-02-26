#ifndef DYNAMIC_PROB_ESTIMATOR_H
#define DYNAMIC_PROB_ESTIMATOR_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <unordered_map>
#include <string>

#include "DynamicProb/DynamicProbParams.h"

namespace ORB_SLAM3 {

class Frame;
class MapPoint;

struct DynamicProbStats {
    float mean_p_dyn = 0.0f;
    int dropped = 0;
    int n_sem = 0;
    int n_res = 0;
    int n_epi = 0;
    float w_sem = 0.0f;
    float w_res = 0.0f;
    float w_epi = 0.0f;
    int f_inliers = 0;
    double epi_ms = 0.0; // epipolar computation time (ms)
    int lk_num_tracked = 0;
    int lk_num_inliers = 0;
    float avg_epi_dist = 0.0f;
};

struct DynamicProbInputs {
    // Semantic
    cv::Mat instance_id_mask;            // CV_32SC1
    std::vector<int> class_ids;          // size N
    std::vector<std::string> class_names; // size N (optional)
    std::vector<float> scores;           // size N

    // Pre-computed semantic prob map (skip ComputeSemanticMaps if non-empty)
    cv::Mat cached_sem_prob_map;         // CV_32FC1

    // Flow residual
    cv::Mat residual;                    // CV_32FC1
    cv::Mat valid_mask;                  // CV_8UC1
    float out_thr = 0.0f;

    // Flow for warp
    cv::Mat flow_prev_to_cur;            // CV_32FC2
    cv::Mat prob_prev;                   // CV_32FC1

    // Epipolar
    cv::Mat prev_gray;                   // CV_8UC1
    cv::Mat cur_gray;                    // CV_8UC1

    // Stride info
    bool is_stride_frame = true;
};

class DynamicProbEstimator {
public:
    explicit DynamicProbEstimator(const DynamicProbParams &params);

    void UpdateParams(const DynamicProbParams &params);

    // Compute per-feature dynamic probability and optional per-pixel prob map.
    // MapPoint log-odds update is optional via env toggle.
    void ComputeForFrame(Frame &frame,
                         const DynamicProbInputs &in,
                         cv::Mat *out_prob_map,
                         DynamicProbStats *stats,
                         cv::Mat *out_sem_prob_map = nullptr);

    // Utility: warp probability map using flow (prev->cur)
        static void WarpProbability(const cv::Mat &prob_prev,
                                    const cv::Mat &flow_prev_to_cur,
                                    cv::Mat &prob_warp,
                                    bool flow_is_prev_to_cur);

    // Utility: decay prob map
    static void DecayProbability(cv::Mat &prob, float gamma);

private:
    DynamicProbParams params_;

    float ClampProb(float p) const;
    float Sigmoid(float x) const;
    float Logit(float p) const;

    void ComputeSemanticMaps(const cv::Mat &instance_id_mask,
                             const std::vector<int> &class_ids,
                             const std::vector<std::string> &class_names,
                             const std::vector<float> &scores,
                             cv::Mat &sem_prob_map,
                             std::vector<float> &inst_sem_prior,
                             bool &sem_available);

    void ComputeResidualMap(const cv::Mat &residual,
                            const cv::Mat &valid_mask,
                            float out_thr,
                            cv::Mat &res_prob_map,
                            bool &res_available);

    bool ComputeEpipolar(const cv::Mat &prev_gray,
                         const cv::Mat &cur_gray,
                         const std::vector<cv::KeyPoint> &kps,
                         std::vector<float> &p_epi,
                         std::vector<float> &d_epi,
                         int &f_inliers);

    float ClassPriorById(int class_id) const;
};

} // namespace ORB_SLAM3

#endif // DYNAMIC_PROB_ESTIMATOR_H
