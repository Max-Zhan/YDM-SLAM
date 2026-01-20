#ifndef DYNAMIC_PROB_ASYNC_CACHE_H
#define DYNAMIC_PROB_ASYNC_CACHE_H

#include <opencv2/opencv.hpp>
#include <mutex>
#include <vector>

namespace ORB_SLAM3 {

class DynamicProbAsyncCache {
public:
    struct SemanticPacket {
        long unsigned int frame_id = 0;
        cv::Mat instance_id_mask;          // CV_32SC1
        std::vector<int> class_ids;        // size N
        std::vector<float> scores;         // size N
        bool valid = false;
    };

    struct FlowPacket {
        long unsigned int frame_id = 0;
        cv::Mat flow_prev_to_cur;          // CV_32FC2
        cv::Mat residual;                  // CV_32FC1
        cv::Mat valid_mask;                // CV_8UC1
        float out_thr = 0.0f;
        bool valid = false;
    };

    struct ProbPacket {
        long unsigned int frame_id = 0;
        cv::Mat prob_map;                  // CV_32FC1
        bool valid = false;
    };

    void UpdateSemantic(long unsigned int frame_id,
                        const cv::Mat &instance_id_mask,
                        const std::vector<int> &class_ids,
                        const std::vector<float> &scores);

    void UpdateFlow(long unsigned int frame_id,
                    const cv::Mat &flow_prev_to_cur,
                    const cv::Mat &residual,
                    const cv::Mat &valid_mask,
                    float out_thr);

    void UpdateProbMap(long unsigned int frame_id, const cv::Mat &prob_map);

    bool TryGetLatestSemantic(SemanticPacket &out) const;
    bool TryGetLatestFlow(FlowPacket &out) const;
    bool TryGetLatestProb(ProbPacket &out) const;

private:
    mutable std::mutex mMutex;
    SemanticPacket mSemantic;
    FlowPacket mFlow;
    ProbPacket mProb;
};

} // namespace ORB_SLAM3

#endif // DYNAMIC_PROB_ASYNC_CACHE_H
