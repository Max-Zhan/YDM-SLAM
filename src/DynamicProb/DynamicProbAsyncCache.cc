#include "DynamicProb/DynamicProbAsyncCache.h"

namespace ORB_SLAM3 {

void DynamicProbAsyncCache::UpdateSemantic(long unsigned int frame_id,
                                           const cv::Mat &instance_id_mask,
                                           const std::vector<int> &class_ids,
                                           const std::vector<float> &scores)
{
    std::lock_guard<std::mutex> lock(mMutex);
    mSemantic.frame_id = frame_id;
    mSemantic.instance_id_mask = instance_id_mask.clone();
    mSemantic.class_ids = class_ids;
    mSemantic.scores = scores;
    mSemantic.valid = !mSemantic.instance_id_mask.empty();
}

void DynamicProbAsyncCache::UpdateFlow(long unsigned int frame_id,
                                       const cv::Mat &flow_prev_to_cur,
                                       const cv::Mat &residual,
                                       const cv::Mat &valid_mask,
                                       float out_thr)
{
    std::lock_guard<std::mutex> lock(mMutex);
    mFlow.frame_id = frame_id;
    mFlow.flow_prev_to_cur = flow_prev_to_cur.clone();
    mFlow.residual = residual.clone();
    mFlow.valid_mask = valid_mask.clone();
    mFlow.out_thr = out_thr;
    mFlow.valid = !mFlow.residual.empty();
}

void DynamicProbAsyncCache::UpdateProbMap(long unsigned int frame_id, const cv::Mat &prob_map)
{
    std::lock_guard<std::mutex> lock(mMutex);
    mProb.frame_id = frame_id;
    mProb.prob_map = prob_map.clone();
    mProb.valid = !mProb.prob_map.empty();
}

bool DynamicProbAsyncCache::TryGetLatestSemantic(SemanticPacket &out) const
{
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mSemantic.valid) return false;
    out = mSemantic;
    return true;
}

bool DynamicProbAsyncCache::TryGetLatestFlow(FlowPacket &out) const
{
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mFlow.valid) return false;
    out = mFlow;
    return true;
}

bool DynamicProbAsyncCache::TryGetLatestProb(ProbPacket &out) const
{
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mProb.valid) return false;
    out = mProb;
    return true;
}

} // namespace ORB_SLAM3
