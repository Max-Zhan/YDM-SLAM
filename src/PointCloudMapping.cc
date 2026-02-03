/*
 * Point Cloud Mapping for ORB-SLAM3
 * Based on ORB_SLAM3_PointCloud implementation
 */

#include "PointCloudMapping.h"
#include "KeyFrame.h"
#include "Converter.h"
#include "Map.h"

#include <opencv2/opencv.hpp>
// Avoid OpenCV cvflann macro leaking into PCL/flann headers
#ifdef FLANN_NAMESPACE
#undef FLANN_NAMESPACE
#endif
#define FLANN_NAMESPACE flann
#include <flann/defines.h>

#include <pcl/common/transforms.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/visualization/cloud_viewer.h>

#include <iostream>
#include <cstdlib>
#include <string>
#include <iomanip>
#include <sstream>
#include <cerrno>
#include <algorithm>
#include <sys/stat.h>

#ifdef YDM_WITH_ROS
#include "RosBridge.h"
#endif

namespace ORB_SLAM3
{

namespace {
inline void LabelToRgb(int label_id, uint8_t &r, uint8_t &g, uint8_t &b)
{
    static const uint8_t kLut[][3] = {
        {220, 20, 60},   {0, 128, 0},    {0, 0, 128},   {255, 165, 0},
        {128, 0, 128},   {0, 128, 128},  {255, 215, 0}, {70, 130, 180},
        {199, 21, 133},  {255, 105, 180},{34, 139, 34}, {255, 69, 0},
        {65, 105, 225},  {210, 105, 30}, {0, 191, 255}, {154, 205, 50},
        {255, 140, 0},   {147, 112, 219},{0, 255, 255}, {255, 0, 255}
    };
    const int lut_size = static_cast<int>(sizeof(kLut) / sizeof(kLut[0]));
    int idx = label_id;
    if (idx < 0) idx = -idx;
    idx = idx % lut_size;
    r = kLut[idx][0];
    g = kLut[idx][1];
    b = kLut[idx][2];
}
} // namespace

PointCloudMapping::PointCloudMapping(double resolution_, double meank_, double thresh_, double depthMapFactor_)
    : mabIsUpdating(false), mDepthMapFactor(depthMapFactor_)
{
    this->resolution = resolution_;
    this->meank = meank_;
    this->thresh = thresh_;
    
    std::cout << "点云建图参数: resolution=" << resolution 
              << " meank=" << meank 
              << " thresh=" << thresh 
              << " depthMapFactor=" << mDepthMapFactor << std::endl;
    
    // 初始化统计滤波器
    statistical_filter = new pcl::StatisticalOutlierRemoval<pcl::PointXYZRGBA>(true);
    statistical_filter->setMeanK(meank);
    statistical_filter->setStddevMulThresh(thresh);
    
    // 初始化体素滤波器
    voxel = new pcl::VoxelGrid<pcl::PointXYZRGBA>();
    voxel->setLeafSize(resolution, resolution, resolution);
    
    // 初始化全局点云地图
    globalMap = pcl::PointCloud<pcl::PointXYZRGBA>::Ptr(new pcl::PointCloud<pcl::PointXYZRGBA>);

    // 启动可视化线程
    viewerThread = std::make_shared<std::thread>(std::bind(&PointCloudMapping::viewer, this));
}

void PointCloudMapping::shutdown()
{
    bool doJoin = false;
    {
        std::unique_lock<std::mutex> lck(shutDownMutex);
        if(!shutDownFlag)
        {
            shutDownFlag = true;
            keyFrameUpdated.notify_one();
        }
        doJoin = (viewerThread && viewerThread->joinable());
    }

    if(doJoin)
        viewerThread->join();

    const bool enableGlobalMerge = (std::getenv("YDM_PCD_GLOBAL") && std::string(std::getenv("YDM_PCD_GLOBAL")) == "1");
    if(enableGlobalMerge)
    {
        // Only meaningful when global merge is enabled.
        save();
    }
    else
    {
        std::cout << "PointCloudMapping: 默认模式仅输出 ./pcd/kf_*.pcd（不合并全局点云，因此不会生成可用的 result.pcd；如需 result.pcd 请运行时设置 YDM_PCD_GLOBAL=1）" << std::endl;
    }
}

void PointCloudMapping::Clear()
{
    std::cout << "清除稠密地图" << std::endl;
    std::unique_lock<std::mutex> lck(mMutexGlobalMap);
    globalMap.reset(new pcl::PointCloud<pcl::PointXYZRGBA>);
}

void PointCloudMapping::insertKeyFrame(KeyFrame *kf, cv::Mat &color, cv::Mat &depth, int idk, std::vector<KeyFrame *> vpKFs)
{
    std::cout << "接收关键帧，第 " << kf->mnId << " 个" << std::endl;
    
    if (color.empty())
        return;
    
    std::unique_lock<std::mutex> lck(keyframeMutex);
    keyframes.push_back(kf);
    currentvpKFs = vpKFs;
    
    keyFrameUpdated.notify_one();
}

void PointCloudMapping::insertKeyFrame(KeyFrame *kf)
{
    // 检查关键帧是否包含RGB图像
    if (kf->imLeftRgb.empty())
        return;
    
    std::unique_lock<std::mutex> lck(keyframeMutex);
    mlNewKeyFrames.emplace_back(kf);
    
    // 限制队列大小，避免内存过大
    if(mlNewKeyFrames.size() > 35)
        mlNewKeyFrames.pop_front();
}

void PointCloudMapping::generatePointCloud(KeyFrame *kf)
{
    // 检查图像数据有效性
    if (kf->imLeftRgb.empty() || kf->imDepth.empty())
        return;

    const int rgbChannels = kf->imLeftRgb.channels();
    if (!(rgbChannels == 1 || rgbChannels == 3 || rgbChannels == 4))
        return;
    
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pPointCloud(new pcl::PointCloud<pcl::PointXYZRGBA>);
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pPointCloudSemantic(new pcl::PointCloud<pcl::PointXYZRGBA>);
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pPointCloudDynamic(new pcl::PointCloud<pcl::PointXYZRGBA>);
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pPointCloudFree(new pcl::PointCloud<pcl::PointXYZRGBA>);
    
    // DEBUG: Check mask propagation
    // NOTE: Printing and especially cv::imwrite() are very expensive; keep them off by default.
    const bool ydm_pcd_debug = (std::getenv("YDM_PCD_DEBUG") && std::string(std::getenv("YDM_PCD_DEBUG")) == "1");
    static int debug_print_count = 0;
    if (ydm_pcd_debug && debug_print_count < 15 && kf->mnId % 5 == 0)
    {
        std::cout << "Debug PointCloud: Frame " << kf->mnId << " has " << kf->mvDynamicMask.size() << " masks." << std::endl;
        std::cout << "Image Depth Size: " << kf->imDepth.size() << std::endl;
        for (size_t k = 0; k < kf->mvDynamicMask.size(); k++)
        {
            std::cout << "Mask " << k << " Size: " << kf->mvDynamicMask[k].size() << std::endl;
            std::string fname = "mask/mask_" + std::to_string(kf->mnId) + "_" + std::to_string(k) + ".png";
            cv::imwrite(fname, kf->mvDynamicMask[k]);
        }
        debug_print_count++;
    }

    // Pixel sampling stride (controls density). Default=2.
    int pixelStride = 2;
    if (const char* e = std::getenv("YDM_PCD_PIXEL_STRIDE"))
    {
        try {
            pixelStride = std::max(1, std::stoi(std::string(e)));
        } catch(...) {
            pixelStride = 2;
        }
    }

    // Depth range filter (meters) - match camera specs (0.1m - 5.0m)
    float minDepth = 0.1f;
    float maxDepth = 5.0f;
    if (const char* e = std::getenv("YDM_PCD_MIN_DEPTH")) { try { minDepth = std::stof(std::string(e)); } catch(...) {} }
    if (const char* e = std::getenv("YDM_PCD_MAX_DEPTH")) { try { maxDepth = std::stof(std::string(e)); } catch(...) {} }
    if (minDepth < 0.0f) minDepth = 0.0f;
    if (maxDepth <= 0.0f) maxDepth = 5.0f;

    // Free-space ray endpoint sampling (for clearing-only cloud)
    int freeStride = 6;
    if (const char* e = std::getenv("YDM_FREE_CLOUD_STRIDE"))
    {
        try { freeStride = std::max(1, std::stoi(std::string(e))); } catch(...) { freeStride = 6; }
    }
    float freeRange = maxDepth;
    if (const char* e = std::getenv("YDM_FREE_CLOUD_RANGE")) { try { freeRange = std::stof(std::string(e)); } catch(...) {} }
    if (freeRange <= 0.0f) freeRange = maxDepth;

    // Dynamic mask filter toggle (default on)
    bool filterDynamic = true;
    if (const char* e = std::getenv("YDM_PCD_FILTER_DYNAMIC"))
    {
        // accept 0/1
        if (std::string(e) == "0") filterDynamic = false;
    }

    // Optional: dump dynamic-only point cloud alongside static (default off)
    bool dumpDynamic = false;
    if (const char* e = std::getenv("YDM_PCD_DUMP_DYNAMIC"))
    {
        if (std::string(e) == "1") dumpDynamic = true;
    }

    // Semantic thresholds
    float semConfTh = 0.5f;
    if (const char* e = std::getenv("YDM_SEM_CONF_TH")) { try { semConfTh = std::stof(std::string(e)); } catch(...) {} }
    float semWStaticMin = 0.5f;
    if (const char* e = std::getenv("YDM_SEM_W_STATIC_MIN")) { try { semWStaticMin = std::stof(std::string(e)); } catch(...) {} }
    if (semConfTh < 0.0f) semConfTh = 0.0f;
    if (semConfTh > 1.0f) semConfTh = 1.0f;
    if (semWStaticMin < 0.0f) semWStaticMin = 0.0f;
    if (semWStaticMin > 1.0f) semWStaticMin = 1.0f;

    const bool has_instance_mask = (!kf->mInstanceIdMask.empty() &&
                                    kf->mInstanceIdMask.type() == CV_32SC1 &&
                                    kf->mInstanceIdMask.size() == kf->imDepth.size());

        // Optional: dilate dynamic mask (reduce boundary leakage)
        int dynamicDilate = 7;
        if (const char* e = std::getenv("YDM_PCD_DYNAMIC_DILATE"))
        {
            try { dynamicDilate = std::max(0, std::stoi(std::string(e))); } catch(...) { dynamicDilate = 7; }
        }
        std::vector<cv::Mat> dynamicMasks = kf->mvDynamicMask;
        if (dynamicDilate > 0)
        {
            const int k = 2 * dynamicDilate + 1;
            const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(k, k));
            for (auto &mask : dynamicMasks)
            {
                if (mask.empty()) continue;
                cv::dilate(mask, mask, kernel);
            }
        }

    // Depth edge/jump filter toggle and params (default on)
    bool edgeFilter = true;
    if (const char* e = std::getenv("YDM_PCD_EDGE_FILTER"))
    {
        if (std::string(e) == "0") edgeFilter = false;
    }
    int edgeStep = 4;
    float edgeRel = 0.1f;
    if (const char* e = std::getenv("YDM_PCD_EDGE_STEP")) { try { edgeStep = std::max(1, std::stoi(std::string(e))); } catch(...) {} }
    if (const char* e = std::getenv("YDM_PCD_EDGE_REL")) { try { edgeRel = std::stof(std::string(e)); } catch(...) {} }
    if (edgeRel < 0.0f) edgeRel = 0.0f;

    // 从深度图生成点云（可配置采样间隔）
    static bool sDynHardChecked = false;
    static bool sDynHard = false;
    if (!sDynHardChecked)
    {
        sDynHardChecked = true;
        const char* env = std::getenv("YDM_DYN_CULL_MODE");
        sDynHard = (env && std::string(env) == "hard");
    }

    for (int m = 0; m < kf->imDepth.rows; m += pixelStride)
    {
            
        for (int n = 0; n < kf->imDepth.cols; n += pixelStride)
        {
            // Dynamic object check (used for filtering and/or optional dynamic dump)
            bool isDynamic = false;
            if (filterDynamic || dumpDynamic)
            {
                for (const cv::Mat& mask : dynamicMasks)
                {
                    if (mask.empty()) continue;
                    if (m < mask.rows && n < mask.cols)
                    {
                        if (mask.at<uchar>(m, n) == 255)
                        {
                            isDynamic = true;
                            break;
                        }
                    }
                }
            }

            // Dynamic probability hook (per-pixel)
            float p_dyn = 0.5f;
            if (!kf->mDynProbMap.empty() && kf->mDynProbMap.type() == CV_32FC1)
            {
                if (m < kf->mDynProbMap.rows && n < kf->mDynProbMap.cols)
                    p_dyn = kf->mDynProbMap.ptr<float>(m)[n];
            }
            const float w_static = 1.0f - p_dyn;
            if (sDynHard && w_static <= 0.5f)
                isDynamic = true;
            float d = 0;
            if (kf->imDepth.type() == CV_32F)
            {
                d = kf->imDepth.ptr<float>(m)[n];
            }
            else if (kf->imDepth.type() == CV_16U)
            {
                d = (float)kf->imDepth.ptr<unsigned short>(m)[n] / mDepthMapFactor;
            }
            else
            {
                continue;
            }
            const bool depth_valid = std::isfinite(d) && d >= minDepth && d <= maxDepth;

            // 生成 free-space 点用于 OctoMap clearing
            // 两种情况：
            // 1. 无效深度：在 freeRange (max_range) 处生成点，raycast 整条射线为 free
            // 2. 动态物体：在实际深度处生成点，清除该具体位置
            if ((m % freeStride == 0) && (n % freeStride == 0))
            {
                if (!depth_valid)
                {
                    // 无效深度：射线末端在 max_range
                    pcl::PointXYZRGBA pf;
                    pf.z = freeRange;
                    pf.x = (n - kf->cx) * pf.z / kf->fx;
                    pf.y = (m - kf->cy) * pf.z / kf->fy;
                    pf.r = 0; pf.g = 0; pf.b = 0; pf.a = 255;
                    pPointCloudFree->points.push_back(pf);
                }
                else if (isDynamic)
                {
                    // 动态物体：在实际深度处生成点，清除该位置
                    pcl::PointXYZRGBA pf;
                    pf.z = d;
                    pf.x = (n - kf->cx) * pf.z / kf->fx;
                    pf.y = (m - kf->cy) * pf.z / kf->fy;
                    pf.r = 0; pf.g = 0; pf.b = 0; pf.a = 255;
                    pPointCloudFree->points.push_back(pf);
                }
            }

            // 过滤无效深度值
            if (!depth_valid)
                continue;

            // Simple edge filtering (depth jump)
            if (edgeFilter && n > edgeStep) {
                float d_left = 0;
                if (kf->imDepth.type() == CV_32F) d_left = kf->imDepth.ptr<float>(m)[n-edgeStep];
                else d_left = (float)kf->imDepth.ptr<unsigned short>(m)[n-edgeStep] / mDepthMapFactor;
                if (std::abs(d - d_left) > edgeRel * d) continue;
            }
            
            pcl::PointXYZRGBA p;
            
            // 反投影到3D空间
            p.z = d;
            p.x = (n - kf->cx) * p.z / kf->fx;
            p.y = (m - kf->cy) * p.z / kf->fy;

            // 获取颜色信息
            if (rgbChannels == 3)
            {
                const uchar* row = kf->imLeftRgb.ptr<uchar>(m);
                p.b = row[n * 3 + 0];
                p.g = row[n * 3 + 1];
                p.r = row[n * 3 + 2];
            }
            else if (rgbChannels == 4)
            {
                const uchar* row = kf->imLeftRgb.ptr<uchar>(m);
                p.b = row[n * 4 + 0];
                p.g = row[n * 4 + 1];
                p.r = row[n * 4 + 2];
            }
            else
            {
                const uchar v = kf->imLeftRgb.ptr<uchar>(m)[n];
                p.r = v;
                p.g = v;
                p.b = v;
            }
            p.a = static_cast<uint8_t>(std::max(0.0f, std::min(1.0f, w_static)) * 255.0f);

            // Semantic point cloud (static + high-confidence semantic only)
            if (!isDynamic && has_instance_mask && w_static >= semWStaticMin)
            {
                const int inst_id = kf->mInstanceIdMask.ptr<int>(m)[n];
                if (inst_id > 0)
                {
                    const int idx = inst_id - 1;
                    if (idx >= 0 && idx < static_cast<int>(kf->mvInstanceClassIds.size()) &&
                        idx < static_cast<int>(kf->mvInstanceScores.size()))
                    {
                        const float conf = kf->mvInstanceScores[idx];
                        const int label_id = kf->mvInstanceClassIds[idx];
                        if (conf > semConfTh && label_id >= 0)
                        {
                            pcl::PointXYZRGBA ps = p;
                            uint8_t r = 0, g = 0, b = 0;
                            LabelToRgb(label_id, r, g, b);
                            ps.r = r;
                            ps.g = g;
                            ps.b = b;
                            pPointCloudSemantic->points.push_back(ps);
                        }
                    }
                }
            }

            if (isDynamic)
            {
                if (dumpDynamic)
                    pPointCloudDynamic->points.push_back(p);

                if (filterDynamic)
                    continue;
            }

            pPointCloud->points.push_back(p);
        }
    }
    
    pPointCloud->height = 1;
    pPointCloud->width = pPointCloud->points.size();
    pPointCloud->is_dense = true;

    pPointCloudDynamic->height = 1;
    pPointCloudDynamic->width = pPointCloudDynamic->points.size();
    pPointCloudDynamic->is_dense = true;

    pPointCloudSemantic->height = 1;
    pPointCloudSemantic->width = pPointCloudSemantic->points.size();
    pPointCloudSemantic->is_dense = true;

    pPointCloudFree->height = 1;
    pPointCloudFree->width = pPointCloudFree->points.size();
    pPointCloudFree->is_dense = true;
    
    // 保存到关键帧
    kf->mptrPointCloud = pPointCloud;
    kf->mptrPointCloudSemantic = pPointCloudSemantic;
    kf->mptrPointCloudDynamic = pPointCloudDynamic;
    kf->mptrPointCloudFree = pPointCloudFree;
}

void PointCloudMapping::viewer()
{
    // pcl::visualization::CloudViewer viewer("PointCloud"); // Optional: Enable if PCL window is desired
    const bool enableGlobalMerge = (std::getenv("YDM_PCD_GLOBAL") && std::string(std::getenv("YDM_PCD_GLOBAL")) == "1");
    const bool dumpDynamic = (std::getenv("YDM_PCD_DUMP_DYNAMIC") && std::string(std::getenv("YDM_PCD_DUMP_DYNAMIC")) == "1");
#ifdef YDM_WITH_ROS
    const bool rebuildOnKf = (std::getenv("YDM_PCD_REBUILD_ON_KF") && std::string(std::getenv("YDM_PCD_REBUILD_ON_KF")) == "1");
    int rebuildKfStride = 5;
    if (const char* env = std::getenv("YDM_PCD_REBUILD_KF_STRIDE"))
    {
        try { rebuildKfStride = std::max(1, std::stoi(std::string(env))); } catch (...) { rebuildKfStride = 5; }
    }
    int rebuildKfCounter = 0;
#endif
#ifdef YDM_WITH_ROS
    const bool publishGlobalMap = !(std::getenv("YDM_ROS_PUBLISH_GLOBAL_MAP") && std::string(std::getenv("YDM_ROS_PUBLISH_GLOBAL_MAP")) == "0");
    int globalMapStride = 5;
    if (const char* e = std::getenv("YDM_ROS_GLOBAL_MAP_STRIDE"))
    {
        try
        {
            globalMapStride = std::max(1, std::stoi(std::string(e)));
        }
        catch (...)
        {
            globalMapStride = 5;
        }
    }
    int globalMapCounter = 0;
#endif
    // Default: dump one PCD every N keyframes (to reduce IO)
    const int dumpStride = 5;
    bool ensuredDir = false;
    bool ensuredDynDir = false;
    while (1)
    {
        {
            std::unique_lock<std::mutex> lck_shutdown(shutDownMutex);
            if (shutDownFlag)
                break;
        }
        
        // 如果正在停止或更新，跳过本次循环
        if (bStop || mabIsUpdating)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        
        int N;
        std::list<KeyFrame *> lNewKeyFrames;
        {
            std::unique_lock<std::mutex> lck(keyframeMutex);
            N = mlNewKeyFrames.size();
            lNewKeyFrames = mlNewKeyFrames;
            
            if(N == 0)
            {
                // 如果没有新关键帧，释放锁并等待或sleep
                lck.unlock(); 
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            else
            {
                mlNewKeyFrames.clear();
            }
        }
        
        // 处理新的关键帧
        for (auto pKF : lNewKeyFrames)
        {
            if (pKF->isBad())
                continue;
            
            // 生成点云 (Note: Uses CheckDynamicMask and mask+=2 internally)
            generatePointCloud(pKF);

            if(!pKF->mptrPointCloud || pKF->mptrPointCloud->empty())
                continue;
            
            // 按照 SiyuanYue 逻辑，直接变换并叠加到全局地图
            pcl::PointCloud<pcl::PointXYZRGBA>::Ptr p(new pcl::PointCloud<pcl::PointXYZRGBA>);
            
            // Use the canonical float overload to avoid alignment/ABI pitfalls
            Eigen::Matrix4f Twc_f = pKF->GetPoseInverse().matrix();
            pcl::transformPointCloud(*(pKF->mptrPointCloud), *p, Twc_f);

#ifdef YDM_WITH_ROS
            const double stamp_sec = pKF->mTimeStamp;
            pcl::PointCloud<pcl::PointXYZRGBA>::Ptr global_snapshot;
#endif

            // Native ROS publish (optional): publish per-keyframe clouds for online OctoMap/costmap.
#ifdef YDM_WITH_ROS
            const bool ydm_ros = (std::getenv("YDM_ROS") && std::string(std::getenv("YDM_ROS")) == "1");
            if(ydm_ros)
            {
                // Camera-frame clouds (no transform): for clearing in costmap/octomap.
                const pcl::PointCloud<pcl::PointXYZRGBA>* dyn_cam = nullptr;
                const pcl::PointCloud<pcl::PointXYZRGBA>* free_cam = nullptr;
                if(pKF->mptrPointCloudDynamic && !pKF->mptrPointCloudDynamic->empty())
                    dyn_cam = pKF->mptrPointCloudDynamic.get();
                if(pKF->mptrPointCloudFree && !pKF->mptrPointCloudFree->empty())
                    free_cam = pKF->mptrPointCloudFree.get();

                const pcl::PointCloud<pcl::PointXYZRGBA>* sem_cam = nullptr;
                if(pKF->mptrPointCloudSemantic && !pKF->mptrPointCloudSemantic->empty())
                    sem_cam = pKF->mptrPointCloudSemantic.get();

                ORB_SLAM3::RosBridge::Instance().PublishCameraCloud(
                    *(pKF->mptrPointCloud),
                    sem_cam,
                    dyn_cam,
                    free_cam,
                    pKF->GetPoseInverse(),
                    stamp_sec);

                // Optional: map-frame clouds for RViz.
                pcl::PointCloud<pcl::PointXYZRGBA>* dyn_map = nullptr;
                pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pd_map;
                if(pKF->mptrPointCloudDynamic && !pKF->mptrPointCloudDynamic->empty())
                {
                    pd_map.reset(new pcl::PointCloud<pcl::PointXYZRGBA>);
                    pcl::transformPointCloud(*(pKF->mptrPointCloudDynamic), *pd_map, Twc_f);
                    dyn_map = pd_map.get();
                }
                ORB_SLAM3::RosBridge::Instance().PublishMapCloud(*p, dyn_map, stamp_sec);
            }
            else
            {
                static bool warned = false;
                if(!warned)
                {
                    warned = true;
                    std::cout << "[YDM_ROS] Native ROS publishing is compiled in, but disabled. Run with YDM_ROS=1 to publish /ydm/static_cloud_cam and /ydm/dynamic_cloud_cam." << std::endl;
                }
            }
#endif

            // Default mode: write per-keyframe PCDs (much safer than merging into a huge aligned vector)
            if(!enableGlobalMerge)
            {
                if (dumpStride > 1 && (static_cast<int>(pKF->mnId) % dumpStride) != 0)
                    continue;

                if(!ensuredDir)
                {
                    if(::mkdir("pcd", 0755) != 0 && errno != EEXIST)
                        std::cerr << "WARNING: Failed to create ./pcd directory (errno=" << errno << ")" << std::endl;
                    ensuredDir = true;
                }

                std::ostringstream oss;
                oss << "pcd/kf_" << std::setw(6) << std::setfill('0') << pKF->mnId << ".pcd";
                try
                {
                    pcl::io::savePCDFileBinaryCompressed(oss.str(), *p);
                }
                catch(const pcl::IOException &e)
                {
                    std::cerr << "WARNING: Failed to save " << oss.str() << ": " << e.what() << std::endl;
                }

                if(dumpDynamic && pKF->mptrPointCloudDynamic && !pKF->mptrPointCloudDynamic->empty())
                {
                    if(!ensuredDynDir)
                    {
                        if(::mkdir("pcd_dyn", 0755) != 0 && errno != EEXIST)
                            std::cerr << "WARNING: Failed to create ./pcd_dyn directory (errno=" << errno << ")" << std::endl;
                        ensuredDynDir = true;
                    }

                    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr pd(new pcl::PointCloud<pcl::PointXYZRGBA>);
                    pcl::transformPointCloud(*(pKF->mptrPointCloudDynamic), *pd, Twc_f);

                    std::ostringstream ossd;
                    ossd << "pcd_dyn/kf_" << std::setw(6) << std::setfill('0') << pKF->mnId << ".pcd";
                    try
                    {
                        pcl::io::savePCDFileBinaryCompressed(ossd.str(), *pd);
                    }
                    catch(const pcl::IOException &e)
                    {
                        std::cerr << "WARNING: Failed to save " << ossd.str() << ": " << e.what() << std::endl;
                    }
                }
                continue;
            }

            // Merge both operations under a single lock to avoid race conditions
            {
                std::unique_lock<std::mutex> lck(mMutexGlobalMap);
                
                // Add new points to global map
                *globalMap += *p;

#ifdef YDM_WITH_ROS
                if (ydm_ros && enableGlobalMerge && publishGlobalMap)
                {
                    if (globalMapStride <= 1 || (globalMapCounter++ % globalMapStride) == 0)
                    {
                        if (globalMap && !globalMap->empty())
                        {
                            global_snapshot.reset(new pcl::PointCloud<pcl::PointXYZRGBA>(*globalMap));
                        }
                    }
                }
#endif

                // NOTE: We intentionally avoid running a VoxelGrid filter on the entire
                // global cloud on every keyframe. Some PCL builds are prone to rare crashes
                // here (alignment/ABI issues). Downsample offline if needed.
            }
#ifdef YDM_WITH_ROS
            if (global_snapshot && !global_snapshot->empty())
            {
                ORB_SLAM3::RosBridge::Instance().PublishMapCloud(*global_snapshot, nullptr, stamp_sec);
            }
#endif

#ifdef YDM_WITH_ROS
            if (rebuildOnKf)
            {
                if (rebuildKfStride <= 1 || (rebuildKfCounter++ % rebuildKfStride) == 0)
                {
                    Map* pMap = pKF->GetMap();
                    if (pMap)
                    {
                        updatecloud(*pMap);
                    }
                }
            }
#endif
        }
        
        // viewer.showCloud(globalMap); // Optional visualization
        
        // 保存点云到文件（已禁用以提升性能）
        // save();
        
        // std::cout << "点云地图已更新，当前点数: " << globalMap->size() << std::endl;
    }
}

void PointCloudMapping::save()
{
    // Always write result.pcd to current working directory.
    // If the point cloud is empty, write a minimal valid PCD file so downstream scripts don't fail.
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloudSnapshot;
    {
        std::unique_lock<std::mutex> lck(mMutexGlobalMap);
        cloudSnapshot = globalMap;
    }

    if(!cloudSnapshot || cloudSnapshot->empty())
    {
        std::cerr << "WARNING: result.pcd not saved because global point cloud is empty. "
                  << "If you want a merged global cloud, run with YDM_PCD_GLOBAL=1, or merge ./pcd/kf_*.pcd offline (tools/merge_pcds.py)." << std::endl;
        return;
    }

    try
    {
        // Prefer compressed binary to keep file size manageable.
        pcl::io::savePCDFileBinaryCompressed("result.pcd", *cloudSnapshot);
    }
    catch(const pcl::IOException &e)
    {
        std::cerr << "WARNING: Failed to save result.pcd: " << e.what() << std::endl;
    }
}

void PointCloudMapping::updatecloud(Map &curMap)
{
    std::unique_lock<std::mutex> lck(updateMutex);

    mabIsUpdating = true;
    currentvpKFs = curMap.GetAllKeyFrames();
    
    std::cout << "开始点云更新" << std::endl;
    
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr tmpGlobalMap(new pcl::PointCloud<pcl::PointXYZRGBA>);
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr curPointCloud(new pcl::PointCloud<pcl::PointXYZRGBA>);
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr tmpGlobalMapFilter(new pcl::PointCloud<pcl::PointXYZRGBA>());
    
    // 遍历所有关键帧，重新生成全局点云
    for (size_t i = 0; i < currentvpKFs.size(); i++)
    {
        if (!mabIsUpdating)
        {
            std::cout << "中断点云更新" << std::endl;
            return;
        }
        
        if (!currentvpKFs[i]->isBad() && currentvpKFs[i]->mptrPointCloud)
        {
            // 转换到世界坐标系
            Eigen::Matrix4f Twc_f = currentvpKFs[i]->GetPoseInverse().matrix();
            pcl::transformPointCloud(*(currentvpKFs[i]->mptrPointCloud), *curPointCloud, Twc_f);
            
            *tmpGlobalMap += *curPointCloud;
        }
    }
    
    std::cout << "点云更新完成" << std::endl;
    
    // 更新全局地图
    {
        std::unique_lock<std::mutex> lck(mMutexGlobalMap);
        globalMap = tmpGlobalMap;
    }

#ifdef YDM_WITH_ROS
    if (globalMap && !globalMap->empty())
    {
        ORB_SLAM3::RosBridge::Instance().PublishMapCloud(*globalMap, nullptr, 0.0);
    }
#endif
    
    mabIsUpdating = false;
}

} // namespace ORB_SLAM3
