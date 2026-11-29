/*
 * @Author: chengwei zhao
 * @LastEditors: cc
 * @Data:
 */
#pragma once

#include <string>
#include <vector>

#include "common/cloudMap.hpp"

#include <livox_ros_driver2/msg/custom_msg.hpp>

namespace zjloc
{

    // Converts Livox MID360 input into time-stamped point segments for LIO.
    class CloudConvert2
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        CloudConvert2() = default;
        ~CloudConvert2() = default;

        CloudConvert2(const CloudConvert2 &) = delete;
        CloudConvert2 &operator=(const CloudConvert2 &) = delete;

        void Process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg,
                     std::vector<std::vector<point3D>> &pcl_out,
                     std::vector<double> &v_t,
                     bool is_aux_lidar);

        /// 从YAML中读取参数
        void LoadFromYAML(const std::string &yaml);

    private:
        void reset();
        void AviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);
        void AuxAviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);

        std::vector<double> v_timestamp;
        std::vector<point3D> cloud_out_;           //  输出点云
        std::vector<std::vector<point3D>> v_cloud; //  out cloud


        int point_filter_num_ = 1; // 跳点
        double blind = 0.1;
        int sweep_cut_num = 1.0;
        double delta_time = 0.1;

        double timespan_;
    };
} // namespace zjloc