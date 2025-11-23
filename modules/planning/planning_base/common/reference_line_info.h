/******************************************************************************
 * Copyright 2017 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file
 **/

#pragma once

#include <limits>
#include <list>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "modules/common/vehicle_state/proto/vehicle_state.pb.h"
#include "modules/common_msgs/basic_msgs/drive_state.pb.h"
#include "modules/common_msgs/basic_msgs/pnc_point.pb.h"
#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/planning/planning_base/proto/lattice_structure.pb.h"

#include "modules/map/hdmap/hdmap_common.h"
#include "modules/map/pnc_map/route_segments.h"
#include "modules/planning/planning_base/common/path/path_data.h"
#include "modules/planning/planning_base/common/path_boundary.h"
#include "modules/planning/planning_base/common/path_decision.h"
#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_base/common/speed/speed_data.h"
#include "modules/planning/planning_base/common/st_graph_data.h"
#include "modules/planning/planning_base/common/trajectory/discretized_trajectory.h"
#include "modules/planning/planning_base/gflags/planning_gflags.h"
namespace apollo {
namespace planning {

/**
 * @class ReferenceLineInfo
 * @brief 参考线信息类，存储单条参考线的所有相关数据
 */
class ReferenceLineInfo {
public:
    // 车道类型枚举（左前向/左反向/右前向/右反向）
    enum class LaneType { LeftForward, LeftReverse, RightForward, RightReverse };
    ReferenceLineInfo() = default;

    ReferenceLineInfo(
            const common::VehicleState& vehicle_state,
            const common::TrajectoryPoint& adc_planning_point,
            const ReferenceLine& reference_line,
            const hdmap::RouteSegments& segments);

    // 初始化参考线信息（传入障碍物列表和目标速度）
    bool Init(const std::vector<const Obstacle*>& obstacles, double target_speed);

    // 批量/单个添加障碍物到参考线信息
    bool AddObstacles(const std::vector<const Obstacle*>& obstacles);
    Obstacle* AddObstacle(const Obstacle* obstacle);

    // 获取车辆状态（常量引用）
    const common::VehicleState& vehicle_state() const {
        return vehicle_state_;
    }

    // 获取路径决策（可修改/只读版本）
    PathDecision* path_decision();
    const PathDecision& path_decision() const;

    // 获取参考线（可修改/只读版本）
    const ReferenceLine& reference_line() const;
    ReferenceLine* mutable_reference_line();

    // 计算到目的地/参考线终点的纵向距离
    double SDistanceToDestination() const;
    double SDistanceToRefEnd() const;

    // 判断是否到达目的地
    bool ReachedDestination() const;

    // 设置/获取离散化轨迹
    void SetTrajectory(const DiscretizedTrajectory& trajectory);
    const DiscretizedTrajectory& trajectory() const;

    // 成本计算相关方法
    double Cost() const {
        return cost_;
    }
    void AddCost(double cost) {
        cost_ += cost;
    }
    void SetCost(double cost) {
        cost_ = cost;
    }
    double PriorityCost() const {
        return priority_cost_;
    }
    void SetPriorityCost(double cost) {
        priority_cost_ = cost;
    }

    // 为Lattice规划器设置速度规划目标
    void SetLatticeStopPoint(const StopPoint& stop_point);
    void SetLatticeCruiseSpeed(double speed);
    const PlanningTarget& planning_target() const {
        return planning_target_;
    }

    // 设置巡航速度（基础速度与当前速度同步）
    void SetCruiseSpeed(double speed) {
        cruise_speed_ = speed;
        base_cruise_speed_ = speed;
    }

    /**
     * @brief 基于基础巡航速度限制当前速度（新速度若大于基础速度则忽略）
     * @param speed 待设置的新速度
     **/
    void LimitCruiseSpeed(double speed);

    // 获取基础巡航速度/当前巡航速度
    double GetBaseCruiseSpeed() const;
    double GetCruiseSpeed() const;

    // 根据纵向距离定位车道信息
    hdmap::LaneInfoConstPtr LocateLaneInfo(const double s) const;

    // 获取相邻车道信息（传入车道类型/纵向位置，返回车道ID和宽度）
    bool GetNeighborLaneInfo(
            const ReferenceLineInfo::LaneType lane_type,
            const double s,
            hdmap::Id* ptr_lane_id,
            double* ptr_lane_width) const;

    /**
     * @brief 检查当前参考线是否起始于另一条参考线（通过起点位置判断）
     * @return 若起始于前一条参考线则返回true，否则false
     **/
    bool IsStartFrom(const ReferenceLineInfo& previous_reference_line_info) const;

    // 获取调试信息/延迟统计（可修改/只读版本）
    planning_internal::Debug* mutable_debug() {
        return &debug_;
    }
    const planning_internal::Debug& debug() const {
        return debug_;
    }
    LatencyStats* mutable_latency_stats() {
        return &latency_stats_;
    }
    const LatencyStats& latency_stats() const {
        return latency_stats_;
    }

    // 获取路径数据/速度数据（可修改/只读版本）
    const PathData& path_data() const;
    const PathData& fallback_path_data() const;
    const SpeedData& speed_data() const;
    PathData* mutable_path_data();
    PathData* mutable_fallback_path_data();
    SpeedData* mutable_speed_data();

    // 获取RSS信息（可修改/只读版本）
    const RSSInfo& rss_info() const;
    RSSInfo* mutable_rss_info();

    // 合并路径和速度 profile 到离散化轨迹
    bool CombinePathAndSpeedProfile(
            const double relative_time,
            const double start_s,
            DiscretizedTrajectory* discretized_trajectory);

    // 调整从当前车辆位置开始的轨迹
    bool AdjustTrajectoryWhichStartsFromCurrentPos(
            const common::TrajectoryPoint& planning_start_point,
            const std::vector<common::TrajectoryPoint>& trajectory,
            DiscretizedTrajectory* adjusted_trajectory);

    // 获取自车SL边界/生成路径速度调试字符串
    const SLBoundary& AdcSlBoundary() const;
    std::string PathSpeedDebugString() const;
    void PrintReferenceSegmentDebugString();

    /**
     * 检查当前参考线是否为变道参考线（自车当前位置不在此参考线上）
     */
    bool IsChangeLanePath() const;

    /**
     * 检查当前参考线是否为相邻车道参考线（靠近自车当前位置）
     */
    bool IsNeighborLanePath() const;

    /**
     * 设置车辆是否可沿此参考线行驶（规划器确认参考线有效后设为true）
     */
    void SetDrivable(bool drivable);
    bool IsDrivable() const;

    // 导出驾驶建议到规划上下文
    void ExportEngageAdvice(common::EngageAdvice* engage_advice, PlanningContext* planning_context) const;

    // 获取车道段信息/目标车道ID列表
    const hdmap::RouteSegments& Lanes() const;
    std::list<hdmap::Id> TargetLaneId() const;

    // 导出决策结果到规划上下文
    void ExportDecision(DecisionResult* decision_result, PlanningContext* planning_context) const;

    // 设置路口通行权（传入路口纵向位置和保护状态）
    void SetJunctionRightOfWay(const double junction_s, const bool is_protected) const;

    // 获取通行权状态
    ADCTrajectory::RightOfWayStatus GetRightOfWayStatus() const;

    // 根据纵向位置获取路径转向类型
    hdmap::Lane::LaneTurn GetPathTurnType(const double s) const;

    // 获取路口通行权状态（针对PNC路口重叠区域）
    bool GetIntersectionRightofWayStatus(const hdmap::PathOverlap& pnc_junction_overlap) const;

    // 获取与其他参考线的偏移量（可设置/获取）
    double OffsetToOtherReferenceLine() const {
        return offset_to_other_reference_line_;
    }
    void SetOffsetToOtherReferenceLine(const double offset) {
        offset_to_other_reference_line_ = offset;
    }

    // 获取候选路径边界/候选路径数据（可修改/只读版本）
    const std::vector<PathBoundary>& GetCandidatePathBoundaries() const;
    void SetCandidatePathBoundaries(std::vector<PathBoundary>&& candidate_path_boundaries);
    const std::vector<PathData>& GetCandidatePathData() const;
    std::vector<PathData>* MutableCandidatePathData();
    void SetCandidatePathData(std::vector<PathData>&& candidate_path_data);

    // 获取/设置阻塞障碍物
    Obstacle* GetBlockingObstacle() const {
        return blocking_obstacle_;
    }
    void SetBlockingObstacle(const std::string& blocking_obstacle_id);

    // 设置/获取路径借道标志
    bool is_path_lane_borrow() const {
        return is_path_lane_borrow_;
    }
    void set_is_path_lane_borrow(const bool is_path_lane_borrow) {
        is_path_lane_borrow_ = is_path_lane_borrow;
    }

    // 设置自车已在参考线上
    void set_is_on_reference_line() {
        is_on_reference_line_ = true;
    }

    // 获取/设置参考线优先级
    uint32_t GetPriority() const {
        return reference_line_.GetPriority();
    }
    void SetPriority(uint32_t priority) {
        reference_line_.SetPriority(priority);
    }

    // 设置/获取轨迹类型
    void set_trajectory_type(const ADCTrajectory::TrajectoryType trajectory_type) {
        trajectory_type_ = trajectory_type;
    }
    ADCTrajectory::TrajectoryType trajectory_type() const {
        return trajectory_type_;
    }

    // 获取ST图数据（可修改/只读版本）
    StGraphData* mutable_st_graph_data() {
        return &st_graph_data_;
    }
    const StGraphData& st_graph_data() {
        return st_graph_data_;
    }

    // 重叠区域类型枚举（用于不同场景处理）
    enum OverlapType {
        CLEAR_AREA = 1,    // 空旷区域
        CROSSWALK = 2,     // 人行横道
        OBSTACLE = 3,      // 障碍物
        PNC_JUNCTION = 4,  // PNC路口
        SIGNAL = 5,        // 交通信号灯
        STOP_SIGN = 6,     // 停车标志
        YIELD_SIGN = 7,    // 让行标志
        JUNCTION = 8,      // 路口
        AREA = 9,          // 区域
    };

    // 获取首次遇到的重叠区域列表
    const std::vector<std::pair<OverlapType, hdmap::PathOverlap>>& FirstEncounteredOverlaps() const {
        return first_encounter_overlaps_;
    }

    // 根据纵向位置获取PNC路口/普通路口/区域重叠信息
    int GetPnCJunction(const double s, hdmap::PathOverlap* pnc_junction_overlap) const;
    int GetJunction(const double s, hdmap::PathOverlap* junction_overlap) const;
    int GetArea(const double s, hdmap::PathOverlap* area_overlap) const;

    // 获取所有停车决策的SL点
    std::vector<common::SLPoint> GetAllStopDecisionSLPoint() const;

    // 设置转向灯/双闪灯状态
    void SetTurnSignal(const common::VehicleSignal::TurnSignal& turn_signal);
    void SetEmergencyLight();

    // 设置/获取路径可重用标志
    void set_path_reusable(const bool path_reusable) {
        path_reusable_ = path_reusable;
    }
    bool path_reusable() const {
        return path_reusable_;
    }

    // 根据ID和类型获取参考线上的重叠区域
    hdmap::PathOverlap* GetOverlapOnReferenceLine(const std::string& overlap_id, const OverlapType& overlap_type) const;

    // 设置/获取键值/索引/ID
    void set_key(std::size_t key) {
        key_ = key;
    }
    std::size_t key() const {
        return key_;
    }
    void set_index(std::size_t index) {
        index_ = index;
    }
    std::size_t index() const {
        return index_;
    }
    void set_id(std::string id) {
        id_ = id;
    }
    std::string id() const {
        return id_;
    }

    // 获取指定区间内的重叠区域
    void GetRangeOverlaps(std::vector<hdmap::PathOverlap>* path_overlaps, double start_s, double end_s);

    // 获取/修改参考线牵引相关数据
    const std::vector<double>& reference_line_towing_l() const;
    std::vector<double>* mutable_reference_line_towing_l();
    const PathBoundary& reference_line_towing_path_boundary() const;
    PathBoundary* mutable_reference_line_towing_path_boundary();

private:
    // 初始化首次遇到的重叠区域
    void InitFirstOverlaps();

    // 检查是否为变道场景
    bool CheckChangeLane() const;

    // 根据车道转向类型设置转向灯
    void SetTurnSignalBasedOnLaneTurnType(common::VehicleSignal* vehicle_signal) const;

    // 导出车辆信号状态
    void ExportVehicleSignal(common::VehicleSignal* vehicle_signal) const;

    // 判断障碍物是否无关
    bool IsIrrelevantObstacle(const Obstacle& obstacle);

    // 生成决策结果（核心决策逻辑）
    void MakeDecision(DecisionResult* decision_result, PlanningContext* planning_context) const;

    // 生成主要停车决策
    int MakeMainStopDecision(DecisionResult* decision_result) const;

    // 生成任务完成决策
    void MakeMainMissionCompleteDecision(DecisionResult* decision_result, PlanningContext* planning_context) const;

    // 生成紧急停车决策
    void MakeEStopDecision(DecisionResult* decision_result) const;

    // 设置对象决策
    void SetObjectDecisions(ObjectDecisions* object_decisions) const;

    // 辅助添加障碍物（智能指针版本）
    bool AddObstacleHelper(const std::shared_ptr<Obstacle>& obstacle);

    // 获取第一个重叠区域
    bool GetFirstOverlap(const std::vector<hdmap::PathOverlap>& path_overlaps, hdmap::PathOverlap* path_overlap);

    // 判断自车是否在规划车道上
    bool IsEgoOnRoutingLane() const;

private:
    // 路口通行权映射表（静态成员）
    static std::unordered_map<std::string, bool> junction_right_of_way_map_;

    // 车辆状态相关成员
    const common::VehicleState vehicle_state_;
    const common::TrajectoryPoint adc_planning_point_;
    ReferenceLine reference_line_;

    /**
     * @brief 参考线优劣度量值（值越低表示参考线越优）
     */
    double cost_ = 0.0;

    // 参考线可行驶标志
    bool is_drivable_ = true;

    // 路径决策对象
    PathDecision path_decision_;

    // 阻塞障碍物指针
    Obstacle* blocking_obstacle_ = nullptr;

    // 候选路径相关数据
    std::vector<PathBoundary> candidate_path_boundaries_;
    std::vector<PathData> candidate_path_data_;

    // 参考线牵引相关数据
    std::vector<double> reference_line_towing_l_;
    PathBoundary reference_line_towing_path_boundary_;

    // 路径/速度数据
    PathData path_data_;
    PathData fallback_path_data_;
    SpeedData speed_data_;

    // 离散化轨迹
    DiscretizedTrajectory discretized_trajectory_;

    // 机器人安全系统信息
    RSSInfo rss_info_;

    /**
     * @brief 拼接点（规划轨迹起点）相对于参考线的SL边界
     */
    SLBoundary adc_sl_boundary_;

    // 调试信息/延迟统计
    planning_internal::Debug debug_;
    LatencyStats latency_stats_;

    // 车道段信息
    hdmap::RouteSegments lanes_;

    // 自车是否在参考线上/是否为借道路径
    bool is_on_reference_line_ = false;
    bool is_path_lane_borrow_ = false;

    // 通行权状态
    ADCTrajectory::RightOfWayStatus status_ = ADCTrajectory::UNPROTECTED;

    // 与其他参考线的偏移量/优先级成本
    double offset_to_other_reference_line_ = 0.0;
    double priority_cost_ = 0.0;

    // 规划目标/轨迹类型
    PlanningTarget planning_target_;
    ADCTrajectory::TrajectoryType trajectory_type_ = ADCTrajectory::UNKNOWN;

    /**
     * 沿参考线在自车前方首次遇到的重叠区域列表
     */
    std::vector<std::pair<OverlapType, hdmap::PathOverlap>> first_encounter_overlaps_;

    /**
     * @brief 由速度边界决策器生成的数据，用于为不同ST优化器构建ST图
     */
    StGraphData st_graph_data_;

    // 车辆信号状态/巡航速度
    common::VehicleSignal vehicle_signal_;
    double cruise_speed_ = 0.0;
    double base_cruise_speed_ = 0.0;

    // 路径可重用标志/唯一标识
    bool path_reusable_ = false;
    std::string id_ = "";
    std::size_t key_ = 0;
    std::size_t index_ = 0;

    // 禁止拷贝和赋值
    DISALLOW_COPY_AND_ASSIGN(ReferenceLineInfo);
};

}  // namespace planning
}  // namespace apollo
