/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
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

#include "modules/planning/scenarios/valet_parking/valet_parking_scenario.h"

#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/scenarios/valet_parking/stage_approaching_parking_spot.h"
#include "modules/planning/scenarios/valet_parking/stage_parking.h"

namespace apollo {
namespace planning {

using apollo::common::VehicleState;
using apollo::common::math::Vec2d;
using apollo::hdmap::ParkingSpaceInfoConstPtr;
using apollo::hdmap::Path;
using apollo::hdmap::PathOverlap;

bool ValetParkingScenario::Init(std::shared_ptr<DependencyInjector> injector, const std::string& name) {
    if (init_) {
        return true;
    }

    if (!Scenario::Init(injector, name)) {
        AERROR << "failed to init scenario" << Name();
        return false;
    }

    if (!Scenario::LoadConfig<ScenarioValetParkingConfig>(&context_.scenario_config)) {
        AERROR << "fail to get config of scenario" << Name();
        return false;
    }
    hdmap_ = hdmap::HDMapUtil::BaseMapPtr();
    CHECK_NOTNULL(hdmap_);
    init_ = true;
    return true;
}

bool ValetParkingScenario::IsTransferable(const Scenario* const other_scenario, const Frame& frame) {
    const auto& nearby_path = frame.reference_line_info().front().reference_line().map_path();

    auto obstacles = frame.obstacles();
    auto parking_overlaps = nearby_path.parking_space_overlaps();

    if (!parking_overlaps.empty()) {
        // 1. 创建并配置泊车命令
        auto* parking_cmd = frame.local_view().planning_command->mutable_parking_command();

        std::vector<Vec2d> parking_overlap_null;
        std::string parking_overlap_null_id;
        double ask = 0, a = 0, b = 0;
        auto num = 0;
        for (auto& parking_overlap : parking_overlaps) {
            double x2 = 0;
            double y2 = 0;
            bool IS_null = false;

            const hdmap::HDMap* hdmap = hdmap::HDMapUtil::BaseMapPtr();
            hdmap::Id id;
            id.set_id(parking_overlap.object_id);

            // 获取停车位信息
            ParkingSpaceInfoConstPtr target_parking_spot_ptr = hdmap->GetParkingSpaceById(id);
            Vec2d left_bottom_point = target_parking_spot_ptr->polygon().points().at(0);
            Vec2d right_bottom_point = target_parking_spot_ptr->polygon().points().at(1);
            Vec2d right_top_point = target_parking_spot_ptr->polygon().points().at(2);
            Vec2d left_top_point = target_parking_spot_ptr->polygon().points().at(3);
            // 计算停车位中心点
            Vec2d center_point = (left_bottom_point + right_bottom_point + right_top_point + left_top_point) / 4.0;
            a = left_bottom_point.x() - right_top_point.x();
            b = left_bottom_point.y() - right_top_point.y();
            x2 = center_point.x();
            y2 = center_point.y();
            if (a < 0) {
                a = a - 2 * a;
            }
            if (b < 0) {
                b = b - 2 * b;
            }

            for (auto& obstacle : obstacles) {
                double x1 = obstacle->PerceptionBoundingBox().center_x();
                double y1 = obstacle->PerceptionBoundingBox().center_y();

                if (a > b) {
                    if (x2 - x1 < a - 1.5 && -a + 1.5 < x2 - x1) {
                        if (y2 - y1 < b - 1 && -b + 1 < y2 - y1) {
                            if (parking_overlap.object_id == "ParkingSpace_85") {
                            }

                            IS_null = true;

                            break;
                        }
                    }
                }

                if (b > a) {
                    if (y2 - y1 < b && -b < y2 - y1) {
                        if (x2 - x1 < 2.5 && -2.5 < x2 - x1) {
                            IS_null = true;

                            break;
                        }
                    }
                }
            }

            if (IS_null) {
                continue;
            }

            num = num + 1;

            if (num == 1) {
                parking_overlap_null_id = parking_overlap.object_id;
            }
            Vec2d x2y2 = Vec2d(x2, y2);
            parking_overlap_null.push_back(x2y2);

            /*
            double a1 = parking_overlap_null.front().x();
            double b1 = parking_overlap_null.front().y();
            for (Vec2d& item : parking_overlap_null) {
                if (item.x() == a1 && item.y() == b1) {
                    continue;
                }
                if (item.y() - b1 < 1 && -1 > item.y() - b1) {
                    if (item.x() - a1 < 5 && -5 > item.x() - a1) {
                        remove(parking_overlap_null.begin(), parking_overlap_null.end(), item);
                        remove(parking_overlap_null.begin(), parking_overlap_null.end(), Vec2d(a1, b1));
                        parking_overlap_null_id = "0";
                        continue;
                    }
                }
                a1 = item.x();
                b1 = item.y();
            }*/
        }

        // parking_cmd->set_parking_spot_id(parking_overlaps.front().object_id);
        parking_cmd->set_parking_spot_id(parking_overlap_null_id);
        // 3. 可选的配置示例：设置泊车类型和目标速度
    }

    // 检查泊车命令

    if (!frame.local_view().planning_command->has_parking_command()) {
        return false;
    }

    if (other_scenario == nullptr || frame.reference_line_info().empty()) {
        return false;
    }

    std::string target_parking_spot_id;
    if (frame.local_view().planning_command->has_parking_command()
        && frame.local_view().planning_command->parking_command().has_parking_spot_id()) {
        target_parking_spot_id = frame.local_view().planning_command->parking_command().parking_spot_id();
    } else {
        return false;
    }

    if (target_parking_spot_id.empty()) {
        return false;
    }

    // const auto& nearby_path = frame.reference_line_info().front().reference_line().map_path();
    PathOverlap parking_space_overlap;
    const auto& vehicle_state = frame.vehicle_state();

    if (!SearchTargetParkingSpotOnPath(nearby_path, target_parking_spot_id, &parking_space_overlap)) {
        return false;
    }
    double parking_spot_range_to_start = context_.scenario_config.parking_spot_range_to_start();
    if (!CheckDistanceToParkingSpot(
                frame, vehicle_state, nearby_path, parking_spot_range_to_start, parking_space_overlap)) {
        return false;
    }
    context_.target_parking_spot_id = target_parking_spot_id;
    return true;
}

bool ValetParkingScenario::SearchTargetParkingSpotOnPath(
        const Path& nearby_path,
        const std::string& target_parking_id,
        PathOverlap* parking_space_overlap) {
    const auto& parking_space_overlaps = nearby_path.parking_space_overlaps();
    for (const auto& parking_overlap : parking_space_overlaps) {
        if (parking_overlap.object_id == target_parking_id) {
            *parking_space_overlap = parking_overlap;
            return true;
        }
    }
    return false;
}

bool ValetParkingScenario::CheckDistanceToParkingSpot(
        const Frame& frame,
        const VehicleState& vehicle_state,
        const Path& nearby_path,
        const double parking_start_range,
        const PathOverlap& parking_space_overlap) {
    // TODO(Jinyun) parking overlap s are wrong on map, not usable
    const hdmap::HDMap* hdmap = hdmap::HDMapUtil::BaseMapPtr();
    hdmap::Id id;
    double center_point_s, center_point_l;
    id.set_id(parking_space_overlap.object_id);
    ParkingSpaceInfoConstPtr target_parking_spot_ptr = hdmap->GetParkingSpaceById(id);
    Vec2d left_bottom_point = target_parking_spot_ptr->polygon().points().at(0);
    Vec2d right_bottom_point = target_parking_spot_ptr->polygon().points().at(1);
    Vec2d right_top_point = target_parking_spot_ptr->polygon().points().at(2);
    Vec2d left_top_point = target_parking_spot_ptr->polygon().points().at(3);
    Vec2d center_point = (left_bottom_point + right_bottom_point + right_top_point + left_top_point) / 4.0;
    nearby_path.GetNearestPoint(center_point, &center_point_s, &center_point_l);
    double vehicle_point_s = 0.0;
    double vehicle_point_l = 0.0;
    Vec2d vehicle_vec(vehicle_state.x(), vehicle_state.y());
    nearby_path.GetNearestPoint(vehicle_vec, &vehicle_point_s, &vehicle_point_l);
    if (std::abs(center_point_s - vehicle_point_s) < parking_start_range) {
        return true;
    }
    return false;
}

}  // namespace planning
}  // namespace apollo