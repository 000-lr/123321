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
#include "modules/planning/tasks/open_space_roi_decider/open_space_roi_decider.h"

#include "gtest/gtest.h"

namespace apollo {
namespace planning {

class OpenSpaceRoiDeciderTest : public ::testing::Test {
public:
    virtual void SetUp() {
        injector_ = std::make_shared<DependencyInjector>();
    }

protected:
    OpenSpaceRoiDeciderConfig config_;
    std::shared_ptr<DependencyInjector> injector_;
};

TEST_F(OpenSpaceRoiDeciderTest, Init) {
    OpenSpaceRoiDecider open_space_roi_decider;
    open_space_roi_decider.Init(
            "scenarios/lane_follow_scenario/conf/lane_follow_stage", "OPEN_SPACE_ROI_DECIDER", injector_);
    EXPECT_EQ(open_space_roi_decider.Name(), "OPEN_SPACE_ROI_DECIDER");
}

}  // namespace planning
}  // namespace apollo
// 获取第一条参考线信息
/*  const auto &ref_line_info = frame->reference_line_info().front();

  auto current_lane = ref_line_info.Lanes().front().lane;

  hdmap::Lane::LaneTurn turn_type = current_lane->lane().turn();
  double ntmd = 0;
  if (turn_type == hdmap::Lane::NO_TURN && current_lane->lane().right_neighbor_forward_lane_id().empty()) {
      ADEBUG << "Implicit right turn detected due to missing right neighbor lane";
      AINFO << "UIGFTHDGF";
      ntmd++;
  }*/