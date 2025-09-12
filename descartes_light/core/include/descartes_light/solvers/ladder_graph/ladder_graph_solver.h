/*
 * Software License Agreement (Apache License)
 *
 * Copyright (c) 2016, Southwest Research Institute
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
 */
#ifndef DESCARTES_LIGHT_DESCARTES_LIGHT_H
#define DESCARTES_LIGHT_DESCARTES_LIGHT_H

#include <descartes_light/descartes_macros.h>
DESCARTES_IGNORE_WARNINGS_PUSH
#include <thread>
#include <vector>
DESCARTES_IGNORE_WARNINGS_POP

#include <descartes_light/solvers/ladder_graph/ladder_graph.h>
#include <descartes_light/core/solver.h>

namespace descartes_light
{
template <typename FloatType>
class LadderGraphSolver : public Solver<FloatType>
{
public:
  LadderGraphSolver(int num_threads = static_cast<int>(std::thread::hardware_concurrency()));

  BuildStatus buildImpl(const std::vector<typename WaypointSampler<FloatType>::ConstPtr>& trajectory,
                        const std::vector<typename EdgeEvaluator<FloatType>::ConstPtr>& edge_eval,
                        const std::vector<typename StateEvaluator<FloatType>::ConstPtr>& state_eval) override;

  /**
   * @brief Build the ladder graph but skip any failed vertices provided in the input
   * @param trajectory The waypoint samplers that provide discrete samples for each waypoint
   * @param edge_eval The edge evaluators that evaluate the edges between samples
   * @param state_eval The state evaluators that evaluate the samples
   * @param failed_vertices The indices of the vertices to skip (these should be removed from the trajectory, edge_eval, and state_eval prior to calling this function)
   * @return The build status of the graph
   * @note This function modifies the internal graph by removing the rungs corresponding to the failed vertices.
   * @note This function does not modify the input trajectory, edge_eval, or state_eval, so make sure to remove the failed vertices from these inputs before calling this function.
   * @note This function does not attempt to rebuild edges that may now be valid due to the removal of failed vertices.
   * @note This function is useful for scenarios where certain waypoints are known to be infeasible and should be skipped.
   * @note Call this function only after a call to buildImpl that returned failed vertices.
   */
  BuildStatus buildSkipFailure(const std::vector<typename WaypointSampler<FloatType>::ConstPtr>& trajectory,
                        const std::vector<typename EdgeEvaluator<FloatType>::ConstPtr>& edge_eval,
                        const std::vector<typename StateEvaluator<FloatType>::ConstPtr>& state_eval,
                        const std::vector<std::size_t>& failed_vertices);

  SearchResult<FloatType> search() override;

private:
  LadderGraph<FloatType> graph_;
  int num_threads_;
};

using LadderGraphSolverF = LadderGraphSolver<float>;
using LadderGraphSolverD = LadderGraphSolver<double>;

}  // namespace descartes_light

#endif  // DESCARTES_LIGHT_DESCARTES_LIGHT_H
