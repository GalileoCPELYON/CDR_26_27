// Copyright 2026 Équipe Galileo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef GALILEO_STRATEGY__PLAYBOOK_HPP_
#define GALILEO_STRATEGY__PLAYBOOK_HPP_

#include <map>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

// A sequence is a named subtree a theme reuses: tree.xml calls it with
// <SubTree ID="..." param="place"/>, and the operator plays it alone while
// preparing the match (ADR-031). Its parameters are the input ports the
// file's <TreeNodesModel> declares for it; each one names a place.
struct SequenceModel
{
  std::string name;
  std::vector<std::string> parameters;
};

// The subtrees an XML file defines, with the parameters it declares for
// them; throws std::invalid_argument on a file that cannot say so plainly.
std::vector<SequenceModel> read_sequences(const std::string & file);

// Everything a theme plays: its sequences, its match tree and its places,
// checked together once at startup so that a mistake stops the bringup, not
// the robot in front of the referee.
class Playbook
{
public:
  // Throws on a malformed file, a sequence defined twice, a parameter left
  // out, any place the tree or a sequence names that `points` lacks, any
  // actuator move the robot's actuators do not offer, or a flag read that
  // nothing sets.
  Playbook(
    Robot * robot, const std::string & tree_file,
    const std::vector<std::string> & sequence_files, PointTable points);

  BT::Tree match_tree();

  // Throws std::invalid_argument, with the reason, unless `places` gives a
  // known place to every parameter of a known sequence and nothing else, and
  // every place it recalibrates from names a wall.
  BT::Tree sequence_tree(
    const std::string & name, const std::map<std::string, std::string> & places);

  const PointTable & points() const {return points_;}
  const std::vector<SequenceModel> & sequences() const {return sequences_;}
  // Places the match tree visits, in order, sequences included; a place
  // repeated right after itself (a retry) shows once.
  const std::vector<std::string> & route() const {return route_;}

private:
  // sequence_tree without the check that recalibrations name a wall.
  BT::Tree build_sequence(
    const std::string & name, const std::map<std::string, std::string> & places);

  BT::BehaviorTreeFactory factory_;
  PointTable points_;
  std::vector<SequenceModel> sequences_;
  std::string main_tree_;
  std::vector<std::string> route_;
};

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__PLAYBOOK_HPP_
