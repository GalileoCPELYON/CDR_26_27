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

#include <tinyxml2.h>

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "galileo_strategy/leaves.hpp"
#include "galileo_strategy/playbook.hpp"

namespace galileo_strategy
{

namespace
{

struct TreeFile
{
  std::string main_tree;
  std::vector<SequenceModel> trees;
};

std::string attribute(const tinyxml2::XMLElement & element, const char * name)
{
  const char * value = element.Attribute(name);
  return value == nullptr ? std::string() : std::string(value);
}

TreeFile read_tree_file(const std::string & file)
{
  tinyxml2::XMLDocument document;
  if (document.LoadFile(file.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::invalid_argument(file + ": " + document.ErrorStr());
  }
  const auto * root = document.RootElement();
  if (root == nullptr || std::string(root->Name()) != "root") {
    throw std::invalid_argument(file + ": the root element must be <root>");
  }
  TreeFile read{attribute(*root, "main_tree_to_execute"), {}};
  std::set<std::string> ids;
  for (auto * tree = root->FirstChildElement("BehaviorTree"); tree != nullptr;
    tree = tree->NextSiblingElement("BehaviorTree"))
  {
    const auto id = attribute(*tree, "ID");
    if (id.empty() || !ids.insert(id).second) {
      throw std::invalid_argument(file + ": every <BehaviorTree> needs its own ID");
    }
    read.trees.push_back({id, {}});
  }
  const auto * model = root->FirstChildElement("TreeNodesModel");
  for (auto * subtree = model == nullptr ? nullptr : model->FirstChildElement("SubTree");
    subtree != nullptr; subtree = subtree->NextSiblingElement("SubTree"))
  {
    const auto id = attribute(*subtree, "ID");
    const auto found = std::find_if(
      read.trees.begin(), read.trees.end(),
      [&](const SequenceModel & tree) {return tree.name == id;});
    if (found == read.trees.end()) {
      throw std::invalid_argument(file + ": the model of " + id + " has no <BehaviorTree>");
    }
    for (auto * port = subtree->FirstChildElement(); port != nullptr;
      port = port->NextSiblingElement())
    {
      // A parameter only ever brings a place in (ADR-031).
      if (std::string(port->Name()) != "input_port" || attribute(*port, "name").empty()) {
        throw std::invalid_argument(
                file + ": the parameters of " + id + " must be named <input_port>");
      }
      found->parameters.push_back(attribute(*port, "name"));
    }
  }
  return read;
}

std::string joined(const std::vector<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : ", ") + name;
  }
  return text;
}

void require_known_places(
  BT::Tree & tree, const PointTable & points, const std::string & what, bool parameters = true)
{
  const auto unknown = unknown_targets(tree, points);
  if (!unknown.empty()) {
    throw std::invalid_argument(what + " names unknown places: " + joined(unknown));
  }
  const auto wall_less = targets_without_wall(tree, points, parameters);
  if (!wall_less.empty()) {
    throw std::invalid_argument(
            what + " recalibrates from places that name no wall: " + joined(wall_less));
  }
  const auto misplaced = misplaced_stone_moves(tree, points, parameters);
  if (!misplaced.empty()) {
    throw std::invalid_argument(what + " moves stones at wrong places: " + joined(misplaced));
  }
}

void require_known_actuators(
  BT::Tree & tree, const ActuatorTable & actuators, const std::string & what)
{
  const auto conflicts = conflicting_resources(tree);
  if (!conflicts.empty()) {
    throw std::invalid_argument(what + " commands resources in parallel: " + joined(conflicts));
  }
  const auto unknown = unknown_actuator_moves(tree, actuators);
  if (!unknown.empty()) {
    throw std::invalid_argument(
            what + " moves actuators robot.yaml does not describe: " + joined(unknown));
  }
  const auto unplaced = construction_moves_without_put(tree, actuators);
  if (!unplaced.empty()) {
    throw std::invalid_argument(
            what + " lifts held stones past 350 mm without putting them on a tower or a "
            "wall: " + joined(unplaced));
  }
}

void require_known_paces(
  BT::Tree & tree, const std::vector<std::string> & paces, const std::string & what)
{
  const auto unknown = unknown_paces(tree, paces);
  if (!unknown.empty()) {
    throw std::invalid_argument(
            what + " names paces robot.yaml does not describe: " + joined(unknown));
  }
}

}  // namespace

std::vector<SequenceModel> read_sequences(const std::string & file)
{
  return read_tree_file(file).trees;
}

Playbook::Playbook(
  Robot * robot, const std::string & tree_file,
  const std::vector<std::string> & sequence_files, PointTable points)
: points_(std::move(points))
{
  if (points_.names().empty()) {
    throw std::invalid_argument("a theme needs at least one place");
  }
  register_leaves(factory_, robot);
  std::set<std::string> names;
  for (const auto & file : sequence_files) {
    for (auto & sequence : read_sequences(file)) {
      if (!names.insert(sequence.name).second) {
        throw std::invalid_argument(file + ": sequence " + sequence.name + " is defined twice");
      }
      sequences_.push_back(std::move(sequence));
    }
    factory_.registerBehaviorTreeFromFile(file);
  }
  const auto match = read_tree_file(tree_file);
  for (const auto & tree : match.trees) {
    if (names.count(tree.name) > 0) {
      throw std::invalid_argument(tree_file + ": " + tree.name + " is already a sequence");
    }
  }
  main_tree_ = match.main_tree.empty() && match.trees.size() == 1 ?
    match.trees.front().name : match.main_tree;
  if (main_tree_.empty()) {
    throw std::invalid_argument(tree_file + ": main_tree_to_execute is missing");
  }
  factory_.registerBehaviorTreeFromFile(tree_file);
  // Each sequence is built alone with every parameter set to a known place:
  // a literal place it names, or a parameter it reads without declaring it,
  // shows up here as an unknown place. Whether a parameter's place names a
  // wall is up to whoever gives it: the match tree below, or the operator.
  std::set<std::string> written;
  std::map<std::string, std::string> read;
  auto remember_flags = [&](BT::Tree & tree, const std::string & what) {
      for (const auto & flag : flags_written(tree)) {
        written.insert(flag);
      }
      for (const auto & flag : flags_read(tree)) {
        read.emplace(flag, what);
      }
    };
  for (const auto & sequence : sequences_) {
    std::map<std::string, std::string> places;
    for (const auto & parameter : sequence.parameters) {
      places[parameter] = points_.names().front();
    }
    auto tree = build_sequence(sequence.name, places);
    require_known_places(tree, points_, "sequence " + sequence.name, false);
    require_known_actuators(tree, robot->actuators(), "sequence " + sequence.name);
    require_known_paces(tree, robot->paces(), "sequence " + sequence.name);
    remember_flags(tree, "sequence " + sequence.name);
  }
  auto tree = match_tree();
  require_known_places(tree, points_, tree_file);
  require_known_actuators(tree, robot->actuators(), tree_file);
  require_known_paces(tree, robot->paces(), tree_file);
  remember_flags(tree, tree_file);
  // A flag nothing ever raises would always read lowered: a misspelling.
  for (const auto & [flag, what] : read) {
    if (written.count(flag) == 0) {
      throw std::invalid_argument(what + " reads flag " + flag + ", which nothing sets");
    }
  }
  route_ = navigation_targets(tree);
  // A step tried again after a blockage, or replaced by the next step's own
  // place, is one visit on the map, not two.
  route_.erase(std::unique(route_.begin(), route_.end()), route_.end());
}

BT::Tree Playbook::match_tree()
{
  return factory_.createTree(main_tree_);
}

BT::Tree Playbook::sequence_tree(
  const std::string & name, const std::map<std::string, std::string> & places)
{
  auto tree = build_sequence(name, places);
  const auto wall_less = targets_without_wall(tree, points_);
  if (!wall_less.empty()) {
    throw std::invalid_argument(
            name + " recalibrates from places that name no wall: " + joined(wall_less));
  }
  const auto misplaced = misplaced_stone_moves(tree, points_);
  if (!misplaced.empty()) {
    throw std::invalid_argument(name + " moves stones at wrong places: " + joined(misplaced));
  }
  return tree;
}

BT::Tree Playbook::build_sequence(
  const std::string & name, const std::map<std::string, std::string> & places)
{
  const auto found = std::find_if(
    sequences_.begin(), sequences_.end(),
    [&](const SequenceModel & sequence) {return sequence.name == name;});
  if (found == sequences_.end()) {
    throw std::invalid_argument("unknown sequence " + name);
  }
  auto blackboard = BT::Blackboard::create();
  for (const auto & parameter : found->parameters) {
    const auto place = places.find(parameter);
    if (place == places.end()) {
      throw std::invalid_argument(name + " needs a place for " + parameter);
    }
    if (!points_.contains(place->second)) {
      throw std::invalid_argument("unknown place " + place->second);
    }
    blackboard->set(parameter, place->second);
  }
  for (const auto & [parameter, place] : places) {
    if (std::find(found->parameters.begin(), found->parameters.end(), parameter) ==
      found->parameters.end())
    {
      throw std::invalid_argument(name + " has no parameter " + parameter);
    }
  }
  try {
    return factory_.createTree(name, blackboard);
  } catch (const BT::BehaviorTreeException & error) {
    throw std::invalid_argument(name + ": " + error.what());
  }
}

}  // namespace galileo_strategy
