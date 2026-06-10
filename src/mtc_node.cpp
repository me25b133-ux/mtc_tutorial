#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();
  void setupPlanningScene();

private:
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
};

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

void MTCTaskNode::setupPlanningScene()
{
  // Add a cylinder to the planning scene for the robot to pick up
  moveit_msgs::msg::CollisionObject object;
  object.id = "object";
  object.header.frame_id = "world";
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  // Cylinder: height=0.1m, radius=0.02m
  object.primitives[0].dimensions = { 0.1, 0.02 };

  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.5;
  pose.position.y = -0.25;
  pose.orientation.w = 1.0;
  object.pose = pose;

  moveit::planning_interface::PlanningSceneInterface psi;
  psi.applyCollisionObject(object);
}

void MTCTaskNode::doTask()
{
  task_ = createTask();

  // Initialise the task — validates stage connections and properties
  try
  {
    task_.init();
  }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }

  // Plan up to 5 complete solutions
  if (!task_.plan(5))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }

  // Publish best solution to RViz for visualization
  task_.introspection().publishSolution(*task_.solutions().front());

  // Execute the best solution
  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }
}

mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("pick and place");
  task.loadRobotModel(node_);

  // Planning group names (must match SRDF)
  const auto& arm_group_name = "panda_arm";
  const auto& hand_group_name = "hand";
  const auto& hand_frame = "panda_hand";

  // Set top-level task properties — child stages inherit these
  task.setProperty("group", arm_group_name);
  task.setProperty("eef", hand_group_name);
  task.setProperty("ik_frame", hand_frame);

  // -------------------------------------------------------
  // STAGE 1: CurrentState (Generator)
  // Captures the live robot state and planning scene snapshot
  // -------------------------------------------------------
  mtc::Stage* current_state_ptr = nullptr;
  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current state");
  current_state_ptr = stage_state_current.get();
  task.add(std::move(stage_state_current));

  // -------------------------------------------------------
  // Define the three solvers we'll use across stages
  // -------------------------------------------------------

  // Full OMPL pipeline — for free-space arm motions
  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);

  // Simple joint interpolation — for trivial gripper open/close motions
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  // Cartesian path planner — for straight-line approach/lift/retreat motions
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(1.0);
  cartesian_planner->setMaxAccelerationScalingFactor(1.0);
  cartesian_planner->setStepSize(0.01);  // 1cm interpolation steps

  // -------------------------------------------------------
  // STAGE 2: Open Hand (Propagator)
  // Interpolate gripper joints to the named "open" SRDF pose
  // -------------------------------------------------------
  auto stage_open_hand = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
  stage_open_hand->setGroup(hand_group_name);
  stage_open_hand->setGoal("open");
  task.add(std::move(stage_open_hand));

  // -------------------------------------------------------
  // STAGE 3: Move to Pick (Connector)
  // OMPL free-space plan bridging the current state
  // to the pre-grasp configuration computed by stages ahead
  // -------------------------------------------------------
  auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
      "move to pick",
      mtc::stages::Connect::GroupPlannerVector{ { arm_group_name, sampling_planner } });
  stage_move_to_pick->setTimeout(5.0);
  stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(stage_move_to_pick));

  // Pointer saved so GeneratePlacePose can later reference
  // the state at which the object gets attached to the hand
  mtc::Stage* attach_object_stage = nullptr;

  // -------------------------------------------------------
  // SERIAL CONTAINER: Pick Object
  // All sub-stages must succeed end-to-end for the pick
  // to be considered a valid solution
  // -------------------------------------------------------
  {
    auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
    // Expose task-level properties into this container's namespace
    task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
    grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    // ---------------------------------------------------
    // STAGE 4a: Approach Object (Propagator)
    // Move hand straight forward (hand-frame Z) by 10–15cm
    // Plans backwards from the grasp pose
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
      stage->properties().set("marker_ns", "approach_object");
      stage->properties().set("link", hand_frame);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(0.1, 0.15);

      // Direction: +Z in the hand frame = forward out of the palm
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = 1.0;
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 4b: Generate Grasp Pose + Compute IK (Generator + Wrapper)
    // GenerateGraspPose samples candidate grasp orientations
    // every 15° around the cylinder.
    // ComputeIK wraps it and solves joint angles for each pose.
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      stage->properties().set("marker_ns", "grasp_pose");
      stage->setPreGraspPose("open");
      stage->setObject("object");
      stage->setAngleDelta(M_PI / 12);  // 15° increments → 24 candidate poses
      stage->setMonitoredStage(current_state_ptr);  // reads object pose from CurrentState

      // Transform from panda_hand link to actual fingertip grasp point:
      // rotate 90° on each axis to align fingers with cylinder,
      // translate 10cm along Z to reach fingertip position
      Eigen::Isometry3d grasp_frame_transform;
      Eigen::Quaterniond q = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()) *
                             Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) *
                             Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ());
      grasp_frame_transform.linear() = q.matrix();
      grasp_frame_transform.translation().z() = 0.1;

      // IK wrapper: solve joint angles for each candidate grasp pose
      auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
      wrapper->setMaxIKSolutions(8);       // try up to 8 IK solutions per pose
      wrapper->setMinSolutionDistance(1.0); // discard solutions too similar to each other
      wrapper->setIKFrame(grasp_frame_transform, hand_frame);
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      grasp->insert(std::move(wrapper));
    }

    // ---------------------------------------------------
    // STAGE 4c: Allow Collision (hand ↔ object)
    // Without this, any contact between fingers and cylinder
    // is treated as a collision and the plan is rejected
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
      stage->allowCollisions(
          "object",
          task.getRobotModel()->getJointModelGroup(hand_group_name)
              ->getLinkModelNamesWithCollisionGeometry(),
          true);  // true = allow (disable collision checking for this pair)
      grasp->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 4d: Close Hand (Propagator)
    // Interpolate gripper joints to the named "close" SRDF pose
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
      stage->setGroup(hand_group_name);
      stage->setGoal("close");
      grasp->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 4e: Attach Object
    // Rigidly attach the cylinder to panda_hand.
    // From here MoveIt treats the cylinder as part of the robot.
    // Save pointer for GeneratePlacePose to reference later.
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject("object", hand_frame);
      attach_object_stage = stage.get();
      grasp->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 4f: Lift Object (Propagator)
    // Move straight up in world Z by 10–30cm
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(0.1, 0.3);
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "lift_object");

      // Direction: +Z in world frame = straight up
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.z = 1.0;
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }

    task.add(std::move(grasp));
  }

  // -------------------------------------------------------
  // STAGE 5: Move to Place (Connector)
  // OMPL free-space plan from post-lift state to pre-place state
  // Both arm and hand groups declared (hand stays closed)
  // -------------------------------------------------------
  {
    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
        "move to place",
        mtc::stages::Connect::GroupPlannerVector{
            { arm_group_name, sampling_planner },
            { hand_group_name, interpolation_planner } });
    stage_move_to_place->setTimeout(5.0);
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage_move_to_place));
  }

  // -------------------------------------------------------
  // SERIAL CONTAINER: Place Object
  // -------------------------------------------------------
  {
    auto place = std::make_unique<mtc::SerialContainer>("place object");
    task.properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
    place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    // ---------------------------------------------------
    // STAGE 6a: Generate Place Pose + Compute IK
    // Place the cylinder 0.5m in Y from its current position
    // IK is solved to position the object (not just the hand)
    // at the target pose
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      stage->properties().set("marker_ns", "place_pose");
      stage->setObject("object");

      // Target pose defined in the object's own frame, offset 0.5m in Y
      geometry_msgs::msg::PoseStamped target_pose_msg;
      target_pose_msg.header.frame_id = "object";
      target_pose_msg.pose.position.y = 0.5;
      target_pose_msg.pose.orientation.w = 1.0;
      stage->setPose(target_pose_msg);
      stage->setMonitoredStage(attach_object_stage);  // knows how object is held

      auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
      wrapper->setMaxIKSolutions(2);
      wrapper->setMinSolutionDistance(1.0);
      wrapper->setIKFrame("object");  // IK positions the object, not the hand link
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      place->insert(std::move(wrapper));
    }

    // ---------------------------------------------------
    // STAGE 6b: Open Hand (Propagator)
    // Release the object
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
      stage->setGroup(hand_group_name);
      stage->setGoal("open");
      place->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 6c: Forbid Collision (hand ↔ object)
    // Re-enable collision checking now that we're releasing
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
      stage->allowCollisions(
          "object",
          task.getRobotModel()->getJointModelGroup(hand_group_name)
              ->getLinkModelNamesWithCollisionGeometry(),
          false);  // false = forbid (re-enable collision checking)
      place->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 6d: Detach Object
    // Remove the rigid attachment — cylinder is now an
    // independent collision object in the scene again
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      stage->detachObject("object", hand_frame);
      place->insert(std::move(stage));
    }

    // ---------------------------------------------------
    // STAGE 6e: Retreat (Propagator)
    // Move arm straight back in -X world direction by 10–30cm
    // ---------------------------------------------------
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(0.1, 0.3);
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "retreat");

      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.x = -0.5;
      stage->setDirection(vec);
      place->insert(std::move(stage));
    }

    task.add(std::move(place));
  }

  // -------------------------------------------------------
  // STAGE 7: Return Home (Propagator)
  // Move arm back to the "ready" named SRDF pose
  // -------------------------------------------------------
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage->setGoal("ready");
    task.add(std::move(stage));
  }

  return task;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);

  // MultiThreadedExecutor runs in a background thread so the node
  // keeps spinning (processing ROS2 messages) while doTask() blocks
  // in the main thread during planning and execution
  rclcpp::executors::MultiThreadedExecutor executor;
  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  mtc_task_node->setupPlanningScene();
  mtc_task_node->doTask();

  spin_thread->join();
  rclcpp::shutdown();
  return 0;
}
