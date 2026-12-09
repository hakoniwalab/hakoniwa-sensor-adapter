#pragma once

#include <cstdint>
#include <string>

#include "hakoniwa/sensor_adapter/camera_sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter {

/**
 * Camera-frame sensors: one capture returns several images of the same
 * moment together (colour, depth, segmentation), from a camera that may own
 * its rendering world (lens, exposure, weather, materials).
 *
 * The single-image cameras (IRgbCameraSensorAdapter, IDepthCameraSensorAdapter)
 * stay as they are. Use this interface when the images of one capture must
 * agree in time and pose, or when the implementation draws a world of its
 * own and needs the moving objects of the step from the host.
 *
 * How the implementation draws (in this process, in another process, on which
 * GPU) is its own business and is not visible here. It may still use the
 * host's ray caster or renderer, declared in its capability table.
 */

/// Setup of a camera-frame adapter (sensor_name is "camera" by default).
struct CameraFrameAdapterSetup : RangeImageAdapterSetup {
    CameraFrameAdapterSetup() { sensor_name = "camera"; }
};

/// A moving object of the host's world at the current step.
struct SceneObject {
    /// Stable name of the object in the host (for example a vehicle name).
    std::string name;
    /// What it looks like, as the implementation's model catalogue names it.
    std::string model;
    /// Object origin [m], world NWU.
    Vector3 position_world{};
    /// Rotation from the world (NWU) to the object axes (FLU), as in SensorPoseTruth.
    Quaternion orientation_world_to_object{};
};

/// One joint position of the host's world at the current step.
struct SceneJoint {
    /// Joint name as the implementation's models name it.
    std::string name;
    /// [rad] for a revolute joint, [m] for a prismatic joint.
    double position{0.0};
};

/**
 * @brief Truth for one physics step of a camera-frame sensor.
 *
 * objects and joints belong to the host and are valid during step() only.
 * The vehicle that carries the camera is not in objects.
 */
struct CameraSceneTruth {
    /// The camera rig's reference pose and the time of this step.
    SensorPoseTruth pose{};
    const SceneObject* objects{nullptr};
    std::uint32_t object_count{0};
    const SceneJoint* joints{nullptr};
    std::uint32_t joint_count{0};
};

/// What a segmentation label identifies.
enum class SegmentationLabel : std::uint8_t {
    /// A stable id per object (the host's object, as RayHit::object_id).
    kObject = 0,
    /// A class id from the implementation's class table (road, vehicle, person, ...).
    kClass = 1,
};

/**
 * @brief One segmentation image, shaped like sensor_msgs/Image (32SC1) with CameraInfo.
 *
 * data belongs to the adapter and stays valid until its next step(). Held between frames.
 */
struct SegmentationImage {
    bool updated{false};
    std::uint64_t sample_time_ns{0};
    SegmentationLabel label{SegmentationLabel::kObject};
    std::uint32_t width{0};
    std::uint32_t height{0};
    /// width * height labels, rows from top to bottom; -1 where nothing is drawn.
    const std::int32_t* data{nullptr};
    CameraInfo info{};
    /// SensorFlag bits.
    std::uint32_t flags{0};
};

/**
 * @brief The images of one camera for one capture.
 *
 * The images named in outputs show the same physics state and have the same
 * sample time; the others are empty (data nullptr, updated false).
 */
struct CameraFrame {
    /// Name of the camera in the rig ("" for a single camera); hosts add it to the frame id.
    std::string camera_name;
    /// RenderOutput bits: which of the images below this camera produces.
    std::uint32_t outputs{0};
    RgbImage rgb{};
    DepthImage depth{};
    SegmentationImage segmentation{};
};

/**
 * @brief The frames of one camera rig (1..N cameras) for one step.
 *
 * frames belongs to the adapter and stays valid until its next step().
 */
struct CameraFrames {
    const CameraFrame* frames{nullptr};
    std::uint32_t count{0};
};

/// What a camera-frame adapter implements. A feature it lacks is declared false, never faked.
struct CameraFrameAdapterCapabilities {
    /// RenderOutput bits the adapter can produce.
    std::uint32_t outputs{0};
    /// Largest number of cameras in one rig.
    std::uint32_t max_cameras{1};
    bool requires_ray_caster{false};
    bool requires_renderer{false};
    /// Draws the moving objects passed in CameraSceneTruth (otherwise it ignores them).
    bool scene_objects{false};
    /// Poses joints of its models from CameraSceneTruth.
    bool scene_joints{false};
    /// Segmentation labels it can produce.
    bool object_labels{false};
    bool class_labels{false};
    bool noise{false};
    /// Lens distortion and non-pinhole projections (CameraInfo carries the model).
    bool lens_distortion{false};
    bool deterministic_with_seed{false};
    bool thread_safe_across_instances{false};
};

/// One camera rig (1..N cameras) of one vehicle that returns camera frames;
/// truth carries the rig's reference pose and the moving objects of the step.
class ICameraFrameSensorAdapter : public ISensorAdapter {
public:
    virtual bool step(const CameraSceneTruth& truth, CameraFrames& out, std::string& error) = 0;

    virtual CameraFrameAdapterCapabilities capabilities() const = 0;
};

}  // namespace hakoniwa::sensor_adapter
