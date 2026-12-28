#pragma once

// The reference implementation ("reference"): rangefinder, LiDAR, force-torque,
// joint and touch sensors. It returns the true values; an error appears only
// when the definition asks for it (rangefinder accuracy and resolution).
// For hosts that have no other implementation, as the ideal baseline to
// compare implementations against, and as an example of an implementation. It depends on nothing
// but this library's interfaces and nlohmann/json (header-only); the LiDAR
// and the rangefinder measure the world through the host's IRayCaster.
//
// A host links src/reference/reference_implementation.cpp (or the CMake target
// hakoniwa_sensor_adapter_reference) and registers it by name:
//
//   HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);
//   const auto* reference = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)();

#include "hakoniwa/sensor_adapter/reference/reference_force_torque_adapter.hpp"
#include "hakoniwa/sensor_adapter/reference/reference_joint_adapter.hpp"
#include "hakoniwa/sensor_adapter/reference/reference_lidar_adapter.hpp"
#include "hakoniwa/sensor_adapter/reference/reference_rangefinder_adapter.hpp"
#include "hakoniwa/sensor_adapter/reference/reference_touch_adapter.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

namespace hakoniwa::sensor_adapter::reference {

inline std::unique_ptr<ILidarSensorAdapter> create_lidar(const LidarAdapterSetup& setup, std::string& error)
{
    return ReferenceLidarAdapter::create(setup, error);
}

inline std::unique_ptr<IForceTorqueSensorAdapter> create_force_torque(const ForceTorqueAdapterSetup& setup,
                                                                      std::string& error)
{
    return ReferenceForceTorqueAdapter::create(setup, error);
}

inline std::unique_ptr<IRangefinderSensorAdapter> create_rangefinder(const RangefinderAdapterSetup& setup,
                                                                    std::string& error)
{
    return ReferenceRangefinderAdapter::create(setup, error);
}

inline std::unique_ptr<IJointSensorAdapter> create_joint(const JointSensorAdapterSetup& setup, std::string& error)
{
    return ReferenceJointAdapter::create(setup, error);
}

inline std::unique_ptr<ITouchSensorAdapter> create_touch(const TouchAdapterSetup& setup, std::string& error)
{
    return ReferenceTouchAdapter::create(setup, error);
}

/// The descriptor of the reference implementation.
inline const SensorAdapterImplementation& implementation()
{
    static const SensorAdapterImplementation value = [] {
        SensorAdapterImplementation v;
        v.name = "reference";
        v.create_rangefinder = &create_rangefinder;
        v.create_lidar = &create_lidar;
        v.create_force_torque = &create_force_torque;
        v.create_joint = &create_joint;
        v.create_touch = &create_touch;
        return v;
    }();
    return value;
}

}  // namespace hakoniwa::sensor_adapter::reference

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);
