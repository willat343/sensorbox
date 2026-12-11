#ifndef SENSORBOX_IMPL_ROS2_DECODER_IMPL_HPP
#define SENSORBOX_IMPL_ROS2_DECODER_IMPL_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cppbox/exceptions.hpp>

#include "sensorbox/impl/ros2_decoder.hpp"
#include "sensorbox/impl/sensorbox.hpp"

namespace sensorbox {

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(Eigen::Ref<Eigen::Vector3d> out) {
    // geometry_msgs/Point, geometry_msgs/Vector3
    out[0] = read<double>();
    out[1] = read<double>();
    out[2] = read<double>();
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(Eigen::Quaterniond& out) {
    // geometry_msgs/Quaternion
    out.x() = read<double>();
    out.y() = read<double>();
    out.z() = read<double>();
    out.w() = read<double>();
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(Eigen::Isometry3d& out) {
    Eigen::Vector3d t;
    Eigen::Quaterniond q;
    if (msg_type() == "geometry_msgs/Pose") {
        decode_internal_to("geometry_msgs/Point", t);
        decode_internal_to("geometry_msgs/Quaternion", q);
    } else if (msg_type() == "geometry_msgs/PoseWithCovariance") {
        decode_internal_to("geometry_msgs/Point", t);
        decode_internal_to("geometry_msgs/Quaternion", q);
        ignore<double>(36);  // covariance
    } else if (msg_type() == "geometry_msgs/Transform") {
        decode_internal_to("geometry_msgs/Vector3", t);
        decode_internal_to("geometry_msgs/Quaternion", q);
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to Eigen::Isometry3d.");
    }
    out = Eigen::Isometry3d::TranslationType{t} * q;
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(std::vector<ActuatorMeasurement>& out) {
    if (msg_type() == "unitree_go/LowState") {
        ignore<uint8_t>(2);             // head
        ignore<uint8_t>();              // level_flag
        ignore<uint8_t>();              // frame_reserve
        ignore<uint32_t>(2);            // sn
        ignore<uint32_t>(2);            // version
        ignore<uint16_t>();             // bandwidth
        ignore("unitree_go/IMUState");  // imu_state
        // The motors of the legs, in the order of the message, named as the joints of the manufacturer's models
        static constexpr auto unitree_go_leg_joint_names = std::to_array<std::string_view>({"FR_hip_joint",
                "FR_thigh_joint", "FR_calf_joint", "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "RR_hip_joint",
                "RR_thigh_joint", "RR_calf_joint", "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"});
        out.resize(unitree_go_leg_joint_names.size());
        for (std::size_t i = 0; i < unitree_go_leg_joint_names.size(); ++i) {
            out[i].name() = unitree_go_leg_joint_names[i];
            out[i].set_actuator_type(ActuatorType::QUASI_DIRECT_DRIVE);
            ignore<uint8_t>();                            // mode
            out[i].joint_position() = read<float>();      // q
            out[i].joint_velocity() = read<float>();      // dq
            out[i].joint_acceleration() = read<float>();  // ddq
            out[i].joint_torque() = read<float>();        // tau_est
            ignore<float>();                              // q_raw
            ignore<float>();                              // dq_raw
            ignore<float>();                              // ddq_raw
            ignore<int8_t>();                             // temperature
            ignore<uint32_t>();                           // lost
            ignore<uint32_t>(2);                          // reserve
        }
        ignore("unitree_go/MotorState", 20 - unitree_go_leg_joint_names.size());  // motor_state (other motors)
        ignore("unitree_go/BmsState");                                            // bms_state
        ignore<int16_t>(4);                                                       // foot_force
        ignore<int16_t>(4);                                                       // foot_force_est
        ignore<uint32_t>();                                                       // tick
        ignore<uint8_t>(40);                                                      // wireless_remote
        ignore<uint8_t>();                                                        // bit_flag
        ignore<float>();                                                          // adc_reel
        ignore<int8_t>();                                                         // temperature_ntc1
        ignore<int8_t>();                                                         // temperature_ntc2
        ignore<float>();                                                          // power_v
        ignore<float>();                                                          // power_a
        ignore<uint16_t>(4);                                                      // fan_frequency
        ignore<uint32_t>();                                                       // reserve
        ignore<uint32_t>();                                                       // crc
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to std::vector<ActuatorMeasurement>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(ActuatorMeasurements& out) {
    if (msg_type() == "unitree_go/LowState") {
        // No header, so the measurements have the timestamp of out
        read_to(out.measurements());
        for (ActuatorMeasurement& measurement : out.measurements()) {
            measurement.timestamp() = out.timestamp();
        }
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to ActuatorMeasurements.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(BinaryNamedClassifications&) {
    throw_here("msg_type " + msg_type() + " cannot be converted to BinaryNamedClassifications.");
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(ImuMeasurement<3>& out) {
    if (msg_type() == "sensor_msgs/Imu") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        ignore("geometry_msgs/Quaternion");  // orientation
        ignore<double>(9);                   // orientation_covariance
        decode_internal_to("geometry_msgs/Vector3", out.angular_velocity());
        ignore<double>(9);  // angular_velocity_covariance
        decode_internal_to("geometry_msgs/Vector3", out.linear_acceleration());
        ignore<double>(9);  // linear_acceleration_covariance
    } else if (msg_type() == "unitree_go/IMUState") {
        ignore<float>(4);                                                                // quaternion
        out.angular_velocity() = read_matrix<3, 1, float>().template cast<double>();     // gyroscope
        out.linear_acceleration() = read_matrix<3, 1, float>().template cast<double>();  // accelerometer
        ignore<float>(3);                                                                // rpy
        ignore<int8_t>();                                                                // temperature
    } else if (msg_type() == "unitree_go/LowState") {
        // No header, so out keeps its timestamp and frame
        ignore<uint8_t>(2);                              // head
        ignore<uint8_t>();                               // level_flag
        ignore<uint8_t>();                               // frame_reserve
        ignore<uint32_t>(2);                             // sn
        ignore<uint32_t>(2);                             // version
        ignore<uint16_t>();                              // bandwidth
        decode_internal_to("unitree_go/IMUState", out);  // imu_state
        ignore("unitree_go/MotorState", 20);             // motor_state
        ignore("unitree_go/BmsState");                   // bms_state
        ignore<int16_t>(4);                              // foot_force
        ignore<int16_t>(4);                              // foot_force_est
        ignore<uint32_t>();                              // tick
        ignore<uint8_t>(40);                             // wireless_remote
        ignore<uint8_t>();                               // bit_flag
        ignore<float>();                                 // adc_reel
        ignore<int8_t>();                                // temperature_ntc1
        ignore<int8_t>();                                // temperature_ntc2
        ignore<float>();                                 // power_v
        ignore<float>();                                 // power_a
        ignore<uint16_t>(4);                             // fan_frequency
        ignore<uint32_t>();                              // reserve
        ignore<uint32_t>();                              // crc
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to ImuMeasurement<3>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(PoseMeasurement<3>& out) {
    if (msg_type() == "geometry_msgs/PoseStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Pose", out.pose());
    } else if (msg_type() == "geometry_msgs/PoseWithCovarianceStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Pose", out.pose());
        out.covariance() = PoseMeasurement<3>::Covariance{read_matrix<6, 6>(), true};
    } else if (msg_type() == "geometry_msgs/TransformStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        read_to(out.child_frame());
        decode_internal_to("geometry_msgs/Transform", out.pose());
    } else if (msg_type() == "nav_msgs/Odometry") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        read_to(out.child_frame());
        decode_internal_to("geometry_msgs/Pose", out.pose());
        out.covariance() = PoseMeasurement<3>::Covariance{read_matrix<6, 6>(), true};
        ignore("geometry_msgs/TwistWithCovariance");  // twist
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to PoseMeasurement<3>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(std::vector<PoseMeasurement<3>>& out) {
    if (msg_type() == "nav_msgs/Path") {
        ignore("std_msgs/Header");  // header
        decode_vector_to("geometry_msgs/PoseStamped", out);
    } else if (msg_type() == "tf2_msgs/TFMessage") {
        decode_vector_to("geometry_msgs/TransformStamped", out);
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to std::vector<PoseMeasurement<3>>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(PoseMeasurements<3>& out) {
    if (msg_type() == "nav_msgs/Path") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalMeasurement&>(out));
        decode_vector_to("geometry_msgs/PoseStamped", out.measurements());
    } else if (msg_type() == "tf2_msgs/TFMessage") {
        decode_vector_to("geometry_msgs/TransformStamped", out.measurements());
        out.timestamp() =
                out.measurements().empty() ? PoseMeasurements<3>::Timestamp() : out.measurements().front().timestamp();
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to std::vector<PoseMeasurement<3>>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(PoseTwistMeasurement<3>& out) {
    if (msg_type() == "nav_msgs/Odometry") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        read_to(out.child_frame());
        decode_internal_to("geometry_msgs/Pose", out.pose());
        out.pose_covariance() = PoseTwistMeasurement<3>::Covariance{read_matrix<6, 6>(), true};
        Eigen::Vector3d linear;
        Eigen::Vector3d angular;
        decode_internal_to("geometry_msgs/Vector3", linear);   // twist.twist.linear
        decode_internal_to("geometry_msgs/Vector3", angular);  // twist.twist.angular
        out.twist() << linear, angular;
        out.twist_covariance() = PoseTwistMeasurement<3>::Covariance{read_matrix<6, 6>(), true};
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to PoseTwistMeasurement<3>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(PositionMeasurement<3>& out) {
    if (msg_type() == "geometry_msgs/PointStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Point", out.position());
    } else if (msg_type() == "geometry_msgs/Vector3Stamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Vector3", out.position());
    } else if (msg_type() == "geometry_msgs/PoseStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Pose", out.position());
    } else if (msg_type() == "geometry_msgs/PoseWithCovarianceStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        decode_internal_to("geometry_msgs/Pose", out.position());
        out.covariance() = PositionMeasurement<3>::Covariance{read_matrix<6, 6>().topLeftCorner<3, 3>(), true};
    } else if (msg_type() == "geometry_msgs/TransformStamped") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        read_to(out.child_frame());
        decode_internal_to("geometry_msgs/Transform", out.position());
    } else if (msg_type() == "nav_msgs/Odometry") {
        decode_internal_to("std_msgs/Header", static_cast<TemporalSpatialMeasurement&>(out));
        read_to(out.child_frame());
        decode_internal_to("geometry_msgs/Pose", out.position());
        out.covariance() = PositionMeasurement<3>::Covariance{read_matrix<6, 6>().topLeftCorner<3, 3>(), true};
        ignore("geometry_msgs/TwistWithCovariance");  // twist
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to PositionMeasurement<3>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(TemporalMeasurement& out) {
    if (msg_type() == "std_msgs/Header") {
        read_to(out.timestamp());
        ignore("string");  // frame_id
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to TemporalMeasurement.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(TemporalSpatialMeasurement& out) {
    if (msg_type() == "std_msgs/Header") {
        read_to(out.timestamp());
        read_to(out.frame());
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to TemporalSpatialMeasurement.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(std::vector<WrenchMeasurement<3>>& out) {
    if (msg_type() == "unitree_go/LowState") {
        ignore<uint8_t>(2);                   // head
        ignore<uint8_t>();                    // level_flag
        ignore<uint8_t>();                    // frame_reserve
        ignore<uint32_t>(2);                  // sn
        ignore<uint32_t>(2);                  // version
        ignore<uint16_t>();                   // bandwidth
        ignore("unitree_go/IMUState");        // imu_state
        ignore("unitree_go/MotorState", 20);  // motor_state
        ignore("unitree_go/BmsState");        // bms_state
        // The readings of the foot force sensors, in the order of the message, as the z components of forces at the
        // feet named as the links of the manufacturer's models. The readings are not calibrated, so are not in N.
        static constexpr auto foot_names =
                std::to_array<std::string_view>({"FR_foot", "FL_foot", "RR_foot", "RL_foot"});
        out.resize(foot_names.size());
        for (std::size_t i = 0; i < foot_names.size(); ++i) {
            out[i].frame() = foot_names[i];
            out[i].child_frame() = foot_names[i];
            out[i].force() = Eigen::Vector3d{0.0, 0.0, static_cast<double>(read<int16_t>())};  // foot_force
        }
        ignore<int16_t>(4);   // foot_force_est
        ignore<uint32_t>();   // tick
        ignore<uint8_t>(40);  // wireless_remote
        ignore<uint8_t>();    // bit_flag
        ignore<float>();      // adc_reel
        ignore<int8_t>();     // temperature_ntc1
        ignore<int8_t>();     // temperature_ntc2
        ignore<float>();      // power_v
        ignore<float>();      // power_a
        ignore<uint16_t>(4);  // fan_frequency
        ignore<uint32_t>();   // reserve
        ignore<uint32_t>();   // crc
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to std::vector<WrenchMeasurement<3>>.");
    }
}

SENSORBOX_INLINE void ROS2BytesDecoder::read_to(WrenchMeasurements<3>& out) {
    if (msg_type() == "unitree_go/LowState") {
        // No header, so the measurements have the timestamp of out
        read_to(out.measurements());
        for (WrenchMeasurement<3>& measurement : out.measurements()) {
            measurement.timestamp() = out.timestamp();
        }
    } else {
        throw_here("msg_type " + msg_type() + " cannot be converted to WrenchMeasurements<3>.");
    }
}

SENSORBOX_INLINE std::size_t ROS2BytesDecoder::internal_msg_size(const std::string_view internal_msg_type,
        std::size_t extra_offset) {
    // Note that offset does not include the CDR header
    const std::size_t initial_offset = extra_offset;
    assert(offset_overall() >= offset());
    const std::size_t fundamental_size =
            ROS2MessagesTypes::fundamental::size(internal_msg_type, offset_overall() + extra_offset);
    if (fundamental_size > 0) {
        // Message type is fundamental
        extra_offset += fundamental_size;
    } else if (message_is_vector_type(internal_msg_type)) {
        const std::string_view internal_msg_element_type = message_vector_type(internal_msg_type);
        // In ROS 2, the vector length in elements is encoded in the first 4 bytes as a uint32 (which must obey
        // alignment). Add padding first to ensure correct peak.
        extra_offset += ROS2MessagesTypes::fundamental::padding(ROS2MessagesTypes::fundamental::size("uint32"),
                offset_overall() + extra_offset);
        const uint32_t vector_size = peak<uint32_t>(extra_offset);
        extra_offset += ROS2MessagesTypes::fundamental::size("uint32", offset_overall() + extra_offset);
        const std::size_t unpadded_fundamental_size = ROS2MessagesTypes::fundamental::size(internal_msg_element_type);
        if (unpadded_fundamental_size > 0) {
            // Compute vector size efficiently for fundamental types
            extra_offset += ROS2MessagesTypes::fundamental::padding(unpadded_fundamental_size,
                                    offset_overall() + extra_offset) +
                            vector_size * unpadded_fundamental_size;
        } else {
            for (uint32_t i = 0; i < vector_size; ++i) {
                // Compute element size individually for non-fundamental types
                extra_offset += internal_msg_size(internal_msg_element_type, extra_offset);
            }
        }
    } else if (message_is_array_type(internal_msg_type)) {
        const std::string_view internal_msg_element_type = message_array_type(internal_msg_type);
        const std::size_t array_size = message_array_size(internal_msg_type);
        const std::size_t unpadded_fundamental_size = ROS2MessagesTypes::fundamental::size(internal_msg_element_type);
        if (unpadded_fundamental_size > 0) {
            // Compute array size efficiently for fundamental types
            extra_offset += ROS2MessagesTypes::fundamental::padding(unpadded_fundamental_size,
                                    offset_overall() + extra_offset) +
                            array_size * unpadded_fundamental_size;
        } else {
            for (std::size_t i = 0; i < array_size; ++i) {
                // Compute element size individually for non-fundamental types
                extra_offset += internal_msg_size(internal_msg_element_type, extra_offset);
            }
        }
    } else if (internal_msg_type == "string") {
        // In ROS 2, the string length in chars/bytes including its null terminator '\0' is encoded in the first 4 bytes
        // as a uint32 (which must obey alignment). Add padding first to ensure correct peak.
        extra_offset += ROS2MessagesTypes::fundamental::padding(ROS2MessagesTypes::fundamental::size("uint32"),
                offset_overall() + extra_offset);
        extra_offset += ROS2MessagesTypes::fundamental::size("uint32", offset_overall() + extra_offset) +
                        peak<uint32_t>(extra_offset);
    } else if (internal_msg_type.starts_with("builtin_interfaces")) {
        // In ROS 2, all builtin_interfaces has fixed size
        extra_offset += ROS2MessagesTypes::builtin_interfaces::size(internal_msg_type, offset_overall() + extra_offset);
    } else {
        // Message type belongs to a group
        const auto fields = message_fields(ROS2MessagesTypes::msg_types, internal_msg_type);
        throw_if(fields.empty(), std::string(internal_msg_type) + " is not a known msg type.");
        std::for_each(fields.begin(), fields.end(), [this, &extra_offset](const MessageField& field) {
            extra_offset += internal_msg_size(field.type, extra_offset);
        });
    }
    return extra_offset - initial_offset;
}

}

#endif
