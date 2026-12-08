#ifndef SENSORBOX_RANDOM_WALK_SENSOR_HPP
#define SENSORBOX_RANDOM_WALK_SENSOR_HPP

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <optional>

#include "sensorbox/json_loadable.hpp"
#include "sensorbox/sensor.hpp"

namespace sensorbox {

template<int DoF_>
class RandomWalkSensor : public Sensor, public JsonLoadable<RandomWalkSensorSchemaFilepath, sensorbox_schema_loader> {
public:
    /**
     * @brief Sensor degrees of freedom
     *
     */
    static constexpr int DoF = DoF_;

    /**
     * @brief Sensor stiffness matrix
     *
     */
    using Stiffness = Eigen::Matrix<double, DoF, DoF>;

    /**
     * @brief Sensor axis scaling matrix
     *
     */
    using ScalingMatrix = Eigen::Matrix<double, DoF, DoF>;

    /**
     * @brief Construct an instance of the class
     *
     * @param type
     * @param frequency
     * @param noise_density
     * @param bias_noise_density
     * @param initial_noise
     * @param measurement_range
     */
    explicit RandomWalkSensor(const SensorType type, const double frequency, const double noise_density,
            const double bias_noise_density, const std::optional<double>& initial_noise = std::nullopt,
            const std::optional<double>& measurement_range = std::nullopt);

    /**
     * @brief Construct an instance of the class from a json according to schema.
     *
     * @param config
     * @param validate
     */
    explicit RandomWalkSensor(const nlohmann::json& config, const bool validate = true);

    /**
     * @brief Bias (random walk) noise density (in sensor units * s^{-1} * Hz^{-1/2}): the density of the white noise
     * driving the bias, whose variance grows by bias_noise_density^2 per second. This is the rate (or acceleration)
     * random walk, i.e. the Allan deviation's +1/2-slope line read at tau = 3 s. It is not the bias instability (the
     * floor of the Allan deviation, in sensor units).
     *
     * @return double
     */
    double bias_noise_density() const;

    /**
     * @brief Sensor frequency (Hz)
     *
     * @return double
     */
    double frequency() const;

    /**
     * @brief Initial noise (in sensor units) at sensor boot: the standard deviation of the bias before any measurement,
     * e.g. a datasheet's initial bias error. Not set if unknown.
     *
     * @return const std::optional<double>&
     */
    const std::optional<double>& initial_noise() const;

    /**
     * @brief Get the inverse scaling matrix S^{-1}, used to correct a raw measurement scaled by S.
     *
     * @return const ScalingMatrix&
     */
    const ScalingMatrix& inverse_scaling_matrix() const;

    /**
     * @brief Check if a raw measurement is saturated, i.e. if any of its axes reads the measurement range or more in
     * magnitude. Never saturated if the sensor has no measurement range.
     *
     * @param measurement raw (uncorrected) measurement
     * @return true if saturated
     */
    bool is_saturated(const Eigen::Vector<double, DoF>& measurement) const;

    /**
     * @brief Measurement range (in sensor units) of the raw measurement of each axis, at or beyond which in magnitude
     * a reading is saturated, e.g. slightly below a datasheet's full scale. Not set if unknown or unlimited.
     *
     * @return const std::optional<double>&
     */
    const std::optional<double>& measurement_range() const;

    /**
     * @brief Noise density (in sensor units * Hz^{-1/2}) of the white measurement noise, as a continuous-time
     * (two-sided) density: the per-sample standard deviation is noise_density * sqrt(frequency). This is the angle or
     * velocity random walk (ARW/VRW), i.e. the Allan deviation at tau = 1 s. A datasheet noise density given as a
     * one-sided amplitude spectral density is sqrt(2) larger.
     *
     * @return double
     */
    double noise_density() const;

    /**
     * @brief Sensor period (s)
     *
     * @return double
     */
    double period() const;

    /**
     * @brief Correct a raw measurement for axis scaling, i.e. compute S^{-1} * measurement.
     *
     * @param measurement raw (uncorrected) measurement
     * @return Eigen::Vector<double, DoF> scaled (corrected) measurement
     */
    Eigen::Vector<double, DoF> scale_measurement(const Eigen::Vector<double, DoF>& measurement) const;

    /**
     * @brief Set the bias noise density
     *
     * @param bias_noise_density_
     */
    void set_bias_noise_density(const double bias_noise_density_);

    /**
     * @brief Set the frequency
     *
     * @param frequency_
     */
    void set_frequency(const double frequency_);

    /**
     * @brief Set the initial noise (on sensor boot)
     *
     * @param initial_noise_
     */
    void set_initial_noise(const std::optional<double>& initial_noise_);

    /**
     * @brief Set the measurement range
     *
     * @param measurement_range_
     */
    void set_measurement_range(const std::optional<double>& measurement_range_);

    /**
     * @brief Set the noise density
     *
     * @param noise_density_
     */
    void set_noise_density(const double noise_density_);

    /**
     * @brief Set the properties
     *
     * @param frequency_
     * @param noise_density_
     */
    void set_properties(const double frequency_, const double noise_density_);

    /**
     * @brief Set the properties
     *
     * @param frequency_
     * @param noise_density_
     * @param bias_noise_density_
     */
    void set_properties(const double frequency_, const double noise_density_, const double bias_noise_density_);

    /**
     * @brief Set the scaling matrix S (not its inverse). The inverse is stored and used to correct measurements.
     *
     * @param scaling_matrix_
     */
    void set_scaling_matrix(const ScalingMatrix& scaling_matrix_);

    /**
     * @brief Compute the standard deviation as the noise density multiplied by the square root of the frequency.
     *
     * @return double
     */
    double stddev() const;

    /**
     * @brief Get the stiffness matrix
     *
     * @return const Stiffness&
     */
    const Stiffness& stiffness() const;

    /**
     * @brief Compute the variance as the square of the noise density multiplied by the frequency.
     *
     * @return double
     */
    double variance() const;

private:
    /**
     * @brief Update the stiffness matrix so that it can be computed once whenever the sensor properties change.
     *
     */
    void update_stiffness();

    // Frequency (Hz)
    double frequency__;

    // Noise Density (unspecified units)
    double noise_density__;

    // Bias (Random Walk) Noise Density (unspecified units)
    double bias_noise_density__;

    // Initial noise (unspecified units) on sensor boot
    std::optional<double> initial_noise__;

    // Measurement range (unspecified units) of the raw measurement of each axis
    std::optional<double> measurement_range__;

    // Stiffness matrix
    Stiffness stiffness_;

    // Inverse of the axis scaling matrix S, i.e. S^{-1}, applied to correct raw measurements
    ScalingMatrix inverse_scaling_matrix_;
};

}

#include "sensorbox/impl/random_walk_sensor.hpp"

#endif
