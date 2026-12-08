#ifndef SENSORBOX_GYROSCOPE_HPP
#define SENSORBOX_GYROSCOPE_HPP

#include <mathbox/geometry.hpp>
#include <nlohmann/json.hpp>

#include "sensorbox/json_loadable.hpp"
#include "sensorbox/random_walk_sensor.hpp"

namespace sensorbox {

/**
 * @brief Gyroscope properties. Sensor units are rad * s^{-1}.
 *
 * @tparam D_ dimension (e.g. 3 for 3D)
 */
template<int D_>
class Gyroscope : public RandomWalkSensor<math::SODoF<D_>>,
                  public JsonLoadable<GyroscopeSchemaFilepath, sensorbox_schema_loader> {
public:
    /**
     * @brief Dimension D
     *
     */
    static constexpr int D = D_;

    /**
     * @brief Degrees of Freedom (DoF)
     *
     */
    static constexpr int DoF = math::SODoF<D>;

    /**
     * @brief Construct an instance of the class from a json config with RandomWalkSensor structure.
     *
     * @param config
     * @param validate
     */
    explicit Gyroscope(const nlohmann::json& config, const bool validate = true);

    /**
     * @brief Construct an instance of the class
     *
     * @param frequency
     * @param noise_density
     * @param bias_noise_density
     * @param initial_noise
     * @param measurement_range
     */
    explicit Gyroscope(const double frequency, const double noise_density, const double bias_noise_density,
            const std::optional<double>& initial_noise = std::nullopt,
            const std::optional<double>& measurement_range = std::nullopt);
};

}

#include "sensorbox/impl/gyroscope.hpp"

#endif
