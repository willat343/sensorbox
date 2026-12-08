#ifndef SENSORBOX_IMPL_GYROSCOPE_HPP
#define SENSORBOX_IMPL_GYROSCOPE_HPP

#include <cassert>

#include "sensorbox/gyroscope.hpp"

namespace sensorbox {

template<int D_>
inline Gyroscope<D_>::Gyroscope(const nlohmann::json& config, const bool validate)
    : RandomWalkSensor<math::SODoF<D_>>(config, false),
      JsonLoadable<GyroscopeSchemaFilepath, sensorbox_schema_loader>(config, validate) {
    assert(this->type() == SensorType::GYROSCOPE);
}

template<int D_>
inline Gyroscope<D_>::Gyroscope(const double frequency_, const double noise_density_, const double bias_noise_density_,
        const std::optional<double>& initial_noise_, const std::optional<double>& measurement_range_)
    : RandomWalkSensor<math::SODoF<D_>>(SensorType::GYROSCOPE, frequency_, noise_density_, bias_noise_density_,
              initial_noise_, measurement_range_) {}

}

#if !SENSORBOX_HEADER_ONLY
namespace sensorbox {

extern template class Gyroscope<2>;
extern template class Gyroscope<3>;
extern template class JsonLoadable<GyroscopeSchemaFilepath, sensorbox_schema_loader>;

}
#endif

#endif
