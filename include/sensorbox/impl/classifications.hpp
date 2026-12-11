#ifndef SENSORBOX_IMPL_CLASSIFICATIONS_HPP
#define SENSORBOX_IMPL_CLASSIFICATIONS_HPP

#include <algorithm>
#include <cppbox/exceptions.hpp>
#include <utility>

#include "sensorbox/classifications.hpp"

namespace sensorbox {

template<typename Class_>
inline NamedClassifications<Class_>::NamedClassifications() : NamedClassifications(Timestamp{Duration::zero()}) {}

template<typename Class_>
inline NamedClassifications<Class_>::NamedClassifications(const Timestamp& timestamp_)
    : NamedClassifications(timestamp_, {}) {}

template<typename Class_>
inline NamedClassifications<Class_>::NamedClassifications(const Timestamp& timestamp_,
        const std::unordered_map<std::string, Class>& classifications_)
    : TemporalMeasurement(timestamp_), classifications_(classifications_) {}

template<typename Class_>
inline auto NamedClassifications<Class_>::classifications() const -> const std::unordered_map<std::string, Class>& {
    return classifications_;
}

template<typename Class_>
inline auto NamedClassifications<Class_>::classifications() -> std::unordered_map<std::string, Class>& {
    return const_cast<std::unordered_map<std::string, Class>&>(std::as_const(*this).classifications());
}

template<typename Class_>
template<typename Operation>
    requires(std::is_invocable_r_v<Class_, const Operation&, const Class_&, const Class_&>)
inline NamedClassifications<Class_> NamedClassifications<Class_>::combine(const NamedClassifications& other,
        const Operation& operation, const ClassificationsCombinationPolicy policy) const {
    throw_if(timestamp() != other.timestamp(), "Cannot combine classifications at different timestamps.");
    NamedClassifications combined{timestamp()};
    // Names of these classifications, combined with the other classification of the same name if there is one
    for (const auto& [name, classification] : classifications()) {
        const auto other_it = other.classifications().find(name);
        if (other_it != other.classifications().end()) {
            combined.set_classification(name, operation(classification, other_it->second));
        } else {
            throw_if(policy == ClassificationsCombinationPolicy::MATCH,
                    "Name " + name + " is only in the first classifications.");
            if (policy == ClassificationsCombinationPolicy::LEFT || policy == ClassificationsCombinationPolicy::UNION) {
                combined.set_classification(name, classification);
            }
        }
    }
    // Names only in the other classifications
    for (const auto& [name, classification] : other.classifications()) {
        if (!has_classification(name)) {
            throw_if(policy == ClassificationsCombinationPolicy::MATCH,
                    "Name " + name + " is only in the second classifications.");
            if (policy == ClassificationsCombinationPolicy::RIGHT ||
                    policy == ClassificationsCombinationPolicy::UNION) {
                combined.set_classification(name, classification);
            }
        }
    }
    return combined;
}

template<typename Class_>
inline std::size_t NamedClassifications<Class_>::count(const Class& classification) const {
    return std::count_if(classifications().begin(), classifications().end(),
            [&classification](const auto& name_classification_pair) -> bool {
                return name_classification_pair.second == classification;
            });
}

template<typename Class_>
inline bool NamedClassifications<Class_>::empty() const {
    return classifications().empty();
}

template<typename Class_>
inline bool NamedClassifications<Class_>::has_classification(const std::string& name) const {
    return classifications().contains(name);
}

template<typename Class_>
inline void NamedClassifications<Class_>::set_classification(const std::string& name, const Class& classification_) {
    classifications()[name] = classification_;
}

template<typename Class_>
inline std::size_t NamedClassifications<Class_>::size() const {
    return classifications().size();
}

}

#endif
