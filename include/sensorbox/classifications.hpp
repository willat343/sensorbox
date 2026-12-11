#ifndef SENSORBOX_CLASSIFICATIONS_HPP
#define SENSORBOX_CLASSIFICATIONS_HPP

#include <cppbox/enum.hpp>
#include <cstddef>
#include <string>
#include <type_traits>
#include <unordered_map>

#include "sensorbox/measurement.hpp"

namespace sensorbox {

/**
 * @brief Which names a combination of two named classifications keeps, where a name classified by only one of them
 * keeps its classification: the names of both (INTERSECTION), of the first (LEFT), of the second (RIGHT), of either
 * (UNION), or the names of both, which must be the same (MATCH).
 *
 */
CREATE_SMART_ENUM(ClassificationsCombinationPolicy, INTERSECTION, LEFT, MATCH, RIGHT, UNION)

/**
 * @brief Classifications of named entities (e.g. the contact states of links) at a timestamp.
 *
 * @tparam Class_ class of each classification (e.g. bool for binary classifications, or a smart enum)
 */
template<typename Class_>
class NamedClassifications : public TemporalMeasurement {
public:
    using typename TemporalMeasurement::Clock;
    using typename TemporalMeasurement::Duration;
    using typename TemporalMeasurement::Timestamp;

    /**
     * @brief Class of each classification
     *
     */
    using Class = Class_;

    /**
     * @brief Construct empty classifications. The timestamp is initialised to zero.
     *
     */
    explicit NamedClassifications();

    /**
     * @brief Construct empty classifications.
     *
     * @param timestamp_ timestamp
     */
    explicit NamedClassifications(const Timestamp& timestamp_);

    /**
     * @brief Construct classifications.
     *
     * @param timestamp_ timestamp
     * @param classifications_ classification of each name
     */
    explicit NamedClassifications(const Timestamp& timestamp_,
            const std::unordered_map<std::string, Class>& classifications_);

    /**
     * @brief Get the classification of each name.
     *
     * @return const std::unordered_map<std::string, Class>&
     */
    const std::unordered_map<std::string, Class>& classifications() const;

    /**
     * @brief Get the classification of each name for modification.
     *
     * @return std::unordered_map<std::string, Class>&
     */
    std::unordered_map<std::string, Class>& classifications();

    /**
     * @brief Combine with other classifications at the same timestamp, applying the operation to the classifications
     * of each name classified by both, e.g. `std::logical_and<>{}`.
     *
     * For example, with this = {a: true, b: true} and other = {b: false, c: true}, combining with
     * `std::logical_and<>{}` gives {b: false} for INTERSECTION, {a: true, b: false} for LEFT, {b: false, c: true} for
     * RIGHT and {a: true, b: false, c: true} for UNION, while MATCH throws.
     *
     * @tparam Operation binary operation on two classifications
     * @param other other classifications, the second argument of the operation
     * @param operation operation
     * @param policy which names to keep, see `ClassificationsCombinationPolicy`
     * @return NamedClassifications
     */
    template<typename Operation>
        requires(std::is_invocable_r_v<Class_, const Operation&, const Class_&, const Class_&>)
    NamedClassifications combine(const NamedClassifications& other, const Operation& operation,
            const ClassificationsCombinationPolicy policy) const;

    /**
     * @brief Count the names with a classification.
     *
     * @param classification classification
     * @return std::size_t
     */
    std::size_t count(const Class& classification) const;

    /**
     * @brief Check if there are no classifications.
     *
     * @return bool
     */
    bool empty() const;

    /**
     * @brief Check if a name has a classification.
     *
     * @param name name
     * @return bool
     */
    bool has_classification(const std::string& name) const;

    /**
     * @brief Set the classification of a name, overwriting any existing one.
     *
     * @param name name
     * @param classification_ classification
     */
    void set_classification(const std::string& name, const Class& classification_);

    /**
     * @brief Get the number of classifications.
     *
     * @return std::size_t
     */
    std::size_t size() const;

private:
    /**
     * @brief Classification of each name.
     *
     */
    std::unordered_map<std::string, Class> classifications_;
};

/**
 * @brief Binary classifications of named entities.
 *
 */
using BinaryNamedClassifications = NamedClassifications<bool>;

}

#include "sensorbox/impl/classifications.hpp"

#endif
