#include "sensorbox/classifications.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "sensorbox/test/test_instances.hpp"

namespace sensorbox {

CREATE_SMART_ENUM(TestClass, A, B, C)

/**
 * @brief Create two binary classifications at 42 ns, a = {0: true, 1: true, 2: false} and
 * b = {1: false, 2: false, 3: true}, sharing names 1 and 2.
 *
 * @return std::pair<BinaryNamedClassifications, BinaryNamedClassifications>
 */
std::pair<BinaryNamedClassifications, BinaryNamedClassifications> test_binary_classifications() {
    const BinaryNamedClassifications::Timestamp timestamp{std::chrono::nanoseconds{42}};
    return {BinaryNamedClassifications{timestamp,
                    {{test_string(0), true}, {test_string(1), true}, {test_string(2), false}}},
            BinaryNamedClassifications{timestamp,
                    {{test_string(1), false}, {test_string(2), false}, {test_string(3), true}}}};
}

TEST(named_classifications, default_construction) {
    const BinaryNamedClassifications classifications;
    EXPECT_EQ(classifications.timestamp(),
            BinaryNamedClassifications::Timestamp{BinaryNamedClassifications::Duration::zero()});
    EXPECT_TRUE(classifications.empty());
    EXPECT_EQ(classifications.size(), 0);
    EXPECT_EQ(classifications.count(true), 0);
}

TEST(named_classifications, construction_with_timestamp) {
    const BinaryNamedClassifications::Timestamp timestamp{std::chrono::nanoseconds{42}};
    const BinaryNamedClassifications classifications{timestamp};
    EXPECT_EQ(classifications.timestamp(), timestamp);
    EXPECT_TRUE(classifications.empty());
}

TEST(named_classifications, construction_with_classifications) {
    const BinaryNamedClassifications::Timestamp timestamp{std::chrono::nanoseconds{42}};
    const std::unordered_map<std::string, bool> initial{{test_string(0), true}, {test_string(1), false}};
    const BinaryNamedClassifications classifications{timestamp, initial};
    EXPECT_EQ(classifications.timestamp(), timestamp);
    EXPECT_FALSE(classifications.empty());
    EXPECT_EQ(classifications.size(), 2);
    EXPECT_EQ(classifications.count(true), 1);
    EXPECT_TRUE(classifications.has_classification(test_string(0)));
    EXPECT_TRUE(classifications.has_classification(test_string(1)));
    EXPECT_FALSE(classifications.has_classification(test_string(2)));
    EXPECT_TRUE(classifications.classifications().at(test_string(0)));
    EXPECT_FALSE(classifications.classifications().at(test_string(1)));
}

TEST(named_classifications, set_classification) {
    BinaryNamedClassifications classifications;
    classifications.set_classification(test_string(0), true);
    classifications.set_classification(test_string(1), true);
    classifications.set_classification(test_string(2), false);
    EXPECT_EQ(classifications.size(), 3);
    EXPECT_EQ(classifications.count(true), 2);
    // Setting an existing name overwrites its classification
    classifications.set_classification(test_string(0), false);
    EXPECT_EQ(classifications.size(), 3);
    EXPECT_EQ(classifications.count(true), 1);
    EXPECT_FALSE(classifications.classifications().at(test_string(0)));
}

TEST(named_classifications, mutable_access) {
    BinaryNamedClassifications classifications;
    classifications.classifications()[test_string(0)] = true;
    EXPECT_EQ(classifications.count(true), 1);
    classifications.classifications().clear();
    EXPECT_TRUE(classifications.empty());
}

TEST(named_classifications, smart_enum_classes) {
    NamedClassifications<TestClass> classifications{
            NamedClassifications<TestClass>::Timestamp{std::chrono::nanoseconds{42}},
            {{test_string(0), TestClass::A}, {test_string(1), TestClass::B}}};
    classifications.set_classification(test_string(2), TestClass::B);
    EXPECT_EQ(classifications.size(), 3);
    EXPECT_EQ(classifications.count(TestClass::A), 1);
    EXPECT_EQ(classifications.count(TestClass::B), 2);
    EXPECT_EQ(classifications.count(TestClass::C), 0);
}

TEST(named_classifications, combine_intersection) {
    const auto [a, b] = test_binary_classifications();
    const BinaryNamedClassifications combined =
            a.combine(b, std::logical_or<>{}, ClassificationsCombinationPolicy::INTERSECTION);
    EXPECT_EQ(combined.timestamp(), a.timestamp());
    EXPECT_EQ(combined.classifications(),
            (std::unordered_map<std::string, bool>{{test_string(1), true}, {test_string(2), false}}));
}

TEST(named_classifications, combine_left) {
    const auto [a, b] = test_binary_classifications();
    const BinaryNamedClassifications combined =
            a.combine(b, std::logical_and<>{}, ClassificationsCombinationPolicy::LEFT);
    EXPECT_EQ(combined.classifications(), (std::unordered_map<std::string, bool>{{test_string(0), true},
                                                  {test_string(1), false}, {test_string(2), false}}));
}

TEST(named_classifications, combine_right) {
    const auto [a, b] = test_binary_classifications();
    const BinaryNamedClassifications combined =
            a.combine(b, std::logical_and<>{}, ClassificationsCombinationPolicy::RIGHT);
    EXPECT_EQ(combined.classifications(), (std::unordered_map<std::string, bool>{{test_string(1), false},
                                                  {test_string(2), false}, {test_string(3), true}}));
}

TEST(named_classifications, combine_union) {
    const auto [a, b] = test_binary_classifications();
    const BinaryNamedClassifications combined =
            a.combine(b, std::logical_and<>{}, ClassificationsCombinationPolicy::UNION);
    EXPECT_EQ(combined.classifications(),
            (std::unordered_map<std::string, bool>{{test_string(0), true}, {test_string(1), false},
                    {test_string(2), false}, {test_string(3), true}}));
}

TEST(named_classifications, combine_match) {
    const auto [a, b] = test_binary_classifications();
    EXPECT_THROW(a.combine(b, std::logical_and<>{}, ClassificationsCombinationPolicy::MATCH), std::runtime_error);
    EXPECT_THROW(a.combine(BinaryNamedClassifications{a.timestamp()}, std::logical_and<>{},
                         ClassificationsCombinationPolicy::MATCH),
            std::runtime_error);
    EXPECT_THROW(BinaryNamedClassifications{a.timestamp()}.combine(a, std::logical_and<>{},
                         ClassificationsCombinationPolicy::MATCH),
            std::runtime_error);
    const BinaryNamedClassifications combined =
            a.combine(a, std::not_equal_to<>{}, ClassificationsCombinationPolicy::MATCH);
    EXPECT_EQ(combined.size(), a.size());
    EXPECT_EQ(combined.count(false), a.size());
}

TEST(named_classifications, combine_operation_order) {
    const NamedClassifications<TestClass> a{NamedClassifications<TestClass>::Timestamp{std::chrono::nanoseconds{42}},
            {{test_string(0), TestClass::A}}};
    const NamedClassifications<TestClass> b{a.timestamp(), {{test_string(0), TestClass::C}}};
    const auto first = [](const TestClass first_class, const TestClass) -> TestClass { return first_class; };
    EXPECT_EQ(a.combine(b, first, ClassificationsCombinationPolicy::MATCH).classifications().at(test_string(0)),
            TestClass::A);
    EXPECT_EQ(b.combine(a, first, ClassificationsCombinationPolicy::MATCH).classifications().at(test_string(0)),
            TestClass::C);
    // The second classifications' names, with the first classifications still the first argument of the operation
    const NamedClassifications<TestClass> b_more{a.timestamp(),
            {{test_string(0), TestClass::C}, {test_string(1), TestClass::C}}};
    EXPECT_EQ(a.combine(b_more, first, ClassificationsCombinationPolicy::RIGHT).classifications(),
            (std::unordered_map<std::string, TestClass>{{test_string(0), TestClass::A},
                    {test_string(1), TestClass::C}}));
}

TEST(named_classifications, combine_different_timestamps) {
    const auto [a, b] = test_binary_classifications();
    const BinaryNamedClassifications b_later{a.timestamp() + std::chrono::nanoseconds{1}, b.classifications()};
    EXPECT_THROW(a.combine(b_later, std::logical_and<>{}, ClassificationsCombinationPolicy::UNION), std::runtime_error);
}

}
