#pragma once

#include <cstddef>
#include <type_traits>
#include <utility>

// Counts the fields of an aggregate struct at compile time, for static_asserts that fail when a struct
// gains or loses a field (e.g. a log format that writes every field of SerialLink::Sample).
// A field that changes type or name keeps the same count, so those changes aren't caught.
// An array field counts once per element, e.g. int8_t ctrlAxes[4] counts as 4.

namespace utils {

namespace detail {

/**
 * @brief Converts to any type, so it can stand in for any field in a brace initializer.
 */
struct AnyField {
    /**
     * @brief Declared only, it's used in unevaluated decltype checks.
     *
     * @tparam F Field type to convert to.
     */
    template<class F>
    operator F() const;
};

/**
 * @brief True if T{AnyField, ...} with one AnyField per index in Seq compiles.
 *
 * @tparam T Aggregate struct to test.
 * @tparam Seq std::index_sequence, its length is how many fields are tried.
 */
template<class T, class Seq, class = void>
struct Fits : std::false_type {};

/**
 * @brief Specialization picked when T{AnyField, ...} with sizeof...(I) values compiles.
 */
template<class T, std::size_t... I>
struct Fits<T, std::index_sequence<I...>, std::void_t<decltype(T{(void(I), AnyField{})...})>> : std::true_type {};

} // namespace detail

/**
 * @brief Number of values T accepts in a brace initializer, which is its field count.
 *
 * Tries N + 1 values until it no longer compiles. T must be an aggregate (no user constructors).
 *
 * @tparam T Aggregate struct to count.
 * @tparam N Count tried so far, leave it at 0.
 * @return std::size_t Field count, array fields counted once per element.
 */
template<class T, std::size_t N = 0>
constexpr std::size_t fieldCount() {
    // if one more value still fits, count it and try another
    if constexpr (detail::Fits<T, std::make_index_sequence<N + 1>>::value) {
        return fieldCount<T, N + 1>();
    }
    // otherwise N values was the most that fit
    else {
        return N;
    }
}

} // namespace utils
