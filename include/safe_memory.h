//
// Created by axdev on 10/18/2026.
//

#ifndef DM_U2CAN_SAFE_MEMORY_H
#define DM_U2CAN_SAFE_MEMORY_H
#include <cstring>
#include <type_traits>

/**
 * @brief Safely extracts a value from a potentially unaligned memory location.
 * @tparam T The type of value to extract (e.g., uint32_t, float, etc.)
 * @param unaligned_ptr Pointer to the unaligned source data.
 * @return A perfectly aligned copy of the data.
 */
template <typename T>
[[nodiscard]] inline T safe_load(const void* unaligned_ptr) noexcept {
    static_assert(std::is_trivially_copyable_v<T>, "Type must be trivially copyable to load via memcpy.");
    T aligned_value;
    std::memcpy(&aligned_value, unaligned_ptr, sizeof(T));
    return aligned_value;
}
#endif //DM_U2CAN_SAFE_MEMORY_H