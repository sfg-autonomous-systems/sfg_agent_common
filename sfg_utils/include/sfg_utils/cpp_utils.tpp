#include "sfg_utils/cpp_utils.hpp"

#include <cxxabi.h>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <string_view>

namespace sfg_utils::cpp_utils
{
    template <typename Type>
    std::string get_type()
    {
        std::int32_t status = -4;
        std::unique_ptr<char, void (*)(void *)> result{abi::__cxa_demangle(typeid(Type).name(), nullptr, nullptr, &status), std::free};
        return (status == 0) ? result.get() : typeid(Type).name();
    }

    template <typename Type>
    std::string get_type(const Type *instance)
    {
        if (!instance)
        {
            return "nullptr";
        }

        std::int32_t status = -4;
        std::unique_ptr<char, void (*)(void *)> result{abi::__cxa_demangle(typeid(*instance).name(), nullptr, nullptr, &status), std::free};
        return (status == 0) ? result.get() : typeid(*instance).name();
    }

    template <typename TEnum>
    std::string enum_value_to_snake_case_string(TEnum value)
    {
        return camel_case_to_snake_case(magic_enum::enum_name(value));
    }
}