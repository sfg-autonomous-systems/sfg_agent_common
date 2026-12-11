#include "sfg_utils/cpp_utils.hpp"

#include <algorithm>
#include <cctype>
#include <regex>

namespace sfg_utils::cpp_utils
{
    // Implementation based on https://stackoverflow.com/a/40195721.
    std::string escape_regex(const std::string &regex)
    {
        std::regex special_characters{R"([-[\]{}()*+?.,\^$|#\s])"};
        return std::regex_replace(regex, special_characters, R"(\$&)");
    }

    std::vector<std::string> split_string(const std::string &str, std::string_view delimiter)
    {
        std::vector<std::string> tokens;
        std::string_view view(str);
        size_t start = 0;
        size_t end;

        while ((end = view.find(delimiter, start)) != std::string_view::npos)
        {
            tokens.emplace_back(view.substr(start, end - start));
            start = end + delimiter.length();
        }
        tokens.emplace_back(view.substr(start));

        return tokens;
    }

    std::string camel_case_to_snake_case(std::string_view str)
    {
        std::string snake_case;
        snake_case.reserve(2 * str.size());

        for (size_t index = 0; index < str.size(); index++)
        {
            const auto current = static_cast<unsigned char>(str[index]);

            if (index > 0 && std::isupper(current))
            {
                const auto previous = static_cast<unsigned char>(str[index - 1]);
                const auto next = (index + 1 < str.size()) ? static_cast<unsigned char>(str[index + 1]) : '\0';

                if (std::islower(previous) || std::islower(next))
                {
                    snake_case += '_';
                }
            }
            snake_case += static_cast<char>(std::tolower(current));
        }
        return snake_case;
    }

    std::string to_lower(std::string str)
    {
        std::transform(str.begin(), str.end(), str.begin(), [](unsigned char character)
                       { return static_cast<char>(std::tolower(character)); });
        return str;
    }
}
